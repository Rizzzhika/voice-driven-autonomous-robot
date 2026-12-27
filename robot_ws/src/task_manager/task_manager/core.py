"""Task state machine, free of ROS so it runs in the mock robot, unit tests and on the Pi.

States (what the dashboard shows):
    IDLE         robot at rest, ready for a voice command
    EXECUTING    a task is running — task.intent is NAVIGATE, INSPECT, PATROL or RETURN
    WAITING      task finished or cancelled; 10 s countdown, then automatic Return Home
    CANCELLING   cancel requested; waiting for Nav2 to confirm and the robot to stand still
    ESTOPPED     latched emergency stop (cleared only by the Safety Supervisor's reset)
    TASK_FAILED  the last task could not be completed; robot holds position

Push-to-Talk is accepted in IDLE, WAITING and TASK_FAILED only. These rules are enforced
here, on the robot, not just greyed out in the dashboard.

The wrapper (ROS node or mock) supplies a `nav` object:
    nav.send_goal(x, y, theta) -> token     start (or replace) a navigation goal
    nav.cancel_goal(token)                  ask navigation to cancel that goal
and reports back with `on_nav_result(token, "succeeded" | "failed" | "canceled")`.
`tick(now, stationary, pose)` is called ~10 Hz with a monotonic clock.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Callable, Optional

IDLE = "IDLE"
EXECUTING = "EXECUTING"
WAITING = "WAITING"
CANCELLING = "CANCELLING"
ESTOPPED = "ESTOPPED"
TASK_FAILED = "TASK_FAILED"

PTT_STATES = {IDLE, WAITING, TASK_FAILED}
TASK_INTENTS = {"NAVIGATE", "INSPECT", "PATROL", "RETURN"}


@dataclass
class Place:
    name: str
    x: float
    y: float
    theta: float = 0.0
    tag_id: Optional[int] = None


@dataclass
class Task:
    intent: str                       # NAVIGATE | INSPECT | PATROL | RETURN
    destination: Optional[str] = None
    phase: str = "navigate"           # navigate | inspect | patrol
    waypoints: list = field(default_factory=list)
    index: int = 0
    automatic: bool = False           # RETURN started by the countdown


@dataclass
class Config:
    wait_s: float = 10.0
    inspect_s: float = 15.0
    home_name: str = "Home"
    home_tolerance_m: float = 0.35
    patrol_route: Optional[list] = None   # place names; None = every place except Home
    patrol_area: str = "Lab"
    voice_pause_timeout_s: float = 15.0   # countdown resumes if the dashboard never reports "done"
    cancel_timeout_s: float = 5.0


class TaskCore:
    def __init__(self, nav, get_places: Callable[[], dict], config: Optional[Config] = None):
        self.nav = nav
        self.get_places = get_places
        self.cfg = config or Config()
        self.state = IDLE
        self.task: Optional[Task] = None
        self.goal_token = None
        self.countdown_remaining: Optional[float] = None
        self.voice_active = False
        self.voice_active_since = 0.0
        self.inspect_until: Optional[float] = None
        self.cancel_started: Optional[float] = None
        self.cancel_confirmed = False
        self.message: Optional[str] = None
        self.now = 0.0
        self._last_tick: Optional[float] = None
        self._pose = None

    # ------------------------------------------------------------------ commands
    def handle_command(self, intent: str, destination: Optional[str] = None):
        """A voice command from the dashboard. Returns (ok, reason)."""
        intent = (intent or "").upper()
        if intent not in TASK_INTENTS:
            return False, f"'{intent}' is not a task command"
        if self.state == ESTOPPED:
            return False, "Emergency stop is active"
        if self.state not in PTT_STATES:
            return False, "Robot is busy — voice commands are accepted only when idle or waiting"

        places = self.get_places()
        if intent == "RETURN":
            return self._start_return(automatic=False)
        if intent == "PATROL":
            route = self.cfg.patrol_route or [n for n in places if n != self.cfg.home_name]
            waypoints = [places[n] for n in route if n in places]
            if not waypoints:
                return False, "No patrol points are known"
            self._begin(Task("PATROL", self.cfg.patrol_area, "patrol", waypoints, 0))
            self._go(waypoints[0])
            return True, None

        place = self._resolve(destination, places)
        if intent == "NAVIGATE":
            if place is None:
                return False, f"Unknown place '{destination}'" if destination else "No destination given"
            if place.name == self.cfg.home_name:
                return self._start_return(automatic=False)
            self._begin(Task("NAVIGATE", place.name, "navigate"))
            self._go(place)
            return True, None
        # INSPECT
        if destination and place is None:
            return False, f"Unknown place '{destination}'"
        if place is None:  # inspect right where the robot is
            self._begin(Task("INSPECT", None, "inspect"))
            self.inspect_until = self.now + self.cfg.inspect_s
            return True, None
        self._begin(Task("INSPECT", place.name, "navigate"))
        self._go(place)
        return True, None

    def handle_cancel(self):
        """Cancel Task button. A normal interruption, not an emergency stop."""
        if self.state == ESTOPPED:
            return False, "Emergency stop is active"
        if self.state != EXECUTING:
            return False, "No task to cancel"
        self.state = CANCELLING
        self.cancel_started = self.now
        self.inspect_until = None
        self.message = None
        if self.goal_token is not None:
            self.cancel_confirmed = False
            self.nav.cancel_goal(self.goal_token)
        else:
            self.cancel_confirmed = True
        return True, None

    def set_voice_active(self, active: bool):
        """Push-to-Talk held / command being processed: pauses the WAITING countdown."""
        self.voice_active = bool(active) and self.state in PTT_STATES
        self.voice_active_since = self.now

    def on_estop(self, active: bool):
        if active:
            if self.state == ESTOPPED:
                return
            self._cancel_nav()
            self.task = None
            self.countdown_remaining = None
            self.inspect_until = None
            self.cancel_started = None
            self.voice_active = False
            self.state = ESTOPPED
            self.message = "Task cleared"
        elif self.state == ESTOPPED:
            self.task = None
            self.state = IDLE
            self.message = "Reset complete — ready for a new command"

    # ------------------------------------------------------------------ navigation feedback
    def on_nav_result(self, token, result: str):
        if token is None or token != self.goal_token:
            return  # result of an old, replaced goal
        self.goal_token = None
        if self.state == CANCELLING:
            self.cancel_confirmed = True
            return
        if self.state != EXECUTING or self.task is None:
            return
        t = self.task
        if result != "succeeded":
            target = t.waypoints[t.index].name if t.intent == "PATROL" and t.index < len(t.waypoints) else t.destination
            self._fail(f"Could not reach {target}" if target else "Navigation failed")
            return
        if t.intent == "NAVIGATE":
            self._start_waiting(None)
        elif t.intent == "INSPECT":
            t.phase = "inspect"
            self.inspect_until = self.now + self.cfg.inspect_s
        elif t.intent == "PATROL":
            t.index += 1
            if t.index >= len(t.waypoints):
                self._start_waiting(None)
            else:
                self._go(t.waypoints[t.index])
        elif t.intent == "RETURN":
            self._finish(IDLE, None)

    # ------------------------------------------------------------------ periodic
    def tick(self, now: float, stationary: bool, pose=None):
        dt = 0.0 if self._last_tick is None else max(0.0, now - self._last_tick)
        self._last_tick = now
        self.now = now
        self._pose = pose

        if self.voice_active and now - self.voice_active_since > self.cfg.voice_pause_timeout_s:
            self.voice_active = False

        if self.state == WAITING and self.countdown_remaining is not None:
            if not self.voice_active:
                self.countdown_remaining -= dt
            if self.countdown_remaining <= 0:
                self.countdown_remaining = None
                self._start_return(automatic=True)

        elif self.state == EXECUTING and self.task and self.task.phase == "inspect":
            if self.inspect_until is not None and now >= self.inspect_until:
                self.inspect_until = None
                self._start_waiting(None)

        elif self.state == CANCELLING:
            if not self.cancel_confirmed and now - self.cancel_started > self.cfg.cancel_timeout_s:
                self.cancel_confirmed = True  # Nav2 never answered; rely on the stationary check
                self.goal_token = None
            if self.cancel_confirmed and stationary:
                self.task = None
                self._start_waiting("Task cancelled")

    # ------------------------------------------------------------------ outputs
    @property
    def ptt_allowed(self) -> bool:
        return self.state in PTT_STATES

    @property
    def cancel_allowed(self) -> bool:
        return self.state == EXECUTING

    def activity(self) -> str:
        s, t = self.state, self.task
        if s == IDLE:
            return "Idle at Home" if self._at_home() else "Idle"
        if s == EXECUTING and t:
            if t.intent == "NAVIGATE":
                return f"Navigating to {t.destination}"
            if t.intent == "INSPECT":
                if t.phase == "navigate":
                    return f"Navigating to {t.destination} for inspection"
                return f"Inspecting {t.destination}" if t.destination else "Inspecting current location"
            if t.intent == "PATROL":
                nxt = t.waypoints[t.index].name if t.index < len(t.waypoints) else ""
                return f"Patrolling {t.destination}" + (f" · next: {nxt}" if nxt else "")
            if t.intent == "RETURN":
                return "Returning Home"
        if s == WAITING:
            return "Waiting"
        if s == CANCELLING:
            return "Cancelling Task"
        if s == ESTOPPED:
            return "Emergency Stop Active"
        if s == TASK_FAILED:
            return "Task failed" + (f" — {self.message}" if self.message else "")
        return s

    def snapshot(self, wall_now: Optional[float] = None) -> dict:
        """State for the dashboard. The countdown is sent as a deadline (Pi wall clock)."""
        wall_now = time.time() if wall_now is None else wall_now
        countdown = None
        if self.state == WAITING and self.countdown_remaining is not None:
            remaining = max(0.0, self.countdown_remaining)
            countdown = {
                "deadline": None if self.voice_active else round(wall_now + remaining, 3),
                "remaining_s": round(remaining, 2),
                "total_s": self.cfg.wait_s,
                "paused": self.voice_active,
            }
        task = None
        if self.task:
            task = {"intent": self.task.intent, "destination": self.task.destination,
                    "phase": self.task.phase, "automatic": self.task.automatic}
        return {
            "robot_state": self.state,
            "activity": self.activity(),
            "task": task,
            "countdown": countdown,
            "ptt_allowed": self.ptt_allowed,
            "cancel_allowed": self.cancel_allowed,
            "message": self.message,
        }

    # ------------------------------------------------------------------ helpers
    def _begin(self, task: Task):
        self.task = task
        self.state = EXECUTING
        self.countdown_remaining = None
        self.inspect_until = None
        self.voice_active = False
        self.message = None

    def _go(self, place: Place):
        self.goal_token = self.nav.send_goal(place.x, place.y, place.theta)

    def _cancel_nav(self):
        if self.goal_token is not None:
            self.nav.cancel_goal(self.goal_token)
            self.goal_token = None

    def _start_waiting(self, message):
        self.task = None
        self.state = WAITING
        self.countdown_remaining = self.cfg.wait_s
        self.inspect_until = None
        self.voice_active = False
        self.message = message

    def _start_return(self, automatic: bool):
        home = self.get_places().get(self.cfg.home_name)
        if home is None:
            self._fail("Home is not on the map")
            return (False, "Home is not on the map") if not automatic else (True, None)
        if self._at_home():
            self._finish(IDLE, None)
            return True, "Already at Home"
        self._begin(Task("RETURN", self.cfg.home_name, "navigate", automatic=automatic))
        self._go(home)
        return True, None

    def _fail(self, message):
        self._cancel_nav()
        self.task = None
        self.state = TASK_FAILED
        self.countdown_remaining = None
        self.inspect_until = None
        self.message = message

    def _finish(self, state, message):
        self.task = None
        self.state = state
        self.countdown_remaining = None
        self.message = message

    def _at_home(self) -> bool:
        home = self.get_places().get(self.cfg.home_name)
        if home is None or self._pose is None:
            return False
        return math.hypot(self._pose["x"] - home.x, self._pose["y"] - home.y) <= self.cfg.home_tolerance_m

    @staticmethod
    def _resolve(name, places) -> Optional[Place]:
        if not name:
            return None
        if name in places:
            return places[name]
        return {k.lower(): v for k, v in places.items()}.get(name.strip().lower())
