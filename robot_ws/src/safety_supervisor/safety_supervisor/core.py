"""Safety Supervisor logic, free of ROS so it can run in the mock robot and in unit tests.

Responsibilities
  * Latch EMERGENCY_STOP on request from the dashboard, the physical e-stop status
    line, or a lost dashboard heartbeat while moving.
  * Block every motor command while latched (`gate()` returns zero velocity) and tell
    the motor controller to disable output (`stop_motors` callback).
  * Tell the task manager to drop its task (`notify_task_manager` callback).
  * Only allow a reset when the physical e-stop is released, the robot is stationary,
    no hardware safety fault is active, and the STM32 confirms it released its latch.
    After a reset the robot is IDLE and stationary; the old task never resumes.

The physical e-stop works in hardware on its own. This class only *reads* its status;
nothing here can override it.
"""

from __future__ import annotations

from typing import Callable, Optional


class SafetyCore:
    def __init__(
        self,
        stop_motors: Callable[[bool], None],
        notify_task_manager: Callable[[bool], None],
        heartbeat_timeout_s: float = 1.0,
        stationary_hold_s: float = 0.3,
        release_motors: Optional[Callable[[], bool]] = None,
    ):
        self._stop_motors = stop_motors          # stop_motors(True) = latch STM32 stopped
        self._notify = notify_task_manager       # notify(True) = estop active, (False) = cleared
        # release_motors() asks the STM32 to clear its latch and returns True once it confirms.
        self._release = release_motors or (lambda: (self._stop_motors(False), True)[1])
        self.heartbeat_timeout_s = heartbeat_timeout_s
        self.stationary_hold_s = stationary_hold_s

        self.active = False
        self.source: Optional[str] = None
        self.physical_engaged = False
        self.controller_ok = True
        self.moving = False
        self._still_since: Optional[float] = 0.0
        self.motors_stopped = True
        self.last_heartbeat: Optional[float] = None
        self.now = 0.0

    # ------------------------------------------------------------------ requests
    def request_estop(self, source: str = "dashboard") -> dict:
        if not self.active:
            self.active = True
            self.source = source
            self._stop_motors(True)
            self._notify(True)
        return {"ok": True, "latched": True, "motors_stopped": self.motors_stopped}

    def request_reset(self) -> dict:
        if not self.active:
            return {"ok": True, "reason": "Emergency stop was not active"}
        reason = self.reset_blocked_reason()
        if reason:
            return {"ok": False, "reason": reason}
        if not self._release():
            self._stop_motors(True)  # keep the drive latched
            return {"ok": False, "reason": "STM32 did not confirm the reset — motors stay latched"}
        self.active = False
        self.source = None
        self._notify(False)
        return {"ok": True, "reason": None}

    def reset_blocked_reason(self) -> Optional[str]:
        if self.physical_engaged:
            return "Physical E-STOP is engaged — release it on the robot first"
        if not self.motors_stopped:
            return "Robot is still moving"
        if not self.controller_ok:
            return "Hardware safety fault is active (motor controller not healthy)"
        return None

    # ------------------------------------------------------------------ inputs
    def heartbeat(self):
        self.last_heartbeat = self.now

    def set_physical(self, engaged: bool):
        self.physical_engaged = bool(engaged)
        if self.physical_engaged:
            self.request_estop("physical")

    def set_controller_ok(self, ok: bool):
        self.controller_ok = bool(ok)

    def tick(self, now: float, speed: float, moving_threshold: float = 0.02):
        self.now = now
        self.moving = abs(speed) > moving_threshold
        if self.moving:
            self._still_since = None
        elif self._still_since is None:
            self._still_since = now
        self.motors_stopped = self._still_since is not None and now - self._still_since >= self.stationary_hold_s

        if (
            not self.active
            and self.moving
            and self.last_heartbeat is not None
            and now - self.last_heartbeat > self.heartbeat_timeout_s
        ):
            self.request_estop("comms_loss")

    def gate(self, linear: float, angular: float):
        """Filter a velocity command. Zero while latched."""
        if self.active or self.physical_engaged:
            return 0.0, 0.0
        return linear, angular

    def snapshot(self) -> dict:
        reason = self.reset_blocked_reason() if self.active else None
        return {
            "active": self.active,
            "source": self.source,
            "physical_engaged": self.physical_engaged,
            "motors_stopped": self.motors_stopped,
            "reset_allowed": self.active and reason is None,
            "reset_blocked_reason": reason,
        }
