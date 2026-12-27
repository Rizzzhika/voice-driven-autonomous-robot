"""Tests for the shared task state machine and Safety Supervisor logic."""

import os
import sys

ROOT = os.path.join(os.path.dirname(__file__), "..")
sys.path.insert(0, os.path.join(ROOT, "robot_ws", "src", "task_manager"))
sys.path.insert(0, os.path.join(ROOT, "robot_ws", "src", "safety_supervisor"))

from safety_supervisor.core import SafetyCore  # noqa: E402
from task_manager.core import Config, Place, TaskCore  # noqa: E402


class FakeNav:
    def __init__(self):
        self.token = 0
        self.goals = []
        self.cancelled = []

    def send_goal(self, x, y, th):
        self.token += 1
        self.goals.append((self.token, x, y))
        return self.token

    def cancel_goal(self, token):
        self.cancelled.append(token)


PLACES = {
    "Home": Place("Home", 0, 0),
    "Lab 2": Place("Lab 2", 5, 0),
    "Table A": Place("Table A", 2, 2),
}


def make(**cfg):
    nav = FakeNav()
    core = TaskCore(nav, lambda: PLACES, Config(**cfg))
    core.tick(0.0, True, {"x": 0, "y": 0, "theta": 0})
    return core, nav


def run(core, t0, t1, stationary=True, pose=None, step=0.1):
    t = t0
    while t < t1 - 1e-9:
        t = round(t + step, 6)
        core.tick(t, stationary, pose or {"x": 3, "y": 3, "theta": 0})
    return t


def test_navigate_then_wait_then_return_home():
    core, nav = make()
    assert core.ptt_allowed
    assert core.handle_command("NAVIGATE", "lab 2") == (True, None)
    assert core.state == "EXECUTING" and core.activity() == "Navigating to Lab 2"
    assert not core.ptt_allowed and core.cancel_allowed
    core.on_nav_result(nav.token, "succeeded")
    assert core.state == "WAITING" and core.ptt_allowed and not core.cancel_allowed
    run(core, 0, 9.5)
    assert core.state == "WAITING"
    run(core, 9.5, 10.2)
    assert core.state == "EXECUTING" and core.activity() == "Returning Home"
    assert core.task.automatic
    assert not core.ptt_allowed      # spec: Push-to-Talk disabled while returning home
    assert core.cancel_allowed       # automatic return can be cancelled
    core.on_nav_result(nav.token, "succeeded")
    assert core.state == "IDLE"


def test_countdown_is_sent_as_deadline():
    core, nav = make()
    core.handle_command("NAVIGATE", "Lab 2")
    core.on_nav_result(nav.token, "succeeded")
    run(core, 0, 3)
    c = core.snapshot(wall_now=1000.0)["countdown"]
    assert abs(c["deadline"] - 1007.0) < 0.15 and not c["paused"]


def test_commands_rejected_while_executing_and_returning():
    core, nav = make()
    core.handle_command("NAVIGATE", "Lab 2")
    ok, reason = core.handle_command("PATROL")
    assert not ok and "busy" in reason
    run(core, 0, 0.1)
    core.on_nav_result(nav.token, "succeeded")
    run(core, 0.1, 10.5)  # countdown expires -> automatic return
    assert core.activity() == "Returning Home"
    assert core.handle_command("NAVIGATE", "Table A")[0] is False


def test_stop_and_cancel_are_not_voice_commands():
    core, _ = make()
    core.handle_command("NAVIGATE", "Lab 2")
    assert core.handle_command("STOP")[0] is False
    assert core.handle_command("CANCEL")[0] is False
    assert core.state == "EXECUTING"


def test_cancel_waits_for_nav_confirm_and_stationary_then_fresh_wait():
    core, nav = make()
    core.handle_command("NAVIGATE", "Lab 2")
    assert core.handle_cancel() == (True, None)
    assert core.state == "CANCELLING" and not core.ptt_allowed and not core.cancel_allowed
    run(core, 0, 1, stationary=False)
    assert core.state == "CANCELLING"            # no confirmation yet
    core.on_nav_result(nav.token, "canceled")
    run(core, 1, 2, stationary=False)
    assert core.state == "CANCELLING"            # still moving
    run(core, 2, 2.1, stationary=True)
    assert core.state == "WAITING" and core.ptt_allowed
    assert core.snapshot()["countdown"]["remaining_s"] > 9.5


def test_voice_pauses_countdown_and_invalid_command_resumes_it():
    core, nav = make()
    core.handle_command("NAVIGATE", "Lab 2")
    core.on_nav_result(nav.token, "succeeded")
    run(core, 0, 2)
    core.set_voice_active(True)
    run(core, 2, 6)
    snap = core.snapshot()["countdown"]
    assert snap["paused"] and snap["deadline"] is None and abs(snap["remaining_s"] - 8.0) < 0.15
    core.set_voice_active(False)   # invalid / no command -> remaining time resumes
    run(core, 6, 9)
    assert abs(core.snapshot()["countdown"]["remaining_s"] - 5.0) < 0.15


def test_valid_command_while_waiting_starts_new_task():
    core, nav = make()
    core.handle_command("NAVIGATE", "Lab 2")
    core.on_nav_result(nav.token, "succeeded")
    core.set_voice_active(True)
    assert core.handle_command("INSPECT", "Table A")[0]
    assert core.state == "EXECUTING" and core.snapshot()["countdown"] is None


def test_inspect_navigates_then_inspects_then_waits():
    core, nav = make(inspect_s=3)
    core.handle_command("INSPECT", "Table A")
    assert core.activity().startswith("Navigating to Table A")
    core.on_nav_result(nav.token, "succeeded")
    assert core.activity() == "Inspecting Table A"
    run(core, 0, 3.2)
    assert core.state == "WAITING"


def test_navigation_failure_gives_task_failed():
    core, nav = make()
    core.handle_command("NAVIGATE", "Lab 2")
    core.on_nav_result(nav.token, "failed")
    assert core.state == "TASK_FAILED" and "Lab 2" in core.activity()
    assert core.ptt_allowed and not core.cancel_allowed
    assert core.snapshot()["countdown"] is None


def test_estop_clears_everything_and_reset_goes_idle():
    core, nav = make()
    core.handle_command("PATROL")
    core.on_estop(True)
    assert core.state == "ESTOPPED" and core.task is None
    assert nav.cancelled
    assert not core.ptt_allowed and not core.cancel_allowed
    assert core.handle_command("NAVIGATE", "Lab 2")[0] is False
    core.on_estop(False)
    assert core.state == "IDLE" and core.task is None


def test_safety_latch_and_reset_rules():
    disabled, notified = [], []
    s = SafetyCore(disabled.append, notified.append)
    s.tick(0.0, 0.3)
    ack = s.request_estop()
    assert ack["ok"] and ack["latched"] and not ack["motors_stopped"]
    assert disabled == [True] and notified == [True]
    assert s.gate(0.3, 0.1) == (0.0, 0.0)
    assert not s.request_reset()["ok"]           # still moving
    s.tick(1.0, 0.0)
    s.tick(1.4, 0.0)
    assert s.motors_stopped
    s.set_physical(True)
    r = s.request_reset()
    assert not r["ok"] and "Physical" in r["reason"]
    s.set_physical(False)
    assert s.request_reset()["ok"] and not s.active
    assert disabled == [True, False] and notified == [True, False]


def test_watchdog_stops_on_lost_heartbeat_while_moving():
    s = SafetyCore(lambda d: None, lambda a: None, heartbeat_timeout_s=1.0)
    s.tick(0.0, 0.3)
    s.heartbeat()
    s.tick(0.5, 0.3)
    assert not s.active
    s.tick(1.6, 0.3)
    assert s.active and s.source == "comms_loss"


def test_reset_requires_stm32_confirmation():
    latched = []
    s = SafetyCore(latched.append, lambda a: None, release_motors=lambda: False)
    s.tick(0.0, 0.0)
    s.tick(0.5, 0.0)
    s.request_estop()
    r = s.request_reset()
    assert not r["ok"] and "STM32" in r["reason"] and s.active
    assert latched[-1] is True  # drive stays latched


def test_hardware_fault_blocks_reset():
    s = SafetyCore(lambda d: None, lambda a: None)
    s.tick(0.0, 0.0)
    s.tick(0.5, 0.0)
    s.request_estop()
    s.set_controller_ok(False)
    r = s.request_reset()
    assert not r["ok"] and "fault" in r["reason"]
