import pytest

from carlink.autonomy import Autonomy, Step
from carlink.config import load_config
from carlink.control import next_throttle
from carlink.hardware import steer_to_us, throttle_to_duty
from carlink.vehicle import State, Vehicle


def make(**server):
    cfg = load_config(overrides={"server": server} if server else None)
    return Vehicle(cfg), cfg


def test_manual_drive_scaled_and_times_out():
    v, cfg = make()
    v.on_heartbeat(0.0)
    v.on_drive(1.0, -0.5, 0.0)
    assert v.state == State.MANUAL
    thr, steer, estop = v.tick(0.05)
    assert thr == cfg["control"]["manual_max_throttle"] and steer == -0.5 and not estop
    v.on_heartbeat(0.3)
    thr, _, _ = v.tick(0.4)  # drive input 0.4 s old > drive_timeout_s
    assert thr == 0.0 and v.state == State.IDLE


def test_heartbeat_loss_stops_and_reports_fault():
    v, _ = make()
    v.on_heartbeat(0.0)
    v.on_drive(1.0, 0.0, 0.55)
    thr, _, _ = v.tick(0.6)  # heartbeat 0.6 s old > 0.5 s
    assert thr == 0.0 and v.state == State.IDLE
    assert "heartbeat" in v.fault.lower()


def test_disconnect_stops_immediately():
    v, _ = make()
    v.on_heartbeat(0.0)
    v.on_drive(1.0, 0.0, 0.0)
    v.on_disconnect()
    assert v.state == State.IDLE and v.tick(0.01)[0] == 0.0


def test_estop_latches_until_reset():
    v, _ = make()
    v.on_heartbeat(0.0)
    v.on_command("estop", {}, 0.0)
    v.on_drive(1.0, 0.0, 0.0)
    v.on_command("stop", {}, 0.0)
    assert v.tick(0.01) == (0.0, 0.0, True)
    v.on_command("reset", {}, 0.0)
    assert v.state == State.IDLE and v.tick(0.02)[2] is False


def test_manual_disabled_in_final_build():
    v, _ = make(allow_manual=False)
    v.on_heartbeat(0.0)
    v.on_drive(1.0, 1.0, 0.0)
    assert v.state == State.IDLE and v.events


def test_park_rejected_by_placeholder_autonomy():
    v, _ = make()
    v.on_command("park", {}, 0.0)
    assert v.state == State.IDLE
    assert v.events[-1][0] == "error"


class FakeAutonomy(Autonomy):
    available = True

    def __init__(self):
        self.started = self.cancelled = None
        self.steps = 0

    def start(self, task, target):
        self.started = (task, target)

    def step(self, now):
        self.steps += 1
        return Step(0.3, 0.1, finished=self.steps > 3)

    def cancel(self):
        self.cancelled = True


def test_autonomy_task_runs_blocks_manual_and_finishes():
    cfg = load_config()
    auto = FakeAutonomy()
    v = Vehicle(cfg, auto)
    v.on_heartbeat(0.0)
    v.on_command("summon", {"target": [1.0, 0.5, 90]}, 0.0)
    assert v.state == State.SUMMONING and auto.started == ("summon", [1.0, 0.5, 90.0])
    v.on_drive(-1.0, 0.0, 0.0)  # ignored while a task runs
    assert v.tick(0.01)[:2] == (0.3, 0.1)
    for t in (0.02, 0.03, 0.04):
        v.tick(t)
    assert v.state == State.IDLE and v.events[-1][1] == "Arrived at summon point"


def test_stop_cancels_task():
    auto = FakeAutonomy()
    v = Vehicle(load_config(), auto)
    v.on_heartbeat(0.0)
    v.on_command("park", {}, 0.0)
    v.on_command("stop", {}, 0.0)
    assert auto.cancelled and v.state == State.IDLE


def test_slew_limiter():
    assert next_throttle(0.0, 1.0, 0.1) == 0.1
    assert next_throttle(0.5, 0.1, 0.1) == 0.1     # slowing down is instant
    assert next_throttle(0.3, -0.5, 0.1) == -0.1   # reversing: drop to zero, then ramp
    assert next_throttle(-0.05, -0.5, 0.1) == pytest.approx(-0.15)


def test_actuator_mapping():
    s = load_config()["steering"]
    assert steer_to_us(0, s) == s["center_us"]
    assert steer_to_us(1, s) == s["left_us"] and steer_to_us(-1, s) == s["right_us"]
    assert throttle_to_duty(0, 0.15) == 0.0
    assert throttle_to_duty(1e-2, 0.15) > 0.15 and throttle_to_duty(-1, 0.15) == 1.0
