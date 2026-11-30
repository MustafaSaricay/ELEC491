"""Vehicle state machine: turns app messages into throttle / steering setpoints.

Pure logic (no I/O, time passed in) so it can be unit-tested.

States
  IDLE       stopped, accepts any command
  MANUAL     driven from the app's manual controls (development only)
  PARKING    autonomy task "park" running
  SUMMONING  autonomy task "summon" running
  ESTOP      latched stop; only "reset" leaves it

Safety rules enforced here
  - app heartbeat missing  -> stop (rule 2); the reason is kept in `fault`
  - app disconnected       -> stop immediately
  - manual input missing   -> throttle 0, back to IDLE
  - manual input is ignored while an autonomy task runs: press STOP first
"""

from __future__ import annotations

import math
from enum import Enum

from .autonomy import Autonomy, AutonomyError

INFO, WARN, ERROR = "info", "warn", "error"


class State(str, Enum):
    IDLE = "IDLE"
    MANUAL = "MANUAL"
    PARKING = "PARKING"
    SUMMONING = "SUMMONING"
    ESTOP = "ESTOP"


MOVING = (State.MANUAL, State.PARKING, State.SUMMONING)


def _num(x, lo: float, hi: float) -> float:
    try:
        v = float(x)
    except (TypeError, ValueError):
        return 0.0
    return min(max(v, lo), hi) if math.isfinite(v) else 0.0


class Vehicle:
    def __init__(self, cfg: dict, autonomy: Autonomy | None = None):
        self.cfg = cfg
        self.autonomy = autonomy or Autonomy()
        self.state = State.IDLE
        self.fault: str | None = None
        self.events: list[tuple[str, str]] = []
        self.hb_stamp: float | None = None
        self.drive = (0.0, 0.0)
        self.drive_stamp = -math.inf
        self.out = (0.0, 0.0)
        self._last_ignored_warn = -math.inf
        self.control_ok = True

    # ---- inputs -------------------------------------------------------------

    def event(self, level: str, msg: str) -> None:
        self.events.append((level, msg))

    def on_heartbeat(self, now: float) -> None:
        self.hb_stamp = now

    def on_disconnect(self) -> None:
        self.hb_stamp = None
        if self.state in MOVING:
            self._stop("App disconnected: vehicle stopped")

    def on_drive(self, throttle, steer, now: float) -> None:
        if not self.cfg["server"]["allow_manual"]:
            return self._rate_limited_warn(now, "Manual driving is disabled on the vehicle")
        if self.state in (State.PARKING, State.SUMMONING):
            return self._rate_limited_warn(now, "Autonomy task running: press STOP before driving manually")
        if self.state == State.ESTOP:
            return self._rate_limited_warn(now, "E-stop is latched: press RESET first")
        self.drive = (_num(throttle, -1, 1), _num(steer, -1, 1))
        self.drive_stamp = now
        if self.state == State.IDLE:
            self.state = State.MANUAL
            self.fault = None

    def on_command(self, cmd: str, msg: dict, now: float) -> None:
        if cmd == "estop":
            self.autonomy.cancel()
            self.state = State.ESTOP
            self.event(WARN, "E-STOP latched")
        elif cmd == "stop":
            if self.state == State.ESTOP:
                return
            if self.state in (State.PARKING, State.SUMMONING):
                self.autonomy.cancel()
            self.state = State.IDLE
            self.fault = None
            self.event(INFO, "Stopped")
        elif cmd == "reset":
            if self.state != State.ESTOP:
                return
            if not self.control_ok:
                return self.event(ERROR, "Motor control process is down: restart the server")
            self.state = State.IDLE
            self.fault = None
            self.event(INFO, "E-stop released")
        elif cmd in ("park", "summon"):
            self._start_task(cmd, msg.get("target"))
        else:
            self.event(WARN, f"Unknown command '{cmd}'")

    def on_control_failure(self) -> None:
        if not self.control_ok:
            return
        self.control_ok = False
        self.autonomy.cancel()
        self.state = State.ESTOP
        self.fault = "Motor control process stopped"
        self.event(ERROR, self.fault)

    # ---- periodic -----------------------------------------------------------

    def tick(self, now: float) -> tuple[float, float, bool]:
        """Advance the state machine; return (throttle, steer, estop) for the control process."""
        s = self.cfg["server"]
        hb_ok = self.hb_stamp is not None and now - self.hb_stamp <= s["heartbeat_timeout_s"]
        if self.state in MOVING and not hb_ok:
            self._stop("App heartbeat lost: vehicle stopped")

        throttle, steer = 0.0, self.out[1]
        if self.state == State.MANUAL:
            if now - self.drive_stamp > s["drive_timeout_s"]:
                self.state = State.IDLE
                self.drive = (0.0, 0.0)
            else:
                lim = self.cfg["control"]["manual_max_throttle"]
                throttle, steer = self.drive[0] * lim, self.drive[1]
        elif self.state in (State.PARKING, State.SUMMONING):
            step = self.autonomy.step(now)
            if step.error:
                self._stop(f"{self.state.value.capitalize()} aborted: {step.error}")
            elif step.finished:
                done = "Parked" if self.state == State.PARKING else "Arrived at summon point"
                self.state = State.IDLE
                self.event(INFO, done)
            else:
                throttle, steer = _num(step.throttle, -1, 1), _num(step.steer, -1, 1)
        if self.state == State.IDLE:
            steer = 0.0
        self.out = (throttle, steer)
        return throttle, steer, self.state == State.ESTOP

    def status(self) -> dict:
        return {
            "type": "status",
            "state": self.state.value,
            "fault": self.fault,
            "manual_allowed": self.cfg["server"]["allow_manual"],
            "autonomy_available": self.autonomy.available,
            "pose": self.autonomy.pose(),
            "battery_v": None,
        }

    # ---- helpers ------------------------------------------------------------

    def _start_task(self, task: str, target) -> None:
        if self.state == State.ESTOP:
            return self.event(WARN, "E-stop is latched: press RESET first")
        if target is not None:
            if not (isinstance(target, list) and len(target) == 3):
                return self.event(ERROR, "target must be [x_m, y_m, yaw_deg]")
            target = [_num(v, -1e3, 1e3) for v in target]
        if self.state in (State.PARKING, State.SUMMONING):
            self.autonomy.cancel()
        try:
            self.autonomy.start(task, target)
        except AutonomyError as e:
            self.state = State.IDLE
            return self.event(ERROR, str(e))
        self.state = State.PARKING if task == "park" else State.SUMMONING
        self.fault = None
        self.event(INFO, "Parking..." if task == "park" else "Summoning...")

    def _stop(self, reason: str) -> None:
        if self.state in (State.PARKING, State.SUMMONING):
            self.autonomy.cancel()
        self.state = State.IDLE
        self.drive = (0.0, 0.0)
        self.fault = reason
        self.event(WARN, reason)

    def _rate_limited_warn(self, now: float, msg: str) -> None:
        if now - self._last_ignored_warn > 2.0:
            self._last_ignored_warn = now
            self.event(WARN, msg)
