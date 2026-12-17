"""Low-level control process (CLAUDE.md rule 1: real-time separation).

The server process writes setpoints into shared memory; this process owns the
PWM / GPIO hardware and applies them at a fixed rate with its own watchdog:
- setpoint older than `cmd_timeout_s` (server hung or dead) -> motor off
- e-stop flag set -> motor off immediately
- parent process gone -> motor off and exit
- |throttle| may only grow at `throttle_slew_per_s`; reductions are instant.

- hardware link unhealthy (ESP32 not answering) -> throttle 0

The hardware is either the Pi's own PWM / GPIO (hardware.py) or the ESP32
midlayer over USB serial (esp32.py), chosen by [esp32] enabled.

Later the encoder interrupts and the speed PID belong here as well.
"""

from __future__ import annotations

import logging
import multiprocessing as mp
import os
import signal
import time

log = logging.getLogger("carlink.control")

# Shared array layout (doubles).
CMD_THROTTLE, CMD_STEER, CMD_STAMP, CMD_ESTOP = 0, 1, 2, 3
OUT_THROTTLE, OUT_STEER, OUT_STALE, OUT_STAMP, OUT_OVERRUNS, OUT_READY = 4, 5, 6, 7, 8, 9
OUT_HW_OK, OUT_HW_RESETS = 10, 11
SHM_SIZE = 12


def _clamp(x: float, lim: float) -> float:
    return max(-lim, min(lim, x))


def next_throttle(current: float, target: float, max_step: float) -> float:
    """Slew limiter: moving toward zero is instant (a reversal drops to zero first),
    moving away from it is rate-limited."""
    if current * target < 0:
        current = 0.0
    if abs(target) <= abs(current):
        return target
    if target > current:
        return min(target, current + max_step)
    return max(target, current - max_step)


def _set_realtime(priority: int) -> None:
    if priority <= 0:
        return
    try:
        os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(priority))
        log.info("control loop running SCHED_FIFO priority %d", priority)
    except (PermissionError, AttributeError, OSError) as e:
        log.warning("could not get real-time priority (%s); running at normal priority", e)
        try:
            os.nice(-10)
        except OSError:
            pass


def control_main(shm, stop_event, cfg: dict, mock: bool, log_level: int) -> None:
    logging.basicConfig(level=log_level, format="%(asctime)s %(name)s %(levelname)s %(message)s")
    c = cfg["control"]
    parent = os.getppid()
    # Hardware PWM keeps running after the process exits, so every way out of
    # this function must pass through the `finally` below. Ctrl-C is left to the
    # server (it sets stop_event); SIGTERM ends the loop cleanly.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, lambda *_: stop_event.set())
    _set_realtime(c["realtime_priority"])

    from .hardware import Hardware, MockHardware

    if mock:
        hw = MockHardware(cfg)
    elif cfg["esp32"]["enabled"]:
        from .esp32 import EspHardware

        hw = EspHardware(cfg)
    else:
        hw = Hardware(cfg)
    period = 1.0 / c["rate_hz"]
    throttle = 0.0
    overruns = 0
    next_t = time.monotonic()
    with shm.get_lock():
        shm[OUT_READY] = 1.0
    try:
        while not stop_event.is_set() and os.getppid() == parent:
            now = time.monotonic()
            with shm.get_lock():
                cmd_t, cmd_s, stamp, estop = shm[CMD_THROTTLE], shm[CMD_STEER], shm[CMD_STAMP], shm[CMD_ESTOP]
            stale = now - stamp > c["cmd_timeout_s"]
            # An unhealthy ESP32 link has already stopped the motor (its watchdog):
            # restart from zero so the slew limiter ramps up again once it is back.
            hw_ok = getattr(hw, "healthy", True)
            if estop or stale or not hw_ok:
                throttle = 0.0
            else:
                target = _clamp(cmd_t, c["max_throttle"])
                throttle = next_throttle(throttle, target, c["throttle_slew_per_s"] * period)
            steer = _clamp(cmd_s, 1.0)
            hw.apply(throttle, steer)
            with shm.get_lock():
                shm[OUT_THROTTLE], shm[OUT_STEER] = throttle, steer
                shm[OUT_STALE], shm[OUT_STAMP], shm[OUT_OVERRUNS] = float(stale), now, overruns
                shm[OUT_HW_OK], shm[OUT_HW_RESETS] = float(hw_ok), getattr(hw, "resets", 0)
            next_t += period
            delay = next_t - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                overruns += 1
                next_t = time.monotonic()
    finally:
        hw.apply(0.0, 0.0)
        hw.close()


class ControlLink:
    """Server-side handle on the control process."""

    def __init__(self, cfg: dict, mock: bool):
        self.cfg, self.mock = cfg, mock
        self._forced_off = False
        ctx = mp.get_context("spawn")
        self.shm = ctx.Array("d", SHM_SIZE)
        self.stop_event = ctx.Event()
        self.proc = ctx.Process(
            target=control_main,
            args=(self.shm, self.stop_event, cfg, mock, logging.getLogger().level),
            name="carlink-control",
            daemon=True,
        )

    def start(self, timeout: float = 10.0) -> None:
        self.proc.start()
        deadline = time.monotonic() + timeout
        while self.shm[OUT_READY] == 0.0:
            if not self.proc.is_alive():
                raise RuntimeError("control process failed to start (see log above)")
            if time.monotonic() > deadline:
                raise RuntimeError("control process did not become ready")
            time.sleep(0.02)

    def write(self, throttle: float, steer: float, estop: bool) -> None:
        with self.shm.get_lock():
            self.shm[CMD_THROTTLE] = throttle
            self.shm[CMD_STEER] = steer
            self.shm[CMD_ESTOP] = float(estop)
            self.shm[CMD_STAMP] = time.monotonic()

    def read(self) -> dict:
        with self.shm.get_lock():
            s = self.shm[:]
        return {
            "throttle": s[OUT_THROTTLE],
            "steer": s[OUT_STEER],
            "stale": bool(s[OUT_STALE]),
            "age": time.monotonic() - s[OUT_STAMP],
            "overruns": int(s[OUT_OVERRUNS]),
            "hw_ok": bool(s[OUT_HW_OK]),
            "hw_resets": int(s[OUT_HW_RESETS]),
        }

    def alive(self) -> bool:
        return self.proc.is_alive()

    def force_motor_off(self) -> None:
        """Last resort after the control process died (e.g. SIGKILL): the hardware PWM
        would otherwise keep its last duty cycle, so switch it off from here."""
        if self._forced_off or self.mock:
            return
        self._forced_off = True
        if self.cfg["esp32"]["enabled"]:
            from .esp32 import force_motor_off
        else:
            from .hardware import force_motor_off

        force_motor_off(self.cfg)

    def stop(self) -> None:
        self.write(0.0, 0.0, True)
        self.stop_event.set()
        self.proc.join(timeout=3)
        if self.proc.is_alive():
            self.proc.terminate()
            self.proc.join(timeout=1)
