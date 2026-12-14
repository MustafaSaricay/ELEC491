"""Hardware drivers: Pi 5 hardware PWM (sysfs), steering servo, DC or stepper motor driver.

Only the control process (control.py) creates these objects.
"""

from __future__ import annotations

import logging
import threading
import time
from pathlib import Path

log = logging.getLogger("carlink.hw")

PWM_ROOT = Path("/sys/class/pwm")
_forced_pins = []  # keeps emergency-disabled GPIO pins driven until process exit


def find_pwm_chip(match: str) -> int:
    """Index N of the /sys/class/pwm/pwmchipN whose device path contains `match`."""
    chips = sorted(PWM_ROOT.glob("pwmchip*")) if PWM_ROOT.exists() else []
    for chip in chips:
        if match in str(chip.resolve()):
            return int(chip.name.removeprefix("pwmchip"))
    found = ", ".join(f"{c.name} -> {c.resolve()}" for c in chips) or "none"
    raise RuntimeError(
        f"No PWM chip matching '{match}'. Is `dtoverlay=pwm-2chan` in /boot/firmware/config.txt? "
        f"Available: {found}. Set [pwm] chip explicitly in config.toml."
    )


def force_motor_off(cfg: dict) -> None:
    """Zero the motor output without owning it (used if the control process died)."""
    try:
        if cfg["motor"]["type"] == "stepper":
            en_pin = cfg["motor"]["enable_pin"]
            if en_pin >= 0:
                from gpiozero import DigitalOutputDevice

                _forced_pins.append(
                    DigitalOutputDevice(en_pin, initial_value=bool(cfg["motor"]["enable_active_low"]))
                )
            log.error("control process died: stepper driver disabled")
            return
        chip = cfg["pwm"]["chip"]
        if chip < 0:
            chip = find_pwm_chip(cfg["pwm"]["chip_match"])
        ch = PWM_ROOT / f"pwmchip{chip}" / f"pwm{cfg['motor']['pwm_channel']}"
        (ch / "duty_cycle").write_text("0")
        (ch / "enable").write_text("0")
        log.error("control process died: motor PWM forced off")
    except (OSError, RuntimeError) as e:
        log.critical("control process died and the motor could NOT be switched off: %s", e)


class SysfsPWM:
    """One hardware PWM channel driven through /sys/class/pwm."""

    def __init__(self, chip: int, channel: int, frequency_hz: float):
        base = PWM_ROOT / f"pwmchip{chip}"
        self.dir = base / f"pwm{channel}"
        if not self.dir.exists():
            (base / "export").write_text(str(channel))
        # udev fixes the permissions of a freshly exported channel asynchronously.
        deadline = time.monotonic() + 2.0
        while True:
            try:
                self._write("duty_cycle", 0)
                break
            except (PermissionError, FileNotFoundError):
                if time.monotonic() > deadline:
                    raise
                time.sleep(0.05)
        self.period_ns = round(1e9 / frequency_hz)
        self._write("period", self.period_ns)
        self._write("duty_cycle", 0)
        self._write("enable", 1)
        self._last = 0

    def _write(self, name: str, value: int) -> None:
        (self.dir / name).write_text(str(int(value)))

    def set_duty_ns(self, ns: float) -> None:
        ns = int(min(max(ns, 0), self.period_ns))
        if ns != self._last:
            self._write("duty_cycle", ns)
            self._last = ns

    def set_fraction(self, f: float) -> None:
        self.set_duty_ns(f * self.period_ns)

    def close(self) -> None:
        try:
            self._write("duty_cycle", 0)
            self._write("enable", 0)
        except OSError as e:
            log.warning("PWM close failed: %s", e)


def steer_to_us(steer: float, cfg: dict) -> float:
    """steer in [-1, 1], +1 = full left. Piecewise linear around the calibrated centre."""
    steer = min(max(steer, -1.0), 1.0)
    c = cfg["center_us"]
    end = cfg["left_us"] if steer >= 0 else cfg["right_us"]
    return c + abs(steer) * (end - c)


def throttle_to_duty(throttle: float, min_duty: float) -> float:
    """|throttle| in (0, 1] -> duty in [min_duty, 1], compensating the motor dead zone."""
    a = min(abs(throttle), 1.0)
    return 0.0 if a < 1e-3 else min_duty + (1.0 - min_duty) * a


def throttle_to_sps(throttle: float, min_sps: float, max_sps: float) -> float:
    """throttle in [-1, 1] -> signed steps/sec in [min_sps, max_sps], or 0 in deadband."""
    a = min(abs(throttle), 1.0)
    if a < 1e-3:
        return 0.0
    sps = min_sps + (max_sps - min_sps) * a
    return sps if throttle > 0 else -sps


class StepperDriver:
    """Non-blocking STEP/DIR/EN stepper driver running in a background thread."""

    def __init__(self, cfg: dict):
        from gpiozero import DigitalOutputDevice  # Pi-only dependency

        self.cfg = cfg
        self._active_low = bool(cfg["enable_active_low"])
        self.step = DigitalOutputDevice(cfg["step_pin"], initial_value=False)
        self.direction = DigitalOutputDevice(cfg["dir_pin"], initial_value=False)
        en_pin = cfg["enable_pin"]
        # Start with the driver disabled (HIGH when active-low)
        self.enable = (
            DigitalOutputDevice(en_pin, initial_value=self._active_low)
            if en_pin >= 0
            else None
        )

        self._lock = threading.Lock()
        self._target_sps = 0.0
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="carlink-stepper", daemon=True)
        self._thread.start()

    def _set_enabled(self, on: bool) -> None:
        if self.enable is not None:
            self.enable.value = (not on) if self._active_low else on

    def set_speed(self, steps_per_sec: float) -> None:
        with self._lock:
            self._target_sps = steps_per_sec
        if steps_per_sec != 0.0:
            self._wake.set()

    def _run(self) -> None:
        next_t = time.perf_counter()
        was_stopped = True
        while not self._stop.is_set():
            with self._lock:
                sps = self._target_sps

            if sps == 0.0:
                self.step.off()
                self._set_enabled(bool(self.cfg["hold_on_stop"]))
                was_stopped = True
                self._wake.wait(timeout=0.05)
                self._wake.clear()
                continue

            if was_stopped:
                self._set_enabled(True)
                next_t = time.perf_counter()
                was_stopped = False

            self.direction.value = sps > 0
            half_period = 0.5 / abs(sps)

            self.step.on()
            next_t += half_period
            delay = next_t - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                next_t = time.perf_counter()

            self.step.off()
            next_t += half_period
            delay = next_t - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                next_t = time.perf_counter()

    def close(self) -> None:
        self.set_speed(0.0)
        self._stop.set()
        self._wake.set()
        self._thread.join(timeout=1.0)
        self.step.off()
        self._set_enabled(False)
        for p in (self.step, self.direction, self.enable):
            if p is not None:
                p.close()


class _ApplyLog:
    """Debug-logs the applied throttle / steering, only when they change (the loop runs at 50 Hz)."""

    def __init__(self, cfg: dict):
        self.cfg = cfg
        self.last = (None, None)

    def __call__(self, throttle: float, steer: float) -> None:
        now = (round(throttle, 2), round(steer, 2))
        if now == self.last or not log.isEnabledFor(logging.DEBUG):
            return
        self.last = now
        us = steer_to_us(steer, self.cfg["steering"])
        m = self.cfg["motor"]
        if m["type"] == "stepper":
            sps = throttle_to_sps(throttle, m["min_steps_per_sec"], m["max_steps_per_sec"])
            log.debug("apply throttle=%+.2f (%+.0f steps/s) steer=%+.2f (%.0f us)", throttle, sps, steer, us)
        else:
            duty = throttle_to_duty(throttle, m["min_duty"])
            log.debug("apply throttle=%+.2f (duty %.2f) steer=%+.2f (%.0f us)", throttle, duty, steer, us)


class Hardware:
    """Real servo + motor driver (DC or STEP/DIR/EN stepper)."""

    def __init__(self, cfg: dict):
        from gpiozero import DigitalOutputDevice  # Pi-only dependency

        chip = cfg["pwm"]["chip"]
        if chip < 0:
            chip = find_pwm_chip(cfg["pwm"]["chip_match"])
        self.s_cfg, self.m_cfg = cfg["steering"], cfg["motor"]
        self.servo = SysfsPWM(chip, self.s_cfg["pwm_channel"], self.s_cfg["frequency_hz"])

        self.motor = None
        self.in1 = self.in2 = self.stby = None
        self.stepper = None

        if self.m_cfg["type"] == "stepper":
            self.stepper = StepperDriver(self.m_cfg)
        elif self.m_cfg["type"] == "dc":
            self.motor = SysfsPWM(chip, self.m_cfg["pwm_channel"], self.m_cfg["frequency_hz"])

            def pin(n):
                return DigitalOutputDevice(n, initial_value=False) if n >= 0 else None

            self.in1 = pin(self.m_cfg["in1_pin"])
            self.in2 = pin(self.m_cfg["in2_pin"])
            self.stby = pin(self.m_cfg["standby_pin"])
            if self.stby:
                self.stby.on()
        else:
            raise ValueError(f"unknown motor type: {self.m_cfg['type']!r}")

        log.info("hardware ready on pwmchip%d (motor=%s)", chip, self.m_cfg["type"])
        log.info("steering: centre %d us, full left %d us, full right %d us",
                 self.s_cfg["center_us"], self.s_cfg["left_us"], self.s_cfg["right_us"])
        self._log_apply = _ApplyLog(cfg)

    def apply(self, throttle: float, steer: float) -> None:
        self._log_apply(throttle, steer)
        self.servo.set_duty_ns(steer_to_us(steer, self.s_cfg) * 1000)
        m = self.m_cfg
        if m["invert"]:
            throttle = -throttle

        if self.stepper is not None:
            sps = throttle_to_sps(throttle, m["min_steps_per_sec"], m["max_steps_per_sec"])
            self.stepper.set_speed(sps)
            return

        duty = throttle_to_duty(throttle, m["min_duty"])
        if duty == 0.0:
            # Brake = both inputs high with the enable on; needs a two-input driver.
            brake = bool(m["brake_on_stop"] and self.in1 and self.in2)
            self._dir(brake, brake)
            self.motor.set_fraction(1.0 if brake else 0.0)
        else:
            self._dir(throttle > 0, throttle < 0)
            self.motor.set_fraction(duty)

    def _dir(self, a: bool, b: bool) -> None:
        if self.in1:
            self.in1.value = a
        if self.in2:
            self.in2.value = b

    def close(self) -> None:
        if self.stepper is not None:
            self.stepper.close()
        if self.motor is not None:
            self.motor.set_fraction(0.0)
            self._dir(False, False)
        self.servo.set_duty_ns(self.s_cfg["center_us"] * 1000)
        time.sleep(0.2)  # let the servo reach centre before the pulse stops
        if self.motor is not None:
            self.motor.close()
        self.servo.close()
        for p in (self.in1, self.in2, self.stby):
            if p:
                p.off()
                p.close()


class MockHardware:
    """Stands in for the car on a laptop: logs the commands it would apply."""

    def __init__(self, cfg: dict):
        self.cfg = cfg
        self._log_apply = _ApplyLog(cfg)
        log.info("mock hardware (no GPIO / PWM is touched)")

    def apply(self, throttle: float, steer: float) -> None:
        self._log_apply(throttle, steer)

    def close(self) -> None:
        log.info("mock hardware closed")

