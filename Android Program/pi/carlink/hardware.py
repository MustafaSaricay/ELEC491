"""Hardware drivers: Pi 5 hardware PWM (sysfs), steering servo, DC motor driver.

Only the control process (control.py) creates these objects.
"""

from __future__ import annotations

import logging
import time
from pathlib import Path

log = logging.getLogger("carlink.hw")

PWM_ROOT = Path("/sys/class/pwm")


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
    """Zero the motor PWM channel without owning it (used if the control process died)."""
    try:
        chip = cfg["pwm"]["chip"]
        if chip < 0:
            chip = find_pwm_chip(cfg["pwm"]["chip_match"])
        ch = PWM_ROOT / f"pwmchip{chip}" / f"pwm{cfg['motor']['pwm_channel']}"
        (ch / "duty_cycle").write_text("0")
        (ch / "enable").write_text("0")
        log.error("control process died: motor PWM forced off")
    except (OSError, RuntimeError) as e:
        log.critical("control process died and the motor PWM could NOT be switched off: %s", e)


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


class Hardware:
    """Real servo + motor driver (L298N / TB6612 style: PWM enable + IN1/IN2)."""

    def __init__(self, cfg: dict):
        from gpiozero import DigitalOutputDevice  # Pi-only dependency

        chip = cfg["pwm"]["chip"]
        if chip < 0:
            chip = find_pwm_chip(cfg["pwm"]["chip_match"])
        self.s_cfg, self.m_cfg = cfg["steering"], cfg["motor"]
        self.servo = SysfsPWM(chip, self.s_cfg["pwm_channel"], self.s_cfg["frequency_hz"])
        self.motor = SysfsPWM(chip, self.m_cfg["pwm_channel"], self.m_cfg["frequency_hz"])

        def pin(n):
            return DigitalOutputDevice(n, initial_value=False) if n >= 0 else None

        self.in1 = pin(self.m_cfg["in1_pin"])
        self.in2 = pin(self.m_cfg["in2_pin"])
        self.stby = pin(self.m_cfg["standby_pin"])
        if self.stby:
            self.stby.on()
        log.info("hardware ready on pwmchip%d", chip)

    def apply(self, throttle: float, steer: float) -> None:
        self.servo.set_duty_ns(steer_to_us(steer, self.s_cfg) * 1000)
        m = self.m_cfg
        if m["invert"]:
            throttle = -throttle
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
        self.motor.set_fraction(0.0)
        self._dir(False, False)
        self.servo.set_duty_ns(self.s_cfg["center_us"] * 1000)
        time.sleep(0.2)  # let the servo reach centre before the pulse stops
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
        self.last = (None, None)
        log.info("mock hardware (no GPIO / PWM is touched)")

    def apply(self, throttle: float, steer: float) -> None:
        now = (round(throttle, 2), round(steer, 2))
        if now != self.last:
            us = steer_to_us(steer, self.cfg["steering"])
            duty = throttle_to_duty(throttle, self.cfg["motor"]["min_duty"])
            log.debug("apply throttle=%+.2f (duty %.2f) steer=%+.2f (%.0f us)", throttle, duty, steer, us)
            self.last = now

    def close(self) -> None:
        log.info("mock hardware closed")
