from pathlib import Path
from time import sleep

ANGLE = 15             # sweep limit in degrees (each side)
STEP = 0.2             # degrees per update (smaller = smoother)
DELAY = 0.02           # seconds per update (one 50 Hz servo frame)

# Hardware PWM on GPIO18 (Pi 5: PWM0 channel 2).
# Needs `dtoverlay=pwm-2chan` in /boot/firmware/config.txt, then a reboot.
chip = next((c for c in Path("/sys/class/pwm").glob("pwmchip*")
             if "1f00098000.pwm" in str(c.resolve())), None)
if chip is None:
    raise SystemExit("Hardware PWM not found: add dtoverlay=pwm-2chan to /boot/firmware/config.txt and reboot")
pwm = chip / "pwm2"
if not pwm.exists():
    (chip / "export").write_text("2")
    sleep(0.2)         # let udev set the permissions


def write(name, value):
    (pwm / name).write_text(str(int(value)))


def set_angle(deg):
    # Standard servo: 0.5-2.5 ms over 180 deg, 1.5 ms = centre. +angle = left.
    write("duty_cycle", (1500 + deg * 2000 / 180) * 1000)   # in ns


def move(start, end):
    n = round(abs(end - start) / STEP)
    for i in range(1, n + 1):
        set_angle(start + (end - start) * i / n)
        sleep(DELAY)


write("duty_cycle", 0)
write("period", 20_000_000)   # 20 ms = 50 Hz
write("enable", 1)

set_angle(0)           # start from zero (centre)
sleep(1)

move(0, ANGLE)
move(ANGLE, -ANGLE)
move(-ANGLE, 0)

set_angle(0)           # end at zero (centre)
sleep(1)
write("enable", 0)     # stop pulses (servo goes limp)
