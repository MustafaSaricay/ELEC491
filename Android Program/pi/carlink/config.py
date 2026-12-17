"""Configuration: defaults, TOML loading and the app token."""

from __future__ import annotations

import copy
import os
import secrets
import tomllib
from pathlib import Path

DEFAULT_CONFIG_PATH = Path(__file__).resolve().parent.parent / "config.toml"
TOKEN_PATH = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "carlink" / "token"

DEFAULTS: dict = {
    "server": {
        "host": "0.0.0.0",
        "port": 8770,
        "token": "",
        "tick_hz": 25,
        "status_hz": 10,
        "heartbeat_timeout_s": 0.5,
        "drive_timeout_s": 0.3,
        "takeover_after_s": 2.0,
        "allow_manual": True,
    },
    "control": {
        "rate_hz": 50,
        "cmd_timeout_s": 0.25,
        "max_throttle": 0.5,
        "manual_max_throttle": 0.4,
        "throttle_slew_per_s": 2.0,
        "realtime_priority": 50,
    },
    "pwm": {"chip": -1, "chip_match": "1f00098000.pwm"},
    "steering": {
        "pwm_channel": 2,
        "frequency_hz": 50,
        "center_us": 1500,
        "left_us": 1900,
        "right_us": 1100,
    },
    "lidar": {
        "enabled": False,
        "port": "/dev/rplidar",       # udev symlink from rplidar_c1/99-rplidar.rules; else /dev/ttyUSB0
        "baudrate": 460800,
        "driver_dir": "",             # "" = the repository's rplidar_c1/ folder
        "send_hz": 5.0,               # scans sent to the app per second
        "max_range_m": 4.0,
        "mount_x_m": 0.08,            # LiDAR centre ahead of the rear-axle centre
        "mount_y_m": 0.0,             # + = left
        "mount_yaw_deg": 0.0,         # LiDAR 0 deg relative to the car's forward direction (+ = counter-clockwise)
        "clockwise": True,            # RPLIDAR angles grow clockwise
        "car_front_m": 0.22,          # rear-axle centre to front bumper
        "car_rear_m": 0.05,           # rear-axle centre to rear bumper
        "car_width_m": 0.134,
    },
    "esp32": {
        "enabled": False,             # True: servo + stepper are driven by the ESP32 over USB, not Pi GPIO
        "port": "/dev/carlink-esp32", # udev symlink from deploy/99-carlink-esp32.rules; or /dev/serial/by-id/...
        "baudrate": 115200,
        "boot_timeout_s": 3.0,        # how long startup waits for the ESP32 to answer
    },
    "motor": {
        "type": "dc",                 # "dc" or "stepper"
        # DC motor settings
        "pwm_channel": 3,
        "frequency_hz": 1000,
        "in1_pin": 23,
        "in2_pin": 24,
        "standby_pin": -1,
        "min_duty": 0.15,
        "invert": False,
        "brake_on_stop": False,
        # Stepper motor settings (STEP / DIR / EN)
        "step_pin": 17,
        "dir_pin": 27,
        "enable_pin": 22,
        "steps_per_rev": 1600,
        "max_steps_per_sec": 1000.0,  # 1000 steps/s == DELAY 0.0005 s
        "min_steps_per_sec": 40.0,
        "enable_active_low": True,    # LOW = enabled, HIGH = disabled
        "hold_on_stop": False,        # False = disable driver when stopped
    },
}


def _merge(base: dict, over: dict, where: str = "") -> dict:
    for key, value in over.items():
        if key not in base:
            raise ValueError(f"unknown config key {where}{key}")
        if isinstance(base[key], dict):
            if not isinstance(value, dict):
                raise ValueError(f"config {where}{key} must be a table")
            _merge(base[key], value, f"{where}{key}.")
        else:
            base[key] = value
    return base


def load_config(path: Path | None = None, overrides: dict | None = None) -> dict:
    """Defaults <- TOML file <- overrides. Unknown keys are an error (catches typos)."""
    cfg = copy.deepcopy(DEFAULTS)
    path = path or DEFAULT_CONFIG_PATH
    if path.exists():
        with open(path, "rb") as f:
            _merge(cfg, tomllib.load(f))
    if overrides:
        _merge(cfg, copy.deepcopy(overrides))
    return cfg


def resolve_token(cfg: dict) -> tuple[str, str]:
    """Return (token, where it came from). Generates and stores one if none exists."""
    if os.environ.get("CARLINK_TOKEN"):
        return os.environ["CARLINK_TOKEN"], "CARLINK_TOKEN"
    if cfg["server"]["token"]:
        return cfg["server"]["token"], "config.toml"
    if TOKEN_PATH.exists():
        return TOKEN_PATH.read_text().strip(), str(TOKEN_PATH)
    token = secrets.token_urlsafe(9)  # 12 characters, easy to type on a phone
    TOKEN_PATH.parent.mkdir(parents=True, exist_ok=True)
    TOKEN_PATH.touch(mode=0o600)
    TOKEN_PATH.write_text(token + "\n")
    return token, f"{TOKEN_PATH} (newly generated)"

