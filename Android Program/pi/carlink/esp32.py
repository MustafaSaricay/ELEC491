"""ESP32 motor midlayer: the Pi sends setpoints over USB serial, the ESP32 drives the
steering servo and the stepper driver (firmware: ../esp32/carlink_esp32/).

Wire format (ASCII lines, see ../esp32/README.md):
    Pi    -> ESP32   C <seq> <servo_us> <steps_per_s> <flags>*<xor>\\n     command, 50 Hz
                     X*<xor>\\n                                            motor off now
    ESP32 -> Pi      S <seq> <servo_us> <steps_per_s> <flags>*<xor>\\n     reply to every C
                     H <name> <protocol>*<xor>\\n                          sent once after boot
<xor> is the XOR of every byte between the start of the line and '*', as two hex
digits. The ESP32 stops the motor by itself when no valid C frame arrives for
its watchdog time (250 ms), so a crashed Pi or a loose cable cannot leave it running.

The calibration (servo pulse widths, steps/s range, invert) stays in config.toml:
the Pi converts throttle/steer to physical units and the ESP32 only executes them.
"""

from __future__ import annotations

import logging
import time
from dataclasses import dataclass
from pathlib import Path

from .hardware import _ApplyLog, steer_to_us, throttle_to_sps

log = logging.getLogger("carlink.esp32")

PROTOCOL_VERSION = 1

# Command flags (Pi -> ESP32)
CMD_HOLD_ON_STOP = 0x01   # keep the stepper driver enabled (holding torque) at 0 steps/s
# Status flags (ESP32 -> Pi)
ST_WATCHDOG = 0x01        # the ESP32 stopped the motor because commands stopped arriving
ST_ENABLED = 0x02         # stepper driver enable output is active


def checksum(body: str) -> int:
    x = 0
    for b in body.encode("ascii"):
        x ^= b
    return x


def frame(body: str) -> bytes:
    return f"{body}*{checksum(body):02X}\n".encode("ascii")


def command_frame(seq: int, servo_us: float, sps: float, flags: int) -> bytes:
    return frame(f"C {seq & 0xFFFF} {round(servo_us)} {round(sps)} {flags}")


STOP_FRAME = frame("X")


def parse_line(line: bytes) -> list[str] | None:
    """Fields of a valid line, or None for noise / a bad checksum (e.g. the ESP32 boot log)."""
    try:
        text = line.decode("ascii").strip()
    except UnicodeDecodeError:
        return None
    body, star, tail = text.rpartition("*")
    if not star or len(tail) != 2 or not body:
        return None
    try:
        if int(tail, 16) != checksum(body):
            return None
    except ValueError:
        return None
    return body.split()


@dataclass
class EspStatus:
    seq: int
    servo_us: int
    sps: int
    flags: int
    stamp: float


def check_config(cfg: dict) -> None:
    if cfg["motor"]["type"] != "stepper":
        raise ValueError("[esp32] enabled needs [motor] type = \"stepper\" (the firmware drives a stepper)")


def open_port(port: str, baudrate: int):
    """Open the serial port without toggling DTR/RTS, which would reset most ESP32 boards."""
    import serial  # Pi-only dependency (pyserial)

    s = serial.Serial()
    s.port, s.baudrate = port, baudrate
    s.timeout, s.write_timeout = 0, 0.05
    s.dtr = s.rts = False
    s.open()
    return s


def describe_ports() -> str:
    by_id = Path("/dev/serial/by-id")
    names = sorted(p.name for p in by_id.iterdir()) if by_id.exists() else []
    return ", ".join(names) or "none"


class EspHardware:
    """Same interface as hardware.Hardware (apply / close), but over USB serial.

    Never blocks the control loop for long and never raises from apply(): if the
    ESP32 is missing or the cable is pulled it logs, retries once per second and
    reports healthy = False, which makes the control loop drop the throttle to 0
    (the ESP32's own watchdog has already stopped the motor).
    """

    REPLY_TIMEOUT_S = 0.3     # no reply for this long -> not healthy
    RETRY_S = 1.0

    def __init__(self, cfg: dict, opener=open_port):
        check_config(cfg)
        self.cfg = cfg
        self.e_cfg, self.s_cfg, self.m_cfg = cfg["esp32"], cfg["steering"], cfg["motor"]
        self._opener = opener
        self._ser = None
        self._buf = b""
        self._seq = 0
        self._next_retry = 0.0
        self._error: str | None = None
        self.status: EspStatus | None = None
        self.resets = 0                    # ESP32 reboots while we were already talking (e.g. brown-out)
        self._log_apply = _ApplyLog(cfg)
        self._connect()
        # Give a board that resets on open time to boot and answer.
        deadline = time.monotonic() + self.e_cfg["boot_timeout_s"]
        while self._ser is not None and not self.healthy and time.monotonic() < deadline:
            self._send(self._stop_cmd())
            time.sleep(0.02)
            self._poll()
        if self.healthy:
            log.info("ESP32 motor controller answering on %s", self.e_cfg["port"])
        else:
            log.error("ESP32 not answering on %s yet (%s); motor stays off, retrying",
                      self.e_cfg["port"], self._error or "no reply")

    # ---- link -------------------------------------------------------------------

    @property
    def healthy(self) -> bool:
        return (self._ser is not None and self.status is not None
                and time.monotonic() - self.status.stamp < self.REPLY_TIMEOUT_S)

    @property
    def error(self) -> str | None:
        return None if self.healthy else (self._error or "no reply from ESP32")

    def _set_error(self, msg: str) -> None:
        if msg != self._error:
            log.error("ESP32 link: %s", msg)
        self._error = msg

    def _connect(self) -> None:
        self._next_retry = time.monotonic() + self.RETRY_S
        port = self.e_cfg["port"]
        try:
            self._ser = self._opener(port, self.e_cfg["baudrate"])
            self._buf = b""
            log.info("opened %s", port)
        except Exception as e:  # missing device, permissions, busy
            self._ser = None
            hint = f"; serial devices by id: {describe_ports()}" if not Path(port).exists() else ""
            self._set_error(f"cannot open {port}: {e}{hint}")

    def _drop(self, why: str) -> None:
        self._set_error(why)
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
        self._ser = None
        self._next_retry = time.monotonic() + self.RETRY_S

    def _send(self, data: bytes) -> None:
        if self._ser is None:
            return
        try:
            self._ser.write(data)
        except Exception as e:
            self._drop(f"write failed: {e}")

    def _poll(self) -> None:
        if self._ser is None:
            return
        try:
            n = self._ser.in_waiting
            if n:
                self._buf += self._ser.read(n)
        except Exception as e:
            self._drop(f"read failed: {e}")
            return
        *lines, self._buf = self._buf.split(b"\n")
        if len(self._buf) > 256:  # no newline in a long stream: garbage
            self._buf = b""
        for line in lines:
            self._handle(line)

    def _handle(self, line: bytes) -> None:
        f = parse_line(line)
        if not f:
            return
        try:
            if f[0] == "S" and len(f) == 5:
                if int(f[4]) & ST_WATCHDOG and self.status is not None:
                    log.warning("ESP32 watchdog stopped the motor: commands arrived > 250 ms apart")
                self.status = EspStatus(int(f[1]), int(f[2]), int(f[3]), int(f[4]), time.monotonic())
                if self._error:
                    log.info("ESP32 link restored")
                    self._error = None
            elif f[0] == "H":
                proto = int(f[2]) if len(f) > 2 else -1
                if self.status is None:
                    log.info("ESP32 booted (%s, protocol %d)", f[1] if len(f) > 1 else "?", proto)
                else:
                    self.resets += 1
                    log.warning("ESP32 reset while running (power dip?): %d so far", self.resets)
                if proto != PROTOCOL_VERSION:
                    log.error("ESP32 firmware protocol %d, Pi expects %d: reflash the ESP32",
                              proto, PROTOCOL_VERSION)
        except ValueError:
            pass

    # ---- Hardware interface -------------------------------------------------------

    def _stop_cmd(self) -> bytes:
        self._seq += 1
        return command_frame(self._seq, self.s_cfg["center_us"], 0, 0)

    def apply(self, throttle: float, steer: float) -> None:
        self._log_apply(throttle, steer)
        if self._ser is None:
            if time.monotonic() < self._next_retry:
                return
            self._connect()
            if self._ser is None:
                return
        m = self.m_cfg
        if m["invert"]:
            throttle = -throttle
        sps = throttle_to_sps(throttle, m["min_steps_per_sec"], m["max_steps_per_sec"])
        flags = CMD_HOLD_ON_STOP if m["hold_on_stop"] else 0
        self._seq += 1
        self._send(command_frame(self._seq, steer_to_us(steer, self.s_cfg), sps, flags))
        self._poll()
        if self._ser is not None and self.status is not None and not self.healthy:
            self._set_error("ESP32 stopped answering")

    def close(self) -> None:
        if self._ser is None:
            return
        self._send(STOP_FRAME)
        self._seq += 1
        self._send(command_frame(self._seq, self.s_cfg["center_us"], 0, 0))
        time.sleep(0.2)  # let the servo reach centre; the ESP32 keeps holding that pulse
        self._send(STOP_FRAME)
        try:
            self._ser.close()
        except Exception:
            pass
        self._ser = None


def force_motor_off(cfg: dict) -> None:
    """Used by the server if the control process died: open the port and send stops.
    Even if this fails the ESP32 watchdog stops the motor within 250 ms."""
    try:
        s = open_port(cfg["esp32"]["port"], cfg["esp32"]["baudrate"])
        try:
            for _ in range(3):
                s.write(STOP_FRAME)
                time.sleep(0.01)
        finally:
            s.close()
        log.error("control process died: ESP32 told to stop the motor")
    except Exception as e:
        log.error("control process died; could not reach the ESP32 (%s), relying on its watchdog", e)
