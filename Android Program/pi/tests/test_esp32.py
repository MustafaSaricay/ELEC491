"""ESP32 midlayer: wire format, the EspHardware link logic against a fake ESP32,
the C++ parser of the firmware, and the real control process over a pseudo-terminal."""

import os
import shutil
import subprocess
import threading
import time
from pathlib import Path

import pytest

from carlink import esp32
from carlink.config import load_config
from carlink.esp32 import EspHardware, command_frame, frame, parse_line

FIRMWARE = Path(__file__).resolve().parents[2] / "esp32"


def esp_cfg(**motor):
    return load_config(overrides={
        "esp32": {"enabled": True, "port": "fake", "boot_timeout_s": 0.3},
        "motor": {"type": "stepper", **motor},
    })


class FakeEsp:
    """In-memory serial port that behaves like the firmware."""

    def __init__(self):
        self.rx = b""          # bytes the Pi wrote
        self.tx = b""          # bytes waiting for the Pi to read
        self.commands = []     # parsed C / X frames
        self.answer = True
        self.fail_writes = False
        self.closed = False

    # pyserial subset used by EspHardware
    @property
    def in_waiting(self):
        return len(self.tx)

    def read(self, n):
        out, self.tx = self.tx[:n], self.tx[n:]
        return out

    def write(self, data):
        if self.fail_writes:
            raise OSError("device disconnected")
        self.rx += data
        *lines, self.rx = self.rx.split(b"\n")
        for line in lines:
            f = parse_line(line)
            assert f, f"Pi sent an invalid frame: {line!r}"
            self.commands.append(f)
            if f[0] == "C" and self.answer:
                self.tx += frame(f"S {f[1]} {f[2]} {f[3]} 2")

    def close(self):
        self.closed = True


def make_hw(fake=None, cfg=None):
    fake = fake or FakeEsp()
    opened = []

    def opener(port, baud):
        opened.append((port, baud))
        return fake

    return EspHardware(cfg or esp_cfg(), opener=opener), fake, opened


# ---- wire format -------------------------------------------------------------------


def test_frame_round_trip_and_noise():
    assert parse_line(command_frame(70000, 1620.4, -984.6, 1)) == ["C", "4464", "1620", "-985", "1"]
    assert parse_line(b"X*58\n") == ["X"]
    assert parse_line(b"X*59") is None                      # bad checksum
    assert parse_line(b"ets Jun  8 2016 00:22:57") is None  # ESP32 boot log
    assert parse_line(b"\xff\xfe*00") is None


def test_firmware_parser_agrees_with_python(tmp_path):
    cxx = shutil.which("c++") or shutil.which("g++") or shutil.which("clang++")
    if not cxx:
        pytest.skip("no C++ compiler")
    exe = tmp_path / "proto"
    subprocess.run([cxx, "-std=c++17", "-Wall", "-Wextra", "-Werror", f"-I{FIRMWARE / 'carlink_esp32'}",
                    str(FIRMWARE / "host_test" / "test_protocol.cpp"), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)  # the C++ unit tests
    sent = [command_frame(1, 1620, 0, 0), command_frame(65536 + 5, 1845, -2400, 1),
            esp32.STOP_FRAME, b"C 1 1500 0 0*00\n", b"noise\n"]
    out = subprocess.run([str(exe), "--echo"], input=b"".join(sent), capture_output=True, check=True).stdout
    lines = out.split(b"\n")
    assert lines[:5] == [b"C 1 1620 0 0", b"C 5 1845 -2400 1", b"X", b"INVALID", b"INVALID"]
    # and the firmware's replies parse on the Pi
    assert parse_line(lines[5]) == ["S", "65535", "1620", "-2400", "2"]
    assert parse_line(lines[6]) == ["H", "carlink-esp32", str(esp32.PROTOCOL_VERSION)]


# ---- EspHardware -----------------------------------------------------------------


def test_apply_sends_calibrated_physical_values():
    cfg = esp_cfg(invert=True, hold_on_stop=True, min_steps_per_sec=40.0, max_steps_per_sec=2400.0)
    hw, fake, opened = make_hw(cfg=cfg)
    assert opened == [("fake", 115200)] and hw.healthy
    hw.apply(0.5, 1.0)
    c = fake.commands[-1]
    s = cfg["steering"]
    assert c[0] == "C" and int(c[2]) == s["left_us"]
    assert int(c[3]) == -round(40 + (2400 - 40) * 0.5)  # invert = true
    assert int(c[4]) == esp32.CMD_HOLD_ON_STOP
    hw.apply(0.0, -1.0)
    assert fake.commands[-1][2:4] == [str(s["right_us"]), "0"]


def test_silent_esp_is_unhealthy():
    fake = FakeEsp()
    fake.answer = False
    hw, _, _ = make_hw(fake)
    assert not hw.healthy and "no reply" in hw.error
    fake.answer = True
    hw.apply(0.0, 0.0)  # the reply is read on the next apply
    hw.apply(0.0, 0.0)
    assert hw.healthy and hw.error is None


def test_unplugged_cable_reconnects(monkeypatch):
    monkeypatch.setattr(EspHardware, "RETRY_S", 0.05)
    hw, fake, opened = make_hw()
    fake.fail_writes = True
    hw.apply(0.3, 0.0)  # write fails: port dropped, no exception
    assert not hw.healthy and "write failed" in hw.error and fake.closed
    fake.fail_writes = False
    hw.apply(0.3, 0.0)  # too early to retry
    assert len(opened) == 1
    time.sleep(0.06)
    hw.apply(0.3, 0.0)
    hw.apply(0.3, 0.0)
    assert len(opened) == 2 and hw.healthy


def test_reboot_while_running_is_counted():
    hw, fake, _ = make_hw()
    assert hw.resets == 0
    fake.tx += frame(f"H carlink-esp32 {esp32.PROTOCOL_VERSION}")
    hw.apply(0.0, 0.0)
    assert hw.resets == 1


def test_close_stops_motor_and_centres():
    hw, fake, _ = make_hw()
    hw.apply(0.4, 0.5)
    hw.close()
    assert fake.commands[-1] == ["X"]
    centre = [c for c in fake.commands if c[0] == "C"][-1]
    assert centre[2:4] == [str(hw.s_cfg["center_us"]), "0"] and fake.closed


def test_esp32_needs_stepper():
    cfg = load_config(overrides={"esp32": {"enabled": True}, "motor": {"type": "dc"}})
    with pytest.raises(ValueError, match="stepper"):
        EspHardware(cfg, opener=lambda *_: FakeEsp())


# ---- control process <-> fake ESP32 over a pseudo-terminal -------------------------


class PtyEsp(threading.Thread):
    """Fake firmware on the master side of a pty; the control process opens the slave
    with real pyserial."""

    def __init__(self):
        super().__init__(daemon=True)
        self.master, slave = os.openpty()
        self.port = os.ttyname(slave)
        self._slave = slave  # keep open so the pty survives the Pi closing/reopening it
        self.answer = True
        self.last = None
        self.stop = False

    def run(self):
        import select

        buf = b""
        while not self.stop:
            if not select.select([self.master], [], [], 0.05)[0]:
                continue
            try:
                buf += os.read(self.master, 4096)
            except OSError:
                return
            *lines, buf = buf.split(b"\n")
            for line in lines:
                f = parse_line(line)
                if f and f[0] == "C":
                    self.last = f
                    if self.answer:
                        os.write(self.master, frame(f"S {f[1]} {f[2]} {f[3]} 2"))


@pytest.mark.skipif(not hasattr(os, "openpty"), reason="needs a pty")
def test_control_process_drives_esp32_and_stops_when_it_goes_silent():
    pytest.importorskip("serial")
    from carlink.control import ControlLink

    esp = PtyEsp()
    esp.start()
    cfg = load_config(overrides={
        "control": {"realtime_priority": 0},
        "esp32": {"enabled": True, "port": esp.port, "boot_timeout_s": 2.0},
        "motor": {"type": "stepper"},
    })
    link = ControlLink(cfg, mock=False)
    link.start()
    try:
        for _ in range(15):
            link.write(0.4, 0.0, False)
            time.sleep(0.04)
        out = link.read()
        assert out["hw_ok"] and out["throttle"] == pytest.approx(0.4)
        assert int(esp.last[3]) > 0  # steps/s reached the "ESP32"

        esp.answer = False
        for _ in range(12):
            link.write(0.4, 0.0, False)
            time.sleep(0.04)
        out = link.read()
        assert not out["hw_ok"] and out["throttle"] == 0.0
        assert esp.last[3] == "0"  # the Pi stopped commanding motion too

        esp.answer = True
        for _ in range(15):
            link.write(0.4, 0.0, False)
            time.sleep(0.04)
        assert link.read()["hw_ok"]
    finally:
        link.stop()
        esp.stop = True
