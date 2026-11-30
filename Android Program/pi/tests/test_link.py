"""End to end: real control process (mock hardware) + WebSocket server + a test client."""

import asyncio
import json
import time

import pytest
from websockets.exceptions import ConnectionClosed

try:
    from websockets.asyncio.client import connect
except ImportError:
    from websockets import connect

from carlink.config import load_config
from carlink.control import ControlLink
from carlink.server import CarLinkServer
from carlink.vehicle import Vehicle

TOKEN = "test-token"


@pytest.fixture(scope="module")
def control():
    cfg = load_config(overrides={"control": {"realtime_priority": 0}})
    link = ControlLink(cfg, mock=True)
    link.start()
    yield link
    link.stop()


def test_control_process_watchdog(control):
    for _ in range(10):  # refresh like the server does; slew 2.0/s reaches 0.4 in 0.2 s
        control.write(0.4, 0.2, False)
        time.sleep(0.04)
    out = control.read()
    assert out["throttle"] == pytest.approx(0.4) and out["steer"] == pytest.approx(0.2)
    time.sleep(0.4)  # no fresh setpoint for > cmd_timeout_s
    out = control.read()
    assert out["stale"] and out["throttle"] == 0.0
    control.write(0.4, 0.0, True)  # e-stop
    time.sleep(0.1)
    assert control.read()["throttle"] == 0.0


async def _with_server(control, body):
    cfg = load_config(overrides={"server": {"host": "127.0.0.1", "port": 0}})
    server = CarLinkServer(cfg, TOKEN, control, Vehicle(cfg))
    stop, ready = asyncio.Event(), asyncio.Event()
    task = asyncio.create_task(server.run(stop, ready))
    await ready.wait()
    try:
        await body(f"ws://127.0.0.1:{server.port}", server)
    finally:
        stop.set()
        await task


async def _recv_until(ws, pred, timeout=2.0):
    end = time.monotonic() + timeout
    while True:
        msg = json.loads(await asyncio.wait_for(ws.recv(), end - time.monotonic()))
        if pred(msg):
            return msg


def test_wrong_token_rejected(control):
    async def body(url, server):
        async with connect(url) as ws:
            await ws.send(json.dumps({"type": "hello", "token": "nope"}))
            with pytest.raises(ConnectionClosed) as e:
                await ws.recv()
            assert e.value.rcvd.code == 4003

    asyncio.run(_with_server(control, body))


def test_drive_then_heartbeat_loss(control):
    async def body(url, server):
        async with connect(url) as ws:
            await ws.send(json.dumps({"type": "hello", "token": TOKEN, "v": 1}))
            welcome = await _recv_until(ws, lambda m: m["type"] == "welcome")
            assert welcome["manual_allowed"]

            await ws.send(json.dumps({"type": "hb", "seq": 7, "t": 123}))
            ack = await _recv_until(ws, lambda m: m["type"] == "hb_ack")
            assert ack["seq"] == 7 and ack["t"] == 123

            # drive forward + left for 0.5 s with heartbeats
            for _ in range(10):
                await ws.send(json.dumps({"type": "hb", "seq": 0, "t": 0}))
                await ws.send(json.dumps({"type": "drive", "throttle": 1.0, "steer": 0.5}))
                await asyncio.sleep(0.05)
            st = await _recv_until(ws, lambda m: m["type"] == "status" and m["throttle"] > 0.3)
            assert st["state"] == "MANUAL" and st["steer"] == 0.5

            # keep sending drive but stop heartbeats -> failsafe
            for _ in range(14):
                await ws.send(json.dumps({"type": "drive", "throttle": 1.0, "steer": 0.5}))
                await asyncio.sleep(0.05)
            ev = await _recv_until(ws, lambda m: m["type"] == "event" and "heartbeat" in m["msg"].lower())
            assert ev["level"] == "warn"
            await asyncio.sleep(0.15)
            assert server.control.read()["throttle"] == 0.0

    asyncio.run(_with_server(control, body))


def test_second_phone_rejected_then_estop(control):
    async def body(url, server):
        async with connect(url) as a:
            await a.send(json.dumps({"type": "hello", "token": TOKEN}))
            await _recv_until(a, lambda m: m["type"] == "welcome")
            async with connect(url) as b:
                await b.send(json.dumps({"type": "hello", "token": TOKEN}))
                with pytest.raises(ConnectionClosed) as e:
                    await b.recv()
                assert e.value.rcvd.code == 4009
            await a.send(json.dumps({"type": "cmd", "cmd": "estop"}))
            st = await _recv_until(a, lambda m: m["type"] == "status" and m["state"] == "ESTOP")
            assert st["throttle"] == 0.0
            await a.send(json.dumps({"type": "cmd", "cmd": "park"}))
            ev = await _recv_until(a, lambda m: m["type"] == "event" and "RESET" in m["msg"])
            assert "RESET" in ev["msg"]

    asyncio.run(_with_server(control, body))


def test_control_process_crash_latches_estop():
    import os
    import signal

    cfg = load_config(overrides={"control": {"realtime_priority": 0}})
    link = ControlLink(cfg, mock=True)
    link.start()
    vehicle = Vehicle(cfg)
    server = CarLinkServer(cfg, TOKEN, link, vehicle)
    os.kill(link.proc.pid, signal.SIGKILL)
    link.proc.join(timeout=2)
    server._tick()
    assert vehicle.state.value == "ESTOP" and "control process" in vehicle.fault
    vehicle.on_command("reset", {}, 0.0)
    assert vehicle.state.value == "ESTOP"  # cannot be reset while the motor process is down
    link.stop()
