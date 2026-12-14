"""LiDAR feed (mock) and the scan messages the server streams to the app."""

import asyncio
import json
import time

import pytest

pytest.importorskip("numpy")
pytest.importorskip("serial")

from carlink.config import load_config  # noqa: E402
from carlink.lidar import LidarFeed  # noqa: E402
from carlink.server import CarLinkServer  # noqa: E402
from carlink.vehicle import Vehicle  # noqa: E402

from test_link import TOKEN, _recv_until, connect, control  # noqa: E402,F401  (control is a fixture)


def _wait_scan(feed, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        seq, stamp, pts, hz = feed.latest()
        if pts is not None and seq >= 3:
            return pts, hz
        time.sleep(0.05)
    raise AssertionError(f"no scan from the mock LiDAR (error: {feed.error})")


def test_mock_scan_in_car_frame():
    cfg = load_config()
    feed = LidarFeed(cfg, mock=True)
    feed.start()
    try:
        pts, hz = _wait_scan(feed)
    finally:
        feed.stop()
    assert feed.error is None
    assert 5 < hz < 20
    # The mock car's rear axle sits 0.4 m behind and 0.2 m right of the centre of a
    # 2 x 2 m walled square, facing +x: walls at x = 1.4 / -0.6 and y = 1.2 / -0.8 in the car frame.
    x, y = pts[:, 0], pts[:, 1]
    assert x.max() == pytest.approx(1.4, abs=0.05) and x.min() == pytest.approx(-0.6, abs=0.05)
    assert y.max() == pytest.approx(1.2, abs=0.05) and y.min() == pytest.approx(-0.8, abs=0.05)
    # Nothing inside the car outline.
    front, rear, width = feed.car()
    inside = (x < front) & (x > -rear) & (abs(y) < width / 2)
    assert not inside.any()


def test_missing_lidar_does_not_stop_the_server():
    cfg = load_config(overrides={"lidar": {"port": "/dev/does-not-exist"}})
    feed = LidarFeed(cfg)
    feed.start()
    try:
        end = time.monotonic() + 3.0
        while feed.error == "starting" and time.monotonic() < end:
            time.sleep(0.05)
        assert feed.error and feed.error != "starting"
        assert feed.latest()[2] is None
    finally:
        feed.stop()


def test_server_streams_scans(control):
    cfg = load_config(overrides={"server": {"host": "127.0.0.1", "port": 0}})
    feed = LidarFeed(cfg, mock=True)
    feed.start()
    server = CarLinkServer(cfg, TOKEN, control, Vehicle(cfg), feed)

    async def body():
        stop, ready = asyncio.Event(), asyncio.Event()
        task = asyncio.create_task(server.run(stop, ready))
        await ready.wait()
        try:
            async with connect(f"ws://127.0.0.1:{server.port}") as ws:
                await ws.send(json.dumps({"type": "hello", "token": TOKEN, "v": 1}))
                welcome = await _recv_until(ws, lambda m: m["type"] == "welcome")
                assert welcome["lidar"] is True
                seqs = []
                t0 = time.monotonic()
                while len(seqs) < 4:
                    await ws.send(json.dumps({"type": "hb", "seq": 0, "t": 0}))
                    scan = await _recv_until(ws, lambda m: m["type"] == "scan")
                    seqs.append(scan["seq"])
                rate = (len(seqs) - 1) / (time.monotonic() - t0)
                assert len(set(seqs)) == len(seqs)            # each scan sent once
                assert rate < cfg["lidar"]["send_hz"] * 1.5    # throttled to send_hz
                assert len(scan["pts"]) > 200 and len(scan["pts"]) % 2 == 0
                assert all(isinstance(v, int) for v in scan["pts"])
                assert scan["car"] == list(feed.car())
                assert scan["age_ms"] < 500
                st = await _recv_until(ws, lambda m: m["type"] == "status")
                assert st["lidar"]["ok"] and st["lidar"]["error"] is None
        finally:
            stop.set()
            await task

    try:
        asyncio.run(body())
    finally:
        feed.stop()
