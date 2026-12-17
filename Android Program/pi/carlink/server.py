"""WebSocket server the Android app connects to. Protocol: ../PROTOCOL.md."""

from __future__ import annotations

import asyncio
import hmac
import json
import logging
import math
import time

try:  # websockets >= 13
    from websockets.asyncio.server import serve
except ImportError:  # websockets 10-12 (e.g. Raspberry Pi OS apt package)
    from websockets import serve
from websockets.exceptions import ConnectionClosed

from .vehicle import Vehicle

log = logging.getLogger("carlink.server")

PROTOCOL_VERSION = 1


class Client:
    """One authenticated connection. Outgoing messages go through a bounded queue so
    a slow or dead phone can never block the tick loop."""

    def __init__(self, ws):
        self.ws = ws
        self.queue: asyncio.Queue[str] = asyncio.Queue(maxsize=64)
        self.sender = asyncio.create_task(self._send_loop())

    def send(self, obj: dict) -> None:
        try:
            self.queue.put_nowait(json.dumps(obj))
        except asyncio.QueueFull:
            pass  # drop: status is re-sent every 100 ms anyway

    async def _send_loop(self) -> None:
        try:
            while True:
                await self.ws.send(await self.queue.get())
        except (ConnectionClosed, asyncio.CancelledError):
            pass

    def close(self, code: int, reason: str) -> None:
        self.sender.cancel()
        asyncio.create_task(self.ws.close(code, reason))


class CarLinkServer:
    def __init__(self, cfg: dict, token: str, control, vehicle: Vehicle, lidar=None):
        self.cfg = cfg
        self.token = token.encode()
        self.control = control
        self.vehicle = vehicle
        self.lidar = lidar        # LidarFeed or None
        self._scan_sent = 0       # seq of the last scan sent to the app
        self._lidar_error = "starting"
        self.controller: Client | None = None
        self.last_rx = -1e9
        self._last_drive = None  # last logged (throttle, steer) from the app

    # ---- connection handling --------------------------------------------------

    async def handler(self, ws) -> None:
        peer = ws.remote_address[0] if ws.remote_address else "?"
        try:
            hello = json.loads(await asyncio.wait_for(ws.recv(), timeout=3.0))
        except (asyncio.TimeoutError, ValueError, ConnectionClosed):
            await ws.close(4001, "expected hello")
            return
        if not isinstance(hello, dict) or hello.get("type") != "hello":
            await ws.close(4001, "expected hello")
            return
        if not hmac.compare_digest(str(hello.get("token", "")).encode(), self.token):
            log.warning("rejected %s: wrong token", peer)
            await asyncio.sleep(1.0)  # slows down guessing
            await ws.close(4003, "wrong token")
            return

        now = time.monotonic()
        if self.controller is not None:
            if now - self.last_rx < self.cfg["server"]["takeover_after_s"]:
                log.warning("rejected %s: another device is in control", peer)
                await ws.close(4009, "another device is in control")
                return
            log.warning("%s takes over from a silent device", peer)
            self.controller.close(4010, "taken over by another device")
        client = Client(ws)
        self.controller = client
        self._last_drive = None
        self.last_rx = now
        self.vehicle.on_heartbeat(now)
        log.info("%s connected (%s)", peer, hello.get("device", "unknown device"))
        client.send({"type": "welcome", "v": PROTOCOL_VERSION, **self._caps()})
        client.send(self._status())
        try:
            async for raw in ws:
                if self.controller is not client:
                    break
                self.last_rx = time.monotonic()
                self._dispatch(client, raw)
        except ConnectionClosed:
            pass
        finally:
            client.sender.cancel()
            if self.controller is client:
                self.controller = None
                self.vehicle.on_disconnect()
                self._tick()  # apply the stop right away
                log.info("%s disconnected", peer)

    def _dispatch(self, client: Client, raw) -> None:
        now = time.monotonic()
        try:
            msg = json.loads(raw)
            kind = msg["type"]
        except (ValueError, TypeError, KeyError):
            client.send({"type": "event", "level": "error", "msg": "malformed message"})
            return
        if kind == "hb":
            self.vehicle.on_heartbeat(now)
            client.send({"type": "hb_ack", "seq": msg.get("seq"), "t": msg.get("t")})
        elif kind == "drive":
            self.vehicle.on_drive(msg.get("throttle", 0), msg.get("steer", 0), now)
            self._log_drive(msg, now)
        elif kind == "cmd":
            cmd = str(msg.get("cmd"))
            args = {k: v for k, v in msg.items() if k not in ("type", "cmd")}
            log.info("command %s%s", cmd, f" {args}" if args else "")
            self.vehicle.on_command(cmd, msg, now)
            self._tick()  # stop / e-stop take effect without waiting for the next tick
            st = self.vehicle.status()
            log.info("command %s -> state %s%s", cmd, st["state"],
                     f" (fault: {st['fault']})" if st["fault"] else "")
            client.send(self._status())
        else:
            client.send({"type": "event", "level": "warn", "msg": f"unknown message type '{kind}'"})
        self._flush_events()

    def _log_drive(self, msg: dict, now: float) -> None:
        """Log manual drive input when it changes (the app repeats it at 20 Hz while held)."""
        try:
            key = (round(float(msg.get("throttle", 0)), 2), round(float(msg.get("steer", 0)), 2))
        except (TypeError, ValueError):
            key = (msg.get("throttle"), msg.get("steer"))
        if key == self._last_drive:
            return
        self._last_drive = key
        state = self.vehicle.status()["state"]
        result = "accepted" if self.vehicle.drive_stamp == now else "ignored"
        log.info("drive throttle=%s steer=%s -> %s (state %s)", *key, result, state)

    # ---- periodic -------------------------------------------------------------

    def _tick(self) -> None:
        if not self.control.alive():
            self.control.force_motor_off()
            self.vehicle.on_control_failure()
        throttle, steer, estop = self.vehicle.tick(time.monotonic())
        self.control.write(throttle, steer, estop)

    def _flush_events(self) -> None:
        for level, msg in self.vehicle.events:
            log.log(logging.WARNING if level != "info" else logging.INFO, "event: %s", msg)
            if self.controller:
                self.controller.send({"type": "event", "level": level, "msg": msg})
        self.vehicle.events.clear()

    def _caps(self) -> dict:
        s = self.cfg["server"]
        return {
            "manual_allowed": s["allow_manual"],
            "heartbeat_timeout_s": s["heartbeat_timeout_s"],
            "drive_timeout_s": s["drive_timeout_s"],
            "lidar": self.lidar is not None,
        }

    def _status(self) -> dict:
        st = self.vehicle.status()
        applied = self.control.read()
        st.update(
            throttle=round(applied["throttle"], 3),
            steer=round(applied["steer"], 3),
            control_ok=self.vehicle.control_ok,
        )
        if self.cfg["esp32"]["enabled"]:
            st["esp32"] = {"ok": applied["hw_ok"], "resets": applied["hw_resets"]}
        if self.lidar is not None:
            _, _, _, hz = self.lidar.latest()
            st["lidar"] = {"ok": self.lidar.error is None, "error": self.lidar.error, "hz": round(hz, 1)}
        return st

    # ---- LiDAR ----------------------------------------------------------------

    def _scan_msg(self) -> dict | None:
        """The latest LiDAR scan if the app has not had it yet. Points are car-frame
        centimetres [x0, y0, x1, y1, ...] (x forward, y left, origin rear-axle centre)."""
        seq, stamp, pts, _ = self.lidar.latest()
        if pts is None or seq == self._scan_sent:
            return None
        self._scan_sent = seq

        def dist(forward: bool):
            d = self.lidar.corridor(pts, forward)
            return round(d, 3) if math.isfinite(d) else None

        front, rear, width = self.lidar.car()
        return {
            "type": "scan",
            "seq": seq,
            "age_ms": int((time.monotonic() - stamp) * 1000),
            "range_m": self.cfg["lidar"]["max_range_m"],
            "car": [front, rear, width],
            "front_m": dist(True),
            "rear_m": dist(False),
            "pts": (pts * 100).round().astype(int).ravel().tolist(),
        }

    def _lidar_tick(self) -> None:
        err = self.lidar.error
        if err != self._lidar_error:
            if self._lidar_error != "starting" or err is not None:
                level, msg = ("info", "LiDAR connected") if err is None else ("warn", f"LiDAR: {err}")
                self.vehicle.event(level, msg)
            self._lidar_error = err
        if self.controller:
            msg = self._scan_msg()
            if msg:
                self.controller.send(msg)

    async def tick_loop(self) -> None:
        s = self.cfg["server"]
        period = 1.0 / s["tick_hz"]
        status_every = max(1, round(s["tick_hz"] / s["status_hz"]))
        scan_every = max(1, round(s["tick_hz"] / self.cfg["lidar"]["send_hz"]))
        n = 0
        next_t = time.monotonic()
        while True:
            self._tick()
            if self.lidar is not None and n % scan_every == 0:
                self._lidar_tick()
            self._flush_events()
            n += 1
            if self.controller and n % status_every == 0:
                self.controller.send(self._status())
            next_t += period
            await asyncio.sleep(max(0.0, next_t - time.monotonic()))
            if time.monotonic() - next_t > period:
                next_t = time.monotonic()

    async def run(self, stop: asyncio.Event, ready: asyncio.Event | None = None) -> None:
        s = self.cfg["server"]
        ticker = asyncio.create_task(self.tick_loop())
        try:
            async with serve(self.handler, s["host"], s["port"], max_size=4096,
                             ping_interval=2, ping_timeout=4) as server:
                sockets = getattr(server, "sockets", None) or []
                if sockets:
                    self.port = sockets[0].getsockname()[1]
                if ready:
                    ready.set()
                await stop.wait()
        finally:
            ticker.cancel()
            self.vehicle.on_disconnect()
            self.control.write(0.0, 0.0, True)
