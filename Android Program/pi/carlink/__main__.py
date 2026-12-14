"""python -m carlink [--mock] [--config config.toml] [--port N] [-v]"""

from __future__ import annotations

import argparse
import asyncio
import logging
import signal
import socket
from pathlib import Path

from .config import load_config, resolve_token
from .control import ControlLink
from .lidar import LidarFeed
from .server import CarLinkServer
from .vehicle import Vehicle


def _local_ip() -> str:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("10.255.255.255", 1))  # no packet is sent; picks the outgoing interface
        return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        s.close()


def main() -> None:
    p = argparse.ArgumentParser(prog="carlink", description="Phone <-> car link server")
    p.add_argument("--config", type=Path, help="TOML config (default: pi/config.toml)")
    p.add_argument("--mock", action="store_true", help="no GPIO/PWM: run on a laptop for app testing")
    p.add_argument("--host")
    p.add_argument("--port", type=int)
    p.add_argument("-v", "--verbose", action="store_true")
    a = p.parse_args()

    logging.basicConfig(level=logging.DEBUG if a.verbose else logging.INFO,
                        format="%(asctime)s %(name)s %(levelname)s %(message)s")
    logging.getLogger("websockets").setLevel(logging.WARNING)
    logging.getLogger("asyncio").setLevel(logging.WARNING)

    over: dict = {"server": {}}
    if a.host:
        over["server"]["host"] = a.host
    if a.port:
        over["server"]["port"] = a.port
    cfg = load_config(a.config, over)
    token, source = resolve_token(cfg)

    control = ControlLink(cfg, mock=a.mock)
    control.start()
    lidar = LidarFeed(cfg, mock=a.mock) if cfg["lidar"]["enabled"] else None
    if lidar:
        lidar.start()
    server = CarLinkServer(cfg, token, control, Vehicle(cfg), lidar)

    print(f"\n  CarLink {'(MOCK hardware) ' if a.mock else ''}listening on "
          f"ws://{_local_ip()}:{cfg['server']['port']}\n  Token: {token}   (from {source})\n", flush=True)

    async def run() -> None:
        stop = asyncio.Event()
        loop = asyncio.get_running_loop()
        for sig in (signal.SIGINT, signal.SIGTERM):
            loop.add_signal_handler(sig, stop.set)
        await server.run(stop)

    try:
        asyncio.run(run())
    finally:
        if lidar:
            lidar.stop()
        control.stop()
        logging.getLogger("carlink").info("stopped")


if __name__ == "__main__":
    main()
