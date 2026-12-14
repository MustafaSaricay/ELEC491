"""RPLIDAR C1 feed for the app.

Runs the driver in the repository's rplidar_c1/ folder (rplidar_c1.py, lidar_isleme.py)
in a background thread and keeps the latest scan in car coordinates:
x forward, y left, metres, origin at the rear-axle centre.

The LiDAR is optional: if it is missing, unplugged or its driver cannot be imported,
the server keeps running, the feed reports the error and retries every few seconds.
With --mock, a simulated LiDAR in a walled 2 x 2 m testbed stands in for the real one.
"""

from __future__ import annotations

import logging
import math
import sys
import threading
import time
from pathlib import Path

log = logging.getLogger("carlink.lidar")

# <repo>/Android Program/pi/carlink/lidar.py -> <repo>/rplidar_c1
DEFAULT_DRIVER_DIR = Path(__file__).resolve().parents[3] / "rplidar_c1"
RETRY_S = 3.0
SCAN_TIMEOUT_S = 1.0
MISSED_SCANS_BEFORE_RECONNECT = 3


def _import_driver(driver_dir: str):
    """Import the rplidar_c1 driver modules from their folder (they are plain scripts, not a package)."""
    d = Path(driver_dir).expanduser() if driver_dir else DEFAULT_DRIVER_DIR
    if not (d / "rplidar_c1.py").exists():
        raise ImportError(f"LiDAR driver not found in {d} (set lidar.driver_dir)")
    if str(d) not in sys.path:
        sys.path.insert(0, str(d))
    import lidar_isleme
    import rplidar_c1
    return rplidar_c1, lidar_isleme


class LidarFeed:
    """Latest LiDAR scan in car coordinates, read in a background thread."""

    def __init__(self, cfg: dict, mock: bool = False):
        self.cfg = cfg["lidar"]
        self.mock = mock
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._pts = None          # numpy (N, 2) array, metres
        self._seq = 0             # increments with every new scan
        self._stamp = 0.0         # time.monotonic() of the latest scan
        self._hz = 0.0
        self.error: str | None = "starting"

    # ---- public ---------------------------------------------------------------

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name="lidar", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=3.0)

    def latest(self):
        """(seq, stamp, points (N, 2) metres or None, scan rate in Hz)."""
        with self._lock:
            return self._seq, self._stamp, self._pts, self._hz

    def car(self) -> tuple[float, float, float]:
        """Car outline around the rear-axle origin: (front_m, rear_m, width_m)."""
        c = self.cfg
        return c["car_front_m"], c["car_rear_m"], c["car_width_m"]

    def corridor(self, pts, forward: bool) -> float:
        """Distance from the bumper to the nearest obstacle in the straight lane ahead / behind."""
        front, rear, width = self.car()
        return self._isleme.koridor_mesafesi(pts, self._isleme.AracBoyut(front, rear, width), ileri=forward)

    # ---- reader thread ----------------------------------------------------------

    def _set_error(self, msg: str | None) -> None:
        if msg != self.error:
            if msg:
                log.warning("LiDAR: %s", msg)
            else:
                log.info("LiDAR: receiving scans")
        self.error = msg

    def _publish(self, scan) -> None:
        c = self.cfg
        montaj = self._isleme.LidarMontaj(c["mount_x_m"], c["mount_y_m"], c["mount_yaw_deg"], c["clockwise"])
        front, rear, width = self.car()
        pts = self._isleme.arac_cercevesine(
            scan, montaj, max_mm=c["max_range_m"] * 1000.0,
            govde_disla=self._isleme.AracBoyut(front, rear, width),
        )
        with self._lock:
            dt = scan.stamp - self._stamp
            if 0 < dt < 2:
                self._hz = 1.0 / dt if self._hz == 0 else 0.8 * self._hz + 0.2 / dt
            self._pts, self._stamp = pts, scan.stamp
            self._seq += 1
        self._set_error(None)

    def _run(self) -> None:
        try:  # the mock goes through the same conversion code, so it needs the driver too
            self._driver, self._isleme = _import_driver(self.cfg["driver_dir"])
        except ImportError as e:
            self._set_error(f"driver unavailable: {e}")
            return
        while not self._stop.is_set():
            try:
                self._run_mock() if self.mock else self._run_device()
            except Exception as e:  # serial errors, unplugged cable, bad replies
                self._set_error(f"{type(e).__name__}: {e}")
            self._stop.wait(RETRY_S)

    def _run_device(self) -> None:
        c = self.cfg
        lidar = self._driver.RPLidarC1(c["port"], c["baudrate"])
        try:
            lidar.connect()
            info = lidar.get_info()
            health, code = lidar.get_health()
            log.info("LiDAR on %s: model %s, firmware %s, health %s (code %d)",
                     c["port"], info["model"], info["firmware"], health, code)
            if health == "Hata":  # the driver's word for "error"
                lidar.reset()
            lidar.start()
            missed = 0
            while not self._stop.is_set():
                scan = lidar.wait_scan(SCAN_TIMEOUT_S)
                if scan is None:
                    missed += 1
                    if missed >= MISSED_SCANS_BEFORE_RECONNECT:
                        raise TimeoutError("no scans from the LiDAR")
                    continue
                missed = 0
                if len(scan):
                    self._publish(scan)
        finally:
            try:
                lidar.disconnect()
            except Exception:
                pass

    def _run_mock(self) -> None:
        sim = _MockLidar(self.cfg)
        log.info("mock LiDAR (simulated 2 x 2 m testbed)")
        while not self._stop.is_set():
            self._publish(sim.scan())
            self._stop.wait(0.1)  # ~10 Hz like the C1


# ---- mock ------------------------------------------------------------------------

class _MockScan:
    def __init__(self, angle_deg, dist_mm, quality, stamp):
        self.angle_deg, self.dist_mm, self.quality, self.stamp = angle_deg, dist_mm, quality, stamp

    def __len__(self):
        return len(self.dist_mm)


class _MockLidar:
    """Car in a 2 x 2 m walled square with a box ahead-left that drifts back and forth.
    Produces raw C1-style data: clockwise angles from the LiDAR's 0 deg, distances in mm."""

    def __init__(self, cfg: dict):
        self.cfg = cfg
        self.t0 = time.monotonic()

    def scan(self) -> _MockScan:
        import numpy as np

        c = self.cfg
        t = time.monotonic() - self.t0
        # LiDAR pose in the room frame (room centre = origin), car facing +x.
        lx, ly = c["mount_x_m"] - 0.4, c["mount_y_m"] - 0.2
        n = 500
        ang = np.arange(n) * (360.0 / n)                      # LiDAR angle, clockwise
        th = np.radians(-ang + c["mount_yaw_deg"]) if c["clockwise"] else np.radians(ang + c["mount_yaw_deg"])
        dx, dy = np.cos(th), np.sin(th)
        r = np.full(n, np.inf)
        # Walls at x, y = +-1 m.
        for wall, d, p in ((1.0, dx, lx), (-1.0, dx, lx), (1.0, dy, ly), (-1.0, dy, ly)):
            with np.errstate(divide="ignore", invalid="ignore"):
                k = (wall - p) / d
            r = np.where((k > 0) & (k < r), k, r)
        # A 15 cm box moving along y.
        bx, by, h = 0.5, 0.3 + 0.3 * math.sin(t * 0.8), 0.075
        for axis, lo, hi in ((0, bx - h, bx + h), (1, by - h, by + h)):
            d = dx if axis == 0 else dy
            p = lx if axis == 0 else ly
            for face in (lo, hi):
                with np.errstate(divide="ignore", invalid="ignore"):  # rays parallel to the face miss it
                    k = (face - p) / d
                    ox, oy = lx + k * dx, ly + k * dy
                other = oy if axis == 0 else ox
                olo, ohi = (by - h, by + h) if axis == 0 else (bx - h, bx + h)
                hit = (k > 0) & (k < r) & (other >= olo) & (other <= ohi)
                r = np.where(hit, k, r)
        rng = np.random.default_rng()
        dist = r * 1000.0 + rng.normal(0, 5, n)
        keep = np.isfinite(dist) & (rng.random(n) > 0.03)    # a few dropouts
        return _MockScan(ang[keep].astype(np.float32), dist[keep].astype(np.float32),
                         np.full(int(keep.sum()), 40, np.uint8), time.monotonic())
