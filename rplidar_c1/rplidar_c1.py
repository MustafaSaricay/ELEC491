"""
RPLIDAR C1 sürücüsü (Raspberry Pi 5, USB adaptörü üzerinden).

Bağımlılık: yalnızca pyserial ve numpy.
    sudo apt install python3-serial python3-numpy

Protokol: Slamtec'in standart seri protokolü (komutlar 0xA5 ile başlar).
C1 için baud hızı 460800, 8N1. C1'in motoru SCAN komutuyla kendisi döner;
A1'deki gibi DTR ile motor kontrolü gerekmez.

Hızlı test:
    python3 rplidar_c1.py --port /dev/ttyUSB0
"""

from __future__ import annotations

import argparse
import struct
import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional

import numpy as np
import serial

SYNC1 = 0xA5
SYNC2 = 0x5A

CMD_STOP = 0x25
CMD_RESET = 0x40
CMD_SCAN = 0x20
CMD_GET_INFO = 0x50
CMD_GET_HEALTH = 0x52

HEALTH_TEXT = {0: "İyi", 1: "Uyarı", 2: "Hata"}


@dataclass
class Scan:
    """Tek bir tam tur (≈360°) tarama.

    angle_deg : LiDAR'ın kendi açısı, derece. Üstten bakıldığında SAAT YÖNÜNDE artar.
    dist_mm   : mesafe, mm (0 olan geçersiz ölçümler çıkarılmıştır)
    quality   : 0–63 arası sinyal kalitesi
    stamp     : turun tamamlandığı an (time.monotonic())
    """

    angle_deg: np.ndarray
    dist_mm: np.ndarray
    quality: np.ndarray
    stamp: float

    def __len__(self) -> int:
        return len(self.dist_mm)


class PacketParser:
    """Standart SCAN yanıtındaki 5 baytlık paketleri çözer.

    Paket yapısı:
      b0: quality(6 bit) << 2 | !S << 1 | S     (S = yeni turun ilk noktası)
      b1: angle_q6[6:0] << 1 | C                (C = kontrol biti, her zaman 1)
      b2: angle_q6[14:7]
      b3,b4: distance_q2 (little-endian), mm * 4
    Senkron kaybolursa bir bayt atlayıp yeniden hizalanır.
    """

    def __init__(self) -> None:
        self.buf = bytearray()
        self.bad_bytes = 0

    @staticmethod
    def is_valid(b0: int, b1: int) -> bool:
        s = b0 & 0x01
        not_s = (b0 >> 1) & 0x01
        return s != not_s and (b1 & 0x01) == 1

    def feed(self, data: bytes) -> list[tuple[bool, int, float, float]]:
        """Gelen baytları ekler; (start, quality, angle_deg, dist_mm) listesi döner."""
        self.buf.extend(data)
        out = []
        i = 0
        n = len(self.buf)
        while n - i >= 5:
            b0, b1, b2, b3, b4 = self.buf[i : i + 5]
            if not self.is_valid(b0, b1):
                i += 1
                self.bad_bytes += 1
                continue
            start = bool(b0 & 0x01)
            quality = b0 >> 2
            angle = ((b2 << 7) | (b1 >> 1)) / 64.0
            dist = (b3 | (b4 << 8)) / 4.0
            out.append((start, quality, angle, dist))
            i += 5
        del self.buf[:i]
        return out


class RPLidarC1:
    def __init__(self, port: str = "/dev/ttyUSB0", baudrate: int = 460800, timeout: float = 1.0):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.ser: Optional[serial.Serial] = None

        self._thread: Optional[threading.Thread] = None
        self._running = threading.Event()
        self._lock = threading.Lock()
        self._latest: Optional[Scan] = None
        self._new_scan = threading.Condition(self._lock)
        self._callback: Optional[Callable[[Scan], None]] = None
        self.scan_count = 0
        self.parser = PacketParser()

    # ---------- bağlantı ----------
    def connect(self) -> None:
        self.ser = serial.Serial(
            self.port, self.baudrate, timeout=self.timeout,
            bytesize=8, parity=serial.PARITY_NONE, stopbits=1,
        )
        try:
            self.ser.dtr = False  # A serisi adaptörlerde motoru açar; C1'de zararsız
        except OSError:
            pass
        self._send(CMD_STOP)
        time.sleep(0.05)
        self.ser.reset_input_buffer()

    def disconnect(self) -> None:
        self.stop()
        if self.ser is not None:
            self.ser.close()
            self.ser = None

    def __enter__(self) -> "RPLidarC1":
        self.connect()
        return self

    def __exit__(self, *exc) -> None:
        self.disconnect()

    # ---------- düşük seviye ----------
    def _send(self, cmd: int) -> None:
        assert self.ser is not None, "Önce connect() çağrılmalı"
        self.ser.write(bytes([SYNC1, cmd]))
        self.ser.flush()

    def _read_exact(self, n: int) -> bytes:
        assert self.ser is not None
        data = self.ser.read(n)
        if len(data) != n:
            raise TimeoutError(f"{n} bayt beklenirken {len(data)} bayt geldi. Port/baud/güç kontrol edin.")
        return data

    def _read_descriptor(self) -> tuple[int, int, int]:
        """7 baytlık yanıt başlığı: A5 5A len(30b)|mode(2b) type."""
        d = self._read_exact(7)
        if d[0] != SYNC1 or d[1] != SYNC2:
            raise IOError(f"Geçersiz yanıt başlığı: {d.hex(' ')}")
        len_mode = struct.unpack("<I", d[2:6])[0]
        length = len_mode & 0x3FFFFFFF
        mode = len_mode >> 30
        dtype = d[6]
        return length, mode, dtype

    # ---------- bilgi komutları ----------
    def get_info(self) -> dict:
        self.ser.reset_input_buffer()
        self._send(CMD_GET_INFO)
        length, _, _ = self._read_descriptor()
        raw = self._read_exact(length)
        return {
            "model": raw[0],
            "firmware": f"{raw[2]}.{raw[1]:02d}",
            "hardware": raw[3],
            "serial": raw[4:20].hex().upper(),
        }

    def get_health(self) -> tuple[str, int]:
        self.ser.reset_input_buffer()
        self._send(CMD_GET_HEALTH)
        length, _, _ = self._read_descriptor()
        raw = self._read_exact(length)
        status = raw[0]
        error_code = raw[1] | (raw[2] << 8)
        return HEALTH_TEXT.get(status, f"Bilinmiyor({status})"), error_code

    def reset(self) -> None:
        """Yazılımsal reset. Health 'Hata' dönerse kullanılır."""
        self._send(CMD_RESET)
        time.sleep(1.0)
        self.ser.reset_input_buffer()

    # ---------- tarama ----------
    def start(self, callback: Optional[Callable[[Scan], None]] = None) -> None:
        """Taramayı başlatır; okuma arka planda bir thread'de yapılır.

        callback verilirse her tam turda (≈10 Hz) okuma thread'inden çağrılır.
        Callback içinde uzun iş yapmayın; veriyi bir kuyruğa koyup çıkın.
        """
        if self._running.is_set():
            return
        self._callback = callback
        self.ser.reset_input_buffer()
        self._send(CMD_SCAN)
        length, mode, dtype = self._read_descriptor()
        if length != 5 or dtype != 0x81:
            raise IOError(f"Beklenmeyen SCAN yanıtı: len={length} type=0x{dtype:02X}")
        self._running.set()
        self._thread = threading.Thread(target=self._reader, name="rplidar-reader", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        if not self._running.is_set():
            return
        self._running.clear()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        try:
            self._send(CMD_STOP)
            time.sleep(0.05)
            self.ser.reset_input_buffer()
        except Exception:
            pass

    def _reader(self) -> None:
        angles: list[float] = []
        dists: list[float] = []
        quals: list[int] = []
        while self._running.is_set():
            try:
                waiting = self.ser.in_waiting
                data = self.ser.read(waiting if waiting > 0 else 5)
            except serial.SerialException:
                self._running.clear()
                break
            if not data:
                continue
            for start, q, ang, dist in self.parser.feed(data):
                if start and angles:
                    self._publish(angles, dists, quals)
                    angles, dists, quals = [], [], []
                if dist > 0:  # 0 = geçersiz ölçüm
                    angles.append(ang)
                    dists.append(dist)
                    quals.append(q)

    def _publish(self, angles, dists, quals) -> None:
        scan = Scan(
            angle_deg=np.asarray(angles, dtype=np.float32),
            dist_mm=np.asarray(dists, dtype=np.float32),
            quality=np.asarray(quals, dtype=np.uint8),
            stamp=time.monotonic(),
        )
        with self._new_scan:
            self._latest = scan
            self.scan_count += 1
            self._new_scan.notify_all()
        if self._callback is not None:
            try:
                self._callback(scan)
            except Exception as e:  # callback hatası okuma thread'ini düşürmesin
                print(f"[rplidar] callback hatası: {e}")

    def latest_scan(self) -> Optional[Scan]:
        """En son tamamlanan tur (yoksa None). Beklemez."""
        with self._lock:
            return self._latest

    def wait_scan(self, timeout: float = 1.0) -> Optional[Scan]:
        """Yeni bir tur tamamlanana kadar bekler."""
        with self._new_scan:
            count = self.scan_count
            self._new_scan.wait_for(lambda: self.scan_count != count, timeout=timeout)
            return self._latest if self.scan_count != count else None


def _main() -> None:
    ap = argparse.ArgumentParser(description="RPLIDAR C1 hızlı test")
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=460800)
    ap.add_argument("--sure", type=float, default=5.0, help="kaç saniye okunacak")
    args = ap.parse_args()

    with RPLidarC1(args.port, args.baud) as lidar:
        print("Cihaz bilgisi:", lidar.get_info())
        status, err = lidar.get_health()
        print(f"Sağlık: {status} (hata kodu {err})")
        if status == "Hata":
            print("Reset atılıyor...")
            lidar.reset()

        lidar.start()
        t0 = time.monotonic()
        last = None
        while time.monotonic() - t0 < args.sure:
            scan = lidar.wait_scan(timeout=2.0)
            if scan is None:
                print("Tarama gelmiyor! Kablo, güç ve baud hızını kontrol edin.")
                continue
            hz = 1.0 / (scan.stamp - last) if last else float("nan")
            last = scan.stamp
            front = scan.dist_mm[(scan.angle_deg < 5) | (scan.angle_deg > 355)]
            front_txt = f"{front.min():.0f} mm" if len(front) else "-"
            print(
                f"tur {lidar.scan_count:4d} | {len(scan):4d} nokta | {hz:4.1f} Hz | "
                f"min {scan.dist_mm.min():6.0f} mm | max {scan.dist_mm.max():6.0f} mm | "
                f"0° yönünde en yakın: {front_txt}"
            )
        print(f"Senkron hatası (atlanan bayt): {lidar.parser.bad_bytes}")


if __name__ == "__main__":
    _main()
