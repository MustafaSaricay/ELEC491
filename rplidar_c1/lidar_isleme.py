"""
LiDAR verisini araç çerçevesine çevirme ve engel tespiti.

Araç çerçevesi (ROS REP-103 ile aynı): x ileri, y sola, açı saat yönünün TERSİNE (+).
Simülatördeki (parksim) koordinatlarla aynı kuralı kullanırsanız EKF'ye doğrudan beslenir.

Çalıştırma (ön koridordaki en yakın engeli 10 Hz yazdırır):
    python3 lidar_isleme.py --port /dev/ttyUSB0
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass

import numpy as np

from rplidar_c1 import RPLidarC1, Scan


@dataclass
class LidarMontaj:
    """LiDAR'ın araç üzerindeki yeri. Montajdan sonra cetvelle ölçüp güncelleyin."""

    x_m: float = 0.08       # LiDAR merkezi, araç referans noktasının (arka aks ortası) ne kadar önünde
    y_m: float = 0.0        # sola +
    yaw_deg: float = 0.0    # LiDAR'ın 0° yönü ile aracın ileri yönü arasındaki açı (saat tersi +)
    saat_yonu: bool = True  # RPLIDAR açıları saat yönünde artar; çevirirken işaret değişir


@dataclass
class AracBoyut:
    on_kenar_m: float = 0.22    # referans noktasından ön tampona
    arka_kenar_m: float = 0.05  # referans noktasından arka tampona
    genislik_m: float = 0.134


def arac_cercevesine(
    scan: Scan,
    montaj: LidarMontaj,
    min_mm: float = 50.0,
    max_mm: float = 4000.0,
    min_kalite: int = 1,
    govde_disla: AracBoyut | None = None,
) -> np.ndarray:
    """Tur verisini araç çerçevesinde (N, 2) metre cinsinden noktalara çevirir.

    Noktalar açı sırasına göre kalır (kümelemede bu sıra kullanılır).
    govde_disla verilirse aracın kendi gövdesine/kablolarına düşen noktalar atılır.
    """
    m = (scan.dist_mm >= min_mm) & (scan.dist_mm <= max_mm) & (scan.quality >= min_kalite)
    a = scan.angle_deg[m].astype(np.float64)
    r = scan.dist_mm[m].astype(np.float64) / 1000.0

    order = np.argsort(a)
    a, r = a[order], r[order]

    sign = -1.0 if montaj.saat_yonu else 1.0
    th = np.radians(sign * a + montaj.yaw_deg)
    x = montaj.x_m + r * np.cos(th)
    y = montaj.y_m + r * np.sin(th)
    pts = np.column_stack([x, y])

    if govde_disla is not None:
        g = govde_disla
        icinde = (
            (pts[:, 0] < g.on_kenar_m + 0.01)
            & (pts[:, 0] > -g.arka_kenar_m - 0.01)
            & (np.abs(pts[:, 1]) < g.genislik_m / 2 + 0.01)
        )
        pts = pts[~icinde]
    return pts


def koridor_mesafesi(
    pts: np.ndarray,
    arac: AracBoyut,
    ileri: bool = True,
    uzunluk_m: float = 0.6,
    pay_m: float = 0.03,
    min_nokta: int = 2,
) -> float:
    """Aracın gideceği düz koridordaki en yakın engele mesafe (tampondan, metre).

    Engel yoksa math.inf döner. Tek noktalık gürültüyü yok saymak için
    koridorda en az min_nokta nokta olmalı.
    Not: Direksiyon kırıkken koridor yay şeklindedir; ilk sürüm için düz koridor yeterli.
    """
    yarim = arac.genislik_m / 2 + pay_m
    if ileri:
        d = pts[:, 0] - arac.on_kenar_m
    else:
        d = -pts[:, 0] - arac.arka_kenar_m
    m = (d > 0) & (d < uzunluk_m) & (np.abs(pts[:, 1]) < yarim)
    if np.count_nonzero(m) < min_nokta:
        return math.inf
    return float(np.sort(d[m])[min_nokta - 1])


@dataclass
class Kume:
    merkez: np.ndarray   # (x, y) metre
    genislik_m: float    # kümenin uç noktaları arası mesafe
    nokta_sayisi: int


def kumele(
    pts: np.ndarray,
    taban_esik_m: float = 0.05,
    aci_cozunurluk_deg: float = 0.72,
    lidar_xy: tuple[float, float] = (0.08, 0.0),
    min_nokta: int = 2,
) -> list[Kume]:
    """Açı sırasındaki ardışık noktaları mesafeye göre kümelere ayırır.

    Eşik mesafeyle büyür: uzaktaki noktalar arası boşluk r·Δθ kadar açıldığı için
    sabit bir eşik uzak nesneleri parçalar.
    """
    if len(pts) == 0:
        return []
    lx, ly = lidar_xy
    r = np.hypot(pts[:, 0] - lx, pts[:, 1] - ly)
    adim = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    esik = np.maximum(taban_esik_m, 3.0 * r[1:] * math.radians(aci_cozunurluk_deg))
    kirilma = np.nonzero(adim > esik)[0] + 1
    parcalar = np.split(np.arange(len(pts)), kirilma)

    # 360°'nin başı ve sonu aynı nesneye aitse birleştir
    if len(parcalar) > 1 and np.linalg.norm(pts[-1] - pts[0]) <= max(taban_esik_m, 3.0 * r[0] * math.radians(aci_cozunurluk_deg)):
        parcalar[0] = np.concatenate([parcalar[-1], parcalar[0]])
        parcalar.pop()

    kumeler = []
    for idx in parcalar:
        if len(idx) < min_nokta:
            continue
        p = pts[idx]
        kumeler.append(Kume(merkez=p.mean(axis=0), genislik_m=float(np.linalg.norm(p[-1] - p[0])), nokta_sayisi=len(idx)))
    return kumeler


def _main() -> None:
    ap = argparse.ArgumentParser(description="LiDAR ile ön/arka koridor engel kontrolü")
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--dur-mesafe", type=float, default=0.15, help="bu mesafenin altında DUR (m)")
    args = ap.parse_args()

    montaj = LidarMontaj()
    arac = AracBoyut()

    with RPLidarC1(args.port) as lidar:
        lidar.start()
        try:
            while True:
                scan = lidar.wait_scan(timeout=2.0)
                if scan is None:
                    print("Tarama yok!")
                    continue
                pts = arac_cercevesine(scan, montaj, govde_disla=arac)
                on = koridor_mesafesi(pts, arac, ileri=True)
                arka = koridor_mesafesi(pts, arac, ileri=False)
                kumeler = kumele(pts, lidar_xy=(montaj.x_m, montaj.y_m))
                kucuk = [k for k in kumeler if k.genislik_m < 0.15]  # küçük nesne adayları
                durum = "DUR" if min(on, arka) < args.dur_mesafe else "ok "
                print(
                    f"{durum} | ön: {on:5.2f} m | arka: {arka:5.2f} m | "
                    f"{len(kumeler):2d} küme, {len(kucuk):2d} küçük nesne"
                )
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    _main()
