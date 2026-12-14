"""
LiDAR noktalarını araç çerçevesinde canlı çizer (montaj açısını doğrulamak için).

Ekranlı/VNC ile:     python3 canli_gorsel.py
Ekransız (SSH) ile:  python3 canli_gorsel.py --kaydet tarama.png   (tek tur kaydeder)

Kontrol: aracın tam önüne bir kutu koyun; kutu grafikte +x ekseninde (sağa doğru),
aracın soluna koyduğunuz nesne +y'de (yukarıda) görünmeli. Değilse
LidarMontaj.yaw_deg veya saat_yonu ayarını düzeltin.

Bağımlılık: sudo apt install python3-matplotlib
"""

import argparse

import matplotlib

from lidar_isleme import AracBoyut, LidarMontaj, arac_cercevesine
from rplidar_c1 import RPLidarC1


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--menzil", type=float, default=1.5, help="eksen sınırı (m)")
    ap.add_argument("--kaydet", default=None, help="PNG dosyası; verilirse tek tur kaydedip çıkar")
    args = ap.parse_args()

    if args.kaydet:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    montaj, arac = LidarMontaj(), AracBoyut()
    fig, ax = plt.subplots(figsize=(6, 6))
    ax.set_aspect("equal")
    ax.set_xlim(-args.menzil, args.menzil)
    ax.set_ylim(-args.menzil, args.menzil)
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("x (ileri) [m]")
    ax.set_ylabel("y (sol) [m]")
    ax.add_patch(Rectangle((-arac.arka_kenar_m, -arac.genislik_m / 2),
                           arac.on_kenar_m + arac.arka_kenar_m, arac.genislik_m,
                           fill=False, color="tab:blue"))
    ax.plot([montaj.x_m], [montaj.y_m], "o", color="tab:blue")
    nokta = ax.scatter([], [], s=4, color="tab:red")

    with RPLidarC1(args.port) as lidar:
        lidar.start()
        if args.kaydet:
            for _ in range(3):  # ilk turlar eksik olabilir
                scan = lidar.wait_scan(2.0)
            nokta.set_offsets(arac_cercevesine(scan, montaj, govde_disla=arac))
            fig.savefig(args.kaydet, dpi=120)
            print(f"{args.kaydet} kaydedildi ({len(scan)} nokta)")
            return

        plt.ion()
        plt.show()
        while plt.fignum_exists(fig.number):
            scan = lidar.wait_scan(2.0)
            if scan is not None:
                nokta.set_offsets(arac_cercevesine(scan, montaj, govde_disla=arac))
                ax.set_title(f"{len(scan)} nokta")
            plt.pause(0.01)


if __name__ == "__main__":
    main()
