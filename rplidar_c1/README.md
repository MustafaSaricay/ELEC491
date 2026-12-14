# RPLIDAR C1 + Raspberry Pi 5 (ROS'suz, Python)

| Dosya | Görev |
|---|---|
| `rplidar_c1.py` | Sürücü: seri protokol, arka plan okuma thread'i, tam tur (`Scan`) üretimi |
| `lidar_isleme.py` | Araç çerçevesine çevirme, ön/arka koridor engel mesafesi, kümeleme |
| `canli_gorsel.py` | Canlı çizim / PNG kaydı (montaj açısını doğrulamak için) |
| `99-rplidar.rules` | udev kuralı: LiDAR her zaman `/dev/rplidar` olur |

## Kurulum
```bash
sudo apt install python3-serial python3-numpy python3-matplotlib
sudo usermod -aG dialout $USER      # sonra oturumu kapatıp açın
sudo cp 99-rplidar.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

## Sırayla test
```bash
ls -l /dev/ttyUSB* /dev/rplidar
python3 rplidar_c1.py --port /dev/rplidar           # bilgi, sağlık, ~10 Hz tur
python3 canli_gorsel.py --port /dev/rplidar --kaydet tarama.png
python3 lidar_isleme.py --port /dev/rplidar         # ön/arka koridor mesafesi
```

## Kendi kodunuzda kullanım
```python
from rplidar_c1 import RPLidarC1
from lidar_isleme import LidarMontaj, AracBoyut, arac_cercevesine, koridor_mesafesi

lidar = RPLidarC1("/dev/rplidar"); lidar.connect(); lidar.start()
montaj, arac = LidarMontaj(x_m=0.08), AracBoyut()
while True:
    scan = lidar.wait_scan(1.0)
    pts = arac_cercevesine(scan, montaj, govde_disla=arac)   # (N,2) metre, x ileri y sol
    if koridor_mesafesi(pts, arac) < 0.15:
        ...  # ESP32'ye dur komutu
```
