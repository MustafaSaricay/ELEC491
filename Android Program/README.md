# CarLink: Android app ↔ Raspberry Pi link

Phone remote for the ELEC 491 parking car.
- **Final use:** PARK, SUMMON, STOP, E-STOP.
- **Development:** also steering plus hold-to-drive FORWARD and REVERSE, to test the motors and servo.
  The manual controls can be switched off in the app (connect screen) and on the Pi (`allow_manual = false`).

```
android/   Kotlin + Jetpack Compose app (OkHttp WebSocket client)
pi/        Python server: WebSocket + vehicle state machine + separate motor-control process
esp32/     optional ESP32 firmware: the Pi sends setpoints over USB, the ESP32 drives servo + stepper
PROTOCOL.md  message format and safety layers. Change both sides together.
```

## 1. Try it without the car (laptop)

```bash
cd pi
python3 -m venv .venv && .venv/bin/pip install -e '.[dev]'
.venv/bin/python -m pytest              # 27 tests, ~8 s
.venv/bin/python -m carlink --mock -v   # prints ws://<laptop-ip>:8770 and the token
```
Open the app on a phone on the same Wi-Fi, enter the laptop's IP, port 8770 and the token.
With `-v` the server logs every throttle/steering value it would apply.

## 2. Raspberry Pi 5 setup

1. **Hardware PWM.** Add `dtoverlay=pwm-2chan` to `/boot/firmware/config.txt` and reboot.
   This gives GPIO18 → steering servo signal and GPIO19 → motor driver ENA/PWMA.
   The server finds the right `/sys/class/pwm/pwmchipN` by itself; check with `ls -l /sys/class/pwm/`.
2. **Wiring (defaults in `pi/config.toml`).** Driver IN1 = GPIO23, IN2 = GPIO24. TB6612 STBY: set `standby_pin`.
   Servo powered from the motor/servo rail, **not** the Pi's 5 V, with a common ground.
3. **Install:**
   ```bash
   git clone ... ~/carlink && cd ~/carlink/pi      # or copy the pi/ folder
   python3 -m venv .venv && .venv/bin/pip install -e '.[pi]'
   .venv/bin/python -m carlink                      # first run generates and prints the token
   ```
   The token is stored in `~/.config/carlink/token`. You can also set it in `config.toml` or `CARLINK_TOKEN`.
4. **Calibrate before driving.** Lift the wheels off the ground, then:
   - set `center_us` so the wheels point straight, and `left_us` / `right_us` to the steering limits (no servo buzzing at the ends);
   - raise `min_duty` until the slowest FORWARD press just turns the wheels;
   - set `invert = true` if FORWARD drives backwards.
5. **LiDAR (RPLIDAR C1 over USB, optional).** The driver is in `../rplidar_c1/`; the server loads it from there.
   ```bash
   sudo usermod -aG dialout $USER                        # serial port access; log out and back in
   sudo cp ../../rplidar_c1/99-rplidar.rules /etc/udev/rules.d/
   sudo udevadm control --reload-rules && sudo udevadm trigger   # LiDAR appears as /dev/rplidar
   .venv/bin/pip install -e '.[pi]'                      # numpy + pyserial
   ```
   Set the mounting position in the `[lidar]` section of `config.toml`, and `enabled = false` to run without one.
   The app then shows a live top-down view of the scan (tap it to zoom). `--mock` simulates a LiDAR in a 2 × 2 m room.
6. **ESP32 motor midlayer (optional).** Instead of driving the servo and stepper from the Pi's GPIO,
   the Pi can send setpoints over USB to an ESP32. The ESP32 then makes the pulses with hardware timers and stops the motor on its own
   if the Pi goes quiet. To use it, flash `esp32/carlink_esp32`, plug the ESP32 into the Pi and set `[esp32] enabled = true`.
   Wiring, flashing and the protocol are in [esp32/README.md](esp32/README.md).
7. **Start at boot (optional):** see `pi/deploy/carlink.service`. It runs as a normal user, with the
   capability for real-time priority on the motor process.

## 3. Wi-Fi

Either put the phone and the Pi on the same router, or make the Pi a hotspot:
```bash
sudo nmcli dev wifi hotspot ifname wlan0 ssid elec491-car password <8+ chars>
```
The Pi is then `10.42.0.1`, which is the app's default address.
The app binds its socket to Wi-Fi, so it works even when Android warns that "this network has no internet".

## 4. Android app

Open `android/` in Android Studio and press Run, or build from the command line:
```bash
cd android && JAVA_HOME=~/development/android-studio/jbr ./gradlew assembleDebug
adb install -r app/build/outputs/apk/debug/app-debug.apk
```
- **Connect screen:** Pi address, port, token, and the "Manual driving controls" switch. Saved between launches.
- **Control screen (landscape):**
  - steering slider on the left (springs back to centre on release);
  - PARK, SUMMON, STOP, E-STOP in the middle;
  - FORWARD and REVERSE hold buttons and a speed limit on the right.
  - The top bar shows link state, round-trip time, the vehicle state and the throttle/steering the car actually applied.
- PARK and SUMMON are wired end to end, but the Pi answers "not available yet". The autonomy stack plugs in at `pi/carlink/autonomy.py` (`start` / `step` / `cancel` / `pose`).

## What is not done yet

- Autonomy (park/summon) on the Pi: only the interface exists.
- Encoders and the speed PID: manual throttle is open loop (PWM duty), capped by `manual_max_throttle`.
- Battery monitoring, so `battery_v` is always null.
- Summon target picked on a testbed map: the protocol already accepts `target`.
- Traffic is plain `ws://` on the local network. The token keeps strangers from driving the car, but anyone on that network can read it.
