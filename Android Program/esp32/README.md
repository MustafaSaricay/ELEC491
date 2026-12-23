# ESP32 motor midlayer

> **Open task:** PCB v3 has separate STEP/DIR lines per motor, and this firmware does not drive motor 2's yet. See [TODO_v3_two_motors.md](TODO_v3_two_motors.md).

```
App ──Wi-Fi──► Pi: server.py → control.py (50 Hz, slew limit, e-stop, stale check)
                      │ esp32.py: "C <seq> <servo_us> <steps/s> <flags>*XX"
                      ▼ USB serial, 115200
                    ESP32 (this firmware)
                      ├─ LEDC PWM, 50 Hz           → steering servo
                      ├─ 40 kHz timer interrupt    → STEP / DIR / EN → stepper driver
                      └─ watchdog: no command for 250 ms → motor off
                      ▲ "S <seq> <servo_us> <steps/s> <flags>*XX" after every command
```

The Pi does all the thinking and keeps the calibration (`pi/config.toml`): it turns
throttle/steer into a servo pulse in µs and a stepper speed in steps/s. The ESP32 executes
those values with hardware timing and stops the motor on its own if the Pi goes quiet.

## Wiring (defaults in `carlink_esp32/config.h`, ESP32 DevKit / WROOM-32)

Diagram: [pinout.svg](../../pinout.svg) in the repository root.
Single-layer PCB concept (sockets, connectors, routing): [esp32_pcb_layout.svg](../../esp32_pcb_layout.svg). It still shows
only one driver, and proposes different pins (EN GPIO23, STEP GPIO19, DIR GPIO18) so no traces cross.

**Two stepper motors**, each on its own **TMC2209** (standalone STEP/DIR mode, no UART). Both drivers get the same
STEP, DIR and EN signals from the ESP32, so both motors make exactly the same steps. The firmware and the Pi code
treat them as one motor; nothing changes in software. Each motor has its own driver, so each gets the full current
(two motors in parallel on one driver would share it).

| ESP32 | goes to |
|---|---|
| GPIO13 | servo signal |
| GPIO27 | EN of both TMC2209s (active low). Set `EN_PIN -1` if it isn't wired |
| GPIO25 | STEP of both TMC2209s |
| GPIO26 | DIR of both TMC2209s |
| 3V3 | VIO (logic supply) of both TMC2209s |
| GND | both TMC2209 logic GNDs, servo GND, common ground |
| USB | Raspberry Pi USB port: power and serial |

Driver module: **BigTreeTech TMC2209 V1.3**. Pin order, top view (left / right side):
EN, MS1, MS2, RX, TX, CLK, STEP, DIR / VS, GND, A2, A1, B1, B2, VIO, GND.

Each driver is wired the same way:

| TMC2209 (each) | goes to |
|---|---|
| VS / GND (top right) | EMS output (4.75–29 V), a separate wire pair per driver, with its own 100 µF capacitor (C3) across VS/GND |
| A2, A1, B1, B2 | its motor's cable **green, yellow, white, red**, in that order: coil A = green + yellow, coil B = white + red |
| VIO / GND (bottom right) | ESP32 3V3 / GND |
| EN, STEP, DIR | ESP32 GPIO27, GPIO25, GPIO26 |
| MS1, MS2 | leave open: 1/8 microstep, which matches `steps_per_rev = 1600` in `pi/config.toml` |
| RX, TX, CLK | not connected |

- **Check the coil pairs before powering.** With a multimeter you should read a few ohms between green and yellow, a few ohms between white and red, and an open circuit between the pairs.
  If the pairs are different, regroup the wires so each coil goes to A1/A2 or B1/B2. Wrong pairs make the motor buzz without turning.
- **Wrong direction?** If both motors turn the wrong way, set `invert = true` in `[motor]` of `pi/config.toml`.
  If only one does (for example the motors face each other on the left and right wheel), swap the two wires of one coil
  on that motor only (green ↔ yellow), with the power off.
- **Same force:** set both Vref potentiometers to the same voltage.

**Power:** battery → EMS. The EMS output feeds the TMC2209 VS (motor supply, called VM in the datasheet) directly, plus one 5.1 V step-down that powers both the Pi
(on GPIO pins 2/4 = 5 V and 6 = GND, or USB-C) and the servo V+. The Pi then powers the ESP32 over USB.

- **Step-down size.** Pi 5 (up to 5 A) plus servo peaks (1–2 A when it stalls or starts): use a 6 A or larger step-down.
- **Servo on the Pi's rail.** Put a 470–1000 µF capacitor at the servo connector and keep the servo's power wires short.
  If the Pi reboots when steering, or `vcgencmd get_throttled` is not `0x0`, give the servo its own step-down.

- **Motor current.** Set it with each TMC2209's Vref potentiometer before driving (see the module's datasheet for the Vref → current formula).
- **Supply current.** Two motors draw twice the VS current: size the EMS output, its wires and the fuse for both.
- **Never plug or unplug the motor while VS is on**: it destroys the TMC2209.
- **Grounds.** All grounds must be common: EMS, step-down, Pi, ESP32, TMC2209 and servo.
- **Never power** the servo or the motor from the ESP32's 3V3 or 5V pins; 3V3 only feeds the TMC2209 VIO (a few mA).
- **Other boards.** On an ESP32-S3 or -C3, pins 25–27 don't exist; change them in `config.h`.

## Flashing

**First, a serial test.** Flash `serial_test/serial_test.ino` before the real firmware. It prints the chip model
(which tells you which ESP32 you have), blinks the LED, prints `alive, uptime N s` every second and echoes what
you type. If that works, the board, the USB cable, the driver and the upload all work.

1. Install the Arduino IDE. In **Boards Manager**, install **esp32 by Espressif, version 3.x**. The firmware uses the 3.x timer and LEDC API, and refuses to build on 2.x.
2. Open `carlink_esp32/carlink_esp32.ino` and select your board (e.g. *ESP32 Dev Module*) and its port, then Upload.
3. Check it in the Serial Monitor at 115200 baud. After a reset it prints `H carlink-esp32 1*..`.
   Typing `X*58` and pressing Enter (Newline line ending) is a valid "motor off" frame.

With arduino-cli:
```bash
arduino-cli core install esp32:esp32
arduino-cli compile --fqbn esp32:esp32:esp32 carlink_esp32
arduino-cli upload  --fqbn esp32:esp32:esp32 -p /dev/ttyUSB0 carlink_esp32
```

## Switching the Pi over

1. Plug the ESP32 into the Pi. Set up `/dev/carlink-esp32` with `pi/deploy/99-carlink-esp32.rules`.
   Read the note in that file: the LiDAR adapter may use the same USB chip. You can also skip the rule and set
   `port` to the `/dev/serial/by-id/...` path of the ESP32.
2. In `pi/config.toml`, set `[esp32] enabled = true`. `[motor] type` must be `"stepper"`.
   The Pi's own GPIO pins are then left alone, and the calibration values still apply.
3. Lift the wheels and start `python -m carlink -v`. The log shows `ESP32 motor controller answering on ...`.
   The app's status messages now carry `"esp32": {"ok": true, "resets": 0}`.

## Safety layers

| Failure | What stops the motor |
|---|---|
| App silent, server state machine | heartbeat / drive timeouts (unchanged) |
| Server hung | control process: setpoint older than 250 ms → throttle 0 (unchanged) |
| ESP32 not answering, cable pulled | Pi: `healthy = False` → throttle 0, and it retries the port every 1 s |
| Control process killed | server sends `X` frames to the ESP32 |
| Pi crashed, USB unplugged, anything else | **ESP32 watchdog**: no valid command for 250 ms → steps stop, driver disabled |

On a watchdog stop, the servo keeps its last pulse; only the motor stops.
If the ESP32 reboots while driving (e.g. a brown-out when the motor starts), the Pi logs
`ESP32 reset while running` and counts it in `esp32.resets`.

## Protocol

ASCII lines, `<body>*<xor>\n`, where `<xor>` is the XOR of every byte of `<body>` written as 2 hex digits.
Lines with a bad checksum are ignored, which also covers the ESP32 boot log.

| Direction | Frame | Meaning |
|---|---|---|
| Pi → ESP32 | `C <seq> <servo_us> <steps_per_s> <flags>` | setpoint, 50 Hz. `flags` bit 0: keep the driver enabled at 0 steps/s |
| Pi → ESP32 | `X` | motor off now |
| ESP32 → Pi | `S <seq> <servo_us> <steps_per_s> <flags>` | reply to every `C` with the applied (clamped) values. `flags` bit 0: the watchdog fired since the last command; bit 1: driver enabled |
| ESP32 → Pi | `H carlink-esp32 <protocol>` | once after boot |

The firmware clamps the servo pulse to 900–2100 µs and the speed to ±6000 steps/s, whatever the Pi sends.
`carlink_esp32/protocol.h` is the C++ side, and `pi/carlink/esp32.py` is the Python side. Change them together and bump `PROTOCOL_VERSION`.
`host_test/test_protocol.cpp` tests the C++ parser on a laptop. `pi/tests/test_esp32.py` compiles it and checks that both sides agree.
