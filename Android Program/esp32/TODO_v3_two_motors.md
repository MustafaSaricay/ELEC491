# TODO: drive the two motors separately (PCB v3)

Note for whoever (person or agent) picks this up. Written 2026-12-23. **Status: not started.** No firmware or Pi code has been changed for v3 yet.

## Why

Up to PCB v2 both TMC2209 drivers share STEP, DIR and EN, so both motors always make the same steps. PCB v3 (`pcb/v3/`, silkscreen "rev 0.3") gives each driver its own STEP and DIR:

| Signal | Motor 1 (U2, J12) | Motor 2 (U3, J13) |
|---|---|---|
| STEP | GPIO25 (as before) | **GPIO19** (new) |
| DIR | GPIO26 (as before) | **GPIO18** (new) |
| EN (active low) | GPIO27 | GPIO27 (shared on purpose: one pin turns both off) |

The current firmware only drives GPIO25/26, so **on v3 it turns motor 1 only**. Workaround until this is done: leave U3 out of its socket and plug motor 2 into J15, which is in parallel with J12.

## Stage 1: both motors at the same speed (ESP32 only)

Goal: the car drives on v3 as it does on v2. No change to the serial protocol or the Pi.

1. `carlink_esp32/config.h`: replace `STEP_PIN` / `DIR_PIN` with a pair per motor (25/26 and 19/18), and add an invert flag per motor. Update the "both drivers share STEP / DIR" comments.
2. `carlink_esp32/carlink_esp32.ino`:
   - `onStepTick()` keeps `acc`, `pulseHigh` and `dir` for one motor in static variables. Give each motor its own set. It has several early `return`s, and one motor must not skip the other's work in that tick.
   - `targetSps` becomes one value per motor; `setMotor()` writes both. Keep EN handling, `MAX_SPS`, the watchdog and the `X` command acting on both motors.
   - `setup()`: set up the two new pins as outputs, low.
3. Update the wiring section of `README.md` here (it says both drivers get the same signals).

GPIO18/19 are not connected on v2, so the same firmware can run on both boards. On v2 both drivers follow motor 1's pins, so motor 2's invert flag has no effect there.

## Stage 2: different speeds in corners (ESP32 + Pi)

Only useful if the two motors drive the left and right wheels. **Ask the user to confirm this first**, and get the track width and wheelbase.

- Protocol: `C` and `S` carry one `steps_per_s`; two are needed. Change `protocol.h` and `pi/carlink/esp32.py` together, bump `PROTOCOL_VERSION` on both sides, and update `host_test/test_protocol.cpp` and `pi/tests/test_esp32.py`.
- Pi: compute left/right speed from the steering angle. Calibration belongs in `pi/config.toml`, not in the firmware.

## Checks

- Run `host_test/` and `pi/tests/`.
- On the bench, wheels off the ground: each motor alone, both together, direction of each, then stop sending commands and check that both motors turn off (watchdog, 250 ms).
- Never plug or unplug a motor while VS is on: it destroys the TMC2209.

## Related

- Perfboard backup (`protoboard_yerlesim.svg`, `pcb/protoboard/protoboard.py`) still has shared STEP/DIR as in v2. Wires 28 and 30 join the two drivers' STEP and DIR; the user was told to leave them unsoldered for now. To match v3, U3's STEP and DIR would go to GPIO19 and GPIO18 instead, and U2's to GPIO25 and GPIO26. Its self-check compares against the v2 netlist, so that has to change too.
- `esp32_circuit_2layer.svg` shows the v1/v2 circuit, not v3.
- PCB details: `pcb/README.md`, section "Version 3".
