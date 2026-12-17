// Board wiring and firmware limits. Calibration (servo pulse widths, steps/s range,
// invert, hold_on_stop) is NOT here: it stays in pi/config.toml and the Pi sends
// physical values (microseconds, steps/s) in every command.
#pragma once

// ---- Pins (ESP32 DevKit / WROOM-32 defaults) --------------------------------
// Avoid the strapping pins 0, 2, 5, 12, 15 and the input-only pins 34-39.
// On an ESP32-S3 or -C3 board pick other pins: 25-27 do not exist there.
#define SERVO_PIN 13   // steering servo signal
#define STEP_PIN 25    // STEP of both TMC2209 drivers (they share STEP / DIR / EN)
#define DIR_PIN 26     // DIR of both TMC2209 drivers
#define EN_PIN 27      // EN of both TMC2209 drivers; -1 if not wired
// VIO of both TMC2209s <- ESP32 3V3. MS1/MS2 open = 1/8 microstep (pi/config.toml steps_per_rev = 1600).

#define EN_ACTIVE_LOW true  // TMC2209 (and A4988 / DRV8825): LOW = enabled

// ---- Serial ------------------------------------------------------------------
#define SERIAL_BAUD 115200  // must match [esp32] baudrate in pi/config.toml

// ---- Safety ------------------------------------------------------------------
#define WATCHDOG_MS 250     // no valid command for this long -> motor off
#define SERVO_MIN_US 800    // pulses outside this range are clamped
#define SERVO_MAX_US 2300
#define MAX_SPS 6000        // hard cap on |steps/s|, whatever the Pi asks for

// ---- Stepper timing ------------------------------------------------------------
// STEP pulses come from a 40 kHz timer interrupt: each step pulse is 25 us high,
// and its timing jitter is at most 25 us (the Pi's Python thread was ~ms).
#define STEP_TICK_HZ 40000
#define EN_SETUP_US 1000    // wait after enabling the driver before the first step

// ---- Servo PWM -----------------------------------------------------------------
#define SERVO_FREQ_HZ 50
#define SERVO_RES_BITS 14   // 20000 us / 2^14 = 1.2 us per count (max on S3/C3)
