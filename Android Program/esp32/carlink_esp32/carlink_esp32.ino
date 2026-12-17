// CarLink ESP32 motor midlayer.
//
// The Raspberry Pi sends a setpoint over USB serial 50 times a second
// (servo pulse in microseconds, stepper speed in steps/s). This firmware:
//   - drives the steering servo with LEDC hardware PWM,
//   - generates STEP pulses from a hardware-timer interrupt, with DIR and EN,
//   - replies to every command with the values it applied,
//   - stops the motor by itself when no valid command arrives for WATCHDOG_MS.
//
// Needs the Arduino-ESP32 core 3.x (Boards Manager: "esp32" by Espressif, >= 3.0).
// Protocol: protocol.h. Pins and limits: config.h.

#include <Arduino.h>
#include <driver/gpio.h>

#include "config.h"
#include "protocol.h"

#if !defined(ESP_ARDUINO_VERSION_MAJOR) || ESP_ARDUINO_VERSION_MAJOR < 3
#error "Needs the Arduino-ESP32 core 3.x (Tools > Board > Boards Manager > esp32 >= 3.0)"
#endif

using namespace carlink;

// ---- Stepper: fixed-rate timer interrupt with a phase accumulator -------------
// Every tick adds |sps| to the accumulator; each time it passes STEP_TICK_HZ one
// step pulse starts (high for one tick). A change of direction sets DIR and
// waits one tick before the next step (DIR setup time).

static hw_timer_t* stepTimer = nullptr;
static volatile int32_t targetSps = 0;  // written by loop(), read by the ISR

void ARDUINO_ISR_ATTR onStepTick() {
  static uint32_t acc = 0;
  static bool pulseHigh = false;
  static int8_t dir = 0;

  if (pulseHigh) {
    gpio_set_level((gpio_num_t)STEP_PIN, 0);
    pulseHigh = false;
    return;
  }
  int32_t sps = targetSps;
  if (sps == 0) {
    acc = 0;
    return;
  }
  int8_t want = sps > 0 ? 1 : -1;
  if (want != dir) {
    gpio_set_level((gpio_num_t)DIR_PIN, want > 0 ? 1 : 0);
    dir = want;
    return;
  }
  acc += (uint32_t)(sps > 0 ? sps : -sps);
  if (acc >= STEP_TICK_HZ) {
    acc -= STEP_TICK_HZ;
    gpio_set_level((gpio_num_t)STEP_PIN, 1);
    pulseHigh = true;
  }
}

static bool driverEnabled = false;

static void setDriverEnabled(bool on) {
  driverEnabled = on;
  if (EN_PIN >= 0) digitalWrite(EN_PIN, (on != EN_ACTIVE_LOW) ? HIGH : LOW);
}

static long clampL(long v, long lo, long hi) { return v < lo ? lo : (v > hi ? hi : v); }

static void setMotor(long sps, bool hold) {
  sps = clampL(sps, -MAX_SPS, MAX_SPS);
  bool wantEnabled = sps != 0 || hold;
  if (wantEnabled && !driverEnabled) {
    setDriverEnabled(true);
    if (sps != 0) delayMicroseconds(EN_SETUP_US);
  }
  targetSps = sps;
  if (!wantEnabled && driverEnabled) {
    delayMicroseconds(50);  // let a pulse in progress finish
    setDriverEnabled(false);
  }
}

// ---- Servo ----------------------------------------------------------------------

static long servoUs = 0;  // 0 = no pulse yet (until the first command)

static void setServo(long us) {
  us = clampL(us, SERVO_MIN_US, SERVO_MAX_US);
  if (us == servoUs) return;
  servoUs = us;
  const uint32_t periodUs = 1000000UL / SERVO_FREQ_HZ;
  ledcWrite(SERVO_PIN, (uint32_t)((uint64_t)us * ((1UL << SERVO_RES_BITS) - 1) / periodUs));
}

// ---- Serial ---------------------------------------------------------------------

static LineReader reader;
static uint32_t lastCmdMs = 0;
static bool everCommanded = false;
static bool watchdogTripped = false;  // since the previous command (reported once)

static void sendFrame(const char* buf, size_t n) {
  // Never block the loop: drop the reply if the Pi is not reading.
  if (n && Serial.availableForWrite() >= (int)n) Serial.write((const uint8_t*)buf, n);
}

static void handle(const Command& c) {
  if (c.type == 'X') {
    setMotor(0, false);
    return;
  }
  long flags = (watchdogTripped && everCommanded) ? ST_WATCHDOG : 0;
  watchdogTripped = false;
  everCommanded = true;
  lastCmdMs = millis();
  setServo(c.servoUs);
  setMotor(c.sps, c.flags & CMD_HOLD_ON_STOP);
  if (driverEnabled) flags |= ST_ENABLED;

  char buf[64];
  sendFrame(buf, statusFrame(buf, sizeof(buf), c.seq, servoUs, targetSps, flags));
}

void setup() {
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, LOW);
  if (EN_PIN >= 0) pinMode(EN_PIN, OUTPUT);
  setDriverEnabled(false);

  ledcAttach(SERVO_PIN, SERVO_FREQ_HZ, SERVO_RES_BITS);
  ledcWrite(SERVO_PIN, 0);  // no pulse until the Pi sends a position

  stepTimer = timerBegin(1000000);  // 1 MHz timer clock
  timerAttachInterrupt(stepTimer, &onStepTick);
  timerAlarm(stepTimer, 1000000 / STEP_TICK_HZ, true, 0);

  Serial.begin(SERIAL_BAUD);
  char buf[48];
  sendFrame(buf, helloFrame(buf, sizeof(buf)));
}

void loop() {
  while (Serial.available() > 0) {
    const char* line;
    size_t len;
    Command c;
    if (reader.feed((char)Serial.read(), line, len) && parseLine(line, len, c)) handle(c);
  }
  // Watchdog: commands stopped (Pi crashed, server hung, cable pulled).
  // The servo keeps its last pulse; only the motor is stopped.
  if (!watchdogTripped && millis() - lastCmdMs > WATCHDOG_MS) {
    setMotor(0, false);
    watchdogTripped = true;
  }
}
