// Serial test for the ESP32: flash this first, before carlink_esp32.
//
// Open the Serial Monitor at 115200 baud. Every second the board prints a line
// with its uptime and blinks its LED. At start (and when you type "info") it
// prints the chip model, which tells you which ESP32 you have.
// Anything else you type is echoed back, so you can check both directions.
//
// Works on the Arduino-ESP32 core 2.x and 3.x, on any ESP32 board.

#include <Arduino.h>

#ifndef LED_BUILTIN
#define LED_BUILTIN 2  // blue LED on most ESP32 DevKits; harmless if there is none
#endif

static unsigned long lastPrint = 0;
static bool ledOn = false;
static String line;

static void printInfo() {
  Serial.println();
  Serial.println("=== ESP32 serial test ===");
  Serial.printf("Chip model    : %s (revision %d)\n", ESP.getChipModel(), ESP.getChipRevision());
  Serial.printf("CPU cores     : %d at %lu MHz\n", ESP.getChipCores(), (unsigned long)ESP.getCpuFreqMHz());
  Serial.printf("Flash size    : %lu MB\n", (unsigned long)(ESP.getFlashChipSize() / (1024 * 1024)));
  Serial.printf("Free heap     : %lu bytes\n", (unsigned long)ESP.getFreeHeap());
  uint64_t mac = ESP.getEfuseMac();
  Serial.printf("MAC address   : %02X:%02X:%02X:%02X:%02X:%02X\n",
                (int)(mac & 0xFF), (int)((mac >> 8) & 0xFF), (int)((mac >> 16) & 0xFF),
                (int)((mac >> 24) & 0xFF), (int)((mac >> 32) & 0xFF), (int)((mac >> 40) & 0xFF));
  Serial.println("Type something and press Enter: it is echoed back. Type 'info' to see this again.");
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  // Boards with native USB (ESP32-S3 / C3) need a moment before the port is open.
  unsigned long start = millis();
  while (!Serial && millis() - start < 3000) delay(10);
  delay(200);

  pinMode(LED_BUILTIN, OUTPUT);
  printInfo();
}

void loop() {
  // Once per second: blink and print a heartbeat.
  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();
    ledOn = !ledOn;
    digitalWrite(LED_BUILTIN, ledOn ? HIGH : LOW);
    Serial.printf("alive, uptime %lu s\n", lastPrint / 1000);
  }

  // Echo whatever comes in, line by line.
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      line.trim();
      if (line == "info") printInfo();
      else if (line.length() > 0) Serial.printf("you sent: \"%s\" (%u characters)\n", line.c_str(), line.length());
      line = "";
    } else if (line.length() < 200) {
      line += c;
    }
  }
}
