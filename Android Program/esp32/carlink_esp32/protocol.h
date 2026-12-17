// CarLink Pi <-> ESP32 serial protocol. Plain C++ with no Arduino dependency,
// so host_test/ can compile and test it on a laptop.
//
//   Pi    -> ESP32   C <seq> <servo_us> <steps_per_s> <flags>*<xor>\n   command, 50 Hz
//                    X*<xor>\n                                          motor off now
//   ESP32 -> Pi      S <seq> <servo_us> <steps_per_s> <flags>*<xor>\n   reply to every C
//                    H carlink-esp32 <protocol>*<xor>\n                 once after boot
//
// <xor>: XOR of every byte before '*', two uppercase hex digits.
// Must match pi/carlink/esp32.py. Bump PROTOCOL_VERSION on both sides together.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

namespace carlink {

constexpr int PROTOCOL_VERSION = 1;

// Command flags (Pi -> ESP32)
constexpr long CMD_HOLD_ON_STOP = 0x01;
// Status flags (ESP32 -> Pi)
constexpr long ST_WATCHDOG = 0x01;  // watchdog stopped the motor since the previous command
constexpr long ST_ENABLED = 0x02;   // stepper driver enable output is active

struct Command {
  char type = 0;  // 'C' or 'X'
  long seq = 0, servoUs = 0, sps = 0, flags = 0;
};

inline uint8_t checksum(const char* s, size_t n) {
  uint8_t x = 0;
  for (size_t i = 0; i < n; i++) x ^= (uint8_t)s[i];
  return x;
}

inline int hexDigit(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// Parse one line (without '\n'; a trailing '\r' is allowed). False for noise,
// a bad checksum or a malformed command.
inline bool parseLine(const char* line, size_t len, Command& out) {
  while (len && (line[len - 1] == '\r' || line[len - 1] == ' ')) len--;
  if (len < 4 || line[len - 3] != '*') return false;
  int hi = hexDigit(line[len - 2]), lo = hexDigit(line[len - 1]);
  size_t bodyLen = len - 3;
  if (hi < 0 || lo < 0 || checksum(line, bodyLen) != (uint8_t)(hi * 16 + lo)) return false;

  // Copy the body so strtol stops at its end.
  char body[64];
  if (bodyLen >= sizeof(body)) return false;
  for (size_t i = 0; i < bodyLen; i++) body[i] = line[i];
  body[bodyLen] = 0;

  if (bodyLen == 1 && body[0] == 'X') {
    out = Command();
    out.type = 'X';
    return true;
  }
  if (body[0] != 'C' || body[1] != ' ') return false;
  long v[4];
  const char* p = body + 1;
  for (int i = 0; i < 4; i++) {
    if (*p != ' ') return false;
    char* end;
    v[i] = strtol(p + 1, &end, 10);
    if (end == p + 1) return false;  // no digits
    p = end;
  }
  if (*p != 0) return false;  // trailing junk
  out.type = 'C';
  out.seq = v[0];
  out.servoUs = v[1];
  out.sps = v[2];
  out.flags = v[3];
  return true;
}

// Write "<body>*XX\n" into buf. Returns the length, or 0 if it does not fit.
inline size_t frame(char* buf, size_t cap, const char* body) {
  size_t n = 0;
  while (body[n]) n++;
  if (n + 4 >= cap) return 0;
  for (size_t i = 0; i < n; i++) buf[i] = body[i];
  snprintf(buf + n, cap - n, "*%02X\n", checksum(body, n));
  return n + 4;
}

inline size_t statusFrame(char* buf, size_t cap, long seq, long servoUs, long sps, long flags) {
  char body[48];
  snprintf(body, sizeof(body), "S %ld %ld %ld %ld", seq, servoUs, sps, flags);
  return frame(buf, cap, body);
}

inline size_t helloFrame(char* buf, size_t cap) {
  char body[32];
  snprintf(body, sizeof(body), "H carlink-esp32 %d", PROTOCOL_VERSION);
  return frame(buf, cap, body);
}

// Collects bytes into lines. Over-long lines (noise) are dropped whole.
class LineReader {
 public:
  // Feed one byte; returns true when `line`/`len` hold a complete line.
  bool feed(char c, const char*& line, size_t& len) {
    if (c == '\n') {
      bool ok = !overflow_;
      len = n_;
      line = buf_;
      n_ = 0;
      overflow_ = false;
      return ok;
    }
    if (n_ < sizeof(buf_)) buf_[n_++] = c;
    else overflow_ = true;
    return false;
  }

 private:
  char buf_[64];
  size_t n_ = 0;
  bool overflow_ = false;
};

}  // namespace carlink
