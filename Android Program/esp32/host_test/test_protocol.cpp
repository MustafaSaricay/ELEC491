// Host test of protocol.h (no Arduino needed):
//   c++ -std=c++17 -Wall -Wextra -Werror -I../carlink_esp32 test_protocol.cpp -o /tmp/t && /tmp/t
// With --echo it reads lines on stdin and prints, for each, either the parsed
// command or "INVALID"; pi/tests/test_esp32.py uses that to check that the
// Python and C++ sides agree.

#include <stdio.h>
#include <string.h>

#include "protocol.h"

using namespace carlink;

static int failures = 0;
#define CHECK(cond)                                                \
  do {                                                             \
    if (!(cond)) {                                                 \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
      failures++;                                                  \
    }                                                              \
  } while (0)

static bool parse(const char* s, Command& c) { return parseLine(s, strlen(s), c); }

static void echo() {
  char line[256];
  while (fgets(line, sizeof(line), stdin)) {
    size_t n = strlen(line);
    if (n && line[n - 1] == '\n') line[--n] = 0;
    Command c;
    if (!parseLine(line, n, c)) puts("INVALID");
    else if (c.type == 'X') puts("X");
    else printf("C %ld %ld %ld %ld\n", c.seq, c.servoUs, c.sps, c.flags);
  }
  // Reply frames, for the Python parser.
  char buf[64];
  fwrite(buf, 1, statusFrame(buf, sizeof(buf), 65535, 1620, -2400, ST_ENABLED), stdout);
  fwrite(buf, 1, helloFrame(buf, sizeof(buf)), stdout);
}

int main(int argc, char** argv) {
  if (argc > 1 && strcmp(argv[1], "--echo") == 0) {
    echo();
    return 0;
  }
  Command c;
  char buf[64];

  // Round trip through the frame builder.
  size_t n = frame(buf, sizeof(buf), "C 7 1620 -984 1");
  CHECK(n == strlen(buf) && buf[n - 1] == '\n');
  CHECK(parseLine(buf, n - 1, c));
  CHECK(c.type == 'C' && c.seq == 7 && c.servoUs == 1620 && c.sps == -984 && c.flags == 1);

  CHECK(parse("X*58", c) && c.type == 'X');           // 'X' = 0x58
  CHECK(parse("X*58\r", c));                         // CRLF tolerated
  CHECK(!parse("X*59", c));                          // bad checksum
  CHECK(!parse("X", c));                             // no checksum
  CHECK(!parse("", c));

  n = frame(buf, sizeof(buf), "C 1 1500 0");         // too few fields
  CHECK(!parseLine(buf, n - 1, c));
  n = frame(buf, sizeof(buf), "C 1 1500 0 0 9");     // too many
  CHECK(!parseLine(buf, n - 1, c));
  n = frame(buf, sizeof(buf), "C 1 abc 0 0");        // not a number
  CHECK(!parseLine(buf, n - 1, c));
  n = frame(buf, sizeof(buf), "S 1 1500 0 0");       // our own reply type is not a command
  CHECK(!parseLine(buf, n - 1, c));

  // LineReader: noise before a frame, and an over-long line is dropped.
  LineReader r;
  const char* line;
  size_t len;
  const char* stream = "ets Jun  8 2016 boot garbage\nX*58\n";
  int got = 0;
  for (const char* p = stream; *p; p++)
    if (r.feed(*p, line, len) && parseLine(line, len, c)) got++;
  CHECK(got == 1 && c.type == 'X');
  for (int i = 0; i < 100; i++) CHECK(!r.feed('A', line, len));
  CHECK(!r.feed('\n', line, len));                   // overflowed line rejected
  got = 0;
  for (const char* p = "X*58\n"; *p; p++)
    if (r.feed(*p, line, len) && parseLine(line, len, c)) got++;
  CHECK(got == 1);                                   // and the reader recovers

  n = statusFrame(buf, sizeof(buf), 3, 1620, 0, ST_ENABLED);
  CHECK(strcmp(buf, "S 3 1620 0 2*67\n") == 0);

  if (failures) return 1;
  puts("protocol host test: all passed");
  return 0;
}
