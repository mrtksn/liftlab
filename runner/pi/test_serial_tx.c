/* The Pi's serial sender (serial_tx.h) on a made-up UART and clock: a program goes to the ESP32 while the Pi's program
 * keeps sending its knob frames, and the queue that grew behind it goes out after. A UART that takes nothing is
 * noticed, and afterwards it goes on with new frames only.
 *   cc -Irunner runner/pi/test_serial_tx.c runner/rn_link.c -o /tmp/test-serial-tx && /tmp/test-serial-tx */
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
static double clock_s = 100;
static double now_s(void) { return clock_s; }
/* the kernel's buffer (4 KB) and the wire behind it */
static double held, rate = 92160, drained_t = 100; static long taken;
static void drain(void) { held -= (clock_s - drained_t) * rate; if (held < 0) held = 0; drained_t = clock_s; }
static ssize_t uart_write(int fd, const void *p, size_t n) {
  (void)fd; (void)p; drain();
  const size_t room = held < 4095 ? (size_t)(4095 - held) : 0;
  if (!room) { errno = EAGAIN; return -1; }
  if (n > room) n = room;
  held += (double)n; taken += (long)n; return (ssize_t)n;
}
#define write uart_write
#include "serial_tx.h"
#undef write
static int fails;
#define CHECK(ok, what) do { const int o_ = (ok); printf("%s %s\n", o_ ? "ok  " : "FAIL", what); if (!o_) fails++; } while (0)
static void fresh(void) { tx_len = 0; tx_big = NULL; tx_since = 0; tx_failed = 0; tx_dropped = 0; tx_catch = 0; tx_quiet = 0; held = 0; rate = 92160; drained_t = clock_s; taken = 0; }
/* s seconds of dfb_pi's loop, a knob frame of n bytes per_s times a second */
static void run(double s, uint32_t n, double per_s) {
  static uint8_t k[512]; const double end = clock_s + s; double next = clock_s;
  while (clock_s < end && !tx_failed) { flush_link(3); if (per_s > 0 && clock_s >= next) { next += 1 / per_s; send_frame(3, 16, k, n); } clock_s += 0.002; }
}
int main(void) {
  static uint8_t prog[40 * 1024];
  for (int kb = 10; kb <= 40; kb += 10) for (uint32_t n = 188; n <= 260; n += 72) {
    fresh(); run(0.2, n, 120); tx_send_big(3, prog, (size_t)kb * 1024); run(2, n, 120);
    char what[120]; snprintf(what, sizeof what, "a program of %d KB with knob frames of %u bytes 120 times a second: all of it goes, the link stays up", kb, (unsigned)n);
    CHECK(!tx_failed && !tx_big && !tx_catch && tx_len < 600, what);
  }
  fresh(); run(0.1, 204, 120); rate = 0; held = 4095; { const double t = clock_s; run(1, 204, 120); CHECK(tx_failed && clock_s - t < 0.1, "the UART takes nothing any more: given up on within 0.1 s"); }
  fresh(); tx_send_big(3, prog, 25000); run(0.1, 204, 120); rate = 0; { const double t = clock_s; run(1, 204, 120); CHECK(tx_failed && clock_s - t < 0.35, "nor while a program goes: within 0.35 s"); }
  fresh(); tx_send_big(3, prog, 25000); while (tx_big && !tx_failed) run(0.002, 204, 120); run(0, 0, 0); { static uint8_t k[204]; for (int i = 0; i < 20; i++) send_frame(3, 16, k, 204); } rate = 0; { const double t = clock_s; run(1, 204, 120); CHECK(tx_failed && clock_s - t < 0.1, "nor as the queue behind it goes out: within 0.1 s"); }
  {   /* after that: what waited is gone, silence (the ESP32 forgets the frame that broke off), then what came since, whole */
    fresh(); static uint8_t k[204]; for (int i = 0; i < 30; i++) send_frame(3, 16, k, 204); rate = 0; held = 4095; run(1, 204, 120);
    tx_reset(); rate = 92160; held = 0; drained_t = clock_s; taken = 0; const double t = clock_s; uint8_t stop[4] = { 1 }; send_frame(3, 17, stop, 4);
    while (clock_s - t < 0.055) { flush_link(3); clock_s += 0.002; } const long quiet = taken; run(0.02, 0, 0);
    CHECK(!tx_failed && !quiet && taken == 15 && !tx_len, "after a stall: 50 ms of silence, then only what was sent since (a Stop too)");
  }
  printf("%s\n", fails ? "FAILED" : "the Pi's serial sender: passed"); return fails != 0;
}
