/* The rangefinder on the Pi's I²C (range_tof250.c) with a module that drops out, as a real one did 419 times in a day:
 * its first reading afterwards is its own address byte, 1.64 m, and must not reach the flight program.
 *   cc -Irunner/fc runner/pi/test_range_tof250.c -lm -o /tmp/test-range && /tmp/test-range */
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/ioctl.h>
static int m_cm = 50, m_dead, m_echo;   /* the distance it measures; not answering; readings that give its address back */
static int m_open(const char *p, int f) { (void)p; (void)f; return 7; }
static int m_ioctl(int fd, unsigned long q, long a) { (void)fd; (void)q; (void)a; return 0; }
static int m_write(int fd, const void *b, size_t n) { (void)fd; (void)b; if (m_dead) { errno = EIO; return -1; } return (int)n; }
static int m_read(int fd, void *b, size_t n) {
  (void)fd; if (m_dead) { errno = EIO; return -1; }
  const int v = m_echo > 0 ? m_echo--, 0xA4 : m_cm; ((uint8_t *)b)[0] = (uint8_t)(v >> 8); ((uint8_t *)b)[1] = (uint8_t)v; return (int)n;
}
#define open m_open
#define ioctl(fd, q, a) m_ioctl(fd, (unsigned long)(q), (long)(a))
#define write m_write
#define read m_read
#undef _DEFAULT_SOURCE   /* (it defines it itself; glibc has by now) */
#include "range_tof250.c"
static int fails; static void check(int ok, const char *what) { printf("%s %s\n", ok ? "ok  " : "FAIL", what); fails += !ok; }
static tof250_pi T; static double now; static int wrong; static double blind;
static void run(double s, float want) {   /* 1 kHz, as dfb_pi; any other distance than want is wrong */
  for (int i = 0; i < (int)(s * 1000 + 0.5); i++) {
    now += 0.001; tof250_poll(&T, now); float r, a;
    if (!tof250_latest(&T, now, 0.3, &r, &a)) blind += 0.001; else if (r > want + 0.005f || r < want - 0.005f) wrong++;
  }
}
int main(void) {
  check(!tof250_parse(&T, "tof250:/dev/i2c-1:0x52") && T.addr == 0x52, "parsed");
  run(1, 0.5f); check(!wrong && blind < 0.15, "reads 0.50 m from the start");
  wrong = 0; blind = 0; m_dead = 1; run(0.05, 0.5f); run(0.06, 0.5f); m_dead = 0; m_echo = 1; run(2, 0.5f);
  check(!wrong, "a dropout, then its address once: 1.64 m never passed on"); printf("     without a distance for %.2f s\n", blind);
  check(blind > 0.05 && blind < 0.45, "and it reads again in under half a second");
  wrong = 0; m_dead = 1; run(0.1, 0.5f); m_dead = 0; m_echo = 6; run(2, 0.5f); check(!wrong && T.range > 0.49f && T.range < 0.51f, "its address six times: none passed on");
  wrong = 0; m_cm = 164; run(0.2, 1.64f); wrong = 0; run(1, 1.64f); check(!wrong && T.range > 1.63f, "flying at a real 1.64 m: read as any other");
  m_dead = 1; run(0.1, 1.64f); m_dead = 0; run(2, 1.64f); check(T.range > 1.63f, "a dropout at a real 1.64 m: taken again after a second");
  m_dead = 1; const long f = T.fails; run(20, 1.64f); check(T.fails - f < 28, "unplugged: tried about once a second"); float r, a; check(!tof250_latest(&T, now, 0.3, &r, &a), "and says it has nothing");
  puts(fails ? "FAILED" : "The rangefinder on the Pi: passed"); return fails != 0;
}
