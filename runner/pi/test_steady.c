/* steady.h: files written beside the loop, in order, whole, and the loop never waiting for them.
 *   cc -o test_steady test_steady.c -lpthread && ./test_steady DIR */
#include <stdio.h>
#include <unistd.h>
static int slow_fsync(int fd);
#define fsync slow_fsync
#include "steady.h"
#undef fsync
static atomic_int m_slow;
static int slow_fsync(int fd) { (void)fd; for (int i = 0; i < 300 && atomic_load(&m_slow); i++) usleep(1000); return 0; }   /* (an SD card busy for 0.3 s) */
static double now_s(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }
static int fails; static void check(int ok, const char *w) { printf("%s %s\n", ok ? "  ok  " : "  FAIL", w); if (!ok) fails++; }
static void put(const char *f, int v, uint32_t n) { uint8_t *d = malloc(n); memset(d, v, n); steady_put(f, d, n); }
static long has(const char *f, int v) { FILE *i = fopen(f, "rb"); if (!i) return -1; long n = 0; int c; while ((c = fgetc(i)) != EOF) { if (c != v) { n = -2; break; } n++; } fclose(i); return n; }
int main(int argc, char **argv) {
  char a[300], b[300], part[310]; const char *dir = argc > 1 ? argv[1] : ".";
  snprintf(a, sizeof a, "%s/steady_a%d", dir, (int)getpid()); snprintf(b, sizeof b, "%s/steady_b%d", dir, (int)getpid()); snprintf(part, sizeof part, "%s.part", a);
  steady_files(); check(STF.on, "the writer runs");
  atomic_store(&m_slow, 1); double t = now_s();
  put(a, 1, 60000); put(b, 7, 100); put(a, 2, 50000);
  check(now_s() - t < 0.1, "a busy card: the loop doesn't wait"); t = now_s();
  check(steady_done(3) && now_s() - t > 0.3, "stopping waits for what is still to write");
  check(has(a, 2) == 50000 && has(b, 7) == 100, "the last one wins, whole; the other too"); check(access(part, F_OK) < 0, "nothing half-written left");
  put(a, 3, 10); steady_put(a, NULL, 0); check(steady_done(3) && has(a, 3) == -1, "written, then taken away: gone");
  put("/nowhere/at/all", 1, 10); check(steady_done(3), "a file that can't be written: said, and it goes on");
  atomic_store(&m_slow, 0); for (int i = 0; i < 200; i++) { put(i & 1 ? a : b, i & 63, 1000); if (i % 7 == 0) steady_poll(); }
  check(steady_done(3) && has(a, 199 & 63) == 1000 && has(b, 198 & 63) == 1000, "200 in a row: the last of each is there");
  atomic_store(&m_slow, 1); put(a, 1, 10); check(!steady_done(0.05), "a card that doesn't come back: stopping doesn't wait for ever"); atomic_store(&m_slow, 0); steady_done(3);
  remove(a); remove(b); printf(fails ? "%d FAILED\n" : "all passed\n", fails); return fails ? 1 : 0;
}
