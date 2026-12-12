/* The telemetry's values chosen by the page (lab_tap.h 'h' 2): what is left out doesn't go to the page, the flight log
 * still gets it all, and a page that asks for everything (or an older one, 'h' 1) gets the records as they were.
 *   cc -Irunner -Irunner/fc runner/pi/test_lab_keep.c runner/rn_link.c runner/rn.c -lm -o test_lab_keep && ./test_lab_keep [dump.bin] */
#define _DEFAULT_SOURCE
#include "rn_link.h"
#include "rt_core.h"
#include <arpa/inet.h>
#include <math.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
static double now_s(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }
#include "serial_tx.h"
#include "lab_tap.h"

static int fails;
#define CHECK(ok, ...) do { int ok_ = (ok); printf("%s ", ok_ ? "  ok  " : "  FAIL"); printf(__VA_ARGS__); printf("\n"); if (!ok_) fails++; } while (0)

static int logged_type; static uint32_t logged_n;
static void on_log(int type, const void *p, uint32_t n, double t) { (void)p; (void)t; logged_type = type; logged_n = n; }

static const char *dump;   /* (argv[1]: the first datagram with a record trimmed goes there, for tools/test_telemetry_keep.js) */
static lab_tap T; static int page; static struct sockaddr_in page_at;
/* The page says hello (v 1 or 2, keep: 6 u32 or none), and the tap answers */
static uint32_t hello(int v, const uint32_t *keep) {
  uint8_t d[4 + 24] = { 'h', (uint8_t)v, 0, 0 }; if (keep) memcpy(d + 4, keep, 24);
  lab_datagram(&T, -1, d, keep ? 28 : 4, &page_at, now_s());
  uint8_t r[64]; struct pollfd pf = { page, POLLIN, 0 }; uint32_t flags = 0;
  if (poll(&pf, 1, 500) > 0 && recv(page, r, sizeof r, 0) >= 20 && r[0] == 'i') memcpy(&flags, r + 16, 4);
  return flags;
}
/* A record of n_out outputs and n_show values through the tap; what the page got: its type, and its floats into got */
static int through(int type, int n_out, int n_show, float *got, int *n_got) {
  float f[RT_TEL_MAX]; const int n = RT_T_S + RT_S_BASE + n_out + n_show;
  for (int i = 0; i < n; i++) f[i] = (float)(i * 10);
  f[RT_T_NOUT] = (float)n_out; f[RT_T_NSHOW] = (float)n_show;
  lab_record(&T, type, f, (uint32_t)n * 4, now_s(), 1);
  uint8_t d[2048]; struct pollfd pf = { page, POLLIN, 0 };
  while (poll(&pf, 1, 500) > 0) {   /* (the tap's own words come too: "listens") */
    const ssize_t k = recv(page, d, sizeof d, 0); if (k < 12 || d[0] != 'b' || d[1] != 1 || !d[4]) continue;
    const uint32_t len = d[6] | (uint32_t)d[7] << 8; *n_got = (int)(len / 4); memcpy(got, d + 12, len);
    if (dump && d[4] == LAB_TEL_KEPT) { FILE *o = fopen(dump, "wb"); if (o) { fwrite(d, 1, (size_t)k, o); fclose(o); } dump = NULL; }
    return d[4];
  }
  return -1;
}

/* the masks of a LAB_TEL_KEPT, from their halves */
static void masks(const float *got, uint32_t m[3]) { uint32_t h[6]; memcpy(h, got + RT_T_S, sizeof h); for (int g = 0; g < 3; g++) m[g] = h[2 * g] | h[2 * g + 1] << 16; }

int main(int argc, char **argv) {
  dump = argc > 1 ? argv[1] : NULL;
  page = socket(AF_INET, SOCK_DGRAM, 0);
  struct sockaddr_in a = { .sin_family = AF_INET, .sin_addr.s_addr = htonl(INADDR_LOOPBACK) }; socklen_t al = sizeof a;
  if (bind(page, (struct sockaddr *)&a, sizeof a) || getsockname(page, (struct sockaddr *)&page_at, &al)) { perror("page"); return 1; }
  if (lab_open(&T, 0, 921600, 1)) return 1;
  T.fd = socket(AF_INET, SOCK_DGRAM, 0);   /* (any port: the page is answered where it said hello from) */
  lab_log = on_log;

  float got[RT_TEL_MAX + 8]; int n = 0;
  const uint32_t flags = hello(1, NULL);
  CHECK(flags & 128, "the tap says it takes the values chosen (flags %u)", (unsigned)flags);
  int type = through(RN_LINK_RT_TEL, 4, 5, got, &n);
  CHECK(type == RN_LINK_RT_TEL && n == RT_T_S + RT_S_BASE + 9 && got[RT_T_S + RT_S_BASE + 4] == (RT_T_S + RT_S_BASE + 4) * 10,
        "an older page's hello: the records as they were (%d floats)", n);

  /* the IMU (s 1 to 6) and the second shown value left out; of the Pi's, all but its first output */
  const uint32_t keep[6] = { ~0x7Eu, ~0u, ~0x2u, ~0u, 0x1u, ~0u };
  hello(2, keep);
  type = through(RN_LINK_RT_TEL, 4, 5, got, &n);
  uint32_t m[3]; masks(got, m);
  const int kept = RT_S_BASE - 6 + 4 + 4;
  int right = type == LAB_TEL_KEPT && n == RT_T_S + 6 + kept && got[RT_T_NOUT] == 4 && got[RT_T_NSHOW] == 5 && got[RT_T_TIME] == RT_T_TIME * 10;
  right &= m[0] == (0x1FFFFFu & ~0x7Eu) && m[1] == 0xFu && m[2] == (0x1Fu & ~0x2u);
  right &= got[RT_T_S + 6] == RT_T_S * 10 && got[RT_T_S + 7] == (RT_T_S + 7) * 10;                       /* s 0, then s 7 */
  right &= got[RT_T_S + 6 + RT_S_BASE - 6 + 4] == (RT_T_S + RT_S_BASE + 4) * 10;                          /* the first shown */
  right &= got[RT_T_S + 6 + RT_S_BASE - 6 + 5] == (RT_T_S + RT_S_BASE + 6) * 10;                          /* the third (the second left out) */
  CHECK(right, "the IMU and a shown value left out: LAB_TEL_KEPT with its masks, %d floats of %d", n, RT_T_S + RT_S_BASE + 9);
  CHECK(logged_type == RN_LINK_RT_TEL && logged_n == (uint32_t)(RT_T_S + RT_S_BASE + 9) * 4, "the flight log still gets the whole record");
  type = through(LAB_PI_TEL, 3, 2, got, &n); masks(got, m);
  CHECK(type == LAB_PI_TEL_KEPT && m[1] == 1u && n == RT_T_S + 6 + RT_S_BASE + 1 + 2, "the Pi program's own: its first output alone of its three (%d floats)", n);

  const uint32_t all[6] = { ~0u, ~0u, ~0u, ~0u, ~0u, ~0u };
  hello(2, all);
  type = through(RN_LINK_RT_TEL, 4, 5, got, &n);
  CHECK(type == RN_LINK_RT_TEL && n == RT_T_S + RT_S_BASE + 9, "everything chosen: the records as they were");
  type = through(RN_LINK_RT_TEL, 0, 32, got, &n);
  CHECK(type == RN_LINK_RT_TEL && n == RT_T_S + RT_S_BASE + 32, "and with 32 values shown (a full mask)");
  /* a watcher (liftlab's control screen): a copy of each batch while the page listens; the page stays the page */
  int w = socket(AF_INET, SOCK_DGRAM, 0); struct sockaddr_in wa = { .sin_family = AF_INET, .sin_addr.s_addr = htonl(INADDR_LOOPBACK) }; socklen_t wl = sizeof wa;
  bind(w, (struct sockaddr *)&wa, sizeof wa); getsockname(w, (struct sockaddr *)&wa, &wl);
  lab_datagram(&T, -1, (const uint8_t *)"w\0\0\0", 4, &wa, now_s());
  type = through(RN_LINK_RT_TEL, 4, 5, got, &n);
  uint8_t wd[2048]; struct pollfd wp = { w, POLLIN, 0 }; ssize_t wn = poll(&wp, 1, 500) > 0 ? recv(w, wd, sizeof wd, 0) : -1;
  CHECK(type == RN_LINK_RT_TEL && wn > 12 && wd[0] == 'b' && wd[4] == RN_LINK_RT_TEL && T.to.sin_port == page_at.sin_port, "a watcher gets a copy; the page stays the one listening");
  printf(fails ? "%d FAILED\n" : "lab keep: ok\n", fails);
  return fails ? 1 : 0;
}
