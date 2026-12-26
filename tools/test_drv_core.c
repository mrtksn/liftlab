/* The firmware's driver core (runner/fc/drv_core.c) replays what the simulator's drivers did (tools/test_code_drivers.js
 * leaves it in drv_replay.txt): the same images load, each driver asks the bus for the same transfers in the same order
 * and, given the same answers, reads the same; an upload splits into the program and its drivers.
 *   cc tools/test_drv_core.c runner/fc/drv_core.c runner/rn.c -Irunner -Irunner/fc -lm && ./a.out drv_replay.txt */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "drv_core.h"

static int hexbytes(const char *h, uint8_t *out, int cap) {   /* "-": none (−1); ".": no bytes */
  if (!strcmp(h, "-")) return -1;
  if (!strcmp(h, ".")) return 0;
  int n = 0;
  for (; h[0] && h[1]; h += 2) { unsigned v; assert(n < cap && sscanf(h, "%2x", &v) == 1); out[n++] = (uint8_t)v; }
  return n;
}
typedef struct { char op; int a, r, n, got; uint8_t b[64]; int ok; } xfer;
static xfer Q[64]; static int nq, at, line_no;
static int bus(void *ctx, int addr, int reg, const uint8_t *wr, int nw, uint8_t *rd, int nr) {
  (void)ctx;
  if (at >= nq) { fprintf(stderr, "line %d: a transfer more than the simulator's (0x%02x)\n", line_no, addr); exit(1); }
  const xfer *x = &Q[at++];
  if (x->op == 'r') {
    if (nw || reg != x->r || addr != x->a || nr != x->n) { fprintf(stderr, "line %d: read 0x%02x reg %d n %d, the simulator's 0x%02x reg %d n %d\n", line_no, addr, reg, nr, x->a, x->r, x->n); exit(1); }
    if (x->got < 0) return -1;
    memcpy(rd, x->b, (size_t)nr); return 0;
  }
  if (nr || reg != -1 || addr != x->a || nw != x->got || memcmp(wr, x->b, (size_t)nw)) { fprintf(stderr, "line %d: a write unlike the simulator's\n", line_no); exit(1); }
  return x->ok ? 0 : -1;
}

int main(int argc, char **argv) {
  assert(argc == 2);
  FILE *f = fopen(argv[1], "r"); assert(f);
  static char L[200000]; static uint8_t raw[DRV_IMG_MAX + 64];
  static uint32_t img_w[(DRV_IMG_MAX + 3) / 4]; static float arena[DRV_ARENA_MAX];
  static drv_set D; int cur = -1, calls = 0, readings = 0, images = 0, left = 0;
  static char why[160];
  while (fgets(L, sizeof L, f)) {
    line_no++;
    char *nl = strchr(L, '\n'); if (nl) *nl = 0;
    char w[16]; if (sscanf(L, "%15s", w) != 1) continue;
    if (!strcmp(w, "upload")) {   /* [program][drivers][u32 n][DRV1]: drv_split finds both */
      static char h[200000]; static uint8_t up[60000]; unsigned pn;
      assert(sscanf(L, "upload %199999s %u", h, &pn) == 2);
      const int n = hexbytes(h, up, sizeof up); const uint8_t *dp; uint32_t dn;
      assert(drv_split(up, (uint32_t)n, DRV_MAGIC, &dp, &dn) == pn && dp == up + pn && dn == (uint32_t)n - pn - 8);
      assert(drv_split(up, pn, DRV_MAGIC, &dp, &dn) == pn && !dp && !dn);   /* a program alone */
      up[n - 1] ^= 1; assert(drv_split(up, (uint32_t)n, DRV_MAGIC, &dp, &dn) == (uint32_t)n && !dn);   /* no trailer: all program */
      up[n - 1] ^= 1; up[n - 8] = 0xFF; up[n - 7] = 0xFF; assert(drv_split(up, (uint32_t)n, DRV_MAGIC, &dp, &dn) == (uint32_t)n && !dn);   /* a length past it */
    } else if (!strcmp(w, "image")) {
      static char h[200000]; assert(sscanf(L, "image %199999s", h) == 1);
      const int n = hexbytes(h, raw, sizeof raw); assert(n > 0 && n <= DRV_IMG_MAX);
      memcpy(img_w, raw, (size_t)n);
      if (drv_load(&D, (uint8_t *)img_w, (uint32_t)n, arena, DRV_ARENA_MAX, why, sizeof why)) { fprintf(stderr, "line %d: %s\n", line_no, why); return 1; }
      images++;
    } else if (!strcmp(w, "driver")) {
      int role, k; assert(sscanf(L, "driver %d %d %d", &role, &k, &left) == 3);
      cur = drv_find(&D, role, k); assert(cur >= 0);
    } else if (!strcmp(w, "call")) {
      long long now; int nx, nout; assert(sscanf(L, "call %lld %d %d", &now, &nx, &nout) == 3 && nx <= 64);
      nq = nx; at = 0;
      for (int i = 0; i < nx; i++) {
        assert(fgets(L, sizeof L, f)); line_no++;
        xfer *x = &Q[i]; char h[200]; memset(x, 0, sizeof *x); x->op = L[0];
        if (x->op == 'r') { assert(sscanf(L, "r %d %d %d %199s", &x->a, &x->r, &x->n, h) == 4); x->got = hexbytes(h, x->b, 64); assert(x->got < 0 || x->got == x->n); }
        else { assert(sscanf(L, "w %d %199s %d", &x->a, h, &x->ok) == 3); x->got = hexbytes(h, x->b, 64); }
      }
      float want[DRV_OUT_MAX] = { 0 };
      if (nout) {
        assert(fgets(L, sizeof L, f)); line_no++;
        char *p = L + 4; for (int i = 0; i < nout; i++) want[i] = strtof(p, &p);
      }
      float out[DRV_OUT_MAX]; const char *trap;
      const int r = drv_run(&D, cur, now, bus, NULL, out, &trap);
      if (trap) { fprintf(stderr, "line %d: the driver trapped: %s\n", line_no, trap); return 1; }
      if (at != nq) { fprintf(stderr, "line %d: %d transfers, the simulator %d\n", line_no, at, nq); return 1; }
      if (r != (nout ? 1 : 0)) { fprintf(stderr, "line %d: %s, the simulator %s\n", line_no, r == 1 ? "a reading" : "none", nout ? "a reading" : "none"); return 1; }
      for (int i = 0; i < nout; i++) {
        const float a = out[1 + i], b = want[i];
        if (!(fabsf(a - b) <= 1e-5f * (1 + fabsf(b)))) { fprintf(stderr, "line %d: reading %d is %.9g, the simulator's %.9g\n", line_no, i, (double)a, (double)b); return 1; }
      }
      calls++; readings += nout > 0; left--;
    }
  }
  fclose(f);
  assert(images == 3 && calls > 300 && readings > 170 && left == 0);
  printf("Drivers on the firmware's core: %d calls, %d readings, the same transfers and readings as in the simulator passed.\n", calls, readings);

  /* due: the IMU every sample; a sensor every period (half a ms early is in time); a driver restarts with its memory cleared */
  int i = drv_find(&D, DRV_IMU, 0); assert(i >= 0 && drv_due(&D, i, 1) && drv_due(&D, i, 2));
  i = drv_find(&D, DRV_MAG, 0); assert(i >= 0);
  D.f[i].last_us = 1000000; assert(!drv_due(&D, i, 1010000) && drv_due(&D, i, 1019600) && drv_due(&D, i, 1020000));
  drv_restart(&D, i);
  /* an image that isn't one is refused, and says why */
  memcpy(img_w, raw, 64); ((uint8_t *)img_w)[20] ^= 0x55;
  assert(drv_load(&D, (uint8_t *)img_w, 64, arena, DRV_ARENA_MAX, why, sizeof why) && !strncmp(why, "drivers: ", 9));
  printf("Due times, restart and a bad image passed.\n");
  return 0;
}
