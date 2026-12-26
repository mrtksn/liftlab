/* The board's motor core (runner/fc/mot_core.c) replays what the simulator's motor drivers did (tools/test_motor_drivers.js
 * leaves it in mot_replay.txt): the same sets load, and each motor in its turn, given the same answers, sends the same
 * bytes and frames and says the same of itself. It also tests the C serial, CAN and CRC-16 steps, which the drivers use.
 *   cc tools/test_mot_core.c runner/fc/mot_core.c runner/rn.c -Irunner -Irunner/fc -lm && ./a.out mot_replay.txt */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "mot_core.h"

static char L[200000]; static int line_no; static FILE *F;
#define FAIL(...) do { fprintf(stderr, "line %d: ", line_no); fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); exit(1); } while (0)
static int next(void) { if (!fgets(L, sizeof L, F)) return 0; line_no++; L[strcspn(L, "\n")] = 0; return 1; }
static int hexbytes(const char *h, uint8_t *out, int cap) {   /* ".": no bytes */
  if (!strcmp(h, ".")) return 0;
  int n = 0; for (; h[0] && h[1]; h += 2) { unsigned v; assert(n < cap && sscanf(h, "%2x", &v) == 1); out[n++] = (uint8_t)v; }
  return n;
}
static int left;   /* transfers of this turn still to come */
static void step(char op) { if (left-- <= 0) FAIL("a transfer more than the simulator's (%c)", op); assert(next()); if (L[0] != op) FAIL("the board: %c, the simulator: %s", op, L); }
static int serial(void *ctx, const uint8_t *wr, int nw, uint8_t *rd, int nr, float ms) {
  static char h[400]; uint8_t b[64]; (void)ctx;
  if (nw) { int ok; step('w'); assert(sscanf(L, "w %399s %d", h, &ok) == 2); const int n = hexbytes(h, b, 64); if (n != nw || memcmp(b, wr, (size_t)n)) FAIL("it sends other bytes than the simulator's"); return ok ? 0 : -1; }
  int want; float wait; step('r'); assert(sscanf(L, "r %d %f %399s", &want, &wait, h) == 3); if (want != nr || wait != ms) FAIL("it asks for %d bytes in %g ms", nr, (double)ms);
  const int n = hexbytes(h, b, 64); assert(n <= nr); memcpy(rd, b, (size_t)n); return n;
}
static int can(void *ctx, int write, rn_can_frame *f, float ms) {
  char h[40]; uint8_t b[8]; unsigned id; int ext, ok; float wait; (void)ctx;
  if (write) { step('W'); assert(sscanf(L, "W %u %d %39s %d", &id, &ext, h, &ok) == 4); const int n = hexbytes(h, b, 8); if (id != f->id || ext != f->ext || n != f->n || memcmp(b, f->data, (size_t)n)) FAIL("it sends another frame than the simulator's: %x", f->id); return ok ? 0 : -1; }
  step('R'); if (sscanf(L, "R %f %u %d %39s", &wait, &id, &ext, h) != 4) return -1;
  if (wait != ms) FAIL("it waits %g ms", (double)ms);
  f->id = id; f->ext = (uint8_t)ext; f->n = (uint8_t)hexbytes(h, f->data, 8); return 0;
}

int main(int argc, char **argv) {
  assert(argc == 2); F = fopen(argv[1], "r"); assert(F);
  static uint8_t part[64000]; char why[160]; mot_set *M = 0; void *mem = 0; uint32_t n = 0; int sets = 0, turns = 0, answers = 0, traps = 0, let_go = 0, encs = 0, both[2] = { 0, 0 };
  enc_state E = ENC_START;
  while (next()) {
    if (!strncmp(L, "set ", 4)) {
      n = (uint32_t)hexbytes(L + 4, part, sizeof part); const uint32_t need = mot_bytes(part, n, why, sizeof why); if (!need) FAIL("%s", why);
      free(mem); mem = malloc(need); M = mot_load(mem, need, part, n, why, sizeof why); if (!M) FAIL("%s", why);
      M->serial = serial; M->can = can; sets++;
    } else if (!strncmp(L, "turn ", 5)) {
      int i, nout; long long now; char u[40]; assert(sscanf(L, "turn %d %lld %39s %d %d", &i, &now, u, &left, &nout) == 5 && i < M->n);
      float out[MOT_OUT_MAX]; const char *trap; const int go = strcmp(u, "-") != 0; let_go += !go;
      const int r = mot_run(M, i, now, go ? strtof(u, 0) : NAN, out, &trap);
      if (left) FAIL("%d transfers fewer than the simulator's", left);
      if (r != (nout < 0 ? -1 : nout > 0)) FAIL("motor %d: %d, the simulator %d", i, r, nout);
      traps += r < 0; answers += r == 1; both[M->m[i].bus == MOT_CAN]++; turns++;
      if (r == 1) {
        assert(mot_size(M, i) == nout + 1 && next()); char *p = L + 3;
        for (int k = 0; k < nout; k++) { const float b = strtof(p, &p), a = out[1 + k]; if (!(fabsf(a - b) <= 1e-5f * (1 + fabsf(b)))) FAIL("number %d is %.9g, the simulator's %.9g", k, (double)a, (double)b); }
      }
    } else if (!strcmp(L, "enc")) { const enc_state e = ENC_START; E = e; }
    else if (!strncmp(L, "e ", 2)) {
      int moved; float dt, v; long long count; assert(sscanf(L, "e %d %f %f %lld", &moved, &dt, &v, &count) == 4); enc_track(&E, moved, dt); encs++;
      if (E.count != count || fabsf(E.v - v) > 0.5f + 2e-3f * fabsf(v)) FAIL("the encoder's speed is %g counts/s, the simulator's %g", (double)E.v, (double)v);
    } else FAIL("what is this? %.40s", L);
  }
  fclose(F);
  assert(sets > 20 && turns > 3000 && answers > 2000 && traps > 0 && let_go > 50 && both[0] > 500 && both[1] > 500 && encs > 1000);
  printf("Motors on a bus: %d sets, %d turns (%d answered, %d let go, %d trapped): the same bytes, frames and readings as in the simulator; %d encoder steps.\n", sets, turns, answers, let_go, traps, encs);

  /* a damaged set, one cut short and too little memory are refused, and say why */
  for (uint32_t k = 0; k < n; k += 97) { const uint32_t need = mot_bytes(part, k, why, sizeof why); if (need) { void *q = malloc(need); assert(!mot_load(q, need, part, k, why, sizeof why) && !strncmp(why, "motors: ", 8)); free(q); } else assert(!strncmp(why, "motors: ", 8)); }
  { const uint32_t need = mot_bytes(part, n, why, sizeof why); assert(need); void *q = malloc(need); assert(!mot_load(q, need - 4, part, n, why, sizeof why)); part[40] ^= 0x55; assert(!mot_load(q, need, part, n, why, sizeof why)); part[40] ^= 0x55; assert(mot_load(q, need, part, n, why, sizeof why)); free(q); }
  /* whose turn it is: the one that has waited longest; a silent one gets few */
  { mot_set S; memset(&S, 0, sizeof S); S.n = 3; for (int i = 0; i < 3; i++) S.m[i].due_us = 1000 * (3 - i); int64_t w; assert(mot_next(&S, 400, &w) == -1 && w == 100 && mot_next(&S, 500, &w) == 2 && w == 0 && mot_next(&S, 9000, &w) == 2); }
  M->serial = 0; M->can = 0; M->m[0].silent = 0; { float out[MOT_OUT_MAX]; const char *t; int k = 0; int64_t w; for (int64_t now = 100000000; now < 102000000; now += 1000) while (mot_next(M, now, &w) == 0) { mot_run(M, 0, now, NAN, out, &t); k++; if (k > 200) break; } if (M->n == 1) assert(k >= 27 && k <= 33); }
  assert(enc_moved(5, 31990, 32000) == 15 && enc_moved(-5, -31990, 32000) == -15 && enc_moved(7, 3, 32000) == 4 && enc_moved(-3, 4, 32000) == -7);
  free(mem); puts("Refused sets, turns and counters passed."); return 0;
}
