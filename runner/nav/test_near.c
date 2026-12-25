/* cc -O2 -Wall -Wextra -o /tmp/test_near nav/test_near.c nav/near_core.c -lm && /tmp/test_near */
#include "near_core.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
static int bad; static near_map M;
#define CHECK(ok, ...) do { printf(ok ? "ok   " : "FAIL "); printf(__VA_ARGS__); printf("\n"); if (!(ok)) bad = 1; } while (0)
/* a layer as the base sends it (survey/live_map.py lines, js/live-map.js) */
static void line(char *o, int cm, int k, int ox, int oy, const uint8_t *c) {
  static const char D[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";
  o += snprintf(o, 64, "map %d %d %d %d ", cm, k, ox, oy);
  for (int i = 0; i < NEAR_N * NEAR_N;) { int n = 1; while (i + n < NEAR_N * NEAR_N && c[i + n] == c[i] && n < 79) n++; if (n > 15) { *o++ = D[c[i] << 4 | 15]; *o++ = D[n - 16]; } else *o++ = D[c[i] << 4 | (n - 1)]; i += n; }
  *o = 0;
}
/* a goal, said again on every step as a base does */
static char to[40]; static void go(const char *s, double t) { snprintf(to, sizeof to, "goal %s", s); near_line(&M, to, t); }
static void step(float x, float y, double t, near_out *O) { near_line(&M, to, t); near_step(&M, x, y, 1, 1, 0, t, O); }
int main(void) {
  static uint8_t c[NEAR_N * NEAR_N]; static char s[6000]; near_out O; near_init(&M);
  near_step(&M, 0, 0, 1, 1, 0, 0, &O); CHECK(!O.have, "no map yet");
  CHECK(near_line(&M, "floor 1 2 3", 0) == 0 && near_line(&M, "map 15 x", 0) == -1 && near_line(&M, "body 0.3 0.15 1 2 3 4 1", 0) == 1 && M.look == 1 && near_line(&M, "body 0.3 0.15 1 2 3 4", 0) == 1 && M.show[3] == 4 && !M.look, "lines told apart");
  /* a room 6 m by 6 m, a wall across it at x = 1.5 to 1.8 with a door 1.2 m wide at y = 1.2 to 2.4 */
  for (int j = 0; j < NEAR_N; j++) for (int i = 0; i < NEAR_N; i++) {
    const float x = (i - 24 + .5f) * .15f, y = (j - 24 + .5f) * .15f; const int edge = fabsf(x) > 3 || fabsf(y) > 3, wall = x > 1.5f && x < 1.8f && !(y > 1.2f && y < 2.4f);
    c[j * NEAR_N + i] = edge || wall ? NEAR_SOLID : NEAR_FREE;
  }
  for (int k = 3; k < 10; k++) { line(s, 15, k, -24, -24, c); CHECK(near_line(&M, s, 1) == 1 && strlen(s) < 480, "layer %d in %d letters", k, (int)strlen(s)); }
  near_step(&M, 0, 0, 1, 1, 0, 1.2, &O);
  CHECK(O.have && fabsf(O.age - .2f) < 1e-4f && fabsf(O.free[0] - 1.2f) < .12f && fabsf(O.solid[0] - 1.2f) < .12f && fabsf(O.free[8] - 2.7f) < .15f, "free ahead %.2f, behind %.2f", O.free[0], O.free[8]);
  CHECK(fabsf(O.nearest - 1.5f) < .02f && O.nf > .99f, "the nearest thing %.2f m, ahead", O.nearest);
  near_step(&M, 0, 0, 1, 0, 1, 1.2, &O); CHECK(fabsf(O.free[12] - 1.2f) < .12f && O.nl < -.99f, "turned to the left, the wall is on the right: %.2f", O.free[12]);
  go("2.5 0", 1.2); CHECK(M.goal, "a goal behind the wall"); near_step(&M, 0, 0, 1, 1, 0, 1.3, &O);
  CHECK(O.way == 1 && O.l > .5f && O.left > 3.2f && O.left < 5.5f, "round by the door: (%.2f, %.2f), %.1f m", O.f, O.l, O.left);
  /* flown there, a step at a time */
  float x = 0, y = 0, nearest = 9; int n = 0; for (; n < 2000 && O.way == 1; n++) { x += .02f * O.f; y += .02f * O.l; step(x, y, 1.3 + n * .02, &O); if (O.nearest < nearest) nearest = O.nearest; }
  CHECK(O.way == 2 && hypotf(x - 2.5f, y) < .2f && nearest > .2f, "it gets there in %.1f m, never nearer than %.2f m", n * .02f, nearest);
  /* the door shut */
  for (int j = 0; j < NEAR_N; j++) for (int i = 0; i < NEAR_N; i++) { const float X = (i - 24 + .5f) * .15f; if (X > 1.5f && X < 1.8f) c[j * NEAR_N + i] = NEAR_SOLID; }
  for (int k = 3; k < 10; k++) { line(s, 15, k, -24, -24, c); near_line(&M, s, 50); }
  x = y = 0; step(0, 0, 50, &O); for (n = 0; n < 500 && O.way == 1; n++) { x += .02f * O.f; y += .02f * O.l; step(x, y, 50 + n * .02, &O); }
  CHECK(O.way == 3 && x > .9f && x < 1.35f, "no way through: it stops at %.2f, %.2f", x, y);
  /* nothing seen beyond x = 0.6 */
  for (int j = 0; j < NEAR_N; j++) for (int i = 0; i < NEAR_N; i++) c[j * NEAR_N + i] = (i - 24 + .5f) * .15f > .6f ? NEAR_UNSEEN : NEAR_FREE;
  for (int k = 3; k < 10; k++) { line(s, 15, k, -24, -24, c); near_line(&M, s, 60); }
  step(0, 0, 60, &O); CHECK(O.free[0] < .65f && O.solid[0] == NEAR_FAR && O.way == 1 && O.f > .9f, "unseen is not free: %.2f, but not solid", O.free[0]);
  /* nothing but likely free, but for the way it has flown: 1.5 m ahead, then 1.5 m to the left. A camera that looks level: straight there; none: as it flew */
  for (int j = 0; j < NEAR_N; j++) for (int i = 0; i < NEAR_N; i++) { const float X = (i - 24 + .5f) * .15f, Y = (j - 24 + .5f) * .15f; c[j * NEAR_N + i] = (fabsf(Y) < .16f && X > -.16f && X < 1.66f) || (fabsf(X - 1.5f) < .16f && Y > -.16f && Y < 1.66f) ? NEAR_FREE : NEAR_LIKELY; }
  for (int k = 3; k < 10; k++) { line(s, 15, k, -24, -24, c); near_line(&M, s, 65); }
  /* nobody says the goal again: whoever gave it is gone, and only the map coming back doesn't send it off */
  near_step(&M, 0, 0, 1, 1, 0, 60 + NEAR_GOAL - .1, &O); n = O.way; near_step(&M, 0, 0, 1, 1, 0, 60 + NEAR_GOAL + .1, &O); CHECK(n == 1 && !O.way && !M.goal, "a goal nobody says again is given up");
  line(s, 15, 6, -24, -24, c); near_line(&M, s, 64); near_step(&M, 0, 0, 1, 1, 0, 64, &O); CHECK(!O.way && O.age == 0, "and the map coming again doesn't bring it back"); step(0, 0, 64.1, &O); CHECK(O.way > 0, "said again it goes");
  go("0 0", 65);
  for (int look = 0; look < 2; look++) {
    near_line(&M, look ? "body 0.3 0.15 1 2 3 4 1" : "body 0.3 0.15 1 2 3 4 0", 65); float w = 0; x = y = 1.5f;
    step(x, y, 65 + 20 * look, &O); for (n = 0; n < 500 && O.way == 1; n++) { x += .02f * O.f; y += .02f * O.l; if (x - y > w) w = x - y; step(x, y, 65 + 20 * look + n * .02, &O); }
    CHECK(O.way == 2 && (look ? w < .3f : w > 1.1f), look ? "with a camera that looks level: straight, %.2f m off that" : "none looks level: back the way it flew, %.2f m off the straight one", w);
  }
  near_line(&M, "body 0.3 0.15 1 2 3 4 0", 110); go("-2 1.5", 110); x = y = 0; step(0, 0, 110, &O); for (n = 0; n < 300 && O.way == 1; n++) { x += .02f * O.f; y += .02f * O.l; step(x, y, 110 + n * .02, &O); }
  CHECK(O.way > 2 && x > -.4f && y < .5f, "and not where it hasn't been: %.2f, %.2f", x, y); near_line(&M, "body 0.3 0.15 1 2 3 4 1", 115); go("2.5 0", 115);
  /* too near a wall it may leave, not go nearer */
  for (int j = 0; j < NEAR_N; j++) for (int i = 0; i < NEAR_N; i++) c[j * NEAR_N + i] = (i - 24 + .5f) * .15f > .3f ? NEAR_SOLID : NEAR_FREE;
  for (int k = 3; k < 10; k++) { line(s, 15, k, -24, -24, c); near_line(&M, s, 120); }
  step(.15f, 0, 120, &O); CHECK(O.free[0] < .08f && O.free[8] > 2 && O.nearest < .2f, "too near: ahead %.2f, back %.2f", O.free[0], O.free[8]);
  clock_t t0 = clock(); for (int i = 0; i < 2000; i++) { M.dirty = 1; step(0, 0, 130, &O); } CHECK(1, "%.0f us a plan here, %d bytes", 1e6 * (double)(clock() - t0) / CLOCKS_PER_SEC / 2000, (int)sizeof M);
  t0 = clock(); for (int i = 0; i < 20000; i++) near_step(&M, 0, 0, 1, 1, 0, 130, &O); CHECK(1, "%.0f us a step", 1e6 * (double)(clock() - t0) / CLOCKS_PER_SEC / 20000);
  printf(bad ? "FAILED\n" : "all ok\n"); return bad;
}
