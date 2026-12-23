/*
 * What a base on the ground knows better than the drone, on its way into the Pi's program (its map of the space around
 * it: docs/flight-program.md, "The space around it"). The Pi's own map is small and lives on what it sees; a base has
 * the room and the time for more: the whole floor, other flights, pictures matched against each other. It sends back
 * results only, and they are advice: the program weighs them against its own, and flies on without them.
 *
 *   space fix X Y Z SURE       the drone is this far from where it thinks it is [m, its map's axes]; SURE: one sigma [m]
 *   space floor X Y Z ...      the floor's height Z at X, Y [m, above the start], up to 40 of them in a line
 *   space map|body|goal|off ...  a light map of what is around it, and where to go (nav/near_core.h): s.near, on every step
 *   space                      what came so far
 *
 * The program gets one fix and one piece of floor a step (s.fix, s.tile: null on every other step).
 */
#ifndef SPACE_IN_H
#define SPACE_IN_H
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rt_core.h"
#include "../nav/near_core.h"

#define SPACE_N 512                      /* pieces of floor waiting (5 s of steps at 100 Hz); the oldest go first */
#define SPACE_LINE 40

typedef struct { float fix[4]; int have_fix; float q[SPACE_N][3]; int r, n; unsigned fixes, tiles, lost; double t; near_map near; int near_on; } space_in;

/* A command line: 1 with reply filled, or 0 if it isn't one. */
static int space_line(space_in *S, const char *s, double t, char *reply, int rn) {
  if (strncmp(s, "space", 5) || (s[5] && s[5] != ' ')) return 0;
  const char *a = s + 5; while (*a == ' ') a++;
  if (*a) {   /* the light map: many lines a second, so an answer only to what is wrong, or to a goal */
    if (!S->near_on) { near_init(&S->near); S->near_on = 1; }
    const int k = near_line(&S->near, a, t);
    if (k) { if (k < 0) snprintf(reply, (size_t)rn, "space: not taken: %.30s", a); else if (*a == 'g' || *a == 'o') snprintf(reply, (size_t)rn, "space: %s", *a == 'o' ? "navigation off" : S->near.goal ? "goal taken" : "no goal"); else reply[0] = 0; return 1; }
  }
  if (!*a) {
    if (S->near.lines) snprintf(reply, (size_t)rn, "space: %u fixes, %u pieces of floor, %u layers of the map around it, the last %.1f s ago", S->fixes, S->tiles, (unsigned)S->near.lines, t - S->near.t);
    else if (!S->fixes && !S->tiles) snprintf(reply, (size_t)rn, "space: nothing from a base yet");
    else snprintf(reply, (size_t)rn, "space: %u fixes, %u pieces of floor (%d waiting, %u lost), the last %.1f s ago", S->fixes, S->tiles, S->n, S->lost, t - S->t);
    return 1;
  }
  const int fix = !strncmp(a, "fix ", 4); float v[3 * SPACE_LINE]; int k = 0, most = fix ? 4 : 3 * SPACE_LINE;
  if (!fix && strncmp(a, "floor ", 6)) { snprintf(reply, (size_t)rn, "space: ? space fix X Y Z SURE | space floor X Y Z ... | space map|body|goal|off ..."); return 1; }
  for (a += fix ? 4 : 6; k < most; k++) { char *e; v[k] = strtof(a, &e); if (e == a) break; if (!isfinite(v[k]) || fabsf(v[k]) > 200) { k = -1; break; } a = e; }
  while (k > 0 && *a == ' ') a++;
  if (k <= 0 || *a || (fix ? k != 4 || !(v[3] > 0) : k % 3 != 0)) { snprintf(reply, (size_t)rn, "space: not taken: %s", fix ? "a fix is X Y Z SURE, in metres" : "floor is X Y Z, up to 40 of them, in metres"); return 1; }
  S->t = t;
  if (fix) { memcpy(S->fix, v, sizeof S->fix); S->have_fix = 1; S->fixes++; snprintf(reply, (size_t)rn, "space: fix taken"); return 1; }
  for (int i = 0; i < k; i += 3) {
    if (S->n == SPACE_N) { S->r = (S->r + 1) % SPACE_N; S->n--; S->lost++; }
    memcpy(S->q[(S->r + S->n++) % SPACE_N], v + i, sizeof S->q[0]); S->tiles++;
  }
  snprintf(reply, (size_t)rn, "space: %d pieces of floor taken", k / 3);
  return 1;
}
/* For the program's next step; show: what it showed last (n values): where it is and how it is turned (near_core.h `body`) */
static void space_step(space_in *S, rt_pi_in *I, const float *show, int n, double t) {
  I->have_fix = S->have_fix; if (S->have_fix) memcpy(I->fix, S->fix, sizeof I->fix); S->have_fix = 0;
  I->have_tile = S->n > 0; if (S->n > 0) { memcpy(I->tile, S->q[S->r], sizeof I->tile); S->r = (S->r + 1) % SPACE_N; S->n--; }
  I->have_near = 0; int ok = S->near_on && S->near.lines > 0;
  for (int k = 0; k < 4; k++) if (ok && (S->near.show[k] < 0 || S->near.show[k] >= n || !isfinite(show[S->near.show[k]]))) ok = 0;
  if (ok) {
    near_out O; const int *w = S->near.show; const float yaw = -show[w[3]] * 0.01745329252f;
    near_step(&S->near, show[w[0]], show[w[1]], show[w[2]], cosf(yaw), sinf(yaw), t, &O);
    I->have_near = O.have; if (O.have) near_floats(&O, I->near);
  }
}
#endif
