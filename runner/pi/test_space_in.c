/* Checks what a base on the ground sends the Pi's program (space_in.h): the lines taken and refused, one piece a step. */
#include "space_in.h"
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)
int main(void) {
  static space_in S; rt_pi_in I; memset(&I, 0, sizeof I); char r[200]; const float show[4] = { 0.5f, 0.2f, 1.0f, 90 };
  CHECK(!space_line(&S, "spacex", 1, r, sizeof r) && !space_line(&S, "status", 1, r, sizeof r), "other commands left alone");
  CHECK(space_line(&S, "space", 1, r, sizeof r) && strstr(r, "nothing"), "%s", r);
  space_step(&S, &I, show, 4, 6); CHECK(!I.have_fix && !I.have_tile, "nothing yet");
  CHECK(space_line(&S, "space fix 0.1 -0.2 0.05 0.03", 2, r, sizeof r) && strstr(r, "fix taken"), "%s", r);
  CHECK(space_line(&S, "space floor 1 2 0.5 1.25 2 0.4", 2, r, sizeof r) && strstr(r, "2 pieces"), "%s", r);
  space_step(&S, &I, show, 4, 6); CHECK(I.have_fix && I.fix[1] == -0.2f && I.fix[3] == 0.03f && I.have_tile && I.tile[0] == 1 && I.tile[2] == 0.5f, "the fix and the first piece");
  space_step(&S, &I, show, 4, 6); CHECK(!I.have_fix && I.have_tile && I.tile[0] == 1.25f, "the fix once, the second piece");
  space_step(&S, &I, show, 4, 6); CHECK(!I.have_fix && !I.have_tile, "and no more");
  const char *bad[] = { "space fix 1 2 3", "space fix 1 2 3 0", "space fix 1 2 3 nan", "space fix 1 2 3 0.1 5", "space floor 1 2", "space floor", "space floor 1 2 x", "space floor 1 2 inf", "space floor 1 2 900", "space what" };
  for (unsigned i = 0; i < sizeof bad / sizeof *bad; i++) { CHECK(space_line(&S, bad[i], 3, r, sizeof r) && !strstr(r, " taken") == !strstr(r, "not taken") && (strstr(r, "not taken") || strchr(r, '?')), "%s: %s", bad[i], r); CHECK(!S.n && !S.have_fix, "%s: something was kept", bad[i]); }
  char l[1500]; int k = snprintf(l, sizeof l, "space floor"); for (int i = 0; i < 40; i++) k += snprintf(l + k, sizeof l - (size_t)k, " %.2f %.2f %.2f", i * 0.25, 1.0, 0.1);
  for (int i = 0; i < 14; i++) { space_line(&S, l, 4, r, sizeof r); CHECK(strstr(r, "40 pieces"), "%s", r); }
  CHECK(S.n == SPACE_N && S.lost == 14 * 40 - SPACE_N, "a full queue: %d waiting, %u lost", S.n, S.lost);
  space_step(&S, &I, show, 4, 6); CHECK(fabsf(I.tile[0] - ((14 * 40 - SPACE_N) % 40) * 0.25f) < 1e-4f, "the oldest went first: %.2f", (double)I.tile[0]);
  CHECK(space_line(&S, "space", 5, r, sizeof r) && strstr(r, "1 fixes"), "%s", r);
  /* the light map: a wall 1.2 m along x, seen from 0.5, 0.2, turned right (its nose along −y), so on its left */
  CHECK(!I.have_near, "no map yet"); CHECK(space_line(&S, "space body 0.25 0.1 0 1 2 3", 6, r, sizeof r) && !*r, "%s", r);
  static uint8_t c[NEAR_N * NEAR_N]; static const char D[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";
  for (int j = 0; j < NEAR_N; j++) for (int i = 0; i < NEAR_N; i++) c[j * NEAR_N + i] = i >= 32 ? NEAR_SOLID : NEAR_FREE;
  for (int q = 4; q < 10; q++) {
    int at = snprintf(l, sizeof l, "space map 15 %d -24 -24 ", q); for (int i = 0; i < NEAR_N * NEAR_N;) { int n = 1; while (i + n < NEAR_N * NEAR_N && c[i + n] == c[i] && n < 16) n++; if (n == 16) { l[at++] = D[c[i] << 4 | 15]; l[at++] = D[0]; } else l[at++] = D[c[i] << 4 | (n - 1)]; i += n; } l[at] = 0;
    CHECK(space_line(&S, l, 6, r, sizeof r) && !*r, "layer %d: %s", q, r);
  }
  space_step(&S, &I, show, 4, 6.1); CHECK(I.have_near && fabsf(I.near[0] - 0.1f) < 1e-3f && fabsf(I.near[1 + 4] - 0.45f) < 0.09f && I.near[1] > 2, "to its left it is free for %.2f, ahead %.2f", (double)I.near[5], (double)I.near[1]);
  CHECK(fabsf(I.near[33] - 0.7f) < 0.02f && I.near[35] > 0.99f && I.near[36] == 0.25f, "the wall %.2f m to its left", (double)I.near[33]);
  CHECK(space_line(&S, "space goal -1 0.2", 6, r, sizeof r) && strstr(r, "goal taken"), "%s", r); space_step(&S, &I, show, 4, 6.2); CHECK(I.near[37] == 1 && I.near[39] < -0.99f && fabsf(I.near[40] - 1.5f) < 0.01f, "a goal to its right: %.2f, %.1f m", (double)I.near[39], (double)I.near[40]);
  CHECK(space_line(&S, "space goal none", 6, r, sizeof r) && strstr(r, "no goal") && space_line(&S, "space map 15 3 0", 6, r, sizeof r) && strstr(r, "not taken"), "%s", r);
  space_step(&S, &I, show, 3, 6.3); CHECK(!I.have_near, "its program doesn't show where it is: nothing");
  CHECK(space_line(&S, "space", 7, r, sizeof r) && strstr(r, "6 layers"), "%s", r);
  CHECK(space_line(&S, "space off", 7, r, sizeof r) && strstr(r, "navigation off"), "%s", r); space_step(&S, &I, show, 4, 7.1); CHECK(!I.have_near, "off: nothing around it");
  if (fails) { printf("space_in: %d checks failed\n", fails); return 1; }
  printf("space_in: all checks passed\n"); return 0;
}
