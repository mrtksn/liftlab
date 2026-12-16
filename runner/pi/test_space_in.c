/* Checks what a base on the ground sends the Pi's program (space_in.h): the lines taken and refused, one piece a step. */
#include "space_in.h"
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)
int main(void) {
  static space_in S; rt_pi_in I; memset(&I, 0, sizeof I); char r[200];
  CHECK(!space_line(&S, "spacex", 1, r, sizeof r) && !space_line(&S, "status", 1, r, sizeof r), "other commands left alone");
  CHECK(space_line(&S, "space", 1, r, sizeof r) && strstr(r, "nothing"), "%s", r);
  space_step(&S, &I); CHECK(!I.have_fix && !I.have_tile, "nothing yet");
  CHECK(space_line(&S, "space fix 0.1 -0.2 0.05 0.03", 2, r, sizeof r) && strstr(r, "fix taken"), "%s", r);
  CHECK(space_line(&S, "space floor 1 2 0.5 1.25 2 0.4", 2, r, sizeof r) && strstr(r, "2 pieces"), "%s", r);
  space_step(&S, &I); CHECK(I.have_fix && I.fix[1] == -0.2f && I.fix[3] == 0.03f && I.have_tile && I.tile[0] == 1 && I.tile[2] == 0.5f, "the fix and the first piece");
  space_step(&S, &I); CHECK(!I.have_fix && I.have_tile && I.tile[0] == 1.25f, "the fix once, the second piece");
  space_step(&S, &I); CHECK(!I.have_fix && !I.have_tile, "and no more");
  const char *bad[] = { "space fix 1 2 3", "space fix 1 2 3 0", "space fix 1 2 3 nan", "space fix 1 2 3 0.1 5", "space floor 1 2", "space floor", "space floor 1 2 x", "space floor 1 2 inf", "space floor 1 2 900", "space what" };
  for (unsigned i = 0; i < sizeof bad / sizeof *bad; i++) { CHECK(space_line(&S, bad[i], 3, r, sizeof r) && !strstr(r, " taken") == !strstr(r, "not taken") && (strstr(r, "not taken") || strchr(r, '?')), "%s: %s", bad[i], r); CHECK(!S.n && !S.have_fix, "%s: something was kept", bad[i]); }
  char l[1500]; int k = snprintf(l, sizeof l, "space floor"); for (int i = 0; i < 40; i++) k += snprintf(l + k, sizeof l - (size_t)k, " %.2f %.2f %.2f", i * 0.25, 1.0, 0.1);
  for (int i = 0; i < 14; i++) { space_line(&S, l, 4, r, sizeof r); CHECK(strstr(r, "40 pieces"), "%s", r); }
  CHECK(S.n == SPACE_N && S.lost == 14 * 40 - SPACE_N, "a full queue: %d waiting, %u lost", S.n, S.lost);
  space_step(&S, &I); CHECK(fabsf(I.tile[0] - ((14 * 40 - SPACE_N) % 40) * 0.25f) < 1e-4f, "the oldest went first: %.2f", (double)I.tile[0]);
  CHECK(space_line(&S, "space", 5, r, sizeof r) && strstr(r, "1 fixes"), "%s", r);
  if (fails) { printf("space_in: %d checks failed\n", fails); return 1; }
  printf("space_in: all checks passed\n"); return 0;
}
