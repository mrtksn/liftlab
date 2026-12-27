/* The runtime (rt_core.c) on a computer: a program from js/rt-program.js (tools/test_rt_program.js writes it) loads,
 * runs, sends its outputs only once cleared, panics on a quiet link, a number that isn't one, slow ticks, and its
 * logs and traces come out as the IDE reads them.
 *   node tools/test_rt_program.js DIR && cc -I. -Ifc fc/test_rt.c fc/rt_core.c rn.c -lm && ./a.out DIR */
#include "rt_core.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails;
#define CHECK(ok, ...) do { int ok_ = (ok); printf("%s ", ok_ ? "  ok  " : "  FAIL"); printf(__VA_ARGS__); printf("\n"); if (!ok_) fails++; } while (0)

static uint8_t *slurp(const char *dir, const char *name, uint32_t *len) {
  char p[512]; snprintf(p, sizeof p, "%s/%s", dir, name);
  FILE *f = fopen(p, "rb"); if (!f) { perror(p); exit(2); }
  fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
  uint8_t *b = malloc((size_t)n); if (fread(b, 1, (size_t)n, f) != (size_t)n) exit(2); fclose(f); *len = (uint32_t)n; return b;
}

static rt_core R; static rt_sensors S; static double now;
static void step(float dt) { now += dt; S.t = (float)now; rt_step(&R, &S, dt); rt_took(&R, 0.0002f); }
static void knobs(float arm, float thr) { static uint32_t seq; float v[2] = { arm, thr }; rt_knobs(&R, ++seq, v, 2, now); }

int main(int argc, char **argv) {
  const char *dir = argc > 1 ? argv[1] : "/tmp";
  uint32_t len, len2; uint8_t *img = slurp(dir, "rt_test.rnp", &len), *nan_img = slurp(dir, "rt_nan.rnp", &len2);
  static float a0[8192], a1[8192]; static int32_t c0[16384], c1[16384];
  float *arenas[2] = { a0, a1 }; int32_t *codes[2] = { c0, c1 };
  rt_init(&R, arenas, 8192, codes, 16384);
  R.n_out = 4; for (int i = 0; i < 4; i++) { R.safe[i] = 1000; R.lo[i] = 500; R.hi[i] = 2500; }
  S.acc[2] = 9.8f; S.imu_ok = 1; S.vbatt = 11.8f;

  printf("starting\n");
  step(0.001f);
  CHECK(R.panic && R.out[0] == 1000, "no program: panicked, outputs at their safe value (%s)", R.why);
  char why[128];
  CHECK(rt_load(&R, img, len, why, sizeof why) == 0, "the program loads: %s", why);
  step(0.001f);
  CHECK(R.act == 0 && R.panic && R.out[0] == 1000, "it starts, still panicked: %s", R.why);
  rt_ctl(&R, RT_CTL_CLEAR, 0);
  CHECK(R.panic, "clear without the knobs coming: refused (%s)", R.why);
  knobs(1, 0.5f); rt_ctl(&R, RT_CTL_CLEAR, 0);
  CHECK(!R.panic, "the knobs come: cleared (%s)", R.why);
  S.acc[1] = 0.5f; step(0.001f);
  const float roll = atan2f(0.5f, 9.8f), u = 0.5f - 2 * roll, want = 1000 + u * 1000;
  CHECK(fabsf(R.out[0] - want) < 0.1f && R.out[3] == R.out[0], "armed at half throttle: %.2f µs on each motor (%.2f)", R.out[0], want);
  CHECK(R.n_show == 2 && fabsf(R.show[0] - roll) < 1e-5f, "show: roll %.4f, u %.4f", R.show[0], R.show[1]);
  float tel[RT_TEL_MAX]; int nt = rt_tel(&R, tel);
  CHECK(nt == RT_T_S + RT_S_BASE + 4 + 2 && tel[RT_T_S + RT_S_BASE] == R.out[0] && tel[RT_T_S + 5] == 0.5f, "telemetry: %d floats, s and the outputs in it", nt);

  printf("logs\n");
  uint8_t buf[RT_LOG_CAP]; uint32_t got = rt_log_take(&R, buf, sizeof buf), recs = 0;
  for (uint32_t at = 0; at + 8 <= got;) { uint16_t nf; memcpy(&nf, buf + at + 6, 2); at += 8 + nf * 4u; recs++; }
  CHECK(recs == 2, "a log line a step since the program started: %u records", recs);
  uint16_t nf0; memcpy(&nf0, buf + 6, 2); float lv[8]; memcpy(lv, buf + 8, sizeof(float) * (nf0 < 8 ? nf0 : 8));
  CHECK(nf0 == 5, "its values: roll, u and the gyro (%u floats)", nf0);
  for (int k = 0; k < 1000; k++) { if (k % 50 == 0) knobs(1, 0.5f); step(0.001f); }
  got = rt_log_take(&R, buf, sizeof buf); recs = 0;
  for (uint32_t at = 0; at + 8 <= got;) { uint16_t nf; memcpy(&nf, buf + at + 6, 2); at += 8 + nf * 4u; recs++; }
  CHECK(recs <= 41 && recs >= 19 && R.log_drop > 900, "a second at 1 kHz: %u lines sent, %u dropped (20 a second)", recs, R.log_drop);

  printf("traces\n");
  rt_ctl(&R, RT_CTL_TRACE, 2); knobs(1, 0.5f); step(0.001f); step(0.001f);
  const uint8_t *tp; uint32_t tn = rt_trace_take(&R, &tp);
  CHECK(tn > 0, "two steps traced: %u bytes", tn);
  int steps_in = 0, kinds[64], nk = 0;
  for (uint32_t at = 0; at + 8 <= tn;) {
    uint32_t bytes; memcpy(&bytes, tp + at + 4, 4); steps_in++;
    for (uint32_t r = at + 8; r < at + 8 + bytes;) { uint16_t site, nf; memcpy(&site, tp + r, 2); memcpy(&nf, tp + r + 8, 2); if (steps_in == 1 && nk < 64) kinds[nk++] = tp[r + 2] * 1000 + site; r += 12 + nf * 4u; }
    at += 8 + bytes;
  }
  CHECK(steps_in == 2 && nk == 7 && kinds[0] / 1000 == 1 && kinds[3] / 1000 == 0, "each step: tick, pd in and out, the log line, toUs in and out, tick out (%d records)", nk);
  rt_trace_done(&R);
  rt_ctl(&R, RT_CTL_TRIG, 1);
  for (int k = 0; k < 5; k++) step(0.001f);
  CHECK(rt_trace_take(&R, &tp) == 0, "armed for trace(): nothing while it isn't called");
  S.acc[1] = 0; knobs(1, 0.95f); step(0.001f);
  tn = rt_trace_take(&R, &tp); int has_mark = 0;
  for (uint32_t r = 8; r < tn;) { uint16_t nf; memcpy(&nf, tp + r + 8, 2); if (tp[r + 2] == 2) has_mark = 1; r += 12 + nf * 4u; }
  CHECK(tn > 0 && has_mark, "trace() called: that step comes, with its mark (%u bytes)", tn);
  rt_trace_done(&R);
  S.acc[1] = 0.5f; knobs(1, 0.5f);

  printf("a new program while one runs\n");
  CHECK(rt_load(&R, img, len, why, sizeof why) == 0, "loads beside: %s", why);
  step(0.001f);
  CHECK(R.cand == 1 && R.act == 0, "runs beside the old one (%s)", R.why);
  for (int k = 0; k < 1010; k++) { if (k % 50 == 0) knobs(1, 0.5f); step(0.001f); }
  CHECK(R.act == 1 && R.cand < 0 && !R.panic, "after a second it's swapped in, not panicked (%s)", R.why);
  CHECK(fabsf(R.out[0] - want) < 0.1f, "and flies the same: %.2f µs", R.out[0]);

  printf("panics\n");
  for (int k = 0; k < 600; k++) step(0.001f);
  CHECK(R.panic && R.out[0] == 1000, "the knobs stop for 0.5 s: panic, outputs safe (%s)", R.why);
  knobs(1, 0.5f); rt_ctl(&R, RT_CTL_CLEAR, 0); step(0.001f);
  CHECK(!R.panic && R.out[0] > 1300, "cleared: it flies again");
  for (int k = 0; k < 12; k++) { now += 0.001; S.t = (float)now; rt_step(&R, &S, 0.001f); rt_took(&R, 0.0025f); }
  CHECK(R.panic, "ticks late ten times: panic (%s)", R.why);
  knobs(1, 0.5f); rt_ctl(&R, RT_CTL_CLEAR, 0); step(0.001f);
  rt_ctl(&R, RT_CTL_PANIC, 0); step(0.001f);
  CHECK(R.panic && R.out[0] == 1000, "panic from the IDE (%s)", R.why);
  knobs(1, 0.5f); rt_ctl(&R, RT_CTL_CLEAR, 0); step(0.001f);
  CHECK(!R.panic, "cleared again");
  /* flying by its own word (RT_CTL_COVER: show value 1 is 0): neither a quiet link nor slow ticks stop it. (u: 0 at no throttle, level) */
  S.acc[1] = 0; rt_ctl(&R, RT_CTL_COVER, (1 << 24) | 1); knobs(1, 0); step(0.001f);
  for (int k = 0; k < 3000; k++) step(0.001f);
  CHECK(!R.panic && strstr(R.why, "the program goes on"), "3 s without the link, flying: the program goes on (%s)", R.why);
  for (int k = 0; k < 30; k++) { step(0.001f); rt_took(&R, 0.004f); }
  CHECK(!R.panic && strstr(R.why, "the program goes on"), "slow ticks, flying: it goes on (%s)", R.why);
  rt_took(&R, 0.0005f); rt_ctl(&R, RT_CTL_PANIC, 0); step(0.001f);
  CHECK(R.panic && R.out[0] == 1000, "Stop still stops it, flying or not (%s)", R.why);
  knobs(1, 0.5f); rt_ctl(&R, RT_CTL_CLEAR, 0);
  for (int k = 0; k < 600; k++) step(0.001f);
  CHECK(R.panic, "not flying (the value is another): the link watch stops it (%s)", R.why);
  knobs(1, 0); rt_ctl(&R, RT_CTL_CLEAR, 0); step(0.001f);
  for (int k = 0; k < 130000 && !R.panic; k++) step(0.001f);
  CHECK(R.panic && S.t - R.knob_t > 119, "and flying without it for %.0f s", S.t - R.knob_t);
  rt_ctl(&R, RT_CTL_COVER, 0); knobs(1, 0.5f); rt_ctl(&R, RT_CTL_CLEAR, 0); step(0.001f);

  printf("a program that fails\n");
  CHECK(rt_load(&R, nan_img, len2, why, sizeof why) == 0, "loads: %s", why);
  for (int k = 0; k < 1010; k++) { if (k % 50 == 0) knobs(1, 0.5f); step(0.001f); }
  CHECK(R.prog_id == rt_image_id(nan_img, len2) && !R.panic, "swapped in at half throttle (%s)", R.why);
  S.acc[1] = 0; knobs(1, 0.95f); step(0.001f);
  CHECK(R.panic && R.stopped && R.out[0] == 1000, "an output that isn't a number: stopped, panic, outputs safe (%s)", R.why);
  knobs(1, 0.5f); rt_ctl(&R, RT_CTL_CLEAR, 0);
  CHECK(R.panic, "clear: refused while stopped (%s)", R.why);
  rt_ctl(&R, RT_CTL_RESTART, 0); rt_ctl(&R, RT_CTL_CLEAR, 0); step(0.001f);
  CHECK(!R.panic && R.out[0] > 1300, "restarted and cleared: it runs (%.0f µs)", R.out[0]);
  /* a damaged image */
  uint8_t *bad = malloc(len); memcpy(bad, img, len); bad[len / 2] ^= 0x55;
  CHECK(rt_load(&R, bad, len, why, sizeof why) != 0, "a damaged program: %s", why);


  printf("the Pi's program (pi)\n");
  { uint32_t pl; uint8_t *pimg = slurp(dir, "rt_pi.rnp", &pl);
    static rt_core Q; static float b0[8192], b1[8192]; static int32_t d0[16384], d1[16384];
    float *pa[2] = { b0, b1 }; int32_t *pc[2] = { d0, d1 };
    rt_init(&Q, pa, 8192, pc, 16384); Q.pi = 1; Q.period_s = 0.02f;
    Q.n_out = 2; Q.safe[0] = 0.25f; Q.lo[0] = -1; Q.hi[0] = 1; Q.safe[1] = 0; Q.lo[1] = -1e6f; Q.hi[1] = 1e6f;
    CHECK(rt_load(&R, pimg, pl, why, sizeof why) != 0, "the flight controller's runtime won't take it: %s", why);
    CHECK(rt_load(&Q, pimg, pl, why, sizeof why) == 0, "the Pi's runtime loads it: %s", why);
    rt_pi_in I; memset(&I, 0, sizeof I); I.fc_running = 1; I.fc_nshow = 2; I.fc_show[1] = 0.3f;
    I.have_flow = 1; I.flow_rate[0] = 0.02f; I.flow_range = 0.6f; I.flow_q = 1; I.flow_new = 1;
    double pt = 0; uint32_t seq = 0; float kv[4] = { 1, 0.5f, 0, 0 };
    for (int k = 0; k < 3; k++) { pt += 0.02; I.t = (float)pt; rt_knobs(&Q, ++seq, kv, 4, pt); rt_step_pi(&Q, &I, 0.02f); rt_took(&Q, 0.0001f); }
    CHECK(Q.panic && Q.out[0] == 0.25f && Q.out[1] == 0, "panicked until cleared: its knobs at their values (%.2f, %.2f; %s)", Q.out[0], Q.out[1], Q.why);
    rt_ctl(&Q, RT_CTL_CLEAR, 0); pt += 0.02; I.t = (float)pt; rt_knobs(&Q, ++seq, kv, 4, pt); rt_step_pi(&Q, &I, 0.02f);
    CHECK(!Q.panic && fabsf(Q.out[0] - 0.7f) < 1e-5f && fabsf(Q.out[1] - 1.3f) < 1e-5f, "cleared: lean = flow 0.02 × 10 + throttle 0.5 = %.3f, aux = u 0.3 + running = %.3f", Q.out[0], Q.out[1]);
    CHECK(Q.n_show == 1 && Q.show[0] == 4, "its show: n = %.0f (a step each, from the start)", Q.show[0]);
    I.flow_new = 0; pt += 0.02; I.t = (float)pt; rt_knobs(&Q, ++seq, kv, 4, pt); rt_step_pi(&Q, &I, 0.02f);
    CHECK(fabsf(Q.out[0] - 0.5f) < 1e-5f, "no fresh flow: lean = throttle (%.3f)", Q.out[0]);
    I.have_flow = 0; kv[1] = 0.9f; pt += 0.02; I.t = (float)pt; rt_knobs(&Q, ++seq, kv, 4, pt); rt_step_pi(&Q, &I, 0.02f);
    CHECK(fabsf(Q.out[0] - 0.9f) < 1e-5f, "no flow at all: lean = throttle (%.3f)", Q.out[0]);
    uint8_t lb[RT_LOG_CAP]; uint32_t lg = rt_log_take(&Q, lb, sizeof lb);
    CHECK(lg > 0, "its log lines come out as the flight controller's do (%u bytes)", lg);
    const uint32_t asked = Q.asked; kv[1] = 0.97f; pt += 0.02; I.t = (float)pt; rt_knobs(&Q, ++seq, kv, 4, pt); rt_step_pi(&Q, &I, 0.02f);
    CHECK(Q.panic && Q.asked == asked + 1 && Q.out[0] == 0.25f, "it asks for panic: panicked, counted (for dfb_pi to tell the flight controller), values back (%s)", Q.why);
    for (int k = 0; k < 30; k++) { pt += 0.02; I.t = (float)pt; rt_step_pi(&Q, &I, 0.02f); }
    rt_ctl(&Q, RT_CTL_CLEAR, 0);
    CHECK(Q.panic, "no knobs for half a second (the IDE gone): it won't clear (%s)", Q.why);
    free(pimg); }

  /* A Pi program that sets 20 knobs: its out list is RT_PI_OUT_MAX long. A Pi built with RT_OUT_CAP=32 (pi/build.sh)
   * runs it; one built with the ESP32's room refuses it. */
  { uint32_t pl; uint8_t *pimg = slurp(dir, "rt_pi_wide.rnp", &pl);
    static rt_core Q; static float b0[8192], b1[8192]; static int32_t d0[16384], d1[16384];
    float *pa[2] = { b0, b1 }; int32_t *pc[2] = { d0, d1 };
    rt_init(&Q, pa, 8192, pc, 16384); Q.pi = 1; Q.period_s = 0.02f; Q.out_list = RT_PI_OUT_MAX;
#if RT_OUT_CAP >= RT_PI_OUT_MAX
    Q.n_out = 20; for (int i = 0; i < 20; i++) { Q.safe[i] = -1; Q.lo[i] = -100; Q.hi[i] = 100; }
    CHECK(rt_load(&Q, pimg, pl, why, sizeof why) == 0, "the Pi's runtime (RT_OUT_CAP %d) loads a program setting 20 knobs: %s", RT_OUT_CAP, why);
    rt_pi_in I; memset(&I, 0, sizeof I); I.fc_running = 1; I.fc_nshow = 2;
    float kv[4] = { 0, 0.5f, 0, 0 }; double pt = 0.02; I.t = (float)pt;
    rt_knobs(&Q, 1, kv, 4, pt); rt_step_pi(&Q, &I, 0.02f);
    rt_ctl(&Q, RT_CTL_CLEAR, 0); pt += 0.02; I.t = (float)pt; rt_knobs(&Q, 2, kv, 4, pt); rt_step_pi(&Q, &I, 0.02f);
    CHECK(!Q.panic && Q.out[0] == 0.5f && Q.out[19] == 19.5f && Q.n_show == 1 && Q.show[0] == 7,
      "its 20 values (%.1f … %.1f) and its show (%.0f) read past a list of 32 (%s)", Q.out[0], Q.out[19], Q.show[0], Q.why);
#else
    CHECK(rt_load(&Q, pimg, pl, why, sizeof why) != 0 && strstr(why, "RT_OUT_CAP"), "built with room for %d outputs, it refuses a program setting 20 knobs: %s", RT_OUT_CAP, why);
#endif
    free(pimg); }

  /* One that reads what came later (RT_PI_S_MORE): the Pi's build gives it, right behind the show values' room; another
   * refuses it. */
  { uint32_t pl; uint8_t *pimg = slurp(dir, "rt_pi_more.rnp", &pl);
    static rt_core Q; static float b0[8192], b1[8192]; static int32_t d0[16384], d1[16384];
    float *pa[2] = { b0, b1 }; int32_t *pc[2] = { d0, d1 };
    rt_init(&Q, pa, 8192, pc, 16384); Q.pi = 1; Q.period_s = 0.02f;
#if RT_OUT_CAP >= RT_PI_OUT_MAX
    Q.n_out = 2; for (int i = 0; i < 2; i++) { Q.lo[i] = -1000; Q.hi[i] = 1000; }
    CHECK(rt_load(&Q, pimg, pl, why, sizeof why) == 0, "the Pi's runtime loads a program that reads s.zoom, s.fix, s.tile: %s", why);
    rt_pi_in I; memset(&I, 0, sizeof I); I.fc_running = 1; I.fc_nshow = 2; I.fc_show[1] = 0.5f; float kv[4] = { 0, 0, 0, 0 }; double pt = 0.02; I.t = (float)pt;
    rt_knobs(&Q, 1, kv, 4, pt); rt_step_pi(&Q, &I, 0.02f); rt_ctl(&Q, RT_CTL_CLEAR, 0);
    pt += 0.02; I.t = (float)pt; rt_knobs(&Q, 2, kv, 4, pt); rt_step_pi(&Q, &I, 0.02f);
    CHECK(!Q.panic && Q.out[0] == -1 && Q.out[1] == 0.5f, "none of them: null (%.2f, %.2f; %s)", Q.out[0], Q.out[1], Q.why);
    I.have_zoom = 1; I.zoom = -0.25f; I.have_fix = 1; I.fix[0] = 0.3f; I.fix[3] = 0.125f; I.have_tile = 1; I.tile[2] = 0.5f;
    pt += 0.02; I.t = (float)pt; rt_knobs(&Q, 3, kv, 4, pt); rt_step_pi(&Q, &I, 0.02f);
    CHECK(Q.out[0] == -0.25f && fabsf(Q.out[1] - 53.625f) < 1e-4f, "zoom %.2f, fix and tile where they belong (%.3f)", Q.out[0], Q.out[1]);
#else
    CHECK(rt_load(&Q, pimg, pl, why, sizeof why) != 0 && strstr(why, "another version"), "built without room for them, it refuses: %s", why);
#endif
    free(pimg); }

  /* How big a program can be: rt_big.rnp (~6000 words) loads into a runtime of the S3's size (fc/esp32/main/flight.c
   * RT_SIZES[0]: 7168 words, 2048 floats) and runs; one of the smallest size (an older firmware's: 3072, 1024) refuses it. */
  { uint32_t bl; uint8_t *bimg = slurp(dir, "rt_big.rnp", &bl);
    static rt_core B; static float b0[2048], b1[2048]; static int32_t d0[7168], d1[7168];
    float *ba[2] = { b0, b1 }; int32_t *bc[2] = { d0, d1 };
    rt_init(&B, ba, 2048, bc, 7168); B.n_out = 4; for (int i = 0; i < 4; i++) { B.safe[i] = 1000; B.lo[i] = 500; B.hi[i] = 2500; }
    CHECK(rt_load(&B, bimg, bl, why, sizeof why) == 0, "a %u-byte program at the S3's size loads: %s", bl, why);
    rt_sensors BS; memset(&BS, 0, sizeof BS); BS.acc[2] = 9.8f; BS.imu_ok = 1; BS.gyro[0] = 0.1f;
    for (int k = 0; k < 3; k++) { BS.t = 0.001f * (k + 1); rt_step(&B, &BS, 0.001f); }
    CHECK(B.act == 0 && B.steps > 1500 && isfinite(B.out[0]), "it runs: %ld steps a tick, out %.3f (%s)", (long)B.steps, B.out[0], B.why);
    static rt_core O; static float o0[1024], o1[1024]; static int32_t e0[3072], e1[3072];
    float *oa[2] = { o0, o1 }; int32_t *oc[2] = { e0, e1 };
    rt_init(&O, oa, 1024, oc, 3072);
    CHECK(rt_load(&O, bimg, bl, why, sizeof why) != 0, "the smallest size refuses it: %s", why);
    free(bimg); }

  /* One that reads what is around it (RT_PI_S_NEAR), behind those. */
  { uint32_t pl; uint8_t *pimg = slurp(dir, "rt_pi_near.rnp", &pl);
    static rt_core Q; static float b0[8192], b1[8192]; static int32_t d0[16384], d1[16384];
    float *pa[2] = { b0, b1 }; int32_t *pc[2] = { d0, d1 };
    rt_init(&Q, pa, 8192, pc, 16384); Q.pi = 1; Q.period_s = 0.02f;
#if RT_OUT_CAP >= RT_PI_OUT_MAX
    Q.n_out = 2; for (int i = 0; i < 2; i++) { Q.lo[i] = -1e5f; Q.hi[i] = 1e5f; }
    CHECK(rt_load(&Q, pimg, pl, why, sizeof why) == 0, "the Pi's runtime loads a program that reads s.near: %s", why);
    rt_pi_in I; memset(&I, 0, sizeof I); I.fc_running = 1; I.fc_nshow = 2; float kv[4] = { 0, 0, 0, 0 }; double pt = 0.02; I.t = (float)pt;
    rt_knobs(&Q, 1, kv, 4, pt); rt_step_pi(&Q, &I, 0.02f); rt_ctl(&Q, RT_CTL_CLEAR, 0);
    pt += 0.02; I.t = (float)pt; rt_knobs(&Q, 2, kv, 4, pt); rt_step_pi(&Q, &I, 0.02f);
    CHECK(!Q.panic && Q.out[0] == -1 && Q.out[1] == 0, "no map: null (%.2f; %s)", Q.out[0], Q.why);
    I.have_near = 1; I.near[0] = 0.5f; I.near[1 + 3] = 2; I.near[17 + 15] = 3; I.near[33] = 0.25f; I.near[36] = 0.3f; I.near[37] = 1; I.near[40] = 4;
    pt += 0.02; I.t = (float)pt; rt_knobs(&Q, 3, kv, 4, pt); rt_step_pi(&Q, &I, 0.02f);
    CHECK(fabsf(Q.out[0] - 320.5f) < 1e-3f && fabsf(Q.out[1] - 4103.25f) < 1e-2f, "what is around it where it belongs (%.2f, %.2f)", Q.out[0], Q.out[1]);
#else
    CHECK(rt_load(&Q, pimg, pl, why, sizeof why) != 0 && strstr(why, "another version"), "built without room for it, it refuses: %s", why);
#endif
    free(pimg); }

  /* 60 knobs (RT_KNOB_MAX 64): rt_knobs60.rnp shows its last one, as the knob frame carries it. */
  { uint32_t kl; uint8_t *kimg = slurp(dir, "rt_knobs60.rnp", &kl);
    static rt_core K; static float k0[2048], k1[2048]; static int32_t c0[7168], c1[7168];
    float *ka[2] = { k0, k1 }; int32_t *kc[2] = { c0, c1 };
    rt_init(&K, ka, 2048, kc, 7168); K.n_out = 4; for (int i = 0; i < 4; i++) { K.safe[i] = 1000; K.lo[i] = 500; K.hi[i] = 2500; }
    CHECK(rt_load(&K, kimg, kl, why, sizeof why) == 0, "a program with 60 knobs loads: %s", why);
    float kv[60]; for (int i = 0; i < 60; i++) kv[i] = (float)i;
    rt_sensors KS; memset(&KS, 0, sizeof KS); KS.acc[2] = 9.8f; KS.imu_ok = 1;
    for (int k = 0; k < 3; k++) { KS.t = 0.001f * (k + 1); rt_knobs(&K, (uint32_t)k + 1, kv, 60, KS.t); rt_step(&K, &KS, 0.001f); }
    CHECK(K.act == 0 && K.n_show == 1 && K.show[0] == 59.0f, "its 60th knob comes through: %.1f (%s)", K.show[0], K.why);
    free(kimg); }

  /* No controls, nothing shown, no output (a blank program): its self-test has nothing for the knobs. */
  { uint32_t kl; uint8_t *kimg = slurp(dir, "rt_tiny.rnp", &kl);
    static rt_core K; static float k0[2048], k1[2048]; static int32_t c0[7168], c1[7168];
    float *ka[2] = { k0, k1 }; int32_t *kc[2] = { c0, c1 };
    rt_init(&K, ka, 2048, kc, 7168); K.n_out = 2; for (int i = 0; i < 2; i++) { K.safe[i] = 1500; K.lo[i] = 500; K.hi[i] = 2500; }
    CHECK(rt_load(&K, kimg, kl, why, sizeof why) == 0, "a program with no controls loads: %s", why);
    rt_sensors KS; memset(&KS, 0, sizeof KS); KS.t = 0.001f; rt_step(&K, &KS, 0.001f);
    CHECK(K.act == 0 && K.out[0] == 1500 && K.out[1] == 1500, "and runs, its outputs safe: %.0f %.0f (%s)", K.out[0], K.out[1], K.why);
    free(kimg); }

  /* OFF, and what each output does on a stop: a propeller's stops; a joint's goes to its zero, is let go, or holds. */
  { uint32_t kl; uint8_t *kimg = slurp(dir, "rt_off.rnp", &kl);
    static rt_core K; static float k0[2048], k1[2048]; static int32_t c0[7168], c1[7168];
    float *ka[2] = { k0, k1 }; int32_t *kc[2] = { c0, c1 };
    rt_init(&K, ka, 2048, kc, 7168); K.n_out = 5; const float safe[5] = { 1000, 1500, NAN, INFINITY, INFINITY };
    for (int i = 0; i < 5; i++) { K.safe[i] = safe[i]; K.lo[i] = 500; K.hi[i] = i == 4 ? 1700 : 2500; }
    K.may_off = 30; rt_rest(&K);
    CHECK(K.out[0] == 1000 && K.out[1] == 1500 && isnan(K.out[2]) && isnan(K.out[3]) && isnan(K.out[4]), "before anything is sent: stopped, at its zero, let go, nothing to hold");
    CHECK(rt_load(&K, kimg, kl, why, sizeof why) == 0, "a program that lets go loads: %s", why);
    rt_sensors KS; memset(&KS, 0, sizeof KS); uint32_t q = 0; float v[2] = { 0, 1800 };
#define GO(off_, v_) do { v[0] = off_; v[1] = v_; KS.t += 0.001f; rt_knobs(&K, ++q, v, 2, KS.t); rt_step(&K, &KS, 0.001f); } while (0)
    GO(0, 1800); CHECK(K.panic && K.out[1] == 1500 && isnan(K.out[2]) && isnan(K.out[3]), "not cleared yet: nothing moves");
    rt_ctl(&K, RT_CTL_CLEAR, 0); GO(0, 1800); CHECK(K.out[0] == 1800 && K.out[1] == 1800 && K.out[2] == 1800 && K.out[3] == 1800 && K.out[4] == 1700, "running: as sent, within its limits");
    rt_ctl(&K, RT_CTL_PANIC, 0); GO(0, 900); CHECK(K.out[0] == 1000 && K.out[1] == 1500 && isnan(K.out[2]) && K.out[3] == 1800 && K.out[4] == 1700, "stopped: 1000, 1500, let go, held at %.0f and %.0f", K.out[3], K.out[4]);
    rt_ctl(&K, RT_CTL_CLEAR, 0); GO(1, 0); CHECK(K.out[0] == 1000 && isnan(K.out[1]) && isnan(K.out[2]) && isnan(K.out[3]) && isnan(K.out[4]), "OFF: the propeller stops, the others are let go");
    rt_ctl(&K, RT_CTL_PANIC, 0); GO(1, 0); CHECK(K.out[1] == 1500 && isnan(K.out[3]), "stopped while let go: the ones that hold stay let go");
#undef GO
    free(kimg); }

  free(bad); free(img); free(nan_img);
  printf(fails ? "%d FAILED\n" : "runtime: ok\n", fails);
  return fails ? 1 : 0;
}
