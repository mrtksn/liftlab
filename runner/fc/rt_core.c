/* LiftLab runtime: see rt_core.h and docs/fc-runtime.md. */
#include "rt_core.h"
#include <stdio.h>
#include <string.h>

static int fin(float x) { return (x - x) == 0; }   /* finite: false for NaN and ±inf */
static void say(rt_core *R, const char *fmt, const char *a, double x) {
  snprintf(R->why, sizeof R->why, fmt, a ? a : "", x);
  R->why_n++;
}
static void panic(rt_core *R, const char *fmt, const char *a, double x) {
  if (!R->panic) { R->panic = 1; say(R, fmt, a, x); }
}

void rt_init(rt_core *R, float *arenas[2], uint32_t arena_cap, int32_t *codes[2], uint32_t code_cap) {
  memset(R, 0, sizeof *R);
  for (int k = 0; k < 2; k++) { R->arena[k] = arenas[k]; R->code[k] = codes[k]; R->fi[k] = -1; }
  R->arena_cap = arena_cap; R->code_cap = code_cap;
  R->act = R->cand = -1; R->hb_s = 0.5f; R->period_s = 0.001f; R->shadow_s = 1.0f; R->knob_t = -1e9;
  R->panic = 1; say(R, "started: no program yet%s", 0, 0);
  for (int k = 0; k < RT_SITES; k++) R->tok[k] = RT_LOG_HZ;
}

/* tick as the runtime calls it: tick(st, s, knobs, dt) → { out: list of RT_OUT_MAX, show: n numbers, panic } */
static const char *check_tick(const rn_prog *P, int fi) {
  if (fi < 0) return "the program has no tick";
  const rn_fn *f = &P->fn[fi];
  if (f->n_args != 4) return "tick takes st, s, knobs, dt";
  if (f->arg_addr[0] >= 0) return "tick's first input isn't its memory (st)";
  if (f->arg_size[1] != RT_S_N && f->arg_size[1] != RT_S_BASE) return "tick's s isn't what this runtime gives (another version?)";
  if (f->arg_size[2] > RT_KNOB_MAX) return "more knobs than the runtime takes";
  if (f->arg_size[3] != 1) return "tick's dt isn't a number";
  if (f->ret_size < RT_RET_MIN || f->ret_size > RT_RET_MIN + RT_SHOW_MAX) return "tick doesn't return { out, show, panic } as this runtime reads it";
  return 0;
}

int rt_load(rt_core *R, const uint8_t *img, uint32_t len, char *why, int whyn) {
  if (R->pending || R->cand >= 0) { snprintf(why, (size_t)whyn, "busy: the last program is still starting"); return -1; }
  const int s = R->act < 0 ? 0 : 1 - R->act;
  rn_prog *P = &R->P[s];
  int e = rn_load(P, img, len, R->arena[s], R->arena_cap, R->code[s], R->code_cap);
  if (e) { snprintf(why, (size_t)whyn, "rejected: %s", rn_error_text(e)); return -1; }
  const int fi = rn_find(P, "tick"); const char *bad = check_tick(P, fi);
  if (bad) { snprintf(why, (size_t)whyn, "rejected: %s", bad); return -1; }
  float worst = 0; e = rn_selftest(P, img, len, 1e-2f, &worst);
  if (e) { snprintf(why, (size_t)whyn, "rejected: %s", rn_error_text(e)); return -1; }
  R->fi[s] = fi;
  __sync_synchronize();
  R->pending = s + 1;
  snprintf(why, (size_t)whyn, "checked and self-tested: %ld steps at most a tick", (long)P->fn[fi].max_steps);
  return 0;
}

void rt_knobs(rt_core *R, uint32_t seq, const float *v, int n, double now) {
  if (n > RT_KNOB_MAX) n = RT_KNOB_MAX;
  for (int k = 0; k < RT_KNOB_MAX; k++) R->knobs[k] = k < n && fin(v[k]) ? v[k] : 0;
  R->n_knobs = n; R->knob_seq = seq; R->knob_t = now;
}

void rt_ctl(rt_core *R, int cmd, int arg) {
  switch (cmd) {
    case RT_CTL_PANIC: panic(R, "panic: from the IDE%s", 0, 0); break;
    case RT_CTL_CLEAR:
      if (!R->panic) break;
      if (R->act < 0) { say(R, "still panicked: no program to run%s", 0, 0); break; }
      if (R->stopped) { say(R, "still panicked: the program stopped (restart it, or send another)%s", 0, 0); break; }
      if (R->hb_s > 0 && R->t - R->knob_t > R->hb_s) { say(R, "still panicked: the knobs aren't coming%s", 0, 0); break; }
      R->panic = 0; R->late_n = 0; say(R, "cleared: the program's outputs go out%s", 0, 0); break;
    case RT_CTL_RESTART:
      if (R->act < 0) { say(R, "no program to restart%s", 0, 0); break; }
      rn_clear(&R->P[R->act]); R->stopped = 0; say(R, R->panic ? "restarted from a fresh memory (still panicked: clear to send its outputs)%s" : "restarted from a fresh memory%s", 0, 0); break;
    case RT_CTL_STOP:
      if (R->act >= 0 && !R->stopped) { R->stopped = 1; panic(R, "stopped from the IDE%s", 0, 0); } break;
    case RT_CTL_TRACE: R->tr_left = arg < 1 ? 1 : arg > 100 ? 100 : arg; break;
    case RT_CTL_TRIG: R->tr_armed = arg != 0; break;
  }
}

/* ── debugging: the runner's hook ── */
static void put(uint8_t *b, uint32_t at, const void *p, uint32_t n) { memcpy(b + at, p, n); }
static void dbg(void *ctx, const rn_prog *P, int kind, int32_t site, int32_t tbl, int32_t n, int32_t steps) {
  rt_core *R = ctx; int32_t nf = 0, a, sz;
  for (int32_t k = 0; k < n / 2; k++) if (rn_dbg_pair(P, tbl, k, &a, &sz)) nf += sz;
  if (kind == 2) R->tr_fired = 1;
  /* the trace of this step */
  if (R->tr_cap && !R->tr_over) {
    const uint32_t need = 12 + (uint32_t)nf * 4;
    if (R->tr_n + need > RT_TRACE_CAP) R->tr_over = 1;
    else {
      uint16_t s16 = (uint16_t)site, n16 = (uint16_t)nf, z = 0; uint8_t k8 = (uint8_t)kind, z8 = 0; uint32_t st = (uint32_t)steps;
      put(R->trb, R->tr_n, &s16, 2); put(R->trb, R->tr_n + 2, &k8, 1); put(R->trb, R->tr_n + 3, &z8, 1); put(R->trb, R->tr_n + 4, &st, 4);
      put(R->trb, R->tr_n + 8, &n16, 2); put(R->trb, R->tr_n + 10, &z, 2);
      uint32_t at = R->tr_n + 12;
      for (int32_t k = 0; k < n / 2; k++) if (rn_dbg_pair(P, tbl, k, &a, &sz)) { put(R->trb, at, P->arena + a, (uint32_t)sz * 4); at += (uint32_t)sz * 4; }
      R->tr_n = at;
    }
  }
  if (kind != 0) return;
  /* a log line: at most RT_LOG_HZ a second each */
  const int b = site < RT_SITES - 1 ? site : RT_SITES - 1;
  R->tok[b] += (float)(R->t - R->tok_t[b]) * RT_LOG_HZ; R->tok_t[b] = R->t;
  if (R->tok[b] > RT_LOG_HZ) R->tok[b] = RT_LOG_HZ;
  if (R->tok[b] < 1) { R->log_drop++; return; }
  R->tok[b] -= 1;
  const uint32_t need = 8 + (uint32_t)nf * 4, w = R->log_w, r = R->log_r;
  if (need > RT_LOG_CAP / 2 || RT_LOG_CAP - (w - r) < need) { R->log_drop++; return; }
  uint8_t rec[8]; uint32_t st = R->step; uint16_t s16 = (uint16_t)site, n16 = (uint16_t)nf;
  memcpy(rec, &st, 4); memcpy(rec + 4, &s16, 2); memcpy(rec + 6, &n16, 2);
  uint32_t at = w;
#define RING_PUT(p, cnt) do { const uint8_t *q = (const uint8_t *)(p); for (uint32_t i_ = 0; i_ < (cnt); i_++) R->logb[(at++) % RT_LOG_CAP] = q[i_]; } while (0)
  RING_PUT(rec, 8);
  for (int32_t k = 0; k < n / 2; k++) if (rn_dbg_pair(P, tbl, k, &a, &sz)) RING_PUT(P->arena + a, (uint32_t)sz * 4);
#undef RING_PUT
  __sync_synchronize();
  R->log_w = at;
}

uint32_t rt_log_take(rt_core *R, uint8_t *buf, uint32_t cap) {
  uint32_t r = R->log_r; const uint32_t w = R->log_w; uint32_t got = 0;
  __sync_synchronize();
  while (w - r >= 8) {
    uint8_t h[8]; for (int i = 0; i < 8; i++) h[i] = R->logb[(r + (uint32_t)i) % RT_LOG_CAP];
    uint16_t nf; memcpy(&nf, h + 6, 2);
    const uint32_t len = 8 + (uint32_t)nf * 4;
    if (got + len > cap) break;
    for (uint32_t i = 0; i < len; i++) buf[got + i] = R->logb[(r + i) % RT_LOG_CAP];
    got += len; r += len;
  }
  __sync_synchronize();
  R->log_r = r;
  return got;
}
uint32_t rt_trace_take(rt_core *R, const uint8_t **p) { if (!R->tr_ready) return 0; __sync_synchronize(); *p = R->trb; return R->tr_n; }
void rt_trace_done(rt_core *R) { R->tr_n = 0; R->tr_over = 0; __sync_synchronize(); R->tr_ready = 0; }

/* ── one tick ── */
static void fill_s(rt_core *R, const rt_sensors *S) {
  float *s = R->s; int k = 0;
  s[k++] = S->t;
  for (int i = 0; i < 3; i++) s[k++] = S->gyro[i];
  for (int i = 0; i < 3; i++) s[k++] = S->acc[i];
  s[k++] = (float)S->imu_ok;
  s[k++] = (float)!!S->have_mag; for (int i = 0; i < 3; i++) s[k++] = S->have_mag ? S->mag[i] : 0;
  s[k++] = (float)!!S->have_baro; s[k++] = S->have_baro ? S->baro : 0;
  s[k++] = (float)S->baro_new;
  s[k++] = (float)!!S->have_range; s[k++] = S->have_range ? S->range : 0;
  s[k++] = S->vbatt;
  s[k++] = (float)R->panic;
  const double age = R->t - R->knob_t; s[k++] = (float)(age < 1e3 ? age : 1e3);
  s[k++] = (float)R->n_out;
  s[k++] = (float)!!S->have_flow;
  if (S->have_flow) {
    const rt_flow_sample *v = &S->flow;
    s[k++] = v->stamp;
    for (int i = 0; i < 2; i++) s[k++] = v->rate[i];
    for (int i = 0; i < 3; i++) s[k++] = v->gyro[i];
    for (int i = 0; i < 3; i++) s[k++] = v->offset[i];
    s[k++] = v->range; s[k++] = v->quality;
  } else memset(s + k, 0, (RT_S_N - k) * sizeof(float));
}
/* Run tick in slot k on this step's inputs. 0, or a reason it failed (a trap, a number that isn't one). */
static const char *run(rt_core *R, int k, float dt, int debug, float *out, int *n_out, float *show, int *n_show, int *want_panic) {
  rn_prog *P = &R->P[k]; const rn_fn *f = &P->fn[R->fi[k]]; float *A = P->arena;
  memcpy(A + f->arg_addr[1], R->s, (size_t)f->arg_size[1] * sizeof(float));
  for (int32_t i = 0; i < f->arg_size[2]; i++) A[f->arg_addr[2] + i] = i < R->n_knobs ? R->knobs[i] : 0;
  A[f->arg_addr[3]] = dt;
  P->dbg = debug ? dbg : 0; P->dbg_ctx = R;
  const int e = rn_run(P, R->fi[k]);
  P->dbg = 0;
  if (k == R->act) R->steps = P->steps;
  if (e) return rn_error_text(e);
  const float *ret = A + f->ret_addr;
  int n = (int)ret[0]; if (!(ret[0] >= 0) || n > RT_OUT_MAX) return "out has more values than outputs";
  if (n > R->n_out) n = R->n_out;
  for (int i = 0; i < n; i++) { if (!fin(ret[1 + i])) return "an output that isn't a finite number"; out[i] = ret[1 + i]; }
  *n_out = n;
  *n_show = f->ret_size - RT_RET_MIN;
  for (int i = 0; i < *n_show; i++) show[i] = ret[1 + RT_OUT_MAX + i];
  const float pn = ret[f->ret_size - 1];
  if (!fin(pn)) return "panic isn't a number";
  *want_panic = pn != 0;
  return 0;
}

void rt_step(rt_core *R, const rt_sensors *S, float dt) {
  R->t = S->t; R->step++;
  /* a program the link loaded */
  const int pend = R->pending;
  if (pend) {
    __sync_synchronize();
    const int s = pend - 1; R->pending = 0;
    if (R->act < 0 || R->stopped) {
      R->act = s; R->cand = -1; R->stopped = 0; R->prog_id++;
      say(R, R->panic ? "program started (still panicked: clear to send its outputs)%s" : "program started%s", 0, 0);
    } else {
      rn_transfer(&R->P[s], &R->P[R->act]); R->cand = s; R->shadow_t = 0;
      say(R, "the new program runs beside this one for a moment%s", 0, 0);
    }
  }
  if (!R->panic && R->hb_s > 0 && R->t - R->knob_t > R->hb_s) panic(R, "panic%s: the knobs stopped coming (no link for %.1f s)", 0, R->t - R->knob_t);
  fill_s(R, S);
  /* a trace of this step? */
  R->tr_cap = !R->tr_ready && (R->tr_left > 0 || R->tr_armed); R->tr_fired = 0;
  if (R->tr_cap && R->tr_n + 8 > RT_TRACE_CAP) R->tr_cap = 0;
  if (R->tr_cap) { R->tr_step_at = R->tr_n; put(R->trb, R->tr_n, &R->step, 4); R->tr_n += 8; }
  /* the program */
  float out[RT_OUT_MAX], show[RT_SHOW_MAX]; int n = 0, ns = 0, wp = 0, ran = 0;
  if (R->act >= 0 && !R->stopped) {
    const char *bad = run(R, R->act, dt, 1, out, &n, show, &ns, &wp);
    if (bad) { R->stopped = 1; R->panic = 0; panic(R, "stopped: %s", bad, 0); }
    else {
      ran = 1; R->n_show = ns; memcpy(R->show, show, (size_t)ns * sizeof(float));
      if (wp) panic(R, "panic: the program asked%s", 0, 0);
    }
  }
  /* the step's trace: kept (for the link) if it was asked for, else let go */
  if (R->tr_cap) {
    const uint32_t bytes = R->tr_n - R->tr_step_at - 8; put(R->trb, R->tr_step_at + 4, &bytes, 4);
    const int keep = R->tr_left > 0 || (R->tr_armed && R->tr_fired);
    if (!keep) R->tr_n = R->tr_step_at;
    else {
      if (R->tr_left > 0) R->tr_left--;
      if (R->tr_armed && R->tr_fired) R->tr_armed = 0;
      if (R->tr_left == 0 || R->tr_over || R->tr_n + 512 > RT_TRACE_CAP) { __sync_synchronize(); R->tr_ready = 1; }
    }
    R->tr_cap = 0;
  }
  /* a new program, beside: its answers aren't used */
  if (R->cand >= 0) {
    float o2[RT_OUT_MAX], s2[RT_SHOW_MAX]; int n2, ns2, wp2;
    const char *bad = run(R, R->cand, dt, 0, o2, &n2, s2, &ns2, &wp2);
    if (bad) { say(R, "the new program was rejected: %s (the old one runs on)", bad, 0); R->cand = -1; }
    else if ((R->shadow_t += dt) >= R->shadow_s) {
      R->act = R->cand; R->cand = -1; R->prog_id++; say(R, "swapped: the new program runs%s", 0, 0);
    }
  }
  /* the outputs */
  for (int i = 0; i < R->n_out; i++) {
    float v = R->safe[i];
    if (!R->panic && ran && i < n) v = out[i] < R->lo[i] ? R->lo[i] : out[i] > R->hi[i] ? R->hi[i] : out[i];
    R->out[i] = v;
  }
}

void rt_took(rt_core *R, float took_s) {
  R->took_us = took_s * 1e6f;
  if (took_s > 2 * R->period_s) { if (++R->late_n >= RT_LATE_N) panic(R, "panic%s: tick is too slow for the loop (%.0f us)", 0, took_s * 1e6); }
  else R->late_n = 0;
}

int rt_tel(const rt_core *R, float *o) {
  o[RT_T_STEP] = (float)R->step; o[RT_T_TIME] = (float)R->t;
  o[RT_T_FLAGS] = (float)(RT_F_FLOW | (R->panic ? RT_F_PANIC : 0) | (R->stopped ? RT_F_STOPPED : 0) | (R->act >= 0 ? RT_F_PROGRAM : 0) | (R->cand >= 0 ? RT_F_SHADOW : 0) | (R->tr_armed ? RT_F_TRIG : 0));
  o[RT_T_WHY] = (float)R->why_n; o[RT_T_LOOP_US] = R->took_us; o[RT_T_STEPS] = (float)R->steps; o[RT_T_LOG_DROP] = (float)R->log_drop;
  o[RT_T_KNOB_SEQ] = (float)R->knob_seq; o[RT_T_PROG] = (float)R->prog_id; o[RT_T_NOUT] = (float)R->n_out; o[RT_T_NSHOW] = (float)R->n_show;
  int k = RT_T_S;
  for (int i = 0; i < RT_S_BASE; i++) o[k++] = R->s[i];
  for (int i = 0; i < R->n_out; i++) o[k++] = R->out[i];
  for (int i = 0; i < R->n_show; i++) o[k++] = R->show[i];
  return k;
}
