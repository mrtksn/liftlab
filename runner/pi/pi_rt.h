/* The Pi's program (docs/fc-runtime.md, "Two computers"): the project's pi(st, s, knobs, dt), run by the same runtime
 * as the ESP32's tick (fc/rt_core.c, R.pi = 1), at the panel's pi.hz. It gets the camera's flow and the rangefinder
 * (as this Pi has them), the IDE's knobs, and the flight controller's telemetry (its sensors, its state, its show
 * values); its outputs are knobs of the flight controller's program (the panel's knobs "from": "pi"). This puts them
 * into the knob frames on their way to the ESP32 (RN_LINK_RT_IN): the IDE's frames as they come, and its own between
 * them, at its rate, while the IDE's knobs are fresh (the IDE stays the link watch: without it, the ESP32 panics as
 * before). Except while the program flies and says it copes alone (the layout's cover): Wi-Fi gone quiet for half a
 * second, or a page closed, is no reason to drop a flying drone. Then this keeps the frames going, the sticks let go, for
 * as long as it flies (or cover's seconds), and the program, which sees the link's age, holds, lands, or carries on when
 * the IDE is back; once it no longer flies, the quiet link stops everything as before. A page that connects while it
 * flies (another sender: a page opened again starts with its Arm switch off) doesn't change a knob until the person
 * does: each stays as the drone has it until the page sends it so, or moves it (P->keep); the page hears what they are
 * (LAB_PI_KNOBS) and takes them over. While the Pi's program is panicked, stopped or not there, those knobs are their panel values.
 * The Pi's program asking for panic (panic: 1) panics the flight controller too.
 *
 * The IDE loads it through the lab port (lab_tap.h 'g' with 1: the image, and its layout: PI_RT_LAYOUT below), and
 * hears it as records LAB_PI_TEL (rt_tel's floats), LAB_PI_LOG (its log lines, as RT_LOG), LAB_PI_WHY (its state,
 * a text line). Its knobs and commands (Run, Stop, panic) are the IDE's 'f' frames, which go to the ESP32 too; a
 * command with the argument PI_RT_ONLY (panic, clear, restart, stop) is for the Pi's program alone. 'g' 1 with TOTAL 0
 * takes the Pi's program away (a project without pi): the knob frames go to the ESP32 as they come again.
 *
 * Include after lab_tap.h and serial_tx.h (send_frame). runner/pi/test_rt_lab.c runs it end to end behind a fake ESP32. */
#ifndef PI_RT_H
#define PI_RT_H
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "rt_core.h"

#define PI_RT_ARENA 8192        /* [floats] js/rt-program.js RT_PI_ARENA_MAX */
#define PI_RT_CODE 32768        /* [words] RT_PI_CODE_MAX */
#define PI_RT_FRESH 0.15        /* [s] the IDE's knobs are fresh this long (it sends 20 a second): the Pi sends its own frames only meanwhile */
#define PI_RT_LETGO 0.3         /* [s] after this long without the IDE, covering, its sticks are let go (a short gap doesn't touch them) */
#define PI_RT_HB 0.5f           /* [s] without the IDE's knobs this long, the Pi's program panics (not while covering) */
#define PI_RT_COVER_MAX 120     /* [s] js/rt-program.js RT_COVER_MAX */
#define PI_RT_DOWN 120.0        /* [s] its program stopped in flight: its frames go on this long, with their panel values, for the ESP32 to come down by itself */
#define PI_RT_TEL_HZ 50.0       /* its telemetry to the page */
#define PI_RT_ONLY 2            /* RT_CTL's argument: this command is for the Pi's program, not the ESP32's */
#define LAB_PI_WHY 0xA6
#define LAB_PI_KNOBS 0xA7       /* floats: every knob as the drone flies with it, five times a second until the page has taken them over */
/* The layout after 'g' 1 0 0 ID TOTAL, little-endian: f32 hz, u32 knobs (the flight controller's), u32 n (the knobs
 * this program sets, ≤ RT_PI_OUT_MAX; over RT_OUT_MAX, its out list holds RT_PI_OUT_MAX), then n of: u32 index among the knobs, f32 its value while the program isn't
 * running, f32 lo, f32 hi. Then, when the panel has pi.cover: f32 seconds (0: no limit), u32 which of the program's show values, u32 the
 * values (bit v: v) that say it flies, u32 m, then m of: u32 index among the knobs, f32 its value let go. Then, when the
 * panel has a cover for the ESP32 too: u32 what RT_CTL_COVER tells it (rt_core.h), said again every second. */
#define PI_RT_LAYOUT(n) (12 + 16 * (n))
#define PI_RT_COVER(m) (16 + 8 * (m))

typedef struct {
  rt_core R; int ready;                                  /* a program has loaded (rt_init done) */
  float hz; int n_knobs, n_set, idx[RT_OUT_CAP];
  float ide[RT_KNOB_MAX]; int n_ide; uint32_t ide_seq; double ide_t;   /* the IDE's latest knobs */
  double next, tel_t; uint32_t asked, why_n;
  float fc[RT_TEL_MAX]; int fc_n; double fc_t;           /* the flight controller's latest RT_TEL */
  int cov; float cov_s; int cov_at; uint32_t cov_is;     /* the layout has a cover: at most this long (0: no limit), while show[cov_at] is in cov_is */
  uint64_t src; int n_keep, n_first; float keep[RT_KNOB_MAX], first[RT_KNOB_MAX]; uint8_t mine[RT_KNOB_MAX]; double keep_t;
                                                         /* whose knobs these are; a new page's while it flies: the drone's knobs, what the page sent first, the ones it has taken over */
  int n_rest, rest_i[RT_KNOB_MAX]; float rest_v[RT_KNOB_MAX]; int letgo, covered;   /* the knobs let go; that they are, that it covers */
  uint32_t fc_cov; double cov_t, air_t;                  /* RT_CTL_COVER's argument (0: none), last sent; when the program last flew (0: it hasn't) */
  uint32_t sent;                                         /* knob frames this sent to the ESP32 */
} pi_rt;

/* The person's own jobs (jobs_tap.h), when dfb_pi has them: the person's knobs as they come, the controls the jobs set put into a copy of
 * them, and the frame as the ESP32 gets it. */
static void (*pi_rt_hand)(const float *k, int n); static int (*pi_rt_over)(float *k, int n); static void (*pi_rt_went)(const float *k, int n, double t);

static float pi_rt_arena[2][PI_RT_ARENA]; static int32_t pi_rt_code[2][PI_RT_CODE];

static uint32_t pi_rt_u32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }
static float pi_rt_f32(const uint8_t *p) { float v; memcpy(&v, p, 4); return v; }

/* A program from the IDE: its image and layout. 0, or −1 with why. */
static int pi_rt_load(pi_rt *P, const uint8_t *img, uint32_t n, const uint8_t *lay, uint32_t ln, char *why, int wn) {
  if (ln < 12) { snprintf(why, (size_t)wn, "no layout came with it"); return -1; }
  const float hz = pi_rt_f32(lay); const uint32_t nk = pi_rt_u32(lay + 4), ns = pi_rt_u32(lay + 8);
  if (!(hz >= 1 && hz <= 500) || nk > RT_KNOB_MAX || ns > RT_PI_OUT_MAX || ns > nk || ln < PI_RT_LAYOUT(ns)) { snprintf(why, (size_t)wn, "its layout isn't one this Pi reads"); return -1; }
  for (uint32_t i = 0; i < ns; i++) if (pi_rt_u32(lay + 12 + 16 * i) >= nk) { snprintf(why, (size_t)wn, "its layout names a knob past the panel's"); return -1; }
  const uint8_t *c = lay + PI_RT_LAYOUT(ns); uint32_t m = 0; float cs = 0;
  if (ln > PI_RT_LAYOUT(ns)) {
    if (ln < PI_RT_LAYOUT(ns) + PI_RT_COVER(0)) { snprintf(why, (size_t)wn, "its layout isn't one this Pi reads"); return -1; }
    cs = pi_rt_f32(c); m = pi_rt_u32(c + 12);
    if (!(cs >= 0 && cs <= PI_RT_COVER_MAX) || pi_rt_u32(c + 4) >= RT_SHOW_MAX || m > nk || ln < PI_RT_LAYOUT(ns) + PI_RT_COVER(m)) { snprintf(why, (size_t)wn, "its layout's cover isn't one this Pi reads"); return -1; }
    for (uint32_t i = 0; i < m; i++) if (pi_rt_u32(c + 16 + 8 * i) >= nk) { snprintf(why, (size_t)wn, "its layout's cover names a knob past the panel's"); return -1; }
  }
  if (ns > RT_OUT_CAP) { snprintf(why, (size_t)wn, "it sets %u knobs; this Pi's runtime takes %d (build it with RT_OUT_CAP=%d)", (unsigned)ns, RT_OUT_CAP, RT_PI_OUT_MAX); return -1; }
  if (!P->ready) {
    float *a[2] = { pi_rt_arena[0], pi_rt_arena[1] }; int32_t *c[2] = { pi_rt_code[0], pi_rt_code[1] };
    rt_init(&P->R, a, PI_RT_ARENA, c, PI_RT_CODE); P->R.pi = 1; P->R.hb_s = PI_RT_HB; P->R.shadow_s = 0;
    /* (a fresh runtime counts from 0: so does this, or a program that asked for panic before an unload would seem to
     * ask again as the next one loads, and panic the flight controller; and its state line is said again) */
    P->asked = P->R.asked; P->why_n = (uint32_t)-1;
  }
  P->R.out_list = ns > RT_OUT_MAX ? RT_PI_OUT_MAX : RT_OUT_MAX;
  if (rt_load(&P->R, img, n, why, wn)) return -1;
  P->ready = 1; P->hz = hz; P->n_knobs = (int)nk; P->n_set = (int)ns; P->R.n_out = (int)ns; P->R.period_s = 1.0f / hz;
  for (uint32_t i = 0; i < ns; i++) {
    const uint8_t *e = lay + 12 + 16 * i;
    P->idx[i] = (int)pi_rt_u32(e); P->R.safe[i] = pi_rt_f32(e + 4); P->R.lo[i] = pi_rt_f32(e + 8); P->R.hi[i] = pi_rt_f32(e + 12);
    P->R.out[i] = P->R.safe[i];
  }
  P->cov = ln > PI_RT_LAYOUT(ns); P->cov_s = cs; P->cov_at = P->cov ? (int)pi_rt_u32(c + 4) : 0; P->cov_is = P->cov ? pi_rt_u32(c + 8) : 0; P->n_rest = (int)m; P->letgo = P->covered = 0; P->n_keep = 0;
  P->fc_cov = P->cov && ln >= PI_RT_LAYOUT(ns) + PI_RT_COVER(m) + 4 ? pi_rt_u32(c + PI_RT_COVER(m)) : 0; P->cov_t = P->air_t = 0;
  for (uint32_t i = 0; i < m; i++) { P->rest_i[i] = (int)pi_rt_u32(c + 16 + 8 * i); P->rest_v[i] = pi_rt_f32(c + 20 + 8 * i); }
  return 0;
}
/* Whether the program flies, by what it showed last (its cover), and runs; and whether it flies on without the IDE now. */
static int pi_rt_flies(const pi_rt *P) {
  if (!P->ready || !P->cov || !P->n_ide || P->R.act < 0 || P->R.panic || P->R.stopped || P->cov_at >= P->R.n_show) return 0;
  const float v = P->R.show[P->cov_at]; const int k = v >= 0 && v < 32 ? (int)v : -1;
  return k >= 0 && (float)k == v && (P->cov_is >> k & 1u);
}
static int pi_rt_cover(const pi_rt *P, double t) { return pi_rt_flies(P) && (P->cov_s <= 0 || t - P->ide_t <= P->cov_s); }
/* What is in the person's hand, let go. */
static void pi_rt_rest(const pi_rt *P, float *k, int n) { for (int i = 0; i < P->n_rest; i++) if (P->rest_i[i] < n) k[P->rest_i[i]] = P->rest_v[i]; }
/* The knobs of a page that came while it flies (k, n of them): the drone's for every one it hasn't taken over. Returns how many. */
static int pi_rt_takeover(pi_rt *P, float *k, int n) {
  if (!P->n_keep) return n;
  if (!pi_rt_flies(P)) { P->n_keep = 0; return n; }
  int left = 0;
  for (int i = 0; i < P->n_keep; i++) {
    if (P->mine[i]) { if (i >= n) k[i] = P->keep[i]; continue; }
    if (i < n && i >= P->n_first) P->first[i] = k[i];
    if (i < n && (k[i] == P->keep[i] || k[i] != P->first[i])) P->mine[i] = 1;
    else { k[i] = P->keep[i]; left++; }
  }
  if (n > P->n_first) P->n_first = n;
  if (n < P->n_keep) n = P->n_keep;
  if (!left) P->n_keep = 0;
  return n;
}
/* The knobs as the flight controller gets them: the IDE's, with this program's (or their panel values). */
static uint32_t pi_rt_frame(const pi_rt *P, uint8_t *buf) {
  memcpy(buf, &P->ide_seq, 4);
  float k[RT_KNOB_MAX]; memcpy(k, P->ide, sizeof k);
  if (pi_rt_over) pi_rt_over(k, P->n_ide);
  for (int i = 0; i < P->n_set; i++) if (P->idx[i] < P->n_ide) k[P->idx[i]] = P->R.out[i];
  if (pi_rt_went) pi_rt_went(k, P->n_ide, now_s());
  memcpy(buf + 4, k, (size_t)P->n_ide * 4);
  return 4 + (uint32_t)P->n_ide * 4;
}
/* The IDE's knob frame (RN_LINK_RT_IN: u32 seq, floats): 1 if this sent it on (with its own values), 0 to relay it as it is. */
static int pi_rt_knobs(pi_rt *P, int link, const uint8_t *p, uint32_t n, uint64_t src, double t) {
  if (!P->ready || n < 4) return 0;
  int nk = (int)((n - 4) / 4); if (nk > RT_KNOB_MAX) nk = RT_KNOB_MAX;
  if (src != P->src && pi_rt_flies(P)) {
    P->n_keep = P->n_ide; P->n_first = 0; memcpy(P->keep, P->ide, sizeof P->keep); memset(P->mine, 0, sizeof P->mine); pi_rt_rest(P, P->keep, P->n_keep);
    printf("pi: another page while it flies: the knobs stay as they are until it takes them over\n"); fflush(stdout);
  }
  P->src = src;
  memset(P->ide, 0, sizeof P->ide); memcpy(P->ide, p + 4, (size_t)nk * 4);
  nk = pi_rt_takeover(P, P->ide, nk);
  P->n_ide = nk; P->ide_seq = pi_rt_u32(p); P->ide_t = t; P->letgo = 0;
  rt_knobs(&P->R, P->ide_seq, P->ide, nk, t); if (pi_rt_hand) pi_rt_hand(P->ide, nk);
  uint8_t b[4 + 4 * RT_KNOB_MAX]; send_frame(link, RN_LINK_RT_IN, b, pi_rt_frame(P, b)); P->sent++;
  return 1;
}
/* The IDE's commands go to the ESP32 as they are; Run, Stop, panic and restart apply here too. 1: it was for the Pi
 * alone (PI_RT_ONLY): not to the ESP32. */
static int pi_rt_ctl(pi_rt *P, const uint8_t *p, uint32_t n) {
  if (n < 4) return 0;
  const uint32_t cmd = pi_rt_u32(p), arg = n >= 8 ? pi_rt_u32(p + 4) : 0;
  const int mine = cmd == RT_CTL_PANIC || cmd == RT_CTL_CLEAR || cmd == RT_CTL_RESTART || cmd == RT_CTL_STOP;
  if (mine && P->ready) rt_ctl(&P->R, (int)cmd, 0);
  return mine && arg == PI_RT_ONLY;
}
/* No Pi program any more. */
static void pi_rt_unload(pi_rt *P) { P->ready = 0; P->n_ide = 0; P->n_keep = 0; }
/* The flight controller's telemetry, as it comes. */
static void pi_rt_fc(pi_rt *P, const uint8_t *p, uint32_t n, double t) {
  if (n < RT_T_S * 4 || n > sizeof P->fc) return;
  memcpy(P->fc, p, n); P->fc_n = (int)(n / 4); P->fc_t = t;
}
/* One scheduled Pi program step (I: the camera's flow and the rangefinder, filled by the caller;
 * the rest is filled here), its frame to the ESP32, and its words to the page. */
static void pi_rt_step(pi_rt *P, int link, lab_tap *T, rt_pi_in *I, double t) {
  const double dt = 1.0 / P->hz;
  P->next = P->next > 0 && t - P->next < dt ? P->next + dt : t + dt;
  /* what the flight controller says */
  const float *f = P->fc; const int fl = P->fc_n ? (int)f[RT_T_FLAGS] : 0, nout = P->fc_n ? (int)f[RT_T_NOUT] : 0, nsh = P->fc_n ? (int)f[RT_T_NSHOW] : 0;
  I->t = (float)t; I->fc_age = P->fc_n ? (float)(t - P->fc_t) : 1e3f;
  I->fc_panic = !!(fl & RT_F_PANIC); I->fc_running = (fl & RT_F_PROGRAM) && !(fl & (RT_F_PANIC | RT_F_STOPPED));
  for (int i = 0; i < 3; i++) { I->fc_gyro[i] = P->fc_n ? f[RT_T_S + 1 + i] : 0; I->fc_acc[i] = P->fc_n ? f[RT_T_S + 4 + i] : 0; }
  I->fc_nshow = 0;
  if (P->fc_n && RT_T_S + RT_S_BASE + nout + nsh <= P->fc_n && nsh <= RT_SHOW_MAX) { I->fc_nshow = nsh; memcpy(I->fc_show, f + RT_T_S + RT_S_BASE + nout, (size_t)nsh * 4); }
  /* without the IDE: on, with the sticks let go, while it flies; else the link watch is on (a panic) */
  const int cover = pi_rt_cover(P, t);
  if (cover && !P->letgo && t - P->ide_t > PI_RT_LETGO) {
    P->letgo = 1;
    pi_rt_rest(P, P->ide, P->n_ide); pi_rt_rest(P, P->R.knobs, P->n_ide); if (pi_rt_hand) pi_rt_hand(P->ide, P->n_ide);
  }
  const int alone = cover && t - P->ide_t > PI_RT_HB;
  if (alone != P->covered) {
    P->covered = alone;
    if (alone) { printf("pi: no knobs from the page for %.1f s: the program flies on without it\n", t - P->ide_t); lab_say(T, t, "pi: the page went quiet in flight: the program flies on without it"); }
    else if (t - P->ide_t < PI_RT_HB) { printf("pi: the page is back\n"); lab_say(T, t, "pi: the page is back"); }
    fflush(stdout);
  }
  P->R.hb_s = cover ? 0 : PI_RT_HB;
  /* its step (with the controls the jobs set, as they are now) */
  if (pi_rt_over) { for (int i = 0; i < P->n_ide; i++) P->R.knobs[i] = isfinite(P->ide[i]) ? P->ide[i] : 0; pi_rt_over(P->R.knobs, P->n_ide); }
  const double t0 = now_s();
  rt_step_pi(&P->R, I, (float)dt);
  rt_took(&P->R, (float)(now_s() - t0));
  if (P->R.asked != P->asked) {                                   /* it asked for panic: the flight controller too */
    P->asked = P->R.asked;
    uint32_t c[2] = { RT_CTL_PANIC, 1 }; send_frame(link, RN_LINK_RT_CTL, c, 8);
    lab_say(T, t, "pi: its program asked for panic: the flight controller is told to panic too");
  }
  /* (its program stopped in flight, the page gone too: the frames go on, so that the ESP32's link watch doesn't drop it) */
  if (pi_rt_flies(P)) P->air_t = t;
  else if (!P->R.panic && !P->R.stopped) P->air_t = 0;
  const int down = P->air_t > 0 && t - P->air_t < PI_RT_DOWN;
  if (P->fc_cov && !P->R.panic && t - P->cov_t >= 1) { P->cov_t = t; uint32_t c[2] = { RT_CTL_COVER, P->fc_cov }; send_frame(link, RN_LINK_RT_CTL, c, 8); }
  if (P->n_ide && (t - P->ide_t < PI_RT_FRESH || pi_rt_cover(P, t) || down)) { uint8_t b[4 + 4 * RT_KNOB_MAX]; send_frame(link, RN_LINK_RT_IN, b, pi_rt_frame(P, b)); P->sent++; }
  /* to the page */
  if (P->n_keep && t - P->keep_t >= 0.2) { P->keep_t = t; lab_record(T, LAB_PI_KNOBS, P->keep, (uint32_t)P->n_keep * 4, t, 1); }
  if (P->R.why_n != P->why_n) { P->why_n = P->R.why_n; lab_record(T, LAB_PI_WHY, P->R.why, (uint32_t)strlen(P->R.why), t, 1); printf("pi: %s\n", P->R.why); fflush(stdout); }
  if (t - P->tel_t >= 1.0 / PI_RT_TEL_HZ) { P->tel_t = t; float o[RT_TEL_MAX]; const int k = rt_tel(&P->R, o); lab_record(T, LAB_PI_TEL, o, (uint32_t)k * 4, t, 0); }
  uint8_t lb[RT_LOG_CAP]; const uint32_t ln = rt_log_take(&P->R, lb, 1200);
  if (ln) lab_record(T, LAB_PI_LOG, lb, ln, t, 0);
}
#endif
