/* The Pi's program (docs/fc-runtime.md, "Two computers"): the project's pi(st, s, knobs, dt), run by the same runtime
 * as the ESP32's tick (fc/rt_core.c, R.pi = 1), at the panel's pi.hz. It gets the camera's flow and the rangefinder
 * (as this Pi has them), the IDE's knobs, and the flight controller's telemetry (its sensors, its state, its show
 * values); its outputs are knobs of the flight controller's program (the panel's knobs "from": "pi"). This puts them
 * into the knob frames on their way to the ESP32 (RN_LINK_RT_IN): the IDE's frames as they come, and its own between
 * them, at its rate, while the IDE's knobs are fresh (the IDE stays the link watch: without it, the ESP32 panics as
 * before). While the Pi's program is panicked, stopped or not there, those knobs are their panel values.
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
#include <stdint.h>
#include <string.h>
#include "rt_core.h"

#define PI_RT_ARENA 8192        /* [floats] js/rt-program.js RT_PI_ARENA_MAX */
#define PI_RT_CODE 16384        /* [words] RT_PI_CODE_MAX */
#define PI_RT_FRESH 0.15        /* [s] the IDE's knobs are fresh this long (it sends 20 a second): the Pi sends its own frames only meanwhile */
#define PI_RT_TEL_HZ 50.0       /* its telemetry to the page */
#define PI_RT_ONLY 2            /* RT_CTL's argument: this command is for the Pi's program, not the ESP32's */
#define LAB_PI_WHY 0xA6
/* The layout after 'g' 1 0 0 ID TOTAL, little-endian: f32 hz, u32 knobs (the flight controller's), u32 n (the knobs
 * this program sets, ≤ RT_PI_OUT_MAX; over RT_OUT_MAX, its out list holds RT_PI_OUT_MAX), then n of: u32 index among the knobs, f32 its value while the program isn't
 * running, f32 lo, f32 hi. */
#define PI_RT_LAYOUT(n) (12 + 16 * (n))

typedef struct {
  rt_core R; int ready;                                  /* a program has loaded (rt_init done) */
  float hz; int n_knobs, n_set, idx[RT_OUT_CAP];
  float ide[RT_KNOB_MAX]; int n_ide; uint32_t ide_seq; double ide_t;   /* the IDE's latest knobs */
  double next, tel_t; uint32_t asked, why_n;
  float fc[RT_TEL_MAX]; int fc_n; double fc_t;           /* the flight controller's latest RT_TEL */
  uint32_t sent;                                         /* knob frames this sent to the ESP32 */
} pi_rt;

static float pi_rt_arena[2][PI_RT_ARENA]; static int32_t pi_rt_code[2][PI_RT_CODE];

static uint32_t pi_rt_u32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }
static float pi_rt_f32(const uint8_t *p) { float v; memcpy(&v, p, 4); return v; }

/* A program from the IDE: its image and layout. 0, or −1 with why. */
static int pi_rt_load(pi_rt *P, const uint8_t *img, uint32_t n, const uint8_t *lay, uint32_t ln, char *why, int wn) {
  if (ln < 12) { snprintf(why, (size_t)wn, "no layout came with it"); return -1; }
  const float hz = pi_rt_f32(lay); const uint32_t nk = pi_rt_u32(lay + 4), ns = pi_rt_u32(lay + 8);
  if (!(hz >= 1 && hz <= 500) || nk > RT_KNOB_MAX || ns > RT_PI_OUT_MAX || ns > nk || ln < PI_RT_LAYOUT(ns)) { snprintf(why, (size_t)wn, "its layout isn't one this Pi reads"); return -1; }
  for (uint32_t i = 0; i < ns; i++) if (pi_rt_u32(lay + 12 + 16 * i) >= nk) { snprintf(why, (size_t)wn, "its layout names a knob past the panel's"); return -1; }
  if (ns > RT_OUT_CAP) { snprintf(why, (size_t)wn, "it sets %u knobs; this Pi's runtime takes %d (build it with RT_OUT_CAP=%d)", (unsigned)ns, RT_OUT_CAP, RT_PI_OUT_MAX); return -1; }
  if (!P->ready) {
    float *a[2] = { pi_rt_arena[0], pi_rt_arena[1] }; int32_t *c[2] = { pi_rt_code[0], pi_rt_code[1] };
    rt_init(&P->R, a, PI_RT_ARENA, c, PI_RT_CODE); P->R.pi = 1; P->R.hb_s = 0.5f; P->R.shadow_s = 0;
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
  return 0;
}
/* The knobs as the flight controller gets them: the IDE's, with this program's (or their panel values). */
static uint32_t pi_rt_frame(const pi_rt *P, uint8_t *buf) {
  memcpy(buf, &P->ide_seq, 4);
  float k[RT_KNOB_MAX]; memcpy(k, P->ide, sizeof k);
  for (int i = 0; i < P->n_set; i++) if (P->idx[i] < P->n_ide) k[P->idx[i]] = P->R.out[i];
  memcpy(buf + 4, k, (size_t)P->n_ide * 4);
  return 4 + (uint32_t)P->n_ide * 4;
}
/* The IDE's knob frame (RN_LINK_RT_IN: u32 seq, floats): 1 if this sent it on (with its own values), 0 to relay it as it is. */
static int pi_rt_knobs(pi_rt *P, int link, const uint8_t *p, uint32_t n, double t) {
  if (!P->ready || n < 4) return 0;
  int nk = (int)((n - 4) / 4); if (nk > RT_KNOB_MAX) nk = RT_KNOB_MAX;
  memset(P->ide, 0, sizeof P->ide); memcpy(P->ide, p + 4, (size_t)nk * 4);
  P->n_ide = nk; P->ide_seq = pi_rt_u32(p); P->ide_t = t;
  rt_knobs(&P->R, P->ide_seq, P->ide, nk, t);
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
static void pi_rt_unload(pi_rt *P) { P->ready = 0; P->n_ide = 0; }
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
  /* its step */
  const double t0 = now_s();
  rt_step_pi(&P->R, I, (float)dt);
  rt_took(&P->R, (float)(now_s() - t0));
  if (P->R.asked != P->asked) {                                   /* it asked for panic: the flight controller too */
    P->asked = P->R.asked;
    uint32_t c[2] = { RT_CTL_PANIC, 1 }; send_frame(link, RN_LINK_RT_CTL, c, 8);
    lab_say(T, t, "pi: its program asked for panic: the flight controller is told to panic too");
  }
  if (P->n_ide && t - P->ide_t < PI_RT_FRESH) { uint8_t b[4 + 4 * RT_KNOB_MAX]; send_frame(link, RN_LINK_RT_IN, b, pi_rt_frame(P, b)); P->sent++; }
  /* to the page */
  if (P->R.why_n != P->why_n) { P->why_n = P->R.why_n; lab_record(T, LAB_PI_WHY, P->R.why, (uint32_t)strlen(P->R.why), t, 1); printf("pi: %s\n", P->R.why); fflush(stdout); }
  if (t - P->tel_t >= 1.0 / PI_RT_TEL_HZ) { P->tel_t = t; float o[RT_TEL_MAX]; const int k = rt_tel(&P->R, o); lab_record(T, LAB_PI_TEL, o, (uint32_t)k * 4, t, 0); }
  uint8_t lb[RT_LOG_CAP]; const uint32_t ln = rt_log_take(&P->R, lb, 1200);
  if (ln) lab_record(T, LAB_PI_LOG, lb, ln, t, 0);
}
#endif
