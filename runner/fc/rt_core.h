/*
 * LiftLab runtime: the ESP32 runs the program's tick, and nothing about flying (docs/fc-runtime.md).
 *
 * Portable C, no hardware: the firmware (fc/esp32/main/rt_esp.c) gives it the sensors each loop and sends the outputs
 * it leaves in R->out; test_rt.c drives it on a computer. It:
 *   - loads programs (one slot running, one for the next: checked, self-tested, run beside the running one for
 *     shadow_s seconds, then swapped in with the memory fields of the same name);
 *   - calls tick(st, s, knobs, dt) and checks what it returns;
 *   - panics: every output at its safe value (a value, let go, or held where it is: RT_OFF). Latched; set by the IDE, a quiet link (hb_s), and the program
 *     (a trap, an output that isn't a finite number, panic: 1, or ticks late ten times in a row). Cleared by the IDE.
 *   - keeps the program's log() lines (rate-limited per line) and traces of whole steps for the link to send.
 * One thread calls rt_step, rt_knobs, rt_ctl and rt_took (the control loop); another may call rt_load (it loads into
 * the free slot, and the loop picks it up) and take the logs and traces (rt_log_take, rt_trace_take).
 */
#ifndef RT_CORE_H
#define RT_CORE_H
#include <stdint.h>
#include "rn.h"
#include "rt_flow.h"

#define RT_OUT_MAX 16           /* output channels (js/rt-program.js RT_OUT_MAX) */
#define RT_PI_OUT_MAX 32        /* knobs the Pi's program may set (js/rt-program.js RT_PI_OUT_MAX): its out holds this many
                                   when it sets more than RT_OUT_MAX (else RT_OUT_MAX, as tick's) */
#ifndef RT_OUT_CAP
#define RT_OUT_CAP RT_OUT_MAX   /* the arrays' room for outputs: the Pi's build raises it to RT_PI_OUT_MAX (-DRT_OUT_CAP=32) */
#endif
#define RT_KNOB_MAX 64           /* knobs a panel may have (js/rt-program.js RT_KNOB_MAX; 32 before the knob count was
                                  * in the status line). They come in, 100 a second from the Pi: plenty of room. */
#define RT_SHOW_MAX 32           /* values tick may show: they go out in its telemetry, 200 a second at 921600 baud, and
                                  * that direction is the busy one */
#define RT_S_BASE 21            /* original program ABI and telemetry sensor prefix */
#define RT_S_N (RT_S_BASE + 12)               /* floats of s (js/rt-program.js RT_S_FIELDS) */
#define RT_RET_MIN (1 + RT_OUT_MAX + 1)   /* out (a list), show (none), panic */
/* The Pi's program (docs/fc-runtime.md, "Two computers"): pi(st, s, knobs, dt) → { out, show, panic }, its outputs the
 * knobs it sets on the flight controller. Its s (js/rt-program.js RT_PI_S_FIELDS): t, linkAge, panic, flow (opt: rate
 * [2], range, quality, offset [3], age, fresh), range (opt), fc { age, panic, running, gyro [3], acc [3], show {…} }:
 * RT_PI_S_BASE floats, then the flight controller's show values the program reads. A program that reads one of the fields
 * after them (zoom, fix, tile) has the show values' room whole (RT_SHOW_MAX) and then RT_PI_S_MORE floats, and one that
 * reads near RT_PI_S_NEAR more: a Pi from before these refuses it, and one that has them still runs the older programs. */
#define RT_PI_S_BASE 24
#define RT_PI_S_MORE 11          /* zoom (opt), fix (opt: x, y, z, sure), tile (opt: x, y, z) */
#define RT_PI_S_NEAR 43          /* near (opt): what is around it, by the base's map (nav/near_core.h near_floats) */
#define RT_SIN_MAX 128          /* [floats] tick's s */
#define RT_PI_SIN (RT_PI_S_BASE + RT_SHOW_MAX + RT_PI_S_MORE + RT_PI_S_NEAR)   /* and pi's, at most */
#define RT_PI_ROOM (RT_OUT_CAP >= RT_PI_OUT_MAX ? RT_PI_SIN : RT_PI_S_BASE + RT_SHOW_MAX)   /* what this build fills of it */
#define RT_SIN_CAP (RT_OUT_CAP >= RT_PI_OUT_MAX && RT_PI_SIN > RT_SIN_MAX ? RT_PI_SIN : RT_SIN_MAX)   /* s's room */
#define RT_DEV_MAX (RT_SIN_MAX - RT_S_N)   /* [floats] s.dev, after RT_S_N: what the design's own devices give (js/rt-program.js
                                 * rtDevSig: each an opt record, a flag and its outputs). A board with no driver for them
                                 * leaves n_dev 0: every device reads null. */
/* An output let go: its motor is not driven (a servo with no pulses, a bridge with its pins low, a bus motor told to let
 * go). The program sends OFF (js/rt-program.js RT_OFF; from a tenth of it on), and the output is NaN. A safe value may be NaN too,
 * or INFINITY: the output keeps what it was sent last (NaN before the first). */
#define RT_OFF 1e30f
#define RT_LOG_CAP 2048         /* [bytes] log lines waiting for the link (sent every few ms) */
#define RT_TRACE_CAP 4096       /* [bytes] a traced step (or several) */
#define RT_SITES 256            /* log lines rate-limited each on its own; the rest share the last bucket */
#define RT_LOG_HZ 20.0f         /* a log line at most this often (bursts of RT_LOG_HZ) */
#define RT_LATE_N 10            /* ticks late in a row that panic */
#define RT_FN_MAX 1             /* formulas in a program: tick (the Pi's: pi) */

/* RT_CTL_PANIC's argument: 1 the Pi's program asked (pi_rt.h), else the IDE */
enum { RT_CTL_PANIC = 1, RT_CTL_CLEAR = 2, RT_CTL_RESTART = 3, RT_CTL_TRACE = 4, RT_CTL_TRIG = 5, RT_CTL_STOP = 6,
       RT_CTL_COVER = 7 };
/* RT_CTL_COVER's argument: which of the program's show values (<< 24) and the values that say it flies (bit v: v, up to
 * 23). While it says so, a quiet link and slow ticks don't stop the outputs: the program sees the link's age and comes
 * down by itself. For RT_ALONE_S without the link at most. The Pi says it again every second (pi_rt.h); 0: no cover. */
#define RT_ALONE_S 120.0
/* telemetry flags */
enum { RT_F_PANIC = 1, RT_F_STOPPED = 2, RT_F_PROGRAM = 4, RT_F_SHADOW = 8, RT_F_TRIG = 16, RT_F_FLOW = 32, RT_F_KEPT = 64 };
/* RT_T_PROG: the running program's id, rt_image_id of its image (0: none); RT_F_KEPT: it is the one the board keeps
 * for its next start (kept_id, set by the firmware) */
/* RN_LINK_RT_TEL, little-endian floats: */
enum { RT_T_STEP = 0, RT_T_TIME, RT_T_FLAGS, RT_T_WHY, RT_T_LOOP_US, RT_T_STEPS, RT_T_LOG_DROP, RT_T_KNOB_SEQ, RT_T_PROG, RT_T_NOUT, RT_T_NSHOW,
       RT_T_S /* RT_S_N floats of s, then n_out outputs as sent, then n_show values */ };
#define RT_TEL_MAX (RT_T_S + RT_S_BASE + RT_OUT_CAP + RT_SHOW_MAX)

typedef struct {
  float t, gyro[3], acc[3]; int imu_ok;
  int have_mag; float mag[3];
  int have_baro; float baro; int baro_new;
  int have_range; float range;
  int have_flow; rt_flow_sample flow;
  float vbatt;
  int n_dev; float dev[RT_DEV_MAX];   /* s.dev's floats as laid out (n_dev of them; the rest read 0: null) */
  int dev_own;                 /* 1: they are from the running program's own drivers: a new one beside it reads null */
} rt_sensors;

/* What the Pi's program gets (rt_step_pi). */
typedef struct {
  float t;
  int have_flow; float flow_rate[2], flow_range, flow_q, flow_off[3], flow_age; int flow_new;   /* the camera's, in the body's axes */
  int have_range; float range;
  float fc_age; int fc_panic, fc_running; float fc_gyro[3], fc_acc[3];   /* the flight controller's telemetry (its chip's axes) */
  int fc_nshow; float fc_show[RT_SHOW_MAX];
  int have_zoom; float zoom;                                             /* how fast the camera's picture grows [1/s] */
  int have_fix; float fix[4]; int have_tile; float tile[3];              /* from a base on the ground (pi/space_in.h), for this step only */
  int have_near; float near[RT_PI_S_NEAR - 1];
} rt_pi_in;

typedef struct {
  int pi;                      /* 0: the flight controller's tick; 1: the Pi's pi (set before loading) */
  /* set by the firmware */
  int n_out; float safe[RT_OUT_CAP], lo[RT_OUT_CAP], hi[RT_OUT_CAP];   /* each output: its safe value and limits */
  uint32_t may_off;            /* bit i: output i can be let go (a joint's motor); OFF is another's safe value */
  int out_list;                /* the size of the out list in what the program returns (RT_OUT_MAX; the Pi's: set before loading) */
  float hb_s;                  /* panic when the knobs stop coming for this long (0: never) */
  float period_s;              /* the loop's period: a tick slower than twice it is late */
  float shadow_s;              /* a new program runs beside the old one this long first */
  /* the programs */
  rn_prog P[2]; rn_fn fns[2][RT_FN_MAX]; float *arena[2]; int32_t *code[2]; uint32_t arena_cap, code_cap;
  int fi[2];                   /* tick's index in each */
  volatile int act, cand, pending;   /* slots (−1 none); pending: slot + 1 loaded and waiting for the loop */
  float shadow_t; uint32_t prog_id;  /* the running program's image id (0: none) */
  int fate;                    /* what became of the last one loaded: it took over (1), it was refused beside the old one (−1); the firmware clears it */
  int n_dev, dev_own;          /* (this step's rt_sensors) */
  uint32_t img_id[2];          /* each slot's */
  int list[2];                 /* each slot's out list size (out_list when it loaded) */
  volatile uint32_t kept_id;   /* set by the firmware: the program it keeps for its next start (0: none) */
  /* what happens */
  int panic, stopped; char why[96]; volatile uint32_t why_n;
  float knobs[RT_KNOB_MAX]; int n_knobs; uint32_t knob_seq; double knob_t;
  double t; uint32_t step; int32_t steps;   /* the last tick's steps */
  float s[RT_SIN_CAP]; float out[RT_OUT_CAP]; uint32_t asked;   /* asked: times the program returned panic: 1 */ float show[RT_SHOW_MAX]; int n_show;
  int late_n; float took_us;
  uint32_t cover; int alone;   /* RT_CTL_COVER's argument; that it flies on without the link */
  /* log() lines: records [u32 step][u16 site][u16 floats][floats] in a ring */
  uint8_t logb[RT_LOG_CAP]; volatile uint32_t log_w, log_r; uint32_t log_drop;
  float tok[RT_SITES]; double tok_t[RT_SITES];
  /* traces: steps [u32 step][u32 bytes][records: u16 site, u8 kind (0 log, 1 call/return, 2 trace()), u8 0,
   * u32 steps so far, u16 floats, u16 0, floats] */
  uint8_t trb[RT_TRACE_CAP]; uint32_t tr_n, tr_step_at; volatile int tr_ready; int tr_left, tr_armed, tr_cap, tr_fired, tr_over;
} rt_core;

void rt_init(rt_core *R, float *arenas[2], uint32_t arena_cap, int32_t *codes[2], uint32_t code_cap);
/* A program's id: its image's FNV-1a hash folded to 24 bits (exact in the telemetry's float), never 0. The pages
 * reckon it the same way (js/rt-program.js rtImageId). */
uint32_t rt_image_id(const uint8_t *img, uint32_t len);
/* Load a program into the free slot (any thread): checked, self-tested; the loop starts it (or runs it beside the
 * running one first) at its next step. 0, or −1 with why. */
int rt_load(rt_core *R, const uint8_t *img, uint32_t len, char *why, int whyn);
/* The knobs as the IDE sent them (seq: its count; now: the same clock as the sensors' t). */
/* s.dev's floats the running program reads (0: it reads no s.dev, or no program runs) */
int rt_dev_floats(const rt_core *R);
/* Every output as it is before the program first says anything (after safe, lo, hi are set) */
void rt_rest(rt_core *R);
void rt_knobs(rt_core *R, uint32_t seq, const float *v, int n, double now);
void rt_ctl(rt_core *R, int cmd, int arg);
/* One loop: run tick (and a new program beside it), leave the outputs in R->out. */
void rt_step(rt_core *R, const rt_sensors *S, float dt);
/* The same, for the Pi's program. */
void rt_step_pi(rt_core *R, const rt_pi_in *I, float dt);
/* How long the last step took [s]: ten in a row slower than two periods panic (flying, RT_CTL_COVER: only said). */
void rt_took(rt_core *R, float took_s);
int rt_tel(const rt_core *R, float *o);
/* The log lines waiting: copies whole records into buf (at most cap bytes), returns the bytes. */
uint32_t rt_log_take(rt_core *R, uint8_t *buf, uint32_t cap);
/* A finished trace: its bytes (0 if none); call rt_trace_done once sent. */
uint32_t rt_trace_take(rt_core *R, const uint8_t **p);
void rt_trace_done(rt_core *R);
#endif
