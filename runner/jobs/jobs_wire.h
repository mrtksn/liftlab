/* What the jobs' programs say to each other (docs/jobs.md). A person's own jobs run beside the flight program, on the drone's
 * computer or on the ground, one program there for all of them (dfb_jobs.c). They share the FC lab's line: datagrams that start
 * with 'j', which dfb_pi (pi/jobs_tap.h), the link (link/dfb_link.c) and the bridge (ground/wifi_bridge.py) pass on by who they are for.
 *
 *   'j' TO KIND FROM ...      little-endian; TO and FROM:
 */
#ifndef JOBS_WIRE_H
#define JOBS_WIRE_H
#include <stdint.h>
#include <string.h>

enum { JOBS_HUB = 0,      /* whoever passes it on: dfb_pi on the drone, the bridge on the ground */
       JOBS_AIR = 1, JOBS_GROUND = 2,        /* the jobs' programs */
       JOBS_PAGE = 3, JOBS_DRONE = 4,        /* LiftLab; the drone itself (dfb_pi): its values, its controls */
       JOBS_ENDS };
/* KIND
 *   'H' to the hub: u32 0             here I am (every half second)
 *   'H' to a jobs' program: u32 ms    say how you do so often ('S'), for the next 6 s
 *   'P' u32 id, total, off, data      a piece (JOBS_PIECE) of what this computer is to run: the blob of js/job-link.js jobBlob
 *   'G' u32 id, total                 run it. Answered by 'M' u32 id, total, bits (the pieces that are here) or by 'A'
 *   'A' u32 id, u8 took it, 3 × 0, text
 *   'F' u32 0                         run nothing any more
 *   'W' u32 stamp, u8 list, u8 n, u16 0, n × { u8 block, u8 0, u16 period [ms], u32 numbers 0–31, u32 numbers 32–63 }
 *       u32 program, u32 pi program  these values of yours, so often, for the next JOBS_HOLD seconds; the programs whose values they are
 *   'V' u32 that stamp, u16 how long ago it came [ms], u8 list, u8 group, then { u8 block, u8 n, u16 age [ms], n × f32 }
 *       the numbers asked for, in their order. The newest counts; a list is another one when what is asked changes
 *   'N' u8 slot, u8 n, u16 0, n × f32 a job's parameters
 *   'K' u32 program, u32 pi program, u8 n, 3 × 0, n × { u8 knob, u8 a stick, u8 whose, u8 0, f32 value, lo, hi, rest }
 *       the controls the jobs set now, all of them; only from the drone's own jobs' program (this computer alone: no radio)
 *   'k' u8 n, u8 why not, u16 0, n × u8   which of them count now: a stick in somebody's hand doesn't
 *   'S' how it does: jobs_core.c jobs_status
 *   'L' log lines: { u32 run, u8 slot, u8 0, u16 site, u16 n, u16 0, n × f32 } */

#define JOBS_PORT 14566                 /* where dfb_pi hears the drone's jobs' program, 127.0.0.1 (dfb_pi --jobs-port) */
#define JOBS_PIECE 1024                 /* [bytes] */
#define JOBS_DGRAM 1400
#define JOBS_HOLD 3.0                   /* [s] what is asked for goes on so long */
#define JOBS_BLOCK_OWN 8                /* js/rt-jobs.js JOB_FIRST_BLOCK: 8 the first job's values, 9 its stand-in's, 10 the second's … */
#define JOBS_BLOCKS 32
#define JOBS_ROW 64                     /* the most numbers in a block (a panel's knobs) */
#define JOBS_LEAVE 1e30f                /* js/rt-jobs.js JOB_LEAVE: the control stays as the person has it (from a tenth of it on) */
#define JOBS_WANTS 32

typedef struct { int n; double t; float v[JOBS_ROW]; } jobs_row;   /* the newest of a block: its numbers (0: nothing yet), when they were so */
typedef struct {
  double t; uint32_t stamp, prog, piprog; uint8_t list; int n;      /* when it asked last */
  struct { uint8_t block; double period, next, last; uint32_t at[2]; } w[JOBS_WANTS];
} jobs_sub;                                                         /* what somebody wants to hear of us */

static inline uint32_t jw_u32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }
static inline uint16_t jw_u16(const uint8_t *p) { uint16_t v; memcpy(&v, p, 2); return v; }
static inline float jw_f32(const uint8_t *p) { float v; memcpy(&v, p, 4); return v; }
static inline int jw_head(uint8_t *b, int to, int kind, int from) { b[0] = 'j'; b[1] = (uint8_t)to; b[2] = (uint8_t)kind; b[3] = (uint8_t)from; return 4; }

/* A 'W': 1 if it reads. */
static inline int jobs_asked(jobs_sub *S, const uint8_t *d, int n, double t) {
  if (n < 20 || d[9] > JOBS_WANTS || n < 12 + d[9] * 12 + 8) return 0;
  const int k = d[9], same = S->n == k && S->list == d[8] && t - S->t < JOBS_HOLD;
  S->t = t; S->stamp = jw_u32(d + 4); S->list = d[8]; S->n = k;
  for (int i = 0; i < k; i++) {
    const uint8_t *e = d + 12 + 12 * i; const int ms = jw_u16(e + 2);
    S->w[i].block = e[0]; S->w[i].period = (ms < 5 ? 5 : ms) / 1000.0; memcpy(S->w[i].at, e + 4, 8); if (!same) { S->w[i].next = 0; S->w[i].last = -1; }
  }
  S->prog = jw_u32(d + 12 + 12 * k); S->piprog = jw_u32(d + 16 + 12 * k); return 1;
}
/* What is due of it now goes out: those of one period together, each only if it is new. row(ctx, block): the newest, or NULL. */
static inline void jobs_tell(jobs_sub *S, int to, int from, double t, const jobs_row *(*row)(void *, int), void *rc, void (*send)(void *, const uint8_t *, int), void *sc) {
  if (!S->n || t - S->t > JOBS_HOLD) return;
  uint32_t done = 0;
  for (int i = 0; i < S->n; i++) {
    if (done >> i & 1u || t < S->w[i].next) continue;
    uint8_t b[JOBS_DGRAM]; int at = jw_head(b, to, 'V', from); const uint16_t held = (uint16_t)((t - S->t) * 1000);
    memcpy(b + 4, &S->stamp, 4); memcpy(b + 8, &held, 2); b[10] = S->list; b[11] = (uint8_t)i; at = 12;
    for (int k = i; k < S->n; k++) {
      if (S->w[k].period != S->w[i].period) continue;
      done |= 1u << k; S->w[k].next = t - S->w[k].next < S->w[k].period ? S->w[k].next + S->w[k].period : t + S->w[k].period;
      const jobs_row *r = S->w[k].block < JOBS_BLOCKS ? row(rc, S->w[k].block) : NULL; if (!r || !r->n || r->t == S->w[k].last) continue;
      int m = 0; for (int j = 0; j < JOBS_ROW; j++) m += S->w[k].at[j >> 5] >> (j & 31) & 1u;
      if (at + 4 + 4 * m > JOBS_DGRAM) { if (at > 12) send(sc, b, at); at = 12; }
      const double age = (t - r->t) * 1000; const uint16_t a = (uint16_t)(age < 0 ? 0 : age > 65535 ? 65535 : age);
      b[at] = S->w[k].block; b[at + 1] = (uint8_t)m; memcpy(b + at + 2, &a, 2); at += 4; S->w[k].last = r->t;
      for (int j = 0; j < JOBS_ROW; j++) if (S->w[k].at[j >> 5] >> (j & 31) & 1u) { const float v = j < r->n ? r->v[j] : 0; memcpy(b + at, &v, 4); at += 4; }
    }
    if (at > 12) send(sc, b, at);
  }
}
#endif
