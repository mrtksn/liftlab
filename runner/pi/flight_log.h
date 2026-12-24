/* The flight log: everything that crosses dfb_pi, kept in this computer's memory only (never a file: an SD card wears),
 * for LiftLab to take down as a zip and to fly again (js/flight-log.js; docs/flight-log.md).
 *
 * The memory is one roll: at most max_b bytes (LiftLab's card sets it, --log-mb at the start; 10 MB), in chunks taken
 * as they are needed and never from the last FLOG_KEEP_FREE of the computer's memory. Full, the oldest chunk goes: first
 * the oldest log, then the beginning of the one being written. The chunks are locked into memory when the service may
 * (the suite's unit: LimitMEMLOCK), so they don't reach a swap file either.
 *
 * A log starts and stops by the page (Record, Stop), and with auto_on by itself: from the ESP32's program running (its
 * outputs live) to FLOG_AFTER seconds after it stopped (what a crash looked like is in it). One begun by hand ends with
 * the run in it too.
 *
 * A log's bytes are records, each: TYPE (u8), FLAGS (u8), LENGTH (u16), TIME (u32: 0.1 ms since the log began), then
 * LENGTH bytes. TYPE: the link's and the tap's own (RT_TEL, RT_LOG, EVENT, REPORT, LAB_TEXT, LAB_PI_TEL, LAB_PI_LOG,
 * LAB_PI_WHY), and those below. FLAGS 1: floats packed against the last record of the same type (flog_floats): u8 how
 * many, two bits for each (0 the same, else 1 + how many low bytes of the XOR follow: 2, 3 or 4), those bytes. Every
 * chunk begins with whole ones, so a log whose beginning has gone still reads.
 *
 * Datagrams on the lab port (lab_tap.h), little-endian:
 *   to the Pi
 *     'l' 0 0 0                               how it is: answered with the status
 *     'l' 1 FLAGS 0 MAX W HZ                  settings: FLAGS 1 a log for each run by itself; u32 MAX bytes; u16 W the
 *                                             pictures' width [px] (0: none), u16 HZ how many a second
 *     'l' 2 0 0 / 'l' 3 0 0                   start / stop a log
 *     'l' 4 0 0 ID                            forget this log (u32; 0: all that are finished)
 *     'l' 5 COUNT KIND ID OFF                 COUNT pieces from OFF of log ID (KIND 0), of the note ID (KIND 1)
 *     'l' 6 0 0 ID TOTAL OFF DATA             a piece (FLOG_NOTE_PIECE) of the note: what LiftLab knows of the program
 *                                             that runs (deflated JSON), so that a log explains itself; not read here.
 *                                             Every log keeps the note it was flown with
 *   from the Pi
 *     'l' 0 VER N, then u32s (f32 where said): FLAGS (1 writing, 2 auto, 4 begun by hand, 8 locked into memory, 16 the
 *       computer is short of memory, 32 the camera program answers), MAX, USED, W | HZ << 16, f32 bytes a second, KB of
 *       memory free, the note it has, the note coming, its pieces here (2 × u32 bits), 0; then N logs, oldest first:
 *       ID, FIRST, END (its bytes are FIRST to END), f32 seconds since it began, f32 its length [s], FLAGS (1 auto,
 *       2 being written), its note
 *     'L' KIND LEN(u16) ID OFF DATA           a piece; KIND 2: nothing there (any more): it begins at OFF now
 *
 * Include after lab_tap.h. runner/pi/test_flight_log.c checks it. */
#ifndef PI_FLIGHT_LOG_H
#define PI_FLIGHT_LOG_H
#include <netinet/in.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/socket.h>

#define FLOG_CHUNK 65536                /* [bytes] */
#define FLOG_MAX_MB 200
#define FLOG_DEFAULT_MB 10
#define FLOG_CHUNKS (FLOG_MAX_MB * 16)
#define FLOG_LOGS 40                    /* logs at most (the status is one datagram) */
#define FLOG_NOTES 4
#define FLOG_NOTE_MAX 65536
#define FLOG_NOTE_PIECE 1024
#define FLOG_PIECE 1280                 /* [bytes] of a log in a datagram */
#define FLOG_PER_PASS 4                 /* pieces sent in one pass of the loop (2 ms) at most */
#define FLOG_KEEP_FREE (48 * 1024)      /* [KB] memory the log leaves the computer */
#define FLOG_AFTER 3.0                  /* [s] */
#define FLOG_FLOATS 192                 /* floats in a packed record at most */
#define FLOG_KINDS 3                    /* the packed types */
/* record types of its own */
#define FLOG_KNOBS 0xB2                 /* packed floats: every knob as it went to the ESP32 */
#define FLOG_FLOW 0xB3                  /* 14 f32: the camera's reading: its age when it came [s], dt, rate x y (the camera's axes), quality,
                                         * rate x y (the drone's: forward, left), texture, residual, brightness, exposure [ms], gain, ms it took, rad/px */
#define FLOG_RANGE 0xB4                 /* 2 f32: the rangefinder's reading [m] (−1: out of reach), how long it took [s] */
#define FLOG_PIC 0xB5                   /* u16 w, u16 h, u32 frame, f32 exposure [ms], f32 gain, f32 how much brightened, then w × h grey bytes */
#define FLOG_CTL 0xB6                   /* u32s: a command to the ESP32's runtime (RT_CTL_) */
#define FLOG_SET 0xB7                   /* text: a settings line to the ESP32 */
#define FLOG_PIC_CAM 0xB9               /* u32 camera (1 to 15: dfb_flow --camera), then as FLOG_PIC */
#define FLOG_MOUNT 0xB8                 /* 4 f32: the flow camera is mounted (1), its place [m] */

typedef struct { uint8_t *d; uint32_t log, base, n; } flog_chunk;
typedef struct { uint32_t id, first, end, flags, note; double t0, t1; } flog_log;
typedef struct { uint32_t id, n; uint8_t *d; } flog_note;
typedef struct { uint32_t id, off; int left, kind; struct sockaddr_in to; } flog_get;

typedef struct {
  flog_chunk ch[FLOG_CHUNKS]; int at, k;            /* the roll: k chunks from at on, oldest first */
  flog_log log[FLOG_LOGS]; int n; uint32_t ids;     /* oldest first; on: the last one is being written */
  int on, by_hand, auto_on, was_run; double run_t;
  uint32_t max_b; int locked, lock_fail, scarce; uint32_t free_kb; double free_t;
  int pic_w, pic_hz; double cam_t;
  uint32_t prev[FLOG_KINDS][FLOG_FLOATS]; int prev_n[FLOG_KINDS];
  flog_note note[FLOG_NOTES]; uint32_t note_id;
  uint8_t in[FLOG_NOTE_MAX]; uint32_t in_id, in_total, in_got[2];
  flog_get q[8]; int qn;
  uint64_t wrote; uint64_t rate_b; double rate_t; float rate;
  uint32_t (*mem_free)(void);                       /* (a test's) */
} flog;

static uint32_t flog_mem_free(void) {               /* [KB] what Linux would give without swapping */
  FILE *f = fopen("/proc/meminfo", "r"); if (!f) return 0xFFFFFFFFu;
  char l[96]; unsigned v = 0xFFFFFFFFu; while (fgets(l, sizeof l, f)) if (sscanf(l, "MemAvailable: %u", &v) == 1) break;
  fclose(f); return v;
}
static void flog_init(flog *F, int mb) {
  memset(F, 0, sizeof *F); F->auto_on = 1; F->mem_free = flog_mem_free; F->pic_hz = 5;
  F->max_b = (uint32_t)(mb < 0 ? 0 : mb > FLOG_MAX_MB ? FLOG_MAX_MB : mb) << 20;
  if (!mb) F->auto_on = 0;
}
static flog_chunk *flog_c(flog *F, int i) { return &F->ch[(F->at + i) % FLOG_CHUNKS]; }
static flog_log *flog_find(flog *F, uint32_t id) { for (int i = 0; i < F->n; i++) if (F->log[i].id == id) return &F->log[i]; return 0; }
static flog_note *flog_note_of(flog *F, uint32_t id) { for (int i = 0; id && i < FLOG_NOTES; i++) if (F->note[i].id == id && F->note[i].d) return &F->note[i]; return 0; }
static void flog_notes_tidy(flog *F) {              /* the notes no log was flown with, but the latest */
  for (int i = 0; i < FLOG_NOTES; i++) {
    if (!F->note[i].d || F->note[i].id == F->note_id) continue;
    int used = 0; for (int k = 0; k < F->n; k++) used |= F->log[k].note == F->note[i].id;
    if (!used) { free(F->note[i].d); F->note[i].d = 0; F->note[i].id = 0; }
  }
}
static void flog_gone(flog *F, int i) {             /* a log out of the list (its chunks have gone) */
  memmove(&F->log[i], &F->log[i + 1], (size_t)(F->n - i - 1) * sizeof F->log[0]); F->n--; flog_notes_tidy(F);
}
/* The oldest chunk out of the roll: its memory (to fill again) or 0. */
static uint8_t *flog_oldest(flog *F) {
  if (!F->k) return 0;
  flog_chunk c = *flog_c(F, 0); F->at = (F->at + 1) % FLOG_CHUNKS; F->k--;
  for (int i = 0; i < F->n; i++) if (F->log[i].id == c.log) {
    F->log[i].first = c.base + c.n;
    if (F->log[i].first == F->log[i].end && !(F->on && i == F->n - 1)) flog_gone(F, i);
    break;
  }
  return c.d;
}
static void flog_free(uint8_t *d) { if (d) munmap(d, FLOG_CHUNK); }
static void flog_forget(flog *F, uint32_t id) {
  int k = 0, n = F->k;
  for (int i = 0; i < n; i++) { flog_chunk c = *flog_c(F, i); if (c.log == id) flog_free(c.d); else *flog_c(F, k++) = c; }
  F->k = k;
  for (int i = 0; i < F->n; i++) if (F->log[i].id == id) { flog_gone(F, i); break; }
}
/* Room for one more chunk: 1 when there is some. */
static int flog_grow(flog *F, double t) {
  const uint32_t most = F->max_b / FLOG_CHUNK; uint8_t *d = 0;
  if (!most) return 0;
  while (F->k > (int)most) flog_free(flog_oldest(F));
  if (t - F->free_t > 1 || !F->free_kb) { F->free_kb = F->mem_free(); F->free_t = t; }
  F->scarce = F->free_kb < FLOG_KEEP_FREE;
  if (F->k < (int)most && !F->scarce) {
    d = mmap(0, FLOG_CHUNK, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANON, -1, 0);
    if (d == MAP_FAILED) d = 0;
    else if (mlock(d, FLOG_CHUNK)) F->lock_fail = 1; else F->locked = 1;
  }
  if (!d) d = flog_oldest(F);
  if (!d) return 0;
  flog_log *l = &F->log[F->n - 1]; flog_chunk *c = flog_c(F, F->k++);
  c->d = d; c->log = l->id; c->base = l->end; c->n = 0;
  memset(F->prev_n, 0, sizeof F->prev_n);           /* (whole records again) */
  return 1;
}
static void flog_stop(flog *F) {                    /* (its length: to its last record) */
  if (!F->on) return;
  F->on = F->by_hand = 0;
  if (F->log[F->n - 1].end == F->log[F->n - 1].first) flog_forget(F, F->log[F->n - 1].id);
}
static void flog_start(flog *F, double t, int by_hand) {
  if (F->on) { F->by_hand |= by_hand; return; }
  if (!F->max_b) return;
  if (F->n == FLOG_LOGS) {                          /* too many: the oldest short one (a motor test), else the oldest */
    int i = 0; for (int k = 0; k < F->n; k++) if (F->log[k].t1 - F->log[k].t0 < 10) { i = k; break; }
    flog_forget(F, F->log[i].id);
  }
  flog_log *l = &F->log[F->n++]; memset(l, 0, sizeof *l);
  l->id = ++F->ids; l->t0 = l->t1 = t; l->flags = by_hand ? 0 : 1; l->note = F->note_id;
  F->on = 1; F->by_hand = by_hand; F->rate = 0; F->rate_t = t; F->rate_b = F->wrote;
  if (!flog_grow(F, t)) { F->on = F->by_hand = 0; flog_gone(F, F->n - 1); }
}
static uint8_t *flog_record(flog *F, int type, int flags, uint32_t n, double t) {
  if (!F->on || n > FLOG_CHUNK - 8) return 0;
  flog_chunk *c = flog_c(F, F->k - 1);
  if (c->n + 8 + n > FLOG_CHUNK) { if (!flog_grow(F, t)) { flog_stop(F); return 0; } c = flog_c(F, F->k - 1); }
  flog_log *l = &F->log[F->n - 1]; const double at = (t - l->t0) * 1e4; const uint32_t ti = at > 0 ? (uint32_t)at : 0;
  uint8_t *r = c->d + c->n; r[0] = (uint8_t)type; r[1] = (uint8_t)flags; r[2] = (uint8_t)n; r[3] = (uint8_t)(n >> 8); memcpy(r + 4, &ti, 4);
  c->n += 8 + n; l->end += 8 + n; if (t > l->t1) l->t1 = t; F->wrote += 8 + n;
  return r + 8;
}
static void flog_put(flog *F, int type, const void *p, uint32_t n, double t) { uint8_t *r = flog_record(F, type, 0, n, t); if (r) memcpy(r, p, n); }
/* Floats, packed against the last ones of this kind (0 … FLOG_KINDS − 1); exact. */
static void flog_floats(flog *F, int kind, int type, const void *p, int n, double t) {
  if (!F->on || n < 1) return;
  if (n > FLOG_FLOATS) n = FLOG_FLOATS;
  /* (a new chunk if a whole one wouldn't fit: then nothing is packed against what it doesn't hold) */
  if (flog_c(F, F->k - 1)->n + 8 + 1 + (uint32_t)n * 5 > FLOG_CHUNK && !flog_grow(F, t)) { flog_stop(F); return; }
  uint32_t v[FLOG_FLOATS]; memcpy(v, p, (size_t)n * 4);
  if (F->prev_n[kind] != n) flog_put(F, type, v, (uint32_t)n * 4, t);
  else {
    uint8_t b[1 + FLOG_FLOATS * 5]; const int m = 1 + (n + 3) / 4; int k = m; memset(b, 0, (size_t)m); b[0] = (uint8_t)n;
    for (int i = 0; i < n; i++) {
      const uint32_t x = v[i] ^ F->prev[kind][i]; if (!x) continue;
      const int c = x >> 24 ? 3 : x >> 16 ? 2 : 1; b[1 + i / 4] |= (uint8_t)(c << (2 * (i % 4)));
      for (int j = 0; j <= c; j++) b[k++] = (uint8_t)(x >> (8 * j));
    }
    uint8_t *r = flog_record(F, type, 1, (uint32_t)k, t); if (r) memcpy(r, b, (size_t)k);
  }
  memcpy(F->prev[kind], v, (size_t)n * 4); F->prev_n[kind] = n;
}
static void flog_drop_all(flog *F) { for (int i = F->n - 1 - F->on; i >= 0; i--) flog_forget(F, F->log[i].id); }

static void flog_status(flog *F, int fd, const struct sockaddr_in *to, double t) {
  uint8_t b[4 + 11 * 4 + FLOG_LOGS * 28] = { 'l', 0, 1, (uint8_t)F->n };
  if (t - F->free_t > 1) { F->free_kb = F->mem_free(); F->free_t = t; }
  uint32_t used = 0; for (int i = 0; i < F->n; i++) used += F->log[i].end - F->log[i].first;
  uint32_t v[11] = { (F->on ? 1u : 0) | (F->auto_on ? 2u : 0) | (F->by_hand ? 4u : 0) | (F->locked && !F->lock_fail ? 8u : 0) | (F->free_kb < FLOG_KEEP_FREE ? 16u : 0) | (t - F->cam_t < 2 && F->cam_t > 0 ? 32u : 0),
    F->max_b, used, (uint32_t)F->pic_w | (uint32_t)F->pic_hz << 16, 0, F->free_kb, F->note_id, F->in_id, F->in_got[0], F->in_got[1], 0 };
  memcpy(&v[4], &F->rate, 4); memcpy(b + 4, v, sizeof v);
  for (int i = 0; i < F->n; i++) {
    const flog_log *l = &F->log[i]; const int live = F->on && i == F->n - 1; const float ago = (float)(t - l->t0), len = (float)((live ? t : l->t1) - l->t0);
    uint32_t e[7] = { l->id, l->first, l->end, 0, 0, l->flags | (live ? 2u : 0), l->note }; memcpy(&e[3], &ago, 4); memcpy(&e[4], &len, 4);
    memcpy(b + 48 + i * 28, e, sizeof e);
  }
  sendto(fd, b, (size_t)(48 + F->n * 28), MSG_DONTWAIT, (const struct sockaddr *)to, sizeof *to);
}
static uint32_t flog_u32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }
/* A piece of the note; whole, it is the latest (the log being written takes it, if it had none). */
static void flog_note_piece(flog *F, uint32_t id, uint32_t total, uint32_t off, const uint8_t *d, uint32_t n) {
  if (!id || !total || total > FLOG_NOTE_MAX || off >= total || off % FLOG_NOTE_PIECE || n != (total - off < FLOG_NOTE_PIECE ? total - off : FLOG_NOTE_PIECE)) return;
  if (id == F->note_id) return;
  if (id != F->in_id || total != F->in_total) { F->in_id = id; F->in_total = total; F->in_got[0] = F->in_got[1] = 0; }
  const uint32_t k = off / FLOG_NOTE_PIECE, all = (total + FLOG_NOTE_PIECE - 1) / FLOG_NOTE_PIECE;
  memcpy(F->in + off, d, n); F->in_got[k / 32] |= 1u << (k % 32);
  for (uint32_t i = 0; i < all; i++) if (!(F->in_got[i / 32] >> (i % 32) & 1)) return;
  if (!flog_note_of(F, id)) {
    int s = -1; F->note_id = 0; flog_notes_tidy(F);
    for (int i = 0; i < FLOG_NOTES; i++) if (!F->note[i].d) { s = i; break; }
    if (s < 0) {                                    /* (each held by a log: the oldest log's goes; that log keeps its numbers) */
      const uint32_t old = F->log[0].note ? F->log[0].note : F->note[0].id; s = 0;
      for (int i = 0; i < FLOG_NOTES; i++) if (F->note[i].id == old) s = i;
      for (int i = 0; i < F->n; i++) if (F->log[i].note == F->note[s].id) F->log[i].note = 0;
      free(F->note[s].d); F->note[s].d = 0;
    }
    uint8_t *m = malloc(total); if (!m) return;
    memcpy(m, F->in, total); F->note[s] = (flog_note){ id, total, m };
  }
  F->note_id = id; F->in_id = 0; F->in_got[0] = F->in_got[1] = 0;
  if (F->on) F->log[F->n - 1].note = id;
  flog_notes_tidy(F);
}
/* A datagram 'l': 1 taken. */
static void flog_msg(flog *F, int fd, const struct sockaddr_in *from, const uint8_t *d, int n, double t) {
  switch (d[1]) {
    case 1: if (n >= 12) {
      uint32_t mb = flog_u32(d + 4); if (mb > (uint32_t)FLOG_MAX_MB << 20) mb = (uint32_t)FLOG_MAX_MB << 20;
      if (mb < 1u << 20) mb = 1u << 20;
      F->auto_on = d[2] & 1; F->max_b = mb; const int w = d[8] | d[9] << 8, hz = d[10] | d[11] << 8;
      F->pic_w = w > 320 ? 320 : w; F->pic_hz = hz < 1 ? 1 : hz > 30 ? 30 : hz;
      while (F->k > (int)(mb / FLOG_CHUNK)) flog_free(flog_oldest(F));
    } break;
    case 2: flog_start(F, t, 1); break;
    case 3: flog_stop(F); break;
    case 4: if (n >= 8) { const uint32_t id = flog_u32(d + 4); if (!id) flog_drop_all(F); else if (!(F->on && F->log[F->n - 1].id == id)) flog_forget(F, id); } break;
    case 5: if (n >= 12 && F->qn < (int)(sizeof F->q / sizeof F->q[0]) && d[2]) F->q[F->qn++] = (flog_get){ flog_u32(d + 4), flog_u32(d + 8), d[2] > 64 ? 64 : d[2], d[3] & 1, *from }; return;
    case 6: if (n >= 16) flog_note_piece(F, flog_u32(d + 4), flog_u32(d + 8), flog_u32(d + 12), d + 16, (uint32_t)n - 16); return;   /* (the status says what is here) */
  }
  flog_status(F, fd, from, t);
}
/* The pieces asked for, a few each pass. */
static void flog_serve(flog *F, int fd) {
  for (int sent = 0; F->qn && sent < FLOG_PER_PASS;) {
    flog_get *g = &F->q[0]; uint8_t b[12 + FLOG_PIECE] = { 'L', (uint8_t)g->kind }; uint32_t n = 0, off = g->off; int end = 0;
    if (g->kind) { const flog_note *o = flog_note_of(F, g->id); if (o && off < o->n) { n = o->n - off < FLOG_PIECE ? o->n - off : FLOG_PIECE; memcpy(b + 12, o->d + off, n); } else if (!o) b[1] = 2; else n = 0; end = o && off == o->n; }   /* (end: an empty piece says that was all) */
    else {
      const flog_log *l = flog_find(F, g->id);
      if (!l || off < l->first) { b[1] = 2; off = l ? l->first : 0xFFFFFFFFu; }
      else for (int i = 0; i < F->k && n < FLOG_PIECE; i++) {
        const flog_chunk *c = flog_c(F, i); if (c->log != g->id || off + n < c->base || off + n >= c->base + c->n) continue;
        uint32_t at = off + n - c->base, m = c->n - at; if (m > FLOG_PIECE - n) m = FLOG_PIECE - n;
        memcpy(b + 12 + n, c->d + at, m); n += m;
      }
    }
    if (n || end || b[1] == 2) {
      b[2] = (uint8_t)n; b[3] = (uint8_t)(n >> 8); memcpy(b + 4, &g->id, 4); memcpy(b + 8, &off, 4);
      if (sendto(fd, b, 12 + n, MSG_DONTWAIT, (struct sockaddr *)&g->to, sizeof g->to) < 0) return;   /* (the socket is full: again next pass) */
      sent++;
    }
    g->off += FLOG_PIECE;
    if (b[1] == 2 || n < FLOG_PIECE || --g->left <= 0) { F->qn--; memmove(&F->q[0], &F->q[1], (size_t)F->qn * sizeof F->q[0]); }
  }
}
/* Each pass: running, the ESP32's program runs, its outputs live (as its fresh telemetry says). */
static void flog_poll(flog *F, int fd, int running, double t) {
  if (running) { if (!F->was_run && F->auto_on) flog_start(F, t, 0); F->was_run = 1; F->run_t = t; }
  else if (F->was_run && t - F->run_t > FLOG_AFTER) { F->was_run = 0; if (F->on) flog_stop(F); }   /* (one begun by hand too: running on, it would roll the flight away) */
  if (F->on && F->log[F->n - 1].end > 0xF0000000u) { const int h = F->by_hand; flog_stop(F); flog_start(F, t, h); }   /* (offsets are 32 bits) */
  if (F->on && t - F->rate_t >= 2) { F->rate = (float)((double)(F->wrote - F->rate_b) / (t - F->rate_t)); F->rate_b = F->wrote; F->rate_t = t; }
  if (fd >= 0) flog_serve(F, fd);
}
#endif
