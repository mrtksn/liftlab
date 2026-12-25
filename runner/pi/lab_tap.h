/* The FC lab's tap: the runtime's telemetry out, and programs in, for the FC lab (fc-ide.html).
 *
 * The page can't send UDP, so runner/ground/wifi_bridge.py relays it (its /lab path): each datagram here is one
 * WebSocket message there, both ways. This listens on its own UDP port (14562, dfb_pi --lab-port N; 0: off), on every
 * interface, like the command port (14560): the drone's network is trusted (docs/fc-lab.md).
 *
 * Datagrams, little-endian, the first byte says what each is:
 *   to the Pi
 *     'h' 0 0 0                        hello: send me the stream for the next LAB_HOLD seconds (say it every second).
 *                                      The latest hello's sender gets it (one at a time). Answered with 'i'.
 *     'h' 1 HZ QUIET                   hello with telemetry preferences: cap runtime snapshots at HZ (0 = native rate),
 *                                      QUIET bit 0 omits program log records. Events, commands and traces bypass this.
 *                                      Bit 1: the page needs the sensors: the ESP32 doesn't sleep meanwhile.
 *     'w' 0 C 0                        a watcher (the Pi panel's control screen, liftlab): while a page listens, a copy of
 *                                      each batch goes to it too, for LAB_HOLD after its last 'w'; C & 1: the page's knob
 *                                      frames (f RT_IN) as well, as they came. A watcher's Stop (f RT_CTL panic or stop)
 *                                      goes to the ESP32 and leaves the controls with the page.
 *     'w' 1 0 0                        the controls to the sender (the control screen): it becomes the one listening, the
 *                                      page that had them watches (its hellos keep it so; its frames and programs aren't
 *                                      sent on, but its Stop is) until LAB_HOLD after the sender's last datagram, or
 *     'w' 2 0 0                        it gives them back (or leaves): the page's next hello has them again. Both say
 *                                      LAB_CONTROLS.
 *     'h' 2 HZ QUIET KEEP              the same, and which of the telemetry's values go to the page (the flight log keeps
 *                                      them all): KEEP 6 u32, for the ESP32's (RT_TEL) and then the Pi program's
 *                                      (LAB_PI_TEL): bits of s (RT_S_BASE of them), of the outputs, of what it shows,
 *                                      each bit k the k-th. A record with any of them left out goes as LAB_TEL_KEPT
 *                                      or LAB_PI_TEL_KEPT: its header (RT_T_S floats), the three masks as they apply
 *                                      to it, each as two u32s of 16 bits (low, high: words a link that rounds floats
 *                                      keeps as they are, dlink.c numeric), then the values kept, in their order.
 *     'p' 0 0 0 ID TOTAL OFF DATA      a piece of a program image (u32s; DATA: LAB_PIECE bytes at OFF, a multiple of it,
 *                                      the last piece fewer). ID: the sender's for this image (a new ID or TOTAL starts a
 *                                      new one; not its CRC: every image ends in its own CRC-32, so all of them have the
 *                                      same, the residue 0x2144DF1C). No answer.
 *     'g' 0 0 0 ID TOTAL               send it to the ESP32 if it's all here and its CRC-32 (rn_crc32) is right:
 *                                      answered 'm' with the pieces here (send the missing ones and 'g' again), or
 *                                      a text record saying it's going (or why not)
 *     'g' 1 0 0 ID TOTAL LAYOUT        the same, for this Pi's own program (pi_rt.h): it loads here; LAYOUT: its rate
 *                                      and the knobs it sets (pi_rt.h PI_RT_LAYOUT). Answered by a text record;
 *                                      asked again with the same ID, with the same one (the first can be lost).
 *     's' 0 0 0                        ask the ESP32 what it flies (RN_LINK_STATUS); its REPORTs come as records
 *     'f' TYPE 0 0 PAYLOAD             a frame to the ESP32 as it is: the runtime's RN_LINK_RT_IN (its knobs, 20 a second)
 *                                      and RN_LINK_RT_CTL, and RN_LINK_SETTING (docs/fc-runtime.md); at most LAB_FRAME_MAX bytes
 *     'z' OP 0 0 V                     the ESP32's light sleep (esp_sleep.h): ask, set, sleep, wake; answered with 'Z'
 *   from the Pi
 *     'i' VER 0 0 PIECE CAP BAUD FLAGS (u32s) this tap: its piece size, the largest image, the link's speed; flags
 *                                      1: programs can go (UART). 2: telemetry preferences supported, with HZ and
 *                                      QUIET in bytes 2 and 3 of the reply. 4: a Pi program can fly on without
 *                                      the page (pi_rt.h, the layout's cover). 8: with no limit to it, and a page that
 *                                      connects meanwhile hears the knobs it flies with (LAB_PI_KNOBS). 16: a knob
 *                                      frame of all 64 knobs goes through (49 before: 200 bytes). 32: it keeps flight
 *                                      logs (flight_log.h: the datagrams 'l' and 'L'). 64: it puts the ESP32 to sleep
 *                                      while no program runs ('z'; its state comes as 'Z', with each 'i' and as it
 *                                      changes). 128: it takes 'h' 2, the telemetry's values chosen. 256: it sends the
 *                                      camera's pictures live (cam_live.h: 'v' and 'V'). 512: it knows the person's own
 *                                      jobs ('j', both ways: jobs_tap.h, jobs/jobs_wire.h). 1024: their program runs here.
 *     'm' 0 0 0 ID TOTAL BITS          the pieces of that image here, bit k of byte k/8: piece k
 *     'b' N 0 0 RECORDS                N records, each TYPE (u8), 0, LENGTH (u16), MS (u32: this computer's clock in ms,
 *                                      it wraps), the payload, zeros to a multiple of 4. TYPE: the ESP32's frames as
 *                                      they come (rn_link.h: POWER, EVENT, REPORT, TELEM),
 *                                      the runtime's (RT_TEL, RT_LOG, and RT_TRACE in pieces: u32 trace, u16 piece, u16
 *                                      pieces, then up to LAB_TRACE_PIECE of it),
 *                                      LAB_TEXT: this tap's own words, LAB_PI: the Pi's own sensors (below).
 *                                      Batched, at most LAB_BATCH_S late.
 * A program (up to the ESP32's 40 KB) goes out as one frame while the loop carries on (serial_tx.h tx_send_big): its
 * bytes keep coming, so the ESP32's program flies on meanwhile (fc/esp32/main/flight.c), and then loads it as
 * a program from the Pi would: checks, self-tests, a second in the background, the blend, the swap. Its EVENTs say how that went.
 *
 * Include after serial_tx.h (send_frame, tx_send_big, now_s).
 */
#ifndef PI_LAB_TAP_H
#define PI_LAB_TAP_H
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>
#include "rn_link.h"

#define LAB_PORT 14562
#define LAB_PIECE 1024                  /* [bytes] a program piece */
#define LAB_IMG_MAX (256 * 1024)        /* [bytes] the largest program: the Pi's (js/rt-program.js RT_PI_IMG_MAX), room for
                                         * its most code (pi_rt.h PI_RT_CODE, ~4.5 bytes a word) with its self-test; an
                                         * ESP32 checks its own against what it takes (flight.c RT_SIZES: 40 KB on an S3).
                                         * The page reads it from 'i' (v[1]) and sends nothing bigger: 128 KB (and 16384 words) before 2026-12-16, 64 KB before 2026-12-10 */
#define LAB_FRAME_MAX 260               /* [bytes] an 'f' payload at most: u32 and the 64 knobs a panel may have (rt_core.h RT_KNOB_MAX) */
#define LAB_DGRAM 1400                  /* [bytes] a datagram at most (one Wi-Fi frame) */
#define LAB_HOLD 3.0                    /* [s] the stream goes on this long after a hello */
#define LAB_WAIT 16                     /* datagrams that wait for the ESP32 to wake (esp_sleep.h): a Run, a 'g', a setting or two */
#define LAB_BATCH_S 0.02                /* [s] records wait this long at most */
#define LAB_TEXT 0                      /* a record of this tap's own words */
#define LAB_PI_TEL 0xA4
#define LAB_PI_LOG 0xA5
#define LAB_TEL_KEPT 0xA8               /* RT_TEL with values left out ('h' 2) */
#define LAB_PI_TEL_KEPT 0xA9            /* LAB_PI_TEL with values left out */
#define LAB_CONTROLS 0xAA               /* u32: 1 the Pi's control screen has the controls ('w' 1), 0 it gave them back */
#define LAB_TRACE_PIECE 1200            /* [bytes] a runtime trace goes to the page in pieces of this */
/* LAB_PI: the Pi's own sensors, 50 times a second while a page listens
 * (dfb_pi.c), LAB_PI_N little-endian floats:
 *   0 a rangefinder is set (--range), 1 its latest [m] (> 0; −1 out of reach; 0 not answering), 2 that reading's age [s]
 *   3 flow readings have come (dfb_flow), 4–5 the latest flow x, y [rad/s], 6 its quality 0–1, 7 its age [s],
 *     8 texture, 9 fit residual, 10 mean brightness, 11 exposure [ms], 12 gain (as dfb_flow reports them) */
#define LAB_PI 0xA0
#define LAB_PI_N 13
typedef struct {
  int fd;                               /* the socket, or -1: off */
  uint32_t baud; int uart;              /* the link to the ESP32: its speed; 1 a UART (programs can go) */
  struct sockaddr_in to; double to_t;   /* who listens, and its last hello */
  struct sockaddr_in watch; double watch_t, now;   /* a watcher ('w'), its last word; the time of the latest record */
  int watch_knobs;                      /* the watcher wants the page's knob frames */
  struct sockaddr_in lock; double lock_t, told_t;    /* who took the controls ('w' 1), its last datagram; the page last told */
  unsigned telemetry_hz, quiet_logs;
  int keep_on; uint32_t keep[2][3];     /* 'h' 2: the values that go, of the ESP32's and the Pi program's telemetry (s, outputs, show) */
  double fc_tel_next, pi_tel_next;
  uint8_t out[LAB_DGRAM]; int out_n, out_k; double out_t;   /* the batch being filled: bytes, records, its first's time */
  uint32_t id, total;                   /* the image coming: the sender's ID for it, its size */
  uint8_t got[LAB_IMG_MAX / LAB_PIECE + 1];
  uint32_t pi_id, pi_total; char pi_said[200];              /* the last Pi program asked for, and what came of it */
  uint8_t img[LAB_IMG_MAX];
  uint8_t frame[LAB_IMG_MAX + 16];      /* the frame going out (tx_big points here while it does) */
  int sending; double sent_t;           /* it is going; when it started */
  unsigned dropped_at;                  /* tx_dropped when it started */
  struct { uint8_t d[LAB_DGRAM + 64]; ssize_t n; struct sockaddr_in from; } wait[LAB_WAIT]; int wait_n;   /* for the ESP32 to wake */
} lab_tap;

/* The Pi's own program (pi_rt.h), when dfb_pi runs one: its image, the IDE's knobs (1: it sent them on itself), commands. */
static int (*lab_pi_load)(const uint8_t *img, uint32_t n, const uint8_t *lay, uint32_t ln, char *why, int wn);
static int (*lab_pi_knobs)(int link, const uint8_t *p, uint32_t n, uint64_t src, double t);   /* src: whose they are (the sender's address and port: another for every connection of a page) */
static int (*lab_pi_ctl)(const uint8_t *p, uint32_t n);   /* 1: for the Pi alone */
static void (*lab_pi_unload)(void);
/* The flight log (flight_log.h), when dfb_pi keeps one: each record made here (whether or not a page listens), and its datagrams. */
static void (*lab_log)(int type, const void *p, uint32_t n, double t);
static void (*lab_cam_msg)(const struct sockaddr_in *from, const uint8_t *d, int n, double t);   /* the camera's pictures live (cam_live.h) */
static void (*lab_log_msg)(int fd, const struct sockaddr_in *from, const uint8_t *d, int n, double t);

/* The ESP32's light sleep (esp_sleep.h), when dfb_pi switches it: whether a datagram has to wait for it to wake (d, fresh:
 * from a page that wasn't there before), whether it sleeps now, a 'z', its state as a 'Z' and how often that changed. */
static int (*lab_waits)(const uint8_t *d, uint32_t n, int fresh, double t);
static int (*lab_asleep)(void);
static void (*lab_sleep_ask)(const uint8_t *d, uint32_t n, double t);
static uint32_t (*lab_sleep_state)(uint8_t *d, double t);
static unsigned (*lab_sleep_changes)(void);

/* The person's own jobs (jobs_tap.h): a message of theirs, and their flags in 'i'. */
static void (*lab_jobs_msg)(int fd, const struct sockaddr_in *from, const uint8_t *d, int n, double t);
static unsigned (*lab_jobs_flags)(void);

static int lab_open(lab_tap *T, int port, uint32_t baud, int uart) {
  memset(T, 0, sizeof *T); T->fd = -1; T->baud = baud; T->uart = uart; T->to_t = -1e9;
  if (port <= 0) return 0;
  int fd = socket(AF_INET, SOCK_DGRAM, 0);
  struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons((uint16_t)port), .sin_addr.s_addr = htonl(INADDR_ANY) };
  if (fd < 0 || bind(fd, (struct sockaddr *)&a, sizeof a)) { perror("lab port"); if (fd >= 0) close(fd); return -1; }
  fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
  T->fd = fd; return 0;
}
static int lab_listening(const lab_tap *T, double t) { return T->fd >= 0 && t - T->to_t < LAB_HOLD; }
static int lab_same(const struct sockaddr_in *a, const struct sockaddr_in *b) { return a->sin_port == b->sin_port && a->sin_addr.s_addr == b->sin_addr.s_addr; }
static int lab_locked(const lab_tap *T, double t) { return T->lock_t > 0 && t - T->lock_t < LAB_HOLD; }
static int lab_watching(const lab_tap *T, double t) { return T->watch_t > 0 && t - T->watch_t < LAB_HOLD && !lab_same(&T->watch, &T->to); }

static void lab_flush(lab_tap *T) {
  if (T->out_k && T->fd >= 0) {
    T->out[1] = (uint8_t)T->out_k; sendto(T->fd, T->out, (size_t)T->out_n, MSG_DONTWAIT, (struct sockaddr *)&T->to, sizeof T->to);
    if (lab_watching(T, T->now))
      sendto(T->fd, T->out, (size_t)T->out_n, MSG_DONTWAIT, (struct sockaddr *)&T->watch, sizeof T->watch);
  }
  T->out_n = T->out_k = 0;
}
/* One record into the batch (sent when full, LAB_BATCH_S old, or now). */
static void lab_record(lab_tap *T, int type, const void *p, uint32_t n, double t, int now) {
  if (lab_log) lab_log(type, p, n, t);
  T->now = t;
  if (!lab_listening(T, t)) return;
  if (T->quiet_logs && (type == RN_LINK_RT_LOG || type == LAB_PI_LOG)) return;
  if (T->telemetry_hz && (type == RN_LINK_RT_TEL || type == LAB_PI_TEL)) {
    double *next = type == RN_LINK_RT_TEL ? &T->fc_tel_next : &T->pi_tel_next;
    if (t + 1e-6 < *next) return;
    *next = t + 1.0 / T->telemetry_hz;
  }
  float kept[RT_T_S + 6 + RT_TEL_MAX];
  if (T->keep_on && (type == RN_LINK_RT_TEL || type == LAB_PI_TEL) && n >= RT_T_S * 4 && n <= RT_TEL_MAX * 4) {
    const uint32_t *K = T->keep[type == LAB_PI_TEL]; float f[RT_TEL_MAX]; memcpy(f, p, n);
    const int nf = (int)(n / 4), no = (int)f[RT_T_NOUT], ns = (int)f[RT_T_NSHOW];
    if (no >= 0 && no <= 32 && ns >= 0 && ns <= 32 && RT_T_S + RT_S_BASE + no + ns <= nf) {
      const int len[3] = { RT_S_BASE, no, ns }; uint32_t m[3]; int all = 1;
      for (int g = 0; g < 3; g++) { const uint32_t full = len[g] >= 32 ? 0xFFFFFFFFu : (1u << len[g]) - 1u; m[g] = K[g] & full; all &= m[g] == full; }
      if (!all) {
        int k = 0, at = RT_T_S;
        for (; k < RT_T_S; k++) kept[k] = f[k];
        for (int g = 0; g < 3; g++) { const uint32_t h[2] = { m[g] & 0xFFFFu, m[g] >> 16 }; memcpy(kept + k, h, sizeof h); k += 2; }
        for (int g = 0; g < 3; g++) for (int i = 0; i < len[g]; i++, at++) if (m[g] >> i & 1u) kept[k++] = f[at];
        p = kept; n = (uint32_t)k * 4; type = type == LAB_PI_TEL ? LAB_PI_TEL_KEPT : LAB_TEL_KEPT;
      }
    }
  }
  uint32_t padded = (n + 3) & ~3u;
  if (8 + padded + 4 > LAB_DGRAM) return;                    /* (never: the largest is TUNE_LTEL, under 1 KB) */
  if (T->out_n + 8 + (int)padded > LAB_DGRAM || T->out_k == 255) lab_flush(T);
  if (!T->out_n) { T->out[0] = 'b'; T->out[1] = T->out[2] = T->out[3] = 0; T->out_n = 4; T->out_t = t; }
  uint8_t *r = T->out + T->out_n; uint32_t ms = (uint32_t)(long long)(t * 1000);
  r[0] = (uint8_t)type; r[1] = 0; r[2] = (uint8_t)n; r[3] = (uint8_t)(n >> 8); memcpy(r + 4, &ms, 4);
  memcpy(r + 8, p, n); memset(r + 8 + n, 0, padded - n);
  T->out_n += 8 + (int)padded; T->out_k++;
  if (now) lab_flush(T);
}
/* This tap's own words: to the page, and to the log. */
static void lab_say(lab_tap *T, double t, const char *fmt, ...) {
  char s[200]; va_list ap; va_start(ap, fmt); vsnprintf(s, sizeof s, fmt, ap); va_end(ap);
  printf("lab: %s\n", s); fflush(stdout);
  lab_record(T, LAB_TEXT, s, (uint32_t)strlen(s), t, 1);
}
/* A frame from the ESP32. */
static void lab_from_esp(lab_tap *T, int type, const uint8_t *p, uint32_t n, double t) {
  if (type <= 0 || !lab_listening(T, t)) return;
  if (type == RN_LINK_TELEM || type == RN_LINK_POWER || type == RN_LINK_EVENT || type == RN_LINK_REPORT || type == RN_LINK_RT_TEL || type == RN_LINK_RT_LOG)
    lab_record(T, type, p, n, t, type == RN_LINK_EVENT || type == RN_LINK_REPORT);
  else if (type == RN_LINK_RT_TRACE) {                       /* (up to 8 KB: in pieces, each u32 trace, u16 piece, u16 pieces) */
    static uint32_t seq; seq++;
    const uint32_t pieces = (n + LAB_TRACE_PIECE - 1) / LAB_TRACE_PIECE;
    for (uint32_t k = 0; k < pieces; k++) {
      uint8_t r[8 + LAB_TRACE_PIECE]; const uint32_t at = k * LAB_TRACE_PIECE, len = n - at < LAB_TRACE_PIECE ? n - at : LAB_TRACE_PIECE;
      uint16_t k16 = (uint16_t)k, n16 = (uint16_t)pieces; memcpy(r, &seq, 4); memcpy(r + 4, &k16, 2); memcpy(r + 6, &n16, 2); memcpy(r + 8, p + at, len);
      lab_record(T, type, r, 8 + len, t, 1);
    }
  }
}
static void lab_missing(lab_tap *T, const struct sockaddr_in *from) {
  uint8_t m[12 + sizeof T->got] = { 'm' }; memcpy(m + 4, &T->id, 4); memcpy(m + 8, &T->total, 4);
  uint32_t pieces = (T->total + LAB_PIECE - 1) / LAB_PIECE; memcpy(m + 12, T->got, (pieces + 7) / 8);
  sendto(T->fd, m, 12 + (pieces + 7) / 8, MSG_DONTWAIT, (const struct sockaddr *)from, sizeof *from);
}
static void lab_sleep_tell(lab_tap *T, const struct sockaddr_in *to, double t) {
  uint8_t d[256]; const uint32_t n = lab_sleep_state(d, t);
  sendto(T->fd, d, n, MSG_DONTWAIT, (const struct sockaddr *)to, sizeof *to);
}
/* One datagram from a page. */
static void lab_datagram(lab_tap *T, int link, const uint8_t *d, ssize_t n, const struct sockaddr_in *from, double t) {
  if (d[0] == 'w') {
    if (d[1] == 1) {                                          /* the controls to the screen: the page watches */
      if (lab_locked(T, t) && !lab_same(&T->lock, from)) return;
      if (!lab_locked(T, t)) {
        if (lab_listening(T, t) && !lab_same(&T->to, from)) { T->watch = T->to; T->watch_t = t; T->watch_knobs = 0; }
        T->to = *from; T->to_t = t;
        const uint32_t one = 1; lab_record(T, LAB_CONTROLS, &one, 4, t, 1);
        lab_say(T, t, "the Pi's control screen has the controls");
      }
      T->lock = *from; T->lock_t = t; return;
    }
    if (d[1] == 2) {
      if (lab_locked(T, t) && lab_same(&T->lock, from)) {
        T->lock_t = 0; const uint32_t zero = 0; lab_record(T, LAB_CONTROLS, &zero, 4, t, 1);
        lab_say(T, t, "the Pi's control screen gave the controls back");
      }
      if (lab_same(&T->to, from)) T->to_t = 0;               /* (it left: nobody listens until the next hello) */
      return;
    }
    T->watch = *from; T->watch_t = t; T->watch_knobs = n >= 3 && (d[2] & 1); return;
  }
  if (lab_locked(T, t)) {                                     /* the screen has the controls */
    if (lab_same(&T->lock, from)) T->lock_t = t;
    else if (d[0] == 'h') {                                   /* the page watches (its 'i' below); one that came now is told */
      const int told = lab_watching(T, t) && lab_same(&T->watch, from);
      T->watch = *from; T->watch_t = t; T->watch_knobs = 0;
      if (!told) { const uint32_t one = 1; lab_record(T, LAB_CONTROLS, &one, 4, t, 1); }
    }
    else if (d[0] == 'g' || d[0] == 'p' || (d[0] == 'f' && !(d[1] == RN_LINK_RT_CTL && n >= 8 && (d[4] == RT_CTL_PANIC || d[4] == RT_CTL_STOP)))) {
      if (t - T->told_t > 3) { T->told_t = t; lab_say(T, t, "the Pi's control screen has the controls: the page's aren't sent"); }
      return;
    }
  }
  if (d[0] == 'h') {
    if (lab_locked(T, t) && !lab_same(&T->lock, from)) {
      uint8_t r[20] = { 'i', 1, (uint8_t)T->telemetry_hz, (uint8_t)T->quiet_logs };
      uint32_t v[4] = { LAB_PIECE, LAB_IMG_MAX, T->baud, 2u | 4u | 8u | 16u | 128u | (lab_log_msg ? 32u : 0u) | (lab_sleep_state ? 64u : 0u) | (lab_cam_msg ? 256u : 0u) | (lab_jobs_flags ? lab_jobs_flags() : 0u) | (T->uart ? 1u : 0u) };
      memcpy(r + 4, v, sizeof v); sendto(T->fd, r, sizeof r, MSG_DONTWAIT, (struct sockaddr *)from, sizeof *from);
      return;
    }
    int fresh = !lab_listening(T, t) || T->to.sin_addr.s_addr != from->sin_addr.s_addr || T->to.sin_port != from->sin_port;
    unsigned hz = d[1] == 1 && (!d[2] || d[2] <= 200) ? d[2] : 0;
    unsigned quiet = d[1] == 1 || d[1] == 2 ? d[3] & 1u : 0;
    if (d[1] == 2 && n >= 4 + 24 && (!d[2] || d[2] <= 200)) hz = d[2];
    uint32_t keep[2][3]; const int keep_on = d[1] == 2 && n >= 4 + 24;
    if (keep_on) memcpy(keep, d + 4, sizeof keep); else memset(keep, 0xFF, sizeof keep);
    if (fresh || hz != T->telemetry_hz || quiet != T->quiet_logs || keep_on != T->keep_on || memcmp(keep, T->keep, sizeof keep)) {
      lab_flush(T);
      T->telemetry_hz = hz; T->quiet_logs = quiet; T->keep_on = keep_on; memcpy(T->keep, keep, sizeof keep);
      T->fc_tel_next = T->pi_tel_next = 0;
    }
    T->to = *from; T->to_t = t;
    if (T->lock_t > 0 && !lab_locked(T, t)) {                 /* the screen went quiet with the controls: the page's again */
      T->lock_t = 0; const uint32_t zero = 0; lab_record(T, LAB_CONTROLS, &zero, 4, t, 1);
      lab_say(T, t, "the Pi's control screen went quiet: the controls are the page's again");
    }
    uint8_t r[20] = { 'i', 1, (uint8_t)hz, (uint8_t)quiet };
    uint32_t v[4] = { LAB_PIECE, LAB_IMG_MAX, T->baud, 2u | 4u | 8u | 16u | 128u | (lab_log_msg ? 32u : 0u) | (lab_sleep_state ? 64u : 0u) | (lab_cam_msg ? 256u : 0u) | (lab_jobs_flags ? lab_jobs_flags() : 0u) | (T->uart ? 1u : 0u) };
    memcpy(r + 4, v, sizeof v);
    sendto(T->fd, r, sizeof r, MSG_DONTWAIT, (struct sockaddr *)from, sizeof *from);
    if (lab_sleep_state) lab_sleep_tell(T, from, t);
    if (fresh) lab_say(T, t, "%s:%d listens", inet_ntoa(from->sin_addr), ntohs(from->sin_port));
  } else if ((d[0] == 'p' && n >= 16) || (d[0] == 'g' && n >= 12)) {
    uint32_t id, total; memcpy(&id, d + 4, 4); memcpy(&total, d + 8, 4);
    if (d[0] == 'g' && d[1] == 1 && !total) {                 /* no Pi program (a project without pi) */
      T->to = *from; T->to_t = t;
      if (lab_pi_unload) lab_pi_unload();
      T->pi_total = 0;
      lab_say(T, t, "pi program: none (the controls go to the ESP32 as the page sends them)");
      return;
    }
    if (!total || total > LAB_IMG_MAX) { if (d[0] == 'g') { T->to = *from; T->to_t = t; lab_say(T, t, "program: %u bytes is more than this Pi takes (%d)", (unsigned)total, LAB_IMG_MAX); } return; }
    if (d[0] == 'g' && d[1] == 1 && T->pi_total == total && T->pi_id == id) {   /* asked again: it didn't hear */
      T->to = *from; T->to_t = t; lab_say(T, t, "%s", T->pi_said); return;
    }
    if (total != T->total || id != T->id) { T->total = total; T->id = id; memset(T->got, 0, sizeof T->got); }
    uint32_t pieces = (total + LAB_PIECE - 1) / LAB_PIECE;
    if (d[0] == 'p') {
      uint32_t off; memcpy(&off, d + 12, 4); uint32_t len = (uint32_t)n - 16, k2 = off / LAB_PIECE;
      uint32_t want = off + LAB_PIECE <= total ? LAB_PIECE : total - off;
      if (off % LAB_PIECE || off >= total || len != want) return;   /* (not a piece of it) */
      memcpy(T->img + off, d + 16, len); T->got[k2 / 8] |= (uint8_t)(1u << (k2 % 8));
      return;
    }
    int all = 1; for (uint32_t k2 = 0; k2 < pieces; k2++) if (!(T->got[k2 / 8] >> (k2 % 8) & 1)) all = 0;
    if (!all) { lab_missing(T, from); return; }
    T->to = *from; T->to_t = t;
    if (total < 8 || rn_crc32(T->img, total - 4) != (uint32_t)(T->img[total - 4] | T->img[total - 3] << 8 | T->img[total - 2] << 16 | (uint32_t)T->img[total - 1] << 24)) { memset(T->got, 0, sizeof T->got); lab_say(T, t, "program: its CRC isn't right; send it again"); return; }
    if (d[1] == 1) {                                          /* this Pi's own program */
      char why[120];
      if (!lab_pi_load) snprintf(T->pi_said, sizeof T->pi_said, "pi program: this Pi's software doesn't run one (an older version?)");
      else if (lab_pi_load(T->img, total, d + 12, (uint32_t)n - 12, why, sizeof why)) snprintf(T->pi_said, sizeof T->pi_said, "pi program: %s", why);
      else snprintf(T->pi_said, sizeof T->pi_said, "pi program: %u bytes loaded: %s", (unsigned)total, why);
      T->pi_id = id; T->pi_total = total;
      lab_say(T, t, "%s", T->pi_said);
      memset(T->got, 0, sizeof T->got); T->total = 0;
      return;
    }
    if (!T->uart) { lab_say(T, t, "program: the ESP32 takes programs by its UART"); return; }
    if (T->sending || tx_big) { lab_say(T, t, "program: one is still going to the ESP32"); return; }
    uint32_t fl2 = rn_link_frame(T->frame, sizeof T->frame, RN_LINK_PROGRAM, T->img, total);
    if (!fl2 || tx_send_big(link, T->frame, fl2)) { lab_say(T, t, "program: couldn't send it (the link to the ESP32 is down)"); return; }
    T->sending = 1; T->sent_t = t; T->dropped_at = tx_dropped;
    lab_say(T, t, "program: %u bytes (CRC %02x%02x%02x%02x) to the ESP32, about %.1f s at %u baud", (unsigned)total,
            T->img[total - 1], T->img[total - 2], T->img[total - 3], T->img[total - 4], fl2 * 10.0 / (T->baud ? T->baud : 921600), (unsigned)T->baud);
    memset(T->got, 0, sizeof T->got); T->total = 0;      /* (the same image again is a new send) */
  } else if (d[0] == 'l') {
    if (lab_log_msg) lab_log_msg(T->fd, from, d, (int)n, t);
  } else if (d[0] == 'v') {
    if (lab_cam_msg && (lab_same(&T->to, from) || (lab_watching(T, t) && lab_same(&T->watch, from)))) lab_cam_msg(from, d, (int)n, t);
  } else if (d[0] == 'j') {
    if (lab_jobs_msg) lab_jobs_msg(T->fd, from, d, (int)n, t);
  } else if (d[0] == 'z') {
    if (lab_sleep_ask) { lab_sleep_ask(d, (uint32_t)n, t); lab_sleep_tell(T, from, t); }
  } else if (d[0] == 's') {
    send_frame(link, RN_LINK_STATUS, "", 0);
  } else if (d[0] == 'f' && (d[1] == RN_LINK_RT_IN || d[1] == RN_LINK_RT_CTL || d[1] == RN_LINK_SETTING) && n - 4 <= LAB_FRAME_MAX) {
    const int stop = d[1] == RN_LINK_RT_CTL && n >= 8 && (d[4] == RT_CTL_PANIC || d[4] == RT_CTL_STOP);
    if (!stop || !lab_listening(T, t) || lab_same(&T->to, from)) { T->to = *from; T->to_t = t; }   /* (a watcher's Stop leaves the controls where they are) */
    if (d[1] == RN_LINK_RT_IN && T->watch_knobs && lab_watching(T, t) && !lab_same(&T->watch, from))
      sendto(T->fd, d, (size_t)n, MSG_DONTWAIT, (struct sockaddr *)&T->watch, sizeof T->watch);
    if (d[1] == RN_LINK_RT_IN && lab_pi_knobs && lab_pi_knobs(link, d + 4, (uint32_t)(n - 4), (uint64_t)from->sin_addr.s_addr << 16 | from->sin_port, t)) return;   /* (with the Pi's program's values in them) */
    if (d[1] == RN_LINK_RT_CTL && lab_pi_ctl && lab_pi_ctl(d + 4, (uint32_t)(n - 4))) return;
    send_frame(link, d[1], d + 4, (uint32_t)(n - 4));     /* the runtime's knobs and commands, and settings, as they come */
  }
}
/* Each pass: what came, and the batch when it's due. */
static void lab_poll(lab_tap *T, int link, double t) {
  if (T->fd < 0) return;
  if (T->sending && !tx_big) {
    T->sending = 0;
    unsigned d = tx_dropped - T->dropped_at;
    if (tx_failed) lab_say(T, t, "program: the link to the ESP32 stalled while it went");
    else lab_say(T, t, "program: all of it went in %.2f s%s; the ESP32 checks it now", t - T->sent_t, d ? " (frames dropped meanwhile: they come again)" : "");
  }
  if (!lab_waits || !lab_asleep()) {                          /* what waited for the ESP32 to wake, in its order */
    for (int i = 0; i < T->wait_n; i++) lab_datagram(T, link, T->wait[i].d, T->wait[i].n, &T->wait[i].from, t);
    T->wait_n = 0;
  }
  for (int k = 0; k < 64; k++) {
    static uint8_t d[LAB_DGRAM + 64]; struct sockaddr_in from; socklen_t fl = sizeof from;
    ssize_t n = recvfrom(T->fd, d, sizeof d, 0, (struct sockaddr *)&from, &fl);
    if (n < 4) { if (n < 0) break; continue; }
    if (lab_waits && lab_waits(d, (uint32_t)n, !lab_listening(T, t), t)) {
      if (T->wait_n < LAB_WAIT) { memcpy(T->wait[T->wait_n].d, d, (size_t)n); T->wait[T->wait_n].n = n; T->wait[T->wait_n++].from = from; }
      continue;
    }
    lab_datagram(T, link, d, n, &from, t);
  }
  if (lab_sleep_state && lab_listening(T, t)) {               /* the ESP32 sleeps or wakes: said at once */
    static unsigned seen; const unsigned c = lab_sleep_changes();
    if (c != seen) { seen = c; lab_sleep_tell(T, &T->to, t); }
  }
  if (T->out_k && t - T->out_t >= LAB_BATCH_S) lab_flush(T);
}

#endif
