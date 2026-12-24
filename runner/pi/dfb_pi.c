/*
 * LiftLab on the Raspberry Pi: the companion beside the ESP32, which runs the runtime (docs/fc-runtime.md).
 *
 * C knows nothing about flying here either. The ESP32 runs the project's tick(), the Pi runs the project's pi() (pi_rt.h),
 * both loaded from the IDE (fc-ide.html) through this program's lab port. This program is the plumbing between them:
 *   - the serial link to the ESP32 (rn_link.h, --link /dev/serial0 --baud 921600): its runtime's telemetry, logs and
 *     traces in, the IDE's programs, knobs and commands out (lab_tap.h: UDP port 14562, wifi_bridge.py's /lab).
 *     It is this program's alone while it runs: with another program on it (the motor bench panel), this waits. A UART
 *     that takes nothing for 40 ms: what waited is dropped (old commands are never sent late) and it goes on.
 *     No telemetry for --link-watch seconds (10) while the ESP32 isn't asleep: the port is closed and opened again,
 *     and the log says what came meanwhile (bytes, frames, damaged ones). A Pi booted 2026-12-12 heard nothing for
 *     13 minutes while the ESP32 sent at full rate; a new open heard it at once;
 *   - the Pi's own program (pi_rt.h), at its own rate, with this Pi's sensors: the downward camera's optical flow
 *     (dfb_flow's readings to the command port, flow_in.h) and a rangefinder on this Pi's I²C (--range, range_tof250.h).
 *     The camera's flow also goes to the ESP32's program as it is measured (RN_LINK_RT_FLOW, while it asks for it);
 *     the camera's mount comes from the design's navigation file (--nav drone.dnc: where it is, which way it looks);
 *   - text commands on UDP port 14560 (--port; the Pi suite's `liftlab send`, its probe, LiftLab's drone card) and
 *     on standard input:
 *       status                the ESP32's runtime, the Pi's program, the camera and the rangefinder, the power monitor
 *       power                 the ESP32's power monitor (pmon=): each channel's volts, amps, mAh
 *       sleep, sleep now, wake, autosleep on|off|SECONDS   the ESP32's light sleep while no program runs (esp_sleep.h)
 *       height                the rangefinder
 *       flow, flowcal ...     the camera's flow and its calibration against the gyro (flow_in.h)
 *       esp32 LINE            a settings line to the ESP32 (esp32 show, esp32 rate=1000, esp32 save, esp32 reboot):
 *                             its answer comes as a report (the log, and status: "the ESP32 said")
 *       readout               the ESP32's settings, whole, into esp32.txt here (LiftLab's Compare with the drone)
 *       file/fd/fget/wiring/restart   the design's files (design_line below)
 *   - Room Survey (survey/pi_drone_camera.py): each rangefinder reading to 127.0.0.1:14683.
 *
 * Build:  sh runner/pi/build.sh
 * Run:    ./dfb_pi --link /dev/serial0 --baud 921600 [--nav drone.dnc] [--range tof250:/dev/i2c-1:0x52]
 *              [--port 14560] [--lab-port 14562 (0: off)] [--keep-pi pi-program.bin (-: off)] [--link-watch 10 (0: off)]
 */
#define _DEFAULT_SOURCE
#include "file_rx.h"
#include "flow_in.h"
#include "range_tof250.h"
#include "rn.h"
#include "rn_link.h"
#include "rt_core.h"
#include "space_in.h"
#include "steady.h"
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

int serial_custom_baud(int fd, int baud);
#ifndef LOOP_MIN_S
#define LOOP_MIN_S 0.002                 /* the main loop's shortest pass [s] (below) */
#endif
static double now_s(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }

static int open_serial(const char *dev, int baud) {
  int fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) { perror(dev); return -1; }
  if (steady_alone(fd)) { close(fd); errno = EBUSY; return -1; }
  struct termios t; tcgetattr(fd, &t); cfmakeraw(&t);
  speed_t sp = B115200; int standard = baud == 115200;
#ifdef B230400
  if (baud == 230400) { sp = B230400; standard = 1; }
#endif
#ifdef B460800
  if (baud == 460800) { sp = B460800; standard = 1; }
#endif
#ifdef B921600
  if (baud == 921600) { sp = B921600; standard = 1; }
#endif
  cfsetispeed(&t, sp); cfsetospeed(&t, sp); t.c_cflag |= CLOCAL | CREAD; t.c_cc[VMIN] = 0; t.c_cc[VTIME] = 0;
  tcsetattr(fd, TCSANOW, &t);
#ifdef __linux__
  standard = 0;   /* (Linux: the speed by its number too, termios2: a cross-compiler's B-constants needn't be this C library's) */
#endif
  if (!standard && serial_custom_baud(fd, baud)) { fprintf(stderr, "%s: can't set %d baud\n", dev, baud); close(fd); return -1; }
  tcflush(fd, TCIOFLUSH);
  return fd;
}
/* The port closed and opened again, on the same descriptor (everything holds that number). Closed first, so the
 * driver starts the UART anew. Can't open: /dev/null keeps the number until the next try. 0, or -1. */
static int reopen_serial(int fd, const char *dev, int baud) {
  tcflush(fd, TCIOFLUSH);   /* (closing waits for what is still to go, up to 30 s on a UART that takes nothing) */
  close(fd);
  int nfd = open_serial(dev, baud), ok = nfd >= 0;
  if (!ok) nfd = open("/dev/null", O_RDWR);
  if (nfd >= 0 && nfd != fd) { dup2(nfd, fd); close(nfd); }
  return ok ? 0 : -1;
}

/* The flow sensor's mount from the design's navigation file ('DFNC', 1, then 21 floats: mass, the
 * barometer's and the fix's places, the flow sensor's place (3) and its mount (9, sensor → body; its scale and
 * mirroring undone in it too, so not always a rotation: js/flow-cal.js matrix), top speed, references;
 * its CRC-32). 0, or −1 with why. */
typedef struct { int have; float pos[3], R[9]; } flow_mount;
static int flow_mount_load(flow_mount *M, const char *path, char *why, int wn) {
  uint8_t b[8 + 21 * 4 + 4]; FILE *f = fopen(path, "rb");
  if (!f) { snprintf(why, (size_t)wn, "%s: %s", path, strerror(errno)); return -1; }
  size_t n = fread(b, 1, sizeof b, f); int more = fgetc(f) != EOF; fclose(f);
  uint32_t magic, ver, crc; memcpy(&magic, b, 4); memcpy(&ver, b + 4, 4); memcpy(&crc, b + sizeof b - 4, 4);
  if (n != sizeof b || more || magic != 0x434E4644u || ver != 1 || rn_crc32(b, sizeof b - 4) != crc) { snprintf(why, (size_t)wn, "%s: not a navigation file (LiftLab's drone.dnc)", path); return -1; }
  float v[21]; memcpy(v, b + 8, sizeof v);
  const int refs = (int)(v[20] + 0.5f) & 7;
  memcpy(M->pos, v + 7, sizeof M->pos); memcpy(M->R, v + 10, sizeof M->R);
  M->have = (refs & 4) && M->R[8] > 0.999f;   /* (a sensor that looks straight down, as the flow's two rates assume) */
  return 0;
}

#include "serial_tx.h"
#include "lab_tap.h"   /* the FC lab (fc-ide.html): the runtime's telemetry out, programs, knobs and commands in */
#include "pi_rt.h"     /* the project's pi(): the Pi's own program, beside the ESP32's tick */
#include "esp_sleep.h"  /* the ESP32's light sleep while no program runs */
#include "flight_log.h" /* the flight log: what crosses here, in this computer's memory, for LiftLab to take down */
#include "cam_live.h"   /* the camera's pictures to the page, live */
static pi_rt PIR;
static cam_live CAML;
static void cam_msg(const struct sockaddr_in *from, const uint8_t *d, int n, double t) { cam_live_msg(&CAML, from, d, n, t); }
/* The Pi's program kept for its next start, as the ESP32 keeps its own: pi-program.bin in this folder (the suite's
 * design/; --keep-pi FILE elsewhere, - not at all): 'DFPP', u32 image bytes, u32 layout bytes, the image, the layout,
 * its CRC-32. Written when one loads, gone when the page takes it away; loaded at start, panicked until Run. */
static const char *pi_keep = "pi-program.bin";
static void pir_keep(const uint8_t *img, uint32_t n, const uint8_t *lay, uint32_t ln) {
  if (!strcmp(pi_keep, "-")) return;
  const uint32_t h[3] = { 0x50504644u, n, ln }; uint8_t *b = malloc(12 + n + ln + 4); if (!b) return;
  memcpy(b, h, 12); memcpy(b + 12, img, n); memcpy(b + 12 + n, lay, ln);
  const uint32_t crc = rn_crc32(b, 12 + n + ln); memcpy(b + 12 + n + ln, &crc, 4);
  steady_put(pi_keep, b, 16 + n + ln);
}
static void pir_keep_load(void) {
  if (!strcmp(pi_keep, "-")) return;
  FILE *f = fopen(pi_keep, "rb"); if (!f) return;
  static uint8_t b[12 + LAB_IMG_MAX + 4096 + 4]; const size_t k = fread(b, 1, sizeof b, f); fclose(f);
  uint32_t h[3], crc; char why[120]; if (k < 16) return;
  memcpy(h, b, 12); memcpy(&crc, b + k - 4, 4);
  if (h[0] != 0x50504644u || (size_t)h[1] + h[2] + 16 != k || rn_crc32(b, k - 4) != crc) { printf("%s isn't a Pi program this reads: not loaded\n", pi_keep); return; }
  if (pi_rt_load(&PIR, b + 12, h[1], b + 12 + h[1], h[2], why, sizeof why)) printf("the kept Pi program no longer loads (%s): send it again\n", why);
  else printf("the kept Pi program: loaded (%u bytes), panicked until Run\n", (unsigned)h[1]);
}
static int pir_load(const uint8_t *img, uint32_t n, const uint8_t *lay, uint32_t ln, char *why, int wn) {
  const int e = pi_rt_load(&PIR, img, n, lay, ln, why, wn); if (!e) pir_keep(img, n, lay, ln); return e;
}
static int pir_knobs(int link, const uint8_t *p, uint32_t n, uint64_t src, double t) { return pi_rt_knobs(&PIR, link, p, n, src, t); }
static int pir_ctl(const uint8_t *p, uint32_t n) { return pi_rt_ctl(&PIR, p, n); }
static void pir_unload(void) { pi_rt_unload(&PIR); if (strcmp(pi_keep, "-")) steady_put(pi_keep, NULL, 0); }

/* The ESP32's light sleep (esp_sleep.h): its hooks in the link (serial_tx.h) and the lab port (lab_tap.h). */
static esp_sleep ESL; static int esl_fd;
static int slp_gate(const uint8_t *fr, uint32_t n) { return esl_gate(&ESL, fr, n, now_s()); }
static void slp_out(const uint8_t *fr, uint32_t n) { tx_gate = 0; tx_enqueue(esl_fd, fr, n); tx_gate = slp_gate; }
static int slp_asleep(void) { return !esl_up(&ESL); }
static uint32_t slp_state(uint8_t *d, double t) { return esl_reply(&ESL, d, t); }
static unsigned slp_changes(void) { return ESL.changes; }
static void slp_ask(const uint8_t *d, uint32_t n, double t) { uint32_t v = 0; if (n >= 8) memcpy(&v, d + 4, 4); esl_ask(&ESL, d[1], v, t); }
/* A page's datagram: does it need the ESP32 (then it stays awake, or wakes), and has it to wait for it? */
static int slp_waits(const uint8_t *d, uint32_t n, int fresh, double t) {
  if (d[0] == 'h') { if (fresh || ((d[1] == 1 || d[1] == 2) && (d[3] & 2))) esl_need(&ESL, t); return 0; }   /* (a page that connects wants to see it; one that measures wants its sensors) */
  if (d[0] == 'f' && d[1] == RN_LINK_RT_IN) {        /* 20 a second: only a control that moved counts */
    static uint8_t last[4 * RT_KNOB_MAX]; static uint32_t last_n; const uint32_t k = n < 8 ? 0 : n - 8 < sizeof last ? n - 8 : (uint32_t)sizeof last;
    if (k != last_n || memcmp(last, d + 8, k)) { if (last_n) esl_need(&ESL, t); memcpy(last, d + 8, k); last_n = k; }
    return 0;
  }
  if (d[0] == 'p') { esl_need(&ESL, t); return 0; }
  if (d[0] != 'g' && d[0] != 's' && d[0] != 'f') return 0;
  esl_need(&ESL, t); return !esl_up(&ESL);
}
/* Each pass: to sleep, or waking. */
static void slp_poll(int fd, int busy, double t) {
  static int was = -1, was_up = 1; int zeros = 0;
  const int r = esl_poll(&ESL, busy, t, &zeros);
  if (r == 1) { uint8_t fr[32]; slp_out(fr, rn_link_frame(fr, sizeof fr, RN_LINK_SETTING, (const uint8_t *)"sleep", 5)); }
  if (r == 2) { static const uint8_t z[128]; if (!tx_len && !tx_big && write(fd, z, (size_t)zeros) < 0 && errno != EAGAIN) perror("link"); }
  if (!was_up && esl_up(&ESL)) esl_release(&ESL, slp_out, t);   /* (before anything new: the knobs ahead of a Run) */
  was_up = esl_up(&ESL);
  if (ESL.state != was) {
    if (ESL.state == ESL_ASLEEP) printf("sleep: the ESP32 sleeps\n");
    else if (was == ESL_GOING && ESL.state == ESL_AWAKE) printf("sleep: the ESP32 stays awake: %s\n", ESL.why);
    else if (was == ESL_WAKING && ESL.state == ESL_AWAKE) printf("sleep: the ESP32 is awake\n");
    was = ESL.state;
  }
}
/* Its commands (the command port, standard input): 1 (reply filled), or 0. */
static int slp_line(const char *s, double t, char *reply, int rn) {
  int v;
  if (!strcmp(s, "wake")) esl_ask(&ESL, 4, 0, t);
  else if (!strcmp(s, "sleep now")) esl_ask(&ESL, 3, 0, t);
  else if (!strcmp(s, "autosleep on") || !strcmp(s, "autosleep off")) esl_ask(&ESL, 1, s[11] == 'n', t);
  else if (sscanf(s, "autosleep %d", &v) == 1) {
    if (v < 0 || esl_ask(&ESL, 2, (uint32_t)v, t)) { snprintf(reply, (size_t)rn, "autosleep on | off | SECONDS (%d to %d)", ESL_AFTER_MIN, ESL_AFTER_MAX); return 1; }
    esl_ask(&ESL, 1, 1, t);
  } else if (strcmp(s, "sleep")) return 0;
  snprintf(reply, (size_t)rn, "sleep: the ESP32 is %s, for %.0f s; auto-sleep %s, after %d s without a program%s%s", esl_name(&ESL), t - ESL.since,
           ESL.autosleep ? "on" : "off", ESL.after_s, ESL.why[0] ? "; it stayed awake: " : "", ESL.why);
  return 1;
}

static volatile sig_atomic_t quit_asked;
static void on_quit(int s) { (void)s; quit_asked = 1; }

/* A frame made here, straight out: behind a large frame or a frame's tail, never in the middle of one. */
static void link_raw(int fd, const uint8_t *fr, uint32_t len) {
  if (tx_gate && tx_gate(fr, len)) return;
  if (tx_big || tx_len) tx_enqueue(fd, fr, len);
  else { if (tx_tap) tx_tap(fr, len); if (write(fd, fr, len) < 0 && errno != EAGAIN) perror("link"); }
}
static void setting_send(int fd, const char *line) {
  uint8_t fr[192]; uint32_t len = strlen(line) < 127 ? rn_link_frame(fr, sizeof fr, RN_LINK_SETTING, (const uint8_t *)line, (uint32_t)strlen(line)) : 0;
  if (len) link_raw(fd, fr, len);
}

/* The design's files from LiftLab (its drone card's Upload design: file_rx.h) into this folder (the working directory:
 * the suite's design/), and on to the ESP32 (docs/pi-suite.md):
 *   file NAME SIZE CRC, fd OFF DATA, file end   a file (file_rx.h); the same one already here: it says so, and
 *                         nothing comes. A file written keeps the one before as NAME.old
 *   wiring [NAME]         the settings lines in NAME (wiring.txt) to the ESP32, one each 20 ms, then save: it takes
 *                         them at its next start (esp32 reboot). Lines that would cut this link stay as they are
 *                         (link_uart, baud); not while its program runs
 *   restart               dfb_pi stops, and its service starts it again with this folder's files
 * And the other way, for LiftLab's Compare with the drone (file_rx.h, files down):
 *   readout               asks the ESP32 for its settings (show) and keeps its whole answer as esp32.txt here; says
 *                         "readout: esp32.txt SIZE CRC" when it has it
 *   fget NAME [OFF [N]]   a file of this folder: its size and CRC, or N pieces from OFF */
static file_rx FRX;
static char wq[96][128]; static int wq_n, wq_at; static double wq_next;   /* settings lines on their way to the ESP32 */
static double restart_t = -1;
static const char *const KEEP_KEYS[] = { "link_uart", "baud" };   /* the Pi's own link to the ESP32: not over itself */
/* a file of this folder, whole (malloc'd; free it), quietly: 0 if it isn't here or is over FILE_RX_MAX */
static uint8_t *file_load(const char *name, uint32_t *n) {
  FILE *f = fopen(name, "rb"); if (!f) return 0;
  uint8_t *b = malloc(FILE_RX_MAX + 1); size_t k = b ? fread(b, 1, FILE_RX_MAX + 1, f) : 0; fclose(f);
  if (!b || k > FILE_RX_MAX) { free(b); return 0; }
  *n = (uint32_t)k; return b;
}
/* The CRC-32 of any data that ends in its own CRC-32 (little-endian, as the design's binary files do): all such files
 * have it, so for them the size and CRC can't say "the same". */
#define CRC32_RESIDUE 0x2144DF1Cu
static int file_here(const char *name, uint32_t *size, uint32_t *crc) {
  uint32_t n; uint8_t *b = file_load(name, &n); if (!b) return 0;
  *size = n; *crc = rn_crc32(b, n); free(b); return 1;
}
/* sync: on the card before this returns (the loop waits: never while the drone's program runs) */
static int file_put(const char *name, const uint8_t *b, uint32_t n, int sync, char *why, int wn) {
  char part[64], old[64]; snprintf(part, sizeof part, "%s.part", name); snprintf(old, sizeof old, "%s.old", name);
  FILE *f = fopen(part, "wb");
  if (!f || fwrite(b, 1, n, f) != n || fflush(f) || (sync && fsync(fileno(f)))) { snprintf(why, (size_t)wn, "%s", strerror(errno)); if (f) fclose(f); remove(part); return -1; }
  fclose(f);
  if (!access(name, F_OK) && rename(name, old)) { snprintf(why, (size_t)wn, "%s", strerror(errno)); remove(part); return -1; }
  if (rename(part, name)) { snprintf(why, (size_t)wn, "%s", strerror(errno)); return -1; }
  return 0;
}
/* One of these commands: 1 (reply filled), or 0. running: the ESP32's program runs (its outputs are live). */
static int design_line(const char *s, int running, double t, char *reply, int rn) {
  char name[FILE_RX_NAME + 1]; uint32_t size, crc, hs, hc;
  if (file_rx_begins(s, name, &size, &crc) && file_rx_name_ok(name) && file_here(name, &hs, &hc) && hs == size && hc == crc && crc != CRC32_RESIDUE) {
    FRX.active = 0; snprintf(reply, (size_t)rn, "file %s: the same is here already", name); return 1;
  }
  if (running && !strncmp(s, "file ", 5)) { FRX.active = 0; snprintf(reply, (size_t)rn, "file: not while the ESP32's program runs (Stop motors first)"); return 1; }
  int r = file_rx_line(&FRX, s, reply, rn);
  if (r == 2) {
    char why[96];
    if (file_put(FRX.name, FRX.buf, FRX.size, 1, why, sizeof why)) snprintf(reply, (size_t)rn, "file %s: couldn't write it: %s", FRX.name, why);
    else snprintf(reply, (size_t)rn, "file %s: saved, %u bytes", FRX.name, (unsigned)FRX.size);
    return 1;
  }
  if (r) return 1;
  const char *a;
  if (!strncmp(s, "fget", 4) && (!s[4] || s[4] == ' ')) {
    char nm[FILE_RX_NAME + 2]; unsigned off = 0; int cnt = FILE_TX_N, m = sscanf(s + 4, " %32s %u %d", nm, &off, &cnt);
    if (m < 1 || !file_rx_name_ok(nm)) { snprintf(reply, (size_t)rn, "fget NAME [OFFSET [COUNT]]: a file in this folder"); return 1; }
    uint32_t n; uint8_t *b = file_load(nm, &n);
    if (!b) { snprintf(reply, (size_t)rn, "fget %s: no such file here", nm); return 1; }
    if (m == 1) snprintf(reply, (size_t)rn, "fget %s: %u %08x", nm, (unsigned)n, (unsigned)rn_crc32(b, n));
    else if (file_tx_pieces(b, n, off, cnt, reply, rn) < 0) snprintf(reply, (size_t)rn, "fget %s: %u isn't a piece's offset (multiples of %d)", nm, off, FILE_TX_PIECE);
    else if (!*reply) snprintf(reply, (size_t)rn, "fget %s: %u is past its end (%u bytes)", nm, off, (unsigned)n);
    free(b); return 1;
  }
  if (!strncmp(s, "wiring", 6) && (!s[6] || s[6] == ' ')) {
    a = s + 6; while (*a == ' ') a++; if (!*a) a = "wiring.txt";
    if (running) { snprintf(reply, (size_t)rn, "wiring: not while the ESP32's program runs (Stop it in the IDE first)"); return 1; }
    if (wq_at < wq_n) { snprintf(reply, (size_t)rn, "wiring: the last one is still going (%d of %d lines)", wq_at, wq_n); return 1; }
    if (!file_rx_name_ok(a)) { snprintf(reply, (size_t)rn, "wiring NAME: a file in this folder"); return 1; }
    uint32_t n; char *b = (char *)file_load(a, &n);
    if (!b) { snprintf(reply, (size_t)rn, "wiring: no %s here (send it first)", a); return 1; }
    char kept[64] = ""; int bad = 0; wq_n = wq_at = 0;
    for (char *l = b, *e; l < b + n; l = e + 1) {
      e = memchr(l, '\n', (size_t)(b + n - l)); if (!e) e = b + n;
      int k = (int)(e - l); while (k > 0 && (l[k - 1] == '\r' || l[k - 1] == ' ')) k--;
      if (!k || *l == '#') continue;
      const char *eqs = memchr(l, '=', (size_t)k);
      if (!eqs || k > 126) { bad++; continue; }                /* (a settings line is KEY=VALUE: no save, reboot, defaults) */
      int keep = 0;
      for (unsigned i = 0; i < sizeof KEEP_KEYS / sizeof *KEEP_KEYS; i++)
        if ((size_t)(eqs - l) == strlen(KEEP_KEYS[i]) && !strncmp(l, KEEP_KEYS[i], (size_t)(eqs - l))) { keep = 1; if (!strstr(kept, KEEP_KEYS[i])) snprintf(kept + strlen(kept), sizeof kept - strlen(kept), "%s%s", *kept ? ", " : "", KEEP_KEYS[i]); }
      if (keep) continue;
      if (wq_n >= (int)(sizeof wq / sizeof *wq) - 1) { free(b); wq_n = 0; snprintf(reply, (size_t)rn, "wiring: more than %d lines", (int)(sizeof wq / sizeof *wq) - 1); return 1; }
      memcpy(wq[wq_n], l, (size_t)k); wq[wq_n++][k] = 0;
    }
    free(b);
    if (!wq_n) { snprintf(reply, (size_t)rn, "wiring: no settings lines in %s", a); return 1; }
    int lines = wq_n; snprintf(wq[wq_n++], sizeof wq[0], "save");
    wq_next = t;
    snprintf(reply, (size_t)rn, "wiring: %d settings lines to the ESP32, then save%s%s%s%s; it uses them after esp32 reboot", lines,
             *kept ? " (kept as they are: " : "", kept, *kept ? ")" : "", bad ? " (skipped lines that aren't KEY=VALUE)" : "");
    return 1;
  }
  if (!strcmp(s, "restart")) {
    if (running) { snprintf(reply, (size_t)rn, "restart: not while the ESP32's program runs (Stop it in the IDE first)"); return 1; }
    restart_t = t; snprintf(reply, (size_t)rn, "restart: the Pi's software starts again in a second, with this folder's files (the flight logs in its memory are lost)");
    return 1;
  }
  return 0;
}

/* The ESP32's power monitor: its answer to "power" (flight.c: "power: INA3221 at 0x40; channel 1 (motors' pack)
 * 3.95 V 2.100 A 120 mAh; channel 2 ...") as the Pi suite reads it: "power: channel 1 motors' pack 3.95 V 2.10 A
 * 120 mAh, channel 2 ...". 0 if it isn't one. */
static int power_from_report(const char *r, char *out, size_t n) {
  if (strncmp(r, "power:", 6)) return 0;
  size_t k = (size_t)snprintf(out, n, "power:"); int any = 0;
  for (const char *p = strstr(r, "channel "); p && k < n; p = strstr(p + 8, "channel ")) {
    int ch; char what[40]; float v, a, m;
    if (sscanf(p, "channel %d (%39[^)]) %f V %f A %f mAh", &ch, what, &v, &a, &m) == 5)
      k += (size_t)snprintf(out + k, n - k, "%s channel %d %s %.2f V %.2f A %.0f mAh", any++ ? "," : "", ch, what, (double)v, (double)a, (double)m);
  }
  if (!any) { size_t i = 0; for (; r[i] && i + 1 < n; i++) out[i] = r[i]; out[i] = 0; }   /* (no channel: the ESP32's own words, e.g. no power monitor) */
  return 1;
}

/* The flight log (flight_log.h): what crosses here, in this computer's memory. */
static flog FLOG;
static void log_record(int type, const void *p, uint32_t n, double t) {   /* (the tap's records: the ESP32's own are taken as they come) */
  if (type == LAB_TEXT || type == LAB_PI_LOG || type == LAB_PI_WHY) flog_put(&FLOG, type, p, n, t);
}
static void log_msg(int fd, const struct sockaddr_in *from, const uint8_t *d, int n, double t) { flog_msg(&FLOG, fd, from, d, n, t); }
static void log_tx_tap(const uint8_t *fr, uint32_t len) {               /* every frame to the ESP32 */
  if (!FLOG.on || len < 11 || fr[0] != 'D' || fr[1] != 'F') return;
  uint32_t n; memcpy(&n, fr + 3, 4); if (n + 11 > len) return;
  const uint8_t *p = fr + 7;
  if (fr[2] == RN_LINK_RT_IN && n > 4) flog_floats(&FLOG, 2, FLOG_KNOBS, p + 4, (int)((n - 4) / 4), now_s());
  else if (fr[2] == RN_LINK_RT_CTL) flog_put(&FLOG, FLOG_CTL, p, n, now_s());
  else if (fr[2] == RN_LINK_SETTING && !(n == 5 && !memcmp(p, "power", 5))) flog_put(&FLOG, FLOG_SET, p, n, now_s());
}
static void log_from_esp(int type, const uint8_t *p, uint32_t n, double t) {
  if (type == RN_LINK_RT_TEL) flog_floats(&FLOG, 0, type, p, (int)(n / 4), t);
  else if (type == RN_LINK_RT_LOG || type == RN_LINK_EVENT || type == RN_LINK_REPORT) flog_put(&FLOG, type, p, n, t);
}

/* What came over the link (the watch above the main loop's read): all of it, and at the watch's last mark. */
static unsigned long lk_bytes, lk_good, lk_bad, lk_at[3], lk_last[3]; static double lk_win, lk_last_dt; static unsigned lk_reopens;
static unsigned lk_stalls; static double lk_stall_t = -1e9, lk_stall_open = -1e9, lk_stall_said = -1e9;   /* the UART took nothing */
static void lk_mark(void) { lk_at[0] = lk_bytes; lk_at[1] = lk_good; lk_at[2] = lk_bad; }

/* The command port, or −1 (asked for again each second: the camera's readings come to it). */
static int open_command(int port) {
  static int said; int fd = socket(AF_INET, SOCK_DGRAM, 0);
  struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons((uint16_t)port), .sin_addr.s_addr = htonl(INADDR_ANY) };
  if (fd >= 0 && !bind(fd, (struct sockaddr *)&a, sizeof a)) { if (said) printf("commands: UDP port %d is here now\n", port); said = 0; fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK); return fd; }
  if (!said) { said = 1; printf("commands: UDP port %d: %s (another dfb_pi?); trying on\n", port, strerror(errno)); }
  if (fd >= 0) close(fd);
  return -1;
}

int main(int argc, char **argv) {
  int survey_fd = socket(AF_INET, SOCK_DGRAM, 0);   /* Room Survey's tap: never blocks the loop */
  if (survey_fd >= 0) fcntl(survey_fd, F_SETFL, O_NONBLOCK);
  const char *link_dev = "/dev/serial0", *nav_path = 0, *range_spec = 0;
  int baud = 921600, port = 14560, lab_port = LAB_PORT, log_mb = FLOG_DEFAULT_MB; double link_watch = 10;
  for (int i = 1; i < argc; i++) {
    if (i + 1 >= argc) { fprintf(stderr, "%s: what?\n", argv[i]); return 2; }
    if (!strcmp(argv[i], "--link")) link_dev = argv[++i];
    else if (!strcmp(argv[i], "--baud")) baud = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--nav") || !strcmp(argv[i], "--config")) nav_path = argv[++i];
    else if (!strcmp(argv[i], "--port")) port = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--lab-port")) lab_port = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--keep-pi")) pi_keep = argv[++i];
    else if (!strcmp(argv[i], "--range")) range_spec = argv[++i];
    else if (!strcmp(argv[i], "--log-mb")) log_mb = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--link-watch")) link_watch = atof(argv[++i]);
    else {
      fprintf(stderr, "usage: dfb_pi [--link /dev/serial0] [--baud 921600] [--nav drone.dnc (the flow camera's mount)] [--range tof250:/dev/i2c-1:0x52]\n"
                      "              [--port 14560] [--lab-port 14562 (0: off)] [--keep-pi pi-program.bin (-: off)]\n"
                      "              [--log-mb 10 (the flight log's most memory, in MB; LiftLab's card sets it too; 0: no logs)]\n"
                      "              [--link-watch 10 (seconds without the ESP32's telemetry before the port is opened again; 0: never)]\n"); return 2;
    }
  }
  static tof250_pi RF;                   /* the downward rangefinder on this Pi's I²C (range_tof250.h), beside the flow camera */
  if (range_spec && tof250_parse(&RF, range_spec)) { fprintf(stderr, "%s\n", RF.why); return 2; }
  flow_mount FM; memset(&FM, 0, sizeof FM);
  if (nav_path) { char why[160]; if (flow_mount_load(&FM, nav_path, why, sizeof why)) { fprintf(stderr, "%s\n", why); return 1; } }

  setvbuf(stdout, NULL, _IOLBF, 0);   /* a line at a time, also into a pipe or a log file */
  signal(SIGTERM, on_quit); signal(SIGINT, on_quit);
  steady_words(); steady_files(); esl_put = steady_put;
  int link = open_serial(link_dev, baud);
  if (link < 0 && errno == EBUSY) {   /* (another program has it: this one's turn comes when that one stops) */
    printf("link: another program has %s (the motor bench panel?): waiting for it\n", link_dev);
    while (link < 0 && errno == EBUSY && !quit_asked) { sleep(1); link = open_serial(link_dev, baud); }
  }
  if (link < 0) return quit_asked ? 0 : 1;
  int udp = open_command(port); double udp_t = now_s() + 1;
  static lab_tap LAB; lab_open(&LAB, lab_port, (uint32_t)baud, 1); tx_tap = log_tx_tap;
  flog_init(&FLOG, log_mb); lab_log = log_record; lab_log_msg = log_msg; lab_cam_msg = cam_msg;
  lab_pi_load = pir_load; lab_pi_knobs = pir_knobs; lab_pi_ctl = pir_ctl; lab_pi_unload = pir_unload;
  pir_keep_load();
  esl_init(&ESL, strcmp(pi_keep, "-") ? "esp-sleep.txt" : 0, baud, now_s()); esl_fd = link; tx_gate = slp_gate;
  lab_waits = slp_waits; lab_asleep = slp_asleep; lab_sleep_ask = slp_ask; lab_sleep_state = slp_state; lab_sleep_changes = slp_changes;
  fcntl(0, F_SETFL, fcntl(0, F_GETFL) | O_NONBLOCK);
  printf("dfb_pi: the ESP32's runtime on %s at %d baud; commands on stdin%s; FC lab %s; flow camera %s; rangefinder %s\n",
         link_dev, baud, udp >= 0 ? " and UDP" : "", LAB.fd >= 0 ? "on its UDP port" : "off",
         FM.have ? "mounted (from the navigation file)" : nav_path ? "not in the design (or not looking down)" : "unknown (no --nav)", range_spec ? range_spec : "none");
  if (LAB.fd >= 0) printf("FC lab: UDP port %d (fc-ide.html through wifi_bridge.py)\n", lab_port);
  steady_memory();   /* (last: all of it is there now) */

  static uint8_t rxbuf[9216]; rn_link L; rn_link_init(&L, rxbuf, sizeof rxbuf);   /* (the runtime's traces are up to 8 KB) */
  static char esp_said[160]; double esp_said_t = -1e9;   /* what the ESP32 said last (an event or a report): status shows it */
  static char ro_buf[4096]; int ro_n = 0; double ro_until = -1;   /* readout: the ESP32's answer, gathered for esp32.txt */
  struct sockaddr_in ro_to; socklen_t ro_tl = 0; int ro_k = 0;     /* (and who asked: the answer goes back to them) */
  static char pw_said[400]; double pw_t = -1e9, pw_asked = -1e9, pw_next = 0; int pw_tries = 0;   /* the power monitor: its last answer, who wants it, and asks unanswered (an older firmware never answers "power": 6 and it stops) */
  static space_in SPACE;                   /* what a base on the ground knows of the space around it, for the Pi's program (space_in.h) */
  static flow_in FI; flow_in_init(&FI);   /* the downward camera's optical flow: dfb_flow's readings to the command port (flow_in.h) */
  static cam_other CAMS[CAM_N];          /* the other cameras (dfb_flow --camera N) */
  static struct sockaddr_in cam_from;    /* where dfb_flow's readings come from: asked there for the flight log's pictures */
  int in_fd = 0; double lab_t = now_s() + 1; lk_win = now_s();
  for (;;) {
    struct pollfd pf[3] = { { link, POLLIN, 0 }, { in_fd, POLLIN, 0 }, { udp, POLLIN, 0 } };
    {   /* one pass every LOOP_MIN_S at most: at 921600 baud the ESP32's bytes are nearly always there; between passes
         * they wait in the kernel's buffer (~180 bytes in 2 ms) */
      static double pass_t; double gap = now_s() - pass_t;
      if (gap >= 0 && gap < LOOP_MIN_S) { struct timespec ts = { 0, (long)((LOOP_MIN_S - gap) * 1e9) }; nanosleep(&ts, NULL); }
      poll(pf, 3, 5); pass_t = now_s();
    }
    double t = now_s();
    { long was = RF.n; tof250_poll(&RF, t);                         /* (one short I²C transfer at most) */
      if (RF.n != was && FLOG.on) { const float r[2] = { RF.range, (float)((double)(RF.read_ns - RF.ask_ns) * 1e-9) }; flog_put(&FLOG, FLOG_RANGE, r, sizeof r, t); }
      if (RF.n != was && survey_fd >= 0) {                          /* each reading for Room Survey too (survey/pi_drone_camera.py,
                                                                     * 127.0.0.1:14683): asked, read [ns], the raw value, big-endian */
        uint8_t rp[20]; uint64_t a0 = RF.ask_ns, a1 = RF.read_ns; int32_t rv = RF.raw;
        for (int i = 0; i < 8; i++) { rp[i] = (uint8_t)(a0 >> (56 - 8 * i)); rp[8 + i] = (uint8_t)(a1 >> (56 - 8 * i)); }
        for (int i = 0; i < 4; i++) rp[16 + i] = (uint8_t)((uint32_t)rv >> (24 - 8 * i));
        struct sockaddr_in ra = { .sin_family = AF_INET, .sin_port = htons(14683), .sin_addr.s_addr = htonl(INADDR_LOOPBACK) };
        sendto(survey_fd, rp, sizeof rp, MSG_DONTWAIT, (struct sockaddr *)&ra, sizeof ra);
      } }
    flush_link(link);
    if (tx_failed) {   /* the UART takes nothing: what waited is dropped and it goes on (it once stopped here, and took the Pi's program with it, in flight too) */
      const int program = LAB.sending; tx_reset(); LAB.sending = 0; tcflush(link, TCOFLUSH); lk_stalls++;
      if (program) lab_say(&LAB, t, "program: the link to the ESP32 stalled while it went: send it again");
      if (t - lk_stall_t < 2 && t - lk_stall_open > 2) { reopen_serial(link, link_dev, baud); lk_stall_open = t; }   /* (again: the port anew) */
      if (t - lk_stall_said > 5) { lk_stall_said = t; printf("link: the UART took nothing for 40 ms: what waited was dropped (%u times so far)\n", lk_stalls); }
      lk_stall_t = t;
    }
    steady_poll();
    if (udp < 0 && t >= udp_t) { udp_t = t + 1; udp = open_command(port); }
    if (LAB.fd < 0 && lab_port > 0 && t >= lab_t) { lab_t = t + 1; lab_open(&LAB, lab_port, (uint32_t)baud, 1); }
    slp_poll(link, tx_big || LAB.sending || wq_at < wq_n || ro_until >= 0, t);
    lab_poll(&LAB, link, t);
    if (quit_asked) {                                      /* stopping: the ESP32 awake first (nobody else would wake it) */
      static double q_t = -1; if (q_t < 0) q_t = t;
      esl_need(&ESL, t); if (esl_up(&ESL) || t - q_t > 2.5) { flush_link(link); steady_done(3); tcflush(link, TCIOFLUSH); return 0; }
    }
    if (PIR.ready && t >= PIR.next) {   /* the Pi's program, at its rate; the camera's stamp is used only here */
      static rt_pi_in PI_IN; static double flow_seen = -1; rt_pi_in *I = &PI_IN;
      const flow_reading *fr = &FI.last;
      I->have_flow = FI.n > 0 && FM.have && t >= fr->t && t - fr->t < 0.5;
      if (I->have_flow) {
        I->flow_rate[0] = FM.R[0] * fr->f[0] + FM.R[1] * fr->f[1]; I->flow_rate[1] = FM.R[3] * fr->f[0] + FM.R[4] * fr->f[1];
        I->flow_q = fr->q; I->flow_age = (float)(t - fr->t); I->flow_new = fr->t != flow_seen; flow_seen = fr->t;
        memcpy(I->flow_off, FM.pos, sizeof I->flow_off);
      }
      I->have_zoom = I->have_flow && fr->have_zoom; I->zoom = fr->zoom;
      space_step(&SPACE, I, PIR.R.show, PIR.R.n_show, t);
      float rg = 0, ra = 0; I->have_range = tof250_latest(&RF, t, 0.3, &rg, &ra) && rg > 0; I->range = I->have_range ? rg : 0;
      I->flow_range = I->have_range ? rg : 0;
      pi_rt_step(&PIR, link, &LAB, I, t);
      if (FLOG.on) { float o[RT_TEL_MAX]; const int k = rt_tel(&PIR.R, o); flog_floats(&FLOG, 1, LAB_PI_TEL, o, k, t); }
    }
    {   /* the Pi's own sensors for the FC lab (lab_tap.h LAB_PI): the rangefinder and the camera */
      static double lab_pi_t;
      if (lab_listening(&LAB, t) && t - lab_pi_t >= 0.02) {
        lab_pi_t = t;
        float s[LAB_PI_N] = {
          range_spec ? 1.0f : 0.0f, RF.range, RF.t > 0 ? (float)(t - RF.t) : -1.0f,
          FI.n > 0 ? 1.0f : 0.0f, FI.last.f[0], FI.last.f[1], FI.last.q, FI.n ? (float)(t - FI.t_rx) : -1.0f,
          FI.tex, FI.resid, FI.mean, FI.exp_ms, FI.gain };
        lab_record(&LAB, LAB_PI, s, sizeof s, t, 0);
      }
    }
    {   /* the flight log: a run begins and ends one; meanwhile the power monitor is asked, and the camera for its pictures */
      static int was_on, cam_was; static double cam_t; int cw, chz;
      const unsigned fl = PIR.fc_n ? (unsigned)PIR.fc[RT_T_FLAGS] : 0;
      flog_poll(&FLOG, LAB.fd, PIR.fc_n && t - PIR.fc_t < 1 && (fl & RT_F_PROGRAM) && !(fl & (RT_F_PANIC | RT_F_STOPPED)), t);
      if (FLOG.on && !was_on) { const float m[4] = { (float)FM.have, FM.pos[0], FM.pos[1], FM.pos[2] }; flog_put(&FLOG, FLOG_MOUNT, m, sizeof m, t); printf("flight log %u: writing\n", (unsigned)FLOG.ids); }
      if (!FLOG.on && was_on) printf("flight log %u: done\n", (unsigned)FLOG.ids);
      was_on = FLOG.on;
      if (FLOG.on) pw_asked = t;
      if (cam_from.sin_port && cam_live_ask(&CAML, t, FLOG.on ? FLOG.pic_w : 0, FLOG.pic_hz, &cw, &chz) && (t - cam_t >= 1 || cw * 100 + chz != cam_was)) { char ask[32]; const int k = snprintf(ask, sizeof ask, "pic %d %d", cw, chz); cam_was = cw * 100 + chz; cam_t = t; sendto(udp, ask, (size_t)k, MSG_DONTWAIT, (struct sockaddr *)&cam_from, sizeof cam_from); }
      for (int c = 1; c < CAM_N; c++) {
        cam_other *o = &CAMS[c]; if (o->t <= 0 || t - o->t > 3 || (!CAML.all && !FLOG.on) || !cam_live_ask(&CAML, t, FLOG.on ? FLOG.pic_w : 0, FLOG.pic_hz, &cw, &chz) || (t - o->asked < 1 && cw * 100 + chz == o->was)) continue;
        char ask[32]; const int k = snprintf(ask, sizeof ask, "pic %d %d", cw, chz); o->was = cw * 100 + chz; o->asked = t; sendto(udp, ask, (size_t)k, MSG_DONTWAIT, (struct sockaddr *)&o->from, sizeof o->from);
      }
    }
    if (esl_up(&ESL) && t - pw_asked < 5 && t >= pw_next && pw_tries < 6) { pw_next = t + 0.5; setting_send(link, "power"); if (pw_t < 0) pw_tries++; }   /* (the ESP32's power monitor while someone asks) */

    for (int k = 1; k < 3; k++) if (pf[k].fd >= 0 && (pf[k].revents & POLLIN)) {   /* standard input, UDP */
      static char in[512], dg[32 + 320 * 240 + 2]; static int in_n; struct sockaddr_in from; socklen_t fl = sizeof from; ssize_t n;
      char *buf = k == 1 ? in : dg; int have = k == 1 ? in_n : 0, cap = k == 1 ? (int)sizeof in : (int)sizeof dg;
      if (k == 1) n = read(0, buf + have, (size_t)(cap - 1 - have));
      else n = recvfrom(udp, buf, (size_t)cap - 1, 0, (struct sockaddr *)&from, &fl);
      if (n == 0 && k == 1) in_fd = -1;                                 /* the end of standard input (a service, /dev/null) */
      if (n <= 0) continue;
      if (k == 2 && n > 32 && !memcmp(dg, "pic1", 4)) {              /* a picture for the flight log (dfb_flow), from this computer only */
        double pt; memcpy(&pt, dg + 4, 8); if (!(pt <= t && pt > t - 1)) pt = t;   /* (its own time, unless that can't be) */
        if (from.sin_addr.s_addr == cam_from.sin_addr.s_addr && from.sin_port == cam_from.sin_port) {
          static double log_next; const double each = 1.0 / (FLOG.pic_hz > 0 ? FLOG.pic_hz : 1);   /* (the log's at its own pace, whatever the page watches at) */
          uint16_t w0; memcpy(&w0, dg + 12, 2);
          if (FLOG.on && w0 == FLOG.pic_w && (pt >= log_next - 0.3 * each || log_next > pt + 2 * each)) { log_next = log_next + each > pt && log_next < pt + each ? log_next + each : pt + each; flog_put(&FLOG, FLOG_PIC, dg + 12, (uint32_t)n - 12, pt); }
          const float m4[4] = { FM.R[0], FM.R[1], FM.R[3], FM.R[4] };
          if (FM.have && FI.rad_px > 0) cam_live_picture(&CAML, LAB.fd, 0, (const uint8_t *)dg + 12, (uint32_t)n - 12, pt, t, FI.rad_px, FI.raw_w, FI.mirror, m4, FM.pos);
        }
        continue;
      }
      if (k == 2 && n > 32 && !memcmp(dg, "pic", 3) && (uint8_t)dg[3] > 128 && (uint8_t)dg[3] < 128 + CAM_N) {   /* another camera's */
        const uint32_t cam = (uint8_t)dg[3] - 128u; cam_other *o = &CAMS[cam]; double pt; memcpy(&pt, dg + 4, 8); if (!(pt <= t && pt > t - 1)) pt = t;
        if (from.sin_addr.s_addr != o->from.sin_addr.s_addr || from.sin_port != o->from.sin_port) continue;
        const double each = 1.0 / (FLOG.pic_hz > 0 ? FLOG.pic_hz : 1); uint16_t w0; memcpy(&w0, dg + 12, 2);
        if (FLOG.on && w0 == FLOG.pic_w && (pt >= o->log_next - 0.3 * each || o->log_next > pt + 2 * each)) { o->log_next = o->log_next + each > pt && o->log_next < pt + each ? o->log_next + each : pt + each; memcpy(dg + 8, &cam, 4); flog_put(&FLOG, FLOG_PIC_CAM, dg + 8, (uint32_t)n - 8, pt); }
        static const float none[4]; cam_live_picture(&CAML, LAB.fd, (int)cam, (const uint8_t *)dg + 12, (uint32_t)n - 12, pt, t, o->rad, o->raw_w, o->mirror, none, none);
        continue;
      }
      have += (int)n; buf[have] = 0;
      if (k == 2 && buf[have - 1] != '\n') buf[have++] = '\n';          /* a datagram is a whole line (or several) */
      char *s = buf, *nl;
      while ((nl = memchr(s, '\n', (size_t)(buf + have - s)))) {      /* one command per line */
        *nl = 0; if (nl > s && nl[-1] == '\r') nl[-1] = 0;
        if (k == 2 && !strncmp(s, "cam ", 4) && cam_other_line(CAMS, s, &from, t)) { s = nl + 1; continue; }
        if (k == 2 && flow_in_reading(&FI, s, t)) {
          cam_from = from; FLOG.cam_t = t;
          if (FLOG.on) {
            const flow_reading *fr = &FI.last;
            const float r[14] = { (float)(t - fr->t), fr->dt, fr->f[0], fr->f[1], fr->q, FM.R[0] * fr->f[0] + FM.R[1] * fr->f[1], FM.R[3] * fr->f[0] + FM.R[4] * fr->f[1],
              FI.tex, FI.resid, FI.mean, FI.exp_ms, FI.gain, FI.proc, FI.rad_px };
            flog_put(&FLOG, FLOG_FLOW, r, sizeof r, t);
          }
          s = nl + 1; continue;
        }   /* (a reading from the camera, dfb_flow: taken, no answer) */
        if (*s) {
          char reply[1000]; reply[0] = 0;
          const unsigned flags = PIR.fc_n ? (unsigned)PIR.fc[RT_T_FLAGS] : 0;
          const int fresh = PIR.fc_n && t - PIR.fc_t < 1, running = fresh && (flags & RT_F_PROGRAM) && !(flags & (RT_F_PANIC | RT_F_STOPPED));
          if (!strncmp(s, "file ", 5) || !strncmp(s, "flowcal", 7)) esl_need(&ESL, t);   /* (an upload; the camera's calibration reads its gyro) */
          if (slp_line(s, t, reply, (int)sizeof reply) || design_line(s, running, t, reply, (int)sizeof reply) || flow_in_command(&FI, s, t, reply, (int)sizeof reply) || space_line(&SPACE, s, t, reply, (int)sizeof reply)) {
          } else if (!strcmp(s, "status")) {
            int kk = snprintf(reply, sizeof reply, "the ESP32 runtime %s", ESL.state == ESL_ASLEEP || ESL.state == ESL_GOING ? "asleep" : ESL.state == ESL_WAKING && PIR.fc_n ? "waking" : !PIR.fc_n ? "not heard yet" : !fresh ? "telemetry stale" : !(flags & RT_F_PROGRAM) ? "online without a program" :
                              flags & RT_F_STOPPED ? "program stopped" : flags & RT_F_PANIC ? "outputs held" : "program running");
            if (PIR.fc_n) {
              const int nout = (int)PIR.fc[RT_T_NOUT];
              kk += snprintf(reply + kk, sizeof reply - (size_t)kk, "; telemetry age %.2f s; step %.0f, loop %.0f us; outputs", t - PIR.fc_t, (double)PIR.fc[RT_T_STEP], (double)PIR.fc[RT_T_LOOP_US]);
              for (int i = 0; i < nout && RT_T_S + RT_S_BASE + i < PIR.fc_n && kk < (int)sizeof reply; i++) kk += snprintf(reply + kk, sizeof reply - (size_t)kk, " %.0f", (double)PIR.fc[RT_T_S + RT_S_BASE + i]);
            }
            if (!fresh && kk < (int)sizeof reply) {   /* not heard: what does come (nothing, or bytes that aren't frames) */
              if (lk_reopens) kk += snprintf(reply + kk, sizeof reply - (size_t)kk, "; port opened again %u times; in its last %.0f s: %lu bytes, %lu frames, %lu damaged", lk_reopens, lk_last_dt, lk_last[0], lk_last[1], lk_last[2]);
              else kk += snprintf(reply + kk, sizeof reply - (size_t)kk, "; in %.0f s: %lu bytes, %lu frames, %lu damaged", t - lk_win, lk_bytes - lk_at[0], lk_good - lk_at[1], lk_bad - lk_at[2]);
            }
            if (lk_stalls && kk < (int)sizeof reply) kk += snprintf(reply + kk, sizeof reply - (size_t)kk, "; the UART stalled %u times", lk_stalls);
            if (lk_bad && kk < (int)sizeof reply) kk += snprintf(reply + kk, sizeof reply - (size_t)kk, "; %lu damaged frames from the ESP32 in all", lk_bad);
            if (kk < (int)sizeof reply) kk += snprintf(reply + kk, sizeof reply - (size_t)kk, "; the Pi's program: %s", !PIR.ready ? "none" : PIR.R.why[0] ? PIR.R.why : "loaded");
            if (kk < (int)sizeof reply && lab_listening(&LAB, t))   /* (who has the lab port: liftlab's control screen leaves a page alone) */
              kk += snprintf(reply + kk, sizeof reply - (size_t)kk, "; LiftLab: %s:%d listens", inet_ntoa(LAB.to.sin_addr), ntohs(LAB.to.sin_port));
            if (kk < (int)sizeof reply) { char rs[200]; tof250_said(&RF, t, rs, (int)sizeof rs); kk += snprintf(reply + kk, sizeof reply - (size_t)kk, "; flow camera %s; %s", FI.n && t - FI.last.t < 1 ? "reading" : "not heard", rs); }
            pw_asked = t;
            if (t - pw_t < 2 && kk < (int)sizeof reply) kk += snprintf(reply + kk, sizeof reply - (size_t)kk, "; %s", pw_said);
            if (t - esp_said_t < 60 && kk < (int)sizeof reply) snprintf(reply + kk, sizeof reply - (size_t)kk, "; the ESP32 said %.0f s ago: %s", t - esp_said_t, esp_said);
          } else if (!strcmp(s, "power")) {
            if (t - pw_t < 2) snprintf(reply, sizeof reply, "%s", pw_said);
            else if (slp_asleep()) snprintf(reply, sizeof reply, "power: the ESP32 is asleep (wake)");
            else snprintf(reply, sizeof reply, pw_tries >= 6 ? "power: the ESP32 doesn't answer \"power\" (its firmware is older than the runtime-only one)" : "power: nothing from the ESP32's power monitor yet (pmon= set? ask again in a second)");
            pw_asked = t;
          } else if (!strcmp(s, "height")) {
            tof250_said(&RF, t, reply, (int)sizeof reply);
          } else if (!strcmp(s, "readout")) {           /* the ESP32's settings, whole, into esp32.txt (fget takes it down) */
            setting_send(link, "show"); ro_n = 0; ro_buf[0] = 0; ro_until = t + 1.5; snprintf(reply, sizeof reply, "readout: asking the ESP32 for its settings");
            ro_k = k; if (k != 1) { ro_to = from; ro_tl = fl; }
          } else if (!strncmp(s, "esp32 ", 6)) {         /* a settings line to the ESP32: its answer comes as a report */
            const char *line = s + 6;
            if (strlen(line) > 126) snprintf(reply, sizeof reply, "esp32 LINE: a settings line of at most 126 characters");
            else if (!strcmp(line, "reboot") && running) snprintf(reply, sizeof reply, "esp32 reboot: not while its program runs (Stop it in the IDE first)");
            else { setting_send(link, line); snprintf(reply, sizeof reply, "to the ESP32: %s (its answer: status, or the log)", line); }
          } else snprintf(reply, sizeof reply, "? status | power | sleep | wake | autosleep on/off/SECONDS | height | flow | flowcal | space | esp32 LINE | readout | wiring | restart | fget NAME");
          if (k == 1) printf("%s\n", reply);
          else if (*reply) sendto(udp, reply, strlen(reply), 0, (struct sockaddr *)&from, fl);
        }
        s = nl + 1;
      }
      if (k == 1) { in_n = (int)(buf + have - s); if (in_n >= (int)sizeof in - 1) in_n = 0; memmove(in, s, (size_t)in_n); }
    }
    if (wq_at < wq_n && t >= wq_next && esl_up(&ESL)) {                    /* the wiring's settings lines to the ESP32, one each 20 ms (its UART's buffer) */
      setting_send(link, wq[wq_at]);
      if (++wq_at == wq_n) printf("wiring: %d lines sent to the ESP32\n", wq_n);
      wq_next = t + 0.02;
    }
    if (ro_until >= 0 && !esl_up(&ESL)) ro_until = t + 1.5;   /* (it wakes first) */
    if (ro_until >= 0 && t >= ro_until) {                  /* readout: what the ESP32 said, kept */
      char e[200], why[96]; ro_until = -1;
      if (!ro_n) snprintf(e, sizeof e, "readout: no answer from the ESP32 (is it connected to the Pi?)");
      else if (file_put("esp32.txt", (const uint8_t *)ro_buf, (uint32_t)ro_n, 0, why, sizeof why)) snprintf(e, sizeof e, "readout: couldn't write esp32.txt: %s", why);
      else snprintf(e, sizeof e, "readout: esp32.txt %d %08x", ro_n, (unsigned)rn_crc32((const uint8_t *)ro_buf, (uint32_t)ro_n));
      printf("%s\n", e);
      if (ro_k != 1 && ro_tl && udp >= 0) sendto(udp, e, strlen(e), 0, (struct sockaddr *)&ro_to, ro_tl);   /* (to who asked: LiftLab's Compare waits for it) */
    }
    if (restart_t >= 0) esl_need(&ESL, t);
    if (restart_t >= 0 && t - restart_t > 1 && (esl_up(&ESL) || t - restart_t > 4)) { printf("restart: asked for; stopping (the service starts it again)\n"); fflush(stdout); steady_done(3); tcflush(link, TCIOFLUSH); exit(75); }   /* (75: a failure to systemd, so restart = on-failure starts it too) */

    {   /* the link's watch: no telemetry this long while it isn't asleep, and the port is opened again (--link-watch) */
      static int tries;   /* this time's */
      const int quiet = ESL.state != ESL_ASLEEP && ESL.state != ESL_GOING && t - ESL.tel_t >= link_watch;
      if (!quiet || link_watch <= 0) {
        if (tries && t - ESL.tel_t < 1) printf("link: the ESP32 heard again (the port opened %d times)\n", tries);
        tries = 0; lk_win = t; lk_mark();
      } else if (t - lk_win >= link_watch) {
        char why[120] = "";
        if (reopen_serial(link, link_dev, baud)) snprintf(why, sizeof why, ": can't (%s), again in %.0f s", strerror(errno), link_watch);
        if (tries++ % 6 == 0) printf("link: no telemetry for %.0f s (%lu bytes, %lu frames, %lu damaged); %s opened again%s\n",
                                    t - lk_win, lk_bytes - lk_at[0], lk_good - lk_at[1], lk_bad - lk_at[2], link_dev, why);
        lk_reopens++; lk_last_dt = t - lk_win; for (int k = 0; k < 3; k++) lk_last[k] = (k ? k == 1 ? lk_good : lk_bad : lk_bytes) - lk_at[k];
        lk_win = t; lk_mark();
      }
    }
    uint8_t rx[512]; ssize_t n = (pf[0].revents & POLLIN) ? read(link, rx, sizeof rx) : 0;
    if (n > 0) lk_bytes += (unsigned long)n;
    for (ssize_t i = 0; i < n; i++) {
      int type = rn_link_feed(&L, rx[i]);
      if (!type) continue;
      if (type < 0) { lk_bad++; continue; }
      lk_good++;
      if (type == RN_LINK_EVENT || type == RN_LINK_REPORT) {   /* its sleep: not the page's to read as the program's words ('Z' says it) */
        char w[160]; const int k = (int)L.len < (int)sizeof w - 1 ? (int)L.len : (int)sizeof w - 1; memcpy(w, L.buf, (size_t)k); w[k] = 0;
        if (esl_said(&ESL, w, t)) { if (!strncmp(w, "awake:", 6)) printf("esp32: %s\n", w); continue; }
      }
      if (type == RN_LINK_RT_TEL && L.len >= RT_T_S * sizeof(float)) { float h[RT_T_S]; memcpy(h, L.buf, sizeof h); esl_heard(&ESL, (unsigned)h[RT_T_FLAGS], h[RT_T_STEP], t); }
      lab_from_esp(&LAB, type, L.buf, L.len, t); log_from_esp(type, L.buf, L.len, t);
      if (type == RN_LINK_RT_TEL) {
        pi_rt_fc(&PIR, L.buf, L.len, t);                   /* (what the Pi's program knows of the flight controller) */
        if (L.len >= (RT_T_S + 4) * sizeof(float)) { float g[3]; memcpy(g, L.buf + (RT_T_S + 1) * 4, sizeof g); flow_in_gyro(&FI, t, g); }   /* (its gyro: the camera's calibration) */
        /* The camera's flow to the ESP32's program while it asks (RT_F_FLOW), on the ESP32's clock: its telemetry's
         * time less how long ago the camera saw it. Not while a program goes out (the UART is busy). */
        if (L.len >= (RT_T_S + RT_S_BASE) * sizeof(float) && !tx_big && !tx_len && FM.have) {
          float hdr[RT_T_S]; memcpy(hdr, L.buf, sizeof hdr);
          static double sent_capture = -1;
          const flow_reading *fr = &FI.last;
          if (((int)hdr[RT_T_FLAGS] & RT_F_FLOW) && FI.n && fr->t > sent_capture && t >= fr->t && t - fr->t < RT_FLOW_MAX_AGE) {
            float range = 0, range_age = 0;
            tof250_latest(&RF, t, 0.3, &range, &range_age);
            rt_flow_frame f = { .stamp = hdr[RT_T_TIME] - (float)(t - fr->t), .duration = fr->dt,
              .rate = { FM.R[0] * fr->f[0] + FM.R[1] * fr->f[1], FM.R[3] * fr->f[0] + FM.R[4] * fr->f[1] },
              .quality = fr->q, .range = range, .range_stamp = hdr[RT_T_TIME] - range_age };
            memcpy(f.offset, FM.pos, sizeof f.offset);
            send_frame(link, RN_LINK_RT_FLOW, &f, sizeof f);
            sent_capture = fr->t;
          }
        }
      }
      if (type == RN_LINK_EVENT || type == RN_LINK_REPORT) {
        char said[sizeof esp_said]; int k = (int)L.len < (int)sizeof said - 1 ? (int)L.len : (int)sizeof said - 1; memcpy(said, L.buf, (size_t)k); said[k] = 0;
        if (type == RN_LINK_REPORT && !strncmp(said, "power:", 6) && t - pw_asked < 5 && !(t < ro_until)) {   /* (the power monitor's, asked for here: kept, not logged) */
          char whole[600]; int m = (int)L.len < (int)sizeof whole - 1 ? (int)L.len : (int)sizeof whole - 1; memcpy(whole, L.buf, (size_t)m); whole[m] = 0;
          power_from_report(whole, pw_said, sizeof pw_said); pw_t = t; continue;
        }
        printf("esp32: %.*s\n", (int)L.len, (char *)L.buf);
        memcpy(esp_said, said, sizeof esp_said); esp_said_t = t;
        if (t < ro_until && type == RN_LINK_REPORT && ro_n + (int)L.len + 1 < (int)sizeof ro_buf) { memcpy(ro_buf + ro_n, L.buf, L.len); ro_n += (int)L.len; ro_buf[ro_n++] = '\n'; ro_buf[ro_n] = 0; }
      }
    }
  }
}
