/*
 * LiftLab on the Raspberry Pi: the navigation, the learning and the health supervisor.
 *
 * The same code the simulator runs for a Pi board (fc/nav_core.c, fc/learn_core.c, fc/super_core.c with the step
 * runner and the Pi's built-in program, rn_builtin_pi.c: the formulas of those three tasks). It talks to the ESP32
 * flight controller over the serial link (rn_link.h):
 *   - navigation (--nav): the ESP32 sends RN_LINK_NAV 100 times a second while guided commands come; for each one this
 *     runs a navigation step and sends a guided command (RN_LINK_CMD, 12 floats): the acceleration wanted and the
 *     heading. If they stop (this program stops, the cable comes out), the ESP32 goes to its failsafe within 0.5 s
 *     and lands. A GPS on its own serial port (NMEA: GGA and RMC, as the NEO-6M sends; a sentence whose checksum
 *     doesn't match is dropped) gives position and velocity; home is where it took off;
 *   - learning and supervisor (--airframe and --pi): it asks for the ESP32's LTEL telemetry (RN_LINK_WANT, twice a
 *     second) and answers with the learning's excitation and model (RN_LINK_EXC, RN_LINK_MODEL) and the
 *     supervisor's settings (RN_LINK_SET). The supervisor's settings also reach the navigation here (it flies home or
 *     lands) and the learning (it rescales what it learned). This Pi has no health sensor drivers yet: the
 *     supervisor works from the flight core's data stream (a failed or weakened motor, a stuck servo, the lift left).
 *
 *   - the pilot's radio and the telemetry (rc_core.h, tlm_core.h): with an ExpressLRS (or Crossfire) receiver on a
 *     serial port here (--crsf /dev/ttyAMA1; CRSF at 420000 baud; --radio elrs,250,4: the link and its settings, here
 *     the packet rate and telemetry ratio; radio_link.h), its channels fly the navigation (the sticks move the target; switches arm, take off, hold, fly home; a
 *     second without channels in flight and it flies home and lands), and this program sends the telemetry of all
 *     the tasks, the ESP32's included (it asks for them: RN_LINK_WANT bit 2), down the radio. With the receiver on
 *     the ESP32 instead, the channels come from it (RN_LINK_RC) and this program sends its tasks' telemetry there
 *     (RN_LINK_TLM) when asked.
 *     Or the Pi's own Wi-Fi (--radio wifi,ap,CHANNEL or wifi,sta; no --crsf): the command module (dfb_ground --radio
 *     wifi --drone PI_ADDRESS) sends the same frames in UDP datagrams to port 14570 (--radio-port N), signed with
 *     the binding phrase (--bind PHRASE, the same at both ends; "liftlab" if not given, with a warning); radio_udp.c
 *     does the receiver's part (fc/plink.h) and the rest is the same. The Wi-Fi network is the OS's business: with
 *     wifi,ap the Pi makes it (hostapd, or NetworkManager: nmcli device wifi hotspot ssid liftlab password ...
 *     channel 6 band bg), with wifi,sta it joins one (nmcli device wifi connect ...). ESP-NOW needs an ESP32 (the
 *     radio on the flight controller's ESP32): refused here.
 *     Or a serial line (--radio serial,BAUD[,half] --crsf /dev/ttyAMA1, or --radio-dev: the same): whatever carries
 *     a UART's bytes to the command module (a laser or LED and a photodiode, fibre transceivers, an infrared pair, a
 *     radio modem in transparent mode, a wire). The packets go framed in the byte stream, signed with --bind's
 *     phrase; radio_pserial.c does the receiver's part (fc/plink.h, fc/pframe.h). half: a line that goes one way at a
 *     time (most radio modems): this end then answers each packet from the command module.
 *     Or an nRF24L01 on the Pi's SPI (--radio nrf24,1000 --nrf-spi /dev/spidev0.0 --nrf-ce 25 --bind PHRASE):
 *     radio_nrf24.c, the compact packet layer (fc/clink.h): this end answers in the module's acknowledgements.
 *   - the cargo (--latch pwm0,gpio17: fc/cargo_core.h): the latches wired to this Pi, a servo on a hardware PWM
 *     channel or an on/off line (latch_hw.c; --latch-us 1000,2000: a servo's pulse closed and open, µs). They start
 *     closed; the radio's LATCH commands (the ground station's buttons) and the text commands open and close them,
 *     and their state goes down the radio with the rest.
 *
 * The pilot's commands are lines of text, on standard input or UDP (port 14560 by default; fly.py or a phone can
 * send them):
 *   arm | disarm | takeoff [height m] | land | goto X Y Z | move VX VY VZ (target velocity, m/s; 0 0 0 stops)
 *   heading DEG | hold | home | status
 *   calibrate | stop | learned | description | keep on | keep off | throw | learning | health
 *   latch N open | latch N close | latch N toggle | latch all open | latches   (with --latch; N from 1)
 *   pickup X Y Z [N]: fly the hook onto a thing whose top is at X Y Z [m] from home, close latch N (1) and climb
 *     (fc/pickup_core.h; --hook DX,DY,DZ: where the hook is from the hub, body axes, 0,0,-0.06 by default)
 *   fleet on | fleet off | fleet: let the fleet program fly it, or not, and what it is doing (fc/fleet.h)
 *   power: what the ESP32's power monitor reads (pmon=: an INA219, INA226 or INA3221), each pack's volts, amps and
 *     the charge used since the ESP32 started (RN_LINK_POWER); in angle mode "status" says it too
 *
 * The fleet program (fc/fleet.h, in the built-in program beside the navigation): it runs here 10 times a second on
 * the peer table the ESP32 sends (RN_LINK_PEER: the other drones it hears over ESP-NOW, peers= on the ESP32; this
 * asks for it with RN_LINK_WANT bit 4) and sends back what it publishes and its messages (RN_LINK_PEER_OUT). The
 * radio's FLEET command (or "fleet on") lets it fly the drone; the sticks, hold, home or a go-to take it back.
 * Positions are shared between drones whose GPS has the same origin: --fleet-origin LAT,LON (degrees), the same on
 * each drone of the fleet (somewhere near where they fly); without it, each GPS's first fix is its origin and the
 * drones can talk but not place each other.
 * (throw: hold it level and arm it first; throw it upward and it flies itself from there.)
 *
 * Build:  sh runner/pi/build.sh
 * Run:    ./dfb_pi --link /dev/serial0 --baud 921600 --nav drone.dnc [--gps /dev/ttyUSB0] [--airframe drone.dfa --pi drone.dlc]
 *                  [--crsf /dev/ttyAMA1 --radio elrs,250,4 | --radio wifi,ap,6 [--bind PHRASE] [--radio-port 14570]
 *                   | --radio serial,115200 --crsf /dev/ttyAMA1 [--bind PHRASE]]
 *                  [--latch pwm0,gpio17 [--latch-us 1000,2000]]
 * While the radio's channels come, they fly it; the text commands are for when there is no radio.
 * --takeoff-height H: the height a take-off climbs to, and home is flown back at [m above home] (default 1.5): an
 *   optical-flow drone flies where its camera reads the floor best (the flight recorder's flow columns show where).
 * --no-navigation (the design's Pi without the Navigation task: a drone with no position sensor, indoors): angle
 * mode. The radio's sticks go to the ESP32 as they are (fc/rc_core.h rc_stick_cmd, as the simulator's receiver board
 * makes them): the sticks lean it and turn it, the throttle's middle holds the height on the barometer. The estimate,
 * the telemetry, the learning and the supervisor run as before; no channels, no command (the ESP32's failsafe lands).
 * Without a radio's channels, the sticks can come as text instead (`sticks ARM THROTTLE [ROLL PITCH YAW]`, `motor N
 * THROTTLE`: the Pi's control panel, liftlab, sends them 20 times a second), each good for half a second.
 * (the files: the simulator's Computers tab -> Export, on the Pi board.)
 */
#define _DEFAULT_SOURCE
#include "autotune_core.h"
#include "autotune_worker.h"
#include "learn_fit_worker.h"
#include "file_rx.h"
#include "fleet.h"
#include "latch_hw.h"
#include "nav_core.h"
#include "radio_link.h"
#include "radio_mux.h"
#include "radio_nrf24.h"
#include "radio_pserial.h"
#include "radio_serial.h"
#include "radio_udp.h"
#include "rn_link.h"
#include "flow_in.h"
#include "rt_core.h"
#include "loop_prof.h"
#include "range_tof250.h"
#include "spin_core.h"
#include "super_core.h"
#include "tlm_crsf.h"
#include "tlm_sources.h"
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <netinet/in.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <termios.h>
#include <time.h>
#include <sys/stat.h>
#include <unistd.h>

extern const uint8_t *const rn_builtin_img;
extern const uint32_t rn_builtin_len;

int serial_custom_baud(int fd, int baud);
#ifndef LOOP_MIN_S
#define LOOP_MIN_S 0.002                 /* the main loop's shortest pass [s] (below) */
#endif
static double now_s(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }

static int open_serial(const char *dev, int baud) {
  int fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) { perror(dev); return -1; }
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

/* ── GPS: NMEA sentences → position (x north, y west, z up) [m] around the first fix, and velocity ── */
typedef struct { int have_origin; double lat0, lon0, alt0, lat, lon, alt; float p[3], v[3]; double t; int fix, sats; char line[128]; int n; } gps_t;
static double nmea_deg(const char *f, const char *hemi) {   /* ddmm.mmmm or dddmm.mmmm */
  double x = atof(f); int d = (int)(x / 100); double v = d + (x - d * 100) / 60;
  return (*hemi == 'S' || *hemi == 'W') ? -v : v;
}
static int split(char *s, char **f, int max) { int n = 0; f[n++] = s; for (; *s && n < max; s++) if (*s == ',' || *s == '*') { *s = 0; f[n++] = s + 1; } return n; }
static int hexv(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1; }
/* the sentence's checksum (after '*', two hex digits: the XOR of what lies between '$' and '*'); one without is refused */
static int nmea_ok(const char *s) {
  int x = 0; const char *p = s; for (; *p && *p != '*'; p++) x ^= (unsigned char)*p;
  if (*p != '*') return 0;
  int h = hexv(p[1]), l = h < 0 ? -1 : hexv(p[2]);
  return l >= 0 && (p[3] == 0 || p[3] == '\r' || p[3] == '\n') && (h << 4 | l) == x;
}
static void gps_line(gps_t *G, char *s) {
  if (!nmea_ok(s)) return;                                    /* (a damaged sentence: a position off by kilometres) */
  char *f[24]; int n = split(s, f, 24);
  if (n > 9 && !strcmp(f[0] + 2, "GGA")) {                   /* time, lat, N/S, lon, E/W, quality, sats, hdop, altitude */
    if (atoi(f[6]) < 1 || !*f[2] || !*f[4]) { G->fix = 0; return; }
    double lat = nmea_deg(f[2], f[3]), lon = nmea_deg(f[4], f[5]), alt = atof(f[9]);
    if (!G->have_origin) { G->lat0 = lat; G->lon0 = lon; G->alt0 = alt; G->have_origin = 1; }
    else if (G->have_origin == 2) { G->alt0 = alt; G->have_origin = 1; }   /* (--fleet-origin: the place given, the height of the first fix) */
    G->lat = lat; G->lon = lon; G->alt = alt; G->sats = atoi(f[7]);
    const double R = 6371000.0, k = M_PI / 180;
    G->p[0] = (float)((lat - G->lat0) * k * R); G->p[1] = (float)(-(lon - G->lon0) * k * R * cos(G->lat0 * k)); G->p[2] = (float)(alt - G->alt0);
    G->fix = 1; G->t = now_s();
  } else if (n > 8 && !strcmp(f[0] + 2, "RMC") && *f[2] == 'A') {   /* speed over ground [knots], course [deg] */
    double v = atof(f[7]) * 0.514444, c = atof(f[8]) * M_PI / 180;
    G->v[0] = (float)(v * cos(c)); G->v[1] = (float)(-v * sin(c)); G->v[2] = 0;
  }
}
static void gps_read(gps_t *G, int fd) {
  char b[256]; ssize_t n = read(fd, b, sizeof b);
  for (ssize_t i = 0; i < n; i++) {
    if (b[i] == '$') G->n = 0;
    if (b[i] == '\n' || b[i] == '\r') { if (G->n > 6) { G->line[G->n] = 0; gps_line(G, G->line + 1); } G->n = 0; }
    else if (G->n < (int)sizeof G->line - 1) G->line[G->n++] = b[i];
  }
}

/* ── the pilot ── */
typedef struct { int arm, fly, landing; nav_sp sp; } pilot_t;
static float takeoff_h = 1.5f;   /* --takeoff-height: where a take-off (the radio's fly switch, the text takeoff) climbs to */
static void pilot_line(pilot_t *P, nav_state *N, const nav_out *o, char *s, char *reply, size_t rn) {
  float a, b, c; reply[0] = 0;
  if (!strncmp(s, "arm", 3)) {
    if (N->landed) { nav_land_reset(N); P->fly = 0; P->landing = 0; P->sp.fly = 0; }   /* it landed by itself, and is disarmed: it may fly again */
    P->arm = 1; snprintf(reply, rn, "arming");
  }
  else if (!strncmp(s, "disarm", 6)) { P->arm = 0; P->fly = 0; snprintf(reply, rn, "disarmed"); }
  else if (!strncmp(s, "takeoff", 7)) {
    float h = takeoff_h; sscanf(s + 7, "%f", &h);
    if (!P->arm) snprintf(reply, rn, "arm first");
    else { P->fly = 1; P->landing = 0; P->sp.target[0] = o->p[0]; P->sp.target[1] = o->p[1]; P->sp.target[2] = h; P->sp.fly = 1; snprintf(reply, rn, "taking off to %.1f m", h); }
  }
  else if (!strncmp(s, "land", 4)) { P->landing = 1; memset(P->sp.vref, 0, sizeof P->sp.vref); snprintf(reply, rn, "landing"); }
  else if (sscanf(s, "goto %f %f %f", &a, &b, &c) == 3) { P->sp.target[0] = a; P->sp.target[1] = b; P->sp.target[2] = c; memset(P->sp.vref, 0, sizeof P->sp.vref); snprintf(reply, rn, "going to %.1f %.1f %.1f", a, b, c); }
  else if (sscanf(s, "move %f %f %f", &a, &b, &c) == 3) { P->sp.vref[0] = a; P->sp.vref[1] = b; P->sp.vref[2] = c; snprintf(reply, rn, "moving"); }
  else if (sscanf(s, "heading %f", &a) == 1) { P->sp.heading = a * (float)M_PI / 180; snprintf(reply, rn, "heading %.0f", a); }
  else if (!strncmp(s, "hold", 4)) { memcpy(P->sp.target, o->p, sizeof P->sp.target); memset(P->sp.vref, 0, sizeof P->sp.vref); snprintf(reply, rn, "holding"); }
  else if (!strncmp(s, "home", 4)) { P->sp.target[0] = P->sp.target[1] = 0; memset(P->sp.vref, 0, sizeof P->sp.vref); snprintf(reply, rn, "going home"); }
  else if (!strncmp(s, "status", 6)) snprintf(reply, rn, "%s; at %.2f %.2f %.2f, speed %.2f %.2f %.2f%s", P->fly ? "flying" : P->arm ? "armed" : "disarmed", o->p[0], o->p[1], o->p[2], o->v[0], o->v[1], o->v[2], o->ready ? "" : "; position not settled yet");
  else snprintf(reply, rn, "? arm | disarm | takeoff [h] | land | goto x y z | move vx vy vz | heading deg | hold | home | status | calibrate | stop | learned | description | keep on | keep off | throw | learning | health");
}
/* The learning's and the supervisor's commands. Returns 1 if it was one of theirs. */
static int task_line(learn_state *L, int have_learn, super_state *S, int have_super, pilot_t *P, const nav_out *o, char *s, char *reply, size_t rn) {
  static const struct { const char *w; int c; } cmds[] = { { "calibrate", LN_CMD_CALIBRATE }, { "stop", LN_CMD_STOP }, { "learned", LN_CMD_USE_LEARNED },
    { "description", LN_CMD_USE_DESC }, { "keep on", LN_CMD_KEEP_ON }, { "keep off", LN_CMD_KEEP_OFF }, { "throw", LN_CMD_THROW } };
  for (unsigned i = 0; i < sizeof cmds / sizeof *cmds; i++) if (!strncmp(s, cmds[i].w, strlen(cmds[i].w))) {
    if (!have_learn) { snprintf(reply, rn, "the learning isn't running (start with --airframe and --pi)"); return 1; }
    if (cmds[i].c == LN_CMD_THROW) {
      if (!P->arm) { snprintf(reply, rn, "arm first, holding it level"); return 1; }
      P->fly = 1; P->landing = 0;                   /* the navigation flies it once it has caught itself (there: see main) */
      memcpy(P->sp.target, o->p, sizeof P->sp.target); memset(P->sp.vref, 0, sizeof P->sp.vref);
    }
    learn_command(L, cmds[i].c);
    if (cmds[i].c == LN_CMD_CALIBRATE && L->cal) snprintf(reply, rn, "calibrating: about %.0f s of tests while it hovers (\"stop\" ends it)", (double)L->total);
    else if (L->msg[0]) snprintf(reply, rn, "%s", L->msg);
    else snprintf(reply, rn, "ok");
    return 1;
  }
  if (!strncmp(s, "learning", 8)) {
    if (!have_learn) snprintf(reply, rn, "the learning isn't running");
    else if (L->cal) snprintf(reply, rn, "calibrating: %.0f%% done", (double)(L->total > 0 ? 100 * L->cal_t / L->total : 0));
    else snprintf(reply, rn, "%s%s", L->use_learned ? "on the learned model. " : "on the description. ", L->msg);
    return 1;
  }
  if (!strncmp(s, "health", 6)) {
    if (!have_super) { snprintf(reply, rn, "the supervisor isn't running"); return 1; }
    const char *mode[] = { "normal", "careful", "returning home", "landing" }; char why[96]; super_why_mode(S, why, sizeof why);
    int k = snprintf(reply, rn, "%s%s%s; lift margin %.2fx", mode[S->mode & 3], why[0] ? ": " : "", why, (double)S->margin);
    for (int i = 0; i < S->nlog && i < 3 && k < (int)rn; i++) k += snprintf(reply + k, rn - k, " | %.1f s %s", S->log[i].t, S->log[i].text);
    return 1;
  }
  return 0;
}
/* The cargo's commands (with --latch). Returns 1 if it was one of them. */
static int cargo_line(cargo_state *C, latch_out *out, char *s, char *reply, size_t rn) {
  if (strncmp(s, "latch", 5)) return 0;
  if (!C->n) { snprintf(reply, rn, "no latches (start with --latch pwm0,gpio17)"); return 1; }
  if (!strncmp(s, "latches", 7)) {
    int k = 0; for (int i = 0; i < C->n && k < (int)rn; i++) { int b = cargo_bits(C, i); k += snprintf(reply + k, rn - k, "%slatch %d (%s): %s%s", i ? "; " : "", i + 1, latch_hw_name(&out[i]), b & 1 ? "closed" : "open", b & 4 ? ", moving" : ""); }
    return 1;
  }
  char which[16], act[16]; int i;
  if (sscanf(s + 5, "%15s %15s", which, act) != 2) { snprintf(reply, rn, "latch N open | close | toggle, latch all open, latches"); return 1; }
  int a = !strcmp(act, "open") ? CG_OPEN : !strcmp(act, "close") ? CG_CLOSE : !strcmp(act, "toggle") ? CG_TOGGLE : -1;
  int l = !strcmp(which, "all") ? CG_ALL : sscanf(which, "%d", &i) == 1 ? i - 1 : -2;
  int e = a < 0 ? -2 : l == -2 ? -1 : cargo_command(C, l, a, "text");
  if (e) snprintf(reply, rn, e == -1 ? "no latch %s (1 to %d, or all)" : "%s? open, close or toggle", e == -1 ? which : act, C->n);
  else snprintf(reply, rn, "%s", C->msg);
  return 1;
}

#define ARENA_CAP 131072
#define CODE_CAP 65536
static float arenas_[3][ARENA_CAP], pools_[3][8192];
static int32_t codes_[3][CODE_CAP];
static uint8_t *read_file(const char *path, uint32_t *n) {
  FILE *f = fopen(path, "rb"); if (!f) { perror(path); return 0; }
  static uint8_t bufs[3][16384]; static int k; uint8_t *b = bufs[k++ % 3];
  *n = (uint32_t)fread(b, 1, sizeof bufs[0], f); fclose(f); return b;
}
#include "serial_tx.h"
#include "lab_tap.h"   /* the FC lab (fc-lab.html): fast telemetry out, formula programs in */
#include "pi_rt.h"    /* the project's pi(): the Pi's own program, beside the ESP32's tick */
static pi_rt PIR;
static int pir_load(const uint8_t *img, uint32_t n, const uint8_t *lay, uint32_t ln, char *why, int wn) { return pi_rt_load(&PIR, img, n, lay, ln, why, wn); }
static int pir_knobs(int link, const uint8_t *p, uint32_t n, double t) { return pi_rt_knobs(&PIR, link, p, n, t); }
static int pir_ctl(const uint8_t *p, uint32_t n) { return pi_rt_ctl(&PIR, p, n); }
static void pir_unload(void) { pi_rt_unload(&PIR); }
#include "mqtt_min.h"
/* The link over MQTT (--link mqtt://HOST[:PORT][/PREFIX]): what comes on PREFIX/link/from-fc is gathered here each pass
 * (with where each message starts, so a frame cut short by a reconnect isn't joined to the next), and frames go out on
 * PREFIX/link/to-fc, one a message. */
static mq_client link_mq; static char mq_to[112], mq_from[112];
static uint8_t mq_txb[65536], mq_rx[65536]; static uint32_t mq_rx_n, mq_starts[64]; static int mq_nstart;
static void mq_begin(void *c, uint32_t len) { (void)c; (void)len; if (mq_nstart < 64) mq_starts[mq_nstart++] = mq_rx_n; }
static void mq_bytes(void *c, const uint8_t *b, int n) { (void)c; if (mq_rx_n + (uint32_t)n > sizeof mq_rx) n = (int)(sizeof mq_rx - mq_rx_n); memcpy(mq_rx + mq_rx_n, b, (size_t)n); mq_rx_n += (uint32_t)n; }
static void mq_say(void *c, const char *s) { (void)c; printf("%s\n", s); fflush(stdout); }
static int mq_send(const uint8_t *fr, uint32_t n) { return mq_publish(&link_mq, mq_to, fr, n, now_s()); }
/* A frame made here, straight out (the guided commands): over MQTT as one message, or to the UART. */
static void link_raw(int fd, const uint8_t *fr, uint32_t len) {
  if (link_publish) link_publish(fr, len);
  else if (tx_big || tx_len) tx_enqueue(fd, fr, len);   /* (behind a large frame or a frame's tail: never in the middle of one) */
  else { if (tx_tap) tx_tap(fr, len); if (write(fd, fr, len) < 0 && errno != EAGAIN) perror("link"); }
}

/* One link's end here (radio_io.h), as set; dev: its port (a serial line, an ExpressLRS receiver). 0: it didn't
 * open (said why). said: what it is, for the start line. */
static radio_io *open_link(const rlink_cfg *L, const char *dev, const char *nrf_spi, int nrf_ce, int radio_port, const char **bind_phrase, char *said, int sn) {
  char d[32]; rlink_describe(L, d, sizeof d);
  if (L->kind != RLINK_ELRS && !*bind_phrase) { *bind_phrase = "liftlab"; fprintf(stderr, "warning: no --bind PHRASE: using the default phrase \"liftlab\": give both ends a phrase of their own\n"); }
  if (L->kind == RLINK_NRF24) { snprintf(said, (size_t)sn, "an nRF24L01 (%s) on %s, CE GPIO %d", d, nrf_spi, nrf_ce); return radio_nrf24_open(PLINK_DRONE, L, nrf_spi, nrf_ce, *bind_phrase, "nRF24L01"); }
  if (L->kind == RLINK_SERIAL) { snprintf(said, (size_t)sn, "a serial line (%s) on %s", d, dev); return radio_pserial_open(PLINK_DRONE, dev, L, *bind_phrase, "serial line"); }
  if (L->kind == RLINK_WIFI) { snprintf(said, (size_t)sn, "Wi-Fi (%s), UDP port %d", d, radio_port); return radio_udp_open(PLINK_DRONE, 0, radio_port, *bind_phrase, "Wi-Fi radio"); }
  snprintf(said, (size_t)sn, "an ExpressLRS receiver on %s", dev); return radio_serial_open(dev, CRSF_BAUD, "ExpressLRS receiver (serial)");
}

/* The design's files from LiftLab (its drone card's Upload design: file_rx.h, up the radio as text commands) into
 * this folder (the working directory: the suite's design/), and on to the ESP32 (docs/pi-suite.md):
 *   file NAME SIZE CRC, fd OFF DATA, file end   a file (file_rx.h); the same one already here: it says so, and
 *                         nothing comes. A file written keeps the one before as NAME.old
 *   wiring [NAME]         the settings lines in NAME (wiring.txt) to the ESP32, one each 20 ms, then save: it takes
 *                         them at its next start (esp32 reboot). Lines that would cut this link stay as they are
 *                         (link_uart, baud); disarmed only
 *   airframe [NAME]       the airframe in NAME (--airframe's, or drone.dfa) to the ESP32, checked here first; the
 *                         ESP32 checks it against its wiring, keeps it in flash and says so; disarmed only
 *   restart               dfb_pi stops, and its service starts it again with this folder's files; disarmed only
 * And the other way, for LiftLab's Compare with the drone (file_rx.h, files down):
 *   readout               asks the ESP32 for its settings (show) and keeps its whole answer as esp32.txt here; says
 *                         "readout: esp32.txt SIZE CRC" when it has it
 *   fget NAME [OFF [N]]   a file of this folder down the radio: its size and CRC, or N pieces from OFF */
static file_rx FRX;
static char wq[96][128]; static int wq_n, wq_at; static double wq_next, wq_quiet = -1e9;   /* settings lines on their way to the ESP32 */
static double restart_t = -1;
static const char *const KEEP_KEYS[] = { "link_uart", "baud" };   /* the Pi's own link to the ESP32: not over itself */
/* a file of this folder, whole (malloc'd; free it), quietly: 0 if it isn't here or is over FILE_RX_MAX */
static uint8_t *file_load(const char *name, uint32_t *n) {
  FILE *f = fopen(name, "rb"); if (!f) return 0;
  uint8_t *b = malloc(FILE_RX_MAX + 1); size_t k = b ? fread(b, 1, FILE_RX_MAX + 1, f) : 0; fclose(f);
  if (!b || k > FILE_RX_MAX) { free(b); return 0; }
  *n = (uint32_t)k; return b;
}
/* The CRC-32 of any data that ends in its own CRC-32 (little-endian, as the design's .dfa, .dnc and .dlc files do):
 * all such files have it, so for them the size and CRC can't say "the same". */
#define CRC32_RESIDUE 0x2144DF1Cu
/* the file's size and CRC-32, if it's here */
static int file_here(const char *name, uint32_t *size, uint32_t *crc) {
  uint32_t n; uint8_t *b = file_load(name, &n); if (!b) return 0;
  *size = n; *crc = rn_crc32(b, n); free(b); return 1;
}
static int file_put(const char *name, const uint8_t *b, uint32_t n, char *why, int wn) {
  char part[64], old[64]; snprintf(part, sizeof part, "%s.part", name); snprintf(old, sizeof old, "%s.old", name);
  FILE *f = fopen(part, "wb");
  if (!f || fwrite(b, 1, n, f) != n || fflush(f) || fsync(fileno(f))) { snprintf(why, (size_t)wn, "%s", strerror(errno)); if (f) fclose(f); remove(part); return -1; }
  fclose(f);
  if (!access(name, F_OK) && rename(name, old)) { snprintf(why, (size_t)wn, "%s", strerror(errno)); remove(part); return -1; }
  if (rename(part, name)) { snprintf(why, (size_t)wn, "%s", strerror(errno)); return -1; }
  return 0;
}
/* The rope spin test (spin_core.h): each motor's yaw effect from the airframe (its sign: which way its drag turns
 * the drone), set where the airframe is loaded. */
static float mot_yaw[FC_MAX_MOTORS];
static spin_state SPN;
static lift_state LFT;                           /* the rope lift test (spin_core.h) */
static void mot_yaw_from(const fc_airframe *A) { for (int i = 0; i < A->n_motors && i < FC_MAX_MOTORS; i++) mot_yaw[i] = A->mot[i].cols[0][5]; }
/* One of these commands: 1 (reply filled), or 0. armed: the ESP32 says it's armed. */
static nav_state *map_nav;   /* the navigation, for a map file that comes (design_line) */
static int design_line(const char *s, int link, int armed, const char *af_path, int *n_mot, char mot_name[][16], double t, char *reply, int rn) {
  char name[FILE_RX_NAME + 1]; uint32_t size, crc, hs, hc;
  if (file_rx_begins(s, name, &size, &crc) && file_rx_name_ok(name) && file_here(name, &hs, &hc) && hs == size && hc == crc && crc != CRC32_RESIDUE) {
    FRX.active = 0; snprintf(reply, (size_t)rn, "file %s: the same is here already", name); return 1;
  }
  int r = file_rx_line(&FRX, s, reply, rn);
  if (r == 2) {
    char why[96];
    if (file_put(FRX.name, FRX.buf, FRX.size, why, sizeof why)) snprintf(reply, (size_t)rn, "file %s: couldn't write it: %s", FRX.name, why);
    else snprintf(reply, (size_t)rn, "file %s: saved, %u bytes", FRX.name, (unsigned)FRX.size);
    if (!strcmp(FRX.name, "map.dmp") && map_nav) { char r[160]; nav_map_load(map_nav, FRX.buf, FRX.size, r, sizeof r); size_t k = strlen(reply); snprintf(reply + k, (size_t)rn > k ? (size_t)rn - k : 0, "; %s", r); }   /* (the navigation takes it) */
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
    if (armed) { snprintf(reply, (size_t)rn, "wiring: disarm first"); return 1; }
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
    wq_next = t; wq_quiet = t + 0.02 * wq_n + 2;
    snprintf(reply, (size_t)rn, "wiring: %d settings lines to the ESP32, then save%s%s%s%s; it uses them after esp32 reboot", lines,
             *kept ? " (kept as they are: " : "", kept, *kept ? ")" : "", bad ? " (skipped lines that aren't KEY=VALUE)" : "");
    return 1;
  }
  if (!strncmp(s, "airframe", 8) && (!s[8] || s[8] == ' ')) {
    a = s + 8; while (*a == ' ') a++; if (!*a) a = af_path ? af_path : "drone.dfa";
    if (armed) { snprintf(reply, (size_t)rn, "airframe: disarm first"); return 1; }
    if (link_publish) { snprintf(reply, (size_t)rn, "airframe: the ESP32 takes airframes by its UART, not MQTT"); return 1; }
    uint32_t n; uint8_t *b = file_load(a, &n);
    if (!b) { snprintf(reply, (size_t)rn, "airframe: no %s here (send it first)", a); return 1; }
    static fc_state AFS;
    if (n > 4096 || fc_airframe_load(&AFS, b, n)) { snprintf(reply, (size_t)rn, "airframe %s: not one the flight controller takes: %s", a, n > 4096 ? "over 4096 bytes" : AFS.why); free(b); return 1; }
    static uint8_t fr[4096 + 64]; uint32_t len = rn_link_frame(fr, sizeof fr, RN_LINK_AIRFRAME, b, n); free(b);
    if (!len) { snprintf(reply, (size_t)rn, "airframe: couldn't frame it"); return 1; }
    link_raw(link, fr, len);
    *n_mot = AFS.A.n_motors; for (int i = 0; i < *n_mot; i++) snprintf(mot_name[i], 16, "%s", AFS.A.mot[i].name); mot_yaw_from(&AFS.A);
    snprintf(reply, (size_t)rn, "airframe %s: %d motors, %d servos, to the ESP32 (it says when it has it)", a, AFS.A.n_motors, AFS.A.n_joints);
    return 1;
  }
  if (!strcmp(s, "restart")) {
    if (armed) { snprintf(reply, (size_t)rn, "restart: disarm first"); return 1; }
    restart_t = t; snprintf(reply, (size_t)rn, "restart: dfb_pi stops in a second; its service starts it again with this folder's files");
    return 1;
  }
  return 0;
}

static void tuning_send(void *ctx, uint8_t type, const float *p, int n) {
  send_frame(*(int *)ctx, type, p, (uint32_t)n * 4);
}
#include "tuning_store.h"

/* Angle mode's sticks as text, for the control panel (liftlab) and tests: what the radio's sticks would say, renewed
 * more often than every half second by whoever sends them (stop, and nothing goes: the ESP32's failsafe).
 *   sticks ARM THROTTLE [ROLL PITCH YAW]   arm 0/1, throttle 0..1 (its middle holds the height), the rest −1..1
 *   motor N THROTTLE                       a motor test, disarmed: motor N (1, 2, ... in the airframe's order)
 *   motors T1 T2 ...                       several at once, each at its own throttle (0 still, idle the flight core's
 *                                          idle), as RN_LINK_BENCH_TEST; motors join and leave as the line changes
 *                                          (the same line again within the half second: renewed, no answer)
 *   motor tests also go while the radio's channels come with its arm switch off (LiftLab connected: Tune →
 *   Motor thrust); arming ends them. The sticks stay the radio's while its channels come.
 *   motor off, sticks 0 0                  disarmed, nothing spinning (a test needs this between two motors)
 *   sticks off                             stop sending
 *   spintest BASE STEP [HALF], spintest stop, spintest     the rope spin test (spin_core.h), disarmed: how quickly
 *                                          the motors answer; spintest alone says how it goes, and its result
 *   lifttest BASE TOP [RATE STEP], lifttest stop, lifttest the rope lift test: the throttle that lifts it off the
 *                                          rope, then short pulses above it, each read as thrust over weight */
/* The ESP32's power monitor (RN_LINK_POWER: per channel what it watches, volts, amps, mAh) as text: "power: motors'
 * pack 3.95 V 2.10 A 120 mAh, second pack 3.88 V 0.62 A 40 mAh" (the channels in use). */
static void power_said(const float *pw, char *out, size_t n) {
  static const char *const what[] = { "", "motors' pack", "second pack", "other" };
  size_t k = (size_t)snprintf(out, n, "power:"); int any = 0;
  for (int c = 0; c < 3 && k < n; c++) {
    const int u = (int)pw[4 * c];
    if (u < 1 || u > 3) continue;
    k += (size_t)snprintf(out + k, n - k, "%s channel %d %s %.2f V %.2f A %.0f mAh", any++ ? "," : "", c + 1, what[u], (double)pw[4 * c + 1], (double)pw[4 * c + 2], (double)pw[4 * c + 3]);
  }
  if (!any) snprintf(out, n, "power: no channel in use");
}
static const char *stick_test_said(const float *c) { static char b[32]; if (c[5] < 0) return ""; snprintf(b, sizeof b, ", motor %d test at %.2f", (int)c[5] + 1, (double)c[6]); return b; }
static const char *bench_said(const float *b, int n) {
  static char o[200]; size_t k = 0; o[0] = 0;
  for (int i = 0; i < n && k < sizeof o; i++) if (b[i] > 0) k += (size_t)snprintf(o + k, sizeof o - k, "%s%d at %.2f", k ? ", " : "", i + 1, (double)b[i]);
  return o;
}
#define TXT_STICK_S 0.5                    /* text sticks and motor tests last this long after the last line [s] */
static void stick_line(const char *s, int angle_mode, int radio_has_it, int radio_armed, int n_mot, char (*names)[16], float *c, double *ct, float *bench, int *bench_n, double t, int fc_flying, char *reply, size_t rn) {
  float a[5] = { 0, 0, 0, 0, 0 }; int motor = s[0] == 'm', multi = !strncmp(s, "motors", 6);
  const char *arg = s + (multi ? 6 : motor ? 5 : 6); while (*arg == ' ') arg++;
  /* (a motor test needs it disarmed, not the sticks: on the ground the navigation holds nothing, and the test itself
   * hands it to the sticks while it runs) */
  if (!angle_mode && !(motor && !fc_flying)) { snprintf(reply, rn, "%s: only while the sticks fly it (the fly switch off, or angle mode); now the navigation holds its position (arm, takeoff, land, ...)", motor ? "motor" : "sticks"); return; }
  /* With the radio's channels coming, a motor test still goes while its pilot is disarmed (LiftLab's Motor thrust
   * test, connected: its own channels keep coming); arming takes it back. The sticks stay the radio's. */
  if (radio_has_it && (!motor || radio_armed)) { snprintf(reply, rn, "%s: the radio's pilot has it (its channels come%s); nothing taken from here", motor ? "motor" : "sticks", motor ? ", armed" : ""); return; }
  if (!strcmp(arg, "off") && !motor) { *ct = -1e9; *bench_n = 0; snprintf(reply, rn, "sticks: off, nothing sent (the ESP32's failsafe: disarmed on the ground, else it lands)"); return; }
  if (multi) {
    float b[FC_MAX_MOTORS] = { 0 }; int n = 0, any = 0, used = 0; char tok[16]; const char *p = arg;
    if (!*arg) { snprintf(reply, rn, "motors T1 T2 ... (one each, in the airframe's order: 0 still, idle %.2f, up to 1), or motors off", (double)FC_IDLE); return; }
    if (strcmp(arg, "off")) {
      while (sscanf(p, "%15s%n", tok, &used) == 1) {
        float v; char *e;
        if (n >= FC_MAX_MOTORS || (n_mot && n >= n_mot)) { snprintf(reply, rn, "motors: this airframe has %d motors", n_mot ? n_mot : FC_MAX_MOTORS); return; }
        if (!strcmp(tok, "idle")) v = FC_IDLE;
        else { v = strtof(tok, &e); if (*e || !isfinite(v)) { snprintf(reply, rn, "motors: %s isn't a throttle (0 to 1, or idle)", tok); return; } }
        b[n++] = v < 0 ? 0 : v > 1 ? 1 : v; any |= b[n - 1] > 0; p += used;
      }
    }
    if (any && fc_flying) { snprintf(reply, rn, "motors: not while it's armed (a test disarms it); disarm first"); return; }
    const int again = any && *bench_n == n && t - *ct < TXT_STICK_S && !memcmp(bench, b, sizeof(float) * (size_t)n);   /* (the same test renewed: no answer) */
    float z[7] = { 0, 0, 0, 0, 0, -1, 0 }; memcpy(c, z, sizeof z); *ct = t;
    if (!any) { *bench_n = 0; snprintf(reply, rn, "motor test: off"); return; }
    memcpy(bench, b, sizeof b); *bench_n = n;
    if (again) { reply[0] = 0; return; }
    snprintf(reply, rn, "motor test: %s (idle is %.2f)", bench_said(b, n), (double)FC_IDLE);
    return;
  }
  *bench_n = 0;
  if (motor) {
    int k = 0;
    if (!strcmp(arg, "off")) { float z[7] = { 0, 0, 0, 0, 0, -1, 0 }; memcpy(c, z, sizeof z); *ct = t; snprintf(reply, rn, "motor test: off"); return; }
    if (sscanf(arg, "%d %f", &k, &a[0]) != 2 || !isfinite(a[0])) { snprintf(reply, rn, "motor N THROTTLE (N from 1%s), or motor off", n_mot ? "" : "; this dfb_pi has no --airframe to check N against"); return; }
    if (k < 1 || (n_mot && k > n_mot) || k > FC_MAX_MOTORS) { snprintf(reply, rn, "motor: %d isn't one of this airframe's %d motors", k, n_mot); return; }
    if (fc_flying) { snprintf(reply, rn, "motor: not while it's armed (a test disarms it); disarm first"); return; }
    float z[7] = { 0, 0, 0, 0, 0, (float)(k - 1), a[0] < 0 ? 0 : a[0] > 1 ? 1 : a[0] };
    const int again = t - *ct < TXT_STICK_S && c[5] == z[5] && c[6] == z[6];   /* (the same test renewed, as a held button sends it: no answer) */
    memcpy(c, z, sizeof z); *ct = t;
    if (again) { reply[0] = 0; return; }
    snprintf(reply, rn, "motor test: %d%s%s%s at %.2f", k, names ? " (" : "", names ? names[k - 1] : "", names ? ")" : "", (double)z[6]);
    return;
  }
  int n = sscanf(arg, "%f %f %f %f %f", &a[0], &a[1], &a[2], &a[3], &a[4]);
  if (n != 2 && n != 5) { snprintf(reply, rn, "sticks ARM THROTTLE [ROLL PITCH YAW] (arm 0/1, throttle 0..1, the rest -1..1), sticks off; motor N THROTTLE, motor off"); return; }
  for (int i = 0; i < 5; i++) if (!isfinite(a[i])) { snprintf(reply, rn, "sticks: numbers, please"); return; }
  #define CL_(x, lo, hi) ((x) < (lo) ? (lo) : (x) > (hi) ? (hi) : (x))
  float z[7] = { a[0] > 0.5f ? 1.0f : 0.0f, CL_(a[2], -1, 1), CL_(a[3], -1, 1), CL_(a[4], -1, 1), CL_(a[1], 0, 1), -1, 0 };
  #undef CL_
  memcpy(c, z, sizeof z); *ct = t;
  snprintf(reply, rn, "sticks: arm %s, throttle %.2f, roll %+.2f, pitch %+.2f, yaw %+.2f", z[0] > 0 ? "on" : "off", (double)z[4], (double)z[1], (double)z[2], (double)z[3]);
}
int main(int argc, char **argv) {
  /* Read-only survey tap. No listener or congested receiver can block the control loop. */
  int survey_fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
  struct sockaddr_in survey_addr = { .sin_family = AF_INET, .sin_port = htons(14681),
                                     .sin_addr.s_addr = htonl(INADDR_LOOPBACK) };
  const char *tuning_path = 0;
  const char *mqtt_id = "liftlab-pi";
  const char *link_dev = "/dev/serial0", *gps_dev = 0, *cfg_path = 0, *af_path = 0, *pi_path = 0, *crsf_dev = 0, *range_spec = 0; int baud = 921600, gps_baud = 9600, port = 14560, lab_port = LAB_PORT, no_learn = 0, no_super = 0, no_nav = 0;
  rlink_cfg RL, RL2; rlink_default(&RL); rlink_default(&RL2); int two = 0; const char *dev2 = 0; const char *bind_phrase = 0, *nrf_spi = "/dev/spidev0.0"; int nrf_ce = 25; int radio_port = RLINK_UDP_PORT; const char *latch_spec = 0; int us_closed = 1000, us_open = 2000; float hook[3] = { 0, 0, -0.06f };
  double origin[2] = { 0, 0 }; int have_origin = 0;
  for (int i = 1; i < argc; i++) {
    if (!strcmp(argv[i], "--no-learning")) { no_learn = 1; continue; }
    if (!strcmp(argv[i], "--no-supervisor")) { no_super = 1; continue; }
    if (!strcmp(argv[i], "--no-navigation")) { no_nav = 1; continue; }
    if (!strcmp(argv[i], "--takeoff-height") && i + 1 < argc) { takeoff_h = (float)atof(argv[++i]); if (!(takeoff_h >= 0.2f && takeoff_h <= 15)) { fprintf(stderr, "--takeoff-height: 0.2 to 15 m\n"); return 2; } continue; }
    if (i + 1 >= argc) break;
    if (!strcmp(argv[i], "--link")) link_dev = argv[++i]; else if (!strcmp(argv[i], "--mqtt-id")) mqtt_id = argv[++i]; else if (!strcmp(argv[i], "--baud")) baud = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--gps")) gps_dev = argv[++i]; else if (!strcmp(argv[i], "--gps-baud")) gps_baud = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--nav") || !strcmp(argv[i], "--config")) cfg_path = argv[++i]; else if (!strcmp(argv[i], "--port")) port = atoi(argv[++i]); else if (!strcmp(argv[i], "--lab-port")) lab_port = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--tuning"))
      tuning_path = argv[++i];
    else if (!strcmp(argv[i], "--airframe")) af_path = argv[++i]; else if (!strcmp(argv[i], "--pi")) pi_path = argv[++i];
    else if (!strcmp(argv[i], "--crsf") || !strcmp(argv[i], "--radio-dev")) crsf_dev = argv[++i]; else if (!strcmp(argv[i], "--radio") || !strcmp(argv[i], "--elrs")) { char err[120]; if (rlink_parse(&RL, argv[++i], err, sizeof err)) { fprintf(stderr, "%s: %s\n", argv[i - 1], err); return 2; } }
    else if (!strcmp(argv[i], "--radio2")) { char err[120]; if (rlink_parse(&RL2, argv[++i], err, sizeof err)) { fprintf(stderr, "--radio2: %s\n", err); return 2; } two = 1; }
    else if (!strcmp(argv[i], "--radio2-dev")) dev2 = argv[++i];
    else if (!strcmp(argv[i], "--bind")) bind_phrase = argv[++i]; else if (!strcmp(argv[i], "--nrf-spi")) nrf_spi = argv[++i]; else if (!strcmp(argv[i], "--nrf-ce")) nrf_ce = atoi(argv[++i]); else if (!strcmp(argv[i], "--radio-port")) radio_port = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--hook")) sscanf(argv[++i], "%f,%f,%f", &hook[0], &hook[1], &hook[2]);
    else if (!strcmp(argv[i], "--fleet-origin")) { if (sscanf(argv[++i], "%lf,%lf", &origin[0], &origin[1]) != 2 || fabs(origin[0]) > 90 || fabs(origin[1]) > 180) { fprintf(stderr, "--fleet-origin LAT,LON: degrees\n"); return 2; } have_origin = 1; }
    else if (!strcmp(argv[i], "--latch")) latch_spec = argv[++i]; else if (!strcmp(argv[i], "--latch-us")) sscanf(argv[++i], "%d,%d", &us_closed, &us_open);
    else if (!strcmp(argv[i], "--range")) range_spec = argv[++i];
  }
  static tof250_pi RF;                   /* the downward rangefinder on this Pi's I²C (range_tof250.h), beside the flow camera */
  if (range_spec && tof250_parse(&RF, range_spec)) { fprintf(stderr, "%s\n", RF.why); return 2; }
  if (!cfg_path) { fprintf(stderr, "usage: dfb_pi --nav drone.dnc [--airframe drone.dfa --pi drone.dlc] [--no-learning] [--no-supervisor] [--no-navigation]\n"
    "              [--link /dev/serial0 | --link mqtt://BROKER[:1883][/PREFIX] [--mqtt-id liftlab-pi]] [--baud 921600] [--gps /dev/ttyUSB0] [--port 14560] [--lab-port 14562 (0: off)]\n"
    "              [--crsf /dev/ttyAMA1 --radio elrs,250,4 | --radio wifi,ap,CHANNEL|wifi,sta [--bind PHRASE] [--radio-port 14570]\n"
    "               | --radio serial,BAUD[,half] --radio-dev /dev/ttyAMA1 [--bind PHRASE]\n"
    "               | --radio nrf24,250|1000|2000 [--nrf-spi /dev/spidev0.0] [--nrf-ce 25] [--bind PHRASE]]\n"
    "              [--radio2 KIND,... [--radio2-dev DEV]] (a second link at once, as --radio: both carry; e.g. --radio2 serial,57600,up --radio2-dev /dev/ttyUSB1)\n"
    "              [--latch pwm0,gpio17 (or dry) --latch-us 1000,2000] [--fleet-origin LAT,LON] [--range tof250:/dev/i2c-1:0x52]\n"
    "(the pilot's commands go through the navigation, so it always runs; the learning and the supervisor need the airframe and the Pi config;\n"
    "  --no-navigation: angle mode, the radio's sticks straight to the ESP32, for a drone without a position sensor)\n"
    "--range: a downward rangefinder on this Pi's I2C, beside the flow camera (dfb_flow): the height above the ground\n"
    "radio: an ExpressLRS receiver on a serial port (--crsf), or this Pi's Wi-Fi (--radio wifi,...: UDP; the Pi makes the network\n"
    "  (wifi,ap: hostapd or NetworkManager, on that channel) or joins one (wifi,sta), as the OS is set up; --bind: the same phrase\n"
    "  as the command module's), or a serial line to the command module (--radio serial,BAUD: a laser, fibre, infrared, a radio\n"
    "  modem, a wire; half: one way at a time), or none here (the receiver on the ESP32). ESP-NOW needs an ESP32: not on a Pi.\n"); return 2; }
  if (RL.kind == RLINK_BLE) { fprintf(stderr, "--radio ble: Bluetooth LE needs an ESP32-S3 or C3 on the drone (radio=ble there), the command module an ESP32 too\n"); return 2; }
  if (RL.kind == RLINK_ESPNOW) { fprintf(stderr, "--radio espnow: ESP-NOW needs an ESP32: put the radio on the flight controller's ESP32 (radio=espnow,... there), or use --radio wifi,ap,CHANNEL for the Pi's own Wi-Fi\n"); return 2; }
  if (RL.kind == RLINK_WIFI && crsf_dev) { fprintf(stderr, "--crsf is an ExpressLRS receiver's port: with --radio wifi the radio is this Pi's Wi-Fi (no --crsf)\n"); return 2; }
  if (RL.kind == RLINK_ELRS && bind_phrase) fprintf(stderr, "--bind is for the packet links (wifi, serial): an ExpressLRS receiver has its own binding phrase\n");
  if (RL.kind == RLINK_SERIAL && !crsf_dev) { fprintf(stderr, "--radio serial,...: say which port the line is on (--radio-dev /dev/ttyAMA1, or /dev/ttyUSB0 for a USB adapter)\n"); return 2; }
  if (!two && !rlink_up(&RL)) { fprintf(stderr, "--radio serial,...,down carries nothing up: the drone would get no channels (as a second link, --radio2, it can)\n"); return 2; }
  if (two) {
    char err[160];
    if (RL2.kind == RLINK_BLE || RL2.kind == RLINK_ESPNOW) { fprintf(stderr, "--radio2: %s needs an ESP32\n", rlink_names[RL2.kind]); return 2; }
    if (RL.kind == RLINK_ELRS && !crsf_dev) { fprintf(stderr, "--radio2: the first link (--radio) must be here too (--crsf for an ExpressLRS receiver)\n"); return 2; }
    if (rlink_pair_ok(&RL, &RL2, 0, err, sizeof err)) { fprintf(stderr, "--radio2: %s\n", err); return 2; }
    if ((RL2.kind == RLINK_SERIAL || RL2.kind == RLINK_ELRS) && !dev2) { fprintf(stderr, "--radio2 %s: say which port it is on (--radio2-dev /dev/ttyUSB1)\n", rlink_names[RL2.kind]); return 2; }
    if (dev2 && crsf_dev && !strcmp(dev2, crsf_dev)) { fprintf(stderr, "--radio2-dev: the same port as the first link's\n"); return 2; }
  }

  setvbuf(stdout, NULL, _IOLBF, 0);   /* a line at a time, also into a pipe or a log file */
  static rn_host H; static nav_state N; static learn_state LS; static super_state SS;
  float *arenas[3] = { arenas_[0], arenas_[1], arenas_[2] }, *pools[3] = { pools_[0], pools_[1], pools_[2] };
  int32_t *codes[3] = { codes_[0], codes_[1], codes_[2] };
  int e = rn_host_init(&H, rn_builtin_img, rn_builtin_len, arenas, ARENA_CAP, codes, CODE_CAP, pools, 8192);
  if (e) { fprintf(stderr, "flight program didn't load (%d)\n", e); return 1; }
  if (nav_init(&N, &H)) { fprintf(stderr, "%s\n", N.why); return 1; }
  { uint32_t n; uint8_t *blob = read_file(cfg_path, &n); if (!blob) return 1;
    if (nav_config_load(&N, blob, n)) { fprintf(stderr, "%s\n", N.why); return 1; } }
  static map_grid MAP; nav_map_attach(&N, &MAP); map_nav = &N;   /* the navigation's map (docs/map-navigation.md): map.dmp here, or sent up */
  { uint32_t n; uint8_t *b = file_load("map.dmp", &n); if (b) { char r[200]; nav_map_load(&N, b, n, r, sizeof r); printf("%s (map.dmp)\n", r); free(b); } }
  static fleet_state FL; int have_fleet = !fleet_init(&FL, &H);   /* the fleet program (fleet.h): beside the navigation */
  if (!have_fleet) printf("%s\n", FL.msg);
  FL.said = 0;
  int have_learn = 0, have_super = 0;
  if (af_path && pi_path) {
    uint32_t na, np; uint8_t *af = read_file(af_path, &na), *pc = read_file(pi_path, &np); if (!af || !pc) return 1;
    if (!no_learn) { if (learn_init(&LS, &H) || learn_config_load(&LS, pc, np) || learn_airframe(&LS, af, na)) fprintf(stderr, "learning: %s\n", LS.msg); else have_learn = 1; }
    if (!no_super) { if (super_init(&SS, &H) || super_config_load(&SS, pc, np) || super_airframe(&SS, af, na)) fprintf(stderr, "supervisor: %s\n", SS.why_text); else have_super = 1; }
  } else if (af_path || pi_path) fprintf(stderr, "the learning and the supervisor need both --airframe and --pi\n");
  static learn_fit_worker LFW; if (have_learn) learn_fit_worker_init(&LFW, &LS, rn_builtin_img, rn_builtin_len);   /* the calibration's fits, off the main loop */

  static cargo_state CG; static latch_out LO[CG_MAX]; uint32_t cg_drive = 0, cg_said = 0;
  if (latch_spec) {                                                  /* the latches: each closed to start with */
    char spec[128], err[160]; snprintf(spec, sizeof spec, "%s", latch_spec); int n = 0;
    if (us_closed < 500 || us_closed > 2500 || us_open < 500 || us_open > 2500) { fprintf(stderr, "--latch-us: pulses from 500 to 2500 µs\n"); return 2; }
    for (char *tok = strtok(spec, ","); tok && n < CG_MAX; tok = strtok(0, ","), n++)
      if (latch_hw_open(&LO[n], tok, 1, us_closed, us_open, err, sizeof err)) { fprintf(stderr, "latch %d: %s\n", n + 1, err); return 1; }
    cargo_init(&CG, n, (1u << n) - 1, 0); cg_drive = cargo_drive(&CG); cg_said = CG.nmsg;
  }
  int link = -1;
  if (!strncmp(link_dev, "mqtt://", 7)) {           /* the flight controller through an MQTT broker (Wi-Fi, Ethernet, a USB adapter) */
    char host[64], prefix[64]; int mport;
    if (mq_parse_url(link_dev, host, sizeof host, &mport, prefix, sizeof prefix)) { fprintf(stderr, "--link mqtt://HOST[:PORT][/PREFIX]: can't read %s\n", link_dev); return 2; }
    mq_link_topics(prefix, mq_to, sizeof mq_to, mq_from, sizeof mq_from);
    mq_init(&link_mq, host, mport, mqtt_id, mq_from, mq_txb, sizeof mq_txb);
    link_mq.on_begin = mq_begin; link_mq.on_bytes = mq_bytes; link_mq.on_say = mq_say; link_publish = mq_send;
    printf("link: MQTT broker %s:%d as %s; to the flight controller on %s, from it on %s\n", host, mport, mqtt_id, mq_to, mq_from);
  } else { link = open_serial(link_dev, baud); if (link < 0) return 1; }
  static autotune_state AT;
  static autotune_worker AW;
  autotune_init(&AT, &N, &LS, &SS, tuning_send, &link);
  uint32_t tune_airframe = 0, tune_nav = 0;
  int n_mot = 0; static char mot_name[FC_MAX_MOTORS][16];   /* the airframe's motors (--airframe), for the test commands */
  float saved_gains[12];
  int restore_tuning = 0;
  double restore_at = 0;
  if (af_path) {
    uint32_t k;
    uint8_t *a = read_file(af_path, &k);
    if (a) {
      tune_airframe = k >= 4 ? rn_crc32(a, k - 4) : 0;
      static fc_state AFS; if (!fc_airframe_load(&AFS, a, k)) { n_mot = AFS.A.n_motors; for (int i = 0; i < n_mot; i++) snprintf(mot_name[i], sizeof mot_name[i], "%s", AFS.A.mot[i].name); mot_yaw_from(&AFS.A); }
    }
  }
  {
    uint32_t k;
    uint8_t *a = read_file(cfg_path, &k);
    if (a) {
      tune_nav = k >= 4 ? rn_crc32(a, k - 4) : 0;
    }
  }
  if (tuning_path && (!have_learn || !have_super || baud < 460800)) {
    fprintf(stderr, "--tuning requires learning/supervisor and a flight UART at 460800 baud or faster\n");
    return 2;
  }
  if (tuning_path && access(tuning_path, F_OK) == 0) {
    if (tuning_file(tuning_path, saved_gains, tune_airframe, tune_nav, 0)) {
      fprintf(stderr, "tuning file invalid or belongs to another design\n");
      return 1;
    }
    restore_tuning = 1;
  }

  int crsf = -1;
  radio_io *R = 0;                                  /* the pilot's radio link's bytes (radio_io.h) */
  int packets = rlink_packets(&RL) || rlink_compact(&RL) || two;          /* a packet link (or two links): R does the receiver's part, read() every pass drives it */
  char radio_said[320];
  if (RL.kind != RLINK_ELRS || crsf_dev) { R = open_link(&RL, crsf_dev, nrf_spi, nrf_ce, radio_port, &bind_phrase, radio_said, sizeof radio_said); if (!R) return 1; crsf = R->fd; }
  else snprintf(radio_said, sizeof radio_said, "on the ESP32, if it has one");
  if (two) {                                                         /* a second link at once (fc/radio_mux.h): both as one */
    char said2[160]; radio_io *R2 = open_link(&RL2, dev2, nrf_spi, nrf_ce, radio_port, &bind_phrase, said2, sizeof said2); if (!R2) return 1;
    radio_io *M = radio_mux_open(R, &RL, R2, &RL2, LMUX_DRONE, now_s); if (!M) { fprintf(stderr, "no memory for two links\n"); return 1; }
    R = M; crsf = -1; size_t k = strlen(radio_said); snprintf(radio_said + k, sizeof radio_said - k, " + %s", said2);
  }
  const int radio_here = R != 0;                    /* (the radio's end here: its fd may be −1, an nRF24L01's or two links') */
  static tlm_store TS; static tlm_watch TW; static rc_input RCI; static crsf_parser CP; static rc_pilot RP;
  tlm_init(&TS); tlm_watch_init(&TW); rc_pilot_init(&RP); RP.takeoff_h = takeoff_h;
  double tlm_want = -10, next_pub = 0, next_radio = 0, next_pack = 0; nav_sp last_sp; memset(&last_sp, 0, sizeof last_sp);
  int gps = gps_dev ? open_serial(gps_dev, gps_baud) : -1;
  int udp = socket(AF_INET, SOCK_DGRAM, 0);
  struct sockaddr_in addr = { .sin_family = AF_INET, .sin_port = htons((uint16_t)port), .sin_addr.s_addr = htonl(INADDR_ANY) };
  if (udp >= 0 && bind(udp, (struct sockaddr *)&addr, sizeof addr)) { perror("udp"); close(udp); udp = -1; }
  static lab_tap LAB; lab_open(&LAB, lab_port, (uint32_t)baud, !link_publish); lab_tapped = &LAB; tx_tap = lab_tx_tap;   /* the FC lab (lab_tap.h) */
  lab_pi_load = pir_load; lab_pi_knobs = pir_knobs; lab_pi_ctl = pir_ctl; lab_pi_unload = pir_unload;   /* and the Pi's own program (pi_rt.h) */
  if (LAB.fd >= 0) printf("FC lab: UDP port %d (fc-lab.html through wifi_bridge.py)\n", lab_port);
  fcntl(0, F_SETFL, fcntl(0, F_GETFL) | O_NONBLOCK);
  printf("navigation: %s, link %s at %d, GPS %s, commands on stdin%s; learning %s, supervisor %s; radio %s; latches %d\n", N.why, link_dev, baud, gps_dev ? gps_dev : "none", udp >= 0 ? " and UDP" : "",
         have_learn ? "on" : "off", have_super ? "on" : "off", radio_said, CG.n);
  if (no_nav) printf("angle mode (--no-navigation): %s\n", radio_here ? "the radio's sticks go to the ESP32 as they are; the throttle's middle holds the height" : "no radio here to take sticks from: the ESP32's own receiver flies it, or nothing does");

  static uint8_t rxbuf[9216]; rn_link L; rn_link_init(&L, rxbuf, sizeof rxbuf);   /* (the runtime's traces are up to 8 KB) */
  gps_t G; memset(&G, 0, sizeof G);
  if (have_origin) { G.lat0 = origin[0]; G.lon0 = origin[1]; G.have_origin = 2; }
  pilot_t P; memset(&P, 0, sizeof P);
  nav_out o; memset(&o, 0, sizeof o);
  double last_nav = 0, last_send = 0, last_fix_t = 0, last_want = 0, fc_state_t = 0, t_start = now_s(); float fc_state = 0;
  /* Angle mode's sticks from a text command (`sticks`, `motor`: the control panel, a test): the 7 floats of a pilot's
   * command, good for TXT_STICK_S from when they came; the radio's channels win while they come. */
  static float txt_stick[7]; double txt_stick_t = -1e9;
  static float txt_bench[FC_MAX_MOTORS]; int txt_bench_n = 0;   /* `motors`: several at once, sent instead of the sticks */
  static float tl[36]; double tl_t = -1e9;          /* the ESP32's last telemetry (RN_LINK_TELEM, flight.c) */
  struct {
    double received;
    float stamp, state, alpha[3], motor[FC_MAX_MOTORS];
    int motors;
  } mix_sample = { .received = -1e9 };
  static float pw[12]; double pw_t = -1e9;          /* its power monitor's (RN_LINK_POWER) */
  static char esp_said[160]; double esp_said_t = -1e9;   /* what the ESP32 said last (an event or a report): status shows it */
  static char ro_buf[4096]; int ro_n = 0; double ro_until = -1;   /* readout: the ESP32's answer to show, gathered for esp32.txt */
  int in_control = 0;   /* this program flies it: the drone was on the ground when we started, or a pilot (radio, text) took over since */ uint32_t seen_log = 0;
  int in_fd = 0, nav_got = 0; float nav_v[16];
  static rc_who WHO; int sticks = 1;   /* who flies it (rc_core.h rc_who): the sticks as in angle mode (from the start: a
                                        * restart in the air passes the radio's sticks on), or the navigation */
  static loop_prof LP; loop_prof_init(&LP);   /* where the main loop's processor time goes: the command cpu (loop_prof.h) */
  static flow_in FI; flow_in_init(&FI);   /* the downward camera's optical flow: dfb_flow's readings to the command port (flow_in.h) */
  static pickup_state PKt; pickup_init(&PKt); uint32_t pk_seen[2] = { 0, 0 };   /* a pickup from a text command (the radio's is in RP) */
  for (;;) {
    struct pollfd pf[5] = { { link_publish ? link_mq.fd : link, POLLIN, 0 }, { gps, POLLIN, 0 }, { in_fd, POLLIN, 0 }, { udp, POLLIN, 0 }, { crsf, POLLIN, 0 } };
    loop_prof_at(&LP, LP_WAIT);
    {   /* one pass every LOOP_MIN_S at most: at 921600 baud the flight core's bytes are nearly always there, and a pass for
         * each few of them spent most of the processor checking everything for nothing (cpu). Between passes they wait in
         * the kernel's buffer (~180 bytes in 2 ms); a frame waits 2 ms at most */
      static double pass_t; double gap = now_s() - pass_t;
      if (gap >= 0 && gap < LOOP_MIN_S) { struct timespec ts = { 0, (long)((LOOP_MIN_S - gap) * 1e9) }; nanosleep(&ts, NULL); }
      poll(pf, 5, 5); pass_t = now_s();
    }
    loop_prof_at(&LP, LP_IO);
    double t = now_s();
    { long was = RF.n; tof250_poll(&RF, t);                         /* (one short I²C transfer at most) */
      if (RF.n != was && survey_fd >= 0) {                          /* each reading for Room Survey too (survey/pi_drone_camera.py,
                                                                     * 127.0.0.1:14683): asked, read [ns], the raw value, big-endian */
        uint8_t rp[20]; uint64_t a0 = RF.ask_ns, a1 = RF.read_ns; int32_t rv = RF.raw;
        for (int i = 0; i < 8; i++) { rp[i] = (uint8_t)(a0 >> (56 - 8 * i)); rp[8 + i] = (uint8_t)(a1 >> (56 - 8 * i)); }
        for (int i = 0; i < 4; i++) rp[16 + i] = (uint8_t)((uint32_t)rv >> (24 - 8 * i));
        struct sockaddr_in ra = survey_addr; ra.sin_port = htons(14683);
        sendto(survey_fd, rp, sizeof rp, MSG_DONTWAIT, (struct sockaddr *)&ra, sizeof ra);
      } }
    flush_link(link);
    lab_poll(&LAB, link, t);
    if (PIR.ready) {   /* the Pi's own program (pi_rt.h): the camera's flow in the body's axes (the navigation's calibration), the rangefinder */
      static rt_pi_in PI_IN; static double flow_seen = -1; rt_pi_in *I = &PI_IN;
      const flow_reading *fr = &FI.last;
      I->have_flow = FI.n > 0 && (N.C.refs & 4) && N.C.flow_R[8] > 0.999f && t >= fr->t && t - fr->t < 0.5;
      if (I->have_flow) {
        const float *m = N.C.flow_R;
        I->flow_rate[0] = m[0] * fr->f[0] + m[1] * fr->f[1]; I->flow_rate[1] = m[3] * fr->f[0] + m[4] * fr->f[1];
        I->flow_q = fr->q; I->flow_age = (float)(t - fr->t); I->flow_new = fr->t != flow_seen; flow_seen = fr->t;
        memcpy(I->flow_off, N.C.flow_pos, sizeof I->flow_off);
      }
      float rg = 0, ra = 0; I->have_range = tof250_latest(&RF, t, 0.3, &rg, &ra) && rg > 0; I->range = I->have_range ? rg : 0;
      I->flow_range = I->have_range ? rg : 0;
      pi_rt_poll(&PIR, link, &LAB, I, t);
    }
    {   /* the Pi's own sensors for the FC lab (lab_tap.h LAB_PI): the rangefinder, the flow camera, the navigation */
      static double lab_pi_t;
      if (lab_listening(&LAB, t) && t - lab_pi_t >= 0.02) {
        lab_pi_t = t; const int nav_on = last_nav > 0 && t - last_nav < 0.3;
        const float s[LAB_PI_N] = {
          range_spec ? 1.0f : 0.0f, RF.range, RF.t > 0 ? (float)(t - RF.t) : -1.0f,
          FI.n > 0 ? 1.0f : 0.0f, FI.last.f[0], FI.last.f[1], FI.last.q, FI.n ? (float)(t - FI.t_rx) : -1.0f,
          FI.tex, FI.resid, FI.mean, FI.exp_ms, FI.gain,
          (float)nav_on, o.p[0], o.p[1], o.p[2], o.v[0], o.v[1], o.v[2], (float)o.pos_ok, (float)N.seen,
          nav_on && nav_v[13] > 0.5f ? nav_v[12] : NAN, o.target[0], o.target[1], o.target[2],
          (float)sticks, (float)P.arm, (float)P.fly, (float)P.landing, t - txt_stick_t < TXT_STICK_S ? 1.0f : 0.0f, P.sp.heading };
        lab_record(&LAB, LAB_PI, s, sizeof s, t, 0);
      }
      static double lab_model_t; static char lab_said[sizeof LS.msg];
      if (lab_listening(&LAB, t) && t - lab_model_t >= 1.0) {   /* the airframe and the learning's models (lab_tap.h LAB_MODEL) */
        lab_model_t = t;
        const fc_airframe *A = &LS.FA.A; const int nm = have_learn ? A->n_motors : 0;
        float m[LAB_MODEL_HEAD + LAB_MODEL_PER * FC_MAX_MOTORS]; int k = 0;
        m[k++] = 1; m[k++] = (float)have_learn; m[k++] = (float)nm; m[k++] = A->m;
        for (int i = 0; i < 9; i++) m[k++] = A->J[i];
        for (int i = 0; i < 3; i++) m[k++] = A->axis[i];
        for (int i = 0; i < 3; i++) m[k++] = A->imu_pos[i];
        m[k++] = (float)LS.use_learned; m[k++] = (float)LS.prior_desc; m[k++] = (float)LS.cal; m[k++] = (float)LS.have_fit;
        m[k++] = LS.fit_force; m[k++] = LS.fit_rot; m[k++] = LS.desc_force; m[k++] = LS.desc_rot;
        m[k++] = (float)LS.adapt_updates; m[k++] = (float)LS.adapt_rollbacks; m[k++] = (float)LS.frames;
        char names[FC_MAX_MOTORS * 17]; int nk = 0;
        for (int i = 0; i < nm && i < FC_MAX_MOTORS; i++) {
          const int c = LS.col0[i];
          m[k++] = (float)LS.nb[i];
          for (int r = 0; r < 6; r++) m[k++] = c >= 0 && c < LN_IN ? LS.prior[r][c] : 0;
          for (int r = 0; r < 6; r++) m[k++] = c >= 0 && c < LN_IN ? LS.flyB[r][c] : 0;
          m[k++] = A->mot[i].bend; m[k++] = LS.m_tau[i]; m[k++] = LS.m_curve[i]; m[k++] = (float)LS.m_meas[i]; m[k++] = LS.m_eff[i];
          nk += snprintf(names + nk, sizeof names - (size_t)nk, "%s%.16s", i ? "\n" : "", A->mot[i].name);
        }
        lab_record(&LAB, LAB_MODEL, m, (uint32_t)k * 4, t, 0);
        if (nm) lab_record(&LAB, LAB_NAMES, names, (uint32_t)nk, t, 0);
        if (have_learn && LS.msg[0] && (strcmp(LS.msg, lab_said) || (long)t % 5 == 0)) { snprintf(lab_said, sizeof lab_said, "%s", LS.msg); lab_record(&LAB, LAB_LEARN, LS.msg, (uint32_t)strnlen(LS.msg, sizeof LS.msg), t, 0); }
      }
    }
    if (tx_failed) {
      fprintf(stderr, "flight UART stalled; stopping companion\n");
      return 1;
    }
    if (have_learn && have_super)
      autotune_guard(&AT, t, P.arm, &P.sp, &o, last_nav,
                     pickup_active(&PKt) || pickup_active(&RP.pk) || FL.engaged || baud < 460800 || !G.fix || t-G.t>2);
    if (restore_tuning) {
      if (!restore_at)
        restore_at = t;
      if (t - restore_at > 3) {
        fprintf(stderr, "saved tuning restore timed out; refusing to fly with "
                        "unconfirmed gains\n");
        return 1;
      }
    }
    autotune_work_poll(&AW, &AT);
    if (have_learn) learn_fit_poll(&LFW, &LS);
    static unsigned at_events;
    if (AT.events != at_events) {
      at_events = AT.events;
      printf("autotune: %s\n", AT.message);
    }

    loop_prof_at(&LP, LP_RADIO);
    if (R && (packets || (pf[4].revents & POLLIN))) for (int more = 1; more;) {   /* (a packet link: every pass, it sends its packets from there) */
      uint8_t b[512]; int n = R->read(R, b, sizeof b, 0); for (int i = 0; i < n; i++) tlm_crsf_input(&CP, b[i], &RCI, t);
      more = n == (int)sizeof b;
    }
    if (gps >= 0 && (pf[1].revents & POLLIN)) gps_read(&G, gps);
    loop_prof_at(&LP, LP_CMD);
    static uint32_t text_seen; static double radio_text_t = -1e9;   /* the radio's text commands (rc_core.h RC_CMD_TEXT): the last taken, when */
    if (RCI.text_n - text_seen > RC_TEXTQ) text_seen = RCI.text_n - RC_TEXTQ;   /* (more came at once than are kept: the oldest are gone) */
    for (int k = 2; k < 5; k++) if (k == 4 ? RCI.text_n != text_seen : pf[k].fd >= 0 && (pf[k].revents & POLLIN)) {   /* the pilot: standard input, UDP, the radio's text (one a pass, in turn) */
      static char in[512]; static int in_n; char dg[512]; struct sockaddr_in from; socklen_t fl = sizeof from; ssize_t n;
      char *buf = k == 2 ? in : dg; int have = k == 2 ? in_n : 0, cap = k == 2 ? (int)sizeof in : (int)sizeof dg;
      if (k == 2) n = read(0, buf + have, (size_t)(cap - 1 - have));
      else if (k == 3) n = recvfrom(udp, buf, (size_t)cap - 1, 0, (struct sockaddr *)&from, &fl);
      else {
        const char *rt = rc_text_at(&RCI, ++text_seen); radio_text_t = t; n = snprintf(dg, sizeof dg, "%s", rt ? rt : "");
        if (strncmp(dg, "fd ", 3)) printf("radio text: %s\n", dg);   /* (a file's pieces: not each in the log) */
      }
      if (n == 0 && k == 2) in_fd = -1;                                 /* the end of standard input (a service, /dev/null): no more of it */
      if (n <= 0) continue;
      have += (int)n; buf[have] = 0;
      if (k >= 3 && buf[have - 1] != '\n') buf[have++] = '\n';            /* a datagram (or the radio's text) is a whole line (or several) */
      char *s = buf, *nl;
      while ((nl = memchr(s, '\n', (size_t)(buf + have - s)))) {      /* one command per line */
        *nl = 0; if (nl > s && nl[-1] == '\r') nl[-1] = 0;
        if (k == 3) { loop_prof_in(&LP, LP_FLOWIN); int fr_ = flow_in_reading(&FI, s, t); loop_prof_out(&LP); if (fr_) { s = nl + 1; continue; } }   /* a reading from the camera (dfb_flow): taken, no answer */
        if (*s) {
          char reply[1000]; float px, py, pz; int pl = 1;
          int design = design_line(s, link, fc_state_t > 0 && t - fc_state_t < 1 && (fc_state == FC_ARMED || fc_state == FC_FAILSAFE), af_path, &n_mot, mot_name, t, reply, sizeof reply);
          const int runtime_status = !strcmp(s, "status") && PIR.fc_n && PIR.fc_t >= fc_state_t;
          if (runtime_status) {
            const unsigned flags = (unsigned)PIR.fc[RT_T_FLAGS];
            const char *state = t - PIR.fc_t >= 1 ? "telemetry stale" : !(flags & RT_F_PROGRAM) ? "online without a program" :
                                flags & RT_F_STOPPED ? "program stopped" : flags & RT_F_PANIC ? "outputs held" : "program running";
            snprintf(reply, sizeof reply, "the ESP32 runtime %s; telemetry age %.2f s", state, t - PIR.fc_t);
            if (t - esp_said_t < 60) {
              size_t end = strlen(reply);
              snprintf(reply + end, sizeof reply - end, "; the ESP32 said %.0f s ago: %s", t - esp_said_t, esp_said);
            }
            design = 1;
          }
          if (!design) design = flow_in_command(&FI, s, t, reply, (int)sizeof reply);   /* flow, flowcal: the camera's (no pilot's command) */
          if (!design) design = nav_map_command(&N, s, t, reply, (int)sizeof reply);   /* mapfix, mapanchor, mapguard, map: the navigation's map (a fix's time on this computer's clock: its pictures' and its range readings') */
          if (!design && (!strcmp(s, "cpu") || !strcmp(s, "cpu off"))) { loop_prof_said(&LP, s + 3 + (s[3] == ' '), LP_CMD, reply, sizeof reply); design = 1; }   /* where the processor time goes (loop_prof.h) */
          if (!design && !strcmp(s, "height")) {             /* the height's sources side by side, and what the navigation fused */
            int kk = 0; char rs[200]; tof250_said(&RF, t, rs, (int)sizeof rs);
            kk += snprintf(reply + kk, sizeof reply - (size_t)kk, "%s; barometer %s", rs, nav_v[13] > 0.5f && t - last_nav < 1 ? "" : "not heard");
            if (nav_v[13] > 0.5f && t - last_nav < 1) kk += snprintf(reply + kk, sizeof reply - (size_t)kk, "%.2f m (its own zero)", (double)nav_v[12]);
            if (t - last_nav < 1 && N.have_pa) snprintf(reply + kk, sizeof reply - (size_t)kk, "; navigation's estimate: %.2f m above %s, rising %+.2f m/s; position %+.2f %+.2f m from %s, speed %+.2f %+.2f m/s; references heard: %s%s%s",
                                         (double)N.pa[2], N.seen & 4 ? "the ground under it (the rangefinder's)" : "the barometer's zero", (double)o.v[2], (double)(o.have_home ? o.p[0] : N.pa[0]), (double)(o.have_home ? o.p[1] : N.pa[1]), o.have_home ? "home" : "where it started (before takeoff: carry it and watch)", (double)o.v[0], (double)o.v[1],
                                         N.seen & 1 ? "barometer " : "", N.seen & 2 ? "GPS " : "", N.seen & 4 ? "rangefinder/flow" : "");
            else snprintf(reply + kk, sizeof reply - (size_t)kk, "; navigation: not stepping (the ESP32 sends what it steps on only while a pilot's sticks come: LiftLab connected, or the panel's control screen)");
            design = 1;
          }
          if (!design && strncmp(s, "autotune", 8) && strcmp(s, "status") && strcmp(s, "learning") &&
              strcmp(s, "health") && strcmp(s, "latches") && strcmp(s, "fleet") && strcmp(s, "power"))
            autotune_stop(&AT, "stopped: another pilot/learning command; "
                               "previous gains restored");
          if (design) {
          } else if (restore_tuning &&
              (!strncmp(s, "arm", 3) || !strncmp(s, "takeoff", 7) || !strncmp(s, "autotune", 8)))
            snprintf(reply, sizeof reply, "wait for saved tuning restoration; inspect the service log");
          else if (!strcmp(s, "autotune save")) {
            if (!tuning_path)
              snprintf(reply, sizeof reply,
                       "start dfb_pi with --tuning drone.dft to save verified "
                       "gains");
            else if (!autotune_save_ready(&AT))
              snprintf(reply, sizeof reply, "verify gains before saving");
            else
              snprintf(reply, sizeof reply,
                       tuning_file(tuning_path, AT.current, tune_airframe, tune_nav, 1)
                           ? "could not save tuning; previous file retained"
                           : "verified tuning saved for this design");
          } else if (!strcmp(s, "power")) {               /* the ESP32's power monitor: each pack's volts, amps, mAh */
            if (t - pw_t < 2) power_said(pw, reply, sizeof reply);
            else snprintf(reply, sizeof reply, "power: nothing from the ESP32's power monitor (pmon= set? flight firmware with wiring version 18?)");
          } else if (autotune_command(&AT, s, reply, sizeof reply)) {
          } else if (!strncmp(s, "fleet", 5) && (!s[5] || s[5] == ' ')) { /* the fleet program: on, off, or
                                                                             what it does */
            const char *a = s + 5; while (*a == ' ') a++;
            if (!strcmp(a, "on") || !strcmp(a, "off")) {
              if (rc_link_ok(&RCI, t)) snprintf(reply, sizeof reply, "fleet: the radio has it: its FLEET command (the ground station's)");
              else { fleet_engage(&FL, a[1] == 'n', &N, &o, "asked"); FL.said = 0; snprintf(reply, sizeof reply, "%s", FL.msg[0] ? FL.msg : "fleet program off"); in_control = 1; }
            } else snprintf(reply, sizeof reply, "fleet program: %s; %s; target %.1f %.1f %.1f; publishes %d values; messages %u sent, %u in; %u runs, %u failed",
                            have_fleet ? "in the program" : "none", FL.engaged ? "flying it" : "not flying it", FL.go_p[0], FL.go_p[1], FL.go_p[2], FL.npub, (unsigned)FL.sent, (unsigned)FL.got, (unsigned)FL.calls, (unsigned)FL.fails);
          } else if (!strcmp(s, "readout")) {            /* the ESP32's settings, whole, into esp32.txt (fget takes it down) */
            uint8_t fr[64]; uint32_t len = rn_link_frame(fr, sizeof fr, RN_LINK_SETTING, (const uint8_t *)"show", 4);
            if (!len) snprintf(reply, sizeof reply, "readout: couldn't frame it");
            else { link_raw(link, fr, len); ro_n = 0; ro_buf[0] = 0; ro_until = t + 1.5; snprintf(reply, sizeof reply, "readout: asking the ESP32 for its settings"); }
          } else if (!strncmp(s, "esp32 ", 6) || !strcmp(s, "safety on") || !strcmp(s, "safety off") || !strcmp(s, "safety") || !strcmp(s, "imucal") || (!strncmp(s, "level", 5) && (!s[5] || s[5] == ' '))) {
            /* a settings line to the ESP32 (esp32 LINE: show, level=boot, save, reboot ...; the shortcuts as they are:
             * safety, level, level none, level R,P[,Y], level yaw Y, imucal):
             * its answer comes as a report, in the log and in status (the ESP32 said: ...) */
            const char *line = !strncmp(s, "esp32 ", 6) ? s + 6 : s; uint8_t fr[192];
            uint32_t len = strlen(line) < 127 ? rn_link_frame(fr, sizeof fr, RN_LINK_SETTING, (const uint8_t *)line, (uint32_t)strlen(line)) : 0;
            if (len && !strcmp(line, "reboot") && fc_state_t > 0 && t - fc_state_t < 1 && (fc_state == FC_ARMED || fc_state == FC_FAILSAFE)) snprintf(reply, sizeof reply, "esp32 reboot: disarm first");
            else if (len) { link_raw(link, fr, len); snprintf(reply, sizeof reply, "to the ESP32: %s (its answer: status, or the log)", line); }
            else snprintf(reply, sizeof reply, "esp32 LINE: a settings line of at most 126 characters");
          } else if (!strncmp(s, "lifttest", 8) && (!s[8] || s[8] == ' ')) {   /* the rope lift test (spin_core.h) */
            const char *a = s + 8; while (*a == ' ') a++; float lb, lt2, lr = 0.04f, ls = 0;
            fc_cmd rsc; const int radio_armed = radio_here && !rc_stick_cmd(&RCI, t, &rsc) && rsc.arm;
            const int armed = fc_state_t > 0 && t - fc_state_t < 1 && (fc_state == FC_ARMED || fc_state == FC_FAILSAFE);
            if (!*a) lift_said(&LFT, reply, (int)sizeof reply);
            else if (!strcmp(a, "stop")) { lift_stop(&LFT, "asked to"); lift_said(&LFT, reply, (int)sizeof reply); }
            else if (sscanf(a, "%f %f %f %f", &lb, &lt2, &lr, &ls) < 2) snprintf(reply, sizeof reply, "lifttest BASE TOP [RATE STEP] (e.g. lifttest 0.3 0.85: lift-off only; STEP 0.02: pulses above it too), lifttest stop, or lifttest (how it goes)");
            else if (!sticks) snprintf(reply, sizeof reply, "lifttest: only while the sticks fly it (the fly switch off)");
            else if (!n_mot) snprintf(reply, sizeof reply, "lifttest: no airframe (--airframe, or Upload design)");
            else if (armed || radio_armed) snprintf(reply, sizeof reply, "lifttest: disarm first");
            else if (!have_learn && !have_super) snprintf(reply, sizeof reply, "lifttest: needs the flight core's telemetry, which comes while the learning or the supervisor runs");
            else if (SPN.phase == SPIN_SETTLE || SPN.phase == SPIN_STEP || SPN.phase == SPIN_END) snprintf(reply, sizeof reply, "lifttest: the spin test is running");
            else { txt_bench_n = 0; txt_stick_t = -1e9;
              if (!lift_start(&LFT, n_mot, lb, lt2, lr, ls, t)) printf("lift test: started at %.2f, top %.2f, %.3f a second, step %.2f\n", (double)lb, (double)lt2, (double)lr, (double)ls);
              lift_said(&LFT, reply, (int)sizeof reply); }
          } else if (!strncmp(s, "spintest", 8) && (!s[8] || s[8] == ' ')) {   /* the rope spin test (spin_core.h) */
            const char *a = s + 8; while (*a == ' ') a++; float sb, ss, sh = 0.25f; int k3;
            fc_cmd rsc; const int radio_armed = radio_here && !rc_stick_cmd(&RCI, t, &rsc) && rsc.arm;
            const int armed = fc_state_t > 0 && t - fc_state_t < 1 && (fc_state == FC_ARMED || fc_state == FC_FAILSAFE);
            if (!*a) spin_said(&SPN, reply, (int)sizeof reply);
            else if (!strcmp(a, "stop")) { spin_stop(&SPN, "asked to"); spin_said(&SPN, reply, (int)sizeof reply); }
            else if ((k3 = sscanf(a, "%f %f %f", &sb, &ss, &sh)) < 2) snprintf(reply, sizeof reply, "spintest BASE STEP [HALF] (e.g. spintest 0.3 0.05), spintest stop, or spintest (how it goes)");
            else if (!sticks) snprintf(reply, sizeof reply, "spintest: only while the sticks fly it (the fly switch off)");
            else if (!n_mot) snprintf(reply, sizeof reply, "spintest: no airframe (--airframe, or Upload design) to say which way each motor turns");
            else if (armed || radio_armed) snprintf(reply, sizeof reply, "spintest: disarm first");
            else if (!have_learn && !have_super) snprintf(reply, sizeof reply, "spintest: needs the flight core's telemetry, which comes while the learning or the supervisor runs");
            else if (LFT.phase >= LIFT_SETTLE && LFT.phase <= LIFT_PULSE) snprintf(reply, sizeof reply, "spintest: the lift test is running");
            else { txt_bench_n = 0; txt_stick_t = -1e9;
              if (!spin_start(&SPN, n_mot, mot_yaw, sb, ss, sh, t)) printf("spin test: started at %.2f, step %.2f, half period %.2f s\n", (double)sb, (double)ss, (double)sh);
              spin_said(&SPN, reply, (int)sizeof reply); }
          } else if ((!strncmp(s, "sticks", 6) && (!s[6] || s[6] == ' ')) || (!strncmp(s, "motor", 5) && (!s[5] || s[5] == ' ')) || (!strncmp(s, "motors", 6) && (!s[6] || s[6] == ' '))) {
            {   /* a rope test stops for a real takeover: arming, a throttle, a motor test; not for idle sticks (disarmed,
                 * throttle at the bottom: the Pi panel's control screen sends them 20 times a second while it's open) */
              int sa = 1; float sth = 1; const char *sp = s + 6; while (*sp == ' ') sp++;
              const int idle = !strncmp(s, "sticks", 6) && (!strcmp(sp, "off") || (sscanf(sp, "%d %f", &sa, &sth) == 2 && !sa && sth < 0.05f));
              if (!idle) { spin_stop(&SPN, "another motor or stick command (arming, a throttle, a motor test)"); lift_stop(&LFT, "another motor or stick command (arming, a throttle, a motor test)"); }
            }
            fc_cmd rsc; const int radio_on = radio_here && !rc_stick_cmd(&RCI, t, &rsc);
            stick_line(s, sticks, radio_on, radio_on && rsc.arm, n_mot, n_mot ? mot_name : 0, txt_stick, &txt_stick_t, txt_bench, &txt_bench_n, t, fc_state_t > 0 && t - fc_state_t < 1 && (fc_state == FC_ARMED || fc_state == FC_FAILSAFE), reply, sizeof reply);
          } else if (sscanf(s, "pickup %f %f %f %d", &px, &py, &pz, &pl) >= 3) {
            float hd = P.sp.heading, c = cosf(hd), sn = sinf(hd), spot[3] = { px - (c * hook[0] - sn * hook[1]), py - (sn * hook[0] + c * hook[1]), pz - hook[2] + 0.03f };
            if (!P.fly) snprintf(reply, sizeof reply, "pickup: take off first");
            else if (pickup_start(&PKt, spot, hd, pl - 1, &o, t)) snprintf(reply, sizeof reply, "%s", PKt.msg);
            else { PKt.said = 0; snprintf(reply, sizeof reply, "pickup: flying over it, then down onto it; any other command stops it"); }
            in_control = 1;
          } else if (!cargo_line(&CG, LO, s, reply, sizeof reply) &&
                     !task_line(&LS, have_learn, &SS, have_super, &P, &o, s, reply, sizeof reply)) {
            pilot_line(&P, &N, &o, s, reply, sizeof reply);
            in_control = 1;
            pickup_cancel(&PKt, "another command");
            PKt.said = 0;
            if (strncmp(s, "status", 6))
              fleet_engage(&FL, 0, &N, &o, "another command");
          }
          if (!runtime_status && !strncmp(s, "status", 6) && sticks) {           /* angle mode: what the pilot's sticks say, and the ESP32's state (not the navigation's pilot) */
            fc_cmd sc; int have = radio_here && !rc_stick_cmd(&RCI, t, &sc);
            if (have) snprintf(reply, sizeof reply, "angle mode: sticks arm %s, throttle %.2f, roll %+.2f, pitch %+.2f, yaw %+.2f; the ESP32 %s",
                               sc.arm ? "on" : "off", (double)sc.throttle, (double)sc.roll, (double)sc.pitch, (double)sc.yaw, fc_state_t > 0 ? fc_state_name((int)fc_state) : "not heard yet");
            else if (t - txt_stick_t < TXT_STICK_S) snprintf(reply, sizeof reply, "angle mode: text sticks arm %s, throttle %.2f, roll %+.2f, pitch %+.2f, yaw %+.2f%s%s%s; the ESP32 %s",
                               txt_stick[0] > 0 ? "on" : "off", (double)txt_stick[4], (double)txt_stick[1], (double)txt_stick[2], (double)txt_stick[3], txt_bench_n ? "" : stick_test_said(txt_stick), txt_bench_n ? ", motors test " : "", txt_bench_n ? bench_said(txt_bench, txt_bench_n) : "", fc_state_t > 0 ? fc_state_name((int)fc_state) : "not heard yet");
            else snprintf(reply, sizeof reply, "angle mode: no channels from the radio (nothing sent to the ESP32); the ESP32 %s", fc_state_t > 0 ? fc_state_name((int)fc_state) : "not heard yet");
            if (t - tl_t < 1) {                               /* what it measures: attitude, height, the motors */
              size_t k2 = strlen(reply); int m = n_mot ? n_mot : 12; while (!n_mot && m > 0 && tl[15 + m] == 0) m--;
              k2 += (size_t)snprintf(reply + k2, sizeof reply > k2 ? sizeof reply - k2 : 0, "; attitude roll %+.1f pitch %+.1f yaw %.0f deg, height %.2f m, vz %+.2f m/s, flags %d%s%s; motors", (double)tl[2], (double)tl[3], (double)tl[4], (double)tl[8], (double)tl[9], (int)tl[13],
                                    (int)tl[13] & 32 ? ", SAFETY OFF" : "", (int)tl[13] & 64 ? ", levelled" : "");
              for (int i = 0; i < m && k2 < sizeof reply; i++) k2 += (size_t)snprintf(reply + k2, sizeof reply - k2, " %.2f", (double)tl[16 + i]);
            }
            if (t - pw_t < 2) { size_t k2 = strlen(reply); if (k2 + 3 < sizeof reply) { memcpy(reply + k2, "; ", 2); power_said(pw, reply + k2 + 2, sizeof reply - k2 - 2); } }
            if (t - esp_said_t < 60) { size_t k2 = strlen(reply); snprintf(reply + k2, sizeof reply > k2 ? sizeof reply - k2 : 0, "; the ESP32 said %.0f s ago: %s", t - esp_said_t, esp_said); }
          }
          if (!strncmp(s, "status", 6) && (radio_udp_is(R) || radio_pserial_is(R) || radio_nrf24_is(R))) { size_t k2 = strlen(reply); if (k2 + 3 < sizeof reply) { memcpy(reply + k2, "; ", 2); (radio_udp_is(R) ? radio_udp_counts : radio_pserial_is(R) ? radio_pserial_counts : radio_nrf24_counts)(R, reply + k2 + 2, (int)(sizeof reply - k2 - 2)); } }   /* (and the packet link's counts) */
          if (k == 2) printf("%s\n", reply);
          else if (k == 3 && *reply) sendto(udp, reply, strlen(reply), 0, (struct sockaddr *)&from, fl);   /* (a fix says nothing back) */
          else if (*reply) {                                   /* the radio's: the answer goes down as messages (the first 3, ~170 characters; a file's pieces say nothing) */
            printf("radio text answer: %s\n", reply);
            if (radio_here) { if (strlen(reply) > 3 * TLM_TEXT) memcpy(reply + 3 * TLM_TEXT - 3, "...", 4); tlm_text(&TS, 6, reply); }
          }
        }
        s = nl + 1;
      }
      if (k == 2) { in_n = (int)(buf + have - s); if (in_n >= (int)sizeof in - 1) in_n = 0; memmove(in, s, (size_t)in_n); }
    }
    loop_prof_at(&LP, LP_OUT);
    if (wq_at < wq_n && t >= wq_next) {                    /* the wiring's settings lines to the ESP32, one each 20 ms (its UART's buffer) */
      uint8_t fr[192]; uint32_t len = rn_link_frame(fr, sizeof fr, RN_LINK_SETTING, (const uint8_t *)wq[wq_at], (uint32_t)strlen(wq[wq_at]));
      if (len) link_raw(link, fr, len);
      if (++wq_at == wq_n) printf("wiring: %d lines sent to the ESP32\n", wq_n);
      wq_next = t + 0.02;
    }
    if (ro_until >= 0 && t >= ro_until) {                  /* readout: what the ESP32 said, kept */
      char e[3 * TLM_TEXT], why[96]; ro_until = -1;
      if (!ro_n) snprintf(e, sizeof e, "readout: no answer from the ESP32 (is it connected to the Pi?)");
      else if (file_put("esp32.txt", (const uint8_t *)ro_buf, (uint32_t)ro_n, why, sizeof why)) snprintf(e, sizeof e, "readout: couldn't write esp32.txt: %s", why);
      else snprintf(e, sizeof e, "readout: esp32.txt %d %08x", ro_n, (unsigned)rn_crc32((const uint8_t *)ro_buf, (uint32_t)ro_n));
      printf("%s\n", e); if (radio_here) tlm_text(&TS, 6, e);
    }
    if (restart_t >= 0 && t - restart_t > 1) { printf("restart: asked for; stopping (the service starts it again)\n"); fflush(stdout); exit(75); }   /* (75: a failure to systemd, so restart = on-failure starts it too) */
    loop_prof_at(&LP, LP_LINK);
    uint8_t rxs[512]; const uint8_t *rx = rxs; ssize_t n; int si = 0;
    if (link_publish) { mq_rx_n = 0; mq_nstart = 0; mq_poll(&link_mq, t); rx = mq_rx; n = (ssize_t)mq_rx_n; }   /* (it connects, reads and pings) */
    else n = (pf[0].revents & POLLIN) ? read(link, rxs, sizeof rxs) : 0;
    for (ssize_t i = 0; i < n; i++) {
      while (si < mq_nstart && mq_starts[si] == (uint32_t)i) { if (L.state) rn_link_reset(&L); si++; }   /* (a message starts: no half frame before it) */
      int type = rn_link_feed(&L, rx[i]);
      lab_from_esp(&LAB, type, L.buf, L.len, t);
      if (type == RN_LINK_RT_TEL) pi_rt_fc(&PIR, L.buf, L.len, t);   /* (what the Pi's program knows of the flight controller) */
      /* Echo the FC clock. UART backlog therefore makes an observation older on arrival.
       * A program upload can occupy the transmitter: skip observations while it drains. */
      if (type == RN_LINK_RT_TEL && L.len >= (RT_T_S + RT_S_BASE) * sizeof(float) &&
          !link_publish && !tx_big && !tx_len && (N.C.refs & 4) && N.C.flow_R[8] > 0.999f) {
        float hdr[RT_T_S]; memcpy(hdr, L.buf, sizeof hdr);
        static double sent_capture = -1;
        const flow_reading *fr = &FI.last;
        if (((int)hdr[RT_T_FLAGS] & RT_F_FLOW) && FI.n && fr->t > sent_capture &&
            t >= fr->t && t - fr->t < RT_FLOW_MAX_AGE) {
          float range = 0, range_age = 0;
          tof250_latest(&RF, t, 0.3, &range, &range_age);
          const float *m = N.C.flow_R;
          rt_flow_frame f = { .stamp = hdr[RT_T_TIME] - (float)(t - fr->t), .duration = fr->dt,
            .rate = {m[0]*fr->f[0] + m[1]*fr->f[1], m[3]*fr->f[0] + m[4]*fr->f[1]},
            .quality = fr->q, .range = range, .range_stamp = hdr[RT_T_TIME] - range_age };
          memcpy(f.offset, N.C.flow_pos, sizeof f.offset);
          send_frame(link, RN_LINK_RT_FLOW, &f, sizeof f);
          sent_capture = fr->t;
        }
      }
      if ((type == RN_LINK_LTEL || type == RN_LINK_TUNE_LTEL) && L.len >= 17 * sizeof(float) && survey_fd >= 0) {
        uint8_t sample[sizeof(double) + 17 * sizeof(float)];
        double received = now_s();
        memcpy(sample, &received, sizeof received);
        memcpy(sample + sizeof received, L.buf, 17 * sizeof(float));
        sendto(survey_fd, sample, sizeof sample, MSG_DONTWAIT, (struct sockaddr *)&survey_addr, sizeof survey_addr);
      }
      if (type == RN_LINK_EVENT || type == RN_LINK_REPORT) {
        printf("esp32: %.*s\n", (int)L.len, (char *)L.buf);
        int k = (int)L.len < (int)sizeof esp_said - 1 ? (int)L.len : (int)sizeof esp_said - 1; memcpy(esp_said, L.buf, (size_t)k); esp_said[k] = 0; esp_said_t = t;
        if (t < ro_until && type == RN_LINK_REPORT && ro_n + (int)L.len + 1 < (int)sizeof ro_buf) { memcpy(ro_buf + ro_n, L.buf, L.len); ro_n += (int)L.len; ro_buf[ro_n++] = '\n'; ro_buf[ro_n] = 0; }
        else if (radio_here && t - radio_text_t < 5 && !(t < wq_quiet && !strncmp(esp_said, "set ", 4))) { char e[3 * TLM_TEXT + 8]; snprintf(e, sizeof e, "esp32: %s", esp_said); tlm_text(&TS, 6, e); }   /* (its answer to the radio's text) */
      }
      if (type == RN_LINK_RC) { rc_unpack(&RCI, (const float *)L.buf, (int)(L.len / 4), t); continue; }          /* the ESP32's radio */
      if (type == RN_LINK_PEER) { fleet_peers(&FL, (const float *)L.buf, (int)(L.len / 4), t); continue; }        /* the other drones, as the ESP32 hears them */
      if (type == RN_LINK_TLM && radio_here) { tlm_unpack(&TS, (const float *)L.buf, (int)(L.len / 4), t); continue; }   /* the ESP32's telemetry, for our radio */
      if (type == RN_LINK_POWER && L.len == sizeof pw) { memcpy(pw, L.buf, sizeof pw); pw_t = t; continue; }   /* the ESP32's power monitor */
      if (type == RN_LINK_WANT && L.len == 4) { float w; memcpy(&w, L.buf, 4); if ((int)w & 2) tlm_want = t; continue; }
      if ((type == RN_LINK_TELEM && L.len == 144) ||
          ((type == RN_LINK_LTEL || type == RN_LINK_TUNE_LTEL) && L.len >= 8)) {
        memcpy(&fc_state, L.buf + 4, 4);
        fc_state_t = t;
        if (type == RN_LINK_TELEM) { memcpy(tl, L.buf, sizeof tl); tl_t = t; flow_in_gyro_telem(&FI, t, tl + 5); }   /* (its body rates: the flow's gyro when no NAV frames come) */
      } /* the flight core's state */
      if ((type == RN_LINK_LTEL || type == RN_LINK_TUNE_LTEL) && L.len % 4 == 0 && L.len / 4 <= AT_LTEL_MAX &&
          ((SPN.phase == SPIN_SETTLE || SPN.phase == SPIN_STEP || SPN.phase == SPIN_END) || (LFT.phase >= LIFT_SETTLE && LFT.phase <= LIFT_PULSE))) {   /* the rope tests' samples */
        static float sl[AT_LTEL_MAX]; int total = (int)(L.len / 4); memcpy(sl, L.buf, L.len);
        spin_ltel(&SPN, sl, total - (type == RN_LINK_TUNE_LTEL ? AT_TAIL : 0), t);
        lift_ltel(&LFT, sl, total - (type == RN_LINK_TUNE_LTEL ? AT_TAIL : 0), t);
      }
      if ((type == RN_LINK_LTEL || type == RN_LINK_TUNE_LTEL) &&
          (have_learn || have_super)) { /* the learning and the supervisor, on every frame */
        static float lt[AT_LTEL_MAX], fo[FC_MODEL_MAX];
        int total = (int)(L.len / 4), n = total - (type == RN_LINK_TUNE_LTEL ? AT_TAIL : 0);
        if (L.len % 4 || n < 19 || n > FC_LTEL_MAX || total > AT_LTEL_MAX)
          continue;
        memcpy(lt, L.buf, (size_t)total * 4);
        if (type == RN_LINK_TUNE_LTEL && n_mot > 0 && n_mot <= FC_MAX_MOTORS &&
            lt[17] == n_mot && n >= FC_LT_N + 2 * n_mot + 1 && lt[0] == lt[n]) {
          mix_sample.received = t;
          mix_sample.stamp = lt[0];
          mix_sample.state = lt[1];
          mix_sample.motors = n_mot;
          memcpy(mix_sample.motor, lt + FC_LT_N, n_mot * sizeof(float));
          memcpy(mix_sample.alpha, lt + n + 1, sizeof mix_sample.alpha);
        }
        if (have_learn) {
          loop_prof_in(&LP, LP_LEARN);
          static char was[sizeof LS.msg]; memcpy(was, LS.msg, sizeof was);
          learn_ltel(&LS, lt, n);
          int k = learn_exc_frame(&LS, fo);
          if (k && !autotune_busy(&AT) && AT.phase != AT_REVIEW)
            send_frame(link, RN_LINK_EXC, fo, (uint32_t)k * 4);
          k = learn_model_frame(&LS, fo); if (k) { send_frame(link, RN_LINK_MODEL, fo, (uint32_t)k * 4); if (have_super) super_model(&SS, fo, k); }
          if (strcmp(was, LS.msg) && LS.msg[0]) printf("learning: %s\n", LS.msg);
          static double said; if (LS.cal && t - said > 10) { if (said > 0) printf("learning: calibrating, %.0f%% done\n", (double)(LS.total > 0 ? 100 * LS.cal_t / LS.total : 0)); said = t; }
          if (!LS.cal) said = 0;
          static int thr_was; if (thr_was && !LS.thr && P.fly) { memcpy(P.sp.target, o.p, sizeof P.sp.target); memset(P.sp.vref, 0, sizeof P.sp.vref); }   /* caught itself: hold there */
          thr_was = LS.thr;
          loop_prof_out(&LP);
        }
        if (have_super) {
          loop_prof_in(&LP, LP_SUPER);
          super_ltel(&SS, lt, n);
          int k = super_set_frame(&SS, fo);
          if (k) { send_frame(link, RN_LINK_SET, fo, (uint32_t)k * 4); nav_set(&N, fo, k); if (have_learn) learn_set(&LS, fo, k); }
          for (; seen_log < SS.log_seq; seen_log++) { uint32_t back = SS.log_seq - 1 - seen_log; if (back < SP_LOG) printf("supervisor: %.1f s %s\n", SS.log[back].t, SS.log[back].text); }
          loop_prof_out(&LP);
        }
        if (type == RN_LINK_TUNE_LTEL && have_learn && have_super) {
          loop_prof_in(&LP, LP_TUNE);
          autotune_sample(&AT, lt, total, t);
          if (restore_tuning && AT.have_status) {
            float b[PID_FRAME] = {PID_VERSION, 3, 16777215};
            for (int j = 0; j < 9; j++)
              b[j + 3] = saved_gains[j];
            const float *st = lt + n + 4;
            int ack = st[0] == PID_VERSION && st[1] == 16777215 && st[2] == 2 && st[3] == 1;
            for (int j = 0; j < 9; j++)
              if (st[4 + j] != saved_gains[j])
                ack = 0;
            if (ack) {
              for (int j = 0; j < 9; j++)
                b[j + 3] = saved_gains[9 + j / 3];
              if (!nav_tune(&N, b, PID_FRAME)) {
                printf("saved tuning restored on flight controller and "
                       "navigation\n");
                memcpy(AT.current, saved_gains, sizeof saved_gains);
              } else {
                fprintf(stderr, "navigation refused saved tuning\n");
                return 1;
              }
              restore_tuning = 0;
            } else if (fc_state == FC_DISARMED && st[3] == 1) {
              send_frame(link, RN_LINK_TUNE, b, sizeof b);
            }
            if (restore_at && t - restore_at > 2) {
              fprintf(stderr, "saved tuning not acknowledged; refusing to fly\n");
              return 1;
            }
          }
          loop_prof_out(&LP);
        }
        continue;
      }
      if (type == RN_LINK_NAV && L.len == 64) { memcpy(nav_v, L.buf, 64); nav_got = 1; fc_state = nav_v[1]; fc_state_t = t; }
    }
    /* the navigation: a step on the newest NAV frame (two in one read: the older is passed over, so no step is made of
     * no time), and a guided command from it */
    loop_prof_at(&LP, LP_NAV);
    if (nav_got) {
      nav_got = 0; const float *v = nav_v;
      nav_in in; memset(&in, 0, sizeof in);
      memcpy(in.q, v + 2, 16); memcpy(in.w, v + 6, 12); memcpy(in.acc, v + 9, 12); in.have_att = v[14] > 0.5f;
      in.disarmed = (int)v[1] != FC_ARMED && (int)v[1] != FC_FAILSAFE;   /* (the NAV frame carries the flight core's state: disarmed, crashed, a test) */
      in.have_baro = v[13] > 0.5f; in.baro_alt = v[12]; in.baro_age = 0.005f;
      if (in.have_att) flow_in_gyro(&FI, t, in.w);                     /* (the camera's flow is calibrated against it: flowcal) */
      {   /* the downward camera's flow (dfb_flow) and its rangefinder (--range): the navigation's flow reference. Without a
           * range (out of its reach) the flow still counts: the navigation scales it by the height it fused (nav_core.h) */
        float rg = -1, ra = 0; flow_reading fr; int hr = tof250_latest(&RF, t, 0.3, &rg, &ra), hf = flow_in_latest(&FI, t, 0.1, &fr);
        if (hr || hf) {
          in.have_flow = 1; in.range = hr ? rg : -1; in.flow_age = hf ? (float)(t - fr.t) : ra;
          if (hf && fr.q >= 0.2f) { in.flow[0] = fr.f[0]; in.flow[1] = fr.f[1]; in.flow_q = fr.q; }   /* (a poorer frame: the height only) */
        }
      }
      if (G.fix && t - G.t < 1.0) { in.have_fix = 1; memcpy(in.fix_p, G.p, sizeof in.fix_p); memcpy(in.fix_v, G.v, sizeof in.fix_v); in.fix_age = (float)(t - G.t) + 0.1f; last_fix_t = G.t; }
      float dt = last_nav > 0 ? (float)(t - last_nav) : 0.01f; last_nav = t;
      {   /* the step's time from the flight core's own clock (the frame's t): how far apart its samples are, not when this
           * busy Pi got to read them (late, or two at once); this computer's clock when that one jumps (a restart) */
        static float fc_t = -1; float dfc = fc_t >= 0 ? v[0] - fc_t : -1; fc_t = v[0];
        if (dfc > 0 && dfc <= 0.1f) dt = dfc;
      }
      if (dt > 0.1f) dt = 0.1f;
      /* landing: sink at 0.5 m/s; on the ground (height near home and not sinking any more), idle and disarm */
      if (P.landing && P.fly) { P.sp.vref[2] = -0.5f; P.sp.target[2] = o.p[2] - 0.3f; if (o.p[2] < 0.15f && fabsf(o.v[2]) < 0.1f) { P.fly = 0; P.landing = 0; P.arm = 0; P.sp.fly = 0; printf("landed\n"); } }
      P.sp.fly = P.fly;
      /* the radio's channels fly it while they come (the text commands are for when there is no radio) */
      int radio = rc_link_ok(&RCI, t) || RP.lost, radio_arm = 0; nav_sp rsp = P.sp;
      int fleet_was = RP.mis_on = FL.engaged && RCI.frames;                /* the fleet program's target, flown as the pilot's (fleet.h) */
      if (fleet_was) { memcpy(RP.mis_t, FL.go_p, sizeof RP.mis_t); memcpy(RP.mis_v, FL.go_v, sizeof RP.mis_v); RP.mis_h = FL.go_h; }
      if (RCI.frames) { radio_arm = rc_pilot_step(&RP, &RCI, t, &N, &o, dt, &rsp);
        if (fleet_was && !RP.mis_on) fleet_engage(&FL, 0, &N, &o, RP.mis_why);
        if (RP.fleet_req) { fleet_engage(&FL, RP.fleet_req == 1, &N, &o, "the pilot's radio"); RP.fleet_req = 0; }
        if (RP.said) { RP.said = 0; if (!no_nav) { printf("radio: %s\n", RP.msg); tlm_text(&TS, 4, RP.msg); } }   /* (angle mode: the navigation's pilot isn't flying it) */
        if (RP.learn_req) {
          autotune_stop(&AT, "stopped: radio learning command");
          int c = RP.learn_req;
          RP.learn_req = 0;
          if (have_learn) {
            learn_command(&LS, c);
            printf("radio: learning command %d\n", c);
          }
        }
      }
      if (radio) { P.arm = radio_arm; P.fly = rsp.fly; P.sp = rsp; pickup_cancel(&PKt, "the radio has it"); PKt.said = 0; }
      else if (pickup_active(&PKt)) { if (!P.fly) pickup_cancel(&PKt, "not flying"); else pickup_step(&PKt, &o, t, dt, &P.sp); }
      else fleet_sp(&FL, &P.sp);                                        /* (the text commands' pilot: engaged, the program's target) */
      if (PKt.said) { PKt.said = 0; printf("%s\n", PKt.msg); tlm_text(&TS, 6, PKt.msg); }
      for (int w = 0; w < 2; w++) {                                    /* the pickups' requests to the cargo task */
        const pickup_state *K = w ? &PKt : &RP.pk; if (K->nreq == pk_seen[w]) continue; pk_seen[w] = K->nreq;
        if (CG.n) cargo_command(&CG, K->req_latch, K->req_act, "pickup"); else printf("pickup: no latches here (--latch): it can't close one\n");
      }
      if (restore_tuning) {
        P.arm = P.fly = P.sp.fly = 0;
        RP.arm = 0;
      }
      if (have_learn && have_super)
        autotune_guard(&AT, t, P.arm, &P.sp, &o, last_nav,
                       pickup_active(&PKt) || pickup_active(&RP.pk) || FL.engaged || baud < 460800 || !G.fix || t-G.t>2);
      if (!no_nav) {   /* who flies it: the navigation while the pilot wants it and it knows where it is, else the sticks */
        const int core_armed = fc_state_t > 0 && t - fc_state_t < 1 && (fc_state == FC_ARMED || fc_state == FC_FAILSAFE);
        const int tests = (SPN.phase > SPIN_IDLE && SPN.phase < SPIN_DONE) || (LFT.phase > LIFT_IDLE && LFT.phase < LIFT_DONE) || (t - txt_stick_t < TXT_STICK_S && (txt_bench_n || txt_stick[5] >= 0));
        const char *wm; sticks = rc_who_step(&WHO, rc_who_wants(&WHO, core_armed, P.fly, tests), o.pos_ok, dt, &N, &wm);   /* (a motor or rope test: the sticks' way) */
        if (wm) { printf("%s\n", wm); tlm_text(&TS, 4, wm); }
        if (sticks) rc_who_sp(radio ? &RP : 0, &o, core_armed, &P.sp);
      }
      if (have_learn) {   /* flying home or landing by itself (the radio lost, the supervisor): no calibration (learn_core.h) */
        const int was = LS.cal; learn_nav_own(&LS, N.rc_rth || N.sup_mode >= 2 || N.fly_land);
        if (was && !LS.cal) printf("learning: %s\n", LS.msg);
      }
      loop_prof_in(&LP, LP_NAVSTEP); int e = nav_step(&N, &in, &P.sp, dt, &o); loop_prof_out(&LP);
      {   /* the flight recorder: each step while armed (and 3 s after), one CSV line, into flights/ beside the design's files:
           * what the navigation was given, what it believed, what it asked for (each flight its own file, the last 30 kept) */
        static FILE *rec; static double rec_until; const int armed_now = fc_state == FC_ARMED || fc_state == FC_FAILSAFE;
        if (armed_now) rec_until = t + 3;
        if (!rec && armed_now) {
          char name[64]; time_t now = time(NULL); struct tm tmv; localtime_r(&now, &tmv);
          mkdir("flights", 0755); strftime(name, sizeof name, "flights/flight-%Y%m%d-%H%M%S.csv", &tmv);
          rec = fopen(name, "w");
          if (rec) { fprintf(rec, "t,fc_t,fc_state,roll_deg,pitch_deg,yaw_deg,wx,wy,wz,ax,ay,az,baro,have_flow,fx,fy,fq,range,px,py,pz,vx,vy,vz,tx,ty,tz,spx,spy,spz,accx,accy,accz,fly,pos_ok,sticks,guard,map_aligned,level_h,level_v,"
                                  "flow_q_raw,flow_age,flow_tex,flow_resid,flow_mean,flow_exp_ms,flow_gain,tel_age,p1_v,p1_a,p2_v,p2_a,p3_v,p3_a");
                     for (int i = 0; i < (n_mot ? n_mot : 4) && i < 20; i++) fprintf(rec, ",m%d", i + 1);   /* (the ESP32's motor commands, in the airframe's order) */
                     fprintf(rec, ",mix_fc_t_mod256,cmd_alpha_x,cmd_alpha_y,cmd_alpha_z");
                     for (int i = 0; i < (n_mot ? n_mot : 4); i++) fprintf(rec, ",mix_m%d", i + 1);
                     fprintf(rec, "\n"); printf("flight recorder: %s\n", name); }
          if (system("ls -1t flights/flight-*.csv 2>/dev/null | tail -n +31 | xargs -r rm -f")) { }   /* (the last 30 flights; a failure only leaves more) */
        }
        if (rec) {
          float R9[9]; { float w = in.q[0], x = in.q[1], y = in.q[2], z = in.q[3];
            R9[0] = 1 - 2 * (y * y + z * z); R9[3] = 2 * (x * y + w * z); R9[6] = 2 * (x * z - w * y); R9[7] = 2 * (y * z + w * x); R9[8] = 1 - 2 * (x * x + y * y); }
          const double D = 57.29578;
          fprintf(rec, "%.3f,%.3f,%d,%.2f,%.2f,%.1f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%d,%.3f,%.3f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%d,%d,%d,%d,%d,%.1f,%.1f",
                  t, (double)v[0], (int)fc_state, atan2(R9[7], R9[8]) * D, -asin(R9[6] < -1 ? -1 : R9[6] > 1 ? 1 : R9[6]) * D, atan2(R9[3], R9[0]) * D,
                  (double)in.w[0], (double)in.w[1], (double)in.w[2], (double)in.acc[0], (double)in.acc[1], (double)in.acc[2], (double)in.baro_alt,
                  in.have_flow, (double)in.flow[0], (double)in.flow[1], (double)in.flow_q, (double)in.range,
                  (double)o.p[0], (double)o.p[1], (double)o.p[2], (double)o.v[0], (double)o.v[1], (double)o.v[2], (double)o.target[0], (double)o.target[1], (double)o.target[2],
                  (double)P.sp.target[0], (double)P.sp.target[1], (double)P.sp.target[2], (double)o.acc[0], (double)o.acc[1], (double)o.acc[2],
                  o.fly, o.pos_ok, sticks, o.guard, N.map.aligned, (double)P.sp.vmax[0], (double)P.sp.vmax[1]);
          /* the flow as dfb_flow had it (before the 0.2 cut above): why a reading was poor, or none came */
          fprintf(rec, ",%.2f,%.3f,%.4f,%.3f,%.0f,%.1f,%.1f,%.2f", (double)FI.last.q, FI.n ? t - FI.t_rx : -1.0, (double)FI.tex, (double)FI.resid, (double)FI.mean, (double)FI.exp_ms, (double)FI.gain, t - tl_t < 1e8 ? t - tl_t : -1.0);
          for (int c = 0; c < 3; c++) { const int fresh = t - pw_t < 2 && pw[4 * c] > 0; fprintf(rec, fresh ? ",%.3f,%.3f" : ",,", (double)pw[4 * c + 1], (double)pw[4 * c + 2]); }   /* (the ESP32's power monitor: each channel's volts and amps, blank where none) */
          for (int i = 0; i < (n_mot ? n_mot : 4) && i < 20; i++) fprintf(rec, ",%.3f", (double)tl[16 + i]);
          /* The fast controller sample has its own clock and averaged motor commands.
           * Leave gaps explicit on boards or links that only provide slow telemetry. */
          int fresh_mix = t - mix_sample.received < 0.05 && mix_sample.state == fc_state &&
                          mix_sample.motors == n_mot && n_mot > 0 &&
                          fabs(remainder((double)v[0] - mix_sample.stamp, FC_LTEL_WRAP)) < 0.05;
          if (fresh_mix) {
            fprintf(rec, ",%.5f,%.3f,%.3f,%.3f", (double)mix_sample.stamp, (double)mix_sample.alpha[0],
                    (double)mix_sample.alpha[1], (double)mix_sample.alpha[2]);
            for (int i = 0; i < n_mot; i++) fprintf(rec, ",%.3f", (double)mix_sample.motor[i]);
          } else {
            for (int i = 0; i < 4 + (n_mot ? n_mot : 4); i++) fputc(',', rec);
          }
          fprintf(rec, "\n");
          static double flushed; if (t - flushed > 1) { fflush(rec); flushed = t; }
          if (t > rec_until) { fclose(rec); rec = NULL; }
        }
      }
      if ((o.guard & 2) && (P.sp.vref[0] != 0 || P.sp.vref[1] != 0 || P.sp.vref[2] != 0)) { memcpy(P.sp.target, o.target, sizeof P.sp.target); if (radio) { memcpy(RP.target, o.target, sizeof RP.target); RP.have_target = 1; } }   /* (the map's guard cut it short while the sticks move it: the target waits there; a go-to keeps its place) */
      if (have_fleet) {                                                 /* the fleet program: 10 times a second; what it says, back to the ESP32 */
        static float fo[FLEET_OUT_MAX]; fleet_step(&FL, &N, &o, t);
        int k = fleet_out(&FL, fo); if (k) send_frame(link, RN_LINK_PEER_OUT, fo, (uint32_t)k * 4);
        if (FL.said) { FL.said = 0; printf("%s\n", FL.msg); tlm_text(&TS, 4, FL.msg); }
      }
      if (e < 0) { printf("navigation formula failed: stopping commands (the ESP32 lands)\n"); P.fly = 0; }
      else {
        { static int was_landed; if (o.landed && !was_landed) printf("%s\n", N.rc_rth ? "landed by itself (the radio link is lost): disarmed" : "the supervisor landed it: disarmed"); was_landed = o.landed; }
        if (o.landed && P.arm && !sticks) { P.arm = P.fly = 0; P.sp.fly = 0; }
        if (!sticks && P.fly && !o.fly && !o.ready) { static double said; if (t - said > 2) { printf("waiting for the position to settle before taking off\n"); said = t; } }
        if (!radio && !pickup_active(&PKt) && !FL.engaged) for (int k = 0; k < 3; k++) P.sp.target[k] += P.sp.vref[k] * dt;   /* the target moves at the commanded velocity (the radio's pilot moves its own) */
        last_sp = P.sp;
        /* nothing to step on (no attitude in this frame): in the air no new command, the ESP32 flies on the last one */
        /* started (again) while the drone flies: our pilot knows nothing yet (disarmed), and a command from it would
         * disarm it in the air. Silent until the radio's channels or a text command come; meanwhile its failsafe lands it. */
        int core_flying = fc_state == FC_ARMED || fc_state == FC_FAILSAFE;
        if (!in_control && (!core_flying || (radio && RCI.frames))) in_control = 1;
        if (!in_control) { static int said; if (!said) { said = 1; printf("the drone is flying and this program just started: not commanding it until the radio's channels or a command come (its failsafe lands it meanwhile)\n"); } }
        else if (sticks) {}                                         /* (the sticks fly it: they go on their own beat, below) */
        else if (!(e > 0 && o.fly)) {
          float c[12] = { (float)P.arm, 0, 0, 0, o.fly ? 1.0f : 0.0f, -1, 0, 1, o.acc[0], o.acc[1], o.acc[2], o.heading };
          uint8_t fr[96]; uint32_t len = rn_link_frame(fr, sizeof fr, RN_LINK_CMD, (uint8_t *)c, sizeof c);
          link_raw(link, fr, len);
          last_send = t;
        }
      }
    }
    if (CG.n) {                                                       /* the cargo: the radio's LATCH commands, the moves, the outputs */
      static double cg_t; float cdt = cg_t > 0 ? (float)(t - cg_t) : 0; cg_t = t;
      if (RCI.frames || RCI.cmd_seq) cargo_from_rc(&CG, &RCI, t);
      cargo_step(&CG, cdt);
      uint32_t d = cargo_drive(&CG);
      for (int i = 0; i < CG.n; i++) if (((d ^ cg_drive) >> i) & 1) latch_hw_set(&LO[i], (d >> i) & 1);
      cg_drive = d;
      if (CG.nmsg != cg_said) { cg_said = CG.nmsg; printf("cargo: %s\n", CG.msg); }
    }
    loop_prof_at(&LP, LP_TLM);
    int lab_on = lab_listening(&LAB, t);
    if ((have_learn || have_super || radio_here || have_fleet || lab_on) && t - last_want > 0.5) {
      float w = (float)((have_learn || have_super || lab_on ? 1 : 0) | (radio_here ? 2 : 0) | (have_fleet ? 4 : 0) |
                        ((have_learn && have_super) || lab_on ? (baud >= 460800 ? 8 : 0) : 0));
      send_frame(link, RN_LINK_WANT, &w, 4);
      last_want = t;
    } /* LTEL, the ESP32's telemetry for our radio, the peer table, please */
    /* the telemetry: our tasks' items, then down our radio, or to the ESP32's
     * when it asks */
    if (t >= next_pub) {
      next_pub = t + 0.01;
      tlm_from_nav(&TS, &TW, &N, &o, &last_sp, RP.level, t);
      if (have_learn) tlm_from_learn(&TS, &TW, &LS, t);
      if (have_super) tlm_from_super(&TS, &TW, &SS, t);
      if (CG.n) tlm_from_cargo(&TS, &CG, t);
      if (G.fix && G.t > last_fix_t - 1) { static double gps_t; if (G.t != gps_t) { gps_t = G.t; tlm_from_gps(&TS, G.lat, G.lon, (float)G.alt, sqrtf(G.v[0] * G.v[0] + G.v[1] * G.v[1]), atan2f(-G.v[1], G.v[0]) * 57.29578f + (G.v[1] > 0 ? 360 : 0), G.sats, t); } }
      if (radio_here) tlm_from_link(&TS, &RCI, t);
    }
    if (radio_here && t >= next_radio) {
      next_radio = t + 0.005; static uint8_t out[512];
      int n = tlm_service(&TS, &tlm_crsf, t, rlink_budget_now(radio_mux_is(R) ? radio_mux_link(R) : &RL, &RCI, t), out, sizeof out);
      if (n && R->write(R, out, n) < 0) perror("crsf");
    } else if (!radio_here && t - tlm_want < 1 && t >= next_pack) {
      next_pack = t + 0.05; static float pk[TLM_PACK_MAX]; int n = tlm_pack(&TS, pk, TLM_PACK_MAX); if (n) send_frame(link, RN_LINK_TLM, pk, (uint32_t)n * 4);
    }
    loop_prof_at(&LP, LP_OUT);
    if (P.arm && t - last_nav > 0.3) P.arm = P.fly = 0;   /* lost the drone's telemetry: nothing to fly on */
    /* No navigation telemetry (the ESP32 sends it while guided commands come): announce ourselves, disarmed. Never
     * while it may be flying: commands that stop land it (its failsafe), a disarm would drop it. Every frame it sends
     * says its state (NAV, LTEL, its telemetry); with none for longer than its failsafe takes to land, or none at all
     * 2 s after starting, it counts as on the ground. */
    int flying = (fc_state == FC_ARMED || fc_state == FC_FAILSAFE) && fc_state_t > 0 && t - fc_state_t < 150;
    /* Angle mode: the sticks as they are, 50 times a second while the channels come (not on the ESP32's NAV frames:
     * it sends those only while guided commands come). No announcing: a guided command, disarmed, would disarm it. */
    if (sticks) {
      static double next_stick; fc_cmd sc;
      int radio_sticks = radio_here && !rc_stick_cmd(&RCI, t, &sc);
      /* the rope spin test: its throttles, as a motor test (the radio's pilot arming ends it) */
      static float spo[FC_MAX_MOTORS]; static int spin_was;
      int spn = spin_tick(&SPN, t, spo);
      if (!spn) spn = lift_tick(&LFT, t, spo);                       /* (or the lift test's: one at a time) */
      if (spn && radio_sticks && sc.arm) { spin_stop(&SPN, "the radio's pilot armed"); lift_stop(&LFT, "the radio's pilot armed"); spn = 0; }
      if (spin_was != SPN.phase) { if (SPN.phase == SPIN_DONE || SPN.phase == SPIN_FAILED) { char said[300]; spin_said(&SPN, said, (int)sizeof said); printf("spin test: %s\n", said);
          FILE *cf = fopen("rope-spin.csv", "w");                     /* (its samples, beside the design, to look at later) */
          if (cf) { fprintf(cf, "# %s\nt,differential_throttle,yaw_rate\n", said); for (int i = 0; i < SPN.ns; i++) fprintf(cf, "%.4f,%.4f,%.4f\n", (double)SPN.st[i], (double)SPN.sd[i], (double)SPN.sw[i]); fclose(cf); printf("spin test: its samples in rope-spin.csv\n"); } }
        spin_was = SPN.phase; }
      { static int lift_was; if (lift_was != LFT.phase) { if (LFT.phase == LIFT_DONE || LFT.phase == LIFT_FAILED) { char said[300]; lift_said(&LFT, said, (int)sizeof said); printf("lift test: %s\n", said);
          FILE *cf = fopen("rope-lift.csv", "w");
          if (cf) { fprintf(cf, "# %s\nt,throttle,acc_x,acc_y,acc_z,height,phase\n", said); for (int i = 0; i < LFT.ns; i++) fprintf(cf, "%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%d\n", (double)LFT.st[i], (double)LFT.su[i], (double)LFT.sf[i][0], (double)LFT.sf[i][1], (double)LFT.sf[i][2], (double)LFT.sa[i], (int)LFT.sp[i]); fclose(cf); printf("lift test: its samples in rope-lift.csv\n"); } }
        lift_was = LFT.phase; } }
      const int text_test = spn || (t - txt_stick_t < TXT_STICK_S && (txt_bench_n || txt_stick[5] >= 0));   /* a motor test from text */
      if (radio_sticks && !sc.arm && text_test) radio_sticks = 0;        /* (the radio's pilot disarmed: the test goes; arming ends it) */
      int text_sticks = !radio_sticks && (spn || t - txt_stick_t < TXT_STICK_S);
      if (t >= next_stick && (radio_sticks || text_sticks)) {   /* (neither: nothing goes, and the ESP32's failsafe stands) */
        next_stick = t + 0.02;
        float c[12] = { sc.arm ? 1.0f : 0.0f, sc.roll, sc.pitch, sc.yaw, sc.throttle, -1, 0 };   /* (the pilot's command: fly.py's, not guided) */
        if (text_sticks) memcpy(c, txt_stick, sizeof(float) * 7);
        /* (with the navigation on board, the 12-float form, not guided: the ESP32 keeps sending what the estimate
         * steps on, so it knows when the position is back; angle mode keeps the 7-float one) */
        const uint32_t clen = no_nav ? 28 : 48;
        uint8_t fr[96]; uint32_t len = text_sticks && spn ? rn_link_frame(fr, sizeof fr, RN_LINK_BENCH_TEST, (uint8_t *)spo, (uint32_t)spn * 4)
                                     : text_sticks && txt_bench_n ? rn_link_frame(fr, sizeof fr, RN_LINK_BENCH_TEST, (uint8_t *)txt_bench, (uint32_t)txt_bench_n * 4)   /* (several motors: their own frame) */
                                                                  : rn_link_frame(fr, sizeof fr, RN_LINK_CMD, (uint8_t *)c, clen);
        link_raw(link, fr, len);
        last_send = t;
      }
    }
    if (!no_nav && t - last_send > 0.1 && (sticks || t - last_nav > 0.1) && !flying && (fc_state_t > 0 || t - t_start > 2)) {   /* (nothing else sent: announced, disarmed; while the
                                                                     * sticks have it, renewed, so the ESP32 keeps sending what the navigation steps on) */
      float c[12] = { 0, 0, 0, 0, 0, -1, 0, 1, 0, 0, 0, 0 };
      uint8_t fr[96]; uint32_t len = rn_link_frame(fr, sizeof fr, RN_LINK_CMD, (uint8_t *)c, sizeof c);
      link_raw(link, fr, len);
      last_send = t;
    }
    (void)last_fix_t;
  }
}
