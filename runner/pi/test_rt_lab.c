/* End to end: the IDE's runtime through the Pi. A fake ESP32 (the real runtime, fc/rt_core.c, on a still drone)
 * behind a pseudo-terminal, the real dfb_pi on it, and this as the page on dfb_pi's lab port (lab_tap.h): the program
 * goes up in pieces, the knobs and commands go as 'f' datagrams, and the telemetry, the log lines and a trace (in
 * pieces) come back. Then the Pi's own program (pi_rt.h, rt_pi.rnp beside PROGRAM.rnp): it loads on the Pi, the
 * knobs it sets reach the ESP32 in the frames the Pi sends, and its asking for panic panics the ESP32.
 *   node tools/test_rt_program.js DIR
 *   cc -I.. -I../fc -o test_rt_lab test_rt_lab.c ../fc/rt_core.c ../rn.c ../rn_link.c -lm -lutil && ./test_rt_lab DIR/rt_test.rnp */
#define _DEFAULT_SOURCE
#include "rn_link.h"
#include "rt_core.h"
#ifdef __APPLE__
#include <util.h>
#else
#include <pty.h>
#endif
#include <arpa/inet.h>
#include <fcntl.h>
#include <math.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

static int fails;
#define CHECK(ok, ...) do { int ok_ = (ok); printf("%s ", ok_ ? "  ok  " : "  FAIL"); printf(__VA_ARGS__); printf("\n"); fflush(stdout); if (!ok_) fails++; } while (0)
static double now_s(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }
static int esp_fd = -1; static pid_t child;
static float esp_k[8]; static int esp_nk; static uint32_t esp_frames;   /* the knobs the ESP32 last got */
static int camera_pulses;
static void stop(int sig) { if (child > 0) kill(child, SIGTERM); _exit(sig ? 1 : 0); }
static void send_frame(int fd, uint8_t type, const void *p, uint32_t n) {
  static uint8_t fr[RT_TRACE_CAP + 64]; uint32_t len = rn_link_frame(fr, sizeof fr, type, (const uint8_t *)p, n);
  for (uint32_t at = 0, tries = 0; len && at < len && tries < 50;) { ssize_t w = write(fd, fr + at, len - at); if (w > 0) at += (uint32_t)w; else { usleep(200); tries++; } }   /* (nobody reading: give up) */
}
static void say(const char *s) { send_frame(esp_fd, RN_LINK_EVENT, s, (uint32_t)strlen(s)); }

/* the page */
static int lab = -1; static struct sockaddr_in lab_to;
static void lab_send(const void *p, size_t n) { sendto(lab, p, n, 0, (struct sockaddr *)&lab_to, sizeof lab_to); }
static void lab_frame(int type, const void *p, uint32_t n) { uint8_t d[8 + 4 * RT_KNOB_MAX] = { 'f', (uint8_t)type }; memcpy(d + 4, p, n); lab_send(d, 4 + n); }
static float tel[RT_TEL_MAX]; static int tel_n, n_tel, n_log_recs, said_n; static char said[256][200];
static float pitel[RT_TEL_MAX]; static int n_pitel, n_pilog;
static int telemetry_ack;
static int slp_state = -1, slp_auto = -1;   /* the last 'Z' (esp_sleep.h) */
static float kept[8]; static int n_kept, kept_recs;   /* pi_rt.h LAB_PI_KNOBS: the knobs it flies with */
static uint8_t trace[RT_TRACE_CAP]; static uint32_t trace_len, trace_id; static int trace_pieces_got, trace_pieces, traces_done;
static void lab_read(void) {
  uint8_t d[2048]; ssize_t n;
  while ((n = recv(lab, d, sizeof d, MSG_DONTWAIT)) > 0) {
    if (n >= 20 && d[0] == 'i' && (d[16] & 2) && d[2] == 10 && d[3] == 1) telemetry_ack = 1;
    if (n >= 16 && d[0] == 'Z') { slp_state = d[2]; slp_auto = d[3]; }
    if (d[0] != 'b') continue;
    size_t at = 4;
    for (int r = 0; r < d[1] && at + 8 <= (size_t)n; r++) {
      const int type = d[at]; const uint32_t len = d[at + 2] | (uint32_t)d[at + 3] << 8; const uint8_t *p = d + at + 8;
      if (type == RN_LINK_RT_TEL) { tel_n = (int)(len / 4); memcpy(tel, p, len < sizeof tel ? len : sizeof tel); n_tel++; }
      if (type == 0xA4) { memcpy(pitel, p, len < sizeof pitel ? len : sizeof pitel); n_pitel++; }   /* (pi_rt.h LAB_PI_TEL, LAB_PI_LOG) */
      if (type == 0xA5) n_pilog++;
      if (type == 0xA7) { n_kept = (int)(len / 4); memcpy(kept, p, len < sizeof kept ? len : sizeof kept); kept_recs++; }
      if (type == RN_LINK_RT_LOG) for (uint32_t q = 0; q + 8 <= len;) { uint16_t nf; memcpy(&nf, p + q + 6, 2); q += 8 + nf * 4u; n_log_recs++; }
      if (type == RN_LINK_RT_TRACE && len >= 8) {
        uint32_t id; uint16_t k, np; memcpy(&id, p, 4); memcpy(&k, p + 4, 2); memcpy(&np, p + 6, 2);
        if (id != trace_id) { trace_id = id; trace_len = 0; trace_pieces_got = 0; }
        memcpy(trace + k * 1200u, p + 8, len - 8); if (k * 1200u + len - 8 > trace_len) trace_len = k * 1200u + len - 8;
        trace_pieces = np; if (++trace_pieces_got == np) traces_done++;
      }
      if ((type == 0 || type == RN_LINK_EVENT || type == RN_LINK_REPORT || type == 0xA6) && said_n < 256) {
        snprintf(said[said_n], sizeof said[0], "%s%.*s", type == 0 ? "lab: " : type == RN_LINK_EVENT ? "esp32: " : type == 0xA6 ? "pi: " : "report: ", (int)len, (const char *)p);
        printf("    page | %s\n", said[said_n]); said_n++;
      }
      at += 8 + ((len + 3) & ~3u);
    }
  }
}
/* Query the same command port the installed monitor uses, independently of the lab peer. */
static int status_contains(const char *state) {
  int fd = socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) return 0;
  struct timeval timeout = {1, 0};
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof timeout);
  struct sockaddr_in addr = lab_to; addr.sin_port = htons(14595);
  char reply[1024];
  sendto(fd, "status", 6, 0, (struct sockaddr *)&addr, sizeof addr);
  ssize_t n = recv(fd, reply, sizeof reply - 1, 0);
  close(fd);
  if (n <= 0) return 0;
  reply[n] = 0;
  return strstr(reply, state) != NULL;
}
/* The flight logs dfb_pi kept of it (flight_log.h): the longest, whole, into to (a file too, for tools/test_flight_log.js).
 * n: how many it lists; seen: how many records of each type. Returns its bytes. */
static uint32_t flight_log(int *n, int seen[256], const char *file) {
  static uint8_t all[4 << 20]; uint8_t d[2048], best[28] = { 0 }; struct pollfd p = { lab, POLLIN, 0 }; uint32_t size = 0, id, a, end, off; *n = 0;
  lab_send("l\0\0\0", 4);
  while (poll(&p, 1, 300) > 0) { const ssize_t k = recv(lab, d, sizeof d, 0); if (k >= 48 && d[0] == 'l') { *n = d[3];
    for (int i = 0; i < d[3]; i++) { uint32_t e[3]; memcpy(e, d + 48 + i * 28, 12); if (e[2] - e[1] > size) { size = e[2] - e[1]; memcpy(best, d + 48 + i * 28, 28); } } break; } }
  if (!size || size > sizeof all) return 0;
  memcpy(&id, best, 4); memcpy(&a, best + 4, 4); memcpy(&end, best + 8, 4); off = a;
  for (int tries = 0; off < end && tries < 2000; tries++) {
    uint8_t g[12] = { 'l', 5, 16, 0 }; memcpy(g + 4, &id, 4); memcpy(g + 8, &off, 4); lab_send(g, 12);
    const uint32_t till = end - off > 16 * 1280 ? off + 16 * 1280 : end;
    while (off < till && poll(&p, 1, 100) > 0) { const ssize_t k = recv(lab, d, sizeof d, 0); uint32_t o; memcpy(&o, d + 8, 4); if (k > 12 && d[0] == 'L' && !d[1] && o == off) { memcpy(all + off - a, d + 12, (size_t)k - 12); off += (uint32_t)k - 12; } }
  }
  if (off != end) return 0;
  for (uint32_t at = 0; at + 8 <= size;) { seen[all[at]]++; at += 8 + (all[at + 2] | (uint32_t)all[at + 3] << 8); if (at > size) return 0; }
  FILE *f = fopen(file, "wb"); if (f) { fwrite(all, 1, size, f); fclose(f); }
  return size;
}
static int heard(const char *s) { for (int i = 0; i < said_n; i++) if (strstr(said[i], s)) return 1; return 0; }
static int heard_since(int i0, const char *s) { for (int i = i0; i < said_n; i++) if (strstr(said[i], s)) return 1; return 0; }

int main(int argc, char **argv) {
  /* --serve: no test, a fake ESP32 runtime behind dfb_pi until Ctrl+C, for fc-ide.html (through wifi_bridge.py) */
  const int serve = argc > 1 && !strcmp(argv[1], "--serve");
  if (argc < 2) { fprintf(stderr, "test_rt_lab PROGRAM.rnp [dfb_pi] | --serve [dfb_pi]\n"); return 2; }
  const char *dfb = argc > 2 ? argv[2] : "./dfb_pi";
  setvbuf(stdout, NULL, _IONBF, 0);
  static uint8_t img[48 * 1024]; uint32_t total = 0;
  static uint8_t pimg[48 * 1024]; uint32_t ptotal = 0;
  static uint8_t bimg[256 * 1024]; uint32_t btotal = 0;   /* rt_pi_big.rnp: a Pi program over 64 KB (what a dfb_pi took before 2026-12-10) */
  if (!serve) {
    FILE *f = fopen(argv[1], "rb"); if (!f) { perror(argv[1]); return 2; } total = (uint32_t)fread(img, 1, sizeof img, f); fclose(f);
    char pp[600]; snprintf(pp, sizeof pp, "%s", argv[1]); char *sl = strrchr(pp, '/'); snprintf(sl ? sl + 1 : pp, sizeof pp - (size_t)(sl ? sl + 1 - pp : 0), "rt_pi.rnp");
    f = fopen(pp, "rb"); if (!f) { perror(pp); return 2; } ptotal = (uint32_t)fread(pimg, 1, sizeof pimg, f); fclose(f);
    sl = strrchr(pp, '/'); snprintf(sl ? sl + 1 : pp, sizeof pp - (size_t)(sl ? sl + 1 - pp : 0), "rt_pi_big.rnp");
    f = fopen(pp, "rb"); if (!f) { perror(pp); return 2; } btotal = (uint32_t)fread(bimg, 1, sizeof bimg, f); fclose(f);
  }
  static uint8_t cimg[48 * 1024], clay[512]; uint32_t ctotal = 0, clen = 0;   /* rt_pi_cover: one that flies on without the page */
  if (!serve) for (int k = 0; k < 2; k++) {
    char pp[600]; snprintf(pp, sizeof pp, "%s", argv[1]); char *sl = strrchr(pp, '/'); snprintf(sl ? sl + 1 : pp, sizeof pp - (size_t)(sl ? sl + 1 - pp : 0), k ? "rt_pi_cover.lay" : "rt_pi_cover.rnp");
    FILE *f = fopen(pp, "rb"); if (!f) { perror(pp); return 2; } if (k) clen = (uint32_t)fread(clay, 1, sizeof clay, f); else ctotal = (uint32_t)fread(cimg, 1, sizeof cimg, f); fclose(f);
  }
  int ok_wide = 0, ok_wide_pi = 0, ok_again = 0, again_at = 0; double again_t = 0; int ok_take = 0, ok_taken = 0; float page_thr = -1; int ok_cov_load = 0, ok_cov_on = 0, ok_cov_back = 0, ok_cov_end = 0, cov_gap_ok = 1; int ok_cov_fc = 0; double cov_end = 0; float cov_age = 0;
  /* the fake ESP32: the runtime, four ESCs */
  static rt_core R; static float a0[8192], a1[8192]; static int32_t c0[16384], c1[16384];
  float *arenas[2] = { a0, a1 }; int32_t *codes[2] = { c0, c1 };
  rt_init(&R, arenas, 8192, codes, 16384); R.n_out = 4; for (int i = 0; i < 4; i++) { R.safe[i] = 1000; R.lo[i] = 500; R.hi[i] = 2480; }
  rt_sensors S; memset(&S, 0, sizeof S); S.acc[1] = 0.5f; S.acc[2] = 9.8f; S.imu_ok = 1; S.vbatt = 11.7f;
  int mfd, sfd; char name[64]; struct termios tio; memset(&tio, 0, sizeof tio); cfmakeraw(&tio);
  if (openpty(&mfd, &sfd, name, &tio, NULL)) { perror("openpty"); return 1; }
  esp_fd = mfd;
  {   /* dfb_pi wants a navigation config even with the navigation off ('DFNC', 1, 21 floats, CRC) */
    static uint8_t b[8 + 21 * 4 + 4]; float c[21] = { 0.3f, 0, 0, 0, 0, 0, 0.05f, 0, 0, -0.02f, 1, 0, 0, 0, 1, 0, 0, 0, 1, 3, 5 };
    uint32_t magic = 0x434E4644u, ver = 1; memcpy(b, &magic, 4); memcpy(b + 4, &ver, 4); memcpy(b + 8, c, sizeof c);
    uint32_t crc = rn_crc32(b, 8 + sizeof c); memcpy(b + 8 + sizeof c, &crc, 4);
    FILE *o = fopen("/tmp/test_rt_lab.dnc", "wb"); if (!o) return 2; fwrite(b, 1, sizeof b, o); fclose(o);
  }
  int outp[2]; if (pipe(outp)) return 1;
  pid_t pid = fork();
  if (!pid) {
    dup2(outp[1], 1); dup2(outp[1], 2);
    execl(dfb, "dfb_pi", "--nav", "/tmp/test_rt_lab.dnc", "--link", name, "--port", "14595", "--lab-port", "14594", "--baud", "115200", "--keep-pi", "-", (char *)0);
    _exit(1);
  }
  child = pid; signal(SIGINT, stop); signal(SIGTERM, stop);
  fcntl(mfd, F_SETFL, O_NONBLOCK); fcntl(outp[0], F_SETFL, O_NONBLOCK);
  lab = socket(AF_INET, SOCK_DGRAM, 0); lab_to.sin_family = AF_INET; lab_to.sin_port = htons(14594); lab_to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  static uint8_t buf[48 * 1024]; rn_link L; rn_link_init(&L, buf, sizeof buf);
  const double t0 = now_s(); double next = t0, next_hello = 0, next_knobs = 0, next_tel = 0; int phase = 0; double phase_t = 0;
  int napping = 0, naps = 0, nap_lost = 0, ok_nap = 0, ok_nap_stay = 0, ok_nap_run = 0, ok_nap_up = 0, ok_nap_said = 0; double nap_wake = 0;
  uint32_t why_n = R.why_n, seq = 0; int knobs_on = 1, sent = 0; char out[8192]; int on = 0;
  int ok_prog = 0, ok_flying = 0, ok_logs = 0, ok_trace = 0, ok_panic = 0, ok_show = 0;
  int ok_pi_load = 0, ok_pi_safe = 0, ok_pi_sets = 0, ok_pi_rate = 0, ok_pi_panic = 0, ok_pi_only = 0, ok_pi_gone = 0, ok_pi_big = 0, ok_pi_cap = 0, big_tries = 0, big_said = 0, ok_no_ask = 0; float thr = 0.5f; uint32_t frames_at = 0; double rate = 0;
  int camera_sent = 0, cap_fc = 0, cap_pi = 0, cap_fc_log = 0, cap_pi_log = 0, cap_traces = 0, cap_ok = 0;
  const uint8_t reduced[4] = { 'h', 1, 10, 1 };
  if (serve) printf("a fake ESP32 runtime behind dfb_pi: its lab port is 14594; relay it with\n  python3 runner/ground/wifi_bridge.py --drone 127.0.0.1 --lab-port 14594 --command-port 14595 --port 14581\nand open fc-ide.html (Drone, ws://127.0.0.1:14581/lab). Ctrl+C stops it.\n");
  while (serve || (now_s() - t0 < 60 && phase != 9)) {
    const double el = now_s() - t0;
    ssize_t r = read(outp[0], out + on, sizeof out - 1 - on); if (r > 0) on += (int)r;
    for (char *nl; (nl = memchr(out, '\n', (size_t)on)); ) { *nl = 0; if (strstr(out, "lab") || strstr(out, "rror") || strstr(out, "usage") || el < 2) printf("    pi | %s\n", out); int k = (int)(nl - out) + 1; memmove(out, nl + 1, (size_t)(on - k)); on -= k; }
    if (on > 4000) on = 0;
    /* the ESP32: frames in, as fc/esp32/main/flight.c takes them */
    uint8_t rx[4096]; ssize_t n = read(mfd, rx, sizeof rx);
    if (napping) {   /* asleep (flight.c nap): the first bytes wake it, and are lost; whatever isn't a zero would have been missed */
      for (ssize_t i = 0; i < n; i++) if (rx[i]) nap_lost++;
      if (n > 0 && !nap_wake) nap_wake = now_s() + 0.02;
      if (nap_wake && now_s() >= nap_wake) { napping = 0; nap_wake = 0; naps++; next = now_s(); say("awake: slept 1.0 s, woken by the link"); }
      n = 0;
    }
    for (ssize_t i = 0; i < n; i++) {
      const int type = rn_link_feed(&L, rx[i]);
      if (type == RN_LINK_PROGRAM) { char why[128]; rt_load(&R, L.buf, L.len, why, sizeof why); say(why); }
      else if (type == RN_LINK_RT_IN && L.len >= 4) { uint32_t sq; memcpy(&sq, L.buf, 4); rt_knobs(&R, sq, (const float *)(L.buf + 4), (int)(L.len - 4) / 4, R.t);
        float previous_lean = esp_k[2];
        esp_nk = (int)(L.len - 4) / 4; if (esp_nk > 8) esp_nk = 8; memcpy(esp_k, L.buf + 4, (size_t)esp_nk * 4); esp_frames++;
        {   /* all 64 knobs a panel may have get through, with and without a Pi program */
          float last; memcpy(&last, L.buf + L.len - 4, 4);
          if (L.len == 4 + 4 * RT_KNOB_MAX && last == 0.77f) { if (phase >= 2 && phase <= 10) ok_wide = 1; else if (phase == 13 || phase == 14) ok_wide_pi = 1; }
        }
        if (phase == 14 && esp_nk >= 3 && previous_lean <= 0.6f && esp_k[2] > 0.6f) camera_pulses++;
      }
      else if (type == RN_LINK_RT_CTL && L.len >= 4) { uint32_t c[2] = { 0, 0 }; memcpy(c, L.buf, L.len >= 8 ? 8 : 4); rt_ctl(&R, (int)c[0], (int)c[1]); }
      else if (type == RN_LINK_STATUS) {   /* (as flight.c rt_status says it) */
        char st[300]; snprintf(st, sizeof st, "runtime: %s; %s; %s; step %lu, tick %ld steps, loop 100 us (over time 0); outputs %d; free heap 0",
                               R.panic ? "PANIC" : "running", R.act < 0 ? "no program" : R.stopped ? "the program stopped" : "a program runs", R.why, (unsigned long)R.step, (long)R.steps, R.n_out);
        send_frame(mfd, RN_LINK_REPORT, st, (uint32_t)strlen(st));
      }
      else if (type == RN_LINK_SETTING && L.len == 5 && !memcmp(L.buf, "sleep", 5)) { if (R.panic && !R.pending && R.cand < 0) { say("asleep"); napping = 1; } else say("not sleeping: its program runs"); }
      else if (type == RN_LINK_SETTING && L.len == 4 && !memcmp(L.buf, "show", 4)) { const char *s = "runtime: a fake ESP32 (test_rt_lab.c)"; send_frame(mfd, RN_LINK_REPORT, s, (uint32_t)strlen(s)); }
      else if (type == RN_LINK_SETTING && L.len == 5 && !memcmp(L.buf, "power", 5)) {
        const char *s = "power: INA3221 at 0x40; channel 1 (second pack) 4.02 V 0.280 A 14 mAh; channel 2 (motors' pack) 3.91 V 0.150 A 10 mAh";
        send_frame(mfd, RN_LINK_REPORT, s, (uint32_t)strlen(s));
      }
    }
    /* 10 ms of steps in real time, telemetry every 5 ms */
    while (now_s() < next) usleep(200);
    next += 0.01; if (next < now_s() - 0.1) next = now_s();
    if (!napping) {
    for (int k = 0; k < 10; k++) {
      S.t += 0.001f;
      if (serve) { S.gyro[0] = 0.05f * sinf(S.t * 3); S.acc[1] = 0.5f + 0.3f * sinf(S.t * 0.7f); S.have_baro = 1; S.baro = 100 + 0.02f * sinf(S.t); S.baro_new = k == 0; }
      rt_step(&R, &S, 0.001f); rt_took(&R, 0.0001f);
    }
    if (R.why_n != why_n) { why_n = R.why_n; say(R.why); }
    if (serve && R.panic && R.act >= 0 && R.cand < 0 && !R.pending) R.kept_id = R.prog_id;   /* (as the firmware keeps it, flight.c keep_poll: here in memory) */
    if (el >= next_tel) { next_tel = el + 0.005; float t[RT_TEL_MAX]; int m = rt_tel(&R, t); send_frame(mfd, RN_LINK_RT_TEL, t, (uint32_t)m * 4); }
    { static uint8_t lb[1024]; uint32_t m = rt_log_take(&R, lb, sizeof lb); if (m) send_frame(mfd, RN_LINK_RT_LOG, lb, m); }
    { const uint8_t *tp; uint32_t m = rt_trace_take(&R, &tp); if (m) { send_frame(mfd, RN_LINK_RT_TRACE, tp, m); rt_trace_done(&R); } }
    }
    /* the page */
    if (serve) continue;
    if (el >= next_hello) { next_hello = el + 1; lab_send(phase == 14 ? reduced : (const uint8_t *)"h\0\0\0", 4); }
    if (knobs_on && el >= next_knobs) { next_knobs = el + 0.05; const int wide = phase < 20 ? RT_KNOB_MAX : 4; uint8_t p[4 + 4 * RT_KNOB_MAX]; float v[RT_KNOB_MAX] = { 1, page_thr >= 0 ? page_thr : thr, 0, 0 }; v[RT_KNOB_MAX - 1] = 0.77f; seq++; memcpy(p, &seq, 4); memcpy(p + 4, v, (size_t)wide * 4); lab_frame(RN_LINK_RT_IN, p, 4 + 4 * (uint32_t)wide); }   /* (the panel's four: arm, throttle, and lean and aux, which the Pi's program sets) */
    lab_read();
    switch (phase) {
      case 0: if (el > 1.5 && !sent) {   /* the program, in pieces, then go */
        for (uint32_t off = 0; off < total; off += 1024) { uint8_t d[16 + 1024] = { 'p' }; uint32_t id = 7, m2 = total - off < 1024 ? total - off : 1024; memcpy(d + 4, &id, 4); memcpy(d + 8, &total, 4); memcpy(d + 12, &off, 4); memcpy(d + 16, img + off, m2); lab_send(d, 16 + m2); }
        uint8_t g[12] = { 'g' }; uint32_t id = 7; memcpy(g + 4, &id, 4); memcpy(g + 8, &total, 4); lab_send(g, 12); sent = 1; phase = 1; phase_t = el;
      } break;
      case 1: if (R.act >= 0) { ok_prog = 1; uint32_t c = RT_CTL_CLEAR; lab_frame(RN_LINK_RT_CTL, &c, 4); phase = 2; phase_t = el; } else if (el - phase_t > 6) phase = 9; break;
      case 2: if (n_tel && tel_n > RT_T_S + RT_S_BASE && !((int)tel[RT_T_FLAGS] & RT_F_PANIC) && fabsf(tel[RT_T_S + RT_S_BASE] - 1398.05f) < 0.5f) { ok_flying = 1; phase = 3; phase_t = el; } else if (el - phase_t > 3) phase = 9; break;
      case 3: if (n_log_recs >= 10) { ok_logs = 1; uint32_t c[2] = { RT_CTL_TRACE, 10 }; lab_frame(RN_LINK_RT_CTL, c, 8); phase = 4; phase_t = el; } else if (el - phase_t > 3) phase = 9; break;
      case 4: if (traces_done) {
        int steps = 0; for (uint32_t at = 0; at + 8 <= trace_len;) { uint32_t b; memcpy(&b, trace + at + 4, 4); at += 8 + b; steps++; }
        ok_trace = steps == 10 && trace_pieces > 1; printf("    a trace of %d steps, %u bytes in %d pieces\n", steps, trace_len, trace_pieces);
        phase = 5; phase_t = el;
      } else if (el - phase_t > 3) phase = 9; break;
      case 5: { const char *s = "show"; lab_frame(RN_LINK_SETTING, s, 4); phase = 6; phase_t = el; } break;
      case 6: if (heard("a fake ESP32")) { ok_show = 1; phase = 10; phase_t = el; } else if (el - phase_t > 3) phase = 9; break;
      /* the Pi's program: up in pieces, 'g' 1 with its layout (50 a second; lean: knob 2, 0.25 until it runs, −1…1; aux: knob 3) */
      case 10: {
        for (uint32_t off = 0; off < ptotal; off += 1024) { uint8_t d[16 + 1024] = { 'p' }; uint32_t id = 8, m2 = ptotal - off < 1024 ? ptotal - off : 1024; memcpy(d + 4, &id, 4); memcpy(d + 8, &ptotal, 4); memcpy(d + 12, &off, 4); memcpy(d + 16, pimg + off, m2); lab_send(d, 16 + m2); }
        uint8_t g[12 + 12 + 32] = { 'g', 1 }; uint32_t id = 8, u[2] = { 4, 2 }; float hz = 50; memcpy(g + 4, &id, 4); memcpy(g + 8, &ptotal, 4); memcpy(g + 12, &hz, 4); memcpy(g + 16, u, 8);
        uint32_t i2 = 2, i3 = 3; float e2[3] = { 0.25f, -1, 1 }, e3[3] = { 0, -1e6f, 1e6f };
        memcpy(g + 24, &i2, 4); memcpy(g + 28, e2, 12); memcpy(g + 40, &i3, 4); memcpy(g + 44, e3, 12);
        lab_send(g, sizeof g); phase = 11; phase_t = el;
      } break;
      case 11: if (heard("pi program: ") && heard("loaded")) { ok_pi_load = 1; phase = 12; phase_t = el; } else if (el - phase_t > 4) phase = 9; break;
      case 12: if (el - phase_t > 0.5) {   /* not yet Run: its knobs at their values */
        ok_pi_safe = esp_nk >= 4 && fabsf(esp_k[2] - 0.25f) < 1e-6f && esp_k[3] == 0;
        printf("    before Run: the ESP32 gets lean %.3f, aux %.3f\n", esp_k[2], esp_k[3]);
        uint32_t c = RT_CTL_CLEAR; lab_frame(RN_LINK_RT_CTL, &c, 4); phase = 13; phase_t = el;
      } break;
      case 13: if (el - phase_t > 0.5 && n_pitel) {   /* Run: lean = throttle (no camera here), aux = the ESP32's u + running */
        const float u = R.show[1];
        ok_pi_sets = fabsf(esp_k[2] - 0.5f) < 1e-5f && fabsf(esp_k[3] - (u + 1)) < 0.05f && n_pilog > 0;
        printf("    after Run: the ESP32 gets lean %.3f, aux %.3f (its u %.3f + 1); the Pi's telemetry %d, log records %d\n", esp_k[2], esp_k[3], u, n_pitel, n_pilog);
        lab_send(reduced, sizeof reduced);
        frames_at = esp_frames; phase = 14; phase_t = el;
      } else if (el - phase_t > 4) phase = 9; break;
      case 14:
        if (!cap_traces && el - phase_t >= 0.2) {
          cap_fc = n_tel; cap_pi = n_pitel; cap_fc_log = n_log_recs; cap_pi_log = n_pilog; cap_traces = traces_done;
          uint32_t c[2] = { RT_CTL_TRACE, 10 }; lab_frame(RN_LINK_RT_CTL, c, 8);
        }
        /* Spaced farther apart than a program step; the intervening I/O polls must not consume fresh. */
        if (camera_sent < 5 && el - phase_t >= 0.05 + 0.13 * camera_sent) {
          struct sockaddr_in cmd = lab_to; cmd.sin_port = htons(14595);
          char frame[128]; int bytes = snprintf(frame, sizeof frame, "flow %.6f 0.033 0.02 0 1", now_s());
          sendto(lab, frame, (size_t)bytes, 0, (struct sockaddr *)&cmd, sizeof cmd);
          camera_sent++;
        }
        if (el - phase_t >= 1) {
        rate = (esp_frames - frames_at) / (el - phase_t); ok_pi_rate = rate > 50;
        cap_ok = telemetry_ack && n_tel - cap_fc >= 4 && n_tel - cap_fc <= 9 && n_pitel - cap_pi >= 4 && n_pitel - cap_pi <= 9
          && n_log_recs == cap_fc_log && n_pilog == cap_pi_log && traces_done > cap_traces;
        printf("    reduced stream: %d ESP32 and %d Pi snapshots, %d log records\n",
               n_tel - cap_fc, n_pitel - cap_pi, n_log_recs - cap_fc_log + n_pilog - cap_pi_log);
        lab_send("h\0\0\0", 4);
        printf("    knob frames to the ESP32: %.0f a second (the page sends 20)\n", rate);
        thr = 0.97f; phase = 15; phase_t = el;
      } break;
      case 15: if (R.panic && strstr(R.why, "Pi's program asked")) { ok_pi_panic = 1; thr = 0.5f; phase = 16; phase_t = el; } else if (el - phase_t > 3) phase = 9; break;
      case 16: if (el - phase_t > 0.3) { uint32_t c = RT_CTL_CLEAR; lab_frame(RN_LINK_RT_CTL, &c, 4); phase = 17; phase_t = el; } break;
      case 17: if (!R.panic && el - phase_t > 0.3) {   /* Run again: both fly on. A stop for the Pi alone: */
        uint32_t c[2] = { RT_CTL_STOP, 2 }; lab_frame(RN_LINK_RT_CTL, c, 8); phase = 18; phase_t = el;
      } else if (el - phase_t > 3) phase = 9; break;
      case 18: if (el - phase_t > 0.4) {
        ok_pi_only = !R.panic && fabsf(esp_k[2] - 0.25f) < 1e-6f && heard("pi: stopped from the IDE");
        printf("    the Pi's program stopped alone: the ESP32 %s, lean back to %.3f\n", R.panic ? "panicked" : "flies on", esp_k[2]);
        uint8_t g[12] = { 'g', 1 }; lab_send(g, 12); phase = 19; phase_t = el;   /* then no Pi program at all */
      } break;
      case 19: if (el - phase_t > 0.4) {
        ok_pi_gone = heard("pi program: none") && esp_k[2] == 0;   /* (the page's own value again) */
        phase = 20; phase_t = el;
      } break;
      /* a Pi program over 64 KB (near its most code): up in pieces (a little apart: the socket's buffer), the same layout */
      case 20: {
        if (!big_tries) big_said = said_n;   /* (from here: what it says as this one loads) */
        for (uint32_t off = 0; off < btotal; off += 1024) { uint8_t d[16 + 1024] = { 'p' }; uint32_t id = 9, m2 = btotal - off < 1024 ? btotal - off : 1024; memcpy(d + 4, &id, 4); memcpy(d + 8, &btotal, 4); memcpy(d + 12, &off, 4); memcpy(d + 16, bimg + off, m2); lab_send(d, 16 + m2); usleep(300); }
        uint8_t g[12 + 12 + 32] = { 'g', 1 }; uint32_t id = 9, u[2] = { 4, 2 }; float hz = 50; memcpy(g + 4, &id, 4); memcpy(g + 8, &btotal, 4); memcpy(g + 12, &hz, 4); memcpy(g + 16, u, 8);
        uint32_t i2 = 2, i3 = 3; float e2[3] = { 0.25f, -1, 1 }, e3[3] = { 0, -1e6f, 1e6f };
        memcpy(g + 24, &i2, 4); memcpy(g + 28, e2, 12); memcpy(g + 40, &i3, 4); memcpy(g + 44, e3, 12);
        lab_send(g, sizeof g); big_tries++; phase = 21; phase_t = el;
      } break;
      case 21: { char want[64]; snprintf(want, sizeof want, "pi program: %u bytes loaded", (unsigned)btotal);
        if (heard(want) && !again_at) {   /* asked again, as a page that missed the word: it says it again, and loads nothing */
          ok_pi_big = 1; again_at = said_n; again_t = el; frames_at = 0;
          uint8_t g[12] = { 'g', 1 }; uint32_t id = 9; memcpy(g + 4, &id, 4); memcpy(g + 8, &btotal, 4); lab_send(g, 12);
        } else if (again_at && (heard_since(again_at, want) || el - again_t > 1)) { ok_again = heard_since(again_at, want) && !heard_since(again_at, "pi: "); phase = 22; phase_t = el; }
        else if (again_at) { }
        else if (el - phase_t > 2) phase = big_tries < 2 ? 20 : 22;   /* (once more, if a piece got lost) */
      } break;
      /* one bigger than it takes: refused, saying how much it takes */
      case 22: { uint8_t g[12] = { 'g', 1 }; uint32_t id = 10, over = 256 * 1024 + 1; memcpy(g + 4, &id, 4); memcpy(g + 8, &over, 4); lab_send(g, 12); phase = 23; phase_t = el; } break;
      case 23: if (heard("is more than this Pi takes (262144)") || el - phase_t > 2) {
        ok_pi_cap = heard("262145 bytes is more than this Pi takes (262144)");
        ok_no_ask = ok_pi_big && !heard_since(big_said, "asked for panic");   /* (after an unload, a fresh runtime: no old panic ask carried over) */
        uint8_t g[12] = { 'g', 1 }; lab_send(g, 12);   /* (no Pi program again) */
        phase = 24; phase_t = el;
      } break;
      /* a Pi program that says it flies on without the page: the page quiet 1.2 s, then back, then quiet for good */
      case 24: if (el - phase_t > 0.3) {
        for (uint32_t off = 0; off < ctotal; off += 1024) { uint8_t d[16 + 1024] = { 'p' }; uint32_t id = 11, m2 = ctotal - off < 1024 ? ctotal - off : 1024; memcpy(d + 4, &id, 4); memcpy(d + 8, &ctotal, 4); memcpy(d + 12, &off, 4); memcpy(d + 16, cimg + off, m2); lab_send(d, 16 + m2); }
        uint8_t g[12 + 512] = { 'g', 1 }; uint32_t id = 11; memcpy(g + 4, &id, 4); memcpy(g + 8, &ctotal, 4); memcpy(g + 12, clay, clen); big_said = said_n; lab_send(g, 12 + clen); phase = 25; phase_t = el;
      } break;
      case 25: if (heard_since(big_said, "bytes loaded") && el - phase_t > 0.3) { ok_cov_load = 1; uint32_t c = RT_CTL_CLEAR; lab_frame(RN_LINK_RT_CTL, &c, 4); phase = 26; phase_t = el; } else if (el - phase_t > 3) { knobs_on = 0; phase = 7; phase_t = el; } break;
      case 26: if (el - phase_t > 1.5) { ok_cov_fc = R.cover == ((1u << 24) | 128u); ok_cov_load = ok_cov_load && !R.panic && esp_k[0] == 1 && esp_k[2] == 1; knobs_on = 0; phase = 27; phase_t = el; } break;
      case 27:
        if (R.panic) cov_gap_ok = 0;
        if (el - phase_t > 1.2) {
          cov_age = esp_k[3]; ok_cov_on = cov_gap_ok && esp_k[0] == 0 && esp_k[1] == thr && esp_k[2] == 0 && cov_age > 1 && cov_age < 1.3f;
          printf("    the page quiet for %.2f s: the ESP32 %s, its button %.0f, throttle %.2f, the link's age as the Pi's program sees it %.2f s\n", el - phase_t, R.panic ? "panicked" : "flies on", esp_k[0], esp_k[1], cov_age);
          knobs_on = 1; phase = 28; phase_t = el;
        } break;
      case 28: if (R.panic) cov_gap_ok = 0; if (el - phase_t > 0.5) { ok_cov_back = cov_gap_ok && esp_k[0] == 1 && esp_k[2] == 1 && esp_k[3] < 0.2f && heard("pi: the page is back");
        /* another page (a tab opened again): another socket, its throttle at 0.1, not the 0.5 it flies with */
        close(lab); lab = socket(AF_INET, SOCK_DGRAM, 0); page_thr = 0.1f; kept_recs = 0; next_hello = 0; phase = 32; phase_t = el; } break;
      case 32: if (R.panic) cov_gap_ok = 0; if (el - phase_t > 0.7) {
        ok_take = cov_gap_ok && esp_k[1] == thr && kept_recs >= 2 && n_kept == 4 && kept[1] == thr && kept[0] == 0;
        printf("    another page, its throttle at %.2f: the ESP32 gets %.2f; told its knobs %d times\n", page_thr, esp_k[1], kept_recs);
        page_thr = 0.2f; phase = 33; phase_t = el; } break;   /* (the person moves it) */
      case 33: if (el - phase_t > 0.3 && !kept_recs) ok_taken = cov_gap_ok && esp_k[1] == 0.2f;
        if (el - phase_t > 0.3 && kept_recs) kept_recs = 0;
        if (el - phase_t > 0.8) { knobs_on = 0; phase = 29; phase_t = el; } break;
      case 29: if (R.panic || el - phase_t > 5) {
        cov_end = el - phase_t; ok_cov_end = R.panic && cov_end > 1.5 && cov_end < 2.6; knobs_on = 1; phase = 30; phase_t = el;
        uint8_t g[12] = { 'g', 1 }; lab_send(g, 12);
      } break;
      case 30: if (el - phase_t > 0.4) { uint32_t c = RT_CTL_CLEAR; lab_frame(RN_LINK_RT_CTL, &c, 4); phase = 31; phase_t = el; } break;
      case 31: if (el - phase_t > 0.4) { knobs_on = 0; phase = 7; phase_t = el; } break;
      case 7: if ((int)tel[RT_T_FLAGS] & RT_F_PANIC && tel[RT_T_S + RT_S_BASE] == 1000) { ok_panic = 1; printf("    panicked %.2f s after the knobs stopped\n", el - phase_t); lab_send("s\0\0\0", 4); phase = 8; phase_t = el; } else if (el - phase_t > 3) phase = 9; break;
      case 8: if (heard("report: runtime: PANIC;") || el - phase_t > 3) { const uint8_t z[4] = { 'z', 3 }; lab_send(z, 4); knobs_on = 1; phase = 40; phase_t = el; } break;
      /* the ESP32's light sleep: asked for, kept through the knobs' heartbeat, over before a Run and before a program */
      case 40: if ((napping && slp_state == 3) || el - phase_t > 2) { ok_nap = napping && slp_state == 3 && slp_auto == 1; phase = 41; phase_t = el; } break;
      case 41: if (el - phase_t > 0.6) {
        ok_nap_stay = napping && !nap_lost; ok_nap_said = status_contains("the ESP32 runtime asleep;");
        uint32_t c = RT_CTL_CLEAR; lab_frame(RN_LINK_RT_CTL, &c, 4); phase = 42; phase_t = el; } break;
      case 42: if (!R.panic || el - phase_t > 2) {
        ok_nap_run = !R.panic && naps == 1; printf("    asleep, then Run: its outputs go %.2f s later\n", el - phase_t);
        uint32_t c = RT_CTL_PANIC; lab_frame(RN_LINK_RT_CTL, &c, 4); phase = 43; phase_t = el; } break;
      case 43: if (el - phase_t > 0.5) { const uint8_t z[4] = { 'z', 3 }; lab_send(z, 4); phase = 44; phase_t = el; } break;
      case 44: if (napping || el - phase_t > 2) {
        big_said = said_n;
        for (uint32_t off = 0; off < total; off += 1024) { uint8_t d[16 + 1024] = { 'p' }; uint32_t id = 12, m2 = total - off < 1024 ? total - off : 1024; memcpy(d + 4, &id, 4); memcpy(d + 8, &total, 4); memcpy(d + 12, &off, 4); memcpy(d + 16, img + off, m2); lab_send(d, 16 + m2); }
        uint8_t g[12] = { 'g' }; uint32_t id = 12; memcpy(g + 4, &id, 4); memcpy(g + 8, &total, 4); lab_send(g, 12); phase = 45; phase_t = el; } break;
      case 45: if (heard_since(big_said, "esp32: program started") || heard_since(big_said, "esp32: swapped") || el - phase_t > 5) { ok_nap_up = el - phase_t <= 5 && naps == 2; phase = 9; } break;
    }
  }
  CHECK(ok_prog, "the program goes up through the Pi and starts on the ESP32");
  CHECK(ok_flying, "cleared from the page: its outputs come back as telemetry (%.2f µs on motor 1)", tel_n > RT_T_S + RT_S_BASE ? tel[RT_T_S + RT_S_BASE] : -1);
  CHECK(ok_logs, "its log() lines come (%d records)", n_log_recs);
  CHECK(ok_trace, "a trace of ten steps comes, in pieces");
  CHECK(ok_show, "a setting goes to the ESP32 and its answer comes");
  CHECK(ok_panic, "the page goes quiet: the runtime panics, outputs at their safe pulse");
  CHECK(heard("report: runtime: PANIC; a program runs; panic: the knobs stopped coming"), "status reports why the runtime halted");
  CHECK(ok_pi_load, "the Pi's program goes up and loads on the Pi");
  CHECK(ok_pi_safe, "before Run, the knobs it sets reach the ESP32 at their panel values");
  CHECK(ok_pi_sets, "after Run, the ESP32 gets the values the Pi's program sets (from the ESP32's own telemetry)");
  CHECK(camera_sent == 5 && camera_pulses == 5, "five camera readings each reach one Pi step as fresh (%d lean pulses)", camera_pulses);
  CHECK(ok_pi_rate, "the Pi sends the knobs at its program's rate, not just the page's (%.0f a second)", rate);
  CHECK(cap_ok, "the Pi acknowledges the reduced stream, caps both rates, omits logs and still forwards a requested trace");
  CHECK(ok_pi_panic, "the Pi's program asks for panic: the ESP32 panics, and says the Pi asked");
  CHECK(ok_pi_only, "a stop for the Pi alone: its knobs go back to their values, the ESP32 flies on");
  CHECK(ok_pi_big, "a Pi program of %u bytes (over the 64 KB a dfb_pi took before) goes up and loads", (unsigned)btotal);
  CHECK(ok_pi_cap, "one bigger than 256 KB is refused, saying how much this Pi takes");
  CHECK(ok_no_ask, "a Pi program loaded after one that asked for panic was taken away doesn't seem to ask too");
  CHECK(ok_wide && ok_wide_pi, "all 64 knobs a panel may have reach the ESP32, without a Pi program and with one");
  CHECK(ok_again, "asked again about the program it has just loaded, it says so again");
  CHECK(ok_cov_load, "a Pi program with a cover loads, with the layout the page sends");
  CHECK(ok_cov_fc, "and the Pi tells the ESP32 which of its own values say it flies");
  CHECK(ok_cov_on, "the page quiet in flight: the ESP32 flies on, the button let go, the throttle as it was (the Pi's program sees %.2f s)", cov_age);
  CHECK(ok_cov_back, "the page back: its knobs again, nothing stopped");
  CHECK(ok_take, "another page while it flies: the throttle stays as the drone has it, and the page is told");
  CHECK(ok_taken, "the person moves it there: it is theirs, and the telling ends");
  CHECK(ok_cov_end, "quiet for good: once the program no longer flies, the link watch stops everything (%.2f s after the page)", cov_end);
  CHECK(ok_pi_gone, "no Pi program: the page's knobs go to the ESP32 as they are");
  CHECK(ok_nap, "put to sleep: the ESP32 sleeps, and the page is told");
  CHECK(ok_nap_stay && ok_nap_said, "it sleeps on through the knobs' heartbeat, nothing sent to it meanwhile; status says so");
  CHECK(ok_nap_run, "Run wakes it first, then runs");
  CHECK(ok_nap_up, "a program sent to it wakes it first, and gets there whole");
  CHECK(!nap_lost && !heard("asleep") && !heard("awake:"), "nothing was said to it while it slept (%d bytes), and its sleep isn't in the program's words", nap_lost);
  CHECK(status_contains("the ESP32 runtime outputs held;"), "monitor hears runtime telemetry with the Pi program unloaded");
  {
    int n = 0; static int seen[256]; char file[600]; snprintf(file, sizeof file, "%s", argv[1]); char *sl = strrchr(file, '/'); snprintf(sl ? sl + 1 : file, sizeof file - (size_t)(sl ? sl + 1 - file : 0), "flight_log.bin");
    const uint32_t size = flight_log(&n, seen, file);
    printf("    %d flight logs; the longest %u bytes: %d telemetry, %d of the Pi's program, %d knobs, %d camera, %d log lines and %d of the Pi's, %d commands, %d reports\n", n, size,
           seen[RN_LINK_RT_TEL], seen[0xA4], seen[0xB2], seen[0xB3], seen[RN_LINK_RT_LOG], seen[0xA5], seen[0xB6], seen[RN_LINK_REPORT]);
    CHECK(n >= 1 && size && seen[RN_LINK_RT_TEL] > 300 && seen[0xA4] > 50 && seen[0xB2] > 100 && seen[0xB3] == 5 && seen[RN_LINK_RT_LOG] && seen[0xA5] && seen[0xB6] && seen[RN_LINK_REPORT] && seen[0xB8] == 1,
          "the runs were logged by themselves, and the log comes down whole: telemetry, the Pi's program, knobs, camera, log lines, commands, power");
  }
  usleep(1100000);
  CHECK(status_contains("the ESP32 runtime telemetry stale;"), "monitor detects interrupted runtime telemetry");
  kill(pid, SIGTERM); waitpid(pid, 0, 0);
  printf(fails ? "%d FAILED\n" : "the runtime through the Pi: ok\n", fails);
  return fails ? 1 : 0;
}
