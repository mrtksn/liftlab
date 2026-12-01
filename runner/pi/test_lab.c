/* End-to-end test of the FC lab's tap (lab_tap.h): a fake ESP32 (the real flight core and program host flying
 * test_nav.c's plant, LTEL or TUNE_LTEL at 200 Hz while asked, TELEM at 20 Hz, programs taken as flight.c takes them)
 * behind a pseudo-terminal, the real ./dfb_pi in angle mode on it, and this as the page (through wifi_bridge.py it is
 * the same datagrams). It flies the sticks, says hello on the lab port, and checks:
 *   - the stream: LTEL with the commanded angular acceleration, TELEM, the commands sent, batched; the Pi's own
 *     sensors (LAB_PI) with the flow camera's readings (sent to dfb_pi's command port as dfb_flow sends them);
 *   - a program: its pieces with one held back (the Pi lists it missing), then all; it goes to the ESP32 as one frame
 *     while dfb_pi carries on, the ESP32 checks it, runs it in the background and swaps it in, in flight; its words
 *     come back as EVENT records; the commands never stopped for long;
 *   - a damaged image (wrong CRC) is refused before the ESP32 sees it; STATUS's REPORT comes back.
 *   node tools/export_program.js --link --edit attitudeControl=EDIT.js --out /tmp/lab.rnp
 *   sh build.sh && cc -O2 -I.. -I../fc -o test_lab test_lab.c ../fc/nav_core.c ../fc/map_core.c ../fc/fc_core.c ../rn_host.c ../rn.c ../rn_link.c ../rn_builtin.c -lm -lutil
 * (runner/test.sh does this, with a program from js/fc-lab-build.js, as the page builds it: tools/fc_lab_image.js)
 *   ./test_lab /tmp/lab.rnp                         (the test)
 *   ./test_lab --serve [--stir]                      (no test: a fake drone for fc-lab.html, on the ground until the
 *                                                   page's control panel flies it; --stir: it flies a stir by itself)
 * --dfb PATH runs another dfb_pi build (default ./dfb_pi); --lab-port N (default 14592); --baud N (921600; macOS's
 * pseudo-terminals take 115200 at most there, so that is its default: then plain LTEL comes, without the acceleration). */
#define _DEFAULT_SOURCE
#define main main_orig
#include "../fc/test_nav.c"
#undef main
#include "rn_link.h"
#ifdef __APPLE__
#include <util.h>
#else
#include <pty.h>
#endif
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

static double now_s(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }
static void write_file(const char *path, const void *p, size_t n) { FILE *f = fopen(path, "wb"); fwrite(p, 1, n, f); fclose(f); }
static void send_frame(int fd, uint8_t type, const void *p, uint32_t n) {
  static uint8_t fr[8192]; uint32_t len = rn_link_frame(fr, sizeof fr, type, (const uint8_t *)p, n);
  if (len) (void)!write(fd, fr, len);
}
/* the fake ESP32's words: its program host's events, as flight.c says them (EVENT frames) */
static int esp_fd = -1;
static void say(const char *s) { send_frame(esp_fd, RN_LINK_EVENT, s, (uint32_t)strlen(s)); }
static const char *EVN[] = { "", "program loaded, flying in the background", "program rejected", "program swapped in", "program fell back to the previous one", "the built-in program failed" };
static void host_event(void *ctx, int code, const char *what) { char s[120]; snprintf(s, sizeof s, "%s%s%s", EVN[code], what ? ": " : "", what ? what : ""); say(s); }
static void step_ms(void) {
  fc_imu m; memset(&m, 0, sizeof m); for (int j = 0; j < 3; j++) { m.gyro[j] = (float)(B.w[j] + 0.002 * gauss()); m.acc[j] = (float)(acc_b[j] + 0.05 * gauss()); }
  if (B.t == 0) m.acc[2] = 9.81f;
  m.have_gyro = 1; m.have_baro = (lround(B.t * 1000) % 40) == 0; m.baro_alt = (float)(B.p[2] + 50 + 0.05 * gauss());
  rn_host_tick(&HF, 0.001f); fc_step(&F, &m, 0.001f, 0, &O); plant_step(&B, &F.A, &O, 0.001);
  if (B.p[2] < 0) { B.p[2] = 0; if (B.v[2] < 0) B.v[2] = 0; }   /* (the ground) */
}

#define LAB_TEXT_T 0   /* (lab_tap.h LAB_TEXT) */
#define LAB_PI_T 0xA0  /* (lab_tap.h LAB_PI: 26 floats) */
static float last_pi[32], last_model[30 + 18 * 4]; static int model_len;
/* the page's side: the lab port */
static int lab = -1; static struct sockaddr_in lab_to;
static int nrec[256], said_n; static char said[64][200]; static float last_alpha[3]; static int alpha_nonzero;
static void lab_send(const void *p, size_t n) { sendto(lab, p, n, 0, (struct sockaddr *)&lab_to, sizeof lab_to); }
static uint8_t missing_bits[64]; static int got_missing;
static void lab_read(int quiet) {
  uint8_t d[2048]; ssize_t n;
  while ((n = recv(lab, d, sizeof d, MSG_DONTWAIT)) > 0) {
    if (d[0] == 'm' && n >= 12) { memset(missing_bits, 0, sizeof missing_bits); memcpy(missing_bits, d + 12, (size_t)(n - 12)); got_missing = 1; continue; }
    if (d[0] != 'b') continue;
    int k = d[1]; size_t at = 4;
    for (int r = 0; r < k && at + 8 <= (size_t)n; r++) {
      int type = d[at]; uint32_t len = d[at + 2] | (uint32_t)d[at + 3] << 8; const uint8_t *p = d + at + 8;
      nrec[type]++;
      if (type == LAB_PI_T && len >= sizeof last_pi) memcpy(last_pi, p, sizeof last_pi);
      if (type == 0xA1 && len >= 30 * 4) { model_len = (int)(len / 4); memcpy(last_model, p, len < sizeof last_model ? len : sizeof last_model); }   /* (lab_tap.h LAB_MODEL) */
      if (type == RN_LINK_TUNE_LTEL && len >= 4 * (FC_LT_N + 2 * 4 + 1 + 4)) {   /* (four motors, no servos, no steps: alpha after the LTEL part) */
        float f[64]; memcpy(f, p, len < sizeof f ? len : sizeof f); int nm = (int)f[17], nj = (int)f[18], base = FC_LT_N + 2 * nm + 2 * nj + 1 + 1;
        if (base + 3 <= (int)(len / 4)) { memcpy(last_alpha, f + base, 12); if (fabsf(last_alpha[0]) + fabsf(last_alpha[1]) > 0.01f) alpha_nonzero = 1; }
      }
      if ((type == LAB_TEXT_T || type == RN_LINK_EVENT || type == RN_LINK_REPORT) && said_n < 64) {
        snprintf(said[said_n], sizeof said[0], "%s%.*s", type == LAB_TEXT_T ? "lab: " : type == RN_LINK_EVENT ? "esp32: " : "report: ", (int)len, (const char *)p);
        if (!quiet) printf("    page | %s\n", said[said_n]);
        said_n++;
      }
      at += 8 + ((len + 3) & ~3u);
    }
  }
}
static int heard(const char *s) { for (int i = 0; i < said_n; i++) if (strstr(said[i], s)) return 1; return 0; }
static void put_piece(const uint8_t *img, uint32_t total, uint32_t id, uint32_t off) {
  uint8_t d[16 + 1024] = { 'p' }; uint32_t n = total - off < 1024 ? total - off : 1024;
  memcpy(d + 4, &id, 4); memcpy(d + 8, &total, 4); memcpy(d + 12, &off, 4); memcpy(d + 16, img + off, n); lab_send(d, 16 + n);
}
static void go(uint32_t total, uint32_t id) { uint8_t d[12] = { 'g' }; memcpy(d + 4, &id, 4); memcpy(d + 8, &total, 4); lab_send(d, sizeof d); }

static pid_t child;
static void stop(int sig) { if (child > 0) kill(child, SIGTERM); _exit(sig == SIGINT ? 0 : 1); }   /* (dfb_pi goes too) */
int main(int argc, char **argv) {
  const char *dfb = "./dfb_pi", *prog = NULL; int serve = 0, stir = 0, lab_port = 14592;
#ifdef __APPLE__
  const char *baud = "115200";
#else
  const char *baud = "921600";
#endif
  for (int i = 1; i < argc; i++) {
    if (!strcmp(argv[i], "--serve")) serve = 1;
    else if (!strcmp(argv[i], "--stir")) stir = 1;
    else if (!strcmp(argv[i], "--dfb") && i + 1 < argc) dfb = argv[++i];
    else if (!strcmp(argv[i], "--lab-port") && i + 1 < argc) lab_port = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--baud") && i + 1 < argc) baud = argv[++i];
    else prog = argv[i];
  }
  if (!serve && !prog) { fprintf(stderr, "test_lab PROGRAM.rnp | --serve\n"); return 2; }
  uint32_t lq; uint8_t *quad = read_file("../fc/testdata/quadx.dfa", &lq);
  start(quad, lq, 0); HF.event = host_event;
  write_file("/tmp/test_lab.dnc", cfg_blob, sizeof cfg_blob);
  write_file("/tmp/test_lab.dfa", quad, lq);
  {   /* the Pi's config for the learning (learn_core.h learn_config): the IMU at the centre, 25 °C, each motor's limits */
    float f[6 + 6 * 4 + 3]; int n = 0;
    f[n++] = 0; f[n++] = 0; f[n++] = 0; f[n++] = 1.2f; f[n++] = 25; f[n++] = 4;
    for (int i = 0; i < 4; i++) { f[n++] = 0; f[n++] = 90; f[n++] = 0.1f; f[n++] = 2500; f[n++] = 25; f[n++] = 0.4f; }
    f[n++] = 4; f[n++] = 0.02f; f[n++] = 60;
    static uint8_t b[12 + sizeof f]; uint32_t magic = 0x434C4644u, ver = 1;   /* 'DFLC' */
    memcpy(b, &magic, 4); memcpy(b + 4, &ver, 4); memcpy(b + 8, f, (size_t)n * 4);
    uint32_t crc = rn_crc32(b, 8 + (uint32_t)n * 4); memcpy(b + 8 + n * 4, &crc, 4);
    write_file("/tmp/test_lab.dlc", b, 12 + (size_t)n * 4);
  }
  int mfd, sfd; char name[64]; struct termios tio; memset(&tio, 0, sizeof tio); cfmakeraw(&tio);
  if (openpty(&mfd, &sfd, name, &tio, NULL)) { perror("openpty"); return 1; }
  esp_fd = mfd;
  int inp[2], outp[2]; if (pipe(inp) || pipe(outp)) return 1;
  char lp[16]; snprintf(lp, sizeof lp, "%d", lab_port);
  pid_t pid = fork();
  if (!pid) {
    dup2(inp[0], 0); dup2(outp[1], 1); dup2(outp[1], 2);
    execl(dfb, "dfb_pi", "--link", name, "--nav", "/tmp/test_lab.dnc", "--airframe", "/tmp/test_lab.dfa", "--pi", "/tmp/test_lab.dlc", "--no-navigation", "--port", "14593", "--lab-port", lp, "--baud", baud, (char *)0);
    _exit(1);
  }
  child = pid; signal(SIGINT, stop); signal(SIGTERM, stop); signal(SIGHUP, stop);
  fcntl(mfd, F_SETFL, O_NONBLOCK); fcntl(outp[0], F_SETFL, O_NONBLOCK);
  lab = socket(AF_INET, SOCK_DGRAM, 0); lab_to.sin_family = AF_INET; lab_to.sin_port = htons((uint16_t)lab_port); lab_to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  int flow_fd = socket(AF_INET, SOCK_DGRAM, 0); struct sockaddr_in cmd_to = lab_to; cmd_to.sin_port = htons(14593);   /* (dfb_flow's readings) */
  double next_flow = 0;
  static uint8_t img[48 * 1024]; uint32_t total = 0;
  if (prog) { FILE *f = fopen(prog, "rb"); if (!f) { perror(prog); return 2; } total = (uint32_t)fread(img, 1, sizeof img, f); fclose(f); }
  static uint8_t buf[48 * 1024]; rn_link L; rn_link_init(&L, buf, sizeof buf);
  double prog_from = -1, prep_s = 0, t0 = now_s(), next = t0, want_t = -10, tune_t = -10, last_cmd = 0, worst_gap = 0, next_hello = 0, next_stick = 0, next_tel = 0;
  int phase = 0, swapped_act = -1, swap_state = -1; double phase_t = 0, prog_rx_t = 0; float z_at_swap = 0;
  char out[8192]; int on = 0;
  if (serve) printf("fake drone: dfb_pi's FC lab on UDP port %d; relay it with\n  python3 runner/ground/wifi_bridge.py --drone 127.0.0.1 --lab-port %d\nCtrl+C stops it.\n", lab_port, lab_port);
  while (serve || now_s() - t0 < 40) {
    double el = now_s() - t0;
    ssize_t r = read(outp[0], out + on, sizeof out - 1 - on);
    if (r > 0) on += (int)r;
    for (char *nl; (nl = memchr(out, '\n', (size_t)on)); ) {
      *nl = 0; if (strncmp(out, "sticks:", 7) && (!serve || strstr(out, "lab") || strstr(out, "esp32"))) { printf("    pi | %s\n", out); fflush(stdout); }
      int k = (int)(nl - out) + 1; memmove(out, nl + 1, (size_t)(on - k)); on -= k;
    }
    if (on > 4000) on = 0;
    /* frames from the Pi, as flight.c takes them */
    uint8_t rx[4096]; ssize_t n = read(mfd, rx, sizeof rx);
    for (ssize_t i = 0; i < n; i++) {
      int type = rn_link_feed(&L, rx[i]);
      if (L.state == 3 && L.type == RN_LINK_PROGRAM && prog_from < 0) prog_from = el;   /* (a program's bytes: no command can come meanwhile) */
      if (type == RN_LINK_CMD && (L.len == 28 || L.len == 48)) {
        float v[12] = { 0 }; memcpy(v, L.buf, L.len); fc_cmd c = { v[0] > 0.5f, v[1], v[2], v[3], v[4], (int)v[5], v[6], L.len == 48 && v[7] > 0.5f, { v[8], v[9], v[10] }, v[11], 0, { 0 } };
        fc_command(&F, &c);
        if (last_cmd > 0 && el - last_cmd > worst_gap && el > 3) worst_gap = el - last_cmd;
        last_cmd = el;
      } else if (type == RN_LINK_WANT && L.len == 4) { float w; memcpy(&w, L.buf, 4); if ((int)w & 1) want_t = el; if ((int)w & 8) tune_t = el; }
      else if (type == RN_LINK_PROGRAM) {
        char s[96]; snprintf(s, sizeof s, "received a program: %u bytes; checking it", (unsigned)L.len); say(s); prog_rx_t = el;
        double p0 = now_s(); if (!rn_host_prepare(&HF, L.buf, L.len)) say("checked and self-tested"); prep_s = now_s() - p0;
      } else if (type == RN_LINK_STATUS) {
        char s[160]; snprintf(s, sizeof s, "%s: %s; flying slot %d (0 = built-in), candidate %d, phase %d", fc_state_name(F.state), F.why, HF.act, HF.cand, HF.phase);
        send_frame(mfd, RN_LINK_REPORT, s, (uint32_t)strlen(s));
      } else if (type == RN_LINK_SETTING && L.len == 4 && !memcmp(L.buf, "show", 4)) {   /* (its sensors, as flight.c says them) */
        const char *r1 = "sensor profiles: imu=0,0 baro=0,0 mag=-1,0", *r2 = "IMU: simulated (test_nav.c's plant); barometer: simulated; compass: none; airframe: 4 motors; flying program slot 0";
        send_frame(mfd, RN_LINK_REPORT, r1, (uint32_t)strlen(r1)); send_frame(mfd, RN_LINK_REPORT, r2, (uint32_t)strlen(r2));
      } else if (type == RN_LINK_SETTING && L.len == 4 && !memcmp(L.buf, "scan", 4)) {
        const char *r = "I2C on SDA 17, SCL 18: 0x68 MPU-6050 family IMU (or a clock chip); 0x77 BMP180, BMP280 or BME280 barometer;";
        send_frame(mfd, RN_LINK_REPORT, r, (uint32_t)strlen(r));
      } else if (type < 0) say("dropped a damaged or oversized frame");
    }
    /* 10 ms of flight in real time; LTEL every 5 ms while asked (TUNE_LTEL while asked for that too); TELEM at 20 Hz */
    while (now_s() < next) usleep(200);
    next += 0.01; if (next < now_s() - 0.1) next = now_s();
    for (int k = 0; k < 10; k++) {
      step_ms();
      if (k % 5 == 4 && el - want_t < 1.0) {
        static float lt[FC_LTEL_MAX + 4 + 16]; int m = fc_ltel(&F, lt), tune = el - tune_t < 1.0;
        if (tune) { m += fc_tuning_sample(&F, lt + m); m += fc_tune_status(&F, lt + m); }
        send_frame(mfd, tune ? RN_LINK_TUNE_LTEL : RN_LINK_LTEL, lt, (uint32_t)m * 4);
      }
    }
    if (el >= next_tel) {
      next_tel = el + 0.05; float t[36] = { 0 }; const float *R = F.R;
      t[0] = (float)F.t; t[1] = (float)F.state; t[2] = atan2f(R[7], R[8]) * 57.29578f; t[3] = -asinf(fmaxf(-1, fminf(1, R[6]))) * 57.29578f; t[4] = atan2f(R[3], R[0]) * 57.29578f;
      for (int k = 0; k < 3; k++) t[5 + k] = F.w[k] * 57.29578f;
      t[8] = F.alt_e; t[9] = F.vz_e; t[10] = 15.8f; t[11] = 450; t[12] = 520; t[13] = 1 | 2 | (F.att_ok ? 4 : 0) | 16; t[14] = (float)HF.act; t[15] = (float)F.trap;
      for (int i = 0; i < FC_MAX_MOTORS; i++) t[16 + i] = O.motor[i];
      send_frame(mfd, RN_LINK_TELEM, t, sizeof t);
    }
    /* the pilot: angle-mode sticks, renewed; a gentle stir on roll and pitch so the traces move */
    if (el > 1 && el >= next_stick && (!serve || stir)) {
      next_stick = el + 0.1; char s[96];
      double th = el < 3 ? 0 : el < 5 ? 0.85 : 0.5, r1 = el > 4 ? 0.25 * sin(el * 2.1) : 0, p1 = el > 4 ? 0.2 * sin(el * 1.3 + 1) : 0;
      snprintf(s, sizeof s, "sticks %d %.3f %.3f %.3f %.3f\n", el > 2, th, r1, p1, 0.0);   /* (the arm switch off, then on) */ (void)!write(inp[1], s, strlen(s));
    }
    /* the downward camera, as dfb_flow reports it to the command port: the ground's flow under it [rad/s] */
    if (el > 1 && el >= next_flow) {
      next_flow = el + 1.0 / 30; char s[160]; const double h = B.p[2] > 0.1 ? B.p[2] : 0.1;
      snprintf(s, sizeof s, "flow %.3f 0.033 %.4f %.4f %.2f 0 0 4.0 1.5 120 0.020 0.010\n", el, B.v[0] / h, B.v[1] / h, B.p[2] > 0.05 ? 0.8 : 0.1);
      sendto(flow_fd, s, strlen(s), 0, (struct sockaddr *)&cmd_to, sizeof cmd_to);
    }
    if (serve) continue;                                      /* (the page listens: a hello from here would take the stream from it) */
    if (el >= next_hello) { next_hello = el + 1; uint8_t h[4] = { 'h' }; lab_send(h, 4); }
    lab_read(0);
    /* the test's steps */
    if (phase == 0 && el > 8) {
      printf("  stream after 8 s: LTEL %d, TUNE_LTEL %d, TELEM %d, CMD %d records; commanded alpha (%.2f %.2f %.2f); state %s, z %.2f\n",
             nrec[RN_LINK_LTEL], nrec[RN_LINK_TUNE_LTEL], nrec[RN_LINK_TELEM], nrec[RN_LINK_CMD], last_alpha[0], last_alpha[1], last_alpha[2], fc_state_name(F.state), B.p[2]);
      int fast = atoi(baud) >= 460800, lt = nrec[fast ? RN_LINK_TUNE_LTEL : RN_LINK_LTEL];
      CHECK(lt > 600 && nrec[RN_LINK_TELEM] > 60 && nrec[RN_LINK_CMD] > 40 && (alpha_nonzero || !fast),
            "the page gets the fast telemetry (%s), TELEM and the commands", fast ? "TUNE_LTEL, with the commanded acceleration" : "LTEL at this speed");
      CHECK(F.state == FC_ARMED && B.p[2] > 0.3, "flying on the sticks (z %.2f)", B.p[2]);
      CHECK(nrec[0xA1] >= 5 && model_len == 30 + 18 * 4 && last_model[1] == 1 && last_model[2] == 4 && last_model[3] > 0.1f && fabsf(last_model[30 + 1 + 2]) > 1 && last_model[30 + 7 + 2] != 0,
            "the airframe and the learning's model come (%d records: %.0f motors, %.3f kg, motor 1 lifts %.1f m/s² at full thrust)", nrec[0xA1], last_model[2], last_model[3], last_model[30 + 1 + 2]);
      CHECK(nrec[LAB_PI_T] > 200 && last_pi[0] == 0 && last_pi[3] == 1 && fabsf(last_pi[6] - 0.8f) < 0.01f && last_pi[7] >= 0 && last_pi[7] < 0.2f && last_pi[10] == 120,
            "the Pi's own sensors come (%d records): no rangefinder here, the flow camera's latest (q %.2f, %.0f ms old)", nrec[LAB_PI_T], last_pi[6], last_pi[7] * 1000);
      /* a damaged image: a byte changed on the way */
      static uint8_t bad[sizeof img]; memcpy(bad, img, total); bad[total / 2] ^= 0x40;
      for (uint32_t off = 0; off < total; off += 1024) put_piece(bad, total, 1, off);
      go(total, 1); phase = 1; phase_t = el;
    }
    if (phase == 1 && el > phase_t + 1) {
      CHECK(heard("CRC isn't right") && !prog_rx_t, "a damaged image is refused on the Pi");
      /* the real one, one piece held back */
      for (uint32_t off = 0; off < total; off += 1024) if (off != 2048) put_piece(img, total, 2, off);
      got_missing = 0; go(total, 2); phase = 2; phase_t = el;
    }
    if (phase == 2 && got_missing) {
      int all_but = 1; uint32_t pieces = (total + 1023) / 1024;
      for (uint32_t k = 0; k < pieces; k++) if (((missing_bits[k / 8] >> (k % 8)) & 1) != (k != 2)) all_but = 0;
      CHECK(all_but, "the Pi lists the piece held back as missing (%u pieces)", (unsigned)pieces);
      put_piece(img, total, 2, 2048); go(total, 2); phase = 3; phase_t = el;
    }
    if (phase == 3 && HF.act != 0 && HF.phase == RN_PH_FLYING && swapped_act < 0) { swapped_act = HF.act; swap_state = F.state; z_at_swap = (float)B.p[2]; phase_t = el; phase = 4; }
    if (phase == 3 && el > phase_t + 6) { phase = 4; phase_t = el; }
    if (phase == 4 && el > phase_t + 2) { uint8_t s[4] = { 's' }; lab_send(s, 4); phase = 5; phase_t = el; }
    if (phase == 5 && el > phase_t + 1) break;
  }
  if (serve) return 0;
  lab_read(0);
  CHECK(heard("lab: program:") && heard("esp32: received a program") && heard("esp32: program loaded") && heard("esp32: program swapped in"),
        "the program goes through the Pi to the ESP32, loads and swaps in; the page hears each step");
  CHECK(swapped_act > 0 && swap_state == FC_ARMED && z_at_swap > 0.3 && F.state == FC_ARMED && B.p[2] > 0.3,
        "it swapped in flight (slot %d) and the drone flies on (z %.2f, now %.2f, %s)", swapped_act, z_at_swap, B.p[2], fc_state_name(F.state));
  double busy = prog_rx_t - prog_from + prep_s;   /* the program's own time on the line, and this fake's checking it */
  CHECK(worst_gap < busy + 0.1, "the commands stopped only while the program's bytes came (longest gap %.0f ms; the program took %.0f ms on the line, %.0f ms to check)",
        worst_gap * 1000, (prog_rx_t - prog_from) * 1000, prep_s * 1000);
  CHECK(heard("report: armed") && heard("flying slot 1"), "STATUS's report comes back to the page");
  kill(pid, SIGTERM); usleep(200000); waitpid(pid, NULL, WNOHANG);
  printf(fails ? "FC lab: %d FAILED\n" : "FC lab: ok\n", fails);
  return fails ? 1 : 0;
}
