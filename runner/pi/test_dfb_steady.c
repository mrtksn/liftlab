/* A real dfb_pi that must not stop, wait or send old commands: a UART that takes nothing for a while (a pseudo-terminal
 * nobody reads), another program on its port, its command port taken, files sent while the drone's program runs.
 *   sh runner/pi/build.sh && cc -I.. -I../fc -o test_dfb_steady test_dfb_steady.c ../rn_link.c ../rn.c -lm -lutil && ./test_dfb_steady ./dfb_pi */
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
#include <netinet/in.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
static int fails;
#define CHECK(ok, ...) do { int ok_ = !!(ok); printf("%s ", ok_ ? "  ok  " : "  FAIL"); printf(__VA_ARGS__); printf("\n"); if (!ok_) fails++; } while (0)
/* The UART takes nothing (1), or goes on (0). Linux's pseudo-terminal swallows far more than a UART before it is full:
 * there its output is stopped, as a UART's is by flow control. */
static char uart_name[64];
static void stall(int on) {
#ifdef __linux__
  int f = open(uart_name, O_RDWR | O_NOCTTY | O_NONBLOCK); if (f < 0 || tcflow(f, on ? TCOOFF : TCOON)) perror("tcflow"); if (f >= 0) close(f);
#else
  (void)on;
#endif
}
static double now_s(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }
enum { PORT = 14597, LAB = 14598 };
static pid_t child; static char log_[32768]; static int log_n, out_fd, cmd, lab, mfd;
static uint32_t seq, seen, oldest, n_in, n_bad; static int running;   /* the page's knob frames; what came out of the UART */
static rn_link L; static uint8_t lbuf[9000]; static double last_rx;
static void to(int s, int port, const void *p, size_t n) { struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons((uint16_t)port), .sin_addr.s_addr = htonl(INADDR_LOOPBACK) }; sendto(s, p, n, 0, (struct sockaddr *)&a, sizeof a); }
static void knobs(void) { uint8_t d[4 + 4 + 8 * 4] = { 'f', RN_LINK_RT_IN }; seq++; memcpy(d + 4, &seq, 4); to(lab, LAB, d, sizeof d); }
static void telemetry(void) {
  static float tel[RT_T_S + RT_S_BASE]; uint8_t fr[64 + RT_TEL_MAX * 4]; tel[RT_T_STEP] += 10; tel[RT_T_FLAGS] = running ? RT_F_PROGRAM : RT_F_PROGRAM | RT_F_PANIC;
  const uint32_t n = rn_link_frame(fr, sizeof fr, RN_LINK_RT_TEL, (const uint8_t *)tel, sizeof tel); if (write(mfd, fr, n) < 0) {}
}
static void uart(void) {   /* as the ESP32 reads it: a frame that stopped halfway is forgotten after 50 ms */
  uint8_t b[4096]; ssize_t n; const double t = now_s(); if (L.state && t - last_rx > 0.05) rn_link_reset(&L);
  while ((n = read(mfd, b, sizeof b)) > 0) { last_rx = now_s(); for (ssize_t i = 0; i < n; i++) { const int k = rn_link_feed(&L, b[i]); if (k < 0) n_bad++; if (k == RN_LINK_RT_IN) { memcpy(&seen, lbuf, 4); if (!n_in++) oldest = seen; } } }
}
static void run(double s, int read_uart) {
  static double k_t, tel_t; uint8_t junk[4096];
  for (const double t0 = now_s(); now_s() - t0 < s;) {
    const double t = now_s(); if (t - k_t > 0.005) { k_t = t; knobs(); } if (t - tel_t > 0.02) { tel_t = t; telemetry(); }
    if (read_uart) uart();
    while (recv(lab, junk, sizeof junk, MSG_DONTWAIT) > 0) {}
    const ssize_t r = read(out_fd, log_ + log_n, sizeof log_ - 1 - (size_t)log_n); if (r > 0) { log_n += (int)r; log_[log_n] = 0; }
    usleep(1000);
  }
}
static int alive(void) { return waitpid(child, NULL, WNOHANG) == 0; }
static void ask(const char *q, char *a, int an) { while (recv(cmd, a, (size_t)an, MSG_DONTWAIT) > 0) {} to(cmd, PORT, q, strlen(q)); a[0] = 0; for (double t0 = now_s(); now_s() - t0 < 1;) { run(0.01, 1); const ssize_t n = recv(cmd, a, (size_t)an - 1, MSG_DONTWAIT); if (n > 0) { a[n] = 0; return; } } }
int main(int argc, char **argv) {
  const char *dfb = argc > 1 ? argv[1] : "./dfb_pi"; setvbuf(stdout, NULL, _IONBF, 0); rn_link_init(&L, lbuf, sizeof lbuf);
  int sfd; char name[64]; struct termios tio; memset(&tio, 0, sizeof tio); cfmakeraw(&tio);
  if (openpty(&mfd, &sfd, name, &tio, NULL)) { perror("openpty"); return 1; }
  cmd = socket(AF_INET, SOCK_DGRAM, 0); lab = socket(AF_INET, SOCK_DGRAM, 0);
  int taken = socket(AF_INET, SOCK_DGRAM, 0); struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(PORT), .sin_addr.s_addr = htonl(INADDR_ANY) };
  if (bind(taken, (struct sockaddr *)&a, sizeof a)) { perror("bind"); return 1; }
  int other = open(name, O_RDWR | O_NOCTTY); flock(other, LOCK_EX);
  int outp[2]; if (pipe(outp)) return 1;
  child = fork();
  if (!child) { dup2(outp[1], 1); dup2(outp[1], 2); close(other); close(taken); char p[8], l[8]; snprintf(p, 8, "%d", PORT); snprintf(l, 8, "%d", LAB);
    execl(dfb, "dfb_pi", "--link", name, "--baud", "115200", "--port", p, "--lab-port", l, "--keep-pi", "-", "--link-watch", "0", (char *)0); _exit(1); }
  out_fd = outp[0]; fcntl(out_fd, F_SETFL, O_NONBLOCK); fcntl(mfd, F_SETFL, O_NONBLOCK);

  run(1.5, 1); CHECK(alive() && strstr(log_, "another program has") && !n_in, "another program on the port: it waits, sends nothing, doesn't stop");
  flock(other, LOCK_UN); close(other); run(2, 1);
  CHECK(alive() && n_in > 50, "the port free: it goes on by itself (%u knob frames)", n_in);
  { int second = open(name, O_RDWR | O_NOCTTY | O_NONBLOCK); CHECK(second >= 0 && flock(second, LOCK_EX | LOCK_NB) < 0, "the port is its alone now"); if (second >= 0) close(second); }
  char r[2000]; CHECK(strstr(log_, "commands: UDP port"), "its command port taken: said");
  close(taken); run(1.6, 1); ask("status", r, sizeof r); CHECK(strstr(r, "telemetry"), "free again: commands are heard (%.60s)", r);

  snprintf(uart_name, sizeof uart_name, "%s", name); const uint32_t before = seq; stall(1); run(1.5, 0); stall(0); CHECK(alive(), "the UART takes nothing for 1.5 s: it doesn't stop");
  CHECK(strstr(log_, "the UART took nothing"), "and says so");
  n_in = 0; const double t0 = now_s(); while (!n_in && now_s() - t0 < 1) run(0.005, 1);
  const uint32_t first = oldest; run(0.5, 1);
  CHECK(n_in > 20 && seq - seen < 10, "then commands go out again (%u, the last %u of %u)", n_in, seen, seq);
  { uint32_t old = 0; (void)before; (void)first; n_in = 0; for (int i = 0; i < 200; i++) { run(0.005, 1); if (n_in && seq - oldest > 40) old++; n_in = 0; } CHECK(!old, "none of them old"); }
  ask("status", r, sizeof r); CHECK(strstr(r, "the UART stalled"), "status says it");

  running = 1; run(0.5, 1); ask("file x.txt 3 00000000", r, sizeof r); CHECK(strstr(r, "Stop motors first"), "a file while the drone's program runs: refused (%s)", r);
  running = 0; run(0.5, 1); ask("file x.txt 3 00000000", r, sizeof r); CHECK(r[0] && !strstr(r, "Stop motors"), "stopped: taken (%s)", r);

  stall(1); kill(child, SIGTERM); int st = 0; const double q = now_s(); while (waitpid(child, &st, WNOHANG) == 0 && now_s() - q < 6) run(0.01, 0);
  CHECK(WIFEXITED(st) && now_s() - q < 4, "asked to stop while the UART takes nothing: it stops (%.1f s)", now_s() - q);
  if (fails) printf("--- dfb_pi said:\n%s\n", log_);
  printf(fails ? "%d FAILED\n" : "all passed\n", fails); return fails != 0;
}
