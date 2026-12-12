/* The link's watch in a real dfb_pi (dfb_pi.c, --link-watch): a fake ESP32 behind a pseudo-terminal sends only
 * noise and a damaged frame; dfb_pi opens its port again and says what came; then telemetry comes, and it is heard
 * on the port it opened again.
 *   sh runner/pi/build.sh && cc -I.. -I../fc -o test_link_watch test_link_watch.c ../rn_link.c ../rn.c -lutil && ./test_link_watch ./dfb_pi */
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
#include <sys/socket.h>
#include <sys/wait.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

static int fails;
#define CHECK(ok, ...) do { int ok_ = (ok); printf("%s ", ok_ ? "  ok  " : "  FAIL"); printf(__VA_ARGS__); printf("\n"); if (!ok_) fails++; } while (0)
static double now_s(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }
static pid_t child;
static char log_[16384]; static int log_n;   /* dfb_pi's output */
static int out_fd, cmd;
static void pump(void) { ssize_t r = read(out_fd, log_ + log_n, sizeof log_ - 1 - (size_t)log_n); if (r > 0) { log_n += (int)r; log_[log_n] = 0; } }
static void status(char *reply, int rn) {   /* "status" on its command port */
  struct sockaddr_in to = { .sin_family = AF_INET, .sin_port = htons(14596), .sin_addr.s_addr = htonl(INADDR_LOOPBACK) };
  sendto(cmd, "status", 6, 0, (struct sockaddr *)&to, sizeof to); reply[0] = 0;
  for (double t0 = now_s(); now_s() - t0 < 1;) { ssize_t n = recv(cmd, reply, (size_t)rn - 1, MSG_DONTWAIT); if (n > 0) { reply[n] = 0; return; } usleep(5000); }
}

int main(int argc, char **argv) {
  const char *dfb = argc > 1 ? argv[1] : "./dfb_pi";
  setvbuf(stdout, NULL, _IONBF, 0);
  int mfd, sfd; char name[64]; struct termios tio; memset(&tio, 0, sizeof tio); cfmakeraw(&tio);
  if (openpty(&mfd, &sfd, name, &tio, NULL)) { perror("openpty"); return 1; }
  {   /* the navigation file dfb_pi wants ('DFNC', 1, 21 floats, CRC) */
    static uint8_t b[8 + 21 * 4 + 4]; float c[21] = { 0.3f, 0, 0, 0, 0, 0, 0.05f, 0, 0, -0.02f, 1, 0, 0, 0, 1, 0, 0, 0, 1, 3, 5 };
    uint32_t magic = 0x434E4644u, ver = 1; memcpy(b, &magic, 4); memcpy(b + 4, &ver, 4); memcpy(b + 8, c, sizeof c);
    uint32_t crc = rn_crc32(b, 8 + sizeof c); memcpy(b + 8 + sizeof c, &crc, 4);
    FILE *o = fopen("/tmp/test_link_watch.dnc", "wb"); if (!o) return 2; fwrite(b, 1, sizeof b, o); fclose(o);
  }
  int outp[2]; if (pipe(outp)) return 1;
  child = fork();
  if (!child) {
    dup2(outp[1], 1); dup2(outp[1], 2);
    execl(dfb, "dfb_pi", "--nav", "/tmp/test_link_watch.dnc", "--link", name, "--baud", "115200", "--port", "14596", "--lab-port", "0",
          "--keep-pi", "-", "--link-watch", "0.6", (char *)0);
    _exit(1);
  }
  out_fd = outp[0]; fcntl(out_fd, F_SETFL, O_NONBLOCK); fcntl(mfd, F_SETFL, O_NONBLOCK);
  cmd = socket(AF_INET, SOCK_DGRAM, 0);
  char reply[2000];

  /* 1. noise and a damaged frame, no telemetry: the port is opened again, and the log says what came */
  uint8_t fr[64 + RT_TEL_MAX * 4]; float tel[RT_T_S + RT_S_BASE]; memset(tel, 0, sizeof tel); tel[RT_T_STEP] = 1;
  const double t0 = now_s();
  while (now_s() - t0 < 1.6) {
    uint8_t junk[40]; for (int i = 0; i < 40; i++) junk[i] = (uint8_t)(i * 37 + 11);
    if (write(mfd, junk, sizeof junk) < 0) {}
    uint32_t n = rn_link_frame(fr, sizeof fr, RN_LINK_RT_TEL, (const uint8_t *)tel, sizeof tel); fr[n - 1] ^= 0x55;   /* (its CRC broken) */
    if (write(mfd, fr, n) < 0) {}
    { uint8_t drop[4096]; while (read(mfd, drop, sizeof drop) > 0) {} }   /* (what dfb_pi sends: zeros to wake it, asks) */
    pump(); usleep(20000);
  }
  status(reply, sizeof reply);
  const char *said = strstr(log_, "link: no telemetry for");
  CHECK(said && !strstr(said, " 0 bytes") && strstr(said, "0 frames") && !strstr(said, " 0 damaged") && strstr(said, "opened again"),
        "no telemetry: the port opened again, the log says what came (%.*s)", said ? (int)(strchr(said, '\n') ? strchr(said, '\n') - said : 80) : 4, said ? said : "none");
  CHECK(strstr(reply, "not heard yet") && strstr(reply, "port opened again") && strstr(reply, "damaged frames from the ESP32 in all"),
        "status says it: %.200s", reply);

  /* 2. telemetry: heard on the port it opened again, and the log says so */
  const double t1 = now_s(); int heard = 0;
  while (now_s() - t1 < 2 && !heard) {
    tel[RT_T_STEP] += 5; uint32_t n = rn_link_frame(fr, sizeof fr, RN_LINK_RT_TEL, (const uint8_t *)tel, sizeof tel);
    if (write(mfd, fr, n) < 0) {}
    { uint8_t drop[4096]; while (read(mfd, drop, sizeof drop) > 0) {} }
    pump(); heard = strstr(log_, "link: the ESP32 heard again") != 0; usleep(5000);
  }
  CHECK(heard, "telemetry heard again on the port opened again");
  status(reply, sizeof reply);
  CHECK(strstr(reply, "telemetry age") && !strstr(reply, "runtime not heard"), "status: heard (%.120s)", reply);

  kill(child, SIGTERM); waitpid(child, NULL, 0);
  if (fails) printf("--- dfb_pi said:\n%s\n", log_);
  printf(fails ? "%d FAILED\n" : "all passed\n", fails);
  return fails != 0;
}
