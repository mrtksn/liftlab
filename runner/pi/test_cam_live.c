/* The camera's live pictures (cam_live.h): asked for, sent in pieces at the pace asked, put together again, as they are or as
 * JPEGs; the flight log's asked for beside them; nobody asking: nothing sent.
 *   cc -Wall -Wextra runner/pi/test_cam_live.c -o /tmp/tcl && /tmp/tcl */
#include <arpa/inet.h>
#include <math.h>
#include <poll.h>
#include <stdio.h>
#include <unistd.h>
#include "cam_live.h"
static int fails;
#define CHECK(ok, ...) do { if (!(ok)) { fails++; printf("FAIL  "); printf(__VA_ARGS__); printf("\n"); } } while (0)
/* the next datagram, once it is through (this computer's own network takes a moment); -1: none came */
static ssize_t next(int fd, void *b, size_t n) { struct pollfd p = { fd, POLLIN, 0 }; return poll(&p, 1, 50) > 0 ? recv(fd, b, n, MSG_DONTWAIT) : -1; }
static const char *recv_lines(int fd, char *s, size_t n) { size_t k = 0; ssize_t r; while (k + 2 < n && (r = next(fd, s + k, n - k - 2)) > 0) { k += (size_t)r; s[k++] = '|'; } s[k] = 0; return s; }
int main(void) {
  int a = socket(AF_INET, SOCK_DGRAM, 0), b = socket(AF_INET, SOCK_DGRAM, 0); struct sockaddr_in at = { .sin_family = AF_INET }; at.sin_addr.s_addr = htonl(INADDR_LOOPBACK); socklen_t al = sizeof at;
  if (bind(b, (struct sockaddr *)&at, sizeof at) || getsockname(b, (struct sockaddr *)&at, &al)) { perror("bind"); return 2; }
  int big = 1 << 20; setsockopt(b, SOL_SOCKET, SO_RCVBUF, &big, sizeof big);
  static cam_live C; static cam_asked A; char said[64]; static uint8_t pic[20 + 128 * 96]; const uint16_t wh[2] = { 128, 96 }; const uint32_t frame = 70000; const float e[3] = { 8, 2, 1.5f }, M[4] = { 0, 1, -1, 0 }, pos[3] = { 0.01f, 0.02f, -0.03f };
  memcpy(pic, wh, 4); memcpy(pic + 4, &frame, 4); memcpy(pic + 8, e, 12); for (int i = 0; i < 128 * 96; i++) pic[20 + i] = (uint8_t)(i * 7 + i / 128);
  /* what dfb_flow is asked for: read back from the port, a line each */
  #define SAID() (said[0] = 0, recv_lines(b, said, sizeof said))
  CHECK(!cam_ask(&A, &C, 0, 0, 5, a, &at, 10) && !cam_live_picture(&C, a, 0, pic, sizeof pic, 10, 10, 0.0025f, 640, 0, M, pos), "nobody asks: nothing");
  CHECK(cam_ask(&A, &C, 0, 80, 5, a, &at, 10) == 1 && !strcmp(SAID(), "pic 80 5|"), "only the log: %s", said);
  const uint8_t ask[4] = { 'v', 3, 130, 0 }; cam_live_msg(&C, &at, ask, 4, 10);
  CHECK(cam_ask(&A, &C, 0, 0, 5, a, &at, 10) == 1 && !strcmp(SAID(), "live 128 3 0|"), "the page: %s", said);
  CHECK(!cam_ask(&A, &C, 0, 80, 5, a, &at, 10.5) && cam_ask(&A, &C, 0, 80, 5, a, &at, 11.1) == 2 && !strcmp(SAID(), "pic 80 5|live 128 3 0|"), "both, each as it wants them, once a second: %s", said);
  CHECK(cam_ask(&A, &C, 0, 160, 5, a, &at, 11.2) == 1 && !strcmp(SAID(), "pic 160 5|"), "another size: at once: %s", said);
  { const uint8_t small[6] = { 'v', 3, 130, 0, 0, 80 }; cam_live_msg(&C, &at, small, 6, 10); cam_asked X = A; CHECK(cam_ask(&X, &C, 0, 0, 5, a, &at, 11.3) == 1 && !strcmp(SAID(), "live 128 3 80|") && !cam_ask(&X, &C, 2, 0, 5, a, &at, 12.9), "compressed, of the downward camera alone: %s", said); cam_live_msg(&C, &at, ask, 4, 10); }
  int sent = 0, n = 0; for (int i = 0; i < 60; i++) { const double t = 10 + i / 30.0; n = cam_live_picture(&C, a, 0, pic, sizeof pic, t - 0.02, t, 0.0025f, 640, 1, M, pos); if (n) { sent++; CHECK(n == 10, "pieces: %d", n); } }
  CHECK(sent == 6 || sent == 7, "two seconds at 3 a second: %d pictures", sent);
  static uint8_t got[CAM_LIVE_HEAD + 128 * 96 + 2000]; uint8_t m[2000]; int k = 0; uint32_t ms = 0, fr = 0;
  for (; k < 10; k++) { const ssize_t r = next(b, m, sizeof m); if (r < 12) break; CHECK(m[0] == 'V' && m[1] == k && m[2] == 10 && r <= 1400, "piece %d: %d of %d, %d bytes", k, m[1], m[2], (int)r); memcpy(&ms, m + 4, 4); memcpy(&fr, m + 8, 4); memcpy(got + k * CAM_LIVE_PIECE, m + 12, (size_t)r - 12); }
  float f[12]; memcpy(f, got + 4, sizeof f);
  CHECK(k == 10 && ms == 9980 && fr == 70000 && !memcmp(got, wh, 4) && !memcmp(got + CAM_LIVE_HEAD, pic + 20, 128 * 96), "put together: %d pieces, %u ms, frame %u", k, (unsigned)ms, (unsigned)fr);
  CHECK(f[0] == 8 && f[2] == 1.5f && fabsf(f[3] + 0.0125f) < 1e-6f && fabsf(f[4] - 0.0125f) < 1e-6f && f[6] == 1 && f[7] == -1 && f[11] == -0.03f, "its head: %g %g %g %g", f[3], f[4], f[6], f[11]);
  {   /* another camera's: only for a page that knows them, at a pace of its own, its number with it */
    static cam_other O[CAM_N]; const uint8_t all[5] = { 'v', 3, 128, 0, 1 }; while (next(b, m, sizeof m) > 0) {}
    CHECK(cam_other_line(O, "cam 2 0.003100 1 320", &at, 12) == 2 && O[2].raw_w == 320 && O[2].mirror && fabsf(O[2].rad - 0.0031f) < 1e-7f && !cam_other_line(O, "cam 16 0 0 320", &at, 12) && !cam_other_line(O, "cam 0 0 0 320", &at, 12), "a camera says it is there");
    CHECK(!cam_live_picture(&C, a, 2, pic, sizeof pic, 12.5, 12.5, 0, 320, 0, M, pos), "a page that doesn't know it");
    cam_live_msg(&C, &at, all, 5, 12.5); CHECK(cam_live_picture(&C, a, 0, pic, sizeof pic, 12.5, 12.5, 0.0025f, 640, 0, M, pos) == 10 && cam_live_picture(&C, a, 2, pic, sizeof pic, 12.5, 12.5, 0, 320, 0, M, pos) == 10, "both at once");
    int of[2] = { 0, 0 }; ssize_t r; while ((r = next(b, m, sizeof m)) > 0) { CHECK(m[3] == 0 || m[3] == 2, "whose: %d", m[3]); of[m[3] == 2]++; } CHECK(of[0] == 10 && of[1] == 10, "%d and %d pieces", of[0], of[1]);
  }
  {   /* a JPEG: as long as it is */
    static uint8_t j[20 + 3000]; memcpy(j, pic, 20); for (int i = 0; i < 3000; i++) j[20 + i] = (uint8_t)(i * 5); j[20] = 0xFF; j[21] = 0xD8; while (next(b, m, sizeof m) > 0) {}
    CHECK(cam_live_picture(&C, a, 0, j, sizeof j, 13.2, 13.2, 0.0025f, 640, 0, M, pos) == 3, "a JPEG in 3 pieces"); int at2 = 0; ssize_t r; while ((r = next(b, m, sizeof m)) > 12) { memcpy(got + at2, m + 12, (size_t)r - 12); at2 += (int)r - 12; }
    CHECK(at2 == CAM_LIVE_HEAD + 3000 && !memcmp(got, wh, 4) && !memcmp(got + CAM_LIVE_HEAD, j + 20, 3000), "put together: %d bytes", at2); j[21] = 0; CHECK(!cam_live_picture(&C, a, 0, j, sizeof j, 14.4, 14.4, 0.0025f, 640, 0, M, pos), "neither a whole picture nor a JPEG");
  }
  CHECK(!cam_live_picture(&C, a, 0, pic, sizeof pic, 17, 17, 0.0025f, 640, 0, M, pos) && !cam_ask(&A, &C, 0, 0, 5, a, &at, 17), "the page gone: nothing more");
  CHECK(!cam_live_picture(&C, a, 0, pic, sizeof pic - 5, 10, 10, 0.0025f, 640, 0, M, pos), "a cut picture is left out");
  close(a); close(b); printf(fails ? "%d FAILED\n" : "the camera's pictures live: ok\n", fails); return fails > 0;
}
