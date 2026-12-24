/* The camera's live pictures (cam_live.h): asked for, sent in pieces at the pace asked, put together again; the flight log's
 * size wins; nobody asking: nothing sent.
 *   cc -Wall -Wextra runner/pi/test_cam_live.c -o /tmp/tcl && /tmp/tcl */
#include <arpa/inet.h>
#include <math.h>
#include <stdio.h>
#include <unistd.h>
#include "cam_live.h"
static int fails;
#define CHECK(ok, ...) do { if (!(ok)) { fails++; printf("FAIL  "); printf(__VA_ARGS__); printf("\n"); } } while (0)
int main(void) {
  int a = socket(AF_INET, SOCK_DGRAM, 0), b = socket(AF_INET, SOCK_DGRAM, 0); struct sockaddr_in at = { .sin_family = AF_INET }; at.sin_addr.s_addr = htonl(INADDR_LOOPBACK); socklen_t al = sizeof at;
  if (bind(b, (struct sockaddr *)&at, sizeof at) || getsockname(b, (struct sockaddr *)&at, &al)) { perror("bind"); return 2; }
  int big = 1 << 20; setsockopt(b, SOL_SOCKET, SO_RCVBUF, &big, sizeof big);
  static cam_live C; int w = 0, hz = 0; static uint8_t pic[20 + 128 * 96]; const uint16_t wh[2] = { 128, 96 }; const uint32_t frame = 70000; const float e[3] = { 8, 2, 1.5f }, M[4] = { 0, 1, -1, 0 }, pos[3] = { 0.01f, 0.02f, -0.03f };
  memcpy(pic, wh, 4); memcpy(pic + 4, &frame, 4); memcpy(pic + 8, e, 12); for (int i = 0; i < 128 * 96; i++) pic[20 + i] = (uint8_t)(i * 7 + i / 128);
  CHECK(!cam_live_ask(&C, 10, 0, 5, &w, &hz) && !cam_live_picture(&C, a, 0, pic, sizeof pic, 10, 10, 0.0025f, 640, 0, M, pos), "nobody asks: nothing");
  CHECK(cam_live_ask(&C, 10, 80, 5, &w, &hz) && w == 80 && hz == 5, "only the log: %d %d", w, hz);
  const uint8_t ask[4] = { 'v', 3, 130, 0 }; cam_live_msg(&C, &at, ask, 4, 10);
  CHECK(cam_live_ask(&C, 10, 0, 5, &w, &hz) && w == 128 && hz == 3, "the page: %d %d", w, hz);
  CHECK(cam_live_ask(&C, 10, 80, 2, &w, &hz) && w == 80 && hz == 3, "both: the log's size, the quicker pace: %d %d", w, hz);
  int sent = 0, n = 0; for (int i = 0; i < 60; i++) { const double t = 10 + i / 30.0; n = cam_live_picture(&C, a, 0, pic, sizeof pic, t - 0.02, t, 0.0025f, 640, 1, M, pos); if (n) { sent++; CHECK(n == 10, "pieces: %d", n); } }
  CHECK(sent == 6 || sent == 7, "two seconds at 3 a second: %d pictures", sent);
  static uint8_t got[CAM_LIVE_HEAD + 128 * 96]; uint8_t m[2000]; int k = 0; uint32_t ms = 0, fr = 0;
  for (; k < 10; k++) { const ssize_t r = recv(b, m, sizeof m, MSG_DONTWAIT); if (r < 12) break; CHECK(m[0] == 'V' && m[1] == k && m[2] == 10 && r <= 1400, "piece %d: %d of %d, %d bytes", k, m[1], m[2], (int)r); memcpy(&ms, m + 4, 4); memcpy(&fr, m + 8, 4); memcpy(got + k * CAM_LIVE_PIECE, m + 12, (size_t)r - 12); }
  float f[12]; memcpy(f, got + 4, sizeof f);
  CHECK(k == 10 && ms == 9980 && fr == 70000 && !memcmp(got, wh, 4) && !memcmp(got + CAM_LIVE_HEAD, pic + 20, 128 * 96), "put together: %d pieces, %u ms, frame %u", k, (unsigned)ms, (unsigned)fr);
  CHECK(f[0] == 8 && f[2] == 1.5f && fabsf(f[3] + 0.0125f) < 1e-6f && fabsf(f[4] - 0.0125f) < 1e-6f && f[6] == 1 && f[7] == -1 && f[11] == -0.03f, "its head: %g %g %g %g", f[3], f[4], f[6], f[11]);
  {   /* another camera's: only for a page that knows them, at a pace of its own, its number with it */
    static cam_other O[CAM_N]; const uint8_t all[5] = { 'v', 3, 128, 0, 1 }; while (recv(b, m, sizeof m, MSG_DONTWAIT) > 0) {}
    CHECK(cam_other_line(O, "cam 2 0.003100 1 320", &at, 12) == 2 && O[2].raw_w == 320 && O[2].mirror && fabsf(O[2].rad - 0.0031f) < 1e-7f && !cam_other_line(O, "cam 16 0 0 320", &at, 12) && !cam_other_line(O, "cam 0 0 0 320", &at, 12), "a camera says it is there");
    CHECK(!cam_live_picture(&C, a, 2, pic, sizeof pic, 12.5, 12.5, 0, 320, 0, M, pos), "a page that doesn't know it");
    cam_live_msg(&C, &at, all, 5, 12.5); CHECK(cam_live_picture(&C, a, 0, pic, sizeof pic, 12.5, 12.5, 0.0025f, 640, 0, M, pos) == 10 && cam_live_picture(&C, a, 2, pic, sizeof pic, 12.5, 12.5, 0, 320, 0, M, pos) == 10, "both at once");
    int of[2] = { 0, 0 }; ssize_t r; while ((r = recv(b, m, sizeof m, MSG_DONTWAIT)) > 0) { CHECK(m[3] == 0 || m[3] == 2, "whose: %d", m[3]); of[m[3] == 2]++; } CHECK(of[0] == 10 && of[1] == 10, "%d and %d pieces", of[0], of[1]);
  }
  CHECK(!cam_live_picture(&C, a, 0, pic, sizeof pic, 17, 17, 0.0025f, 640, 0, M, pos) && !cam_live_ask(&C, 17, 0, 5, &w, &hz), "the page gone: nothing more");
  CHECK(!cam_live_picture(&C, a, 0, pic, sizeof pic - 5, 10, 10, 0.0025f, 640, 0, M, pos), "a cut picture is left out");
  close(a); close(b); printf(fails ? "%d FAILED\n" : "the camera's pictures live: ok\n", fails); return fails > 0;
}
