/*
 * The cameras' pictures to the page that listens, live: small grey ones (dfb_flow's, as the flight log gets them), a few a
 * second each. LiftLab stitches the floor from the downward one's and sends back where the drone is in it (js/floor-match.js,
 * space_in.h), and with Navigation maps the room from all of them (js/live-map.js).
 * Nothing is made or sent unless a page asks, and what doesn't go out at once is dropped: the flight comes first.
 *
 * Datagrams on the lab port (lab_tap.h), little-endian:
 *   to the Pi     'v' HZ W(u16) ALL Q            pictures W wide [px], HZ a second, for the next LAB_HOLD s (say it every second); HZ 0: no more.
 *                                                ALL 1: those of the other cameras too; Q: as JPEGs of this quality (grey_jpeg.h), 0: as they
 *                                                are. Both may be left out: 0
 *   from the Pi   'V' K N CAM MS FRAME(u32) DATA piece K of the N of picture FRAME of camera CAM (0: the downward one, else dfb_flow's --camera), taken at MS (u32: this computer's clock, as the
 *                                                records' of 'b'). DATA, put together: u16 w, u16 h; f32 exposure [ms], gain, how much
 *                                                brightened, rad across and up a pixel at its middle (across < 0: mirrored), the
 *                                                camera's mount (4: picture right and up → the drone's forward and left; its lens's scale in
 *                                                it), its place on the drone (3) [m]; then w × h grey bytes, the top row first, or
 *                                                fewer: a JPEG
 *
 * Another camera's picture says nothing of its mount (0s), nor of its lens unless dfb_flow was told (0): the page's design does.
 * The flight log's pictures are asked for and kept apart from these, at their own size and pace. Include after lab_tap.h and flow_in.h.
 * runner/pi/test_cam_live.c checks it.
 */
#ifndef PI_CAM_LIVE_H
#define PI_CAM_LIVE_H
#include <netinet/in.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>

#define CAM_LIVE_HZ 10                  /* at most, a second */
#define CAM_LIVE_W 160                  /* [px] at most */
#define CAM_LIVE_HEAD 52                /* [bytes] before the grey */
#define CAM_N 16                        /* the downward one and 15 more */
#define CAM_LIVE_PIECE 1360             /* [bytes] of a picture in a datagram */

typedef struct { int hz, w, all, q; double t, next[CAM_N]; struct sockaddr_in to; uint8_t d[CAM_LIVE_HEAD + 320 * 240]; unsigned long sent, lost; } cam_live;

/* A page's 'v'. */
static void cam_live_msg(cam_live *C, const struct sockaddr_in *from, const uint8_t *d, int n, double t) {
  if (n < 4) return;
  const int w = d[2] | d[3] << 8;
  C->hz = d[1] > CAM_LIVE_HZ ? CAM_LIVE_HZ : d[1]; C->w = (w < 32 ? 32 : w > CAM_LIVE_W ? CAM_LIVE_W : w) & ~7; C->to = *from; C->t = t; C->all = n > 4 && d[4] == 1; C->q = n > 5 ? d[5] > 100 ? 100 : d[5] : 0;
}
/* The other cameras (dfb_flow --camera N), as they say they are there: "cam N RADPX MIRROR W". */
typedef struct { double t, log_next; struct sockaddr_in from; float rad; int mirror, raw_w; } cam_other;
static int cam_other_line(cam_other *O, const char *s, const struct sockaddr_in *from, double t) {
  int n, m, w; float rad; if (sscanf(s, "cam %d %f %d %d", &n, &rad, &m, &w) != 4 || n < 1 || n >= CAM_N || w < 32 || !(rad >= 0 && rad < 0.1f)) return 0;
  cam_other *c = &O[n]; c->t = t; c->from = *from; c->rad = rad; c->mirror = m != 0; c->raw_w = w; return n;
}
static int cam_live_on(const cam_live *C, double t) { return C->hz > 0 && C->t > 0 && t - C->t < 3.0; }
/* What a camera's dfb_flow is asked for, once a second and at once when it changes: the flight log's pictures (log_w 0: none) and
 * the live ones. The lines sent. */
typedef struct { double t[2]; char was[2][32]; } cam_asked;
static int cam_ask(cam_asked *A, const cam_live *C, int cam, int log_w, int log_hz, int fd, const struct sockaddr_in *to, double t) {
  char s[2][32] = { "", "" }; int k = 0;
  if (log_w > 0) snprintf(s[0], sizeof s[0], "pic %d %d", log_w, log_hz);
  if (cam_live_on(C, t) && (!cam || C->all)) snprintf(s[1], sizeof s[1], "live %d %d %d", C->w, C->hz, C->q);
  for (int i = 0; i < 2; i++) if (*s[i] && (t - A->t[i] >= 1 || strcmp(s[i], A->was[i]))) { A->t[i] = t; memcpy(A->was[i], s[i], sizeof s[i]); sendto(fd, s[i], strlen(s[i]), MSG_DONTWAIT, (const struct sockaddr *)to, sizeof *to); k++; }
  return k;
}
/* A picture came (flight_log.h FLOG_PIC's payload, its bytes grey or a JPEG, taken at pt): to the page, if it is time for one. raw_rad: rad per pixel of the
 * camera's own raw_w wide picture; M: the mount's 2 × 2. The datagrams sent. */
static int cam_live_picture(cam_live *C, int fd, int cam, const uint8_t *p, uint32_t n, double pt, double t, float raw_rad, int raw_w, int mirror, const float M[4], const float pos[3]) {
  if (n < 20 || !cam_live_on(C, t) || fd < 0 || cam < 0 || cam >= CAM_N || (cam && !C->all) || t + 0.3 / C->hz < C->next[cam]) return 0;
  uint16_t wh[2]; uint32_t frame; memcpy(wh, p, 4); memcpy(&frame, p + 4, 4);
  const uint32_t g = n - 20, whole = (uint32_t)wh[0] * wh[1]; if (!whole || g > whole || (g < whole && (g < 4 || p[20] != 0xFF || p[21] != 0xD8)) || CAM_LIVE_HEAD + g > sizeof C->d) return 0;
  C->next[cam] = C->next[cam] + 1.0 / C->hz > t ? C->next[cam] + 1.0 / C->hz : t + 1.0 / C->hz;
  const float rad = raw_rad * (float)raw_w / (float)wh[0], f[9] = { mirror ? -rad : rad, rad, M[0], M[1], M[2], M[3], pos[0], pos[1], pos[2] };
  memcpy(C->d, wh, 4); memcpy(C->d + 4, p + 8, 12); memcpy(C->d + 16, f, sizeof f); memcpy(C->d + CAM_LIVE_HEAD, p + 20, g);
  const uint32_t all = CAM_LIVE_HEAD + g, N = (all + CAM_LIVE_PIECE - 1) / CAM_LIVE_PIECE, ms = (uint32_t)(uint64_t)(pt * 1000.0);
  for (uint32_t k = 0; k < N; k++) {
    uint8_t m[12 + CAM_LIVE_PIECE] = { 'V', (uint8_t)k, (uint8_t)N, (uint8_t)cam }; const uint32_t at = k * CAM_LIVE_PIECE, c = all - at < CAM_LIVE_PIECE ? all - at : CAM_LIVE_PIECE;
    memcpy(m + 4, &ms, 4); memcpy(m + 8, &frame, 4); memcpy(m + 12, C->d + at, c);
    if (sendto(fd, m, 12 + c, MSG_DONTWAIT, (const struct sockaddr *)&C->to, sizeof C->to) < 0) { C->lost++; return (int)k; }   /* (the rest of it is no use without this piece) */
  }
  C->sent++; return (int)N;
}
#endif
