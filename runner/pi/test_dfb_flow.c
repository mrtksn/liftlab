/* dfb_flow and a camera that isn't there yet, is another program's, stops sending, or gives errors: one program all the
 * way through, that waits, opens it again and goes on sending. The camera is a stand-in (Linux only: V4L2's headers).
 *   cc -I../fc -o test_dfb_flow test_dfb_flow.c frame_out.c grey_jpeg.c ../fc/flow_core.c -lm -lpthread && ./test_dfb_flow */
#include "steady.h"
#include <arpa/inet.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <stdarg.h>
#include <sys/ioctl.h>
#include <sys/socket.h>

enum { GONE, DENIED, BUSY, WORKS, SILENT, BROKEN, FAILS };
static int m_state = GONE, m_open, m_maps, m_opened, m_waits, m_steps; static unsigned m_seq; static uint8_t m_frame[800 * 480];
static void m_step(void);
static int m_open_(const char *f, int fl, ...) {
  (void)fl; const int sub = strstr(f, "subdev") != NULL;
  if (m_state == GONE) { errno = ENOENT; return -1; }
  if (m_state == DENIED) { errno = EACCES; return -1; }
  m_open++; if (sub) m_opened++; return sub ? 1001 : 1002;
}
static int m_close(int fd) { if (fd > 1000) { m_open--; return 0; } return close(fd); }
static void *m_mmap(void *a, size_t n, int p, int f, int fd, off_t o) { (void)a; (void)n; (void)p; (void)f; (void)fd; (void)o; m_maps++; return m_frame; }
static int m_munmap(void *a, size_t n) { (void)a; (void)n; m_maps--; return 0; }
static int m_poll(struct pollfd *p, int n, int ms) {
  (void)n; m_steps++; m_step();
  if (!p) { m_waits++; return 0; }
  if (p->fd != 1002) return poll(p, 1, ms);
  if (m_state == SILENT) return 0;
  if (m_state == BROKEN) { p->revents = POLLERR; return 1; }
  struct timespec ts = { 0, 2000000 }; nanosleep(&ts, NULL); p->revents = POLLIN; return 1;
}
static int m_ioctl(int fd, unsigned long q, void *a) {
  (void)fd;
  if (q == VIDIOC_SUBDEV_G_FMT) { ((struct v4l2_subdev_format *)a)->format.code = MEDIA_BUS_FMT_SBGGR10_1X10; return 0; }
  if (q == VIDIOC_G_EXT_CTRLS) { struct v4l2_ext_control *c = ((struct v4l2_ext_controls *)a)->controls; if (c->id == V4L2_CID_PIXEL_RATE) c->value64 = 58333000; else c->value = 1000; return 0; }
  if (q == VIDIOC_QUERY_EXT_CTRL) { struct v4l2_query_ext_ctrl *c = a; c->minimum = 4; c->maximum = 1000; return 0; }
  if (q == VIDIOC_S_FMT) { ((struct v4l2_format *)a)->fmt.pix.bytesperline = 800; return 0; }
  if (q == VIDIOC_REQBUFS && m_state == BUSY) { errno = EBUSY; return -1; }
  if (q == VIDIOC_QUERYBUF) { ((struct v4l2_buffer *)a)->length = sizeof m_frame; return 0; }
  if (q == VIDIOC_DQBUF) {
    if (m_state == FAILS) { errno = EIO; return -1; }
    struct v4l2_buffer *b = a; struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t);
    b->index = m_seq % 4; b->sequence = m_seq++; b->timestamp.tv_sec = t.tv_sec; b->timestamp.tv_usec = t.tv_nsec / 1000;
  }
  return 0;
}
#define open m_open_
#define close m_close
#define mmap m_mmap
#define munmap m_munmap
#define poll m_poll
#define ioctl(fd, q, a) m_ioctl(fd, (unsigned long)(q), a)
#define main flow_main
#include "dfb_flow.c"
#undef main
#undef close

static int fails, us_in; static void check(int ok, const char *w) { printf("%s %s\n", ok ? "  ok  " : "  FAIL", w); fflush(stdout); if (!ok) fails++; }
static int got(void) { char d[400]; ssize_t n; int k = 0; while ((n = recv(us_in, d, sizeof d, MSG_DONTWAIT)) > 0) k += !strncmp(d, "flow ", 5); return k; }
/* The other camera's (--camera 3): its word, its pictures; asked for them once cam_ask is set */
static int cam_said, cam_ask_it, cam_ok, cam_live_ok, cam_lives;
static int cam_got(void) {
  static uint8_t d[80000]; ssize_t n; int k = 0; struct sockaddr_in f; socklen_t l = sizeof f;
  while ((n = recvfrom(us_in, d, sizeof d - 1, MSG_DONTWAIT, (struct sockaddr *)&f, &l)) > 0) {
    if (!memcmp(d, "cam 3 0.000000 0 320", 20)) { cam_said++; if (cam_ask_it) { sendto(us_in, "pic 160 4", 9, 0, (struct sockaddr *)&f, l); sendto(us_in, "live 80 4 80", 12, 0, (struct sockaddr *)&f, l); } }
    else if (!memcmp(d, "pic", 3) && d[3] == 131) { uint16_t wh[2]; memcpy(wh, d + 12, 4); k++; cam_ok = wh[0] == 160 && wh[1] == 120 && n == 32 + 160 * 120 && d[32 + 5] == (uint8_t)((m_frame[10] + m_frame[11] + m_frame[800 + 10] + m_frame[800 + 11]) / 4); }
    else if (!memcmp(d, "liv", 3) && d[3] == 131) { uint16_t wh[2]; memcpy(wh, d + 12, 4); cam_lives++; cam_live_ok = wh[0] == 80 && wh[1] == 60 && (n == 32 + 80 * 60 || (n < 32 + 80 * 60 && d[32] == 0xFF && d[33] == 0xD8 && d[n - 2] == 0xFF && d[n - 1] == 0xD9)); }
    else cam_said = -1000;   /* (a flow reading: not its business) */
  }
  return k;
}
/* Each wait of the program: what the camera does next. */
static void m_step(void) {
  static int at, since, more; const int s = m_steps - since;
  if (at == 12 && s % 40 == 1) more += cam_got();
  #define GO(st) do { at++; since = m_steps; m_state = st; } while (0)
  switch (at) {
  case 0: if (s > 20) { check(!got() && !m_open, "no camera: it waits, nothing left open"); GO(DENIED); } break;
  case 1: if (s > 20) { check(!m_open, "not allowed yet (udev): it waits"); GO(BUSY); } break;
  case 2: if (s > 20) { check(!m_open && !m_maps, "another program has it: it waits, and closes what it opened"); GO(WORKS); } break;
  case 3: if (s > 40) { check(got() > 20, "there: readings go out"); check(m_open == 2 && m_maps == 4, "opened once"); m_waits = 0; GO(SILENT); } break;
  case 4: if (s > 3) { const int k = m_opened; GO(WORKS); (void)got(); check(k >= 3, "no frames: opened again"); } break;
  case 5: if (s > 40) { check(got() > 20, "and readings go out again"); m_waits = 0; GO(BROKEN); } break;
  case 6: if (s > 12) { check(m_waits >= 5, "a camera that stopped: a wait before each try (it doesn't keep the CPU)"); GO(WORKS); (void)got(); } break;
  case 7: if (s > 40) { check(got() > 20, "readings again"); GO(FAILS); } break;
  case 8: if (s > 6) { GO(GONE); (void)got(); } break;
  case 9: if (s > 20) { check(!m_open && !m_maps, "unplugged: all closed, it waits"); GO(WORKS); } break;
  case 10: if (s > 40) { check(got() > 20, "back: readings again"); check(m_open == 2 && m_maps == 4, "nothing left open from before"); GO(WORKS); stop = 1; } break;
  case 11: if (s > 60) { check(cam_got() == 0 && cam_said > 0, "another camera: it says it is there, and sends nothing unasked"); cam_ask_it = 1; GO(WORKS); } break;
  case 12: if (s > 900) { const int k = more + cam_got(); check(k >= 1 && k < 8 && cam_ok && cam_said > 0, "asked, its pictures come, small and grey"); check(cam_lives >= 1 && cam_lives < 8 && cam_live_ok, "and a page's beside them, at its own size, compressed"); stop = 1; GO(WORKS); } break;
  }
}
int main(void) {
  struct sockaddr_in a = { .sin_family = AF_INET, .sin_addr.s_addr = htonl(INADDR_LOOPBACK) }; socklen_t n = sizeof a;
  us_in = socket(AF_INET, SOCK_DGRAM, 0); if (bind(us_in, (struct sockaddr *)&a, sizeof a) || getsockname(us_in, (struct sockaddr *)&a, &n)) return 1;
  for (unsigned i = 0; i < sizeof m_frame; i++) m_frame[i] = (uint8_t)(i * 2654435761u >> 24);
  char to[40]; snprintf(to, sizeof to, "127.0.0.1:%d", ntohs(a.sin_port));
  char *v[] = { "dfb_flow", "--send", to, NULL };
  check(flow_main(3, v) == 0, "asked to stop: it ends well"); check(!m_open && !m_maps, "and closes the camera");
  stop = 0; m_state = GONE; char *w[] = { "dfb_flow", "--bench", "1", NULL };
  check(flow_main(3, w) == 1, "by hand without a camera: it stops and says so");
  (void)got();   /* (the flow camera's last readings, sent as it stopped) */
  stop = 0; m_state = WORKS; char *c[] = { "dfb_flow", "--camera", "3", "--subdev", "none", "--size", "320x240", "--send", to, NULL };
  check(flow_main(9, c) == 0 && !m_open && !m_maps, "and ends well");
  printf(fails ? "%d FAILED\n" : "all passed\n", fails); return fails ? 1 : 0;
}
