/* dfb_flow and a camera that isn't there yet, is another program's, stops sending, or gives errors: one program all the
 * way through, that waits, opens it again and goes on sending. The camera is a stand-in (Linux only: V4L2's headers).
 *   cc -I../fc -o test_dfb_flow test_dfb_flow.c frame_out.c ../fc/flow_core.c -lm -lpthread && ./test_dfb_flow */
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
/* Each wait of the program: what the camera does next. */
static void m_step(void) {
  static int at, since; const int s = m_steps - since;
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
  printf(fails ? "%d FAILED\n" : "all passed\n", fails); return fails ? 1 : 0;
}
