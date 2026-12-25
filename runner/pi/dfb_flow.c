/*
 * dfb_flow: optical flow from the drone's downward camera, for the navigation (dfb_pi takes it as its optical-flow
 * reference, beside a rangefinder or the barometer for the height).
 *
 * The camera is read raw (V4L2, the sensor straight into memory: no ISP, no libcamera), which costs a Pi Zero almost
 * nothing; only a small patch from the middle of each frame is used (the floor under the drone; a fisheye's edges, its
 * distortion and the props stay out of it). The patch is binned to grey, fed to the flow core (fc/flow_core.c: one
 * shift for the whole patch, to a fraction of a pixel), and turned into angular rates with the lens's radians per
 * pixel. Its own auto-exposure keeps the patch bright enough with a short shutter (blur would smear the texture).
 *
 * Each frame (with --send) it sends one text datagram:
 *   flow T DT FX FY Q DX DY EXP GAIN MEAN TEX RESID PROC SEQ RADPX MIRROR ZOOM W
 * T: the middle of the patch's exposure [s, CLOCK_MONOTONIC: the same clock dfb_pi keeps]; DT: since the frame before
 * [s]; FX FY: the floor's angular rate across the picture, camera axes (x right, y up in the picture; the camera looks
 * along its −Z) [rad/s]: the navigation's flow input; Q: quality 0–1; DX DY: the shift [raw px]; EXP [ms], GAIN [×],
 * MEAN [0–255]: the exposure; TEX, RESID: the flow core's texture and residual; PROC: time spent on this frame [ms];
 * SEQ: the camera's frame number (a jump is a dropped frame); RADPX, MIRROR: the lens settings it used; ZOOM: how fast
 * the picture grows [1/s]: the camera comes nearer to the floor by that part of its distance a second; W: the camera's
 * picture's width [px] (RADPX is one of those).
 *
 * While dfb_pi keeps a flight log with pictures in it, it answers these datagrams with "pic WIDTH HZ" once a second, and
 * gets the whole view as small grey pictures (frame_out.h frame_out_grey): "pic1", then FLOG_PIC's head and bytes, with
 * the picture's time first (f64, CLOCK_MONOTONIC). While a page wants them live (cam_live.h): "live WIDTH HZ QUALITY", and
 * they come with "liv1" and as JPEGs of that quality (grey_jpeg.h; 0: as they are). They are compressed and sent once the
 * frame's flow reading is out.
 *
 * More cameras: one more dfb_flow for each, with --camera N (1 to 15, LiftLab's number of it: its settings, Pictures
 * from). It measures no flow and sends only its pictures, and only while they are wanted. Any camera Linux has will do,
 * also one on USB, that gives finished pictures instead of a sensor's raw ones (YUYV, UYVY, NV12, YU12, grey): --subdev
 * none. Such a camera sets its own exposure. It says "cam N RADPX MIRROR W" once a second, and its pictures begin with
 * "pic" or "liv" and the byte 128 + N instead of the 1.
 *
 *   dfb_flow [--dev /dev/video0] [--subdev /dev/v4l-subdev0] [--size 640x480]
 *            [--fps 30] [--crop 256] [--center X,Y] [--patch 64] [--levels 3] [--iters 6]
 *            [--rad-px R] [--mirror] [--exposure-max MS] [--gain-max X] [--bright B]
 *            [--send HOST:PORT] [--print [EVERY]] [--bench SECONDS] [--save DIR [FRAMES]] [--frames PORT [--frames-every N]] [--camera N]
 *   --size      the sensor mode [raw px] (the ov5647's 640x480 is binned from the whole sensor at up to ~59 fps)
 *   --fps       frames a second (the sensor's own frame time: fewer cost less, and leave room for a longer exposure)
 *   --crop      the patch's side on the sensor [raw px]; --patch its side after binning (crop/patch an even number)
 *   --center    the patch's middle [raw px] (default the frame's middle; a fisheye's optical centre may be off it)
 *   --rad-px    the lens: radians per raw pixel near the middle (dfb_pi's flowcal measures it against the gyro)
 *               (--camera N without it: LiftLab takes the lens of its design)
 *   --subdev    the raw sensor's controls; none: a camera with finished pictures (a USB one)
 *   --mirror    the picture comes mirrored (left–right): flips FX
 *   --bench     measure for a while, then print the frame rate and the time per frame
 *   --save      write the next FRAMES patches as PGM pictures into DIR (to look at what it sees)
 *   --frames PORT   every Nth whole frame as a small colour picture, to a reader on 127.0.0.1:PORT (frame_out.h: Room
 *                   Survey records the floor through it, survey/pi_drone_camera.py); --frames-every N (10)
 *
 * The camera comes a minute after the Pi's power, can be taken by another program, and can stop sending: with --send
 * this waits for it and opens it anew, saying so once, instead of stopping (a program that keeps starting again costs
 * the flight more than one that waits). Without --send (--bench, --save by hand) it stops and says why.
 *
 * Build: sh runner/pi/build.sh (with dfb_pi), or zig through tools/build_pi_cross.sh.
 */
#ifndef _DEFAULT_SOURCE
#define _DEFAULT_SOURCE
#endif
#include "flow_core.h"
#include "frame_out.h"
#include "grey_jpeg.h"
#include "steady.h"
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>
#include <math.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

static volatile sig_atomic_t stop;
static void on_signal(int s) { (void)s; stop = 1; }
static double now(void) { struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return ts.tv_sec + ts.tv_nsec * 1e-9; }
static double cpu_now(void) { struct timespec ts; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts); return ts.tv_sec + ts.tv_nsec * 1e-9; }   /* (the stages' costs: CPU time, not the time other programs had the CPU) */

static int xioctl(int fd, unsigned long req, void *arg) { int r; do r = ioctl(fd, req, arg); while (r < 0 && errno == EINTR); return r; }

static int get_ctrl(int fd, unsigned id, long long *v) {
  struct v4l2_ext_control c = { .id = id }; struct v4l2_ext_controls cs = { .which = V4L2_CTRL_WHICH_CUR_VAL, .count = 1, .controls = &c };
  if (xioctl(fd, VIDIOC_G_EXT_CTRLS, &cs) < 0) return -1;
  *v = (id == V4L2_CID_PIXEL_RATE) ? c.value64 : c.value; return 0;
}
static int set_ctrl(int fd, unsigned id, int v) {
  struct v4l2_ext_control c = { .id = id, .value = v }; struct v4l2_ext_controls cs = { .which = V4L2_CTRL_WHICH_CUR_VAL, .count = 1, .controls = &c };
  return xioctl(fd, VIDIOC_S_EXT_CTRLS, &cs);
}
static int ctrl_range(int fd, unsigned id, int *lo, int *hi) {
  struct v4l2_query_ext_ctrl q = { .id = id };
  if (xioctl(fd, VIDIOC_QUERY_EXT_CTRL, &q) < 0) return -1;
  *lo = (int)q.minimum; *hi = (int)q.maximum; return 0;
}

/* the sensor's Bayer bus code → the matching V4L2 pixel format (10-bit packed, or 8-bit) */
static unsigned pixfmt_for(unsigned code, int *raw10) {
  switch (code) {
  case MEDIA_BUS_FMT_SBGGR10_1X10: *raw10 = 1; return V4L2_PIX_FMT_SBGGR10P;
  case MEDIA_BUS_FMT_SGBRG10_1X10: *raw10 = 1; return V4L2_PIX_FMT_SGBRG10P;
  case MEDIA_BUS_FMT_SGRBG10_1X10: *raw10 = 1; return V4L2_PIX_FMT_SGRBG10P;
  case MEDIA_BUS_FMT_SRGGB10_1X10: *raw10 = 1; return V4L2_PIX_FMT_SRGGB10P;
  case MEDIA_BUS_FMT_SBGGR8_1X8: *raw10 = 0; return V4L2_PIX_FMT_SBGGR8;
  case MEDIA_BUS_FMT_SGBRG8_1X8: *raw10 = 0; return V4L2_PIX_FMT_SGBRG8;
  case MEDIA_BUS_FMT_SGRBG8_1X8: *raw10 = 0; return V4L2_PIX_FMT_SGRBG8;
  case MEDIA_BUS_FMT_SRGGB8_1X8: *raw10 = 0; return V4L2_PIX_FMT_SRGGB8;
  default: return 0;
  }
}

static void usage(void) {
  fprintf(stderr, "usage: dfb_flow [--dev /dev/video0] [--subdev /dev/v4l-subdev0] [--size 640x480] [--fps 30] [--crop 256] [--center X,Y]\n"
                  "                [--patch 64] [--levels 3] [--iters 6] [--rad-px R] [--mirror] [--exposure-max MS] [--gain-max X]\n"
                  "                [--bright B] [--send HOST:PORT] [--print [EVERY]] [--bench SECONDS] [--save DIR [FRAMES]] [--frames PORT [--frames-every N]] [--camera N]\n");
}

#define NBUF 4
#define GAIN_UNIT 16   /* analogue gain code for ×1 (the ov5647 and most Omnivision sensors) */
static flow_state F;

/* The pictures dfb_pi asks for: [0] the flight log's, as they are, [1] a page's, live, at quality q (0: as they are); how wide
 * and how often, and until when. h: one is made and not sent yet. */
typedef struct { int w, hz, q, h; double until, next; float level; uint8_t b[32 + 320 * 240]; } asked_pic;
static void pic_asked(asked_pic P[2], const char *s, double t) {
  int w, hz, q = 0; const int live = !strncmp(s, "live ", 5);
  if (live ? sscanf(s, "live %d %d %d", &w, &hz, &q) != 3 : sscanf(s, "pic %d %d", &w, &hz) != 2) return;
  P[live].w = w; P[live].hz = hz; P[live].q = q; P[live].until = t + 3;
}
static int pic_due(asked_pic *P, int W, int H, double t) {
  if (t >= P->until || t < P->next || P->w < 1 || P->w > 320 || P->hz < 1 || H * P->w / W > 240) return 0;
  P->next = P->next + 1.0 / P->hz > t ? P->next + 1.0 / P->hz : t + 0.5 / P->hz; return 1;   /* (on the asked pace, whatever the camera's) */
}
static void pics_send(asked_pic P[2], int fd, const struct sockaddr_in *to) {
  static uint8_t small[32 + 320 * 240];
  for (int i = 0; i < 2; i++) {
    asked_pic *p = &P[i]; if (!p->h) continue;
    const int all = p->w * p->h, n = p->q > 0 ? grey_jpeg(small + 32, all - 1, p->b + 32, p->w, p->h, p->q) : -1;   /* (one that isn't smaller goes as it is: its size says which it is) */
    if (n > 0) memcpy(small, p->b, 32);
    if (fd >= 0) sendto(fd, n > 0 ? small : p->b, 32 + (size_t)(n > 0 ? n : all), MSG_DONTWAIT, (const struct sockaddr *)to, sizeof *to);
    p->h = 0;
  }
}

/* The camera: the sensor's controls and the frames. */
typedef struct {
  int sd, fd, n, streaming; void *mem[NBUF]; size_t mlen[NBUF];
  int raw10, bpl; unsigned pf; double line_s, fps;
  int exp_cap, gain_cap, ex_lo, g_lo, exp_l, gain;
  int step, off;                         /* finished pictures (0: raw ones): from one pixel's brightness to the next [bytes], and the first */
  char why[200], said[200];               /* why it didn't open; the last one said */
} camera;
static void cam_close(camera *C) {
  enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (C->streaming) xioctl(C->fd, VIDIOC_STREAMOFF, &type);
  for (int i = 0; i < C->n; i++) munmap(C->mem[i], C->mlen[i]);
  if (C->fd >= 0) close(C->fd);
  if (C->sd >= 0) close(C->sd);
  C->fd = C->sd = -1; C->n = C->streaming = 0;
}
static int cam_no(camera *C, const char *f, ...) __attribute__((format(printf, 2, 3)));
static int cam_no(camera *C, const char *f, ...) {
  va_list a; va_start(a, f); vsnprintf(C->why, sizeof C->why, f, a); va_end(a);
  cam_close(C); return -1;
}
/* A camera with finished pictures: the first format it takes. 0, or −1 and why. */
static int cam_plain(camera *C, const char *dev, int W, int H, double fps) {
  static const struct { unsigned pf; int step, off; } K[] = { { V4L2_PIX_FMT_GREY, 1, 0 }, { V4L2_PIX_FMT_NV12, 1, 0 }, { V4L2_PIX_FMT_YUV420, 1, 0 }, { V4L2_PIX_FMT_YUYV, 2, 0 }, { V4L2_PIX_FMT_UYVY, 2, 1 } };
  const int fd = C->fd = open(dev, O_RDWR | O_NONBLOCK);
  if (fd < 0) return cam_no(C, "%s: %s", dev, strerror(errno));
  struct v4l2_format f; int ok = 0;
  for (unsigned i = 0; i < sizeof K / sizeof K[0] && !ok; i++) {
    memset(&f, 0, sizeof f); f.type = V4L2_BUF_TYPE_VIDEO_CAPTURE; f.fmt.pix.width = (unsigned)W; f.fmt.pix.height = (unsigned)H; f.fmt.pix.pixelformat = K[i].pf; f.fmt.pix.field = V4L2_FIELD_ANY;
    if (!xioctl(fd, VIDIOC_S_FMT, &f) && f.fmt.pix.pixelformat == K[i].pf) { ok = 1; C->step = K[i].step; C->off = K[i].off; C->pf = K[i].pf; }
  }
  if (!ok) return cam_no(C, "%s gives no plain pictures (YUYV, UYVY, NV12, YU12 or grey): MJPEG alone won't do", dev);
  if ((int)f.fmt.pix.width != W || (int)f.fmt.pix.height != H) return cam_no(C, "%s has no %dx%d pictures (it offers %ux%u: --size)", dev, W, H, f.fmt.pix.width, f.fmt.pix.height);
  C->bpl = (int)f.fmt.pix.bytesperline; if (C->bpl < W * C->step) C->bpl = W * C->step;
  struct v4l2_streamparm sp = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE }; sp.parm.capture.timeperframe.numerator = 1; sp.parm.capture.timeperframe.denominator = (unsigned)(fps > 1 ? fps : 1);
  C->fps = !xioctl(fd, VIDIOC_S_PARM, &sp) && sp.parm.capture.timeperframe.numerator ? (double)sp.parm.capture.timeperframe.denominator / sp.parm.capture.timeperframe.numerator : fps;
  C->raw10 = 0; C->line_s = 0; C->exp_l = 0; C->gain = GAIN_UNIT;
  return 0;
}
static int cam_stream(camera *C);
/* Open it and start the frames: 0, or −1 and why. */
static int cam_open(camera *C, const char *dev, const char *subdev, int W, int H, double fps, double exp_max_ms, double gain_max) {
  if (!strcmp(subdev, "none")) return cam_plain(C, dev, W, H, fps) ? -1 : cam_stream(C);
  /* the sensor: its mode, and the controls the exposure needs */
  const int sd = C->sd = open(subdev, O_RDWR);
  if (sd < 0) { return cam_no(C, "%s: %s (the camera's sensor; is the camera enabled?)", subdev, strerror(errno)); }
  struct v4l2_subdev_format sf = { .which = V4L2_SUBDEV_FORMAT_ACTIVE, .pad = 0 };
  if (xioctl(sd, VIDIOC_SUBDEV_G_FMT, &sf) < 0) { return cam_no(C, "%s: no format: %s", subdev, strerror(errno)); }
  sf.format.width = (unsigned)W; sf.format.height = (unsigned)H;
  if (xioctl(sd, VIDIOC_SUBDEV_S_FMT, &sf) < 0 || (int)sf.format.width != W || (int)sf.format.height != H) {
    return cam_no(C, "the sensor has no %dx%d mode (it offered %ux%u)", W, H, sf.format.width, sf.format.height); }
  int raw10 = 0; const unsigned pf = pixfmt_for(sf.format.code, &raw10);
  if (!pf) { return cam_no(C, "the sensor sends bus code 0x%x: not a Bayer format this program reads", sf.format.code); }
  C->raw10 = raw10; C->pf = pf;
  int vb_lo, vb_hi, ex_lo, ex_hi, g_lo, g_hi; long long hblank = 0, vblank = 0, prate = 0;
  get_ctrl(sd, V4L2_CID_HBLANK, &hblank); get_ctrl(sd, V4L2_CID_PIXEL_RATE, &prate);
  if (ctrl_range(sd, V4L2_CID_VBLANK, &vb_lo, &vb_hi) == 0) {   /* the frame rate: the blank lines after each frame */
    int vb = prate > 0 && fps > 0 ? (int)((double)prate / ((double)(W + hblank) * fps)) - H : vb_lo;
    set_ctrl(sd, V4L2_CID_VBLANK, vb < vb_lo ? vb_lo : vb > vb_hi ? vb_hi : vb);
  }
  if (ctrl_range(sd, V4L2_CID_EXPOSURE, &ex_lo, &ex_hi) || ctrl_range(sd, V4L2_CID_ANALOGUE_GAIN, &g_lo, &g_hi)) {
    return cam_no(C, "the sensor has no exposure or gain control"); }
  get_ctrl(sd, V4L2_CID_VBLANK, &vblank);
  const double line_s = C->line_s = prate > 0 ? (double)(W + hblank) / (double)prate : 1.0 / (60.0 * (H + 24));
  const int frame_lines = H + (int)vblank;
  C->fps = 1.0 / (line_s * frame_lines);
  int exp_cap = (int)(exp_max_ms * 1e-3 / line_s); if (exp_cap > frame_lines - 4) exp_cap = frame_lines - 4; if (exp_cap > ex_hi) exp_cap = ex_hi; if (exp_cap < ex_lo) exp_cap = ex_lo;
  int gain_cap = (int)(gain_max * GAIN_UNIT); if (gain_cap > g_hi) gain_cap = g_hi; if (gain_cap < g_lo) gain_cap = g_lo;
  C->exp_cap = exp_cap; C->gain_cap = gain_cap; C->ex_lo = ex_lo; C->g_lo = g_lo;
  C->exp_l = exp_cap; C->gain = GAIN_UNIT * 4 < gain_cap ? GAIN_UNIT * 4 : gain_cap;
  set_ctrl(sd, V4L2_CID_EXPOSURE, C->exp_l); set_ctrl(sd, V4L2_CID_ANALOGUE_GAIN, C->gain);

  /* the frames: the sensor's raw Bayer, straight into memory */
  const int fd = C->fd = open(dev, O_RDWR | O_NONBLOCK);
  if (fd < 0) { return cam_no(C, "%s: %s", dev, strerror(errno)); }
  struct v4l2_format fmt = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE };
  fmt.fmt.pix.width = (unsigned)W; fmt.fmt.pix.height = (unsigned)H; fmt.fmt.pix.pixelformat = pf; fmt.fmt.pix.field = V4L2_FIELD_NONE;
  if (xioctl(fd, VIDIOC_S_FMT, &fmt) < 0 || fmt.fmt.pix.pixelformat != pf) { return cam_no(C, "%s won't take the sensor's format: %s", dev, strerror(errno)); }
  C->bpl = (int)fmt.fmt.pix.bytesperline;
  return cam_stream(C);
}
/* Its buffers, and off: 0, or −1 and why. */
static int cam_stream(camera *C) {
  const int fd = C->fd;
  struct v4l2_requestbuffers rb = { .count = NBUF, .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP };
  if (xioctl(fd, VIDIOC_REQBUFS, &rb) < 0 || rb.count < 2) { return cam_no(C, "no frame buffers: %s (is another program using the camera?)", strerror(errno)); }
  for (unsigned i = 0; i < rb.count && i < NBUF; i++) {
    struct v4l2_buffer b = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP, .index = i };
    if (xioctl(fd, VIDIOC_QUERYBUF, &b) < 0) { return cam_no(C, "QUERYBUF: %s", strerror(errno)); }
    void *m = mmap(NULL, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
    if (m == MAP_FAILED) { return cam_no(C, "mmap: %s", strerror(errno)); }
    C->mem[i] = m; C->mlen[i] = b.length; C->n = (int)i + 1;
    if (xioctl(fd, VIDIOC_QBUF, &b) < 0) { return cam_no(C, "QBUF: %s", strerror(errno)); }
  }
  enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (xioctl(fd, VIDIOC_STREAMON, &type) < 0) { return cam_no(C, "the camera won't start: %s", strerror(errno)); }
  C->streaming = 1; C->said[0] = 0; return 0;
}

/* Until it opens (serving), or one try: 0, or −1. What keeps it from opening is said when it changes. */
static int cam_wait(camera *C, const char *dev, const char *subdev, int W, int H, double fps, double exp_max_ms, double gain_max, int serving) {
  const double t0 = now(); int waited = 0;
  while (!stop) {
    if (!cam_open(C, dev, subdev, W, H, fps, exp_max_ms, gain_max)) { if (waited) fprintf(stderr, "dfb_flow: the camera is here, after %.0f s\n", now() - t0); return 0; }
    if (strcmp(C->why, C->said)) { snprintf(C->said, sizeof C->said, "%s", C->why); fprintf(stderr, "dfb_flow: %s%s\n", C->why, serving ? "; waiting for it" : ""); }
    if (!serving) return -1;
    waited = 1; poll(NULL, 0, 1000);
  }
  return -1;
}

/* Auto-exposure: toward the brightness wanted, the shutter first (up to its cap), then the gain; a change shows two frames
 * later, so it waits for it. */
static void expose(camera *C, int mean, double bright, int *wait) {
  if (*wait > 0) { --*wait; return; }
  if (mean >= bright * 0.85 && mean <= bright * 1.15) return;
  double ratio = bright / (mean < 2 ? 2 : mean); if (ratio > 3) ratio = 3; if (ratio < 0.33) ratio = 0.33;
  double total = (double)C->exp_l * C->gain * sqrt(ratio);
  int e2 = (int)(total / GAIN_UNIT); if (e2 > C->exp_cap) e2 = C->exp_cap; if (e2 < C->ex_lo) e2 = C->ex_lo;
  int g2 = (int)(total / e2 + 0.5); if (g2 > C->gain_cap) g2 = C->gain_cap; if (g2 < C->g_lo) g2 = C->g_lo; if (g2 < GAIN_UNIT && e2 < C->exp_cap) g2 = GAIN_UNIT;
  if (e2 != C->exp_l) { set_ctrl(C->sd, V4L2_CID_EXPOSURE, e2); C->exp_l = e2; *wait = 3; }
  if (g2 != C->gain) { set_ctrl(C->sd, V4L2_CID_ANALOGUE_GAIN, g2); C->gain = g2; *wait = 3; }
}

int main(int argc, char **argv) {
  const char *dev = "/dev/video0", *subdev = "/dev/v4l-subdev0", *send_to = NULL, *save_dir = NULL;
  int frames_port = 0, frames_every = 10, number = 0, have_rad = 0;
  int W = 640, H = 480, crop = 256, cx = -1, cy = -1, patch = 64, levels = 3, iters = 6, mirror = 0, every = 0, save_n = 0;
  double rad_px = 0.0040, exp_max_ms = 8, gain_max = 16, bright = 90, bench = 0, fps = 30;
  for (int i = 1; i < argc; i++) {
    const char *a = argv[i], *v = i + 1 < argc ? argv[i + 1] : NULL;
    #define NEXT() (v ? (i++, v) : (usage(), exit(2), ""))
    if (!strcmp(a, "--dev")) dev = NEXT();
    else if (!strcmp(a, "--subdev")) subdev = NEXT();
    else if (!strcmp(a, "--size")) { if (sscanf(NEXT(), "%dx%d", &W, &H) != 2) { usage(); return 2; } }
    else if (!strcmp(a, "--fps")) fps = atof(NEXT());
    else if (!strcmp(a, "--crop")) crop = atoi(NEXT());
    else if (!strcmp(a, "--center")) { if (sscanf(NEXT(), "%d,%d", &cx, &cy) != 2) { usage(); return 2; } }
    else if (!strcmp(a, "--patch")) patch = atoi(NEXT());
    else if (!strcmp(a, "--levels")) levels = atoi(NEXT());
    else if (!strcmp(a, "--iters")) iters = atoi(NEXT());
    else if (!strcmp(a, "--rad-px")) { rad_px = atof(NEXT()); have_rad = 1; }
    else if (!strcmp(a, "--camera")) { number = atoi(NEXT()); if (number < 1 || number > 15) { fprintf(stderr, "dfb_flow: --camera 1 to 15\n"); return 2; } }
    else if (!strcmp(a, "--mirror")) mirror = 1;
    else if (!strcmp(a, "--exposure-max")) exp_max_ms = atof(NEXT());
    else if (!strcmp(a, "--gain-max")) gain_max = atof(NEXT());
    else if (!strcmp(a, "--bright")) bright = atof(NEXT());
    else if (!strcmp(a, "--send")) send_to = NEXT();
    else if (!strcmp(a, "--frames")) frames_port = atoi(NEXT());
    else if (!strcmp(a, "--frames-every")) frames_every = atoi(NEXT());
    else if (!strcmp(a, "--print")) { every = 1; if (v && v[0] >= '0' && v[0] <= '9') every = atoi(NEXT()); }
    else if (!strcmp(a, "--bench")) bench = atof(NEXT());
    else if (!strcmp(a, "--save")) { save_dir = NEXT(); save_n = 30; if (i + 1 < argc && argv[i + 1][0] >= '0' && argv[i + 1][0] <= '9') save_n = atoi(argv[++i]); }
    else { usage(); return 2; }
  }
  if (!strcmp(subdev, "none") && !number) { fprintf(stderr, "dfb_flow: --subdev none is for --camera N: the flow needs a raw sensor's short exposure\n"); return 2; }
  if (number && !send_to) { fprintf(stderr, "dfb_flow: --camera needs --send HOST:PORT\n"); return 2; }
  if (number) { crop = 256; patch = 64; if (W < crop || H < crop) { crop = 64; patch = 16; levels = 2; } cx = cy = -1; frames_port = 0; }   /* (no patch of its own: the middle of the picture sets the exposure) */
  if (cx < 0) { cx = W / 2; cy = H / 2; }
  int bin = patch > 0 ? crop / patch : 0;
  if (bin < 2 || bin & 1 || bin * patch != crop || crop & 3) { fprintf(stderr, "dfb_flow: --crop %d / --patch %d must be an even whole number (2, 4, ...)\n", crop, patch); return 2; }
  int x0 = (cx - crop / 2) & ~3, y0 = (cy - crop / 2) & ~1;   /* (x on a whole 5-byte group of the packed format) */
  if (x0 < 0 || y0 < 0 || x0 + crop > W || y0 + crop > H) { fprintf(stderr, "dfb_flow: the patch (%d px around %d,%d) leaves the %dx%d frame\n", crop, cx, cy, W, H); return 2; }
  if (flow_init(&F, patch, levels, iters)) { fprintf(stderr, "dfb_flow: --patch %d with --levels %d doesn't fit (patch up to %d, its coarsest level 8 px or more)\n", patch, levels, FLOW_MAX_N); return 2; }

  int us = -1; struct sockaddr_in to; memset(&to, 0, sizeof to);
  if (send_to) {
    char host[64]; int port = 0;
    if (sscanf(send_to, "%63[^:]:%d", host, &port) != 2 || inet_pton(AF_INET, host, &to.sin_addr) != 1) { fprintf(stderr, "dfb_flow: --send HOST:PORT (an IPv4 address)\n"); return 2; }
    to.sin_family = AF_INET; to.sin_port = htons((uint16_t)port); us = socket(AF_INET, SOCK_DGRAM, 0);
  }
  signal(SIGINT, on_signal); signal(SIGTERM, on_signal); steady_words();
  camera C = { .sd = -1, .fd = -1 };
  if (cam_wait(&C, dev, subdev, W, H, fps, exp_max_ms, gain_max, us >= 0)) return !stop;
  if (number) fprintf(stderr, "dfb_flow: camera %d: %s %dx%d at %.1f fps, its pictures while they are wanted\n", number, dev, W, H, C.fps);
  else fprintf(stderr, "dfb_flow: %s %dx%d %s at %.1f fps; patch %d px around (%d,%d) binned %d → %d px (%.1f° wide at %.4f rad/px); exposure up to %.1f ms, gain up to ×%.0f%s\n",
          dev, W, H, C.raw10 ? "raw10" : "raw8", C.fps, crop, cx, cy, bin, patch, crop * rad_px * 57.2958, rad_px, C.exp_cap * C.line_s * 1e3, (double)C.gain_cap / GAIN_UNIT, send_to ? "" : " (not sending: no --send)");

  static uint8_t img[FLOW_MAX_N * FLOW_MAX_N];
  /* the patch's rows are copied out of the frame first, whole: the frame buffers are uncached (the camera writes
   * them), where reading byte by byte is many times slower than one sequential copy */
  int cbpl = C.raw10 ? crop / 4 * 5 : crop, xoff = C.raw10 ? x0 / 4 * 5 : x0;
  uint8_t *rows = malloc((size_t)cbpl * (size_t)crop);
  if (!rows) { fprintf(stderr, "dfb_flow: out of memory\n"); return 1; }
  /* the pictures for a reader (--frames): the whole frame copied out, then each 2x2 block one RGB pixel */
  frame_out FO; memset(&FO, 0, sizeof FO); FO.fd = FO.listen_fd = -1; uint8_t *whole = NULL, *pic = NULL; int order = 0;
  if (frames_port > 0) {
    if (frames_every < 1) frames_every = 1;
    order = C.pf == V4L2_PIX_FMT_SBGGR10P || C.pf == V4L2_PIX_FMT_SBGGR8 ? FO_BGGR : C.pf == V4L2_PIX_FMT_SGBRG10P || C.pf == V4L2_PIX_FMT_SGBRG8 ? FO_GBRG
          : C.pf == V4L2_PIX_FMT_SGRBG10P || C.pf == V4L2_PIX_FMT_SGRBG8 ? FO_GRBG : FO_RGGB;
    whole = malloc((size_t)C.bpl * (size_t)H); pic = malloc((size_t)(W / 2) * (size_t)(H / 2) * 3);
    if (!whole || !pic || frame_out_open(&FO, frames_port)) { fprintf(stderr, "dfb_flow: --frames %d: %s\n", frames_port, whole && pic ? strerror(errno) : "out of memory"); return 1; }
    fprintf(stderr, "dfb_flow: pictures (%dx%d, every %d frames) to a reader on 127.0.0.1:%d\n", W / 2, H / 2, frames_every, frames_port);
  }
  static asked_pic pics[2] = { { .level = 1 }, { .level = 1 } };
  double copy_sum = 0, bin_sum = 0, flow_sum = 0;
  double t_prev = 0, t0 = now(), proc_sum = 0, proc_max = 0, bench_end = bench > 0 ? t0 + bench : 0; long frames = 0, drops = 0, good = 0;
  unsigned seq_prev = 0; int have_seq = 0, ae_wait = 0, saved = 0;
  struct rusage ru0; getrusage(RUSAGE_SELF, &ru0); const camera C0 = C; int reopened = 0, fail = 0; double lost_said = -1e9;
  steady_memory(); double hello = -1;
  while (!stop) {
    struct pollfd p = { C.fd, POLLIN, 0 };
    int pr = poll(&p, 1, 1000);
    if (pr < 0 && errno == EINTR) continue;
    const char *lost = pr == 0 ? "no frame for a second" : pr < 0 || (p.revents & (POLLERR | POLLHUP | POLLNVAL)) ? "the camera stopped" : NULL;
    struct v4l2_buffer b = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP };
    if (!lost && xioctl(C.fd, VIDIOC_DQBUF, &b) < 0) { if (errno == EAGAIN) continue; lost = "the camera gave an error"; }
    if (!lost && b.index >= (unsigned)C.n) continue;
    if (lost) {   /* anew (after a second: a camera that fails at once doesn't keep the CPU) */
      reopened++; if (now() - lost_said > 30) { lost_said = now(); fprintf(stderr, "dfb_flow: %s: opening it again (%d times so far)\n", lost, reopened); }
      cam_close(&C); if (pr) poll(NULL, 0, 1000);
      if (cam_wait(&C, dev, subdev, W, H, fps, exp_max_ms, gain_max, us >= 0)) { if (!stop) fail = 1; break; }
      flow_reset(&F); have_seq = 0; t_prev = 0; ae_wait = 0;
      if (C.bpl != C0.bpl || C.raw10 != C0.raw10 || C.pf != C0.pf) { fprintf(stderr, "dfb_flow: another camera: starting again\n"); fail = 1; break; }
      continue;
    }
    double tp = now(), c0 = cpu_now();
    /* the patch's exposure middle: the frame starts at its timestamp, the patch's middle row is read out (its exposure
     * ending) row × line time later */
    double ts = b.timestamp.tv_sec + b.timestamp.tv_usec * 1e-6;
    double t_mid = ts + cy * C.line_s - C.exp_l * C.line_s * 0.5;
    if (have_seq && b.sequence != seq_prev + 1) { drops += (long)(b.sequence - seq_prev - 1); if (b.sequence - seq_prev > 3) flow_reset(&F); }
    seq_prev = b.sequence; have_seq = 1;
    if (!number) for (int j = 0; j < crop; j++) memcpy(rows + (size_t)j * cbpl, (const uint8_t *)C.mem[b.index] + (size_t)(y0 + j) * C.bpl + xoff, (size_t)cbpl);
    unsigned seq = b.sequence; int exp_used = C.exp_l, gain_used = C.gain;
    if (number && tp >= hello) { char h[48]; const int k = snprintf(h, sizeof h, "cam %d %.6f %d %d", number, have_rad ? rad_px : 0.0, mirror, W); hello = tp + 1; sendto(us, h, (size_t)k, MSG_DONTWAIT, (struct sockaddr *)&to, sizeof to); }
    if (us >= 0) { char ask[32]; ssize_t k; while ((k = recv(us, ask, sizeof ask - 1, MSG_DONTWAIT)) > 0) { ask[k] = 0; pic_asked(pics, ask, tp); } }
    for (int i = 0; i < 2; i++) if (pic_due(&pics[i], W, H, tp)) {   /* (out of the camera's memory now; sent at the end of this round) */
      asked_pic *P = &pics[i]; const int lh = H * P->w / W; uint16_t wh[2] = { (uint16_t)P->w, (uint16_t)lh }; uint32_t sq = seq; float e[3] = { (float)(exp_used * C.line_s * 1e3), (float)gain_used / (float)GAIN_UNIT, P->level };
      if (C.step ? frame_out_luma(P->b + 32, P->w, lh, C.mem[b.index], C.bpl, W, H, C.step, C.off) : frame_out_grey(P->b + 32, P->w, lh, C.mem[b.index], C.bpl, W, H, C.raw10, &P->level)) continue;
      memcpy(P->b, i ? "liv1" : "pic1", 4); if (number) P->b[3] = (uint8_t)(128 + number); memcpy(P->b + 4, &ts, 8); memcpy(P->b + 12, wh, 4); memcpy(P->b + 16, &sq, 4); memcpy(P->b + 20, e, 12); P->h = lh;
    }
    if (number) {   /* (no flow: only, for a raw sensor, how bright its middle is) */
      int bright_now = 0;
      if (!C.step) { for (int j = 0; j < crop; j++) memcpy(rows + (size_t)j * cbpl, (const uint8_t *)C.mem[b.index] + (size_t)(y0 + j) * C.bpl + xoff, (size_t)cbpl); bright_now = flow_bin_bayer(rows, cbpl, C.raw10, 0, 0, patch, bin, img); }
      xioctl(C.fd, VIDIOC_QBUF, &b); pics_send(pics, us, &to); frames++; const double took = (now() - tp) * 1e3; proc_sum += took; if (took > proc_max) proc_max = took;
      if (!C.step) expose(&C, bright_now, bright, &ae_wait);
      if (bench_end && now() > bench_end) break;
      continue;
    }
    int picture = whole && seq % (unsigned)frames_every == 0 && frame_out_wanted(&FO);   /* (only while a reader is there) */
    if (picture) memcpy(whole, C.mem[b.index], (size_t)C.bpl * (size_t)H);
    uint64_t t_ns = (uint64_t)b.timestamp.tv_sec * 1000000000ull + (uint64_t)b.timestamp.tv_usec * 1000ull;
    xioctl(C.fd, VIDIOC_QBUF, &b);
    if (picture) { frame_out_rgb(pic, whole, C.bpl, W, H, C.raw10, order); frame_out_balance(&FO, pic, W / 2, H / 2);
      frame_out_send(&FO, pic, W / 2, H / 2, t_ns, seq, (uint32_t)(exp_used * C.line_s * 1e6), (uint32_t)(100.0 * gain_used / GAIN_UNIT)); }
    double tc = cpu_now();
    int mean = flow_bin_bayer(rows, cbpl, C.raw10, 0, 0, patch, bin, img);
    double tb = cpu_now();
    flow_result r; int have = flow_frame(&F, img, patch, &r);
    double tf = cpu_now(); copy_sum += tc - c0; bin_sum += tb - tc; flow_sum += tf - tb;
    double dt = t_prev > 0 ? t_mid - t_prev : 0; t_prev = t_mid;
    expose(&C, mean, bright, &ae_wait);
    if (save_dir && saved < save_n) {
      char path[512]; snprintf(path, sizeof path, "%s/flow%04d.pgm", save_dir, saved++);
      FILE *f = fopen(path, "wb"); if (f) { fprintf(f, "P5\n%d %d\n255\n", patch, patch); fwrite(img, 1, (size_t)(patch * patch), f); fclose(f); }
      if (saved == save_n) fprintf(stderr, "dfb_flow: %d pictures in %s\n", saved, save_dir);
    }
    double proc = (now() - tp) * 1e3; proc_sum += proc; if (proc > proc_max) proc_max = proc; frames++;
    if (have && dt > 0) {
      double k = bin * rad_px / dt;
      double fx = r.dx * k * (mirror ? -1 : 1), fy = -r.dy * k;
      if (r.q > 0) good++;
      char line[256];
      int n = snprintf(line, sizeof line, "flow %.4f %.4f %.4f %.4f %.2f %.3f %.3f %.2f %.1f %d %.3f %.3f %.2f %u %.6f %d %.5f %d",
                       t_mid, dt, fx, fy, r.q, r.dx * bin, r.dy * bin, exp_used * C.line_s * 1e3, (double)gain_used / GAIN_UNIT, mean, r.texture, r.resid, proc, seq, rad_px, mirror, r.zoom / dt, W);
      if (us >= 0) sendto(us, line, (size_t)n, MSG_DONTWAIT, (struct sockaddr *)&to, sizeof to);
      if (every && frames % every == 0) { puts(line); fflush(stdout); }
    }
    pics_send(pics, us, &to);
    if (bench_end && now() > bench_end) break;
  }
  double el = now() - t0; struct rusage ru; getrusage(RUSAGE_SELF, &ru);
  double cpu = (ru.ru_utime.tv_sec - ru0.ru_utime.tv_sec) + (ru.ru_stime.tv_sec - ru0.ru_stime.tv_sec) + 1e-6 * ((ru.ru_utime.tv_usec - ru0.ru_utime.tv_usec) + (ru.ru_stime.tv_usec - ru0.ru_stime.tv_usec));
  double fn = frames ? (double)frames : 1;
  fprintf(stderr, "dfb_flow: %ld frames in %.1f s (%.1f fps, %ld dropped), %.0f%% with a reading; %.2f ms a frame (most %.2f: CPU: copy %.2f, bin %.2f, flow %.2f), %.0f%% of the CPU\n",
          frames, el, frames / el, drops, 100.0 * good / fn, proc_sum / fn, proc_max, copy_sum * 1e3 / fn, bin_sum * 1e3 / fn, flow_sum * 1e3 / fn, 100 * cpu / el);
  if (reopened) fprintf(stderr, "dfb_flow: the camera was opened again %d times\n", reopened);
  cam_close(&C);
  return fail;
}
