/* The drone's link program: the same at both ends, every radio a carrier of one link (dlink.h; docs/drone-link.md).
 *
 *   dfb_link air links.txt [--lab 127.0.0.1:14562] [--commands 127.0.0.1:14560] [--port 14570]
 *       on the drone's Pi (the suite's `link` service), beside dfb_pi, which takes it for a page: its lab port
 *       (pi/lab_tap.h) and its command port. It waits for links.txt (LiftLab's Send wiring puts it there) and takes a
 *       new one as it comes.
 *   dfb_link ground
 *       on the ground computer. ground/wifi_bridge.py starts it when LiftLab connects with more than Wi-Fi on, with
 *       the same text on its input, and a line drone=ADDRESS:PORT. It says where it listens ({"lab": PORT, "commands":
 *       PORT}, on 127.0.0.1), and twice a second how each link is. It ends when its input does.
 *
 * Each radio:
 *   wifi     a UDP datagram a packet
 *   elrs     CRSF on a serial port, to a transmitter module (the ground, which sets its packet rate, telemetry ratio and
 *            power too) or from a receiver. ExpressLRS passes on frames
 *            of type 0x28 and up addressed to the flight controller (up) or the handset (down), up to 64 bytes: a packet
 *            in each (type 0x7F, one it doesn't know). The sticks' channels (sent anyway, for the module to keep
 *            transmitting) carry the heartbeat: four bytes in the first four
 *   espnow, ble, and nrf24 on a USB port: an ESP32 with the radio firmware (esp32/), told its settings by this program
 *   serial   packets with zeros between them (pframe.h), over whatever carries bytes
 *   nrf24    on a Pi's SPI
 *   mqtt     a message a packet, on PREFIX/up and PREFIX/down */
#define _GNU_SOURCE
#include "dlink.h"
#include "link_cfg.h"
#include "mqtt_min.h"
#include "nrf24.h"
#include "pframe.h"
#include "rn_link.h"
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdarg.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#ifdef __linux__
#include <linux/gpio.h>
#include <linux/spi/spidev.h>
#endif
int serial_custom_baud(int fd, int baud);      /* pi/serial_baud.c */

static double now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }
static dlink D; static int role, beat_hz;
typedef struct {
  lk_one L; int kind, fd; char why[96]; double t_try;
  uint8_t out[2 * PFRAME_WIRE(PFRAME_MAX)]; int on;            /* bytes the port hasn't taken yet */
  pframe_rx R; uint8_t crsf[64]; int cn;
  struct sockaddr_in to, from; int have_to;                    /* Wi-Fi: where the other end is */
  int esp; char cfg[96]; int cfg_ok; double t_cfg;             /* an ESP32 radio: its settings, and whether it has them */
  nrf24 N; int ce;                                             /* an nRF24L01 on this computer's SPI */
  mq_client M; uint8_t mq_out[32768], mq_in[DL_MTU]; int mq_n, mq_over; uint32_t mq_len; char topic[96];
  double t_rc, t_ask; int pf, pc, tries, pn, found; uint8_t pb[320]; char miss[60];   /* ExpressLRS: the module's settings, asked for one by one */
  char host[64], addr[64]; int m_port; volatile int known;     /* MQTT: the broker's name, and its address once found (mq_find) */
} carrier;
static carrier K[DL_KINDS]; static int nK;

static void why(carrier *c, const char *fmt, ...) {
  char s[96]; va_list a; va_start(a, fmt); vsnprintf(s, sizeof s, fmt, a); va_end(a);
  for (char *p = s; *p; p++) if (*p == '"' || *p == '\\' || (unsigned char)*p < 32) *p = ' ';   /* (it goes into JSON) */
  if (strcmp(s, c->why)) { strcpy(c->why, s); fprintf(stderr, "%s: %s\n", DL_NAME[c->kind], *s ? s : "ready"); }
}

/* ── serial ports ── */
static int port_open(const char *dev, int baud) {
  int fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK); if (fd < 0) return -1;
  struct termios t; if (tcgetattr(fd, &t)) { close(fd); errno = ENOTTY; return -1; }
  cfmakeraw(&t); t.c_cflag &= ~(tcflag_t)CRTSCTS; t.c_cflag |= CLOCAL | CREAD; t.c_cc[VMIN] = 0; t.c_cc[VTIME] = 0;
  cfsetispeed(&t, B115200); cfsetospeed(&t, B115200); tcsetattr(fd, TCSANOW, &t);
  if (baud != 115200 && serial_custom_baud(fd, baud) && !strstr(dev, "pts") && !strstr(dev, "ttys")) { close(fd); errno = EINVAL; return -1; }   /* (a pseudo-terminal, as the tests use, has no speed) */
  tcflush(fd, TCIOFLUSH); return fd;
}
static void flush(carrier *c) {
  if (!c->on || c->fd < 0) return;
  ssize_t k = write(c->fd, c->out, (size_t)c->on);
  if (k > 0) { memmove(c->out, c->out + k, (size_t)(c->on - k)); c->on -= (int)k; }
  else if (k < 0 && errno != EAGAIN && errno != EINTR) { why(c, "%s: %s", c->L.port, strerror(errno)); close(c->fd); c->fd = -1; c->on = 0; }
}
static int put(carrier *c, const uint8_t *b, int n) {
  if (c->fd < 0) return 1;                                     /* (gone: as good as lost) */
  flush(c); if (c->on + n > (int)sizeof c->out || c->on > PFRAME_MAX / 2) return 0;
  memcpy(c->out + c->on, b, (size_t)n); c->on += n; flush(c); return 1;
}
static int put_frame(carrier *c, int kind, const uint8_t *p, int n) {   /* to an ESP32: what it is, then the bytes */
  uint8_t b[PFRAME_MAX], w[PFRAME_WIRE(PFRAME_MAX)]; if (n + 1 > PFRAME_MAX) return 1;
  b[0] = (uint8_t)kind; memcpy(b + 1, p, (size_t)n); return put(c, w, pframe_encode(b, n + 1, w, sizeof w));
}

/* ── ExpressLRS: CRSF ── */
enum { CRSF_FC = 0xC8, CRSF_HANDSET = 0xEA, CRSF_TX = 0xEE, CRSF_STATS = 0x14, CRSF_RC = 0x16, CRSF_OURS = 0x7F };
static uint8_t crc8(const uint8_t *p, int n) { uint8_t c = 0; for (int i = 0; i < n; i++) { c ^= p[i]; for (int k = 0; k < 8; k++) c = (uint8_t)(c & 0x80 ? (c << 1) ^ 0xD5 : c << 1); } return c; }
static int crsf(uint8_t *o, int to, int type, const uint8_t *p, int n) { o[0] = (uint8_t)to; o[1] = (uint8_t)(n + 2); o[2] = (uint8_t)type; memcpy(o + 3, p, (size_t)n); o[3 + n] = crc8(o + 2, n + 1); return n + 4; }
/* The module's settings (its "Lua" ones: ExpressLRS lua.cpp): each is asked for by number, comes in pieces, and the
 * three that are ours are written if they are something else. */
static void elrs_ask(carrier *c, double t) {
  if (c->found == 7 || c->pf > 40 || t - c->t_ask < (c->pf == 1 && c->tries > 5 ? 2 : 0.25)) return;
  if (c->tries++ > 5 && c->pf > 1) { c->pf++; c->pc = c->pn = c->tries = 0; }              /* (that one doesn't come) */
  const uint8_t p[4] = { CRSF_TX, CRSF_HANDSET, (uint8_t)c->pf, (uint8_t)c->pc }; uint8_t f[16]; c->t_ask = t;
  if (c->pf > 40) { if (c->found != 7) why(c, "set the module's rate, telemetry and power on the module"); return; }
  if (c->tries == 6 && c->pf == 1) why(c, "no ExpressLRS module answers on %s", c->L.port);
  put(c, f, crsf(f, CRSF_TX, 0x2C, p, 4));
}
static void elrs_setting(carrier *c, const uint8_t *f, int n) {   /* dest, type; to, from, number, pieces to come, data */
  if (n < 9 || f[3] != CRSF_HANDSET || f[4] != CRSF_TX || f[5] != c->pf) return;
  if (c->pn + n - 8 <= (int)sizeof c->pb - 1) { memcpy(c->pb + c->pn, f + 7, (size_t)(n - 8)); c->pn += n - 8; }
  c->tries = 0; c->t_ask = -1e9; if (f[6]) { c->pc++; return; }
  static const char *const NAME[3] = { "Packet Rate", "Telem Ratio", "Max Power" }; char want[3][12];
  snprintf(want[0], 12, "%d", c->L.rate); snprintf(want[1], 12, "1:%d", c->L.ratio); snprintf(want[2], 12, "%d", c->L.power);
  c->pb[c->pn] = 0; const char *name = (char *)c->pb + 2; const int at = 3 + (int)strlen(name);
  if (c->pn > at && (c->pb[1] & 0x3F) == 9) for (int k = 0; k < 3; k++) if (!strcmp(name, NAME[k])) {   /* (a choice: its options, a ; between, then the one it has) */
    const char *o = (char *)c->pb + at, *end = o + strlen(o); const int now_it_is = end + 1 < (char *)c->pb + c->pn ? (uint8_t)end[1] : -1; int i = 0, have = -1;
    for (const char *q = o; q < end; i++) { const size_t l = strcspn(q, ";"), w = strlen(want[k]); if (!strncmp(q, want[k], w) && !(q[w] >= '0' && q[w] <= '9') && have < 0) have = i; q += l + (q[l] == ';'); }
    c->found |= 1 << k;
    if (have < 0) snprintf(c->miss, sizeof c->miss, "the module has no %s of %s", NAME[k], want[k]);
    else if (have != now_it_is) { const uint8_t p[4] = { CRSF_TX, CRSF_HANDSET, (uint8_t)c->pf, (uint8_t)have }; uint8_t w[16]; put(c, w, crsf(w, CRSF_TX, 0x2D, p, 4)); }
  }
  c->pf++; c->pc = c->pn = 0; why(c, "%s", c->miss);
}
static void crsf_got(carrier *c, const uint8_t *f, int n, double t) {
  if (f[2] == CRSF_OURS && n > 6) dl_rx(&D, c->kind, f + 5, n - 6, t);
  else if (f[2] == 0x2B && role == DL_GROUND) elrs_setting(c, f, n);
  else if (f[2] == CRSF_STATS && n >= 14) {                    /* the radio's own word: how much of their packets comes */
    const int lq = f[3 + (role == DL_AIR ? 2 : 8)]; if (lq <= 100) dl_lq(&D, c->kind, lq);
  } else if (f[2] == CRSF_RC && n >= 26 && role == DL_AIR) {
    uint8_t b[4]; int bit = 0;
    for (int i = 0; i < 4; i++) { int v = 0; for (int k = 0; k < 11; k++, bit++) if (f[3 + (bit >> 3)] >> (bit & 7) & 1) v |= 1 << k; v = (int)lrint((v - 172) * 255 / 1639.0); b[i] = (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v); }
    dl_beat_in(&D, c->kind, b, t);
  }
}
static void crsf_feed(carrier *c, uint8_t b, double t) {
  if (!c->cn) { if (b == CRSF_FC || b == CRSF_HANDSET || b == CRSF_TX || b == 0xEC) c->crsf[c->cn++] = b; return; }
  if (c->cn == 1 && (b < 2 || b > 62)) { c->cn = 0; return; }
  c->crsf[c->cn++] = b; if (c->cn < c->crsf[1] + 2) return;
  const int n = c->cn; c->cn = 0; if (crc8(c->crsf + 2, n - 3) == c->crsf[n - 1]) crsf_got(c, c->crsf, n, t);
}
static void sticks(carrier *c, double t) {                     /* the ground: the module transmits while these come */
  if (t - c->t_rc < 1.0 / beat_hz) return;
  c->t_rc = t; uint8_t p[22] = { 0 }, f[32], b[4] = { 0, 0, 0, 0 }; dl_beat_out(&D, c->kind, b, t);
  for (int i = 0, bit = 0; i < 16; i++) { int v = i < 4 ? 172 + (int)lrint(b[i] * 1639 / 255.0) : i == 4 ? 172 : 992; for (int k = 0; k < 11; k++, bit++) if (v >> k & 1) p[bit >> 3] |= (uint8_t)(1 << (bit & 7)); }
  put(c, f, crsf(f, CRSF_TX, CRSF_RC, p, 22));
}

/* ── an nRF24L01 on SPI ── */
#ifdef __linux__
static int spi_xfer(void *ctx, const uint8_t *tx, uint8_t *rx, int n) {
  carrier *c = ctx; struct spi_ioc_transfer x; memset(&x, 0, sizeof x); x.tx_buf = (unsigned long)tx; x.rx_buf = (unsigned long)rx; x.len = (uint32_t)n; x.speed_hz = 8000000; x.bits_per_word = 8;
  return ioctl(c->fd, SPI_IOC_MESSAGE(1), &x) < 0 ? -1 : 0;
}
static void spi_ce(void *ctx, int v) { carrier *c = ctx; struct gpiohandle_data d; memset(&d, 0, sizeof d); d.values[0] = (uint8_t)(v ? 1 : 0); ioctl(c->ce, GPIOHANDLE_SET_LINE_VALUES_IOCTL, &d); }
static void spi_wait(void *ctx, int us) { (void)ctx; usleep((useconds_t)us); }
static void key_of(uint8_t k[8]);
static int spi_open(carrier *c) {
  uint8_t mode = SPI_MODE_0, bits = 8; uint32_t speed = 8000000;
  if ((c->fd = open(c->L.port, O_RDWR)) < 0) { why(c, "%s: %s (is SPI on? raspi-config)", c->L.port, strerror(errno)); return -1; }
  ioctl(c->fd, SPI_IOC_WR_MODE, &mode); ioctl(c->fd, SPI_IOC_WR_BITS_PER_WORD, &bits); ioctl(c->fd, SPI_IOC_WR_MAX_SPEED_HZ, &speed);
  int chip = open("/dev/gpiochip0", O_RDWR); struct gpiohandle_request q; memset(&q, 0, sizeof q);
  q.lineoffsets[0] = (uint32_t)c->L.ce; q.lines = 1; q.flags = GPIOHANDLE_REQUEST_OUTPUT; snprintf(q.consumer_label, sizeof q.consumer_label, "nrf24 ce");
  const int r = chip < 0 ? -1 : ioctl(chip, GPIO_GET_LINEHANDLE_IOCTL, &q); const int e = errno; if (chip >= 0) close(chip);
  if (r < 0) { why(c, "its CE pin, GPIO %d: %s", c->L.ce, strerror(e)); close(c->fd); c->fd = -1; return -1; }
  c->ce = q.fd; nrf24_hal H = { spi_xfer, spi_ce, spi_wait, c }; uint8_t k[8]; key_of(k); char err[90];
  if (nrf24_start(&c->N, &H, k, role == DL_GROUND, c->L.kbps, err, sizeof err)) { why(c, "%s", err); close(c->fd); close(c->ce); c->fd = -1; return -1; }
  return 0;
}
#else
static int spi_open(carrier *c) { why(c, "this computer has no SPI: use an ESP32 on USB"); return -1; }
#endif
static void key_of(uint8_t k[8]) { const uint8_t m[4] = { 'a', 'd', 'd', 'r' }; uint64_t h = dl_siphash(D.k0, D.k1, m, 4); for (int i = 0; i < 8; i++) k[i] = (uint8_t)(h >> (8 * i)); }
static int is_spi(const carrier *c) { return c->kind == DL_NRF24 && !strncmp(c->L.port, "/dev/spidev", 11); }
static void got_pkt(void *ctx, const uint8_t *p, int n) { dl_rx(&D, ((carrier *)ctx)->kind, p, n, now()); }

/* ── MQTT ── */
/* (a name can take seconds to find, or not be: not while the other links wait) */
static void *mq_find(void *ctx) {
  carrier *c = ctx; struct addrinfo h = { .ai_family = AF_INET, .ai_socktype = SOCK_STREAM }, *ai = 0;
  while (getaddrinfo(c->host, 0, &h, &ai) || !ai) sleep(3);
  inet_ntop(AF_INET, &((struct sockaddr_in *)(void *)ai->ai_addr)->sin_addr, c->addr, sizeof c->addr); freeaddrinfo(ai); c->known = 2; return 0;
}
static void mq_begin(void *ctx, uint32_t len) { carrier *c = ctx; c->mq_n = 0; c->mq_len = len; }
static void mq_bytes(void *ctx, const uint8_t *b, int n) {
  carrier *c = ctx; if (c->mq_len > sizeof c->mq_in) return;
  memcpy(c->mq_in + c->mq_n, b, (size_t)n); c->mq_n += n; if ((uint32_t)c->mq_n == c->mq_len) dl_rx(&D, c->kind, c->mq_in, c->mq_n, now());
}
static void mq_say(void *ctx, const char *s) { carrier *c = ctx; if (mq_up(&c->M)) why(c, ""); else { const char *p = strncmp(s, "MQTT: ", 6) ? s : s + 6; why(c, "%.*s", (int)strcspn(p, ";"), p); } }

/* ── each carrier: its packets out ── */
static int carry(void *ctx, const uint8_t *p, int n) {
  carrier *c = ctx; uint8_t w[PFRAME_WIRE(PFRAME_MAX)];
  switch (c->kind) {
    case DL_WIFI: if (c->have_to && c->fd >= 0 && sendto(c->fd, p, (size_t)n, MSG_DONTWAIT, (struct sockaddr *)&c->to, sizeof c->to) < 0 && (errno == EAGAIN || errno == ENOBUFS)) return 0; return 1;
    case DL_ELRS: { uint8_t b[64]; b[0] = role == DL_GROUND ? CRSF_FC : CRSF_HANDSET; b[1] = role == DL_GROUND ? CRSF_HANDSET : CRSF_FC; memcpy(b + 2, p, (size_t)n);
      return put(c, w, crsf(w, role == DL_GROUND ? CRSF_TX : CRSF_FC, CRSF_OURS, b, n + 2)); }
    case DL_MQTT: if (c->M.tx && mq_up(&c->M)) mq_publish(&c->M, c->topic, p, (uint32_t)n, now()); return 1;
    case DL_SERIAL: return put(c, w, pframe_encode(p, n, w, sizeof w));
    default: return is_spi(c) ? c->fd < 0 || nrf24_put(&c->N, p, n) : !c->cfg_ok || put_frame(c, 'T', p, n);
  }
}
/* what it carries, and how fast (the protocol's own bytes in it) */
static dl_path_cfg path_of(carrier *c) {
  dl_path_cfg P = { .tx = 1, .rx = 1, .keep = 0.1, .send = carry, .ctx = c }; const lk_one *L = &c->L;
  switch (c->kind) {
    case DL_WIFI: P.mtu = 1200; P.rate = 400e3; break;
    case DL_MQTT: P.mtu = 1200; P.rate = 100e3; break;
    case DL_ESPNOW: P.mtu = 246; P.rate = L->lr ? 12e3 : 40e3; break;
    case DL_BLE: P.mtu = 240; P.rate = 12e3; break;
    case DL_NRF24: P.mtu = NRF24_MTU; P.rate = L->kbps == 250 ? 3e3 : L->kbps == 1000 ? 8e3 : 12e3; P.slow = 1; break;
    case DL_ELRS: {                                            /* 5 bytes a packet (10 at 500 Hz's full size isn't counted on): up in every other one, and one for each that comes down */
      double down = (double)L->rate / L->ratio, up = down < L->rate / 2.0 ? down : L->rate / 2.0;
      P.mtu = 58; P.rate = 0.7 * 5 * (role == DL_GROUND ? up : down); if (P.rate < 15) P.rate = 15; P.slow = 1; P.keep = 0.5; break; }
    default: {
      P.rate = 0.85 * L->baud / 10; P.mtu = (int)(P.rate * 0.06); P.mtu = P.mtu < 64 ? 64 : P.mtu > 250 ? 250 : P.mtu; P.slow = P.rate < 8e3;
      if (L->half == 1) { P.polled = 1; P.rate /= 2; }
      if (L->half == 2) { P.tx = role == DL_GROUND; P.rx = !P.tx; }
      if (L->half == 3) { P.tx = role == DL_AIR; P.rx = !P.tx; } }
  }
  if (L->room > 0) P.rate = L->room;                            /* (its definition's: link_cfg.h #room=) */
  return P;
}
static int udp_open(carrier *c, const char *drone, int port) {
  struct sockaddr_in a = { .sin_family = AF_INET, .sin_addr.s_addr = htonl(INADDR_ANY), .sin_port = htons((uint16_t)(role == DL_AIR ? port : 0)) };
  if ((c->fd = socket(AF_INET, SOCK_DGRAM, 0)) < 0 || bind(c->fd, (struct sockaddr *)&a, sizeof a)) { why(c, "port %d: %s", port, strerror(errno)); if (c->fd >= 0) close(c->fd); c->fd = -1; return -1; }
  fcntl(c->fd, F_SETFL, O_NONBLOCK); if (role == DL_AIR) return 0;
  char h[64]; snprintf(h, sizeof h, "%s", drone); char *p = strrchr(h, ':'); if (p) *p = 0;
  struct addrinfo hint = { .ai_family = AF_INET, .ai_socktype = SOCK_DGRAM }, *ai = 0;
  if (!*h || getaddrinfo(h, p ? p + 1 : "14570", &hint, &ai) || !ai) { why(c, "can't find %s", *h ? h : "the drone's address"); close(c->fd); c->fd = -1; return -1; }
  memcpy(&c->to, ai->ai_addr, sizeof c->to); freeaddrinfo(ai); c->have_to = 1; return 0;
}
static void carrier_open(carrier *c, const lk_cfg *C, int port) {
  c->on = c->cn = 0; c->pf = 1; c->pc = c->pn = c->tries = c->found = 0; c->miss[0] = 0; pframe_rx_init(&c->R); c->cfg_ok = 0; int r = 0;
  if (c->kind == DL_WIFI) r = udp_open(c, C->drone, port);
  else if (c->kind == DL_MQTT) {
    if (c->M.tx) return;                                       /* (it connects again by itself) */
    if (c->known < 2) { if (!c->known) { c->known = 1; char pr[64]; pthread_t th; if (mq_parse_url(c->L.port, c->host, sizeof c->host, &c->m_port, pr, sizeof pr) || pthread_create(&th, 0, mq_find, c)) { why(c, "not a broker's address: %s", c->L.port); return; } pthread_detach(th); why(c, "looking for %s", c->host); } return; }
    char host[64], pre[64], id[24], sub[96]; int p; if (mq_parse_url(c->L.port, host, sizeof host, &p, pre, sizeof pre)) { why(c, "not a broker's address: %s", c->L.port); return; }
    snprintf(id, sizeof id, "liftlab-%s-%08x", role == DL_AIR ? "air" : "gnd", (unsigned)D.me); snprintf(sub, sizeof sub, "%s/%s", pre, role == DL_AIR ? "up" : "down"); snprintf(c->topic, sizeof c->topic, "%s/%s", pre, role == DL_AIR ? "down" : "up");
    mq_init(&c->M, c->addr, p, id, sub, c->mq_out, sizeof c->mq_out); c->M.on_begin = mq_begin; c->M.on_bytes = mq_bytes; c->M.on_say = mq_say; c->M.ctx = c; return;
  } else if (is_spi(c)) r = spi_open(c);
  else {
    const int baud = c->kind == DL_SERIAL ? c->L.baud : c->kind == DL_ELRS ? (role == DL_AIR ? 420000 : 400000) : 921600;
    if ((c->fd = port_open(c->L.port, baud)) < 0) { why(c, "%s: %s", c->L.port, strerror(errno)); r = -1; }
  }
  if (!r && !c->esp) why(c, "");
}
static void carrier_poll(carrier *c, const lk_cfg *C, int port, double t) {
  if (c->kind == DL_MQTT) { if (c->M.tx) mq_poll(&c->M, t); else carrier_open(c, C, port); return; }
  if (c->fd < 0) { if (t - c->t_try > 1) { c->t_try = t; carrier_open(c, C, port); } if (c->fd < 0) return; }
  if (is_spi(c)) { nrf24_poll(&c->N, t, got_pkt, c); return; }
  if (c->kind == DL_WIFI) {
    uint8_t b[DL_MTU + 1]; for (int k = 0; k < 64; k++) {
      socklen_t fl = sizeof c->from; ssize_t n = recvfrom(c->fd, b, sizeof b, 0, (struct sockaddr *)&c->from, &fl);
      if (n < 0) { if (errno == ECONNREFUSED) continue; break; }
      if (dl_rx(&D, c->kind, b, (int)n, t) && role == DL_AIR) { c->to = c->from; c->have_to = 1; }   /* (who signs right is answered) */
    }
    /* someone new says hello: answered at once, if it signs right it is taken (dlink.c) */
    if (role == DL_AIR && D.cand != D.peer && D.answer) { c->to = c->from; c->have_to = 1; }
    return;
  }
  uint8_t b[512]; ssize_t n;
  while ((n = read(c->fd, b, sizeof b)) > 0) for (ssize_t i = 0; i < n; i++) {
    if (c->kind == DL_ELRS) { crsf_feed(c, b[i], t); continue; }
    uint8_t p[PFRAME_MAX]; const int m = pframe_feed(&c->R, b[i], p, sizeof p); if (m <= 0) continue;
    if (!c->esp) { dl_rx(&D, c->kind, p, m, t); continue; }
    if (p[0] == 'R' && m > 2) dl_rx(&D, c->kind, p + 2, m - 2, t);                               /* (p[1]: its signal) */
    else if (p[0] == 'K' && m - 1 == (int)strlen(c->cfg) && !memcmp(p + 1, c->cfg, (size_t)m - 1)) { if (!c->cfg_ok) why(c, ""); c->cfg_ok = 1; c->t_cfg = t; }
    else if (p[0] == 'S') why(c, "%.*s", m - 1, p + 1);
  }
  if (n < 0 && errno != EAGAIN && errno != EINTR) { why(c, "%s: %s", c->L.port, strerror(errno)); close(c->fd); c->fd = -1; return; }
  if (c->esp && t - c->t_try > (c->cfg_ok ? 2 : 0.4)) {         /* its settings, until it says it has them, and now and then: it may have started again */
    c->t_try = t; put_frame(c, 'C', (uint8_t *)c->cfg, (int)strlen(c->cfg));
    if (c->cfg_ok && t - c->t_cfg > 5) c->cfg_ok = 0;
    if (!c->cfg_ok && !c->why[0]) why(c, "no radio firmware answers on %s", c->L.port);
  }
  if (c->kind == DL_ELRS && role == DL_GROUND) { sticks(c, t); elrs_ask(c, t); }
  flush(c);
}

/* ── the page's traffic as messages (pi/lab_tap.h says what each datagram is) ── */
static int lab = -1, cmds = -1; static struct sockaddr_in lab_at, cmd_at; static int have_lab, have_cmd;   /* the ground: the bridge's sockets; the air: dfb_pi's ports */
static uint8_t knobs[4 + 4 * 64]; static int knobs_n; static uint32_t knobs_seq; static double knobs_t;
static int udp_local(void) { int fd = socket(AF_INET, SOCK_DGRAM, 0); struct sockaddr_in a = { .sin_family = AF_INET, .sin_addr.s_addr = htonl(INADDR_LOOPBACK) }; if (fd < 0 || bind(fd, (struct sockaddr *)&a, sizeof a)) { perror("a local port"); exit(1); } fcntl(fd, F_SETFL, O_NONBLOCK); return fd; }
static int port_of(int fd) { struct sockaddr_in a; socklen_t n = sizeof a; getsockname(fd, (struct sockaddr *)&a, &n); return ntohs(a.sin_port); }
static void to_lab(const uint8_t *b, int n) { if (have_lab) sendto(lab, b, (size_t)n, 0, (struct sockaddr *)&lab_at, sizeof lab_at); }
static void send_knobs(double t) {
  uint8_t f[4 + sizeof knobs] = { 'f', RN_LINK_RT_IN, 0, 0 }; knobs_seq++; memcpy(f + 4, &knobs_seq, 4); memcpy(f + 8, knobs, (size_t)knobs_n);
  to_lab(f, 8 + knobs_n); knobs_t = t;
}
enum { SAYS_POWER = 0x92 };                                    /* a state's key: the report that starts with "power:" (RN_LINK_REPORT: "runtime:") */
static void take(void *ctx, int type, int key, const uint8_t *b, int n) {
  (void)ctx;
  if (type == DL_CMD) { if (have_cmd) sendto(cmds, b, (size_t)n, 0, (struct sockaddr *)&cmd_at, sizeof cmd_at); return; }
  if (role == DL_AIR) {
    if (type == DL_KNOBS) { if (n <= (int)sizeof knobs) { memcpy(knobs, b, (size_t)n); knobs_n = n; send_knobs(now()); } return; }
    to_lab(b, n); return;
  }
  if (type != DL_LOG && !(type == DL_STATE && key >= 128) && !(type == DL_DATA && b[0] == 'r')) { to_lab(b, n); return; }   /* a datagram as it was */
  /* a record (type, then its time, then its bytes): alone in a batch */
  uint8_t o[DL_MSG + 16] = { 'b', 1 }; const int rec = type == DL_STATE ? key == SAYS_POWER ? RN_LINK_REPORT : key : b[type == DL_DATA]; if (type != DL_STATE) { b += 1 + (type == DL_DATA); n -= 1 + (type == DL_DATA); }
  if (n < 4 || n - 4 > 1388) return;
  const int len = n - 4; o[4] = (uint8_t)rec; o[6] = (uint8_t)len; o[7] = (uint8_t)(len >> 8); memcpy(o + 8, b, (size_t)n); to_lab(o, 4 + 8 + ((len + 3) & ~3));
}
enum { CTL_PANIC = 1, CTL_STOP = 6 };                          /* fc/rt_core.h RT_CTL_ */
static void from_jobs(const uint8_t *b, int n, double t);
static void from_page(const uint8_t *b, int n, double t) {     /* the ground */
  if (b[0] == 'f' && n >= 12 && b[1] == RN_LINK_RT_IN) dl_send(&D, DL_KNOBS, 0, b + 8, n - 8, t);
  else if (b[0] == 'f' && b[1] == RN_LINK_RT_CTL) {            /* Run and Stop: before anything. A Run that hasn't come yet mustn't come after a Stop */
    if (n >= 8 && (b[4] == CTL_PANIC || b[4] == CTL_STOP)) dl_forget(&D, DL_NOW);
    dl_put(&D, DL_DATA, DL_NOW, 0, 0, b, n, t);
  }
  else if (b[0] == 'h') dl_send(&D, DL_STATE, 'h', b, n, t);
  else if (b[0] == 'j') from_jobs(b, n, t);
  else dl_send(&D, b[0] == 'p' || b[0] == 'g' || (b[0] == 'l' && b[1] == 6) ? DL_FILE : DL_DATA, 0, b, n, t);   /* ('g' asks what is missing: after its pieces;
                                                                 'l' 6: a piece of the program's note, flight_log.h. Bulk goes as a file, behind Run and Stop) */
}
/* A command line on the ground. A base's light map (pi/space_in.h) is many lines a second: they take the room the rest leaves, the newest
 * of each layer; where to go is a command, and only the last one counts; after "off" nothing said before it may come. */
enum { OF_BODY = 1, OF_FIX, OF_GOAL, OF_CAM = 0x100, OF_JOBS = 0x1000, OF_LAYER = 0x10000 };   /* dl_put's `what` */
static void from_line(const uint8_t *b, int n, double t) {
  static uint32_t no; char s[48]; const int k = n < (int)sizeof s - 1 ? n : (int)sizeof s - 1; memcpy(s, b, (size_t)k); s[k] = 0; no++;
  int layer; uint32_t what = 0; int place = DL_AT_CMD;
  if (!strncmp(s, "space ", 6)) {
    const char *a = s + 6;
    if (!strncmp(a, "map ", 4)) { if (sscanf(a + 4, "%*s %d", &layer) == 1) { place = DL_FRESH; what = OF_LAYER + (uint32_t)(uint16_t)layer; } }
    else if (!strncmp(a, "body ", 5)) { place = DL_FRESH; what = OF_BODY; }
    else if (!strncmp(a, "fix ", 4)) { place = DL_FRESH; what = OF_FIX; }
    else if (!strncmp(a, "floor ", 6)) place = DL_FRESH;
    else if (!strncmp(a, "goal ", 5)) what = OF_GOAL;
    else if (!strncmp(a, "off", 3)) { dl_forget(&D, DL_FRESH); dl_forget_of(&D, OF_GOAL); }
  }
  dl_put(&D, DL_CMD, place, what, no, b, n, t);
}
/* The person's own jobs (jobs/jobs_wire.h). Their values, what they ask for, their settings, and how they do: only the newest is worth
 * anything, and the values that may steer take turns with the telemetry; their code goes as a file. */
static void from_jobs(const uint8_t *b, int n, double t) {
  static uint32_t no; const int kind = n >= 8 ? b[2] : 0; const uint32_t who = OF_JOBS + (uint32_t)((b[1] & 7) << 9 | (b[3] & 7) << 6);
  if (kind == 'V' && n >= 12) dl_put(&D, DL_DATA, DL_AT_STATE, who + (b[11] & 31), ++no, b, n, t);
  else if (kind == 'S') dl_put(&D, DL_DATA, DL_AT_STATE, who + 32, ++no, b, n, t);
  else if (kind == 'W') dl_put(&D, DL_DATA, DL_AT_DATA, who + 33, ++no, b, n, t);
  else if (kind == 'H') dl_put(&D, DL_DATA, DL_AT_DATA, who + 34, ++no, b, n, t);
  else if (kind == 'N') dl_put(&D, DL_DATA, DL_AT_DATA, who + 35 + (b[4] & 15), ++no, b, n, t);
  else if (kind == 'L') dl_put(&D, DL_DATA, DL_AT_LOG, 0, 0, b, n, t);
  else if (kind) dl_send(&D, kind == 'P' || kind == 'G' ? DL_FILE : DL_DATA, 0, b, n, t);
}
static void from_pi(const uint8_t *b, int n, double t) {       /* the air: its batches taken apart, each record in its own place in the queue */
  if (b[0] == 'i' || b[0] == 'Z') { dl_send(&D, DL_STATE, b[0], b, n, t); return; }
  if (b[0] == 'V' && n > 12) { uint32_t frame; memcpy(&frame, b + 8, 4); dl_put(&D, DL_DATA, DL_PICTURE, OF_CAM + b[3], frame, b, n, t); return; }   /* (cam_live.h: a piece of a camera's picture) */
  if (b[0] == 'j') { from_jobs(b, n, t); return; }
  if (b[0] != 'b') { dl_send(&D, b[0] == 'L' ? DL_FILE : DL_DATA, 0, b, n, t); return; }
  for (int at = 4, k = 0; k < b[1] && at + 8 <= n; k++) {
    const int type = b[at], len = b[at + 2] | b[at + 3] << 8; if (at + 8 + len > n || len + 6 > DL_MSG) return;
    uint8_t m[DL_MSG]; const int nums = type == RN_LINK_RT_TEL || type == 0xA4 || type == 0xA8 || type == 0xA9 || type == 0xA0 || type == RN_LINK_POWER;   /* (lab_tap.h: LAB_PI_TEL, LAB_TEL_KEPT, LAB_PI_TEL_KEPT, LAB_PI) */
    if (nums && len < 900) dl_send(&D, DL_STATE, type | DL_NUMS, b + at + 4, len + 4, t);
    else if (type == RN_LINK_REPORT && len > 8 && len < 900 && (!memcmp(b + at + 8, "runtime:", 8) || !memcmp(b + at + 8, "power:", 6)))   /* (how it is, again and again: the newest counts, not a line to keep) */
      dl_send(&D, DL_STATE, b[at + 8] == 'r' ? RN_LINK_REPORT : SAYS_POWER, b + at + 4, len + 4, t);
    else if (type == RN_LINK_RT_LOG || type == 0xA5 || type == RN_LINK_RT_TRACE) { m[0] = (uint8_t)type; memcpy(m + 1, b + at + 4, (size_t)len + 4); dl_send(&D, DL_LOG, 0, m, len + 5, t); }
    else { m[0] = 'r'; m[1] = (uint8_t)type; memcpy(m + 2, b + at + 4, (size_t)len + 4); dl_send(&D, DL_DATA, 0, m, len + 6, t); }
    at += 8 + ((len + 3) & ~3);
  }
}
static void local(double t) {
  uint8_t b[2048]; ssize_t n; struct sockaddr_in a; socklen_t al;
  for (int k = 0; k < 64 && (al = sizeof a, n = recvfrom(lab, b, sizeof b, 0, (struct sockaddr *)&a, &al)) != 0; k++) {
    if (n < 0) { if (errno == ECONNREFUSED) continue; break; }
    if (role == DL_GROUND) { lab_at = a; have_lab = 1; }
    if (n < 4 || n > DL_MSG) continue;
    if (role == DL_GROUND) from_page(b, (int)n, t); else from_pi(b, (int)n, t);
  }
  for (int k = 0; k < 16 && (al = sizeof a, n = recvfrom(cmds, b, sizeof b, 0, (struct sockaddr *)&a, &al)) != 0; k++) {
    if (n < 0) { if (errno == ECONNREFUSED) continue; break; }
    if (role == DL_GROUND) { cmd_at = a; have_cmd = 1; }
    if (role == DL_GROUND && n <= DL_MSG) { from_line(b, (int)n, t); continue; }
    for (ssize_t i = 0; i < n; i += DL_MSG) dl_send(&D, DL_CMD, 0, b + i, (int)(n - i < DL_MSG ? n - i : DL_MSG), t);
  }
}
static int address(const char *s, struct sockaddr_in *a) {
  char h[64]; snprintf(h, sizeof h, "%s", s); char *p = strrchr(h, ':'); if (!p) return -1;
  *p = 0; memset(a, 0, sizeof *a); a->sin_family = AF_INET; a->sin_port = htons((uint16_t)atoi(p + 1)); return inet_pton(AF_INET, h, &a->sin_addr) == 1 ? 0 : -1;
}
static uint32_t session(void) {
  uint32_t s = 0; int fd = open("/dev/urandom", O_RDONLY); if (fd >= 0) { if (read(fd, &s, sizeof s) != (ssize_t)sizeof s) s = 0; close(fd); }
  return s ? s : (uint32_t)time(0) ^ (uint32_t)getpid() << 16;
}
static void tell(double t) {                                   /* the ground: how each link is, for the page */
  const int use = dl_use(&D, t); printf("{\"use\":%s%s%s,\"links\":[", use < 0 ? "null" : "\"", use < 0 ? "" : DL_NAME[use], use < 0 ? "" : "\"");
  for (int i = 0; i < nK; i++) {
    const dl_path *P = &D.P[K[i].kind]; const int up = dl_up(&D, K[i].kind, t), alone = P->C.tx != P->C.rx && nK == 1;
    float lq = P->C.rx ? P->lq : P->lq_out; if (P->C.rx && P->C.tx && P->lq_out >= 0 && P->lq_out < lq) lq = P->lq_out;   /* (the worse way) */
    printf("%s{\"kind\":\"%s\",\"up\":%s,\"lq\":%d,\"ms\":%d,\"bps\":%d,\"why\":\"%s\"}", i ? "," : "", DL_NAME[K[i].kind], up ? "true" : "false", up ? lq < 0 ? 100 : (int)lrintf(lq) : 0, (int)lrint(P->quick * 1000), (int)(P->C.rate * (double)P->slack), alone ? "one way only: turn on another link beside it" : K[i].why);
  }
  puts("]}"); fflush(stdout);
}
/* the whole of a file or of what comes until it ends (the ground: until an empty line) */
static int slurp(const char *path, char *b, int n) {
  FILE *f = path ? fopen(path, "r") : stdin; if (!f) return -1;
  int k = 0; while (k < n - 1 && fgets(b + k, n - k, f)) { if (!path && b[k] == '\n') break; k += (int)strlen(b + k); }
  b[k] = 0; if (path) fclose(f);
  return k;
}
static int newer(const char *path, struct stat *was) { struct stat s; if (stat(path, &s)) return 0; const int d = s.st_mtime != was->st_mtime || s.st_size != was->st_size || s.st_ino != was->st_ino; *was = s; return d; }

static void again(char **argv) { for (int i = 3; i < 256; i++) close(i); execv("/proc/self/exe", argv); execv(argv[0], argv); exit(1); }   /* from the start, with the new links */

int main(int argc, char **argv) {
  static lk_cfg C; static char text[2048]; char bad[160]; const char *path = 0, *lab_to = "127.0.0.1:14562", *cmd_to = "127.0.0.1:14560"; int port = 14570;
  role = argc > 1 && !strcmp(argv[1], "air") ? DL_AIR : DL_GROUND;
  if (argc < 2 || (strcmp(argv[1], "air") && strcmp(argv[1], "ground")) || (role == DL_AIR && argc < 3)) { fprintf(stderr, "usage: dfb_link air links.txt [--lab ADDRESS:PORT] [--commands ADDRESS:PORT] [--port 14570]\n       dfb_link ground   (the links on its input, then an empty line)\n"); return 2; }
  if (role == DL_AIR) path = argv[2];
  for (int i = role == DL_AIR ? 3 : 2; i < argc; i += 2) {
    if (i + 1 < argc && !strcmp(argv[i], "--lab")) lab_to = argv[i + 1]; else if (i + 1 < argc && !strcmp(argv[i], "--commands")) cmd_to = argv[i + 1]; else if (i + 1 < argc && !strcmp(argv[i], "--port")) port = atoi(argv[i + 1]);
    else { fprintf(stderr, "%s: what?\n", argv[i]); return 2; }
  }
  signal(SIGPIPE, SIG_IGN); struct stat seen; memset(&seen, 0, sizeof seen);
  if (path) {
    int said = 0; while (!newer(path, &seen)) { if (!said++) fprintf(stderr, "waiting for %s (LiftLab: turn a link on, then Send wiring)\n", path); sleep(2); }
  }
  if (slurp(path, text, sizeof text) < 0 || lk_parse(&C, text, bad, sizeof bad)) {
    fprintf(stderr, "links: %s\n", bad); if (!path) { printf("{\"error\":\"the links can't be read\"}\n"); return 1; }
    while (!newer(path, &seen)) sleep(2);
    again(argv);
  }
  dl_init(&D, role, C.bind, session()); D.take = take;
  lab = udp_local(); cmds = udp_local();
  if (role == DL_AIR) {
    if (address(lab_to, &lab_at) || address(cmd_to, &cmd_at)) { fprintf(stderr, "--lab and --commands: ADDRESS:PORT\n"); return 2; }
    have_lab = have_cmd = 1;
  } else { printf("{\"lab\":%d,\"commands\":%d}\n", port_of(lab), port_of(cmds)); fflush(stdout); fcntl(0, F_SETFL, O_NONBLOCK); }
  uint8_t key[8]; key_of(key);
  for (int i = 0; i < C.n; i++) {
    carrier *c = &K[nK++]; c->L = C.L[i]; c->kind = c->L.kind; c->fd = c->ce = -1; c->t_try = -1e9; if (c->kind == DL_ELRS) beat_hz = c->L.rate < 250 ? c->L.rate : 250;
    c->esp = c->kind == DL_ESPNOW || c->kind == DL_BLE || (c->kind == DL_NRF24 && !is_spi(c));
    char h[17]; for (int k = 0; k < 8; k++) snprintf(h + 2 * k, 3, "%02x", key[k]);
    if (c->esp) snprintf(c->cfg, sizeof c->cfg, c->kind == DL_ESPNOW ? "espnow %s %s channel=%d lr=%d" : c->kind == DL_BLE ? "ble %s %s" : "nrf24 %s %s kbps=%d", role == DL_GROUND ? "ground" : "air", h, c->kind == DL_NRF24 ? c->L.kbps : c->L.channel, c->L.lr);
    dl_path_cfg P = path_of(c); dl_path_set(&D, c->kind, &P); carrier_open(c, &C, port);
  }
  double t_tell = 0, t_file = 0; uint32_t peer = 0;
  for (;;) {
    struct pollfd p[DL_KINDS + 3]; int np = 0; p[np++] = (struct pollfd){ lab, POLLIN, 0 }; p[np++] = (struct pollfd){ cmds, POLLIN, 0 }; if (role == DL_GROUND) p[np++] = (struct pollfd){ 0, POLLIN, 0 };
    int fast = D.peer != 0; for (int i = 0; i < nK; i++) { const int fd = K[i].kind == DL_MQTT ? K[i].M.tx ? K[i].M.fd : -1 : is_spi(&K[i]) ? -1 : K[i].fd; if (fd >= 0) p[np++] = (struct pollfd){ fd, POLLIN, 0 }; if (is_spi(&K[i]) || (K[i].kind == DL_ELRS && role == DL_GROUND)) fast = 1; }
    poll(p, (nfds_t)np, fast ? 3 : 20);
    const double t = now(); local(t);
    for (int i = 0; i < nK; i++) carrier_poll(&K[i], &C, port, t);
    if (role == DL_AIR && D.peer != peer) {                    /* another page (or it connected again): another caller for dfb_pi too, which tells them apart by it (pi_rt.h, taking over) */
      if (D.peer) { close(lab); close(cmds); lab = udp_local(); cmds = udp_local(); knobs_n = 0; fprintf(stderr, "the ground is there\n"); } else fprintf(stderr, "the ground is gone\n");
      peer = D.peer;
    }
    if (role == DL_AIR && knobs_n && dl_alive(&D, t) && t - knobs_t >= 0.05) send_knobs(t);   /* (as the page does over Wi-Fi: twenty a second, changed or not; they stop when its heartbeats do) */
    dl_poll(&D, t);
    if (role == DL_GROUND) {
      char in[64]; const ssize_t n = read(0, in, sizeof in); if (!n || (n < 0 && errno != EAGAIN && errno != EINTR)) return 0;   /* (the bridge let go) */
      if (t - t_tell > 0.5) { t_tell = t; tell(t); }
    } else if (t - t_file > 2) { t_file = t; if (newer(path, &seen)) { fprintf(stderr, "new links\n"); again(argv); } }
  }
}
