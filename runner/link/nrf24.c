/* The nRF24L01(+) radio and its packets: see nrf24.h. Register numbers and bits from Nordic's
 * nRF24L01+ product specification v1.0. */
#include "nrf24.h"

enum { R_CONFIG = 0x00, R_EN_AA = 0x01, R_EN_RXADDR = 0x02, R_SETUP_AW = 0x03, R_SETUP_RETR = 0x04, R_RF_CH = 0x05,
  R_RF_SETUP = 0x06, R_STATUS = 0x07, R_OBSERVE_TX = 0x08, R_RX_ADDR_P0 = 0x0A, R_TX_ADDR = 0x10, R_FIFO_STATUS = 0x17,
  R_DYNPD = 0x1C, R_FEATURE = 0x1D };
enum { C_R_REGISTER = 0x00, C_W_REGISTER = 0x20, C_R_RX_PAYLOAD = 0x61, C_W_TX_PAYLOAD = 0xA0, C_FLUSH_TX = 0xE1,
  C_FLUSH_RX = 0xE2, C_R_RX_PL_WID = 0x60, C_W_ACK_PAYLOAD = 0xA8, C_ACTIVATE = 0x50, C_NOP = 0xFF };
enum { S_RX_DR = 0x40, S_TX_DS = 0x20, S_MAX_RT = 0x10, F_RX_EMPTY = 0x01, F_TX_EMPTY = 0x10 };
#define CONFIG_BASE 0x0C          /* EN_CRC, CRCO: a 2-byte CRC; the interrupts left on (IRQ unused) */

static uint8_t cmd(const nrf24_hal *H, uint8_t c, const uint8_t *in, uint8_t *out, int n) {
  uint8_t tx[1 + NRF24_MTU], rx[1 + NRF24_MTU];
  tx[0] = c; for (int i = 0; i < n; i++) tx[1 + i] = in ? in[i] : C_NOP;
  if (H->xfer(H->ctx, tx, rx, 1 + n)) return 0xFF;
  if (out) for (int i = 0; i < n; i++) out[i] = rx[1 + i];
  return rx[0];                                          /* (the STATUS register, which comes first in every reply) */
}
static uint8_t rreg(const nrf24_hal *H, uint8_t r) { uint8_t v = 0; cmd(H, C_R_REGISTER | r, 0, &v, 1); return v; }
static void wreg(const nrf24_hal *H, uint8_t r, uint8_t v) { cmd(H, C_W_REGISTER | r, &v, 0, 1); }
static uint8_t status(const nrf24_hal *H) { return cmd(H, C_NOP, 0, 0, 0); }

static int present(const nrf24_hal *H) {
  wreg(H, R_SETUP_AW, 0x01); uint8_t a = rreg(H, R_SETUP_AW);
  wreg(H, R_SETUP_AW, 0x03); uint8_t b = rreg(H, R_SETUP_AW);
  return a == 0x01 && b == 0x03;                         /* (nothing there reads 0x00 or 0xFF) */
}
static void tune(nrf24 *N) {
  int ch = N->hops[N->hop]; if (ch == N->ch) return;
  if (!N->ground) N->H.ce(N->H.ctx, 0);
  wreg(&N->H, R_RF_CH, (uint8_t)ch); N->ch = ch;
  if (!N->ground) N->H.ce(N->H.ctx, 1);
}
int nrf24_start(nrf24 *N, const nrf24_hal *H, const uint8_t key[8], int ground, int kbps, char *err, int en) {
  uint8_t *z = (uint8_t *)N; for (unsigned i = 0; i < sizeof *N; i++) z[i] = 0;
  N->H = *H; N->ground = ground; N->kbps = kbps; N->ch = -1; N->t_heard = N->t_hop = N->t_sent = -1e9;
  uint64_t x = 0; for (int i = 0; i < 8; i++) x = x << 8 | key[i];
  if (!x) x = 1;
  for (int i = 0; i < 5; i++) { uint8_t b = key[i]; if (b == 0x00 || b == 0xFF || b == 0x55 || b == 0xAA) b ^= 0x3C; N->addr[i] = b; }   /* (not like the preamble or a level line) */
  for (int n = 0, k = 0; n < NRF24_HOPS; k++) {           /* channels 2 to 80 (2402–2480 MHz), apart from each other */
    x ^= x << 13; x ^= x >> 7; x ^= x << 17; int c = 2 + (int)(x % 79), ok = 1;
    for (int i = 0; i < n; i++) { int d = c - N->hops[i]; if (d < 0) d = -d; if (d < 5 && k < 900) ok = 0; }
    if (ok) N->hops[n++] = (uint8_t)c;
  }
  H->ce(H->ctx, 0); H->delay_us(H->ctx, 5000);
  wreg(H, R_CONFIG, CONFIG_BASE);                         /* powered down while it's set up */
  if (!present(H)) {
    const char *why = "no nRF24L01 answers: check VCC (3.3 V), GND, SCK, MOSI, MISO and CSN";
    int k = 0; if (en > 0) { while (why[k] && k < en - 1) { err[k] = why[k]; k++; } err[k] = 0; } return -1;
  }
  uint8_t act = 0x73; cmd(H, C_ACTIVATE, &act, 0, 1);    /* (the older nRF24L01 wants this before FEATURE; the + ignores it) */
  wreg(H, R_EN_AA, 0x01); wreg(H, R_EN_RXADDR, 0x01); wreg(H, R_SETUP_AW, 0x03);
  wreg(H, R_SETUP_RETR, (uint8_t)((kbps == 250 ? 5 : 1) << 4 | 3));   /* 3 retries, each after long enough for a 32-byte acknowledgement */
  wreg(H, R_RF_SETUP, (uint8_t)((kbps == 250 ? 0x20 : kbps == 2000 ? 0x08 : 0x00) | 0x06));   /* the rate; 0 dBm out */
  cmd(H, C_W_REGISTER | R_RX_ADDR_P0, N->addr, 0, 5); cmd(H, C_W_REGISTER | R_TX_ADDR, N->addr, 0, 5);
  wreg(H, R_FEATURE, 0x06); wreg(H, R_DYNPD, 0x01);      /* payloads of any length, and with the acknowledgements */
  cmd(H, C_FLUSH_TX, 0, 0, 0); cmd(H, C_FLUSH_RX, 0, 0, 0); wreg(H, R_STATUS, S_RX_DR | S_TX_DS | S_MAX_RT);
  wreg(H, R_CONFIG, (uint8_t)(CONFIG_BASE | 0x02 | (ground ? 0 : 0x01)));
  H->delay_us(H->ctx, 5000);                             /* (1.5 ms to standby, and a margin) */
  tune(N); return 0;
}
int nrf24_put(nrf24 *N, const uint8_t *p, int n) {
  if (N->qn == NRF24_Q || n < 2 || n > NRF24_MTU) return 0;
  for (int i = 0; i < n; i++) N->q[N->qn].b[i] = p[i];
  N->q[N->qn++].n = (uint8_t)n; return 1;
}
static void drop(nrf24 *N) { for (int i = 1; i < N->qn; i++) N->q[i - 1] = N->q[i]; if (N->qn) N->qn--; }
/* a packet the radio has: its width, then the bytes (a width over 32 is a corrupt one: the FIFO flushed) */
static int take(nrf24 *N, uint8_t *p) {
  uint8_t w = 0; cmd(&N->H, C_R_RX_PL_WID, 0, &w, 1);
  if (w < 1 || w > NRF24_MTU) { cmd(&N->H, C_FLUSH_RX, 0, 0, 0); return 0; }
  cmd(&N->H, C_R_RX_PAYLOAD, 0, p, w); return w;
}
void nrf24_poll(nrf24 *N, double t, void (*got)(void *ctx, const uint8_t *p, int n), void *ctx) {
  const nrf24_hal *H = &N->H; uint8_t p[NRF24_MTU];
  if (N->ground) {
    if (N->busy) {
      uint8_t s = status(H);
      if (s & S_TX_DS) {                                  /* acknowledged: the drone's packet with it, if it had one */
        int n = s & S_RX_DR ? take(N, p) : 0;
        wreg(H, R_STATUS, S_RX_DR | S_TX_DS | S_MAX_RT); N->busy = 0; N->t_heard = t; if (n > 1) got(ctx, p, n);
      } else if (s & S_MAX_RT || t - N->t_busy > 0.02) {  /* four tries, no acknowledgement (or no word from the radio: start it again) */
        cmd(H, C_FLUSH_TX, 0, 0, 0); wreg(H, R_STATUS, S_RX_DR | S_TX_DS | S_MAX_RT); N->busy = 0; N->gone++;
      }
      if (N->busy) return;
      if (++N->sent >= 200) {                             /* most of it lost, for half a second or more: the next channel (the drone looks for us) */
        if (N->gone > 120 && t - N->t_hop > (t - N->t_heard > 1 ? 2 : 0.5)) { N->hop = (N->hop + 1) % NRF24_HOPS; N->t_hop = t; tune(N); }
        N->sent = N->gone = 0;
      }
    }
    if (!N->qn && t - N->t_sent < 0.004) return;
    static const uint8_t idle = 0;
    if (N->qn) { cmd(H, C_W_TX_PAYLOAD, N->q[0].b, 0, N->q[0].n); drop(N); } else cmd(H, C_W_TX_PAYLOAD, &idle, 0, 1);
    H->ce(H->ctx, 1); H->delay_us(H->ctx, 15); H->ce(H->ctx, 0);   /* (a pulse of 10 µs or more sends it) */
    N->busy = 1; N->t_busy = N->t_sent = t; return;
  }
  uint8_t s = status(H);
  if (s & S_RX_DR) {
    wreg(H, R_STATUS, S_RX_DR); N->t_heard = t;
    for (int k = 0; k < 3 && !(rreg(H, R_FIFO_STATUS) & F_RX_EMPTY); k++) { int n = take(N, p); if (n > 1) got(ctx, p, n); }
  }
  if (s & (S_TX_DS | S_MAX_RT)) wreg(H, R_STATUS, S_TX_DS | S_MAX_RT);
  if (N->qn && rreg(H, R_FIFO_STATUS) & F_TX_EMPTY) { cmd(H, C_W_ACK_PAYLOAD, N->q[0].b, 0, N->q[0].n); drop(N); }   /* (with the next acknowledgement) */
  if (t - N->t_heard > 0.25 && t - N->t_hop > 0.2) { N->hop = (N->hop + 1) % NRF24_HOPS; N->t_hop = t; tune(N); }
}
