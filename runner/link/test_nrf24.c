/* The nRF24L01 driver (nrf24.c) against two emulated modules: their registers, FIFOs and Enhanced ShockBurst (a packet,
 * its acknowledgement with the payload loaded for it, up to 3 retries; the channel, address and data rate both ends must
 * share), with the air losing a share of the packets and of the acknowledgements, and some channels noisy. The driver
 * runs as on a board: polled every 2 ms. */
#include "nrf24.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails = 0;
#define CHECK(c, ...) do { if (c) printf("  ok   "); else { printf("  FAIL "); fails++; } printf(__VA_ARGS__); printf("\n"); } while (0)
static uint32_t seed = 123456789u;
static double rnd(void) { seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5; return seed / 4294967296.0; }

/* ── an emulated nRF24L01+ ── */
typedef struct { uint8_t b[32]; int n; } slot;
typedef struct chip chip;
struct chip {
  uint8_t reg[32], rx_addr[5], tx_addr[5];
  slot rx[3]; int rx_n; slot tx[3]; int tx_n;
  int ce, present, pid_last, pid; chip *other;
  uint32_t sent, hops, writes;
};
static double loss_pkt, loss_ack; static int cut, noisy;         /* noisy: the channel nothing gets through on */
static void push(slot *q, int *n, const uint8_t *b, int len) { if (*n < 3) { memcpy(q[*n].b, b, (size_t)len); q[*n].n = len; (*n)++; } }
static void pop(slot *q, int *n) { for (int i = 1; i < *n; i++) q[i - 1] = q[i]; if (*n) (*n)--; }
static uint8_t fifo_status(chip *c) { return (uint8_t)((c->rx_n == 0 ? 0x01 : 0) | (c->rx_n == 3 ? 0x02 : 0) | (c->tx_n == 0 ? 0x10 : 0) | (c->tx_n == 3 ? 0x20 : 0)); }
static uint8_t chip_status(chip *c) { return (uint8_t)((c->reg[7] & 0x70) | (c->rx_n ? 0 : 0x0E) | (c->tx_n == 3 ? 1 : 0)); }
static int listening(chip *c) { return (c->reg[0] & 0x03) == 0x03 && c->ce; }
static int same_link(chip *a, chip *b) { return a->reg[5] == b->reg[5] && (a->reg[6] & 0x28) == (b->reg[6] & 0x28) && !memcmp(a->tx_addr, b->rx_addr, 5); }
/* the PTX sends its FIFO's head: the PRX takes it (a new PID) and acknowledges with its loaded payload; up to ARC retries */
static void transmit(chip *p) {
  chip *r = p->other; if (!p->tx_n) return;
  int arc = p->reg[4] & 15; p->pid = (p->pid + 1) & 3; p->sent++;
  for (int a = 0; a <= arc; a++) {
    if (cut || p->reg[5] == noisy || rnd() < loss_pkt || !r || !r->present || !listening(r) || !same_link(p, r)) continue;
    if (r->pid_last != p->pid) { r->pid_last = p->pid; if (r->rx_n < 3) { push(r->rx, &r->rx_n, p->tx[0].b, p->tx[0].n); r->reg[7] |= 0x40; } }
    if (rnd() < loss_ack) { if (r->tx_n) { pop(r->tx, &r->tx_n); r->reg[7] |= 0x20; } continue; }   /* (its payload went with the lost acknowledgement) */
    if (r->tx_n) { push(p->rx, &p->rx_n, r->tx[0].b, r->tx[0].n); p->reg[7] |= 0x40; pop(r->tx, &r->tx_n); r->reg[7] |= 0x20; }
    pop(p->tx, &p->tx_n); p->reg[7] |= 0x20; return;
  }
  p->reg[7] |= 0x10;                                       /* MAX_RT: the payload stays until flushed */
}
static int chip_xfer(void *ctx, const uint8_t *tx, uint8_t *rx, int n) {
  chip *c = ctx; if (!c->present) { memset(rx, 0, (size_t)n); return 0; }
  uint8_t op = tx[0]; rx[0] = chip_status(c);
  if (op == 0xFF || op == 0x50) return 0;
  if ((op & 0xE0) == 0x00) {                               /* R_REGISTER */
    int r = op & 31;
    for (int i = 1; i < n; i++) rx[i] = r == 0x0A ? c->rx_addr[i - 1] : r == 0x10 ? c->tx_addr[i - 1] : r == 0x17 ? fifo_status(c) : r == 7 ? chip_status(c) : c->reg[r];
  } else if ((op & 0xE0) == 0x20) {                        /* W_REGISTER */
    int r = op & 31; c->writes++;
    if (r == 0x0A) memcpy(c->rx_addr, tx + 1, 5); else if (r == 0x10) memcpy(c->tx_addr, tx + 1, 5);
    else if (r == 7) c->reg[7] &= (uint8_t)~(tx[1] & 0x70);
    else { if (r == 5 && c->reg[5] != tx[1]) c->hops++; c->reg[r] = tx[1]; }
  } else if (op == 0x60) rx[1] = (uint8_t)(c->rx_n ? c->rx[0].n : 0);
  else if (op == 0x61) { for (int i = 1; i < n; i++) rx[i] = c->rx_n ? c->rx[0].b[i - 1] : 0; pop(c->rx, &c->rx_n); }
  else if (op == 0xA0 || op == 0xA8) push(c->tx, &c->tx_n, tx + 1, n - 1);
  else if (op == 0xE1) c->tx_n = 0;
  else if (op == 0xE2) c->rx_n = 0;
  return 0;
}
static void chip_ce(void *ctx, int v) { chip *c = ctx; int was = c->ce; c->ce = v; if (v && !was && !(c->reg[0] & 1) && (c->reg[0] & 2)) transmit(c); }
static void chip_delay(void *ctx, int us) { (void)ctx; (void)us; }

/* ── the two ends ── */
static chip cg, cd; static nrf24 G, D; static double T; static int up, down, upn, downn, bad;
static void got_d(void *c, const uint8_t *p, int n) { (void)c; int k; memcpy(&k, p, 4); if (n != 5 + k % 28 || p[n - 1] != (uint8_t)(n ^ k)) bad++; up++; }
static void got_g(void *c, const uint8_t *p, int n) { (void)c; int k; memcpy(&k, p, 4); if (n != 5 + k % 28 || p[n - 1] != (uint8_t)(n ^ k)) bad++; down++; }
static int make(uint8_t *p, int k) { const int n = 5 + k % 28; memset(p, k, 32); memcpy(p, &k, 4); p[n - 1] = (uint8_t)(n ^ k); return n; }
static int start(int kbps, uint8_t other) {
  memset(&cg, 0, sizeof cg); memset(&cd, 0, sizeof cd); T = 0; up = down = upn = downn = bad = 0; noisy = -1; cut = 0;
  cg.present = cd.present = 1; cg.other = &cd; cd.other = &cg; cd.pid_last = -1;
  nrf24_hal hg = { chip_xfer, chip_ce, chip_delay, &cg }, hd = { chip_xfer, chip_ce, chip_delay, &cd }; char e[120];
  uint8_t a[8] = { 9, 8, 7, 6, 5, 4, 3, 2 }, b[8] = { 9, 8, 7, 6, 5, 4, 3, 2 }; b[0] ^= other;
  return nrf24_start(&G, &hg, a, 1, kbps, e, sizeof e) | nrf24_start(&D, &hd, b, 0, kbps, e, sizeof e);
}
static void run(double secs) {
  uint8_t p[32]; for (double end = T + secs; T < end; T += 0.002) {
    if (nrf24_put(&G, p, make(p, upn))) upn++;
    if (nrf24_put(&D, p, make(p, downn))) downn++;
    nrf24_poll(&G, T, got_g, 0); nrf24_poll(&D, T + 0.0005, got_d, 0);
  }
}

int main(void) {
  for (int r = 0; r < 3; r++) {
    int kbps = (int[]){ 250, 1000, 2000 }[r], e = start(kbps, 0); uint8_t rf = (uint8_t)((kbps == 250 ? 0x20 : kbps == 2000 ? 0x08 : 0) | 6);
    CHECK(!e && cg.reg[6] == rf && cd.reg[6] == rf && (cg.reg[4] & 15) == 3 && (cg.reg[4] >> 4) == (kbps == 250 ? 5 : 1) && cg.reg[0x1D] == 6 && cg.reg[0x1C] == 1 && (cg.reg[0] & 3) == 2 && (cd.reg[0] & 3) == 3 && cd.ce && !cg.ce && !memcmp(cg.tx_addr, cd.rx_addr, 5) && !memcmp(cg.rx_addr, cg.tx_addr, 5), "%4d kbit/s: set up, the ground to transmit, the drone to listen", kbps);
  }
  { memset(&cg, 0, sizeof cg); nrf24_hal h = { chip_xfer, chip_ce, chip_delay, &cg }; uint8_t k[8] = { 1 }; char err[120] = ""; CHECK(nrf24_start(&G, &h, k, 1, 1000, err, sizeof err) == -1 && strstr(err, "no nRF24L01"), "no module: said (%s)", err); }
  { int ok = 1; for (int i = 0; i < NRF24_HOPS; i++) for (int j = 0; j < i; j++) if (abs(G.hops[i] - G.hops[j]) < 5) ok = 0; start(1000, 0); for (int i = 0; i < NRF24_HOPS; i++) { for (int j = 0; j < i; j++) if (abs(G.hops[i] - G.hops[j]) < 5) ok = 0; if (G.hops[i] < 2 || G.hops[i] > 80 || G.hops[i] != D.hops[i]) ok = 0; } CHECK(ok, "eight channels, apart, the same at both ends"); }
  run(3); CHECK(up > 600 && down > 600 && upn - up <= NRF24_Q + 1 && downn - down <= NRF24_Q + 3 && !bad, "clean: %d of %d up, %d of %d down, whole", up, upn, down, downn);
  loss_pkt = loss_ack = 0.15; start(250, 0); run(5); CHECK(up > upn * 0.97 && down > downn * 0.8 && !bad, "15%% lost: %d of %d up, %d of %d down", up, upn, down, downn); loss_pkt = loss_ack = 0;
  start(1000, 0); run(1); noisy = G.hops[G.hop]; run(4); { const int u = up, d = down; run(1); CHECK(G.hops[G.hop] != noisy && up - u > 150 && down - d > 150, "a channel gone: they move to another (%d up, %d down in a second)", up - u, down - d); }
  cut = 1; run(5); cut = 0; run(3); { const int u = up; run(1); CHECK(up - u > 150, "out of reach for 5 s: they find each other again (%d in a second)", up - u); }
  start(1000, 0x55); run(3); CHECK(!up && !down, "another phrase: nothing gets through");
  printf(fails ? "%d FAILED\n" : "all passed\n", fails); return fails != 0;
}
