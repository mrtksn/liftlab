/* The nRF24L01(+) radio as a carrier of packets, the same on an ESP32 and a Pi (a board gives it an SPI transfer and
 * the CE pin: nrf24_hal): Enhanced ShockBurst, a 2-byte CRC, payloads of any length up to 32 bytes, payloads in the
 * acknowledgements, 3 retries.
 *
 * The ground's module transmits, every few ms, a packet or (with nothing to say) one byte; the radio waits for the
 * acknowledgement, which brings the drone's packet if it has one. The drone's only listens: it never transmits on its
 * own, so the two never talk at once. Eight channels, made from the phrase: the ground goes to the next when most of
 * what it sends is lost; the drone, hearing nothing, goes round them.
 *
 * Wiring: VCC 3.3 V (never 5 V) with a 10 µF capacitor or more across VCC and GND at the module (without it most of
 * these modules drop packets), GND, SCK, MOSI, MISO, CSN, CE; IRQ not used.
 *
 * No C library. */
#ifndef NRF24_H
#define NRF24_H
#include <stdint.h>
#define NRF24_MTU 32
#define NRF24_Q 6
#define NRF24_HOPS 8
typedef struct {
  int (*xfer)(void *ctx, const uint8_t *tx, uint8_t *rx, int n);   /* one SPI transaction, CSN low around it: 0, or −1 */
  void (*ce)(void *ctx, int level);
  void (*delay_us)(void *ctx, int us);
  void *ctx;
} nrf24_hal;
typedef struct {
  nrf24_hal H;
  int ground, kbps, hop, ch;      /* hop: which of the eight; ch: the channel the radio is on (−1: none yet) */
  uint8_t hops[NRF24_HOPS], addr[5];
  struct { uint8_t n, b[NRF24_MTU]; } q[NRF24_Q]; int qn;
  int busy; double t_busy, t_heard, t_hop, t_sent;
  int sent, gone;                 /* of the last packets: how many, how many unanswered */
} nrf24;
/* addr and the channels from eight bytes both ends make of the phrase. 0, or −1: no nRF24L01 answers (why in err). */
int nrf24_start(nrf24 *N, const nrf24_hal *H, const uint8_t key[8], int ground, int kbps, char *err, int en);
/* A packet to send: 1 taken, 0 full. */
int nrf24_put(nrf24 *N, const uint8_t *p, int n);
/* Every 1–4 ms: moves packets; those that came go to got. */
void nrf24_poll(nrf24 *N, double t, void (*got)(void *ctx, const uint8_t *p, int n), void *ctx);
#endif
