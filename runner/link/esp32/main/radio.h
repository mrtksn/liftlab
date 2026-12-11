/* The radio firmware's parts. Packets go by whole, unread: the link program at each end signs and checks them
 * (../dlink.h), so nothing here holds its phrase; key is eight bytes both ends make of it, for telling this drone's
 * packets from another's. */
#ifndef RADIO_H
#define RADIO_H
#include <stdint.h>
#define RADIO_MTU 250
void radio_got(const uint8_t *p, int n, int rssi);        /* a packet came (any task) */
void radio_say(const char *fmt, ...);                     /* how the radio is, for the link's card ("": well) */
int radio_espnow_start(int channel, int lr, const uint8_t key[8]); int radio_espnow_send(const uint8_t *p, int n);
int radio_ble_start(int ground, const uint8_t key[8]); int radio_ble_send(const uint8_t *p, int n); void radio_ble_tick(void);
int radio_nrf24_start(int ground, int kbps, const uint8_t key[8]); int radio_nrf24_send(const uint8_t *p, int n); void radio_nrf24_tick(void);
#endif
