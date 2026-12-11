/* ESP-NOW: see radio.h. Four bytes of the key before each packet say whose it is. */
#include "radio.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include <string.h>
#define MARK 4
static uint8_t mark[MARK];
static const uint8_t bcast[ESP_NOW_ETH_ALEN] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
/* Where ours go: to everyone until the other end is known, then to it alone. A broadcast frame goes once, unanswered;
 * one sent to an address is acknowledged, and tried again by the radio when it isn't, which is most of what a weak link
 * loses. The other end: who sent the last packet with our mark. */
static uint8_t peer[ESP_NOW_ETH_ALEN], heard[ESP_NOW_ETH_ALEN]; static int have; static volatile int new_one;

static void on_recv(const esp_now_recv_info_t *info, const uint8_t *data, int n) {      /* (the Wi-Fi task) */
  if (n <= MARK || n > RADIO_MTU || memcmp(data, mark, MARK)) return;
  if (!new_one && (!have || memcmp(info->src_addr, peer, sizeof peer))) { memcpy(heard, info->src_addr, sizeof heard); new_one = 1; }
  radio_got(data + MARK, n - MARK, info->rx_ctrl ? info->rx_ctrl->rssi : 0);
}
static void turn_to(void) {
  esp_now_peer_info_t p; memset(&p, 0, sizeof p); memcpy(p.peer_addr, heard, sizeof heard); p.ifidx = WIFI_IF_STA;       /* (channel 0: the one we're on) */
  if (have) esp_now_del_peer(peer);
  have = esp_now_add_peer(&p) == ESP_OK; memcpy(peer, heard, sizeof peer); new_one = 0;
}
int radio_espnow_send(const uint8_t *p, int n) {
  if (n > RADIO_MTU - MARK) return -1;
  if (new_one) turn_to();
  uint8_t b[RADIO_MTU]; memcpy(b, mark, MARK); memcpy(b + MARK, p, (size_t)n);
  return esp_now_send(have ? peer : bcast, b, (size_t)n + MARK) == ESP_OK ? 0 : -1;
}
int radio_espnow_start(int channel, int lr, const uint8_t key[8]) {
  memcpy(mark, key, MARK); esp_log_level_set("wifi", ESP_LOG_NONE);
  wifi_init_config_t ic = WIFI_INIT_CONFIG_DEFAULT(); esp_err_t e = esp_netif_init();
  if (e == ESP_OK) e = esp_event_loop_create_default();
  if (e == ESP_OK) e = esp_wifi_init(&ic);
  if (e == ESP_OK) e = esp_wifi_set_storage(WIFI_STORAGE_RAM);
  if (e == ESP_OK) e = esp_wifi_set_mode(WIFI_MODE_STA);
  if (e == ESP_OK) e = esp_wifi_start();
  if (e == ESP_OK) e = esp_wifi_set_ps(WIFI_PS_NONE);
  if (e == ESP_OK) e = esp_wifi_set_channel((uint8_t)channel, WIFI_SECOND_CHAN_NONE);
  if (e == ESP_OK && lr) e = esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_LR);
  if (e == ESP_OK) e = esp_now_init();
  if (e == ESP_OK) e = esp_now_register_recv_cb(on_recv);
  if (e == ESP_OK) { esp_now_peer_info_t p; memset(&p, 0, sizeof p); memcpy(p.peer_addr, bcast, sizeof bcast); p.ifidx = WIFI_IF_STA; e = esp_now_add_peer(&p); }
  if (e != ESP_OK) { radio_say("ESP-NOW didn't start: %s", esp_err_to_name(e)); return -1; }
  return 0;
}
