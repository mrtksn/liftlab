/* LiftLab's radio firmware: an ESP32 on a USB port that moves the link program's packets (../../dfb_link.c) over
 * ESP-NOW, Bluetooth LE or an nRF24L01. The program tells it which, so one firmware serves both ends and every kind.
 *
 * On the cable (pframe.h), the first byte says what each frame is:
 *   to the ESP32     'C' TEXT      the settings: "espnow|ble|nrf24 ground|air KEY channel=.. lr=.. kbps=.." (KEY: 16 hex
 *                                  digits both ends make of the phrase). Said every second or two; other settings than
 *                                  before start it again
 *                    'T' PACKET    to the other end
 *   from the ESP32   'K' TEXT      these settings work
 *                    'R' RSSI PACKET   from the other end
 *                    'S' TEXT      what's wrong ("": nothing)
 * On the USB-serial chip's UART (921600 baud, or 115200: it finds out) and the S3's and C3's own USB port. "version", as
 * the installer asks it, is answered with a line: firmware COMMIT CHIP radio. */
#include "radio.h"
#include "pframe.h"
#include "driver/uart.h"
#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "sdkconfig.h"
#include "soc/soc_caps.h"
#if SOC_USB_SERIAL_JTAG_SUPPORTED
#include "driver/usb_serial_jtag.h"
#endif
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct { uint8_t n; int8_t rssi; uint8_t p[RADIO_MTU]; } pkt;
static QueueHandle_t rxq; static int usb;                  /* usb: the program is on the chip's own USB port */
static char cfg[96], said[100]; static volatile int say_it; static int kind, works;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

void radio_got(const uint8_t *p, int n, int rssi) {
  if (n < 1 || n > RADIO_MTU) return;
  pkt r; r.n = (uint8_t)n; r.rssi = (int8_t)rssi; memcpy(r.p, p, (size_t)n); xQueueSend(rxq, &r, 0);
}
void radio_say(const char *fmt, ...) {
  char s[sizeof said]; va_list a; va_start(a, fmt); vsnprintf(s, sizeof s, fmt, a); va_end(a);
  portENTER_CRITICAL(&mux); memcpy(said, s, sizeof said); say_it = 1; portEXIT_CRITICAL(&mux);
}
static void out(const uint8_t *b, int n) {
#if SOC_USB_SERIAL_JTAG_SUPPORTED
  if (usb) { usb_serial_jtag_write_bytes(b, (size_t)n, pdMS_TO_TICKS(5)); return; }
#endif
  uart_write_bytes(UART_NUM_0, b, (size_t)n);
}
static void frame(int what, const uint8_t *p, int n) {
  uint8_t b[PFRAME_MAX], w[PFRAME_WIRE(PFRAME_MAX)]; if (n + 1 > PFRAME_MAX) return;
  b[0] = (uint8_t)what; if (n) memcpy(b + 1, p, (size_t)n);
  out(w, pframe_encode(b, n + 1, w, sizeof w));
}
static void set_up(const uint8_t *p, int n) {
  char s[sizeof cfg]; if (n < 1 || n >= (int)sizeof s) return;
  memcpy(s, p, (size_t)n); s[n] = 0;
  if (cfg[0] && strcmp(cfg, s)) esp_restart();              /* (a radio is set up once: started again, it is told again) */
  if (cfg[0]) { if (works) frame('K', (uint8_t *)cfg, n); say_it = 1; return; }
  strcpy(cfg, s);
  char k[8], end[8], hex[17], *rest = strstr(s, " channel="); int channel = 1, lr = 0, kbps = 1000; uint8_t key[8]; unsigned v;
  if (sscanf(s, "%7s %7s %16[0-9a-f]", k, end, hex) != 3 || strlen(hex) != 16) { radio_say("settings it doesn't know: the same LiftLab version at both"); return; }
  for (int i = 0; i < 8; i++) { sscanf(hex + 2 * i, "%2x", &v); key[i] = (uint8_t)v; }
  if (rest) sscanf(rest, " channel=%d lr=%d", &channel, &lr);
  if ((rest = strstr(s, " kbps="))) kbps = atoi(rest + 6);
  const int ground = !strcmp(end, "ground"); kind = !strcmp(k, "espnow") ? 1 : !strcmp(k, "ble") ? 2 : !strcmp(k, "nrf24") ? 3 : 0;
  works = kind && !(kind == 1 ? radio_espnow_start(channel, lr, key) : kind == 2 ? radio_ble_start(ground, key) : radio_nrf24_start(ground, kbps, key));
  if (works) frame('K', (uint8_t *)cfg, n); else if (!kind) radio_say("a radio it doesn't know: the same LiftLab version at both");
}
/* what comes on a port. 1: a whole frame, or the installer's question */
static int feed(pframe_rx *R, int port, uint8_t b) {
  static const char ask[] = "version"; static int hit[2];
  hit[port] = b == ask[hit[port]] ? hit[port] + 1 : b == ask[0];
  if (hit[port] == 7) { char s[96]; hit[port] = 0; usb = port; out((uint8_t *)s, snprintf(s, sizeof s, "\nfirmware %s %s radio\n", esp_app_get_description()->version, CONFIG_IDF_TARGET)); return 1; }
  uint8_t p[PFRAME_MAX]; const int n = pframe_feed(R, b, p, sizeof p); if (n < 2) return 0;
  if (p[0] == 'C') { usb = port; set_up(p + 1, n - 1); return 1; }
  if (p[0] == 'T' && works) { (kind == 1 ? radio_espnow_send : kind == 2 ? radio_ble_send : radio_nrf24_send)(p + 1, n - 1); return 1; }
  return 0;
}
void app_main(void) {
  printf("\nfirmware %s %s radio\n", esp_app_get_description()->version, CONFIG_IDF_TARGET); fflush(stdout); vTaskDelay(pdMS_TO_TICKS(50));
  esp_log_level_set("*", ESP_LOG_NONE);                     /* (the port is the link's from here) */
  if (nvs_flash_init() != ESP_OK) { nvs_flash_erase(); nvs_flash_init(); }
  rxq = xQueueCreate(24, sizeof(pkt));
  uart_driver_install(UART_NUM_0, 4096, 4096, 0, NULL, 0);
#if SOC_USB_SERIAL_JTAG_SUPPORTED
  usb_serial_jtag_driver_config_t uc = { .tx_buffer_size = 4096, .rx_buffer_size = 4096 }; usb_serial_jtag_driver_install(&uc);
#endif
  static pframe_rx R[2]; pframe_rx_init(&R[0]); pframe_rx_init(&R[1]);
  static uint8_t b[256]; int fast = 0, junk = 0; int64_t t_good = 0, t_tick = 0;
  for (;;) {
    int n = uart_read_bytes(UART_NUM_0, b, sizeof b, 0), busy = n > 0; const int64_t t = esp_timer_get_time();
    for (int i = 0; i < n; i++) if (feed(&R[0], 0, b[i])) { junk = 0; t_good = t; } else junk++;
    if (junk > 4 && t - t_good > 1000000) { fast = !fast; uart_set_baudrate(UART_NUM_0, fast ? 921600 : 115200); pframe_rx_init(&R[0]); junk = 0; }   /* (nothing it knows: the other speed) */
#if SOC_USB_SERIAL_JTAG_SUPPORTED
    n = usb_serial_jtag_read_bytes(b, sizeof b, 0); if (n > 0) busy = 1;
    for (int i = 0; i < n; i++) feed(&R[1], 1, b[i]);
#endif
    pkt r; uint8_t f[RADIO_MTU + 1];
    for (int k = 0; k < 8 && xQueueReceive(rxq, &r, 0) == pdTRUE; k++) { f[0] = (uint8_t)r.rssi; memcpy(f + 1, r.p, r.n); frame('R', f, r.n + 1); busy = 1; }
    if (say_it && cfg[0]) { char s[sizeof said]; portENTER_CRITICAL(&mux); memcpy(s, said, sizeof s); say_it = 0; portEXIT_CRITICAL(&mux); frame('S', (uint8_t *)s, (int)strlen(s)); }
    if (kind == 3) radio_nrf24_tick();
    if (kind == 2 && t - t_tick > 500000) { t_tick = t; radio_ble_tick(); }
    if (!busy) vTaskDelay(1);
  }
}
