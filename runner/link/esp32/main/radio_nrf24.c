/* An nRF24L01 on the ESP32's SPI: see radio.h; the radio itself in ../../nrf24.c. Its pins, a chip:
 *            SCK  MOSI  MISO  CSN  CE
 *   ESP32     18    23    19    5   4
 *   ESP32-S3  12    11    13   10   9
 *   ESP32-C3   4     6     5    7   3
 * (js/link.js LINK_KINDS.nrf24 says them too.) */
#include "radio.h"
#include "nrf24.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include <string.h>
#if CONFIG_IDF_TARGET_ESP32S3
enum { SCK = 12, MOSI = 11, MISO = 13, CSN = 10, CE = 9 };
#elif CONFIG_IDF_TARGET_ESP32C3
enum { SCK = 4, MOSI = 6, MISO = 5, CSN = 7, CE = 3 };
#else
enum { SCK = 18, MOSI = 23, MISO = 19, CSN = 5, CE = 4 };
#endif
static nrf24 N; static spi_device_handle_t dev; static int on;
static int xfer(void *c, const uint8_t *tx, uint8_t *rx, int n) { (void)c; spi_transaction_t t; memset(&t, 0, sizeof t); t.length = (size_t)n * 8; t.tx_buffer = tx; t.rx_buffer = rx; return spi_device_polling_transmit(dev, &t) == ESP_OK ? 0 : -1; }
static void ce(void *c, int v) { (void)c; gpio_set_level(CE, (uint32_t)v); }
static void wait_us(void *c, int us) { (void)c; if (us >= 2000) vTaskDelay(pdMS_TO_TICKS((us + 999) / 1000)); else esp_rom_delay_us((uint32_t)us); }
static void got(void *c, const uint8_t *p, int n) { (void)c; radio_got(p, n, 0); }
int radio_nrf24_start(int ground, int kbps, const uint8_t key[8]) {
  spi_bus_config_t b = { .sclk_io_num = SCK, .mosi_io_num = MOSI, .miso_io_num = MISO, .quadwp_io_num = -1, .quadhd_io_num = -1, .max_transfer_sz = 64 };
  spi_device_interface_config_t d = { .clock_speed_hz = 8 * 1000 * 1000, .mode = 0, .spics_io_num = CSN, .queue_size = 1 };
  esp_err_t e = spi_bus_initialize(SPI2_HOST, &b, SPI_DMA_DISABLED); if (e == ESP_OK) e = spi_bus_add_device(SPI2_HOST, &d, &dev);
  if (e != ESP_OK) { radio_say("SPI didn't start: %s", esp_err_to_name(e)); return -1; }
  gpio_reset_pin(CE); gpio_set_direction(CE, GPIO_MODE_OUTPUT);
  const nrf24_hal H = { xfer, ce, wait_us, 0 }; char err[100];
  if (nrf24_start(&N, &H, key, ground, kbps, err, sizeof err)) { radio_say("%s", err); return -1; }
  on = 1; return 0;
}
int radio_nrf24_send(const uint8_t *p, int n) { return nrf24_put(&N, p, n) ? 0 : -1; }
void radio_nrf24_tick(void) { if (on) nrf24_poll(&N, esp_timer_get_time() * 1e-6, got, 0); }
