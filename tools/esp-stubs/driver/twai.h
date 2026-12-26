#ifndef TEST_TWAI_H
#define TEST_TWAI_H
#include <stdint.h>
#include "esp_err.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
typedef enum { TWAI_MODE_NORMAL, TWAI_MODE_NO_ACK, TWAI_MODE_LISTEN_ONLY } twai_mode_t;
typedef enum { TWAI_STATE_STOPPED, TWAI_STATE_RUNNING, TWAI_STATE_BUS_OFF, TWAI_STATE_RECOVERING } twai_state_t;
#define TWAI_ALERT_TX_SUCCESS 0x2
#define TWAI_ALERT_TX_FAILED 0x400
#define TWAI_ALERT_BUS_OFF 0x1000
typedef struct { twai_mode_t mode; gpio_num_t tx_io, rx_io; uint32_t tx_queue_len, rx_queue_len, alerts_enabled; } twai_general_config_t;
typedef struct { uint32_t quanta_resolution_hz; } twai_timing_config_t;
typedef struct { uint32_t acceptance_code, acceptance_mask; int single_filter; } twai_filter_config_t;
typedef struct { struct { uint32_t extd: 1, rtr: 1, ss: 1, self: 1; }; uint32_t identifier; uint8_t data_length_code, data[8]; } twai_message_t;
typedef struct { twai_state_t state; uint32_t msgs_to_tx, msgs_to_rx; } twai_status_info_t;
#define TWAI_GENERAL_CONFIG_DEFAULT(tx, rx, m) { .mode = m, .tx_io = tx, .rx_io = rx, .tx_queue_len = 5, .rx_queue_len = 5, .alerts_enabled = 0 }
#define TWAI_TIMING_CONFIG_125KBITS() { 125 }
#define TWAI_TIMING_CONFIG_250KBITS() { 250 }
#define TWAI_TIMING_CONFIG_500KBITS() { 500 }
#define TWAI_TIMING_CONFIG_1MBITS() { 1000 }
#define TWAI_FILTER_CONFIG_ACCEPT_ALL() { 0, 0xFFFFFFFF, 1 }
esp_err_t twai_driver_install(const twai_general_config_t *g, const twai_timing_config_t *t, const twai_filter_config_t *f);
esp_err_t twai_driver_uninstall(void);
esp_err_t twai_start(void);
esp_err_t twai_stop(void);
esp_err_t twai_transmit(const twai_message_t *m, TickType_t wait);
esp_err_t twai_receive(twai_message_t *m, TickType_t wait);
esp_err_t twai_read_alerts(uint32_t *a, TickType_t wait);
esp_err_t twai_get_status_info(twai_status_info_t *s);
esp_err_t twai_clear_receive_queue(void);
#endif
