#ifndef TEST_UART_H
#define TEST_UART_H
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
typedef int uart_port_t;
#define UART_NUM_0 0
#define UART_NUM_1 1
#define UART_NUM_2 2
#define UART_PIN_NO_CHANGE -1
#define UART_DATA_8_BITS 3
#define UART_PARITY_DISABLE 0
#define UART_STOP_BITS_1 1
#define UART_HW_FLOWCTRL_DISABLE 0
#define UART_SCLK_DEFAULT 4
#define UART_MODE_RS485_HALF_DUPLEX 1
typedef struct { int baud_rate, data_bits, parity, stop_bits, flow_ctrl, rx_flow_ctrl_thresh, source_clk; } uart_config_t;
esp_err_t uart_driver_install(uart_port_t p, int rx, int tx, int queue, void *q, int flags);
esp_err_t uart_param_config(uart_port_t p, const uart_config_t *c);
esp_err_t uart_set_pin(uart_port_t p, int tx, int rx, int rts, int cts);
esp_err_t uart_set_baudrate(uart_port_t p, uint32_t baud);
esp_err_t uart_set_mode(uart_port_t p, int mode);
esp_err_t uart_set_rx_timeout(uart_port_t p, uint8_t symbols);
int uart_write_bytes(uart_port_t p, const void *b, size_t n);
int uart_read_bytes(uart_port_t p, void *b, uint32_t n, TickType_t wait);
esp_err_t uart_wait_tx_done(uart_port_t p, TickType_t wait);
esp_err_t uart_flush_input(uart_port_t p);
esp_err_t uart_get_buffered_data_len(uart_port_t p, size_t *n);
#endif
