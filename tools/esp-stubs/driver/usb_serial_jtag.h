#ifndef TEST_USJ_H
#define TEST_USJ_H
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
typedef struct { uint32_t tx_buffer_size, rx_buffer_size; } usb_serial_jtag_driver_config_t;
#define USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT() (usb_serial_jtag_driver_config_t){ 256, 256 }
esp_err_t usb_serial_jtag_driver_install(usb_serial_jtag_driver_config_t *c);
int usb_serial_jtag_read_bytes(void *b, uint32_t n, TickType_t wait);
int usb_serial_jtag_write_bytes(const void *b, size_t n, TickType_t wait);
bool usb_serial_jtag_is_connected(void);
#endif
