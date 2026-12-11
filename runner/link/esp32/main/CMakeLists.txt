idf_component_register(SRCS "radio.c" "radio_espnow.c" "radio_ble.c" "radio_nrf24.c" "../../pframe.c" "../../nrf24.c" INCLUDE_DIRS "." "../.."
                       REQUIRES bt esp_wifi esp_netif esp_event nvs_flash esp_driver_uart esp_driver_usb_serial_jtag esp_driver_gpio esp_driver_spi esp_timer esp_system esp_app_format esp_hw_support log)
