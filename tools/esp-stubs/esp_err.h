/* Stand-ins for the parts of ESP-IDF 5.3 the firmware uses (runner/fc/esp32/main), so it builds and runs on a computer:
 * the names and arguments are the real ones, a test says what they do (tools/test_motor_outputs.c, tools/test_flight_fw.c). */
#ifndef TEST_ESP_ERR_H
#define TEST_ESP_ERR_H
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define ESP_ERR_INVALID_STATE 0x103
#define ESP_ERR_TIMEOUT 0x107
const char *esp_err_to_name(esp_err_t e);
#endif
