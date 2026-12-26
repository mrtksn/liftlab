#ifndef TEST_NVS_H
#define TEST_NVS_H
#include "esp_err.h"
esp_err_t nvs_flash_init(void);
esp_err_t nvs_flash_erase(void);
#endif
