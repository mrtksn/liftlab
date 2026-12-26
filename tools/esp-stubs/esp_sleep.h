#ifndef TEST_SLEEP_H
#define TEST_SLEEP_H
#include <stdint.h>
#include "esp_err.h"
typedef enum { ESP_SLEEP_WAKEUP_UNDEFINED, ESP_SLEEP_WAKEUP_TIMER, ESP_SLEEP_WAKEUP_GPIO } esp_sleep_source_t;
esp_err_t esp_sleep_enable_gpio_wakeup(void);
esp_err_t esp_sleep_enable_timer_wakeup(uint64_t us);
esp_err_t esp_sleep_disable_wakeup_source(esp_sleep_source_t s);
esp_err_t esp_light_sleep_start(void);
esp_sleep_source_t esp_sleep_get_wakeup_cause(void);
#endif
