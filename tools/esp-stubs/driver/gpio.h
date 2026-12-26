#ifndef TEST_GPIO_H
#define TEST_GPIO_H
#include "esp_err.h"
#define GPIO_MODE_OUTPUT 1
#define GPIO_PULLDOWN_ONLY 2
#define GPIO_INTR_LOW_LEVEL 4
typedef int gpio_num_t;
int gpio_set_level(int pin,int level);
int gpio_get_level(int pin);
int gpio_set_pull_mode(int pin,int pull);
int gpio_set_direction(int pin,int mode);
int gpio_pullup_en(int pin);
int gpio_sleep_sel_dis(int pin);
int gpio_wakeup_enable(int pin,int kind);
int gpio_wakeup_disable(int pin);
#endif
