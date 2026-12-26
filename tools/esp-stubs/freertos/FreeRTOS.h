#ifndef TEST_FREERTOS_H
#define TEST_FREERTOS_H
#include <pthread.h>
#include <stdint.h>
#include <stdlib.h>
typedef uint32_t TickType_t; typedef int BaseType_t; typedef unsigned UBaseType_t;
#define pdTRUE 1
#define pdFALSE 0
#define pdPASS 1
#define portMAX_DELAY 0xFFFFFFFFu
#define configMAX_PRIORITIES 25
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
typedef struct { pthread_mutex_t m; } portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED { PTHREAD_MUTEX_INITIALIZER }
#define portENTER_CRITICAL(x) pthread_mutex_lock(&(x)->m)
void test_left_critical(void);   /* (where the test may let another task come in) */
#define portEXIT_CRITICAL(x) do { pthread_mutex_unlock(&(x)->m); test_left_critical(); } while (0)
#define __sync_synchronize() test_left_critical()
#endif
