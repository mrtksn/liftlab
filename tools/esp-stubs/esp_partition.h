#ifndef TEST_PARTITION_H
#define TEST_PARTITION_H
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
typedef int esp_partition_type_t; typedef int esp_partition_subtype_t;
typedef struct { uint32_t size; } esp_partition_t;
const esp_partition_t *esp_partition_find_first(esp_partition_type_t t, esp_partition_subtype_t s, const char *label);
esp_err_t esp_partition_read(const esp_partition_t *p, size_t at, void *b, size_t n);
esp_err_t esp_partition_write(const esp_partition_t *p, size_t at, const void *b, size_t n);
esp_err_t esp_partition_erase_range(const esp_partition_t *p, size_t at, size_t n);
#endif
