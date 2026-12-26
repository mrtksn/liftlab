#ifndef TEST_HEAP_CAPS_H
#define TEST_HEAP_CAPS_H
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#define MALLOC_CAP_32BIT 2
#define MALLOC_CAP_8BIT 4
#define MALLOC_CAP_SPIRAM 1024
#define MALLOC_CAP_INTERNAL 2048
void *heap_caps_malloc(size_t n, uint32_t caps);
void *heap_caps_calloc(size_t k, size_t n, uint32_t caps);
size_t heap_caps_get_free_size(uint32_t caps);
size_t heap_caps_get_total_size(uint32_t caps);
size_t heap_caps_get_largest_free_block(uint32_t caps);
void test_free(void *p);
#define free test_free   /* (the test's own count of what is given) */
#endif
