#ifndef MOCK_PICO_STDLIB_H
#define MOCK_PICO_STDLIB_H
#include <stdint.h>
#include "hardware/uart.h"

static inline void stdio_init_all(void) {}
static inline uint64_t get_absolute_time(void) { return 0; }
static inline uint64_t to_ms_since_boot(uint64_t time) { return time; }
static inline uint64_t time_us_64(void) { return 0; }
static inline void tight_loop_contents(void) {}
#endif
