#pragma once
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
    uint32_t heartbeat, clock_hz, status, deadlines, overflows, flash_id;
    uint16_t probe[8], detected_id, driver_id;
    uint32_t distance_mm, echo_us, missed, rejected, keys, decode_errors;
    uint32_t phase, fault, log_count, free_slots, log_base;
    uint32_t supervisor;
} Diagnostics;
extern volatile Diagnostics diagnostics;
typedef struct {
    uint32_t us;
    bool high;
} Edge;
typedef struct {
    uint8_t a, d, pwm;
} Levels;
bool board_start(bool drive, bool reflect, bool echo, bool remote);
uint32_t millis(void);
uint32_t micros(void);
bool key_down(void);
uint8_t sensors(void);
void wheels(uint8_t pins, uint16_t en1, uint16_t en2);
Levels levels(void);
bool pop_edge(Edge *edge);
bool ping(uint32_t *width);
bool panel_start(unsigned orientation);
void backlight(void);
void pixels(unsigned x, unsigned y, unsigned w, unsigned h, uint16_t rgb);
bool nor_start(void);
bool nor_read(uint32_t addr, void *dst, unsigned n);
bool nor_program(uint32_t addr, const void *src, unsigned n);
bool nor_erase(uint32_t addr, unsigned n);
#ifdef __cplusplus
}
#endif
