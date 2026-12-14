#pragma once
#include <stdint.h>

/*
 * F103 adapter calibration and timing. Values below are software assumptions;
 * replace them with measured values when the actual harness and sensor are known.
 * Control code consumes only normalized positions, millimetres and signed permille.
 */
#define TRAIL_F103_LINE_LEFT_OUTER (-1000)
#define TRAIL_F103_LINE_LEFT_INNER (-245)
#define TRAIL_F103_LINE_RIGHT_INNER 245
#define TRAIL_F103_LINE_RIGHT_OUTER 1000

#define TRAIL_F103_BUTTON_DEBOUNCE_MS 30u
#define TRAIL_F103_HSE_HZ 8000000u
#define TRAIL_F103_HSE_STARTUP_TIMEOUT_MS 100u
#define TRAIL_F103_HSI_HZ 8000000u
#define TRAIL_F103_LSE_HZ 32768u
#define TRAIL_F103_LSE_STARTUP_TIMEOUT_MS 5000u
#define TRAIL_F103_LSI_HZ 40000u
#define TRAIL_F103_SUPPLY_MV 3300u
#define TRAIL_F103_SYSTICK_PRIORITY 4u
#define TRAIL_F103_RTOS_TICK_HZ 1000u
#define TRAIL_F103_TIMER_RESOLUTION_HZ 1000000u
#define TRAIL_F103_TIMER5_PERIOD_TICKS 65536u
#define TRAIL_F103_TIMER_APB1_MULTIPLIER 2u
#define TRAIL_F103_TIMER5_IRQ_PRIORITY 0u
#define TRAIL_F103_EXTI_IRQ_PRIORITY 1u
#define TRAIL_F103_TIMER2_IRQ_PRIORITY 2u
#define TRAIL_F103_RANGE_PERIOD_US 100000u
#define TRAIL_F103_RANGE_TIMEOUT_US 30000u
#define TRAIL_F103_RANGE_TRIGGER_US 12u
#define TRAIL_F103_ECHO_MIN_WIDTH_US 116u
#define TRAIL_F103_ECHO_MAX_WIDTH_US 23200u
#define TRAIL_F103_ECHO_MM_NUMERATOR 10u
#define TRAIL_F103_ECHO_MM_DENOMINATOR 58u
#define TRAIL_F103_ECHO_FRESHNESS_MS 300u
#define TRAIL_F103_SONAR_ALERT_MM 345u
#define TRAIL_F103_SONAR_CLEAR_MM 380u

/* PWM cadence, resolution and command watchdog at the physical output edge. */
#define TRAIL_F103_MOTOR_PWM_PERIOD_US 50u
#define TRAIL_F103_MOTOR_PWM_LEVELS 100u
#define TRAIL_F103_MOTOR_WATCHDOG_MS 30u

#ifdef __cplusplus
#include "trail/signals.hpp"
static inline trail::LineGeometry trail_f103_line_geometry() {
    return {{TRAIL_F103_LINE_LEFT_OUTER, TRAIL_F103_LINE_LEFT_INNER, TRAIL_F103_LINE_RIGHT_INNER,
             TRAIL_F103_LINE_RIGHT_OUTER}};
}
#endif
