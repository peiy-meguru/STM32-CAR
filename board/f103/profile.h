#pragma once
#include "settings.h"
#include "stm32f1xx_hal.h"
#include "wiring.h"

/* Clock tree is profile data; the fallback keeps a board with a failed HSE safe. */
#define TRAIL_F103_HSE_PREDIV RCC_HSE_PREDIV_DIV1
#define TRAIL_F103_PLL_SOURCE RCC_PLLSOURCE_HSE
#define TRAIL_F103_PLL_MULTIPLIER RCC_PLL_MUL9
#define TRAIL_F103_FALLBACK_PLL_SOURCE RCC_PLLSOURCE_HSI_DIV2
#define TRAIL_F103_FALLBACK_PLL_MULTIPLIER RCC_PLL_MUL16
#define TRAIL_F103_AHB_DIVIDER RCC_SYSCLK_DIV1
#define TRAIL_F103_APB1_DIVIDER RCC_HCLK_DIV2
#define TRAIL_F103_APB2_DIVIDER RCC_HCLK_DIV1
#define TRAIL_F103_FLASH_WAIT_STATES FLASH_LATENCY_2
#define TRAIL_F103_GPIO_SPEED GPIO_SPEED_FREQ_HIGH

/*
 * Board-specific electrical profile. These values are the software's current
 * wiring assumptions, not a fresh measurement; verify the harness before use.
 * Wiring, polarity, wheel calibration and normalized sensor geometry live here
 * so the mission and tracker only exchange logical values.
 */
typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
} TrailGpioPin;

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pins;
} TrailGpioGroup;

typedef struct {
    TrailWiring wiring;
    TrailGpioPin sensor_sample[4]; // Raw sampled bits, before logical order mapping.
    TrailGpioPin button;
    TrailGpioPin remote;
    TrailGpioPin motor_direction[4]; // Right IN1/IN2, then left IN1/IN2.
    TrailGpioPin motor_enable[2];    // Right then left driver output channel.
    TrailGpioPin range_trigger;
    TrailGpioPin range_echo;
    TrailGpioPin panel_backlight;
    uint8_t panel_backlight_active_high;
    TrailGpioGroup panel_bus[3];
    uintptr_t panel_command_address, panel_data_address;
    uint32_t panel_fsmc_bcr, panel_fsmc_btr;
    uint8_t panel_fsmc_timing_index;
    uint16_t panel_width, panel_height;
    TrailGpioPin nor_select, nor_other_select, nor_clock, nor_mosi, nor_miso;
    uint32_t nor_spi_cr1, nor_capacity_bytes, nor_miso_pull;
    uint8_t nor_select_active_high, nor_other_select_active_high;
    uint32_t nor_transfer_timeout_us, nor_ready_timeout_ms, nor_start_timeout_ms;
    uint32_t nor_write_enable_timeout_ms, nor_program_timeout_ms, nor_erase_timeout_ms;
    uint32_t nor_page_bytes, nor_sector_bytes, nor_block_bytes;
    uint8_t nor_address_bytes, nor_capacity_id;
    int16_t line_position[4]; // Normalized logical left-to-right sensor coordinates.
    uint32_t range_period_us;
    uint32_t range_timeout_us;
    uint32_t echo_min_width_us;
    uint32_t echo_max_width_us;
    uint32_t echo_mm_numerator;
    uint32_t echo_mm_denominator;
    uint32_t echo_freshness_ms;
    uint16_t sonar_alert_mm;
    uint16_t sonar_clear_mm;
    uint16_t motor_pwm_period_us;
    uint16_t motor_pwm_levels;
    uint16_t motor_watchdog_ms;
    uint16_t button_debounce_ms;
    uint32_t timer_resolution_hz;
    uint32_t timer5_period_ticks;
    uint32_t timer_overflow_us;
    uint8_t timer_apb1_multiplier;
    uint8_t timer5_irq_priority, exti_irq_priority, timer2_irq_priority;
    uint8_t range_trigger_us;
} TrailF103Profile;

static const TrailF103Profile TRAIL_F103_PROFILE = {
    TRAIL_WIRING_DEFAULT,
    {{GPIOE, GPIO_PIN_0}, {GPIOE, GPIO_PIN_1}, {GPIOE, GPIO_PIN_2}, {GPIOE, GPIO_PIN_6}},
    {GPIOA, GPIO_PIN_0},
    {GPIOB, GPIO_PIN_9},
    {{GPIOA, GPIO_PIN_5}, {GPIOA, GPIO_PIN_6}, {GPIOA, GPIO_PIN_7}, {GPIOD, GPIO_PIN_11}},
    {{GPIOD, GPIO_PIN_12}, {GPIOD, GPIO_PIN_13}},
    {GPIOG, GPIO_PIN_9},
    {GPIOG, GPIO_PIN_10},
    {GPIOB, GPIO_PIN_0},
    1,
    {{GPIOD, 0xc733}, {GPIOE, 0xff80}, {GPIOG, 0x1001}},
    0x6c0007feUL,
    0x6c000800UL,
    (1u << 12) | (1u << 4) | 1u,
    4u | (15u << 8),
    6,
    240,
    320,
    {GPIOB, GPIO_PIN_12},
    {GPIOG, GPIO_PIN_7},
    {GPIOB, GPIO_PIN_13},
    {GPIOB, GPIO_PIN_15},
    {GPIOB, GPIO_PIN_14},
    SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_MSTR | SPI_CR1_BR_0 | SPI_CR1_SPE,
    0x1000000u,
    GPIO_PULLUP,
    0,
    0,
    500u,
    20u,
    5000u,
    20u,
    10u,
    5000u,
    256,
    4096,
    65536,
    3,
    0x18,
    {TRAIL_F103_LINE_LEFT_OUTER, TRAIL_F103_LINE_LEFT_INNER, TRAIL_F103_LINE_RIGHT_INNER,
     TRAIL_F103_LINE_RIGHT_OUTER},
    TRAIL_F103_RANGE_PERIOD_US,
    TRAIL_F103_RANGE_TIMEOUT_US,
    TRAIL_F103_ECHO_MIN_WIDTH_US,
    TRAIL_F103_ECHO_MAX_WIDTH_US,
    TRAIL_F103_ECHO_MM_NUMERATOR,
    TRAIL_F103_ECHO_MM_DENOMINATOR,
    TRAIL_F103_ECHO_FRESHNESS_MS,
    TRAIL_F103_SONAR_ALERT_MM,
    TRAIL_F103_SONAR_CLEAR_MM,
    TRAIL_F103_MOTOR_PWM_PERIOD_US,
    TRAIL_F103_MOTOR_PWM_LEVELS,
    TRAIL_F103_MOTOR_WATCHDOG_MS,
    TRAIL_F103_BUTTON_DEBOUNCE_MS,
    TRAIL_F103_TIMER_RESOLUTION_HZ,
    TRAIL_F103_TIMER5_PERIOD_TICKS,
    (uint32_t)(((uint64_t)TRAIL_F103_TIMER5_PERIOD_TICKS * 1000000u) /
               TRAIL_F103_TIMER_RESOLUTION_HZ),
    TRAIL_F103_TIMER_APB1_MULTIPLIER,
    TRAIL_F103_TIMER5_IRQ_PRIORITY,
    TRAIL_F103_EXTI_IRQ_PRIORITY,
    TRAIL_F103_TIMER2_IRQ_PRIORITY,
    TRAIL_F103_RANGE_TRIGGER_US,
};

static inline bool trail_f103_port_valid(GPIO_TypeDef *port) {
    return port == GPIOA || port == GPIOB || port == GPIOC || port == GPIOD || port == GPIOE ||
           port == GPIOF || port == GPIOG;
}
static inline bool trail_f103_pin_valid(TrailGpioPin pin) {
    return trail_f103_port_valid(pin.port) && pin.pin && pin.pin <= GPIO_PIN_15 &&
           (pin.pin & (pin.pin - 1u)) == 0;
}

static inline bool trail_f103_profile_valid(const TrailF103Profile *profile) {
    uint32_t min_distance_mm, max_distance_mm;
    if (!profile || !trail_wiring_valid(&profile->wiring) ||
        !trail_f103_pin_valid(profile->button) || !trail_f103_pin_valid(profile->remote) ||
        !trail_f103_pin_valid(profile->range_trigger) ||
        !trail_f103_pin_valid(profile->range_echo) ||
        (profile->remote.pin < GPIO_PIN_5 || profile->remote.pin > GPIO_PIN_9) ||
        (profile->range_echo.pin < GPIO_PIN_10 || profile->range_echo.pin > GPIO_PIN_15) ||
        !profile->range_period_us || !profile->range_timeout_us || !profile->range_trigger_us ||
        !profile->echo_min_width_us || profile->echo_min_width_us >= profile->echo_max_width_us ||
        !profile->echo_mm_numerator || !profile->echo_mm_denominator ||
        !profile->echo_freshness_ms || !profile->sonar_alert_mm ||
        profile->sonar_alert_mm >= profile->sonar_clear_mm || !profile->motor_pwm_period_us ||
        profile->motor_pwm_levels < 2 || profile->motor_pwm_levels > 255 ||
        !profile->motor_watchdog_ms || !profile->button_debounce_ms ||
        !profile->timer_resolution_hz || !profile->timer5_period_ticks ||
        profile->timer5_period_ticks > 65536u || !profile->timer_overflow_us ||
        profile->timer_apb1_multiplier < 1 || profile->timer_apb1_multiplier > 2 ||
        profile->timer_resolution_hz != 1000000u || profile->line_position[0] != -1000 ||
        profile->line_position[3] != 1000 || !profile->panel_backlight.port ||
        !profile->panel_command_address || !profile->panel_data_address ||
        !profile->panel_fsmc_bcr || !profile->panel_fsmc_btr ||
        profile->panel_fsmc_timing_index > 14 || (profile->panel_fsmc_timing_index & 1u) ||
        !profile->panel_width || !profile->panel_height ||
        !trail_f103_pin_valid(profile->panel_backlight) ||
        !trail_f103_pin_valid(profile->nor_select) ||
        !trail_f103_pin_valid(profile->nor_other_select) ||
        !trail_f103_pin_valid(profile->nor_clock) || !trail_f103_pin_valid(profile->nor_mosi) ||
        !trail_f103_pin_valid(profile->nor_miso) || !profile->nor_spi_cr1 ||
        profile->panel_backlight_active_high > 1 || profile->nor_select_active_high > 1 ||
        profile->nor_other_select_active_high > 1 || !profile->nor_capacity_bytes ||
        !profile->nor_page_bytes || !profile->nor_sector_bytes || !profile->nor_block_bytes ||
        profile->nor_sector_bytes < profile->nor_page_bytes ||
        profile->nor_sector_bytes % profile->nor_page_bytes ||
        profile->nor_block_bytes < profile->nor_sector_bytes ||
        profile->nor_block_bytes % profile->nor_sector_bytes ||
        profile->nor_capacity_bytes % profile->nor_block_bytes || !profile->nor_address_bytes ||
        profile->nor_address_bytes > 4 ||
        (uint64_t)profile->nor_capacity_bytes > (1ull << (profile->nor_address_bytes * 8)) ||
        !profile->nor_capacity_id ||
        (profile->nor_miso_pull != GPIO_NOPULL && profile->nor_miso_pull != GPIO_PULLUP &&
         profile->nor_miso_pull != GPIO_PULLDOWN) ||
        (profile->nor_spi_cr1 & (SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI)) !=
            (SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI) ||
        (profile->nor_spi_cr1 & (SPI_CR1_CPOL | SPI_CR1_CPHA)) ||
        !profile->nor_transfer_timeout_us || !profile->nor_ready_timeout_ms ||
        !profile->nor_start_timeout_ms || !profile->nor_write_enable_timeout_ms ||
        !profile->nor_program_timeout_ms || !profile->nor_erase_timeout_ms ||
        profile->timer5_irq_priority > 15 || profile->exti_irq_priority > 15 ||
        profile->timer2_irq_priority > 15 ||
        profile->range_timeout_us >= profile->range_period_us ||
        profile->echo_max_width_us > profile->range_timeout_us ||
        profile->range_trigger_us >= profile->range_period_us ||
        (uint64_t)profile->timer5_period_ticks * 1000000u % profile->timer_resolution_hz ||
        profile->timer_overflow_us !=
            ((uint64_t)profile->timer5_period_ticks * 1000000u) / profile->timer_resolution_hz ||
        !trail_wiring_echo_mm(profile->echo_min_width_us, profile->echo_min_width_us,
                              profile->echo_max_width_us, profile->echo_mm_numerator,
                              profile->echo_mm_denominator, &min_distance_mm) ||
        !min_distance_mm ||
        !trail_wiring_echo_mm(profile->echo_max_width_us, profile->echo_min_width_us,
                              profile->echo_max_width_us, profile->echo_mm_numerator,
                              profile->echo_mm_denominator, &max_distance_mm))
        return false;
    (void)max_distance_mm;
    for (unsigned i = 0; i < 4; ++i) {
        if (!trail_f103_pin_valid(profile->sensor_sample[i]) ||
            !trail_f103_pin_valid(profile->motor_direction[i]) ||
            profile->line_position[i] < -1000 || profile->line_position[i] > 1000 ||
            (i && profile->line_position[i] <= profile->line_position[i - 1]))
            return false;
    }
    for (unsigned i = 0; i < 2; ++i)
        if (!trail_f103_pin_valid(profile->motor_enable[i]))
            return false;
    if (!trail_f103_pin_valid(profile->button) || !trail_f103_pin_valid(profile->remote) ||
        !trail_f103_pin_valid(profile->range_trigger) || !trail_f103_pin_valid(profile->range_echo))
        return false;
    TrailGpioPin all[] = {profile->sensor_sample[0],
                          profile->sensor_sample[1],
                          profile->sensor_sample[2],
                          profile->sensor_sample[3],
                          profile->button,
                          profile->remote,
                          profile->motor_direction[0],
                          profile->motor_direction[1],
                          profile->motor_direction[2],
                          profile->motor_direction[3],
                          profile->motor_enable[0],
                          profile->motor_enable[1],
                          profile->range_trigger,
                          profile->range_echo,
                          profile->panel_backlight,
                          profile->nor_select,
                          profile->nor_other_select,
                          profile->nor_clock,
                          profile->nor_mosi,
                          profile->nor_miso};
    for (unsigned i = 0; i < sizeof all / sizeof all[0]; ++i)
        for (unsigned j = i + 1; j < sizeof all / sizeof all[0]; ++j)
            if (all[i].port == all[j].port && all[i].pin == all[j].pin)
                return false;
    for (unsigned i = 0; i < 3; ++i) {
        if (!trail_f103_port_valid(profile->panel_bus[i].port) || !profile->panel_bus[i].pins)
            return false;
        for (unsigned j = 0; j < sizeof all / sizeof all[0]; ++j)
            if (all[j].port == profile->panel_bus[i].port &&
                (profile->panel_bus[i].pins & all[j].pin))
                return false;
        for (unsigned j = i + 1; j < 3; ++j)
            if (profile->panel_bus[i].port == profile->panel_bus[j].port &&
                (profile->panel_bus[i].pins & profile->panel_bus[j].pins))
                return false;
    }
    return true;
}
