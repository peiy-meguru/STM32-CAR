#include "board.h"
#include "pins.h"
#include "profile.h"
volatile Diagnostics diagnostics;
static volatile uint32_t high_us;
static volatile uint16_t pwm, duty1, duty2;
static volatile uint8_t direction;
static volatile uint32_t refreshed;
static volatile Edge edges[128];
static volatile unsigned head, tail;
static volatile uint32_t rise, width;
static volatile bool listening, rising, complete;
// HAL needs time even during board and panel setup. Only the scheduled
// image supplies a kernel tick callback after the first task starts.
extern void scheduler_tick(void) __attribute__((weak));
void SysTick_Handler(void) {
    HAL_IncTick();
    if (scheduler_tick)
        scheduler_tick();
}
uint32_t millis(void) {
    return HAL_GetTick();
}
static bool clock_start(void) {
    RCC_OscInitTypeDef source = {0};
    source.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    source.HSEState = RCC_HSE_ON;
    source.HSEPredivValue = TRAIL_F103_HSE_PREDIV;
    source.PLL.PLLState = RCC_PLL_ON;
    source.PLL.PLLSource = TRAIL_F103_PLL_SOURCE;
    source.PLL.PLLMUL = TRAIL_F103_PLL_MULTIPLIER;
    if (HAL_RCC_OscConfig(&source) != HAL_OK) {
        source.OscillatorType = RCC_OSCILLATORTYPE_HSI;
        source.HSIState = RCC_HSI_ON;
        source.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
        source.PLL.PLLSource = TRAIL_F103_FALLBACK_PLL_SOURCE;
        source.PLL.PLLMUL = TRAIL_F103_FALLBACK_PLL_MULTIPLIER;
        if (HAL_RCC_OscConfig(&source) != HAL_OK)
            return false;
    }
    RCC_ClkInitTypeDef bus = {.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                                           RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2,
                              .SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK,
                              .AHBCLKDivider = TRAIL_F103_AHB_DIVIDER,
                              .APB1CLKDivider = TRAIL_F103_APB1_DIVIDER,
                              .APB2CLKDivider = TRAIL_F103_APB2_DIVIDER};
    return HAL_RCC_ClockConfig(&bus, TRAIL_F103_FLASH_WAIT_STATES) == HAL_OK;
}
static bool enable_gpio_port(GPIO_TypeDef *port) {
    if (port == GPIOA)
        __HAL_RCC_GPIOA_CLK_ENABLE();
    else if (port == GPIOB)
        __HAL_RCC_GPIOB_CLK_ENABLE();
    else if (port == GPIOC)
        __HAL_RCC_GPIOC_CLK_ENABLE();
    else if (port == GPIOD)
        __HAL_RCC_GPIOD_CLK_ENABLE();
    else if (port == GPIOE)
        __HAL_RCC_GPIOE_CLK_ENABLE();
    else if (port == GPIOF)
        __HAL_RCC_GPIOF_CLK_ENABLE();
    else if (port == GPIOG)
        __HAL_RCC_GPIOG_CLK_ENABLE();
    else
        return false;
    return true;
}
static bool enable_profile_gpio_clocks(void) {
    const TrailF103Profile *p = &TRAIL_F103_PROFILE;
    for (unsigned i = 0; i < 4; ++i)
        if (!enable_gpio_port(p->sensor_sample[i].port) ||
            !enable_gpio_port(p->motor_direction[i].port))
            return false;
    for (unsigned i = 0; i < 2; ++i)
        if (!enable_gpio_port(p->motor_enable[i].port))
            return false;
    if (!enable_gpio_port(p->button.port) || !enable_gpio_port(p->remote.port) ||
        !enable_gpio_port(p->range_trigger.port) || !enable_gpio_port(p->range_echo.port) ||
        !enable_gpio_port(p->panel_backlight.port) || !enable_gpio_port(p->nor_select.port) ||
        !enable_gpio_port(p->nor_other_select.port) || !enable_gpio_port(p->nor_clock.port) ||
        !enable_gpio_port(p->nor_mosi.port) || !enable_gpio_port(p->nor_miso.port))
        return false;
    for (unsigned i = 0; i < 3; ++i)
        if (!enable_gpio_port(p->panel_bus[i].port))
            return false;
    return true;
}
static uint16_t permille_to_pwm_ticks(uint16_t value) {
    uint32_t ticks = ((uint32_t)value * TRAIL_F103_PROFILE.motor_pwm_levels + 999u) / 1000u;
    return (uint16_t)(ticks > TRAIL_F103_PROFILE.motor_pwm_levels
                          ? TRAIL_F103_PROFILE.motor_pwm_levels
                          : ticks);
}
static void set_motor_enables(bool right, bool left) {
    TrailGpioPin r = TRAIL_F103_PROFILE.motor_enable[0];
    TrailGpioPin l = TRAIL_F103_PROFILE.motor_enable[1];
    if (r.port == l.port) {
        bool right_high = trail_wiring_motor_enable_level(&TRAIL_F103_PROFILE.wiring, 0, right);
        bool left_high = trail_wiring_motor_enable_level(&TRAIL_F103_PROFILE.wiring, 1, left);
        uint32_t set = (right_high ? r.pin : 0) | (left_high ? l.pin : 0);
        uint32_t reset = (right_high ? 0 : r.pin) | (left_high ? 0 : l.pin);
        r.port->BSRR = set | (reset << 16);
    } else {
        pin_write(r, trail_wiring_motor_enable_level(&TRAIL_F103_PROFILE.wiring, 0, right));
        pin_write(l, trail_wiring_motor_enable_level(&TRAIL_F103_PROFILE.wiring, 1, left));
    }
}
static bool reflect_start(void) {
    uint8_t pull_up, pull_down;
    if (!trail_wiring_probe_pulls(&TRAIL_F103_PROFILE.wiring, &pull_up, &pull_down))
        return false;
    for (unsigned i = 0; i < 4; ++i) {
        uint8_t bit = (uint8_t)(1u << i);
        uint32_t pull = (pull_up & bit)     ? GPIO_PULLUP
                        : (pull_down & bit) ? GPIO_PULLDOWN
                                            : GPIO_NOPULL;
        TrailGpioPin pin = TRAIL_F103_PROFILE.sensor_sample[i];
        pins(pin.port, pin.pin, GPIO_MODE_INPUT, pull);
    }
    return true;
}
static void timer(TIM_TypeDef *tim, unsigned divider, unsigned period, IRQn_Type irq,
                  unsigned priority) {
    tim->PSC = divider - 1;
    tim->ARR = period - 1;
    tim->EGR = TIM_EGR_UG;
    tim->SR = 0;
    tim->DIER = TIM_DIER_UIE;
    HAL_NVIC_SetPriority(irq, priority, 0);
    HAL_NVIC_EnableIRQ(irq);
    tim->CR1 = TIM_CR1_CEN;
}
bool board_start(bool drive, bool reflect, bool echo, bool remote) {
    if (!trail_f103_profile_valid(&TRAIL_F103_PROFILE))
        return false;
    HAL_Init();
    if (!enable_profile_gpio_clocks())
        return false;
    __HAL_RCC_AFIO_CLK_ENABLE();
    // Disable motor outputs before clock setup so a failed start remains safe.
    for (unsigned i = 0; i < 2; ++i) {
        pin_write(TRAIL_F103_PROFILE.motor_enable[i],
                  trail_wiring_motor_enable_level(&TRAIL_F103_PROFILE.wiring, i, false));
        pins(TRAIL_F103_PROFILE.motor_enable[i].port, TRAIL_F103_PROFILE.motor_enable[i].pin,
             GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);
    }
    for (unsigned i = 0; i < 4; ++i) {
        pin_write(TRAIL_F103_PROFILE.motor_direction[i], false);
        pins(TRAIL_F103_PROFILE.motor_direction[i].port, TRAIL_F103_PROFILE.motor_direction[i].pin,
             GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);
    }
    if (!clock_start())
        return false;
    diagnostics.clock_hz = SystemCoreClock;
    pins(TRAIL_F103_PROFILE.button.port, TRAIL_F103_PROFILE.button.pin, GPIO_MODE_INPUT,
         TRAIL_F103_PROFILE.wiring.button_active_high ? GPIO_PULLDOWN : GPIO_PULLUP);
    if (reflect && !reflect_start())
        return false;
    __HAL_RCC_TIM5_CLK_ENABLE();
    // APB1 is divided by two, so both timer clocks equal the system clock.
    uint32_t timer_clock = SystemCoreClock * TRAIL_F103_PROFILE.timer_apb1_multiplier;
    uint32_t timer_divider = timer_clock / TRAIL_F103_PROFILE.timer_resolution_hz;
    if (!timer_divider || timer_clock % TRAIL_F103_PROFILE.timer_resolution_hz)
        return false;
    timer(TIM5, timer_divider, TRAIL_F103_PROFILE.timer5_period_ticks, TIM5_IRQn,
          TRAIL_F103_PROFILE.timer5_irq_priority);
    if (drive) {
        __HAL_RCC_TIM2_CLK_ENABLE();
        timer(TIM2, timer_divider, TRAIL_F103_PROFILE.motor_pwm_period_us, TIM2_IRQn,
              TRAIL_F103_PROFILE.timer2_irq_priority);
    }
    if (remote) {
        uint32_t pull = TRAIL_F103_PROFILE.wiring.remote_pull == 1   ? GPIO_PULLUP
                        : TRAIL_F103_PROFILE.wiring.remote_pull == 2 ? GPIO_PULLDOWN
                                                                     : GPIO_NOPULL;
        pins(TRAIL_F103_PROFILE.remote.port, TRAIL_F103_PROFILE.remote.pin,
             GPIO_MODE_IT_RISING_FALLING, pull);
        HAL_NVIC_SetPriority(EXTI9_5_IRQn, TRAIL_F103_PROFILE.exti_irq_priority, 0);
        HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
    }
    if (echo) {
        pin_write(
            TRAIL_F103_PROFILE.range_trigger,
            trail_wiring_output_level(TRAIL_F103_PROFILE.wiring.range_trigger_active_high, false));
        pins(TRAIL_F103_PROFILE.range_trigger.port, TRAIL_F103_PROFILE.range_trigger.pin,
             GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);
        pins(TRAIL_F103_PROFILE.range_echo.port, TRAIL_F103_PROFILE.range_echo.pin,
             GPIO_MODE_IT_RISING_FALLING,
             TRAIL_F103_PROFILE.wiring.echo_active_high ? GPIO_PULLDOWN : GPIO_PULLUP);
        HAL_NVIC_SetPriority(EXTI15_10_IRQn, TRAIL_F103_PROFILE.exti_irq_priority, 0);
        HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
    }
    return true;
}
void TIM5_IRQHandler(void) {
    TIM5->SR = 0;
    high_us += TRAIL_F103_PROFILE.timer_overflow_us;
}
uint32_t micros(void) {
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t hi = high_us, lo = TIM5->CNT;
    // Overflow can precede its ISR. Re-read the low word on the new epoch.
    if (TIM5->SR & TIM_SR_UIF) {
        hi += TRAIL_F103_PROFILE.timer_overflow_us;
        lo = TIM5->CNT;
    }
    __set_PRIMASK(mask);
    return hi + lo;
}
bool key_down(void) {
    return trail_wiring_asserted(pin_high(TRAIL_F103_PROFILE.button),
                                 TRAIL_F103_PROFILE.wiring.button_active_high);
}
uint8_t sensors(void) {
    uint8_t levels = 0, black = 0;
    for (unsigned i = 0; i < 4; ++i)
        if (pin_high(TRAIL_F103_PROFILE.sensor_sample[i]))
            levels |= (uint8_t)(1u << i);
    trail_wiring_line(&TRAIL_F103_PROFILE.wiring, levels, &black);
    return black;
}
TrailMotorOutput wheels(int16_t left, int16_t right, bool brake) {
    TrailMotorOutput output = trail_wiring_drive(&TRAIL_F103_PROFILE.wiring, left, right, brake);
    uint8_t bits = output.directions;
    uint16_t en1 = output.right_enable;
    uint16_t en2 = output.left_enable;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    // Blank both channels while changing direction across separate GPIO pins.
    if (bits != direction) {
        set_motor_enables(false, false);
        for (unsigned i = 0; i < 4; ++i) {
            unsigned pair = i < 2 ? (bits & 3u) : ((bits >> 2) & 3u);
            pin_write(TRAIL_F103_PROFILE.motor_direction[i], (pair & (1u << (i % 2))) != 0);
        }
        direction = bits;
    }
    duty1 = permille_to_pwm_ticks(en1);
    duty2 = permille_to_pwm_ticks(en2);
    refreshed = millis();
    if (!duty1 && !duty2)
        set_motor_enables(false, false);
    __set_PRIMASK(mask);
    return output;
}
void TIM2_IRQHandler(void) {
    TIM2->SR = 0;
    if (millis() - refreshed > TRAIL_F103_PROFILE.motor_watchdog_ms && (duty1 || duty2)) {
        duty1 = duty2 = 0;
        diagnostics.deadlines++;
    }
    pwm = pwm + 1u >= TRAIL_F103_PROFILE.motor_pwm_levels ? 0 : pwm + 1u;
    set_motor_enables(pwm < duty1, pwm < duty2);
}
Levels levels(void) {
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint8_t a = 0, d = 0;
    for (unsigned i = 0; i < 4; ++i)
        if (pin_high(TRAIL_F103_PROFILE.motor_direction[i])) {
            if (i < 3)
                a |= (uint8_t)(1u << i);
            else
                d |= 1;
        }
    for (unsigned i = 0; i < 2; ++i)
        if (pin_high(TRAIL_F103_PROFILE.motor_enable[i]))
            d |= (uint8_t)(1u << (i + 1));
    Levels l = {a, d, (uint8_t)pwm};
    __set_PRIMASK(mask);
    return l;
}
void EXTI9_5_IRQHandler(void) {
    EXTI->PR = TRAIL_F103_PROFILE.remote.pin;
    unsigned next = (head + 1) % 128;
    if (next == tail) {
        diagnostics.overflows++;
        return;
    }
    bool raw_high = pin_high(TRAIL_F103_PROFILE.remote);
    bool logical_high = trail_wiring_remote_level(&TRAIL_F103_PROFILE.wiring, raw_high);
    edges[head] = (Edge){micros(), logical_high};
    head = next;
}
bool pop_edge(Edge *edge) {
    if (head == tail)
        return false;
    *edge = edges[tail];
    tail = (tail + 1) % 128;
    return true;
}
void EXTI15_10_IRQHandler(void) {
    EXTI->PR = TRAIL_F103_PROFILE.range_echo.pin;
    if (!listening)
        return;
    if (trail_wiring_asserted(pin_high(TRAIL_F103_PROFILE.range_echo),
                              TRAIL_F103_PROFILE.wiring.echo_active_high)) {
        rise = micros();
        rising = true;
    } else if (rising) {
        width = micros() - rise;
        listening = false;
        complete = true;
    }
}
static bool ping_width(uint32_t *result) {
    if (!result)
        return false;
    static uint32_t sent = 0;
    uint32_t now = micros();
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    bool ready = complete || (listening && now - sent >= TRAIL_F103_PROFILE.range_timeout_us);
    if (ready) {
        *result = complete ? width : 0;
        complete = listening = false;
    }
    __set_PRIMASK(mask);
    if (now - sent >= TRAIL_F103_PROFILE.range_period_us) {
        sent = now;
        rising = false;
        listening = true;
        pin_write(
            TRAIL_F103_PROFILE.range_trigger,
            trail_wiring_output_level(TRAIL_F103_PROFILE.wiring.range_trigger_active_high, true));
        uint32_t started = micros();
        while (micros() - started < TRAIL_F103_PROFILE.range_trigger_us) {
        }
        pin_write(
            TRAIL_F103_PROFILE.range_trigger,
            trail_wiring_output_level(TRAIL_F103_PROFILE.wiring.range_trigger_active_high, false));
    }
    return ready;
}

bool range_mm(uint32_t *millimeters) {
    if (!millimeters)
        return false;
    uint32_t width_us;
    if (!ping_width(&width_us))
        return false;
    diagnostics.echo_us = width_us;
    if (!width_us) {
        ++diagnostics.missed;
        return false;
    }
    if (!trail_wiring_echo_mm(width_us, TRAIL_F103_PROFILE.echo_min_width_us,
                              TRAIL_F103_PROFILE.echo_max_width_us,
                              TRAIL_F103_PROFILE.echo_mm_numerator,
                              TRAIL_F103_PROFILE.echo_mm_denominator, millimeters)) {
        ++diagnostics.rejected;
        return false;
    }
    return true;
}
