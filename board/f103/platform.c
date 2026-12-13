#include "board.h"
#include "pins.h"
volatile Diagnostics diagnostics;
static volatile uint32_t high_us;
static volatile uint8_t pwm, duty1, duty2, direction;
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
    source.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    source.PLL.PLLState = RCC_PLL_ON;
    source.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    source.PLL.PLLMUL = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&source) != HAL_OK) {
        source.OscillatorType = RCC_OSCILLATORTYPE_HSI;
        source.HSIState = RCC_HSI_ON;
        source.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
        source.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
        source.PLL.PLLMUL = RCC_PLL_MUL16;
        if (HAL_RCC_OscConfig(&source) != HAL_OK)
            return false;
    }
    RCC_ClkInitTypeDef bus = {.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                                           RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2,
                              .SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK,
                              .AHBCLKDivider = RCC_SYSCLK_DIV1,
                              .APB1CLKDivider = RCC_HCLK_DIV2,
                              .APB2CLKDivider = RCC_HCLK_DIV1};
    return HAL_RCC_ClockConfig(&bus, FLASH_LATENCY_2) == HAL_OK;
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
    HAL_Init();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();
    // Preload IN4/EN1/EN2 and IN1..3 low before enabling output, even for
    // display-only or export images. A failed clock must leave motors off.
    GPIOD->BRR = 0x3800;
    GPIOA->BRR = 0xe0;
    pins(GPIOD, 0x3800, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);
    pins(GPIOA, 0xe0, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);
    if (!clock_start())
        return false;
    diagnostics.clock_hz = SystemCoreClock;
    pins(GPIOA, 1, GPIO_MODE_INPUT, GPIO_PULLDOWN);
    if (reflect)
        pins(GPIOE, 0x47, GPIO_MODE_INPUT, GPIO_NOPULL);
    __HAL_RCC_TIM5_CLK_ENABLE();
    // APB1 is divided by two, so both timer clocks equal the system clock.
    timer(TIM5, SystemCoreClock / 1000000, 65536, TIM5_IRQn, 0);
    if (drive) {
        __HAL_RCC_TIM2_CLK_ENABLE();
        timer(TIM2, SystemCoreClock / 1000000, 50, TIM2_IRQn, 2);
    }
    if (remote) {
        pins(GPIOB, 1 << 9, GPIO_MODE_IT_RISING_FALLING, GPIO_PULLUP);
        HAL_NVIC_SetPriority(EXTI9_5_IRQn, 1, 0);
        HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
    }
    if (echo) {
        pins(GPIOG, 1 << 9, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);
        pins(GPIOG, 1 << 10, GPIO_MODE_IT_RISING_FALLING, GPIO_PULLDOWN);
        HAL_NVIC_SetPriority(EXTI15_10_IRQn, 1, 0);
        HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
    }
    return true;
}
void TIM5_IRQHandler(void) {
    TIM5->SR = 0;
    high_us += 65536;
}
uint32_t micros(void) {
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t hi = high_us, lo = TIM5->CNT;
    // Overflow can precede its ISR. Re-read the low word on the new epoch.
    if (TIM5->SR & TIM_SR_UIF) {
        hi += 65536;
        lo = TIM5->CNT;
    }
    __set_PRIMASK(mask);
    return hi + lo;
}
bool key_down(void) {
    return GPIOA->IDR & 1;
}
uint8_t sensors(void) {
    unsigned bits = GPIOE->IDR;
    return (bits & 7) | ((bits >> 3) & 8);
}
void wheels(uint8_t bits, uint16_t en1, uint16_t en2) {
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    // Blank both enables while direction spans two non-atomic port writes.
    if (bits != direction) {
        GPIOD->BRR = 0x3000;
        GPIOA->BSRR = ((bits & 7) << 5) | (((~bits) & 7) << 21);
        GPIOD->BSRR = bits & 8 ? 1 << 11 : 1 << 27;
        direction = bits;
    }
    duty1 = (en1 + 9) / 10;
    duty2 = (en2 + 9) / 10;
    refreshed = millis();
    if (!duty1 && !duty2)
        GPIOD->BRR = 0x3000;
    __set_PRIMASK(mask);
}
void TIM2_IRQHandler(void) {
    TIM2->SR = 0;
    if (millis() - refreshed > 30 && (duty1 || duty2)) {
        duty1 = duty2 = 0;
        diagnostics.deadlines++;
    }
    pwm = pwm == 99 ? 0 : pwm + 1;
    GPIOD->BSRR = (pwm < duty1 ? 1 << 12 : 1 << 28) | (pwm < duty2 ? 1 << 13 : 1 << 29);
}
Levels levels(void) {
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    Levels l = {(GPIOA->IDR >> 5) & 7, (GPIOD->IDR >> 11) & 7, pwm};
    __set_PRIMASK(mask);
    return l;
}
void EXTI9_5_IRQHandler(void) {
    EXTI->PR = 1 << 9;
    unsigned next = (head + 1) % 128;
    if (next == tail) {
        diagnostics.overflows++;
        return;
    }
    edges[head] = (Edge){micros(), (GPIOB->IDR & (1 << 9)) != 0};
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
    EXTI->PR = 1 << 10;
    if (!listening)
        return;
    if (GPIOG->IDR & (1 << 10)) {
        rise = micros();
        rising = true;
    } else if (rising) {
        width = micros() - rise;
        listening = false;
        complete = true;
    }
}
bool ping(uint32_t *result) {
    static uint32_t sent = 0;
    uint32_t now = micros();
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    bool ready = complete || (listening && now - sent >= 30000);
    if (ready) {
        *result = complete ? width : 0;
        complete = listening = false;
    }
    __set_PRIMASK(mask);
    if (now - sent >= 100000) {
        sent = now;
        rising = false;
        listening = true;
        GPIOG->BSRR = 1 << 9;
        uint32_t started = micros();
        while (micros() - started < 12) {
        }
        GPIOG->BRR = 1 << 9;
    }
    return ready;
}
