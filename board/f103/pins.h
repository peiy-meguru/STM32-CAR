#pragma once
#include "stm32f1xx_hal.h"
static inline void pins(GPIO_TypeDef *port, uint16_t mask, uint32_t mode, uint32_t pull) {
    GPIO_InitTypeDef setup = {
        .Pin = mask, .Mode = mode, .Pull = pull, .Speed = GPIO_SPEED_FREQ_HIGH};
    HAL_GPIO_Init(port, &setup);
}
