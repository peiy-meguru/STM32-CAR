#pragma once
#include "profile.h"
static inline void pins(GPIO_TypeDef *port, uint16_t mask, uint32_t mode, uint32_t pull) {
    GPIO_InitTypeDef setup = {
        .Pin = mask, .Mode = mode, .Pull = pull, .Speed = TRAIL_F103_GPIO_SPEED};
    HAL_GPIO_Init(port, &setup);
}

static inline bool pin_high(TrailGpioPin pin) {
    return (pin.port->IDR & pin.pin) != 0;
}
static inline void pin_write(TrailGpioPin pin, bool high) {
    pin.port->BSRR = high ? pin.pin : (uint32_t)pin.pin << 16;
}
