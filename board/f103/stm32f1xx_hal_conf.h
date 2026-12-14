#pragma once
#define HAL_MODULE_ENABLED
#define HAL_RCC_MODULE_ENABLED
#define HAL_CORTEX_MODULE_ENABLED
#include "settings.h"
#define HAL_GPIO_MODULE_ENABLED
#define HAL_FLASH_MODULE_ENABLED
#define HAL_PWR_MODULE_ENABLED
#define HSE_VALUE TRAIL_F103_HSE_HZ
#define HSE_STARTUP_TIMEOUT TRAIL_F103_HSE_STARTUP_TIMEOUT_MS
#define HSI_VALUE TRAIL_F103_HSI_HZ
#define LSE_VALUE TRAIL_F103_LSE_HZ
#define LSE_STARTUP_TIMEOUT TRAIL_F103_LSE_STARTUP_TIMEOUT_MS
#define LSI_VALUE TRAIL_F103_LSI_HZ
#define VDD_VALUE TRAIL_F103_SUPPLY_MV
#define TICK_INT_PRIORITY TRAIL_F103_SYSTICK_PRIORITY
#define USE_RTOS 0U
#define PREFETCH_ENABLE 1U
#define assert_param(expression) ((void)0)
#include "stm32f1xx_hal_cortex.h"
#include "stm32f1xx_hal_flash.h"
#include "stm32f1xx_hal_gpio.h"
#include "stm32f1xx_hal_pwr.h"
#include "stm32f1xx_hal_rcc.h"
