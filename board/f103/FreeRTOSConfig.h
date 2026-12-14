#pragma once
#include "settings.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
extern uint32_t SystemCoreClock;
void kernel_assert_failed(void);
#ifdef __cplusplus
}
#endif

// Follow the clock actually selected by board_start, including its HSI fallback.
#define configCPU_CLOCK_HZ SystemCoreClock
#define configTICK_RATE_HZ TRAIL_F103_RTOS_TICK_HZ
#define configTICK_TYPE_WIDTH_IN_BITS TICK_TYPE_WIDTH_32_BITS
#define configUSE_PREEMPTION 1
#define configUSE_TIME_SLICING 0
#define configMAX_PRIORITIES 5
#define configMAX_TASK_NAME_LEN 12
#define configUSE_IDLE_HOOK 0
#define configUSE_TICK_HOOK 0
#define configUSE_TIMERS 0
#define configUSE_CO_ROUTINES 0
#define configMINIMAL_STACK_SIZE 160U
#define configSUPPORT_STATIC_ALLOCATION 1
#define configSUPPORT_DYNAMIC_ALLOCATION 0
#define configKERNEL_PROVIDED_STATIC_MEMORY 1
#define configCHECK_FOR_STACK_OVERFLOW 2
#define INCLUDE_xTaskDelayUntil 1
#define INCLUDE_vTaskDelay 1
#define INCLUDE_vTaskSuspend 1

// Four priority bits. TIM5, echo EXTI and TIM2 stay above the syscall ceiling;
// none of these interrupts interacts with the kernel or its queues.
#define configKERNEL_INTERRUPT_PRIORITY 0xf0U
#define configMAX_SYSCALL_INTERRUPT_PRIORITY 0x50U
#define vPortSVCHandler SVC_Handler
#define xPortPendSVHandler PendSV_Handler
#define configASSERT(condition)                                                                    \
    do {                                                                                           \
        if (!(condition))                                                                          \
            kernel_assert_failed();                                                                \
    } while (0)
