#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H
/* FreeRTOS kernel configuration for the STM32F407 flight controller.
 * Static allocation only (no FreeRTOS heap), 1 kHz tick, preemptive priorities,
 * run-time statistics from the DWT cycle counter. */

#ifndef __ASSEMBLER__
#include <stdint.h>
uint32_t rtos_cpu_clock_hz(void);                          /* HCLK, as configured at boot */
uint64_t systime_cycles64(void);                           /* DWT cycles, 64-bit */
void rtos_assert_failed(const char *file, int line);       /* reports and halts */
#endif

/* ---- Scheduler ---- */
#define configUSE_PREEMPTION 1
#define configUSE_TIME_SLICING 1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 1
#define configCPU_CLOCK_HZ (rtos_cpu_clock_hz())
#define configTICK_RATE_HZ 1000
#define configMAX_PRIORITIES 8
#define configMINIMAL_STACK_SIZE 128 /* words */
#define configMAX_TASK_NAME_LEN 12
#define configTICK_TYPE_WIDTH_IN_BITS TICK_TYPE_WIDTH_32_BITS
#define configIDLE_SHOULD_YIELD 1
#define configUSE_TASK_NOTIFICATIONS 1
#define configTASK_NOTIFICATION_ARRAY_ENTRIES 1
#define configUSE_MUTEXES 1
#define configUSE_RECURSIVE_MUTEXES 0
#define configUSE_COUNTING_SEMAPHORES 0
#define configQUEUE_REGISTRY_SIZE 0
#define configUSE_QUEUE_SETS 0
#define configUSE_NEWLIB_REENTRANT 0 /* no newlib stdio: the console uses qr_fmt */
#define configENABLE_BACKWARD_COMPATIBILITY 0
#define configUSE_CO_ROUTINES 0
#define configUSE_TIMERS 0

/* ---- Memory: everything statically allocated ---- */
#define configSUPPORT_STATIC_ALLOCATION 1
#define configSUPPORT_DYNAMIC_ALLOCATION 0
#define configKERNEL_PROVIDED_STATIC_MEMORY 1 /* idle task TCB + stack */

/* ---- Hooks and checks ---- */
#define configUSE_IDLE_HOOK 1                /* WFI in idle */
#define configUSE_TICK_HOOK 1                /* advances systime */
#define configUSE_MALLOC_FAILED_HOOK 0
#define configCHECK_FOR_STACK_OVERFLOW 2     /* watermark pattern check on every switch */
#define configCHECK_HANDLER_INSTALLATION 1
#define configASSERT(x) \
  do {                  \
    if (!(x)) rtos_assert_failed(__FILE_NAME__, __LINE__); \
  } while (0)

/* ---- Run-time statistics (per-task CPU time) ---- */
#define configUSE_TRACE_FACILITY 1
#define configGENERATE_RUN_TIME_STATS 1
#define configRUN_TIME_COUNTER_TYPE uint64_t
#define configUSE_STATS_FORMATTING_FUNCTIONS 0
#define portCONFIGURE_TIMER_FOR_RUN_TIME_STATS() /* the DWT is started at boot */
#define portGET_RUN_TIME_COUNTER_VALUE() (systime_cycles64())

/* ---- Interrupt priorities: 4 priority bits on the STM32F4 ----
 * Kernel (SysTick, PendSV) at the lowest priority. ISRs that call FreeRTOS *FromISR APIs
 * must have a numerically equal or higher priority value than MAX_SYSCALL (5); priorities
 * 0-4 are never masked by the kernel and must not call it. */
#define configPRIO_BITS 4
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY 15
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5
#define configKERNEL_INTERRUPT_PRIORITY (configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))

/* ---- API ---- */
#define INCLUDE_vTaskDelay 1
#define INCLUDE_xTaskDelayUntil 1
#define INCLUDE_vTaskSuspend 1
#define INCLUDE_uxTaskGetStackHighWaterMark 1
#define INCLUDE_xTaskGetIdleTaskHandle 1
#define INCLUDE_xTaskGetSchedulerState 1
#define INCLUDE_vTaskDelete 0

/* ---- Map the port's handlers onto the vector table names (direct routing) ---- */
#define vPortSVCHandler SVC_Handler
#define xPortPendSVHandler PendSV_Handler
#define xPortSysTickHandler SysTick_Handler

#endif /* FREERTOS_CONFIG_H */
