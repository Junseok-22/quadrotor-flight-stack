/* FreeRTOS application hooks: clock, tick, idle, and failure reporting. */
#include <inttypes.h>

#include "FreeRTOS.h"
#include "bsp.h"
#include "console.h"
#include "systime.h"
#include "task.h"

uint32_t rtos_cpu_clock_hz(void) { return bsp_clocks()->hclk_hz; }

void vApplicationTickHook(void) { systime_tick(); }

void vApplicationIdleHook(void) { __asm volatile("wfi"); }

static void halt(void) {
  console_flush();
  bsp_led(LED_RED, true);
  for (;;) {
  }
}

void rtos_assert_failed(const char *file, int line) {
  __asm volatile("cpsid i" ::: "memory");
  console_panic();
  console_printf("\n*** ASSERT: %s:%d ***\n", file, line);
  halt();
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name) {
  (void)task;
  __asm volatile("cpsid i" ::: "memory");
  console_panic();
  console_printf("\n*** STACK OVERFLOW: task %s ***\n", name);
  halt();
}
