/* Bring-up firmware: boot banner, 2 Hz heartbeat LED, a once-a-second status line that
 * checks SysTick against the DWT cycle counter, and a deliberate fault on the user button
 * to exercise the fault reporter. Runs on the STM32F4 Discovery and in Renode. */
#include <inttypes.h>

#include "bsp.h"
#include "console.h"
#include "systime.h"

#ifndef FW_VERSION
#define FW_VERSION "unknown"
#endif

static void fault_demo(void) {
  console_puts("button: executing an undefined instruction\n");
  console_flush();
  __asm volatile("udf #0");
}

int main(void) {
  bsp_board_init();
  const bsp_clocks_t *clk = bsp_clocks();
  systime_init();
  systick_start(clk->hclk_hz);
  console_init(115200);

  console_printf("\nquadrotor-fw %s\n", FW_VERSION);
  console_printf("clock: SYSCLK %" PRIu32 " MHz from %s, APB1 %" PRIu32 " MHz, APB2 %" PRIu32 " MHz\n",
                 clk->sysclk_hz / 1000000u, clk->pll ? "HSE+PLL" : "HSI (PLL failed)",
                 clk->pclk1_hz / 1000000u, clk->pclk2_hz / 1000000u);
  console_printf("reset: %s\n", bsp_reset_cause());

  uint32_t next = systime_ms(), t0 = next, c0 = systime_cycles();
  for (unsigned beat = 1;; ++beat) {
    next += 250u;
    while ((int32_t)(systime_ms() - next) < 0) {
      if (bsp_button()) fault_demo();
      __asm volatile("wfi");
    }
    bsp_led_toggle(LED_GREEN);
    if (beat % 4u == 0u) {
      const uint32_t now = systime_ms(), c1 = systime_cycles();
      const float cycles_per_ms = (float)(c1 - c0) / (float)(now - t0);
      console_printf("uptime %" PRIu32 ".%03" PRIu32 " s  cycles/ms %.1f\n", now / 1000u,
                     now % 1000u, (double)cycles_per_ms);
      t0 = now;
      c0 = c1;
    }
  }
}
