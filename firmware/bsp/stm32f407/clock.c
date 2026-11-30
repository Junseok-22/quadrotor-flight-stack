#include "bsp.h"
#include "stm32f4.h"

/* Reset state: HSI 16 MHz, no prescalers. */
static bsp_clocks_t s_clocks = {16000000u, 16000000u, 16000000u, 16000000u, false};
static uint32_t s_reset_flags;

static bool wait_for(volatile uint32_t *reg, uint32_t mask, uint32_t value) {
  for (uint32_t i = 0; i < 200000u; ++i) {
    if ((*reg & mask) == value) return true;
  }
  return false;
}

/* SYSCLK 168 MHz from the 8 MHz crystal: VCO = 8 / M(8) * N(336) = 336 MHz,
 * SYSCLK = VCO / P(2), USB/SDIO = VCO / Q(7) = 48 MHz. AHB 168, APB1 42, APB2 84 MHz.
 * On any timeout the chip stays on HSI and bsp_clocks()->pll reports it. */
void bsp_clock_init(void) {
  s_reset_flags = RCC->CSR;
  RCC->CSR |= RCC_CSR_RMVF;

  RCC->CR |= RCC_CR_HSEON;
  if (!wait_for(&RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY)) return;

  RCC->APB1ENR |= RCC_APB1ENR_PWREN;
  (void)RCC->APB1ENR;
  PWR->CR |= PWR_CR_VOS; /* voltage scale 1, required above 144 MHz */

  /* 5 wait states at 168 MHz / 3.3 V (RM0090 table 10), before raising the clock. */
  FLASH_IF->ACR = 5u | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
  if ((FLASH_IF->ACR & FLASH_ACR_LATENCY_Msk) != 5u) return;

  /* HPRE /1, PPRE1 /4 (101), PPRE2 /2 (100). */
  RCC->CFGR = (RCC->CFGR & ~((0xFu << 4) | (7u << 10) | (7u << 13))) | (5u << 10) | (4u << 13);
  /* PLLM [5:0], PLLN [14:6], PLLP [17:16] (00 = /2), PLLSRC [22] (HSE), PLLQ [27:24];
     the reserved bits keep their reset values. */
  RCC->PLLCFGR = (RCC->PLLCFGR & ~(0x3Fu | (0x1FFu << 6) | (3u << 16) | (1u << 22) | (0xFu << 24))) |
                 8u | (336u << 6) | (1u << 22) | (7u << 24);
  RCC->CR |= RCC_CR_PLLON;
  if (!wait_for(&RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY)) return;

  RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW_Msk) | RCC_CFGR_SW_PLL;
  if (!wait_for(&RCC->CFGR, RCC_CFGR_SWS_Msk, RCC_CFGR_SWS_PLL)) return;

  s_clocks = (bsp_clocks_t){168000000u, 168000000u, 42000000u, 84000000u, true};
}

const bsp_clocks_t *bsp_clocks(void) { return &s_clocks; }

const char *bsp_reset_cause(void) {
  const uint32_t f = s_reset_flags;
  if (f & (1u << 29)) return "independent watchdog";
  if (f & (1u << 30)) return "window watchdog";
  if (f & (1u << 28)) return "software";
  if (f & (1u << 31)) return "low-power";
  if (f & (1u << 27)) return "power-on";
  if (f & (1u << 25)) return "brown-out";
  if (f & (1u << 26)) return "reset pin";
  return "unknown";
}
