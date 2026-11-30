/* STM32F407 startup: vector table, reset handler, fault capture. No vendor code.
 * Interrupt handlers are weak aliases of Default_Handler; define a function with the
 * same name to install one. */
#include <stdint.h>

#include "bsp.h"
#include "stm32f4.h"

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
extern void (*__init_array_start[])(void);
extern void (*__init_array_end[])(void);
int main(void);

void Reset_Handler(void);
void Default_Handler(void);

/* clang-format off */
#define WEAK __attribute__((weak, alias("Default_Handler")))
void NMI_Handler(void) WEAK;          void HardFault_Handler(void);
void MemManage_Handler(void);         void BusFault_Handler(void);
void UsageFault_Handler(void);        void SVC_Handler(void) WEAK;
void DebugMon_Handler(void) WEAK;     void PendSV_Handler(void) WEAK;
void SysTick_Handler(void) WEAK;
void WWDG_IRQHandler(void) WEAK;      void PVD_IRQHandler(void) WEAK;
void TAMP_STAMP_IRQHandler(void) WEAK; void RTC_WKUP_IRQHandler(void) WEAK;
void FLASH_IRQHandler(void) WEAK;     void RCC_IRQHandler(void) WEAK;
void EXTI0_IRQHandler(void) WEAK;     void EXTI1_IRQHandler(void) WEAK;
void EXTI2_IRQHandler(void) WEAK;     void EXTI3_IRQHandler(void) WEAK;
void EXTI4_IRQHandler(void) WEAK;     void DMA1_Stream0_IRQHandler(void) WEAK;
void DMA1_Stream1_IRQHandler(void) WEAK; void DMA1_Stream2_IRQHandler(void) WEAK;
void DMA1_Stream3_IRQHandler(void) WEAK; void DMA1_Stream4_IRQHandler(void) WEAK;
void DMA1_Stream5_IRQHandler(void) WEAK; void DMA1_Stream6_IRQHandler(void) WEAK;
void ADC_IRQHandler(void) WEAK;       void CAN1_TX_IRQHandler(void) WEAK;
void CAN1_RX0_IRQHandler(void) WEAK;  void CAN1_RX1_IRQHandler(void) WEAK;
void CAN1_SCE_IRQHandler(void) WEAK;  void EXTI9_5_IRQHandler(void) WEAK;
void TIM1_BRK_TIM9_IRQHandler(void) WEAK; void TIM1_UP_TIM10_IRQHandler(void) WEAK;
void TIM1_TRG_COM_TIM11_IRQHandler(void) WEAK; void TIM1_CC_IRQHandler(void) WEAK;
void TIM2_IRQHandler(void) WEAK;      void TIM3_IRQHandler(void) WEAK;
void TIM4_IRQHandler(void) WEAK;      void I2C1_EV_IRQHandler(void) WEAK;
void I2C1_ER_IRQHandler(void) WEAK;   void I2C2_EV_IRQHandler(void) WEAK;
void I2C2_ER_IRQHandler(void) WEAK;   void SPI1_IRQHandler(void) WEAK;
void SPI2_IRQHandler(void) WEAK;      void USART1_IRQHandler(void) WEAK;
void USART2_IRQHandler(void) WEAK;    void USART3_IRQHandler(void) WEAK;
void EXTI15_10_IRQHandler(void) WEAK; void RTC_Alarm_IRQHandler(void) WEAK;
void OTG_FS_WKUP_IRQHandler(void) WEAK; void TIM8_BRK_TIM12_IRQHandler(void) WEAK;
void TIM8_UP_TIM13_IRQHandler(void) WEAK; void TIM8_TRG_COM_TIM14_IRQHandler(void) WEAK;
void TIM8_CC_IRQHandler(void) WEAK;   void DMA1_Stream7_IRQHandler(void) WEAK;
void FSMC_IRQHandler(void) WEAK;      void SDIO_IRQHandler(void) WEAK;
void TIM5_IRQHandler(void) WEAK;      void SPI3_IRQHandler(void) WEAK;
void UART4_IRQHandler(void) WEAK;     void UART5_IRQHandler(void) WEAK;
void TIM6_DAC_IRQHandler(void) WEAK;  void TIM7_IRQHandler(void) WEAK;
void DMA2_Stream0_IRQHandler(void) WEAK; void DMA2_Stream1_IRQHandler(void) WEAK;
void DMA2_Stream2_IRQHandler(void) WEAK; void DMA2_Stream3_IRQHandler(void) WEAK;
void DMA2_Stream4_IRQHandler(void) WEAK; void ETH_IRQHandler(void) WEAK;
void ETH_WKUP_IRQHandler(void) WEAK;  void CAN2_TX_IRQHandler(void) WEAK;
void CAN2_RX0_IRQHandler(void) WEAK;  void CAN2_RX1_IRQHandler(void) WEAK;
void CAN2_SCE_IRQHandler(void) WEAK;  void OTG_FS_IRQHandler(void) WEAK;
void DMA2_Stream5_IRQHandler(void) WEAK; void DMA2_Stream6_IRQHandler(void) WEAK;
void DMA2_Stream7_IRQHandler(void) WEAK; void USART6_IRQHandler(void) WEAK;
void I2C3_EV_IRQHandler(void) WEAK;   void I2C3_ER_IRQHandler(void) WEAK;
void OTG_HS_EP1_OUT_IRQHandler(void) WEAK; void OTG_HS_EP1_IN_IRQHandler(void) WEAK;
void OTG_HS_WKUP_IRQHandler(void) WEAK; void OTG_HS_IRQHandler(void) WEAK;
void DCMI_IRQHandler(void) WEAK;      void CRYP_IRQHandler(void) WEAK;
void HASH_RNG_IRQHandler(void) WEAK;  void FPU_IRQHandler(void) WEAK;

typedef void (*vector_t)(void);

/* RM0090 table 61: 16 system exceptions + 82 peripheral interrupts. */
__attribute__((section(".isr_vector"), used))
const vector_t g_vectors[16 + 82] = {
  (vector_t)(uintptr_t)&_estack, Reset_Handler, NMI_Handler, HardFault_Handler,
  MemManage_Handler, BusFault_Handler, UsageFault_Handler, 0, 0, 0, 0,
  SVC_Handler, DebugMon_Handler, 0, PendSV_Handler, SysTick_Handler,
  /*  0 */ WWDG_IRQHandler, PVD_IRQHandler, TAMP_STAMP_IRQHandler, RTC_WKUP_IRQHandler,
  /*  4 */ FLASH_IRQHandler, RCC_IRQHandler, EXTI0_IRQHandler, EXTI1_IRQHandler,
  /*  8 */ EXTI2_IRQHandler, EXTI3_IRQHandler, EXTI4_IRQHandler, DMA1_Stream0_IRQHandler,
  /* 12 */ DMA1_Stream1_IRQHandler, DMA1_Stream2_IRQHandler, DMA1_Stream3_IRQHandler,
  /* 15 */ DMA1_Stream4_IRQHandler, DMA1_Stream5_IRQHandler, DMA1_Stream6_IRQHandler,
  /* 18 */ ADC_IRQHandler, CAN1_TX_IRQHandler, CAN1_RX0_IRQHandler, CAN1_RX1_IRQHandler,
  /* 22 */ CAN1_SCE_IRQHandler, EXTI9_5_IRQHandler, TIM1_BRK_TIM9_IRQHandler,
  /* 25 */ TIM1_UP_TIM10_IRQHandler, TIM1_TRG_COM_TIM11_IRQHandler, TIM1_CC_IRQHandler,
  /* 28 */ TIM2_IRQHandler, TIM3_IRQHandler, TIM4_IRQHandler, I2C1_EV_IRQHandler,
  /* 32 */ I2C1_ER_IRQHandler, I2C2_EV_IRQHandler, I2C2_ER_IRQHandler, SPI1_IRQHandler,
  /* 36 */ SPI2_IRQHandler, USART1_IRQHandler, USART2_IRQHandler, USART3_IRQHandler,
  /* 40 */ EXTI15_10_IRQHandler, RTC_Alarm_IRQHandler, OTG_FS_WKUP_IRQHandler,
  /* 43 */ TIM8_BRK_TIM12_IRQHandler, TIM8_UP_TIM13_IRQHandler,
  /* 45 */ TIM8_TRG_COM_TIM14_IRQHandler, TIM8_CC_IRQHandler, DMA1_Stream7_IRQHandler,
  /* 48 */ FSMC_IRQHandler, SDIO_IRQHandler, TIM5_IRQHandler, SPI3_IRQHandler,
  /* 52 */ UART4_IRQHandler, UART5_IRQHandler, TIM6_DAC_IRQHandler, TIM7_IRQHandler,
  /* 56 */ DMA2_Stream0_IRQHandler, DMA2_Stream1_IRQHandler, DMA2_Stream2_IRQHandler,
  /* 59 */ DMA2_Stream3_IRQHandler, DMA2_Stream4_IRQHandler, ETH_IRQHandler,
  /* 62 */ ETH_WKUP_IRQHandler, CAN2_TX_IRQHandler, CAN2_RX0_IRQHandler, CAN2_RX1_IRQHandler,
  /* 66 */ CAN2_SCE_IRQHandler, OTG_FS_IRQHandler, DMA2_Stream5_IRQHandler,
  /* 69 */ DMA2_Stream6_IRQHandler, DMA2_Stream7_IRQHandler, USART6_IRQHandler,
  /* 72 */ I2C3_EV_IRQHandler, I2C3_ER_IRQHandler, OTG_HS_EP1_OUT_IRQHandler,
  /* 75 */ OTG_HS_EP1_IN_IRQHandler, OTG_HS_WKUP_IRQHandler, OTG_HS_IRQHandler,
  /* 78 */ DCMI_IRQHandler, CRYP_IRQHandler, HASH_RNG_IRQHandler, FPU_IRQHandler,
};
/* clang-format on */

void Reset_Handler(void) {
  /* FPU first: CP10/CP11 full access before any floating-point instruction runs. */
  SCB_CPACR |= 0xFu << 20;
  __asm volatile("dsb\n isb" ::: "memory");

  for (uint32_t *src = &_sidata, *dst = &_sdata; dst < &_edata;) *dst++ = *src++;
  for (uint32_t *dst = &_sbss; dst < &_ebss;) *dst++ = 0;
  SCB->VTOR = (uint32_t)(uintptr_t)g_vectors;

  bsp_clock_init();
  for (void (**f)(void) = __init_array_start; f < __init_array_end; ++f) (*f)();
  (void)main();
  for (;;) {
  }
}

void Default_Handler(void) {
  /* An interrupt fired with no handler installed: report it like a fault. The active
     exception number is ICSR[8:0]. */
  bsp_fault_info_t info = {0};
  info.exception = SCB->ICSR & 0x1FFu;
  bsp_fault_handler(&info);
}

/* Faults: find the stacked frame (MSP or PSP, from EXC_RETURN bit 2) and hand it on. */
__attribute__((naked)) void HardFault_Handler(void) {
  __asm volatile(
      "tst lr, #4      \n"
      "ite eq          \n"
      "mrseq r0, msp   \n"
      "mrsne r0, psp   \n"
      "mov r1, lr      \n"
      "b bsp_fault_entry\n");
}

void MemManage_Handler(void) __attribute__((alias("HardFault_Handler")));
void BusFault_Handler(void) __attribute__((alias("HardFault_Handler")));
void UsageFault_Handler(void) __attribute__((alias("HardFault_Handler")));

__attribute__((used)) void bsp_fault_entry(const uint32_t *frame, uint32_t exc_return) {
  bsp_fault_info_t info;
  info.exception = SCB->ICSR & 0x1FFu;
  info.r0 = frame[0];
  info.r1 = frame[1];
  info.r2 = frame[2];
  info.r3 = frame[3];
  info.r12 = frame[4];
  info.lr = frame[5];
  info.pc = frame[6];
  info.xpsr = frame[7];
  info.exc_return = exc_return;
  info.cfsr = SCB->CFSR;
  info.hfsr = SCB->HFSR;
  info.mmfar = SCB->MMFAR;
  info.bfar = SCB->BFAR;
  bsp_fault_handler(&info);
}

/* Default: stop here (a debugger shows info). The application overrides this to report. */
__attribute__((weak)) void bsp_fault_handler(const bsp_fault_info_t *info) {
  (void)info;
  for (;;) {
  }
}
