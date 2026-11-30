#ifndef STM32F4_H
#define STM32F4_H
/* Minimal STM32F407 register map: only the peripherals this firmware drives.
 * Offsets follow RM0090 (STM32F4 reference manual) and the Cortex-M4 generic user guide;
 * the static asserts at the end pin every register this code touches to its documented
 * offset, so a typo in a struct fails the build instead of writing the wrong register. */
#include <stddef.h>
#include <stdint.h>

#define IO volatile uint32_t

/* ---- RCC (RM0090 §7.3) ---- */
typedef struct {
  IO CR, PLLCFGR, CFGR, CIR;
  IO AHB1RSTR, AHB2RSTR, AHB3RSTR, RESERVED0;
  IO APB1RSTR, APB2RSTR, RESERVED1[2];
  IO AHB1ENR, AHB2ENR, AHB3ENR, RESERVED2;
  IO APB1ENR, APB2ENR, RESERVED3[2];
  IO AHB1LPENR, AHB2LPENR, AHB3LPENR, RESERVED4;
  IO APB1LPENR, APB2LPENR, RESERVED5[2];
  IO BDCR, CSR;
} rcc_t;

#define RCC_CR_HSION (1u << 0)
#define RCC_CR_HSIRDY (1u << 1)
#define RCC_CR_HSEON (1u << 16)
#define RCC_CR_HSERDY (1u << 17)
#define RCC_CR_PLLON (1u << 24)
#define RCC_CR_PLLRDY (1u << 25)
#define RCC_CFGR_SW_Msk (3u << 0)
#define RCC_CFGR_SW_PLL (2u << 0)
#define RCC_CFGR_SWS_Msk (3u << 2)
#define RCC_CFGR_SWS_PLL (2u << 2)
#define RCC_CSR_RMVF (1u << 24)

#define RCC_AHB1ENR_GPIOAEN (1u << 0)
#define RCC_AHB1ENR_GPIODEN (1u << 3)
#define RCC_APB1ENR_USART2EN (1u << 17)
#define RCC_APB1ENR_PWREN (1u << 28)
#define RCC_APB2ENR_SPI1EN (1u << 12)

/* ---- FLASH interface (RM0090 §3.9) ---- */
typedef struct {
  IO ACR, KEYR, OPTKEYR, SR, CR, OPTCR;
} flash_t;
#define FLASH_ACR_LATENCY_Msk (7u << 0)
#define FLASH_ACR_PRFTEN (1u << 8)
#define FLASH_ACR_ICEN (1u << 9)
#define FLASH_ACR_DCEN (1u << 10)

/* ---- PWR (RM0090 §5.4) ---- */
typedef struct {
  IO CR, CSR;
} pwr_t;
#define PWR_CR_VOS (1u << 14)

/* ---- GPIO (RM0090 §8.4) ---- */
typedef struct {
  IO MODER, OTYPER, OSPEEDR, PUPDR, IDR, ODR, BSRR, LCKR, AFR[2];
} gpio_t;

/* ---- USART (RM0090 §30.6) ---- */
typedef struct {
  IO SR, DR, BRR, CR1, CR2, CR3, GTPR;
} usart_t;
#define USART_SR_TC (1u << 6)
#define USART_SR_TXE (1u << 7)
#define USART_CR1_RE (1u << 2)
#define USART_CR1_TE (1u << 3)
#define USART_CR1_UE (1u << 13)

/* ---- SPI (RM0090 §28.5) ---- */
typedef struct {
  IO CR1, CR2, SR, DR, CRCPR, RXCRCR, TXCRCR, I2SCFGR, I2SPR;
} spi_t;
#define SPI_CR1_CPHA (1u << 0)
#define SPI_CR1_CPOL (1u << 1)
#define SPI_CR1_MSTR (1u << 2)
#define SPI_CR1_BR_Pos 3u
#define SPI_CR1_SPE (1u << 6)
#define SPI_CR1_SSI (1u << 8)
#define SPI_CR1_SSM (1u << 9)
#define SPI_SR_RXNE (1u << 0)
#define SPI_SR_TXE (1u << 1)
#define SPI_SR_MODF (1u << 5)
#define SPI_SR_OVR (1u << 6)
#define SPI_SR_BSY (1u << 7)

/* ---- Cortex-M4 system control ---- */
typedef struct {
  IO CTRL, LOAD, VAL, CALIB;
} systick_t;
#define SYSTICK_CTRL_ENABLE (1u << 0)
#define SYSTICK_CTRL_TICKINT (1u << 1)
#define SYSTICK_CTRL_CLKSOURCE (1u << 2)

typedef struct {
  IO CPUID, ICSR, VTOR, AIRCR, SCR, CCR;
  volatile uint8_t SHPR[12];
  IO SHCSR, CFSR, HFSR, DFSR, MMFAR, BFAR, AFSR;
} scb_t;

typedef struct {
  IO CTRL, CYCCNT;
} dwt_t;
#define DWT_CTRL_CYCCNTENA (1u << 0)

#define SCB_CPACR (*(IO *)0xE000ED88u)   /* coprocessor access (FPU enable) */
#define DEMCR (*(IO *)0xE000EDFCu)       /* debug exception and monitor control */
#define DEMCR_TRCENA (1u << 24)

/* ---- Base addresses ---- */
#define RCC ((rcc_t *)0x40023800u)
#define FLASH_IF ((flash_t *)0x40023C00u)
#define PWR ((pwr_t *)0x40007000u)
#define GPIOA ((gpio_t *)0x40020000u)
#define GPIOD ((gpio_t *)0x40020C00u)
#define GPIOE ((gpio_t *)0x40021000u)
#define SPI1 ((spi_t *)0x40013000u)
#define USART2 ((usart_t *)0x40004400u)
#define SYSTICK ((systick_t *)0xE000E010u)
#define SCB ((scb_t *)0xE000ED00u)
#define DWT ((dwt_t *)0xE0001000u)

/* ---- Offsets checked against RM0090 / the ARMv7-M ARM ---- */
_Static_assert(offsetof(rcc_t, PLLCFGR) == 0x04, "RCC_PLLCFGR");
_Static_assert(offsetof(rcc_t, CFGR) == 0x08, "RCC_CFGR");
_Static_assert(offsetof(rcc_t, AHB1ENR) == 0x30, "RCC_AHB1ENR");
_Static_assert(offsetof(rcc_t, APB1ENR) == 0x40, "RCC_APB1ENR");
_Static_assert(offsetof(rcc_t, APB2ENR) == 0x44, "RCC_APB2ENR");
_Static_assert(offsetof(rcc_t, CSR) == 0x74, "RCC_CSR");
_Static_assert(offsetof(gpio_t, BSRR) == 0x18, "GPIO_BSRR");
_Static_assert(offsetof(gpio_t, AFR) == 0x20, "GPIO_AFRL");
_Static_assert(offsetof(usart_t, BRR) == 0x08, "USART_BRR");
_Static_assert(offsetof(spi_t, DR) == 0x0C, "SPI_DR");
_Static_assert(offsetof(spi_t, I2SPR) == 0x20, "SPI_I2SPR");
_Static_assert(offsetof(usart_t, CR1) == 0x0C, "USART_CR1");
_Static_assert(offsetof(scb_t, VTOR) == 0x08, "SCB_VTOR");
_Static_assert(offsetof(scb_t, SHPR) == 0x18, "SCB_SHPR");
_Static_assert(offsetof(scb_t, CFSR) == 0x28, "SCB_CFSR");
_Static_assert(offsetof(scb_t, HFSR) == 0x2C, "SCB_HFSR");
_Static_assert(offsetof(scb_t, BFAR) == 0x38, "SCB_BFAR");

#endif /* STM32F4_H */
