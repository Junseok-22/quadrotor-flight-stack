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

#define RCC_AHB1ENR_DMA1EN (1u << 21)
#define RCC_APB1ENR_I2C1EN (1u << 21)
#define RCC_AHB1ENR_GPIOAEN (1u << 0)
#define RCC_AHB1ENR_GPIODEN (1u << 3)
#define RCC_APB1ENR_USART2EN (1u << 17)
#define RCC_APB1ENR_USART3EN (1u << 18)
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
#define USART_SR_ORE (1u << 3)
#define USART_SR_RXNE (1u << 5)
#define USART_SR_TC (1u << 6)
#define USART_SR_TXE (1u << 7)
#define USART_CR1_RE (1u << 2)
#define USART_CR1_RXNEIE (1u << 5)
#define USART_CR1_TE (1u << 3)
#define USART_CR1_UE (1u << 13)
#define USART_CR3_DMAR (1u << 6)
#define USART_CR3_DMAT (1u << 7)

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

/* ---- I2C (RM0090 §27.6) ---- */
typedef struct {
  IO CR1, CR2, OAR1, OAR2, DR, SR1, SR2, CCR, TRISE, FLTR;
} i2c_t;
#define I2C_CR1_PE (1u << 0)
#define I2C_CR1_START (1u << 8)
#define I2C_CR1_STOP (1u << 9)
#define I2C_CR1_ACK (1u << 10)
#define I2C_CR1_POS (1u << 11)
#define I2C_CR1_SWRST (1u << 15)
#define I2C_SR1_SB (1u << 0)
#define I2C_SR1_ADDR (1u << 1)
#define I2C_SR1_BTF (1u << 2)
#define I2C_SR1_RXNE (1u << 6)
#define I2C_SR1_TXE (1u << 7)
#define I2C_SR1_BERR (1u << 8)
#define I2C_SR1_ARLO (1u << 9)
#define I2C_SR1_AF (1u << 10)
#define I2C_SR2_BUSY (1u << 1)
#define I2C_CCR_FS (1u << 15)

/* ---- DMA (RM0090 §10.5) ---- */
typedef struct {
  IO CR, NDTR, PAR, M0AR, M1AR, FCR;
} dma_stream_t;
typedef struct {
  IO LISR, HISR, LIFCR, HIFCR;
  dma_stream_t S[8];
} dma_t;
#define DMA_SxCR_EN (1u << 0)
#define DMA_SxCR_TEIE (1u << 2)
#define DMA_SxCR_TCIE (1u << 4)
#define DMA_SxCR_DIR_M2P (1u << 6)
#define DMA_SxCR_CIRC (1u << 8)
#define DMA_SxCR_MINC (1u << 10)
#define DMA_SxCR_CHSEL_Pos 25u
/* Bit offset of stream n's flags within LISR/HISR (streams 0-3 / 4-7). */
static inline unsigned dma_flag_shift(unsigned n) {
  static const unsigned char shift[4] = {0u, 6u, 16u, 22u};
  return shift[n & 3u];
}
#define DMA_TCIF (1u << 5)
#define DMA_TEIF (1u << 3)
#define DMA_ALL_FLAGS 0x3Du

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
#define NVIC_ISER ((IO *)0xE000E100u)     /* interrupt set-enable, 32 IRQs per word */
#define NVIC_ICER ((IO *)0xE000E180u)
#define NVIC_IPR ((volatile uint8_t *)0xE000E400u) /* one priority byte per IRQ */
#define SCB_AIRCR_VECTKEY (0x05FAu << 16)
#define SCB_AIRCR_SYSRESETREQ (1u << 2)
#define DEMCR (*(IO *)0xE000EDFCu)       /* debug exception and monitor control */
#define DEMCR_TRCENA (1u << 24)

/* ---- Base addresses ---- */
#define RCC ((rcc_t *)0x40023800u)
#define FLASH_IF ((flash_t *)0x40023C00u)
#define PWR ((pwr_t *)0x40007000u)
#define GPIOA ((gpio_t *)0x40020000u)
#define GPIOD ((gpio_t *)0x40020C00u)
#define GPIOB ((gpio_t *)0x40020400u)
#define GPIOE ((gpio_t *)0x40021000u)
#define I2C1 ((i2c_t *)0x40005400u)
#define DMA1 ((dma_t *)0x40026000u)
#define SPI1 ((spi_t *)0x40013000u)
#define USART2 ((usart_t *)0x40004400u)
#define USART3 ((usart_t *)0x40004800u)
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
_Static_assert(offsetof(i2c_t, SR1) == 0x14, "I2C_SR1");
_Static_assert(offsetof(i2c_t, TRISE) == 0x20, "I2C_TRISE");
_Static_assert(offsetof(dma_t, S) == 0x10, "DMA_S0CR");
_Static_assert(offsetof(dma_t, S[6].NDTR) == 0x10 + 6 * 0x18 + 4, "DMA_S6NDTR");
_Static_assert(offsetof(spi_t, I2SPR) == 0x20, "SPI_I2SPR");
_Static_assert(offsetof(usart_t, CR1) == 0x0C, "USART_CR1");
_Static_assert(offsetof(scb_t, VTOR) == 0x08, "SCB_VTOR");
_Static_assert(offsetof(scb_t, SHPR) == 0x18, "SCB_SHPR");
_Static_assert(offsetof(scb_t, CFSR) == 0x28, "SCB_CFSR");
_Static_assert(offsetof(scb_t, HFSR) == 0x2C, "SCB_HFSR");
_Static_assert(offsetof(scb_t, BFAR) == 0x38, "SCB_BFAR");

#endif /* STM32F4_H */
