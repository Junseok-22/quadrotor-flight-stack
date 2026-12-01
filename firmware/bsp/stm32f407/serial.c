#include "serial.h"

#include "uart.h"

#define WAIT_LIMIT 100000u

static inline uint32_t irq_save(void) {
  uint32_t primask;
  __asm volatile("mrs %0, primask\n cpsid i" : "=r"(primask)::"memory");
  return primask;
}
static inline void irq_restore(uint32_t primask) { __asm volatile("msr primask, %0" ::"r"(primask) : "memory"); }

/* Mask interrupts of priority `prio` and below (4 priority bits); returns the old BASEPRI. */
static inline uint32_t basepri_raise(uint8_t prio) {
  uint32_t old;
  __asm volatile("mrs %0, basepri" : "=r"(old)::"memory");
  const uint32_t v = (uint32_t)prio << 4;
  __asm volatile("msr basepri_max, %0" ::"r"(v) : "memory");
  return old;
}
static inline void basepri_restore(uint32_t old) { __asm volatile("msr basepri, %0" ::"r"(old) : "memory"); }

static volatile uint32_t *flag_reg(dma_t *dma, unsigned stream, bool clear) {
  if (clear) return stream < 4u ? &dma->LIFCR : &dma->HIFCR;
  return stream < 4u ? &dma->LISR : &dma->HISR;
}

static void stream_stop(dma_t *dma, unsigned n) {
  dma->S[n].CR &= ~DMA_SxCR_EN;
  for (uint32_t i = 0; i < WAIT_LIMIT && (dma->S[n].CR & DMA_SxCR_EN); ++i) {
  }
  *flag_reg(dma, n, true) = DMA_ALL_FLAGS << dma_flag_shift(n);
}

static void nvic_enable(unsigned irq, unsigned priority) {
  NVIC_IPR[irq] = (uint8_t)(priority << 4);
  NVIC_ISER[irq >> 5] = 1u << (irq & 31u);
}

/* Start sending the next contiguous run, if idle. Interrupts must be masked (or this is
 * the TX interrupt itself). */
static void tx_kick(serial_t *s) {
  if (s->tx_inflight != 0 || s->panic) return;
  const uint8_t *p;
  const uint32_t n = ringbuf_peek_contiguous(&s->txq, &p);
  if (n == 0) return;
  dma_stream_t *st = &s->dma->S[s->tx_stream];
  stream_stop(s->dma, s->tx_stream);
  s->tx_inflight = n;
  st->PAR = (uint32_t)(uintptr_t)&s->usart->DR;
  st->M0AR = (uint32_t)(uintptr_t)p;
  st->NDTR = n;
  st->FCR = 0; /* direct mode */
  __asm volatile("dmb" ::: "memory"); /* the bytes are in RAM before the DMA reads them */
  st->CR = (s->channel << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_MINC | DMA_SxCR_DIR_M2P |
           DMA_SxCR_TCIE | DMA_SxCR_TEIE | DMA_SxCR_EN;
}

void serial_init(serial_t *s, const serial_config_t *c) {
  s->usart = c->usart;
  s->dma = c->dma;
  s->tx_stream = c->tx_stream;
  s->channel = c->channel;
  (void)ringbuf_init(&s->txq, c->tx_buf, c->tx_size);
  (void)ringbuf_init(&s->rxq, c->rx_buf, c->rx_size);
  s->tx_inflight = 0;
  s->tx_errors = s->rx_overruns = 0;
  s->rx_hook = c->rx_hook;
  s->rx_hook_ctx = c->rx_hook_ctx;
  s->single_producer = c->single_producer;
  s->write_mask_priority = c->write_mask_priority;
  s->panic = false;

  RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN; /* both USART TX streams used here are on DMA1 */
  (void)RCC->AHB1ENR;
  s->usart->CR3 |= USART_CR3_DMAT;
  s->usart->CR1 |= USART_CR1_RXNEIE;
  nvic_enable(c->tx_dma_irq, c->irq_priority);
  nvic_enable(c->usart_irq, c->irq_priority);
}

size_t serial_write(serial_t *s, const void *data, size_t n) {
  if (s->panic) {
    uart_write(s->usart, (const char *)data, n);
    return n;
  }
  if (s->single_producer) {
    /* The ring is single-producer/single-consumer: the copy needs no lock. Masking it
       would hold off the receive interrupt for the whole copy: at 2 Mbaud a byte
       arrives every 5 us, and a 140-byte frame takes longer than that to copy. */
    const uint32_t w = ringbuf_write(&s->txq, (const uint8_t *)data, (uint32_t)n);
    const uint32_t pm = irq_save();
    tx_kick(s);
    irq_restore(pm);
    return w;
  }
  if (s->write_mask_priority != 0u) {
    /* Writers excluded from each other (no task switch, no lower-priority ISR), higher
       interrupts left running; only starting the DMA masks everything. */
    const uint32_t bp = basepri_raise(s->write_mask_priority);
    const uint32_t w = ringbuf_write(&s->txq, (const uint8_t *)data, (uint32_t)n);
    const uint32_t pm = irq_save();
    tx_kick(s);
    irq_restore(pm);
    basepri_restore(bp);
    return w;
  }
  const uint32_t pm = irq_save();
  const uint32_t w = ringbuf_write(&s->txq, (const uint8_t *)data, (uint32_t)n);
  tx_kick(s);
  irq_restore(pm);
  return w;
}

void serial_tx_dma_isr(serial_t *s) {
  const unsigned shift = dma_flag_shift(s->tx_stream);
  const uint32_t flags = (*flag_reg(s->dma, s->tx_stream, false) >> shift) & DMA_ALL_FLAGS;
  *flag_reg(s->dma, s->tx_stream, true) = flags << shift;
  if (flags & (DMA_TEIF | DMA_TCIF)) {
    if (flags & DMA_TEIF) s->tx_errors = s->tx_errors + 1u; /* drop the run, don't retry forever */
    ringbuf_consume(&s->txq, s->tx_inflight);
    s->tx_inflight = 0;
  }
  tx_kick(s);
}

void serial_usart_isr(serial_t *s) {
  const uint32_t sr = s->usart->SR;
  if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
    const uint8_t b = (uint8_t)s->usart->DR; /* reading SR then DR also clears ORE */
    if (sr & USART_SR_ORE) s->rx_overruns = s->rx_overruns + 1u;
    (void)ringbuf_write(&s->rxq, &b, 1); /* full: counted in rxq.dropped */
    if (s->rx_hook) s->rx_hook(b, s->rx_hook_ctx);
  }
}

uint32_t serial_tx_pending(const serial_t *s) { return ringbuf_used(&s->txq); }

size_t serial_read(serial_t *s, void *out, size_t max) {
  return ringbuf_read(&s->rxq, (uint8_t *)out, (uint32_t)max);
}

void serial_panic(serial_t *s) {
  if (s->panic) return;
  stream_stop(s->dma, s->tx_stream);
  s->panic = true;
  if (s->tx_inflight != 0) {
    /* Whatever the stream did not get to is still in the ring: account for what it sent. */
    const uint32_t left = s->dma->S[s->tx_stream].NDTR;
    ringbuf_consume(&s->txq, s->tx_inflight - (left <= s->tx_inflight ? left : 0u));
    s->tx_inflight = 0;
  }
  uint8_t buf[32];
  uint32_t n;
  while ((n = ringbuf_read(&s->txq, buf, sizeof buf)) > 0) uart_write(s->usart, (const char *)buf, n);
  uart_flush(s->usart);
}
