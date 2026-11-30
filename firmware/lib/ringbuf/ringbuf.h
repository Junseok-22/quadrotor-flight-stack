#ifndef RINGBUF_H
#define RINGBUF_H
/* Single-producer / single-consumer byte ring.
 *
 * head counts bytes ever written and tail bytes ever consumed (free-running uint32, so
 * used = head - tail even across wrap-around); the capacity is a power of two and the
 * position in the buffer is index & (size - 1). Each index is written by one side only,
 * so one producer and one consumer (e.g. a task and an ISR) need no lock; release and
 * acquire fences order the data against the index updates.
 *
 * Writes are all-or-nothing (a log line is queued whole or dropped and counted), and the
 * consumer can take the longest contiguous run in place, which is what a DMA transfer
 * reading straight out of the buffer needs. Portable C, unit-tested on the host. */
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint8_t *buf;
  uint32_t size; /* power of two */
  volatile uint32_t head, tail;
  uint32_t dropped; /* bytes refused because the ring was full */
} ringbuf_t;

/* Returns false if size is not a power of two. */
bool ringbuf_init(ringbuf_t *r, uint8_t *storage, uint32_t size);
uint32_t ringbuf_used(const ringbuf_t *r);
uint32_t ringbuf_free(const ringbuf_t *r);

/* Producer: queue all n bytes, or none (counted in dropped). Returns n or 0. */
uint32_t ringbuf_write(ringbuf_t *r, const uint8_t *data, uint32_t n);

/* Consumer: copy out up to max bytes. */
uint32_t ringbuf_read(ringbuf_t *r, uint8_t *out, uint32_t max);
/* Consumer, zero-copy: the longest readable run that is contiguous in memory... */
uint32_t ringbuf_peek_contiguous(const ringbuf_t *r, const uint8_t **ptr);
/* ...released once it has been used. */
void ringbuf_consume(ringbuf_t *r, uint32_t n);

#ifdef __cplusplus
}
#endif

#endif /* RINGBUF_H */
