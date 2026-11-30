#include "ringbuf.h"

#include <string.h>

#define RELEASE() __atomic_thread_fence(__ATOMIC_RELEASE)
#define ACQUIRE() __atomic_thread_fence(__ATOMIC_ACQUIRE)

bool ringbuf_init(ringbuf_t *r, uint8_t *storage, uint32_t size) {
  memset(r, 0, sizeof *r);
  if (size == 0 || (size & (size - 1u)) != 0) return false;
  r->buf = storage;
  r->size = size;
  return true;
}

uint32_t ringbuf_used(const ringbuf_t *r) { return r->head - r->tail; }
uint32_t ringbuf_free(const ringbuf_t *r) { return r->size - (r->head - r->tail); }

uint32_t ringbuf_write(ringbuf_t *r, const uint8_t *data, uint32_t n) {
  const uint32_t head = r->head;
  ACQUIRE(); /* see the consumer's latest tail before reusing its space */
  if (n > r->size - (head - r->tail)) {
    r->dropped += n;
    return 0;
  }
  const uint32_t at = head & (r->size - 1u), first = r->size - at < n ? r->size - at : n;
  memcpy(r->buf + at, data, first);
  memcpy(r->buf, data + first, n - first);
  RELEASE(); /* data before the index that publishes it */
  r->head = head + n;
  return n;
}

uint32_t ringbuf_peek_contiguous(const ringbuf_t *r, const uint8_t **ptr) {
  const uint32_t tail = r->tail, used = r->head - tail;
  ACQUIRE();
  const uint32_t at = tail & (r->size - 1u), to_end = r->size - at;
  *ptr = r->buf + at;
  return used < to_end ? used : to_end;
}

void ringbuf_consume(ringbuf_t *r, uint32_t n) {
  RELEASE(); /* finished with the bytes before handing their space back */
  r->tail = r->tail + n;
}

uint32_t ringbuf_read(ringbuf_t *r, uint8_t *out, uint32_t max) {
  uint32_t total = 0;
  while (total < max) {
    const uint8_t *p;
    uint32_t n = ringbuf_peek_contiguous(r, &p);
    if (n == 0) break;
    if (n > max - total) n = max - total;
    memcpy(out + total, p, n);
    ringbuf_consume(r, n);
    total += n;
  }
  return total;
}
