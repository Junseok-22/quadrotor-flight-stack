#include "bridge.h"

#include <string.h>

#include "bsp.h"
#include "qr_traj.h"
#include "queue.h"
#include "serial.h"
#include "systime.h"
#include "uart.h"

#define BAUD 2000000u           /* 121 B per ms both ways = 1.2 Mbit/s of 2 */
#define TX_SIZE 1024u
#define RX_SIZE 1024u
#define USART3_TX_DMA_IRQ 14u   /* DMA1 stream 3 (USART3_TX, channel 4) */
#define USART3_IRQ 39u
/* configMAX_SYSCALL_INTERRUPT_PRIORITY's level (5), the highest that may call FreeRTOS (the
   hook does): above the console's writes (which mask 6-15), so a long log line never
   holds off a received byte. */
#define IRQ_PRIORITY 5u
#define TASK_PRIORITY 7u        /* above the rate loop: a frame is decoded the moment it lands */
#define TASK_STACK 512u
#define ACTIVE_TICKS 100u

static uint8_t s_tx[TX_SIZE], s_rx[RX_SIZE];
static serial_t s_link;
static StaticTask_t s_tcb;
static StackType_t s_stack[TASK_STACK];
static TaskHandle_t s_task, s_rate_task;
static QueueHandle_t s_box;
static bridge_decoder_t s_dec;
static volatile TickType_t s_last_rx_tick;
static volatile bool s_seen;
static volatile uint32_t s_seq_gaps, s_frames_tx, s_motor_seq;
static volatile uint32_t s_frame_start, s_delim_at, s_rx_frame_max, s_wake_max;
static volatile bool s_in_frame;

typedef struct {
  bridge_sensor_t sensor;
  uint32_t arrival;
} latest_t;

/* Uploaded trajectory: assembled in the buffer the position loop isn't reading, then
   published by one index store (no queue: a 1.6 kB copy inside a kernel critical section
   would hold off the bridge's own receive interrupt). */
static qr_traj_t s_traj[2];
static volatile int32_t s_traj_ready = -1; /* buffer to fly; -1: none */
static volatile uint32_t s_traj_uploads, s_traj_errors;

static void on_traj(const bridge_traj_t *m) {
  const int32_t w = s_traj_ready == 0 ? 1 : 0;
  qr_traj_t *t = &s_traj[w];
  if (m->index == 0) t->n = 0;
  if (m->index != t->n || m->count > QR_TRAJ_MAX_SEG || m->index >= m->count || !(m->duration > 0.0f)) {
    t->n = 0; /* out of order or malformed: drop the upload */
    s_traj_errors = s_traj_errors + 1u;
    return;
  }
  t->seg[m->index].duration = m->duration;
  memcpy(t->seg[m->index].c, m->c, sizeof t->seg[m->index].c);
  t->n = (uint8_t)(m->index + 1u);
  t->periodic = (m->flags & BRIDGE_TRAJ_PERIODIC) != 0;
  if (t->n == m->count) {
    s_traj_ready = w;
    s_traj_uploads = s_traj_uploads + 1u;
  }
}

const qr_traj_t *bridge_trajectory(void) {
  const int32_t i = s_traj_ready;
  return i < 0 ? 0 : &s_traj[i];
}

void DMA1_Stream3_IRQHandler(void) { serial_tx_dma_isr(&s_link); }
void USART3_IRQHandler(void) { serial_usart_isr(&s_link); }

static void rx_hook(uint8_t byte, void *ctx) {
  (void)ctx;
  const uint32_t now = systime_cycles();
  if (byte != 0) {
    if (!s_in_frame) {
      s_in_frame = true;
      s_frame_start = now;
    }
    return;
  }
  /* Delimiter: wake the task only at frame boundaries. */
  if (s_in_frame && now - s_frame_start > s_rx_frame_max) s_rx_frame_max = now - s_frame_start;
  s_in_frame = false;
  s_delim_at = now;
  BaseType_t woken = pdFALSE;
  vTaskNotifyGiveFromISR(s_task, &woken);
  portYIELD_FROM_ISR(woken);
}

static void bridge_task(void *arg) {
  (void)arg;
  uint32_t last_seq = 0;
  bool have_seq = false;
  for (;;) {
    (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    uint8_t buf[64];
    size_t n;
    while ((n = serial_read(&s_link, buf, sizeof buf)) > 0) {
      for (size_t i = 0; i < n; ++i) {
        bridge_msg_t msg;
        if (!bridge_decoder_push(&s_dec, buf[i], &msg)) continue;
        if (msg.type == BRIDGE_MSG_TRAJ) {
          on_traj(&msg.u.traj);
          continue;
        }
        if (msg.type != BRIDGE_MSG_SENSOR) continue;
        if (have_seq && msg.u.sensor.seq != last_seq + 1u) s_seq_gaps = s_seq_gaps + 1u;
        last_seq = msg.u.sensor.seq;
        have_seq = true;
        latest_t l;
        l.sensor = msg.u.sensor;
        l.arrival = systime_cycles();
        if (l.arrival - s_delim_at > s_wake_max) s_wake_max = l.arrival - s_delim_at;
        (void)xQueueOverwrite(s_box, &l);
        s_last_rx_tick = xTaskGetTickCount();
        s_seen = true;
        if (s_rate_task) xTaskNotifyGive(s_rate_task);
      }
    }
  }
}

void bridge_start(TaskHandle_t rate_task) {
  s_rate_task = rate_task;
  bridge_decoder_init(&s_dec);
  static StaticQueue_t ctl;
  static uint8_t storage[sizeof(latest_t)];
  s_box = xQueueCreateStatic(1, sizeof(latest_t), storage, &ctl);

  bsp_bridge_uart_init();
  uart_init(USART3, bsp_clocks()->pclk1_hz, BAUD);
  const serial_config_t cfg = {USART3, DMA1,   3u,    4u,      USART3_TX_DMA_IRQ, USART3_IRQ, IRQ_PRIORITY,
                               s_tx,   s_rx,   TX_SIZE, RX_SIZE, rx_hook,           0,          true,   0};
  s_task = xTaskCreateStatic(bridge_task, "bridge", TASK_STACK, 0, TASK_PRIORITY, s_stack, &s_tcb);
  serial_init(&s_link, &cfg); /* interrupts on only once the task exists */
}

bool bridge_active(void) { return s_seen && (xTaskGetTickCount() - s_last_rx_tick) < ACTIVE_TICKS; }

bool bridge_latest(bridge_sensor_t *out, uint32_t *arrival_cycles) {
  latest_t l;
  if (!s_box || xQueuePeek(s_box, &l, 0) != pdTRUE) return false;
  *out = l.sensor;
  if (arrival_cycles) *arrival_cycles = l.arrival;
  return true;
}

void bridge_send_motor(uint32_t sensor_seq, const float rotor_cmd[4], uint8_t flags) {
  bridge_motor_t m;
  m.seq = s_motor_seq;
  s_motor_seq = s_motor_seq + 1u;
  m.sensor_seq = sensor_seq;
  memcpy(m.rotor_cmd, rotor_cmd, sizeof m.rotor_cmd);
  m.flags = flags;
  uint8_t frame[BRIDGE_MAX_FRAME];
  const size_t n = bridge_encode_motor(&m, frame, sizeof frame);
  if (serial_write(&s_link, frame, n) == n) s_frames_tx = s_frames_tx + 1u;
}

void bridge_send_telem(const bridge_telem_t *t) {
  uint8_t frame[BRIDGE_MAX_FRAME];
  const size_t n = bridge_encode_telem(t, frame, sizeof frame);
  (void)serial_write(&s_link, frame, n);
}

void bridge_get_stats(bridge_stats_t *s) {
  s->frames_rx = s_dec.frames;
  s->crc_errors = s_dec.crc_errors;
  s->bad_frames = s_dec.bad_frames;
  s->overflows = s_dec.overflows;
  s->rx_dropped = s_link.rxq.dropped;
  s->uart_overruns = s_link.rx_overruns;
  s->traj_uploads = s_traj_uploads;
  s->traj_errors = s_traj_errors;
  s->seq_gaps = s_seq_gaps;
  s->frames_tx = s_frames_tx;
  s->tx_dropped_bytes = s_link.txq.dropped;
  const uint32_t per_us = bsp_clocks()->hclk_hz / 1000000u;
  s->rx_frame_us_max = s_rx_frame_max / per_us;
  s->wake_us_max = s_wake_max / per_us;
}
