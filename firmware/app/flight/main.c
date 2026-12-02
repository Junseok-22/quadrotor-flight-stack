/* Flight firmware: FreeRTOS with the rate / attitude / position loops (flight_loops.c)
 * and a low-priority telemetry task that reports, once a second, each loop's timing
 * (period, jitter, release latency, execution time; from the DWT cycle counter), the
 * CPU time per task and the stack headroom.
 *
 * The user button turns on a deliberate disturbance: a background task that holds a
 * 50 us critical section across every 10th tick. The timing report must show it (a test
 * of the instrumentation, not of the flight code). */
#include <inttypes.h>
#include <stdbool.h>
#include <string.h>

#include "FreeRTOS.h"
#include "app.h"
#include "bridge.h"
#include "bsp.h"
#include "cli.h"
#include "console.h"
#include "estimator.h"
#include "flight_loops.h"
#include "lsm6dso.h"
#include "qr_ctrl.h"
#include "qr_geom.h"
#include "qr_pos.h"
#include "systime.h"
#include "task.h"

#ifndef FW_VERSION
#define FW_VERSION "unknown"
#endif

#define TELEM_STACK 768u
#define STRESS_STACK 128u
#define MAX_TASKS 12u
#define STRESS_LEAD_US 20u /* critical section starts this long before a tick ... */
#define STRESS_HOLD_US 50u /* ... and lasts this long, so the tick is ~30 us late */

static StaticTask_t s_telem_tcb, s_stress_tcb;
static StackType_t s_telem_stack[TELEM_STACK], s_stress_stack[STRESS_STACK];
static volatile bool s_stress;
static lsm6dso_t s_imu;
static lps25hb_t s_baro;
static bool s_imu_ok, s_baro_ok;

void app_set_stress(bool on) { s_stress = on; }
bool app_stress(void) { return s_stress; }

void app_print_sensors(void) {
  lsm6dso_sample_t imu;
  if (s_imu_ok && flight_loops_imu_sample(&imu)) {
    const float r2d = 57.29577951f, g0 = 9.80665f;
    console_printf("imu  gyro %.2f %.2f %.2f dps  accel %.3f %.3f %.3f g  temp %.1f C  reads %" PRIu32
                   " errors %" PRIu32 "\n",
                   (double)(imu.gyro[0] * r2d), (double)(imu.gyro[1] * r2d), (double)(imu.gyro[2] * r2d),
                   (double)(imu.accel[0] / g0), (double)(imu.accel[1] / g0), (double)(imu.accel[2] / g0),
                   (double)imu.temp_c, s_imu.reads, s_imu.errors);
  } else if (!s_imu_ok) {
    console_puts("imu  offline\n");
  }
  baro_out_t b;
  if (s_baro_ok && flight_loops_baro_sample(&b)) {
    console_printf("baro  pressure %.2f hPa  temp %.2f C  alt %.2f m  reads %" PRIu32 " errors %" PRIu32 "\n",
                   (double)(b.s.pressure_pa / 100.0f), (double)b.s.temp_c, (double)b.altitude_m,
                   s_baro.reads, s_baro.errors);
  } else if (!s_baro_ok) {
    console_puts("baro  offline\n");
  }
}

static void print_bridge(void) {
  if (!bridge_active()) return;
  hil_sensor_check_t c;
  flight_loops_hil_check(&c);
  if (c.imu_samples > 0) {
    console_printf("hil sensors  imu %" PRIu32 " reads, gyro vs frame max %.3f dps (largest step %.3f dps)  baro %" PRIu32
                   " reads, altitude vs truth max %.3f m\n",
                   c.imu_samples, (double)c.gyro_diff_max_dps, (double)c.gyro_step_max_dps, c.baro_samples,
                   (double)c.baro_alt_err_max_m);
  }
  bridge_stats_t b;
  bridge_get_stats(&b);
  console_printf("bridge  rx %" PRIu32 " tx %" PRIu32 "  crc errors %" PRIu32 " bad %" PRIu32 " overflows %" PRIu32
                 " gaps %" PRIu32 " dropped %" PRIu32 "/%" PRIu32 " B  uart overruns %" PRIu32 "  trajectories %" PRIu32 "/%" PRIu32 " bad  frame on wire max %" PRIu32
                 " us, wake max %" PRIu32 " us\n",
                 b.frames_rx, b.frames_tx, b.crc_errors, b.bad_frames, b.overflows, b.seq_gaps, b.rx_dropped,
                 b.tx_dropped_bytes, b.uart_overruns, b.traj_uploads, b.traj_errors, b.rx_frame_us_max, b.wake_us_max);
  uint32_t fdi_seq;
  const int failed = flight_loops_rotor_failure(&fdi_seq);
  if (failed >= 0) console_printf("fdi  rotor %d failed, declared at frame %" PRIu32 "\n", failed, fdi_seq);
  est_stats_t e;
  est_get_stats(&e);
  if (e.predicts > 0) {
    const uint32_t per_us = bsp_clocks()->hclk_hz / 1000000u;
    console_printf("ekf  predicts %" PRIu32 "  gps %" PRIu32 "/%" PRIu32 " mag %" PRIu32 "/%" PRIu32 " baro %" PRIu32
                   "/%" PRIu32 " fused/rejected  nav err max %.3f m att %.2f deg  sigma pos %.3f m att %.2f deg  step max %" PRIu32
                   " us\n",
                   e.predicts, e.gps_fused, e.gps_rejected, e.mag_fused, e.mag_rejected, e.baro_fused, e.baro_rejected,
                   (double)e.pos_err_max, (double)e.att_err_max_deg, (double)e.pos_sigma, (double)e.att_sigma_deg,
                   e.cycles_max / per_us);
  }
}

void app_print_stats(void) {
  print_bridge();
  console_stats_t c;
  console_get_stats(&c);
  console_printf("console: dropped %" PRIu32 " B, truncated %" PRIu32 ", dma errors %" PRIu32
                 ", rx overruns %" PRIu32 ", rx dropped %" PRIu32 "\n",
                 c.dropped_bytes, c.truncated, c.tx_errors, c.rx_overruns, c.rx_dropped);
  console_printf("sensors: imu reads %" PRIu32 " errors %" PRIu32 ", baro reads %" PRIu32 " errors %" PRIu32
                 "; uptime %" PRIu32 " ms\n",
                 s_imu.reads, s_imu.errors, s_baro.reads, s_baro.errors, systime_ms());
}

/* Cycles per call of each controller step, averaged over 200 calls, measured at boot. */
static void benchmark_controllers(void) {
  enum { N = 200 };
  static qr_ctrl_t ctrl;
  static qr_pos_t pos;
  static qr_geom_t geom;
  qr_ctrl_config_t cc;
  qr_ctrl_config_default(&cc);
  qr_ctrl_init(&ctrl, &cc);
  qr_pos_config_t pc;
  qr_pos_config_default(&pc);
  qr_pos_init(&pos, &pc);
  qr_geom_config_t gc;
  qr_geom_config_default(&gc);
  qr_geom_init(&geom, &gc);

  const float gyro[3] = {0.02f, -0.01f, 0.005f}, q[4] = {0.9998f, 0.0175f, 0.0f, 0.0f};
  const float q_sp[4] = {0.9962f, 0.0f, 0.0872f, 0.0f}, p[3] = {0.1f, -0.1f, 9.9f};
  const float v[3] = {0.2f, 0.0f, -0.1f};
  qr_ref_t ref = {{0.0f, 0.0f, 10.0f}, {0}, {0}, 0.0f, {0}, {0}};
  float w[4], rate_sp[3], f[3], qs[4];
  uint32_t c[4], t0;

  t0 = systime_cycles();
  for (int i = 0; i < N; ++i) qr_ctrl_rate_step(&ctrl, gyro, 9.8f, w);
  c[0] = (systime_cycles() - t0) / N;
  t0 = systime_cycles();
  for (int i = 0; i < N; ++i) qr_att_rate_setpoint(cc.att_kp, cc.rate_limit, q, q_sp, rate_sp);
  c[1] = (systime_cycles() - t0) / N;
  t0 = systime_cycles();
  for (int i = 0; i < N; ++i) qr_pos_update(&pos, &ref, p, v, f, qs);
  c[2] = (systime_cycles() - t0) / N;
  qr_geom_position_step(&geom, &ref, p, v);
  t0 = systime_cycles();
  for (int i = 0; i < N; ++i) qr_geom_attitude_step(&geom, &ref, q, gyro, w);
  c[3] = (systime_cycles() - t0) / N;

  console_printf("bench (cycles/call): rate PID+mixer %" PRIu32 ", attitude P %" PRIu32
                 ", position %" PRIu32 ", geometric SO(3)+mixer %" PRIu32 "\n",
                 c[0], c[1], c[2], c[3]);
  est_bench_t eb;
  est_benchmark(&eb);
  console_printf("bench ekf (cycles/call): predict %" PRIu32 ", gps update %" PRIu32 ", mag update %" PRIu32
                 ", baro update %" PRIu32 "\n",
                 eb.predict, eb.gps, eb.mag, eb.baro);
}

static void stress_task(void *arg) {
  (void)arg;
  const uint32_t per_us = bsp_clocks()->hclk_hz / 1000000u, tick = per_us * 1000u;
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&wake, 10);
    if (!s_stress) continue;
    const uint32_t start = systime_last_tick_cycles() + tick - STRESS_LEAD_US * per_us;
    while ((int32_t)(systime_cycles() - start) < 0) {
    } /* preemptible wait for the moment just before the next tick */
    taskENTER_CRITICAL(); /* masks SysTick: the next tick, and the rate loop, wait */
    const uint32_t t0 = systime_cycles();
    while (systime_cycles() - t0 < STRESS_HOLD_US * per_us) {
    }
    taskEXIT_CRITICAL();
  }
}

static void print_loop(loop_id_t id, const loop_report_t *r, float cyc_per_us) {
  const loop_info_t *info = flight_loop_info(id);
  console_printf("loop %-8s %4" PRIu32 " Hz  period %8.2f us  jitter rms %.2f max %.2f us  "
                 "latency mean %.2f max %.2f us  exec mean %.2f max %.2f us  miss %" PRIu32 "\n",
                 info->name, r->n, (double)(r->period_mean / cyc_per_us),
                 (double)(r->jitter_rms / cyc_per_us), (double)(r->jitter_max / cyc_per_us),
                 (double)(r->latency_mean / cyc_per_us), (double)(r->latency_max / cyc_per_us),
                 (double)(r->exec_mean / cyc_per_us), (double)(r->exec_max / cyc_per_us),
                 r->misses);
}

/* CPU share of every task over the last window, from FreeRTOS run-time stats (DWT). */
static void print_cpu_and_stacks(void) {
  static TaskStatus_t st[MAX_TASKS];
  static TaskHandle_t prev_handle[MAX_TASKS];
  static configRUN_TIME_COUNTER_TYPE prev_run[MAX_TASKS], prev_total;
  configRUN_TIME_COUNTER_TYPE total;
  const UBaseType_t n = uxTaskGetSystemState(st, MAX_TASKS, &total);
  const float window = (float)(total - prev_total);

  console_puts("cpu");
  for (UBaseType_t i = 0; i < n; ++i) {
    configRUN_TIME_COUNTER_TYPE before = 0;
    for (unsigned j = 0; j < MAX_TASKS; ++j) {
      if (prev_handle[j] == st[i].xHandle) before = prev_run[j];
    }
    const float pct = window > 0.0f ? 100.0f * (float)(st[i].ulRunTimeCounter - before) / window : 0.0f;
    console_printf("  %s %.1f%%", st[i].pcTaskName, (double)pct);
  }
  console_puts("\nstack free");
  for (UBaseType_t i = 0; i < n; ++i) {
    console_printf("  %s %u", st[i].pcTaskName, (unsigned)st[i].usStackHighWaterMark);
  }
  console_puts(" words\n");

  memset(prev_handle, 0, sizeof prev_handle);
  for (UBaseType_t i = 0; i < n && i < MAX_TASKS; ++i) {
    prev_handle[i] = st[i].xHandle;
    prev_run[i] = st[i].ulRunTimeCounter;
  }
  prev_total = total;
}

static void telemetry_task(void *arg) {
  (void)arg;
  const float cyc_per_us = (float)bsp_clocks()->hclk_hz / 1e6f;
  TickType_t wake = xTaskGetTickCount();
  for (uint32_t sec = 1;; ++sec) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(1000));
    loop_report_t r[LOOP_COUNT];
    for (int i = 0; i < LOOP_COUNT; ++i) flight_loops_take_stats((loop_id_t)i, &r[i]);

    console_printf("time %" PRIu32 " s\n", sec);
    if (!s_stress && bsp_button()) {
      s_stress = true;
      console_printf("stress: %u us critical section across every 10th tick\n",
                     (unsigned)STRESS_HOLD_US);
    }
    for (int i = 0; i < LOOP_COUNT; ++i) print_loop((loop_id_t)i, &r[i], cyc_per_us);
    app_print_sensors();
    print_bridge();
    print_cpu_and_stacks();
    bsp_led_toggle(LED_GREEN);
  }
}

int main(void) {
  bsp_board_init();
  systime_init();
  console_init(115200);

  const bsp_clocks_t *clk = bsp_clocks();
  console_printf("\nquadrotor-fw %s (flight)\n", FW_VERSION);
  console_printf("clock: SYSCLK %" PRIu32 " MHz from %s\n", clk->sysclk_hz / 1000000u,
                 clk->pll ? "HSE+PLL" : "HSI (PLL failed)");
  console_printf("reset: %s\n", bsp_reset_cause());

  benchmark_controllers();

  const uint32_t spi_hz = bsp_imu_init();
  lsm6dso_config_t imu_cfg;
  lsm6dso_config_default(&imu_cfg);
  uint8_t who = 0;
  const lsm6dso_err_t imu_err = lsm6dso_init(&s_imu, bsp_imu_transfer, 0, &imu_cfg, &who);
  s_imu_ok = imu_err == LSM6DSO_OK;
  if (s_imu_ok) {
    console_printf("imu: LSM6DSO (WHO_AM_I 0x%02x) on SPI1 at %" PRIu32
                   " kHz: 1666 Hz, gyro +-2000 dps, accel +-16 g\n",
                   who, spi_hz / 1000u);
  } else {
    console_printf("imu: init failed: %s (WHO_AM_I 0x%02x); flying without gyro\n",
                   lsm6dso_strerror(imu_err), who);
  }
  const uint32_t i2c_hz = bsp_baro_init();
  const lps25hb_err_t baro_err = lps25hb_init(&s_baro, bsp_baro_transfer, 0, LPS25HB_ADDR_SA0_LOW, &who);
  s_baro_ok = baro_err == LPS25HB_OK;
  if (s_baro_ok) {
    console_printf("baro: LPS25HB (WHO_AM_I 0x%02x) on I2C1 at %" PRIu32 " kHz: 25 Hz, averaging 32 P / 16 T\n",
                   who, i2c_hz / 1000u);
  } else {
    console_printf("baro: init failed: %s; flying without barometer\n", lps25hb_strerror(baro_err));
    if (baro_err == LPS25HB_E_VERIFY) {
      console_printf("baro: register 0x%02x read 0x%02x after writing 0x%02x\n", s_baro.verify_reg,
                     s_baro.verify_read, s_baro.verify_wrote);
    }
  }

  flight_loops_start(s_imu_ok ? &s_imu : 0, s_baro_ok ? &s_baro : 0);
  cli_start();
  xTaskCreateStatic(telemetry_task, "telemetry", TELEM_STACK, 0, 1, s_telem_stack, &s_telem_tcb);
  xTaskCreateStatic(stress_task, "stress", STRESS_STACK, 0, 2, s_stress_stack, &s_stress_tcb);
  console_printf("rtos: FreeRTOS %s, tick %u Hz, loops", tskKERNEL_VERSION_NUMBER,
                 (unsigned)configTICK_RATE_HZ);
  for (int i = 0; i < LOOP_COUNT; ++i) {
    console_printf(" %s %" PRIu32 " Hz", flight_loop_info((loop_id_t)i)->name,
                   flight_loop_info((loop_id_t)i)->hz);
  }
  console_puts("\n");
  vTaskStartScheduler(); /* does not return */
  for (;;) {
  }
}
