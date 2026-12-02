#include "flight_loops.h"

#include <math.h>
#include <string.h>

#include "FreeRTOS.h"
#include "bridge.h"
#include "bsp.h"
#include "estimator.h"
#include "qr_ctrl.h"
#include "qr_fdi.h"
#include "qr_math.h"
#include "qr_pos.h"
#include "queue.h"
#include "systime.h"
#include "task.h"

#define RATE_HZ 1000u
#define ATT_TICKS 4u   /* 250 Hz */
#define POS_TICKS 20u  /* 50 Hz */
#define BARO_TICKS 40u /* 25 Hz, the sensor's output rate */
#define GRAVITY 9.80665f
#define RATE_STACK 1024u /* words: the estimator runs here too */
#define ISA_P0_PA 101325.0f /* standard sea level: barometric altitude is world z */
#define ATT_STACK 384u
#define POS_STACK 512u
#define BARO_STACK 384u

static const loop_info_t kInfo[LOOP_COUNT] = {
    {"rate", RATE_HZ, RATE_STACK},
    {"attitude", RATE_HZ / ATT_TICKS, ATT_STACK},
    {"position", RATE_HZ / POS_TICKS, POS_STACK},
    {"baro", RATE_HZ / BARO_TICKS, BARO_STACK},
};

const loop_info_t *flight_loop_info(loop_id_t id) { return &kInfo[id]; }

/* ---- Mailboxes ---- */
typedef struct {
  float q_sp[4];
  float force_sp[3]; /* world [N] */
} pos_out_t;

typedef struct {
  float rate_sp[3];
  float thrust; /* [N] */
} att_out_t;

typedef struct {
  float rotor_cmd[4]; /* [rad/s] */
} rate_out_t;

static lsm6dso_t *s_imu;
static lps25hb_t *s_baro;
static volatile bool s_baro_zero;
static hil_sensor_check_t s_check;
static volatile uint32_t s_arm_gen; /* bumped at arming: the outer loops restart */
static qr_fdi_t s_fdi;               /* rotor-failure detection, rate task only */
static volatile int32_t s_fdi_failed = -1;
static volatile uint32_t s_fdi_at_seq;

#define MAILBOX(name, type)        \
  static StaticQueue_t name##_ctl; \
  static uint8_t name##_buf[sizeof(type)]; \
  static QueueHandle_t name

MAILBOX(s_pos_box, pos_out_t);
MAILBOX(s_att_box, att_out_t);
MAILBOX(s_rate_box, rate_out_t);
MAILBOX(s_imu_box, lsm6dso_sample_t);
MAILBOX(s_baro_box, baro_out_t);
typedef struct {
  float p[3]; /* the position setpoint being flown, world [m] */
} ref_out_t;
MAILBOX(s_ref_box, ref_out_t);

/* The IMU is mounted with its axes on the body axes (x forward, y left, z up). */
static void imu_to_body(lsm6dso_sample_t *s) { (void)s; }

/* ---- Tasks ---- */
static StaticTask_t s_tcb[LOOP_COUNT];
static StackType_t s_rate_stack[RATE_STACK], s_att_stack[ATT_STACK], s_pos_stack[POS_STACK],
    s_baro_stack[BARO_STACK];
static loop_stats_t s_stats[LOOP_COUNT];

/* Stand-in vehicle state until sensor data arrives: hovering at 10 m with a small
 * 0.5 Hz wobble, so the controllers do representative (non-zero) work. */
static void synthetic_state(float t, float q[4], float gyro[3], float p[3], float v[3]) {
  const float w = 3.14159265f, a = 0.035f; /* 0.5 Hz, ~2 deg */
  const float roll = a * sinf(w * t), pitch = a * cosf(w * t);
  q[0] = cosf(0.5f * roll) * cosf(0.5f * pitch);
  q[1] = sinf(0.5f * roll) * cosf(0.5f * pitch);
  q[2] = cosf(0.5f * roll) * sinf(0.5f * pitch);
  q[3] = -sinf(0.5f * roll) * sinf(0.5f * pitch);
  gyro[0] = a * w * cosf(w * t);
  gyro[1] = -a * w * sinf(w * t);
  gyro[2] = 0.0f;
  p[0] = 0.05f * sinf(w * t);
  p[1] = 0.05f * cosf(w * t);
  p[2] = 10.0f;
  v[0] = 0.05f * w * cosf(w * t);
  v[1] = -0.05f * w * sinf(w * t);
  v[2] = 0.0f;
}

static float now_s(void) { return (float)xTaskGetTickCount() * (1.0f / (float)RATE_HZ); }

/* Attitude, position and velocity for the outer loops: the estimator's once it runs
 * (hardware in the loop with GPS and magnetometer), else the simulator's true state, else
 * the synthetic hover. */
static void vehicle_state(float q[4], float p[3], float v[3]) {
  est_out_t e;
  if (est_get(&e)) {
    for (int i = 0; i < 4; ++i) q[i] = e.q[i];
    for (int i = 0; i < 3; ++i) {
      p[i] = e.p[i];
      v[i] = e.v[i];
    }
    return;
  }
  bridge_sensor_t b;
  if (bridge_active() && bridge_latest(&b, 0) && (b.flags & BRIDGE_SENSOR_TRUTH)) {
    for (int i = 0; i < 4; ++i) q[i] = b.q[i];
    for (int i = 0; i < 3; ++i) {
      p[i] = b.pos[i];
      v[i] = b.vel[i];
    }
    return;
  }
  float gyro[3];
  synthetic_state(now_s(), q, gyro, p, v);
}

static void record(loop_id_t id, uint32_t release, uint32_t start) {
  loop_stats_record(&s_stats[id], release, start, systime_cycles());
}

#define TELEM_EVERY 20u /* frames: 50 Hz */

/* Telemetry for the ground station, every TELEM_EVERY frames, from the rate task (the
 * bridge's only writer). The worst rate-loop step and estimator step of the window. */
static void send_telemetry(const bridge_sensor_t *frame, const rate_out_t *out, uint32_t rate_cycles) {
  static uint32_t n, rate_max, seq;
  if (rate_cycles > rate_max) rate_max = rate_cycles;
  if (++n < TELEM_EVERY) return;
  n = 0;
  const uint32_t per_us = bsp_clocks()->hclk_hz / 1000000u;
  bridge_telem_t t;
  memset(&t, 0, sizeof t);
  t.seq = seq++;
  t.time_us = frame->time_us;
  est_out_t e;
  if (est_get(&e)) {
    memcpy(t.pos, e.p, sizeof t.pos);
    memcpy(t.vel, e.v, sizeof t.vel);
    memcpy(t.q, e.q, sizeof t.q);
    memcpy(t.pos_sigma, e.pos_sigma, sizeof t.pos_sigma);
    memcpy(t.att_sigma, e.att_sigma, sizeof t.att_sigma);
    memcpy(t.gyro_bias, e.bg, sizeof t.gyro_bias);
    memcpy(t.accel_bias, e.ba, sizeof t.accel_bias);
    t.est_status = (uint8_t)(BRIDGE_TELEM_RUNNING | (e.armed ? BRIDGE_TELEM_ARMED : 0u));
    ref_out_t ro;
    if (e.armed && xQueuePeek(s_ref_box, &ro, 0) == pdTRUE) {
      memcpy(t.pos_sp, ro.p, sizeof t.pos_sp);
    } else {
      memcpy(t.pos_sp, e.p, sizeof t.pos_sp);
    }
  }
  memcpy(t.rotor_cmd, out->rotor_cmd, sizeof t.rotor_cmd);
  uint32_t est_cycles, rejected;
  est_take_window(&est_cycles, &rejected);
  t.rate_exec_us = (uint16_t)(rate_max / per_us > 0xFFFFu ? 0xFFFFu : rate_max / per_us);
  t.est_step_us = (uint16_t)(est_cycles / per_us > 0xFFFFu ? 0xFFFFu : est_cycles / per_us);
  t.rejected = (uint8_t)(rejected > 255u ? 255u : rejected);
  rate_max = 0;
  bridge_send_telem(&t);
}

static void rate_task(void *arg) {
  (void)arg;
  static qr_ctrl_t ctrl;
  qr_ctrl_config_t cfg;
  qr_ctrl_config_default(&cfg);
  cfg.dt_rate = 1.0f / (float)RATE_HZ;
  qr_ctrl_init(&ctrl, &cfg);

  TickType_t wake = xTaskGetTickCount();
  qr_fdi_config_t fc;
  qr_fdi_config_default(&fc);
  qr_fdi_init(&s_fdi, &fc, 600.45f); /* hover rotor speed of the design model */
  float applied[4] = {600.45f, 600.45f, 600.45f, 600.45f}; /* the command the plant flies this step */
  bool hil = false, preflight = false;
  uint64_t last_us = 0;
  uint32_t rate_cycles_prev = 0; /* the previous step's whole rate-task time, estimator included */
  for (;;) {
    /* Released by the 1 kHz tick, or in hardware-in-the-loop mode by each SENSOR frame
       (the simulator's gyro sample: on hardware, the IMU's data-ready interrupt). */
    uint32_t release;
    bridge_sensor_t frame;
    if (bridge_active()) {
      hil = true;
      if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5)) == 0) continue; /* simulator paused */
      if (!bridge_latest(&frame, &release)) continue;
    } else {
      if (hil) {
        hil = false;
        wake = xTaskGetTickCount(); /* back to the tick */
      }
      vTaskDelayUntil(&wake, 1);
      release = systime_last_tick_cycles();
    }
    const uint32_t start = systime_cycles();
    if (hil) {
      /* Arming, at the end of a pre-flight phase: the controllers start clean, as they
         would on the ground (no integrator wound up against a vehicle held in place). */
      const bool pre = (frame.flags & BRIDGE_SENSOR_PREFLIGHT) != 0;
      if (preflight && !pre) {
        qr_ctrl_init(&ctrl, &cfg);
        qr_fdi_init(&s_fdi, &fc, 600.45f);
        s_arm_gen = s_arm_gen + 1u;
      }
      preflight = pre;
    }

    att_out_t a;
    (void)xQueuePeek(s_att_box, &a, 0);
    qr_ctrl_set_rate_setpoint(&ctrl, a.rate_sp);
    float gyro[3] = {0.0f, 0.0f, 0.0f}, accel[3] = {0.0f, 0.0f, 0.0f};
    const bool from_frame = hil && !(frame.flags & BRIDGE_SENSOR_PERIPH);
    if (from_frame) {
      if (frame.flags & BRIDGE_SENSOR_IMU) {
        for (int i = 0; i < 3; ++i) {
          gyro[i] = frame.gyro[i];
          accel[i] = frame.accel[i];
        }
      }
    } else {
      /* The IMU over SPI: the board's sensor, or in the loop the emulated one the
         simulator sets every step. */
      lsm6dso_sample_t imu;
      if (s_imu && lsm6dso_read(s_imu, &imu) == LSM6DSO_OK) {
        imu_to_body(&imu);
        for (int i = 0; i < 3; ++i) {
          gyro[i] = imu.gyro[i];
          accel[i] = imu.accel[i];
        }
        (void)xQueueOverwrite(s_imu_box, &imu);
        if (hil && (frame.flags & BRIDGE_SENSOR_IMU)) {
          static float prev[3];
          for (int i = 0; i < 3; ++i) {
            const float d = fabsf(imu.gyro[i] - frame.gyro[i]) * 57.29578f;
            if (d > s_check.gyro_diff_max_dps) s_check.gyro_diff_max_dps = d;
            const float step = fabsf(frame.gyro[i] - prev[i]) * 57.29578f;
            if (s_check.imu_samples > 0 && step > s_check.gyro_step_max_dps) s_check.gyro_step_max_dps = step;
            prev[i] = frame.gyro[i];
          }
          ++s_check.imu_samples;
        }
      }
    }
    rate_out_t out;
    est_out_t est;
    float rate[3] = {gyro[0], gyro[1], gyro[2]};
    if (est_get(&est)) {
      for (int i = 0; i < 3; ++i) rate[i] -= est.bg[i]; /* the estimated gyro bias */
    }
    qr_ctrl_rate_step(&ctrl, rate, a.thrust, out.rotor_cmd);
    (void)xQueueOverwrite(s_rate_box, &out);
    if (hil) {
      /* Rotor failure detection on the gyro and the command the plant flies over this
         step (the one sent with the previous frame). Raw gyro: a bias cancels. Not while
         the vehicle is held before the flight: its commands don't move it then. */
      const int was = s_fdi_failed;
      const int failed = preflight ? was : qr_fdi_step(&s_fdi, gyro, applied);
      if (failed >= 0 && was < 0) {
        s_fdi_failed = failed;
        s_fdi_at_seq = frame.seq;
      }
      for (int i = 0; i < 4; ++i) applied[i] = out.rotor_cmd[i];
      const uint8_t mflags =
          failed >= 0 ? (uint8_t)(BRIDGE_MOTOR_ROTOR_FAILED | ((unsigned)failed << 1)) : (uint8_t)0u;
      bridge_send_motor(frame.seq, out.rotor_cmd, mflags);
      /* Everything this step transmits goes out together, right after the command, while
         the link is quiet between SENSOR frames (telemetry then reports the estimate as
         of the previous step). Sent after the estimator step instead, a TELEM burst can
         start while the next SENSOR frame is arriving, and in Renode that loses a byte of
         it: deterministically, with the frame bytes injected while paused. */
      send_telemetry(&frame, &out, rate_cycles_prev);
      /* Estimation after the command is out: it adds no control latency. */
      const float dt = last_us != 0 && frame.time_us > last_us ? (float)(frame.time_us - last_us) * 1e-6f
                                                                : 1.0f / (float)RATE_HZ;
      last_us = frame.time_us;
      est_step(gyro, accel, dt, &frame);
      rate_cycles_prev = systime_cycles() - start;
    }

    record(LOOP_RATE, release, start);
  }
}

static void attitude_task(void *arg) {
  (void)arg;
  qr_ctrl_config_t cfg;
  qr_ctrl_config_default(&cfg);
  qr_pos_config_t pcfg;
  qr_pos_config_default(&pcfg);

  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&wake, ATT_TICKS);
    const uint32_t start = systime_cycles(), release = systime_last_tick_cycles();

    pos_out_t ps;
    (void)xQueuePeek(s_pos_box, &ps, 0);
    float q[4], p[3], v[3];
    vehicle_state(q, p, v);
    att_out_t out;
    qr_att_rate_setpoint(cfg.att_kp, cfg.rate_limit, q, ps.q_sp, out.rate_sp);
    const float f = qr_thrust_along_body_z(ps.force_sp, q);
    out.thrust = f < pcfg.thrust_min ? pcfg.thrust_min : (f > pcfg.thrust_max ? pcfg.thrust_max : f);
    (void)xQueueOverwrite(s_att_box, &out);

    record(LOOP_ATTITUDE, release, start);
  }
}

static void position_task(void *arg) {
  (void)arg;
  static qr_pos_t pos;
  qr_pos_config_t cfg;
  qr_pos_config_default(&cfg);
  cfg.dt = (float)POS_TICKS / (float)RATE_HZ;
  qr_pos_init(&pos, &cfg);
  qr_ref_t ref = {{0.0f, 0.0f, 10.0f}, {0}, {0}, 0.0f, {0}, {0}};
  uint32_t gen = 0;

  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&wake, POS_TICKS);
    const uint32_t start = systime_cycles(), release = systime_last_tick_cycles();
    if (gen != s_arm_gen) { /* armed: start clean */
      gen = s_arm_gen;
      qr_pos_init(&pos, &cfg);
    }
    /* Flying on the estimate: from home, where the estimator put the vehicle at arming,
       hold there, or fly the uploaded trajectory from that moment (its velocity and
       acceleration as feed-forward). Time is the simulation's, from the latest frame. */
    est_out_t e;
    if (est_get(&e) && e.armed) {
      const qr_traj_t *tr = bridge_trajectory();
      bridge_sensor_t b;
      float tp[3] = {0.0f, 0.0f, 0.0f}, tv[3] = {0.0f, 0.0f, 0.0f}, ta[3] = {0.0f, 0.0f, 0.0f};
      if (tr && bridge_latest(&b, 0) && b.time_us >= e.arm_time_us) {
        (void)qr_traj_eval(tr, (float)(b.time_us - e.arm_time_us) * 1e-6f, tp, tv, ta);
      }
      for (int i = 0; i < 3; ++i) {
        ref.p[i] = e.home[i] + tp[i];
        ref.v[i] = tv[i];
        ref.a[i] = ta[i];
      }
    }
    ref_out_t ro;
    for (int i = 0; i < 3; ++i) ro.p[i] = ref.p[i];
    (void)xQueueOverwrite(s_ref_box, &ro);

    float q[4], p[3], v[3];
    vehicle_state(q, p, v);
    pos_out_t out;
    qr_pos_update(&pos, &ref, p, v, out.force_sp, out.q_sp);
    (void)xQueueOverwrite(s_pos_box, &out);

    record(LOOP_POSITION, release, start);
  }
}

static void baro_task(void *arg) {
  (void)arg;
  float p0 = 0.0f, z0 = 0.0f;
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&wake, BARO_TICKS);
    const uint32_t start = systime_cycles(), release = systime_last_tick_cycles();

    baro_out_t out;
    if (s_baro && lps25hb_read(s_baro, &out.s) == LPS25HB_OK) {
      bridge_sensor_t truth;
      const bool have_truth = bridge_active() && bridge_latest(&truth, 0) && (truth.flags & BRIDGE_SENSOR_TRUTH);
      if ((s_baro_zero || p0 <= 0.0f) && out.s.pressure_pa > 0.0f) {
        p0 = out.s.pressure_pa;
        z0 = have_truth ? truth.pos[2] : 0.0f;
        s_baro_zero = false;
      }
      out.p0_pa = p0;
      out.altitude_m = p0 > 0.0f ? lps25hb_altitude_m(out.s.pressure_pa, p0) : 0.0f;
      (void)xQueueOverwrite(s_baro_box, &out);
      est_baro(lps25hb_altitude_m(out.s.pressure_pa, ISA_P0_PA));
      if (have_truth && (truth.flags & BRIDGE_SENSOR_PERIPH) && p0 > 0.0f) {
        const float err = fabsf(out.altitude_m - (truth.pos[2] - z0));
        if (err > s_check.baro_alt_err_max_m) s_check.baro_alt_err_max_m = err;
        ++s_check.baro_samples;
      }
    }
    record(LOOP_BARO, release, start);
  }
}

void flight_loops_start(lsm6dso_t *imu, lps25hb_t *baro) {
  const uint32_t cycles_per_tick = bsp_clocks()->hclk_hz / RATE_HZ;
  s_imu = imu;
  s_baro = baro;
  s_baro_box = xQueueCreateStatic(1, sizeof(baro_out_t), s_baro_box_buf, &s_baro_box_ctl);
  s_imu_box = xQueueCreateStatic(1, sizeof(lsm6dso_sample_t), s_imu_box_buf, &s_imu_box_ctl);
  s_pos_box = xQueueCreateStatic(1, sizeof(pos_out_t), s_pos_box_buf, &s_pos_box_ctl);
  s_att_box = xQueueCreateStatic(1, sizeof(att_out_t), s_att_box_buf, &s_att_box_ctl);
  s_rate_box = xQueueCreateStatic(1, sizeof(rate_out_t), s_rate_box_buf, &s_rate_box_ctl);
  s_ref_box = xQueueCreateStatic(1, sizeof(ref_out_t), s_ref_box_buf, &s_ref_box_ctl);
  est_init();

  /* Start from level hover so no loop ever reads an empty mailbox. */
  qr_pos_config_t pcfg;
  qr_pos_config_default(&pcfg);
  const pos_out_t pos0 = {{1.0f, 0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, pcfg.mass * GRAVITY}};
  const att_out_t att0 = {{0.0f, 0.0f, 0.0f}, pcfg.mass * GRAVITY};
  const rate_out_t rate0 = {{0.0f, 0.0f, 0.0f, 0.0f}};
  (void)xQueueOverwrite(s_pos_box, &pos0);
  (void)xQueueOverwrite(s_att_box, &att0);
  (void)xQueueOverwrite(s_rate_box, &rate0);

  loop_stats_init(&s_stats[LOOP_RATE], cycles_per_tick);
  loop_stats_init(&s_stats[LOOP_ATTITUDE], cycles_per_tick * ATT_TICKS);
  loop_stats_init(&s_stats[LOOP_POSITION], cycles_per_tick * POS_TICKS);
  loop_stats_init(&s_stats[LOOP_BARO], cycles_per_tick * BARO_TICKS);

  TaskHandle_t rate = xTaskCreateStatic(rate_task, "rate", RATE_STACK, 0, 6, s_rate_stack, &s_tcb[LOOP_RATE]);
  xTaskCreateStatic(attitude_task, "attitude", ATT_STACK, 0, 5, s_att_stack, &s_tcb[LOOP_ATTITUDE]);
  xTaskCreateStatic(position_task, "position", POS_STACK, 0, 4, s_pos_stack, &s_tcb[LOOP_POSITION]);
  xTaskCreateStatic(baro_task, "baro", BARO_STACK, 0, 3, s_baro_stack, &s_tcb[LOOP_BARO]);
  bridge_start(rate);
}

void flight_loops_take_stats(loop_id_t id, loop_report_t *r) {
  taskENTER_CRITICAL();
  loop_stats_take(&s_stats[id], r);
  taskEXIT_CRITICAL();
}

bool flight_loops_imu_sample(lsm6dso_sample_t *out) {
  return s_imu_box && xQueuePeek(s_imu_box, out, 0) == pdTRUE;
}

bool flight_loops_baro_sample(baro_out_t *out) {
  return s_baro_box && xQueuePeek(s_baro_box, out, 0) == pdTRUE;
}

void flight_loops_baro_zero(void) { s_baro_zero = true; }

void flight_loops_hil_check(hil_sensor_check_t *out) { *out = s_check; }

int flight_loops_rotor_failure(uint32_t *at_seq) {
  if (at_seq) *at_seq = s_fdi_at_seq;
  return s_fdi_failed;
}
