#include "bridge_proto.h"

#include <string.h>

uint16_t bridge_crc16(const uint8_t *data, size_t n) {
  /* In 32 bits: only the low 16 matter, and the arithmetic stays unsigned. */
  uint32_t crc = 0xFFFFu;
  for (size_t i = 0; i < n; ++i) {
    crc ^= (uint32_t)data[i] << 8;
    for (int b = 0; b < 8; ++b) crc = (crc & 0x8000u) ? (crc << 1) ^ 0x1021u : crc << 1;
  }
  return (uint16_t)(crc & 0xFFFFu);
}

size_t bridge_cobs_encode(const uint8_t *in, size_t n, uint8_t *out) {
  /* Canonical COBS: a full 254-byte block that ends the input gets no trailing code. */
  size_t code_at = 0, w = 1;
  uint8_t code = 1;
  for (size_t i = 0; i < n; ++i) {
    if (in[i] != 0) {
      out[w++] = in[i];
      ++code;
    }
    if (in[i] == 0 || code == 0xFF) {
      out[code_at] = code;
      code = 1;
      code_at = w;
      if (in[i] == 0 || i + 1 < n) ++w;
    }
  }
  if (code_at < w) out[code_at] = code;
  return w;
}

size_t bridge_cobs_decode(const uint8_t *in, size_t n, uint8_t *out, size_t cap) {
  size_t r = 0, w = 0;
  while (r < n) {
    const uint8_t code = in[r++];
    if (code == 0) return 0;
    for (uint8_t i = 1; i < code; ++i) {
      if (r >= n || in[r] == 0 || w >= cap) return 0;
      out[w++] = in[r++];
    }
    if (code != 0xFF && r < n) {
      if (w >= cap) return 0;
      out[w++] = 0;
    }
  }
  return w;
}

/* ---- little-endian field packing ---- */
typedef struct {
  uint8_t *p;
  size_t n;
} wr_t;

static void put8(wr_t *w, uint8_t v) { w->p[w->n++] = v; }
static void put32(wr_t *w, uint32_t v) {
  for (int i = 0; i < 4; ++i) put8(w, (uint8_t)(v >> (8 * i)));
}
static void put16(wr_t *w, uint16_t v) {
  put8(w, (uint8_t)v);
  put8(w, (uint8_t)(v >> 8));
}
static void put64(wr_t *w, uint64_t v) {
  put32(w, (uint32_t)v);
  put32(w, (uint32_t)(v >> 32));
}
static void putf(wr_t *w, float f) {
  uint32_t v;
  memcpy(&v, &f, 4);
  put32(w, v);
}

typedef struct {
  const uint8_t *p;
  size_t n;
} rd_t;

static uint8_t get8(rd_t *r) { return r->p[r->n++]; }
static uint32_t get32(rd_t *r) {
  uint32_t v = 0;
  for (int i = 0; i < 4; ++i) v |= (uint32_t)get8(r) << (8 * i);
  return v;
}
static uint16_t get16(rd_t *r) {
  const uint16_t lo = get8(r);
  return (uint16_t)(lo | (uint16_t)(get8(r) << 8));
}
static uint64_t get64(rd_t *r) {
  const uint64_t lo = get32(r);
  return lo | ((uint64_t)get32(r) << 32);
}
static float getf(rd_t *r) {
  const uint32_t v = get32(r);
  float f;
  memcpy(&f, &v, 4);
  return f;
}

static size_t finish(uint8_t *payload, size_t n, uint8_t *out, size_t cap) {
  const uint16_t crc = bridge_crc16(payload, n);
  payload[n++] = (uint8_t)crc;
  payload[n++] = (uint8_t)(crc >> 8);
  if (cap < n + n / 254u + 2u) return 0;
  const size_t len = bridge_cobs_encode(payload, n, out);
  out[len] = 0;
  return len + 1;
}

size_t bridge_encode_sensor(const bridge_sensor_t *m, uint8_t *out, size_t cap) {
  uint8_t payload[BRIDGE_MAX_PAYLOAD];
  wr_t w = {payload, 0};
  put8(&w, BRIDGE_MSG_SENSOR);
  put32(&w, m->seq);
  put64(&w, m->time_us);
  for (int i = 0; i < 3; ++i) putf(&w, m->gyro[i]);
  for (int i = 0; i < 3; ++i) putf(&w, m->accel[i]);
  putf(&w, m->pressure_pa);
  putf(&w, m->baro_temp_c);
  for (int i = 0; i < 4; ++i) putf(&w, m->q[i]);
  for (int i = 0; i < 3; ++i) putf(&w, m->pos[i]);
  for (int i = 0; i < 3; ++i) putf(&w, m->vel[i]);
  for (int i = 0; i < 3; ++i) putf(&w, m->mag[i]);
  for (int i = 0; i < 3; ++i) putf(&w, m->gps_pos[i]);
  for (int i = 0; i < 3; ++i) putf(&w, m->gps_vel[i]);
  putf(&w, m->gps_age);
  put8(&w, m->flags);
  return finish(payload, w.n, out, cap);
}

size_t bridge_encode_motor(const bridge_motor_t *m, uint8_t *out, size_t cap) {
  uint8_t payload[BRIDGE_MAX_PAYLOAD];
  wr_t w = {payload, 0};
  put8(&w, BRIDGE_MSG_MOTOR);
  put32(&w, m->seq);
  put32(&w, m->sensor_seq);
  for (int i = 0; i < 4; ++i) putf(&w, m->rotor_cmd[i]);
  put8(&w, m->flags);
  return finish(payload, w.n, out, cap);
}

static void putv(wr_t *w, const float *v, int n) {
  for (int i = 0; i < n; ++i) putf(w, v[i]);
}
static void getv(rd_t *r, float *v, int n) {
  for (int i = 0; i < n; ++i) v[i] = getf(r);
}

size_t bridge_encode_telem(const bridge_telem_t *m, uint8_t *out, size_t cap) {
  uint8_t payload[BRIDGE_MAX_PAYLOAD];
  wr_t w = {payload, 0};
  put8(&w, BRIDGE_MSG_TELEM);
  put32(&w, m->seq);
  put64(&w, m->time_us);
  putv(&w, m->pos, 3);
  putv(&w, m->vel, 3);
  putv(&w, m->q, 4);
  putv(&w, m->pos_sigma, 3);
  putv(&w, m->att_sigma, 3);
  putv(&w, m->gyro_bias, 3);
  putv(&w, m->accel_bias, 3);
  putv(&w, m->pos_sp, 3);
  putv(&w, m->rotor_cmd, 4);
  put16(&w, m->rate_exec_us);
  put16(&w, m->est_step_us);
  put8(&w, m->est_status);
  put8(&w, m->rejected);
  put8(&w, m->flags);
  return finish(payload, w.n, out, cap);
}

size_t bridge_encode_truth(const bridge_truth_t *m, uint8_t *out, size_t cap) {
  uint8_t payload[BRIDGE_MAX_PAYLOAD];
  wr_t w = {payload, 0};
  put8(&w, BRIDGE_MSG_TRUTH);
  put64(&w, m->time_us);
  putv(&w, m->pos, 3);
  putv(&w, m->vel, 3);
  putv(&w, m->q, 4);
  putv(&w, m->ref, 3);
  return finish(payload, w.n, out, cap);
}

size_t bridge_encode_traj(const bridge_traj_t *m, uint8_t *out, size_t cap) {
  uint8_t payload[BRIDGE_MAX_PAYLOAD];
  wr_t w = {payload, 0};
  put8(&w, BRIDGE_MSG_TRAJ);
  put8(&w, m->index);
  put8(&w, m->count);
  put8(&w, m->flags);
  putf(&w, m->duration);
  for (int ax = 0; ax < 3; ++ax) putv(&w, m->c[ax], 8);
  return finish(payload, w.n, out, cap);
}

void bridge_decoder_init(bridge_decoder_t *d) { memset(d, 0, sizeof *d); }

static bool parse(const uint8_t *p, size_t n, bridge_msg_t *out) {
  rd_t r = {p, 1};
  out->type = p[0];
  if (p[0] == BRIDGE_MSG_SENSOR && n == 1u + BRIDGE_SENSOR_BODY) {
    bridge_sensor_t *m = &out->u.sensor;
    m->seq = get32(&r);
    m->time_us = get64(&r);
    for (int i = 0; i < 3; ++i) m->gyro[i] = getf(&r);
    for (int i = 0; i < 3; ++i) m->accel[i] = getf(&r);
    m->pressure_pa = getf(&r);
    m->baro_temp_c = getf(&r);
    for (int i = 0; i < 4; ++i) m->q[i] = getf(&r);
    for (int i = 0; i < 3; ++i) m->pos[i] = getf(&r);
    for (int i = 0; i < 3; ++i) m->vel[i] = getf(&r);
    for (int i = 0; i < 3; ++i) m->mag[i] = getf(&r);
    for (int i = 0; i < 3; ++i) m->gps_pos[i] = getf(&r);
    for (int i = 0; i < 3; ++i) m->gps_vel[i] = getf(&r);
    m->gps_age = getf(&r);
    m->flags = get8(&r);
    return true;
  }
  if (p[0] == BRIDGE_MSG_MOTOR && n == 1u + BRIDGE_MOTOR_BODY) {
    bridge_motor_t *m = &out->u.motor;
    m->seq = get32(&r);
    m->sensor_seq = get32(&r);
    for (int i = 0; i < 4; ++i) m->rotor_cmd[i] = getf(&r);
    m->flags = get8(&r);
    return true;
  }
  if (p[0] == BRIDGE_MSG_TELEM && n == 1u + BRIDGE_TELEM_BODY) {
    bridge_telem_t *m = &out->u.telem;
    m->seq = get32(&r);
    m->time_us = get64(&r);
    getv(&r, m->pos, 3);
    getv(&r, m->vel, 3);
    getv(&r, m->q, 4);
    getv(&r, m->pos_sigma, 3);
    getv(&r, m->att_sigma, 3);
    getv(&r, m->gyro_bias, 3);
    getv(&r, m->accel_bias, 3);
    getv(&r, m->pos_sp, 3);
    getv(&r, m->rotor_cmd, 4);
    m->rate_exec_us = get16(&r);
    m->est_step_us = get16(&r);
    m->est_status = get8(&r);
    m->rejected = get8(&r);
    m->flags = get8(&r);
    return true;
  }
  if (p[0] == BRIDGE_MSG_TRAJ && n == 1u + BRIDGE_TRAJ_BODY) {
    bridge_traj_t *m = &out->u.traj;
    m->index = get8(&r);
    m->count = get8(&r);
    m->flags = get8(&r);
    m->duration = getf(&r);
    for (int ax = 0; ax < 3; ++ax) getv(&r, m->c[ax], 8);
    return true;
  }
  if (p[0] == BRIDGE_MSG_TRUTH && n == 1u + BRIDGE_TRUTH_BODY) {
    bridge_truth_t *m = &out->u.truth;
    m->time_us = get64(&r);
    getv(&r, m->pos, 3);
    getv(&r, m->vel, 3);
    getv(&r, m->q, 4);
    getv(&r, m->ref, 3);
    return true;
  }
  return false;
}

bool bridge_decoder_push(bridge_decoder_t *d, uint8_t byte, bridge_msg_t *out) {
  if (byte != 0) {
    if (d->n < sizeof d->buf) {
      d->buf[d->n++] = byte;
    } else if (!d->overflow) {
      d->overflow = true;
      ++d->overflows;
    }
    return false;
  }
  /* Delimiter: decode what came before it. */
  const size_t n = d->n;
  const bool overflow = d->overflow;
  d->n = 0;
  d->overflow = false;
  if (n == 0 || overflow) return false; /* idle delimiter, or the tail of a lost frame */

  uint8_t payload[BRIDGE_MAX_PAYLOAD];
  const size_t len = bridge_cobs_decode(d->buf, n, payload, sizeof payload);
  if (len < 3) {
    ++d->bad_frames;
    return false;
  }
  const uint16_t crc = (uint16_t)(payload[len - 2] | (payload[len - 1] << 8));
  if (bridge_crc16(payload, len - 2) != crc) {
    ++d->crc_errors;
    return false;
  }
  if (!parse(payload, len - 2, out)) {
    ++d->bad_frames;
    return false;
  }
  ++d->frames;
  return true;
}
