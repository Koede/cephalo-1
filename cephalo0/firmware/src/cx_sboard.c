#include <string.h>
#include "cx/cx_sboard.h"
#include "cx/cx_math.h"

void sb_default_cfg(sb_cfg *c) {
  memset(c, 0, sizeof *c);
  c->flow_rad_per_count = 0.0209f; c->flow_window_n = 4; c->squal_min = 30; c->range_max_m = 4.0f; c->imu_odr_code = 5; c->tof_ready_level = false; c->axis_sign[0] = c->axis_sign[1] = 1.0f;
}
/* ---------------- flow sensor ---------------- */
bool flow_init(hal_t *h) {
  uint8_t tx[2] = { FLOW_REG_PRODUCT_ID, 0 }, rx[2];
  if (!hal_spi_xfer(h, CX_SPI_SB_FLOW, tx, rx, 2) || rx[1] != 0x49u) return false;                             /* Product_ID [web] */
  tx[0] = FLOW_REG_INV_PRODUCT_ID; if (!hal_spi_xfer(h, CX_SPI_SB_FLOW, tx, rx, 2) || rx[1] != 0xB6u) return false;   /* Inverse_Product_ID [web] */
  const uint8_t rst[2] = { (uint8_t)(0x80u | FLOW_REG_POWER_UP_RESET), 0x5Au }; uint8_t d[2];                  /* write = address | 0x80, value 0x5A [web: drivers] */
  if (!hal_spi_xfer(h, CX_SPI_SB_FLOW, rst, d, 2)) return false;
  hal_delay_us(h, 5000u);                                                                                       /* [recall] 5 ms after the reset */
  return true;
}
bool flow_read(hal_t *h, int16_t *dx, int16_t *dy, uint8_t *squal) {
  uint8_t tx[13] = { FLOW_REG_MOTION_BURST }, rx[13];
  if (!hal_spi_xfer(h, CX_SPI_SB_FLOW, tx, rx, 13)) return false;
  *dx = (int16_t)((uint16_t)rx[3] | ((uint16_t)rx[4] << 8)); *dy = (int16_t)((uint16_t)rx[5] | ((uint16_t)rx[6] << 8)); *squal = rx[7];   /* [recall] burst layout, little endian deltas */
  return true;
}
/* ---------------- range sensor ---------------- */
bool tof_init(hal_t *h) {
  uint8_t id[2], st = 0;
  if (!hal_i2c_read16(h, CX_I2C_SB_TOF, 0x29u, TOF_REG_MODEL_ID, id, 2) || id[0] != 0xEAu || id[1] != 0xCCu) return false;   /* model id 0xEACC [recall] */
  for (int k = 0; k < 10; ++k) { if (hal_i2c_read16(h, CX_I2C_SB_TOF, 0x29u, TOF_REG_FW_STATUS, &st, 1) && (st & 1u)) break; hal_delay_us(h, 1000u); }
  if (!(st & 1u)) return false;
  const uint8_t go = 0x40u;                                                                                     /* back-to-back ranging [recall] */
  return hal_i2c_write16(h, CX_I2C_SB_TOF, 0x29u, TOF_REG_MODE_START, &go, 1);
}
bool tof_read(hal_t *h, bool ready_level, uint16_t *mm, uint8_t *status) {
  uint8_t hv = 0, b[2], st = 0;
  if (!hal_i2c_read16(h, CX_I2C_SB_TOF, 0x29u, TOF_REG_HV_STATUS, &hv, 1)) return false;
  if (((hv & 1u) != 0u) != ready_level) return false;
  if (!hal_i2c_read16(h, CX_I2C_SB_TOF, 0x29u, TOF_REG_RANGE_STATUS, &st, 1) || !hal_i2c_read16(h, CX_I2C_SB_TOF, 0x29u, TOF_REG_RANGE_MM, b, 2)) return false;
  const uint8_t one = 1u; (void)hal_i2c_write16(h, CX_I2C_SB_TOF, 0x29u, TOF_REG_INT_CLEAR, &one, 1);
  *mm = (uint16_t)(((uint16_t)b[0] << 8) | b[1]); *status = st; return true;
}
/* ---------------- derived values ---------------- */
float sb_range_agl(float r, const float a[3]) {
  const float n = cx_sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  return n > 1.0f ? r * cx_clampf(cx_absf(a[2]) / n, 0.0f, 1.0f) : r;                                          /* on the GROUND only: the sensor looks along body z and the accelerometer reads gravity.  Not used in flight (stage 7, D6) */
}
void sb_flow_velocity(const sb_cfg *c, const float counts[2], float dt, const float g[3], float h, float v[2]) {
  const float k = c->flow_rad_per_count / (dt > 1e-4f ? dt : 1e-4f);
  const float rx = counts[0] * k, ry = counts[1] * k;                                                           /* rad/s seen by the sensor */
  v[0] = c->axis_sign[0] * (rx - g[1]) * h; v[1] = c->axis_sign[1] * (ry + g[0]) * h;                           /* rotation about body y shifts the image along x: remove it [assumed axes, same convention as the usual downward optical flow] */
}
/* ---------------- link ---------------- */
static uint8_t link_cb(void *u, uint8_t cmd, const uint8_t *a, uint8_t n, uint8_t *out, uint8_t *nout) {
  sboard_t *s = (sboard_t *)u; s->n_cmd++; *nout = 0;
  switch (cmd) {
    case RING_CMD_STATUS:                                                                                       /* flags, imu fails (u16), n_tx (u32), flow bad (u16), tof bad (u16), firmware 0.2 */
      out[0] = s->flags; cx_put_u16(out + 1, (uint16_t)(s->n_imu_fail > 0xFFFFu ? 0xFFFFu : s->n_imu_fail)); cx_put_u32(out + 3, s->n_tx);
      cx_put_u16(out + 7, (uint16_t)(s->n_flow_bad > 0xFFFFu ? 0xFFFFu : s->n_flow_bad)); cx_put_u16(out + 9, (uint16_t)(s->n_tof_bad > 0xFFFFu ? 0xFFFFu : s->n_tof_bad)); out[11] = 0; out[12] = 2; *nout = 13; return RING_ST_OK;
    case RING_CMD_SENSOR_STREAM:                                                                                /* args: on (1 byte) */
      if (n < 1) return RING_ST_BAD_ARG;
      s->stream_on = a[0] != 0; s->flags = (uint8_t)(s->stream_on ? (s->flags | SB_F_STREAM_ON) : (s->flags & ~SB_F_STREAM_ON)); out[0] = s->flags; *nout = 1; return RING_ST_OK;
    default: return RING_ST_UNKNOWN_CMD;
  }
}
/* ---------------- tasks ---------------- */
void sb_task_link(void *ctx) { sboard_t *s = (sboard_t *)ctx; ring_slave_poll(&s->link); }
void sb_task_imu(void *ctx) {
  sboard_t *s = (sboard_t *)ctx; hal_t *h = &s->hal; imu_sample m;
  if (imu_read_dev(h, CX_SPI_SB_IMU2, &m) && cx_isfinite(m.acc[2])) {
    s->n_imu_ok++; s->imu_fail_run = 0; s->flags |= SB_F_IMU_OK;
    for (int i = 0; i < 3; ++i) { s->pkt.gyro[i] = m.gyr[i]; s->pkt.acc[i] = m.acc[i]; }
    s->gacc[0] += m.gyr[0]; s->gacc[1] += m.gyr[1]; s->gacc_n++;
    s->pkt.valid = (uint8_t)(s->pkt.valid | SENS_V_GYRO | SENS_V_ACC);
  } else {
    s->n_imu_fail++; if (s->imu_fail_run < 255u) s->imu_fail_run++;
    if (s->imu_fail_run > 5u) { s->flags = (uint8_t)(s->flags & ~SB_F_IMU_OK); s->pkt.valid = (uint8_t)(s->pkt.valid & ~(SENS_V_GYRO | SENS_V_ACC)); }
  }
  s->pkt.t_us = hal_time_us(h);
  s->pkt.valid = (uint8_t)((s->pkt.valid & (uint8_t)~(unsigned)(SENS_V_FLOW_HW | SENS_V_TOF_HW)) | ((s->flags & SB_F_FLOW_OK) ? SENS_V_FLOW_HW : 0u) | ((s->flags & SB_F_TOF_OK) ? SENS_V_TOF_HW : 0u));   /* stage 7 (D9): the packet says whether the two sensors answered at boot */
  if (!s->stream_on) return;
  uint8_t pl[SENS_PAYLOAD_LEN]; const size_t n = sens_payload(pl, (uint8_t)s->n_tx, &s->pkt);
  if (ring_slave_stream(&s->link, RING_CMD_SENSOR_STREAM, pl, (uint8_t)n)) s->n_tx++; else s->n_tx_skipped++;      /* the bus is busy with a request or its reply: this ms is skipped, the next packet carries the newer data */
}
void sb_task_flow(void *ctx) {
  sboard_t *s = (sboard_t *)ctx; hal_t *h = &s->hal; int16_t dx, dy; uint8_t q;
  if (!(s->flags & SB_F_FLOW_OK) || !flow_read(h, &dx, &dy, &q)) { s->n_flow_bad++; s->pkt.valid = (uint8_t)(s->pkt.valid & ~SENS_V_FLOW); return; }
  s->n_flow++; s->pkt.quality = q;
  const uint32_t now = hal_time_us(h); const float dt = s->flow_acc_us ? (float)(uint32_t)(now - s->flow_acc_us) * 1e-6f : 0.02f; s->flow_acc_us = now;
  const float counts[2] = { (float)dx, (float)dy }; float v[2];
  sb_flow_velocity(&s->cfg, counts, dt, s->pkt.gyro, s->range_valid ? s->range_m : 0.0f, v);
  (void)v;
  /* stage 7: a window of the last N reads.  The gyro is the mean over each read interval (summed at 1 kHz in sb_task_imu), not the sample at the instant of the read. */
  const uint8_t nw = (uint8_t)(s->cfg.flow_window_n < 1u ? 1u : (s->cfg.flow_window_n > SB_FLOW_WIN_MAX ? SB_FLOW_WIN_MAX : s->cfg.flow_window_n));
  const float gn = s->gacc_n ? 1.0f / (float)s->gacc_n : 0.0f;
  s->win_cnt[s->win_idx][0] = counts[0]; s->win_cnt[s->win_idx][1] = counts[1]; s->win_gyro[s->win_idx][0] = s->gacc[0] * gn; s->win_gyro[s->win_idx][1] = s->gacc[1] * gn; s->win_dt[s->win_idx] = dt;
  s->win_idx = (uint8_t)((s->win_idx + 1u) % SB_FLOW_WIN_MAX); if (s->win_n < nw) s->win_n++;
  s->gacc[0] = s->gacc[1] = 0.0f; s->gacc_n = 0;
  const bool ok = q >= s->cfg.squal_min && s->range_valid && (s->pkt.valid & SENS_V_GYRO);
  if (!ok) { s->win_n = 0; s->pkt.valid = (uint8_t)(s->pkt.valid & ~SENS_V_FLOW); return; }              /* a gap restarts the window */
  float cs[2] = { 0.0f, 0.0f }, gs[3] = { 0.0f, 0.0f, 0.0f }, T = 0.0f;
  for (uint8_t i = 0; i < s->win_n; ++i) {
    const uint8_t k = (uint8_t)((s->win_idx + SB_FLOW_WIN_MAX - 1u - i) % SB_FLOW_WIN_MAX);
    cs[0] += s->win_cnt[k][0]; cs[1] += s->win_cnt[k][1]; gs[0] += s->win_gyro[k][0] * s->win_dt[k]; gs[1] += s->win_gyro[k][1] * s->win_dt[k]; T += s->win_dt[k];
  }
  gs[0] /= T; gs[1] /= T;
  sb_flow_velocity(&s->cfg, cs, T, gs, s->range_m, v);
  s->pkt.flow[0] = v[0]; s->pkt.flow[1] = v[1]; s->pkt.valid |= SENS_V_FLOW;
}
void sb_task_range(void *ctx) {
  sboard_t *s = (sboard_t *)ctx; hal_t *h = &s->hal; uint16_t mm; uint8_t st;
  if (!(s->flags & SB_F_TOF_OK)) { s->pkt.valid = (uint8_t)(s->pkt.valid & ~SENS_V_RANGE); return; }
  if (!tof_read(h, s->cfg.tof_ready_level, &mm, &st)) return;                         /* no new sample yet: keep the latched value */
  s->n_tof++;
  const float r = (float)mm * 0.001f; s->range_valid = st == 0 && r > 0.02f && r < s->cfg.range_max_m;      /* status 0 = range valid [recall: RangeStatus 9 in the vendor API after the mapping, 0 here: the raw register differs, UNPROVEN] */
  if (!s->range_valid) { s->n_tof_bad++; s->pkt.valid = (uint8_t)(s->pkt.valid & ~SENS_V_RANGE); return; }
  s->range_m = r; s->pkt.range = r; s->pkt.valid |= SENS_V_RANGE;        /* slant range: the flight board applies its attitude estimate (ctrl_tilt_cos) */
}
void sb_init(sboard_t *s, const sb_cfg *c) {
  const sb_cfg cfg = *c; memset(((uint8_t *)s) + sizeof(hal_t), 0, sizeof *s - sizeof(hal_t));
  s->cfg = cfg; hal_t *h = &s->hal;
  ring_slave_init(&s->link, h, CX_UART_SB_LINK, CXP_SB_LINK_DE, RING_ADDR_SENSOR, link_cb, s);
  s->stream_on = true; s->flags = SB_F_STREAM_ON;
  if (imu_init_dev(h, CX_SPI_SB_IMU2, cfg.imu_odr_code)) s->flags |= SB_F_IMU_OK;
  hal_gpio_write(h, CXP_SB_FLOW_RST, true); if (flow_init(h)) s->flags |= SB_F_FLOW_OK;
  hal_gpio_write(h, CXP_SB_TOF_XSHUT, true); if (tof_init(h)) s->flags |= SB_F_TOF_OK;
  s->t_init_us = hal_time_us(h);
  s->tasks[0] = (cx_task){ "link", 100u, 0, sb_task_link, 0, 0 };
  s->tasks[1] = (cx_task){ "imu", 1000u, 0, sb_task_imu, 0, 0 };
  s->tasks[2] = (cx_task){ "flow", 20000u, 0, sb_task_flow, 0, 0 };
  s->tasks[3] = (cx_task){ "range", 33333u, 0, sb_task_range, 0, 0 };
  cx_sched_init(s->tasks, 4, hal_time_us(h));
}
void sb_step(sboard_t *s, uint32_t dt_us) {
#ifdef CX_HOST_BUILD
  hal_host_advance(&s->hal, dt_us);
  if (s->hal.hang) return;
#else
  (void)dt_us;
#endif
  cx_sched_run(&s->hal, s->tasks, 4, s);
}
