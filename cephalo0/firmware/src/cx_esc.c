#include <string.h>
#include "cx/cx_esc.h"
#include "cx/cx_math.h"

#define INV_SQRT3 0.57735026919f
#define ENC_COUNTS 16384
#define AMPS_PER_LSB 0.040283203125f            /* [repo hw_interface_power.json ADC_IA: 0.02 V/A, zero code 2048] */
#define VBUS_PER_LSB 0.0088623046875f           /* [repo ADC_VBUS: 100 k / 10 k] */
#define V12_PER_LSB 0.00322265625f

void esc_default_cfg(esc_cfg *c, bool rotor_b) {
  memset(c, 0, sizeof *c);
  c->winding_ntc = true;                                                  /* stage 7 (D13): PB14 = ADC1_IN5, net NTC_W, divider R40 10k / NTC / R41 1k / C39 100n, accepted by the board engineer [hw_interface_power_v3.json answers D1] */
  c->r = 0.060f; c->l = 51.5e-6f; c->ke_mech = 0.0525f; c->pole_pairs = 21.0f; c->i_bw_hz = 500.0f;
  c->inertia = rotor_b ? 0.02425f : 0.02779f; c->speed_bw_hz = 6.0f;     /* [repo power JSON speed_loop_bandwidth_Hz 6.0] */
  c->i_max = 45.0f; c->i_break_sw = 55.0f; c->tq_pos_max = 3.6f; c->tq_neg_max = 3.0f; c->m_max = 0.96f;
  c->vbus_start_min = 26.4f; c->vbus_run_min = 21.0f; c->vbus_derate_hi = 27.0f; c->vbus_derate_lo = 24.0f;
  c->vbus_brake_stop = 35.0f; c->vbus_coast = 38.0f; c->vbus_release = 35.5f; c->vbus_max_trip = 42.0f;
  c->t_fet_derate = 100.0f; c->t_fet_fault = 130.0f; c->t_wind_warn = 115.0f; c->t_wind_abort = 130.0f; c->t_wind_fault = 150.0f; c->ntc_beta = 3380.0f;
  c->park_cut_deg = 0.15f; c->park_torque = 0.47f; c->park_offset_deg = 0.0f; c->omega_slew = 400.0f; c->brake_decel = 150.0f;
  c->loop_hz = 10000.0f; c->cmd_timeout_us = 20000u; c->node = rotor_b ? CAN_NODE_ESC_B : CAN_NODE_ESC_A;
}

static void set_state(esc_t *e, uint8_t s) { if (e->state != s) { e->state = s; e->state_us = hal_time_us(&e->hal); } }

static void esc_task_idle(void *ctx);
void esc_init(esc_t *e, const esc_cfg *c) {
  const esc_cfg cfg = *c;
  memset(((uint8_t *)e) + sizeof(hal_t), 0, sizeof *e - sizeof(hal_t));
  e->cfg = cfg;
  const float wi = CX_TWO_PI_F * cfg.i_bw_hz, ww = CX_TWO_PI_F * cfg.speed_bw_hz;
  e->kp_i = cfg.l * wi; e->ki_i = cfg.r * wi;
  e->lambda_e = cfg.ke_mech / cfg.pole_pairs; e->kt = 1.5f * cfg.ke_mech;
  e->kp_w = cfg.inertia * ww; e->ki_w = e->kp_w * ww * 0.25f;          /* PI zero at a quarter of the loop bandwidth */
  e->dt_i = 1.0f / cfg.loop_hz; e->dt_w = 1.0f / 2000.0f;
  e->state = ESC_ST_INIT; e->derate = 1.0f; e->t_fet = 25.0f; e->t_wind = 25.0f; e->tq_limit_cmd = cfg.tq_pos_max;
  e->tasks[0] = (cx_task){"foc", (uint32_t)(1.0e6f / cfg.loop_hz + 0.5f), 0, esc_task_fast, 0, 0};
  if (cfg.fast_in_isr) e->tasks[0].fn = esc_task_idle;                  /* the interrupt calls esc_task_fast */
  e->tasks[1] = (cx_task){"speed", 500, 0, esc_task_speed, 0, 0};
  e->tasks[2] = (cx_task){"comm_rx", 100, 0, esc_task_comm, 0, 0};
  e->tasks[3] = (cx_task){"telem", 2000, 0, esc_task_telem, 0, 0};
  e->tasks[4] = (cx_task){"slow", 1000, 0, esc_task_slow, 0, 0};
  cx_sched_init(e->tasks, 5, hal_time_us(&e->hal));
  hal_pwm_enable(&e->hal, false); hal_pwm_set(&e->hal, 0, 0, 0);
  e->state_us = hal_time_us(&e->hal);
}

static void esc_task_idle(void *ctx) { (void)ctx; }
void esc_step(esc_t *e, uint32_t dt_us) {
#ifdef CX_HOST_BUILD
  hal_host_advance(&e->hal, dt_us);
  if (e->hal.hang) return;
#else
  (void)dt_us;
#endif
  cx_sched_run(&e->hal, e->tasks, 5, e);
}

static float derate_bus(const esc_cfg *c, float vbus) {
  if (vbus >= c->vbus_derate_hi) return 1.0f;
  if (vbus <= c->vbus_derate_lo) return 0.3f;
  return 0.3f + 0.7f * (vbus - c->vbus_derate_lo) / (c->vbus_derate_hi - c->vbus_derate_lo);   /* linear 1.0 -> 0.3 between 27 and 24 V [repo firmware_limits_used_in_sim] */
}

static void bridge_off(esc_t *e) {
  hal_pwm_enable(&e->hal, false);
  hal_pwm_set(&e->hal, 0, 0, 0);
  e->int_d = 0.0f; e->int_q = 0.0f; e->id_ref = 0.0f; e->iq_ref = 0.0f;
}

/* ---------------- fast task: sample, estimate angle, FOC, SVPWM ---------------- */
void esc_task_fast(void *ctx) {
  esc_t *e = (esc_t *)ctx; const esc_cfg *c = &e->cfg;
  cx_esc_raw s; hal_esc_sample(&e->hal, &s);
  e->n_fast++;
  e->ia = ((float)s.ia - 2048.0f) * AMPS_PER_LSB; e->ib = ((float)s.ib - 2048.0f) * AMPS_PER_LSB; e->ic = ((float)s.ic - 2048.0f) * AMPS_PER_LSB;
  e->vbus = (float)s.vbus * VBUS_PER_LSB;
  /* encoder: 14 bit per electrical turn.  Unwrap by the signed 14-bit difference.  A jump of more than a quarter turn between two samples is not a real motion (at 2060 rpm a
     tick moves 0.0054 of an electrical turn x 14 = 0.075 turn) and is flagged. */
  e->angle14 = (uint16_t)(s.angle14 & 0x3FFFu);
  if (e->angle_valid) {
    int32_t d = (int32_t)e->angle14 - (int32_t)e->angle_prev;
    if (d > ENC_COUNTS / 2) d -= ENC_COUNTS; else if (d < -ENC_COUNTS / 2) d += ENC_COUNTS;
    if (d > ENC_COUNTS / 4 || d < -ENC_COUNTS / 4) e->fault_bits |= ESC_F_ENCODER;
    e->e_count += d;
  }
  e->angle_prev = e->angle14; e->angle_valid = true;
  if (s.enc_error) e->fault_bits |= ESC_F_ENCODER;
  if (s.index_edge) { e->idx_count = e->e_count; e->idx_valid = true; e->idx_events++; }
  /* hardware break (FAULT_N low or comparator) */
  const bool line_low = !hal_gpio_read(&e->hal, CXP_ESC_FAULT_N);
  const bool brk_latched = hal_pwm_break_flag(&e->hal);
  if (line_low) { e->brk_seen = true; e->armed = false; e->need_new_arm = true; bridge_off(e); set_state(e, ESC_ST_BREAK_HELD); e->fault_bits |= ESC_F_BREAK; return; }
  if (brk_latched || e->state == ESC_ST_BREAK_HELD) {   /* line is high again: the TIM1 break flag can be cleared now (it cannot be while the input is low), then wait for a fresh arm command */
    hal_pwm_break_clear(&e->hal); e->fault_bits = (uint8_t)(e->fault_bits & ~ESC_F_BREAK); e->release_us = hal_time_us(&e->hal);
    e->armed = false; e->need_new_arm = true; bridge_off(e); set_state(e, ESC_ST_WAIT_ARM);
  }
  /* supervisory trips (software, the hardware comparator is the fast path) */
  const float imax = cx_maxf(cx_absf(e->ia), cx_maxf(cx_absf(e->ib), cx_absf(e->ic)));
  if (imax > c->i_break_sw) e->fault_bits |= ESC_F_OVERCURRENT;
  if (e->vbus > c->vbus_max_trip) e->fault_bits |= ESC_F_OVERVOLT;
  const bool running = (e->state == ESC_ST_RUN || e->state == ESC_ST_BRAKE || e->state == ESC_ST_CREEP || e->state == ESC_ST_PARKED);
  if (running && e->vbus < c->vbus_run_min) e->fault_bits |= ESC_F_UNDERVOLT;
  if (e->t_fet >= c->t_fet_fault || e->t_wind >= c->t_wind_fault) e->fault_bits |= ESC_F_OVERTEMP;
  const uint8_t latch_mask = (uint8_t)(ESC_F_OVERCURRENT | ESC_F_OVERVOLT | ESC_F_UNDERVOLT | ESC_F_OVERTEMP | ESC_F_ENCODER);
  if ((e->fault_bits & latch_mask) && e->state != ESC_ST_FAULT) { bridge_off(e); e->armed = false; set_state(e, ESC_ST_FAULT); }
  if (e->state == ESC_ST_FAULT || e->state == ESC_ST_COAST || e->state == ESC_ST_WAIT_ARM || e->state == ESC_ST_INIT || !e->armed) {
    if (hal_pwm_output_enabled(&e->hal)) bridge_off(e);
    return;
  }
  if (e->state == ESC_ST_PARKED && hal_time_us(&e->hal) - e->park_cut_us > 20000u) { bridge_off(e); return; }
  /* ---- FOC ---- */
  const uint32_t e14 = (uint32_t)(e->angle14 + c->enc_offset_counts) & 0x3FFFu;
  float adv = e->omega_e * e->dt_i * 1.5f;                       /* 1.5 sample delay: ADC at the PWM centre, new duty applied one period later [calc] */
  adv = adv * (65536.0f / CX_TWO_PI_F);
  const uint16_t ph0 = (uint16_t)(e14 << 2);                      /* angle at the sample: used to rotate the MEASURED currents (found by the simulation: using the advanced angle here put 16 A into Id at 2060 rpm) */
  const uint16_t ph = (uint16_t)((uint32_t)ph0 + (uint32_t)(int32_t)adv);   /* angle at the middle of the next PWM period: used for the voltage vector */
  float sn0, cs0, sn, cs; cx_sincos_turns16(ph0, &sn0, &cs0); cx_sincos_turns16(ph, &sn, &cs);
  const float ia = e->ia, ib = e->ib;
  const float i_al = ia, i_be = (ia + 2.0f * ib) * INV_SQRT3;
  e->id = cs0 * i_al + sn0 * i_be; e->iq = -sn0 * i_al + cs0 * i_be;
  const float vmax = c->m_max * e->vbus * INV_SQRT3;               /* inscribed circle of the SVPWM hexagon: vbus / sqrt(3) at modulation 1 */
  const float ed = e->id_ref - e->id, eq = e->iq_ref - e->iq;
  float vd = e->kp_i * ed + e->int_d - e->omega_e * c->l * e->iq;
  float vq = e->kp_i * eq + e->int_q + e->omega_e * (c->l * e->id + e->lambda_e);
  const float m2 = vd * vd + vq * vq;
  float scale = 1.0f;
  if (m2 > vmax * vmax && m2 > 0.0f) scale = vmax / cx_sqrtf(m2);
  const float vd_s = vd * scale, vq_s = vq * scale;
  if (scale >= 1.0f) { e->int_d += e->ki_i * ed * e->dt_i; e->int_q += e->ki_i * eq * e->dt_i; }
  else {                                                           /* clamped: integrate only if the error pulls the vector back inside (conditional integration) */
    if (ed * (vd_s - vd) >= 0.0f) e->int_d += e->ki_i * ed * e->dt_i;
    if (eq * (vq_s - vq) >= 0.0f) e->int_q += e->ki_i * eq * e->dt_i;
  }
  e->int_d = cx_clampf(e->int_d, -vmax, vmax); e->int_q = cx_clampf(e->int_q, -vmax, vmax);
  e->vd = vd_s; e->vq = vq_s;
  const float va = cs * vd_s - sn * vq_s, vb = sn * vd_s + cs * vq_s;
  const float u = va, v = -0.5f * va + 0.8660254f * vb, w = -0.5f * va - 0.8660254f * vb;
  const float vmn = cx_minf(u, cx_minf(v, w)), vmx = cx_maxf(u, cx_maxf(v, w));
  const float off = -0.5f * (vmx + vmn);
  const float inv_vbus = e->vbus > 5.0f ? 1.0f / e->vbus : 0.0f;       /* bus voltage compensation: duties scale with the measured bus */
  const float per = 4250.0f;                                           /* 170 MHz / 20 kHz / 2, centre aligned [calc, clock tree is recall] */
  const float du = cx_clampf(0.5f + (u + off) * inv_vbus, 0.0f, 1.0f), dv = cx_clampf(0.5f + (v + off) * inv_vbus, 0.0f, 1.0f), dw = cx_clampf(0.5f + (w + off) * inv_vbus, 0.0f, 1.0f);
  hal_pwm_set(&e->hal, (uint16_t)(du * per), (uint16_t)(dv * per), (uint16_t)(dw * per));
  hal_pwm_enable(&e->hal, true);
  e->ibus = 1.5f * (vd_s * e->id + vq_s * e->iq) * inv_vbus;
}

/* ---------------- speed task (2 kHz) ---------------- */
void esc_task_speed(void *ctx) {
  esc_t *e = (esc_t *)ctx; const esc_cfg *c = &e->cfg;
  const int32_t dn = e->e_count - e->e_count_prev_speed; e->e_count_prev_speed = e->e_count;
  const float w_mech = (float)dn / (float)ENC_COUNTS * CX_TWO_PI_F / c->pole_pairs / e->dt_w;
  e->omega_f += 0.35f * (w_mech - e->omega_f);                           /* first order filter, corner about 150 Hz at 2 kHz */
  e->omega = e->omega_f; e->omega_e = e->omega * c->pole_pairs;
  if (!e->armed || e->state == ESC_ST_FAULT || e->state == ESC_ST_COAST || e->state == ESC_ST_WAIT_ARM || e->state == ESC_ST_BREAK_HELD || e->state == ESC_ST_INIT) {
    e->int_w = 0.0f; e->iq_ref = 0.0f; e->id_ref = 0.0f; e->omega_ref = e->omega; return;
  }
  if (e->state == ESC_ST_PARKED) { e->iq_ref = 0.0f; e->id_ref = 0.0f; e->int_w = 0.0f; return; }
  /* bus voltage handling */
  float tq_pos = cx_minf(e->tq_limit_cmd, c->tq_pos_max), tq_neg = c->tq_neg_max;
  const float tmax_i = c->i_max * e->kt;
  tq_pos = cx_minf(tq_pos, tmax_i); tq_neg = cx_minf(tq_neg, tmax_i);
  const float dr = cx_minf(derate_bus(c, e->vbus), e->derate);
  tq_pos *= dr;
  if (e->vbus > c->vbus_brake_stop) {                                    /* regeneration raises the bus: fade the braking torque out between 35 and 38 V */
    const float f = cx_clampf((c->vbus_coast - e->vbus) / (c->vbus_coast - c->vbus_brake_stop), 0.0f, 1.0f); tq_neg *= f;
  }
  float target = e->omega_ref_cmd, slew = c->omega_slew;
  if (e->state == ESC_ST_BRAKE) { target = 0.0f; slew = c->brake_decel; }
  if (e->state == ESC_ST_CREEP) { tq_pos = cx_minf(tq_pos, c->park_torque); tq_neg = cx_minf(tq_neg, c->park_torque); }
  const float step = slew * e->dt_w;
  e->omega_ref += cx_clampf(target - e->omega_ref, -step, step);
  const float err = e->omega_ref - e->omega;
  float tq = e->kp_w * err + e->int_w;
  const float tq_sat = cx_clampf(tq, -tq_neg, tq_pos);
  if (tq == tq_sat || tq * err < 0.0f) e->int_w += e->ki_w * err * e->dt_w;            /* anti-windup: no integration into the limit */
  e->int_w = cx_clampf(e->int_w, -tq_neg, tq_pos);
  e->tq_cmd = tq_sat;
  /* park creep: cut the torque a fraction of a degree before the index (the pin and the notch do the rest) */
  if (e->state == ESC_ST_CREEP && e->idx_valid) {
    const float n_mech = (float)ENC_COUNTS * c->pole_pairs;
    const float cut_counts = c->park_cut_deg / 360.0f * n_mech, off_counts = c->park_offset_deg / 360.0f * n_mech;
    const float rel = (float)(e->e_count - e->idx_count);               /* counts since the last index event */
    const float dist = (e->park_dir >= 0) ? (n_mech + off_counts - rel) : (rel - off_counts);   /* counts left to the index in the direction of travel */
    if (dist <= cut_counts && dist > -0.25f * n_mech) { e->tq_cmd = 0.0f; e->int_w = 0.0f; e->park_cut_us = hal_time_us(&e->hal); set_state(e, ESC_ST_PARKED); e->iq_ref = 0.0f; return; }
  }
  e->id_ref = 0.0f;                                                      /* Id = 0 */
  e->iq_ref = cx_clampf(e->tq_cmd / e->kt, -c->i_max, c->i_max);
}

/* ---------------- CAN: command receive, state machine inputs ---------------- */
static bool fault_cause_active(const esc_t *e) {
  const esc_cfg *c = &e->cfg;
  const float imax = cx_maxf(cx_absf(e->ia), cx_maxf(cx_absf(e->ib), cx_absf(e->ic)));
  if (imax > c->i_break_sw || e->vbus > c->vbus_max_trip) return true;
  if (e->vbus < c->vbus_run_min && e->vbus > 5.0f) return true;
  return e->t_fet >= c->t_fet_fault || e->t_wind >= c->t_wind_fault;
}
static void apply_cmd(esc_t *e, const esc_cmd *m) {
  const uint32_t now = hal_time_us(&e->hal);
  e->cmd = *m; e->have_cmd = true; e->last_cmd_us = now; e->seq_echo = m->seq;
  e->omega_ref_cmd = m->omega_cmd; e->tq_limit_cmd = m->torque_limit > 0.001f ? m->torque_limit : e->cfg.tq_pos_max;
  e->fault_bits = (uint8_t)(e->fault_bits & ~ESC_F_CMD_TIMEOUT);
  const bool arm_flag = (m->flags & ESC_FLAG_ARM) != 0;
  const bool pin_ok = hal_gpio_read(&e->hal, CXP_ESC_FAULT_N);
  if (!arm_flag || m->mode == ESC_MODE_COAST) {
    if (e->state == ESC_ST_FAULT && (uint32_t)(now - e->state_us) > 50000u && !fault_cause_active(e)) {      /* acknowledged by the flight board: coast command, 50 ms after the trip, cause gone */
      e->fault_bits = (uint8_t)(e->fault_bits & ~(ESC_F_OVERCURRENT | ESC_F_OVERVOLT | ESC_F_UNDERVOLT | ESC_F_OVERTEMP | ESC_F_ENCODER)); set_state(e, ESC_ST_WAIT_ARM);
    }
    if (e->state != ESC_ST_FAULT && e->state != ESC_ST_BREAK_HELD) { e->armed = false; bridge_off(e); set_state(e, arm_flag ? ESC_ST_COAST : ESC_ST_WAIT_ARM); }
    if (e->state == ESC_ST_PARKED && !arm_flag) { set_state(e, ESC_ST_WAIT_ARM); e->armed = false; }
    return;
  }
  if (e->state == ESC_ST_FAULT || e->state == ESC_ST_BREAK_HELD || !pin_ok) return;
  e->stop_latched = false;
  /* arming guard: FAULT_N high, an ARM flag in a command received after the release, bus voltage at the start level (BMS closed) */
  if (!e->armed) {
    if (e->vbus < e->cfg.vbus_start_min) return;
    e->armed = true; e->need_new_arm = false; set_state(e, ESC_ST_COAST); e->omega_ref = e->omega; e->int_w = 0.0f;
  }
  switch (m->mode) {
    case ESC_MODE_SPEED: if (e->state != ESC_ST_PARKED) { if (e->state != ESC_ST_RUN) e->omega_ref = e->omega; set_state(e, ESC_ST_RUN); } break;
    case ESC_MODE_BRAKE: if (e->state != ESC_ST_PARKED) set_state(e, ESC_ST_BRAKE); break;
    case ESC_MODE_PARK_CREEP:
      if (e->idx_valid && e->state != ESC_ST_PARKED && e->state != ESC_ST_CREEP) { e->park_dir = m->omega_cmd >= 0.0f ? 1 : -1; set_state(e, ESC_ST_CREEP); }
      break;
    case ESC_MODE_ARM: if (e->state != ESC_ST_PARKED && e->state != ESC_ST_RUN && e->state != ESC_ST_BRAKE && e->state != ESC_ST_CREEP) set_state(e, ESC_ST_COAST); break;
    default: break;
  }
}
void esc_task_comm(void *ctx) {
  esc_t *e = (esc_t *)ctx; cx_can_frame f;
  const bool line_ok = hal_gpio_read(&e->hal, CXP_ESC_FAULT_N);
  while (hal_can_recv(&e->hal, 0, &f)) {
    e->n_comm_rx++;
    if (!line_ok) continue;                         /* break held: commands that arrive now are stale by the time the line rises; a fresh ARM is required afterwards */
    if (can_is_stop(&f)) { e->armed = false; e->stop_latched = true; bridge_off(e); if (e->state != ESC_ST_FAULT && e->state != ESC_ST_BREAK_HELD) set_state(e, ESC_ST_WAIT_ARM); continue; }
    esc_cmd m;
    if (can_unpack_cmd(&f, e->cfg.node, &m)) { e->n_cmd_ok++; apply_cmd(e, &m); } else e->n_cmd_bad++;
  }
  /* command watchdog: no command for 20 ms -> coast */
  if (e->have_cmd && (uint32_t)(hal_time_us(&e->hal) - e->last_cmd_us) > e->cfg.cmd_timeout_us) {
    e->fault_bits |= ESC_F_CMD_TIMEOUT;
    if (e->armed || e->state == ESC_ST_RUN || e->state == ESC_ST_BRAKE || e->state == ESC_ST_CREEP) { e->armed = false; bridge_off(e); set_state(e, ESC_ST_COAST); }
  }
}
void esc_task_telem(void *ctx) {
  esc_t *e = (esc_t *)ctx; cx_can_frame f;
  esc_telem t = { e->omega, e->angle14, e->iq, e->vbus, e->ibus, cx_maxf(e->t_fet, e->t_wind), e->state, e->seq_echo, e->fault_bits };
  uint8_t fb = e->fault_bits;
  if (e->t_wind >= e->cfg.t_wind_abort) fb |= ESC_F_WINDING;
  t.fault_bits = fb;
  if (can_pack_telem(&f, e->cfg.node, &t) && hal_can_send(&e->hal, 0, &f)) e->n_telem_tx++;
}
void esc_task_slow(void *ctx) {
  esc_t *e = (esc_t *)ctx; const esc_cfg *c = &e->cfg;
  e->v12 = (float)hal_adc_read(&e->hal, CXP_ESC_ADC_V12) * V12_PER_LSB;
  e->t_fet = cx_ntc_celsius(hal_adc_read(&e->hal, CXP_ESC_ADC_NTC), c->ntc_beta);
  const uint16_t cw = c->winding_ntc ? hal_adc_read(&e->hal, CX_ADC_ESC_NTC_WINDING) : 0u;   /* D1: not read unless the board has the sensor */
  e->t_wind = cw ? cx_ntc_celsius(cw, c->ntc_beta) : 25.0f;                  /* code 0 = channel absent */
  float d = 1.0f;
  if (e->t_fet > c->t_fet_derate) d = cx_clampf(1.0f - 0.5f * (e->t_fet - c->t_fet_derate) / 20.0f, 0.5f, 1.0f);
  if (e->t_wind > c->t_wind_warn) d = cx_minf(d, cx_clampf(1.0f - 0.5f * (e->t_wind - c->t_wind_warn) / (c->t_wind_abort - c->t_wind_warn), 0.5f, 1.0f));
  e->derate = d;
  if (e->v12 > 0.5f && e->v12 < 9.5f) e->fault_bits |= ESC_F_UNDERVOLT;           /* gate-drive rail window 9.5 to 14 V [repo hw_interface_power ADC_V12 note] */
  if (e->v12 > 14.0f) e->fault_bits |= ESC_F_OVERVOLT;
}
