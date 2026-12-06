#include <string.h>
#include "cx/cx_flight.h"
#include "cx/cx_math.h"
#include "cx/cx_rotor.h"

#define LOCK_STOWED 0x09u     /* lock input bit 3p+0 of each arm: stow lock; 3p+1 prop stop; 3p+2 leg end.  Pattern [assumed], the repo has no lock map */
#define LOCK_PROP 0x12u
#define LOCK_LEGS 0x24u
#define ST_STATUS_LEN 33

static uint32_t now_ms(flight_t *f) { return hal_time_us(&f->hal) / 1000u; }
static void lg(flight_t *f, uint16_t code, uint16_t arg) { log_put(&f->log, now_ms(f), code, arg); }
static bool esc_speed_ok(const flight_t *f, int i) { return f->tel_seen[i] && (uint32_t)(hal_time_us((hal_t *)&f->hal) - f->tel_us[i]) < (uint32_t)f->cfg.esc_timeout_ms * 1000u; }   /* 20 ms = 10 telemetry periods at 500 Hz [repo hw_interface.json esc_can_frames.watchdog] */

void flight_init(flight_t *f) {
  const cx_cfg *c0; (void)c0;
  memset(((uint8_t *)f) + sizeof(hal_t), 0, sizeof *f - sizeof(hal_t));
  hal_t *h = &f->hal;
  log_init(&f->log); lg(f, LOG_BOOT, hal_reset_cause(h)); lg(f, LOG_VERSION, (uint16_t)((CX_FW_VERSION_MAJOR << 8) | CX_FW_VERSION_MINOR));
  cfg_load(h, &f->cfg);
  att_init(&f->att, 1000.0f);
  ctrl_params_flight(&f->cp); ctrl_init(&f->cs);
  fsm_init(&f->fsm);
  ring_master_init(&f->rm[0], h, CX_UART_FC_RING_A, CXP_FC_RINGA_DE); ring_master_init(&f->rm[1], h, CX_UART_FC_RING_B, CXP_FC_RINGB_DE);
  hal_uart_open(h, CX_UART_FC_RING_A, 1000000u, CX_UART_DE_SOFT); hal_uart_open(h, CX_UART_FC_RING_B, 1000000u, CX_UART_DE_SOFT);
  sens_rx_init(&f->sens, h, CX_UART_FC_SENSOR); radio_init(&f->radio, h, CX_UART_FC_RADIO);
  hal_uart_open(h, CX_UART_FC_STEER, 1000000u, CX_UART_DE_SOFT | CX_UART_ECHO);
  f->arms_at = AQ_STOWED; f->lock_expect[0] = f->lock_expect[1] = (uint8_t)LOCK_STOWED;
  f->boot_us = hal_time_us(h);
  hal_gpio_write(h, CXP_FC_MOTOR_EN_REQ, false); hal_gpio_write(h, CXP_FC_KILL_REQ, false); hal_gpio_write(h, CXP_FC_WD_ARM, true);
  f->tasks[0] = (cx_task){ "comm", 250u, 0, flight_task_comm, 0, 0 };
  f->tasks[1] = (cx_task){ "imu", 500u, 0, flight_task_imu, 0, 0 };
  f->tasks[2] = (cx_task){ "att", 1000u, 0, flight_task_att, 0, 0 };
  f->tasks[3] = (cx_task){ "ctrl", 2000u, 0, flight_task_ctrl, 0, 0 };
  f->tasks[4] = (cx_task){ "steer", 10000u, 0, flight_task_steer, 0, 0 };
  f->tasks[5] = (cx_task){ "fsm", 10000u, 0, flight_task_fsm, 0, 0 };
  f->tasks[6] = (cx_task){ "slow", 20000u, 0, flight_task_slow, 0, 0 };
  cx_sched_init(f->tasks, 7, hal_time_us(h));
  imu_init(h);
}
void flight_step(flight_t *f, uint32_t dt_us) {
#ifdef CX_HOST_BUILD
  hal_host_advance(&f->hal, dt_us);
  if (f->hal.hang) return;
#else
  (void)dt_us;                                   /* target: time comes from the hardware timer */
#endif
  cx_sched_run(&f->hal, f->tasks, 7, f);
}

/* ---------------- sensors and attitude ---------------- */
void flight_task_imu(void *ctx) {
  flight_t *f = (flight_t *)ctx; imu_sample s;
  if (!imu_read(&f->hal, &s) || !cx_isfinite(s.gyr[0]) || !cx_isfinite(s.acc[2])) { f->imu_fail++; if (f->imu_fail > 5) f->imu_ok = false; return; }
  if (s.gyr[0] == f->last_gyro0 && s.gyr[1] == f->imu.gyr[1] && s.gyr[2] == f->imu.gyr[2]) { if (++f->imu_frozen > 200u) f->imu_ok = false; } else { f->imu_frozen = 0; }   /* 200 identical samples at 2 kHz = 0.1 s (a real IMU has noise) */
  f->last_gyro0 = s.gyr[0]; f->imu_fail = 0; f->imu = s; if (f->imu_frozen <= 200u && f->imu_fail == 0) f->imu_ok = true;
  f->imu_hot = s.temp_c > 85.0f;
}
void flight_task_att(void *ctx) {
  flight_t *f = (flight_t *)ctx;
  const bool air = fsm_is_air(f->fsm.state);
  att_set_accel_gain(&f->att, air ? 0.0f : 1.0f);                       /* accelerometer gain 0 while the rotors turn: it measures thrust */
  if (air) {
    const float w = 0.5f * (f->tel[0].omega + f->tel[1].omega) / CX_TWO_PI_F;
    att_set_notches(&f->att, w, 1000.0f);
  }
  att_update(&f->att, f->imu.gyr, f->imu.acc, 0.001f); f->n_att++;
  hal_wdg_kick(&f->hal);
  f->wd_level = !f->wd_level; hal_gpio_write(&f->hal, CXP_FC_WD_KICK, f->wd_level);   /* external watchdog: toggle every ms */
}

/* ---------------- CAN, ring masters, sensor board, radio ---------------- */
static void ring_results(flight_t *f, int i) {
  ring_result r;
  while (ring_master_take(&f->rm[i], &r)) {
    const uint32_t now = hal_time_us(&f->hal);
    if (r.cmd == RING_CMD_STATUS && r.ok && r.len >= ST_STATUS_LEN) { memcpy(f->rstat[i], r.data, ST_STATUS_LEN); f->rstat_valid[i] = true; f->rstat_us[i] = now; aq_status(&f->aq[i], f->rstat[i], now); }
    else if (r.cmd == RING_CMD_SERVO_MOVE) aq_ack(&f->aq[i], r.ok ? r.status : 0xFFu, f->rm[i].link_ok, now);
    else if (r.cmd == RING_CMD_EFUSE_ENABLE && r.ok && r.status == RING_ST_OK) f->efuse_cmd_sent[i] = true;
  }
}
void flight_task_comm(void *ctx) {
  flight_t *f = (flight_t *)ctx; cx_can_frame fr;
  for (uint8_t i = 0; i < 2u; ++i) {                                    /* bus i carries ESC i only */
    while (hal_can_recv(&f->hal, i, &fr)) { esc_telem t; if (can_unpack_telem(&fr, i ? CAN_NODE_ESC_B : CAN_NODE_ESC_A, &t)) { f->tel[i] = t; f->tel_us[i] = hal_time_us(&f->hal); f->tel_seen[i] = true; f->n_tel_rx++; } }
  }
  for (int i = 0; i < 2; ++i) {
    ring_master_poll(&f->rm[i]); ring_results(f, i);
    aq_step st; const uint32_t now = hal_time_us(&f->hal);
    if (f->aq[i].state == AQ_SEND && ring_master_idle(&f->rm[i]) && aq_next(&f->aq[i], &st, now)) {
      const uint8_t a[6] = { st.bus, st.id, (uint8_t)st.pos, (uint8_t)(st.pos >> 8), (uint8_t)st.speed, (uint8_t)(st.speed >> 8) };
      if (ring_master_send(&f->rm[i], i ? RING_ADDR_ROTOR_B : RING_ADDR_ROTOR_A, RING_CMD_SERVO_MOVE, a, 6)) aq_sent(&f->aq[i], now);
    }
  }
  sens_rx_poll(&f->sens); radio_poll(&f->radio);
}

/* ---------------- ESC commands ---------------- */
static void send_esc(flight_t *f, int i, uint8_t mode, float w, float tq, uint16_t flags) {
  esc_cmd c = { mode, f->cmd_seq[i]++, w, tq, flags }; f->cmd[i] = c;
  cx_can_frame fr; if (can_pack_cmd(&fr, i ? CAN_NODE_ESC_B : CAN_NODE_ESC_A, &c) && hal_can_send(&f->hal, (uint8_t)i, &fr)) f->n_cmd_tx++;   /* one CAN bus per ESC [repo hw_interface.json esc_can_frames] */
}
void flight_task_ctrl(void *ctx) {
  flight_t *f = (flight_t *)ctx; hal_t *h = &f->hal; const fsm_state s = f->fsm.state; const uint32_t now = hal_time_us(h);
  if (f->last_ctrl_us) { const uint32_t gap = now - f->last_ctrl_us; if (gap > f->max_ctrl_gap_us) f->max_ctrl_gap_us = gap; } f->last_ctrl_us = now;
  float wa = 0.0f, wb = 0.0f;
  f->ctrl_active = (s == S_PROP_SPOOL || s == S_PROP_FLY || s == S_PROP_LAND);
  if (f->ctrl_active) {
    ctrl_in *in = &f->cin; const bool sens_fresh = f->sens.last_us && (uint32_t)(now - f->sens.last_us) < 5000u;
    for (int i = 0; i < 3; ++i) { in->gyro[i] = sens_fresh && (f->sens.last.valid & SENS_V_GYRO) ? f->sens.last.gyro[i] : f->imu.gyr[i]; in->accel[i] = sens_fresh && (f->sens.last.valid & SENS_V_ACC) ? f->sens.last.acc[i] : f->imu.acc[i]; }
    in->flow_valid = sens_fresh && (f->sens.last.valid & SENS_V_FLOW); in->rng_valid = sens_fresh && (f->sens.last.valid & SENS_V_RANGE);
    in->flow[0] = f->sens.last.flow[0]; in->flow[1] = f->sens.last.flow[1]; in->rng = f->sens.last.range;
    in->cmd_pos[0] = in->cmd_pos[1] = 0.0f; in->cmd_z = f->cfg.hover_z_m; in->cmd_psi = 0.0f; in->cmd_land = (s == S_PROP_LAND);
    ctrl_update(&f->cp, &f->cs, in, &f->cout); f->n_ctrl++;
    wa = f->cout.om_a; wb = f->cout.om_b; f->d_cmd[0] = f->cout.d_x; f->d_cmd[1] = f->cout.d_y;
    f->th_tilt_deg = cx_sqrtf(f->cout.diag[0] * f->cout.diag[0] + f->cout.diag[1] * f->cout.diag[1]) * 57.29578f;
    sens_rx_poll(&f->sens);
  } else f->th_tilt_deg = f->att.tilt_rad * 57.29578f;
  const bool unparking = (int32_t)(f->unpark_until_us - now) > 0;
  for (int i = 0; i < 2; ++i) {
    const float tqmax = 3.6f;
    switch (s) {
      case S_PROP_SPOOL: case S_PROP_FLY: case S_PROP_LAND:
        if (unparking) send_esc(f, i, ESC_MODE_COAST, 0.0f, 0.0f, 0);          /* release a parked rotor: a COAST without ARM takes the ESC out of PARKED */
        else send_esc(f, i, ESC_MODE_SPEED, i ? wb : wa, tqmax, ESC_FLAG_ARM);
        break;
      case S_SPINDOWN: send_esc(f, i, ESC_MODE_BRAKE, 0.0f, 3.0f, ESC_FLAG_ARM); break;
      case S_PARK: send_esc(f, i, ESC_MODE_PARK_CREEP, f->cfg.park_creep, 0.47f, ESC_FLAG_ARM); break;
      case S_BALL: case S_DEPLOY_PROP: case S_PROP_READY: case S_STOW_PROP: case S_DEPLOY_LEGS: case S_LEGS: case S_STOW_LEGS:
        if (s == S_PROP_READY && f->tel[i].state == ESC_ST_PARKED) send_esc(f, i, ESC_MODE_PARK_CREEP, f->cfg.park_creep, 0.47f, ESC_FLAG_ARM);   /* keep the parked state; the ESC ignores creep while PARKED */
        else send_esc(f, i, ESC_MODE_ARM, 0.0f, 0.0f, ESC_FLAG_ARM);
        break;
      case S_KILLED: { cx_can_frame fr; can_pack_stop(&fr); hal_can_send(h, 0, &fr); hal_can_send(h, 1, &fr); }   /* the broadcast stop goes out on both buses */
      /* fall through */
      default: send_esc(f, i, ESC_MODE_COAST, 0.0f, 0.0f, 0); break;
    }
  }
}

/* ---------------- steering (moving-mass pack on the slide servos, 100 Hz) ---------------- */
/* slide request in metres to a crank position in counts: slide = 40 mm x sin(theta), mechanical travel +-30 mm = +-48.59 deg of crank [repo body2/body_spec.json steering crank_r_mm, travel_mm]. */
uint16_t steer_pos_counts(float d_m) {
  const float x = cx_clampf(cx_clampf(d_m, -0.030f, 0.030f) / 0.040f, -1.0f, 1.0f);
  return (uint16_t)(2048.5f + cx_asinf(x) * (4096.0f / CX_TWO_PI_F));      /* round to the nearest count: truncation left the two directions one count apart */
}
void flight_task_steer(void *ctx) {
  flight_t *f = (flight_t *)ctx; float d[2] = { 0.0f, 0.0f };
  if (f->ctrl_active) { d[0] = f->d_cmd[0]; d[1] = f->d_cmd[1]; }
  else if (f->fsm.state == S_BALL && f->radio_seen) { d[0] = ((float)f->radio.ch[1] - 992.0f) / 820.0f * 0.030f; d[1] = ((float)f->radio.ch[0] - 992.0f) / 820.0f * 0.030f; }   /* sticks: full travel +-30 mm of slide (it was +-35 mm, past the crank limit, found in review) */
  uint8_t data[12], ids[2] = { 1, 2 }; uint8_t pkt[24];
  for (size_t i = 0; i < 2u; ++i) {
    const uint16_t pos = steer_pos_counts(d[i]);
    ft_put_word(FT_MODEL_STS3215, data + 6u * i, pos); ft_put_word(FT_MODEL_STS3215, data + 6u * i + 2u, 0); ft_put_word(FT_MODEL_STS3215, data + 6u * i + 4u, 0);
  }
  const size_t n = ft_build_sync_write(pkt, sizeof pkt, FT_REG_GOAL_POS, 6, ids, data, 2);
  if (n) { hal_gpio_write(&f->hal, CXP_FC_STEER_DIR, true); hal_uart_set_dir(&f->hal, CX_UART_FC_STEER, true); hal_uart_write(&f->hal, CX_UART_FC_STEER, pkt, (uint16_t)n); f->steer_tx++; }
}

/* ---------------- state machine task ---------------- */
static void enter_state(flight_t *f, fsm_state from, fsm_state to) {
  hal_t *h = &f->hal; (void)from;
  lg(f, LOG_STATE, (uint16_t)((unsigned)from << 8 | (unsigned)to));
  hal_gpio_write(h, CXP_FC_MOTOR_EN_REQ, fsm_motors_allowed(to));
  switch (to) {
    case S_DISARMED: f->efuse_cmd_sent[0] = f->efuse_cmd_sent[1] = false; { const uint8_t m = 0; for (int i = 0; i < 2; ++i) ring_master_send(&f->rm[i], i ? RING_ADDR_ROTOR_B : RING_ADDR_ROTOR_A, RING_CMD_EFUSE_ENABLE, &m, 1); } break;
    case S_BALL: { const uint8_t m = 0x0F; for (int i = 0; i < 2; ++i) ring_master_send(&f->rm[i], i ? RING_ADDR_ROTOR_B : RING_ADDR_ROTOR_A, RING_CMD_EFUSE_ENABLE, &m, 1); } break;
    case S_DEPLOY_PROP: case S_DEPLOY_LEGS: case S_STOW_PROP: case S_STOW_LEGS: {
      const uint8_t t = (to == S_DEPLOY_PROP) ? AQ_PROP : (to == S_DEPLOY_LEGS) ? AQ_LEGS : AQ_STOWED, from_a = (to == S_DEPLOY_PROP || to == S_DEPLOY_LEGS) ? AQ_STOWED : f->arms_at;
      for (int i = 0; i < 2; ++i) { aq_build(&f->aq[i], i != 0, from_a, t); aq_start(&f->aq[i]); }
      f->lock_expect[0] = f->lock_expect[1] = 0xFF;                      /* locks are released while moving: no lock check */
      break;
    }
    case S_PROP_SPOOL: ctrl_init(&f->cs); f->unpark_until_us = hal_time_us(h) + 40000u; f->park_pin_retracted = true; hal_gpio_write(h, CXP_FC_PARK_A_OUT, true); hal_gpio_write(h, CXP_FC_PARK_B_OUT, true);
      hal_gpio_write(h, CXP_FC_COMP_EN, true); break;
    case S_PARK: f->park_pin_retracted = false; hal_gpio_write(h, CXP_FC_PARK_A_OUT, false); hal_gpio_write(h, CXP_FC_PARK_B_OUT, false); break;   /* pin extends (spring) as the rotor creeps to the index [assumed polarity] */
    case S_HOLD_FAULT: for (int i = 0; i < 2; ++i) aq_abort(&f->aq[i]); break;
    case S_KILLED: hal_gpio_write(h, CXP_FC_KILL_REQ, true); hal_gpio_write(h, CXP_FC_MOTOR_EN_REQ, false); log_dump_flash(&f->log, h); break;
    default: break;
  }
  if (to == S_PROP_READY) { f->arms_at = AQ_PROP; f->lock_expect[0] = f->lock_expect[1] = (uint8_t)LOCK_PROP; }
  if (to == S_LEGS) { f->arms_at = AQ_LEGS; f->lock_expect[0] = f->lock_expect[1] = (uint8_t)LOCK_LEGS; }
  if (to == S_BALL && (from == S_STOW_PROP || from == S_STOW_LEGS)) { f->arms_at = AQ_STOWED; f->lock_expect[0] = f->lock_expect[1] = (uint8_t)LOCK_STOWED; }
}
static void feed(flight_t *f, fsm_event e) {
  const fsm_state before = f->fsm.state;
  fsm_feed(&f->fsm, e, &f->gi, now_ms(f));
  if (f->fsm.last_guard != GR_OK && f->fsm.last_guard != GR_STATE) lg(f, LOG_REJECT, (uint16_t)((unsigned)e << 8 | f->fsm.last_guard));
  if (f->fsm.state != before) enter_state(f, before, f->fsm.state);
}
void flight_event(flight_t *f, fsm_event e) { lg(f, LOG_CMD, (uint16_t)e); feed(f, e); }
static void fill_guard(flight_t *f) {
  fsm_guard_in *g = &f->gi; const uint32_t now = hal_time_us(&f->hal);
  g->selftest_ok = f->selftest_done && (f->selftest_bits & ST_REQUIRED) == ST_REQUIRED;
  g->armsw_ok = hal_gpio_read(&f->hal, CXP_FC_ARMSW_RD); g->estop_ok = hal_gpio_read(&f->hal, CXP_FC_ESTOP_RD);
  g->pack_v = f->pack_v_f; g->tilt_deg = f->att.tilt_rad * 57.29578f;
  for (int i = 0; i < 2; ++i) { g->esc_link[i] = esc_speed_ok(f, i); g->ring_link[i] = f->rm[i].link_ok && f->rstat_valid[i] && (uint32_t)(now - f->rstat_us[i]) < 200000u;
    g->esc_stopped[i] = esc_speed_ok(f, i) && cx_absf(f->tel[i].omega) < 1.0f && f->tel[i].state != ESC_ST_RUN && f->tel[i].state != ESC_ST_BRAKE; }
  const uint32_t severe = f->fault_active & ~((1u << F_COMPUTE_LOSS) | (1u << F_BARO_FAIL) | (1u << F_BATT_WARN) | (1u << F_RADIO_LOSS));
  g->fault_latched = severe != 0;
  g->batt_takeoff_min_v = f->cfg.takeoff_min_v; g->batt_deploy_min_v = f->cfg.deploy_min_v; g->tilt_max_deg = f->cfg.tilt_ground_max_deg;
  /* lock pattern the guard wants for the target of the command: the stowed pattern for any deploy, the prop pattern for takeoff */
  const uint8_t want = (f->fsm.state == S_PROP_READY) ? (uint8_t)LOCK_PROP : (uint8_t)LOCK_STOWED;
  g->locks_ok_for_target = f->rstat_valid[0] && f->rstat_valid[1] && (f->rstat[0][2] & want) == want && (f->rstat[1][2] & want) == want;
}
static uint32_t detect_faults(flight_t *f) {
  uint32_t m = 0; const uint32_t now = hal_time_us(&f->hal); const fsm_state s = f->fsm.state; const bool motors = fsm_motors_allowed(s);
  if (f->pack_v_f > 5.0f) { if (f->pack_v_f < f->cfg.batt_warn_v) m |= 1u << F_BATT_WARN; if (f->pack_v_f < f->cfg.batt_crit_v) m |= 1u << F_BATT_CRIT; }
  if (hal_gpio_read(&f->hal, CXP_FC_BMS_ALERT)) m |= 1u << F_BMS_ALERT;
  if (motors && s != S_BALL) for (int i = 0; i < 2; ++i) {
    if (!esc_speed_ok(f, i) && (uint32_t)(now - f->boot_us) > 500000u) m |= 1u << F_ESC_LINK;
    if (f->tel_seen[i] && (f->tel[i].fault_bits & (ESC_F_OVERCURRENT | ESC_F_UNDERVOLT | ESC_F_OVERVOLT | ESC_F_OVERTEMP | ESC_F_ENCODER)) ) m |= 1u << F_ESC_FAULT;
    if (f->tel_seen[i] && (f->tel[i].fault_bits & ESC_F_WINDING)) m |= 1u << F_ESC_WINDING;
    if (f->tel_seen[i] && f->tel[i].state == ESC_ST_FAULT) m |= 1u << F_ESC_FAULT;
  }
  if (!f->imu_ok && (uint32_t)(now - f->boot_us) > 100000u) m |= 1u << F_IMU_FAIL;
  const float tilt = fsm_is_air(s) ? f->th_tilt_deg : f->att.tilt_rad * 57.29578f;
  if (tilt > f->cfg.tilt_fault_deg && s != S_BOOT && s != S_DISARMED) m |= 1u << F_TILT;
  if (motors && (!f->rm[0].link_ok || !f->rm[1].link_ok)) m |= 1u << F_RING_LINK;
  for (int i = 0; i < 2; ++i) {
    const bool settled = f->lock_expect[i] != 0xFF && f->rstat_valid[i] && s != S_BOOT && s != S_DISARMED;
    if (settled && f->rstat[i][2] != f->lock_expect[i]) { if (!f->lock_bad[i]) { f->lock_bad[i] = true; f->lock_bad_since_us[i] = now; } if ((uint32_t)(now - f->lock_bad_since_us[i]) > 300000u) m |= 1u << F_LOCK_MISMATCH; }
    else f->lock_bad[i] = false;
  }
  if (f->radio_seen && motors && (uint32_t)(now - f->radio.last_us) > (uint32_t)f->cfg.radio_timeout_ms * 1000u) m |= 1u << F_RADIO_LOSS;
  if (f->imu_hot) m |= 1u << F_FC_TEMP;
  for (int i = 0; i < 2; ++i) if (f->rstat_valid[i] && ((f->rstat[i][3] & (ROTOR_FL_BUSA_ERR | ROTOR_FL_BUSB_ERR)) || (f->rstat[i][1] & 0x0F))) { if (motors) m |= 1u << F_SERVO_FAULT; }
  if (fsm_is_air(s)) {
    const bool fresh = f->sens.last_us && (uint32_t)(now - f->sens.last_us) < 200000u;
    if (!fresh || !(f->sens.last.valid & SENS_V_RANGE)) m |= 1u << F_RANGE_LOSS;
    if (!fresh || !(f->sens.last.valid & SENS_V_FLOW)) m |= 1u << F_FLOW_LOSS;
  }
  if (!f->baro_ok && (uint32_t)(now - f->boot_us) > 200000u) m |= 1u << F_BARO_FAIL;
  if (f->selftest_done && (!f->gi.estop_ok || !f->gi.armsw_ok) && motors) m |= 1u << F_KILL_LINE;
  if (hal_reset_cause(&f->hal) == 1 && s == S_BOOT) m |= 1u << F_WDG_RESET;
  return m;
}
void flight_task_fsm(void *ctx) {
  flight_t *f = (flight_t *)ctx; const uint32_t now = hal_time_us(&f->hal); const fsm_state s = f->fsm.state; f->n_fsm++;
  if (!f->selftest_done && (uint32_t)(now - f->boot_us) > 300000u && (uint32_t)(now - f->st_last_us) >= 100000u) {
    /* the self test repeats every 100 ms for 3 s: an ESC or rotor board that is slow to start is not a failure, and KILLED needs a power cycle */
    f->st_last_us = now; flight_selftest(f);
    if ((f->selftest_bits & ST_REQUIRED) == ST_REQUIRED) feed(f, E_SELFTEST_OK);
    else if ((uint32_t)(now - f->boot_us) > 3000000u) feed(f, E_SELFTEST_FAIL);
    else f->selftest_done = false;
  }
  fill_guard(f);
  /* faults: level triggered, the matrix gives the action per state */
  const uint32_t m = detect_faults(f); const uint32_t newly = m & ~f->fault_active; f->fault_active = m; f->fault_latched_mask |= m;
  for (unsigned i = 0; i < F_COUNT; ++i) {
    if (!(m & (1u << i))) continue;
    if (newly & (1u << i)) lg(f, LOG_FAULT, (uint16_t)((i << 8) | (unsigned)s));
    const fsm_action a = fsm_fault_action((fsm_fault)i, f->fsm.state); if (a == ACT_NONE) continue;
    feed(f, fsm_action_event(a));
  }
  /* progress events */
  const fsm_state c = f->fsm.state;
  if (c == S_DEPLOY_PROP || c == S_DEPLOY_LEGS || c == S_STOW_PROP || c == S_STOW_LEGS) {
    bool done = true, fail = false; for (int i = 0; i < 2; ++i) { done = done && (f->aq[i].state == AQ_DONE); fail = fail || (f->aq[i].state == AQ_FAIL); }
    if (fail) { lg(f, LOG_ARMSEQ, 0xFFFF); feed(f, E_FAULT_HOLD); }
    else if (done) { feed(f, (c == S_STOW_PROP || c == S_STOW_LEGS) ? E_STOWED : E_STEP_DONE); }
  }
  if (c == S_PROP_SPOOL && f->cs.mode >= CTRL_LIFT) feed(f, E_SPOOL_READY);
  if (c == S_PROP_LAND && f->cs.mode == CTRL_LANDED) feed(f, E_TOUCHDOWN);
  if (c == S_SPINDOWN) {
    const bool slow = esc_speed_ok(f, 0) && esc_speed_ok(f, 1) && cx_absf(f->tel[0].omega) < f->cfg.spindown_a && cx_absf(f->tel[1].omega) < f->cfg.spindown_b;
    if (slow) { if (!f->spun_down_since_us) f->spun_down_since_us = now ? now : 1u; if ((uint32_t)(now - f->spun_down_since_us) > 100000u) { f->spun_down_since_us = 0; feed(f, E_SPUN_DOWN); } } else f->spun_down_since_us = 0;
  }
  if (c == S_PARK && esc_speed_ok(f, 0) && esc_speed_ok(f, 1) && f->tel[0].state == ESC_ST_PARKED && f->tel[1].state == ESC_ST_PARKED) feed(f, E_PARKED);
  /* radio switch edges -> commands */
  if (f->radio.fresh) {
    f->radio.fresh = false; const uint16_t *ch = f->radio.ch;
    if (!f->radio_edge_init) { f->radio_edge_init = true; f->last_radio_arm = ch[4]; f->last_radio_mode = ch[5]; f->last_radio_act = ch[6]; f->last_radio_kill = ch[7]; }
    f->radio_seen = true;
    if (ch[7] > 1500 && f->last_radio_kill <= 1500) flight_event(f, E_CMD_KILL);
    if (ch[4] > 1500 && f->last_radio_arm <= 1500) flight_event(f, E_CMD_ARM);
    if (ch[4] <= 1500 && f->last_radio_arm > 1500) flight_event(f, E_CMD_DISARM);
    const int mode = ch[5] < 700 ? 0 : ch[5] < 1300 ? 1 : 2, pm = f->last_radio_mode < 700 ? 0 : f->last_radio_mode < 1300 ? 1 : 2;
    if (mode != pm) flight_event(f, mode == 0 ? E_CMD_STOW : mode == 1 ? E_CMD_PROP : E_CMD_LEGS);
    const int act = ch[6] < 700 ? 0 : ch[6] < 1300 ? 1 : 2, pa = f->last_radio_act < 700 ? 0 : f->last_radio_act < 1300 ? 1 : 2;
    if (act != pa) { if (act == 2) flight_event(f, E_CMD_TAKEOFF); else if (act == 0) flight_event(f, E_CMD_LAND); }
    f->last_radio_arm = ch[4]; f->last_radio_mode = ch[5]; f->last_radio_act = ch[6]; f->last_radio_kill = ch[7];
  }
}
void flight_task_slow(void *ctx) {
  flight_t *f = (flight_t *)ctx; hal_t *h = &f->hal;
  float v, a;
  f->bms_ok = bms_read(h, &v, &a);
  if (f->bms_ok) { f->pack_v = v; f->pack_a = a; f->pack_v_f = f->pack_v_f > 1.0f ? f->pack_v_f + 0.1f * (v - f->pack_v_f) : v; }
  f->vbus_adc = fc_vbus(h);
  f->baro_ok = baro_read(h, &f->baro_raw_p, &f->baro_raw_t) && f->baro_raw_p != 0;
  for (int i = 0; i < 2; ++i) if (ring_master_idle(&f->rm[i]) && f->aq[i].state != AQ_SEND) ring_master_send(&f->rm[i], i ? RING_ADDR_ROTOR_B : RING_ADDR_ROTOR_A, RING_CMD_STATUS, 0, 0);   /* 50 Hz status poll */
}
void flight_selftest(flight_t *f) {
  hal_t *h = &f->hal; uint32_t b = 0; const uint32_t now = hal_time_us(h);
  if (imu_init(h) && f->imu_ok) b |= ST_IMU;
  if (baro_init(h)) b |= ST_BARO;
  { float v, a; if (bms_read(h, &v, &a) && v > 5.0f) b |= ST_BMS; }
  { const float v = f->pack_v_f > 1.0f ? f->pack_v_f : f->vbus_adc; if (v > 15.0f && v < 45.0f) b |= ST_VBUS; }
  { cx_cfg c; if (cfg_load(h, &c)) b |= ST_CFG; }
  if (f->tel_seen[0] && (uint32_t)(now - f->tel_us[0]) < 100000u) b |= ST_ESC_A;
  if (f->tel_seen[1] && (uint32_t)(now - f->tel_us[1]) < 100000u) b |= ST_ESC_B;
  if (f->rstat_valid[0]) b |= ST_ROT_A;
  if (f->rstat_valid[1]) b |= ST_ROT_B;
  if (f->sens.n_ok) b |= ST_SENSOR;
  if (fsm_check_tables() == 0) b |= ST_FSM_TABLE;
  { uint8_t t[8]; if (hal_flash_read(h, 0, t, 8)) b |= ST_FLASH; }
  f->selftest_bits = (uint16_t)b; f->selftest_done = true;
  lg(f, LOG_SELFTEST, (uint16_t)b);
}
