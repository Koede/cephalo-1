#include <string.h>
#include "cx/cx_flight.h"
#include "cx/cx_math.h"
#include "cx/cx_rotor.h"

#define LOCK_STOWED 0x09u     /* lock input bit 3p+0 of each arm: stow lock; 3p+1 prop stop; 3p+2 leg end.  Pattern [assumed], the repo has no lock map */
#define LOCK_PROP 0x12u
#define LOCK_LEGS 0x24u
#define ST_STATUS_LEN 33
#define CX_NEAR_ENTER_M 0.09f   /* belly height below which the horizontal loop is open (attitude hold only).  The reference controller has 0.12 / 0.15 [flight2/controller.py, the v3 vectors]; the flight board uses the 80 mm minimum tracking range of the PMW3901 [web https://docs.px4.io/v1.16/en/sensor/pmw3901.html, search snippet] plus 10 mm */
#define CX_NEAR_EXIT_M 0.11f    /* hysteresis 20 mm */
#define CX_TRIM_RATE 0.05f      /* CG-trim transfer rate, 1/s of the integrator content [assumed, tuned on the idealised plant in tests/test_ctrl.c] */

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
  ctrl_params_set(&f->cp, f->cfg.gain_row); ctrl_init(&f->cs);               /* the integral gain row comes from the configuration (default 0, the reference row) */
  if (f->cfg.cg_trim_on) f->cp.trim_rate = CX_TRIM_RATE;
  f->cp.near_enter = CX_NEAR_ENTER_M; f->cp.near_exit = CX_NEAR_EXIT_M;     /* stage 7 (D14): the flow sensor tracks from 80 mm [web, PMW3901] */
  fsm_set_esc_loss_policy(f->cfg.esc_loss_row);                                  /* D4 */
  fsm_init(&f->fsm);
  ring_master_init(&f->rm[0], h, CX_UART_FC_RING_A, CXP_FC_RINGA_DE); ring_master_init(&f->rm[1], h, CX_UART_FC_RING_B, CXP_FC_RINGB_DE);
  hal_uart_open(h, CX_UART_FC_RING_A, 1000000u, CX_UART_DE_SOFT); hal_uart_open(h, CX_UART_FC_RING_B, 1000000u, CX_UART_DE_SOFT);
  sens_rx_init(&f->sens, h, CX_UART_FC_SENSOR); radio_init(&f->radio, h, CX_UART_FC_RADIO);
  hal_uart_open(h, CX_UART_FC_STEER, 1000000u, CX_UART_DE_SOFT | CX_UART_ECHO);
  ft_bus_init(&f->steer_bus, h, CX_UART_FC_STEER, CXP_FC_STEER_DIR, true);
  f->arms_at = SQ_AT_STOWED; f->lock_expect[0] = f->lock_expect[1] = (uint8_t)LOCK_STOWED;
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

static void steer_readback(flight_t *f);
static void pick_imu(flight_t *f, float gyro[3], float accel[3], uint32_t now);
static void cal_collect(flight_t *f, const float g[3], const float a[3]);
static void cal_reset(flight_t *f, bool invalidate);

/* IMU data for the controller and the calibration: the sensor board when its packet is fresh, else the on-board IMU */
static void pick_imu(flight_t *f, float gyro[3], float accel[3], uint32_t now) {
  const bool fresh = f->sens.last_us && (uint32_t)(now - f->sens.last_us) < 5000u;
  for (int i = 0; i < 3; ++i) { gyro[i] = fresh && (f->sens.last.valid & SENS_V_GYRO) ? f->sens.last.gyro[i] : f->imu.gyr[i]; accel[i] = fresh && (f->sens.last.valid & SENS_V_ACC) ? f->sens.last.acc[i] : f->imu.acc[i]; }
}
/* power-on calibration at rest: 500 samples (1 s at 500 Hz) of a still body make a block; one motion sample (gyro above 0.1 rad/s or |a| off 9.81 by 0.4) restarts the block and invalidates
   the stored one, so a block that exists was taken at rest and nothing has moved since [assumed thresholds].  ctrl_calibrate takes the block when the spool starts. */
#define CAL_N 500u
static void cal_reset(flight_t *f, bool invalidate) { f->cal_n = 0; for (int i = 0; i < 3; ++i) f->cal_sg[i] = f->cal_sa[i] = 0.0f; if (invalidate) f->cal_valid = false; }
static void cal_collect(flight_t *f, const float g[3], const float a[3]) {
  const float gm2 = g[0] * g[0] + g[1] * g[1] + g[2] * g[2], am = cx_sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  if (!(gm2 < 0.01f) || !(cx_absf(am - f->cp.g) < 0.4f)) { cal_reset(f, true); return; }
  for (int i = 0; i < 3; ++i) { f->cal_sg[i] += g[i]; f->cal_sa[i] += a[i]; }
  if (++f->cal_n >= CAL_N) { const float k = 1.0f / (float)CAL_N; for (int i = 0; i < 3; ++i) { f->cal_g[i] = f->cal_sg[i] * k; f->cal_a[i] = f->cal_sa[i] * k; } f->cal_valid = true; f->n_cal_blocks++; cal_reset(f, false); }
}

/* ---------------- CAN, ring masters, sensor board, radio ---------------- */
static void ring_results(flight_t *f, int i) {
  ring_result r;
  while (ring_master_take(&f->rm[i], &r)) {
    const uint32_t now = hal_time_us(&f->hal);
    if (r.cmd == RING_CMD_STATUS && r.ok && r.len >= ST_STATUS_LEN) { memcpy(f->rstat[i], r.data, ST_STATUS_LEN); f->rstat_valid[i] = true; f->rstat_us[i] = now; f->rstat_n[i]++; }
    else if (r.cmd == RING_CMD_SERVO_MOVE || r.cmd == RING_CMD_SERVO_TORQUE) seq_ack(&f->sq, (uint8_t)i, r.ok ? r.status : 0xFFu, f->rm[i].link_ok);
    else if (r.cmd == RING_CMD_EFUSE_ENABLE && r.ok && r.status == RING_ST_OK) f->efuse_cmd_sent[i] = true;
  }
}
static void seq_inputs(flight_t *f) {
  seq_in *s = &f->sin; const uint32_t now = hal_time_us(&f->hal); s->now_us = now;
  for (int i = 0; i < 2; ++i) {
    s->rstat[i] = f->rstat[i]; s->rvalid[i] = f->rstat_valid[i] && (uint32_t)(now - f->rstat_us[i]) < 300000u; s->rlink[i] = f->rm[i].link_ok; s->rstat_n[i] = f->rstat_n[i];
    s->omega[i] = f->tel[i].omega; s->esc_ok[i] = esc_speed_ok(f, i); s->esc_state[i] = f->tel[i].state;
    s->winding_c[i] = f->tel[i].temp_c;
  }
  s->pack_v = f->pack_v_f; s->volt_min = f->cfg.batt_crit_v; s->winding_valid = (f->cfg.flags & CFG_F_WINDING_NTC) != 0; s->winding_max = f->cfg.winding_abort_c;
}
/* Park pins (D2).  hw_interface.json: pin A is a solenoid behind EN_SOL ("pulse only" in the interface file), pin B is a servo behind EN_LOCKB with a 50 Hz pulse on LOCKB_PWM (TIM3_CH1);
   PARK_A_IN/OUT and PARK_B_IN/OUT are inputs.  Firmware 0.1 wrote to the PARK_x_OUT inputs: wrong.  Retracted = the rotor may turn; the solenoid must be held ON for as long as that is so (deploy, ready, flight).
   Pulse widths of the servo and the polarity of the sense inputs are [assumed], see hw_interface_changes.json (park_solenoid_hold, park_lock_b). */
#define PARKB_RETRACT_US 2000u
#define PARKB_EXTEND_US 1000u
static void park_pins(flight_t *f, bool retract) {
  hal_t *h = &f->hal; f->park_pin_retracted = retract; f->park_cmd_us = hal_time_us(h) | 1u;
  hal_gpio_write(h, CXP_FC_EN_SOL, retract);                                   /* held for the whole time the pin must stay out of the way */
  hal_gpio_write(h, CXP_FC_EN_LOCKB, true);                                    /* the servo supply is on while it moves; it is switched off one second after an extend */
  hal_servo_pulse_us(h, 0, retract ? PARKB_RETRACT_US : PARKB_EXTEND_US);
}
/* system steps of the sequences: the flight MCU does them itself (ESC commands, park pins) */
static void exec_sys(flight_t *f, const seq_act *a) {
  hal_t *h = &f->hal; f->sys_us = hal_time_us(h);
  switch (a->sys) {
    case SQ_SYS_PINS_OUT: park_pins(f, true); break;      /* pull both park pins [sim s3_deploy.py] */
    case SQ_SYS_PINS_IN: park_pins(f, false); break;
    case SQ_SYS_SPOOL: f->sys_mode = SYS_MODE_SPOOL; f->sys_rpm[0] = (float)a->a0; f->sys_rpm[1] = (float)a->a2; f->sys_rate = (float)a->a1; f->sys_omega_cmd[0] = cx_absf(f->tel[0].omega); f->sys_omega_cmd[1] = cx_absf(f->tel[1].omega); break;
    case SQ_SYS_BRAKE: f->sys_mode = SYS_MODE_BRAKE; f->sys_stop_level = (uint8_t)a->a0; break;
    case SQ_SYS_PARK: f->sys_mode = SYS_MODE_PARK; park_pins(f, false); break;   /* the pin extends (spring) as the rotor creeps to the index */
    case SQ_SYS_ESC_OFF: f->sys_mode = SYS_MODE_IDLE; break;
    default: break;
  }
}
static uint8_t seq_for_state(fsm_state s) { return s == S_DEPLOY_PROP ? SQ_SEQ_DEPLOY_PROP : s == S_STOW_PROP ? SQ_SEQ_RETURN : s == S_DEPLOY_LEGS ? SQ_SEQ_STAND_UP : SQ_SEQ_SIT_DOWN; }
void flight_task_comm(void *ctx) {
  flight_t *f = (flight_t *)ctx; cx_can_frame fr;
  for (uint8_t i = 0; i < 2u; ++i) {                                    /* bus i carries ESC i only */
    while (hal_can_recv(&f->hal, i, &fr)) { esc_telem t; if (can_unpack_telem(&fr, i ? CAN_NODE_ESC_B : CAN_NODE_ESC_A, &t)) { f->tel[i] = t; f->tel_us[i] = hal_time_us(&f->hal); f->tel_seen[i] = true; f->n_tel_rx++; } }
  }
  for (int i = 0; i < 2; ++i) { ring_master_poll(&f->rm[i]); ring_results(f, i); }
  /* the status poll goes first when it is due (50 Hz), then the sequence */
  uint8_t idle = 0;
  for (int i = 0; i < 2; ++i) {
    if (!ring_master_idle(&f->rm[i])) continue;
    if (f->poll_due[i]) { if (ring_master_send(&f->rm[i], i ? RING_ADDR_ROTOR_B : RING_ADDR_ROTOR_A, RING_CMD_STATUS, 0, 0)) f->poll_due[i] = false; continue; }
    idle = (uint8_t)(idle | (1u << i));
  }
  if (f->sq.state == SQS_RUN) {
    seq_inputs(f); seq_update(&f->sq, &f->sin);
    seq_act a;
    while (f->sq.state == SQS_RUN && seq_next(&f->sq, &f->sin, idle, &a)) {
      if (a.kind == SA_SYS) { exec_sys(f, &a); continue; }
      uint8_t args[9]; uint8_t n;
      if (a.kind == SA_MOVE) { args[0] = a.bus; args[1] = a.id; cx_put_u16(args + 2, a.pos); cx_put_u16(args + 4, a.speed); args[6] = a.acc; cx_put_u16(args + 7, a.torque); n = 9; }   /* the 9 byte form: acc and torque limit after the 6 bytes of the old form */
      else { args[0] = a.bus; args[1] = a.id; args[2] = a.on ? 1u : 0u; n = 3; }
      if (ring_master_send(&f->rm[a.board], a.board ? RING_ADDR_ROTOR_B : RING_ADDR_ROTOR_A, a.kind == SA_MOVE ? RING_CMD_SERVO_MOVE : RING_CMD_SERVO_TORQUE, args, n)) { seq_sent(&f->sq, &a); idle = (uint8_t)(idle & ~(1u << a.board)); }
      else { seq_ack(&f->sq, a.board, RING_ST_BUSY, true); break; }                       /* the queue did not take it: the sequencer retries in 20 ms */
    }
  }
  sens_rx_poll(&f->sens); radio_poll(&f->radio);
  steer_readback(f);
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
    pick_imu(f, in->gyro, in->accel, now);
    in->flow_valid = sens_fresh && (f->sens.last.valid & SENS_V_FLOW); in->rng_valid = sens_fresh && (f->sens.last.valid & SENS_V_RANGE);
    in->flow[0] = f->sens.last.flow[0]; in->flow[1] = f->sens.last.flow[1]; in->rng = f->sens.last.range * ctrl_tilt_cos(&f->cs);   /* slant range of the sensor board x cos(tilt) from the controller's attitude estimate (D6) */
    in->cmd_pos[0] = in->cmd_pos[1] = 0.0f; in->cmd_z = f->cfg.hover_z_m; in->cmd_psi = 0.0f; in->cmd_land = (s == S_PROP_LAND);
    ctrl_update(&f->cp, &f->cs, in, &f->cout); f->n_ctrl++;
    wa = f->cout.om_a; wb = f->cout.om_b; f->d_cmd[0] = f->cout.d_x; f->d_cmd[1] = f->cout.d_y;
    f->th_tilt_deg = cx_sqrtf(f->cout.diag[0] * f->cout.diag[0] + f->cout.diag[1] * f->cout.diag[1]) * 57.29578f;
    sens_rx_poll(&f->sens);
  } else {
    f->th_tilt_deg = f->att.tilt_rad * 57.29578f;
    if (s == S_BALL || s == S_DEPLOY_PROP || s == S_PROP_READY) { float g[3], a[3]; pick_imu(f, g, a, now); cal_collect(f, g, a); } else cal_reset(f, false);
  }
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
        if ((s == S_DEPLOY_PROP || s == S_PROP_READY || s == S_STOW_PROP) && f->sys_mode == SYS_MODE_SPOOL) {          /* SYS step spool: ramp the set-point to the rpm of the table, then hold it (PROP_READY keeps the rotors at 200 rpm) */
          const float tgt = (i ? f->sys_rpm[1] : f->sys_rpm[0]) * (CX_PI_F / 30.0f), step = f->sys_rate * 0.002f; float *c = &f->sys_omega_cmd[i];
          *c += cx_clampf(tgt - *c, -step, step); send_esc(f, i, ESC_MODE_SPEED, *c, 3.6f, ESC_FLAG_ARM);
        } else if ((s == S_DEPLOY_PROP || s == S_PROP_READY || s == S_STOW_PROP) && f->sys_mode == SYS_MODE_BRAKE) send_esc(f, i, ESC_MODE_BRAKE, 0.0f, 3.6f, ESC_FLAG_ARM);
        else if (((s == S_DEPLOY_PROP || s == S_PROP_READY || s == S_STOW_PROP) && f->sys_mode == SYS_MODE_PARK) || (s == S_PROP_READY && f->tel[i].state == ESC_ST_PARKED))   /* the second case keeps the parked state; the ESC ignores creep while PARKED */
          send_esc(f, i, ESC_MODE_PARK_CREEP, f->cfg.park_creep, 0.47f, ESC_FLAG_ARM);
        else send_esc(f, i, ESC_MODE_ARM, 0.0f, 0.0f, ESC_FLAG_ARM);
        break;
      case S_HOLD_FAULT: if (f->brake_hold) send_esc(f, i, ESC_MODE_BRAKE, 0.0f, 3.6f, ESC_FLAG_ARM); else send_esc(f, i, ESC_MODE_COAST, 0.0f, 0.0f, 0); break;   /* after a sequence failure with spinning rotors: brake first, then drop the motor power */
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
uint16_t steer_angle_counts(float angle_rad) {
  const float c = 2048.5f + angle_rad * (4096.0f / CX_TWO_PI_F);
  return (uint16_t)cx_clampf(c, 0.0f, 4095.0f);
}
/* In the air the controller commands a CG shift (m, body axes); ctrl_stage_angles turns it into the two stage servo angles with the real stage geometry (slides at 45 and 135 deg).
   On the ground in ball mode the sticks ask for a slide each (+-30 mm) and the crank law of steer_pos_counts is used. */
void flight_task_steer(void *ctx) {
  flight_t *f = (flight_t *)ctx; uint16_t goal[2] = { 2048, 2048 };
  if (f->ctrl_active) {
    ctrl_stage_angles(&f->cp, f->d_cmd[0], f->d_cmd[1], &f->stage_ang[0], &f->stage_ang[1]);
    goal[0] = steer_angle_counts(f->stage_ang[0]); goal[1] = steer_angle_counts(f->stage_ang[1]);
  } else if (f->fsm.state == S_BALL && f->radio_seen) {
    goal[0] = steer_pos_counts(((float)f->radio.ch[1] - 992.0f) / 820.0f * 0.030f); goal[1] = steer_pos_counts(((float)f->radio.ch[0] - 992.0f) / 820.0f * 0.030f);   /* sticks: full travel +-30 mm of slide (it was +-35 mm, past the crank limit, found in review) */
    f->stage_ang[0] = f->stage_ang[1] = 0.0f;
  }
  f->steer_goal[0] = goal[0]; f->steer_goal[1] = goal[1];
  if (!ft_bus_idle(&f->steer_bus)) return;                                   /* a read-back transaction is still on the wire: the 10 ms period has room, skip this write */
  uint8_t data[12], ids[2] = { 1, 2 }; uint8_t pkt[24];
  for (size_t i = 0; i < 2u; ++i) {
    ft_put_word(FT_MODEL_STS3215, data + 6u * i, goal[i]); ft_put_word(FT_MODEL_STS3215, data + 6u * i + 2u, 0); ft_put_word(FT_MODEL_STS3215, data + 6u * i + 4u, 0);
  }
  const size_t n = ft_build_sync_write(pkt, sizeof pkt, FT_REG_GOAL_POS, 6, ids, data, 2);
  if (n && ft_bus_submit(&f->steer_bus, pkt, n, false, 0)) { f->steer_tx++; f->steer_rd_pending = true; }
}
/* read-back: after each write one servo is asked for its 8-byte state block (position, speed, load, voltage, temperature), alternating, so each servo is read at 50 Hz.
   A position more than STEER_TRACK_ERR_COUNTS from the goal for 0.3 s sets steer_track_bad (monitoring only: no fault action is attached, see API_CHANGES.md). */
static void steer_readback(flight_t *f) {
  ft_bus_poll(&f->steer_bus);
  const uint32_t now = hal_time_us(&f->hal);
  if (f->steer_bus.reply_ready) {
    f->steer_bus.reply_ready = false; const int k = f->steer_bus.reply.id == 2 ? 1 : 0; ft_state st;
    f->steer_err[k] = f->steer_bus.reply.err;
    if (ft_decode_state(FT_MODEL_STS3215, f->steer_bus.reply.params, f->steer_bus.reply.nparam, &st)) {
      f->steer_fb[k] = st.pos; f->steer_fb_ok[k] = true; f->steer_load[k] = st.load_permille; f->steer_temp[k] = st.temp_c; f->steer_fb_us[k] = now; f->n_steer_fb++;
      const int32_t e = (int32_t)st.pos - (int32_t)f->steer_goal[k];
      if (e > STEER_TRACK_ERR_COUNTS || -e > STEER_TRACK_ERR_COUNTS) { if (!f->steer_err_since_us[k]) f->steer_err_since_us[k] = now ? now : 1u; if ((uint32_t)(now - f->steer_err_since_us[k]) > 300000u) f->steer_track_bad[k] = true; }
      else { f->steer_err_since_us[k] = 0; f->steer_track_bad[k] = false; }
    }
  }
  if (f->steer_bus.timed_out) { f->steer_bus.timed_out = false; const int k = (f->steer_rd_idx ^ 1) & 1; f->steer_fb_ok[k] = false; }
  if (f->steer_rd_pending && ft_bus_idle(&f->steer_bus)) {
    uint8_t pkt[16]; const uint8_t id = (uint8_t)(1u + f->steer_rd_idx);
    const size_t n = ft_build_read(pkt, sizeof pkt, id, FT_REG_PRESENT_POS, 8);
    if (n && ft_bus_submit(&f->steer_bus, pkt, n, true, id)) { f->steer_rd_idx ^= 1u; f->steer_rd_pending = false; }
  }
}

/* ---------------- state machine task ---------------- */
static void enter_state(flight_t *f, fsm_state from, fsm_state to) {
  hal_t *h = &f->hal; (void)from;
  lg(f, LOG_STATE, (uint16_t)((unsigned)from << 8 | (unsigned)to));
  if (to == S_HOLD_FAULT) f->brake_hold = f->seq_fail_code != 0 && f->sq.state == SQS_FAIL && (cx_absf(f->tel[0].omega) > 4.0f || cx_absf(f->tel[1].omega) > 4.0f) && esc_speed_ok(f, 0) && esc_speed_ok(f, 1);   /* a failed sequence with spinning rotors: brake before the power goes */
  if (to == S_HOLD_FAULT) f->brake_hold_us = hal_time_us(h);
  hal_gpio_write(h, CXP_FC_MOTOR_EN_REQ, fsm_motors_allowed(to) || (to == S_HOLD_FAULT && f->brake_hold));
  switch (to) {
    case S_SPINDOWN:                                      /* the flight is over: keep the CG trim the estimator learned (saved on the next disarm, the flash erase stalls the bus) */
      if (f->cfg.cg_trim_on && f->cp.trim_rate > 0.0f && (cx_absf(f->cs.trim[0] - f->cfg.cg_trim_x) > 1e-4f || cx_absf(f->cs.trim[1] - f->cfg.cg_trim_y) > 1e-4f)) {
        f->cfg.cg_trim_x = f->cs.trim[0]; f->cfg.cg_trim_y = f->cs.trim[1]; f->trim_dirty = true; lg(f, LOG_TRIM, (uint16_t)(int16_t)(f->cs.trim[0] * 1.0e5f)); }
      break;
    case S_DISARMED: if (f->trim_dirty) { if (cfg_save(h, &f->cfg)) f->trim_dirty = false; }
      f->efuse_cmd_sent[0] = f->efuse_cmd_sent[1] = false; { const uint8_t m = 0; for (int i = 0; i < 2; ++i) ring_master_send(&f->rm[i], i ? RING_ADDR_ROTOR_B : RING_ADDR_ROTOR_A, RING_CMD_EFUSE_ENABLE, &m, 1); } break;
    case S_BALL: { const uint8_t m = 0x0F; for (int i = 0; i < 2; ++i) ring_master_send(&f->rm[i], i ? RING_ADDR_ROTOR_B : RING_ADDR_ROTOR_A, RING_CMD_EFUSE_ENABLE, &m, 1); } break;
    case S_DEPLOY_PROP: case S_DEPLOY_LEGS: case S_STOW_PROP: case S_STOW_LEGS:
      if (to == S_DEPLOY_PROP || to == S_DEPLOY_LEGS) f->sys_mode = SYS_MODE_IDLE;                  /* the rotors are parked at the start of a deploy */
      f->seq_fail_code = 0; f->brake_hold = false; seq_start(&f->sq, seq_for_state(to), hal_time_us(h));
      f->lock_expect[0] = f->lock_expect[1] = 0xFF;                      /* locks are released while moving: no lock check */
      break;
    case S_PROP_SPOOL: f->sys_mode = SYS_MODE_IDLE; ctrl_init(&f->cs);
      if (f->cal_valid) { ctrl_calibrate(&f->cs, f->cal_g, f->cal_a, f->cp.g); f->cal_used = true; lg(f, LOG_CAL, 1); } else { f->cal_used = false; lg(f, LOG_CAL, 0); }   /* 0: the controller falls back to its in-line 1 s average in the spool */
      if (f->cfg.cg_trim_on) ctrl_set_trim(&f->cs, f->cfg.cg_trim_x, f->cfg.cg_trim_y);
      f->unpark_until_us = hal_time_us(h) + 40000u; park_pins(f, true);
      hal_gpio_write(h, CXP_FC_COMP_EN, true); break;
    case S_PARK: park_pins(f, false); break;   /* pin extends (spring) as the rotor creeps to the index [assumed polarity] */
    case S_HOLD_FAULT: seq_abort(&f->sq); f->sys_mode = SYS_MODE_IDLE; break;
    case S_KILLED: hal_gpio_write(h, CXP_FC_KILL_REQ, true); hal_gpio_write(h, CXP_FC_MOTOR_EN_REQ, false); log_dump_flash(&f->log, h); break;
    default: break;
  }
  if (to == S_PROP_READY) { f->arms_at = SQ_AT_PROP; f->lock_expect[0] = f->lock_expect[1] = (uint8_t)LOCK_PROP; }
  if (to == S_LEGS) { f->arms_at = SQ_AT_LEGS; f->lock_expect[0] = f->lock_expect[1] = (uint8_t)LOCK_LEGS; }
  if (to == S_BALL && (from == S_STOW_PROP || from == S_STOW_LEGS)) { f->arms_at = SQ_AT_STOWED; f->lock_expect[0] = f->lock_expect[1] = (uint8_t)LOCK_STOWED; }
}
#ifdef CX_HOST_BUILD
void flight_test_enter(flight_t *f, fsm_state to) { const fsm_state from = f->fsm.state; f->fsm.state = to; enter_state(f, from, to); }
#endif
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
  { const bool fresh = f->sens.last_us && (uint32_t)(now - f->sens.last_us) < 200000u; g->sensors_hw_bad = fresh && (f->sens.last.valid & (SENS_V_FLOW_HW | SENS_V_TOF_HW)) != (SENS_V_FLOW_HW | SENS_V_TOF_HW); }   /* a board that answers and says its flow sensor or ranger is missing: no take-off (D9) */
  g->armsw_ok = hal_gpio_read(&f->hal, CXP_FC_ARMSW_RD); g->estop_ok = hal_gpio_read(&f->hal, CXP_FC_ESTOP_RD);
  g->pack_v = f->pack_v_f; g->tilt_deg = f->att.tilt_rad * 57.29578f;
  for (int i = 0; i < 2; ++i) { g->esc_link[i] = esc_speed_ok(f, i); g->ring_link[i] = f->rm[i].link_ok && f->rstat_valid[i] && (uint32_t)(now - f->rstat_us[i]) < 200000u;
    g->esc_stopped[i] = esc_speed_ok(f, i) && cx_absf(f->tel[i].omega) < 1.0f && f->tel[i].state != ESC_ST_RUN && f->tel[i].state != ESC_ST_BRAKE;
    g->esc_at_deploy_speed[i] = esc_speed_ok(f, i) && f->sys_mode == SYS_MODE_SPOOL && f->tel[i].state == ESC_ST_RUN && cx_absf(cx_absf(f->tel[i].omega) - f->sys_rpm[i] * (CX_PI_F / 30.0f)) <= (float)SQ_LIM_RPM_TOL * (CX_PI_F / 30.0f); }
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
  /* P3 (cosim D4, D5): range and flow are judged only when the controller is in height control (FLY, LAND), or when the open-loop LIFT has lasted 10 s (collective 0.88 + 0.02 x 10 = 1.08, past the hover value 1.0).
     On the ground the belly range is below the sensor minimum and the flow is invalid, so judging them in SPOOL and LIFT aborted every take-off 11 ms after CMD_TAKEOFF (D4); a range sensor that never turns valid
     must not let the open-loop climb run on (D5). */
  if (fsm_is_air(s) && (f->cs.mode >= CTRL_FLY || (f->cs.mode == CTRL_LIFT && f->cs.t_mode > 10.0f))) {
    const bool fresh = f->sens.last_us && (uint32_t)(now - f->sens.last_us) < 200000u;
    if (!fresh || !(f->sens.last.valid & SENS_V_RANGE)) m |= 1u << F_RANGE_LOSS;
    if (!fresh || !(f->sens.last.valid & SENS_V_FLOW)) m |= 1u << F_FLOW_LOSS;
  }
  if (!f->baro_ok && (uint32_t)(now - f->boot_us) > 200000u) m |= 1u << F_BARO_FAIL;
  if (f->selftest_done && (!f->gi.estop_ok || !f->gi.armsw_ok) && motors) m |= 1u << F_KILL_LINE;
  if (hal_reset_cause(&f->hal) == 1 && s == S_BOOT) m |= 1u << F_WDG_RESET;
  return m;
}
/* F3 (s7_faults): a rotor speed more than 10 percent below the command for 0.2 s is logged once per event; the controller recovers it by itself.  Only steady commands are judged:
   the hover (PROP_FLY) and the 200 rpm hold of the deploy (PROP_READY with the spool step done). */
static void esc_speed_monitor(flight_t *f, uint32_t now) {
  const fsm_state s = f->fsm.state;
  for (int i = 0; i < 2; ++i) {
    const bool judged = (s == S_PROP_FLY || (s == S_PROP_READY && f->sys_mode == SYS_MODE_SPOOL)) && esc_speed_ok(f, i) && f->tel[i].state == ESC_ST_RUN && f->cmd[i].mode == ESC_MODE_SPEED && cx_absf(f->cmd[i].omega_cmd) > 20.0f;
    const bool low = judged && cx_absf(f->tel[i].omega) < (1.0f - (float)SQ_LIM_ESC_SPEED_LOSS_PCT * 0.01f) * cx_absf(f->cmd[i].omega_cmd);
    if (!low) { f->esc_low_since[i] = 0; f->esc_low_logged[i] = false; continue; }
    if (!f->esc_low_since[i]) f->esc_low_since[i] = now | 1u;
    else if (!f->esc_low_logged[i] && (uint32_t)(now - f->esc_low_since[i]) >= (uint32_t)SQ_LIM_ESC_SPEED_LOSS_MS * 1000u) { f->esc_low_logged[i] = true; f->n_esc_loss++; lg(f, LOG_ESC_SPEED, (uint16_t)i); }
  }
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
  fill_guard(f); esc_speed_monitor(f, now);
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
    if (f->sq.state == SQS_FAIL) {
      f->seq_fail_code = f->sq.fail; f->seq_fail_step = f->sq.fail_step; f->seq_action = seq_fault_action(f->sq.fail);
      lg(f, LOG_ARMSEQ, (uint16_t)((unsigned)f->sq.fail << 8 | (f->sq.fail_step & 0xFFu))); feed(f, E_FAULT_HOLD);
    } else if (f->sq.state == SQS_DONE) { feed(f, (c == S_STOW_PROP || c == S_STOW_LEGS) ? E_STOWED : E_STEP_DONE); }
  }
  if (c == S_HOLD_FAULT && f->brake_hold) {                                      /* brake until both rotors are below 5 rpm (0.52 rad/s) or 20 s have passed [sim s7_faults F1c], then cut the motor power */
    const float stop_w = (float)SQ_LIM_ABORT_STOP_RAD_S_X10 * 0.1f;
    const bool slow = esc_speed_ok(f, 0) && esc_speed_ok(f, 1) && cx_absf(f->tel[0].omega) < stop_w && cx_absf(f->tel[1].omega) < stop_w;
    if (slow || (uint32_t)(now - f->brake_hold_us) > (uint32_t)SQ_LIM_ABORT_STOP_MS * 1000u) { f->brake_hold = false; hal_gpio_write(&f->hal, CXP_FC_MOTOR_EN_REQ, false); lg(f, LOG_BRAKE_HOLD, slow ? 1u : 0u); }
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
  f->poll_due[0] = f->poll_due[1] = true;                                  /* 50 Hz status poll: the comm task sends it before the next sequence action */
  if (!f->park_pin_retracted && f->park_cmd_us && (uint32_t)(hal_time_us(h) - f->park_cmd_us) > 1000000u) { hal_gpio_write(h, CXP_FC_EN_LOCKB, false); hal_servo_pulse_us(h, 0, 0); f->park_cmd_us = 0; }   /* the park lock B servo has finished its extend: power and pulses off */
  f->park_sense = (uint8_t)((hal_gpio_read(h, CXP_FC_PARK_A_IN) ? 1u : 0u) | (hal_gpio_read(h, CXP_FC_PARK_A_OUT) ? 2u : 0u) | (hal_gpio_read(h, CXP_FC_PARK_B_IN) ? 4u : 0u) | (hal_gpio_read(h, CXP_FC_PARK_B_OUT) ? 8u : 0u));   /* position sense of the pins, polarity [assumed]: telemetry only */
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
  if (f->sens.n_ok && (f->sens.last.valid & SENS_V_FLOW_HW)) b |= ST_FLOW_HW;
  if (f->sens.n_ok && (f->sens.last.valid & SENS_V_TOF_HW)) b |= ST_TOF_HW;
  if (fsm_check_tables() == 0) b |= ST_FSM_TABLE;
  { uint8_t t[8]; if (hal_flash_read(h, 0, t, 8)) b |= ST_FLASH; }
  f->selftest_bits = (uint16_t)b; f->selftest_done = true;
  lg(f, LOG_SELFTEST, (uint16_t)b);
}
