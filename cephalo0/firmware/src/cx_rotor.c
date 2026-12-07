#include <string.h>
#include "cx/cx_rotor.h"
#include "cx/seq_tables_gen.h"

static const uint8_t EF_PIN[4] = { CXP_RO_EN_12A, CXP_RO_EN_12B, CXP_RO_EN_6A, CXP_RO_EN_6B };
static const uint8_t EF_FLT[4] = { CXP_RO_FLT_12A, CXP_RO_FLT_12B, CXP_RO_FLT_6A, CXP_RO_FLT_6B };
static const uint8_t LOCK_PIN[ROTOR_NLOCK] = { CXP_RO_LOCK1, CXP_RO_LOCK2, CXP_RO_LOCK3, CXP_RO_LOCK4, CXP_RO_LOCK5, CXP_RO_LOCK6 };
enum { PEND_MOVE = 1, PEND_TORQUE = 2, PEND_TLIM = 4 };
enum { K_NONE = 0, K_WRITE = 1, K_POLL = 2, K_RELAY = 3 };

void rotor_default_cfg(rotor_cfg *c, bool b) {
  memset(c, 0, sizeof *c);
  /* arm 0 (or 2) on bus A: winch STS3215 (2.7 A stall), exit hinge STS3250 (4.2 A), small knuckle servo SCS0009; the second arm on bus B.  Ids [assumed].  [repo rev5/arms_actuators.json] */
  const uint8_t m[3] = { FT_MODEL_STS3215, FT_MODEL_STS3250, FT_MODEL_SCS0009 };
  for (uint8_t i = 0; i < 6; ++i) { c->servo[i].bus = (uint8_t)(i / 3u); c->servo[i].id = (uint8_t)(1u + i % 3u); c->servo[i].model = m[i % 3u]; c->servo[i].efuse = (uint8_t)(i % 3u == 2u ? (i < 3u ? EF_6A : EF_6B) : (i < 3u ? EF_12A : EF_12B)); }
  c->addr = b ? RING_ADDR_ROTOR_B : RING_ADDR_ROTOR_A;
  c->vin_shed_x10mV = 2000; c->vin_resume_x10mV = 2200; c->resume_hold_us = 100000u; c->stagger_us = 50000u;
  c->budget_mA = ROTOR_BUDGET_MA; c->ring_hold_us = 500000u; c->ring_loss_us = 2000000u; c->efuse_fault_us = 2000u; c->big_move_min_us = 30000u; c->big_move_max_us = 3000000u;
  c->flt_active_low = true; c->en_active_high = true; c->lock_active_high = false; c->pose_mode = true; c->vin_mV_per_lsb_x1000 = 8862;
  /* pose windows [repo rev6/pose_table.json via body3/pose_sense.json]: home counts crank 2400 and winch 300 are [assumed] (SQ_HOME_*), the offsets are the table.  Windows round UP to whole counts.
     B propeller winch window is NOT in the table (arm engineer: open).  [assumed] 60 counts (0.9 mm of cord) below and 260 above the table value 1528: the deploy payout goes 206 counts past it (cord slack) */
  rotor_pose_cfg *q = &c->pose;
  q->crank_stow = (pose_win){ SQ_HOME_CRANK, 12, 12 }; q->winch_stow = (pose_win){ SQ_HOME_WINCH, 12, 12 };
  if (!b) {
    q->hall_stow = q->hall_prop = 0x1; q->crank_prop = (pose_win){ SQ_HOME_CRANK - 888, 25, 25 }; q->crank_leg = (pose_win){ SQ_HOME_CRANK - 2000, 329, 329 };
    q->winch_in_stow = false; q->winch_in_prop = false;
  } else {
    q->hall_stow = q->hall_prop = 0x7; q->crank_prop = (pose_win){ SQ_HOME_CRANK, 12, 12 }; q->crank_leg = (pose_win){ SQ_HOME_CRANK - 2054, 253, 253 };
    q->winch_prop = (pose_win){ SQ_HOME_WINCH + 1528, 60, 260 }; q->winch_in_stow = true; q->winch_in_prop = true;
    q->winch_stow = (pose_win){ SQ_HOME_WINCH, 12, 40 };           /* [assumed] the table gives no stowed winch window.  The sequence leaves 0.2 mm of cord slack = 13 counts at home, so +-12 (as the crank) would never set the stow bit: 12 below, 40 above (0.6 mm) */
  }
}
static bool in_win(const pose_win *w, uint16_t v) { const int32_t d = (int32_t)v - (int32_t)w->c; return d >= -(int32_t)w->lo && d <= (int32_t)w->hi; }
uint8_t rotor_pose_arm(const rotor_pose_cfg *pc, uint8_t hall3, bool crank_ok, uint16_t crank, bool winch_ok, uint16_t winch) {
  uint8_t m = 0;
  if (!crank_ok) return 0;                                     /* no servo reply (12 V off, bus fault): all three bits drop, the stand-up faults */
  const bool w_ok_stow = !pc->winch_in_stow || (winch_ok && in_win(&pc->winch_stow, winch));
  const bool w_ok_prop = !pc->winch_in_prop || (winch_ok && in_win(&pc->winch_prop, winch));
  if ((hall3 & pc->hall_stow) == pc->hall_stow && in_win(&pc->crank_stow, crank) && w_ok_stow) m |= 1u;
  if ((hall3 & pc->hall_prop) == pc->hall_prop && in_win(&pc->crank_prop, crank) && w_ok_prop) m |= 2u;
  if (in_win(&pc->crank_leg, crank)) m |= 4u;                  /* no bolt in the leg pose: the toggle holds it, a wide window near dead centre */
  return m;
}

/* current at a torque limit of tq permille of the stall torque: I = I_noload + (I_stall - I_noload) x tq / 1000 [board engineer D5, hw_interface_power_v3.json]; tq 0 or 1000: the stall current */
static uint16_t limit_mA(const rotor_t *r, uint8_t s, uint16_t tq) {
  const ft_model_info *m = ft_model((ft_model_t)r->cfg.servo[s].model); const float i0 = m->noload_current_a * 1000.0f, is = m->stall_current_a * 1000.0f;
  const float f = (tq == 0u || tq >= 1000u) ? 1.0f : (float)tq / 1000.0f; return (uint16_t)(i0 + (is - i0) * f + 0.5f);
}
static bool on_12v(const rotor_t *r, uint8_t s) { return (r->cfg.servo[s].efuse & EF_12V_MASK) != 0; }
static int8_t find_servo(const rotor_t *r, uint8_t bus, uint8_t id) {
  for (uint8_t i = 0; i < ROTOR_NSERVO; ++i) if (r->cfg.servo[i].bus == bus && r->cfg.servo[i].id == id) return (int8_t)i;
  return -1;
}
static void pos_push(rotor_t *r, uint8_t s) {
  uint16_t *h = r->pos_hist[s]; h[2] = h[1]; h[1] = h[0]; h[0] = (uint16_t)r->st[s].pos; if (r->pos_n[s] < 3u) r->pos_n[s]++;
  r->pos_f[s] = (uint16_t)(((uint32_t)h[0] + (r->pos_n[s] > 1u ? h[1] : h[0]) + (r->pos_n[s] > 2u ? h[2] : h[0])) / 3u);
}
static void ef_apply(rotor_t *r) {
  uint8_t eff = (uint8_t)(r->ef_req & ~r->ef_fault & 0x0Fu);
  if (r->shed) eff = (uint8_t)(eff & ~EF_12V_MASK);
  r->ef_eff = eff;
  for (uint8_t i = 0; i < 4; ++i) { const bool on = ((uint32_t)eff >> i) & 1u; hal_gpio_write(&r->hal, EF_PIN[i], r->cfg.en_active_high ? on : !on); }
}
static void budget_sum(rotor_t *r) {
  uint16_t sum = 0; uint8_t mask = 0;
  for (uint8_t i = 0; i < ROTOR_NSERVO; ++i) if (r->move_mA[i]) { if (on_12v(r, i)) sum = (uint16_t)(sum + r->move_mA[i]); mask = (uint8_t)(mask | (1u << i)); }   /* 6 V servos are moving but do not count in the 12 V budget */
  r->move_mA_sum = sum; r->move_mask = mask; if (sum > r->move_mA_peak) r->move_mA_peak = sum;
}
static void move_release(rotor_t *r, uint8_t s) { r->move_mA[s] = 0; budget_sum(r); }
static void move_release_fuse(rotor_t *r, uint8_t fuse_mask) { for (uint8_t i = 0; i < ROTOR_NSERVO; ++i) if (r->cfg.servo[i].efuse & fuse_mask) r->move_mA[i] = 0; budget_sum(r); }
static void shed_now(rotor_t *r) {
  if (!r->shed) { r->shed = true; r->shed_events++; r->shed_since_us = hal_time_us(&r->hal); r->stagger_idx = 0; r->vin_ok_timing = false; r->flags |= ROTOR_FL_SHED; }
  ef_apply(r);                                   /* the pins go low in this call: this is the fast path */
  move_release_fuse(r, EF_12V_MASK);
  for (uint8_t i = 0; i < ROTOR_NSERVO; ++i) if (r->cfg.servo[i].efuse & EF_12V_MASK) { r->pend[i] = 0; r->st_valid[i] = false; r->pos_n[i] = 0; }
}

uint8_t rotor_status_block(const rotor_t *r, uint8_t *o) {
  uint8_t n = 0;
  o[n++] = r->ef_eff; o[n++] = r->ef_fault; o[n++] = r->lock_db;
  uint8_t fl = r->flags; if (r->move_mask) fl |= ROTOR_FL_MOVING; else fl = (uint8_t)(fl & ~ROTOR_FL_MOVING);
  o[n++] = fl;
  const uint32_t vin = ((uint32_t)r->vin_code * r->cfg.vin_mV_per_lsb_x1000) / 10000u;     /* x 10 mV */
  cx_put_u16(o + n, (uint16_t)vin); n += 2;
  cx_put_u16(o + n, (uint16_t)(r->shed_events > 0xFFFFu ? 0xFFFFu : r->shed_events)); n += 2;
  o[n++] = r->move_mask;                                              /* bit s: servo slot s holds a share of the current budget (0.1 sent the heavy owner here, 0xFF = none) */
  for (uint8_t i = 0; i < ROTOR_NSERVO; ++i) {
    cx_put_u16(o + n, r->st[i].pos); n += 2;
    o[n++] = (uint8_t)(r->st[i].load_permille / 8);                   /* signed, 8 permille per count */
    o[n++] = r->st_valid[i] ? (uint8_t)(r->st[i].temp_c | 0x00u) : 0xFFu;
  }
  return n;
}
/* SERVO_MOVE: [bus, id, pos(2), speed(2)] (the 6 byte form of firmware 0.1) or [bus, id, pos(2), speed(2), acc, torque(2)] (0.2).  acc goes to the ACC register of the STS servos
   (100 counts/s2 [recall]), torque is the torque limit in permille written to the torque limit register when it differs from the last value written; 0 leaves both as they are. */
static uint8_t servo_move(rotor_t *r, const uint8_t *a, uint8_t n) {
  if (n < 6) return RING_ST_BAD_ARG;
  const int8_t s = find_servo(r, a[0], a[1]); if (s < 0) return RING_ST_BAD_ARG;
  const uint16_t pos = cx_get_u16(a + 2), speed = cx_get_u16(a + 4);
  const uint8_t acc = n >= 9u ? a[6] : 0u; const uint16_t tq = n >= 9u ? cx_get_u16(a + 7) : 0u;
  if (tq > 1000u) return RING_ST_BAD_ARG;
  if (r->cfg.servo[s].efuse & r->ef_eff) { /* powered */ } else return (r->shed && (r->cfg.servo[s].efuse & EF_12V_MASK)) ? RING_ST_SHED : RING_ST_BAD_ARG;   /* unpowered servo */
  const uint32_t now = hal_time_us(&r->hal);
  const uint32_t budget = r->cfg.budget_mA ? r->cfg.budget_mA : ROTOR_BUDGET_MA;
  const uint16_t tq_eff = tq ? tq : (r->torque_limit[s] ? r->torque_limit[s] : 1000u);      /* the limit this move runs with: the one sent now, else the one written last, else none (stall) */
  const uint16_t mine = limit_mA(r, (uint8_t)s, tq_eff);
  uint32_t others = 0; for (uint8_t i = 0; i < ROTOR_NSERVO; ++i) if (i != (uint8_t)s && on_12v(r, i)) others += r->move_mA[i];
  if (on_12v(r, (uint8_t)s) && others && others + mine > budget) { r->move_denied++; return RING_ST_BUSY; }              /* over the budget (a single servo is always allowed) */              /* over the budget (a single servo is always allowed) */
  /* time the move: distance / speed, bounded.  speed is in counts per second [recall: Feetech speed unit is steps/s], 0 means the servo's maximum */
  const int32_t dist = (int32_t)pos - (int32_t)(r->st_valid[s] ? r->st[s].pos : r->goal[s]);
  const uint32_t d = (uint32_t)(dist < 0 ? -dist : dist);
  uint32_t t_us = speed ? (d * 1000u / (speed ? speed : 1u)) * 1000u : r->cfg.big_move_max_us;
  if (t_us < r->cfg.big_move_min_us) t_us = r->cfg.big_move_min_us;
  if (t_us > r->cfg.big_move_max_us) t_us = r->cfg.big_move_max_us;
  if (!r->move_mA[s]) { r->move_grants++; r->move_since_us[s] = now; }
  r->move_mA[s] = mine; r->move_until_us[s] = now + t_us + 100000u; budget_sum(r);
  r->goal[s] = pos; r->pend[s] = (uint8_t)(r->pend[s] | PEND_MOVE);
  r->cmd_speed[s] = speed; r->cmd_acc[s] = acc;
  if (!r->torque_on[s]) { r->torque_on[s] = true; r->pend[s] = (uint8_t)(r->pend[s] | PEND_TORQUE); }       /* a move drives the servo: the torque is switched on after the goal is written (HOLD_MOVE of the sit-down takes over a servo that was off) */
  if (tq && tq != r->torque_written[s]) { r->torque_limit[s] = tq; r->pend[s] = (uint8_t)(r->pend[s] | PEND_TLIM); }
  return RING_ST_OK;
}
static uint8_t ring_cb(void *u, uint8_t cmd, const uint8_t *a, uint8_t n, uint8_t *out, uint8_t *nout) {
  rotor_t *r = (rotor_t *)u; *nout = 0;
  switch (cmd) {
    case RING_CMD_STATUS: *nout = rotor_status_block(r, out); return RING_ST_OK;
    case RING_CMD_SERVO_MOVE: return servo_move(r, a, n);
    case RING_CMD_SERVO_READ: {
      if (n < 4) return RING_ST_BAD_ARG;
      const int8_t s = find_servo(r, a[0], a[1]); if (s < 0) return RING_ST_BAD_ARG;
      if (a[2] != FT_REG_PRESENT_POS || a[3] != 8 || !r->st_valid[s]) return RING_ST_BAD_ARG;   /* only the cached 8-byte state block: a bus transaction does not fit in the 200 us reply budget */
      const ft_model_t m = (ft_model_t)r->cfg.servo[s].model;
      ft_put_word(m, out, r->st[s].pos); ft_put_word(m, out + 2, (uint16_t)r->st[s].speed); ft_put_word(m, out + 4, (uint16_t)r->st[s].load_permille);
      out[6] = r->st[s].volt_100mv; out[7] = r->st[s].temp_c; *nout = 8; return RING_ST_OK;
    }
    case RING_CMD_SERVO_TORQUE: {
      if (n < 3) return RING_ST_BAD_ARG;
      const int8_t s = find_servo(r, a[0], a[1]); if (s < 0) return RING_ST_BAD_ARG;
      if (!(r->cfg.servo[s].efuse & r->ef_eff)) return RING_ST_SHED;
      r->torque_on[s] = a[2] != 0; r->pend[s] = (uint8_t)(r->pend[s] | PEND_TORQUE);
      if (!r->torque_on[s]) move_release(r, (uint8_t)s);
      return RING_ST_OK;
    }
    case RING_CMD_EFUSE_ENABLE: {
      if (n < 1) return RING_ST_BAD_ARG;
      r->ef_req = (uint8_t)(a[0] & 0x0Fu); r->ef_fault = (uint8_t)(r->ef_fault & r->ef_req);   /* a new request for a latched fuse clears its latch only when the bit was off in between */
      ef_apply(r);
      out[0] = r->ef_eff; *nout = 1;
      return (r->shed && (r->ef_req & EF_12V_MASK)) ? RING_ST_SHED : RING_ST_OK;
    }
    case RING_CMD_LOCK_STATE: out[0] = r->lock_db; *nout = 1; return RING_ST_OK;
    case RING_CMD_SHED_LOAD: { const uint8_t mask = n ? (uint8_t)(a[0] & EF_12V_MASK) : EF_12V_MASK; r->ef_req = (uint8_t)(r->ef_req & ~mask); ef_apply(r); if (mask & EF_12V_MASK) move_release_fuse(r, EF_12V_MASK); out[0] = r->ef_eff; *nout = 1; return RING_ST_OK; }
    case RING_CMD_RELAY: {
      if (n < 6) return RING_ST_BAD_ARG;
      const uint8_t b = a[0]; if (b > 1) return RING_ST_BAD_ARG;
      /* raw Feetech packet: allowed only if it cannot move a servo (PING, READ) unless commissioning is enabled */
      const uint8_t instr = a[1 + 4];
      if (!r->cfg.commissioning && instr != FT_INSTR_PING && instr != FT_INSTR_READ) return RING_ST_BAD_ARG;
      if (!ft_bus_idle(&r->bus[b])) return RING_ST_BUSY;
      r->bus_cur_kind[b] = K_RELAY; r->bus_cur[b] = -1;
      return ft_bus_submit(&r->bus[b], a + 1, (size_t)(n - 1u), false, 0) ? RING_ST_OK : RING_ST_BUSY;
    }
    default: return RING_ST_UNKNOWN_CMD;
  }
}

void rotor_init(rotor_t *r, const rotor_cfg *c) {
  const rotor_cfg cfg = *c;
  memset(((uint8_t *)r) + sizeof(hal_t), 0, sizeof *r - sizeof(hal_t));
  r->cfg = cfg; r->bus_cur[0] = r->bus_cur[1] = -1; r->vin_min_code = 0xFFFFu;
  hal_t *h = &r->hal;
  ring_slave_init(&r->ring, h, CX_UART_RO_RING, CXP_RO_RS485_DE, cfg.addr, ring_cb, r);
  hal_uart_open(h, CX_UART_RO_BUS_A, 1000000u, CX_UART_DE_SOFT | CX_UART_ECHO);
  hal_uart_open(h, CX_UART_RO_BUS_B, 1000000u, CX_UART_DE_SOFT | CX_UART_ECHO);
  ft_bus_init(&r->bus[0], h, CX_UART_RO_BUS_A, CXP_RO_BUSA_DIR, true);
  ft_bus_init(&r->bus[1], h, CX_UART_RO_BUS_B, CXP_RO_BUSB_DIR, true);
  r->ef_req = 0; ef_apply(r);                                 /* all fuses off at boot: the flight board enables them in the arming sequence */
  r->last_ring_us = hal_time_us(h);
  if (hal_reset_cause(h) == 1) r->flags |= ROTOR_FL_REBOOT;
  r->tasks[0] = (cx_task){ "ring", 50u, 0, rotor_task_ring, 0, 0 };
  r->tasks[1] = (cx_task){ "fast", 100u, 0, rotor_task_fast, 0, 0 };
  r->tasks[2] = (cx_task){ "slow", 1000u, 0, rotor_task_slow, 0, 0 };
  r->tasks[3] = (cx_task){ "wd", 10000u, 0, rotor_task_wd, 0, 0 };
  cx_sched_init(r->tasks, 4, hal_time_us(h));
}
void rotor_step(rotor_t *r, uint32_t dt_us) {
#ifdef CX_HOST_BUILD
  hal_host_advance(&r->hal, dt_us);
  if (r->hal.hang) return;
#else
  (void)dt_us;                                   /* target: time comes from the hardware timer */
#endif
  cx_sched_run(&r->hal, r->tasks, 4, r);
}
void rotor_task_ring(void *ctx) {
  rotor_t *r = (rotor_t *)ctx; const uint32_t before = r->ring.n_frames;
  ring_slave_poll(&r->ring);
  if (r->ring.n_frames != before) { r->last_ring_us = hal_time_us(&r->hal); r->flags = (uint8_t)(r->flags & ~ROTOR_FL_RING_LOSS); }
  ft_bus_poll(&r->bus[0]); ft_bus_poll(&r->bus[1]);
  r->n_ring++;
}
void rotor_task_fast(void *ctx) {
  rotor_t *r = (rotor_t *)ctx; const rotor_cfg *c = &r->cfg; const uint32_t now = hal_time_us(&r->hal);
  r->n_fast++;
  r->vin_code = hal_adc_read(&r->hal, CXP_RO_ADC_VIN);
  if (r->vin_code < r->vin_min_code) r->vin_min_code = r->vin_code;
  const uint32_t vin_x10mV = ((uint32_t)r->vin_code * c->vin_mV_per_lsb_x1000) / 10000u;
  if (vin_x10mV < c->vin_shed_x10mV && vin_x10mV > 100u) {      /* below 20 V: shed the 12 V fuses at once.  (a code near 0 means the divider is open: shed as well) */
    if (!r->shed) { shed_now(r); }
  } else if (vin_x10mV <= 100u && !r->shed) { shed_now(r); }
  /* staggered re-enable once VIN has been above the resume level long enough */
  if (r->shed) {
    if (vin_x10mV >= c->vin_resume_x10mV) {
      if (!r->vin_ok_timing) { r->vin_ok_timing = true; r->vin_ok_since_us = now; r->stagger_idx = 0; r->stagger_next_us = now + c->resume_hold_us; }
      if ((uint32_t)(now - r->vin_ok_since_us) >= c->resume_hold_us && (int32_t)(now - r->stagger_next_us) >= 0) {
        if (r->stagger_idx == 0) { r->shed = false; r->flags = (uint8_t)(r->flags & ~ROTOR_FL_SHED); r->ef_eff = 0; }   /* leave shed: fuses come back one at a time below */
        r->stagger_idx++; r->stagger_next_us = now + c->stagger_us;
      }
    } else r->vin_ok_timing = false;
  }
  if (!r->shed && r->stagger_idx < 3 && r->stagger_idx > 0) {     /* idx 1: 12A, idx 2: 12B (one per step), then everything requested */
    uint8_t allow = (uint8_t)(r->ef_req & ~EF_12V_MASK);
    if (r->stagger_idx >= 1) allow = (uint8_t)(allow | (r->ef_req & EF_12A));
    if (r->stagger_idx >= 2) allow = (uint8_t)(allow | (r->ef_req & EF_12B));
    const uint8_t keep = r->ef_req; r->ef_req = allow; ef_apply(r); r->ef_req = keep;
    if ((int32_t)(now - r->stagger_next_us) >= 0) { r->stagger_idx++; r->stagger_next_us = now + c->stagger_us; }
  } else if (!r->shed && r->stagger_idx >= 3) { r->stagger_idx = 0; ef_apply(r); }
  /* fuse fault inputs */
  for (uint8_t i = 0; i < 4; ++i) {
    const bool lvl = hal_gpio_read(&r->hal, EF_FLT[i]); const bool fault = c->flt_active_low ? !lvl : lvl;
    if (!(((uint32_t)r->ef_eff >> i) & 1u)) { r->ef_flt_seen[i] = false; continue; }
    if (!fault) { r->ef_flt_seen[i] = false; continue; }
    if (!r->ef_flt_seen[i]) { r->ef_flt_seen[i] = true; r->ef_flt_since[i] = now; }
    else if ((uint32_t)(now - r->ef_flt_since[i]) >= c->efuse_fault_us) { r->ef_fault = (uint8_t)(r->ef_fault | (1u << i)); ef_apply(r); if (i < 2) move_release_fuse(r, (uint8_t)(1u << i)); }
  }
}
static void queue_write_packet(rotor_t *r, uint8_t s, uint8_t b) {
  uint8_t pkt[32]; size_t n = 0;
  const rotor_servo_cfg *sc = &r->cfg.servo[s]; const ft_model_t m = (ft_model_t)sc->model;
  const bool tq_first = (r->pend[s] & PEND_TORQUE) && !(r->torque_on[s] && (r->pend[s] & PEND_MOVE));      /* torque off goes first; torque on follows the goal, so the servo holds the new goal and not the old one */
  const bool tq_only = !(r->pend[s] & (PEND_TLIM | PEND_MOVE));                                                       /* nothing else pending: the torque switch is what is left */
  if (tq_first || tq_only) { n = ft_build_torque_enable(pkt, sizeof pkt, sc->id, r->torque_on[s]); r->pend[s] = (uint8_t)(r->pend[s] & ~PEND_TORQUE); }
  else if (r->pend[s] & PEND_TLIM) { n = ft_build_torque_limit(pkt, sizeof pkt, sc->id, m, r->torque_limit[s]); r->torque_written[s] = r->torque_limit[s]; r->pend[s] = (uint8_t)(r->pend[s] & ~PEND_TLIM); }
  else if ((r->pend[s] & PEND_MOVE) && r->cmd_acc[s] && m != FT_MODEL_SCS0009) { n = ft_build_goal_acc(pkt, sizeof pkt, sc->id, m, r->cmd_acc[s], r->goal[s], 0, r->cmd_speed[s]); r->pend[s] = (uint8_t)(r->pend[s] & ~PEND_MOVE); }   /* the SCS series has no ACC register [recall] */
  else { n = ft_build_goal(pkt, sizeof pkt, sc->id, m, r->goal[s], 0, r->cmd_speed[s]); r->pend[s] = (uint8_t)(r->pend[s] & ~PEND_MOVE); }
  if (ft_bus_submit(&r->bus[b], pkt, n, false, 0)) { r->bus_cur_kind[b] = K_WRITE; r->bus_cur[b] = (int8_t)s; r->n_servo_tx++; }
}
void rotor_task_slow(void *ctx) {
  rotor_t *r = (rotor_t *)ctx; const rotor_cfg *c = &r->cfg; const uint32_t now = hal_time_us(&r->hal);
  /* Hall inputs (active low unless lock_active_high), then the pose bits, then 5 equal samples at 1 kHz change a debounced bit */
  uint8_t hall = 0;
  for (uint8_t i = 0; i < ROTOR_NLOCK; ++i) { const bool lv = hal_gpio_read(&r->hal, LOCK_PIN[i]); if (c->lock_active_high ? lv : !lv) hall = (uint8_t)(hall | (1u << i)); }
  r->hall_raw = hall;
  uint8_t want = hall;
  if (c->pose_mode) {
    want = 0;
    for (uint8_t p = 0; p < 2; ++p) {
      const uint8_t sw = (uint8_t)(3u * p), sc = (uint8_t)(3u * p + 1u);       /* winch id 1, crank id 2 of the bus of the arm slot */
      const uint8_t m = rotor_pose_arm(&c->pose, (uint8_t)(((uint32_t)hall >> (3u * p)) & 7u), r->st_valid[sc] && r->pos_n[sc] >= 3u, r->pos_f[sc], r->st_valid[sw] && r->pos_n[sw] >= 3u, r->pos_f[sw]);
      want = (uint8_t)(want | (m << (3u * p)));
    }
  }
  for (uint8_t i = 0; i < ROTOR_NLOCK; ++i) {
    const bool locked = ((uint32_t)want >> i) & 1u; const bool cur = ((uint32_t)r->lock_db >> i) & 1u;
    if (locked == cur) r->lock_cnt[i] = 0;
    else if (++r->lock_cnt[i] >= 5u) { r->lock_cnt[i] = 0; r->lock_db = (uint8_t)(r->lock_db ^ (1u << i)); }
  }
  /* a servo without 12 V / 6 V power cannot report: its cached state is not valid (stage 7: the pose bits must drop when a fuse is off, not keep the last position) */
  for (uint8_t i = 0; i < ROTOR_NSERVO; ++i) if (!(r->ef_eff & c->servo[i].efuse)) { r->st_valid[i] = false; r->pos_n[i] = 0; }
  /* servo buses */
  for (uint8_t b = 0; b < 2; ++b) {
    ft_bus *bus = &r->bus[b];
    if (!ft_bus_idle(bus)) continue;
    if (r->bus_cur_kind[b] == K_POLL && r->bus_cur[b] >= 0) {                   /* finish a poll */
      const int8_t s = r->bus_cur[b];
      if (bus->reply_ready && bus->reply.nparam >= 8 && ft_decode_state((ft_model_t)c->servo[s].model, bus->reply.params, bus->reply.nparam, &r->st[s])) { r->st_valid[s] = true; pos_push(r, (uint8_t)s); r->flags = (uint8_t)(r->flags & ~(b ? ROTOR_FL_BUSB_ERR : ROTOR_FL_BUSA_ERR)); }
      else if (bus->timed_out) { r->st_valid[s] = false; r->pos_n[s] = 0; if (r->ef_eff & c->servo[s].efuse) r->flags = (uint8_t)(r->flags | (b ? ROTOR_FL_BUSB_ERR : ROTOR_FL_BUSA_ERR)); }
      r->bus_cur_kind[b] = K_NONE; r->bus_cur[b] = -1;
    } else { r->bus_cur_kind[b] = K_NONE; r->bus_cur[b] = -1; }
    /* pending writes first (powered servos only), then the round-robin poll */
    bool sent = false;
    for (uint8_t s = 0; s < ROTOR_NSERVO && !sent; ++s) if (c->servo[s].bus == b && r->pend[s] && (r->ef_eff & c->servo[s].efuse)) { queue_write_packet(r, s, b); sent = true; }
    if (!sent) {
      for (uint8_t k = 0; k < 3 && !sent; ++k) {
        const uint8_t idx = (uint8_t)((r->bus_poll_next[b] + k) % 3u), s = (uint8_t)(b * 3u + idx);
        if (!(r->ef_eff & c->servo[s].efuse)) continue;
        uint8_t pkt[16]; const size_t n = ft_build_read(pkt, sizeof pkt, c->servo[s].id, FT_REG_PRESENT_POS, 8);
        if (ft_bus_submit(bus, pkt, n, true, c->servo[s].id)) { r->bus_cur_kind[b] = K_POLL; r->bus_cur[b] = (int8_t)s; sent = true; r->bus_poll_next[b] = (uint8_t)((idx + 1u) % 3u); }
      }
    }
  }
  /* budget release: a servo that reports standing at its goal gives its share back, or the time of the move is up */
  for (uint8_t s = 0; s < ROTOR_NSERVO; ++s) {
    if (!r->move_mA[s]) continue;
    const uint32_t held = now - r->move_since_us[s];
    const int32_t err = (int32_t)r->st[s].pos - (int32_t)r->goal[s];
    const bool arrived = r->st_valid[s] && held >= c->big_move_min_us + 20000u && (err < 24 && err > -24) && r->st[s].speed >= -4 && r->st[s].speed <= 4 && !r->pend[s];
    if (arrived || (int32_t)(now - r->move_until_us[s]) >= 0) move_release(r, s);
  }
}
void rotor_task_wd(void *ctx) {
  rotor_t *r = (rotor_t *)ctx; const rotor_cfg *c = &r->cfg; const uint32_t now = hal_time_us(&r->hal);
  hal_wdg_kick(&r->hal);
  const uint32_t quiet = now - r->last_ring_us;
  if (quiet > c->ring_hold_us) r->flags |= ROTOR_FL_RING_LOSS;
  if (quiet > c->ring_loss_us && (r->ef_req & EF_12V_MASK)) { r->ef_req = (uint8_t)(r->ef_req & ~EF_12V_MASK); ef_apply(r); move_release_fuse(r, EF_12V_MASK); }   /* ring lost for 2 s: the 12 V servo power is dropped, the flight board must re-enable */
}
