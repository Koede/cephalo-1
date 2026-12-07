#include <string.h>
#include "cx/cx_seq.h"
#include "cx/cx_math.h"
#include "cx/cx_canproto.h"
#include "cx/cx_ring.h"
#include "cx/cx_feetech.h"

/* member states */
enum { M_PEND = 0, M_SENT = 1, M_MOVE = 2, M_GUARD = 3, M_DONE = 4 };
#define PI_F CX_PI_F
#define RPM_TO_RAD (CX_PI_F / 30.0f)

const char *seq_fail_name(uint8_t c) {
  static const char *const n[SQE_COUNT] = { "none", "lock", "load", "servo dead", "servo temperature", "rotor input voltage", "pack voltage", "winding temperature", "rpm window", "timeout", "ring link", "rotor shed", "park", "refused", "no status", "esc" };
  return c < SQE_COUNT ? n[c] : "?";
}

/* ---------------- linkage tables ---------------- */
static float interp(const float *x, const float *y, float v) {          /* x ascending, clamped at the ends */
  if (v <= x[0]) return y[0];
  if (v >= x[SQ_TAB_N - 1]) return y[SQ_TAB_N - 1];
  uint16_t lo = 0, hi = SQ_TAB_N - 1;
  while ((uint16_t)(hi - lo) > 1u) { const uint16_t mid = (uint16_t)((lo + hi) / 2u); if (x[mid] <= v) lo = mid; else hi = mid; }
  const float d = x[hi] - x[lo]; return d > 0.0f ? y[lo] + (y[hi] - y[lo]) * (v - x[lo]) / d : y[lo];
}
float seq_swing_for_crank_deg(bool b, float rel) {
  const float phi0 = b ? SQ_B_PHI0_DEG : SQ_A_PHI0_DEG;
  return interp(b ? SQ_B_PHI : SQ_A_PHI, b ? SQ_B_THETA : SQ_A_THETA, rel + phi0);
}
float seq_crank_deg_for_swing(bool b, float swing) {                    /* theta is monotonic in phi: search on theta */
  const float *ph = b ? SQ_B_PHI : SQ_A_PHI, *th = b ? SQ_B_THETA : SQ_A_THETA; const float phi0 = b ? SQ_B_PHI0_DEG : SQ_A_PHI0_DEG;
  const bool inc = th[SQ_TAB_N - 1] > th[0];
  if (inc ? swing <= th[0] : swing >= th[0]) return ph[0] - phi0;
  if (inc ? swing >= th[SQ_TAB_N - 1] : swing <= th[SQ_TAB_N - 1]) return ph[SQ_TAB_N - 1] - phi0;
  uint16_t lo = 0, hi = SQ_TAB_N - 1;
  while ((uint16_t)(hi - lo) > 1u) { const uint16_t mid = (uint16_t)((lo + hi) / 2u); if (inc ? th[mid] <= swing : th[mid] >= swing) lo = mid; else hi = mid; }
  const float d = th[hi] - th[lo]; return (d != 0.0f ? ph[lo] + (ph[hi] - ph[lo]) * (swing - th[lo]) / d : ph[lo]) - phi0;
}
uint16_t seq_winch_counts_for_swing(bool b, float swing, float slack_mm) {
  const float lever = b ? SQ_B_LEVER_MM : SQ_A_LEVER_MM;            /* mm per rad of swing */
  const float mm = lever * cx_absf(swing) * (PI_F / 180.0f) + slack_mm;
  return (uint16_t)cx_clampf((float)SQ_HOME_WINCH + mm / SQ_MM_PER_COUNT * 1.0f, 0.0f, 4095.0f);
}
/* selector scale (D3): the table has the 4096 count scale of the repo file with the home SQ_HOME_SEL; the SCS0009 of the public documentation has 1024 counts over 300 deg */
static float sel_cpd(void) { return CX_SCS0009_RES == CX_SCS0009_RES_WEB ? 1024.0f / 300.0f : SQ_COUNTS_PER_DEG; }
static float sel_home(void) { return CX_SCS0009_RES == CX_SCS0009_RES_WEB ? (float)SQ_HOME_SEL * 0.25f : (float)SQ_HOME_SEL; }
uint16_t seq_sel_counts(float deg) { return (uint16_t)cx_clampf(sel_home() + deg * sel_cpd() + 0.5f, 0.0f, 4095.0f); }
static uint16_t sel_goal_from_step(int16_t pos) { return seq_sel_counts((float)(pos - SQ_HOME_SEL) / SQ_COUNTS_PER_DEG); }

/* ---------------- helpers ---------------- */
static uint8_t board_of(uint8_t arm) { return (arm == 1u || arm == 3u) ? 1u : 0u; }
static uint8_t slot_of(uint8_t arm) { return (uint8_t)(arm / 2u); }
/* servo current at a torque limit [board engineer D5]: I = I_noload + (I_stall - I_noload) x limit / stall torque.  The selector is on the 6 V branch and does not count in the 12 V budget of the rotor board. */
static uint16_t lim_ma(uint8_t id, uint16_t tq) {
  if (id == SQ_SV_SEL) return 0u;
  const uint32_t is = id == SQ_SV_CRANK ? SQ_STALL_MA_CRANK : SQ_STALL_MA_WINCH, i0 = id == SQ_SV_CRANK ? SQ_NOLOAD_MA_CRANK : SQ_NOLOAD_MA_WINCH, t = (tq == 0u || tq > 1000u) ? 1000u : tq;
  return (uint16_t)(i0 + (is - i0) * t / 1000u);
}
static uint16_t stall_ma(const seq_step *s) { return (uint16_t)(lim_ma(s->servo, s->torque) + (s->op == SQ_OP_SWING ? lim_ma(SQ_SV_WINCH, SQ_TQ_WINCH) : 0u)); }
static uint8_t srv(uint8_t bus, uint8_t id) { return (uint8_t)(bus * 3u + (uint8_t)(id - 1u)); }
static bool st_ok(const seq_in *in, uint8_t b) { return in->rvalid[b] && in->rstat[b] != 0; }
static uint16_t st_pos(const seq_in *in, uint8_t b, uint8_t bus, uint8_t id) { return cx_get_u16(in->rstat[b] + 9u + (size_t)srv(bus, id) * 4u); }
static int16_t st_load(const seq_in *in, uint8_t b, uint8_t bus, uint8_t id) { return (int16_t)((int8_t)in->rstat[b][11u + (size_t)srv(bus, id) * 4u]) * 8; }
static uint8_t st_temp(const seq_in *in, uint8_t b, uint8_t bus, uint8_t id) { return in->rstat[b][12u + 4u * srv(bus, id)]; }
static const seq_step *step_of(const seq_t *q, uint8_t m) { return &q->def->steps[q->idx + m]; }
static uint8_t n_members(const seq_t *q) { return (uint8_t)(q->gend - q->idx); }
static bool is_mover(uint8_t op) { return op == SQ_OP_MOVE || op == SQ_OP_SELECT || op == SQ_OP_SWING || op == SQ_OP_REEL || op == SQ_OP_HOLD_MOVE; }
static uint16_t tol_of(const seq_step *s) { return s->servo == SQ_SV_SEL ? (uint16_t)(CX_SCS0009_RES == CX_SCS0009_RES_WEB ? 3u : 8u) : (uint16_t)SQ_LIM_ARRIVE_TOL_COUNTS; }
static int32_t iabs(int32_t v) { return v < 0 ? -v : v; }

static void fail(seq_t *q, uint8_t code, uint8_t member) { if (q->state == SQS_RUN) { q->state = SQS_FAIL; q->fail = code; q->fail_step = (uint16_t)(q->idx + member); } }

static void open_group(seq_t *q, uint16_t idx) {
  q->idx = idx; memset(q->ms, 0, sizeof q->ms); memset(q->pend_valid, 0, sizeof q->pend_valid); q->cur_mA[0] = q->cur_mA[1] = 0;
  memset(q->busy_retries, 0, sizeof q->busy_retries); memset(q->retry_at, 0, sizeof q->retry_at);
  for (uint8_t i = 0; i < SQ_GROUP_MAX; ++i) q->wgoal[i] = 0xFFFFu;
  const seq_def *d = q->def; uint16_t e = (uint16_t)(idx + 1u);
  if (idx >= d->n) { q->gend = idx; return; }
  while (e < d->n && d->steps[e].group == d->steps[idx].group && (e - idx) < SQ_GROUP_MAX) e++;
  q->gend = e; q->n_groups++;
  if (d->steps[idx].op == SQ_OP_END) { q->state = SQS_DONE; }
}
void seq_init(seq_t *q) { memset(q, 0, sizeof *q); q->budget_mA = SQ_BUDGET_MA; }
bool seq_start(seq_t *q, uint8_t which, uint32_t now) {
  if (which >= SQ_SEQ_COUNT) return false;
  const uint32_t budget = q->budget_mA ? q->budget_mA : SQ_BUDGET_MA; const bool serial = q->serial_only;
  memset(q, 0, sizeof *q); q->budget_mA = budget; q->serial_only = serial;
  q->def = &SQ_SEQ[which]; q->which = which; q->state = SQS_RUN; q->t_start_us = now; q->steps_total = q->def->n;
  open_group(q, 0); return true;
}
void seq_abort(seq_t *q) { if (q->state == SQS_RUN) q->state = SQS_ABORT; }
const seq_step *seq_current(const seq_t *q) { return q->def ? &q->def->steps[q->idx < q->def->n ? q->idx : q->def->n - 1u] : 0; }
float seq_progress(const seq_t *q) { return (q->def && q->def->n) ? (q->state == SQS_DONE ? 1.0f : (float)q->idx / (float)q->def->n) : 0.0f; }

/* goal of a member in the servo's own scale */
static uint16_t member_goal(const seq_t *q, uint8_t m, const seq_in *in, bool *ok) {
  const seq_step *s = step_of(q, m); const uint8_t b = board_of(s->arm), bus = slot_of(s->arm); *ok = true;
  switch (s->op) {
    case SQ_OP_SELECT: return sel_goal_from_step(s->pos);
    case SQ_OP_HOLD_MOVE: if (!st_ok(in, b)) { *ok = false; return 0; } return st_pos(in, b, bus, s->servo);
    case SQ_OP_REEL: {                                                       /* cord length of the swing at the measured crank angle */
      if (!st_ok(in, b)) { *ok = false; return 0; }
      const float rel = ((float)st_pos(in, b, bus, SQ_SV_CRANK) - (float)SQ_HOME_CRANK) / SQ_COUNTS_PER_DEG;
      return seq_winch_counts_for_swing(b == 1u, seq_swing_for_crank_deg(b == 1u, rel), (float)s->aux2 * 0.01f);
    }
    default: return (uint16_t)s->pos;
  }
}

/* ---------------- guards ---------------- */
typedef enum { GV_FALSE = 0, GV_TRUE = 1 } gv;
static bool lock_bit_ok(const seq_in *in, uint8_t arm, uint8_t kind) {          /* kind 0 stow, 1 prop, 2 leg; true when the bit is SET */
  const uint8_t b = board_of(arm); if (!in->rvalid[b]) return false;
  return (in->rstat[b][2] >> (3u * slot_of(arm) + kind)) & 1u;
}
static bool guard_holds(seq_t *q, uint8_t m, const seq_in *in) {
  const seq_step *s = step_of(q, m); const uint8_t b = board_of(s->arm), bus = slot_of(s->arm);
  switch (s->guard) {
    case SQ_G_NONE: return true;
    case SQ_G_ARRIVED: { if (!is_mover(s->op) || !st_ok(in, b)) return true; bool ok; const uint16_t g = member_goal(q, m, in, &ok); return !ok || iabs((int32_t)st_pos(in, b, bus, s->servo) - (int32_t)g) <= 2 * (int32_t)tol_of(s); }
    case SQ_G_LOCK_STOW_CLEAR: return s->arm == 255 ? true : !lock_bit_ok(in, s->arm, 0) && in->rvalid[b];
    case SQ_G_LOCK_PROP_SET: return s->arm == 255 ? true : lock_bit_ok(in, s->arm, 1);
    case SQ_G_LOCK_STOW_SET: return s->arm == 255 ? true : lock_bit_ok(in, s->arm, 0);
    case SQ_G_LOCK_LEG_SET: { if (s->arm != 255) return lock_bit_ok(in, s->arm, 2); return lock_bit_ok(in, 0, 2) && lock_bit_ok(in, 2, 2) && lock_bit_ok(in, 1, 2) && lock_bit_ok(in, 3, 2); }
    case SQ_G_RPM_DEPLOY: {
      if (!in->esc_ok[0] || !in->esc_ok[1]) return false;
      const float tol = (float)s->torque * RPM_TO_RAD;
      return cx_absf(cx_absf(in->omega[0]) - (float)s->speed * RPM_TO_RAD) <= tol && cx_absf(cx_absf(in->omega[1]) - (float)s->aux * RPM_TO_RAD) <= tol;
    }
    case SQ_G_RPM_STOPPED: return in->esc_ok[0] && in->esc_ok[1] && (cx_absf(in->omega[0]) < (float)s->speed || in->esc_state[0] == ESC_ST_PARKED) && (cx_absf(in->omega[1]) < (float)s->speed || in->esc_state[1] == ESC_ST_PARKED);
    case SQ_G_PARKED: return in->esc_ok[0] && in->esc_ok[1] && in->esc_state[0] == ESC_ST_PARKED && in->esc_state[1] == ESC_ST_PARKED;
    default: return false;
  }
}
static uint32_t guard_timeout_ms(const seq_step *s) {
  switch (s->guard) {
    case SQ_G_LOCK_STOW_CLEAR: return SQ_LIM_LOCK_CLEAR_TIMEOUT_MS;
    case SQ_G_LOCK_PROP_SET: case SQ_G_LOCK_STOW_SET: case SQ_G_LOCK_LEG_SET: return SQ_LIM_LOCK_TIMEOUT_MS;
    case SQ_G_RPM_DEPLOY: return SQ_LIM_RPM_TIMEOUT_MS;   /* NOLINT(bugprone-branch-clone): two table constants that happen to have the same value (8000 ms) must stay two cases */
    case SQ_G_RPM_STOPPED: return SQ_LIM_STOPPED_TIMEOUT_MS;
    case SQ_G_PARKED: return SQ_LIM_PARK_TIMEOUT_MS;
    default: return 500u;
  }
}
static uint8_t guard_code(const seq_step *s) {
  switch (s->guard) {
    case SQ_G_LOCK_STOW_CLEAR: case SQ_G_LOCK_PROP_SET: case SQ_G_LOCK_STOW_SET: case SQ_G_LOCK_LEG_SET: return SQE_LOCK;
    case SQ_G_RPM_DEPLOY: case SQ_G_RPM_STOPPED: return SQE_RPM;
    case SQ_G_PARKED: return SQE_PARK;
    default: return SQE_TIMEOUT;
  }
}

/* ---------------- monitors, once per tick for every member that is in flight ---------------- */
static void monitors(seq_t *q, const seq_in *in) {
  const uint32_t now = in->now_us; const uint8_t n = n_members(q);
  for (uint8_t m = 0; m < n && q->state == SQS_RUN; ++m) {
    if (q->ms[m] < M_SENT || q->ms[m] > M_GUARD) continue;
    const seq_step *s = step_of(q, m); const uint8_t b = board_of(s->arm);
    if (s->mon & SQ_M_VOLT) { if (in->pack_v > 5.0f && in->pack_v < in->volt_min) { fail(q, SQE_VOLT, m); return; } }
    if (s->mon & SQ_M_WINDING) { for (int i = 0; i < 2; ++i) if (in->winding_valid && in->winding_c[i] > in->winding_max) { fail(q, SQE_WINDING, m); return; } }
    if (s->arm == 255) continue;
    if (!in->rlink[b]) { fail(q, SQE_LINK, m); return; }
    if (!st_ok(in, b)) continue;
    if (in->rstat[b][3] & 1u) { fail(q, SQE_SHED, m); return; }                                  /* ROTOR_FL_SHED: the rotor board dropped the 12 V servo power */
    const uint8_t bus = slot_of(s->arm);
    if (s->mon & SQ_M_VIN) { const uint16_t vin = cx_get_u16(in->rstat[b] + 4); if (vin < SQ_LIM_VIN_MIN_X10MV && vin > 100u) { fail(q, SQE_VIN, m); return; } }
    if (s->mon & SQ_M_TEMP) {
      const uint8_t t1 = st_temp(in, b, bus, s->servo), t2 = st_temp(in, b, bus, SQ_SV_WINCH);
      if ((t1 != 0xFFu && t1 > SQ_LIM_SERVO_TEMP_C) || (s->op == SQ_OP_SWING && t2 != 0xFFu && t2 > SQ_LIM_SERVO_TEMP_C)) { fail(q, SQE_TEMP, m); return; }
    }
    if ((s->mon & SQ_M_LOAD) && s->load_max) {
      int16_t l = st_load(in, b, bus, s->servo); if (l < 0) l = (int16_t)-l;
      bool over = l > (int16_t)s->load_max;
      if (s->op == SQ_OP_SWING && s->load_max2) { int16_t lw = st_load(in, b, bus, SQ_SV_WINCH); if (lw < 0) lw = (int16_t)-lw; if (lw > (int16_t)s->load_max2) over = true; }
      if (over) { if (!q->t_load[m]) q->t_load[m] = now ? now : 1u; else if ((uint32_t)(now - q->t_load[m]) > 50000u) { fail(q, SQE_LOAD, m); return; } } else q->t_load[m] = 0;
    }
    /* servo not driving: the step has been running for 300 ms, the servo is more than 5 deg from the goal, its position did not change for 100 ms and its load is near zero */
    if ((s->mon & SQ_M_DEAD) && q->ms[m] == M_MOVE && is_mover(s->op) && s->op != SQ_OP_HOLD_MOVE && (uint32_t)(now - q->t0[m]) > 300000u) {
      const uint16_t p = st_pos(in, b, bus, s->servo); int16_t l = st_load(in, b, bus, s->servo); if (l < 0) l = (int16_t)-l;
      if (iabs((int32_t)p - (int32_t)q->last_pos[m]) >= 2) { q->last_pos[m] = p; q->t_prog[m] = now; }
      const int32_t err = iabs((int32_t)p - (int32_t)q->goal[m]);
      if (err > SQ_LIM_DEAD_ERR_COUNTS && l < SQ_LIM_DEAD_LOAD_PERMILLE && (uint32_t)(now - q->t_prog[m]) >= SQ_LIM_DEAD_MS * 1000u) { fail(q, SQE_DEAD, m); return; }
    }
  }
}

void seq_update(seq_t *q, const seq_in *in) {
  if (q->state != SQS_RUN) return;
  const uint32_t now = in->now_us; const uint8_t n = n_members(q);
  monitors(q, in);
  for (uint8_t m = 0; m < n && q->state == SQS_RUN; ++m) {
    const seq_step *s = step_of(q, m); const uint8_t b = board_of(s->arm), bus = slot_of(s->arm);
    if (q->ms[m] == M_MOVE) {
      if (is_mover(s->op) && s->op != SQ_OP_HOLD_MOVE) {
        if (!st_ok(in, b)) continue;
        if (in->rstat_n[b] != q->last_n[m]) {                                                 /* a fresh status block */
          q->last_n[m] = in->rstat_n[b];
          const int32_t err = iabs((int32_t)st_pos(in, b, bus, s->servo) - (int32_t)q->goal[m]);
          if (err <= (int32_t)tol_of(s)) { if (!q->t_arr[m]) q->t_arr[m] = now ? now : 1u; else if ((uint32_t)(now - q->t_arr[m]) >= 30000u) { q->ms[m] = M_GUARD; q->t_done[m] = now; q->t_guard[m] = now; } }
          else q->t_arr[m] = 0;
        }
        if ((uint32_t)(now - q->t0[m]) > (uint32_t)SQ_LIM_ARRIVE_TIMEOUT_MS * 1000u) { fail(q, SQE_TIMEOUT, m); return; }
      } else if (s->op == SQ_OP_HOLD_MOVE || s->op == SQ_OP_WAIT) { q->ms[m] = M_GUARD; q->t_done[m] = now; q->t_guard[m] = now; }
      else if (s->op == SQ_OP_SYS) {
        /* PINS_*: a pause only.  SPOOL, BRAKE, PARK: the guard below decides; for these the wait time starts when the guard holds */
        const uint8_t sys = (uint8_t)s->pos;
        if (sys == SQ_SYS_PINS_OUT || sys == SQ_SYS_PINS_IN || sys == SQ_SYS_ESC_OFF) { q->ms[m] = M_GUARD; q->t_done[m] = now; q->t_guard[m] = now; }
        else {
          if (guard_holds(q, m, in)) { if (!q->t_arr[m]) q->t_arr[m] = now ? now : 1u; const uint32_t hold = s->guard == SQ_G_RPM_DEPLOY ? SQ_LIM_RPM_HOLD_MS * 1000u : 0u;
            if ((uint32_t)(now - q->t_arr[m]) >= hold) { q->ms[m] = M_GUARD; q->t_done[m] = now; q->t_guard[m] = now; q->t_arr[m] = 0; q->sys_phase = 1; } }
          else q->t_arr[m] = 0;
          if ((uint32_t)(now - q->t0[m]) > guard_timeout_ms(s) * 1000u) { fail(q, guard_code(s), m); return; }
        }
      }
    }
    if (q->ms[m] == M_GUARD) {
      const bool sys_guarded = s->op == SQ_OP_SYS && (s->pos == SQ_SYS_SPOOL || s->pos == SQ_SYS_BRAKE || s->pos == SQ_SYS_PARK);
      if ((uint32_t)(now - q->t_done[m]) < (uint32_t)s->wait_ms * 1000u) continue;
      if (sys_guarded || guard_holds(q, m, in)) { q->ms[m] = M_DONE; if (s->op == SQ_OP_TORQUE || is_mover(s->op) || true) {} }
      else if ((uint32_t)(now - q->t_guard[m] - (uint32_t)s->wait_ms * 1000u) > guard_timeout_ms(s) * 1000u) { fail(q, guard_code(s), m); return; }
    }
    if (q->ms[m] == M_DONE && q->cur_mA[b] && s->arm != 255) { /* released below */ }
  }
  /* current accounting: members in flight */
  q->cur_mA[0] = q->cur_mA[1] = 0;
  for (uint8_t m = 0; m < n; ++m) {
    if (q->ms[m] == M_SENT || q->ms[m] == M_MOVE) { const seq_step *s = step_of(q, m); if (s->arm == 255 || !is_mover(s->op)) continue; q->cur_mA[board_of(s->arm)] = (uint16_t)(q->cur_mA[board_of(s->arm)] + stall_ma(s)); }
  }
  bool all = true; for (uint8_t m = 0; m < n; ++m) if (q->ms[m] != M_DONE) all = false;
  if (all && q->state == SQS_RUN) { q->n_steps_done = (uint32_t)(q->n_steps_done + n); open_group(q, q->gend); }
}

/* ---------------- actions ---------------- */
static void fill_move(seq_act *a, const seq_step *s, uint16_t pos, uint8_t id, uint16_t speed, bool sel_scale) {
  a->kind = SA_MOVE; a->board = board_of(s->arm); a->bus = slot_of(s->arm); a->id = id; a->pos = pos; a->speed = speed; a->acc = s->acc; a->torque = s->torque ? s->torque : 1000u;
  (void)sel_scale;
}
bool seq_next(seq_t *q, const seq_in *in, uint8_t idle_mask, seq_act *a) {
  if (q->state != SQS_RUN) return false;
  const uint32_t now = in->now_us; const uint8_t n = n_members(q); memset(a, 0, sizeof *a);
  /* 1. follow updates of the winches of running swings: one per fresh status block */
  for (uint8_t m = 0; m < n; ++m) {
    const seq_step *s = step_of(q, m);
    if (s->op != SQ_OP_SWING || (q->ms[m] != M_MOVE && q->ms[m] != M_GUARD)) continue;
    const uint8_t b = board_of(s->arm), bus = slot_of(s->arm); if (!(((uint32_t)idle_mask >> b) & 1u) || !st_ok(in, b) || q->pend_valid[b] || q->fol_pend[b]) continue;
    const float rel = ((float)st_pos(in, b, bus, SQ_SV_CRANK) - (float)SQ_HOME_CRANK) / SQ_COUNTS_PER_DEG;
    const uint16_t w = seq_winch_counts_for_swing(b == 1u, seq_swing_for_crank_deg(b == 1u, rel), (float)s->aux2 * 0.01f);
    if (q->wgoal[m] != 0xFFFFu && iabs((int32_t)w - (int32_t)q->wgoal[m]) < 2) continue;
    seq_act x; memset(&x, 0, sizeof x); fill_move(&x, s, w, SQ_SV_WINCH, s->aux, false); x.torque = SQ_TQ_WINCH; x.acc = s->acc; x.pos = w;
    *a = x; a->sys = 0xFE; a->a0 = m; return true;                                                 /* sys = 0xFE tags a follow update of member m */
  }
  /* 2. the first pending member that the budget and the ring master allow */
  for (uint8_t m = 0; m < n; ++m) {
    if (q->ms[m] != M_PEND) continue;
    const seq_step *s = step_of(q, m);
    if (s->op == SQ_OP_END) continue;
    if (s->op == SQ_OP_WAIT) { q->ms[m] = M_MOVE; q->t0[m] = now; continue; }
    if (s->op == SQ_OP_SYS) {
      if (s->flags & SQ_F_DELEGATED) {                                                             /* already satisfied (rotors stopped, parked)? then nothing to do */
        if (guard_holds(q, m, in)) { q->ms[m] = M_DONE; continue; }
      }
      a->kind = SA_SYS; a->sys = (uint8_t)s->pos; a->a0 = (int16_t)s->speed; a->a1 = (int16_t)s->acc; a->a2 = (int16_t)s->aux; a->a3 = (int16_t)s->aux2; a->a4 = (int16_t)s->torque; a->board = 255;
      q->ms[m] = M_MOVE; q->t0[m] = now; q->t_arr[m] = 0; a->pos = (uint16_t)m; return true;
    }
    const uint8_t b = board_of(s->arm), bus = slot_of(s->arm);
    if (!(((uint32_t)idle_mask >> b) & 1u) || (int32_t)(now - q->retry_at[m]) < 0 || q->pend_valid[b] || q->fol_pend[b]) continue;
    if (!in->rlink[b]) { fail(q, SQE_LINK, m); return false; }
    uint16_t want = (uint16_t)(stall_ma(s));
    if (s->op == SQ_OP_TORQUE || s->op == SQ_OP_SELECT) want = 0u;                    /* the selector is on the 6 V branch, a torque switch draws nothing */
    if (q->cur_mA[b] && (uint32_t)q->cur_mA[b] + want > (q->serial_only ? 1u : q->budget_mA)) continue;       /* does not fit now: wait for a member that is running on this board */
    if (q->serial_only && q->cur_mA[b] && want) continue;
    if (s->op == SQ_OP_TORQUE) { a->kind = SA_TORQUE; a->board = b; a->bus = bus; a->id = s->servo; a->on = s->pos != 0; a->pos = m; q->ms[m] = M_SENT; q->t0[m] = now; q->pend_valid[b] = true; q->pend_member[b] = m; return true; }
    bool ok; const uint16_t g = member_goal(q, m, in, &ok);
    if (!ok) { fail(q, SQE_NO_STATUS, m); return false; }
    q->goal[m] = g; q->last_pos[m] = st_ok(in, b) ? st_pos(in, b, bus, s->servo) : g; q->t_prog[m] = now; q->t_arr[m] = 0; q->last_n[m] = in->rstat_n[b];
    fill_move(a, s, g, s->servo, s->speed, s->servo == SQ_SV_SEL);
    if (s->op == SQ_OP_HOLD_MOVE && !s->speed) a->speed = 0;
    q->ms[m] = M_SENT; q->t0[m] = now; q->pend_valid[b] = true; q->pend_member[b] = m; q->cur_mA[b] = (uint16_t)(q->cur_mA[b] + want);
    return true;
  }
  return false;
}
void seq_sent(seq_t *q, const seq_act *a) {
  if (a->kind == SA_SYS) return;                                           /* SYS: the member went to M_MOVE in seq_next */
  if (a->sys == 0xFE && a->board < 2u) { q->fol_m[a->board] = (uint8_t)a->a0; q->fol_v[a->board] = a->pos; q->fol_pend[a->board] = true; }   /* a follow update: its goal counts as sent when the rotor acknowledges it */
}
void seq_ack(seq_t *q, uint8_t board, uint8_t status, bool link_ok) {
  if (board > 1u) return;
  if (q->fol_pend[board]) {
    q->fol_pend[board] = false;
    if (q->state != SQS_RUN) return;
    if (!link_ok) { fail(q, SQE_LINK, q->fol_m[board]); return; }
    if (status == RING_ST_OK) q->wgoal[q->fol_m[board] % SQ_GROUP_MAX] = q->fol_v[board]; else if (status == RING_ST_SHED) fail(q, SQE_SHED, q->fol_m[board]); else if (status != RING_ST_BUSY) fail(q, SQE_REFUSED, q->fol_m[board]);
    return;
  }
  if (!q->pend_valid[board]) return;
  const uint8_t m = q->pend_member[board]; q->pend_valid[board] = false;
  if (q->state != SQS_RUN) return;
  if (!link_ok) { fail(q, SQE_LINK, m); return; }
  if (status == RING_ST_OK) { const seq_step *s = step_of(q, m); q->ms[m] = (s->op == SQ_OP_TORQUE) ? M_GUARD : M_MOVE; if (s->op == SQ_OP_TORQUE) { q->t_done[m] = q->t0[m]; q->t_guard[m] = q->t0[m]; } return; }
  if (status == RING_ST_BUSY) { if (++q->busy_retries[m] < 200u) { q->n_busy++; q->ms[m] = M_PEND; q->retry_at[m] = (uint32_t)(q->t0[m] + 20000u); const seq_step *s = step_of(q, m); const uint8_t b = board_of(s->arm); uint16_t w = (uint16_t)(stall_ma(s)); if (q->cur_mA[b] >= w) q->cur_mA[b] = (uint16_t)(q->cur_mA[b] - w); return; } fail(q, SQE_TIMEOUT, m); return; }
  if (status == RING_ST_SHED) { fail(q, SQE_SHED, m); return; }
  fail(q, SQE_REFUSED, m);
}
void seq_sys_done(seq_t *q) { (void)q; }

int seq_final_pos(uint8_t which, uint8_t board, uint8_t bus, uint8_t id) {
  if (which >= SQ_SEQ_COUNT) return -1;
  const seq_def *d = &SQ_SEQ[which]; int v = -1;
  for (uint16_t i = 0; i < d->n; ++i) {
    const seq_step *s = &d->steps[i];
    if (s->arm == 255 || board_of(s->arm) != board || slot_of(s->arm) != bus) continue;
    if (s->op == SQ_OP_SELECT && id == SQ_SV_SEL) v = sel_goal_from_step(s->pos);
    else if ((s->op == SQ_OP_SWING || s->op == SQ_OP_MOVE) && s->servo == id) v = s->pos;
    else if (s->op == SQ_OP_SWING && id == SQ_SV_WINCH) v = seq_winch_counts_for_swing(board == 1u, s->pos == 0 ? 0.0f : seq_swing_for_crank_deg(board == 1u, ((float)s->pos - (float)SQ_HOME_CRANK) / SQ_COUNTS_PER_DEG), (float)s->aux2 * 0.01f);
    else if (s->op == SQ_OP_REEL && id == SQ_SV_WINCH) v = -2;
  }
  return v;
}
/* the action of the table row of the plant fault that the failure code stands for: F1 SERVO_DEAD (dead servo), F2 BOLT_STUCK (lock), F3 ESC_TORQUE_LOSS (rotor speed).  The row is found by name, so a rev6 table with
   rows in another order or with more rows works; a missing row gives ACT_LOG.  Every other failure code stops the sequence and is logged. */
static uint8_t action_of(const char *name) {
  for (uint8_t i = 0; i < SQ_FAULT_COUNT; ++i) { const char *a = SQ_FAULTS[i].name, *b = name; while (*a && *a == *b) { ++a; ++b; } if (*a == 0 && *b == 0) return SQ_FAULTS[i].action; }
  return ACT_LOG;
}
uint8_t seq_fault_action(uint8_t c) {
  switch (c) {
    case SQE_NONE: return ACT_NONE_;
    case SQE_DEAD: return action_of("SERVO_DEAD");
    case SQE_LOCK: return action_of("BOLT_STUCK");
    case SQE_ESC: return action_of("ESC_TORQUE_LOSS");
    default: return ACT_LOG;
  }
}
