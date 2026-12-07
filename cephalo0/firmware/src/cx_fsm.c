#include "cx/cx_fsm.h"

static int strcmp_eq(const char *a, const char *b) { while (*a && *b && *a == *b) { ++a; ++b; } return *a == *b; }   /* no libc: 1 when equal */
#define I X_IGN
#define R X_REJ
/* Transition table: rows are states, columns are events in the order of fsm_event.
   Event columns:  ARM  DISARM PROP  TAKEOFF LAND  STOW  LEGS  KILL | ST_OK ST_FAIL STEP_DONE SPOOL_RDY TOUCHDOWN SPUN_DN PARKED STOWED | F_LAND F_HOLD F_KILL ACK */
static const uint8_t TRANS[S_COUNT][E_COUNT] = {
/* BOOT        */ { R, R, R, R, R, R, R, S_KILLED,        S_DISARMED, S_KILLED, I, I, I, I, I, I,       S_KILLED, S_KILLED, S_KILLED, I },
/* DISARMED    */ { S_BALL, I, R, R, R, R, R, S_KILLED,   I, I, I, I, I, I, I, I,                       I, I, S_KILLED, I },
/* BALL        */ { I, S_DISARMED, S_DEPLOY_PROP, R, R, I, S_DEPLOY_LEGS, S_KILLED,   I, I, I, I, I, I, I, I,   S_HOLD_FAULT, S_HOLD_FAULT, S_KILLED, I },
/* DEPLOY_PROP */ { I, R, I, R, R, S_STOW_PROP, R, S_KILLED,  I, I, S_PROP_READY, I, I, I, I, I,        S_HOLD_FAULT, S_HOLD_FAULT, S_KILLED, I },
/* PROP_READY  */ { I, R, I, S_PROP_SPOOL, I, S_STOW_PROP, R, S_KILLED,   I, I, I, I, I, I, I, I,       S_HOLD_FAULT, S_HOLD_FAULT, S_KILLED, I },
/* PROP_SPOOL  */ { I, R, R, I, S_SPINDOWN, R, R, S_KILLED,   I, I, I, S_PROP_FLY, I, I, I, I,         S_SPINDOWN, S_SPINDOWN, S_KILLED, I },
/* PROP_FLY    */ { I, R, R, I, S_PROP_LAND, R, R, S_KILLED,  I, I, I, I, I, I, I, I,                  S_PROP_LAND, S_PROP_LAND, S_KILLED, I },
/* PROP_LAND   */ { I, R, R, I, I, R, R, S_KILLED,            I, I, I, I, S_SPINDOWN, I, I, I,         I, I, S_KILLED, I },
/* SPINDOWN    */ { I, R, R, R, I, R, R, S_KILLED,            I, I, I, I, I, S_PARK, I, I,             I, I, S_KILLED, I },
/* PARK        */ { I, R, R, R, I, R, R, S_KILLED,            I, I, I, I, I, I, S_PROP_READY, I,       I, I, S_KILLED, I },
/* STOW_PROP   */ { I, R, R, R, R, I, R, S_KILLED,            I, I, I, I, I, I, I, S_BALL,             S_HOLD_FAULT, S_HOLD_FAULT, S_KILLED, I },
/* DEPLOY_LEGS */ { I, R, R, R, R, S_STOW_LEGS, I, S_KILLED,  I, I, S_LEGS, I, I, I, I, I,             S_HOLD_FAULT, S_HOLD_FAULT, S_KILLED, I },
/* LEGS        */ { I, R, R, R, R, S_STOW_LEGS, I, S_KILLED,  I, I, I, I, I, I, I, I,                  S_HOLD_FAULT, S_HOLD_FAULT, S_KILLED, I },
/* STOW_LEGS   */ { I, R, R, R, R, I, R, S_KILLED,            I, I, I, I, I, I, I, S_BALL,             S_HOLD_FAULT, S_HOLD_FAULT, S_KILLED, I },
/* HOLD_FAULT  */ { R, S_DISARMED, R, R, R, R, R, S_KILLED,  I, I, I, I, I, I, I, I,                  I, I, S_KILLED, S_DISARMED },
/* KILLED      */ { R, R, R, R, R, R, R, I,                   I, I, I, I, I, I, I, I,                  I, I, I, I },
};
#undef I
#undef R
uint8_t fsm_next(fsm_state s, fsm_event e) { return ((unsigned)s < S_COUNT && (unsigned)e < E_COUNT) ? TRANS[s][e] : X_REJ; }

/* Fault matrix: one string per fault, one character per state in the order of fsm_state:
   BOOT DISARMED BALL DEPLOY_PROP PROP_READY PROP_SPOOL PROP_FLY PROP_LAND SPINDOWN PARK STOW_PROP DEPLOY_LEGS LEGS STOW_LEGS HOLD_FAULT KILLED
   N = log only, L = land (controlled), H = hold (stop moving, rotors coast or park, servos hold), K = kill (motor power cut, latched until power cycle).
   In the air an H or L both end in the landing sequence (the transition table maps them), so a fault never drops the machine onto the "ground" states while it flies. */
static const char *const FM[F_COUNT] = {
/*                          BOOT DISARM BALL DEPLP READY SPOOL FLY LAND SPIND PARK STOWP DEPLL LEGS STOWL HOLD KILL */
/* BATT_WARN    (<30 V)  */ "N    N      N    N     N     L     L   N    N     N    N     N     N    N     N    N",
/* BATT_CRIT    (<27 V)  */ "N    N      H    H     H     L     L   N    N     N    H     H     H    H     N    N",
/* BMS_ALERT             */ "N    N      H    H     H     L     L   N    N     N    H     H     H    H     N    N",
/* ESC_LINK              */ "N    N      N    N     H     K     K   K    N     N    N     N     N    N     N    N",
/* ESC_FAULT             */ "N    N      N    N     H     K     K   K    N     N    N     N     N    N     N    N",
/* ESC_WINDING (>130 C)  */ "N    N      N    N     H     L     L   N    N     N    N     N     N    N     N    N",
/* IMU_FAIL              */ "N    N      H    H     H     L     L   N    N     N    H     H     H    H     N    N",
/* TILT (>45 deg)        */ "N    N      N    H     H     L     K   K    N     N    N     H     N    N     N    N",
/* RING_LINK             */ "N    N      H    H     H     L     L   N    N     N    H     H     H    H     N    N",
/* LOCK_MISMATCH         */ "N    N      N    H     H     L     L   L    N     N    H     H     H    H     N    N",
/* RADIO_LOSS            */ "N    N      H    H     H     L     L   N    N     N    H     H     H    H     N    N",
/* COMPUTE_LOSS          */ "N    N      N    N     N     N     N   N    N     N    N     N     N    N     N    N",
/* FC_TEMP               */ "N    N      H    H     H     L     L   N    N     N    H     H     H    H     N    N",
/* SERVO_FAULT           */ "N    N      N    H     N     N     N   N    N     N    H     H     H    H     N    N",
/* RANGE_LOSS            */ "N    N      N    N     N     L     L   N    N     N    N     N     N    N     N    N",
/* FLOW_LOSS             */ "N    N      N    N     N     L     L   N    N     N    N     N     N    N     N    N",
/* BARO_FAIL             */ "N    N      N    N     N     N     N   N    N     N    N     N     N    N     N    N",
/* KILL_LINE             */ "K    K      K    K     K     K     K   K    K     K    K     K     K    K     K    N",
/* WDG_RESET             */ "K    K      K    K     K     K     K   K    K     K    K     K     K    K     K    N",
};
/* D4: the ESC_LINK row by policy.  Row 0 is the shipping row (it equals the ESC_LINK row of FM above, and tests/test_fsm.c checks that). */
static const char *const ESC_LOSS_ROW[FSM_ESC_LOSS_COUNT] = {
/*                          BOOT DISARM BALL DEPLP READY SPOOL FLY LAND SPIND PARK STOWP DEPLL LEGS STOWL HOLD KILL */
/* KILL (default)        */ "N    N      N    N     H     K     K   K    N     N    N     N     N    N     N    N",
/* LAND                  */ "N    N      N    N     H     L     L   N    N     N    N     N     N    N     N    N",
};
static uint8_t g_esc_loss = FSM_ESC_LOSS_KILL;
void fsm_set_esc_loss_policy(uint8_t row) { g_esc_loss = row < FSM_ESC_LOSS_COUNT ? row : (uint8_t)FSM_ESC_LOSS_KILL; }
uint8_t fsm_esc_loss_policy(void) { return g_esc_loss; }
fsm_action fsm_fault_action(fsm_fault f, fsm_state s) {
  if ((unsigned)f >= F_COUNT || (unsigned)s >= S_COUNT) return ACT_KILL;
  const char *row = (f == F_ESC_LINK) ? ESC_LOSS_ROW[g_esc_loss] : FM[f]; unsigned col = 0;
  for (; *row; ++row) { if (*row == ' ') continue; if (col == (unsigned)s) { switch (*row) { case 'L': return ACT_LAND; case 'H': return ACT_HOLD; case 'K': return ACT_KILL; default: return ACT_NONE; } } col++; }
  return ACT_KILL;                                                 /* a short row is a table bug: fail safe */
}
fsm_event fsm_action_event(fsm_action a) { return a == ACT_LAND ? E_FAULT_LAND : a == ACT_HOLD ? E_FAULT_HOLD : a == ACT_KILL ? E_FAULT_KILL : E_COUNT; }

static const char *const SN[S_COUNT] = { "BOOT", "DISARMED", "BALL", "DEPLOY_PROP", "PROP_READY", "PROP_SPOOL", "PROP_FLY", "PROP_LAND", "SPINDOWN", "PARK", "STOW_PROP", "DEPLOY_LEGS", "LEGS", "STOW_LEGS", "HOLD_FAULT", "KILLED" };
static const char *const EN[E_COUNT] = { "CMD_ARM", "CMD_DISARM", "CMD_PROP", "CMD_TAKEOFF", "CMD_LAND", "CMD_STOW", "CMD_LEGS", "CMD_KILL", "SELFTEST_OK", "SELFTEST_FAIL", "STEP_DONE", "SPOOL_READY", "TOUCHDOWN", "SPUN_DOWN", "PARKED", "STOWED", "FAULT_LAND", "FAULT_HOLD", "FAULT_KILL", "ACK_FAULT" };
static const char *const FN[F_COUNT] = { "BATT_WARN", "BATT_CRIT", "BMS_ALERT", "ESC_LINK", "ESC_FAULT", "ESC_WINDING", "IMU_FAIL", "TILT", "RING_LINK", "LOCK_MISMATCH", "RADIO_LOSS", "COMPUTE_LOSS", "FC_TEMP", "SERVO_FAULT", "RANGE_LOSS", "FLOW_LOSS", "BARO_FAIL", "KILL_LINE", "WDG_RESET" };
const char *fsm_state_name(fsm_state s) { return (unsigned)s < S_COUNT ? SN[s] : "?"; }
const char *fsm_event_name(fsm_event e) { return (unsigned)e < E_COUNT ? EN[e] : "?"; }
const char *fsm_fault_name(fsm_fault f) { return (unsigned)f < F_COUNT ? FN[f] : "?"; }
bool fsm_is_air(fsm_state s) { return s == S_PROP_SPOOL || s == S_PROP_FLY || s == S_PROP_LAND; }
bool fsm_motors_allowed(fsm_state s) { return s != S_BOOT && s != S_DISARMED && s != S_KILLED && s != S_HOLD_FAULT; }

uint8_t fsm_guard(const fsm_guard_in *g, fsm_state s, fsm_event e) {
  if (!g->estop_ok || !g->armsw_ok) { if (e == E_CMD_ARM || e == E_CMD_PROP || e == E_CMD_TAKEOFF || e == E_CMD_LEGS) return GR_ARMSW; }
  switch (e) {
    case E_CMD_ARM:                                                 /* DISARMED -> BALL */
      if (!g->selftest_ok) return GR_NOT_SELFTEST;
      if (g->fault_latched) return GR_FAULT_LATCHED;
      if (!g->esc_link[0] || !g->esc_link[1] || !g->ring_link[0] || !g->ring_link[1]) return GR_LINK;
      if (g->pack_v < g->batt_deploy_min_v) return GR_BATT_LOW;
      return GR_OK;
    case E_CMD_PROP: case E_CMD_LEGS:                               /* BALL -> DEPLOY */
      if (g->fault_latched) return GR_FAULT_LATCHED;
      if (g->tilt_deg > g->tilt_max_deg) return GR_TILT;
      if (!g->ring_link[0] || !g->ring_link[1]) return GR_LINK;
      if (g->pack_v < g->batt_deploy_min_v) return GR_BATT_LOW;
      if (!g->locks_ok_for_target) return GR_LOCK;                  /* the stowed lock pattern must read as expected before anything moves */
      return GR_OK;
    case E_CMD_TAKEOFF:                                             /* PROP_READY -> SPOOL */
      if (g->fault_latched) return GR_FAULT_LATCHED;
      if (!g->esc_link[0] || !g->esc_link[1] || !g->ring_link[0] || !g->ring_link[1]) return GR_LINK;
      if (g->pack_v < g->batt_takeoff_min_v) return GR_BATT_LOW;    /* the landing threshold is about 27 V (BMS trip kills the ESC logic in 3.2 ms): do not start without the energy for a flight */
      if (g->tilt_deg > g->tilt_max_deg) return GR_TILT;
      if (g->sensors_hw_bad) return GR_SENSORS;                      /* stage 7 (D9): the sensor board reports the flow sensor or the ranger missing: take-off would end in RANGE_LOSS after 10 s of climb (P3) */
      if (!g->locks_ok_for_target) return GR_LOCK;
      if (!(g->esc_stopped[0] || g->esc_at_deploy_speed[0]) || !(g->esc_stopped[1] || g->esc_at_deploy_speed[1])) return GR_NOT_STOPPED;   /* stopped, or at the 200 rpm the deploy sequence leaves them at (the controller starts there) */
      return GR_OK;
    case E_CMD_STOW:
      if (s == S_PROP_READY && (!(g->esc_stopped[0] || g->esc_at_deploy_speed[0]) || !(g->esc_stopped[1] || g->esc_at_deploy_speed[1]))) return GR_NOT_STOPPED;
      if (!g->ring_link[0] || !g->ring_link[1]) return GR_LINK;
      return GR_OK;
    case E_ACK_FAULT: return g->fault_latched ? GR_FAULT_LATCHED : GR_OK;
    default: return GR_OK;
  }
}

void fsm_init(fsm_t *f) { f->state = S_BOOT; f->entered_ms = 0; f->n_trans = f->n_ign = f->n_rej = 0; f->last_ev = E_COUNT; f->last_guard = GR_OK; }
fsm_state fsm_feed(fsm_t *f, fsm_event e, const fsm_guard_in *g, uint32_t now_ms) {
  const uint8_t nx = fsm_next(f->state, e); f->last_ev = e; f->last_guard = GR_OK;
  if (nx == X_IGN) { f->n_ign++; return f->state; }
  if (nx == X_REJ) { f->n_rej++; f->last_guard = GR_STATE; return f->state; }
  if (e == E_CMD_ARM || e == E_CMD_PROP || e == E_CMD_LEGS || e == E_CMD_TAKEOFF || e == E_CMD_STOW || e == E_ACK_FAULT) {
    const uint8_t gr = fsm_guard(g, f->state, e);
    if (gr != GR_OK) { f->n_rej++; f->last_guard = gr; return f->state; }
  }
  f->state = (fsm_state)nx; f->entered_ms = now_ms; f->n_trans++;
  return f->state;
}

/* table self-check: every fault row has exactly S_COUNT state characters from the set N L H K.  Returns the number of defects (0 = good). */
int fsm_check_tables(void) {
  int bad = 0;
  for (unsigned f = 0; f < F_COUNT; ++f) {
    unsigned n = 0;
    for (const char *p = FM[f]; *p; ++p) { if (*p == ' ') continue; if (*p != 'N' && *p != 'L' && *p != 'H' && *p != 'K') bad++; n++; }
    if (n != S_COUNT) bad++;
  }
  for (unsigned r = 0; r < FSM_ESC_LOSS_COUNT; ++r) {
    unsigned n = 0;
    for (const char *p = ESC_LOSS_ROW[r]; *p; ++p) { if (*p == ' ') continue; if (*p != 'N' && *p != 'L' && *p != 'H' && *p != 'K') bad++; n++; }
    if (n != S_COUNT) bad++;
  }
  if (!strcmp_eq(ESC_LOSS_ROW[0], FM[F_ESC_LINK])) bad++;                  /* the default policy row must equal the ESC_LINK row of the matrix */
  return bad;
}
