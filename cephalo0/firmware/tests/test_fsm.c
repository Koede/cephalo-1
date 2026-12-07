#include <string.h>
#include "cx_test.h"
#include "cx/cx_fsm.h"
static fsm_guard_in good(void) {
  fsm_guard_in g; memset(&g, 0, sizeof g); g.selftest_ok = g.armsw_ok = g.estop_ok = true; g.pack_v = 33.0f; g.tilt_deg = 1.0f; g.esc_link[0] = g.esc_link[1] = g.ring_link[0] = g.ring_link[1] = true;
  g.esc_stopped[0] = g.esc_stopped[1] = true; g.locks_ok_for_target = true; g.batt_takeoff_min_v = 30.0f; g.batt_deploy_min_v = 28.0f; g.tilt_max_deg = 10.0f; return g;
}
static void test_total_table(void) {
  /* every cell is defined: a state index, X_IGN or X_REJ; nothing else */
  int cells = 0, trans = 0, ign = 0, rej = 0;
  for (int s = 0; s < S_COUNT; ++s) for (int e = 0; e < E_COUNT; ++e) {
    const uint8_t n = fsm_next((fsm_state)s, (fsm_event)e); cells++;
    CHECK(n < S_COUNT || n == X_IGN || n == X_REJ);
    if (n < S_COUNT) trans++; else if (n == X_IGN) ign++; else rej++;
  }
  cxt_puts("  state table: "); cxt_puti(S_COUNT); cxt_puts(" states x "); cxt_puti(E_COUNT); cxt_puts(" events = "); cxt_puti(cells); cxt_puts(" cells: "); cxt_puti(trans); cxt_puts(" transitions, "); cxt_puti(ign); cxt_puts(" ignored, "); cxt_puti(rej); cxt_puts(" refused, 0 undefined\n");
  CHECK(cells == S_COUNT * E_COUNT);
  CHECK(fsm_next((fsm_state)99, E_CMD_ARM) == X_REJ && fsm_next(S_BALL, (fsm_event)99) == X_REJ);        /* out-of-range input is refused, not undefined */
  /* names exist for every state, event and fault */
  for (int s = 0; s < S_COUNT; ++s) CHECK(fsm_state_name((fsm_state)s)[0] != '?');
  for (int e = 0; e < E_COUNT; ++e) CHECK(fsm_event_name((fsm_event)e)[0] != '?');
  for (int f = 0; f < F_COUNT; ++f) CHECK(fsm_fault_name((fsm_fault)f)[0] != '?');
}
static void test_graph(void) {
  /* reachability from BOOT, and a path from every state to a safe resting state (DISARMED or KILLED) */
  bool reach[S_COUNT] = {0}; reach[S_BOOT] = true; bool ch = true;
  while (ch) { ch = false; for (int s = 0; s < S_COUNT; ++s) if (reach[s]) for (int e = 0; e < E_COUNT; ++e) { const uint8_t n = fsm_next((fsm_state)s, (fsm_event)e); if (n < S_COUNT && !reach[n]) { reach[n] = true; ch = true; } } }
  for (int s = 0; s < S_COUNT; ++s) { if (!reach[s]) { cxt_puts("  unreachable: "); cxt_puts(fsm_state_name((fsm_state)s)); cxt_puts("\n"); } CHECK(reach[s]); }
  bool safe[S_COUNT] = {0}; safe[S_DISARMED] = safe[S_KILLED] = true; ch = true;
  while (ch) { ch = false; for (int s = 0; s < S_COUNT; ++s) if (!safe[s]) for (int e = 0; e < E_COUNT; ++e) { const uint8_t n = fsm_next((fsm_state)s, (fsm_event)e); if (n < S_COUNT && safe[n]) { safe[s] = true; ch = true; } } }
  for (int s = 0; s < S_COUNT; ++s) CHECK(safe[s]);
  /* KILLED is absorbing: no event leaves it */
  for (int e = 0; e < E_COUNT; ++e) { const uint8_t n = fsm_next(S_KILLED, (fsm_event)e); CHECK(n == X_IGN || n == X_REJ); }
  /* the kill command works from every state */
  for (int s = 0; s < S_COUNT; ++s) if (s != S_KILLED) CHECK(fsm_next((fsm_state)s, E_CMD_KILL) == S_KILLED);
  for (int s = 0; s < S_COUNT; ++s) CHECK(fsm_next((fsm_state)s, E_FAULT_KILL) == S_KILLED || s == S_KILLED);
  /* motors are never allowed in BOOT, DISARMED, HOLD_FAULT, KILLED */
  CHECK(!fsm_motors_allowed(S_BOOT) && !fsm_motors_allowed(S_DISARMED) && !fsm_motors_allowed(S_HOLD_FAULT) && !fsm_motors_allowed(S_KILLED) && fsm_motors_allowed(S_PROP_FLY));
  /* an arming command is refused in every state except DISARMED and (as a repeat) BALL */
  for (int s = 0; s < S_COUNT; ++s) if (s != S_DISARMED) CHECK(fsm_next((fsm_state)s, E_CMD_ARM) == X_IGN || fsm_next((fsm_state)s, E_CMD_ARM) == X_REJ);
  /* the takeoff command only leaves PROP_READY */
  for (int s = 0; s < S_COUNT; ++s) if (s != S_PROP_READY) CHECK(fsm_next((fsm_state)s, E_CMD_TAKEOFF) >= S_COUNT);
}
static void test_fault_matrix(void) {
  int n_none = 0, n_land = 0, n_hold = 0, n_kill = 0, cells = 0;
  for (int f = 0; f < F_COUNT; ++f) for (int s = 0; s < S_COUNT; ++s) {
    const fsm_action a = fsm_fault_action((fsm_fault)f, (fsm_state)s); cells++;
    CHECK(a == ACT_NONE || a == ACT_LAND || a == ACT_HOLD || a == ACT_KILL);
    if (a == ACT_NONE) n_none++; else if (a == ACT_LAND) n_land++; else if (a == ACT_HOLD) n_hold++; else n_kill++;
    if (a == ACT_NONE) continue;
    const fsm_event ev = fsm_action_event(a); CHECK(ev < E_COUNT);
    const uint8_t nx = fsm_next((fsm_state)s, ev);
    /* a fault action ends in a defined result: a transition, or ignore (already in the right place) */
    CHECK(nx < S_COUNT || nx == X_IGN);
    /* while airborne, no fault drops the machine on the ground states: it stays in the landing chain or is killed */
    if (fsm_is_air((fsm_state)s) && nx < S_COUNT) CHECK(nx == S_PROP_LAND || nx == S_SPINDOWN || nx == S_KILLED || nx == s);
    /* an LAND or HOLD fault never ends in a state where motors are allowed from a state where they were not (no fault starts a motor) */
    if (nx < S_COUNT && (a == ACT_LAND || a == ACT_HOLD)) CHECK(!(fsm_motors_allowed((fsm_state)nx) && !fsm_motors_allowed((fsm_state)s)));
  }
  cxt_puts("  fault matrix: "); cxt_puti(F_COUNT); cxt_puts(" faults x "); cxt_puti(S_COUNT); cxt_puts(" states = "); cxt_puti(cells); cxt_puts(" cells: none "); cxt_puti(n_none); cxt_puts(", land "); cxt_puti(n_land); cxt_puts(", hold "); cxt_puti(n_hold); cxt_puts(", kill "); cxt_puti(n_kill); cxt_puts("\n");
  CHECK(cells == F_COUNT * S_COUNT);
  /* the kill line and a watchdog reset kill in every state except the absorbing one */
  for (int s = 0; s < S_KILLED; ++s) { CHECK(fsm_fault_action(F_KILL_LINE, (fsm_state)s) == ACT_KILL); CHECK(fsm_fault_action(F_WDG_RESET, (fsm_state)s) == ACT_KILL); }
  /* critical battery in flight lands, never kills (the pack is still alive) */
  CHECK(fsm_fault_action(F_BATT_CRIT, S_PROP_FLY) == ACT_LAND && fsm_fault_action(F_BATT_CRIT, S_PROP_SPOOL) == ACT_LAND);
  /* every row of the matrix has exactly S_COUNT entries (checked through a decode that fails safe with KILL on a short row) */
  for (int f = 0; f < F_COUNT; ++f) CHECK(fsm_fault_action((fsm_fault)f, (fsm_state)(S_COUNT - 1)) != ACT_KILL || f == F_KILL_LINE || f == F_WDG_RESET || fsm_fault_action((fsm_fault)f, S_KILLED) == ACT_KILL);
  CHECK(fsm_fault_action((fsm_fault)99, S_BALL) == ACT_KILL);
  CHECK(fsm_check_tables() == 0);                                              /* each row has exactly 16 state characters */
  /* D4: the ESC link lost policy.  Default KILL in the air; the LAND row lands instead; an unknown row falls back to KILL; nothing else in the matrix moves. */
  CHECK(fsm_esc_loss_policy() == FSM_ESC_LOSS_KILL);
  CHECK(fsm_fault_action(F_ESC_LINK, S_PROP_SPOOL) == ACT_KILL && fsm_fault_action(F_ESC_LINK, S_PROP_FLY) == ACT_KILL && fsm_fault_action(F_ESC_LINK, S_PROP_LAND) == ACT_KILL);
  fsm_set_esc_loss_policy(FSM_ESC_LOSS_LAND);
  CHECK(fsm_fault_action(F_ESC_LINK, S_PROP_SPOOL) == ACT_LAND && fsm_fault_action(F_ESC_LINK, S_PROP_FLY) == ACT_LAND && fsm_fault_action(F_ESC_LINK, S_PROP_LAND) == ACT_NONE);
  CHECK(fsm_fault_action(F_ESC_LINK, S_PROP_READY) == ACT_HOLD && fsm_fault_action(F_ESC_FAULT, S_PROP_FLY) == ACT_KILL && fsm_check_tables() == 0);
  fsm_set_esc_loss_policy(77); CHECK(fsm_esc_loss_policy() == FSM_ESC_LOSS_KILL && fsm_fault_action(F_ESC_LINK, S_PROP_FLY) == ACT_KILL);
}
static void test_guards_and_walk(void) {
  fsm_t f; fsm_init(&f); fsm_guard_in g = good();
  CHECK(fsm_feed(&f, E_CMD_ARM, &g, 0) == S_BOOT);                       /* refused before self test */
  CHECK(fsm_feed(&f, E_SELFTEST_OK, &g, 1) == S_DISARMED);
  g.selftest_ok = false; CHECK(fsm_feed(&f, E_CMD_ARM, &g, 2) == S_DISARMED && f.last_guard == GR_NOT_SELFTEST); g.selftest_ok = true;
  g.armsw_ok = false; CHECK(fsm_feed(&f, E_CMD_ARM, &g, 2) == S_DISARMED && f.last_guard == GR_ARMSW); g.armsw_ok = true;
  g.pack_v = 20.0f; CHECK(fsm_feed(&f, E_CMD_ARM, &g, 2) == S_DISARMED && f.last_guard == GR_BATT_LOW); g.pack_v = 33.0f;
  g.ring_link[1] = false; CHECK(fsm_feed(&f, E_CMD_ARM, &g, 2) == S_DISARMED && f.last_guard == GR_LINK); g.ring_link[1] = true;
  CHECK(fsm_feed(&f, E_CMD_ARM, &g, 3) == S_BALL);
  g.tilt_deg = 20.0f; CHECK(fsm_feed(&f, E_CMD_PROP, &g, 4) == S_BALL && f.last_guard == GR_TILT); g.tilt_deg = 1.0f;
  g.locks_ok_for_target = false; CHECK(fsm_feed(&f, E_CMD_PROP, &g, 4) == S_BALL && f.last_guard == GR_LOCK); g.locks_ok_for_target = true;
  CHECK(fsm_feed(&f, E_CMD_PROP, &g, 5) == S_DEPLOY_PROP);
  CHECK(fsm_feed(&f, E_STEP_DONE, &g, 6) == S_PROP_READY);
  g.pack_v = 29.0f; CHECK(fsm_feed(&f, E_CMD_TAKEOFF, &g, 7) == S_PROP_READY && f.last_guard == GR_BATT_LOW);   /* 29 V is enough to deploy (28) and not enough to take off (30) */
  g.pack_v = 33.0f; g.esc_stopped[0] = false; CHECK(fsm_feed(&f, E_CMD_TAKEOFF, &g, 7) == S_PROP_READY && f.last_guard == GR_NOT_STOPPED); g.esc_stopped[0] = true;
  g.sensors_hw_bad = true; CHECK(fsm_feed(&f, E_CMD_TAKEOFF, &g, 7) == S_PROP_READY && f.last_guard == GR_SENSORS); g.sensors_hw_bad = false;      /* stage 7 (D9): the sensor board says its flow sensor or ranger is missing: no take-off */
  {                                                                      /* firmware 0.2: the deploy sequence leaves the rotors at 200 rpm; take-off and stow accept 'stopped OR at deploy speed' */
    fsm_t f2 = f; fsm_guard_in g2 = g; g2.esc_stopped[0] = g2.esc_stopped[1] = false;
    CHECK(fsm_feed(&f2, E_CMD_TAKEOFF, &g2, 7) == S_PROP_READY && f2.last_guard == GR_NOT_STOPPED);                       /* turning at some other speed: refused */
    g2.esc_at_deploy_speed[0] = true; CHECK(fsm_feed(&f2, E_CMD_TAKEOFF, &g2, 7) == S_PROP_READY && f2.last_guard == GR_NOT_STOPPED);   /* one rotor is not enough */
    g2.esc_at_deploy_speed[1] = true; CHECK(fsm_feed(&f2, E_CMD_TAKEOFF, &g2, 7) == S_PROP_SPOOL);
    fsm_t f3 = f; g2.esc_at_deploy_speed[0] = false; CHECK(fsm_feed(&f3, E_CMD_STOW, &g2, 7) == S_PROP_READY && f3.last_guard == GR_NOT_STOPPED);
    g2.esc_at_deploy_speed[0] = true; CHECK(fsm_feed(&f3, E_CMD_STOW, &g2, 7) == S_STOW_PROP);
    g2.esc_at_deploy_speed[0] = false; g2.esc_stopped[0] = g2.esc_stopped[1] = true; g2.esc_at_deploy_speed[1] = false; { fsm_t f4 = f; CHECK(fsm_feed(&f4, E_CMD_TAKEOFF, &g2, 7) == S_PROP_SPOOL); }   /* stopped is still accepted */
  }
  CHECK(fsm_feed(&f, E_CMD_TAKEOFF, &g, 8) == S_PROP_SPOOL);
  CHECK(fsm_feed(&f, E_SPOOL_READY, &g, 9) == S_PROP_FLY);
  CHECK(fsm_feed(&f, E_CMD_STOW, &g, 10) == S_PROP_FLY);                  /* a stow in flight is refused */
  CHECK(fsm_feed(&f, E_FAULT_HOLD, &g, 11) == S_PROP_LAND);               /* a hold fault in the air becomes a landing */
  CHECK(fsm_feed(&f, E_TOUCHDOWN, &g, 12) == S_SPINDOWN);
  CHECK(fsm_feed(&f, E_SPUN_DOWN, &g, 13) == S_PARK);
  CHECK(fsm_feed(&f, E_PARKED, &g, 14) == S_PROP_READY);
  CHECK(fsm_feed(&f, E_CMD_STOW, &g, 15) == S_STOW_PROP);
  CHECK(fsm_feed(&f, E_STOWED, &g, 16) == S_BALL);
  CHECK(fsm_feed(&f, E_CMD_LEGS, &g, 17) == S_DEPLOY_LEGS); CHECK(fsm_feed(&f, E_STEP_DONE, &g, 18) == S_LEGS);
  CHECK(fsm_feed(&f, E_FAULT_HOLD, &g, 19) == S_HOLD_FAULT);
  g.fault_latched = true; CHECK(fsm_feed(&f, E_ACK_FAULT, &g, 20) == S_HOLD_FAULT); g.fault_latched = false;
  CHECK(fsm_feed(&f, E_ACK_FAULT, &g, 21) == S_DISARMED);
  CHECK(fsm_feed(&f, E_CMD_KILL, &g, 22) == S_KILLED); CHECK(fsm_feed(&f, E_CMD_ARM, &g, 23) == S_KILLED);
  cxt_puts("  walk: boot, arm, deploy, takeoff, hold fault in the air, landing, park, stow, legs, fault hold, ack, kill: ok\n");
}
void run_fsm(void) { test_total_table(); test_graph(); test_fault_matrix(); test_guards_and_walk(); }
