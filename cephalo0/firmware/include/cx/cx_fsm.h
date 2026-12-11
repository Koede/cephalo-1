/* Mode-transition state machine and fault action matrix of the flight MCU.  Pure logic: no HAL, no time.  Both tables are data, and tests/test_fsm.c walks every cell.
   Every (state, event) cell is one of: a target state, X_IGN (defined: ignored, logged) or X_REJ (defined: refused, a reason is logged).  There is no undefined cell. */
#pragma once
#include "cx_types.h"
typedef enum { S_BOOT = 0, S_DISARMED, S_BALL, S_DEPLOY_PROP, S_PROP_READY, S_PROP_SPOOL, S_PROP_FLY, S_PROP_LAND, S_SPINDOWN, S_PARK, S_STOW_PROP, S_DEPLOY_LEGS, S_LEGS, S_STOW_LEGS, S_HOLD_FAULT, S_KILLED, S_COUNT } fsm_state;
typedef enum { E_CMD_ARM = 0, E_CMD_DISARM, E_CMD_PROP, E_CMD_TAKEOFF, E_CMD_LAND, E_CMD_STOW, E_CMD_LEGS, E_CMD_KILL,
               E_SELFTEST_OK, E_SELFTEST_FAIL, E_STEP_DONE, E_SPOOL_READY, E_TOUCHDOWN, E_SPUN_DOWN, E_PARKED, E_STOWED,
               E_FAULT_LAND, E_FAULT_HOLD, E_FAULT_KILL, E_ACK_FAULT, E_COUNT } fsm_event;
#define X_IGN 0xFEu
#define X_REJ 0xFFu
typedef enum { F_BATT_WARN = 0, F_BATT_CRIT, F_BMS_ALERT, F_ESC_LINK, F_ESC_FAULT, F_ESC_WINDING, F_IMU_FAIL, F_TILT, F_RING_LINK, F_LOCK_MISMATCH, F_RADIO_LOSS, F_COMPUTE_LOSS,
               F_FC_TEMP, F_SERVO_FAULT, F_RANGE_LOSS, F_FLOW_LOSS, F_BARO_FAIL, F_KILL_LINE, F_WDG_RESET, F_COUNT } fsm_fault;
typedef enum { ACT_NONE = 0, ACT_LAND, ACT_HOLD, ACT_KILL } fsm_action;
/* guard reasons (what blocked a command) */
enum { GR_OK = 0, GR_NOT_SELFTEST, GR_BATT_LOW, GR_TILT, GR_LINK, GR_LOCK, GR_FAULT_LATCHED, GR_ARMSW, GR_NOT_STOPPED, GR_STATE, GR_TOO_HIGH_SPEED, GR_SENSORS };

uint8_t fsm_next(fsm_state s, fsm_event e);                       /* the transition table: a state, X_IGN or X_REJ */
fsm_action fsm_fault_action(fsm_fault f, fsm_state s);            /* the fault matrix */
/* D4: what the machine does when the ESC link is lost.  The ESC_LINK row of the fault matrix is a table entry chosen by policy row (cx_cfg.esc_loss_row):
   0 FSM_ESC_LOSS_KILL (default): in the air and in landing a lost ESC link cuts the motor power.  1 FSM_ESC_LOSS_LAND: the machine lands on the commands it can still send.
   Which one is right depends on how the ESC behaves with no commands (its own 20 ms watchdog coasts the rotor, so LAND may be a fall): a question for the physics engineer, see API_CHANGES.md.  An unknown row selects KILL. */
enum { FSM_ESC_LOSS_KILL = 0, FSM_ESC_LOSS_LAND = 1, FSM_ESC_LOSS_COUNT = 2 };
void fsm_set_esc_loss_policy(uint8_t row);
uint8_t fsm_esc_loss_policy(void);
fsm_event fsm_action_event(fsm_action a);                         /* ACT_NONE has no event: returns E_COUNT */
const char *fsm_state_name(fsm_state s);
const char *fsm_event_name(fsm_event e);
const char *fsm_fault_name(fsm_fault f);
bool fsm_is_air(fsm_state s);                                     /* rotors loaded and the body off the ground: PROP_SPOOL, PROP_FLY, PROP_LAND */
bool fsm_motors_allowed(fsm_state s);                             /* MOTOR_EN may be high */

/* guard inputs, evaluated by the caller each tick */
/* esc_at_deploy_speed: the rotor turns at the speed that the deploy sequence left it at (200 rpm, inside the rpm window of the table).  TAKEOFF and STOW accept stopped OR at deploy speed (firmware 0.2). */
typedef struct {
  bool sensors_hw_bad; bool selftest_ok, armsw_ok, estop_ok; float pack_v, tilt_deg; bool esc_link[2], ring_link[2]; bool esc_stopped[2]; bool esc_at_deploy_speed[2]; bool locks_ok_for_target; bool fault_latched;
  float batt_takeoff_min_v, batt_deploy_min_v, tilt_max_deg; uint8_t seq_target;      /* seq_target: 1 stowed, 2 prop, 3 legs: the lock pattern the guard checked */
} fsm_guard_in;
uint8_t fsm_guard(const fsm_guard_in *g, fsm_state s, fsm_event e);   /* GR_OK, or the reason the command is refused */

typedef struct { fsm_state state; uint32_t entered_ms; uint32_t n_trans, n_ign, n_rej; fsm_event last_ev; uint8_t last_guard; } fsm_t;
void fsm_init(fsm_t *f);
/* feeds one event.  Returns the new state.  now_ms is for the log only. */
fsm_state fsm_feed(fsm_t *f, fsm_event e, const fsm_guard_in *g, uint32_t now_ms);
int fsm_check_tables(void);                                       /* 0 when every fault row has exactly S_COUNT valid characters */
