/* Sequence engine of the flight MCU: runs the generated tables (seq_tables_gen.h, from the plant scripts) for deploy-prop, return, stand-up and sit-down.
   It replaces the placeholder arm sequencer of firmware 0.1 (cx_armseq).  Pure logic: no HAL, no heap, no libm.  The caller (cx_flight.c) hands it a snapshot of the inputs each tick
   and carries out the one action it returns (a servo move or a system step).  Rules:
   - steps of one group run together when the current budget of each rotor board allows (SQ_BUDGET_MA, sum of the stall currents), else one after the other in table order;
   - a step ends when its servo has arrived and the wait time is over, then its guard must hold within the timeout of the guard;
   - monitors stay active while a step runs: servo load, servo not driving, servo temperature, rotor input voltage, pack voltage, winding temperature;
   - the first failure stops everything and sets seq_t.fail and seq_t.fail_step: the caller decides what the flight does (see cx_flight.c and API_CHANGES.md). */
#pragma once
#include "cx_types.h"
#include "seq_tables_gen.h"

#define SQ_GROUP_MAX 8
#define SQ_STATUS_LEN 33
typedef enum { SQS_IDLE = 0, SQS_RUN, SQS_DONE, SQS_FAIL, SQS_ABORT } seq_state;
enum { SQE_NONE = 0, SQE_LOCK, SQE_LOAD, SQE_DEAD, SQE_TEMP, SQE_VIN, SQE_VOLT, SQE_WINDING, SQE_RPM, SQE_TIMEOUT, SQE_LINK, SQE_SHED, SQE_PARK, SQE_REFUSED, SQE_NO_STATUS, SQE_ESC, SQE_COUNT };
const char *seq_fail_name(uint8_t code);

typedef struct {
  uint32_t now_us;
  const uint8_t *rstat[2]; bool rvalid[2], rlink[2]; uint32_t rstat_n[2];       /* STATUS blocks (33 bytes) of rotor board A and B, link state, and a counter that changes with each new block */
  float omega[2]; bool esc_ok[2]; uint8_t esc_state[2];                          /* ESC speed (rad/s, signed) and state as of the last telemetry */
  float pack_v, volt_min; float winding_c[2]; bool winding_valid; float winding_max;
} seq_in;

typedef enum { SA_NONE = 0, SA_MOVE, SA_TORQUE, SA_SYS } seq_act_kind;
typedef struct {
  seq_act_kind kind; uint8_t board, bus, id;                                     /* board 0 = rotor A, 1 = rotor B; bus = arm slot on the board (0 or 1); id = servo id 1 winch, 2 crank, 3 selector */
  uint16_t pos, speed, torque; uint8_t acc; bool on;                             /* MOVE: counts, counts/s, permille, ACC register.  TORQUE: on */
  uint8_t sys; int16_t a0, a1, a2, a3, a4;                                       /* SYS op (SQ_SYS_*) and its arguments, as in the table */
} seq_act;

typedef struct {
  const seq_def *def; seq_state state; uint8_t fail; uint16_t fail_step, idx, gend; uint8_t which;
  uint8_t ms[SQ_GROUP_MAX];                                                      /* member state: 0 pending, 1 sent, 2 moving, 3 guard, 4 done */
  uint32_t t0[SQ_GROUP_MAX], t_done[SQ_GROUP_MAX], t_prog[SQ_GROUP_MAX], t_load[SQ_GROUP_MAX], t_arr[SQ_GROUP_MAX]; uint16_t last_pos[SQ_GROUP_MAX], goal[SQ_GROUP_MAX], wgoal[SQ_GROUP_MAX]; uint32_t last_n[SQ_GROUP_MAX];
  uint8_t pend_member[2]; bool pend_valid[2]; uint8_t fol_m[2]; uint16_t fol_v[2]; bool fol_pend[2]; uint8_t busy_retries[SQ_GROUP_MAX]; uint32_t retry_at[SQ_GROUP_MAX];
  uint32_t t_start_us; uint32_t n_steps_done, n_busy, n_groups; uint16_t steps_total;
  uint16_t cur_mA[2];                                                            /* stall current (mA) of the members in flight, per board */
  uint8_t sys_phase; uint32_t t_guard[SQ_GROUP_MAX];
  uint32_t budget_mA; bool serial_only;
} seq_t;

void seq_init(seq_t *q);
bool seq_start(seq_t *q, uint8_t which, uint32_t now_us);                         /* which = SQ_SEQ_*; false for an unknown sequence */
void seq_abort(seq_t *q);                                                          /* stop issuing: the servos hold where they are */
/* the next action to carry out, if any.  idle_mask: bit b set when the ring master of rotor board b can take a command.  Returns true and fills *a, or false. */
bool seq_next(seq_t *q, const seq_in *in, uint8_t idle_mask, seq_act *a);
void seq_sent(seq_t *q, const seq_act *a);                                         /* the action went out on the ring */
void seq_ack(seq_t *q, uint8_t board, uint8_t status, bool link_ok);               /* ring reply (RING_ST_*) to the last action of that board */
void seq_sys_done(seq_t *q);                                                       /* the caller finished a SYS action that has no guard of its own */
void seq_update(seq_t *q, const seq_in *in);                                      /* guards, monitors and arrival, once per tick, before seq_next */
const seq_step *seq_current(const seq_t *q);                                       /* first step of the running group, or the last step when done */
float seq_progress(const seq_t *q);                                                /* 0 to 1 */
/* final servo counts of a sequence: the last position commanded to servo `id` of arm slot `bus` on board `board`, or -1 when the sequence never moves it (used by the co-simulation) */
int seq_final_pos(uint8_t which, uint8_t board, uint8_t bus, uint8_t id);
/* linkage tables */
float seq_swing_for_crank_deg(bool group_b, float crank_rel_deg);                  /* exit-hinge swing (deg) for a crank angle relative to stowed */
float seq_crank_deg_for_swing(bool group_b, float swing_deg);
uint16_t seq_winch_counts_for_swing(bool group_b, float swing_deg, float slack_mm);
uint16_t seq_sel_counts(float deg);                                                /* selector angle to SCS0009 counts with the resolution constant of cx_feetech.h (D3) */
uint8_t seq_fault_action(uint8_t fail_code);                                    /* ACT_* of seq_tables_gen.h for a failure code (table SQ_FAULTS) */
