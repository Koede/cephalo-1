/* Rotor MCU firmware (STM32G071KB class, Cortex-M0+): RS-485 ring slave, two Feetech servo buses (6 servos), the servo current budget (firmware 0.2: it replaces the one-big-servo-at-a-time
   rule of 0.1; the rule is the budget 4200 mA), 12 V eFuse control with VIN load shedding, six lock inputs.  Integer arithmetic only (no FPU on the M0+).  See cephalo0-firmware.md. */
#pragma once
#include "cx_hal.h"
#include "cx_sched.h"
#include "cx_ring.h"
#include "cx_feetech.h"

#define ROTOR_NSERVO 6
#define ROTOR_NLOCK 6
/* Servo current budget of one rotor board: mA of servo current at 12 V, summed over the servos that move at the same time, each at its STALL current (worst case).  A single servo is always allowed.
   Derivation [calc from cephalo0-power.md]: ring rating 2 A [assumed there], 3 V+ rings, margin 20 percent [assumed] -> 4.8 A ring side; a stalled STS3250 (4.2 A) draws 1.83 A at 29.6 V [sim], so
   4.8 A / 0.436 = 11.0 A of servo current.  Must equal SQ_BUDGET_MA of the sequence tables (tests/test_seq.c checks it). */
#define ROTOR_BUDGET_MA 11000
enum { EF_12A = 1, EF_12B = 2, EF_6A = 4, EF_6B = 8, EF_12V_MASK = 3 };
enum { ROTOR_FL_SHED = 1, ROTOR_FL_MOVING = 2, ROTOR_FL_HEAVY_BUSY = 2 /* old name */, ROTOR_FL_RING_LOSS = 4, ROTOR_FL_BUSA_ERR = 8, ROTOR_FL_BUSB_ERR = 16, ROTOR_FL_REBOOT = 32 };

typedef struct { uint8_t bus, id; uint8_t model; uint8_t efuse; } rotor_servo_cfg;      /* ft_model_t in model, efuse bit that powers it */
typedef struct {
  rotor_servo_cfg servo[ROTOR_NSERVO];
  uint8_t addr;                                     /* ring address 33 or 34 */
  uint16_t vin_shed_x10mV, vin_resume_x10mV;        /* shed below, resume above (x 10 mV).  [assumed] 20 V / 22 V */
  uint32_t resume_hold_us, stagger_us;              /* VIN must stay above the resume level this long; one fuse re-enabled per stagger step */
  uint32_t ring_hold_us, ring_loss_us;              /* no ring frame: hold (warn flag) after this, drop the 12 V fuses after ring_loss_us.  [assumed] 0.5 s and 2 s */
  uint32_t efuse_fault_us;                          /* fault input must stay low this long before the fuse is latched off */
  uint32_t big_move_min_us, big_move_max_us;        /* the time a move holds its share of the budget: at least / at most (the move time from distance and speed lies between) */
  uint32_t budget_mA;                               /* servo current budget, default ROTOR_BUDGET_MA */
  bool commissioning;                               /* allow RELAY write instructions */
  bool flt_active_low, en_active_high, lock_active_high;
  uint16_t vin_mV_per_lsb_x1000;                    /* divider 100k/10k on 3.3 V / 4096 = 8.862 mV per code [assumed same as the ESC board] */
} rotor_cfg;

typedef struct {
  hal_t hal;                                        /* first member */
  rotor_cfg cfg; cx_task tasks[4];
  ring_slave ring; ft_bus bus[2];
  /* servos */
  ft_state st[ROTOR_NSERVO]; bool st_valid[ROTOR_NSERVO]; uint16_t goal[ROTOR_NSERVO], cmd_speed[ROTOR_NSERVO], torque_limit[ROTOR_NSERVO], torque_written[ROTOR_NSERVO]; uint8_t pend[ROTOR_NSERVO], cmd_acc[ROTOR_NSERVO]; bool torque_on[ROTOR_NSERVO];
  uint8_t bus_poll_next[2]; int8_t bus_cur[2];  uint8_t bus_cur_kind[2];
  /* current budget: the servos that move now hold their stall current until they arrive (or the time of the move is up) */
  uint16_t move_mA[ROTOR_NSERVO]; uint32_t move_since_us[ROTOR_NSERVO], move_until_us[ROTOR_NSERVO]; uint8_t move_mask; uint16_t move_mA_sum, move_mA_peak; uint32_t move_denied, move_grants;
  /* power */
  uint8_t ef_req, ef_eff, ef_fault; uint32_t ef_flt_since[4]; bool ef_flt_seen[4];
  uint16_t vin_code, vin_min_code; bool shed; uint32_t shed_events, shed_since_us, vin_ok_since_us; bool vin_ok_timing; uint8_t stagger_idx; uint32_t stagger_next_us;
  uint32_t shed_latency_us;                          /* from the first VIN sample below the level to the fuse pin going low (simulation observable) */
  /* locks */
  uint8_t lock_db, lock_cnt[ROTOR_NLOCK];
  uint32_t last_ring_us; uint8_t flags;
  uint32_t n_fast, n_ring, n_servo_tx;
} rotor_t;

void rotor_default_cfg(rotor_cfg *c, bool rotor_b);
void rotor_init(rotor_t *r, const rotor_cfg *c);
void rotor_step(rotor_t *r, uint32_t dt_us);      /* host: advance time and run due tasks.  Target: main loop calls rotor_main_iteration(), the ADC watchdog IRQ calls rotor_vin_irq() */
void rotor_task_ring(void *r);
void rotor_task_fast(void *r);                    /* 10 kHz: VIN, fuse faults */
void rotor_task_slow(void *r);                    /* 1 kHz: lock debounce, servo bus scheduling, token release */
void rotor_task_wd(void *r);                      /* 100 Hz: watchdog, ring-loss policy */
uint8_t rotor_status_block(const rotor_t *r, uint8_t *out);   /* the STATUS payload, returns its length (33 bytes) */
