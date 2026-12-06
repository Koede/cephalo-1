/* Flight MCU firmware (STM32G474VET6 class): sensors, attitude, the propeller-mode controller, the mode state machine with its fault matrix, ESC commands over CAN FD,
   the two ring masters (rotor boards), the arm sequencer, steering, radio, log, config and self-test.  Runs at the real rates of hw_interface.json loop_rates. */
#pragma once
#include "cx_hal.h"
#include "cx_sched.h"
#include "cx_attitude.h"
#include "cx_ctrl.h"
#include "cx_fsm.h"
#include "cx_sensors.h"
#include "cx_seq.h"
#include "cx_canproto.h"
#include "cx_feetech.h"
#include "cx_sys.h"

typedef struct {
  hal_t hal;                                         /* first member */
  cx_cfg cfg; cx_task tasks[8]; cx_log log;
  /* sensors */
  imu_sample imu; att_t att; sens_rx sens; radio_rx radio; uint32_t imu_fail, imu_frozen; float last_gyro0; bool imu_ok;
  float pack_v, pack_a, pack_v_f, vbus_adc; bool bms_ok; uint32_t baro_raw_p, baro_raw_t; bool baro_ok; bool imu_hot;
  /* ESC */
  esc_telem tel[2]; uint32_t tel_us[2]; bool tel_seen[2]; esc_cmd cmd[2]; uint8_t cmd_seq[2]; uint32_t n_cmd_tx, n_tel_rx;
  uint32_t unpark_until_us, spun_down_since_us, parked_since_us; bool parked_seen;
  /* rotor boards */
  ring_master rm[2]; uint8_t rstat[2][40]; bool rstat_valid[2]; uint32_t rstat_us[2]; uint8_t rstat_pending[2]; uint8_t lock_expect[2]; uint32_t lock_bad_since_us[2]; bool lock_bad[2];
  seq_t sq; seq_in sin; uint32_t rstat_n[2]; uint8_t arms_at;   /* arms_at: SQ_AT_STOWED, SQ_AT_PROP or SQ_AT_LEGS: where the arms are believed to be */
  uint8_t sys_mode; float sys_rpm[2], sys_rate; uint32_t sys_us; float sys_omega_cmd[2]; uint8_t sys_stop_level; bool brake_hold; uint32_t brake_hold_us;   /* ESC command of the SYS steps: spool, brake, park */
  uint8_t seq_fail_code; uint16_t seq_fail_step; uint8_t seq_action;                                     /* why the last sequence stopped, and the fault action of the table */
  uint32_t esc_low_since[2]; bool esc_low_logged[2]; uint32_t n_esc_loss; bool poll_due[2];                                                       /* F3 detection: rotor speed below the command */
  bool efuse_cmd_sent[2];
  /* control */
  ctrl_params cp; ctrl_state cs; ctrl_in cin; ctrl_out cout; bool ctrl_active; float th_tilt_deg;
  /* state machine */
  fsm_t fsm; fsm_guard_in gi; uint32_t fault_active, fault_latched_mask; uint16_t selftest_bits; bool selftest_done; uint32_t boot_us, st_last_us;
  uint16_t last_radio_arm, last_radio_mode, last_radio_act, last_radio_kill; bool radio_seen, radio_edge_init;
  float d_cmd[2]; bool wd_level; uint32_t steer_tx; bool park_pin_retracted; uint32_t park_cmd_us; uint8_t park_sense;
  /* power-on calibration at rest (ball mode, ready): mean of 1 s blocks of IMU data, invalidated by any motion; used by ctrl_calibrate when the spool starts */
  float cal_sg[3], cal_sa[3], cal_g[3], cal_a[3]; uint16_t cal_n; bool cal_valid, cal_used; uint32_t n_cal_blocks;
  bool trim_dirty;                                   /* the learned CG trim differs from the stored one: saved when the machine is next disarmed (the flash erase stalls the bus) */
  /* steering: stage angles, goals, and the read-back of both servos */
  ft_bus steer_bus; float stage_ang[2]; uint16_t steer_goal[2], steer_fb[2]; bool steer_fb_ok[2]; uint8_t steer_rd_idx; bool steer_rd_pending;
  uint8_t steer_temp[2]; int16_t steer_load[2]; uint8_t steer_err[2]; uint32_t steer_fb_us[2], steer_err_since_us[2]; bool steer_track_bad[2]; uint32_t n_steer_fb;
  uint32_t n_ctrl, n_att, n_fsm; uint32_t max_ctrl_gap_us, last_ctrl_us;
} flight_t;

enum { SQ_AT_STOWED = 1, SQ_AT_PROP = 2, SQ_AT_LEGS = 3 };
enum { SYS_MODE_IDLE = 0, SYS_MODE_SPOOL = 1, SYS_MODE_BRAKE = 2, SYS_MODE_PARK = 3 };
void flight_init(flight_t *f);
void flight_step(flight_t *f, uint32_t dt_us);
void flight_event(flight_t *f, fsm_event e);        /* operator or harness command */
void flight_task_imu(void *f);       /* 2 kHz */
void flight_task_att(void *f);       /* 1 kHz: attitude, watchdog kick */
void flight_task_ctrl(void *f);      /* 500 Hz: controller, ESC commands */
void flight_task_fsm(void *f);       /* 100 Hz: faults, events */
void flight_task_slow(void *f);      /* 50 Hz: BMS, ring status poll, radio */
void flight_task_steer(void *f);     /* 100 Hz */
uint16_t steer_pos_counts(float d_m); /* slide request (m) to crank counts, limited to the +-30 mm travel (ball mode sticks) */
uint16_t steer_angle_counts(float angle_rad);   /* servo angle (rad) to counts, 2048 = centre */
#define STEER_TRACK_ERR_COUNTS 57               /* read-back error above 5 deg (57 counts) for 0.3 s is flagged: steer_track_bad */
void flight_task_comm(void *f);      /* 4 kHz: CAN receive, ring masters, sensor board and radio parsing */
void flight_selftest(flight_t *f);
#ifdef CX_HOST_BUILD
void flight_test_enter(flight_t *f, fsm_state to);   /* test hook: set the state and run its entry actions, with no guard (host tests only) */
#endif
