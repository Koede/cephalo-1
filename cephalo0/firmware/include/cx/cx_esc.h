/* ESC firmware (STM32G431CB class, Cortex-M4F): 10 kHz or 20 kHz FOC current loop with Id = 0, speed loop at 2 kHz, CAN FD command and telemetry at 500 Hz,
   TIM1 break and FAULT_N handling, bus voltage limits, brake and coast, park creep, NTC derate.  See cephalo0-firmware.md for the state table. */
#pragma once
#include "cx_hal.h"
#include "cx_sched.h"
#include "cx_canproto.h"

typedef struct {
  float r, l, ke_mech, pole_pairs;                 /* motor: R 0.0425, L 60 uH, Ke 0.0525 V s/rad, 14 pole pairs [repo body_spec.json motor, assumed R and L] */
  float i_bw_hz;                                   /* current loop bandwidth 500 Hz = fs/20 at 10 kHz [calc]; the first try of 1.5 kHz overshot 90 percent in the simulated motor (1.5 sample delay) and was rejected. gains: kp = L w, ki = R w */
  float inertia, speed_bw_hz;                      /* rotor inertia for the speed loop gains (A 0.0278, B 0.0243 kg m2 [repo body_spec rotors]) */
  float i_max, i_break_sw;                         /* A: current limit 45, software trip 55 [repo hw_interface_power firmware_limits_used_in_sim, assumed trip] */
  float tq_pos_max, tq_neg_max;                    /* N m: +3.6 and -3.0 [repo controller_spec.md section 1, assumed] */
  float m_max;                                     /* modulation limit 0.96 [repo] */
  float vbus_start_min, vbus_run_min, vbus_derate_hi, vbus_derate_lo, vbus_brake_stop, vbus_coast, vbus_release, vbus_max_trip;
  float t_fet_derate, t_fet_fault, t_wind_warn, t_wind_abort, t_wind_fault;
  float ntc_beta;
  uint32_t enc_offset_counts;                      /* electrical angle of the d axis in encoder counts (set by the bench alignment, [assumed] 0) */
  float park_cut_deg, park_torque, park_offset_deg;
  float omega_slew, brake_decel;                   /* rad/s^2 */
  float loop_hz;                                   /* 10000 or 20000 */
  bool fast_in_isr;                                /* target: esc_task_fast is called from the injected-ADC interrupt (main_esc.c), so the cooperative table skips it; false on the host */
  uint32_t cmd_timeout_us;                         /* 20 ms [repo hw_interface.json esc_can_frames watchdog] */
  uint8_t node;
  bool winding_ntc;                                /* D1: a winding NTC is wired to the ADC channel CX_ADC_ESC_NTC_WINDING.  true (default since stage 7, D13: PB14 assigned); false: the channel is never read and the winding temperature is reported as unknown (25 C, no derate, no abort).  hw_interface.json has no pin for it: see hw_interface_changes.json */
} esc_cfg;

typedef struct {
  hal_t hal;                                       /* first member: the host API casts the instance pointer to hal_t* */
  esc_cfg cfg; cx_task tasks[5];
  /* derived gains */
  float kp_i, ki_i, kp_w, ki_w, lambda_e, kt, dt_i, dt_w;
  /* current loop */
  float int_d, int_q, id, iq, vd, vq, ia, ib, ic, vbus, id_ref, iq_ref, ibus;
  /* speed loop and estimator */
  float omega, omega_f, omega_ref_cmd, omega_ref, int_w, tq_cmd, tq_limit_cmd;
  int32_t e_count, e_count_prev_speed; uint16_t angle_prev; bool angle_valid; float omega_e;
  int32_t idx_count; bool idx_valid; uint32_t idx_events;
  /* state */
  uint8_t state, fault_bits, last_fault_bits; bool armed, brk_seen, need_new_arm, stop_latched;
  esc_cmd cmd; uint32_t last_cmd_us, release_us; bool cmd_fresh, have_cmd; uint8_t seq_echo;
  uint32_t fault_clear_us, state_us, park_cut_us; int park_dir;
  /* slow measurements */
  float t_fet, t_wind, v12, derate; uint16_t angle14;
  uint32_t n_fast, n_comm_rx, n_telem_tx, n_cmd_bad, n_cmd_ok; uint32_t max_fast_jitter_us;
} esc_t;

void esc_default_cfg(esc_cfg *c, bool rotor_b);
void esc_init(esc_t *e, const esc_cfg *c);
void esc_step(esc_t *e, uint32_t dt_us);           /* host: advance time and run due tasks (deterministic) */
void esc_task_fast(void *e);                       /* current loop, from the PWM-synchronous ADC interrupt on the target */
void esc_task_speed(void *e);
void esc_task_comm(void *e);
void esc_task_telem(void *e);
void esc_task_slow(void *e);
