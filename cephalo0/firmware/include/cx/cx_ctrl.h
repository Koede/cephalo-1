/* Propeller-mode flight controller: line-by-line C port of cephalo0/flight/controller.py (controller_spec.md).  One call per 2 ms tick.  No allocation, no libm.
   Constants live in ctrl_params so that the v1 test vectors (4.75 kg, az_max 3.0) and the flight values (5.26 kg, az_max 1.8) are two parameter sets of the same code. */
#pragma once
#include "cx_types.h"

enum { CTRL_SPOOL = 0, CTRL_LIFT = 1, CTRL_FLY = 2, CTRL_LAND = 3, CTRL_LANDED = 4 };

typedef struct {
  float g, m_slide, d_max, om_a0, om_b0, om_max, om_min;
  float mix01, mix11;                        /* yaw column of MIX: rotor A and rotor B per N m */
  float obs_l[3], kd, obs_z_l[2];
  float kp_pos, v_pos_max, kv, kiv, tilt_max, iv_max, kth, kith, tilt_int_fast, kq, int_th_max;
  float kz, kvz, kiz, az_max, iz_max, vz_max, kpsi, r_max, kr, kir, nz_max, int_r_max;
  float cal_t, t_spool, sc_spool, lift_rate, lift_detect, z_ramp, land_rate, land_target, z_min_cmd;
  float near_enter, near_exit, land_cut_range, land_cut_time, dt;
} ctrl_params;

typedef struct {
  float th[2], v[2], b[2], pos[2], iv[2], ith[2], d_cmd[2];
  float z, vz, iz, psi, ir, gyro_bias_r;
  float flow[2], rng; bool flow_new, rng_new;
  int mode; float t, spool, z_cmd, t_mode;
  int sat_flag; float sc, cut; int near_flag, v_init;
  int cal_n; float cal_g[3], cal_a[2];
  uint32_t n_mode;                       /* ticks since the last mode change (exact time base, see cx_ctrl.c) */
} ctrl_state;

typedef struct {
  float gyro[3], flow[2]; bool flow_valid; float rng; bool rng_valid; float accel[3];
  float cmd_pos[2], cmd_z, cmd_psi; bool cmd_land;
} ctrl_in;
typedef struct { float om_a, om_b, d_x, d_y; float diag[8]; } ctrl_out;     /* diag: th0, th1, v0, v1, z, vz, a_cmd, n_z */

void ctrl_params_v1(ctrl_params *p);        /* exactly the constants of controller.py: reproduces test_vectors.json version 1 */
void ctrl_params_flight(ctrl_params *p);    /* body2 closed-loop hover speeds, az_max 1.8; other constants carried over from v1 until the v2 vectors exist [assumed] */
void ctrl_init(ctrl_state *s);
void ctrl_update(const ctrl_params *p, ctrl_state *s, const ctrl_in *in, ctrl_out *out);
