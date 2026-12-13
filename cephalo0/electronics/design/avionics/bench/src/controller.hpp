// Cephalo-0 propeller-mode controller: C++ port of cephalo0/flight/controller.py (float, no allocation, no libm except sqrtf).
// One call per 2 ms tick.  Follows flight/controller_spec.md section 3 step by step; do not reorder.
#pragma once
#include <stdint.h>

namespace cephalo {

// az_max: the reference has 3.0 m/s2 (so that test_vectors.json passes).  The power-stage study (electronics/design/cephalo0-power.md) says the motors give only 1.8 m/s2 of climb at the
// 2060 rpm limit, so the flight build must define CEPHALO_AZ_MAX 1.8f.  Both are in the hand-off.
#ifndef CEPHALO_AZ_MAX
#define CEPHALO_AZ_MAX 3.0f
#endif

enum Mode : int { MODE_SPOOL = 0, MODE_LIFT = 1, MODE_FLY = 2, MODE_LAND = 3, MODE_LANDED = 4 };

struct CtrlState {
  float th[2], v[2], b[2], pos[2], iv[2], ith[2], d_cmd[2];
  float z, vz, iz, psi, ir, gyro_bias_r;
  float flow[2], rng;
  bool flow_new, rng_new;
  int mode;
  float t, spool, z_cmd, t_mode;
  int sat_flag;
  float sc, cut;
  int near_flag, v_init, cal_n;
  int mode_ticks;            // ticks since the last mode change: all timing thresholds use this integer, because float accumulation of 0.002 misses the 500th tick of the calibration
  float cal_g[3], cal_a[2];
};

struct CtrlIn {
  float gyro[3];       // p q r rad/s, bias not removed
  float flow[2];       // vx vy m/s
  bool flow_valid;
  float rng;           // m
  bool rng_valid;
  float accel[3];      // m/s2
  float cmd_pos[2];    // m
  float cmd_z;         // m
  float cmd_psi;       // rad
  bool cmd_land;
};

struct CtrlOut {
  float omega_A, omega_B;     // rad/s speed set-points
  float slider_x, slider_y;   // m
  float diag[8];              // th_x th_y vx vy z vz a_cmd n_z
};

void ctrl_init(CtrlState& s);
void ctrl_update(CtrlState& s, const CtrlIn& in, CtrlOut& out, float dt = 0.002f);

}  // namespace cephalo
