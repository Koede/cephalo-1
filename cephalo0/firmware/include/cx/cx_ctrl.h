/* Propeller-mode flight controller v3: line-by-line C port of cephalo0/physics/flight2/controller.py (controller_spec.md, version 3: rev 6 hover speeds, gyroscopic cross-feed, CG-trim estimator), float32, one call per 2 ms tick.
   No allocation, no libm.  Every constant lives in ctrl_params, filled by ctrl_params_set().  The integral gains kith and kiv are rows of a parameter table
   (CTRL_GAINS), because the physics engineer chooses their final values later: both sets are built and both are tested.
   The steering output is a CENTRE OF GRAVITY SHIFT in body axes (m); ctrl_stage_angles() turns it into the two stage servo angles with the real stage geometry
   (slides at 45 and 135 deg, slide = 40 mm sin(angle), CG shift per mm of slide = slide mass / vehicle mass, per axis).  v1 (slider position, 0.44 kg) is gone: see API_CHANGES.md. */
#pragma once
#include "cx_types.h"

enum { CTRL_SPOOL = 0, CTRL_LIFT = 1, CTRL_FLY = 2, CTRL_LAND = 3, CTRL_LANDED = 4 };
enum { CTRL_GAINS_REF = 0, CTRL_GAINS_INTEG = 1, CTRL_GAINS_MID = 2, CTRL_GAINS_COUNT = 3 };      /* rows of CTRL_GAINS: 0 = the v2 values (kept as the old reference), 1 = v3 delivered, 2 = v3 intermediate (stage 7: the flight default) */

typedef struct { const char *name; float kith, kiv, int_th_max; } ctrl_gain_row;
extern const ctrl_gain_row CTRL_GAINS[CTRL_GAINS_COUNT];                      /* 0 "v2": kith 0.25 kiv 0.1 clamp 0.06.  1 "v3": 0.5 / 0.2 / 0.23 (the controller set cmdnom of physics stage 6, the reference file of the v3 vectors).  2 "mid": 0.35 / 0.14 / 0.23 (physics A5.1: 10 of 11 written checks against 9 of 11) */

typedef struct {
  float g, m_total, cg_max;                    /* vehicle mass (kg) and CG shift limit each way (m) */
  float m_slide_x, m_slide_y, slide_arm, servo_max;   /* body2 stage masses (kg), crank arm (m), servo travel each way (rad) */
  float kcg_x, kcg_y;                          /* CG shift per metre of slide = m_slide / m_total (ctrl_params_set derives them) */
  float om_a0, om_b0, om_max, om_min;
  float mix01, mix11;                          /* yaw column of MIX: rotor A and rotor B speed change per N m */
  float obs_l[3], kd, obs_z_l[2];
  float kp_pos, v_pos_max, kv, kiv, tilt_max, iv_max, kth, kith, tilt_int_fast, kq, int_th_max;
  float kz, kvz, kiz, az_max, iz_max, vz_max, kpsi, r_max, kr, kir, nz_max, int_r_max;
  float cal_t, t_spool, sc_spool, sc_start, lift_rate, lift_detect, z_ramp, land_rate, land_target, z_min_cmd;
  float near_enter, near_exit, land_cut_range, land_cut_time, dt;
  float trim_rate, trim_max;                   /* CG-trim estimator (0 = off): see ctrl_update */
  float kgyro, hz0, i_a_mast, i_b_mast;        /* v3 gyroscopic cross-feed: gain (1 = cancel, 0 = off), nominal spin momentum (N m s) for kgyro_cmd = 0, rotor inertias about the mast (kg m2) */
  int kgyro_cmd;                               /* 1: Hz from the rotor speeds commanded in the previous tick (default), 0: hz0 x collective of the previous tick */
} ctrl_params;

typedef struct {
  float th[2], v[2], b[2], pos[2], iv[2], ith[2], d_cmd[2];
  float z, vz, iz, psi, ir, gyro_bias_r;
  float flow[2], rng; bool flow_new, rng_new;
  int mode; float t, spool, z_cmd, t_mode;
  int sat_flag; float sc, cut; int near_flag, v_init;
  int cal_n; float cal_g[3], cal_a[2]; int cal_done;
  uint32_t n_mode;                       /* ticks since the last mode change (exact time base, see cx_ctrl.c) */
  float trim[2];                         /* CG trim estimate (m, body axes), added to the command; 0 unless trim_rate > 0 or loaded by ctrl_set_trim */
  float om_prev[2], sc_prev;             /* v3: rotor speed commands and collective of the previous tick (gyroscopic cross-feed) */
} ctrl_state;

typedef struct {
  float gyro[3], flow[2]; bool flow_valid; float rng; bool rng_valid; float accel[3];
  float cmd_pos[2], cmd_z, cmd_psi; bool cmd_land;
} ctrl_in;
typedef struct { float om_a, om_b, d_x, d_y; float diag[8]; } ctrl_out;     /* d_x, d_y: CG shift command (m, body axes).  diag: th0, th1, v0, v1, z, vz, a_cmd, n_z */

/* Parameter table.  ctrl_params_ref reproduces every constant of flight2/controller.py (and so test_vectors.json) with the reference gain row.
   ctrl_params_set(p, row) = the same with the integral gains of CTRL_GAINS[row].  ctrl_params_flight = row REF (the stage 5 name, kept). */
void ctrl_params_ref(ctrl_params *p);
void ctrl_params_set(ctrl_params *p, int gain_row);
void ctrl_params_flight(ctrl_params *p);
void ctrl_params_set_masses(ctrl_params *p, float m_total, float m_slide_x, float m_slide_y);   /* derives kcg_x, kcg_y = m_slide / m_total */
void ctrl_init(ctrl_state *s);
/* power-on calibration, once, with the mean of about 1 s of IMU samples at rest in ball mode, before the deployment (controller.calibrate) */
void ctrl_calibrate(ctrl_state *s, const float gyro_mean[3], const float accel_mean[3], float g);
void ctrl_update(const ctrl_params *p, ctrl_state *s, const ctrl_in *in, ctrl_out *out);
/* CG shift command (m) -> servo angles (rad) of stage X (axis 45 deg) and stage Y (axis 135 deg), clamped to the servo travel (controller.stage_angles) */
void ctrl_stage_angles(const ctrl_params *p, float cg_x, float cg_y, float *ax, float *ay);
void ctrl_set_trim(ctrl_state *s, float tx, float ty);
/* cos of the tilt of the body axis from the controller's own attitude estimate (observer tilt per axis, second order), clamped to 0.5 .. 1: multiplies the slant range of the sensor board to give the height (stage 7, D6) */
float ctrl_tilt_cos(const ctrl_state *s);
