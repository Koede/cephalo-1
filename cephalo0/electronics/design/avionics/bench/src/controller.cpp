#include "controller.hpp"
#include <math.h>

namespace cephalo {

namespace {
constexpr float G = 9.81f, M_SLIDE = 0.44f, D_MAX = 0.030f;
constexpr float OM_A0 = 165.63f, OM_B0 = 188.91f, OM_MAX = 215.0f, OM_MIN = 0.0f;
constexpr float MIX_A_YAW = -10.590f, MIX_B_YAW = 17.8004f;
constexpr float OBS_L0 = 11.3399f, OBS_L1 = 18.2824f, OBS_L2 = -22.5466f;
constexpr float KD = 0.109f;
constexpr float KP_POS = 0.822f, V_POS_MAX = 0.4f, KV = 0.763f, KIV = 0.219f;
constexpr float TILT_MAX = 0.10471975511965978f, IV_MAX = 0.05235987755982989f;
constexpr float KTH = 0.931f, KITH = 0.198f, TILT_INT_FAST = 1.2f, KQ = 0.153f, INT_TH_MAX = 0.06f;
constexpr float KZ = 1.8f, KVZ = 2.6f, KIZ = 1.2f, AZ_MAX = CEPHALO_AZ_MAX, IZ_MAX = 0.30f * 9.81f, VZ_MAX = 1.0f;
constexpr float KPSI = 2.0f, R_MAX = 1.0f, KR = 0.12f, KIR = 0.25f, NZ_MAX = 0.35f, INT_R_MAX = 0.1f;
constexpr float CAL_T = 1.0f, T_SPOOL = 7.0f, SC_SPOOL = 0.88f, LIFT_RATE = 0.02f, Z_RAMP = 0.25f, LAND_RATE = 0.30f, LIFT_DETECT = 0.03f;
constexpr float NEAR_ENTER = 0.12f, NEAR_EXIT = 0.15f, LAND_TARGET = -0.15f, LAND_CUT_RANGE = 0.08f, LAND_CUT_TIME = 0.15f, Z_MIN_CMD = 0.20f;
constexpr float OBS_Z_L0 = 6.0f, OBS_Z_L1 = 9.0f;
constexpr int CAL_TICKS = 500, SPOOL_END_TICKS = 4000;   // CAL_T / 0.002 and (CAL_T + T_SPOOL) / 0.002

inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
}  // namespace

void ctrl_init(CtrlState& s) {
  s = CtrlState{};
  s.mode = MODE_SPOOL;
  s.v_init = 1;
}

void ctrl_update(CtrlState& s, const CtrlIn& in, CtrlOut& out, float dt) {
  const float p = in.gyro[0], q = in.gyro[1], r = in.gyro[2];
  const float accel_z = in.accel[2];
  // 0. calibration on the floor
  if (s.mode == MODE_SPOOL && s.mode_ticks < CAL_TICKS) {
    s.cal_n += 1;
    s.cal_g[0] += p; s.cal_g[1] += q; s.cal_g[2] += r;
    s.cal_a[0] += in.accel[0]; s.cal_a[1] += in.accel[1];
    if (s.mode_ticks + 1 >= CAL_TICKS) {
      const float n = static_cast<float>(s.cal_n);
      s.b[0] = s.cal_g[1] / n; s.b[1] = -s.cal_g[0] / n; s.gyro_bias_r = s.cal_g[2] / n;
      s.th[0] = -s.cal_a[0] / n / G; s.th[1] = -(s.cal_a[1] / n) / G;
    }
  }
  // 0b. near-floor flag
  if (in.rng_valid) {
    if (in.rng < NEAR_ENTER) s.near_flag = 1;
    else if (in.rng > NEAR_EXIT) s.near_flag = 0;
  }
  const bool flying = (s.mode == MODE_FLY || s.mode == MODE_LAND) && s.near_flag == 0;
  // 1. observer
  const float rates[2] = {q, -p};
  if (!flying) s.v_init = 1;
  for (int i = 0; i < 2; ++i) {
    float e = 0.0f;
    if (in.flow_valid && flying) {
      if (s.v_init) s.v[i] = in.flow[i];
      else e = in.flow[i] - s.v[i];
    }
    const float th_dot = rates[i] - s.b[i] + OBS_L0 * e;
    const float v_dot = G * s.th[i] - KD * s.v[i] + OBS_L1 * e;
    const float b_dot = OBS_L2 * e;
    s.th[i] += th_dot * dt; s.v[i] += v_dot * dt; s.b[i] += b_dot * dt;
    s.th[i] = clampf(s.th[i], -0.5f, 0.5f);
    if (!flying) { s.v[i] = 0.0f; s.pos[i] = 0.0f; }
    else s.pos[i] += s.v[i] * dt;
  }
  if (flying && in.flow_valid) s.v_init = 0;
  // 2. horizontal loops
  float d_out[2] = {0.0f, 0.0f};
  for (int i = 0; i < 2; ++i) {
    float th_cmd;
    if (flying) {
      const float v_cmd = clampf(KP_POS * (in.cmd_pos[i] - s.pos[i]), -V_POS_MAX, V_POS_MAX);
      const float ev = v_cmd - s.v[i];
      s.iv[i] = clampf(s.iv[i] + KIV * ev * dt / G, -IV_MAX, IV_MAX);
      th_cmd = clampf(KV * ev / G + s.iv[i], -TILT_MAX, TILT_MAX);
    } else {
      th_cmd = 0.0f; s.iv[i] = 0.0f;
    }
    const float eth = th_cmd - s.th[i];
    const float n_cmd = KTH * eth + s.ith[i] - KQ * rates[i];
    const float d = n_cmd / (M_SLIDE * G);
    float d_sat = clampf(d, -D_MAX, D_MAX);
    if (d == d_sat || (d - d_sat) * eth < 0.0f) {
      const float ki = !flying ? TILT_INT_FAST : KITH;
      s.ith[i] = clampf(s.ith[i] + ki * eth * dt, -INT_TH_MAX, INT_TH_MAX);
    } else {
      s.sat_flag = 1;
    }
    if (s.mode == MODE_LANDED) { d_sat = 0.0f; s.ith[i] = 0.0f; }
    d_out[i] = d_sat;
  }
  // 3. height
  const float e = in.rng_valid ? (in.rng - s.z) : 0.0f;
  const float az = accel_z * 1.0f - G;
  s.z += (s.vz + OBS_Z_L0 * e) * dt;
  s.vz += (az + OBS_Z_L1 * e) * dt;
  s.mode_ticks += 1;
  s.t_mode = static_cast<float>(s.mode_ticks) * dt;
  float sc = 0.0f, a_cmd = 0.0f;
  if (s.mode == MODE_SPOOL) {
    sc = SC_SPOOL * clampf((s.t_mode - CAL_T) / T_SPOOL, 0.0f, 1.0f);
    if (s.mode_ticks >= SPOOL_END_TICKS) { s.mode = MODE_LIFT; s.t_mode = 0.0f; s.mode_ticks = 0; s.sc = SC_SPOOL; }
    a_cmd = 0.0f;
  } else if (s.mode == MODE_LIFT) {
    s.sc += LIFT_RATE * dt;
    sc = s.sc;
    a_cmd = 0.0f;
    if (in.rng_valid && in.rng > LIFT_DETECT) {
      s.mode = MODE_FLY; s.t_mode = 0.0f; s.mode_ticks = 0;
      s.iz = clampf(G * (sc * sc - 1.0f), -IZ_MAX, IZ_MAX); s.z_cmd = in.rng; s.z = in.rng; s.vz = 0.0f;
    }
  } else {
    if (in.cmd_land && s.mode == MODE_FLY) { s.mode = MODE_LAND; s.t_mode = 0.0f; s.mode_ticks = 0; }
    const float cz = in.cmd_z > Z_MIN_CMD ? in.cmd_z : Z_MIN_CMD;
    const float tgt = s.mode == MODE_FLY ? cz : LAND_TARGET;
    const float rate = s.mode == MODE_FLY ? Z_RAMP : LAND_RATE;
    s.z_cmd += clampf(tgt - s.z_cmd, -rate * dt, rate * dt);
    const float ez = s.z_cmd - s.z;
    const float vz_cmd = clampf(KZ * ez, -VZ_MAX, VZ_MAX);
    s.iz = clampf(s.iz + KIZ * (vz_cmd - s.vz) * dt, -IZ_MAX, IZ_MAX);
    a_cmd = clampf(KVZ * (vz_cmd - s.vz) + s.iz, -AZ_MAX, AZ_MAX);
    const float arg = 1.0f + a_cmd / G;
    sc = sqrtf(arg > 0.25f ? arg : 0.25f);
    if (s.mode == MODE_LAND && in.rng_valid && in.rng < LAND_CUT_RANGE) {
      const float c = s.cut + dt / LAND_CUT_TIME;
      s.cut = c < 1.0f ? c : 1.0f;
      sc *= (1.0f - s.cut);
      if (s.cut >= 1.0f) { s.mode = MODE_LANDED; s.t_mode = 0.0f; s.mode_ticks = 0; }
    }
  }
  if (s.mode == MODE_LANDED) sc = 0.0f;
  // 4. yaw
  s.psi += (r - s.gyro_bias_r) * dt;
  const float r_cmd = clampf(KPSI * (in.cmd_psi - s.psi), -R_MAX, R_MAX);
  const float er = r_cmd - (r - s.gyro_bias_r);
  s.ir = clampf(s.ir + KIR * er * dt, -INT_R_MAX, INT_R_MAX);
  float n_z = clampf(KR * er + s.ir, -NZ_MAX, NZ_MAX);
  if (s.mode == MODE_LANDED) { n_z = 0.0f; s.ir = 0.0f; }
  // 5. mixer
  const float dA = MIX_A_YAW * n_z, dB = MIX_B_YAW * n_z;
  out.omega_A = clampf(OM_A0 * sc + dA, OM_MIN, OM_MAX);
  out.omega_B = clampf(OM_B0 * sc + dB, OM_MIN, OM_MAX);
  out.slider_x = d_out[0]; out.slider_y = d_out[1];
  out.diag[0] = s.th[0]; out.diag[1] = s.th[1]; out.diag[2] = s.v[0]; out.diag[3] = s.v[1];
  out.diag[4] = s.z; out.diag[5] = s.vz; out.diag[6] = a_cmd; out.diag[7] = n_z;
}

}  // namespace cephalo
