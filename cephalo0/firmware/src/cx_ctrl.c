#include "cx/cx_ctrl.h"
#include "cx/cx_math.h"
#include <string.h>

const ctrl_gain_row CTRL_GAINS[CTRL_GAINS_COUNT] = {
  { "v2", 0.25f, 0.10f, 0.06f },      /* the stage 5 / controller v2 values [repo physics/archive_stage5/flight2]: kith 0.25 N m/(rad s), kiv 0.1 1/s2, integrator clamp 0.06 N m */
  { "v3", 0.50f, 0.20f, 0.23f },      /* controller v3 as delivered (physics set cmdnom, physics/flight2/controller.py GAINS): clamp 0.23 N m = CG_MAX x M x g */
  { "mid", 0.35f, 0.14f, 0.23f },     /* physics A5.1: 10 of 11 written checks (v3 row 9 of 11, v2 row 9 of 11), the 3 mm CG case passes with 1.8 deg to spare */
};

void ctrl_params_set_masses(ctrl_params *p, float m_total, float m_slide_x, float m_slide_y) {
  p->m_total = m_total; p->m_slide_x = m_slide_x; p->m_slide_y = m_slide_y;
  p->kcg_x = m_slide_x / m_total; p->kcg_y = m_slide_y / m_total;      /* the stage mass over the vehicle mass: CG shift per metre of slide */
}
void ctrl_params_ref(ctrl_params *p) {
  memset(p, 0, sizeof *p);
  p->g = 9.81f; p->cg_max = 0.0045f; p->slide_arm = 0.040f; p->servo_max = 0.86552f;
  /* [repo body2/body_spec.json steering x_slides_mass_g 695.2, y_slides_mass_g 605.7; flight2/identified.json stageX/Y_mass_kg 0.69519 / 0.60569; mass 5.26 kg].
     The reference file rounds the quotients to 0.13217 and 0.11515; the quotient of the masses is used here and tests/test_ctrl.c checks the difference. */
  ctrl_params_set_masses(p, 5.26f, 0.69519f, 0.60569f);
  /* v3 [repo physics/flight2/controller.py, flight_params.json v3, rev 6 CAD blade frames, 16.0 deg]: hover speeds 1744.2 / 2045.4 rpm, clamp 245 rad/s (2340 rpm), yaw column of the inverse Jacobian */
  p->om_a0 = 182.648f; p->om_b0 = 214.191f; p->om_max = 245.0f; p->om_min = 0.0f;
  p->mix01 = -11.0334f; p->mix11 = 18.7356f;
  p->kgyro = 1.0f; p->hz0 = -0.1163f; p->i_a_mast = 0.027752f; p->i_b_mast = 0.024210f; p->kgyro_cmd = 1;
  p->obs_l[0] = 11.3399f; p->obs_l[1] = 18.2824f; p->obs_l[2] = -22.5466f; p->kd = 0.109f; p->obs_z_l[0] = 6.0f; p->obs_z_l[1] = 9.0f;
  p->kp_pos = 0.4f; p->v_pos_max = 0.4f; p->kv = 0.4f; p->kiv = CTRL_GAINS[CTRL_GAINS_INTEG].kiv;
  p->tilt_max = 6.0f * (CX_PI_F / 180.0f); p->iv_max = 3.0f * (CX_PI_F / 180.0f);
  p->kth = 0.8f; p->kith = CTRL_GAINS[CTRL_GAINS_INTEG].kith; p->tilt_int_fast = 1.06f; p->kq = 0.12f; p->int_th_max = CTRL_GAINS[CTRL_GAINS_INTEG].int_th_max;
  p->kz = 1.8f; p->kvz = 2.6f; p->kiz = 1.2f; p->az_max = 3.0f; p->iz_max = 0.30f * 9.81f; p->vz_max = 1.0f;
  p->kpsi = 1.0f; p->r_max = 1.0f; p->kr = 0.05f; p->kir = 0.10f; p->nz_max = 0.50f; p->int_r_max = 0.14f;
  p->cal_t = 1.0f; p->t_spool = 7.0f; p->sc_spool = 0.88f; p->sc_start = 0.12f; p->lift_rate = 0.02f; p->lift_detect = 0.03f; p->z_ramp = 0.25f; p->land_rate = 0.30f;
  p->land_target = -0.15f; p->z_min_cmd = 0.20f; p->near_enter = 0.12f; p->near_exit = 0.15f; p->land_cut_range = 0.08f; p->land_cut_time = 0.15f; p->dt = 0.002f;
  p->trim_rate = 0.0f; p->trim_max = 0.003f;
}
void ctrl_params_set(ctrl_params *p, int row) {
  ctrl_params_ref(p);
  if (row < 0 || row >= CTRL_GAINS_COUNT) row = CTRL_GAINS_MID;
  p->kith = CTRL_GAINS[row].kith; p->kiv = CTRL_GAINS[row].kiv; p->int_th_max = CTRL_GAINS[row].int_th_max;
}
void ctrl_params_flight(ctrl_params *p) { ctrl_params_set(p, CTRL_GAINS_MID); }

static float floorf_i(float x) { const int32_t i = (int32_t)x; return (float)(((float)i > x) ? i - 1 : i); }

/* The in-line average in the spool is taken while the rotors speed up and the body still yaws (S4: up to 0.9 rad/s; the stage 7 hover run measured a mean of 0.49 rad/s).  A gyro zero-rate offset of a
   consumer MEMS part is below 0.05 rad/s (3 deg/s) [assumed, ICM-42688 class: +-0.5 deg/s initial; the plant carries 0.006 / -0.008 / 0.004 rad/s], so a larger average is motion, not bias, and is not used (0).
   With the wrong bias the yaw loop holds r - bias = 0, that is a steady spin of the body at the bias error, and the horizontal loop does not hold.  physics/flight2/controller.py has the same rule. */
#define CTRL_CAL_BIAS_MAX 0.05f
static float bias_ok(float b) { return (b > CTRL_CAL_BIAS_MAX || b < -CTRL_CAL_BIAS_MAX) ? 0.0f : b; }

void ctrl_calibrate(ctrl_state *s, const float gm[3], const float am[3], float g) {
  s->b[0] = gm[1]; s->b[1] = -gm[0]; s->gyro_bias_r = gm[2];
  s->th[0] = -am[0] / g; s->th[1] = -am[1] / g; s->cal_done = 1;
}
float ctrl_tilt_cos(const ctrl_state *s) { return cx_clampf(1.0f - 0.5f * (s->th[0] * s->th[0] + s->th[1] * s->th[1]), 0.5f, 1.0f); }
void ctrl_set_trim(ctrl_state *s, float tx, float ty) { s->trim[0] = tx; s->trim[1] = ty; }
void ctrl_stage_angles(const ctrl_params *p, float cg_x, float cg_y, float *ax, float *ay) {
  const float r2 = 1.41421356f;
  const float sx = (cg_x + cg_y) / (r2 * p->kcg_x), sy = (-cg_x + cg_y) / (r2 * p->kcg_y);      /* slide of stage X and Y, m */
  *ax = cx_clampf(cx_asinf(cx_clampf(sx / p->slide_arm, -0.7f, 0.7f)), -p->servo_max, p->servo_max);
  *ay = cx_clampf(cx_asinf(cx_clampf(sy / p->slide_arm, -0.7f, 0.7f)), -p->servo_max, p->servo_max);
}

void ctrl_init(ctrl_state *s) {
  memset(s, 0, sizeof *s);
  s->mode = CTRL_SPOOL; s->v_init = 1;
}

void ctrl_update(const ctrl_params *p, ctrl_state *s, const ctrl_in *in, ctrl_out *out) {
  const float dt = p->dt, G = p->g;
  /* mode time is a tick count times dt: float32 accumulation of 0.002 drifts by 6e-6 s over 500 ticks and would miss the 1.000 s calibration tick */
  if (s->n_mode == 0 && s->t_mode > 0.0f) s->n_mode = (uint32_t)(s->t_mode / dt + 0.5f);
  const float pr = in->gyro[0], qr = in->gyro[1], rr = in->gyro[2];
  /* 0. floor calibration */
  if (s->mode == CTRL_SPOOL && s->t_mode < p->cal_t && !s->cal_done) {
    s->cal_n++;
    s->cal_g[0] += pr; s->cal_g[1] += qr; s->cal_g[2] += rr;
    s->cal_a[0] += in->accel[0]; s->cal_a[1] += in->accel[1];
    if (s->t_mode + dt >= p->cal_t - 0.25f * dt) {
      const float n = (float)s->cal_n;
      s->b[0] = bias_ok(s->cal_g[1] / n); s->b[1] = bias_ok(-s->cal_g[0] / n); s->gyro_bias_r = bias_ok(s->cal_g[2] / n);   /* stage 7: an in-line average is only a bias if it is a plausible one, see bias_ok */
      s->th[0] = -s->cal_a[0] / n / G; s->th[1] = -(s->cal_a[1] / n) / G;
    }
  }
  /* 0b. near-floor flag with hysteresis */
  if (in->rng_valid) {
    if (in->rng < p->near_enter) s->near_flag = 1;
    else if (in->rng > p->near_exit) s->near_flag = 0;
  }
  const bool flying = (s->mode == CTRL_FLY || s->mode == CTRL_LAND) && s->near_flag == 0;
  /* 1. observer per axis */
  const float rates[2] = {qr, -pr};
  if (!flying) s->v_init = 1;
  for (int i = 0; i < 2; ++i) {
    float e = 0.0f;
    if (in->flow_valid && flying) {
      if (s->v_init) s->v[i] = in->flow[i];
      else e = in->flow[i] - s->v[i];
    }
    const float th_dot = rates[i] - s->b[i] + p->obs_l[0] * e;
    const float v_dot = G * s->th[i] - p->kd * s->v[i] + p->obs_l[1] * e;
    const float b_dot = p->obs_l[2] * e;
    s->th[i] += th_dot * dt; s->v[i] += v_dot * dt; s->b[i] += b_dot * dt;
    s->th[i] = cx_clampf(s->th[i], -0.5f, 0.5f);
    if (!flying) { s->v[i] = 0.0f; s->pos[i] = 0.0f; }
    else s->pos[i] += s->v[i] * dt;
  }
  if (flying && in->flow_valid) s->v_init = 0;
  /* 2. horizontal loops */
  float d_out[2] = {0.0f, 0.0f};
  for (int i = 0; i < 2; ++i) {
    float th_cmd;
    if (flying) {
      const float v_cmd = cx_clampf(p->kp_pos * (in->cmd_pos[i] - s->pos[i]), -p->v_pos_max, p->v_pos_max);
      const float ev = v_cmd - s->v[i];
      s->iv[i] = cx_clampf(s->iv[i] + p->kiv * ev * dt / G, -p->iv_max, p->iv_max);
      th_cmd = cx_clampf(p->kv * ev / G + s->iv[i], -p->tilt_max, p->tilt_max);
    } else { th_cmd = 0.0f; s->iv[i] = 0.0f; }
    const float eth = th_cmd - s->th[i];
    float n_cmd = p->kth * eth + s->ith[i] - p->kq * rates[i];
    if (p->kgyro != 0.0f) {                  /* v3 gyroscopic cross-feed: the net spin momentum Hz of the two rotors couples pitch and roll (physics A1).  Hz from the speeds commanded in the previous tick (kgyro_cmd 1) or hz0 x collective */
      const float hz = p->kgyro_cmd ? (p->i_a_mast * s->om_prev[0] - p->i_b_mast * s->om_prev[1]) : p->hz0 * s->sc_prev;
      n_cmd += p->kgyro * (i == 0 ? hz * (rates[1] - s->b[1]) : -hz * (rates[0] - s->b[0]));
    }
    /* CG shift (m) that gives that gravity moment: the thrust line is fixed to the body, torque = weight x shift.  trim: learned static CG compensation (0 unless enabled) */
    const float d = n_cmd / (p->m_total * G) + s->trim[i];
    const float d_sat = cx_clampf(d, -p->cg_max, p->cg_max);
    if (d == d_sat || (d - d_sat) * eth < 0.0f) {
      const float ki = !flying ? p->tilt_int_fast : p->kith;
      s->ith[i] = cx_clampf(s->ith[i] + ki * eth * dt, -p->int_th_max, p->int_th_max);
    } else s->sat_flag = 1;
    float dsat = d_sat;
    if (s->mode == CTRL_LANDED) { dsat = 0.0f; s->ith[i] = 0.0f; }
    else if (p->trim_rate > 0.0f && s->mode == CTRL_FLY && flying && d == d_sat) {
      /* CG-trim estimator: move the content of the attitude integrator into the static trim at trim_rate (1/s).  The command d does not change in this step
         (trim gains what ith loses), so there is no transient; the trim keeps the learned CG error when the integrator is reset and can be stored for the next flight. */
      const float mv = p->trim_rate * dt * s->ith[i] / (p->m_total * G);
      const float nt = cx_clampf(s->trim[i] + mv, -p->trim_max, p->trim_max);
      s->ith[i] -= (nt - s->trim[i]) * (p->m_total * G); s->trim[i] = nt;
    }
    d_out[i] = dsat;
  }
  /* 3. height */
  float e = in->rng_valid ? (in->rng - s->z) : 0.0f;
  const float az = in->accel[2] * 1.0f - G;
  s->z += (s->vz + p->obs_z_l[0] * e) * dt;
  s->vz += (az + p->obs_z_l[1] * e) * dt;
  s->n_mode++; s->t_mode = (float)s->n_mode * dt;
  float sc = 0.0f, a_cmd = 0.0f;
  if (s->mode == CTRL_SPOOL) {
    sc = p->sc_start + (p->sc_spool - p->sc_start) * cx_clampf((s->t_mode - p->cal_t) / p->t_spool, 0.0f, 1.0f);
    if (s->t_mode >= p->cal_t + p->t_spool - 0.25f * dt) { s->mode = CTRL_LIFT; s->t_mode = 0.0f; s->n_mode = 0; s->sc = p->sc_spool; s->psi = 0.0f; }   /* stage 7 (D7): the heading reference is the heading at the end of the spool-up.  The body yaws by up to 170 deg while the rotors spin up (reaction of the speed ramps, no yaw authority at low speed); a reference taken at the start would be a 170 deg turn at hover start */
    a_cmd = 0.0f;
  } else if (s->mode == CTRL_LIFT) {
    s->sc += p->lift_rate * dt;
    sc = s->sc; a_cmd = 0.0f;
    if (in->rng_valid && in->rng > p->lift_detect) {
      s->mode = CTRL_FLY; s->t_mode = 0.0f; s->n_mode = 0;
      s->iz = cx_clampf(G * (sc * sc - 1.0f), -p->iz_max, p->iz_max); s->z_cmd = in->rng; s->z = in->rng; s->vz = 0.0f;
    }
  } else {
    if (in->cmd_land && s->mode == CTRL_FLY) { s->mode = CTRL_LAND; s->t_mode = 0.0f; s->n_mode = 0; }
    const float tgt = (s->mode == CTRL_FLY) ? cx_maxf(in->cmd_z, p->z_min_cmd) : p->land_target;
    const float rate = (s->mode == CTRL_FLY) ? p->z_ramp : p->land_rate;
    s->z_cmd += cx_clampf(tgt - s->z_cmd, -rate * dt, rate * dt);
    const float ez = s->z_cmd - s->z;
    const float vz_cmd = cx_clampf(p->kz * ez, -p->vz_max, p->vz_max);
    s->iz = cx_clampf(s->iz + p->kiz * (vz_cmd - s->vz) * dt, -p->iz_max, p->iz_max);
    a_cmd = cx_clampf(p->kvz * (vz_cmd - s->vz) + s->iz, -p->az_max, p->az_max);
    sc = cx_sqrtf(cx_maxf(0.25f, 1.0f + a_cmd / G));
    if (s->mode == CTRL_LAND && in->rng_valid && in->rng < p->land_cut_range) {
      s->cut = cx_minf(1.0f, s->cut + dt / p->land_cut_time);
      sc *= (1.0f - s->cut);
      if (s->cut >= 1.0f) { s->mode = CTRL_LANDED; s->t_mode = 0.0f; s->n_mode = 0; }
    }
  }
  if (s->mode == CTRL_LANDED) sc = 0.0f;
  /* 4. yaw */
  s->psi += (rr - s->gyro_bias_r) * dt;
  float e_psi = in->cmd_psi - s->psi;
  e_psi -= CX_TWO_PI_F * floorf_i((e_psi + CX_PI_F) / CX_TWO_PI_F);        /* wrap to [-pi, pi): S7 F3 found the unwrapped error took 7 s to unwind two turns */
  const float r_cmd = cx_clampf(p->kpsi * e_psi, -p->r_max, p->r_max);
  const float er = r_cmd - (rr - s->gyro_bias_r);
  s->ir = cx_clampf(s->ir + p->kir * er * dt, -p->int_r_max, p->int_r_max);
  float n_z = cx_clampf(p->kr * er + s->ir, -p->nz_max, p->nz_max);
  if (s->mode == CTRL_LANDED) { n_z = 0.0f; s->ir = 0.0f; }
  /* 5. mixer */
  const float dA = p->mix01 * n_z, dB = p->mix11 * n_z;
  s->sc_prev = sc;
  out->om_a = cx_clampf(p->om_a0 * sc + dA, p->om_min, p->om_max);
  out->om_b = cx_clampf(p->om_b0 * sc + dB, p->om_min, p->om_max);
  s->om_prev[0] = out->om_a; s->om_prev[1] = out->om_b;
  out->d_x = d_out[0]; out->d_y = d_out[1];
  out->diag[0] = s->th[0]; out->diag[1] = s->th[1]; out->diag[2] = s->v[0]; out->diag[3] = s->v[1];
  out->diag[4] = s->z; out->diag[5] = s->vz; out->diag[6] = a_cmd; out->diag[7] = n_z;
}
