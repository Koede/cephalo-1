#include "cx/cx_ctrl.h"
#include "cx/cx_math.h"
#include <string.h>

void ctrl_params_v1(ctrl_params *p) {
  memset(p, 0, sizeof *p);
  p->g = 9.81f; p->m_slide = 0.44f; p->d_max = 0.030f; p->om_a0 = 165.63f; p->om_b0 = 188.91f; p->om_max = 215.0f; p->om_min = 0.0f;
  p->mix01 = -10.590f; p->mix11 = 17.8004f;
  p->obs_l[0] = 11.3399f; p->obs_l[1] = 18.2824f; p->obs_l[2] = -22.5466f; p->kd = 0.109f; p->obs_z_l[0] = 6.0f; p->obs_z_l[1] = 9.0f;
  p->kp_pos = 0.822f; p->v_pos_max = 0.4f; p->kv = 0.763f; p->kiv = 0.219f;
  p->tilt_max = 6.0f * (CX_PI_F / 180.0f); p->iv_max = 3.0f * (CX_PI_F / 180.0f);
  p->kth = 0.931f; p->kith = 0.198f; p->tilt_int_fast = 1.2f; p->kq = 0.153f; p->int_th_max = 0.06f;
  p->kz = 1.8f; p->kvz = 2.6f; p->kiz = 1.2f; p->az_max = 3.0f; p->iz_max = 0.30f * 9.81f; p->vz_max = 1.0f;
  p->kpsi = 2.0f; p->r_max = 1.0f; p->kr = 0.12f; p->kir = 0.25f; p->nz_max = 0.35f; p->int_r_max = 0.1f;
  p->cal_t = 1.0f; p->t_spool = 7.0f; p->sc_spool = 0.88f; p->lift_rate = 0.02f; p->lift_detect = 0.03f; p->z_ramp = 0.25f; p->land_rate = 0.30f;
  p->land_target = -0.15f; p->z_min_cmd = 0.20f; p->near_enter = 0.12f; p->near_exit = 0.15f; p->land_cut_range = 0.08f; p->land_cut_time = 0.15f; p->dt = 0.002f;
}
void ctrl_params_flight(ctrl_params *p) {
  ctrl_params_v1(p);
  p->om_a0 = 173.68f; p->om_b0 = 198.97f;       /* [repo body2/body_spec.json rotors.A/B hover_rad_s] */
  p->az_max = 1.8f;                              /* [repo power note: climb limit at the 2060 rpm limit] */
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
  if (s->mode == CTRL_SPOOL && s->t_mode < p->cal_t) {
    s->cal_n++;
    s->cal_g[0] += pr; s->cal_g[1] += qr; s->cal_g[2] += rr;
    s->cal_a[0] += in->accel[0]; s->cal_a[1] += in->accel[1];
    if (s->t_mode + dt >= p->cal_t - 0.25f * dt) {
      const float n = (float)s->cal_n;
      s->b[0] = s->cal_g[1] / n; s->b[1] = -s->cal_g[0] / n; s->gyro_bias_r = s->cal_g[2] / n;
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
    const float n_cmd = p->kth * eth + s->ith[i] - p->kq * rates[i];
    const float d = n_cmd / (p->m_slide * G);
    const float d_sat = cx_clampf(d, -p->d_max, p->d_max);
    if (d == d_sat || (d - d_sat) * eth < 0.0f) {
      const float ki = !flying ? p->tilt_int_fast : p->kith;
      s->ith[i] = cx_clampf(s->ith[i] + ki * eth * dt, -p->int_th_max, p->int_th_max);
    } else s->sat_flag = 1;
    float dsat = d_sat;
    if (s->mode == CTRL_LANDED) { dsat = 0.0f; s->ith[i] = 0.0f; }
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
    sc = p->sc_spool * cx_clampf((s->t_mode - p->cal_t) / p->t_spool, 0.0f, 1.0f);
    if (s->t_mode >= p->cal_t + p->t_spool - 0.25f * dt) { s->mode = CTRL_LIFT; s->t_mode = 0.0f; s->n_mode = 0; s->sc = p->sc_spool; }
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
  const float r_cmd = cx_clampf(p->kpsi * (in->cmd_psi - s->psi), -p->r_max, p->r_max);
  const float er = r_cmd - (rr - s->gyro_bias_r);
  s->ir = cx_clampf(s->ir + p->kir * er * dt, -p->int_r_max, p->int_r_max);
  float n_z = cx_clampf(p->kr * er + s->ir, -p->nz_max, p->nz_max);
  if (s->mode == CTRL_LANDED) { n_z = 0.0f; s->ir = 0.0f; }
  /* 5. mixer */
  const float dA = p->mix01 * n_z, dB = p->mix11 * n_z;
  out->om_a = cx_clampf(p->om_a0 * sc + dA, p->om_min, p->om_max);
  out->om_b = cx_clampf(p->om_b0 * sc + dB, p->om_min, p->om_max);
  out->d_x = d_out[0]; out->d_y = d_out[1];
  out->diag[0] = s->th[0]; out->diag[1] = s->th[1]; out->diag[2] = s->v[0]; out->diag[3] = s->v[1];
  out->diag[4] = s->z; out->diag[5] = s->vz; out->diag[6] = a_cmd; out->diag[7] = n_z;
}
