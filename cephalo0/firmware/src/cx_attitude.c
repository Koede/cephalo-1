#include "cx/cx_attitude.h"
#include "cx/cx_math.h"

static void notch_design(att_notch *n, float f, float fs, float q) {
  if (f <= 0.0f || f > 0.45f * fs) { n->b0 = 1.0f; n->b1 = n->b2 = n->a1 = n->a2 = 0.0f; return; }
  const float w0 = CX_TWO_PI_F * f / fs, c = cx_cosf(w0), al = cx_sinf(w0) / (2.0f * q), a0 = 1.0f + al;
  n->b0 = 1.0f / a0; n->b1 = -2.0f * c / a0; n->b2 = 1.0f / a0; n->a1 = -2.0f * c / a0; n->a2 = (1.0f - al) / a0;
}
static float notch_run(att_notch *n, int ch, float x) {                 /* transposed direct form II */
  const float y = n->b0 * x + n->z1[ch];
  n->z1[ch] = n->b1 * x - n->a1 * y + n->z2[ch]; n->z2[ch] = n->b2 * x - n->a2 * y;
  return y;
}
void att_init(att_t *a, float fs_hz) {
  *a = (att_t){0};
  a->q[0] = 1.0f; a->kp = 2.0f; a->ki = 0.3f; a->ka = 1.0f; a->acc_gate_g = 0.25f;
  a->lp_alpha = 1.0f - 1.0f / (1.0f + CX_TWO_PI_F * 250.0f / fs_hz);      /* about 250 Hz corner [assumed] */
  notch_design(&a->n1, 0.0f, fs_hz, 4.0f); notch_design(&a->n2, 0.0f, fs_hz, 4.0f);
}
void att_set_notches(att_t *a, float f1, float fs) { notch_design(&a->n1, f1, fs, 4.0f); notch_design(&a->n2, 2.0f * f1, fs, 4.0f); }
void att_set_accel_gain(att_t *a, float ka) { a->ka = cx_clampf(ka, 0.0f, 1.0f); }
static void q_norm(float *q) {
  const float n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
  if (!(n2 > 1e-6f)) { q[0] = 1.0f; q[1] = q[2] = q[3] = 0.0f; return; }
  const float s = 1.0f / cx_sqrtf(n2); q[0] *= s; q[1] *= s; q[2] *= s; q[3] *= s;
}
static void q_integrate(float *q, const float w[3], float dt) {
  const float qw = q[0], qx = q[1], qy = q[2], qz = q[3], h = 0.5f * dt;
  q[0] = qw + h * (-qx * w[0] - qy * w[1] - qz * w[2]); q[1] = qx + h * (qw * w[0] + qy * w[2] - qz * w[1]);
  q[2] = qy + h * (qw * w[1] - qx * w[2] + qz * w[0]); q[3] = qz + h * (qw * w[2] + qx * w[1] - qy * w[0]);
  q_norm(q);
}
static void att_outputs(att_t *a) {
  const float *q = a->q; const float s2 = q[1] * q[1] + q[2] * q[2];
  a->tilt_rad = 2.0f * cx_asinf(cx_sqrtf(cx_minf(s2, 1.0f)));
  a->roll = cx_atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]), 1.0f - 2.0f * s2);
  a->pitch = cx_asinf(2.0f * (q[0] * q[2] - q[3] * q[1]));
}
void att_update(att_t *a, const float gyro[3], const float acc[3], float dt) {
  float g[3];
  for (int i = 0; i < 3; ++i) {
    a->gf[i] += a->lp_alpha * (gyro[i] - a->gf[i]);
    g[i] = notch_run(&a->n2, i, notch_run(&a->n1, i, a->gf[i]));
  }
  float w[3] = { g[0] - a->bias[0], g[1] - a->bias[1], g[2] - a->bias[2] };
  const float an2 = acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2];
  if (a->ka > 0.0f && an2 > 1e-4f) {
    const float an = cx_sqrtf(an2), gn = an / CX_G_F;
    if (cx_absf(gn - 1.0f) < a->acc_gate_g) {
      const float *q = a->q, inv = 1.0f / an;
      const float ax = acc[0] * inv, ay = acc[1] * inv, az = acc[2] * inv;
      /* estimated gravity direction in the body frame */
      const float vx = 2.0f * (q[1] * q[3] - q[0] * q[2]), vy = 2.0f * (q[0] * q[1] + q[2] * q[3]), vz = q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3];
      const float ex = ay * vz - az * vy, ey = az * vx - ax * vz, ez = ax * vy - ay * vx;
      a->bias[0] -= a->ki * a->ka * ex * dt; a->bias[1] -= a->ki * a->ka * ey * dt; a->bias[2] -= a->ki * a->ka * ez * dt;
      a->bias[0] = cx_clampf(a->bias[0], -0.2f, 0.2f); a->bias[1] = cx_clampf(a->bias[1], -0.2f, 0.2f); a->bias[2] = cx_clampf(a->bias[2], -0.2f, 0.2f);
      w[0] += a->kp * a->ka * ex; w[1] += a->kp * a->ka * ey; w[2] += a->kp * a->ka * ez;
      a->n_acc_used++;
    } else a->n_acc_rejected++;
  }
  q_integrate(a->q, w, dt);
  att_outputs(a);
}
void att_madgwick_step(att_t *a, const float gyro[3], const float acc[3], float dt, float beta) {
  float *q = a->q; float qd0, qd1, qd2, qd3;
  qd0 = 0.5f * (-q[1] * gyro[0] - q[2] * gyro[1] - q[3] * gyro[2]); qd1 = 0.5f * (q[0] * gyro[0] + q[2] * gyro[2] - q[3] * gyro[1]);
  qd2 = 0.5f * (q[0] * gyro[1] - q[1] * gyro[2] + q[3] * gyro[0]); qd3 = 0.5f * (q[0] * gyro[2] + q[1] * gyro[1] - q[2] * gyro[0]);
  const float an2 = acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2];
  if (beta > 0.0f && an2 > 1e-4f) {
    const float inv = 1.0f / cx_sqrtf(an2), ax = acc[0] * inv, ay = acc[1] * inv, az = acc[2] * inv;
    const float f0 = 2.0f * (q[1] * q[3] - q[0] * q[2]) - ax, f1 = 2.0f * (q[0] * q[1] + q[2] * q[3]) - ay, f2 = 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2]) - az;
    float s0 = -2.0f * q[2] * f0 + 2.0f * q[1] * f1, s1 = 2.0f * q[3] * f0 + 2.0f * q[0] * f1 - 4.0f * q[1] * f2;
    float s2 = -2.0f * q[0] * f0 + 2.0f * q[3] * f1 - 4.0f * q[2] * f2, s3 = 2.0f * q[1] * f0 + 2.0f * q[2] * f1;
    const float sn = s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3;
    if (sn > 1e-12f) { const float k = beta / cx_sqrtf(sn); qd0 -= k * s0; qd1 -= k * s1; qd2 -= k * s2; qd3 -= k * s3; }
  }
  q[0] += qd0 * dt; q[1] += qd1 * dt; q[2] += qd2 * dt; q[3] += qd3 * dt; q_norm(q); att_outputs(a);
}
