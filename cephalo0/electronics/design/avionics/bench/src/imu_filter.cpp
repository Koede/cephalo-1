#include "imu_filter.hpp"
#include <math.h>

namespace cephalo {

static const float PI_F = 3.14159265358979f;

void biquad_lowpass(Biquad& b, float fc, float fs, float q) {
  const float w0 = 2.0f * PI_F * fc / fs, c = cosf(w0), s = sinf(w0), al = s / (2.0f * q);
  const float a0 = 1.0f + al;
  b.b0 = (1.0f - c) * 0.5f / a0; b.b1 = (1.0f - c) / a0; b.b2 = b.b0;
  b.a1 = -2.0f * c / a0; b.a2 = (1.0f - al) / a0;
}

void biquad_notch(Biquad& b, float f0, float fs, float q) {
  const float w0 = 2.0f * PI_F * f0 / fs, c = cosf(w0), s = sinf(w0), al = s / (2.0f * q);
  const float a0 = 1.0f + al;
  b.b0 = 1.0f / a0; b.b1 = -2.0f * c / a0; b.b2 = b.b0;
  b.a1 = b.b1; b.a2 = (1.0f - al) / a0;
}

float biquad_run(Biquad& b, float x) {
  const float y = b.b0 * x + b.z1;
  b.z1 = b.b1 * x - b.a1 * y + b.z2;
  b.z2 = b.b2 * x - b.a2 * y;
  return y;
}

void gyro_chain_init(GyroChain& g, float fs) {
  for (int i = 0; i < 3; ++i) {
    biquad_lowpass(g.lp[i], 250.0f, fs, 0.7071f);
    biquad_notch(g.n1[i], 28.0f, fs, 2.0f);
    biquad_notch(g.n2[i], 56.0f, fs, 2.0f);
  }
}

void gyro_chain_set_rotor_hz(GyroChain& g, float f1p, float fs) {
  // one set of coefficients, copied to the three axes (state is kept)
  Biquad t1, t2;
  biquad_notch(t1, f1p, fs, 2.0f);
  biquad_notch(t2, 2.0f * f1p, fs, 2.0f);
  for (int i = 0; i < 3; ++i) {
    g.n1[i].b0 = t1.b0; g.n1[i].b1 = t1.b1; g.n1[i].b2 = t1.b2; g.n1[i].a1 = t1.a1; g.n1[i].a2 = t1.a2;
    g.n2[i].b0 = t2.b0; g.n2[i].b1 = t2.b1; g.n2[i].b2 = t2.b2; g.n2[i].a1 = t2.a1; g.n2[i].a2 = t2.a2;
  }
}

void gyro_chain_run(GyroChain& g, const float in[3], float out[3]) {
  for (int i = 0; i < 3; ++i) {
    float x = biquad_run(g.lp[i], in[i]);
    x = biquad_run(g.n1[i], x);
    x = biquad_run(g.n2[i], x);
    out[i] = x;
  }
}

// Madgwick IMU (gradient descent) filter, 6 axis [Madgwick 2010, recall of the published algorithm]
void madgwick_update(Quat& q, const float gyro[3], const float acc[3], float beta, float dt) {
  float q0 = q.w, q1 = q.x, q2 = q.y, q3 = q.z;
  const float gx = gyro[0], gy = gyro[1], gz = gyro[2];
  float qd0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
  float qd1 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
  float qd2 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
  float qd3 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);
  float ax = acc[0], ay = acc[1], az = acc[2];
  const float an2 = ax * ax + ay * ay + az * az;
  if (an2 > 1e-6f) {
    const float ra = 1.0f / sqrtf(an2);
    ax *= ra; ay *= ra; az *= ra;
    const float _2q0 = 2.0f * q0, _2q1 = 2.0f * q1, _2q2 = 2.0f * q2, _2q3 = 2.0f * q3;
    const float _4q0 = 4.0f * q0, _4q1 = 4.0f * q1, _4q2 = 4.0f * q2, _8q1 = 8.0f * q1, _8q2 = 8.0f * q2;
    const float q0q0 = q0 * q0, q1q1 = q1 * q1, q2q2 = q2 * q2, q3q3 = q3 * q3;
    float s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
    float s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
    float s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
    float s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;
    const float sn2 = s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3;
    if (sn2 > 1e-12f) {
      const float rs = 1.0f / sqrtf(sn2);
      s0 *= rs; s1 *= rs; s2 *= rs; s3 *= rs;
      qd0 -= beta * s0; qd1 -= beta * s1; qd2 -= beta * s2; qd3 -= beta * s3;
    }
  }
  q0 += qd0 * dt; q1 += qd1 * dt; q2 += qd2 * dt; q3 += qd3 * dt;
  const float rn = 1.0f / sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q.w = q0 * rn; q.x = q1 * rn; q.y = q2 * rn; q.z = q3 * rn;
}

// complementary filter on the quaternion: integrate the gyro, then rotate the estimate toward the accelerometer gravity direction with a small gain
void complementary_update(Quat& q, const float gyro[3], const float acc[3], float alpha, float dt) {
  float ax = acc[0], ay = acc[1], az = acc[2];
  const float an2 = ax * ax + ay * ay + az * az;
  float gx = gyro[0], gy = gyro[1], gz = gyro[2];
  if (an2 > 1e-6f) {
    const float ra = 1.0f / sqrtf(an2);
    ax *= ra; ay *= ra; az *= ra;
    // estimated gravity direction in the body frame from q
    const float vx = 2.0f * (q.x * q.z - q.w * q.y), vy = 2.0f * (q.w * q.x + q.y * q.z), vz = q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z;
    const float ex = ay * vz - az * vy, ey = az * vx - ax * vz, ez = ax * vy - ay * vx;
    const float k = alpha;
    gx += k * ex; gy += k * ey; gz += k * ez;
  }
  const float hx = 0.5f * dt * gx, hy = 0.5f * dt * gy, hz = 0.5f * dt * gz;
  const float w = q.w - q.x * hx - q.y * hy - q.z * hz;
  const float x = q.x + q.w * hx + q.y * hz - q.z * hy;
  const float y = q.y + q.w * hy - q.x * hz + q.z * hx;
  const float z = q.z + q.w * hz + q.x * hy - q.y * hx;
  const float rn = 1.0f / sqrtf(w * w + x * x + y * y + z * z);
  q.w = w * rn; q.x = x * rn; q.y = y * rn; q.z = z * rn;
}

}  // namespace cephalo
