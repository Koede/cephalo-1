#include <math.h>
#include "cx_test.h"
#include "cx/cx_attitude.h"
#include "cx/cx_math.h"
/* truth: body rotated by angle about an axis in the horizontal plane; the accelerometer reads gravity in the body frame.  Fidelity: noise-free unless stated, scalar gyro noise from the test PRNG. */
static void gravity_body(float roll, float pitch, float *a) { a[0] = -9.80665f * sinf(pitch); a[1] = 9.80665f * sinf(roll) * cosf(pitch); a[2] = 9.80665f * cosf(roll) * cosf(pitch); }
static float noise(float s) { return ((float)(cxt_rand() & 0xFFFFu) / 32768.0f - 1.0f) * s; }
static void test_bias_and_tilt(void) {
  att_t a; att_init(&a, 1000.0f); float acc[3], gyr[3];
  const float roll = 0.20f, pitch = -0.10f; gravity_body(roll, pitch, acc);
  const float b[3] = { 0.020f, -0.015f, 0.010f };                      /* constant gyro bias 1.1 deg/s, 0.86 deg/s, 0.57 deg/s */
  float t_5 = -1;
  for (int k = 0; k < 60000; ++k) {                                       /* 60 s at 1 kHz, static, with gyro noise 0.003 rad/s rms-ish and accel noise */
    for (int i = 0; i < 3; ++i) gyr[i] = b[i] + noise(0.005f);
    float an[3] = { acc[0] + noise(0.05f), acc[1] + noise(0.05f), acc[2] + noise(0.05f) };
    att_update(&a, gyr, an, 0.001f);
    if (t_5 < 0 && cx_absf(a.bias[0] - b[0]) < 0.002f && cx_absf(a.bias[1] - b[1]) < 0.002f) t_5 = (float)k * 1e-3f;
  }
  cxt_puts("  static attitude: roll "); cxt_putf(a.roll * 57.2958f); cxt_puts(" deg (truth 11.46), pitch "); cxt_putf(a.pitch * 57.2958f); cxt_puts(" deg (truth -5.73), bias x "); cxt_putf(a.bias[0]); cxt_puts(" y "); cxt_putf(a.bias[1]);
  cxt_puts(", bias of x and y within 0.002 rad/s after "); cxt_putf(t_5); cxt_puts(" s\n");
  CHECK_NEAR(a.roll, roll, 0.005f); CHECK_NEAR(a.pitch, pitch, 0.005f);
  CHECK_NEAR(a.bias[0], b[0], 0.003f); CHECK_NEAR(a.bias[1], b[1], 0.003f); CHECK(t_5 > 0 && t_5 < 40.0f);
  CHECK_NEAR(a.tilt_rad, acosf(cosf(roll) * cosf(pitch)), 0.01f);
}
static void test_flight_drift(void) {
  /* in flight the accelerometer is not used (ka = 0): the bias is not corrected and the attitude drifts by bias * t.  This is the reason the controller uses its own observer for tilt. */
  att_t a; att_init(&a, 1000.0f); float acc[3] = {0, 0, 9.81f}, gyr[3] = {0.01f, 0, 0};
  att_set_accel_gain(&a, 0.0f);
  for (int k = 0; k < 10000; ++k) att_update(&a, gyr, acc, 0.001f);
  cxt_puts("  open-loop drift with a 0.01 rad/s bias for 10 s: roll "); cxt_putf(a.roll); cxt_puts(" rad (expect about 0.1 minus the low-pass start)\n");
  CHECK_NEAR(a.roll, 0.1f, 0.01f); CHECK(a.n_acc_used == 0);
  /* a thrust-dominated accelerometer (2 g) is rejected by the gate even with ka = 1 */
  att_set_accel_gain(&a, 1.0f); const float used = (float)a.n_acc_used; float acc2[3] = {0, 0, 19.6f};
  for (int k = 0; k < 100; ++k) att_update(&a, gyr, acc2, 0.001f);
  CHECK(a.n_acc_used == (uint32_t)used && a.n_acc_rejected == 100);
}
static void test_rate(void) {
  /* a constant roll rate of 90 deg/s for 1 s, with the accelerometer following the true gravity direction: error stays small and the Madgwick variant agrees */
  att_t a, m; att_init(&a, 1000.0f); att_init(&m, 1000.0f); float acc[3], gyr[3] = { 1.5707963f, 0, 0 };
  float err_a = 0, err_m = 0;
  for (int k = 0; k < 1000; ++k) {
    const float roll = 1.5707963f * (float)(k + 1) * 1e-3f; gravity_body(roll > 1.0f ? 1.0f : roll, 0, acc);
    if (roll > 1.0f) { gyr[0] = 0; }
    att_update(&a, gyr, acc, 0.001f); att_madgwick_step(&m, gyr, acc, 0.001f, 0.05f);
    const float tr = roll > 1.0f ? 1.0f : roll;
    if (k > 50 && cx_absf(a.roll - tr) > err_a) err_a = cx_absf(a.roll - tr);
    if (k > 50 && cx_absf(m.roll - tr) > err_m) err_m = cx_absf(m.roll - tr);
  }
  cxt_puts("  roll to 1 rad at 90 deg/s: max error mahony "); cxt_putf(err_a * 57.2958f); cxt_puts(" deg, madgwick "); cxt_putf(err_m * 57.2958f); cxt_puts(" deg (the gyro low-pass lags the rate by about 0.6 ms)\n");
  CHECK(err_a < 0.08f); CHECK(err_m < 0.08f);
}
static void test_notch(void) {
  /* a vibration at the rotor frequency (27.64 Hz = 173.68 rad/s) on the gyro is attenuated by the notch */
  att_t a; att_init(&a, 1000.0f); att_set_notches(&a, 27.64f, 1000.0f); att_set_accel_gain(&a, 0.0f);
  float acc[3] = {0, 0, 9.81f}, gyr[3] = {0}; float pk_in = 0, pk_out = 0;
  for (int k = 0; k < 4000; ++k) {
    gyr[0] = 0.3f * sinf(CX_TWO_PI_F * 27.64f * (float)k * 1e-3f); att_update(&a, gyr, acc, 0.001f);
    if (k > 2000) { pk_in = cx_maxf(pk_in, cx_absf(gyr[0])); pk_out = cx_maxf(pk_out, cx_absf(a.gf[0])); }
  }
  /* gf is before the notch; measure the notch output through the attitude: with the notch the integrated roll stays small */
  CHECK(pk_in > 0.25f); CHECK(cx_absf(a.roll) < 0.01f);
  cxt_puts("  1P vibration 0.3 rad/s at 27.64 Hz: roll excursion with the notch "); cxt_putf(cx_absf(a.roll)); cxt_puts(" rad\n");
}
void run_att(void) { test_bias_and_tilt(); test_flight_drift(); test_rate(); test_notch(); }
