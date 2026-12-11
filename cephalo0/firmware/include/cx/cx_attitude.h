/* Attitude estimator (flight MCU): gyro chain (first-order low-pass, two notch filters that track the rotor speed), Mahony complementary filter with an integral bias estimate and an
   accelerometer gain that is scheduled to zero when the rotors turn (the accelerometer then measures thrust, not gravity).  A Madgwick-style gradient step is available as an alternative
   (att_madgwick_step) for the comparison test.  No libm: cx_sqrtf, cx_asinf. */
#pragma once
#include "cx_types.h"
typedef struct { float b0, b1, b2, a1, a2, z1[3], z2[3]; } att_notch;
typedef struct {
  float q[4];                 /* w x y z, body to world */
  float bias[3];              /* rad/s */
  float kp, ki;               /* accel feedback gain (1/s) and bias gain (1/s^2) */
  float ka;                   /* accel gain schedule 0..1 */
  float lp_alpha;             /* gyro low-pass coefficient */
  float gf[3];                /* filtered gyro */
  att_notch n1, n2;
  float acc_gate_g;           /* accept the accelerometer only when | |a| - 1 g | is below this */
  float tilt_rad, roll, pitch; uint32_t n_acc_used, n_acc_rejected;
} att_t;
void att_init(att_t *a, float fs_hz);
void att_set_notches(att_t *a, float f1_hz, float fs_hz);     /* notch 1 at f1, notch 2 at 2 f1 */
void att_update(att_t *a, const float gyro[3], const float acc[3], float dt);
void att_madgwick_step(att_t *a, const float gyro[3], const float acc[3], float dt, float beta);
void att_set_accel_gain(att_t *a, float ka);
