// Gyro filter chain and attitude filters for the flight MCU, 1 kHz: low-pass, notch at rotor 1P and 2P, then Madgwick (6-axis) or a complementary filter.  float only.
#pragma once
#include <stdint.h>

namespace cephalo {

struct Biquad {            // direct form II transposed
  float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
};

struct GyroChain {
  Biquad lp[3];            // 250 Hz second-order low-pass, per axis
  Biquad n1[3], n2[3];     // notch at 1P and 2P, per axis
};

struct Quat { float w = 1, x = 0, y = 0, z = 0; };

void biquad_lowpass(Biquad& b, float fc, float fs, float q);
void biquad_notch(Biquad& b, float f0, float fs, float q);
void gyro_chain_init(GyroChain& g, float fs);
// called when the rotor speed telemetry arrives (500 Hz): recompute the notch coefficients, keep the filter state
void gyro_chain_set_rotor_hz(GyroChain& g, float f1p, float fs);
void gyro_chain_run(GyroChain& g, const float in[3], float out[3]);
float biquad_run(Biquad& b, float x);

void madgwick_update(Quat& q, const float gyro[3], const float acc[3], float beta, float dt);
void complementary_update(Quat& q, const float gyro[3], const float acc[3], float alpha, float dt);

}  // namespace cephalo
