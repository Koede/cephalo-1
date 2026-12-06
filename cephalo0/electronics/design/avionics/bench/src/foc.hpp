// Field-oriented current loop for one ESC (STM32G431, 14 pole pairs, 20 kHz PWM, loop at 10 kHz or 20 kHz).  float, no libm, sine from a 256-entry table with linear interpolation.
// Supervisory part: current, bus-voltage and angle checks that cut the duties in software (the hardware break on FAULT_N is separate).
#pragma once
#include <stdint.h>

namespace cephalo {

struct FocParams {
  float kp_d, ki_d, kp_q, ki_q;   // V/A and V/(A s)
  float r, l, lambda;             // ohm, H, V s/rad (electrical): decoupling
  float counts_per_amp;           // 24.8 for 0.02 V/A at 3.3 V / 4096
  float zero_counts;              // 2048
  float vbus_per_count;           // 33.6 V at 3.05 V -> 0.0909 divider: V per ADC count
  float i_limit;                  // A, software over-current
  float vbus_min, vbus_max;       // V
  float pole_pairs;               // 14
  float angle_to_rad;             // 2 pi / 16384 for a 14 bit encoder
  float dt;                       // s
  uint16_t pwm_period;            // timer counts (170 MHz / 20 kHz / 2 = 4250 centre-aligned)
};

struct FocState {
  float int_d, int_q;
  float id, iq, vd, vq;
  uint32_t fault;                 // bit 0 over-current, bit 1 bus low, bit 2 bus high, bit 3 NaN
  uint32_t ticks;
};

struct FocIn {
  uint16_t adc_ia, adc_ib, adc_vbus;
  uint16_t angle14;               // mechanical angle, 14 bit
  float omega_e;                  // electrical speed rad/s (from the speed estimator)
  float id_ref, iq_ref;
};

struct FocOut {
  uint16_t ccr[3];                // compare values for TIM1 CH1..3
  bool enable;
};

void foc_init(FocState& s);
void foc_default_params(FocParams& p);
void foc_step(const FocParams& p, FocState& s, const FocIn& in, FocOut& out);

}  // namespace cephalo
