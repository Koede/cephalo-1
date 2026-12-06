#include "foc.hpp"
#include "sin_table.h"

namespace cephalo {

namespace {
constexpr float TWO_PI = 6.283185307179586f;
constexpr float INV_SQRT3 = 0.5773502691896258f;

// sine of an angle given as a 16 bit phase (65536 = 2 pi), from a 256 entry table plus linear interpolation (max error 7.5e-5)
inline void sincos16(uint16_t ph, float& s, float& c) {
  const uint32_t i = ph >> 8, f = ph & 0xFF;
  const float ff = static_cast<float>(f) * (1.0f / 256.0f);
  const float s0 = SIN_TAB[i], s1 = SIN_TAB[i + 1];
  s = s0 + (s1 - s0) * ff;
  const uint32_t j = (i + 64) & 255;
  const float c0 = SIN_TAB[j], c1 = SIN_TAB[j + 1];
  c = c0 + (c1 - c0) * ff;
}
inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
}  // namespace

void foc_init(FocState& s) { s = FocState{}; }

void foc_default_params(FocParams& p) {
  // motor from the repo power study: R 42.5 mohm, L 60 uH, ke 0.0525 V s/rad mechanical, 14 pole pairs -> lambda_e = ke / 14 [repo hw_interface_power / BLDC_EXT]
  p.r = 0.0425f; p.l = 60e-6f; p.lambda = 0.0525f / 14.0f;
  const float bw = 2.0f * 3.14159265f * 1500.0f;      // 1.5 kHz current-loop bandwidth [assumed], 10 kHz loop rate
  p.kp_d = p.l * bw; p.ki_d = p.r * bw; p.kp_q = p.l * bw; p.ki_q = p.r * bw;
  p.counts_per_amp = 0.02f / (3.3f / 4096.0f); p.zero_counts = 2048.0f;
  p.vbus_per_count = (3.3f / 4096.0f) / 0.0909f;
  p.i_limit = 60.0f; p.vbus_min = 18.0f; p.vbus_max = 36.0f;
  p.pole_pairs = 14.0f; p.angle_to_rad = TWO_PI / 16384.0f; p.dt = 1.0f / 10000.0f; p.pwm_period = 4250;
}

void foc_step(const FocParams& p, FocState& s, const FocIn& in, FocOut& out) {
  s.ticks++;
  const float inv_cpa = 1.0f / p.counts_per_amp;
  const float ia = (static_cast<float>(in.adc_ia) - p.zero_counts) * inv_cpa;
  const float ib = (static_cast<float>(in.adc_ib) - p.zero_counts) * inv_cpa;
  const float vbus = static_cast<float>(in.adc_vbus) * p.vbus_per_count;
  // supervisory
  uint32_t fault = s.fault;
  const float ic = -ia - ib;
  if (ia > p.i_limit || ia < -p.i_limit || ib > p.i_limit || ib < -p.i_limit || ic > p.i_limit || ic < -p.i_limit) fault |= 1u;
  if (vbus < p.vbus_min) fault |= 2u;
  if (vbus > p.vbus_max) fault |= 4u;
  s.fault = fault;
  // electrical angle: 14 pole pairs x mechanical angle, as a 16 bit phase: (angle14 * 14) mod 16384 -> phase = that * 4
  const uint32_t e14 = (static_cast<uint32_t>(in.angle14) * 14u) & 0x3FFFu;
  const uint16_t ph = static_cast<uint16_t>(e14 << 2);
  float sn, cs;
  sincos16(ph, sn, cs);
  // Clarke and Park
  const float i_alpha = ia;
  const float i_beta = (ia + 2.0f * ib) * INV_SQRT3;
  s.id = cs * i_alpha + sn * i_beta;
  s.iq = -sn * i_alpha + cs * i_beta;
  // PI with decoupling and circle limit
  const float ed = in.id_ref - s.id, eq = in.iq_ref - s.iq;
  const float vmax = vbus * 0.5f * 0.95f * 1.1547f * 0.8660254f;   // 0.95 of the SVPWM linear range vbus / sqrt(3)
  float vd = p.kp_d * ed + s.int_d - in.omega_e * p.l * s.iq;
  float vq = p.kp_q * eq + s.int_q + in.omega_e * (p.l * s.id + p.lambda);
  const float vlim = vmax;
  const float m2 = vd * vd + vq * vq;
  float scale = 1.0f;
  if (m2 > vlim * vlim) scale = vlim / __builtin_sqrtf(m2);
  const float vd_s = vd * scale, vq_s = vq * scale;
  // integrators: conditional integration (no integration while the voltage vector is clipped, unless the error drives the output out of the clip)
  const bool clipped = scale < 1.0f;
  if (!clipped || (ed * (vd_s - vd) >= 0.0f)) s.int_d += (p.ki_d * ed) * p.dt;
  if (!clipped || (eq * (vq_s - vq) >= 0.0f)) s.int_q += (p.ki_q * eq) * p.dt;
  s.int_d = clampf(s.int_d, -vlim, vlim);
  s.int_q = clampf(s.int_q, -vlim, vlim);
  s.vd = vd_s; s.vq = vq_s;
  // inverse Park
  const float va = cs * vd_s - sn * vq_s;
  const float vb = sn * vd_s + cs * vq_s;
  // inverse Clarke, then min/max injection (space vector equivalent)
  const float u = va;
  const float v = -0.5f * va + 0.8660254f * vb;
  const float w = -0.5f * va - 0.8660254f * vb;
  const float vmn = u < v ? (u < w ? u : w) : (v < w ? v : w);
  const float vmx = u > v ? (u > w ? u : w) : (v > w ? v : w);
  const float off = -0.5f * (vmx + vmn);
  const float inv_vbus = vbus > 1.0f ? 1.0f / vbus : 0.0f;
  const float per = static_cast<float>(p.pwm_period);
  const float du = clampf(0.5f + (u + off) * inv_vbus, 0.0f, 1.0f);
  const float dv = clampf(0.5f + (v + off) * inv_vbus, 0.0f, 1.0f);
  const float dw = clampf(0.5f + (w + off) * inv_vbus, 0.0f, 1.0f);
  out.ccr[0] = static_cast<uint16_t>(du * per);
  out.ccr[1] = static_cast<uint16_t>(dv * per);
  out.ccr[2] = static_cast<uint16_t>(dw * per);
  out.enable = (fault == 0);
  if (!out.enable) {
    out.ccr[0] = out.ccr[1] = out.ccr[2] = static_cast<uint16_t>(p.pwm_period / 2);
  }
}

}  // namespace cephalo
