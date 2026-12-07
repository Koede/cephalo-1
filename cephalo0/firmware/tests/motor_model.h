/* Test plant for the ESC: PMSM in the dq frame with a one-tick voltage delay, 14-bit encoder per electrical turn, ADC code synthesis, rotor inertia with aero torque kQ w^2.
   Fidelity: averaged inverter (no dead time, no PWM ripple, no diode conduction), equal d and q inductance, no iron loss, no cogging.  It tests the control code, not the board. */
#pragma once
#include <math.h>
#include <string.h>
#include "cx/cx_esc.h"
typedef struct {
  float r, l, lambda, pp, j, kq, t_fric, t_load, vbus;
  float id, iq, th_e, w_m, th_m, v_cmd_d, v_cmd_q;      /* applied voltages (after the delay) */
  uint16_t ccr_pend[3]; bool en_pend; bool locked; double th_m_acc;
  float t_fet_c, t_wind_c; bool index_pending; float vbus_ripple;
  float last_iq_peak, max_iq;
  float enc_zero_err;                                   /* stage 7 (D16): the encoder reads th_e + enc_zero_err: the d axis of the rotor is not where the encoder zero is (rad, electrical) */
} mplant;
static inline void mplant_init(mplant *m, const esc_cfg *c, float vbus) {
  memset(m, 0, sizeof *m); m->r = c->r; m->l = c->l; m->lambda = c->ke_mech / c->pole_pairs; m->pp = c->pole_pairs; m->j = c->inertia;
  m->kq = 9.22e-5f; m->t_fric = 0.0f; m->vbus = vbus; m->t_fet_c = 30.0f; m->t_wind_c = 40.0f;
}
static inline uint16_t code_from_current(float a) { float c = a / 0.040283203125f + 2048.0f; return (uint16_t)(c < 0 ? 0 : (c > 4095 ? 4095 : c + 0.5f)); }
static inline uint16_t code_from_temp(float tc, float beta) { const float r = 10000.0f * expf(beta * (1.0f / (tc + 273.15f) - 1.0f / 298.15f)); return (uint16_t)(4096.0f * r / (r + 10000.0f) + 0.5f); }
/* sample the plant into the HAL (called before the ESC tick) */
static inline void mplant_sample(mplant *m, esc_t *e) {
  const float s = sinf(m->th_e), c = cosf(m->th_e);
  const float ia = m->id * c - m->iq * s, ibeta = m->id * s + m->iq * c, ib = (1.7320508f * ibeta - ia) * 0.5f, ic = -ia - ib;
  cx_esc_raw *r = &e->hal.esc;
  r->ia = code_from_current(ia); r->ib = code_from_current(ib); r->ic = code_from_current(ic);
  r->vbus = (uint16_t)(m->vbus / 0.0088623046875f + 0.5f);
  float t = fmodf(m->th_e + m->enc_zero_err, 6.2831853f); if (t < 0) t += 6.2831853f;
  r->angle14 = (uint16_t)((uint32_t)(t / 6.2831853f * 16384.0f) & 0x3FFFu); r->enc_error = false;
  if (m->index_pending) { r->index_edge = true; m->index_pending = false; }
  e->hal.adc[CXP_ESC_ADC_NTC] = code_from_temp(m->t_fet_c, 3380.0f);
  e->hal.adc[CXP_ESC_ADC_V12] = (uint16_t)(12.0f / 0.00322265625f);
  e->hal.adc[CX_ADC_ESC_NTC_WINDING] = code_from_temp(m->t_wind_c, 3380.0f);
}
/* advance by dt using the voltages decided one tick earlier, then latch the new CCR for the next interval */
static inline void mplant_advance(mplant *m, esc_t *e, float dt) {
  const bool en = m->en_pend; const uint16_t *cc = m->ccr_pend;
  float vd = 0, vq = 0;
  if (en) {
    const float per = 4250.0f, va = (cc[0] / per - 0.5f) * m->vbus, vb = (cc[1] / per - 0.5f) * m->vbus, vc = (cc[2] / per - 0.5f) * m->vbus;
    const float al = (2.0f / 3.0f) * (va - 0.5f * vb - 0.5f * vc), be = (vb - vc) * 0.57735027f;
    const float s = sinf(m->th_e), c = cosf(m->th_e);
    vd = c * al + s * be; vq = -s * al + c * be;
  }
  const int sub = 10; const float h = dt / (float)sub;
  for (int k = 0; k < sub; ++k) {
    const float w_e = m->w_m * m->pp;
    if (en) {
      const float did = (vd - m->r * m->id + w_e * m->l * m->iq) / m->l, diq = (vq - m->r * m->iq - w_e * m->l * m->id - w_e * m->lambda) / m->l;
      m->id += did * h; m->iq += diq * h;
    } else { m->id *= 0.0f; m->iq *= 0.0f; }          /* freewheel diodes drive the current to zero within microseconds (4e5 A/s at 26 V and 60 uH) */
    const float te = 1.5f * m->pp * m->lambda * m->iq;
    const float tl = m->kq * m->w_m * fabsf(m->w_m) + (m->w_m > 0 ? m->t_fric : (m->w_m < 0 ? -m->t_fric : 0.0f)) + m->t_load;
    if (!m->locked) m->w_m += (te - tl) / m->j * h; else m->w_m = 0.0f;
    const double dth = (double)m->w_m * (double)h;
    if (fabsf(m->iq) > m->max_iq) m->max_iq = fabsf(m->iq);
    /* index pellet at mechanical angle 0 (mod 2 pi) */
    const double prev = m->th_m_acc; m->th_m_acc += dth;
    m->th_m = (float)fmod(m->th_m_acc, 6.283185307179586); m->th_e = (float)fmod(m->th_m_acc * (double)m->pp, 6.283185307179586);   /* double accumulation: float32 at 5000 rad has a 5e-4 rad ulp, which put 2 percent steps in the speed (found in the first run) */
    if (floor(prev / 6.283185307) != floor(m->th_m_acc / 6.283185307)) m->index_pending = true;
  }
  /* latch what the firmware just decided: it takes effect in the next interval (one tick of computation and PWM update delay) */
  m->ccr_pend[0] = e->hal.pwm[0]; m->ccr_pend[1] = e->hal.pwm[1]; m->ccr_pend[2] = e->hal.pwm[2]; m->en_pend = e->hal.pwm_en_eff;
}
static inline void esc_send(esc_t *e, uint8_t mode, float w, float tq, uint16_t flags, uint8_t seq) {
  esc_cmd c = {mode, seq, w, tq, flags}; cx_can_frame f; can_pack_cmd(&f, e->cfg.node, &c);
  hal_t *h = &e->hal; h->can_rx[0][h->can_rxh[0]] = f; h->can_rxh[0] = (uint8_t)((h->can_rxh[0] + 1u) % 16u);
}
