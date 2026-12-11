#include "hw_io.h"
#include "hw_tim.h"
#include "hw_clock.h"
#include "hw_calc.h"
#include "../regs/tim.h"
#define T1 CX_TIM1_BASE
uint16_t hw_tim1_arr(void) { return (uint16_t)(HW_PCLK2_HZ / (2u * HW_PWM_HZ)); }       /* centre aligned: f = fclk / (2 ARR), PSC = 0 */
bool hw_tim1_pwm_init(uint32_t dead_ns) {
  if (!hw_periph_clock(HWC_TIM1)) return false;
  WR32(T1 + TIM_CR1_OFF, 0u);
  WR32(T1 + TIM_PSC_OFF, 0u);
  WR32(T1 + TIM_ARR_OFF, hw_tim1_arr());
  WR32(T1 + TIM_RCR_OFF, 0u);
  WR32(T1 + TIM_CR1_OFF, FVAL(TIM_CR1_CMS, 1u) | FMASK(TIM_CR1_ARPE));                 /* centre aligned mode 1, ARR preload */
  /* PWM mode 1 (OCxM = 0b110) with preload on channels 1 to 3 [web ll_g4_tim.h: LL_TIM_OCMODE_PWM1 = OC1M_2 | OC1M_1].  Channel 4 is the internal ADC trigger (no output pin). */
  WR32(T1 + TIM_CCMR1_OFF, FVAL(TIM_CCMR1_OC1M, 6u) | FMASK(TIM_CCMR1_OC1PE) | FVAL(TIM_CCMR1_OC2M, 6u) | FMASK(TIM_CCMR1_OC2PE));
  WR32(T1 + TIM_CCMR2_OFF, FVAL(TIM_CCMR2_OC3M, 6u) | FMASK(TIM_CCMR2_OC3PE) | FVAL(TIM_CCMR2_OC4M, 7u) | FMASK(TIM_CCMR2_OC4PE));   /* OC4: PWM mode 2 (0b111) */
  WR32(T1 + TIM_CCR1_OFF, 0u); WR32(T1 + TIM_CCR2_OFF, 0u); WR32(T1 + TIM_CCR3_OFF, 0u);
  WR32(T1 + TIM_CCR4_OFF, (uint32_t)hw_tim1_arr() * HW_ADC_TRIG_PERMILLE / 1000u);
  /* outputs: both pins of each pair, active high [assumed gate driver polarity], idle state low (CR2.OISx = 0, reset value) */
  WR32(T1 + TIM_CCER_OFF, FMASK(TIM_CCER_CC1E) | FMASK(TIM_CCER_CC1NE) | FMASK(TIM_CCER_CC2E) | FMASK(TIM_CCER_CC2NE) | FMASK(TIM_CCER_CC3E) | FMASK(TIM_CCER_CC3NE));
  MODF(T1 + TIM_CR2_OFF, TIM_CR2_MMS2, 7u);                                            /* TRGO2 = OC4REF, the injected ADC trigger [web ll_g4_tim.h LL_TIM_TRGO2_OC4 = MMS2_2 | MMS2_1 | MMS2_0] */
  const uint8_t dtg = hw_dtg(HW_PCLK2_HZ, dead_ns);
  if (dtg == 0u && dead_ns != 0u) return false;
  /* break: input active low (BKP = 0 [web ll_g4_tim.h LL_TIM_BREAK_POLARITY_LOW]), enabled; no automatic re-enable (AOE = 0); idle/run off-state selection forces the outputs inactive */
  WR32(T1 + TIM_BDTR_OFF, FVAL(TIM_BDTR_DTG, dtg) | FMASK(TIM_BDTR_BKE) | FMASK(TIM_BDTR_OSSI) | FMASK(TIM_BDTR_OSSR) | FVAL(TIM_BDTR_BKF, 3u));   /* BKF = 3: filter 8 samples at fDTS/1 [assumed] */
  SETB(T1 + TIM_EGR_OFF, TIM_EGR_UG);                                                  /* load the preload registers */
  WR32(T1 + TIM_SR_OFF, 0u);
  SETB(T1 + TIM_CR1_OFF, TIM_CR1_CEN);
  return true;
}
void hw_tim1_duty(uint16_t a, uint16_t b, uint16_t c) { WR32(T1 + TIM_CCR1_OFF, a); WR32(T1 + TIM_CCR2_OFF, b); WR32(T1 + TIM_CCR3_OFF, c); }
void hw_tim1_moe(bool on) { if (on) SETB(T1 + TIM_BDTR_OFF, TIM_BDTR_MOE); else CLRB(T1 + TIM_BDTR_OFF, TIM_BDTR_MOE); }
bool hw_tim1_moe_get(void) { return (RD32(T1 + TIM_BDTR_OFF) & FMASK(TIM_BDTR_MOE)) != 0u; }
bool hw_tim1_break_flag(void) { return (RD32(T1 + TIM_SR_OFF) & FMASK(TIM_SR_BIF)) != 0u; }
void hw_tim1_break_clear(void) { WR32(T1 + TIM_SR_OFF, ~FMASK(TIM_SR_BIF)); }           /* rc_w0: write 0 to the flag, 1 elsewhere keeps the others */
/* ---- TIM3: servo pulse ---- */
#ifdef CX_TIM3_BASE
#define T3 CX_TIM3_BASE
bool hw_tim3_servo_init(void) {
  if (!hw_periph_clock(HWC_TIM3)) return false;
  WR32(T3 + TIM_CR1_OFF, 0u);
  WR32(T3 + TIM_PSC_OFF, HW_PCLK1_HZ / 1000000u - 1u);
  WR32(T3 + TIM_ARR_OFF, 20000u - 1u);                                                 /* 20 ms */
  WR32(T3 + TIM_CCMR1_OFF, FVAL(TIM_CCMR1_OC1M, 6u) | FMASK(TIM_CCMR1_OC1PE));
  WR32(T3 + TIM_CCR1_OFF, 0u);
  WR32(T3 + TIM_CCER_OFF, FMASK(TIM_CCER_CC1E));
  SETB(T3 + TIM_EGR_OFF, TIM_EGR_UG);
  WR32(T3 + TIM_CR1_OFF, FMASK(TIM_CR1_ARPE) | FMASK(TIM_CR1_CEN));
  return true;
}
void hw_tim3_pulse_us(uint16_t us) { WR32(T3 + TIM_CCR1_OFF, us > 19999u ? 19999u : us); }
#else
bool hw_tim3_servo_init(void) { return false; }
void hw_tim3_pulse_us(uint16_t us) { (void)us; }
#endif
/* ---- input capture ---- */
static uintptr_t cap_base(uint8_t t) {
  switch (t) {
#ifdef CX_TIM2_BASE
    case HWT_TIM2: return CX_TIM2_BASE;
#endif
#ifdef CX_TIM5_BASE
    case HWT_TIM5: return CX_TIM5_BASE;
#endif
    default: return 0;
  }
}
bool hw_cap_init(uint8_t t) {
  const uintptr_t b = cap_base(t); if (b == 0u) return false;
  if (!hw_periph_clock(t == HWT_TIM2 ? HWC_TIM2 : HWC_TIM5)) return false;
  WR32(b + TIM_CR1_OFF, 0u); WR32(b + TIM_PSC_OFF, HW_PCLK1_HZ / 1000000u - 1u); WR32(b + TIM_ARR_OFF, 0xFFFFFFFFu);   /* 32-bit timers: 1 us tick, wraps after 71.6 min */
  SETB(b + TIM_EGR_OFF, TIM_EGR_UG); WR32(b + TIM_SR_OFF, 0u); SETB(b + TIM_CR1_OFF, TIM_CR1_CEN);
  return true;
}
bool hw_cap_channel(uint8_t t, uint8_t ch) {
  const uintptr_t b = cap_base(t); if (b == 0u || ch < 1u || ch > 4u) return false;
  if (ch == 1u) { MODF(b + TIM_CCMR1_OFF, TIM_CCMR1_CC1S, 1u); MODF(b + TIM_CCMR1_OFF, TIM_CCMR1_IC1F, 0u); SETB(b + TIM_CCER_OFF, TIM_CCER_CC1E); }
  else if (ch == 2u) { MODF(b + TIM_CCMR1_OFF, TIM_CCMR1_CC2S, 1u); MODF(b + TIM_CCMR1_OFF, TIM_CCMR1_IC2F, 0u); SETB(b + TIM_CCER_OFF, TIM_CCER_CC2E); }
  else return false;
  return true;
}
bool hw_cap_take(uint8_t t, uint8_t ch, uint32_t *stamp) {
  const uintptr_t b = cap_base(t); if (b == 0u) return false;
  const uint32_t flag = ch == 1u ? FMASK(TIM_SR_CC1IF) : FMASK(TIM_SR_CC2IF);
  if (!(RD32(b + TIM_SR_OFF) & flag)) return false;
  *stamp = RD32(b + (ch == 1u ? TIM_CCR1_OFF : TIM_CCR2_OFF));                         /* reading CCRx clears CCxIF */
  return true;
}
