#include "hw_io.h"
#include "hw_adc.h"
#include "hw_clock.h"
#include "../regs/adc.h"
bool hw_adc_parse(const char *s, uint8_t *adc, uint8_t *ch) {
  if (!s || s[0] != 'A' || s[1] != 'D' || s[2] != 'C') return false;
  uint32_t i = 3, a = 0, c = 0;
  while (s[i] >= '0' && s[i] <= '9') a = a * 10u + (uint32_t)(s[i++] - '0');
  if (s[i] != '_' || s[i + 1] != 'I' || s[i + 2] != 'N') return false;
  i += 3; if (s[i] < '0' || s[i] > '9') return false;
  while (s[i] >= '0' && s[i] <= '9') c = c * 10u + (uint32_t)(s[i++] - '0');
  if (s[i] != 0 || a < 1u || a > 5u || c > 18u) return false;
  *adc = (uint8_t)a; *ch = (uint8_t)c; return true;
}
static void delay_cycles(uint32_t n) { for (volatile uint32_t i = 0; i < n; ++i) { } }
#if CX_FAM_G4
static uintptr_t adcb(uint8_t a) { return a == 1u ? CX_ADC1_BASE : (a == 2u ? CX_ADC2_BASE : 0u); }
static bool adc_up(uintptr_t b) {
  CLRB(b + ADC_CR_OFF, ADC_CR_DEEPPWD);                              /* leave deep power down */
  SETB(b + ADC_CR_OFF, ADC_CR_ADVREGEN);
  delay_cycles(HW_SYSCLK_HZ / 1000000u * 20u / 4u + 10u);            /* 20 us regulator start-up [web ll_g4_adc.h LL_ADC_DELAY_INTERNAL_REGUL_STAB_US = 20] */
  CLRB(b + ADC_CR_OFF, ADC_CR_ADCALDIF);                             /* single-ended calibration */
  SETB(b + ADC_CR_OFF, ADC_CR_ADCAL);
  uint32_t n = 0; while ((RD32(b + ADC_CR_OFF) & FMASK(ADC_CR_ADCAL)) && n++ < 318978u) { }   /* HAL timeout 318978 CPU cycles */
  if (n >= 318978u) return false;
  delay_cycles(16u);                                                  /* >= 4 ADC clocks between ADCAL and ADEN */
  WR32(b + ADC_ISR_OFF, FMASK(ADC_ISR_ADRDY));
  for (uint32_t k = 0; k < HW_SPIN; ++k) {                           /* the HAL keeps setting ADEN until ADRDY (ADEN set too early after ADCAL is cleared by the calibration logic) */
    if (!(RD32(b + ADC_CR_OFF) & FMASK(ADC_CR_ADEN))) SETB(b + ADC_CR_OFF, ADC_CR_ADEN);
    if (RD32(b + ADC_ISR_OFF) & FMASK(ADC_ISR_ADRDY)) return true;
  }
  return false;
}
bool hw_adc_init(void) {
  if (!hw_periph_clock(HWC_ADC12)) return false;
  /* synchronous clock HCLK/4 = 42.5 MHz (CKMODE = 0b11 [web ll_g4_adc.h LL_ADC_CLOCK_SYNC_PCLK_DIV4]); the datasheet maximum is 60 MHz [recall] */
  MODF(CX_ADC12_COMMON_BASE + ADC_CCR_OFF, ADC_CCR_CKMODE, 3u);
  bool ok = true;
  for (uint8_t a = 1; a <= 2; ++a) {
    const uintptr_t b = adcb(a);
    ok = adc_up(b) && ok;
    /* 12 bit right aligned, regular oversampling 16x (OVSR = 3: 2^(3+1)), shift right 4 so the code stays 12 bit; software trigger */
    WR32(b + ADC_CFGR_OFF, 0u);
    WR32(b + ADC_CFGR2_OFF, FMASK(ADC_CFGR2_ROVSE) | FVAL(ADC_CFGR2_OVSR, 3u) | FVAL(ADC_CFGR2_OVSS, 4u));
    WR32(b + ADC_SMPR1_OFF, 0x24924924u); WR32(b + ADC_SMPR2_OFF, 0x24924924u);   /* 47.5 cycles on every channel (SMPx = 0b100) [assumed source impedance of the dividers] */
  }
  return ok;
}
bool hw_adc_read(uint8_t a, uint8_t ch, uint16_t *code) {
  const uintptr_t b = adcb(a); if (b == 0u || ch > 18u) return false;
  WR32(b + ADC_SQR1_OFF, FVAL(ADC_SQR1_L, 0u) | FVAL(ADC_SQR1_SQ1, ch));
  WR32(b + ADC_ISR_OFF, FMASK(ADC_ISR_EOC));
  SETB(b + ADC_CR_OFF, ADC_CR_ADSTART);
  uint32_t n = 0; while (!(RD32(b + ADC_ISR_OFF) & FMASK(ADC_ISR_EOC)) && n++ < HW_SPIN) { }
  if (n >= HW_SPIN) return false;
  *code = (uint16_t)(RD32(b + ADC_DR_OFF) & 0xFFFFu);
  return true;
}
#if defined(CX_DEV_G431)
bool hw_adc_inj_init(uint8_t a1c1, uint8_t a1c2, uint8_t a2c1, uint8_t a2c2) {
  const uint8_t chs[2][2] = { { a1c1, a1c2 }, { a2c1, a2c2 } };
  for (uint8_t a = 0; a < 2u; ++a) {
    const uintptr_t b = adcb((uint8_t)(a + 1u));
    WR32(b + ADC_JSQR_OFF, FVAL(ADC_JSQR_JL, 1u) | FVAL(ADC_JSQR_JEXTSEL, 8u) | FVAL(ADC_JSQR_JEXTEN, 1u) | FVAL(ADC_JSQR_JSQ1, chs[a][0]) | FVAL(ADC_JSQR_JSQ2, chs[a][1]));
    /* JL = 1 -> 2 conversions; JEXTSEL = 0b01000 = TIM1_TRGO2, JEXTEN = 01 rising [web ll_g4_adc.h LL_ADC_INJ_TRIG_EXT_TIM1_TRGO2 = JEXTSEL_3 | rising] */
    CLRB(b + ADC_CFGR2_OFF, ADC_CFGR2_JOVSE);                        /* no oversampling on the injected group */
    WR32(b + ADC_ISR_OFF, FMASK(ADC_ISR_JEOS) | FMASK(ADC_ISR_JEOC));
    SETB(b + ADC_CR_OFF, ADC_CR_JADSTART);                            /* arm: waits for the trigger */
  }
  return true;
}
void hw_adc_inj_irq(bool on) { if (on) SETB(CX_ADC1_BASE + ADC_IER_OFF, ADC_IER_JEOSIE); else CLRB(CX_ADC1_BASE + ADC_IER_OFF, ADC_IER_JEOSIE); }
bool hw_adc_inj_ready(void) { return (RD32(CX_ADC1_BASE + ADC_ISR_OFF) & FMASK(ADC_ISR_JEOS)) && (RD32(CX_ADC2_BASE + ADC_ISR_OFF) & FMASK(ADC_ISR_JEOS)); }
bool hw_adc_inj_get(uint16_t out[4]) {
  const uintptr_t b1 = CX_ADC1_BASE, b2 = CX_ADC2_BASE;
  if (!(RD32(b1 + ADC_ISR_OFF) & FMASK(ADC_ISR_JEOS)) || !(RD32(b2 + ADC_ISR_OFF) & FMASK(ADC_ISR_JEOS))) return false;
  out[0] = (uint16_t)RD32(b1 + ADC_JDR1_OFF); out[1] = (uint16_t)RD32(b1 + ADC_JDR2_OFF);
  out[2] = (uint16_t)RD32(b2 + ADC_JDR1_OFF); out[3] = (uint16_t)RD32(b2 + ADC_JDR2_OFF);
  WR32(b1 + ADC_ISR_OFF, FMASK(ADC_ISR_JEOS) | FMASK(ADC_ISR_JEOC)); WR32(b2 + ADC_ISR_OFF, FMASK(ADC_ISR_JEOS) | FMASK(ADC_ISR_JEOC));
  return true;
}
#endif
#else   /* G0: one ADC, channel selection by bit mask (CHSELR), 16x oversampling, CKMODE sync PCLK/4 */
bool hw_adc_init(void) {
#ifdef CX_ADC1_BASE
  if (!hw_periph_clock(HWC_ADC)) return false;
  const uintptr_t b = CX_ADC1_BASE;
  SETB(b + ADC_CR_OFF, ADC_CR_ADVREGEN);
  delay_cycles(HW_SYSCLK_HZ / 1000000u * 20u / 4u + 10u);            /* regulator start-up, same 20 us [web ll_g0_adc.h]: checked at bring-up */
  SETB(b + ADC_CR_OFF, ADC_CR_ADCAL);
  uint32_t n = 0; while ((RD32(b + ADC_CR_OFF) & FMASK(ADC_CR_ADCAL)) && n++ < HW_SPIN * 4u) { }
  if (n >= HW_SPIN * 4u) return false;
  WR32(b + ADC_CFGR2_OFF, FVAL(ADC_CFGR2_CKMODE, 2u) | FMASK(ADC_CFGR2_OVSE) | FVAL(ADC_CFGR2_OVSR, 3u) | FVAL(ADC_CFGR2_OVSS, 4u));   /* CKMODE = 0b10 = PCLK/4 [web ll_g0_adc.h LL_ADC_CLOCK_SYNC_PCLK_DIV4 = CKMODE_1] */
  WR32(b + ADC_SMPR_OFF, FVAL(ADC_SMPR_SMP1, 5u));                   /* 39.5 cycles [web ll_g0_adc.h LL_ADC_SAMPLINGTIME_39CYCLES_5 = SMP1_2 | SMP1_0] */
  WR32(b + ADC_ISR_OFF, FMASK(ADC_ISR_ADRDY));
  for (uint32_t k = 0; k < HW_SPIN; ++k) { if (!(RD32(b + ADC_CR_OFF) & FMASK(ADC_CR_ADEN))) SETB(b + ADC_CR_OFF, ADC_CR_ADEN); if (RD32(b + ADC_ISR_OFF) & FMASK(ADC_ISR_ADRDY)) return true; }
  return false;
#else
  return false;
#endif
}
bool hw_adc_read(uint8_t a, uint8_t ch, uint16_t *code) {
#ifdef CX_ADC1_BASE
  if (a != 1u || ch > 18u) return false;
  const uintptr_t b = CX_ADC1_BASE;
  WR32(b + ADC_CHSELR_OFF, 1u << ch);
  WR32(b + ADC_ISR_OFF, FMASK(ADC_ISR_EOC) | FMASK(ADC_ISR_EOS) | FMASK(ADC_ISR_CCRDY));
  SETB(b + ADC_CR_OFF, ADC_CR_ADSTART);
  uint32_t n = 0; while (!(RD32(b + ADC_ISR_OFF) & FMASK(ADC_ISR_EOC)) && n++ < HW_SPIN) { }
  if (n >= HW_SPIN) return false;
  *code = (uint16_t)(RD32(b + ADC_DR_OFF) & 0xFFFFu);
  return true;
#else
  (void)a; (void)ch; (void)code; return false;
#endif
}
#endif
