#include "hw_io.h"
#include "hw_i2c.h"
#include "hw_clock.h"
#include "hw_calc.h"
#include "../regs/i2c.h"
static const uintptr_t IB[HWI_COUNT] = { CX_I2C1_BASE,
#ifdef CX_I2C2_BASE
  CX_I2C2_BASE
#else
  0
#endif
};
static uint32_t g_t[HWI_COUNT];
bool hw_i2c_open(uint8_t i, uint32_t hz) {
  if (i >= HWI_COUNT || IB[i] == 0u || !hw_periph_clock(i == 0u ? HWC_I2C1 : HWC_I2C2)) return false;
  hw_i2c_t t; if (!hw_i2c_timing(HW_PCLK1_HZ, hz, &t)) return false;               /* kernel clock = PCLK1 (I2CxSEL = 00 [web hal_g4_rcc_ex.h RCC_I2C1CLKSOURCE_PCLK1 = 0]) */
  const uintptr_t b = IB[i]; g_t[i] = t.timingr;
  CLRB(b + I2C_CR1_OFF, I2C_CR1_PE);
  WR32(b + I2C_TIMINGR_OFF, t.timingr);
  SETB(b + I2C_CR1_OFF, I2C_CR1_PE);
  return true;
}
uint32_t hw_i2c_timingr(uint8_t i) { return i < HWI_COUNT ? g_t[i] : 0u; }
static bool wait_isr(uintptr_t b, uint32_t m) {
  for (uint32_t k = 0; k < HW_SPIN; ++k) {
    const uint32_t s = RD32(b + I2C_ISR_OFF);
    if (s & m) return true;
    if (s & (FMASK(I2C_ISR_NACKF) | FMASK(I2C_ISR_BERR) | FMASK(I2C_ISR_ARLO))) return false;
  }
  return false;
}
static void clear_all(uintptr_t b) { WR32(b + I2C_ICR_OFF, FMASK(I2C_ICR_NACKCF) | FMASK(I2C_ICR_STOPCF) | FMASK(I2C_ICR_BERRCF) | FMASK(I2C_ICR_ARLOCF) | FMASK(I2C_ICR_OVRCF)); }
static void cr2(uintptr_t b, uint8_t a7, uint32_t nbytes, bool read, bool autoend, bool start) {
  WR32(b + I2C_CR2_OFF, FVAL(I2C_CR2_SADD, (uint32_t)a7 << 1) | FVAL(I2C_CR2_NBYTES, nbytes) | (read ? FMASK(I2C_CR2_RD_WRN) : 0u) | (autoend ? FMASK(I2C_CR2_AUTOEND) : 0u) | (start ? FMASK(I2C_CR2_START) : 0u));
}
static bool finish(uintptr_t b, bool ok) {
  if (ok) { ok = wait_isr(b, FMASK(I2C_ISR_STOPF)); }
  else { SETB(b + I2C_CR2_OFF, I2C_CR2_STOP); }
  clear_all(b);
  return ok;
}
bool hw_i2c_write_reg(uint8_t i, uint8_t a7, uint16_t reg, bool r16, const uint8_t *d, uint16_t n) {
  if (i >= HWI_COUNT || IB[i] == 0u || n > 250u) return false;
  const uintptr_t b = IB[i]; const uint32_t hdr = r16 ? 2u : 1u;
  clear_all(b);
  cr2(b, a7, hdr + n, false, true, true);
  bool ok = true;
  for (uint32_t k = 0; ok && k < hdr + n; ++k) {
    ok = wait_isr(b, FMASK(I2C_ISR_TXIS));
    if (ok) { uint8_t v; if (r16) v = k == 0u ? (uint8_t)(reg >> 8) : (k == 1u ? (uint8_t)reg : d[k - 2u]); else v = k == 0u ? (uint8_t)reg : d[k - 1u]; WR32(b + I2C_TXDR_OFF, v); }
  }
  return finish(b, ok);
}
bool hw_i2c_read_reg(uint8_t i, uint8_t a7, uint16_t reg, bool r16, uint8_t *d, uint16_t n) {
  if (i >= HWI_COUNT || IB[i] == 0u || n == 0u || n > 250u) return false;
  const uintptr_t b = IB[i]; const uint32_t hdr = r16 ? 2u : 1u;
  clear_all(b);
  cr2(b, a7, hdr, false, false, true);                                              /* write the register index, no stop (repeated start) */
  bool ok = true;
  for (uint32_t k = 0; ok && k < hdr; ++k) { ok = wait_isr(b, FMASK(I2C_ISR_TXIS)); if (ok) WR32(b + I2C_TXDR_OFF, r16 ? (k == 0u ? (uint8_t)(reg >> 8) : (uint8_t)reg) : (uint8_t)reg); }
  if (ok) ok = wait_isr(b, FMASK(I2C_ISR_TC));
  if (!ok) return finish(b, false);
  cr2(b, a7, n, true, true, true);                                                  /* restart, read n bytes, stop after the last */
  for (uint16_t k = 0; ok && k < n; ++k) { ok = wait_isr(b, FMASK(I2C_ISR_RXNE)); if (ok) d[k] = (uint8_t)RD32(b + I2C_RXDR_OFF); }
  return finish(b, ok);
}
