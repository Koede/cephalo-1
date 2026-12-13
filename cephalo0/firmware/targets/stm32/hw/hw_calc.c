#include "hw_calc.h"
uint32_t hw_usart_brr(uint32_t fck, uint32_t baud, bool lpuart, int32_t *err_ppm) {
  if (baud == 0u || fck == 0u) return 0u;
  uint64_t div, got;
  if (lpuart) {
    div = (((uint64_t)fck << 8) + baud / 2u) / baud;
    if (div < 0x300u || div > 0xFFFFFu) return 0u;
    got = ((uint64_t)fck << 8) / div;                                 /* baud = 256 * fck / BRR */
  } else {
    div = ((uint64_t)fck + baud / 2u) / baud;
    if (div < 16u || div > 0xFFFFu) return 0u;
    got = (uint64_t)fck / div;
  }
  if (err_ppm) *err_ppm = (int32_t)(((int64_t)got - (int64_t)baud) * 1000000 / (int64_t)baud);
  return (uint32_t)div;
}
/* ST's macro, step for step: DTS period in ps, then four ranges */
static uint64_t dts_ps(uint32_t tim_hz) { return (uint64_t)1000000000000u / tim_hz; }
uint8_t hw_dtg(uint32_t tim_hz, uint32_t ns) {
  const uint64_t t = (uint64_t)ns * 1000u, d = dts_ps(tim_hz);
  if (t < (uint64_t)(0x7Fu + 1u) * d) return (uint8_t)((t / d) & 0x7Fu);
  if (t < (uint64_t)(64u + (0x3Fu + 1u)) * 2u * d) return (uint8_t)(0x80u | (((uint8_t)((uint8_t)((t / d) >> 1) - (uint8_t)64)) & 0x3Fu));
  if (t < (uint64_t)(32u + (0x1Fu + 1u)) * 8u * d) return (uint8_t)(0xC0u | (((uint8_t)((uint8_t)((t / d) >> 3) - (uint8_t)32)) & 0x1Fu));
  if (t < (uint64_t)(32u + (0x1Fu + 1u)) * 16u * d) return (uint8_t)(0xE0u | (((uint8_t)((uint8_t)((t / d) >> 4) - (uint8_t)32)) & 0x1Fu));
  return 0u;
}
uint32_t hw_dtg_ps(uint32_t tim_hz, uint8_t g) {
  const uint64_t d = dts_ps(tim_hz); uint64_t n;
  if ((g & 0x80u) == 0u) n = g;
  else if ((g & 0x40u) == 0u) n = (uint64_t)(64u + (g & 0x3Fu)) * 2u;
  else if ((g & 0x20u) == 0u) n = (uint64_t)(32u + (g & 0x1Fu)) * 8u;
  else n = (uint64_t)(32u + (g & 0x1Fu)) * 16u;
  return (uint32_t)(n * d);
}
bool hw_can_timing(uint32_t kernel_hz, uint32_t rate_hz, uint16_t sp_permille, bool dp, hw_can_bt *o) {
  const uint32_t pmax = dp ? 32u : 512u, s1max = dp ? 32u : 256u, s2max = dp ? 16u : 128u, jmax = dp ? 16u : 128u;
  bool have = false; hw_can_bt best = { 0, 0, 0, 0, 0, 0, 0, 0 }; uint64_t best_err = ~0ull;
  for (uint32_t p = 1u; p <= pmax; ++p) {
    const uint64_t n = ((uint64_t)kernel_hz + (uint64_t)p * rate_hz / 2u) / ((uint64_t)p * rate_hz);   /* time quanta per bit, rounded */
    if (n < 4u || n > 1u + s1max + s2max) continue;
    uint32_t s2 = (uint32_t)((n * (1000u - sp_permille) + 500u) / 1000u); if (s2 < 1u) s2 = 1u; if (s2 > s2max) s2 = s2max;
    if (n - 1u - s2 < 1u || n - 1u - s2 > s1max) continue;
    const uint64_t got = (uint64_t)kernel_hz / (p * n);
    const uint64_t err = got > rate_hz ? got - rate_hz : rate_hz - got;
    if (!have || err < best_err) { have = true; best_err = err; best.presc = (uint16_t)p; best.tq_per_bit = (uint32_t)n; best.seg2 = (uint16_t)s2; best.seg1 = (uint16_t)(n - 1u - s2); best.sjw = (uint16_t)(s2 < jmax ? s2 : jmax);
      best.rate_hz = (uint32_t)got; best.err_ppm = (int32_t)(((int64_t)got - (int64_t)rate_hz) * 1000000 / (int64_t)rate_hz); best.sp_permille = (uint16_t)((1000u * (n - s2)) / n); }
  }
  if (!have) return false;
  *o = best; return true;
}
bool hw_i2c_timing(uint32_t clk, uint32_t scl, hw_i2c_t *o) {
  /* minimum times in ns (I2C-bus specification): standard mode 100 kHz: tLOW 4700, tHIGH 4000, tSU;DAT 250, tr max 1000; fast mode 400 kHz: tLOW 1300, tHIGH 600, tSU;DAT 100, tr max 300 */
  const bool fast = scl > 100000u;
  const uint32_t tlow = fast ? 1300u : 4700u, thigh = fast ? 600u : 4000u, tsu = fast ? 100u : 250u, tr = fast ? 300u : 1000u, tf = 300u;
  const uint32_t tsync_ns = 130u + 2u * (1000000000u / clk) + 1u;                 /* analog filter ~130 ns (DS: 50..260 ns, recall) + 2 kernel clocks of synchronisation */
  const uint32_t period_ns = 1000000000u / scl;
  for (uint32_t p = 0u; p < 16u; ++p) {
    const uint64_t tp_ps = (uint64_t)(p + 1u) * 1000000000000u / clk;               /* tPRESC in ps */
    /* low and high counts: the minimum, then spread the rest of the period (period - sync delays - tr - tf) so that the clock is close to scl_hz */
    uint64_t lo = ((uint64_t)tlow * 1000u + tp_ps - 1u) / tp_ps, hi = ((uint64_t)thigh * 1000u + tp_ps - 1u) / tp_ps;
    const int64_t total_ns = (int64_t)period_ns - (int64_t)tsync_ns - (int64_t)tr - (int64_t)tf;
    const int64_t total = total_ns > 0 ? (int64_t)((uint64_t)total_ns * 1000u / tp_ps) : 0;
    if ((int64_t)(lo + hi) < total) { const int64_t extra = total - (int64_t)(lo + hi); lo += (uint64_t)(extra * 6 / 10); hi += (uint64_t)(extra - extra * 6 / 10); }
    if (lo > 256u || hi > 256u || lo < 1u || hi < 1u) continue;
    uint64_t scldel = (((uint64_t)(tr + tsu)) * 1000u + tp_ps - 1u) / tp_ps; if (scldel < 1u) scldel = 1u; scldel -= 1u;   /* tSCLDEL = (SCLDEL+1) tPRESC >= tr + tSU;DAT */
    if (scldel > 15u) continue;
    uint64_t sdadel = (((uint64_t)tf) * 1000u + tp_ps - 1u) / tp_ps; if (sdadel > 15u) sdadel = 15u;                          /* hold: >= tf, more than the 0 ns the spec needs, less than the 3.45 us it allows */
    o->presc = (uint8_t)p; o->scldel = (uint8_t)scldel; o->sdadel = (uint8_t)sdadel; o->sclh = (uint8_t)(hi - 1u); o->scll = (uint8_t)(lo - 1u);
    o->timingr = ((uint32_t)p << 28) | ((uint32_t)scldel << 20) | ((uint32_t)sdadel << 16) | ((uint32_t)(hi - 1u) << 8) | (uint32_t)(lo - 1u);
    const uint64_t t_scl_ps = (lo + hi) * tp_ps + (uint64_t)(tsync_ns + tr + tf) * 1000u;
    o->scl_hz = (uint32_t)(1000000000000ull / t_scl_ps);
    return true;
  }
  return false;
}
uint8_t hw_spi_br(uint32_t pclk, uint32_t max_hz) { for (uint8_t br = 0; br < 7u; ++br) if ((pclk >> (br + 1u)) <= max_hz) return br; return 7u; }
uint32_t hw_spi_hz(uint32_t pclk, uint8_t br) { return pclk >> (br + 1u); }
bool hw_pll_ok(bool g4, uint32_t src, uint32_t m, uint32_t n) {
  if (m == 0u) return false;
  const uint32_t vin = src / m, vout = vin * n;
  if (g4) return vin >= 2660000u && vin <= 16000000u && vout >= 64000000u && vout <= 344000000u && n >= 8u && n <= 127u;
  return vin >= 4000000u && vin <= 8000000u && vout >= 64000000u && vout <= 344000000u && n >= 8u && n <= 86u;
}
