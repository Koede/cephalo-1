#include "cx/cx_math.h"
#include "cx/cx_sintab.h"

/* software square root for cores without an FPU (Cortex-M0+: the builtin would call libm, which the images do not link): exponent halving start value, then three Newton steps.  Compiled everywhere so that the host tests can check it. */
float cx_sqrtf_soft(float x) {
  if (!(x > 0.0f)) return 0.0f;                                  /* zero, negative and NaN give 0 like the host version */
  if (x > 3.4028234e38f) return x;                               /* infinity stays infinity (Newton's step would give NaN) */
  union { float f; uint32_t u; } v; v.f = x; v.u = 0x1FBD1DF5u + (v.u >> 1);
  float y = v.f;
  y = 0.5f * (y + x / y); y = 0.5f * (y + x / y); y = 0.5f * (y + x / y);
  return y;
}
#ifdef CX_CORTEX_M0P
float cx_sqrtf(float x) { return cx_sqrtf_soft(x); }
#else
float cx_sqrtf(float x) { return x > 0.0f ? __builtin_sqrtf(x) : 0.0f; }
#endif

void cx_sincos_turns16(uint16_t ph, float *s, float *c) {
  const uint32_t i = (uint32_t)(ph >> 8), f = (uint32_t)(ph & 0xFFu);
  const float ff = (float)f * (1.0f / 256.0f);
  const float s0 = CX_SIN_TAB[i], s1 = CX_SIN_TAB[i + 1u];
  *s = s0 + (s1 - s0) * ff;
  const uint32_t j = (i + 64u) & 255u;
  const float c0 = CX_SIN_TAB[j], c1 = CX_SIN_TAB[j + 1u];
  *c = c0 + (c1 - c0) * ff;
}

float cx_wrap_pi(float a) {
  /* bounded loops: a finite input far from the range is clamped first so that the loop count is bounded */
  if (!(a == a)) return 0.0f;
  a = cx_clampf(a, -100.0f, 100.0f);
  while (a > CX_PI_F) a -= CX_TWO_PI_F;
  while (a < -CX_PI_F) a += CX_TWO_PI_F;
  return a;
}

float cx_sinf(float rad) {
  float t = cx_wrap_pi(rad) * (1.0f / CX_TWO_PI_F);   /* -0.5 .. 0.5 turns */
  if (t < 0.0f) t += 1.0f;
  const uint16_t ph = (uint16_t)((uint32_t)(t * 65536.0f) & 0xFFFFu);
  float s, c; cx_sincos_turns16(ph, &s, &c); (void)c; return s;
}
float cx_cosf(float rad) { return cx_sinf(rad + 0.5f * CX_PI_F); }

float cx_asinf(float x) {
  /* Abramowitz and Stegun 4.4.45 [recall of the published polynomial], |error| < 6.8e-5 rad */
  const float ax = cx_clampf(cx_absf(x), 0.0f, 1.0f);
  const float p = 1.5707288f + ax * (-0.2121144f + ax * (0.0742610f + ax * (-0.0187293f)));
  const float r = 1.5707963f - cx_sqrtf(1.0f - ax) * p;
  return x < 0.0f ? -r : r;
}

float cx_atan2f(float y, float x) {
  /* minimax atan on [0,1], |error| < 1e-4 rad [recall of a common approximation] */
  const float ax = cx_absf(x), ay = cx_absf(y);
  if (ax == 0.0f && ay == 0.0f) return 0.0f;
  const bool swap = ay > ax;
  const float a = swap ? ax / ay : ay / ax;
  const float s = a * a;
  float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
  if (swap) r = 1.5707963f - r;
  if (x < 0.0f) r = CX_PI_F - r;
  return y < 0.0f ? -r : r;
}

float cx_logf(float x) {
  if (!(x > 0.0f)) return -87.0f;
  union { float f; uint32_t u; } c; c.f = x;
  const int e = (int)((c.u >> 23) & 0xFFu) - 127;
  c.u = (c.u & 0x007FFFFFu) | 0x3F800000u;           /* mantissa in [1, 2) */
  float m = c.f;
  float ee = (float)e;
  if (m > 1.41421356f) { m *= 0.5f; ee += 1.0f; }    /* m in [0.707, 1.414] */
  const float t = (m - 1.0f) / (m + 1.0f), t2 = t * t;
  const float ln_m = 2.0f * t * (1.0f + t2 * (0.33333333f + t2 * (0.2f + t2 * (0.14285714f + t2 * 0.11111111f))));
  return ee * 0.69314718f + ln_m;
}
float cx_ntc_celsius(uint16_t code, float beta) {
  const float c = (float)(code < 1u ? 1u : (code > 4094u ? 4094u : code));
  const float r_ratio = c / (4096.0f - c);            /* R_ntc / 10 k */
  const float inv_t = 1.0f / 298.15f + cx_logf(r_ratio) / beta;
  return 1.0f / inv_t - 273.15f;
}
