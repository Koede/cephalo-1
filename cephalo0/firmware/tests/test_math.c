#include <math.h>
#include "cx_test.h"
#include "cx/cx_math.h"
#include "cx/cx_crc.h"
#include "golden.h"
void run_math(void) {
  float maxs = 0, maxa = 0, maxt = 0, maxas = 0;
  for (int i = -2000; i <= 2000; ++i) {
    const float x = (float)i * 0.005f;
    float e = fabsf(cx_sinf(x) - sinf(x)); if (e > maxs) maxs = e;
    e = fabsf(cx_cosf(x) - cosf(x)); if (e > maxs) maxs = e;
  }
  for (int i = -1000; i <= 1000; ++i) { const float x = (float)i / 1000.0f; float e = fabsf(cx_asinf(x) - asinf(x)); if (e > maxas) maxas = e; }
  for (int i = 0; i < 20000; ++i) {
    const float y = (float)((int)(cxt_rand() % 2001) - 1000) / 100.0f, x = (float)((int)(cxt_rand() % 2001) - 1000) / 100.0f;
    float e = fabsf(cx_atan2f(y, x) - atan2f(y, x)); if (e > maxt) maxt = e;
  }
  (void)maxa;
  cxt_puts("  max err sin/cos "); cxt_putf(maxs); cxt_puts(" asin "); cxt_putf(maxas); cxt_puts(" atan2 "); cxt_putf(maxt); cxt_puts("\n");
  CHECK(maxs < 1.5e-4f); CHECK(maxas < 1.0e-4f); CHECK(maxt < 3.0e-4f);
  CHECK(cx_sqrtf(4.0f) == 2.0f); CHECK(cx_sqrtf(-1.0f) == 0.0f);
  /* the software square root of the Cortex-M0+ images (no FPU, no libm): against the C library over six decades, special values included */
  { float worst = 0.0f; uint32_t n_bad = 0;
    for (int i = 0; i < 30000; ++i) {
      const float x = (float)(cxt_rand() % 1000000u) * 1.0e-6f * (float)(1 << (int)(cxt_rand() % 21u)) * 1.0e-3f;       /* 1e-9 .. 1e3 */
      const float a = cx_sqrtf_soft(x), r = sqrtf(x), e = r > 0.0f ? fabsf(a - r) / r : fabsf(a - r);
      if (e > worst) worst = e;
      if (e > 2.0e-6f) n_bad++;
    }
    cxt_puts("  soft sqrt worst relative error "); cxt_putf(worst * 1.0e6f); cxt_puts(" e-6\n");
    CHECK(n_bad == 0u);
    CHECK(cx_sqrtf_soft(0.0f) == 0.0f); CHECK(cx_sqrtf_soft(-4.0f) == 0.0f); CHECK(cx_sqrtf_soft(1.0f) == 1.0f); CHECK(cx_sqrtf_soft(4.0f) == 2.0f); CHECK(cx_sqrtf_soft(2.25f) == 1.5f);
    CHECK(cx_sqrtf_soft(1.0e-30f) > 0.0f && cx_sqrtf_soft(1.0e30f) > 9.9e14f && cx_sqrtf_soft(1.0e30f) < 1.01e15f);
    CHECK(cx_sqrtf_soft(1.0f / 0.0f) > 1.0e38f && cx_sqrtf_soft(3.4028234e38f) > 1.8e19f && cx_sqrtf_soft(3.4028234e38f) < 1.9e19f);      /* infinity stays infinity, the largest float still works */
    CHECK(cx_sqrtf_soft(0.0f / 0.0f) == 0.0f); }
  CHECK(cx_wrap_pi(7.0f) < 3.2f && cx_wrap_pi(7.0f) > -3.2f); CHECK(cx_wrap_pi(1.0f / 0.0f) == 0.0f || cx_wrap_pi(1.0f / 0.0f) <= 3.2f);
  CHECK(cx_crc16((const uint8_t *)"123456789", 9) == GOLDEN_CRC_CHECK);
  CHECK(cx_crc32((const uint8_t *)"123456789", 9) == 0xCBF43926u);
  CHECK(cx_crc8_d5((const uint8_t *)"123456789", 9) == 0xBCu);   /* CRC-8 poly 0xD5 check value 0xBC [recall of the catalogue value] */
}
