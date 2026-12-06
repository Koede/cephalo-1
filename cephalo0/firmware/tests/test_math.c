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
  CHECK(cx_wrap_pi(7.0f) < 3.2f && cx_wrap_pi(7.0f) > -3.2f); CHECK(cx_wrap_pi(1.0f / 0.0f) == 0.0f || cx_wrap_pi(1.0f / 0.0f) <= 3.2f);
  CHECK(cx_crc16((const uint8_t *)"123456789", 9) == GOLDEN_CRC_CHECK);
  CHECK(cx_crc32((const uint8_t *)"123456789", 9) == 0xCBF43926u);
  CHECK(cx_crc8_d5((const uint8_t *)"123456789", 9) == 0xBCu);   /* CRC-8 poly 0xD5 check value 0xBC [recall of the catalogue value] */
}
