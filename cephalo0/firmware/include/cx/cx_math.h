/* Small deterministic math: the same code runs on the host and on the target, so host tests mean something.  Table sine, polynomial asin and atan2.
   Max errors are measured in tests/test_math.c against libm on the host. */
#pragma once
#include "cx_types.h"
float cx_sqrtf(float x);
float cx_sqrtf_soft(float x);                        /* the software version the Cortex-M0+ images use; exposed for the tests */
void cx_sincos_turns16(uint16_t phase, float *s, float *c);   /* phase 65536 = 2 pi */
float cx_sinf(float rad);
float cx_cosf(float rad);
float cx_asinf(float x);                                        /* x clamped to [-1, 1] */
float cx_atan2f(float y, float x);
float cx_wrap_pi(float a);
float cx_logf(float x);                                         /* natural log, x > 0, |error| < 2e-5 */
float cx_ntc_celsius(uint16_t code12, float beta);              /* 10 k pull-up, 10 k NTC to ground, B constant [recall 3380]; clamps the code to 1..4094 */
