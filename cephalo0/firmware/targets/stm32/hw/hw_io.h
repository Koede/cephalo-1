/* Register access for the STM32 layer.  UNTESTED ON SILICON.
   On the target RD32/WR32 are volatile accesses.  With CX_REGMODEL (host tests, tests/regmodel.c) they call a register-level model instead, so the same driver source runs against a model of the peripherals.
   Field helpers use the generated register headers: FMASK(USART_CR1_UE), FVAL(RCC_PLLCFGR_PLLN, 85), SETB, CLRB, MODF. */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "../hw_dev.h"
#ifdef CX_REGMODEL
uint32_t cxm_rd32(uintptr_t a);
void cxm_wr32(uintptr_t a, uint32_t v);
uint8_t cxm_rd8(uintptr_t a);
void cxm_wr8(uintptr_t a, uint8_t v);
void cxm_irq_pend(int irq);
#define RD32(a) cxm_rd32((uintptr_t)(a))
#define WR32(a, v) cxm_wr32((uintptr_t)(a), (uint32_t)(v))
#define RD8(a) cxm_rd8((uintptr_t)(a))
#define WR8(a, v) cxm_wr8((uintptr_t)(a), (uint8_t)(v))
#else
#define RD32(a) (*(volatile uint32_t *)(uintptr_t)(a))
#define WR32(a, v) (*(volatile uint32_t *)(uintptr_t)(a) = (uint32_t)(v))
#define RD8(a) (*(volatile uint8_t *)(uintptr_t)(a))
#define WR8(a, v) (*(volatile uint8_t *)(uintptr_t)(a) = (uint8_t)(v))
#endif
#define FMASK(F) ((uint32_t)(F##_Msk))
#define FVAL(F, v) ((((uint32_t)(v)) << (F##_Pos)) & FMASK(F))      /* v uses the lowest bits of the field (the split fields OC1M, MMS take their upper bit separately) */
#define FGET(x, F) (((uint32_t)(x) & FMASK(F)) >> (F##_Pos))
#define SETB(a, F) WR32((a), RD32(a) | FMASK(F))
#define CLRB(a, F) WR32((a), RD32(a) & ~FMASK(F))
#define MODF(a, F, v) WR32((a), (RD32(a) & ~FMASK(F)) | FVAL(F, v))
#define HW_SPIN 200000u     /* bounded wait: iterations, not time (a stuck flag must not hang the loop) */
