/* Tests of the STM32 layer (targets/stm32): the register-level drivers and hal_stm32.c run unchanged against the register model of tests/regmodel.c.
   One executable per device and role (test_hw_g474 flight, test_hw_g431 ESC, test_hw_g071 rotor, test_hw_g031 sensor board).
   What this shows: init sequences follow ST's public order, the arithmetic (baud divisors, bit timing, dead time, TIMINGR, PLL) is right and agrees with ST's own macros, every pin gets its alternate function from the
   generated table, and the hal_t calls move the data the firmware expects.  What it does NOT show: anything about silicon, timing margins, electrical behaviour, errata.  UNTESTED ON SILICON. */
#define CX_WANT_PIN_TABLES 1
#include <string.h>
#include "cx_test.h"
#include "regmodel.h"
#include "st_ref_gen.h"
#include "cx/cx_hal.h"
#include "../targets/stm32/hw/hw_io.h"
#include "../targets/stm32/hw/hw_clock.h"
#include "../targets/stm32/hw/hw_calc.h"
#include "../targets/stm32/hw/hw_usart.h"
#include "../targets/stm32/hw/hw_spi.h"
#include "../targets/stm32/hw/hw_i2c.h"
#include "../targets/stm32/hw/hw_adc.h"
#include "../targets/stm32/hw/hw_tim.h"
#include "../targets/stm32/hw/hw_fdcan.h"
#include "../targets/stm32/regs/af_gen.h"
#include "../targets/stm32/regs/rcc.h"
#include "../targets/stm32/regs/sys.h"
#include "../targets/stm32/regs/gpio.h"
#include "../targets/stm32/regs/usart.h"
#include "../targets/stm32/regs/spi.h"
#include "../targets/stm32/regs/i2c.h"
#include "../targets/stm32/regs/adc.h"
#include "../targets/stm32/regs/tim.h"
#include "../targets/stm32/regs/fdcan.h"
#include "../targets/stm32/regs/irq_dev.h"

#if defined(CX_TARGET_FLIGHT)
#define PINS CX_PINS_FC
#define AFT CX_AF_FC
#define NPINS CXP_FC_COUNT
#elif defined(CX_TARGET_ESC)
#define PINS CX_PINS_ESC
#define AFT CX_AF_ESC
#define NPINS CXP_ESC_COUNT
#elif defined(CX_TARGET_SENSOR)
#define PINS CX_PINS_SB
#define AFT CX_AF_SB
#define NPINS CXP_SB_COUNT
#else
#define PINS CX_PINS_RO
#define AFT CX_AF_RO
#define NPINS CXP_RO_COUNT
#endif
extern uint32_t g_hal_init_fail, g_hal_unimplemented;
void hal_target_init(void);
void SysTick_Handler(void);
#if CX_FAM_G4
void USART1_IRQHandler(void); void USART2_IRQHandler(void); void USART3_IRQHandler(void); void UART4_IRQHandler(void); void LPUART1_IRQHandler(void);
#if defined(CX_DEV_G474)
void UART5_IRQHandler(void);
#endif
#elif defined(CX_DEV_G071)
void USART1_IRQHandler(void); void USART2_IRQHandler(void); void USART3_4_LPUART1_IRQHandler(void);
#else
void USART1_IRQHandler(void); void USART2_IRQHandler(void); void LPUART1_IRQHandler(void);
#endif

#define UNUSED __attribute__((unused))
static hal_t H;
static void viol_report(const char *where) {
  if (cxm.violations) { cxt_puts("  model violation ("); cxt_puts(where); cxt_puts("): "); cxt_puts(cxm.last_violation); cxt_puts("\n"); }
}
#define NOVIOL(where) do { viol_report(where); CHECK(cxm.violations == 0u); } while (0)
static void fresh(void) { cxm_reset(); g_hal_init_fail = 0; g_hal_unimplemented = 0; }
static void boot(void) { fresh(); hal_target_init(); }
static uint32_t pk(uintptr_t a) { return RD32(a); }

/* ---- which interrupt and handler belongs to which USART instance on this device (written independently of hal_stm32.c: from the CMSIS vector names) ---- */
UNUSED static int irq_of(int inst) {
  switch (inst) {
#if CX_FAM_G4
    case 0: return IRQN_USART1; case 1: return IRQN_USART2; case 2: return IRQN_USART3; case 3: return IRQN_UART4; case 5: return IRQN_LPUART1;
#if defined(CX_DEV_G474)
    case 4: return IRQN_UART5;
#endif
#elif defined(CX_DEV_G071)
    case 0: return IRQN_USART1; case 1: return IRQN_USART2; case 2: case 5: return IRQN_USART3_4_LPUART1;
#else
    case 0: return IRQN_USART1; case 1: return IRQN_USART2; case 5: return IRQN_LPUART1;
#endif
    default: return -1;
  }
}
UNUSED static void (*handler_of(int inst))(void) {
  switch (inst) {
#if CX_FAM_G4
    case 0: return USART1_IRQHandler; case 1: return USART2_IRQHandler; case 2: return USART3_IRQHandler; case 3: return UART4_IRQHandler; case 5: return LPUART1_IRQHandler;
#if defined(CX_DEV_G474)
    case 4: return UART5_IRQHandler;
#endif
#elif defined(CX_DEV_G071)
    case 0: return USART1_IRQHandler; case 1: return USART2_IRQHandler; case 2: case 5: return USART3_4_LPUART1_IRQHandler;
#else
    case 0: return USART1_IRQHandler; case 1: return USART2_IRQHandler; case 5: return LPUART1_IRQHandler;
#endif
    default: return 0;
  }
}
/* the interrupt controller: a USART interrupt runs its handler when the peripheral requests it and the NVIC has the line enabled */
UNUSED static void service(void) {
  for (int i = 0; i < 6; ++i) {
    const int q = irq_of(i); void (*f)(void) = handler_of(i);
    for (int g = 0; f && q >= 0 && g < 64 && cxm_usart_irq_pending(i) && cxm_irq_enabled(q); ++g) f();
  }
}
UNUSED static void run_us_service(uint32_t us) { for (uint32_t t = 0; t < us; ++t) { cxm_run_us(1); service(); } }

/* ---------------------------------------------------------------- 1. addresses ---------------------------------------------------------------- */
static void test_addresses(void) {
  cxt_puts("1 register addresses against the textbook memory map (literal values)\n");
  CHECK(CX_RCC_BASE == 0x40021000u); CHECK(CX_FLASH_BASE == 0x40022000u); CHECK(CX_IWDG_BASE == 0x40003000u); CHECK(CX_PWR_BASE == 0x40007000u);
  CHECK(CX_USART1_BASE == 0x40013800u); CHECK(CX_USART2_BASE == 0x40004400u); CHECK(CX_SPI1_BASE == 0x40013000u); CHECK(CX_SPI2_BASE == 0x40003800u);
  CHECK(CX_I2C1_BASE == 0x40005400u); CHECK(CX_TIM1_BASE == 0x40012C00u); CHECK(CX_TIM3_BASE == 0x40000400u);
#if CX_FAM_G4
  CHECK(CX_GPIOA_BASE == 0x48000000u); CHECK(CX_GPIOB_BASE == 0x48000400u); CHECK(CX_ADC1_BASE == 0x50000000u); CHECK(CX_ADC2_BASE == 0x50000100u);
  CHECK(CX_FDCAN1_BASE == 0x40006400u); CHECK(CX_FDCAN_CONFIG_BASE == 0x40006500u); CHECK(CX_SRAMCAN_BASE == 0x4000A400u);
  CHECK(CX_USART3_BASE == 0x40004800u); CHECK(CX_UART4_BASE == 0x40004C00u); CHECK(CX_LPUART1_BASE == 0x40008000u); CHECK(CX_TIM2_BASE == 0x40000000u); CHECK(CX_SPI3_BASE == 0x40003C00u);
#else
  CHECK(CX_GPIOA_BASE == 0x50000000u); CHECK(CX_GPIOB_BASE == 0x50000400u); CHECK(CX_ADC1_BASE == 0x40012400u);
#endif
}

/* ---------------------------------------------------------------- 2. arithmetic ---------------------------------------------------------------- */
static void test_calc(void) {
  cxt_puts("2 arithmetic: baud divisors, dead time against ST's macro, CAN bit timing, I2C timing, SPI divider, PLL limits\n");
  /* USART baud divisor: 16x oversampling BRR = round(fck / baud); error computed here with floating point */
  static const uint32_t fcks[3] = { 170000000u, 64000000u, 85000000u }, bauds[6] = { 1000000u, 420000u, 115200u, 9600u, 250000u, 2000000u };
  for (int a = 0; a < 3; ++a) for (int b = 0; b < 6; ++b) {
    int32_t e = 0; const uint32_t brr = hw_usart_brr(fcks[a], bauds[b], false, &e);
    const double div = (double)fcks[a] / (double)bauds[b], r = (double)(uint32_t)(div + 0.5);
    CHECK(brr == (uint32_t)r);
    const double got = (double)fcks[a] / r, err = (got - (double)bauds[b]) / (double)bauds[b] * 1e6;
    { const double tol = 1e6 / (double)bauds[b] + 2.0; CHECK(err - (double)e < tol && (double)e - err < tol); }       /* the driver divides integers: up to one baud of difference */
    CHECK(e < 20000 && e > -20000);                                                          /* every baud rate used stays within 2 % */
  }
  { int32_t e; CHECK(hw_usart_brr(170000000u, 1000000u, false, &e) == 170u && e == 0); CHECK(hw_usart_brr(64000000u, 1000000u, false, &e) == 64u && e == 0);
    CHECK(hw_usart_brr(64000000u, 420000u, false, &e) == 152u); CHECK(e > -4000 && e < 4000);                  /* 64 MHz / 152 = 421 053 baud (+0.25 %) */
    CHECK(hw_usart_brr(170000000u, 20000000u, false, &e) == 0u);                              /* BRR < 16 is not allowed */
    CHECK(hw_usart_brr(170000000u, 0u, false, &e) == 0u);
    CHECK(hw_usart_brr(170000000u, 1000000u, true, &e) == 43520u && e == 0);                  /* LPUART: 256 * 170e6 / 1e6 */
    CHECK(hw_usart_brr(170000000u, 100000000u, true, &e) == 0u);                              /* below 0x300 */ }
  /* dead time: our encoder against ST's __LL_TIM_CALC_DEADTIME for every nanosecond up to the longest range, at the timer clocks of the G4 and the G0 */
  static const uint32_t tclks[3] = { 170000000u, 64000000u, 85000000u };
  uint32_t mism = 0, over = 0, ranges[4] = { 0, 0, 0, 0 };
  for (int c = 0; c < 3; ++c) for (uint32_t ns = 0; ns <= 6000u; ++ns) {
    const uint8_t mine = hw_dtg(tclks[c], ns), st = (uint8_t)__LL_TIM_CALC_DEADTIME(tclks[c], LL_TIM_CLOCKDIVISION_DIV1, ns);
    if (mine != st) mism++;
    if (c == 0 && st != 0u) ranges[(st & 0x80u) == 0u ? 0 : ((st & 0x40u) == 0u ? 1 : ((st & 0x20u) == 0u ? 2 : 3))]++;
    if (st != 0u && hw_dtg_ps(tclks[c], mine) > (uint64_t)ns * 1000u) over++;                  /* the dead time made never exceeds the request */
  }
  CHECK(mism == 0u); CHECK(over == 0u);
  CHECK(ranges[0] > 0u && ranges[1] > 0u && ranges[2] > 0u && ranges[3] > 0u);                  /* all four DTG ranges were exercised */
  CHECK(hw_dtg(170000000u, 500u) == 85u); CHECK(hw_dtg_ps(170000000u, 85u) == 499970u);         /* 85 x 5.882 ns */
  CHECK(hw_dtg(170000000u, 1000u) == (uint8_t)__LL_TIM_CALC_DEADTIME(170000000u, LL_TIM_CLOCKDIVISION_DIV1, 1000u));
  CHECK(hw_dtg(170000000u, 100000u) == 0u);                                                     /* too long: ST returns 0 too */
  /* CAN FD bit timing: nominal 1 Mbit/s and data 4 Mbit/s at the 85 MHz kernel clock, with the exact alternatives */
  static const uint32_t kern[3] = { 85000000u, 160000000u, 80000000u }, rates[6] = { 1000000u, 4000000u, 5000000u, 2000000u, 500000u, 8000000u };
  for (int k = 0; k < 3; ++k) for (int r = 0; r < 6; ++r) for (int dp = 0; dp < 2; ++dp) {
    hw_can_bt t; if (!hw_can_timing(kern[k], rates[r], dp ? 750u : 800u, dp != 0, &t)) continue;
    CHECK(t.presc >= 1u && t.seg1 >= 1u && t.seg2 >= 1u && t.sjw >= 1u && t.sjw <= t.seg2);
    if (dp) CHECK(t.presc <= 32u && t.seg1 <= 32u && t.seg2 <= 16u && t.sjw <= 16u); else CHECK(t.presc <= 512u && t.seg1 <= 256u && t.seg2 <= 128u && t.sjw <= 128u);
    CHECK(t.tq_per_bit == 1u + t.seg1 + t.seg2);
    CHECK(t.rate_hz == kern[k] / ((uint32_t)t.presc * t.tq_per_bit));
    const int sp = (int)t.sp_permille - (dp ? 750 : 800), spt = (int)(1000u / t.tq_per_bit) + 20; CHECK(sp < spt && sp > -spt);      /* within one time quantum */
    const double e = ((double)t.rate_hz - (double)rates[r]) / (double)rates[r] * 1e6; CHECK(e - (double)t.err_ppm < 2.0 && (double)t.err_ppm - e < 2.0);
  }
  { hw_can_bt n, d, d5;
    CHECK(hw_can_timing(85000000u, 1000000u, 800u, false, &n) && n.rate_hz == 1000000u && n.err_ppm == 0);
    CHECK(hw_can_timing(85000000u, 4000000u, 750u, true, &d) && d.rate_hz == 4047619u && d.err_ppm > 11000 && d.err_ppm < 12500);       /* 85 MHz / 21 tq: +1.19 % */
    CHECK(hw_can_timing(85000000u, 5000000u, 750u, true, &d5) && d5.rate_hz == 5000000u && d5.err_ppm == 0);                            /* 5 Mbit/s is exact */
    CHECK(hw_can_timing(160000000u, 1000000u, 800u, false, &n) && n.err_ppm == 0 && hw_can_timing(160000000u, 4000000u, 750u, true, &d) && d.err_ppm == 0);   /* 160 MHz: both exact */ }
  /* I2C TIMINGR: decode the register and check the minimum times of the I2C-bus specification */
  static const uint32_t i2c_clk[2] = { 170000000u, 64000000u }, i2c_hz[2] = { 100000u, 400000u };
  for (int c = 0; c < 2; ++c) for (int f = 0; f < 2; ++f) {
    hw_i2c_t t; CHECK(hw_i2c_timing(i2c_clk[c], i2c_hz[f], &t));
    const uint32_t reg = t.timingr, presc = reg >> 28, scldel = (reg >> 20) & 15u, sdadel = (reg >> 16) & 15u, sclh = (reg >> 8) & 255u, scll = reg & 255u;
    CHECK(presc == t.presc && scldel == t.scldel && sdadel == t.sdadel && sclh == t.sclh && scll == t.scll);
    const double tp = (double)(presc + 1u) * 1e9 / (double)i2c_clk[c];                            /* tPRESC in ns */
    const double tlow = (double)(scll + 1u) * tp, thigh = (double)(sclh + 1u) * tp, tsc = (double)(scldel + 1u) * tp, tsd = (double)sdadel * tp;
    CHECK(tlow >= (f ? 1300.0 : 4700.0)); CHECK(thigh >= (f ? 600.0 : 4000.0));
    CHECK(tsc >= (f ? 300.0 + 100.0 : 1000.0 + 250.0));                                           /* tr + tSU;DAT: data set-up after the SCL edge */
    CHECK(tsd >= 0.0 && tsd < 3450.0);                                                            /* hold time: below the 3.45 us the standard mode allows */
    CHECK(t.scl_hz <= i2c_hz[f] + i2c_hz[f] / 50u && t.scl_hz >= i2c_hz[f] * 3u / 4u);
  }
  /* SPI divider: the fastest clock not above the limit of the device */
  CHECK(hw_spi_br(170000000u, 10000000u) == 4u && hw_spi_hz(170000000u, 4u) == 5312500u);
  CHECK(hw_spi_br(64000000u, 10000000u) == 2u && hw_spi_hz(64000000u, 2u) == 8000000u);
  CHECK(hw_spi_br(64000000u, 2000000u) == 4u && hw_spi_hz(64000000u, 4u) == 2000000u);
  for (uint32_t m = 100000u; m < 30000000u; m += 137001u) { const uint8_t br = hw_spi_br(64000000u, m); CHECK(hw_spi_hz(64000000u, br) <= m || br == 7u); if (br > 0u) CHECK(hw_spi_hz(64000000u, (uint8_t)(br - 1u)) > m); }
  /* PLL limits against the constants ST's LL code uses (copied by the generator) */
  uint32_t pm = 0;
  for (uint32_t src = 8000000u; src <= 16000000u; src += 8000000u) for (uint32_t m = 1; m <= 16; ++m) for (uint32_t n = 1; n <= 130; ++n) {
    const uint32_t vin = src / m, vout = vin * n;
    const bool g4 = vin >= ST_G4_PLLVCO_INPUT_MIN && vin <= ST_G4_PLLVCO_INPUT_MAX && vout >= ST_G4_PLLVCO_OUTPUT_MIN && vout <= ST_G4_PLLVCO_OUTPUT_MAX && n >= 8u && n <= 127u;
    const bool g0 = vin >= ST_G0_PLLVCO_INPUT_MIN && vin <= ST_G0_PLLVCO_INPUT_MAX && vout >= ST_G0_PLLVCO_OUTPUT_MIN && vout <= ST_G0_PLLVCO_OUTPUT_MAX && n >= 8u && n <= 86u;
    if (hw_pll_ok(true, src, m, n) != g4) pm++;
    if (hw_pll_ok(false, src, m, n) != g0) pm++;
  }
  CHECK(pm == 0u);
  CHECK(hw_pll_ok(true, 8000000u, 2u, 85u) && hw_pll_ok(false, 16000000u, 2u, 16u) && !hw_pll_ok(true, 8000000u, 2u, 100u) && !hw_pll_ok(false, 16000000u, 1u, 16u));
}

/* ---------------------------------------------------------------- 3. clock bring-up ---------------------------------------------------------------- */
static int evi(uint32_t kind, int has_arg, uint32_t arg, int from) {
  for (int i = from; i < (int)cxm.nlog; ++i) if ((cxm.log[i] >> 24) == kind && (!has_arg || (cxm.log[i] & 0xFFFFFFu) == arg)) return i;
  return -1;
}
static void test_clock(void) {
  cxt_puts("3 clock bring-up: order of operations, resulting frequencies, flash latency\n");
  fresh(); CHECK(hw_clock_init());
  NOVIOL("clock init");
  CHECK(cxm_sysclk_hz() == HW_SYSCLK_HZ);
#if CX_FAM_G4
  CHECK(cxm_sysclk_hz() == 170000000u);
  const uint32_t p = pk(CX_RCC_BASE + RCC_PLLCFGR_OFF);
  const uint32_t vco = 8000000u / (FGET(p, RCC_PLLCFGR_PLLM) + 1u) * FGET(p, RCC_PLLCFGR_PLLN);       /* 8 MHz / 2 * 85 = 340 MHz */
  CHECK(vco == 340000000u && vco >= ST_G4_PLLVCO_OUTPUT_MIN && vco <= ST_G4_PLLVCO_OUTPUT_MAX);
  CHECK(vco / ((FGET(p, RCC_PLLCFGR_PLLQ) + 1u) * 2u) == HW_FDCAN_KERNEL_HZ);                          /* PLLQ output feeds the FDCAN kernel */
  CHECK(FGET(pk(CX_RCC_BASE + RCC_CCIPR_OFF), RCC_CCIPR_FDCANSEL) == 1u && (p & FMASK(RCC_PLLCFGR_PLLQEN)));
  CHECK(FGET(pk(CX_FLASH_BASE + FLASH_ACR_OFF), FLASH_ACR_LATENCY) == 4u);                              /* 136 < HCLK <= 170 in boost mode: 4 wait states (ST LL) */
  CHECK(170000000u > ST_G4_SCALE1_LATENCY4_BOOST_FREQ && 170000000u <= ST_G4_SCALE1_LATENCY5_BOOST_FREQ);
  CHECK((pk(CX_PWR_BASE + PWR_CR5_OFF) & FMASK(PWR_CR5_R1MODE)) == 0u);                                  /* boost on */
  const int e_hse = evi(EV_HSEON, 0, 0, 0), e_cfg = evi(EV_PLLCFG, 0, 0, 0), e_on = evi(EV_PLLON, 0, 0, 0), e_lat = evi(EV_LATENCY, 1, 4u, 0), e_boost = evi(EV_BOOST, 0, 0, 0), e_sw = evi(EV_SWITCH, 0, 0, 0);
  const int e_h2 = evi(EV_HPRE, 1, 8u, 0), e_h1 = evi(EV_HPRE, 1, 0u, e_sw >= 0 ? e_sw : 0);
  CHECK(e_hse >= 0 && e_cfg >= 0 && e_on >= 0 && e_lat >= 0 && e_boost >= 0 && e_sw >= 0 && e_h2 >= 0 && e_h1 >= 0);
  CHECK(e_hse < e_on && e_cfg < e_on && e_on < e_sw && e_lat < e_sw && e_boost < e_sw && e_h2 < e_sw && e_sw < e_h1);       /* ST order: HSE, PLL set-up, PLL on, boost, wait states, AHB /2, switch, AHB /1 */
  CHECK((cxm.log[e_sw] & 0xFFFFFFu) == 85000u);                                                          /* the switch happened at 85 MHz HCLK (170 / 2), then HPRE went to /1 */
#else
  CHECK(cxm_sysclk_hz() == 64000000u);
  const uint32_t p = pk(CX_RCC_BASE + RCC_PLLCFGR_OFF);
  const uint32_t vco = 16000000u / (FGET(p, RCC_PLLCFGR_PLLM) + 1u) * FGET(p, RCC_PLLCFGR_PLLN);       /* 16 MHz / 2 * 16 = 128 MHz */
  CHECK(vco == 128000000u && vco >= ST_G0_PLLVCO_OUTPUT_MIN && vco <= ST_G0_PLLVCO_OUTPUT_MAX && 16000000u / (FGET(p, RCC_PLLCFGR_PLLM) + 1u) >= ST_G0_PLLVCO_INPUT_MIN);
  CHECK(FGET(pk(CX_FLASH_BASE + FLASH_ACR_OFF), FLASH_ACR_LATENCY) == 2u);                              /* 48 < HCLK <= 64: 2 wait states (ST LL) */
  CHECK(64000000u > ST_G0_SCALE1_LATENCY2_FREQ && 64000000u <= ST_G0_SCALE1_LATENCY3_FREQ);
  const int e_cfg = evi(EV_PLLCFG, 0, 0, 0), e_on = evi(EV_PLLON, 0, 0, 0), e_lat = evi(EV_LATENCY, 1, 2u, 0), e_sw = evi(EV_SWITCH, 0, 0, 0);
  CHECK(e_cfg >= 0 && e_on >= 0 && e_lat >= 0 && e_sw >= 0 && e_cfg < e_on && e_on < e_sw && e_lat < e_sw);
#endif
}

/* ---------------------------------------------------------------- 4. the model refuses wrong sequences (so a pass above means something) ---------------------------------------------------------------- */
static uint32_t viols_of(void (*f)(void)) { fresh(); f(); return cxm.violations; }
static void bad_gate_off(void) { (void)RD32(CX_USART2_BASE + USART_ISR_OFF); }
static void bad_unmapped(void) { WR32(0x60000000u, 1u); }
#if CX_FAM_G4
static void pll_common(void) { SETB(CX_RCC_BASE + RCC_APB1ENR1_OFF, RCC_APB1ENR1_PWREN); SETB(CX_RCC_BASE + RCC_CR_OFF, RCC_CR_HSEON);
  WR32(CX_RCC_BASE + RCC_PLLCFGR_OFF, FMASK(RCC_PLLCFGR_PLLSRC_HSE) | FVAL(RCC_PLLCFGR_PLLM, 1u) | FVAL(RCC_PLLCFGR_PLLN, 85u) | FMASK(RCC_PLLCFGR_PLLREN)); }
static void bad_pll_cfg_running(void) { pll_common(); SETB(CX_RCC_BASE + RCC_CR_OFF, RCC_CR_PLLON); WR32(CX_RCC_BASE + RCC_PLLCFGR_OFF, 0u); }
static void bad_switch_no_pll(void) { pll_common(); MODF(CX_RCC_BASE + RCC_CFGR_OFF, RCC_CFGR_SW, 3u); }
static void bad_no_boost(void) { pll_common(); MODF(CX_FLASH_BASE + FLASH_ACR_OFF, FLASH_ACR_LATENCY, 4u); SETB(CX_RCC_BASE + RCC_CR_OFF, RCC_CR_PLLON); MODF(CX_RCC_BASE + RCC_CFGR_OFF, RCC_CFGR_HPRE, 8u); MODF(CX_RCC_BASE + RCC_CFGR_OFF, RCC_CFGR_SW, 3u); MODF(CX_RCC_BASE + RCC_CFGR_OFF, RCC_CFGR_HPRE, 0u); }
static void bad_latency(void) { pll_common(); CLRB(CX_PWR_BASE + PWR_CR5_OFF, PWR_CR5_R1MODE); MODF(CX_FLASH_BASE + FLASH_ACR_OFF, FLASH_ACR_LATENCY, 3u); SETB(CX_RCC_BASE + RCC_CR_OFF, RCC_CR_PLLON); MODF(CX_RCC_BASE + RCC_CFGR_OFF, RCC_CFGR_HPRE, 8u); MODF(CX_RCC_BASE + RCC_CFGR_OFF, RCC_CFGR_SW, 3u); MODF(CX_RCC_BASE + RCC_CFGR_OFF, RCC_CFGR_HPRE, 0u); }
static void bad_no_hpre(void) { pll_common(); CLRB(CX_PWR_BASE + PWR_CR5_OFF, PWR_CR5_R1MODE); MODF(CX_FLASH_BASE + FLASH_ACR_OFF, FLASH_ACR_LATENCY, 4u); SETB(CX_RCC_BASE + RCC_CR_OFF, RCC_CR_PLLON); MODF(CX_RCC_BASE + RCC_CFGR_OFF, RCC_CFGR_SW, 3u); }
static void good_switch(void) { pll_common(); CLRB(CX_PWR_BASE + PWR_CR5_OFF, PWR_CR5_R1MODE); MODF(CX_FLASH_BASE + FLASH_ACR_OFF, FLASH_ACR_LATENCY, 4u); SETB(CX_RCC_BASE + RCC_CR_OFF, RCC_CR_PLLON); MODF(CX_RCC_BASE + RCC_CFGR_OFF, RCC_CFGR_HPRE, 8u); MODF(CX_RCC_BASE + RCC_CFGR_OFF, RCC_CFGR_SW, 3u); MODF(CX_RCC_BASE + RCC_CFGR_OFF, RCC_CFGR_HPRE, 0u); }
static void bad_usart_brr_ue(void) { hw_periph_clock(HWC_USART2); WR32(CX_USART2_BASE + USART_CR1_OFF, FMASK(USART_CR1_UE)); WR32(CX_USART2_BASE + USART_BRR_OFF, 100u); }
static void bad_adc_cal_no_reg(void) { hw_periph_clock(HWC_ADC12); SETB(CX_ADC1_BASE + ADC_CR_OFF, ADC_CR_ADCAL); }
static void bad_adc_vreg_deeppwd(void) { hw_periph_clock(HWC_ADC12); SETB(CX_ADC1_BASE + ADC_CR_OFF, ADC_CR_ADVREGEN); }
static void bad_can_nbtp(void) { hw_periph_clock(HWC_FDCAN); WR32(CX_FDCAN1_BASE + FDCAN_NBTP_OFF, 1u); }
static void bad_can_txbar_init(void) { hw_periph_clock(HWC_FDCAN); SETB(CX_FDCAN1_BASE + FDCAN_CCCR_OFF, FDCAN_CCCR_INIT); WR32(CX_FDCAN1_BASE + FDCAN_TXBAR_OFF, 1u); }
static void bad_can_cce_without_init(void) { hw_periph_clock(HWC_FDCAN); CLRB(CX_FDCAN1_BASE + FDCAN_CCCR_OFF, FDCAN_CCCR_INIT); SETB(CX_FDCAN1_BASE + FDCAN_CCCR_OFF, FDCAN_CCCR_CCE); WR32(CX_FDCAN1_BASE + FDCAN_NBTP_OFF, 1u); }
static void bad_adc_ccr_enabled(void) { hw_periph_clock(HWC_ADC12); CLRB(CX_ADC1_BASE + ADC_CR_OFF, ADC_CR_DEEPPWD); SETB(CX_ADC1_BASE + ADC_CR_OFF, ADC_CR_ADVREGEN); SETB(CX_ADC1_BASE + ADC_CR_OFF, ADC_CR_ADEN); MODF(CX_ADC12_COMMON_BASE + ADC_CCR_OFF, ADC_CCR_CKMODE, 3u); }
#endif
static void bad_spi_32bit(void) { hw_spi_open(HWS_SPI1, false, false, 1000000u); WR32(CX_SPI1_BASE + SPI_DR_OFF, 0x55u); }
static void bad_spi_cr1_spe(void) { hw_spi_open(HWS_SPI1, false, false, 1000000u); WR32(CX_SPI1_BASE + SPI_CR1_OFF, RD32(CX_SPI1_BASE + SPI_CR1_OFF) | FMASK(SPI_CR1_CPOL)); }
static void bad_i2c_timing_pe(void) { hw_i2c_open(HWI_I2C1, 100000u); WR32(CX_I2C1_BASE + I2C_TIMINGR_OFF, 0u); }
static void bad_i2c_txdr_no_txis(void) { hw_i2c_open(HWI_I2C1, 100000u); WR32(CX_I2C1_BASE + I2C_TXDR_OFF, 0u); }
static void bad_flash_locked(void) { WR32(CX_FLASH_BASE + FLASH_CR_OFF, FMASK(FLASH_CR_PG)); }
static void bad_flash_key(void) { WR32(CX_FLASH_BASE + FLASH_KEYR_OFF, 0x11111111u); }
static void bad_flash_twice(void) { bool ok = true; static const uint8_t d[8] = { 1, 2, 3, 4, 5, 6, 7, 8 }; ok = hal_flash_write(&H, 0, d, 8) && ok; (void)hal_flash_write(&H, 0, d, 8); (void)ok; }
static void bad_tim_gate(void) { WR32(CX_TIM1_BASE + TIM_ARR_OFF, 5u); }
static void bad_unlocked_pg_missing(void) { WR32(CX_FLASH_BASE + FLASH_KEYR_OFF, 0x45670123u); WR32(CX_FLASH_BASE + FLASH_KEYR_OFF, 0xCDEF89ABu); WR32(0x08000000u, 1u); }
static void test_model_rules(void) {
  cxt_puts("4 the register model refuses wrong sequences (each line is a sequence a driver must not use)\n");
  CHECK(viols_of(bad_gate_off) == 1u); CHECK(viols_of(bad_unmapped) == 1u);
  CHECK(viols_of(bad_spi_32bit) >= 1u); CHECK(viols_of(bad_spi_cr1_spe) >= 1u); CHECK(viols_of(bad_i2c_timing_pe) >= 1u); CHECK(viols_of(bad_i2c_txdr_no_txis) >= 1u);
  CHECK(viols_of(bad_flash_locked) >= 1u); CHECK(viols_of(bad_flash_key) >= 1u); CHECK(viols_of(bad_flash_twice) >= 1u); CHECK(viols_of(bad_unlocked_pg_missing) >= 1u);
  CHECK(viols_of(bad_tim_gate) == 1u);
#if CX_FAM_G4
  CHECK(viols_of(bad_pll_cfg_running) >= 1u); CHECK(viols_of(bad_switch_no_pll) >= 1u); CHECK(viols_of(bad_no_boost) >= 1u); CHECK(viols_of(bad_latency) >= 1u); CHECK(viols_of(bad_no_hpre) >= 1u);
  CHECK(viols_of(good_switch) == 0u);
  CHECK(viols_of(bad_usart_brr_ue) >= 1u); CHECK(viols_of(bad_adc_cal_no_reg) >= 1u); CHECK(viols_of(bad_adc_vreg_deeppwd) >= 1u);
  CHECK(viols_of(bad_can_nbtp) >= 1u); CHECK(viols_of(bad_can_txbar_init) >= 1u); CHECK(viols_of(bad_can_cce_without_init) >= 1u); CHECK(viols_of(bad_adc_ccr_enabled) >= 1u);
#endif
}

/* ---------------------------------------------------------------- 5. start-up and pins ---------------------------------------------------------------- */
static uintptr_t port_base(char p) {
  switch (p) {
    case 'A': return CX_GPIOA_BASE; case 'B': return CX_GPIOB_BASE; case 'C': return CX_GPIOC_BASE; case 'D': return CX_GPIOD_BASE;
#ifdef CX_GPIOE_BASE
    case 'E': return CX_GPIOE_BASE;
#endif
    case 'F': return CX_GPIOF_BASE;
#ifdef CX_GPIOG_BASE
    case 'G': return CX_GPIOG_BASE;
#endif
    default: return 0;
  }
}
static void test_startup_pins(void) {
  cxt_puts("5 hal_target_init and the pin multiplexer against the generated alternate-function table\n");
  boot();
  NOVIOL("hal_target_init");
  CHECK(g_hal_init_fail == 0u);
  CHECK(cxm_sysclk_hz() == HW_SYSCLK_HZ);
  uint32_t checked = 0, bad = 0;
  for (uint32_t i = 0; i < (uint32_t)NPINS; ++i) {
    const cx_pin_def *d = &PINS[i];
    if (d->kind == CXK_OTHER) continue;
    const uintptr_t b = port_base(d->port); if (b == 0u) { bad++; continue; }
    const uint32_t mode = (pk(b + GPIO_MODER_OFF) >> (2u * d->pin)) & 3u, af = (pk(b + GPIO_AFR_OFF + (d->pin >= 8u ? 4u : 0u)) >> (4u * (d->pin & 7u))) & 15u;
    uint32_t want_mode = 0;
    if (AFT[i] != CX_AF_NONE) want_mode = 2u; else if (d->kind == CXK_ADC) want_mode = 3u; else if (d->kind == CXK_GPIO_OUT) want_mode = 1u; else want_mode = 0u;
    if (mode != want_mode) bad++;
    if (AFT[i] != CX_AF_NONE && af != AFT[i]) bad++;
    if (d->kind == CXK_I2C && !((pk(b + GPIO_OTYPER_OFF) >> d->pin) & 1u)) bad++;                    /* I2C pins open drain */
    checked++;
  }
  cxt_puts("  pins configured: "); cxt_puti((long)checked); cxt_puts(", wrong: "); cxt_puti((long)bad); cxt_puts("\n");
  CHECK(checked > 15u); CHECK(bad == 0u);
  /* chip selects idle high: the pin was set before it became an output */
  for (uint32_t i = 0; i < (uint32_t)NPINS; ++i) {
    const char *n = PINS[i].name; size_t l = strlen(n);
    if (PINS[i].kind == CXK_GPIO_OUT && l >= 3u && strcmp(n + l - 3u, "_CS") == 0) CHECK(cxm_gpio_out(PINS[i].port, PINS[i].pin));
  }
  /* gpio read and write through the hal */
  for (uint32_t i = 0; i < (uint32_t)NPINS; ++i) if (PINS[i].kind == CXK_GPIO_OUT && AFT[i] == CX_AF_NONE) {
    hal_gpio_write(&H, (uint8_t)i, true); CHECK(cxm_gpio_out(PINS[i].port, PINS[i].pin) && hal_gpio_read(&H, (uint8_t)i));
    hal_gpio_write(&H, (uint8_t)i, false); CHECK(!cxm_gpio_out(PINS[i].port, PINS[i].pin) && !hal_gpio_read(&H, (uint8_t)i)); }
  for (uint32_t i = 0; i < (uint32_t)NPINS; ++i) if (PINS[i].kind == CXK_GPIO_IN) {
    cxm_gpio_in(PINS[i].port, PINS[i].pin, true); CHECK(hal_gpio_read(&H, (uint8_t)i)); cxm_gpio_in(PINS[i].port, PINS[i].pin, false); CHECK(!hal_gpio_read(&H, (uint8_t)i)); }
  /* time: SysTick at 1 ms, microsecond counter from the down-counter */
  const uint32_t t0 = hal_time_us(&H); cxm_run_us(2500u); const uint32_t t1 = hal_time_us(&H);
  CHECK((uint32_t)(t1 - t0) >= 2498u && (uint32_t)(t1 - t0) <= 2504u);
  const uint32_t d0 = hal_time_us(&H); hal_delay_us(&H, 1000u); const uint32_t d1 = hal_time_us(&H);
  CHECK((uint32_t)(d1 - d0) >= 1000u && (uint32_t)(d1 - d0) <= 1010u);
  uint32_t last = hal_time_us(&H), back = 0; for (int k = 0; k < 5000; ++k) { cxm_run_us(1); const uint32_t n = hal_time_us(&H); if ((int32_t)(n - last) < 0) back++; last = n; }
  CHECK(back == 0u);                                                                                 /* never steps backwards across the millisecond tick */
  NOVIOL("time");
}

/* ---------------------------------------------------------------- 6. usart ---------------------------------------------------------------- */
typedef struct { uint8_t logical; const char *tx_name; uint32_t baud, flags; } uart_spec;
#if defined(CX_TARGET_FLIGHT)
static const uart_spec UA[] = { { CX_UART_FC_RING_A, "RINGA_TX", 1000000u, CX_UART_DE_SOFT }, { CX_UART_FC_RING_B, "RINGB_TX", 1000000u, CX_UART_DE_SOFT }, { CX_UART_FC_SENSOR, "SENS_TX", 1000000u, CX_UART_DE_SOFT },
  { CX_UART_FC_RADIO, "RADIO_TX", 420000u, 0u }, { CX_UART_FC_COMPUTE, "COMP_TX", 115200u, 0u }, { CX_UART_FC_STEER, "STEER_TX", 1000000u, CX_UART_DE_SOFT | CX_UART_ECHO } };
#elif defined(CX_TARGET_ROTOR)
static const uart_spec UA[] = { { CX_UART_RO_RING, "RS485_TX", 1000000u, CX_UART_DE_SOFT }, { CX_UART_RO_BUS_A, "BUSA_TX", 1000000u, CX_UART_DE_SOFT | CX_UART_ECHO }, { CX_UART_RO_BUS_B, "BUSB_TX", 1000000u, CX_UART_DE_SOFT | CX_UART_ECHO } };
#elif defined(CX_TARGET_SENSOR)
static const uart_spec UA[] = { { CX_UART_SB_LINK, "LINK_TX", 1000000u, CX_UART_DE_SOFT } };
#endif
UNUSED static int inst_of_pin_func(const char *f) {                                                           /* "USART2_TX" -> 1, "UART5_TX" -> 4, "LPUART1_TX" -> 5 (independent parse) */
  if (strncmp(f, "LPUART", 6) == 0) return 5;
  if (strncmp(f, "USART", 5) == 0) return f[5] - '1';
  if (strncmp(f, "UART", 4) == 0) return 3 + (f[4] - '4');
  return -1;
}
UNUSED static int pin_by_name(const char *n) { for (uint32_t i = 0; i < (uint32_t)NPINS; ++i) if (strcmp(PINS[i].name, n) == 0) return (int)i; return -1; }
#if defined(CX_TARGET_FLIGHT) || defined(CX_TARGET_ROTOR) || defined(CX_TARGET_SENSOR)
static void test_usart_one(const uart_spec *s) {
  const int tp = pin_by_name(s->tx_name); CHECK(tp >= 0); if (tp < 0) return;
  const int inst = inst_of_pin_func(PINS[tp].func); CHECK(inst >= 0 && inst < 6);
  boot(); hal_uart_open(&H, s->logical, s->baud, s->flags);
  NOVIOL("hal_uart_open"); CHECK(g_hal_init_fail == 0u);
  uintptr_t base = 0;
  switch (inst) { case 0: base = CX_USART1_BASE; break; case 1: base = CX_USART2_BASE; break;
#ifdef CX_USART3_BASE
    case 2: base = CX_USART3_BASE; break;
#endif
#ifdef CX_UART4_BASE
    case 3: base = CX_UART4_BASE; break;
#endif
#ifdef CX_UART5_BASE
    case 4: base = CX_UART5_BASE; break;
#endif
    default: base = CX_LPUART1_BASE; break; }
  const uint32_t cr1 = pk(base + USART_CR1_OFF), cr3 = pk(base + USART_CR3_OFF), brr = pk(base + USART_BRR_OFF);
  CHECK((cr1 & FMASK(USART_CR1_UE)) && (cr1 & FMASK(USART_CR1_TE)) && (cr1 & FMASK(USART_CR1_RE)) && (cr1 & FMASK(USART_CR1_FIFOEN)) && (cr1 & FMASK(USART_CR1_RXNEIE_RXFNEIE)));
  CHECK(!(cr1 & FMASK(USART_CR1_OVER8)) && !(cr1 & FMASK(USART_CR1_M0)) && !(cr1 & FMASK(USART_CR1_PCE)));       /* 8 data bits, no parity, 16x oversampling */
  CHECK(!(cr3 & FMASK(USART_CR3_OVRDIS)));
  const uint32_t fck = HW_SYSCLK_HZ;
  const double baud_got = inst == 5 ? 256.0 * (double)fck / (double)brr : (double)fck / (double)brr;
  CHECK(baud_got > (double)s->baud * 0.99 && baud_got < (double)s->baud * 1.01);
  const int de = (s->flags & CX_UART_DE_SOFT) ? 1 : 0;
  { /* hardware driver enable only when the DE pin of hw_interface.json carries the USART's own DE function */
    bool hw_de = false;
    for (uint32_t i = 0; i < (uint32_t)NPINS; ++i) { const size_t l = strlen(PINS[i].func); if (l > 3u && strcmp(PINS[i].func + l - 3u, "_DE") == 0 && inst_of_pin_func(PINS[i].func) == inst) hw_de = true; }
    CHECK(((cr3 & FMASK(USART_CR3_DEM)) != 0u) == hw_de); if (hw_de) CHECK(FGET(cr1, USART_CR1_DEAT) == 8u && FGET(cr1, USART_CR1_DEDT) == 8u);
    (void)de; }
  CHECK(cxm_irq_enabled(irq_of(inst))); CHECK(cxm_irq_prio(irq_of(inst)) == (1u << (8u - HW_PRIO_BITS)));
  /* transmit: 100 bytes through the ring buffer, interrupt-driven, drained at the baud rate */
  uint8_t out[160], in[160]; for (int k = 0; k < 160; ++k) out[k] = (uint8_t)(k * 7 + 3);
  CHECK(hal_uart_tx_idle(&H, s->logical));
  const uint16_t acc = hal_uart_write(&H, s->logical, out, 100u); CHECK(acc == 100u);
  CHECK(!hal_uart_tx_idle(&H, s->logical));
  uint8_t w[200]; uint64_t ts[200]; uint32_t nw = 0; uint32_t guard = 0;
  while (!hal_uart_tx_idle(&H, s->logical) && guard++ < 20000u) { cxm_run_us(1); service(); nw += cxm_usart_wire_ts(inst, w + nw, ts + nw, 200u - nw); }
  nw += cxm_usart_wire_ts(inst, w + nw, ts + nw, 200u - nw);
  CHECK(nw == 100u && memcmp(w, out, 100) == 0);
  if (nw == 100u) { const double bit_ns = 1e9 / baud_got; const double span = (double)(ts[99] - ts[0]) / 99.0; CHECK(span > 10.0 * bit_ns * 0.995 && span < 10.0 * bit_ns * 1.005); }
  CHECK(hal_uart_tx_idle(&H, s->logical));
  /* a full ring accepts only what fits (127 of 128), and nothing is lost or reordered */
  const uint16_t acc2 = hal_uart_write(&H, s->logical, out, 160u); CHECK(acc2 == 127u);
  guard = 0; nw = 0; while (!hal_uart_tx_idle(&H, s->logical) && guard++ < 40000u) { cxm_run_us(1); service(); nw += cxm_usart_wire(inst, w + nw, 200u - nw); }
  nw += cxm_usart_wire(inst, w + nw, 200u - nw); CHECK(nw == 127u && memcmp(w, out, 127) == 0);
  /* receive: bytes arrive one per byte time, the interrupt moves them from the FIFO to the ring */
  uint32_t got = 0;
  for (int k = 0; k < 150; ++k) { cxm_usart_rx(inst, out[k]); run_us_service(2u); got += hal_uart_read(&H, s->logical, in + got, (uint16_t)(160u - got)); }
  got += hal_uart_read(&H, s->logical, in + got, (uint16_t)(160u - got)); CHECK(got == 150u && memcmp(in, out, 150) == 0);
  /* a burst of 12 bytes arrives faster than the interrupt: the 8-byte FIFO overruns, the driver counts it and clears the flag, and the next byte is received again */
  const uint32_t ov0 = hw_usart_overruns((uint8_t)inst);
  for (int k = 0; k < 12; ++k) cxm_usart_rx(inst, (uint8_t)(0x40 + k));
  service(); got = hal_uart_read(&H, s->logical, in, 160u); CHECK(got >= 8u && got <= 12u); CHECK(hw_usart_overruns((uint8_t)inst) > ov0);
  cxm_usart_rx(inst, 0xA5u); service(); CHECK(hal_uart_read(&H, s->logical, in, 160u) == 1u && in[0] == 0xA5u);
  /* the ring buffer itself overflowing is counted too, not silently wrapped */
  const uint32_t ov1 = hw_usart_overruns((uint8_t)inst);
  for (int k = 0; k < 140; ++k) { cxm_usart_rx(inst, (uint8_t)k); service(); }
  CHECK(hw_usart_overruns((uint8_t)inst) > ov1); got = hal_uart_read(&H, s->logical, in, 160u); CHECK(got == 127u && in[0] == 0u && in[126] == 126u);
  NOVIOL("usart");
}
#endif
static void test_usart(void) {
  cxt_puts("6 usart: instance mapping from the pin table, baud, FIFO and interrupt flow, hardware driver enable\n");
#if defined(CX_TARGET_FLIGHT) || defined(CX_TARGET_ROTOR) || defined(CX_TARGET_SENSOR)
  for (uint32_t i = 0; i < sizeof UA / sizeof UA[0]; ++i) test_usart_one(&UA[i]);
#endif
  /* a logical id the role does not have is counted, not dereferenced */
  boot(); const uint32_t u0 = g_hal_unimplemented; hal_uart_open(&H, 7, 1000000u, 0u); CHECK(g_hal_unimplemented == u0 + 1u); CHECK(hal_uart_write(&H, 7, (const uint8_t *)"x", 1u) == 0u);
}

/* ---------------------------------------------------------------- 7. spi ---------------------------------------------------------------- */
typedef struct { int cs_port; uint8_t cs_pin; uint32_t n; uint8_t seen[32]; bool cs_low_ok; uint8_t reply[32]; } spidev_model;
UNUSED static uint8_t spi_dev(void *u, uint8_t b) { spidev_model *d = (spidev_model *)u; if (d->n < 32u) d->seen[d->n] = b; if (cxm_gpio_out((char)d->cs_port, d->cs_pin)) d->cs_low_ok = false;                       /* chip select must be low during every byte */ const uint8_t r = d->n < 32u ? d->reply[d->n] : 0u; d->n++; return r; }
static void test_spi(void) {
#if defined(CX_TARGET_FLIGHT) || defined(CX_TARGET_ESC) || defined(CX_TARGET_SENSOR)
  cxt_puts("7 spi: mode, divider, byte access, chip select\n");
  boot();
#if defined(CX_TARGET_FLIGHT)
  const int csp = CXP_FC_IMU1_CS; const uintptr_t sb = CX_SPI1_BASE; const int inst = 0; const bool cpol = true, cpha = true; const uint32_t maxhz = 10000000u;
#elif defined(CX_TARGET_ESC)
  const int csp = CXP_ESC_ENC_CS; const uintptr_t sb = CX_SPI3_BASE; const int inst = 2; const bool cpol = false, cpha = true; const uint32_t maxhz = 10000000u;
#else
  const int csp = CXP_SB_IMU2_CS; const uintptr_t sb = CX_SPI1_BASE; const int inst = 0; const bool cpol = true, cpha = true; const uint32_t maxhz = 10000000u;
#endif
  const uint32_t cr1 = pk(sb + SPI_CR1_OFF);
  CHECK((cr1 & FMASK(SPI_CR1_MSTR)) && (cr1 & FMASK(SPI_CR1_SPE)) && (cr1 & FMASK(SPI_CR1_SSM)) && (cr1 & FMASK(SPI_CR1_SSI)));
  CHECK(((cr1 & FMASK(SPI_CR1_CPOL)) != 0u) == cpol && ((cr1 & FMASK(SPI_CR1_CPHA)) != 0u) == cpha);
  CHECK(!(cr1 & FMASK(SPI_CR1_LSBFIRST)));                                                           /* MSB first */
  const uint32_t div = 2u << FGET(cr1, SPI_CR1_BR); CHECK(HW_SYSCLK_HZ / div <= maxhz && HW_SYSCLK_HZ / (div / 2u) > maxhz);
  CHECK(FGET(pk(sb + SPI_CR2_OFF), SPI_CR2_DS) == 7u && (pk(sb + SPI_CR2_OFF) & FMASK(SPI_CR2_FRXTH)));    /* 8-bit frames */
  /* a transfer through the hal: chip select low for all bytes, high afterwards, bytes in order, reply bytes returned */
  spidev_model dm; memset(&dm, 0, sizeof dm); dm.cs_port = (int)PINS[csp].port; dm.cs_pin = PINS[csp].pin; dm.cs_low_ok = true;
  for (int k = 0; k < 8; ++k) dm.reply[k] = (uint8_t)(0xC0 + k);
  cxm_spi_device(inst, spi_dev, &dm);
  uint8_t tx[8] = { 0x80, 1, 2, 3, 4, 5, 6, 7 }, rx[8] = { 0 };
  CHECK(cxm_gpio_out(PINS[csp].port, PINS[csp].pin));
  CHECK(hal_spi_xfer(&H, 0, tx, rx, 8u));
  CHECK(dm.n == 8u && memcmp(dm.seen, tx, 8) == 0 && memcmp(rx, dm.reply, 8) == 0 && dm.cs_low_ok);
  CHECK(cxm_gpio_out(PINS[csp].port, PINS[csp].pin));
  CHECK(hal_spi_xfer(&H, 0, NULL, rx, 4u) && dm.seen[8] == 0xFFu);                                   /* read only: dummy bytes 0xFF */
  CHECK(!hal_spi_xfer(&H, 5, tx, rx, 1u));                                                           /* no such device */
  NOVIOL("spi");
#else
  cxt_puts("7 spi: not used by this role\n");
#endif
}

/* AS5047P as seen by the ESC: the answer to a command comes with the next frame */
#if defined(CX_TARGET_ESC)
typedef struct { uint16_t angle; bool err_flag, bad_parity; uint32_t n; uint16_t cmds[8]; } as_model;
static uint16_t even_parity_bit(uint16_t v14) { uint16_t p = 0, x = (uint16_t)(v14 & 0x7FFFu); while (x) { p ^= 1u; x = (uint16_t)(x & (x - 1u)); } return (uint16_t)(p << 15); }
static uint8_t as_dev(void *u, uint8_t b) {
  as_model *m = (as_model *)u; static uint16_t cmd; static uint16_t resp;
  const uint32_t k = m->n++ & 1u;
  if (k == 0u) { cmd = (uint16_t)(b << 8); return (uint8_t)(resp >> 8); }
  cmd = (uint16_t)(cmd | b); if (m->n / 2u <= 8u) m->cmds[(m->n / 2u) - 1u] = cmd;
  const uint8_t lo = (uint8_t)resp; uint16_t w = (uint16_t)(m->angle & 0x3FFFu); if (m->err_flag) w = (uint16_t)(w | 0x4000u); w = (uint16_t)((w & 0x7FFFu) | even_parity_bit(w)); if (m->bad_parity) w ^= 0x8000u;
  resp = w; return lo;
}
#endif
static void test_encoder(void) {
#if defined(CX_TARGET_ESC)
  cxt_puts("7b AS5047P read through hal_esc_sample (command 0xFFFF, parity and error flag decoded)\n");
  boot(); as_model m; memset(&m, 0, sizeof m); m.angle = 0x1234u; cxm_spi_device(2, as_dev, &m);
  cx_esc_raw r; hal_esc_sample(&H, &r);                                                              /* first frame returns the previous (empty) answer */
  hal_esc_sample(&H, &r); CHECK(r.angle14 == 0x1234u && !r.enc_error); CHECK(m.cmds[0] == 0xFFFFu && m.cmds[1] == 0xFFFFu);
  m.angle = 0x3FFFu; hal_esc_sample(&H, &r); hal_esc_sample(&H, &r); CHECK(r.angle14 == 0x3FFFu && !r.enc_error);
  m.err_flag = true; hal_esc_sample(&H, &r); hal_esc_sample(&H, &r); CHECK(r.enc_error); m.err_flag = false;
  m.bad_parity = true; hal_esc_sample(&H, &r); hal_esc_sample(&H, &r); CHECK(r.enc_error); m.bad_parity = false;
  hal_esc_sample(&H, &r); hal_esc_sample(&H, &r); CHECK(!r.enc_error);
  /* index pellet: edge on the index pin */
  cxm_gpio_in(PINS[CXP_ESC_ENC_I].port, PINS[CXP_ESC_ENC_I].pin, true); hal_esc_sample(&H, &r); CHECK(r.index_edge); hal_esc_sample(&H, &r); CHECK(!r.index_edge);
  NOVIOL("encoder");
#endif
}

/* ---------------------------------------------------------------- 8. i2c ---------------------------------------------------------------- */
static void test_i2c(void) {
#if defined(CX_TARGET_FLIGHT) || defined(CX_TARGET_SENSOR)
  cxt_puts("8 i2c: TIMINGR, 8- and 16-bit register index, repeated start, nack\n");
  boot();
  uint8_t regs8[64], regs16[512]; for (int k = 0; k < 64; ++k) regs8[k] = (uint8_t)(0x30 + k); for (int k = 0; k < 512; ++k) regs16[k] = (uint8_t)(k ^ 0x5A);
  const uint32_t clk = HW_SYSCLK_HZ;
  hw_i2c_t t;
#if defined(CX_TARGET_FLIGHT)
  const uintptr_t ib = CX_I2C1_BASE; CHECK(hw_i2c_timing(clk, 400000u, &t));
  cxm_i2c_slave(0, 0x76u, false, regs8, 64u); cxm_i2c_slave(0, 0x29u, true, regs16, 512u);
#else
  const uintptr_t ib = CX_I2C1_BASE; CHECK(hw_i2c_timing(clk, 400000u, &t));
  cxm_i2c_slave(0, 0x29u, true, regs16, 512u); cxm_i2c_slave(0, 0x76u, false, regs8, 64u);
#endif
  CHECK(pk(ib + I2C_TIMINGR_OFF) == t.timingr && hw_i2c_timingr(0) == t.timingr);
  CHECK(pk(ib + I2C_CR1_OFF) & FMASK(I2C_CR1_PE));
  uint8_t b[16];
  CHECK(hal_i2c_read(&H, 0, 0x76u, 0x10u, b, 6u)); CHECK(memcmp(b, regs8 + 0x10, 6) == 0);               /* repeated start, auto-end read */
  const uint8_t wr[3] = { 0xDE, 0xAD, 0xBE }; CHECK(hal_i2c_write(&H, 0, 0x76u, 0x20u, wr, 3u)); CHECK(memcmp(regs8 + 0x20, wr, 3) == 0);
  CHECK(hal_i2c_read16(&H, 0, 0x29u, 0x00E5u, b, 8u)); CHECK(memcmp(b, regs16 + 0xE5, 8) == 0);
  const uint8_t w2[2] = { 0x12, 0x34 }; CHECK(hal_i2c_write16(&H, 0, 0x29u, 0x0100u, w2, 2u)); CHECK(regs16[0x100] == 0x12u && regs16[0x101] == 0x34u);
  CHECK(hal_i2c_read16(&H, 0, 0x29u, 0x0100u, b, 2u) && b[0] == 0x12u && b[1] == 0x34u);
  CHECK(!hal_i2c_read(&H, 0, 0x50u, 0u, b, 1u));                                                         /* no device: NACK */
  CHECK(hal_i2c_read(&H, 0, 0x76u, 0x00u, b, 1u));                                                       /* the bus recovers after a NACK */
  CHECK(!hal_i2c_write(&H, 0, 0x51u, 0u, wr, 1u)); CHECK(hal_i2c_write(&H, 0, 0x76u, 0x01u, wr, 1u));
  CHECK(!hw_i2c_read_reg(0, 0x76u, 0u, false, b, 0u));
  NOVIOL("i2c");
#if defined(CX_TARGET_FLIGHT)
  CHECK(hw_i2c_timing(clk, 100000u, &t) && pk(CX_I2C2_BASE + I2C_TIMINGR_OFF) == t.timingr && (pk(CX_I2C2_BASE + I2C_CR1_OFF) & FMASK(I2C_CR1_PE)));     /* the battery monitor bus runs at 100 kHz */
#endif
#else
  cxt_puts("8 i2c: not used by this role\n");
#endif
}

/* ---------------------------------------------------------------- 9. adc ---------------------------------------------------------------- */
static void test_adc(void) {
#if defined(CX_TARGET_FLIGHT) || defined(CX_TARGET_ESC) || defined(CX_TARGET_ROTOR)
  cxt_puts("9 adc: calibration and enable sequence, 16x oversampling, channel selection, injected group (ESC)\n");
  boot();
  NOVIOL("adc init"); CHECK(g_hal_init_fail == 0u);
#if CX_FAM_G4
  CHECK(cxm.adc_aden_dropped >= 1u);                                                                   /* ADEN set too early after ADCAL was ignored once and the retry loop caught it */
  CHECK(FGET(pk(CX_ADC12_COMMON_BASE + ADC_CCR_OFF), ADC_CCR_CKMODE) == 3u);
#endif
  uint32_t n_adc = 0, bad = 0;
  for (uint32_t i = 0; i < (uint32_t)NPINS; ++i) if (PINS[i].kind == CXK_ADC) {
    uint8_t a = 0, c = 0; CHECK(hw_adc_parse(PINS[i].func, &a, &c)); if (a == 0u) continue;
    const uint16_t v = (uint16_t)((300u + 97u * i) & 0xFFFu); cxm_adc_value(a, c, v);
    const uint16_t got = hal_adc_read(&H, (uint8_t)i); if (got != v) bad++; n_adc++;
  }
  cxt_puts("  adc pins read: "); cxt_puti((long)n_adc); cxt_puts(", wrong: "); cxt_puti((long)bad); cxt_puts("\n");
  CHECK(n_adc >= 4u && bad == 0u);
  cxm_adc_value(1, 1, 4095u); { uint16_t v = 0; CHECK(hw_adc_read(1, 1, &v) && v == 4095u); }              /* full scale stays a 12-bit code: 16 samples summed, shifted by 4 */
  CHECK(!hw_adc_parse("ADC9_IN1", &(uint8_t){ 0 }, &(uint8_t){ 0 }) && !hw_adc_parse("GPIO", &(uint8_t){ 0 }, &(uint8_t){ 0 }) && !hw_adc_parse("ADC1_IN30", &(uint8_t){ 0 }, &(uint8_t){ 0 }));
#if defined(CX_TARGET_ESC)
  /* the winding NTC: a virtual channel on PB14 = ADC1_IN5 (D1 pin request) */
  cxm_adc_value(1, 5, 1234u); CHECK(hal_adc_read(&H, CX_ADC_ESC_NTC_WINDING) == 1234u);
  /* injected group: nothing converts until TIM1 TRGO2; then ADC1 gives IA, IC and ADC2 gives IB, VBUS */
  CHECK(PINS[CXP_ESC_ADC_IA].func[3] == '1' && PINS[CXP_ESC_ADC_IC].func[3] == '1' && PINS[CXP_ESC_ADC_IB].func[3] == '2' && PINS[CXP_ESC_ADC_VBUS].func[3] == '2');   /* the injected pairs assume this split */
  uint8_t a, c; CHECK(hw_adc_parse(PINS[CXP_ESC_ADC_IA].func, &a, &c)); cxm_adc_value(1, c, 2100u);
  CHECK(hw_adc_parse(PINS[CXP_ESC_ADC_IC].func, &a, &c)); cxm_adc_value(1, c, 2200u);
  CHECK(hw_adc_parse(PINS[CXP_ESC_ADC_IB].func, &a, &c)); cxm_adc_value(2, c, 2300u);
  CHECK(hw_adc_parse(PINS[CXP_ESC_ADC_VBUS].func, &a, &c)); cxm_adc_value(2, c, 3333u);
  cx_esc_raw r; as_model am; memset(&am, 0, sizeof am); cxm_spi_device(2, as_dev, &am);
  hal_esc_sample(&H, &r); CHECK(r.ia == 2048u && r.vbus == 0u);                                          /* not triggered: defaults, never stale zeros as a current */
  cxm_adc_trigger(); hal_esc_sample(&H, &r); CHECK(r.ia == 2100u && r.ic == 2200u && r.ib == 2300u && r.vbus == 3333u);
  CHECK((pk(CX_TIM1_BASE + TIM_CR2_OFF) & FMASK(TIM_CR2_MMS2)) == FVAL(TIM_CR2_MMS2, 7u));
  uint32_t kk = 0; for (int i = 0; i < 4; ++i) { cxm_adc_value(1, 1, (uint16_t)(1000 + i)); cxm_adc_trigger(); hal_esc_sample(&H, &r); if (r.ia == (uint16_t)(1000 + i) && r.vbus == 3333u) kk++; } CHECK(kk == 4u);      /* each trigger gives fresh samples */
  NOVIOL("injected adc");
#endif
  NOVIOL("adc");
#else
  cxt_puts("9 adc: not used by this role\n");
#endif
}

/* ---------------------------------------------------------------- 10. timers ---------------------------------------------------------------- */
static void test_tim(void) {
#if defined(CX_TARGET_ESC)
  cxt_puts("10 tim1: centre-aligned 20 kHz, dead time, break, output enable, injected-ADC trigger point\n");
  boot();
  NOVIOL("tim1 init"); CHECK(g_hal_init_fail == 0u);
  const uintptr_t t = CX_TIM1_BASE;
  const uint32_t arr = pk(t + TIM_ARR_OFF), cr1 = pk(t + TIM_CR1_OFF);
  CHECK(arr == 4250u && FGET(cr1, TIM_CR1_CMS) == 1u && (cr1 & FMASK(TIM_CR1_CEN)) && (cr1 & FMASK(TIM_CR1_ARPE)));
  CHECK(HW_SYSCLK_HZ / (2u * arr) == 20000u);                                                         /* centre aligned: f = fclk / (2 ARR) */
  const uint32_t bd = pk(t + TIM_BDTR_OFF), dtg = FGET(bd, TIM_BDTR_DTG);
  CHECK(dtg == (uint32_t)__LL_TIM_CALC_DEADTIME(HW_SYSCLK_HZ, LL_TIM_CLOCKDIVISION_DIV1, HW_PWM_DEAD_NS));
  CHECK(hw_dtg_ps(HW_SYSCLK_HZ, (uint8_t)dtg) >= 450000u && hw_dtg_ps(HW_SYSCLK_HZ, (uint8_t)dtg) <= 500000u);
  CHECK((bd & FMASK(TIM_BDTR_BKE)) && !(bd & FMASK(TIM_BDTR_BKP)) && !(bd & FMASK(TIM_BDTR_AOE)) && (bd & FMASK(TIM_BDTR_OSSI)) && (bd & FMASK(TIM_BDTR_OSSR)) && !(bd & FMASK(TIM_BDTR_MOE)));
  const uint32_t ccer = pk(t + TIM_CCER_OFF);
  CHECK((ccer & (FMASK(TIM_CCER_CC1E) | FMASK(TIM_CCER_CC1NE) | FMASK(TIM_CCER_CC2E) | FMASK(TIM_CCER_CC2NE) | FMASK(TIM_CCER_CC3E) | FMASK(TIM_CCER_CC3NE))) == (FMASK(TIM_CCER_CC1E) | FMASK(TIM_CCER_CC1NE) | FMASK(TIM_CCER_CC2E) | FMASK(TIM_CCER_CC2NE) | FMASK(TIM_CCER_CC3E) | FMASK(TIM_CCER_CC3NE)));
  CHECK(!(ccer & FMASK(TIM_CCER_CC4E)));                                                              /* channel 4 has no pin: internal trigger only */
  CHECK(FGET(pk(t + TIM_CCMR1_OFF), TIM_CCMR1_OC1M) == 6u && FGET(pk(t + TIM_CCMR1_OFF), TIM_CCMR1_OC2M) == 6u && FGET(pk(t + TIM_CCMR2_OFF), TIM_CCMR2_OC3M) == 6u);
  CHECK(pk(t + TIM_CCR4_OFF) == arr * HW_ADC_TRIG_PERMILLE / 1000u && pk(t + TIM_CCR4_OFF) < arr);
  CHECK(!hal_pwm_output_enabled(&H));
  hal_pwm_set(&H, 100u, 2000u, 4000u); CHECK(pk(t + TIM_CCR1_OFF) == 100u && pk(t + TIM_CCR2_OFF) == 2000u && pk(t + TIM_CCR3_OFF) == 4000u);
  hal_pwm_enable(&H, true); CHECK(hal_pwm_output_enabled(&H)); hal_pwm_enable(&H, false); CHECK(!hal_pwm_output_enabled(&H));
  /* break: the model clears MOE and sets the flag; the driver sees both and cannot re-enable until the input is released and the flag cleared */
  hal_pwm_enable(&H, true); CHECK(hal_pwm_output_enabled(&H) && !hal_pwm_break_flag(&H));
  cxm_tim1_break(true); CHECK(hal_pwm_break_flag(&H) && !hal_pwm_output_enabled(&H));
  hal_pwm_enable(&H, true); CHECK(!hal_pwm_output_enabled(&H));                                          /* the input is still active */
  cxm_tim1_break(false); hal_pwm_break_clear(&H); CHECK(!hal_pwm_break_flag(&H));
  hal_pwm_enable(&H, true); CHECK(hal_pwm_output_enabled(&H));
  hal_pwm_break_clear(&H); CHECK(hal_pwm_output_enabled(&H));                                            /* clearing the flag leaves the other bits alone */
  NOVIOL("tim1");
#endif
#if defined(CX_TARGET_FLIGHT)
  cxt_puts("10 tim3 servo pulse and timer 2 and 5 capture\n");
  boot();
  NOVIOL("tim init"); CHECK(g_hal_init_fail == 0u);
  const uintptr_t t3 = CX_TIM3_BASE;
  CHECK(pk(t3 + TIM_PSC_OFF) == HW_SYSCLK_HZ / 1000000u - 1u && pk(t3 + TIM_ARR_OFF) == 19999u);          /* 1 us tick, 20 ms period */
  CHECK(FGET(pk(t3 + TIM_CCMR1_OFF), TIM_CCMR1_OC1M) == 6u && (pk(t3 + TIM_CCER_OFF) & FMASK(TIM_CCER_CC1E)) && (pk(t3 + TIM_CR1_OFF) & FMASK(TIM_CR1_CEN)));
  hal_servo_pulse_us(&H, 0, 1500u); CHECK(pk(t3 + TIM_CCR1_OFF) == 1500u); hal_servo_pulse_us(&H, 0, 0u); CHECK(pk(t3 + TIM_CCR1_OFF) == 0u);
  hal_servo_pulse_us(&H, 0, 65535u); CHECK(pk(t3 + TIM_CCR1_OFF) == 19999u);                             /* clamped below the period: never a 100 % pulse */
  hal_servo_pulse_us(&H, 1, 1500u); CHECK(pk(t3 + TIM_CCR1_OFF) == 19999u);                              /* only channel 0 exists */
  uint32_t st = 0; CHECK(!hal_capture_take(&H, CX_CAP_FC_IMU1_INT, &st));
  cxm_tim_capture(2, 1, 123456u); CHECK(hal_capture_take(&H, CX_CAP_FC_IMU1_INT, &st) && st == 123456u); CHECK(!hal_capture_take(&H, CX_CAP_FC_IMU1_INT, &st));
  cxm_tim_capture(5, 1, 777u); CHECK(hal_capture_take(&H, CX_CAP_FC_ROT_IDX_A, &st) && st == 777u);
  cxm_tim_capture(5, 2, 888u); CHECK(hal_capture_take(&H, CX_CAP_FC_ROT_IDX_B, &st) && st == 888u); CHECK(!hal_capture_take(&H, 7, &st));
  CHECK(pk(CX_TIM2_BASE + TIM_PSC_OFF) == HW_SYSCLK_HZ / 1000000u - 1u && pk(CX_TIM5_BASE + TIM_ARR_OFF) == 0xFFFFFFFFu);
  NOVIOL("tim3 and capture");
#endif
}

/* ---------------------------------------------------------------- 11. fdcan ---------------------------------------------------------------- */
static void test_can(void) {
#if defined(CX_TARGET_FLIGHT) || defined(CX_TARGET_ESC)
  cxt_puts("11 fdcan: init order, bit timing read back from the registers, FD frames, FIFO behaviour\n");
  boot();
  NOVIOL("fdcan init"); CHECK(g_hal_init_fail == 0u);
  hw_can_bt bn, bd; CHECK(hw_can_timing(HW_FDCAN_KERNEL_HZ, HW_CAN_NOMINAL_HZ, HW_CAN_SP_NOMINAL, false, &bn) && hw_can_timing(HW_FDCAN_KERNEL_HZ, HW_CAN_DATA_HZ, HW_CAN_SP_DATA, true, &bd));
  const int ninst =
#if defined(CX_TARGET_FLIGHT)
    2;
#else
    1;
#endif
  for (int i = 0; i < ninst; ++i) {
    const uintptr_t b = CX_FDCAN1_BASE + (uintptr_t)i * 0x400u;                                     /* FDCAN1, 2, 3 are 0x400 apart [web CMSIS] */
    const uint32_t nb = pk(b + FDCAN_NBTP_OFF), db = pk(b + FDCAN_DBTP_OFF), cc = pk(b + FDCAN_CCCR_OFF);
    const uint32_t nq = (FGET(nb, FDCAN_NBTP_NBRP) + 1u) * (1u + FGET(nb, FDCAN_NBTP_NTSEG1) + 1u + FGET(nb, FDCAN_NBTP_NTSEG2) + 1u);
    const uint32_t dq = (FGET(db, FDCAN_DBTP_DBRP) + 1u) * (1u + FGET(db, FDCAN_DBTP_DTSEG1) + 1u + FGET(db, FDCAN_DBTP_DTSEG2) + 1u);
    CHECK(HW_FDCAN_KERNEL_HZ / nq == 1000000u);                                                       /* 1 Mbit/s from the registers themselves */
    CHECK(HW_FDCAN_KERNEL_HZ / dq == bd.rate_hz && bd.rate_hz == 4047619u);                           /* 85 MHz / 21: data phase 4.048 Mbit/s */
    CHECK((cc & FMASK(FDCAN_CCCR_FDOE)) && (cc & FMASK(FDCAN_CCCR_BRSE)) && !(cc & FMASK(FDCAN_CCCR_INIT)) && !(cc & FMASK(FDCAN_CCCR_DAR)));
    CHECK((db & FMASK(FDCAN_DBTP_TDC)) != 0u);
    const uint32_t tdco = FGET(pk(b + FDCAN_TDCR_OFF), FDCAN_TDCR_TDCO); CHECK(tdco == (uint32_t)bd.presc * (1u + bd.seg1) && tdco < 128u);
  }
  /* frames out: classic and FD length codes, identifier, bit rate switch flag, payload bytes */
  cx_can_frame f; memset(&f, 0, sizeof f); f.id = 0x123u; f.len = 13u; for (int k = 0; k < 13; ++k) f.data[k] = (uint8_t)(0xA0 + k);
  CHECK(hal_can_send(&H, 0, &f)); cxm_can_pump(0);
  uint32_t id = 0; uint8_t len = 0, dat[64]; bool fd = false, brs = false;
  CHECK(cxm_can_tx_frame(0, &id, &len, dat, &fd, &brs) == 1u); CHECK(id == 0x123u && len == 16u && fd && brs && memcmp(dat, f.data, 13) == 0);        /* 13 bytes rounds up to the 16-byte FD size */
  f.len = 8u; f.id = 0x7FFu; CHECK(hal_can_send(&H, 0, &f)); f.len = 64u; f.id = 0x001u; for (int k = 0; k < 64; ++k) f.data[k] = (uint8_t)k; CHECK(hal_can_send(&H, 0, &f)); f.len = 0u; f.id = 0x400u; CHECK(hal_can_send(&H, 0, &f));
  CHECK(!hal_can_send(&H, 0, &f));                                                                    /* the transmit FIFO holds three elements */
  cxm_can_pump(0);
  CHECK(cxm_can_tx_frame(0, &id, &len, dat, &fd, &brs) == 1u && id == 0x7FFu && len == 8u); CHECK(cxm_can_tx_frame(0, &id, &len, dat, &fd, &brs) == 1u && id == 1u && len == 64u && dat[63] == 63u);
  CHECK(cxm_can_tx_frame(0, &id, &len, dat, &fd, &brs) == 1u && id == 0x400u && len == 0u); CHECK(cxm_can_tx_frame(0, &id, &len, dat, &fd, &brs) == 0u);
  CHECK(hal_can_send(&H, 0, &f)); cxm_can_pump(0); CHECK(cxm_can_tx_frame(0, &id, &len, dat, &fd, &brs) == 1u);                                  /* space again after the core sent them */
  /* frames in: three elements in the FIFO, read in order, none lost */
  uint8_t p[64]; for (int k = 0; k < 64; ++k) p[k] = (uint8_t)(0x10 + k);
  cx_can_frame g;
  CHECK(!hal_can_recv(&H, 0, &g));
  cxm_can_rx_frame(0, 0x055u, 15u, p, true, true); cxm_can_rx_frame(0, 0x066u, 3u, p, false, false); cxm_can_rx_frame(0, 0x077u, 9u, p, true, false);
  CHECK(hal_can_recv(&H, 0, &g) && g.id == 0x055u && g.len == 64u && g.data[63] == 0x4Fu);
  CHECK(hal_can_recv(&H, 0, &g) && g.id == 0x066u && g.len == 3u && g.data[2] == 0x12u);
  CHECK(hal_can_recv(&H, 0, &g) && g.id == 0x077u && g.len == 12u && g.data[11] == 0x1Bu); CHECK(!hal_can_recv(&H, 0, &g));
  for (int k = 0; k < 20; ++k) { cxm_can_rx_frame(0, (uint32_t)(0x100 + k), 2u, p, false, false); CHECK(hal_can_recv(&H, 0, &g) && g.id == (uint32_t)(0x100 + k)); }
  CHECK(!hw_fdcan_bus_off(0));
#if defined(CX_TARGET_FLIGHT)
  CHECK(hal_can_send(&H, 1, &f)); cxm_can_pump(1); CHECK(cxm_can_tx_frame(1, &id, &len, dat, &fd, &brs) == 1u);                                  /* the second bus is separate */
#endif
  NOVIOL("fdcan");
#else
  cxt_puts("11 fdcan: not used by this role\n");
#endif
}

/* ---------------------------------------------------------------- 12. flash, watchdog, reset cause ---------------------------------------------------------------- */
static void test_flash_misc(void) {
  cxt_puts("12 flash erase and double-word programming, watchdog, reset cause\n");
  boot();
  uint8_t d[32], r[32]; for (int k = 0; k < 32; ++k) d[k] = (uint8_t)(0x11 * (k + 1));
  const uint32_t page = 20u, off = page * CX_FLASH_PAGE;
  CHECK(hal_flash_erase_page(&H, page)); CHECK(cxm.flash_page_erases == 1u); CHECK(pk(CX_FLASH_BASE + FLASH_CR_OFF) & FMASK(FLASH_CR_LOCK));      /* locked again after the operation */
  CHECK(hal_flash_read(&H, off, r, 32u)); { bool blank = true; for (int k = 0; k < 32; ++k) if (r[k] != 0xFFu) blank = false; CHECK(blank); }
  CHECK(hal_flash_write(&H, off, d, 32u)); CHECK(cxm.flash_programmed_dwords == 4u);
  CHECK(hal_flash_read(&H, off, r, 32u) && memcmp(r, d, 32) == 0);
  CHECK(hal_flash_read(&H, off + 5u, r, 9u) && memcmp(r, d + 5, 9) == 0);
  CHECK(!hal_flash_write(&H, off + 4u, d, 8u) && !hal_flash_write(&H, off + 64u, d, 12u));                    /* only whole double words on 8-byte boundaries */
  CHECK(hal_flash_erase_page(&H, page)); CHECK(hal_flash_read(&H, off, r, 8u) && r[0] == 0xFFu);                   /* erase brings it back */
  CHECK(hal_flash_write(&H, off + 8u, d, 8u) && hal_flash_read(&H, off + 8u, r, 8u) && memcmp(r, d, 8) == 0);
  NOVIOL("flash");
  /* watchdog: kick writes the reload key */
  const int k0 = (int)cxm.nlog; hal_wdg_kick(&H); CHECK((int)cxm.nlog == k0 + 1 && (cxm.log[k0] & 0xFFFFu) == 0xAAAAu);
  /* reset cause from RCC_CSR */
  const uintptr_t csr = CX_RCC_BASE + RCC_CSR_OFF;
  cxm_wr32(csr, 0u); CHECK(hal_reset_cause(&H) == 0u);
  cxm_wr32(csr, FMASK(RCC_CSR_IWDGRSTF)); CHECK(hal_reset_cause(&H) == 1u);
  cxm_wr32(csr, FMASK(RCC_CSR_WWDGRSTF)); CHECK(hal_reset_cause(&H) == 1u);
  cxm_wr32(csr, FMASK(RCC_CSR_SFTRSTF)); CHECK(hal_reset_cause(&H) == 3u);
  cxm_wr32(csr, FMASK(RCC_CSR_PINRSTF)); CHECK(hal_reset_cause(&H) == 4u);
  cxm_wr32(csr, FMASK(RCC_CSR_PINRSTF) | FMASK(RCC_CSR_IWDGRSTF)); CHECK(hal_reset_cause(&H) == 1u);                 /* the watchdog wins over the pin flag */
#ifdef CX_IWDG_START
  /* started by hal_target_init: key 0xCCCC, then unlock, prescaler, reload, wait, reload key */
  boot(); { const int a = evi(0x40, 1, 0xCCCCu, 0), b = evi(0x40, 1, 0x5555u, 0), c = evi(0x40, 1, 0xAAAAu, 0); CHECK(a >= 0 && b > a && c > b); CHECK(pk(CX_IWDG_BASE + IWDG_RLR_OFF) == 400u && pk(CX_IWDG_BASE + IWDG_PR_OFF) == 1u); }
#else
  boot(); CHECK(evi(0x40, 1, 0xCCCCu, 0) < 0);                                                                         /* off by default: no start key written */
#endif
  NOVIOL("misc");
}

/* ---------------------------------------------------------------- 13. interrupt controller ---------------------------------------------------------------- */
static void test_nvic(void) {
  cxt_puts("13 interrupt controller: enable bits and priority lane\n");
  fresh(); hw_irq_enable(5u, 1u); hw_irq_enable(6u, 2u); hw_irq_enable(4u, 3u);
  CHECK(cxm_irq_enabled(5) && cxm_irq_enabled(6) && cxm_irq_enabled(4) && !cxm_irq_enabled(7));
  const uint32_t sh = 8u - HW_PRIO_BITS;
  CHECK(cxm_irq_prio(5) == (1u << sh) && cxm_irq_prio(6) == (2u << sh) && cxm_irq_prio(4) == (3u << sh));              /* neighbours in the same priority word keep their values */
  hw_irq_enable(5u, 0u); CHECK(cxm_irq_prio(5) == 0u && cxm_irq_prio(6) == (2u << sh) && cxm_irq_prio(4) == (3u << sh));
  NOVIOL("nvic");
}

void run_hw(void) {
  cxt_puts("UNTESTED ON SILICON: these tests run the STM32 drivers against a model of the registers, not against a chip.\n");
  test_addresses(); test_calc(); test_clock(); test_model_rules(); test_startup_pins(); test_usart(); test_spi(); test_encoder(); test_i2c(); test_adc(); test_tim(); test_can(); test_flash_misc(); test_nvic();
}
