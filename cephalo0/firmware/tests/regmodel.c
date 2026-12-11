/* Register-level model of the STM32 peripherals: see regmodel.h.  Written from ST's public sequences (HAL/LL files in vendor/) and the behaviour the reference manual gives for the flags; the register
   addresses and field positions are the generated headers' (gen_regs.py, from the CMSIS device headers), the rules and handshakes below are independent of them. */
#include <string.h>
#include "regmodel.h"
#include "../targets/stm32/hw/hw_io.h"
#include "../targets/stm32/hw/hw_clock.h"
#include "../targets/stm32/regs/rcc.h"
#include "../targets/stm32/regs/sys.h"
#include "../targets/stm32/regs/gpio.h"
#include "../targets/stm32/regs/usart.h"
#include "../targets/stm32/regs/spi.h"
#include "../targets/stm32/regs/i2c.h"
#include "../targets/stm32/regs/adc.h"
#include "../targets/stm32/regs/tim.h"
#include "../targets/stm32/regs/fdcan.h"
#include "st_ref_gen.h"
cxm_state cxm;
void SysTick_Handler(void);
/* ---- sparse register store ---- */
#define NS 8192
static struct { uintptr_t a; uint32_t v; } S[NS];
static uint32_t *slot(uintptr_t a) { uint32_t h = (uint32_t)(a >> 2) * 2654435761u; for (uint32_t i = 0; i < NS; ++i) { uint32_t k = (h + i) & (NS - 1u); if (S[k].a == a) return &S[k].v; if (S[k].a == 0u) { S[k].a = a; S[k].v = 0; return &S[k].v; } } return &S[0].v; }
static uint32_t ld(uintptr_t a) { return *slot(a); }
static void st(uintptr_t a, uint32_t v) { *slot(a) = v; }
static void viol(const char *m) { cxm.violations++; size_t n = strlen(m); if (n > 95) n = 95; memcpy(cxm.last_violation, m, n); cxm.last_violation[n] = 0; }
static void ev(uint32_t k, uint32_t arg) { if (cxm.nlog < 256u) cxm.log[cxm.nlog++] = (k << 24) | (arg & 0xFFFFFFu); }
/* ---- windows ---- */
enum { K_RCC = 1, K_FLASH, K_GPIO, K_USART, K_SPI, K_I2C, K_TIM, K_FDCAN, K_FDCFG, K_CANRAM, K_ADC, K_ADCC, K_PWR, K_IWDG, K_SYST, K_NVIC, K_FLMEM };
typedef struct { uintptr_t base, size; int kind, idx; uintptr_t clk; uint32_t clkm; } win;
static win W[64]; static int nw;
static void addw(uintptr_t b, uintptr_t sz, int k, int i, uintptr_t clk, uint32_t m) { W[nw++] = (win){ b, sz, k, i, clk, m }; }
#define ENR(reg, fld) (CX_RCC_BASE + RCC_##reg##_OFF), FMASK(RCC_##reg##_##fld)
static uint32_t flash_mem[512 * 1024 / 4]; static bool fl_unlocked; static uint32_t fl_keystate; static uint32_t fl_pg_half; static uintptr_t fl_pg_addr;
/* USART state */
typedef struct { uint8_t txf[8]; int ntx; uintptr_t base; uint8_t rxf[8]; int nrx; bool ore; uint8_t wire[2048]; uint64_t wts[2048]; uint32_t wh, wt; uint64_t next_ns; } us_t;
static us_t US[6];
typedef struct { uint8_t (*f)(void *, uint8_t); void *u; bool rxne; uint8_t rx; } sp_t; static sp_t SP[3];
typedef struct { bool present; uint8_t addr; bool reg16; uint8_t *regs; uint32_t n; } islave;
typedef struct { islave sl[4]; int nsl; int state; int cur; uint32_t ptr; int hdr_left; uint32_t nbytes; bool rd, autoend, isr_txis, isr_rxne, isr_nack, isr_stop, isr_tc; uint8_t rxd; uint32_t hdr_n; } i2_t; static i2_t I2[2];
static uint16_t ADV[6][32]; typedef struct { bool pwr, cal_done, aden, adrdy, adcal, jarmed, eoc, jeos; int cal_polls, age_since_cal, conv_polls; uint16_t dr; uint16_t jdr[4]; } ad_t; static ad_t AD[2];
static bool brk_active;
static uint32_t TCAP[8][5]; static bool TCAPF[8][5];
typedef struct { int pend[3]; int npend, put, get; struct { uint32_t id; uint8_t len; uint8_t d[64]; bool fd, brs; } txq[8]; int ntxq, txh; int rxfill, rxget, rxput; } cn_t; static cn_t CN[3];
static uint32_t gpio_in[8]; static uint32_t nvic_en[8]; static uint8_t nvic_pr[264];
#if CX_FAM_G4
#define NVIC_IMPL_MASK 0xF0u                                     /* 4 priority bits implemented [web CMSIS __NVIC_PRIO_BITS, stm32g4xx.h] */
#else
#define NVIC_IMPL_MASK 0xC0u                                     /* 2 priority bits [web CMSIS stm32g0xx.h] */
#endif
static uint64_t t_ns;
static uint32_t sysclk(void);
static void usart_bases(void);
/* ---------------- reset and window table ---------------- */
void cxm_reset(void) {
  memset(S, 0, sizeof S); memset(&cxm, 0, sizeof cxm); memset(US, 0, sizeof US); memset(SP, 0, sizeof SP); memset(I2, 0, sizeof I2); memset(AD, 0, sizeof AD); memset(CN, 0, sizeof CN); memset(ADV, 0, sizeof ADV);
  memset(gpio_in, 0, sizeof gpio_in); memset(nvic_en, 0, sizeof nvic_en); memset(nvic_pr, 0, sizeof nvic_pr); memset(TCAP, 0, sizeof TCAP); memset(TCAPF, 0, sizeof TCAPF);
  for (size_t i = 0; i < sizeof flash_mem / 4; ++i) flash_mem[i] = 0xFFFFFFFFu;
  fl_unlocked = false; fl_keystate = 0; brk_active = false; t_ns = 0; nw = 0;
  st(CX_FLASH_BASE + FLASH_CR_OFF, FMASK(FLASH_CR_LOCK));                                       /* reset value: locked [web CMSIS FLASH_CR_LOCK] */
  addw(CX_RCC_BASE, 0x400, K_RCC, 0, 0, 0); addw(CX_FLASH_BASE, 0x400, K_FLASH, 0, 0, 0); addw(CX_IWDG_BASE, 0x400, K_IWDG, 0, 0, 0);
  addw(0xE000E010u, 0x10, K_SYST, 0, 0, 0); addw(0xE000E100u, 0x400, K_NVIC, 0, 0, 0);
  addw(CX_FLASH_BASE == 0 ? 0 : 0x08000000u, sizeof flash_mem, K_FLMEM, 0, 0, 0);
  st(CX_RCC_BASE + RCC_CR_OFF, 0x00000063u);                    /* reset: HSI16 on and ready (bits 8 HSION, 10 HSIRDY: set below by field names) */
  st(CX_RCC_BASE + RCC_CR_OFF, FMASK(RCC_CR_HSION) | FMASK(RCC_CR_HSIRDY));
#if CX_FAM_G4
  st(CX_PWR_BASE + PWR_CR5_OFF, FMASK(PWR_CR5_R1MODE));        /* reset: normal range 1 (R1MODE = 1) [web ll_g4_pwr.h: boost = bit cleared] */
  addw(CX_PWR_BASE, 0x400, K_PWR, 0, ENR(APB1ENR1, PWREN));
  addw(CX_GPIOA_BASE, 0x400, K_GPIO, 0, ENR(AHB2ENR, GPIOAEN)); addw(CX_GPIOB_BASE, 0x400, K_GPIO, 1, ENR(AHB2ENR, GPIOBEN)); addw(CX_GPIOC_BASE, 0x400, K_GPIO, 2, ENR(AHB2ENR, GPIOCEN));
  addw(CX_GPIOD_BASE, 0x400, K_GPIO, 3, ENR(AHB2ENR, GPIODEN)); addw(CX_GPIOE_BASE, 0x400, K_GPIO, 4, ENR(AHB2ENR, GPIOEEN)); addw(CX_GPIOF_BASE, 0x400, K_GPIO, 5, ENR(AHB2ENR, GPIOFEN)); addw(CX_GPIOG_BASE, 0x400, K_GPIO, 6, ENR(AHB2ENR, GPIOGEN));
  addw(CX_USART1_BASE, 0x400, K_USART, 0, ENR(APB2ENR, USART1EN)); addw(CX_USART2_BASE, 0x400, K_USART, 1, ENR(APB1ENR1, USART2EN)); addw(CX_USART3_BASE, 0x400, K_USART, 2, ENR(APB1ENR1, USART3EN));
  addw(CX_UART4_BASE, 0x400, K_USART, 3, ENR(APB1ENR1, UART4EN)); addw(CX_LPUART1_BASE, 0x400, K_USART, 5, ENR(APB1ENR2, LPUART1EN));
#ifdef CX_UART5_BASE
  addw(CX_UART5_BASE, 0x400, K_USART, 4, ENR(APB1ENR1, UART5EN));
#endif
  addw(CX_SPI1_BASE, 0x400, K_SPI, 0, ENR(APB2ENR, SPI1EN)); addw(CX_SPI2_BASE, 0x400, K_SPI, 1, ENR(APB1ENR1, SPI2EN)); addw(CX_SPI3_BASE, 0x400, K_SPI, 2, ENR(APB1ENR1, SPI3EN));
  addw(CX_I2C1_BASE, 0x400, K_I2C, 0, ENR(APB1ENR1, I2C1EN)); addw(CX_I2C2_BASE, 0x400, K_I2C, 1, ENR(APB1ENR1, I2C2EN));
  addw(CX_TIM1_BASE, 0x400, K_TIM, 1, ENR(APB2ENR, TIM1EN)); addw(CX_TIM2_BASE, 0x400, K_TIM, 2, ENR(APB1ENR1, TIM2EN)); addw(CX_TIM3_BASE, 0x400, K_TIM, 3, ENR(APB1ENR1, TIM3EN)); addw(CX_TIM4_BASE, 0x400, K_TIM, 4, ENR(APB1ENR1, TIM4EN));
#ifdef CX_TIM5_BASE
  addw(CX_TIM5_BASE, 0x400, K_TIM, 5, ENR(APB1ENR1, TIM5EN));
#endif
  addw(CX_FDCAN1_BASE, 0x400, K_FDCAN, 0, ENR(APB1ENR1, FDCANEN));
#ifdef CX_FDCAN2_BASE
  addw(CX_FDCAN2_BASE, 0x400, K_FDCAN, 1, ENR(APB1ENR1, FDCANEN));
#endif
#ifdef CX_FDCAN3_BASE
  addw(CX_FDCAN3_BASE, 0x400, K_FDCAN, 2, ENR(APB1ENR1, FDCANEN));
#endif
  addw(CX_FDCAN_CONFIG_BASE, 0x100, K_FDCFG, 0, ENR(APB1ENR1, FDCANEN)); addw(CX_SRAMCAN_BASE, 3u * CX_SRAMCAN_SIZE, K_CANRAM, 0, ENR(APB1ENR1, FDCANEN));
  st(CX_ADC1_BASE + ADC_CR_OFF, FMASK(ADC_CR_DEEPPWD)); st(CX_ADC2_BASE + ADC_CR_OFF, FMASK(ADC_CR_DEEPPWD));      /* reset value: deep power down [web CMSIS ADC_CR_DEEPPWD, RM reset 0x2000 0000] */
  addw(CX_ADC1_BASE, 0x100, K_ADC, 0, ENR(AHB2ENR, ADC12EN)); addw(CX_ADC2_BASE, 0x100, K_ADC, 1, ENR(AHB2ENR, ADC12EN)); addw(CX_ADC12_COMMON_BASE, 0x100, K_ADCC, 0, ENR(AHB2ENR, ADC12EN));
#else
  addw(CX_PWR_BASE, 0x400, K_PWR, 0, 0, 0);
  addw(CX_GPIOA_BASE, 0x400, K_GPIO, 0, ENR(IOPENR, GPIOAEN)); addw(CX_GPIOB_BASE, 0x400, K_GPIO, 1, ENR(IOPENR, GPIOBEN)); addw(CX_GPIOC_BASE, 0x400, K_GPIO, 2, ENR(IOPENR, GPIOCEN));
  addw(CX_GPIOD_BASE, 0x400, K_GPIO, 3, ENR(IOPENR, GPIODEN)); addw(CX_GPIOF_BASE, 0x400, K_GPIO, 5, ENR(IOPENR, GPIOFEN));
#ifdef CX_GPIOE_BASE
  addw(CX_GPIOE_BASE, 0x400, K_GPIO, 4, ENR(IOPENR, GPIOEEN));
#endif
  addw(CX_USART1_BASE, 0x400, K_USART, 0, ENR(APBENR2, USART1EN)); addw(CX_USART2_BASE, 0x400, K_USART, 1, ENR(APBENR1, USART2EN));
#ifdef CX_USART3_BASE
  addw(CX_USART3_BASE, 0x400, K_USART, 2, ENR(APBENR1, USART3EN));
#endif
  addw(CX_SPI1_BASE, 0x400, K_SPI, 0, ENR(APBENR2, SPI1EN)); addw(CX_SPI2_BASE, 0x400, K_SPI, 1, ENR(APBENR1, SPI2EN));
  addw(CX_I2C1_BASE, 0x400, K_I2C, 0, ENR(APBENR1, I2C1EN));
  addw(CX_TIM1_BASE, 0x400, K_TIM, 1, ENR(APBENR2, TIM1EN)); addw(CX_TIM3_BASE, 0x400, K_TIM, 3, ENR(APBENR1, TIM3EN));
  addw(CX_ADC1_BASE, 0x400, K_ADC, 0, ENR(APBENR2, ADCEN));
#endif
  usart_bases();
}
static void usart_bases(void) { for (int k = 0; k < nw; ++k) if (W[k].kind == K_USART) US[W[k].idx].base = W[k].base; }
static win *find(uintptr_t a) { for (int i = 0; i < nw; ++i) if (a >= W[i].base && a < W[i].base + W[i].size) return &W[i]; return NULL; }
static bool clk_ok(const win *w) { return w->clk == 0 || (ld(w->clk) & w->clkm) != 0u; }
/* ---------------- clock ---------------- */
static uint32_t hpre_div(void) { static const uint16_t d[8] = { 2, 4, 8, 16, 64, 128, 256, 512 }; const uint32_t h = FGET(ld(CX_RCC_BASE + RCC_CFGR_OFF), RCC_CFGR_HPRE); return h < 8u ? 1u : d[h - 8u]; }
static uint32_t vco_hz(void) {
  const uint32_t p = ld(CX_RCC_BASE + RCC_PLLCFGR_OFF), srcsel = FGET(p, RCC_PLLCFGR_PLLSRC);
  const uint32_t src = srcsel == 3u ? 8000000u : (srcsel == 2u ? 16000000u : 0u);                 /* HSE crystal 8 MHz [assumed board], HSI16 */
  return src / (FGET(p, RCC_PLLCFGR_PLLM) + 1u) * FGET(p, RCC_PLLCFGR_PLLN);
}
static uint32_t pll_r(void) { const uint32_t r = FGET(ld(CX_RCC_BASE + RCC_PLLCFGR_OFF), RCC_PLLCFGR_PLLR);
#if CX_FAM_G4
  return (r + 1u) * 2u;                                                                           /* [web hal_g4_rcc.c: (PLLR >> 1) - 1 is the field] */
#else
  return r + 1u;                                                                                  /* [web hal_g0_rcc.c line 1167] */
#endif
}
#if CX_FAM_G4
#define SW_PLL 3u
#else
#define SW_PLL 2u
#endif
static uint32_t sysclk(void) {
  const uint32_t sws = FGET(ld(CX_RCC_BASE + RCC_CFGR_OFF), RCC_CFGR_SWS);
  if (sws == SW_PLL) return vco_hz() / pll_r();
#if CX_FAM_G4
  return sws == 2u ? 8000000u : 16000000u;                                                         /* SW 01 HSI16, 10 HSE [web hal_g4_rcc.h RCC_SYSCLKSOURCE_*] */
#else
  return sws == 1u ? 8000000u : 16000000u;                                                         /* SW 000 HSISYS, 001 HSE [web hal_g0_rcc.h] */
#endif
}
uint32_t cxm_sysclk_hz(void) { return sysclk() / hpre_div(); }
#if CX_FAM_G4
static uint32_t flash_ws_required(uint32_t hclk, bool boost) {          /* thresholds: ST's LL_SetFlashLatency, constants copied by the generator into st_ref_gen.h */
  if (boost) {
    if (hclk > ST_G4_SCALE1_LATENCY4_BOOST_FREQ) return 4;
    if (hclk > ST_G4_SCALE1_LATENCY3_BOOST_FREQ) return 3;
    if (hclk > ST_G4_SCALE1_LATENCY2_BOOST_FREQ) return 2;
    if (hclk > ST_G4_SCALE1_LATENCY1_BOOST_FREQ) return 1;
    return 0;
  }
  if (hclk > ST_G4_SCALE1_LATENCY4_FREQ) return 4;
  if (hclk > ST_G4_SCALE1_LATENCY3_FREQ) return 3;
  if (hclk > ST_G4_SCALE1_LATENCY2_FREQ) return 2;
  if (hclk > ST_G4_SCALE1_LATENCY1_FREQ) return 1;
  return 0;
}
#else
static uint32_t flash_ws_required(uint32_t hclk, bool boost) {
  (void)boost;
  if (hclk > ST_G0_SCALE1_LATENCY2_FREQ) return 2;
  if (hclk > ST_G0_SCALE1_LATENCY1_FREQ) return 1;
  return 0;
}
#endif
static bool boost_on(void) {
#if CX_FAM_G4
  return !(ld(CX_PWR_BASE + PWR_CR5_OFF) & FMASK(PWR_CR5_R1MODE));
#else
  return true;
#endif
}
/* limits that hold at every moment the system runs from the PLL: flash wait states for the actual HCLK (ST LL thresholds), boost mode above 150 MHz */
static void check_clock_limits(void) {
  const uint32_t hclk = cxm_sysclk_hz();
  if (hclk == 0u) return;
#if CX_FAM_G4
  if (hclk > 150000000u && !boost_on()) viol("HCLK above 150 MHz without boost mode");
#endif
  if (FGET(ld(CX_FLASH_BASE + FLASH_ACR_OFF), FLASH_ACR_LATENCY) < flash_ws_required(hclk, boost_on())) viol("flash wait states too low for the HCLK");
}
static void rcc_write(uintptr_t a, uint32_t v) {
  const uintptr_t o = a - CX_RCC_BASE;
  if (o == RCC_CR_OFF) {
    const uint32_t old = ld(a); uint32_t n = v & ~(FMASK(RCC_CR_HSERDY) | FMASK(RCC_CR_PLLRDY) | FMASK(RCC_CR_HSIRDY));
    n |= old & (FMASK(RCC_CR_HSERDY) | FMASK(RCC_CR_PLLRDY) | FMASK(RCC_CR_HSIRDY));
    if (v & FMASK(RCC_CR_HSION)) n |= FMASK(RCC_CR_HSIRDY);
    if ((v & FMASK(RCC_CR_HSEON)) && !(old & FMASK(RCC_CR_HSEON))) ev(EV_HSEON, 0);
    if (v & FMASK(RCC_CR_HSEON)) n |= FMASK(RCC_CR_HSERDY); else n &= ~FMASK(RCC_CR_HSERDY);
    if ((v & FMASK(RCC_CR_PLLON)) && !(old & FMASK(RCC_CR_PLLON))) {
      ev(EV_PLLON, 0);
      const uint32_t p = ld(CX_RCC_BASE + RCC_PLLCFGR_OFF), s = FGET(p, RCC_PLLCFGR_PLLSRC);
      if (s == 3u && !(old & FMASK(RCC_CR_HSERDY))) viol("PLL on before HSE ready");
      if (s == 0u) viol("PLL on without a source");
      const uint32_t vin = vco_hz() / (FGET(p, RCC_PLLCFGR_PLLN) ? FGET(p, RCC_PLLCFGR_PLLN) : 1u) * 1u;
      (void)vin;
    }
    if (v & FMASK(RCC_CR_PLLON)) n |= FMASK(RCC_CR_PLLRDY); else n &= ~FMASK(RCC_CR_PLLRDY);
    st(a, n); return;
  }
  if (o == RCC_PLLCFGR_OFF) { if (ld(CX_RCC_BASE + RCC_CR_OFF) & (FMASK(RCC_CR_PLLON) | FMASK(RCC_CR_PLLRDY))) viol("PLLCFGR written while the PLL runs"); ev(EV_PLLCFG, v); st(a, v); return; }
  if (o == RCC_CFGR_OFF) {
    const uint32_t old = ld(a), sw = FGET(v, RCC_CFGR_SW);
    if (FGET(v, RCC_CFGR_HPRE) != FGET(old, RCC_CFGR_HPRE)) ev(EV_HPRE, FGET(v, RCC_CFGR_HPRE));
    uint32_t n = v & ~FMASK(RCC_CFGR_SWS); bool switched = false;
    if (sw == SW_PLL && FGET(old, RCC_CFGR_SW) != SW_PLL) {
      if (!(ld(CX_RCC_BASE + RCC_CR_OFF) & FMASK(RCC_CR_PLLRDY))) { viol("switch to PLL before it is ready"); n |= old & FMASK(RCC_CFGR_SWS); }
      else { n |= FVAL(RCC_CFGR_SWS, SW_PLL); switched = true; }
    } else n |= FVAL(RCC_CFGR_SWS, sw);
    st(a, n);
#if CX_FAM_G4
    if (switched && sysclk() > 80000000u && hpre_div() == 1u) viol("HPRE intermediate step missing: switched above 80 MHz with the AHB prescaler at /1 [web hal_g4_rcc.c]");
#endif
    if (switched) ev(EV_SWITCH, cxm_sysclk_hz() / 1000u);
    check_clock_limits(); return;
  }
  st(a, v);
}
/* ---------------- time ---------------- */
static void advance(uint64_t ns) {
  const uint64_t ms0 = t_ns / 1000000u; t_ns += ns; cxm.t_ns = t_ns;
  const uint64_t ms1 = t_ns / 1000000u;
  for (uint64_t m = ms0; m < ms1; ++m) if (ld(0xE000E010u) & 2u) SysTick_Handler();
  for (int i = 0; i < 6; ++i) {                                    /* usart bytes leave */
    us_t *u = &US[i]; const uintptr_t b = u->base;
    if (b == 0u) continue;
    const uint32_t brr = ld(b + USART_BRR_OFF); if (brr == 0u) continue;
    const bool lp = (i == 5); const double fck = (double)cxm_sysclk_hz();
    const double bit_ns = lp ? 1e9 * brr / (256.0 * fck) : 1e9 * brr / fck;
    while (u->ntx > 0 && (double)t_ns >= (double)u->next_ns) {
      u->wire[u->wh] = u->txf[0]; u->wts[u->wh] = u->next_ns; u->wh = (u->wh + 1u) % sizeof u->wire; for (int k = 1; k < u->ntx; ++k) u->txf[k - 1] = u->txf[k]; u->ntx--;
      u->next_ns = (u->next_ns > t_ns - 100000u ? u->next_ns : t_ns) + (uint64_t)(10.0 * bit_ns);
    }
    if (u->ntx > 0 && u->next_ns < t_ns) u->next_ns = t_ns;
  }
}
void cxm_run_us(uint32_t us) { for (uint32_t i = 0; i < us; ++i) advance(1000u); }
/* ---------------- usart ---------------- */
static uint32_t usart_isr(int i, uintptr_t b) {
  us_t *u = &US[i]; const uint32_t cr1 = ld(b + USART_CR1_OFF); uint32_t v = 0;
  const bool ue = (cr1 & FMASK(USART_CR1_UE)) != 0u, te = ue && (cr1 & FMASK(USART_CR1_TE)), re = ue && (cr1 & FMASK(USART_CR1_RE));
  if (te && u->ntx < 8) v |= FMASK(USART_ISR_TXE_TXFNF);
  if (te && u->ntx == 0 && t_ns >= u->next_ns) v |= FMASK(USART_ISR_TC);
  if (re && u->nrx > 0) v |= FMASK(USART_ISR_RXNE_RXFNE);
  if (u->ore) v |= FMASK(USART_ISR_ORE);
  if (te) v |= FMASK(USART_ISR_TEACK);
  if (re) v |= FMASK(USART_ISR_REACK);
  return v;
}
void cxm_usart_rx(int i, uint8_t b) { us_t *u = &US[i]; if (u->nrx < 8) u->rxf[u->nrx++] = b; else u->ore = true; }
uint32_t cxm_usart_wire(int i, uint8_t *o, uint32_t max) { return cxm_usart_wire_ts(i, o, NULL, max); }
uint32_t cxm_usart_wire_ts(int i, uint8_t *o, uint64_t *ts, uint32_t max) { us_t *u = &US[i]; uint32_t n = 0; while (u->wt != u->wh && n < max) { o[n] = u->wire[u->wt]; if (ts) ts[n] = u->wts[u->wt]; n++; u->wt = (u->wt + 1u) % sizeof u->wire; } return n; }
bool cxm_usart_irq_pending(int i) {
  const uintptr_t b = US[i].base; if (!b) return false;
  const uint32_t cr1 = ld(b + USART_CR1_OFF), isr = usart_isr(i, b);
  return ((cr1 & FMASK(USART_CR1_RXNEIE_RXFNEIE)) && (isr & FMASK(USART_ISR_RXNE_RXFNE))) || ((cr1 & FMASK(USART_CR1_TXEIE_TXFNFIE)) && (isr & FMASK(USART_ISR_TXE_TXFNF))) || ((isr & FMASK(USART_ISR_ORE)) && (ld(b + USART_CR3_OFF) & FMASK(USART_CR3_EIE)));
}
static uint32_t usart_rd(const win *w, uintptr_t b, uintptr_t o) {
  us_t *u = &US[w->idx];
  if (o == USART_ISR_OFF) return usart_isr(w->idx, b);
  if (o == USART_RDR_OFF) { if (u->nrx == 0) return 0; const uint8_t v = u->rxf[0]; for (int k = 1; k < u->nrx; ++k) u->rxf[k - 1] = u->rxf[k]; u->nrx--; return v; }
  return ld(b + o);
}
static void usart_wr(const win *w, uintptr_t b, uintptr_t o, uint32_t v) {
  us_t *u = &US[w->idx]; const bool ue = (ld(b + USART_CR1_OFF) & FMASK(USART_CR1_UE)) != 0u;
  if (o == USART_TDR_OFF) { if (ue && u->ntx < 8) { if (u->ntx == 0 && t_ns > u->next_ns) u->next_ns = t_ns; u->txf[u->ntx++] = (uint8_t)v; } else viol("TDR written with UE=0 or FIFO full"); return; }
  if (o == USART_ICR_OFF) { if (v & FMASK(USART_ICR_ORECF)) u->ore = false; return; }
  if ((o == USART_BRR_OFF || o == USART_CR2_OFF || o == USART_CR3_OFF) && ue) viol("USART BRR/CR2/CR3 written while UE=1");
  if (o == USART_CR1_OFF && ue && ((v ^ ld(b + o)) & (FMASK(USART_CR1_FIFOEN) | FMASK(USART_CR1_M0) | FMASK(USART_CR1_OVER8) | FMASK(USART_CR1_DEAT) | FMASK(USART_CR1_DEDT)))) viol("USART CR1 format bits changed while UE=1");
  st(b + o, v);
}
/* ---------------- spi ---------------- */
void cxm_spi_device(int i, uint8_t (*f)(void *, uint8_t), void *u) { SP[i].f = f; SP[i].u = u; }
/* ---------------- i2c ---------------- */
void cxm_i2c_slave(int i, uint8_t a, bool r16, uint8_t *regs, uint32_t n) { i2_t *x = &I2[i]; x->sl[x->nsl++] = (islave){ true, a, r16, regs, n }; }
static void i2c_step_write(i2_t *x) {       /* after a TXDR write or at START of a write phase */
  if (x->nbytes == 0u) { if (x->autoend) x->isr_stop = true; else x->isr_tc = true; x->isr_txis = false; return; }
  x->isr_txis = true;
}
static void i2c_cr2(i2_t *x, uint32_t v) {
  const bool start = (v & FMASK(I2C_CR2_START)) != 0u; x->rd = (v & FMASK(I2C_CR2_RD_WRN)) != 0u; x->autoend = (v & FMASK(I2C_CR2_AUTOEND)) != 0u; x->nbytes = FGET(v, I2C_CR2_NBYTES);
  if (!start) return;
  const uint8_t a7 = (uint8_t)(FGET(v, I2C_CR2_SADD) >> 1); x->cur = -1;
  for (int k = 0; k < x->nsl; ++k) if (x->sl[k].addr == a7) x->cur = k;
  x->isr_nack = x->isr_stop = x->isr_tc = x->isr_txis = x->isr_rxne = false;
  if (x->cur < 0) { x->isr_nack = true; if (x->autoend) x->isr_stop = true; x->nbytes = 0; return; }
  if (x->rd) { if (x->nbytes) { const islave *s = &x->sl[x->cur]; x->rxd = s->regs[x->ptr % s->n]; x->ptr++; x->isr_rxne = true; } }
  else { x->hdr_left = x->sl[x->cur].reg16 ? 2 : 1; x->hdr_n = 0; i2c_step_write(x); }
}
static void i2c_txdr(i2_t *x, uint8_t b) {
  islave *s = &x->sl[x->cur];
  if (x->hdr_left > 0) { if (s->reg16) x->ptr = x->hdr_left == 2 ? ((uint32_t)b << 8) : ((x->ptr & 0xFF00u) | b); else x->ptr = b; x->hdr_left--; }
  else { s->regs[x->ptr % s->n] = b; x->ptr++; }
  x->nbytes--; x->isr_txis = false; i2c_step_write(x);
}
static uint32_t i2c_isr(i2_t *x) {
  uint32_t v = 0; if (x->isr_txis) v |= FMASK(I2C_ISR_TXIS); if (x->isr_rxne) v |= FMASK(I2C_ISR_RXNE); if (x->isr_nack) v |= FMASK(I2C_ISR_NACKF); if (x->isr_stop) v |= FMASK(I2C_ISR_STOPF); if (x->isr_tc) v |= FMASK(I2C_ISR_TC);
  v |= FMASK(I2C_ISR_TXE); return v;
}
/* ---------------- adc ---------------- */
void cxm_adc_value(int a, int ch, uint16_t v) { if (a >= 1 && a <= 5 && ch >= 0 && ch < 32) ADV[a][ch] = v; }
static uint16_t adc_ovs(uint32_t cfgr2, bool on, uint16_t raw) {                   /* hardware oversampler: sum of 2^(OVSR+1) samples, shifted right by OVSS [RM, recall: shift 0..8]; the model's input is the 12-bit value the pin has */
  if (!on) return raw;
  const uint32_t ratio = 1u << (FGET(cfgr2, ADC_CFGR2_OVSR) + 1u), sh = FGET(cfgr2, ADC_CFGR2_OVSS);
  return (uint16_t)(((uint32_t)raw * ratio) >> sh);
}
#if CX_FAM_G4
static uint32_t adc_rd(const win *w, uintptr_t b, uintptr_t o) {
  ad_t *a = &AD[w->idx];
  if (o == ADC_ISR_OFF) {
    uint32_t v = 0; if (a->adrdy) v |= FMASK(ADC_ISR_ADRDY); if (a->jeos) v |= FMASK(ADC_ISR_JEOS) | FMASK(ADC_ISR_JEOC);
    if (a->conv_polls > 0 && --a->conv_polls == 0) a->eoc = true;
    if (a->eoc) v |= FMASK(ADC_ISR_EOC);
    return v;
  }
  if (o == ADC_CR_OFF) {
    uint32_t v = ld(b + o) & ~(FMASK(ADC_CR_ADCAL) | FMASK(ADC_CR_ADEN) | FMASK(ADC_CR_ADSTART));
    if (a->adcal) { if (++a->cal_polls > 40) { a->adcal = false; a->cal_done = true; a->age_since_cal = 0; } else v |= FMASK(ADC_CR_ADCAL); }
    else if (a->cal_done) a->age_since_cal++;
    if (a->aden) v |= FMASK(ADC_CR_ADEN);
    if (a->conv_polls > 0) v |= FMASK(ADC_CR_ADSTART);
    return v;
  }
  if (o == ADC_DR_OFF) { a->eoc = false; return a->dr; }
  if (o == ADC_JDR1_OFF) return a->jdr[0];
  if (o == ADC_JDR2_OFF) return a->jdr[1];
  return ld(b + o);
}
static void adc_wr(const win *w, uintptr_t b, uintptr_t o, uint32_t v) {
  ad_t *a = &AD[w->idx];
  if (o == ADC_ISR_OFF) { if (v & FMASK(ADC_ISR_ADRDY)) a->adrdy = false; if (v & FMASK(ADC_ISR_EOC)) a->eoc = false; if (v & FMASK(ADC_ISR_JEOS)) a->jeos = false; return; }
  if (o == ADC_CR_OFF) {
    const uint32_t old = ld(b + o);
    if ((v & FMASK(ADC_CR_ADVREGEN)) && (v & FMASK(ADC_CR_DEEPPWD))) viol("ADVREGEN set while DEEPPWD=1");
    if ((v & FMASK(ADC_CR_ADVREGEN)) && !(old & FMASK(ADC_CR_ADVREGEN)) && (old & FMASK(ADC_CR_DEEPPWD))) viol("regulator enabled without leaving deep power down");
    a->pwr = (v & FMASK(ADC_CR_ADVREGEN)) != 0u && !(v & FMASK(ADC_CR_DEEPPWD));
    if (v & FMASK(ADC_CR_ADCAL)) { if (!a->pwr) viol("ADCAL without regulator"); else if (a->aden) viol("ADCAL while ADC enabled"); else { a->adcal = true; a->cal_polls = 0; a->cal_done = false; } }
    if (v & FMASK(ADC_CR_ADEN)) {
      if (!a->pwr) viol("ADEN without regulator");
      else if (a->adcal) viol("ADEN during calibration");
      else if (a->cal_done && a->age_since_cal < 4) cxm.adc_aden_dropped++;       /* [web hal_g4_adc.c line 3483] ADEN set less than 4 ADC clock cycles after ADCAL cleared is ignored: the model counts register reads as ADC clocks */
      else if (!a->aden) { a->aden = true; a->adrdy = true; }
    }
    if (v & FMASK(ADC_CR_ADSTART)) { if (!a->adrdy && !a->aden) viol("ADSTART with ADC not enabled"); else { a->conv_polls = 3; a->eoc = false; a->dr = adc_ovs(ld(b + ADC_CFGR2_OFF), (ld(b + ADC_CFGR2_OFF) & FMASK(ADC_CFGR2_ROVSE)) != 0u, ADV[w->idx + 1][FGET(ld(b + ADC_SQR1_OFF), ADC_SQR1_SQ1)]); cxm.adc_conversions++; } }
    if (v & FMASK(ADC_CR_JADSTART)) a->jarmed = true;
    st(b + o, v & ~(FMASK(ADC_CR_ADCAL) | FMASK(ADC_CR_ADEN) | FMASK(ADC_CR_ADSTART) | FMASK(ADC_CR_JADSTART))); return;
  }
  st(b + o, v);
}
void cxm_adc_trigger(void) {
  for (int k = 0; k < 2; ++k) {
    ad_t *a = &AD[k]; const uintptr_t b = k == 0 ? CX_ADC1_BASE : CX_ADC2_BASE; const uint32_t j = ld(b + ADC_JSQR_OFF);
    if (!a->jarmed || FGET(j, ADC_JSQR_JEXTSEL) != 8u || FGET(j, ADC_JSQR_JEXTEN) != 1u) continue;        /* JEXTSEL 01000 = TIM1_TRGO2, rising edge [web ll_g4_adc.h LL_ADC_INJ_TRIG_EXT_TIM1_TRGO2] */
    if (FGET(ld(CX_TIM1_BASE + TIM_CR2_OFF), TIM_CR2_MMS2) != 7u || !(ld(CX_TIM1_BASE + TIM_CR1_OFF) & FMASK(TIM_CR1_CEN))) continue;   /* TIM1 must run and drive TRGO2 from OC4REF (MMS2 = 0111) */
    a->jdr[0] = ADV[k + 1][FGET(j, ADC_JSQR_JSQ1)]; a->jdr[1] = ADV[k + 1][FGET(j, ADC_JSQR_JSQ2)]; a->jeos = true; a->jarmed = true;
  }
}
#else
static uint32_t adc_rd(const win *w, uintptr_t b, uintptr_t o) {
  ad_t *a = &AD[w->idx];
  if (o == ADC_ISR_OFF) { uint32_t v = 0; if (a->adrdy) v |= FMASK(ADC_ISR_ADRDY); if (a->conv_polls > 0 && --a->conv_polls == 0) a->eoc = true; if (a->eoc) v |= FMASK(ADC_ISR_EOC); return v; }
  if (o == ADC_CR_OFF) { uint32_t v = ld(b + o) & ~(FMASK(ADC_CR_ADCAL) | FMASK(ADC_CR_ADEN) | FMASK(ADC_CR_ADSTART));
    if (a->adcal) { if (++a->cal_polls > 40) { a->adcal = false; a->cal_done = true; a->age_since_cal = 0; } else v |= FMASK(ADC_CR_ADCAL); } if (a->aden) v |= FMASK(ADC_CR_ADEN); return v; }
  if (o == ADC_DR_OFF) { a->eoc = false; return a->dr; }
  return ld(b + o);
}
static void adc_wr(const win *w, uintptr_t b, uintptr_t o, uint32_t v) {
  ad_t *a = &AD[w->idx];
  if (o == ADC_ISR_OFF) { if (v & FMASK(ADC_ISR_ADRDY)) a->adrdy = false; if (v & FMASK(ADC_ISR_EOC)) a->eoc = false; return; }
  if (o == ADC_CR_OFF) {
    a->pwr = (v & FMASK(ADC_CR_ADVREGEN)) != 0u;
    if (v & FMASK(ADC_CR_ADCAL)) { if (!a->pwr) viol("ADCAL without regulator"); else { a->adcal = true; a->cal_polls = 0; } }
    if ((v & FMASK(ADC_CR_ADEN)) && a->pwr && !a->adcal && !a->aden) { a->aden = true; a->adrdy = true; }
    if (v & FMASK(ADC_CR_ADSTART)) { if (!a->aden) viol("ADSTART with ADC not enabled"); else { const uint32_t m = ld(b + ADC_CHSELR_OFF); int c = 0; while (c < 31 && !((m >> c) & 1u)) c++; a->conv_polls = 3; a->eoc = false; a->dr = adc_ovs(ld(b + ADC_CFGR2_OFF), (ld(b + ADC_CFGR2_OFF) & FMASK(ADC_CFGR2_OVSE)) != 0u, ADV[1][c]); cxm.adc_conversions++; } }
    st(b + o, v & ~(FMASK(ADC_CR_ADCAL) | FMASK(ADC_CR_ADEN) | FMASK(ADC_CR_ADSTART))); return;
  }
  st(b + o, v);
}
void cxm_adc_trigger(void) { }
#endif
/* ---------------- tim ---------------- */
void cxm_tim1_break(bool on) { brk_active = on; if (on) { const uintptr_t b = CX_TIM1_BASE; st(b + TIM_SR_OFF, ld(b + TIM_SR_OFF) | FMASK(TIM_SR_BIF)); st(b + TIM_BDTR_OFF, ld(b + TIM_BDTR_OFF) & ~FMASK(TIM_BDTR_MOE)); } }
void cxm_tim_capture(int t, int ch, uint32_t v) { TCAP[t][ch] = v; TCAPF[t][ch] = true; uintptr_t b = 0; for (int k = 0; k < nw; ++k) if (W[k].kind == K_TIM && W[k].idx == t) b = W[k].base; if (b) st(b + TIM_SR_OFF, ld(b + TIM_SR_OFF) | (ch == 1 ? FMASK(TIM_SR_CC1IF) : FMASK(TIM_SR_CC2IF))); }
static uint32_t tim_rd(const win *w, uintptr_t b, uintptr_t o) {
  if (o == TIM_CCR1_OFF || o == TIM_CCR2_OFF) { const int ch = o == TIM_CCR1_OFF ? 1 : 2; if (TCAPF[w->idx][ch]) { TCAPF[w->idx][ch] = false; st(b + TIM_SR_OFF, ld(b + TIM_SR_OFF) & ~(ch == 1 ? FMASK(TIM_SR_CC1IF) : FMASK(TIM_SR_CC2IF))); return TCAP[w->idx][ch]; } }
  return ld(b + o);
}
static void tim_wr(const win *w, uintptr_t b, uintptr_t o, uint32_t v) {
  if (o == TIM_SR_OFF) { st(b + o, ld(b + o) & v); return; }                                    /* rc_w0 flags */
  if (o == TIM_BDTR_OFF && w->idx == 1) {
    uint32_t n = v; if (brk_active) n &= ~FMASK(TIM_BDTR_MOE);
    if ((v & FMASK(TIM_BDTR_MOE)) && brk_active) st(b + TIM_SR_OFF, ld(b + TIM_SR_OFF) | FMASK(TIM_SR_BIF));
    st(b + o, n); return;
  }
  st(b + o, v);
}
/* ---------------- fdcan ---------------- */
#if CX_FAM_G4
static uint32_t can_rd(const win *w, uintptr_t b, uintptr_t o) {
  cn_t *c = &CN[w->idx];
  if (o == FDCAN_TXFQS_OFF) return FVAL(FDCAN_TXFQS_TFFL, 3 - c->npend) | FVAL(FDCAN_TXFQS_TFGI, c->get) | FVAL(FDCAN_TXFQS_TFQPI, c->put) | (c->npend >= 3 ? FMASK(FDCAN_TXFQS_TFQF) : 0u);
  if (o == FDCAN_RXF0S_OFF) return FVAL(FDCAN_RXF0S_F0FL, c->rxfill) | FVAL(FDCAN_RXF0S_F0GI, c->rxget) | FVAL(FDCAN_RXF0S_F0PI, c->rxput);
  return ld(b + o);
}
static void can_wr(const win *w, uintptr_t b, uintptr_t o, uint32_t v) {
  cn_t *c = &CN[w->idx]; const uint32_t cccr = ld(b + FDCAN_CCCR_OFF); const bool cfg = (cccr & FMASK(FDCAN_CCCR_INIT)) && (cccr & FMASK(FDCAN_CCCR_CCE));
  if (o == FDCAN_CCCR_OFF) {
    uint32_t n = v; const bool init = (v & FMASK(FDCAN_CCCR_INIT)) != 0u;
    if (!init) n &= ~FMASK(FDCAN_CCCR_CCE);                                                       /* CCE clears with INIT */
    if (!(cccr & FMASK(FDCAN_CCCR_INIT)) && (v & FMASK(FDCAN_CCCR_CCE))) n &= ~FMASK(FDCAN_CCCR_CCE);   /* CCE can only be set while INIT=1 */
    if (v & FMASK(FDCAN_CCCR_CSR)) n |= FMASK(FDCAN_CCCR_CSA); else n &= ~FMASK(FDCAN_CCCR_CSA);
    if (cccr & FMASK(FDCAN_CCCR_INIT) && !(cccr & FMASK(FDCAN_CCCR_CCE)) && ((v ^ cccr) & (FMASK(FDCAN_CCCR_FDOE) | FMASK(FDCAN_CCCR_BRSE) | FMASK(FDCAN_CCCR_DAR) | FMASK(FDCAN_CCCR_PXHD)))) viol("CCCR option bits written without CCE");
    st(b + o, n); return;
  }
  if ((o == FDCAN_NBTP_OFF || o == FDCAN_DBTP_OFF || o == FDCAN_TDCR_OFF || o == FDCAN_RXGFC_OFF || o == FDCAN_TXBC_OFF) && !cfg) { viol("FDCAN configuration register written without INIT and CCE"); return; }
  if (o == FDCAN_TXBAR_OFF) {
    if (cccr & FMASK(FDCAN_CCCR_INIT)) { viol("TXBAR written while INIT=1"); return; }
    for (int i = 0; i < 3; ++i) if (v & (1u << i)) { if (c->npend >= 3) viol("transmit FIFO overrun"); c->pend[c->npend++] = i; c->put = (c->put + 1) % 3; }
    return;
  }
  if (o == FDCAN_RXF0A_OFF) { if (c->rxfill > 0) { c->rxfill--; c->rxget = (int)((v + 1u) % 3u); } return; }
  st(b + o, v);
}
void cxm_can_pump(int i) {
  cn_t *c = &CN[i];
  while (c->npend > 0) {
    const int idx = c->pend[0]; const uintptr_t e = CX_SRAMCAN_BASE + (uintptr_t)i * CX_SRAMCAN_SIZE + CX_SRAMCAN_TFQSA + (uintptr_t)idx * CX_SRAMCAN_TFQ_SIZE;
    const uint32_t t0 = ld(e), t1 = ld(e + 4u);
    if (c->ntxq < 8) {
      const int q = (c->txh + c->ntxq) % 8; c->txq[q].id = (t0 & CX_FDCAN_ELEMENT_MASK_STDID) >> 18; c->txq[q].fd = (t1 & CX_FDCAN_ELEMENT_MASK_FDF) != 0u; c->txq[q].brs = (t1 & CX_FDCAN_ELEMENT_MASK_BRS) != 0u;
      static const uint8_t L[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64 };
      c->txq[q].len = L[(t1 & CX_FDCAN_ELEMENT_MASK_DLC) >> 16];
      for (int k = 0; k < c->txq[q].len; ++k) c->txq[q].d[k] = (uint8_t)(ld(e + 8u + 4u * (uint32_t)(k / 4)) >> (8 * (k % 4)));
      c->ntxq++;
    }
    for (int k = 1; k < c->npend; ++k) c->pend[k - 1] = c->pend[k];
    c->npend--; c->get = (c->get + 1) % 3;
  }
}
uint32_t cxm_can_tx_frame(int i, uint32_t *id, uint8_t *len, uint8_t *d, bool *fd, bool *brs) {
  cn_t *c = &CN[i]; if (c->ntxq == 0) return 0; const int q = c->txh; *id = c->txq[q].id; *len = c->txq[q].len; *fd = c->txq[q].fd; *brs = c->txq[q].brs; memcpy(d, c->txq[q].d, c->txq[q].len); c->txh = (c->txh + 1) % 8; c->ntxq--; return 1;
}
void cxm_can_rx_frame(int i, uint32_t id, uint8_t dlc, const uint8_t *d, bool fd, bool brs) {
  cn_t *c = &CN[i]; if (c->rxfill >= 3) return;
  static const uint8_t L[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64 };
  const uintptr_t e = CX_SRAMCAN_BASE + (uintptr_t)i * CX_SRAMCAN_SIZE + CX_SRAMCAN_RF0SA + (uintptr_t)c->rxput * CX_SRAMCAN_RF0_SIZE;
  st(e, (id << 18) & CX_FDCAN_ELEMENT_MASK_STDID); st(e + 4u, ((uint32_t)dlc << 16) | (fd ? CX_FDCAN_ELEMENT_MASK_FDF : 0u) | (brs ? CX_FDCAN_ELEMENT_MASK_BRS : 0u));
  for (int k = 0; k < (L[dlc] + 3) / 4; ++k) { uint32_t w = 0; for (int j = 0; j < 4; ++j) { const int ix = 4 * k + j; if (ix < L[dlc]) w |= (uint32_t)d[ix] << (8 * j); } st(e + 8u + 4u * (uint32_t)k, w); }
  c->rxput = (c->rxput + 1) % 3; c->rxfill++;
}
#else
void cxm_can_pump(int i) { (void)i; }
uint32_t cxm_can_tx_frame(int i, uint32_t *id, uint8_t *len, uint8_t *d, bool *fd, bool *brs) { (void)i; (void)id; (void)len; (void)d; (void)fd; (void)brs; return 0; }
void cxm_can_rx_frame(int i, uint32_t id, uint8_t dlc, const uint8_t *d, bool fd, bool brs) { (void)i; (void)id; (void)dlc; (void)d; (void)fd; (void)brs; }
#endif
/* ---------------- gpio, nvic, flash ---------------- */
void cxm_gpio_in(char p, int pin, bool v) { const int i = p - 'A'; if (v) gpio_in[i] |= 1u << pin; else gpio_in[i] &= ~(1u << pin); }
bool cxm_gpio_out(char p, int pin) { for (int k = 0; k < nw; ++k) if (W[k].kind == K_GPIO && W[k].idx == p - 'A') return (ld(W[k].base + GPIO_ODR_OFF) >> pin) & 1u; return false; }
bool cxm_irq_enabled(int irq) { return (nvic_en[irq >> 5] >> (irq & 31)) & 1u; }
uint32_t cxm_irq_prio(int irq) { return nvic_pr[irq]; }
static void flash_wr(uintptr_t o, uint32_t v) {
  const uintptr_t b = CX_FLASH_BASE;
  if (o == FLASH_SR_OFF) { st(b + o, ld(b + o) & ~v); return; }                                               /* error and end-of-operation flags clear by writing 1 [web CMSIS: FLASH_SR bits are rc_w1] */
  if (o == FLASH_KEYR_OFF) { if (fl_keystate == 0u && v == 0x45670123u) fl_keystate = 1; else if (fl_keystate == 1u && v == 0xCDEF89ABu) { fl_unlocked = true; fl_keystate = 0; st(b + FLASH_CR_OFF, ld(b + FLASH_CR_OFF) & ~FMASK(FLASH_CR_LOCK)); } else { fl_keystate = 0; viol("wrong flash key sequence"); } return; }
  if (o == FLASH_CR_OFF) {
    if (v & FMASK(FLASH_CR_LOCK)) { fl_unlocked = false; fl_keystate = 0; st(b + o, v); return; }               /* LOCK is set by software and cleared only by the key sequence */
    if (!fl_unlocked) { viol("flash CR written while locked"); return; }
    st(b + o, v);
    if ((v & FMASK(FLASH_CR_PER)) && (v & FMASK(FLASH_CR_STRT))) {
      const uint32_t page = FGET(v, FLASH_CR_PNB); if (page >= 256u) { viol("erase page out of range"); return; }
      for (uint32_t i = 0; i < 2048u / 4u; ++i) flash_mem[page * 512u + i] = 0xFFFFFFFFu;
      cxm.flash_page_erases++;
      st(b + o, v & ~FMASK(FLASH_CR_STRT)); }
    return;
  }
  st(b + o, v);
}
/* ---------------- dispatch ---------------- */
uint32_t cxm_rd32(uintptr_t a) {
  win *w = find(a);
  if (!w) { if (a >= 0x08000000u && a < 0x08000000u + sizeof flash_mem) return flash_mem[(a - 0x08000000u) / 4u]; viol("read of an unmapped address"); return 0; }
  if (!clk_ok(w)) { viol("peripheral read with its clock gate off"); return 0; }
  const uintptr_t o = a - w->base;
  switch (w->kind) {
    case K_SYST: if (o == 8u) { advance(1000u); const uint32_t rv = ld(0xE000E014u); const uint64_t in_ms = t_ns % 1000000u; const uint64_t cyc = in_ms * cxm_sysclk_hz() / 1000000000u; return rv - (uint32_t)(cyc > rv ? rv : cyc); } return ld(a);
    case K_NVIC: if (o < 0x20u) return nvic_en[o / 4u]; if (o >= 0x300u) { uint32_t v = 0; for (int i = 0; i < 4; ++i) v |= (uint32_t)nvic_pr[(o - 0x300u) + (uintptr_t)i] << (8 * i); return v; } return ld(a);
    case K_USART: return usart_rd(w, w->base, o);
    case K_SPI: if (o == SPI_SR_OFF) return FMASK(SPI_SR_TXE) | (SP[w->idx].rxne ? FMASK(SPI_SR_RXNE) : 0u); if (o == SPI_DR_OFF) { viol("32-bit read of SPI DR"); return 0; } return ld(a);
    case K_I2C: if (o == I2C_ISR_OFF) return i2c_isr(&I2[w->idx]); if (o == I2C_RXDR_OFF) { i2_t *x = &I2[w->idx]; const uint8_t v = x->rxd; x->isr_rxne = false; if (x->nbytes > 0) x->nbytes--; if (x->nbytes > 0) { const islave *s = &x->sl[x->cur]; x->rxd = s->regs[x->ptr % s->n]; x->ptr++; x->isr_rxne = true; } else if (x->autoend) x->isr_stop = true; else x->isr_tc = true; return v; } return ld(a);
    case K_ADC: return adc_rd(w, w->base, o);
    case K_TIM: return tim_rd(w, w->base, o);
#if CX_FAM_G4
    case K_FDCAN: return can_rd(w, w->base, o);
#endif
    case K_GPIO: if (o == GPIO_IDR_OFF) { const uint32_t odr = ld(w->base + GPIO_ODR_OFF), mode = ld(w->base + GPIO_MODER_OFF); uint32_t v = gpio_in[w->idx]; for (int p = 0; p < 16; ++p) if (((mode >> (2 * p)) & 3u) == 1u) v = (v & ~(1u << p)) | (odr & (1u << p)); return v; } return ld(a);
    case K_FLMEM: return flash_mem[o / 4u];
    default: return ld(a);
  }
}
void cxm_wr32(uintptr_t a, uint32_t v) {
  win *w = find(a);
  if (!w) { viol("write to an unmapped address"); return; }
  if (!clk_ok(w)) { viol("peripheral write with its clock gate off"); return; }
  const uintptr_t o = a - w->base;
  switch (w->kind) {
    case K_RCC: rcc_write(a, v); return;
    case K_FLASH: if (o == FLASH_ACR_OFF) { if (FGET(v, FLASH_ACR_LATENCY) != FGET(ld(a), FLASH_ACR_LATENCY)) ev(EV_LATENCY, FGET(v, FLASH_ACR_LATENCY)); st(a, v); check_clock_limits(); return; } flash_wr(o, v); return;
    case K_PWR:
#if CX_FAM_G4
      if (o == PWR_CR5_OFF && !(v & FMASK(PWR_CR5_R1MODE))) ev(EV_BOOST, 0);
#endif
      st(a, v); check_clock_limits(); return;
    case K_SYST: st(a, v); return;
    case K_NVIC: if (o < 0x20u) { nvic_en[o / 4u] |= v; return; } if (o >= 0x300u) { const uintptr_t k = (o - 0x300u) * 1u; for (int i = 0; i < 4; ++i) nvic_pr[k + (uintptr_t)i] = (uint8_t)((v >> (8 * i)) & NVIC_IMPL_MASK); return; } st(a, v); return;
    case K_USART: usart_wr(w, w->base, o, v); return;
    case K_SPI: {
      if (o == SPI_DR_OFF) { viol("32-bit write to SPI DR"); return; }
      const uint32_t cr1 = ld(w->base + SPI_CR1_OFF);
      if (o == SPI_CR1_OFF && (cr1 & FMASK(SPI_CR1_SPE)) && (v & FMASK(SPI_CR1_SPE)) && ((v ^ cr1) & (FMASK(SPI_CR1_BR) | FMASK(SPI_CR1_CPOL) | FMASK(SPI_CR1_CPHA) | FMASK(SPI_CR1_MSTR) | FMASK(SPI_CR1_SSM)))) viol("SPI CR1 changed while SPE=1");
      if (o == SPI_CR2_OFF && (cr1 & FMASK(SPI_CR1_SPE))) viol("SPI CR2 changed while SPE=1");
      st(a, v); return; }
    case K_I2C: {
      i2_t *x = &I2[w->idx];
      if (o == I2C_CR2_OFF) { st(a, v & ~(FMASK(I2C_CR2_START) | FMASK(I2C_CR2_STOP))); i2c_cr2(x, v); if (v & FMASK(I2C_CR2_STOP)) { x->isr_stop = true; x->nbytes = 0; x->isr_txis = false; } return; }
      if (o == I2C_TXDR_OFF) { if (!x->isr_txis) viol("TXDR written without TXIS"); else if (x->cur >= 0) i2c_txdr(x, (uint8_t)v); return; }
      if (o == I2C_ICR_OFF) { if (v & FMASK(I2C_ICR_NACKCF)) x->isr_nack = false; if (v & FMASK(I2C_ICR_STOPCF)) x->isr_stop = false; return; }
      if (o == I2C_TIMINGR_OFF && (ld(w->base + I2C_CR1_OFF) & FMASK(I2C_CR1_PE))) viol("TIMINGR written while PE=1");
      st(a, v); return; }
    case K_ADCC: if (o == ADC_CCR_OFF && (AD[0].aden || AD[1].aden)) viol("ADC common CCR written while an ADC is enabled [RM, recall]"); st(a, v); return;
    case K_ADC: adc_wr(w, w->base, o, v); return;
    case K_TIM: tim_wr(w, w->base, o, v); return;
#if CX_FAM_G4
    case K_FDCAN: can_wr(w, w->base, o, v); return;
#endif
    case K_GPIO:
      if (o == GPIO_BSRR_OFF) { uint32_t odr = ld(w->base + GPIO_ODR_OFF); odr |= v & 0xFFFFu; odr &= ~(v >> 16); st(w->base + GPIO_ODR_OFF, odr); return; }
      st(a, v); return;
    case K_IWDG: ev(0x40 + (uint32_t)(o / 4u), v); st(a, v); return;
    case K_FLMEM: {
      const uint32_t cr = ld(CX_FLASH_BASE + FLASH_CR_OFF);
      if (!fl_unlocked || !(cr & FMASK(FLASH_CR_PG))) { viol("flash word written without unlock and PG"); return; }
      if (flash_mem[o / 4u] != 0xFFFFFFFFu) { viol("flash word programmed twice without erase"); return; }
      if ((o & 7u) == 0u) { fl_pg_half = 1; fl_pg_addr = a; } else if (!(fl_pg_half == 1 && a == fl_pg_addr + 4u)) viol("flash double word not written as two consecutive words");
      flash_mem[o / 4u] = v; if ((o & 7u) == 4u) cxm.flash_programmed_dwords++; return; }
    default: st(a, v); return;
  }
}
uint8_t cxm_rd8(uintptr_t a) {
  win *w = find(a);
  if (w && w->kind == K_FLMEM) return (uint8_t)(flash_mem[(a - w->base) / 4u] >> (8u * (a & 3u)));
  if (a >= 0x08000000u && a < 0x08000000u + sizeof flash_mem) return (uint8_t)(flash_mem[(a - 0x08000000u) / 4u] >> (8u * (a & 3u)));
  if (w && w->kind == K_SPI && a - w->base == SPI_DR_OFF) { if (!clk_ok(w)) { viol("SPI DR read with clock off"); return 0; } sp_t *s = &SP[w->idx]; s->rxne = false; return s->rx; }
  viol("8-bit read outside flash and SPI DR"); return 0;
}
void cxm_wr8(uintptr_t a, uint8_t v) {
  win *w = find(a);
  if (w && w->kind == K_SPI && a - w->base == SPI_DR_OFF) {
    if (!clk_ok(w)) { viol("SPI DR write with clock off"); return; }
    const uint32_t cr1 = ld(w->base + SPI_CR1_OFF); if (!(cr1 & FMASK(SPI_CR1_SPE)) || !(cr1 & FMASK(SPI_CR1_MSTR))) { viol("SPI DR written while disabled or not master"); return; }
    sp_t *s = &SP[w->idx]; s->rx = s->f ? s->f(s->u, v) : 0xFFu; s->rxne = true; advance(2000u); return;
  }
  viol("8-bit write outside SPI DR");
}
