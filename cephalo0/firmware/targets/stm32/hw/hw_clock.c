#include "hw_io.h"
#include "hw_clock.h"
#include "hw_calc.h"
#include "../regs/rcc.h"
#include "../regs/sys.h"
#include "../regs/gpio.h"
#define RCCB CX_RCC_BASE
#define FLB CX_FLASH_BASE
volatile uint32_t g_hw_clock_fail;
static bool wait_set(uintptr_t a, uint32_t m) { for (uint32_t i = 0; i < HW_SPIN; ++i) if ((RD32(a) & m) == m) return true; return false; }
bool hw_clock_init(void) {
  g_hw_clock_fail = 0;
#if CX_FAM_G4
  /* [web hal_g4_rcc.c, ll_g4_utils.c, ll_g4_pwr.h]  boost mode (R1MODE cleared) is needed above 150 MHz; flash latency 4 WS for 136 < HCLK <= 170 MHz in boost mode; PLLM field = M-1, PLLQ/PLLR field = (div/2)-1;
     above 80 MHz the AHB prescaler goes /2 first, then back to /1 after the switch (HAL_RCC_ClockConfig, "Intermediate step with HCLK prescaler 2") */
  SETB(RCCB + RCC_APB1ENR1_OFF, RCC_APB1ENR1_PWREN);
  CLRB(CX_PWR_BASE + PWR_CR5_OFF, PWR_CR5_R1MODE);
  MODF(FLB + FLASH_ACR_OFF, FLASH_ACR_LATENCY, 4u);
  SETB(FLB + FLASH_ACR_OFF, FLASH_ACR_PRFTEN); SETB(FLB + FLASH_ACR_OFF, FLASH_ACR_ICEN); SETB(FLB + FLASH_ACR_OFF, FLASH_ACR_DCEN);
  SETB(RCCB + RCC_CR_OFF, RCC_CR_HSEON);
  if (!wait_set(RCCB + RCC_CR_OFF, FMASK(RCC_CR_HSERDY))) { g_hw_clock_fail |= 1u; return false; }
  const uint32_t m = 2u, n = 85u, q = 4u, r = 2u;
  if (!hw_pll_ok(true, HW_HSE_HZ, m, n)) return false;
  WR32(RCCB + RCC_PLLCFGR_OFF, FMASK(RCC_PLLCFGR_PLLSRC_HSE) | FVAL(RCC_PLLCFGR_PLLM, m - 1u) | FVAL(RCC_PLLCFGR_PLLN, n) | FVAL(RCC_PLLCFGR_PLLQ, (q >> 1) - 1u) | FMASK(RCC_PLLCFGR_PLLQEN) | FVAL(RCC_PLLCFGR_PLLR, (r >> 1) - 1u) | FMASK(RCC_PLLCFGR_PLLREN));
  SETB(RCCB + RCC_CR_OFF, RCC_CR_PLLON);
  if (!wait_set(RCCB + RCC_CR_OFF, FMASK(RCC_CR_PLLRDY))) { g_hw_clock_fail |= 2u; return false; }
  MODF(RCCB + RCC_CFGR_OFF, RCC_CFGR_HPRE, 8u);                          /* AHB /2 (HPRE = 0b1000: RCC_CFGR_HPRE_DIV2 in the CMSIS header) */
  MODF(RCCB + RCC_CFGR_OFF, RCC_CFGR_SW, 3u);                            /* SW = PLL (RCC_CFGR_SW_PLL = 3) */
  if (!wait_set(RCCB + RCC_CFGR_OFF, FVAL(RCC_CFGR_SWS, 3u))) { g_hw_clock_fail |= 4u; return false; }
  for (volatile uint32_t i = 0; i < 100u; ++i) { }                      /* HAL waits 1 us before the last step */
  MODF(RCCB + RCC_CFGR_OFF, RCC_CFGR_HPRE, 0u);                          /* AHB /1 */
  MODF(RCCB + RCC_CCIPR_OFF, RCC_CCIPR_FDCANSEL, 1u);                    /* FDCAN kernel clock = PLL "Q" (RCC_FDCANCLKSOURCE_PLL = FDCANSEL_0, hal_g4_rcc_ex.h) */
#else
  /* [web hal_g0_rcc.c, ll_g0_utils.c]  PLLM field = M-1, PLLR field = R-1 (HAL RCC_PLLR_DIV2 = PLLR_0); SW = 2 selects PLLRCLK; flash 2 WS for 48 < HCLK <= 64 MHz; VCO input 4..8 MHz */
  MODF(FLB + FLASH_ACR_OFF, FLASH_ACR_LATENCY, 2u);
  SETB(FLB + FLASH_ACR_OFF, FLASH_ACR_PRFTEN); SETB(FLB + FLASH_ACR_OFF, FLASH_ACR_ICEN);
  const uint32_t m = 2u, n = 16u, r = 2u;
  if (!hw_pll_ok(false, 16000000u, m, n)) return false;
  WR32(RCCB + RCC_PLLCFGR_OFF, FMASK(RCC_PLLCFGR_PLLSRC_HSI) | FVAL(RCC_PLLCFGR_PLLM, m - 1u) | FVAL(RCC_PLLCFGR_PLLN, n) | FVAL(RCC_PLLCFGR_PLLR, r - 1u) | FMASK(RCC_PLLCFGR_PLLREN));
  SETB(RCCB + RCC_CR_OFF, RCC_CR_PLLON);
  if (!wait_set(RCCB + RCC_CR_OFF, FMASK(RCC_CR_PLLRDY))) { g_hw_clock_fail |= 2u; return false; }
  MODF(RCCB + RCC_CFGR_OFF, RCC_CFGR_SW, 2u);
  if (!wait_set(RCCB + RCC_CFGR_OFF, FVAL(RCC_CFGR_SWS, 2u))) { g_hw_clock_fail |= 4u; return false; }
#endif
  return true;
}
/* ---- peripheral clock gates: register and field per device ---- */
bool hw_periph_clock(uint8_t id) {
  switch (id) {
#if CX_FAM_G4
    case HWC_USART1: SETB(RCCB + RCC_APB2ENR_OFF, RCC_APB2ENR_USART1EN); return true;
    case HWC_USART2: SETB(RCCB + RCC_APB1ENR1_OFF, RCC_APB1ENR1_USART2EN); return true;
    case HWC_USART3: SETB(RCCB + RCC_APB1ENR1_OFF, RCC_APB1ENR1_USART3EN); return true;
    case HWC_UART4: SETB(RCCB + RCC_APB1ENR1_OFF, RCC_APB1ENR1_UART4EN); return true;
#ifdef RCC_APB1ENR1_UART5EN_Pos
    case HWC_UART5: SETB(RCCB + RCC_APB1ENR1_OFF, RCC_APB1ENR1_UART5EN); return true;
#endif
    case HWC_LPUART1: SETB(RCCB + RCC_APB1ENR2_OFF, RCC_APB1ENR2_LPUART1EN); return true;
    case HWC_SPI1: SETB(RCCB + RCC_APB2ENR_OFF, RCC_APB2ENR_SPI1EN); return true;
    case HWC_SPI2: SETB(RCCB + RCC_APB1ENR1_OFF, RCC_APB1ENR1_SPI2EN); return true;
    case HWC_SPI3: SETB(RCCB + RCC_APB1ENR1_OFF, RCC_APB1ENR1_SPI3EN); return true;
    case HWC_I2C1: SETB(RCCB + RCC_APB1ENR1_OFF, RCC_APB1ENR1_I2C1EN); return true;
    case HWC_I2C2: SETB(RCCB + RCC_APB1ENR1_OFF, RCC_APB1ENR1_I2C2EN); return true;
    case HWC_TIM1: SETB(RCCB + RCC_APB2ENR_OFF, RCC_APB2ENR_TIM1EN); return true;
    case HWC_TIM2: SETB(RCCB + RCC_APB1ENR1_OFF, RCC_APB1ENR1_TIM2EN); return true;
    case HWC_TIM3: SETB(RCCB + RCC_APB1ENR1_OFF, RCC_APB1ENR1_TIM3EN); return true;
    case HWC_TIM4: SETB(RCCB + RCC_APB1ENR1_OFF, RCC_APB1ENR1_TIM4EN); return true;
#ifdef RCC_APB1ENR1_TIM5EN_Pos
    case HWC_TIM5: SETB(RCCB + RCC_APB1ENR1_OFF, RCC_APB1ENR1_TIM5EN); return true;
#endif
    case HWC_FDCAN: SETB(RCCB + RCC_APB1ENR1_OFF, RCC_APB1ENR1_FDCANEN); return true;
    case HWC_ADC12: SETB(RCCB + RCC_AHB2ENR_OFF, RCC_AHB2ENR_ADC12EN); return true;
#else
    case HWC_USART1: SETB(RCCB + RCC_APBENR2_OFF, RCC_APBENR2_USART1EN); return true;
    case HWC_USART2: SETB(RCCB + RCC_APBENR1_OFF, RCC_APBENR1_USART2EN); return true;
#ifdef RCC_APBENR1_USART3EN_Pos
    case HWC_USART3: SETB(RCCB + RCC_APBENR1_OFF, RCC_APBENR1_USART3EN); return true;
#endif
    case HWC_SPI1: SETB(RCCB + RCC_APBENR2_OFF, RCC_APBENR2_SPI1EN); return true;
    case HWC_SPI2: SETB(RCCB + RCC_APBENR1_OFF, RCC_APBENR1_SPI2EN); return true;
    case HWC_I2C1: SETB(RCCB + RCC_APBENR1_OFF, RCC_APBENR1_I2C1EN); return true;
    case HWC_TIM1: SETB(RCCB + RCC_APBENR2_OFF, RCC_APBENR2_TIM1EN); return true;
    case HWC_TIM3: SETB(RCCB + RCC_APBENR1_OFF, RCC_APBENR1_TIM3EN); return true;
    case HWC_ADC: SETB(RCCB + RCC_APBENR2_OFF, RCC_APBENR2_ADCEN); return true;
#endif
    default: return false;
  }
}
/* ---- gpio ---- */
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
void hw_gpio_ports_on(void) {
#if CX_FAM_G4
  const uintptr_t a = RCCB + RCC_AHB2ENR_OFF;
  SETB(a, RCC_AHB2ENR_GPIOAEN); SETB(a, RCC_AHB2ENR_GPIOBEN); SETB(a, RCC_AHB2ENR_GPIOCEN); SETB(a, RCC_AHB2ENR_GPIODEN); SETB(a, RCC_AHB2ENR_GPIOEEN); SETB(a, RCC_AHB2ENR_GPIOFEN); SETB(a, RCC_AHB2ENR_GPIOGEN);
#else
  const uintptr_t a = RCCB + RCC_IOPENR_OFF;
  SETB(a, RCC_IOPENR_GPIOAEN); SETB(a, RCC_IOPENR_GPIOBEN); SETB(a, RCC_IOPENR_GPIOCEN); SETB(a, RCC_IOPENR_GPIODEN); SETB(a, RCC_IOPENR_GPIOFEN);
#ifdef RCC_IOPENR_GPIOEEN_Pos
  SETB(a, RCC_IOPENR_GPIOEEN);
#endif
#endif
}
void hw_gpio_config(char port, uint8_t pin, uint8_t mode, uint8_t af, bool od, bool fast, uint8_t pull) {
  const uintptr_t b = port_base(port); if (b == 0u || pin > 15u) return;
  const uint32_t sh2 = 2u * pin, m2 = 3u << sh2;
  if (mode == HWM_AF) { const uintptr_t r = b + GPIO_AFR_OFF + (pin >= 8u ? 4u : 0u); const uint32_t sh = 4u * (pin & 7u); WR32(r, (RD32(r) & ~(0xFu << sh)) | ((uint32_t)(af & 0xFu) << sh)); }   /* AF first, then the mode: no glitch on the pin */
  WR32(b + GPIO_OTYPER_OFF, (RD32(b + GPIO_OTYPER_OFF) & ~(1u << pin)) | ((od ? 1u : 0u) << pin));
  WR32(b + GPIO_OSPEEDR_OFF, (RD32(b + GPIO_OSPEEDR_OFF) & ~m2) | ((fast ? 3u : 1u) << sh2));
  WR32(b + GPIO_PUPDR_OFF, (RD32(b + GPIO_PUPDR_OFF) & ~m2) | ((uint32_t)(pull & 3u) << sh2));
  WR32(b + GPIO_MODER_OFF, (RD32(b + GPIO_MODER_OFF) & ~m2) | ((uint32_t)(mode & 3u) << sh2));
}
void hw_gpio_set(char port, uint8_t pin, bool level) { const uintptr_t b = port_base(port); if (b) WR32(b + GPIO_BSRR_OFF, level ? (1u << pin) : (1u << (pin + 16u))); }
bool hw_gpio_get(char port, uint8_t pin) { const uintptr_t b = port_base(port); return b ? ((RD32(b + GPIO_IDR_OFF) >> pin) & 1u) != 0u : false; }
/* ---- nvic (ARMv7-M and ARMv6-M, [ARM architecture: ISER at 0xE000E100, IPR at 0xE000E400, word access]) ---- */
void hw_irq_enable(uint16_t irq, uint8_t prio) {
  const uintptr_t ipr = 0xE000E400u + 4u * (irq >> 2), sh = 8u * (irq & 3u) + (8u - HW_PRIO_BITS);
  WR32(ipr, (RD32(ipr) & ~(0xFFu << (8u * (irq & 3u)))) | ((uint32_t)prio << sh));
  WR32(0xE000E100u + 4u * (irq >> 5), 1u << (irq & 31u));
}
