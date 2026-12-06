/* STM32 target HAL (G474 flight, G431 ESC, G071 rotor).  UNTESTED ON SILICON.  Written from [recall] of the reference manuals: no datasheet or reference manual was read in this session.
   Register offsets and bit positions below are the first thing to check on the bench.  What is written and what is not:
     written (register level, from [recall]):  time (SysTick, 1 ms interrupt + down counter), gpio (from the generated pin table), IWDG, flash program/erase, TIM1 duty and break flags
     NOT written (stubs return 0 or false and count in g_hal_unimplemented):  ADC (single and injected), USART, FDCAN (message RAM layout), SPI, I2C, input capture, clock tree (PLL), TIM1 setup (dead time, break input, frequency), DMA, interrupts other than SysTick, RCC clock enables beyond what is listed
   The scheduler never needs interrupts except the ESC current loop, which on silicon must be driven from the ADC injected-end-of-conversion interrupt: that glue is also not written. */
#ifndef CX_HOST_BUILD
#define CX_WANT_PIN_TABLES 1
#include "cx/cx_hal.h"
#include "cx/cx_math.h"
#define R32(a) (*(volatile uint32_t *)(uintptr_t)(a))
#if defined(CX_TARGET_FLIGHT)
#define PINS CX_PINS_FC
#define NPINS CXP_FC_COUNT
#define GPIO_BASE 0x48000000u      /* [recall] G4: GPIOA..G at 0x48000000 + 0x400 * n */
#define CPU_HZ 16000000u           /* HSI16 after reset: the 170 MHz PLL setup is not written */
#elif defined(CX_TARGET_ESC)
#define PINS CX_PINS_ESC
#define NPINS CXP_ESC_COUNT
#define GPIO_BASE 0x48000000u
#define CPU_HZ 16000000u
#else
#define PINS CX_PINS_RO
#define NPINS CXP_RO_COUNT
#define GPIO_BASE 0x50000000u      /* [recall] G0: GPIOA.. at 0x50000000 + 0x400 * n */
#define CPU_HZ 16000000u
#endif
uint32_t g_hal_unimplemented;
static volatile uint32_t g_ms;
void SysTick_Handler(void) { g_ms++; }
static void systick_start(void) { R32(0xE000E014u) = CPU_HZ / 1000u - 1u; R32(0xE000E018u) = 0; R32(0xE000E010u) = 7u; }
uint32_t hal_time_us(hal_t *h) {
  (void)h; uint32_t ms, v;
  do { ms = g_ms; v = R32(0xE000E018u); } while (ms != g_ms);                                  /* read twice around the tick */
  return ms * 1000u + (CPU_HZ / 1000u - 1u - v) / (CPU_HZ / 1000000u);
}
static uint32_t port_base(char p) { return GPIO_BASE + 0x400u * (uint32_t)(p - 'A'); }
void hal_gpio_write(hal_t *h, uint8_t pin, bool level) { (void)h; if (pin >= NPINS) return; const uint32_t b = port_base(PINS[pin].port); R32(b + 0x18u) = level ? (1u << PINS[pin].pin) : (1u << (PINS[pin].pin + 16u)); }
bool hal_gpio_read(hal_t *h, uint8_t pin) { (void)h; if (pin >= NPINS) return false; return (R32(port_base(PINS[pin].port) + 0x10u) >> PINS[pin].pin) & 1u; }
void hal_target_init(void) {
  /* clock enables for the GPIO ports and USART/TIM/ADC are not written beyond GPIO: [recall] G4 RCC_AHB2ENR (0x4C) bits 0..6, G0 RCC_IOPENR (0x34) bits 0..5 */
#if defined(CX_TARGET_FLIGHT) || defined(CX_TARGET_ESC)
  R32(0x40021000u + 0x4Cu) |= 0x7Fu;
#else
  R32(0x40021000u + 0x34u) |= 0x3Fu;
#endif
  for (uint32_t i = 0; i < NPINS; ++i) if (PINS[i].kind == CXK_GPIO_OUT) { const uint32_t b = port_base(PINS[i].port); R32(b) = (R32(b) & ~(3u << (2u * PINS[i].pin))) | (1u << (2u * PINS[i].pin)); }
  systick_start();
}
/* ---- watchdog: IWDG at 0x40003000 [recall]: KR 0x00 (0xCCCC start, 0x5555 unlock, 0xAAAA reload), PR 0x04, RLR 0x08 */
void hal_wdg_kick(hal_t *h) { (void)h; R32(0x40003000u) = 0xAAAAu; }
uint8_t hal_reset_cause(hal_t *h) { (void)h; return 0; }   /* RCC_CSR flags not read yet */
/* ---- flash [recall] G4/G0: base 0x40022000, KEYR 0x08, SR 0x10 (BSY bit 16), CR 0x14 (PG bit 0, PER bit 1, PNB bits 3.., STRT bit 16, LOCK bit 31) ---- */
#define FL 0x40022000u
static void fl_wait(void) { while (R32(FL + 0x10u) & (1u << 16)) { } }
static void fl_unlock(void) { if (R32(FL + 0x14u) & (1u << 31)) { R32(FL + 0x08u) = 0x45670123u; R32(FL + 0x08u) = 0xCDEF89ABu; } }
#define FLASH_BASE_ADDR 0x08000000u
bool hal_flash_read(hal_t *h, uint32_t off, void *d, uint32_t n) { (void)h; const uint8_t *s = (const uint8_t *)(uintptr_t)(FLASH_BASE_ADDR + off); uint8_t *o = (uint8_t *)d; for (uint32_t i = 0; i < n; ++i) o[i] = s[i]; return true; }
bool hal_flash_erase_page(hal_t *h, uint32_t page) {
  (void)h; fl_unlock(); fl_wait(); R32(FL + 0x10u) = 0xFFFFu;
  R32(FL + 0x14u) = (1u << 1) | (page << 3); R32(FL + 0x14u) |= (1u << 16); fl_wait(); R32(FL + 0x14u) = 0; return (R32(FL + 0x10u) & 0xFAu) == 0;
}
bool hal_flash_write(hal_t *h, uint32_t off, const void *d, uint32_t n) {
  (void)h; if ((off & 7u) || (n & 7u)) return false;
  fl_unlock(); fl_wait(); R32(FL + 0x10u) = 0xFFFFu; R32(FL + 0x14u) = 1u;
  const uint32_t *s = (const uint32_t *)d; volatile uint32_t *p = (volatile uint32_t *)(uintptr_t)(FLASH_BASE_ADDR + off);
  for (uint32_t i = 0; i < n / 4u; i += 2) { p[i] = s[i]; p[i + 1] = s[i + 1]; fl_wait(); }
  R32(FL + 0x14u) = 0; return (R32(FL + 0x10u) & 0xFAu) == 0;
}
/* ---- TIM1 PWM [recall]: base 0x40012C00, CR1 0x00, EGR 0x14, CCMR1 0x18, CCMR2 0x1C, CCER 0x20, PSC 0x28, ARR 0x2C, CCR1..3 0x34..0x3C, BDTR 0x44 (MOE bit 15, BKE bit 12, BKP bit 13, AOE bit 14) ---- */
#define T1 0x40012C00u
void hal_pwm_set(hal_t *h, uint16_t a, uint16_t b, uint16_t c) { (void)h; R32(T1 + 0x34u) = a; R32(T1 + 0x38u) = b; R32(T1 + 0x3Cu) = c; }
void hal_pwm_enable(hal_t *h, bool en) { (void)h; if (en) R32(T1 + 0x44u) |= (1u << 15); else R32(T1 + 0x44u) &= ~(1u << 15); }
bool hal_pwm_break_flag(hal_t *h) { (void)h; return (R32(T1 + 0x10u) & (1u << 7)) != 0; }          /* SR.BIF */
void hal_pwm_break_clear(hal_t *h) { (void)h; R32(T1 + 0x10u) &= ~(1u << 7); }
bool hal_pwm_output_enabled(hal_t *h) { (void)h; return (R32(T1 + 0x44u) & (1u << 15)) != 0; }
/* ---- ADC: NOT written.  [recall] G4 ADC1 is at 0x50000000 (ISR 0x00, CR 0x08, SQR1 0x30, DR 0x40); channel selection from the pin table, calibration and the injected sequence for the ESC are all missing. ---- */
uint16_t hal_adc_read(hal_t *h, uint8_t ch) { (void)h; (void)ch; g_hal_unimplemented++; return 0; }
void hal_esc_sample(hal_t *h, cx_esc_raw *out) { (void)h; out->ia = out->ib = out->ic = 2048; out->vbus = 0; out->angle14 = 0; out->index_edge = false; out->enc_error = true; g_hal_unimplemented++; }
/* ---- USART: not written beyond the interface; the AF numbers, clock gating and the DE pin timing need the reference manual ---- */
void hal_uart_open(hal_t *h, uint8_t u, uint32_t baud, uint32_t flags) { (void)h; (void)u; (void)baud; (void)flags; g_hal_unimplemented++; }
uint16_t hal_uart_write(hal_t *h, uint8_t u, const uint8_t *d, uint16_t n) { (void)h; (void)u; (void)d; (void)n; g_hal_unimplemented++; return 0; }
uint16_t hal_uart_read(hal_t *h, uint8_t u, uint8_t *d, uint16_t max) { (void)h; (void)u; (void)d; (void)max; return 0; }
bool hal_uart_tx_idle(hal_t *h, uint8_t u) { (void)h; (void)u; return true; }
void hal_uart_set_dir(hal_t *h, uint8_t u, bool tx) { (void)h; (void)u; (void)tx; }
bool hal_can_send(hal_t *h, uint8_t bus, const cx_can_frame *f) { (void)h; (void)bus; (void)f; g_hal_unimplemented++; return false; }
bool hal_can_recv(hal_t *h, uint8_t bus, cx_can_frame *f) { (void)h; (void)bus; (void)f; return false; }
bool hal_spi_xfer(hal_t *h, uint8_t dev, const uint8_t *tx, uint8_t *rx, uint16_t n) { (void)h; (void)dev; (void)tx; (void)rx; (void)n; g_hal_unimplemented++; return false; }
bool hal_i2c_read(hal_t *h, uint8_t bus, uint8_t a, uint8_t reg, uint8_t *d, uint16_t n) { (void)h; (void)bus; (void)a; (void)reg; (void)d; (void)n; g_hal_unimplemented++; return false; }
bool hal_i2c_write(hal_t *h, uint8_t bus, uint8_t a, uint8_t reg, const uint8_t *d, uint16_t n) { (void)h; (void)bus; (void)a; (void)reg; (void)d; (void)n; g_hal_unimplemented++; return false; }
bool hal_capture_take(hal_t *h, uint8_t ch, uint32_t *t) { (void)h; (void)ch; (void)t; return false; }
#endif
