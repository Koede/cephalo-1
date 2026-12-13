/* Pure arithmetic of the register values of the STM32 layer: baud divisors, dead time, CAN FD bit timing, I2C timing, SPI divider, PLL limits.  No register access, so the host tests can check
   every number.  Limits are copied from ST's public code where one exists (named in the comments): [web ST HAL/LL] = the files in vendor/ fetched by tools/fetch_vendor.sh. */
#pragma once
#include <stdint.h>
#include <stdbool.h>
/* USART: BRR for a kernel clock and a baud rate.  16x oversampling: BRR = fck / baud, must be >= 16 [RM, recall].  LPUART: BRR = 256 * fck / baud, 0x300 .. 0xFFFFF [RM, recall].  err_ppm = signed baud error. */
uint32_t hw_usart_brr(uint32_t fck, uint32_t baud, bool lpuart, int32_t *err_ppm);
/* TIM1 dead time: DTG byte for a dead time in ns, timer clock tim_hz, CKD = 1 (DTS = timer clock).  Same encoding as ST's __LL_TIM_CALC_DEADTIME [web ST LL]; the test compares both for every ns.  Returns 0 when too long (ST behaviour). */
uint8_t hw_dtg(uint32_t tim_hz, uint32_t ns);
uint32_t hw_dtg_ps(uint32_t tim_hz, uint8_t dtg);          /* the dead time a DTG byte produces, in ps [RM dead-time table, recall] */
/* FDCAN bit timing.  The limits are those the ST HAL asserts: nominal prescaler 1..512, SJW 1..128, TSEG1 1..256, TSEG2 1..128; data prescaler 1..32, SJW 1..16, TSEG1 1..32, TSEG2 1..16 [web ST HAL hal_g4_fdcan.h]. */
typedef struct { uint16_t presc, seg1, seg2, sjw; uint32_t tq_per_bit; uint32_t rate_hz; int32_t err_ppm; uint16_t sp_permille; } hw_can_bt;
bool hw_can_timing(uint32_t kernel_hz, uint32_t rate_hz, uint16_t sp_permille, bool data_phase, hw_can_bt *o);
/* I2C: TIMINGR for an I2C kernel clock and SCL rate (100 kHz standard, 400 kHz fast) following the equations of the reference manual [RM0440 I2C timing, recall] and the minimum times of the I2C-bus specification [UM10204, recall] */
typedef struct { uint8_t presc, scldel, sdadel, sclh, scll; uint32_t timingr; uint32_t scl_hz; } hw_i2c_t;
bool hw_i2c_timing(uint32_t clk_hz, uint32_t scl_hz, hw_i2c_t *o);
/* SPI: BR field (0..7, divide by 2^(BR+1)) for the fastest clock not above max_hz */
uint8_t hw_spi_br(uint32_t pclk_hz, uint32_t max_hz);
uint32_t hw_spi_hz(uint32_t pclk_hz, uint8_t br);
/* PLL limits from ST's LL utils [web ST LL]: G4 VCO input 2.66..16 MHz, VCO output 64..344 MHz, N 8..127; G0 VCO input 4..8 MHz, output 64..344 MHz, N 8..86 */
bool hw_pll_ok(bool g4, uint32_t src_hz, uint32_t m, uint32_t n);
