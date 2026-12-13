/* ADC: regular conversions with 16x hardware oversampling, and on the ESC (G431) injected conversions of the phase currents triggered by TIM1.  UNTESTED ON SILICON.
   Sequence (regulator, calibration, enable with the ADRDY retry) follows ST's HAL [web hal_g4_adc.c, hal_g4_adc_ex.c, hal_g0_adc.c, ll_g4_adc.h].  Register map: regs/adc.h (ST CMSIS [web]). */
#pragma once
#include <stdint.h>
#include <stdbool.h>
bool hw_adc_parse(const char *fn, uint8_t *adc, uint8_t *ch);      /* "ADC2_IN13" -> adc 2, channel 13 (the strings of pins_gen.h) */
bool hw_adc_init(void);                                            /* clock, regulator, calibration, enable of every ADC the device has; false if one does not become ready */
bool hw_adc_read(uint8_t adc, uint8_t ch, uint16_t *code);         /* one regular conversion, 12-bit code after 16x oversampling and shift */
#if defined(CX_DEV_G431)
/* injected group: ADC1 ranks (ch1, ch2), ADC2 ranks (ch1, ch2), started by TIM1_TRGO2 rising edge.  Results by hw_adc_inj_get. */
bool hw_adc_inj_init(uint8_t a1_ch1, uint8_t a1_ch2, uint8_t a2_ch1, uint8_t a2_ch2);
void hw_adc_inj_irq(bool on);
bool hw_adc_inj_ready(void);                                       /* both ADCs have a finished group */
bool hw_adc_inj_get(uint16_t out[4]);                              /* true if both ADCs finished a group; clears the flags */
#endif
