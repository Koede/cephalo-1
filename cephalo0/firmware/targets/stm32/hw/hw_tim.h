/* Timers: TIM1 three complementary PWM pairs with dead time and break (ESC), TIM3 50 Hz servo pulse (flight, park lock B), 1 MHz input capture time stamps (flight).  UNTESTED ON SILICON.
   Register map: regs/tim.h (ST CMSIS [web]).  Dead-time byte: hw_calc.c, checked against ST's __LL_TIM_CALC_DEADTIME for every ns. */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#define HW_PWM_HZ 20000u                          /* centre aligned, interface file: "20 kHz centre aligned" */
#define HW_PWM_DEAD_NS 500u                       /* [assumed] dead time; the gate driver and FET datasheets decide: to be set at bring-up */
#define HW_ADC_TRIG_PERMILLE 950u                 /* [assumed] injected ADC trigger: OC4REF of TIM1, this fraction of ARR (shunt topology unknown) */
uint16_t hw_tim1_arr(void);
bool hw_tim1_pwm_init(uint32_t dead_ns);          /* CKD=1, centre aligned mode 1, preload, complementary outputs, break input active low, MOE stays 0 */
void hw_tim1_duty(uint16_t a, uint16_t b, uint16_t c);
void hw_tim1_moe(bool on);
bool hw_tim1_moe_get(void);
bool hw_tim1_break_flag(void);
void hw_tim1_break_clear(void);
bool hw_tim3_servo_init(void);                    /* 1 MHz tick, 20 ms period, CH1 */
void hw_tim3_pulse_us(uint16_t us);
/* input capture */
enum { HWT_TIM2, HWT_TIM5, HWT_COUNT };
bool hw_cap_init(uint8_t timer);                  /* free running 1 MHz counter */
bool hw_cap_channel(uint8_t timer, uint8_t ch);   /* channel 1..4, rising edge, no filter */
bool hw_cap_take(uint8_t timer, uint8_t ch, uint32_t *stamp);
