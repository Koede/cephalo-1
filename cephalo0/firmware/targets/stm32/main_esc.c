#include "cx/cx_esc.h"
#include "hw/hw_io.h"
#include "hw/hw_adc.h"
#include "hw/hw_clock.h"
#include "regs/irq_dev.h"
static esc_t g_esc;
void hal_target_init(void);
/* The current loop runs from the injected-ADC end-of-sequence interrupt of ADC1 (trigger: TIM1 TRGO2 at the PWM period, ADC2 converts at the same trigger).  Highest priority; the speed loop, CAN and telemetry
   stay in the cooperative scheduler of main().  UNTESTED ON SILICON: the interrupt entry time and the loop's execution time against the 50 us period are measured by tools/timing_table.py on the M4F model only. */
void ADC1_2_IRQHandler(void) {
  uint32_t n = 0; while (!hw_adc_inj_ready() && n++ < 2000u) { }          /* ADC2 finishes with ADC1 (same trigger); bounded wait */
  esc_task_fast(&g_esc);
}
int main(void) {
  esc_cfg c; hal_target_init(); esc_default_cfg(&c, false); c.fast_in_isr = true; esc_init(&g_esc, &c);
  hw_adc_inj_irq(true); hw_irq_enable(IRQN_ADC1_2, 0u);
  for (;;) { esc_step(&g_esc, 0); }
}
