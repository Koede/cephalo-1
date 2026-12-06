/* Startup and vector table for Cortex-M4F (G4) and Cortex-M0+ (G0).  Vector tables list the core exceptions and the interrupts the firmware uses; the rest fall to Default_Handler.
   [recall] IRQ numbers of the STM32G0 and G4 are not listed here beyond the ones the HAL uses (none yet: the HAL polls).  UNTESTED ON SILICON. */
#include <stdint.h>
extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
extern int main(void);
void Reset_Handler(void);
void Default_Handler(void) { for (;;) { } }
void NMI_Handler(void) __attribute__((weak, alias("Default_Handler")));
void HardFault_Handler(void) __attribute__((weak, alias("Default_Handler")));
void SVC_Handler(void) __attribute__((weak, alias("Default_Handler")));
void PendSV_Handler(void) __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler(void) __attribute__((weak, alias("Default_Handler")));
#ifdef CX_CORTEX_M4
void MemManage_Handler(void) __attribute__((weak, alias("Default_Handler")));
void BusFault_Handler(void) __attribute__((weak, alias("Default_Handler")));
void UsageFault_Handler(void) __attribute__((weak, alias("Default_Handler")));
void DebugMon_Handler(void) __attribute__((weak, alias("Default_Handler")));
#endif
typedef void (*vec_t)(void);
__attribute__((section(".isr_vector"), used)) const vec_t g_vectors[] = {
  (vec_t)&_estack, Reset_Handler, NMI_Handler, HardFault_Handler,
#ifdef CX_CORTEX_M4
  MemManage_Handler, BusFault_Handler, UsageFault_Handler, 0, 0, 0, 0, SVC_Handler, DebugMon_Handler, 0, PendSV_Handler, SysTick_Handler,
#else
  0, 0, 0, 0, 0, 0, 0, SVC_Handler, 0, 0, PendSV_Handler, SysTick_Handler,
#endif
};
void Reset_Handler(void) {
#ifdef CX_CORTEX_M4
  *(volatile uint32_t *)0xE000ED88u |= (0xFu << 20);            /* CPACR: enable CP10 and CP11 (FPU) */
  __asm volatile("dsb\n isb");
#endif
  for (uint32_t *s = &_sidata, *d = &_sdata; d < &_edata;) *d++ = *s++;
  for (uint32_t *d = &_sbss; d < &_ebss;) *d++ = 0;
  (void)main();
  for (;;) { }
}
