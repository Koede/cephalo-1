/* Startup and vector table for Cortex-M4F (G474, G431) and Cortex-M0+ (G071, G031).  UNTESTED ON SILICON.
   The device interrupt list is generated (regs/irq_dev.h from the CMSIS IRQn_Type of ST's device header [web]); every vector not defined by the firmware falls to Default_Handler through a weak alias.
   Slot = 16 + IRQ number (ARM architecture exception model). */
#include <stdint.h>
#include "regs/irq_dev.h"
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
#define CX_DECL(n, i) void n##_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
CX_IRQ_LIST(CX_DECL)
#undef CX_DECL
typedef void (*vec_t)(void);
#define CX_SLOT(n, i) [16 + (i)] = n##_IRQHandler,
__attribute__((section(".isr_vector"), used)) const vec_t g_vectors[16 + CX_IRQ_COUNT] = {
  (vec_t)&_estack, Reset_Handler, NMI_Handler, HardFault_Handler,
#ifdef CX_CORTEX_M4
  [4] = MemManage_Handler, [5] = BusFault_Handler, [6] = UsageFault_Handler, [12] = DebugMon_Handler,
#endif
  [11] = SVC_Handler, [14] = PendSV_Handler, [15] = SysTick_Handler,
  CX_IRQ_LIST(CX_SLOT)
};
void Reset_Handler(void) {
#ifdef CX_CORTEX_M4
  *(volatile uint32_t *)0xE000ED88u |= (0xFu << 20);            /* CPACR: enable CP10 and CP11 (FPU) [ARM architecture] */
  __asm volatile("dsb\n isb");
#endif
  for (uint32_t *s = &_sidata, *d = &_sdata; d < &_edata;) *d++ = *s++;
  for (uint32_t *d = &_sbss; d < &_ebss;) *d++ = 0;
  (void)main();
  for (;;) { }
}
