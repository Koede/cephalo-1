/* Test backend for QEMU mps2-an386 (Cortex-M4): output on the CMSDK UART0, exit through ARM semihosting (SYS_EXIT_EXTENDED). */
#include <stdint.h>
#include "cx_test.h"
#define UART0 0x40004000u
#define R32(a) (*(volatile uint32_t *)(uintptr_t)(a))
static void uart_init(void) { R32(UART0 + 0x10u) = 16u; R32(UART0 + 0x08u) = 1u; }
void cxt_write(const char *s, size_t n) { for (size_t i = 0; i < n; ++i) { while (R32(UART0 + 4u) & 1u) { } R32(UART0) = (uint8_t)s[i]; } }
void cxt_exit(int code) {
  static volatile uint32_t blk[2]; blk[0] = 0x20026u; blk[1] = (uint32_t)code;
  register uint32_t r0 __asm__("r0") = 0x20u; register volatile uint32_t *r1 __asm__("r1") = blk;
  __asm__ volatile("bkpt 0xAB" : "+r"(r0) : "r"(r1) : "memory");
  for (;;) { }
}
#ifdef SUITE
#define STR2(x) #x
#define STR(x) STR2(x)
#define CAT2(a, b) a##b
#define CAT(a, b) CAT2(a, b)
void CAT(run_, SUITE)(void);
int main(void) { uart_init(); cxt_begin(STR(SUITE)); CAT(run_, SUITE)(); const int f = cxt_end(); cxt_exit(f ? 1 : 0); return 0; }
#else
void cxt_qemu_uart_init(void) { uart_init(); }
#endif
