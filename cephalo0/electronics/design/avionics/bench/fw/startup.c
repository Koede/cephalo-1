// Minimal start-up for the QEMU benchmark: vector table, FPU enable, .data copy, .bss clear, call main.
#include <stdint.h>
extern uint32_t _etext, _sdata, _edata, _sbss, _ebss, _estack;
extern int main(void);
void Reset_Handler(void);
void Default_Handler(void) { for (;;) {} }
__attribute__((section(".vectors"), used)) void (*const vectors[])(void) = {
  (void (*)(void))(&_estack), Reset_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,
};
void Reset_Handler(void) {
  *(volatile uint32_t*)0xE000ED88 |= (0xFu << 20);       // CPACR: full access to CP10 and CP11 (FPU)
  __asm volatile("dsb\n isb");
  uint32_t* src = &_etext;
  for (uint32_t* d = &_sdata; d < &_edata;) *d++ = *src++;
  for (uint32_t* d = &_sbss; d < &_ebss;) *d++ = 0;
  main();
  for (;;) {}
}
// newlib stubs
void* _sbrk(int incr) { static char* h = 0; extern char _heap; if (!h) h = &_heap; char* p = h; h += incr; return p; }
int _write(int f, char* p, int n) { (void)f; (void)p; return n; }
int _read(int f, char* p, int n) { (void)f; (void)p; (void)n; return 0; }
int _close(int f) { (void)f; return -1; }
int _lseek(int f, int o, int w) { (void)f; (void)o; (void)w; return 0; }
int _fstat(int f, void* s) { (void)f; (void)s; return 0; }
int _isatty(int f) { (void)f; return 1; }
void _exit(int c) { (void)c; for (;;) {} }
int _kill(int p, int s) { (void)p; (void)s; return -1; }
int _getpid(void) { return 1; }
