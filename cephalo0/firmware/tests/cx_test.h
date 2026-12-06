/* Tiny test framework: no stdio, no malloc.  The output backend cxt_write() is provided by cxt_host.c (write(1)) or cxt_qemu.c (UART). */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
void cxt_write(const char *s, size_t n);          /* backend */
void cxt_begin(const char *suite);
int cxt_end(void);                                  /* returns the number of failed checks */
void cxt_check(bool ok, const char *expr, const char *file, int line);
void cxt_puts(const char *s);
void cxt_putf(float v);
void cxt_puti(long v);
uint32_t cxt_rand(void);                            /* deterministic xorshift32 */
void cxt_seed(uint32_t s);
int cxt_fails(void);
#define CHECK(c) cxt_check((c), #c, __FILE__, __LINE__)
#define CHECK_NEAR(a, b, tol) do { float _a = (float)(a), _b = (float)(b), _t = (float)(tol); bool _ok = (_a - _b <= _t) && (_b - _a <= _t); \
  if (!_ok) { cxt_puts("  near: "); cxt_putf(_a); cxt_puts(" vs "); cxt_putf(_b); cxt_puts(" tol "); cxt_putf(_t); cxt_puts("\n"); } cxt_check(_ok, #a " ~ " #b, __FILE__, __LINE__); } while (0)
