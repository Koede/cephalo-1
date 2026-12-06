#include "cx_test.h"
static int n_checks, n_fail;
static uint32_t rng_state = 2463534242u;
void cxt_puts(const char *s) { size_t n = 0; while (s[n]) n++; cxt_write(s, n); }
void cxt_puti(long v) {
  char b[24]; int n = 0; unsigned long u = v < 0 ? (unsigned long)(-v) : (unsigned long)v;
  if (u == 0) b[n++] = '0';
  while (u) { b[n++] = (char)('0' + u % 10); u /= 10; }
  if (v < 0) cxt_write("-", 1);
  while (n) cxt_write(&b[--n], 1);
}
void cxt_putf(float v) {
  if (!(v == v)) { cxt_puts("nan"); return; }
  if (v < 0) { cxt_write("-", 1); v = -v; }
  if (v > 1e9f) { cxt_puts("big"); return; }
  long ip = (long)v; float fr = v - (float)ip; long f4 = (long)(fr * 100000.0f + 0.5f);
  if (f4 >= 100000) { ip++; f4 -= 100000; }
  cxt_puti(ip); cxt_write(".", 1);
  char d[5]; for (int i = 4; i >= 0; --i) { d[i] = (char)('0' + f4 % 10); f4 /= 10; }
  cxt_write(d, 5);
}
void cxt_begin(const char *suite) { n_checks = 0; n_fail = 0; cxt_puts("SUITE "); cxt_puts(suite); cxt_puts("\n"); }
void cxt_check(bool ok, const char *expr, const char *file, int line) {
  n_checks++;
  if (!ok) { n_fail++; cxt_puts("FAIL "); cxt_puts(file); cxt_puts(":"); cxt_puti(line); cxt_puts(" "); cxt_puts(expr); cxt_puts("\n"); }
}
int cxt_end(void) { cxt_puts(n_fail ? "RESULT FAIL checks=" : "RESULT PASS checks="); cxt_puti(n_checks); cxt_puts(" failed="); cxt_puti(n_fail); cxt_puts("\n"); return n_fail; }
int cxt_fails(void) { return n_fail; }
void cxt_seed(uint32_t s) { rng_state = s ? s : 1u; }
uint32_t cxt_rand(void) { uint32_t x = rng_state; x ^= x << 13; x ^= x >> 17; x ^= x << 5; rng_state = x; return x; }
