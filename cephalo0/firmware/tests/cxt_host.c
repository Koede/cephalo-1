#include <unistd.h>
#include "cx_test.h"
void cxt_write(const char *s, size_t n) { while (n) { ssize_t k = write(1, s, n); if (k <= 0) return; s += k; n -= (size_t)k; } }
