#include "cx_test.h"
#ifndef SUITE
#error define SUITE
#endif
#define STR2(x) #x
#define STR(x) STR2(x)
#define CAT2(a, b) a##b
#define CAT(a, b) CAT2(a, b)
void CAT(run_, SUITE)(void);
#ifndef CX_QEMU_IMAGE
int main(void) { cxt_begin(STR(SUITE)); CAT(run_, SUITE)(); return cxt_end() ? 1 : 0; }
#endif
