#include "cx/cx_esc.h"
static esc_t g_esc;
void hal_target_init(void);
/* On silicon esc_task_fast must be called from the ADC injected-end-of-conversion interrupt at 10 or 20 kHz and removed from the cooperative table: that interrupt glue is not written. */
int main(void) { esc_cfg c; hal_target_init(); esc_default_cfg(&c, false); esc_init(&g_esc, &c); for (;;) { esc_step(&g_esc, 0); } }
