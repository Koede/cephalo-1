#include "cx/cx_rotor.h"
static rotor_t g_rotor;
void hal_target_init(void);
int main(void) { rotor_cfg c; hal_target_init(); rotor_default_cfg(&c, false); rotor_init(&g_rotor, &c); for (;;) { rotor_step(&g_rotor, 0); } }
