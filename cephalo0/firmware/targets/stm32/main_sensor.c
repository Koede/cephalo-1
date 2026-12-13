/* Sensor board (STM32G031K8, Cortex-M0+): IMU 2, optical flow, time-of-flight, RS-485 link to the flight board.  UNTESTED ON SILICON. */
#include "cx/cx_sboard.h"
static sboard_t g_sb;
void hal_target_init(void);
int main(void) { sb_cfg c; hal_target_init(); sb_default_cfg(&c); sb_init(&g_sb, &c); for (;;) { sb_step(&g_sb, 0); } }
