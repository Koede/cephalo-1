/* Instruction counts of the firmware tasks on QEMU (mps2-an386, -icount shift=0: 1 instruction = 1 ns of virtual time).  SysTick counts down at 25 MHz = one tick per 40 ns = 40 instructions,
   so each task is called N times in a loop and the total is divided.  Method: avionics bench cycle_estimate.py.  The loop overhead is measured with an empty call and subtracted.
   This counts INSTRUCTIONS of the compiled code against the HOST HAL (memory-backed peripherals): real register access, wait states and VFP latencies are not in the number. */
#include <stdint.h>
#include <string.h>
#include "cx_test.h"
#define R32(a) (*(volatile uint32_t *)(uintptr_t)(a))
void cxt_qemu_uart_init(void);
void cxt_exit(int code);
static uint32_t st_read(void) { return R32(0xE000E018u) & 0xFFFFFFu; }
static void st_start(void) { R32(0xE000E014u) = 0xFFFFFFu; R32(0xE000E018u) = 0; R32(0xE000E010u) = 5u; }   /* processor clock source, no interrupt */
typedef void (*fn_t)(void *);
static void nop_fn(void *c) { (void)c; }
static uint32_t measure(fn_t fn, void *ctx, uint32_t n) {
  const uint32_t t0 = st_read();
  for (uint32_t i = 0; i < n; ++i) fn(ctx);
  const uint32_t t1 = st_read();
  return ((t0 - t1) & 0xFFFFFFu);
}
static void report(const char *name, fn_t fn, void *ctx, uint32_t n, uint32_t base_ticks) {
  const uint32_t ticks = measure(fn, ctx, n); const uint32_t net = ticks > base_ticks ? ticks - base_ticks : 0;
  cxt_puts("ICOUNT "); cxt_puts(name); cxt_puts(" "); cxt_puti((long)((net * 40u) / n)); cxt_puts(" instructions per call (n="); cxt_puti((long)n); cxt_puts(")\n");
}
#if defined(ICOUNT_ESC)
#include "cx/cx_esc.h"
static esc_t g_esc;
int main(void) {
  cxt_qemu_uart_init(); st_start(); cxt_begin("icount_esc");
  esc_cfg c; hal_host_init(&g_esc.hal); g_esc.hal.gpio_in[CXP_ESC_FAULT_N] = 1; g_esc.hal.gpio_in[CXP_ESC_FAULT_BRK] = 1; esc_default_cfg(&c, false); esc_init(&g_esc, &c);
  g_esc.hal.esc.vbus = 3340; g_esc.hal.esc.ia = g_esc.hal.esc.ib = g_esc.hal.esc.ic = 2048;
  const uint32_t base = measure(nop_fn, 0, 2000);
  /* arm and run the loop at a typical operating point: 35 A in q, 2000 rpm: the FOC branch is taken */
  g_esc.armed = true; g_esc.state = ESC_ST_RUN; g_esc.iq_ref = 35.0f; g_esc.omega_e = 14.0f * 173.0f; g_esc.omega = 173.0f; g_esc.hal.esc.ia = 2300; g_esc.hal.esc.ib = 1800; g_esc.hal.esc.ic = 2100; g_esc.hal.esc.angle14 = 1000;
  esc_task_fast(&g_esc); esc_task_fast(&g_esc);
  if (g_esc.state != ESC_ST_RUN || !g_esc.hal.pwm_en_eff) { cxt_puts("FAIL: the icount fixture left the RUN state, the number would be for an early return\n"); cxt_exit(1); }
  report("esc_task_fast (FOC, run state)", esc_task_fast, &g_esc, 2000, base);
  if (g_esc.state != ESC_ST_RUN) { cxt_puts("FAIL: state changed during the measurement\n"); cxt_exit(1); }
  report("esc_task_speed", esc_task_speed, &g_esc, 2000, base);
  report("esc_task_comm (no frame)", esc_task_comm, &g_esc, 2000, base);
  report("esc_task_telem", esc_task_telem, &g_esc, 2000, base);
  report("esc_task_slow", esc_task_slow, &g_esc, 2000, base);
  cxt_exit(0); return 0;
}
#elif defined(ICOUNT_FLIGHT)
#include "cx/cx_flight.h"
#include "cx/cx_attitude.h"
static flight_t g_f; static att_t g_att; static ctrl_params g_cp; static ctrl_state g_cs; static ctrl_in g_in; static ctrl_out g_out;
static void att_call(void *c) { (void)c; static const float g[3] = {0.01f, 0.02f, 0.0f}, a[3] = {0.5f, 0.2f, 9.7f}; att_update(&g_att, g, a, 0.001f); }
static void ctrl_call(void *c) { (void)c; ctrl_update(&g_cp, &g_cs, &g_in, &g_out); }
static void ring_call(void *c) { static const uint8_t fr[8] = {0x7E, 33, 1, 1, 5, 0, 0, 0}; ring_parser p; ring_frame o; ring_parser_init(&p); (void)c; for (int i = 0; i < 8; ++i) (void)ring_parser_feed(&p, fr[i], (uint32_t)i, &o); }
static void fsm_call(void *c) { (void)c; fsm_t f; fsm_guard_in g = {0}; fsm_init(&f); (void)fsm_feed(&f, E_SELFTEST_OK, &g, 0); (void)fsm_fault_action(F_BATT_CRIT, S_PROP_FLY); }
int main(void) {
  cxt_qemu_uart_init(); st_start(); cxt_begin("icount_flight");
  const uint32_t base = measure(nop_fn, 0, 2000);
  att_init(&g_att, 1000.0f); report("att_update (mahony + 2 notches + low-pass)", att_call, 0, 2000, base);
  ctrl_params_flight(&g_cp); ctrl_init(&g_cs); g_cs.mode = CTRL_FLY; g_in.rng = 1.0f; g_in.rng_valid = true; g_in.flow_valid = true; g_in.accel[2] = 9.81f; g_in.cmd_z = 1.0f;
  report("ctrl_update (fly mode)", ctrl_call, 0, 2000, base);
  report("ring_parser_feed x8 bytes", ring_call, 0, 2000, base);
  report("fsm_feed + fsm_fault_action", fsm_call, 0, 2000, base);
  hal_host_init(&g_f.hal); flight_init(&g_f); g_f.fsm.state = S_PROP_FLY; g_f.cs.mode = CTRL_FLY; g_f.imu_ok = true;
  report("flight_task_ctrl (fly: ctrl + 2 CAN frames)", flight_task_ctrl, &g_f, 500, base);
  report("flight_task_fsm (faults + guards)", flight_task_fsm, &g_f, 500, base);
  report("flight_task_att (att + wdg)", flight_task_att, &g_f, 500, base);
  report("flight_task_imu (spi read)", flight_task_imu, &g_f, 500, base);
  report("flight_task_comm (idle poll)", flight_task_comm, &g_f, 500, base);
  cxt_exit(0); return 0;
}
#elif defined(ICOUNT_SENSOR)
#include "cx/cx_sboard.h"
static sboard_t g_sb;
int main(void) {
  cxt_qemu_uart_init(); st_start(); cxt_begin("icount_sensor");
  hal_host_init(&g_sb.hal); g_sb.hal.imu_present = true; g_sb.hal.flow_present = true; g_sb.hal.tof_present = true; g_sb.hal.tof_range_mm = 1000; g_sb.hal.flow_squal = 80; g_sb.hal.imu_acc[2] = 9.80665f;
  sb_cfg c; sb_default_cfg(&c); sb_init(&g_sb, &c);
  const uint32_t base = measure(nop_fn, 0, 2000);
  report("sb_task_link (idle poll)", sb_task_link, &g_sb, 2000, base);
  report("sb_task_imu (spi read + stream packet)", sb_task_imu, &g_sb, 2000, base);
  report("sb_task_flow (spi burst read)", sb_task_flow, &g_sb, 2000, base);
  report("sb_task_range (i2c read)", sb_task_range, &g_sb, 2000, base);
  cxt_exit(0); return 0;
}
#else
#include "cx/cx_rotor.h"
static rotor_t g_r;
int main(void) {
  cxt_qemu_uart_init(); st_start(); cxt_begin("icount_rotor");
  rotor_cfg c; hal_host_init(&g_r.hal); rotor_default_cfg(&c, false); rotor_init(&g_r, &c); g_r.hal.adc[CXP_RO_ADC_VIN] = 2820; g_r.ef_eff = 0x0F; g_r.ef_req = 0x0F;
  const uint32_t base = measure(nop_fn, 0, 2000);
  report("rotor_task_fast (VIN + fuse faults)", rotor_task_fast, &g_r, 2000, base);
  report("rotor_task_slow (locks + bus scheduling)", rotor_task_slow, &g_r, 2000, base);
  report("rotor_task_ring (idle poll)", rotor_task_ring, &g_r, 2000, base);
  report("rotor_task_wd", rotor_task_wd, &g_r, 2000, base);
  cxt_exit(0); return 0;
}
#endif
