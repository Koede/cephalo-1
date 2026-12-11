// Cycle benchmark of the three kernels on a Cortex-M4F under QEMU (mps2-an386) with -icount shift=0: one instruction = 1 ns of virtual time, SysTick counts at 25 MHz of virtual time.
// So (SysTick ticks x 40 ns) per call = instructions per call.  Instruction counts are exact for QEMU's model; cycles are estimated separately from the disassembly (cycle_estimate.py).
#include <stdint.h>
#include "controller.hpp"
#include "foc.hpp"
#include "imu_filter.hpp"

using namespace cephalo;

static volatile uint32_t* const UART_DATA = (volatile uint32_t*)0x40004000;
static volatile uint32_t* const UART_CTRL = (volatile uint32_t*)0x40004008;
static volatile uint32_t* const SYST_CSR = (volatile uint32_t*)0xE000E010;
static volatile uint32_t* const SYST_RVR = (volatile uint32_t*)0xE000E014;
static volatile uint32_t* const SYST_CVR = (volatile uint32_t*)0xE000E018;

static void putc_(char c) { *UART_DATA = (uint32_t)c; }
static void puts_(const char* s) { while (*s) putc_(*s++); }
static void putu(uint32_t v) { char b[12]; int n = 0; if (!v) b[n++] = '0'; while (v) { b[n++] = char('0' + v % 10); v /= 10; } while (n) putc_(b[--n]); }

static inline uint32_t tick() { return (*SYST_CVR) & 0xFFFFFF; }
// elapsed SysTick ticks (down counter) between two reads, no wrap inside a measurement (the loops are shorter than 0.67 s of virtual time)
static inline uint32_t elapsed(uint32_t a, uint32_t b) { return (a - b) & 0xFFFFFF; }

static volatile float sink;
static const int N = 2000;

static void report(const char* name, uint32_t ticks, int n, uint32_t empty_ticks) {
  // 40 ns per tick, 1 ns per instruction -> 40 instructions per tick; subtract the empty loop
  const uint32_t net = ticks > empty_ticks ? ticks - empty_ticks : 0;
  const uint32_t insn_x100 = (uint32_t)(((uint64_t)net * 40ull * 100ull) / (uint64_t)n);
  puts_("BENCH "); puts_(name); puts_(" insn_per_call_x100 "); putu(insn_x100); puts_("\n");
}

extern "C" void semihost_exit() {
  register uint32_t r0 __asm("r0") = 0x18;
  register uint32_t r1 __asm("r1") = 0x20026;
  __asm volatile("bkpt 0xAB" : : "r"(r0), "r"(r1) : "memory");
}

int main() {
  *UART_CTRL = 1;
  *SYST_RVR = 0xFFFFFF; *SYST_CVR = 0; *SYST_CSR = 5;
  puts_("BENCH start\n");
  // empty loop reference
  uint32_t t0 = tick();
  for (int i = 0; i < N; ++i) { sink = (float)i; }
  const uint32_t empty = elapsed(t0, tick());

  // 0. calibration of the instruction counter: a loop of exactly 2 instructions per iteration (subs, bne), 10000 iterations -> expect 200 (x100 = 200.00 insn per iteration would print 200)
  {
    uint32_t n = 10000;
    t0 = tick();
    __asm volatile("1: subs %0, %0, #1\n bne 1b" : "+r"(n) : : "cc");
    const uint32_t d = elapsed(t0, tick());
    report("calibration_2_insn_loop", d, 10000, 0);
  }
  // 1. controller, FLY mode with flow and range valid (the normal path)
  {
    CtrlState s; ctrl_init(s);
    s.mode = MODE_FLY; s.near_flag = 0; s.v_init = 0; s.z = 0.8f; s.z_cmd = 0.8f; s.sc = 1.0f;
    CtrlIn in{}; in.gyro[0] = 0.01f; in.gyro[1] = -0.02f; in.gyro[2] = 0.005f; in.flow[0] = 0.05f; in.flow[1] = -0.03f; in.flow_valid = true; in.rng = 0.82f; in.rng_valid = true;
    in.accel[0] = 0.1f; in.accel[1] = -0.1f; in.accel[2] = 9.9f; in.cmd_pos[0] = 0.1f; in.cmd_pos[1] = 0.0f; in.cmd_z = 0.8f; in.cmd_psi = 0.05f; in.cmd_land = false;
    CtrlOut out{};
    t0 = tick();
    for (int i = 0; i < N; ++i) { ctrl_update(s, in, out); in.gyro[0] = out.diag[0] * 0.1f; }
    const uint32_t d = elapsed(t0, tick());
    sink = out.omega_A;
    report("controller_fly", d, N, empty);
    // SPOOL mode path (calibration) for comparison
    CtrlState s2; ctrl_init(s2);
    in.flow_valid = false;
    t0 = tick();
    for (int i = 0; i < 400; ++i) ctrl_update(s2, in, out);
    const uint32_t d2 = elapsed(t0, tick());
    report("controller_spool_cal", d2, 400, empty / 5);
  }
  // 2. FOC step
  {
    FocParams p; foc_default_params(p);
    FocState st; foc_init(st);
    FocIn in{}; in.adc_ia = 2100; in.adc_ib = 1990; in.adc_vbus = (uint16_t)(29.6f / p.vbus_per_count); in.angle14 = 1234; in.omega_e = 2100.0f; in.id_ref = 0.0f; in.iq_ref = 20.0f;
    FocOut out{};
    t0 = tick();
    for (int i = 0; i < N; ++i) { foc_step(p, st, in, out); in.angle14 = (uint16_t)((in.angle14 + 37) & 0x3FFF); }
    const uint32_t d = elapsed(t0, tick());
    sink = (float)out.ccr[0];
    report("foc_step", d, N, empty);
  }
  // 3. gyro chain and attitude filters
  {
    GyroChain g; gyro_chain_init(g, 1000.0f); gyro_chain_set_rotor_hz(g, 28.0f, 1000.0f);
    float in[3] = {0.1f, -0.05f, 0.02f}, out[3];
    t0 = tick();
    for (int i = 0; i < N; ++i) { gyro_chain_run(g, in, out); in[0] = out[0] + 0.01f; }
    uint32_t d = elapsed(t0, tick());
    sink = out[0];
    report("gyro_chain_run_3axis", d, N, empty);
    t0 = tick();
    for (int i = 0; i < 200; ++i) gyro_chain_set_rotor_hz(g, 28.0f + 0.01f * (float)i, 1000.0f);
    d = elapsed(t0, tick());
    report("gyro_chain_set_rotor_hz", d, 200, empty / 10);
    Quat q;
    const float gy[3] = {0.01f, 0.02f, -0.01f}; float acc[3] = {0.5f, -0.3f, 9.7f};
    t0 = tick();
    for (int i = 0; i < N; ++i) { madgwick_update(q, gy, acc, 0.1f, 0.001f); acc[0] = 0.5f + q.x; }
    d = elapsed(t0, tick());
    sink = q.w;
    report("madgwick_update", d, N, empty);
    Quat q2;
    t0 = tick();
    for (int i = 0; i < N; ++i) { complementary_update(q2, gy, acc, 1.0f, 0.001f); acc[0] = 0.5f + q2.x; }
    d = elapsed(t0, tick());
    sink = q2.w;
    report("complementary_update", d, N, empty);
  }
  puts_("BENCH done\n");
  semihost_exit();
  for (;;) {}
}
