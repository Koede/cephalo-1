#include <math.h>
#include <string.h>
#include "cx_test.h"
#include "motor_model.h"
#include "cx/cx_math.h"

typedef struct { esc_t e; mplant m; uint8_t seq; uint32_t ticks; float t_ms; } rig;
static bool g_wind_ntc = true;                    /* D1: the rig has the winding sensor unless a test switches it off (the shipping default of esc_cfg is off: no pin) */
static void rig_init(rig *r, bool b, float vbus) {
  hal_host_init(&r->e.hal); esc_cfg c; esc_default_cfg(&c, b); c.winding_ntc = g_wind_ntc; esc_init(&r->e, &c); mplant_init(&r->m, &c, vbus);
  r->e.hal.gpio_in[CXP_ESC_FAULT_N] = 1; r->e.hal.gpio_in[CXP_ESC_FAULT_BRK] = 1; r->seq = 0; r->ticks = 0;
}
static void rig_tick(rig *r) { mplant_sample(&r->m, &r->e); esc_step(&r->e, 100); mplant_advance(&r->m, &r->e, 100e-6f); r->ticks++; }
static void rig_run_ms(rig *r, float ms, uint8_t mode, float w, float tq, uint16_t flags) {
  const uint32_t n = (uint32_t)(ms * 10.0f);
  for (uint32_t i = 0; i < n; ++i) { if (i % 20u == 0) esc_send(&r->e, mode, w, tq, flags, r->seq++); rig_tick(r); }
}
/* pull the telemetry frames the ESC sent */
static bool last_telem(rig *r, esc_telem *t) {
  bool got = false; hal_t *h = &r->e.hal; uint8_t node = r->e.cfg.node;
  while (h->can_txt[0] != h->can_txh[0]) { cx_can_frame f = h->can_tx[0][h->can_txt[0]]; h->can_txt[0] = (uint8_t)((h->can_txt[0] + 1u) % 16u); if (can_unpack_telem(&f, node, t)) got = true; }
  return got;
}

static void test_current_step(void) {
  rig r; rig_init(&r, false, 29.6f); r.m.locked = true; r.m.j = 1.0f;
  rig_run_ms(&r, 5, ESC_MODE_ARM, 0, 0, ESC_FLAG_ARM);                 /* arm */
  r.e.hal.gpio_in[CXP_ESC_FAULT_N] = 1;
  /* inject a q-current reference directly (the speed loop is bypassed for this test): hold the state RUN with the speed loop disabled by a zero torque limit */
  rig_run_ms(&r, 3, ESC_MODE_SPEED, 0, 0.001f, ESC_FLAG_ARM);
  CHECK(r.e.state == ESC_ST_RUN);
  r.e.iq_ref = 20.0f; float t10 = -1, t90 = -1, peak = 0, id_max = 0;
  for (int k = 0; k < 120; ++k) {
    if (k % 20 == 0) esc_send(&r.e, ESC_MODE_SPEED, 0, 0.001f, ESC_FLAG_ARM, r.seq++);
    r.e.iq_ref = 20.0f; r.e.id_ref = 0.0f;                              /* the speed task would overwrite it, so it is forced each tick: this isolates the current loop */
    rig_tick(&r);
    const float iq = r.e.iq; const float tms = (float)(k + 1) * 0.1f;
    if (t10 < 0 && iq >= 2.0f) { t10 = tms; }
    if (t90 < 0 && iq >= 18.0f) { t90 = tms; }
    if (iq > peak) { peak = iq; }
    if (k > 40 && fabsf(r.e.id) > id_max) { id_max = fabsf(r.e.id); }
  }
  cxt_puts("  current step 0 to 20 A (10 kHz loop, 500 Hz design bandwidth): 10-90 percent rise "); cxt_putf(t90 - t10); cxt_puts(" ms, peak "); cxt_putf(peak); cxt_puts(" A, final iq ");
  cxt_putf(r.e.iq); cxt_puts(" A, |id| after 4 ms max "); cxt_putf(id_max); cxt_puts(" A\n");
  CHECK(t10 > 0 && t90 > 0 && (t90 - t10) < 1.0f);                       /* a 500 Hz loop has a 0.7 ms 10-90 rise before the 1.5 sample delay */
  CHECK(peak < 20.0f * 1.15f); CHECK_NEAR(r.e.iq, 20.0f, 0.4f); CHECK(id_max < 1.0f);
}
static void test_voltage_limit(void) {
  rig r; rig_init(&r, false, 29.6f); r.m.j = 1e6f; r.m.w_m = 173.0f; r.m.kq = 0;   /* rotor held at 173 rad/s by a huge inertia: back EMF 9.1 V */
  rig_run_ms(&r, 5, ESC_MODE_ARM, 0, 0, ESC_FLAG_ARM); rig_run_ms(&r, 5, ESC_MODE_SPEED, 173.0f, 0.001f, ESC_FLAG_ARM);
  r.m.vbus = 21.5f;                                           /* the bus sags (start needed 26.4 V; the run minimum is 21 V) */
  float vmax_seen = 0, vlim = r.e.cfg.m_max * 21.5f * 0.57735027f;
  for (int k = 0; k < 200; ++k) {
    if (k % 20 == 0) esc_send(&r.e, ESC_MODE_SPEED, 173.0f, 0.001f, ESC_FLAG_ARM, r.seq++);
    r.e.iq_ref = 40.0f; r.e.id_ref = 0.0f; rig_tick(&r);
    const float v = sqrtf(r.e.vd * r.e.vd + r.e.vq * r.e.vq); if (v > vmax_seen) vmax_seen = v;
  }
  cxt_puts("  voltage limit at 21.5 V bus: |v| max "); cxt_putf(vmax_seen); cxt_puts(" V of "); cxt_putf(vlim); cxt_puts(" V, iq reached "); cxt_putf(r.e.iq); cxt_puts(" A of 40 commanded\n");
  CHECK(vmax_seen <= vlim * 1.0001f); CHECK(r.e.iq < 40.0f - 1.0f);
  /* no wind-up: a drop of the command to 5 A is followed within 2 ms */
  float t_back = -1;
  for (int k = 0; k < 60; ++k) { if (k % 20 == 0) esc_send(&r.e, ESC_MODE_SPEED, 173.0f, 0.001f, ESC_FLAG_ARM, r.seq++); r.e.iq_ref = 5.0f; rig_tick(&r); if (t_back < 0 && fabsf(r.e.iq - 5.0f) < 0.5f) t_back = (float)(k + 1) * 0.1f; }
  cxt_puts("  after the command drops to 5 A: within 0.5 A after "); cxt_putf(t_back); cxt_puts(" ms\n");
  CHECK(t_back > 0 && t_back < 3.0f);
}
static void test_speed_loop(void) {
  rig r; rig_init(&r, false, 29.6f);
  rig_run_ms(&r, 5, ESC_MODE_ARM, 0, 0, ESC_FLAG_ARM);
  CHECK(r.e.state == ESC_ST_COAST || r.e.state == ESC_ST_WAIT_ARM || r.e.state == ESC_ST_INIT || r.e.armed);
  float t95 = -1, peak = 0, max_iq = 0;
  const float target = 173.68f;
  for (int k = 0; k < 45000; ++k) {          /* 4.5 s */
    if (k % 20 == 0) esc_send(&r.e, ESC_MODE_SPEED, target, 3.6f, ESC_FLAG_ARM, r.seq++);
    rig_tick(&r);
    if (t95 < 0 && r.m.w_m >= 0.95f * target) { t95 = (float)k * 1e-4f; }
    if (r.m.w_m > peak) { peak = r.m.w_m; }
    if (fabsf(r.m.iq) > max_iq) { max_iq = fabsf(r.m.iq); }
  }
  cxt_puts("  speed step 0 to 173.68 rad/s (rotor A, J 0.0278, aero kQ w^2): 95 percent at "); cxt_putf(t95); cxt_puts(" s, overshoot "); cxt_putf((peak - target) / target * 100.0f); cxt_puts(" percent, final "); cxt_putf(r.m.w_m);
  cxt_puts(" rad/s, max |iq| "); cxt_putf(max_iq); cxt_puts(" A, max iq in plant "); cxt_putf(r.m.max_iq); cxt_puts("\n");
  CHECK(r.e.state == ESC_ST_RUN); CHECK(t95 > 0.0f && t95 < 3.0f); CHECK(peak < target * 1.03f); CHECK_NEAR(r.m.w_m, target, target * 0.005f);
  CHECK(max_iq < 45.0f * 1.05f);                                          /* current limit 45 A */
  CHECK(r.e.hal.pwm_en_eff);
  /* hover torque check: iq = Q / (1.5 Ke) = kQ w^2 / 0.07875 = 35.3 A [repo body_spec hover Iq] */
  CHECK_NEAR(r.m.iq, 9.22e-5f * target * target / (1.5f * 0.0525f), 1.0f);
  /* brake to 0.5 rad/s: regenerative, bus never above 35 V in this model because the bus is stiff; torque limit respected */
  float t_stop = -1;
  for (int k = 0; k < 40000; ++k) { if (k % 20 == 0) esc_send(&r.e, ESC_MODE_BRAKE, 0, 3.0f, ESC_FLAG_ARM, r.seq++); rig_tick(&r); if (t_stop < 0 && r.m.w_m < 0.5f) { t_stop = (float)k * 1e-4f; break; } }
  cxt_puts("  brake from hover to 0.5 rad/s: "); cxt_putf(t_stop); cxt_puts(" s (body2 finds 1.2 s at 50 A; this ESC limits the torque to 3.0 N m)\n");
  CHECK(t_stop > 0.5f && t_stop < 4.0f);
}
/* D16 (stage 7): the electrical zero of the encoder.  The firmware applies enc_offset_counts (14 bit electrical angle, 16384 per turn) to the encoder word before the Park transform.  The co-simulation circuit model (BLDC_EXT) needed
   118 electrical degrees of offset against the harness motor to give the same torque; this test shows what such a zero error does to the speed loop and that enc_offset_counts removes it. */
static float spin_with_zero_error(float err_deg, int32_t offset_counts, float ms) {
  rig r; rig_init(&r, false, 29.6f); r.e.cfg.enc_offset_counts = (uint32_t)offset_counts & 0x3FFFu; r.m.enc_zero_err = err_deg * 0.017453293f;
  rig_run_ms(&r, 5, ESC_MODE_ARM, 0, 0, ESC_FLAG_ARM);
  for (int k = 0; k < (int)(ms * 10.0f); ++k) { if (k % 20 == 0) esc_send(&r.e, ESC_MODE_SPEED, 100.0f, 3.6f, ESC_FLAG_ARM, r.seq++); rig_tick(&r); }
  return r.m.w_m;
}
static void test_enc_offset(void) {
  const float w0 = spin_with_zero_error(0.0f, 0, 400.0f);
  const int32_t c118 = (int32_t)(118.0f / 360.0f * 16384.0f + 0.5f);                    /* 5370 counts */
  const float w_bad = spin_with_zero_error(118.0f, 0, 400.0f);                           /* encoder zero 118 degrees off, no compensation */
  const float w_fix = spin_with_zero_error(118.0f, -c118, 400.0f);                       /* the same error, enc_offset_counts = -118 degrees */
  const float w_90 = spin_with_zero_error(30.0f, 0, 400.0f);
  cxt_puts("  encoder zero error: speed after 0.4 s at 100 rad/s demand: no error "); cxt_putf(w0); cxt_puts(", 118 deg uncompensated "); cxt_putf(w_bad); cxt_puts(", 118 deg with enc_offset "); cxt_putf(w_fix); cxt_puts(", 30 deg uncompensated "); cxt_putf(w_90); cxt_puts(" rad/s\n");
  CHECK(w0 > 40.0f);                                                                       /* 0.4 s into the 4.5 s spin-up of test_speed_loop */
  CHECK(w_bad < 0.0f);                                                                   /* cos(118 deg) < 0: the torque is reversed, the speed loop cannot start the rotor */
  CHECK(fabsf(w_fix - w0) < 0.05f * w0);                                                 /* enc_offset_counts repairs it */
  CHECK(w_90 > 0.4f * w0);                                                               /* 30 deg: the torque falls to cos(30) = 0.87 and the id coupling slows the start-up, it still runs */
}
static void test_protection(void) {
  rig r; rig_init(&r, false, 29.6f);
  rig_run_ms(&r, 5, ESC_MODE_ARM, 0, 0, ESC_FLAG_ARM); rig_run_ms(&r, 20, ESC_MODE_SPEED, 20.0f, 3.6f, ESC_FLAG_ARM);
  CHECK(r.e.state == ESC_ST_RUN && r.e.hal.pwm_en_eff);
  /* software over-current: a sample of 60 A in phase A */
  r.e.hal.esc.ia = code_from_current(60.0f); mplant_sample(&r.m, &r.e); r.e.hal.esc.ia = code_from_current(60.0f); esc_step(&r.e, 100);
  CHECK(r.e.state == ESC_ST_FAULT && (r.e.fault_bits & ESC_F_OVERCURRENT) && !hal_pwm_output_enabled(&r.e.hal));
  /* it stays in FAULT while commands keep asking for speed; a coast command after 50 ms with the cause gone acknowledges */
  rig_run_ms(&r, 60, ESC_MODE_SPEED, 20.0f, 3.6f, ESC_FLAG_ARM); CHECK(r.e.state == ESC_ST_FAULT);
  rig_run_ms(&r, 5, ESC_MODE_COAST, 0, 0, 0); CHECK(r.e.state == ESC_ST_WAIT_ARM);
  rig_run_ms(&r, 5, ESC_MODE_ARM, 0, 0, ESC_FLAG_ARM); rig_run_ms(&r, 10, ESC_MODE_SPEED, 5.0f, 3.6f, ESC_FLAG_ARM); CHECK(r.e.state == ESC_ST_RUN);
  /* kill: FAULT_N low.  The break is hardware: the outputs go off in the same step, before any firmware tick */
  r.e.hal.gpio_in[CXP_ESC_FAULT_N] = 0; r.e.hal.gpio_in[CXP_ESC_FAULT_BRK] = 0;
  CHECK(!hal_pwm_output_enabled(&r.e.hal));
  rig_run_ms(&r, 1, ESC_MODE_SPEED, 5.0f, 3.6f, ESC_FLAG_ARM); CHECK(r.e.state == ESC_ST_BREAK_HELD);
  rig_run_ms(&r, 30, ESC_MODE_SPEED, 5.0f, 3.6f, ESC_FLAG_ARM); CHECK(r.e.state == ESC_ST_BREAK_HELD && !r.e.hal.pwm_en_eff);
  /* line rises: the ESC must NOT restart on stale commands; only after a new command that carries ARM */
  r.e.hal.gpio_in[CXP_ESC_FAULT_N] = 1; r.e.hal.gpio_in[CXP_ESC_FAULT_BRK] = 1;
  for (int k = 0; k < 5; ++k) rig_tick(&r);
  CHECK(r.e.state == ESC_ST_WAIT_ARM && !r.e.hal.pwm_en_eff);
  rig_run_ms(&r, 10, ESC_MODE_SPEED, 5.0f, 3.6f, ESC_FLAG_ARM); CHECK(r.e.state == ESC_ST_RUN);   /* a fresh command with ARM re-arms: start is allowed again */
  /* command timeout 20 ms */
  rig_run_ms(&r, 10, ESC_MODE_SPEED, 5.0f, 3.6f, ESC_FLAG_ARM);
  for (int k = 0; k < 150; ++k) rig_tick(&r);                       /* 15 ms of silence: still running */
  CHECK(r.e.state == ESC_ST_RUN);
  for (int k = 0; k < 100; ++k) rig_tick(&r);                       /* 25 ms in total: coast */
  CHECK(r.e.state == ESC_ST_COAST && (r.e.fault_bits & ESC_F_CMD_TIMEOUT) && !r.e.hal.pwm_en_eff);
  /* broadcast stop */
  rig_run_ms(&r, 10, ESC_MODE_SPEED, 5.0f, 3.6f, ESC_FLAG_ARM);
  { cx_can_frame f; can_pack_stop(&f); hal_t *h = &r.e.hal; h->can_rx[0][h->can_rxh[0]] = f; h->can_rxh[0] = (uint8_t)((h->can_rxh[0] + 1u) % 16u); }
  rig_tick(&r); rig_tick(&r); CHECK(!r.e.hal.pwm_en_eff && r.e.state == ESC_ST_WAIT_ARM);
  /* no start with a low bus (precharge or BMS open): 20 V on the bus */
  rig_init(&r, false, 20.0f); rig_run_ms(&r, 5, ESC_MODE_ARM, 0, 0, ESC_FLAG_ARM); rig_run_ms(&r, 20, ESC_MODE_SPEED, 20.0f, 3.6f, ESC_FLAG_ARM);
  CHECK(!r.e.armed && !r.e.hal.pwm_en_eff);
  /* temperature: FET NTC at 110 C derates, winding NTC 130 C raises the winding bit in telemetry without stopping the rotor */
  rig_init(&r, false, 29.6f); r.m.t_fet_c = 110.0f; r.m.t_wind_c = 131.0f;
  rig_run_ms(&r, 5, ESC_MODE_ARM, 0, 0, ESC_FLAG_ARM); rig_run_ms(&r, 30, ESC_MODE_SPEED, 20.0f, 3.6f, ESC_FLAG_ARM);
  { esc_telem t; CHECK(last_telem(&r, &t)); CHECK_NEAR(t.temp_c, 131.0f, 1.5f); CHECK(t.fault_bits & ESC_F_WINDING); }
  CHECK(r.e.derate < 0.8f && r.e.state == ESC_ST_RUN);
  r.m.t_wind_c = 152.0f; rig_run_ms(&r, 10, ESC_MODE_SPEED, 20.0f, 3.6f, ESC_FLAG_ARM); CHECK(r.e.state == ESC_ST_FAULT && (r.e.fault_bits & ESC_F_OVERTEMP));
  /* D1: without the flag (no pin on the board) the virtual winding channel is never read: 152 C on it changes nothing, and the default of esc_cfg is off */
  { esc_cfg dc; esc_default_cfg(&dc, false); CHECK(dc.winding_ntc);        /* CHANGED TEST (stage 7, D13): the pin is assigned (PB14), the sensor is on by default */ }
  g_wind_ntc = false; rig_init(&r, false, 29.6f); r.m.t_wind_c = 152.0f;
  rig_run_ms(&r, 5, ESC_MODE_ARM, 0, 0, ESC_FLAG_ARM); rig_run_ms(&r, 30, ESC_MODE_SPEED, 20.0f, 3.6f, ESC_FLAG_ARM);
  { esc_telem t; CHECK(last_telem(&r, &t)); CHECK(t.temp_c < 60.0f && !(t.fault_bits & ESC_F_WINDING) && !(t.fault_bits & ESC_F_OVERTEMP)); }
  CHECK(r.e.state == ESC_ST_RUN && r.e.derate > 0.99f);
  g_wind_ntc = true;
  /* encoder jump */
  rig_init(&r, false, 29.6f); rig_run_ms(&r, 5, ESC_MODE_ARM, 0, 0, ESC_FLAG_ARM); rig_run_ms(&r, 5, ESC_MODE_SPEED, 5.0f, 3.6f, ESC_FLAG_ARM);
  r.e.hal.esc.angle14 = 0x2000; mplant_sample(&r.m, &r.e); r.e.hal.esc.angle14 = (uint16_t)(r.e.angle14 + 6000u); esc_step(&r.e, 100);
  CHECK(r.e.state == ESC_ST_FAULT && (r.e.fault_bits & ESC_F_ENCODER));
}
static void test_park(void) {
  rig r; rig_init(&r, true, 29.6f); r.m.t_fric = 0.02f; r.m.kq = 7.0e-5f;
  r.m.th_m_acc = -10.0 * 3.14159265358979 / 180.0; r.m.th_m = (float)r.m.th_m_acc; r.m.th_e = (float)(r.m.th_m_acc * r.e.cfg.pole_pairs);
  rig_run_ms(&r, 5, ESC_MODE_ARM, 0, 0, ESC_FLAG_ARM);
  /* preset the index memory: the pellet passed 350 deg earlier (fixture: a real rotor passes it every revolution) */
  r.e.idx_valid = true; r.e.idx_count = r.e.e_count - (int32_t)(350.0 / 360.0 * 16384.0 * r.e.cfg.pole_pairs);   /* the rotor sits at -10 deg: the last pellet passage was 350 deg behind */
  float cut_deg = 99.0f; bool parked = false;
  for (int k = 0; k < 150000 && !parked; ++k) {
    if (k % 20 == 0) esc_send(&r.e, ESC_MODE_PARK_CREEP, 0.3f, 0.47f, ESC_FLAG_ARM, r.seq++);
    rig_tick(&r);
    if (r.e.state == ESC_ST_PARKED) { parked = true; cut_deg = (float)(r.m.th_m_acc * 180.0 / 3.14159265358979); }
  }
  cxt_puts("  park creep at 0.3 rad/s from -10 deg: torque cut at "); cxt_putf(cut_deg); cxt_puts(" deg relative to the index (target -0.15), rotor speed at the cut "); cxt_putf(r.m.w_m); cxt_puts(" rad/s\n");
  CHECK(parked); CHECK(cut_deg > -0.20f && cut_deg < -0.10f); CHECK(r.m.w_m > 0.2f && r.m.w_m < 0.4f);
  rig_run_ms(&r, 40, ESC_MODE_PARK_CREEP, 0.3f, 0.47f, ESC_FLAG_ARM);  /* the bridge goes off 20 ms after the cut; the flight board keeps sending the park command */
  CHECK(!r.e.hal.pwm_en_eff && r.e.state == ESC_ST_PARKED);
  rig_run_ms(&r, 1500, ESC_MODE_PARK_CREEP, 0.3f, 0.47f, ESC_FLAG_ARM);
  const float stop_deg = (float)(r.m.th_m_acc * 180.0 / 3.14159265358979);
  cxt_puts("  after the cut the rotor coasts (friction 0.02 N m [assumed], J 0.0243) to "); cxt_putf(stop_deg); cxt_puts(" deg relative to the index: the park_cut_deg lead must be commissioned against the real drag\n");
  CHECK(r.m.w_m == 0.0f || fabsf(r.m.w_m) < 0.01f); CHECK(stop_deg > cut_deg);        /* it coasts past the cut angle */
  /* creep refused without an index memory */
  rig r2; rig_init(&r2, true, 29.6f); rig_run_ms(&r2, 5, ESC_MODE_ARM, 0, 0, ESC_FLAG_ARM); rig_run_ms(&r2, 10, ESC_MODE_PARK_CREEP, 0.3f, 0.47f, ESC_FLAG_ARM); CHECK(r2.e.state != ESC_ST_CREEP);
}
static void test_ntc(void) {
  CHECK_NEAR(cx_ntc_celsius(2048, 3380.0f), 25.0f, 0.05f);
  for (float t = 0.0f; t <= 150.0f; t += 10.0f) CHECK_NEAR(cx_ntc_celsius(code_from_temp(t, 3380.0f), 3380.0f), t, 0.6f);
  CHECK_NEAR(cx_logf(2.718281828f), 1.0f, 1e-4f); CHECK_NEAR(cx_logf(0.1f), -2.302585f, 1e-4f);
}
void run_esc(void) { test_ntc(); test_current_step(); test_voltage_limit(); test_speed_loop(); test_enc_offset(); test_protection(); test_park(); }
