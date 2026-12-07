#include <math.h>
#include <string.h>
#include "cx_test.h"
#include "cx/cx_flight.h"
#include "cx/cx_sensors.h"
#include "cx/cx_sys.h"
#include "cx/cx_math.h"
#include "servo_sim.h"

static void test_radio(void) {
  hal_t h; hal_host_init(&h); radio_rx r; radio_init(&r, &h, CX_UART_FC_RADIO);
  uint16_t ch[16]; for (int i = 0; i < 16; ++i) ch[i] = (uint16_t)(172 + 100 * i);
  uint8_t f[32]; const size_t n = radio_pack(f, ch); CHECK(n == 26);
  for (size_t i = 0; i < n; ++i) { h.uart[CX_UART_FC_RADIO].rx[h.uart[CX_UART_FC_RADIO].rxh] = f[i]; h.uart[CX_UART_FC_RADIO].rxh = (uint16_t)((h.uart[CX_UART_FC_RADIO].rxh + 1u) % 1024u); }
  radio_poll(&r); CHECK(r.n_ok == 1); for (int i = 0; i < 16; ++i) CHECK(r.ch[i] == ch[i]);
  /* a flipped bit in the payload is rejected by the CRC; garbage before the frame is skipped */
  f[7] ^= 0x10; uint8_t g[40]; memset(g, 0x55, 5); memcpy(g + 5, f, n);
  for (size_t i = 0; i < n + 5; ++i) { h.uart[CX_UART_FC_RADIO].rx[h.uart[CX_UART_FC_RADIO].rxh] = g[i]; h.uart[CX_UART_FC_RADIO].rxh = (uint16_t)((h.uart[CX_UART_FC_RADIO].rxh + 1u) % 1024u); }
  radio_poll(&r); CHECK(r.n_ok == 1 && r.n_bad == 1);
}
static void test_sens(void) {
  hal_t h; hal_host_init(&h); sens_rx s; sens_rx_init(&s, &h, CX_UART_FC_SENSOR);
  sens_pkt p = { {0.01f, -0.02f, 0.03f}, {0.1f, 0.2f, 9.81f}, {0.5f, -0.25f}, 1.234f, 200, SENS_V_GYRO | SENS_V_RANGE, 123456u };
  uint8_t f[RING_MAX_FRAME]; const size_t n = sens_pack(f, sizeof f, &p); CHECK(n == 6 + 43);
  cx_host_uart *u = &h.uart[CX_UART_FC_SENSOR];
  for (size_t i = 0; i < n; ++i) { u->rx[u->rxh] = f[i]; u->rxh = (uint16_t)((u->rxh + 1u) % 1024u); }
  sens_rx_poll(&s); CHECK(s.n_ok == 1 && s.last.valid == (SENS_V_GYRO | SENS_V_RANGE) && s.last.t_us == 123456u);
  CHECK_NEAR(s.last.range, 1.234f, 1e-6f); CHECK_NEAR(s.last.flow[1], -0.25f, 1e-6f); CHECK_NEAR(s.last.acc[2], 9.81f, 1e-5f);
}
static void test_cfg_log(void) {
  hal_t h; hal_host_init(&h); cx_cfg c, d;
  CHECK(!cfg_load(&h, &d));                                   /* empty flash: defaults */
  CHECK_NEAR(d.batt_crit_v, 27.5f, 1e-6f);
  c = d; c.takeoff_min_v = 31.5f; CHECK(cfg_save(&h, &c)); CHECK(cfg_load(&h, &d) && d.takeoff_min_v == 31.5f && d.counter == 1);
  c.takeoff_min_v = 32.5f; CHECK(cfg_save(&h, &c)); CHECK(cfg_load(&h, &d) && d.takeoff_min_v == 32.5f && d.counter == 2);
  /* corrupt the newest copy: the older one is used; corrupt both: defaults, never garbage */
  h.flash[(CX_CFG_PAGE0 + 0u) * CX_FLASH_PAGE + 20] ^= 0x40u; CHECK(cfg_load(&h, &d) && d.takeoff_min_v == 31.5f);
  h.flash[(CX_CFG_PAGE0 + 1u) * CX_FLASH_PAGE + 20] ^= 0x40u; CHECK(!cfg_load(&h, &d) && d.takeoff_min_v == 30.0f);
  h.flash_fail = true; CHECK(!cfg_save(&h, &c)); h.flash_fail = false;
  cx_log l; log_init(&l); for (uint16_t i = 0; i < 100; ++i) log_put(&l, i, 3, i);
  CHECK(l.count == LOG_N && l.dropped == 36);
  CHECK(log_dump_flash(&l, &h)); log_entry e[LOG_N]; CHECK(log_load_flash(&h, e, LOG_N) == LOG_N && e[LOG_N - 1].t_ms == 99 && e[0].t_ms == 36);
}
static void test_flight_boot(void) {
  static flight_t f; hal_host_init(&f.hal); flight_init(&f);
  for (int i = 0; i < 2000; ++i) { f.hal.imu_gyr[0] = ((i >> 1) & 1) ? 0.004f : -0.004f; flight_step(&f, 250); }   /* 0.5 s with nothing attached but the IMU, baro and BMS mocks (the IMU mock dithers: a real one never repeats a sample) */
  { bool v = false; for (uint16_t i = 0; i < f.log.count; ++i) if (f.log.e[i].code == LOG_VERSION && f.log.e[i].arg == ((CX_FW_VERSION_MAJOR << 8) | CX_FW_VERSION_MINOR)) v = true; CHECK(v); }   /* the version is in the log */
  CHECK(f.fsm.state == S_BOOT && !f.selftest_done);                                  /* ESC and rotor boards absent: the self test is still retrying, nothing is decided yet */
  for (int i = 0; i < 11000; ++i) { f.hal.imu_gyr[0] = ((i >> 1) & 1) ? 0.004f : -0.004f; flight_step(&f, 250); }   /* to 3.25 s in all: past the 3 s window */
  CHECK(f.fsm.state == S_KILLED);                                                    /* after the 3 s window the self test fails: KILLED, the machine does not arm */
  CHECK(f.selftest_done && (f.selftest_bits & ST_REQUIRED) != ST_REQUIRED);
  CHECK(f.selftest_bits & ST_IMU && f.selftest_bits & ST_BMS && f.selftest_bits & ST_FSM_TABLE);
  CHECK(!f.hal.gpio_out[CXP_FC_MOTOR_EN_REQ]);                                       /* motors never allowed */
  CHECK(f.hal.wdg_kicks > 400);                                                      /* watchdog kicked at 1 kHz */
  flight_event(&f, E_CMD_ARM); CHECK(f.fsm.state != S_BALL);
  /* a frozen IMU is detected */
  static flight_t g; hal_host_init(&g.hal); flight_init(&g);
  for (int i = 0; i < 400; ++i) { g.hal.imu_gyr[0] = ((i >> 1) & 1) ? 0.004f : -0.004f; flight_step(&g, 250); }
  CHECK(g.imu_ok);
  for (int i = 0; i < 3000; ++i) flight_step(&g, 250);                                /* the mock now repeats the same sample: recognised as frozen after 200 samples (0.1 s at 2 kHz) */
  CHECK(!g.imu_ok);
}
static void test_can_routing(void) {                                   /* one CAN bus per ESC [repo hw_interface.json esc_can_frames]: ESC A on bus 0, ESC B on bus 1 */
  static flight_t f; hal_host_init(&f.hal); flight_init(&f);
  for (int i = 0; i < 40; ++i) flight_step(&f, 250);                    /* 10 ms: five command periods */
  int n0 = 0, n1 = 0;
  for (uint8_t k = f.hal.can_txt[0]; k != f.hal.can_txh[0]; k = (uint8_t)((k + 1u) % 16u)) { CHECK(f.hal.can_tx[0][k].id == CAN_ID_CMD_BASE + CAN_NODE_ESC_A); n0++; }
  for (uint8_t k = f.hal.can_txt[1]; k != f.hal.can_txh[1]; k = (uint8_t)((k + 1u) % 16u)) { CHECK(f.hal.can_tx[1][k].id == CAN_ID_CMD_BASE + CAN_NODE_ESC_B); n1++; }
  CHECK(n0 >= 4 && n1 >= 4 && n0 == n1);
  /* telemetry of ESC B arriving on bus 1 is seen; the same frame on bus 0 is not taken for ESC B */
  esc_telem t; memset(&t, 0, sizeof t); t.omega = 12.5f; t.state = ESC_ST_RUN; cx_can_frame fr; can_pack_telem(&fr, CAN_NODE_ESC_B, &t);
  f.hal.can_rx[1][f.hal.can_rxh[1]] = fr; f.hal.can_rxh[1] = (uint8_t)((f.hal.can_rxh[1] + 1u) % 16u); flight_step(&f, 250); flight_step(&f, 250);
  CHECK(f.tel_seen[1] && !f.tel_seen[0]);
}
static void test_steer_limit(void) {
  const uint16_t full = steer_pos_counts(0.030f);
  CHECK(steer_pos_counts(0.0f) == 2048);
  CHECK(steer_pos_counts(0.035f) == full && steer_pos_counts(0.100f) == full);          /* a request past the travel is clamped, not sent to the servo */
  CHECK(steer_pos_counts(-0.080f) == (uint16_t)(4096 - full));
  CHECK_NEAR((float)(full - 2048) * 360.0f / 4096.0f, 48.59f, 0.1f);                     /* 48.59 deg of crank at 30 mm [repo body2 steering crank_theta_max_deg] */
}

/* ---- v2: configuration, calibration at rest, steering through the stage geometry, read-back, CG trim storage ---- */
static void dither(flight_t *f, int i, float gz) { f->hal.imu_gyr[0] = ((i >> 1) & 1) ? 0.004f : -0.004f; f->hal.imu_gyr[1] = 0.0f; f->hal.imu_gyr[2] = gz; }
static void run_ms(flight_t *f, int ms, float gz, fsm_state hold) { for (int i = 0; i < ms * 4; ++i) { dither(f, i, gz); f->radio.last_us = hal_time_us(&f->hal); f->fsm.state = hold; flight_step(f, 250); } }   /* the state is held: no ESC or rotor board is attached, so the fault matrix would leave it */
static void test_cfg_v2(void) {
  hal_t h; hal_host_init(&h); cx_cfg c, d; cfg_defaults(&c);
  CHECK(c.version == 2 && c.gain_row == CTRL_GAINS_MID && c.esc_loss_row == 0 && c.cg_trim_on == 0 && c.cg_trim_x == 0.0f && (c.flags & CFG_F_WINDING_NTC) != 0);     /* CHANGED TEST (stage 7, D13): on by default */
  c.gain_row = 1; c.esc_loss_row = 1; c.cg_trim_on = 1; c.cg_trim_x = 0.0015f; c.cg_trim_y = -0.0010f; c.flags = CFG_F_WINDING_NTC;
  CHECK(cfg_save(&h, &c) && cfg_load(&h, &d) && d.gain_row == 1 && d.esc_loss_row == 1 && d.cg_trim_on == 1 && d.cg_trim_x == 0.0015f && d.cg_trim_y == -0.0010f && d.flags == CFG_F_WINDING_NTC);
  /* a version 1 block (older size, version field 1) is not accepted: the defaults load */
  { hal_t g; hal_host_init(&g); cx_cfg o; cfg_defaults(&o); o.version = 1; o.size = (uint16_t)(sizeof o - 12u);
    uint8_t buf[256]; memset(buf, 0xFF, sizeof buf); memcpy(buf, &o, sizeof o); hal_flash_erase_page(&g, CX_CFG_PAGE0); hal_flash_write(&g, CX_CFG_PAGE0 * CX_FLASH_PAGE, buf, 128);
    CHECK(!cfg_load(&g, &d) && d.version == 2); }
  /* the configuration drives the controller and the policy at start */
  static flight_t f; hal_host_init(&f.hal); CHECK(cfg_save(&f.hal, &c)); flight_init(&f);
  CHECK(f.cp.kith == 0.5f && f.cp.kiv == 0.2f && f.cp.trim_rate > 0.0f && fsm_esc_loss_policy() == FSM_ESC_LOSS_LAND);
  hal_host_init(&f.hal); flight_init(&f);
  CHECK(f.cp.kith == 0.35f && f.cp.kiv == 0.14f && f.cp.trim_rate == 0.0f && fsm_esc_loss_policy() == FSM_ESC_LOSS_KILL);
}
static void test_cal_trim(void) {
  static flight_t f; hal_host_init(&f.hal); flight_init(&f);
  f.hal.imu_acc[0] = 0.30f; f.hal.imu_acc[1] = -0.20f; f.hal.imu_acc[2] = 9.80f;
  flight_test_enter(&f, S_PROP_READY); run_ms(&f, 1700, 0.0f, S_PROP_READY);
  CHECK(f.cal_valid && f.n_cal_blocks >= 1); CHECK_NEAR(f.cal_a[0], 0.30f, 0.02f); CHECK_NEAR(f.cal_a[1], -0.20f, 0.02f);
  flight_test_enter(&f, S_PROP_SPOOL);
  CHECK(f.cal_used && f.cs.cal_done == 1); CHECK_NEAR(f.cs.th[0], -0.30f / 9.81f, 0.003f); CHECK_NEAR(f.cs.th[1], 0.20f / 9.81f, 0.003f);   /* the calibration at rest is taken, not the in-line average */
  /* motion invalidates the stored block: a body that was moved is not calibrated */
  flight_test_enter(&f, S_PROP_READY); run_ms(&f, 1200, 0.0f, S_PROP_READY); CHECK(f.cal_valid);
  run_ms(&f, 20, 0.5f, S_PROP_READY); CHECK(!f.cal_valid);
  flight_test_enter(&f, S_PROP_SPOOL); CHECK(!f.cal_used && f.cs.cal_done == 0);                                                              /* falls back to the in-line 1 s average */
  /* an accelerometer that does not read 1 g is not at rest either */
  flight_test_enter(&f, S_PROP_READY); f.hal.imu_acc[2] = 11.0f; run_ms(&f, 1200, 0.0f, S_PROP_READY); CHECK(!f.cal_valid); f.hal.imu_acc[2] = 9.80f;
  /* CG trim: a trim learned in the flight is kept at spin-down, saved at the next disarm, applied at the next spool */
  f.cfg.cg_trim_on = 1; f.cp.trim_rate = 0.05f; f.cs.trim[0] = 0.0015f; f.cs.trim[1] = -0.0010f;
  flight_test_enter(&f, S_SPINDOWN); CHECK(f.trim_dirty && f.cfg.cg_trim_x == 0.0015f);
  flight_test_enter(&f, S_DISARMED); CHECK(!f.trim_dirty);
  { cx_cfg d; CHECK(cfg_load(&f.hal, &d) && d.cg_trim_on == 1 && d.cg_trim_x == 0.0015f && d.cg_trim_y == -0.0010f); }
  flight_test_enter(&f, S_PROP_SPOOL); CHECK(f.cs.trim[0] == 0.0015f && f.cs.trim[1] == -0.0010f);
  /* trim off: nothing is stored and nothing applied */
  { static flight_t g; hal_host_init(&g.hal); flight_init(&g); g.cs.trim[0] = 0.002f; flight_test_enter(&g, S_SPINDOWN); CHECK(!g.trim_dirty); flight_test_enter(&g, S_PROP_SPOOL); CHECK(g.cs.trim[0] == 0.0f); }
}
static void test_steer_stage(void) {
  static flight_t f; hal_host_init(&f.hal); flight_init(&f);
  servo_sim sv[2]; servo_init(&sv[0], &f.hal, CX_UART_FC_STEER, 1, FT_MODEL_STS3215, 0); servo_init(&sv[1], &f.hal, CX_UART_FC_STEER, 2, FT_MODEL_STS3215, 0);
  /* in the air: the controller's CG shift (m, body axes) becomes the two stage angles with the real geometry (slides at 45 and 135 deg, slide = 40 mm sin(angle), CG per slide = stage mass / vehicle mass) */
  f.ctrl_active = true; f.d_cmd[0] = 0.0020f; f.d_cmd[1] = -0.0012f;    /* 2.0 and -1.2 mm of CG shift: the reach of one stage is 0.7 x 40 mm x 0.12 = 3.4 mm */
  for (int i = 0; i < 4 * 400; ++i) { hal_host_advance(&f.hal, 250); if (i % 40 == 0) flight_task_steer(&f); flight_task_comm(&f); servos_run(sv, 2, 250); }
  const float r2 = 1.41421356f, sx = (0.0020f - 0.0012f) / (r2 * (0.69519f / 5.26f)), sy = (-0.0020f - 0.0012f) / (r2 * (0.60569f / 5.26f));
  const uint16_t gx = (uint16_t)(2048.5f + asinf(sx / 0.04f) * 4096.0f / 6.2831853f), gy = (uint16_t)(2048.5f + asinf(sy / 0.04f) * 4096.0f / 6.2831853f);
  CHECK(f.steer_goal[0] == gx && f.steer_goal[1] == gy); CHECK(gx != 2048 && gy != 2048);
  CHECK(sv[0].goal == gx && sv[1].goal == gy);                                                                   /* the sync write reached both servos */
  CHECK(sv[0].pos == gx && sv[1].pos == gy);
  /* read-back: both servos are read, the position matches the servo, no tracking flag */
  CHECK(f.n_steer_fb >= 38 && f.steer_fb_ok[0] && f.steer_fb_ok[1] && f.steer_fb[0] == sv[0].pos && f.steer_fb[1] == sv[1].pos && f.steer_temp[0] == 35 && !f.steer_track_bad[0] && !f.steer_track_bad[1]);
  /* a servo that does not follow (torque off, jammed) is flagged after 0.3 s, the other one is not */
  sv[1].torque = false; f.d_cmd[0] = -0.0020f; f.d_cmd[1] = 0.0012f;
  for (int i = 0; i < 4 * 200; ++i) { hal_host_advance(&f.hal, 250); if (i % 40 == 0) flight_task_steer(&f); flight_task_comm(&f); servos_run(sv, 2, 250); }
  CHECK(!f.steer_track_bad[1]);                                                                                  /* 0.2 s: not yet */
  for (int i = 0; i < 4 * 300; ++i) { hal_host_advance(&f.hal, 250); if (i % 40 == 0) flight_task_steer(&f); flight_task_comm(&f); servos_run(sv, 2, 250); }
  CHECK(f.steer_track_bad[1] && !f.steer_track_bad[0]);
  /* an unplugged servo (no reply): the read-back is marked invalid, the commands keep going */
  sv[0].power_pin_level = &f.hal.gpio_out[0]; f.hal.gpio_out[0] = 0; const uint32_t tx0 = f.steer_tx;
  for (int i = 0; i < 4 * 200; ++i) { hal_host_advance(&f.hal, 250); if (i % 40 == 0) flight_task_steer(&f); flight_task_comm(&f); servos_run(sv, 2, 250); }
  CHECK(!f.steer_fb_ok[0] && f.steer_tx > tx0 + 10);
  /* ball mode on the ground: the sticks ask for a slide each, +-30 mm, through the crank law */
  { static flight_t g; hal_host_init(&g.hal); flight_init(&g); g.ctrl_active = false; g.fsm.state = S_BALL; g.radio_seen = true; g.radio.ch[0] = 992; g.radio.ch[1] = 1812;
    flight_task_steer(&g); CHECK(g.steer_goal[0] == steer_pos_counts(0.030f) && g.steer_goal[1] == 2048); }
}
void run_flight(void) { test_cfg_v2(); test_cal_trim(); test_steer_stage(); fsm_set_esc_loss_policy(0); test_radio(); test_sens(); test_cfg_log(); test_flight_boot(); test_can_routing(); test_steer_limit(); }
