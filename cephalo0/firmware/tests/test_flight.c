#include <string.h>
#include "cx_test.h"
#include "cx/cx_flight.h"
#include "cx/cx_sensors.h"
#include "cx/cx_sys.h"
#include "cx/cx_armseq.h"
#include "cx/cx_math.h"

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
static void test_aq_tables(void) {
  armseq_t q;
  const uint8_t n = aq_build(&q, false, AQ_STOWED, AQ_PROP);
  cxt_puts("  arm sequence A stowed to prop: "); cxt_puti(n); cxt_puts(" moves, B: "); const uint8_t nb = aq_build(&q, true, AQ_STOWED, AQ_PROP); cxt_puti(nb); cxt_puts(" moves (B has no crank in propeller mode)\n");
  CHECK(n == 24 && nb == 12);
  aq_build(&q, false, AQ_STOWED, AQ_LEGS); CHECK(q.n == 24);
  CHECK(aq_build(&q, false, AQ_PROP, AQ_LEGS) == 0);                                /* prop to legs directly: refused, stow first */
  CHECK(aq_build(&q, false, AQ_PROP, AQ_PROP) == 0);
  /* the table interpolation reproduces the repo's end points: the crank angle at the propeller stop is 76.16 deg for A (arms_actuators.json crank_at_propeller_stop_deg) */
  CHECK_NEAR(aq_hinge_to_crank_deg(false, 0.0f), 150.8295f, 1e-3f); CHECK_NEAR(aq_hinge_to_crank_deg(false, -134.0f), -24.8362f, 1e-3f);
  CHECK_NEAR(aq_hinge_to_crank_deg(false, -60.0f), 76.1638f, 1.0f);                  /* interpolated between table points 10 deg apart: within 1 deg of the exact crank solution */
  aq_build(&q, false, AQ_STOWED, AQ_PROP);
  for (uint8_t i = 0; i < q.n; ++i) CHECK(q.st[i].pos < 4096 && (q.st[i].id == 1 || q.st[i].id == 2));
  /* big servos only: the sequence never addresses the small servo (id 3) */
  /* sequencer state machine: ack busy, retry, done on status */
  aq_start(&q); aq_step s; CHECK(aq_next(&q, &s, 0) && s.id == 2); aq_sent(&q, 0); aq_ack(&q, RING_ST_BUSY, true, 1000); CHECK(q.state == AQ_SEND && !aq_next(&q, &s, 2000) && aq_next(&q, &s, 25000));
  aq_sent(&q, 25000); aq_ack(&q, RING_ST_OK, true, 26000); CHECK(q.state == AQ_WAIT_DONE);
  uint8_t st[33]; memset(st, 0, sizeof st); st[8] = 0xFF; cx_put_u16(st + 9 + 4 * (s.bus * 3 + (s.id - 1)), s.pos);
  aq_status(&q, st, 30000); CHECK(q.state == AQ_WAIT_DONE);                          /* too early: the move needs 60 ms */
  aq_status(&q, st, 100000); CHECK(q.state == AQ_SEND && q.idx == 1);
  aq_ack(&q, RING_ST_OK, true, 100000);                                              /* ignored: not waiting for an ack */
  aq_sent(&q, 100000); aq_ack(&q, RING_ST_SHED, true, 101000); CHECK(q.state == AQ_FAIL);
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
void run_flight(void) { test_radio(); test_sens(); test_cfg_log(); test_aq_tables(); test_flight_boot(); test_can_routing(); test_steer_limit(); }
