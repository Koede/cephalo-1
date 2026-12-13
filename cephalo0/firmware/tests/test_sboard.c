/* Sensor-board firmware tests: the real cx_sboard.c against the register-file mocks of hal_host.c, and its stream into the real sens_rx parser of the flight side over a simulated RS-485 wire. */
#include <string.h>
#include "cx_test.h"
#include "sim_wire.h"
#include "cx/cx_sboard.h"
#include "cx/cx_math.h"

typedef struct { sboard_t s; hal_t fh; sens_rx rx; ring_master m; } srig;
static void pump(srig *g, uint32_t us) {                                   /* 10 us steps: sensor board, wire, flight side */
  for (uint32_t t = 0; t < us; t += 10u) { sb_step(&g->s, 10); hal_host_advance(&g->fh, 10); wire_pump(&g->fh, CX_UART_FC_SENSOR, &g->s.hal, CX_UART_SB_LINK, 0); if (ring_master_idle(&g->m)) sens_rx_poll(&g->rx); ring_master_poll(&g->m); }   /* one reader of the flight UART at a time: the stream parser while no command is out, else the master */
}
static void rig(srig *g, bool imu, bool flow, bool tof) {
  memset(g, 0, sizeof *g); hal_host_init(&g->s.hal); hal_host_init(&g->fh);
  g->s.hal.imu_present = imu; g->s.hal.flow_present = flow; g->s.hal.tof_present = tof; g->s.hal.tof_range_mm = 1000; g->s.hal.flow_squal = 80;
  g->s.hal.imu_acc[2] = 9.80665f; g->s.hal.imu_gyr[0] = 0.01f;
  sb_cfg c; sb_default_cfg(&c); sb_init(&g->s, &c);
  sens_rx_init(&g->rx, &g->fh, CX_UART_FC_SENSOR); ring_master_init(&g->m, &g->fh, CX_UART_FC_SENSOR, CXP_FC_SENS_DE);
}
static void test_init(void) {
  srig g; rig(&g, true, true, true);
  CHECK(g.s.flags == (SB_F_IMU_OK | SB_F_FLOW_OK | SB_F_TOF_OK | SB_F_STREAM_ON));
  /* the IMU was configured like the chip needs it: sensors on, rate and full scale set; the soft reset ran first */
  CHECK((g.s.hal.imu_reg[IMU_REG_PWR_MGMT0] & 0x0Fu) == 0x0Fu && g.s.hal.imu_reg[IMU_REG_GYRO_CONFIG0] == 5u && g.s.hal.imu_reg[IMU_REG_ACCEL_CONFIG0] == 5u && g.s.hal.imu_writes >= 4u);
  CHECK(g.s.hal.flow_writes == 1u && g.s.hal.tof_ranging);                                   /* power-up reset written, ranging started */
  /* missing parts: the flags say so and the board still runs */
  rig(&g, false, true, true); CHECK(!(g.s.flags & SB_F_IMU_OK) && (g.s.flags & SB_F_FLOW_OK));
  rig(&g, true, false, true); CHECK(!(g.s.flags & SB_F_FLOW_OK) && (g.s.flags & SB_F_TOF_OK));
  rig(&g, true, true, false); CHECK(!(g.s.flags & SB_F_TOF_OK));
  pump(&g, 100000); CHECK(g.rx.n_ok > 50u && !(g.rx.last.valid & SENS_V_RANGE) && (g.rx.last.valid & SENS_V_GYRO));
  /* IMU powered off by a wrong register value would return zeros: the mock shows that init is needed (the 0.1 driver never wrote PWR_MGMT0) */
  hal_t h; hal_host_init(&h); h.imu_acc[2] = 9.81f; imu_sample m; CHECK(imu_read(&h, &m) && m.acc[2] == 0.0f); CHECK(imu_init(&h) && imu_read(&h, &m)); CHECK_NEAR(m.acc[2], 9.81f, 0.01f);
}
static void test_stream(void) {
  srig g; rig(&g, true, true, true); pump(&g, 200000);                       /* 0.2 s */
  cxt_puts("  stream: "); cxt_puti((long)g.rx.n_ok); cxt_puts(" packets in 200 ms, skipped "); cxt_puti((long)g.s.n_tx_skipped); cxt_puts(", bad frames "); cxt_puti((long)g.rx.n_bad); cxt_puts("\n");
  CHECK(g.rx.n_ok >= 190u && g.rx.n_ok <= 201u && g.rx.n_bad == 0u);        /* one per millisecond */
  CHECK_NEAR(g.rx.last.acc[2], 9.80665f, 0.02f); CHECK_NEAR(g.rx.last.gyro[0], 0.01f, 0.001f);
  CHECK((g.rx.last.valid & (SENS_V_GYRO | SENS_V_ACC)) == (SENS_V_GYRO | SENS_V_ACC));
  /* the 1 kHz stream is 49 bytes per packet at 1 Mbit/s: 49 percent of the bus */
  const uint32_t t0 = g.rx.last.t_us; pump(&g, 10000); CHECK((uint32_t)(g.rx.last.t_us - t0) >= 8000u && (uint32_t)(g.rx.last.t_us - t0) <= 11000u);
  /* STATUS and stream switch: the request goes in between two packets, the answer comes back; the stream stops and starts on request */
  uint8_t on = 0; ring_result r; bool got = false;
  CHECK(ring_master_send(&g.m, RING_ADDR_SENSOR, RING_CMD_SENSOR_STREAM, &on, 1));
  for (int i = 0; i < 400 && !got; ++i) { pump(&g, 100); got = ring_master_take(&g.m, &r); }
  CHECK(got && r.ok && r.status == RING_ST_OK && !g.s.stream_on);
  const uint32_t n0 = g.rx.n_ok; pump(&g, 20000); CHECK(g.rx.n_ok == n0);
  on = 1; got = false; CHECK(ring_master_send(&g.m, RING_ADDR_SENSOR, RING_CMD_SENSOR_STREAM, &on, 1));
  for (int i = 0; i < 400 && !got; ++i) { pump(&g, 100); got = ring_master_take(&g.m, &r); }
  CHECK(got && g.s.stream_on); pump(&g, 20000); CHECK(g.rx.n_ok > n0 + 10u);
  got = false; CHECK(ring_master_send(&g.m, RING_ADDR_SENSOR, RING_CMD_STATUS, 0, 0));
  for (int i = 0; i < 400 && !got; ++i) { pump(&g, 100); got = ring_master_take(&g.m, &r); }
  CHECK(got && r.ok && r.len == 13 && (r.data[0] & SB_F_IMU_OK) && r.data[12] == 2);
  got = false; CHECK(ring_master_send(&g.m, RING_ADDR_SENSOR, 0x55, 0, 0));
  for (int i = 0; i < 400 && !got; ++i) { pump(&g, 100); got = ring_master_take(&g.m, &r); }
  CHECK(got && r.status == RING_ST_UNKNOWN_CMD);
  CHECK(g.m.n_fail == 0u);
}
static void test_command_phase(void) {
  /* a request can arrive at any phase of the 1 ms stream cycle: the slave finishes the frame it is sending, then answers (the reply budget of the master is 400 us plus one retry with the same seq) */
  int okc = 0, retries = 0, fails = 0;
  for (int ph = 0; ph < 10; ++ph) {
    srig g; rig(&g, true, true, true); pump(&g, 20000 + (uint32_t)ph * 100u);
    ring_result r; bool got = false; CHECK(ring_master_send(&g.m, RING_ADDR_SENSOR, RING_CMD_STATUS, 0, 0));
    for (int i = 0; i < 200 && !got; ++i) { pump(&g, 10); got = ring_master_take(&g.m, &r); }
    if (got && r.ok) okc++; else fails++; retries += (int)g.m.n_retry;
  }
  cxt_puts("  command at 10 stream phases: ok "); cxt_puti(okc); cxt_puts(", retries "); cxt_puti(retries); cxt_puts(", failed "); cxt_puti(fails); cxt_puts("\n");
  CHECK(okc == 10);
}
static void test_range_and_flow(void) {
  srig g; rig(&g, true, true, true); pump(&g, 100000);
  CHECK((g.rx.last.valid & SENS_V_RANGE) && g.rx.last.range > 0.0f);
  CHECK_NEAR(g.rx.last.range, 1.0f, 0.01f);                                   /* level: no tilt correction */
  /* stage 7 (CHANGED TEST, cosim D6): the board sends the SLANT range.  The old test tilted the accelerometer vector and expected range x cos; in propeller flight the accelerometer reads thrust along the body axis
     at any tilt, so that correction was 1 whatever the attitude.  The flight board applies its own attitude estimate (test_ctrl: ctrl_tilt_cos). */
  g.s.hal.imu_acc[0] = 9.80665f * 0.5f; g.s.hal.imu_acc[2] = 9.80665f * 0.8660254f; pump(&g, 100000); CHECK_NEAR(g.rx.last.range, 1.0f, 0.01f);
  g.s.hal.imu_acc[0] = 0.0f; g.s.hal.imu_acc[2] = 9.80665f;
  /* range out of the window or a bad status invalidates the bit and the flow velocity that needs the height */
  g.s.hal.tof_range_mm = 6000; pump(&g, 100000); CHECK(!(g.rx.last.valid & SENS_V_RANGE) && !(g.rx.last.valid & SENS_V_FLOW)); g.s.hal.tof_range_mm = 1000;
  /* flow: pure translation of 0.5 m/s at 1 m is 0.5 rad/s: 0.5 x 0.02 s / 0.0209 rad per count = 0.48 counts per update: use 10 updates of 2 s to see it, here count-wise over several updates */
  g.s.hal.imu_gyr[0] = 0.0f; g.s.hal.imu_gyr[1] = 0.0f; pump(&g, 100000);
  for (int k = 0; k < 25; ++k) { g.s.hal.flow_dx = 24; g.s.hal.flow_dy = -12; pump(&g, 20000); }     /* 24 counts per 20 ms at 0.0209 rad per count = 25 rad/s... large on purpose: check the algebra */
  const float v_exp_x = 24.0f * 0.0209f / 0.02f * 1.0f, v_exp_y = -12.0f * 0.0209f / 0.02f * 1.0f;
  CHECK((g.rx.last.valid & SENS_V_FLOW)); CHECK_NEAR(g.rx.last.flow[0], v_exp_x, 0.6f); CHECK_NEAR(g.rx.last.flow[1], v_exp_y, 0.3f);
  /* low surface quality invalidates the velocity */
  g.s.hal.flow_squal = 5; g.s.hal.flow_dx = 10; pump(&g, 40000); CHECK(!(g.rx.last.valid & SENS_V_FLOW)); g.s.hal.flow_squal = 80;
  /* stage 7 (D8): window of the last N reads.  A steady 0.25 counts per read (one count every fourth read, 0.26 m/s at 1 m) is a pulse train of 0 and 1.05 m/s for a one-read window and a steady value for N = 4. */
  { float vmin1 = 1e9f, vmax1 = -1e9f, vmin4 = 1e9f, vmax4 = -1e9f;
    for (int pass = 0; pass < 2; ++pass) {
      srig q; rig(&q, true, true, true); q.s.cfg.flow_window_n = pass ? 4 : 1; q.s.win_n = 0; pump(&q, 100000);
      for (int k = 0; k < 40; ++k) {
        q.s.hal.flow_dx = (k % 4 == 0) ? 1 : 0; pump(&q, 20000);
        if (k > 8) { const float v = q.rx.last.flow[0]; if (pass == 0) { if (v < vmin1) vmin1 = v; if (v > vmax1) vmax1 = v; } else { if (v < vmin4) vmin4 = v; if (v > vmax4) vmax4 = v; } }
      }
    }
    cxt_puts("  flow window: one-read window spans "); cxt_putf(vmin1); cxt_puts(" to "); cxt_putf(vmax1); cxt_puts(" m/s, four-read window "); cxt_putf(vmin4); cxt_puts(" to "); cxt_putf(vmax4); cxt_puts(" m/s\n");
    CHECK(vmax1 - vmin1 > 0.8f); CHECK(vmax4 - vmin4 < 0.4f * (vmax1 - vmin1) + 0.01f); CHECK_NEAR(0.5f * (vmax4 + vmin4), 0.25f * 0.0209f / 0.02f, 0.2f); }
}
static void test_physics(void) {
  sb_cfg c; sb_default_cfg(&c); float v[2], counts[2] = { 0, 0 }, g[3] = { 0.0f, 0.3f, 0.0f };
  /* pure rotation about body y (0.3 rad/s) moves the image at 0.3 rad/s: the compensated velocity is zero when the flow rate equals the gyro */
  counts[0] = 0.3f * 0.02f / c.flow_rad_per_count; sb_flow_velocity(&c, counts, 0.02f, g, 1.5f, v); CHECK_NEAR(v[0], 0.0f, 1e-4f);
  g[1] = 0.0f; counts[0] = 1.0f; sb_flow_velocity(&c, counts, 0.02f, g, 2.0f, v); CHECK_NEAR(v[0], 1.0f * c.flow_rad_per_count / 0.02f * 2.0f, 1e-4f);
  const float a_lvl[3] = { 0, 0, 9.81f }, a_t[3] = { 0, 9.81f * 0.7071068f, 9.81f * 0.7071068f }; CHECK_NEAR(sb_range_agl(2.0f, a_lvl), 2.0f, 1e-5f); CHECK_NEAR(sb_range_agl(2.0f, a_t), 1.4142f, 1e-3f);
  const float a_free[3] = { 0, 0, 0 }; CHECK_NEAR(sb_range_agl(2.0f, a_free), 2.0f, 1e-6f);
}
static void test_failures(void) {
  srig g; rig(&g, true, true, true); pump(&g, 50000);
  g.s.hal.imu_present = false; pump(&g, 20000);                               /* the IMU stops answering: six failed reads clear the flag and the validity bits */
  CHECK(!(g.s.flags & SB_F_IMU_OK) && !(g.rx.last.valid & (SENS_V_GYRO | SENS_V_ACC)) && g.s.n_imu_fail >= 6u);
  g.s.hal.imu_present = true; pump(&g, 10000); CHECK((g.s.flags & SB_F_IMU_OK));  /* and it recovers when the part answers again (the config is still in the part, a power loss would need sb_init again) */
  /* the stream never talks over a request that is arriving: a half received frame blocks the stream and counts a skip */
  const uint32_t sk = g.s.n_tx_skipped; g.s.link.parser.n = 3; pump(&g, 5000); CHECK(g.s.n_tx_skipped > sk); g.s.link.parser.n = 0;
}
void run_sboard(void) { test_init(); test_stream(); test_command_phase(); test_range_and_flow(); test_physics(); test_failures(); }
