#include <string.h>
#include "cx_test.h"
#include "sim_wire.h"
#include "servo_sim.h"
#include "cx/cx_rotor.h"
#include "cx/seq_tables_gen.h"

typedef struct { hal_t mh; ring_master m; rotor_t r; servo_sim sv[6]; uint8_t fuse_level[4]; } rrig;
static void rig_pump(rrig *g, uint32_t us) {                       /* 10 us steps: the master side, the wire, the rotor and the six servo simulators */
  for (uint32_t t = 0; t < us; t += 10u) {
    hal_host_advance(&g->mh, 10); ring_master_poll(&g->m);
    rotor_step(&g->r, 10);
    wire_pump(&g->mh, CX_UART_FC_RING_A, &g->r.hal, CX_UART_RO_RING, 0);
    {
      g->fuse_level[0] = g->r.hal.gpio_out[CXP_RO_EN_12A]; g->fuse_level[1] = g->r.hal.gpio_out[CXP_RO_EN_12B]; g->fuse_level[2] = g->r.hal.gpio_out[CXP_RO_EN_6A]; g->fuse_level[3] = g->r.hal.gpio_out[CXP_RO_EN_6B];
      servos_run(g->sv, 6, 10);
    }
  }
}
static void rig_init_r(rrig *g, bool commissioning) {
  memset(g, 0, sizeof *g);
  hal_host_init(&g->mh); hal_host_init(&g->r.hal);
  hal_uart_open(&g->mh, CX_UART_FC_RING_A, 1000000u, CX_UART_DE_SOFT); ring_master_init(&g->m, &g->mh, CX_UART_FC_RING_A, CXP_FC_RINGA_DE);
  rotor_cfg c; rotor_default_cfg(&c, false); c.commissioning = commissioning; rotor_init(&g->r, &c);
  g->r.hal.adc[CXP_RO_ADC_VIN] = (uint16_t)(25.0f / 0.008862f);     /* 25 V ring input */
  for (int i = 0; i < 6; ++i) {
    const rotor_servo_cfg *s = &c.servo[i];
    uint8_t ef = s->efuse; const uint8_t *pin = &g->fuse_level[ef == EF_12A ? 0 : ef == EF_12B ? 1 : ef == EF_6A ? 2 : 3];
    servo_init(&g->sv[i], &g->r.hal, s->bus ? CX_UART_RO_BUS_B : CX_UART_RO_BUS_A, s->id, (ft_model_t)s->model, pin);
  }
  for (int i = 0; i < 6; ++i) g->r.hal.gpio_in[CXP_RO_FLT_12A] = 1, g->r.hal.gpio_in[CXP_RO_FLT_12B] = 1, g->r.hal.gpio_in[CXP_RO_FLT_6A] = 1, g->r.hal.gpio_in[CXP_RO_FLT_6B] = 1;
  rig_pump(g, 1000);
}
static uint8_t xact(rrig *g, uint8_t cmd, const uint8_t *a, uint8_t n, ring_result *res, uint8_t *data) {
  CHECK(ring_master_send(&g->m, RING_ADDR_ROTOR_A, cmd, a, n));
  for (int k = 0; k < 200; ++k) { rig_pump(g, 10); if (ring_master_take(&g->m, res)) { if (res->ok && data && res->len) memcpy(data, res->data, res->len); return res->ok ? res->status : 0xFF; } }
  return 0xFE;
}
static void test_status_and_locks(void) {
  rrig g; rig_init_r(&g, false); ring_result res; uint8_t d[64];
  g.r.cfg.pose_mode = false; g.r.cfg.lock_active_high = true;           /* CHANGED TEST (stage 7): this test checks the raw debounce, the default is now the body3 pose bits with active-low Hall switches (test_pose below) */
  CHECK(xact(&g, RING_CMD_STATUS, 0, 0, &res, d) == RING_ST_OK); CHECK(res.len == 33);
  CHECK(d[0] == 0 && d[2] == 0);                                         /* all fuses off at boot, no locks */
  CHECK_NEAR((float)cx_get_u16(d + 4), 2500.0f, 15.0f);                  /* VIN in 10 mV */
  /* lock debounce: 3 ms chatter is ignored, a steady level for 5 ms is accepted */
  g.r.hal.gpio_in[CXP_RO_LOCK2] = 1; rig_pump(&g, 3000); g.r.hal.gpio_in[CXP_RO_LOCK2] = 0; rig_pump(&g, 10000); CHECK(g.r.lock_db == 0);
  g.r.hal.gpio_in[CXP_RO_LOCK2] = 1; g.r.hal.gpio_in[CXP_RO_LOCK5] = 1; rig_pump(&g, 8000);
  CHECK(xact(&g, RING_CMD_LOCK_STATE, 0, 0, &res, d) == RING_ST_OK && d[0] == 0x12);
  /* unknown command */
  CHECK(xact(&g, 0x55, 0, 0, &res, d) == RING_ST_UNKNOWN_CMD);
}
static uint8_t move(rrig *g, uint8_t bus, uint8_t id, uint16_t pos, uint16_t speed) {
  uint8_t a[6] = { bus, id, (uint8_t)pos, (uint8_t)(pos >> 8), (uint8_t)speed, (uint8_t)(speed >> 8) }; ring_result res; return xact(g, RING_CMD_SERVO_MOVE, a, 6, &res, 0);
}
static uint8_t move9(rrig *g, uint8_t bus, uint8_t id, uint16_t pos, uint16_t speed, uint8_t acc, uint16_t tq) {
  uint8_t a[9] = { bus, id, (uint8_t)pos, (uint8_t)(pos >> 8), (uint8_t)speed, (uint8_t)(speed >> 8), acc, (uint8_t)tq, (uint8_t)(tq >> 8) }; ring_result res; return xact(g, RING_CMD_SERVO_MOVE, a, 9, &res, 0);
}
static uint32_t wait_free(rrig *g, uint32_t max_ms) { const uint32_t t0 = hal_time_us(&g->mh); for (uint32_t k = 0; k < max_ms / 2u && g->r.move_mask; ++k) rig_pump(g, 2000); return hal_time_us(&g->mh) - t0; }
/* the current budget (firmware 0.2): replaces the one-big-servo rule.  Stall currents [repo arms_actuators.json]: winch STS3215 2.7 A, crank STS3250 4.2 A, selector SCS0009 0.9 A; budget 11.0 A. */
static void test_budget(void) {
  rrig g; rig_init_r(&g, false); ring_result res; uint8_t d[64];
  CHECK(g.r.cfg.budget_mA == ROTOR_BUDGET_MA && ROTOR_BUDGET_MA == 8500);      /* CHANGED TEST (stage 7, D5 of the board engineer): 8500 mA counted at the torque limits, was 11000 mA at the stall currents */
  CHECK(move(&g, 0, 1, 2400, 2000) != RING_ST_OK);                         /* moving an unpowered servo is refused */
  const uint8_t all = 0x0F; CHECK(xact(&g, RING_CMD_EFUSE_ENABLE, &all, 1, &res, d) == RING_ST_OK && d[0] == 0x0F);
  rig_pump(&g, 20000);                                                   /* servo polling starts */
  CHECK(g.r.st_valid[0] && g.r.st_valid[3]);
  const uint32_t t0 = hal_time_us(&g.mh);
  /* torque limits of the board engineer: crank 796 permille = 3.40 A, winch 204 permille = 0.74 A (I = I0 + (Is - I0) x limit) */
  CHECK(move9(&g, 0, 1, 2400, 2000, 0, 204) == RING_ST_OK);                /* winch of arm slot 0 */
  CHECK(g.r.move_mA_sum == 742 && g.r.move_mask == 0x01);
  CHECK(move9(&g, 0, 2, 2600, 2000, 0, 796) == RING_ST_OK);                /* its crank: 4.15 A, one arm swing */
  CHECK(g.r.move_mA_sum == 742 + 3404);
  CHECK(move9(&g, 1, 1, 2600, 2000, 0, 204) == RING_ST_OK);                /* winch of the other arm */
  CHECK(move9(&g, 1, 2, 2600, 2000, 0, 796) == RING_ST_OK);                /* second crank: both arms at their limits 8.29 A, inside 8.5 A (the stall-sum budget refused this, D1) */
  CHECK(g.r.move_mA_sum == 2u * (742u + 3404u) && g.r.move_denied == 0 && g.r.move_mask == 0x1B);
  CHECK(move9(&g, 0, 3, 200, 1000, 0, 0) == RING_ST_OK && g.r.move_mA_sum == 2u * (742u + 3404u));       /* the selector is on the 6 V branch: moves, not counted */
  CHECK(move9(&g, 0, 1, 2450, 2000, 0, 204) == RING_ST_OK && g.r.move_mA_sum == 2u * (742u + 3404u));      /* re-targeting a moving servo does not count its current twice */
  wait_free(&g, 800);
  CHECK(move(&g, 0, 1, 2400, 2000) == RING_ST_OK && move(&g, 0, 2, 2600, 2000) == RING_ST_OK);          /* no limit sent (the 6 byte form): the winch holds its last limit 204 until a new one comes... */
  wait_free(&g, 800);
  CHECK(move(&g, 0, 2, 2500, 2000) == RING_ST_OK && move(&g, 1, 2, 2500, 2000) == RING_ST_OK);           /* ... and the cranks keep 796: both together 6.81 A */
  CHECK(g.r.move_mA_sum == 2u * 3404u);
  CHECK(move9(&g, 1, 1, 2500, 2000, 0, 204) == RING_ST_OK && move9(&g, 0, 1, 2500, 2000, 0, 1000) == RING_ST_BUSY);    /* 6.81 + 0.74 = 7.55 A fits; a winch with no torque limit counts at its stall current 2.7 A: 10.25 A > 8.5 A, refused */
  CHECK(g.r.move_denied == 1);
  wait_free(&g, 800);
  CHECK(move9(&g, 0, 2, 2600, 2000, 0, 796) == RING_ST_OK && move9(&g, 0, 1, 2600, 2000, 0, 204) == RING_ST_OK && move9(&g, 1, 2, 2600, 2000, 0, 796) == RING_ST_OK && move9(&g, 1, 1, 2600, 2000, 0, 204) == RING_ST_OK);
  CHECK(xact(&g, RING_CMD_STATUS, 0, 0, &res, d) == RING_ST_OK && d[8] == g.r.move_mask && (d[3] & ROTOR_FL_MOVING));
  const uint32_t t_free = wait_free(&g, 800);
  cxt_puts("  budget: four moves of up to 402 counts at 2000 counts/s released after "); cxt_puti((long)(t_free / 1000)); cxt_puts(" ms (ideal 201 ms), peak "); cxt_puti((long)g.r.move_mA_peak); cxt_puts(" mA\n");
  CHECK(g.r.move_mask == 0 && t_free > 60000u && t_free < 600000u);
  CHECK(g.r.move_mA_peak <= ROTOR_BUDGET_MA);                              /* the budget was never exceeded */
  (void)t0;
  /* the old rule is the budget 4200 mA */
  wait_free(&g, 800); g.r.cfg.budget_mA = 4200;
  CHECK(move9(&g, 0, 2, 2300, 2000, 0, 1000) == RING_ST_OK);               /* 4.2 A: the single crank at stall is allowed */
  CHECK(move9(&g, 0, 1, 2300, 2000, 0, 1000) == RING_ST_BUSY);             /* winch beside it at stall: 6.9 A > 4.2 A */
  CHECK(move(&g, 1, 2, 2300, 2000) == RING_ST_BUSY);
  wait_free(&g, 800); g.r.cfg.budget_mA = 1000;
  CHECK(move9(&g, 0, 2, 2400, 2000, 0, 1000) == RING_ST_OK);               /* a single servo is always allowed, even over the budget */
  CHECK(move9(&g, 0, 1, 2200, 1000, 0, 1000) == RING_ST_BUSY);
  wait_free(&g, 800); g.r.cfg.budget_mA = ROTOR_BUDGET_MA;
  /* a stuck servo never arrives: its share is released by the time-out of the move */
  g.sv[1].torque = false; g.r.cfg.big_move_max_us = 400000u;
  CHECK(move(&g, 0, 2, 2800, 500) == RING_ST_OK);
  CHECK(g.r.move_mask & 0x02);
  uint32_t t1 = hal_time_us(&g.mh); uint32_t tf = 0;
  for (int k = 0; k < 600 && !tf; ++k) { rig_pump(&g, 2000); if (!(g.r.move_mask & 0x02)) tf = hal_time_us(&g.mh) - t1; }
  cxt_puts("  stuck servo: share released by the time-out after "); cxt_puti((long)(tf / 1000)); cxt_puts(" ms\n");
  CHECK(tf > 0 && tf < 1000000u);
  /* torque off gives the share back at once */
  CHECK(move(&g, 0, 1, 2000, 2000) == RING_ST_OK && (g.r.move_mask & 1u));
  { const uint8_t ta[3] = {0, 1, 0}; CHECK(xact(&g, RING_CMD_SERVO_TORQUE, ta, 3, &res, d) == RING_ST_OK && !(g.r.move_mask & 1u)); }
  /* STATUS shows the servos */
  CHECK(xact(&g, RING_CMD_STATUS, 0, 0, &res, d) == RING_ST_OK && d[0] == 0x0F);
  { const uint8_t ra[4] = {0, 3, FT_REG_PRESENT_POS, 8}; const uint8_t st = xact(&g, RING_CMD_SERVO_READ, ra, 4, &res, d); cxt_puts("  servo read status "); cxt_puti(st); cxt_puts(" len "); cxt_puti(res.len); cxt_puts(" valid "); cxt_puti(g.r.st_valid[2]); cxt_puts("\n"); CHECK(st == RING_ST_OK && res.len == 8); }
}
/* the 9 byte SERVO_MOVE: acc (ACC register of the STS servos) and the torque limit; the 6 byte form of firmware 0.1 still works */
static void test_move9(void) {
  rrig g; rig_init_r(&g, false); ring_result res; uint8_t d[64]; const uint8_t all = 0x0F;
  CHECK(xact(&g, RING_CMD_EFUSE_ENABLE, &all, 1, &res, d) == RING_ST_OK); rig_pump(&g, 20000);
  CHECK(move9(&g, 0, 2, 2600, 1500, 228, 700) == RING_ST_OK);              /* crank, ACC 228 (= 22800 counts/s2), torque limit 70 percent */
  rig_pump(&g, 40000);
  CHECK(g.sv[1].acc_reg == 228 && g.sv[1].acc_writes == 1 && g.sv[1].tlim == 700 && g.sv[1].tlim_writes == 1 && g.sv[1].goal == 2600 && g.sv[1].last_goal_speed == 1500);
  CHECK(move9(&g, 0, 2, 2500, 1500, 228, 700) == RING_ST_OK); rig_pump(&g, 40000);
  CHECK(g.sv[1].tlim_writes == 1 && g.sv[1].acc_writes == 2 && g.sv[1].goal == 2500);     /* the same limit is not written again */
  CHECK(move9(&g, 0, 2, 2450, 1500, 228, 400) == RING_ST_OK); rig_pump(&g, 40000);
  CHECK(g.sv[1].tlim == 400 && g.sv[1].tlim_writes == 2);
  CHECK(move9(&g, 0, 3, 200, 300, 50, 500) == RING_ST_OK); rig_pump(&g, 40000);              /* SCS0009: no ACC register, the torque limit is still written */
  CHECK(g.sv[2].acc_writes == 0 && g.sv[2].tlim == 500 && g.sv[2].goal == 200);
  CHECK(move9(&g, 0, 1, 2300, 1500, 0, 0) == RING_ST_OK); rig_pump(&g, 40000);               /* acc 0 and torque 0 leave both registers alone: the plain goal write of the 6 byte form */
  CHECK(g.sv[0].acc_writes == 0 && g.sv[0].tlim_writes == 0 && g.sv[0].goal == 2300);
  CHECK(move(&g, 0, 1, 2200, 1500) == RING_ST_OK); rig_pump(&g, 40000); CHECK(g.sv[0].goal == 2200 && g.sv[0].acc_writes == 0);
  /* a move turns the torque on: the goal is written first, then the torque switch */
  { const uint8_t ta[3] = {0, 1, 0}; CHECK(xact(&g, RING_CMD_SERVO_TORQUE, ta, 3, &res, d) == RING_ST_OK); rig_pump(&g, 40000); CHECK(!g.sv[0].torque && !g.r.torque_on[0]);
    CHECK(move9(&g, 0, 1, 2100, 1500, 228, 0) == RING_ST_OK); rig_pump(&g, 60000); CHECK(g.sv[0].torque && g.sv[0].goal == 2100 && g.r.torque_on[0]); }
  CHECK(move9(&g, 0, 1, 2200, 1500, 10, 1001) == RING_ST_BAD_ARG);                           /* torque limit above 1000 permille */
}
static void test_shed(void) {
  rrig g; rig_init_r(&g, false); ring_result res; uint8_t d[64]; const uint8_t all = 0x0F;
  CHECK(xact(&g, RING_CMD_EFUSE_ENABLE, &all, 1, &res, d) == RING_ST_OK); rig_pump(&g, 20000);
  CHECK(g.r.hal.gpio_out[CXP_RO_EN_12A] && g.r.hal.gpio_out[CXP_RO_EN_6A]);
  CHECK(move(&g, 0, 1, 2400, 2000) == RING_ST_OK);
  /* the ring input collapses from 25 V to 18 V.  Measure the time from the change to the 12 V enable pins going low. */
  g.r.hal.adc[CXP_RO_ADC_VIN] = (uint16_t)(18.0f / 0.008862f);
  uint32_t t_us = 0; bool done = false;
  for (uint32_t t = 0; t < 1000 && !done; t += 5) { rotor_step(&g.r, 5); if (!g.r.hal.gpio_out[CXP_RO_EN_12A] && !g.r.hal.gpio_out[CXP_RO_EN_12B]) { done = true; t_us = t + 5u; } }
  cxt_puts("  VIN step 25 V to 18 V: 12 V fuses off after "); cxt_puti((long)t_us); cxt_puts(" us (task period 100 us)\n");
  CHECK(done && t_us <= 100u);
  CHECK(g.r.hal.gpio_out[CXP_RO_EN_6A] && g.r.hal.gpio_out[CXP_RO_EN_6B]);                 /* the 6 V small servos keep their power */
  CHECK(g.r.move_mask == 0 && g.r.shed && (g.r.flags & ROTOR_FL_SHED));
  CHECK(move(&g, 0, 1, 2500, 2000) == RING_ST_SHED);
  CHECK(xact(&g, RING_CMD_EFUSE_ENABLE, &all, 1, &res, d) == RING_ST_SHED && d[0] == 0x0C);   /* the request is kept, the 12 V part is held off */
  /* recovery: 25 V again.  No re-enable before 100 ms of good VIN, then 12A, 50 ms later 12B */
  g.r.hal.adc[CXP_RO_ADC_VIN] = (uint16_t)(25.0f / 0.008862f);
  const uint32_t t0 = hal_time_us(&g.r.hal); uint32_t ta = 0, tb = 0;
  for (uint32_t t = 0; t < 400000u && !tb; t += 100) { rotor_step(&g.r, 100); const uint32_t now = hal_time_us(&g.r.hal) - t0; if (!ta && g.r.hal.gpio_out[CXP_RO_EN_12A]) ta = now; if (!tb && g.r.hal.gpio_out[CXP_RO_EN_12B]) tb = now; }
  cxt_puts("  VIN back to 25 V: 12A on after "); cxt_puti((long)(ta / 1000)); cxt_puts(" ms, 12B on after "); cxt_puti((long)(tb / 1000)); cxt_puts(" ms (staggered)\n");
  CHECK(ta >= 100000u && ta < 220000u && tb > ta + 40000u && tb < ta + 80000u);
  /* a dip that is shorter than a task period but visible to the sampler still sheds; a 22.5 V sag does not */
  g.r.hal.adc[CXP_RO_ADC_VIN] = (uint16_t)(22.5f / 0.008862f); rig_pump(&g, 5000); CHECK(g.r.shed_events == 1);
  /* fuse fault: FLT low for 2 ms latches the fuse off */
  g.r.hal.gpio_in[CXP_RO_FLT_6B] = 0; rig_pump(&g, 1500); CHECK(g.r.ef_eff & EF_6B); rig_pump(&g, 1500); CHECK(!(g.r.ef_eff & EF_6B) && (g.r.ef_fault & EF_6B));
  g.r.hal.gpio_in[CXP_RO_FLT_6B] = 1; rig_pump(&g, 1000); CHECK(!(g.r.ef_eff & EF_6B));        /* stays latched until the flight board asks again */
}
static void test_duplicate_and_loss(void) {
  rrig g; rig_init_r(&g, false); ring_result res; uint8_t d[64]; const uint8_t all = 0x0F;
  CHECK(xact(&g, RING_CMD_EFUSE_ENABLE, &all, 1, &res, d) == RING_ST_OK); rig_pump(&g, 20000);
  /* the same request frame twice (a retry after a lost reply): the move is executed once */
  uint8_t pl[7] = { 77, 0, 3, 0x00, 0x09, 0xE8, 0x03 }; uint8_t f[RING_MAX_FRAME]; size_t n = ring_encode(f, sizeof f, RING_ADDR_ROTOR_A, RING_CMD_SERVO_MOVE, pl, 7);
  const uint32_t tx0 = g.r.n_servo_tx; cx_host_uart *u = &g.r.hal.uart[CX_UART_RO_RING];
  for (int rep = 0; rep < 2; ++rep) { for (size_t i = 0; i < n; ++i) { u->rx[u->rxh] = f[i]; u->rxh = (uint16_t)((u->rxh + 1u) % 1024u); } rig_pump(&g, 2000); }
  rig_pump(&g, 5000);
  CHECK(g.r.ring.n_dup == 1);
  CHECK(g.r.n_servo_tx - tx0 >= 1); CHECK(g.sv[2].moves == 1);
  /* ring silent for 2 s: the 12 V fuses are dropped, the 6 V stay */
  rig_pump(&g, 600000); CHECK(g.r.flags & ROTOR_FL_RING_LOSS); CHECK(g.r.ef_eff == 0x0F);
  rig_pump(&g, 1500000); CHECK(g.r.ef_eff == 0x0C);
  /* a frame brings the flag back */
  CHECK(xact(&g, RING_CMD_STATUS, 0, 0, &res, d) == RING_ST_OK); rig_pump(&g, 20000); CHECK(!(g.r.flags & ROTOR_FL_RING_LOSS));
  /* a firmware hang: the watchdog is not kicked any more */
  const uint32_t k0 = g.r.hal.wdg_kicks; rig_pump(&g, 100000); CHECK(g.r.hal.wdg_kicks > k0 + 5);
  g.r.hal.hang = true; const uint32_t k1 = g.r.hal.wdg_kicks; rig_pump(&g, 200000); CHECK(g.r.hal.wdg_kicks == k1);
}
static void test_relay(void) {
  rrig g; rig_init_r(&g, false); ring_result res; uint8_t d[64]; const uint8_t all = 0x0F;
  CHECK(xact(&g, RING_CMD_EFUSE_ENABLE, &all, 1, &res, d) == RING_ST_OK); rig_pump(&g, 20000);
  uint8_t pkt[16]; size_t n = ft_build_write(pkt, sizeof pkt, 1, FT_REG_GOAL_POS, (const uint8_t[]){0, 8}, 2);
  uint8_t a[20]; a[0] = 0; memcpy(a + 1, pkt, n);
  CHECK(xact(&g, RING_CMD_RELAY, a, (uint8_t)(n + 1u), &res, d) == RING_ST_BAD_ARG);       /* a write is refused unless commissioning is enabled */
  n = ft_build_read(pkt, sizeof pkt, 1, FT_REG_PRESENT_POS, 8); memcpy(a + 1, pkt, n);
  uint8_t st = RING_ST_BUSY; for (int k = 0; k < 20 && st == RING_ST_BUSY; ++k) { st = xact(&g, RING_CMD_RELAY, a, (uint8_t)(n + 1u), &res, d); rig_pump(&g, 700); }   /* BUSY while a poll owns the bus: the master retries */
  CHECK(st == RING_ST_OK);
}
/* body3 pose bits: Hall bolt-in (active low, open wire = not in) + servo position windows of rev6/pose_table.json.  Every case drives the pins and the servo simulators, then reads the bits over the ring. */
static void set_hall(rrig *g, uint8_t in_mask) { const uint16_t pins[6] = { CXP_RO_LOCK1, CXP_RO_LOCK2, CXP_RO_LOCK3, CXP_RO_LOCK4, CXP_RO_LOCK5, CXP_RO_LOCK6 }; for (int i = 0; i < 6; ++i) g->r.hal.gpio_in[pins[i]] = ((in_mask >> i) & 1) ? 0 : 1; }
static uint8_t pose_read(rrig *g) { ring_result res; uint8_t d[8]; rig_pump(g, 40000); CHECK(xact(g, RING_CMD_LOCK_STATE, 0, 0, &res, d) == RING_ST_OK); return d[0]; }
static void test_pose(void) {
  rrig g; rig_init_r(&g, false); ring_result res; uint8_t d[64];
  CHECK(g.r.cfg.pose_mode && !g.r.cfg.lock_active_high);                 /* defaults of stage 7: pose bits, Hall switches active low */
  const uint8_t all = 0x0F; CHECK(xact(&g, RING_CMD_EFUSE_ENABLE, &all, 1, &res, d) == RING_ST_OK);
  set_hall(&g, 0); rig_pump(&g, 30000);
  /* servo 1 = winch of the first arm slot, 2 = its crank; 4 and 5 the second slot (ids 1 and 2 on bus B).  A rotor: Hall bit 0 = L2 of arm 0, bit 3 = L2 of arm 2 */
  g.sv[1].pos = g.sv[1].goal = SQ_HOME_CRANK; g.sv[0].pos = g.sv[0].goal = SQ_HOME_WINCH; g.sv[4].pos = g.sv[4].goal = SQ_HOME_CRANK; g.sv[3].pos = g.sv[3].goal = SQ_HOME_WINCH;
  CHECK(pose_read(&g) == 0);                                              /* crank at home but no bolt: no stow bit (open wire reads bolt not in) */
  set_hall(&g, 0x01); CHECK(pose_read(&g) == 0x01);                       /* L2 of arm 0 in: stow bit of slot 0 only */
  set_hall(&g, 0x09); CHECK(pose_read(&g) == 0x09);                       /* both: the mask 0x09 the flight computer expects for STOWED */
  g.sv[1].pos = g.sv[1].goal = SQ_HOME_CRANK + 13; CHECK(pose_read(&g) == 0x08);       /* 13 counts off home: outside the window of 12, stow bit of slot 0 drops */
  g.sv[1].pos = g.sv[1].goal = SQ_HOME_CRANK - 888; g.sv[4].pos = g.sv[4].goal = SQ_HOME_CRANK - 888;
  CHECK(pose_read(&g) == 0x12);                                           /* propeller: crank -888 counts, bolt in: mask 0x12 */
  g.sv[1].pos = g.sv[1].goal = SQ_HOME_CRANK - 888 - 26; CHECK(pose_read(&g) == 0x10);  /* 26 counts off: outside 25, prop bit of slot 0 drops */
  set_hall(&g, 0); g.sv[1].pos = g.sv[1].goal = SQ_HOME_CRANK - 2000; g.sv[4].pos = g.sv[4].goal = SQ_HOME_CRANK - 2000 + 300;
  CHECK(pose_read(&g) == 0x24);                                           /* legs: no bolt needed; the wide window (329) holds 300 counts off the table value */
  g.sv[4].pos = g.sv[4].goal = SQ_HOME_CRANK - 2000 + 330; CHECK(pose_read(&g) == 0x04);
  /* no servo reply (12 V off): every bit drops, the stand-up faults instead of walking on */
  g.sv[1].pos = g.sv[1].goal = SQ_HOME_CRANK - 2000; set_hall(&g, 0x09); const uint8_t off = 0x00; CHECK(xact(&g, RING_CMD_EFUSE_ENABLE, &off, 1, &res, d) == RING_ST_OK); CHECK(pose_read(&g) == 0);
  /* chatter: the servo position is the mean of 3 reads and a bit needs 5 equal ms; one wrong read does not move a bit */
  CHECK(rotor_pose_arm(&g.r.cfg.pose, 1, true, SQ_HOME_CRANK, true, SQ_HOME_WINCH) == 0x01 && rotor_pose_arm(&g.r.cfg.pose, 1, false, SQ_HOME_CRANK, true, 0) == 0);
  /* B rotor window of the propeller pose: bolts L0 L0n L1 all in, crank home, winch inside [table 1528 -60, +260] */
  rotor_cfg cb; rotor_default_cfg(&cb, true);
  CHECK(rotor_pose_arm(&cb.pose, 7, true, SQ_HOME_CRANK, true, SQ_HOME_WINCH + 1528) == 0x02);
  CHECK(rotor_pose_arm(&cb.pose, 7, true, SQ_HOME_CRANK, true, SQ_HOME_WINCH + 1528 + 206) == 0x02);      /* the deploy payout goal (cord slack) is inside */
  CHECK(rotor_pose_arm(&cb.pose, 7, true, SQ_HOME_CRANK, true, SQ_HOME_WINCH + 1528 - 61) == 0);
  CHECK(rotor_pose_arm(&cb.pose, 3, true, SQ_HOME_CRANK, true, SQ_HOME_WINCH + 1528) == 0);              /* one bolt out: no prop bit */
  CHECK(rotor_pose_arm(&cb.pose, 7, true, SQ_HOME_CRANK, true, SQ_HOME_WINCH) == 0x01);                   /* stowed: all three bolts, crank and winch at home */
  CHECK(rotor_pose_arm(&cb.pose, 7, true, SQ_HOME_CRANK, true, SQ_HOME_WINCH + 13) == 0x01);              /* the 0.2 mm slack the sequence leaves (13 counts) is inside the stow window */
  CHECK(rotor_pose_arm(&cb.pose, 7, true, SQ_HOME_CRANK, true, SQ_HOME_WINCH + 41) == 0);
  CHECK(rotor_pose_arm(&cb.pose, 0, true, SQ_HOME_CRANK - 2054 + 250, true, 705) == 0x04);                /* B leg window 253 */
}
void run_rotor(void) { test_pose(); test_status_and_locks(); test_budget(); test_move9(); test_shed(); test_duplicate_and_loss(); test_relay(); }
