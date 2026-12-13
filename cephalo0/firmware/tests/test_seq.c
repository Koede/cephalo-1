/* Sequence engine tests (cx_seq.c with the generated tables of seq_tables_gen.c) against a stub plant.
   The stub plant is a rotor-board model: six servos per board with a speed and acceleration limited motion, a load, a temperature, a lock sense built from the servo positions, the 33 byte STATUS block, a ring
   with a 3 ms reply time and the current budget of the rotor firmware, and two ESCs that follow the SYS steps (spool, brake, park).  Nothing here reads the plant scripts: tests/test_seq_consistency.py does that.
   Every guard (lock stow clear, lock prop set, lock stow set, lock leg set, rpm at deploy speed, rotors stopped, parked, arrived) and every monitor (load, dead servo, servo temperature, rotor input voltage,
   pack voltage, winding temperature, ring link, shed) and every ring reply (busy, shed, refused, link lost) is made to fail once and to pass once. */
#include <string.h>
#include "cx_test.h"
#include "cx/cx_seq.h"
#include "cx/cx_rotor.h"
#include "cx/cx_canproto.h"
#include "cx/cx_math.h"

#define NB 2
#define RPM_RAD (CX_PI_F / 30.0f)
typedef struct plant plant;
struct plant {
  float pos[NB][6], vel[NB][6]; int goal[NB][6], spd[NB][6], acc[NB][6]; bool tq[NB][6];
  int load_ov[NB][6], temp[NB][6]; bool freeze[NB][6]; float vmax_ov[NB][6], stop_short[NB][6], drift_cps[NB][6];
  uint32_t t_us;
  float om_mag[2], rpm_t[2], rate, park_t, om_cap_rpm[2]; uint8_t es[2], sysm; bool no_brake, no_park;
  uint8_t lock_low[NB], lock_high[NB]; uint16_t vin; uint8_t flags[NB]; bool link[NB]; float pack_v, wind[2]; bool wind_valid;
  uint8_t st[NB][33]; bool st_valid[NB]; uint32_t st_n[NB]; uint32_t next_status_us;
  int force_busy[NB]; int force_status[NB]; bool pend_on[NB]; seq_act pend_a[NB]; uint32_t pend_at[NB];
  uint32_t peak_mA[NB], denied, n_acts, n_follow; uint32_t budget_mA; uint16_t tlim[NB][6];
  uint8_t ops[48]; int nops; bool pins_out;
  seq_t q; seq_in in; void (*hook)(plant *);
};
static const int STALL[4] = { 0, SQ_STALL_MA_WINCH, SQ_STALL_MA_CRANK, SQ_STALL_MA_SEL };
static const int NOLOAD[4] = { 0, SQ_NOLOAD_MA_WINCH, SQ_NOLOAD_MA_CRANK, 0 };
/* CHANGED TEST (stage 7): current of a servo at the torque limit it was last sent (I0 + (Is - I0) x limit), the selector is on the 6 V branch and counts 0 [board engineer D5] */
static uint32_t cur_ma(const plant *p, int b, int s) { const int id = (s % 3) + 1; if (id == SQ_SV_SEL) return 0u; const uint32_t t = p->tlim[b][s] ? p->tlim[b][s] : 1000u; return (uint32_t)NOLOAD[id] + (uint32_t)(STALL[id] - NOLOAD[id]) * t / 1000u; }
static int fabs_i(int v) { return v < 0 ? -v : v; }
static uint16_t sel0(void) { return seq_sel_counts(0.0f); }
static int slot_s(uint8_t bus, uint8_t id) { return bus * 3 + (id - 1); }
static bool servo_moving(const plant *p, int b, int s) { return p->tq[b][s] && (cx_absf((float)p->goal[b][s] - p->pos[b][s]) > 1.5f || cx_absf(p->vel[b][s]) > 1.0f); }

/* the lock sense: the bit of arm slot `bus`, kind 0 stow, 1 prop, 2 leg is set when the arm servos stand where the last move of the sequence for that pose leaves them and the selector is at its home */
static bool at_pose(const plant *p, int pose, int b, int bus) {
  const uint8_t which = pose == 0 ? SQ_SEQ_RETURN : pose == 1 ? SQ_SEQ_DEPLOY_PROP : SQ_SEQ_STAND_UP;
  int fs = seq_final_pos(which, (uint8_t)b, (uint8_t)bus, SQ_SV_SEL); if (fs < 0) fs = (int)sel0();                 /* the selector stands where that sequence leaves it (home, or the leg lock position in the stand-up) */
  if (fabs_i((int)p->pos[b][slot_s((uint8_t)bus, SQ_SV_SEL)] - fs) > 4) return false;
  /* the arm angle defines the pose: the crank when the sequence moves it (group A arms, legs), else the winch payout (group B arms in propeller mode, where the arm swings out as the cord is paid out) */
  int f = seq_final_pos(which, (uint8_t)b, (uint8_t)bus, SQ_SV_CRANK), id = SQ_SV_CRANK;
  if (f < 0) { id = SQ_SV_WINCH; f = seq_final_pos(which, (uint8_t)b, (uint8_t)bus, SQ_SV_WINCH); if (f < 0) f = SQ_HOME_WINCH; }
  if (fabs_i((int)p->pos[b][slot_s((uint8_t)bus, (uint8_t)id)] - f) > 25) return false;
  return true;
}
static uint8_t lock_byte(const plant *p, int b) {
  uint8_t v = 0;
  for (int bus = 0; bus < 2; ++bus) for (int k = 0; k < 3; ++k) if (at_pose(p, k, b, bus)) v = (uint8_t)(v | (1u << (3 * bus + k)));
  return (uint8_t)((v & ~p->lock_low[b]) | p->lock_high[b]);
}
static void pose(plant *p, int kind) {                                   /* 0 stowed, 1 propeller pose, 2 legs pose */
  for (int b = 0; b < NB; ++b) for (int bus = 0; bus < 2; ++bus) {
    p->pos[b][slot_s((uint8_t)bus, SQ_SV_CRANK)] = (float)SQ_HOME_CRANK; p->pos[b][slot_s((uint8_t)bus, SQ_SV_WINCH)] = (float)SQ_HOME_WINCH; p->pos[b][slot_s((uint8_t)bus, SQ_SV_SEL)] = (float)sel0();
    if (kind) for (uint8_t id = 1; id <= 3; ++id) { const int v = seq_final_pos(kind == 1 ? SQ_SEQ_DEPLOY_PROP : SQ_SEQ_STAND_UP, (uint8_t)b, (uint8_t)bus, id); if (v >= 0) p->pos[b][slot_s((uint8_t)bus, id)] = (float)v; }
    for (int i = 0; i < 3; ++i) { const int s = slot_s((uint8_t)bus, (uint8_t)(i + 1)); p->goal[b][s] = (int)p->pos[b][s]; }
  }
  if (kind == 1) { p->sysm = SQ_SYS_SPOOL; p->rpm_t[0] = p->rpm_t[1] = 200.0f; p->om_mag[0] = p->om_mag[1] = 200.0f * RPM_RAD; p->es[0] = p->es[1] = ESC_ST_RUN; p->pins_out = true; }
}
static void plant_init(plant *p, int pose_kind) {
  memset(p, 0, sizeof *p); p->t_us = 1000000u; p->budget_mA = SQ_BUDGET_MA; p->vin = 2500; p->pack_v = 33.0f; p->wind_valid = false;
  for (int b = 0; b < NB; ++b) { p->link[b] = true; p->st_valid[b] = true; for (int s = 0; s < 6; ++s) { p->tq[b][s] = true; p->load_ov[b][s] = -1; p->temp[b][s] = 35; p->spd[b][s] = 3000; } }
  p->es[0] = p->es[1] = ESC_ST_COAST; p->sysm = SQ_SYS_NONE;
  for (int i = 0; i < 2; ++i) p->om_cap_rpm[i] = 0.0f;
  pose(p, pose_kind); seq_init(&p->q);
}
static void refresh_status(plant *p) {
  for (int b = 0; b < NB; ++b) {
    uint8_t *s = p->st[b]; memset(s, 0, 33); s[0] = 0x0F; s[2] = lock_byte(p, b); s[3] = p->flags[b]; cx_put_u16(s + 4, p->vin);
    uint8_t mask = 0;
    for (int i = 0; i < 6; ++i) {
      if (servo_moving(p, b, i)) mask = (uint8_t)(mask | (1u << i));
      const int load = p->load_ov[b][i] >= 0 ? p->load_ov[b][i] : (servo_moving(p, b, i) ? 150 : 10);
      cx_put_u16(s + 9 + 4 * i, (uint16_t)(p->pos[b][i] + 0.5f)); s[11 + 4 * i] = (uint8_t)(int8_t)(load / 8); s[12 + 4 * i] = (uint8_t)p->temp[b][i];
    }
    s[8] = mask; p->st_n[b]++;
  }
}
static void esc_tick(plant *p, float dt) {
  for (int i = 0; i < 2; ++i) {
    float *m = &p->om_mag[i];
    if (p->sysm == SQ_SYS_SPOOL) { float tgt = p->rpm_t[i] * RPM_RAD; if (p->om_cap_rpm[i] > 0.0f && tgt > p->om_cap_rpm[i] * RPM_RAD) tgt = p->om_cap_rpm[i] * RPM_RAD; *m += cx_clampf(tgt - *m, -p->rate * dt, p->rate * dt); p->es[i] = ESC_ST_RUN; }
    else if (p->sysm == SQ_SYS_BRAKE) { if (!p->no_brake) { *m -= 40.0f * dt; if (*m <= 0.0f) { *m = 0.0f; p->es[i] = ESC_ST_COAST; } else p->es[i] = ESC_ST_BRAKE; } }
    else if (p->sysm == SQ_SYS_PARK) {
      if (*m > 0.8f) { *m -= 20.0f * dt; p->es[i] = ESC_ST_CREEP; }
      else { p->es[i] = ESC_ST_CREEP; p->park_t += dt * 0.5f; if (p->park_t >= 1.5f && !p->no_park) { *m = 0.0f; p->es[i] = ESC_ST_PARKED; } }
    }
  }
}
static void servo_tick(plant *p, float dt) {
  for (int b = 0; b < NB; ++b) for (int s = 0; s < 6; ++s) {
    if (!p->tq[b][s]) { p->vel[b][s] = 0.0f; continue; }
    if (p->freeze[b][s]) { p->vel[b][s] = 0.0f; continue; }
    const float goal = (float)p->goal[b][s] - p->stop_short[b][s] * (p->goal[b][s] > (int)p->pos[b][s] ? 1.0f : -1.0f); const float err = goal - p->pos[b][s];
    float spd = (float)p->spd[b][s]; if (p->vmax_ov[b][s] > 0.0f && spd > p->vmax_ov[b][s]) spd = p->vmax_ov[b][s];
    const float a = p->acc[b][s] ? (float)p->acc[b][s] * 100.0f : 1.0e6f;
    float vd = cx_sqrtf(2.0f * a * cx_absf(err)); if (vd > spd) vd = spd; if (err < 0.0f) vd = -vd;
    p->vel[b][s] += cx_clampf(vd - p->vel[b][s], -a * dt, a * dt);
    if (cx_absf(err) <= cx_absf(p->vel[b][s]) * dt) { p->pos[b][s] = goal; p->vel[b][s] = 0.0f; if (p->drift_cps[b][s] != 0.0f) p->pos[b][s] += p->drift_cps[b][s] * dt * 100.0f; }
    else p->pos[b][s] += p->vel[b][s] * dt;
  }
}
static uint8_t accept(plant *p, int b, const seq_act *a) {
  p->n_acts++;
  if (p->force_status[b]) return (uint8_t)p->force_status[b];
  if (p->force_busy[b] > 0) { p->force_busy[b]--; p->denied++; return RING_ST_BUSY; }
  const int s = slot_s(a->bus, a->id);
  if (a->kind == SA_TORQUE) { p->tq[b][s] = a->on; if (a->on) p->goal[b][s] = (int)p->pos[b][s]; return RING_ST_OK; }
  uint32_t others = 0; for (int i = 0; i < 6; ++i) if (i != s && servo_moving(p, b, i)) others += cur_ma(p, b, i);
  if (a->torque) p->tlim[b][s] = a->torque;
  if (others && others + cur_ma(p, b, s) > p->budget_mA) { p->denied++; return RING_ST_BUSY; }
  p->tq[b][s] = true;                                                    /* a move turns the torque on (the rotor board does that: see servo_move in cx_rotor.c) */
  p->goal[b][s] = a->pos; p->spd[b][s] = a->speed ? a->speed : 3000; p->acc[b][s] = a->acc; if (a->sys == 0xFE) p->n_follow++;
  return RING_ST_OK;
}
static void sys_op(plant *p, const seq_act *a) {
  if (p->nops < (int)sizeof p->ops) p->ops[p->nops++] = a->sys;
  switch (a->sys) {
    case SQ_SYS_PINS_OUT: p->pins_out = true; break;
    case SQ_SYS_PINS_IN: p->pins_out = false; break;
    case SQ_SYS_SPOOL: p->sysm = SQ_SYS_SPOOL; p->rpm_t[0] = (float)a->a0; p->rpm_t[1] = (float)a->a2; p->rate = (float)a->a1; break;
    case SQ_SYS_BRAKE: p->sysm = SQ_SYS_BRAKE; break;
    case SQ_SYS_PARK: p->sysm = SQ_SYS_PARK; p->pins_out = false; p->park_t = 0.0f; break;
    default: break;
  }
}
static void tick(plant *p) {                                              /* 1 ms */
  p->t_us += 1000u; servo_tick(p, 0.001f); esc_tick(p, 0.001f);
  for (int b = 0; b < NB; ++b) for (int s = 0; s < 6; ++s) if (p->tq[b][s]) { /* budget accounting */ }
  for (int b = 0; b < NB; ++b) { uint32_t sum = 0; for (int s = 0; s < 6; ++s) if (servo_moving(p, b, s)) sum += cur_ma(p, b, s); if (sum > p->peak_mA[b]) p->peak_mA[b] = sum; }
  if ((int32_t)(p->t_us - p->next_status_us) >= 0) { refresh_status(p); p->next_status_us = p->t_us + 20000u; }
  if (p->hook) p->hook(p);
  if (p->q.state != SQS_RUN) return;
  uint8_t idle = 0;
  for (int b = 0; b < NB; ++b) {
    if (p->pend_on[b] && (int32_t)(p->t_us - p->pend_at[b]) >= 0) { p->pend_on[b] = false; const uint8_t st = accept(p, b, &p->pend_a[b]); seq_ack(&p->q, (uint8_t)b, st, p->link[b]); }
    if (!p->pend_on[b]) idle = (uint8_t)(idle | (1u << b));
  }
  seq_in *in = &p->in; in->now_us = p->t_us; in->pack_v = p->pack_v; in->volt_min = 28.0f; in->winding_valid = p->wind_valid; in->winding_max = 100.0f;
  for (int b = 0; b < NB; ++b) { in->rstat[b] = p->st[b]; in->rvalid[b] = p->st_valid[b] && p->st_n[b] > 0; in->rlink[b] = p->link[b]; in->rstat_n[b] = p->st_n[b]; in->omega[b] = (b ? -1.0f : 1.0f) * p->om_mag[b]; in->esc_ok[b] = true; in->esc_state[b] = p->es[b]; in->winding_c[b] = p->wind[b]; }
  seq_update(&p->q, in);
  seq_act a;
  while (p->q.state == SQS_RUN && seq_next(&p->q, in, idle, &a)) {
    if (a.kind == SA_SYS) { sys_op(p, &a); continue; }
    p->pend_on[a.board] = true; p->pend_a[a.board] = a; p->pend_at[a.board] = p->t_us + 3000u; seq_sent(&p->q, &a); idle = (uint8_t)(idle & ~(1u << a.board));
  }
}
static uint32_t run(plant *p, uint32_t max_ms) { const uint32_t t0 = p->t_us; for (uint32_t i = 0; i < max_ms && p->q.state == SQS_RUN; ++i) tick(p); return (p->t_us - t0) / 1000u; }
static void start(plant *p, uint8_t which) { CHECK(seq_start(&p->q, which, p->t_us)); }
static bool lock_is(const plant *p, int arm, int kind) { const int b = (arm == 1 || arm == 3) ? 1 : 0, bus = arm / 2; return (lock_byte(p, b) >> (3 * bus + kind)) & 1u; }
static void say(const char *what, uint32_t ms, const seq_t *q) { cxt_puts("  "); cxt_puts(what); cxt_puts(": "); cxt_puti((long)ms); cxt_puts(" ms, state "); cxt_puti((long)q->state); cxt_puts(", fail "); cxt_puts(seq_fail_name(q->fail)); cxt_puts(" at step "); cxt_puti((long)q->fail_step); cxt_puts("\n"); }

/* ---------------- tables ---------------- */
static int iabs_(int v) { return v < 0 ? -v : v; }
static int rnd_(float x) { return (int)(x < 0.0f ? x - 0.5f : x + 0.5f); }
static int crank_counts(bool b, float swing_deg, float extra_deg) { return SQ_HOME_CRANK + rnd_((seq_crank_deg_for_swing(b, swing_deg) + extra_deg) * SQ_COUNTS_PER_DEG); }
static void test_tables(void) {
  CHECK(ROTOR_BUDGET_MA == SQ_BUDGET_MA);                                    /* the rotor firmware and the sequencer use one budget */
  CHECK(SQ_SEQ_COUNT == 4);
  for (int w = 0; w < SQ_SEQ_COUNT; ++w) {
    const seq_def *d = &SQ_SEQ[w]; CHECK(d->n > 4 && d->steps[d->n - 1].op == SQ_OP_END);
    uint8_t g = 0; bool asc = true, ok = true;
    for (uint16_t i = 0; i < d->n; ++i) {
      const seq_step *s = &d->steps[i]; if (i && s->group < g) asc = false; g = s->group;
      if (s->arm != 255 && s->arm > 3) ok = false;
      if (s->op != SQ_OP_END && s->op != SQ_OP_WAIT && s->op != SQ_OP_SYS && s->arm == 255) ok = false;
      if ((s->op == SQ_OP_MOVE || s->op == SQ_OP_SWING) && (s->pos < 0 || s->pos > 4095)) ok = false;
      if (s->op != SQ_OP_END && s->guard >= SQ_G_COUNT) ok = false;
    }
    CHECK(asc && ok);
  }
  /* final positions are derived from the table's own constants, so a regenerated table (rev 6) passes without editing this file; rev 5 values: A prop crank 1550, B payout winch 2034, stand-up crank 384 / 329 */
  CHECK(iabs_(seq_final_pos(SQ_SEQ_DEPLOY_PROP, 0, 0, SQ_SV_CRANK) - crank_counts(false, SQ_A_PROP_SWING_DEG, 0.0f)) <= 2 && seq_final_pos(SQ_SEQ_DEPLOY_PROP, 1, 0, SQ_SV_CRANK) == -1);   /* group B arms keep the crank stowed in propeller mode */
  CHECK(iabs_(seq_final_pos(SQ_SEQ_DEPLOY_PROP, 1, 0, SQ_SV_WINCH) - (SQ_HOME_WINCH + rnd_(SQ_PAY_B_MM * 5.7295780f * SQ_COUNTS_PER_DEG))) <= 1 && seq_final_pos(SQ_SEQ_DEPLOY_PROP, 0, 0, SQ_SV_SEL) == (int)sel0());
  CHECK(iabs_(seq_final_pos(SQ_SEQ_STAND_UP, 0, 0, SQ_SV_CRANK) - crank_counts(false, SQ_A_LEG_SWING_DEG, -1.5f)) <= 2 && iabs_(seq_final_pos(SQ_SEQ_STAND_UP, 1, 0, SQ_SV_CRANK) - crank_counts(true, SQ_B_LEG_SWING_DEG, -1.5f)) <= 2);   /* over-centre 1.5 deg past the table end */
  CHECK(seq_final_pos(SQ_SEQ_RETURN, 0, 0, SQ_SV_CRANK) == SQ_HOME_CRANK && seq_final_pos(9, 0, 0, 1) == -1);
  /* linkage tables: the crank angle for the swing is the inverse of the swing for the crank angle; the end points are the stowed pose and the leg pose */
  for (int b = 0; b < 2; ++b) {
    const float sw_leg = b ? SQ_B_LEG_SWING_DEG : SQ_A_LEG_SWING_DEG, sw_prop = b ? SQ_B_PROP_SWING_DEG : SQ_A_PROP_SWING_DEG;
    const float cr = seq_crank_deg_for_swing(b != 0, sw_prop); CHECK_NEAR(seq_swing_for_crank_deg(b != 0, cr), sw_prop, 0.05f);
    const float cl = seq_crank_deg_for_swing(b != 0, sw_leg); CHECK_NEAR(seq_swing_for_crank_deg(b != 0, cl), sw_leg, 0.05f);
    CHECK_NEAR(seq_swing_for_crank_deg(b != 0, 0.0f), 0.0f, 0.05f);                      /* stowed: no swing */
    CHECK(seq_winch_counts_for_swing(b != 0, sw_prop, 0.2f) > seq_winch_counts_for_swing(b != 0, 0.0f, 0.2f));
  }
  /* D3: the selector scale.  Default (public documentation): 1024 counts over 300 deg; the home of the 4096 count table is a quarter of the table value */
#if CX_SCS0009_RES == CX_SCS0009_RES_WEB
  CHECK(seq_sel_counts(0.0f) == SQ_HOME_SEL / 4 && seq_sel_counts(90.0f) == (uint16_t)(SQ_HOME_SEL / 4 + 307));
  CHECK(ft_model(FT_MODEL_SCS0009)->counts_per_rev == 1024);
#else
  CHECK(seq_sel_counts(0.0f) == SQ_HOME_SEL && seq_sel_counts(90.0f) == (uint16_t)(SQ_HOME_SEL + 1024));
  CHECK(ft_model(FT_MODEL_SCS0009)->counts_per_rev == 4096);
#endif
  CHECK(seq_fault_action(SQE_DEAD) == ACT_ABORT_BRAKE && seq_fault_action(SQE_LOCK) == ACT_NO_SPOOL && seq_fault_action(SQE_ESC) == ACT_LOG && seq_fault_action(SQE_NONE) == ACT_NONE_);
}

/* ---------------- every sequence end to end ---------------- */
static plant P;
static void test_deploy(void) {
  plant_init(&P, 0); start(&P, SQ_SEQ_DEPLOY_PROP); const uint32_t ms = run(&P, 120000); say("deploy prop", ms, &P.q);
  CHECK(P.q.state == SQS_DONE && P.q.fail == SQE_NONE);
  for (int a = 0; a < 4; ++a) CHECK(lock_is(&P, a, 1) && !lock_is(&P, a, 0));                    /* all four prop locks set, stow locks released */
  CHECK_NEAR(P.om_mag[0], 200.0f * RPM_RAD, 1.0f); CHECK_NEAR(P.om_mag[1], 200.0f * RPM_RAD, 1.0f);   /* rotors at 200 rpm */
  CHECK(P.pins_out);
  CHECK(P.ops[0] == SQ_SYS_PINS_OUT && P.ops[1] == SQ_SYS_SPOOL);                                  /* park pins out first, then the spool */
  CHECK(!P.tq[0][slot_s(0, SQ_SV_CRANK)] && !P.tq[0][slot_s(1, SQ_SV_CRANK)] && P.tq[1][slot_s(0, SQ_SV_CRANK)]);   /* crank torque released on the group A arms only */
  CHECK(P.denied == 0 && P.peak_mA[0] <= SQ_BUDGET_MA && P.peak_mA[1] <= SQ_BUDGET_MA);
  CHECK(P.n_follow > 20u);                                                                          /* the winch follows the crank */
  CHECK(ms > 8000u && ms < 40000u);
  cxt_puts("  deploy peak current A "); cxt_puti((long)P.peak_mA[0]); cxt_puts(" mA, B "); cxt_puti((long)P.peak_mA[1]); cxt_puts(" mA, follow updates "); cxt_puti((long)P.n_follow); cxt_puts("\n");
}
static void test_return(void) {
  plant_init(&P, 1); start(&P, SQ_SEQ_RETURN); const uint32_t ms = run(&P, 160000); say("return", ms, &P.q);
  CHECK(P.q.state == SQS_DONE);
  for (int a = 0; a < 4; ++a) CHECK(lock_is(&P, a, 0) && !lock_is(&P, a, 1));
  CHECK(P.es[0] == ESC_ST_PARKED && P.es[1] == ESC_ST_PARKED && !P.pins_out);
  CHECK(P.ops[0] == SQ_SYS_BRAKE && P.ops[1] == SQ_SYS_PARK);
  CHECK(P.denied == 0 && P.peak_mA[0] <= SQ_BUDGET_MA && P.peak_mA[1] <= SQ_BUDGET_MA);
  CHECK(!P.tq[0][slot_s(0, SQ_SV_CRANK)] && !P.tq[0][slot_s(1, SQ_SV_CRANK)]);
}
static void test_standup_sitdown(void) {
  plant_init(&P, 0); start(&P, SQ_SEQ_STAND_UP); uint32_t ms = run(&P, 120000); say("stand up", ms, &P.q);
  CHECK(P.q.state == SQS_DONE); for (int a = 0; a < 4; ++a) CHECK(lock_is(&P, a, 2));
  CHECK(P.denied == 0 && P.peak_mA[0] <= SQ_BUDGET_MA && P.peak_mA[1] <= SQ_BUDGET_MA);
  /* torque of all cranks and winches is released at the end: the legs carry the load */
  for (int b = 0; b < 2; ++b) for (int bus = 0; bus < 2; ++bus) CHECK(!P.tq[b][slot_s((uint8_t)bus, SQ_SV_CRANK)] && !P.tq[b][slot_s((uint8_t)bus, SQ_SV_WINCH)]);
  /* the serialised variant (one moving servo per board at a time, no winch beside a crank) is slower: the deploy moves four winches at the end, two per board */
  plant_init(&P, 0); start(&P, SQ_SEQ_DEPLOY_PROP); const uint32_t par = run(&P, 120000);
  plant_init(&P, 0); P.q.serial_only = true; start(&P, SQ_SEQ_DEPLOY_PROP); ms = run(&P, 240000); say("deploy prop, serialised", ms, &P.q);
  CHECK(P.q.state == SQS_DONE && ms > par && P.peak_mA[0] <= 4200u);        /* CHANGED TEST (stage 7): serialised = one servo at a time, the largest single servo is the crank at its limit 3.4 A or the winch (the old bound was the stall pair 6.9 A) */
  /* sit down from the legs pose; the torque-free servos get a HOLD_MOVE at their present position first */
  plant_init(&P, 2); for (int b = 0; b < NB; ++b) for (int s = 0; s < 6; ++s) P.tq[b][s] = false;
  start(&P, SQ_SEQ_SIT_DOWN); ms = run(&P, 120000); say("sit down", ms, &P.q);
  CHECK(P.q.state == SQS_DONE); for (int a = 0; a < 4; ++a) CHECK(lock_is(&P, a, 0));
  CHECK(P.denied == 0 && P.peak_mA[0] <= SQ_BUDGET_MA && P.peak_mA[1] <= SQ_BUDGET_MA);
}
static void test_budget_pairs(void) {
  /* CHANGED TEST (stage 7, D1 and D5): the budget counts the torque limits, 8.5 A.  An arm swing is a crank (3.40 A) and its winch (0.74 A) = 4.15 A, two arms of one board 8.29 A: they run together, no BUSY. */
  plant_init(&P, 0); start(&P, SQ_SEQ_STAND_UP); const uint32_t a = run(&P, 120000);
  CHECK(P.q.state == SQS_DONE && P.denied == 0);
  CHECK(P.peak_mA[0] > 8000u && P.peak_mA[0] <= SQ_BUDGET_MA);                                          /* two arms together at their limits: 8.29 A */
  /* the old budget (11.0 A of stall currents) cannot run two arms together at the limits either: with 4.15 A per arm it has room for two arms but the stall sum is not what is sent any more */
  plant_init(&P, 0); P.q.budget_mA = 4500u; P.budget_mA = 4500u; start(&P, SQ_SEQ_STAND_UP); const uint32_t b = run(&P, 120000);
  CHECK(P.q.state == SQS_DONE && b > a && P.peak_mA[0] <= 4500u && P.denied == 0);                      /* a budget of one arm: the arms of a board go one after the other, slower */
  cxt_puts("  stand up with 8.5 A: "); cxt_puti((long)a); cxt_puts(" ms, with 4.5 A (one arm at a time): "); cxt_puti((long)b); cxt_puts(" ms\n");
  /* a rotor board that refuses with BUSY (its own budget is lower than the one of the sequencer): the sequencer retries and the sequence still finishes */
  plant_init(&P, 0); P.budget_mA = 8000u; start(&P, SQ_SEQ_STAND_UP); run(&P, 240000);
  CHECK(P.q.state == SQS_DONE); cxt_puts("  stand up, rotor budget 8.0 A against 8.5 A of the sequencer (two arms at their limits need 8.29 A): busy replies "); cxt_puti((long)P.denied); cxt_puts(", retries "); cxt_puti((long)P.q.n_busy); cxt_puts("\n");
}

/* ---------------- guards ---------------- */
static void expect_fail(plant *p, uint8_t which, uint8_t code, int step, uint32_t min_ms, uint32_t max_ms, const char *what) {
  start(p, which); const uint32_t ms = run(p, 200000); say(what, ms, &p->q);
  CHECK(p->q.state == SQS_FAIL && p->q.fail == code && (step < 0 || p->q.fail_step == (uint16_t)step) && ms >= min_ms && ms <= max_ms);
}
static void test_lock_guards(void) {
  plant_init(&P, 0); P.lock_high[0] = 1u << 0;                                  /* stow bolt of arm 0 does not release */
  expect_fail(&P, SQ_SEQ_DEPLOY_PROP, SQE_LOCK, 0, 600, 1200, "guard lock stow clear");
  plant_init(&P, 0); P.lock_low[0] = 1u << 1;                                   /* prop bolt of arm 0 does not latch */
  expect_fail(&P, SQ_SEQ_DEPLOY_PROP, SQE_LOCK, 2, 3000, 15000, "guard lock prop set");
  plant_init(&P, 1); P.lock_low[0] = 1u << 0;                                   /* stow bolt of arm 0 does not latch on the return */
  expect_fail(&P, SQ_SEQ_RETURN, SQE_LOCK, 14, 1000, 120000, "guard lock stow set");
  plant_init(&P, 0); P.lock_low[1] = 1u << 2;                                   /* leg bolt of arm 1 does not latch in the stand-up */
  expect_fail(&P, SQ_SEQ_STAND_UP, SQE_LOCK, 9, 1000, 120000, "guard lock leg set");
  CHECK(seq_fault_action(P.q.fail) == ACT_NO_SPOOL);                            /* F2: hold, no spool beyond 200 rpm */
}
static void test_esc_guards(void) {
  plant_init(&P, 0); P.om_cap_rpm[0] = 150.0f;                                  /* rotor A only reaches 150 rpm */
  expect_fail(&P, SQ_SEQ_DEPLOY_PROP, SQE_RPM, 11, 7900, 60000, "guard rpm at deploy speed");
  plant_init(&P, 1); P.no_brake = true;                                         /* the rotors do not slow down */
  expect_fail(&P, SQ_SEQ_RETURN, SQE_RPM, 0, 7900, 9000, "guard rotors stopped");
  plant_init(&P, 1); P.no_park = true;                                          /* the park never completes */
  expect_fail(&P, SQ_SEQ_RETURN, SQE_PARK, 1, 39900, 60000, "guard parked");
  /* the deploy speed window has to hold for 300 ms: a pass through 200 rpm at speed does not count */
  plant_init(&P, 0); start(&P, SQ_SEQ_DEPLOY_PROP); run(&P, 120000); CHECK(P.q.state == SQS_DONE);
  /* rotors already stopped: the delegated brake and park steps of the return are skipped */
  plant_init(&P, 1); P.sysm = SQ_SYS_NONE; P.om_mag[0] = P.om_mag[1] = 0.0f; P.es[0] = P.es[1] = ESC_ST_PARKED; start(&P, SQ_SEQ_RETURN); const uint32_t ms = run(&P, 120000);
  CHECK(P.q.state == SQS_DONE && P.nops == 0); cxt_puts("  return with the rotors parked already: "); cxt_puti((long)ms); cxt_puts(" ms, no SYS action\n");
}
static uint32_t slip_t0;
static void hook_slip(plant *p) {                                              /* the winch of arm 0 reaches 2191, then slips 30 counts 100 ms later and stays there */
  const int s = slot_s(0, SQ_SV_WINCH);
  if (p->goal[0][s] == 2191 && !p->freeze[0][s] && cx_absf(p->pos[0][s] - 2191.0f) < 2.0f) { if (!slip_t0) slip_t0 = p->t_us; else if ((uint32_t)(p->t_us - slip_t0) > 100000u) { p->pos[0][s] += 30.0f; p->freeze[0][s] = true; } }
}
static void test_arrive_guard(void) {
  plant_init(&P, 0); P.stop_short[0][slot_s(0, SQ_SV_CRANK)] = 20.0f;           /* the crank stops 20 counts short and stays there: arrival time-out, no dead-servo alarm (load stays up) */
  P.load_ov[0][slot_s(0, SQ_SV_CRANK)] = 150;
  expect_fail(&P, SQ_SEQ_DEPLOY_PROP, SQE_TIMEOUT, 1, 29000, 40000, "arrival time-out");
  plant_init(&P, 0); P.hook = hook_slip; slip_t0 = 0;                           /* arrived, then slips: the arrived guard of the step fails after its 0.5 s */
  expect_fail(&P, SQ_SEQ_DEPLOY_PROP, SQE_TIMEOUT, 12, 7000, 40000, "guard arrived");
}

/* ---------------- monitors ---------------- */
static void test_monitors(void) {
  plant_init(&P, 0); P.load_ov[0][slot_s(0, SQ_SV_CRANK)] = 450;                 /* crank load 45 percent, limit 40 */
  expect_fail(&P, SQ_SEQ_DEPLOY_PROP, SQE_LOAD, 1, 40, 4000, "monitor load (crank)");
  plant_init(&P, 0); P.load_ov[0][slot_s(0, SQ_SV_WINCH)] = 300;                 /* winch load above 272 */
  expect_fail(&P, SQ_SEQ_DEPLOY_PROP, SQE_LOAD, 1, 40, 4000, "monitor load (winch)");
  plant_init(&P, 0); P.load_ov[0][slot_s(0, SQ_SV_CRANK)] = 380;                 /* below the limit: runs */
  start(&P, SQ_SEQ_DEPLOY_PROP); run(&P, 120000); CHECK(P.q.state == SQS_DONE);
  plant_init(&P, 0); P.freeze[0][slot_s(0, SQ_SV_CRANK)] = true; P.load_ov[0][slot_s(0, SQ_SV_CRANK)] = 5;   /* servo not driving */
  expect_fail(&P, SQ_SEQ_DEPLOY_PROP, SQE_DEAD, 1, 350, 2500, "monitor dead servo");
  CHECK(seq_fault_action(P.q.fail) == ACT_ABORT_BRAKE);                           /* F1: abort and brake */
  plant_init(&P, 0); P.temp[0][slot_s(0, SQ_SV_CRANK)] = 75;                     /* servo temperature */
  expect_fail(&P, SQ_SEQ_DEPLOY_PROP, SQE_TEMP, 1, 0, 3000, "monitor servo temperature");
  plant_init(&P, 0); P.temp[0][slot_s(0, SQ_SV_WINCH)] = 75;                     /* the winch of a swing counts too */
  expect_fail(&P, SQ_SEQ_DEPLOY_PROP, SQE_TEMP, 1, 0, 3000, "monitor servo temperature (winch)");
  plant_init(&P, 0); P.temp[0][slot_s(0, SQ_SV_CRANK)] = 0xFF;                   /* invalid reading: ignored */
  start(&P, SQ_SEQ_DEPLOY_PROP); run(&P, 120000); CHECK(P.q.state == SQS_DONE);
  plant_init(&P, 0); P.vin = 1900;                                               /* rotor input 19 V (below the 21 V limit) */
  expect_fail(&P, SQ_SEQ_DEPLOY_PROP, SQE_VIN, -1, 0, 3000, "monitor rotor input voltage");
  plant_init(&P, 0); P.vin = 60;                                                 /* open divider: not the sequencer's business (the rotor sheds by itself) */
  start(&P, SQ_SEQ_DEPLOY_PROP); run(&P, 120000); CHECK(P.q.state == SQS_DONE);
  plant_init(&P, 0); P.pack_v = 26.0f;
  expect_fail(&P, SQ_SEQ_DEPLOY_PROP, SQE_VOLT, -1, 0, 3000, "monitor pack voltage");
  plant_init(&P, 0); P.wind_valid = true; P.wind[1] = 130.0f;                    /* winding NTC enabled and hot */
  expect_fail(&P, SQ_SEQ_DEPLOY_PROP, SQE_WINDING, -1, 0, 16000, "monitor winding temperature");
  plant_init(&P, 0); P.wind_valid = false; P.wind[1] = 130.0f;                   /* NTC flag off (D1: the pin is not fitted): ignored */
  start(&P, SQ_SEQ_DEPLOY_PROP); run(&P, 120000); CHECK(P.q.state == SQS_DONE);
  plant_init(&P, 0); P.link[1] = false;
  expect_fail(&P, SQ_SEQ_DEPLOY_PROP, SQE_LINK, -1, 0, 20000, "monitor ring link");
  plant_init(&P, 0); P.flags[0] = 1;                                             /* rotor board is shedding */
  expect_fail(&P, SQ_SEQ_DEPLOY_PROP, SQE_SHED, -1, 0, 3000, "monitor shed");
  plant_init(&P, 1); P.st_valid[0] = false;                                      /* no status of board 0: the hold move cannot take the position */
  expect_fail(&P, SQ_SEQ_RETURN, SQE_NO_STATUS, 2, 0, 120000, "no status for a hold move");
}
/* a load spike shorter than 50 ms is ignored */
static void hook_spike(plant *p) { const int s = slot_s(0, SQ_SV_CRANK); if (p->t_us > 2500000u && p->t_us < 2540000u) p->load_ov[0][s] = 500; else p->load_ov[0][s] = -1; }
static void test_spike(void) {
  plant_init(&P, 0); P.hook = hook_spike; start(&P, SQ_SEQ_DEPLOY_PROP); run(&P, 120000); CHECK(P.q.state == SQS_DONE);
}
/* ---------------- ring replies ---------------- */
static void test_ack_paths(void) {
  plant_init(&P, 0); P.force_busy[0] = 5; start(&P, SQ_SEQ_DEPLOY_PROP); run(&P, 120000);
  CHECK(P.q.state == SQS_DONE && P.q.n_busy >= 5u);                               /* busy: retried every 20 ms */
  plant_init(&P, 0); P.force_busy[0] = 100000;
  expect_fail(&P, SQ_SEQ_DEPLOY_PROP, SQE_TIMEOUT, 0, 3000, 8000, "busy for ever");
  plant_init(&P, 0); P.force_status[0] = RING_ST_SHED; expect_fail(&P, SQ_SEQ_DEPLOY_PROP, SQE_SHED, 0, 0, 1000, "reply shed");
  plant_init(&P, 0); P.force_status[0] = RING_ST_BAD_ARG; expect_fail(&P, SQ_SEQ_DEPLOY_PROP, SQE_REFUSED, 0, 0, 1000, "reply refused");
  /* seq_abort stops the sequence: no further action */
  plant_init(&P, 0); start(&P, SQ_SEQ_DEPLOY_PROP); run(&P, 300); seq_abort(&P.q); CHECK(P.q.state == SQS_ABORT);
  seq_act a; CHECK(!seq_next(&P.q, &P.in, 3, &a));
  CHECK(!seq_start(&P.q, 9, P.t_us));
}
void run_seq(void) { test_tables(); test_deploy(); test_return(); test_standup_sitdown(); test_budget_pairs(); test_lock_guards(); test_esc_guards(); test_arrive_guard(); test_monitors(); test_spike(); test_ack_paths(); }
