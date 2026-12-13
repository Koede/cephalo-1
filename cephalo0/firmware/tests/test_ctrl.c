#include <string.h>
#include "cx_test.h"
#include "cx/cx_ctrl.h"
#include "vectors_v3.h"

static float maxerr;
static bool near_f(float a, float b, float tol) { float e = a > b ? a - b : b - a; if (e > maxerr) maxerr = e; return e <= tol; }
static float fabs_(float x) { return x < 0 ? -x : x; }
static bool states_match(const ctrl_state *a, const ctrl_state *b, float tol, const char *name) {
  bool ok = true;
#define F(x) ok = near_f(a->x, b->x, tol) && ok
  for (int i = 0; i < 2; ++i) { F(th[i]); F(v[i]); F(b[i]); F(pos[i]); F(iv[i]); F(ith[i]); F(d_cmd[i]); }
  /* cal_g and cal_a are sums of 500 float32 numbers (up to 245 in magnitude: one ulp is 1.5e-5, the rounding accumulates to about 1e-3).  The derived b and th are
     checked at the full tolerance above; the sums themselves with a relative tolerance of 1e-5 + 1e-4 absolute. */
  for (int i = 0; i < 2; ++i) { const float m = fabs_(a->cal_a[i]); ok = near_f(a->cal_a[i], b->cal_a[i], tol + 1e-5f * m * 4.0f) && ok; }
  for (int i = 0; i < 3; ++i) { const float m = fabs_(a->cal_g[i]); ok = near_f(a->cal_g[i], b->cal_g[i], tol + 1e-5f * m * 4.0f) && ok; }
  F(z); F(vz); F(iz); F(psi); F(ir); F(gyro_bias_r); F(z_cmd); F(t_mode); F(sc); F(cut); F(sc_prev);
  for (int i = 0; i < 2; ++i) { F(om_prev[i]); F(trim[i]); }
#undef F
  ok = (a->mode == b->mode && a->near_flag == b->near_flag && a->v_init == b->v_init && a->cal_n == b->cal_n && a->sat_flag == b->sat_flag && a->cal_done == b->cal_done) && ok;
  if (!ok) { cxt_puts("  state mismatch in "); cxt_puts(name); cxt_puts("\n"); }
  return ok;
}

/* ---- idealised horizontal plant for the CG-error and CG-trim tests: two decoupled axes, tilt dynamics I th'' = M g (d - e), v' = g th - kd v, 30 ms stage lag, 40 ms flow delay.
   This is NOT the MuJoCo plant: it keeps the mechanism (a CG error throws the position out) and nothing else.  Its numbers are compared with the plant's in the document. */
typedef struct { double th[2], w[2], v[2], x[2], dact[2]; float flowbuf[2][20]; int fb; } hplant;
static void hplant_run(const ctrl_params *p, ctrl_state *s, const double e[2], double T, float *xmax_out, float *tilt_max_deg) {
  hplant h; memset(&h, 0, sizeof h);
  const double M = 5.26, G = 9.81, I = 0.0507, tau = 0.03, dt = 0.002;
  ctrl_in in; memset(&in, 0, sizeof in); in.accel[2] = 9.81f; in.rng = 1.0f; in.rng_valid = true; in.flow_valid = true; in.cmd_z = 1.0f; ctrl_out o;
  double xm = 0.0, tm = 0.0; cxt_seed(7);
  for (int k = 0; k < (int)(T / dt); ++k) {
    const float n0 = ((float)(cxt_rand() & 0xFFFFu) / 32768.0f - 1.0f) * 0.007f, n1 = ((float)(cxt_rand() & 0xFFFFu) / 32768.0f - 1.0f) * 0.007f;   /* uniform +-0.007 rad/s: 0.004 rms */
    in.gyro[0] = (float)(-h.w[1]) + n0; in.gyro[1] = (float)h.w[0] + n1; in.gyro[2] = 0.0f;
    const int slot = h.fb % 20; in.flow[0] = h.flowbuf[0][slot]; in.flow[1] = h.flowbuf[1][slot]; h.flowbuf[0][slot] = (float)h.v[0]; h.flowbuf[1][slot] = (float)h.v[1]; h.fb++;
    ctrl_update(p, s, &in, &o);
    const double d[2] = { o.d_x, o.d_y };
    for (int i = 0; i < 2; ++i) {
      h.dact[i] += (d[i] - h.dact[i]) * dt / tau;
      h.w[i] += M * G * (h.dact[i] - e[i]) / I * dt; h.th[i] += h.w[i] * dt;
      h.v[i] += (G * h.th[i] - 0.109 * h.v[i]) * dt; h.x[i] += h.v[i] * dt;
    }
    const double r = __builtin_sqrt(h.x[0] * h.x[0] + h.x[1] * h.x[1]); if (r > xm) xm = r;
    const double t = __builtin_fmax(__builtin_fabs(h.th[0]), __builtin_fabs(h.th[1])) * 57.29578; if (t > tm) tm = t;
  }
  *xmax_out = (float)xm; *tilt_max_deg = (float)tm;
}
static void fly_state(ctrl_state *s) { ctrl_init(s); s->mode = CTRL_FLY; s->z = 1.0f; s->z_cmd = 1.0f; s->sc = 1.0f; s->v_init = 0; s->cal_done = 1; }

void run_ctrl(void) {
  const int n = (int)(sizeof CX_VEC_V3 / sizeof CX_VEC_V3[0]);
  CHECK(n == 41);
  ctrl_params pref; ctrl_params_ref(&pref); ctrl_params p = pref;
  float worst_om = 0, worst_cg = 0, worst_st = 0; maxerr = 0;
  for (int c = 0; c < n; ++c) {
    const cx_vec_case *v = &CX_VEC_V3[c];
    ctrl_state s = v->init; ctrl_out o; memset(&o, 0, sizeof o);
    ctrl_params pv = pref;                                              /* per-case override of a constant of the reference file (KGYRO, KGYRO_CMD, TRIM_RATE) */
    if (v->ovr_kgyro >= 0.0f) pv.kgyro = v->ovr_kgyro;
    if (v->ovr_trim_rate >= 0.0f) pv.trim_rate = v->ovr_trim_rate;
    if (v->ovr_kgyro_cmd >= 0) pv.kgyro_cmd = v->ovr_kgyro_cmd;
    if (v->has_pre) ctrl_calibrate(&s, v->pre_gyro, v->pre_acc, pv.g);
    for (int t = 0; t < v->ticks; ++t) ctrl_update(&pv, &s, &v->in, &o);
    float e;
    e = fabs_(o.om_a - v->om_a); if (e > worst_om) worst_om = e;
    e = fabs_(o.om_b - v->om_b); if (e > worst_om) worst_om = e;
    e = fabs_(o.d_x - v->cg_x); if (e > worst_cg) worst_cg = e;
    e = fabs_(o.d_y - v->cg_y); if (e > worst_cg) worst_cg = e;
    CHECK(near_f(o.om_a, v->om_a, v->tol_om) && near_f(o.om_b, v->om_b, v->tol_om));
    CHECK(near_f(o.d_x, v->cg_x, v->tol_cg) && near_f(o.d_y, v->cg_y, v->tol_cg));
    float ax, ay; ctrl_stage_angles(&pv, o.d_x, o.d_y, &ax, &ay);
    e = fabs_(ax - v->st_x); if (e > worst_st) worst_st = e; e = fabs_(ay - v->st_y); if (e > worst_st) worst_st = e;
    CHECK(near_f(ax, v->st_x, v->tol_st) && near_f(ay, v->st_y, v->tol_st));
    CHECK(states_match(&s, &v->expect, v->tol_state, v->name));
  }
  cxt_puts("  v3 vectors: 41 cases, worst speed error "); cxt_putf(worst_om); cxt_puts(" rad/s, worst CG error "); cxt_putf(worst_cg); cxt_puts(" m, worst stage angle error "); cxt_putf(worst_st);
  cxt_puts(" rad, worst state error "); cxt_putf(maxerr); cxt_puts("\n");
  /* stage-angle cases (the 7 of the file: includes the clamps at 0.7 of the arm and at the servo travel) */
  const int ns = (int)(sizeof CX_VEC_V3_STAGE / sizeof CX_VEC_V3_STAGE[0]); CHECK(ns == 7); float worst_sa = 0;
  for (int i = 0; i < ns; ++i) {
    float ax, ay; ctrl_stage_angles(&p, CX_VEC_V3_STAGE[i].cg_x, CX_VEC_V3_STAGE[i].cg_y, &ax, &ay);
    float e = fabs_(ax - CX_VEC_V3_STAGE[i].ax); if (e > worst_sa) worst_sa = e; e = fabs_(ay - CX_VEC_V3_STAGE[i].ay); if (e > worst_sa) worst_sa = e;
    CHECK(fabs_(ax - CX_VEC_V3_STAGE[i].ax) <= 2e-4f && fabs_(ay - CX_VEC_V3_STAGE[i].ay) <= 2e-4f);
  }
  cxt_puts("  7 stage-angle cases, worst error "); cxt_putf(worst_sa); cxt_puts(" rad (tolerance 2e-4)\n");
  /* parameter table against the constants of the reference file; the CG shift per slide comes from the body2 stage masses per axis, not from a typed constant */
  const float bodyx = 0.69519f / 5.26f, bodyy = 0.60569f / 5.26f;
  CHECK_NEAR(p.kcg_x, bodyx, 1e-6f); CHECK_NEAR(p.kcg_y, bodyy, 1e-6f);
  CHECK_NEAR(p.kcg_x, CX_VEC_V3_CONST.kcg_x, 1e-5f); CHECK_NEAR(p.kcg_y, CX_VEC_V3_CONST.kcg_y, 1e-5f);
  CHECK(p.m_total == CX_VEC_V3_CONST.m_total && p.cg_max == CX_VEC_V3_CONST.cg_max && p.om_a0 == CX_VEC_V3_CONST.om_a0 && p.om_b0 == CX_VEC_V3_CONST.om_b0 && p.om_max == CX_VEC_V3_CONST.om_max);
  CHECK(p.slide_arm == CX_VEC_V3_CONST.slide_arm && p.servo_max == CX_VEC_V3_CONST.servo_max && p.t_spool == CX_VEC_V3_CONST.t_spool && p.sc_spool == CX_VEC_V3_CONST.sc_spool && p.sc_start == CX_VEC_V3_CONST.sc_start);
  CHECK(p.lift_rate == CX_VEC_V3_CONST.lift_rate && p.lift_detect == CX_VEC_V3_CONST.lift_detect && p.z_ramp == CX_VEC_V3_CONST.z_ramp && p.az_max == CX_VEC_V3_CONST.az_max);
  CHECK(p.kth == CX_VEC_V3_CONST.kth && p.kq == CX_VEC_V3_CONST.kq && p.kith == CX_VEC_V3_CONST.kith && p.kiv == CX_VEC_V3_CONST.kiv && p.kpsi == CX_VEC_V3_CONST.kpsi && p.kr == CX_VEC_V3_CONST.kr && p.kir == CX_VEC_V3_CONST.kir);
  cxt_puts("  kcg x "); cxt_putf(p.kcg_x); cxt_puts(" y "); cxt_putf(p.kcg_y); cxt_puts(" from the slide masses 695.2 / 605.7 g over 5.26 kg (reference file: 0.13217 / 0.11515)\n");
  /* gain rows: both are built; the integral gains differ and nothing else */
  ctrl_params pr, pi, pm; ctrl_params_set(&pr, CTRL_GAINS_REF); ctrl_params_set(&pi, CTRL_GAINS_INTEG); ctrl_params_set(&pm, CTRL_GAINS_MID);
  CHECK(pr.kith == 0.25f && pr.kiv == 0.10f && pr.int_th_max == 0.06f && pi.kith == 0.50f && pi.kiv == 0.20f && pi.int_th_max == 0.23f && pi.kth == pr.kth && pi.kq == pr.kq && pi.kp_pos == pr.kp_pos);
  CHECK(pm.kith == 0.35f && pm.kiv == 0.14f && pm.int_th_max == 0.23f);
  CHECK(pi.kith == pref.kith && pi.kiv == pref.kiv && pi.int_th_max == pref.int_th_max);              /* the reference file of the v3 vectors is the delivered row */
  ctrl_params bad; ctrl_params_set(&bad, 99); CHECK(bad.kith == pm.kith);                            /* an unknown row falls back to the flight default (mid) */
  pr.kgyro = pi.kgyro = pm.kgyro = 0.0f;                                                              /* the idealised plant below has no gyroscopic coupling: the cross-feed would act as a disturbance there */
  { ctrl_state st; ctrl_init(&st); CHECK_NEAR(ctrl_tilt_cos(&st), 1.0f, 1e-6f); st.th[0] = 0.0873f; st.th[1] = 0.0873f; CHECK_NEAR(ctrl_tilt_cos(&st), 0.9924f, 2e-4f);   /* 5 deg on both axes: cos of the combined tilt 7.07 deg = 0.99239 */
    st.th[0] = 0.5f; st.th[1] = 0.5f; CHECK(ctrl_tilt_cos(&st) >= 0.5f); }
  /* climb limit: a large height error must not command more than az_max */
  ctrl_state s; ctrl_init(&s); s.mode = CTRL_FLY; s.z = 0.2f; s.z_cmd = 1.4f; s.sc = 1.0f; s.v_init = 0; s.cal_done = 1;
  ctrl_in in; memset(&in, 0, sizeof in); in.accel[2] = 9.81f; in.rng = 0.2f; in.rng_valid = true; in.cmd_z = 1.5f; in.flow_valid = true;
  ctrl_out o; float max_a = 0;
  for (int t = 0; t < 2000; ++t) { ctrl_update(&p, &s, &in, &o); if (o.diag[6] > max_a) max_a = o.diag[6]; }
  CHECK(max_a <= p.az_max + 1e-4f); CHECK_NEAR(max_a, p.az_max, 1e-3f);
  /* NaN-free bound on a huge input */
  ctrl_init(&s); s.mode = CTRL_FLY; s.near_flag = 0; s.v_init = 0; s.cal_done = 1; in.gyro[0] = 1e6f;
  for (int t = 0; t < 100; ++t) ctrl_update(&p, &s, &in, &o);
  CHECK(o.om_a >= 0 && o.om_a <= p.om_max && o.om_b >= 0 && o.om_b <= p.om_max && o.d_x <= p.cg_max && o.d_x >= -p.cg_max);
  /* heading error wraps: psi 6.0 rad against a command of 0 turns the short way (+0.28 rad), not -6 rad */
  ctrl_init(&s); s.mode = CTRL_FLY; s.v_init = 0; s.cal_done = 1; s.psi = 6.0f; memset(&in, 0, sizeof in); in.accel[2] = 9.81f; in.rng = 1.0f; in.rng_valid = true; in.cmd_z = 1.0f; s.z = 1.0f; s.z_cmd = 1.0f;
  ctrl_update(&p, &s, &in, &o); CHECK(o.diag[7] > 0.0f);                                              /* n_z positive: turn toward +psi through 2 pi */
  s.psi = -4.0f; in.cmd_psi = 0.5f; ctrl_init(&s); s.mode = CTRL_FLY; s.v_init = 0; s.cal_done = 1; s.psi = -4.0f; ctrl_update(&p, &s, &in, &o); CHECK(o.diag[7] < 0.0f);   /* error 4.5 rad wraps to -1.78 */
  /* stage 7 (D7): the body yaws while the rotors spin up (S4 finding, up to 0.9 rad/s).  The heading reference is the heading at the END of the spool: psi is zero at the first LIFT tick, so the yaw loop
     does not turn the body back by the angle it drifted through the spool-up (a 170 deg turn at hover start destabilised the horizontal loop in the co-simulation) */
  ctrl_init(&s); s.cal_done = 1; memset(&in, 0, sizeof in); in.accel[2] = 9.81f; in.gyro[2] = 0.3f; in.rng = 0.05f; in.rng_valid = false; float psi_end_spool = 0.0f, psi_first_lift = 9.0f, nz_first = 9.0f; bool seen_lift = false;
  for (int t = 0; t < 4500 && !seen_lift; ++t) { ctrl_update(&p, &s, &in, &o); if (s.mode == CTRL_SPOOL) psi_end_spool = s.psi; else { seen_lift = true; psi_first_lift = s.psi; nz_first = o.diag[7]; } }
  CHECK(seen_lift && psi_end_spool > 1.0f && fabs_(psi_first_lift) < 0.01f);                            /* 0.3 rad/s for 4+ s: psi was above 1 rad, zero at the first LIFT tick */
  CHECK(fabs_(nz_first) < 0.2f);
  /* stage 7 (D7): the in-line 1 s average in the spool is a bias only if it is plausible (|b| <= 0.05 rad/s).  The hover run measured 0.49 rad/s of yaw during the average: used as the bias, the yaw loop held
     r - bias = 0 and the body spun at 0.49 rad/s for good.  Above the limit the bias stays 0; a real offset of 0.01 rad/s is kept. */
  ctrl_init(&s); memset(&in, 0, sizeof in); in.accel[2] = 9.81f; in.gyro[0] = 0.2f; in.gyro[1] = -0.1f; in.gyro[2] = 0.49f;
  for (int t = 0; t < 520; ++t) ctrl_update(&p, &s, &in, &o);
  CHECK(s.cal_n > 400 && fabs_(s.gyro_bias_r) == 0.0f && fabs_(s.b[0]) == 0.0f && fabs_(s.b[1]) == 0.0f);
  ctrl_init(&s); memset(&in, 0, sizeof in); in.accel[2] = 9.81f; in.gyro[0] = 0.006f; in.gyro[1] = -0.008f; in.gyro[2] = 0.012f;
  for (int t = 0; t < 520; ++t) ctrl_update(&p, &s, &in, &o);
  CHECK_NEAR(s.gyro_bias_r, 0.012f, 1e-4f); CHECK_NEAR(s.b[0], -0.008f, 1e-4f); CHECK_NEAR(s.b[1], -0.006f, 1e-4f);
  /* spool ramp: starts at SC_START = 0.12 (200 rpm), holds it for the 1 s calibration, then rises linearly to 0.88 over T_SPOOL = 7 s.  Expected values from the spec formula. */
  ctrl_init(&s); s.cal_done = 1; memset(&in, 0, sizeof in); in.accel[2] = 9.81f; float sc0 = 0, sc_4s = 0, sc_end = 0; int lift_tick = -1;
  for (int t = 0; t < 4100; ++t) { ctrl_update(&p, &s, &in, &o); if (t == 0) sc0 = o.om_a / p.om_a0; if (t == 2000) sc_4s = o.om_a / p.om_a0; if (t == 3998) sc_end = o.om_a / p.om_a0; if (lift_tick < 0 && s.mode == CTRL_LIFT) lift_tick = t; }
  CHECK_NEAR(sc0, 0.12f, 0.001f); CHECK_NEAR(sc_4s, 0.12f + 0.76f * 3.0f / 7.0f, 0.002f); CHECK_NEAR(sc_end, 0.88f, 0.002f);
  CHECK(lift_tick >= 3990 && lift_tick <= 4000);                                                        /* SPOOL -> LIFT at 1 s + 7 s = 8 s from power-on */
  /* CG error and CG trim on the idealised horizontal plant, 2 mm (x 1.6, y -1.2) */
  const double e2[2] = { 0.0016, -0.0012 }; const double e0[2] = { 0.0, 0.0 };
  float x_ref, t_ref, x_int, t_int, x_clean, t_clean, x_tr1, t_tr1, x_tr2, t_tr2, x_h, t_h;
  ctrl_state sa; fly_state(&sa); hplant_run(&pr, &sa, e0, 14.0, &x_clean, &t_clean);
  fly_state(&sa); hplant_run(&pr, &sa, e2, 14.0, &x_ref, &t_ref);
  ctrl_state sb; fly_state(&sb); hplant_run(&pi, &sb, e2, 14.0, &x_int, &t_int);
  CHECK(x_clean < 0.05f);                                                                               /* no CG error: holds */
  CHECK(x_ref > 1.5f);                                                                                  /* the failure the physics campaign found (2.2 m in the plant): reproduced in size */
  CHECK(x_int < x_ref * 0.8f);                                                                          /* the integral row helps on this plant too (row v3 here, with its clamp 0.23) */
  /* trim learning: flight 1 learns for 60 s, flight 2 starts with the stored trim */
  ctrl_params pt = pr; pt.trim_rate = 0.05f; fly_state(&sa); hplant_run(&pt, &sa, e2, 60.0, &x_tr1, &t_tr1);
  CHECK(fabs_(sa.trim[0] - 0.0016f) < 0.0004f && fabs_(sa.trim[1] + 0.0012f) < 0.0004f);              /* learned within 0.4 mm of the true CG error */
  const float tx = sa.trim[0], ty = sa.trim[1];
  fly_state(&sb); ctrl_set_trim(&sb, tx, ty); hplant_run(&pr, &sb, e2, 14.0, &x_tr2, &t_tr2);          /* second flight, trim stored (trim_rate 0: just applied) */
  CHECK(x_tr2 < 0.3f && x_tr2 < x_ref * 0.2f);
  fly_state(&sb); ctrl_set_trim(&sb, 0.5f * tx, 0.5f * ty); hplant_run(&pr, &sb, e2, 14.0, &x_h, &t_h); CHECK(x_h < x_ref);   /* half the trim: half the excursion, never worse */
  /* a trim on a vehicle with no CG error (wrong stored value 1 mm) is a CG error of its own: the estimator limit keeps it inside trim_max */
  CHECK(pt.trim_max <= 0.003f);
  cxt_puts("  hover hold, no CG error: max excursion "); cxt_putf(x_clean); cxt_puts(" m.  2 mm CG error: ref gains "); cxt_putf(x_ref); cxt_puts(" m (tilt "); cxt_putf(t_ref); cxt_puts(" deg), integ gains ");
  cxt_putf(x_int); cxt_puts(" m, trim learned ("); cxt_putf(tx * 1000.0f); cxt_puts(", "); cxt_putf(ty * 1000.0f); cxt_puts(" mm) then second flight "); cxt_putf(x_tr2); cxt_puts(" m [sim, idealised plant]\n");
}
