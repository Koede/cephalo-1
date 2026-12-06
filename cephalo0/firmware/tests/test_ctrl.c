#include <string.h>
#include "cx_test.h"
#include "cx/cx_ctrl.h"
#include "vectors_v1.h"

static float maxerr;
static bool near_f(float a, float b, float tol) { float e = a > b ? a - b : b - a; if (e > maxerr) maxerr = e; return e <= tol; }
static bool states_match(const ctrl_state *a, const ctrl_state *b, float tol, const char *name) {
  bool ok = true;
#define F(x) ok = near_f(a->x, b->x, tol) && ok
  for (int i = 0; i < 2; ++i) { F(th[i]); F(v[i]); F(b[i]); F(pos[i]); F(iv[i]); F(ith[i]); F(d_cmd[i]); }
  /* cal_g and cal_a are sums of 500 float32 numbers (up to 245 in magnitude: one ulp is 1.5e-5, the rounding accumulates to about 1e-3).  The derived b and th are
     checked at the full tolerance above; the sums themselves with a relative tolerance of 1e-5 + 1e-4 absolute. */
  for (int i = 0; i < 2; ++i) { const float m = a->cal_a[i] < 0 ? -a->cal_a[i] : a->cal_a[i]; ok = near_f(a->cal_a[i], b->cal_a[i], tol + 1e-5f * m * 4.0f) && ok; }
  for (int i = 0; i < 3; ++i) { const float m = a->cal_g[i] < 0 ? -a->cal_g[i] : a->cal_g[i]; ok = near_f(a->cal_g[i], b->cal_g[i], tol + 1e-5f * m * 4.0f) && ok; }
  F(z); F(vz); F(iz); F(psi); F(ir); F(gyro_bias_r); F(z_cmd); F(t_mode); F(sc); F(cut);
#undef F
  ok = (a->mode == b->mode && a->near_flag == b->near_flag && a->v_init == b->v_init && a->cal_n == b->cal_n && a->sat_flag == b->sat_flag) && ok;
  if (!ok) { cxt_puts("  state mismatch in "); cxt_puts(name); cxt_puts("\n"); }
  return ok;
}
void run_ctrl(void) {
  ctrl_params p; ctrl_params_v1(&p);
  const int n = (int)(sizeof CX_VEC_V1 / sizeof CX_VEC_V1[0]);
  CHECK(n == 23);
  float worst_om = 0, worst_sl = 0;
  for (int c = 0; c < n; ++c) {
    const cx_vec_case *v = &CX_VEC_V1[c];
    ctrl_state s = v->init; ctrl_out o; memset(&o, 0, sizeof o);
    for (int t = 0; t < v->ticks; ++t) ctrl_update(&p, &s, &v->in, &o);
    float e;
    e = o.om_a - v->om_a; if (e < 0) e = -e; if (e > worst_om) worst_om = e;
    e = o.om_b - v->om_b; if (e < 0) e = -e; if (e > worst_om) worst_om = e;
    e = o.d_x - v->dx; if (e < 0) e = -e; if (e > worst_sl) worst_sl = e;
    e = o.d_y - v->dy; if (e < 0) e = -e; if (e > worst_sl) worst_sl = e;
    CHECK(near_f(o.om_a, v->om_a, v->tol_om) && near_f(o.om_b, v->om_b, v->tol_om));
    CHECK(near_f(o.d_x, v->dx, v->tol_sl) && near_f(o.d_y, v->dy, v->tol_sl));
    CHECK(states_match(&s, &v->expect, v->tol_state, v->name));
  }
  cxt_puts("  v1 vectors: 23 cases, worst speed error "); cxt_putf(worst_om); cxt_puts(" rad/s, worst slider error "); cxt_putf(worst_sl); cxt_puts(" m, worst state error "); cxt_putf(maxerr); cxt_puts("\n");
  /* the flight parameter set differs only in hover speeds and az_max */
  ctrl_params f; ctrl_params_flight(&f);
  CHECK(f.az_max == 1.8f && f.om_a0 > p.om_a0 && f.om_b0 > p.om_b0);
  /* climb limit: a large height error must not command more than az_max = 1.8 m/s^2 (collective scale sqrt(1 + 1.8/9.81)) */
  ctrl_state s; ctrl_init(&s); s.mode = CTRL_FLY; s.z = 0.2f; s.z_cmd = 1.4f; s.sc = 1.0f; s.v_init = 0;
  ctrl_in in; memset(&in, 0, sizeof in); in.accel[2] = 9.81f; in.rng = 0.2f; in.rng_valid = true; in.cmd_z = 1.5f; in.flow_valid = true;
  ctrl_out o; float max_a = 0;
  for (int t = 0; t < 2000; ++t) { ctrl_update(&f, &s, &in, &o); if (o.diag[6] > max_a) max_a = o.diag[6]; }
  CHECK(max_a <= 1.8f + 1e-4f); CHECK_NEAR(max_a, 1.8f, 1e-3f);
  /* NaN input must not poison the state silently: the flight layer rejects it before this call (see test_flight), here the clamp bounds it */
  ctrl_init(&s); s.mode = CTRL_FLY; s.near_flag = 0; s.v_init = 0; in.gyro[0] = 1e6f;
  for (int t = 0; t < 100; ++t) ctrl_update(&f, &s, &in, &o);
  CHECK(o.om_a >= 0 && o.om_a <= f.om_max && o.om_b >= 0 && o.om_b <= f.om_max && o.d_x <= f.d_max && o.d_x >= -f.d_max);
}
