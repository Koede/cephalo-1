// Host tests of the C++ kernels (native g++, float): controller test vectors, FOC closed loop on a PMSM model, gyro chain and attitude filters.
// Output: lines "PASS name detail" or "FAIL name detail"; exit code 1 on any FAIL.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include "controller.hpp"
#include "foc.hpp"
#include "imu_filter.hpp"

using namespace cephalo;
static int g_fail = 0;
static void report(bool ok, const std::string& name, const std::string& detail) {
  std::printf("%s %s %s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.c_str());
  if (!ok) g_fail++;
}

static int test_vectors(const char* path) {
  std::ifstream f(path);
  if (!f) { report(false, "vectors", "cannot open vectors.txt (run make_vectors_txt.py)"); return 0; }
  std::string line, name;
  int ncases = 0;
  int ticks = 0; double dt = 0.002; double tol[3] = {0.02, 2e-5, 1e-4};
  std::vector<double> init, in, exp_, expst; std::vector<int> initi;
  auto readv = [](const std::string& l, size_t skip) { std::istringstream ss(l); std::string k; ss >> k; std::vector<double> v; double x; while (ss >> x) v.push_back(x); (void)skip; return v; };
  while (std::getline(f, line)) {
    if (line.rfind("case ", 0) == 0) name = line.substr(5);
    else if (line.rfind("ticks ", 0) == 0) { std::istringstream ss(line); std::string a, b; ss >> a >> ticks >> b >> dt; }
    else if (line.rfind("tol ", 0) == 0) { auto v = readv(line, 1); tol[0] = v[0]; tol[1] = v[1]; tol[2] = v[2]; }
    else if (line.rfind("initi ", 0) == 0) { auto v = readv(line, 1); initi.assign(v.begin(), v.end()); }
    else if (line.rfind("init ", 0) == 0) init = readv(line, 1);
    else if (line.rfind("in ", 0) == 0) in = readv(line, 1);
    else if (line.rfind("exp ", 0) == 0) exp_ = readv(line, 1);
    else if (line.rfind("expstate ", 0) == 0) {
      expst = readv(line, 1);
      // run the case
      CtrlState s; ctrl_init(s);
      size_t k = 0;
      for (int i = 0; i < 2; ++i) s.th[i] = (float)init[k++];
      for (int i = 0; i < 2; ++i) s.v[i] = (float)init[k++];
      for (int i = 0; i < 2; ++i) s.b[i] = (float)init[k++];
      for (int i = 0; i < 2; ++i) s.pos[i] = (float)init[k++];
      for (int i = 0; i < 2; ++i) s.iv[i] = (float)init[k++];
      for (int i = 0; i < 2; ++i) s.ith[i] = (float)init[k++];
      for (int i = 0; i < 2; ++i) s.d_cmd[i] = (float)init[k++];
      s.z = (float)init[k++]; s.vz = (float)init[k++]; s.iz = (float)init[k++]; s.psi = (float)init[k++]; s.ir = (float)init[k++]; s.gyro_bias_r = (float)init[k++];
      s.flow[0] = (float)init[k++]; s.flow[1] = (float)init[k++]; s.rng = (float)init[k++]; s.t = (float)init[k++]; s.spool = (float)init[k++]; s.z_cmd = (float)init[k++];
      s.t_mode = (float)init[k++]; s.sc = (float)init[k++]; s.cut = (float)init[k++];
      for (int i = 0; i < 3; ++i) s.cal_g[i] = (float)init[k++];
      for (int i = 0; i < 2; ++i) s.cal_a[i] = (float)init[k++];
      s.mode_ticks = (int)std::lround(s.t_mode / dt);
      s.mode = initi[0]; s.sat_flag = initi[1]; s.near_flag = initi[2]; s.v_init = initi[3]; s.cal_n = initi[4];
      CtrlIn ci; k = 0;
      for (int i = 0; i < 3; ++i) ci.gyro[i] = (float)in[k++];
      for (int i = 0; i < 2; ++i) ci.flow[i] = (float)in[k++];
      ci.rng = (float)in[k++];
      for (int i = 0; i < 3; ++i) ci.accel[i] = (float)in[k++];
      for (int i = 0; i < 2; ++i) ci.cmd_pos[i] = (float)in[k++];
      ci.cmd_z = (float)in[k++]; ci.cmd_psi = (float)in[k++];
      ci.flow_valid = in[k++] != 0; ci.rng_valid = in[k++] != 0; ci.cmd_land = in[k++] != 0;
      CtrlOut co{};
      for (int t = 0; t < ticks; ++t) ctrl_update(s, ci, co, (float)dt);
      double eo = std::max(std::fabs(co.omega_A - exp_[0]), std::fabs(co.omega_B - exp_[1]));
      double es = std::max(std::fabs(co.slider_x - exp_[2]), std::fabs(co.slider_y - exp_[3]));
      double ed = 0;
      for (int i = 0; i < 6; ++i) ed = std::max(ed, std::fabs((double)co.diag[i] - exp_[4 + i]));
      ed = std::max(ed, std::fabs((double)co.diag[6] - exp_[10])); ed = std::max(ed, std::fabs((double)co.diag[7] - exp_[11]));
      // state
      const double st[] = {s.th[0], s.th[1], s.v[0], s.v[1], s.b[0], s.b[1], s.pos[0], s.pos[1], s.iv[0], s.iv[1], s.ith[0], s.ith[1], s.z, s.vz, s.iz, s.psi, s.ir, s.z_cmd, s.sc, s.cut};
      double est = 0;
      for (int i = 0; i < 20; ++i) est = std::max(est, std::fabs(st[i] - expst[i]));
      const bool modes_ok = (s.mode == (int)expst[20]) && (s.near_flag == (int)expst[21]) && (s.v_init == (int)expst[22]);
      const bool ok = eo <= tol[0] && es <= tol[1] && ed <= tol[2] && est <= tol[2] && modes_ok;
      char buf[256];
      std::snprintf(buf, sizeof buf, "omega_err=%.2e slider_err=%.2e diag_err=%.2e state_err=%.2e modes_ok=%d", eo, es, ed, est, (int)modes_ok);
      report(ok, "vector_" + name, buf);
      ncases++;
    }
  }
  return ncases;
}

// ---- FOC closed loop: one ESC, motor from the repo power study, 20 kHz loop (dt 50 us), rotor held at a constant electrical speed ----
static void test_foc() {
  FocParams p; foc_default_params(p);
  p.dt = 1.0f / 20000.0f;
  const float bw = 2.0f * 3.14159265f * 1500.0f;
  p.kp_d = p.l * bw; p.ki_d = p.r * bw; p.kp_q = p.l * bw; p.ki_q = p.r * bw;
  FocState st; foc_init(st);
  const double R = 0.0425, L = 60e-6, lam = 0.0525 / 14.0, vbus = 29.6;
  double id = 0, iq = 0, th_m = 0;   // plant state in the rotor frame
  const double w_m = 150.0;          // rad/s mechanical (about the hover speed range)
  const double w_e = 14.0 * w_m;
  const double dt = 1.0 / 20000.0;
  double iq_hist_max = 0, t_rise = -1, id_abs_max_after = 0;
  const double iq_ref = 25.0;
  FocOut out{};
  for (int k = 0; k < 4000; ++k) {
    // angle seen by the controller
    double th_e = std::fmod(14.0 * th_m, 2 * M_PI); if (th_e < 0) th_e += 2 * M_PI;
    const uint16_t ang14 = (uint16_t)((std::fmod(th_m, 2 * M_PI) / (2 * M_PI)) * 16384.0) & 0x3FFF;
    // currents from the plant in the rotor frame -> phase currents -> adc counts
    const double the = 2 * M_PI * ((14.0 * ang14) / 16384.0 - std::floor(14.0 * ang14 / 16384.0));
    const double ia_a = id * std::cos(the) - iq * std::sin(the);
    const double ia_b = id * std::sin(the) + iq * std::cos(the);
    const double ia = ia_a, ib = -0.5 * ia_a + 0.8660254 * ia_b;
    FocIn in;
    in.adc_ia = (uint16_t)std::lround(2048 + ia * p.counts_per_amp);
    in.adc_ib = (uint16_t)std::lround(2048 + ib * p.counts_per_amp);
    in.adc_vbus = (uint16_t)std::lround(vbus / p.vbus_per_count);
    in.angle14 = ang14; in.omega_e = (float)w_e; in.id_ref = 0.0f; in.iq_ref = (float)iq_ref;
    foc_step(p, st, in, out);
    // plant update using the dq voltage the controller applied (exact inverse of its own transform; the PWM quantisation is checked separately)
    const double vd = st.vd, vq = st.vq;
    id += dt * ((vd - R * id + w_e * L * iq) / L);
    iq += dt * ((vq - R * iq - w_e * L * id - w_e * lam) / L);
    th_m += w_m * dt;
    if (t_rise < 0 && iq >= 0.9 * iq_ref) t_rise = k * dt;
    if (k * dt > 0.003) id_abs_max_after = std::max(id_abs_max_after, std::fabs(id));
    iq_hist_max = std::max(iq_hist_max, iq);
  }
  char buf[200];
  std::snprintf(buf, sizeof buf, "iq 10-90%% reached at %.3f ms, overshoot %.1f%%, |id| after 3 ms max %.2f A, final iq %.2f A", t_rise * 1e3, (iq_hist_max / iq_ref - 1) * 100, id_abs_max_after, iq);
  report(t_rise > 0 && t_rise < 0.0008 && iq_hist_max / iq_ref < 1.15 && id_abs_max_after < 1.5 && std::fabs(iq - iq_ref) < 0.5, "foc_current_step", buf);
  // duty reconstruction: the three duty cycles must reproduce the commanded line-to-line voltage within quantisation
  FocState s2; foc_init(s2);
  FocIn in2{}; in2.adc_ia = 2048; in2.adc_ib = 2048; in2.adc_vbus = (uint16_t)(29.6 / p.vbus_per_count); in2.angle14 = 3000; in2.omega_e = 0; in2.id_ref = 0; in2.iq_ref = 20;
  foc_step(p, s2, in2, out);
  const float per = p.pwm_period;
  const float du = out.ccr[0] / per, dv = out.ccr[1] / per, dw = out.ccr[2] / per;
  const double vab = (du - dv) * 29.6, vbc = (dv - dw) * 29.6;
  // expected from vd,vq
  const double e14 = ((3000u * 14u) & 0x3FFF) / 16384.0 * 2 * M_PI;
  const double va = std::cos(e14) * s2.vd - std::sin(e14) * s2.vq, vb = std::sin(e14) * s2.vd + std::cos(e14) * s2.vq;
  const double ua = va, ub = -0.5 * va + 0.8660254 * vb, uc = -0.5 * va - 0.8660254 * vb;
  const double eab = std::fabs(vab - (ua - ub)), ebc = std::fabs(vbc - (ub - uc));
  std::snprintf(buf, sizeof buf, "line voltage error %.3f V and %.3f V (quantisation of 1/4250 of 29.6 V is 0.007 V)", eab, ebc);
  report(eab < 0.03 && ebc < 0.03, "foc_svpwm_reconstruction", buf);
  // fault: current over the limit disables the output
  FocState s3; foc_init(s3);
  FocIn in3 = in2; in3.adc_ia = (uint16_t)(2048 + 70 * p.counts_per_amp);
  foc_step(p, s3, in3, out);
  report(!out.enable && (s3.fault & 1u), "foc_overcurrent_cut", out.enable ? "output still enabled" : "output disabled and fault bit 0 set");
  FocState s4; foc_init(s4);
  FocIn in4 = in2; in4.adc_vbus = (uint16_t)(15.0 / p.vbus_per_count);
  foc_step(p, s4, in4, out);
  report(!out.enable && (s4.fault & 2u), "foc_undervoltage_cut", "bus 15 V disables the output");
}

static void test_filters() {
  const float fs = 1000.0f;
  GyroChain g; gyro_chain_init(g, fs);
  gyro_chain_set_rotor_hz(g, 28.0f, fs);
  // steady-state gain at 28 Hz and 56 Hz and 5 Hz
  auto gain = [&](float f) {
    GyroChain gg; gyro_chain_init(gg, fs); gyro_chain_set_rotor_hz(gg, 28.0f, fs);
    double s_in = 0, s_out = 0;
    for (int k = 0; k < 4000; ++k) {
      float x[3] = {std::sin(2 * 3.14159265f * f * k / fs), 0, 0}, y[3];
      gyro_chain_run(gg, x, y);
      if (k > 2000) { s_in += x[0] * x[0]; s_out += y[0] * y[0]; }
    }
    return std::sqrt(s_out / s_in);
  };
  char buf[200];
  const double g5 = gain(5), g28 = gain(28), g56 = gain(56), g100 = gain(100);
  std::snprintf(buf, sizeof buf, "gain at 5 Hz %.3f, 28 Hz %.4f, 56 Hz %.4f, 100 Hz %.3f", g5, g28, g56, g100);
  report(g5 > 0.95 && g28 < 0.02 && g56 < 0.02 && g100 > 0.7, "gyro_chain_notch", buf);
  // attitude: constant tilt of 0.2 rad about x with gyro bias 0.02 rad/s, start level.  Both filters must converge to the tilt (accelerometer holds the gravity).
  for (int which = 0; which < 2; ++which) {
    Quat q;
    const float tilt = 0.2f;
    float acc[3] = {0.0f, 9.81f * std::sin(tilt), 9.81f * std::cos(tilt)};
    const float gyro[3] = {0.02f, 0.0f, 0.0f};
    for (int k = 0; k < 20000; ++k) {
      if (which == 0) madgwick_update(q, gyro, acc, 0.1f, 1.0f / fs);
      else complementary_update(q, gyro, acc, 1.0f, 1.0f / fs);
    }
    const float roll = std::atan2(2.0f * (q.w * q.x + q.y * q.z), 1.0f - 2.0f * (q.x * q.x + q.y * q.y));
    std::snprintf(buf, sizeof buf, "roll %.4f rad after 20 s (target 0.2000, gyro bias 0.02 rad/s)", roll);
    report(std::fabs(roll - tilt) < 0.03, which == 0 ? "madgwick_converges" : "complementary_converges", buf);
  }
}

int main(int argc, char** argv) {
  const char* vp = argc > 1 ? argv[1] : "out/vectors.txt";
  const int n = test_vectors(vp);
  report(n == 23, "vector_count", std::to_string(n) + " cases run (23 in test_vectors.json)");
  test_foc();
  test_filters();
  std::printf("%s %d failures\n", g_fail ? "FAIL" : "PASS", g_fail);
  return g_fail ? 1 : 0;
}
