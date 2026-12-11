#ifdef CX_HOST_BUILD
#include <string.h>
#include "cx/cx_api.h"
#if defined(CX_ROLE_FLIGHT)
#include "cx/cx_flight.h"
typedef flight_t inst_t;
#define ROLE 0
#elif defined(CX_ROLE_ESC)
#include "cx/cx_esc.h"
typedef esc_t inst_t;
#define ROLE 1
#elif defined(CX_ROLE_ROTOR)
#include "cx/cx_rotor.h"
typedef rotor_t inst_t;
#define ROLE 2
#elif defined(CX_ROLE_SBOARD)
#include "cx/cx_sboard.h"
typedef sboard_t inst_t;
#define ROLE 3
#else
#error define CX_ROLE_FLIGHT, CX_ROLE_ESC or CX_ROLE_ROTOR
#endif
/* every role struct has hal_t as its first member */
static hal_t *H(void *m) { return (hal_t *)m; }
size_t cx_size(void) { return sizeof(inst_t); }
int cx_role(void) { return ROLE; }
uint32_t cx_time_us(void *m) { return hal_time_us(H(m)); }
int cx_init(void *m, int variant) {
  hal_host_init(H(m));
#if ROLE == 3                       /* the sensor board probes its flow sensor and ToF at boot: the devices must exist before sb_init (as in the firmware's own tests/test_sboard.c).  Found by the cosim: without this the boot-time probe failed and no range or flow was ever reported. */
  H(m)->flow_present = true; H(m)->tof_present = true; H(m)->tof_range_mm = 0; H(m)->flow_squal = 80;
#endif
#if ROLE == 0
  (void)variant; flight_init((flight_t *)m);
#elif ROLE == 1
  esc_cfg c; esc_default_cfg(&c, variant != 0); esc_init((esc_t *)m, &c);
#elif ROLE == 2
  rotor_cfg c; rotor_default_cfg(&c, variant != 0); rotor_init((rotor_t *)m, &c);
#else
  (void)variant; sb_cfg c; sb_default_cfg(&c); sb_init((sboard_t *)m, &c);
#endif
  return 0;
}
void cx_step(void *m, uint32_t dt) {
#if ROLE == 0
  flight_step((flight_t *)m, dt);
#elif ROLE == 1
  esc_step((esc_t *)m, dt);
#elif ROLE == 2
  rotor_step((rotor_t *)m, dt);
#else
  sb_step((sboard_t *)m, dt);
#endif
}
void cx_gpio_in(void *m, int pin, int lvl) { if ((unsigned)pin < CX_MAX_GPIO) H(m)->gpio_in[pin] = (uint8_t)(lvl != 0); }
int cx_gpio_out(void *m, int pin) { return (unsigned)pin < CX_MAX_GPIO ? H(m)->gpio_out[pin] : 0; }
void cx_adc(void *m, int ch, int code) { if ((unsigned)ch < CX_MAX_ADC) H(m)->adc[ch] = (uint16_t)code; }
uint32_t cx_uart_tx_pop(void *m, int u, uint8_t *buf, uint32_t max) {
  if ((unsigned)u >= CX_MAX_UART) return 0;
  cx_host_uart *p = &H(m)->uart[u]; uint32_t n = 0;
  while (p->wt != p->wh && n < max) { buf[n++] = p->wire[p->wt]; p->wt = (uint16_t)((p->wt + 1u) % 1024u); }
  return n;
}
uint32_t cx_uart_rx_push(void *m, int u, const uint8_t *buf, uint32_t n) {
  if ((unsigned)u >= CX_MAX_UART) return 0;
  cx_host_uart *p = &H(m)->uart[u]; uint32_t k = 0;
  for (; k < n; ++k) { const uint16_t nh = (uint16_t)((p->rxh + 1u) % 1024u); if (nh == p->rxt) { p->rx_overrun++; break; } p->rx[p->rxh] = buf[k]; p->rxh = nh; }
  return k;
}
int cx_can_tx_pop(void *m, int b, uint32_t *id, uint8_t *data, uint8_t *len) {
  hal_t *h = H(m); if ((unsigned)b >= CX_MAX_CAN || h->can_txt[b] == h->can_txh[b]) return 0;
  const cx_can_frame *f = &h->can_tx[b][h->can_txt[b]]; *id = f->id; *len = f->len; memcpy(data, f->data, f->len);
  h->can_txt[b] = (uint8_t)((h->can_txt[b] + 1u) % 16u); return 1;
}
int cx_can_rx_push(void *m, int b, uint32_t id, const uint8_t *data, uint8_t len) {
  hal_t *h = H(m); if ((unsigned)b >= CX_MAX_CAN || len > CX_CAN_MAX_DATA) return 0;
  const uint8_t nh = (uint8_t)((h->can_rxh[b] + 1u) % 16u); if (nh == h->can_rxt[b]) { h->can_dropped++; return 0; }
  cx_can_frame *f = &h->can_rx[b][h->can_rxh[b]]; f->id = id; f->len = len; memcpy(f->data, data, len); h->can_rxh[b] = nh; return 1;
}
void cx_imu_set(void *m, const float a[3], const float g[3], float t) { hal_t *h = H(m); for (int i = 0; i < 3; ++i) { h->imu_acc[i] = a[i]; h->imu_gyr[i] = g[i]; } h->imu_temp_c = t; }
void cx_bms_set(void *m, float v, float a) { hal_t *h = H(m); h->bms_stack_cV = (uint16_t)(v * 100.0f + 0.5f); h->bms_cur_cA = (uint16_t)(int16_t)(a * 100.0f); }
void cx_esc_set_raw(void *m, int ia, int ib, int ic, int vbus, int ang, int idx, int err) {
  cx_esc_raw *r = &H(m)->esc; r->ia = (uint16_t)ia; r->ib = (uint16_t)ib; r->ic = (uint16_t)ic; r->vbus = (uint16_t)vbus; r->angle14 = (uint16_t)ang; if (idx) r->index_edge = true; r->enc_error = err != 0;
}
int cx_pwm_get(void *m, uint16_t ccr[3]) { hal_t *h = H(m); ccr[0] = h->pwm[0]; ccr[1] = h->pwm[1]; ccr[2] = h->pwm[2]; return h->pwm_en_eff; }
void cx_flight_event(void *m, int e) {
#if ROLE == 0
  flight_event((flight_t *)m, (fsm_event)e);
#else
  (void)m; (void)e;
#endif
}
int cx_log_read(void *m, int i, uint32_t *t, uint16_t *c, uint16_t *a) {
#if ROLE == 0
  flight_t *f = (flight_t *)m; if (i < 0 || (uint32_t)i >= (uint32_t)f->log.count) return 0;
  const log_entry *e = &f->log.e[((uint32_t)f->log.head + (uint32_t)LOG_N - (uint32_t)f->log.count + (uint32_t)i) % (uint32_t)LOG_N]; *t = e->t_ms; *c = e->code; *a = e->arg; return 1;
#else
  (void)m; (void)i; (void)t; (void)c; (void)a; return 0;
#endif
}
void cx_set_param(void *m, int key, float v) {
#if ROLE == 0
  flight_t *f = (flight_t *)m;
  if (key == 0) f->cp.t_spool = v; else if (key == 1) f->cfg.hover_z_m = v;
  else if (key == 2) { const int r = (int)v; if (r >= 0 && r < CTRL_GAINS_COUNT) { f->cfg.gain_row = (uint8_t)r; f->cp.kith = CTRL_GAINS[r].kith; f->cp.kiv = CTRL_GAINS[r].kiv; } }   /* integral gain row */
  else if (key == 9) { f->cp.kgyro *= v; }                 /* stage 7 experiment: scale the gyroscopic cross-feed (0 = the v2 controller without it) */
  else if (key == 10) { if (v >= 500.0f) f->tasks[4].period_us = (uint32_t)v; }          /* stage 7 experiment: period of the steering task in us (10000 in the firmware) */
  else if (key == 3) { f->cfg.cg_trim_on = v != 0.0f; f->cp.trim_rate = v != 0.0f ? 0.05f : 0.0f; }                  /* CG trim estimator on or off */
  else if (key == 4) fsm_set_esc_loss_policy((uint8_t)v);                                                            /* ESC link lost policy row */
#else
  (void)m; (void)key; (void)v;
#endif
}
int cx_aq_final(int rb, int target, int bus, int id) {
  /* target: 1 return (stowed), 2 deploy prop, 3 stand up, 4 sit down; the last counts that sequence commands to servo `id` of arm slot `bus` on rotor board `rb`, -1 when it never moves that servo */
#if ROLE == 0
  if (target < 1 || target > 4) return -1;
  return seq_final_pos((uint8_t)(target == 1 ? SQ_SEQ_RETURN : target == 2 ? SQ_SEQ_DEPLOY_PROP : target == 3 ? SQ_SEQ_STAND_UP : SQ_SEQ_SIT_DOWN), (uint8_t)rb, (uint8_t)bus, (uint8_t)id);
#else
  (void)rb; (void)target; (void)bus; (void)id; return -1;
#endif
}
int cx_telemetry(void *m, float *o, int n) {
  float v[CX_TELEM_MAX] = {0}; int k = 0;
#if ROLE == 0
  flight_t *f = (flight_t *)m;
  v[k++] = (float)f->fsm.state; v[k++] = (float)f->fault_active; v[k++] = (float)f->cs.mode; v[k++] = f->cout.om_a; v[k++] = f->cout.om_b; v[k++] = f->cout.d_x; v[k++] = f->cout.d_y;
  v[k++] = f->th_tilt_deg; v[k++] = f->pack_v_f; v[k++] = f->att.tilt_rad * 57.29578f; v[k++] = (float)f->sq.idx; v[k++] = (float)f->sq.steps_total; v[k++] = (float)f->n_ctrl; v[k++] = (float)f->max_ctrl_gap_us;
  v[k++] = f->imu_ok ? 1.0f : 0.0f; v[k++] = f->rm[0].link_ok ? 1.0f : 0.0f; v[k++] = f->rm[1].link_ok ? 1.0f : 0.0f; v[k++] = f->cout.diag[4]; v[k++] = f->cout.diag[5]; v[k++] = (float)f->selftest_bits;
  v[k++] = (float)f->sq.state; v[k++] = (float)f->fsm.n_rej; v[k++] = (float)f->cs.sat_flag; v[k++] = (float)f->n_cmd_tx;
  v[k++] = (float)f->sq.fail; v[k++] = (float)f->sq.fail_step; v[k++] = seq_progress(&f->sq); v[k++] = f->brake_hold ? 1.0f : 0.0f;       /* slots 24 to 31, new in v2 */
  v[k++] = f->cal_valid ? 1.0f : 0.0f; v[k++] = f->cfg.cg_trim_x; v[k++] = f->cfg.cg_trim_y; v[k++] = (float)f->n_steer_fb;
#elif ROLE == 1
  esc_t *e = (esc_t *)m;
  v[k++] = (float)e->state; v[k++] = e->omega; v[k++] = e->iq; v[k++] = e->id; v[k++] = e->vd; v[k++] = e->vq; v[k++] = e->vbus; v[k++] = e->derate; v[k++] = (float)e->fault_bits; v[k++] = e->armed ? 1.0f : 0.0f;
  v[k++] = (float)e->idx_events; v[k++] = (float)e->n_fast; v[k++] = e->iq_ref; v[k++] = e->t_fet; v[k++] = e->t_wind;
#elif ROLE == 3
  sboard_t *s = (sboard_t *)m;
  v[k++] = (float)s->flags; v[k++] = (float)s->n_tx; v[k++] = (float)s->n_tx_skipped; v[k++] = (float)s->n_imu_fail; v[k++] = (float)s->n_imu_ok; v[k++] = (float)s->n_flow; v[k++] = (float)s->n_flow_bad; v[k++] = (float)s->n_tof; v[k++] = (float)s->n_tof_bad; v[k++] = (float)s->n_cmd;
#else
  rotor_t *r = (rotor_t *)m;
  v[k++] = (float)r->ef_eff; v[k++] = (float)r->ef_fault; v[k++] = (float)r->lock_db; v[k++] = (float)r->flags; v[k++] = (float)r->vin_code; v[k++] = (float)r->shed_events; v[k++] = (float)r->move_mask; v[k++] = (float)r->n_servo_tx;
  v[k++] = (float)r->ring.n_frames; v[k++] = (float)r->ring.n_dup; v[k++] = (float)r->move_denied; v[k++] = (float)r->move_grants; v[k++] = (float)r->move_mA_peak;
#endif
  const int c = n < k ? n : k; for (int i = 0; i < c; ++i) o[i] = v[i];
  return c;
}

/* ---------------------------------------------------------------- co-simulation harness extras (cosim/csrc, not in the firmware folder) */
void cx_flow_set(void *m, int dx, int dy, int squal, int present) { hal_t *h = H(m); h->flow_dx = (int16_t)dx; h->flow_dy = (int16_t)dy; h->flow_squal = (uint8_t)squal; h->flow_present = present != 0; }
void cx_flow_add(void *m, int dx, int dy) { hal_t *h = H(m); h->flow_dx = (int16_t)(h->flow_dx + dx); h->flow_dy = (int16_t)(h->flow_dy + dy); }
void cx_tof_set(void *m, int mm, int status, int present) { hal_t *h = H(m); h->tof_range_mm = (uint16_t)mm; h->tof_status = (uint8_t)status; h->tof_present = present != 0; }
void cx_baro_set(void *m, unsigned press_raw, unsigned temp_raw, int present) { hal_t *h = H(m); h->baro_raw_press = press_raw; h->baro_raw_temp = temp_raw; h->baro_present = present != 0; }
void cx_present_set(void *m, int imu, int bms) { hal_t *h = H(m); h->imu_present = imu != 0; h->bms_present = bms != 0; }
void cx_hang(void *m, int on) { H(m)->hang = on != 0; }
void cx_can_bus_off(void *m, int bus, int off) { if ((unsigned)bus < CX_MAX_CAN) H(m)->can_bus_off[bus] = off != 0; }
/* uart statistics: out[0..5] = tx_bytes, dropped_no_de, dropped_full, rx_overrun, byte_us, dir_tx */
void cx_uart_stats(void *m, int u, uint32_t *out) { if ((unsigned)u >= CX_MAX_UART) return; cx_host_uart *p = &H(m)->uart[u]; out[0] = p->tx_bytes; out[1] = p->dropped_no_de; out[2] = p->dropped_full; out[3] = p->rx_overrun; out[4] = p->byte_us; out[5] = p->dir_tx; }
int cx_servo_us(void *m, int ch) { return (unsigned)ch < 2 ? H(m)->servo_us[ch] : 0; }
/* misc counters: out[0] pwm_updates, [1] brk_flag, [2] pwm_req, [3] wdg_kicks, [4] gpio_writes, [5] can_dropped, [6] flash_writes, [7] flash_erases */
void cx_hal_stats(void *m, uint32_t *out) { hal_t *h = H(m); out[0] = h->pwm_updates; out[1] = h->brk_flag; out[2] = h->pwm_req; out[3] = h->wdg_kicks; out[4] = h->gpio_writes; out[5] = h->can_dropped; out[6] = h->flash_writes; out[7] = h->flash_erases; }
/* the flash image survives a power cycle: harness copies it before re-init */
int cx_flash_get(void *m, uint8_t *buf, int n) { hal_t *h = H(m); if (n > (int)sizeof h->flash) n = (int)sizeof h->flash; memcpy(buf, h->flash, (size_t)n); return n; }
void cx_flash_put(void *m, const uint8_t *buf, int n) { hal_t *h = H(m); if (n > (int)sizeof h->flash) n = (int)sizeof h->flash; memcpy(h->flash, buf, (size_t)n); }
void cx_set_reset_cause(void *m, int c) { H(m)->reset_cause = (uint8_t)c; }
/* flight: read the ESC link / fault internals that the harness checks.  out: [0] fault_active mask, [1] fsm state, [2] arms_at, [3] sq.state, [4] sq.fail, [5] sq.fail_step, [6] n_rej, [7] pack_v_f, [8] n_ctrl */
#if ROLE == 3
/* sensor board: internals for diagnosis (read only).  out[8]: range_m, pkt.range, pkt.acc0..2, pkt.gyro2, range_valid, flags */
/* stage 7: harness access to the sensor board configuration (keys: 0 flow_rad_per_count, 1 flow_window_n, 2 squal_min).  The real board would carry these in its config page. */
void cx_sb_cfg_set(void *m, int key, float v) { sboard_t *s = (sboard_t *)m; if (key == 0) s->cfg.flow_rad_per_count = v; else if (key == 1) s->cfg.flow_window_n = (uint8_t)v; else if (key == 2) s->cfg.squal_min = (uint8_t)v; }
void cx_sb_dbg(void *m, float *o) { sboard_t *s = (sboard_t *)m; o[0] = s->range_m; o[1] = s->pkt.range; o[2] = s->pkt.acc[0]; o[3] = s->pkt.acc[1]; o[4] = s->pkt.acc[2]; o[5] = s->pkt.gyro[2]; o[6] = s->range_valid ? 1.0f : 0.0f; o[7] = (float)s->flags; }
#endif
#if ROLE == 0
/* flight: controller internals for diagnosis (read only).  out[26]: th0 th1 v0 v1 pos0 pos1 z vz iz sc z_cmd | in.rng rng_valid flow0 flow1 flow_valid accel0..2 gyro0..2 | near_flag mode iv0 iv1 */
void cx_ctrl_dbg(void *m, float *o) { flight_t *f = (flight_t *)m; const ctrl_state *s = &f->cs; const ctrl_in *in = &f->cin;
  o[0] = s->th[0]; o[1] = s->th[1]; o[2] = s->v[0]; o[3] = s->v[1]; o[4] = s->pos[0]; o[5] = s->pos[1]; o[6] = s->z; o[7] = s->vz; o[8] = s->iz; o[9] = s->sc; o[10] = s->z_cmd;
  o[11] = in->rng; o[12] = in->rng_valid ? 1.0f : 0.0f; o[13] = in->flow[0]; o[14] = in->flow[1]; o[15] = in->flow_valid ? 1.0f : 0.0f; o[16] = in->accel[0]; o[17] = in->accel[1]; o[18] = in->accel[2];
  o[19] = in->gyro[0]; o[20] = in->gyro[1]; o[21] = in->gyro[2]; o[22] = (float)s->near_flag; o[23] = (float)s->mode; o[24] = s->iv[0]; o[25] = s->iv[1]; o[26] = s->psi; o[27] = s->ir; o[28] = f->cout.diag[7]; }
void cx_flight_info(void *m, float *out) { flight_t *f = (flight_t *)m; out[0] = (float)f->fault_active; out[1] = (float)f->fsm.state; out[2] = (float)f->arms_at; out[3] = (float)f->sq.state; out[4] = (float)f->sq.fail; out[5] = (float)f->sq.fail_step; out[6] = (float)f->fsm.n_rej; out[7] = f->pack_v_f; out[8] = (float)f->n_ctrl;
  out[9] = (float)f->rm[0].n_ok; out[10] = (float)f->rm[0].n_retry; out[11] = (float)f->rm[0].n_fail; out[12] = (float)f->rm[1].n_ok; out[13] = (float)f->rm[1].n_retry; out[14] = (float)f->rm[1].n_fail;
  out[15] = (float)f->rm[0].link_ok; out[16] = (float)f->rm[1].link_ok; out[17] = (float)f->n_tel_rx; out[18] = (float)f->n_cmd_tx; out[19] = f->tel[0].omega; out[20] = f->tel[1].omega; out[21] = (float)f->tel[0].state; out[22] = (float)f->tel[1].state; out[23] = (float)f->tel[0].fault_bits; out[24] = (float)f->tel[1].fault_bits; }
#endif
#endif
