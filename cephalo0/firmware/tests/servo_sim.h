/* Test helper: Feetech STS/SCS servo simulator on one UART of a hal_t.  Parses instruction packets from the bytes the firmware sent, answers READ and PING, executes WRITE to the goal
   registers and moves the position at a fixed speed.  Fidelity: register map and packet format only as far as the firmware uses them; no load model, no return delay register. */
#pragma once
#include "cx/cx_feetech.h"
#include <string.h>
typedef struct {
  hal_t *h; uint8_t uart; uint8_t id; ft_model_t model; const uint8_t *power_pin_level;   /* answers only when powered */
  uint16_t pos, goal; uint16_t speed_cps; bool torque; uint32_t moves; uint32_t writes; uint32_t reads; float acc; ft_parser p; uint16_t last_goal_speed;
  uint8_t acc_reg; uint16_t tlim; uint32_t acc_writes, tlim_writes;   /* ACC register and torque limit as last written (firmware 0.2 SERVO_MOVE with 9 bytes) */
  uint32_t t_goal_us; uint32_t reply_delay_us; bool pending_reply; uint8_t reply[24]; uint8_t reply_n; uint32_t reply_at_us;
} servo_sim;
static inline void servo_init(servo_sim *s, hal_t *h, uint8_t uart, uint8_t id, ft_model_t m, const uint8_t *power) {
  memset(s, 0, sizeof *s); s->h = h; s->uart = uart; s->id = id; s->model = m; s->power_pin_level = power; s->pos = s->goal = 2048; s->speed_cps = 2000; s->torque = true; s->reply_delay_us = 150u; ft_parser_reset(&s->p);
}
static inline void servo_reply(servo_sim *s, const uint8_t *params, uint8_t n) {
  uint8_t *o = s->reply; o[0] = o[1] = 0xFF; o[2] = s->id; o[3] = (uint8_t)(n + 2u); o[4] = 0; memcpy(o + 5, params, n);
  o[5 + n] = ft_checksum(o + 2, (size_t)(3 + n)); s->reply_n = (uint8_t)(6 + n); s->pending_reply = true; s->reply_at_us = hal_time_us(s->h) + s->reply_delay_us;
}
static inline void servo_rx_byte(servo_sim *s, uint8_t b) {
  const bool powered = !s->power_pin_level || *s->power_pin_level;
  if (!powered) { ft_parser_reset(&s->p); return; }
  if (!ft_parser_feed(&s->p, b)) return;
  if (s->p.pkt.id == 0xFEu && s->p.pkt.err == FT_INSTR_SYNC_WRITE && s->p.pkt.nparam >= 2) {      /* broadcast sync write: addr, len, then (id, data[len]) per servo */
    const uint8_t *q = s->p.pkt.params; const uint8_t addr = q[0], len = q[1];
    for (uint8_t k = 2; (uint8_t)(k + 1u + len) <= s->p.pkt.nparam; k = (uint8_t)(k + 1u + len)) {
      if (q[k] != s->id) continue;
      s->writes++;
      if (addr == FT_REG_GOAL_POS && len >= 6) { s->goal = ft_word(s->model, q + k + 1); s->last_goal_speed = ft_word(s->model, q + k + 5); if (s->last_goal_speed) s->speed_cps = s->last_goal_speed; s->moves++; s->t_goal_us = hal_time_us(s->h); }
    }
    return;
  }
  if (s->p.pkt.id != s->id) return;
  const uint8_t instr = s->p.pkt.err; const uint8_t *pr = s->p.pkt.params; const uint8_t n = s->p.pkt.nparam;
  if (instr == FT_INSTR_PING) servo_reply(s, 0, 0);
  else if (instr == FT_INSTR_READ && n >= 2 && pr[0] == FT_REG_PRESENT_POS && pr[1] == 8) {
    uint8_t d[8]; const bool mv = s->pos != s->goal;
    ft_put_word(s->model, d, s->pos); ft_put_word(s->model, d + 2, mv ? 0x0100u : 0u); ft_put_word(s->model, d + 4, mv ? 300u : 20u); d[6] = 120; d[7] = 35;
    s->reads++; servo_reply(s, d, 8);
  } else if (instr == FT_INSTR_WRITE && n >= 2) {
    s->writes++;
    if (pr[0] == FT_REG_GOAL_POS && n >= 7) { s->goal = ft_word(s->model, pr + 1); s->last_goal_speed = ft_word(s->model, pr + 5); if (s->last_goal_speed) s->speed_cps = s->last_goal_speed; s->moves++; s->t_goal_us = hal_time_us(s->h); }
    if (pr[0] == FT_REG_ACC && n >= 8) { s->acc_reg = pr[1]; s->acc_writes++; s->goal = ft_word(s->model, pr + 2); s->last_goal_speed = ft_word(s->model, pr + 6); if (s->last_goal_speed) s->speed_cps = s->last_goal_speed; s->moves++; s->t_goal_us = hal_time_us(s->h); }
    if (pr[0] == FT_REG_TORQUE_LIMIT && n >= 3) { s->tlim = ft_word(s->model, pr + 1); s->tlim_writes++; }
    if (pr[0] == FT_REG_TORQUE_EN) s->torque = pr[1] != 0;
  }
}
/* all servos of one hal_t: the bus bytes are popped once and every servo on that UART hears them (it is one shared wire) */
static inline void servos_run(servo_sim *sv, int n, uint32_t dt_us) {
  hal_t *h = sv[0].h;
  for (uint8_t u = 0; u < CX_MAX_UART; ++u) {
    bool any = false; for (int i = 0; i < n; ++i) if (sv[i].uart == u) any = true;
    if (!any) continue;
    cx_host_uart *up = &h->uart[u];
    while (up->wt != up->wh) { const uint8_t b = up->wire[up->wt]; up->wt = (uint16_t)((up->wt + 1u) % 1024u); for (int i = 0; i < n; ++i) if (sv[i].uart == u) servo_rx_byte(&sv[i], b); }
  }
  for (int i = 0; i < n; ++i) {
    servo_sim *s = &sv[i]; cx_host_uart *u = &h->uart[s->uart]; const bool powered = !s->power_pin_level || *s->power_pin_level;
    if (powered && s->torque && s->pos != s->goal) {
      s->acc += (float)s->speed_cps * (float)dt_us * 1e-6f;
      while (s->acc >= 1.0f && s->pos != s->goal) { s->acc -= 1.0f; s->pos = (uint16_t)(s->pos + (s->goal > s->pos ? 1 : -1)); }
    } else s->acc = 0;
    if (s->pending_reply && (int32_t)(hal_time_us(s->h) - s->reply_at_us) >= 0) {
      for (uint8_t k = 0; k < s->reply_n; ++k) { const uint16_t nh = (uint16_t)((u->rxh + 1u) % 1024u); if (nh != u->rxt) { u->rx[u->rxh] = s->reply[k]; u->rxh = nh; } }
      s->pending_reply = false;
    }
  }
}
