#include <string.h>
#include "cx/cx_feetech.h"

static const ft_model_info MODELS[FT_MODEL_COUNT] = {
  { "STS3215", false, 4096, 2.7f, 0.24f, true, 12.0f },
  { "STS3250", false, 4096, 4.2f, 0.30f, true, 12.0f },
  { "SCS0009", true, CX_SCS0009_RES == CX_SCS0009_RES_WEB ? 1024 : 4096, 0.9f, 0.10f, false, 6.0f },
};
const ft_model_info *ft_model(ft_model_t m) { return &MODELS[(unsigned)m < FT_MODEL_COUNT ? (unsigned)m : 0u]; }

uint8_t ft_checksum(const uint8_t *p, size_t n) { unsigned s = 0; for (size_t i = 0; i < n; ++i) s += p[i]; return (uint8_t)(~s & 0xFFu); }

size_t ft_build(uint8_t *out, size_t cap, uint8_t id, uint8_t instr, const uint8_t *params, uint8_t n) {
  if (n > FT_MAX_PARAMS || cap < (size_t)n + 6u) return 0;
  out[0] = 0xFF; out[1] = 0xFF; out[2] = id; out[3] = (uint8_t)(n + 2u); out[4] = instr;
  if (n) memcpy(out + 5, params, n);
  out[5 + n] = ft_checksum(out + 2, (size_t)n + 3u);
  return (size_t)n + 6u;
}
size_t ft_build_read(uint8_t *out, size_t cap, uint8_t id, uint8_t addr, uint8_t n) { const uint8_t p[2] = {addr, n}; return ft_build(out, cap, id, FT_INSTR_READ, p, 2); }
size_t ft_build_write(uint8_t *out, size_t cap, uint8_t id, uint8_t addr, const uint8_t *data, uint8_t n) {
  uint8_t p[FT_MAX_PARAMS];
  if (n + 1u > FT_MAX_PARAMS) return 0;
  p[0] = addr; memcpy(p + 1, data, n);
  return ft_build(out, cap, id, FT_INSTR_WRITE, p, (uint8_t)(n + 1u));
}
void ft_put_word(ft_model_t m, uint8_t *p, uint16_t v) {
  if (ft_model(m)->big_endian_words) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; } else { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
}
uint16_t ft_word(ft_model_t m, const uint8_t *p) {
  return ft_model(m)->big_endian_words ? (uint16_t)(((uint32_t)p[0] << 8) | p[1]) : (uint16_t)(((uint32_t)p[1] << 8) | p[0]);
}
size_t ft_build_goal(uint8_t *out, size_t cap, uint8_t id, ft_model_t m, uint16_t pos, uint16_t time_ms, uint16_t speed) {
  uint8_t d[6];
  ft_put_word(m, d, pos); ft_put_word(m, d + 2, time_ms); ft_put_word(m, d + 4, speed);
  return ft_build_write(out, cap, id, FT_REG_GOAL_POS, d, 6);
}
size_t ft_build_goal_acc(uint8_t *out, size_t cap, uint8_t id, ft_model_t m, uint8_t acc, uint16_t pos, uint16_t time_ms, uint16_t speed) {
  uint8_t d[7]; d[0] = acc;
  ft_put_word(m, d + 1, pos); ft_put_word(m, d + 3, time_ms); ft_put_word(m, d + 5, speed);
  return ft_build_write(out, cap, id, FT_REG_ACC, d, 7);
}
size_t ft_build_torque_enable(uint8_t *out, size_t cap, uint8_t id, bool on) { const uint8_t v = on ? 1u : 0u; return ft_build_write(out, cap, id, FT_REG_TORQUE_EN, &v, 1); }
size_t ft_build_torque_limit(uint8_t *out, size_t cap, uint8_t id, ft_model_t m, uint16_t lim) { uint8_t d[2]; ft_put_word(m, d, lim); return ft_build_write(out, cap, id, FT_REG_TORQUE_LIMIT, d, 2); }

size_t ft_build_sync_write(uint8_t *out, size_t cap, uint8_t addr, uint8_t datalen, const uint8_t *ids, const uint8_t *data, uint8_t count) {
  uint8_t p[FT_MAX_PARAMS];
  const unsigned total = 2u + (unsigned)count * (1u + datalen);
  if (total > FT_MAX_PARAMS || count == 0) return 0;
  p[0] = addr; p[1] = datalen;
  unsigned k = 2;
  for (unsigned i = 0; i < count; ++i) { p[k++] = ids[i]; memcpy(p + k, data + (size_t)i * datalen, datalen); k += datalen; }
  return ft_build(out, cap, 0xFE, FT_INSTR_SYNC_WRITE, p, (uint8_t)total);
}

bool ft_decode_state(ft_model_t m, const uint8_t *d, uint8_t n, ft_state *s) {
  if (n < 8) return false;
  s->pos = ft_word(m, d);
  const uint16_t sp = ft_word(m, d + 2), ld = ft_word(m, d + 4);
  s->speed = (sp & 0x8000u) ? (int16_t)(-(int16_t)(sp & 0x7FFFu)) : (int16_t)sp;                     /* sign-magnitude, bit 15 [recall] */
  s->load_permille = (ld & 0x0400u) ? (int16_t)(-(int16_t)(ld & 0x03FFu)) : (int16_t)(ld & 0x03FFu);  /* sign-magnitude, bit 10 [recall] */
  s->volt_100mv = d[6]; s->temp_c = d[7];
  return true;
}

/* parser: FF FF id len err/instr params checksum.  len counts (err + params + checksum). */
void ft_parser_reset(ft_parser *p) { p->st = 0; p->cnt = 0; p->sum = 0; }
bool ft_parser_feed(ft_parser *p, uint8_t b) {
  switch (p->st) {
    case 0: if (b == 0xFF) p->st = 1; break;
    case 1: if (b == 0xFF) p->st = 2; else p->st = 0; break;
    case 2:   /* id; a third 0xFF is a repeated header byte */
      if (b == 0xFF) break;
      p->id = b; p->sum = b; p->st = 3; break;
    case 3:
      if (b < 2u || b > FT_MAX_PARAMS + 2u) { p->bad_length++; p->st = (b == 0xFF) ? 1 : 0; p->resyncs++; break; }
      p->len = b; p->sum = (uint8_t)(p->sum + b); p->cnt = 0; p->st = 4; break;
    case 4:
      if (p->cnt < sizeof p->buf) p->buf[p->cnt] = b;
      p->cnt++;
      if (p->cnt < p->len) { p->sum = (uint8_t)(p->sum + b); break; }
      /* last byte is the checksum */
      p->st = 0;
      if ((uint8_t)~p->sum == b) {
        p->pkt.id = p->id; p->pkt.len = p->len; p->pkt.err = p->buf[0]; p->pkt.nparam = (uint8_t)(p->len - 2u);
        memcpy(p->pkt.params, p->buf + 1, p->pkt.nparam);
        return true;
      }
      p->bad_checksum++; p->resyncs++;
      break;
    default: p->st = 0; break;
  }
  return false;
}

/* ---- bus master ---- */
void ft_bus_init(ft_bus *b, hal_t *h, uint8_t uart, uint8_t dir_pin, bool echo) {
  memset(b, 0, sizeof *b);
  b->h = h; b->uart = uart; b->dir_pin = dir_pin; b->echo = echo; b->timeout_us = 3000;   /* reply timeout [assumed]; servo return delay register not read */
  ft_parser_reset(&b->parser);
  hal_gpio_write(h, dir_pin, false);
}
bool ft_bus_idle(const ft_bus *b) { return b->st == FTB_IDLE; }
bool ft_bus_submit(ft_bus *b, const uint8_t *pkt, size_t n, bool expect_reply, uint8_t expect_id) {
  if (b->st != FTB_IDLE || n == 0 || n > sizeof b->tx) return false;
  memcpy(b->tx, pkt, n); b->txn = (uint8_t)n; b->expect_reply = expect_reply; b->expect_id = expect_id;
  b->reply_ready = false; b->timed_out = false; ft_parser_reset(&b->parser);
  hal_gpio_write(b->h, b->dir_pin, true);               /* MCU drives the bus: tri-state buffer enabled */
  hal_uart_set_dir(b->h, b->uart, true);
  uint8_t sink[64];
  while (hal_uart_read(b->h, b->uart, sink, sizeof sink)) {}   /* flush stale bytes */
  hal_uart_write(b->h, b->uart, b->tx, b->txn);
  b->echo_skip = b->echo ? b->txn : 0;
  b->st = FTB_TX; b->n_tx++;
  return true;
}
void ft_bus_poll(ft_bus *b) {
  const uint32_t now = hal_time_us(b->h);
  if (b->st == FTB_TX) {
    if (!hal_uart_tx_idle(b->h, b->uart)) return;
    hal_gpio_write(b->h, b->dir_pin, false);            /* release the bus so the servo can answer */
    hal_uart_set_dir(b->h, b->uart, false);
    b->t_mark_us = now;
    if (!b->expect_reply) { b->st = FTB_IDLE; b->n_ok++; return; }
    b->st = FTB_RX;
  }
  if (b->st == FTB_RX) {
    uint8_t buf[16];
    uint16_t k;
    while ((k = hal_uart_read(b->h, b->uart, buf, sizeof buf)) != 0) {
      for (uint16_t i = 0; i < k; ++i) {
        if (b->echo_skip) { b->echo_skip--; continue; }   /* own bytes heard back: dropped by count; the parser would also resync on them */
        if (ft_parser_feed(&b->parser, buf[i])) {
          if (b->parser.pkt.id == b->expect_id) { b->reply = b->parser.pkt; b->reply_ready = true; b->st = FTB_IDLE; b->n_ok++; return; }
          b->n_bad++;                                      /* a packet from another id: ignore */
        }
      }
    }
    if ((uint32_t)(now - b->t_mark_us) > b->timeout_us) { b->st = FTB_IDLE; b->timed_out = true; b->n_timeout++; }
  }
}
