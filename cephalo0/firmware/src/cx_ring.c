#include <string.h>
#include "cx/cx_ring.h"
#include "cx/cx_crc.h"

size_t ring_encode(uint8_t *out, size_t cap, uint8_t addr, uint8_t cmd, const uint8_t *payload, uint8_t len) {
  if (len > RING_MAX_PAYLOAD || cap < (size_t)len + 6u) return 0;
  out[0] = RING_START; out[1] = addr; out[2] = cmd; out[3] = len;
  if (len) memcpy(out + 4, payload, len);
  const uint16_t crc = cx_crc16(out + 1, (size_t)len + 3u);
  cx_put_u16(out + 4 + len, crc);
  return (size_t)len + 6u;
}

void ring_parser_init(ring_parser *p) { memset(p, 0, sizeof *p); }

/* Byte-wise parser with resync.  buf holds a candidate frame that starts with 0x7E.  On any failure the first byte is dropped and the rest is re-scanned for the next 0x7E,
   so a 0x7E inside garbage or inside a payload cannot hide the real frame behind it. */
static bool ring_check(ring_parser *p, ring_frame *out) {
  /* returns true if buf holds a complete valid frame */
  if (p->n >= 4) {
    const uint8_t len = p->buf[3];
    if (len > RING_MAX_PAYLOAD) { p->len_errors++; return false; }
    if (p->n >= (uint8_t)(len + 6u)) {
      const uint16_t crc = cx_crc16(p->buf + 1, (size_t)len + 3u);
      if (crc == cx_get_u16(p->buf + 4 + len)) { out->addr = p->buf[1]; out->cmd = p->buf[2]; out->len = len; memcpy(out->payload, p->buf + 4, len); return true; }
      p->crc_errors++; return false;
    }
  }
  return false;
}
static bool ring_failed(const ring_parser *p) {
  if (p->n >= 4 && p->buf[3] > RING_MAX_PAYLOAD) return true;
  if (p->n >= 4 && p->n >= (uint8_t)(p->buf[3] + 6u)) return true;      /* complete and not valid (valid ones are consumed by the caller) */
  return false;
}
bool ring_parser_feed(ring_parser *p, uint8_t b, uint32_t now_us, ring_frame *out) {
  if (p->n && (uint32_t)(now_us - p->last_us) > 300u) { p->timeouts++; p->n = 0; }    /* bytes of one frame follow each other at 10 us; a 300 us gap cannot be inside a frame: a lost tail must not swallow the next frame */
  p->last_us = now_us;
  if (p->n == 0 && b != RING_START) return false;
  if (p->n >= RING_MAX_FRAME) p->n = 0;
  p->buf[p->n++] = b;
  for (;;) {
    if (ring_check(p, out)) { p->n = 0; p->frames++; return true; }
    if (!ring_failed(p)) return false;
    /* drop the first byte, find the next start byte, shift down, and re-check what is left */
    uint8_t k = 1;
    while (k < p->n && p->buf[k] != RING_START) k++;
    const uint8_t rest = (uint8_t)(p->n - k);
    if (rest) memmove(p->buf, p->buf + k, rest);
    p->n = rest;
    if (p->n == 0) return false;
  }
}

/* ---- master ---- */
void ring_master_init(ring_master *m, hal_t *h, uint8_t uart, uint8_t de_pin) {
  memset(m, 0, sizeof *m);
  m->h = h; m->uart = uart; m->de_pin = de_pin; m->link_ok = true; ring_parser_init(&m->parser);
  hal_uart_open(h, uart, 1000000u, CX_UART_DE_SOFT);
  hal_gpio_write(h, de_pin, false);
}
bool ring_master_idle(const ring_master *m) { return m->st == RM_IDLE && m->qh == m->qt; }
bool ring_master_send(ring_master *m, uint8_t addr, uint8_t cmd, const uint8_t *args, uint8_t nargs) {
  const uint8_t nh = (uint8_t)((m->qh + 1u) % RING_QUEUE);
  if (nh == m->qt || nargs > RING_MAX_PAYLOAD - 1) { m->n_queue_full++; return false; }
  uint8_t pl[RING_MAX_PAYLOAD];
  pl[0] = 0;                                   /* seq is stamped when the frame leaves the queue */
  if (nargs) memcpy(pl + 1, args, nargs);
  m->qn[m->qh] = (uint8_t)ring_encode(m->q[m->qh], RING_MAX_FRAME, addr, cmd, pl, (uint8_t)(nargs + 1u));
  m->qh = nh;
  return true;
}
static void ring_start_tx(ring_master *m) {
  hal_gpio_write(m->h, m->de_pin, true);
  hal_uart_set_dir(m->h, m->uart, true);
  hal_uart_write(m->h, m->uart, m->cur, m->cur_n);
  m->st = RM_TX;
}
void ring_master_poll(ring_master *m) {
  const uint32_t now = hal_time_us(m->h);
  if (m->st == RM_IDLE) {
    if (m->qh == m->qt) return;
    memcpy(m->cur, m->q[m->qt], m->qn[m->qt]); m->cur_n = m->qn[m->qt]; m->qt = (uint8_t)((m->qt + 1u) % RING_QUEUE);
    m->seq++; m->cur_seq = m->seq;
    m->cur[4] = m->cur_seq;                    /* stamp the seq, then recompute the CRC */
    cx_put_u16(m->cur + m->cur_n - 2, cx_crc16(m->cur + 1, (size_t)m->cur_n - 3u));
    m->cur_addr = m->cur[1]; m->cur_cmd = m->cur[2]; m->tries = 0;
    ring_start_tx(m);
    return;
  }
  if (m->st == RM_TX) {
    if (!hal_uart_tx_idle(m->h, m->uart)) return;
    hal_gpio_write(m->h, m->de_pin, false);    /* release the line within one bit time of the last stop bit */
    hal_uart_set_dir(m->h, m->uart, false);
    m->t_mark_us = now; m->st = RM_WAIT; ring_parser_init(&m->parser);
    return;
  }
  /* RM_WAIT: collect bytes */
  uint8_t buf[32]; uint16_t k;
  while ((k = hal_uart_read(m->h, m->uart, buf, sizeof buf)) != 0) {
    for (uint16_t i = 0; i < k; ++i) {
      if (!ring_parser_feed(&m->parser, buf[i], now, &m->rx)) continue;
      if (m->rx.addr != m->cur_addr || m->rx.cmd != (uint8_t)(m->cur_cmd | 0x80u) || m->rx.len < 2 || m->rx.payload[0] != m->cur_seq) { m->n_stale++; continue; }   /* reordered or stale: rejected */
      m->last.ok = true; m->last.addr = m->rx.addr; m->last.cmd = m->cur_cmd; m->last.status = m->rx.payload[1]; m->last.len = (uint8_t)(m->rx.len - 2u);
      memcpy(m->last_data, m->rx.payload + 2, m->last.len); m->last.data = m->last_data; m->result_ready = true;
      m->n_ok++; m->consecutive_fail = 0; m->link_ok = true; m->st = RM_IDLE;
      return;
    }
  }
  if ((uint32_t)(now - m->t_mark_us) > 400u + (m->parser.n ? 700u : 0u)) {      /* 200 us reply budget [interface file], 400 us before the retry; a started frame gets its own time.  The test runs at the ring task, AFTER the received bytes are read (stage 7, D15): a reply that is complete at the first poll later than 400 us is accepted, so the budget
       is 400 us + the poll period of the ring task (measured by tests/test_proto.c test_ring_budget: 380 / 480 / 480 us for poll periods of 10 / 100 / 250 us).  The cosim C5 shows the same (first retry at 510 to 610 us after the request) */
    if (m->tries == 0) { m->tries = 1; m->n_retry++; ring_start_tx(m); return; }   /* retry once with the same seq */
    m->n_fail++; m->consecutive_fail++; if (m->consecutive_fail >= 5) m->link_ok = false;
    m->last.ok = false; m->last.addr = m->cur_addr; m->last.cmd = m->cur_cmd; m->last.status = 0xFF; m->last.len = 0; m->result_ready = true;
    m->st = RM_IDLE;
  }
}
bool ring_master_take(ring_master *m, ring_result *r) { if (!m->result_ready) return false; *r = m->last; m->result_ready = false; return true; }

/* ---- slave ---- */
void ring_slave_init(ring_slave *s, hal_t *h, uint8_t uart, uint8_t de_pin, uint8_t addr, ring_handler handler, void *user) {
  memset(s, 0, sizeof *s);
  s->h = h; s->uart = uart; s->de_pin = de_pin; s->addr = addr; s->handler = handler; s->user = user; ring_parser_init(&s->parser);
  hal_uart_open(h, uart, 1000000u, CX_UART_DE_SOFT);
  hal_gpio_write(h, de_pin, false);
}
static void slave_send(ring_slave *s, const uint8_t *f, uint8_t n) {
  hal_gpio_write(s->h, s->de_pin, true); hal_uart_set_dir(s->h, s->uart, true);
  hal_uart_write(s->h, s->uart, f, n); s->tx_busy = true;
}
void ring_slave_poll(ring_slave *s) {
  const uint32_t now = hal_time_us(s->h);
  if (s->tx_busy) {
    if (!hal_uart_tx_idle(s->h, s->uart)) return;
    hal_gpio_write(s->h, s->de_pin, false); hal_uart_set_dir(s->h, s->uart, false); s->tx_busy = false;
  }
  uint8_t buf[1]; uint16_t k;                       /* one byte at a time: bytes behind a frame stay in the UART FIFO while the reply is sent (a 32-byte chunk lost the second frame in the first test) */
  while ((k = hal_uart_read(s->h, s->uart, buf, 1)) != 0) {
    for (uint16_t i = 0; i < k; ++i) {
      if (!ring_parser_feed(&s->parser, buf[i], now, &s->rx)) continue;
      if (s->rx.addr != s->addr || (s->rx.cmd & 0x80u) || s->rx.len < 1) { s->n_bad_addr++; continue; }
      s->n_frames++; s->last_rx_us = now;
      const uint8_t seq = s->rx.payload[0];
      if (s->have_last && seq == s->last_seq) { s->n_dup++; slave_send(s, s->cache, s->cache_n); return; }   /* retry of a request already executed: repeat the answer */
      uint8_t out[RING_MAX_PAYLOAD]; uint8_t nout = 0;
      const uint8_t st = s->handler(s->user, s->rx.cmd, s->rx.payload + 1, (uint8_t)(s->rx.len - 1u), out + 2, &nout);
      out[0] = seq; out[1] = st;
      if (nout > RING_MAX_PAYLOAD - 2) nout = RING_MAX_PAYLOAD - 2;
      s->cache_n = (uint8_t)ring_encode(s->cache, sizeof s->cache, s->addr, (uint8_t)(s->rx.cmd | 0x80u), out, (uint8_t)(nout + 2u));
      s->last_seq = seq; s->have_last = true;
      slave_send(s, s->cache, s->cache_n);
      return;                                    /* one request at a time: further bytes wait until the reply has left */
    }
  }
}
bool ring_slave_stream(ring_slave *s, uint8_t cmd, const uint8_t *payload, uint8_t len) {
  if (s->tx_busy || s->parser.n != 0) return false;                    /* half-duplex bus: never talk over a request that is arriving */
  uint8_t f[RING_MAX_FRAME]; const size_t n = ring_encode(f, sizeof f, s->addr, cmd, payload, len); if (!n) return false;
  slave_send(s, f, (uint8_t)n); return true;
}
