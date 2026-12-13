/* Test helper: move bytes between the simulated UARTs of two hal_t instances (a half-duplex RS-485 pair), with optional corruption. */
#pragma once
#include "cx/cx_hal.h"
#include "cx_test.h"
typedef struct { uint32_t corrupt_ppm; uint32_t drop_ppm; uint32_t moved; } wire_cfg;
static inline void wire_pump(hal_t *a, uint8_t ua, hal_t *b, uint8_t ub, const wire_cfg *cfg) {
  for (int dir = 0; dir < 2; ++dir) {
    hal_t *src = dir ? b : a, *dst = dir ? a : b; uint8_t us = dir ? ub : ua, ud = dir ? ua : ub;
    cx_host_uart *s = &src->uart[us], *d = &dst->uart[ud];
    while (s->wt != s->wh) {
      uint8_t byte = s->wire[s->wt]; s->wt = (uint16_t)((s->wt + 1u) % 1024u);
      if (cfg) {
        const uint32_t r = cxt_rand() % 1000000u;
        if (r < cfg->drop_ppm) continue;
        if (r < cfg->drop_ppm + cfg->corrupt_ppm) byte = (uint8_t)(byte ^ (uint8_t)(1u << (cxt_rand() & 7u)));
      }
      const uint16_t nh = (uint16_t)((d->rxh + 1u) % 1024u);
      if (nh != d->rxt) { d->rx[d->rxh] = byte; d->rxh = nh; }
    }
  }
}
