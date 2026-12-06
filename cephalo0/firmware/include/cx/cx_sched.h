/* Cooperative periodic scheduler shared by all roles.  Wrap-safe (32-bit microsecond time).  On the target the fastest task (ESC current loop) is called from a timer interrupt
   instead; everything else runs from the main loop.  On the host the harness calls the role's step() with small dt, which runs the due tasks in table order: deterministic. */
#pragma once
#include "cx_hal.h"
typedef struct { const char *name; uint32_t period_us; uint32_t next_us; void (*fn)(void *); uint32_t runs, overruns; } cx_task;
static inline void cx_sched_init(cx_task *t, uint32_t n, uint32_t now_us) { for (uint32_t i = 0; i < n; ++i) { t[i].next_us = now_us + t[i].period_us; t[i].runs = 0; t[i].overruns = 0; } }
static inline void cx_sched_run(hal_t *h, cx_task *t, uint32_t n, void *ctx) {
  const uint32_t now = hal_time_us(h);
  for (uint32_t i = 0; i < n; ++i) {
    if ((int32_t)(now - t[i].next_us) < 0) continue;
    t[i].fn(ctx); t[i].runs++;
    t[i].next_us += t[i].period_us;
    if ((int32_t)(now - t[i].next_us) >= 0) { t[i].overruns++; t[i].next_us = now + t[i].period_us; }   /* late by more than a period: skip, do not burst */
  }
}
