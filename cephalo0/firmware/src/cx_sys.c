#include <string.h>
#include "cx/cx_sys.h"
#include "cx/cx_ctrl.h"
#include "cx/cx_crc.h"

void log_init(cx_log *l) { memset(l, 0, sizeof *l); l->flash_page = CX_LOG_PAGE; }
void log_put(cx_log *l, uint32_t t_ms, uint16_t code, uint16_t arg) {
  l->e[l->head] = (log_entry){ t_ms, code, arg }; l->head = (uint16_t)((l->head + 1u) % LOG_N);
  if (l->count < LOG_N) l->count++; else l->dropped++;
}
bool log_dump_flash(cx_log *l, hal_t *h) {
  uint8_t page[LOG_N * 8 + 8]; memset(page, 0xFF, sizeof page);
  cx_put_u32(page, 0x4C4F4730u); cx_put_u16(page + 4, l->count); cx_put_u16(page + 6, 0);
  for (uint16_t i = 0; i < l->count; ++i) {
    const log_entry *e = &l->e[(l->head + LOG_N - l->count + i) % LOG_N];
    cx_put_u32(page + 8u + 8u * (size_t)i, e->t_ms); cx_put_u16(page + 12u + 8u * (size_t)i, e->code); cx_put_u16(page + 14u + 8u * (size_t)i, e->arg);
  }
  if (!hal_flash_erase_page(h, l->flash_page)) return false;
  if (!hal_flash_write(h, l->flash_page * CX_FLASH_PAGE, page, (uint32_t)(8u + 8u * l->count))) return false;
  l->flash_dumps++; return true;
}
uint16_t log_load_flash(hal_t *h, log_entry *out, uint16_t max) {
  uint8_t hd[8]; if (!hal_flash_read(h, CX_LOG_PAGE * CX_FLASH_PAGE, hd, 8) || cx_get_u32(hd) != 0x4C4F4730u) return 0;
  uint16_t n = cx_get_u16(hd + 4); if (n > LOG_N) n = LOG_N; if (n > max) n = max;
  for (uint16_t i = 0; i < n; ++i) { uint8_t r[8]; hal_flash_read(h, CX_LOG_PAGE * CX_FLASH_PAGE + 8u + 8u * i, r, 8); out[i] = (log_entry){ cx_get_u32(r), cx_get_u16(r + 4), cx_get_u16(r + 6) }; }
  return n;
}

void cfg_defaults(cx_cfg *c) {
  memset(c, 0, sizeof *c);
  c->magic = CX_CFG_MAGIC; c->version = CX_CFG_VERSION; c->size = sizeof *c;
  c->batt_warn_v = 30.0f; c->batt_crit_v = 27.5f;               /* land by about 27 V: the BMS trip (about 24 V) kills the ESC logic in 3.2 ms [repo brief], margin [assumed] */
  c->takeoff_min_v = 30.0f; c->deploy_min_v = 28.0f; c->tilt_ground_max_deg = 10.0f; c->tilt_fault_deg = 45.0f; c->winding_abort_c = 130.0f; c->flags = CFG_F_WINDING_NTC;       /* D13: the ESC boards have the winding NTC on PB14 */ c->hover_z_m = 1.0f;
  c->radio_timeout_ms = 500; c->esc_timeout_ms = 20; c->ring_fail_n = 5;
  c->spindown_a = 4.0f; c->spindown_b = 2.0f; c->park_creep = 0.3f; c->gain_row = CTRL_GAINS_MID; c->esc_loss_row = 0; c->cg_trim_on = 0;        /* catch speeds [repo body_spec park: 4 rad/s A, 2 rad/s B] */
}
static uint32_t cfg_crc(const cx_cfg *c) { return cx_crc32((const uint8_t *)c, sizeof *c - sizeof c->crc); }
bool cfg_load(hal_t *h, cx_cfg *out) {
  cx_cfg best; bool have = false;
  for (uint32_t p = CX_CFG_PAGE0; p < CX_CFG_PAGE0 + 2u; ++p) {
    cx_cfg c; if (!hal_flash_read(h, p * CX_FLASH_PAGE, &c, sizeof c)) continue;
    if (c.magic != CX_CFG_MAGIC || c.size != sizeof c || c.version != CX_CFG_VERSION || c.crc != cfg_crc(&c)) continue;
    if (!have || c.counter > best.counter) { best = c; have = true; }
  }
  if (have) { *out = best; return true; }
  cfg_defaults(out); return false;
}
bool cfg_save(hal_t *h, cx_cfg *c) {
  cx_cfg cur; const bool had = cfg_load(h, &cur);
  c->counter = had ? cur.counter + 1u : 1u; c->magic = CX_CFG_MAGIC; c->size = sizeof *c; c->version = CX_CFG_VERSION; c->crc = cfg_crc(c);
  const uint32_t page = CX_CFG_PAGE0 + (c->counter & 1u);
  if (!hal_flash_erase_page(h, page)) return false;
  uint8_t buf[sizeof(cx_cfg) + 8]; memset(buf, 0xFF, sizeof buf); memcpy(buf, c, sizeof *c);
  return hal_flash_write(h, page * CX_FLASH_PAGE, buf, (uint32_t)((sizeof *c + 7u) & ~7u));
}
