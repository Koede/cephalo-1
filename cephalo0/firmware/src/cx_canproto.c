#include <string.h>
#include "cx/cx_canproto.h"

bool can_pack_cmd(cx_can_frame *f, uint8_t node, const esc_cmd *c) {
  if (c->mode > ESC_MODE_ARM) return false;
  memset(f, 0, sizeof *f);
  f->id = CAN_ID_CMD_BASE + node; f->len = 8;
  f->data[0] = c->mode; f->data[1] = c->seq;
  cx_put_i16(f->data + 2, cx_f2i16(c->omega_cmd, 100.0f));            /* 0.01 rad/s */
  cx_put_i16(f->data + 4, cx_f2i16(c->torque_limit, 1000.0f));        /* 0.001 N m */
  cx_put_u16(f->data + 6, c->flags);
  return true;
}
bool can_unpack_cmd(const cx_can_frame *f, uint8_t node, esc_cmd *c) {
  if (f->id != CAN_ID_CMD_BASE + node || f->len != 8 || f->data[0] > ESC_MODE_ARM) return false;
  c->mode = f->data[0]; c->seq = f->data[1];
  c->omega_cmd = (float)cx_get_i16(f->data + 2) * 0.01f;
  c->torque_limit = (float)cx_get_i16(f->data + 4) * 0.001f;
  c->flags = cx_get_u16(f->data + 6);
  return true;
}
bool can_pack_telem(cx_can_frame *f, uint8_t node, const esc_telem *t) {
  memset(f, 0, sizeof *f);
  f->id = CAN_ID_TELEM_BASE + node; f->len = 16;
  cx_put_f32(f->data, t->omega);
  cx_put_u16(f->data + 4, (uint16_t)(t->angle14 & 0x3FFFu));
  cx_put_i16(f->data + 6, cx_f2i16(t->iq, 100.0f));
  cx_put_u16(f->data + 8, cx_f2u16(t->vbus, 100.0f));
  cx_put_i16(f->data + 10, cx_f2i16(t->ibus, 100.0f));
  const float tc = cx_clampf(t->temp_c + 40.0f, 0.0f, 255.0f);
  f->data[12] = (uint8_t)(tc + 0.5f); f->data[13] = t->state; f->data[14] = t->seq_echo; f->data[15] = t->fault_bits;
  return true;
}
bool can_unpack_telem(const cx_can_frame *f, uint8_t node, esc_telem *t) {
  if (f->id != CAN_ID_TELEM_BASE + node || f->len != 16) return false;
  t->omega = cx_get_f32(f->data);
  if (!cx_isfinite(t->omega)) return false;
  t->angle14 = (uint16_t)(cx_get_u16(f->data + 4) & 0x3FFFu);
  t->iq = (float)cx_get_i16(f->data + 6) * 0.01f;
  t->vbus = (float)cx_get_u16(f->data + 8) * 0.01f;
  t->ibus = (float)cx_get_i16(f->data + 10) * 0.01f;
  t->temp_c = (float)f->data[12] - 40.0f;
  t->state = f->data[13]; t->seq_echo = f->data[14]; t->fault_bits = f->data[15];
  return true;
}
void can_pack_stop(cx_can_frame *f) { memset(f, 0, sizeof *f); f->id = CAN_ID_STOP; f->len = 1; f->data[0] = 0xA5; }
bool can_is_stop(const cx_can_frame *f) { return f->id == CAN_ID_STOP && f->len == 1 && f->data[0] == 0xA5; }
