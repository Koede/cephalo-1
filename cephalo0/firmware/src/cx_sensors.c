#include <string.h>
#include "cx/cx_sensors.h"
#include "cx/cx_crc.h"

static bool imu_wr(hal_t *h, uint8_t dev, uint8_t reg, uint8_t v) { uint8_t tx[2] = { (uint8_t)(reg & 0x7Fu), v }, rx[2]; return hal_spi_xfer(h, dev, tx, rx, 2); }
static bool imu_rd(hal_t *h, uint8_t dev, uint8_t reg, uint8_t *v) { uint8_t tx[2] = { (uint8_t)(0x80u | reg), 0 }, rx[2]; if (!hal_spi_xfer(h, dev, tx, rx, 2)) return false; *v = rx[1]; return true; }
bool imu_init_dev(hal_t *h, uint8_t dev, uint8_t odr_code) {
  uint8_t id = 0, v = 0;
  if (!imu_rd(h, dev, IMU_REG_WHO_AM_I, &id) || id != 0x47u) return false;                       /* WHO_AM_I of the ICM-42688-P [web] */
  if (!imu_wr(h, dev, IMU_REG_DEVICE_CONFIG, 0x01u)) return false;                               /* soft reset [web: ARK driver guide] */
  hal_delay_us(h, 1000u);                                                                       /* [recall] 1 ms after the reset */
  if (!imu_wr(h, dev, IMU_REG_PWR_MGMT0, 0x0Fu)) return false;                                  /* gyro and accel low noise [recall: bits 3:2 and 1:0 = 11] */
  hal_delay_us(h, 300u);                                                                        /* [recall] no register write within 200 us of PWR_MGMT0 */
  if (!imu_wr(h, dev, IMU_REG_GYRO_CONFIG0, (uint8_t)(odr_code & 0x0Fu))) return false;         /* FS_SEL 0 = +-2000 dps [recall], ODR code in bits 3:0 */
  if (!imu_wr(h, dev, IMU_REG_ACCEL_CONFIG0, (uint8_t)(odr_code & 0x0Fu))) return false;        /* FS_SEL 0 = +-16 g [recall] */
  if (!imu_rd(h, dev, IMU_REG_PWR_MGMT0, &v) || (v & 0x0Fu) != 0x0Fu) return false;             /* read back */
  if (!imu_rd(h, dev, IMU_REG_GYRO_CONFIG0, &v) || (v & 0xEFu) != (odr_code & 0x0Fu)) return false;
  return true;
}
bool imu_init(hal_t *h) { return imu_init_dev(h, CX_SPI_FC_IMU1, 4u); }
bool imu_read_dev(hal_t *h, uint8_t dev, imu_sample *s) {
  uint8_t tx[15] = {0}, rx[15]; tx[0] = 0x80u | IMU_REG_TEMP_DATA1;
  if (!hal_spi_xfer(h, dev, tx, rx, 15)) return false;
  s->temp_c = 25.0f + (float)(int16_t)(((uint16_t)rx[1] << 8) | rx[2]) / 132.48f;
  for (int i = 0; i < 3; ++i) {
    s->acc[i] = (float)(int16_t)(((uint16_t)rx[3 + 2 * i] << 8) | rx[4 + 2 * i]) / 2048.0f * 9.80665f;
    s->gyr[i] = (float)(int16_t)(((uint16_t)rx[9 + 2 * i] << 8) | rx[10 + 2 * i]) / 16.4f * 0.01745329252f;
  }
  return true;
}
bool imu_read(hal_t *h, imu_sample *s) { return imu_read_dev(h, CX_SPI_FC_IMU1, s); }
bool baro_init(hal_t *h) { uint8_t id = 0; return hal_i2c_read(h, CX_I2C_FC_BARO, 0x76u, 0x00u, &id, 1) && id == 0x50u; }
bool baro_read(hal_t *h, uint32_t *p, uint32_t *t) {
  uint8_t d[6]; if (!hal_i2c_read(h, CX_I2C_FC_BARO, 0x76u, 0x04u, d, 6)) return false;
  *p = (uint32_t)d[0] | ((uint32_t)d[1] << 8) | ((uint32_t)d[2] << 16); *t = (uint32_t)d[3] | ((uint32_t)d[4] << 8) | ((uint32_t)d[5] << 16); return true;
}
bool bms_read(hal_t *h, float *v, float *a) {
  uint8_t d[2];
  if (!hal_i2c_read(h, CX_I2C_FC_BMS, 0x08u, 0x34u, d, 2)) { return false; }
  *v = (float)cx_get_u16(d) * 0.01f;
  if (!hal_i2c_read(h, CX_I2C_FC_BMS, 0x08u, 0x3Au, d, 2)) { return false; }
  *a = (float)cx_get_i16(d) * 0.01f;
  return true;
}
float fc_vbus(hal_t *h) { return (float)hal_adc_read(h, CXP_FC_ADC_VBUS) * 0.0088623046875f; }
float fc_iin(hal_t *h) { return ((float)hal_adc_read(h, CXP_FC_ADC_IIN) - 2048.0f) * 0.008056640625f; }

size_t sens_payload(uint8_t *pl, uint8_t seq, const sens_pkt *p) {
  pl[0] = seq; size_t k = 1;
  for (int i = 0; i < 3; ++i) { cx_put_f32(pl + k, p->gyro[i]); k += 4; }
  for (int i = 0; i < 3; ++i) { cx_put_f32(pl + k, p->acc[i]); k += 4; }
  cx_put_f32(pl + k, p->flow[0]); k += 4; cx_put_f32(pl + k, p->flow[1]); k += 4;
  pl[k++] = p->quality; cx_put_f32(pl + k, p->range); k += 4; pl[k++] = p->valid; cx_put_u32(pl + k, p->t_us); k += 4;
  return k;
}
size_t sens_pack(uint8_t *out, size_t cap, const sens_pkt *p) { uint8_t pl[SENS_PAYLOAD_LEN]; const size_t k = sens_payload(pl, 0, p); return ring_encode(out, cap, RING_ADDR_SENSOR, RING_CMD_SENSOR_STREAM, pl, (uint8_t)k); }
void sens_rx_init(sens_rx *s, hal_t *h, uint8_t uart) { memset(s, 0, sizeof *s); s->h = h; s->uart = uart; ring_parser_init(&s->p); hal_uart_open(h, uart, 1000000u, CX_UART_DE_SOFT); }
void sens_rx_poll(sens_rx *s) {
  uint8_t b; const uint32_t now = hal_time_us(s->h);
  while (hal_uart_read(s->h, s->uart, &b, 1)) {
    if (!ring_parser_feed(&s->p, b, now, &s->f)) continue;
    if (s->f.addr != RING_ADDR_SENSOR || s->f.cmd != RING_CMD_SENSOR_STREAM || s->f.len != 43) { s->n_bad++; continue; }
    const uint8_t *q = s->f.payload + 1; sens_pkt *o = &s->last;
    for (int i = 0; i < 3; ++i) { o->gyro[i] = cx_get_f32(q); q += 4; }
    for (int i = 0; i < 3; ++i) { o->acc[i] = cx_get_f32(q); q += 4; }
    o->flow[0] = cx_get_f32(q); q += 4; o->flow[1] = cx_get_f32(q); q += 4; o->quality = *q++; o->range = cx_get_f32(q); q += 4; o->valid = *q++; o->t_us = cx_get_u32(q);
    s->fresh = true; s->n_ok++; s->last_us = now;
  }
}

void radio_init(radio_rx *r, hal_t *h, uint8_t uart) { memset(r, 0, sizeof *r); r->h = h; r->uart = uart; hal_uart_open(h, uart, 420000u, 0); }
void radio_poll(radio_rx *r) {
  uint8_t b; const uint32_t now = hal_time_us(r->h);
  while (hal_uart_read(r->h, r->uart, &b, 1)) {
    if (r->n == 0 && b != 0xC8u) continue;
    r->buf[r->n++] = b;
    if (r->n >= 2 && r->buf[1] != 24u) { r->n = 0; r->n_bad++; continue; }              /* len = type + 22 + crc */
    if (r->n == 26) {
      r->n = 0;
      if (r->buf[2] != 0x16u || cx_crc8_d5(r->buf + 2, 23) != r->buf[25]) { r->n_bad++; continue; }
      uint32_t acc = 0; int bits = 0, k = 0;
      for (int i = 0; i < 22 && k < 16; ++i) { acc |= (uint32_t)r->buf[3 + i] << bits; bits += 8; while (bits >= 11 && k < 16) { r->ch[k++] = (uint16_t)(acc & 0x7FFu); acc >>= 11; bits -= 11; } }
      r->fresh = true; r->n_ok++; r->last_us = now;
    }
  }
}
size_t radio_pack(uint8_t *out, const uint16_t ch[16]) {
  out[0] = 0xC8u; out[1] = 24u; out[2] = 0x16u;
  uint32_t acc = 0; int bits = 0; size_t k = 3;
  for (int i = 0; i < 16; ++i) { acc |= (uint32_t)(ch[i] & 0x7FFu) << bits; bits += 11; while (bits >= 8) { out[k++] = (uint8_t)(acc & 0xFFu); acc >>= 8; bits -= 8; } }
  if (bits) out[k++] = (uint8_t)(acc & 0xFFu);
  out[25] = cx_crc8_d5(out + 2, 23); return 26;
}
