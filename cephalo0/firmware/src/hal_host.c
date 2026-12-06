/* Host implementation of the HAL: simulated peripherals.  Everything is deterministic: time only moves in hal_host_advance(). */
#ifdef CX_HOST_BUILD
#include <string.h>
#include "cx/cx_hal.h"

void hal_host_init(hal_t *h) {
  memset(h, 0, sizeof *h);
  memset(h->flash, 0xFF, sizeof h->flash);
  for (int u = 0; u < CX_MAX_UART; ++u) { h->uart[u].byte_us = 10; h->uart[u].dir_tx = true; }
  h->imu_present = true; h->baro_present = true; h->bms_present = true; h->imu_reg[0x4F] = 0x06u; h->imu_reg[0x50] = 0x06u;       /* reset values of GYRO_CONFIG0 and ACCEL_CONFIG0 [web] */
  h->imu_acc[2] = 9.81f; h->imu_temp_c = 30.0f;
  h->baro_raw_press = 0x400000u; h->baro_raw_temp = 0x400000u;
  h->bms_stack_cV = 3300; h->bms_cur_cA = 0;
}

void hal_host_advance(hal_t *h, uint32_t dt_us) {
  h->now_us += dt_us;
  for (int u = 0; u < CX_MAX_UART; ++u) {
    cx_host_uart *p = &h->uart[u];
    p->credit_us += dt_us;
    while (p->txh != p->txt && p->credit_us >= p->byte_us) {
      p->credit_us -= p->byte_us;
      const uint8_t b = p->tx[p->txt]; p->txt = (uint16_t)((p->txt + 1u) % 1024u);
      const uint16_t nh = (uint16_t)((p->wh + 1u) % 1024u);
      if (nh != p->wt) { p->wire[p->wh] = b; p->wh = nh; p->tx_bytes++; }
      if (p->flags & CX_UART_ECHO) {                  /* the RX pin hears the TX pin */
        const uint16_t nr = (uint16_t)((p->rxh + 1u) % 1024u);
        if (nr != p->rxt) { p->rx[p->rxh] = b; p->rxh = nr; } else p->rx_overrun++;
      }
    }
    if (p->txh == p->txt) p->credit_us = 0;           /* idle: credit does not build up */
  }
  /* TIM1 break: FAULT_N low (pin FAULT_BRK) latches the flag and forces the outputs off in hardware (see hal_pwm_*) */
}

uint32_t hal_time_us(hal_t *h) { return (uint32_t)h->now_us; }
void hal_gpio_write(hal_t *h, uint8_t pin, bool level) { if (pin < CX_MAX_GPIO) { h->gpio_out[pin] = level; h->gpio_writes++; } }
bool hal_gpio_read(hal_t *h, uint8_t pin) { return pin < CX_MAX_GPIO ? h->gpio_in[pin] != 0 : false; }

void hal_uart_open(hal_t *h, uint8_t u, uint32_t baud, uint32_t flags) {
  if (u >= CX_MAX_UART) return;
  cx_host_uart *p = &h->uart[u];
  p->byte_us = baud ? (10000000u + baud / 2u) / baud : 10u;   /* 10 bits per byte, 8N1 */
  if (p->byte_us == 0) p->byte_us = 1;
  p->flags = flags; p->dir_tx = !(flags & CX_UART_DE_SOFT);
}
uint16_t hal_uart_write(hal_t *h, uint8_t u, const uint8_t *d, uint16_t n) {
  if (u >= CX_MAX_UART) return 0;
  cx_host_uart *p = &h->uart[u];
  if (!p->dir_tx) { p->dropped_no_de += n; return n; }       /* the transceiver is not driving: the bytes never reach the wire (the firmware thinks they went) */
  uint16_t k = 0;
  while (k < n) {
    const uint16_t nh = (uint16_t)((p->txh + 1u) % 1024u);
    if (nh == p->txt) { p->dropped_full += (uint32_t)(n - k); break; }
    p->tx[p->txh] = d[k++]; p->txh = nh;
  }
  return k;
}
uint16_t hal_uart_read(hal_t *h, uint8_t u, uint8_t *d, uint16_t max) {
  if (u >= CX_MAX_UART) return 0;
  cx_host_uart *p = &h->uart[u];
  uint16_t k = 0;
  while (k < max && p->rxt != p->rxh) { d[k++] = p->rx[p->rxt]; p->rxt = (uint16_t)((p->rxt + 1u) % 1024u); }
  return k;
}
bool hal_uart_tx_idle(hal_t *h, uint8_t u) { return u < CX_MAX_UART ? h->uart[u].txh == h->uart[u].txt : true; }
void hal_uart_set_dir(hal_t *h, uint8_t u, bool tx) { if (u < CX_MAX_UART) h->uart[u].dir_tx = tx; }

bool hal_can_send(hal_t *h, uint8_t bus, const cx_can_frame *f) {
  if (bus >= CX_MAX_CAN || h->can_bus_off[bus]) return false;
  const uint8_t nh = (uint8_t)((h->can_txh[bus] + 1u) % 16u);
  if (nh == h->can_txt[bus]) { h->can_dropped++; return false; }
  h->can_tx[bus][h->can_txh[bus]] = *f; h->can_txh[bus] = nh; return true;
}
bool hal_can_recv(hal_t *h, uint8_t bus, cx_can_frame *f) {
  if (bus >= CX_MAX_CAN || h->can_rxt[bus] == h->can_rxh[bus]) return false;
  *f = h->can_rx[bus][h->can_rxt[bus]]; h->can_rxt[bus] = (uint8_t)((h->can_rxt[bus] + 1u) % 16u); return true;
}

void hal_servo_pulse_us(hal_t *h, uint8_t ch, uint16_t us) { if (ch < 2u) { h->servo_us[ch] = us; h->servo_updates++; } }
void hal_pwm_set(hal_t *h, uint16_t a, uint16_t b, uint16_t c) { h->pwm[0] = a; h->pwm[1] = b; h->pwm[2] = c; h->pwm_updates++; }
void hal_pwm_enable(hal_t *h, bool en) {
  h->pwm_req = en;
  /* TIM1 break input (FAULT_N low) holds the outputs off and latches BIF; MOE can only be set again once the input is high */
  if (!h->gpio_in[CXP_ESC_FAULT_BRK]) { h->brk_flag = true; h->pwm_en_eff = false; }
  else h->pwm_en_eff = en && !h->brk_flag;
}
bool hal_pwm_break_flag(hal_t *h) {
  if (!h->gpio_in[CXP_ESC_FAULT_BRK]) { h->brk_flag = true; h->pwm_en_eff = false; }
  return h->brk_flag;
}
void hal_pwm_break_clear(hal_t *h) { if (h->gpio_in[CXP_ESC_FAULT_BRK]) h->brk_flag = false; }
bool hal_pwm_output_enabled(hal_t *h) {
  if (!h->gpio_in[CXP_ESC_FAULT_BRK]) { h->brk_flag = true; h->pwm_en_eff = false; }
  return h->pwm_en_eff;
}

uint16_t hal_adc_read(hal_t *h, uint8_t ch) { return ch < CX_MAX_ADC ? h->adc[ch] : 0; }
void hal_esc_sample(hal_t *h, cx_esc_raw *out) { *out = h->esc; h->esc.index_edge = false; }

/* ICM-42688-P class IMU mock with a register file [web: WHO_AM_I 0x75 = 0x47, PWR_MGMT0 0x4E, GYRO_CONFIG0 0x4F, ACCEL_CONFIG0 0x50 with reset value 0x06, DEVICE_CONFIG 0x11; see RECALL_LOG.md].
   Bit 7 of the first byte = read.  Burst from 0x1D: temp(2) accel(6) gyro(6) big endian [recall].  The data registers read zero until PWR_MGMT0 turns gyro and accel on (low noise, 0x0F), like the chip.
   FS_SEL (bits 7:5 of the two config registers [recall]) halves the full scale per step: LSB per unit doubles. */
static bool imu_mock(hal_t *h, const uint8_t *tx, uint8_t *rx, uint16_t n) {
  if (!h->imu_present) return false;
  memset(rx, 0, n);
  const uint8_t reg = (uint8_t)(tx[0] & 0x7Fu);
  if (!(tx[0] & 0x80u)) {                                                     /* a write: one or more bytes, the address increments */
    for (uint16_t k = 1; k < n; ++k) h->imu_reg[(uint8_t)((reg + k - 1u) & 0x7Fu)] = tx[k];
    h->imu_writes++;
    if (reg == 0x11u && (tx[1] & 1u)) { memset(h->imu_reg, 0, sizeof h->imu_reg); h->imu_reg[0x4F] = 0x06u; h->imu_reg[0x50] = 0x06u; }   /* soft reset: registers back to the reset values */
    return true;
  }
  if (reg == 0x75u && n >= 2) { rx[1] = 0x47u; return true; }
  if (reg == 0x1Du && n >= 15) {
    h->imu_reads++;
    if ((h->imu_reg[0x4E] & 0x0Fu) != 0x0Fu) return true;                      /* sensors off */
    const float gs = (float)(1u << ((h->imu_reg[0x4F] >> 5) & 7u)), as = (float)(1u << ((h->imu_reg[0x50] >> 5) & 7u));
    const int16_t t = (int16_t)((h->imu_temp_c - 25.0f) * 132.48f);     /* [recall] 132.48 LSB per degC, 25 degC offset */
    rx[1] = (uint8_t)((uint16_t)t >> 8); rx[2] = (uint8_t)t;
    for (int i = 0; i < 3; ++i) {
      float a = h->imu_acc[i] / 9.80665f * 2048.0f * as; a = a > 32767.0f ? 32767.0f : (a < -32768.0f ? -32768.0f : a);
      float g = h->imu_gyr[i] * 57.29578f * 16.4f * gs; g = g > 32767.0f ? 32767.0f : (g < -32768.0f ? -32768.0f : g);
      const int16_t ai = (int16_t)a, gi = (int16_t)g;
      rx[3 + 2 * i] = (uint8_t)((uint16_t)ai >> 8); rx[4 + 2 * i] = (uint8_t)ai;
      rx[9 + 2 * i] = (uint8_t)((uint16_t)gi >> 8); rx[10 + 2 * i] = (uint8_t)gi;
    }
    return true;
  }
  for (uint16_t k = 1; k < n; ++k) rx[k] = h->imu_reg[(reg + k - 1u) & 0x7Fu];   /* any other register reads back what was written */
  return true;
}
/* PMW3901 class optical flow mock [web: Product_ID 0x00 = 0x49, Inverse_Product_ID 0x5F = 0xB6, Power_Up_Reset 0x3A (write 0x5A), Motion_Burst 0x16, Delta_X_L 0x03, write = address | 0x80].
   Motion burst layout [recall]: motion, observation, dx_l, dx_h, dy_l, dy_h, squal, raw_sum, raw_max, raw_min, shutter_u, shutter_l. */
static bool flow_mock(hal_t *h, const uint8_t *tx, uint8_t *rx, uint16_t n) {
  if (!h->flow_present) return false;
  memset(rx, 0, n);
  const uint8_t reg = (uint8_t)(tx[0] & 0x7Fu);
  if (tx[0] & 0x80u) {                                                         /* write */
    for (uint16_t k = 1; k < n; ++k) h->flow_reg[(reg + k - 1u) & 0x7Fu] = tx[k];
    h->flow_writes++; if (reg == 0x3Au && n >= 2 && tx[1] == 0x5Au) h->flow_reg[0x3A] = 0;
    return true;
  }
  h->flow_reads++;
  if (reg == 0x00u && n >= 2) { rx[1] = 0x49u; return true; }
  if (reg == 0x5Fu && n >= 2) { rx[1] = 0xB6u; return true; }
  if (reg == 0x16u && n >= 13) {
    rx[1] = (h->flow_dx || h->flow_dy) ? 0x80u : 0u;                          /* motion flag */
    rx[3] = (uint8_t)h->flow_dx; rx[4] = (uint8_t)((uint16_t)h->flow_dx >> 8); rx[5] = (uint8_t)h->flow_dy; rx[6] = (uint8_t)((uint16_t)h->flow_dy >> 8); rx[7] = h->flow_squal;
    h->flow_dx = 0; h->flow_dy = 0;                                           /* the burst read clears the accumulated motion */
    return true;
  }
  for (uint16_t k = 1; k < n; ++k) rx[k] = h->flow_reg[(reg + k - 1u) & 0x7Fu];
  return true;
}
bool hal_spi_xfer(hal_t *h, uint8_t dev, const uint8_t *tx, uint8_t *rx, uint16_t n) {
  if (n == 0) return false;
  if (dev == CX_SPI_FC_IMU1) return imu_mock(h, tx, rx, n);
  if (dev == CX_SPI_SB_FLOW) return flow_mock(h, tx, rx, n);
  return false;
}
void hal_delay_us(hal_t *h, uint32_t us) { h->now_us += us; }                 /* host: simulated time moves, nothing else runs meanwhile */
bool hal_i2c_read(hal_t *h, uint8_t bus, uint8_t addr7, uint8_t reg, uint8_t *d, uint16_t n) {
  memset(d, 0, n);
  if (bus == CX_I2C_FC_BARO && addr7 == 0x76u && h->baro_present) {
    if (reg == 0x00u && n >= 1) { d[0] = 0x50u; return true; }                 /* chip id [recall BMP388 class] */
    if (reg == 0x04u && n >= 6) {                                              /* data registers: press(3) temp(3) */
      d[0] = (uint8_t)h->baro_raw_press; d[1] = (uint8_t)(h->baro_raw_press >> 8); d[2] = (uint8_t)(h->baro_raw_press >> 16);
      d[3] = (uint8_t)h->baro_raw_temp; d[4] = (uint8_t)(h->baro_raw_temp >> 8); d[5] = (uint8_t)(h->baro_raw_temp >> 16); return true; }
    return true;
  }
  if (bus == CX_I2C_FC_BMS && addr7 == 0x08u && h->bms_present) {
    if (reg == 0x34u && n >= 2) { d[0] = (uint8_t)h->bms_stack_cV; d[1] = (uint8_t)(h->bms_stack_cV >> 8); return true; }   /* stack voltage, 10 mV units [recall] */
    if (reg == 0x3Au && n >= 2) { d[0] = (uint8_t)h->bms_cur_cA; d[1] = (uint8_t)(h->bms_cur_cA >> 8); return true; }       /* current, 10 mA units [recall] */
    return true;
  }
  return false;
}
bool hal_i2c_write(hal_t *h, uint8_t bus, uint8_t addr7, uint8_t reg, const uint8_t *d, uint16_t n) {
  (void)h; (void)reg; (void)d; (void)n;
  return (bus == CX_I2C_FC_BARO && addr7 == 0x76u) || (bus == CX_I2C_FC_BMS && addr7 == 0x08u);
}
/* VL53L1X class range sensor mock, 16 bit register index [recall; model id register 0x010F = 0xEACC, SYSTEM__MODE_START 0x0087, FIRMWARE__SYSTEM_STATUS 0x00E5, GPIO__TIO_HV_STATUS 0x0031 bit 0 = data ready (active low in the
   default polarity: 'ready' reads 0 [recall]), SYSTEM__INTERRUPT_CLEAR 0x0086, RESULT__RANGE_STATUS 0x0089, final range 0x0096 (mm, big endian)].  The mock keeps the 'ready' as bit0 = 0 like the part. */
bool hal_i2c_read16(hal_t *h, uint8_t bus, uint8_t addr7, uint16_t reg, uint8_t *d, uint16_t n) {
  memset(d, 0, n);
  if (bus != CX_I2C_SB_TOF || addr7 != 0x29u || !h->tof_present) return false;
  h->tof_reads++;
  if (reg == 0x010Fu && n >= 2) { d[0] = 0xEAu; d[1] = 0xCCu; return true; }
  if (reg == 0x00E5u && n >= 1) { d[0] = 0x03u; return true; }                 /* booted */
  if (reg == 0x0031u && n >= 1) { d[0] = (uint8_t)((h->tof_ranging && h->tof_status != 0xFFu) ? 0u : 1u); return true; }
  if (reg == 0x0089u && n >= 1) { d[0] = h->tof_status == 0xFFu ? 0u : h->tof_status; return true; }
  if (reg == 0x0096u && n >= 2) { d[0] = (uint8_t)(h->tof_range_mm >> 8); d[1] = (uint8_t)h->tof_range_mm; return true; }
  return true;
}
bool hal_i2c_write16(hal_t *h, uint8_t bus, uint8_t addr7, uint16_t reg, const uint8_t *d, uint16_t n) {
  if (bus != CX_I2C_SB_TOF || addr7 != 0x29u || !h->tof_present) return false;
  if (reg == 0x0087u && n >= 1) h->tof_ranging = d[0] != 0;                      /* start / stop ranging */
  if (reg == 0x0086u) h->tof_clears++;
  return true;
}
bool hal_capture_take(hal_t *h, uint8_t ch, uint32_t *stamp_us) {
  if (ch >= 4 || !h->cap_new[ch]) return false;
  h->cap_new[ch] = false; *stamp_us = h->cap_us[ch]; return true;
}

bool hal_flash_read(hal_t *h, uint32_t off, void *d, uint32_t n) {
  if (off + n > sizeof h->flash || h->flash_fail) return false;
  memcpy(d, h->flash + off, n); return true;
}
bool hal_flash_erase_page(hal_t *h, uint32_t page) {
  if (((uint64_t)page + 1u) * CX_FLASH_PAGE > sizeof h->flash || h->flash_fail) return false;
  memset(h->flash + (size_t)page * CX_FLASH_PAGE, 0xFF, CX_FLASH_PAGE); h->flash_erases++; return true;
}
bool hal_flash_write(hal_t *h, uint32_t off, const void *d, uint32_t n) {
  if ((off & 7u) || (n & 7u) || off + n > sizeof h->flash || h->flash_fail) return false;
  const uint8_t *s = (const uint8_t *)d;
  for (uint32_t i = 0; i < n; ++i) { if (h->flash[off + i] != 0xFFu && s[i] != h->flash[off + i]) { /* programming a non-erased cell: bits can only go 1 -> 0 */ } h->flash[off + i] = (uint8_t)(h->flash[off + i] & s[i]); }
  h->flash_writes++; return true;
}
void hal_wdg_kick(hal_t *h) { h->wdg_kicks++; h->wdg_last_kick_us = (uint32_t)h->now_us; }
uint8_t hal_reset_cause(hal_t *h) { return h->reset_cause; }
#endif
