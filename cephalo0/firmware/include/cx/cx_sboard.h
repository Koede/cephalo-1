/* Sensor-board MCU firmware (STM32G031K8, Cortex-M0+, 64 KB flash, 8 KB RAM): a second IMU (SPI1), an optical flow sensor (SPI2), a time-of-flight range sensor (I2C1) and the RS-485 link to the flight board
   (USART1, ring address 49 = 0x31).  It sends the SENSOR_STREAM packet of hw_interface.json sensor_board_link once per millisecond and answers STATUS and SENSOR_STREAM (on/off) requests.
   Thin on purpose: every register access goes through the HAL, so the host tests run it against the register-file mocks of hal_host.c.  UNTESTED ON SILICON: no sensor chip was ever connected to this code.
   Provenance of the register numbers: [web] where RECALL_LOG.md says so, otherwise [recall]; the vendor start-up tables of the flow sensor and of the range sensor are NOT included (see 'not included' below). */
#pragma once
#include "cx_hal.h"
#include "cx_sched.h"
#include "cx_ring.h"
#include "cx_sensors.h"

enum { SB_F_IMU_OK = 1, SB_F_FLOW_OK = 2, SB_F_TOF_OK = 4, SB_F_STREAM_ON = 8 };
typedef struct {
  float flow_rad_per_count;       /* PMW3901 class: field of view 42 deg over 35 pixels = 0.0209 rad per count of the burst registers [assumed: the datasheet gives counts per metre at a height, not this]  */
  uint8_t squal_min;              /* flow quality (surface quality register) below this invalidates the velocity [assumed 30] */
  float range_max_m;              /* VL53L1X class short distance mode [recall]: 1.3 m in bright light, 4 m in the dark; the sensor sees the floor from 0.5 m to a few metres of hover */
  uint8_t imu_odr_code;           /* 5 = 2 kHz: the stream is 1 kHz, the IMU is polled, not interrupt driven */
  bool tof_ready_level;           /* level of GPIO__TIO_HV_STATUS bit 0 that means 'new data' [assumed: 0 with the default interrupt polarity] */
  float axis_sign[2];             /* sign of the flow axes against the body x and y [assumed +1] */
} sb_cfg;
typedef struct {
  hal_t hal;                      /* first member */
  sb_cfg cfg; cx_task tasks[4]; ring_slave link;
  uint8_t flags; bool stream_on;
  sens_pkt pkt;                   /* latest values: gyro and accel every ms, flow every 20 ms, range every 33 ms */
  float flow_acc[2]; uint32_t flow_acc_us;         /* counts accumulated since the last 50 Hz update */
  float range_m, cos_tilt; bool range_valid;
  uint32_t n_tx, n_tx_skipped, n_imu_fail, n_imu_ok, n_flow, n_flow_bad, n_tof, n_tof_bad, n_cmd; uint8_t imu_fail_run; uint32_t t_init_us;
} sboard_t;
void sb_default_cfg(sb_cfg *c);
void sb_init(sboard_t *s, const sb_cfg *c);
void sb_step(sboard_t *s, uint32_t dt_us);          /* host: advance time, run due tasks.  Target: the main loop calls it with 0 */
void sb_task_imu(void *s);                          /* 1 kHz: read IMU2, send the stream packet */
void sb_task_flow(void *s);                         /* 50 Hz */
void sb_task_range(void *s);                        /* 30 Hz */
void sb_task_link(void *s);                         /* 10 kHz: request parser */
/* flow sensor driver (PMW3901 class) */
enum { FLOW_REG_PRODUCT_ID = 0x00, FLOW_REG_MOTION_BURST = 0x16, FLOW_REG_POWER_UP_RESET = 0x3A, FLOW_REG_INV_PRODUCT_ID = 0x5F };   /* [web] */
bool flow_init(hal_t *h);                           /* product id and inverse id, power-up reset.  NOT INCLUDED: the vendor 'performance optimisation' register list, which the part needs for good tracking */
bool flow_read(hal_t *h, int16_t *dx, int16_t *dy, uint8_t *squal);
/* range sensor driver (VL53L1X class, 16 bit register index) */
enum { TOF_REG_MODEL_ID = 0x010F, TOF_REG_FW_STATUS = 0x00E5, TOF_REG_MODE_START = 0x0087, TOF_REG_INT_CLEAR = 0x0086, TOF_REG_HV_STATUS = 0x0031, TOF_REG_RANGE_STATUS = 0x0089, TOF_REG_RANGE_MM = 0x0096 };   /* [recall] */
bool tof_init(hal_t *h);                            /* model id, boot wait, start back-to-back ranging.  NOT INCLUDED: the 91 byte default configuration block of the vendor API */
bool tof_read(hal_t *h, bool ready_level, uint16_t *mm, uint8_t *status);   /* false when no new data; clears the interrupt after a read */
/* the physics of the two derived values, pure functions (tests) */
float sb_range_agl(float range_m, const float acc[3]);                       /* tilt-corrected height: range x cos(tilt of the sensor axis), from the accelerometer */
void sb_flow_velocity(const sb_cfg *c, const float counts[2], float dt_s, const float gyro[3], float height_m, float v[2]);   /* rotation-compensated velocity (m/s) */
