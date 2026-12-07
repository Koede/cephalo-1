/* Thin sensor drivers for the flight MCU.  Each one talks to the HAL only (spi, i2c, uart), so a mock behind the HAL or the real chip look the same.
   Register maps are [recall] of an ICM-42688-P class IMU, a BMP388 class barometer and a BQ76952 class BMS monitor: no datasheet was read.  The sensor-board stream is [assumed] in hw_interface.json. */
#pragma once
#include "cx_hal.h"
#include "cx_ring.h"
typedef struct { float acc[3], gyr[3], temp_c; } imu_sample;          /* m/s^2, rad/s */
/* ICM-42688-P class IMU.  imu_init: WHO_AM_I, soft reset, gyro and accel on in low noise mode, +-2000 dps and +-16 g, output rate odr_code (4 = 4 kHz, 5 = 2 kHz, 6 = 1 kHz [recall: ODR table, reset value 6 = 1 kHz [web]]).
   Firmware 0.1 only read WHO_AM_I and never turned the sensors on: a real chip would have returned zeros. */
enum { IMU_REG_DEVICE_CONFIG = 0x11, IMU_REG_TEMP_DATA1 = 0x1D, IMU_REG_PWR_MGMT0 = 0x4E, IMU_REG_GYRO_CONFIG0 = 0x4F, IMU_REG_ACCEL_CONFIG0 = 0x50, IMU_REG_WHO_AM_I = 0x75 };   /* [web] */
bool imu_init_dev(hal_t *h, uint8_t spi_dev, uint8_t odr_code);
bool imu_read_dev(hal_t *h, uint8_t spi_dev, imu_sample *s);
bool imu_init(hal_t *h);                                                /* the flight board IMU (SPI dev CX_SPI_FC_IMU1) at 4 kHz */
bool imu_read(hal_t *h, imu_sample *s);
bool baro_init(hal_t *h);
bool baro_read(hal_t *h, uint32_t *raw_press, uint32_t *raw_temp);      /* raw counts: calibration coefficients come from the NVM of the real chip and are not modelled */
bool bms_read(hal_t *h, float *pack_v, float *current_a);
float fc_vbus(hal_t *h);                                                /* ADC_VBUS: code x 0.0088623046875 [repo hw_interface.json analog_scaling_flight] */
float fc_iin(hal_t *h);                                                 /* ADC_IIN: (code - 2048) x 0.008056640625 */

/* sensor board packet (ring frame addr 49, cmd 0x10), payload 42 bytes after the seq byte: gyro2 3 f32, accel2 3 f32, flow vx vy f32, quality u8, range f32, valid u8, time u32 */
typedef struct { float gyro[3], acc[3], flow[2], range; uint8_t quality, valid; uint32_t t_us; } sens_pkt;
enum { SENS_V_GYRO = 1, SENS_V_ACC = 2, SENS_V_FLOW = 4, SENS_V_RANGE = 8, SENS_V_FLOW_HW = 16, SENS_V_TOF_HW = 32 };   /* bits 4 and 5 (stage 7, D9): the flow sensor and the ToF ranger answered at boot (hardware present), not valid at this moment: the range is invalid in the launch cup by design */
typedef struct { ring_parser p; ring_frame f; sens_pkt last; bool fresh; uint32_t n_ok, n_bad; uint32_t last_us; hal_t *h; uint8_t uart; } sens_rx;
void sens_rx_init(sens_rx *s, hal_t *h, uint8_t uart);
void sens_rx_poll(sens_rx *s);
#define SENS_PAYLOAD_LEN 43                                                   /* seq byte + 42 bytes */
size_t sens_payload(uint8_t *pl, uint8_t seq, const sens_pkt *p);          /* the payload of one stream frame: seq (counts frames, lets the flight side see losses) then the fields; returns SENS_PAYLOAD_LEN */
size_t sens_pack(uint8_t *out, size_t cap, const sens_pkt *p);            /* the sensor board side, used by the harness and the tests */

/* radio: CRSF-like frame: 0xC8, len, type 0x16, 22 bytes of 16 channels x 11 bits, crc8 (poly 0xD5) over type and payload [recall] */
typedef struct { uint16_t ch[16]; bool fresh; uint32_t last_us, n_ok, n_bad; uint8_t buf[32]; uint8_t n; hal_t *h; uint8_t uart; } radio_rx;
void radio_init(radio_rx *r, hal_t *h, uint8_t uart);
void radio_poll(radio_rx *r);
size_t radio_pack(uint8_t *out, const uint16_t ch[16]);
