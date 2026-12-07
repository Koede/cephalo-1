/* Cephalo-0 hardware abstraction layer.  One small C interface per peripheral class: time, gpio, uart, can, pwm, adc, spi, i2c, capture, flash, watchdog.
   Two implementations with the same signatures:
     src/hal_host.c            host build (CX_HOST_BUILD): simulated peripherals, filled in by tests and by the co-simulation harness.  Deterministic.
     targets/stm32/hal_stm32.c target build: register level, UNTESTED ON SILICON.
   Every function takes the per-instance context h, so that two ESCs or two rotor MCUs can run in one host process.  On the target h is a dummy. */
#pragma once
#include "cx_types.h"
#include "pins_gen.h"

#define CX_MAX_UART 8
#define CX_MAX_CAN 2
#define CX_MAX_GPIO 96
#define CX_MAX_ADC 96
#define CX_CAN_MAX_DATA 64
#define CX_FLASH_PAGE 2048u        /* [recall] STM32G4 and G0 pages are 2 KB */

/* logical peripheral ids per role */
enum { CX_UART_FC_RING_A = 0, CX_UART_FC_RING_B = 1, CX_UART_FC_SENSOR = 2, CX_UART_FC_RADIO = 3, CX_UART_FC_COMPUTE = 4, CX_UART_FC_STEER = 5 };
enum { CX_UART_RO_RING = 0, CX_UART_RO_BUS_A = 1, CX_UART_RO_BUS_B = 2 };
enum { CX_SPI_FC_IMU1 = 0, CX_SPI_ESC_ENC = 0, CX_SPI_SB_IMU2 = 0, CX_SPI_SB_FLOW = 1 };
enum { CX_I2C_FC_BARO = 0, CX_I2C_FC_BMS = 1, CX_I2C_SB_TOF = 0 };
enum { CX_UART_SB_LINK = 0 };
enum { CX_CAP_FC_IMU1_INT = 0, CX_CAP_FC_ROT_IDX_A = 1, CX_CAP_FC_ROT_IDX_B = 2 };
/* the winding NTC: virtual channel number of the HAL.  Stage 7 (D13): the board engineer assigned PB14 = ADC1_IN5 (net NTC_W, hw_interface_power_v3.json answers D1, accepted as requested); hal_stm32.c maps the channel to it */
#define CX_ADC_ESC_NTC_WINDING 90

#define CX_UART_DE_SOFT 1u      /* driver enable is a GPIO the firmware must set with hal_uart_set_dir (RS-485 rings, servo buses) */
#define CX_UART_ECHO 2u         /* the RX pin hears the TX pin (single-wire servo bus behind a tri-state buffer) */

typedef struct { uint32_t id; uint8_t len; uint8_t data[CX_CAN_MAX_DATA]; } cx_can_frame;

/* raw ESC samples taken at the PWM centre (injected ADC) plus the encoder word read by SPI3 DMA in the previous cycle */
typedef struct {
  uint16_t ia, ib, ic, vbus;      /* 12-bit codes */
  uint16_t angle14;               /* 14 bit per ELECTRICAL turn (28-pole ring magnet, 14 pole pairs) [CAD body_spec park sensing, recall AS5047P class] */
  bool index_edge;                /* index pellet seen since the last call */
  bool enc_error;                 /* SPI parity or error flag */
} cx_esc_raw;

#ifdef CX_HOST_BUILD
typedef struct {
  uint8_t tx[1024]; uint16_t txh, txt;        /* software to wire, drained at the baud rate */
  uint8_t wire[1024]; uint16_t wh, wt;        /* bytes that have left the transmitter: the harness pops these */
  uint8_t rx[1024]; uint16_t rxh, rxt;        /* bytes the harness pushed for the firmware to read */
  uint32_t byte_us, flags; uint32_t credit_us;
  bool dir_tx; uint32_t dropped_no_de, dropped_full, tx_bytes, rx_overrun;
  uint8_t echo_pending[64]; uint16_t echo_n;
} cx_host_uart;
typedef struct hal {
  uint64_t now_us;
  uint8_t gpio_in[CX_MAX_GPIO], gpio_out[CX_MAX_GPIO];
  uint32_t gpio_writes;
  cx_host_uart uart[CX_MAX_UART];
  cx_can_frame can_tx[CX_MAX_CAN][16], can_rx[CX_MAX_CAN][16];
  uint8_t can_txh[CX_MAX_CAN], can_txt[CX_MAX_CAN], can_rxh[CX_MAX_CAN], can_rxt[CX_MAX_CAN];
  uint32_t can_dropped; bool can_bus_off[CX_MAX_CAN];
  uint16_t pwm[3]; bool pwm_req, pwm_en_eff, brk_flag; uint32_t pwm_updates;
  uint16_t servo_us[2]; uint32_t servo_updates;                              /* 50 Hz hobby servo outputs (TIM3_CH1 = park lock B): the pulse width in us, 0 = no pulse */
  uint16_t adc[CX_MAX_ADC];
  cx_esc_raw esc;
  /* sensor mocks behind spi and i2c (thin, [recall] register maps in cx_sensors.c) */
  float imu_acc[3], imu_gyr[3], imu_temp_c; bool imu_present; uint32_t imu_reads;
  uint32_t baro_raw_press, baro_raw_temp; bool baro_present;
  uint16_t bms_stack_cV, bms_cur_cA; bool bms_present;
  /* sensor board mocks (firmware 0.2): IMU2 on SPI dev 0 shares the IMU mock above and keeps a register file; flow sensor on SPI dev 1 and range sensor on I2C 0x29 (16 bit register index) */
  uint8_t imu_reg[128]; uint32_t imu_writes;
  bool flow_present; int16_t flow_dx, flow_dy; uint8_t flow_squal; uint8_t flow_reg[128]; uint32_t flow_reads, flow_writes;
  bool tof_present; uint16_t tof_range_mm; uint8_t tof_status; bool tof_ranging; uint32_t tof_reads, tof_clears;
  uint32_t cap_us[4]; bool cap_new[4];
  uint8_t flash[32768]; uint32_t flash_erases, flash_writes; bool flash_fail;
  uint32_t wdg_kicks, wdg_last_kick_us; uint8_t reset_cause;
  bool hang;                                   /* test hook: when set the role stops calling tasks (a firmware hang), used by the kill-chain tests */
} hal_t;
void hal_host_init(hal_t *h);
void hal_host_advance(hal_t *h, uint32_t dt_us);
#else
typedef struct hal { uint8_t unused; } hal_t;
#endif

/* time */
void hal_delay_us(hal_t *h, uint32_t us);          /* busy wait; the host moves simulated time */
uint32_t hal_time_us(hal_t *h);                    /* wraps at 2^32 us (71.6 min): callers use unsigned differences */
/* gpio (logical ids from pins_gen.h) */
void hal_gpio_write(hal_t *h, uint8_t pin, bool level);
bool hal_gpio_read(hal_t *h, uint8_t pin);
/* uart */
void hal_uart_open(hal_t *h, uint8_t u, uint32_t baud, uint32_t flags);
uint16_t hal_uart_write(hal_t *h, uint8_t u, const uint8_t *d, uint16_t n);   /* returns bytes accepted (0 if the FIFO is full or the driver is not enabled) */
uint16_t hal_uart_read(hal_t *h, uint8_t u, uint8_t *d, uint16_t max);
bool hal_uart_tx_idle(hal_t *h, uint8_t u);        /* transmission complete (last stop bit left) */
void hal_uart_set_dir(hal_t *h, uint8_t u, bool tx);
/* can fd */
bool hal_can_send(hal_t *h, uint8_t bus, const cx_can_frame *f);
bool hal_can_recv(hal_t *h, uint8_t bus, cx_can_frame *f);
/* motor pwm (TIM1: three complementary pairs, centre aligned, 20 kHz) */
void hal_pwm_set(hal_t *h, uint16_t ccr_a, uint16_t ccr_b, uint16_t ccr_c);
void hal_servo_pulse_us(hal_t *h, uint8_t ch, uint16_t us);   /* 50 Hz servo output, ch 0 = park lock B (TIM3_CH1); us = pulse width, 0 stops the pulses */
void hal_pwm_enable(hal_t *h, bool en);            /* request MOE; hardware keeps it off while the break input is active */
bool hal_pwm_break_flag(hal_t *h);                 /* latched break event (FAULT_N low or over-current comparator) */
void hal_pwm_break_clear(hal_t *h);
bool hal_pwm_output_enabled(hal_t *h);
/* adc */
uint16_t hal_adc_read(hal_t *h, uint8_t ch);       /* 12-bit code, 16x hardware oversampling already divided out where the board uses it */
void hal_esc_sample(hal_t *h, cx_esc_raw *out);
/* spi and i2c: thin, used by the sensor drivers; return false on bus error */
bool hal_spi_xfer(hal_t *h, uint8_t dev, const uint8_t *tx, uint8_t *rx, uint16_t n);
bool hal_i2c_read(hal_t *h, uint8_t bus, uint8_t addr7, uint8_t reg, uint8_t *d, uint16_t n);
bool hal_i2c_write(hal_t *h, uint8_t bus, uint8_t addr7, uint8_t reg, const uint8_t *d, uint16_t n);
bool hal_i2c_read16(hal_t *h, uint8_t bus, uint8_t addr7, uint16_t reg, uint8_t *d, uint16_t n);     /* devices with a 16 bit register index (VL53L1X class) */
bool hal_i2c_write16(hal_t *h, uint8_t bus, uint8_t addr7, uint16_t reg, const uint8_t *d, uint16_t n);
/* timer input capture with a microsecond time stamp */
bool hal_capture_take(hal_t *h, uint8_t ch, uint32_t *stamp_us);
/* flash (config and log pages) */
bool hal_flash_read(hal_t *h, uint32_t off, void *d, uint32_t n);
bool hal_flash_erase_page(hal_t *h, uint32_t page);
bool hal_flash_write(hal_t *h, uint32_t off, const void *d, uint32_t n);   /* off and n multiples of 8 (double word) [recall G4] */
/* watchdog */
void hal_wdg_kick(hal_t *h);                       /* internal independent watchdog */
uint8_t hal_reset_cause(hal_t *h);                 /* 0 power on, 1 watchdog, 2 brown-out, 3 software, 4 pin */
