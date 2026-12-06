/* Co-simulation C API.  One shared library per MCU role (libcx_flight.so, libcx_esc.so, libcx_rotor.so); the same functions in each, selected at build time (CX_ROLE_*).
   The firmware instance is a block of cx_size() bytes that the caller owns (no heap).  Time only moves in cx_step().  All data crosses as plain bytes and numbers:
     cx_init(mem, variant)             variant: ESC 0 = rotor A, 1 = rotor B; rotor board 0 = A, 1 = B; flight ignores it
     cx_step(mem, dt_us)               advance time and run every task that became due, in table order (deterministic)
     gpio / adc / uart / can / imu / bms / esc raw samples: the "HAL callbacks" are data blocks the harness fills before a step and reads after it
     cx_telemetry(mem, out, n)         fills out[] with the role's state vector, see CX_TELEM_* names in cx_api.c and the python harness
   Byte order of every frame is the wire order of the real link. */
#pragma once
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
size_t cx_size(void);
int cx_role(void);                                 /* 0 flight, 1 esc, 2 rotor */
int cx_init(void *mem, int variant);
void cx_step(void *mem, uint32_t dt_us);
uint32_t cx_time_us(void *mem);
void cx_gpio_in(void *mem, int pin, int level);
int cx_gpio_out(void *mem, int pin);
void cx_adc(void *mem, int ch, int code);
uint32_t cx_uart_tx_pop(void *mem, int uart, uint8_t *buf, uint32_t max);          /* bytes the firmware has put on the wire (paced at the baud rate) */
uint32_t cx_uart_rx_push(void *mem, int uart, const uint8_t *buf, uint32_t n);    /* bytes arriving at the firmware */
int cx_can_tx_pop(void *mem, int bus, uint32_t *id, uint8_t *data, uint8_t *len);  /* 1 if a frame was returned */
int cx_can_rx_push(void *mem, int bus, uint32_t id, const uint8_t *data, uint8_t len);
void cx_imu_set(void *mem, const float acc[3], const float gyr[3], float temp_c);
void cx_bms_set(void *mem, float pack_v, float current_a);
void cx_esc_set_raw(void *mem, int ia, int ib, int ic, int vbus, int angle14, int index_edge, int enc_error);
int cx_pwm_get(void *mem, uint16_t ccr[3]);        /* returns the effective output enable (after the hardware break) */
#define CX_TELEM_MAX 32                              /* telemetry slots: 24 in firmware 0.1, 32 from 0.2 (slots 24 to 31 are new, see API_CHANGES.md) */
int cx_telemetry(void *mem, float *out, int n);
void cx_flight_event(void *mem, int event);        /* flight role: operator command (fsm_event) */
int cx_log_read(void *mem, int idx, uint32_t *t_ms, uint16_t *code, uint16_t *arg);   /* flight: entry idx (0 = oldest) of the event log, 0 when out of range */
void cx_set_param(void *mem, int key, float value); /* flight: key 0 = controller t_spool (s), key 1 = hover height (m), key 2 = integral gain row (0 reference, 1 integral), key 3 = CG trim estimator 0/1, key 4 = ESC link lost policy row.  Keys 2 to 4 are additive (firmware 0.2).  Key 0 is used by the demo to shorten the spool */
int cx_aq_final(int rotor_b, int target, int bus, int id);   /* flight role: last servo counts that a sequence commands (target 1 return, 2 deploy prop, 3 stand up, 4 sit down; -1 = never moved), used to build the stub plant's lock sensors */
#ifdef __cplusplus
}
#endif
