/* RS-485 ring link between the flight MCU (master) and a rotor board MCU (slave), 1 Mbit/s 8N1 through the slip rings.
   Frame (hw_interface.json ring_rs485_frames): 0x7E, addr, cmd, len, payload[len], CRC-16/CCITT-FALSE over addr..payload, little endian.
   Added here (not in the interface file): payload byte 0 is a sequence number; a reply has cmd | 0x80 and payload = seq, status, data.
   The slave caches its last reply and re-sends it on a repeated seq, so a retry never executes a command twice. */
#pragma once
#include "cx_hal.h"

#define RING_START 0x7Eu
#define RING_MAX_PAYLOAD 64
#define RING_MAX_FRAME (RING_MAX_PAYLOAD + 6)
enum { RING_CMD_STATUS = 1, RING_CMD_SERVO_MOVE = 2, RING_CMD_SERVO_READ = 3, RING_CMD_EFUSE_ENABLE = 4, RING_CMD_LOCK_STATE = 5, RING_CMD_SHED_LOAD = 6, RING_CMD_RELAY = 7,
       RING_CMD_SERVO_TORQUE = 8 /* added: torque enable and limit */, RING_CMD_SENSOR_STREAM = 0x10 };
enum { RING_ST_OK = 0, RING_ST_BUSY = 1, RING_ST_BAD_ARG = 2, RING_ST_SHED = 3, RING_ST_BUS_ERR = 4, RING_ST_UNKNOWN_CMD = 5 };
#define RING_ADDR_ROTOR_A 33u
#define RING_ADDR_ROTOR_B 34u
#define RING_ADDR_SENSOR 49u

size_t ring_encode(uint8_t *out, size_t cap, uint8_t addr, uint8_t cmd, const uint8_t *payload, uint8_t len);

typedef struct { uint8_t addr, cmd, len; uint8_t payload[RING_MAX_PAYLOAD]; } ring_frame;
typedef struct { uint8_t buf[RING_MAX_FRAME]; uint8_t n; uint32_t last_us; uint32_t crc_errors, len_errors, timeouts, frames; } ring_parser;
void ring_parser_init(ring_parser *p);
bool ring_parser_feed(ring_parser *p, uint8_t b, uint32_t now_us, ring_frame *out);   /* true when a valid frame completed */

/* master (flight MCU) */
typedef struct { bool ok; uint8_t addr, cmd, status, len; const uint8_t *data; } ring_result;   /* data = reply bytes after seq and status */
#define RING_QUEUE 8
typedef struct {
  hal_t *h; uint8_t uart, de_pin;
  uint8_t q[RING_QUEUE][RING_MAX_FRAME]; uint8_t qn[RING_QUEUE]; uint8_t qh, qt;
  enum { RM_IDLE = 0, RM_TX, RM_WAIT } st; uint8_t cur[RING_MAX_FRAME]; uint8_t cur_n; uint8_t seq, cur_seq, cur_addr, cur_cmd; uint8_t tries;
  uint32_t t_mark_us; ring_parser parser; ring_frame rx;
  uint32_t n_ok, n_retry, n_fail, n_stale, n_queue_full, consecutive_fail; bool link_ok;
  ring_result last; uint8_t last_data[RING_MAX_PAYLOAD]; bool result_ready;
} ring_master;
void ring_master_init(ring_master *m, hal_t *h, uint8_t uart, uint8_t de_pin);
bool ring_master_send(ring_master *m, uint8_t addr, uint8_t cmd, const uint8_t *args, uint8_t nargs);   /* args exclude the seq byte */
void ring_master_poll(ring_master *m);
bool ring_master_take(ring_master *m, ring_result *r);                                              /* a finished transaction, if any */
bool ring_master_idle(const ring_master *m);

/* slave (rotor MCU) */
typedef uint8_t (*ring_handler)(void *user, uint8_t cmd, const uint8_t *args, uint8_t nargs, uint8_t *out, uint8_t *nout);   /* returns status */
typedef struct {
  hal_t *h; uint8_t uart, de_pin, addr; ring_handler handler; void *user;
  ring_parser parser; ring_frame rx; uint8_t last_seq; bool have_last; uint8_t cache[RING_MAX_FRAME]; uint8_t cache_n;
  uint32_t n_frames, n_dup, n_bad_addr, last_rx_us; bool tx_busy;
} ring_slave;
void ring_slave_init(ring_slave *s, hal_t *h, uint8_t uart, uint8_t de_pin, uint8_t addr, ring_handler handler, void *user);
void ring_slave_poll(ring_slave *s);
bool ring_slave_stream(ring_slave *s, uint8_t cmd, const uint8_t *payload, uint8_t len);   /* unsolicited frame (the sensor board stream, firmware 0.2); false while a reply is leaving or a request is half received */
