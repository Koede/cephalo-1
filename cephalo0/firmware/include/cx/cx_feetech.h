/* Feetech STS and SCS bus servo protocol: instruction packets, status packets, checksum, sync write, register map, and a half-duplex bus master.
   Packet format, instruction codes and register addresses are [recall] of the Feetech SCServo documentation (no datasheet was read): they are collected here and in
   the model table so that the first bench test with a real servo can correct them in one place.  See RECALL_LOG.md. */
#pragma once
#include "cx_hal.h"

/* D3: position scale of the SCS0009 (the small selector servo).  The repo file rev5/arms_actuators.json gives 0.0879 deg per count (4096 per turn, like the STS series); the public Feetech SCS0009
   documentation found by web search gives 1024 steps over about 300 deg (0.293 deg per step) and big-endian words [web, see RECALL_LOG.md].  Both values sit behind this ONE constant.  The sequences and the model table
   use CX_SCS0009_RES.  Default WEB: it is the number of the manufacturer's documentation; switch to _REPO with -DCX_SCS0009_RES=0 if the bench shows the repo value. */
#define CX_SCS0009_RES_REPO 0
#define CX_SCS0009_RES_WEB 1
#ifndef CX_SCS0009_RES
#define CX_SCS0009_RES CX_SCS0009_RES_WEB
#endif
#define FT_MAX_PARAMS 32
enum { FT_INSTR_PING = 0x01, FT_INSTR_READ = 0x02, FT_INSTR_WRITE = 0x03, FT_INSTR_REG_WRITE = 0x04, FT_INSTR_ACTION = 0x05, FT_INSTR_SYNC_READ = 0x82, FT_INSTR_SYNC_WRITE = 0x83 };
/* status packet error flags [recall] */
enum { FT_ERR_VOLTAGE = 1, FT_ERR_ANGLE = 2, FT_ERR_OVERHEAT = 4, FT_ERR_RANGE = 8, FT_ERR_CHECKSUM = 16, FT_ERR_OVERLOAD = 32, FT_ERR_INSTR = 64 };
/* register map, STS/SMS series [recall] */
enum { FT_REG_ID = 5, FT_REG_MODE = 33, FT_REG_TORQUE_EN = 40, FT_REG_ACC = 41, FT_REG_GOAL_POS = 42, FT_REG_GOAL_TIME = 44, FT_REG_GOAL_SPEED = 46, FT_REG_TORQUE_LIMIT = 48,
       FT_REG_LOCK = 55, FT_REG_PRESENT_POS = 56, FT_REG_PRESENT_SPEED = 58, FT_REG_PRESENT_LOAD = 60, FT_REG_PRESENT_VOLT = 62, FT_REG_PRESENT_TEMP = 63,
       FT_REG_STATUS = 65, FT_REG_MOVING = 66, FT_REG_PRESENT_CURRENT = 69 };

typedef enum { FT_MODEL_STS3215 = 0, FT_MODEL_STS3250 = 1, FT_MODEL_SCS0009 = 2, FT_MODEL_COUNT = 3 } ft_model_t;
typedef struct {
  const char *name;
  bool big_endian_words;       /* SCS series words are big endian, STS series little endian [recall: End = 1 / 0 in the SCServo SDK] */
  uint16_t counts_per_rev;     /* position counts: STS 4096; SCS 1024 over about 300 deg [recall]; the repo table says 4096 for the SCS0009: DISCREPANCY, see the note */
  float stall_current_a;       /* [repo rev5/arms_actuators.json] */
  float noload_current_a;      /* [repo rev6/arms_actuators.json no_load_current_A], for the current at a torque limit */
  bool big;                    /* draws more than 1 A at stall: takes part in the serialisation rule */
  float supply_v;
} ft_model_info;
const ft_model_info *ft_model(ft_model_t m);

size_t ft_build(uint8_t *out, size_t cap, uint8_t id, uint8_t instr, const uint8_t *params, uint8_t n);
size_t ft_build_read(uint8_t *out, size_t cap, uint8_t id, uint8_t addr, uint8_t n);
size_t ft_build_write(uint8_t *out, size_t cap, uint8_t id, uint8_t addr, const uint8_t *data, uint8_t n);
size_t ft_build_goal(uint8_t *out, size_t cap, uint8_t id, ft_model_t m, uint16_t pos, uint16_t time_ms, uint16_t speed);   /* write 6 bytes at GOAL_POS */
size_t ft_build_goal_acc(uint8_t *out, size_t cap, uint8_t id, ft_model_t m, uint8_t acc, uint16_t pos, uint16_t time_ms, uint16_t speed);   /* write 7 bytes at ACC: acc, pos, time, speed (STS series; one packet like WritePosEx of the vendor SDK [recall]) */
size_t ft_build_torque_enable(uint8_t *out, size_t cap, uint8_t id, bool on);
size_t ft_build_torque_limit(uint8_t *out, size_t cap, uint8_t id, ft_model_t m, uint16_t limit_permille);
/* sync write of the same register block to several servos: ids[k] gets data + k*datalen */
size_t ft_build_sync_write(uint8_t *out, size_t cap, uint8_t addr, uint8_t datalen, const uint8_t *ids, const uint8_t *data, uint8_t count);
uint8_t ft_checksum(const uint8_t *id_to_last_param, size_t n);

/* decoders of the 8-byte status block read from PRESENT_POS (pos, speed, load, voltage, temperature) */
typedef struct { uint16_t pos; int16_t speed; int16_t load_permille; uint8_t volt_100mv; uint8_t temp_c; } ft_state;
bool ft_decode_state(ft_model_t m, const uint8_t *d, uint8_t n, ft_state *s);
uint16_t ft_word(ft_model_t m, const uint8_t *p);
void ft_put_word(ft_model_t m, uint8_t *p, uint16_t v);

/* byte-wise parser of status packets (also used to parse instruction packets in the servo simulator and the fuzz tests) */
typedef struct { uint8_t id, len, err, nparam, params[FT_MAX_PARAMS]; } ft_packet;
typedef struct { uint8_t st, id, len, cnt, sum; uint8_t buf[FT_MAX_PARAMS + 2]; ft_packet pkt; uint32_t bad_checksum, bad_length, resyncs; } ft_parser;
void ft_parser_reset(ft_parser *p);
bool ft_parser_feed(ft_parser *p, uint8_t b);        /* true when p->pkt holds a complete valid packet */

/* half-duplex bus master: one transaction at a time.  The caller polls. */
typedef enum { FTB_IDLE = 0, FTB_TX = 1, FTB_RX = 2 } ft_bus_state;
typedef struct {
  hal_t *h; uint8_t uart; uint8_t dir_pin; bool echo;
  ft_bus_state st; uint8_t tx[64]; uint8_t txn; bool expect_reply; uint8_t expect_id; uint32_t t_mark_us; uint32_t timeout_us;
  ft_parser parser; ft_packet reply; bool reply_ready; bool timed_out; uint8_t echo_skip;
  uint32_t n_ok, n_timeout, n_bad, n_tx;
} ft_bus;
void ft_bus_init(ft_bus *b, hal_t *h, uint8_t uart, uint8_t dir_pin, bool echo);
bool ft_bus_idle(const ft_bus *b);
bool ft_bus_submit(ft_bus *b, const uint8_t *pkt, size_t n, bool expect_reply, uint8_t expect_id);
void ft_bus_poll(ft_bus *b);
