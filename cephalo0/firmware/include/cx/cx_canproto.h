/* CAN FD frames between the flight MCU and an ESC (hw_interface.json esc_can_frames).  11-bit ids.  Little endian fields. */
#pragma once
#include "cx_hal.h"
#define CAN_ID_CMD_BASE 0x100u
#define CAN_ID_TELEM_BASE 0x180u
#define CAN_ID_STOP 0x080u
#define CAN_NODE_FLIGHT 1u
#define CAN_NODE_ESC_A 16u
#define CAN_NODE_ESC_B 17u
enum { ESC_MODE_COAST = 0, ESC_MODE_SPEED = 1, ESC_MODE_BRAKE = 2, ESC_MODE_PARK_CREEP = 3, ESC_MODE_ARM = 4 };
enum { ESC_FLAG_ARM = 1 };
/* ESC state byte in telemetry */
enum { ESC_ST_INIT = 0, ESC_ST_WAIT_ARM = 1, ESC_ST_RUN = 2, ESC_ST_BRAKE = 3, ESC_ST_CREEP = 4, ESC_ST_PARKED = 5, ESC_ST_COAST = 6, ESC_ST_FAULT = 7, ESC_ST_BREAK_HELD = 8 };
/* fault bits in telemetry */
enum { ESC_F_OVERCURRENT = 1, ESC_F_UNDERVOLT = 2, ESC_F_OVERVOLT = 4, ESC_F_OVERTEMP = 8, ESC_F_BREAK = 16, ESC_F_ENCODER = 32, ESC_F_CMD_TIMEOUT = 64, ESC_F_WINDING = 128 };

typedef struct { uint8_t mode, seq; float omega_cmd; float torque_limit; uint16_t flags; } esc_cmd;           /* omega rad/s, torque N m */
typedef struct { float omega; uint16_t angle14; float iq; float vbus; float ibus; float temp_c; uint8_t state, seq_echo, fault_bits; } esc_telem;

bool can_pack_cmd(cx_can_frame *f, uint8_t node, const esc_cmd *c);
bool can_unpack_cmd(const cx_can_frame *f, uint8_t node, esc_cmd *c);          /* false: wrong id, wrong length or bad mode */
bool can_pack_telem(cx_can_frame *f, uint8_t node, const esc_telem *t);
bool can_unpack_telem(const cx_can_frame *f, uint8_t node, esc_telem *t);
void can_pack_stop(cx_can_frame *f);
bool can_is_stop(const cx_can_frame *f);
