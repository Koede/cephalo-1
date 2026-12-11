/* Logging, configuration, version and self-test of the flight MCU. */
#pragma once
#include "cx_hal.h"
#define CX_FW_VERSION_MAJOR 0
#define CX_FW_VERSION_MINOR 2
#define CX_FW_VERSION_STR "0.2.0-sim"
#define CX_CFG_MAGIC 0x43584730u       /* "CXG0" */
/* flash pages for the configuration (two, alternating) and the log.  Host flash is 32 KB (16 pages); on the G474 (512 KB, 256 pages [recall]) they are the last pages, outside the image. */
#ifdef CX_HOST_BUILD
#define CX_CFG_PAGE0 12u
#define CX_LOG_PAGE 14u
#else
#define CX_CFG_PAGE0 250u
#define CX_LOG_PAGE 254u
#endif

/* event log: RAM ring, written to flash on a fault (RAM is lost when the BMS trips: no state survives a bus collapse) */
typedef struct { uint32_t t_ms; uint16_t code, arg; } log_entry;
#define LOG_N 64
typedef struct { log_entry e[LOG_N]; uint16_t head, count; uint32_t dropped; uint32_t flash_page; uint32_t flash_dumps; } cx_log;
void log_init(cx_log *l);
void log_put(cx_log *l, uint32_t t_ms, uint16_t code, uint16_t arg);
bool log_dump_flash(cx_log *l, hal_t *h);                      /* erases the log page, writes the newest LOG_N entries */
uint16_t log_load_flash(hal_t *h, log_entry *out, uint16_t max);
enum { LOG_BOOT = 1, LOG_STATE = 2, LOG_FAULT = 3, LOG_REJECT = 4, LOG_SELFTEST = 5, LOG_CMD = 6, LOG_ARMSEQ = 7, LOG_VERSION = 8, LOG_CAL = 9, LOG_TRIM = 10, LOG_STEER = 11, LOG_BRAKE_HOLD = 12, LOG_ESC_SPEED = 13 };   /* LOG_VERSION arg = major << 8 | minor */

/* configuration block in flash: two pages written alternately, CRC32, version.  A bad block falls back to the defaults (never to garbage).
   Version 2 (firmware 0.2): the v1 fields keep their offsets, the new fields sit before the CRC.  A version 1 block is not accepted (the size differs): the defaults load, and the next save writes version 2. */
#define CX_CFG_VERSION 2
enum { CFG_F_WINDING_NTC = 1u };         /* flags bit 0 (D1): the ESC boards have a winding NTC wired to a pin.  Off by default: hw_interface.json has no pin for it (see hw_interface_changes.json) */
typedef struct {
  uint32_t magic; uint16_t version, size; uint32_t counter;
  float batt_warn_v, batt_crit_v, takeoff_min_v, deploy_min_v, tilt_ground_max_deg, tilt_fault_deg, winding_abort_c, hover_z_m;
  uint16_t radio_timeout_ms, esc_timeout_ms, ring_fail_n, flags; float spindown_a, spindown_b, park_creep;
  uint8_t gain_row;                       /* row of CTRL_GAINS: 0 reference (kith 0.25, kiv 0.1), 1 integral (0.5, 0.2).  The physics engineer sets the final choice */
  uint8_t esc_loss_row;                   /* D4: ESC link lost policy, a row of fsm_esc_loss_policy: 0 FSM_ESC_LOSS_KILL (default), 1 FSM_ESC_LOSS_LAND */
  uint8_t cg_trim_on;                     /* 1: the CG-trim estimator runs in flight and the stored trim is applied */
  uint8_t pad;
  float cg_trim_x, cg_trim_y;             /* stored CG trim (m, body axes), written after a flight that learned it */
  uint32_t crc;
} cx_cfg;
void cfg_defaults(cx_cfg *c);
bool cfg_load(hal_t *h, cx_cfg *c);                             /* false: defaults were loaded */
bool cfg_save(hal_t *h, cx_cfg *c);

/* self test bits */
enum { ST_IMU = 1, ST_BARO = 2, ST_BMS = 4, ST_VBUS = 8, ST_CFG = 16, ST_ESC_A = 32, ST_ESC_B = 64, ST_ROT_A = 128, ST_ROT_B = 256, ST_SENSOR = 512, ST_FSM_TABLE = 1024, ST_FLASH = 2048, ST_FLOW_HW = 4096, ST_TOF_HW = 8192 };      /* ST_FLOW_HW, ST_TOF_HW (stage 7, D9): the sensor board reports its flow sensor and ranger present; they do not stop arming (ball mode needs neither), they stop take-off */
#define ST_REQUIRED (ST_IMU | ST_BMS | ST_VBUS | ST_ESC_A | ST_ESC_B | ST_ROT_A | ST_ROT_B | ST_FSM_TABLE | ST_FLASH)   /* baro, sensor board and a bad cfg do not stop arming */
