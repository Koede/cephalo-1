/* I2C master (v2 peripheral, TIMINGR), 7-bit addresses, 8- or 16-bit register index.  UNTESTED ON SILICON.  Register map: regs/i2c.h (ST CMSIS [web]).
   Transfer shape follows ST's HAL [web hal_g4_i2c.c: I2C_TransferConfig, SADD/NBYTES/RELOAD/AUTOEND/RD_WRN/START, TXIS and TC waits, STOPF at the end]. */
#pragma once
#include <stdint.h>
#include <stdbool.h>
enum { HWI_I2C1, HWI_I2C2, HWI_COUNT };
bool hw_i2c_open(uint8_t inst, uint32_t scl_hz);
bool hw_i2c_read_reg(uint8_t inst, uint8_t addr7, uint16_t reg, bool reg16, uint8_t *d, uint16_t n);
bool hw_i2c_write_reg(uint8_t inst, uint8_t addr7, uint16_t reg, bool reg16, const uint8_t *d, uint16_t n);
uint32_t hw_i2c_timingr(uint8_t inst);
