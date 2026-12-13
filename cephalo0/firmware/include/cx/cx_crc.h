#pragma once
#include "cx_types.h"
/* CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final xor.  Check value of "123456789" is 0x29B1. */
uint16_t cx_crc16(const uint8_t *d, size_t n);
uint16_t cx_crc16_update(uint16_t crc, const uint8_t *d, size_t n);
/* CRC-8 poly 0xD5, init 0 (CRSF class radio frames [recall]) */
uint8_t cx_crc8_d5(const uint8_t *d, size_t n);
/* CRC-32 (IEEE, reflected) for the configuration block */
uint32_t cx_crc32(const uint8_t *d, size_t n);
