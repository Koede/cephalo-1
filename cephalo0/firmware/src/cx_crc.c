#include "cx/cx_crc.h"
/* nibble tables: 32 bytes each, small enough for the Cortex-M0+ rotor MCU */
static const uint16_t T16[16] = {0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
                                 0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF};
uint16_t cx_crc16_update(uint16_t crc, const uint8_t *d, size_t n) {
  for (size_t i = 0; i < n; ++i) {
    crc = (uint16_t)((crc << 4) ^ T16[((crc >> 12) ^ (d[i] >> 4)) & 0xFu]);
    crc = (uint16_t)((crc << 4) ^ T16[((crc >> 12) ^ (d[i] & 0xFu)) & 0xFu]);
  }
  return crc;
}
uint16_t cx_crc16(const uint8_t *d, size_t n) { return cx_crc16_update(0xFFFFu, d, n); }
uint8_t cx_crc8_d5(const uint8_t *d, size_t n) {
  uint8_t crc = 0;
  for (size_t i = 0; i < n; ++i) {
    crc ^= d[i];
    for (int b = 0; b < 8; ++b) crc = (uint8_t)((crc & 0x80u) ? (uint8_t)(((uint32_t)crc << 1) ^ 0xD5u) : (uint8_t)((uint32_t)crc << 1));
  }
  return crc;
}
uint32_t cx_crc32(const uint8_t *d, size_t n) {
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < n; ++i) {
    crc ^= d[i];
    for (int b = 0; b < 8; ++b) crc = (crc & 1u) ? (crc >> 1) ^ 0xEDB88320u : (crc >> 1);
  }
  return ~crc;
}
