/* Cephalo-0 firmware: basic types and helpers.  Plain C11, freestanding-safe (no libc calls here).  */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define CX_ARRAY_LEN(a) (sizeof(a) / sizeof((a)[0]))
#define CX_PI_F 3.14159265358979f
#define CX_TWO_PI_F 6.28318530717959f
#define CX_G_F 9.81f

static inline float cx_clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
static inline float cx_absf(float x) { return x < 0.0f ? -x : x; }
static inline int32_t cx_clamp_i32(int32_t x, int32_t lo, int32_t hi) { return x < lo ? lo : (x > hi ? hi : x); }
static inline float cx_minf(float a, float b) { return a < b ? a : b; }
static inline float cx_maxf(float a, float b) { return a > b ? a : b; }
static inline bool cx_isfinite(float x) { return (x - x) == 0.0f; } /* false for NaN and inf */

/* little-endian field access (all wire formats are little endian, see the protocol tables) */
static inline void cx_put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v & 0xFFu); p[1] = (uint8_t)(v >> 8); }
static inline void cx_put_u32(uint8_t *p, uint32_t v) { cx_put_u16(p, (uint16_t)(v & 0xFFFFu)); cx_put_u16(p + 2, (uint16_t)(v >> 16)); }
static inline uint16_t cx_get_u16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static inline uint32_t cx_get_u32(const uint8_t *p) { return (uint32_t)cx_get_u16(p) | ((uint32_t)cx_get_u16(p + 2) << 16); }
static inline int16_t cx_get_i16(const uint8_t *p) { return (int16_t)cx_get_u16(p); }
static inline void cx_put_i16(uint8_t *p, int16_t v) { cx_put_u16(p, (uint16_t)v); }
static inline void cx_put_f32(uint8_t *p, float f) { union { float f; uint32_t u; } c; c.f = f; cx_put_u32(p, c.u); }
static inline float cx_get_f32(const uint8_t *p) { union { float f; uint32_t u; } c; c.u = cx_get_u32(p); return c.f; }
/* saturating float to int16 with scale */
static inline int16_t cx_f2i16(float x, float scale) {
  float v = x * scale;
  if (!(v == v)) return 0;
  if (v > 32767.0f) return 32767;
  if (v < -32768.0f) return -32768;
  return (int16_t)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}
static inline uint16_t cx_f2u16(float x, float scale) {
  float v = x * scale;
  if (!(v == v)) return 0;
  if (v > 65535.0f) return 65535u;
  if (v < 0.0f) return 0;
  return (uint16_t)(v + 0.5f);
}
