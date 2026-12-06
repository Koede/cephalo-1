#include "hw_io.h"
#include "hw_spi.h"
#include "hw_clock.h"
#include "hw_calc.h"
#include "../regs/spi.h"
static const uintptr_t SB[HWS_COUNT] = {
  CX_SPI1_BASE, CX_SPI2_BASE,
#ifdef CX_SPI3_BASE
  CX_SPI3_BASE,
#else
  0,
#endif
};
static const uint8_t SC[HWS_COUNT] = { HWC_SPI1, HWC_SPI2, HWC_SPI3 };
static uint32_t g_hz[HWS_COUNT];
bool hw_spi_open(uint8_t i, bool cpol, bool cpha, uint32_t max_hz) {
  if (i >= HWS_COUNT || SB[i] == 0u || !hw_periph_clock(SC[i])) return false;
  const uintptr_t b = SB[i]; const uint8_t br = hw_spi_br(HW_PCLK1_HZ, max_hz); g_hz[i] = hw_spi_hz(HW_PCLK1_HZ, br);
  WR32(b + SPI_CR1_OFF, 0u);                                                     /* SPE = 0 while configuring */
  WR32(b + SPI_CR2_OFF, FVAL(SPI_CR2_DS, 7u) | FMASK(SPI_CR2_FRXTH));            /* 8-bit frames (DS = 0b0111), RXNE at 8 bit */
  WR32(b + SPI_CR1_OFF, FMASK(SPI_CR1_MSTR) | FMASK(SPI_CR1_SSM) | FMASK(SPI_CR1_SSI) | FVAL(SPI_CR1_BR, br) | (cpol ? FMASK(SPI_CR1_CPOL) : 0u) | (cpha ? FMASK(SPI_CR1_CPHA) : 0u));
  SETB(b + SPI_CR1_OFF, SPI_CR1_SPE);
  return true;
}
uint32_t hw_spi_clock_hz(uint8_t i) { return i < HWS_COUNT ? g_hz[i] : 0u; }
bool hw_spi_xfer(uint8_t i, const uint8_t *tx, uint8_t *rx, uint16_t n) {
  if (i >= HWS_COUNT || SB[i] == 0u) return false;
  const uintptr_t b = SB[i];
  for (uint16_t k = 0; k < n; ++k) {
    uint32_t s = 0; while (s++ < HW_SPIN && !(RD32(b + SPI_SR_OFF) & FMASK(SPI_SR_TXE))) { }
    if (s >= HW_SPIN) return false;
    WR8(b + SPI_DR_OFF, tx ? tx[k] : 0xFFu);                                     /* byte access: a 32-bit write would push several frames [web hal_g4_spi.c: *((__IO uint8_t *)&hspi->Instance->DR)] */
    s = 0; while (s++ < HW_SPIN && !(RD32(b + SPI_SR_OFF) & FMASK(SPI_SR_RXNE))) { }
    if (s >= HW_SPIN) return false;
    const uint8_t v = RD8(b + SPI_DR_OFF); if (rx) rx[k] = v;
  }
  uint32_t s = 0; while (s++ < HW_SPIN && (RD32(b + SPI_SR_OFF) & FMASK(SPI_SR_BSY))) { }
  return s < HW_SPIN;
}
