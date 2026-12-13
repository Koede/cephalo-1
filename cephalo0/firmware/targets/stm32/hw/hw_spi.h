/* SPI master, 8-bit frames, software chip select (the caller drives the CS pin).  UNTESTED ON SILICON.  Register map: regs/spi.h (ST CMSIS [web]); the G4 and G0 SPI blocks have the same CR1, CR2, SR, DR layout. */
#pragma once
#include <stdint.h>
#include <stdbool.h>
enum { HWS_SPI1, HWS_SPI2, HWS_SPI3, HWS_COUNT };
bool hw_spi_open(uint8_t inst, bool cpol, bool cpha, uint32_t max_hz);   /* clock gate, master, divider from max_hz, enabled */
bool hw_spi_xfer(uint8_t inst, const uint8_t *tx, uint8_t *rx, uint16_t n);
uint32_t hw_spi_clock_hz(uint8_t inst);
