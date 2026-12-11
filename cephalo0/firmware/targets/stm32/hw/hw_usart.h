/* USART / UART / LPUART driver: interrupt-fed ring buffers, optional hardware RS-485 driver enable.  UNTESTED ON SILICON.
   Register map: regs/usart.h (ST CMSIS [web]).  Same register layout on the G4 and G0 parts (the generator checks that fields that differ are emitted per device). */
#pragma once
#include <stdint.h>
#include <stdbool.h>
enum { HWU_USART1, HWU_USART2, HWU_USART3, HWU_UART4, HWU_UART5, HWU_LPUART1, HWU_COUNT };
#define HWU_DE_HW 1u           /* the DE pin is the USART's own DE alternate function (CR3.DEM) */
#define HW_UART_BUF 128u       /* bytes per direction per port; a power of two */
bool hw_usart_open(uint8_t inst, uint32_t baud, uint32_t flags);       /* false if the device lacks the instance or the baud rate cannot be made */
uint16_t hw_usart_write(uint8_t inst, const uint8_t *d, uint16_t n);
uint16_t hw_usart_read(uint8_t inst, uint8_t *d, uint16_t max);
bool hw_usart_tx_idle(uint8_t inst);
void hw_usart_isr(uint8_t inst);
uint32_t hw_usart_overruns(uint8_t inst);
int32_t hw_usart_baud_err_ppm(uint8_t inst);
