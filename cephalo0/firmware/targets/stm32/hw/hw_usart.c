#include "hw_io.h"
#include "hw_usart.h"
#include "hw_clock.h"
#include "hw_calc.h"
#include "../regs/usart.h"
typedef struct { uintptr_t base; uint8_t clk; bool lp; } uinfo;
static const uinfo U[HWU_COUNT] = {
  { CX_USART1_BASE, HWC_USART1, false },
  { CX_USART2_BASE, HWC_USART2, false },
#ifdef CX_USART3_BASE
  { CX_USART3_BASE, HWC_USART3, false },
#else
  { 0, 0, false },
#endif
#ifdef CX_UART4_BASE
  { CX_UART4_BASE, HWC_UART4, false },
#else
  { 0, 0, false },
#endif
#ifdef CX_UART5_BASE
  { CX_UART5_BASE, HWC_UART5, false },
#else
  { 0, 0, false },
#endif
  { CX_LPUART1_BASE, HWC_LPUART1, true },
};
typedef struct { volatile uint8_t rx[HW_UART_BUF], tx[HW_UART_BUF]; volatile uint16_t rxh, rxt, txh, txt; volatile uint32_t ovr; int32_t err; bool open; } uport;
static uport P[HWU_COUNT];
bool hw_usart_open(uint8_t i, uint32_t baud, uint32_t flags) {
  if (i >= HWU_COUNT || U[i].base == 0u) return false;
#if CX_FAM_G0
  if (U[i].lp) return false;                         /* LPUART1 is not driven on the G0 boards: the G0 clock gate table has no entry */
#endif
  if (!hw_periph_clock(U[i].clk)) return false;
  const uintptr_t b = U[i].base; int32_t err = 0;
  const uint32_t brr = hw_usart_brr(HW_PCLK1_HZ, baud, U[i].lp, &err);           /* kernel clock = PCLK after reset (CCIPR USARTxSEL = 00) [HAL RCC_USART1CLKSOURCE_PCLK2 = 0 / PCLK1 = 0, hal_g4_rcc_ex.h] */
  if (brr == 0u) return false;
  WR32(b + USART_CR1_OFF, 0u);                                                   /* UE = 0 before any other write */
  uport *p = &P[i]; p->rxh = p->rxt = p->txh = p->txt = 0; p->ovr = 0; p->err = err; p->open = true;
  WR32(b + USART_BRR_OFF, brr);
  WR32(b + USART_CR2_OFF, 0u);
  uint32_t cr3 = 0u;                                                            /* OVRDIS stays 0: an overrun sets ORE (the ISR counts and clears it); OVRDIS=1 would overwrite data without any flag */
  uint32_t cr1 = FMASK(USART_CR1_FIFOEN) | FMASK(USART_CR1_TE) | FMASK(USART_CR1_RE) | FMASK(USART_CR1_RXNEIE_RXFNEIE);
  if (flags & HWU_DE_HW) { cr3 |= FMASK(USART_CR3_DEM); cr1 |= FVAL(USART_CR1_DEAT, 8u) | FVAL(USART_CR1_DEDT, 8u); }   /* DE lead and lag 8/16 bit [assumed: turn-on and turn-off time of the RS-485 transceiver] */
  WR32(b + USART_CR3_OFF, cr3);
  WR32(b + USART_CR1_OFF, cr1);
  SETB(b + USART_CR1_OFF, USART_CR1_UE);
  return true;
}
uint16_t hw_usart_write(uint8_t i, const uint8_t *d, uint16_t n) {
  if (i >= HWU_COUNT || !P[i].open) return 0;
  uport *p = &P[i]; uint16_t k = 0;
  while (k < n) { const uint16_t nh = (uint16_t)((p->txh + 1u) % HW_UART_BUF); if (nh == p->txt) break; p->tx[p->txh] = d[k++]; p->txh = nh; }
  if (k) SETB(U[i].base + USART_CR1_OFF, USART_CR1_TXEIE_TXFNFIE);
  return k;
}
uint16_t hw_usart_read(uint8_t i, uint8_t *d, uint16_t max) {
  if (i >= HWU_COUNT) return 0;
  uport *p = &P[i]; uint16_t k = 0;
  while (k < max && p->rxt != p->rxh) { d[k++] = p->rx[p->rxt]; p->rxt = (uint16_t)((p->rxt + 1u) % HW_UART_BUF); }
  return k;
}
bool hw_usart_tx_idle(uint8_t i) {
  if (i >= HWU_COUNT || !P[i].open) return true;
  return P[i].txh == P[i].txt && (RD32(U[i].base + USART_ISR_OFF) & FMASK(USART_ISR_TC)) != 0u;
}
void hw_usart_isr(uint8_t i) {
  if (i >= HWU_COUNT || !P[i].open) return;
  uport *p = &P[i]; const uintptr_t b = U[i].base;
  uint32_t isr = RD32(b + USART_ISR_OFF);
  if (isr & (FMASK(USART_ISR_ORE) | FMASK(USART_ISR_FE) | FMASK(USART_ISR_NE))) {
    if (isr & FMASK(USART_ISR_ORE)) p->ovr++;
    WR32(b + USART_ICR_OFF, FMASK(USART_ICR_ORECF) | FMASK(USART_ICR_FECF) | FMASK(USART_ICR_NECF));
  }
  while (isr & FMASK(USART_ISR_RXNE_RXFNE)) {
    const uint8_t c = (uint8_t)RD32(b + USART_RDR_OFF); const uint16_t nh = (uint16_t)((p->rxh + 1u) % HW_UART_BUF);
    if (nh != p->rxt) { p->rx[p->rxh] = c; p->rxh = nh; } else p->ovr++;
    isr = RD32(b + USART_ISR_OFF);
  }
  while ((isr & FMASK(USART_ISR_TXE_TXFNF)) && p->txt != p->txh) { WR32(b + USART_TDR_OFF, p->tx[p->txt]); p->txt = (uint16_t)((p->txt + 1u) % HW_UART_BUF); isr = RD32(b + USART_ISR_OFF); }
  if (p->txt == p->txh) CLRB(b + USART_CR1_OFF, USART_CR1_TXEIE_TXFNFIE);
}
uint32_t hw_usart_overruns(uint8_t i) { return i < HWU_COUNT ? P[i].ovr : 0u; }
int32_t hw_usart_baud_err_ppm(uint8_t i) { return i < HWU_COUNT ? P[i].err : 0; }
