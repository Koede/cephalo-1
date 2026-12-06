#include "hw_io.h"
#include "hw_fdcan.h"
#include "hw_clock.h"
#include "hw_calc.h"
#include "../regs/fdcan.h"
#if CX_FAM_G4
static const uintptr_t FB[3] = { CX_FDCAN1_BASE,
#ifdef CX_FDCAN2_BASE
  CX_FDCAN2_BASE,
#else
  0,
#endif
#ifdef CX_FDCAN3_BASE
  CX_FDCAN3_BASE
#else
  0
#endif
};
uint8_t hw_can_dlc(uint8_t n) { if (n <= 8u) return n; if (n <= 12u) return 9u; if (n <= 16u) return 10u; if (n <= 20u) return 11u; if (n <= 24u) return 12u; if (n <= 32u) return 13u; if (n <= 48u) return 14u; return 15u; }
uint8_t hw_can_len(uint8_t d) { static const uint8_t L[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64 }; return L[d & 15u]; }
static uintptr_t ram(uint8_t i) { return CX_SRAMCAN_BASE + (uintptr_t)i * CX_SRAMCAN_SIZE; }
static bool wait_flag(uintptr_t a, uint32_t m, bool want) { for (uint32_t k = 0; k < HW_SPIN; ++k) if (((RD32(a) & m) != 0u) == want) return true; return false; }
bool hw_fdcan_open(uint8_t i, uint32_t nom, uint32_t dat) {
  if (i >= 3u || FB[i] == 0u || !hw_periph_clock(HWC_FDCAN)) return false;
  hw_can_bt bn, bd;
  if (!hw_can_timing(HW_FDCAN_KERNEL_HZ, nom, HW_CAN_SP_NOMINAL, false, &bn) || !hw_can_timing(HW_FDCAN_KERNEL_HZ, dat, HW_CAN_SP_DATA, true, &bd)) return false;
  const uintptr_t b = FB[i];
  CLRB(b + FDCAN_CCCR_OFF, FDCAN_CCCR_CSR);                                      /* leave sleep, wait for CSA to clear */
  if (!wait_flag(b + FDCAN_CCCR_OFF, FMASK(FDCAN_CCCR_CSA), false)) return false;
  SETB(b + FDCAN_CCCR_OFF, FDCAN_CCCR_INIT);
  if (!wait_flag(b + FDCAN_CCCR_OFF, FMASK(FDCAN_CCCR_INIT), true)) return false;
  SETB(b + FDCAN_CCCR_OFF, FDCAN_CCCR_CCE);
  if (i == 0u) WR32(CX_FDCAN_CONFIG_BASE + FDCAN_CKDIV_OFF, 0u);                  /* kernel clock /1 (the divider is shared by all instances and lives in FDCAN1's block) */
  CLRB(b + FDCAN_CCCR_OFF, FDCAN_CCCR_DAR);                                      /* automatic retransmission on */
  CLRB(b + FDCAN_CCCR_OFF, FDCAN_CCCR_PXHD);                                     /* protocol exception handling on */
  SETB(b + FDCAN_CCCR_OFF, FDCAN_CCCR_FDOE); SETB(b + FDCAN_CCCR_OFF, FDCAN_CCCR_BRSE);   /* FD with bit-rate switch (HAL FDCAN_FRAME_FD_BRS = FDOE | BRSE) */
  WR32(b + FDCAN_NBTP_OFF, FVAL(FDCAN_NBTP_NSJW, bn.sjw - 1u) | FVAL(FDCAN_NBTP_NTSEG1, bn.seg1 - 1u) | FVAL(FDCAN_NBTP_NTSEG2, bn.seg2 - 1u) | FVAL(FDCAN_NBTP_NBRP, bn.presc - 1u));
  WR32(b + FDCAN_DBTP_OFF, FVAL(FDCAN_DBTP_DSJW, bd.sjw - 1u) | FVAL(FDCAN_DBTP_DTSEG1, bd.seg1 - 1u) | FVAL(FDCAN_DBTP_DTSEG2, bd.seg2 - 1u) | FVAL(FDCAN_DBTP_DBRP, bd.presc - 1u) | FMASK(FDCAN_DBTP_TDC));
  /* transmitter delay compensation: the secondary sample point is TDCV (measured delay) + TDCO; TDCO = the data-phase sample point in kernel clocks [assumed, the usual M_CAN rule; not checked on a bus] */
  WR32(b + FDCAN_TDCR_OFF, FVAL(FDCAN_TDCR_TDCO, (uint32_t)bd.presc * (1u + bd.seg1)) | FVAL(FDCAN_TDCR_TDCF, 0u));
  CLRB(b + FDCAN_TXBC_OFF, FDCAN_TXBC_TFQM);                                     /* FIFO mode */
  WR32(b + FDCAN_RXGFC_OFF, 0u);                                                 /* non-matching standard and extended frames go to FIFO 0 (ANFS = ANFE = 0), no filter elements */
  for (uint32_t w = 0; w < CX_SRAMCAN_SIZE / 4u; ++w) WR32(ram(i) + 4u * w, 0u); /* clear the message RAM like the HAL */
  CLRB(b + FDCAN_CCCR_OFF, FDCAN_CCCR_INIT);
  return wait_flag(b + FDCAN_CCCR_OFF, FMASK(FDCAN_CCCR_INIT), false);
}
bool hw_fdcan_send(uint8_t i, const hw_can_msg *m) {
  if (i >= 3u || FB[i] == 0u || m->len > 64u) return false;
  const uintptr_t b = FB[i];
  if (RD32(b + FDCAN_TXFQS_OFF) & FMASK(FDCAN_TXFQS_TFQF)) return false;
  const uint32_t pi = FGET(RD32(b + FDCAN_TXFQS_OFF), FDCAN_TXFQS_TFQPI);
  const uintptr_t e = ram(i) + CX_SRAMCAN_TFQSA + pi * CX_SRAMCAN_TFQ_SIZE;
  const uint8_t dlc = hw_can_dlc(m->len), n = hw_can_len(dlc);
  WR32(e, (m->id << 18) & CX_FDCAN_ELEMENT_MASK_STDID);                          /* T0: standard identifier, data frame, no ESI */
  WR32(e + 4u, ((uint32_t)dlc << 16) | (m->fd ? CX_FDCAN_ELEMENT_MASK_FDF : 0u) | (m->fd && m->brs ? CX_FDCAN_ELEMENT_MASK_BRS : 0u));   /* T1: DLC, FDF, BRS, no event */
  for (uint32_t w = 0; w < (n + 3u) / 4u; ++w) {
    uint32_t v = 0; for (uint8_t k = 0; k < 4u; ++k) { const uint8_t ix = (uint8_t)(4u * w + k); if (ix < m->len) v |= (uint32_t)m->data[ix] << (8u * k); }
    WR32(e + 8u + 4u * w, v);
  }
  WR32(b + FDCAN_TXBAR_OFF, 1u << pi);
  return true;
}
bool hw_fdcan_recv(uint8_t i, hw_can_msg *m) {
  if (i >= 3u || FB[i] == 0u) return false;
  const uintptr_t b = FB[i];
  const uint32_t s = RD32(b + FDCAN_RXF0S_OFF);
  if (FGET(s, FDCAN_RXF0S_F0FL) == 0u) return false;
  const uint32_t gi = FGET(s, FDCAN_RXF0S_F0GI);
  const uintptr_t e = ram(i) + CX_SRAMCAN_RF0SA + gi * CX_SRAMCAN_RF0_SIZE;
  const uint32_t r0 = RD32(e), r1 = RD32(e + 4u);
  m->id = (r0 & CX_FDCAN_ELEMENT_MASK_STDID) >> 18; m->fd = (r1 & CX_FDCAN_ELEMENT_MASK_FDF) != 0u; m->brs = (r1 & CX_FDCAN_ELEMENT_MASK_BRS) != 0u;
  m->len = hw_can_len((uint8_t)((r1 & CX_FDCAN_ELEMENT_MASK_DLC) >> 16));
  for (uint32_t w = 0; w < (m->len + 3u) / 4u; ++w) { const uint32_t v = RD32(e + 8u + 4u * w); for (uint8_t k = 0; k < 4u; ++k) { const uint8_t ix = (uint8_t)(4u * w + k); if (ix < m->len) m->data[ix] = (uint8_t)(v >> (8u * k)); } }
  WR32(b + FDCAN_RXF0A_OFF, gi);                                                 /* acknowledge */
  return true;
}
bool hw_fdcan_bus_off(uint8_t i) { return i < 3u && FB[i] != 0u && (RD32(FB[i] + FDCAN_PSR_OFF) & FMASK(FDCAN_PSR_BO)) != 0u; }
#else
uint8_t hw_can_dlc(uint8_t n) { return n; }
uint8_t hw_can_len(uint8_t d) { return d; }
bool hw_fdcan_open(uint8_t i, uint32_t a, uint32_t b) { (void)i; (void)a; (void)b; return false; }
bool hw_fdcan_send(uint8_t i, const hw_can_msg *m) { (void)i; (void)m; return false; }
bool hw_fdcan_recv(uint8_t i, hw_can_msg *m) { (void)i; (void)m; return false; }
bool hw_fdcan_bus_off(uint8_t i) { (void)i; return false; }
#endif
