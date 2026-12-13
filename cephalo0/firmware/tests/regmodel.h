/* Register-level model of the STM32 peripherals the firmware uses (host tests of targets/stm32).  The drivers run unchanged against it (CX_REGMODEL: RD32/WR32 call the model).
   The model implements the behaviour of the hardware as the public ST code and the reference manual describe it: ready flags, handshakes, flag clearing, FIFO levels, programming rules.  It records every rule the
   driver breaks (a write while the clock gate is off, a configuration write at the wrong time, an unlock missing) in cxm.violations.  It is NOT silicon: it shows that the init sequences and arithmetic are
   self-consistent and follow ST's own sequences, nothing about timing, electrical behaviour or errata. */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
typedef struct {
  uint32_t violations; char last_violation[96];
  uint64_t t_ns; uint32_t flash_programmed_dwords, flash_page_erases;
  uint32_t adc_aden_dropped;                                /* ADEN writes the model ignored (ADEN within 4 ADC clocks after ADCAL: ST's documented workaround is to keep setting it) */
  uint32_t adc_conversions, can_tx_frames, spi_bytes, i2c_nacks;
  uint32_t log[256]; uint32_t nlog;                         /* ordered events: (kind << 24) | arg */
} cxm_state;
extern cxm_state cxm;
void cxm_reset(void);
uint32_t cxm_rd32(uintptr_t a);
void cxm_wr32(uintptr_t a, uint32_t v);
uint8_t cxm_rd8(uintptr_t a);
void cxm_wr8(uintptr_t a, uint8_t v);
/* events */
enum { EV_HSEON = 1, EV_PLLCFG, EV_PLLON, EV_LATENCY, EV_SWITCH, EV_HPRE, EV_BOOST };
/* derived clock, computed independently from the RCC registers with the reference manual formulas */
uint32_t cxm_sysclk_hz(void);
/* peripherals: stimulus and observation */
void cxm_run_us(uint32_t us);                                   /* time passes: USART bytes leave, SysTick runs */
void cxm_usart_rx(int inst, uint8_t b);                         /* a byte arrives on the RX pin */
uint32_t cxm_usart_wire(int inst, uint8_t *out, uint32_t max);  /* bytes that left the TX pin since the last call */
uint32_t cxm_usart_wire_ts(int inst, uint8_t *out, uint64_t *start_ns, uint32_t max);   /* the same with the time each byte's start bit began */
bool cxm_usart_irq_pending(int inst);
void cxm_spi_device(int inst, uint8_t (*f)(void *u, uint8_t b), void *u);   /* what answers a byte on SPI inst */
uint32_t cxm_spi_cs_lows(void);
void cxm_i2c_slave(int inst, uint8_t addr7, bool reg16, uint8_t *regs, uint32_t nregs);
void cxm_adc_value(int adc, int ch, uint16_t v);
void cxm_adc_trigger(void);                                     /* TIM1_TRGO2 rising edge: the injected groups convert */
void cxm_tim1_break(bool active);
void cxm_tim_capture(int tim, int ch, uint32_t stamp);
void cxm_can_pump(int inst);                                    /* the CAN core transmits what is in the FIFO */
uint32_t cxm_can_tx_frame(int inst, uint32_t *id, uint8_t *len, uint8_t *data, bool *fd, bool *brs);   /* next transmitted frame, 0 if none */
void cxm_can_rx_frame(int inst, uint32_t id, uint8_t dlc, const uint8_t *data, bool fd, bool brs);
void cxm_gpio_in(char port, int pin, bool v);
bool cxm_gpio_out(char port, int pin);
bool cxm_irq_enabled(int irq);
uint32_t cxm_irq_prio(int irq);
