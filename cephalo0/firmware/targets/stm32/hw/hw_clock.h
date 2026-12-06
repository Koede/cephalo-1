/* Clock tree, GPIO, interrupt controller.  UNTESTED ON SILICON.  Register names come from the generated headers (the generated regs headers, source: ST CMSIS device headers [web]);
   the sequence follows ST's public HAL/LL code [web: hal_g4_rcc.c, ll_g4_utils.c, ll_g4_pwr.h, hal_g0_rcc.c, ll_g0_utils.c, see tools/fetch_vendor.sh]; what no public file shows is tagged [assumed]. */
#pragma once
#include <stdint.h>
#include <stdbool.h>
/* Clock plan.  G4 (flight, ESC): HSE 8 MHz [assumed: interface file says an 8 MHz crystal is placed, value not chosen], PLL M=2 (VCO in 4 MHz), N=85 (VCO 340 MHz), R=/2 -> 170 MHz, Q=/4 -> 85 MHz for FDCAN,
   boost mode on, 4 flash wait states, AHB, APB1, APB2 all /1.   G0 (rotor, sensor): HSI16 (internal, +-1 %: the 1 Mbit/s links tolerate it, see the baud error table), PLL M=2, N=16 (VCO 128 MHz), R=/2 -> 64 MHz, 2 wait states. */
#if defined(CX_DEV_G474) || defined(CX_DEV_G431)
#define HW_HSE_HZ 8000000u
#define HW_SYSCLK_HZ 170000000u
#define HW_FDCAN_KERNEL_HZ 85000000u
#else
#define HW_SYSCLK_HZ 64000000u
#endif
#define HW_PCLK1_HZ HW_SYSCLK_HZ
#define HW_PCLK2_HZ HW_SYSCLK_HZ
extern volatile uint32_t g_hw_clock_fail;          /* bit mask: 1 HSE, 2 PLL, 4 switch (a ready flag did not come) */
bool hw_clock_init(void);
/* peripheral clocks: ids below */
enum { HWC_USART1, HWC_USART2, HWC_USART3, HWC_UART4, HWC_UART5, HWC_LPUART1, HWC_SPI1, HWC_SPI2, HWC_SPI3, HWC_I2C1, HWC_I2C2, HWC_TIM1, HWC_TIM2, HWC_TIM3, HWC_TIM4, HWC_TIM5, HWC_FDCAN, HWC_ADC12, HWC_ADC, HWC_COUNT };
bool hw_periph_clock(uint8_t id);                  /* enable, false if the device has no such peripheral */
/* gpio */
enum { HWM_IN = 0, HWM_OUT = 1, HWM_AF = 2, HWM_ANALOG = 3 };
void hw_gpio_ports_on(void);
void hw_gpio_config(char port, uint8_t pin, uint8_t mode, uint8_t af, bool open_drain, bool very_fast, uint8_t pull);
void hw_gpio_set(char port, uint8_t pin, bool level);
bool hw_gpio_get(char port, uint8_t pin);
/* nvic */
void hw_irq_enable(uint16_t irq, uint8_t prio);
#if defined(CX_DEV_G474) || defined(CX_DEV_G431)
#define HW_PRIO_BITS 4u
#else
#define HW_PRIO_BITS 2u
#endif
