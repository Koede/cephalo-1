#!/bin/sh
# Fetch the public ST files that tools/gen_regs.py reads.  Nothing from vendor/ is committed except SHA256SUMS (the files are ST's, the generated headers record which file they came from).
# Sources (all public, fetched 2026-12-06 [web]):
#   cmsis_device_g4, cmsis_device_g0 : ST CMSIS device headers (register structs, bit positions, IRQ numbers)       https://github.com/STMicroelectronics/cmsis_device_g4  /  _g0
#   stm32g4xx_hal_driver, g0         : ST HAL drivers (FDCAN message RAM element layout, LL utils limits: PLL ranges, flash latency)
#   STM32_open_pin_data              : ST pin data (which pin carries which signal, and the AF number)               https://github.com/STMicroelectronics/STM32_open_pin_data
set -e
cd "$(dirname "$0")/../vendor"
RAW=https://raw.githubusercontent.com/STMicroelectronics
get() { [ -s "$2" ] || curl -sS -m 90 -f -o "$2" "$RAW/$1"; }
get cmsis_device_g4/master/Include/stm32g474xx.h stm32g474xx.h
get cmsis_device_g4/master/Include/stm32g431xx.h stm32g431xx.h
get cmsis_device_g0/master/Include/stm32g071xx.h stm32g071xx.h
get cmsis_device_g0/master/Include/stm32g031xx.h stm32g031xx.h
get stm32g4xx_hal_driver/master/Src/stm32g4xx_hal_fdcan.c hal_g4_fdcan.c
get stm32g4xx_hal_driver/master/Inc/stm32g4xx_hal_fdcan.h hal_g4_fdcan.h
get stm32g4xx_hal_driver/master/Src/stm32g4xx_ll_utils.c ll_g4_utils.c
get stm32g4xx_hal_driver/master/Inc/stm32g4xx_ll_utils.h ll_g4_utils.h
get stm32g4xx_hal_driver/master/Src/stm32g4xx_hal_rcc.c hal_g4_rcc.c
get stm32g4xx_hal_driver/master/Inc/stm32g4xx_hal_rcc.h hal_g4_rcc.h
get stm32g4xx_hal_driver/master/Inc/stm32g4xx_hal_rcc_ex.h hal_g4_rcc_ex.h
get stm32g4xx_hal_driver/master/Inc/stm32g4xx_ll_adc.h ll_g4_adc.h
get stm32g4xx_hal_driver/master/Inc/stm32g4xx_ll_tim.h ll_g4_tim.h
get stm32g0xx_hal_driver/master/Inc/stm32g0xx_hal_rcc.h hal_g0_rcc.h
get stm32g0xx_hal_driver/master/Src/stm32g0xx_hal_rcc.c hal_g0_rcc.c
get stm32g4xx_hal_driver/master/Inc/stm32g4xx_ll_pwr.h ll_g4_pwr.h
get stm32g4xx_hal_driver/master/Src/stm32g4xx_hal_spi.c hal_g4_spi.c
get stm32g4xx_hal_driver/master/Src/stm32g4xx_hal_i2c.c hal_g4_i2c.c
get stm32g4xx_hal_driver/master/Src/stm32g4xx_hal_adc.c hal_g4_adc.c
get stm32g4xx_hal_driver/master/Src/stm32g4xx_hal_adc_ex.c hal_g4_adc_ex.c
get stm32g4xx_hal_driver/master/Src/stm32g4xx_hal_tim_ex.c hal_g4_tim_ex.c
get stm32g4xx_hal_driver/master/Src/stm32g4xx_hal_tim.c hal_g4_tim.c
get stm32g4xx_hal_driver/master/Src/stm32g4xx_hal_uart.c hal_g4_uart.c
get stm32g0xx_hal_driver/master/Src/stm32g0xx_hal_adc.c hal_g0_adc.c
get stm32g0xx_hal_driver/master/Src/stm32g0xx_hal_adc_ex.c hal_g0_adc_ex.c
get stm32g0xx_hal_driver/master/Inc/stm32g0xx_ll_adc.h ll_g0_adc.h
get stm32g4xx_hal_driver/master/Inc/stm32g4xx_hal_flash.h hal_g4_flash.h
get stm32g4xx_hal_driver/master/Src/stm32g4xx_hal_flash.c hal_g4_flash.c
get stm32g4xx_hal_driver/master/Src/stm32g4xx_hal_flash_ex.c hal_g4_flash_ex.c
get stm32g0xx_hal_driver/master/Inc/stm32g0xx_hal_flash.h hal_g0_flash.h
get stm32g0xx_hal_driver/master/Src/stm32g0xx_hal_flash.c hal_g0_flash.c
get stm32g0xx_hal_driver/master/Src/stm32g0xx_hal_flash_ex.c hal_g0_flash_ex.c
get stm32g0xx_hal_driver/master/Src/stm32g0xx_ll_utils.c ll_g0_utils.c
get stm32g0xx_hal_driver/master/Inc/stm32g0xx_ll_utils.h ll_g0_utils.h
get "STM32_open_pin_data/master/mcu/STM32G474V(B-C-E)Tx.xml" pins_g474.xml
get "STM32_open_pin_data/master/mcu/STM32G431C(6-8-B)Tx.xml" pins_g431.xml
get "STM32_open_pin_data/master/mcu/STM32G071K(6-8-B)Ux.xml" pins_g071.xml
get "STM32_open_pin_data/master/mcu/STM32G031K(4-6-8)Ux.xml" pins_g031.xml
get STM32_open_pin_data/master/mcu/IP/GPIO-STM32G47x_gpio_v1_0_Modes.xml af_g474.xml
get STM32_open_pin_data/master/mcu/IP/GPIO-STM32G43x_gpio_v1_0_Modes.xml af_g431.xml
get STM32_open_pin_data/master/mcu/IP/GPIO-STM32G07x_gpio_v1_0_Modes.xml af_g071.xml
get STM32_open_pin_data/master/mcu/IP/GPIO-STM32G03x_gpio_v1_0_Modes.xml af_g031.xml
if [ -f SHA256SUMS ]; then sha256sum -c SHA256SUMS; else sha256sum *.h *.c *.xml > SHA256SUMS; fi
