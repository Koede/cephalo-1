# Cross build of the three firmware images.  Run:
#   cmake -S . -B build/m4f   -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain-m4f.cmake   -DCX_TARGET_BUILD=ON
#   cmake -S . -B build/m0plus -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain-m0plus.cmake -DCX_TARGET_BUILD=ON
# Images link with -nostdlib: the only libc symbols are the five in targets/stm32/cx_libc.c, so a call to malloc or printf is a link error (static no-heap proof).
set(CX_WARN -Wall -Wextra -Wconversion -Wshadow -Wpointer-arith -Wstrict-prototypes -Werror)
set(CX_OPT -Os -ffunction-sections -fdata-sections -fno-common -fno-math-errno -fstack-usage -fcallgraph-info=su -fno-builtin-printf -ffreestanding)
function(cx_image name ld arch_def dev_def role_def)
  add_executable(${name} ${ARGN} targets/stm32/startup.c targets/stm32/hal_stm32.c targets/stm32/cx_libc.c targets/stm32/hw/hw_calc.c targets/stm32/hw/hw_clock.c targets/stm32/hw/hw_usart.c targets/stm32/hw/hw_spi.c targets/stm32/hw/hw_i2c.c targets/stm32/hw/hw_adc.c targets/stm32/hw/hw_tim.c targets/stm32/hw/hw_fdcan.c)
  target_include_directories(${name} PRIVATE include targets/stm32)
  target_compile_options(${name} PRIVATE ${CX_ARCH_FLAGS} ${CX_WARN} ${CX_OPT})
  target_compile_definitions(${name} PRIVATE ${arch_def} ${dev_def} ${role_def})
  target_link_options(${name} PRIVATE ${CX_ARCH_FLAGS} -nostdlib -nostartfiles -Wl,--gc-sections -Wl,-Map=${name}.map -T${CMAKE_SOURCE_DIR}/targets/stm32/${ld})
  target_link_libraries(${name} PRIVATE gcc)
  add_custom_command(TARGET ${name} POST_BUILD COMMAND arm-none-eabi-objcopy -O binary ${name}.elf ${name}.bin COMMAND arm-none-eabi-size ${name}.elf)
  set_target_properties(${name} PROPERTIES SUFFIX .elf)
endfunction()
set(CORE_COMMON src/cx_math.c src/cx_crc.c)
if(CX_ARCH_NAME STREQUAL "m4f")
  cx_image(cx_flight stm32g474.ld CX_CORTEX_M4=1 CX_DEV_G474=1 CX_TARGET_FLIGHT=1 ${CORE_COMMON} src/cx_feetech.c src/cx_ring.c src/cx_canproto.c src/cx_ctrl.c src/cx_attitude.c src/cx_fsm.c src/cx_sensors.c src/cx_sys.c src/cx_seq.c src/seq_tables_gen.c src/cx_flight.c targets/stm32/main_flight.c)
  cx_image(cx_esc stm32g431.ld CX_CORTEX_M4=1 CX_DEV_G431=1 CX_TARGET_ESC=1 ${CORE_COMMON} src/cx_canproto.c src/cx_esc.c targets/stm32/main_esc.c)
else()
  cx_image(cx_rotor stm32g071.ld CX_CORTEX_M0P=1 CX_DEV_G071=1 CX_TARGET_ROTOR=1 ${CORE_COMMON} src/cx_feetech.c src/cx_ring.c src/cx_rotor.c targets/stm32/main_rotor.c)
  cx_image(cx_sensor stm32g031.ld CX_CORTEX_M0P=1 CX_DEV_G031=1 CX_TARGET_SENSOR=1 ${CORE_COMMON} src/cx_ring.c src/cx_sensors.c src/cx_sboard.c targets/stm32/main_sensor.c)
endif()
