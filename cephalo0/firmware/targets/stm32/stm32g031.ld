/* STM32G031K8: flash 64K at 0x08000000, RAM 8K at 0x20000000 (sizes from the task statement for the sensor board; the G031 CMSIS header and datasheet were not used for the sizes).  The stack is the top 1K of RAM. */
ENTRY(Reset_Handler)
MEMORY { FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 64K
         RAM (rwx)  : ORIGIN = 0x20000000, LENGTH = 8K }
_estack = ORIGIN(RAM) + LENGTH(RAM);
_min_stack = 1K;
SECTIONS {
  .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
  .text : { *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
  _sidata = LOADADDR(.data);
  .data : { _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > RAM AT > FLASH
  .bss : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > RAM
  ._stack_check (NOLOAD) : { . = . + _min_stack; } > RAM
  /DISCARD/ : { *(.ARM.exidx*) *(.comment) *(.note*) }
}
