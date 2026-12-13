/* STM32G474: flash 512K at 0x08000000, RAM 96K at 0x20000000.  Sizes are [recall] and must be checked against the datasheet (none was read).  The stack is the top 4K of RAM. */
ENTRY(Reset_Handler)
MEMORY { FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 500K  /* pages 250 to 255 (2 KB) hold the two configuration pages and the log, see cx_sys.h */
         RAM (rwx)  : ORIGIN = 0x20000000, LENGTH = 96K }
_estack = ORIGIN(RAM) + LENGTH(RAM);
_min_stack = 4K;
SECTIONS {
  .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
  .text : { *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
  _sidata = LOADADDR(.data);
  .data : { _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > RAM AT > FLASH
  .bss : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > RAM
  ._stack_check (NOLOAD) : { . = . + _min_stack; } > RAM
  /DISCARD/ : { *(.ARM.exidx*) *(.comment) *(.note*) }
}
