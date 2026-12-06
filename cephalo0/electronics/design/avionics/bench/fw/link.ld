/* Cortex-M4F image for QEMU mps2-an386: code at 0x0, RAM at 0x20000000 [QEMU board map] */
MEMORY
{
  ROM (rx)  : ORIGIN = 0x00000000, LENGTH = 1M
  RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 256K
}
ENTRY(Reset_Handler)
SECTIONS
{
  .text : {
    KEEP(*(.vectors))
    *(.text*)
    *(.rodata*)
    *(.init) *(.fini)
    . = ALIGN(4);
  } > ROM
  .ARM.exidx : { *(.ARM.exidx*) } > ROM
  _etext = .;
  .data : AT(_etext) {
    _sdata = .;
    *(.data*)
    . = ALIGN(4);
    _edata = .;
  } > RAM
  .bss : {
    _sbss = .;
    *(.bss*) *(COMMON)
    . = ALIGN(4);
    _ebss = .;
  } > RAM
  . = ALIGN(8);
  _heap = .;
  _estack = ORIGIN(RAM) + LENGTH(RAM);
}
