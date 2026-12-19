/* TM4C123GH6PM: 256 KB flash, 32 KB SRAM */
MEMORY { FLASH (rx) : ORIGIN = 0x00000000, LENGTH = 256K
         SRAM (rwx) : ORIGIN = 0x20000000, LENGTH = 32K }
ENTRY(Reset_Handler)
SECTIONS {
  .text : { KEEP(*(.vectors)) *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
  .ARM.exidx : { *(.ARM.exidx*) } > FLASH
  .data : { _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > SRAM AT > FLASH
  _sidata = LOADADDR(.data);
  .bss (NOLOAD) : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > SRAM
  _estack = ORIGIN(SRAM) + LENGTH(SRAM);
}
