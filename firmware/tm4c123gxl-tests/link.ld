/* TM4C123GH6PM: 256 KB flash at 0x0, 32 KB SRAM at 0x20000000.
 * The last 2 KB of flash (0x3F800-0x3FFFF) are left free for the flash tests:
 *   0x3F800 boot log (persists across resets), 0x3FC00 erase/program scratch. */
MEMORY {
  FLASH (rx)  : ORIGIN = 0x00000000, LENGTH = 254K
  SRAM  (rwx) : ORIGIN = 0x20000000, LENGTH = 32K
}
ENTRY(Reset_Handler)
SECTIONS {
  .text : {
    KEEP(*(.vectors))
    *(.text*)
    *(.rodata*)
    . = ALIGN(4);
  } > FLASH
  .ARM.exidx : { *(.ARM.exidx*) } > FLASH
  .data : { _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > SRAM AT > FLASH
  _sidata = LOADADDR(.data);
  .bss (NOLOAD) : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > SRAM
  .noinit (NOLOAD) : { *(.noinit*) . = ALIGN(8); } > SRAM
  _estack = ORIGIN(SRAM) + LENGTH(SRAM);
  __flash_log = 0x0003F800;
  __flash_scratch = 0x0003FC00;
}
