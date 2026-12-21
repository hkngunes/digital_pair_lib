/* SPDX-License-Identifier: Apache-2.0
   CM flash image for the test, after C2000Ware 2838x_FLASH_lnk_cm.cmd: entry branch at
   0x00200000, code/constants in sector 0, stack in C1RAM, data/bss in S3RAM, test results at
   the start of E0RAM, the RAM vector table aligned to 1 KB, CM->CPU1 message RAM 0. */
MEMORY {
  RESETISR (rx) : ORIGIN = 0x00200000, LENGTH = 0x10
  FLASH (rx)    : ORIGIN = 0x00200400, LENGTH = 0x3C00
  C1RAM (rw)    : ORIGIN = 0x1FFFC000, LENGTH = 0x2000
  S3RAM (rw)    : ORIGIN = 0x2000C000, LENGTH = 0x4000
  E0RAM (rw)    : ORIGIN = 0x20010000, LENGTH = 0x4000
  CMTOCPU1 (rw) : ORIGIN = 0x20082000, LENGTH = 0x800
}
ENTRY(resetISR)
SECTIONS {
  .resetisr : { KEEP(*(.resetisr)) } > RESETISR
  .vftable : ALIGN(1024) { KEEP(*(.vftable)) } > FLASH
  .text : { *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
  .data : { __data_start = .; *(.data*) . = ALIGN(4); __data_end = .; } > S3RAM AT > FLASH
  __data_load = LOADADDR(.data);
  .vtable (NOLOAD) : ALIGN(1024) { *(.bss.vectorTableRAM) } > S3RAM
  .bss (NOLOAD) : { __bss_start = .; *(.bss*) *(COMMON) . = ALIGN(4); __bss_end = .; } > S3RAM
  .results (NOLOAD) : { *(.results) } > E0RAM
  .msgram (NOLOAD) : { *(MSGRAM_CM_TO_CPU1) } > CMTOCPU1
  __stack_end = ORIGIN(C1RAM) + LENGTH(C1RAM);
  /DISCARD/ : { *(.ARM.exidx*) *(.comment) }
}
