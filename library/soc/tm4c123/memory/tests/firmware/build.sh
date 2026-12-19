#!/bin/sh
# Rebuild the loader test fixtures (needs gcc-arm-none-eabi). Output: ../data/
set -e
cd "$(dirname "$0")"
OUT=../data
arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 -O1 -g0 \
  -ffreestanding -nostdlib -Wl,--gc-sections -T link.ld memtest.c -o $OUT/memtest.elf
arm-none-eabi-objcopy -O binary $OUT/memtest.elf $OUT/memtest.bin
arm-none-eabi-objcopy -O ihex   $OUT/memtest.elf $OUT/memtest.hex
arm-none-eabi-objcopy -O srec   $OUT/memtest.elf $OUT/memtest.s19
arm-none-eabi-nm -n $OUT/memtest.elf > $OUT/memtest.nm.txt
