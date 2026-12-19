#!/bin/sh
# Build and run the framework self-test on QEMU (mps2-an386, Cortex-M4F).
# Run from the firmware folder: sh tools/qemu_selftest/run.sh
set -e
OUT=$(mktemp -d)
arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 -O2 -g -ffp-contract=off \
  -ffreestanding -ffunction-sections -fdata-sections -Iinclude \
  src/startup.c src/report.c src/board.c src/golden.c src/libc_min.c src/t_core.c src/t_fpu_mem.c \
  src/dt_setjmp.S tools/qemu_selftest/qemu_main.c \
  -nostdlib -nostartfiles -T link.ld -Wl,--gc-sections -lgcc -o "$OUT/selftest.elf"
timeout 60 qemu-system-arm -M mps2-an386 -nographic -semihosting-config enable=on,target=native \
  -kernel "$OUT/selftest.elf" | tr -d '\r'
rm -rf "$OUT"
