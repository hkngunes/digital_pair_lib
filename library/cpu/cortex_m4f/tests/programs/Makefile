# Builds the core test programs (needs arm-none-eabi-gcc). Prebuilt ELFs are kept
# in this folder so the unit tests run without the cross compiler.
CC = arm-none-eabi-gcc
CFLAGS = -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 -O1 -g -nostdlib -ffreestanding -fno-builtin
LD = ../difftest/link.ld
all: exc_test.elf exc_test2.elf sc_test_prog.elf newlib_test.elf
%.elf: %.c rt.h $(LD)
	$(CC) $(CFLAGS) -T $(LD) $< -o $@
qemu-%: %.elf
	qemu-system-arm -M mps2-an386 -cpu cortex-m4 -nographic -monitor none -serial none -semihosting-config enable=on,target=native,userspace=on -kernel $< 2>&1
newlib_test.elf: newlib_test.c newlib.ld
	$(CC) -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 -O2 -g --specs=rdimon.specs -T newlib.ld $< -lm -o $@
