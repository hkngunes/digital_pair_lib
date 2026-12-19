# EK-TM4C123GXL canlı izleme demosu (LED'ler, düğmeler, PWM, UART). arm-none-eabi-gcc gerekir.
#   make          -> out/tm4c123gxl_demo.elf (+ .bin, .hex)
#   make clean
CROSS   ?= arm-none-eabi-
CC      := $(CROSS)gcc
OBJCOPY := $(CROSS)objcopy
SIZE    := $(CROSS)size
ARCH    := -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16
CFLAGS  := $(ARCH) -O2 -g -ffreestanding -fno-common -ffunction-sections -fdata-sections \
           -Wall -Wextra -std=gnu11 -I../tm4c123gxl-tests/include
LDFLAGS := $(ARCH) -nostdlib -nostartfiles -T demo.ld -Wl,--gc-sections
OUT     := out/tm4c123gxl_demo

all: $(OUT).elf

$(OUT).elf: src/demo.c demo.ld Makefile
	@mkdir -p out
	$(CC) $(CFLAGS) src/demo.c $(LDFLAGS) -Wl,-Map=$(OUT).map -lgcc -o $@
	$(OBJCOPY) -O binary $@ $(OUT).bin
	$(OBJCOPY) -O ihex $@ $(OUT).hex
	$(SIZE) $@

clean:
	rm -rf out
.PHONY: all clean
