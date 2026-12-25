# EK-TM4C123GXL test firmware. Needs arm-none-eabi-gcc (Arm GNU Toolchain or distro package).
#   make                 core and full variants in out/
#   make RESET_TESTS=1   also run the software and watchdog reset test at start-up
#   make golden          regenerate include/golden_expected.h with QEMU (needs qemu-system-arm)
#   make clean
CROSS   ?= arm-none-eabi-
CC      := $(CROSS)gcc
OBJCOPY := $(CROSS)objcopy
SIZE    := $(CROSS)size
VERSION ?= 1.1

ARCH    := -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16
CFLAGS  := $(ARCH) -O2 -g -ffp-contract=off -ffreestanding -fno-common -ffunction-sections -fdata-sections \
           -Wall -Wextra -Wno-unused-parameter -std=gnu11 -Iinclude -DFW_VERSION=\"$(VERSION)\"
ifeq ($(RESET_TESTS),1)
CFLAGS  += -DRESET_TESTS
endif
LDFLAGS := $(ARCH) -nostdlib -nostartfiles -T link.ld -Wl,--gc-sections
LIBS    := -lgcc

SRCS := src/startup.c src/main.c src/report.c src/board.c src/golden.c src/libc_min.c \
        src/t_core.c src/t_fpu_mem.c src/t_sysctl_gpio.c src/t_uart_timer.c \
        src/t_adc_ssi_i2c_pwm.c src/t_optional.c src/dt_setjmp.S
HDRS := $(wildcard include/*.h)

CORE := out/tm4c123gxl_tests
FULL := out/tm4c123gxl_tests_full

all: $(CORE).elf $(FULL).elf

$(CORE).elf: $(SRCS) $(HDRS) link.ld Makefile
	@mkdir -p out
	$(CC) $(CFLAGS) $(SRCS) $(LDFLAGS) -Wl,-Map=$(CORE).map $(LIBS) -o $@
	$(OBJCOPY) -O binary $@ $(CORE).bin
	$(OBJCOPY) -O ihex $@ $(CORE).hex
	$(SIZE) $@

$(FULL).elf: $(SRCS) $(HDRS) link.ld Makefile
	@mkdir -p out
	$(CC) $(CFLAGS) -DFULL_SUITES $(SRCS) $(LDFLAGS) -Wl,-Map=$(FULL).map $(LIBS) -o $@
	$(OBJCOPY) -O binary $@ $(FULL).bin
	$(OBJCOPY) -O ihex $@ $(FULL).hex
	$(SIZE) $@

golden:
	sh tools/golden_oracle/run_oracle.sh

clean:
	rm -rf out

.PHONY: all golden clean
