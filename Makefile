TOOLDIR ?= $(lastword $(sort $(wildcard $(HOME)/snap/code/*/.local/share/stm32cube/bundles/gnu-tools-for-stm32/*/bin)))
PREFIX  := $(if $(TOOLDIR),$(TOOLDIR)/,)arm-none-eabi-
CC      := $(PREFIX)gcc
OBJCOPY := $(PREFIX)objcopy
SIZE    := $(PREFIX)size

BAUD ?= 2000000

CPU    := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CFLAGS := $(CPU) -O2 -g -Wall -Wextra -ffunction-sections -fdata-sections \
          -DSTM32F446xx -DBAUD=$(BAUD) -Ivendor/cmsis_core -Ivendor/cmsis_device
LDFLAGS := $(CPU) -Tvendor/STM32F446XX_FLASH.ld --specs=nano.specs --specs=nosys.specs \
           -Wl,--gc-sections

SRCS := src/main.c vendor/system_stm32f4xx.c vendor/startup_stm32f446xx.s

all: build/cam.bin

build/cam.elf: $(SRCS) src/camera_regs.h Makefile
	@mkdir -p build
	$(CC) $(CFLAGS) $(SRCS) $(LDFLAGS) -o $@
	$(SIZE) $@

build/cam.bin: build/cam.elf
	$(OBJCOPY) -O binary $< $@

flash: build/cam.bin
	st-flash --reset write $< 0x08000000

clean:
	rm -rf build

.PHONY: all flash clean
