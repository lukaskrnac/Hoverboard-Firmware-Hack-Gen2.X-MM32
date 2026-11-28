# GCC build for the MindMotion hoverboard firmware.
#   make                  main firmware build/spin05/hoverboard.{elf,bin,hex} for the MM32SPIN05
#   make MCU=F031         another MCU: SPIN05 (default), SPIN06, SPIN25, F031; output in build/<mcu>/
#   make pinfinder        PinFinder build/<mcu>/pinfinder.{elf,bin,hex}
#   make both             main firmware and PinFinder for MCU
#   make targets          main firmware and PinFinder for every MCU
#   make release          targets, then the images copied to ../release/<mcu>/
#   make CROSS=/path/to/arm-none-eabi-    use a toolchain that is not on PATH
#   make flash            flash over SWD with pyOCD (../tools/mm32flash.py, keeps the board config)
#   make flash-pinfinder
#   make clean            this MCU's build;  make clean-all: every MCU and ../release
#   make help

CROSS   ?= arm-none-eabi-
CC      := $(CROSS)gcc
OBJCOPY := $(CROSS)objcopy
SIZE    := $(CROSS)size
# the images fill the 31 KB to ~100 B; other GCC versions generate other sizes (13.3.1: SPIN05 56 B more,
# 15.2.1: 388 B more = does not fit)
GCC_VERSION := $(shell $(CC) -dumpversion 2>/dev/null)
ifneq ($(filter-out 14.2.1,$(GCC_VERSION)),)
$(warning warning: $(CC) $(GCC_VERSION): this firmware is sized for 14.2.1 (Arm GNU Toolchain 14.2.Rel1), it may not fit)
endif

# All MCUs share the SPIN05 register headers and HAL: their peripherals have the same register layout
# (compared in the vendor SVD files). They differ in the pin tables (hardware.c), the clock (SPIN25: PLL)
# and the op-amps (SPIN25: enabled per configured pin). Every image uses the same 32 KB layout (31 KB
# code, the config in the last 1 KB page) and 4 KB of RAM, the smallest of the four, so the tools and the
# config address are the same on every board.
MCUS    := SPIN05 SPIN06 SPIN25 F031
MCU     ?= SPIN05
ifeq ($(filter $(MCU),$(MCUS)),)
$(error MCU=$(MCU): one of $(MCUS))
endif
mcu_dir  = $(shell echo $(1) | tr A-Z a-z)
BUILD   := build/$(call mcu_dir,$(MCU))
TARGET  := $(BUILD)/hoverboard
LDSCRIPT := Device/MM32SPIN0x/Source/mm32spin05.ld

# The link order is fixed: with -flto it changes GCC's inlining, and the image size with it (SPIN05 31648 B
# in this order, 31800 B = 56 B too big with FOC_Math.c first). $(wildcard) is sorted differently by each
# make (case-insensitive in a Linux UTF-8 locale, byte order with LC_ALL=C and on Windows), so Src/ is listed
# by hand (a new file goes in here) and the other lists, all lower case, are $(sort)ed (byte order).
HAL_SRC := $(sort $(wildcard Library/MM32SPIN05/HAL_Lib/Src/*.c))
SRC := $(addprefix Src/,bldc.c calculation.c cansimple.c delay.c foc.c FOC_Math.c hallhandle.c hardware.c \
         i2chw.c imu.c imumath.c initialize.c inputmode.c interrupt.c ipark.c main.c pwm_gen.c \
         remoteUartBus.c sim_eeprom.c softfloat.c uart.c) \
       $(HAL_SRC) \
       Device/MM32SPIN0x/Source/system_mm32spin05.c \
       Device/MM32SPIN0x/Source/startup_mm32spin0x_gcc.c
ASRC := Src/hwdiv.S
# a source in Src/ that is in neither list (Src/i2c.c is PinFinder's) would silently be left out
SRC_MISSING := $(filter-out $(SRC) Src/i2c.c,$(wildcard Src/*.c))
ifneq ($(SRC_MISSING),)
$(error $(SRC_MISSING) not in SRC (Makefile))
endif

# vendor and CMSIS headers as system headers: their warnings are not ours to fix
INC := -IInc -isystem Library/MM32SPIN05/HAL_Lib/Inc -isystem Device/MM32SPIN0x/Include -isystem Device/CMSIS/Include

ARCH    := -mcpu=cortex-m0 -mthumb
# -fno-strict-aliasing: the vendor HAL type-puns peripheral pointers (*(u32*)&gpio)
# -flto: 3 KB less flash (of 30 KB); the SWD tools still find the globals by name
CFLAGS  := $(ARCH) -Os -flto -g3 -std=gnu11 -ffunction-sections -fdata-sections -fno-common \
           -fno-strict-aliasing -Wall $(INC) -DMCU_$(MCU) -DNO_FOC
# make TRACE=1: the FOC capture buffer for SWD tools (foc.c, 768 bytes of RAM)
ifeq ($(TRACE),1)
CFLAGS  += -DFOC_TRACE
endif
# stricter for our own code (Src/, startup); the vendor HAL sources keep -Wall
WARN    := -Wextra -Wshadow -Wstrict-prototypes -Wmissing-prototypes -Wundef
$(BUILD)/Src/%.o $(BUILD)/Device/MM32SPIN0x/Source/startup_mm32spin0x_gcc.o: CFLAGS += $(WARN)
# -nostartfiles: startup_mm32spin0x_gcc.c is the startup; newlib's crt0 pulled in exit() and stdio
LDFLAGS := $(ARCH) -Os -flto -T$(LDSCRIPT) --specs=nano.specs --specs=nosys.specs -nostartfiles -Wl,--gc-sections \
           -Wl,-Map=$(TARGET).map -Wl,--print-memory-usage

OBJ := $(addprefix $(BUILD)/,$(SRC:.c=.o) $(ASRC:.S=.o))
DEP := $(OBJ:.o=.d)

all: $(TARGET).bin $(TARGET).hex

# objects and the link depend on this Makefile and on the flags used (TRACE=1, CROSS on the command line):
# a flag change rebuilds everything
FLAGS_STAMP := $(BUILD)/flags.txt
$(shell mkdir -p $(BUILD); echo '$(CC) $(CFLAGS)' | cmp -s - $(FLAGS_STAMP) || echo '$(CC) $(CFLAGS)' > $(FLAGS_STAMP))
$(BUILD)/%.o: %.c Makefile $(FLAGS_STAMP)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -MMD -MP -c $< -o $@

$(BUILD)/%.o: %.S Makefile $(FLAGS_STAMP)
	@mkdir -p $(dir $@)
	$(CC) $(ARCH) -c $< -o $@

$(TARGET).elf: $(OBJ) $(LDSCRIPT) Makefile $(FLAGS_STAMP)
	$(CC) $(LDFLAGS) $(OBJ) -lm -o $@
	$(SIZE) $@

$(TARGET).bin: $(TARGET).elf
	$(OBJCOPY) -O binary $< $@

$(TARGET).hex: $(TARGET).elf
	$(OBJCOPY) -O ihex $< $@

# Windows Python installs (python.org, Anaconda) have no python3 command
ifeq ($(OS),Windows_NT)
PYTHON ?= python
else
PYTHON ?= python3
endif
flash: $(TARGET).bin
	$(PYTHON) ../tools/mm32flash.py $<

# PinFinder: a separate image (the main firmware has no room for it) built from PinFinder/ and the shared
# hardware, config, uart and startup code. make pinfinder / make flash-pinfinder
PF       := $(BUILD)/pinfinder
PF_SRC   := Src/hardware.c Src/initialize.c Src/sim_eeprom.c Src/uart.c Src/i2c.c Src/imumath.c \
            $(HAL_SRC) \
            Device/MM32SPIN0x/Source/system_mm32spin05.c Device/MM32SPIN0x/Source/startup_mm32spin0x_gcc.c
# PinFinder's own sources are compiled from copies with the messages compressed (../tools/pfstrings.py,
# expanded by out() and eq()); the config names too (the copy of cfgnames.h there is found first); pfdict.c
# is the pair table
PF_C     := $(sort $(wildcard PinFinder/*.c))
PFZ      := $(BUILD)/pfz
PFZ_SRC  := $(addprefix $(PFZ)/,$(notdir $(PF_C)) pfdict.c)
PF_OBJ   := $(addprefix $(BUILD)/,$(PF_SRC:.c=.o) Src/hwdiv.o) $(PFZ_SRC:.c=.o)
$(PFZ)/%.o: CFLAGS += $(WARN) -IPinFinder

$(PFZ)/stamp: $(PF_C) PinFinder/cfgnames.h ../tools/pfstrings.py
	$(PYTHON) ../tools/pfstrings.py $(PFZ) $(PF_C) PinFinder/cfgnames.h
	@echo stamp> $@
$(PFZ_SRC): $(PFZ)/stamp ;

$(PFZ)/%.o: $(PFZ)/%.c Makefile $(FLAGS_STAMP)
	$(CC) $(CFLAGS) -MMD -MP -c $< -o $@

pinfinder: $(PF).bin $(PF).hex

both: all pinfinder

# -flto-partition=none: one LTO unit, 176 B less (PinFinder is at the flash limit)
$(PF).elf: $(PF_OBJ) $(LDSCRIPT) Makefile $(FLAGS_STAMP)
	$(CC) $(subst $(TARGET).map,$(PF).map,$(LDFLAGS)) -flto-partition=none $(PF_OBJ) -o $@
	$(SIZE) $@

$(PF).bin: $(PF).elf
	$(OBJCOPY) -O binary $< $@

$(PF).hex: $(PF).elf
	$(OBJCOPY) -O ihex $< $@

flash-pinfinder: $(PF).bin
	$(PYTHON) ../tools/mm32flash.py $<

clean:
	rm -rf $(BUILD)

clean-all:
	rm -rf build ../release

targets:
	@set -e; for m in $(MCUS); do echo "== $$m"; $(MAKE) --no-print-directory MCU=$$m both; done

RELEASE := ../release
release: targets
	@set -e; for m in $(MCUS); do d=$(RELEASE)/$$(echo $$m | tr A-Z a-z); mkdir -p $$d; \
	  cp build/$$(echo $$m | tr A-Z a-z)/hoverboard.bin build/$$(echo $$m | tr A-Z a-z)/hoverboard.hex \
	     build/$$(echo $$m | tr A-Z a-z)/pinfinder.bin build/$$(echo $$m | tr A-Z a-z)/pinfinder.hex $$d/; done
	@ls -l $(RELEASE)/*

help:
	@sed -n '2,/^$$/{s/^# \{0,1\}//;p}' < Makefile

.PHONY: all both clean clean-all flash pinfinder flash-pinfinder targets release help
-include $(PF_OBJ:.o=.d)
-include $(DEP)
