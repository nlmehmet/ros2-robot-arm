.DEFAULT_GOAL := all

CROSS_COMPILE ?= arm-none-eabi-
HOST_CC ?= cc
HOST_CXX ?= c++
OPENCM3 ?= ../../build/stm32_joystick/libopencm3
BUILD ?= ../../build/stm32_joystick
OPENCM3_REV := a3977e14519e4cff8d1feb96445655465797908b
OPENCM3_LIB := $(OPENCM3)/lib/libopencm3_stm32f1.a
HOST_CODEC := ../../src/robot_arm_control
TARGET := $(BUILD)/stm32_joystick
ARCH := -mcpu=cortex-m3 -mthumb
WARN := -Wall -Wextra -Werror
OBJECTS := $(addprefix $(BUILD)/,main.o joystick.o usb_cdc.o)

.PHONY: all check-dependency size test
all: check-dependency $(TARGET).elf $(TARGET).hex $(TARGET).bin size

check-dependency:
	@test "$$(git -C "$(OPENCM3)" rev-parse HEAD 2>/dev/null)" = "$(OPENCM3_REV)" || { \
		echo "Set OPENCM3 to a libopencm3 checkout at $(OPENCM3_REV)" >&2; exit 1; }
	@git -C "$(OPENCM3)" diff --quiet HEAD -- || { \
		echo "libopencm3 has tracked changes" >&2; exit 1; }

$(OPENCM3_LIB): | check-dependency
	$(MAKE) -C "$(OPENCM3)" TARGETS=stm32/f1 PREFIX="$(CROSS_COMPILE)" DEBUG_FLAGS=

$(BUILD):
	mkdir -p "$@"

$(BUILD)/%.o: %.c $(OPENCM3_LIB) Makefile | $(BUILD)
	$(CROSS_COMPILE)gcc $(ARCH) -std=c11 $(WARN) -Os -ffreestanding \
		-ffunction-sections -fdata-sections -DSTM32F1 -I"$(OPENCM3)/include" \
		$(CPPFLAGS) -MMD -MP -c "$<" -o "$@"

$(TARGET).elf: $(OBJECTS) stm32f103c8.ld $(OPENCM3)/lib/cortex-m-generic.ld $(OPENCM3_LIB) Makefile
	$(CROSS_COMPILE)gcc $(ARCH) -nostartfiles -T stm32f103c8.ld -L"$(OPENCM3)/lib" \
		-Wl,--gc-sections,--print-memory-usage,-Map,$(TARGET).map -o "$@" \
		$(OBJECTS) -lopencm3_stm32f1

$(TARGET).hex: $(TARGET).elf
	$(CROSS_COMPILE)objcopy -O ihex "$<" "$@"

$(TARGET).bin: $(TARGET).elf
	$(CROSS_COMPILE)objcopy -O binary "$<" "$@"

size: $(TARGET).elf $(TARGET).bin
	$(CROSS_COMPILE)size "$<"
	@wc -c "$(TARGET).bin"

$(BUILD)/joystick_host.o: joystick.c joystick.h | $(BUILD)
	$(HOST_CC) -std=c11 $(WARN) -c "$<" -o "$@"

$(BUILD)/test_joystick: test_joystick.cpp $(BUILD)/joystick_host.o \
		$(HOST_CODEC)/src/joystick_protocol.cpp $(HOST_CODEC)/src/crc16.hpp \
		$(HOST_CODEC)/include/robot_arm_control/joystick_protocol.hpp
	$(HOST_CXX) -std=c++17 $(WARN) -I"$(HOST_CODEC)/include" \
		test_joystick.cpp $(BUILD)/joystick_host.o $(HOST_CODEC)/src/joystick_protocol.cpp -o "$@"

test: $(BUILD)/test_joystick
	"$<"

-include $(OBJECTS:.o=.d)
