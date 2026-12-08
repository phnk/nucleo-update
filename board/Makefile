CXX      = arm-none-eabi-g++
OBJCOPY  = arm-none-eabi-objcopy
CXXFLAGS = -std=c++20 -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 \
           -O2 -g -Wall -Wextra -fno-exceptions -fno-rtti -nostdlib \
           -fno-tree-loop-distribute-patterns \
           -Iinclude -MMD -MP
BUILD    = build

SRCS = $(wildcard *.cpp src/*.cpp)
OBJS = $(patsubst %.cpp,$(BUILD)/%.o,$(SRCS))

SLOT_A  = 0x20010000
SLOT_B  = 0x20014000
VERSION ?= 1

all: $(BUILD)/main.bin

$(BUILD)/%.o: %.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(BUILD)/main.elf: $(OBJS) stm32f401re.ld
	$(CXX) $(CXXFLAGS) -T stm32f401re.ld $(OBJS) -o $@

$(BUILD)/main.bin: $(BUILD)/main.elf
	$(OBJCOPY) -O binary $< $@

flash: $(BUILD)/main.bin
	st-flash --reset write $< 0x08000000

monitor:
	picocom -b 115200 /dev/ttyACM0

log:
	python3 utils/log.py /dev/ttyACM0

module:
	$(MAKE) -B $(BUILD)/mpc_A.bin $(BUILD)/mpc_B.bin

$(BUILD)/mpc_%.elf: modules/mpc/module.cpp include/*.h modules/module.ld
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -DVERSION=$(VERSION) $(if $(ROUNDS),-DMPC_ROUNDS=$(ROUNDS)) -T modules/module.ld -Wl,--defsym=SLOT=$(SLOT_$*) $< -o $@

$(BUILD)/mpc_%.bin: $(BUILD)/mpc_%.elf
	$(OBJCOPY) -O binary $< $@

update_log:
	$(MAKE) -B $(BUILD)/mpc_A.bin VERSION=1
	$(MAKE) -B $(BUILD)/mpc_B.bin VERSION=2
	python3 utils/log.py build/mpc_A.bin@3 build/mpc_B.bin@6

clean:
	rm -rf $(BUILD)

-include $(OBJS:.o=.d)

.PHONY: all flash monitor clean log module update_log
