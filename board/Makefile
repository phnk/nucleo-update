CXX      = arm-none-eabi-g++
OBJCOPY  = arm-none-eabi-objcopy
CXXFLAGS = -std=c++20 -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 \
           -O2 -g -Wall -Wextra -fno-exceptions -fno-rtti -nostdlib \
           -fno-tree-loop-distribute-patterns \
           -Iinclude -MMD -MP
BUILD    = build

# Every .cpp in this folder and in src/
SRCS = $(wildcard *.cpp src/*.cpp)
OBJS = $(patsubst %.cpp,$(BUILD)/%.o,$(SRCS))

all: $(BUILD)/main.bin

# Compile each .cpp on its own into build/
$(BUILD)/%.o: %.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

# Link them together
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

clean:
	rm -rf $(BUILD)

-include $(OBJS:.o=.d)

.PHONY: all flash monitor clean log
