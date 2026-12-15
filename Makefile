CC       := gcc
ARM_CC   := arm-none-eabi-gcc
ARM_COPY := arm-none-eabi-objcopy
ARM_SIZE := arm-none-eabi-size

CFLAGS   := -std=c11 -Wall -Wextra -Werror -O2 -Iinclude
SANFLAGS := -std=c11 -Wall -Wextra -Werror -g -O1 -fsanitize=address,undefined -fno-omit-frame-pointer -Iinclude
ANFLAGS  := -std=c11 -Wall -Wextra -Werror -fanalyzer -Iinclude
ARMFLAGS := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
            -std=c11 -Wall -Wextra -Werror -O2 -ffunction-sections -fdata-sections \
            -fstack-usage -DSTM32F4 -Iinclude

FW_CORE_SRCS := \
	src/pid_controller.c \
	src/actuator_fsm.c \
	src/ring_buffer.c \
	src/modbus_rtu.c \
	src/nvm_store.c \
	src/actuator_modbus_map.c \
	src/actuator_app.c \
	src/hal_stm32_port.c

TARGET_SRCS := \
	src/main.c \
	target/stm32f407vg/startup_stm32f407xx.c

LDSCRIPT := target/stm32f407vg/stm32f407vg.ld
LDFLAGS  := -T $(LDSCRIPT) -nostartfiles --specs=nano.specs --specs=nosys.specs \
            -Wl,--gc-sections -Wl,-Map=build/arm/actuator_fw.map \
            -Wl,--defsym=malloc=0 -Wl,--defsym=free=0 -Wl,--defsym=calloc=0

TEST_SRC := tests/test_runner.c
TEST_BIN := test_runner

SIM_SRCS := sim/valve_plant.c sim/sil_runner.c
SIM_BIN  := sil_runner

ARM_DIR  := build/arm
ARM_SRCS := $(FW_CORE_SRCS) $(TARGET_SRCS)
ARM_OBJS := $(patsubst %.c,$(ARM_DIR)/%.o,$(ARM_SRCS))
ARM_ELF  := $(ARM_DIR)/actuator_fw.elf
ARM_BIN  := $(ARM_DIR)/actuator_fw.bin
ARM_HEX  := $(ARM_DIR)/actuator_fw.hex

.PHONY: all test sanitize analyze sil arm stack-report clean

all: test

test: $(FW_CORE_SRCS) $(TEST_SRC)
	$(CC) $(CFLAGS) $(FW_CORE_SRCS) $(TEST_SRC) -lm -o $(TEST_BIN)
	./$(TEST_BIN)

sanitize: $(FW_CORE_SRCS) $(TEST_SRC)
	$(CC) $(SANFLAGS) $(FW_CORE_SRCS) $(TEST_SRC) -lm -o $(TEST_BIN)
	./$(TEST_BIN)

analyze: $(FW_CORE_SRCS) $(TARGET_SRCS)
	mkdir -p build/analyze
	for f in $(FW_CORE_SRCS); do \
		$(CC) $(ANFLAGS) -c $$f -o build/analyze/$$(basename $$f .c).o; \
	done

sil: $(FW_CORE_SRCS) $(SIM_SRCS)
	$(CC) $(SANFLAGS) -Isim $(FW_CORE_SRCS) $(SIM_SRCS) -lm -o $(SIM_BIN)
	./$(SIM_BIN)
	python3 tools/sil_regression.py --sil-bin ./$(SIM_BIN) --self-test

arm: $(ARM_BIN) $(ARM_HEX)
	$(ARM_SIZE) --format=berkeley $(ARM_ELF)

$(ARM_ELF): $(ARM_OBJS) $(LDSCRIPT)
	$(ARM_CC) $(ARMFLAGS) $(ARM_OBJS) $(LDFLAGS) -lm -o $@

$(ARM_BIN): $(ARM_ELF)
	$(ARM_COPY) -O binary $< $@

$(ARM_HEX): $(ARM_ELF)
	$(ARM_COPY) -O ihex $< $@

$(ARM_DIR)/%.o: %.c
	mkdir -p $(dir $@)
	$(ARM_CC) $(ARMFLAGS) -c $< -o $@

stack-report: arm
	@echo "=== Worst-case per-function stack frames (bytes) ==="
	@find $(ARM_DIR) -name '*.su' -exec cat {} + | sort -t$$'\t' -k2 -nr | head -n 15

clean:
	rm -rf build $(TEST_BIN) $(TEST_BIN).exe sil_runner sil_runner.exe *.o *.su
