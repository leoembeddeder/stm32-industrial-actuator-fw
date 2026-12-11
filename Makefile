CC      := gcc
ARM_CC  := arm-none-eabi-gcc

CFLAGS  := -std=c11 -Wall -Wextra -Werror -O2 -Iinclude
ARMFLAGS := -mcpu=cortex-m4 -mthumb -std=c11 -Wall -Wextra -Werror -O2 -DSTM32F4 -Iinclude

SRCS := \
	src/pid_controller.c \
	src/actuator_fsm.c \
	src/ring_buffer.c \
	src/modbus_rtu.c \
	src/hal_stm32_port.c

TEST_SRC := tests/test_runner.c
TEST_BIN := test_runner

ARM_BUILD_DIR := build/arm
ARM_OBJS := $(patsubst src/%.c,$(ARM_BUILD_DIR)/%.o,$(SRCS))

.PHONY: all test arm clean

all: test

test: $(SRCS) $(TEST_SRC)
	$(CC) $(CFLAGS) $(SRCS) $(TEST_SRC) -o $(TEST_BIN)
	./$(TEST_BIN)

arm: $(ARM_OBJS)

$(ARM_BUILD_DIR)/%.o: src/%.c
	mkdir -p $(ARM_BUILD_DIR)
	$(ARM_CC) $(ARMFLAGS) -c $< -o $@

clean:
	rm -rf build $(TEST_BIN) $(TEST_BIN).exe *.o
