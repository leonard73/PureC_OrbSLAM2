CC := gcc
CFLAGS := -std=c99 -O2 -Wall -Wextra -Iinclude
LDFLAGS := -lm

BUILD_DIR := build
BIN_DIR := bin

CORE_SRCS := \
	src/image.c \
	src/features.c \
	src/matcher.c \
	src/stereo.c \
	src/pose.c \
	src/frame.c \
	src/tracking.c \
	src/dataset.c \
	src/vo.c

CORE_OBJS := $(patsubst src/%.c,$(BUILD_DIR)/%.o,$(CORE_SRCS))

.PHONY: all clean dirs

all: dirs $(BIN_DIR)/stereo_vo $(BIN_DIR)/stereo_calib $(BIN_DIR)/test_pose

dirs:
	@mkdir -p $(BUILD_DIR) $(BIN_DIR)

$(BUILD_DIR)/%.o: src/%.c
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/test_pose.o: tests/test_pose.c
	$(CC) $(CFLAGS) -c $< -o $@

$(BIN_DIR)/stereo_vo: $(CORE_OBJS) $(BUILD_DIR)/main.o
	$(CC) $^ -o $@ $(LDFLAGS)

$(BIN_DIR)/stereo_calib: src/stereo_calib.c
	$(CC) $(CFLAGS) $< -o $@ $(LDFLAGS)

$(BIN_DIR)/test_pose: $(CORE_OBJS) $(BUILD_DIR)/test_pose.o
	$(CC) $^ -o $@ $(LDFLAGS)

clean:
	rm -rf $(BUILD_DIR) $(BIN_DIR)
