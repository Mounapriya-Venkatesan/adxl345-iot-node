# Builds the node firmware against the host HAL (sim/), in two versions:
#   build/node_sim_v1_1  current firmware
#   build/node_sim_v1_0  original firmware, kept to reproduce the v1.0 defects
CC      ?= gcc
CFLAGS  ?= -std=c99 -O2 -Wall -Wextra -Werror -pedantic
CPPFLAGS = -Iinclude -Isim
LDLIBS   = -lm

FW_SRC  = src/adxl345.c src/proto.c src/vib_features.c src/main.c
SIM_SRC = sim/hal_sim.c sim/adxl345_model.c
HDRS    = $(wildcard include/*.h sim/*.h)
BUILD   = build

all: $(BUILD)/node_sim_v1_1 $(BUILD)/node_sim_v1_0 $(BUILD)/test_proto

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/node_sim_v1_1: $(FW_SRC) $(SIM_SRC) $(HDRS) | $(BUILD)
	$(CC) $(CFLAGS) $(CPPFLAGS) -DFW_VERSION_MINOR=1 -o $@ $(FW_SRC) $(SIM_SRC) $(LDLIBS)

$(BUILD)/node_sim_v1_0: $(FW_SRC) $(SIM_SRC) $(HDRS) | $(BUILD)
	$(CC) $(CFLAGS) $(CPPFLAGS) -DFW_VERSION_MINOR=0 -o $@ $(FW_SRC) $(SIM_SRC) $(LDLIBS)

$(BUILD)/test_proto: tests/test_proto.c src/proto.c include/proto.h | $(BUILD)
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ tests/test_proto.c src/proto.c

test: $(BUILD)/test_proto
	./$(BUILD)/test_proto

clean:
	rm -rf $(BUILD)

.PHONY: all test clean
