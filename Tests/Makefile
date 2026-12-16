# Host tests for the C parts of VoodooI2C: the DesignWare engine (VoodooI2CController/DWI2CCore.c), the
# ACPI resource parser and the interrupt policy. They compile the same C files the kext links.
#
#   make test                 unit and differential tests under AddressSanitizer and UBSan
#   make fuzz                 build the libFuzzer targets
#   make run-fuzz             run every fuzzer for FUZZ_SECONDS (default 60) on the corpus in corpus/<target>
#
# Needs clang with libFuzzer for the fuzz targets (Linux: clang + libclang-rt-dev, macOS: Homebrew llvm;
# Apple's clang has no libFuzzer). Everything else builds with any C11/C++17 compiler.

ifeq ($(origin CC),default)
CC := clang
endif
ifeq ($(origin CXX),default)
CXX := clang++
endif
FUZZ_SECONDS ?= 60
CTL := ../VoodooI2C/VoodooI2C/VoodooI2CController
DEV := ../VoodooI2C/VoodooI2C/VoodooI2CDevice
ACPI := ../Dependencies/VoodooI2CACPIResourcesParser
BUILD := build

WARN := -Wall -Wextra -Werror
INC := -I$(CTL) -I$(DEV) -I$(ACPI) -I.
CFLAGS := -std=c11 -O1 -g $(WARN) $(INC)
CXXFLAGS := -std=c++17 -O1 -g $(WARN) -Wno-unused-parameter -Wno-non-c-typedef-for-linkage $(INC)
SANITIZE := -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer

DW_SRC := $(CTL)/DWI2CCore.c
DW_HEADERS := $(CTL)/DWI2CCore.h $(CTL)/VoodooI2CControllerConstants.hpp FakeDW.h
ACPI_SRC := $(ACPI)/VoodooI2CACPIResourcesParser.c
ACPI_HEADERS := $(ACPI)/VoodooI2CACPIResourcesParser.h $(ACPI)/linuxirq.hpp
IRQ_SRC := $(DEV)/VoodooI2CIrqPolicy.c
IRQ_HEADERS := $(DEV)/VoodooI2CIrqPolicy.h $(ACPI)/linuxirq.hpp

RUST_DIR := ../VoodooI2CCoreRust
RUST_OBJ := $(RUST_DIR)/target/obj/voodoo_i2c_core.o
RBUILD := build-rust

TESTS := dw_unit dw_diff parser_diff irq_policy bus_speed pin_list
FUZZERS := fuzz_dw fuzz_acpi
DIFF_CASES ?= 30000
PARSER_CASES ?= 10000
NE_CASES ?= 200000

.PHONY: test test-rust rust-object fuzz run-fuzz clean

test: $(addprefix $(BUILD)/,$(TESTS))
	./$(BUILD)/dw_unit
	./$(BUILD)/dw_diff $(DIFF_CASES)
	./$(BUILD)/parser_diff $(PARSER_CASES)
	./$(BUILD)/irq_policy
	./$(BUILD)/bus_speed
	./$(BUILD)/pin_list

$(BUILD)/bus_speed: BusSpeedTests.c $(CTL)/VoodooI2CBusSpeed.h | $(BUILD)
	$(CC) $(CFLAGS) $(SANITIZE) BusSpeedTests.c -o $@

$(BUILD)/pin_list: PinListTests.c $(DEV)/VoodooI2CPinList.h | $(BUILD)
	$(CC) $(CFLAGS) $(SANITIZE) PinListTests.c -o $@

$(BUILD)/dw_unit: DWI2CTests.c $(DW_SRC) $(DW_HEADERS) | $(BUILD)
	$(CC) $(CFLAGS) -x c $(SANITIZE) DWI2CTests.c $(DW_SRC) -o $@

$(BUILD)/dw_diff: DWDiff.cpp DWReference.hpp $(DW_SRC) $(DW_HEADERS) | $(BUILD)
	$(CC) $(CFLAGS) $(SANITIZE) -c $(DW_SRC) -o $(BUILD)/DWI2CCore_diff.o
	$(CXX) $(CXXFLAGS) $(SANITIZE) DWDiff.cpp $(BUILD)/DWI2CCore_diff.o -o $@

$(BUILD)/parser_diff: ParserDiff.cpp ACPIReference.hpp $(ACPI_SRC) $(ACPI_HEADERS) | $(BUILD)
	$(CC) $(CFLAGS) $(SANITIZE) -c $(ACPI_SRC) -o $(BUILD)/parser.o
	$(CXX) $(CXXFLAGS) $(SANITIZE) ParserDiff.cpp $(BUILD)/parser.o -o $@

$(BUILD)/irq_policy: IrqPolicyTests.cpp $(IRQ_SRC) $(IRQ_HEADERS) | $(BUILD)
	$(CC) $(CFLAGS) $(SANITIZE) -c $(IRQ_SRC) -o $(BUILD)/irq.o
	$(CXX) $(CXXFLAGS) $(SANITIZE) IrqPolicyTests.cpp $(BUILD)/irq.o -o $@

# The same tests against the Rust ports (VoodooI2CCoreRust) instead of the C files: the DesignWare engine (unit,
# differential against the original C++ implementation, fuzz replay), the ACPI parser (differential, fuzz replay) and
# the interrupt policy (truth table). The Rust object contains all three.
RUST_TESTS := dw_unit dw_diff parser_diff irq_policy ne_diff fuzz_dw_replay fuzz_acpi_replay bus_speed pin_list

test-rust: $(addprefix $(RBUILD)/,$(RUST_TESTS))
	./$(RBUILD)/dw_unit
	./$(RBUILD)/dw_diff $(DIFF_CASES)
	./$(RBUILD)/parser_diff $(PARSER_CASES)
	./$(RBUILD)/irq_policy
	./$(RBUILD)/ne_diff $(NE_CASES)
	./$(RBUILD)/fuzz_dw_replay
	./$(RBUILD)/fuzz_acpi_replay
	./$(RBUILD)/bus_speed
	./$(RBUILD)/pin_list

rust-object:
	$(RUST_DIR)/build-object.sh

$(RBUILD)/bus_speed: BusSpeedTests.c $(CTL)/VoodooI2CBusSpeed.h | $(RBUILD)
	$(CC) $(CFLAGS) $(SANITIZE) BusSpeedTests.c -o $@

$(RBUILD)/pin_list: PinListTests.c $(DEV)/VoodooI2CPinList.h | $(RBUILD)
	$(CC) $(CFLAGS) $(SANITIZE) PinListTests.c -o $@

$(RBUILD)/dw_unit: DWI2CTests.c rust-object $(DW_HEADERS) | $(RBUILD)
	$(CC) $(CFLAGS) -x c $(SANITIZE) DWI2CTests.c -x none $(RUST_OBJ) -o $@

$(RBUILD)/dw_diff: DWDiff.cpp DWReference.hpp rust-object $(DW_HEADERS) | $(RBUILD)
	$(CXX) $(CXXFLAGS) $(SANITIZE) DWDiff.cpp $(RUST_OBJ) -o $@

$(RBUILD)/parser_diff: ParserDiff.cpp ACPIReference.hpp rust-object $(ACPI_HEADERS) | $(RBUILD)
	$(CXX) $(CXXFLAGS) $(SANITIZE) ParserDiff.cpp $(RUST_OBJ) -o $@

$(RBUILD)/irq_policy: IrqPolicyTests.cpp rust-object $(IRQ_HEADERS) | $(RBUILD)
	$(CXX) $(CXXFLAGS) $(SANITIZE) IrqPolicyTests.cpp $(RUST_OBJ) -o $@

# The Native engine's event assembly exists only in Rust: NativeEngineReference.hpp is the code it replaced
$(RBUILD)/ne_diff: NativeEngineDiff.cpp NativeEngineReference.hpp VoodooInputCompat.h rust-object | $(RBUILD)
	$(CXX) $(CXXFLAGS) $(SANITIZE) NativeEngineDiff.cpp $(RUST_OBJ) -o $@

# libFuzzer needs clang; these replay the same targets with random inputs (fuzz_replay.c) on any compiler
$(RBUILD)/fuzz_dw_replay: fuzz_dw.c fuzz_replay.c rust-object $(DW_HEADERS) | $(RBUILD)
	$(CC) $(CFLAGS) $(SANITIZE) fuzz_dw.c fuzz_replay.c $(RUST_OBJ) -o $@

$(RBUILD)/fuzz_acpi_replay: fuzz_acpi.c fuzz_replay.c rust-object $(ACPI_HEADERS) | $(RBUILD)
	$(CC) $(CFLAGS) $(SANITIZE) fuzz_acpi.c fuzz_replay.c $(RUST_OBJ) -o $@

$(RBUILD):
	mkdir -p $@

fuzz: $(addprefix $(BUILD)/,$(FUZZERS))

$(BUILD)/fuzz_dw: fuzz_dw.c $(DW_SRC) $(DW_HEADERS) | $(BUILD)
	$(CC) $(CFLAGS) $(SANITIZE) -fsanitize=fuzzer fuzz_dw.c $(DW_SRC) -o $@

$(BUILD)/fuzz_acpi: fuzz_acpi.c $(ACPI_SRC) $(ACPI_HEADERS) | $(BUILD)
	$(CC) $(CFLAGS) $(SANITIZE) -fsanitize=fuzzer fuzz_acpi.c $(ACPI_SRC) -o $@

run-fuzz: fuzz
	@for f in $(FUZZERS); do \
		mkdir -p corpus/$$f $(BUILD)/corpus/$$f; \
		echo "== $$f ($(FUZZ_SECONDS) s)"; \
		./$(BUILD)/$$f -max_total_time=$(FUZZ_SECONDS) -print_final_stats=1 $(BUILD)/corpus/$$f corpus/$$f || exit 1; \
	done

$(BUILD):
	mkdir -p $@

clean:
	rm -rf $(BUILD) $(RBUILD)
