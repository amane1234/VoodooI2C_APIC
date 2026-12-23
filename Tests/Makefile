# Host tests for the cores of VoodooI2C: the DesignWare engine, the ACPI resource parser, the interrupt policy,
# the pin list, the bus speed decision and the Native engine's event assembly (VoodooI2CCoreRust), through the same C ABI the kext links.
#
#   make test                 unit, differential and replay tests; the C/C++ side under AddressSanitizer and UBSan
#   make fuzz                 build the libFuzzer targets
#   make run-fuzz             run every fuzzer for FUZZ_SECONDS (default 60) on the corpus in corpus/<target>
#
# Needs cargo. The fuzz targets also need clang with libFuzzer (Linux: clang + libclang-rt-dev, macOS: Homebrew
# llvm; Apple's clang has no libFuzzer). Everything else builds with any C11/C++17 compiler.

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

DW_HEADERS := $(CTL)/DWI2CCore.h $(CTL)/VoodooI2CControllerConstants.hpp FakeDW.h
ACPI_HEADERS := $(ACPI)/VoodooI2CACPIResourcesParser.h $(ACPI)/linuxirq.hpp
IRQ_HEADERS := $(DEV)/VoodooI2CIrqPolicy.h $(ACPI)/linuxirq.hpp

RUST_DIR := ../VoodooI2CCoreRust
RUST_OBJ := $(RUST_DIR)/target/obj/voodoo_i2c_core.o
# A second build of the crate with coverage counters, so that libFuzzer can steer by the Rust code
FUZZ_LIB := $(RUST_DIR)/target/fuzz/release/libvoodoo_i2c_core.a
FUZZ_RUSTFLAGS := -Cpasses=sancov-module -Cllvm-args=-sanitizer-coverage-level=4 -Cllvm-args=-sanitizer-coverage-inline-8bit-counters -Cllvm-args=-sanitizer-coverage-pc-table -Cllvm-args=-sanitizer-coverage-trace-compares

TESTS := dw_unit dw_diff parser_diff irq_policy ne_diff fuzz_dw_replay fuzz_acpi_replay bus_speed pin_list pin_speed_diff
FUZZERS := fuzz_dw fuzz_acpi
DIFF_CASES ?= 30000
PARSER_CASES ?= 10000
NE_CASES ?= 200000

.PHONY: test rust-object rust-fuzz-lib fuzz run-fuzz clean

test: $(addprefix $(BUILD)/,$(TESTS))
	./$(BUILD)/dw_unit
	./$(BUILD)/dw_diff $(DIFF_CASES)
	./$(BUILD)/parser_diff $(PARSER_CASES)
	./$(BUILD)/irq_policy
	./$(BUILD)/ne_diff $(NE_CASES)
	./$(BUILD)/fuzz_dw_replay
	./$(BUILD)/fuzz_acpi_replay
	./$(BUILD)/bus_speed
	./$(BUILD)/pin_list
	./$(BUILD)/pin_speed_diff

rust-object:
	$(RUST_DIR)/build-object.sh

$(BUILD)/bus_speed: BusSpeedTests.c rust-object $(CTL)/VoodooI2CBusSpeed.h | $(BUILD)
	$(CC) $(CFLAGS) $(SANITIZE) BusSpeedTests.c $(RUST_OBJ) -o $@

$(BUILD)/pin_list: PinListTests.c rust-object $(DEV)/VoodooI2CPinList.h | $(BUILD)
	$(CC) $(CFLAGS) $(SANITIZE) PinListTests.c $(RUST_OBJ) -o $@

$(BUILD)/pin_speed_diff: PinSpeedDiff.cpp PinListReference.h BusSpeedReference.h rust-object $(DEV)/VoodooI2CPinList.h $(CTL)/VoodooI2CBusSpeed.h | $(BUILD)
	$(CXX) $(CXXFLAGS) $(SANITIZE) PinSpeedDiff.cpp $(RUST_OBJ) -o $@

$(BUILD)/dw_unit: DWI2CTests.c rust-object $(DW_HEADERS) | $(BUILD)
	$(CC) $(CFLAGS) -x c $(SANITIZE) DWI2CTests.c -x none $(RUST_OBJ) -o $@

$(BUILD)/dw_diff: DWDiff.cpp DWReference.hpp rust-object $(DW_HEADERS) | $(BUILD)
	$(CXX) $(CXXFLAGS) $(SANITIZE) DWDiff.cpp $(RUST_OBJ) -o $@

$(BUILD)/parser_diff: ParserDiff.cpp ACPIReference.hpp rust-object $(ACPI_HEADERS) | $(BUILD)
	$(CXX) $(CXXFLAGS) $(SANITIZE) ParserDiff.cpp $(RUST_OBJ) -o $@

$(BUILD)/irq_policy: IrqPolicyTests.cpp rust-object $(IRQ_HEADERS) | $(BUILD)
	$(CXX) $(CXXFLAGS) $(SANITIZE) IrqPolicyTests.cpp $(RUST_OBJ) -o $@

# The Native engine's event assembly exists only in Rust: NativeEngineReference.hpp is the code it replaced
$(BUILD)/ne_diff: NativeEngineDiff.cpp NativeEngineReference.hpp VoodooInputCompat.h rust-object | $(BUILD)
	$(CXX) $(CXXFLAGS) $(SANITIZE) NativeEngineDiff.cpp $(RUST_OBJ) -o $@

# libFuzzer needs clang; these replay the same targets with random inputs (fuzz_replay.c) on any compiler
$(BUILD)/fuzz_dw_replay: fuzz_dw.c fuzz_replay.c rust-object $(DW_HEADERS) | $(BUILD)
	$(CC) $(CFLAGS) $(SANITIZE) fuzz_dw.c fuzz_replay.c $(RUST_OBJ) -o $@

$(BUILD)/fuzz_acpi_replay: fuzz_acpi.c fuzz_replay.c rust-object $(ACPI_HEADERS) | $(BUILD)
	$(CC) $(CFLAGS) $(SANITIZE) fuzz_acpi.c fuzz_replay.c $(RUST_OBJ) -o $@

rust-fuzz-lib:
	CARGO_PROFILE_RELEASE_LTO=false RUSTFLAGS="$(FUZZ_RUSTFLAGS)" cargo build --release --lib --manifest-path $(RUST_DIR)/Cargo.toml --target-dir $(RUST_DIR)/target/fuzz

fuzz: $(addprefix $(BUILD)/,$(FUZZERS))

$(BUILD)/fuzz_dw: fuzz_dw.c fuzz_stubs.c rust-fuzz-lib $(DW_HEADERS) | $(BUILD)
	$(CC) $(CFLAGS) $(SANITIZE) -fsanitize=fuzzer fuzz_dw.c fuzz_stubs.c $(FUZZ_LIB) -o $@

$(BUILD)/fuzz_acpi: fuzz_acpi.c fuzz_stubs.c rust-fuzz-lib $(ACPI_HEADERS) | $(BUILD)
	$(CC) $(CFLAGS) $(SANITIZE) -fsanitize=fuzzer fuzz_acpi.c fuzz_stubs.c $(FUZZ_LIB) -o $@

run-fuzz: fuzz
	@for f in $(FUZZERS); do \
		mkdir -p corpus/$$f $(BUILD)/corpus/$$f; \
		echo "== $$f ($(FUZZ_SECONDS) s)"; \
		./$(BUILD)/$$f -max_total_time=$(FUZZ_SECONDS) -print_final_stats=1 $(BUILD)/corpus/$$f corpus/$$f || exit 1; \
	done

$(BUILD):
	mkdir -p $@

clean:
	rm -rf $(BUILD)
