# Core tests

The host tests for the Rust cores ([VoodooI2CCoreRust](../VoodooI2CCoreRust/README.md)). They link the same Rust object as the kext, through the C headers the drivers use.

| Core | What it holds | C++ side |
|---|---|---|
| `dw.rs` (`DWI2CCore.h`) | The DesignWare I2C engine: interrupt handling, TX/RX FIFO feeding and draining, the enable handshake, transfer sequencing with its completion wait, bus timing | `VoodooI2CControllerDriver.cpp` |
| `irq.rs` (`VoodooI2CIrqPolicy.h`) | Which interrupt a device nub uses (APIC, GPIO or polling), the pins above `0x2f` rule, the pad-lock switch, `-vi2c-force-apic`/`-vi2c-force-polling` | `VoodooI2CDeviceNub.cpp` |
| `acpi.rs` (`VoodooI2CACPIResourcesParser.h`) | Parser for the firmware's resource template (I2C slave, GpioInt, GpioIo) | `VoodooI2CDeviceNub.cpp` |

The event assembly of the native multitouch engine (`Multitouch Support/Native/VoodooI2CNativeEngineCore.h`) exists only in Rust, and `NativeEngineDiff.cpp` compares it with `NativeEngineReference.hpp`, the code it replaced: 200,000 random events (a stylus first or not, missing transducers, palms, buttons, the full 16-bit range, more transducers than fit) must give the same `VoodooInputEvent` and the same number of Force Click questions.

```bash
make -C Tests test
```

Needs cargo. The C/C++ test code is built with AddressSanitizer, UBSan and `-Werror`; the Rust object itself is not instrumented.

| Test | What it checks |
|---|---|
| `dw_unit` | The wire format (bytes, STOP and RESTART placement, FIFO limits), timing math, the lost-wakeup fix, timeouts, aborts, argument checks, the AMD mask workaround, on a simulated controller (`FakeDW.h`) |
| `dw_diff` | The engine against the original C++ (`DWReference.hpp`, copied from commit bcba6cb) on random scenarios: the same register accesses, delays, sleeps and log lines in the same order, the same results and data. Scenarios vary FIFO depths, interrupt delivery (also the ISR beating the caller to its sleep), NACKs, a spurious STOP, a lying RXFLR, a powered-off controller, a stuck enable handshake, a busy bus and 10-bit addressing |
| `parser_diff` | The parser against the original C++ (`ACPIReference.hpp`) on generated and damaged resource templates. The original read past the buffer on truncated input; those inputs only have to stay inside the buffer. 270,000 bytes of tiny descriptors are parsed without recursion |
| `irq_policy` | Every combination of firmware declarations, boot arguments and pad state (71,680 combinations) against the original selection logic, including the log lines and the Interrupt Mode property |
| `bus_speed`, `pin_list` | Explicit expectations for the bus speed decision and the pin list boot argument |
| `pin_speed_diff` | Both against the original C (`PinListReference.h`, `BusSpeedReference.h`) on random input |

## Fuzzing

```bash
make -C Tests run-fuzz FUZZ_SECONDS=300
```

| Target | Covers |
|---|---|
| `fuzz_dw` | Random controller configuration, faults and message lists. Message buffers are exact-size heap blocks. With an honest controller the transfer must succeed and put exactly the right commands on the wire |
| `fuzz_acpi` | The resource parser on arbitrary bytes in an exact-size buffer |

`run-fuzz` builds the crate a second time with coverage counters (`target/fuzz`), so that libFuzzer follows the Rust code.

libFuzzer needs clang with its runtime: on Linux `clang` and `libclang-rt-dev`, on macOS Homebrew `llvm` (Apple's clang has no libFuzzer). The tests build with any C11/C++17 compiler. The workflow `.github/workflows/tests.yml` runs everything on every push that touches these files.

## Behavior that is deliberately unchanged

The ported engine is a move, not a rewrite: the register access sequence is identical to the C++ it replaces, including its known limits (a STOP before all messages are written ends the transfer with an error; the whole message list must use one address). The parser treats every descriptor as a large resource, as before.

## Where the cores deliberately differs from the code it replaced

The differential tests require identical behaviour, with these exceptions (each is stated in the reference or the test that covers it):

- **Transfer wait slice (dw.rs).** The sleep slice of a transfer is 2 ms (`DWI2C_WAIT_SLICE_NS`), was 10 ms. An interrupt that completes a transfer between the completion check and the sleep loses its wakeup; the slice is the stall that costs. `DWReference.hpp` uses the same slice.
- **Message list forgotten after a transfer (dw.rs).** The list is on the caller's stack. After a transfer ended (or timed out) the bus kept pointing at it, so a late interrupt walked a dangling pointer. `DWReference.hpp` clears the same fields.
- **Master still active after the transfer (dw.rs).** Linux `i2c_dw_is_controller_active()`: if `IC_STATUS.MASTER_ACTIVITY` stays set for 20 ms after the STOP, the controller is re-initialised instead of being disabled. `DWReference.hpp` does the same (`masterStillActive()`); `FakeDW.h` can keep the status bit set (`master_busy_left`).
- **SDA hold time in standard mode (dw.rs).** On a 100 kHz bus the SDA hold time of the ACPI tables is the one of `SSCN` (`dwi2c_props.standard_mode`), as in Linux. The original always ran in fast mode and used `FMCN`; `dw_diff` compares fast mode, `dw_unit` checks both.
- **No GPIO controller (VoodooI2CDeviceNub).** A device with an APIC pin held back for GPIO uses that pin when VoodooGPIO is not there; the original gave the device up. `irq_policy` checks these combinations on their own.
- **Small ACPI resources (acpi.rs).** IRQ, DMA, I/O and End Tag descriptors are skipped by their own length; the original read them as large descriptors and lost its place. Fields of an I2C or GPIO descriptor must lie inside the descriptor. `ParserDiff.cpp` compares only buffers on which both parsers must agree (`shared_domain()`) and pins the rest down in `test_new_semantics()`.
- **Buttons behind a stylus (ne.rs).** The pad's buttons are read from the first finger. The original read the first transducer, which is the stylus when there is one, and marked no finger as pressed. The HID driver writes them to the same place.
- **Palms and the thumb (ne.rs).** A palm is never made the thumb, and nothing is marked when no valid touch is left. The original could turn a palm into the thumb, and marked the first transducer when no touch was valid.
- **Pressure above 255 (ne.rs).** Pressure and width saturate at 255; they wrapped around.
