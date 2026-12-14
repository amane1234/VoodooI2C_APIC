# VoodooI2CCoreRust

The C cores of VoodooI2C ported to Rust, with their original C ABI, so the C++ drivers are unchanged. The kext links this crate's single object; the C files stay in the repository as the references the tests compare with.

| Rust module | Replaces | What it does |
|---|---|---|
| `src/dw.rs` | `VoodooI2CController/DWI2CCore.c` | The DesignWare I2C engine: interrupt handling, FIFO feeding and draining, the enable handshake, transfer sequencing with its completion wait, bus timing |
| `src/acpi.rs` | `Dependencies/VoodooI2CACPIResourcesParser/VoodooI2CACPIResourcesParser.c` | Parser of the firmware's resource template (I2C slave, GpioInt, GpioIo); the buffer is untrusted, every field is read only after a bounds check |
| `src/irq.rs` | `VoodooI2CDevice/VoodooI2CIrqPolicy.c` | Which interrupt a device nub uses: APIC, GPIO or polling |
| `src/ne.rs` | the body of `VoodooI2CNativeEngine::handleInterruptReport()` (`Multitouch Support/Native`) | Builds the `VoodooInputEvent` from a snapshot of the digitiser transducers: contact count clamp, palm, thumb, Force Touch emulation. The header is `VoodooI2CNativeEngineCore.h`; there is no C file, the original code is `Tests/NativeEngineReference.hpp` |

`no_std`, no allocation, no globals; the object has no undefined symbols (not even memset), and `build-object.sh` fails if one appears. `panic=abort` with a trapping panic handler. The C structs are mirrored with `#[repr(C)]` and their size and offsets are checked at compile time against the C layout. C `bool` fields are read as bytes.

**Interrupt context.** `dwi2c_handle_interrupt()` runs in direct interrupt context while a transfer waits on another thread, so no Rust reference to the bus is ever created: all access goes through the raw pointer, as in C, and `command_complete` is an atomic with the C orderings (release on store, acquire on load). Arithmetic that wraps in C wraps here (`wrapping_*`); the integer `int` fields stay `i32`.

## Build

```bash
./build-object.sh                              # host
TARGET=x86_64-apple-darwin ./build-object.sh   # kext (rustup target add x86_64-apple-darwin)
```

The result is `target/obj/voodoo_i2c_core.o`. The Xcode project runs the script as the first build phase of the VoodooI2C target and links the object through `OTHER_LDFLAGS`; the three C files are no longer in the target's Sources.

## Test

```bash
cargo test --lib                 # Rust unit tests
make -C ../Tests test-rust       # the C/C++ host tests against the Rust object
```

`test-rust` runs, under ASan and UBSan: the DesignWare unit tests (243 checks), the differential test against the original C++ implementation (30,000 random transfer scenarios), the ACPI parser differential test, the interrupt policy truth table (71,680 cases), and replays of the two fuzz targets with 100,000 random inputs each. libFuzzer itself still needs clang: `make -C ../Tests run-fuzz` fuzzes the C files.
