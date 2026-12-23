# VoodooI2CCoreRust

The parts of VoodooI2C that decide things or parse untrusted bytes, in Rust, with a C ABI for the C++ drivers. The kext links this crate's single object; the headers next to the drivers declare the interface.

| Rust module | Interface | What it does |
|---|---|---|
| `src/dw.rs` | `VoodooI2CController/DWI2CCore.h` | The DesignWare I2C engine: interrupt handling, FIFO feeding and draining, the enable handshake, transfer sequencing with its completion wait, bus timing |
| `src/acpi.rs` | `Dependencies/VoodooI2CACPIResourcesParser/VoodooI2CACPIResourcesParser.h` | Parser of the firmware's resource template (I2C slave, GpioInt, GpioIo); the buffer is untrusted, every field is read only after a bounds check |
| `src/irq.rs` | `VoodooI2CDevice/VoodooI2CIrqPolicy.h` | Which interrupt a device nub uses: APIC, GPIO or polling |
| `src/ne.rs` | `Multitouch Support/Native/VoodooI2CNativeEngineCore.h` | Builds the `VoodooInputEvent` from a snapshot of the digitiser transducers: contact count clamp, palm, thumb, Force Touch emulation. The code it replaced is `Tests/NativeEngineReference.hpp` |
| `src/pin.rs` | `VoodooI2CDevice/VoodooI2CPinList.h` | The pin list boot argument. The code it replaced is `Tests/PinListReference.h` |
| `src/speed.rs` | `VoodooI2CController/VoodooI2CBusSpeed.h` | Which bus speed a controller runs at. The code it replaced is `Tests/BusSpeedReference.h` |

`no_std`, no allocation, no globals; the object needs only memory and string functions of libkern, and `build-object.sh` fails if another undefined symbol appears. `panic=abort` with a trapping panic handler. The C structs are mirrored with `#[repr(C)]` and their size and offsets are checked at compile time against the C layout. C `bool` fields are read as bytes.

**Interrupt context.** `dwi2c_handle_interrupt()` runs in direct interrupt context while a transfer waits on another thread, so no Rust reference to the bus is ever created: every field is read or written on its own through the raw pointer, as in C, and `command_complete` is an atomic with the C orderings (release on store, acquire on load). Arithmetic that wraps in C wraps here (`wrapping_*`); the integer `int` fields stay `i32`.

**Where the unsafe code is.** The crate denies `unsafe_op_in_unsafe_fn`. In `dw.rs` all raw pointer access is in the private `access` module: `BusRef` (the bus and its ops), `MessageList`, `Message` and `Cursor` (a position in a message buffer) can only be made from pointers that C passed in, and their methods are safe. The `dwi2c_*` entry points turn their arguments into these handles and call the engine, which is safe code. `ne.rs` and `acpi.rs` turn their pointers into a slice and a reference at the entry point and do the rest in safe code.

## Build

```bash
./build-object.sh                              # host
TARGET=x86_64-apple-darwin ./build-object.sh   # kext (rustup target add x86_64-apple-darwin)
```

The result is `target/obj/voodoo_i2c_core.o`. The Xcode project runs the script as the first build phase of the VoodooI2C target and links the object through `OTHER_LDFLAGS`.

## Test

```bash
cargo test --lib                 # Rust unit tests
make -C ../Tests test            # the C/C++ host tests against the Rust object
```

`test` runs the DesignWare unit tests, the differential tests against the original C++ implementation (DesignWare engine, ACPI parser, event assembly), the interrupt policy truth table and replays of the two fuzz targets with 100,000 random inputs each. AddressSanitizer and UBSan instrument the C/C++ test code, not the Rust object. `make -C ../Tests run-fuzz` (needs clang with libFuzzer) fuzzes a coverage-instrumented build of the crate.
