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

**Interrupt context.** `dwi2c_handle_interrupt()` runs in direct interrupt context while a transfer waits on another thread, so every field of the bus that can change is an atomic and the bus is only borrowed shared: relaxed (a plain load or store on x86_64), except `command_complete` with the C orderings (release on store, acquire on load). Arithmetic that wraps in C wraps here (`wrapping_*`); the integer `int` fields stay `i32`.

**Where the unsafe code is.** The crate denies `unsafe_op_in_unsafe_fn`. The entry points take references, so what the headers require of a pointer is in their signatures. That C passes valid pointers is still a matter of the contract in those headers, not something Rust can check. The ops and the Force Click callback are declared safe to call: by the header they may be called with their context, and the fields are private, so they only come from C. What is left is the NUL terminated strings (`cstr.rs`), the places where a pointer and a length become a slice (the resource template, the pin list argument, the transducer snapshot, the message list), the message list and data buffers of a transfer (`access` module of `dw.rs`) and the trap of the panic handler.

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
