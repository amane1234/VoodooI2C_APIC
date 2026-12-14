# IrqPolicyRust

`VoodooI2C/VoodooI2C/VoodooI2CDevice/VoodooI2CIrqPolicy.c` ported to Rust: which interrupt a VoodooI2C device nub uses (APIC, GPIO or polling). The same `vi2c_irq_*` functions with the same C ABI as `VoodooI2CIrqPolicy.h`, so `VoodooI2CDeviceNub.cpp` is unchanged. The kext links this crate's object instead of `VoodooI2CIrqPolicy.c`, which stays in the repository as the reference.

It is pure logic: `no_std`, no allocation, no globals, and the object has no undefined symbols at all (`build-object.sh` fails if one appears). The structs returned by value are `#[repr(C)]` with size and offset checked at compile time. `panic=abort` with a trapping panic handler.

```bash
./build-object.sh                              # host
TARGET=x86_64-apple-darwin ./build-object.sh   # kext (rustup target add x86_64-apple-darwin)
cargo test --lib                               # Rust unit tests
make -C ../Tests test-rust                     # the C++ truth-table test against the Rust object
```

The Xcode project runs `build-object.sh` as the first build phase of the VoodooI2C target and links `target/obj/vi2c_irq_policy.o` through `OTHER_LDFLAGS`. `test-rust` runs the same `Tests/IrqPolicyTests.cpp` as for the C version (71,680 combinations of firmware declarations, boot arguments and pad state, compared with the original selection code, including log lines and the Interrupt Mode property).
