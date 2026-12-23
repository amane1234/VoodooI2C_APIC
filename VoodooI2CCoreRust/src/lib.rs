//! The cores of VoodooI2C in Rust, with a C ABI for the C++ drivers:
//!
//! - `irq`: VoodooI2CIrqPolicy.h, which interrupt a device nub uses (APIC, GPIO or polling)
//! - `acpi`: VoodooI2CACPIResourcesParser.h, the parser of the firmware's resource template
//! - `dw`: DWI2CCore.h, the DesignWare I2C engine
//! - `pin`: VoodooI2CPinList.h, the pin list of a boot argument
//! - `speed`: VoodooI2CBusSpeed.h, the bus speed the devices ask for
//! - `ne`: the event assembly of VoodooI2CNativeEngine (from Multitouch Support), declared in VoodooI2CNativeEngineCore.h
//!
//! The host tests compare them with the original C++ code. All of it is
//! `no_std`, allocates nothing and has no globals; the object needs nothing from the kernel except
//! memset/memcpy/strlen, `panic=abort` with a trapping panic handler.
#![cfg_attr(not(test), no_std)]
#![allow(non_camel_case_types, clippy::missing_safety_doc)]
#![deny(unsafe_op_in_unsafe_fn)]

pub mod acpi;
pub mod cstr;
pub mod dw;
pub mod irq;
pub mod ne;
pub mod pin;
pub mod speed;

#[cfg(not(test))]
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    // Nothing above should panic. Should one slip in, trap (a kernel panic with a fault address) instead of hanging.
    #[cfg(target_arch = "x86_64")]
    unsafe {
        core::arch::asm!("ud2", options(noreturn))
    }
    #[cfg(not(target_arch = "x86_64"))]
    loop {}
}
