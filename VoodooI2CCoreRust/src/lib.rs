//! VoodooI2C's C cores in Rust, with their original C ABI:
//!
//! - `irq`: VoodooI2CIrqPolicy.c, which interrupt a device nub uses (APIC, GPIO or polling)
//! - `acpi`: VoodooI2CACPIResourcesParser.c, the parser of the firmware's resource template
//! - `dw`: DWI2CCore.c, the DesignWare I2C engine
//! - `ne`: the event assembly of VoodooI2CNativeEngine (from Multitouch Support), with no C file to compare with
//!
//! The C files stay in the repository as the references the host tests compare against. All of it is
//! `no_std`, allocates nothing and has no globals; the object needs nothing from the kernel except
//! memset/memcpy, and the C++ side is unchanged. `panic=abort` with a trapping panic handler.
#![cfg_attr(not(test), no_std)]
#![allow(non_camel_case_types, clippy::missing_safety_doc)]

pub mod acpi;
pub mod dw;
pub mod irq;
pub mod ne;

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
