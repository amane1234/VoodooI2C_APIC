//! VoodooI2CIrqPolicy.c in Rust: which interrupt a VoodooI2C device nub uses (the APIC line, a GPIO pin through
//! VoodooGPIO, or polling), as pure functions of what the ACPI tables declare, the boot arguments and whether
//! VoodooGPIO can program the pad. Same names and C ABI as VoodooI2CIrqPolicy.h; the C file stays as the reference.
//!
//! no_std, no allocation, no globals, no undefined symbols: the object needs nothing from the kernel.
#![cfg_attr(not(test), no_std)]
#![allow(non_camel_case_types)]

use core::ffi::c_char;
use core::mem::{offset_of, size_of};

/// An APIC pin above this is only a fallback when the device also declares a GPIO interrupt
pub const VI2C_APIC_PIN_LIMIT: u16 = 0x2f;

// linuxirq.hpp
const IRQ_TYPE_LEVEL_HIGH: i32 = 0x4;
const IRQ_TYPE_LEVEL_LOW: i32 = 0x8;
const IRQ_TYPE_LEVEL_MASK: i32 = IRQ_TYPE_LEVEL_LOW | IRQ_TYPE_LEVEL_HIGH;

pub const VI2C_RES_NONE: u32 = 0;
pub const VI2C_RES_CRS: u32 = 1;
pub const VI2C_RES_DSM: u32 = 2;

pub const VI2C_APIC_NONE: u32 = 0;
pub const VI2C_APIC_DEFERRED: u32 = 1;
pub const VI2C_APIC_VALID: u32 = 2;
pub const VI2C_APIC_HIGH_PIN_USED: u32 = 3;

pub const VI2C_IRQ_POLLING: u32 = 0;
pub const VI2C_IRQ_APIC: u32 = 1;
pub const VI2C_IRQ_GPIO: u32 = 2;

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct vi2c_apic_decision {
    pub verdict: u32,
    pub use_apic: bool,
    pub apic_fallback_pin: u16,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct vi2c_gpio_decision {
    pub forced_polling: bool,
    pub use_gpio: bool,
    pub warn_polling: bool,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct vi2c_attach_decision {
    pub mode: u32,
    pub switched_to_apic: bool,
}

// The layout of the C structs (they are returned by value)
const _: () = {
    assert!(size_of::<vi2c_apic_decision>() == 8 && offset_of!(vi2c_apic_decision, use_apic) == 4);
    assert!(offset_of!(vi2c_apic_decision, apic_fallback_pin) == 6);
    assert!(size_of::<vi2c_gpio_decision>() == 3);
    assert!(size_of::<vi2c_attach_decision>() == 8 && offset_of!(vi2c_attach_decision, switched_to_apic) == 4);
};

/// Which resource template to use: _CRS unless it declares no I2C slave, or the _DSM one declares both an I2C
/// slave and a GPIO interrupt
#[no_mangle]
pub extern "C" fn vi2c_irq_select_resources(crs_found_i2c: bool, dsm_found_i2c: bool, dsm_found_gpio_int: bool) -> u32 {
    if !crs_found_i2c && !dsm_found_i2c {
        return VI2C_RES_NONE;
    }
    if !crs_found_i2c || (dsm_found_i2c && dsm_found_gpio_int) {
        return VI2C_RES_DSM;
    }
    VI2C_RES_CRS
}

/// have_pin: the first interrupt specifier of the ACPI device has at least two bytes; pin: its value.
/// prefer_gpio: the selected resources declare a GPIO interrupt. force_apic: -vi2c-force-apic.
#[no_mangle]
pub extern "C" fn vi2c_irq_decide_apic(have_pin: bool, pin: u16, prefer_gpio: bool, force_apic: bool) -> vi2c_apic_decision {
    let mut d = vi2c_apic_decision { verdict: VI2C_APIC_NONE, use_apic: false, apic_fallback_pin: 0 };
    if !have_pin {
        return d;
    }

    // A pin above 0x2f is only worth trying when there is nothing better. If the device also declares a GPIO
    // interrupt, keep the upstream behaviour and use it: on most machines such pins are not routed, APIC
    // registration still succeeds and the device would get no interrupts at all (there is no fallback).
    // -vi2c-force-apic overrides this.
    if pin > VI2C_APIC_PIN_LIMIT && prefer_gpio && !force_apic {
        // Kept as a fallback: attach() switches to it if VoodooGPIO cannot program the GPIO pad
        d.verdict = VI2C_APIC_DEFERRED;
        d.apic_fallback_pin = pin;
        return d;
    }

    d.use_apic = true;
    d.verdict = if pin <= VI2C_APIC_PIN_LIMIT { VI2C_APIC_VALID } else { VI2C_APIC_HIGH_PIN_USED };
    d
}

/// Runs when the APIC interrupt was not taken
#[no_mangle]
pub extern "C" fn vi2c_irq_decide_gpio(
    has_apic: bool,
    force_polling_arg: bool,
    force_polling_property: bool,
    found_gpio_interrupt: bool,
) -> vi2c_gpio_decision {
    if force_polling_arg || force_polling_property {
        return vi2c_gpio_decision { forced_polling: true, use_gpio: false, warn_polling: false };
    }
    vi2c_gpio_decision { forced_polling: false, use_gpio: found_gpio_interrupt, warn_polling: !has_apic && !found_gpio_interrupt }
}

/// Whether attach() must ask VoodooGPIO if the pad can be set up: a GPIO interrupt with an APIC pin held back
#[no_mangle]
pub extern "C" fn vi2c_irq_pad_check_needed(has_gpio: bool, apic_fallback_pin: u16) -> bool {
    has_gpio && apic_fallback_pin != 0
}

/// pad_usable is only looked at when vi2c_irq_pad_check_needed() is true
#[no_mangle]
pub extern "C" fn vi2c_irq_decide_attach(has_gpio: bool, has_apic: bool, apic_fallback_pin: u16, pad_usable: bool) -> vi2c_attach_decision {
    let mut d = vi2c_attach_decision { mode: VI2C_IRQ_POLLING, switched_to_apic: false };
    if has_gpio {
        d.mode = VI2C_IRQ_GPIO;
        if vi2c_irq_pad_check_needed(has_gpio, apic_fallback_pin) && !pad_usable {
            // The BIOS locked the pad for its own (APIC) routing, so GPIO mode would use the wrong polarity and
            // storm. The APIC route the BIOS set up is the one that works.
            d.mode = VI2C_IRQ_APIC;
            d.switched_to_apic = true;
        }
    } else if has_apic {
        d.mode = VI2C_IRQ_APIC;
    }
    d
}

/// The value of the "Interrupt Mode" property (a NUL-terminated static string)
#[no_mangle]
pub extern "C" fn vi2c_irq_mode_name(mode: u32) -> *const c_char {
    match mode {
        VI2C_IRQ_GPIO => c"GPIO".as_ptr(),
        VI2C_IRQ_APIC => c"APIC".as_ptr(),
        _ => c"Polling".as_ptr(),
    }
}

/// getInterruptType() for a GPIO interrupt: level (true) or edge (false) triggered, from the IRQ_TYPE_* value
#[no_mangle]
pub extern "C" fn vi2c_irq_gpio_is_level(gpio_irq: i32) -> bool {
    gpio_irq & IRQ_TYPE_LEVEL_MASK != 0
}

#[cfg(not(test))]
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    // Nothing above can panic. Should one slip in, trap (a kernel panic with a fault address) instead of hanging.
    #[cfg(target_arch = "x86_64")]
    unsafe {
        core::arch::asm!("ud2", options(noreturn))
    }
    #[cfg(not(target_arch = "x86_64"))]
    loop {}
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::ffi::CStr;

    #[test]
    fn resources() {
        assert_eq!(vi2c_irq_select_resources(false, false, true), VI2C_RES_NONE);
        assert_eq!(vi2c_irq_select_resources(true, false, false), VI2C_RES_CRS);
        assert_eq!(vi2c_irq_select_resources(false, true, false), VI2C_RES_DSM);
        assert_eq!(vi2c_irq_select_resources(true, true, true), VI2C_RES_DSM);
        assert_eq!(vi2c_irq_select_resources(true, true, false), VI2C_RES_CRS);
    }

    #[test]
    fn apic_pin_rules() {
        assert_eq!(vi2c_irq_decide_apic(false, 5, false, false).verdict, VI2C_APIC_NONE);
        let d = vi2c_irq_decide_apic(true, 0x2f, true, false);
        assert_eq!((d.verdict, d.use_apic, d.apic_fallback_pin), (VI2C_APIC_VALID, true, 0));
        let d = vi2c_irq_decide_apic(true, 0x30, true, false);
        assert_eq!((d.verdict, d.use_apic, d.apic_fallback_pin), (VI2C_APIC_DEFERRED, false, 0x30));
        let d = vi2c_irq_decide_apic(true, 0x30, true, true);
        assert_eq!((d.verdict, d.use_apic), (VI2C_APIC_HIGH_PIN_USED, true));
        let d = vi2c_irq_decide_apic(true, 0x30, false, false);
        assert_eq!((d.verdict, d.use_apic), (VI2C_APIC_HIGH_PIN_USED, true));
    }

    #[test]
    fn gpio_and_attach() {
        assert!(vi2c_irq_decide_gpio(true, true, false, true).forced_polling);
        let d = vi2c_irq_decide_gpio(false, false, false, false);
        assert!(!d.use_gpio && d.warn_polling);
        assert!(!vi2c_irq_pad_check_needed(true, 0) && vi2c_irq_pad_check_needed(true, 0x33));
        let d = vi2c_irq_decide_attach(true, false, 0x33, false);
        assert_eq!((d.mode, d.switched_to_apic), (VI2C_IRQ_APIC, true));
        let d = vi2c_irq_decide_attach(true, false, 0x33, true);
        assert_eq!((d.mode, d.switched_to_apic), (VI2C_IRQ_GPIO, false));
        assert_eq!(vi2c_irq_decide_attach(false, false, 0, true).mode, VI2C_IRQ_POLLING);
    }

    #[test]
    fn names_and_levels() {
        let name = |m| unsafe { CStr::from_ptr(vi2c_irq_mode_name(m)) }.to_str().unwrap();
        assert_eq!((name(VI2C_IRQ_GPIO), name(VI2C_IRQ_APIC), name(VI2C_IRQ_POLLING), name(99)), ("GPIO", "APIC", "Polling", "Polling"));
        assert!(vi2c_irq_gpio_is_level(4) && vi2c_irq_gpio_is_level(8) && !vi2c_irq_gpio_is_level(3) && !vi2c_irq_gpio_is_level(0));
    }
}
