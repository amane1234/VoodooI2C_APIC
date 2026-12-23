//! The bus speed decision of VoodooI2CBusSpeed.h, as Linux makes it: the slowest device wins, rounded down to a
//! standard speed, two lists of devices override it.

use crate::cstr::CArg;
use core::mem::MaybeUninit;

const STANDARD: u32 = 100_000;
const FAST: u32 = 400_000;
const FAST_PLUS: u32 = 1_000_000;
const HIGH: u32 = 3_400_000;

/// Linux i2c_acpi_force_400khz_device_ids
const NEEDS_400KHZ: [&[u8]; 1] = [b"MSSL1680"];
/// Linux i2c_acpi_force_100khz_device_ids
const NEEDS_100KHZ: [&[u8]; 6] = [b"ASUE140D", b"DELL0A86", b"DLL0945", b"ELAN0678", b"ELAN06FA", b"ELAN1300"];

/// `vi2c_bus_speed_lookup`
#[repr(C)]
pub struct vi2c_bus_speed_lookup {
    pub min_speed: u32,
    pub force_speed: u32,
}

/// Whether `hid` (or NULL) is one of `ids`
fn listed(hid: Option<CArg>, ids: &[&[u8]]) -> bool {
    hid.is_some_and(|hid| ids.contains(&hid.bytes()))
}

#[no_mangle]
pub extern "C" fn vi2c_round_bus_speed(hz: u32) -> u32 {
    [HIGH, FAST_PLUS, FAST, STANDARD].into_iter().find(|&speed| hz >= speed).unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn vi2c_device_needs_400khz(hid: Option<CArg>) -> bool {
    listed(hid, &NEEDS_400KHZ)
}

#[no_mangle]
pub extern "C" fn vi2c_device_needs_100khz(hid: Option<CArg>) -> bool {
    listed(hid, &NEEDS_100KHZ)
}

#[no_mangle]
pub extern "C" fn vi2c_bus_speed_init(l: &mut MaybeUninit<vi2c_bus_speed_lookup>) {
    l.write(vi2c_bus_speed_lookup { min_speed: u32::MAX, force_speed: 0 });
}

/// `l` was set up by vi2c_bus_speed_init()
#[no_mangle]
pub extern "C" fn vi2c_bus_speed_add(l: &mut vi2c_bus_speed_lookup, speed_hz: u32, hid: Option<CArg>) {
    l.min_speed = l.min_speed.min(speed_hz);
    if listed(hid, &NEEDS_400KHZ) {
        l.force_speed = FAST;
    }
    if listed(hid, &NEEDS_100KHZ) {
        l.force_speed = STANDARD;
    }
}

#[no_mangle]
pub extern "C" fn vi2c_bus_speed_result(l: &vi2c_bus_speed_lookup) -> u32 {
    if l.force_speed != 0 {
        l.force_speed
    } else if l.min_speed != u32::MAX {
        vi2c_round_bus_speed(l.min_speed)
    } else {
        0
    }
}
