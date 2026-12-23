//! The bus speed decision of VoodooI2CBusSpeed.h, as Linux makes it: the slowest device wins, rounded down to a
//! standard speed, two lists of devices override it.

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

/// Whether the NUL terminated `hid` (or NULL) is one of `ids`
///
/// # Safety
/// `hid` is NULL or a NUL terminated string.
unsafe fn listed(hid: *const u8, ids: &[&[u8]]) -> bool {
    !hid.is_null()
        && ids.iter().any(|id| {
            // SAFETY: `all` stops at the first difference, so nothing after the NUL of `hid` is read
            id.iter().chain(&[0]).enumerate().all(|(i, &c)| unsafe { *hid.add(i) } == c)
        })
}

#[no_mangle]
pub extern "C" fn vi2c_round_bus_speed(hz: u32) -> u32 {
    [HIGH, FAST_PLUS, FAST, STANDARD].into_iter().find(|&speed| hz >= speed).unwrap_or(0)
}

/// # Safety
/// `hid` is NULL or a NUL terminated string.
#[no_mangle]
pub unsafe extern "C" fn vi2c_device_needs_400khz(hid: *const u8) -> bool {
    // SAFETY: the caller's contract
    unsafe { listed(hid, &NEEDS_400KHZ) }
}

/// # Safety
/// `hid` is NULL or a NUL terminated string.
#[no_mangle]
pub unsafe extern "C" fn vi2c_device_needs_100khz(hid: *const u8) -> bool {
    // SAFETY: the caller's contract
    unsafe { listed(hid, &NEEDS_100KHZ) }
}

/// # Safety
/// `l` is writable.
#[no_mangle]
pub unsafe extern "C" fn vi2c_bus_speed_init(l: *mut vi2c_bus_speed_lookup) {
    // SAFETY: the caller's contract
    unsafe { l.write(vi2c_bus_speed_lookup { min_speed: u32::MAX, force_speed: 0 }) }
}

/// # Safety
/// `l` was set up by vi2c_bus_speed_init(), `hid` is NULL or a NUL terminated string.
#[no_mangle]
pub unsafe extern "C" fn vi2c_bus_speed_add(l: *mut vi2c_bus_speed_lookup, speed_hz: u32, hid: *const u8) {
    // SAFETY: the caller's contract
    let (l, needs_400, needs_100) = unsafe { (&mut *l, listed(hid, &NEEDS_400KHZ), listed(hid, &NEEDS_100KHZ)) };
    l.min_speed = l.min_speed.min(speed_hz);
    if needs_400 {
        l.force_speed = FAST;
    }
    if needs_100 {
        l.force_speed = STANDARD;
    }
}

/// # Safety
/// `l` was set up by vi2c_bus_speed_init().
#[no_mangle]
pub unsafe extern "C" fn vi2c_bus_speed_result(l: *const vi2c_bus_speed_lookup) -> u32 {
    // SAFETY: the caller's contract
    let l = unsafe { &*l };
    if l.force_speed != 0 {
        l.force_speed
    } else if l.min_speed != u32::MAX {
        vi2c_round_bus_speed(l.min_speed)
    } else {
        0
    }
}
