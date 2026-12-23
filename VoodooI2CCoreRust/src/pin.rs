//! The boot argument pin list of VoodooI2CPinList.h ("vi2c-ignore-interrupt=0x33,0x5f"): decimal and 0x
//! hexadecimal numbers separated by commas or spaces, anything else is skipped.

fn parse(token: &[u8]) -> Option<u32> {
    let (base, digits) = match token {
        [b'0', b'x' | b'X', rest @ ..] => (16, rest),
        _ => (10, token),
    };
    if digits.is_empty() {
        return None;
    }
    digits.iter().try_fold(0u32, |value, &c| value.checked_mul(base)?.checked_add(char::from(c).to_digit(base)?))
}

fn list_has(list: &[u8], pin: u32) -> bool {
    list.split(|&c| c == b',' || c == b' ').any(|token| parse(token) == Some(pin))
}

/// What PE_parse_boot_argn() stored over 0xFF bytes: a lone number as a 32-bit integer, anything else as a string
fn arg_has(arg: &mut [u8], pin: u32) -> bool {
    // A string is at least one character and its NUL. With up to three characters byte 2 or 3 is not 0 (a character
    // or still 0xFF), with four or more byte 4 was written. So this is a number, below 0x10000 like every pin.
    if arg[2] == 0 && arg[3] == 0 && arg[4] == 0xFF {
        return pin == u32::from(u16::from_le_bytes([arg[0], arg[1]]));
    }
    let last = arg.len() - 1;
    arg[last] = 0;
    let end = arg.iter().position(|&c| c == 0).unwrap_or(last);
    list_has(&arg[..end], pin)
}

/// # Safety
/// `list` is NULL or a NUL terminated string.
#[no_mangle]
pub unsafe extern "C" fn vi2c_pin_in_list(list: *const u8, pin: u32) -> bool {
    if list.is_null() {
        return false;
    }
    let mut length = 0;
    // SAFETY: every byte up to the NUL belongs to the string
    while unsafe { *list.add(length) } != 0 {
        length += 1;
    }
    // SAFETY: as above
    list_has(unsafe { core::slice::from_raw_parts(list, length) }, pin)
}

/// # Safety
/// `arg` has `size` writable bytes, at least 8.
#[no_mangle]
pub unsafe extern "C" fn vi2c_pin_in_arg(arg: *mut u8, size: u32, pin: u32) -> bool {
    // SAFETY: the caller's contract
    arg_has(unsafe { core::slice::from_raw_parts_mut(arg, size as usize) }, pin)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tokens() {
        assert!(list_has(b"35, 0x5F", 0x5f));
        assert!(!list_has(b"0x", 0));
        assert!(!list_has(b"4294967296,33a", 0));
    }
}
