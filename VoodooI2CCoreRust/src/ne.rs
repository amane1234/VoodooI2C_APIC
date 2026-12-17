//! VoodooI2CNativeEngine's event assembly (VoodooI2CNativeEngineCore.h): from a snapshot of the digitiser
//! transducers to the VoodooInputEvent that is sent to VoodooInput. Same decisions as
//! VoodooI2CNativeEngine::handleInterruptReport() had: the contact count is clamped to what the event holds and
//! to 10, a transducer without confidence is a palm, with four valid touches or a pressed button the lowest
//! valid one is the thumb, and a press on a one-button pad is reported as a Force Click when that is enabled.
//!
//! The VoodooInput structs are mirrored with `#[repr(C)]`; the kext build checks their size and offsets against
//! VoodooInputMessages.h (static_assert in VoodooI2CNativeEngine.cpp).

use core::ffi::c_void;
use core::mem::{offset_of, size_of};
use core::ptr::{addr_of_mut, write_bytes};
use core::slice;

pub const VI2C_NE_MAX_SNAPSHOT: u32 = 11;
const VOODOO_INPUT_MAX_TRANSDUCERS: usize = 10;

const TRANSDUCER_FINGER: u8 = 0;
const TRANSDUCER_STYLUS: u8 = 1;

// enum MT2FingerType
const FINGER_TYPE_THUMB: u32 = 1;
const FINGER_TYPE_INDEX: u32 = 2;
const FINGER_TYPE_PALM: u32 = 6;
// enum VoodooInputTransducerType { STYLUS, FINGER }
const INPUT_STYLUS: u32 = 0;
const INPUT_FINGER: u32 = 1;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct vi2c_ne_transducer {
    pub present: u8,
    pub kind: u8,
    pub is_valid: u8,
    pub has_secondary_button: u8,
    pub secondary_id: u16,
    pub confidence: u16,
    pub tip_switch: u16,
    pub physical_button: u16,
    pub x: u16,
    pub last_x: u16,
    pub y: u16,
    pub last_y: u16,
    pub pressure: u16,
    pub last_pressure: u16,
}

#[repr(C)]
pub struct TouchCoordinates {
    pub x: u32,
    pub y: u32,
    pub pressure: u8,
    pub width: u8,
}

#[repr(C)]
pub struct VoodooInputTransducer {
    pub timestamp: u64,
    pub finger_type: u32,
    pub secondary_id: u32,
    pub kind: u32,
    pub is_valid: u8,
    pub is_physical_button_down: u8,
    pub is_transducer_active: u8,
    pub supports_pressure: u8,
    pub current: TouchCoordinates,
    pub previous: TouchCoordinates,
    pub max_pressure: u32,
}

#[repr(C)]
pub struct VoodooInputEvent {
    pub contact_count: u8,
    pub timestamp: u64,
    pub transducers: [VoodooInputTransducer; VOODOO_INPUT_MAX_TRANSDUCERS],
}

const _: () = {
    assert!(size_of::<vi2c_ne_transducer>() == 24);
    assert!(size_of::<TouchCoordinates>() == 12);
    assert!(size_of::<VoodooInputTransducer>() == 56);
    assert!(offset_of!(VoodooInputTransducer, finger_type) == 8);
    assert!(offset_of!(VoodooInputTransducer, secondary_id) == 12);
    assert!(offset_of!(VoodooInputTransducer, kind) == 16);
    assert!(offset_of!(VoodooInputTransducer, is_valid) == 20);
    assert!(offset_of!(VoodooInputTransducer, supports_pressure) == 23);
    assert!(offset_of!(VoodooInputTransducer, current) == 24);
    assert!(offset_of!(VoodooInputTransducer, previous) == 36);
    assert!(offset_of!(VoodooInputTransducer, max_pressure) == 48);
    assert!(offset_of!(VoodooInputEvent, timestamp) == 8);
    assert!(offset_of!(VoodooInputEvent, transducers) == 16);
    assert!(size_of::<VoodooInputEvent>() == 576);
};

/// Builds the event into `message`. False, with `message` untouched, when there is nothing to send.
#[no_mangle]
pub unsafe extern "C" fn vi2c_ne_build_event(
    snapshot: *const vi2c_ne_transducer,
    snapshot_count: u32,
    transducer_count: u32,
    contact_count: u8,
    timestamp: u64,
    force_click_enabled: Option<unsafe extern "C" fn(*mut c_void) -> bool>,
    ctx: *mut c_void,
    message: *mut c_void,
) -> bool {
    if snapshot_count == 0 || transducer_count == 0 {
        return false;
    }
    // SAFETY: the caller passes snapshot_count transducers (snapshot may be null only when the count is 0)
    let snapshot = unsafe { slice::from_raw_parts(snapshot, snapshot_count as usize) };

    let Some((first_finger, count)) = contacts(snapshot, transducer_count, contact_count) else {
        return false;
    };

    let message = message as *mut VoodooInputEvent;
    // SAFETY: the caller passes a writable VoodooInputEvent that nothing else uses during the call. The transducers
    // are cleared byte for byte, padding included, as the C++ code did with memset; every field is an integer, so
    // any bytes are a valid value for the reference.
    let event = unsafe {
        write_bytes(addr_of_mut!((*message).transducers), 0, 1);
        &mut *message
    };

    let ask_force_click = || match force_click_enabled {
        // SAFETY: the caller's callback, called with the caller's context
        Some(enabled) => unsafe { enabled(ctx) },
        None => false,
    };

    fill(event, snapshot, first_finger, count, timestamp, ask_force_click);
    true
}

/// Where the fingers start in the snapshot and how many contacts the event holds; None if nothing is sent.
/// `snapshot` is not empty and transducer_count > 0.
fn contacts(snapshot: &[vi2c_ne_transducer], transducer_count: u32, contact_count: u8) -> Option<(u32, u32)> {
    let first = snapshot[0];
    if first.present == 0 {
        return None;
    }

    // A stylus comes first and is not a finger
    let first_finger: u32 = if first.kind == TRANSDUCER_STYLUS { 1 } else { 0 };
    let available = transducer_count - first_finger;
    let mut count = contact_count as u32;
    if count > available {
        count = available;
    }
    if count > VOODOO_INPUT_MAX_TRANSDUCERS as u32 {
        count = VOODOO_INPUT_MAX_TRANSDUCERS as u32;
    }
    Some((first_finger, count))
}

/// Fills an event whose transducers are zeroed. count <= VOODOO_INPUT_MAX_TRANSDUCERS.
fn fill(
    event: &mut VoodooInputEvent,
    snapshot: &[vi2c_ne_transducer],
    first_finger: u32,
    count: u32,
    timestamp: u64,
    ask_force_click: impl FnOnce() -> bool,
) {
    event.timestamp = timestamp;
    event.contact_count = count as u8;

    let first = snapshot[0];
    let button_down = first.physical_button != 0;
    let emulate_force_click = count != 0 && button_down && first.has_secondary_button == 0 && ask_force_click();
    let mut valid_touch_count: u32 = 0;

    for (i, input) in event.transducers.iter_mut().take(count as usize).enumerate() {
        let i = i as u32;
        let Some(&transducer) = snapshot.get((first_finger + i) as usize) else {
            continue;
        };
        if transducer.present == 0 {
            continue;
        }

        input.finger_type = FINGER_TYPE_INDEX + (i % 4);
        input.secondary_id = transducer.secondary_id as u32;
        input.kind = if transducer.kind == TRANSDUCER_FINGER { INPUT_FINGER } else { INPUT_STYLUS };

        input.is_valid = (transducer.is_valid != 0) as u8;
        if transducer.is_valid != 0 {
            valid_touch_count += 1;
        }

        if transducer.confidence == 0 {
            input.finger_type = FINGER_TYPE_PALM;
        }

        input.is_transducer_active = (transducer.tip_switch != 0) as u8;
        input.is_physical_button_down = (transducer.physical_button & 1 != 0) as u8;

        input.current.x = transducer.x as u32;
        input.previous.x = transducer.last_x as u32;

        input.current.y = transducer.y as u32;
        input.previous.y = transducer.last_y as u32;
        input.supports_pressure = 0;
        input.timestamp = timestamp;

        // VoodooI2C knows no widths: they follow the pressure
        input.current.width = (transducer.pressure / 2) as u8;
        input.previous.width = (transducer.last_pressure / 2) as u8;

        input.current.pressure = transducer.pressure as u8;
        input.previous.pressure = transducer.last_pressure as u8;

        // Force Touch emulation. The button state is saved in the first transducer; two-button trackpads do not emulate it
        if emulate_force_click {
            input.supports_pressure = 1;
            input.is_physical_button_down = 0;
            input.current.pressure = 0xff;
            input.current.width = 10;
        }
    }

    // Set the thumb to improve 4F pinch and spread gesture and cross-screen dragging: the lowest valid touch
    if count != 0 && (valid_touch_count >= 4 || button_down) {
        let mut y_max: u32 = 0;
        let mut thumb_index: usize = 0;
        for (i, input) in event.transducers.iter().take(count as usize).enumerate() {
            if input.is_valid != 0 && input.current.y >= y_max {
                y_max = input.current.y;
                thumb_index = i;
            }
        }
        if let Some(thumb) = event.transducers.get_mut(thumb_index) {
            thumb.finger_type = FINGER_TYPE_THUMB;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn finger(x: u16, y: u16, valid: bool) -> vi2c_ne_transducer {
        vi2c_ne_transducer {
            present: 1, kind: 0, is_valid: valid as u8, has_secondary_button: 0, secondary_id: 7, confidence: 1,
            tip_switch: 1, physical_button: 0, x, last_x: x, y, last_y: y, pressure: 100, last_pressure: 90,
        }
    }

    fn build(snap: &[vi2c_ne_transducer], total: u32, contacts: u8) -> Option<VoodooInputEvent> {
        // SAFETY: an all-zero VoodooInputEvent is valid (integers only), and the snapshot and event are live
        unsafe {
            let mut event: VoodooInputEvent = core::mem::zeroed();
            let ok = vi2c_ne_build_event(snap.as_ptr(), snap.len() as u32, total, contacts, 42, None, core::ptr::null_mut(), &mut event as *mut _ as *mut c_void);
            if ok { Some(event) } else { None }
        }
    }

    #[test]
    fn nothing_to_send() {
        assert!(build(&[], 0, 1).is_none());
        let mut gone = finger(1, 1, true);
        gone.present = 0;
        assert!(build(&[gone], 1, 1).is_none());
    }

    #[test]
    fn count_is_clamped_and_stylus_skipped() {
        let mut stylus = finger(0, 0, true);
        stylus.kind = TRANSDUCER_STYLUS;
        let snap = [stylus, finger(10, 20, true), finger(30, 40, true)];
        // 3 transducers, the first is a stylus: 2 fingers at most
        let e = build(&snap, 3, 200).unwrap();
        assert_eq!(e.contact_count, 2);
        assert_eq!(e.transducers[0].current.x, 10);
        assert_eq!(e.transducers[1].current.y, 40);
        assert_eq!(e.transducers[2].timestamp, 0);
    }

    #[test]
    fn palm_and_thumb() {
        let mut snap = [finger(1, 10, true), finger(2, 50, true), finger(3, 30, true), finger(4, 50, true)];
        snap[2].confidence = 0;
        let e = build(&snap, 4, 4).unwrap();
        assert_eq!(e.transducers[2].finger_type, FINGER_TYPE_PALM);
        // four valid touches would need all valid; here 4 are valid: the last one with the largest y is the thumb
        assert_eq!(e.transducers[3].finger_type, FINGER_TYPE_THUMB);
        assert_eq!(e.transducers[0].finger_type, FINGER_TYPE_INDEX);
    }
}
