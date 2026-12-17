//! The parser for the ACPI resource template (_CRS, or the buffer a _DSM
//! returns) of an I2C slave: its I2C serial bus declaration and the first GpioInt / GpioIo. The buffer comes from
//! firmware and is untrusted: every field is read only after checking that it lies inside the buffer (and inside
//! its descriptor). The descriptors are walked in a loop, small resources are skipped by their own length.

use core::mem::{offset_of, size_of};
use core::ptr;
use core::slice;

const IRQ_TYPE_EDGE_RISING: i32 = 0x1;
const IRQ_TYPE_EDGE_FALLING: i32 = 0x2;
const IRQ_TYPE_EDGE_BOTH: i32 = IRQ_TYPE_EDGE_FALLING | IRQ_TYPE_EDGE_RISING;
const IRQ_TYPE_LEVEL_HIGH: i32 = 0x4;
const IRQ_TYPE_LEVEL_LOW: i32 = 0x8;

// The C structs hold bool; they are bytes here (only 0 and 1 are ever written, and a byte read by C as bool is valid)
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct i2c_info {
    pub resource_consumer: u8,
    pub device_initiated: u8,
    pub address_mode_10bit: u8,
    pub bus_speed: u32,
    pub address: u16,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct gpio_int_info {
    pub resource_consumer: u8,
    pub level_interrupt: u8,
    pub interrupt_polarity: u8,
    pub shared_interrupt: u8,
    pub wake_interrupt: u8,
    pub pin_config: u8,
    pub pin_number: u16,
    pub irq_type: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct gpio_io_info {
    pub resource_consumer: u8,
    pub io_restriction: u8,
    pub sharing: u8,
    pub pin_config: u8,
    pub pin_number: u16,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct VoodooI2CACPIResourcesParser {
    pub found_i2c: u8,
    pub found_gpio_interrupts: u8,
    pub found_gpio_io: u8,
    pub i2c_info: i2c_info,
    pub gpio_interrupts: gpio_int_info,
    pub gpio_io: gpio_io_info,
}

const _: () = {
    assert!(size_of::<i2c_info>() == 12 && offset_of!(i2c_info, bus_speed) == 4 && offset_of!(i2c_info, address) == 8);
    assert!(size_of::<gpio_int_info>() == 12 && offset_of!(gpio_int_info, pin_number) == 6);
    assert!(offset_of!(gpio_int_info, irq_type) == 8);
    assert!(size_of::<gpio_io_info>() == 6 && offset_of!(gpio_io_info, pin_number) == 4);
    assert!(size_of::<VoodooI2CACPIResourcesParser>() == 36);
    assert!(offset_of!(VoodooI2CACPIResourcesParser, i2c_info) == 4);
    assert!(offset_of!(VoodooI2CACPIResourcesParser, gpio_interrupts) == 16);
    assert!(offset_of!(VoodooI2CACPIResourcesParser, gpio_io) == 28);
};

fn rd16(p: &[u8]) -> u16 {
    p[0] as u16 | (p[1] as u16) << 8
}

fn rd32(p: &[u8]) -> u32 {
    p[0] as u32 | (p[1] as u32) << 8 | (p[2] as u32) << 16 | (p[3] as u32) << 24
}

/// Clears everything: nothing found
#[no_mangle]
pub unsafe extern "C" fn vi2c_acpi_init(parser: *mut VoodooI2CACPIResourcesParser) {
    // SAFETY: the caller passes a writable parser; cleared byte for byte, padding included, like the C memset
    unsafe { ptr::write_bytes(parser as *mut u8, 0, size_of::<VoodooI2CACPIResourcesParser>()) }
}

/// res[offset..sz) is the descriptor (res.len() >= sz)
fn parse_serial_bus(p: &mut VoodooI2CACPIResourcesParser, res: &[u8], offset: u32, sz: u32) {
    if p.found_i2c != 0 || offset >= sz || res[offset as usize] != 0x8e {
        return;
    }
    // the bus type is at +5
    if offset as u64 + 6 > sz as u64 {
        return;
    }
    let o = offset as usize;
    if res[o + 5] != 1 {
        return; // Only support I2C. Bus type 2 = SPI, 3 = UART
    }
    // flags +6, type specific flags +7, bus speed +12, address +16
    if offset as u64 + 18 > sz as u64 {
        return;
    }
    let flags = res[o + 6];
    let tflags = rd16(&res[o + 7..]);

    p.found_i2c = 1;
    p.i2c_info.resource_consumer = (flags >> 1) & 1;
    p.i2c_info.device_initiated = flags & 1;
    p.i2c_info.address_mode_10bit = (tflags & 1) as u8;
    p.i2c_info.bus_speed = rd32(&res[o + 12..]);
    p.i2c_info.address = rd16(&res[o + 16..]);
}

fn parse_gpio(p: &mut VoodooI2CACPIResourcesParser, res: &[u8], offset: u32, sz: u32) {
    if offset >= sz || res[offset as usize] != 0x8c {
        return;
    }
    // type +4, flags +5, GPIO flags +7, pin config +9, pin table offset +14
    if offset as u64 + 16 > sz as u64 {
        return;
    }
    let o = offset as usize;
    let gpio_type = res[o + 4];
    let flags = res[o + 5];
    let gpio_flags = res[o + 7];
    let pin_config = res[o + 9];
    let pin_offset = rd16(&res[o + 14..]);

    // the pin number is a 16-bit value at the pin table offset, counted from the start of the descriptor
    if offset as u64 + pin_offset as u64 + 2 > sz as u64 {
        return;
    }
    let pin_number = rd16(&res[o + pin_offset as usize..]);
    if pin_number == 0xFFFF {
        return; // pinNumber 0xFFFF is invalid
    }

    // The first GpioInt and the first GpioIo each count; one kind must not hide the other
    if gpio_type == 0 && p.found_gpio_interrupts == 0 {
        p.found_gpio_interrupts = 1;
        let g = &mut p.gpio_interrupts;
        g.resource_consumer = flags & 1;
        g.level_interrupt = (gpio_flags & 1 == 0) as u8;
        g.interrupt_polarity = (gpio_flags >> 1) & 3;
        g.shared_interrupt = (gpio_flags >> 3) & 1;
        g.wake_interrupt = (gpio_flags >> 4) & 1;
        g.pin_config = pin_config;
        g.pin_number = pin_number;
        g.irq_type = if g.level_interrupt != 0 {
            match g.interrupt_polarity {
                0 => IRQ_TYPE_LEVEL_HIGH,
                _ => IRQ_TYPE_LEVEL_LOW,
            }
        } else {
            // ActiveHigh is the rising edge, ActiveLow the falling edge (Linux acpi_dev_get_irq_type)
            match g.interrupt_polarity {
                0 => IRQ_TYPE_EDGE_RISING,
                2 => IRQ_TYPE_EDGE_BOTH,
                _ => IRQ_TYPE_EDGE_FALLING,
            }
        };
    }

    if gpio_type == 1 && p.found_gpio_io == 0 {
        p.found_gpio_io = 1;
        let g = &mut p.gpio_io;
        g.resource_consumer = flags & 1;
        g.io_restriction = gpio_flags & 3;
        g.sharing = (gpio_flags >> 3) & 1;
        g.pin_config = pin_config;
        g.pin_number = pin_number;
    }
}

fn parse(parser: &mut VoodooI2CACPIResourcesParser, res: &[u8]) {
    let size = res.len() as u64;
    let mut offset: u64 = 0;

    while offset < size {
        let opcode = res[offset as usize];

        if opcode & 0x80 == 0 {
            // Small resource: bits 6:3 are the type, bits 2:0 the number of data bytes that follow the tag.
            if opcode >> 3 == 0x0F {
                return; // End Tag
            }
            offset += (opcode & 7) as u64 + 1;
            continue;
        }

        // Large resource: tag, 16-bit length, then the data
        if size - offset < 3 {
            return;
        }
        let len = rd16(&res[offset as usize + 1..]);
        let mut end = offset + 3 + len as u64;
        if end > size {
            end = size; // a truncated last descriptor is read as far as it goes
        }

        // The fields of a descriptor must lie inside the descriptor: reading into the next one gives a pin
        // number or an address that belongs to something else.
        if opcode == 0x8c {
            parse_gpio(parser, res, offset as u32, end as u32);
        }
        if opcode == 0x8e {
            parse_serial_bus(parser, res, offset as u32, end as u32);
        }

        offset += len as u64 + 3;
    }
}

/// Walks the descriptors of res[0..size). The first I2cSerialBus, GpioInt and (if no GpioInt was seen before
/// it) GpioIo are recorded. A descriptor that does not fit in the buffer is ignored.
#[no_mangle]
pub unsafe extern "C" fn vi2c_acpi_parse(parser: *mut VoodooI2CACPIResourcesParser, res: *const u8, size: u32) {
    if parser.is_null() || res.is_null() || size == 0 {
        return;
    }
    // SAFETY: checked for null above; the caller passes a writable parser and `size` readable bytes at `res`
    unsafe { parse(&mut *parser, slice::from_raw_parts(res, size as usize)) }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(buf: &[u8]) -> VoodooI2CACPIResourcesParser {
        let mut p = VoodooI2CACPIResourcesParser::default();
        unsafe { vi2c_acpi_parse(&mut p, buf.as_ptr(), buf.len() as u32) };
        p
    }

    fn i2c(addr: u16, speed: u32) -> Vec<u8> {
        // tag, length, revision, reserved, type 1 (I2C) at +5, flags +6, type flags +7, speed +12, address +16
        let mut d = vec![0u8; 21];
        d[0] = 0x8e;
        d[1] = 18;
        d[5] = 1;
        d[12..16].copy_from_slice(&speed.to_le_bytes());
        d[16..18].copy_from_slice(&addr.to_le_bytes());
        d
    }

    fn gpio(kind: u8, gflags: u8, pin: u16) -> Vec<u8> {
        let mut d = vec![0x8c, 0x17, 0, 1, kind, 0, 0, gflags, 0, 0, 0, 0, 0, 0, 20, 0, 0, 0, 0, 0];
        d.extend_from_slice(&pin.to_le_bytes());
        d.resize(26, 0);
        d
    }

    #[test]
    fn finds_i2c_and_both_gpios() {
        let mut b = vec![0x22, 0x00, 0x20]; // IRQ small resource first
        b.extend(i2c(0x2c, 400000));
        b.extend(gpio(0, 0x01, 0x33)); // edge, ActiveHigh
        b.extend(gpio(1, 0x00, 0x12));
        b.push(0x79);
        let p = run(&b);
        assert_eq!((p.found_i2c, p.i2c_info.address, p.i2c_info.bus_speed), (1, 0x2c, 400000));
        assert_eq!((p.found_gpio_interrupts, p.gpio_interrupts.pin_number, p.gpio_interrupts.irq_type), (1, 0x33, IRQ_TYPE_EDGE_RISING));
        assert_eq!((p.found_gpio_io, p.gpio_io.pin_number), (1, 0x12));
    }

    #[test]
    fn rejects_truncated_and_invalid() {
        let b = i2c(0x2c, 1);
        assert_eq!(run(&b[..17]).found_i2c, 0);
        assert_eq!(run(&gpio(0, 0, 0xFFFF)).found_gpio_interrupts, 0);
        assert_eq!(run(&gpio(0, 0, 5)[..21]).found_gpio_interrupts, 0);
        // a truncated last descriptor is read as far as it goes
        assert_eq!(run(&gpio(0, 0, 5)[..25]).found_gpio_interrupts, 1);
        assert_eq!(run(&[]).found_i2c, 0);
        assert_eq!(run(&[0x80]).found_i2c, 0);
    }

    #[test]
    fn level_polarity() {
        assert_eq!(run(&gpio(0, 0x00, 1)).gpio_interrupts.irq_type, IRQ_TYPE_LEVEL_HIGH);
        assert_eq!(run(&gpio(0, 0x02, 1)).gpio_interrupts.irq_type, IRQ_TYPE_LEVEL_LOW);
        assert_eq!(run(&gpio(0, 0x01, 1)).gpio_interrupts.irq_type, IRQ_TYPE_EDGE_RISING);
        assert_eq!(run(&gpio(0, 0x03, 1)).gpio_interrupts.irq_type, IRQ_TYPE_EDGE_FALLING);
        assert_eq!(run(&gpio(0, 0x05, 1)).gpio_interrupts.irq_type, IRQ_TYPE_EDGE_BOTH);
        assert_eq!(run(&gpio(0, 0x07, 1)).gpio_interrupts.irq_type, IRQ_TYPE_EDGE_FALLING);
    }
}
