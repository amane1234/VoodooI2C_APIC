//! DWI2CCore.c in Rust: the Synopsys DesignWare I2C controller engine: interrupt handling, FIFO feeding and
//! draining, the bus enable handshake, transfer sequencing with its completion wait, and bus timing derivation.
//! The same functions and C ABI as DWI2CCore.h; register access, delays, time, sleeping and logging come in
//! through struct dwi2c_ops, as before.
//!
//! Context rules are those of the C driver: dwi2c_handle_interrupt() runs in direct interrupt context (it must not
//! block or allocate; the ops it uses are read_reg, write_reg and wake) while a transfer waits on another thread, so
//! no Rust reference to the bus is ever created: everything goes through the raw pointer, and command_complete is an
//! atomic with the orderings of the C code.

use core::ffi::{c_char, c_int};
use core::mem::{offset_of, size_of};
use core::ptr::{self, null_mut};
use core::sync::atomic::{AtomicU8, Ordering};

// ---- register map and bits (VoodooI2CControllerConstants.hpp) ----

const DW_IC_CON_RESTART_EN: u32 = 0x20;
const DW_IC_CON_10BITADDR_MASTER: u32 = 0x10;

const DW_IC_CON: u32 = 0x0;
const DW_IC_TAR: u32 = 0x4;
const DW_IC_DATA_CMD: u32 = 0x10;
const DW_IC_SS_SCL_HCNT: u32 = 0x14;
const DW_IC_SS_SCL_LCNT: u32 = 0x18;
const DW_IC_FS_SCL_HCNT: u32 = 0x1c;
const DW_IC_FS_SCL_LCNT: u32 = 0x20;
const DW_IC_INTR_STAT: u32 = 0x2c;
const DW_IC_INTR_MASK: u32 = 0x30;
const DW_IC_RAW_INTR_STAT: u32 = 0x34;
const DW_IC_RX_TL: u32 = 0x38;
const DW_IC_TX_TL: u32 = 0x3c;
const DW_IC_CLR_INTR: u32 = 0x40;
const DW_IC_CLR_RX_UNDER: u32 = 0x44;
const DW_IC_CLR_RX_OVER: u32 = 0x48;
const DW_IC_CLR_TX_OVER: u32 = 0x4c;
const DW_IC_CLR_RD_REQ: u32 = 0x50;
const DW_IC_CLR_TX_ABRT: u32 = 0x54;
const DW_IC_CLR_RX_DONE: u32 = 0x58;
const DW_IC_CLR_ACTIVITY: u32 = 0x5c;
const DW_IC_CLR_STOP_DET: u32 = 0x60;
const DW_IC_CLR_START_DET: u32 = 0x64;
const DW_IC_CLR_GEN_CALL: u32 = 0x68;
const DW_IC_ENABLE: u32 = 0x6c;
const DW_IC_STATUS: u32 = 0x70;
const DW_IC_TXFLR: u32 = 0x74;
const DW_IC_RXFLR: u32 = 0x78;
const DW_IC_SDA_HOLD: u32 = 0x7c;
const DW_IC_TX_ABRT_SOURCE: u32 = 0x80;
const DW_IC_ENABLE_STATUS: u32 = 0x9c;
const DW_IC_COMP_PARAM_1: u32 = 0xf4;
const DW_IC_COMP_VERSION: u32 = 0xf8;
const DW_IC_SDA_HOLD_MIN_VERS: u32 = 0x3131_312A;

const DW_IC_INTR_RX_UNDER: u32 = 1 << 0;
const DW_IC_INTR_RX_OVER: u32 = 1 << 1;
const DW_IC_INTR_RX_FULL: u32 = 1 << 2;
const DW_IC_INTR_TX_OVER: u32 = 1 << 3;
const DW_IC_INTR_TX_EMPTY: u32 = 1 << 4;
const DW_IC_INTR_RD_REQ: u32 = 1 << 5;
const DW_IC_INTR_TX_ABRT: u32 = 1 << 6;
const DW_IC_INTR_RX_DONE: u32 = 1 << 7;
const DW_IC_INTR_ACTIVITY: u32 = 1 << 8;
const DW_IC_INTR_STOP_DET: u32 = 1 << 9;
const DW_IC_INTR_START_DET: u32 = 1 << 10;
const DW_IC_INTR_GEN_CALL: u32 = 1 << 11;
const DW_IC_INTR_DEFAULT_MASK: u32 = DW_IC_INTR_RX_FULL | DW_IC_INTR_TX_ABRT | DW_IC_INTR_STOP_DET | DW_IC_INTR_TX_EMPTY;

const DW_IC_ERR_TX_ABRT: c_int = 0x1;

const STATUS_IDLE: u32 = 0x0;
const STATUS_STOP_SEEN: u32 = 0x4;
const STATUS_WRITE_IN_PROGRESS: u32 = 0x1;
const STATUS_READ_IN_PROGRESS: u32 = 0x2;

const I2C_M_TEN: u16 = 0x0010;
const I2C_M_RD: u16 = 0x0001;

const DW_IC_TAR_10BITADDR_MASTER: u32 = 1 << 12;

const DW_IC_TX_ABRT_7B_ADDR_NOACK: u32 = 1 << 0;
const DW_IC_TX_ABRT_10ADDR1_NOACK: u32 = 1 << 1;
const DW_IC_TX_ABRT_10ADDR2_NOACK: u32 = 1 << 2;
const DW_IC_TX_ABRT_TXDATA_NOACK: u32 = 1 << 3;
const DW_IC_TX_ABRT_GCALL_NOACK: u32 = 1 << 4;
const DW_IC_TX_ABRT_GCALL_READ: u32 = 1 << 5;
const DW_IC_TX_ABRT_SBYTE_ACKDET: u32 = 1 << 7;
const DW_IC_TX_ABRT_SBYTE_NORSTRT: u32 = 1 << 9;
const DW_IC_TX_ABRT_10B_RD_NORSTRT: u32 = 1 << 10;
const DW_IC_TX_ABRT_MASTER_DIS: u32 = 1 << 11;
const DW_IC_TX_ARB_LOST: u32 = 1 << 12;

const TIMEOUT: c_int = 20;
const DW_IC_STATUS_ACTIVITY: u32 = 0x1;
const DW_IC_STATUS_MASTER_ACTIVITY: u32 = 0x20;

const DW_IC_SDA_HOLD_RX_SHIFT: u32 = 16;
const DW_IC_SDA_HOLD_RX_MASK: u32 = 0x00FF_0000; // GENMASK(23, 16)

/// How long dwi2c_prepare_transfer() sleeps before it re-checks the completion flag (see DWI2CCore.h)
pub const DWI2C_WAIT_SLICE_NS: u64 = 2_000_000;

pub const DWI2C_SUCCESS: u32 = 0;
pub const DWI2C_ERROR: u32 = 1;
pub const DWI2C_BAD_ARGUMENT: u32 = 2;
pub const DWI2C_BUSY: u32 = 3;
pub const DWI2C_TIMEOUT: u32 = 4;
pub const DWI2C_NOT_READY: u32 = 5;

// ---- the C structs ----

#[repr(C)]
#[derive(Clone, Copy)]
pub struct dwi2c_message {
    pub address: u16,
    pub buffer: *mut u8,
    pub flags: u16,
    pub length: u16,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct dwi2c_bus_config {
    pub ss_hcnt: u32,
    pub fs_hcnt: u32,
    pub ss_lcnt: u32,
    pub fs_lcnt: u32,
    pub sda_hold: u32,
}

/// Values read from the IORegistry; 0 means "not present"
#[repr(C)]
#[derive(Clone, Copy)]
pub struct dwi2c_props {
    pub clk_rate_hz: u32,
    pub sda_hold: u32,
    pub sda_hold_ns: u32,
    pub sda_fall_ns: u32,
    pub scl_fall_ns: u32,
    pub ss_hcnt: u32,
    pub ss_lcnt: u32,
    pub fs_hcnt: u32,
    pub fs_lcnt: u32,
    pub mask_quirk: u8,
}

type Ctx = *mut core::ffi::c_void;

/// All of them must be set, as for the C code
#[repr(C)]
pub struct dwi2c_ops {
    pub read_reg: unsafe extern "C" fn(Ctx, u32) -> u32,
    pub write_reg: unsafe extern "C" fn(Ctx, u32, u32),
    pub udelay: unsafe extern "C" fn(Ctx, u32),
    pub msleep: unsafe extern "C" fn(Ctx, u32),
    pub now_ns: unsafe extern "C" fn(Ctx) -> u64,
    pub wake: unsafe extern "C" fn(Ctx),
    pub sleep_slice: unsafe extern "C" fn(Ctx, u64),
    pub acpi_params: unsafe extern "C" fn(Ctx, *const c_char, *mut u32, *mut u32, *mut u32) -> bool,
    pub log: unsafe extern "C" fn(Ctx, *const c_char, u32),
}

#[repr(C)]
pub struct dwi2c_bus {
    pub ops: *const dwi2c_ops,
    pub ctx: Ctx,

    pub abort_source: u32,
    pub acpi_config: dwi2c_bus_config,
    pub awake: u8,
    pub bus_config: u32,
    pub command_error: c_int,
    pub command_complete: u8,
    pub functionality: u32,
    pub messages: *mut dwi2c_message,
    pub message_error: c_int,
    pub message_number: c_int,
    pub message_read_index: c_int,
    pub message_write_index: c_int,
    pub name: *const c_char,
    pub receive_buffer_length: u32,
    pub receive_buffer: *mut u8,
    pub receive_fifo_depth: u32,
    pub receive_outstanding: c_int,
    pub status: u32,
    pub transaction_buffer_length: u32,
    pub transaction_buffer: *mut u8,
    pub transaction_fifo_depth: u32,
    pub access_intr_mask_workaround: u8,
}

// The layout of DWI2CCore.h on LP64 (numbers from a C compiler)
const _: () = {
    assert!(size_of::<dwi2c_message>() == 24 && offset_of!(dwi2c_message, buffer) == 8);
    assert!(offset_of!(dwi2c_message, flags) == 16 && offset_of!(dwi2c_message, length) == 18);
    assert!(size_of::<dwi2c_bus_config>() == 20);
    assert!(size_of::<dwi2c_props>() == 40 && offset_of!(dwi2c_props, fs_lcnt) == 32 && offset_of!(dwi2c_props, mask_quirk) == 36);
    assert!(size_of::<dwi2c_ops>() == 72 && offset_of!(dwi2c_ops, now_ns) == 32 && offset_of!(dwi2c_ops, log) == 64);
    assert!(size_of::<dwi2c_bus>() == 144);
    assert!(offset_of!(dwi2c_bus, ctx) == 8 && offset_of!(dwi2c_bus, abort_source) == 16);
    assert!(offset_of!(dwi2c_bus, acpi_config) == 20 && offset_of!(dwi2c_bus, awake) == 40);
    assert!(offset_of!(dwi2c_bus, bus_config) == 44 && offset_of!(dwi2c_bus, command_error) == 48);
    assert!(offset_of!(dwi2c_bus, command_complete) == 52 && offset_of!(dwi2c_bus, functionality) == 56);
    assert!(offset_of!(dwi2c_bus, messages) == 64 && offset_of!(dwi2c_bus, message_error) == 72);
    assert!(offset_of!(dwi2c_bus, message_number) == 76 && offset_of!(dwi2c_bus, message_read_index) == 80);
    assert!(offset_of!(dwi2c_bus, message_write_index) == 84 && offset_of!(dwi2c_bus, name) == 88);
    assert!(offset_of!(dwi2c_bus, receive_buffer_length) == 96 && offset_of!(dwi2c_bus, receive_buffer) == 104);
    assert!(offset_of!(dwi2c_bus, receive_fifo_depth) == 112 && offset_of!(dwi2c_bus, receive_outstanding) == 116);
    assert!(offset_of!(dwi2c_bus, status) == 120 && offset_of!(dwi2c_bus, transaction_buffer_length) == 124);
    assert!(offset_of!(dwi2c_bus, transaction_buffer) == 128 && offset_of!(dwi2c_bus, transaction_fifo_depth) == 136);
    assert!(offset_of!(dwi2c_bus, access_intr_mask_workaround) == 140);
};

type Bus = *mut dwi2c_bus;

// ---- helpers: everything through the raw pointer ----

#[inline(always)]
unsafe fn rd(bus: Bus, reg: u32) -> u32 {
    unsafe { ((*(*bus).ops).read_reg)((*bus).ctx, reg) }
}

#[inline(always)]
unsafe fn wr(bus: Bus, value: u32, reg: u32) {
    unsafe { ((*(*bus).ops).write_reg)((*bus).ctx, value, reg) }
}

#[inline(always)]
unsafe fn log(bus: Bus, message: &core::ffi::CStr, arg: u32) {
    unsafe { ((*(*bus).ops).log)((*bus).ctx, message.as_ptr(), arg) }
}

#[inline(always)]
unsafe fn now_ns(bus: Bus) -> u64 {
    unsafe { ((*(*bus).ops).now_ns)((*bus).ctx) }
}

unsafe fn command_complete<'a>(bus: Bus) -> &'a AtomicU8 {
    unsafe { AtomicU8::from_ptr(ptr::addr_of_mut!((*bus).command_complete)) }
}

fn div_round_closest_ull(x: u64, divisor: u32) -> u64 {
    x.wrapping_add((divisor / 2) as u64) / divisor as u64
}

const MICRO_DIV: u32 = 1_000_000;

/// SCL high count for a clock in kHz and a time in ns (Linux i2c-designware-common.c)
#[no_mangle]
pub extern "C" fn dwi2c_scl_hcnt(clk: u32, t_high: u32, t_fall: u32) -> u32 {
    (div_round_closest_ull(clk as u64 * t_high.wrapping_add(t_fall) as u64, MICRO_DIV) as u32).wrapping_sub(3)
}

#[no_mangle]
pub extern "C" fn dwi2c_scl_lcnt(clk: u32, t_low: u32, t_fall: u32) -> u32 {
    (div_round_closest_ull(clk as u64 * t_low.wrapping_add(t_fall) as u64, MICRO_DIV) as u32).wrapping_sub(1)
}

/// Reads the FIFO depths and derives the bus timing from props, SSCN/FMCN and the controller version.
/// DWI2C_ERROR if there is no clock rate.
#[no_mangle]
pub unsafe extern "C" fn dwi2c_get_bus_config(bus: Bus, props: *const dwi2c_props) -> u32 {
    unsafe {
        let props = &*props;
        let param = rd(bus, DW_IC_COMP_PARAM_1);
        (*bus).transaction_fifo_depth = ((param >> 16) & 0xff) + 1;
        (*bus).receive_fifo_depth = ((param >> 8) & 0xff) + 1;

        (*bus).acpi_config = dwi2c_bus_config::default();

        let clk_khz = props.clk_rate_hz / 1000;
        if clk_khz == 0 {
            log(bus, c"Failed to find clock (I2CClkRate)!", 0);
            return DWI2C_ERROR;
        }

        // Controller defaults
        (*bus).acpi_config.sda_hold = props.sda_hold;
        (*bus).acpi_config.ss_hcnt = props.ss_hcnt;
        (*bus).acpi_config.ss_lcnt = props.ss_lcnt;
        (*bus).acpi_config.fs_hcnt = props.fs_hcnt;
        (*bus).acpi_config.fs_lcnt = props.fs_lcnt;
        (*bus).access_intr_mask_workaround = props.mask_quirk;

        let sda_fall_ns = if props.sda_fall_ns != 0 { props.sda_fall_ns } else { 300 }; // 0.3us default
        let scl_fall_ns = if props.scl_fall_ns != 0 { props.scl_fall_ns } else { 300 }; // 0.3us default

        if (*bus).acpi_config.sda_hold == 0 {
            (*bus).acpi_config.sda_hold = div_round_closest_ull(clk_khz as u64 * props.sda_hold_ns as u64, MICRO_DIV) as u32;
        }

        // Higher priority ACPI configuration
        let acpi_params = (*(*bus).ops).acpi_params;
        let cfg = ptr::addr_of_mut!((*bus).acpi_config);
        let _ = acpi_params((*bus).ctx, c"SSCN".as_ptr(), ptr::addr_of_mut!((*cfg).ss_hcnt), ptr::addr_of_mut!((*cfg).ss_lcnt), null_mut());
        let _ = acpi_params(
            (*bus).ctx,
            c"FMCN".as_ptr(),
            ptr::addr_of_mut!((*cfg).fs_hcnt),
            ptr::addr_of_mut!((*cfg).fs_lcnt),
            ptr::addr_of_mut!((*cfg).sda_hold),
        );

        // Derive any values not filled in by defaults/acpi
        if (*bus).acpi_config.ss_hcnt == 0 || (*bus).acpi_config.ss_lcnt == 0 {
            (*bus).acpi_config.ss_hcnt = dwi2c_scl_hcnt(clk_khz, 4000, sda_fall_ns); // tHigh = 4us
            (*bus).acpi_config.ss_lcnt = dwi2c_scl_lcnt(clk_khz, 4700, scl_fall_ns); // tLow = 4.7us
        }

        if (*bus).acpi_config.fs_hcnt == 0 || (*bus).acpi_config.fs_lcnt == 0 {
            (*bus).acpi_config.fs_hcnt = dwi2c_scl_hcnt(clk_khz, 600, sda_fall_ns); // tHigh = 0.6us
            (*bus).acpi_config.fs_lcnt = dwi2c_scl_lcnt(clk_khz, 1300, scl_fall_ns); // tLow = 1.3us
        }

        if rd(bus, DW_IC_COMP_VERSION) >= DW_IC_SDA_HOLD_MIN_VERS {
            if (*bus).acpi_config.sda_hold == 0 {
                (*bus).acpi_config.sda_hold = rd(bus, DW_IC_SDA_HOLD);
            }

            // Workaround for avoiding TX arbitration lost in case I2C slave pulls SDA down "too quickly" after
            // falling edge of SCL by enabling non-zero SDA RX hold. Specification says it extends incoming SDA
            // low to high transition while SCL is high but it appears to help also above issue.
            if (*bus).acpi_config.sda_hold & DW_IC_SDA_HOLD_RX_MASK == 0 {
                (*bus).acpi_config.sda_hold |= 1u32 << DW_IC_SDA_HOLD_RX_SHIFT;
            }
        } else {
            log(bus, c"Warning: hardware too old to adjust SDA hold time", 0);
        }

        DWI2C_SUCCESS
    }
}

/// Writes the timing, thresholds and configuration into the controller
#[no_mangle]
pub unsafe extern "C" fn dwi2c_init_bus(bus: Bus) -> u32 {
    unsafe {
        if dwi2c_toggle_bus_state(bus, false) != DWI2C_SUCCESS {
            return DWI2C_ERROR;
        }

        wr(bus, (*bus).acpi_config.ss_hcnt, DW_IC_SS_SCL_HCNT);
        wr(bus, (*bus).acpi_config.ss_lcnt, DW_IC_SS_SCL_LCNT);
        wr(bus, (*bus).acpi_config.fs_hcnt, DW_IC_FS_SCL_HCNT);
        wr(bus, (*bus).acpi_config.fs_lcnt, DW_IC_FS_SCL_LCNT);
        if (*bus).acpi_config.sda_hold != 0 {
            wr(bus, (*bus).acpi_config.sda_hold, DW_IC_SDA_HOLD);
        }
        wr(bus, (*bus).transaction_fifo_depth / 2, DW_IC_TX_TL);
        wr(bus, 0, DW_IC_RX_TL);
        wr(bus, (*bus).bus_config, DW_IC_CON);

        DWI2C_SUCCESS
    }
}

/// Enables (true) or disables the controller and waits up to 250 ms for it to follow
#[no_mangle]
pub unsafe extern "C" fn dwi2c_toggle_bus_state(bus: Bus, enable: bool) -> u32 {
    unsafe {
        let want: u32 = enable as u32;
        let deadline = now_ns(bus).wrapping_add(250 * 1_000_000);
        let mut spins = 0u32;
        loop {
            wr(bus, want, DW_IC_ENABLE);
            if rd(bus, DW_IC_ENABLE_STATUS) & 1 == want {
                return DWI2C_SUCCESS;
            }
            if spins < 4 {
                spins += 1;
                ((*(*bus).ops).udelay)((*bus).ctx, 25);
            } else {
                ((*(*bus).ops).msleep)((*bus).ctx, 1);
            }
            let now = now_ns(bus);
            if now >= deadline {
                break;
            }
        }
        if rd(bus, DW_IC_ENABLE_STATUS) & 1 == want {
            return DWI2C_SUCCESS;
        }

        log(bus, c"Timed out waiting for bus to change state", 0);
        DWI2C_TIMEOUT
    }
}

#[no_mangle]
pub unsafe extern "C" fn dwi2c_toggle_interrupts(bus: Bus, enable: bool) {
    unsafe {
        if !enable {
            wr(bus, 0, DW_IC_INTR_MASK);
        } else {
            let _ = rd(bus, DW_IC_CLR_INTR);
            wr(bus, DW_IC_INTR_DEFAULT_MASK, DW_IC_INTR_MASK);
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn dwi2c_wait_bus_not_busy(bus: Bus) -> u32 {
    unsafe {
        let mut timeout: c_int = TIMEOUT * 150;
        let mut short_polls: c_int = 4;

        while rd(bus, DW_IC_STATUS) & DW_IC_STATUS_ACTIVITY != 0 {
            if timeout <= 0 {
                log(bus, c"Warning: Timeout waiting for bus not to be busy", 0);
                return DWI2C_BUSY;
            }
            timeout -= 1;
            let polls = short_polls;
            short_polls -= 1;
            if polls > 0 {
                ((*(*bus).ops).udelay)((*bus).ctx, 25);
            } else {
                ((*(*bus).ops).msleep)((*bus).ctx, 1);
            }
        }

        DWI2C_SUCCESS
    }
}

#[no_mangle]
pub unsafe extern "C" fn dwi2c_read_clear_interrupt_bits(bus: Bus) -> u32 {
    unsafe {
        let stat = rd(bus, DW_IC_INTR_STAT);

        if stat & DW_IC_INTR_RX_UNDER != 0 {
            let _ = rd(bus, DW_IC_CLR_RX_UNDER);
        }
        if stat & DW_IC_INTR_RX_OVER != 0 {
            let _ = rd(bus, DW_IC_CLR_RX_OVER);
        }
        if stat & DW_IC_INTR_TX_OVER != 0 {
            let _ = rd(bus, DW_IC_CLR_TX_OVER);
        }
        if stat & DW_IC_INTR_RD_REQ != 0 {
            let _ = rd(bus, DW_IC_CLR_RD_REQ);
        }
        if stat & DW_IC_INTR_TX_ABRT != 0 {
            (*bus).abort_source = rd(bus, DW_IC_TX_ABRT_SOURCE);
            let _ = rd(bus, DW_IC_CLR_TX_ABRT);
        }
        if stat & DW_IC_INTR_RX_DONE != 0 {
            let _ = rd(bus, DW_IC_CLR_RX_DONE);
        }
        if stat & DW_IC_INTR_ACTIVITY != 0 {
            let _ = rd(bus, DW_IC_CLR_ACTIVITY);
        }
        if stat & DW_IC_INTR_STOP_DET != 0 {
            let _ = rd(bus, DW_IC_CLR_STOP_DET);
        }
        if stat & DW_IC_INTR_START_DET != 0 {
            let _ = rd(bus, DW_IC_CLR_START_DET);
        }
        if stat & DW_IC_INTR_GEN_CALL != 0 {
            let _ = rd(bus, DW_IC_CLR_GEN_CALL);
        }

        stat
    }
}

unsafe fn message(bus: Bus, index: c_int) -> *mut dwi2c_message {
    unsafe { (*bus).messages.offset(index as isize) }
}

#[no_mangle]
pub unsafe extern "C" fn dwi2c_read_from_bus(bus: Bus) {
    unsafe {
        let mut receive_valid = rd(bus, DW_IC_RXFLR) as c_int;
        if receive_valid < 0 || receive_valid > (*bus).receive_outstanding {
            (*bus).message_error = -1;
            return;
        }

        while (*bus).message_read_index < (*bus).message_number {
            let current = message(bus, (*bus).message_read_index);

            // if current message is not a read, skip
            if (*current).flags & I2C_M_RD == 0 {
                (*bus).message_read_index += 1;
                continue;
            }

            // if a read is not in progress then take the length and the current message in the loop
            // else just set the length and buffer to the previous length and buffer
            let (mut length, mut buffer): (u32, *mut u8) = if (*bus).status & STATUS_READ_IN_PROGRESS == 0 {
                ((*current).length as u32, (*current).buffer)
            } else {
                ((*bus).receive_buffer_length, (*bus).receive_buffer)
            };

            // collect data from receive buffer
            while length > 0 && receive_valid > 0 {
                *buffer = rd(bus, DW_IC_DATA_CMD) as u8;
                buffer = buffer.wrapping_add(1);
                (*bus).receive_outstanding -= 1;
                length -= 1;
                receive_valid -= 1;
            }

            // if there are still more messages to read, set status to read in progress and continue
            // else remove read in progress status
            if length > 0 {
                (*bus).status |= STATUS_READ_IN_PROGRESS;
                (*bus).receive_buffer_length = length;
                (*bus).receive_buffer = buffer;
                return;
            } else {
                (*bus).status &= !STATUS_READ_IN_PROGRESS;
            }
            (*bus).message_read_index += 1;
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn dwi2c_transfer_message_to_bus(bus: Bus) {
    unsafe {
        let mut interrupt_mask = DW_IC_INTR_DEFAULT_MASK;
        let mut buffer_length = (*bus).transaction_buffer_length;
        let mut buffer = (*bus).transaction_buffer;

        while (*bus).message_write_index < (*bus).message_number {
            let msg = message(bus, (*bus).message_write_index);
            if (*bus).status & STATUS_WRITE_IN_PROGRESS == 0 {
                buffer = (*msg).buffer;
                buffer_length = (*msg).length as u32;
            }

            // No command may have fit on the previous interrupt. Attach RESTART
            // to the first command actually queued for each subsequent message.
            let mut need_restart = (*bus).bus_config & DW_IC_CON_RESTART_EN != 0
                && (*bus).message_write_index > 0
                && buffer_length == (*msg).length as u32;
            let is_read = (*msg).flags & I2C_M_RD != 0;
            let mut transaction_limit = (*bus).transaction_fifo_depth.wrapping_sub(rd(bus, DW_IC_TXFLR)) as c_int;
            let mut receive_limit = (*bus).receive_fifo_depth.wrapping_sub(rd(bus, DW_IC_RXFLR)) as c_int;

            // Outstanding reads include both queued commands and unread RX data.
            // Limit the batch by each constraint independently.
            if is_read {
                let credits = ((*bus).receive_fifo_depth as c_int).wrapping_sub((*bus).receive_outstanding);
                if receive_limit > credits {
                    receive_limit = credits;
                }
            }

            while buffer_length > 0 && transaction_limit > 0 && receive_limit > 0 {
                let mut command: u32 = 0;

                // If IC_EMPTYFIFO_HOLD_MASTER_EN is set we must manually set the stop bit. However, it cannot be
                // detected from the registers so we set it always when writing/reading the last byte.
                if (*bus).message_write_index == (*bus).message_number - 1 && buffer_length == 1 {
                    command |= 0x200;
                }

                if need_restart {
                    command |= 0x400;
                    need_restart = false;
                }
                if is_read {
                    wr(bus, command | 0x100, DW_IC_DATA_CMD);
                    receive_limit -= 1;
                    (*bus).receive_outstanding += 1;
                } else {
                    let byte = *buffer as u32;
                    buffer = buffer.wrapping_add(1);
                    wr(bus, command | byte, DW_IC_DATA_CMD);
                }
                transaction_limit -= 1;
                buffer_length -= 1;
            }

            (*bus).transaction_buffer = buffer;
            (*bus).transaction_buffer_length = buffer_length;

            if buffer_length > 0 {
                (*bus).status |= STATUS_WRITE_IN_PROGRESS;
                break;
            } else {
                (*bus).status &= !STATUS_WRITE_IN_PROGRESS;
            }
            (*bus).message_write_index += 1;
        }

        // If i2c_msg index search is completed, we don't need TX_EMPTY interrupt any more.
        if (*bus).message_write_index == (*bus).message_number {
            interrupt_mask &= !DW_IC_INTR_TX_EMPTY;
            // All commands are queued. RX_FULL can now wait for the rest of the read, including a short tail,
            // without delaying further TX refills.
            if (*bus).receive_outstanding > 1 {
                wr(bus, ((*bus).receive_outstanding - 1) as u32, DW_IC_RX_TL);
            }
        }

        if (*bus).message_error != 0 {
            interrupt_mask = 0;
        }

        wr(bus, interrupt_mask, DW_IC_INTR_MASK);
    }
}

/// Interrupt service. The caller masks and unmasks the interrupt line around it.
#[no_mangle]
pub unsafe extern "C" fn dwi2c_handle_interrupt(bus: Bus) {
    unsafe {
        if (*bus).awake == 0 {
            return;
        }

        let enabled = rd(bus, DW_IC_ENABLE);
        let mut status = rd(bus, DW_IC_RAW_INTR_STAT);

        if enabled == 0 || status & !DW_IC_INTR_ACTIVITY == 0 || status == 0xFFFF_FFFF {
            return;
        }

        status = dwi2c_read_clear_interrupt_bits(bus);

        let mut completed = false;
        if status & DW_IC_INTR_TX_ABRT != 0 {
            (*bus).command_error |= DW_IC_ERR_TX_ABRT;
            (*bus).status = STATUS_IDLE;
            (*bus).receive_outstanding = 0;

            wr(bus, 0, DW_IC_INTR_MASK);
            completed = true; // goto wakeup
        }

        if !completed {
            if status & DW_IC_INTR_STOP_DET != 0 {
                (*bus).status |= STATUS_STOP_SEEN;
                if (*bus).message_write_index != (*bus).message_number {
                    (*bus).message_error = -1;
                }
            }

            if status & DW_IC_INTR_RX_FULL != 0 || (status & DW_IC_INTR_STOP_DET != 0 && (*bus).receive_outstanding != 0) {
                dwi2c_read_from_bus(bus);
            }

            if (*bus).message_error != 0 {
                wr(bus, 0, DW_IC_INTR_MASK);
            } else if (*bus).status & STATUS_STOP_SEEN != 0 {
                // A final byte can become visible after STOP. Deliver even a short
                // tail and remember STOP while waiting for the next RX interrupt.
                if (*bus).receive_outstanding != 0 {
                    wr(bus, 0, DW_IC_RX_TL);
                }
            } else if status & DW_IC_INTR_TX_EMPTY != 0 {
                dwi2c_transfer_message_to_bus(bus);
            }
        }

        // wakeup:
        if (*bus).command_error != 0
            || (*bus).message_error != 0
            || ((*bus).status & STATUS_STOP_SEEN != 0 && (*bus).receive_outstanding == 0)
        {
            (*bus).status &= !STATUS_STOP_SEEN;
            // Mark completion before waking up: dwi2c_prepare_transfer() checks the flag, so a wakeup that
            // arrives before it went to sleep is no longer lost
            command_complete(bus).store(1, Ordering::Release);
            ((*(*bus).ops).wake)((*bus).ctx);
        } else if (*bus).access_intr_mask_workaround != 0 {
            // Workaround to trigger pending interrupt
            let mask = rd(bus, DW_IC_INTR_MASK);
            wr(bus, 0, DW_IC_INTR_MASK);
            wr(bus, mask, DW_IC_INTR_MASK);
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn dwi2c_request_transfer(bus: Bus) {
    unsafe {
        if (*bus).access_intr_mask_workaround != 0 {
            // Linux code works with black magic, on macOS with AMD I2C turning off the adapter
            // and rewriting the bus settings is required
            let _ = dwi2c_init_bus(bus);
        } else {
            let _ = dwi2c_toggle_bus_state(bus, false);
        }

        // if the slave address is ten bit address, enable 10BITADDR
        let orig = rd(bus, DW_IC_CON);
        let mut i2c_configuration = orig;
        let mut i2c_target: u32 = 0;
        let msg = message(bus, (*bus).message_write_index);
        if (*msg).flags & I2C_M_TEN != 0 {
            i2c_configuration |= DW_IC_CON_10BITADDR_MASTER;
            // If I2C_DYNAMIC_TAR_UPDATE is set, the 10-bit addressing mode has to be enabled via bit 12 of
            // IC_TAR register. We set it always as I2C_DYNAMIC_TAR_UPDATE can't be detected from registers.
            i2c_target = DW_IC_TAR_10BITADDR_MASTER;
        } else {
            i2c_configuration &= !DW_IC_CON_10BITADDR_MASTER;
        }

        if i2c_configuration != orig {
            wr(bus, i2c_configuration, DW_IC_CON);
        }

        // Set the slave (target) address and enable 10-bit addressing mode if applicable.
        wr(bus, (*msg).address as u32 | i2c_target, DW_IC_TAR);

        dwi2c_toggle_interrupts(bus, false);
        // A previous read may have raised the threshold for its final batch.
        wr(bus, 0, DW_IC_RX_TL);

        let _ = dwi2c_toggle_bus_state(bus, true);

        // Dummy read to avoid the register getting stuck on Bay Trail
        let _ = rd(bus, DW_IC_ENABLE_STATUS);

        dwi2c_toggle_interrupts(bus, true);
    }
}

unsafe fn log_abort(bus: Bus) {
    unsafe {
        log(bus, c"I2C Transaction error details", 0);
        let source = (*bus).abort_source;
        let reasons: [(u32, &core::ffi::CStr); 11] = [
            (DW_IC_TX_ABRT_7B_ADDR_NOACK, c"slave address not acknowledged (7bit mode)"),
            (DW_IC_TX_ABRT_10ADDR1_NOACK, c"first address byte not acknowledged (10bit mode)"),
            (DW_IC_TX_ABRT_10ADDR2_NOACK, c"second address byte not acknowledged (10bit mode)"),
            (DW_IC_TX_ABRT_TXDATA_NOACK, c"data not acknowledged"),
            (DW_IC_TX_ABRT_GCALL_NOACK, c"no acknowledgement for a general call"),
            (DW_IC_TX_ABRT_GCALL_READ, c"read after general call"),
            (DW_IC_TX_ABRT_SBYTE_ACKDET, c"start byte acknowledged"),
            (DW_IC_TX_ABRT_SBYTE_NORSTRT, c"trying to send start byte when restart is disabled"),
            (DW_IC_TX_ABRT_10B_RD_NORSTRT, c"trying to read when restart is disabled (10bit mode)"),
            (DW_IC_TX_ABRT_MASTER_DIS, c"trying to use disabled adapter"),
            (DW_IC_TX_ARB_LOST, c"lost arbitration"),
        ];
        for (bit, text) in reasons {
            if source & bit != 0 {
                log(bus, text, 0);
            }
        }
        log(bus, c"I2C Transaction error: 0x%08x - aborting", source);
    }
}

/// The message list lives on the caller's stack. Once the bus is disabled nothing may walk it any more: an interrupt
/// that arrives late (shared line, a stuck status bit) would otherwise read and write through a dangling pointer,
/// and with write index != message count it would keep TX_EMPTY enabled and storm.
unsafe fn forget_messages(bus: Bus) {
    unsafe {
        (*bus).messages = null_mut();
        (*bus).message_number = 0;
        (*bus).message_write_index = 0;
        (*bus).message_read_index = 0;
        (*bus).transaction_buffer = null_mut();
        (*bus).transaction_buffer_length = 0;
        (*bus).receive_buffer = null_mut();
        (*bus).receive_buffer_length = 0;
    }
}

/// True if the master is still ACTIVE about 20 ms after the transfer ended (Linux i2c_dw_is_controller_active)
unsafe fn master_still_active(bus: Bus) -> bool {
    unsafe {
        if rd(bus, DW_IC_STATUS) & DW_IC_STATUS_MASTER_ACTIVITY == 0 {
            return false;
        }
        for _ in 0..18 {
            ((*(*bus).ops).msleep)((*bus).ctx, 1);
            if rd(bus, DW_IC_STATUS) & DW_IC_STATUS_MASTER_ACTIVITY == 0 {
                return false;
            }
        }
        true
    }
}

#[no_mangle]
pub unsafe extern "C" fn dwi2c_prepare_transfer(bus: Bus, messages: *mut dwi2c_message, number: *mut c_int) -> u32 {
    unsafe {
        let mut timed_out = false;

        if (*bus).awake == 0 || dwi2c_wait_bus_not_busy(bus) != DWI2C_SUCCESS {
            return DWI2C_BUSY;
        }

        (*bus).messages = messages;
        (*bus).message_number = *number;
        (*bus).command_error = 0;
        (*bus).message_write_index = 0;
        (*bus).message_read_index = 0;
        (*bus).message_error = 0;
        (*bus).status = STATUS_IDLE;
        (*bus).abort_source = 0;
        (*bus).receive_outstanding = 0;
        command_complete(bus).store(0, Ordering::Release);

        dwi2c_request_transfer(bus);

        // Wait up to 1 s for the transfer to complete (10 ms are needed e.g. when reading the HID descriptor for
        // the first time). The interrupt handler can complete the transfer before this thread reaches the sleep:
        // check the completion flag and sleep in short slices, so a lost wakeup costs at most one slice. The sleep
        // is uninterruptible: an interrupted sleep used to be treated like a completed transfer.
        let deadline = now_ns(bus).wrapping_add(1_000_000_000);
        while command_complete(bus).load(Ordering::Acquire) == 0 {
            let now = now_ns(bus);
            if now >= deadline {
                timed_out = true;
                break;
            }
            let mut slice = DWI2C_WAIT_SLICE_NS;
            if now.wrapping_add(slice) > deadline {
                slice = deadline - now;
            }
            ((*(*bus).ops).sleep_slice)((*bus).ctx, slice);
        }

        // Mask the controller's interrupts before the bus is disabled and the message list is forgotten, so that
        // no new interrupt is raised while the caller's buffers are about to go out of scope. (An interrupt handler
        // that is already running on another CPU is not waited for here.)
        dwi2c_toggle_interrupts(bus, false);

        if timed_out {
            log(bus, c"Timeout waiting for bus to accept transfer request", 0);
            let _ = dwi2c_init_bus(bus);
            forget_messages(bus);
            return DWI2C_TIMEOUT;
        }

        // Linux i2c-designware: STOP_DET can arrive while the master is still ACTIVE (about 1 in 500 transfers).
        // Disabling the controller then can leave MASTER_ON_HOLD holding SCL low, so re-initialise it instead.
        // Otherwise we must disable the adapter before returning and signalling the end of the current transfer,
        // or the hardware might keep generating interrupts and race with the following transfer.
        if master_still_active(bus) {
            log(bus, c"Controller active after transfer, recovering", 0);
            let _ = dwi2c_init_bus(bus);
        } else {
            let _ = dwi2c_toggle_bus_state(bus, false);
        }
        forget_messages(bus);

        if (*bus).message_error != 0 {
            return DWI2C_ERROR;
        }

        if (*bus).command_error == 0 {
            return DWI2C_SUCCESS;
        }

        if (*bus).command_error == DW_IC_ERR_TX_ABRT {
            log_abort(bus);
            // Lost arbitration is the one abort worth retrying (Linux returns -EAGAIN for it); dwi2c_transfer()
            // repeats the whole transfer on DWI2C_NOT_READY.
            return if (*bus).abort_source & DW_IC_TX_ARB_LOST != 0 { DWI2C_NOT_READY } else { DWI2C_ERROR };
        }

        DWI2C_NOT_READY
    }
}

/// The whole transfer: validates the message list, then tries up to 6 times while the engine reports
/// DWI2C_NOT_READY. The caller serialises transfers and runs this on the command gate.
#[no_mangle]
pub unsafe extern "C" fn dwi2c_transfer(bus: Bus, messages: *mut dwi2c_message, number: *mut c_int) -> u32 {
    unsafe {
        if messages.is_null() || *number <= 0 {
            return DWI2C_BAD_ARGUMENT;
        }

        // IC_TAR is programmed once for the whole transfer. Reject unsupported
        // message lists before issuing a partial transaction on the bus.
        for i in 0..*number as isize {
            let m = messages.offset(i);
            if (*m).length == 0 || (*m).address != (*messages).address {
                return DWI2C_ERROR;
            }
            if (*m).buffer.is_null() {
                return DWI2C_BAD_ARGUMENT;
            }
        }

        let mut ret = DWI2C_SUCCESS;
        for _ in 0..=5 {
            ret = dwi2c_prepare_transfer(bus, messages, number);
            if ret != DWI2C_NOT_READY {
                break;
            }
        }
        ret
    }
}
