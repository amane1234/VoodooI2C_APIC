//! The Synopsys DesignWare I2C controller engine: interrupt handling, FIFO feeding and
//! draining, the bus enable handshake, transfer sequencing with its completion wait, and bus timing derivation.
//! The same functions and C ABI as DWI2CCore.h; register access, delays, time, sleeping and logging come in
//! through struct dwi2c_ops, as declared there.
//!
//! Context rules are those of the C++ driver: dwi2c_handle_interrupt() runs in direct interrupt context (it must not
//! block or allocate; the ops it uses are read_reg, write_reg and wake) while a transfer waits on another thread, so
//! every field of the bus that can change is an atomic and the bus is only ever borrowed shared. The orderings are
//! relaxed (a plain load or store on x86_64), except command_complete with release/acquire.

use core::ffi::{c_char, c_int};
use core::mem::{offset_of, size_of};
use core::ptr::null_mut;
use core::sync::atomic::{AtomicI32, AtomicPtr, AtomicU32, AtomicU8, Ordering};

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
    pub standard_mode: u8,
}

type Ctx = *mut core::ffi::c_void;

/// All of them must be set, as for the C code. By the contract of DWI2CCore.h they may be called with the `ctx` of the
/// bus they belong to, which is why they are safe to call here: the fields are private, so a table only comes from C.
#[repr(C)]
pub struct dwi2c_ops {
    read_reg: extern "C" fn(Ctx, u32) -> u32,
    write_reg: extern "C" fn(Ctx, u32, u32),
    udelay: extern "C" fn(Ctx, u32),
    msleep: extern "C" fn(Ctx, u32),
    now_ns: extern "C" fn(Ctx) -> u64,
    wake: extern "C" fn(Ctx),
    sleep_slice: extern "C" fn(Ctx, u64),
    acpi_params: extern "C" fn(Ctx, *const c_char, *mut u32, *mut u32, *mut u32) -> bool,
    log: extern "C" fn(Ctx, *const c_char, u32),
}

/// A `dwi2c_bus_config` inside the bus
#[repr(C)]
struct AtomicBusConfig {
    ss_hcnt: AtomicU32,
    fs_hcnt: AtomicU32,
    ss_lcnt: AtomicU32,
    fs_lcnt: AtomicU32,
    sda_hold: AtomicU32,
}

#[repr(C)]
pub struct dwi2c_bus {
    // set by C before the first call and never changed; the table is a static of the driver
    ops: &'static dwi2c_ops,
    ctx: Ctx,

    abort_source: AtomicU32,
    acpi_config: AtomicBusConfig,
    awake: AtomicU8,
    bus_config: AtomicU32,
    command_error: AtomicI32,
    command_complete: AtomicU8,
    functionality: AtomicU32,
    messages: AtomicPtr<dwi2c_message>,
    message_error: AtomicI32,
    message_number: AtomicI32,
    message_read_index: AtomicI32,
    message_write_index: AtomicI32,
    name: AtomicPtr<c_char>,
    receive_buffer_length: AtomicU32,
    receive_buffer: AtomicPtr<u8>,
    receive_fifo_depth: AtomicU32,
    receive_outstanding: AtomicI32,
    status: AtomicU32,
    transaction_buffer_length: AtomicU32,
    transaction_buffer: AtomicPtr<u8>,
    transaction_fifo_depth: AtomicU32,
    access_intr_mask_workaround: AtomicU8,
}

// The layout of DWI2CCore.h on LP64 (numbers from a C compiler)
const _: () = {
    assert!(size_of::<dwi2c_message>() == 24 && offset_of!(dwi2c_message, buffer) == 8);
    assert!(offset_of!(dwi2c_message, flags) == 16 && offset_of!(dwi2c_message, length) == 18);
    assert!(size_of::<dwi2c_bus_config>() == 20);
    assert!(size_of::<dwi2c_props>() == 40 && offset_of!(dwi2c_props, fs_lcnt) == 32 && offset_of!(dwi2c_props, mask_quirk) == 36);
    assert!(offset_of!(dwi2c_props, standard_mode) == 37);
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

use core::ffi::CStr;

// ---- the only place that touches the C memory ----

/// Access to the C side of the engine: the bus, its ops, the caller's message list and data buffers.
///
/// The unsafe code of the engine is in this module and at the two entry points that take a message list. The
/// contract of DWI2CCore.h: the bus has its ops set and stays valid for the call; while a transfer runs, `messages`
/// holds `message_number` messages and each message buffer holds `length` bytes; concurrent access follows the C
/// driver's rules (interrupt handler versus transfer thread).
mod access {
    use super::*;
    use core::sync::atomic::Ordering::Relaxed;

    pub(super) type BusRef<'a> = &'a dwi2c_bus;

    /// The caller's message array and its count, as passed to dwi2c_prepare_transfer()
    #[derive(Clone, Copy)]
    pub(super) struct MessageList<'a> {
        messages: *mut dwi2c_message,
        number: &'a c_int,
    }

    /// A copy of one message; its buffer can only be reached as a `Cursor`
    #[derive(Clone, Copy)]
    pub(super) struct Message(dwi2c_message);

    /// A position in a message's data buffer
    #[derive(Clone, Copy)]
    pub(super) struct Cursor(*mut u8);

    impl dwi2c_bus {
        // ops

        #[inline(always)]
        pub(super) fn rd(&self, reg: u32) -> u32 {
            (self.ops.read_reg)(self.ctx, reg)
        }

        #[inline(always)]
        pub(super) fn wr(&self, value: u32, reg: u32) {
            (self.ops.write_reg)(self.ctx, value, reg)
        }

        #[inline(always)]
        pub(super) fn udelay(&self, us: u32) {
            (self.ops.udelay)(self.ctx, us)
        }

        #[inline(always)]
        pub(super) fn msleep(&self, ms: u32) {
            (self.ops.msleep)(self.ctx, ms)
        }

        #[inline(always)]
        pub(super) fn now_ns(&self) -> u64 {
            (self.ops.now_ns)(self.ctx)
        }

        #[inline(always)]
        pub(super) fn wake(&self) {
            (self.ops.wake)(self.ctx)
        }

        #[inline(always)]
        pub(super) fn sleep_slice(&self, ns: u64) {
            (self.ops.sleep_slice)(self.ctx, ns)
        }

        #[inline(always)]
        pub(super) fn log(&self, message: &CStr, arg: u32) {
            (self.ops.log)(self.ctx, message.as_ptr(), arg)
        }

        /// The ACPI method `name` fills in what it has; `third` may be absent
        pub(super) fn acpi_params(&self, name: &CStr, first: &mut u32, second: &mut u32, third: Option<&mut u32>) -> bool {
            let third = third.map_or(null_mut(), |t| t as *mut u32);
            (self.ops.acpi_params)(self.ctx, name.as_ptr(), first, second, third)
        }

        // the bus timing from the ACPI tables

        pub(super) fn acpi_config(&self) -> dwi2c_bus_config {
            let c = &self.acpi_config;
            dwi2c_bus_config {
                ss_hcnt: c.ss_hcnt.load(Relaxed),
                fs_hcnt: c.fs_hcnt.load(Relaxed),
                ss_lcnt: c.ss_lcnt.load(Relaxed),
                fs_lcnt: c.fs_lcnt.load(Relaxed),
                sda_hold: c.sda_hold.load(Relaxed),
            }
        }

        pub(super) fn set_acpi_config(&self, value: dwi2c_bus_config) {
            let c = &self.acpi_config;
            c.ss_hcnt.store(value.ss_hcnt, Relaxed);
            c.fs_hcnt.store(value.fs_hcnt, Relaxed);
            c.ss_lcnt.store(value.ss_lcnt, Relaxed);
            c.fs_lcnt.store(value.fs_lcnt, Relaxed);
            c.sda_hold.store(value.sda_hold, Relaxed);
        }

        // the completion flag, shared with the interrupt handler

        pub(super) fn set_command_complete(&self, value: u8) {
            self.command_complete.store(value, Ordering::Release)
        }

        pub(super) fn command_complete(&self) -> u8 {
            self.command_complete.load(Ordering::Acquire)
        }

        // the message list

        pub(super) fn set_messages(&self, list: MessageList) {
            self.messages.store(list.messages, Relaxed);
        }

        /// The message at `index` of the current list (0 <= index < message_number)
        pub(super) fn message(&self, index: c_int) -> Message {
            // SAFETY: the module contract; the engine only asks for indices below message_number
            Message(unsafe { self.messages.load(Relaxed).offset(index as isize).read() })
        }

        /// Forgets the list and the buffers (see forget_messages)
        pub(super) fn clear_message_pointers(&self) {
            self.messages.store(null_mut(), Relaxed);
            self.transaction_buffer.store(null_mut(), Relaxed);
            self.receive_buffer.store(null_mut(), Relaxed);
        }

        pub(super) fn transaction_buffer(&self) -> Cursor {
            Cursor(self.transaction_buffer.load(Relaxed))
        }

        pub(super) fn set_transaction_buffer(&self, cursor: Cursor) {
            self.transaction_buffer.store(cursor.0, Relaxed);
        }

        pub(super) fn receive_buffer(&self) -> Cursor {
            Cursor(self.receive_buffer.load(Relaxed))
        }

        pub(super) fn set_receive_buffer(&self, cursor: Cursor) {
            self.receive_buffer.store(cursor.0, Relaxed);
        }
    }

    /// One getter and one setter per field, each a single load or store
    macro_rules! fields {
        ($($field:ident, $set:ident: $t:ty;)*) => {
            impl dwi2c_bus {
                $(
                    #[inline(always)]
                    pub(super) fn $field(&self) -> $t {
                        self.$field.load(Relaxed)
                    }
                    #[inline(always)]
                    #[allow(dead_code)]
                    pub(super) fn $set(&self, value: $t) {
                        self.$field.store(value, Relaxed)
                    }
                )*
            }
        };
    }

    fields! {
        abort_source, set_abort_source: u32;
        awake, set_awake: u8;
        bus_config, set_bus_config: u32;
        command_error, set_command_error: c_int;
        message_error, set_message_error: c_int;
        message_number, set_message_number: c_int;
        message_read_index, set_message_read_index: c_int;
        message_write_index, set_message_write_index: c_int;
        receive_buffer_length, set_receive_buffer_length: u32;
        receive_fifo_depth, set_receive_fifo_depth: u32;
        receive_outstanding, set_receive_outstanding: c_int;
        status, set_status: u32;
        transaction_buffer_length, set_transaction_buffer_length: u32;
        transaction_fifo_depth, set_transaction_fifo_depth: u32;
        access_intr_mask_workaround, set_access_intr_mask_workaround: u8;
    }

    impl<'a> MessageList<'a> {
        /// # Safety
        /// `messages` is what DWI2CCore.h asks of dwi2c_prepare_transfer(): it holds `*number` messages whose
        /// buffers stay valid until the transfer returns.
        pub(super) unsafe fn new(messages: *mut dwi2c_message, number: &'a c_int) -> Self {
            MessageList { messages, number }
        }

        pub(super) fn number(self) -> c_int {
            *self.number
        }
    }

    impl Message {
        pub(super) fn address(self) -> u16 {
            self.0.address
        }
        pub(super) fn flags(self) -> u16 {
            self.0.flags
        }
        pub(super) fn length(self) -> u16 {
            self.0.length
        }
        pub(super) fn buffer(self) -> Cursor {
            Cursor(self.0.buffer)
        }
    }

    impl Cursor {
        /// The byte here; the engine stays within the message's length
        pub(super) fn read(self) -> u8 {
            // SAFETY: the module contract (a message buffer holds `length` bytes)
            unsafe { self.0.read() }
        }

        pub(super) fn write(self, value: u8) {
            // SAFETY: as above
            unsafe { self.0.write(value) }
        }

        pub(super) fn next(self) -> Cursor {
            Cursor(self.0.wrapping_add(1))
        }
    }
}

use access::{BusRef, MessageList};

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

// ---- the C entry points ----

/// Reads the FIFO depths and derives the bus timing from props, SSCN/FMCN and the controller version.
/// DWI2C_ERROR if there is no clock rate.
#[no_mangle]
pub extern "C" fn dwi2c_get_bus_config(bus: &dwi2c_bus, props: &dwi2c_props) -> u32 {
    get_bus_config(bus, props)
}

/// Writes the timing, thresholds and configuration into the controller
#[no_mangle]
pub extern "C" fn dwi2c_init_bus(bus: &dwi2c_bus) -> u32 {
    init_bus(bus)
}

/// Enables (true) or disables the controller and waits up to 250 ms for it to follow
#[no_mangle]
pub extern "C" fn dwi2c_toggle_bus_state(bus: &dwi2c_bus, enable: bool) -> u32 {
    toggle_bus_state(bus, enable)
}

#[no_mangle]
pub extern "C" fn dwi2c_toggle_interrupts(bus: &dwi2c_bus, enable: bool) {
    toggle_interrupts(bus, enable)
}

#[no_mangle]
pub extern "C" fn dwi2c_wait_bus_not_busy(bus: &dwi2c_bus) -> u32 {
    wait_bus_not_busy(bus)
}

#[no_mangle]
pub extern "C" fn dwi2c_read_clear_interrupt_bits(bus: &dwi2c_bus) -> u32 {
    read_clear_interrupt_bits(bus)
}

/// With a transfer in progress
#[no_mangle]
pub extern "C" fn dwi2c_read_from_bus(bus: &dwi2c_bus) {
    read_from_bus(bus)
}

/// With a transfer in progress
#[no_mangle]
pub extern "C" fn dwi2c_transfer_message_to_bus(bus: &dwi2c_bus) {
    transfer_message_to_bus(bus)
}

/// Interrupt service. The caller masks and unmasks the interrupt line around it.
#[no_mangle]
pub extern "C" fn dwi2c_handle_interrupt(bus: &dwi2c_bus) {
    handle_interrupt(bus)
}

/// With a transfer in progress
#[no_mangle]
pub extern "C" fn dwi2c_request_transfer(bus: &dwi2c_bus) {
    request_transfer(bus)
}

/// # Safety
/// `messages` holds `*number` messages, as DWI2CCore.h asks.
#[no_mangle]
pub unsafe extern "C" fn dwi2c_prepare_transfer(bus: &dwi2c_bus, messages: *mut dwi2c_message, number: &c_int) -> u32 {
    // SAFETY: the caller's contract
    prepare_transfer(bus, unsafe { MessageList::new(messages, number) })
}

/// The whole transfer: validates the message list, then tries up to 6 times while the engine reports
/// DWI2C_NOT_READY. The caller serialises transfers and runs this on the command gate.
///
/// # Safety
/// `messages` is NULL or holds `*number` messages.
#[no_mangle]
pub unsafe extern "C" fn dwi2c_transfer(bus: &dwi2c_bus, messages: *mut dwi2c_message, number: &c_int) -> u32 {
    if messages.is_null() || *number <= 0 {
        return DWI2C_BAD_ARGUMENT;
    }
    // SAFETY: not null, *number > 0 messages (the caller's contract)
    let (slice, list) = unsafe { (core::slice::from_raw_parts(messages, *number as usize), MessageList::new(messages, number)) };
    transfer(bus, slice, list)
}

// ---- the engine (safe) ----

fn get_bus_config(bus: BusRef, props: &dwi2c_props) -> u32 {
    let param = bus.rd(DW_IC_COMP_PARAM_1);
    bus.set_transaction_fifo_depth(((param >> 16) & 0xff) + 1);
    bus.set_receive_fifo_depth(((param >> 8) & 0xff) + 1);

    bus.set_acpi_config(dwi2c_bus_config::default());

    let clk_khz = props.clk_rate_hz / 1000;
    if clk_khz == 0 {
        bus.log(c"Failed to find clock (I2CClkRate)!", 0);
        return DWI2C_ERROR;
    }

    // Controller defaults
    let mut cfg = dwi2c_bus_config {
        sda_hold: props.sda_hold,
        ss_hcnt: props.ss_hcnt,
        ss_lcnt: props.ss_lcnt,
        fs_hcnt: props.fs_hcnt,
        fs_lcnt: props.fs_lcnt,
    };
    bus.set_access_intr_mask_workaround(props.mask_quirk);

    let sda_fall_ns = if props.sda_fall_ns != 0 { props.sda_fall_ns } else { 300 }; // 0.3us default
    let scl_fall_ns = if props.scl_fall_ns != 0 { props.scl_fall_ns } else { 300 }; // 0.3us default

    if cfg.sda_hold == 0 {
        cfg.sda_hold = div_round_closest_ull(clk_khz as u64 * props.sda_hold_ns as u64, MICRO_DIV) as u32;
    }

    // Higher priority ACPI configuration. The SDA hold time is the one of the mode the bus runs in, as in Linux
    // i2c_dw_acpi_configure().
    let (ss_sda_hold, fs_sda_hold) =
        if props.standard_mode != 0 { (Some(&mut cfg.sda_hold), None) } else { (None, Some(&mut cfg.sda_hold)) };
    let _ = bus.acpi_params(c"SSCN", &mut cfg.ss_hcnt, &mut cfg.ss_lcnt, ss_sda_hold);
    let _ = bus.acpi_params(c"FMCN", &mut cfg.fs_hcnt, &mut cfg.fs_lcnt, fs_sda_hold);

    // Derive any values not filled in by defaults/acpi
    if cfg.ss_hcnt == 0 || cfg.ss_lcnt == 0 {
        cfg.ss_hcnt = dwi2c_scl_hcnt(clk_khz, 4000, sda_fall_ns); // tHigh = 4us
        cfg.ss_lcnt = dwi2c_scl_lcnt(clk_khz, 4700, scl_fall_ns); // tLow = 4.7us
    }

    if cfg.fs_hcnt == 0 || cfg.fs_lcnt == 0 {
        cfg.fs_hcnt = dwi2c_scl_hcnt(clk_khz, 600, sda_fall_ns); // tHigh = 0.6us
        cfg.fs_lcnt = dwi2c_scl_lcnt(clk_khz, 1300, scl_fall_ns); // tLow = 1.3us
    }

    if bus.rd(DW_IC_COMP_VERSION) >= DW_IC_SDA_HOLD_MIN_VERS {
        if cfg.sda_hold == 0 {
            cfg.sda_hold = bus.rd(DW_IC_SDA_HOLD);
        }

        // Workaround for avoiding TX arbitration lost in case I2C slave pulls SDA down "too quickly" after
        // falling edge of SCL by enabling non-zero SDA RX hold. Specification says it extends incoming SDA
        // low to high transition while SCL is high but it appears to help also above issue.
        if cfg.sda_hold & DW_IC_SDA_HOLD_RX_MASK == 0 {
            cfg.sda_hold |= 1u32 << DW_IC_SDA_HOLD_RX_SHIFT;
        }
        bus.set_acpi_config(cfg);
    } else {
        bus.set_acpi_config(cfg);
        bus.log(c"Warning: hardware too old to adjust SDA hold time", 0);
    }

    DWI2C_SUCCESS
}

fn init_bus(bus: BusRef) -> u32 {
    if toggle_bus_state(bus, false) != DWI2C_SUCCESS {
        return DWI2C_ERROR;
    }

    let cfg = bus.acpi_config();
    bus.wr(cfg.ss_hcnt, DW_IC_SS_SCL_HCNT);
    bus.wr(cfg.ss_lcnt, DW_IC_SS_SCL_LCNT);
    bus.wr(cfg.fs_hcnt, DW_IC_FS_SCL_HCNT);
    bus.wr(cfg.fs_lcnt, DW_IC_FS_SCL_LCNT);
    if cfg.sda_hold != 0 {
        bus.wr(cfg.sda_hold, DW_IC_SDA_HOLD);
    }
    bus.wr(bus.transaction_fifo_depth() / 2, DW_IC_TX_TL);
    bus.wr(0, DW_IC_RX_TL);
    bus.wr(bus.bus_config(), DW_IC_CON);

    DWI2C_SUCCESS
}

fn toggle_bus_state(bus: BusRef, enable: bool) -> u32 {
    let want: u32 = enable as u32;
    let deadline = bus.now_ns().wrapping_add(250 * 1_000_000);
    let mut spins = 0u32;
    loop {
        bus.wr(want, DW_IC_ENABLE);
        if bus.rd(DW_IC_ENABLE_STATUS) & 1 == want {
            return DWI2C_SUCCESS;
        }
        if spins < 4 {
            spins += 1;
            bus.udelay(25);
        } else {
            bus.msleep(1);
        }
        if bus.now_ns() >= deadline {
            break;
        }
    }
    if bus.rd(DW_IC_ENABLE_STATUS) & 1 == want {
        return DWI2C_SUCCESS;
    }

    bus.log(c"Timed out waiting for bus to change state", 0);
    DWI2C_TIMEOUT
}

fn toggle_interrupts(bus: BusRef, enable: bool) {
    if !enable {
        bus.wr(0, DW_IC_INTR_MASK);
    } else {
        let _ = bus.rd(DW_IC_CLR_INTR);
        bus.wr(DW_IC_INTR_DEFAULT_MASK, DW_IC_INTR_MASK);
    }
}

fn wait_bus_not_busy(bus: BusRef) -> u32 {
    let mut timeout: c_int = TIMEOUT * 150;
    let mut short_polls: c_int = 4;

    while bus.rd(DW_IC_STATUS) & DW_IC_STATUS_ACTIVITY != 0 {
        if timeout <= 0 {
            bus.log(c"Warning: Timeout waiting for bus not to be busy", 0);
            return DWI2C_BUSY;
        }
        timeout -= 1;
        let polls = short_polls;
        short_polls -= 1;
        if polls > 0 {
            bus.udelay(25);
        } else {
            bus.msleep(1);
        }
    }

    DWI2C_SUCCESS
}

fn read_clear_interrupt_bits(bus: BusRef) -> u32 {
    let stat = bus.rd(DW_IC_INTR_STAT);

    if stat & DW_IC_INTR_RX_UNDER != 0 {
        let _ = bus.rd(DW_IC_CLR_RX_UNDER);
    }
    if stat & DW_IC_INTR_RX_OVER != 0 {
        let _ = bus.rd(DW_IC_CLR_RX_OVER);
    }
    if stat & DW_IC_INTR_TX_OVER != 0 {
        let _ = bus.rd(DW_IC_CLR_TX_OVER);
    }
    if stat & DW_IC_INTR_RD_REQ != 0 {
        let _ = bus.rd(DW_IC_CLR_RD_REQ);
    }
    if stat & DW_IC_INTR_TX_ABRT != 0 {
        bus.set_abort_source(bus.rd(DW_IC_TX_ABRT_SOURCE));
        let _ = bus.rd(DW_IC_CLR_TX_ABRT);
    }
    if stat & DW_IC_INTR_RX_DONE != 0 {
        let _ = bus.rd(DW_IC_CLR_RX_DONE);
    }
    if stat & DW_IC_INTR_ACTIVITY != 0 {
        let _ = bus.rd(DW_IC_CLR_ACTIVITY);
    }
    if stat & DW_IC_INTR_STOP_DET != 0 {
        let _ = bus.rd(DW_IC_CLR_STOP_DET);
    }
    if stat & DW_IC_INTR_START_DET != 0 {
        let _ = bus.rd(DW_IC_CLR_START_DET);
    }
    if stat & DW_IC_INTR_GEN_CALL != 0 {
        let _ = bus.rd(DW_IC_CLR_GEN_CALL);
    }

    stat
}

fn read_from_bus(bus: BusRef) {
    let mut receive_valid = bus.rd(DW_IC_RXFLR) as c_int;
    if receive_valid < 0 || receive_valid > bus.receive_outstanding() {
        bus.set_message_error(-1);
        return;
    }

    while bus.message_read_index() < bus.message_number() {
        let current = bus.message(bus.message_read_index());

        // if current message is not a read, skip
        if current.flags() & I2C_M_RD == 0 {
            bus.set_message_read_index(bus.message_read_index() + 1);
            continue;
        }

        // if a read is not in progress then take the length and the current message in the loop
        // else just set the length and buffer to the previous length and buffer
        let (mut length, mut buffer) = if bus.status() & STATUS_READ_IN_PROGRESS == 0 {
            (current.length() as u32, current.buffer())
        } else {
            (bus.receive_buffer_length(), bus.receive_buffer())
        };

        // collect data from receive buffer
        while length > 0 && receive_valid > 0 {
            buffer.write(bus.rd(DW_IC_DATA_CMD) as u8);
            buffer = buffer.next();
            bus.set_receive_outstanding(bus.receive_outstanding() - 1);
            length -= 1;
            receive_valid -= 1;
        }

        // if there are still more messages to read, set status to read in progress and continue
        // else remove read in progress status
        if length > 0 {
            bus.set_status(bus.status() | STATUS_READ_IN_PROGRESS);
            bus.set_receive_buffer_length(length);
            bus.set_receive_buffer(buffer);
            return;
        } else {
            bus.set_status(bus.status() & !STATUS_READ_IN_PROGRESS);
        }
        bus.set_message_read_index(bus.message_read_index() + 1);
    }
}

fn transfer_message_to_bus(bus: BusRef) {
    let mut interrupt_mask = DW_IC_INTR_DEFAULT_MASK;
    let mut buffer_length = bus.transaction_buffer_length();
    let mut buffer = bus.transaction_buffer();

    while bus.message_write_index() < bus.message_number() {
        let msg = bus.message(bus.message_write_index());
        if bus.status() & STATUS_WRITE_IN_PROGRESS == 0 {
            buffer = msg.buffer();
            buffer_length = msg.length() as u32;
        }

        // No command may have fit on the previous interrupt. Attach RESTART
        // to the first command actually queued for each subsequent message.
        let mut need_restart = bus.bus_config() & DW_IC_CON_RESTART_EN != 0
            && bus.message_write_index() > 0
            && buffer_length == msg.length() as u32;
        let is_read = msg.flags() & I2C_M_RD != 0;
        let mut transaction_limit = bus.transaction_fifo_depth().wrapping_sub(bus.rd(DW_IC_TXFLR)) as c_int;
        let mut receive_limit = bus.receive_fifo_depth().wrapping_sub(bus.rd(DW_IC_RXFLR)) as c_int;

        // Outstanding reads include both queued commands and unread RX data.
        // Limit the batch by each constraint independently.
        if is_read {
            let credits = (bus.receive_fifo_depth() as c_int).wrapping_sub(bus.receive_outstanding());
            if receive_limit > credits {
                receive_limit = credits;
            }
        }

        while buffer_length > 0 && transaction_limit > 0 && receive_limit > 0 {
            let mut command: u32 = 0;

            // If IC_EMPTYFIFO_HOLD_MASTER_EN is set we must manually set the stop bit. However, it cannot be
            // detected from the registers so we set it always when writing/reading the last byte.
            if bus.message_write_index() == bus.message_number() - 1 && buffer_length == 1 {
                command |= 0x200;
            }

            if need_restart {
                command |= 0x400;
                need_restart = false;
            }
            if is_read {
                bus.wr(command | 0x100, DW_IC_DATA_CMD);
                receive_limit -= 1;
                bus.set_receive_outstanding(bus.receive_outstanding() + 1);
            } else {
                let byte = buffer.read() as u32;
                buffer = buffer.next();
                bus.wr(command | byte, DW_IC_DATA_CMD);
            }
            transaction_limit -= 1;
            buffer_length -= 1;
        }

        bus.set_transaction_buffer(buffer);
        bus.set_transaction_buffer_length(buffer_length);

        if buffer_length > 0 {
            bus.set_status(bus.status() | STATUS_WRITE_IN_PROGRESS);
            break;
        } else {
            bus.set_status(bus.status() & !STATUS_WRITE_IN_PROGRESS);
        }
        bus.set_message_write_index(bus.message_write_index() + 1);
    }

    // If i2c_msg index search is completed, we don't need TX_EMPTY interrupt any more.
    if bus.message_write_index() == bus.message_number() {
        interrupt_mask &= !DW_IC_INTR_TX_EMPTY;
        // All commands are queued. RX_FULL can now wait for the rest of the read, including a short tail,
        // without delaying further TX refills.
        if bus.receive_outstanding() > 1 {
            bus.wr((bus.receive_outstanding() - 1) as u32, DW_IC_RX_TL);
        }
    }

    if bus.message_error() != 0 {
        interrupt_mask = 0;
    }

    bus.wr(interrupt_mask, DW_IC_INTR_MASK);
}

fn handle_interrupt(bus: BusRef) {
    if bus.awake() == 0 {
        return;
    }

    let enabled = bus.rd(DW_IC_ENABLE);
    let mut status = bus.rd(DW_IC_RAW_INTR_STAT);

    if enabled == 0 || status & !DW_IC_INTR_ACTIVITY == 0 || status == 0xFFFF_FFFF {
        return;
    }

    status = read_clear_interrupt_bits(bus);

    if status & DW_IC_INTR_TX_ABRT != 0 {
        bus.set_command_error(bus.command_error() | DW_IC_ERR_TX_ABRT);
        bus.set_status(STATUS_IDLE);
        bus.set_receive_outstanding(0);

        bus.wr(0, DW_IC_INTR_MASK);
        // goto wakeup
    } else {
        if status & DW_IC_INTR_STOP_DET != 0 {
            bus.set_status(bus.status() | STATUS_STOP_SEEN);
            if bus.message_write_index() != bus.message_number() {
                bus.set_message_error(-1);
            }
        }

        if status & DW_IC_INTR_RX_FULL != 0 || (status & DW_IC_INTR_STOP_DET != 0 && bus.receive_outstanding() != 0) {
            read_from_bus(bus);
        }

        if bus.message_error() != 0 {
            bus.wr(0, DW_IC_INTR_MASK);
        } else if bus.status() & STATUS_STOP_SEEN != 0 {
            // A final byte can become visible after STOP. Deliver even a short
            // tail and remember STOP while waiting for the next RX interrupt.
            if bus.receive_outstanding() != 0 {
                bus.wr(0, DW_IC_RX_TL);
            }
        } else if status & DW_IC_INTR_TX_EMPTY != 0 {
            transfer_message_to_bus(bus);
        }
    }

    // wakeup:
    if bus.command_error() != 0
        || bus.message_error() != 0
        || (bus.status() & STATUS_STOP_SEEN != 0 && bus.receive_outstanding() == 0)
    {
        bus.set_status(bus.status() & !STATUS_STOP_SEEN);
        // Mark completion before waking up: prepare_transfer() checks the flag, so a wakeup that
        // arrives before it went to sleep is no longer lost
        bus.set_command_complete(1);
        bus.wake();
    } else if bus.access_intr_mask_workaround() != 0 {
        // Workaround to trigger pending interrupt
        let mask = bus.rd(DW_IC_INTR_MASK);
        bus.wr(0, DW_IC_INTR_MASK);
        bus.wr(mask, DW_IC_INTR_MASK);
    }
}

fn request_transfer(bus: BusRef) {
    if bus.access_intr_mask_workaround() != 0 {
        // Linux code works with black magic, on macOS with AMD I2C turning off the adapter
        // and rewriting the bus settings is required
        let _ = init_bus(bus);
    } else {
        let _ = toggle_bus_state(bus, false);
    }

    // if the slave address is ten bit address, enable 10BITADDR
    let orig = bus.rd(DW_IC_CON);
    let mut i2c_configuration = orig;
    let mut i2c_target: u32 = 0;
    let msg = bus.message(bus.message_write_index());
    if msg.flags() & I2C_M_TEN != 0 {
        i2c_configuration |= DW_IC_CON_10BITADDR_MASTER;
        // If I2C_DYNAMIC_TAR_UPDATE is set, the 10-bit addressing mode has to be enabled via bit 12 of
        // IC_TAR register. We set it always as I2C_DYNAMIC_TAR_UPDATE can't be detected from registers.
        i2c_target = DW_IC_TAR_10BITADDR_MASTER;
    } else {
        i2c_configuration &= !DW_IC_CON_10BITADDR_MASTER;
    }

    if i2c_configuration != orig {
        bus.wr(i2c_configuration, DW_IC_CON);
    }

    // Set the slave (target) address and enable 10-bit addressing mode if applicable.
    bus.wr(msg.address() as u32 | i2c_target, DW_IC_TAR);

    toggle_interrupts(bus, false);
    // A previous read may have raised the threshold for its final batch.
    bus.wr(0, DW_IC_RX_TL);

    let _ = toggle_bus_state(bus, true);

    // Dummy read to avoid the register getting stuck on Bay Trail
    let _ = bus.rd(DW_IC_ENABLE_STATUS);

    toggle_interrupts(bus, true);
}

fn log_abort(bus: BusRef) {
    bus.log(c"I2C Transaction error details", 0);
    let source = bus.abort_source();
    let reasons: [(u32, &CStr); 11] = [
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
            bus.log(text, 0);
        }
    }
    bus.log(c"I2C Transaction error: 0x%08x - aborting", source);
}

/// The message list lives on the caller's stack. Once the bus is disabled nothing may walk it any more: an interrupt
/// that arrives late (shared line, a stuck status bit) would otherwise read and write through a dangling pointer,
/// and with write index != message count it would keep TX_EMPTY enabled and storm.
fn forget_messages(bus: BusRef) {
    bus.clear_message_pointers();
    bus.set_message_number(0);
    bus.set_message_write_index(0);
    bus.set_message_read_index(0);
    bus.set_transaction_buffer_length(0);
    bus.set_receive_buffer_length(0);
}

/// True if the master is still ACTIVE about 20 ms after the transfer ended (Linux i2c_dw_is_controller_active)
fn master_still_active(bus: BusRef) -> bool {
    if bus.rd(DW_IC_STATUS) & DW_IC_STATUS_MASTER_ACTIVITY == 0 {
        return false;
    }
    for _ in 0..18 {
        bus.msleep(1);
        if bus.rd(DW_IC_STATUS) & DW_IC_STATUS_MASTER_ACTIVITY == 0 {
            return false;
        }
    }
    true
}

fn prepare_transfer(bus: BusRef, list: MessageList) -> u32 {
    let mut timed_out = false;

    if bus.awake() == 0 || wait_bus_not_busy(bus) != DWI2C_SUCCESS {
        return DWI2C_BUSY;
    }

    bus.set_messages(list);
    bus.set_message_number(list.number());
    bus.set_command_error(0);
    bus.set_message_write_index(0);
    bus.set_message_read_index(0);
    bus.set_message_error(0);
    bus.set_status(STATUS_IDLE);
    bus.set_abort_source(0);
    bus.set_receive_outstanding(0);
    bus.set_command_complete(0);

    request_transfer(bus);

    // Wait up to 1 s for the transfer to complete (10 ms are needed e.g. when reading the HID descriptor for
    // the first time). The interrupt handler can complete the transfer before this thread reaches the sleep:
    // check the completion flag and sleep in short slices, so a lost wakeup costs at most one slice. The sleep
    // is uninterruptible: an interrupted sleep used to be treated like a completed transfer.
    let deadline = bus.now_ns().wrapping_add(1_000_000_000);
    while bus.command_complete() == 0 {
        let now = bus.now_ns();
        if now >= deadline {
            timed_out = true;
            break;
        }
        let mut slice = DWI2C_WAIT_SLICE_NS;
        if now.wrapping_add(slice) > deadline {
            slice = deadline - now;
        }
        bus.sleep_slice(slice);
    }

    // Mask the controller's interrupts before the bus is disabled and the message list is forgotten, so that
    // no new interrupt is raised while the caller's buffers are about to go out of scope. (An interrupt handler
    // that is already running on another CPU is not waited for here.)
    toggle_interrupts(bus, false);

    if timed_out {
        bus.log(c"Timeout waiting for bus to accept transfer request", 0);
        let _ = init_bus(bus);
        forget_messages(bus);
        return DWI2C_TIMEOUT;
    }

    // Linux i2c-designware: STOP_DET can arrive while the master is still ACTIVE (about 1 in 500 transfers).
    // Disabling the controller then can leave MASTER_ON_HOLD holding SCL low, so re-initialise it instead.
    // Otherwise we must disable the adapter before returning and signalling the end of the current transfer,
    // or the hardware might keep generating interrupts and race with the following transfer.
    if master_still_active(bus) {
        bus.log(c"Controller active after transfer, recovering", 0);
        let _ = init_bus(bus);
    } else {
        let _ = toggle_bus_state(bus, false);
    }
    forget_messages(bus);

    if bus.message_error() != 0 {
        return DWI2C_ERROR;
    }

    if bus.command_error() == 0 {
        return DWI2C_SUCCESS;
    }

    if bus.command_error() == DW_IC_ERR_TX_ABRT {
        log_abort(bus);
        // Lost arbitration is the one abort worth retrying (Linux returns -EAGAIN for it); transfer()
        // repeats the whole transfer on DWI2C_NOT_READY.
        return if bus.abort_source() & DW_IC_TX_ARB_LOST != 0 { DWI2C_NOT_READY } else { DWI2C_ERROR };
    }

    DWI2C_NOT_READY
}

fn transfer(bus: BusRef, messages: &[dwi2c_message], list: MessageList) -> u32 {
    // IC_TAR is programmed once for the whole transfer. Reject unsupported
    // message lists before issuing a partial transaction on the bus.
    for m in messages {
        if m.length == 0 || m.address != messages[0].address {
            return DWI2C_ERROR;
        }
        if m.buffer.is_null() {
            return DWI2C_BAD_ARGUMENT;
        }
    }

    let mut ret = DWI2C_SUCCESS;
    for _ in 0..=5 {
        ret = prepare_transfer(bus, list);
        if ret != DWI2C_NOT_READY {
            break;
        }
    }
    ret
}
