// The transfer engine of VoodooI2CControllerDriver.cpp as it was before it moved to DWI2CCore.c (commit
// bcba6cb), copied verbatim and only wrapped in a class with a fake IOKit environment around it. The
// differential tests run it and the Rust core on identical simulated controllers and require the same register
// access sequence, the same results and the same data.
//
// The method bodies are the old source line for line; only the class around them and the fake IOKit calls
// they use are written for the tests.

#ifndef DW_REFERENCE_HPP
#define DW_REFERENCE_HPP

#include <stdarg.h>
#include <stdint.h>
#include <string.h>

#include "FakeDW.h"

typedef uint8_t UInt8;
typedef uint16_t UInt16;
typedef uint32_t UInt32;
typedef uint64_t UInt64;
typedef int32_t SInt32;
typedef int64_t SInt64;
typedef unsigned int UInt;
typedef uint64_t AbsoluteTime;
typedef int IOReturn;
typedef void IOService;
enum { kIOReturnSuccess = 0, kIOReturnError = 1, kIOReturnBadArgument = 2, kIOReturnBusy = 3,
       kIOReturnTimeout = 4, kIOReturnNotReady = 5, kIOReturnNoMemory = 6, kIOReturnNotFound = 7 };
enum { THREAD_UNINT = 0, THREAD_AWAKENED = 1, THREAD_TIMED_OUT = 2 };
enum { kMillisecondScale = 1000000 };
enum VoodooI2CState { kVoodooI2CStateOff = 0, kVoodooI2CStateOn = 1 };

static fdw* g_ref_env;   // the simulated controller the reference currently runs on

static void IODelay(unsigned us) { fdw_udelay(g_ref_env, us); }
static void IOSleep(unsigned ms) { fdw_msleep(g_ref_env, ms); }
static void clock_get_uptime(AbsoluteTime* t) { *t = g_ref_env->now; }
static void clock_interval_to_deadline(uint64_t interval, uint64_t scale, AbsoluteTime* deadline) {
    *deadline = g_ref_env->now + interval * scale;
}
static void nanoseconds_to_absolutetime(uint64_t ns, AbsoluteTime* t) { *t = ns; }
static void clock_absolutetime_interval_to_deadline(AbsoluteTime interval, AbsoluteTime* deadline) {
    *deadline = g_ref_env->now + interval;
}

static void fdw_iolog(const char* format, ...) {
    char text[200];
    va_list ap;
    va_start(ap, format);
    vsnprintf(text, sizeof(text), format, ap);
    va_end(ap);
    size_t n = strlen(text);
    if (n && text[n - 1] == '\n')
        text[n - 1] = 0;
    fdw_log(g_ref_env, text);
}
#define IOLog fdw_iolog

#include "VoodooI2CControllerConstants.hpp"

typedef struct {
    UInt16 address;
    UInt8* buffer;
    UInt16 flags;
    UInt16 length;
} VoodooI2CControllerBusMessage;

typedef struct {
    UInt32 ss_hcnt;
    UInt32 fs_hcnt;
    UInt32 ss_lcnt;
    UInt32 fs_lcnt;
    UInt32 sda_hold;
} VoodooI2CControllerBusConfig;

typedef struct {
    UInt32 abort_source;
    VoodooI2CControllerBusConfig acpi_config;
    bool awake;
    UInt32 bus_config;
    int command_error;
    bool command_complete = false;
    UInt32 functionality;
    VoodooI2CControllerBusMessage* messages;
    int message_error;
    int message_number;
    int message_read_index;
    int message_write_index;
    const char* name;
    UInt32 receive_buffer_length;
    UInt8* receive_buffer;
    UInt receive_fifo_depth;
    int receive_outstanding;
    UInt status;
    UInt32 transaction_buffer_length;
    UInt8* transaction_buffer;
    UInt32 transaction_fifo_depth;
    bool access_intr_mask_workaround;
} VoodooI2CControllerBusDevice;

struct RefGate {
    IOReturn commandSleep(void* event, AbsoluteTime deadline, int) {
        (void) event;
        AbsoluteTime now = g_ref_env->now;
        fdw_pump(g_ref_env, deadline > now ? deadline - now : 0);
        return THREAD_AWAKENED;
    }
    void commandWakeup(void* event) { (void) event; fdw_wake(g_ref_env); }
};

struct RefNub {
    UInt32 readRegister(UInt32 reg) { return fdw_read(g_ref_env, reg); }
    void writeRegister(UInt32 value, UInt32 reg) { fdw_write(g_ref_env, value, reg); }
    IOReturn disableInterrupt(int) { return kIOReturnSuccess; }
    IOReturn enableInterrupt(int) { return kIOReturnSuccess; }
    IOReturn getACPIParams(const char* method, UInt32* hcnt, UInt32* lcnt, UInt32* sda_hold) {
        return fdw_acpi(g_ref_env, method, hcnt, lcnt, sda_hold) ? kIOReturnSuccess : kIOReturnNotFound;
    }
};

#define readRegister(X) nub->readRegister(X)
#define writeRegister(X, Y) nub->writeRegister(X, Y)

class RefDriver {
 public:
    VoodooI2CControllerBusDevice bus_device;
    RefNub nub_object;
    RefNub* nub = &nub_object;
    RefGate gate_object;
    RefGate* command_gate = &gate_object;

    const char* getName() { return "ctl"; }
    void* getProperty(const char*) { return nullptr; }

    UInt32 getNumProperty(const char* key);
    bool getBoolProperty(const char* key);
    IOReturn getBusConfig();
    void handleAbortI2C();
    void handleInterrupt();
    IOReturn initialiseBus();
    IOReturn prepareTransferI2C(VoodooI2CControllerBusMessage* messages, int* number);
    UInt32 readClearInterruptBits();
    void readFromBus();
    void requestTransferI2C();
    IOReturn toggleBusState(VoodooI2CState enabled);
    void toggleInterrupts(VoodooI2CState enabled);
    IOReturn transferI2CGated(VoodooI2CControllerBusMessage* messages, int* number);
    void transferMessageToBus();
    IOReturn waitBusNotBusyI2C();
    bool masterStillActive();
};

constexpr uint64_t KILO = 1000;
constexpr uint64_t MICRO = 1000000;

#define do_div(n, base)                                                        \
  ({                                                                           \
    uint32_t __base = (base);                                                  \
    uint32_t __rem;                                                            \
    __rem = (static_cast<uint64_t>(n)) % __base;                               \
    (n) = (static_cast<uint64_t>(n)) / __base;                                 \
    __rem;                                                                     \
  })

/*
 * Same as above but for u64 dividends. divisor must be a 32-bit
 * number.
 */
#define DIV_ROUND_CLOSEST_ULL(x, divisor)                                      \
  ({                                                                           \
    __decltype(divisor) __d = divisor;                                         \
    unsigned long long _tmp = (x) + (__d) / 2;                                 \
    do_div(_tmp, __d);                                                         \
    _tmp;                                                                      \
  })

static inline SInt64 div_s64_rem(SInt64 dividend, SInt32 divisor,
                                 SInt32 *remainder) {
    *remainder = dividend % divisor;
    return dividend / divisor;
}

static inline SInt64 div_s64(SInt64 dividend, SInt32 divisor) {
    SInt32 remainder;
    return div_s64_rem(dividend, divisor, &remainder);
}

#define DIV_S64_ROUND_CLOSEST(dividend, divisor)                               \
  ({                                                                           \
    SInt64 __x = (dividend);                                                   \
    SInt32 __d = (divisor);                                                    \
    ((__x > 0) == (__d > 0)) ? div_s64((__x + (__d / 2)), __d)                 \
                             : div_s64((__x - (__d / 2)), __d);                \
  })

/* Calculate hold time register
 * Formulas from /drivers/i2c/busses/i2c-designware-common.c
 * @tHigh Hold time in nanoseconds
 * @tFall Fall time in nanoseconds
 *
 * @return Hold time to write to I2C Controller
 */
static UInt32 vi2c_scl_hcnt(UInt32 clk, UInt32 tHigh, UInt32 tFall) {
    return (UInt32) DIV_ROUND_CLOSEST_ULL((UInt64)clk * (tHigh + tFall), MICRO) - 3;
}

/* Calculate hold time register
 * Formulas from /drivers/i2c/busses/i2c-designware-common.c
 * @tHigh Hold time in nanoseconds
 * @tFall Fall time in nanoseconds
 *
 * @return Hold time to write to I2C Controller
 */
static UInt32 vi2c_scl_lcnt(UInt32 clk, UInt32 tLow, UInt32 tFall) {
    return (UInt32) DIV_ROUND_CLOSEST_ULL((UInt64)clk * (tLow + tFall), MICRO) - 1;
}

// The registry lookups of the old getNumProperty()/getBoolProperty(), served from the fake's properties
UInt32 RefDriver::getNumProperty(const char* key) {
    const dwi2c_props& p = g_ref_env->props;
    if (!strcmp(key, kI2CPropClkKey)) return p.clk_rate_hz;
    if (!strcmp(key, kI2CPropSdaHoldKey)) return p.sda_hold;
    if (!strcmp(key, kI2CPropSdaHoldNsKey)) return p.sda_hold_ns;
    if (!strcmp(key, kI2CPropSdaFallNsKey)) return p.sda_fall_ns;
    if (!strcmp(key, kI2CPropSclFallNsKey)) return p.scl_fall_ns;
    if (!strcmp(key, kI2CPropSsHCntKey)) return p.ss_hcnt;
    if (!strcmp(key, kI2CPropSsLCntKey)) return p.ss_lcnt;
    if (!strcmp(key, kI2CPropFsHCntKey)) return p.fs_hcnt;
    if (!strcmp(key, kI2CPropFsLCntKey)) return p.fs_lcnt;
    return 0;
}

bool RefDriver::getBoolProperty(const char* key) {
    return !strcmp(key, kI2CPropMaskQuirkKey) && g_ref_env->props.mask_quirk;
}

IOReturn RefDriver::getBusConfig() {
    UInt32 sdaFallNs, sclFallNs;

    auto param = readRegister(DW_IC_COMP_PARAM_1);
    auto tx_fifo_depth = ((param >> 16) & 0xff) + 1;
    auto rx_fifo_depth = ((param >> 8)  & 0xff) + 1;
    bus_device.transaction_fifo_depth = tx_fifo_depth;
    bus_device.receive_fifo_depth = rx_fifo_depth;

    memset(&bus_device.acpi_config, 0, sizeof(bus_device.acpi_config));

    UInt32 clkKHz = getNumProperty(kI2CPropClkKey) / 1000;
    if (!clkKHz) {
        IOLog("%s::%s Failed to find clock (I2CClkRate)!\n", getName(), bus_device.name);
        return kIOReturnError;
    }

    // Grab controller defaults
    bus_device.acpi_config.sda_hold = getNumProperty(kI2CPropSdaHoldKey);
    bus_device.acpi_config.ss_hcnt = getNumProperty(kI2CPropSsHCntKey);
    bus_device.acpi_config.ss_lcnt = getNumProperty(kI2CPropSsLCntKey);
    bus_device.acpi_config.fs_hcnt = getNumProperty(kI2CPropFsHCntKey);
    bus_device.acpi_config.fs_lcnt = getNumProperty(kI2CPropFsLCntKey);
    bus_device.access_intr_mask_workaround = getBoolProperty(kI2CPropMaskQuirkKey);

    sdaFallNs = getNumProperty(kI2CPropSdaFallNsKey) ?: 300;  // 0.3us default
    sclFallNs = getNumProperty(kI2CPropSclFallNsKey) ?: 300;  // 0.3us default

    if (!bus_device.acpi_config.sda_hold) {
        UInt32 sdaHoldNs = getNumProperty(kI2CPropSdaHoldNsKey);
        bus_device.acpi_config.sda_hold = (UInt32) DIV_ROUND_CLOSEST_ULL((UInt64) clkKHz * sdaHoldNs, MICRO);
    }

    // Grab higher priority ACPI configuration
    (void) nub->getACPIParams((const char*)"SSCN",
                              &bus_device.acpi_config.ss_hcnt,
                              &bus_device.acpi_config.ss_lcnt,
                              NULL);

    (void) nub->getACPIParams((const char*)"FMCN",
                              &bus_device.acpi_config.fs_hcnt,
                              &bus_device.acpi_config.fs_lcnt,
                              &bus_device.acpi_config.sda_hold);

    // Derive any values not filled in by defaults/acpi
    if (!bus_device.acpi_config.ss_hcnt || !bus_device.acpi_config.ss_lcnt) {
        bus_device.acpi_config.ss_hcnt = vi2c_scl_hcnt(clkKHz, 4000, sdaFallNs);  // tHigh = 4us
        bus_device.acpi_config.ss_lcnt = vi2c_scl_lcnt(clkKHz, 4700, sclFallNs);  // tLow = 4.7us
    }

    if (!bus_device.acpi_config.fs_hcnt || !bus_device.acpi_config.fs_lcnt) {
        bus_device.acpi_config.fs_hcnt = vi2c_scl_hcnt(clkKHz, 600, sdaFallNs);   // tHigh = 0.6us
        bus_device.acpi_config.fs_lcnt = vi2c_scl_lcnt(clkKHz, 1300, sclFallNs);  // tLow = 1.3us
    }

    if (readRegister(DW_IC_COMP_VERSION) >= DW_IC_SDA_HOLD_MIN_VERS) {
        if (!bus_device.acpi_config.sda_hold) {
            bus_device.acpi_config.sda_hold = readRegister(DW_IC_SDA_HOLD);
        }

        /*
        * Workaround for avoiding TX arbitration lost in case I2C
        * slave pulls SDA down "too quickly" after falling edge of
        * SCL by enabling non-zero SDA RX hold. Specification says it
        * extends incoming SDA low to high transition while SCL is
        * high but it appears to help also above issue.
        */
        if (!(bus_device.acpi_config.sda_hold & DW_IC_SDA_HOLD_RX_MASK)) {
            bus_device.acpi_config.sda_hold |= 1 << DW_IC_SDA_HOLD_RX_SHIFT;
        }
    } else {
        IOLog("%s::%s Warning: hardware too old to adjust SDA hold time\n", getName(), bus_device.name);
    }

    return kIOReturnSuccess;
}

void RefDriver::handleAbortI2C() {
    IOLog("%s::%s I2C Transaction error details\n", getName(), bus_device.name);

    if (bus_device.abort_source & DW_IC_TX_ABRT_7B_ADDR_NOACK)
        IOLog("%s::%s slave address not acknowledged (7bit mode)\n", getName(), bus_device.name);
    if (bus_device.abort_source & DW_IC_TX_ABRT_10ADDR1_NOACK)
        IOLog("%s::%s first address byte not acknowledged (10bit mode)\n", getName(), bus_device.name);
    if (bus_device.abort_source & DW_IC_TX_ABRT_10ADDR2_NOACK)
        IOLog("%s::%s second address byte not acknowledged (10bit mode)\n", getName(), bus_device.name);
    if (bus_device.abort_source & DW_IC_TX_ABRT_TXDATA_NOACK)
        IOLog("%s::%s data not acknowledged\n", getName(), bus_device.name);
    if (bus_device.abort_source & DW_IC_TX_ABRT_GCALL_NOACK)
        IOLog("%s::%s no acknowledgement for a general call\n", getName(), bus_device.name);
    if (bus_device.abort_source & DW_IC_TX_ABRT_GCALL_READ)
        IOLog("%s::%s read after general call\n", getName(), bus_device.name);
    if (bus_device.abort_source & DW_IC_TX_ABRT_SBYTE_ACKDET)
        IOLog("%s::%s start byte acknowledged\n", getName(), bus_device.name);
    if (bus_device.abort_source & DW_IC_TX_ABRT_SBYTE_NORSTRT)
        IOLog("%s::%s trying to send start byte when restart is disabled\n", getName(), bus_device.name);
    if (bus_device.abort_source & DW_IC_TX_ABRT_10B_RD_NORSTRT)
        IOLog("%s::%s trying to read when restart is disabled (10bit mode)\n", getName(), bus_device.name);
    if (bus_device.abort_source & DW_IC_TX_ABRT_MASTER_DIS)
        IOLog("%s::%s trying to use disabled adapter\n", getName(), bus_device.name);
    if (bus_device.abort_source & DW_IC_TX_ARB_LOST)
        IOLog("%s::%s lost arbitration\n", getName(), bus_device.name);

    IOLog("%s::%s I2C Transaction error: 0x%08x - aborting\n", getName(), bus_device.name, bus_device.abort_source);
}

void RefDriver::handleInterrupt() {
    /* Direct interrupt context. Do NOT block the thread by memory allocation, IOLog, IOLockLock, command_gate->runAction, ... */
    nub->disableInterrupt(0);

    UInt32 status, enabled;

    if (!bus_device.awake) {
        goto exit;
    }

    enabled = readRegister(DW_IC_ENABLE);
    status = readRegister(DW_IC_RAW_INTR_STAT);

    if (!enabled || !(status &~DW_IC_INTR_ACTIVITY) || status == 0xFFFFFFFF)
        goto exit;

    status = readClearInterruptBits();

    if (status & DW_IC_INTR_TX_ABRT) {
        bus_device.command_error |= DW_IC_ERR_TX_ABRT;
        bus_device.status = STATUS_IDLE;
        bus_device.receive_outstanding = 0;

        writeRegister(0, DW_IC_INTR_MASK);
        goto wakeup;
    }

    if (status & DW_IC_INTR_STOP_DET) {
        bus_device.status |= STATUS_STOP_SEEN;
        if (bus_device.message_write_index != bus_device.message_number)
            bus_device.message_error = -1;
    }

    if ((status & DW_IC_INTR_RX_FULL) ||
        ((status & DW_IC_INTR_STOP_DET) && bus_device.receive_outstanding))
        readFromBus();

    if (bus_device.message_error) {
        writeRegister(0, DW_IC_INTR_MASK);
    } else if (bus_device.status & STATUS_STOP_SEEN) {
        // A final byte can become visible after STOP. Deliver even a short
        // tail and remember STOP while waiting for the next RX interrupt.
        if (bus_device.receive_outstanding)
            writeRegister(0, DW_IC_RX_TL);
    } else if (status & DW_IC_INTR_TX_EMPTY) {
        transferMessageToBus();
    }

wakeup:
    if (bus_device.command_error || bus_device.message_error ||
        ((bus_device.status & STATUS_STOP_SEEN) && !bus_device.receive_outstanding)) {
        bus_device.status &= ~STATUS_STOP_SEEN;
        // Mark completion before waking up: prepareTransferI2C() checks the flag, so a wakeup that
        // arrives before it went to sleep is no longer lost
        __atomic_store_n(&bus_device.command_complete, true, __ATOMIC_RELEASE);
        command_gate->commandWakeup(&bus_device.command_complete);
    } else if (bus_device.access_intr_mask_workaround) {
        /* Workaround to trigger pending interrupt */
        status = readRegister(DW_IC_INTR_MASK);
        writeRegister(0, DW_IC_INTR_MASK);
        writeRegister(status, DW_IC_INTR_MASK);
    }

exit:
    nub->enableInterrupt(0);
}

IOReturn RefDriver::initialiseBus() {
    if (toggleBusState(kVoodooI2CStateOff) != kIOReturnSuccess)
        return kIOReturnError;

    writeRegister(bus_device.acpi_config.ss_hcnt, DW_IC_SS_SCL_HCNT);
    writeRegister(bus_device.acpi_config.ss_lcnt, DW_IC_SS_SCL_LCNT);
    writeRegister(bus_device.acpi_config.fs_hcnt, DW_IC_FS_SCL_HCNT);
    writeRegister(bus_device.acpi_config.fs_lcnt, DW_IC_FS_SCL_LCNT);
    if (bus_device.acpi_config.sda_hold) {
        writeRegister(bus_device.acpi_config.sda_hold, DW_IC_SDA_HOLD);
    }
    writeRegister(bus_device.transaction_fifo_depth / 2, DW_IC_TX_TL);
    writeRegister(0, DW_IC_RX_TL);
    writeRegister(bus_device.bus_config, DW_IC_CON);

    return kIOReturnSuccess;
}

IOReturn RefDriver::prepareTransferI2C(VoodooI2CControllerBusMessage* messages, int* number) {
    AbsoluteTime abstime, deadline;
    IOReturn sleep;

    if (!bus_device.awake || waitBusNotBusyI2C() != kIOReturnSuccess) {
        return kIOReturnBusy;
    }

    bus_device.messages = messages;
    bus_device.message_number = *number;
    bus_device.command_error = 0;
    bus_device.message_write_index = 0;
    bus_device.message_read_index = 0;
    bus_device.message_error = 0;
    bus_device.status = STATUS_IDLE;
    bus_device.abort_source = 0;
    bus_device.receive_outstanding = 0;
    __atomic_store_n(&bus_device.command_complete, false, __ATOMIC_RELEASE);

    requestTransferI2C();

    /*
     * Wait up to 1 s for the transfer to complete (10 ms are needed e.g. when reading the HID
     * descriptor for the first time).
     *
     * The interrupt handler can complete the transfer before this thread reaches commandSleep(). Its
     * wakeup was then lost and every such transfer waited the full second and failed, i.e. a touchpad
     * stall. Check the completion flag and sleep in 10 ms slices, so a lost wakeup costs at most 10 ms.
     * THREAD_UNINT: an interrupted sleep used to be treated like a completed transfer.
     */
    nanoseconds_to_absolutetime(1000000000, &abstime);
    clock_absolutetime_interval_to_deadline(abstime, &deadline);
    sleep = THREAD_AWAKENED;
    while (!__atomic_load_n(&bus_device.command_complete, __ATOMIC_ACQUIRE)) {
        AbsoluteTime now, slice, sliceDeadline;
        clock_get_uptime(&now);
        if (now >= deadline) {
            sleep = THREAD_TIMED_OUT;
            break;
        }
        nanoseconds_to_absolutetime(2000000, &slice);   // DEVIATION from bcba6cb: 10 ms -> DWI2C_WAIT_SLICE_NS
        sliceDeadline = now + slice;
        if (sliceDeadline > deadline)
            sliceDeadline = deadline;
        command_gate->commandSleep(&bus_device.command_complete, sliceDeadline, THREAD_UNINT);
    }

    // DEVIATION from bcba6cb: mask the controller interrupts before the bus is disabled (see dwi2c_prepare_transfer)
    toggleInterrupts(kVoodooI2CStateOff);

    if (sleep == THREAD_TIMED_OUT) {
        IOLog("%s::%s Timeout waiting for bus to accept transfer request\n", getName(), bus_device.name);
        initialiseBus();
        // DEVIATION from bcba6cb: forget the caller's message list (see dwi2c_forget_messages)
        bus_device.messages = nullptr; bus_device.message_number = 0; bus_device.message_write_index = 0; bus_device.message_read_index = 0;
    bus_device.transaction_buffer = nullptr; bus_device.transaction_buffer_length = 0; bus_device.receive_buffer = nullptr; bus_device.receive_buffer_length = 0;
        return kIOReturnTimeout;
    }

    /*
     * We must disable the adapter before returning and signalling the end
     * of the current transfer. Otherwise the hardware might continue
     * generating interrupts which in turn causes a race condition with
     * the following transfer.  Needs some more investigation if the
     * additional interrupts are a hardware bug or this driver doesn't
     * handle them correctly yet.
     */
    // DEVIATION from bcba6cb: Linux i2c_dw_is_controller_active() before the disable (see dwi2c_prepare_transfer)
    if (masterStillActive()) {
        IOLog("%s::%s Controller active after transfer, recovering\n", getName(), bus_device.name);
        initialiseBus();
    } else {
        toggleBusState(kVoodooI2CStateOff);
    }
    // DEVIATION from bcba6cb: forget the caller's message list (see dwi2c_forget_messages)
    bus_device.messages = nullptr; bus_device.message_number = 0; bus_device.message_write_index = 0; bus_device.message_read_index = 0;
    bus_device.transaction_buffer = nullptr; bus_device.transaction_buffer_length = 0; bus_device.receive_buffer = nullptr; bus_device.receive_buffer_length = 0;

    if (bus_device.message_error)
        return kIOReturnError;

    if (!bus_device.command_error)
        return kIOReturnSuccess;

    if (bus_device.command_error == DW_IC_ERR_TX_ABRT) {
        handleAbortI2C();
        // DEVIATION from bcba6cb: lost arbitration is retried (kIOReturnNotReady)
        return (bus_device.abort_source & DW_IC_TX_ARB_LOST) ? kIOReturnNotReady : kIOReturnError;
    }

    return kIOReturnNotReady;
}

UInt32 RefDriver::readClearInterruptBits() {
    UInt32 stat;
    stat = readRegister(DW_IC_INTR_STAT);

    if (stat & DW_IC_INTR_RX_UNDER)
        readRegister(DW_IC_CLR_RX_UNDER);
    if (stat & DW_IC_INTR_RX_OVER)
        readRegister(DW_IC_CLR_RX_OVER);
    if (stat & DW_IC_INTR_TX_OVER)
        readRegister(DW_IC_CLR_TX_OVER);
    if (stat & DW_IC_INTR_RD_REQ)
        readRegister(DW_IC_CLR_RD_REQ);
    if (stat & DW_IC_INTR_TX_ABRT) {
        bus_device.abort_source = readRegister(DW_IC_TX_ABRT_SOURCE);
        readRegister(DW_IC_CLR_TX_ABRT);
    }
    if (stat & DW_IC_INTR_RX_DONE)
        readRegister(DW_IC_CLR_RX_DONE);
    if (stat & DW_IC_INTR_ACTIVITY)
        readRegister(DW_IC_CLR_ACTIVITY);
    if (stat & DW_IC_INTR_STOP_DET)
        readRegister(DW_IC_CLR_STOP_DET);
    if (stat & DW_IC_INTR_START_DET)
        readRegister(DW_IC_CLR_START_DET);
    if (stat & DW_IC_INTR_GEN_CALL)
        readRegister(DW_IC_CLR_GEN_CALL);

    return stat;
}

void RefDriver::readFromBus() {
    VoodooI2CControllerBusMessage *messages = bus_device.messages;
    int receive_valid;

    receive_valid = readRegister(DW_IC_RXFLR);
    if (receive_valid < 0 || receive_valid > bus_device.receive_outstanding) {
        bus_device.message_error = -1;
        return;
    }

    for (; bus_device.message_read_index < bus_device.message_number; bus_device.message_read_index++) {
        UInt32 length;
        UInt8 *buffer;

        /** if current message is not a read, skip */
        if (!(messages[bus_device.message_read_index].flags & I2C_M_RD))
            continue;

        /** if a read is not in progress then take the length and the current message in the loop
            else just set the length and buffer to the previous length and buffer */
        if (!(bus_device.status & STATUS_READ_IN_PROGRESS)) {
            length = messages[bus_device.message_read_index].length;
            buffer = messages[bus_device.message_read_index].buffer;
        } else {
            length = bus_device.receive_buffer_length;
            buffer = bus_device.receive_buffer;
        }

        /** collect data from receive buffer */
        for (; length > 0 && receive_valid > 0; length--, receive_valid--) {
            *buffer++ = readRegister(DW_IC_DATA_CMD);
            bus_device.receive_outstanding--;
        }

        /** if there are still more messages to read, set status to read in progress and continue
            else remove read in progress status */
        if (length > 0) {
            bus_device.status |= STATUS_READ_IN_PROGRESS;
            bus_device.receive_buffer_length = length;
            bus_device.receive_buffer = buffer;
            return;
        } else {
            bus_device.status &= ~STATUS_READ_IN_PROGRESS;
        }
    }
}

void RefDriver::requestTransferI2C() {
    VoodooI2CControllerBusMessage *messages = bus_device.messages;
    UInt32 i2c_configuration, i2c_target = 0, orig;

    if (bus_device.access_intr_mask_workaround) {
        // Linux code works with black magic, on macOS with AMD I2C turning off the adapter
        // and rewriting the bus settings is required
        initialiseBus();
    } else {
        toggleBusState(kVoodooI2CStateOff);
    }

    /* if the slave address is ten bit address, enable 10BITADDR */
    orig = i2c_configuration = readRegister(DW_IC_CON);
    if (messages[bus_device.message_write_index].flags & I2C_M_TEN) {
        i2c_configuration |= DW_IC_CON_10BITADDR_MASTER;
        /*
         * If I2C_DYNAMIC_TAR_UPDATE is set, the 10-bit addressing
         * mode has to be enabled via bit 12 of IC_TAR register.
         * We set it always as I2C_DYNAMIC_TAR_UPDATE can't be
         * detected from registers.
         */
        i2c_target = DW_IC_TAR_10BITADDR_MASTER;
    } else {
        i2c_configuration &= ~DW_IC_CON_10BITADDR_MASTER;
    }

    if (i2c_configuration != orig)
        writeRegister(i2c_configuration, DW_IC_CON);

    /*
     * Set the slave (target) address and enable 10-bit addressing mode
     * if applicable.
     */
    writeRegister(messages[bus_device.message_write_index].address | i2c_target, DW_IC_TAR);

    toggleInterrupts(kVoodooI2CStateOff);
    // A previous read may have raised the threshold for its final batch.
    writeRegister(0, DW_IC_RX_TL);

    toggleBusState(kVoodooI2CStateOn);

    /* Dummy read to avoid the register getting stuck on Bay Trail */
    readRegister(DW_IC_ENABLE_STATUS);

    toggleInterrupts(kVoodooI2CStateOn);
}

IOReturn RefDriver::toggleBusState(VoodooI2CState enabled) {
    AbsoluteTime deadline, now;
    clock_interval_to_deadline(250, kMillisecondScale, &deadline);
    unsigned spins = 0;
    do {
        writeRegister(enabled, DW_IC_ENABLE);
        if ((readRegister(DW_IC_ENABLE_STATUS) & 1) == enabled)
            return kIOReturnSuccess;
        if (spins < 4) {
            ++spins;
            IODelay(25);
        } else {
            IOSleep(1);
        }
        clock_get_uptime(&now);
    } while (now < deadline);
    if ((readRegister(DW_IC_ENABLE_STATUS) & 1) == enabled)
        return kIOReturnSuccess;

    IOLog("%s::%s Timed out waiting for bus to change state\n", getName(), bus_device.name);
    return kIOReturnTimeout;
}

void RefDriver::toggleInterrupts(VoodooI2CState enabled) {
    if (!enabled) {
        writeRegister(0, DW_IC_INTR_MASK);
    } else {
        readRegister(DW_IC_CLR_INTR);
        writeRegister(DW_IC_INTR_DEFAULT_MASK, DW_IC_INTR_MASK);
    }
}

IOReturn RefDriver::transferI2CGated(VoodooI2CControllerBusMessage* messages, int* number) {
    if (!messages || *number <= 0)
        return kIOReturnBadArgument;

    // IC_TAR is programmed once for the whole transfer. Reject unsupported
    // message lists before issuing a partial transaction on the bus.
    for (int i = 0; i < *number; ++i) {
        if (!messages[i].length || messages[i].address != messages[0].address)
            return kIOReturnError;
        if (!messages[i].buffer)
            return kIOReturnBadArgument;
    }

    IOReturn ret;
    int tries;

    for (ret = 0, tries = 0; tries <= 5; tries++) {
        ret = prepareTransferI2C(messages, number);
        if (ret != kIOReturnNotReady)
            break;
    }

    return ret;
}

void RefDriver::transferMessageToBus() {
    VoodooI2CControllerBusMessage *messages = bus_device.messages;
    UInt32 interrupt_mask;
    int transaction_limit, receive_limit;
    UInt32 buffer_length = bus_device.transaction_buffer_length;
    UInt8 *buffer = bus_device.transaction_buffer;

    interrupt_mask = DW_IC_INTR_DEFAULT_MASK;

    for (; bus_device.message_write_index < bus_device.message_number; bus_device.message_write_index++) {
        const auto& message = messages[bus_device.message_write_index];
        if (!(bus_device.status & STATUS_WRITE_IN_PROGRESS)) {
            buffer = message.buffer;
            buffer_length = message.length;
        }

        // No command may have fit on the previous interrupt. Attach RESTART
        // to the first command actually queued for each subsequent message.
        bool need_restart = (bus_device.bus_config & DW_IC_CON_RESTART_EN) &&
                            bus_device.message_write_index > 0 && buffer_length == message.length;
        const bool is_read = message.flags & I2C_M_RD;
        transaction_limit = bus_device.transaction_fifo_depth - readRegister(DW_IC_TXFLR);
        receive_limit = bus_device.receive_fifo_depth - readRegister(DW_IC_RXFLR);

        // Outstanding reads include both queued commands and unread RX data.
        // Limit the batch by each constraint independently.
        if (is_read) {
            const int credits = static_cast<int>(bus_device.receive_fifo_depth) - bus_device.receive_outstanding;
            if (receive_limit > credits)
                receive_limit = credits;
        }

        while (buffer_length > 0 && transaction_limit > 0 && receive_limit > 0) {
            UInt32 command = 0;

            /*
             * If IC_EMPTYFIFO_HOLD_MASTER_EN is set we must
             * manually set the stop bit. However, it cannot be
             * detected from the registers so we set it always
             * when writing/reading the last byte.
             */

            if (bus_device.message_write_index == bus_device.message_number - 1 && buffer_length == 1) {
                command |= 0x200;
            }

            if (need_restart) {
                command |= 0x400;
                need_restart = false;
            }
            if (is_read) {
                writeRegister(command | 0x100, DW_IC_DATA_CMD);
                receive_limit--;
                bus_device.receive_outstanding++;
            } else {
                writeRegister(command | *buffer++, DW_IC_DATA_CMD);
            }
            transaction_limit--; buffer_length--;
        }

        bus_device.transaction_buffer = buffer;
        bus_device.transaction_buffer_length = buffer_length;

        if (buffer_length > 0) {
            bus_device.status |= STATUS_WRITE_IN_PROGRESS;
            break;
        } else {
            bus_device.status &= ~STATUS_WRITE_IN_PROGRESS;
        }
    }

    /*
     * If i2c_msg index search is completed, we don't need TX_EMPTY
     * interrupt any more.
     */
    if (bus_device.message_write_index == bus_device.message_number) {
        interrupt_mask &= ~DW_IC_INTR_TX_EMPTY;
        // All commands are queued. RX_FULL can now wait for the rest of the
        // read, including a short tail, without delaying further TX refills.
        if (bus_device.receive_outstanding > 1)
            writeRegister(bus_device.receive_outstanding - 1, DW_IC_RX_TL);
    }

    if (bus_device.message_error) {
        interrupt_mask = 0;
    }

    writeRegister(interrupt_mask, DW_IC_INTR_MASK);
}

// DEVIATION from bcba6cb: Linux i2c_dw_is_controller_active() (see dwi2c_master_still_active)
bool RefDriver::masterStillActive() {
    int polls = 18;
    if (!(readRegister(DW_IC_STATUS) & DW_IC_STATUS_MASTER_ACTIVITY))
        return false;
    while (polls-- > 0) {
        IOSleep(1);
        if (!(readRegister(DW_IC_STATUS) & DW_IC_STATUS_MASTER_ACTIVITY))
            return false;
    }
    return true;
}

IOReturn RefDriver::waitBusNotBusyI2C() {
    int timeout = TIMEOUT * 150, short_polls = 4;

    while (readRegister(DW_IC_STATUS) & DW_IC_STATUS_ACTIVITY) {
        if (timeout <= 0) {
            IOLog("%s::%s Warning: Timeout waiting for bus not to be busy\n", getName(), bus_device.name);
            return kIOReturnBusy;
        }
        timeout--;
        if (short_polls-- > 0)
            IODelay(25);
        else
            IOSleep(1);
    }

    return kIOReturnSuccess;
}

#undef readRegister
#undef writeRegister
#undef IOLog

#endif
