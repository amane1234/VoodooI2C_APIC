//
//  DWI2CCore.h
//  VoodooI2C
//
//  Synopsys DesignWare I2C controller engine, C interface: interrupt handling, FIFO feeding and draining,
//  bus enable handshake, transfer sequencing with its completion wait, and bus timing derivation. It
//  contains the logic that used to be in VoodooI2CControllerDriver.cpp and nothing from IOKit: register
//  access, delays, time, sleeping and logging come in through struct dwi2c_ops. The implementation is
//  VoodooI2CCoreRust/src/dw.rs; the host tests under Tests/ drive it against a simulated controller and compare it
//  with the original C++ implementation.
//
//  Locking and context rules are those of the C++ driver: dwi2c_handle_interrupt() runs in direct interrupt
//  context (it must not block or allocate; the ops it uses are read_reg, write_reg and wake), everything
//  else runs on the command gate thread.
//

#ifndef DWI2C_CORE_H
#define DWI2C_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "VoodooI2CControllerConstants.hpp"

#ifdef __cplusplus
extern "C" {
#endif

/* How long dwi2c_prepare_transfer() sleeps before it re-checks the completion flag. The interrupt handler can run
 * between the check and the sleep, so its wakeup is lost; the transfer then stalls for up to one slice. A
 * transfer takes about a millisecond on the bus, so a 2 ms slice bounds that stall to what the touchpad can
 * still absorb (10 ms dropped whole report cycles), and costs next to nothing when no wakeup is lost. */
#define DWI2C_WAIT_SLICE_NS 2000000ull

typedef enum {
    DWI2C_SUCCESS = 0,
    DWI2C_ERROR,         /* kIOReturnError */
    DWI2C_BAD_ARGUMENT,  /* kIOReturnBadArgument */
    DWI2C_BUSY,          /* kIOReturnBusy */
    DWI2C_TIMEOUT,       /* kIOReturnTimeout */
    DWI2C_NOT_READY      /* kIOReturnNotReady */
} dwi2c_result;

typedef struct {
    uint16_t address;
    uint8_t* buffer;
    uint16_t flags;
    uint16_t length;
} dwi2c_message;

typedef struct {
    uint32_t ss_hcnt;
    uint32_t fs_hcnt;
    uint32_t ss_lcnt;
    uint32_t fs_lcnt;
    uint32_t sda_hold;
} dwi2c_bus_config;

/* Values read from the IORegistry; 0 means "not present", as with the C++ getNumProperty() */
typedef struct {
    uint32_t clk_rate_hz;
    uint32_t sda_hold;
    uint32_t sda_hold_ns;
    uint32_t sda_fall_ns;
    uint32_t scl_fall_ns;
    uint32_t ss_hcnt;
    uint32_t ss_lcnt;
    uint32_t fs_hcnt;
    uint32_t fs_lcnt;
    bool mask_quirk;
    bool standard_mode; /* the bus runs at 100 kHz: the SDA hold time comes from SSCN instead of FMCN */
} dwi2c_props;

struct dwi2c_ops {
    uint32_t (*read_reg)(void* ctx, uint32_t reg);
    void (*write_reg)(void* ctx, uint32_t value, uint32_t reg); /* same argument order as writeRegister() */
    void (*udelay)(void* ctx, uint32_t microseconds);           /* IODelay */
    void (*msleep)(void* ctx, uint32_t milliseconds);           /* IOSleep */
    uint64_t (*now_ns)(void* ctx);                              /* monotonic */
    /* commandWakeup(&command_complete); also called from interrupt context */
    void (*wake)(void* ctx);
    /* commandSleep(&command_complete, now + timeout_ns, THREAD_UNINT). May return early. */
    void (*sleep_slice)(void* ctx, uint64_t timeout_ns);
    /* Evaluates SSCN/FMCN. Returns true if the method exists; then *hcnt and *lcnt (and *sda_hold unless
     * NULL) are set. */
    bool (*acpi_params)(void* ctx, const char* method, uint32_t* hcnt, uint32_t* lcnt, uint32_t* sda_hold);
    /* The message is a literal with at most one %x/%08x conversion, taking arg */
    void (*log)(void* ctx, const char* message, uint32_t arg);
};

typedef struct dwi2c_bus {
    const struct dwi2c_ops* ops;
    void* ctx;

    uint32_t abort_source;
    dwi2c_bus_config acpi_config;
    bool awake;
    uint32_t bus_config;
    int command_error;
    bool command_complete;
    uint32_t functionality;
    dwi2c_message* messages;
    int message_error;
    int message_number;
    int message_read_index;
    int message_write_index;
    const char* name;
    uint32_t receive_buffer_length;
    uint8_t* receive_buffer;
    unsigned int receive_fifo_depth;
    int receive_outstanding;
    unsigned int status;
    uint32_t transaction_buffer_length;
    uint8_t* transaction_buffer;
    uint32_t transaction_fifo_depth;
    bool access_intr_mask_workaround;
} dwi2c_bus;

/* SCL high/low counts for a clock in kHz and a time in ns (Linux i2c-designware-common.c) */
uint32_t dwi2c_scl_hcnt(uint32_t clk_khz, uint32_t t_high_ns, uint32_t t_fall_ns);
uint32_t dwi2c_scl_lcnt(uint32_t clk_khz, uint32_t t_low_ns, uint32_t t_fall_ns);

/* Reads the FIFO depths and derives the bus timing from props, SSCN/FMCN and the controller version.
 * DWI2C_ERROR if there is no clock rate. */
dwi2c_result dwi2c_get_bus_config(dwi2c_bus* bus, const dwi2c_props* props);

/* Writes the timing, thresholds and configuration into the controller */
dwi2c_result dwi2c_init_bus(dwi2c_bus* bus);

/* Enables (true) or disables the controller and waits up to 250 ms for it to follow */
dwi2c_result dwi2c_toggle_bus_state(dwi2c_bus* bus, bool enable);
void dwi2c_toggle_interrupts(dwi2c_bus* bus, bool enable);

/* Interrupt service. The caller masks and unmasks the interrupt line around it. */
void dwi2c_handle_interrupt(dwi2c_bus* bus);

/* The whole transfer: validates the message list, then tries up to 6 times while the engine reports
 * DWI2C_NOT_READY. The caller serialises transfers and runs this on the command gate. */
dwi2c_result dwi2c_transfer(dwi2c_bus* bus, dwi2c_message* messages, int* number);

/* Pieces of the above, exposed for the tests */
uint32_t dwi2c_read_clear_interrupt_bits(dwi2c_bus* bus);
void dwi2c_read_from_bus(dwi2c_bus* bus);
void dwi2c_transfer_message_to_bus(dwi2c_bus* bus);
dwi2c_result dwi2c_wait_bus_not_busy(dwi2c_bus* bus);
void dwi2c_request_transfer(dwi2c_bus* bus);
dwi2c_result dwi2c_prepare_transfer(dwi2c_bus* bus, dwi2c_message* messages, int* number);

#ifdef __cplusplus
}
#endif

#endif /* DWI2C_CORE_H */
