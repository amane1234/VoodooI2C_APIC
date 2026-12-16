//
//  DWI2CCore.c
//  VoodooI2C
//
//  See DWI2CCore.h. Logic moved verbatim from VoodooI2CControllerDriver.cpp; the register access, time and
//  logging go through bus->ops.
//

#include <string.h>

#include "DWI2CCore.h"

#define RD(r)       (bus->ops->read_reg(bus->ctx, (r)))
#define WR(v, r)    (bus->ops->write_reg(bus->ctx, (v), (r)))
#define LOG(m, a)   (bus->ops->log(bus->ctx, (m), (a)))

#define MICRO_DIV 1000000u

static uint64_t div_round_closest_ull(uint64_t x, uint32_t divisor) {
    return (x + divisor / 2) / divisor;
}

uint32_t dwi2c_scl_hcnt(uint32_t clk, uint32_t t_high, uint32_t t_fall) {
    return (uint32_t) div_round_closest_ull((uint64_t) clk * (t_high + t_fall), MICRO_DIV) - 3;
}

uint32_t dwi2c_scl_lcnt(uint32_t clk, uint32_t t_low, uint32_t t_fall) {
    return (uint32_t) div_round_closest_ull((uint64_t) clk * (t_low + t_fall), MICRO_DIV) - 1;
}

dwi2c_result dwi2c_get_bus_config(dwi2c_bus* bus, const dwi2c_props* props) {
    uint32_t sda_fall_ns, scl_fall_ns;

    uint32_t param = RD(DW_IC_COMP_PARAM_1);
    uint32_t tx_fifo_depth = ((param >> 16) & 0xff) + 1;
    uint32_t rx_fifo_depth = ((param >> 8) & 0xff) + 1;
    bus->transaction_fifo_depth = tx_fifo_depth;
    bus->receive_fifo_depth = rx_fifo_depth;

    memset(&bus->acpi_config, 0, sizeof(bus->acpi_config));

    uint32_t clk_khz = props->clk_rate_hz / 1000;
    if (!clk_khz) {
        LOG("Failed to find clock (I2CClkRate)!", 0);
        return DWI2C_ERROR;
    }

    /* Controller defaults */
    bus->acpi_config.sda_hold = props->sda_hold;
    bus->acpi_config.ss_hcnt = props->ss_hcnt;
    bus->acpi_config.ss_lcnt = props->ss_lcnt;
    bus->acpi_config.fs_hcnt = props->fs_hcnt;
    bus->acpi_config.fs_lcnt = props->fs_lcnt;
    bus->access_intr_mask_workaround = props->mask_quirk;

    sda_fall_ns = props->sda_fall_ns ? props->sda_fall_ns : 300;  /* 0.3us default */
    scl_fall_ns = props->scl_fall_ns ? props->scl_fall_ns : 300;  /* 0.3us default */

    if (!bus->acpi_config.sda_hold) {
        bus->acpi_config.sda_hold = (uint32_t) div_round_closest_ull((uint64_t) clk_khz * props->sda_hold_ns, MICRO_DIV);
    }

    /* Higher priority ACPI configuration */
    (void) bus->ops->acpi_params(bus->ctx, "SSCN", &bus->acpi_config.ss_hcnt, &bus->acpi_config.ss_lcnt, NULL);
    (void) bus->ops->acpi_params(bus->ctx, "FMCN", &bus->acpi_config.fs_hcnt, &bus->acpi_config.fs_lcnt,
                                 &bus->acpi_config.sda_hold);

    /* Derive any values not filled in by defaults/acpi */
    if (!bus->acpi_config.ss_hcnt || !bus->acpi_config.ss_lcnt) {
        bus->acpi_config.ss_hcnt = dwi2c_scl_hcnt(clk_khz, 4000, sda_fall_ns);  /* tHigh = 4us */
        bus->acpi_config.ss_lcnt = dwi2c_scl_lcnt(clk_khz, 4700, scl_fall_ns);  /* tLow = 4.7us */
    }

    if (!bus->acpi_config.fs_hcnt || !bus->acpi_config.fs_lcnt) {
        bus->acpi_config.fs_hcnt = dwi2c_scl_hcnt(clk_khz, 600, sda_fall_ns);   /* tHigh = 0.6us */
        bus->acpi_config.fs_lcnt = dwi2c_scl_lcnt(clk_khz, 1300, scl_fall_ns);  /* tLow = 1.3us */
    }

    if (RD(DW_IC_COMP_VERSION) >= DW_IC_SDA_HOLD_MIN_VERS) {
        if (!bus->acpi_config.sda_hold) {
            bus->acpi_config.sda_hold = RD(DW_IC_SDA_HOLD);
        }

        /*
         * Workaround for avoiding TX arbitration lost in case I2C
         * slave pulls SDA down "too quickly" after falling edge of
         * SCL by enabling non-zero SDA RX hold. Specification says it
         * extends incoming SDA low to high transition while SCL is
         * high but it appears to help also above issue.
         */
        if (!(bus->acpi_config.sda_hold & DW_IC_SDA_HOLD_RX_MASK)) {
            bus->acpi_config.sda_hold |= 1u << DW_IC_SDA_HOLD_RX_SHIFT;
        }
    } else {
        LOG("Warning: hardware too old to adjust SDA hold time", 0);
    }

    return DWI2C_SUCCESS;
}

dwi2c_result dwi2c_init_bus(dwi2c_bus* bus) {
    if (dwi2c_toggle_bus_state(bus, false) != DWI2C_SUCCESS)
        return DWI2C_ERROR;

    WR(bus->acpi_config.ss_hcnt, DW_IC_SS_SCL_HCNT);
    WR(bus->acpi_config.ss_lcnt, DW_IC_SS_SCL_LCNT);
    WR(bus->acpi_config.fs_hcnt, DW_IC_FS_SCL_HCNT);
    WR(bus->acpi_config.fs_lcnt, DW_IC_FS_SCL_LCNT);
    if (bus->acpi_config.sda_hold) {
        WR(bus->acpi_config.sda_hold, DW_IC_SDA_HOLD);
    }
    WR(bus->transaction_fifo_depth / 2, DW_IC_TX_TL);
    WR(0, DW_IC_RX_TL);
    WR(bus->bus_config, DW_IC_CON);

    return DWI2C_SUCCESS;
}

dwi2c_result dwi2c_toggle_bus_state(dwi2c_bus* bus, bool enable) {
    const uint32_t want = enable ? 1 : 0;
    uint64_t deadline = bus->ops->now_ns(bus->ctx) + 250ull * 1000000ull;
    unsigned spins = 0;
    uint64_t now;
    do {
        WR(want, DW_IC_ENABLE);
        if ((RD(DW_IC_ENABLE_STATUS) & 1) == want)
            return DWI2C_SUCCESS;
        if (spins < 4) {
            ++spins;
            bus->ops->udelay(bus->ctx, 25);
        } else {
            bus->ops->msleep(bus->ctx, 1);
        }
        now = bus->ops->now_ns(bus->ctx);
    } while (now < deadline);
    if ((RD(DW_IC_ENABLE_STATUS) & 1) == want)
        return DWI2C_SUCCESS;

    LOG("Timed out waiting for bus to change state", 0);
    return DWI2C_TIMEOUT;
}

void dwi2c_toggle_interrupts(dwi2c_bus* bus, bool enable) {
    if (!enable) {
        WR(0, DW_IC_INTR_MASK);
    } else {
        (void) RD(DW_IC_CLR_INTR);
        WR(DW_IC_INTR_DEFAULT_MASK, DW_IC_INTR_MASK);
    }
}

dwi2c_result dwi2c_wait_bus_not_busy(dwi2c_bus* bus) {
    int timeout = TIMEOUT * 150, short_polls = 4;

    while (RD(DW_IC_STATUS) & DW_IC_STATUS_ACTIVITY) {
        if (timeout <= 0) {
            LOG("Warning: Timeout waiting for bus not to be busy", 0);
            return DWI2C_BUSY;
        }
        timeout--;
        if (short_polls-- > 0)
            bus->ops->udelay(bus->ctx, 25);
        else
            bus->ops->msleep(bus->ctx, 1);
    }

    return DWI2C_SUCCESS;
}

uint32_t dwi2c_read_clear_interrupt_bits(dwi2c_bus* bus) {
    uint32_t stat = RD(DW_IC_INTR_STAT);

    if (stat & DW_IC_INTR_RX_UNDER)
        (void) RD(DW_IC_CLR_RX_UNDER);
    if (stat & DW_IC_INTR_RX_OVER)
        (void) RD(DW_IC_CLR_RX_OVER);
    if (stat & DW_IC_INTR_TX_OVER)
        (void) RD(DW_IC_CLR_TX_OVER);
    if (stat & DW_IC_INTR_RD_REQ)
        (void) RD(DW_IC_CLR_RD_REQ);
    if (stat & DW_IC_INTR_TX_ABRT) {
        bus->abort_source = RD(DW_IC_TX_ABRT_SOURCE);
        (void) RD(DW_IC_CLR_TX_ABRT);
    }
    if (stat & DW_IC_INTR_RX_DONE)
        (void) RD(DW_IC_CLR_RX_DONE);
    if (stat & DW_IC_INTR_ACTIVITY)
        (void) RD(DW_IC_CLR_ACTIVITY);
    if (stat & DW_IC_INTR_STOP_DET)
        (void) RD(DW_IC_CLR_STOP_DET);
    if (stat & DW_IC_INTR_START_DET)
        (void) RD(DW_IC_CLR_START_DET);
    if (stat & DW_IC_INTR_GEN_CALL)
        (void) RD(DW_IC_CLR_GEN_CALL);

    return stat;
}

void dwi2c_read_from_bus(dwi2c_bus* bus) {
    dwi2c_message* messages = bus->messages;
    int receive_valid;

    receive_valid = (int) RD(DW_IC_RXFLR);
    if (receive_valid < 0 || receive_valid > bus->receive_outstanding) {
        bus->message_error = -1;
        return;
    }

    for (; bus->message_read_index < bus->message_number; bus->message_read_index++) {
        uint32_t length;
        uint8_t* buffer;

        /* if current message is not a read, skip */
        if (!(messages[bus->message_read_index].flags & I2C_M_RD))
            continue;

        /* if a read is not in progress then take the length and the current message in the loop
           else just set the length and buffer to the previous length and buffer */
        if (!(bus->status & STATUS_READ_IN_PROGRESS)) {
            length = messages[bus->message_read_index].length;
            buffer = messages[bus->message_read_index].buffer;
        } else {
            length = bus->receive_buffer_length;
            buffer = bus->receive_buffer;
        }

        /* collect data from receive buffer */
        for (; length > 0 && receive_valid > 0; length--, receive_valid--) {
            *buffer++ = (uint8_t) RD(DW_IC_DATA_CMD);
            bus->receive_outstanding--;
        }

        /* if there are still more messages to read, set status to read in progress and continue
           else remove read in progress status */
        if (length > 0) {
            bus->status |= STATUS_READ_IN_PROGRESS;
            bus->receive_buffer_length = length;
            bus->receive_buffer = buffer;
            return;
        } else {
            bus->status &= ~STATUS_READ_IN_PROGRESS;
        }
    }
}

void dwi2c_transfer_message_to_bus(dwi2c_bus* bus) {
    dwi2c_message* messages = bus->messages;
    uint32_t interrupt_mask;
    int transaction_limit, receive_limit;
    uint32_t buffer_length = bus->transaction_buffer_length;
    uint8_t* buffer = bus->transaction_buffer;

    interrupt_mask = DW_IC_INTR_DEFAULT_MASK;

    for (; bus->message_write_index < bus->message_number; bus->message_write_index++) {
        const dwi2c_message* message = &messages[bus->message_write_index];
        if (!(bus->status & STATUS_WRITE_IN_PROGRESS)) {
            buffer = message->buffer;
            buffer_length = message->length;
        }

        /* No command may have fit on the previous interrupt. Attach RESTART
           to the first command actually queued for each subsequent message. */
        bool need_restart = (bus->bus_config & DW_IC_CON_RESTART_EN) &&
                            bus->message_write_index > 0 && buffer_length == message->length;
        const bool is_read = message->flags & I2C_M_RD;
        transaction_limit = (int) (bus->transaction_fifo_depth - RD(DW_IC_TXFLR));
        receive_limit = (int) (bus->receive_fifo_depth - RD(DW_IC_RXFLR));

        /* Outstanding reads include both queued commands and unread RX data.
           Limit the batch by each constraint independently. */
        if (is_read) {
            const int credits = (int) bus->receive_fifo_depth - bus->receive_outstanding;
            if (receive_limit > credits)
                receive_limit = credits;
        }

        while (buffer_length > 0 && transaction_limit > 0 && receive_limit > 0) {
            uint32_t command = 0;

            /*
             * If IC_EMPTYFIFO_HOLD_MASTER_EN is set we must
             * manually set the stop bit. However, it cannot be
             * detected from the registers so we set it always
             * when writing/reading the last byte.
             */

            if (bus->message_write_index == bus->message_number - 1 && buffer_length == 1) {
                command |= 0x200;
            }

            if (need_restart) {
                command |= 0x400;
                need_restart = false;
            }
            if (is_read) {
                WR(command | 0x100, DW_IC_DATA_CMD);
                receive_limit--;
                bus->receive_outstanding++;
            } else {
                WR(command | *buffer++, DW_IC_DATA_CMD);
            }
            transaction_limit--; buffer_length--;
        }

        bus->transaction_buffer = buffer;
        bus->transaction_buffer_length = buffer_length;

        if (buffer_length > 0) {
            bus->status |= STATUS_WRITE_IN_PROGRESS;
            break;
        } else {
            bus->status &= ~STATUS_WRITE_IN_PROGRESS;
        }
    }

    /*
     * If i2c_msg index search is completed, we don't need TX_EMPTY
     * interrupt any more.
     */
    if (bus->message_write_index == bus->message_number) {
        interrupt_mask &= ~DW_IC_INTR_TX_EMPTY;
        /* All commands are queued. RX_FULL can now wait for the rest of the
           read, including a short tail, without delaying further TX refills. */
        if (bus->receive_outstanding > 1)
            WR((uint32_t) (bus->receive_outstanding - 1), DW_IC_RX_TL);
    }

    if (bus->message_error) {
        interrupt_mask = 0;
    }

    WR(interrupt_mask, DW_IC_INTR_MASK);
}

void dwi2c_handle_interrupt(dwi2c_bus* bus) {
    uint32_t status, enabled;

    if (!bus->awake)
        return;

    enabled = RD(DW_IC_ENABLE);
    status = RD(DW_IC_RAW_INTR_STAT);

    if (!enabled || !(status & ~(uint32_t) DW_IC_INTR_ACTIVITY) || status == 0xFFFFFFFF)
        return;

    status = dwi2c_read_clear_interrupt_bits(bus);

    if (status & DW_IC_INTR_TX_ABRT) {
        bus->command_error |= DW_IC_ERR_TX_ABRT;
        bus->status = STATUS_IDLE;
        bus->receive_outstanding = 0;

        WR(0, DW_IC_INTR_MASK);
        goto wakeup;
    }

    if (status & DW_IC_INTR_STOP_DET) {
        bus->status |= STATUS_STOP_SEEN;
        if (bus->message_write_index != bus->message_number)
            bus->message_error = -1;
    }

    if ((status & DW_IC_INTR_RX_FULL) ||
        ((status & DW_IC_INTR_STOP_DET) && bus->receive_outstanding))
        dwi2c_read_from_bus(bus);

    if (bus->message_error) {
        WR(0, DW_IC_INTR_MASK);
    } else if (bus->status & STATUS_STOP_SEEN) {
        /* A final byte can become visible after STOP. Deliver even a short
           tail and remember STOP while waiting for the next RX interrupt. */
        if (bus->receive_outstanding)
            WR(0, DW_IC_RX_TL);
    } else if (status & DW_IC_INTR_TX_EMPTY) {
        dwi2c_transfer_message_to_bus(bus);
    }

wakeup:
    if (bus->command_error || bus->message_error ||
        ((bus->status & STATUS_STOP_SEEN) && !bus->receive_outstanding)) {
        bus->status &= ~STATUS_STOP_SEEN;
        /* Mark completion before waking up: dwi2c_prepare_transfer() checks the flag, so a wakeup that
           arrives before it went to sleep is no longer lost */
        __atomic_store_n(&bus->command_complete, true, __ATOMIC_RELEASE);
        bus->ops->wake(bus->ctx);
    } else if (bus->access_intr_mask_workaround) {
        /* Workaround to trigger pending interrupt */
        status = RD(DW_IC_INTR_MASK);
        WR(0, DW_IC_INTR_MASK);
        WR(status, DW_IC_INTR_MASK);
    }
}

void dwi2c_request_transfer(dwi2c_bus* bus) {
    dwi2c_message* messages = bus->messages;
    uint32_t i2c_configuration, i2c_target = 0, orig;

    if (bus->access_intr_mask_workaround) {
        /* Linux code works with black magic, on macOS with AMD I2C turning off the adapter
           and rewriting the bus settings is required */
        (void) dwi2c_init_bus(bus);
    } else {
        (void) dwi2c_toggle_bus_state(bus, false);
    }

    /* if the slave address is ten bit address, enable 10BITADDR */
    orig = i2c_configuration = RD(DW_IC_CON);
    if (messages[bus->message_write_index].flags & I2C_M_TEN) {
        i2c_configuration |= DW_IC_CON_10BITADDR_MASTER;
        /*
         * If I2C_DYNAMIC_TAR_UPDATE is set, the 10-bit addressing
         * mode has to be enabled via bit 12 of IC_TAR register.
         * We set it always as I2C_DYNAMIC_TAR_UPDATE can't be
         * detected from registers.
         */
        i2c_target = DW_IC_TAR_10BITADDR_MASTER;
    } else {
        i2c_configuration &= ~(uint32_t) DW_IC_CON_10BITADDR_MASTER;
    }

    if (i2c_configuration != orig)
        WR(i2c_configuration, DW_IC_CON);

    /*
     * Set the slave (target) address and enable 10-bit addressing mode
     * if applicable.
     */
    WR(messages[bus->message_write_index].address | i2c_target, DW_IC_TAR);

    dwi2c_toggle_interrupts(bus, false);
    /* A previous read may have raised the threshold for its final batch. */
    WR(0, DW_IC_RX_TL);

    (void) dwi2c_toggle_bus_state(bus, true);

    /* Dummy read to avoid the register getting stuck on Bay Trail */
    (void) RD(DW_IC_ENABLE_STATUS);

    dwi2c_toggle_interrupts(bus, true);
}

static void log_abort(dwi2c_bus* bus) {
    LOG("I2C Transaction error details", 0);

    if (bus->abort_source & DW_IC_TX_ABRT_7B_ADDR_NOACK)
        LOG("slave address not acknowledged (7bit mode)", 0);
    if (bus->abort_source & DW_IC_TX_ABRT_10ADDR1_NOACK)
        LOG("first address byte not acknowledged (10bit mode)", 0);
    if (bus->abort_source & DW_IC_TX_ABRT_10ADDR2_NOACK)
        LOG("second address byte not acknowledged (10bit mode)", 0);
    if (bus->abort_source & DW_IC_TX_ABRT_TXDATA_NOACK)
        LOG("data not acknowledged", 0);
    if (bus->abort_source & DW_IC_TX_ABRT_GCALL_NOACK)
        LOG("no acknowledgement for a general call", 0);
    if (bus->abort_source & DW_IC_TX_ABRT_GCALL_READ)
        LOG("read after general call", 0);
    if (bus->abort_source & DW_IC_TX_ABRT_SBYTE_ACKDET)
        LOG("start byte acknowledged", 0);
    if (bus->abort_source & DW_IC_TX_ABRT_SBYTE_NORSTRT)
        LOG("trying to send start byte when restart is disabled", 0);
    if (bus->abort_source & DW_IC_TX_ABRT_10B_RD_NORSTRT)
        LOG("trying to read when restart is disabled (10bit mode)", 0);
    if (bus->abort_source & DW_IC_TX_ABRT_MASTER_DIS)
        LOG("trying to use disabled adapter", 0);
    if (bus->abort_source & DW_IC_TX_ARB_LOST)
        LOG("lost arbitration", 0);

    LOG("I2C Transaction error: 0x%08x - aborting", bus->abort_source);
}

/* The message list lives on the caller's stack. Once the bus is disabled nothing may walk it any more: an interrupt
 * that arrives late (shared line, a stuck status bit) would otherwise read and write through a dangling pointer,
 * and with write index != message count it would keep TX_EMPTY enabled and storm. */
static void dwi2c_forget_messages(dwi2c_bus* bus) {
    bus->messages = NULL;
    bus->message_number = 0;
    bus->message_write_index = 0;
    bus->message_read_index = 0;
    bus->transaction_buffer = NULL;
    bus->transaction_buffer_length = 0;
    bus->receive_buffer = NULL;
    bus->receive_buffer_length = 0;
}

/* True if the master is still ACTIVE 20 ms after the transfer ended (Linux i2c_dw_is_controller_active) */
static bool dwi2c_master_still_active(dwi2c_bus* bus) {
    int polls = 18; /* 1 ms apart, about 20 ms */
    if (!(RD(DW_IC_STATUS) & DW_IC_STATUS_MASTER_ACTIVITY))
        return false;
    while (polls-- > 0) {
        bus->ops->msleep(bus->ctx, 1);
        if (!(RD(DW_IC_STATUS) & DW_IC_STATUS_MASTER_ACTIVITY))
            return false;
    }
    return true;
}

dwi2c_result dwi2c_prepare_transfer(dwi2c_bus* bus, dwi2c_message* messages, int* number) {
    bool timed_out = false;

    if (!bus->awake || dwi2c_wait_bus_not_busy(bus) != DWI2C_SUCCESS) {
        return DWI2C_BUSY;
    }

    bus->messages = messages;
    bus->message_number = *number;
    bus->command_error = 0;
    bus->message_write_index = 0;
    bus->message_read_index = 0;
    bus->message_error = 0;
    bus->status = STATUS_IDLE;
    bus->abort_source = 0;
    bus->receive_outstanding = 0;
    __atomic_store_n(&bus->command_complete, false, __ATOMIC_RELEASE);

    dwi2c_request_transfer(bus);

    /*
     * Wait up to 1 s for the transfer to complete (10 ms are needed e.g. when reading the HID
     * descriptor for the first time).
     *
     * The interrupt handler can complete the transfer before this thread reaches the sleep. Its
     * wakeup was then lost and every such transfer waited the full second and failed, i.e. a touchpad
     * stall. Check the completion flag and sleep in short slices (DWI2C_WAIT_SLICE_NS), so a lost wakeup costs at most one slice.
     * The sleep is uninterruptible: an interrupted sleep used to be treated like a completed transfer.
     */
    const uint64_t deadline = bus->ops->now_ns(bus->ctx) + 1000000000ull;
    while (!__atomic_load_n(&bus->command_complete, __ATOMIC_ACQUIRE)) {
        const uint64_t now = bus->ops->now_ns(bus->ctx);
        if (now >= deadline) {
            timed_out = true;
            break;
        }
        uint64_t slice = DWI2C_WAIT_SLICE_NS;
        if (now + slice > deadline)
            slice = deadline - now;
        bus->ops->sleep_slice(bus->ctx, slice);
    }

    /* Mask the controller's interrupts before the bus is disabled and the message list is forgotten, so that
     * no new interrupt is raised while the caller's buffers are about to go out of scope. (An interrupt handler
     * that is already running on another CPU is not waited for here.) */
    dwi2c_toggle_interrupts(bus, false);

    if (timed_out) {
        LOG("Timeout waiting for bus to accept transfer request", 0);
        (void) dwi2c_init_bus(bus);
        dwi2c_forget_messages(bus);
        return DWI2C_TIMEOUT;
    }

    /*
     * Linux i2c-designware: STOP_DET can arrive while the master is still ACTIVE (seen about once in 500
     * transfers; IC_STATUS 0x23). Disabling the controller then can leave MASTER_ON_HOLD holding SCL low.
     * If the master stays active for 20 ms, re-initialise the controller (which disables it) instead.
     */
    if (dwi2c_master_still_active(bus)) {
        LOG("Controller active after transfer, recovering", 0);
        (void) dwi2c_init_bus(bus);
    } else {
        (void) dwi2c_toggle_bus_state(bus, false);
    }
    dwi2c_forget_messages(bus);

    if (bus->message_error)
        return DWI2C_ERROR;

    if (!bus->command_error)
        return DWI2C_SUCCESS;

    if (bus->command_error == DW_IC_ERR_TX_ABRT) {
        log_abort(bus);
        /* Lost arbitration is the one abort worth retrying (Linux returns -EAGAIN for it); dwi2c_transfer()
         * repeats the whole transfer on DWI2C_NOT_READY. */
        return (bus->abort_source & DW_IC_TX_ARB_LOST) ? DWI2C_NOT_READY : DWI2C_ERROR;
    }

    return DWI2C_NOT_READY;
}

dwi2c_result dwi2c_transfer(dwi2c_bus* bus, dwi2c_message* messages, int* number) {
    if (!messages || *number <= 0)
        return DWI2C_BAD_ARGUMENT;

    /* IC_TAR is programmed once for the whole transfer. Reject unsupported
       message lists before issuing a partial transaction on the bus. */
    for (int i = 0; i < *number; ++i) {
        if (!messages[i].length || messages[i].address != messages[0].address)
            return DWI2C_ERROR;
        if (!messages[i].buffer)
            return DWI2C_BAD_ARGUMENT;
    }

    dwi2c_result ret;
    int tries;

    for (ret = DWI2C_SUCCESS, tries = 0; tries <= 5; tries++) {
        ret = dwi2c_prepare_transfer(bus, messages, number);
        if (ret != DWI2C_NOT_READY)
            break;
    }

    return ret;
}
