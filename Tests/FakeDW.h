// Simulated DesignWare I2C controller for the host tests: register file, TX/RX FIFOs, interrupt status
// with latched and level bits, STOP_DET, TX abort, enable handshake with optional lag, and a slave that
// returns a counting byte pattern. It also provides the dwi2c_ops the core runs on (fake time and
// sleeping included), and an event trace so that two implementations can be compared register access by
// register access. Used by DWI2CTests.c, DWDiff.cpp and fuzz_dw.c.

#ifndef FAKE_DW_H
#define FAKE_DW_H

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "DWI2CCore.h"

#pragma clang diagnostic ignored "-Wunused-function"

#define FDW_MAX_FIFO 64
#define FDW_TRACE_MAX 600000
#define FDW_CMD_LOG_MAX 4096
#define FDW_LOG_MAX 64

typedef struct {
    char k;
    uint32_t a, b;
} fdw_ev;

typedef struct fdw {
    /* configuration */
    uint32_t tx_depth, rx_depth;
    uint32_t comp_version, sda_hold_reg;
    unsigned cmds_per_step;
    int irq_mode;            /* 0: interrupts are delivered while the driver sleeps; 1: also at once when the
                                interrupt mask is written (the ISR beats the driver to its sleep); 2: never */
    unsigned enable_lag;     /* ENABLE_STATUS reads before it follows ENABLE */
    bool enable_stuck;       /* ENABLE_STATUS never follows */
    unsigned busy_polls;     /* STATUS reads that report activity; 0xFFFFFFFF: forever */
    int nack_at;             /* index (over the transfer) of the command that aborts; -1: none */
    int early_stop_at;       /* a spurious STOP_DET after this many commands; -1: none */
    bool rxflr_lie;          /* RXFLR reports more than is there */
    unsigned gone_after;     /* after this many register reads the controller answers 0xFFFFFFFF (powered off); 0: never */
    uint32_t abort_src_value;
    bool acpi_sscn, acpi_fmcn, acpi_fmcn_sda;
    uint32_t sscn[2], sscn_sda, fmcn[3];
    dwi2c_props props;

    /* state */
    uint32_t reg_enable, en_status;
    int en_lag_left;
    uint32_t en_target;
    bool en_change_pending;
    uint32_t intr_mask, latched, rx_tl, tx_tl, con, tar, sda_hold, ss_h, ss_l, fs_h, fs_l;
    uint32_t abort_src;
    unsigned tar_writes;     /* writes of IC_TAR: one per attempt of a transfer */
    uint16_t tx[FDW_MAX_FIFO];
    int tx_n;
    uint8_t rx[FDW_MAX_FIFO];
    int rx_n;
    unsigned cmds_done;
    uint8_t next_byte, seed;
    uint16_t cmd_log[FDW_CMD_LOG_MAX];
    int cmd_n;
    uint64_t now;
    unsigned busy_left;
    unsigned master_busy_left; /* STATUS reads after the transfer completed that report MASTER_ACTIVITY; 0xFFFFFFFF: forever */
    unsigned reads_done;
    bool in_isr;

    /* the driver under test */
    void* drv;
    void (*isr)(void*);
    bool (*is_complete)(void*);

    /* observation */
    fdw_ev* trace;
    size_t trace_n;
    bool trace_overflow;
    unsigned isr_calls, sleeps, wakes, inits, delays;
    char logs[FDW_LOG_MAX][160];
    int log_n;
} fdw;

static void fdw_rec(fdw* f, char k, uint32_t a, uint32_t b) {
    if (f->trace_n >= FDW_TRACE_MAX) {
        f->trace_overflow = true;
        return;
    }
    f->trace[f->trace_n].k = k;
    f->trace[f->trace_n].a = a;
    f->trace[f->trace_n].b = b;
    f->trace_n++;
}

static void fdw_init(fdw* f, uint32_t tx_depth, uint32_t rx_depth) {
    fdw_ev* trace = f->trace;
    memset(f, 0, sizeof(*f));
    if (!trace)
        trace = (fdw_ev*) calloc(FDW_TRACE_MAX, sizeof(fdw_ev));
    f->trace = trace;
    f->tx_depth = tx_depth;
    f->rx_depth = rx_depth;
    f->comp_version = DW_IC_SDA_HOLD_MIN_VERS;
    f->sda_hold_reg = 0x00010001;
    f->cmds_per_step = 4;
    f->nack_at = -1;
    f->early_stop_at = -1;
    f->abort_src_value = DW_IC_TX_ABRT_7B_ADDR_NOACK;
    f->now = 1000000000ull;
    f->props.clk_rate_hz = 100000000;
    f->seed = 0x40;
    f->next_byte = f->seed;
}

static void fdw_free(fdw* f) {
    free(f->trace);
    f->trace = NULL;
}

static uint32_t fdw_level_bits(const fdw* f) {
    uint32_t bits = 0;
    if (f->reg_enable & 1) {
        if (f->tx_n <= (int) f->tx_tl)
            bits |= DW_IC_INTR_TX_EMPTY;
        if (f->rx_n > (int) f->rx_tl)
            bits |= DW_IC_INTR_RX_FULL;
    }
    return bits;
}

static uint32_t fdw_raw(const fdw* f) { return f->latched | fdw_level_bits(f); }
static uint32_t fdw_stat(const fdw* f) { return fdw_raw(f) & f->intr_mask; }

static void fdw_step(fdw* f) {
    if (!(f->reg_enable & 1))
        return;
    for (unsigned n = 0; n < f->cmds_per_step && f->tx_n > 0; n++) {
        uint16_t cmd = f->tx[0];
        memmove(f->tx, f->tx + 1, (size_t) (f->tx_n - 1) * sizeof(f->tx[0]));
        f->tx_n--;
        unsigned index = f->cmds_done++;
        if (f->cmd_n < FDW_CMD_LOG_MAX)
            f->cmd_log[f->cmd_n++] = cmd;
        if (f->nack_at >= 0 && (int) index == f->nack_at) {
            f->latched |= DW_IC_INTR_TX_ABRT;
            f->abort_src = f->abort_src_value;
            f->tx_n = 0;
            return;
        }
        if (cmd & 0x100) {
            if (f->rx_n < (int) f->rx_depth && f->rx_n < FDW_MAX_FIFO) {
                f->rx[f->rx_n++] = f->next_byte;
            } else {
                f->latched |= DW_IC_INTR_RX_OVER;
            }
            f->next_byte = (uint8_t) (f->next_byte + 7);
        }
        if (cmd & 0x200)
            f->latched |= DW_IC_INTR_STOP_DET;
        if (f->early_stop_at >= 0 && (int) f->cmds_done == f->early_stop_at)
            f->latched |= DW_IC_INTR_STOP_DET;
    }
}

static void fdw_deliver(fdw* f) {
    f->in_isr = true;
    f->isr_calls++;
    fdw_rec(f, 'I', 0, 0);
    f->isr(f->drv);
    f->in_isr = false;
}

/* Lets the hardware run for up to timeout_ns of fake time; interrupts reach the driver as they arise */
static void fdw_pump(fdw* f, uint64_t timeout_ns) {
    f->sleeps++;
    fdw_rec(f, 'Z', (uint32_t) timeout_ns, (uint32_t) (timeout_ns >> 32));
    uint64_t end = f->now + timeout_ns;
    if (f->irq_mode == 2) {
        f->now = end;
        return;
    }
    while (f->now < end && !f->is_complete(f->drv)) {
        fdw_step(f);
        if (fdw_stat(f))
            fdw_deliver(f);
        f->now += 100000;
    }
    if (!f->is_complete(f->drv) && f->now < end)
        f->now = end;
}

static uint32_t fdw_read(fdw* f, uint32_t reg) {
    uint32_t v = 0;
    switch (reg) {
        case DW_IC_ENABLE: v = f->reg_enable; break;
        case DW_IC_ENABLE_STATUS:
            if (f->en_change_pending && !f->enable_stuck) {
                if (f->en_lag_left > 0) {
                    f->en_lag_left--;
                } else {
                    f->en_status = f->en_target;
                    f->en_change_pending = false;
                }
            }
            v = f->en_status;
            break;
        case DW_IC_STATUS:
            if (f->busy_left > 0) {
                v = DW_IC_STATUS_ACTIVITY;
                if (f->busy_left != 0xFFFFFFFFu)
                    f->busy_left--;
            }
            if (f->master_busy_left > 0 && f->is_complete && f->is_complete(f->drv)) {
                v |= DW_IC_STATUS_MASTER_ACTIVITY;
                if (f->master_busy_left != 0xFFFFFFFFu)
                    f->master_busy_left--;
            }
            break;
        case DW_IC_TXFLR: v = (uint32_t) f->tx_n; break;
        case DW_IC_RXFLR: v = (uint32_t) f->rx_n + (f->rxflr_lie ? 5 : 0); break;
        case DW_IC_RAW_INTR_STAT: v = fdw_raw(f); break;
        case DW_IC_INTR_STAT: v = fdw_stat(f); break;
        case DW_IC_INTR_MASK: v = f->intr_mask; break;
        case DW_IC_TX_ABRT_SOURCE: v = f->abort_src; break;
        case DW_IC_CLR_INTR: f->latched = 0; f->abort_src = 0; break;
        case DW_IC_CLR_RX_UNDER: f->latched &= ~(uint32_t) DW_IC_INTR_RX_UNDER; break;
        case DW_IC_CLR_RX_OVER: f->latched &= ~(uint32_t) DW_IC_INTR_RX_OVER; break;
        case DW_IC_CLR_TX_OVER: f->latched &= ~(uint32_t) DW_IC_INTR_TX_OVER; break;
        case DW_IC_CLR_RD_REQ: f->latched &= ~(uint32_t) DW_IC_INTR_RD_REQ; break;
        case DW_IC_CLR_TX_ABRT: f->latched &= ~(uint32_t) DW_IC_INTR_TX_ABRT; f->abort_src = 0; break;
        case DW_IC_CLR_RX_DONE: f->latched &= ~(uint32_t) DW_IC_INTR_RX_DONE; break;
        case DW_IC_CLR_ACTIVITY: f->latched &= ~(uint32_t) DW_IC_INTR_ACTIVITY; break;
        case DW_IC_CLR_STOP_DET: f->latched &= ~(uint32_t) DW_IC_INTR_STOP_DET; break;
        case DW_IC_CLR_START_DET: f->latched &= ~(uint32_t) DW_IC_INTR_START_DET; break;
        case DW_IC_CLR_GEN_CALL: f->latched &= ~(uint32_t) DW_IC_INTR_GEN_CALL; break;
        case DW_IC_DATA_CMD:
            if (f->rx_n > 0) {
                v = f->rx[0];
                memmove(f->rx, f->rx + 1, (size_t) (f->rx_n - 1));
                f->rx_n--;
            } else {
                f->latched |= DW_IC_INTR_RX_UNDER;
            }
            break;
        case DW_IC_CON: v = f->con; break;
        case DW_IC_TAR: v = f->tar; break;
        case DW_IC_RX_TL: v = f->rx_tl; break;
        case DW_IC_TX_TL: v = f->tx_tl; break;
        case DW_IC_SDA_HOLD: v = f->sda_hold ? f->sda_hold : f->sda_hold_reg; break;
        case DW_IC_COMP_PARAM_1: v = ((f->tx_depth - 1) << 16) | ((f->rx_depth - 1) << 8); break;
        case DW_IC_COMP_VERSION: v = f->comp_version; break;
        case DW_IC_COMP_TYPE: v = DW_IC_COMP_TYPE_VALUE; break;
        default: break;
    }
    if (f->gone_after && ++f->reads_done > f->gone_after)
        v = 0xFFFFFFFFu;
    fdw_rec(f, 'R', reg, v);
    return v;
}

static void fdw_write(fdw* f, uint32_t v, uint32_t reg) {
    fdw_rec(f, 'W', reg, v);
    switch (reg) {
        case DW_IC_ENABLE:
            f->reg_enable = v & 1;
            if (!(v & 1)) {
                f->tx_n = 0;
                f->rx_n = 0;
                f->cmds_done = 0;
            }
            if ((v & 1) != f->en_status) {
                if (!f->en_change_pending || f->en_target != (v & 1)) {
                    f->en_target = v & 1;
                    f->en_lag_left = (int) f->enable_lag;
                }
                f->en_change_pending = true;
            } else {
                f->en_change_pending = false;
            }
            break;
        case DW_IC_DATA_CMD:
            if (f->tx_n < (int) f->tx_depth && f->tx_n < FDW_MAX_FIFO)
                f->tx[f->tx_n++] = (uint16_t) v;
            else
                f->latched |= DW_IC_INTR_TX_OVER;
            break;
        case DW_IC_INTR_MASK:
            f->intr_mask = v;
            if (f->irq_mode == 1 && v && !f->in_isr) {
                fdw_step(f);
                if (fdw_stat(f))
                    fdw_deliver(f);
            }
            break;
        case DW_IC_RX_TL: f->rx_tl = v; break;
        case DW_IC_TX_TL: f->tx_tl = v; break;
        case DW_IC_CON: f->con = v; break;
        case DW_IC_TAR: f->tar = v; ++f->tar_writes; break;
        case DW_IC_SDA_HOLD: f->sda_hold = v; break;
        case DW_IC_SS_SCL_HCNT: f->ss_h = v; break;
        case DW_IC_SS_SCL_LCNT: f->ss_l = v; break;
        case DW_IC_FS_SCL_HCNT: f->fs_h = v; break;
        case DW_IC_FS_SCL_LCNT: f->fs_l = v; break;
        default: break;
    }
}

static void fdw_udelay(fdw* f, uint32_t us) {
    fdw_rec(f, 'D', us, 0);
    f->delays++;
    f->now += (uint64_t) us * 1000;
}

static void fdw_msleep(fdw* f, uint32_t ms) {
    fdw_rec(f, 'S', ms, 0);
    f->delays++;
    f->now += (uint64_t) ms * 1000000;
}

static void fdw_wake(fdw* f) {
    fdw_rec(f, 'K', 0, 0);
    f->wakes++;
}

static bool fdw_acpi(fdw* f, const char* method, uint32_t* h, uint32_t* l, uint32_t* s) {
    fdw_rec(f, 'A', (uint32_t) method[0], 0);
    if (!strcmp(method, "SSCN") && f->acpi_sscn) {
        *h = f->sscn[0];
        *l = f->sscn[1];
        if (s)
            *s = f->sscn_sda;
        return true;
    }
    if (!strcmp(method, "FMCN") && f->acpi_fmcn) {
        *h = f->fmcn[0];
        *l = f->fmcn[1];
        if (s && f->acpi_fmcn_sda)
            *s = f->fmcn[2];
        return true;
    }
    return false;
}

static uint32_t fdw_hash(const char* s) {
    uint32_t h = 2166136261u;
    for (; *s; s++)
        h = (h ^ (uint8_t) *s) * 16777619u;
    return h;
}

static void fdw_log(fdw* f, const char* text) {
    fdw_rec(f, 'L', fdw_hash(text), 0);
    if (f->log_n < FDW_LOG_MAX) {
        strncpy(f->logs[f->log_n], text, sizeof(f->logs[0]) - 1);
        f->logs[f->log_n][sizeof(f->logs[0]) - 1] = 0;
        f->log_n++;
    }
}

static bool fdw_logged(const fdw* f, const char* needle) {
    for (int i = 0; i < f->log_n; i++)
        if (strstr(f->logs[i], needle))
            return true;
    return false;
}

/* ---- the core on this fake ---- */

static uint32_t core_read(void* c, uint32_t r) { return fdw_read((fdw*) c, r); }
static void core_write(void* c, uint32_t v, uint32_t r) { fdw_write((fdw*) c, v, r); }
static void core_udelay(void* c, uint32_t us) { fdw_udelay((fdw*) c, us); }
static void core_msleep(void* c, uint32_t ms) { fdw_msleep((fdw*) c, ms); }
static uint64_t core_now(void* c) { return ((fdw*) c)->now; }
static void core_wake(void* c) { fdw_wake((fdw*) c); }
static void core_sleep(void* c, uint64_t ns) { fdw_pump((fdw*) c, ns); }
static bool core_acpi(void* c, const char* m, uint32_t* h, uint32_t* l, uint32_t* s) { return fdw_acpi((fdw*) c, m, h, l, s); }
static void core_log(void* c, const char* m, uint32_t arg) {
    char text[160], full[200];
    snprintf(text, sizeof(text), m, arg);
    snprintf(full, sizeof(full), "ctl::bus %s", text);
    fdw_log((fdw*) c, full);
}

static const struct dwi2c_ops fdw_core_ops = {
    core_read, core_write, core_udelay, core_msleep, core_now, core_wake, core_sleep, core_acpi, core_log,
};

static void core_isr(void* d) { dwi2c_handle_interrupt((dwi2c_bus*) d); }
static bool core_complete(void* d) { return __atomic_load_n(&((dwi2c_bus*) d)->command_complete, __ATOMIC_ACQUIRE); }

static void fdw_attach_core(fdw* f, dwi2c_bus* bus) {
    memset(bus, 0, sizeof(*bus));
    bus->ops = &fdw_core_ops;
    bus->ctx = f;
    bus->awake = true;
    bus->name = "bus";
    f->drv = bus;
    f->isr = core_isr;
    f->is_complete = core_complete;
}

/* Same bring-up as VoodooI2CControllerDriver::start(): configuration, then initialiseBus */
static void fdw_core_bringup(fdw* f, dwi2c_bus* bus, dwi2c_result* config_result, dwi2c_result* init_result) {
    *config_result = dwi2c_get_bus_config(bus, &f->props);
    bus->bus_config = DW_IC_CON_MASTER | DW_IC_CON_SLAVE_DISABLE | DW_IC_CON_RESTART_EN | DW_IC_CON_SPEED_FAST;
    *init_result = dwi2c_init_bus(bus);
}

/* The byte the slave returns for the n-th read command of the controller's life */
static uint8_t fdw_pattern(const fdw* f, unsigned n) { return (uint8_t) (f->seed + 7u * n); }

#endif
