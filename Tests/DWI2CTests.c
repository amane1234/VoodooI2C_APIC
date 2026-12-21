// Unit tests for the DesignWare engine (dw.rs) on the simulated controller (FakeDW.h). They check what a transfer must do on
// the wire (bytes, STOP and RESTART placement, FIFO limits), the timing math, error handling, the lost
// wakeup fix and the argument checks. DWDiff.cpp separately proves the core equals the original C++.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FakeDW.h"

static int checks, failures;

#define CHECK(cond) do { \
    checks++; \
    if (!(cond)) { failures++; fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); } \
} while (0)

typedef struct {
    fdw hw;
    dwi2c_bus bus;
    dwi2c_result config_result, init_result;
} rig;

static void rig_init(rig* r, uint32_t tx_depth, uint32_t rx_depth) {
    memset(r, 0, sizeof(*r));
    fdw_init(&r->hw, tx_depth, rx_depth);
    fdw_attach_core(&r->hw, &r->bus);
    r->hw.irq_mode = 0;
}

static void rig_bringup(rig* r) { fdw_core_bringup(&r->hw, &r->bus, &r->config_result, &r->init_result); }
static void rig_free(rig* r) { fdw_free(&r->hw); }

static dwi2c_result xfer(rig* r, dwi2c_message* m, int n) { return dwi2c_transfer(&r->bus, m, &n); }

/* ---- timing ---- */

static void test_timing(void) {
    /* 100 MHz: FS tHigh 600 + 300 ns -> 90 - 3, tLow 1300 + 300 ns -> 160 - 1 */
    CHECK(dwi2c_scl_hcnt(100000, 600, 300) == 87);
    CHECK(dwi2c_scl_lcnt(100000, 1300, 300) == 159);
    CHECK(dwi2c_scl_hcnt(100000, 4000, 300) == 427);
    CHECK(dwi2c_scl_lcnt(100000, 4700, 300) == 499);
    /* rounding to nearest: 133 MHz, (600 + 300) ns -> 119.7 -> 120 */
    CHECK(dwi2c_scl_hcnt(133000, 600, 300) == 117);
    CHECK(dwi2c_scl_lcnt(133000, 1300, 300) == 212);
    /* wraps like the C++ did when the clock is too slow for the time */
    CHECK(dwi2c_scl_hcnt(1, 0, 0) == (uint32_t) -3);

    rig r;
    rig_init(&r, 16, 16);
    r.hw.props.clk_rate_hz = 100000000;
    rig_bringup(&r);
    CHECK(r.config_result == DWI2C_SUCCESS && r.init_result == DWI2C_SUCCESS);
    CHECK(r.bus.acpi_config.fs_hcnt == 87 && r.bus.acpi_config.fs_lcnt == 159);
    CHECK(r.bus.acpi_config.ss_hcnt == 427 && r.bus.acpi_config.ss_lcnt == 499);
    CHECK(r.bus.transaction_fifo_depth == 16 && r.bus.receive_fifo_depth == 16);
    /* controller version >= 1.11a: SDA hold = register value, RX hold forced non-zero */
    CHECK(r.bus.acpi_config.sda_hold == 0x00010001);
    CHECK(r.hw.ss_h == 427 && r.hw.fs_l == 159 && r.hw.tx_tl == 8 && r.hw.rx_tl == 0);
    CHECK(r.hw.con == (DW_IC_CON_MASTER | DW_IC_CON_SLAVE_DISABLE | DW_IC_CON_RESTART_EN | DW_IC_CON_SPEED_FAST));
    CHECK(r.hw.sda_hold == 0x00010001);
    rig_free(&r);

    /* property and ACPI overrides, and the SDA RX hold workaround */
    rig_init(&r, 8, 32);
    r.hw.props.clk_rate_hz = 120000000;
    r.hw.props.sda_hold_ns = 300;        /* 120000 kHz * 300 ns / 1e6 = 36 */
    r.hw.props.sda_fall_ns = 100;
    r.hw.acpi_sscn = true; r.hw.sscn[0] = 1000; r.hw.sscn[1] = 1100;
    r.hw.acpi_fmcn = true; r.hw.fmcn[0] = 0; r.hw.fmcn[1] = 77;   /* zero HCNT: derived instead */
    rig_bringup(&r);
    CHECK(r.bus.acpi_config.ss_hcnt == 1000 && r.bus.acpi_config.ss_lcnt == 1100);
    CHECK(r.bus.acpi_config.fs_hcnt == dwi2c_scl_hcnt(120000, 600, 100));
    CHECK(r.bus.acpi_config.fs_lcnt == dwi2c_scl_lcnt(120000, 1300, 300));
    CHECK(r.bus.acpi_config.sda_hold == (36u | (1u << 16)));
    CHECK(r.bus.transaction_fifo_depth == 8 && r.bus.receive_fifo_depth == 32);
    rig_free(&r);

    /* FMCN may carry the SDA hold, which wins over the property */
    rig_init(&r, 8, 8);
    r.hw.props.sda_hold = 5;
    r.hw.acpi_fmcn = true; r.hw.acpi_fmcn_sda = true; r.hw.fmcn[0] = 90; r.hw.fmcn[1] = 160; r.hw.fmcn[2] = 0x00200010;
    rig_bringup(&r);
    CHECK(r.bus.acpi_config.sda_hold == 0x00200010);
    rig_free(&r);

    /* in standard mode the SDA hold is the one of SSCN, not of FMCN; the counts still come from both */
    for (int standard = 0; standard < 2; standard++) {
        rig_init(&r, 8, 8);
        r.hw.props.standard_mode = standard;
        r.hw.acpi_sscn = true; r.hw.sscn[0] = 1000; r.hw.sscn[1] = 1100; r.hw.sscn_sda = 0x00300030;
        r.hw.acpi_fmcn = true; r.hw.acpi_fmcn_sda = true; r.hw.fmcn[0] = 90; r.hw.fmcn[1] = 160; r.hw.fmcn[2] = 0x00200010;
        rig_bringup(&r);
        CHECK(r.bus.acpi_config.sda_hold == (standard ? 0x00300030u : 0x00200010u));
        CHECK(r.bus.acpi_config.ss_hcnt == 1000 && r.bus.acpi_config.ss_lcnt == 1100);
        CHECK(r.bus.acpi_config.fs_hcnt == 90 && r.bus.acpi_config.fs_lcnt == 160);
        rig_free(&r);
    }

    /* old controller: no SDA hold adjustment, and a warning */
    rig_init(&r, 8, 8);
    r.hw.comp_version = 0x3130302A;
    r.hw.props.sda_hold = 7;
    rig_bringup(&r);
    CHECK(r.bus.acpi_config.sda_hold == 7);
    CHECK(fdw_logged(&r.hw, "too old"));
    rig_free(&r);

    /* no clock rate: configuration fails and the bus is not touched */
    rig_init(&r, 8, 8);
    r.hw.props.clk_rate_hz = 999;
    rig_bringup(&r);
    CHECK(r.config_result == DWI2C_ERROR);
    CHECK(fdw_logged(&r.hw, "Failed to find clock"));
    rig_free(&r);
}

/* ---- wire format ---- */

static void test_write_only(void) {
    rig r;
    rig_init(&r, 16, 16);
    rig_bringup(&r);

    uint8_t one[1] = {0xA5};
    dwi2c_message m = {0x2C, one, 0, 1};
    CHECK(xfer(&r, &m, 1) == DWI2C_SUCCESS);
    /* a single byte carries STOP, nothing else */
    CHECK(r.hw.cmd_n == 1 && r.hw.cmd_log[0] == (0x200 | 0xA5));
    CHECK(r.hw.tar == 0x2C);
    CHECK(r.hw.reg_enable == 0);   /* the controller is switched off again */

    /* more than the FIFO holds: needs several TX_EMPTY interrupts */
    uint8_t big[100];
    for (int i = 0; i < 100; i++) big[i] = (uint8_t) i;
    rig_free(&r);
    rig_init(&r, 16, 16);
    rig_bringup(&r);
    m = (dwi2c_message){0x2C, big, 0, 100};
    CHECK(xfer(&r, &m, 1) == DWI2C_SUCCESS);
    CHECK(r.hw.cmd_n == 100);
    int ok = 1;
    for (int i = 0; i < 100; i++) {
        uint16_t want = (uint16_t) i | (i == 99 ? 0x200 : 0);
        if (r.hw.cmd_log[i] != want) ok = 0;
    }
    CHECK(ok);
    CHECK(r.hw.isr_calls > 1);
    CHECK(r.bus.receive_outstanding == 0);
    rig_free(&r);
}

static void test_read(void) {
    rig r;
    rig_init(&r, 16, 8);   /* RX FIFO smaller than the read: refill while draining */
    rig_bringup(&r);
    uint8_t in[40];
    memset(in, 0xEE, sizeof(in));
    dwi2c_message m = {0x15, in, I2C_M_RD, 40};
    CHECK(xfer(&r, &m, 1) == DWI2C_SUCCESS);
    int ok = 1;
    for (unsigned i = 0; i < 40; i++)
        if (in[i] != fdw_pattern(&r.hw, i)) ok = 0;
    CHECK(ok);
    CHECK(r.hw.cmd_n == 40);
    ok = 1;
    for (int i = 0; i < 40; i++)
        if (r.hw.cmd_log[i] != (0x100 | (i == 39 ? 0x200 : 0))) ok = 0;
    CHECK(ok);
    CHECK(r.bus.receive_outstanding == 0);
    CHECK(r.hw.rx_n == 0);
    rig_free(&r);
}

static void test_write_then_read(void) {
    /* the usual register read: write a 2-byte register address, restart, read 30 bytes (HID descriptor) */
    rig r;
    rig_init(&r, 16, 16);
    rig_bringup(&r);
    uint8_t reg[2] = {0x01, 0x00};
    uint8_t in[30];
    memset(in, 0, sizeof(in));
    dwi2c_message m[2] = {{0x2C, reg, 0, 2}, {0x2C, in, I2C_M_RD, 30}};
    CHECK(xfer(&r, m, 2) == DWI2C_SUCCESS);
    CHECK(r.hw.cmd_n == 32);
    CHECK(r.hw.cmd_log[0] == 0x01 && r.hw.cmd_log[1] == 0x00);
    CHECK(r.hw.cmd_log[2] == (0x100 | 0x400));       /* RESTART on the first read command only */
    int stray = 0;
    for (int i = 3; i < 31; i++) if (r.hw.cmd_log[i] != 0x100) stray++;
    CHECK(stray == 0);
    CHECK(r.hw.cmd_log[31] == (0x100 | 0x200));      /* STOP on the last */
    int ok = 1;
    for (unsigned i = 0; i < 30; i++) if (in[i] != fdw_pattern(&r.hw, i)) ok = 0;
    CHECK(ok);
    rig_free(&r);

    /* read then write: restart goes on the write's first byte */
    rig_init(&r, 4, 4);
    rig_bringup(&r);
    uint8_t out[3] = {7, 8, 9};
    uint8_t in2[3] = {0, 0, 0};
    dwi2c_message m2[2] = {{0x2C, in2, I2C_M_RD, 3}, {0x2C, out, 0, 3}};
    CHECK(xfer(&r, m2, 2) == DWI2C_SUCCESS);
    CHECK(r.hw.cmd_n == 6);
    CHECK(r.hw.cmd_log[3] == (0x400 | 7) && r.hw.cmd_log[4] == 8 && r.hw.cmd_log[5] == (0x200 | 9));
    rig_free(&r);
}

static void test_ten_bit(void) {
    rig r;
    rig_init(&r, 16, 16);
    rig_bringup(&r);
    uint8_t b[1] = {1};
    dwi2c_message m = {0x2A5, b, I2C_M_TEN, 1};
    CHECK(xfer(&r, &m, 1) == DWI2C_SUCCESS);
    CHECK(r.hw.tar == (0x2A5u | DW_IC_TAR_10BITADDR_MASTER));
    CHECK(r.hw.con & DW_IC_CON_10BITADDR_MASTER);
    /* and back to 7 bit */
    m = (dwi2c_message){0x2C, b, 0, 1};
    CHECK(xfer(&r, &m, 1) == DWI2C_SUCCESS);
    CHECK(r.hw.tar == 0x2C);
    CHECK(!(r.hw.con & DW_IC_CON_10BITADDR_MASTER));
    rig_free(&r);
}

/* ---- interrupt delivery ---- */

static void test_lost_wakeup(void) {
    /* the interrupt completes the whole transfer before the caller reaches its sleep: it must not sleep for
       the full second (or at all) */
    rig r;
    rig_init(&r, 32, 32);
    r.hw.irq_mode = 1;
    r.hw.cmds_per_step = 64;
    rig_bringup(&r);
    uint8_t b[2] = {1, 2};
    dwi2c_message m = {0x2C, b, 0, 2};
    uint64_t t0 = r.hw.now;
    CHECK(xfer(&r, &m, 1) == DWI2C_SUCCESS);
    CHECK(r.hw.isr_calls >= 1);
    CHECK(r.hw.now - t0 < 2000000ull);   /* far below the 1 s timeout, under one 2 ms slice */
    rig_free(&r);

    /* a wakeup that does arrive while sleeping completes within the slice */
    rig_init(&r, 32, 32);
    rig_bringup(&r);
    CHECK(xfer(&r, &m, 1) == DWI2C_SUCCESS);
    CHECK(r.hw.sleeps >= 1);
    CHECK(r.hw.wakes >= 1);
    rig_free(&r);
}

static void test_message_list_forgotten(void) {
    /* the list lives on the caller's stack: once a transfer ends, nothing may still point at it */
    rig r;
    rig_init(&r, 32, 32);
    rig_bringup(&r);
    uint8_t b[2] = {1, 2}, rd[3];
    dwi2c_message m[2] = {{0x2C, b, 0, 2}, {0x2C, rd, I2C_M_RD, 3}};
    CHECK(xfer(&r, m, 2) == DWI2C_SUCCESS);
    CHECK(r.bus.messages == NULL && r.bus.message_number == 0);
    CHECK(r.bus.message_write_index == 0 && r.bus.message_read_index == 0);
    CHECK(r.bus.transaction_buffer == NULL && r.bus.receive_buffer == NULL);
    rig_free(&r);

    rig_init(&r, 16, 16);
    r.hw.irq_mode = 2;   /* timed out */
    rig_bringup(&r);
    dwi2c_message one = {0x2C, b, 0, 1};
    CHECK(xfer(&r, &one, 1) == DWI2C_TIMEOUT);
    CHECK(r.bus.messages == NULL && r.bus.message_number == 0 && r.bus.message_write_index == 0);
    rig_free(&r);
}

static void test_timeout(void) {
    rig r;
    rig_init(&r, 16, 16);
    r.hw.irq_mode = 2;   /* the interrupt never arrives */
    rig_bringup(&r);
    uint8_t b[1] = {1};
    dwi2c_message m = {0x2C, b, 0, 1};
    uint64_t t0 = r.hw.now;
    CHECK(xfer(&r, &m, 1) == DWI2C_TIMEOUT);
    CHECK(r.hw.now - t0 >= 1000000000ull);
    CHECK(r.hw.now - t0 < 1100000000ull);
    CHECK(r.hw.sleeps >= 499 && r.hw.sleeps <= 501);   /* 2 ms slices */
    CHECK(fdw_logged(&r.hw, "Timeout waiting for bus"));
    /* the bus was reinitialised for the next transfer */
    CHECK(r.hw.ss_h == r.bus.acpi_config.ss_hcnt);
    rig_free(&r);
}

static void test_arbitration_lost_and_mask(void) {
    rig r;
    uint8_t out[2] = {1, 2};
    dwi2c_message m = {0x2C, out, 0, 2};

    /* a normal transfer leaves the controller's interrupts masked */
    rig_init(&r, 16, 16);
    rig_bringup(&r);
    CHECK(xfer(&r, &m, 1) == DWI2C_SUCCESS);
    CHECK(r.hw.intr_mask == 0);
    rig_free(&r);

    /* lost arbitration is retried (6 tries), then reported as not ready; any other abort fails at once */
    rig_init(&r, 16, 16);
    r.hw.nack_at = 0;
    r.hw.abort_src_value = DW_IC_TX_ARB_LOST;
    rig_bringup(&r);
    CHECK(xfer(&r, &m, 1) == DWI2C_NOT_READY);
    CHECK(r.hw.tar_writes == 6);   /* the first try and five retries */
    CHECK(r.bus.abort_source == DW_IC_TX_ARB_LOST);
    CHECK(r.hw.intr_mask == 0);
    rig_free(&r);
}

static void test_errors(void) {
    rig r;
    uint8_t in[8], out[2] = {1, 2};

    /* slave does not answer */
    rig_init(&r, 16, 16);
    r.hw.nack_at = 0;
    rig_bringup(&r);
    dwi2c_message m = {0x2C, out, 0, 2};
    CHECK(xfer(&r, &m, 1) == DWI2C_ERROR);
    CHECK(r.bus.abort_source == DW_IC_TX_ABRT_7B_ADDR_NOACK);
    CHECK(fdw_logged(&r.hw, "slave address not acknowledged"));
    CHECK(fdw_logged(&r.hw, "0x00000001 - aborting"));
    CHECK(r.hw.reg_enable == 0);
    CHECK(r.bus.receive_outstanding == 0);
    rig_free(&r);

    /* STOP before every message was written */
    rig_init(&r, 16, 16);
    r.hw.early_stop_at = 1;
    r.hw.cmds_per_step = 1;
    rig_bringup(&r);
    uint8_t big[40] = {0};
    m = (dwi2c_message){0x2C, big, 0, 40};
    CHECK(xfer(&r, &m, 1) == DWI2C_ERROR);
    CHECK(r.bus.message_error == -1);
    rig_free(&r);

    /* the controller claims more received bytes than were requested: not trusted, no overrun */
    rig_init(&r, 16, 16);
    r.hw.rxflr_lie = true;
    rig_bringup(&r);
    memset(in, 0xEE, sizeof(in));
    m = (dwi2c_message){0x2C, in, I2C_M_RD, 4};
    CHECK(xfer(&r, &m, 1) == DWI2C_ERROR);
    CHECK(in[4] == 0xEE && in[7] == 0xEE);
    rig_free(&r);

    /* the bus never becomes idle */
    rig_init(&r, 16, 16);
    rig_bringup(&r);
    r.hw.busy_left = 0xFFFFFFFFu;
    m = (dwi2c_message){0x2C, out, 0, 2};
    uint64_t t0 = r.hw.now;
    CHECK(xfer(&r, &m, 1) == DWI2C_BUSY);
    CHECK(r.hw.now - t0 < 4000000000ull);
    CHECK(fdw_logged(&r.hw, "not to be busy"));
    CHECK(r.hw.cmd_n == 0);
    rig_free(&r);

    /* it becomes idle after a few polls */
    rig_init(&r, 16, 16);
    rig_bringup(&r);
    r.hw.busy_left = 9;
    CHECK(xfer(&r, &m, 1) == DWI2C_SUCCESS);
    rig_free(&r);

    /* STOP_DET while the master is still ACTIVE: a short activity is waited out, no recovery */
    rig_init(&r, 16, 16);
    rig_bringup(&r);
    r.hw.master_busy_left = 5;
    CHECK(xfer(&r, &m, 1) == DWI2C_SUCCESS);
    CHECK(!fdw_logged(&r.hw, "active after transfer"));
    CHECK(r.hw.en_status == 0);
    rig_free(&r);

    /* ... a master that stays active for 20 ms is recovered: logged, controller re-initialised and disabled */
    rig_init(&r, 16, 16);
    rig_bringup(&r);
    r.hw.master_busy_left = 0xFFFFFFFFu;
    t0 = r.hw.now;
    CHECK(xfer(&r, &m, 1) == DWI2C_SUCCESS);
    CHECK(fdw_logged(&r.hw, "active after transfer, recovering"));
    CHECK(r.hw.now - t0 >= 18000000ull);
    CHECK(r.hw.en_status == 0);
    CHECK(r.hw.con == r.bus.bus_config);   /* dwi2c_init_bus() wrote the configuration again */
    rig_free(&r);

    /* asleep: refused without touching the controller */
    rig_init(&r, 16, 16);
    rig_bringup(&r);
    r.bus.awake = false;
    size_t before = r.hw.trace_n;
    CHECK(xfer(&r, &m, 1) == DWI2C_BUSY);
    CHECK(r.hw.trace_n == before);
    rig_free(&r);

    /* the controller does not follow ENABLE */
    rig_init(&r, 16, 16);
    r.hw.enable_stuck = true;
    CHECK(dwi2c_toggle_bus_state(&r.bus, true) == DWI2C_TIMEOUT);
    CHECK(r.hw.now - 1000000000ull >= 250000000ull);
    CHECK(fdw_logged(&r.hw, "Timed out waiting for bus"));
    rig_free(&r);

    /* ... but may follow after a while */
    rig_init(&r, 16, 16);
    r.hw.enable_lag = 7;
    CHECK(dwi2c_toggle_bus_state(&r.bus, true) == DWI2C_SUCCESS);
    CHECK(r.hw.delays == 7);
    rig_free(&r);

    /* initialisation fails if the controller cannot be switched off */
    rig_init(&r, 16, 16);
    r.hw.en_status = 1;     /* it is on and stays on */
    r.hw.enable_stuck = true;
    CHECK(dwi2c_init_bus(&r.bus) == DWI2C_ERROR);
    rig_free(&r);
}

static void test_arguments(void) {
    rig r;
    rig_init(&r, 16, 16);
    rig_bringup(&r);
    uint8_t b[4] = {0};
    dwi2c_message ok[2] = {{0x2C, b, 0, 2}, {0x2C, b, I2C_M_RD, 2}};
    int n = 2;
    size_t before = r.hw.trace_n;

    CHECK(dwi2c_transfer(&r.bus, NULL, &n) == DWI2C_BAD_ARGUMENT);
    n = 0;
    CHECK(dwi2c_transfer(&r.bus, ok, &n) == DWI2C_BAD_ARGUMENT);
    n = -1;
    CHECK(dwi2c_transfer(&r.bus, ok, &n) == DWI2C_BAD_ARGUMENT);

    dwi2c_message zero[1] = {{0x2C, b, 0, 0}};
    n = 1;
    CHECK(dwi2c_transfer(&r.bus, zero, &n) == DWI2C_ERROR);

    dwi2c_message other[2] = {{0x2C, b, 0, 2}, {0x2D, b, 0, 2}};
    n = 2;
    CHECK(dwi2c_transfer(&r.bus, other, &n) == DWI2C_ERROR);

    dwi2c_message nobuf[2] = {{0x2C, b, 0, 2}, {0x2C, NULL, 0, 2}};
    n = 2;
    CHECK(dwi2c_transfer(&r.bus, nobuf, &n) == DWI2C_BAD_ARGUMENT);

    CHECK(r.hw.trace_n == before);   /* nothing reached the controller */
    rig_free(&r);
}

/* ---- interrupt handler details ---- */

static void test_interrupt_filter(void) {
    rig r;
    rig_init(&r, 16, 16);
    rig_bringup(&r);

    /* asleep: ignored */
    r.bus.awake = false;
    size_t n0 = r.hw.trace_n;
    dwi2c_handle_interrupt(&r.bus);
    CHECK(r.hw.trace_n == n0);
    r.bus.awake = true;

    /* controller disabled: only ENABLE is read */
    dwi2c_handle_interrupt(&r.bus);
    CHECK(r.hw.trace_n == n0 + 2);   /* ENABLE and the raw status were read, nothing was cleared */

    /* all ones (device gone): ignored without clearing anything */
    r.hw.reg_enable = 1;
    r.hw.latched = 0xFFFFFFFF;
    r.hw.intr_mask = 0xFFFFFFFF;
    r.hw.rx_tl = 0;
    n0 = r.hw.trace_n;
    dwi2c_handle_interrupt(&r.bus);
    int clears = 0;
    for (size_t i = n0; i < r.hw.trace_n; i++)
        if (r.hw.trace[i].k == 'R' && r.hw.trace[i].a >= DW_IC_CLR_INTR && r.hw.trace[i].a <= DW_IC_CLR_GEN_CALL) clears++;
    CHECK(clears == 0);
    CHECK(r.hw.latched == 0xFFFFFFFF);
    rig_free(&r);
}

static void test_mask_workaround(void) {
    /* AMD: the interrupt mask is rewritten after an interrupt that does not complete the transfer, and the
       bus is reinitialised for each transfer */
    rig r;
    rig_init(&r, 8, 8);
    r.hw.props.mask_quirk = true;
    rig_bringup(&r);
    CHECK(r.bus.access_intr_mask_workaround);
    uint8_t big[30] = {0};
    dwi2c_message m = {0x2C, big, 0, 30};
    size_t n0 = r.hw.trace_n;
    CHECK(xfer(&r, &m, 1) == DWI2C_SUCCESS);
    int mask_writes = 0, timing_writes = 0;
    for (size_t i = n0; i < r.hw.trace_n; i++) {
        if (r.hw.trace[i].k == 'W' && r.hw.trace[i].a == DW_IC_INTR_MASK) mask_writes++;
        if (r.hw.trace[i].k == 'W' && r.hw.trace[i].a == DW_IC_SS_SCL_HCNT) timing_writes++;
    }
    CHECK(timing_writes >= 1);
    CHECK(mask_writes > 4);
    rig_free(&r);
}

static void test_fifo_limits(void) {
    /* the TX FIFO is never overfilled and the RX side never gets more outstanding reads than it can hold */
    static const uint32_t depths[] = {2, 3, 8, 16, 32};
    for (unsigned a = 0; a < 5; a++) {
        for (unsigned b = 0; b < 5; b++) {
            rig r;
            rig_init(&r, depths[a], depths[b]);
            rig_bringup(&r);
            uint8_t out[20], in[70];
            memset(out, 0x55, sizeof(out));
            memset(in, 0, sizeof(in));
            dwi2c_message m[2] = {{0x2C, out, 0, 20}, {0x2C, in, I2C_M_RD, 70}};
            CHECK(xfer(&r, m, 2) == DWI2C_SUCCESS);
            CHECK(!(r.hw.latched & DW_IC_INTR_TX_OVER));
            CHECK(!(r.hw.latched & DW_IC_INTR_RX_OVER));
            CHECK(!(r.hw.latched & DW_IC_INTR_RX_UNDER));
            int ok = 1;
            for (unsigned i = 0; i < 70; i++) if (in[i] != fdw_pattern(&r.hw, i)) ok = 0;
            CHECK(ok);
            rig_free(&r);
        }
    }
}

int main(void) {
    test_timing();
    test_write_only();
    test_read();
    test_write_then_read();
    test_ten_bit();
    test_lost_wakeup();
    test_timeout();
    test_message_list_forgotten();
    test_arbitration_lost_and_mask();
    test_errors();
    test_arguments();
    test_interrupt_filter();
    test_mask_workaround();
    test_fifo_limits();
    printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
