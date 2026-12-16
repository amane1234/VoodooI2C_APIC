// libFuzzer target: random controller configuration, faults and message lists against the Rust core on the
// simulated controller. The message buffers are exact-size heap allocations so ASan reports any write
// outside what a message asked for, whatever the (possibly lying) controller does. With an honest
// controller the transfer must succeed and move exactly the right bytes.

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "FakeDW.h"

#define REQUIRE(c) do { if (!(c)) __builtin_trap(); } while (0)

static fdw hw;
static const uint32_t depths[] = {2, 3, 4, 8, 16, 32, 64};

int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
    if (size < 8)
        return 0;
    fdw_init(&hw, depths[data[0] % 7], depths[data[1] % 7]);
    hw.cmds_per_step = 1 + data[2] % 8;
    hw.irq_mode = (data[3] & 1) ? 1 : 0;
    hw.rxflr_lie = data[3] & 2;
    hw.props.mask_quirk = data[3] & 4;
    hw.enable_lag = (data[3] >> 3) & 3;
    hw.nack_at = data[4] == 0xFF ? -1 : (int) (data[4] % 64);
    hw.early_stop_at = data[5] == 0xFF ? -1 : (int) (data[5] % 64);
    hw.props.clk_rate_hz = 1000u * (1000u + data[6] * 1000u);
    hw.props.sda_fall_ns = data[7];
    hw.gone_after = (data[3] & 0x80) ? 30 + data[7] : 0;
    const bool honest = hw.nack_at < 0 && hw.early_stop_at < 0 && !hw.rxflr_lie && !hw.gone_after;

    dwi2c_bus bus;
    fdw_attach_core(&hw, &bus);
    dwi2c_result cr, ir;
    fdw_core_bringup(&hw, &bus, &cr, &ir);
    REQUIRE(cr == DWI2C_SUCCESS && ir == DWI2C_SUCCESS);

    size_t pos = 8;
    int n = 0;
    dwi2c_message msgs[4];
    uint8_t* expect[4] = {0};
    uint8_t* bufs[4] = {0};
    const uint16_t address = 0x2C;
    while (n < 4 && pos + 2 <= size) {
        uint8_t flags = data[pos++];
        uint16_t length = (uint16_t) (1 + data[pos++] % 80);
        msgs[n].address = address;
        msgs[n].flags = (flags & 1) ? I2C_M_RD : 0;
        if (n == 0 && (flags & 2))
            msgs[n].flags |= I2C_M_TEN;
        msgs[n].length = length;
        bufs[n] = (uint8_t*) malloc(length);
        expect[n] = (uint8_t*) malloc(length);
        for (uint16_t i = 0; i < length; i++) {
            uint8_t b = pos < size ? data[pos++] : (uint8_t) i;
            bufs[n][i] = (msgs[n].flags & I2C_M_RD) ? 0xEE : b;
            expect[n][i] = b;
        }
        msgs[n].buffer = bufs[n];
        n++;
    }
    if (n) {
        int number = n;
        dwi2c_result ret = dwi2c_transfer(&bus, msgs, &number);
        if (honest) {
            REQUIRE(ret == DWI2C_SUCCESS);
            /* writes arrive on the wire as sent, reads carry the slave's byte sequence */
            int cmd = 0;
            unsigned reads = 0;
            for (int m = 0; m < n; m++) {
                for (uint16_t i = 0; i < msgs[m].length; i++, cmd++) {
                    REQUIRE(cmd < hw.cmd_n);
                    if (msgs[m].flags & I2C_M_RD) {
                        REQUIRE((hw.cmd_log[cmd] & 0x100) != 0);
                        REQUIRE(bufs[m][i] == fdw_pattern(&hw, reads));
                        reads++;
                    } else {
                        REQUIRE((hw.cmd_log[cmd] & 0xFF) == expect[m][i]);
                    }
                    REQUIRE(((hw.cmd_log[cmd] & 0x200) != 0) == (m == n - 1 && i == msgs[m].length - 1));
                    REQUIRE(((hw.cmd_log[cmd] & 0x400) != 0) == (m > 0 && i == 0));
                }
            }
            REQUIRE(cmd == hw.cmd_n);
            REQUIRE(!(hw.latched & (DW_IC_INTR_TX_OVER | DW_IC_INTR_RX_OVER | DW_IC_INTR_RX_UNDER)));
        }
        (void) ret;
    }
    for (int i = 0; i < n; i++) {
        free(bufs[i]);
        free(expect[i]);
    }
    return 0;
}
