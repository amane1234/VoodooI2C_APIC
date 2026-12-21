// Differential test: the Rust core (dw.rs) and the original C++ engine (DWReference.hpp) run the same
// randomly generated scenarios on identical simulated controllers. Every register access, delay, sleep,
// wakeup and log line must be the same, in the same order, and so must the results, the data and the final
// driver state.
//
//   DWDiff [scenarios] [seed]

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <vector>

#include "DWReference.hpp"

namespace {

struct Rng {
    uint64_t s;
    uint32_t next() {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        return static_cast<uint32_t>(s >> 11);
    }
    uint32_t below(uint32_t n) { return n ? next() % n : 0; }
    bool chance(uint32_t percent) { return below(100) < percent; }
};

struct Msg {
    uint16_t address;
    uint16_t flags;
    uint16_t length;
    bool null_buffer;
    std::vector<uint8_t> payload;   // initial buffer contents
};

const int kNoOverride = -100;

struct Scenario {
    uint32_t tx_depth, rx_depth;
    unsigned cmds_per_step;
    int irq_mode;
    unsigned enable_lag;
    bool enable_stuck;
    unsigned busy_polls;
    unsigned master_busy;
    int nack_at, early_stop_at;
    bool rxflr_lie;
    unsigned gone_after;
    uint32_t comp_version;
    dwi2c_props props;
    bool acpi_sscn, acpi_fmcn, acpi_fmcn_sda;
    uint32_t sscn[2], fmcn[3];
    bool awake;
    bool bringup;
    std::vector<Msg> msgs;
    int number_override;   // kNoOverride: msgs.size()
};

Scenario generate(Rng& rng) {
    static const uint32_t depths[] = {2, 4, 8, 16, 32};
    Scenario s = {};
    s.tx_depth = depths[rng.below(5)];
    s.rx_depth = depths[rng.below(5)];
    s.cmds_per_step = 1 + rng.below(8);
    uint32_t m = rng.below(100);
    s.irq_mode = m < 3 ? 2 : (m < 50 ? 1 : 0);
    s.enable_lag = rng.below(4);
    s.enable_stuck = rng.chance(2);
    s.busy_polls = rng.chance(8) ? 1 + rng.below(12) : (rng.chance(2) ? 0xFFFFFFFFu : 0);
    s.master_busy = rng.chance(6) ? (rng.chance(50) ? 0xFFFFFFFFu : 1 + rng.below(30)) : 0;
    s.nack_at = rng.chance(12) ? static_cast<int>(rng.below(24)) : -1;
    s.early_stop_at = rng.chance(5) ? static_cast<int>(1 + rng.below(12)) : -1;
    s.rxflr_lie = rng.chance(4);
    s.gone_after = rng.chance(5) ? 20 + rng.below(400) : 0;
    s.comp_version = rng.chance(85) ? DW_IC_SDA_HOLD_MIN_VERS : 0x3130302A;
    s.props.clk_rate_hz = rng.chance(2) ? rng.below(1000) : 1000 * (10000 + rng.below(300000));
    s.props.sda_hold = rng.chance(20) ? rng.below(0x40000) : 0;
    s.props.sda_hold_ns = rng.chance(50) ? rng.below(800) : 0;
    s.props.sda_fall_ns = rng.chance(40) ? rng.below(500) : 0;
    s.props.scl_fall_ns = rng.chance(40) ? rng.below(500) : 0;
    s.props.ss_hcnt = rng.chance(25) ? rng.below(1000) : 0;
    s.props.ss_lcnt = rng.chance(25) ? rng.below(1000) : 0;
    s.props.fs_hcnt = rng.chance(25) ? rng.below(1000) : 0;
    s.props.fs_lcnt = rng.chance(25) ? rng.below(1000) : 0;
    s.props.mask_quirk = rng.chance(20);
    s.props.standard_mode = false;   // the original only knew fast mode; dw_unit covers standard mode
    s.acpi_sscn = rng.chance(30);
    s.acpi_fmcn = rng.chance(30);
    s.acpi_fmcn_sda = rng.chance(50);
    for (uint32_t& v : s.sscn) v = rng.chance(20) ? 0 : rng.below(900);
    for (uint32_t& v : s.fmcn) v = rng.chance(20) ? 0 : rng.below(900);
    s.awake = !rng.chance(3);
    s.bringup = !rng.chance(3);
    s.number_override = kNoOverride;

    int n = 1 + static_cast<int>(rng.below(4));
    uint16_t address = static_cast<uint16_t>(rng.chance(15) ? 0x3FF - rng.below(8) : 0x10 + rng.below(0x60));
    bool ten = rng.chance(15);
    for (int i = 0; i < n; i++) {
        Msg msg;
        msg.address = address;
        msg.flags = static_cast<uint16_t>((rng.chance(50) ? I2C_M_RD : 0) | (ten && i == 0 ? I2C_M_TEN : 0));
        uint32_t len = rng.chance(60) ? 1 + rng.below(6) : 1 + rng.below(90);
        msg.length = static_cast<uint16_t>(len);
        msg.null_buffer = false;
        msg.payload.assign(len, 0xEE);
        for (uint8_t& b : msg.payload) b = static_cast<uint8_t>(rng.next());
        s.msgs.push_back(msg);
    }
    if (rng.chance(3)) s.msgs[rng.below(n)].address ^= 1;
    if (rng.chance(2)) s.msgs[rng.below(n)].length = 0;
    if (rng.chance(2)) s.msgs[rng.below(n)].null_buffer = true;
    if (rng.chance(2)) s.number_override = static_cast<int>(rng.below(3)) - 1;
    return s;
}

void configure(fdw& f, const Scenario& s) {
    fdw_init(&f, s.tx_depth, s.rx_depth);
    f.cmds_per_step = s.cmds_per_step;
    f.irq_mode = s.irq_mode;
    f.enable_lag = s.enable_lag;
    f.enable_stuck = s.enable_stuck;
    f.busy_left = 0;
    f.nack_at = s.nack_at;
    f.early_stop_at = s.early_stop_at;
    f.rxflr_lie = s.rxflr_lie;
    f.gone_after = s.gone_after;
    f.comp_version = s.comp_version;
    f.props = s.props;
    f.acpi_sscn = s.acpi_sscn;
    f.acpi_fmcn = s.acpi_fmcn;
    f.acpi_fmcn_sda = s.acpi_fmcn_sda;
    memcpy(f.sscn, s.sscn, sizeof(f.sscn));
    memcpy(f.fmcn, s.fmcn, sizeof(f.fmcn));
}

struct Outcome {
    int config_result = -1, init_result = -1, ret = -1;
    std::vector<std::vector<uint8_t>> buffers;
    uint32_t state[16];
    uint32_t config[8];
    uint64_t end_time;
};

// storage for the messages of one run
struct Run {
    std::vector<std::vector<uint8_t>> buffers;
    std::vector<dwi2c_message> messages;
    int number;
    explicit Run(const Scenario& s) {
        for (const Msg& m : s.msgs) buffers.push_back(m.payload);
        for (size_t i = 0; i < s.msgs.size(); i++) {
            dwi2c_message msg;
            msg.address = s.msgs[i].address;
            msg.flags = s.msgs[i].flags;
            msg.length = s.msgs[i].length;
            msg.buffer = s.msgs[i].null_buffer ? nullptr : buffers[i].data();
            messages.push_back(msg);
        }
        number = s.number_override == kNoOverride ? static_cast<int>(s.msgs.size()) : s.number_override;
    }
};

template <class Bus>
void capture(Outcome& o, const Bus& b, const fdw& f, Run& run) {
    o.buffers = run.buffers;
    o.state[0] = b.abort_source;
    o.state[1] = b.awake;
    o.state[2] = static_cast<uint32_t>(b.command_error);
    o.state[3] = __atomic_load_n(&b.command_complete, __ATOMIC_ACQUIRE);
    o.state[4] = static_cast<uint32_t>(b.message_error);
    o.state[5] = static_cast<uint32_t>(b.message_number);
    o.state[6] = static_cast<uint32_t>(b.message_read_index);
    o.state[7] = static_cast<uint32_t>(b.message_write_index);
    o.state[8] = b.receive_buffer_length;
    o.state[9] = b.receive_fifo_depth;
    o.state[10] = static_cast<uint32_t>(b.receive_outstanding);
    o.state[11] = b.status;
    o.state[12] = b.transaction_buffer_length;
    o.state[13] = b.transaction_fifo_depth;
    o.state[14] = b.access_intr_mask_workaround;
    o.state[15] = b.bus_config;
    o.config[0] = b.acpi_config.ss_hcnt;
    o.config[1] = b.acpi_config.ss_lcnt;
    o.config[2] = b.acpi_config.fs_hcnt;
    o.config[3] = b.acpi_config.fs_lcnt;
    o.config[4] = b.acpi_config.sda_hold;
    o.config[5] = f.reg_enable;
    o.config[6] = f.con;
    o.config[7] = f.tar;
    o.end_time = f.now;
}

Outcome run_core(fdw& f, const Scenario& s) {
    Outcome o;
    dwi2c_bus bus;
    fdw_attach_core(&f, &bus);
    dwi2c_result cr = DWI2C_SUCCESS, ir = DWI2C_SUCCESS;
    if (s.bringup)
        fdw_core_bringup(&f, &bus, &cr, &ir);
    f.busy_left = s.busy_polls;
    f.master_busy_left = s.master_busy;
    bus.awake = s.awake;
    Run run(s);
    o.config_result = cr;
    o.init_result = ir;
    o.ret = dwi2c_transfer(&bus, run.messages.data(), &run.number);
    capture(o, bus, f, run);
    return o;
}

Outcome run_ref(fdw& f, const Scenario& s) {
    Outcome o;
    g_ref_env = &f;
    RefDriver ref;
    ref.bus_device = VoodooI2CControllerBusDevice();
    ref.bus_device.awake = true;
    ref.bus_device.name = "bus";
    f.drv = &ref;
    f.isr = [](void* d) { static_cast<RefDriver*>(d)->handleInterrupt(); };
    f.is_complete = [](void* d) { return __atomic_load_n(&static_cast<RefDriver*>(d)->bus_device.command_complete, __ATOMIC_ACQUIRE); };
    int cr = 0, ir = 0;
    if (s.bringup) {
        cr = ref.getBusConfig();
        ref.bus_device.bus_config = DW_IC_CON_MASTER | DW_IC_CON_SLAVE_DISABLE | DW_IC_CON_RESTART_EN | DW_IC_CON_SPEED_FAST;
        ir = ref.initialiseBus();
    }
    f.busy_left = s.busy_polls;
    f.master_busy_left = s.master_busy;
    ref.bus_device.awake = s.awake;
    Run run(s);
    o.config_result = cr;
    o.init_result = ir;
    o.ret = ref.transferI2CGated(reinterpret_cast<VoodooI2CControllerBusMessage*>(run.messages.data()), &run.number);
    capture(o, ref.bus_device, f, run);
    return o;
}

bool same_trace(const fdw& a, const fdw& b, const char** why, size_t* at) {
    if (a.trace_overflow || b.trace_overflow) { *why = "trace overflow"; *at = 0; return false; }
    size_t n = a.trace_n < b.trace_n ? a.trace_n : b.trace_n;
    for (size_t i = 0; i < n; i++) {
        if (a.trace[i].k != b.trace[i].k || a.trace[i].a != b.trace[i].a || a.trace[i].b != b.trace[i].b) {
            *why = "event differs";
            *at = i;
            return false;
        }
    }
    if (a.trace_n != b.trace_n) { *why = "length differs"; *at = n; return false; }
    return true;
}

void dump(const char* name, const fdw& f, size_t at) {
    fprintf(stderr, "  %s trace (%zu events), around %zu:\n", name, f.trace_n, at);
    size_t from = at > 6 ? at - 6 : 0;
    for (size_t i = from; i < f.trace_n && i < at + 4; i++)
        fprintf(stderr, "    [%zu] %c 0x%x 0x%x\n", i, f.trace[i].k, f.trace[i].a, f.trace[i].b);
}

} // namespace

int main(int argc, char** argv) {
    unsigned long total = argc > 1 ? strtoul(argv[1], nullptr, 10) : 20000;
    uint64_t seed = argc > 2 ? strtoull(argv[2], nullptr, 10) : 0x9E3779B97F4A7C15ull;
    Rng rng = {seed ? seed : 1};
    fdw core_hw = {}, ref_hw = {};

    unsigned long by_result[6] = {};
    unsigned long timeouts = 0, aborts = 0, msg_errors = 0, immediate = 0, reads = 0, writes = 0, tens = 0;
    for (unsigned long i = 0; i < total; i++) {
        Scenario s = generate(rng);
        configure(core_hw, s);
        configure(ref_hw, s);
        Outcome a = run_core(core_hw, s);
        Outcome b = run_ref(ref_hw, s);

        const char* why = nullptr;
        size_t at = 0;
        bool ok = same_trace(core_hw, ref_hw, &why, &at);
        if (ok && (a.config_result != b.config_result || a.init_result != b.init_result || a.ret != b.ret))
            { ok = false; why = "results differ"; }
        if (ok && (memcmp(a.state, b.state, sizeof(a.state)) || memcmp(a.config, b.config, sizeof(a.config)) || a.end_time != b.end_time))
            { ok = false; why = "state differs"; }
        if (ok && a.buffers != b.buffers)
            { ok = false; why = "data differs"; }
        if (!ok) {
            fprintf(stderr, "scenario %lu (seed %llu): %s\n", i, (unsigned long long) seed, why);
            fprintf(stderr, "  core: config %d init %d ret %d, ref: config %d init %d ret %d\n", a.config_result, a.init_result, a.ret, b.config_result, b.init_result, b.ret);
            dump("core", core_hw, at);
            dump("reference", ref_hw, at);
            return 1;
        }
        by_result[a.ret < 6 && a.ret >= 0 ? a.ret : 0]++;
        if (a.ret == DWI2C_TIMEOUT) timeouts++;
        if (core_hw.log_n && fdw_logged(&core_hw, "aborting")) aborts++;
        if (a.state[4]) msg_errors++;
        if (s.irq_mode == 1 && a.ret == DWI2C_SUCCESS) immediate++;
        for (const Msg& m : s.msgs) { if (m.flags & I2C_M_RD) reads++; else writes++; if (m.flags & I2C_M_TEN) tens++; }
    }
    fdw_free(&core_hw);
    fdw_free(&ref_hw);
    printf("%lu scenarios identical to the reference (seed %llu)\n", total, (unsigned long long) seed);
    printf("  results: success %lu, error %lu, bad argument %lu, busy %lu, timeout %lu, not ready %lu\n",
           by_result[0], by_result[1], by_result[2], by_result[3], by_result[4], by_result[5]);
    printf("  coverage: %lu aborts, %lu message errors, %lu lost-wakeup runs, %lu read msgs, %lu write msgs, %lu 10-bit\n",
           aborts, msg_errors, immediate, reads, writes, tens);
    // the generator must actually reach the interesting paths
    if (total >= 5000 && (!timeouts || !aborts || !msg_errors || !immediate || !by_result[3] || !by_result[2] || !tens)) {
        fprintf(stderr, "scenario generator missed a code path\n");
        return 1;
    }
    return 0;
}
