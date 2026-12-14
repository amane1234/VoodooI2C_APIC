// Differential and robustness tests for the C ACPI resource parser. The reference is the original C++ parser
// (ACPIReference.hpp). On a well-formed buffer both must give the same result. The original read past the
// end of the buffer on truncated input; there the C version must stay inside (ASan, exact-size heap copies)
// and, where the original's answer does not depend on the bytes it should not have read, agree with it.
//
//   ParserDiff [cases] [seed]

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <vector>

#include "ACPIReference.hpp"
#include "VoodooI2CACPIResourcesParser.h"

namespace {

struct Rng {
    uint64_t s;
    uint32_t next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return static_cast<uint32_t>(s >> 11); }
    uint32_t below(uint32_t n) { return n ? next() % n : 0; }
    bool chance(uint32_t percent) { return below(100) < percent; }
};

typedef std::vector<uint8_t> Bytes;

void put16(Bytes& b, uint16_t v) { b.push_back(v & 0xFF); b.push_back(v >> 8); }
void put32(Bytes& b, uint32_t v) { put16(b, v & 0xFFFF); put16(b, v >> 16); }

// I2cSerialBusV2 resource descriptor
Bytes i2c_descriptor(uint16_t address, uint32_t speed, bool ten_bit, uint8_t flags, const char* source) {
    Bytes data;
    data.push_back(1);        // revision
    data.push_back(0);        // resource source index
    data.push_back(1);        // bus type: I2C
    data.push_back(flags);
    put16(data, ten_bit ? 1 : 0);
    data.push_back(1);        // type specific revision
    put16(data, 6);           // type specific data length
    put32(data, speed);
    put16(data, address);
    for (const char* c = source; *c; c++) data.push_back(static_cast<uint8_t>(*c));
    data.push_back(0);
    Bytes out;
    out.push_back(0x8E);
    put16(out, static_cast<uint16_t>(data.size()));
    out.insert(out.end(), data.begin(), data.end());
    return out;
}

// GpioInt (type 0) or GpioIo (type 1) descriptor with one pin
Bytes gpio_descriptor(uint8_t type, uint16_t pin, uint8_t general_flags, uint8_t int_flags, uint8_t pin_config) {
    const char* source = "\\_SB.PCI0.GPI0";
    const uint16_t header = 23;
    Bytes data;                           // everything after the 3 byte tag + length
    data.push_back(1);                    // revision (+3)
    data.push_back(type);                 // +4
    data.push_back(general_flags);        // +5
    data.push_back(0);                    // +6
    data.push_back(int_flags);            // +7
    data.push_back(0);                    // +8
    data.push_back(pin_config);           // +9
    put16(data, 0);                       // drive strength +10
    put16(data, 0);                       // debounce +12
    put16(data, header);                  // pin table offset +14
    data.push_back(0);                    // resource source index +16
    put16(data, static_cast<uint16_t>(header + 2));          // resource source name offset +17
    put16(data, static_cast<uint16_t>(header + 2 + strlen(source) + 1)); // vendor data offset +19
    put16(data, 0);                       // vendor data length +21
    put16(data, pin);                     // pin table at +23
    for (const char* c = source; *c; c++) data.push_back(static_cast<uint8_t>(*c));
    data.push_back(0);
    Bytes out;
    out.push_back(0x8C);
    put16(out, static_cast<uint16_t>(data.size()));
    out.insert(out.end(), data.begin(), data.end());
    return out;
}

Bytes interrupt_descriptor(uint32_t irq) {   // extended interrupt, a large resource the parser steps over
    Bytes data;
    data.push_back(0x01);
    data.push_back(1);
    put32(data, irq);
    Bytes out;
    out.push_back(0x89);
    put16(out, static_cast<uint16_t>(data.size()));
    out.insert(out.end(), data.begin(), data.end());
    return out;
}

Bytes end_tag() { return Bytes{0x79, 0x00}; }

void append(Bytes& a, const Bytes& b) { a.insert(a.end(), b.begin(), b.end()); }

struct Result {
    bool found_i2c, found_gpio_int, found_gpio_io;
    bool i2c_consumer, i2c_initiated, i2c_10bit;
    uint32_t speed;
    uint16_t address;
    bool gi_consumer, gi_level, gi_shared, gi_wake;
    uint8_t gi_polarity, gi_config;
    uint16_t gi_pin;
    int gi_irq;
    bool go_consumer, go_sharing;
    uint8_t go_restriction, go_config;
    uint16_t go_pin;
    bool operator==(const Result& o) const { return !memcmp(this, &o, sizeof(*this)); }
};

template <class P>
Result grab(const P& p) {
    Result r;
    memset(&r, 0, sizeof(r));
    r.found_i2c = p.found_i2c;
    r.found_gpio_int = p.found_gpio_interrupts;
    r.found_gpio_io = p.found_gpio_io;
    r.i2c_consumer = p.i2c_info.resource_consumer;
    r.i2c_initiated = p.i2c_info.device_initiated;
    r.i2c_10bit = p.i2c_info.address_mode_10Bit;
    r.speed = p.i2c_info.bus_speed;
    r.address = p.i2c_info.address;
    r.gi_consumer = p.gpio_interrupts.resource_consumer;
    r.gi_level = p.gpio_interrupts.level_interrupt;
    r.gi_shared = p.gpio_interrupts.shared_interrupt;
    r.gi_wake = p.gpio_interrupts.wake_interrupt;
    r.gi_polarity = p.gpio_interrupts.interrupt_polarity;
    r.gi_config = p.gpio_interrupts.pin_config;
    r.gi_pin = p.gpio_interrupts.pin_number;
    r.gi_irq = p.gpio_interrupts.irq_type;
    r.go_consumer = p.gpio_io.resource_consumer;
    r.go_sharing = p.gpio_io.sharing;
    r.go_restriction = p.gpio_io.io_restriction;
    r.go_config = p.gpio_io.pin_config;
    r.go_pin = p.gpio_io.pin_number;
    return r;
}

Result run_c(const Bytes& in) {
    // an exact-size heap copy, so ASan sees any access outside the buffer
    uint8_t* copy = static_cast<uint8_t*>(malloc(in.size() ? in.size() : 1));
    if (in.size())
        memcpy(copy, in.data(), in.size());
    VoodooI2CACPIResourcesParser p;
    vi2c_acpi_init(&p);
    vi2c_acpi_parse(&p, copy, static_cast<uint32_t>(in.size()));
    free(copy);
    return grab(p);
}

Result run_ref(const Bytes& in, uint8_t pad) {
    Bytes padded = in;
    padded.insert(padded.end(), 70000, pad);   // what the original may read beyond the buffer (a 16-bit pin offset reaches 64 KiB)
    ref::VoodooI2CACPIResourcesParser p;
    memset(&p, 0, sizeof(p));
    p.found_gpio_interrupts = false;
    p.found_i2c = false;
    p.parseACPIResources(padded.data(), 0, static_cast<uint32_t>(in.size()));
    return grab(p);
}

// true if the original's answer is the same whatever lies beyond the buffer, i.e. it did not depend on bytes it should not read
bool ref_stable(const Bytes& in, Result* out) {
    Result a = run_ref(in, 0x00), b = run_ref(in, 0xFF), c = run_ref(in, 0xA5), d = run_ref(in, 0x3C);
    *out = a;
    return a == b && a == c && a == d;
}

// The buffers on which the original and the C parser are required to agree: only large descriptors, the fields
// of each inside the descriptor (or the buffer ends first), an End Tag only as the very last two bytes. The C
// parser deliberately differs elsewhere (small resources are skipped by their length, fields may not reach into
// the next descriptor); test_new_semantics() pins those down.
bool shared_domain(const Bytes& b) {
    const uint64_t size = b.size();
    uint64_t off = 0;
    while (off < size) {
        const uint8_t op = b[off];
        if (!(op & 0x80))
            return op == 0x79 && off + 2 == size;
        if (size - off < 3)
            return true;
        const uint64_t len = b[off + 1] | (b[off + 2] << 8);
        const uint64_t end = off + 3 + len > size ? size : off + 3 + len;
        if (op == 0x8e && end != size && end < off + 18)
            return false;
        if (op == 0x8c && end != size) {
            if (end < off + 16)
                return false;
            const uint64_t pin = b[off + 14] | (b[off + 15] << 8);
            if (off + pin + 2 > end)
                return false;
        }
        off += len + 3;
    }
    return true;
}

Bytes generate(Rng& rng) {
    Bytes b;
    int n = static_cast<int>(rng.below(6));
    for (int i = 0; i < n; i++) {
        switch (rng.below(7)) {
            case 0: append(b, i2c_descriptor(static_cast<uint16_t>(rng.below(0x400)), rng.next(), rng.chance(30), static_cast<uint8_t>(rng.next()), "\\_SB.PCI0.I2C1")); break;
            case 1: append(b, gpio_descriptor(0, static_cast<uint16_t>(rng.chance(5) ? 0xFFFF : rng.below(300)), static_cast<uint8_t>(rng.next()), static_cast<uint8_t>(rng.next()), static_cast<uint8_t>(rng.next()))); break;
            case 2: append(b, gpio_descriptor(1, static_cast<uint16_t>(rng.below(300)), static_cast<uint8_t>(rng.next()), static_cast<uint8_t>(rng.next()), static_cast<uint8_t>(rng.next()))); break;
            case 3: append(b, interrupt_descriptor(rng.next())); break;
            case 4: { Bytes spi = i2c_descriptor(1, 2, false, 3, "x"); spi[5] = static_cast<uint8_t>(2 + rng.below(3)); append(b, spi); break; }
            case 5: append(b, end_tag()); break;
            default: { int g = static_cast<int>(rng.below(12)); for (int k = 0; k < g; k++) b.push_back(static_cast<uint8_t>(rng.next())); break; }
        }
    }
    // damage: bit flips, truncation, appended garbage
    if (rng.chance(30) && !b.empty()) b[rng.below(static_cast<uint32_t>(b.size()))] ^= static_cast<uint8_t>(1u << rng.below(8));
    if (rng.chance(25) && !b.empty()) b.resize(rng.below(static_cast<uint32_t>(b.size()) + 1));
    if (rng.chance(10)) { int g = static_cast<int>(rng.below(40)); for (int k = 0; k < g; k++) b.push_back(static_cast<uint8_t>(rng.next())); }
    if (rng.chance(5)) { b.assign(rng.below(80), 0); for (uint8_t& x : b) x = static_cast<uint8_t>(rng.next()); }
    return b;
}

int failures = 0;
#define CHECK(c) do { if (!(c)) { failures++; fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #c); } } while (0)

void test_known_buffers() {
    // a typical touchpad _CRS: I2C slave at 0x2C, 400 kHz, GpioInt on pin 0x2A active low edge, end tag
    Bytes crs = i2c_descriptor(0x2C, 400000, false, 0, "\\_SB.PCI0.I2C1");
    append(crs, gpio_descriptor(0, 0x2A, 0, 0x04 /* edge, active low */, 1));
    append(crs, end_tag());
    Result r = run_c(crs);
    CHECK(r.found_i2c && r.address == 0x2C && r.speed == 400000 && !r.i2c_10bit);
    CHECK(r.found_gpio_int && r.gi_pin == 0x2A);
    CHECK(!r.found_gpio_io);
    Result expected;
    CHECK(ref_stable(crs, &expected) && expected == r);
    CHECK(r.gi_polarity == 2 && r.gi_level);   // flags 0x04: polarity bits 2, bit 0 clear means level

    // 10-bit address, consumer flag, device initiated
    Bytes ten = i2c_descriptor(0x1A5, 100000, true, 3, "I2C2");
    r = run_c(ten);
    CHECK(r.found_i2c && r.i2c_10bit && r.i2c_consumer && r.i2c_initiated && r.address == 0x1A5);

    // level interrupt (flag bit 0 clear means level): polarity 0 high, 1 low, 2 and 3 low
    const int level_expected[4] = {IRQ_TYPE_LEVEL_HIGH, IRQ_TYPE_LEVEL_LOW, IRQ_TYPE_LEVEL_LOW, IRQ_TYPE_LEVEL_LOW};
    const int edge_expected[4] = {IRQ_TYPE_EDGE_RISING, IRQ_TYPE_EDGE_FALLING, IRQ_TYPE_EDGE_BOTH, IRQ_TYPE_EDGE_FALLING};
    for (int pol = 0; pol < 4; pol++) {
        r = run_c(gpio_descriptor(0, 5, 0, static_cast<uint8_t>(pol << 1), 0));
        CHECK(r.found_gpio_int && r.gi_level && r.gi_irq == level_expected[pol]);
        r = run_c(gpio_descriptor(0, 5, 0, static_cast<uint8_t>(1 | pol << 1), 0));
        CHECK(r.found_gpio_int && !r.gi_level && r.gi_irq == edge_expected[pol]);
    }

    // only the first GpioInt counts, GpioIo is recorded when it comes first, pin 0xFFFF is invalid
    Bytes two = gpio_descriptor(0, 7, 0, 1, 0);
    append(two, gpio_descriptor(0, 9, 0, 1, 0));
    CHECK(run_c(two).gi_pin == 7);
    Bytes io = gpio_descriptor(1, 11, 1, 0x0B, 3);
    append(io, gpio_descriptor(0, 9, 0, 1, 0));
    r = run_c(io);
    CHECK(r.found_gpio_io && r.go_pin == 11 && r.go_consumer && r.go_sharing && r.go_restriction == 3 && r.go_config == 3);
    CHECK(r.found_gpio_int && r.gi_pin == 9);
    CHECK(!run_c(gpio_descriptor(0, 0xFFFF, 0, 1, 0)).found_gpio_int);
    // a GpioIo behind a GpioInt is recorded too
    Bytes int_io = gpio_descriptor(0, 9, 0, 1, 0);
    append(int_io, gpio_descriptor(1, 11, 1, 0x0B, 3));
    r = run_c(int_io);
    CHECK(r.found_gpio_int && r.gi_pin == 9 && r.found_gpio_io && r.go_pin == 11);

    // SPI is not I2C; the first I2C descriptor wins
    Bytes spi = i2c_descriptor(1, 2, false, 0, "x");
    spi[5] = 2;
    Bytes mixed = spi;
    append(mixed, i2c_descriptor(0x10, 1000, false, 0, "a"));
    append(mixed, i2c_descriptor(0x20, 2000, false, 0, "b"));
    r = run_c(mixed);
    CHECK(r.found_i2c && r.address == 0x10);

    // nothing
    r = run_c(Bytes());
    CHECK(!r.found_i2c && !r.found_gpio_int && !r.found_gpio_io);
}

void test_truncation() {
    // every prefix of a valid buffer, in an exact-size heap copy: nothing outside is touched
    Bytes crs = i2c_descriptor(0x2C, 400000, false, 0, "\\_SB.PCI0.I2C1");
    append(crs, gpio_descriptor(0, 0x2A, 0, 0x04, 1));
    append(crs, gpio_descriptor(1, 0x2B, 0, 0x04, 1));
    append(crs, end_tag());
    for (size_t n = 0; n <= crs.size(); n++) {
        Bytes prefix(crs.begin(), crs.begin() + n);
        (void) run_c(prefix);
    }
    // a pin table offset far outside the buffer
    Bytes g = gpio_descriptor(0, 5, 0, 1, 0);
    g[14] = 0xFF;   // pin table offset 0xFFFF
    g[15] = 0xFF;
    CHECK(!run_c(g).found_gpio_int);
    // and a length that jumps back near the 32-bit limit does not wrap
    Bytes huge = {0x00, 0xFF, 0xFF};
    huge.resize(70000, 0);
    (void) run_c(huge);
}

void test_many_small_descriptors() {
    // 90000 descriptors of 3 bytes: the C++ version recursed once per descriptor
    Bytes b(270000, 0);
    append(b, i2c_descriptor(0x33, 1, false, 0, "z"));
    Result r = run_c(b);
    CHECK(r.found_i2c && r.address == 0x33);
}

// Behaviour that differs from the original on purpose
void test_new_semantics() {
    // A small resource (IRQ, tag 0x23 + 3 data bytes; I/O port, tag 0x47 + 7) before the I2C descriptor: the
    // original read it as a large descriptor with a 16-bit length and lost its place
    Bytes crs{0x23, 0x00, 0x04, 0x18};
    append(crs, Bytes{0x47, 0x01, 0x60, 0x00, 0x60, 0x00, 0x01, 0x04});
    append(crs, i2c_descriptor(0x2C, 400000, false, 0, "\\_SB.PCI0.I2C1"));
    append(crs, gpio_descriptor(0, 0x2A, 0, 0x04, 1));
    append(crs, end_tag());
    Result r = run_c(crs);
    CHECK(r.found_i2c && r.address == 0x2C && r.speed == 400000);
    CHECK(r.found_gpio_int && r.gi_pin == 0x2A);

    // nothing behind the End Tag counts
    Bytes tail = end_tag();
    append(tail, i2c_descriptor(0x2C, 400000, false, 0, "I2C1"));
    r = run_c(tail);
    CHECK(!r.found_i2c);

    // an End Tag with its checksum byte missing, and a small descriptor cut short, end the walk without a read past the end
    r = run_c(Bytes{0x79});
    CHECK(!r.found_i2c);
    r = run_c(Bytes{0x47, 0x01});
    CHECK(!r.found_i2c);

    // an I2C descriptor whose length is too short for its address does not take the next descriptor's bytes
    Bytes shortlen = i2c_descriptor(0x2C, 400000, false, 0, "I2C1");
    shortlen[1] = 0x09;   // the length covers revision .. type specific revision only
    shortlen[2] = 0x00;
    r = run_c(shortlen);
    CHECK(!r.found_i2c);

    // a pin table that starts beyond the descriptor is ignored, even if the bytes exist in the buffer
    Bytes gp = gpio_descriptor(0, 0x2A, 0, 0x04, 1);
    gp.resize(gp.size() + 8, 0x11);
    r = run_c(gp);
    CHECK(r.found_gpio_int && r.gi_pin == 0x2A);
    gp[14] = static_cast<uint8_t>(gp.size() - 3);   // pin table offset past the end of the descriptor
    gp[15] = 0;
    r = run_c(gp);
    CHECK(!r.found_gpio_int);
}

} // namespace

int main(int argc, char** argv) {
    unsigned long total = argc > 1 ? strtoul(argv[1], nullptr, 10) : 40000;
    uint64_t seed = argc > 2 ? strtoull(argv[2], nullptr, 10) : 0x2545F4914F6CDD1Dull;
    Rng rng = {seed};

    test_known_buffers();
    test_truncation();
    test_new_semantics();
    test_many_small_descriptors();

    unsigned long compared = 0, skipped = 0, new_semantics = 0, found_i2c = 0, found_gpio = 0, found_io = 0;
    for (unsigned long i = 0; i < total; i++) {
        Bytes in = generate(rng);
        Result c = run_c(in);
        Result r;
        if (!shared_domain(in)) { new_semantics++; continue; }
        if (!ref_stable(in, &r)) { skipped++; continue; }
        compared++;
        if (!(c == r)) {
            failures++;
            fprintf(stderr, "case %lu (seed %llu), %zu bytes differ:\n  ", i, (unsigned long long) seed, in.size());
            for (uint8_t x : in) fprintf(stderr, "%02x ", x);
            fprintf(stderr, "\n  C: i2c %d@0x%x gpioint %d pin %u gpioio %d pin %u\n  ref: i2c %d@0x%x gpioint %d pin %u gpioio %d pin %u\n",
                    c.found_i2c, c.address, c.found_gpio_int, c.gi_pin, c.found_gpio_io, c.go_pin,
                    r.found_i2c, r.address, r.found_gpio_int, r.gi_pin, r.found_gpio_io, r.go_pin);
            break;
        }
        found_i2c += r.found_i2c;
        found_gpio += r.found_gpio_int;
        found_io += r.found_gpio_io;
    }
    printf("%lu buffers compared with the reference (%lu skipped: the original read past the end, %lu: new semantics), seed %llu\n",
           compared, skipped, new_semantics, (unsigned long long) seed);
    printf("  with an I2C slave %lu, with a GpioInt %lu, with a GpioIo %lu\n", found_i2c, found_gpio, found_io);
    if (total >= 10000 && (compared < total / 5 || !found_i2c || !found_gpio || !found_io)) {
        fprintf(stderr, "generator did not reach the interesting cases\n");
        failures++;
    }
    printf("%s\n", failures ? "FAILED" : "all parser checks passed");
    return failures ? 1 : 0;
}
