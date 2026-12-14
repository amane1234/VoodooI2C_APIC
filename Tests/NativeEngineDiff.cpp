// Differential test of VoodooI2CNativeEngineCore (Rust) against VoodooI2CNativeEngine::handleInterruptReport() as it
// was (NativeEngineReference.hpp): random events (stylus first or not, missing transducers, palms, buttons, the
// full range of the 16-bit values and of the contact count) must give the same VoodooInputEvent, the same decision
// whether anything is sent and the same number of Force Click questions.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <vector>

#include "../Multitouch Support/Native/VoodooI2CNativeEngineCore.h"
#include "NativeEngineReference.hpp"

static unsigned long long checks = 0, failures = 0;

#define CHECK(cond, ...) do { checks++; if (!(cond)) { failures++; if (failures < 20) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static uint64_t rng_state = 0x2545F4914F6CDD1Dull;
static uint32_t rnd() {
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 7;
    rng_state ^= rng_state << 17;
    return (uint32_t) (rng_state >> 16);
}

static uint16_t value16() {
    static const uint16_t edge[] = {0, 1, 2, 3, 127, 128, 254, 255, 256, 257, 511, 512, 1000, 32767, 32768, 65534, 65535};
    switch (rnd() % 4) {
        case 0: return edge[rnd() % (sizeof(edge) / sizeof(edge[0]))];
        case 1: return (uint16_t) (rnd() % 4000);
        default: return (uint16_t) rnd();
    }
}

struct Ctx {
    unsigned asks = 0;
    bool answer = false;
};

static bool ask(void* c) {
    Ctx* ctx = (Ctx*) c;
    ctx->asks++;
    return ctx->answer;
}

static ref::Transducer* random_transducer(bool allow_stylus) {
    auto* t = new ref::Transducer();
    unsigned k = rnd() % 10;
    t->type = (allow_stylus && k < 2) ? ref::kDigitiserTransducerStylus : (k == 9 ? ref::kDigitiserTransducerPuck : ref::kDigitiserTransducerFinger);
    t->physical_button.current = (rnd() % 3 == 0) ? value16() : 0;
    t->confidence.current = (rnd() % 5 == 0) ? 0 : value16() | 1;
    t->tip_switch.current = (rnd() % 4 == 0) ? 0 : value16();
    t->tip_pressure.current = value16();
    t->tip_pressure.last = value16();
    t->x.current = value16(); t->x.last = value16();
    t->y.current = value16(); t->y.last = value16();
    t->has_secondary_button = rnd() % 6 == 0;
    t->secondary_id = value16();
    t->is_valid = rnd() % 5 != 0;
    return t;
}

static void fill(vi2c_ne_transducer& c, const ref::Transducer* t) {
    memset(&c, 0, sizeof(c));
    if (!t) return;
    c.present = 1;
    c.type = (uint8_t) t->type;
    c.is_valid = t->is_valid;
    c.has_secondary_button = t->has_secondary_button;
    c.secondary_id = t->secondary_id;
    c.confidence = t->confidence.value();
    c.tip_switch = t->tip_switch.value();
    c.physical_button = t->physical_button.value();
    c.x = t->x.value(); c.last_x = t->x.last;
    c.y = t->y.value(); c.last_y = t->y.last;
    c.pressure = t->tip_pressure.value(); c.last_pressure = t->tip_pressure.last;
}

static unsigned long long sent_cases = 0, force_cases = 0, thumb_cases = 0, palm_cases = 0, stylus_cases = 0;

static void one_case() {
    ref::Event event;
    unsigned n = rnd() % 16;                      // 0..15 transducers, more than the 10 + 1 that fit
    bool first_stylus = rnd() % 6 == 0;
    for (unsigned i = 0; i < n; i++) {
        ref::Transducer* t = (rnd() % 12 == 0) ? nullptr : random_transducer(false);
        if (t && i == 0 && first_stylus) t->type = ref::kDigitiserTransducerStylus;
        event.transducers.push_back(t);
    }
    event.contact_count = (rnd() % 3 == 0) ? (UInt8) rnd() : (UInt8) (rnd() % 12);
    uint64_t timestamp = ((uint64_t) rnd() << 32) | rnd();
    bool answer = rnd() % 2;

    ref::Engine engine;
    engine.force_click_answer = answer;
    // the engine's message is not cleared between events: start from garbage to see that everything is rewritten
    memset(&engine.message, 0xA5, sizeof(engine.message));
    VoodooInputEvent rust_message;
    memset(&rust_message, 0xA5, sizeof(rust_message));
    VoodooInputEvent untouched = rust_message;

    engine.handleInterruptReport(event, timestamp);

    const unsigned total = (unsigned) event.transducers.size();
    const unsigned snapshot_count = total < VI2C_NE_MAX_SNAPSHOT ? total : VI2C_NE_MAX_SNAPSHOT;
    vi2c_ne_transducer snapshot[VI2C_NE_MAX_SNAPSHOT];
    for (unsigned i = 0; i < snapshot_count; i++) fill(snapshot[i], event.transducers[i]);

    Ctx ctx;
    ctx.answer = answer;
    bool built = vi2c_ne_build_event(snapshot_count ? snapshot : nullptr, snapshot_count, total, event.contact_count, timestamp, ask, &ctx, &rust_message);

    CHECK(built == engine.sent, "sent: rust %d vs reference %d (n=%u)", built, engine.sent, n);
    CHECK(ctx.asks == engine.force_click_asks, "force click asked %u vs %u times", ctx.asks, engine.force_click_asks);
    if (built && engine.sent) {
        sent_cases++;
        CHECK(rust_message.contact_count == engine.message.contact_count, "contact_count %u vs %u", rust_message.contact_count, engine.message.contact_count);
        CHECK(rust_message.timestamp == engine.message.timestamp, "timestamp");
        CHECK(memcmp(rust_message.transducers, engine.message.transducers, sizeof(rust_message.transducers)) == 0, "transducers differ (n=%u contacts=%u)", n, event.contact_count);
        if (engine.force_click_asks) force_cases++;
        for (unsigned i = 0; i < engine.message.contact_count; i++) {
            if (engine.message.transducers[i].fingerType == kMT2FingerTypeThumb) thumb_cases++;
            if (engine.message.transducers[i].fingerType == kMT2FingerTypePalm) palm_cases++;
        }
        if (first_stylus) stylus_cases++;
    } else {
        CHECK(memcmp(&rust_message, &untouched, sizeof(rust_message)) == 0, "the message was written although nothing is sent");
    }

    for (auto* t : event.transducers) delete t;
}

int main(int argc, char** argv) {
    unsigned long cases = argc > 1 ? strtoul(argv[1], nullptr, 10) : 200000;
    for (unsigned long i = 0; i < cases; i++) one_case();

    // no function to ask: Force Click stays off
    {
        vi2c_ne_transducer snap[2];
        memset(snap, 0, sizeof(snap));
        snap[0].present = 1; snap[0].physical_button = 1;
        snap[1].present = 1; snap[1].confidence = 1; snap[1].pressure = 3;
        VoodooInputEvent e;
        CHECK(vi2c_ne_build_event(snap, 2, 2, 1, 5, nullptr, nullptr, &e), "build without ask");
        CHECK(!e.transducers[0].supportsPressure, "no Force Click without a function");
    }
    CHECK(sent_cases > cases / 3 && force_cases > 1000 && thumb_cases > 1000 && palm_cases > 1000 && stylus_cases > 1000,
          "the random cases did not cover enough: sent %llu force %llu thumb %llu palm %llu stylus %llu", sent_cases, force_cases, thumb_cases, palm_cases, stylus_cases);
    printf("native engine core: %lu cases, %llu sent, %llu with a Force Click question, %llu thumbs, %llu palms, %llu with a stylus first\n",
           cases, sent_cases, force_cases, thumb_cases, palm_cases, stylus_cases);
    printf("native engine core: %llu checks, %llu failures\n", checks, failures);
    return failures ? 1 : 0;
}
