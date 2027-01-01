// VoodooI2CNativeEngine::handleInterruptReport() as it was before it moved to VoodooI2CNativeEngineCore
// (commit 90dedc6), transcribed over a fake transducer array. The differential test (NativeEngineDiff.cpp)
// requires the Rust core to build the same VoodooInputEvent and to ask whether Force Click is enabled in the same
// cases.

#ifndef NATIVE_ENGINE_REFERENCE_HPP
#define NATIVE_ENGINE_REFERENCE_HPP

#include <string.h>

#include <vector>

#include "VoodooInputCompat.h"

namespace ref {

struct TimeTrackedValue {
    UInt16 current = 0;
    UInt16 last = 0;
    UInt16 value() const { return current; }
};

enum DigitiserTransducerType { kDigitiserTransducerFinger, kDigitiserTransducerStylus, kDigitiserTransducerPuck };

struct Transducer {
    DigitiserTransducerType type = kDigitiserTransducerFinger;
    TimeTrackedValue physical_button, confidence, tip_switch, tip_pressure, x, y;
    bool has_secondary_button = false;
    UInt16 secondary_id = 0;
    bool is_valid = false;
};

struct Event {
    UInt8 contact_count = 0;
    std::vector<Transducer*> transducers;   // a null entry is an array slot without a transducer
};

#define MultitouchReturnContinue 0x0
#define MultitouchReturnBreak 0x1

struct Engine {
    VoodooInputEvent message;
    unsigned force_click_asks = 0;
    bool force_click_answer = false;
    bool sent = false;

    Engine() { memset(&message, 0, sizeof(message)); }

    bool isForceClickEnabled() {
        force_click_asks++;
        return force_click_answer;
    }

    unsigned handleInterruptReport(Event event, AbsoluteTime timestamp) {
        Transducer* firstTransducer = event.transducers.empty() ? nullptr : event.transducers[0];
        if (!firstTransducer)
            return MultitouchReturnBreak;

        const unsigned int firstFinger = firstTransducer->type == kDigitiserTransducerStylus ? 1 : 0;
        const unsigned int available = event.transducers.size() - firstFinger;
        unsigned int count = event.contact_count;
        if (count > available)
            count = available;
        if (count > VOODOO_INPUT_MAX_TRANSDUCERS)
            count = VOODOO_INPUT_MAX_TRANSDUCERS;

        message.timestamp = timestamp;
        message.contact_count = static_cast<UInt8>(count);
        memset(message.transducers, 0, sizeof(message.transducers));

        // Differs from the original, which read the stylus when there is one: the buttons are on the first finger
        const Transducer* buttonTransducer = firstFinger < event.transducers.size() ? event.transducers[firstFinger] : nullptr;
        const bool buttonDown = buttonTransducer && buttonTransducer->physical_button.value() != 0;
        const bool emulateForceClick = count && buttonDown && !buttonTransducer->has_secondary_button && isForceClickEnabled();
        int valid_touch_count = 0;

        for (unsigned int i = 0; i < count; ++i) {
            Transducer* transducer = event.transducers[firstFinger + i];
            VoodooInputTransducer* inputTransducer = &message.transducers[i];

            if (!transducer) {
                continue;
            }

            inputTransducer->fingerType = (MT2FingerType) (kMT2FingerTypeIndexFinger + (i % 4));
            inputTransducer->secondaryId = transducer->secondary_id;

            inputTransducer->type = (transducer->type == kDigitiserTransducerFinger) ? VoodooInputTransducerType::FINGER : VoodooInputTransducerType::STYLUS;

            inputTransducer->isValid = transducer->is_valid;
            if (inputTransducer->isValid) {
                valid_touch_count++;
            }

            if (!transducer->confidence.value()) {
                inputTransducer->fingerType = kMT2FingerTypePalm;
            }

            inputTransducer->isTransducerActive = transducer->tip_switch.value();
            inputTransducer->isPhysicalButtonDown = (transducer->physical_button.value() & 0x1) != 0;

            inputTransducer->currentCoordinates.x = transducer->x.value();
            inputTransducer->previousCoordinates.x = transducer->x.last;

            inputTransducer->currentCoordinates.y = transducer->y.value();
            inputTransducer->previousCoordinates.y = transducer->y.last;
            inputTransducer->supportsPressure = false;
            inputTransducer->timestamp = timestamp;

            // Differs from the original, which wrapped values above 255: they saturate
            auto saturate = [](unsigned value) { return static_cast<UInt8>(value > 255 ? 255 : value); };
            inputTransducer->currentCoordinates.width = saturate(transducer->tip_pressure.value() / 2);
            inputTransducer->previousCoordinates.width = saturate(transducer->tip_pressure.last / 2);

            inputTransducer->currentCoordinates.pressure = saturate(transducer->tip_pressure.value());
            inputTransducer->previousCoordinates.pressure = saturate(transducer->tip_pressure.last);

            if (emulateForceClick) {
                inputTransducer->supportsPressure = true;
                inputTransducer->isPhysicalButtonDown = false;
                inputTransducer->currentCoordinates.pressure = 0xff;
                inputTransducer->currentCoordinates.width = 10;
            }
        }

        if (count && (valid_touch_count >= 4 || buttonDown)) {
            UInt32 y_max = 0;
            // Differs from the original: a palm is no candidate, and without a candidate nothing is marked
            int thumb_index = -1;
            for (unsigned int i = 0; i < count; ++i) {
                VoodooInputTransducer* inputTransducer = &message.transducers[i];
                if (inputTransducer->isValid && inputTransducer->fingerType != kMT2FingerTypePalm && inputTransducer->currentCoordinates.y >= y_max) {
                    y_max = inputTransducer->currentCoordinates.y;
                    thumb_index = static_cast<int>(i);
                }
            }
            if (thumb_index >= 0)
                message.transducers[thumb_index].fingerType = kMT2FingerTypeThumb;
        }

        sent = true;
        return MultitouchReturnBreak;
    }
};

} // namespace ref

#endif
