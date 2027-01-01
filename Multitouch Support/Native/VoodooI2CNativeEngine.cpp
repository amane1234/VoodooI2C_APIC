//
//  VoodooI2CNativeEngine.cpp
//  VoodooI2C
//
//  Created by Alexandre on 10/02/2018.
//  Copyright © 2018 Alexandre Daoud and Kishor Prins. All rights reserved.
//

#include "VoodooI2CNativeEngine.hpp"
#include "VoodooI2CNativeEngineCore.h"

#define super VoodooI2CMultitouchEngine
OSDefineMetaClassAndStructors(VoodooI2CNativeEngine, VoodooI2CMultitouchEngine);

// The Rust core (VoodooI2CNativeEngineCore.h) fills VoodooInputEvent through a mirror of these structs
static_assert(sizeof(vi2c_ne_transducer) == 24, "vi2c_ne_transducer layout");
static_assert(sizeof(TouchCoordinates) == 12, "TouchCoordinates layout");
static_assert(sizeof(VoodooInputTransducer) == 56, "VoodooInputTransducer layout");
static_assert(offsetof(VoodooInputTransducer, fingerType) == 8, "VoodooInputTransducer layout");
static_assert(offsetof(VoodooInputTransducer, secondaryId) == 12, "VoodooInputTransducer layout");
static_assert(offsetof(VoodooInputTransducer, type) == 16, "VoodooInputTransducer layout");
static_assert(offsetof(VoodooInputTransducer, isValid) == 20, "VoodooInputTransducer layout");
static_assert(offsetof(VoodooInputTransducer, supportsPressure) == 23, "VoodooInputTransducer layout");
static_assert(offsetof(VoodooInputTransducer, currentCoordinates) == 24, "VoodooInputTransducer layout");
static_assert(offsetof(VoodooInputTransducer, previousCoordinates) == 36, "VoodooInputTransducer layout");
static_assert(offsetof(VoodooInputTransducer, maxPressure) == 48, "VoodooInputTransducer layout");
static_assert(offsetof(TouchCoordinates, y) == 4 && offsetof(TouchCoordinates, pressure) == 8 && offsetof(TouchCoordinates, width) == 9, "TouchCoordinates layout");
static_assert(offsetof(VoodooInputEvent, timestamp) == 8, "VoodooInputEvent layout");
static_assert(offsetof(VoodooInputEvent, transducers) == 16, "VoodooInputEvent layout");
static_assert(sizeof(VoodooInputEvent) == 576, "VoodooInputEvent layout");
static_assert(VOODOO_INPUT_MAX_TRANSDUCERS == 10, "the core clamps to 10 transducers");
static_assert(MT2FingerType::kMT2FingerTypeThumb == 1 && MT2FingerType::kMT2FingerTypeIndexFinger == 2 && MT2FingerType::kMT2FingerTypePalm == 6, "finger types");
static_assert(VoodooInputTransducerType::STYLUS == 0 && VoodooInputTransducerType::FINGER == 1, "transducer types");
static_assert(kDigitiserTransducerFinger == VI2C_NE_TRANSDUCER_FINGER && kDigitiserTransducerStylus == VI2C_NE_TRANSDUCER_STYLUS, "digitiser transducer types");

bool VoodooI2CNativeEngine::forceClickEnabled(void* engine) {
    return static_cast<VoodooI2CNativeEngine*>(engine)->isForceClickEnabled();
}

MultitouchReturn VoodooI2CNativeEngine::handleInterruptReport(VoodooI2CMultitouchEvent event, AbsoluteTime timestamp) {
    if (!voodooInputInstance) {
        return MultitouchReturnContinue;
    }

    if (!event.transducers)
        return MultitouchReturnBreak;

    // Copy what the core reads out of the transducer objects: the first one and up to ten after it
    const unsigned int total = event.transducers->getCount();
    const unsigned int snapshot_count = total < VI2C_NE_MAX_SNAPSHOT ? total : VI2C_NE_MAX_SNAPSHOT;
    vi2c_ne_transducer snapshot[VI2C_NE_MAX_SNAPSHOT];
    memset(snapshot, 0, sizeof(snapshot));

    for (unsigned int i = 0; i < snapshot_count; ++i) {
        auto* transducer = static_cast<VoodooI2CDigitiserTransducer*>(event.transducers->getObject(i));
        if (!transducer)
            continue;

        vi2c_ne_transducer& copy = snapshot[i];
        copy.present = 1;
        copy.type = transducer->type;
        copy.is_valid = transducer->is_valid;
        copy.has_secondary_button = transducer->has_secondary_button;
        copy.secondary_id = transducer->secondary_id;
        copy.confidence = transducer->confidence.value();
        copy.tip_switch = transducer->tip_switch.value();
        copy.physical_button = transducer->physical_button.value();
        copy.x = transducer->coordinates.x.value();
        copy.last_x = transducer->coordinates.x.last.value;
        copy.y = transducer->coordinates.y.value();
        copy.last_y = transducer->coordinates.y.last.value;
        copy.pressure = transducer->tip_pressure.value();
        copy.last_pressure = transducer->tip_pressure.last.value;
    }

    if (!vi2c_ne_build_event(snapshot, snapshot_count, total, event.contact_count, timestamp, forceClickEnabled, this, &message))
        return MultitouchReturnBreak;

    super::messageClient(kIOMessageVoodooInputMessage, voodooInputInstance, &message, sizeof(VoodooInputEvent));

    // As in the core: the pad's buttons are on the first finger, behind the stylus if there is one
    const unsigned int first_finger = snapshot[0].type == VI2C_NE_TRANSDUCER_STYLUS ? 1 : 0;
    if (first_finger < snapshot_count && snapshot[first_finger].has_secondary_button) {
        RelativePointerEvent buttonEvent;
        buttonEvent.dx = 0;
        buttonEvent.dy = 0;
        buttonEvent.buttons = event.external_buttons;
        buttonEvent.timestamp = timestamp;
        super::messageClient(kIOMessageVoodooTrackpointRelativePointer, voodooInputInstance, &buttonEvent, sizeof(buttonEvent));
    }
    return MultitouchReturnBreak;
}

bool VoodooI2CNativeEngine::start(IOService* provider) {
    parentProvider = OSDynamicCast(VoodooI2CMultitouchInterface, provider);

    if (!parentProvider)
        return false;

    // Everything VoodooInput looks at has to be in place before super::start(), which calls registerService():
    // matching runs on another thread, so VoodooInput (matched by "VoodooInputSupported") could be missed, or open
    // us before voodooInputInstance was reset here, and the touchpad then stayed dead.
    setProperty(VOODOO_INPUT_LOGICAL_MAX_X_KEY, parentProvider->logical_max_x, 32);
    setProperty(VOODOO_INPUT_LOGICAL_MAX_Y_KEY, parentProvider->logical_max_y, 32);
    
    setProperty(VOODOO_INPUT_PHYSICAL_MAX_X_KEY, parentProvider->physical_max_x, 32);
    setProperty(VOODOO_INPUT_PHYSICAL_MAX_Y_KEY, parentProvider->physical_max_y, 32);

    setProperty("VoodooInputSupported", kOSBooleanTrue);
    
    nextForceClickPropertyLookup = 0;

    return super::start(provider);
}

bool VoodooI2CNativeEngine::isForceClickEnabled() {
    AbsoluteTime now;
    clock_get_uptime(&now);
    if (now < nextForceClickPropertyLookup)
        return lastIsForceClickEnabled;

    AbsoluteTime interval;
    nanoseconds_to_absolutetime(1000000000ULL, &interval);
    nextForceClickPropertyLookup = now + interval;

    OSObject* preferences = copyProperty("MultitouchPreferences", gIOServicePlane, kIORegistryIterateRecursively);
    if (auto* dict = OSDynamicCast(OSDictionary, preferences)) {
        OSObject* clicking = dict->getObject("Clicking");
        auto* clickingBool = OSDynamicCast(OSBoolean, clicking);
        auto* clickingNumber = OSDynamicCast(OSNumber, clicking);
        // Recomputed on every lookup: a Clicking value that was off once must not keep Force Click off
        // after the user turns it on again. Force Click stays off until ForceSuppressed says otherwise.
        bool enabled = false;
        if ((clickingBool && !clickingBool->getValue()) ||
            (clickingNumber && !clickingNumber->unsigned64BitValue())) {
            enabled = false;
        } else if (auto* suppressed = OSDynamicCast(OSBoolean, dict->getObject("ForceSuppressed"))) {
            enabled = !suppressed->getValue();
        }
        lastIsForceClickEnabled = enabled;
    }
    OSSafeReleaseNULL(preferences);
    return lastIsForceClickEnabled;
}

void VoodooI2CNativeEngine::onPropertyChange() {
    if (voodooInputInstance) {
        super::messageClient(kIOMessageVoodooInputUpdatePropertiesNotification, voodooInputInstance);
    }
}

void VoodooI2CNativeEngine::stop(IOService* provider) {
    super::stop(provider);
}

bool VoodooI2CNativeEngine::handleOpen(IOService *forClient, IOOptionBits options, void *arg) {
    if (forClient && forClient->getProperty(VOODOO_INPUT_IDENTIFIER)) {
        // A second open (VoodooInput restarted) replaced the pointer and leaked the first reference
        IOService* previous = voodooInputInstance;
        voodooInputInstance = forClient;
        voodooInputInstance->retain();
        OSSafeReleaseNULL(previous);

        return true;
    }
    return false;
}

bool VoodooI2CNativeEngine::handleIsOpen(const IOService *forClient) const {
    return voodooInputInstance != nullptr && forClient == voodooInputInstance;
}

void VoodooI2CNativeEngine::handleClose(IOService *forClient, IOOptionBits options) {
    if (voodooInputInstance && forClient == voodooInputInstance) {
        OSSafeReleaseNULL(voodooInputInstance);
    }
}

bool VoodooI2CNativeEngine::willTerminate(IOService *provider, IOOptionBits options) {
    return super::willTerminate(provider, options);
}
