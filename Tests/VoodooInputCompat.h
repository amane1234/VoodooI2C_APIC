// The VoodooInput structs that the kext builds against (VoodooInputTransducer.h and VoodooInputEvent.h in
// VoodooInput/VoodooInputMultitouch), with the IOKit scalar types defined for the host. The kext build checks
// the layout of the real structs (static_assert in VoodooI2CNativeEngine.cpp); the sizes are checked here too.

#ifndef VOODOO_INPUT_COMPAT_H
#define VOODOO_INPUT_COMPAT_H

#include <stddef.h>
#include <stdint.h>

typedef uint8_t UInt8;
typedef uint16_t UInt16;
typedef uint32_t UInt32;
typedef int32_t SInt32;
typedef uint64_t AbsoluteTime;

#define VOODOO_INPUT_MAX_TRANSDUCERS 10

enum MT2FingerType {
    kMT2FingerTypeUndefined = 0,
    kMT2FingerTypeThumb,
    kMT2FingerTypeIndexFinger,
    kMT2FingerTypeMiddleFinger,
    kMT2FingerTypeRingFinger,
    kMT2FingerTypeLittleFinger,
    kMT2FingerTypePalm,
    kMT2FingerTypeCount = kMT2FingerTypePalm
};

enum VoodooInputTransducerType {
    STYLUS,
    FINGER
};

struct TouchCoordinates {
    UInt32 x;
    UInt32 y;
    UInt8 pressure;
    UInt8 width;
};

struct VoodooInputTransducer {
    AbsoluteTime timestamp;

    MT2FingerType fingerType;
    UInt32 secondaryId;
    VoodooInputTransducerType type;

    bool isValid;
    bool isPhysicalButtonDown;
    bool isTransducerActive;
    bool supportsPressure;

    TouchCoordinates currentCoordinates;
    TouchCoordinates previousCoordinates;

    UInt32 maxPressure;
};

struct VoodooInputEvent {
    UInt8 contact_count;
    AbsoluteTime timestamp;
    VoodooInputTransducer transducers[VOODOO_INPUT_MAX_TRANSDUCERS];
};

static_assert(sizeof(VoodooInputTransducer) == 56, "VoodooInputTransducer layout");
static_assert(sizeof(VoodooInputEvent) == 576, "VoodooInputEvent layout");

#endif
