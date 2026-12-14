//
//  VoodooI2CNativeEngineCore.h
//  VoodooI2C
//
//  What VoodooI2CNativeEngine::handleInterruptReport() decides, with no IOKit object in it: how many contacts
//  are reported, which transducer is a finger, a palm or the thumb, and the Force Touch emulation. The engine
//  copies the transducers it reads from the OSArray into a snapshot, this core fills the VoodooInputEvent, and
//  the engine sends it. Implemented in Rust (VoodooI2CCoreRust/src/ne.rs); Tests/NativeEngineReference.hpp holds
//  the original code and Tests/NativeEngineDiff.cpp compares the two.
//

#ifndef VoodooI2CNativeEngineCore_h
#define VoodooI2CNativeEngineCore_h

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Transducer 0 (the first one decides how many are skipped) and up to 10 after it */
#define VI2C_NE_MAX_SNAPSHOT 11

#define VI2C_NE_TRANSDUCER_FINGER 0
#define VI2C_NE_TRANSDUCER_STYLUS 1
#define VI2C_NE_TRANSDUCER_PUCK   2

/* The members of VoodooI2CDigitiserTransducer that the engine reads (a TimeTrackedValue is its current and
 * its last value). present is 0 where the array held no transducer. */
typedef struct {
    uint8_t present;
    uint8_t type;                 /* VI2C_NE_TRANSDUCER_* */
    uint8_t is_valid;
    uint8_t has_secondary_button;
    uint16_t secondary_id;
    uint16_t confidence;
    uint16_t tip_switch;
    uint16_t physical_button;
    uint16_t x, last_x;
    uint16_t y, last_y;
    uint16_t pressure, last_pressure;
} vi2c_ne_transducer;

/* Fills *message (a VoodooInputEvent: contact count, timestamp and all ten transducers; it is cleared first)
 * from the snapshot of the transducers of an event and returns true; false when there is nothing to send (no
 * transducers, or the first one is missing) and *message is untouched.
 *
 *   snapshot / snapshot_count   the first min(transducer_count, VI2C_NE_MAX_SNAPSHOT) transducers of the event
 *   transducer_count            how many transducers the event holds
 *   contact_count               the event's contact count
 *   force_click_enabled(ctx)    asked at most once, and only when a button press could become a Force Click
 *                               (a missing function means disabled)
 */
bool vi2c_ne_build_event(const vi2c_ne_transducer* snapshot, uint32_t snapshot_count, uint32_t transducer_count,
                         uint8_t contact_count, uint64_t timestamp,
                         bool (*force_click_enabled)(void* ctx), void* ctx, void* message);

#ifdef __cplusplus
}
#endif

#endif /* VoodooI2CNativeEngineCore_h */
