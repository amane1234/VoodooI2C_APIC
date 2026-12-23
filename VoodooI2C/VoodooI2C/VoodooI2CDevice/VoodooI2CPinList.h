//
//  VoodooI2CPinList.h
//  VoodooI2C
//
//  A boot argument that lists interrupt pins, like Linux's gpiolib_acpi.ignore_interrupt=controller@pin,...:
//  "vi2c-ignore-interrupt=0x33,0x5f" or "vi2c-ignore-interrupt=51". Decimal and 0x hexadecimal numbers separated
//  by commas. Anything that is not a number is skipped. The parser is in Rust.
//

#ifndef VoodooI2CPinList_h
#define VoodooI2CPinList_h

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Implemented in VoodooI2CCoreRust/src/pin.rs */

/* Whether pin is in the comma separated list */
bool vi2c_pin_in_list(const char* list, uint32_t pin);

/* PE_parse_boot_argn() does not always return a string: when the whole value is one number ("0x33" or "51", but not
 * "0x33,0x5f") it stores the number itself, as a 32-bit integer, and leaves the rest of the buffer alone. Prepare the
 * buffer with vi2c_pin_arg_init() before the call, then ask vi2c_pin_in_arg(). size is at least 8. */
static inline void vi2c_pin_arg_init(char* arg, uint32_t size) {
    memset(arg, 0xFF, size);
}

/* Whether pin is the number or in the list that PE_parse_boot_argn() stored in arg */
bool vi2c_pin_in_arg(char* arg, uint32_t size, uint32_t pin);

#ifdef __cplusplus
}
#endif

#endif /* VoodooI2CPinList_h */
