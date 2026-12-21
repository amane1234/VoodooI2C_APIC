//
//  VoodooI2CPinList.h
//  VoodooI2C
//
//  A boot argument that lists interrupt pins, like Linux's gpiolib_acpi.ignore_interrupt=controller@pin,...:
//  "vi2c-ignore-interrupt=0x33,0x5f" or "vi2c-ignore-interrupt=51". Decimal and 0x hexadecimal numbers separated
//  by commas. Anything that is not a number is skipped. Plain C with no IOKit.
//

#ifndef VoodooI2CPinList_h
#define VoodooI2CPinList_h

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Whether pin is in the comma separated list */
static inline bool vi2c_pin_in_list(const char* list, uint32_t pin) {
    if (!list)
        return false;

    const char* p = list;
    while (*p) {
        while (*p == ',' || *p == ' ')
            p++;

        uint32_t value = 0;
        unsigned digits = 0;
        bool valid = true;
        unsigned base = 10;
        if (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) {
            base = 16;
            p += 2;
        }
        while (*p && *p != ',' && *p != ' ') {
            unsigned d;
            if (*p >= '0' && *p <= '9')
                d = (unsigned) (*p - '0');
            else if (base == 16 && *p >= 'a' && *p <= 'f')
                d = (unsigned) (*p - 'a') + 10;
            else if (base == 16 && *p >= 'A' && *p <= 'F')
                d = (unsigned) (*p - 'A') + 10;
            else
                valid = false, d = 0;
            if (valid) {
                if (value > (0xFFFFFFFFu - d) / base)
                    valid = false;   /* too big for 32 bits */
                else
                    value = value * base + d;
            }
            digits++;
            p++;
        }
        if (valid && digits && value == pin)
            return true;
    }
    return false;
}

/* PE_parse_boot_argn() does not always return a string: when the whole value is one number ("0x33" or "51", but not
 * "0x33,0x5f") it stores the number itself, as a 32-bit integer, and leaves the rest of the buffer alone. Prepare the
 * buffer with vi2c_pin_arg_init() before the call, then ask vi2c_pin_in_arg(). size is at least 8. */
static inline void vi2c_pin_arg_init(char* arg, uint32_t size) {
    memset(arg, 0xFF, size);
}

/* Whether pin is the number or in the list that PE_parse_boot_argn() stored in arg */
static inline bool vi2c_pin_in_arg(char* arg, uint32_t size, uint32_t pin) {
    const uint8_t* b = (const uint8_t*) arg;

    /* A string is at least one character and its NUL. With up to three characters byte 2 or 3 is not 0 (a character
     * or still 0xFF), with four or more byte 4 was written. So this is a number, below 0x10000 like every pin. */
    if (b[2] == 0 && b[3] == 0 && b[4] == 0xFF)
        return pin == ((uint32_t) b[0] | (uint32_t) b[1] << 8);

    arg[size - 1] = '\0';
    return vi2c_pin_in_list(arg, pin);
}

#ifdef __cplusplus
}
#endif

#endif /* VoodooI2CPinList_h */
