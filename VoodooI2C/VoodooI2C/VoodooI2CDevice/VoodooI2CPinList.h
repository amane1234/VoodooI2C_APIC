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

#ifdef __cplusplus
}
#endif

#endif /* VoodooI2CPinList_h */
