/* The original pin list parser, now in VoodooI2CCoreRust/src/pin.rs; PinSpeedDiff.cpp compares the two */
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
