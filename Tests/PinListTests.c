// Host test of VoodooI2CPinList.h: the pin list of vi2c-ignore-interrupt
#include <stdio.h>

#include "VoodooI2CPinList.h"

static int failures, checks;
#define CHECK(c) do { checks++; if (!(c)) { failures++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

/* What PE_parse_boot_argn() leaves in the buffer (xnu pexpert/gen/bootargs.c): argnumcpy() for a single number,
 * argstrcpy2() with maxlen - 1 for everything else */
static bool number_arg(int32_t value, uint32_t pin, uint32_t size) {
    char arg[128];
    vi2c_pin_arg_init(arg, size);
    memcpy(arg, &value, sizeof(value));
    return vi2c_pin_in_arg(arg, size, pin);
}

static bool string_arg(const char* value, uint32_t pin, uint32_t size) {
    char arg[128];
    uint32_t i = 0;
    vi2c_pin_arg_init(arg, size);
    for (; value[i] && i < size - 1; i++)
        arg[i] = value[i];
    arg[i] = 0;
    return vi2c_pin_in_arg(arg, size, pin);
}

static void test_boot_arg(void) {
    /* vi2c-ignore-interrupt=0x33 or =51 arrives as the integer 0x33, which is also the character '3' */
    for (uint32_t size = 8; size <= 128; size *= 2) {
        unsigned wrong = 0;
        for (uint32_t pin = 0; pin <= 0xFFFF; pin++)
            wrong += !number_arg((int32_t) pin, pin, size) || number_arg((int32_t) pin, pin ^ 1, size);
        CHECK(wrong == 0);
        CHECK(!number_arg(0x33, 3, size));
        CHECK(!number_arg(0x10033, 0x33, size));     /* not a 16-bit pin */
        CHECK(!number_arg(-1, 0xFFFF, size));
        /* strings of every length around the four bytes of the integer */
        CHECK(!string_arg("", 0, size));
        CHECK(string_arg("7", 7, size) && !string_arg("7", '7', size));
        CHECK(string_arg("7,", 7, size) && !string_arg("7,", 0x2c37, size));
        CHECK(string_arg("7,8", 8, size));
        CHECK(string_arg("7,8,", 8, size));
        CHECK(string_arg("7,8,9", 9, size));
    }
    CHECK(string_arg("0x33,0x5f", 0x33, 128) && string_arg("0x33,0x5f", 0x5f, 128) && !string_arg("0x33,0x5f", 0x34, 128));
}

int main(void) {
    test_boot_arg();
    CHECK(!vi2c_pin_in_list(NULL, 0x33));
    CHECK(!vi2c_pin_in_list("", 0));
    CHECK(vi2c_pin_in_list("0x33", 0x33));
    CHECK(vi2c_pin_in_list("0X33", 0x33));
    CHECK(vi2c_pin_in_list("51", 0x33));
    CHECK(!vi2c_pin_in_list("0x33", 0x34));
    CHECK(vi2c_pin_in_list("0x33,0x5f", 0x5f));
    CHECK(vi2c_pin_in_list("0x33,0x5F", 0x5f));
    CHECK(vi2c_pin_in_list("0x33, 0x5f ,7", 7));
    CHECK(vi2c_pin_in_list(",,0x33,,", 0x33));
    CHECK(vi2c_pin_in_list("35,0x33", 35));
    CHECK(!vi2c_pin_in_list("0x", 0));                 /* no digits */
    CHECK(!vi2c_pin_in_list("abc,0x33x", 0x33));       /* not numbers */
    CHECK(!vi2c_pin_in_list("0x", 0x33));
    CHECK(!vi2c_pin_in_list("33a", 33));
    CHECK(!vi2c_pin_in_list("4294967296", 0));         /* overflow is not a match for anything */
    CHECK(vi2c_pin_in_list("4294967295", 0xFFFFFFFFu));
    CHECK(!vi2c_pin_in_list("0x1ffffffff", 0xFFFFFFFFu));
    CHECK(vi2c_pin_in_list("0", 0));
    CHECK(vi2c_pin_in_list("0x0", 0));
    printf("pin list: %d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
