// Host test of VoodooI2CPinList.h: the pin list of -vi2c-ignore-interrupt
#include <stdio.h>

#include "VoodooI2CPinList.h"

static int failures, checks;
#define CHECK(c) do { checks++; if (!(c)) { failures++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

int main(void) {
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
