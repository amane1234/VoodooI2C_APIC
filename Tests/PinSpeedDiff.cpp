// Compares the Rust pin list parser and bus speed decision with the original C ones on random inputs
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "VoodooI2CBusSpeed.h"
#include "VoodooI2CPinList.h"

namespace ref {
#include "BusSpeedReference.h"
#include "PinListReference.h"
}

static uint64_t state = 0x9E3779B97F4A7C15ULL;
static uint32_t rnd() {
    state ^= state << 13;
    state ^= state >> 7;
    state ^= state << 17;
    return (uint32_t) state;
}

static long checks;
#define CHECK(c) do { ++checks; if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); exit(1); } } while (0)

static void pins() {
    static const char alphabet[] = "0123456789000111xXaAfFgG,, -\t\xff";
    const uint32_t size = 8u << (rnd() % 5);
    // exact size, so AddressSanitizer sees an access past the end
    char* a = (char*) malloc(size);
    char* b = (char*) malloc(size);
    memset(a, 0xFF, size);
    const uint32_t length = rnd() % (size + 1);   // size: not terminated, pin_in_arg terminates it
    for (uint32_t i = 0; i < length; ++i)
        a[i] = rnd() % 16 ? alphabet[rnd() % (sizeof(alphabet) - 1)] : (char) rnd();
    if (length < size && rnd() % 8)
        a[length] = 0;
    memcpy(b, a, size);
    const uint32_t pin = rnd() % 4 ? rnd() % 16 : rnd();
    CHECK(vi2c_pin_in_arg(a, size, pin) == ref::vi2c_pin_in_arg(b, size, pin));
    CHECK(!memcmp(a, b, size));
    a[size - 1] = 0;
    CHECK(vi2c_pin_in_list(a, pin) == ref::vi2c_pin_in_list(a, pin));
    free(a);
    free(b);
}

static void speeds() {
    static const char* const ids[] = {NULL, "", "MSSL1680", "MSSL168", "MSSL16800", "ASUE140D", "DELL0A86", "DLL0945",
                                      "ELAN0678", "ELAN06FA", "ELAN1300", "ELAN1301", "elan1300", "INT33C3"};
    static const uint32_t edges[] = {0, 99999, 100000, 399999, 400000, 999999, 1000000, 3399999, 3400000, UINT32_MAX};
    vi2c_bus_speed_lookup a, b;
    vi2c_bus_speed_init(&a);
    ref::vi2c_bus_speed_init(&b);
    for (uint32_t n = rnd() % 6; n; --n) {
        const uint32_t hz = rnd() % 2 ? edges[rnd() % 10] : rnd();
        const char* id = ids[rnd() % (sizeof(ids) / sizeof(ids[0]))];
        // a heap copy without spare bytes after the NUL
        char* hid = id ? strdup(id) : NULL;
        CHECK(vi2c_round_bus_speed(hz) == ref::vi2c_round_bus_speed(hz));
        CHECK(vi2c_device_needs_400khz(hid) == ref::vi2c_device_needs_400khz(hid));
        CHECK(vi2c_device_needs_100khz(hid) == ref::vi2c_device_needs_100khz(hid));
        vi2c_bus_speed_add(&a, hz, hid);
        ref::vi2c_bus_speed_add(&b, hz, hid);
        CHECK(a.min_speed == b.min_speed && a.force_speed == b.force_speed);
        free(hid);
    }
    CHECK(vi2c_bus_speed_result(&a) == ref::vi2c_bus_speed_result(&b));
}

int main() {
    for (int i = 0; i < 500000; ++i)
        pins();
    for (int i = 0; i < 100000; ++i)
        speeds();
    printf("pin list and bus speed: %ld checks, 0 failures\n", checks);
    return 0;
}
