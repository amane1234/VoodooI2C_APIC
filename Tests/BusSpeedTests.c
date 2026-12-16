// Host test of VoodooI2CBusSpeed.h: the bus speed decision of Linux (i2c_acpi_find_bus_speed() and friends)
#include <stdio.h>

#include "VoodooI2CBusSpeed.h"

static int failures, checks;
#define CHECK(c) do { checks++; if (!(c)) { failures++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static uint32_t speed_of(const uint32_t* hz, const char* const* hid, int n) {
    vi2c_bus_speed_lookup l;
    vi2c_bus_speed_init(&l);
    for (int i = 0; i < n; i++)
        vi2c_bus_speed_add(&l, hz[i], hid ? hid[i] : NULL);
    return vi2c_bus_speed_result(&l);
}

int main(void) {
    /* rounding down to a standard speed; below 100 kHz is ignored */
    CHECK(vi2c_round_bus_speed(3400000) == VI2C_SPEED_HIGH);
    CHECK(vi2c_round_bus_speed(3399999) == VI2C_SPEED_FAST_PLUS);
    CHECK(vi2c_round_bus_speed(1000000) == VI2C_SPEED_FAST_PLUS);
    CHECK(vi2c_round_bus_speed(999999) == VI2C_SPEED_FAST);
    CHECK(vi2c_round_bus_speed(400000) == VI2C_SPEED_FAST);
    CHECK(vi2c_round_bus_speed(399999) == VI2C_SPEED_STANDARD);
    CHECK(vi2c_round_bus_speed(100000) == VI2C_SPEED_STANDARD);
    CHECK(vi2c_round_bus_speed(99999) == 0);
    CHECK(vi2c_round_bus_speed(0) == 0);

    /* no device: nothing asked for */
    CHECK(speed_of(NULL, NULL, 0) == 0);

    /* the slowest device wins */
    uint32_t a[] = {400000, 100000, 1000000};
    CHECK(speed_of(a, NULL, 3) == VI2C_SPEED_STANDARD);
    uint32_t b[] = {1000000, 400000};
    CHECK(speed_of(b, NULL, 2) == VI2C_SPEED_FAST);
    uint32_t c[] = {1000000};
    CHECK(speed_of(c, NULL, 1) == VI2C_SPEED_FAST_PLUS);
    uint32_t d[] = {380000, 1000000};   /* a non-standard 380 kHz is rounded down */
    CHECK(speed_of(d, NULL, 2) == VI2C_SPEED_STANDARD);
    uint32_t z[] = {0};                 /* a device that says 0: unusable, the bus is left alone */
    CHECK(speed_of(z, NULL, 1) == 0);

    /* a Silead touchscreen forces 400 kHz although another device claims 100 kHz */
    uint32_t e[] = {100000, 400000};
    const char* eh[] = {"ACME0001", "MSSL1680"};
    CHECK(speed_of(e, eh, 2) == VI2C_SPEED_FAST);

    /* the listed ELAN touchpads force 100 kHz although they ask for 400 kHz */
    uint32_t f[] = {400000};
    const char* fh[] = {"ELAN06FA"};
    CHECK(speed_of(f, fh, 1) == VI2C_SPEED_STANDARD);
    const char* ids[] = {"ASUE140D", "DELL0A86", "DLL0945", "ELAN0678", "ELAN06FA", "ELAN1300"};
    for (int i = 0; i < 6; i++) {
        const char* h[] = {ids[i]};
        CHECK(speed_of(f, h, 1) == VI2C_SPEED_STANDARD);
    }
    const char* gh[] = {"ELAN0001"};
    CHECK(speed_of(f, gh, 1) == VI2C_SPEED_FAST);
    CHECK(!vi2c_device_needs_100khz(NULL) && !vi2c_device_needs_400khz(NULL));

    /* both lists present: the 100 kHz list is applied last, as in Linux */
    uint32_t g[] = {400000, 400000};
    const char* gg[] = {"MSSL1680", "ELAN1300"};
    CHECK(speed_of(g, gg, 2) == VI2C_SPEED_STANDARD);

    printf("bus speed: %d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
