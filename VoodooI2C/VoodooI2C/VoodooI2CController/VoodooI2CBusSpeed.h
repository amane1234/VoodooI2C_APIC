//
//  VoodooI2CBusSpeed.h
//  VoodooI2C
//
//  Which bus speed the devices on a controller ask for, as Linux decides it (i2c_acpi_find_bus_speed(),
//  i2c_dw_acpi_round_bus_speed(), i2c_dw_adjust_bus_speed()): the slowest device wins, rounded down to a
//  standard speed, two lists of devices override it. Implemented in Rust.
//
//  On by default, as in Linux. The boot argument -vi2c-no-acpi-speed keeps the bus in fast mode (400 kHz).
//

#ifndef VoodooI2CBusSpeed_h
#define VoodooI2CBusSpeed_h

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VI2C_SPEED_STANDARD  100000u
#define VI2C_SPEED_FAST      400000u
#define VI2C_SPEED_FAST_PLUS 1000000u
#define VI2C_SPEED_HIGH      3400000u

/* Implemented in VoodooI2CCoreRust/src/speed.rs */

/* Rounds a speed from the firmware down to a standard one; 0 if it is below 100 kHz (Linux: ignored) */
uint32_t vi2c_round_bus_speed(uint32_t hz);

/* Linux i2c_acpi_force_400khz_device_ids: these only work at 400 kHz, and the other devices on their bus
 * that claim 100 kHz work fine at 400 kHz */
bool vi2c_device_needs_400khz(const char* hid);

/* Linux i2c_acpi_force_100khz_device_ids: ELAN touchpads that smooth excessively at 400 kHz */
bool vi2c_device_needs_100khz(const char* hid);

/* The speed lookup of Linux over the devices of one bus: feed it every I2C slave of the bus, then ask for the
 * result. */
typedef struct {
    uint32_t min_speed;   /* the slowest speed any device asked for; UINT32_MAX: none */
    uint32_t force_speed; /* 0, or a speed forced by a device on the list */
} vi2c_bus_speed_lookup;

void vi2c_bus_speed_init(vi2c_bus_speed_lookup* l);

/* speed_hz: the ConnectionSpeed of the device's I2cSerialBus; hid: its hardware ID or NULL */
void vi2c_bus_speed_add(vi2c_bus_speed_lookup* l, uint32_t speed_hz, const char* hid);

/* The bus speed in Hz that the devices ask for, rounded; 0 if no device said anything usable. The caller
 * runs a bus in fast mode when this is 0. */
uint32_t vi2c_bus_speed_result(const vi2c_bus_speed_lookup* l);

#ifdef __cplusplus
}
#endif

#endif /* VoodooI2CBusSpeed_h */
