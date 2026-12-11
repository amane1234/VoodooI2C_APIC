//
//  VoodooI2CACPIResourcesParser.h
//  VoodooI2C
//
//  Created by CoolStar on 8/15/17.
//  Copyright © 2017 CoolStar. All rights reserved.
//
//  Parser for the ACPI resource template (_CRS, or the buffer a _DSM returns) of an I2C slave: its I2C serial
//  bus declaration and the first GpioInt / GpioIo. Plain C with no IOKit. The buffer comes from firmware and
//  is untrusted: every field is read only after checking that it lies inside the buffer.
//

#ifndef VoodooI2CACPIResourcesParser_h
#define VoodooI2CACPIResourcesParser_h

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct i2c_info {
    bool resource_consumer;
    bool device_initiated;
    bool address_mode_10Bit;

    uint32_t bus_speed;
    uint16_t address;
};

struct gpio_int_info {
    bool resource_consumer;
    bool level_interrupt;

    uint8_t interrupt_polarity;

    bool shared_interrupt;
    bool wake_interrupt;

    uint8_t pin_config;
    uint16_t pin_number;

    int irq_type;
};

struct gpio_io_info {
    bool resource_consumer;
    uint8_t io_restriction;
    bool sharing;

    uint8_t pin_config;
    uint16_t pin_number;
};

typedef struct {
    bool found_i2c;
    bool found_gpio_interrupts;
    bool found_gpio_io;

    struct i2c_info i2c_info;
    struct gpio_int_info gpio_interrupts;
    struct gpio_io_info gpio_io;
} VoodooI2CACPIResourcesParser;

/* Clears everything: nothing found */
void vi2c_acpi_init(VoodooI2CACPIResourcesParser* parser);

/* Walks the descriptors of res[0..size). The first I2cSerialBus, GpioInt and (if no GpioInt was seen before
 * it) GpioIo are recorded. A descriptor that does not fit in the buffer is ignored. */
void vi2c_acpi_parse(VoodooI2CACPIResourcesParser* parser, const uint8_t* res, uint32_t size);

#ifdef __cplusplus
}
#endif

#endif /* VoodooI2CACPIResourcesParser_h */
