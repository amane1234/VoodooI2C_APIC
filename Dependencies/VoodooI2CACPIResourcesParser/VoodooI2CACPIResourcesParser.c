//
//  VoodooI2CACPIResourcesParser.c
//  VoodooI2C
//
//  Created by CoolStar on 8/15/17.
//  Copyright © 2017 CoolStar. All rights reserved.
//
//  Port of the C++ parser. For a buffer of large descriptors the result is identical (Tests/ParserDiff.cpp
//  compares the two on generated buffers). Differences: a field that is not inside the buffer or its descriptor
//  now ends or skips the descriptor instead of reading past the allocation or into the next descriptor; the
//  descriptors are walked in a loop instead of by recursion, so a long run of tiny descriptors cannot exhaust
//  the kernel stack; and small resources (IRQ, DMA, I/O, End Tag) are skipped by their own length instead of
//  being read as large ones, which lost the walk behind them.
//

#include <string.h>

#include "VoodooI2CACPIResourcesParser.h"
#include "linuxirq.hpp"

static uint16_t rd16(const uint8_t* p) {
    return (uint16_t) (p[0] | (p[1] << 8));
}

static uint32_t rd32(const uint8_t* p) {
    return (uint32_t) p[0] | ((uint32_t) p[1] << 8) | ((uint32_t) p[2] << 16) | ((uint32_t) p[3] << 24);
}

void vi2c_acpi_init(VoodooI2CACPIResourcesParser* parser) {
    memset(parser, 0, sizeof(*parser));
}

static void parse_serial_bus(VoodooI2CACPIResourcesParser* p, const uint8_t* res, uint32_t offset, uint32_t sz) {
    if (p->found_i2c)
        return;
    if (offset >= sz)
        return;
    if (res[offset] != 0x8e)
        return;

    /* the bus type is at +5 */
    if ((uint64_t) offset + 6 > sz)
        return;
    uint8_t bustype = res[offset + 5];
    if (bustype != 1)
        return; /* Only support I2C. Bus type 2 = SPI, 3 = UART */

    /* flags +6, type specific flags +7, bus speed +12, address +16 */
    if ((uint64_t) offset + 18 > sz)
        return;
    uint8_t flags = res[offset + 6];
    uint16_t tflags = rd16(res + offset + 7);

    p->found_i2c = true;

    p->i2c_info.resource_consumer = (flags >> 1) & 0x1;
    p->i2c_info.device_initiated = flags & 0x1;
    p->i2c_info.address_mode_10Bit = tflags & 0x1;
    p->i2c_info.bus_speed = rd32(res + offset + 12);
    p->i2c_info.address = rd16(res + offset + 16);
}

static void parse_gpio(VoodooI2CACPIResourcesParser* p, const uint8_t* res, uint32_t offset, uint32_t sz) {
    if (offset >= sz)
        return;
    if (res[offset] != 0x8c)
        return;

    /* type +4, flags +5, GPIO flags +7, pin config +9, pin table offset +14 */
    if ((uint64_t) offset + 16 > sz)
        return;
    uint8_t gpio_type = res[offset + 4];
    uint8_t flags = res[offset + 5];
    uint8_t gpio_flags = res[offset + 7];
    uint8_t pin_config = res[offset + 9];
    uint16_t pin_offset = rd16(res + offset + 14);

    /* the pin number is a 16-bit value at the pin table offset, counted from the start of the descriptor */
    if ((uint64_t) offset + pin_offset + 2 > sz)
        return;
    uint16_t pin_number = rd16(res + offset + pin_offset);

    if (pin_number == 0xFFFF) /* pinNumber 0xFFFF is invalid */
        return;

    /* The first GpioInt and the first GpioIo each count; one kind must not hide the other */
    if (gpio_type == 0 && !p->found_gpio_interrupts) {
        /* GPIOInt */
        p->found_gpio_interrupts = true;

        p->gpio_interrupts.resource_consumer = flags & 0x1;
        p->gpio_interrupts.level_interrupt = !(gpio_flags & 0x1);

        p->gpio_interrupts.interrupt_polarity = (gpio_flags >> 1) & 0x3;

        p->gpio_interrupts.shared_interrupt = (gpio_flags >> 3) & 0x1;
        p->gpio_interrupts.wake_interrupt = (gpio_flags >> 4) & 0x1;

        p->gpio_interrupts.pin_config = pin_config;
        p->gpio_interrupts.pin_number = pin_number;

        int irq = 0;
        if (p->gpio_interrupts.level_interrupt) {
            switch (p->gpio_interrupts.interrupt_polarity) {
                case 0:
                    irq = IRQ_TYPE_LEVEL_HIGH;
                    break;
                case 1:
                    irq = IRQ_TYPE_LEVEL_LOW;
                    break;
                default:
                    irq = IRQ_TYPE_LEVEL_LOW;
                    break;
            }
        } else {
            switch (p->gpio_interrupts.interrupt_polarity) {
                /* ActiveHigh is the rising edge, ActiveLow the falling edge (Linux acpi_dev_get_irq_type) */
                case 0:
                    irq = IRQ_TYPE_EDGE_RISING;
                    break;
                case 1:
                    irq = IRQ_TYPE_EDGE_FALLING;
                    break;
                case 2:
                    irq = IRQ_TYPE_EDGE_BOTH;
                    break;
                default:
                    irq = IRQ_TYPE_EDGE_FALLING;
                    break;
            }
        }
        p->gpio_interrupts.irq_type = irq;
    }

    if (gpio_type == 1 && !p->found_gpio_io) {
        /* GPIOIo */
        p->found_gpio_io = true;

        p->gpio_io.resource_consumer = flags & 0x1;
        p->gpio_io.io_restriction = gpio_flags & 0x3;
        p->gpio_io.sharing = (gpio_flags >> 3) & 0x1;

        p->gpio_io.pin_config = pin_config;
        p->gpio_io.pin_number = pin_number;
    }
}

void vi2c_acpi_parse(VoodooI2CACPIResourcesParser* parser, const uint8_t* res, uint32_t size) {
    uint64_t offset = 0;

    while (offset < size) {
        const uint8_t opcode = res[offset];

        if (!(opcode & 0x80)) {
            /* Small resource: bits 6:3 are the type, bits 2:0 the number of data bytes that follow the tag.
               Treating it as a large one (3-byte header, 16-bit length) made the walk lose its place at the
               first IRQ, DMA or I/O descriptor and skip the I2C and GPIO descriptors behind it. */
            if ((opcode >> 3) == 0x0F)   /* End Tag */
                return;
            offset += (uint64_t) (opcode & 7) + 1;
            continue;
        }

        /* Large resource: tag, 16-bit length, then the data */
        if ((uint64_t) size - offset < 3)
            return;
        const uint16_t len = rd16(res + offset + 1);
        uint64_t end = offset + 3 + (uint64_t) len;
        if (end > size)
            end = size;   /* a truncated last descriptor is read as far as it goes */

        /* The fields of a descriptor must lie inside the descriptor: reading into the next one gives a pin
           number or an address that belongs to something else. */
        if (opcode == 0x8c)
            parse_gpio(parser, res, (uint32_t) offset, (uint32_t) end);
        if (opcode == 0x8e)
            parse_serial_bus(parser, res, (uint32_t) offset, (uint32_t) end);

        offset += (uint64_t) len + 3;
    }
}
