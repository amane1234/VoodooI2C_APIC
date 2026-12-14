// The ACPI resource parser as it was before the C port (commit bcba6cb: VoodooI2CACPIResourcesParser.hpp and
// .cpp), kept for the differential test. Only the include lines were removed and the code wrapped in a
// namespace, so it can coexist with the C version.

#ifndef ACPI_REFERENCE_HPP
#define ACPI_REFERENCE_HPP

#include <stdint.h>
#include <string.h>

#include "linuxirq.hpp"

namespace ref {

//
//  VoodooI2CACPIResourcesParser.hpp
//  VoodooI2C
//
//  Created by CoolStar on 8/15/17.
//  Copyright © 2017 CoolStar. All rights reserved.
//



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

class VoodooI2CACPIResourcesParser {
public:
    bool found_i2c;
    bool found_gpio_interrupts;
    bool found_gpio_io;
    
    i2c_info i2c_info;
    gpio_int_info gpio_interrupts;
    gpio_io_info gpio_io;
    
    VoodooI2CACPIResourcesParser();
    void parseACPIResources(uint8_t const* res, uint32_t offset, uint32_t sz);
private:
    void parseACPISerialBus(uint8_t const* res, uint32_t offset, uint32_t sz);
    void parseACPIGPIO(uint8_t const* res, uint32_t offset, uint32_t sz);
};


//
//  VoodooI2CACPIResourcesParser.cpp
//  VoodooI2C
//
//  Created by CoolStar on 8/15/17.
//  Copyright © 2017 CoolStar. All rights reserved.
//

// Demo Standalone Program: https://ghostbin.com/paste/tqt73



VoodooI2CACPIResourcesParser::VoodooI2CACPIResourcesParser() {
    found_gpio_interrupts = false;
    found_i2c = false;
}

void VoodooI2CACPIResourcesParser::parseACPISerialBus(uint8_t const* res, uint32_t offset, uint32_t sz) {
    if (found_i2c)
        return;
    if (offset >= sz)
        return;
    uint8_t opcode = res[offset];
    if (opcode != 0x8e)
        return;
    
    uint16_t len;
    memcpy(&len, res + offset + 1, sizeof(uint16_t));
    
    uint8_t bustype = res[offset + 5];
    if (bustype != 1)
        return; // Only support I2C. Bus type 2 = SPI, 3 = UART
    
    uint8_t flags = res[offset + 6];
    
    uint16_t tflags;
    memcpy(&tflags, res + offset + 7, sizeof(uint16_t));
    
    /*uint16_t datalen;
    memcpy(&datalen, res + offset + 10, sizeof(uint16_t));*/
    
    if (bustype == 1) {
        found_i2c = true;
        
        i2c_info.resource_consumer = (flags >> 1) & 0x1;
        i2c_info.device_initiated = flags & 0x1;
        i2c_info.address_mode_10Bit = tflags & 0x1;
        
        uint32_t busspeed;
        memcpy(&busspeed, res + offset + 12, sizeof(uint32_t));
        i2c_info.bus_speed = busspeed;
        
        uint16_t address;
        memcpy(&address, res + offset + 16, sizeof(uint16_t));
        i2c_info.address = address;
        
        /*uint8_t i2cLen = len - (12 + datalen - 3);
        
        char *i2cBus = (char *)malloc(i2cLen);
        memcpy(i2cBus, res + offset + 12 + datalen, i2cLen);
        IOLog("I2C Bus: %s\n", i2cBus);*/
    }
}

void VoodooI2CACPIResourcesParser::parseACPIGPIO(uint8_t const* res, uint32_t offset, uint32_t sz) {
    // DEVIATION from the original: no early return on found_gpio_interrupts (see the per-kind guards below)
    if (offset >= sz)
        return;
    
    uint8_t opcode = res[offset];
    if (opcode != 0x8c)
        return;
    
    uint16_t len;
    memcpy(&len, res + offset + 1, sizeof(uint16_t));
    
    uint8_t gpio_type = res[offset + 4];
    uint8_t flags = res[offset + 5];
    
    uint8_t gpio_flags = res[offset + 7];
    
    uint8_t pin_config = res[offset + 9];
    
    uint16_t pin_offset;
    memcpy(&pin_offset, res + offset + 14, sizeof(uint16_t));
    
    /*uint16_t resourceOffset;
    memcpy(&resourceOffset, res + offset + 17, sizeof(uint16_t));
    
    uint16_t vendorOffset;
    memcpy(&vendorOffset, res + offset + 19, sizeof(uint16_t));*/
    
    uint16_t pin_number;
    memcpy(&pin_number, res + offset + pin_offset, sizeof(uint16_t));
    
    if (pin_number == 0xFFFF) // pinNumber 0xFFFF is invalid
        return;
    
    /*char *gpioController = (char *)malloc(vendorOffset - resourceOffset);
    memcpy(gpioController, res + offset + resourceOffset, vendorOffset - resourceOffset);
    IOLog("GPIO Controller: %s\n", gpioController);*/
    
    if (gpio_type == 0 && !found_gpio_interrupts) {
        // GPIOInt
        
        found_gpio_interrupts = true;
        
        gpio_interrupts.resource_consumer = flags & 0x1;
        gpio_interrupts.level_interrupt = !(gpio_flags & 0x1);
        
        gpio_interrupts.interrupt_polarity = (gpio_flags >> 1) & 0x3;
        
        gpio_interrupts.shared_interrupt = (gpio_flags >> 3) & 0x1;
        gpio_interrupts.wake_interrupt = (gpio_flags >> 4) & 0x1;
        
        gpio_interrupts.pin_config = pin_config;
        gpio_interrupts.pin_number = pin_number;
        
        int irq = 0;
        if (gpio_interrupts.level_interrupt) {
            switch (gpio_interrupts.interrupt_polarity) {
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
            switch (gpio_interrupts.interrupt_polarity) {
                // DEVIATION from the original: ActiveHigh is the rising edge (Linux acpi_dev_get_irq_type)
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
        gpio_interrupts.irq_type = irq;
    }
    
    if (gpio_type == 1 && !found_gpio_io) {
        // GPIOIo
        
        found_gpio_io = true;
        
        gpio_io.resource_consumer = flags & 0x1;
        gpio_io.io_restriction = gpio_flags & 0x3;
        gpio_io.sharing = (gpio_flags >> 3) & 0x1;
        
        gpio_io.pin_config = pin_config;
        gpio_io.pin_number = pin_number;
    }
}

void VoodooI2CACPIResourcesParser::parseACPIResources(uint8_t const* res, uint32_t offset, uint32_t sz) {
    if (offset >= sz)
        return;
    
    uint8_t opcode = res[offset];
    
    uint16_t len;
    memcpy(&len, res + offset + 1, sizeof(uint16_t));
    
    if (opcode == 0x8c)
        parseACPIGPIO(res, offset, sz);
    if (opcode == 0x8e)
        parseACPISerialBus(res, offset, sz);
    
    offset += (len + 3);
    parseACPIResources(res, offset, sz);
}

} // namespace ref

#endif
