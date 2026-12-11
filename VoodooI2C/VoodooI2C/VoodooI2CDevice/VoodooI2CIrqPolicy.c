//
//  VoodooI2CIrqPolicy.c
//  VoodooI2C
//
//  See VoodooI2CIrqPolicy.h.
//

#include "VoodooI2CIrqPolicy.h"
#include "../../../Dependencies/VoodooI2CACPIResourcesParser/linuxirq.hpp"

vi2c_res_choice vi2c_irq_select_resources(bool crs_found_i2c, bool dsm_found_i2c, bool dsm_found_gpio_int) {
    if (!crs_found_i2c && !dsm_found_i2c)
        return VI2C_RES_NONE;

    if (!crs_found_i2c || (dsm_found_i2c && dsm_found_gpio_int))
        return VI2C_RES_DSM;

    return VI2C_RES_CRS;
}

vi2c_apic_decision vi2c_irq_decide_apic(bool have_pin, uint16_t pin, bool prefer_gpio, bool force_apic) {
    vi2c_apic_decision d = {VI2C_APIC_NONE, false, 0};

    if (!have_pin)
        return d;

    /*
     * A pin above 0x2f is only worth trying when there is nothing better. If the device also declares a GPIO
     * interrupt, keep the upstream behaviour and use it: on most machines such pins are not routed, APIC
     * registration still succeeds and the device would get no interrupts at all (there is no fallback).
     * -vi2c-force-apic overrides this.
     */
    if (pin > VI2C_APIC_PIN_LIMIT && prefer_gpio && !force_apic) {
        /* Kept as a fallback: attach() switches to it if VoodooGPIO cannot program the GPIO pad */
        d.verdict = VI2C_APIC_DEFERRED;
        d.apic_fallback_pin = pin;
        return d;
    }

    d.use_apic = true;
    d.verdict = pin <= VI2C_APIC_PIN_LIMIT ? VI2C_APIC_VALID : VI2C_APIC_HIGH_PIN_USED;
    return d;
}

vi2c_gpio_decision vi2c_irq_decide_gpio(bool has_apic, bool force_polling_arg, bool force_polling_property,
                                        bool found_gpio_interrupt) {
    vi2c_gpio_decision d = {false, false, false};

    if (force_polling_arg || force_polling_property) {
        d.forced_polling = true;
        return d;
    }

    d.use_gpio = found_gpio_interrupt;
    d.warn_polling = !has_apic && !d.use_gpio;
    return d;
}

bool vi2c_irq_pad_check_needed(bool has_gpio, uint16_t apic_fallback_pin) {
    return has_gpio && apic_fallback_pin;
}

vi2c_attach_decision vi2c_irq_decide_attach(bool has_gpio, bool has_apic, uint16_t apic_fallback_pin, bool pad_usable) {
    vi2c_attach_decision d = {VI2C_IRQ_POLLING, false};

    if (has_gpio) {
        d.mode = VI2C_IRQ_GPIO;
        if (vi2c_irq_pad_check_needed(has_gpio, apic_fallback_pin) && !pad_usable) {
            /* The BIOS locked the pad for its own (APIC) routing, so GPIO mode would use the wrong polarity and
               storm. The APIC route the BIOS set up is the one that works. */
            d.mode = VI2C_IRQ_APIC;
            d.switched_to_apic = true;
        }
    } else if (has_apic) {
        d.mode = VI2C_IRQ_APIC;
    }

    return d;
}

const char* vi2c_irq_mode_name(vi2c_irq_mode mode) {
    switch (mode) {
        case VI2C_IRQ_GPIO: return "GPIO";
        case VI2C_IRQ_APIC: return "APIC";
        case VI2C_IRQ_POLLING:
        default:            return "Polling";
    }
}

bool vi2c_irq_gpio_is_level(int gpio_irq) {
    return (gpio_irq & IRQ_TYPE_LEVEL_MASK) != 0;
}
