// Truth-table test for the interrupt policy (irq.rs). REF_* below is the interrupt selection of VoodooI2CDeviceNub as it
// was before the policy moved to C (getDeviceResources, validateAPICInterrupt, attach, getInterruptType at
// commit bcba6cb), transcribed with the IOKit calls replaced by the inputs of the case. The test enumerates every
// combination of what the firmware declares, the boot arguments and the pad state, runs the original and the
// shim-shaped composition of the C functions, and requires the same state, the same Interrupt Mode property
// and the same log lines.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <string>
#include <vector>

#include "VoodooI2CIrqPolicy.h"
#include "linuxirq.hpp"

namespace {

struct Case {
    bool crs_i2c, dsm_i2c, crs_gpio, dsm_gpio;
    bool pin_present;
    uint16_t pin;
    bool force_apic, force_polling_arg, pci_present, pci_prop;
    bool gpio_controller, pad_usable;
    uint16_t gpio_pin;
    int gpio_irq;
};

struct Outcome {
    int resources_ret = -1;            // getDeviceResources(): 0 success, 1 not found
    int attach_ret = -1;               // attach(): 0 success, 1 no GPIO controller
    bool has_apic = false, has_gpio = false;
    uint16_t apic_fallback_pin = 0, gpio_pin = 0;
    int gpio_irq = 0;
    bool gpio_released = false, pad_unusable_property = false, pad_queried = false;
    std::string mode;
    bool level = false;                // getInterruptType for the final state
    std::vector<std::string> logs;
    bool operator==(const Outcome& o) const {
        return resources_ret == o.resources_ret && attach_ret == o.attach_ret && has_apic == o.has_apic &&
               has_gpio == o.has_gpio && apic_fallback_pin == o.apic_fallback_pin && gpio_pin == o.gpio_pin &&
               gpio_irq == o.gpio_irq && gpio_released == o.gpio_released &&
               pad_unusable_property == o.pad_unusable_property && pad_queried == o.pad_queried && mode == o.mode &&
               level == o.level && logs == o.logs;
    }
};

std::string fmt(const char* f, unsigned a = 0, unsigned b = 0, unsigned c = 0) {
    char buf[200];
    snprintf(buf, sizeof(buf), f, a, b, c);
    return buf;
}

// ---- the original, transcribed ----

struct RefNub {
    const Case& in;
    Outcome& out;
    bool has_apic_interrupts = false, has_gpio_interrupts = false;
    uint16_t apic_fallback_pin = 0, gpio_pin = 0;
    int gpio_irq = 0;
    bool gpio_controller_held = false;

    RefNub(const Case& c, Outcome& o) : in(c), out(o) {}

    bool validateAPICInterrupt(bool prefer_gpio) {   // returns kIOReturnSuccess
        const uint16_t* interrupt_pin = nullptr;
        uint16_t value = in.pin;
        if (in.pin_present)
            interrupt_pin = &value;
        if (interrupt_pin) {
            if (*interrupt_pin > 0x2f && prefer_gpio && !in.force_apic) {
                apic_fallback_pin = *interrupt_pin;
                out.logs.push_back(fmt("APIC interrupt pin 0x%x is above 0x2f, trying the GPIO interrupt first", *interrupt_pin));
                return false;
            }
            has_apic_interrupts = true;
            if (*interrupt_pin <= 0x2f)
                out.logs.push_back(fmt("Found valid APIC interrupt pin (0x%x)", *interrupt_pin));
            else
                out.logs.push_back(fmt("Using APIC interrupt pin above 0x2f (0x%x)", *interrupt_pin));
            return true;
        }
        return false;
    }

    int getDeviceResources() {
        struct P { bool found_i2c, found_gpio_interrupts; };
        P crs_parser = {in.crs_i2c, in.crs_gpio}, dsm_parser = {in.dsm_i2c, in.dsm_gpio}, resource_parser;

        if (!crs_parser.found_i2c && !dsm_parser.found_i2c) {
            out.logs.push_back("Could not find an I2C Serial Bus declaration");
            return 1;
        }

        bool use_crs_resources = true;

        if (!crs_parser.found_i2c || (dsm_parser.found_i2c && dsm_parser.found_gpio_interrupts)) {
            out.logs.push_back("Prefer resources from _DSM or XDSM method");
            use_crs_resources = false;
        }

        resource_parser = use_crs_resources ? crs_parser : dsm_parser;

        if (validateAPICInterrupt(resource_parser.found_gpio_interrupts))
            return 0;

        bool force_polling = in.force_polling_arg;
        force_polling = force_polling || (in.pci_present && in.pci_prop);

        if (force_polling) {
            out.logs.push_back("Forced polling mode, skipping GPIO interrupts");
            return 0;
        }

        if (resource_parser.found_gpio_interrupts) {
            out.logs.push_back("Found valid GPIO interrupts");
            has_gpio_interrupts = true;
            gpio_pin = in.gpio_pin;
            gpio_irq = in.gpio_irq;
        }

        if (!has_apic_interrupts && !has_gpio_interrupts)
            out.logs.push_back("Warning: Could not find any APIC nor GPIO interrupts");

        return 0;
    }

    int attach() {
        const char* interruptMode = nullptr;

        if (getDeviceResources() != 0)
            return 2;

        if (has_gpio_interrupts) {
            gpio_controller_held = in.gpio_controller;
            if (!gpio_controller_held) {
                out.logs.push_back("Could not find GPIO controller, exiting");
                return 1;
            }

            interruptMode = "GPIO";

            if (apic_fallback_pin && (out.pad_queried = true, !in.pad_usable)) {
                out.logs.push_back(fmt("GPIO pin 0x%x cannot be set up for IRQ type 0x%x, switching to APIC pin 0x%x", gpio_pin, gpio_irq, apic_fallback_pin));
                gpio_controller_held = false;
                out.gpio_released = true;
                has_gpio_interrupts = false;
                has_apic_interrupts = true;
                out.pad_unusable_property = true;
                interruptMode = "APIC";
            }
        } else if (has_apic_interrupts) {
            interruptMode = "APIC";
        } else {
            interruptMode = "Polling";
        }

        out.mode = interruptMode;
        return 0;
    }

    bool isLevel() const { return (gpio_irq & IRQ_TYPE_LEVEL_MASK) != 0; }
};

// ---- the C policy, composed the way VoodooI2CDeviceNub.cpp composes it ----

struct CoreNub {
    const Case& in;
    Outcome& out;
    bool has_apic_interrupts = false, has_gpio_interrupts = false;
    uint16_t apic_fallback_pin = 0, gpio_pin = 0;
    int gpio_irq = 0;
    bool gpio_controller_held = false;

    CoreNub(const Case& c, Outcome& o) : in(c), out(o) {}

    bool validateAPICInterrupt(bool prefer_gpio) {
        const vi2c_apic_decision decision = vi2c_irq_decide_apic(in.pin_present, in.pin, prefer_gpio, in.force_apic);
        switch (decision.verdict) {
            case VI2C_APIC_DEFERRED:
                apic_fallback_pin = decision.apic_fallback_pin;
                out.logs.push_back(fmt("APIC interrupt pin 0x%x is above 0x2f, trying the GPIO interrupt first", in.pin));
                break;
            case VI2C_APIC_VALID:
                out.logs.push_back(fmt("Found valid APIC interrupt pin (0x%x)", in.pin));
                break;
            case VI2C_APIC_HIGH_PIN_USED:
                out.logs.push_back(fmt("Using APIC interrupt pin above 0x2f (0x%x)", in.pin));
                break;
            default:
                break;
        }
        if (!decision.use_apic)
            return false;
        has_apic_interrupts = true;
        return true;
    }

    int getDeviceResources() {
        const vi2c_res_choice choice = vi2c_irq_select_resources(in.crs_i2c, in.dsm_i2c, in.dsm_gpio);
        if (choice == VI2C_RES_NONE) {
            out.logs.push_back("Could not find an I2C Serial Bus declaration");
            return 1;
        }
        if (choice == VI2C_RES_DSM)
            out.logs.push_back("Prefer resources from _DSM or XDSM method");
        const bool found_gpio = choice == VI2C_RES_CRS ? in.crs_gpio : in.dsm_gpio;

        if (validateAPICInterrupt(found_gpio))
            return 0;

        const vi2c_gpio_decision gpio = vi2c_irq_decide_gpio(has_apic_interrupts, in.force_polling_arg,
                                                             in.pci_present && in.pci_prop, found_gpio);
        if (gpio.forced_polling) {
            out.logs.push_back("Forced polling mode, skipping GPIO interrupts");
            return 0;
        }
        if (gpio.use_gpio) {
            out.logs.push_back("Found valid GPIO interrupts");
            has_gpio_interrupts = true;
            gpio_pin = in.gpio_pin;
            gpio_irq = in.gpio_irq;
        }
        if (gpio.warn_polling)
            out.logs.push_back("Warning: Could not find any APIC nor GPIO interrupts");
        return 0;
    }

    int attach() {
        if (getDeviceResources() != 0)
            return 2;

        if (has_gpio_interrupts) {
            gpio_controller_held = in.gpio_controller;
            if (!gpio_controller_held && apic_fallback_pin) {
                out.logs.push_back("Could not find GPIO controller");
            } else if (!gpio_controller_held) {
                out.logs.push_back("Could not find GPIO controller, exiting");
                return 1;
            }
        }

        bool pad_usable = true;
        if (vi2c_irq_pad_check_needed(has_gpio_interrupts, apic_fallback_pin)) {
            out.pad_queried = gpio_controller_held;
            pad_usable = gpio_controller_held && in.pad_usable;
        }
        const vi2c_attach_decision decision = vi2c_irq_decide_attach(has_gpio_interrupts, has_apic_interrupts, apic_fallback_pin, pad_usable);

        if (decision.switched_to_apic) {
            out.logs.push_back(fmt("GPIO pin 0x%x cannot be set up for IRQ type 0x%x, switching to APIC pin 0x%x", gpio_pin, gpio_irq, apic_fallback_pin));
            gpio_controller_held = false;
            out.gpio_released = true;
            has_gpio_interrupts = false;
            has_apic_interrupts = true;
            out.pad_unusable_property = true;
        }
        out.mode = vi2c_irq_mode_name(decision.mode);
        return 0;
    }

    bool isLevel() const { return vi2c_irq_gpio_is_level(gpio_irq); }
};

template <class N>
Outcome run(const Case& c) {
    Outcome o;
    N nub(c, o);
    int r = nub.attach();
    o.resources_ret = r == 2 ? 1 : 0;
    o.attach_ret = r == 2 ? 0 : r;
    o.has_apic = nub.has_apic_interrupts;
    o.has_gpio = nub.has_gpio_interrupts;
    o.apic_fallback_pin = nub.apic_fallback_pin;
    o.gpio_pin = nub.gpio_pin;
    o.gpio_irq = nub.gpio_irq;
    o.level = nub.isLevel();
    return o;
}

int failures = 0;
#define CHECK(c) do { if (!(c)) { failures++; fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #c); } } while (0)

} // namespace

int main() {
    static const struct { bool present; uint16_t pin; } pins[] = {
        {false, 0}, {true, 0}, {true, 1}, {true, 0x2f}, {true, 0x30}, {true, 0x33}, {true, 0xFFFF},
    };
    static const int irqs[] = {IRQ_TYPE_EDGE_RISING, IRQ_TYPE_EDGE_FALLING, IRQ_TYPE_EDGE_BOTH, IRQ_TYPE_LEVEL_HIGH, IRQ_TYPE_LEVEL_LOW};
    unsigned long cases = 0, apic = 0, gpio = 0, polling = 0, switched = 0, deferred = 0, forced = 0, not_found = 0, no_controller = 0, new_fallback = 0;

    for (unsigned bits = 0; bits < (1u << 11); bits++) {
        for (const auto& pin : pins) {
            for (int irq : irqs) {
                Case c;
                c.crs_i2c = bits & 1;
                c.dsm_i2c = bits & 2;
                c.crs_gpio = bits & 4;
                c.dsm_gpio = bits & 8;
                c.force_apic = bits & 16;
                c.force_polling_arg = bits & 32;
                c.pci_present = bits & 64;
                c.pci_prop = bits & 128;
                c.gpio_controller = bits & 256;
                c.pad_usable = bits & 512;
                c.pin_present = pin.present;
                c.pin = pin.pin;
                c.gpio_pin = static_cast<uint16_t>((bits >> 10) ? 0x20 : 0x1B);
                c.gpio_irq = irq;
                Outcome a = run<RefNub>(c);
                Outcome b = run<CoreNub>(c);
                // Deliberately different: with an APIC pin held back, a missing GPIO controller no longer gives up
                // the device
                if (a.attach_ret && a.apic_fallback_pin) {
                    new_fallback++;
                    CHECK(b.attach_ret == 0 && b.mode == "APIC" && b.has_apic && !b.has_gpio && !b.pad_queried);
                    continue;
                }
                cases++;
                if (!(a == b)) {
                    failures++;
                    fprintf(stderr, "mismatch: bits 0x%x pin %d/0x%x irq %d: mode ref '%s' core '%s', logs %zu vs %zu\n",
                            bits, c.pin_present, c.pin, irq, a.mode.c_str(), b.mode.c_str(), a.logs.size(), b.logs.size());
                    if (failures > 5) return 1;
                }
                if (a.mode == "APIC") apic++;
                if (a.mode == "GPIO") gpio++;
                if (a.mode == "Polling") polling++;
                if (a.gpio_released) switched++;
                if (a.apic_fallback_pin) deferred++;
                if (a.resources_ret) not_found++;
                if (a.attach_ret) no_controller++;
                for (const std::string& l : a.logs) if (l.rfind("Forced polling", 0) == 0) forced++;
            }
        }
    }
    printf("%lu cases identical to the original (APIC %lu, GPIO %lu, polling %lu; %lu pad switches, %lu deferred pins, %lu forced polling, %lu without I2C, %lu without GPIO controller), %lu use the APIC pin without a GPIO controller\n",
           cases, apic, gpio, polling, switched, deferred, forced, not_found, no_controller, new_fallback);
    CHECK(new_fallback && apic && gpio && polling && switched && deferred && forced && not_found && no_controller);

    // spot checks of the documented behaviour
    {
        // Dell Comet Lake-U touchpad: APIC pin 0x33, GPIO interrupt declared, pad locked by the BIOS
        Case c = {true, false, true, false, true, 0x33, false, false, false, false, true, false, 0x1B, IRQ_TYPE_LEVEL_LOW};
        Outcome o = run<CoreNub>(c);
        CHECK(o.mode == "APIC" && o.gpio_released && o.pad_unusable_property && o.has_apic && !o.has_gpio);
        c.pad_usable = true;
        o = run<CoreNub>(c);
        CHECK(o.mode == "GPIO" && o.has_gpio && o.apic_fallback_pin == 0x33 && o.level);
        c.force_apic = true;
        o = run<CoreNub>(c);
        CHECK(o.mode == "APIC" && o.apic_fallback_pin == 0);
        c.force_apic = false;
        c.force_polling_arg = true;
        o = run<CoreNub>(c);
        CHECK(o.mode == "Polling");
    }
    // the pad state only matters when an APIC pin was held back: without one, an unusable pad changes nothing
    {
        vi2c_attach_decision d = vi2c_irq_decide_attach(true, false, 0, false);
        CHECK(d.mode == VI2C_IRQ_GPIO && !d.switched_to_apic);
        d = vi2c_irq_decide_attach(true, false, 0x33, false);
        CHECK(d.mode == VI2C_IRQ_APIC && d.switched_to_apic);
        d = vi2c_irq_decide_attach(true, false, 0x33, true);
        CHECK(d.mode == VI2C_IRQ_GPIO && !d.switched_to_apic);
        d = vi2c_irq_decide_attach(false, true, 0, false);
        CHECK(d.mode == VI2C_IRQ_APIC && !d.switched_to_apic);
        d = vi2c_irq_decide_attach(false, false, 0, true);
        CHECK(d.mode == VI2C_IRQ_POLLING);
    }
    printf("%s\n", failures ? "FAILED" : "all policy checks passed");
    return failures ? 1 : 0;
}
