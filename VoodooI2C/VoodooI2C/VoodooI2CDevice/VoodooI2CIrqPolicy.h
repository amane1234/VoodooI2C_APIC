//
//  VoodooI2CIrqPolicy.h
//  VoodooI2C
//
//  Which interrupt a VoodooI2C device nub uses: the APIC line, a GPIO pin through VoodooGPIO, or polling.
//  The decisions that used to be spread over VoodooI2CDeviceNub::getDeviceResources(), validateAPICInterrupt()
//  and attach(), as pure functions of what the ACPI tables declare, the boot arguments and (for one case)
//  whether VoodooGPIO can program the pad. Plain C with no IOKit; Tests/IrqPolicyTests.cpp checks the whole
//  truth table against the original code.
//
//  The kext links the Rust port of VoodooI2CIrqPolicy.c (VoodooI2CCoreRust/), which exports these same functions;
//  the C file is the reference and is what `make -C Tests test` builds.
//

#ifndef VoodooI2CIrqPolicy_h
#define VoodooI2CIrqPolicy_h

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* An APIC pin above this is only a fallback when the device also declares a GPIO interrupt */
#define VI2C_APIC_PIN_LIMIT 0x2f

typedef enum {
    VI2C_RES_NONE = 0,  /* neither _CRS nor _DSM declares an I2C slave */
    VI2C_RES_CRS,
    VI2C_RES_DSM
} vi2c_res_choice;

/* Which resource template to use: _CRS unless it declares no I2C slave, or the _DSM one declares both an I2C
 * slave and a GPIO interrupt */
vi2c_res_choice vi2c_irq_select_resources(bool crs_found_i2c, bool dsm_found_i2c, bool dsm_found_gpio_int);

typedef enum {
    VI2C_APIC_NONE = 0,         /* no interrupt specifier: APIC is not available */
    VI2C_APIC_DEFERRED,         /* pin above 0x2f with a GPIO interrupt available: try GPIO first */
    VI2C_APIC_VALID,            /* pin up to 0x2f */
    VI2C_APIC_HIGH_PIN_USED     /* pin above 0x2f, taken because there is nothing better (or forced) */
} vi2c_apic_verdict;

typedef struct {
    vi2c_apic_verdict verdict;
    bool use_apic;              /* the nub uses the APIC interrupt (VALID or HIGH_PIN_USED) */
    uint16_t apic_fallback_pin; /* the held back pin for DEFERRED, otherwise 0 */
} vi2c_apic_decision;

/* have_pin: the first interrupt specifier of the ACPI device has at least two bytes; pin: its value.
 * prefer_gpio: the selected resources declare a GPIO interrupt. force_apic: -vi2c-force-apic. */
vi2c_apic_decision vi2c_irq_decide_apic(bool have_pin, uint16_t pin, bool prefer_gpio, bool force_apic);

typedef struct {
    bool forced_polling;        /* -vi2c-force-polling or the force-polling property: no GPIO interrupt */
    bool use_gpio;
    bool warn_polling;          /* neither APIC nor GPIO: the satellite will poll if it can */
} vi2c_gpio_decision;

/* Runs when the APIC interrupt was not taken */
vi2c_gpio_decision vi2c_irq_decide_gpio(bool has_apic, bool force_polling_arg, bool force_polling_property,
                                        bool found_gpio_interrupt);

typedef enum {
    VI2C_IRQ_POLLING = 0,
    VI2C_IRQ_APIC,
    VI2C_IRQ_GPIO
} vi2c_irq_mode;

/* Whether attach() must ask VoodooGPIO if the pad can be set up: a GPIO interrupt with an APIC pin held back */
bool vi2c_irq_pad_check_needed(bool has_gpio, uint16_t apic_fallback_pin);

typedef struct {
    vi2c_irq_mode mode;
    bool switched_to_apic;      /* GPIO was chosen but the pad is locked: the APIC fallback is used instead */
} vi2c_attach_decision;

/* pad_usable is only looked at when vi2c_irq_pad_check_needed() is true */
vi2c_attach_decision vi2c_irq_decide_attach(bool has_gpio, bool has_apic, uint16_t apic_fallback_pin, bool pad_usable);

/* The value of the "Interrupt Mode" property */
const char* vi2c_irq_mode_name(vi2c_irq_mode mode);

/* getInterruptType() for a GPIO interrupt: level (true) or edge (false) triggered, from the IRQ_TYPE_* value */
bool vi2c_irq_gpio_is_level(int gpio_irq);

#ifdef __cplusplus
}
#endif

#endif /* VoodooI2CIrqPolicy_h */
