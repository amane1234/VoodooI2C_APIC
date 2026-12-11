// libFuzzer target: the C ACPI resource parser on arbitrary bytes in an exact-size heap buffer. Firmware
// controls these bytes. ASan reports any read outside the buffer; the checks below pin the invariants of what
// the parser may report.

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "VoodooI2CACPIResourcesParser.h"
#include "linuxirq.hpp"

#define REQUIRE(c) do { if (!(c)) __builtin_trap(); } while (0)

int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
    if (size > 0x20000)
        return 0;
    uint8_t* copy = (uint8_t*) malloc(size ? size : 1);
    memcpy(copy, data, size);

    VoodooI2CACPIResourcesParser p;
    vi2c_acpi_init(&p);
    vi2c_acpi_parse(&p, copy, (uint32_t) size);

    if (p.found_gpio_interrupts) {
        REQUIRE(p.gpio_interrupts.pin_number != 0xFFFF);
        REQUIRE(p.gpio_interrupts.irq_type != 0);
        REQUIRE(((p.gpio_interrupts.irq_type & IRQ_TYPE_LEVEL_MASK) != 0) == p.gpio_interrupts.level_interrupt);
    }
    if (p.found_gpio_io)
        REQUIRE(p.gpio_io.pin_number != 0xFFFF);

    /* a second run over the same bytes gives the same answer */
    VoodooI2CACPIResourcesParser q;
    vi2c_acpi_init(&q);
    vi2c_acpi_parse(&q, copy, (uint32_t) size);
    REQUIRE(p.found_i2c == q.found_i2c && p.i2c_info.address == q.i2c_info.address &&
            p.gpio_interrupts.pin_number == q.gpio_interrupts.pin_number);
    free(copy);
    return 0;
}
