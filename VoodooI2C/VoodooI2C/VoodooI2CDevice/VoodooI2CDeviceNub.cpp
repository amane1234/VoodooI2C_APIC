//
//  VoodooI2CDeviceNub.cpp
//  VoodooI2C
//
//  Created by Alexandre on 07/08/2017.
//  Copyright © 2017 Alexandre Daoud. All rights reserved.
//

#include "../VoodooI2CController/VoodooI2CControllerDriver.hpp"
#include "VoodooI2CDeviceNub.hpp"
#include "VoodooI2CIrqPolicy.h"
#include "VoodooI2CPinList.h"

#include <Availability.h>

#ifndef __ACIDANTHERA_MAC_SDK
#error "This kext SDK is unsupported. Download from https://github.com/acidanthera/MacKernelSDK"
#endif

constexpr UInt16 kVoodooI2CMax7BitAddress = 0x7F;
constexpr UInt16 kVoodooI2CMax10BitAddress = 0x3FF;

#define super IOService
OSDefineMetaClassAndStructors(VoodooI2CDeviceNub, IOService);

bool VoodooI2CDeviceNub::attach(IOService* provider, IOService* child) {
    const char *interruptMode = nullptr;

    if (!super::attach(provider))
        return false;

    controller_name = provider->getName();
    setProperty("acpi-device", child);
    acpi_device = OSDynamicCast(IOACPIPlatformDevice, child);

    // super::attach() succeeded, so a failure below has to detach again: the caller never detaches a nub whose
    // attach() returned false, and it stayed in the registry as a child of the controller
    auto fail = [&]() -> bool {
        super::detach(provider);
        return false;
    };

    if (!acpi_device) {
        IOLog("%s::%s Could not get ACPI device\n", controller_name, child->getName());
        return fail();
    }

    controller = OSDynamicCast(VoodooI2CControllerDriver, provider);

    if (!controller) {
        IOLog("%s::%s Could not get controller\n", controller_name, child->getName());
        return fail();
    }

    if (getDeviceResources() != kIOReturnSuccess) {
        IOLog("%s::%s Could not get device resources\n", controller_name, child->getName());
        return fail();
    }

    if (has_gpio_interrupts) {
        gpio_controller = getGPIOController();

        if (gpio_controller) {
            // Give the GPIO controller some time to load
            IOSleep(500);
        } else if (apic_fallback_pin) {
            // The held back APIC pin does not need VoodooGPIO: use it instead of giving the device up
            IOLog("%s::%s Could not find GPIO controller\n", controller_name, child->getName());
        } else {
            IOLog("%s::%s Could not find GPIO controller, exiting\n", controller_name, child->getName());
            return fail();
        }
    }

    // The pad is only queried when an APIC pin was held back in favour of GPIO (see VoodooI2CIrqPolicy.h)
    const bool pad_usable = vi2c_irq_pad_check_needed(has_gpio_interrupts, apic_fallback_pin) ? (gpio_controller && isGPIOPadUsable()) : true;
    const vi2c_attach_decision decision = vi2c_irq_decide_attach(has_gpio_interrupts, has_apic_interrupts, apic_fallback_pin, pad_usable);

    if (decision.switched_to_apic) {
        // The BIOS locked the pad for its own (APIC) routing, so GPIO mode would use the wrong
        // polarity and storm. The APIC route the BIOS set up is the one that works. (Or there is no VoodooGPIO.)
        IOLog("%s::%s GPIO pin 0x%x cannot be set up for IRQ type 0x%x, switching to APIC pin 0x%x\n", controller_name, child->getName(), gpio_pin, gpio_irq, apic_fallback_pin);
        OSSafeReleaseNULL(gpio_controller);
        has_gpio_interrupts = false;
        has_apic_interrupts = true;
        setProperty("GPIO Pad Unusable", kOSBooleanTrue);
    }
    interruptMode = vi2c_irq_mode_name(decision.mode);

    setProperty("Interrupt Mode", interruptMode);
    setName(child->getName());

    return true;
}

// In the five interrupt calls below, neither GPIO nor APIC selected means polling (forced, or the pin is ignored):
// the ACPI device may still declare an APIC interrupt, which must not be used then

IOReturn VoodooI2CDeviceNub::disableInterrupt(int source) {
    if (has_gpio_interrupts) {
        return gpio_controller->disableInterrupt(gpio_pin);
    } else if (has_apic_interrupts) {
        return acpi_device->disableInterrupt(source);
    }
    return kIOReturnNoInterrupt;
}

IOReturn VoodooI2CDeviceNub::enableInterrupt(int source) {
    if (has_gpio_interrupts) {
        return gpio_controller->enableInterrupt(gpio_pin);
    } else if (has_apic_interrupts) {
        return acpi_device->enableInterrupt(source);
    }
    return kIOReturnNoInterrupt;
}

IOReturn VoodooI2CDeviceNub::evaluateDSM(const char *uuid, UInt32 index, OSObject **result) {
    IOReturn ret;
    uuid_t guid;
    uuid_parse(uuid, guid);

    // convert to mixed-endian
    *(reinterpret_cast<uint32_t *>(guid)) = OSSwapInt32(*(reinterpret_cast<uint32_t *>(guid)));
    *(reinterpret_cast<uint16_t *>(guid) + 2) = OSSwapInt16(*(reinterpret_cast<uint16_t *>(guid) + 2));
    *(reinterpret_cast<uint16_t *>(guid) + 3) = OSSwapInt16(*(reinterpret_cast<uint16_t *>(guid) + 3));

    OSObject *params[] = {
        OSData::withBytes(guid, 16),
        OSNumber::withNumber(I2C_DSM_REVISION, 32),
        OSNumber::withNumber(index, 32),
        OSArray::withCapacity(1),
    };

    if (!params[0] || !params[1] || !params[2] || !params[3]) {
        for (auto &param : params)
            OSSafeReleaseNULL(param);
        return kIOReturnNoMemory;
    }

    ret = acpi_device->evaluateObject("XDSM", result, params, 4);
    if (ret != kIOReturnSuccess) {
        ret = acpi_device->evaluateObject("_DSM", result, params, 4);
    } else {
        IOLog("%s::%s Warning: support for XDSM method is deprecated and will be removed in a future release, please remove related rename.\n", controller_name, getName());
    }

    params[0]->release();
    params[1]->release();
    params[2]->release();
    params[3]->release();
    return ret;
}

IOReturn VoodooI2CDeviceNub::getDeviceResourcesDSM(UInt32 index, OSObject **result) {
    if (evaluateDSM(I2C_DSM_TP7G, DSM_SUPPORT_INDEX, result) != kIOReturnSuccess) {
        IOLog("%s::%s Could not find suitable _DSM or XDSM method\n", getName(), acpi_device->getName());
        return kIOReturnNotFound;
    }

    OSData *data = OSDynamicCast(OSData, *result);

    if (!data || data->getLength() < 1) {
        IOLog("%s::%s Could not get valid return for available TP7G indexes\n", getName(), acpi_device->getName());
        OSSafeReleaseNULL(*result);
        return kIOReturnNotFound;
    }

    UInt8 availableIndex = *(reinterpret_cast<UInt8 const*>(data->getBytesNoCopy()));
    OSSafeReleaseNULL(data);
    *result = nullptr;

    if (!(availableIndex & (1 << index))) {
        IOLog("%s::%s Returned index 0x%x from _DSM or XDSM method is not supported\n", getName(), acpi_device->getName(), availableIndex);
        return kIOReturnUnsupportedMode;
    }

    return evaluateDSM(I2C_DSM_TP7G, index, result);
}

IOReturn VoodooI2CDeviceNub::parseResourcesCRS(VoodooI2CACPIResourcesParser* res_parser) {
    OSObject *result = nullptr;
    OSData *data = nullptr;
    if (acpi_device->evaluateObject("_CRS", &result) != kIOReturnSuccess ||
        !(data = OSDynamicCast(OSData, result))) {
        IOLog("%s::%s Could not find or evaluate _CRS method\n", getName(), acpi_device->getName());
        OSSafeReleaseNULL(result);
        return kIOReturnNotFound;
    }

    uint8_t const* crs = reinterpret_cast<uint8_t const*>(data->getBytesNoCopy());
    vi2c_acpi_parse(res_parser, crs, data->getLength());

    OSSafeReleaseNULL(data);

    IOLog("%s::%s Found valid resources from _CRS method\n", getName(), acpi_device->getName());

    return kIOReturnSuccess;
}

IOReturn VoodooI2CDeviceNub::parseResourcesDSM(VoodooI2CACPIResourcesParser* res_parser) {
    OSObject *result = nullptr;
    OSData *data = nullptr;
    if (getDeviceResourcesDSM(TP7G_RESOURCES_INDEX, &result) != kIOReturnSuccess ||
        !(data = OSDynamicCast(OSData, result))) {
        IOLog("%s::%s Could not retrieve resources from _DSM or XDSM method\n", getName(), acpi_device->getName());
        OSSafeReleaseNULL(result);
        return kIOReturnNotFound;
    }

    uint8_t const* crs = reinterpret_cast<uint8_t const*>(data->getBytesNoCopy());
    vi2c_acpi_parse(res_parser, crs, data->getLength());

    OSSafeReleaseNULL(data);

    IOLog("%s::%s Found valid resources from _DSM or XDSM method\n", getName(), acpi_device->getName());
    return kIOReturnSuccess;
}

IOReturn VoodooI2CDeviceNub::validateAPICInterrupt(bool prefer_gpio) {
    OSArray* interrupt_array;
    OSData* interrupt_data;
    const UInt16* interrupt_pin = nullptr;
    // The pin is read as a 16-bit value, so make sure both bytes are there.
    const bool have_pin = (interrupt_array = OSDynamicCast(OSArray, acpi_device->getProperty(gIOInterruptSpecifiersKey))) &&
                          (interrupt_data = OSDynamicCast(OSData, interrupt_array->getObject(0))) &&
                          (interrupt_pin = reinterpret_cast<const UInt16*>(interrupt_data->getBytesNoCopy(0, sizeof(UInt16))));
    const UInt16 pin = have_pin ? *interrupt_pin : 0;

    // What to do with the pin is decided in VoodooI2CCoreRust/src/irq.rs
    const vi2c_apic_decision decision = vi2c_irq_decide_apic(have_pin, pin, prefer_gpio, checkKernelArg("-vi2c-force-apic"));

    switch (decision.verdict) {
        case VI2C_APIC_DEFERRED:
            apic_fallback_pin = decision.apic_fallback_pin;
            IOLog("%s::%s APIC interrupt pin 0x%x is above 0x2f, trying the GPIO interrupt first (-vi2c-force-apic to use APIC)\n", getName(), acpi_device->getName(), pin);
            break;
        case VI2C_APIC_VALID:
            IOLog("%s::%s Found valid APIC interrupt pin (0x%x)\n", getName(), acpi_device->getName(), pin);
            break;
        case VI2C_APIC_HIGH_PIN_USED:
            // On some machines (e.g. Dell Comet Lake-U, Alps touchpad on GPP_B3 / IRQ 0x33) the BIOS fully locks
            // the pad configuration (PADCFGLOCK) for direct IOxAPIC routing with RXINV = 0, so VoodooGPIO cannot
            // set the pad polarity for GPIO interrupts and the line storms while idle. The APIC route the BIOS
            // set up works on those machines, so it is accepted instead of refused.
            IOLog("%s::%s Using APIC interrupt pin above 0x2f (0x%x)\n", getName(), acpi_device->getName(), pin);
            break;
        case VI2C_APIC_NONE:
        default:
            break;
    }

    if (!decision.use_apic)
        return kIOReturnUnsupported;
    has_apic_interrupts = true;
    return kIOReturnSuccess;
}

IOReturn VoodooI2CDeviceNub::getDeviceResources() {
    VoodooI2CACPIResourcesParser crs_parser, dsm_parser, resource_parser;
    vi2c_acpi_init(&crs_parser);
    vi2c_acpi_init(&dsm_parser);
    vi2c_acpi_init(&resource_parser);

    parseResourcesCRS(&crs_parser);
    parseResourcesDSM(&dsm_parser);

    const vi2c_res_choice choice = vi2c_irq_select_resources(crs_parser.found_i2c, dsm_parser.found_i2c, dsm_parser.found_gpio_interrupts);

    if (choice == VI2C_RES_NONE) {
        IOLog("%s::%s Could not find an I2C Serial Bus declaration\n", getName(), acpi_device->getName());
        return kIOReturnNotFound;
    }

    if (choice == VI2C_RES_DSM)
        IOLog("%s::%s Prefer resources from _DSM or XDSM method\n", getName(), acpi_device->getName());

    resource_parser = choice == VI2C_RES_CRS ? crs_parser : dsm_parser;

    use_10bit_addressing = resource_parser.i2c_info.address_mode_10Bit;
    setProperty("addrWidth", use_10bit_addressing ? 10 : 7, 8);

    i2c_address = resource_parser.i2c_info.address;
    setProperty("i2cAddress", i2c_address, 16);

    setProperty("sclHz", resource_parser.i2c_info.bus_speed, 32);

    // Linux gpiolib_acpi.ignore_interrupt: the interrupt pins in the boot argument vi2c-ignore-interrupt (for
    // example vi2c-ignore-interrupt=0x33,0x5f) are not used, GPIO pin and APIC pin alike: the satellite polls
    {
        char ignore_list[128];
        vi2c_pin_arg_init(ignore_list, sizeof(ignore_list));
        if (PE_parse_boot_argn("vi2c-ignore-interrupt", ignore_list, sizeof(ignore_list))) {
            bool ignored = resource_parser.found_gpio_interrupts && vi2c_pin_in_arg(ignore_list, sizeof(ignore_list), resource_parser.gpio_interrupts.pin_number);

            OSArray* specifiers = OSDynamicCast(OSArray, acpi_device->getProperty(gIOInterruptSpecifiersKey));
            OSData* specifier = specifiers ? OSDynamicCast(OSData, specifiers->getObject(0)) : nullptr;
            const UInt16* apic_pin = specifier ? reinterpret_cast<const UInt16*>(specifier->getBytesNoCopy(0, sizeof(UInt16))) : nullptr;
            if (apic_pin && vi2c_pin_in_arg(ignore_list, sizeof(ignore_list), *apic_pin))
                ignored = true;

            if (ignored) {
                IOLog("%s::%s The interrupt pin is in vi2c-ignore-interrupt, not using APIC nor GPIO interrupts\n", getName(), acpi_device->getName());
                return kIOReturnSuccess;
            }
        }
    }

    // There is actually no way to avoid APIC interrupt if it is valid
    if (validateAPICInterrupt(resource_parser.found_gpio_interrupts) == kIOReturnSuccess)
        return kIOReturnSuccess;

    IOPCIDevice *pci_device { nullptr };

    pci_device = controller->nub->controller->physical_device.pci_device;

    const vi2c_gpio_decision gpio = vi2c_irq_decide_gpio(has_apic_interrupts,
                                                         checkKernelArg("-vi2c-force-polling"),
                                                         pci_device != nullptr && pci_device->getProperty("force-polling") != nullptr,
                                                         resource_parser.found_gpio_interrupts);

    if (gpio.forced_polling) {
        IOLog("%s::%s Forced polling mode, skipping GPIO interrupts\n", getName(), acpi_device->getName());
        return kIOReturnSuccess;
    }

    if (gpio.use_gpio) {
        IOLog("%s::%s Found valid GPIO interrupts\n", getName(), acpi_device->getName());

        setProperty("gpioPin", resource_parser.gpio_interrupts.pin_number, 16);
        setProperty("gpioIRQ", resource_parser.gpio_interrupts.irq_type, 16);

        has_gpio_interrupts = true;
        gpio_pin = resource_parser.gpio_interrupts.pin_number;
        gpio_irq = resource_parser.gpio_interrupts.irq_type;
    }

    if (gpio.warn_polling)
        IOLog("%s::%s Warning: Could not find any APIC nor GPIO interrupts. Your chosen satellite will run in polling mode if implemented.\n", getName(), acpi_device->getName());

    return kIOReturnSuccess;
}

bool VoodooI2CDeviceNub::isGPIOPadUsable() {
    const OSSymbol* function = OSSymbol::withCString(kVoodooGPIOQueryPinIRQType);
    if (!function)
        return true;

    UInt32 state = kVoodooGPIOPinIRQUsable;
    IOReturn ret = gpio_controller->callPlatformFunction(function, false,
        reinterpret_cast<void*>(static_cast<uintptr_t>(gpio_pin)), reinterpret_cast<void*>(static_cast<uintptr_t>(gpio_irq)), &state, nullptr);
    function->release();

    // Older VoodooGPIO builds and the AMD controller do not answer: keep GPIO, as before
    if (ret != kIOReturnSuccess) {
        IOLog("%s::%s Could not query GPIO pin 0x%x state (0x%x), keeping GPIO\n", getName(), acpi_device->getName(), gpio_pin, ret);
        return true;
    }
    return state == kVoodooGPIOPinIRQUsable;
}

VoodooGPIO* VoodooI2CDeviceNub::getGPIOController() {
    VoodooGPIO* gpio_controller = NULL;

    // Wait for GPIO controller, up to 1 second
    OSDictionary* name_match = IOService::serviceMatching("VoodooGPIO");

    IOService* matched = waitForMatchingService(name_match, 1000000000);
    // Avoid referencing the VoodooGPIO::metaClass symbol directly. In a
    // cross-kext dynamic lookup the linker can end up binding it to an
    // invalid address (observed as a page fault on GPI0/INTC1055 systems).
    // metaCast by class name uses the OSMetaClass registry instead.
    if (matched != NULL)
        gpio_controller = static_cast<VoodooGPIO *>(matched->metaCast("VoodooGPIO"));

    if (gpio_controller != NULL) {
        IOLog("%s::%s Got GPIO Controller! %s\n", getName(), acpi_device->getName(), gpio_controller->getName());
        // Keep the reference from waitForMatchingService(): the controller is used for every interrupt
        matched = nullptr;
    }
    OSSafeReleaseNULL(name_match);
    OSSafeReleaseNULL(matched);

    return gpio_controller;
}

IOReturn VoodooI2CDeviceNub::getInterruptType(int source, int* interrupt_type) {
    if (has_gpio_interrupts) {
        // IOInterruptEventSource queries this before it registers its handler.
        if (!interrupt_type)
            return kIOReturnBadArgument;
        *interrupt_type = vi2c_irq_gpio_is_level(gpio_irq) ? kIOInterruptTypeLevel : kIOInterruptTypeEdge;
        return kIOReturnSuccess;
    } else if (has_apic_interrupts) {
        return acpi_device->getInterruptType(source, interrupt_type);
    }
    // IOInterruptEventSource fails to be created on this, and the satellite falls back to polling
    return kIOReturnNoInterrupt;
}

IOWorkLoop* VoodooI2CDeviceNub::getWorkLoop(void) const {
    return work_loop;
}

IOCommandGate* VoodooI2CDeviceNub::retainGate() {
    if (!gate_lock)
        return nullptr;
    IOLockLock(gate_lock);
    IOCommandGate* gate = command_gate;
    if (gate)
        gate->retain();
    IOLockUnlock(gate_lock);
    return gate;
}

IOReturn VoodooI2CDeviceNub::readI2C(UInt8* values, UInt16 length) {
    IOCommandGate* gate = retainGate();   // released in stop(); a satellite can still call in while terminating
    if (!gate)
        return kIOReturnNotReady;
    // runAction like writeI2C()/writeReadI2C(): attemptAction failed right away whenever another transfer
    // held the gate (e.g. a feature report during touchpad setup or wake), dropping the input report or
    // the reset acknowledgement
    IOReturn ret = gate->runAction(OSMemberFunctionCast(IOCommandGate::Action, this, &VoodooI2CDeviceNub::readI2CGated), values, &length);
    gate->release();
    return ret;
}

IOReturn VoodooI2CDeviceNub::readI2CGated(UInt8* values, UInt16* length) {
    UInt16 flags = I2C_M_RD;

    if (use_10bit_addressing)
        flags |= I2C_M_TEN;
    VoodooI2CControllerBusMessage msgs[] = {
        {
            .address = i2c_address,
            .buffer = values,
            .flags = flags,
            .length = *length,
        },
    };

    return controller->transferI2C(msgs, 1);
}

IOReturn VoodooI2CDeviceNub::registerInterrupt(int source, OSObject *target, IOInterruptAction handler, void *refcon) {
    if (has_gpio_interrupts) {
        IOReturn ret = gpio_controller->setInterruptTypeForPin(gpio_pin, gpio_irq);
        if (ret != kIOReturnSuccess)
            return ret;
        return gpio_controller->registerInterrupt(gpio_pin, target, handler, refcon);
    } else if (has_apic_interrupts) {
        return acpi_device->registerInterrupt(source, target, handler, refcon);
    }
    return kIOReturnNoInterrupt;
}

void VoodooI2CDeviceNub::releaseResources() {
    IOCommandGate* gate = nullptr;
    if (gate_lock)
        IOLockLock(gate_lock);
    gate = command_gate;
    command_gate = nullptr;   // new callers now get kIOReturnNotReady from retainGate()
    if (gate_lock)
        IOLockUnlock(gate_lock);
    if (gate) {
        gate->disable();
        if (work_loop)
            work_loop->removeEventSource(gate);
        gate->release();   // calls that already hold a reference finish on their own
    }

    OSSafeReleaseNULL(work_loop);
}

void VoodooI2CDeviceNub::free() {
    OSSafeReleaseNULL(gpio_controller);
    if (gate_lock) {
        IOLockFree(gate_lock);
        gate_lock = nullptr;
    }
    super::free();
}

bool VoodooI2CDeviceNub::start(IOService* provider) {
    if (!super::start(provider))
        return false;

    work_loop = IOWorkLoop::workLoop();

    if (!work_loop) {
        IOLog("%s Could not get work loop\n", getName());
        goto exit;
    }

    gate_lock = IOLockAlloc();
    if (!gate_lock) {
        IOLog("%s Could not allocate lock\n", getName());
        goto exit;
    }

    command_gate = IOCommandGate::commandGate(this);
    if (!command_gate || (work_loop->addEventSource(command_gate) != kIOReturnSuccess)) {
        IOLog("%s Could not open command gate\n", getName());
        goto exit;
    }

    if (auto nameData = OSDynamicCast(OSData, getProperty("name")))
        setProperty("IOName", reinterpret_cast<const char*>(nameData->getBytesNoCopy()));

    // Before registerService(): VoodooI2CServices matches on it, on another thread
    setProperty("VoodooI2CServices Supported", kOSBooleanTrue);

    registerService();

    return true;
exit:
    releaseResources();
    return false;
}

void VoodooI2CDeviceNub::stop(IOService* provider) {
    releaseResources();
    super::stop(provider);
}

IOReturn VoodooI2CDeviceNub::unregisterInterrupt(int source) {
    if (has_gpio_interrupts) {
        return gpio_controller->unregisterInterrupt(gpio_pin);
    } else if (has_apic_interrupts) {
        return acpi_device->unregisterInterrupt(source);
    }
    return kIOReturnNoInterrupt;
}

IOReturn VoodooI2CDeviceNub::writeI2C(UInt8 *values, UInt16 length) {
    IOCommandGate* gate = retainGate();
    if (!gate)
        return kIOReturnNotReady;
    IOReturn ret = gate->runAction(OSMemberFunctionCast(IOCommandGate::Action, this, &VoodooI2CDeviceNub::writeI2CGated), values, &length);
    gate->release();
    return ret;
}

IOReturn VoodooI2CDeviceNub::writeI2CGated(UInt8* values, UInt16* length) {
    UInt16 flags = 0;
    if (use_10bit_addressing)
        flags = I2C_M_TEN;

    VoodooI2CControllerBusMessage msgs[] = {
        {
            .address = i2c_address,
            .buffer = values,
            .flags = flags,
            .length = *length,
        },
    };
    return controller->transferI2C(msgs, 1);
}

IOReturn VoodooI2CDeviceNub::writeReadI2C(UInt8 *write_buffer, UInt16 write_length, UInt8 *read_buffer, UInt16 read_length) {
    IOCommandGate* gate = retainGate();
    if (!gate)
        return kIOReturnNotReady;
    IOReturn ret = gate->runAction(OSMemberFunctionCast(IOCommandGate::Action, this, &VoodooI2CDeviceNub::writeReadI2CGated), write_buffer, &write_length, read_buffer, &read_length);
    gate->release();
    return ret;
}
IOReturn VoodooI2CDeviceNub::writeReadI2CGated(UInt8* write_buffer, UInt16* write_length, UInt8* read_buffer, UInt16* read_length) {
    UInt16 read_flags = I2C_M_RD;
    if (use_10bit_addressing)
        read_flags |= I2C_M_TEN;

    UInt16 write_flags = 0;

    if (use_10bit_addressing)
        write_flags = I2C_M_TEN;
    VoodooI2CControllerBusMessage msgs[] = {
        {
            .address = i2c_address,
            .buffer = write_buffer,
            .flags = write_flags,
            .length = *write_length,
        },
        {
            .address = i2c_address,
            .buffer = read_buffer,
            .flags = read_flags,
            .length = *read_length,
        }
    };
    return controller->transferI2C(msgs, 2);
}

IOReturn VoodooI2CDeviceNub::callPlatformFunction(const OSSymbol *functionName,
                                                  bool waitForFunction,
                                                  void *param1,
                                                  void *param2,
                                                  void *param3,
                                                  void *param4) {
    if (functionName && functionName->isEqualTo(kVoodooI2CTransferKey))
        return transferI2C(static_cast<VoodooI2CTransferRequest*>(param1));

    if (functionName && functionName->isEqualTo(VOODOO_I2C_TRANSFER_TO_ADDRESS)) {
        return transferI2CToAddress(static_cast<VoodooI2CAddressedTransfer *>(param1));
    }

    return super::callPlatformFunction(functionName, waitForFunction, param1, param2, param3, param4);
}

// Declared as an override in the header, so it has to be defined: otherwise the vtable references a
// missing symbol and the kext fails to link. Forward to the OSSymbol variant like IOService does.
IOReturn VoodooI2CDeviceNub::callPlatformFunction(const char *functionName,
                                                  bool waitForFunction,
                                                  void *param1,
                                                  void *param2,
                                                  void *param3,
                                                  void *param4) {
    if (!functionName)
        return kIOReturnBadArgument;

    const OSSymbol *symbol = OSSymbol::withCString(functionName);
    if (!symbol)
        return kIOReturnNoMemory;

    IOReturn ret = callPlatformFunction(symbol, waitForFunction, param1, param2, param3, param4);
    symbol->release();
    return ret;
}

IOReturn VoodooI2CDeviceNub::transferI2CToAddress(VoodooI2CAddressedTransfer *request) {
    if (!request)
        return kIOReturnBadArgument;

    // The address is a 7-bit one: this nub's own 10-bit mode does not apply to it
    VoodooI2CTransferRequest transfer = {
        .write_buffer = request->writeBuffer,
        .read_buffer = request->readBuffer,
        .write_length = request->writeLength,
        .read_length = request->readLength,
        .address = request->address,
        .flags = 0,
    };
    return transferI2C(&transfer);
}

IOReturn VoodooI2CDeviceNub::transferI2C(VoodooI2CTransferRequest* request) {
    if (!ml_get_interrupts_enabled())
        return kIOReturnNotPermitted;

    if (!request)
        return kIOReturnBadArgument;

    if (isInactive() || !controller)
        return kIOReturnNotReady;

    IOCommandGate* gate = retainGate();
    if (!gate)
        return kIOReturnNotReady;
    IOReturn ret = gate->runAction(OSMemberFunctionCast(IOCommandGate::Action, this, &VoodooI2CDeviceNub::transferI2CGated), request);
    gate->release();
    return ret;
}

IOReturn VoodooI2CDeviceNub::transferI2CGated(VoodooI2CTransferRequest* request) {
    if (request->flags & ~kVoodooI2CTransfer10Bit)
        return kIOReturnBadArgument;

    const bool ten_bit = request->flags & kVoodooI2CTransfer10Bit;
    if (request->address > (ten_bit ? kVoodooI2CMax10BitAddress : kVoodooI2CMax7BitAddress))
        return kIOReturnBadArgument;

    // A length without a buffer is an error: dropping only that half would report a transfer that did not happen
    if ((request->write_length && !request->write_buffer) || (request->read_length && !request->read_buffer))
        return kIOReturnBadArgument;

    const UInt16 flags = ten_bit ? I2C_M_TEN : 0;
    VoodooI2CControllerBusMessage msgs[2] = {};
    int count = 0;

    if (request->write_length) {
        msgs[count].address = request->address;
        msgs[count].buffer = const_cast<UInt8*>(request->write_buffer);
        msgs[count].flags = flags;
        msgs[count].length = request->write_length;
        count++;
    }

    if (request->read_length) {
        msgs[count].address = request->address;
        msgs[count].buffer = request->read_buffer;
        msgs[count].flags = static_cast<UInt16>(flags | I2C_M_RD);
        msgs[count].length = request->read_length;
        count++;
    }

    return count ? controller->transferI2C(msgs, count) : kIOReturnBadArgument;
}
