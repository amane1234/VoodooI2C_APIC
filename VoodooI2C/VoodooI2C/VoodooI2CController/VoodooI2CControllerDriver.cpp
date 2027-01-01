//
//  VoodooI2CControllerDriver.cpp
//  VoodooI2C
//
//  Created by Alexandre on 03/08/2017.
//  Copyright © 2017 Alexandre Daoud. All rights reserved.
//
//  The DesignWare transfer engine (interrupt handling, FIFO feeding and draining, bus timing, transfer
//  sequencing) is in Rust (VoodooI2CCoreRust/src/dw.rs, interface DWI2CCore.h). This file is the IOKit side: registry properties, the interrupt
//  registration, the command gate and lock, power management, and the nub publication. It hands the core
//  its register access, time and sleep primitives through dwi2c_ops.
//
#include <libkern/OSDebug.h>

#include "VoodooI2CControllerDriver.hpp"
#include "VoodooI2CController.hpp"
#include "VoodooI2CBusSpeed.h"
#include "../../../Dependencies/VoodooI2CACPIResourcesParser/VoodooI2CACPIResourcesParser.h"

// _STA bit 0: the device is present
#define kACPIStaPresent 0x1

#define super IOService
OSDefineMetaClassAndStructors(VoodooI2CControllerDriver, IOService);

void VoodooI2CControllerDriver::free() {
    OSSafeReleaseNULL(device_nubs);

    // The bus lock outlives stop(): a transferI2C() that is still in flight must find it valid. Nobody can hold a
    // reference to this object any more here.
    if (i2c_bus_lock) {
        IOLockFree(i2c_bus_lock);
        i2c_bus_lock = nullptr;
    }

    super::free();
}

static IOReturn toIOReturn(dwi2c_result result) {
    switch (result) {
        case DWI2C_SUCCESS:      return kIOReturnSuccess;
        case DWI2C_BAD_ARGUMENT: return kIOReturnBadArgument;
        case DWI2C_BUSY:         return kIOReturnBusy;
        case DWI2C_TIMEOUT:      return kIOReturnTimeout;
        case DWI2C_NOT_READY:    return kIOReturnNotReady;
        case DWI2C_ERROR:
        default:                 return kIOReturnError;
    }
}

UInt32 VoodooI2CControllerDriver::getNumProperty(const char *key) {
    OSNumber *prop = OSDynamicCast(OSNumber, getProperty(key, gIOServicePlane));
    if (!prop) {
        IOLog("%s::%s Failed to get property %s\n", getName(), bus_device.name, key);
        return 0;
    }

    return prop->unsigned32BitValue();
}

bool VoodooI2CControllerDriver::getBoolProperty(const char *key) {
    OSBoolean *prop = OSDynamicCast(OSBoolean, getProperty(key, gIOServicePlane));
    if (!prop) {
        IOLog("%s::%s Failed to get property %s\n", getName(), bus_device.name, key);
        return false;
    }

    return prop->getValue();
}

IOReturn VoodooI2CControllerDriver::getBusConfig() {
    dwi2c_props props;
    memset(&props, 0, sizeof(props));

    // The clock rate decides whether the configuration is possible at all; read it first
    props.clk_rate_hz = getNumProperty(kI2CPropClkKey);
    if (props.clk_rate_hz / 1000) {
        props.standard_mode = (bus_device.bus_config & DW_IC_CON_SPEED_MASK) == DW_IC_CON_SPEED_STD;
        props.sda_hold = getNumProperty(kI2CPropSdaHoldKey);
        props.ss_hcnt = getNumProperty(kI2CPropSsHCntKey);
        props.ss_lcnt = getNumProperty(kI2CPropSsLCntKey);
        props.fs_hcnt = getNumProperty(kI2CPropFsHCntKey);
        props.fs_lcnt = getNumProperty(kI2CPropFsLCntKey);
        props.mask_quirk = getBoolProperty(kI2CPropMaskQuirkKey);
        props.sda_fall_ns = getNumProperty(kI2CPropSdaFallNsKey);
        props.scl_fall_ns = getNumProperty(kI2CPropSclFallNsKey);
        if (!props.sda_hold)
            props.sda_hold_ns = getNumProperty(kI2CPropSdaHoldNsKey);
    }

    return toIOReturn(dwi2c_get_bus_config(&bus_device, &props));
}

IOReturn VoodooI2CControllerDriver::setBusConfigProperties() {
    OSDictionary* properties = OSDictionary::withCapacity(5);
    if (!properties)
        return kIOReturnNoMemory;

    setOSDictionaryNumber(properties, "SS_HCNT",  bus_device.acpi_config.ss_hcnt);
    setOSDictionaryNumber(properties, "SS_LCNT",  bus_device.acpi_config.ss_lcnt);
    setOSDictionaryNumber(properties, "FS_HCNT",  bus_device.acpi_config.fs_hcnt);
    setOSDictionaryNumber(properties, "FS_LCNT",  bus_device.acpi_config.fs_lcnt);
    setOSDictionaryNumber(properties, "SDA_HOLD", bus_device.acpi_config.sda_hold);

    setProperty("BusConfig", properties);
    OSSafeReleaseNULL(properties);

    return kIOReturnSuccess;
}

// The core reaches the hardware, the clock and the command gate through these callbacks. They are lambdas
// in the initialiser of a static member, so they can use the private members, and the table is a constant
// (a function-local static would need a guard variable, which kernel code cannot have).
const struct dwi2c_ops VoodooI2CControllerDriver::core_ops = {
    [](void* c, uint32_t reg) -> uint32_t {
        return static_cast<VoodooI2CControllerDriver*>(c)->nub->readRegister(reg);
    },
    [](void* c, uint32_t value, uint32_t reg) {
        static_cast<VoodooI2CControllerDriver*>(c)->nub->writeRegister(value, reg);
    },
    [](void*, uint32_t us) { IODelay(us); },
    [](void*, uint32_t ms) { IOSleep(ms); },
    [](void*) -> uint64_t {
        AbsoluteTime now;
        uint64_t ns;
        clock_get_uptime(&now);
        absolutetime_to_nanoseconds(now, &ns);
        return ns;
    },
    [](void* c) {
        auto* self = static_cast<VoodooI2CControllerDriver*>(c);
        IOCommandGate* gate = self->command_gate;
        if (gate)
            gate->commandWakeup(&self->bus_device.command_complete);
    },
    [](void* c, uint64_t timeout_ns) {
        auto* self = static_cast<VoodooI2CControllerDriver*>(c);
        AbsoluteTime slice, now;
        nanoseconds_to_absolutetime(timeout_ns, &slice);
        clock_get_uptime(&now);
        self->command_gate->commandSleep(&self->bus_device.command_complete, now + slice, THREAD_UNINT);
    },
    [](void* c, const char* method, uint32_t* hcnt, uint32_t* lcnt, uint32_t* sda_hold) -> bool {
        return static_cast<VoodooI2CControllerDriver*>(c)->nub->getACPIParams(method, hcnt, lcnt, sda_hold) == kIOReturnSuccess;
    },
    [](void* c, const char* message, uint32_t arg) {
        auto* self = static_cast<VoodooI2CControllerDriver*>(c);
        char text[128];
        snprintf(text, sizeof(text), message, arg);
        IOLog("%s::%s %s\n", self->getName(), self->bus_device.name, text);
    },
};

bool VoodooI2CControllerDriver::init(OSDictionary* properties) {
    if (!super::init(properties))
        return false;

    memset(&bus_device, 0, sizeof(VoodooI2CControllerBusDevice));
    bus_device.awake = true;

    bus_device.ops = &core_ops;
    bus_device.ctx = this;

    device_nubs = OSArray::withCapacity(1);

    return device_nubs != nullptr;
}

void VoodooI2CControllerDriver::handleInterrupt(OSObject* target, void* refCon, IOService* nubDevice, int source) {
    /* Direct interrupt context. Do NOT block the thread by memory allocation, IOLog, IOLockLock, command_gate->runAction, ... */
    nub->disableInterrupt(0);
    dwi2c_handle_interrupt(&bus_device);
    nub->enableInterrupt(0);
}

IOReturn VoodooI2CControllerDriver::initialiseBus() {
    return toIOReturn(dwi2c_init_bus(&bus_device));
}

VoodooI2CControllerDriver* VoodooI2CControllerDriver::probe(IOService* provider, SInt32* score) {
    UInt32 reg;

    if (!super::probe(provider, score)) {
        return NULL;
    }

    nub = OSDynamicCast(VoodooI2CControllerNub, provider);

    if (!nub) {
        IOLog("%s::%s VoodooI2CControllerNub not found\n", getName(), bus_device.name);
        return NULL;
    }

    bus_device.name = nub->name;

    IOLog("%s::%s Probing controller\n", getName(), bus_device.name);

    reg = nub->readRegister(DW_IC_COMP_TYPE);

    if (reg == DW_IC_COMP_TYPE_VALUE) {
        IOLog("%s::%s Found valid Synopsys component, continuing with initialisation\n", getName(), bus_device.name);
    } else {
        IOLog("%s::%s Unknown Synopsys component type: 0x%08x\n", getName(), bus_device.name, reg);
        return NULL;
    }

    return this;
}

uint32_t VoodooI2CControllerDriver::findBusSpeed() {
    OSIterator* children = nub->controller->physical_device.acpi_device->getChildIterator(gIOACPIPlane);
    if (!children)
        return 0;

    vi2c_bus_speed_lookup lookup;
    vi2c_bus_speed_init(&lookup);

    OSObject* next;
    while ((next = children->getNextObject())) {
        // Skip what is not a service: ending the loop there would lose the devices after it
        IOService* child = OSDynamicCast(IOService, next);
        if (!child)
            continue;

        IOACPIPlatformDevice* device = OSDynamicCast(IOACPIPlatformDevice, child);

        // Linux only looks at devices that are present: firmware often declares several touchpads and enables one,
        // and an absent 100 kHz one must not slow the bus down. Without _STA a device is present.
        UInt32 sta = 0;
        if (device && device->evaluateInteger("_STA", &sta) == kIOReturnSuccess && !(sta & kACPIStaPresent))
            continue;

        OSObject* result = nullptr;
        OSData* data = nullptr;
        if (!device || device->evaluateObject("_CRS", &result) != kIOReturnSuccess || !(data = OSDynamicCast(OSData, result))) {
            OSSafeReleaseNULL(result);
            continue;
        }

        VoodooI2CACPIResourcesParser parser;
        vi2c_acpi_init(&parser);
        vi2c_acpi_parse(&parser, reinterpret_cast<uint8_t const*>(data->getBytesNoCopy()), data->getLength());
        if (parser.found_i2c)
            vi2c_bus_speed_add(&lookup, parser.i2c_info.bus_speed, getMatchedName(child));

        OSSafeReleaseNULL(result);
    }
    children->release();

    return vi2c_bus_speed_result(&lookup);
}

IOReturn VoodooI2CControllerDriver::publishNubs() {
    IOLog("%s::%s Publishing device nubs\n", getName(), bus_device.name);

    OSIterator* children = nub->controller->physical_device.acpi_device->getChildIterator(gIOACPIPlane);

    if (!children)
        return kIOReturnNoResources;

    OSObject* next;
    while ((next = children->getNextObject())) {
        IOService* child = OSDynamicCast(IOService, next);
        if (!child)
            continue;

        IOLog("%s::%s Found I2C device: %s\n", getName(), bus_device.name, getMatchedName(child));

        VoodooI2CDeviceNub* device_nub = OSTypeAlloc(VoodooI2CDeviceNub);
        OSDictionary* child_properties = child->dictionaryWithProperties();

        if (!device_nub ||
            !device_nub->init(child_properties) ||
            !device_nub->attach(this, child)) {
            IOLog("%s::%s Could not initialise nub for %s\n", getName(), bus_device.name, getMatchedName(child));
        } else if (!device_nub->start(this)) {
            device_nub->detach(this);
            IOLog("%s::%s Could not start nub for %s\n", getName(), bus_device.name, getMatchedName(child));
        } else {
            device_nubs->setObject(device_nub);
        }

        OSSafeReleaseNULL(child_properties);
        OSSafeReleaseNULL(device_nub);
    }
    children->release();

    return kIOReturnSuccess;
}

void VoodooI2CControllerDriver::releaseResources() {
    stopI2CInterrupt();

    // Take the gate away under the bus lock: a transfer in flight finishes first, a later one sees no gate.
    // The lock itself is freed in free().
    IOCommandGate* gate = nullptr;
    if (i2c_bus_lock)
        IOLockLock(i2c_bus_lock);
    gate = command_gate;
    command_gate = nullptr;
    if (i2c_bus_lock)
        IOLockUnlock(i2c_bus_lock);

    if (gate) {
        if (work_loop)
            work_loop->removeEventSource(gate);
        gate->release();
    }
    OSSafeReleaseNULL(work_loop);
}

IOReturn VoodooI2CControllerDriver::setPowerState(unsigned long whichState, IOService *whatDevice) {
    if (whatDevice != this)
        return kIOPMAckImplied;

    if (!i2c_bus_lock)
        return kIOPMAckImplied;

    // Ensure we are not in the middle of a i2c session.
    IOLockLock(i2c_bus_lock);
    if (whichState == 0) {  // index of kIOPMPowerOff state in VoodooI2CIOPMPowerStates
        if (bus_device.awake) {
            bus_device.awake = false;
            toggleBusState(kVoodooI2CStateOff);
            stopI2CInterrupt();
            IOLog("%s::%s Going to sleep\n", getName(), bus_device.name);
        }
    } else {
        if (!bus_device.awake) {
            IOReturn ret = toggleBusState(kVoodooI2CStateOn);
            if (ret == kIOReturnSuccess)
                ret = initialiseBus();
            if (ret == kIOReturnSuccess) {
                toggleInterrupts(kVoodooI2CStateOff);
                ret = startI2CInterrupt();
            }
            bus_device.awake = ret == kIOReturnSuccess;
            if (!bus_device.awake) {
                IOLog("%s::%s Controller wake failed: 0x%x\n", getName(), bus_device.name, ret);
                // Do not leave the half woken controller enabled and registered: with awake false every transfer
                // is refused anyway, and the next wake would find the interrupt still registered
                toggleBusState(kVoodooI2CStateOff);
                stopI2CInterrupt();
            }
        }
    }
    IOLockUnlock(i2c_bus_lock);
    return kIOPMAckImplied;
}

bool VoodooI2CControllerDriver::start(IOService* provider) {
    bool pm_initialised = false;

    if (!super::start(provider))
        return false;
    i2c_bus_lock = IOLockAlloc();
    if (!i2c_bus_lock) {
        IOLog("%s::%s Could not allocate I2C bus lock\n", getName(), bus_device.name);
        goto exit;
    }

    work_loop = getWorkLoop();
    if (!work_loop) {
        IOLog("%s::%s Could not get work loop\n", getName(), bus_device.name);
        goto exit;
    }

    work_loop->retain();

    command_gate = IOCommandGate::commandGate(this);
    if (!command_gate || (work_loop->addEventSource(command_gate) != kIOReturnSuccess)) {
        IOLog("%s::%s Could not open command gate\n", getName(), bus_device.name);
        goto exit;
    }

    PMinit();
    pm_initialised = true;
    nub->joinPMtree(this);
    registerPowerDriver(this, VoodooI2CIOPMPowerStates, kVoodooI2CIOPMNumberPowerStates);

    bus_device.functionality = I2C_FUNC_I2C | I2C_FUNC_10BIT_ADDR | I2C_FUNC_SMBUS_BYTE | I2C_FUNC_SMBUS_BYTE_DATA | I2C_FUNC_SMBUS_WORD_DATA | I2C_FUNC_SMBUS_I2C_BLOCK;
    bus_device.bus_config = DW_IC_CON_MASTER | DW_IC_CON_SLAVE_DISABLE | DW_IC_CON_RESTART_EN | DW_IC_CON_SPEED_FAST;

    /*
     * On AMD platforms BIOS advertises the bus clear feature
     * and enables the SCL/SDA stuck low. SMU FW does the
     * bus recovery process. Driver should not ignore this BIOS
     * advertisement of bus clear feature.
     */
    if (nub->readRegister(DW_IC_CON) & DW_IC_CON_BUS_CLEAR_CTRL) {
        IOLog("%s::%s Bus clear is enabled", getName(), bus_device.name);
        bus_device.bus_config |= DW_IC_CON_BUS_CLEAR_CTRL;
    }

    /*
     * Linux runs the bus at the speed its slowest device asks for (100 kHz, 400 kHz, ...). Opt out with
     * -vi2c-no-acpi-speed: with it the bus always runs in fast mode (400 kHz). 1 MHz and above stay at
     * 400 kHz: only the standard mode of the controller is selected here.
     */
    {
        int arg[16];
        if (!PE_parse_boot_argn("-vi2c-no-acpi-speed", &arg, sizeof(arg))) {
            uint32_t hz = findBusSpeed();
            setProperty("AcpiBusSpeedHz", hz, 32);
            if (hz == VI2C_SPEED_STANDARD) {
                bus_device.bus_config = (bus_device.bus_config & ~DW_IC_CON_SPEED_MASK) | DW_IC_CON_SPEED_STD;
                IOLog("%s::%s The devices on this bus ask for 100 kHz, using standard mode\n", getName(), bus_device.name);
            } else {
                IOLog("%s::%s The devices on this bus ask for %u Hz, using fast mode\n", getName(), bus_device.name, hz);
            }
        }
    }

    // After the speed was chosen: the SDA hold time from the ACPI tables depends on it
    if (getBusConfig() != kIOReturnSuccess)
        goto exit;

    IOLog("%s::%s Got bus configuration values\n", getName(), bus_device.name);

    setBusConfigProperties();

    if (initialiseBus() != kIOReturnSuccess) {
        IOLog("%s::%s Could not initialise bus\n", getName(), bus_device.name);
        goto exit;   // returning directly left the work loop, gate, lock and PM registration behind
    }

    toggleInterrupts(kVoodooI2CStateOff);

    if (startI2CInterrupt() != kIOReturnSuccess) {
        goto exit;
    }

    setProperty("VoodooI2CServices Supported", kOSBooleanTrue);

    registerService();

    publishNubs();

    return true;
exit:
    // Power management first: setPowerState() uses the bus lock that releaseResources() frees
    if (pm_initialised)
        PMstop();
    releaseResources();
    return false;
}

void VoodooI2CControllerDriver::stop(IOService* provider) {
    if (device_nubs) {
        while (device_nubs->getCount() > 0) {
            VoodooI2CDeviceNub *device_nub = OSDynamicCast(VoodooI2CDeviceNub, device_nubs->getLastObject());
            device_nub->stop(this);
            device_nub->detach(this);
            device_nubs->removeObject(device_nubs->getCount() - 1);
        }
    }

    OSSafeReleaseNULL(device_nubs);

    // PMstop() first: it waits for a setPowerState() call still in flight, and no later one can wake the controller
    PMstop();

    // A satellite can still be in a transfer. Disabling the controller under it made the transfer time out, and a
    // retry enabled the controller again: wait for it with the bus lock, and refuse later ones (awake is false).
    if (i2c_bus_lock)
        IOLockLock(i2c_bus_lock);
    if (bus_device.awake) {
        bus_device.awake = false;
        toggleBusState(kVoodooI2CStateOff);
    }
    if (i2c_bus_lock)
        IOLockUnlock(i2c_bus_lock);

    releaseResources();

    super::stop(provider);
}


IOReturn VoodooI2CControllerDriver::toggleBusState(VoodooI2CState enabled) {
    return toIOReturn(dwi2c_toggle_bus_state(&bus_device, enabled != kVoodooI2CStateOff));
}

void VoodooI2CControllerDriver::toggleInterrupts(VoodooI2CState enabled) {
    dwi2c_toggle_interrupts(&bus_device, enabled != kVoodooI2CStateOff);
}

IOReturn VoodooI2CControllerDriver::transferI2C(VoodooI2CControllerBusMessage* messages, int number) {
    if (!i2c_bus_lock) {
        return kIOReturnNotReady;
    }
    IOLockLock(i2c_bus_lock);
    // command_gate is checked under the lock: releaseResources() clears it under the same lock
    IOReturn ret = command_gate ? command_gate->runAction(OSMemberFunctionCast(IOCommandGate::Action, this, &VoodooI2CControllerDriver::transferI2CGated), messages, &number) : kIOReturnNotReady;
    IOLockUnlock(i2c_bus_lock);
    return ret;
}


IOReturn VoodooI2CControllerDriver::transferI2CGated(VoodooI2CControllerBusMessage* messages, int* number) {
    return toIOReturn(dwi2c_transfer(&bus_device, messages, number));
}

IOReturn VoodooI2CControllerDriver::startI2CInterrupt() {
    if (is_interrupt_registered) {
        return kIOReturnStillOpen;
    }
    IOReturn ret = nub->registerInterrupt(0, this, OSMemberFunctionCast(IOInterruptAction, this, &VoodooI2CControllerDriver::handleInterrupt), 0);
    if (ret == kIOReturnSuccess) {
        ret = nub->enableInterrupt(0);
        if (ret == kIOReturnSuccess)
            is_interrupt_registered = true;
        else
            nub->unregisterInterrupt(0);
    } else {
        IOLog("%s::%s::Could not register I2C interrupt\n", getName(), bus_device.name);
    }
    return ret;
}

void VoodooI2CControllerDriver::stopI2CInterrupt() {
    if (is_interrupt_registered) {
        nub->disableInterrupt(0);
        nub->unregisterInterrupt(0);
        is_interrupt_registered = false;
    }
}
