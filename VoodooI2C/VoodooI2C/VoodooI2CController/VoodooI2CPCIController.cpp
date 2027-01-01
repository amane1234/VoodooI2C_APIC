//
//  VoodooI2CPCIController.cpp
//  VoodooI2C
//
//  Created by Alexandre on 02/08/2017.
//  Copyright © 2017 Alexandre Daoud. All rights reserved.
//

#include "VoodooI2CPCIController.hpp"

#define super VoodooI2CController
OSDefineMetaClassAndStructors(VoodooI2CPCIController, VoodooI2CController);

void VoodooI2CPCIController::configurePCI() {
    auto pci_device = physical_device.pci_device;
    IOByteCount offset;
    UInt32 reg;

    /*
     * Make sure I2C Controller is in D0 power state. Some 10th gen firmwares
     * leave the controller disabled and macOS does not set the power state on
     * initial boot.
     * Based on PR #246 (credit @startpenghubingzhou and @phu54321)
     */
    if (pci_device->extendedFindPCICapability(kIOPCIPowerManagementCapability, &offset)) {
        IOLog("%s::%s Setting PCI Power state D0\n", getName(), physical_device.name);
        reg = pci_device->extendedConfigRead32(offset + 4);
        const bool was_in_d0 = (reg & kPCIPMCSPowerStateMask) == kPCIPMCSPowerStateD0;
        reg = (reg & ~kPCIPMCSPowerStateMask) | kPCIPMCSPowerStateD0;
        pci_device->extendedConfigWrite32(offset + 4, reg);

        // The PCI power management specification asks for 10 ms after D3hot before the function is accessed again
        // (Linux: PCI_PM_D3HOT_WAIT). The LPSS reset and the DesignWare registers are written right after this.
        if (!was_in_d0)
            IOSleep(10);
    }

    pci_device->enablePCIPowerManagement(kPCIPMCSPowerStateD3);
    pci_device->setBusMasterEnable(true);
    pci_device->setMemoryEnable(true);
}

IOReturn VoodooI2CPCIController::getACPIDevice() {
    // Get ACPI device path
    OSObject* acpi_path_object = physical_device.pci_device->copyProperty(kACPIDevicePathKey);
    OSString* acpi_path = OSDynamicCast(OSString, acpi_path_object);
    if (!acpi_path) {
        OSSafeReleaseNULL(acpi_path_object);
        return kIOReturnError;
    }

    // Get ACPI device
    IORegistryEntry* entry = IORegistryEntry::fromPath(acpi_path->getCStringNoCopy());
    acpi_path->release();

    physical_device.acpi_device = OSDynamicCast(IOACPIPlatformDevice, entry);
    if (!physical_device.acpi_device) {
        OSSafeReleaseNULL(entry);
        return kIOReturnError;
    }

    return kIOReturnSuccess;
}

IOReturn VoodooI2CPCIController::setPowerState(unsigned long whichState, IOService* whatDevice) {
    if (whatDevice != this)
        return kIOPMAckImplied;

    if (whichState == 0) {  // index of kIOPMPowerOff state in VoodooI2CIOPMPowerStates
        if (physical_device.awake) {
            physical_device.awake = false;
            unmapMemory();
            IOLog("%s::%s Going to sleep\n", getName(), physical_device.name);
        }
    } else {
        if (!physical_device.awake) {
            configurePCI();
            if (mapMemory() != kIOReturnSuccess)
                IOLog("%s::%s Could not map memory\n", getName(), physical_device.name);
            skylakeLPSSResetHack();

            physical_device.awake = true;
            IOLog("%s::%s Woke up\n", getName(), physical_device.name);
        }
    }
    return kIOPMAckImplied;
}

void VoodooI2CPCIController::skylakeLPSSResetHack() {
    writeRegister((LPSS_PRIV_RESETS_FUNC | LPSS_PRIV_RESETS_IDMA), (LPSS_PRIV + LPSS_PRIV_RESETS));
}

bool VoodooI2CPCIController::start(IOService* provider) {
    if (!super::start(provider)) {
        return false;
    }

    physical_device.pci_device = OSDynamicCast(IOPCIDevice, provider);
    if (!physical_device.pci_device) {
        IOLog("%s::%s Provider is not a PCI device\n", getName(), physical_device.name);
        super::stop(provider);
        return false;
    }

    // Once the base class started, a failure here has to undo it: the provider is open and retained, the power
    // management registration is in place, and stop() is not called for a start() that returned false.
    if (getACPIDevice() != kIOReturnSuccess) {
        IOLog("%s::%s Could not get ACPI device for PCI provider\n", getName(), physical_device.name);
        super::stop(provider);
        return false;
    }

    configurePCI();

    if (mapMemory() != kIOReturnSuccess) {
        IOLog("%s::%s Could not map memory\n", getName(), physical_device.name);
        OSSafeReleaseNULL(physical_device.acpi_device);
        super::stop(provider);
        return false;
    }

    skylakeLPSSResetHack();

    if (publishNub() != kIOReturnSuccess) {
        IOLog("%s::%s Could not publish nub\n", getName(), physical_device.name);
        OSSafeReleaseNULL(physical_device.acpi_device);
        super::stop(provider);
        return false;
    }

    registerService();

    return true;
}

void VoodooI2CPCIController::stop(IOService* provider) {
    // The nub and the controller driver below it still use the ACPI device while they stop
    super::stop(provider);
    OSSafeReleaseNULL(physical_device.acpi_device);
}
