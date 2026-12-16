//
//  VoodooI2CControllerDriver.hpp
//  VoodooI2C
//
//  Created by Alexandre on 03/08/2017.
//  Copyright © 2017 Alexandre Daoud. All rights reserved.
//

#ifndef VoodooI2CControllerDriver_hpp
#define VoodooI2CControllerDriver_hpp

#include <IOKit/IOLib.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOService.h>
#include <IOKit/acpi/IOACPIPlatformDevice.h>

#include "VoodooI2CControllerConstants.hpp"
#include "DWI2CCore.h"
#include "VoodooI2CControllerNub.hpp"
#include "../VoodooI2CDevice/VoodooI2CDeviceNub.hpp"
#include "../../../Dependencies/helpers.hpp"

/* The transfer engine itself is in Rust (dw.rs, interface DWI2CCore.h); these are its types under the names this driver
 * has always used. */
typedef dwi2c_message VoodooI2CControllerBusMessage;
typedef dwi2c_bus_config VoodooI2CControllerBusConfig;
typedef dwi2c_bus VoodooI2CControllerBusDevice;

class VoodooI2CController;

/* Implements a driver for the Synopsys DesignWare I2C Controller which attaches to a <VoodooI2CControllerNub> object
 *
 * The members of this class are responsible for interfacing with the I2C bus and implementing the I2C protocol. The driver also
 * publishes nubs for each I2C slave device attached to the bus it drives.
 */
class EXPORT VoodooI2CControllerDriver : public IOService {
  OSDeclareDefaultStructors(VoodooI2CControllerDriver);

 public:
    VoodooI2CControllerBusDevice bus_device;
    OSArray* device_nubs;
    VoodooI2CControllerNub* nub;

    /* Frees <VoodooI2CControllerDriver> class
     *
     * This is the last function called during the unload routine and frees the memory
     * allocated in <init>.
     */

    void free() override;

    /* Handles an interrupt that has been asserted by the controller */

    void handleInterrupt(OSObject* target, void* refCon, IOService* nubDevice, int source);

    /* Initialises <VoodooI2CControllerDriver> class
     * @properties OSDictionary* representing the matched personality
     *
     * This is the first function called during the load routine and allocates the memory
     * needed for <VoodooI2CControllerBusDevice>.
     *
     * @return *true* on successful initialisation, *false* otherwise
     */

    bool init(OSDictionary* properties) override;

    /* Probes the controller to determine whether or not we can drive it
     * @provider The provider which we have matched against
     * @score    Probe score as specified in the matched personality
     *
     * This function probes the controller to determine if this driver is suitable to
     * drive it. This is done by querying the *DW_IC_COMP_TYPE* register. We consider the
     * probe successful if the value returned is *DW_IC_COMP_TYPE_VALUE*. Note that
     * Linux implements other accepted returned values (which involve modifying the output
     * of <VoodooI2CControllerNub::readRegister>) but we do not implement them as we have yet
     * to see such a controller in the wild (yet!).
     *
     * @return pointer to this instance of <VoodooI2CControllerDriver> on successful probe, *NULL*
     * otherwise
     */

    VoodooI2CControllerDriver* probe(IOService* provider, SInt32* score) override;

    /* Starts the bus
     * @provider The provider which we have matched against
     *
     * This function is called after <probe> and is responsible for allocating the resources
     * needed by the physical controller. This includes initialising system power management
     * and calling <initialiseBus> and <publishNubs>.
     *
     * @return *true* on successful start, *false* otherwise
     */

    bool start(IOService* provider) override;

    /* Stops the bus
     * @provider The provider which we have matched against
     *
     * This function is called before <free> and is responsible for deallocating the resources
     * that were allocated in <start>. This includes stopping system power management and
     * stopping the associated device nubs.
     */

    void stop(IOService* provider) override;

    /* Directs the command gate to add an I2C transfer routine to the work loop
     * @messages The messages to be transferred
     * @number   The number of messages
     *
     * @return *kIOReturnSuccess* on success, *kIOReturnError* otherwise
     */

    IOReturn transferI2C(VoodooI2CControllerBusMessage* messages, int number);

 private:
    IOCommandGate* command_gate;
    static const struct dwi2c_ops core_ops;
    IOWorkLoop* work_loop = nullptr;
    IOLock* i2c_bus_lock = nullptr;
    bool is_interrupt_registered = false;

    /* Request a 32-bit value property from this service or any parent in the
     * IOService tree.
     * @key Property name to lookup in IOService tree.
     *
     * @return Property value on success, 0 on failure.
     */
    UInt32 getNumProperty(const char *key);

    /* Request a boolean property from this service or any parent in the
     * IOService tree.
     * @key Property name to lookup in IOService tree.
     *
     * @return Property value on success, false on failure.
     */
    bool getBoolProperty(const char *key);

    /* Calculates bus timings using ACPI and Controller properties.
     *
     * Controller properties are polled for input clock rates, SDA hold times, and other values.
     * The ACPI functions *SSCN* and *FMCN* methods (if present) are used to override the above defaults.
     *
     * @return *kIOReturnSuccess* on success, *kIOReturnNotFound if the *kI2CPropClkKey* property is missing.
     */

    IOReturn getBusConfig();

    /* Set bus configuration values in the IORegistry.
     *
     * @return *kIOReturnSuccess* if setting succeeded, *kIOReturnNoMemory* on allocation failure.
     */

    IOReturn setBusConfigProperties();

    /* The bus speed the I2C slaves of this controller ask for, in Hz (Linux i2c_acpi_find_bus_speed(): the
     * slowest device, rounded down to a standard speed); 0 if none of them says
     */
    uint32_t findBusSpeed();

    /* Initialises the bus by writing in configuration values
     *
     * @return *kIOReturnSuccess* on successful initialisation, *kIOReturnError* otherwise
     */

    IOReturn initialiseBus();

    /* Traverses the IOACPIPlane to find children and publishes `VoodooI2CDeviceNub` entries
     * into the IORegistry for matching
     *
     * @return *kIOReturnSuccess* on success, *kIOReturnError* otherwise
     */

    IOReturn publishNubs();

    void releaseResources();

    /* Sets the power state of the bus
     * @whichState The power state the bus is expected to enter represented by either
     *  *kIOPMPowerOn* or *kIOPMPowerOff*
     * @whatDevice The power management policy maker
     *
     * This function is called by the operating system's power management services
     * to instruct the bus to enter a certain power state.
     *
     * @return *kIOPMAckImplied* on successful state change, *kIOReturnError* otherwise
     */

    IOReturn setPowerState(unsigned long whichState, IOService* whatDevice) override;

    /* Toggle the bus's enabled state
     * @param enabled The power state the bus is expected to enter represented by either
     *  *kVoodooI2CStateOn* or *kVoodooI2CStateOff*

     @return *kIOReturnSuccess* on successful state toggle, *kIOReturnTimeout* otherwise
     */

    IOReturn toggleBusState(VoodooI2CState enabled);

    /* Toggle the interrupts' enabled state
     * @param enabled The state the interrupts are expected to enter represented by either
     *  *kVoodooI2CStateOn* or *kVoodooI2CStateOff*

     @return *kIOReturnSuccess* on successful state toggle, *kIOReturnTimeout* otherwise
     */

    void toggleInterrupts(VoodooI2CState enabled);

    /* Attempts an I2C transfer routine
     * @messages The messages to be transferred
     * @number   The number of messages

     @return returns kIOReturnSuccess on successful
     */

    IOReturn transferI2CGated(VoodooI2CControllerBusMessage* messages, int* number);

    /* Register and enable the interrupt for I2C bus
     *
     * Note: Do NOT call this function in direct interrupt context.
     *
     * @return *kIOReturnSuccess* on interrupt successfully registered and enabled, *kIOReturnStillOpen* if already started.
     * Otherwise *kIOReturnNoInterrupt* is returned if the source is not valid; *kIOReturnNoResources* is returned if the interrupt already has an installed handler.
     */
    IOReturn startI2CInterrupt();

    /* Disable and deregister the interrupt for I2C bus
     *
     * Note: Do NOT call this function in direct interrupt context.
     *
     */
    void stopI2CInterrupt();
};


#endif /* VoodooI2CControllerDriver_hpp */
