//
//  VoodooI2CServices.cpp
//  VoodooI2CServices
//
//  Created by Alexandre on 30/09/2017.
//  Copyright © 2017 Alexandre Daoud. All rights reserved.
//

#include "VoodooI2CServices.hpp"

const IORegistryPlane* VoodooI2CServices::gVoodooI2CPlane = NULL;

#define super IOService
OSDefineMetaClassAndStructors(VoodooI2CServices, IOService);

bool VoodooI2CServices::attachDevice(void* target, void* ref_con, IOService* new_service, IONotifier* notifier) {
    if (!new_service || !gVoodooI2CPlane)
        return true;

    OSBoolean* bool_obj = OSDynamicCast(OSBoolean, new_service->getProperty("isI2CController"));
    if (bool_obj && bool_obj->isTrue()) {
        new_service->attachToParent(getRegistryRoot(), gVoodooI2CPlane);
    } else {
        // A service without a parent in the service plane (already terminating) has nothing to attach to
        IORegistryEntry* parent = new_service->getParentEntry(gIOServicePlane);
        if (parent)
            new_service->attachToParent(parent, gVoodooI2CPlane);
    }

    return true;
}

bool VoodooI2CServices::detachDevice(void* target, void* ref_con, IOService* new_service, IONotifier* notifier) {
    if (!new_service || !gVoodooI2CPlane)
        return true;

    IORegistryEntry* parent = new_service->getParentEntry(gVoodooI2CPlane);
    if (parent)
        new_service->detachFromParent(parent, gVoodooI2CPlane);
    return true;
}

bool VoodooI2CServices::start(IOService* provider) {
    if (!super::start(provider))
        return false;

    gVoodooI2CPlane = IORegistryEntry::makePlane(kVoodooI2CPlane);

    if (!gVoodooI2CPlane)
        return false;

    attachToParent(getRegistryRoot(), gVoodooI2CPlane);

    OSDictionary*  property_match = OSDictionary::withCapacity(1);
    OSDictionary* service_match = OSDictionary::withCapacity(1);

    if (!property_match || !service_match) {
        OSSafeReleaseNULL(property_match);
        OSSafeReleaseNULL(service_match);
        detachFromParent(getRegistryRoot(), gVoodooI2CPlane);
        return false;
    }

    service_match->setObject("VoodooI2CServices Supported", kOSBooleanTrue);
    property_match->setObject(gIOPropertyMatchKey, service_match);

    device_matcher = addMatchingNotification(gIOMatchedNotification, property_match, VoodooI2CServices::attachDevice, this, NULL, 0);
    terminate_matcher = addMatchingNotification(gIOTerminatedNotification, property_match, VoodooI2CServices::detachDevice, this, NULL, 0);

    service_match->release();
    property_match->release();

    if (!device_matcher || !terminate_matcher) {
        // stop() is not called for a start() that fails: undo what was done
        if (device_matcher)
            device_matcher->remove();
        if (terminate_matcher)
            terminate_matcher->remove();
        OSSafeReleaseNULL(device_matcher);
        OSSafeReleaseNULL(terminate_matcher);
        detachFromParent(getRegistryRoot(), gVoodooI2CPlane);
        return false;
    }

    registerService();

    return true;
}

void VoodooI2CServices::stop(IOService* provider) {
    if (device_matcher)
        device_matcher->remove();
    if (terminate_matcher)
        terminate_matcher->remove();

    OSSafeReleaseNULL(device_matcher);
    OSSafeReleaseNULL(terminate_matcher);

    detachFromParent(getRegistryRoot(), gVoodooI2CPlane);

    super::stop(provider);
}
