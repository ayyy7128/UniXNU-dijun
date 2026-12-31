// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * JinghuMaliAccelerator.cpp — Registry-visible AGXAccelerator : public IOAccelerator
 * for macOS 27.3 (26C5035r) Metal discovery on Xiaomi Pad 7 Ultra (jinghu / XRING O1
 * Immortalis-G925 MC16).
 *
 * Built as a "late" object whose static initializer (__GLOBAL__sub_I_JinghuMaliAccelerator.cpp)
 * is stripped from __DATA,__mod_init_func and called only after com.apple.iokit.IOGraphicsFamily
 * has loaded, matching upstream ioaccelerator-base-abi-26C5035r.json (136 bytes, 272 vtable slots,
 * 0 operational overrides on IOAccelerator).
 */

#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>

class IOAccelerator : public IOService {
    OSDeclareAbstractStructors(IOAccelerator)
};
static_assert(sizeof(IOService) == 136 && sizeof(IOAccelerator) == 136,
              "Qualified original macOS 27.3 IOAccelerator base extent (26C5035r)");

extern "C" IOReturn xring_mali_accel_new_user_client(
    IOService *provider, task_t owningTask, void *securityID,
    UInt32 type, OSDictionary *properties, IOUserClient **handler);
extern "C" void xring_mali_note_property_read(const char *key);

class AGXAccelerator : public IOAccelerator {
    OSDeclareDefaultStructors(AGXAccelerator)
public:
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type,
                           OSDictionary *properties, IOUserClient **handler) APPLE_KEXT_OVERRIDE;
    OSObject *copyProperty(const OSSymbol *key) const APPLE_KEXT_OVERRIDE;
    OSObject *copyProperty(const OSString *key) const APPLE_KEXT_OVERRIDE;
    OSObject *copyProperty(const char *key) const APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(AGXAccelerator, IOAccelerator)

IOReturn AGXAccelerator::newUserClient(task_t owningTask, void *securityID, UInt32 type,
                                       OSDictionary *properties, IOUserClient **handler)
{
    return xring_mali_accel_new_user_client(this, owningTask, securityID, type, properties, handler);
}

OSObject *AGXAccelerator::copyProperty(const OSSymbol *key) const
{
    xring_mali_note_property_read(key ? key->getCStringNoCopy() : nullptr);
    return IORegistryEntry::copyProperty(key);
}

OSObject *AGXAccelerator::copyProperty(const OSString *key) const
{
    xring_mali_note_property_read(key ? key->getCStringNoCopy() : nullptr);
    return IORegistryEntry::copyProperty(key);
}

OSObject *AGXAccelerator::copyProperty(const char *key) const
{
    xring_mali_note_property_read(key);
    return IORegistryEntry::copyProperty(key);
}

extern "C" IOService *xring_mali_accelerator_allocate(void)
{
    return new AGXAccelerator;
}

extern "C" unsigned xring_mali_accelerator_instance_size(void)
{
    return sizeof(AGXAccelerator);
}
