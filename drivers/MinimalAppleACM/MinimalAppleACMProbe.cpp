/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * MinimalAppleACMProbe.cpp — Deferred boot probe for MinimalAppleACM.
 *
 * Gated behind boot-arg `acm`:
 *   0 (default) : disabled, zero IORegistry footprint (classes not registered)
 *   1           : register with isolated node name "MinimalAppleACM" (local test)
 *   2           : publish as "AppleCredentialManager" in audit-only mode
 *   3           : publish as "AppleCredentialManager" with minimal protocol support
 */
#include <IOKit/IOService.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSMetaClass.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>

#include "MinimalAppleACM.h"

extern kmod_info_t g_kernel_kmod_info;
extern "C" void minimal_appleacm_static_init(void) __asm__("__GLOBAL__sub_I_MinimalAppleACM.cpp");
extern "C" void minimal_appleacm_start(unsigned mode);

/*
 * Optional board/kernel hook for ordered deferred class registration
 * (prevents sKextLock inversion on UniXNU-uke). Falls back to standard
 * OSMetaClass::preModLoad / postModLoad when absent.
 */

extern "C" {
volatile int32_t minimal_appleacm_stats[8] = {0};
}

extern "C" void minimal_appleacm_probe(void) {
    unsigned mode = 0;
    if (!PE_parse_boot_argn("acm", &mode, sizeof(mode))) {
        unsigned fastsim = 0;
        if (PE_parse_boot_argn("acm_fastsim", &fastsim, sizeof(fastsim)) && fastsim != 0) {
            mode = 3;
        }
    }
    if (mode == 0 || minimal_appleacm_stats[0] != 0) {
        return;
    }
    const OSSymbol *acmSym = OSSymbol::withCString("AppleCredentialManager");
    bool absent = acmSym && !OSMetaClass::getMetaClassWithName(acmSym);
    OSSafeReleaseNULL(acmSym);
    if (!absent) {
        printf("MinimalACM: stock AppleCredentialManager already present, skipping\n");
        return;
    }

    minimal_appleacm_stats[1] = (int32_t)mode;

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        minimal_appleacm_stats[0] = -10;
        printf("MinimalACM: preModLoad failed\n");
        return;
    }
    minimal_appleacm_static_init();
    const OSReturn status = OSMetaClass::postModLoad(handle);
    if (status != kOSReturnSuccess) {
        minimal_appleacm_stats[0] = -11;
        printf("MinimalACM: postModLoad failed (%d)\n", (int)status);
        return;
    }

    minimal_appleacm_start(mode);
}
