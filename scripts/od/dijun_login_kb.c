// SPDX-License-Identifier: BSD-2-Clause-Patent
// dijun-login-kb — LoginWindow LaunchAgent helper that enables macOS native
// Accessibility Virtual Keyboard on the lock/login screen for touch-only Xiaomi 15S Pro (dijun).
// Ported from UniXNU-jinghu scripts/od/jinghu_login_kb.c.
#include <dlfcn.h>
#include <stdbool.h>

typedef bool (*ua_get_fn)(void);
typedef void (*ua_set_fn)(bool);
typedef unsigned int (*sleep_fn)(unsigned int);

int main(void) {
    sleep_fn slp = (sleep_fn)dlsym(RTLD_DEFAULT, "sleep");
    if (slp) slp(2);
    void *h = dlopen("/System/Library/PrivateFrameworks/UniversalAccess.framework/UniversalAccess", RTLD_LAZY);
    if (!h) return 1;
    ua_get_fn is_en = (ua_get_fn)dlsym(h, "UAVirtualKeyboardIsEnabled");
    ua_set_fn set_en = (ua_set_fn)dlsym(h, "UAVirtualKeyboardSetEnabled");
    if (!set_en) return 2;
    for (int i = 0; i < 5; ++i) {
        if (!is_en || !is_en()) {
            set_en(true);
        }
        if (slp) slp(2);
        if (is_en && is_en()) {
            break;
        }
    }
    return 0;
}
