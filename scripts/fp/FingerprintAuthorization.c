/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * FingerprintAuthorization.c — Privileged, headless SecurityAgent screensaver mechanism
 *                              for Xiaomi Pad 7 Ultra (jinghu) one-touch fingerprint unlock.
 *
 * Works seamlessly with macOS 27.3's native wallpaper Lock Screen (LWDefaultScreenLockUI):
 *  - When jinghu-fp-manager verifies a real finger in MiTEE TrustZone while locked, it writes
 *    a root-only 0600 one-time ticket (/var/run/jinghu-fp-unlock-ticket) valid for 6 seconds
 *    and triggers loginwindow submission via kernel NativeHidInput.
 *  - This mechanism verifies & atomically consumes the ticket in <5ms -> instant unlock!
 *  - If no ticket exists (user typed password and pressed Return), returns Deny in <1ms so
 *    k-of-n=1 immediately falls through to password-fallback with zero delay.
 */

#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <Security/AuthorizationPlugin.h>
#include <Security/AuthorizationTags.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <pwd.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <time.h>
#include <unistd.h>
#include "FingerprintPolicy.h"

#define JINGHU_FP_BOOT_PW_STAMP "/var/run/jinghu-fp-boot-pw-unlocked"

typedef struct {
    const AuthorizationCallbacks *cb;
} Plugin;

typedef struct {
    Plugin *plugin;
    AuthorizationEngineRef engine;
} Mechanism;

static uint64_t monotonic_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L);
}

static int console_locked(void)
{
    io_registry_entry_t root = IORegistryGetRootEntry(kIOMainPortDefault);
    if (!root) return 0;
    CFTypeRef value = IORegistryEntryCreateCFProperty(root, CFSTR("IOConsoleLocked"), kCFAllocatorDefault, 0);
    IOObjectRelease(root);
    int result = value && CFGetTypeID(value) == CFBooleanGetTypeID() && CFBooleanGetValue(value);
    if (value) CFRelease(value);
    return result;
}

static int marker_valid(const char *path)
{
    struct stat st;
    if (lstat(path, &st) != 0) return 0;
    return S_ISREG(st.st_mode) && st.st_uid == 0 && (st.st_mode & 022) == 0 && st.st_nlink == 1;
}

static int mkb_unlocked_since_boot(void)
{
    void *h = dlopen("/System/Library/PrivateFrameworks/MobileKeyBag.framework/MobileKeyBag", RTLD_LAZY);
    if (!h) return 0;
    int (*fn)(void) = (int (*)(void))dlsym(h, "MKBDeviceUnlockedSinceBoot");
    return (fn && fn() == 1) ? 1 : 0;
}

static int boot_pw_stamp_valid(void)
{
    char cur[128] = {0};
    size_t sz = sizeof(cur) - 1;
    if (sysctlbyname("kern.bootsessionuuid", cur, &sz, NULL, 0) != 0 || cur[0] == '\0') return 0;
    cur[sz] = '\0';

    int fd = open(JINGHU_FP_BOOT_PW_STAMP, O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
    if (fd < 0) return 0;
    struct stat st;
    char saved[128] = {0};
    ssize_t n = -1;
    int ok = (fstat(fd, &st) == 0 &&
              S_ISREG(st.st_mode) &&
              st.st_uid == 0 &&
              (st.st_mode & 077) == 0 &&
              st.st_nlink == 1 &&
              st.st_size > 0 &&
              st.st_size < (off_t)sizeof(saved));
    if (ok) n = read(fd, saved, sizeof(saved) - 1);
    close(fd);
    if (!ok || n <= 0) return 0;
    saved[n] = '\0';
    while (n > 0 && (saved[n - 1] == '\n' || saved[n - 1] == '\r')) saved[--n] = '\0';
    return strcmp(cur, saved) == 0;
}

static int consume_unlock_ticket(uid_t expected_owner, const char *expected_username)
{
    int fd = open(JINGHU_FP_UNLOCK_TICKET, O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
    if (fd < 0) return 0;

    struct stat st;
    char buf[256];
    ssize_t n = -1;
    int valid_meta = (fstat(fd, &st) == 0 &&
                      S_ISREG(st.st_mode) &&
                      st.st_uid == 0 &&
                      (st.st_mode & 077) == 0 &&
                      st.st_nlink == 1 &&
                      st.st_size > 0 &&
                      st.st_size < (off_t)sizeof(buf));
    if (valid_meta) {
        n = read(fd, buf, sizeof(buf) - 1);
    }
    close(fd);
    /* Always unlink immediately so ticket is strictly single-use */
    (void)unlink(JINGHU_FP_UNLOCK_TICKET);

    if (!valid_meta || n <= 0) return 0;
    buf[n] = '\0';

    unsigned long long ts_ms = 0;
    unsigned long uid_val = 0;
    unsigned long fid_val = 0;
    char ticket_user[128] = {0};
    int parsed = sscanf(buf, "%llu %lu %lu %127s", &ts_ms, &uid_val, &fid_val, ticket_user);
    if (parsed < 3) return 0;
    if ((uid_t)uid_val != expected_owner || fid_val == 0) return 0;

    uint64_t now = monotonic_ms();
    if (now < ts_ms || (now - ts_ms) > 10000ULL) return 0;

    if (expected_username && expected_username[0] != '\0') {
        if (parsed >= 4 && ticket_user[0] != '\0') {
            /* Fast zero-IPC username match (avoids 4-second libsystem_info getpwnam stall in fresh authhosthelper) */
            if (strcmp(expected_username, ticket_user) != 0) return 0;
        } else {
            struct passwd *pw = getpwnam(expected_username);
            if (!pw || pw->pw_uid != expected_owner) return 0;
        }
    }
    return 1;
}

static int verify(Mechanism *m)
{
    uid_t owner = 0;
    struct stat console_st, db_st;
    if (geteuid() != 0 ||
        !mkb_unlocked_since_boot() ||
        !boot_pw_stamp_valid() ||
        jinghu_fp_owner_uid(&owner) != 0 ||
        stat("/dev/console", &console_st) != 0 ||
        !jinghu_fp_unlock_allowed(geteuid(), owner, console_st.st_uid, console_locked(),
                                  marker_valid(JINGHU_FP_SCREENSAVER_ENABLED),
                                  access(JINGHU_FP_LOCKSCREEN_DISABLED, F_OK) == 0) ||
        lstat(JINGHU_FP_REEFS_FILE, &db_st) != 0 ||
        !jinghu_fp_db_enrolled(&db_st)) {
        return 0;
    }

    char expected_user[257] = {0};
    const AuthorizationValue *name = NULL;
    AuthorizationContextFlags flags = 0;
    if (m->plugin->cb->GetContextValue(m->engine, kAuthorizationEnvironmentUsername, &flags, &name) == errAuthorizationSuccess &&
        name && name->length > 0) {
        if (!name->data || name->length > 256) return 0;
        memcpy(expected_user, name->data, name->length);
        expected_user[name->length] = '\0';
        if (strnlen(expected_user, name->length) < name->length - 1) return 0;
    }

    return consume_unlock_ticket(owner, expected_user);
}

static OSStatus destroy_plugin(AuthorizationPluginRef p)
{
    free(p);
    return errAuthorizationSuccess;
}

static OSStatus create_mechanism(AuthorizationPluginRef p, AuthorizationEngineRef e,
                                 AuthorizationMechanismId id, AuthorizationMechanismRef *out)
{
    if (strcmp(id, "unlock") != 0) return errAuthorizationInternal;
    Mechanism *m = (Mechanism *)calloc(1, sizeof(*m));
    if (!m) return errAuthorizationInternal;
    m->plugin = (Plugin *)p;
    m->engine = e;
    *out = m;
    return errAuthorizationSuccess;
}

static OSStatus invoke_mechanism(AuthorizationMechanismRef ref)
{
    Mechanism *m = (Mechanism *)ref;
    return m->plugin->cb->SetResult(m->engine, verify(m) ? kAuthorizationResultAllow : kAuthorizationResultDeny);
}

static OSStatus deactivate_mechanism(AuthorizationMechanismRef ref)
{
    Mechanism *m = (Mechanism *)ref;
    return m->plugin->cb->DidDeactivate(m->engine);
}

static OSStatus destroy_mechanism(AuthorizationMechanismRef ref)
{
    free(ref);
    return errAuthorizationSuccess;
}

static const AuthorizationPluginInterface g_interface = {
    kAuthorizationPluginInterfaceVersion,
    destroy_plugin,
    create_mechanism,
    invoke_mechanism,
    deactivate_mechanism,
    destroy_mechanism
};

OSStatus AuthorizationPluginCreate(const AuthorizationCallbacks *cb,
                                   AuthorizationPluginRef *out,
                                   const AuthorizationPluginInterface **api)
{
    if (!cb || !out || !api) return errAuthorizationInternal;
    Plugin *p = (Plugin *)calloc(1, sizeof(*p));
    if (!p) return errAuthorizationInternal;
    p->cb = cb;
    *out = p;
    *api = &g_interface;
    return errAuthorizationSuccess;
}
