// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * JinghuWifiGlue.cpp — Xiaomi Pad 7 Ultra (jinghu / O80 / XRING O1)
 * Glue layer for MT6639 Wi-Fi 7 (XringPcie.cpp + XringWifiNet.cpp on macOS 27.3):
 *   1. Strictly non-secure SPMI Channel 1 (0xE0001000, USID 0x0F, reg 0x1001 < 0x2000)
 *      enabler for MPMIC clk_32k_o2 (NEVER touches Ch0 or >= 0x2000).
 *   2. Zero-copy RAM firmware provider for jinghu's stock MT6639 PATCH & RAM blobs
 *      embedded via WifiFwBlob.S (.incbin).
 *   3. Clean entry point sheng_wifi_probe() -> xring_pcie1_boot_init() + macOS
 *      XringWifiNet (SHENG_WIFI_ETHERNET=1) stubs.
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

extern "C" {
int printf(const char *fmt, ...);
vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
void xring_pcie1_boot_init(void);
int  xring_bt_boot_init(void);

extern const uint8_t jinghu_mt6639_patch_blob[];
extern const uint32_t jinghu_mt6639_patch_size;
extern const uint8_t jinghu_mt6639_ram_blob[];
extern const uint32_t jinghu_mt6639_ram_size;
extern const uint8_t jinghu_mt6639_bt_blob[];
extern const uint32_t jinghu_mt6639_bt_size;

int xring_pmic_enable_clk32k_o2(uint8_t *outBefore, uint8_t *outAfter);
int violin_wifi_fw_ready(void);
int violin_wifi_fw_read(const char *path, uint8_t **outBuf, size_t *outLen);
void violin_wifi_fw_free(uint8_t *buf, size_t len);
void native_wifi_net_static_init(void) __asm__("__GLOBAL__sub_I_XringWifiNet.cpp");
void sheng_wifi_probe(void);
void sheng_bluetooth_probe(void);
}

namespace {

constexpr uint64_t kSpmiPhys       = 0xE0001000ULL;
constexpr uint32_t kSpmiSize       = 0x1000u;
constexpr uint32_t kSpmiCh1Data0   = 0x01A0u; /* Strictly Channel 1 (AP non-secure) */
constexpr uint32_t kSpmiCh1Cmd     = 0x01B0u;
constexpr uint16_t kRegClk32kO2    = 0x1001u; /* TOP_REG_CRG_CONFIG3_2 (< 0x2000 NS fence) */
constexpr uint16_t kSpmiNsLimit    = 0x2000u;

static IOLock *gSpmiLock = nullptr;
static IOLock *gI2c6Lock = nullptr;
static volatile uint8_t *gSpmiVa = nullptr;

static inline uint32_t spmiRd32(uint32_t off)
{
    uint32_t v = *reinterpret_cast<volatile uint32_t *>(gSpmiVa + off);
    __asm__ volatile("dmb ld" ::: "memory");
    return v;
}

static inline void spmiWr32(uint32_t off, uint32_t val)
{
    __asm__ volatile("dmb st" ::: "memory");
    *reinterpret_cast<volatile uint32_t *>(gSpmiVa + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

static int spmiCh1XferN(uint16_t reg, uint8_t *buf, uint32_t bc, bool write)
{
    if (!gSpmiVa || !buf || bc == 0u || bc > 8u ||
        (static_cast<uint32_t>(reg) + bc) > kSpmiNsLimit) {
        return -2;
    }
    const uint32_t nwords = (bc + 3u) >> 2;
    if (write) {
        uint32_t words[2] = { 0u, 0u };
        for (uint32_t i = 0u; i < bc; ++i) {
            words[i >> 2] |= static_cast<uint32_t>(buf[i]) << ((i & 3u) * 8u);
        }
        for (uint32_t w = 0u; w < nwords; ++w) {
            spmiWr32(kSpmiCh1Data0 + w * 4u, words[w]);
        }
    }
    const uint32_t cmd = 0x80000000u | (15u << 24) | (static_cast<uint32_t>(reg) << 8) |
                         ((write ? 0x30u : 0x38u) | ((bc - 1u) & 0x07u));
    spmiWr32(kSpmiCh1Cmd, cmd);
    for (unsigned i = 0u; i < 400u; ++i) {
        uint32_t st = spmiRd32(kSpmiCh1Cmd) & ((1u << 29) | (1u << 30));
        if (st == 0u) {
            IODelay(5);
            continue;
        }
        if (st == (1u << 29)) {
            /* Exact double-read TRANS_DONE handshake from xr-spmi-controller.c / o1rtctherm_core.h */
            uint32_t st2 = spmiRd32(kSpmiCh1Cmd) & ((1u << 29) | (1u << 30));
            if (st2 == (1u << 30)) return -3;
            if (st2 != 0u) continue;
            if (!write) {
                uint32_t words[2] = { 0u, 0u };
                for (uint32_t w = 0u; w < nwords; ++w) {
                    words[w] = spmiRd32(kSpmiCh1Data0 + w * 4u);
                }
                for (uint32_t j = 0u; j < bc; ++j) {
                    buf[j] = static_cast<uint8_t>((words[j >> 2] >> ((j & 3u) * 8u)) & 0xFFu);
                }
            }
            return 0;
        }
        if (st == (1u << 30)) (void)spmiRd32(kSpmiCh1Cmd);
        return -3;
    }
    return -4;
}

static int spmiCh1Xfer(uint16_t reg, uint8_t *val, bool write)
{
    return spmiCh1XferN(reg, val, 1u, write);
}

} // namespace

static IOLock *ensureLock(IOLock **slot)
{
    IOLock *lk = __atomic_load_n(slot, __ATOMIC_ACQUIRE);
    if (!lk) {
        IOLock *fresh = IOLockAlloc();
        if (!fresh) return nullptr;
        IOLock *expected = nullptr;
        if (!__atomic_compare_exchange_n(slot, &expected, fresh, false,
                                         __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            IOLockFree(fresh);
            lk = expected;
        } else {
            lk = fresh;
        }
    }
    return lk;
}

static bool ensureSpmiMapped(void)
{
    if (__atomic_load_n(&gSpmiVa, __ATOMIC_ACQUIRE) != nullptr) return true;
    vm_offset_t va = ml_io_map(static_cast<vm_offset_t>(kSpmiPhys), kSpmiSize);
    if (!va) return false;
    __atomic_store_n(&gSpmiVa, reinterpret_cast<volatile uint8_t *>(va), __ATOMIC_RELEASE);
    return true;
}

extern "C" int jinghu_spmi_ch1_read_n(uint16_t reg, uint8_t *outBuf, uint32_t bc)
{
    if (!outBuf || bc == 0u || bc > 8u || (static_cast<uint32_t>(reg) + bc) > kSpmiNsLimit) return -2;
    IOLock *lk = ensureLock(&gSpmiLock);
    if (!lk) return -1;
    IOLockLock(lk);
    int rc = ensureSpmiMapped() ? spmiCh1XferN(reg, outBuf, bc, false) : -1;
    IOLockUnlock(lk);
    return rc;
}

extern "C" int jinghu_spmi_ch1_write_n(uint16_t reg, const uint8_t *inBuf, uint32_t bc)
{
    if (!inBuf || bc == 0u || bc > 8u || (static_cast<uint32_t>(reg) + bc) > kSpmiNsLimit) return -2;
    IOLock *lk = ensureLock(&gSpmiLock);
    if (!lk) return -1;
    uint8_t tmp[8] = {};
    for (uint32_t i = 0u; i < bc; ++i) tmp[i] = inBuf[i];
    IOLockLock(lk);
    int rc = ensureSpmiMapped() ? spmiCh1XferN(reg, tmp, bc, true) : -1;
    IOLockUnlock(lk);
    return rc;
}

extern "C" int jinghu_spmi_ch1_read8(uint16_t reg, uint8_t *outVal)
{
    return jinghu_spmi_ch1_read_n(reg, outVal, 1u);
}

extern "C" int jinghu_spmi_ch1_write8(uint16_t reg, uint8_t val)
{
    return jinghu_spmi_ch1_write_n(reg, &val, 1u);
}

extern "C" void jinghu_i2c6_lock(void)
{
    IOLock *lk = ensureLock(&gI2c6Lock);
    if (lk) IOLockLock(lk);
}

extern "C" void jinghu_i2c6_unlock(void)
{
    IOLock *lk = __atomic_load_n(&gI2c6Lock, __ATOMIC_ACQUIRE);
    if (lk) IOLockUnlock(lk);
}

extern "C" int xring_pmic_enable_clk32k_o2(uint8_t *outBefore, uint8_t *outAfter)
{
    if (outBefore) *outBefore = 0u;
    if (outAfter) *outAfter = 0u;

    IOLock *lk = ensureLock(&gSpmiLock);
    if (!lk) return -1;

    uint8_t before = 0u, after = 0u;
    int rc = -1;
    IOLockLock(lk);
    if (ensureSpmiMapped()) {
        for (unsigned att = 0u; att < 5u; ++att) {
            rc = spmiCh1Xfer(kRegClk32kO2, &before, false);
            if (rc == 0) break;
            IODelay(200);
        }
        if (rc == 0) {
            if ((before & 1u) != 0u) {
                after = before;
            } else {
                uint8_t want = static_cast<uint8_t>(before | 1u);
                rc = spmiCh1Xfer(kRegClk32kO2, &want, true);
                if (rc == 0) {
                    rc = spmiCh1Xfer(kRegClk32kO2, &after, false);
                }
            }
        }
    }
    IOLockUnlock(lk);

    if (outBefore) *outBefore = before;
    if (outAfter) *outAfter = after;
    printf("[JINGHU_WIFI] PMIC clk32k_o2 (0x1001) rc=%d before=0x%02x after=0x%02x\n",
           rc, before, after);
    return rc;
}

extern "C" int violin_wifi_fw_ready(void)
{
    return (jinghu_mt6639_patch_size > 0u && jinghu_mt6639_ram_size > 0u) ? 1 : 0;
}

static bool containsSubstr(const char *hay, const char *needle)
{
    if (!hay || !needle || !*needle) return false;
    const size_t nlen = strlen(needle);
    for (const char *p = hay; *p; ++p) {
        if (strncmp(p, needle, nlen) == 0) return true;
    }
    return false;
}

extern "C" int violin_wifi_fw_read(const char *path, uint8_t **outBuf, size_t *outLen)
{
    if (!path || !outBuf || !outLen) return -22;
    if (containsSubstr(path, "BT_RAM_CODE")) {
        *outBuf = const_cast<uint8_t *>(jinghu_mt6639_bt_blob);
        *outLen = static_cast<size_t>(jinghu_mt6639_bt_size);
        return 0;
    }
    if (containsSubstr(path, "PATCH")) {
        *outBuf = const_cast<uint8_t *>(jinghu_mt6639_patch_blob);
        *outLen = static_cast<size_t>(jinghu_mt6639_patch_size);
        return 0;
    }
    if (containsSubstr(path, "RAM_CODE")) {
        *outBuf = const_cast<uint8_t *>(jinghu_mt6639_ram_blob);
        *outLen = static_cast<size_t>(jinghu_mt6639_ram_size);
        return 0;
    }
    *outBuf = nullptr;
    *outLen = 0u;
    return -2;
}

extern "C" void violin_wifi_fw_free(uint8_t *, size_t)
{
    /* Embedded __TEXT,__const blobs: no heap free needed. */
}

extern "C" void native_wifi_net_static_init(void)
{
    /* macOS 27.3 XringWifiNet.cpp builds with SHENG_WIFI_ETHERNET=1 (zero local metaclasses). */
}

extern "C" void sheng_wifi_probe(void)
{
    xring_pcie1_boot_init();
}

extern "C" void sheng_bluetooth_probe(void)
{
    uint32_t btArg = 0u;
    if (!PE_parse_boot_argn("bluetooth", &btArg, sizeof(btArg)) || btArg == 0u) {
        return;
    }
    (void)xring_bt_boot_init();
}
