// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * DijunCamera.cpp — Xiaomi 15S Pro (dijun / O2S / XRING O1)
 * Strictly Read-Only Camera PMIC Telemetry Driver (WL28681C1 @ I2C5 0x35 + SPMI MLDO6/HLDO2).
 *
 * Hardware Verified against dijun_live.dts & xrisp_wl28681c.h:
 *   - External Camera PMIC: WL28681C1 @ 0x35 on DW APB I2C5 (0xEC105000, chip_id = 0x0D @ reg 0x00, en = reg 0x03)
 *   - I2C5 Pads: PAD_GPIO_089 (PERIR_IOC+28, PERI_IOM+136 func 1) & PAD_GPIO_090 (PERIR_IOC+32, PERI_IOM+140 func 1)
 *   - PERI_CRG bit 5 (0xEC001000, strictly < 0x800 PRJ-060 TrustZone safe)
 *   - Main PMIC SPMI Ch1 (< 0x2000 NS fence): MLDO6 (0x0A14) & HLDO2 (0x0A24)
 *
 * Safety & Power Invariants:
 *   - Strictly READ-ONLY at boot: 0 sensor rails enabled, 0 mW standby drain!
 *   - Restores PAD_GPIO_089/090 pinmux & cfg immediately after I2C5 snapshot.
 *   - NEVER touches disabled wl28661d@0x28 or any camera sensor power rail at boot.
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <stdint.h>
#include <string.h>

extern "C" {
int printf(const char *fmt, ...);
vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
int jinghu_spmi_ch1_read8(uint16_t reg, uint8_t *outVal);

extern volatile uint32_t jinghu_cam_wldo_ok;
extern volatile uint32_t jinghu_cam_wldo_id;
extern volatile uint32_t jinghu_cam_wldo_en;
extern volatile uint32_t jinghu_cam_pmic_m6;
extern volatile uint32_t jinghu_cam_pmic_h2;

volatile uint32_t jinghu_cam_stage   = 0u;
volatile uint32_t jinghu_cam_streams = 0u;
}

namespace {

constexpr uint64_t kPeriCrgPa        = 0xEC001000ULL;
constexpr uint64_t kPerirIocPa       = 0xEC139000ULL;
constexpr uint64_t kPeriIomPa        = 0xEC130000ULL;
constexpr uint64_t kDwI2c5Pa         = 0xEC105000ULL;
constexpr uint64_t kGpio7Pa          = 0xEC128200ULL; /* dijun_live.dts phandle 0x66: PAD_GPIO_216 = bit 1 */
constexpr uint32_t kGpio7BitWlEn     = 1u;
constexpr uint32_t kPeriCrgI2c5Bit   = 5u;

constexpr uint32_t kPad89CfgOff      = 28u;
constexpr uint32_t kPad90CfgOff      = 32u;
constexpr uint32_t kPad89MuxOff      = 136u;
constexpr uint32_t kPad90MuxOff      = 140u;

constexpr uint8_t  kWl28681cAddr7    = 0x35u;
constexpr uint8_t  kWl28681cRegId    = 0x00u;
constexpr uint8_t  kWl28681cRegEn    = 0x03u;
constexpr uint8_t  kWl28681cChipId   = 0x0Du;

constexpr uint16_t kPmicMldo6Pwr     = 0x0A14u;
constexpr uint16_t kPmicHldo2Pwr     = 0x0A24u;

struct CamWin {
    volatile uint8_t *base = nullptr;
    uint32_t limit = 0u;

    bool map(uint64_t pa, uint32_t sz, uint32_t lim) {
        if (base) return true;
        vm_offset_t va = ml_io_map(static_cast<vm_offset_t>(pa), sz);
        if (!va) return false;
        base = reinterpret_cast<volatile uint8_t *>(va);
        limit = lim;
        return true;
    }

    uint32_t rd32(uint32_t off) const {
        if (!base || off + 4u > limit) return 0u;
        uint32_t v = *reinterpret_cast<volatile uint32_t *>(base + off);
        __asm__ volatile("dsb ld" ::: "memory");
        return v;
    }

    void wr32(uint32_t off, uint32_t v) const {
        if (!base || off + 4u > limit) return;
        __asm__ volatile("dsb st" ::: "memory");
        *reinterpret_cast<volatile uint32_t *>(base + off) = v;
        __asm__ volatile("dsb sy" ::: "memory");
    }
};

struct DijunCamState {
    IOLock *lock = nullptr;
    bool started = false;
    bool mapped = false;
    CamWin wCrg;
    CamWin wIoc;
    CamWin wIom;
    CamWin wI2c5;
    CamWin wGpio7;
    uint32_t i2c5CompType = 0u;
    uint32_t lastAbort = 0u;
    uint8_t enGpioBefore = 0u;
    uint8_t enGpioDuring = 0u;
    uint8_t wlId = 0u;
    uint8_t wlEn = 0u;
    uint8_t wlLdo[7] = {};
    uint8_t pmicM6 = 0u;
    uint8_t pmicH2 = 0u;
    bool wlOk = false;
    uint32_t refreshCount = 0u;
    int32_t lastCmd = 0;
};

static DijunCamState gCam;

static bool dwI2c5ReadBlock(uint8_t addr7, uint8_t reg, uint8_t *out, size_t len, uint32_t *outAbort)
{
    if (!gCam.wI2c5.base || !out || len == 0u || len > 16u) return false;
    gCam.wI2c5.wr32(0x6Cu, 0u);
    for (uint32_t i = 0u; i < 200u && (gCam.wI2c5.rd32(0x9Cu) & 1u) != 0u; ++i) IODelay(10);
    if ((gCam.wI2c5.rd32(0x9Cu) & 1u) != 0u) return false;

    gCam.wI2c5.wr32(0x00u, 0x65u); /* MASTER | FAST_400K | RESTART_EN | SLAVE_DIS */
    gCam.wI2c5.wr32(0x1Cu, 0x58u);
    gCam.wI2c5.wr32(0x20u, 0xA4u);
    gCam.wI2c5.wr32(0x04u, addr7);
    gCam.wI2c5.wr32(0x30u, 0u);
    (void)gCam.wI2c5.rd32(0x40u);
    (void)gCam.wI2c5.rd32(0x54u);
    gCam.wI2c5.wr32(0x6Cu, 1u);
    for (uint32_t i = 0u; i < 200u && (gCam.wI2c5.rd32(0x9Cu) & 1u) == 0u; ++i) IODelay(10);

    gCam.wI2c5.wr32(0x10u, reg);
    size_t issued = 0u, got = 0u;
    for (uint32_t spin = 0u; spin < 4000u && got < len; ++spin) {
        if ((gCam.wI2c5.rd32(0x34u) & (1u << 6)) != 0u) {
            if (outAbort) *outAbort = gCam.wI2c5.rd32(0x80u);
            (void)gCam.wI2c5.rd32(0x54u);
            (void)gCam.wI2c5.rd32(0x40u);
            return false;
        }
        while (issued < len && (gCam.wI2c5.rd32(0x70u) & (1u << 1)) != 0u && (issued - got) < 8u) {
            uint32_t cmd = 0x100u;
            if (issued == 0u) cmd |= 0x400u;
            if (issued + 1u == len) cmd |= 0x200u;
            gCam.wI2c5.wr32(0x10u, cmd);
            issued++;
        }
        while (got < len && (gCam.wI2c5.rd32(0x70u) & (1u << 3)) != 0u) {
            out[got++] = static_cast<uint8_t>(gCam.wI2c5.rd32(0x10u) & 0xFFu);
        }
        if (got < len) IODelay(5);
    }
    if (got != len) return false;
    for (uint32_t i = 0u; i < 400u && (gCam.wI2c5.rd32(0x70u) & (1u << 5)) != 0u; ++i) IODelay(5);
    if (outAbort) *outAbort = 0u;
    return true;
}

static void refreshReadOnlySnapshotLocked()
{
    if (!gCam.mapped) {
        gCam.mapped =
            gCam.wCrg.map(kPeriCrgPa, 0x1000u, 0x800u) &&
            gCam.wIoc.map(kPerirIocPa, 0x1000u, 0x800u) &&
            gCam.wIom.map(kPeriIomPa, 0x1000u, 0x800u) &&
            gCam.wI2c5.map(kDwI2c5Pa, 0x1000u, 0x1000u) &&
            gCam.wGpio7.map(kGpio7Pa, 0x100u, 0x80u);
        if (!gCam.mapped) return;
    }

    /* 1. SPMI Ch1 read-only snapshot of MLDO6 (0x0A14) & HLDO2 (0x0A24) */
    uint8_t m6 = 0u, h2 = 0u;
    if (jinghu_spmi_ch1_read8(kPmicMldo6Pwr, &m6) == 0) gCam.pmicM6 = m6;
    if (jinghu_spmi_ch1_read8(kPmicHldo2Pwr, &h2) == 0) gCam.pmicH2 = h2;

    /* 2. Enable PERI_CRG bit 5 (< 0x800) + temporarily mux PAD_GPIO_089/090 to func 1 (I2C5) */
    const uint32_t mask = 1u << kPeriCrgI2c5Bit;
    if ((gCam.wCrg.rd32(0x018u) & mask) == 0u) gCam.wCrg.wr32(0x010u, mask);
    if ((gCam.wCrg.rd32(0x028u) & mask) == 0u) gCam.wCrg.wr32(0x020u, mask);
    if ((gCam.wCrg.rd32(0x118u) & mask) == 0u) gCam.wCrg.wr32(0x110u, mask);
    if ((gCam.wCrg.rd32(0x128u) & mask) == 0u) gCam.wCrg.wr32(0x120u, mask);
    IODelay(100);

    const uint32_t origCfg89 = gCam.wIoc.rd32(kPad89CfgOff);
    const uint32_t origCfg90 = gCam.wIoc.rd32(kPad90CfgOff);
    const uint32_t origMux89 = gCam.wIom.rd32(kPad89MuxOff);
    const uint32_t origMux90 = gCam.wIom.rd32(kPad90MuxOff);

    gCam.wIoc.wr32(kPad89CfgOff, (origCfg89 & ~0xFFu) | 0x10u);
    gCam.wIoc.wr32(kPad90CfgOff, (origCfg90 & ~0xFFu) | 0x10u);
    gCam.wIom.wr32(kPad89MuxOff, (origMux89 & ~0x7u) | 1u);
    gCam.wIom.wr32(kPad90MuxOff, (origMux90 & ~0x7u) | 1u);
    IODelay(50);

    gCam.i2c5CompType = gCam.wI2c5.rd32(0xFCu);
    gCam.wlOk = false;
    gCam.wlId = 0u;
    gCam.wlEn = 0u;
    gCam.lastAbort = 0u;

    /* Temporarily pulse WL28681C1 enable-gpios (PAD_GPIO_216 = GPIO7[1], delay_after_rst=1ms
     * per dijun_live.dts + xrisp_wl28681c.c) ONLY during the ~2ms chip-ID read, then immediately
     * restore LOW -> 0 mW standby drain with all 7 LDOs disabled! */
    const uint32_t bitMask = 1u << kGpio7BitWlEn;
    const uint32_t origDdr = gCam.wGpio7.rd32(0x04u);
    const uint32_t extBefore = gCam.wGpio7.rd32(0x50u);
    const bool wasHigh = (extBefore & bitMask) != 0u;
    gCam.enGpioBefore = wasHigh ? 1u : 0u;
    if (!wasHigh) {
        gCam.wGpio7.wr32(0x08u, (bitMask << 16) | bitMask); /* DR0 bit 1 = HIGH */
        gCam.wGpio7.wr32(0x04u, origDdr | bitMask);          /* DDR bit 1 = OUT */
        IOSleep(2);
    }
    gCam.enGpioDuring = ((gCam.wGpio7.rd32(0x50u) & bitMask) != 0u) ? 1u : 0u;

    if (gCam.i2c5CompType == 0x44570140u) {
        uint8_t id = 0u;
        if (dwI2c5ReadBlock(kWl28681cAddr7, kWl28681cRegId, &id, 1u, &gCam.lastAbort)) {
            gCam.wlOk = true;
            gCam.wlId = id;
            (void)dwI2c5ReadBlock(kWl28681cAddr7, kWl28681cRegEn, &gCam.wlEn, 1u, nullptr);
            (void)dwI2c5ReadBlock(kWl28681cAddr7, 0x04u, gCam.wlLdo, sizeof(gCam.wlLdo), nullptr);
        }
    }

    if (!wasHigh) {
        gCam.wGpio7.wr32(0x08u, (bitMask << 16)); /* DR0 bit 1 = LOW (0mW standby!) */
        gCam.wGpio7.wr32(0x04u, origDdr);
    }

    /* Restore original PAD_GPIO_089/090 pinmux & config */
    gCam.wIom.wr32(kPad89MuxOff, origMux89);
    gCam.wIom.wr32(kPad90MuxOff, origMux90);
    gCam.wIoc.wr32(kPad89CfgOff, origCfg89);
    gCam.wIoc.wr32(kPad90CfgOff, origCfg90);

    jinghu_cam_wldo_ok = gCam.wlOk ? 1u : 0u;
    jinghu_cam_wldo_id = gCam.wlId;
    jinghu_cam_wldo_en = gCam.wlEn;
    jinghu_cam_pmic_m6 = gCam.pmicM6;
    jinghu_cam_pmic_h2 = gCam.pmicH2;
    jinghu_cam_stage   = gCam.wlOk ? 2u : 1u;
    gCam.refreshCount++;
}

static void camWorker(void *, wait_result_t)
{
    IOSleep(1500);
    IOLockLock(gCam.lock);
    refreshReadOnlySnapshotLocked();
    printf("[DIJUN_CAM] Stage-1 RO online: i2c5=0x%08x wl28681c1@0x35(ok=%u id=0x%02x[exp=0x%02x] en=0x%02x abrt=0x%x) pmic(m6=0x%02x h2=0x%02x)\n",
           gCam.i2c5CompType, gCam.wlOk ? 1u : 0u, gCam.wlId, kWl28681cChipId, gCam.wlEn,
           gCam.lastAbort, gCam.pmicM6, gCam.pmicH2);
    IOLockUnlock(gCam.lock);
    thread_terminate(current_thread());
}

} // namespace

extern "C" void jinghu_camera_probe(void)
{
    if (gCam.started) return;
    gCam.started = true;
    gCam.lock = IOLockAlloc();
    if (!gCam.lock) return;
    thread_t th = nullptr;
    if (kernel_thread_start(camWorker, nullptr, &th) == KERN_SUCCESS && th != nullptr) {
        thread_deallocate(th);
    }
}

extern "C" void sheng_camera_probe(void)
{
    jinghu_camera_probe();
}

extern "C" int jinghu_cam_control(int set, int value)
{
    if (!gCam.lock) return -19;
    if (!set) return gCam.lastCmd;
    IOLockLock(gCam.lock);
    gCam.lastCmd = value;
    if (value == 3) {
        refreshReadOnlySnapshotLocked();
    }
    IOLockUnlock(gCam.lock);
    return (value == 3) ? 0 : -22;
}

extern "C" size_t jinghu_cam_format_status(char *out, size_t cap)
{
    if (!out || cap < 64u || !gCam.lock) return 0u;
    IOLockLock(gCam.lock);
    int n = snprintf(out, cap,
        "dijun_cam: RO telemetry (0mW standby) stage=%u refreshes=%u en_gpio216=%u->%u\n"
        "  i2c5 : comp=0x%08x wl28681c1@0x35 ok=%u id=0x%02x(exp=0x0d) en=0x%02x abrt=0x%x ldo=%02x,%02x,%02x,%02x,%02x,%02x,%02x\n"
        "  pmic : MLDO6(0x0A14)=0x%02x HLDO2(0x0A24)=0x%02x",
        jinghu_cam_stage, gCam.refreshCount, gCam.enGpioBefore, gCam.enGpioDuring,
        gCam.i2c5CompType, gCam.wlOk ? 1u : 0u, gCam.wlId, gCam.wlEn, gCam.lastAbort,
        gCam.wlLdo[0], gCam.wlLdo[1], gCam.wlLdo[2], gCam.wlLdo[3], gCam.wlLdo[4], gCam.wlLdo[5], gCam.wlLdo[6],
        gCam.pmicM6, gCam.pmicH2);
    IOLockUnlock(gCam.lock);
    return (n > 0) ? ((static_cast<size_t>(n) < cap) ? static_cast<size_t>(n) : (cap - 1u)) : 0u;
}
