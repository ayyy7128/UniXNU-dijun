// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * DijunSensors.cpp — Strictly NS-EL1 XRING O1 SensorHub Telemetry & Pre-UVLO Low-Battery Guard
 * for Xiaomi 15S Pro (dijun / O2S / macOS 27.3).
 *
 * Combines two verified upstream UniXNU-xring-o1-common subsystems safely for dijun:
 *   1. SensorHub NS-EL1 Telemetry (XringSensorCore.h / dijun_live.dts):
 *        - LPIS_CRG (0xE0020000, strictly < 0x800 PRJ-060 safe)
 *        - LPIS_ACTRL (0xE1508000, strictly < 0x800: SH_DFX_SYS_STATUS +0x80, SH_STATUS +0x88, SH_AOC_ON +0x7C4)
 *        - LPIS_IPC_NS PL320 (0xE1509000, PERIPHID = 0x00041320)
 *        - rsv_mem_ns_sensorhub (0x45000000..0x45480000 Normal WB: log ring, DTS header RO, IPC SHM)
 *        - PMIC Sensor Rails RO via SPMI Ch1 (< 0x2000): LLDO3, MLDO4, HLDO6
 *        - IRON LAW: NEVER touches 0x43E80000 (sec SHUB), SPI10 (0xE080C000), CS40L26@0x43,
 *                    PMIC >= 0x2000, or overwrites 0x45300000 with O81A DTS!
 *   2. Pre-UVLO Low-Battery Hardware Protection (XringLowBatGuard):
 *        - ZERO I2C6 accesses (reads atomic xring_batt_* globals from DijunBattery.cpp!)
 *        - Warning stage: discharging && (vbat <= 3350 mV || soc <= 3%) sustained >= 10s
 *        - Critical pre-UVLO stage: discharging && (vbat <= 3200 mV || (soc <= 1% && vbat <= 3300 mV))
 *          sustained >= 15s (with vbat >= 2000 mV sanity floor) -> PSCI_SYSTEM_OFF (0x84000008)!
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/thread.h>
#include <libkern/c++/OSSharedPtr.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

extern "C" {
int printf(const char *fmt, ...);
vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
int jinghu_spmi_ch1_read8(uint16_t reg, uint8_t *outVal);

extern volatile uint32_t xring_batt_ready;
extern volatile uint32_t xring_batt_soc;
extern volatile uint32_t xring_batt_mv;
extern volatile int32_t  xring_batt_ma;
extern volatile uint32_t xring_batt_charging;
extern volatile uint32_t xring_batt_ext;
}

namespace {

/* Verified XRING O1 SensorHub NS-EL1 physical addresses (dijun_live.dts + XringSensorCore.h) */
constexpr uint64_t kLpisCrgPa        = 0xE0020000ULL;
constexpr uint64_t kLpisActrlPa      = 0xE1508000ULL;
constexpr uint64_t kLpisIpcNsPa      = 0xE1509000ULL;
constexpr uint64_t kShubLogHeadPa    = 0x450FFFF0ULL; /* inside 0x45000000..0x45100000 */
constexpr uint64_t kShubDtsPa        = 0x45300000ULL; /* RO inspect only — NEVER overwrite! */
constexpr uint64_t kShubSh2ApPa      = 0x45340000ULL; /* IPC SH2AP SHM header */

constexpr uint32_t kPl320PeriphIdOff = 0x0FE0u;
constexpr uint32_t kPl320ExpId       = 0x00041320u;

/* PMIC NS SPMI Ch1 (< 0x2000) sensor rails RO */
constexpr uint16_t kPmicLldo3Pwr     = 0x0A08u;
constexpr uint16_t kPmicMldo4Pwr     = 0x0A0Cu;
constexpr uint16_t kPmicHldo6Pwr     = 0x0A34u;

struct SensorMmio {
    volatile uint8_t *va = nullptr;
    uint32_t limit = 0u;

    bool map(uint64_t pa, uint32_t sz, uint32_t lim) {
        if (va) return true;
        vm_offset_t v = ml_io_map(static_cast<vm_offset_t>(pa), sz);
        if (!v) return false;
        va = reinterpret_cast<volatile uint8_t *>(v);
        limit = lim;
        return true;
    }

    uint32_t rd32(uint32_t off) const {
        if (!va || off + 4u > limit) return 0u;
        uint32_t v = *reinterpret_cast<volatile uint32_t *>(va + off);
        __asm__ volatile("dsb ld" ::: "memory");
        return v;
    }
};

struct DijunSensorsState {
    IOLock *lock = nullptr;
    bool started = false;
    bool mapped = false;
    SensorMmio wCrg;
    SensorMmio wActrl;
    SensorMmio wIpc;

    uint32_t crgRst2 = 0u;
    uint32_t sysStat = 0u;
    uint32_t shStat  = 0u;
    uint32_t aocOn   = 0u;
    uint32_t pl320Id = 0u;
    uint32_t logWr   = 0u;
    uint32_t logRd   = 0u;
    uint32_t dtsBspSz = 0u;
    uint32_t sh2ApMagic = 0u;
    uint8_t  lldo3 = 0xFFu;
    uint8_t  mldo4 = 0xFFu;
    uint8_t  hldo6 = 0xFFu;
    uint32_t refreshes = 0u;
};

static DijunSensorsState gSens;

static bool readDramU32Ro(uint64_t physAddr, uint32_t *outVal)
{
    if (!outVal) return false;
    /* Hard NS fence: strictly inside rsv_mem_ns_sensorhub 0x45000000..0x45480000 */
    if (physAddr < 0x45000000ULL || physAddr + 4ULL > 0x45480000ULL) return false;
    const uint64_t pagePa = physAddr & ~0x3FFFULL;
    const uint32_t pageOff = static_cast<uint32_t>(physAddr & 0x3FFFULL);
    OSSharedPtr<IOMemoryDescriptor> d(
        IOMemoryDescriptor::withPhysicalAddress(pagePa, 0x4000u, kIODirectionIn), OSNoRetain);
    if (!d) return false;
    IOMemoryMap *m = d->map(kIOMapAnywhere | kIOMapCopybackInnerCache);
    if (!m) return false;
    uintptr_t va = static_cast<uintptr_t>(m->getVirtualAddress()) + pageOff;
    uintptr_t cl = va & ~63ULL;
    __asm__ volatile("dc civac, %0\ndsb sy" :: "r"(cl) : "memory");
    *outVal = *reinterpret_cast<volatile uint32_t *>(va);
    __asm__ volatile("dsb ld" ::: "memory");
    m->release();
    return true;
}

static void refreshSensorsLocked()
{
    if (!gSens.mapped) {
        gSens.mapped =
            gSens.wCrg.map(kLpisCrgPa, 0x1000u, 0x800u) &&
            gSens.wActrl.map(kLpisActrlPa, 0x1000u, 0x800u) &&
            gSens.wIpc.map(kLpisIpcNsPa, 0x1000u, 0x1000u);
        if (!gSens.mapped) return;
    }

    gSens.crgRst2 = gSens.wCrg.rd32(0x028u);
    gSens.sysStat = gSens.wActrl.rd32(0x080u);
    gSens.shStat  = gSens.wActrl.rd32(0x088u);
    gSens.aocOn   = gSens.wActrl.rd32(0x7C4u);

    uint32_t p0 = gSens.wIpc.rd32(kPl320PeriphIdOff + 0x00u) & 0xFFu;
    uint32_t p1 = gSens.wIpc.rd32(kPl320PeriphIdOff + 0x04u) & 0xFFu;
    uint32_t p2 = gSens.wIpc.rd32(kPl320PeriphIdOff + 0x08u) & 0xFFu;
    uint32_t p3 = gSens.wIpc.rd32(kPl320PeriphIdOff + 0x0Cu) & 0xFFu;
    gSens.pl320Id = p0 | (p1 << 8) | (p2 << 16) | (p3 << 24);

    (void)readDramU32Ro(kShubLogHeadPa + 0u, &gSens.logWr);
    (void)readDramU32Ro(kShubLogHeadPa + 4u, &gSens.logRd);
    (void)readDramU32Ro(kShubDtsPa + 0u,     &gSens.dtsBspSz);
    (void)readDramU32Ro(kShubSh2ApPa + 0u,   &gSens.sh2ApMagic);

    uint8_t v = 0xFFu;
    if (jinghu_spmi_ch1_read8(kPmicLldo3Pwr, &v) == 0) gSens.lldo3 = v;
    if (jinghu_spmi_ch1_read8(kPmicMldo4Pwr, &v) == 0) gSens.mldo4 = v;
    if (jinghu_spmi_ch1_read8(kPmicHldo6Pwr, &v) == 0) gSens.hldo6 = v;
    gSens.refreshes++;
}

/* Pre-UVLO Low-Battery Protection FSM (0 I2C race, reads DijunBattery atomics) */
struct LowBatState {
    bool started = false;
    bool enabled = true;
    uint32_t stage = 0u;      /* 0=normal, 1=warn, 2=critical_shutdown */
    uint32_t warnTicks = 0u;
    uint32_t critTicks = 0u;
    uint32_t polls = 0u;
    uint32_t lastMv = 0u;
    uint32_t lastSoc = 0u;
    int32_t  lastMa = 0;
};
static LowBatState gLb;

static void lowbatWorker(void *, wait_result_t)
{
    uint32_t en = 1u;
    if (PE_parse_boot_argn("xring-lowbat-guard", &en, sizeof(en)) && en == 0u) {
        gLb.enabled = false;
        thread_terminate(current_thread());
        return;
    }
    IOSleep(6000);
    for (;;) {
        IOSleep(1000);
        if (!__atomic_load_n(&xring_batt_ready, __ATOMIC_ACQUIRE)) continue;
        const uint32_t mv  = __atomic_load_n(&xring_batt_mv, __ATOMIC_ACQUIRE);
        const uint32_t soc = __atomic_load_n(&xring_batt_soc, __ATOMIC_ACQUIRE);
        const int32_t  ma  = __atomic_load_n(&xring_batt_ma, __ATOMIC_ACQUIRE);
        const uint32_t ext = __atomic_load_n(&xring_batt_ext, __ATOMIC_ACQUIRE);
        const uint32_t chg = __atomic_load_n(&xring_batt_charging, __ATOMIC_ACQUIRE);

        gLb.polls++;
        gLb.lastMv = mv;
        gLb.lastSoc = soc;
        gLb.lastMa = ma;

        const bool discharging = (ext == 0u && chg == 0u && mv >= 2000u && mv <= 5000u);
        if (!discharging) {
            gLb.warnTicks = 0u;
            gLb.critTicks = 0u;
            gLb.stage = 0u;
            continue;
        }
        const bool isCrit = (mv <= 3200u) || (soc <= 1u && mv <= 3300u);
        const bool isWarn = isCrit || (mv <= 3350u) || (soc <= 3u);
        if (isWarn) {
            if (gLb.warnTicks < 1000u) gLb.warnTicks++;
            if (gLb.warnTicks == 10u) {
                gLb.stage = 1u;
                printf("[DIJUN_LOWBAT] WARN: low battery sustained 10s (vbat=%umV soc=%u%% ma=%d)\n",
                       mv, soc, ma);
            }
        } else {
            gLb.warnTicks = 0u;
            gLb.stage = 0u;
        }
        if (isCrit) {
            if (gLb.critTicks < 1000u) gLb.critTicks++;
            if (gLb.critTicks >= 15u) {
                gLb.stage = 2u;
                printf("[DIJUN_LOWBAT] CRITICAL PRE-UVLO (%umV, %u%%) -> PSCI_SYSTEM_OFF (0x84000008)!\n",
                       mv, soc);
                IOSleep(200);
                register uint64_t x0 __asm__("x0") = 0x84000008ULL;
                __asm__ volatile("smc #0" : "+r"(x0) :: "memory");
            }
        } else {
            gLb.critTicks = 0u;
        }
    }
}

static void sensorsWorker(void *, wait_result_t)
{
    IOSleep(2000);
    IOLockLock(gSens.lock);
    refreshSensorsLocked();
    printf("[DIJUN_SENS] SHUB NS-EL1 probe: pl320=0x%08x(exp=0x%08x) crg_rst2=0x%x sys=0x%x(rdy=%u) sh=0x%x aoc=0x%x dts_sz=0x%x sh2ap=0x%x log=(%u/%u) pmic(l3=%02x,m4=%02x,h6=%02x)\n",
           gSens.pl320Id, kPl320ExpId, gSens.crgRst2, gSens.sysStat,
           (gSens.sysStat >> 29) & 1u, gSens.shStat, gSens.aocOn,
           gSens.dtsBspSz, gSens.sh2ApMagic, gSens.logWr, gSens.logRd,
           gSens.lldo3, gSens.mldo4, gSens.hldo6);
    IOLockUnlock(gSens.lock);
    thread_terminate(current_thread());
}

} // namespace

extern "C" void dijun_sensors_probe(void)
{
    if (!gSens.started) {
        gSens.started = true;
        gSens.lock = IOLockAlloc();
        if (gSens.lock) {
            thread_t th = nullptr;
            if (kernel_thread_start(sensorsWorker, nullptr, &th) == KERN_SUCCESS && th != nullptr) {
                thread_deallocate(th);
            }
        }
    }
    if (!gLb.started) {
        gLb.started = true;
        thread_t th = nullptr;
        if (kernel_thread_start(lowbatWorker, nullptr, &th) == KERN_SUCCESS && th != nullptr) {
            thread_deallocate(th);
        }
    }
}

extern "C" size_t jinghu_sensors_format_status(char *out, size_t cap)
{
    if (!out || cap < 64u || !gSens.lock) return 0u;
    IOLockLock(gSens.lock);
    refreshSensorsLocked();
    int n = snprintf(out, cap,
        "dijun_sensors: SHUB NS-EL1 telemetry (zero O81A overwrite, PRJ-060 safe) refreshes=%u\n"
        "  shub : pl320=0x%08x(ok=%u) crg_rst2=0x%x sys_stat=0x%x(rdy=%u) sh_stat=0x%x aoc=0x%x\n"
        "  ddr  : ns_ddr=0x45000000..0x45480000 dts_hdr=0x%x sh2ap=0x%x log_ptr=(wr=%u,rd=%u)\n"
        "  pmic : LLDO3(0x0A08)=0x%02x MLDO4(0x0A0C)=0x%02x HLDO6(0x0A34)=0x%02x\n"
        "  lowb : guard=%u stage=%u polls=%u vbat=%umV soc=%u%% ma=%d warn=%us crit=%us",
        gSens.refreshes,
        gSens.pl320Id, (gSens.pl320Id == kPl320ExpId) ? 1u : 0u,
        gSens.crgRst2, gSens.sysStat, (gSens.sysStat >> 29) & 1u, gSens.shStat, gSens.aocOn,
        gSens.dtsBspSz, gSens.sh2ApMagic, gSens.logWr, gSens.logRd,
        gSens.lldo3, gSens.mldo4, gSens.hldo6,
        gLb.enabled ? 1u : 0u, gLb.stage, gLb.polls, gLb.lastMv, gLb.lastSoc, gLb.lastMa,
        gLb.warnTicks, gLb.critTicks);
    IOLockUnlock(gSens.lock);
    return (n > 0) ? ((static_cast<size_t>(n) < cap) ? static_cast<size_t>(n) : (cap - 1u)) : 0u;
}
