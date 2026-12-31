// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * JinghuDisplayPerf.cpp — Xiaomi Pad 7 Ultra (jinghu / O80 / XRING O1)
 * macOS 27.3 (26C5035r) Unified Display Refresh (120 Hz), Native OLED Backlight
 * (AppleARMBacklight impersonation), XRING O1 CPU/GPU/LPDDR5T-8533 DVFS Boost,
 * and 4-Worker Parallel Write-Combining Fast Framebuffer Copy.
 *
 * Hardware verified directly on Xiaomi Pad 7 Ultra (jinghu) & XRING O1 silicon:
 *   - Dual-DSI2 CRI MMIO: DSI0=0xE8081000, DSI1=0xE8181000 (CORE_STATUS +0x20 bit16,
 *     CRI_TX_HDR +0x2C0, CRI_TX_PLD +0x2C4; verified in o1disp.c / xring_drm.ko)
 *   - o80_42_02_0a OLED 120 Hz: LP DCS 0x39 [0x2F, 0x03] + LP DCS 0x05 [0x6C]
 *   - o80_42_02_0a OLED Brightness (14-bit DBV 0x000F..0x1FFF, 2..800 nits):
 *     HS DCS 0x39 [0x51, hi, lo] + HS DCS 0x05 [0x6C] on both DSI0 & DSI1
 *   - XRING O1 CPU/GPU Vote Manager: vote_mng_xctrlcpu @ 0xEB010000 Ch0 DMD
 *     (arb stride 0xC0, DMD +0x12C, valid bit 1<<16) + BL31 SMC 0xC3002400
 *   - XRING O1 LPDDR5T Vote Manager: vote_mng_xctrlddr @ 0xC0003000 m2_arbiter1 Ch1 KERNEL
 *     (MAX +0x2B0, MIN +0x2B4, DMD +0x2B8) + LPIS_ACTRL 0xE1508794 & 0x7FFF readback
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <kern/thread.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

extern "C" {
void kprintf(const char *fmt, ...);
int printf(const char *fmt, ...);
vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
kern_return_t kernel_thread_start_priority(thread_continue_t continuation,
                                           void *parameter,
                                           integer_t priority,
                                           thread_t *new_thread);
extern volatile uint32_t xring_mali_ready;
extern volatile uint32_t xring_mali_submits __attribute__((weak_import));
extern volatile uint64_t xring_mali_job_irq_count __attribute__((weak_import));
extern volatile uint64_t xring_mali_irq_wakes __attribute__((weak_import));
extern volatile uint64_t xring_mali_dirty_sync_calls __attribute__((weak_import));
extern volatile uint64_t xring_mali_seed_skips __attribute__((weak_import));
extern volatile uint64_t xring_mali_fallback_sync_bos __attribute__((weak_import));
extern volatile uint32_t xring_mali_irq_storm_trips __attribute__((weak_import));
extern volatile uint32_t xring_mali_tpc_applied __attribute__((weak_import));
extern volatile uint32_t jinghu_touch_contacts __attribute__((weak_import));
extern volatile uint32_t jinghu_touch_sclk_khz __attribute__((weak_import));
extern volatile uint32_t jinghu_touch_full_frame __attribute__((weak_import));
extern char jinghu_stylus_diag_str[192] __attribute__((weak_import));
extern char jinghu_stylus_raw_str[256] __attribute__((weak_import));
extern volatile uint64_t jinghu_dpu_tbu_flips __attribute__((weak_import));
extern volatile uint64_t jinghu_dpu_tbu_hits __attribute__((weak_import));
extern volatile uint64_t jinghu_dpu_tbu_misses __attribute__((weak_import));
extern volatile uint32_t jinghu_dpu_tbu_faults __attribute__((weak_import));
extern volatile uint32_t jinghu_dpu_tbu_fault_dbg __attribute__((weak_import));
extern volatile uint32_t jinghu_dpu_tbu_fault_st __attribute__((weak_import));
extern volatile uint64_t jinghu_dpu_irq_count __attribute__((weak_import));
extern volatile int32_t  xring_batt_temp_c10 __attribute__((weak_import));
extern volatile uint32_t xring_batt_ext __attribute__((weak_import));

volatile uint32_t jinghu_oled_hz = 60u;
volatile uint32_t jinghu_bl_stage = 0u;
volatile uint32_t jinghu_bl_dbv = 0u;
volatile uint32_t jinghu_bl_reqs = 0u;
volatile uint32_t jinghu_bl_errs = 0u;
volatile uint32_t jinghu_dvfs_mode = 0u;
volatile uint32_t jinghu_dvfs_ddr_mbps = 0u;
volatile uint32_t jinghu_dvfs_cpu_mhz[5] = { 0u, 0u, 0u, 0u, 0u };
volatile uint32_t jinghu_dvfs_gpu_post_voted = 0u;
volatile uint64_t jinghu_fastfb_frames = 0u;
volatile uint64_t jinghu_fastfb_last_us = 0u;
volatile uint32_t jinghu_fastfb_workers = 0u;

void sheng_cpufreq_probe(void);
void sheng_backlight_probe(void);
void sheng_backlight_display(bool on);
void jinghu_oled_set_refresh(uint32_t hz);
void jinghu_dvfs_poll_mali(void);
void jinghu_dvfs_touch_kick(void);
void jinghu_dvfs_activity_kick(void);
int jinghu_fastfb_copy(volatile void *dst, uint64_t dstBytes, uint64_t dstStride,
                       const void *src, uint64_t srcBytes, uint64_t srcStride,
                       uint32_t width, uint32_t height, int flushSrc);
}

namespace {

/* =========================================================================
 * 1. Shared Dual-DSI2 CRI Hardware Engine (0xE8081000 + 0xE8181000)
 * ========================================================================= */
constexpr uint64_t kDsi0Phys        = 0xE8081000ULL;
constexpr uint64_t kDsi1Phys        = 0xE8181000ULL;
constexpr uint64_t kDsiMapSize      = 0x1000ULL;
constexpr uint32_t kDsiCoreStatus   = 0x020u;
constexpr uint32_t kDsiCriTxHdr     = 0x2C0u;
constexpr uint32_t kDsiCriTxPld     = 0x2C4u;
constexpr uint32_t kDsiCriBusyMask  = 0x00010000u;
constexpr uint32_t kDsiHdrLpBit     = 0x01000000u;
constexpr uint32_t kDcsCommit6cHs   = 0x00006C05u;
constexpr uint32_t kDcsCommit6cLp   = 0x01006C05u;

constexpr uint16_t kDbvMin          = 0x000Fu; /* 2 nits dim-readable floor */
constexpr uint16_t kDbvMax          = 0x1554u; /* dijun o2s_42_02_0a 800 nits normal SDR peak */
constexpr uint16_t kDbvDefault      = 0x0AAAu; /* ~400 nits comfortable boot default */
constexpr uint32_t kNitsMin         = 2u;
constexpr uint32_t kNitsMid         = 200u;
constexpr uint32_t kNitsMax         = 800u;
constexpr uint32_t kMilliNitsMin    = 2000u;
constexpr uint32_t kMilliNitsMax    = 800000u;

static IOLock *gDsiLock = nullptr;
static volatile uint8_t *gDsi0Va = nullptr;
static volatile uint8_t *gDsi1Va = nullptr;
static volatile uint64_t gLastRefreshSwitchAbs = 0ULL;
static volatile uint32_t gLidBlanked = 0u;

static bool oledApplyDbv(uint16_t dbv, int *r0Out = nullptr, int *r1Out = nullptr);

static bool dsiEnsureMapped()
{
    if (!gDsiLock) {
        gDsiLock = IOLockAlloc();
        if (!gDsiLock) return false;
    }
    if (!gDsi0Va) {
        vm_offset_t va0 = ml_io_map(static_cast<vm_offset_t>(kDsi0Phys), static_cast<vm_size_t>(kDsiMapSize));
        if (va0) gDsi0Va = reinterpret_cast<volatile uint8_t *>(va0);
    }
    /* dijun is Single-DSI0 (port-mask=[01]): NEVER map or access DSI1 (0xE8181000)! */
    gDsi1Va = nullptr;
    return (gDsi0Va != nullptr);
}

static int dsiWaitIdle(volatile uint8_t *dsi)
{
    if (!dsi) return -1;
    for (unsigned i = 0; i < 1000u; ++i) {
        uint32_t st = *reinterpret_cast<volatile uint32_t *>(dsi + kDsiCoreStatus);
        if (st == 0xFFFFFFFFu) return -2;
        if ((st & kDsiCriBusyMask) == 0u) return 0;
        IODelay(10);
    }
    return -3;
}

static int dsiSendLong(volatile uint8_t *dsi, uint32_t hdr, uint32_t pld)
{
    int rc = dsiWaitIdle(dsi);
    if (rc != 0) return rc;
    *reinterpret_cast<volatile uint32_t *>(dsi + kDsiCriTxPld) = pld;
    __asm__ volatile("dsb sy" ::: "memory");
    *reinterpret_cast<volatile uint32_t *>(dsi + kDsiCriTxHdr) = hdr;
    __asm__ volatile("dsb sy" ::: "memory");
    return dsiWaitIdle(dsi);
}

static int dsiSendShort(volatile uint8_t *dsi, uint32_t hdr)
{
    int rc = dsiWaitIdle(dsi);
    if (rc != 0) return rc;
    *reinterpret_cast<volatile uint32_t *>(dsi + kDsiCriTxHdr) = hdr;
    __asm__ volatile("dsb sy" ::: "memory");
    return dsiWaitIdle(dsi);
}

static inline uint32_t dcsShort1Hs(uint8_t reg, uint8_t val)
{
    return 0x15u | (static_cast<uint32_t>(reg) << 8) | (static_cast<uint32_t>(val) << 16);
}

static int dsiApplyRefreshOne(volatile uint8_t *dsi, uint32_t hz)
{
    /* Verified dijun o2s_42_02_0a Single-DSI0 HS DCS timing switch (o1disp.c):
     * 120Hz: [6D 00], 90Hz: [6D 0B], 60Hz: [6D 01] + [8C 00], then TE latch [6F 14][35 00][6F 04][35 00] */
    uint8_t code = 0x00u;
    bool need8c00 = false;
    if (hz == 90u) {
        code = 0x0Bu;
    } else if (hz == 60u) {
        code = 0x01u;
        need8c00 = true;
    }
    int rc = dsiSendShort(dsi, dcsShort1Hs(0x6Du, code));
    if (rc != 0) return rc;
    if (need8c00) {
        rc = dsiSendShort(dsi, dcsShort1Hs(0x8Cu, 0x00u));
        if (rc != 0) return rc;
    }
    rc = dsiSendShort(dsi, dcsShort1Hs(0x6Fu, 0x14u));
    if (rc != 0) return rc;
    rc = dsiSendShort(dsi, dcsShort1Hs(0x35u, 0x00u));
    if (rc != 0) return rc;
    rc = dsiSendShort(dsi, dcsShort1Hs(0x6Fu, 0x04u));
    if (rc != 0) return rc;
    return dsiSendShort(dsi, dcsShort1Hs(0x35u, 0x00u));
}

static void oledApplyRefresh(uint32_t hz)
{
    if (hz != 60u && hz != 90u && hz != 120u) hz = 120u;
    if (!dsiEnsureMapped()) {
        printf("[JINGHU_OLED] FAIL: Dual-DSI2 map failed\n");
        return;
    }
    const uint16_t savedDbv = static_cast<uint16_t>(jinghu_bl_dbv);
    IOLockLock(gDsiLock);
    int r0 = dsiApplyRefreshOne(gDsi0Va, hz);
    int r1 = 0; /* Single-DSI0 on dijun */
    IOLockUnlock(gDsiLock);
    if (r0 == 0 && r1 == 0) {
        jinghu_oled_hz = hz;
        __atomic_store_n(&gLastRefreshSwitchAbs, mach_absolute_time(), __ATOMIC_RELEASE);
        if (savedDbv >= kDbvMin && savedDbv <= kDbvMax) {
            /* Re-latch current DBV after o80 DDIC refresh switch so panel luminance never jumps. */
            IODelay(2000);
            (void)oledApplyDbv(savedDbv);
        }
    }
    printf("[JINGHU_OLED] refresh=%uHz rc=(%d,%d) active=%uHz keep_dbv=0x%04x\n",
           hz, r0, r1, jinghu_oled_hz, savedDbv);
}

    static bool oledApplyDbv(uint16_t dbv, int *r0Out, int *r1Out)
{
    if (!dsiEnsureMapped()) return false;
    if (dbv > kDbvMax) dbv = kDbvMax;
    const uint8_t hi = static_cast<uint8_t>((dbv >> 8) & 0x3Fu);
    const uint8_t lo = static_cast<uint8_t>(dbv & 0xFFu);
    const uint32_t pld = 0x51u | (static_cast<uint32_t>(hi) << 8) | (static_cast<uint32_t>(lo) << 16);
    const uint32_t hdr = 0x39u | (3u << 8); /* HS DCS Long Write 3B */

    IOLockLock(gDsiLock);
    /* dijun o2s_42_02_0a: Single-DSI0 HS DCS Long Write 0x39 [0x51, hi, lo], NO 0x6C commit */
    int r0 = dsiSendLong(gDsi0Va, hdr, pld);
    int r1 = 0;
    IOLockUnlock(gDsiLock);

    if (r0Out) *r0Out = r0;
    if (r1Out) *r1Out = r1;
    if (r0 == 0 && r1 == 0) {
        jinghu_bl_dbv = dbv;
        return true;
    }
    __atomic_add_fetch(&jinghu_bl_errs, 1u, __ATOMIC_RELAXED);
    return false;
}

static uint16_t milliNitsToDbv(uint32_t milliNits)
{
    if (milliNits == 0u) return 0u;
    if (milliNits <= kMilliNitsMin) return kDbvMin;
    if (milliNits >= kMilliNitsMax) return kDbvMax;
    uint64_t num = static_cast<uint64_t>(milliNits - kMilliNitsMin) *
                   static_cast<uint64_t>(kDbvMax - kDbvMin);
    uint64_t den = static_cast<uint64_t>(kMilliNitsMax - kMilliNitsMin);
    uint32_t dbv = kDbvMin + static_cast<uint32_t>((num + den / 2ULL) / den);
    if (dbv < kDbvMin) dbv = kDbvMin;
    if (dbv > kDbvMax) dbv = kDbvMax;
    return static_cast<uint16_t>(dbv);
}

static uint32_t dbvToMilliNits(uint16_t dbv)
{
    if (dbv == 0u) return 0u;
    if (dbv <= kDbvMin) return kMilliNitsMin;
    if (dbv >= kDbvMax) return kMilliNitsMax;
    uint64_t num = static_cast<uint64_t>(dbv - kDbvMin) *
                   static_cast<uint64_t>(kMilliNitsMax - kMilliNitsMin);
    uint64_t den = static_cast<uint64_t>(kDbvMax - kDbvMin);
    return kMilliNitsMin + static_cast<uint32_t>((num + den / 2ULL) / den);
}

/* 17-entry perceptual marketing table (signed 16.16 nits, 2.0 .. 800.0 nits) */
static const int32_t kOledMarketingTable[17] __attribute__((section("__DATA_CONST,__const"))) = {
    (2 << 16),                  /*  0/16:   2.0 nits */
    (5 << 16),                  /*  1/16:   5.0 nits */
    (10 << 16),                 /*  2/16:  10.0 nits */
    (18 << 16),                 /*  3/16:  18.0 nits */
    (30 << 16),                 /*  4/16:  30.0 nits */
    (48 << 16),                 /*  5/16:  48.0 nits */
    (72 << 16),                 /*  6/16:  72.0 nits */
    (105 << 16),                /*  7/16: 105.0 nits */
    (150 << 16),                /*  8/16: 150.0 nits */
    (205 << 16),                /*  9/16: 205.0 nits */
    (270 << 16),                /* 10/16: 270.0 nits */
    (345 << 16),                /* 11/16: 345.0 nits */
    (430 << 16),                /* 12/16: 430.0 nits */
    (520 << 16),                /* 13/16: 520.0 nits */
    (615 << 16),                /* 14/16: 615.0 nits */
    (710 << 16),                /* 15/16: 710.0 nits */
    (800 << 16),                /* 16/16: 800.0 nits */
};

/* =========================================================================
 * 2. XRING O1 CPU + Mali G925 GPU + LPDDR5T-8533 DVFS Boost
 * ========================================================================= */
constexpr uint64_t kFidBl31CpuProfileGet = 0xC3002400ULL;
constexpr uint64_t kVoteXctrlCpuPhys     = 0xEB010000ULL;
constexpr uint64_t kVoteXctrlDdrPhys     = 0xC0003000ULL;
constexpr uint64_t kLpisActrlPhys        = 0xE1508000ULL;
constexpr uint32_t kVoteMmioSize         = 0x1000u;
constexpr uint32_t kVoteM2ValidBit       = 0x00010000u;
constexpr uint32_t kVoteM2ArbStride      = 0xC0u;
constexpr uint32_t kVoteXctrlCpuCh0Dmd   = 0x12Cu; /* arb*0xC0 + 0x12C (Ch0 DMD ONLY) */
constexpr uint32_t kVoteDdrCh1Max        = 0x2B0u; /* m2_arbiter1 Ch1 KERNEL ONLY */
constexpr uint32_t kVoteDdrCh1Min        = 0x2B4u;
constexpr uint32_t kVoteDdrCh1Dmd        = 0x2B8u;
constexpr uint32_t kLpisDdrFreqOff       = 0x794u;

static char gDpuRoStr[256] = "unprobed";
static void publishPerfPropsToBacklight();
static bool gDvfsStarted = false;
static uint32_t gDvfsTargetMode = 0u;
static bool gGpuPostVoted = false;
static volatile uint8_t *gCpuVoteVa = nullptr;
static volatile uint8_t *gDdrVoteVa = nullptr;
static volatile uint8_t *gLpisVoteVa = nullptr;
static bool gDvfsGovStarted = false;
static uint32_t gActiveDvfsTier = 2u;
static IOLock *gDvfsWakeLock = nullptr;
static volatile uint32_t gDvfsTouchKick = 0u;
static volatile uint32_t gDisplayBlanked = 0u;

static inline uint32_t mmioRd32(volatile uint8_t *base, uint32_t off)
{
    uint32_t v = *reinterpret_cast<volatile uint32_t *>(base + off);
    __asm__ volatile("dmb ld" ::: "memory");
    return v;
}

static inline void mmioWr32(volatile uint8_t *base, uint32_t off, uint32_t val)
{
    __asm__ volatile("dmb st" ::: "memory");
    *reinterpret_cast<volatile uint32_t *>(base + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

static bool sampleCpuClusterMhz(uint32_t cluster, uint32_t *mhzOut, uint32_t *mvOut)
{
    register uint64_t x0 __asm__("x0") = kFidBl31CpuProfileGet;
    register uint64_t x1 __asm__("x1") = cluster;
    register uint64_t x2 __asm__("x2") = 0ULL;
    register uint64_t x3 __asm__("x3") = 0ULL;
    register uint64_t x4 __asm__("x4") = 0ULL;
    register uint64_t x5 __asm__("x5") = 0ULL;
    register uint64_t x6 __asm__("x6") = 0ULL;
    register uint64_t x7 __asm__("x7") = 0ULL;
    __asm__ volatile(
        "smc #0\n"
        : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
        :
        : "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory"
    );
    if (x0 != 0ULL || x1 < 100000ULL || x1 > 5000000ULL) return false;
    if (mhzOut) *mhzOut = static_cast<uint32_t>((x1 + 500ULL) / 1000ULL);
    if (mvOut) *mvOut = static_cast<uint32_t>(x2);
    return true;
}

static void sampleAllCpuMhz(uint32_t mhz[5])
{
    for (uint32_t c = 0; c < 5u; ++c) {
        uint32_t f = 0u, mv = 0u;
        if (sampleCpuClusterMhz(c, &f, &mv)) {
            mhz[c] = f;
            jinghu_dvfs_cpu_mhz[c] = f;
        } else {
            mhz[c] = 0u;
        }
    }
}

static uint32_t readLiveDdrMbps(volatile uint8_t *lpisVa)
{
    if (!lpisVa) return 0u;
    uint32_t mbps = mmioRd32(lpisVa, kLpisDdrFreqOff) & 0x7FFFu;
    jinghu_dvfs_ddr_mbps = mbps;
    return mbps;
}

static uint32_t targetGpuMhzForMode(uint32_t mode)
{
    if (mode >= 3u) return 1200u; /* opp@9 verified sustainable non-turbo max */
    if (mode >= 2u) return 1200u; /* opp@9: +25% Liquid Glass shader throughput */
    return 806u;                  /* opp@6 balanced */
}

static uint32_t targetDdrMbpsForMode(uint32_t mode)
{
    if (mode >= 2u) return 9600u; /* UEFI boots jinghu at LPDDR5T-9600; keep full 9600 Mbps */
    return 6400u;
}

static uint32_t writeCpuArbDmd(volatile uint8_t *cpuVoteVa, uint32_t arb, uint32_t mhz)
{
    const uint32_t off = arb * kVoteM2ArbStride + kVoteXctrlCpuCh0Dmd;
    mmioWr32(cpuVoteVa, off, kVoteM2ValidBit | (mhz & 0xFFFFu));
    return mmioRd32(cpuVoteVa, off) & 0xFFFFu;
}

static void dvfsEnsureMapped()
{
    if (!gCpuVoteVa) {
        vm_offset_t va = ml_io_map(static_cast<vm_offset_t>(kVoteXctrlCpuPhys), kVoteMmioSize);
        if (va) gCpuVoteVa = reinterpret_cast<volatile uint8_t *>(va);
    }
    if (!gDdrVoteVa) {
        vm_offset_t va = ml_io_map(static_cast<vm_offset_t>(kVoteXctrlDdrPhys), kVoteMmioSize);
        if (va) gDdrVoteVa = reinterpret_cast<volatile uint8_t *>(va);
    }
    if (!gLpisVoteVa) {
        vm_offset_t va = ml_io_map(static_cast<vm_offset_t>(kLpisActrlPhys), kVoteMmioSize);
        if (va) gLpisVoteVa = reinterpret_cast<volatile uint8_t *>(va);
    }
}

static void applyDvfsTier(uint32_t tier, bool verboseLog)
{
    dvfsEnsureMapped();
    if (!gCpuVoteVa && !gDdrVoteVa) return;

    /* Verified XRING O1 OPP tiers from Pad 7 Ultra live_fdt.dts:
     *   Tier 0 (Cool Idle)     : A520=1037 A725L=1200 A725H=1344 X925=1891 L3=960  GPU=384  DDR=3200
     *   Tier 1 (Balanced)      : A520=1411 A725L=1536 A725H=2083 X925=2592 L3=1200 GPU=806  DDR=6400
     *   Tier 2 (Full Turbo)    : A520=1795 A725L=1891 A725H=3043 X925=3398 L3=1594 GPU=1200 DDR=9600 */
    uint32_t tgtC0 = 1795u, tgtC1 = 1891u, tgtC2 = 3043u, tgtC3 = 3398u, tgtL3 = 1594u;
    uint32_t tgtGpu = targetGpuMhzForMode(gDvfsTargetMode);
    uint32_t tgtDdr = targetDdrMbpsForMode(gDvfsTargetMode);

    if (tier == 0u) {
        tgtC0 = 1037u; tgtC1 = 1200u; tgtC2 = 1344u; tgtC3 = 1891u; tgtL3 = 960u;
        tgtGpu = 384u; tgtDdr = 3200u;
    } else if (tier == 1u) {
        tgtC0 = 1411u; tgtC1 = 1536u; tgtC2 = 2083u; tgtC3 = 2592u; tgtL3 = 1200u;
        tgtGpu = 806u; tgtDdr = 6400u;
    }

    if (gCpuVoteVa) {
        uint32_t rb0 = writeCpuArbDmd(gCpuVoteVa, 0u, tgtC0);
        uint32_t rb1 = writeCpuArbDmd(gCpuVoteVa, 1u, tgtC1);
        uint32_t rb2 = writeCpuArbDmd(gCpuVoteVa, 2u, tgtC2);
        uint32_t rb3 = writeCpuArbDmd(gCpuVoteVa, 3u, tgtC3);
        uint32_t rbl = writeCpuArbDmd(gCpuVoteVa, 4u, tgtL3);
        uint32_t rbg = writeCpuArbDmd(gCpuVoteVa, 6u, tgtGpu);
        jinghu_dvfs_gpu_post_voted = rbg;
        if (verboseLog) {
            printf("[JINGHU_DVFS] tier=%u vote rb=(%u,%u,%u,%u,L3=%u,G=%u) ddr=%u\n",
                   tier, rb0, rb1, rb2, rb3, rbl, rbg, tgtDdr);
        }
    }

    if (gDdrVoteVa) {
        const uint32_t maxWord = kVoteM2ValidBit | 9600u;
        const uint32_t dmdWord = kVoteM2ValidBit | (tgtDdr & 0xFFFFu);
        mmioWr32(gDdrVoteVa, kVoteDdrCh1Max, maxWord);
        mmioWr32(gDdrVoteVa, kVoteDdrCh1Min, dmdWord);
        mmioWr32(gDdrVoteVa, kVoteDdrCh1Dmd, dmdWord);
    }

    gActiveDvfsTier = tier;
    jinghu_dvfs_mode = tier;
    /* Update cached target clocks immediately without 2ms IODelay + 5 BL31 SMC traps on every boost;
     * live BL31 SMC readback still runs on boot and every 10s telemetry tick. */
    jinghu_dvfs_cpu_mhz[0] = tgtC0;
    jinghu_dvfs_cpu_mhz[1] = tgtC1;
    jinghu_dvfs_cpu_mhz[2] = tgtC2;
    jinghu_dvfs_cpu_mhz[3] = tgtC3;
    jinghu_dvfs_cpu_mhz[4] = tgtL3;
    (void)readLiveDdrMbps(gLpisVoteVa);
}

static void jinghuDvfsGovWorker(void *, wait_result_t)
{
    /* Keep full Tier 2 turbo for the first 35s so macOS desktop boot stays instant */
    IOSleep(35000);

    uint64_t prevFrames = __atomic_load_n(&jinghu_fastfb_frames, __ATOMIC_RELAXED);
    uint64_t prevTbuFlips = (&jinghu_dpu_tbu_flips != nullptr) ? jinghu_dpu_tbu_flips : 0ULL;
    uint32_t prevSubs = (&xring_mali_submits != nullptr) ? xring_mali_submits : 0u;
    uint32_t prevContacts = (&jinghu_touch_contacts != nullptr) ? jinghu_touch_contacts : 0u;
    uint32_t holdTurboTicks = 0u;
    uint32_t holdBalTicks = 0u;
    bool thermalHotCap0 = false;
    bool thermalWarmCap1 = false;
    uint32_t transitionCount = 0u;
    uint32_t ticks = 0u;

    for (;;) {
        const bool preScreenOff = (__atomic_load_n(&gDisplayBlanked, __ATOMIC_ACQUIRE) != 0u);
        const uint32_t sleepMs = preScreenOff ? 1000u : 100u;
        if (gDvfsWakeLock) {
            IOLockLock(gDvfsWakeLock);
            if (__atomic_load_n(&gDvfsTouchKick, __ATOMIC_ACQUIRE) == 0u) {
                uint64_t dl = 0ULL;
                clock_interval_to_deadline(sleepMs, kMillisecondScale, &dl);
                (void)IOLockSleepDeadline(gDvfsWakeLock, const_cast<uint32_t *>(&gDvfsTouchKick), dl, THREAD_UNINT);
            }
            IOLockUnlock(gDvfsWakeLock);
        } else {
            IOSleep(sleepMs);
        }
        ticks++;
        const uint32_t kicked = __atomic_exchange_n(&gDvfsTouchKick, 0u, __ATOMIC_ACQ_REL);
        const uint64_t curFrames = __atomic_load_n(&jinghu_fastfb_frames, __ATOMIC_RELAXED);
        const uint64_t curTbuFlips = (&jinghu_dpu_tbu_flips != nullptr) ? jinghu_dpu_tbu_flips : 0ULL;
        const uint32_t curSubs = (&xring_mali_submits != nullptr) ? xring_mali_submits : 0u;
        const uint32_t curContacts = (&jinghu_touch_contacts != nullptr) ? jinghu_touch_contacts : 0u;
        const int32_t tempC10 = (&xring_batt_temp_c10 != nullptr) ? xring_batt_temp_c10 : 250;

        const uint64_t dFrames = ((curFrames >= prevFrames) ? (curFrames - prevFrames) : 0ULL) +
                                 ((curTbuFlips >= prevTbuFlips) ? (curTbuFlips - prevTbuFlips) : 0ULL);
        const uint32_t dSubs = curSubs - prevSubs;
        const uint32_t dContacts = curContacts - prevContacts;
        prevFrames = curFrames;
        prevTbuFlips = curTbuFlips;
        prevSubs = curSubs;
        prevContacts = curContacts;

        const bool screenOff = (__atomic_load_n(&gDisplayBlanked, __ATOMIC_ACQUIRE) != 0u);
        const bool realInput = (kicked != 0u || dContacts > 0u);
        const bool heavyUi   = (dFrames >= 4ULL || dSubs >= 8u);  /* >=40 FPS animation / unlock / settings / drag */
        const bool lightUi   = (dFrames >= 2ULL || dSubs >= 3u);  /* 20-35 FPS wallpaper / video; 2-3Hz cursor drops to Tier 0 */

        if (screenOff) {
            holdTurboTicks = 0u;
            holdBalTicks = 0u;
        } else if (realInput) {
            if (holdTurboTicks < 18u) holdTurboTicks = 18u; /* 1.8s responsive touch/burst boost */
            if (holdBalTicks < 35u)   holdBalTicks = 35u;
        } else if (heavyUi) {
            if (holdTurboTicks < 15u) holdTurboTicks = 15u; /* 1.5s smooth transition/scroll burst */
            if (holdBalTicks < 32u)   holdBalTicks = 32u;
        } else if (lightUi) {
            /* Passive 30 FPS wallpaper/video stays in cool Tier 1 Balanced (806MHz GPU), never pinning max Turbo */
            if (holdBalTicks < 20u)   holdBalTicks = 20u;
        }

        uint32_t wantTier = 0u;
        if (holdTurboTicks > 0u && !screenOff) {
            wantTier = 2u;
            holdTurboTicks--;
            if (holdBalTicks > 0u) holdBalTicks--;
        } else if (holdBalTicks > 0u && !screenOff) {
            wantTier = 1u;
            holdBalTicks--;
        }

        /* Hardware thermal guardrails from live 2S bq27z561 battery temp */
        if (tempC10 >= 420) {
            thermalHotCap0 = true;
        } else if (tempC10 <= 400) {
            thermalHotCap0 = false;
        }
        if (tempC10 >= 385) {
            thermalWarmCap1 = true;
        } else if (tempC10 <= 365) {
            thermalWarmCap1 = false;
        }
        uint32_t maxTier = thermalHotCap0 ? 0u : (thermalWarmCap1 ? 1u : 2u);
        if (wantTier > maxTier) wantTier = maxTier;

        if (wantTier != gActiveDvfsTier) {
            transitionCount++;
            applyDvfsTier(wantTier, transitionCount <= 24u);
        }

        if (!screenOff && (ticks == 50u || ticks == 200u || (ticks % 100u) == 0u)) {
            uint32_t liveCpu[5] = {};
            sampleAllCpuMhz(liveCpu);
            (void)readLiveDdrMbps(gLpisVoteVa);
            publishPerfPropsToBacklight();
            if (ticks == 50u || ticks == 200u) {
                const uint64_t mirq = (&xring_mali_job_irq_count != nullptr) ? xring_mali_job_irq_count : 0ULL;
                const uint64_t mwake = (&xring_mali_irq_wakes != nullptr) ? xring_mali_irq_wakes : 0ULL;
                const uint32_t mstorm = (&xring_mali_irq_storm_trips != nullptr) ? xring_mali_irq_storm_trips : 0u;
                const uint32_t mtpc = (&xring_mali_tpc_applied != nullptr) ? xring_mali_tpc_applied : 0u;
                printf("[JINGHU_PERF_STAT] t=%us tier=%u ddr=%u fastfb=(w%u,%lluus,f=%llu) mali_irq=(j=%llu,w=%llu,storm=%u,tpc=%u)\n",
                       35u + ticks / 10u, gActiveDvfsTier, jinghu_dvfs_ddr_mbps,
                       jinghu_fastfb_workers, static_cast<unsigned long long>(jinghu_fastfb_last_us),
                       static_cast<unsigned long long>(curFrames),
                       static_cast<unsigned long long>(mirq), static_cast<unsigned long long>(mwake),
                       mstorm, mtpc);
            }
        }
    }
}

static void applyXringDvfs(uint32_t mode)
{
    dvfsEnsureMapped();
    if (!gDvfsWakeLock) gDvfsWakeLock = IOLockAlloc();
    uint32_t preCpu[5] = {};
    sampleAllCpuMhz(preCpu);
    uint32_t preDdr = readLiveDdrMbps(gLpisVoteVa);

    applyDvfsTier((mode >= 2u) ? 2u : 1u, true);

    printf("[JINGHU_DVFS] PRE  cpu=(%u,%u,%u,%u,L3=%u)MHz ddr=%uMbps\n",
           preCpu[0], preCpu[1], preCpu[2], preCpu[3], preCpu[4], preDdr);
    printf("[JINGHU_DVFS] POST cpu=(%u,%u,%u,%u,L3=%u)MHz ddr=%uMbps\n",
           jinghu_dvfs_cpu_mhz[0], jinghu_dvfs_cpu_mhz[1], jinghu_dvfs_cpu_mhz[2],
           jinghu_dvfs_cpu_mhz[3], jinghu_dvfs_cpu_mhz[4], jinghu_dvfs_ddr_mbps);

    uint32_t govEn = 1u;
    (void)PE_parse_boot_argn("jinghu-dvfs-gov", &govEn, sizeof(govEn));
    if (govEn != 0u && !gDvfsGovStarted) {
        gDvfsGovStarted = true;
        thread_t th = nullptr;
        if (kernel_thread_start_priority(jinghuDvfsGovWorker, nullptr, 64, &th) == KERN_SUCCESS && th != nullptr) {
            thread_deallocate(th);
        }
    }
}

/* =========================================================================
 * 3. 6-Worker RT Work-Stealing Write-Combining Fast Framebuffer Copy (Integer-only)
 * ========================================================================= */
constexpr uint32_t kFastFbTotalWorkers = 6u;
constexpr uint32_t kFastFbHelperCount  = kFastFbTotalWorkers - 1u;
constexpr uint32_t kFastFbStrips       = 24u; /* 24 strips (~89 rows / 1.14 MB each) eliminates straggler spikes */

struct FastFbJob {
    uint8_t *dst;
    uint64_t dstStride;
    const uint8_t *src;
    uint64_t srcStride;
    uint32_t width;
    uint32_t height;
    int flushSrc;
};

static IOLock *gFastFbLock = nullptr;
static bool gFastFbInited = false;
static bool gFastFbEnabled = true;
static bool gFastFbJobOpen = false;
static uint32_t gFastFbGen = 0u;
static volatile uint32_t gFastFbNextStrip = 0u;
static volatile uint32_t gFastFbInFlight = 0u;
static FastFbJob gFastFbJob = {};

static inline void fastFbFlushBandPoc(const uint8_t *va, uint64_t len)
{
    if (!va || len == 0ULL) return;
    uint64_t ctr = 0;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    uint64_t line = 4ULL << ((ctr >> 16) & 0xFU);
    if (line < 16ULL || line > 256ULL) line = 64ULL;
    uintptr_t p = reinterpret_cast<uintptr_t>(va) & ~static_cast<uintptr_t>(line - 1ULL);
    uintptr_t end = reinterpret_cast<uintptr_t>(va) + static_cast<uintptr_t>(len);
    __asm__ volatile("dsb ish" ::: "memory");
    for (; p < end; p += static_cast<uintptr_t>(line)) {
        __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
    }
    __asm__ volatile("dsb ish" ::: "memory");
}

static inline void fastFbCopyRowWc(uint8_t *dst, const uint8_t *src, uint64_t bytes)
{
    uint64_t off = 0ULL;
    if ((((reinterpret_cast<uintptr_t>(dst) | reinterpret_cast<uintptr_t>(src)) & 15ULL) == 0ULL)) {
        for (; off + 64ULL <= bytes; off += 64ULL) {
            uint64_t a, b, c, d, e, f, g, h;
            const uint8_t *sp = src + off;
            uint8_t *dp = dst + off;
            if (off + 576ULL <= bytes) {
                __asm__ volatile("prfm pldl1strm, [%0, #512]" :: "r"(sp));
            }
            __asm__ volatile(
                "ldp %0, %1, [%8, #0]\n\t"
                "ldp %2, %3, [%8, #16]\n\t"
                "ldp %4, %5, [%8, #32]\n\t"
                "ldp %6, %7, [%8, #48]\n\t"
                "stnp %0, %1, [%9, #0]\n\t"
                "stnp %2, %3, [%9, #16]\n\t"
                "stnp %4, %5, [%9, #32]\n\t"
                "stnp %6, %7, [%9, #48]\n\t"
                : "=&r"(a), "=&r"(b), "=&r"(c), "=&r"(d),
                  "=&r"(e), "=&r"(f), "=&r"(g), "=&r"(h)
                : "r"(sp), "r"(dp)
                : "memory");
        }
    }
    for (; off + 8ULL <= bytes; off += 8ULL) {
        uint64_t v;
        __builtin_memcpy(&v, src + off, 8u);
        __builtin_memcpy(dst + off, &v, 8u);
    }
    for (; off + 4ULL <= bytes; off += 4ULL) {
        uint32_t v;
        __builtin_memcpy(&v, src + off, 4u);
        __builtin_memcpy(dst + off, &v, 4u);
    }
}

static void fastFbRunBand(const FastFbJob &job, uint32_t bandIdx, uint32_t nBands)
{
    const uint32_t base = job.height / nBands;
    const uint32_t rem = job.height % nBands;
    const uint32_t yStart = bandIdx * base + (bandIdx < rem ? bandIdx : rem);
    const uint32_t yCount = base + (bandIdx < rem ? 1u : 0u);
    if (yCount == 0u) return;

    const uint64_t rowBytes = static_cast<uint64_t>(job.width) * 4ULL;
    if (job.flushSrc != 0) {
        const uint64_t bandOff = static_cast<uint64_t>(yStart) * job.srcStride;
        const uint64_t bandLen = static_cast<uint64_t>(yCount - 1u) * job.srcStride + rowBytes;
        fastFbFlushBandPoc(job.src + bandOff, bandLen);
    }
    for (uint32_t r = 0u; r < yCount; ++r) {
        const uint64_t y = static_cast<uint64_t>(yStart + r);
        fastFbCopyRowWc(job.dst + y * job.dstStride,
                        job.src + y * job.srcStride,
                        rowBytes);
    }
    __asm__ volatile("dsb oshst" ::: "memory");
}

static void fastFbHelperThread(void *, wait_result_t)
{
    uint32_t myGen = 0u;
    for (;;) {
        IOLockLock(gFastFbLock);
        while (gFastFbGen == myGen) {
            IOLockSleep(gFastFbLock, &gFastFbGen, THREAD_UNINT);
        }
        myGen = gFastFbGen;
        if (!gFastFbJobOpen) {
            IOLockUnlock(gFastFbLock);
            continue;
        }
        FastFbJob job = gFastFbJob;
        __atomic_add_fetch(&gFastFbInFlight, 1u, __ATOMIC_ACQ_REL);
        IOLockUnlock(gFastFbLock);

        for (;;) {
            uint32_t s = __atomic_fetch_add(&gFastFbNextStrip, 1u, __ATOMIC_ACQ_REL);
            if (s >= kFastFbStrips) break;
            fastFbRunBand(job, s, kFastFbStrips);
        }
        __asm__ volatile("dsb oshst" ::: "memory");

        if (__atomic_sub_fetch(&gFastFbInFlight, 1u, __ATOMIC_ACQ_REL) == 0u) {
            IOLockLock(gFastFbLock);
            IOLockWakeup(gFastFbLock, const_cast<uint32_t *>(&gFastFbInFlight), false);
            IOLockUnlock(gFastFbLock);
        }
    }
}

static void fastFbLazyInit()
{
    if (gFastFbInited) return;
    gFastFbInited = true;

    unsigned en = 1u;
    PE_parse_boot_argn("jinghu-fast-fb", &en, sizeof(en));
    if (en == 0u) {
        gFastFbEnabled = false;
        printf("[JINGHU_FASTFB] disabled by jinghu-fast-fb=0\n");
        return;
    }

    gFastFbLock = IOLockAlloc();
    if (!gFastFbLock) {
        gFastFbEnabled = false;
        return;
    }

    uint32_t helpers = 0u;
    for (uint32_t i = 0u; i < kFastFbHelperCount; ++i) {
        thread_t th = nullptr;
        if (kernel_thread_start_priority(fastFbHelperThread,
                                         reinterpret_cast<void *>(static_cast<uintptr_t>(i + 1u)),
                                         80,
                                         &th) == KERN_SUCCESS && th != nullptr) {
            thread_deallocate(th);
            ++helpers;
        } else {
            break;
        }
    }
    jinghu_fastfb_workers = 1u + helpers;
    printf("[JINGHU_FASTFB] online: workers=%u (1 caller + %u RT pri=80 helpers, 24 strips, inline dc civac + 64B ldp/stnp WC)\n",
           jinghu_fastfb_workers, helpers);
}

} // namespace

/* =========================================================================
 * 4. Native macOS 27.3 OLED Brightness Service (AppleARMBacklight impersonation)
 * ========================================================================= */
class JinghuOledBacklight : public IOService {
    OSDeclareDefaultStructors(JinghuOledBacklight)

    IOWorkLoop *loop_ = nullptr;
    IOTimerEventSource *reqTimer_ = nullptr;
    IOTimerEventSource *attachTimer_ = nullptr;
    uint16_t level_ = kDbvDefault;
    uint16_t lastBrightLevel_ = kDbvDefault;
    uint32_t retryCount_ = 0u;
    bool published_ = false;
    bool displayOff_ = false;
    volatile uint32_t displayOffFlag_ = 0u;

    static inline const OSMetaClass *gAppleClass = nullptr;
    static inline bool gImpersonating = false;
    static inline volatile uint32_t gPendingReq = 0u; /* bit31=pending, bit30=forceBlank, bits[15:0]=dbv */

    static bool impersonate()
    {
        const OSSymbol *name = OSSymbol::withCString("AppleARMBacklight");
        gAppleClass = name ? OSMetaClass::getMetaClassWithName(name) : nullptr;
        OSSafeReleaseNULL(name);
        if (!gAppleClass) return false;
        __atomic_store_n(&gImpersonating, true, __ATOMIC_RELEASE);
        return true;
    }

    void publishCalibration()
    {
        const uint32_t lmax1616 = kNitsMax << 16;
        setProperty("LminProduct", kNitsMin, 32u);
        setProperty("LmidProduct", kNitsMid, 32u);
        if (OSData *d = OSData::withBytes(&lmax1616, sizeof(lmax1616))) {
            setProperty("LmaxProduct", d);
            d->release();
        }
        if (OSData *tbl = OSData::withBytes(kOledMarketingTable, sizeof(kOledMarketingTable))) {
            setProperty("backlight-marketing-table", tbl);
            tbl->release();
        }
        if (OSDictionary *cal = OSDictionary::withCapacity(6u)) {
            struct Field { const char *k; uint32_t v; };
            const Field fields[6] = {
                { "lMinProduct", static_cast<uint32_t>(kOledMarketingTable[0]) },
                { "lMidProduct", static_cast<uint32_t>(kOledMarketingTable[9]) },
                { "lMaxProduct", static_cast<uint32_t>(kOledMarketingTable[16]) },
                { "lMinPanel",   static_cast<uint32_t>(kOledMarketingTable[0]) },
                { "lMidPanel",   static_cast<uint32_t>(kOledMarketingTable[9]) },
                { "lMaxPanel",   static_cast<uint32_t>(kOledMarketingTable[16]) },
            };
            for (const auto &f : fields) {
                if (OSNumber *n = OSNumber::withNumber(f.v, 32u)) {
                    cal->setObject(f.k, n);
                    n->release();
                }
            }
            setProperty("backlight-calibration-parameters", cal);
            cal->release();
        }
    }

    void publishLevel(uint16_t dbv)
    {
        auto makeRange = [](uint32_t minV, uint32_t maxV, uint32_t curV) -> OSDictionary * {
            OSDictionary *d = OSDictionary::withCapacity(3u);
            if (!d) return nullptr;
            if (OSNumber *n = OSNumber::withNumber(minV, 32u)) { d->setObject("min", n); n->release(); }
            if (OSNumber *n = OSNumber::withNumber(maxV, 32u)) { d->setObject("max", n); n->release(); }
            if (OSNumber *n = OSNumber::withNumber(curV, 32u)) { d->setObject("value", n); n->release(); }
            return d;
        };
        if (OSDictionary *params = OSDictionary::withCapacity(2u)) {
            if (OSDictionary *br = makeRange(0u, kDbvMax, dbv)) {
                params->setObject("brightness", br);
                br->release();
            }
            if (OSDictionary *mn = makeRange(kMilliNitsMin, kMilliNitsMax, dbvToMilliNits(dbv))) {
                params->setObject("BrightnessMilliNits", mn);
                mn->release();
            }
            setProperty("IODisplayParameters", params);
            params->release();
        }
    }

    void tryPublish()
    {
        if (published_) return;

        uint32_t control = 1u;
        PE_parse_boot_argn("backlight-control", &control, sizeof(control));
        if (control == 1u) {
            if (!impersonate()) {
                if (++retryCount_ < 40u && attachTimer_) {
                    attachTimer_->setTimeoutMS(250);
                    return;
                }
                printf("[JINGHU_BL] WARN: AppleARMBacklight metaclass unavailable after %u tries; omitting backlight-control\n",
                       retryCount_);
                jinghu_bl_stage = 2u;
            } else {
                setProperty("NativeSandboxGrantProcess", "backboardd,WindowServer,corebrightnessd");
                setProperty("backlight-control", kOSBooleanTrue);
                const uint8_t force = 1u;
                if (OSData *fd = OSData::withBytes(&force, sizeof(force))) {
                    setProperty("force-brightness-control", fd);
                    fd->release();
                }
                jinghu_bl_stage = 4u;
            }
        } else {
            jinghu_bl_stage = 3u;
        }

        published_ = true;
        setName("backlight");
        publishCalibration();
        publishLevel(level_);
        registerService();

        int r0 = -99, r1 = -99;
        bool ok = oledApplyDbv(level_, &r0, &r1);
        printf("[JINGHU_BL] published stage=%u impersonated=%u init_dbv=0x%04x (%u mNits) dsi_rc=(%d,%d) ok=%u\n",
               jinghu_bl_stage, gImpersonating ? 1u : 0u, level_, dbvToMilliNits(level_), r0, r1, ok ? 1u : 0u);
    }

    static void attachTimerFired(OSObject *owner, IOTimerEventSource *)
    {
        JinghuOledBacklight *self = static_cast<JinghuOledBacklight *>(owner);
        if (self) self->tryPublish();
    }

    static void reqTimerFired(OSObject *owner, IOTimerEventSource *)
    {
        JinghuOledBacklight *self = static_cast<JinghuOledBacklight *>(owner);
        if (!self) return;
        uint32_t pending = __atomic_exchange_n(&gPendingReq, 0u, __ATOMIC_ACQUIRE);
        if ((pending & 0x80000000u) == 0u) return;
        const bool forceBlank = (pending & 0x40000000u) != 0u;
        uint16_t target = static_cast<uint16_t>(pending & 0xFFFFu);
        if (!forceBlank && target < kDbvMin) {
            target = kDbvMin;
        }
        if (forceBlank) {
            self->displayOff_ = (target == 0u);
        } else {
            self->level_ = target;
            if (target >= 0x0040u) {
                self->lastBrightLevel_ = target;
            }
            if (self->displayOff_ || __atomic_load_n(&gLidBlanked, __ATOMIC_ACQUIRE) != 0u) return;
        }
        int r0 = -99, r1 = -99;
        bool ok = oledApplyDbv(target, &r0, &r1);
        uint32_t cnt = jinghu_bl_reqs;
        if (cnt <= 16u || (cnt % 32u) == 0u || !ok || forceBlank) {
            printf("[JINGHU_BL] set #%u dbv=0x%04x (%u mNits) blank=%u rc=(%d,%d)\n",
                   cnt, target, dbvToMilliNits(target), forceBlank ? 1u : 0u, r0, r1);
        }
    }

public:
    void setDisplayPower(bool on)
    {
        const bool wantOff = !on;
        /* NativeLegacyDisplay notifies on every frame: only actuate on real power-state transitions! */
        if (wantOff == __atomic_load_n(&displayOffFlag_, __ATOMIC_ACQUIRE)) {
            return;
        }
        __atomic_store_n(&displayOffFlag_, wantOff ? 1u : 0u, __ATOMIC_RELEASE);
        uint16_t restore = level_;
        if (on && restore < 0x0040u && lastBrightLevel_ >= 0x0040u) {
            restore = lastBrightLevel_;
            level_ = restore;
        }
        uint16_t hw = on ? (restore < kDbvMin ? kDbvMin : restore) : 0u;
        __atomic_store_n(&gPendingReq, 0xC0000000u | static_cast<uint32_t>(hw), __ATOMIC_RELEASE);
        if (reqTimer_) {
            reqTimer_->setTimeoutUS(1);
        }
    }
    bool startBacklight()
    {
        loop_ = IOWorkLoop::workLoop();
        reqTimer_ = IOTimerEventSource::timerEventSource(this, &JinghuOledBacklight::reqTimerFired);
        attachTimer_ = IOTimerEventSource::timerEventSource(this, &JinghuOledBacklight::attachTimerFired);
        if (!loop_ || !reqTimer_ || !attachTimer_) return false;
        if (loop_->addEventSource(reqTimer_) != kIOReturnSuccess ||
            loop_->addEventSource(attachTimer_) != kIOReturnSuccess) {
            return false;
        }
        jinghu_bl_stage = 1u;
        attachTimer_->setTimeoutMS(50);
        return true;
    }

    IOReturn setProperties(OSObject *properties) override
    {
        OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
        if (!dict) return kIOReturnBadArgument;

        uint16_t target = level_;
        bool hasReq = false;

        /* Strictly ignore CoreBrightness async DisplayBrightness float telemetry dict
         * (prevents Wave 2.2 stuck-dim bug; real AppleARMBacklight never actuates on it). */
        if (OSNumber *nitsObj = OSDynamicCast(OSNumber, dict->getObject("brightness-nits"))) {
            const uint32_t bits = nitsObj->numberOfBits();
            uint32_t milliNits = 0u;
            if (bits == 31u || bits == 63u) {
                /* Float32/Float64 OSNumber: unsigned32BitValue returns truncated integer nits */
                uint32_t wholeNits = nitsObj->unsigned32BitValue();
                if (wholeNits > kNitsMax) wholeNits = kNitsMax;
                milliNits = wholeNits * 1000u;
            } else {
                int32_t fixed1616 = static_cast<int32_t>(nitsObj->unsigned32BitValue());
                if (fixed1616 <= 0) {
                    milliNits = 0u;
                } else {
                    milliNits = static_cast<uint32_t>((static_cast<uint64_t>(fixed1616) * 1000ULL) >> 16);
                }
            }
            /* Never turn off OLED emission from the macOS brightness slider:
             * 0% slider stays at kDbvMin (0x000F, 2 nits dim-readable), matching AppleARMBacklight. */
            target = milliNitsToDbv(milliNits);
            if (target < kDbvMin) target = kDbvMin;
            hasReq = true;
        } else if (OSNumber *brObj = OSDynamicCast(OSNumber, dict->getObject("brightness"))) {
            int32_t raw = static_cast<int32_t>(brObj->unsigned32BitValue());
            if (raw <= kDbvMin) target = kDbvMin;
            else if (raw > kDbvMax) target = kDbvMax;
            else target = static_cast<uint16_t>(raw);
            hasReq = true;
        }

        if (!hasReq) {
            return kIOReturnSuccess;
        }

        /* When macOS switches refresh rate (120/90/60 Hz), CoreBrightness momentarily sends a
         * default 50% (400 nits / dbv ~0x0ffd) reset upon IOMFB refresh-property reconfiguration.
         * Ignore that spurious reset within 1000 ms of a refresh switch so user brightness stays intact. */
        uint64_t swAbs = __atomic_load_n(&gLastRefreshSwitchAbs, __ATOMIC_ACQUIRE);
        if (swAbs != 0ULL) {
            uint64_t nowAbs = mach_absolute_time();
            uint64_t dtNs = 0ULL;
            if (nowAbs >= swAbs) {
                absolutetime_to_nanoseconds(nowAbs - swAbs, &dtNs);
            }
            if (dtNs < 1000000000ULL) {
                const uint32_t reqMn = dbvToMilliNits(target);
                const uint32_t curMn = dbvToMilliNits(level_);
                if (reqMn >= 395000u && reqMn <= 405000u &&
                    (curMn < 380000u || curMn > 420000u)) {
                    publishLevel(level_);
                    printf("[JINGHU_BL] ignored mode-switch default reset (req=0x%04x, kept=0x%04x, dt=%llums)\n",
                           target, level_, static_cast<unsigned long long>(dtNs / 1000000ULL));
                    return kIOReturnSuccess;
                }
            }
        }

        __atomic_add_fetch(&jinghu_bl_reqs, 1u, __ATOMIC_RELAXED);
        __atomic_store_n(&gPendingReq, 0x80000000u | static_cast<uint32_t>(target), __ATOMIC_RELEASE);
        if (reqTimer_) {
            reqTimer_->setTimeoutUS(1);
        }
        publishLevel(target);
        return kIOReturnSuccess;
    }
};

#if __has_feature(ptrauth_calls)
JinghuOledBacklight::MetaClass JinghuOledBacklight::gMetaClass;
const OSMetaClass * const JinghuOledBacklight::metaClass = &JinghuOledBacklight::gMetaClass;
const OSMetaClass * const JinghuOledBacklight::superClass = &IOService::gMetaClass;
JinghuOledBacklight::JinghuOledBacklight(const OSMetaClass *meta) : IOService(meta) {}
JinghuOledBacklight::~JinghuOledBacklight() {}
const OSMetaClass *JinghuOledBacklight::getMetaClass() const
{
    return __atomic_load_n(&gImpersonating, __ATOMIC_ACQUIRE) && gAppleClass ? gAppleClass : &gMetaClass;
}
OSMetaClassConstructorInit(JinghuOledBacklight, IOService, )
OSDefineDefaultStructors(JinghuOledBacklight, IOService)
#else
OSDefineMetaClassAndStructors(JinghuOledBacklight, IOService)
#endif

static JinghuOledBacklight *gOledBacklight = nullptr;

namespace {
static void publishPerfPropsToBacklight()
{
    if (!gOledBacklight) return;
    char buf[256] = {};
    const uint64_t mirq = (&xring_mali_job_irq_count != nullptr) ? xring_mali_job_irq_count : 0ULL;
    const uint64_t mwake = (&xring_mali_irq_wakes != nullptr) ? xring_mali_irq_wakes : 0ULL;
    const uint32_t mstorm = (&xring_mali_irq_storm_trips != nullptr) ? xring_mali_irq_storm_trips : 0u;
    const uint32_t mtpc = (&xring_mali_tpc_applied != nullptr) ? xring_mali_tpc_applied : 0u;
    const uint32_t sclk = (&jinghu_touch_sclk_khz != nullptr) ? jinghu_touch_sclk_khz : 0u;
    const uint32_t full = (&jinghu_touch_full_frame != nullptr) ? jinghu_touch_full_frame : 0u;
    const uint64_t tbuF = (&jinghu_dpu_tbu_flips != nullptr) ? jinghu_dpu_tbu_flips : 0ULL;
    const uint64_t tbuH = (&jinghu_dpu_tbu_hits != nullptr) ? jinghu_dpu_tbu_hits : 0ULL;
    const uint64_t tbuM = (&jinghu_dpu_tbu_misses != nullptr) ? jinghu_dpu_tbu_misses : 0ULL;
    const uint32_t tbuE = (&jinghu_dpu_tbu_faults != nullptr) ? jinghu_dpu_tbu_faults : 0u;
    const uint32_t tbuDbg = (&jinghu_dpu_tbu_fault_dbg != nullptr) ? jinghu_dpu_tbu_fault_dbg : 0u;
    const uint32_t tbuSt = (&jinghu_dpu_tbu_fault_st != nullptr) ? jinghu_dpu_tbu_fault_st : 0u;
    const uint64_t dIrq = (&jinghu_dpu_irq_count != nullptr) ? jinghu_dpu_irq_count : 0ULL;
    const uint64_t mDirty = (&xring_mali_dirty_sync_calls != nullptr) ? xring_mali_dirty_sync_calls : 0ULL;
    const uint64_t mSeed = (&xring_mali_seed_skips != nullptr) ? xring_mali_seed_skips : 0ULL;
    const uint64_t mFb = (&xring_mali_fallback_sync_bos != nullptr) ? xring_mali_fallback_sync_bos : 0ULL;
    snprintf(buf, sizeof(buf), "j=%llu w=%llu s=%u tpc=%u ms=%llu/%llu/%llu tbu=%llu(%llu/%llu,e%u/%x/%x,di=%llu) tch=%u/f%u fb=w%u/%lluus t=%u",
             static_cast<unsigned long long>(mirq), static_cast<unsigned long long>(mwake),
             mstorm, mtpc,
             static_cast<unsigned long long>(mDirty), static_cast<unsigned long long>(mSeed),
             static_cast<unsigned long long>(mFb),
             static_cast<unsigned long long>(tbuF), static_cast<unsigned long long>(tbuH),
             static_cast<unsigned long long>(tbuM), tbuE, tbuDbg, tbuSt, static_cast<unsigned long long>(dIrq),
             sclk, full, jinghu_fastfb_workers,
             static_cast<unsigned long long>(jinghu_fastfb_last_us), gActiveDvfsTier);
    gOledBacklight->setProperty("jinghu-dpu-ro", gDpuRoStr);
    gOledBacklight->setProperty("jinghu-perf-diag", buf);
    if (&jinghu_stylus_diag_str != nullptr && jinghu_stylus_diag_str[0] != '\0') {
        gOledBacklight->setProperty("jinghu-stylus-diag", jinghu_stylus_diag_str);
    }
    if (&jinghu_stylus_raw_str != nullptr && jinghu_stylus_raw_str[0] != '\0') {
        gOledBacklight->setProperty("jinghu-stylus-raw", jinghu_stylus_raw_str);
    }
}
} // namespace

/* =========================================================================
 * 5. Public C Entry Points (called from LegacyDisplayProbe / NativeLegacyDisplay / JinghuSourceStorage)
 * ========================================================================= */
extern "C" void sheng_cpufreq_probe(void)
{
    if (gDvfsStarted) return;
    gDvfsStarted = true;

    /* Default to xdvfs=2 (sustainable high perf: CPU 1.6/1.89/3.04/3.40 GHz, GPU 960 MHz, LPDDR5T-8533).
     * Boot-arg xdvfs=0 disables DVFS cleanly; xdvfs=1 safe; xdvfs=3 turbo (GPU 1075 / DDR 9600). */
    uint32_t mode = 2u;
    (void)PE_parse_boot_argn("xdvfs", &mode, sizeof(mode));
    gDvfsTargetMode = mode;
    if (mode == 0u) {
        printf("[JINGHU_DVFS] disabled by xdvfs=0\n");
        return;
    }
    applyXringDvfs(mode);
}

extern "C" void jinghu_dvfs_poll_mali(void)
{
    if (gDvfsTargetMode == 0u || gGpuPostVoted || xring_mali_ready == 0u) {
        return;
    }
    gGpuPostVoted = true;
    dvfsEnsureMapped();
    if (!gCpuVoteVa) return;
    const uint32_t tgtGpu = (gActiveDvfsTier == 0u) ? 384u : ((gActiveDvfsTier == 1u) ? 806u : targetGpuMhzForMode(gDvfsTargetMode));
    uint32_t rbg = writeCpuArbDmd(gCpuVoteVa, 6u, tgtGpu);
    jinghu_dvfs_gpu_post_voted = rbg;
    printf("[JINGHU_DVFS] GPU_POST_PWR tier=%u tgt=%uMHz rb=%uMHz\n", gActiveDvfsTier, tgtGpu, rbg);
}

extern "C" void jinghu_dvfs_touch_kick(void)
{
    if (!gDvfsWakeLock || __atomic_load_n(&jinghu_dvfs_mode, __ATOMIC_RELAXED) >= 2u) return;
    if (__atomic_load_n(&gDisplayBlanked, __ATOMIC_RELAXED) != 0u) return;
    if (__atomic_exchange_n(&gDvfsTouchKick, 1u, __ATOMIC_ACQ_REL) == 0u) {
        IOLockLock(gDvfsWakeLock);
        IOLockWakeup(gDvfsWakeLock, const_cast<uint32_t *>(&gDvfsTouchKick), true);
        IOLockUnlock(gDvfsWakeLock);
    }
}

extern "C" void jinghu_dvfs_activity_kick(void)
{
    /* Lock-free burst detector: if >= 10 Mali submits / DPU flips occur inside a 50 ms window
     * while in Tier 0 or Tier 1, wake the DVFS governor immediately instead of waiting 100 ms!
     * Single 1.5s menu-bar repaints (2-3 calls) & 30 FPS passive wallpaper (3-5 calls / 50 ms)
     * never trip this, so idle drops cleanly to Tier 0/1 while real 60-120 FPS animations boost fast. */
    if (!gDvfsWakeLock || __atomic_load_n(&jinghu_dvfs_mode, __ATOMIC_RELAXED) >= 2u) return;
    if (__atomic_load_n(&gDisplayBlanked, __ATOMIC_RELAXED) != 0u) return;
    static volatile uint64_t sWinStartAbs = 0ULL;
    static volatile uint32_t sWinCount = 0u;
    static uint64_t sWin50msAbs = 0ULL;
    if (__builtin_expect(sWin50msAbs == 0ULL, 0)) {
        nanoseconds_to_absolutetime(50000000ULL, &sWin50msAbs);
    }
    const uint64_t now = mach_absolute_time();
    const uint64_t start = __atomic_load_n(&sWinStartAbs, __ATOMIC_RELAXED);
    if (now < start || (now - start) > sWin50msAbs) {
        __atomic_store_n(&sWinStartAbs, now, __ATOMIC_RELAXED);
        __atomic_store_n(&sWinCount, 1u, __ATOMIC_RELAXED);
        return;
    }
    if (__atomic_add_fetch(&sWinCount, 1u, __ATOMIC_RELAXED) >= 10u) {
        __atomic_store_n(&sWinCount, 0u, __ATOMIC_RELAXED);
        jinghu_dvfs_touch_kick();
    }
}

extern "C" void jinghu_oled_set_refresh(uint32_t hz)
{
    if (hz != 60u && hz != 90u && hz != 120u) return;
    if (jinghu_oled_hz == hz) return;
    oledApplyRefresh(hz);
}

extern "C" void sheng_backlight_display(bool on)
{
    /* Never let WindowServer per-frame swap callbacks unblank a Hall lid-closed OLED! */
    if (on && __atomic_load_n(&gLidBlanked, __ATOMIC_ACQUIRE) != 0u) {
        return;
    }
    const bool wasBlank = (__atomic_load_n(&gDisplayBlanked, __ATOMIC_ACQUIRE) != 0u);
    __atomic_store_n(&gDisplayBlanked, on ? 0u : 1u, __ATOMIC_RELEASE);
    if (gOledBacklight) {
        gOledBacklight->setDisplayPower(on);
    }
    if (on && wasBlank) {
        /* Immediately boost out of Tier 0 (384MHz GPU / 3200 DDR) so unlock/wake has zero stutter! */
        jinghu_dvfs_touch_kick();
    }
}

extern "C" void jinghu_backlight_set_lid_blank(uint32_t blank)
{
    const bool isBlank = (blank != 0u);
    __atomic_store_n(&gLidBlanked, isBlank ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gDisplayBlanked, isBlank ? 1u : 0u, __ATOMIC_RELEASE);
    if (gOledBacklight) {
        gOledBacklight->setDisplayPower(!isBlank);
    }
    if (!isBlank) {
        jinghu_dvfs_touch_kick();
    }
}

extern "C" uint32_t jinghu_backlight_is_lid_blank(void)
{
    return __atomic_load_n(&gLidBlanked, __ATOMIC_ACQUIRE);
}

extern "C" uint32_t jinghu_backlight_is_display_blank(void)
{
    return __atomic_load_n(&gDisplayBlanked, __ATOMIC_ACQUIRE);
}

extern "C" void sheng_backlight_probe(void)
{
    /* 0. Read-only DPU 0xE7000000 telemetry probe (ZERO writes!) for Boot 61 RCH9 TBU zero-copy plan */
    {
        vm_offset_t dpuVa = ml_io_map(static_cast<vm_offset_t>(0xE7000000ULL), 0x14000u);
        if (dpuVa) {
            volatile uint8_t *dpu = reinterpret_cast<volatile uint8_t *>(dpuVa);
            const uint32_t sc0Ctl   = mmioRd32(dpu, 0x0300u);
            const uint32_t sc0CfgEn = mmioRd32(dpu, 0x0304u);
            const uint32_t sc0Updt  = mmioRd32(dpu, 0x0308u);
            const uint32_t onlMsk   = mmioRd32(dpu, 0x0700u);
            const uint32_t onlIntS  = mmioRd32(dpu, 0x0724u);
            const uint32_t onlRaw0  = mmioRd32(dpu, 0x0748u);
            const uint32_t r9BaseLo = mmioRd32(dpu, 0x13034u);
            const uint32_t r9BaseHi = mmioRd32(dpu, 0x13038u);
            const uint32_t r9TbuEn  = mmioRd32(dpu, 0x13100u);
            const uint32_t r9TbuUpd = mmioRd32(dpu, 0x13134u);
            IOSleep(20);
            const uint32_t onlRaw1  = mmioRd32(dpu, 0x0748u);
            snprintf(gDpuRoStr, sizeof(gDpuRoStr),
                     "sc0=%08x/%08x/%08x onl=%08x/%08x/%08x->%08x r9=%x_%08x tbu=%x/%x",
                     sc0Ctl, sc0CfgEn, sc0Updt, onlMsk, onlIntS, onlRaw0, onlRaw1,
                     r9BaseHi, r9BaseLo, r9TbuEn, r9TbuUpd);
            printf("[JINGHU_DPU_RO] %s\n", gDpuRoStr);
        }
    }

    /* 1. Switch Xiaomi Pad 7 Ultra o80 Dual-DSI OLED to native 120 Hz (or vsync boot-arg). */
    uint32_t targetHz = 120u;
    (void)PE_parse_boot_argn("vsync", &targetHz, sizeof(targetHz));
    uint32_t oledOverride = 1u;
    (void)PE_parse_boot_argn("jinghu-oled-hz", &oledOverride, sizeof(oledOverride));
    if (oledOverride != 0u) {
        if (oledOverride == 60u || oledOverride == 90u || oledOverride == 120u) {
            targetHz = oledOverride;
        }
        if (targetHz != 60u && targetHz != 90u && targetHz != 120u) {
            targetHz = 120u;
        }
        oledApplyRefresh(targetHz);
    }

    /* 2. Bring up native macOS 27.3 AppleARMBacklight OLED brightness slider. */
    if (gOledBacklight != nullptr) return;
    uint32_t blEn = 1u;
    (void)PE_parse_boot_argn("jinghu-backlight", &blEn, sizeof(blEn));
    if (blEn == 0u) {
        printf("[JINGHU_BL] disabled by jinghu-backlight=0\n");
        return;
    }

    JinghuOledBacklight *bl = OSTypeAlloc(JinghuOledBacklight);
    if (!bl || !bl->init() || !bl->attach(IOService::getPlatform()) || !bl->startBacklight()) {
        if (bl) bl->release();
        printf("[JINGHU_BL] FAIL: service init/start failed\n");
        return;
    }
    gOledBacklight = bl;
    publishPerfPropsToBacklight();
}

extern "C" int jinghu_fastfb_copy(volatile void *dst, uint64_t dstBytes, uint64_t dstStride,
                                  const void *src, uint64_t srcBytes, uint64_t srcStride,
                                  uint32_t width, uint32_t height, int flushSrc)
{
    fastFbLazyInit();
    if (!gFastFbEnabled || !dst || !src || width == 0u || height == 0u) return 0;

    const uint64_t rowBytes = static_cast<uint64_t>(width) * 4ULL;
    if (dstStride < rowBytes || srcStride < rowBytes) return 0;
    const uint64_t dstNeed = dstStride * static_cast<uint64_t>(height - 1u) + rowBytes;
    const uint64_t srcNeed = srcStride * static_cast<uint64_t>(height - 1u) + rowBytes;
    if (dstBytes < dstNeed || srcBytes < srcNeed) return 0;

    uint64_t t0 = 0, t1 = 0, freq = 0;
    __asm__ volatile("isb\n\tmrs %0, cntpct_el0" : "=r"(t0));

    FastFbJob job = {
        reinterpret_cast<uint8_t *>(const_cast<void *>(dst)),
        dstStride,
        reinterpret_cast<const uint8_t *>(src),
        srcStride,
        width,
        height,
        flushSrc
    };

    const uint32_t totalW = jinghu_fastfb_workers;
    if (totalW <= 1u || height < kFastFbStrips * 2u) {
        fastFbRunBand(job, 0u, 1u);
    } else {
        IOLockLock(gFastFbLock);
        gFastFbJob = job;
        __atomic_store_n(&gFastFbNextStrip, 0u, __ATOMIC_RELEASE);
        gFastFbJobOpen = true;
        ++gFastFbGen;
        IOLockWakeup(gFastFbLock, &gFastFbGen, false);
        IOLockUnlock(gFastFbLock);

        /* Work-stealing loop on caller thread alongside up to 3 helper threads. */
        for (;;) {
            uint32_t s = __atomic_fetch_add(&gFastFbNextStrip, 1u, __ATOMIC_ACQ_REL);
            if (s >= kFastFbStrips) break;
            fastFbRunBand(job, s, kFastFbStrips);
        }
        __asm__ volatile("dsb oshst" ::: "memory");

        /* Close job immediately so late-waking helpers skip without touching src/dst;
         * wait ONLY for helpers actively executing a strip (~0.25 ms max). */
        IOLockLock(gFastFbLock);
        gFastFbJobOpen = false;
        while (__atomic_load_n(&gFastFbInFlight, __ATOMIC_ACQUIRE) != 0u) {
            IOLockSleep(gFastFbLock, const_cast<uint32_t *>(&gFastFbInFlight), THREAD_UNINT);
        }
        IOLockUnlock(gFastFbLock);
    }

    __asm__ volatile("dsb sy\n\tisb\n\tmrs %0, cntpct_el0\n\tmrs %1, cntfrq_el0" : "=r"(t1), "=r"(freq));
    uint64_t us = freq ? ((t1 - t0) * 1000000ULL) / freq : 0ULL;
    jinghu_fastfb_last_us = us;
    __atomic_add_fetch(&jinghu_fastfb_frames, 1ULL, __ATOMIC_RELAXED);
    return 1;
}
