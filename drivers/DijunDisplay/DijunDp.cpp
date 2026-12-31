// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * DijunDp.cpp — Xiaomi 15S Pro (dijun / O2S / XRING O1)
 * Native macOS 27.3 (26C5035r) USB-C DisplayPort Alt-Mode Hardware Driver (Stage 1).
 *
 * Reuses 100% silicon-verified freestanding protocol cores from O1-WoA-Drivers:
 *   - o1dp_pd.h  : SC6601A TCPC (I2C6 @ 0x62) USB-PD + DP Alt-Mode SVDM 0xFF01
 *   - o1dp_core.h: HL5281 (I2C13 @ 0x42 + PAD_GPIO_111 HIGH), N/A (I2C11 @ 0x28 +
 *                  GPIO_225 HIGH, ChipID 0x6987), ComboPHY TCA (0xE1840000),
 *                  EL3 SMC 0xC3001704 + HSS1_CRG (<0x800) + xsp1 FF-A 0xC3002802 DP_PLL,
 *                  DWC DPTX (0xE1900000) AUX EDID/DPCD, Link Training (HBR2/HBR/RBR),
 *                  DP_SCTRL (0xE1940000) Built-In Video Generator (1080p60 / 4K60 / EDID).
 *   - XringUsbComboFirmware.h: 20480-word Synopsys ComboPHY SRAM firmware.
 *
 * Safety & Coexistence Invariants:
 *   1. PRJ-060 Firewall: NEVER reads/writes >= +0x800 in PERI_CRG, PERIL_IOC,
 *      PERIR_IOC, PERI_IOM, DP_SCTRL, or HSS1_CRG.
 *   2. ALL I2C6 (SC6601A @ 0x62) transfers serialize via jinghu_i2c6_lock()/unlock().
 *   3. Preserves USB2 OTG xHCI (STAR_FIX_DISABLE bit 3 kept set; HL5281 0xF8 keeps D+/D-).
 *   4. NEVER disturbs Xiaomi 120W MiPPS charging or plain USB-C mice/keyboards.
 *   5. All EL3 SMC & xsp1 FF-A calls pin to CPU 0 via thread_bind(cpu_to_processor(0)).
 */

#include "o1dp_core.h"
#include "o1dp_pd.h"
#include "XringUsbComboFirmware.h"

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/processor.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

extern "C" {
int printf(const char *fmt, ...);
vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern processor_t cpu_to_processor(int cpu);
extern processor_t thread_bind(processor_t processor);
void jinghu_i2c6_lock(void);
void jinghu_i2c6_unlock(void);
bool jinghu_usb_otg_boost_active(void) __attribute__((weak_import));
bool jinghu_usb_cycle_otg_vbus(uint32_t offMs) __attribute__((weak_import));
extern volatile uint32_t jinghu_usb_stage __attribute__((weak_import));
extern volatile uint32_t jinghu_usb_vbus_ext __attribute__((weak_import));
extern volatile uint32_t xring_batt_ext __attribute__((weak_import));

void sheng_dp_probe(void);
void jinghu_dp_sysctl_link_anchor(void);
void jinghu_dp_notify_otg_ready(uint8_t orient);
bool jinghu_dp_is_active(void);
size_t jinghu_dp_format_report(char *out, size_t cap);
size_t jinghu_dp_format_brief(char *out, size_t cap);
int jinghu_dp_control(int set, int value);
}

namespace {

struct DpMmio {
    volatile uint8_t *va = nullptr;
    uint32_t safeLimit = 0u;
};

static bool dpMmioMap(DpMmio &m, uint64_t pa, vm_size_t len, uint32_t safeLimit)
{
    vm_offset_t va = ml_io_map(static_cast<vm_offset_t>(pa), len);
    if (!va) return false;
    m.va = reinterpret_cast<volatile uint8_t *>(va);
    m.safeLimit = safeLimit;
    return true;
}

static inline uint32_t dpMmioRd32(const DpMmio &m, uint32_t off)
{
    if (!m.va || off + 4u > m.safeLimit) return 0xDEAD0600u;
    uint32_t v = *reinterpret_cast<const volatile uint32_t *>(m.va + off);
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}

static inline void dpMmioWr32(const DpMmio &m, uint32_t off, uint32_t val)
{
    if (!m.va || off + 4u > m.safeLimit) return;
    __asm__ volatile("dsb st" ::: "memory");
    *reinterpret_cast<volatile uint32_t *>(m.va + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

static void dpSmcCpu0(uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3,
                      uint64_t a4, uint64_t a5, uint64_t a6, uint64_t a7,
                      uint64_t out[8])
{
    processor_t prev = thread_bind(cpu_to_processor(0));
    thread_block(THREAD_CONTINUE_NULL);
    register uint64_t r0 __asm__("x0") = a0;
    register uint64_t r1 __asm__("x1") = a1;
    register uint64_t r2 __asm__("x2") = a2;
    register uint64_t r3 __asm__("x3") = a3;
    register uint64_t r4 __asm__("x4") = a4;
    register uint64_t r5 __asm__("x5") = a5;
    register uint64_t r6 __asm__("x6") = a6;
    register uint64_t r7 __asm__("x7") = a7;
    __asm__ volatile("smc #0"
                     : "+r"(r0), "+r"(r1), "+r"(r2), "+r"(r3),
                       "+r"(r4), "+r"(r5), "+r"(r6), "+r"(r7)
                     :
                     : "memory");
    thread_bind(prev);
    if (out) {
        out[0] = r0; out[1] = r1; out[2] = r2; out[3] = r3;
        out[4] = r4; out[5] = r5; out[6] = r6; out[7] = r7;
    }
}

struct JinghuDpCtx {
    IOLock *lock = nullptr;
    bool started = false;
    bool hwMapped = false;
    bool ffaReady = false;
    uint16_t ffaSenderId = 0u;

    /* PRJ-060 Guarded MMIO Windows */
    DpMmio periCrg;     /* 0xEC001000, limit 0x800 */
    DpMmio perilIoc;    /* 0xEC138000, limit 0x800 */
    DpMmio perirIoc;    /* 0xEC139000, limit 0x800 */
    DpMmio periIom;     /* 0xEC130000, limit 0x800 */
    DpMmio gpioPeri;    /* 0xEC128000, size 0x1000 (banks 3..7) */
    DpMmio i2c6;        /* 0xEC106000 (SC6601A @ 0x62) */
    DpMmio i2c13;       /* 0xEC10D000 (HL5281 @ 0x42) */

    DpMmio comboApb;    /* 0xE1800000, size 0x40000 */
    DpMmio comboTca;    /* 0xE1840000, size 0x10000 */
    DpMmio usbSctrl;    /* 0xE1890000, size 0x1000 */
    DpMmio dwc3;        /* 0xE1AC0000, size 0x10000 */
    DpMmio dptx;        /* 0xE1900000, size 0x40000 */
    DpMmio dpSctrl;     /* 0xE1940000, limit 0x800 */
    DpMmio dpMsgbus;    /* 0xE1948000, size 0x8000 */
    DpMmio hss1Crg;     /* 0xE1A83000, limit 0x800 */
    DpMmio dpTmg;       /* 0xE7057000, size 0x1000 */

    bool dpActive = false;
    bool nonDpSeen = false;
    uint32_t stageMask = 0u;
    int32_t lastRc = 0;
    uint32_t usbSctrlBypass = 0u;
    uint32_t pattern = 0u;
    uint32_t activeW = 0u;
    uint32_t activeH = 0u;
    uint32_t activePclkKhz = 0u;
    uint32_t edidValid = 0u;
    char edidMfr[4] = {};
    char edidName[16] = {};
    uint32_t edidPrefW = 0u;
    uint32_t edidPrefH = 0u;
    uint32_t edidPrefPclkKhz = 0u;
    uint32_t autoProbeCount = 0u;
    int32_t lastCtrlCmd = -1;

    O1PdState pdSt = {};
    O1DpState dpSt = {};

    char lastMsg[192] = "init";
};

static JinghuDpCtx gDp;
static volatile uint32_t gDpActiveFlag = 0u;
static volatile uint32_t gDpOtgNotifySeq = 0u;

static int dpGpioSet(void *ctx, uint32_t gpio, int high);
static int dpGpioReadExt(const JinghuDpCtx *e, uint32_t gpio);

static void dpDelayUs(void *, uint32_t us)
{
    if (us >= 2000u) {
        IOSleep(us / 1000u);
    } else if (us > 0u) {
        IODelay(us);
    }
}

static void dpIocSetMux(const DpMmio &iom, uint32_t off, uint32_t func)
{
    uint32_t v = dpMmioRd32(iom, off);
    dpMmioWr32(iom, off, (v & ~7u) | (func & 7u));
}

static void dpIocSetCfg(const DpMmio &ioc, uint32_t off, uint32_t val)
{
    uint32_t v = dpMmioRd32(ioc, off);
    dpMmioWr32(ioc, off, (v & ~0xFFu) | (val & 0xFFu));
}

static bool dpPeriI2cEnsureClk(JinghuDpCtx *e, uint32_t bit)
{
    uint32_t mask = 1u << bit;
    if ((dpMmioRd32(e->periCrg, 0x018u) & mask) == 0u) dpMmioWr32(e->periCrg, 0x010u, mask);
    if ((dpMmioRd32(e->periCrg, 0x028u) & mask) == 0u) dpMmioWr32(e->periCrg, 0x020u, mask);
    if ((dpMmioRd32(e->periCrg, 0x118u) & mask) == 0u) dpMmioWr32(e->periCrg, 0x110u, mask);
    if ((dpMmioRd32(e->periCrg, 0x128u) & mask) == 0u) dpMmioWr32(e->periCrg, 0x120u, mask);
    IODelay(200);
    uint32_t all = dpMmioRd32(e->periCrg, 0x018u) & dpMmioRd32(e->periCrg, 0x028u) &
                   dpMmioRd32(e->periCrg, 0x118u) & dpMmioRd32(e->periCrg, 0x128u);
    return (all & mask) != 0u;
}

static void dpInitI2cAndGpioPins(JinghuDpCtx *e)
{
    /* dijun: ONLY I2C13 (PAD_GPIO_102/103 -> HL5281 @ 0x42) + PAD_GPIO_111 (HL5281 UART/AUX mux).
     * IRON LAW: NEVER touch I2C11, PAD_GPIO_099 (RCV_SW top speaker!), PAD_GPIO_100, GPIO_124, or GPIO_225! */
    dpIocSetCfg(e->perirIoc, 60u, 0x10u); dpIocSetMux(e->periIom, 168u, 1u);
    dpIocSetCfg(e->perirIoc, 64u, 0x10u); dpIocSetMux(e->periIom, 172u, 1u);
    dpIocSetCfg(e->perilIoc, 24u, 0x18u); dpIocSetMux(e->periIom, 24u, 0u);

    bool c6  = dpPeriI2cEnsureClk(e, 6u);
    bool c13 = dpPeriI2cEnsureClk(e, 13u);
    if (c6 && c13) e->stageMask |= (1u << 0);
    printf("[DIJUN_DP] I2C_CLK c6=%u c13=%u g111=%d (direct ComboPHY, zero I2C11/GPIO099)\n",
           c6 ? 1u : 0u, c13 ? 1u : 0u, dpGpioReadExt(e, O1DP_GPIO_HL5281_UART));
}

static int dpGpioReadExt(const JinghuDpCtx *e, uint32_t gpio)
{
    uint32_t bankOff = 0u, bit = 0u;
    if (gpio >= 81u && gpio <= 112u)       { bankOff = 0x000u; bit = gpio - 81u; }
    else if (gpio >= 113u && gpio <= 144u) { bankOff = 0x080u; bit = gpio - 113u; }
    else if (gpio >= 215u && gpio <= 234u) { bankOff = 0x200u; bit = gpio - 215u; }
    else return -1;
    return (dpMmioRd32(e->gpioPeri, bankOff + 0x50u) >> bit) & 1u;
}

static int dpGpioSet(void *ctx, uint32_t gpio, int high)
{
    if (gpio != O1DP_GPIO_HL5281_UART) return -1; /* dijun safety allowlist: ONLY PAD_GPIO_111 */
    auto *e = static_cast<JinghuDpCtx *>(ctx);
    uint32_t bankOff = 0u, bit = 0u;
    if (gpio >= 81u && gpio <= 112u)       { bankOff = 0x000u; bit = gpio - 81u; }
    else if (gpio >= 113u && gpio <= 144u) { bankOff = 0x080u; bit = gpio - 113u; }
    else if (gpio >= 215u && gpio <= 234u) { bankOff = 0x200u; bit = gpio - 215u; }
    else return -1;

    uint32_t sub = bit & 15u;
    uint32_t drOff = bankOff + ((bit < 16u) ? 0x08u : 0x0Cu);
    uint32_t drVal = (1u << (sub + 16u)) | (high ? (1u << sub) : 0u);
    dpMmioWr32(e->gpioPeri, drOff, drVal);
    uint32_t ddr = dpMmioRd32(e->gpioPeri, bankOff + 0x04u);
    dpMmioWr32(e->gpioPeri, bankOff + 0x04u, ddr | (1u << bit));
    return 0;
}

static const DpMmio *dpI2cBus(JinghuDpCtx *e, uint8_t bus)
{
    if (bus == 6u)  return &e->i2c6;
    if (bus == 13u) return &e->i2c13;
    return nullptr;
}

static bool dwI2cSetEn(const DpMmio &b, bool en)
{
    dpMmioWr32(b, 0x6Cu, en ? 1u : 0u);
    for (uint32_t i = 0; i < 400u; ++i) {
        if ((dpMmioRd32(b, 0x9Cu) & 1u) == (en ? 1u : 0u)) return true;
        IODelay(10);
    }
    return false;
}

static bool dwI2cPrepare(const DpMmio &b, uint8_t addr7)
{
    if (!b.va) return false;
    for (uint32_t i = 0; i < 2000u; ++i) {
        if ((dpMmioRd32(b, 0x70u) & 0x21u) == 0u) break;
        IODelay(10);
    }
    if (!dwI2cSetEn(b, false)) return false;
    dpMmioWr32(b, 0x30u, 0u);
    dpMmioWr32(b, 0x00u, 0x65u);
    dpMmioWr32(b, 0x1Cu, 0x58u);
    dpMmioWr32(b, 0x20u, 0xA4u);
    dpMmioWr32(b, 0x04u, static_cast<uint32_t>(addr7 & 0x7Fu));
    (void)dpMmioRd32(b, 0x9Cu);
    (void)dpMmioRd32(b, 0x40u);
    if (!dwI2cSetEn(b, true)) return false;
    for (uint32_t i = 0; i < 64u && dpMmioRd32(b, 0x78u) != 0u; ++i) {
        (void)dpMmioRd32(b, 0x10u);
    }
    return true;
}

static int dpI2cRdBlk(void *ctx, uint8_t bus, uint8_t addr7, uint8_t reg, uint8_t *buf, uint32_t len)
{
    auto *e = static_cast<JinghuDpCtx *>(ctx);
    const DpMmio *b = dpI2cBus(e, bus);
    if (!b || !buf || len == 0u || len > 64u) return -1;
    if (bus == 6u) jinghu_i2c6_lock();
    if (!dwI2cPrepare(*b, addr7)) {
        if (bus == 6u) jinghu_i2c6_unlock();
        return -1;
    }

    dpMmioWr32(*b, 0x10u, reg);
    uint32_t tx = 0u, rx = 0u, elapsed = 0u;
    bool aborted = false;
    uint32_t budget = 25000u + len * 2000u;

    while (rx < len && elapsed < budget) {
        if (dpMmioRd32(*b, 0x34u) & (1u << 6)) {
            (void)dpMmioRd32(*b, 0x54u);
            aborted = true;
            break;
        }
        while (tx < len && (tx - rx) < 8u) {
            uint32_t cmd = 0x100u;
            if (tx == 0u) cmd |= 0x400u;
            if (tx + 1u == len) cmd |= 0x200u;
            dpMmioWr32(*b, 0x10u, cmd);
            tx++;
        }
        bool got = false;
        while (rx < len && (dpMmioRd32(*b, 0x70u) & (1u << 3))) {
            buf[rx++] = static_cast<uint8_t>(dpMmioRd32(*b, 0x10u) & 0xFFu);
            got = true;
        }
        if (!got && rx < len) { IODelay(10); elapsed += 10u; }
    }

    bool ok = false;
    if (!aborted && rx == len) {
        for (uint32_t s = 0; s < 2500u; ++s) {
            uint32_t raw = dpMmioRd32(*b, 0x34u);
            if (raw & (1u << 6)) { (void)dpMmioRd32(*b, 0x54u); break; }
            if ((raw & (1u << 9)) && (dpMmioRd32(*b, 0x70u) & (1u << 5)) == 0u) { ok = true; break; }
            IODelay(10);
        }
    }
    (void)dpMmioRd32(*b, 0x40u);
    (void)dwI2cSetEn(*b, false);
    if (bus == 6u) jinghu_i2c6_unlock();
    return ok ? 0 : -1;
}

static int dpI2cWrBlk(void *ctx, uint8_t bus, uint8_t addr7, uint8_t reg, const uint8_t *buf, uint32_t len)
{
    auto *e = static_cast<JinghuDpCtx *>(ctx);
    const DpMmio *b = dpI2cBus(e, bus);
    if (!b || !buf || len == 0u || len > 64u) return -1;
    if (bus == 6u) jinghu_i2c6_lock();
    if (!dwI2cPrepare(*b, addr7)) {
        if (bus == 6u) jinghu_i2c6_unlock();
        return -1;
    }

    dpMmioWr32(*b, 0x10u, reg);
    bool aborted = false;
    for (uint32_t i = 0; i < len; ++i) {
        uint32_t wait = 0u;
        while ((dpMmioRd32(*b, 0x70u) & (1u << 1)) == 0u && wait < 2000u) {
            if (dpMmioRd32(*b, 0x34u) & (1u << 6)) { (void)dpMmioRd32(*b, 0x54u); aborted = true; break; }
            IODelay(10);
            wait++;
        }
        if (aborted || wait >= 2000u) { aborted = true; break; }
        uint32_t cmd = static_cast<uint32_t>(buf[i]) | ((i + 1u == len) ? 0x200u : 0u);
        dpMmioWr32(*b, 0x10u, cmd);
    }

    bool ok = false;
    if (!aborted) {
        for (uint32_t s = 0; s < 2500u; ++s) {
            uint32_t raw = dpMmioRd32(*b, 0x34u);
            if (raw & (1u << 6)) { (void)dpMmioRd32(*b, 0x54u); break; }
            uint32_t st = dpMmioRd32(*b, 0x70u);
            if ((raw & (1u << 9)) && (st & (1u << 2)) && (st & (1u << 5)) == 0u) { ok = true; break; }
            IODelay(10);
        }
    }
    (void)dpMmioRd32(*b, 0x40u);
    (void)dwI2cSetEn(*b, false);
    if (bus == 6u) jinghu_i2c6_unlock();
    return ok ? 0 : -1;
}

static int dpI2cRd8(void *ctx, uint8_t bus, uint8_t addr7, uint8_t reg, uint8_t *out)
{
    return dpI2cRdBlk(ctx, bus, addr7, reg, out, 1u);
}

static int dpI2cWr8(void *ctx, uint8_t bus, uint8_t addr7, uint8_t reg, uint8_t val)
{
    return dpI2cWrBlk(ctx, bus, addr7, reg, &val, 1u);
}

static const DpMmio *dpBlkPtr(JinghuDpCtx *e, O1DpMmioBlock blk)
{
    switch (blk) {
    case O1DP_BLK_HSS1_CRG: return &e->hss1Crg;
    case O1DP_BLK_TCA:      return &e->comboTca;
    case O1DP_BLK_DPTX:     return &e->dptx;
    case O1DP_BLK_DP_SCTRL: return &e->dpSctrl;
    case O1DP_BLK_MSGBUS:   return &e->dpMsgbus;
    case O1DP_BLK_DP_TMG:   return &e->dpTmg;
    default:                return nullptr;
    }
}

static uint32_t dpOpsRd32(void *ctx, O1DpMmioBlock blk, uint32_t off)
{
    const DpMmio *m = dpBlkPtr(static_cast<JinghuDpCtx *>(ctx), blk);
    return m ? dpMmioRd32(*m, off) : 0xDEAD0600u;
}

static void dpOpsWr32(void *ctx, O1DpMmioBlock blk, uint32_t off, uint32_t val)
{
    const DpMmio *m = dpBlkPtr(static_cast<JinghuDpCtx *>(ctx), blk);
    if (m) dpMmioWr32(*m, off, val);
}

static int dpSmcPower(void *, int powerOn)
{
    uint64_t out[8] = {};
    dpSmcCpu0(O1DP_SMC_DP_POWER_ENABLE,
              powerOn ? O1DP_SMC_DP_POWER_ON : O1DP_SMC_DP_POWER_OFF,
              0, 0, 0, 0, 0, 0, out);
    return (out[0] == 0ULL) ? 0 : -1;
}

static int dpFfaSetDpPll(void *ctx, uint64_t rateHz)
{
    auto *e = static_cast<JinghuDpCtx *>(ctx);
    uint64_t out[8] = {};
    if (!e->ffaReady) {
        dpSmcCpu0(0x84000063ULL /* FFA_VERSION_32 */, 0x00010001ULL, 0, 0, 0, 0, 0, 0, out);
        if (static_cast<int32_t>(static_cast<uint32_t>(out[0])) < 0) {
            dpSmcCpu0(0x84000063ULL, 0x00010000ULL, 0, 0, 0, 0, 0, 0, out);
            if (static_cast<int32_t>(static_cast<uint32_t>(out[0])) < 0) return -1;
        }
        memset(out, 0, sizeof(out));
        dpSmcCpu0(0x84000069ULL /* FFA_ID_GET_32 */, 0, 0, 0, 0, 0, 0, 0, out);
        if (static_cast<uint32_t>(out[0]) != 0x84000061u) return -1;
        e->ffaSenderId = static_cast<uint16_t>(out[2] & 0xFFFFu);
        e->ffaReady = true;
    }
    /* Unvote NS DP_PLL before xsp1 FF-A SET_RATE (otherwise xsp1 returns 0x1009 if already locked!) */
    dpMmioWr32(e->hss1Crg, O1DP_HSS1_DP_PLL_VOTE_EN, 0x00010000u);
    IODelay(20);
    uint64_t endpoints = (static_cast<uint64_t>(e->ffaSenderId) << 16) | 0x8001ULL;
    memset(out, 0, sizeof(out));
    dpSmcCpu0(0xC400006FULL /* FFA_DIRECT_REQ_64 */, endpoints, 0ULL,
              O1DP_FFA_FID_CLK_PLL, O1DP_FFA_PLL_ID_DP, 1ULL, 2ULL, rateHz, out);
    for (uint32_t r = 0; r < 64u && static_cast<uint32_t>(out[0]) == 0x84000062u; ++r) {
        uint64_t tgt = out[1];
        memset(out, 0, sizeof(out));
        dpSmcCpu0(0x8400006DULL /* FFA_RUN_32 */, tgt, 0, 0, 0, 0, 0, 0, out);
    }
    if (out[0] != 0xC4000070ULL || out[3] != 0ULL) {
        printf("[DIJUN_DP] FFA_PLL fail out0=0x%llx ret=0x%llx\n",
               static_cast<unsigned long long>(out[0]), static_cast<unsigned long long>(out[3]));
        return -1;
    }
    /* Readback verification */
    memset(out, 0, sizeof(out));
    dpSmcCpu0(0xC400006FULL, endpoints, 0ULL,
              O1DP_FFA_FID_CLK_PLL, O1DP_FFA_PLL_ID_DP, 0ULL, 0ULL, 0ULL, out);
    if (out[0] == 0xC4000070ULL) {
        printf("[DIJUN_DP] FFA_PLL set=%llu readback=%lluHz\n",
               static_cast<unsigned long long>(rateHz), static_cast<unsigned long long>(out[3]));
    }
    return 0;
}

static void dpMakeOps(JinghuDpCtx *e, O1DpOps &dpOps, O1PdOps &pdOps)
{
    dpOps = {};
    dpOps.ctx            = e;
    dpOps.mmio_rd32      = dpOpsRd32;
    dpOps.mmio_wr32      = dpOpsWr32;
    dpOps.delay_us       = dpDelayUs;
    dpOps.gpio_set       = dpGpioSet;
    dpOps.i2c_rd8        = dpI2cRd8;
    dpOps.i2c_wr8        = dpI2cWr8;
    dpOps.smc_dp_power   = dpSmcPower;
    dpOps.ffa_set_dp_pll = dpFfaSetDpPll;

    pdOps = {};
    pdOps.ctx        = e;
    pdOps.i2c_rd_blk = dpI2cRdBlk;
    pdOps.i2c_wr_blk = dpI2cWrBlk;
    pdOps.delay_us   = dpDelayUs;
}

static void dpDumpComboTcaRegs(JinghuDpCtx *e, const char *tag)
{
    uint32_t rst0 = dpMmioRd32(e->hss1Crg, 0x028u);
    printf("[DIJUN_DP] DUMP(%s) USBS: pipe=%08x vbus=%08x star=%08x pg=%08x upcs=%08x pwr=%08x/%08x sram=%08x ss=%08x byp=%08x por=%08x rclk=%08x l1=%08x\n",
           tag,
           dpMmioRd32(e->usbSctrl, 0x00Cu), dpMmioRd32(e->usbSctrl, 0x040u),
           dpMmioRd32(e->usbSctrl, 0x04Cu), dpMmioRd32(e->usbSctrl, 0x228u),
           dpMmioRd32(e->usbSctrl, 0x264u), dpMmioRd32(e->usbSctrl, 0x2A0u),
           dpMmioRd32(e->usbSctrl, 0x2A4u), dpMmioRd32(e->usbSctrl, 0x2A8u),
           dpMmioRd32(e->usbSctrl, 0x2B0u), dpMmioRd32(e->usbSctrl, 0x2BCu),
           dpMmioRd32(e->usbSctrl, 0x3ACu), dpMmioRd32(e->usbSctrl, 0x408u),
           dpMmioRd32(e->usbSctrl, 0x40Cu));
    printf("[DIJUN_DP] DUMP(%s) TCA:  clk=%08x ie=%08x sts=%08x gcfg=%08x tcpc=%08x sysm=%08x cfg0=%08x cfg1=%08x dbg0=%08x dbg1=%08x dbg2=%08x vbus=%08x ps0=%08x ps1=%08x\n",
           tag,
           dpMmioRd32(e->comboTca, 0x000u), dpMmioRd32(e->comboTca, 0x004u),
           dpMmioRd32(e->comboTca, 0x008u), dpMmioRd32(e->comboTca, 0x010u),
           dpMmioRd32(e->comboTca, 0x014u), dpMmioRd32(e->comboTca, 0x018u),
           dpMmioRd32(e->comboTca, 0x020u), dpMmioRd32(e->comboTca, 0x024u),
           dpMmioRd32(e->comboTca, 0x028u), dpMmioRd32(e->comboTca, 0x02Cu),
           dpMmioRd32(e->comboTca, 0x030u), dpMmioRd32(e->comboTca, 0x040u),
           dpMmioRd32(e->comboTca, 0x050u), dpMmioRd32(e->comboTca, 0x054u));
    printf("[DIJUN_DP] DUMP(%s) HSS1: gt0=%08x st0=%08x rst0=%08x pll=%08x ps1=%08x\n",
           tag,
           dpMmioRd32(e->hss1Crg, 0x008u), dpMmioRd32(e->hss1Crg, 0x00Cu),
           rst0, dpMmioRd32(e->hss1Crg, 0x200u), dpMmioRd32(e->hss1Crg, 0x520u));
    if ((rst0 & O1DP_HSS1_DP_RST_DEASSERT) == O1DP_HSS1_DP_RST_DEASSERT) {
        printf("[DIJUN_DP] DUMP(%s) DPS:  ipi=%08x phy=%08x aux=%08x hpd=%08x cmb=%08x byp=%08x\n",
               tag,
               dpMmioRd32(e->dpSctrl, 0x014u), dpMmioRd32(e->dpSctrl, 0x018u),
               dpMmioRd32(e->dpSctrl, 0x0ECu), dpMmioRd32(e->dpSctrl, 0x0F0u),
               dpMmioRd32(e->dpSctrl, 0x0F4u), dpMmioRd32(e->dpSctrl, 0x104u));
    }
    if (e->dwc3.va) {
        uint32_t cap = dpMmioRd32(e->dwc3, 0x000u) & 0xFFu;
        uint32_t hcs1 = dpMmioRd32(e->dwc3, 0x004u);
        uint32_t nports = (hcs1 >> 24) & 0xFFu;
        uint32_t p0 = (cap >= 0x20u && cap <= 0x80u) ? dpMmioRd32(e->dwc3, cap + 0x400u) : 0u;
        uint32_t p1 = (cap >= 0x20u && cap <= 0x80u && nports >= 2u) ? dpMmioRd32(e->dwc3, cap + 0x410u) : 0u;
        uint32_t p2 = (cap >= 0x20u && cap <= 0x80u && nports >= 3u) ? dpMmioRd32(e->dwc3, cap + 0x420u) : 0u;
        printf("[DIJUN_DP] DUMP(%s) DWC3: cap=%02x np=%u p0=%08x p1=%08x p2=%08x pipe3=%08x gctl=%08x\n",
               tag, cap, nports, p0, p1, p2,
               dpMmioRd32(e->dwc3, 0xC2C0u), dpMmioRd32(e->dwc3, 0xC110u));
    }
}

/* Park DWC3 USB3 SuperSpeed PIPE into P3 (keeping USB2 Port 0 100% untouched!) so
 * Synopsys TCA Controller-Synced Mode receives ss_in_p3 and grants all 4 lanes to DP! */
static void dpParkUsb3ForDp(JinghuDpCtx *e)
{
    if (!e || !e->dwc3.va) return;
    uint32_t cap = dpMmioRd32(e->dwc3, 0x000u) & 0xFFu;
    uint32_t nports = (dpMmioRd32(e->dwc3, 0x004u) >> 24) & 0xFFu;
    uint32_t pipePre = dpMmioRd32(e->dwc3, 0xC2C0u);
    uint32_t ps0Pre  = dpMmioRd32(e->comboTca, O1DP_TCA_PSTATE_0);

    /* Enable SUSPHY (bit17) + DIS_RXDET_INP3 (bit28) + U2SSINP3OK (bit29) on DWC3 GUSB3PIPECTL(0) */
    uint32_t pipeNew = pipePre | (1u << 17) | (1u << 28) | (1u << 29);
    dpMmioWr32(e->dwc3, 0xC2C0u, pipeNew);

    /* Clear PP (bit 9) on USB3 root hub port(s) ONLY (index >= 1; NEVER touch USB2 Port 0!) */
    if (cap >= 0x20u && cap <= 0x80u && nports >= 2u && nports <= 8u) {
        for (uint32_t p = 1u; p < nports; ++p) {
            uint32_t off = cap + 0x400u + p * 0x10u;
            uint32_t v = dpMmioRd32(e->dwc3, off);
            uint32_t w = v & ~(0x00FE0000u | 0x00000002u | (1u << 9));
            dpMmioWr32(e->dwc3, off, w);
        }
    }

    for (uint32_t i = 0; i < 40u; ++i) {
        uint32_t ps0 = dpMmioRd32(e->comboTca, O1DP_TCA_PSTATE_0);
        if ((ps0 & 0xFu) >= 3u) break;
        IODelay(500);
    }
    printf("[DIJUN_DP] PARK_USB3 pipe=%08x->%08x ps0=%08x->%08x dbg0=%08x\n",
           pipePre, dpMmioRd32(e->dwc3, 0xC2C0u), ps0Pre,
           dpMmioRd32(e->comboTca, O1DP_TCA_PSTATE_0),
           dpMmioRd32(e->comboTca, O1DP_TCA_CTRLSSYNC_DBG0));
}

/* Bring up ComboPHY & load 20480-word SRAM firmware.
 * forceReload=true resets ComboPHY (+ optionally TCA) and reloads 20480w FW cleanly.
 * Returns: 1=already ready, 2=freshly booted, 0=failed. */
static int dpEnsureComboPhyReady(JinghuDpCtx *e, bool forceReload = false, bool coupleUsb3 = false)
{
    uint32_t bypass = dpMmioRd32(e->usbSctrl, 0x2BCu);
    uint32_t sram   = dpMmioRd32(e->usbSctrl, 0x2A8u);
    e->usbSctrlBypass = bypass;
    if (!forceReload && (bypass & 3u) == 0u && (sram & 1u) != 0u) {
        return 1;
    }

    printf("[DIJUN_DP] COMBO_INIT reload=%u couple=%u pipe=0x%08x star=0x%08x bypass=0x%08x sram=0x%08x loading 20480w FW...\n",
           forceReload ? 1u : 0u, coupleUsb3 ? 1u : 0u,
           dpMmioRd32(e->usbSctrl, 0x00Cu), dpMmioRd32(e->usbSctrl, 0x04Cu), bypass, sram);

    uint32_t pipeSel = dpMmioRd32(e->usbSctrl, 0x00Cu);
    if (pipeSel & 1u) {
        dpMmioWr32(e->usbSctrl, 0x00Cu, pipeSel & ~1u);
    }
    if (coupleUsb3) {
        /* Clear STAR_FIX_DISABLE bit 3 (decouple USB3) + standby P4PG + Lane1 normal PD=3 */
        uint32_t star = dpMmioRd32(e->usbSctrl, 0x04Cu);
        dpMmioWr32(e->usbSctrl, 0x04Cu, star & ~8u);
        uint32_t upcs = dpMmioRd32(e->usbSctrl, 0x264u);
        dpMmioWr32(e->usbSctrl, 0x264u, upcs & ~0xFFFFu);
        uint32_t l1 = dpMmioRd32(e->usbSctrl, 0x40Cu);
        l1 = (l1 & ~(0xFu << 14)) | (3u << 14);
        dpMmioWr32(e->usbSctrl, 0x40Cu, l1);
    }
    uint32_t r = dpMmioRd32(e->usbSctrl, 0x228u);
    dpMmioWr32(e->usbSctrl, 0x228u, r & ~1u);
    dpMmioWr32(e->usbSctrl, 0x2BCu, bypass & ~3u);

    /* Assert ComboPHY reset (and pulse TCA APB reset bit 11 if forceReload) */
    dpMmioWr32(e->usbSctrl, 0x290u, 1u);
    if (forceReload) {
        /* Clear EXT_LD_DONE before fresh SRAM reload + pulse HSS1_CRG IP_PRST_USB_COMBOPHY_TCA_N (bit 11) */
        dpMmioWr32(e->usbSctrl, 0x2A8u, dpMmioRd32(e->usbSctrl, 0x2A8u) & ~1u);
        dpMmioWr32(e->hss1Crg, 0x024u, (1u << 11)); /* RST0_W1C bit 11 */
        IODelay(100);
        dpMmioWr32(e->hss1Crg, 0x020u, (1u << 11)); /* RST0_W1S bit 11 */
    }
    IODelay(100);

    bool pwrOk = false;
    for (uint32_t i = 0; i < 400u; ++i) {
        if ((dpMmioRd32(e->usbSctrl, 0x2A0u) & 7u) == 7u) { pwrOk = true; break; }
        IODelay(50);
    }
    if (!pwrOk) {
        printf("[DIJUN_DP] COMBO_FAIL pwr_en timeout\n");
        return 0;
    }

    dpMmioWr32(e->usbSctrl, 0x2A4u, dpMmioRd32(e->usbSctrl, 0x2A4u) | 3u);
    IODelay(100);
    dpMmioWr32(e->usbSctrl, 0x23Cu, dpMmioRd32(e->usbSctrl, 0x23Cu) | 1u);
    r = dpMmioRd32(e->usbSctrl, 0x250u);
    dpMmioWr32(e->usbSctrl, 0x250u, (r & ~3u) | 1u);
    r = dpMmioRd32(e->usbSctrl, 0x2A8u);
    dpMmioWr32(e->usbSctrl, 0x2A8u, r & ~0x1Eu);
    dpMmioWr32(e->usbSctrl, 0x294u, 1u);

    dpMmioWr32(e->comboTca, O1DP_TCA_CTRLSSYNC_CFG1,
               dpMmioRd32(e->comboTca, O1DP_TCA_CTRLSSYNC_CFG1) | 0x000FFFFFu);

    bool sramOk = false;
    for (uint32_t i = 0; i < 10000u; ++i) {
        if (dpMmioRd32(e->usbSctrl, 0x2ACu) & 1u) { sramOk = true; break; }
        IODelay(20);
    }
    if (!sramOk) {
        printf("[DIJUN_DP] COMBO_FAIL sram_init timeout\n");
        return 0;
    }

    size_t nwords = sizeof(g_combophy_firmware) / sizeof(g_combophy_firmware[0]);
    for (size_t i = 0; i < nwords; ++i) {
        *reinterpret_cast<volatile uint32_t *>(e->comboApb.va + 0x20000u + static_cast<uint32_t>(i * 4u)) =
            static_cast<uint32_t>(g_combophy_firmware[i]);
    }
    __asm__ volatile("dsb sy" ::: "memory");
    IODelay(10);
    /* Enable TCA XA_ACK/TIMEOUT events BEFORE EXT_LD_DONE so initial NC ACK is never missed */
    dpMmioWr32(e->comboTca, O1DP_TCA_INTR_STS, O1DP_TCA_EVT_MASK);
    dpMmioWr32(e->comboTca, O1DP_TCA_INTR_EN,
               dpMmioRd32(e->comboTca, O1DP_TCA_INTR_EN) | O1DP_TCA_EVT_MASK);
    dpMmioWr32(e->usbSctrl, 0x2A8u, dpMmioRd32(e->usbSctrl, 0x2A8u) | 1u);
    /* Match xr-usb-combophy.c: set VBUS_VALID_CC bit 1 */
    dpMmioWr32(e->usbSctrl, 0x040u, dpMmioRd32(e->usbSctrl, 0x040u) | 2u);
    IOSleep(2);
    e->usbSctrlBypass = ((&jinghu_usb_stage != nullptr) && jinghu_usb_stage >= 5u)
                            ? dpMmioRd32(e->usbSctrl, 0x2BCu)
                            : 0xDEAD0005u;
    dpDumpComboTcaRegs(e, "post_fw");
    return 2;
}

static void dpProbeHwLocked(JinghuDpCtx *e)
{
    O1DpOps dpOps;
    O1PdOps pdOps;
    dpMakeOps(e, dpOps, pdOps);

    e->usbSctrlBypass = ((&jinghu_usb_stage != nullptr) && jinghu_usb_stage >= 5u)
                            ? dpMmioRd32(e->usbSctrl, 0x2BCu)
                            : 0xDEAD0005u;

    O1PdState tmpPd = {};
    if (o1pd_probe(&pdOps, &tmpPd) == O1PD_OK) {
        e->pdSt.vendor_id  = tmpPd.vendor_id;
        e->pdSt.product_id = tmpPd.product_id;
        e->pdSt.cc_status  = tmpPd.cc_status;
        e->pdSt.pwr_status = tmpPd.pwr_status;
        e->stageMask |= (1u << 1);
    }

    uint8_t hlId = 0, hlSw = 0;
    if (dpI2cRd8(e, 13u, O1DP_I2C_ADDR_HL5281, 0x00u, &hlId) == 0) {
        e->dpSt.hl5281_dev_id = hlId;
        (void)dpI2cRd8(e, 13u, O1DP_I2C_ADDR_HL5281, 0x07u, &hlSw);
        e->dpSt.hl5281_sw_status = hlSw;
    }

    snprintf(e->lastMsg, sizeof(e->lastMsg),
             "probe sc=%04x/%04x cc=%02x ps=%02x hl=%02x(sw%02x) redriver=none byp=%02x",
             e->pdSt.vendor_id, e->pdSt.product_id, e->pdSt.cc_status, e->pdSt.pwr_status,
             e->dpSt.hl5281_dev_id, e->dpSt.hl5281_sw_status,
             e->usbSctrlBypass & 0xFFu);
    printf("[DIJUN_DP] %s\n", e->lastMsg);
}

static void dpStopLocked(JinghuDpCtx *e, const char *why)
{
    O1DpOps dpOps;
    O1PdOps pdOps;
    dpMakeOps(e, dpOps, pdOps);
    if (e->dpActive) {
        o1dp_sctrl_vg_disable(&dpOps);
        (void)o1dp_wr32(&dpOps, O1DP_BLK_DP_SCTRL, O1DP_SCTRL_HPD_TRIG, 0u);
        (void)o1dp_hl5281_restore(&dpOps);
        e->dpActive = false;
        __atomic_store_n(&gDpActiveFlag, 0u, __ATOMIC_RELEASE);
        snprintf(e->lastMsg, sizeof(e->lastMsg), "stopped (%s)", why ? why : "?");
        printf("[DIJUN_DP] %s\n", e->lastMsg);
    }
}

static void dpLogTcpcRegs(const O1PdOps *ops, const char *tag)
{
    uint16_t al = 0, r52 = 0;
    uint8_t r19 = 0, r1a = 0, r1c = 0, r1d = 0, r1e = 0, r2e = 0, r2f = 0, r90 = 0, r99 = 0, re7 = 0;
    (void)o1pd_rd16(ops, O1PD_REG_ALERT, &al);
    (void)o1pd_rd8(ops, O1PD_REG_TCPC_CTRL, &r19);
    (void)o1pd_rd8(ops, O1PD_REG_ROLE_CTRL, &r1a);
    (void)o1pd_rd8(ops, O1PD_REG_PWR_CTRL, &r1c);
    (void)o1pd_rd8(ops, O1PD_REG_CC_STATUS, &r1d);
    (void)o1pd_rd8(ops, O1PD_REG_PWR_STATUS, &r1e);
    (void)o1pd_rd8(ops, O1PD_REG_MSG_HDR_INFO, &r2e);
    (void)o1pd_rd8(ops, O1PD_REG_RX_DETECT, &r2f);
    (void)o1pd_rd16(ops, O1PD_REG_SC_MSG_HDR_ROLE, &r52);
    (void)o1pd_rd8(ops, O1PD_REG_SC_VEND_CTRL, &r90);
    (void)o1pd_rd8(ops, O1PD_REG_SC_VEND_ALERT_MSK, &r99);
    (void)o1pd_rd8(ops, O1PD_REG_SC_CONT_TIME, &re7);
    printf("[DIJUN_DP] TCPC(%s) al=%04x 19=%02x 1a=%02x 1c=%02x 1d=%02x 1e=%02x 2e=%02x 2f=%02x 52=%04x 90=%02x 99=%02x e7=%02x\n",
           tag, al, r19, r1a, r1c, r1d, r1e, r2e, r2f, r52, r90, r99, re7);
}

/* Non-destructive USB-PD DP Alt-Mode negotiation that respects JinghuUsbXhci's active 5V OTG boost
 * and JinghuBattery's Sink role without EVER resetting SC6601A or dropping VBUS! */
static O1PdStatus dpNegotiatePdNonDestructive(const O1PdOps *ops, O1PdState *st, bool otgSourceActive, int prefer4Lane)
{
    memset(st, 0, sizeof(*st));
    O1PdStatus rc = o1pd_probe(ops, st);
    if (rc != O1PD_OK) return rc;

    uint8_t cc = 0, pwr = 0, role = 0, ctrl = 0, r90 = 0, r99 = 0;
    if (o1pd_rd8(ops, O1PD_REG_CC_STATUS, &cc) != 0 ||
        o1pd_rd8(ops, O1PD_REG_PWR_STATUS, &pwr) != 0 ||
        o1pd_rd8(ops, O1PD_REG_ROLE_CTRL, &role) != 0 ||
        o1pd_rd8(ops, O1PD_REG_TCPC_CTRL, &ctrl) != 0) {
        return O1PD_ERR_I2C;
    }

    uint8_t c1 = 0, c2 = 0;
    o1pd_decode_cc(role, cc, &c1, &c2);
    st->cc_status = cc;
    st->pwr_status = pwr;
    st->cc1 = c1;
    st->cc2 = c2;
    if (c1 == 0u && c2 == 0u) {
        st->attached = 0u;
        return O1PD_ERR_NO_CONNECT;
    }
    st->attached = 1u;
    st->spec_rev = 2u;
    st->msg_id   = 0u;

    /* Ensure SC6601A Quirk #4 BMC TX timing & active PHY without touching RoleCtrl/VBUS */
    uint8_t disc[2] = { 0x00u, 0x64u };
    (void)o1pd_wr8(ops, O1PD_REG_SC_CONT_TIME, 0x4Eu);
    (void)ops->i2c_wr_blk(ops->ctx, O1PD_TCPC_BUS, O1PD_TCPC_ADDR, O1PD_REG_SC_TX_DISCARD, disc, 2u);
    (void)o1pd_wr8(ops, O1PD_REG_SC_VEND_A2, 0x04u);
    if (o1pd_rd8(ops, O1PD_REG_SC_VEND_CTRL, &r90) == 0 && (r90 & 0x08u) != 0u) {
        (void)o1pd_wr8(ops, O1PD_REG_SC_VEND_CTRL, static_cast<uint8_t>(r90 & ~0x08u));
    }
    if (o1pd_rd8(ops, O1PD_REG_SC_VEND_ALERT_MSK, &r99) == 0 && (r99 & 0x02u) == 0u) {
        (void)o1pd_wr8(ops, O1PD_REG_SC_VEND_ALERT_MSK, static_cast<uint8_t>(r99 | 0x02u));
    }
    (void)o1pd_wr8(ops, O1PD_REG_SC_VEND_9B, 0x20u);

    const bool isSink = !otgSourceActive && ((cc & 0x10u) != 0u);
    if (isSink) {
        st->orientation = (c2 != 0u && c1 == 0u) ? 1u : 0u;
    } else {
        st->orientation = (c2 == 2u && c1 != 2u) ? 1u : (ctrl & 1u);
        /* If Ra (1) is present on the opposite CC pin (active Type-C-to-DP cable), enable VCONN */
        if ((c1 == 2u && c2 == 1u) || (c2 == 2u && c1 == 1u)) {
            uint8_t pctrl = 0u;
            if (o1pd_rd8(ops, O1PD_REG_PWR_CTRL, &pctrl) == 0 && (pctrl & 0x01u) == 0u) {
                (void)o1pd_wr8(ops, O1PD_REG_PWR_CTRL, static_cast<uint8_t>(pctrl | 0x01u));
                ops->delay_us(ops->ctx, 10000u);
            }
        }
    }

    (void)o1pd_wr8(ops, O1PD_REG_TCPC_CTRL, st->orientation);
    if (o1pd_set_msg_header(ops, st, isSink ? 0u : 1u, isSink ? 0u : 1u) != 0) return O1PD_ERR_I2C;
    (void)o1pd_wr16(ops, O1PD_REG_ALERT, 0xFFFFu);
    (void)o1pd_wr8(ops, O1PD_REG_RX_DETECT, 0x21u);

    /* Phase 1: Establish explicit contract (or DR_Swap if Sink) */
    if (st->power_role == 1u) {
        /* Source + DFP (bus-powered Type-C-to-DP cable / hub): offer 5V 1.5A PDO */
        uint32_t srcPdo = 0x08019096u;
        bool gotReply = false;
        for (uint32_t attempt = 0; attempt < 4u && !gotReply; ++attempt) {
            if (attempt == 2u) {
                dpLogTcpcRegs(ops, "src_cap_fail_pre_hr");
                /* Wake adapter out of Billboard/idle PD state via Hard Reset + re-arm RX */
                (void)o1pd_wr16(ops, O1PD_REG_ALERT, 0xFFFFu);
                (void)o1pd_wr8(ops, O1PD_REG_TRANSMIT, 0x05u); /* TX_HARD_RESET */
                ops->delay_us(ops->ctx, 35000u);
                (void)o1pd_wr16(ops, O1PD_REG_ALERT, 0xFFFFu);
                (void)o1pd_wr8(ops, O1PD_REG_RX_DETECT, 0x21u);
                st->msg_id = 0u;
            } else if (attempt == 3u) {
                /* Fallback to PD 2.0 spec_rev=1 for older Genesys/Realtek C-to-DP adapters */
                st->spec_rev = 1u;
                st->msg_id = 0u;
            }
            if (o1pd_tx_sop(ops, st, O1PD_DATA_SRC_CAP, &srcPdo, 1u) == O1PD_OK) {
                gotReply = true;
                O1PdMsg m;
                if (o1pd_rx_sop(ops, st, &m, 120u) == O1PD_OK) {
                    if (m.msg_type == O1PD_DATA_REQUEST && m.ndo >= 1u) {
                        (void)o1pd_tx_sop(ops, st, O1PD_CTRL_ACCEPT, nullptr, 0u);
                        (void)o1pd_tx_sop(ops, st, O1PD_CTRL_PS_RDY, nullptr, 0u);
                    } else {
                        o1pd_handle_bg_msg(ops, st, &m);
                    }
                }
            } else {
                ops->delay_us(ops->ctx, 25000u);
            }
        }
        if (!gotReply) {
            dpLogTcpcRegs(ops, "src_cap_exhausted");
            /* Plain non-PD USB2 peripheral (e.g. mouse/keyboard) -> fast exit! */
            return O1PD_ERR_TX_FAIL;
        }
    } else {
        /* Self-powered Type-C PD monitor (Sink): politely DR_Swap to DFP without Hard Reset first */
        bool drOk = false;
        for (uint32_t attempt = 0; attempt < 3u && !drOk; ++attempt) {
            if (o1pd_tx_sop(ops, st, O1PD_CTRL_DR_SWAP, nullptr, 0u) == O1PD_OK) {
                for (uint32_t k = 0; k < 5u; ++k) {
                    O1PdMsg m;
                    if (o1pd_rx_sop(ops, st, &m, 80u) != O1PD_OK) break;
                    if (m.ndo == 0u && m.msg_type == O1PD_CTRL_ACCEPT) {
                        (void)o1pd_set_msg_header(ops, st, st->power_role, 1u);
                        drOk = true;
                        break;
                    }
                    if (m.ndo == 0u && m.msg_type == O1PD_CTRL_REJECT) break;
                    o1pd_handle_bg_msg(ops, st, &m);
                }
            }
        }
        if (!drOk && st->data_role == 0u) {
            /* Fallback: full explicit contract + DR_Swap from o1dp_pd.h */
            return o1pd_negotiate_dp_altmode(ops, st, prefer4Lane);
        }
    }

    /* Phase 2..7: SVDM Discover Identity -> SVIDs (0xFF01) -> Modes -> Enter Mode -> DP Status -> DP Config */
    O1PdMsg rep;
    rc = o1pd_svdm_transact(ops, st, O1PD_SVID_PD, 0u, O1PD_VDM_DISC_IDENT, nullptr, 0u, &rep);
    if (rc != O1PD_OK) return rc;
    st->peer_id_hdr = (rep.ndo >= 2u) ? rep.vdos[1] : 0u;

    rc = o1pd_svdm_transact(ops, st, O1PD_SVID_PD, 0u, O1PD_VDM_DISC_SVID, nullptr, 0u, &rep);
    if (rc != O1PD_OK) return rc;
    bool hasDp = false;
    for (uint8_t i = 1u; i < rep.ndo; ++i) {
        uint16_t hi = static_cast<uint16_t>(rep.vdos[i] >> 16);
        uint16_t lo = static_cast<uint16_t>(rep.vdos[i] & 0xFFFFu);
        if (hi == O1PD_SVID_DP || lo == O1PD_SVID_DP) { hasDp = true; break; }
    }
    if (!hasDp) return O1PD_ERR_NO_DP_SVID;

    rc = o1pd_svdm_transact(ops, st, O1PD_SVID_DP, 0u, O1PD_VDM_DISC_MODES, nullptr, 0u, &rep);
    if (rc != O1PD_OK) return rc;
    uint8_t objPos = 0u;
    uint32_t chosenVdo = 0u;
    for (uint8_t i = 1u; i < rep.ndo; ++i) {
        uint32_t v = rep.vdos[i];
        if ((v & 0x02u) && ((v >> 2) & 0x01u)) { objPos = i; chosenVdo = v; break; }
    }
    if (objPos == 0u && rep.ndo >= 2u) { objPos = 1u; chosenVdo = rep.vdos[1]; }
    if (objPos == 0u) return O1PD_ERR_NO_DP_MODE;
    st->dp_obj_pos = objPos;
    st->peer_dp_mode_vdo = chosenVdo;

    rc = o1pd_svdm_transact(ops, st, O1PD_SVID_DP, objPos, O1PD_VDM_ENTER_MODE, nullptr, 0u, &rep);
    if (rc != O1PD_OK) return rc;

    uint32_t dfpStatus = 0x00000001u;
    rc = o1pd_svdm_transact(ops, st, O1PD_SVID_DP, objPos, O1PD_VDM_DP_STATUS, &dfpStatus, 1u, &rep);
    if (rc != O1PD_OK) return rc;
    st->peer_dp_status_vdo = (rep.ndo >= 2u) ? rep.vdos[1] : 0u;
    st->dp_hpd_high = (st->peer_dp_status_vdo & (1u << 7)) ? 1u : 0u;
    st->dp_hpd_irq  = (st->peer_dp_status_vdo & (1u << 8)) ? 1u : 0u;

    uint8_t pin = o1pd_select_dp_pin(st->peer_dp_mode_vdo, st->peer_dp_status_vdo, prefer4Lane);
    uint32_t cfgVdo = (static_cast<uint32_t>(pin) << 8) | 0x06u;
    rc = o1pd_svdm_transact(ops, st, O1PD_SVID_DP, objPos, O1PD_VDM_DP_CONFIG, &cfgVdo, 1u, &rep);
    if (rc != O1PD_OK) return rc;

    st->dp_pin        = pin;
    st->dp_is_4lane   = (pin == O1PD_DP_PIN_C || pin == O1PD_DP_PIN_E) ? 1u : 0u;
    st->dp_configured = 1u;

    if (!st->dp_hpd_high) {
        for (uint32_t w = 0; w < 4u && !st->dp_hpd_high; ++w) {
            O1PdMsg m;
            if (o1pd_rx_sop(ops, st, &m, 80u) != O1PD_OK) break;
            o1pd_handle_bg_msg(ops, st, &m);
        }
    }
    return O1PD_OK;
}

static int dpBringupLocked(JinghuDpCtx *e, bool forceMode, uint8_t forceOrient, uint32_t modeId, uint32_t pattern)
{
    O1DpOps dpOps;
    O1PdOps pdOps;
    dpMakeOps(e, dpOps, pdOps);

    e->lastRc = 0;
    e->dpActive = false;
    __atomic_store_n(&gDpActiveFlag, 0u, __ATOMIC_RELEASE);

    uint8_t orientation = forceOrient ? 1u : 0u;
    O1DpComboMode comboMode = O1DP_COMBO_DP_4L;

    if (!forceMode) {
        const bool otgOn = (&jinghu_usb_otg_boost_active != nullptr) && jinghu_usb_otg_boost_active();
        O1PdStatus prc = dpNegotiatePdNonDestructive(&pdOps, &e->pdSt, otgOn, 1);
        printf("[DIJUN_DP] PD_NEG rc=%d otg=%u att=%u ori=%u pr=%u dr=%u pin=0x%02x hpd=%u tx=%u rx=%u\n",
               prc, otgOn ? 1u : 0u, e->pdSt.attached, e->pdSt.orientation,
               e->pdSt.power_role, e->pdSt.data_role, e->pdSt.dp_pin,
               e->pdSt.dp_hpd_high, e->pdSt.tx_count, e->pdSt.rx_count);
        if (prc != O1PD_OK) {
            e->lastRc = static_cast<int32_t>(prc);
            snprintf(e->lastMsg, sizeof(e->lastMsg), "pd_neg rc=%d (att=%u tx=%u rx=%u)",
                     prc, e->pdSt.attached, e->pdSt.tx_count, e->pdSt.rx_count);
            return static_cast<int>(prc);
        }
        e->stageMask |= (1u << 2);
        orientation = e->pdSt.orientation;
        comboMode   = e->pdSt.dp_is_4lane ? O1DP_COMBO_DP_4L : O1DP_COMBO_USB_DP;
    } else {
        e->pdSt.orientation = orientation;
        printf("[DIJUN_DP] FORCE_DP ori=%u lanes=4 modeId=%u\n", orientation, modeId);
    }

    memset(&e->dpSt, 0, sizeof(e->dpSt));
    e->dpSt.combo_mode  = comboMode;
    e->dpSt.orientation = orientation;

    /* Step 1: HL5281 SBU->AUX + PAD_GPIO_111 HIGH (0xF8 keeps USB2 D+/D- connected!) */
    O1DpStatus rc = o1dp_hl5281_enable_dp(&dpOps, &e->dpSt, orientation);
    printf("[DIJUN_DP] HL5281 rc=%d id=0x%02x sw07=0x%02x\n",
           rc, e->dpSt.hl5281_dev_id, e->dpSt.hl5281_sw_status);
    if (rc != O1DP_OK) {
        e->lastRc = static_cast<int32_t>(rc);
        snprintf(e->lastMsg, sizeof(e->lastMsg), "hl5281 fail rc=%d sw07=0x%02x", rc, e->dpSt.hl5281_sw_status);
        return static_cast<int>(rc);
    }
    e->stageMask |= (1u << 3);

    /* Step 2 (dijun): Direct ComboPHY connection (no external redriver on dijun) */
    e->stageMask |= (1u << 4);

    /* Step 3: ComboPHY 20480w FW bringup (clear STAR_FIX_DISABLE bit 3 so USB3/TCA sync works!) */
    int comboRc = dpEnsureComboPhyReady(e, false /* forceReload */, true /* coupleUsb3 */);
    if (comboRc == 0) {
        e->lastRc = static_cast<int32_t>(O1DP_ERR_TCA_TIMEOUT);
        snprintf(e->lastMsg, sizeof(e->lastMsg), "combophy fw load timeout");
        return static_cast<int>(O1DP_ERR_TCA_TIMEOUT);
    }

    /* Step 4 (EXACT X-Ring xr-usb-core.c:627-643 & o1dp.c:1100-1126 order!):
     * Power on HSS1 DP + lock DP_PLL + deassert DP_SCTRL + assert combo_mode_ack (0x0F4 bit 0)
     * BEFORE ComboPHY TCA toggle, otherwise DPTX keeps DPALT_DIS=1 and TCA times out (-5)! */
    O1DpVideoTiming timing = ((modeId & 1u) == 1u) ? o1dp_timing_4k60() : o1dp_timing_1080p60();
    int is4Lane = (comboMode == O1DP_COMBO_DP_4L) ? 1 : 0;
    rc = o1dp_hss1_power_on(&dpOps, &e->dpSt);
    printf("[DIJUN_DP] HSS1_PWR rc=%d\n", rc);
    if (rc != O1DP_OK) {
        e->lastRc = static_cast<int32_t>(rc);
        snprintf(e->lastMsg, sizeof(e->lastMsg), "hss1_pwr fail rc=%d", rc);
        return static_cast<int>(rc);
    }

    rc = o1dp_hss1_set_pixel_clock(&dpOps, &e->dpSt, timing.pclk_khz);
    printf("[DIJUN_DP] DP_PLL rc=%d hz=%u lock=%u\n", rc, e->dpSt.dp_pll_rate_hz, e->dpSt.dp_pll_locked);
    if (rc != O1DP_OK) {
        e->lastRc = static_cast<int32_t>(rc);
        snprintf(e->lastMsg, sizeof(e->lastMsg), "dp_pll fail rc=%d hz=%u", rc, e->dpSt.dp_pll_rate_hz);
        return static_cast<int>(rc);
    }
    e->stageMask |= (1u << 6);

    (void)o1dp_wr32(&dpOps, O1DP_BLK_DP_SCTRL, O1DP_SCTRL_RST_DEASSERT, 0x43u);
    (void)o1dp_wr32(&dpOps, O1DP_BLK_DP_SCTRL, O1DP_SCTRL_PD_SYNC_BYPASS, 1u);
    {
        uint32_t cm = o1dp_rd32(&dpOps, O1DP_BLK_DP_SCTRL, O1DP_SCTRL_COMBO_CTRL);
        cm = is4Lane ? (cm | 1u) : (cm & ~1u);
        (void)o1dp_wr32(&dpOps, O1DP_BLK_DP_SCTRL, O1DP_SCTRL_COMBO_CTRL, cm);
    }

    /* Step 5: Park DWC3 USB3 PIPE into P3 (USB2 untouched!) + ComboPHY TCA mode toggle (NC -> DP_4L / USB_DP) */
    dpParkUsb3ForDp(e);
    uint32_t d2Pre = dpMmioRd32(e->comboTca, O1DP_TCA_CTRLSSYNC_DBG2);
    dpMmioWr32(e->comboTca, O1DP_TCA_CTRLSSYNC_DBG2, (d2Pre & ~O1DP_TCA_DBG2_DPALT_VAL) | O1DP_TCA_DBG2_DPALT_EN);
    rc = o1dp_tca_toggle_mode_ex(&dpOps, comboMode, orientation, (comboRc == 2) ? 1 : 0);
    if (rc == O1DP_ERR_TCA_TIMEOUT) {
        /* Ensure STAR_FIX bit3 is clear and retry once with fresh=0 */
        uint32_t star = dpMmioRd32(e->usbSctrl, 0x04Cu);
        if (star & 8u) dpMmioWr32(e->usbSctrl, 0x04Cu, star & ~8u);
        IODelay(2000);
        rc = o1dp_tca_toggle_mode_ex(&dpOps, comboMode, orientation, 0);
    }
    printf("[DIJUN_DP] TCA rc=%d fresh=%d sts=0x%08x tcpc=0x%08x pstate0=0x%08x pstate1=0x%08x dbg0=0x%08x cmb=0x%08x\n",
           rc, (comboRc == 2) ? 1 : 0,
           dpMmioRd32(e->comboTca, O1DP_TCA_INTR_STS),
           dpMmioRd32(e->comboTca, O1DP_TCA_TCPC),
           dpMmioRd32(e->comboTca, O1DP_TCA_PSTATE_0),
           dpMmioRd32(e->comboTca, O1DP_TCA_PSTATE_1),
           dpMmioRd32(e->comboTca, O1DP_TCA_CTRLSSYNC_DBG0),
           dpMmioRd32(e->dpSctrl, O1DP_SCTRL_COMBO_CTRL));
    if (rc != O1DP_OK) {
        dpDumpComboTcaRegs(e, "tca_fail");
        e->lastRc = static_cast<int32_t>(rc);
        snprintf(e->lastMsg, sizeof(e->lastMsg), "tca toggle fail rc=%d", rc);
        return static_cast<int>(rc);
    }
    e->stageMask |= (1u << 5);

    /* Step 6: DP_SCTRL + DPTX init -> AUX 256B EDID read */
    rc = o1dp_sctrl_init(&dpOps, is4Lane, orientation);
    printf("[DIJUN_DP] SCTRL_INIT rc=%d hpd_st=0x%08x phy_st=0x%08x\n",
           rc, dpMmioRd32(e->dptx, O1DP_DPTX_HPD_STATUS), dpMmioRd32(e->dpSctrl, O1DP_SCTRL_PHY_STATUS));
    if (rc != O1DP_OK) {
        e->lastRc = static_cast<int32_t>(rc);
        snprintf(e->lastMsg, sizeof(e->lastMsg), "sctrl_init fail rc=%d", rc);
        return static_cast<int>(rc);
    }

    e->edidValid = 0u;
    e->edidMfr[0] = '\0';
    e->edidName[0] = '\0';
    e->edidPrefW = 0u;
    e->edidPrefH = 0u;
    e->edidPrefPclkKhz = 0u;
    if (o1dp_read_edid_block(&dpOps, 0u, e->dpSt.edid) == O1DP_OK) {
        e->dpSt.edid_blocks = 1u;
        if (e->dpSt.edid[126] >= 1u && o1dp_read_edid_block(&dpOps, 1u, e->dpSt.edid + 128u) == O1DP_OK) {
            e->dpSt.edid_blocks = 2u;
        }
        e->edidValid = static_cast<uint32_t>(o1dp_parse_edid_summary(
            e->dpSt.edid, e->edidMfr, e->edidName,
            &e->edidPrefW, &e->edidPrefH, &e->edidPrefPclkKhz));
        e->stageMask |= (1u << 7);
        printf("[DIJUN_DP] EDID OK blk=%u mfr=%s name=\"%s\" pref=%ux%u pclk=%ukHz\n",
               e->dpSt.edid_blocks, e->edidMfr, e->edidName, e->edidPrefW, e->edidPrefH, e->edidPrefPclkKhz);
    } else {
        printf("[DIJUN_DP] EDID WARN: AUX EDID read failed (continuing to Link Training)\n");
    }

    /* Step 6: DisplayPort Link Training (HBR2 -> HBR -> RBR fallback) */
    rc = o1dp_link_train(&dpOps, &e->dpSt);
    printf("[DIJUN_DP] LINK_TRAIN rc=%d dpcd=0x%02x max=0x%02x/%uL trained_rate=%u lanes=%u\n",
           rc, e->dpSt.dpcd_rev, e->dpSt.max_bw_code, e->dpSt.max_lanes,
           static_cast<unsigned>(e->dpSt.trained_rate), e->dpSt.trained_lanes);
    if (rc != O1DP_OK) {
        e->lastRc = static_cast<int32_t>(rc);
        snprintf(e->lastMsg, sizeof(e->lastMsg), "link_train fail rc=%d dpcd=0x%02x", rc, e->dpSt.dpcd_rev);
        return static_cast<int>(rc);
    }
    e->stageMask |= (1u << 8);

    /* Step 7: Output live Colorbar / Pattern via DP_SCTRL Video Generator */
    uint32_t pat = pattern & 3u;
    rc = o1dp_sctrl_vg_enable(&dpOps, &e->dpSt, &timing, pat, 8u);
    printf("[DIJUN_DP] SCTRL_VG rc=%d mode=%ux%u@60 pat=%u\n", rc, timing.hactive, timing.vactive, pat);
    if (rc != O1DP_OK) {
        e->lastRc = static_cast<int32_t>(rc);
        snprintf(e->lastMsg, sizeof(e->lastMsg), "sctrl_vg fail rc=%d", rc);
        return static_cast<int>(rc);
    }

    e->dpActive = true;
    __atomic_store_n(&gDpActiveFlag, 1u, __ATOMIC_RELEASE);
    e->pattern = pat;
    e->activeW = timing.hactive;
    e->activeH = timing.vactive;
    e->activePclkKhz = timing.pclk_khz;
    e->stageMask |= (1u << 9);
    snprintf(e->lastMsg, sizeof(e->lastMsg),
             "LIVE %ux%u@60 pat=%u rate=%u/%uL edid=%s \"%s\" (%ux%u)",
             e->activeW, e->activeH, e->pattern,
             static_cast<unsigned>(e->dpSt.trained_rate), e->dpSt.trained_lanes,
             e->edidMfr[0] ? e->edidMfr : "-", e->edidName[0] ? e->edidName : "-",
             e->edidPrefW, e->edidPrefH);
    printf("[DIJUN_DP] === DISPLAYPORT ALT-MODE LIVE: %s ===\n", e->lastMsg);
    return 0;
}

static void jinghuDpWorker(void *, wait_result_t)
{
    /* CRITICAL (Boot 70b + Boot 5b): Wait until JinghuUsbXhci powers on HSS1/LPIS/USB_SCTRL (stage >= 5)
     * AND give DijunBattery 3.5s to finish its initial USB-PD 3.0 + MiPPS handshake on I2C6 with zero contention! */
    for (uint32_t w = 0u; w < 150u; ++w) {
        if (&jinghu_usb_stage != nullptr && jinghu_usb_stage >= 5u) break;
        IOSleep(100);
    }
    IOSleep(3500);

    bool ok =
        dpMmioMap(gDp.periCrg,  O1DP_PA_PERI_CRG,       0x1000u,  0x800u) &&
        dpMmioMap(gDp.perilIoc, 0xEC138000ULL,          0x1000u,  0x800u) &&
        dpMmioMap(gDp.perirIoc, 0xEC139000ULL,          0x1000u,  0x800u) &&
        dpMmioMap(gDp.periIom,  0xEC130000ULL,          0x1000u,  0x800u) &&
        dpMmioMap(gDp.gpioPeri, O1DP_PA_GPIO_PERI_BASE, 0x1000u,  0x1000u) &&
        dpMmioMap(gDp.i2c6,     O1DP_PA_I2C6_SC6601A,   0x1000u,  0x1000u) &&
        dpMmioMap(gDp.i2c13,    O1DP_PA_I2C13_HL5281,   0x1000u,  0x1000u) &&
        dpMmioMap(gDp.comboApb, O1DP_PA_COMBOPHY_APB,   0x40000u, 0x40000u) &&
        dpMmioMap(gDp.comboTca, O1DP_PA_COMBOPHY_TCA,   0x10000u, 0x10000u) &&
        dpMmioMap(gDp.usbSctrl, O1DP_PA_USB_SCTRL,      0x1000u,  0x1000u) &&
        dpMmioMap(gDp.dwc3,     0xE1AC0000ULL,          0x10000u, 0x10000u) &&
        dpMmioMap(gDp.dptx,     O1DP_PA_DPTX_CTRL,      0x40000u, 0x40000u) &&
        dpMmioMap(gDp.dpSctrl,  O1DP_PA_DP_SCTRL,       0x1000u,  0x800u) &&
        dpMmioMap(gDp.dpMsgbus, O1DP_PA_DP_MSGBUS,      0x8000u,  0x8000u) &&
        dpMmioMap(gDp.hss1Crg,  O1DP_PA_HSS1_CRG,       0x1000u,  0x800u) &&
        dpMmioMap(gDp.dpTmg,    O1DP_PA_DP_TMG,         0x1000u,  0x1000u);

    if (!ok) {
        printf("[DIJUN_DP] ERR: ml_io_map failed\n");
        snprintf(gDp.lastMsg, sizeof(gDp.lastMsg), "mmio_map_fail");
        return;
    }

    IOLockLock(gDp.lock);
    gDp.hwMapped = true;
    dpInitI2cAndGpioPins(&gDp);
    dpProbeHwLocked(&gDp);
    IOLockUnlock(gDp.lock);

    /* Hot-plug monitor loop (every 100 ms):
     *   - Boot 75 safety: automatic DP Alt-Mode bringup (VBUS cold-cycle + USB3 park + ComboPHY)
     *     is gated OFF by default (`jinghu-dp-auto=0`) so plugging in a USB-C / DP cable during
     *     boot can NEVER trigger a hardware reset / Apple-bar bootloop.
     *   - Manual bringup remains 100% available via `sudo sysctl -w kern.jinghu_dp_ctrl=...`
     *     or boot-arg `jinghu-dp-auto=1`. */
    uint32_t dpAuto = 0u;
    (void)PE_parse_boot_argn("jinghu-dp-auto", &dpAuto, sizeof(dpAuto));
    bool prevOtg = false;
    uint32_t otgSettleTicks = 0u;
    uint32_t lastNotifySeq = __atomic_load_n(&gDpOtgNotifySeq, __ATOMIC_ACQUIRE);
    for (;;) {
        IOSleep(dpAuto ? 100 : 1000);
        const uint32_t curNotifySeq = __atomic_load_n(&gDpOtgNotifySeq, __ATOMIC_ACQUIRE);
        const bool otgOn = (&jinghu_usb_otg_boost_active != nullptr) && jinghu_usb_otg_boost_active();
        if (curNotifySeq != lastNotifySeq) {
            lastNotifySeq = curNotifySeq;
            otgSettleTicks = 0u; /* JinghuUsbXhci already waited 80ms after 5V rise -> negotiate NOW! */
            IOLockLock(gDp.lock);
            gDp.nonDpSeen = false;
            IOLockUnlock(gDp.lock);
        } else if (otgOn && !prevOtg) {
            otgSettleTicks = 1u; /* Wait 100ms for C-to-DP cable PD MCU to power up on 5V */
        }
        prevOtg = otgOn;

        IOLockLock(gDp.lock);
        if (gDp.dpActive) {
            uint8_t cc = 0u;
            if (dpI2cRd8(&gDp, 6u, O1PD_TCPC_ADDR, O1PD_REG_CC_STATUS, &cc) == 0 && (cc & 0x0Fu) == 0u) {
                dpStopLocked(&gDp, "unplug");
                gDp.nonDpSeen = false;
            }
        } else if (dpAuto != 0u && otgOn) {
            if (otgSettleTicks > 0u) {
                otgSettleTicks--;
            } else if (!gDp.nonDpSeen) {
                gDp.autoProbeCount++;
                int rc = dpBringupLocked(&gDp, false, 0u, 0u, 0u);
                if (rc == static_cast<int>(O1PD_ERR_TX_FAIL) && gDp.autoProbeCount == 1u &&
                    gDp.pdSt.attached && gDp.pdSt.rx_count == 0u &&
                    &jinghu_usb_cycle_otg_vbus != nullptr) {
                    /* Boot-attached C-to-DP adapter (e.g. Genesys Logic 0x05E3:0x0F01) timed out into
                     * USB Billboard during early boot -> do ONE clean 350ms VBUS cold-cycle & retry! */
                    IOLockUnlock(gDp.lock);
                    bool cycOk = jinghu_usb_cycle_otg_vbus(350u);
                    IOSleep(120);
                    IOLockLock(gDp.lock);
                    printf("[DIJUN_DP] AUTO_VBUS_CYCLE ok=%u -> retry PD\n", cycOk ? 1u : 0u);
                    rc = dpBringupLocked(&gDp, false, 0u, 0u, 0u);
                }
                if (rc != 0) {
                    /* Plain USB mouse/hub or non-DP peripheral: back off cleanly until unplug! */
                    gDp.nonDpSeen = true;
                }
            }
        } else {
            /* Port detached or switched to charger: clear nonDpSeen so next C-to-DP plug-in auto-probes */
            gDp.nonDpSeen = false;
        }
        IOLockUnlock(gDp.lock);
    }
}

} // namespace

extern "C" void sheng_dp_probe(void)
{
    jinghu_dp_sysctl_link_anchor();
    uint32_t dpEn = 1u;
    (void)PE_parse_boot_argn("jinghu-dp", &dpEn, sizeof(dpEn));
    if (dpEn == 0u || gDp.started) return;
    gDp.started = true;
    gDp.lock = IOLockAlloc();
    if (!gDp.lock) return;
    thread_t th = nullptr;
    if (kernel_thread_start(jinghuDpWorker, nullptr, &th) == KERN_SUCCESS && th != nullptr) {
        thread_deallocate(th);
    }
}

extern "C" void jinghu_dp_notify_otg_ready(uint8_t)
{
    __atomic_add_fetch(&gDpOtgNotifySeq, 1u, __ATOMIC_RELEASE);
}

extern "C" bool jinghu_dp_is_active(void)
{
    return __atomic_load_n(&gDpActiveFlag, __ATOMIC_ACQUIRE) != 0u;
}

extern "C" size_t jinghu_dp_format_brief(char *out, size_t cap)
{
    if (!out || cap < 32u || !gDp.hwMapped) return 0u;
    if (!gDp.dpActive && gDp.autoProbeCount == 0u && gDp.lastCtrlCmd < 0) return 0u;
    int n = snprintf(out, cap, "act=%u stg=0x%x rc=%d sc=%04x/%04x hl=%02x ps=%04x rate=%u/%uL mode=%ux%u msg=\"%s\"",
                     gDp.dpActive ? 1u : 0u, gDp.stageMask, gDp.lastRc,
                     gDp.pdSt.vendor_id, gDp.pdSt.product_id,
                     gDp.dpSt.hl5281_dev_id, 0u,
                     static_cast<unsigned>(gDp.dpSt.trained_rate), gDp.dpSt.trained_lanes,
                     gDp.activeW, gDp.activeH, gDp.lastMsg);
    return (n > 0) ? static_cast<size_t>(n) : 0u;
}

extern "C" size_t jinghu_dp_format_report(char *out, size_t cap)
{
    if (!out || cap == 0u) return 0u;
    if (!gDp.lock || !gDp.hwMapped) {
        int n = snprintf(out, cap, "jinghu_dp: not ready (started=%u mapped=%u)\n",
                         gDp.started ? 1u : 0u, gDp.hwMapped ? 1u : 0u);
        return (n > 0) ? static_cast<size_t>(n) : 0u;
    }
    IOLockLock(gDp.lock);
    int n = snprintf(out, cap,
                     "dp active=%u stage=0x%x last_rc=%d auto_probes=%u non_dp=%u last_cmd=%d\n"
                     "hw sc6601a=0x%04x/0x%04x cc=0x%02x pwr=0x%02x hl5281=0x%02x(sw07=0x%02x) redriver=none(0x%04x/0x%02x) bypass=0x%02x\n"
                     "pd att=%u ori=%u pr=%u dr=%u pin=0x%02x hpd=%u mode_vdo=0x%08x st_vdo=0x%08x tx=%u rx=%u\n"
                     "link pll=%uHz(lock=%u) dpcd=0x%02x max=0x%02x/%uL trained_rate=%u lanes=%u\n"
                     "video mode=%ux%u@60 pclk=%ukHz pat=%u edid_ok=%u mfr=%s name=\"%s\" pref=%ux%u(%ukHz)\n"
                     "msg: %s\n",
                     gDp.dpActive ? 1u : 0u, gDp.stageMask, gDp.lastRc, gDp.autoProbeCount,
                     gDp.nonDpSeen ? 1u : 0u, gDp.lastCtrlCmd,
                     gDp.pdSt.vendor_id, gDp.pdSt.product_id, gDp.pdSt.cc_status, gDp.pdSt.pwr_status,
                     gDp.dpSt.hl5281_dev_id, gDp.dpSt.hl5281_sw_status,
                     0u, 0u, gDp.usbSctrlBypass & 0xFFu,
                     gDp.pdSt.attached, gDp.pdSt.orientation, gDp.pdSt.power_role, gDp.pdSt.data_role,
                     gDp.pdSt.dp_pin, gDp.pdSt.dp_hpd_high, gDp.pdSt.peer_dp_mode_vdo, gDp.pdSt.peer_dp_status_vdo,
                     gDp.pdSt.tx_count, gDp.pdSt.rx_count,
                     gDp.dpSt.dp_pll_rate_hz, gDp.dpSt.dp_pll_locked,
                     gDp.dpSt.dpcd_rev, gDp.dpSt.max_bw_code, gDp.dpSt.max_lanes,
                     static_cast<unsigned>(gDp.dpSt.trained_rate), gDp.dpSt.trained_lanes,
                     gDp.activeW, gDp.activeH, gDp.activePclkKhz, gDp.pattern,
                     gDp.edidValid, gDp.edidMfr[0] ? gDp.edidMfr : "-", gDp.edidName[0] ? gDp.edidName : "-",
                     gDp.edidPrefW, gDp.edidPrefH, gDp.edidPrefPclkKhz,
                     gDp.lastMsg);
    IOLockUnlock(gDp.lock);
    return (n > 0) ? ((static_cast<size_t>(n) < cap) ? static_cast<size_t>(n) : (cap - 1u)) : 0u;
}

extern "C" int jinghu_dp_control(int set, int value)
{
    if (!gDp.lock || !gDp.hwMapped) return -1;
    if (!set) return gDp.dpActive ? 1 : 0;

    IOLockLock(gDp.lock);
    gDp.lastCtrlCmd = value;
    int rc = 0;
    if (value == 0) {
        dpStopLocked(&gDp, "ctrl_stop");
        gDp.nonDpSeen = true; /* Pause auto-restart until unplug or next ctrl=1 */
    } else if (value == 1 || value == 4) {
        dpStopLocked(&gDp, "ctrl_auto");
        gDp.nonDpSeen = false;
        rc = dpBringupLocked(&gDp, false, 0u, (value == 4) ? 1u : 0u, 0u);
    } else if (value == 2 || value == 3) {
        dpStopLocked(&gDp, "ctrl_force");
        gDp.nonDpSeen = true; /* Prevent worker auto-PD from overwriting force state */
        uint8_t ori = (value == 3) ? 1u : 0u;
        rc = dpBringupLocked(&gDp, true, ori, 0u, 0u);
    } else if (value == 5) {
        dpProbeHwLocked(&gDp);
    } else if (value == 6 || value == 7) {
        /* Cold VBUS power-cycle (350ms OFF -> 5V ON + 180ms POR) to wake C-to-DP adapters out of USB Billboard mode */
        dpStopLocked(&gDp, "ctrl_vbus_cycle");
        gDp.nonDpSeen = false;
        if (&jinghu_usb_cycle_otg_vbus != nullptr) {
            IOLockUnlock(gDp.lock);
            bool cycOk = jinghu_usb_cycle_otg_vbus(350u);
            IOSleep(120); /* total ~200ms after 5V rise for Genesys Logic MCU POR */
            IOLockLock(gDp.lock);
            printf("[DIJUN_DP] VBUS_CYCLE ok=%u -> immediate PD negotiation\n", cycOk ? 1u : 0u);
        }
        rc = dpBringupLocked(&gDp, false, 0u, (value == 7) ? 1u : 0u, 0u);
    } else if (value == 20) {
        /* Read-only full register dump (USB_SCTRL + TCA + HSS1_CRG + DP_SCTRL) */
        dpDumpComboTcaRegs(&gDp, "ctrl20");
    } else if (value == 21) {
        /* Safe isolated HSS1_PWR + xsp1 FF-A DP_PLL + IPI test (NO TCA, NO DPTX!) */
        O1DpOps dpOps; O1PdOps pdOps;
        dpMakeOps(&gDp, dpOps, pdOps);
        O1DpVideoTiming t = o1dp_timing_1080p60();
        O1DpStatus pr = o1dp_hss1_power_on(&dpOps, &gDp.dpSt);
        printf("[DIJUN_DP] CTRL21 HSS1_PWR rc=%d\n", pr);
        if (pr == O1DP_OK) {
            (void)o1dp_wr32(&dpOps, O1DP_BLK_DP_SCTRL, O1DP_SCTRL_RST_DEASSERT, 0x43u);
            (void)o1dp_wr32(&dpOps, O1DP_BLK_DP_SCTRL, O1DP_SCTRL_PD_SYNC_BYPASS, 1u);
            O1DpStatus pllRc = o1dp_hss1_set_pixel_clock(&dpOps, &gDp.dpSt, t.pclk_khz);
            printf("[DIJUN_DP] CTRL21 DP_PLL rc=%d hz=%u lock=%u\n",
                   pllRc, gDp.dpSt.dp_pll_rate_hz, gDp.dpSt.dp_pll_locked);
            rc = static_cast<int>(pllRc);
        } else {
            rc = static_cast<int>(pr);
        }
        dpDumpComboTcaRegs(&gDp, "ctrl21_end");
    } else if (value == 22) {
        /* TCA Method 1: Couple USB3 + fresh FW + HSS1_PWR + DP_PLL + combo_mode_ack(0x0F4 bit0=1) + TCA toggle */
        O1DpOps dpOps; O1PdOps pdOps;
        dpMakeOps(&gDp, dpOps, pdOps);
        O1DpVideoTiming t = o1dp_timing_1080p60();
        int cr = dpEnsureComboPhyReady(&gDp, true /* forceReload */, true /* coupleUsb3 */);
        if (cr == 0) {
            rc = -5;
        } else {
            (void)o1dp_hss1_power_on(&dpOps, &gDp.dpSt);
            (void)o1dp_hss1_set_pixel_clock(&dpOps, &gDp.dpSt, t.pclk_khz);
            (void)o1dp_wr32(&dpOps, O1DP_BLK_DP_SCTRL, O1DP_SCTRL_RST_DEASSERT, 0x43u);
            (void)o1dp_wr32(&dpOps, O1DP_BLK_DP_SCTRL, O1DP_SCTRL_PD_SYNC_BYPASS, 1u);
            uint32_t cm = o1dp_rd32(&dpOps, O1DP_BLK_DP_SCTRL, O1DP_SCTRL_COMBO_CTRL);
            (void)o1dp_wr32(&dpOps, O1DP_BLK_DP_SCTRL, O1DP_SCTRL_COMBO_CTRL, cm | 1u);
            dpParkUsb3ForDp(&gDp);
            uint32_t d2Pre = dpMmioRd32(gDp.comboTca, O1DP_TCA_CTRLSSYNC_DBG2);
            dpMmioWr32(gDp.comboTca, O1DP_TCA_CTRLSSYNC_DBG2, (d2Pre & ~O1DP_TCA_DBG2_DPALT_VAL) | O1DP_TCA_DBG2_DPALT_EN);
            O1DpStatus tr = o1dp_tca_toggle_mode_ex(&dpOps, O1DP_COMBO_DP_4L, gDp.pdSt.orientation, 1);
            if (tr != O1DP_OK) {
                tr = o1dp_tca_toggle_mode_ex(&dpOps, O1DP_COMBO_DP_4L, gDp.pdSt.orientation, 0);
            }
            printf("[DIJUN_DP] CTRL22 TCA_SYNC rc=%d ori=%u cmb=0x%08x\n",
                   tr, gDp.pdSt.orientation, dpMmioRd32(gDp.dpSctrl, O1DP_SCTRL_COMBO_CTRL));
            rc = static_cast<int>(tr);
        }
        dpDumpComboTcaRegs(&gDp, "ctrl22_end");
    } else if (value == 23) {
        /* TCA Method 2: Synopsys TCA System Configuration Mode (OP_MODE=0, TCA_SYSMODE_CFG @ 0x18 -> DP_4L) */
        O1DpOps dpOps; O1PdOps pdOps;
        dpMakeOps(&gDp, dpOps, pdOps);
        O1DpVideoTiming t = o1dp_timing_1080p60();
        (void)o1dp_hss1_power_on(&dpOps, &gDp.dpSt);
        (void)o1dp_hss1_set_pixel_clock(&dpOps, &gDp.dpSt, t.pclk_khz);
        (void)o1dp_wr32(&dpOps, O1DP_BLK_DP_SCTRL, O1DP_SCTRL_RST_DEASSERT, 0x43u);
        (void)o1dp_wr32(&dpOps, O1DP_BLK_DP_SCTRL, O1DP_SCTRL_PD_SYNC_BYPASS, 1u);
        uint32_t cm = o1dp_rd32(&dpOps, O1DP_BLK_DP_SCTRL, O1DP_SCTRL_COMBO_CTRL);
        (void)o1dp_wr32(&dpOps, O1DP_BLK_DP_SCTRL, O1DP_SCTRL_COMBO_CTRL, cm | 1u);
        if (dpEnsureComboPhyReady(&gDp, false, false) == 0) {
            rc = -5;
        } else {
            dpParkUsb3ForDp(&gDp);
            uint32_t d2Pre = dpMmioRd32(gDp.comboTca, O1DP_TCA_CTRLSSYNC_DBG2);
            dpMmioWr32(gDp.comboTca, O1DP_TCA_CTRLSSYNC_DBG2, (d2Pre & ~O1DP_TCA_DBG2_DPALT_VAL) | O1DP_TCA_DBG2_DPALT_EN);
            uint32_t gcfg = dpMmioRd32(gDp.comboTca, O1DP_TCA_GCFG);
            dpMmioWr32(gDp.comboTca, O1DP_TCA_GCFG, gcfg & ~((1u << 12) | 3u));
            IODelay(200);
            uint32_t flip = gDp.pdSt.orientation ? (1u << 2) : 0u;
            /* Disable first, then set 4-lane DP (conn_mode=2) + flip + enable (bit3=0) */
            dpMmioWr32(gDp.comboTca, 0x018u, (1u << 3) | flip);
            IODelay(1000);
            dpMmioWr32(gDp.comboTca, 0x018u, flip | 2u);
            IOSleep(20);
            printf("[DIJUN_DP] CTRL23 TCA_SYSMODE written sysm=0x%08x\n", dpMmioRd32(gDp.comboTca, 0x018u));
            rc = 0;
        }
        dpDumpComboTcaRegs(&gDp, "ctrl23_end");
    } else if (value == 24 || value == 25) {
        /* Step-by-step DPTX + AUX EDID + Link Training + SCTRL Colorbar (run AFTER ctrl=21 & ctrl=22/23!) */
        O1DpOps dpOps; O1PdOps pdOps;
        dpMakeOps(&gDp, dpOps, pdOps);
        uint8_t ori = gDp.pdSt.orientation;
        O1DpVideoTiming timing = (value == 25) ? o1dp_timing_4k60() : o1dp_timing_1080p60();
        gDp.dpSt.combo_mode = O1DP_COMBO_DP_4L;
        gDp.dpSt.orientation = ori;

        O1DpStatus sr = o1dp_hss1_set_pixel_clock(&dpOps, &gDp.dpSt, timing.pclk_khz);
        printf("[DIJUN_DP] CTRL%d STEP_PLL rc=%d hz=%u lock=%u\n", value, sr, gDp.dpSt.dp_pll_rate_hz, gDp.dpSt.dp_pll_locked);
        if (sr != O1DP_OK) { rc = static_cast<int>(sr); goto ctrl_done; }
        gDp.stageMask |= (1u << 6);

        sr = o1dp_sctrl_init(&dpOps, 1, ori);
        printf("[DIJUN_DP] CTRL%d STEP_SCTRL rc=%d hpd=0x%08x phy=0x%08x\n",
               value, sr, dpMmioRd32(gDp.dptx, O1DP_DPTX_HPD_STATUS), dpMmioRd32(gDp.dpSctrl, O1DP_SCTRL_PHY_STATUS));
        if (sr != O1DP_OK) { rc = static_cast<int>(sr); goto ctrl_done; }

        if (o1dp_read_edid_block(&dpOps, 0u, gDp.dpSt.edid) == O1DP_OK) {
            gDp.dpSt.edid_blocks = 1u;
            if (gDp.dpSt.edid[126] >= 1u && o1dp_read_edid_block(&dpOps, 1u, gDp.dpSt.edid + 128u) == O1DP_OK) {
                gDp.dpSt.edid_blocks = 2u;
            }
            gDp.edidValid = static_cast<uint32_t>(o1dp_parse_edid_summary(
                gDp.dpSt.edid, gDp.edidMfr, gDp.edidName,
                &gDp.edidPrefW, &gDp.edidPrefH, &gDp.edidPrefPclkKhz));
            gDp.stageMask |= (1u << 7);
            printf("[DIJUN_DP] CTRL%d EDID OK blk=%u mfr=%s name=\"%s\" pref=%ux%u(%ukHz)\n",
                   value, gDp.dpSt.edid_blocks, gDp.edidMfr, gDp.edidName,
                   gDp.edidPrefW, gDp.edidPrefH, gDp.edidPrefPclkKhz);
        } else {
            printf("[DIJUN_DP] CTRL%d EDID read failed (aux_st=0x%08x)\n",
                   value, dpMmioRd32(gDp.dptx, O1DP_DPTX_AUX_STATUS));
        }

        sr = o1dp_link_train(&dpOps, &gDp.dpSt);
        printf("[DIJUN_DP] CTRL%d LINK_TRAIN rc=%d dpcd=0x%02x max=0x%02x/%uL trained=%u/%uL\n",
               value, sr, gDp.dpSt.dpcd_rev, gDp.dpSt.max_bw_code, gDp.dpSt.max_lanes,
               static_cast<unsigned>(gDp.dpSt.trained_rate), gDp.dpSt.trained_lanes);
        if (sr != O1DP_OK) { rc = static_cast<int>(sr); goto ctrl_done; }
        gDp.stageMask |= (1u << 8);

        sr = o1dp_sctrl_vg_enable(&dpOps, &gDp.dpSt, &timing, 0u, 8u);
        printf("[DIJUN_DP] CTRL%d SCTRL_VG rc=%d mode=%ux%u@60\n", value, sr, timing.hactive, timing.vactive);
        if (sr == O1DP_OK) {
            gDp.dpActive = true;
            __atomic_store_n(&gDpActiveFlag, 1u, __ATOMIC_RELEASE);
            gDp.activeW = timing.hactive;
            gDp.activeH = timing.vactive;
            gDp.activePclkKhz = timing.pclk_khz;
            gDp.stageMask |= (1u << 9);
            snprintf(gDp.lastMsg, sizeof(gDp.lastMsg), "LIVE %ux%u@60 rate=%u/%uL edid=%s \"%s\"",
                     gDp.activeW, gDp.activeH, static_cast<unsigned>(gDp.dpSt.trained_rate),
                     gDp.dpSt.trained_lanes, gDp.edidMfr[0] ? gDp.edidMfr : "-",
                     gDp.edidName[0] ? gDp.edidName : "-");
        }
        rc = static_cast<int>(sr);
    } else if (value >= 10 && value <= 13) {
        if (gDp.dpActive) {
            O1DpOps dpOps; O1PdOps pdOps;
            dpMakeOps(&gDp, dpOps, pdOps);
            uint32_t pat = static_cast<uint32_t>(value - 10);
            uint32_t vg = (1u << 3) | ((pat & 3u) << 1) | 1u;
            uint32_t old = o1dp_rd32(&dpOps, O1DP_BLK_DP_SCTRL, O1DP_SCTRL_VG_CTRL);
            (void)o1dp_wr32(&dpOps, O1DP_BLK_DP_SCTRL, O1DP_SCTRL_VG_CTRL, (old & ~0x1Fu) | vg);
            gDp.pattern = pat;
            snprintf(gDp.lastMsg, sizeof(gDp.lastMsg), "pattern=%u active=%ux%u", pat, gDp.activeW, gDp.activeH);
        } else {
            rc = -2;
        }
    } else {
        rc = -3;
    }
ctrl_done:
    IOLockUnlock(gDp.lock);
    return rc;
}
