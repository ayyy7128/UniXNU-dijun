// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * JinghuUsbXhci.cpp — Xiaomi Pad 7 Ultra (jinghu / O80 / XRING O1)
 * Native macOS 27.3 (26C5035r) USB-C Host Driver via AppleUSBXHCI.
 *
 * Hardware bring-up matches O1AcpiDxe.c (100% verified on XRING O1 reference hardware):
 *   - HSS1_CRG @ 0xE1A83000 (< 0x800 PRJ-060 safe)
 *   - LPIS_ACTRL @ 0xE1508000 (USB bus idle exit)
 *   - USB_SCTRL @ 0xE1890000 (XHC BME, HS PHY, USB2-only ComboPHY bypass, ACPU IRQ unmask)
 *   - I2C12 @ 0xEC10C000 -> PTN3222 @ 0x4F + GPIO5[9] reset
 *   - I2C6 @ 0xEC106000 -> SC660X TCPC @ 0x62 (VBUS-collision protected: ONLY drives
 *     5V OTG boost on GPIO7[14] / PAD_GPIO_230 when external VBUS is NOT present!)
 *   - DWC3 @ 0xE1AC0000 (64 KiB; xHCI window 0x0000..0x7FFF, GCTL.PRTCAPDIR=HOST)
 *   - GIC SPI 48 -> IRQ 80 (48 + 32) via armcpu_spi_attach()
 *   - Non-coherent XRING O1 USB DMA: overrides AppleUSBHostController::createIOBuffer()
 *     to force kIOMapWriteCombineCache (Normal Non-Cacheable Inner-Shareable) on every
 *     xHCI ring and I/O buffer, eliminating cache-coherency stalls!
 */

#include "OriginalUsbXhciABI.h"

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOFilterInterruptEventSource.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <kern/thread.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSIterator.h>
#include <libkern/c++/OSMetaClass.h>
#include <mach/kmod.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

extern kmod_info_t g_kernel_kmod_info;

extern "C" {
int printf(const char *fmt, ...);
void jinghu_i2c6_lock(void);
void jinghu_i2c6_unlock(void);
void jinghu_battery_kick_poll(void) __attribute__((weak_import));
void jinghu_cp_set_otg_mode(bool otgOn) __attribute__((weak_import));
void jinghu_usb_set_vbusp_gpio(bool isolateBuck);
bool jinghu_usb_get_vbusp_gpio(void);
void kprintf(const char *fmt, ...);
vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
void flush_dcache64(addr64_t addr, unsigned count, int phys);
boolean_t pmap_valid_address(addr64_t addr);
vm_offset_t phystokv(addr64_t pa);
addr64_t kvtophys(vm_offset_t va);
unsigned int pmap_cache_attributes(ppnum_t pn);
void pmap_set_cache_attributes(ppnum_t pn, unsigned int cacheattr);
int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *);
int armcpu_spi_mask(uint32_t, bool);
void jinghu_usb_xhci_static_init(void) __asm__("__GLOBAL__sub_I_DijunUsbXhci.cpp");

volatile uint32_t jinghu_usb_stage = 0;
volatile uint32_t jinghu_usb_irqs = 0;
volatile uint32_t jinghu_usb_ports = 0;
volatile uint32_t jinghu_usb_devs = 0;
volatile uint32_t jinghu_usb_portsc1 = 0;
volatile uint32_t jinghu_usb_portsc2 = 0;
volatile uint32_t jinghu_usb_vbus_ext = 0;
volatile uint32_t jinghu_usb_db_calls = 0;
volatile uint32_t jinghu_usb_direct_db_calls = 0;
volatile uint32_t jinghu_usb_trb_rewrites = 0;
volatile uint32_t jinghu_usb_nc_pages = 0;
}

namespace {

constexpr uint64_t kHss1CrgPa      = 0xE1A83000ULL;
constexpr uint64_t kLpisActrlPa    = 0xE1508000ULL;
constexpr uint64_t kUsbSctrlPa     = 0xE1890000ULL;
constexpr uint64_t kDwc3Pa         = 0xE1AC0000ULL;
constexpr uint64_t kPeriCrgPa      = 0xEC001000ULL;
constexpr uint64_t kPeriIomPa      = 0xEC130000ULL;
constexpr uint64_t kPerilIocPa     = 0xEC138000ULL;
constexpr uint64_t kCsiIocPa       = 0xE6603000ULL;
constexpr uint64_t kGpio5PagePa    = 0xEC128000ULL; /* GPIO5=+0x100, GPIO6=+0x180, GPIO7=+0x200 */
constexpr uint64_t kI2c6Pa         = 0xEC106000ULL;
constexpr uint64_t kI2c12Pa        = 0xEC10C000ULL;
constexpr uint64_t kI2c13Pa        = 0xEC10D000ULL;
constexpr uint32_t kDwc3Irq        = 48u + 32u;     /* GIC SPI 48 -> IRQ 80 */

constexpr uint32_t kHss1Clkgt0W1s  = 0x0000u;
constexpr uint32_t kHss1Clkgt2W1s  = 0x0010u;
constexpr uint32_t kHss1Rst0W1s    = 0x0020u;
constexpr uint32_t kHss1Rst0W1c    = 0x0024u;
constexpr uint32_t kHss1Rst0Ro     = 0x0028u;
constexpr uint32_t kHss1Clkgt0Usb  = 0x1C001FC0u;
constexpr uint32_t kHss1Clkgt2Usb  = 0x00000006u;
constexpr uint32_t kHss1Rst0Apb    = 0x00003E00u;
constexpr uint32_t kHss1Rst0Vcc    = 0x00004000u;
constexpr uint32_t kHss1Rst0All    = 0x00007E00u;

constexpr uint32_t kLpisUsbReq     = 0x04C0u;
constexpr uint32_t kLpisUsbIdle    = 0x04C4u;
constexpr uint32_t kLpisUsbIdleMsk = 0x00000104u;
constexpr uint32_t kLpisUsbIdleReq = 0x00040000u;

constexpr uint32_t kUsbsVersion    = 0x0000u;
constexpr uint32_t kUsbsPipePclk   = 0x000Cu;
constexpr uint32_t kUsbsVbusCcSel  = 0x0040u;
constexpr uint32_t kUsbsStarFixDis = 0x004Cu;
constexpr uint32_t kUsbsHostMisEn  = 0x0070u;
constexpr uint32_t kUsbsIntrMask   = 0x00BCu;
constexpr uint32_t kUsbsCtrlRstW1s = 0x00C0u;
constexpr uint32_t kUsbsCtrlRstW1c = 0x00C4u;
constexpr uint32_t kUsbsCtrlRstRo  = 0x00C8u;
constexpr uint32_t kUsbsPllCpbias  = 0x010Cu;
constexpr uint32_t kUsbsEusbSoftEn = 0x0138u;
constexpr uint32_t kUsbsTestIddq   = 0x0150u;
constexpr uint32_t kUsbsEusbRstW1c = 0x0170u;
constexpr uint32_t kUsbsUtmiClkFrc = 0x0184u;
constexpr uint32_t kUsbsPhyTestMd  = 0x0224u;
constexpr uint32_t kUsbsComboByp   = 0x02BCu;

constexpr uint32_t kDwc3Gctl       = 0xC110u;
constexpr uint32_t kDwc3Gsts       = 0xC118u;
constexpr uint32_t kDwc3Guctl1     = 0xC11Cu;
constexpr uint32_t kDwc3Gsnpsid    = 0xC120u;
constexpr uint32_t kDwc3Guctl      = 0xC12Cu;
constexpr uint32_t kDwc3Gbmuctl    = 0xC164u;
constexpr uint32_t kDwc3Gusb2Phy0  = 0xC200u;
constexpr uint32_t kDwc3Gusb3Pipe0 = 0xC2C0u;

constexpr uint32_t kPeriCrgClk1W1s = 0x0010u;
constexpr uint32_t kPeriCrgClk1Ro  = 0x0018u;
constexpr uint32_t kPeriCrgClk2W1s = 0x0020u;
constexpr uint32_t kPeriCrgClk2Ro  = 0x0028u;
constexpr uint32_t kPeriCrgRst1W1s = 0x0110u;
constexpr uint32_t kPeriCrgRst1Ro  = 0x0118u;
constexpr uint32_t kPeriCrgRst2W1s = 0x0120u;
constexpr uint32_t kPeriCrgRst2Ro  = 0x0128u;
constexpr uint32_t kPeriCrgI2c6Bit = 0x00000040u;
constexpr uint32_t kPeriCrgI2c12Bit= 0x00001000u;
constexpr uint32_t kPeriCrgI2c13Bit= 0x00002000u;

constexpr uint32_t kI2cCon         = 0x00u;
constexpr uint32_t kI2cTar         = 0x04u;
constexpr uint32_t kI2cDataCmd     = 0x10u;
constexpr uint32_t kI2cFsHcnt      = 0x1Cu;
constexpr uint32_t kI2cFsLcnt      = 0x20u;
constexpr uint32_t kI2cIntrMask    = 0x30u;
constexpr uint32_t kI2cRawIntr     = 0x34u;
constexpr uint32_t kI2cClrIntr     = 0x40u;
constexpr uint32_t kI2cClrAbrt     = 0x54u;
constexpr uint32_t kI2cEnable      = 0x6Cu;
constexpr uint32_t kI2cStatus      = 0x70u;
constexpr uint32_t kI2cRxflr       = 0x78u;
constexpr uint32_t kI2cEnableStat  = 0x9Cu;

constexpr uint8_t  kSc660xAddr     = 0x62u;
constexpr uint8_t  kHl7603Addr     = 0x77u;
constexpr uint8_t  kPtn3222Addr    = 0x4Fu;
constexpr uint8_t  kHl5281Addr     = 0x42u;
constexpr uint8_t  kTcpcVidL       = 0x00u;
constexpr uint8_t  kTcpcAlertL     = 0x10u;
constexpr uint8_t  kTcpcAlertH     = 0x11u;
constexpr uint8_t  kTcpcAlertMaskL = 0x12u;
constexpr uint8_t  kTcpcAlertMaskH = 0x13u;
constexpr uint8_t  kTcpcPwrMask    = 0x14u;
constexpr uint8_t  kTcpcFltMask    = 0x15u;
constexpr uint8_t  kTcpcCtrl       = 0x19u;
constexpr uint8_t  kTcpcRoleCtrl   = 0x1Au;
constexpr uint8_t  kTcpcCcStat     = 0x1Du;
constexpr uint8_t  kTcpcPowerStat  = 0x1Eu;
constexpr uint8_t  kTcpcFltStat    = 0x1Fu;
constexpr uint8_t  kTcpcCommand    = 0x23u;
constexpr uint8_t  kTcpcMsgHdr     = 0x2Eu;
constexpr uint8_t  kTcpcRxDetect   = 0x2Fu;
constexpr uint8_t  kTcpcScMsgHdrL  = 0x52u;
constexpr uint8_t  kTcpcScMsgHdrH  = 0x53u;
constexpr uint8_t  kTcpcScIntStat  = 0x98u;
constexpr uint8_t  kTcpcScIntMask1 = 0x99u;
constexpr uint8_t  kTcpcScIntMask2 = 0x9Au;
constexpr uint8_t  kTcpcScAnaCtrl1 = 0xA2u;
constexpr uint8_t  kTcpcScAnaCtrl2 = 0xA3u;
constexpr uint8_t  kTcpcScPrivE7   = 0xE7u;
constexpr uint8_t  kTcpcScPrivEc   = 0xECu;

constexpr uint32_t kGpioDdr        = 0x04u;
constexpr uint32_t kGpioDr0        = 0x08u;
constexpr uint32_t kGpioDr1        = 0x0Cu;
constexpr uint32_t kGpioExt        = 0x50u;

static inline void barrier() { __asm__ volatile("dsb sy" ::: "memory"); }
static inline uint32_t rd32(volatile uint32_t *base, uint32_t off) {
    uint32_t v = base[off / 4u];
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}
static inline void wr32(volatile uint32_t *base, uint32_t off, uint32_t val) {
    __asm__ volatile("dsb st" ::: "memory");
    base[off / 4u] = val;
    barrier();
}

static void gpioSetOut(volatile uint32_t *base, uint32_t pin, bool high) {
    wr32(base, kGpioDdr, rd32(base, kGpioDdr) | (1u << pin));
    if (pin < 16u) {
        wr32(base, kGpioDr0, (1u << (pin + 16u)) | (high ? (1u << pin) : 0u));
    } else {
        uint32_t b = pin - 16u;
        wr32(base, kGpioDr1, (1u << (b + 16u)) | (high ? (1u << b) : 0u));
    }
}

static void iocUpdate(volatile uint32_t *base, uint32_t off, uint32_t mask, uint32_t val) {
    uint32_t r = rd32(base, off);
    r = (r & ~mask) | (val & mask);
    wr32(base, off, r);
}

static bool i2cEnsureClk(volatile uint32_t *periCrg, uint32_t bit) {
    if ((rd32(periCrg, kPeriCrgClk1Ro) & bit) == 0u) wr32(periCrg, kPeriCrgClk1W1s, bit);
    if ((rd32(periCrg, kPeriCrgClk2Ro) & bit) == 0u) wr32(periCrg, kPeriCrgClk2W1s, bit);
    if ((rd32(periCrg, kPeriCrgRst1Ro) & bit) == 0u) wr32(periCrg, kPeriCrgRst1W1s, bit);
    if ((rd32(periCrg, kPeriCrgRst2Ro) & bit) == 0u) wr32(periCrg, kPeriCrgRst2W1s, bit);
    IODelay(200);
    uint32_t all = rd32(periCrg, kPeriCrgClk1Ro) & rd32(periCrg, kPeriCrgClk2Ro) &
                   rd32(periCrg, kPeriCrgRst1Ro) & rd32(periCrg, kPeriCrgRst2Ro);
    return (all & bit) != 0u;
}

static bool i2cSetEnable(volatile uint32_t *i2c, bool en) {
    wr32(i2c, kI2cEnable, en ? 1u : 0u);
    for (unsigned p = 0; p < 200u; ++p) {
        if ((rd32(i2c, kI2cEnableStat) & 1u) == (en ? 1u : 0u)) return true;
        IODelay(10);
    }
    return false;
}

static bool i2cPrepare(volatile uint32_t *i2c, uint8_t addr7, uint32_t hcnt, uint32_t lcnt) {
    for (unsigned p = 0; p < 500u; ++p) {
        if ((rd32(i2c, kI2cStatus) & 0x21u) == 0u) break;
        IODelay(10);
    }
    if (!i2cSetEnable(i2c, false)) return false;
    wr32(i2c, kI2cIntrMask, 0u);
    wr32(i2c, kI2cCon, 0x65u);
    if (hcnt && lcnt) {
        wr32(i2c, kI2cFsHcnt, hcnt);
        wr32(i2c, kI2cFsLcnt, lcnt);
    }
    wr32(i2c, kI2cTar, addr7);
    (void)rd32(i2c, kI2cClrIntr);
    if (!i2cSetEnable(i2c, true)) return false;
    for (unsigned p = 0; p < 64u && rd32(i2c, kI2cRxflr) != 0u; ++p) {
        (void)rd32(i2c, kI2cDataCmd);
    }
    return true;
}

static bool i2cWrite8(volatile uint32_t *i2c, uint8_t addr7, uint8_t reg, uint8_t val, uint32_t hcnt, uint32_t lcnt) {
    if (!i2cPrepare(i2c, addr7, hcnt, lcnt)) return false;
    wr32(i2c, kI2cDataCmd, reg);
    wr32(i2c, kI2cDataCmd, static_cast<uint32_t>(val) | 0x200u);
    bool aborted = false;
    unsigned p = 0;
    for (; p < 2000u; ++p) {
        uint32_t raw = rd32(i2c, kI2cRawIntr);
        if (raw & (1u << 6)) {
            (void)rd32(i2c, kI2cClrAbrt);
            aborted = true;
            break;
        }
        uint32_t st = rd32(i2c, kI2cStatus);
        if ((raw & (1u << 9)) && (st & (1u << 2)) && !(st & (1u << 5))) break;
        IODelay(10);
    }
    (void)rd32(i2c, kI2cClrIntr);
    (void)i2cSetEnable(i2c, false);
    return !aborted && p < 2000u;
}

static bool i2cReadBytes(volatile uint32_t *i2c, uint8_t addr7, uint8_t reg, uint8_t *out, unsigned len,
                         uint32_t hcnt = 90u, uint32_t lcnt = 160u) {
    if (!out || len == 0u || len > 8u) return false;
    if (!i2cPrepare(i2c, addr7, hcnt, lcnt)) return false;
    wr32(i2c, kI2cDataCmd, reg);
    unsigned tx = 0, rx = 0;
    bool aborted = false;
    for (unsigned p = 0; rx < len && p < 2000u; ++p) {
        if (rd32(i2c, kI2cRawIntr) & (1u << 6)) {
            (void)rd32(i2c, kI2cClrAbrt);
            aborted = true;
            break;
        }
        while (tx < len) {
            uint32_t cmd = 0x100u;
            if (tx == 0u) cmd |= 0x400u;
            if (tx + 1u == len) cmd |= 0x200u;
            wr32(i2c, kI2cDataCmd, cmd);
            ++tx;
        }
        while (rx < len && (rd32(i2c, kI2cStatus) & (1u << 3))) {
            out[rx++] = static_cast<uint8_t>(rd32(i2c, kI2cDataCmd) & 0xFFu);
        }
        if (rx < len) IODelay(10);
    }
    bool ok = false;
    if (!aborted && rx == len) {
        for (unsigned p = 0; p < 1000u; ++p) {
            uint32_t raw = rd32(i2c, kI2cRawIntr);
            if (raw & (1u << 6)) {
                (void)rd32(i2c, kI2cClrAbrt);
                break;
            }
            if ((raw & (1u << 9)) && !(rd32(i2c, kI2cStatus) & (1u << 5))) {
                ok = true;
                break;
            }
            IODelay(10);
        }
    }
    (void)rd32(i2c, kI2cClrIntr);
    (void)i2cSetEnable(i2c, false);
    return ok;
}

static volatile uint32_t *gXhciRegs = nullptr;
static volatile uint32_t *gI2c6 = nullptr;
static volatile uint32_t *gI2c12 = nullptr;
static volatile uint32_t *gGpio6 = nullptr;
static volatile uint32_t *gGpio7 = nullptr;
static volatile uint32_t *gCsiIoc = nullptr;
static volatile uint32_t *gPeriIom = nullptr;
static volatile bool gTcpcOk = false;
static volatile bool gPtnOk = false;
static volatile bool gOtgBoostOn = false;
static volatile uint32_t gOtgCycleBusy = 0u;
static bool gQuirk4Done = false;
static bool gDrpArmed = false;
extern "C" void jinghu_dp_notify_otg_ready(uint8_t orient) __attribute__((weak_import));
extern "C" bool jinghu_usb_otg_boost_active(void) { return __atomic_load_n(&gOtgBoostOn, __ATOMIC_ACQUIRE); }
extern "C" void jinghu_usb_set_vbusp_gpio(bool isolateBuck) {
    if (!gGpio6) return;
    if (gCsiIoc && gPeriIom) {
        iocUpdate(gCsiIoc,  0x0088u, 0xFFu, 0x20u);
        iocUpdate(gPeriIom, 0x01A4u, 0x7u,  0u);
    }
    gpioSetOut(gGpio6, 29u, isolateBuck);
}
extern "C" bool jinghu_usb_get_vbusp_gpio(void) {
    if (!gGpio6) return false;
    /* XRING DW-GPIO bank6 pin 29: DDR @ 0x04 bit29, DR1 @ 0x0C bit13 (29-16), EXT_PORT @ 0x50 bit29.
     * Require output mode + DR1 HIGH + physical pin EXT_PORT HIGH before allowing >12.5V PD! */
    const uint32_t ddr = rd32(gGpio6, kGpioDdr);
    const uint32_t dr1 = rd32(gGpio6, kGpioDr1);
    const uint32_t ext = rd32(gGpio6, kGpioExt);
    const bool outHigh = ((ddr >> 29u) & 1u) != 0u && ((dr1 >> 13u) & 1u) != 0u;
    const bool pinHigh = ((ext >> 29u) & 1u) != 0u;
    if (outHigh && !pinHigh) {
        printf("[JINGHU_USB] WARN vbusp_gpio mismatch ddr=0x%08x dr1=0x%08x ext=0x%08x\n", ddr, dr1, ext);
    }
    return outHigh && pinHigh;
}
static volatile bool gHostActive = false;
static volatile uint64_t gLastDbAbs = 0;
static bool gUsbStarted = false;
static uint32_t gCapLen = 0x20u;
static uint32_t gDbOff = 0x2000u;
static uint32_t gRtsOff = 0x0440u;
static uint32_t gFakeRtsOff = 0x0440u;
static uint32_t gCtxSize = 32u;
static thread_t volatile gDbHookThread = nullptr;
static volatile uintptr_t gXhciVaBase = 0u;
static volatile uint64_t gCrcrPa = 0ULL;
static volatile uint64_t gCmdRingHead = 0ULL;
static volatile uint64_t gDcbaapPa = 0ULL;
static volatile uint64_t gErstba0Pa = 0ULL;
static volatile uint64_t gErdp0Pa = 0ULL;
static volatile uint64_t gEvRing0Base = 0ULL;
static volatile vm_offset_t gEvRing0Kv = 0u;
static volatile uint32_t gEvRing0Size = 0u;
static volatile vm_offset_t gDcbaapKv = 0u;
static volatile uint32_t gFastDbHits = 0u;
static volatile uint32_t gSlowDbHits = 0u;
static uint64_t gEpHintPage[32] = {};
static uint32_t gEpHintIdx[32] = {};
static volatile uint32_t gLogged64Mask = 0u;
struct RecentDmaBuf {
    uint64_t pa;
    uint32_t len;
};
static constexpr uint32_t kRecentDmaMax = 32u;
static RecentDmaBuf gRecentDmaBufs[kRecentDmaMax] = {};
static volatile uint32_t gRecentDmaHead = 0u;
static constexpr uint32_t kEpBufSlots = 16u;
static RecentDmaBuf gEpDmaBufs[32][kEpBufSlots] = {};
static volatile uint32_t gEpDmaHead[32] = {};

/* Lock-free cache of recently kvtophys-verified 16 KiB pages (safe in IRQ!) */
static constexpr uint32_t kValidPageCacheSize = 32u;
static volatile uint64_t gValidPagePa[kValidPageCacheSize] = {};
static volatile vm_offset_t gValidPageKv[kValidPageCacheSize] = {};
static volatile uint32_t gValidPageWr = 0u;

static inline void cacheValidPage(uint64_t pa, vm_offset_t kv) {
    uint64_t pg = pa & ~0x3FFFULL;
    if (!pg || !kv) return;
    for (uint32_t i = 0u; i < kValidPageCacheSize; ++i) {
        if (__atomic_load_n(&gValidPagePa[i], __ATOMIC_RELAXED) == pg) return;
    }
    uint32_t slot = __atomic_fetch_add(&gValidPageWr, 1u, __ATOMIC_RELAXED) & (kValidPageCacheSize - 1u);
    __atomic_store_n(&gValidPageKv[slot], kv & ~0x3FFFULL, __ATOMIC_RELEASE);
    __atomic_store_n(&gValidPagePa[slot], pg, __ATOMIC_RELEASE);
}

static inline vm_offset_t lookupValidPageKvFast(uint64_t pa) {
    uint64_t pg = pa & ~0x3FFFULL;
    if (!pg) return 0u;
    for (uint32_t i = 0u; i < kValidPageCacheSize; ++i) {
        if (__atomic_load_n(&gValidPagePa[i], __ATOMIC_ACQUIRE) == pg) {
            vm_offset_t baseKv = __atomic_load_n(&gValidPageKv[i], __ATOMIC_ACQUIRE);
            if (baseKv) return baseKv + (pa & 0x3FFFULL);
        }
    }
    return 0u;
}

static inline void recordEpDmaBuf(uint32_t dci, uint64_t pa, uint32_t len) {
    if (dci >= 32u || !pa || !len || len > 0x20000u) return;
    for (uint32_t k = 0u; k < kEpBufSlots; ++k) {
        if (gEpDmaBufs[dci][k].pa == pa && gEpDmaBufs[dci][k].len == len) return;
    }
    uint32_t slot = __atomic_fetch_add(&gEpDmaHead[dci], 1u, __ATOMIC_RELAXED) & (kEpBufSlots - 1u);
    gEpDmaBufs[dci][slot].pa = pa;
    gEpDmaBufs[dci][slot].len = len;
}

static inline void recordRecentDmaBuf(uint64_t pa, uint32_t len) {
    if (!pa || !len || len > 0x20000u) return;
    /* Deduplicate against last 4 slots to avoid filling ring with same interrupt IN buffer */
    uint32_t head = __atomic_load_n(&gRecentDmaHead, __ATOMIC_RELAXED);
    for (uint32_t k = 1u; k <= 4u; ++k) {
        uint32_t idx = (head - k) & (kRecentDmaMax - 1u);
        if (gRecentDmaBufs[idx].pa == pa && gRecentDmaBufs[idx].len == len) return;
    }
    uint32_t slot = __atomic_fetch_add(&gRecentDmaHead, 1u, __ATOMIC_RELAXED) & (kRecentDmaMax - 1u);
    gRecentDmaBufs[slot].pa = pa;
    gRecentDmaBufs[slot].len = len;
}

struct DbTraceEntry {
    uint32_t seq;
    uint32_t slot;
    uint32_t dci;
    uint32_t direct;
    uint32_t rwDelta;
    uint32_t epState;
    uint32_t bufCa;
    uint64_t trDeq;
    uint64_t lastBuf;
};
static constexpr uint32_t kTraceRingMax = 32u;
static DbTraceEntry gDbTrace[kTraceRingMax] = {};
static volatile uint32_t gDbTraceWr = 0u;
static uint32_t gDbTraceRd = 0u;

struct EvTraceEntry {
    uint32_t seq;
    uint32_t irqNum;
    uint32_t dw2;
    uint32_t dw3;
    uint64_t ptr;
};
static EvTraceEntry gEvTrace[kTraceRingMax] = {};
static volatile uint32_t gEvTraceWr = 0u;
static uint32_t gEvTraceRd = 0u;
static uint64_t gLastEvPa = 0ULL;
static uint32_t gLastEvDw3 = 0u;
static uint32_t gFakeIntrRegs[16] = {}; /* Shadow IR1 (rts+0x40..0x5F) & IR2 (rts+0x60..0x7F) */
struct UsbIrqSnap {
    volatile uint32_t captured;
    volatile uint32_t printed;
    uint32_t irqNum;
    uint32_t usbsts;
    uint32_t iman0;
    uint32_t ev0[4];
    uint32_t cmd0[4];
};
static UsbIrqSnap gIrqSnap[2] = {};

/* Southchip SC660X Quirk #3: filter phantom Ra/Rp glitch bits during DRP toggle (verified in o1batt_core.h) */
static inline void sc660xFilterCc(uint8_t roleCtrl, uint8_t ccStat, uint8_t &cc1Out, uint8_t &cc2Out) {
    uint8_t cc1 = static_cast<uint8_t>(ccStat & 0x03u);
    uint8_t cc2 = static_cast<uint8_t>((ccStat >> 2) & 0x03u);
    if ((roleCtrl & 0x40u) != 0u && (ccStat & 0x10u) != 0u && (static_cast<uint32_t>(cc1) + static_cast<uint32_t>(cc2) >= 3u)) {
        if (cc1 == 1u) cc1 = 0u;
        if (cc2 == 1u) cc2 = 0u;
    }
    cc1Out = cc1;
    cc2Out = cc2;
}

static inline void notifyBatteryUsbChange() {
    if (&jinghu_battery_kick_poll != nullptr) {
        jinghu_battery_kick_poll();
    }
}

static void sc660xInitQuirk4Locked(volatile uint32_t *i2c6) {
    /* Verified 100% verbatim from O1-WoA-Drivers/o1batt_core.h Quirk #4 (non-destructive TCPC init) */
    (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcScPrivE7,      0x4Eu, 90u, 160u);
    (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcScPrivEc,      0x00u, 90u, 160u);
    (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcScPrivEc + 1u, 0x64u, 90u, 160u);
    (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcRoleCtrl,      0x0Au, 90u, 160u);
    (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcCommand,       0x33u, 90u, 160u); /* EnableVbusDet */
    (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcScAnaCtrl1,    0x04u, 90u, 160u);
    (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcScAnaCtrl2,    0x4Au, 90u, 160u);
    (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcScAnaCtrl2+1u, 0x01u, 90u, 160u);
    (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcAlertL,        0xFFu, 90u, 160u);
    (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcAlertH,        0xFFu, 90u, 160u);
    (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcScIntStat,     0xFFu, 90u, 160u);
    (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcFltStat,       0xFFu, 90u, 160u);
    (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcPwrMask,       0x04u, 90u, 160u);
    (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcAlertMaskL,    0x7Fu, 90u, 160u);
    (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcAlertMaskH,    0x06u, 90u, 160u);
    (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcFltMask,       0x82u, 90u, 160u);
    (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcScIntMask1,    0x02u, 90u, 160u);
    (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcScIntMask2,    0x20u, 90u, 160u);
    (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcRxDetect,      0x21u, 90u, 160u);
}

static void disableOtg5vBoostAndArmDrp(bool tcpcOk) {
    if (gGpio7) gpioSetOut(gGpio7, 15u, false);
    if (gGpio6) gpioSetOut(gGpio6, 27u, false);
    gOtgBoostOn = false;
    /* Re-enable SC8577 auto OVPGATE when leaving OTG (matches sc6601_buckchg_set_otg_en(0)) */
    if (&jinghu_cp_set_otg_mode != nullptr) {
        jinghu_cp_set_otg_mode(false);
    }
    if (tcpcOk && gI2c6) {
        jinghu_i2c6_lock();
        if (!gQuirk4Done) {
            sc660xInitQuirk4Locked(gI2c6);
            gQuirk4Done = true;
        }
        (void)i2cWrite8(gI2c6, kSc660xAddr, kTcpcCommand,  0x66u, 90u, 160u); /* DisableSourceVbus */
        (void)i2cWrite8(gI2c6, kSc660xAddr, kTcpcRoleCtrl, 0x55u, 90u, 160u); /* SC660X DRP 1.5A (0x55) */
        /* CRITICAL (verified in stock tcpc_sc660x.ko sc660x_set_cc @ 0x1e98..0x1fd8):
         * MUST clear bit 1 of reg 0x99 BEFORE COMMAND=0x99 (Look4Connection), otherwise
         * SC660X never enters DRP toggle and CC_STATUS stays dead at 0x00! */
        uint8_t r99 = 0x02u;
        (void)i2cReadBytes(gI2c6, kSc660xAddr, kTcpcScIntMask1, &r99, 1u);
        (void)i2cWrite8(gI2c6, kSc660xAddr, kTcpcScIntMask1, static_cast<uint8_t>(r99 & ~0x02u), 90u, 160u);
        (void)i2cWrite8(gI2c6, kSc660xAddr, kTcpcCommand,  0x99u, 90u, 160u); /* Look4Connection */
        jinghu_i2c6_unlock();
        gDrpArmed = true;
    }
}

static void enableOtg5vBoost(bool tcpcOk, uint8_t orient = 0u, bool fullResetPulse = false) {
    if (!gGpio6 || !gGpio7 || !gCsiIoc || !gPeriIom) return;
    gDrpArmed = false;
    /* Matches stock sc6601_buckchg_set_otg_en(1) (otg_boost_src=1):
     * 1. Open SC8577 OVPGATE (ACDRV_MANUAL=1, OVPGATE=0) before driving 5V OTG boost! */
    if (&jinghu_cp_set_otg_mode != nullptr) {
        jinghu_cp_set_otg_mode(true);
    }
    if (tcpcOk && gI2c6) {
        gpioSetOut(gGpio7, 15u, false);
        gpioSetOut(gGpio6, 27u, false);
        if (fullResetPulse) {
            jinghu_i2c6_lock();
            (void)i2cWrite8(gI2c6, kSc660xAddr, kTcpcCommand,  0x66u, 90u, 160u);
            (void)i2cWrite8(gI2c6, kSc660xAddr, kTcpcCommand,  0x44u, 90u, 160u);
            (void)i2cWrite8(gI2c6, kSc660xAddr, kTcpcRoleCtrl, 0x0Fu, 90u, 160u);
            jinghu_i2c6_unlock();
            IOSleep(250);
        }
        jinghu_i2c6_lock();
        /* Disable SC6601A (@ 0x61) buck charging while OTG boost is active */
        uint8_t chg3c = 0u;
        if (i2cReadBytes(gI2c6, 0x61u, 0x3Cu, &chg3c, 1u) && (chg3c & 0x01u) != 0u) {
            (void)i2cWrite8(gI2c6, 0x61u, 0x3Cu, static_cast<uint8_t>(chg3c & ~0x01u), 90u, 160u);
        }
        /* Exit SC660X DRP/LPM (0x99 bit1=1, 0x90 bit3=0) per tcpc_sc660x.ko sc660x_set_low_power_mode(0) */
        uint8_t r99 = 0u, r90 = 0u;
        if (i2cReadBytes(gI2c6, kSc660xAddr, kTcpcScIntMask1, &r99, 1u)) {
            (void)i2cWrite8(gI2c6, kSc660xAddr, kTcpcScIntMask1, static_cast<uint8_t>(r99 | 0x02u), 90u, 160u);
        }
        if (i2cReadBytes(gI2c6, kSc660xAddr, 0x90u, &r90, 1u)) {
            (void)i2cWrite8(gI2c6, kSc660xAddr, 0x90u, static_cast<uint8_t>(r90 & ~0x08u), 90u, 160u);
        }
        (void)i2cWrite8(gI2c6, kSc660xAddr, kTcpcRoleCtrl,  0x15u, 90u, 160u); /* Force Rp 1.5A Source */
        (void)i2cWrite8(gI2c6, kSc660xAddr, kTcpcCtrl, static_cast<uint8_t>(orient & 1u), 90u, 160u);
        (void)i2cWrite8(gI2c6, kSc660xAddr, kTcpcMsgHdr,    0x02u, 90u, 160u);
        (void)i2cWrite8(gI2c6, kSc660xAddr, kTcpcScMsgHdrL, 0x20u, 90u, 160u); /* DFP */
        (void)i2cWrite8(gI2c6, kSc660xAddr, kTcpcScMsgHdrH, 0x01u, 90u, 160u); /* Source */
        (void)i2cWrite8(gI2c6, kSc660xAddr, kTcpcCommand,   0x77u, 90u, 160u); /* SourceVbusDefaultVoltage */
        jinghu_i2c6_unlock();
        IOSleep(20);
    }
    iocUpdate(gCsiIoc,  0x0080u, 0xFFu, 0x20u);
    iocUpdate(gPeriIom, 0x019Cu, 0x7u,  0u);
    gpioSetOut(gGpio6, 27u, true); /* otg_boost_en */
    /* Boot 128: Pre-charge 5V OTG boost capacitor for 20ms BEFORE closing load switch (otg_en)
     * so high-inrush RGB mechanical keyboards (e.g. RS7 Air) never pull down the PMIC rail! */
    IOSleep(20);
    iocUpdate(gCsiIoc,  0x0088u, 0xFFu, 0x20u);
    iocUpdate(gPeriIom, 0x01A4u, 0x7u,  0u);
    gpioSetOut(gGpio6, 29u, false);
    gpioSetOut(gGpio7, 15u, true); /* PAD_GPIO_230 otg_en */
    gOtgBoostOn = true;
    IOSleep(fullResetPulse ? 250 : 80);
    if (&jinghu_dp_notify_otg_ready != nullptr) {
        jinghu_dp_notify_otg_ready(orient);
    }
}

extern "C" bool jinghu_usb_cycle_otg_vbus(uint32_t offMs) {
    if (!gTcpcOk || !gI2c6 || !gGpio6 || !gGpio7 || !gCsiIoc || !gPeriIom) return false;
    if (offMs < 50u) offMs = 50u;
    if (offMs > 1500u) offMs = 1500u;
    __atomic_store_n(&gOtgCycleBusy, 1u, __ATOMIC_RELEASE);
    uint8_t cc = 0u, role = 0u, ctrl = 0u;
    jinghu_i2c6_lock();
    (void)i2cReadBytes(gI2c6, kSc660xAddr, kTcpcCcStat, &cc, 1u);
    (void)i2cReadBytes(gI2c6, kSc660xAddr, kTcpcRoleCtrl, &role, 1u);
    (void)i2cReadBytes(gI2c6, kSc660xAddr, kTcpcCtrl, &ctrl, 1u);
    uint8_t cc1 = 0u, cc2 = 0u;
    sc660xFilterCc(role, cc, cc1, cc2);
    uint8_t orient = (cc2 == 2u && cc1 != 2u) ? 1u : ((cc1 == 2u) ? 0u : (ctrl & 1u));
    /* Cleanly cut 5V OTG boost + open CC so bus-powered C-to-DP adapter cold-reboots out of Billboard mode */
    gpioSetOut(gGpio7, 15u, false);
    gpioSetOut(gGpio6, 27u, false);
    gOtgBoostOn = false;
    (void)i2cWrite8(gI2c6, kSc660xAddr, kTcpcCommand,  0x66u, 90u, 160u); /* DisableSourceVbus */
    (void)i2cWrite8(gI2c6, kSc660xAddr, kTcpcCommand,  0x44u, 90u, 160u); /* DisableSinkVbus */
    (void)i2cWrite8(gI2c6, kSc660xAddr, kTcpcRoleCtrl, 0x0Fu, 90u, 160u); /* Open/Open */
    jinghu_i2c6_unlock();
    IOSleep(offMs);
    /* Restore 5V OTG boost + Rp 1.5A Source + immediate PD readiness */
    enableOtg5vBoost(true, orient, false);
    __atomic_store_n(&gOtgCycleBusy, 0u, __ATOMIC_RELEASE);
    return true;
}

static bool bringUpXringUsbHost()
{
    jinghu_usb_stage = 1u;
    auto *hss1    = reinterpret_cast<volatile uint32_t *>(ml_io_map(kHss1CrgPa, 0x1000u));
    auto *lpis    = reinterpret_cast<volatile uint32_t *>(ml_io_map(kLpisActrlPa, 0x1000u));
    auto *sctrl   = reinterpret_cast<volatile uint32_t *>(ml_io_map(kUsbSctrlPa, 0x1000u));
    auto *dwc3    = reinterpret_cast<volatile uint32_t *>(ml_io_map(kDwc3Pa, 0x10000u));
    auto *periCrg = reinterpret_cast<volatile uint32_t *>(ml_io_map(kPeriCrgPa, 0x1000u));
    auto *periIom = reinterpret_cast<volatile uint32_t *>(ml_io_map(kPeriIomPa, 0x1000u));
    auto *perilIoc= reinterpret_cast<volatile uint32_t *>(ml_io_map(kPerilIocPa, 0x1000u));
    auto *csiIoc  = reinterpret_cast<volatile uint32_t *>(ml_io_map(kCsiIocPa, 0x1000u));
    auto *gpioPg  = reinterpret_cast<volatile uint8_t  *>(ml_io_map(kGpio5PagePa, 0x1000u));
    auto *i2c6    = reinterpret_cast<volatile uint32_t *>(ml_io_map(kI2c6Pa, 0x1000u));
    auto *i2c12   = reinterpret_cast<volatile uint32_t *>(ml_io_map(kI2c12Pa, 0x1000u));
    auto *i2c13   = reinterpret_cast<volatile uint32_t *>(ml_io_map(kI2c13Pa, 0x1000u));
    if (!hss1 || !lpis || !sctrl || !dwc3 || !periCrg || !periIom || !perilIoc || !csiIoc || !gpioPg || !i2c6 || !i2c12 || !i2c13) {
        printf("[JINGHU_USB] ERR: ml_io_map failed\n");
        return false;
    }
    auto *gpio5 = reinterpret_cast<volatile uint32_t *>(gpioPg + 0x100u);
    auto *gpio6 = reinterpret_cast<volatile uint32_t *>(gpioPg + 0x180u);
    auto *gpio7 = reinterpret_cast<volatile uint32_t *>(gpioPg + 0x200u);
    gXhciRegs = dwc3;
    gI2c6 = i2c6;
    gI2c12 = i2c12;
    gGpio6 = gpio6;
    gGpio7 = gpio7;
    gCsiIoc = csiIoc;
    gPeriIom = periIom;
    jinghu_usb_stage = 2u;

    /* 1. HSS1 reset (match O1AcpiDxe 100ms reset hold) + clocks + APB + LPIS bus idle exit + VCC */
    wr32(hss1, kHss1Rst0W1c, kHss1Rst0All);
    IOSleep(100);
    wr32(hss1, kHss1Clkgt0W1s, kHss1Clkgt0Usb);
    wr32(hss1, kHss1Clkgt2W1s, kHss1Clkgt2Usb);
    IODelay(1000);
    wr32(hss1, kHss1Rst0W1s, kHss1Rst0Apb);
    for (unsigned i = 0; i < 200u && (rd32(hss1, kHss1Rst0Ro) & kHss1Rst0Apb) != kHss1Rst0Apb; ++i) IODelay(10);

    uint32_t idle = rd32(lpis, kLpisUsbIdle);
    if (idle != 0u && idle != 0xFFFFFFFFu && (idle & kLpisUsbIdleMsk) != 0u) {
        wr32(lpis, kLpisUsbReq, kLpisUsbIdleReq);
        for (unsigned i = 0; i < 1000u && (rd32(lpis, kLpisUsbIdle) & kLpisUsbIdleMsk) != 0u; ++i) IODelay(10);
    }

    wr32(hss1, kHss1Rst0W1s, kHss1Rst0Vcc);
    for (unsigned i = 0; i < 100u && (rd32(hss1, kHss1Rst0Ro) & kHss1Rst0Vcc) != kHss1Rst0Vcc; ++i) IODelay(10);
    IOSleep(5);

    uint32_t sver = rd32(sctrl, kUsbsVersion);
    if (sver == 0u || sver == 0xFFFFFFFFu) {
        printf("[JINGHU_USB] ERR: USB_SCTRL not responding (0x%08x)\n", sver);
        return false;
    }
    jinghu_usb_stage = 3u;

    /* 2. Assert controller reset, enable XHC BME */
    wr32(sctrl, kUsbsCtrlRstW1c, 1u);
    IODelay(100);
    wr32(sctrl, kUsbsHostMisEn, rd32(sctrl, kUsbsHostMisEn) | 0x2u);

    /* 3. PTN3222 HS repeater (I2C12 @ 0x4F + GPIO5[9] reset) */
    iocUpdate(perilIoc, 0x0058u, 0xFFu, 0x20u);
    iocUpdate(periIom,  0x0058u, 0x7u,  0u);
    gpioSetOut(gpio5, 9u, false);
    IOSleep(2);
    gpioSetOut(gpio5, 9u, true);
    IOSleep(2);
    iocUpdate(perilIoc, 0x0060u, 0xFFu, 0x20u);
    iocUpdate(periIom,  0x0060u, 0x7u,  1u);
    iocUpdate(perilIoc, 0x0064u, 0xFFu, 0x20u);
    iocUpdate(periIom,  0x0064u, 0x7u,  1u);
    bool ptnOk = false;
    uint8_t ptnId[3] = {}, ptnSt[2] = {}, ptnRb[3] = {};
    if (i2cEnsureClk(periCrg, kPeriCrgI2c12Bit)) {
        (void)i2cReadBytes(i2c12, kPtn3222Addr, 0x14u, ptnId, 3u, 0x58u, 0xA4u);
        /* jinghu DT host-repeater: 0x07=0x21, 0x08=0x64, 0x0A=0x03 (+ O1AcpiDxe 0x05=0x11, 0x06=0x43) */
        ptnOk = i2cWrite8(i2c12, kPtn3222Addr, 0x05u, 0x11u, 0x58u, 0xA4u) &&
                i2cWrite8(i2c12, kPtn3222Addr, 0x06u, 0x43u, 0x58u, 0xA4u) &&
                i2cWrite8(i2c12, kPtn3222Addr, 0x07u, 0x21u, 0x58u, 0xA4u) &&
                i2cWrite8(i2c12, kPtn3222Addr, 0x08u, 0x64u, 0x58u, 0xA4u) &&
                i2cWrite8(i2c12, kPtn3222Addr, 0x0Au, 0x03u, 0x58u, 0xA4u);
        (void)i2cReadBytes(i2c12, kPtn3222Addr, 0x07u, &ptnRb[0], 1u, 0x58u, 0xA4u);
        (void)i2cReadBytes(i2c12, kPtn3222Addr, 0x08u, &ptnRb[1], 1u, 0x58u, 0xA4u);
        (void)i2cReadBytes(i2c12, kPtn3222Addr, 0x0Au, &ptnRb[2], 1u, 0x58u, 0xA4u);
        (void)i2cReadBytes(i2c12, kPtn3222Addr, 0x0Fu, ptnSt, 2u, 0x58u, 0xA4u);
    }
    gPtnOk = ptnOk;
    printf("[JINGHU_USB] PTN3222 ok=%u id=%02x%02x%02x rb=(%02x,%02x,%02x) dev=0x%02x link=0x%02x\n",
           ptnOk ? 1u : 0u, ptnId[2], ptnId[1], ptnId[0], ptnRb[0], ptnRb[1], ptnRb[2], ptnSt[0], ptnSt[1]);

    /* 3b. Ensure HL5281/FSA4480 (I2C13 @ 0x42) routes USB-C D+/D- to USB PHY (SW_SEL=0x18, SW_EN=0x98) */
    if (i2cEnsureClk(periCrg, kPeriCrgI2c13Bit)) {
        uint8_t fsaId = 0, fsaSel = 0, fsaEn = 0, fsaSt0 = 0;
        bool fsaOk = i2cReadBytes(i2c13, kHl5281Addr, 0x00u, &fsaId, 1u) &&
                     i2cReadBytes(i2c13, kHl5281Addr, 0x04u, &fsaSel, 1u) &&
                     i2cReadBytes(i2c13, kHl5281Addr, 0x05u, &fsaEn, 1u) &&
                     i2cReadBytes(i2c13, kHl5281Addr, 0x06u, &fsaSt0, 1u);
        printf("[JINGHU_USB] HL5281 ok=%u id=0x%02x sel=0x%02x en=0x%02x st0=0x%02x\n",
               fsaOk ? 1u : 0u, fsaId, fsaSel, fsaEn, fsaSt0);
        if (fsaOk && (fsaSel != 0x18u || (fsaEn & 0x18u) != 0x18u)) {
            (void)i2cWrite8(i2c13, kHl5281Addr, 0x04u, 0x18u, 90u, 160u);
            (void)i2cWrite8(i2c13, kHl5281Addr, 0x05u, 0x98u, 90u, 160u);
            (void)i2cReadBytes(i2c13, kHl5281Addr, 0x06u, &fsaSt0, 1u);
            printf("[JINGHU_USB] HL5281 forced USB D+/D- -> st0=0x%02x\n", fsaSt0);
        }
    }

    /* 4. HS PHY init + USB2-only ComboPHY bypass (proven rock-solid in O1AcpiDxe) */
    wr32(sctrl, kUsbsTestIddq,   rd32(sctrl, kUsbsTestIddq) & ~1u);
    wr32(sctrl, kUsbsPhyTestMd,  rd32(sctrl, kUsbsPhyTestMd) & ~2u);
    wr32(sctrl, kUsbsPllCpbias,  rd32(sctrl, kUsbsPllCpbias) & ~0x7Fu);
    wr32(sctrl, kUsbsEusbRstW1c, 1u);
    wr32(sctrl, kUsbsEusbSoftEn, rd32(sctrl, kUsbsEusbSoftEn) | 1u);
    wr32(sctrl, kUsbsUtmiClkFrc, rd32(sctrl, kUsbsUtmiClkFrc) | 1u);
    IODelay(100);
    wr32(sctrl, kUsbsPipePclk,   rd32(sctrl, kUsbsPipePclk) | 1u);
    wr32(sctrl, kUsbsComboByp,   rd32(sctrl, kUsbsComboByp) | 3u);
    wr32(sctrl, kUsbsStarFixDis, rd32(sctrl, kUsbsStarFixDis) | 8u);
    jinghu_usb_stage = 4u;

    /* 5. VBUS-safe SC660X Type-C Source + OTG 5V boost.
     * Temporarily drop our own OTG boost GPIOs (GPIO7[14]/GPIO6[27]) for 50ms BEFORE
     * sampling SC660X POWER_STATUS, so UEFI O1AcpiDxe's pre-enabled 5V boost never
     * masquerades as external PC VBUS! */
    gpioSetOut(gpio7, 14u, false);
    gpioSetOut(gpio6, 27u, false);
    IOSleep(50);

    bool tcpcOk = false;
    bool extVbus = false;
    uint8_t tcpcRole = 0, tcpcCc = 0, tcpcPstat = 0;
    jinghu_i2c6_lock();
    if (i2cEnsureClk(periCrg, kPeriCrgI2c6Bit)) {
        uint8_t id[4] = {};
        if (i2cReadBytes(i2c6, kSc660xAddr, kTcpcVidL, id, 4u)) {
            uint16_t vid = static_cast<uint16_t>(id[0] | (id[1] << 8));
            uint16_t pid = static_cast<uint16_t>(id[2] | (id[3] << 8));
            if (vid == 0x311Cu && pid == 0x6600u) {
                tcpcOk = true;
                (void)i2cReadBytes(i2c6, kSc660xAddr, kTcpcRoleCtrl, &tcpcRole, 1u);
                (void)i2cReadBytes(i2c6, kSc660xAddr, kTcpcCcStat,   &tcpcCc,   1u);
                if (i2cReadBytes(i2c6, kSc660xAddr, kTcpcPowerStat, &tcpcPstat, 1u)) {
                    /* With GPIO7[14]=0, VBUS_PRESENT (bit 2) = 1 guarantees true external VBUS */
                    extVbus = ((tcpcPstat & 0x04u) != 0u) && ((tcpcPstat & 0x10u) == 0u);
                }
            }
        }
    }
    jinghu_i2c6_unlock();
    gTcpcOk = tcpcOk;
    jinghu_usb_vbus_ext = extVbus ? 1u : 0u;
    printf("[JINGHU_USB] SC660X tcpc=%u role=0x%02x cc=0x%02x pstat=0x%02x extVbus=%u\n",
           tcpcOk ? 1u : 0u, tcpcRole, tcpcCc, tcpcPstat, extVbus ? 1u : 0u);
    uint32_t forceOtg = 0u;
    PE_parse_boot_argn("usb-force-otg", &forceOtg, sizeof(forceOtg));
    uint8_t bootCc1 = 0u, bootCc2 = 0u;
    sc660xFilterCc(tcpcRole, tcpcCc, bootCc1, bootCc2);
    const bool bootRdAttached = !extVbus && ((tcpcCc & 0x20u) == 0u) && ((tcpcCc & 0x10u) == 0u) &&
                                (bootCc1 == 2u || bootCc2 == 2u);
    if (tcpcOk && !extVbus) {
        jinghu_i2c6_lock();
        sc660xInitQuirk4Locked(i2c6);
        gQuirk4Done = true;
        jinghu_i2c6_unlock();
    }
    if (forceOtg != 0u || bootRdAttached) {
        uint8_t orient = (bootCc2 > bootCc1) ? 1u : 0u;
        enableOtg5vBoost(tcpcOk, orient, forceOtg != 0u);
    } else if (extVbus) {
        /* External charger/host present at boot: keep OTG OFF, ensure clean Sink Rd/Rd,
         * and wake SC660X PD PHY (0x99[1]=1, 0x90[3]=0) so USB-PD + MiPPS works immediately! */
        if (tcpcOk && i2c6) {
            jinghu_i2c6_lock();
            uint8_t r90 = 0u, r99 = 0u;
            if (i2cReadBytes(i2c6, kSc660xAddr, 0x90u, &r90, 1u) && (r90 & 0x08u) != 0u) {
                (void)i2cWrite8(i2c6, kSc660xAddr, 0x90u, static_cast<uint8_t>(r90 & ~0x08u), 90u, 160u);
            }
            if (i2cReadBytes(i2c6, kSc660xAddr, kTcpcScIntMask1, &r99, 1u) && (r99 & 0x02u) == 0u) {
                (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcScIntMask1, static_cast<uint8_t>(r99 | 0x02u), 90u, 160u);
            }
            (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcScIntMask2, 0x20u, 90u, 160u);
            (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcScAnaCtrl1, 0x04u, 90u, 160u);
            (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcScAnaCtrl2, 0x4Au, 90u, 160u);
            (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcScAnaCtrl2 + 1u, 0x01u, 90u, 160u);
            if ((tcpcRole & 0x40u) != 0u || tcpcRole == 0x15u) {
                (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcRoleCtrl, 0x0Au, 90u, 160u);
            }
            (void)i2cWrite8(i2c6, kSc660xAddr, kTcpcCommand, 0x55u, 90u, 160u); /* SinkVbus */
            jinghu_i2c6_unlock();
        }
    } else {
        /* Empty USB-C port at boot: arm SC660X hardware DRP 0x55 + Look4Connection (0x99) so EITHER
         * charger OR USB-C OTG mouse/keyboard hot-plug works in real time! */
        disableOtg5vBoostAndArmDrp(tcpcOk);
    }

    /* 6. Release controller reset & unmask ACPU interrupt (GIC SPI 48 -> IRQ 80) */
    wr32(sctrl, kUsbsVbusCcSel, (rd32(sctrl, kUsbsVbusCcSel) & ~1u) | 2u);
    IOSleep(5);
    wr32(sctrl, kUsbsCtrlRstW1s, 1u);
    for (unsigned i = 0; i < 5000u && !(rd32(sctrl, kUsbsCtrlRstRo) & 1u); ++i) IODelay(10);
    wr32(sctrl, kUsbsIntrMask, (rd32(sctrl, kUsbsIntrMask) & ~1u) | 4u);

    /* 7. DWC3 Host mode programming (PRTCAPDIR=HOST) */
    uint32_t u2 = rd32(dwc3, kDwc3Gusb2Phy0);
    u2 = (u2 & ~(0x40u | 0x100u | 0x10u | 0x8u | 0x3C00u)) | 0x2400u;
    wr32(dwc3, kDwc3Gusb2Phy0, u2);
    uint32_t u3 = rd32(dwc3, kDwc3Gusb3Pipe0) & ~(0x20000u | 0x08000000u);
    wr32(dwc3, kDwc3Gusb3Pipe0, u3);

    uint32_t gctl = (rd32(dwc3, kDwc3Gctl) & ~0x3000u) | 0x1000u | 0x800u | 0x1u;
    wr32(dwc3, kDwc3Gctl, gctl);
    wr32(dwc3, kDwc3Gusb2Phy0, u2 | 0x80000000u);
    wr32(dwc3, kDwc3Gusb3Pipe0, u3 | 0x80000000u);
    IOSleep(2);
    wr32(dwc3, kDwc3Gusb2Phy0, u2 & ~0x80000000u);
    wr32(dwc3, kDwc3Gusb3Pipe0, u3 & ~0x80000000u);
    IOSleep(2);

    wr32(dwc3, kDwc3Gbmuctl, rd32(dwc3, kDwc3Gbmuctl) & ~2u);
    wr32(dwc3, kDwc3Guctl1,  rd32(dwc3, kDwc3Guctl1) | 0x6000u);
    wr32(dwc3, kDwc3Guctl,   (rd32(dwc3, kDwc3Guctl) & ~0xFFC00000u) | 0x0D000000u);
    gctl = (rd32(dwc3, kDwc3Gctl) & ~(0x3000u | 0x800u)) | 0x1000u | 0x1u;
    wr32(dwc3, kDwc3Gctl, gctl);
    IOSleep(5);

    uint32_t snps = rd32(dwc3, kDwc3Gsnpsid);
    uint32_t gsts = rd32(dwc3, kDwc3Gsts);
    uint32_t cap0 = rd32(dwc3, 0x00u);
    uint32_t hcs1 = rd32(dwc3, 0x04u);
    uint32_t hcc1 = rd32(dwc3, 0x10u);
    uint32_t dboff= rd32(dwc3, 0x14u) & ~3u;
    uint32_t rts  = rd32(dwc3, 0x18u) & ~0x1Fu;
    uint32_t xecp = ((hcc1 >> 16) & 0xFFFFu) << 2;
    gCapLen = cap0 & 0xFFu;
    gDbOff = (dboff >= 0x20u && dboff < 0xB000u) ? dboff : 0x2000u;
    gRtsOff = (rts >= 0x20u && rts < 0xB000u) ? rts : 0x0440u;
    gFakeRtsOff = gRtsOff;
    gCtxSize = (hcc1 & 0x4u) ? 64u : 32u;

    /* Walk xHCI Extended Capabilities & ensure gFakeIntrRegs (rts+0x40..0x7F) NEVER overlaps xECP */
    bool xecpOverlap = false;
    if (xecp >= 0x20u && xecp < 0xBF00u) {
        uint32_t cur = xecp;
        for (unsigned k = 0; k < 8u && cur >= 0x20u && cur < 0xBF00u; ++k) {
            uint32_t w0 = rd32(dwc3, cur + 0u);
            uint32_t w1 = rd32(dwc3, cur + 4u);
            uint32_t w2 = rd32(dwc3, cur + 8u);
            uint32_t cid = w0 & 0xFFu;
            uint32_t nxt = ((w0 >> 8) & 0xFFu) << 2;
            printf("[JINGHU_USB] xecp[%u]@0x%x: id=%u next=+0x%x w0=0x%08x w1=0x%08x w2=0x%08x\n",
                   k, cur, cid, nxt, w0, w1, w2);
            if (cur < gRtsOff + 0x80u && (cur + 0x40u) > gRtsOff + 0x40u) {
                xecpOverlap = true;
            }
            if (nxt == 0u) break;
            cur += nxt;
        }
    }
    if (xecpOverlap) {
        gFakeRtsOff = (dboff != 0x2000u && xecp != 0x2000u) ? 0x2000u : 0x3000u;
    }
    printf("[JINGHU_USB] DWC3 host ready: sver=0x%08x ptn=%u tcpc=%u extVbus=%u snps=0x%08x gsts=0x%08x hcs1=0x%08x hcc1=0x%08x xecp=0x%x db=0x%x rts=0x%x(fake=0x%x) cap=0x%x csz=%u\n",
           sver, ptnOk ? 1u : 0u, tcpcOk ? 1u : 0u, extVbus ? 1u : 0u, snps, gsts, hcs1, hcc1, xecp, dboff, gRtsOff, gFakeRtsOff, gCapLen, gCtxSize);
    jinghu_usb_stage = 5u;
    return snps != 0u && snps != 0xFFFFFFFFu;
}

static inline bool isMappedRamPa(uint64_t pa) {
    if (pa < 0x10000000ULL || pa >= 0x380000000ULL) return false;
    if (!pmap_valid_address(static_cast<addr64_t>(pa))) return false;
    vm_offset_t kv = phystokv(static_cast<addr64_t>(pa));
    if (!kv) return false;
    if (kvtophys(kv) != static_cast<addr64_t>(pa)) return false;
    cacheValidPage(pa, kv);
    return true;
}

static inline void flushCachedDmaBufFast(uint64_t pa, uint32_t len) {
    if (!pa || !len || len > 0x20000u) return;
    uint64_t start = pa & ~63ULL;
    uint64_t end   = (pa + static_cast<uint64_t>(len) + 63ULL) & ~63ULL;
    uint32_t alignedLen = static_cast<uint32_t>(end - start);
    if (!alignedLen || alignedLen > 0x20040u) return;
    /* Fast path: if start & end-1 are in gValidPagePa, skip kvtophys() completely! */
    if (!lookupValidPageKvFast(start)) {
        if (!isMappedRamPa(start)) return;
    }
    if ((start & ~0x3FFFULL) != ((end - 1ULL) & ~0x3FFFULL)) {
        for (uint64_t p = (start & ~0x3FFFULL) + 0x4000ULL; p < end; p += 0x4000ULL) {
            if (!lookupValidPageKvFast(p) && !isMappedRamPa(p)) return;
        }
    }
    flush_dcache64(start, alignedLen, 1);
}

static inline bool readPhysDwords(uint64_t pa, uint32_t *out, uint32_t count) {
    if (!pa || (pa & 3ULL) || !count) return false;
    uint32_t bytes = count * 4u;
    if (((pa & 0xFFFULL) + bytes) > 4096ULL) return false;
    vm_offset_t kv = lookupValidPageKvFast(pa);
    if (!kv) {
        if (!isMappedRamPa(pa) || !isMappedRamPa(pa + bytes - 1ULL)) return false;
        kv = phystokv(static_cast<addr64_t>(pa));
        if (!kv) return false;
    }
    /* phystokv() is mapped via static 32 MiB WB blocks even when IOMemoryMap is WCOMB: always invalidate! */
    flush_dcache64(pa & ~63ULL, ((pa & 63ULL) + bytes + 63ULL) & ~63ULL, 1);
    __asm__ volatile("dsb sy" ::: "memory");
    memcpy(out, reinterpret_cast<const void *>(kv), bytes);
    return true;
}

static inline void flushValidDmaBuf(uint64_t pa, uint32_t len) {
    if (!pa || !len || len > 0x20000u) return;
    uint64_t start = pa & ~63ULL;
    uint64_t end   = (pa + static_cast<uint64_t>(len) + 63ULL) & ~63ULL;
    uint32_t alignedLen = static_cast<uint32_t>(end - start);
    if (!alignedLen || alignedLen > 0x20040u) return;
    /* Verify every 16 KiB page spanned by [start, end) is mapped in kernel physical aperture */
    for (uint64_t p = start & ~0x3FFFULL; p < end; p += 0x4000ULL) {
        if (!isMappedRamPa(p)) return;
    }
    flush_dcache64(start, alignedLen, 1);
}

/*
 * Upgrade a dedicated xHCI hardware ring/context 16 KiB page from Normal Write-Back
 * to VM_WIMG_WCOMB (0x6 = Normal Non-Cacheable Inner-Shareable on XRING O1).
 * MUST ONLY be called from thread context (XHCI_WRITE64 / ringDoorbell), never IRQ,
 * and ONLY on verified mapped DRAM pages (excludes pmap holes like 0x2ffffc000..0x309004000).
 */
static inline bool markXhciPageNonCacheable(uint64_t pa) {
    uint64_t pagePa = pa & ~0x3FFFULL;
    if (!isMappedRamPa(pagePa)) return false;
    ppnum_t pn = static_cast<ppnum_t>(pagePa >> 14);
    if ((pmap_cache_attributes(pn) & 0xFFu) != 0x6u) {
        pmap_set_cache_attributes(pn, 0x6u);
        __atomic_fetch_add(&jinghu_usb_nc_pages, 1u, __ATOMIC_RELAXED);
        return true;
    }
    return false;
}

static inline void patchSingleTrb(volatile uint32_t *trbs, uint32_t idx, uint64_t pagePa,
                                  uint32_t dci, uint64_t &lastBufPa, uint32_t &rewrites,
                                  uint64_t &outLinkPage) {
    uint32_t dw3 = trbs[idx * 4u + 3u];
    uint32_t type = (dw3 >> 10) & 0x3Fu;
    if (type == 0u || type > 8u) return;
    uint32_t dw2 = trbs[idx * 4u + 2u];
    bool wasNew = false;
    if ((dw2 & (0x3FFu << 22)) != 0u) {
        trbs[idx * 4u + 2u] = dw2 & ~(0x3FFu << 22);
        flush_dcache64((pagePa + static_cast<uint64_t>(idx) * 16ULL) & ~63ULL, 64u, 1);
        wasNew = true;
        ++rewrites;
        __atomic_fetch_add(&jinghu_usb_trb_rewrites, 1u, __ATOMIC_RELAXED);
    }
    if (type == 6u) {
        uint32_t dw0 = trbs[idx * 4u + 0u];
        uint32_t dw1 = trbs[idx * 4u + 1u];
        uint64_t linkPa = (static_cast<uint64_t>(dw0) | (static_cast<uint64_t>(dw1) << 32)) & ~0xFULL;
        outLinkPage = linkPa & ~0x3FFFULL;
    } else if (wasNew && (type == 1u || type == 3u || type == 5u) && ((dw3 & (1u << 6)) == 0u)) {
        uint32_t dw0 = trbs[idx * 4u + 0u];
        uint32_t dw1 = trbs[idx * 4u + 1u];
        uint64_t bufPa = static_cast<uint64_t>(dw0) | (static_cast<uint64_t>(dw1) << 32);
        uint32_t xferLen = dw2 & 0x1FFFFu;
        if (xferLen == 0u) xferLen = 64u;
        if (lookupValidPageKvFast(bufPa) || isMappedRamPa(bufPa)) {
            lastBufPa = bufPa;
            recordEpDmaBuf(dci, bufPa, xferLen);
            recordRecentDmaBuf(bufPa, xferLen);
            flushCachedDmaBufFast(bufPa, xferLen);
        }
    }
}

/*
 * XRING O1 DWC3 silicon has MaxIntrs=1 (only Interrupter 0 exists).
 * Before ringing an endpoint doorbell, rewrite any non-zero Interrupter Target
 * bits [31:22] in newly queued Transfer TRBs to 0 (IR0), and clean+invalidate
 * ONLY newly queued non-IDT data buffers (never stale completed TRB buffers!).
 * Fast path scans only 64 TRBs (1 KiB) around the endpoint's last rewritten TRB
 * for 1000Hz/8000Hz gaming mice, falling back to full 16 KiB BFS when needed.
 */
static void patchTransferRingOnDoorbell(uint32_t slot, uint32_t target, bool directWrite = false) {
    uint32_t dci = target & 0xFFu;
    if (slot == 0u || slot > 64u || dci == 0u || dci > 31u) return;
    uint32_t rwBefore = __atomic_load_n(&jinghu_usb_trb_rewrites, __ATOMIC_RELAXED);
    uint64_t dcbaap = __atomic_load_n(&gDcbaapPa, __ATOMIC_ACQUIRE);
    if (!dcbaap || (dcbaap & 0x3FULL)) return;

    uint32_t dcbaaWords[2] = {};
    if (!readPhysDwords(dcbaap + static_cast<uint64_t>(slot) * 8ULL, dcbaaWords, 2u)) return;
    uint64_t devCtxPa = static_cast<uint64_t>(dcbaaWords[0]) | (static_cast<uint64_t>(dcbaaWords[1]) << 32);
    if (!devCtxPa || (devCtxPa & 0x3FULL)) return;
    if (!lookupValidPageKvFast(devCtxPa) && !isMappedRamPa(devCtxPa)) return;
    if (markXhciPageNonCacheable(devCtxPa)) {
        flushValidDmaBuf(devCtxPa, 4096u);
    }

    uint64_t epCtxPa = devCtxPa + static_cast<uint64_t>(dci) * gCtxSize;
    uint32_t epWords[4] = {};
    if (!readPhysDwords(epCtxPa, epWords, 4u)) return;
    uint32_t epState = epWords[0] & 0x7u;
    if (epState == 0u) return; /* Disabled endpoint */
    uint64_t trDeq = (static_cast<uint64_t>(epWords[2]) & ~0xFULL) | (static_cast<uint64_t>(epWords[3]) << 32);
    if (!trDeq || (trDeq & 0xFULL)) return;
    if (!lookupValidPageKvFast(trDeq) && !isMappedRamPa(trDeq)) return;

    uint64_t lastBufPa = 0ULL;
    uint64_t hintPage = (slot == 1u) ? gEpHintPage[dci] : 0ULL;
    uint32_t hintIdx  = (slot == 1u) ? gEpHintIdx[dci]  : 0u;
    bool fastOk = false;

    /* Fast path for high-rate Interrupt/Bulk endpoints (e.g. 1K/8K USB mouse):
     * AppleUSBXHCITransferRing allocates 256B (16 TRB) mini-segments sequentially.
     * Invalidate & scan ONLY [hint - 32 .. hint + 31] (1 KiB) instead of 32 KiB! */
    if (slot == 1u && dci > 1u && hintPage != 0ULL) {
        vm_offset_t hkv = lookupValidPageKvFast(hintPage);
        if (hkv) {
            uint32_t startIdx = (hintIdx - 32u) & 1023u;
            if (startIdx + 64u <= 1024u) {
                flush_dcache64(hintPage + static_cast<uint64_t>(startIdx) * 16ULL, 1024u, 1);
            } else {
                uint32_t firstCnt = 1024u - startIdx;
                flush_dcache64(hintPage + static_cast<uint64_t>(startIdx) * 16ULL, firstCnt * 16u, 1);
                flush_dcache64(hintPage, (64u - firstCnt) * 16u, 1);
            }
            __asm__ volatile("dsb sy" ::: "memory");
            volatile uint32_t *trbs = reinterpret_cast<volatile uint32_t *>(hkv);
            uint32_t fastRewrites = 0u;
            uint32_t lastRwIdx = hintIdx;
            bool jumpedPage = false;
            for (uint32_t k = 0u; k < 64u; ++k) {
                uint32_t idx = (startIdx + k) & 1023u;
                uint32_t prevRw = fastRewrites;
                uint64_t linkPage = 0ULL;
                patchSingleTrb(trbs, idx, hintPage, dci, lastBufPa, fastRewrites, linkPage);
                if (fastRewrites != prevRw) lastRwIdx = idx;
                if (linkPage != 0ULL && linkPage != hintPage) jumpedPage = true;
            }
            if (fastRewrites > 0u && !jumpedPage) {
                gEpHintIdx[dci] = lastRwIdx;
                fastOk = true;
                __atomic_fetch_add(&gFastDbHits, 1u, __ATOMIC_RELAXED);
            }
        }
    }

    if (!fastOk) {
        __atomic_fetch_add(&gSlowDbHits, 1u, __ATOMIC_RELAXED);
        /* Full BFS over up to 8 unique 16 KiB Transfer Ring pages linked by Link TRBs */
        uint64_t pages[8] = {};
        uint32_t nPages = 0u;
        pages[nPages++] = trDeq & ~0x3FFFULL;
        if (hintPage != 0ULL && hintPage != pages[0] && isMappedRamPa(hintPage)) {
            pages[nPages++] = hintPage;
        }
        uint64_t bestPage = pages[0];
        uint32_t bestIdx  = static_cast<uint32_t>((trDeq & 0x3FFFULL) / 16ULL);

        for (uint32_t pi = 0u; pi < nPages; ++pi) {
            uint64_t pagePa = pages[pi];
            if (!isMappedRamPa(pagePa)) continue;
            (void)markXhciPageNonCacheable(pagePa);

            vm_offset_t kv = phystokv(static_cast<addr64_t>(pagePa));
            if (!kv) continue;
            flush_dcache64(pagePa, 16384u, 1);
            __asm__ volatile("dsb sy" ::: "memory");

            volatile uint32_t *trbs = reinterpret_cast<volatile uint32_t *>(kv);
            uint32_t pageRw = 0u;
            for (uint32_t i = 0u; i < 1024u; ++i) {
                uint32_t prevRw = pageRw;
                uint64_t linkPage = 0ULL;
                patchSingleTrb(trbs, i, pagePa, dci, lastBufPa, pageRw, linkPage);
                if (pageRw != prevRw) {
                    bestPage = pagePa;
                    bestIdx = i;
                }
                if (linkPage != 0ULL && nPages < 8u && isMappedRamPa(linkPage)) {
                    bool dup = false;
                    for (uint32_t k = 0u; k < nPages; ++k) {
                        if (pages[k] == linkPage) { dup = true; break; }
                    }
                    if (!dup) pages[nPages++] = linkPage;
                }
            }
        }
        if (slot == 1u) {
            gEpHintPage[dci] = bestPage;
            gEpHintIdx[dci]  = bestIdx;
        }
    }
    __asm__ volatile("dsb sy" ::: "memory");

    uint32_t rwDelta = __atomic_load_n(&jinghu_usb_trb_rewrites, __ATOMIC_RELAXED) - rwBefore;
    if (dci > 1u && __atomic_load_n(&gDbTraceWr, __ATOMIC_RELAXED) < 16u) {
        uint32_t seq = __atomic_fetch_add(&gDbTraceWr, 1u, __ATOMIC_RELAXED);
        DbTraceEntry &e = gDbTrace[seq & (kTraceRingMax - 1u)];
        e.seq = seq + 1u;
        e.slot = slot;
        e.dci = dci;
        e.direct = directWrite ? 1u : 0u;
        e.rwDelta = rwDelta;
        e.epState = epState;
        e.trDeq = trDeq;
        e.lastBuf = lastBufPa;
        e.bufCa = (lastBufPa && (lookupValidPageKvFast(lastBufPa) || isMappedRamPa(lastBufPa)))
                      ? (pmap_cache_attributes(static_cast<ppnum_t>(lastBufPa >> 14)) & 0xFFu)
                      : 0xFFu;
    }
}

static void flushCommandRingOnDoorbell() {
    uint64_t crcr = __atomic_load_n(&gCrcrPa, __ATOMIC_ACQUIRE);
    uint64_t dcbaap = __atomic_load_n(&gDcbaapPa, __ATOMIC_ACQUIRE);
    uint64_t erstba = __atomic_load_n(&gErstba0Pa, __ATOMIC_ACQUIRE);
    if (dcbaap && isMappedRamPa(dcbaap)) {
        (void)markXhciPageNonCacheable(dcbaap);
        /* Always invalidate WB physical aperture before reading WCOMB DCBAA writes! */
        flushValidDmaBuf(dcbaap, 4096u);
        __asm__ volatile("dsb sy" ::: "memory");
        uint32_t sp[2] = {};
        if (readPhysDwords(dcbaap, sp, 2u)) {
            uint64_t spArr = static_cast<uint64_t>(sp[0]) | (static_cast<uint64_t>(sp[1]) << 32);
            if (spArr && (spArr & 0x3FULL) == 0ULL && isMappedRamPa(spArr)) {
                (void)markXhciPageNonCacheable(spArr);
                flushValidDmaBuf(spArr, 4096u);
                __asm__ volatile("dsb sy" ::: "memory");
                vm_offset_t skv = phystokv(static_cast<addr64_t>(spArr));
                if (skv) {
                    const uint64_t *spPtrs = reinterpret_cast<const uint64_t *>(skv);
                    for (uint32_t k = 0u; k < 8u; ++k) {
                        uint64_t bufPa = spPtrs[k] & ~0xFFFULL;
                        if (bufPa && isMappedRamPa(bufPa)) (void)markXhciPageNonCacheable(bufPa);
                    }
                }
            }
        }
        /* Upgrade active Output Device Context pages referenced by DCBAA[1..64] */
        vm_offset_t dkv = phystokv(static_cast<addr64_t>(dcbaap));
        if (dkv) {
            const uint64_t *dcbaa = reinterpret_cast<const uint64_t *>(dkv);
            for (uint32_t s = 1u; s <= 64u; ++s) {
                uint64_t ctxPa = dcbaa[s] & ~0x3FULL;
                if (ctxPa && isMappedRamPa(ctxPa)) {
                    (void)markXhciPageNonCacheable(ctxPa);
                    flushValidDmaBuf(ctxPa, 4096u);
                }
            }
        }
    }
    if (erstba && isMappedRamPa(erstba)) {
        (void)markXhciPageNonCacheable(erstba);
        flushValidDmaBuf(erstba, 4096u);
    }
    uint64_t evBase = __atomic_load_n(&gEvRing0Base, __ATOMIC_ACQUIRE);
    if (evBase && isMappedRamPa(evBase)) {
        (void)markXhciPageNonCacheable(evBase);
    }
    if (crcr && isMappedRamPa(crcr)) {
        (void)markXhciPageNonCacheable(crcr);
        /* Always invalidate WB physical aperture before reading WCOMB Command Ring! */
        flushValidDmaBuf(crcr, 16384u);
        __asm__ volatile("dsb sy" ::: "memory");
        /* Inspect ONLY pending Command TRBs starting from gCmdRingHead (never freed historical inCtx!) */
        uint64_t head = __atomic_load_n(&gCmdRingHead, __ATOMIC_ACQUIRE);
        uint64_t ringBase = crcr & ~0x3FFFULL;
        if (head < ringBase || head >= ringBase + 16384ULL || (head & 0xFULL) != 0ULL) {
            head = crcr;
        }
        uint32_t idx = static_cast<uint32_t>((head - ringBase) / 16ULL);
        vm_offset_t kv = phystokv(static_cast<addr64_t>(ringBase));
        if (kv) {
            const uint32_t *trbs = reinterpret_cast<const uint32_t *>(kv);
            for (uint32_t step = 0u; step < 16u; ++step) {
                uint32_t dw3 = trbs[idx * 4u + 3u];
                uint32_t type = (dw3 >> 10) & 0x3Fu;
                if (type == 0u) break;
                if (type == 6u) { /* Link TRB */
                    uint64_t nextPa = (static_cast<uint64_t>(trbs[idx * 4u + 0u]) |
                                       (static_cast<uint64_t>(trbs[idx * 4u + 1u]) << 32)) & ~0xFULL;
                    if (nextPa >= ringBase && nextPa < ringBase + 16384ULL) {
                        idx = static_cast<uint32_t>((nextPa - ringBase) / 16ULL);
                        continue;
                    }
                    break;
                }
                if (type == 10u) { /* Disable Slot -> clear cached slot hints & page cache so freed pages are never reused */
                    for (uint32_t d = 0u; d < 32u; ++d) {
                        gEpHintPage[d] = 0ULL;
                        gEpHintIdx[d] = 0u;
                    }
                    for (uint32_t p = 0u; p < kValidPageCacheSize; ++p) {
                        __atomic_store_n(&gValidPagePa[p], 0ULL, __ATOMIC_RELEASE);
                    }
                } else if (type == 11u || type == 12u || type == 13u) { /* AddressDev / ConfigEP / EvalCtx */
                    uint64_t inCtx = (static_cast<uint64_t>(trbs[idx * 4u + 0u]) |
                                      (static_cast<uint64_t>(trbs[idx * 4u + 1u]) << 32)) & ~0x3FULL;
                    /* Flush inCtx ONLY (NEVER mark temporary inCtx WCOMB; respect Add Context Flags!) */
                    if (inCtx && isMappedRamPa(inCtx)) {
                        flushValidDmaBuf(inCtx, 4096u);
                        __asm__ volatile("dsb sy" ::: "memory");
                        vm_offset_t ikv = phystokv(static_cast<addr64_t>(inCtx));
                        if (ikv) {
                            const uint32_t *inCtrl = reinterpret_cast<const uint32_t *>(ikv);
                            uint32_t addFlags = inCtrl[1];
                            for (uint32_t dci = 1u; dci <= 31u; ++dci) {
                                if ((addFlags & (1u << dci)) == 0u) continue;
                                uint32_t off = (dci + 1u) * gCtxSize;
                                if (off + 16u > 4096u) break;
                                const uint32_t *ep = reinterpret_cast<const uint32_t *>(ikv + off);
                                uint64_t trDeq = (static_cast<uint64_t>(ep[2]) & ~0xFULL) |
                                                 (static_cast<uint64_t>(ep[3]) << 32);
                                if (trDeq && isMappedRamPa(trDeq)) {
                                    flushValidDmaBuf(trDeq & ~0xFFFULL, 4096u);
                                }
                            }
                        }
                    }
                } else if (type == 16u) { /* Set TR Dequeue Pointer */
                    uint64_t newDeq = (static_cast<uint64_t>(trbs[idx * 4u + 0u]) |
                                       (static_cast<uint64_t>(trbs[idx * 4u + 1u]) << 32)) & ~0xFULL;
                    if (newDeq && isMappedRamPa(newDeq)) {
                        flushValidDmaBuf(newDeq & ~0xFFFULL, 4096u);
                    }
                }
                idx = (idx + 1u) & 1023u;
            }
        }
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

static inline void invalidateTrbDataBufFast(uint64_t trbPa) {
    if (!trbPa || (trbPa & 0xFULL)) return;
    vm_offset_t kv = lookupValidPageKvFast(trbPa);
    if (!kv) {
        if (!isMappedRamPa(trbPa)) return;
        kv = phystokv(static_cast<addr64_t>(trbPa));
        if (!kv) return;
    }
    flush_dcache64(trbPa & ~63ULL, 64u, 1);
    __asm__ volatile("dsb sy" ::: "memory");
    const uint32_t *trb = reinterpret_cast<const uint32_t *>(kv);
    uint32_t dw3 = trb[3];
    uint32_t ttype = (dw3 >> 10) & 0x3Fu;
    if ((ttype == 1u || ttype == 3u || ttype == 5u) && ((dw3 & (1u << 6)) == 0u)) {
        uint64_t bufPa = static_cast<uint64_t>(trb[0]) | (static_cast<uint64_t>(trb[1]) << 32);
        uint32_t xferLen = trb[2] & 0x1FFFFu;
        if (xferLen == 0u) xferLen = 64u;
        flushCachedDmaBufFast(bufPa, xferLen);
    }
}

/*
 * O(1) hard-IRQ Event Ring 0 invalidation:
 * Uses cached gEvRing0Kv / gEvRing0Size + Cycle Bit early exit so 1K/8K USB mouse
 * IRQs do ZERO page-table walks and flush only ~2-3 cachelines (192B) instead of 20 KiB!
 */
static void invalidateEventRing0DataBuffers() {
    uint64_t ringBase = __atomic_load_n(&gEvRing0Base, __ATOMIC_ACQUIRE);
    vm_offset_t ringKv = __atomic_load_n(&gEvRing0Kv, __ATOMIC_ACQUIRE);
    uint32_t ringSize = __atomic_load_n(&gEvRing0Size, __ATOMIC_ACQUIRE);
    uint64_t erdp = __atomic_load_n(&gErdp0Pa, __ATOMIC_ACQUIRE) & ~0xFULL;
    if (!ringBase || !ringKv || !ringSize) {
        uint64_t erstba = __atomic_load_n(&gErstba0Pa, __ATOMIC_ACQUIRE);
        if (!erstba || !erdp) return;
        uint32_t erst[4] = {};
        if (!readPhysDwords(erstba, erst, 4u)) return;
        ringBase = (static_cast<uint64_t>(erst[0]) | (static_cast<uint64_t>(erst[1]) << 32)) & ~0x3FULL;
        ringSize = erst[2] & 0xFFFFu;
        if (!ringBase || ringSize == 0u || ringSize > 4096u || !isMappedRamPa(ringBase)) return;
        ringKv = phystokv(static_cast<addr64_t>(ringBase));
        if (!ringKv) return;
        __atomic_store_n(&gEvRing0Base, ringBase, __ATOMIC_RELEASE);
        __atomic_store_n(&gEvRing0Kv, ringKv, __ATOMIC_RELEASE);
        __atomic_store_n(&gEvRing0Size, ringSize, __ATOMIC_RELEASE);
    }
    if (!erdp || erdp < ringBase || erdp >= ringBase + static_cast<uint64_t>(ringSize) * 16ULL) return;

    uint64_t dcbaap = __atomic_load_n(&gDcbaapPa, __ATOMIC_ACQUIRE);
    uint32_t idx = static_cast<uint32_t>((erdp - ringBase) / 16ULL);
    uint32_t irqNow = __atomic_load_n(&jinghu_usb_irqs, __ATOMIC_RELAXED);
    uint32_t curCycle = 0u;

    /* Process only fresh events starting at ERDP0 (typically 1 event per IRQ), stopping on cycle flip */
    for (uint32_t k = 0u; k < 8u; ++k) {
        uint32_t eidx = (idx + k) % ringSize;
        uint64_t evPa = ringBase + static_cast<uint64_t>(eidx) * 16ULL;
        if (k == 0u || (evPa & 63ULL) == 0ULL) {
            flush_dcache64(evPa & ~63ULL, 64u, 1);
            __asm__ volatile("dsb sy" ::: "memory");
        }
        const uint32_t *ev = reinterpret_cast<const uint32_t *>(ringKv + static_cast<uint64_t>(eidx) * 16ULL);
        uint32_t dw3 = ev[3];
        uint32_t type = (dw3 >> 10) & 0x3Fu;
        if (type == 0u) break;
        if (k == 0u) {
            curCycle = dw3 & 1u;
        } else {
            uint32_t expectCycle = ((idx + k) >= ringSize) ? (curCycle ^ 1u) : curCycle;
            if ((dw3 & 1u) != expectCycle) break;
        }
        uint32_t dw2 = ev[2];
        if (k == 0u && type != 40u && (evPa != gLastEvPa || dw3 != gLastEvDw3)) {
            gLastEvPa = evPa;
            gLastEvDw3 = dw3;
            uint32_t cc = (dw2 >> 24) & 0xFFu;
            if ((cc != 1u && cc != 13u) || type == 34u) {
                uint32_t seq = __atomic_fetch_add(&gEvTraceWr, 1u, __ATOMIC_RELAXED);
                EvTraceEntry &et = gEvTrace[seq & (kTraceRingMax - 1u)];
                et.seq = seq + 1u;
                et.irqNum = irqNow;
                et.dw2 = dw2;
                et.dw3 = dw3;
                et.ptr = static_cast<uint64_t>(ev[0]) | (static_cast<uint64_t>(ev[1]) << 32);
            }
        }
        if (type == 33u) { /* Command Completion Event -> advance gCmdRingHead + invalidate Output Device Context */
            if (k == 0u) {
                uint64_t cmdPa = (static_cast<uint64_t>(ev[0]) | (static_cast<uint64_t>(ev[1]) << 32)) & ~0xFULL;
                uint64_t crcr = __atomic_load_n(&gCrcrPa, __ATOMIC_RELAXED);
                if (cmdPa && crcr) {
                    uint64_t cbase = crcr & ~0x3FFFULL;
                    if (cmdPa >= cbase && cmdPa < cbase + 16384ULL) {
                        uint64_t nextCmd = cbase + (((cmdPa - cbase) + 16ULL) & 0x3FFFULL);
                        __atomic_store_n(&gCmdRingHead, nextCmd, __ATOMIC_RELEASE);
                    }
                }
            }
            uint32_t slotId = (dw3 >> 24) & 0xFFu;
            if (dcbaap && slotId >= 1u && slotId <= 64u) {
                uint32_t dc[2] = {};
                if (readPhysDwords(dcbaap + static_cast<uint64_t>(slotId) * 8ULL, dc, 2u)) {
                    uint64_t devCtxPa = (static_cast<uint64_t>(dc[0]) | (static_cast<uint64_t>(dc[1]) << 32)) & ~0x3FULL;
                    if (devCtxPa) flushCachedDmaBufFast(devCtxPa, 4096u);
                }
            }
        } else if (type == 32u) { /* Transfer Event -> fast single-TRB invalidation */
            uint32_t evEp = (dw3 >> 16) & 0x1Fu;
            if (dw3 & (1u << 2)) { /* ED=1: invalidate only this endpoint's active DMA buffers */
                for (uint32_t s = 0u; s < kEpBufSlots; ++s) {
                    uint64_t bpa = gEpDmaBufs[evEp][s].pa;
                    uint32_t blen = gEpDmaBufs[evEp][s].len;
                    if (bpa && blen) flushCachedDmaBufFast(bpa, blen);
                }
            } else {
                uint64_t trbPa = (static_cast<uint64_t>(ev[0]) | (static_cast<uint64_t>(ev[1]) << 32)) & ~0xFULL;
                if (trbPa) {
                    invalidateTrbDataBufFast(trbPa);
                    /* Only Control EP0 (evEp==1) has a preceding Data Stage before Status Stage */
                    if (evEp == 1u) {
                        uint64_t pageBase = trbPa & ~0xFFFULL;
                        for (uint32_t back = 1u; back <= 4u; ++back) {
                            if (trbPa >= pageBase + static_cast<uint64_t>(back) * 16ULL) {
                                invalidateTrbDataBufFast(trbPa - static_cast<uint64_t>(back) * 16ULL);
                            }
                        }
                    }
                }
            }
        }
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

} // namespace

class JinghuDwc3Nub : public IOService {
    OSDeclareDefaultStructors(JinghuDwc3Nub)
    IOInterruptAction action = nullptr;
    OSObject *target = nullptr;
    void *refcon = nullptr;
    bool enabled = false;
    static JinghuDwc3Nub *volatile gActiveNub;
    static bool gLineAttached;

    static void primary(void *) {
        JinghuDwc3Nub *self = gActiveNub;
        uint32_t n = __atomic_add_fetch(&jinghu_usb_irqs, 1u, __ATOMIC_RELAXED);
        invalidateEventRing0DataBuffers();
        if (n == 1u || n == 100u) {
            uint32_t slot = (n == 1u) ? 0u : 1u;
            if (__atomic_load_n(&gIrqSnap[slot].captured, __ATOMIC_RELAXED) == 0u) {
                gIrqSnap[slot].irqNum = n;
                if (gXhciRegs) {
                    gIrqSnap[slot].usbsts = rd32(gXhciRegs, gCapLen + 0x04u);
                    gIrqSnap[slot].iman0  = rd32(gXhciRegs, gRtsOff + 0x20u);
                }
                uint64_t ev0 = __atomic_load_n(&gErdp0Pa, __ATOMIC_ACQUIRE) & ~0xFULL;
                if (ev0) (void)readPhysDwords(ev0, gIrqSnap[slot].ev0, 4u);
                uint64_t cr0 = __atomic_load_n(&gCrcrPa, __ATOMIC_ACQUIRE);
                if (cr0) (void)readPhysDwords(cr0, gIrqSnap[slot].cmd0, 4u);
                __atomic_store_n(&gIrqSnap[slot].captured, 1u, __ATOMIC_RELEASE);
            }
        }
        if (self && self->action) {
            self->action(self->target, self->refcon, self, 0);
        }
    }
    void unmask() {
        if (gActiveNub == this) armcpu_spi_mask(kDwc3Irq, !enabled);
    }
public:
    static void route(JinghuDwc3Nub *nub) {
        armcpu_spi_mask(kDwc3Irq, true);
        gActiveNub = nub;
        __asm__ volatile("dmb ish" ::: "memory");
        if (nub) nub->unmask();
    }
    IOReturn getInterruptType(int source, int *type) override {
        if (source != 0 || !type) return kIOReturnNoInterrupt;
        *type = kIOInterruptTypeLevel;
        return kIOReturnSuccess;
    }
    IOReturn registerInterrupt(int source, OSObject *owner, IOInterruptAction handler, void *context) override {
        if (source != 0 || !handler) return kIOReturnNoInterrupt;
        if (action) return kIOReturnNoResources;
        target = owner; refcon = context; action = handler; enabled = false;
        __asm__ volatile("dmb ish" ::: "memory");
        if (!gLineAttached) {
            if (armcpu_spi_attach(kDwc3Irq, false, primary, nullptr, nullptr, nullptr) != kIOReturnSuccess) {
                action = nullptr;
                return kIOReturnNoResources;
            }
            gLineAttached = true;
        }
        unmask();
        return kIOReturnSuccess;
    }
    IOReturn unregisterInterrupt(int source) override {
        if (source != 0) return kIOReturnNoInterrupt;
        enabled = false;
        unmask();
        action = nullptr; target = nullptr; refcon = nullptr;
        return kIOReturnSuccess;
    }
    IOReturn enableInterrupt(int source) override {
        if (source != 0) return kIOReturnNoInterrupt;
        enabled = true;
        unmask();
        return kIOReturnSuccess;
    }
    IOReturn disableInterrupt(int source) override {
        if (source != 0) return kIOReturnNoInterrupt;
        enabled = false;
        unmask();
        return kIOReturnSuccess;
    }
};
JinghuDwc3Nub *volatile JinghuDwc3Nub::gActiveNub = nullptr;
bool JinghuDwc3Nub::gLineAttached = false;
OSDefineMetaClassAndStructors(JinghuDwc3Nub, IOService)

class JinghuDwc3Xhci : public AppleUSBXHCI {
    OSDeclareDefaultStructors(JinghuDwc3Xhci)
public:
    bool start(IOService *provider) override {
        return AppleUSBXHCI::start(provider);
    }

#if defined(XHCI_CREATE_IO_BUFFER)
    IOBufferMemoryDescriptor *XHCI_CREATE_IO_BUFFER(uint32_t options, uint64_t capacity) override {
        return AppleUSBXHCI::XHCI_CREATE_IO_BUFFER(
            (options & ~static_cast<uint32_t>(kIOMapCacheMask)) | static_cast<uint32_t>(kIOMapWriteCombineCache),
            capacity);
    }
#endif

    void stop(IOService *provider) override {
        AppleUSBXHCI::stop(provider);
    }

#if defined(JINGHU_XHCI_HAS_INTR_HOOKS)
    IOReturn ringDoorbell(uint32_t slot, uint32_t target) override {
        __atomic_fetch_add(&jinghu_usb_db_calls, 1u, __ATOMIC_RELAXED);
        if (slot != 0u) {
            patchTransferRingOnDoorbell(slot, target, false);
        } else {
            flushCommandRingOnDoorbell();
        }
        thread_t me = current_thread();
        __atomic_store_n(&gDbHookThread, me, __ATOMIC_RELEASE);
        IOReturn rc = AppleUSBXHCI::ringDoorbell(slot, target);
        __atomic_store_n(&gDbHookThread, static_cast<thread_t>(nullptr), __ATOMIC_RELEASE);
        if (rc == kIOReturnSuccess) {
            if (gXhciRegs && slot <= 64u) {
                (void)rd32(gXhciRegs, gDbOff + slot * 4u);
            }
            __atomic_store_n(&gLastDbAbs, mach_absolute_time(), __ATOMIC_RELEASE);
        }
        return rc;
    }
#endif

    uint32_t XHCI_DESIRED_POWER() override { return 3u; }

    static inline uint32_t calcRel(void *base, uint32_t offset) {
        uintptr_t va = reinterpret_cast<uintptr_t>(base) + offset;
        uintptr_t baseVa = __atomic_load_n(&gXhciVaBase, __ATOMIC_ACQUIRE);
        if (baseVa == 0u && offset == 0u && (reinterpret_cast<uintptr_t>(base) & 0xFFFULL) == 0u) {
            baseVa = reinterpret_cast<uintptr_t>(base);
            __atomic_store_n(&gXhciVaBase, baseVa, __ATOMIC_RELEASE);
        }
        if (baseVa != 0u && va >= baseVa && va < baseVa + 0xC000u) {
            return static_cast<uint32_t>(va - baseVa);
        }
        return static_cast<uint32_t>(va & 0xFFFFu);
    }

#if defined(XHCI_READ32)
    uint32_t XHCI_READ32(void *base, uint32_t offset) override {
        const uint32_t rel = calcRel(base, offset);
        const uint32_t fakeBase = gFakeRtsOff + 0x40u;
        if (rel >= fakeBase && rel < fakeBase + 0x40u) {
            return gFakeIntrRegs[(rel - fakeBase) / 4u];
        }
        if (gFakeRtsOff != gRtsOff && rel >= gFakeRtsOff && rel < gFakeRtsOff + 0x40u && gXhciRegs) {
            return rd32(gXhciRegs, gRtsOff + (rel - gFakeRtsOff));
        }
        volatile uint32_t *at = reinterpret_cast<volatile uint32_t *>(static_cast<uint8_t *>(base) + offset);
        uint32_t v = *at;
        __asm__ volatile("dsb ld" ::: "memory");
        if (rel == 0x18u && gFakeRtsOff != gRtsOff) {
            return gFakeRtsOff;
        }
        /* XRING O1 silicon has MaxIntrs=1; report 3 so AppleUSBXHCI::start succeeds,
         * while ringDoorbell rewrites all Transfer TRB targets to Interrupter 0. */
        if (rel == 0x04u && (((v >> 8) & 0x7FFu) < 3u)) {
            v = (v & ~(0x7FFu << 8)) | (3u << 8);
        }
        return v;
    }
#endif

    uint64_t XHCI_READ64(void *base, uint32_t offset) override {
        const uint32_t rel = calcRel(base, offset);
        const uint32_t fakeBase = gFakeRtsOff + 0x40u;
        if (rel >= fakeBase && rel + 4u < fakeBase + 0x40u) {
            uint32_t idx = (rel - fakeBase) / 4u;
            return static_cast<uint64_t>(gFakeIntrRegs[idx]) | (static_cast<uint64_t>(gFakeIntrRegs[idx + 1u]) << 32);
        }
        if (gFakeRtsOff != gRtsOff && rel >= gFakeRtsOff && rel + 4u < gFakeRtsOff + 0x40u && gXhciRegs) {
            uint32_t hwOff = gRtsOff + (rel - gFakeRtsOff);
            uint64_t lo = rd32(gXhciRegs, hwOff);
            uint64_t hi = rd32(gXhciRegs, hwOff + 4u);
            return lo | (hi << 32);
        }
        volatile uint32_t *at = reinterpret_cast<volatile uint32_t *>(static_cast<uint8_t *>(base) + offset);
        uint64_t lo = at[0];
        uint64_t hi = at[1];
        __asm__ volatile("dsb ld" ::: "memory");
        return lo | (hi << 32);
    }

#if defined(XHCI_WRITE32)
    void XHCI_WRITE32(void *base, uint32_t offset, uint32_t value) override {
        const uint32_t rel = calcRel(base, offset);
        const uint32_t fakeBase = gFakeRtsOff + 0x40u;
        if (rel >= fakeBase && rel < fakeBase + 0x40u) {
            gFakeIntrRegs[(rel - fakeBase) / 4u] = value;
            return;
        }
        if (rel == gFakeRtsOff + 0x38u) {
            uint64_t cur = __atomic_load_n(&gErdp0Pa, __ATOMIC_RELAXED);
            __atomic_store_n(&gErdp0Pa, (cur & 0xFFFFFFFF00000000ULL) | value, __ATOMIC_RELEASE);
        } else if (rel == gFakeRtsOff + 0x3Cu) {
            uint64_t cur = __atomic_load_n(&gErdp0Pa, __ATOMIC_RELAXED);
            __atomic_store_n(&gErdp0Pa, (cur & 0x00000000FFFFFFFFULL) | (static_cast<uint64_t>(value) << 32), __ATOMIC_RELEASE);
        } else if (rel >= gDbOff && rel < gDbOff + 260u && (rel & 3u) == 0u) {
            if (current_thread() != __atomic_load_n(&gDbHookThread, __ATOMIC_ACQUIRE)) {
                uint32_t slot = (rel - gDbOff) / 4u;
                __atomic_fetch_add(&jinghu_usb_direct_db_calls, 1u, __ATOMIC_RELAXED);
                if (slot != 0u) {
                    patchTransferRingOnDoorbell(slot, value, true);
                } else {
                    flushCommandRingOnDoorbell();
                }
            }
        }
        if (gFakeRtsOff != gRtsOff && rel >= gFakeRtsOff && rel < gFakeRtsOff + 0x40u && gXhciRegs) {
            wr32(gXhciRegs, gRtsOff + (rel - gFakeRtsOff), value);
            return;
        }
        volatile uint32_t *at = reinterpret_cast<volatile uint32_t *>(static_cast<uint8_t *>(base) + offset);
        __asm__ volatile("dsb st" ::: "memory");
        *at = value;
        barrier();
    }
#endif

    void XHCI_WRITE64(void *base, uint32_t offset, uint64_t value) override {
        const uint32_t rel = calcRel(base, offset);
        const uint32_t fakeBase = gFakeRtsOff + 0x40u;
        if (rel >= fakeBase && rel + 4u < fakeBase + 0x40u) {
            uint32_t idx = (rel - fakeBase) / 4u;
            gFakeIntrRegs[idx] = static_cast<uint32_t>(value);
            gFakeIntrRegs[idx + 1u] = static_cast<uint32_t>(value >> 32);
            return;
        }
        if (rel == gCapLen + 0x18u) {
            uint64_t pa = value & ~0x3FULL;
            __atomic_store_n(&gCrcrPa, pa, __ATOMIC_RELEASE);
            __atomic_store_n(&gCmdRingHead, pa, __ATOMIC_RELEASE);
            if (pa) { (void)markXhciPageNonCacheable(pa); flushValidDmaBuf(pa, 16384u); }
            if ((gLogged64Mask & 1u) == 0u) {
                gLogged64Mask |= 1u;
                printf("[JINGHU_USB] wr64 CRCR=0x%llx\n", static_cast<unsigned long long>(value));
            }
        } else if (rel == gCapLen + 0x30u) {
            uint64_t pa = value & ~0x3FULL;
            __atomic_store_n(&gDcbaapPa, pa, __ATOMIC_RELEASE);
            if (pa) { markXhciPageNonCacheable(pa); flushValidDmaBuf(pa, 4096u); }
            if ((gLogged64Mask & 2u) == 0u) {
                gLogged64Mask |= 2u;
                printf("[JINGHU_USB] wr64 DCBAAP=0x%llx\n", static_cast<unsigned long long>(value));
            }
        } else if (rel == gFakeRtsOff + 0x30u) {
            uint64_t pa = value & ~0x3FULL;
            __atomic_store_n(&gErstba0Pa, pa, __ATOMIC_RELEASE);
            if (pa) {
                markXhciPageNonCacheable(pa);
                flushValidDmaBuf(pa, 4096u);
                uint32_t erst[4] = {};
                if (readPhysDwords(pa, erst, 4u)) {
                    uint64_t rb = (static_cast<uint64_t>(erst[0]) | (static_cast<uint64_t>(erst[1]) << 32)) & ~0x3FULL;
                    uint32_t rsz = erst[2] & 0xFFFFu;
                    if (rb && rsz > 0u && rsz <= 4096u && isMappedRamPa(rb)) {
                        __atomic_store_n(&gEvRing0Base, rb, __ATOMIC_RELEASE);
                        __atomic_store_n(&gEvRing0Kv, phystokv(static_cast<addr64_t>(rb)), __ATOMIC_RELEASE);
                        __atomic_store_n(&gEvRing0Size, rsz, __ATOMIC_RELEASE);
                        (void)markXhciPageNonCacheable(rb);
                        flushValidDmaBuf(rb, 16384u);
                    }
                }
            }
            if ((gLogged64Mask & 4u) == 0u) {
                gLogged64Mask |= 4u;
                printf("[JINGHU_USB] wr64 ERSTBA0=0x%llx\n", static_cast<unsigned long long>(value));
            }
        } else if (rel == gFakeRtsOff + 0x38u) {
            uint64_t pa = value & ~0xFULL;
            __atomic_store_n(&gErdp0Pa, pa, __ATOMIC_RELEASE);
            if ((gLogged64Mask & 8u) == 0u) {
                gLogged64Mask |= 8u;
                printf("[JINGHU_USB] wr64 ERDP0=0x%llx\n", static_cast<unsigned long long>(value));
            }
        }
        /* DWC3 write-64-hi-lo-quirk: write high 32 bits FIRST so Bank 1 34-bit
         * addresses (0x1_xxxx_xxxx..0x2_xxxx_xxxx) never trigger a low-half fetch
         * with high=0 (which causes instant USBSTS.HSE on ERSTBA/CRCR). */
        volatile uint32_t *at = reinterpret_cast<volatile uint32_t *>(static_cast<uint8_t *>(base) + offset);
        if (gFakeRtsOff != gRtsOff && rel >= gFakeRtsOff && rel + 4u < gFakeRtsOff + 0x40u && gXhciRegs) {
            uint32_t hwOff = gRtsOff + (rel - gFakeRtsOff);
            at = reinterpret_cast<volatile uint32_t *>(reinterpret_cast<volatile uint8_t *>(gXhciRegs) + hwOff);
        }
        __asm__ volatile("dsb st" ::: "memory");
        at[1] = static_cast<uint32_t>(value >> 32);
        barrier();
        at[0] = static_cast<uint32_t>(value);
        barrier();
    }
};
OSDefineMetaClassAndStructors(JinghuDwc3Xhci, AppleUSBXHCI)

namespace {

static const char kPmForcedKey[] = "jinghu-usb-pm-forced";

static void attachNubPower(JinghuDwc3Nub *nub) {
    static IOPMPowerState kStates[2] = {
        {1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        {1, kIOPMDeviceUsable, kIOPMPowerOn, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    };
    IOService *platform = IOService::getPlatform();
    if (!nub || !platform) return;
    nub->PMinit();
    platform->joinPMtree(nub);
    if (nub->registerPowerDriver(nub, kStates, 2) == kIOReturnSuccess) {
        nub->makeUsable();
        nub->changePowerStateTo(1);
        nub->changePowerStateToPriv(1);
    }
}

static void walkHostTreePower(IOService *parent, unsigned depth, uint32_t &ports, uint32_t &devs) {
    if (!parent || depth > 12u) return;
    OSIterator *it = parent->getChildIterator(gIOServicePlane);
    if (!it) return;
    while (OSObject *obj = it->getNextObject()) {
        IOService *svc = OSDynamicCast(IOService, obj);
        if (!svc || svc->isInactive() || svc->metaCast("IOUserClient")) continue;
        bool hasPm = (svc->getProperty("IOPowerManagement") != nullptr);
        if (svc->metaCast("AppleUSBHostPort")) {
            ++ports;
            if (hasPm && (!svc->getProperty(kPmForcedKey) || svc->getPowerState() < 3)) {
                svc->makeUsable();
                (void)svc->changePowerStateTo(3);
                (void)svc->changePowerStateToPriv(3);
                if (!svc->getProperty(kPmForcedKey)) {
                    if (svc->getPowerState() < 3) {
                        (void)svc->powerStateWillChangeTo(kIOPMPowerOn, 3, svc);
                        (void)svc->setPowerState(3, svc);
                        (void)svc->powerStateDidChangeTo(kIOPMPowerOn, 3, svc);
                    }
                    svc->setProperty(kPmForcedKey, kOSBooleanTrue);
                }
            }
        } else if (svc->metaCast("IOUSBHostDevice")) {
            ++devs;
            if (hasPm && svc->getPowerState() < 2) {
                svc->makeUsable();
                (void)svc->changePowerStateTo(2);
                (void)svc->changePowerStateToPriv(2);
                if (!svc->getProperty(kPmForcedKey)) {
                    (void)svc->powerStateDidChangeTo(kIOPMPowerOn, 3, parent);
                    (void)svc->setPowerState(2, svc);
                    svc->setProperty(kPmForcedKey, kOSBooleanTrue);
                }
            }
        } else if (hasPm && !svc->getProperty(kPmForcedKey)) {
            unsigned long targetPs = svc->maxCapabilityForDomainState(kIOPMPowerOn);
            if (targetPs > 0 && svc->getPowerState() < targetPs) {
                svc->makeUsable();
                (void)svc->changePowerStateTo(targetPs);
                (void)svc->changePowerStateToPriv(targetPs);
                (void)svc->powerStateWillChangeTo(kIOPMPowerOn, targetPs, svc);
                (void)svc->setPowerState(targetPs, svc);
                (void)svc->powerStateDidChangeTo(kIOPMPowerOn, targetPs, svc);
            }
            svc->setProperty(kPmForcedKey, kOSBooleanTrue);
        }
        walkHostTreePower(svc, depth + 1u, ports, devs);
    }
    it->release();
}

static void jinghuUsbWorker(void *, wait_result_t)
{
    IOSleep(4000);
    if (!bringUpXringUsbHost()) {
        thread_terminate(current_thread());
        return;
    }

    OSReturn loaded = OSKextLoadKextWithIdentifier("com.apple.driver.usb.AppleUSBXHCI");
    printf("[JINGHU_USB] AppleUSBXHCI kext load=0x%x\n", loaded);
    if (loaded != kOSReturnSuccess && loaded != kOSKextReturnStartStopError) {
        jinghu_usb_stage = 90u;
        thread_terminate(current_thread());
        return;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        jinghu_usb_stage = 91u;
        thread_terminate(current_thread());
        return;
    }
    jinghu_usb_xhci_static_init();
    if (OSMetaClass::postModLoad(handle) != kOSReturnSuccess) {
        jinghu_usb_stage = 92u;
        thread_terminate(current_thread());
        return;
    }
    jinghu_usb_stage = 6u;

    __atomic_store_n(&gHostActive, true, __ATOMIC_RELEASE);
    JinghuDwc3Nub *nub = OSTypeAlloc(JinghuDwc3Nub);
    IODeviceMemory *range = IODeviceMemory::withRange(kDwc3Pa, 0xC000u);
    const OSObject *rangeObj = range;
    OSArray *ranges = range ? OSArray::withObjects(&rangeObj, 1) : nullptr;
    OSData *zero = OSData::withBytes("\0\0\0\0", 4);
    JinghuDwc3Xhci *host = nullptr;
    bool done = false;

    if (nub && nub->init() && ranges && zero) {
        nub->setDeviceMemory(ranges);
        nub->setName("usb-host0");
        nub->setProperty("bus-number", zero);
        nub->setProperty("kUSBWakeExtraCurrentLimit", 1000ULL, 32);
        if (nub->attach(IOService::getPlatform())) {
            attachNubPower(nub);
            nub->registerService();
            JinghuDwc3Nub::route(nub);
            host = OSTypeAlloc(JinghuDwc3Xhci);
            if (host && host->init() && host->attach(nub)) {
                /* Enable AppleUSBHostController/AppleUSBXHCI error+enum logging (bits 0,1 + 30) */
                *reinterpret_cast<uint32_t *>(reinterpret_cast<uint8_t *>(host) + 0x534u) |= 0x40000003u;
                done = host->start(nub);
                if (!done) {
                    host->detach(nub);
                    OSSafeReleaseNULL(host);
                } else {
                    host->registerService();
                    host->makeUsable();
                    (void)host->changePowerStateTo(3);
                    (void)host->changePowerStateToPriv(3);
                    for (unsigned w = 0; w < 20u && host->getPowerState() < 3; ++w) IOSleep(10);
                    unsigned long psBefore = host->getPowerState();
                    if (psBefore < 3) {
                        (void)host->powerStateWillChangeTo(kIOPMPowerOn, 3, host);
                        (void)host->setPowerState(3, host);
                        (void)host->powerStateDidChangeTo(kIOPMPowerOn, 3, host);
                    }
                    IOSleep(50);
                    const uint8_t *raw = reinterpret_cast<const uint8_t *>(host);
                    uint32_t avail    = *reinterpret_cast<const uint32_t *>(raw + 0x2B0u);
                    uint8_t  pCreated = *reinterpret_cast<const uint8_t  *>(raw + 0x544u);
                    uint64_t pArr     = *reinterpret_cast<const uint64_t *>(raw + 0x548u);
                    uint32_t pCnt     = *reinterpret_cast<const uint32_t *>(raw + 0x550u);
                    uint64_t extC     = *reinterpret_cast<const uint64_t *>(raw + 0x650u);
                    printf("[JINGHU_USB] host ps=%lu->%u avail=%u pCreated=%u pCnt=%u pArr=0x%llx extC=0x%llx\n",
                           psBefore, static_cast<unsigned>(host->getPowerState()), avail, pCreated, pCnt,
                           static_cast<unsigned long long>(pArr), static_cast<unsigned long long>(extC));
                    if (pCreated == 0u || pArr == 0u) {
                        IOReturn drc = host->powerStateDidChangeTo(kIOPMPowerOn, 3, host);
                        IOSleep(50);
                        pCreated = *reinterpret_cast<const uint8_t  *>(raw + 0x544u);
                        pArr     = *reinterpret_cast<const uint64_t *>(raw + 0x548u);
                        pCnt     = *reinterpret_cast<const uint32_t *>(raw + 0x550u);
                        printf("[JINGHU_USB] forced powerStateDidChangeTo rc=0x%x -> pCreated=%u pCnt=%u pArr=0x%llx\n",
                               drc, pCreated, pCnt, static_cast<unsigned long long>(pArr));
                    }
                    if (pArr != 0u && pCnt > 0u && pCnt <= 8u) {
                        auto *ptrs = reinterpret_cast<IOService *const *>(static_cast<uintptr_t>(pArr));
                        for (uint32_t pi = 0; pi < pCnt; ++pi) {
                            printf("[JINGHU_USB] _ports[%u]=%p (%s)\n",
                                   pi, ptrs[pi], ptrs[pi] ? ptrs[pi]->getMetaClass()->getClassName() : "null");
                        }
                    }
                    if (OSIterator *cit = host->getChildIterator(gIOServicePlane)) {
                        unsigned ci = 0;
                        while (OSObject *obj = cit->getNextObject()) {
                            IOService *svc = OSDynamicCast(IOService, obj);
                            if (svc && ci < 8u) {
                                printf("[JINGHU_USB] child[%u]=%s (%s) ps=%u\n",
                                       ci++, svc->getName(), svc->getMetaClass()->getClassName(),
                                       static_cast<unsigned>(svc->getPowerState()));
                            }
                        }
                        cit->release();
                    }
                    jinghu_usb_stage = 7u;
                }
            }
        }
    }
    OSSafeReleaseNULL(ranges);
    OSSafeReleaseNULL(range);
    OSSafeReleaseNULL(zero);
    printf("[JINGHU_USB] AppleUSBXHCI publish done=%u stage=%u\n", done ? 1u : 0u, jinghu_usb_stage);

    if (!done || !host) {
        thread_terminate(current_thread());
        return;
    }

    /* Keep newly attached USB hubs/HID/MSC devices powered on every 1 s,
     * print captured IRQ snapshots safely in thread context, and enable
     * 5V OTG boost dynamically if PC cable is unplugged after boot. */
    uint32_t lastPorts = 0xFFFFFFFFu, lastDevs = 0xFFFFFFFFu, tick = 0u;
    uint32_t dbPrintCount = 0u, evPrintCount = 0u;
    for (;;) {
        for (uint32_t s = 0u; s < 2u; ++s) {
            if (__atomic_load_n(&gIrqSnap[s].captured, __ATOMIC_ACQUIRE) != 0u &&
                gIrqSnap[s].printed == 0u) {
                gIrqSnap[s].printed = 1u;
                printf("[JINGHU_USB] irq#%u sts=0x%x iman=0x%x ev0=(%08x,%08x,%08x,%08x) cmd0=(%08x,%08x,%08x,%08x)\n",
                       gIrqSnap[s].irqNum, gIrqSnap[s].usbsts, gIrqSnap[s].iman0,
                       gIrqSnap[s].ev0[0], gIrqSnap[s].ev0[1], gIrqSnap[s].ev0[2], gIrqSnap[s].ev0[3],
                       gIrqSnap[s].cmd0[0], gIrqSnap[s].cmd0[1], gIrqSnap[s].cmd0[2], gIrqSnap[s].cmd0[3]);
            }
        }
        /* Flush bounded Doorbell & non-MFINDEX Event traces in thread context */
        uint32_t dbWr = __atomic_load_n(&gDbTraceWr, __ATOMIC_ACQUIRE);
        if (dbWr > gDbTraceRd + kTraceRingMax) gDbTraceRd = dbWr - kTraceRingMax;
        while (gDbTraceRd < dbWr) {
            DbTraceEntry e = gDbTrace[gDbTraceRd & (kTraceRingMax - 1u)];
            ++gDbTraceRd;
            if (e.dci > 1u && dbPrintCount < 8u) {
                ++dbPrintCount;
                printf("[JINGHU_USB] db#%u s=%u dci=%u dir=%u rw+%u st=%u deq=0x%llx buf=0x%llx(ca=0x%x)\n",
                       e.seq, e.slot, e.dci, e.direct, e.rwDelta, e.epState,
                       static_cast<unsigned long long>(e.trDeq),
                       static_cast<unsigned long long>(e.lastBuf), e.bufCa);
            }
        }
        uint32_t evWr = __atomic_load_n(&gEvTraceWr, __ATOMIC_ACQUIRE);
        if (evWr > gEvTraceRd + kTraceRingMax) gEvTraceRd = evWr - kTraceRingMax;
        while (gEvTraceRd < evWr) {
            EvTraceEntry et = gEvTrace[gEvTraceRd & (kTraceRingMax - 1u)];
            ++gEvTraceRd;
            uint32_t ty = (et.dw3 >> 10) & 0x3Fu;
            uint32_t cc = (et.dw2 >> 24) & 0xFFu;
            uint32_t sl = (et.dw3 >> 24) & 0xFFu;
            uint32_t ep = (et.dw3 >> 16) & 0x1Fu;
            uint32_t ed = (et.dw3 >> 2) & 1u;
            if (((cc != 1u && cc != 13u) || ty == 34u) && evPrintCount < 16u) {
                ++evPrintCount;
                printf("[JINGHU_USB] ev#%u irq=%u ty=%u cc=%u s=%u ep=%u ed=%u rem=%u p=0x%llx\n",
                       et.seq, et.irqNum, ty, cc, sl, ep, ed, et.dw2 & 0xFFFFFFu,
                       static_cast<unsigned long long>(et.ptr));
            }
        }
        if (tick == 35u || tick == 55u || tick == 75u) {
            uint64_t dcbaap = __atomic_load_n(&gDcbaapPa, __ATOMIC_ACQUIRE);
            uint32_t dc[2] = {};
            if (dcbaap && readPhysDwords(dcbaap + 8ULL, dc, 2u)) {
                uint64_t devCtx = (static_cast<uint64_t>(dc[0]) | (static_cast<uint64_t>(dc[1]) << 32)) & ~0x3FULL;
                if (devCtx) {
                    for (uint32_t dci = 1u; dci <= 7u; ++dci) {
                        uint32_t epw[4] = {};
                        if (readPhysDwords(devCtx + static_cast<uint64_t>(dci) * gCtxSize, epw, 4u)) {
                            uint32_t st = epw[0] & 7u;
                            uint32_t ety = (epw[1] >> 3) & 7u;
                            if (st != 0u || ety != 0u) {
                                uint64_t dq = (static_cast<uint64_t>(epw[2]) & ~0xFULL) | (static_cast<uint64_t>(epw[3]) << 32);
                                uint32_t trb[4] = {};
                                (void)readPhysDwords(dq, trb, 4u);
                                printf("[JINGHU_USB] ep[1:%u] t=%us st=%u ty=%u deq=0x%llx(c=%u) ddb=%u trb=(%08x,%08x,%08x,%08x)\n",
                                       dci, tick, st, ety, static_cast<unsigned long long>(dq), epw[2] & 1u,
                                       jinghu_usb_direct_db_calls, trb[0], trb[1], trb[2], trb[3]);
                            }
                        }
                    }
                }
            }
        }
        if (gXhciRegs) {
            uint32_t capLen = rd32(gXhciRegs, 0x00u) & 0xFFu;
            if (capLen >= 0x20u && capLen <= 0x100u && (capLen & 3u) == 0u) {
                jinghu_usb_portsc1 = rd32(gXhciRegs, capLen + 0x400u);
                jinghu_usb_portsc2 = rd32(gXhciRegs, capLen + 0x410u);
            }
        }
        if (gTcpcOk && gI2c6 && !__atomic_load_n(&gOtgCycleBusy, __ATOMIC_ACQUIRE)) {
            static uint32_t otgEmptyTicks = 0u;
            uint8_t pstat = 0u, cc = 0u, role = 0u, r99 = 0u;
            jinghu_i2c6_lock();
            bool rdOk = i2cReadBytes(gI2c6, kSc660xAddr, kTcpcPowerStat, &pstat, 1u) &&
                        i2cReadBytes(gI2c6, kSc660xAddr, kTcpcCcStat, &cc, 1u) &&
                        i2cReadBytes(gI2c6, kSc660xAddr, kTcpcRoleCtrl, &role, 1u);
            if (rdOk) (void)i2cReadBytes(gI2c6, kSc660xAddr, kTcpcScIntMask1, &r99, 1u);
            jinghu_i2c6_unlock();
            if (rdOk) {
                static uint32_t lastTcpcSig = 0xFFFFFFFFu;
                static uint32_t tcpcLogCnt = 0u;
                static uint32_t ccHist[6] = {};
                static uint32_t ccHistCnt = 0u;
                const uint32_t tcpcSig = (static_cast<uint32_t>(role) << 16) |
                                         (static_cast<uint32_t>(cc) << 8) |
                                         static_cast<uint32_t>(pstat);
                if (tcpcSig != lastTcpcSig || tick == 20u) {
                    if (tcpcSig != lastTcpcSig) {
                        lastTcpcSig = tcpcSig;
                        ccHist[ccHistCnt % 6u] = tcpcSig | (gOtgBoostOn ? 0x01000000u : 0u);
                        ccHistCnt++;
                        if (tcpcLogCnt < 40u) {
                            tcpcLogCnt++;
                            printf("[JINGHU_USB] cc_chg r=0x%02x cc=0x%02x ps=0x%02x r99=0x%02x otg=%u q4=%u drp=%u\n",
                                   role, cc, pstat, r99, gOtgBoostOn ? 1u : 0u, gQuirk4Done ? 1u : 0u, gDrpArmed ? 1u : 0u);
                        }
                    }
                    char udiag[256] = {};
                    snprintf(udiag, sizeof(udiag),
                             "r=%02x cc=%02x ps=%02x r99=%02x otg=%u q4=%u drp=%u p1=%x p2=%x h=%u[%06x,%06x,%06x,%06x]",
                             role, cc, pstat, r99, gOtgBoostOn ? 1u : 0u, gQuirk4Done ? 1u : 0u, gDrpArmed ? 1u : 0u,
                             jinghu_usb_portsc1, jinghu_usb_portsc2,
                             ccHistCnt, ccHist[0] & 0xFFFFFFu, ccHist[1] & 0xFFFFFFu,
                             ccHist[2] & 0xFFFFFFu, ccHist[3] & 0xFFFFFFu);
                    host->setProperty("jinghu-usb-diag", udiag);
                }
                uint8_t cc1 = 0u, cc2 = 0u;
                sc660xFilterCc(role, cc, cc1, cc2);
                if (gOtgBoostOn) {
                    /* Source mode active: drop OTG and re-arm DRP (0x55+0x99) once peripheral detaches */
                    const bool ccOpen = ((cc & 0x20u) != 0u) || (cc1 != 2u && cc2 != 2u);
                    if (ccOpen && jinghu_usb_devs == 0u) {
                        otgEmptyTicks++;
                        if (otgEmptyTicks >= 3u) { /* 750ms debounce */
                            otgEmptyTicks = 0u;
                            printf("[JINGHU_USB] USB peripheral detached (cc=0x%02x) -> OTG OFF + DRP 0x55\n", cc);
                            disableOtg5vBoostAndArmDrp(true);
                            notifyBatteryUsbChange();
                        }
                    } else {
                        otgEmptyTicks = 0u;
                    }
                } else {
                    otgEmptyTicks = 0u;
                    const bool extNow = ((pstat & 0x04u) != 0u) && ((pstat & 0x10u) == 0u);
                    const bool snkAttached = ((cc & 0x20u) == 0u) && ((cc & 0x10u) != 0u) && (cc1 != 0u || cc2 != 0u);
                    const bool srcRdAttached = !extNow && ((cc & 0x20u) == 0u) && ((cc & 0x10u) == 0u) &&
                                               (cc1 == 2u || cc2 == 2u);
                    if (extNow || snkAttached) {
                        bool wasExt = (jinghu_usb_vbus_ext != 0u);
                        jinghu_usb_vbus_ext = 1u;
                        gDrpArmed = false;
                        if (role != 0x0Au) {
                            uint8_t orient = (cc2 > cc1) ? 1u : 0u;
                            jinghu_i2c6_lock();
                            uint8_t r90 = 0u;
                            (void)i2cWrite8(gI2c6, kSc660xAddr, kTcpcScIntMask1, static_cast<uint8_t>(r99 | 0x02u), 90u, 160u);
                            if (i2cReadBytes(gI2c6, kSc660xAddr, 0x90u, &r90, 1u)) {
                                (void)i2cWrite8(gI2c6, kSc660xAddr, 0x90u, static_cast<uint8_t>(r90 & ~0x08u), 90u, 160u);
                            }
                            (void)i2cWrite8(gI2c6, kSc660xAddr, kTcpcRoleCtrl, 0x0Au, 90u, 160u);
                            (void)i2cWrite8(gI2c6, kSc660xAddr, kTcpcCtrl, orient, 90u, 160u);
                            (void)i2cWrite8(gI2c6, kSc660xAddr, kTcpcCommand,  0x55u, 90u, 160u);
                            jinghu_i2c6_unlock();
                            printf("[JINGHU_USB] charger/host attached (cc=0x%02x ps=0x%02x orient=%u) -> Sink Rd/Rd\n", cc, pstat, orient);
                            notifyBatteryUsbChange();
                        } else if (!wasExt) {
                            notifyBatteryUsbChange();
                        }
                    } else if (srcRdAttached) {
                        uint8_t orient = (cc2 > cc1) ? 1u : 0u;
                        jinghu_usb_vbus_ext = 0u;
                        printf("[JINGHU_USB] USB peripheral attached (cc=0x%02x orient=%u) -> enabling 5V OTG boost\n", cc, orient);
                        enableOtg5vBoost(true, orient, false);
                        notifyBatteryUsbChange();
                    } else {
                        bool wasExt = (jinghu_usb_vbus_ext != 0u);
                        jinghu_usb_vbus_ext = 0u;
                        /* Arm DRP ONCE (including Quirk #4 if booted with charger attached); NEVER re-arm
                         * every 250ms while role==0x55 && gDrpArmed, which aborted SC660X DRP toggle! */
                        if (role != 0x55u || !gDrpArmed || !gQuirk4Done || (r99 & 0x02u) != 0u) {
                            printf("[JINGHU_USB] port idle/detached (r=0x%02x cc=0x%02x ps=0x%02x r99=0x%02x q4=%u) -> DRP 0x55 Look4Connection\n",
                                   role, cc, pstat, r99, gQuirk4Done ? 1u : 0u);
                            disableOtg5vBoostAndArmDrp(true);
                            if (wasExt) notifyBatteryUsbChange();
                        }
                    }
                }
            }
        }
        uint32_t ports = 0, devs = 0;
        walkHostTreePower(host, 0, ports, devs);
        jinghu_usb_ports = ports;
        jinghu_usb_devs = devs;
        if (tick == 20u || tick == 80u || ports != lastPorts || devs != lastDevs) {
            lastPorts = ports;
            lastDevs = devs;
            uint8_t cc = 0, pstat = 0, role = 0, ptnSt[2] = {};
            if (gTcpcOk && gI2c6 && !__atomic_load_n(&gOtgCycleBusy, __ATOMIC_ACQUIRE)) {
                jinghu_i2c6_lock();
                (void)i2cReadBytes(gI2c6, kSc660xAddr, kTcpcRoleCtrl, &role, 1u);
                (void)i2cReadBytes(gI2c6, kSc660xAddr, kTcpcCcStat, &cc, 1u);
                (void)i2cReadBytes(gI2c6, kSc660xAddr, kTcpcPowerStat, &pstat, 1u);
                jinghu_i2c6_unlock();
            }
            if (gPtnOk && gI2c12) {
                (void)i2cReadBytes(gI2c12, kPtn3222Addr, 0x0Fu, ptnSt, 2u, 0x58u, 0xA4u);
            }
            uint32_t cmd = gXhciRegs ? rd32(gXhciRegs, gCapLen + 0x00u) : 0u;
            uint32_t sts = gXhciRegs ? rd32(gXhciRegs, gCapLen + 0x04u) : 0u;
            printf("[JINGHU_USB] mon t=%us otg=%u nc=%u fh=%u/%u p=%u d=%u cmd=0x%x sts=0x%x p1=0x%x p2=0x%x tcpc(r=0x%02x,cc=0x%02x,ps=0x%02x) ptn(dev=0x%02x,lnk=0x%02x)\n",
                   tick / 4u, gOtgBoostOn ? 1u : 0u, jinghu_usb_nc_pages, gFastDbHits, gSlowDbHits, ports, devs, cmd, sts,
                   jinghu_usb_portsc1, jinghu_usb_portsc2, role, cc, pstat, ptnSt[0], ptnSt[1]);
        }
        ++tick;
        IOSleep(250);
    }
}

} // namespace

extern "C" void sheng_usb_probe(void)
{
    unsigned enabled = 0u;
    if (!PE_parse_boot_argn("usb", &enabled, sizeof(enabled)) || enabled == 0u || gUsbStarted) {
        return;
    }
    gUsbStarted = true;
    thread_t th = nullptr;
    if (kernel_thread_start(jinghuUsbWorker, nullptr, &th) == KERN_SUCCESS && th != nullptr) {
        thread_deallocate(th);
    }
}
