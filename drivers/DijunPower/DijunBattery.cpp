// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * JinghuBattery.cpp — Xiaomi Pad 7 Ultra (jinghu / O80 / XRING O1)
 * macOS 27.3 IOPMPowerSource for bq27z561 Fuel Gauge (I2C20 / I2C9) + SC6601A (I2C6).
 *
 * Hardware Safety Invariants:
 *   1. Strictly READ-ONLY I2C: NEVER writes charger control / OTG / ship-mode registers.
 *   2. I2C6 (SC6601A @ 0x61) is serialized with JinghuUsbXhci (SC660X @ 0x62) via jinghu_i2c6_lock().
 *   3. Sets AppleRawExternalConnected so macOS 27.3 powerd updates displayed % live while charging.
 *   4. Populates all IOPMPowerSource properties and calls updateStatus() BEFORE registerService().
 */

#include "XringBatteryCore.h"
#include "XringI2c.h"
#include "XringPdSinkCore.h"
#include "XringMiPpsAuthCore.h"
#include "XringChargePumpCore.h"

#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <kern/thread.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSharedPtr.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

extern kmod_info_t g_kernel_kmod_info;

extern "C" {
int printf(const char *fmt, ...);
void jinghu_i2c6_lock(void);
void jinghu_i2c6_unlock(void);
bool jinghu_usb_otg_boost_active(void) __attribute__((weak_import));
void jinghu_usb_set_vbusp_gpio(bool isolateBuck) __attribute__((weak_import));
bool jinghu_usb_get_vbusp_gpio(void) __attribute__((weak_import));
void jinghu_cp_set_otg_mode(bool otgOn);
void jinghu_battery_static_init(void) __asm__("__GLOBAL__sub_I_DijunBattery.cpp");

volatile uint32_t xring_batt_ready    = 0u;
volatile uint32_t xring_batt_fg_mask  = 0u;
volatile uint32_t xring_batt_soc      = 0u;
volatile uint32_t xring_batt_mv       = 0u;
volatile int32_t  xring_batt_ma       = 0;
volatile uint32_t xring_batt_charging = 0u;
volatile uint32_t xring_batt_ext      = 0u;
volatile int32_t  xring_batt_temp_c10 = 0;
}

namespace {

constexpr uint32_t kPeriCrgI2c6Bit  = 6u;
constexpr uint32_t kPeriCrgI2c20Bit = 14u; /* Verified in peri_crg.h */
constexpr uint32_t kPollIntervalMs  = 1000u; /* 1s live battery & instant-kick hot-plug refresh */

/* Verified directly from stock jinghu subpmic_sc6601a_driver.ko disassembly & reg_fields:
 *   REG 0x07 (HK_CTRL):  bit3=WD_TIME_RST, bits[2:0]=WD_TIMER (5 = 40s hardware fallback)
 *   REG 0x32 (ICHG_CC):  bits[6:0] = ma / 50 (50 mA/step, max 3600 mA)
 *   REG 0x33 (VINDPM):   bits[3:0] = table idx (5=4500mV, 10=8200mV), bit4=VINDPM_DIS(0)
 *   REG 0x34 (IINDPM):   bits[5:0] = (ma - 100) / 50 (50 mA/step, 100..3250 mA)
 *   REG 0x3C (CHG_CTRL): bit7=HIZ_EN(0), bit5=DIS_BUCKCHG_PATH(0), bit1=BOOST_EN(0), bit0=CHG_EN(1)
 */
constexpr uint8_t  kScRegVacVbusOvp = 0x04u;
constexpr uint8_t  kScRegHkCtrl     = 0x07u;
constexpr uint8_t  kScRegHkAdcCtrl  = 0x0Fu;
constexpr uint8_t  kScRegIchgCc     = 0x32u;
constexpr uint8_t  kScRegVindpm     = 0x33u;
constexpr uint8_t  kScRegIindpm     = 0x34u;
constexpr uint8_t  kScRegIcoCtrl    = 0x35u;
constexpr uint8_t  kScRegChgCtrl    = 0x3Cu;
constexpr uint32_t kSafeIindpm5vMa  = 2000u; /* 5V/2A (10W) safe main buck cap */
constexpr uint32_t kSafeIchg5vMa    = 2000u;
constexpr uint32_t kSafeIindpm9vMa  = 3000u; /* 9V/3A (27W) & 12V/3A (36W) safe PD buck cap (< 3.25A chip max) */
constexpr uint32_t kSafeIchg9vMa    = 3500u; /* 3.5A buck charge current (< 0.6C on 6100mAh 1S, < 3.6A chip max) */
constexpr uint32_t kPdStage1BuckMaxMv = 12500u; /* Allow 9V/3A (27W) & 12V/3A (36W) Fixed PDO under 14V SC6601A+SC8585 OVP */

/* SC660X USB-IF TCPCI registers (I2C6 @ 0x62) — strictly active ONLY when OTG boost is OFF & VBUS present */
constexpr uint8_t  kTcpcAddr7       = 0x62u;
constexpr uint8_t  kTcpcRegAlertL   = 0x10u;
constexpr uint8_t  kTcpcRegAlertH   = 0x11u;
constexpr uint8_t  kTcpcRegTcpcCtrl = 0x19u;
constexpr uint8_t  kTcpcRegRoleCtrl = 0x1Au;
constexpr uint8_t  kTcpcRegCcStat   = 0x1Du;
constexpr uint8_t  kTcpcRegPwrStat  = 0x1Eu;
constexpr uint8_t  kTcpcRegMsgHdr   = 0x2Eu;
constexpr uint8_t  kTcpcRegRxDet    = 0x2Fu;
constexpr uint8_t  kTcpcRegRxCnt    = 0x30u;
constexpr uint8_t  kTcpcRegRxData   = 0x34u;
constexpr uint8_t  kTcpcRegTx       = 0x50u;
constexpr uint8_t  kTcpcRegTxCnt    = 0x51u;

/* Xiaomi 15S Pro (dijun / O2S) Single-Cell 1S Charge-Pump on I2C20:
 *   - SC8585 Master @ I2C20 0x6E (DEV_ID=0x85 @ 0x6E, 4:1 & 2:1 direct charge, 5s HW WDT)
 *   - cp-nlpm-gpio = GPIO3[26] = PAD_GPIO_107 (PERI_IOM 0x0BC < 0x800 PRJ-060 safe, active HIGH)
 *   - vbusp-gpio   = GPIO6[29] = PAD_GPIO_212 (shared with DijunUsbXhci)
 *   - SAFETY LAW: NEVER touch I2C9 or SC8510@0x69! */
constexpr uint8_t  kSc8585Addr7         = 0x6Eu;
constexpr uint64_t kPeriGpio3Pa         = 0xEC128000ULL;
constexpr uint32_t kPeriIomGpio107Off   = 0x0BCu;
constexpr uint32_t kGpio3BitNlpm        = 26u;
constexpr uint32_t kDijunBatOvpMv       = 4700u; /* dijun DTS bat-ovp-threshold (0x125c) */
constexpr uint32_t kDijunBatOvpAlmMv    = 4650u; /* dijun DTS bat-ovp-alarm-threshold (0x122a) */
constexpr uint32_t kDijunBusOcp4to1Ma   = 5000u; /* dijun DTS bus-ocp-threshold[0] (0x1388) */
constexpr uint32_t kDijunBusOcp2to1Ma   = 5500u; /* conservative < dijun DTS 5850mA (0x16da) */

enum CpModeState : uint8_t {
    kCpIdle       = 0u,
    kCpPpsRamping = 1u,
    kCpActive     = 2u,
    kCpCooldown   = 3u,
};

struct CpState {
    bool present = false;
    bool nlpmWoke = false;
    bool initedCp = false;
    bool vbuspIsolated = false;
    CpModeState state = kCpIdle;
    uint8_t activeRatio = 0u; /* 4 (4:1 ~80-90W) or 2 (2:1 ~45W) */
    uint8_t apdoPos = 0u;
    uint32_t apdoMinMv = 0u;
    uint32_t apdoMaxMv = 0u;
    uint32_t apdoMaxMa = 0u;
    uint32_t reqMv = 0u;
    uint32_t reqMa = 0u;
    uint32_t vbusMv = 0u;
    uint32_t ibusMa = 0u;
    uint32_t voutMv = 0u;
    uint32_t vbatMv = 0u;
    uint32_t tdieC10 = 0u; /* 0.1 C */
    uint8_t convStat = 0u; /* REG 0x0A: [4]=ERR_LO, [3]=ERR_HI, [1]=CP_SWITCHING */
    uint8_t ctrl1 = 0u;    /* REG 0x0B */
    uint32_t faultMask = 0u;
    uint8_t i2cErrs = 0u;
    uint8_t noSwitchTicks = 0u;
    uint8_t rampTicks = 0u;
    uint8_t ppsRejectCount = 0u;
    uint32_t cooldownUntilMs = 0u;
    uint32_t maxTargetMa4to1 = 4600u; /* ~80-85W default 4:1 cap (override via xring-cp-max-ma=) */
    uint32_t maxTargetMa2to1 = 4500u; /* ~40-45W default 2:1 cap */
    char lastReason[24] = "init";
    char diagStr[160] = "st=0";
};
static CpState gCp;
static IOLock *gI2c20Lock = nullptr;
static XringI2cBus *gBusCpGlobal = nullptr;

struct PdSinkState {
    bool initialized = false;
    bool ovp14Ready = false;
    bool lastDataRoleDfp = false;
    bool force5vSafe = false;
    bool softResetTried = false;
    uint8_t collapseCount = 0u;
    uint32_t last9vReqMs = 0u;
    uint32_t lastDetachMs = 0u;
    uint32_t reqMv = 5000u;
    uint32_t reqMa = 2000u;
    uint32_t ppsCount = 0u;
    uint32_t maxPpsMv = 0u;
    uint32_t maxPpsMa = 0u;
    uint32_t diagState = 0u;
    uint32_t rpMa = 0u;
    xring_pd_sink_ctx_t pdCtx = {};
    xring_mipps_auth_ctx_t mipps = {};
    char pdoSummary[160] = "none";
    char txRxDiag[96] = "none";
};
static PdSinkState gPdSink;
static uint32_t gSc8577Probe = 0u;
static uint32_t gSc8510Probe = 0u;
static uint32_t gFgProbeDiag = 0u;
static uint64_t gScRegDiag   = 0ULL;
static uint64_t gScAdcDiag   = 0ULL;
static char gSc8577Dump[4][80] = { "none", "none", "none", "none" };

/* Strictly READ-ONLY NU1652 Wireless Charging RX Telemetry on DW APB I2C4 @ 0x41 (dijun_live.dts)
 * Safety Iron Law:
 *   - ONLY 7-bit address 0x41 (NU1652). NEVER touch 0x43 (CS40L26A) or any other I2C4 slave!
 *   - Strictly READ-ONLY (16-bit BE reg addr): NEVER writes MTP/FW/control regs (0x0017..0x001F, 0x1000, 0x2017, 0x2020)!
 *   - PRJ-060 Firewall: PERI_CRG bit 4 (< 0x800), PERI_IOM +0x6C/+0x70 = MUX 1 (I2C4, < 0x800).
 *   - Wireless pad presence truth: dijun_live.dts pwr-det-int = GPIO2[15] (0xE000C100 EXT_PORT+0x50 bit 15, RO)! */
constexpr uint64_t kDwI2c4Pa             = 0xEC104000ULL;
constexpr uint64_t kPeriIomPa            = 0xEC130000ULL;
constexpr uint64_t kLpisGpio2Pa          = 0xE000C100ULL;
constexpr uint32_t kGpio2BitWlsPwrDet    = 15u;
constexpr uint32_t kPeriCrgI2c4Bit       = 4u;
constexpr uint32_t kPeriIomGpio082Off    = 0x06Cu;
constexpr uint32_t kPeriIomGpio083Off    = 0x070u;
constexpr uint8_t  kNu1652Addr7          = 0x41u;
constexpr uint16_t kNu1652RegWorkMode    = 0x002Fu;
constexpr uint16_t kNu1652RegRxDataInfo  = 0x1200u;

struct WlsState {
    bool busInited = false;
    bool busReady = false;
    bool chipPresent = false;
    bool pwrDet = false;
    bool online = false;
    uint8_t workMode = 0u;
    uint8_t pwrMode = 0u;
    uint16_t voutMv = 0u;
    uint16_t ioutMa = 0u;
    uint16_t vrectMv = 0u;
    uint16_t tempRaw = 0u;
    uint32_t lastPollMs = 0u;
    uint32_t pollCount = 0u;
    uint32_t lastAbort = 0u;
    IOMemoryMap *i2c4Map = nullptr;
    uintptr_t i2c4Base = 0u;
    IOMemoryMap *gpio2Map = nullptr;
    uintptr_t gpio2Base = 0u;
    char diagStr[128] = "wls=off";
};
static WlsState gWls;

static inline uint32_t wlsRd32(uintptr_t addr)
{
    uint32_t v = *reinterpret_cast<volatile uint32_t *>(addr);
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}

static inline void wlsWr32(uintptr_t addr, uint32_t v)
{
    __asm__ volatile("dsb st" ::: "memory");
    *reinterpret_cast<volatile uint32_t *>(addr) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

static void enablePeriCrgI2cBit(uint32_t bit);

static bool initNu1652I2c4Once()
{
    if (gWls.busInited) return gWls.busReady;
    gWls.busInited = true;

    /* 1. Mux PAD_GPIO_082 (+0x6C) & PAD_GPIO_083 (+0x70) -> func 1 (I2C4), strictly < 0x800 */
    {
        OSSharedPtr<IOMemoryDescriptor> d(
            IOMemoryDescriptor::withPhysicalAddress(kPeriIomPa, 0x800u, kIODirectionInOut), OSNoRetain);
        if (d) {
            IOMemoryMap *m = d->map(kIOMapAnywhere | kIOMapInhibitCache);
            if (m) {
                uintptr_t b = static_cast<uintptr_t>(m->getVirtualAddress());
                uint32_t r82 = wlsRd32(b + kPeriIomGpio082Off);
                uint32_t r83 = wlsRd32(b + kPeriIomGpio083Off);
                if ((r82 & 0x7u) != 1u) wlsWr32(b + kPeriIomGpio082Off, (r82 & ~0x7u) | 1u);
                if ((r83 & 0x7u) != 1u) wlsWr32(b + kPeriIomGpio083Off, (r83 & ~0x7u) | 1u);
                m->release();
            }
        }
    }

    /* 2. Enable PERI_CRG bit 4 (I2C4 pclk/clk + prst/rst, < 0x800) */
    enablePeriCrgI2cBit(kPeriCrgI2c4Bit);

    /* 3. Map LPIS GPIO2 (0xE000C100, RO) for pwr-det-int (GPIO2[15]) */
    {
        OSSharedPtr<IOMemoryDescriptor> gd(
            IOMemoryDescriptor::withPhysicalAddress(kLpisGpio2Pa, 0x80u, kIODirectionIn), OSNoRetain);
        if (gd) {
            gWls.gpio2Map = gd->map(kIOMapAnywhere | kIOMapInhibitCache);
            if (gWls.gpio2Map) {
                gWls.gpio2Base = static_cast<uintptr_t>(gWls.gpio2Map->getVirtualAddress());
            }
        }
    }

    /* 4. Map DW APB I2C4 @ 0xEC104000 and verify COMP_TYPE = 0x44570140 */
    OSSharedPtr<IOMemoryDescriptor> desc(
        IOMemoryDescriptor::withPhysicalAddress(kDwI2c4Pa, 0x1000u, kIODirectionInOut), OSNoRetain);
    if (!desc) return false;
    gWls.i2c4Map = desc->map(kIOMapAnywhere | kIOMapInhibitCache);
    if (!gWls.i2c4Map) return false;
    gWls.i2c4Base = static_cast<uintptr_t>(gWls.i2c4Map->getVirtualAddress());
    uint32_t ct = wlsRd32(gWls.i2c4Base + 0xFCu);
    if (ct != 0x44570140u) {
        printf("[DIJUN_WLS] I2C4 COMP_TYPE mismatch: 0x%08x\n", ct);
        return false;
    }
    gWls.busReady = true;
    printf("[DIJUN_WLS] I2C4 ready (COMP_TYPE=0x%08x gpio2=%u) for NU1652@0x41 RO telemetry\n",
           ct, gWls.gpio2Base ? 1u : 0u);
    return true;
}

static bool nu1652ReadReg16BE(uint16_t reg16, uint8_t *outBuf, size_t len)
{
    if (!gWls.busReady || !gWls.i2c4Base || !outBuf || len == 0u || len > 32u) return false;
    const uintptr_t b = gWls.i2c4Base;

    /* Disable DW I2C4 cleanly */
    wlsWr32(b + 0x6Cu, 0u);
    for (uint32_t i = 0u; i < 200u && (wlsRd32(b + 0x9Cu) & 1u) != 0u; ++i) IODelay(10);
    if ((wlsRd32(b + 0x9Cu) & 1u) != 0u) return false;

    wlsWr32(b + 0x00u, 0x65u); /* MASTER | FAST_400K | RESTART_EN | SLAVE_DIS */
    wlsWr32(b + 0x1Cu, 0x58u); /* FS_SCL_HCNT */
    wlsWr32(b + 0x20u, 0xA4u); /* FS_SCL_LCNT */
    wlsWr32(b + 0x04u, kNu1652Addr7); /* STRICTLY ONLY 0x41 */
    wlsWr32(b + 0x30u, 0u);    /* INTR_MASK = 0 (polling) */
    (void)wlsRd32(b + 0x40u);  /* CLR_INTR */
    (void)wlsRd32(b + 0x54u);  /* CLR_TX_ABRT */
    wlsWr32(b + 0x6Cu, 1u);
    for (uint32_t i = 0u; i < 200u && (wlsRd32(b + 0x9Cu) & 1u) == 0u; ++i) IODelay(10);

    /* Send 16-bit big-endian register address (hi, lo) */
    wlsWr32(b + 0x10u, static_cast<uint32_t>((reg16 >> 8) & 0xFFu));
    wlsWr32(b + 0x10u, static_cast<uint32_t>(reg16 & 0xFFu));

    /* Queue len reads with explicit RESTART on byte 0 and STOP on final byte */
    size_t issued = 0u, got = 0u;
    for (uint32_t spin = 0u; spin < 4000u && got < len; ++spin) {
        if ((wlsRd32(b + 0x34u) & (1u << 6)) != 0u) {
            gWls.lastAbort = wlsRd32(b + 0x80u);
            (void)wlsRd32(b + 0x54u);
            (void)wlsRd32(b + 0x40u);
            return false;
        }
        while (issued < len && (wlsRd32(b + 0x70u) & (1u << 1)) != 0u && (issued - got) < 8u) {
            uint32_t cmd = 0x100u; /* READ */
            if (issued == 0u) cmd |= 0x400u;        /* RESTART */
            if (issued + 1u == len) cmd |= 0x200u;  /* STOP */
            wlsWr32(b + 0x10u, cmd);
            issued++;
        }
        while (got < len && (wlsRd32(b + 0x70u) & (1u << 3)) != 0u) {
            outBuf[got++] = static_cast<uint8_t>(wlsRd32(b + 0x10u) & 0xFFu);
        }
        if (got < len) IODelay(5);
    }
    if (got != len) return false;
    for (uint32_t i = 0u; i < 400u && (wlsRd32(b + 0x70u) & (1u << 5)) != 0u; ++i) IODelay(5);
    gWls.lastAbort = 0u;
    return true;
}

static void pollNu1652WirelessTelemetry(uint32_t nowMs)
{
    const uint32_t intervalMs = gWls.online ? 1000u : 4000u;
    if (gWls.pollCount > 0u && static_cast<uint32_t>(nowMs - gWls.lastPollMs) < intervalMs) {
        return;
    }
    gWls.lastPollMs = nowMs;
    gWls.pollCount++;
    if (!initNu1652I2c4Once()) {
        gWls.online = false;
        return;
    }

    uint8_t wm = 0u;
    uint8_t info[30] = {};
    const bool prevOnline = gWls.online;
    const bool pwrDet = (gWls.gpio2Base != 0u) &&
                        (((wlsRd32(gWls.gpio2Base + 0x50u) >> kGpio2BitWlsPwrDet) & 1u) != 0u);
    gWls.pwrDet = pwrDet;

    if (!nu1652ReadReg16BE(kNu1652RegWorkMode, &wm, 1u)) {
        gWls.chipPresent = false;
        gWls.online = false;
        gWls.workMode = 0u;
        gWls.pwrMode = 0u;
        gWls.voutMv = 0u;
        gWls.ioutMa = 0u;
        gWls.vrectMv = 0u;
        gWls.tempRaw = 0u;
        snprintf(gWls.diagStr, sizeof(gWls.diagStr), "nu1652=nack pwr_det=%u abrt=0x%x",
                 pwrDet ? 1u : 0u, gWls.lastAbort);
        if (prevOnline) {
            printf("[DIJUN_WLS] NU1652@0x41 detached (abrt=0x%x)\n", gWls.lastAbort);
        }
        return;
    }

    gWls.chipPresent = true;
    gWls.workMode = wm;

    /* Per nuvolta_1652.c: NU1652 stays responsive on I2C4 in standby when VBAT is present,
     * so RX_DATA_INFO is ONLY valid when pwr-det-int (GPIO2[15]) is HIGH! */
    if (!pwrDet) {
        gWls.online = false;
        gWls.pwrMode = 0u;
        gWls.voutMv = 0u;
        gWls.ioutMa = 0u;
        gWls.vrectMv = 0u;
        gWls.tempRaw = 0u;
        snprintf(gWls.diagStr, sizeof(gWls.diagStr), "nu1652=standby pwr_det=0 wm=0x%02x", wm);
        if (prevOnline) {
            printf("[DIJUN_WLS] NU1652@0x41 wireless pad removed (standby)\n");
        }
        return;
    }

    bool infoOk = nu1652ReadReg16BE(kNu1652RegRxDataInfo, info, sizeof(info));
    uint16_t vout = 0u, iout = 0u, vrect = 0u, traw = 0u;
    uint8_t pmode = 0u;
    if (infoOk) {
        pmode = info[3];
        traw  = static_cast<uint16_t>(info[14] | (static_cast<uint16_t>(info[15]) << 8));
        iout  = static_cast<uint16_t>(info[16] | (static_cast<uint16_t>(info[17]) << 8));
        vrect = static_cast<uint16_t>(info[18] | (static_cast<uint16_t>(info[19]) << 8));
        vout  = static_cast<uint16_t>(info[20] | (static_cast<uint16_t>(info[21]) << 8));
    }
    gWls.pwrMode = pmode;
    gWls.tempRaw = traw;
    gWls.ioutMa  = iout;
    gWls.vrectMv = vrect;
    gWls.voutMv  = vout;
    gWls.online  = (vout >= 3500u && vout <= 21000u);
    snprintf(gWls.diagStr, sizeof(gWls.diagStr),
             "nu1652=%s pwr_det=1 wm=0x%02x pm=0x%02x vout=%umV iout=%umA vrect=%umV temp=%u",
             gWls.online ? "charging" : "detect",
             gWls.workMode, gWls.pwrMode, gWls.voutMv, gWls.ioutMa, gWls.vrectMv, gWls.tempRaw);
    if (!prevOnline && gWls.online) {
        printf("[DIJUN_WLS] NU1652@0x41 WIRELESS CHARGING: %s\n", gWls.diagStr);
    }
}

/* Fallback SC6601A OCV-SoC smoothing state (prevents +/-4% voltage-droop jitter when fg_mask==0) */
struct SocFilterState {
    bool inited = false;
    int32_t emaOcvMv = 0;
    uint32_t displayedSoc = 50u;
    int32_t lastStepOcvMv = 0;
};
static SocFilterState gSocFilter;

static uint32_t battNowMs()
{
    uint64_t ns = 0ULL;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return static_cast<uint32_t>(ns / 1000000ULL);
}

static void resetPdSinkState()
{
    const uint32_t nowMs = battNowMs();
    if (gPdSink.last9vReqMs != 0u &&
        static_cast<uint32_t>(nowMs - gPdSink.last9vReqMs) < 3500u) {
        if (gPdSink.collapseCount < 10u) gPdSink.collapseCount++;
        if (gPdSink.collapseCount >= 2u && !gPdSink.force5vSafe) {
            gPdSink.force5vSafe = true;
            printf("[JINGHU_PD] WARN: VBUS collapsed %ux after 9V request -> locking safe 5V PD until >10s unplug\n",
                   static_cast<unsigned>(gPdSink.collapseCount));
        }
    }
    gPdSink.last9vReqMs = 0u;
    gPdSink.lastDetachMs = nowMs;
    gPdSink.initialized = false;
    gPdSink.ovp14Ready = false;
    gPdSink.lastDataRoleDfp = false;
    gPdSink.softResetTried = false;
    gPdSink.reqMv = 5000u;
    gPdSink.reqMa = 2000u;
    gPdSink.ppsCount = 0u;
    gPdSink.maxPpsMv = 0u;
    gPdSink.maxPpsMa = 0u;
    xring_pd_sink_on_detach(&gPdSink.pdCtx, nowMs);
    xring_mipps_auth_reset(&gPdSink.mipps, mach_absolute_time());
}

static bool sc660xTxFrameLocked(XringI2cBus *bus, const xring_pd_tx_frame_t &tx)
{
    if (!bus || !tx.has_tx || tx.tx_len < 3u || tx.tx_len > sizeof(tx.tx_buf)) return false;
    /* SC660X TCPCI 0x51 (TX_BYTE_CNT) is a burst-write TX FIFO: MUST use atomic I2C writeBlock! */
    if (!bus->writeBlock(kTcpcAddr7, kTcpcRegTxCnt, tx.tx_buf, tx.tx_len)) {
        return false;
    }
    return bus->writeReg8(kTcpcAddr7, kTcpcRegTx, tx.transmit_reg);
}

static void updatePdSummary()
{
    uint32_t ppsCnt = 0u, maxPpsMv = 0u, maxPpsMa = 0u;
    size_t pos = 0u;
    gPdSink.pdoSummary[0] = '\0';
    for (uint8_t i = 0u; i < gPdSink.pdCtx.num_pdos && i < XRING_PD_MAX_PDOS; ++i) {
        const auto &p = gPdSink.pdCtx.pdos[i];
        int n = 0;
        if (p.kind == XRING_PD_PDO_FIXED) {
            n = snprintf(gPdSink.pdoSummary + pos, sizeof(gPdSink.pdoSummary) - pos,
                         "%sF%u:%umV/%umA", pos ? "," : "", i + 1u, p.min_mv, p.max_ma);
        } else if (p.kind == XRING_PD_PDO_APDO_PPS) {
            ppsCnt++;
            if (p.max_mv > maxPpsMv || (p.max_mv == maxPpsMv && p.max_ma > maxPpsMa)) {
                maxPpsMv = p.max_mv;
                maxPpsMa = p.max_ma;
            }
            n = snprintf(gPdSink.pdoSummary + pos, sizeof(gPdSink.pdoSummary) - pos,
                         "%sP%u:%u-%uV/%umA", pos ? "," : "", i + 1u,
                         p.min_mv / 1000u, p.max_mv / 1000u, p.max_ma);
        }
        if (n > 0 && pos + static_cast<size_t>(n) < sizeof(gPdSink.pdoSummary)) {
            pos += static_cast<size_t>(n);
        }
    }
    if (pos == 0u) snprintf(gPdSink.pdoSummary, sizeof(gPdSink.pdoSummary), "none");
    gPdSink.ppsCount = ppsCnt;
    gPdSink.maxPpsMv = maxPpsMv;
    gPdSink.maxPpsMa = maxPpsMa;
    if (gPdSink.pdCtx.contract_active) {
        gPdSink.reqMv = gPdSink.pdCtx.contract_mv;
        gPdSink.reqMa = gPdSink.pdCtx.contract_ma;
    } else if (gPdSink.pdCtx.req_mv >= 4800u) {
        gPdSink.reqMv = gPdSink.pdCtx.req_mv;
        gPdSink.reqMa = gPdSink.pdCtx.req_ma;
    }
}

static bool lookupArmIoReg(const char *nodePath, uint64_t *outPa, uint64_t *outSz);

static void wakeSc8585NlpmGpio()
{
    /* dijun cp-nlpm-gpio = GPIO3[26] = PAD_GPIO_107 (PERI_IOM 0x0BC < 0x800 PRJ-060 safe, active HIGH) */
    uint64_t iomPa = 0u, iomSz = 0u;
    if (lookupArmIoReg("/arm-io/peri-iom", &iomPa, &iomSz) && iomSz >= 0x100u &&
        kPeriIomGpio107Off < XRING_PERI_IOM_NS_LIMIT) {
        uint64_t mapSz = (iomSz > XRING_PERI_IOM_NS_LIMIT) ? XRING_PERI_IOM_NS_LIMIT : iomSz;
        OSSharedPtr<IOMemoryDescriptor> d(
            IOMemoryDescriptor::withPhysicalAddress(iomPa, mapSz, kIODirectionInOut), OSNoRetain);
        if (d) {
            IOMemoryMap *m = d->map(kIOMapAnywhere | kIOMapInhibitCache);
            if (m) {
                volatile uint32_t *mux = reinterpret_cast<volatile uint32_t *>(
                    static_cast<uintptr_t>(m->getVirtualAddress()) + kPeriIomGpio107Off);
                uint32_t cur = *mux;
                __asm__ volatile("dsb ld" ::: "memory");
                if ((cur & 0x7u) != 0u) {
                    *mux = cur & ~0x7u;
                    __asm__ volatile("dsb sy" ::: "memory");
                }
                m->release();
            }
        }
    }
    OSSharedPtr<IOMemoryDescriptor> gd(
        IOMemoryDescriptor::withPhysicalAddress(kPeriGpio3Pa, 0x100u, kIODirectionInOut), OSNoRetain);
    if (gd) {
        IOMemoryMap *gm = gd->map(kIOMapAnywhere | kIOMapInhibitCache);
        if (gm) {
            uintptr_t base = static_cast<uintptr_t>(gm->getVirtualAddress());
            volatile uint32_t *ddr = reinterpret_cast<volatile uint32_t *>(base + 0x04u);
            volatile uint32_t *dr1 = reinterpret_cast<volatile uint32_t *>(base + 0x0Cu);
            const uint32_t sub = kGpio3BitNlpm - 16u; /* bit 10 in DR1 */
            *dr1 = (1u << (sub + 16u)) | (1u << sub);
            __asm__ volatile("dsb sy" ::: "memory");
            *ddr = (*ddr) | (1u << kGpio3BitNlpm);
            __asm__ volatile("dsb sy" ::: "memory");
            gm->release();
            if (!gCp.nlpmWoke) {
                gCp.nlpmWoke = true;
                IOSleep(5);
            }
        }
    }
}

static void probeSc8585OnI2c20Locked(XringI2cBus *bus20)
{
    /* Xiaomi 15S Pro (dijun) has single SC8585 Master @ I2C20 0x6E (NEVER touches I2C9/0x69!) */
    if (!bus20 || !bus20->isReady()) return;
    wakeSc8585NlpmGpio();

    uint8_t devId = 0u, r01 = 0u, r03 = 0u, r0a = 0u, r0b = 0u, r0e = 0u, r0f = 0u;
    bool ok = bus20->readReg8(kSc8585Addr7, XRING_SC8585_REG_DEV_ID, &devId);
    if (!ok) {
        IOSleep(10);
        ok = bus20->readReg8(kSc8585Addr7, XRING_SC8585_REG_DEV_ID, &devId);
    }
    if (ok) {
        (void)bus20->readReg8(kSc8585Addr7, XRING_SC8585_REG_BAT_OVP,    &r01);
        (void)bus20->readReg8(kSc8585Addr7, XRING_SC8585_REG_USB_OVP,    &r03);
        (void)bus20->readReg8(kSc8585Addr7, XRING_SC8585_REG_CONV_STATE, &r0a);
        (void)bus20->readReg8(kSc8585Addr7, XRING_SC8585_REG_CTRL1,      &r0b);
        (void)bus20->readReg8(kSc8585Addr7, XRING_SC8585_REG_CTRL4_MODE, &r0e);
        (void)bus20->readReg8(kSc8585Addr7, XRING_SC8585_REG_CTRL5_GATE, &r0f);
    }
    gSc8577Probe = ok ? (0x80000000u | (static_cast<uint32_t>(devId) << 24) |
                         (static_cast<uint32_t>(r03) << 16) |
                         (static_cast<uint32_t>(r0b) << 8) | r0f) : 0u;
    gSc8510Probe = 0u; /* NEVER probe I2C9/0x69 on dijun */
    gCp.present = ok && (devId == XRING_SC8585_DEV_ID);
    if (gCp.present) {
        for (unsigned blk = 0u; blk < 4u; ++blk) {
            size_t pos = 0u;
            for (unsigned off = 0u; off < 32u; ++off) {
                uint8_t reg = static_cast<uint8_t>(blk * 32u + off);
                uint8_t v = 0xFFu;
                bool rok = bus20->readReg8(kSc8585Addr7, reg, &v);
                int n = snprintf(gSc8577Dump[blk] + pos, sizeof(gSc8577Dump[blk]) - pos,
                                 rok ? "%02x" : "--", v);
                if (n > 0 && pos + static_cast<size_t>(n) < sizeof(gSc8577Dump[blk])) {
                    pos += static_cast<size_t>(n);
                }
            }
        }
    }
    printf("[DIJUN_CP] I2C20 SC8585(0x6E) ok=%u id=0x%02x r01=%02x r03=%02x r0a=%02x r0b=%02x r0e=%02x r0f=%02x\n",
           ok ? 1u : 0u, devId, r01, r03, r0a, r0b, r0e, r0f);
}

static bool sc8585SetBuckPassThroughLocked(XringI2cBus *bus20)
{
    if (!bus20 || !bus20->isReady() || !gCp.present) return false;
    /* CHG_EN=0, WDT off (0x28), USB_OVP=14V (0x03), WPC_OVP=21V (0x0A), 2:1 BUS_OVP=12V/OUT_OVP=5V (0x2D),
     * ACDRV_MANUAL=1 | OVPGATE_EN=1 (0x28) so 9V/12V Buck PD never trips OVPGATE! */
    const uint8_t wantUovp = xring_sc8585_encode_usb_ovp(XRING_O81A_CP_USB_OVP_2_1_MV);
    const uint8_t wantWovp = xring_sc8585_encode_usb_ovp(XRING_O81A_CP_WPC_OVP_MV);
    const uint8_t busOut21 = xring_sc8585_encode_bus_out_ovp(2u, XRING_O81A_CP_BUS_OVP_2_1_MV, XRING_O81A_CP_OUT_OVP_MV);
    const uint8_t ctrl1    = static_cast<uint8_t>(XRING_SC8585_CTRL1_ACDRV_MANUAL | XRING_SC8585_CTRL1_OVPGATE_EN);

    (void)bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_CTRL1,       ctrl1);
    (void)bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_CTRL3_WDT,   XRING_SC8585_CTRL3_WDT_OFF);
    (void)bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_USB_OVP,     wantUovp);
    (void)bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_WPC_OVP,     wantWovp);
    (void)bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_BUS_OUT_OVP, busOut21);
    (void)bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_CTRL4_MODE,  XRING_SC8585_MODE_2_1);

    uint8_t rb = 0u;
    return bus20->readReg8(kSc8585Addr7, XRING_SC8585_REG_USB_OVP, &rb) && ((rb & 0x0Fu) == (wantUovp & 0x0Fu));
}

static bool sc8585InitDirectChargeLocked(XringI2cBus *bus20, uint8_t ratio)
{
    if (!bus20 || !bus20->isReady() || !gCp.present) return false;
    if (ratio != 4u && ratio != 2u) return false;

    /* Exact verified sequence from stock sc8581.c + XringChargePumpCore.h:
     * 1. Arm 5s hardware WDT (0x0D = 0x2C) FIRST before touching any charge-pump mode/control regs! */
    bool ok = true;
    ok = ok && bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_CTRL1,
                                static_cast<uint8_t>(XRING_SC8585_CTRL1_ACDRV_MANUAL | XRING_SC8585_CTRL1_OVPGATE_EN));
    ok = ok && bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_CTRL3_WDT, XRING_SC8585_CTRL3_WDT_5S);

    const uint32_t busOvp = (ratio == 4u) ? XRING_O81A_CP_BUS_OVP_4_1_MV : XRING_O81A_CP_BUS_OVP_2_1_MV;
    const uint32_t usbOvp = (ratio == 4u) ? XRING_O81A_CP_USB_OVP_4_1_MV : XRING_O81A_CP_USB_OVP_2_1_MV;
    const uint32_t busOcp = (ratio == 4u) ? kDijunBusOcp4to1Ma           : kDijunBusOcp2to1Ma;

    ok = ok && bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_BAT_OVP,      xring_sc8585_encode_bat_ovp(kDijunBatOvpMv));
    ok = ok && bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_BAT_OVP_ALM,  xring_sc8585_encode_bat_ovp(kDijunBatOvpAlmMv));
    ok = ok && bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_USB_OVP,      xring_sc8585_encode_usb_ovp(usbOvp));
    ok = ok && bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_WPC_OVP,      xring_sc8585_encode_usb_ovp(XRING_O81A_CP_WPC_OVP_MV));
    ok = ok && bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_BUS_OUT_OVP,  xring_sc8585_encode_bus_out_ovp(ratio, busOvp, XRING_O81A_CP_OUT_OVP_MV));
    ok = ok && bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_BUS_OCP,      xring_sc8585_encode_bus_ocp(busOcp));
    ok = ok && bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_BUS_UCP,      xring_sc8585_encode_bus_ucp(true));
    ok = ok && bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_PMID2OUT_OVP, xring_sc8585_encode_pmid2out_ovp(XRING_O81A_CP_PMID2OUT_OVP_MV));
    ok = ok && bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_PMID2OUT_UVP, xring_sc8585_encode_pmid2out_uvp(XRING_O81A_CP_PMID2OUT_UVP_MV));
    ok = ok && bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_CTRL2_FSW,    xring_sc8585_encode_fsw(XRING_O81A_CP_FSW_DEFAULT_KHZ));
    ok = ok && bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_CTRL4_MODE,   xring_sc8585_encode_mode_reg(ratio));
    ok = ok && bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_RESONANCE,    0x82u); /* sc8581.c resonance */
    ok = ok && bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_ADC_CTRL2,    0x06u); /* skip IBAT/TBAT on SC8585 */
    ok = ok && bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_ADC_CTRL1,    0x80u); /* ADC_EN=1, continuous */
    return ok;
}

static bool sc8585ReadTelemetryLocked(XringI2cBus *bus20, bool kickWdt)
{
    if (!bus20 || !bus20->isReady() || !gCp.present) return false;
    if (kickWdt) {
        (void)bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_CTRL3_WDT, XRING_SC8585_CTRL3_WDT_5S);
    }

    uint8_t raw18[18] = {};
    if (!bus20->readBlock(kSc8585Addr7, XRING_SC8585_REG_ADC_IBUS_H, raw18, 18u)) {
        return false;
    }
    xring_sc8585_adc_t adc = {};
    xring_sc8585_decode_adc_burst(raw18, &adc);

    xring_sc8585_status_regs_t sr = {};
    if (!bus20->readReg8(kSc8585Addr7, XRING_SC8585_REG_BAT_OVP,      &sr.bat_ovp) ||
        !bus20->readReg8(kSc8585Addr7, XRING_SC8585_REG_USB_OVP,      &sr.usb_ovp) ||
        !bus20->readReg8(kSc8585Addr7, XRING_SC8585_REG_BUS_OCP,      &sr.bus_ocp) ||
        !bus20->readReg8(kSc8585Addr7, XRING_SC8585_REG_PMID2OUT_OVP, &sr.pmid2out_ovp) ||
        !bus20->readReg8(kSc8585Addr7, XRING_SC8585_REG_PMID2OUT_UVP, &sr.pmid2out_uvp) ||
        !bus20->readReg8(kSc8585Addr7, XRING_SC8585_REG_CONV_STATE,   &sr.conv_state) ||
        !bus20->readReg8(kSc8585Addr7, XRING_SC8585_REG_CTRL1,        &sr.ctrl1) ||
        !bus20->readReg8(kSc8585Addr7, XRING_SC8585_REG_FLT_FLAG,     &sr.flt_flag)) {
        return false;
    }

    gCp.ibusMa    = adc.ibus_ma;
    gCp.vbusMv    = adc.vbus_mv;
    gCp.voutMv    = adc.vout_mv;
    gCp.vbatMv    = adc.vbat_mv;
    gCp.tdieC10   = (adc.tdie_decic > 0) ? static_cast<uint32_t>(adc.tdie_decic) : 0u;
    gCp.convStat  = sr.conv_state;
    gCp.ctrl1     = sr.ctrl1;
    gCp.faultMask = xring_sc8585_fault_mask(&sr);
    return true;
}

static void updateCpDiagStr()
{
    snprintf(gCp.diagStr, sizeof(gCp.diagStr),
             "st=%u r=%u sw=%u vbus=%umV ibus=%umA vbat=%umV tdie=%u.%uC req=%umV/%umA iso=%u s0a=%02x s0b=%02x flt=%x why=%s",
             static_cast<unsigned>(gCp.state), static_cast<unsigned>(gCp.activeRatio),
             (gCp.convStat & 0x02u) ? 1u : 0u,
             gCp.vbusMv, gCp.ibusMa, gCp.vbatMv, gCp.tdieC10 / 10u, gCp.tdieC10 % 10u,
             gCp.reqMv, gCp.reqMa, gCp.vbuspIsolated ? 1u : 0u,
             gCp.convStat, gCp.ctrl1, gCp.faultMask, gCp.lastReason);
}

static void drainPdRxTxBurst(XringI2cBus *bus6, uint32_t maxSteps, uint32_t delayMs)
{
    if (!bus6 || !bus6->isReady()) return;
    for (uint32_t step = 0u; step < maxSteps; ++step) {
        const uint32_t nowMs = battNowMs();
        jinghu_i2c6_lock();
        uint8_t al = 0u, ah = 0u;
        bool rdOk = bus6->readReg8(kTcpcAddr7, kTcpcRegAlertL, &al) &&
                    bus6->readReg8(kTcpcAddr7, kTcpcRegAlertH, &ah);
        if (!rdOk) {
            jinghu_i2c6_unlock();
            break;
        }
        const uint16_t alert = static_cast<uint16_t>(al) | (static_cast<uint16_t>(ah) << 8);
        if ((alert & XRING_TCPCI_ALERT_RX_HARD_RST) != 0u) {
            (void)bus6->writeReg8(kTcpcAddr7, kTcpcRegAlertL, 0x08u);
            xring_pd_sink_on_hard_reset(&gPdSink.pdCtx, nowMs);
            xring_mipps_auth_reset(&gPdSink.mipps, mach_absolute_time());
            gPdSink.lastDataRoleDfp = false;
        }
        const uint16_t txBits = static_cast<uint16_t>(alert & (XRING_TCPCI_ALERT_TX_FAILED |
                                                               XRING_TCPCI_ALERT_TX_DISCARDED |
                                                               XRING_TCPCI_ALERT_TX_SUCCESS));
        if (txBits != 0u) {
            (void)bus6->writeReg8(kTcpcAddr7, kTcpcRegAlertL, static_cast<uint8_t>(txBits & 0xFFu));
            xring_pd_sink_on_tx_result(&gPdSink.pdCtx, txBits, nowMs);
        }
        if ((al & 0x04u) != 0u) {
            uint8_t hdr4[4] = {};
            if (bus6->readBlock(kTcpcAddr7, kTcpcRegRxCnt, hdr4, 4u)) {
                uint8_t rxCnt = hdr4[0];
                uint8_t frameType = hdr4[1];
                uint16_t hdr = static_cast<uint16_t>(hdr4[2]) | (static_cast<uint16_t>(hdr4[3]) << 8);
                uint8_t nObj = static_cast<uint8_t>((hdr >> 12) & 0x07u);
                uint8_t payload[28] = {};
                uint32_t objs[7] = {};
                uint8_t dbytes = (rxCnt > 3u) ? static_cast<uint8_t>(rxCnt - 3u) : 0u;
                if (dbytes > sizeof(payload)) dbytes = sizeof(payload);
                if (dbytes > 0u) (void)bus6->readBlock(kTcpcAddr7, kTcpcRegRxData, payload, dbytes);
                for (uint8_t i = 0u; i < nObj && i < 7u && (i * 4u + 3u) < dbytes; ++i) {
                    objs[i] = static_cast<uint32_t>(payload[i * 4u + 0u]) |
                              (static_cast<uint32_t>(payload[i * 4u + 1u]) << 8) |
                              (static_cast<uint32_t>(payload[i * 4u + 2u]) << 16) |
                              (static_cast<uint32_t>(payload[i * 4u + 3u]) << 24);
                }
                (void)bus6->writeReg8(kTcpcAddr7, kTcpcRegAlertL, 0x04u);
                if ((ah & 0x04u) != 0u) (void)bus6->writeReg8(kTcpcAddr7, kTcpcRegAlertH, 0x04u);

                xring_pd_tx_frame_t rxTx = {};
                xring_pd_sink_on_rx(&gPdSink.pdCtx, frameType, hdr, objs, nObj, nowMs, &rxTx);
                if (rxTx.has_tx) {
                    (void)sc660xTxFrameLocked(bus6, rxTx);
                }
            } else {
                (void)bus6->writeReg8(kTcpcAddr7, kTcpcRegAlertL, 0x04u);
            }
        }
        jinghu_i2c6_unlock();
        if (gPdSink.pdCtx.state == XRING_PD_ST_CONTRACT_ACTIVE && al == 0u) break;
        if (delayMs > 0u) IOSleep(delayMs);
    }
    updatePdSummary();
    snprintf(gPdSink.txRxDiag, sizeof(gPdSink.txRxDiag),
             "st=%u mi=%u tx=%u/%u rx=%u hrst=%u sr=%u rp=%u",
             static_cast<unsigned>(gPdSink.pdCtx.state),
             static_cast<unsigned>(gPdSink.mipps.state),
             static_cast<unsigned>(gPdSink.pdCtx.tx_count),
             static_cast<unsigned>(gPdSink.pdCtx.tx_fail_count),
             static_cast<unsigned>(gPdSink.pdCtx.rx_count),
             static_cast<unsigned>(gPdSink.pdCtx.hard_reset_count),
             gPdSink.softResetTried ? 1u : 0u,
             gPdSink.rpMa);
}

static void teardownSc8585Cp(XringI2cBus *bus6, XringI2cBus *bus20, const char *reason, uint32_t cooldownMs)
{
    const bool wasActive = (gCp.state == kCpActive || gCp.state == kCpPpsRamping || gCp.vbuspIsolated);
    if (bus20 && gCp.present && gI2c20Lock) {
        IOLockLock(gI2c20Lock);
        /* Immediately stop SC8585 pumping: CHG_EN=0 while keeping ACDRV_MANUAL|OVPGATE_EN */
        (void)bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_CTRL1,
                               static_cast<uint8_t>(XRING_SC8585_CTRL1_ACDRV_MANUAL | XRING_SC8585_CTRL1_OVPGATE_EN));
        IOLockUnlock(gI2c20Lock);
    }
    if (wasActive) {
        IOSleep(20);
        if (bus6 && bus6->isReady() && gPdSink.initialized &&
            (gPdSink.pdCtx.contract_is_pps || gPdSink.pdCtx.contract_mv > 10000u)) {
            xring_pd_tx_frame_t tx = {};
            if (xring_pd_sink_build_safe_5v_request_at(&gPdSink.pdCtx, battNowMs(), &tx) && tx.has_tx) {
                jinghu_i2c6_lock();
                (void)sc660xTxFrameLocked(bus6, tx);
                jinghu_i2c6_unlock();
                drainPdRxTxBurst(bus6, 25u, 15u);
            }
        }
        /* Wait for VBUS to drop safely < 10.5V before reconnecting SC6601A buck via vbusp-gpio=0 */
        for (uint32_t w = 0u; w < 20u; ++w) {
            if (bus20 && gCp.present && gI2c20Lock) {
                IOLockLock(gI2c20Lock);
                (void)sc8585ReadTelemetryLocked(bus20, false);
                IOLockUnlock(gI2c20Lock);
                if (gCp.vbusMv < 10500u) break;
            }
            IOSleep(25);
        }
    }
    if (&jinghu_usb_set_vbusp_gpio != nullptr && gCp.vbusMv < 12000u) {
        jinghu_usb_set_vbusp_gpio(false); /* Reconnect SC6601A buck safely at <= 10.5V */
        gCp.vbuspIsolated = false;
    }
    if (bus20 && gCp.present && gI2c20Lock) {
        IOLockLock(gI2c20Lock);
        sc8585SetBuckPassThroughLocked(bus20);
        IOLockUnlock(gI2c20Lock);
    }
    if (wasActive && bus6 && bus6->isReady()) {
        /* Re-enable SC6601A buck charging */
        jinghu_i2c6_lock();
        uint8_t r3c = 0u;
        if (bus6->readReg8(XRING_SC6601A_ADDR7, kScRegChgCtrl, &r3c)) {
            (void)bus6->writeReg8(XRING_SC6601A_ADDR7, kScRegChgCtrl, static_cast<uint8_t>((r3c & ~0xA2u) | 0x01u));
        }
        jinghu_i2c6_unlock();
        printf("[DIJUN_CP] TEARDOWN (%s) -> 5V/buck vbus=%umV iso=%u\n",
               reason ? reason : "?", gCp.vbusMv, gCp.vbuspIsolated ? 1u : 0u);
    }
    gCp.state = (cooldownMs > 0u) ? kCpCooldown : kCpIdle;
    gCp.cooldownUntilMs = (cooldownMs > 0u) ? (battNowMs() + cooldownMs) : 0u;
    gCp.initedCp = false;
    gCp.activeRatio = 0u;
    gCp.noSwitchTicks = 0u;
    gCp.rampTicks = 0u;
    if (reason && (strcmp(reason, "unplug") == 0 || strcmp(reason, "otg") == 0 || strcmp(reason, "stop") == 0)) {
        gCp.ppsRejectCount = 0u;
    }
    snprintf(gCp.lastReason, sizeof(gCp.lastReason), "%s", reason ? reason : "idle");
    updateCpDiagStr();
}

static bool ensureSc8585PassThroughBeforePd(XringI2cBus *bus20)
{
    /* Always ensure vbusp-gpio is 0 (SC6601A buck connected) before PD starts */
    if (&jinghu_usb_set_vbusp_gpio != nullptr && &jinghu_usb_get_vbusp_gpio != nullptr &&
        jinghu_usb_get_vbusp_gpio()) {
        jinghu_usb_set_vbusp_gpio(false);
    }
    if (!bus20 || !bus20->isReady() || !gI2c20Lock) {
        return false;
    }
    /* On every hot-replug SC8585@0x6E may reset USB_OVP back to 7.5V POR:
     * ALWAYS wake NLPM + arm USB_OVP=14.0V (0x03) + OVPGATE=1 (0x28) & verify readback BEFORE >5V PD! */
    for (unsigned attempt = 0u; attempt < 3u; ++attempt) {
        bool ok = false;
        IOLockLock(gI2c20Lock);
        wakeSc8585NlpmGpio();
        if (!gCp.present) {
            probeSc8585OnI2c20Locked(bus20);
        }
        if (gCp.present) {
            ok = sc8585SetBuckPassThroughLocked(bus20);
        }
        IOLockUnlock(gI2c20Lock);
        if (ok) {
            return true;
        }
        if (attempt + 1u < 3u) IOSleep(20);
    }
    printf("[DIJUN_CP] WARN: SC8585 USB_OVP=14V arm failed before PD (present=%u) -> holding 5V PD\n",
           gCp.present ? 1u : 0u);
    return false;
}

static void tickSc8585DirectCharge(XringI2cBus *bus6, XringI2cBus *bus20,
                                   bool tcpcVbus, bool fgMOk,
                                   uint32_t vbatMv, uint32_t socPct, int32_t tempCentiC)
{
    uint32_t fastEn = 1u;
    if (PE_parse_boot_argn("xring-fast-chg", &fastEn, sizeof(fastEn)) && fastEn == 0u) {
        if (gCp.state == kCpActive || gCp.state == kCpPpsRamping || gCp.vbuspIsolated) {
            teardownSc8585Cp(bus6, bus20, "disabled", 0u);
        }
        return;
    }
    uint32_t maxMaArg = 0u;
    if (PE_parse_boot_argn("xring-cp-max-ma", &maxMaArg, sizeof(maxMaArg)) &&
        maxMaArg >= 1500u && maxMaArg <= 4900u) {
        gCp.maxTargetMa4to1 = maxMaArg;
        gCp.maxTargetMa2to1 = maxMaArg;
    }

    const bool otgOn = (&jinghu_usb_otg_boost_active != nullptr) && jinghu_usb_otg_boost_active();
    if (!gCp.present && tcpcVbus && !otgOn) {
        (void)ensureSc8585PassThroughBeforePd(bus20);
    }
    if (!gCp.present || !bus20 || !bus20->isReady() || !gI2c20Lock) return;

    if (otgOn || !tcpcVbus || !fgMOk) {
        if (gCp.state == kCpActive || gCp.state == kCpPpsRamping || gCp.vbuspIsolated) {
            teardownSc8585Cp(bus6, bus20, otgOn ? "otg" : (!tcpcVbus ? "unplug" : "no_fg"), 0u);
        }
        return;
    }

    const uint32_t nowMs = battNowMs();
    if (gCp.state == kCpCooldown) {
        if (static_cast<int32_t>(nowMs - gCp.cooldownUntilMs) < 0) {
            return;
        }
        gCp.state = kCpIdle;
    }

    /* Hard envelope guardrails for dijun 1S Si-C 6100mAh (stock CV=4510mV, FFC=4530mV, 15..48C) */
    const bool envSafe = (vbatMv >= 3100u && vbatMv <= 4480u) &&
                         (socPct <= 88u) &&
                         (tempCentiC >= 1000 && tempCentiC <= 4300);
    if (!envSafe) {
        if (gCp.state == kCpActive || gCp.state == kCpPpsRamping || gCp.vbuspIsolated) {
            teardownSc8585Cp(bus6, bus20, (socPct > 88u || vbatMv > 4480u) ? "taper_done" : "temp_env", 30000u);
        }
        return;
    }

    if (gCp.state == kCpIdle) {
        if (!gPdSink.initialized || !gPdSink.pdCtx.contract_active) return;
        if (gPdSink.mipps.state < XRING_MIPPS_ST_VERIFIED) {
            return; /* Let MiPPS SVID 0x2717 auth settle (VERIFIED=13 / NON_XIAOMI=14 / FAILED=15) first! */
        }
        /* Wait >= 500ms after 9V Fixed PS_RDY / MiPPS transition so Xiaomi 65W/120W adapters don't WAIT/REJECT! */
        if (gPdSink.last9vReqMs != 0u &&
            static_cast<uint32_t>(nowMs - gPdSink.last9vReqMs) < 500u) {
            return;
        }
        uint8_t pos = 0u, ratio = 0u;
        uint32_t minMv = 0u, maxMv = 0u, maxMa = 0u;
        /* Auto-select best 4:1 (>=18V APDO, up to ~80-90W) or 2:1 (9-11V APDO, up to ~45W) PPS! */
        if (!xring_pd_select_pps_apdo(gPdSink.pdCtx.pdos, gPdSink.pdCtx.num_pdos,
                                      true /* allow_div4 */,
                                      &pos, &ratio, &minMv, &maxMv, &maxMa) ||
            (ratio != 4u && ratio != 2u) || maxMa < 2000u) {
            if (&jinghu_usb_set_vbusp_gpio != nullptr) jinghu_usb_set_vbusp_gpio(false);
            IOLockLock(gI2c20Lock);
            sc8585SetBuckPassThroughLocked(bus20);
            IOLockUnlock(gI2c20Lock);
            return;
        }
        if (&jinghu_usb_set_vbusp_gpio == nullptr || &jinghu_usb_get_vbusp_gpio == nullptr) return;

        /* Step 1: Configure SC8585 for 4:1 or 2:1 mode with 5s hardware WDT armed (CHG_EN=0) */
        IOLockLock(gI2c20Lock);
        bool cpInitOk = sc8585InitDirectChargeLocked(bus20, ratio);
        IOLockUnlock(gI2c20Lock);
        if (!cpInitOk) {
            teardownSc8585Cp(bus6, bus20, "cp_init_err", 15000u);
            return;
        }
        IOSleep(55); /* Let SC8585 ADC settle after ADC_EN=1 */

        /* Step 2: Disable SC6601A buck & physically isolate SC6601A via vbusp-gpio (GPIO6[29]=HIGH)! */
        jinghu_i2c6_lock();
        uint8_t r3c = 0u;
        if (bus6->readReg8(XRING_SC6601A_ADDR7, kScRegChgCtrl, &r3c)) {
            (void)bus6->writeReg8(XRING_SC6601A_ADDR7, kScRegChgCtrl, static_cast<uint8_t>(r3c & ~0x01u));
        }
        jinghu_i2c6_unlock();
        jinghu_usb_set_vbusp_gpio(true);
        IOSleep(10);
        if (!jinghu_usb_get_vbusp_gpio()) {
            teardownSc8585Cp(bus6, bus20, "vbusp_iso_fail", 30000u);
            return;
        }
        gCp.vbuspIsolated = true;
        gCp.activeRatio = ratio;
        gCp.apdoPos = pos;
        gCp.apdoMinMv = minMv;
        const uint32_t hardMaxV = (ratio == 4u) ? 19600u : 10600u;
        gCp.apdoMaxMv = (maxMv > hardMaxV) ? hardMaxV : maxMv;
        gCp.apdoMaxMa = maxMa;

        /* Step 3: Request safe initial PPS voltage (ratio * vbatMv + headroom) @ <= 3000 mA */
        uint32_t initMv = vbatMv * static_cast<uint32_t>(ratio) + ((ratio == 4u) ? 500u : 400u);
        const uint32_t floorV = (ratio == 4u) ? 13600u : 7400u;
        const uint32_t ceilV  = (ratio == 4u) ? 18800u : 10200u;
        if (initMv < floorV) initMv = floorV;
        if (initMv > ceilV)  initMv = ceilV;
        if (initMv < gCp.apdoMinMv) initMv = gCp.apdoMinMv;
        if (initMv > gCp.apdoMaxMv) initMv = gCp.apdoMaxMv;
        initMv = (initMv / 20u) * 20u;

        uint32_t initMa = (gCp.apdoMaxMa < 2500u) ? gCp.apdoMaxMa : 2500u;
        initMa = (initMa / 50u) * 50u;

        xring_pd_tx_frame_t tx = {};
        if (!xring_pd_sink_build_pps_request(&gPdSink.pdCtx, gCp.apdoPos, initMv, initMa,
                                             true /* hv_vbusp_isolated VERIFIED! */,
                                             battNowMs(), &tx) || !tx.has_tx) {
            teardownSc8585Cp(bus6, bus20, "pps_build_fail", 15000u);
            return;
        }
        jinghu_i2c6_lock();
        bool txOk = sc660xTxFrameLocked(bus6, tx);
        jinghu_i2c6_unlock();
        if (!txOk) {
            teardownSc8585Cp(bus6, bus20, "pps_tx_fail", 15000u);
            return;
        }
        drainPdRxTxBurst(bus6, 30u, 15u);
        if (!gPdSink.pdCtx.contract_active || !gPdSink.pdCtx.contract_is_pps) {
            const uint32_t rejectCooldownMs = (++gCp.ppsRejectCount == 1u) ? 3000u : 20000u;
            teardownSc8585Cp(bus6, bus20, "pps_reject", rejectCooldownMs);
            return;
        }
        gCp.ppsRejectCount = 0u;
        gCp.reqMv = gPdSink.pdCtx.contract_mv;
        gCp.reqMa = gPdSink.pdCtx.contract_ma;
        gCp.initedCp = true;
        gCp.rampTicks = 0u;
        gCp.i2cErrs = 0u;
        gCp.state = kCpPpsRamping;
        snprintf(gCp.lastReason, sizeof(gCp.lastReason), "pps_ramping");
        printf("[DIJUN_CP] PPS %u:1 ramp start: apdo=P%u req=%umV/%umA vbat=%umV soc=%u%% mi_ver=%u\n",
               static_cast<unsigned>(ratio), gCp.apdoPos, gCp.reqMv, gCp.reqMa, vbatMv, socPct,
               gPdSink.mipps.adapter_verified ? 1u : 0u);
        updateCpDiagStr();
        return;
    }

    /* Compute thermal + SOC + MiPPS tapered target input current */
    const uint32_t ratio = (gCp.activeRatio == 4u) ? 4u : 2u;
    uint32_t targetIbusMa = (ratio == 4u) ? gCp.maxTargetMa4to1 : gCp.maxTargetMa2to1;
    if (ratio == 4u && !gPdSink.mipps.adapter_verified && targetIbusMa > XRING_CP_STAGE2_DIV4_MAX_IBUS_MA) {
        targetIbusMa = XRING_CP_STAGE2_DIV4_MAX_IBUS_MA; /* Cap non-Xiaomi standard 20V PPS at 3.25A (~60W) */
    }
    if (tempCentiC >= 4150 || socPct >= 82u || vbatMv >= 4430u) {
        if (targetIbusMa > 2400u) targetIbusMa = 2400u; /* ~43W */
    } else if (tempCentiC >= 3950 || socPct >= 76u || vbatMv >= 4400u) {
        if (targetIbusMa > 3500u) targetIbusMa = 3500u; /* ~63W */
    }

    /* kCpPpsRamping or kCpActive: read SC8585 telemetry + kick 5s hardware WDT */
    IOLockLock(gI2c20Lock);
    bool telOk = sc8585ReadTelemetryLocked(bus20, true /* kick 5s WDT */);
    IOLockUnlock(gI2c20Lock);
    if (!telOk) {
        if (++gCp.i2cErrs >= 3u) {
            teardownSc8585Cp(bus6, bus20, "i2c_err", 15000u);
        }
        return;
    }
    gCp.i2cErrs = 0u;

    /* Die temperature, fault flags & overcurrent/overvoltage guardrails */
    if (gCp.faultMask != 0u) {
        teardownSc8585Cp(bus6, bus20, "cp_fault", 30000u);
        return;
    }
    if (gCp.tdieC10 >= 850u) {
        teardownSc8585Cp(bus6, bus20, "tdie_hot", 30000u);
        return;
    }
    const uint32_t hardOcpMa = (ratio == 4u) ? 5200u : 5600u;
    const uint32_t hardOvpMv = (ratio == 4u) ? 20500u : 11400u;
    if (gCp.ibusMa > hardOcpMa || gCp.vbusMv > hardOvpMv) {
        teardownSc8585Cp(bus6, bus20, "hw_ocp_ovp", 30000u);
        return;
    }
    if (!gPdSink.pdCtx.contract_active || !gPdSink.pdCtx.contract_is_pps) {
        teardownSc8585Cp(bus6, bus20, "pps_lost", 15000u);
        return;
    }

    const uint32_t idealVbus = vbatMv * ratio;
    const uint32_t floorV    = (ratio == 4u) ? 13600u : 7400u;

    if (gCp.state == kCpPpsRamping) {
        gCp.rampTicks++;
        /* SC8585 REG 0x0A: [4]=VBUS_ERRORLO, [3]=VBUS_ERRORHI, [1]=CP_SWITCHING_STAT */
        const bool errLo = (gCp.convStat & 0x10u) != 0u;
        const bool errHi = (gCp.convStat & 0x08u) != 0u;
        if (!errHi && !errLo && gCp.vbusMv >= (idealVbus + 50u) && gCp.vbusMv <= (idealVbus + 1600u)) {
            /* VBUS is right in the ratio:1 sweet spot -> ENGAGE SC8585 CHG_EN! */
            IOLockLock(gI2c20Lock);
            bool enOk = bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_CTRL1,
                                         static_cast<uint8_t>(XRING_SC8585_CTRL1_CHG_EN |
                                                              XRING_SC8585_CTRL1_ACDRV_MANUAL |
                                                              XRING_SC8585_CTRL1_OVPGATE_EN));
            IOLockUnlock(gI2c20Lock);
            IOSleep(35);
            IOLockLock(gI2c20Lock);
            (void)sc8585ReadTelemetryLocked(bus20, true);
            IOLockUnlock(gI2c20Lock);
            if (enOk && (gCp.convStat & 0x02u) != 0u) {
                gCp.state = kCpActive;
                gCp.noSwitchTicks = 0u;
                snprintf(gCp.lastReason, sizeof(gCp.lastReason), "pumping");
                printf("[DIJUN_CP] ACTIVE %u:1 PUMP! vbus=%umV ibus=%umA vbat=%umV tdie=%u.%uC s0a=0x%02x\n",
                       ratio, gCp.vbusMv, gCp.ibusMa, gCp.vbatMv, gCp.tdieC10 / 10u, gCp.tdieC10 % 10u, gCp.convStat);
                updateCpDiagStr();
                return;
            }
        }
        if (gCp.rampTicks >= 6u) {
            printf("[DIJUN_CP] ramp timeout r=%u vbus=%umV vbat=%umV s0a=0x%02x s0b=0x%02x flt=0x%x\n",
                   ratio, gCp.vbusMv, vbatMv, gCp.convStat, gCp.ctrl1, gCp.faultMask);
            teardownSc8585Cp(bus6, bus20, "ramp_timeout", 20000u);
            return;
        }
        uint32_t nextMv = gCp.reqMv;
        const uint32_t stepMv = (ratio == 4u) ? 200u : 100u;
        if (errHi || gCp.vbusMv > idealVbus + 1200u) {
            nextMv = (nextMv > floorV + stepMv) ? (nextMv - stepMv) : floorV;
        } else if (errLo || gCp.vbusMv < idealVbus + 200u) {
            nextMv = (nextMv + stepMv <= gCp.apdoMaxMv) ? (nextMv + stepMv) : gCp.apdoMaxMv;
        }
        nextMv = (nextMv / 20u) * 20u;
        xring_pd_tx_frame_t tx = {};
        if (xring_pd_sink_build_pps_request(&gPdSink.pdCtx, gCp.apdoPos, nextMv, gCp.reqMa, true, battNowMs(), &tx) && tx.has_tx) {
            jinghu_i2c6_lock();
            (void)sc660xTxFrameLocked(bus6, tx);
            jinghu_i2c6_unlock();
            drainPdRxTxBurst(bus6, 20u, 15u);
            gCp.reqMv = gPdSink.pdCtx.contract_mv;
        }
        updateCpDiagStr();
        return;
    }

    /* kCpActive: closed-loop current regulation + 4s PPS keepalive + 5s HW WDT kicked above */
    if ((gCp.convStat & 0x02u) == 0u) {
        if (++gCp.noSwitchTicks >= 3u) {
            teardownSc8585Cp(bus6, bus20, "sw_stopped", 20000u);
            return;
        }
    } else {
        gCp.noSwitchTicks = 0u;
    }

    uint32_t wantMv = gCp.reqMv;
    uint32_t maxAllowedV = idealVbus + ((ratio == 4u) ? 1800u : 1000u);
    if (maxAllowedV > gCp.apdoMaxMv) maxAllowedV = gCp.apdoMaxMv;
    const uint32_t stepMv = (ratio == 4u) ? 100u : 60u;

    if (vbatMv >= 4450u || gCp.vbatMv >= 4500u || gCp.ibusMa > targetIbusMa + 200u) {
        wantMv = (wantMv >= floorV + stepMv) ? (wantMv - stepMv) : floorV;
    } else if (gCp.ibusMa + 250u < targetIbusMa && wantMv + stepMv <= maxAllowedV &&
               vbatMv < 4430u && gCp.vbatMv < 4480u) {
        wantMv += stepMv;
    }
    wantMv = (wantMv / 20u) * 20u;

    uint32_t wantMa = targetIbusMa + 250u;
    if (wantMa > gCp.apdoMaxMa) wantMa = gCp.apdoMaxMa;
    const uint32_t maxReqMa = (ratio == 4u) ? 4950u : 5300u;
    if (wantMa > maxReqMa) wantMa = maxReqMa;
    wantMa = (wantMa / 50u) * 50u;

    const bool needUpdate = (wantMv != gCp.reqMv) || (wantMa != gCp.reqMa) ||
                            xring_pd_sink_needs_pps_keepalive(&gPdSink.pdCtx, battNowMs());
    if (needUpdate) {
        xring_pd_tx_frame_t tx = {};
        if (xring_pd_sink_build_pps_request(&gPdSink.pdCtx, gCp.apdoPos, wantMv, wantMa,
                                             true /* hv_vbusp_isolated */, battNowMs(), &tx) && tx.has_tx) {
            jinghu_i2c6_lock();
            (void)sc660xTxFrameLocked(bus6, tx);
            jinghu_i2c6_unlock();
            drainPdRxTxBurst(bus6, 20u, 15u);
            if (gPdSink.pdCtx.contract_active && gPdSink.pdCtx.contract_is_pps) {
                gCp.reqMv = gPdSink.pdCtx.contract_mv;
                gCp.reqMa = gPdSink.pdCtx.contract_ma;
            }
        }
    }
    updateCpDiagStr();
}

static bool pollSc660xUsbPdSink(XringI2cBus *bus, const xring_sc6601a_sample_t &chg, bool cpOvp14Ready)
{
    if (!bus || !bus->isReady() || !chg.valid) return false;
    uint32_t pdEn = 1u;
    if (PE_parse_boot_argn("xring-usb-pd", &pdEn, sizeof(pdEn)) && pdEn == 0u) return false;
    if (&jinghu_usb_otg_boost_active != nullptr && jinghu_usb_otg_boost_active()) {
        resetPdSinkState();
        return false;
    }

    jinghu_i2c6_lock();
    uint8_t pstat = 0u, cc = 0u, ctrl = 0u, role = 0u;
    bool ok = bus->readReg8(kTcpcAddr7, kTcpcRegPwrStat, &pstat) &&
              bus->readReg8(kTcpcAddr7, kTcpcRegCcStat, &cc) &&
              bus->readReg8(kTcpcAddr7, kTcpcRegTcpcCtrl, &ctrl) &&
              bus->readReg8(kTcpcAddr7, kTcpcRegRoleCtrl, &role);
    if (!ok || (pstat & 0x04u) == 0u || (pstat & 0x10u) != 0u) {
        gPdSink.diagState = (static_cast<uint32_t>(cc) << 24) |
                            (static_cast<uint32_t>(pstat) << 16) |
                            (static_cast<uint32_t>(role) << 8) |
                            (ok ? 0xE0u : 0xEFu);
        jinghu_i2c6_unlock();
        if (ok && (pstat & 0x04u) == 0u) {
            if (gPdSink.initialized) {
                resetPdSinkState();
            } else if (gPdSink.force5vSafe && gPdSink.lastDetachMs != 0u &&
                       static_cast<uint32_t>(battNowMs() - gPdSink.lastDetachMs) >= 10000u) {
                gPdSink.force5vSafe = false;
                gPdSink.collapseCount = 0u;
                printf("[JINGHU_PD] clean >10s unplug -> cleared safe-5V lock\n");
            }
        }
        return false;
    }

    const bool settledPassive = (gPdSink.pdCtx.state == XRING_PD_ST_NON_PD_PASSIVE);
    const bool mippsDone = (gPdSink.mipps.state >= XRING_MIPPS_ST_VERIFIED);
    /* Warm-reboot recovery: if a 3.0A Rp PD charger (cc1==3 || cc2==3) dropped our first
     * Get_Source_Cap due to pre-reboot MessageID desync, issue ONE polite USB-PD Soft_Reset
     * (never cuts VBUS, never runs on non-PD 5V PC ports with Default/1.5A Rp!). */
    const uint8_t cc1Now = static_cast<uint8_t>(cc & 0x03u);
    const uint8_t cc2Now = static_cast<uint8_t>((cc >> 2) & 0x03u);
    const bool isRp3A = (cc1Now == 3u) || (cc2Now == 3u);
    gPdSink.rpMa = isRp3A ? 3000u : (((cc1Now == 2u) || (cc2Now == 2u)) ? 1500u : 500u);
    if (gPdSink.initialized && settledPassive && !gPdSink.softResetTried && isRp3A) {
        gPdSink.softResetTried = true;
        xring_pd_tx_frame_t srTx = {};
        gPdSink.pdCtx.tx_msg_id = 0u;
        gPdSink.pdCtx.last_rx_msg_id = 0xFFu;
        xring_pd_sink_emit_ctrl(&gPdSink.pdCtx, XRING_PD_CTRL_SOFT_RESET, &srTx);
        if (srTx.has_tx) {
            (void)sc660xTxFrameLocked(bus, srTx);
        }
        gPdSink.pdCtx.state = XRING_PD_ST_WAIT_SRC_CAP;
        gPdSink.pdCtx.probed_get_cap = false;
        gPdSink.pdCtx.state_enter_ms = battNowMs();
        printf("[JINGHU_PD] warm-reboot Rp3A charger had 0 PDOs -> sent polite Soft_Reset (cc=0x%02x)\n", cc);
    } else if (gPdSink.initialized && (settledPassive || (gPdSink.pdCtx.contract_active && mippsDone && gPdSink.pdCtx.state == XRING_PD_ST_CONTRACT_ACTIVE))) {
        jinghu_i2c6_unlock();
        return false;
    }

    if (!gPdSink.initialized) {
        /* Clear safe-5V lock if user waited >10s between unplug and replug */
        if (gPdSink.force5vSafe && gPdSink.lastDetachMs != 0u &&
            static_cast<uint32_t>(battNowMs() - gPdSink.lastDetachMs) >= 10000u) {
            gPdSink.force5vSafe = false;
            gPdSink.collapseCount = 0u;
        }
        /* 1. Raise SC6601A VAC/VBUS OVP to 14V/14V (0x43) and disable ICO BEFORE requesting >5V */
        uint8_t ico35 = 0u, ovpRb = 0u;
        if (bus->readReg8(XRING_SC6601A_ADDR7, kScRegIcoCtrl, &ico35) && (ico35 & (1u << 6))) {
            (void)bus->writeReg8(XRING_SC6601A_ADDR7, kScRegIcoCtrl, static_cast<uint8_t>(ico35 & ~(1u << 6)));
        }
        (void)bus->writeReg8(XRING_SC6601A_ADDR7, kScRegVacVbusOvp, 0x43u);
        if (bus->readReg8(XRING_SC6601A_ADDR7, kScRegVacVbusOvp, &ovpRb)) {
            gPdSink.ovp14Ready = (ovpRb == 0x43u) && cpOvp14Ready && !gPdSink.force5vSafe;
        }

        /* 2. Passive-safe SC660X TCPC PD-PHY wakeup (ZERO SW reset, ZERO DRP toggle, preserve Rd/Rd!)
         * Verified in stock tcpc_sc660x.ko sc660x_tcpc_init & sc660x_set_low_power_mode(0):
         * 0x99 bit 1 MUST be 1 and 0x90 bit 3 MUST be 0 for the USB-PD BMC PHY to transmit/receive! */
        uint8_t r90 = 0u, r99 = 0u;
        if (bus->readReg8(kTcpcAddr7, 0x90u, &r90) && (r90 & 0x08u) != 0u) {
            (void)bus->writeReg8(kTcpcAddr7, 0x90u, static_cast<uint8_t>(r90 & ~0x08u));
        }
        if (bus->readReg8(kTcpcAddr7, 0x99u, &r99) && (r99 & 0x02u) == 0u) {
            (void)bus->writeReg8(kTcpcAddr7, 0x99u, static_cast<uint8_t>(r99 | 0x02u));
        }
        (void)bus->writeReg8(kTcpcAddr7, 0x9Bu, 0x20u);
        (void)bus->writeReg8(kTcpcAddr7, 0xA2u, 0x04u);
        (void)bus->writeReg8(kTcpcAddr7, 0xA3u, 0x4Au);
        (void)bus->writeReg8(kTcpcAddr7, 0xA4u, 0x01u);

        uint8_t cc1 = static_cast<uint8_t>(cc & 0x03u);
        uint8_t cc2 = static_cast<uint8_t>((cc >> 2) & 0x03u);
        if ((cc1 != 0u && cc2 == 0u) || (cc2 != 0u && cc1 == 0u)) {
            uint8_t wantOrient = (cc2 != 0u && cc1 == 0u) ? 1u : 0u;
            if ((ctrl & 1u) != wantOrient) {
                (void)bus->writeReg8(kTcpcAddr7, kTcpcRegTcpcCtrl, static_cast<uint8_t>((ctrl & ~1u) | wantOrient));
            }
        }
        /* PD Rev 3.0 Sink UFP (MSG_HDR_INFO=0x04 -> Rev3.0 bits[2:1]=10) */
        (void)bus->writeReg8(kTcpcAddr7, kTcpcRegMsgHdr, 0x04u);
        (void)bus->writeReg8(kTcpcAddr7, 0x52u, 0x00u);
        (void)bus->writeReg8(kTcpcAddr7, 0x53u, 0x00u);
        (void)bus->writeReg8(kTcpcAddr7, kTcpcRegAlertL, 0xFBu);
        (void)bus->writeReg8(kTcpcAddr7, kTcpcRegAlertH, 0xFFu);
        (void)bus->writeReg8(kTcpcAddr7, kTcpcRegRxDet, 0x21u);

        xring_pd_sink_init(&gPdSink.pdCtx, (gPdSink.ovp14Ready ? kPdStage1BuckMaxMv : XRING_PD_STAGE1_MAX_VBUS_MV));
        xring_pd_sink_on_attach(&gPdSink.pdCtx, battNowMs(), gPdSink.ovp14Ready);
        xring_mipps_auth_init(&gPdSink.mipps, mach_absolute_time());
        gPdSink.lastDataRoleDfp = false;
        gPdSink.initialized = true;
        gPdSink.diagState = (static_cast<uint32_t>(cc) << 24) |
                            (static_cast<uint32_t>(pstat) << 16) |
                            (static_cast<uint32_t>(role) << 8) |
                            (gPdSink.ovp14Ready ? 0x01u : 0x00u);
        printf("[JINGHU_PD] PD3+MiPPS init cc=0x%02x pstat=0x%02x role=0x%02x ctrl=0x%02x ovp14=%u(sc=0x%02x,cp=%u,s5=%u)\n",
               cc, pstat, role, ctrl, gPdSink.ovp14Ready ? 1u : 0u, ovpRb,
               cpOvp14Ready ? 1u : 0u, gPdSink.force5vSafe ? 1u : 0u);
    }
    jinghu_i2c6_unlock();

    /* Fast non-blocking PD 3.0 + Xiaomi MiPPS SVID 0x2717 step burst (up to 95x 15ms = 1425ms)
     * so warm-boot Get_Source_Cap at 600ms always stays inside the burst to receive Source_Cap+Accept+PS_RDY! */
    bool contractChanged = false;
    const bool prevContract = gPdSink.pdCtx.contract_active;
    const uint32_t prevMv = gPdSink.pdCtx.contract_mv;
    const uint8_t prevSrcCaps = gPdSink.pdCtx.src_cap_count;

    for (uint32_t step = 0u; step < 95u; ++step) {
        const uint32_t nowMs = battNowMs();
        jinghu_i2c6_lock();
        uint8_t al = 0u, ah = 0u;
        bool rdOk = bus->readReg8(kTcpcAddr7, kTcpcRegAlertL, &al) &&
                    bus->readReg8(kTcpcAddr7, kTcpcRegAlertH, &ah);
        if (!rdOk) {
            jinghu_i2c6_unlock();
            break;
        }
        const uint16_t alert = static_cast<uint16_t>(al) | (static_cast<uint16_t>(ah) << 8);
        if ((alert & XRING_TCPCI_ALERT_RX_HARD_RST) != 0u) {
            (void)bus->writeReg8(kTcpcAddr7, kTcpcRegAlertL, 0x08u);
            xring_pd_sink_on_hard_reset(&gPdSink.pdCtx, nowMs);
            xring_mipps_auth_reset(&gPdSink.mipps, mach_absolute_time());
            gPdSink.lastDataRoleDfp = false;
        }
        const uint16_t txBits = static_cast<uint16_t>(alert & (XRING_TCPCI_ALERT_TX_FAILED |
                                                               XRING_TCPCI_ALERT_TX_DISCARDED |
                                                               XRING_TCPCI_ALERT_TX_SUCCESS));
        if (txBits != 0u) {
            (void)bus->writeReg8(kTcpcAddr7, kTcpcRegAlertL, static_cast<uint8_t>(txBits & 0xFFu));
            xring_pd_sink_on_tx_result(&gPdSink.pdCtx, txBits, nowMs);
        }

        if ((al & 0x04u) != 0u) {
            uint8_t hdr4[4] = {};
            if (bus->readBlock(kTcpcAddr7, kTcpcRegRxCnt, hdr4, 4u)) {
                uint8_t rxCnt = hdr4[0];
                uint8_t frameType = hdr4[1];
                uint16_t hdr = static_cast<uint16_t>(hdr4[2]) | (static_cast<uint16_t>(hdr4[3]) << 8);
                uint8_t nObj = static_cast<uint8_t>((hdr >> 12) & 0x07u);
                uint8_t payload[28] = {};
                uint32_t objs[7] = {};
                uint8_t dbytes = (rxCnt > 3u) ? static_cast<uint8_t>(rxCnt - 3u) : 0u;
                if (dbytes > sizeof(payload)) dbytes = sizeof(payload);
                if (dbytes > 0u) (void)bus->readBlock(kTcpcAddr7, kTcpcRegRxData, payload, dbytes);
                for (uint8_t i = 0u; i < nObj && i < 7u && (i * 4u + 3u) < dbytes; ++i) {
                    objs[i] = static_cast<uint32_t>(payload[i * 4u + 0u]) |
                              (static_cast<uint32_t>(payload[i * 4u + 1u]) << 8) |
                              (static_cast<uint32_t>(payload[i * 4u + 2u]) << 16) |
                              (static_cast<uint32_t>(payload[i * 4u + 3u]) << 24);
                }
                (void)bus->writeReg8(kTcpcAddr7, kTcpcRegAlertL, 0x04u);
                if ((ah & 0x04u) != 0u) (void)bus->writeReg8(kTcpcAddr7, kTcpcRegAlertH, 0x04u);

                xring_pd_tx_frame_t rxTx = {};
                xring_pd_sink_on_rx(&gPdSink.pdCtx, frameType, hdr, objs, nObj, nowMs, &rxTx);
                if (rxTx.has_tx) {
                    (void)sc660xTxFrameLocked(bus, rxTx);
                }
            } else {
                (void)bus->writeReg8(kTcpcAddr7, kTcpcRegAlertL, 0x04u);
            }
        } else {
            /* Tick PD sink (polite Get_Source_Cap after 600ms if booted attached) */
            xring_pd_tx_frame_t tickTx = {};
            xring_pd_sink_tick(&gPdSink.pdCtx, nowMs, &tickTx);
            if (tickTx.has_tx) {
                (void)sc660xTxFrameLocked(bus, tickTx);
            } else if (gPdSink.pdCtx.contract_active && gPdSink.pdCtx.num_pdos >= 2u &&
                       gPdSink.mipps.state < XRING_MIPPS_ST_VERIFIED) {
                /* Sync TCPC MSG_HDR_INFO (0x2E) immediately if DR_Swap promoted us to DFP */
                if (gPdSink.pdCtx.data_role_dfp != gPdSink.lastDataRoleDfp) {
                    gPdSink.lastDataRoleDfp = gPdSink.pdCtx.data_role_dfp;
                    uint8_t revBits = (gPdSink.pdCtx.spec_rev >= XRING_PD_REV_30) ? 0x04u : 0x02u;
                    uint8_t hdrInfo = static_cast<uint8_t>(revBits | (gPdSink.lastDataRoleDfp ? 0x08u : 0x00u));
                    (void)bus->writeReg8(kTcpcAddr7, kTcpcRegMsgHdr, hdrInfo);
                    (void)bus->writeReg8(kTcpcAddr7, 0x52u, gPdSink.lastDataRoleDfp ? 0x20u : 0x00u);
                    (void)bus->writeReg8(kTcpcAddr7, 0x53u, 0x00u);
                }
                xring_mipps_state_t prevMi = gPdSink.mipps.state;
                xring_mipps_tx_action_t act = {};
                xring_mipps_auth_step(&gPdSink.mipps,
                                      gPdSink.pdCtx.contract_active, gPdSink.pdCtx.num_pdos,
                                      gPdSink.pdCtx.data_role_dfp, gPdSink.pdCtx.dr_swap_rejected,
                                      gPdSink.pdCtx.vdm_rx_seq, gPdSink.pdCtx.last_vdm_vdos,
                                      gPdSink.pdCtx.last_vdm_cnt, gPdSink.pdCtx.src_cap_count,
                                      nowMs, &act);
                xring_pd_tx_frame_t miTx = {};
                if (act.send_dr_swap && xring_pd_sink_build_dr_swap(&gPdSink.pdCtx, nowMs, &miTx)) {
                    (void)sc660xTxFrameLocked(bus, miTx);
                } else if (act.send_vdm && xring_pd_sink_build_vdm(&gPdSink.pdCtx, act.vdm_vdos, act.vdm_cnt, &miTx)) {
                    (void)sc660xTxFrameLocked(bus, miTx);
                } else if (act.send_get_src_cap && xring_pd_sink_build_get_source_cap(&gPdSink.pdCtx, nowMs, &miTx)) {
                    (void)sc660xTxFrameLocked(bus, miTx);
                }
                if (gPdSink.mipps.state != prevMi) {
                    printf("[JINGHU_PD] MiPPS st %u->%u vid=0x%04x id=0x%04x svid2717=%u ver=0x%x verif=%u cap_ref=%u\n",
                           static_cast<unsigned>(prevMi), static_cast<unsigned>(gPdSink.mipps.state),
                           gPdSink.mipps.adapter_vid, gPdSink.mipps.adapter_id,
                           gPdSink.mipps.has_mi_svid ? 1u : 0u, gPdSink.mipps.ta_version,
                           gPdSink.mipps.adapter_verified ? 1u : 0u, gPdSink.mipps.caps_refreshed ? 1u : 0u);
                }
            }
        }
        jinghu_i2c6_unlock();

        if (gPdSink.pdCtx.state == XRING_PD_ST_NON_PD_PASSIVE) break;
        if (gPdSink.pdCtx.contract_active && gPdSink.mipps.state >= XRING_MIPPS_ST_VERIFIED &&
            gPdSink.pdCtx.state == XRING_PD_ST_CONTRACT_ACTIVE) {
            break;
        }
        IOSleep(15);
    }

    updatePdSummary();
    snprintf(gPdSink.txRxDiag, sizeof(gPdSink.txRxDiag),
             "st=%u mi=%u tx=%u/%u rx=%u hrst=%u sr=%u rp=%u",
             static_cast<unsigned>(gPdSink.pdCtx.state),
             static_cast<unsigned>(gPdSink.mipps.state),
             static_cast<unsigned>(gPdSink.pdCtx.tx_count),
             static_cast<unsigned>(gPdSink.pdCtx.tx_fail_count),
             static_cast<unsigned>(gPdSink.pdCtx.rx_count),
             static_cast<unsigned>(gPdSink.pdCtx.hard_reset_count),
             gPdSink.softResetTried ? 1u : 0u,
             gPdSink.rpMa);
    if (gPdSink.pdCtx.src_cap_count != prevSrcCaps ||
        gPdSink.pdCtx.contract_active != prevContract ||
        gPdSink.pdCtx.contract_mv != prevMv) {
        contractChanged = true;
        if (gPdSink.pdCtx.contract_active && gPdSink.reqMv >= 8500u) {
            gPdSink.last9vReqMs = battNowMs();
        }
        printf("[JINGHU_PD] Caps#%u rev=%u active=%u %umV/%umA pps=%u(max=%umV/%umA) mi=%u(v=%u,id=0x%x) [%s]\n",
               gPdSink.pdCtx.src_cap_count, gPdSink.pdCtx.spec_rev,
               gPdSink.pdCtx.contract_active ? 1u : 0u, gPdSink.reqMv, gPdSink.reqMa,
               gPdSink.ppsCount, gPdSink.maxPpsMv, gPdSink.maxPpsMa,
               static_cast<unsigned>(gPdSink.mipps.state),
               gPdSink.mipps.adapter_verified ? 1u : 0u, gPdSink.mipps.adapter_id,
               gPdSink.pdoSummary);
    }
    return contractChanged;
}

static void applySafeBuckChargingLocked(XringI2cBus *bus, const xring_sc6601a_sample_t &chg,
                                        bool tcpcVbus, uint32_t battPackMv,
                                        int32_t tempCentiC, bool logChange)
{
    if (!bus || !bus->isReady() || !chg.valid) return;
    uint32_t en = 1u;
    if (PE_parse_boot_argn("xring-safe-chg", &en, sizeof(en)) && en == 0u) return;
    if (&jinghu_usb_otg_boost_active != nullptr && jinghu_usb_otg_boost_active()) return;
    if (gCp.state == kCpActive || gCp.state == kCpPpsRamping || gCp.vbuspIsolated) return;

    /* Ensure SC6601A buck is NOT left isolated by vbusp-gpio=1 or blocked by SC8585 OVPGATE */
    if (tcpcVbus) {
        if (&jinghu_usb_set_vbusp_gpio != nullptr && &jinghu_usb_get_vbusp_gpio != nullptr &&
            jinghu_usb_get_vbusp_gpio()) {
            jinghu_usb_set_vbusp_gpio(false);
        }
        if (gCp.present && gBusCpGlobal && gI2c20Lock) {
            IOLockLock(gI2c20Lock);
            sc8585SetBuckPassThroughLocked(gBusCpGlobal);
            IOLockUnlock(gI2c20Lock);
        }
    }

    const uint32_t vbusMv = xring_sc6601a_adc_to_mv(chg.vbus_adc_be, 3750u);
    const uint32_t ibusMa = xring_sc6601a_adc_to_mv(chg.ibus_adc_be, 2500u);
    const uint32_t vbatMv = xring_sc6601a_adc_to_mv(chg.vbat_adc_be, 1250u);
    gScAdcDiag = (static_cast<uint64_t>(vbusMv & 0xFFFFu) << 32) |
                 (static_cast<uint64_t>(ibusMa & 0xFFFFu) << 16) |
                 static_cast<uint64_t>(vbatMv & 0xFFFFu);

    const bool vbusPresent = tcpcVbus ||
        ((((chg.hk_int_stat & (XRING_SC_HK_VBUS_PRESENT | XRING_SC_HK_VAC_PRESENT)) != 0u) ||
          ((chg.chg_stat0 & XRING_SC_CHG_VBUS_GOOD) != 0u) ||
          (vbusMv >= 4400u)) &&
         (vbusMv >= 4400u) && (vbusMv <= 12800u));
    if (!vbusPresent) return;

    /* Per-cell voltage from 2S bq27z561 pack (7418mV -> 3709mV); never let SC6601A vbatMv==0 throttle to 500mA! */
    const uint32_t cellMv = (battPackMv >= 5200u) ? (battPackMv / 2u)
                          : (battPackMv >= 2500u) ? battPackMv
                          : (vbatMv >= 2500u ? vbatMv : 3800u);

    /* Thermal + voltage taper guardrails (fail-closed to 500 mA if outside safe envelope) */
    const bool pd12vActive = (gPdSink.pdCtx.contract_active && gPdSink.reqMv >= 11500u) || (vbusMv >= 11200u);
    const bool pd9vActive = pd12vActive || (gPdSink.pdCtx.contract_active && gPdSink.reqMv >= 8500u) || (vbusMv >= 8200u);
    const bool rp3a5v = (!pd9vActive) && (gPdSink.rpMa >= 3000u);
    uint32_t wantIindpm = pd9vActive ? kSafeIindpm9vMa : (rp3a5v ? 2500u : kSafeIindpm5vMa);
    uint32_t wantIchg   = pd9vActive ? kSafeIchg9vMa   : (rp3a5v ? 3000u : kSafeIchg5vMa);
    if (tempCentiC >= 4300 || tempCentiC < 500 || cellMv < 3000u || cellMv >= 4480u) {
        wantIindpm = 500u;
        wantIchg   = 500u;
    } else if (tempCentiC >= 4000 || cellMv >= 4380u) {
        wantIindpm = 1200u;
        wantIchg   = 1000u;
    }

    const uint8_t iindpmCode = static_cast<uint8_t>((wantIindpm - 100u) / 50u) & 0x3Fu;
    const uint8_t ichgCode   = static_cast<uint8_t>(wantIchg / 50u) & 0x7Fu;
    /* SC6601A kVindpm[]: 5=4500mV, 10=8200mV (9V PD), 14=10500mV (12V PD) */
    const uint8_t vindpmIdx  = pd12vActive ? 14u : (pd9vActive ? 10u : 5u);

    jinghu_i2c6_lock();
    uint8_t r07 = 0u, r0f = 0u, r32 = 0u, r33 = 0u, r34 = 0u, r3c = 0u;
    bool rdOk = bus->readReg8(XRING_SC6601A_ADDR7, kScRegHkCtrl, &r07) &&
                bus->readReg8(XRING_SC6601A_ADDR7, kScRegHkAdcCtrl, &r0f) &&
                bus->readReg8(XRING_SC6601A_ADDR7, kScRegIchgCc, &r32) &&
                bus->readReg8(XRING_SC6601A_ADDR7, kScRegVindpm, &r33) &&
                bus->readReg8(XRING_SC6601A_ADDR7, kScRegIindpm, &r34) &&
                bus->readReg8(XRING_SC6601A_ADDR7, kScRegChgCtrl, &r3c);
    if (rdOk) {
        /* 0. Keep continuous ADC alive while VBUS present (re-enables if WDT/unplug cleared ADC_EN!) */
        if ((r0f & 0x80u) == 0u) {
            (void)bus->writeReg8(XRING_SC6601A_ADDR7, kScRegHkAdcCtrl, 0x80u);
            (void)bus->writeReg8(XRING_SC6601A_ADDR7, static_cast<uint8_t>(kScRegHkAdcCtrl + 1u), 0x00u);
            r0f = 0x80u;
        }

        /* 0b. Keep 14V/14V VAC/VBUS OVP & ICO-disabled armed during 9V PD (prevents hot-replug OVP trip) */
        if (pd9vActive) {
            uint8_t ovp = 0u, ico = 0u;
            if (bus->readReg8(XRING_SC6601A_ADDR7, kScRegVacVbusOvp, &ovp) && ovp != 0x43u) {
                (void)bus->writeReg8(XRING_SC6601A_ADDR7, kScRegVacVbusOvp, 0x43u);
            }
            if (bus->readReg8(XRING_SC6601A_ADDR7, kScRegIcoCtrl, &ico) && (ico & (1u << 6))) {
                (void)bus->writeReg8(XRING_SC6601A_ADDR7, kScRegIcoCtrl, static_cast<uint8_t>(ico & ~(1u << 6)));
            }
        }

        /* 1. Arm 40s hardware watchdog (WD_TIMER=5) + kick (WD_TIME_RST=1) so hang auto-reverts to 500mA */
        uint8_t w07 = static_cast<uint8_t>((r07 & ~0x0Fu) | (1u << 3) | 5u);
        (void)bus->writeReg8(XRING_SC6601A_ADDR7, kScRegHkCtrl, w07);

        /* 2. Ensure VINDPM is enabled (bit4=0) and matched to 5V (4500mV) / 9V PD (8200mV) */
        uint8_t w33 = static_cast<uint8_t>((r33 & 0xE0u) | vindpmIdx);
        if (w33 != r33) (void)bus->writeReg8(XRING_SC6601A_ADDR7, kScRegVindpm, w33);

        /* 3. Update IINDPM & ICHG_CC (ensure IINDPM_DIS bit7=0 so hardware current limit is enforced) */
        uint8_t w34 = iindpmCode;
        uint8_t w32 = static_cast<uint8_t>((r32 & 0x80u) | ichgCode);
        if (w34 != r34) (void)bus->writeReg8(XRING_SC6601A_ADDR7, kScRegIindpm, w34);
        if (w32 != r32) (void)bus->writeReg8(XRING_SC6601A_ADDR7, kScRegIchgCc, w32);

        /* 4. Ensure buck charging path is active: HIZ_EN(7)=0, DIS_BUCKCHG_PATH(5)=0, BOOST_EN(1)=0, CHG_EN(0)=1 */
        uint8_t w3c = static_cast<uint8_t>((r3c & ~0xA2u) | 0x01u);
        if (w3c != r3c) (void)bus->writeReg8(XRING_SC6601A_ADDR7, kScRegChgCtrl, w3c);

        gScRegDiag = (static_cast<uint64_t>(w07) << 56) |
                     (static_cast<uint64_t>(r0f) << 48) |
                     (static_cast<uint64_t>(w32) << 40) |
                     (static_cast<uint64_t>(w33) << 32) |
                     (static_cast<uint64_t>(w34) << 24) |
                     (static_cast<uint64_t>(w3c) << 16) |
                     (static_cast<uint64_t>(chg.chg_stat0) << 8) |
                     static_cast<uint64_t>(chg.chg_stat1);

        if (logChange || w34 != r34 || w32 != r32 || w3c != r3c || w33 != r33) {
            printf("[JINGHU_BATT] safe_chg vbus=%umV ibus=%umA cell=%umV pd9=%u tgt=(%umA/%umA) r34=%02x->%02x r32=%02x->%02x r33=%02x->%02x r3c=%02x->%02x s0=%02x s1=%02x\n",
                   vbusMv, ibusMa, cellMv, pd9vActive ? 1u : 0u, wantIindpm, wantIchg,
                   r34, w34, r32, w32, r33, w33, r3c, w3c, chg.chg_stat0, chg.chg_stat1);
        }
    }
    jinghu_i2c6_unlock();
}

static bool lookupArmIoReg(const char *nodePath, uint64_t *outPa, uint64_t *outSz)
{
    IORegistryEntry *soc = IORegistryEntry::fromPath("/arm-io", gIODTPlane);
    if (!soc) return false;
    IORegistryEntry *node = IORegistryEntry::fromPath(nodePath, gIODTPlane);
    if (!node) {
        soc->release();
        return false;
    }
    OSData *ranges = OSDynamicCast(OSData, soc->getProperty("ranges"));
    OSData *reg = OSDynamicCast(OSData, node->getProperty("reg"));
    uint64_t bus[3] = {};
    uint64_t region[2] = {};
    bool ok = (ranges != nullptr) && (ranges->getLength() >= sizeof(bus)) &&
              (reg != nullptr) && (reg->getLength() >= sizeof(region));
    if (ok) {
        memcpy(bus, ranges->getBytesNoCopy(), sizeof(bus));
        memcpy(region, reg->getBytesNoCopy(), sizeof(region));
    }
    soc->release();
    node->release();
    if (!ok) return false;
    if (region[0] < bus[0] || (region[0] - bus[0]) > bus[2] ||
        region[1] == 0u || region[1] > bus[2] - (region[0] - bus[0])) {
        return false;
    }
    *outPa = bus[1] + (region[0] - bus[0]);
    *outSz = region[1];
    return true;
}

static void enablePeriCrgI2cBit(uint32_t bit)
{
    if (bit >= 32u) return;
    uint64_t pa = 0u, sz = 0u;
    if (!lookupArmIoReg("/arm-io/peri-crg", &pa, &sz) || sz < 0x200u) return;
    OSSharedPtr<IOMemoryDescriptor> desc(
        IOMemoryDescriptor::withPhysicalAddress(pa, 0x800u, kIODirectionInOut), OSNoRetain);
    if (!desc) return;
    IOMemoryMap *map = desc->map(kIOMapAnywhere | kIOMapInhibitCache);
    if (!map) return;
    uintptr_t base = static_cast<uintptr_t>(map->getVirtualAddress());
    uint32_t mask = 1u << bit;
    auto rd = [base](uint32_t off) -> uint32_t {
        uint32_t v = *reinterpret_cast<volatile uint32_t *>(base + off);
        __asm__ volatile("dsb ld" ::: "memory");
        return v;
    };
    auto wr = [base](uint32_t off, uint32_t val) {
        __asm__ volatile("dsb st" ::: "memory");
        *reinterpret_cast<volatile uint32_t *>(base + off) = val;
        __asm__ volatile("dsb sy" ::: "memory");
    };
    if ((rd(0x018u) & mask) == 0u) wr(0x010u, mask);
    if ((rd(0x028u) & mask) == 0u) wr(0x020u, mask);
    if ((rd(0x118u) & mask) == 0u) wr(0x110u, mask);
    if ((rd(0x128u) & mask) == 0u) wr(0x120u, mask);
    IODelay(100);
    map->release();
}

static bool sampleBq27z561(XringI2cBus *bus, xring_fg_sample_t *out, bool recordDiag)
{
    memset(out, 0, sizeof(*out));
    if (!bus || !bus->isReady()) {
        if (recordDiag) gFgProbeDiag = 0x00010000u; /* bus not ready */
        return false;
    }

    uint16_t volt = 0u, soc = 0u, temp = 0u, curr = 0u, avg = 0u;
    uint16_t flags = 0u, rm = 0u, fcc = 0u, dc = 0u, cc = 0u, tte = 0xFFFFu, ttf = 0xFFFFu;

    if (!bus->readWord16LE(XRING_BQ27Z561_ADDR7, XRING_BQ_REG_VOLT, &volt)) {
        if (recordDiag) gFgProbeDiag = 0x00020000u | (bus->lastAbortSource() & 0xFFFFu);
        return false;
    }
    if (!bus->readWord16LE(XRING_BQ27Z561_ADDR7, XRING_BQ_REG_SOC, &soc)) {
        if (recordDiag) gFgProbeDiag = 0x00030000u | (volt & 0xFFFFu);
        return false;
    }
    if (!bus->readWord16LE(XRING_BQ27Z561_ADDR7, XRING_BQ_REG_TEMP, &temp)) {
        if (recordDiag) gFgProbeDiag = 0x00040000u | (volt & 0xFFFFu);
        return false;
    }
    (void)bus->readWord16LE(XRING_BQ27Z561_ADDR7, XRING_BQ_REG_CURR, &curr);
    (void)bus->readWord16LE(XRING_BQ27Z561_ADDR7, XRING_BQ_REG_AI, &avg);
    (void)bus->readWord16LE(XRING_BQ27Z561_ADDR7, XRING_BQ_REG_FLAGS, &flags);
    (void)bus->readWord16LE(XRING_BQ27Z561_ADDR7, XRING_BQ_REG_RM, &rm);
    (void)bus->readWord16LE(XRING_BQ27Z561_ADDR7, XRING_BQ_REG_FCC, &fcc);
    (void)bus->readWord16LE(XRING_BQ27Z561_ADDR7, XRING_BQ_REG_DC, &dc);
    (void)bus->readWord16LE(XRING_BQ27Z561_ADDR7, XRING_BQ_REG_CC, &cc);
    (void)bus->readWord16LE(XRING_BQ27Z561_ADDR7, XRING_BQ_REG_TTE, &tte);
    (void)bus->readWord16LE(XRING_BQ27Z561_ADDR7, XRING_BQ_REG_TTF, &ttf);

    out->valid = true;
    out->voltage_mv = volt;
    out->rsoc_pct = soc;
    out->raw_temp_0p1k = temp;
    out->current_ma = static_cast<int16_t>(curr);
    out->avg_current_ma = static_cast<int16_t>(avg);
    out->flags = flags;
    out->rm_mah = rm;
    out->fcc_mah = fcc;
    out->dc_mah = dc;
    out->cycle_count = cc;
    out->tte_min = tte;
    out->ttf_min = ttf;
    if (recordDiag) {
        gFgProbeDiag = 0x80000000u | ((static_cast<uint32_t>(soc) & 0xFFu) << 16) | (volt & 0xFFFFu);
    }
    /* Support both 1S (2500..5200 mV) and 2S (5200..9200 mV) standalone bq27z561 packs */
    return (volt >= 2500u && volt <= 9200u) && (soc <= 100u) && (temp >= 2230u && temp <= 3630u);
}

static bool sampleSc6601aLocked(XringI2cBus *bus, xring_sc6601a_sample_t *out)
{
    memset(out, 0, sizeof(*out));
    if (!bus || !bus->isReady()) return false;

    jinghu_i2c6_lock();
    uint8_t devId = 0u, hkStat = 0u, chg0 = 0u, chg1 = 0u;
    bool ok = bus->readReg8(XRING_SC6601A_ADDR7, XRING_SC_REG_DEV_ID, &devId) &&
              xring_sc6601a_id_valid(devId);
    if (ok) {
        (void)bus->readReg8(XRING_SC6601A_ADDR7, XRING_SC_REG_HK_INT_STAT, &hkStat);
        (void)bus->readReg8(XRING_SC6601A_ADDR7, XRING_SC_REG_CHG_INT_STAT0, &chg0);
        (void)bus->readReg8(XRING_SC6601A_ADDR7, XRING_SC_REG_CHG_INT_STAT1, &chg1);
        uint8_t b2[2] = {};
        if (bus->readBlock(XRING_SC6601A_ADDR7, XRING_SC_REG_VBUS_ADC, b2, 2u)) {
            out->vbus_adc_be = static_cast<uint16_t>((static_cast<uint16_t>(b2[0]) << 8) | b2[1]);
        }
        if (bus->readBlock(XRING_SC6601A_ADDR7, XRING_SC_REG_IBUS_ADC, b2, 2u)) {
            out->ibus_adc_be = static_cast<uint16_t>((static_cast<uint16_t>(b2[0]) << 8) | b2[1]);
        }
        if (bus->readBlock(XRING_SC6601A_ADDR7, XRING_SC_REG_VBAT_ADC, b2, 2u)) {
            out->vbat_adc_be = static_cast<uint16_t>((static_cast<uint16_t>(b2[0]) << 8) | b2[1]);
        }
        out->dev_id = devId;
        out->hk_int_stat = hkStat;
        out->chg_stat0 = chg0;
        out->chg_stat1 = chg1;
        out->valid = true;
    }
    jinghu_i2c6_unlock();
    return ok;
}

} // namespace

class JinghuBattery : public IOPMPowerSource {
    OSDeclareDefaultStructors(JinghuBattery)

    IOWorkLoop *workLoop_ = nullptr;
    IOTimerEventSource *pollTimer_ = nullptr;
    XringI2cBus busChg_;
    XringI2cBus busFgMaster_;
    XringI2cBus busFgSlave_;
    bool stopping_ = false;
    bool lastExtConn_ = false;
    bool lastCharging_ = false;
    uint32_t lastSoc_ = 0xFFFFFFFFu;
    uint32_t lastTempBucket_ = 0xFFFFFFFFu;
    uint32_t lastAdapterWatts_ = 0xFFFFFFFFu;
    uint64_t lastStatusNotifyMs_ = 0ULL;
    uint32_t sampleCount_ = 0u;
    uint32_t lastPubPdHash_ = 0xFFFFFFFFu;
    uint64_t lastPubScDiag_ = 0xFFFFFFFFFFFFFFFFULL;
    uint32_t lastPubCpHash_ = 0xFFFFFFFFu;
    uint32_t lastPubWlsHash_ = 0xFFFFFFFFu;

    const OSSymbol *symFullyCharged_    = nullptr;
    const OSSymbol *symRawExternal_     = nullptr;
    const OSSymbol *symTemperature_     = nullptr;
    const OSSymbol *symInstantAmperage_ = nullptr;
    const OSSymbol *symRawCurrCap_      = nullptr;
    const OSSymbol *symRawMaxCap_       = nullptr;
    const OSSymbol *symNominalCap_      = nullptr;
    const OSSymbol *symDesignCap_       = nullptr;
    const OSSymbol *symAdapterDetails_  = nullptr;
    const OSSymbol *symBatteryHealth_   = nullptr;
    const OSSymbol *symChargerData_     = nullptr;
    const OSSymbol *symBatteryData_     = nullptr;

    void setPSNumberU32(const OSSymbol *sym, uint32_t val)
    {
        if (!sym) return;
        OSNumber *n = OSNumber::withNumber(static_cast<unsigned long long>(val), 32u);
        if (n) { setPSProperty(sym, n); n->release(); }
    }

    void setPSNumberS32(const OSSymbol *sym, int32_t val)
    {
        if (!sym) return;
        OSNumber *n = OSNumber::withNumber(static_cast<unsigned long long>(static_cast<int64_t>(val)), 32u);
        if (n) { setPSProperty(sym, n); n->release(); }
    }

    void publishSnapshot(const xring_battery_snapshot_t &snap, bool forceNotify = false)
    {
        setBatteryInstalled(snap.battery_installed);
        setExternalConnected(snap.external_connected);
        setExternalChargeCapable(snap.external_charge_capable);
        setIsCharging(snap.is_charging);
        setAtWarnLevel(snap.at_warn);
        setAtCriticalLevel(snap.at_critical);
        setCurrentCapacity(snap.soc_pct);
        setMaxCapacity(100u);
        setVoltage(snap.voltage_mv);
        setAmperage(snap.current_ma);
        setCycleCount(snap.cycle_count);
        setTimeRemaining(snap.time_remaining_min);

        if (symFullyCharged_) {
            setPSProperty(symFullyCharged_, snap.fully_charged ? kOSBooleanTrue : kOSBooleanFalse);
        }
        if (symRawExternal_) {
            setPSProperty(symRawExternal_, snap.external_connected ? kOSBooleanTrue : kOSBooleanFalse);
        }
        setPSNumberS32(symTemperature_, snap.temp_centi_c);
        setPSNumberS32(symInstantAmperage_, snap.current_ma);
        setPSNumberU32(symRawCurrCap_, snap.raw_rm_mah);
        setPSNumberU32(symRawMaxCap_, snap.raw_fcc_mah);
        setPSNumberU32(symNominalCap_, snap.raw_fcc_mah);
        setPSNumberU32(symDesignCap_, snap.design_cap_mah ? snap.design_cap_mah : 6100u);

        if (symBatteryHealth_) {
            OSString *h = OSString::withCString("Good");
            if (h) { setPSProperty(symBatteryHealth_, h); h->release(); }
        }
        if (symChargerData_) {
            OSDictionary *cd = OSDictionary::withCapacity(3u);
            if (cd) {
                const uint32_t notChgReason = (!snap.external_connected || snap.is_charging) ? 0u : 1u;
                OSNumber *nChg = OSNumber::withNumber(snap.is_charging ? 1ULL : 0ULL, 32u);
                OSNumber *nNcr = OSNumber::withNumber(static_cast<unsigned long long>(notChgReason), 32u);
                OSNumber *nScr = OSNumber::withNumber(0ULL, 32u);
                if (nChg) { cd->setObject("IsCharging", nChg); nChg->release(); }
                if (nNcr) { cd->setObject("NotChargingReason", nNcr); nNcr->release(); }
                if (nScr) { cd->setObject("SlowChargingReason", nScr); nScr->release(); }
                setPSProperty(symChargerData_, cd);
                cd->release();
            }
        }
        if (symBatteryData_) {
            OSDictionary *bd = OSDictionary::withCapacity(9u);
            if (bd) {
                const uint32_t desCap = snap.design_cap_mah ? snap.design_cap_mah : 6100u;
                const uint32_t fccCap = snap.raw_fcc_mah ? snap.raw_fcc_mah : desCap;
                OSString *bSer = OSString::withCString("DIJUN-BAT-0001");
                OSNumber *bChem = OSNumber::withNumber(0x0101ULL, 32u);
                OSNumber *bCyc = OSNumber::withNumber(static_cast<unsigned long long>(snap.cycle_count), 32u);
                OSNumber *bDes = OSNumber::withNumber(static_cast<unsigned long long>(desCap), 32u);
                OSNumber *bNom = OSNumber::withNumber(static_cast<unsigned long long>(fccCap), 32u);
                OSNumber *bFcc = OSNumber::withNumber(static_cast<unsigned long long>(fccCap), 32u);
                OSNumber *bSoc = OSNumber::withNumber(static_cast<unsigned long long>(snap.soc_pct), 32u);
                OSNumber *bPf  = OSNumber::withNumber(0ULL, 32u);
                OSNumber *bFlags = OSNumber::withNumber(0x80ULL, 32u);
                if (bSer)   { bd->setObject("Serial", bSer); bSer->release(); }
                if (bChem)  { bd->setObject("ChemID", bChem); bChem->release(); }
                if (bCyc)   { bd->setObject("CycleCount", bCyc); bCyc->release(); }
                if (bDes)   { bd->setObject("DesignCapacity", bDes); bDes->release(); }
                if (bNom)   { bd->setObject("NominalChargeCapacity", bNom); bNom->release(); }
                if (bFcc)   { bd->setObject("FullChargeCapacity", bFcc); bFcc->release(); }
                if (bSoc)   { bd->setObject("StateOfCharge", bSoc); bSoc->release(); }
                if (bPf)    { bd->setObject("PermanentFailureStatus", bPf); bPf->release(); }
                if (bFlags) { bd->setObject("Flags", bFlags); bFlags->release(); }
                setPSProperty(symBatteryData_, bd);
                bd->release();
            }
        }

        if (symAdapterDetails_) {
            OSDictionary *ad = OSDictionary::withCapacity(5u);
            if (ad) {
                if (snap.external_connected) {
                    OSNumber *w = OSNumber::withNumber(snap.adapter_watts, 32u);
                    OSNumber *v = OSNumber::withNumber(snap.adapter_mv, 32u);
                    OSNumber *a = OSNumber::withNumber(snap.adapter_ma, 32u);
                    OSNumber *fc = OSNumber::withNumber(0xE000400AuLL, 32u);
                    OSString *desc = OSString::withCString("usb charger");
                    if (w) { ad->setObject(kIOPMPSAdapterDetailsWattsKey, w); w->release(); }
                    if (v) { ad->setObject(kIOPMPSAdapterDetailsVoltage, v); v->release(); }
                    if (a) { ad->setObject(kIOPMPSAdapterDetailsAmperageKey, a); a->release(); }
                    if (fc) { ad->setObject(kIOPMPSAdapterDetailsFamilyKey, fc); fc->release(); }
                    if (desc) { ad->setObject(kIOPMPSAdapterDetailsDescriptionKey, desc); desc->release(); }
                }
                setPSProperty(symAdapterDetails_, ad);
                ad->release();
            }
        }

        /* Publish PD & MiPPS properties ONLY on value change to avoid periodic dasd sandbox logs */
        const uint32_t pdHash = (gPdSink.pdCtx.contract_active ? 2u : (gPdSink.pdCtx.tx_count ? 1u : 0u)) ^
                                (gPdSink.reqMv << 4) ^ (gPdSink.reqMa << 16) ^
                                (gPdSink.ppsCount << 28) ^ gPdSink.diagState ^
                                (static_cast<uint32_t>(gPdSink.mipps.state) << 20) ^
                                (gPdSink.mipps.adapter_verified ? 0x1000000u : 0u) ^
                                (static_cast<uint32_t>(gPdSink.pdCtx.num_pdos) << 12) ^
                                (static_cast<uint32_t>(gPdSink.pdCtx.tx_count) << 7) ^
                                (static_cast<uint32_t>(gPdSink.pdCtx.rx_count) << 11) ^
                                (static_cast<uint32_t>(gPdSink.pdCtx.tx_fail_count) << 15) ^
                                gPdSink.pdCtx.src_cap_count;
        if (pdHash != lastPubPdHash_) {
            lastPubPdHash_ = pdHash;
            setProperty("PdContractSent", gPdSink.pdCtx.contract_active ? 2u : (gPdSink.pdCtx.tx_count ? 1u : 0u), 32u);
            setProperty("PdReqMv", gPdSink.reqMv, 32u);
            setProperty("PdReqMa", gPdSink.reqMa, 32u);
            setProperty("PdNumPdos", gPdSink.pdCtx.num_pdos, 32u);
            setProperty("PdPpsCount", gPdSink.ppsCount, 32u);
            setProperty("PdMaxPpsMv", gPdSink.maxPpsMv, 32u);
            setProperty("PdMaxPpsMa", gPdSink.maxPpsMa, 32u);
            setProperty("PdDiag", gPdSink.diagState, 32u);
            setProperty("PdTxRxDiag", gPdSink.txRxDiag);
            setProperty("MiPpsState", static_cast<uint32_t>(gPdSink.mipps.state), 32u);
            setProperty("MiPpsVerified", gPdSink.mipps.adapter_verified ? 1u : 0u, 32u);
            setProperty("MiPpsAdapterId", gPdSink.mipps.adapter_id, 32u);
            setProperty("PdPdoSummary", gPdSink.pdoSummary);
        }
        const uint64_t scHash = gScRegDiag ^ (gScAdcDiag * 1315423911ULL);
        if (scHash != lastPubScDiag_) {
            lastPubScDiag_ = scHash;
            setProperty("ScRegDiag", gScRegDiag, 64u);
            setProperty("ScAdcDiag", gScAdcDiag, 64u);
        }
        const uint32_t cpHash = (static_cast<uint32_t>(gCp.state) << 28) ^
                                (static_cast<uint32_t>(gCp.activeRatio) << 24) ^
                                (static_cast<uint32_t>(gCp.convStat) << 16) ^
                                (static_cast<uint32_t>(gCp.ctrl1) << 8) ^
                                (gCp.vbusMv / 200u) ^ ((gCp.ibusMa / 200u) << 6) ^
                                (gCp.vbuspIsolated ? 0x08000000u : 0u) ^ gCp.faultMask;
        if (cpHash != lastPubCpHash_) {
            lastPubCpHash_ = cpHash;
            setProperty("CpDiag", gCp.diagStr);
        }
        const uint32_t wlsHash = (gWls.online ? 0x80000000u : 0u) ^
                                 (gWls.chipPresent ? 0x20000000u : 0u) ^
                                 (gWls.pwrDet ? 0x10000000u : 0u) ^
                                 (static_cast<uint32_t>(gWls.workMode) << 20) ^
                                 (static_cast<uint32_t>(gWls.pwrMode) << 12) ^
                                 ((gWls.voutMv / 100u) << 6) ^
                                 (gWls.ioutMa / 100u) ^
                                 (gWls.busReady ? 0x40000000u : 0u);
        if (wlsHash != lastPubWlsHash_) {
            lastPubWlsHash_ = wlsHash;
            setProperty("WlsChipPresent", gWls.chipPresent ? 1u : 0u, 32u);
            setProperty("WlsPwrDet", gWls.pwrDet ? 1u : 0u, 32u);
            setProperty("WlsOnline", gWls.online ? 1u : 0u, 32u);
            setProperty("WlsVoutMv", gWls.voutMv, 32u);
            setProperty("WlsIoutMa", gWls.ioutMa, 32u);
            setProperty("WlsVrectMv", gWls.vrectMv, 32u);
            setProperty("WlsTempRaw", gWls.tempRaw, 32u);
            setProperty("WlsDiag", gWls.diagStr);
        }

        const uint64_t nowMs = battNowMs();
        const uint32_t tempBucket = static_cast<uint32_t>((snap.temp_centi_c + 50) / 100);
        const bool stateChanged = (sampleCount_ == 0u) ||
                                  (snap.soc_pct != lastSoc_) ||
                                  (snap.is_charging != lastCharging_) ||
                                  (snap.external_connected != lastExtConn_) ||
                                  (snap.adapter_watts != lastAdapterWatts_) ||
                                  (tempBucket != lastTempBucket_);
        const uint64_t minNotifyMs = snap.external_connected ? 5000ULL : 25000ULL;
        if (forceNotify || stateChanged || (nowMs - lastStatusNotifyMs_) >= minNotifyMs) {
            lastSoc_ = snap.soc_pct;
            lastCharging_ = snap.is_charging;
            lastExtConn_ = snap.external_connected;
            lastAdapterWatts_ = snap.adapter_watts;
            lastTempBucket_ = tempBucket;
            lastStatusNotifyMs_ = nowMs;
            updateStatus();
        }

        xring_batt_fg_mask  = snap.fg_mask;
        xring_batt_soc      = snap.soc_pct;
        xring_batt_mv       = snap.voltage_mv;
        xring_batt_ma       = snap.current_ma;
        xring_batt_charging = snap.is_charging ? 1u : 0u;
        xring_batt_ext      = snap.external_connected ? 1u : 0u;
        xring_batt_temp_c10 = snap.temp_centi_c / 10;
    }

    void pollOnce()
    {
        xring_fg_sample_t fgM = {}, fgS = {};
        xring_sc6601a_sample_t chg = {};
        bool fgMOk = false;
        if (gI2c20Lock) IOLockLock(gI2c20Lock);
        fgMOk = sampleBq27z561(&busFgMaster_, &fgM, sampleCount_ == 0u);
        if (gI2c20Lock) IOLockUnlock(gI2c20Lock);
        (void)sampleSc6601aLocked(&busChg_, &chg);

        xring_battery_snapshot_t snap;
        xring_battery_combine(&fgM, &fgS, &chg, false, &snap);

        /* Xiaomi Pad 7 Ultra (jinghu / O80) uses a 2-series (2S) 7.5V-8.9V standalone bq27z561
         * fuel gauge on I2C20 @ 0x55 (verified live: 7586 mV, exact Coulomb-counter RSOC!).
         * XringBatteryCore.h's 1S plausibility check caps voltage at 5200 mV and rejects it,
         * so populate snap directly from fgM whenever fgMOk is true (2500..9200 mV)! */
        bool liveTcpcVbus = false;
        if (fgMOk) {
            snap.fg_mask = 1u;
            snap.battery_installed = true;
            snap.soc_pct = (fgM.rsoc_pct <= 100u) ? fgM.rsoc_pct : 100u;
            snap.voltage_mv = fgM.voltage_mv;
            snap.current_ma = static_cast<int32_t>(fgM.current_ma);
            snap.temp_centi_c = xring_bq_raw_temp_to_centi_c(fgM.raw_temp_0p1k);
            snap.cycle_count = fgM.cycle_count;
            /* 2S pack capacity is ~6000 mAh @ 7.7V (~46.2 Wh, equivalent to 12000 mAh @ 3.85V) */
            snap.raw_rm_mah = fgM.rm_mah;
            snap.raw_fcc_mah = fgM.fcc_mah ? fgM.fcc_mah : 6000u;
            snap.design_cap_mah = (fgM.dc_mah >= 1000u) ? fgM.dc_mah : 6000u;

            /* Real-time external VBUS truth from SC660X TCPC POWER_STATUS (never fooled by stale
             * SC6601A ADC or our own 5V OTG boost!). */
            const bool otgOn = (&jinghu_usb_otg_boost_active != nullptr) && jinghu_usb_otg_boost_active();
            uint8_t tcpcPstat = 0u;
            bool tcpcOk = false;
            if (!otgOn && busChg_.isReady()) {
                jinghu_i2c6_lock();
                tcpcOk = busChg_.readReg8(kTcpcAddr7, kTcpcRegPwrStat, &tcpcPstat);
                jinghu_i2c6_unlock();
            }
            const bool tcpcVbus = !otgOn && tcpcOk && ((tcpcPstat & 0x04u) != 0u) && ((tcpcPstat & 0x10u) == 0u);
            liveTcpcVbus = tcpcVbus;
            const uint8_t chgState = chg.valid ? static_cast<uint8_t>((chg.chg_stat1 >> 5) & 0x07u) : 0u;
            const bool scTerm = (chgState == XRING_SC_CHG_STATE_TERM);
            const bool fgFc = ((fgM.flags & XRING_BQ_FLAG_FC) != 0u);
            const bool fgDsg = ((fgM.flags & XRING_BQ_FLAG_DSG) != 0u);

            snap.fully_charged = fgFc || (snap.soc_pct >= 100u && scTerm);
            if (otgOn) {
                snap.external_connected = false;
                snap.is_charging = false;
            } else if (tcpcVbus) {
                snap.external_connected = true;
                snap.is_charging = !snap.fully_charged &&
                                   (snap.current_ma > -50 || (chgState >= 1u && chgState <= 4u) || !fgDsg);
            } else {
                /* No TCPC external VBUS: only report external if physically gaining net charge (>100mA) */
                snap.external_connected = (snap.current_ma > 100);
                snap.is_charging = snap.external_connected && !snap.fully_charged;
            }
            snap.external_charge_capable = snap.external_connected;
            snap.at_warn = (!snap.external_connected) && (snap.soc_pct <= 20u);
            snap.at_critical = (!snap.external_connected) && (snap.soc_pct <= 5u);

            if (snap.current_ma < -10 && fgM.tte_min < 0xFFFFu) {
                snap.time_remaining_min = static_cast<int32_t>(fgM.tte_min);
            } else if (snap.current_ma > 10 && fgM.ttf_min < 0xFFFFu) {
                snap.time_remaining_min = static_cast<int32_t>(fgM.ttf_min);
            } else {
                snap.time_remaining_min = -1;
            }
            if (snap.external_connected && chg.valid) {
                const uint32_t vbus = xring_sc6601a_adc_to_mv(chg.vbus_adc_be, 3750u);
                const uint32_t ibus = xring_sc6601a_adc_to_mv(chg.ibus_adc_be, 2500u);
                snap.adapter_mv = (vbus >= 3800u) ? vbus : (gPdSink.pdCtx.contract_active ? gPdSink.reqMv : 5000u);
                snap.adapter_ma = (ibus >= 100u) ? ibus : (gPdSink.pdCtx.contract_active ? gPdSink.reqMa : 2000u);
                uint32_t mw = (snap.adapter_mv * snap.adapter_ma) / 1000u;
                snap.adapter_watts = (mw >= 1000u) ? (mw / 1000u) : 5u;
            } else {
                snap.adapter_mv = 0u;
                snap.adapter_ma = 0u;
                snap.adapter_watts = 0u;
            }
        } else if (snap.fg_mask == 0u && snap.charger_ic_present) {
            /* Fallback smoothing only if I2C20 bq27z561 temporarily fails */
            int32_t estOcv = static_cast<int32_t>(snap.voltage_mv);
            if (snap.is_charging && snap.current_ma > 0) {
                int32_t irMv = (snap.current_ma * 55) / 1000;
                if (irMv > 180) irMv = 180;
                estOcv -= irMv;
            }
            if (!gSocFilter.inited) {
                gSocFilter.inited = true;
                gSocFilter.emaOcvMv = estOcv;
                gSocFilter.displayedSoc = xring_ocv_mv_to_soc_est(static_cast<uint32_t>(estOcv > 3000 ? estOcv : 3000));
                gSocFilter.lastStepOcvMv = estOcv;
            } else {
                gSocFilter.emaOcvMv = (gSocFilter.emaOcvMv * 7 + estOcv + 4) / 8;
                uint32_t targetSoc = xring_ocv_mv_to_soc_est(static_cast<uint32_t>(gSocFilter.emaOcvMv > 3000 ? gSocFilter.emaOcvMv : 3000));
                if (targetSoc > gSocFilter.displayedSoc) {
                    if (snap.is_charging || (gSocFilter.emaOcvMv >= gSocFilter.lastStepOcvMv + 25)) {
                        gSocFilter.displayedSoc++;
                        gSocFilter.lastStepOcvMv = gSocFilter.emaOcvMv;
                    }
                } else if (targetSoc < gSocFilter.displayedSoc) {
                    if (!snap.is_charging || (gSocFilter.emaOcvMv + 35 <= gSocFilter.lastStepOcvMv)) {
                        gSocFilter.displayedSoc--;
                        gSocFilter.lastStepOcvMv = gSocFilter.emaOcvMv;
                    }
                }
            }
            snap.soc_pct = gSocFilter.displayedSoc;
            snap.design_cap_mah = 6100u;
            snap.raw_fcc_mah = 6100u;
            snap.raw_rm_mah = (6100u * snap.soc_pct) / 100u;
        }

        /* Publish IMMEDIATELY if ExternalConnected flipped (sub-second UI refresh before PD loop!) */
        if (sampleCount_ > 0u && snap.external_connected != lastExtConn_) {
            publishSnapshot(snap, true);
        }

        /* Always re-arm SC8585 USB_OVP=14.0V (0x03) + OVPGATE=1 (0x28) BEFORE PD negotiates >5V on EVERY
         * hot-replug! If SC8585 cannot be armed, hold PD at safe 5V so OVPGATE never trips! */
        bool cpOvp14Ready = false;
        if (liveTcpcVbus && !gPdSink.initialized) {
            cpOvp14Ready = ensureSc8585PassThroughBeforePd(&busFgMaster_);
            setProperty("Sc8585Probe", gSc8577Probe, 32u);
        } else if (liveTcpcVbus && gCp.present) {
            cpOvp14Ready = true;
        }

        const bool pdChanged = pollSc660xUsbPdSink(&busChg_, chg, cpOvp14Ready);
        if (pdChanged) {
            IOSleep(80);
            (void)sampleSc6601aLocked(&busChg_, &chg);
            const uint32_t newVbus = xring_sc6601a_adc_to_mv(chg.vbus_adc_be, 3750u);
            const uint32_t newIbus = xring_sc6601a_adc_to_mv(chg.ibus_adc_be, 2500u);
            if (newVbus >= 3800u) {
                snap.adapter_mv = newVbus;
                snap.adapter_ma = (newIbus >= 100u) ? newIbus : gPdSink.reqMa;
                uint32_t mw = (snap.adapter_mv * snap.adapter_ma) / 1000u;
                snap.adapter_watts = (mw >= 1000u) ? (mw / 1000u) : 5u;
            }
        }
        tickSc8585DirectCharge(&busChg_, &busFgMaster_, liveTcpcVbus, fgMOk,
                               snap.voltage_mv, snap.soc_pct, snap.temp_centi_c);
        pollNu1652WirelessTelemetry(battNowMs());
        if (gCp.state == kCpActive && gCp.vbusMv >= 7000u) {
            snap.external_connected = true;
            snap.external_charge_capable = true;
            snap.is_charging = !snap.fully_charged;
            snap.adapter_mv = gCp.vbusMv;
            snap.adapter_ma = (gCp.ibusMa >= 200u) ? gCp.ibusMa : gCp.reqMa;
            uint32_t mw = (snap.adapter_mv * snap.adapter_ma) / 1000u;
            snap.adapter_watts = (mw >= 1000u) ? (mw / 1000u) : 15u;
        } else if (gWls.online && !liveTcpcVbus && gWls.voutMv >= 4000u) {
            snap.external_connected = true;
            snap.external_charge_capable = true;
            snap.is_charging = !snap.fully_charged;
            snap.adapter_mv = gWls.voutMv;
            snap.adapter_ma = (gWls.ioutMa >= 100u) ? gWls.ioutMa : 1000u;
            uint32_t mw = (snap.adapter_mv * snap.adapter_ma) / 1000u;
            snap.adapter_watts = (mw >= 1000u) ? (mw / 1000u) : 5u;
        }
        applySafeBuckChargingLocked(&busChg_, chg, liveTcpcVbus, snap.voltage_mv,
                                    snap.temp_centi_c, (sampleCount_ < 2u) || pdChanged);
        publishSnapshot(snap);

        sampleCount_++;
        if (sampleCount_ <= 3u) {
            printf("[JINGHU_BATT] sample #%u fg=0x%x(diag=0x%08x) sc=%u soc=%u%% mv=%u ma=%d temp=%d.%dC ext=%u chg=%u full=%u rm=%u fcc=%u\n",
                   sampleCount_, snap.fg_mask, gFgProbeDiag, snap.charger_ic_present ? 1u : 0u,
                   snap.soc_pct, snap.voltage_mv, snap.current_ma,
                   snap.temp_centi_c / 100, (snap.temp_centi_c >= 0 ? (snap.temp_centi_c % 100) / 10 : ((-snap.temp_centi_c) % 100) / 10),
                   snap.external_connected ? 1u : 0u,
                   snap.is_charging ? 1u : 0u,
                   snap.fully_charged ? 1u : 0u,
                   snap.raw_rm_mah, snap.raw_fcc_mah);
        }
    }

    static void onTimer(OSObject *owner, IOTimerEventSource *src)
    {
        auto *self = OSDynamicCast(JinghuBattery, owner);
        if (!self || __atomic_load_n(&self->stopping_, __ATOMIC_ACQUIRE)) return;
        self->pollOnce();
        if (!__atomic_load_n(&self->stopping_, __ATOMIC_ACQUIRE)) {
            /* Keep crisp 1s polling while charging/external connected; relax to 4s on steady battery to save I2C/CPU wakeups */
            const uint32_t nextMs = (self->lastExtConn_ || self->lastCharging_) ? kPollIntervalMs : 4000u;
            src->setTimeoutMS(nextMs);
        }
    }

public:
    bool init(void) override
    {
        if (!IOPMPowerSource::init()) return false;
        symFullyCharged_    = OSSymbol::withCStringNoCopy(kIOPMFullyChargedKey);
        symRawExternal_     = OSSymbol::withCStringNoCopy("AppleRawExternalConnected");
        symTemperature_     = OSSymbol::withCStringNoCopy(kIOPMPSBatteryTemperatureKey);
        symInstantAmperage_ = OSSymbol::withCStringNoCopy("InstantAmperage");
        symRawCurrCap_      = OSSymbol::withCStringNoCopy("AppleRawCurrentCapacity");
        symRawMaxCap_       = OSSymbol::withCStringNoCopy("AppleRawMaxCapacity");
        symNominalCap_      = OSSymbol::withCStringNoCopy("NominalChargeCapacity");
        symDesignCap_       = OSSymbol::withCStringNoCopy(kIOPMPSDesignCapacityKey);
        symAdapterDetails_  = OSSymbol::withCStringNoCopy(kIOPMPSAdapterDetailsKey);
        symBatteryHealth_   = OSSymbol::withCStringNoCopy(kIOPMPSBatteryHealthKey);
        symChargerData_     = OSSymbol::withCStringNoCopy("ChargerData");
        symBatteryData_     = OSSymbol::withCStringNoCopy("BatteryData");
        return true;
    }

    bool start(IOService *provider) override
    {
        if (!IOPMPowerSource::start(provider)) return false;

        /* dijun uses I2C6 (SC6601A) + I2C20 (bq27z561@0x55 + SC8585@0x6E): NEVER touch I2C9! */
        enablePeriCrgI2cBit(kPeriCrgI2c20Bit);
        jinghu_i2c6_lock();
        bool ok6  = busChg_.initFromAdt("/arm-io/i2c6", kPeriCrgI2c6Bit, "i2c6");
        if (ok6) {
            /* Enable SC6601A continuous ADC (REG 0x0F bit7=ADC_EN, 0x10=0x00 all channels enabled) */
            (void)busChg_.writeReg8(XRING_SC6601A_ADDR7, kScRegHkAdcCtrl, 0x80u);
            (void)busChg_.writeReg8(XRING_SC6601A_ADDR7, static_cast<uint8_t>(kScRegHkAdcCtrl + 1u), 0x00u);
        }
        jinghu_i2c6_unlock();
        if (ok6) IOSleep(40);
        if (!gI2c20Lock) gI2c20Lock = IOLockAlloc();
        bool ok20 = busFgMaster_.initFromAdt("/arm-io/i2c20", kPeriCrgI2c20Bit, "i2c20");
        printf("[DIJUN_BATT] buses init i2c6(sc)=%u i2c20(fg+sc8585)=%u (I2C9 untouched)\n",
               ok6 ? 1u : 0u, ok20 ? 1u : 0u);
        if (ok20 && gI2c20Lock) {
            gBusCpGlobal = &busFgMaster_;
            IOLockLock(gI2c20Lock);
            probeSc8585OnI2c20Locked(&busFgMaster_);
            const bool otgOn = (&jinghu_usb_otg_boost_active != nullptr) && jinghu_usb_otg_boost_active();
            if (gCp.present && !otgOn) {
                if (&jinghu_usb_set_vbusp_gpio != nullptr) jinghu_usb_set_vbusp_gpio(false);
                sc8585SetBuckPassThroughLocked(&busFgMaster_);
            }
            IOLockUnlock(gI2c20Lock);
        }

        const OSSymbol *mfg = OSSymbol::withCString("Xiaomi");
        const OSSymbol *mod = OSSymbol::withCString("O2S_6100mAh");
        const OSSymbol *ser = OSSymbol::withCString("DIJUN-BAT-0001");
        if (mfg) { setManufacturer(const_cast<OSSymbol *>(mfg)); mfg->release(); }
        if (mod) { setModel(const_cast<OSSymbol *>(mod)); mod->release(); }
        if (ser) { setSerial(const_cast<OSSymbol *>(ser)); ser->release(); }

        pollOnce();
        setProperty("Sc8585Probe", gSc8577Probe, 32u);
        setProperty("FgProbeDiag", gFgProbeDiag, 32u);
        setProperty("Sc8585Dump0", gSc8577Dump[0]);
        setProperty("Sc8585Dump1", gSc8577Dump[1]);
        setProperty("Sc8585Dump2", gSc8577Dump[2]);
        setProperty("Sc8585Dump3", gSc8577Dump[3]);

        workLoop_ = IOWorkLoop::workLoop();
        if (workLoop_) {
            pollTimer_ = IOTimerEventSource::timerEventSource(this, &JinghuBattery::onTimer);
            if (pollTimer_ && workLoop_->addEventSource(pollTimer_) == kIOReturnSuccess) {
                pollTimer_->setTimeoutMS(kPollIntervalMs);
            } else {
                OSSafeReleaseNULL(pollTimer_);
            }
        }

        registerService();
        xring_batt_ready = 1u;
        printf("[JINGHU_BATT] PASS: JinghuBattery IOPMPowerSource registered (soc=%u%% mv=%u ma=%d fg=0x%x)\n",
               xring_batt_soc, xring_batt_mv, xring_batt_ma, xring_batt_fg_mask);
        return true;
    }

    void stop(IOService *provider) override
    {
        __atomic_store_n(&stopping_, true, __ATOMIC_RELEASE);
        if (pollTimer_) {
            pollTimer_->cancelTimeout();
            if (workLoop_) workLoop_->removeEventSource(pollTimer_);
            OSSafeReleaseNULL(pollTimer_);
        }
        teardownSc8585Cp(&busChg_, &busFgMaster_, "stop", 0u);
        gBusCpGlobal = nullptr;
        IOPMPowerSource::stop(provider);
    }

    void kickImmediatePoll()
    {
        if (pollTimer_ && !__atomic_load_n(&stopping_, __ATOMIC_ACQUIRE)) {
            pollTimer_->setTimeoutMS(50u);
        }
    }

    void free(void) override
    {
        OSSafeReleaseNULL(workLoop_);
        OSSafeReleaseNULL(symFullyCharged_);
        OSSafeReleaseNULL(symRawExternal_);
        OSSafeReleaseNULL(symTemperature_);
        OSSafeReleaseNULL(symInstantAmperage_);
        OSSafeReleaseNULL(symRawCurrCap_);
        OSSafeReleaseNULL(symRawMaxCap_);
        OSSafeReleaseNULL(symNominalCap_);
        OSSafeReleaseNULL(symDesignCap_);
        OSSafeReleaseNULL(symAdapterDetails_);
        OSSafeReleaseNULL(symBatteryHealth_);
        OSSafeReleaseNULL(symChargerData_);
        OSSafeReleaseNULL(symBatteryData_);
        IOPMPowerSource::free();
    }
};

OSDefineMetaClassAndStructors(JinghuBattery, IOPMPowerSource)

static JinghuBattery *gJinghuBattery = nullptr;
static bool gBattThreadStarted = false;

extern "C" void jinghu_battery_kick_poll(void)
{
    JinghuBattery *b = __atomic_load_n(&gJinghuBattery, __ATOMIC_ACQUIRE);
    if (b) b->kickImmediatePoll();
}

extern "C" void jinghu_cp_set_otg_mode(bool otgOn)
{
    /* dijun SC8585@0x6E OTG OVPGATE interlock (I2C20, serialized via gI2c20Lock):
     *   otgOn=true  -> CHG_EN=0, ACDRV_MANUAL=1, OVPGATE_EN=0 (0x20)
     *   otgOn=false -> CHG_EN=0, ACDRV_MANUAL=1, OVPGATE_EN=1 (0x28) */
    XringI2cBus *bus20 = __atomic_load_n(&gBusCpGlobal, __ATOMIC_ACQUIRE);
    if (!bus20 || !bus20->isReady() || !gCp.present || !gI2c20Lock) return;
    IOLockLock(gI2c20Lock);
    const uint8_t ctrl1 = otgOn
        ? static_cast<uint8_t>(XRING_SC8585_CTRL1_ACDRV_MANUAL)
        : static_cast<uint8_t>(XRING_SC8585_CTRL1_ACDRV_MANUAL | XRING_SC8585_CTRL1_OVPGATE_EN);
    (void)bus20->writeReg8(kSc8585Addr7, XRING_SC8585_REG_CTRL1, ctrl1);
    IOLockUnlock(gI2c20Lock);
}

static void batteryStartThread(void *, wait_result_t)
{
    /* Wait 4s so JinghuUsbXhci finishes initial I2C6 TCPC probing cleanly */
    IOSleep(4000);
    IOService *prov = IOService::getPlatform();
    if (!prov || gJinghuBattery != nullptr) {
        thread_terminate(current_thread());
        return;
    }
    auto *dev = new JinghuBattery;
    if (!dev || !dev->init() || !dev->attach(prov) || !dev->start(prov)) {
        printf("[JINGHU_BATT] FAIL: JinghuBattery start failed\n");
        if (dev) { dev->detach(prov); dev->release(); }
        thread_terminate(current_thread());
        return;
    }
    gJinghuBattery = dev;
    thread_terminate(current_thread());
}

extern "C" void jinghu_battery_probe(void)
{
    uint32_t en = 1u;
    if (PE_parse_boot_argn("xring-batt", &en, sizeof(en)) && en == 0u) return;
    if (gBattThreadStarted) return;
    gBattThreadStarted = true;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        printf("[JINGHU_BATT] FAIL: OSMetaClass::preModLoad failed\n");
        return;
    }
    jinghu_battery_static_init();
    if (OSMetaClass::postModLoad(handle) != kOSReturnSuccess) {
        printf("[JINGHU_BATT] FAIL: OSMetaClass::postModLoad failed\n");
        return;
    }
    thread_t th = nullptr;
    if (kernel_thread_start(batteryStartThread, nullptr, &th) == KERN_SUCCESS && th != nullptr) {
        thread_deallocate(th);
    }
}

extern "C" void sheng_battery_probe(void)
{
    jinghu_battery_probe();
}
