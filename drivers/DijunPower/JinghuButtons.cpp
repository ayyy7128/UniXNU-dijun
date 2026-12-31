// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * JinghuButtons.cpp — Xiaomi Pad 7 Ultra (jinghu / O80 / XRING O1)
 * Physical Power & Volume +/- Button Driver over Non-Secure SPMI Channel 1.
 *
 * Verified verbatim against O1PmicKeyDxe.c on XRING O1 reference hardware:
 *   - SPMI Ch1 @ 0xE0001000, PMIC SID 0x0F, reg TOP_REG_PCTRL_STATUS3 (0x0E04 < 0x2000 NS fence)
 *   - Active-LOW bits:
 *       Bit 3 (0x08): Volume Down -> NativeHidInput Report 2 bit 3 (1u << 3)
 *       Bit 4 (0x10): Volume Up   -> NativeHidInput Report 2 bit 2 (1u << 2)
 *       Bit 5 (0x20): Power Key   -> NativeHidInput Report 2 bit 1 (1u << 1)
 */

#include <IOKit/IOLib.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <stdint.h>

extern "C" {
int printf(const char *fmt, ...);
vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
int jinghu_spmi_ch1_read8(uint16_t reg, uint8_t *outVal);
int jinghu_spmi_ch1_write8(uint16_t reg, uint8_t val);
int jinghu_spmi_ch1_read_n(uint16_t reg, uint8_t *outBuf, uint32_t bc);
int jinghu_spmi_ch1_write_n(uint16_t reg, const uint8_t *inBuf, uint32_t bc);
void armdt_platform_clock_register(int (*read)(uint64_t *seconds), void (*set)(uint64_t seconds)) __attribute__((weak_import));
void clock_initialize_calendar(void);
void jinghu_backlight_set_lid_blank(uint32_t blank) __attribute__((weak_import));
uint32_t jinghu_backlight_is_lid_blank(void) __attribute__((weak_import));
uint32_t jinghu_backlight_is_display_blank(void) __attribute__((weak_import));
void jinghu_dock_init(void) __attribute__((weak_import));
void jinghu_dock_on_hall_change(uint32_t aligned_attached, uint32_t ppe_err, uint32_t raw_mask) __attribute__((weak_import));
void jinghu_dvfs_touch_kick(void) __attribute__((weak_import));

volatile uint32_t jinghu_btn_stage  = 0u;
volatile uint32_t jinghu_btn_raw    = 0xFFu;
volatile uint32_t jinghu_btn_mask   = 0u;
volatile uint32_t jinghu_btn_events = 0u;
volatile uint64_t jinghu_rtc_epoch  = 0ULL;
volatile uint32_t jinghu_rtc_reads  = 0u;
volatile uint32_t jinghu_rtc_writes = 0u;

/* P3 #1 Hall Flip Cover telemetry (GPIO0: lid=GPIO_010, table=GPIO_004, active-low) */
volatile uint32_t jinghu_hall_stage      = 0u;
volatile uint32_t jinghu_hall_lid_raw    = 1u;
volatile uint32_t jinghu_hall_table_raw  = 1u;
volatile uint32_t jinghu_hall_lid_closed = 0u;
volatile uint32_t jinghu_hall_events     = 0u;

/* P3 #2 Pen Dock 6-Hall + SC9625@0x60 RO telemetry */
volatile uint32_t jinghu_dock_mask       = 0x7Fu;
volatile uint32_t jinghu_dock_present    = 0u;
volatile uint32_t jinghu_sc9625_ok       = 0u;
volatile uint32_t jinghu_sc9625_id       = 0xFFu;

/* P3 #3 Camera Stage-1 RO telemetry (WL28661D@0x28 on I2C5 + SPMI MLDO6/HLDO2) */
volatile uint32_t jinghu_cam_wldo_ok     = 0u;
volatile uint32_t jinghu_cam_wldo_id     = 0xFFu;
volatile uint32_t jinghu_cam_wldo_en     = 0u;
volatile uint32_t jinghu_cam_pmic_m6     = 0u;
volatile uint32_t jinghu_cam_pmic_h2     = 0u;

/* P3 #4 Side Fingerprint RO telemetry (GPIO_005 IRQ; SPI1 is MITEE TrustZone-owned) */
volatile uint32_t jinghu_fp_irq_raw      = 0u;
volatile uint32_t jinghu_fp_spi1_tee     = 1u;
}

namespace {

constexpr uint16_t kRegPctrlStatus3 = 0x0E04u;
constexpr uint8_t  kBitVolDown      = (1u << 3); /* 0x08 */
constexpr uint8_t  kBitVolUp        = (1u << 4); /* 0x10 */
constexpr uint8_t  kBitPower        = (1u << 5); /* 0x20 */
constexpr uint8_t  kBitsAll         = kBitVolDown | kBitVolUp | kBitPower;

/* NativeHidInput Report 2 consumer button mask + Report 1 Lock Screen / Wake pulses */
constexpr uint32_t kRepPower        = (1u << 1);
constexpr uint32_t kRepVolUp        = (1u << 2);
constexpr uint32_t kRepVolDown      = (1u << 3);
constexpr uint32_t kRepLockPulse    = (1u << 4); /* Bit 4: Report 1 Ctrl+Cmd+Q (bit 5 = pressed) */
constexpr uint32_t kRepLockDown     = (1u << 4) | (1u << 5);
constexpr uint32_t kRepWakePulse    = (1u << 6); /* Bit 6: Report 1 Left-Shift wake tap (bit 5 = pressed) */
constexpr uint32_t kRepWakeDown     = (1u << 6) | (1u << 5);
constexpr uint32_t kRepFpReturnUp   = (1u << 7); /* Bit 7: Report 1 Return (0x28) */
constexpr uint32_t kRepFpReturnDown = (1u << 7) | (1u << 5);
constexpr uint32_t kRepFpSpaceUp    = (1u << 7) | (1u << 8); /* Bit 7|8: Report 1 Space (0x2C) */
constexpr uint32_t kRepFpSpaceDown  = (1u << 7) | (1u << 8) | (1u << 5);
constexpr uint32_t kLongPressTicks  = 28u;       /* 28 x 25 ms = 700 ms -> long-press Power Menu */

/* XRING O1 DW APB GPIO0..2 single 4 KiB page (0xE000C000) verified against live_fdt.dts */
constexpr uint64_t kGpio012PagePa   = 0xE000C000ULL;
constexpr uint32_t kGpio0Off        = 0x000u; /* GPIO_000..031 */
constexpr uint32_t kGpio1Off        = 0x080u; /* GPIO_032..063 */
constexpr uint32_t kGpio2Off        = 0x100u; /* GPIO_064..080 */
constexpr uint32_t kGpioExtPortA    = 0x050u;
constexpr uint32_t kGpioVerIdCode   = 0x06Cu;
constexpr uint32_t kGpioVer215a     = 0x3231352Au;
constexpr uint32_t kGpioVer214a     = 0x3231342Au;

/* PERI_CRG (PRJ-060 < 0x800) & DW APB I2C4 (SC9625@0x60) / I2C5 (WL28661D@0x28) */
constexpr uint64_t kPeriCrgPa       = 0xEC001000ULL;
constexpr uint64_t kDwI2c4Pa        = 0xEC104000ULL;
constexpr uint64_t kDwI2c5Pa        = 0xEC105000ULL;
constexpr uint32_t kCrgClkgt1W1s    = 0x010u;
constexpr uint32_t kCrgClkgt2W1s    = 0x020u;
constexpr uint32_t kCrgRst1W1s      = 0x110u;
constexpr uint32_t kCrgRst2W1s      = 0x120u;
constexpr uint32_t kDwI2cCon        = 0x00u;
constexpr uint32_t kDwI2cTar        = 0x04u;
constexpr uint32_t kDwI2cDataCmd    = 0x10u;
constexpr uint32_t kDwI2cFsHcnt     = 0x1Cu;
constexpr uint32_t kDwI2cFsLcnt     = 0x20u;
constexpr uint32_t kDwI2cIntrMask   = 0x30u;
constexpr uint32_t kDwI2cRawIntr    = 0x34u;
constexpr uint32_t kDwI2cClrIntr    = 0x40u;
constexpr uint32_t kDwI2cEnable     = 0x6Cu;
constexpr uint32_t kDwI2cStatus     = 0x70u;
constexpr uint32_t kDwI2cRxflr      = 0x78u;
constexpr uint32_t kDwI2cEnStatus   = 0x9Cu;
constexpr uint32_t kDwI2cCompType   = 0xFCu;

static inline uint32_t p3Rd32(volatile uint8_t *base, uint32_t off)
{
    uint32_t v = *reinterpret_cast<volatile uint32_t *>(base + off);
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}

static inline void p3Wr32(volatile uint8_t *base, uint32_t off, uint32_t v)
{
    __asm__ volatile("dsb st" ::: "memory");
    *reinterpret_cast<volatile uint32_t *>(base + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

/* Strictly READ-ONLY 1-byte register probe on DW APB I2C4/I2C5 (PRJ-060 < 0x800 CRG gate). */
static bool p3DwI2cReadReg8Ro(uint64_t i2cPa, uint32_t crgBit, uint8_t addr7, uint8_t reg, uint8_t *outVal)
{
    if (!outVal || crgBit >= 32u) return false;
    vm_offset_t crgVa = ml_io_map(static_cast<vm_offset_t>(kPeriCrgPa), 0x1000u);
    vm_offset_t i2cVa = ml_io_map(static_cast<vm_offset_t>(i2cPa), 0x1000u);
    if (!crgVa || !i2cVa) return false;
    volatile uint8_t *crg = reinterpret_cast<volatile uint8_t *>(crgVa);
    volatile uint8_t *i2c = reinterpret_cast<volatile uint8_t *>(i2cVa);

    const uint32_t bit = (1u << crgBit);
    p3Wr32(crg, kCrgClkgt1W1s, bit);
    p3Wr32(crg, kCrgClkgt2W1s, bit);
    p3Wr32(crg, kCrgRst1W1s, bit);
    p3Wr32(crg, kCrgRst2W1s, bit);
    IODelay(20);

    if (p3Rd32(i2c, kDwI2cCompType) != 0x44570140u) return false;

    p3Wr32(i2c, kDwI2cEnable, 0u);
    for (unsigned t = 0; t < 200u; ++t) {
        if ((p3Rd32(i2c, kDwI2cEnStatus) & 1u) == 0u) break;
        IODelay(10);
    }
    p3Wr32(i2c, kDwI2cIntrMask, 0u);
    p3Wr32(i2c, kDwI2cCon, 0x65u); /* MASTER | FAST | RESTART_EN | SLAVE_DISABLE */
    p3Wr32(i2c, kDwI2cFsHcnt, 0x58u);
    p3Wr32(i2c, kDwI2cFsLcnt, 0xA4u);
    p3Wr32(i2c, kDwI2cTar, static_cast<uint32_t>(addr7 & 0x7Fu));
    (void)p3Rd32(i2c, kDwI2cClrIntr);
    p3Wr32(i2c, kDwI2cEnable, 1u);
    for (unsigned t = 0; t < 200u; ++t) {
        if ((p3Rd32(i2c, kDwI2cEnStatus) & 1u) != 0u) break;
        IODelay(10);
    }

    p3Wr32(i2c, kDwI2cDataCmd, static_cast<uint32_t>(reg));
    p3Wr32(i2c, kDwI2cDataCmd, 0x100u | 0x200u | 0x400u); /* READ | STOP | RESTART */

    bool ok = false;
    for (unsigned t = 0; t < 500u; ++t) {
        uint32_t raw = p3Rd32(i2c, kDwI2cRawIntr);
        if (raw & (1u << 6)) { /* TX_ABRT */
            (void)p3Rd32(i2c, kDwI2cClrIntr);
            break;
        }
        if (p3Rd32(i2c, kDwI2cRxflr) > 0u) {
            *outVal = static_cast<uint8_t>(p3Rd32(i2c, kDwI2cDataCmd) & 0xFFu);
            ok = true;
            break;
        }
        IODelay(20);
    }
    for (unsigned t = 0; t < 200u; ++t) {
        if ((p3Rd32(i2c, kDwI2cStatus) & 0x21u) == 0u) break;
        IODelay(10);
    }
    return ok;
}

static void runP3ReadOnlyProbesOnce()
{
    /* 1. Pen Dock SC9625@0x60 is managed by JinghuSc9625Dock.cpp.
     * 2. Camera WL28661D@0x28 on I2C5 + MLDO6/HLDO2 is managed by JinghuCamera.cpp (with Pad 89/90 mux). */
    printf("[JINGHU_P3_PROBE] sc9625@i2c4(0x60)=ok%u/0x%02x fp_spi1=MITEE_TEE (cam/pogo dedicated workers)\n",
           jinghu_sc9625_ok, jinghu_sc9625_id);
}

static bool gStarted = false;
static void (*volatile gSinkFn)(void *, uint32_t) = nullptr;
static void *volatile gSinkCtx = nullptr;

static uint32_t rawToReportMask(uint8_t raw)
{
    uint8_t pressed = static_cast<uint8_t>((~raw) & kBitsAll);
    uint32_t mask = 0u;
    if (pressed & kBitPower)   mask |= kRepPower;
    if (pressed & kBitVolUp)   mask |= kRepVolUp;
    if (pressed & kBitVolDown) mask |= kRepVolDown;
    return mask;
}

static void buttonsWorker(void *, wait_result_t)
{
    IOSleep(2500);
    jinghu_btn_stage = 1u;

    uint8_t initRaw = 0x39u;
    int rc = -1;
    for (unsigned i = 0; i < 10u; ++i) {
        rc = jinghu_spmi_ch1_read8(kRegPctrlStatus3, &initRaw);
        if (rc == 0) break;
        IOSleep(100);
    }
    if (rc != 0) {
        jinghu_btn_stage = 0xE0u;
        printf("[JINGHU_BTN] WARN: SPMI PCTRL_STATUS3(0x0E04) read failed rc=%d\n", rc);
        thread_terminate(current_thread());
        return;
    }

    jinghu_btn_raw = initRaw;
    uint32_t ignoreUntilRelease = rawToReportMask(initRaw);
    uint32_t stableMask = 0u;
    uint32_t candMask = 0u;
    uint32_t candTicks = 0u;
    uint32_t powerHeldTicks = 0u;
    bool powerLongSent = false;
    uint32_t reportedMask = 0u;
    jinghu_btn_stage = 2u;
    printf("[JINGHU_BTN] SPMI Ch1 online PCTRL_STATUS3(0x0E04)=0x%02x ignore=0x%x (short=Lock, long>=700ms=PowerMenu)\n",
           static_cast<unsigned>(initRaw), ignoreUntilRelease);

    /* P3 #1/#2/#4: Map single 4 KiB GPIO0..2 page (0xE000C000) for Hall cover + Pen Dock 6-Hall + FP IRQ RO */
    /* dijun (Xiaomi 15S Pro) has NO tablet Hall flip cover or SC9625 pen dock:
     * disable Hall/Dock GPIO polling & jinghu P3 I2C4/I2C5 probes completely! */
    uint32_t hallEnabled = 0u;
    (void)PE_parse_boot_argn("jinghu-hall", &hallEnabled, sizeof(hallEnabled));
    volatile uint8_t *gpioPage = nullptr;
    if (hallEnabled) {
        vm_offset_t va = ml_io_map(static_cast<vm_offset_t>(kGpio012PagePa), 0x1000u);
        if (va) {
            volatile uint8_t *p = reinterpret_cast<volatile uint8_t *>(va);
            uint32_t ver0 = p3Rd32(p, kGpio0Off + kGpioVerIdCode);
            if (ver0 == kGpioVer215a || ver0 == kGpioVer214a) {
                gpioPage = p;
                jinghu_hall_stage = 2u;
            }
        }
    }
    bool hallInited = false;
    bool hallIgnoreInitialClose = false;
    bool hallLidClosed = false;
    bool hallCandClosed = false;
    uint32_t hallCandTicks = 0u;
    uint32_t hallWakeCooldownTicks = 0u;
    uint32_t hallStormTicks = 0u;
    uint32_t hallStormEdges = 0u;
    bool hallStormTripped = false;
    uint32_t dockCandPresent = 0u;
    uint32_t dockCandTicks = 0u;
    uint32_t dockStablePresent = 0u;
    bool p3Probed = true; /* Skip jinghu-only I2C4/I2C5 P3 probes on dijun */
    uint32_t loopTicks = 0u;

    for (;;) {
        ++loopTicks;
        if (!p3Probed && loopTicks >= 120u) { /* Run one-shot RO I2C4/I2C5 probes 3s after buttons start */
            p3Probed = true;
            runP3ReadOnlyProbesOnce();
        }

        if (gpioPage != nullptr) {
            const uint32_t ext0 = p3Rd32(gpioPage, kGpio0Off + kGpioExtPortA);
            const uint32_t ext1 = p3Rd32(gpioPage, kGpio1Off + kGpioExtPortA);
            const uint32_t ext2 = p3Rd32(gpioPage, kGpio2Off + kGpioExtPortA);

            /* P3 #4 Fingerprint IRQ (GPIO_005, read-only) */
            jinghu_fp_irq_raw = (ext0 >> 5) & 1u;

            /* P3 #2 Pen Dock 6-Hall + rx-int (g7, g8, g14, g55, g58, g59, g68) */
            const uint32_t dm =
                (((ext0 >> 7)  & 1u) << 0) | /* hall-ppe-s  (GPIO_007) */
                (((ext0 >> 8)  & 1u) << 1) | /* hall-int3-s (GPIO_008) */
                (((ext0 >> 14) & 1u) << 2) | /* rx-int      (GPIO_014) */
                (((ext1 >> 23) & 1u) << 3) | /* hall-ppe-n  (GPIO_055) */
                (((ext1 >> 26) & 1u) << 4) | /* hall-int3   (GPIO_058) */
                (((ext1 >> 27) & 1u) << 5) | /* hall-int4   (GPIO_059) */
                (((ext2 >> 4)  & 1u) << 6);  /* hall-int4-s (GPIO_068) */
            jinghu_dock_mask = dm;
            /* Stock sc9625_comp.ko Hall semantics:
             *   - Aligned attach: hall-int3 (bit4, GPIO_058) == 0 OR hall-int4 (bit5, GPIO_059) == 0
             *   - Misaligned PPE: ppe-s(0) / hall3-s(1) / ppe-n(3) / hall4-s(6) == 0
             *   - Guard against all-0 invalid GPIO read (dm != 0) */
            const uint32_t mainHall = dm & ((1u << 4) | (1u << 5));
            const uint32_t ppeHall  = dm & ((1u << 0) | (1u << 1) | (1u << 3) | (1u << 6));
            const uint32_t curAligned = (dm != 0u && mainHall != ((1u << 4) | (1u << 5))) ? 1u : 0u;
            const uint32_t curPpeErr  = (dm != 0u && ppeHall != ((1u << 0) | (1u << 1) | (1u << 3) | (1u << 6))) ? 1u : 0u;
            const uint32_t curDock    = curAligned;
            if (curDock == dockStablePresent) {
                dockCandPresent = curDock;
                dockCandTicks = 0u;
            } else if (curDock == dockCandPresent) {
                if (++dockCandTicks >= 8u) { /* 200 ms debounce */
                    dockStablePresent = curDock;
                    dockCandTicks = 0u;
                    jinghu_dock_present = curDock;
                    printf("[JINGHU_DOCK] pen magnetic dock %s (mask=0x%02x aligned=%u ppe=%u)\n",
                           curDock ? "ATTACHED" : "DETACHED", dm, curAligned, curPpeErr);
                    if (&jinghu_dock_on_hall_change != nullptr) {
                        jinghu_dock_on_hall_change(curAligned, curPpeErr, dm);
                    }
                }
            } else {
                dockCandPresent = curDock;
                dockCandTicks = 1u;
            }

            /* P3 #1 Hall Flip Cover: lid_hall = GPIO_010 (active-low), table_hall = GPIO_004 (active-low) */
            const uint32_t lidRaw = (ext0 >> 10) & 1u;
            const uint32_t tblRaw = (ext0 >> 4) & 1u;
            jinghu_hall_lid_raw = lidRaw;
            jinghu_hall_table_raw = tblRaw;
            const bool rawClosed = (lidRaw == 0u);
            const bool rawTableFolded = (tblRaw == 0u);

            if (!hallInited) {
                hallInited = true;
                hallIgnoreInitialClose = rawClosed;
                hallLidClosed = false;
                hallCandClosed = rawClosed;
                printf("[JINGHU_HALL] GPIO0 online lid=%u tbl=%u dock=0x%02x fp_irq=%u en=%u%s\n",
                       lidRaw, tblRaw, dm, jinghu_fp_irq_raw, hallEnabled,
                       hallIgnoreInitialClose ? " (boot-closed suppressed)" : "");
            } else {
                if (!rawClosed) hallIgnoreInitialClose = false;
                if (hallWakeCooldownTicks > 0u) --hallWakeCooldownTicks;
                if (++hallStormTicks >= 400u) { /* 10s storm window */
                    hallStormTicks = 0u;
                    hallStormEdges = 0u;
                }
                const bool effClosed = (!hallIgnoreInitialClose) && rawClosed && !rawTableFolded;
                if (effClosed && !hallLidClosed && hallWakeCooldownTicks > 0u) {
                    /* Hold off latching LID CLOSED until brief post-open cooldown expires */
                    hallCandClosed = false;
                    hallCandTicks = 0u;
                } else if (effClosed == hallLidClosed) {
                    hallCandClosed = effClosed;
                    hallCandTicks = 0u;
                } else if (effClosed == hallCandClosed) {
                    if (++hallCandTicks >= 6u) { /* 6 x 25ms = 150ms debounce */
                        hallCandTicks = 0u;
                        if (++hallStormEdges >= 10u) {
                            hallStormTripped = true;
                            printf("[JINGHU_HALL] WARN: storm guard tripped (>=10 edges/10s), sleep paused\n");
                        }
                        hallLidClosed = effClosed;
                        __atomic_store_n(&jinghu_hall_lid_closed, hallLidClosed ? 1u : 0u, __ATOMIC_RELEASE);
                        __atomic_fetch_add(&jinghu_hall_events, 1u, __ATOMIC_RELAXED);
                        if (hallEnabled && !hallStormTripped) {
                            auto cb = __atomic_load_n(&gSinkFn, __ATOMIC_ACQUIRE);
                            auto ctx = __atomic_load_n(&gSinkCtx, __ATOMIC_ACQUIRE);
                            if (hallLidClosed) {
                                if (cb) {
                                    cb(ctx, kRepLockDown);
                                    IOSleep(60);
                                    cb(ctx, kRepLockPulse);
                                }
                                IOSleep(180);
                                if (&jinghu_backlight_set_lid_blank != nullptr) {
                                    jinghu_backlight_set_lid_blank(1u);
                                }
                                printf("[JINGHU_HALL] LID CLOSED -> lock + OLED blank (lid=0 tbl=%u)\n", tblRaw);
                            } else {
                                hallWakeCooldownTicks = 24u; /* 600ms anti-bounce cooldown */
                                if (&jinghu_backlight_set_lid_blank != nullptr) {
                                    jinghu_backlight_set_lid_blank(0u);
                                }
                                if (cb) {
                                    cb(ctx, kRepWakeDown);
                                    IOSleep(40);
                                    cb(ctx, kRepWakePulse);
                                }
                                printf("[JINGHU_HALL] LID OPEN -> OLED restore + wake (lid=1 tbl=%u)\n", tblRaw);
                            }
                        }
                    }
                } else {
                    hallCandClosed = effClosed;
                    hallCandTicks = 1u;
                }
            }
        }

        uint8_t raw = 0x39u;
        if (jinghu_spmi_ch1_read8(kRegPctrlStatus3, &raw) == 0) {
            jinghu_btn_raw = raw;
            uint32_t cur = rawToReportMask(raw);

            /* Release any key that was already held at boot before allowing it to fire */
            ignoreUntilRelease &= cur;
            cur &= ~ignoreUntilRelease;

            if (cur == stableMask) {
                candMask = cur;
                candTicks = 0u;
            } else if (cur == candMask) {
                if (++candTicks >= 2u) { /* 2 x 25 ms = 50 ms debounce */
                    bool pwrWas = (stableMask & kRepPower) != 0u;
                    bool pwrNow = (cur & kRepPower) != 0u;
                    stableMask = cur;
                    candTicks = 0u;
                    if (!pwrWas && pwrNow) {
                        powerHeldTicks = 0u;
                        powerLongSent = false;
                        /* Safety escape hatch: physical Power key ALWAYS unblanks a lid-blanked OLED */
                        if (&jinghu_backlight_is_lid_blank != nullptr && jinghu_backlight_is_lid_blank() != 0u) {
                            if (&jinghu_backlight_set_lid_blank != nullptr) jinghu_backlight_set_lid_blank(0u);
                            __atomic_store_n(&jinghu_hall_lid_closed, 0u, __ATOMIC_RELEASE);
                            printf("[JINGHU_HALL] power key safety unblank\n");
                        }
                    } else if (pwrWas && !pwrNow) {
                        if (!powerLongSent) {
                            auto cb = __atomic_load_n(&gSinkFn, __ATOMIC_ACQUIRE);
                            auto ctx = __atomic_load_n(&gSinkCtx, __ATOMIC_ACQUIRE);
                            __atomic_fetch_add(&jinghu_btn_events, 1u, __ATOMIC_RELAXED);
                            const bool dispBlank = (&jinghu_backlight_is_display_blank != nullptr) &&
                                                   (jinghu_backlight_is_display_blank() != 0u);
                            if (dispBlank) {
                                /* Display is asleep: kick DVFS + short power tap wakes display smoothly */
                                if (&jinghu_dvfs_touch_kick != nullptr) jinghu_dvfs_touch_kick();
                                if (cb) {
                                    cb(ctx, kRepWakeDown);
                                    IOSleep(40);
                                    cb(ctx, kRepWakePulse);
                                }
                                printf("[JINGHU_BTN] short power tap (%ums) while blank -> Wake sink=%u\n",
                                       powerHeldTicks * 25u, cb ? 1u : 0u);
                            } else {
                                /* Short-press Power released (< 700 ms): kick DVFS to Tier 2 so Lock Screen blur is 120Hz smooth */
                                if (&jinghu_dvfs_touch_kick != nullptr) jinghu_dvfs_touch_kick();
                                if (cb) {
                                    cb(ctx, kRepLockDown);
                                    IOSleep(60);
                                    cb(ctx, kRepLockPulse);
                                }
                                printf("[JINGHU_BTN] short power tap (%ums) -> Lock Screen (Ctrl+Cmd+Q) sink=%u\n",
                                       powerHeldTicks * 25u, cb ? 1u : 0u);
                            }
                        }
                        powerHeldTicks = 0u;
                        powerLongSent = false;
                    }
                }
            } else {
                candMask = cur;
                candTicks = 1u;
            }

            if ((stableMask & kRepPower) != 0u) {
                if (powerHeldTicks < 10000u) powerHeldTicks++;
                if (powerHeldTicks >= kLongPressTicks) {
                    powerLongSent = true;
                }
            }

            /* Volume keys pass through immediately; Consumer Power (bit 1) asserts only on long press (>= 700 ms) */
            uint32_t outMask = stableMask & ~kRepPower;
            if ((stableMask & kRepPower) != 0u && powerLongSent) {
                outMask |= kRepPower;
            }
            if (outMask != reportedMask) {
                reportedMask = outMask;
                jinghu_btn_mask = reportedMask;
                __atomic_fetch_add(&jinghu_btn_events, 1u, __ATOMIC_RELAXED);
                auto cb = __atomic_load_n(&gSinkFn, __ATOMIC_ACQUIRE);
                auto ctx = __atomic_load_n(&gSinkCtx, __ATOMIC_ACQUIRE);
                if (cb) {
                    cb(ctx, reportedMask);
                }
                printf("[JINGHU_BTN] state mask=0x%x (pwr=%u vol+=%u vol-=%u) raw=0x%02x sink=%u\n",
                       reportedMask,
                       (reportedMask & kRepPower) ? 1u : 0u,
                       (reportedMask & kRepVolUp) ? 1u : 0u,
                       (reportedMask & kRepVolDown) ? 1u : 0u,
                       static_cast<unsigned>(raw),
                       cb ? 1u : 0u);
            }
        }
        IOSleep(25);
    }
}

} // namespace

extern "C" void native_buttons_set_sink(void (*cb)(void *, uint32_t), void *ctx)
{
    __atomic_store_n(&gSinkCtx, ctx, __ATOMIC_RELEASE);
    __atomic_store_n(&gSinkFn, cb, __ATOMIC_RELEASE);
}

/* Verified XRING O1 PMIC Hardware RTC over SPMI Ch1 (o1rtctherm_core.h, strict <0x2000 NS fence) */
constexpr uint16_t kPmicRtcTime0        = 0x0228u; /* 0x0228..0x022B: 32-bit LE UNIX epoch (RO) */
constexpr uint16_t kPmicSwReloadRtcEn   = 0x0230u; /* bit 0 = PMIC_RTC_RELOAD_EN (RW) */
constexpr uint16_t kPmicSwReloadRtcCfg0 = 0x0239u; /* 0x0239..0x023C: 32-bit LE target epoch (RW) */
constexpr uint16_t kPmicSwRtcCntEn      = 0x0244u; /* bit 0 = PMIC_RTC_CNT_EN (RW) */
constexpr uint32_t kPmicRtcMinEpoch     = 1700000000u; /* 2023-11-14 */
constexpr uint32_t kPmicRtcMaxEpoch     = 4100000000u; /* 2099-12-03 */

static inline uint32_t decodeLe32(const uint8_t b[4])
{
    return static_cast<uint32_t>(b[0]) |
           (static_cast<uint32_t>(b[1]) << 8) |
           (static_cast<uint32_t>(b[2]) << 16) |
           (static_cast<uint32_t>(b[3]) << 24);
}

static int jinghuPmicRtcRead(uint64_t *outSeconds)
{
    if (!outSeconds) return -1;
    uint8_t rawA[4] = {}, rawB[4] = {};
    for (unsigned attempt = 0u; attempt < 4u; ++attempt) {
        if (jinghu_spmi_ch1_read_n(kPmicRtcTime0, rawA, 4u) != 0) return -2;
        if (jinghu_spmi_ch1_read_n(kPmicRtcTime0, rawB, 4u) != 0) return -2;
        uint32_t eA = decodeLe32(rawA);
        uint32_t eB = decodeLe32(rawB);
        if (eA >= kPmicRtcMinEpoch && eA <= kPmicRtcMaxEpoch &&
            eB >= kPmicRtcMinEpoch && eB <= kPmicRtcMaxEpoch &&
            eB >= eA && (eB - eA) <= 1u) {
            *outSeconds = static_cast<uint64_t>(eB);
            __atomic_store_n(&jinghu_rtc_epoch, static_cast<uint64_t>(eB), __ATOMIC_RELEASE);
            __atomic_fetch_add(&jinghu_rtc_reads, 1u, __ATOMIC_RELAXED);
            return 0;
        }
        IODelay(100);
    }
    return -3;
}

static void jinghuPmicRtcSet(uint64_t seconds)
{
    if (seconds < kPmicRtcMinEpoch || seconds > kPmicRtcMaxEpoch) return;
    /* Strict RTC-only allowlist: 0x0244 (CNT_EN), 0x0239..0x023C (CFG), 0x0230 (RELOAD_EN) */
    uint8_t cntEn = 0u;
    if (jinghu_spmi_ch1_read8(kPmicSwRtcCntEn, &cntEn) == 0 && (cntEn & 1u) == 0u) {
        (void)jinghu_spmi_ch1_write8(kPmicSwRtcCntEn, static_cast<uint8_t>(cntEn | 1u));
    }
    const uint32_t tgt = static_cast<uint32_t>(seconds);
    const uint8_t le4[4] = {
        static_cast<uint8_t>(tgt & 0xFFu),
        static_cast<uint8_t>((tgt >> 8) & 0xFFu),
        static_cast<uint8_t>((tgt >> 16) & 0xFFu),
        static_cast<uint8_t>((tgt >> 24) & 0xFFu),
    };
    if (jinghu_spmi_ch1_write_n(kPmicSwReloadRtcCfg0, le4, 4u) != 0) return;
    if (jinghu_spmi_ch1_write8(kPmicSwReloadRtcEn, 1u) != 0) return;
    IODelay(40); /* >= 31 us RELOAD_RTC_TIME_US */
    uint64_t verify = 0ULL;
    if (jinghuPmicRtcRead(&verify) == 0) {
        __atomic_fetch_add(&jinghu_rtc_writes, 1u, __ATOMIC_RELAXED);
        printf("[JINGHU_RTC] PMIC RTC set target=%u verify=%llu (writes=%u)\n",
               tgt, static_cast<unsigned long long>(verify), jinghu_rtc_writes);
    }
}

static void initPmicRtcOnce()
{
    static bool sRtcInited = false;
    if (sRtcInited) return;
    sRtcInited = true;
    uint32_t rtcEn = 1u;
    if (PE_parse_boot_argn("jinghu-rtc", &rtcEn, sizeof(rtcEn)) && rtcEn == 0u) return;
    if (&armdt_platform_clock_register != nullptr) {
        armdt_platform_clock_register(jinghuPmicRtcRead, jinghuPmicRtcSet);
    }
    uint8_t cntEn = 0u;
    (void)jinghu_spmi_ch1_read8(kPmicSwRtcCntEn, &cntEn);
    uint64_t ep = 0ULL;
    if (jinghuPmicRtcRead(&ep) == 0) {
        clock_initialize_calendar();
        printf("[JINGHU_RTC] PASS: PMIC SPMI Ch1 RTC online epoch=%llu cnt_en=%u\n",
               static_cast<unsigned long long>(ep), static_cast<unsigned>(cntEn & 1u));
    } else {
        printf("[JINGHU_RTC] WARN: PMIC RTC initial read failed (cnt_en=0x%02x)\n",
               static_cast<unsigned>(cntEn));
    }
}

extern "C" int jinghu_buttons_trigger_fp_unlock(void)
{
    if (__atomic_load_n(&jinghu_hall_lid_closed, __ATOMIC_ACQUIRE) != 0u) {
        return -1;
    }
    auto cb = __atomic_load_n(&gSinkFn, __ATOMIC_ACQUIRE);
    auto ctx = __atomic_load_n(&gSinkCtx, __ATOMIC_ACQUIRE);
    if (!cb) return -2;

    const bool dispBlank = (&jinghu_backlight_is_display_blank != nullptr) &&
                           (jinghu_backlight_is_display_blank() != 0u);
    if (dispBlank) {
        if (&jinghu_dvfs_touch_kick != nullptr) jinghu_dvfs_touch_kick();
        cb(ctx, kRepWakeDown);
        IOSleep(40);
        cb(ctx, kRepWakePulse);
        IOSleep(450);
    } else {
        if (&jinghu_dvfs_touch_kick != nullptr) jinghu_dvfs_touch_kick();
    }

    cb(ctx, kRepFpSpaceDown);
    IOSleep(35);
    cb(ctx, kRepFpSpaceUp);
    IOSleep(80);
    cb(ctx, kRepFpReturnDown);
    IOSleep(35);
    cb(ctx, kRepFpReturnUp);
    return 0;
}

extern "C" void jinghu_fp_probe(void);
extern "C" void jinghu_npu_probe(void);
extern "C" void dijun_sensors_probe(void);

extern "C" void jinghu_buttons_probe(void)
{
    initPmicRtcOnce();
    if (&jinghu_dock_init != nullptr) {
        jinghu_dock_init();
    }
    jinghu_fp_probe();
    jinghu_npu_probe();
    dijun_sensors_probe();
    uint32_t dis = 0u;
    if (PE_parse_boot_argn("jinghu-buttons", &dis, sizeof(dis)) && dis == 0u) {
        return;
    }
    if (gStarted) return;
    gStarted = true;
    thread_t th = nullptr;
    if (kernel_thread_start(buttonsWorker, nullptr, &th) == KERN_SUCCESS && th != nullptr) {
        thread_deallocate(th);
    }
}

extern "C" void sheng_buttons_probe(void)
{
    jinghu_buttons_probe();
}
