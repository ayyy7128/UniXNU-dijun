// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * DijunSynapticsTouch.cpp — Xiaomi 15S Pro (dijun / O2S / XRING O1)
 * Native macOS 27.3 Multi-Touch Driver for Synaptics S3910P on SPI9 (0xE1507000).
 *
 * Ported directly from verified dijun Windows driver:
 *   F:\WOA\oss_staging\O1-WoA-Drivers\drivers\touch\synaptics_s3910_dijun\o1touch.c
 *
 * Verified Hardware Path on Xiaomi 15S Pro (dijun):
 *   - SPMI Ch1 SID 0xF (0xE0001000): MLDO1 1.80V (0x0A0C/0x0A0F=0x0F) + HLDO7 3.30V (0x0A38/0x0A3B=0x18)
 *   - FF-A xsp1 (0x8001) + EL3 SMC 0xC3002C00 (CPU 0 pinned): SPI9 pinctrl (GPIO 67..70, 74, 76),
 *     secure clocks (gates 6 & 8), LPIS reset deassert (0x0820 bit 8 & 19)
 *   - LPIS HWLOCK (0xE1500000) + DW-APB-SSI SPI9 (0xE1507000) + DW-GPIO2 (0xE000C100)
 *     CS=GPIO2[6], RST=GPIO2[10], ATTN/IRQ=GPIO2[12] (active-low)
 *   - Synaptics TCM v1: IDENTIFY -> GET_APP_INFO -> GET_CONFIG -> disable 0xC0 -> enable 0x11
 *   - Feeds normalized 0..32767 contacts into NativeHidInput seqlock (native_touch_seq/xs/ys/ids).
 *
 * Boot-arg controls:
 *   - touch=0        : disable touch driver completely (Safe Mode)
 *   - touch=1 / 4    : enable Synaptics S3910P polling (default enabled when touch-hid=1 or touch!=0)
 *   - touch-rot=0..3 : coordinate rotation (default 0 for native 1440x3200 portrait; 3 for 90 CCW landscape)
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/processor.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

extern "C" {
int printf(const char *fmt, ...);
void kprintf(const char *fmt, ...);
vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
kern_return_t kernel_thread_start_priority(thread_continue_t continuation,
                                           void *parameter,
                                           integer_t priority,
                                           thread_t *new_thread);
processor_t cpu_to_processor(int cpu);
processor_t thread_bind(processor_t processor);
void jinghu_dvfs_touch_kick(void) __attribute__((weak_import));
void jinghu_dvfs_activity_kick(void) __attribute__((weak_import));

/* NativeHidInput shared seqlock state */
volatile uint32_t native_touch_seq = 0u;
volatile uint32_t native_touch_count = 0u;
volatile uint32_t native_touch_hid_reports = 0u;
volatile int native_touch_xs[12] = {};
volatile int native_touch_ys[12] = {};
volatile int native_touch_ids[12] = {};

/* Diagnostics exported to DijunSourceStorage / JinghuDisplayPerf */
volatile uint32_t jinghu_touch_stage = 0u;
volatile uint32_t jinghu_touch_frames = 0u;
volatile uint32_t jinghu_touch_contacts = 0u;
volatile uint32_t jinghu_touch_sclk_khz = 0u;
volatile uint32_t jinghu_touch_full_frame = 0u;
volatile int jinghu_touch_error = 0;

void native_touch_set_sink(void (*cb)(void *), void *ctx);
void native_touch_probe(void);
int jinghu_touch_cmd_control(int set, int value);
int jinghu_fp_fod_control(int set, int value);
}

namespace {

constexpr uint64_t kSpmiPhys       = 0xE0001000ULL;
constexpr uint64_t kDwGpio2Page    = 0xE000C000ULL;
constexpr uint32_t kDwGpio2Off     = 0x100u;
constexpr uint64_t kLpisLockPhys   = 0xE1500000ULL;
constexpr uint64_t kSpi9Phys       = 0xE1507000ULL;

constexpr uint32_t kGpio2CsBit     = 6u;
constexpr uint32_t kGpio2ResetBit  = 10u;
constexpr uint32_t kGpio2AttnBit   = 12u;
constexpr uint32_t kDwGpioDdr      = 0x04u;
constexpr uint32_t kDwGpioDr0      = 0x08u;
constexpr uint32_t kDwGpioIntEn    = 0x30u;
constexpr uint32_t kDwGpioIntMask  = 0x34u;
constexpr uint32_t kDwGpioExt      = 0x50u;

constexpr uint32_t kSpi9LockReq    = 0x00001003u;
constexpr uint32_t kSpi9LockRel    = 0x00100003u;
constexpr uint32_t kSpi9LockMaster = 3u;

constexpr uint32_t kDwSpiCtrlr0    = 0x00u;
constexpr uint32_t kDwSpiCtrlr1    = 0x04u;
constexpr uint32_t kDwSpiSsienr    = 0x08u;
constexpr uint32_t kDwSpiSer       = 0x10u;
constexpr uint32_t kDwSpiBaudr     = 0x14u;
constexpr uint32_t kDwSpiTxftlr    = 0x18u;
constexpr uint32_t kDwSpiRxftlr    = 0x1Cu;
constexpr uint32_t kDwSpiSr        = 0x28u;
constexpr uint32_t kDwSpiImr       = 0x2Cu;
constexpr uint32_t kDwSpiIcr       = 0x48u;
constexpr uint32_t kDwSpiDmacr     = 0x4Cu;
constexpr uint32_t kDwSpiDr        = 0x60u;
constexpr uint32_t kDwSpiRxSampDly = 0xF0u;
constexpr uint32_t kSpiDmaWrapSel  = 0x160u;
constexpr uint32_t kSpiDmaWrapMask = 0x180u;

constexpr uint32_t kSpiSrBusy      = (1u << 0);
constexpr uint32_t kSpiSrTfnf      = (1u << 1);
constexpr uint32_t kSpiSrTfe       = (1u << 2);
constexpr uint32_t kSpiSrRfne      = (1u << 3);
constexpr uint32_t kSpiCtrlr0Dfs8  = (7u << 16);
constexpr uint32_t kSpiCtrlr0End   = (1u << 25);

constexpr uint32_t kSpmiCh1Data    = 0x1A0u;
constexpr uint32_t kSpmiCh1Entry   = 0x1B0u;
constexpr uint32_t kSpmiSid        = 15u;
constexpr uint32_t kSpmiExtWriteL  = 0x30u;
constexpr uint32_t kSpmiExtReadL   = 0x38u;
constexpr uint32_t kSpmiEnd        = (1u << 29);
constexpr uint32_t kSpmiErr        = (1u << 30);

constexpr uint64_t kFfaSuccess32   = 0x84000061ULL;
constexpr uint64_t kFfaInterrupt32 = 0x84000062ULL;
constexpr uint64_t kFfaVersion32   = 0x84000063ULL;
constexpr uint64_t kFfaIdGet32     = 0x84000069ULL;
constexpr uint64_t kFfaRun32       = 0x8400006DULL;
constexpr uint64_t kFfaDirectReq64 = 0xC400006FULL;
constexpr uint64_t kFfaDirectResp64= 0xC4000070ULL;
constexpr uint16_t kFfaXsp1Id      = 0x8001u;

constexpr uint64_t kFfaFidResetSet   = 0xC3001400ULL;
constexpr uint64_t kFfaFidIocCfgGet  = 0xC3001D00ULL;
constexpr uint64_t kFfaFidIocCfgSet  = 0xC3001D01ULL;
constexpr uint64_t kFfaFidIocFuncGet = 0xC3001D02ULL;
constexpr uint64_t kFfaFidIocFuncSet = 0xC3001D03ULL;
constexpr uint64_t kFfaFidClkSecDiv  = 0xC3002803ULL;
constexpr uint64_t kFfaFidClkSecGate = 0xC3002804ULL;
constexpr uint64_t kSmcFidSpiPinctrl = 0xC3002C00ULL;

/* Synaptics TCM v1 constants */
constexpr unsigned kTcmSlots      = 10u;
constexpr unsigned kTcmPayloadMax = 8192u;
constexpr unsigned kTcmConfigMax  = 512u;
constexpr unsigned kTcmReadMax    = kTcmPayloadMax + 3u;

constexpr uint8_t kTcmIdle      = 0x00u;
constexpr uint8_t kTcmOk        = 0x01u;
constexpr uint8_t kTcmContinued = 0x03u;
constexpr uint8_t kTcmNoReport  = 0x04u;
constexpr uint8_t kTcmAck       = 0x07u;
constexpr uint8_t kTcmIdentify  = 0x10u;
constexpr uint8_t kTcmTouch     = 0x11u;
constexpr uint8_t kTcmThpRaw    = 0xC0u;
constexpr uint8_t kTcmMarker    = 0xA5u;
constexpr uint8_t kTcmCorrupted = 0xFEu;

constexpr uint8_t kTcmCmdIdentify      = 0x02u;
constexpr uint8_t kTcmCmdEnableReport  = 0x05u;
constexpr uint8_t kTcmCmdDisableReport = 0x06u;
constexpr uint8_t kTcmCmdGetAppInfo    = 0x20u;
constexpr uint8_t kTcmCmdGetConfig     = 0x25u;

struct TcmFormat {
    uint16_t maxX, maxY;
    uint16_t maxReport;
    uint16_t length;
    uint16_t first, last;
    uint8_t  slots;
    uint8_t  hasCount;
    uint8_t  bytes[kTcmConfigMax];
};

struct TcmContact {
    uint16_t x, y;
    uint8_t  down;
};

struct TcmFrame {
    TcmContact contact[kTcmSlots];
};

struct TcmState {
    TcmFormat format;
    uint16_t  pktLen;
    uint8_t   pktCode;
    uint32_t  buildId;
    uint16_t  maxWrite;
    uint8_t   payload[kTcmPayloadMax];
    uint8_t   tx[kTcmReadMax];
    uint8_t   rx[kTcmReadMax];
};

struct TouchHw {
    volatile uint32_t *gpio2 = nullptr;
    volatile uint32_t *spi = nullptr;
    volatile uint32_t *hwlock = nullptr;
    volatile uint32_t *spmi = nullptr;
    uint32_t fifoLen = 16u;
    uint16_t ffaHostId = 0u;
    uint32_t rotation = 0u; /* Default 0 = native 1440x3200 portrait */
};

static TouchHw gHw;
static TcmState *gTcm = nullptr;
static bool gStarted = false;
static void (*volatile gSinkFn)(void *) = nullptr;
static void *volatile gSinkCtx = nullptr;

/* Under-display ultrasonic FOD touch gate (dijun_live.dts: fod-lx=607, fod-ly=2389,
 * size=226x226 on 1440x3200 panel -> center (720, 2502)). When biometrickitd arms
 * FOD (mode != 0), fingers landing inside the FOD circle are swallowed from macOS
 * HID/mouse events and exposed immediately as hardware finger-down/up via
 * kern.jinghu_fp_fod (bits[3:0]=mode, bit[4]=down, bits[23:8]=seq). */
static volatile uint32_t gFodMode = 0u;
static volatile uint32_t gFodDown = 0u;
static volatile uint32_t gFodSeq  = 0u;
static uint32_t gPrevDownMask = 0u;
static uint32_t gFodSuppressedMask = 0u;
static uint32_t gPrevPublishedCount = 0u;

constexpr int kDijunFodCenterX = 720;
constexpr int kDijunFodCenterY = 2502;
constexpr int kDijunFodRadiusPx = 195;

static inline uint16_t tcmLe16(const uint8_t *p)
{
    return static_cast<uint16_t>(p[0] | (static_cast<unsigned>(p[1]) << 8));
}

static unsigned tcmBitWidth(unsigned v)
{
    unsigned w = 0u;
    for (; v; v >>= 1) ++w;
    return w;
}

static void smcCpu0(uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3,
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

static int ffaInit(TouchHw *hw)
{
    uint64_t out[8] = {};
    smcCpu0(kFfaVersion32, 0x00010001ULL, 0, 0, 0, 0, 0, 0, out);
    if (static_cast<int32_t>(static_cast<uint32_t>(out[0])) < 0) {
        smcCpu0(kFfaVersion32, 0x00010000ULL, 0, 0, 0, 0, 0, 0, out);
        if (static_cast<int32_t>(static_cast<uint32_t>(out[0])) < 0) return -1;
    }
    smcCpu0(kFfaIdGet32, 0, 0, 0, 0, 0, 0, 0, out);
    if (static_cast<uint32_t>(out[0]) != static_cast<uint32_t>(kFfaSuccess32)) return -2;
    hw->ffaHostId = static_cast<uint16_t>(out[2] & 0xFFFFu);
    return 0;
}

static int ffaReq(TouchHw *hw, uint64_t fid, uint64_t d0, uint64_t d1,
                  uint64_t d2, uint64_t d3, uint64_t *r0, uint64_t *r2)
{
    uint64_t ids = (static_cast<uint64_t>(hw->ffaHostId) << 16) | static_cast<uint64_t>(kFfaXsp1Id);
    uint64_t out[8] = {};
    smcCpu0(kFfaDirectReq64, ids, 0, fid, d0, d1, d2, d3, out);
    for (unsigned i = 0; i < 64u && static_cast<uint32_t>(out[0]) == static_cast<uint32_t>(kFfaInterrupt32); ++i) {
        smcCpu0(kFfaRun32, out[1], 0, 0, 0, 0, 0, 0, out);
    }
    if (out[0] != kFfaDirectResp64) return -1;
    if (r0) *r0 = out[3];
    if (r2) *r2 = out[5];
    return 0;
}

static int spmiXfer(TouchHw *hw, uint16_t reg, uint8_t *val, bool write)
{
    if (!hw->spmi || !val) return -1;
    volatile uint32_t *entry = hw->spmi + (kSpmiCh1Entry / 4u);
    volatile uint32_t *data  = hw->spmi + (kSpmiCh1Data / 4u);
    uint32_t cmd = 0x80000000u | (kSpmiSid << 24) |
                   (static_cast<uint32_t>(reg) << 8) |
                   (write ? kSpmiExtWriteL : kSpmiExtReadL);
    if (write) {
        __asm__ volatile("dsb st" ::: "memory");
        *data = static_cast<uint32_t>(*val);
    }
    __asm__ volatile("dsb st" ::: "memory");
    *entry = cmd;
    __asm__ volatile("dsb sy" ::: "memory");
    for (unsigned t = 0; t < 2000u; ++t) {
        uint32_t st = *entry;
        __asm__ volatile("dsb ld" ::: "memory");
        if (st & kSpmiErr) return -2;
        if (st & kSpmiEnd) {
            if (!write) {
                uint32_t v = *data;
                __asm__ volatile("dsb ld" ::: "memory");
                *val = static_cast<uint8_t>(v & 0xFFu);
            }
            return 0;
        }
        IODelay(10);
    }
    return -3;
}

static void gpio2Set(TouchHw *hw, uint32_t bit, bool high)
{
    uint32_t val = (1u << (bit + 16u)) | ((high ? 1u : 0u) << bit);
    __asm__ volatile("dsb st" ::: "memory");
    hw->gpio2[kDwGpioDr0 / 4u] = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

static inline int gpio2Attn(TouchHw *hw)
{
    uint32_t v = hw->gpio2[kDwGpioExt / 4u];
    __asm__ volatile("dsb ld" ::: "memory");
    return static_cast<int>((v >> kGpio2AttnBit) & 1u);
}

static inline uint32_t spi9Rd(TouchHw *hw, uint32_t off)
{
    uint32_t v = hw->spi[off / 4u];
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}

static inline void spi9Wr(TouchHw *hw, uint32_t off, uint32_t v)
{
    __asm__ volatile("dsb st" ::: "memory");
    hw->spi[off / 4u] = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

static void spi9Init(TouchHw *hw, uint32_t baudr, int endianBit)
{
    gpio2Set(hw, kGpio2CsBit, true);
    spi9Wr(hw, kDwSpiSsienr, 0u);
    spi9Wr(hw, kDwSpiImr, 0u);
    spi9Wr(hw, kSpiDmaWrapMask, 0x3u);
    spi9Wr(hw, kSpiDmaWrapSel, 0u);
    spi9Wr(hw, kDwSpiDmacr, 0u);
    (void)spi9Rd(hw, kDwSpiIcr);
    spi9Wr(hw, kDwSpiSer, 0u);

    uint32_t fifo = 1u;
    for (; fifo < 64u; ++fifo) {
        spi9Wr(hw, kDwSpiTxftlr, fifo);
        if (spi9Rd(hw, kDwSpiTxftlr) != fifo) break;
    }
    spi9Wr(hw, kDwSpiTxftlr, 0u);
    spi9Wr(hw, kDwSpiRxftlr, 0u);
    hw->fifoLen = (fifo <= 1u) ? 16u : fifo;

    uint32_t cr0 = kSpiCtrlr0Dfs8 | (endianBit ? kSpiCtrlr0End : 0u);
    spi9Wr(hw, kDwSpiCtrlr0, cr0);
    spi9Wr(hw, kDwSpiCtrlr1, 0u);
    spi9Wr(hw, kDwSpiBaudr, baudr);
    spi9Wr(hw, kDwSpiRxSampDly, 0u);
    spi9Wr(hw, kDwSpiSer, 1u);
    spi9Wr(hw, kDwSpiSsienr, 1u);
}

static int hwlockAcquire(TouchHw *hw)
{
    if (!hw->hwlock) return 0;
    for (unsigned i = 0; i < 20u; ++i) {
        uint32_t owner = hw->hwlock[2] & 0xFFu;
        __asm__ volatile("dsb ld" ::: "memory");
        if (owner == 0u) {
            __asm__ volatile("dsb st" ::: "memory");
            hw->hwlock[0] = kSpi9LockReq;
            __asm__ volatile("dsb sy" ::: "memory");
            owner = hw->hwlock[2] & 0xFFu;
            __asm__ volatile("dsb ld" ::: "memory");
            if (owner == kSpi9LockMaster) return 1;
        } else if (owner == 0xFFu) {
            return 0;
        }
        IODelay(50);
    }
    return 0;
}

static void hwlockRelease(TouchHw *hw)
{
    if (!hw->hwlock) return;
    __asm__ volatile("dsb st" ::: "memory");
    hw->hwlock[0] = kSpi9LockRel;
    __asm__ volatile("dsb sy" ::: "memory");
}

static int spi9Xfer(TouchHw *hw, const uint8_t *tx, uint8_t *rx, size_t len)
{
    int locked = hwlockAcquire(hw);
    uint32_t maxIn = hw->fifoLen / 2u;
    if (maxIn < 1u) maxIn = 1u;
    if (maxIn > 16u) maxIn = 16u;

    for (unsigned d = 0; d < 256u && (spi9Rd(hw, kDwSpiSr) & kSpiSrRfne); ++d)
        (void)spi9Rd(hw, kDwSpiDr);

    gpio2Set(hw, kGpio2CsBit, false);
    IODelay(1);

    size_t txd = 0, rxd = 0;
    unsigned stalls = 0;
    int rc = 0;
    while (rxd < len) {
        int prog = 0;
        uint32_t sr = spi9Rd(hw, kDwSpiSr);
        while (txd < len && (txd - rxd) < maxIn && (sr & kSpiSrTfnf)) {
            spi9Wr(hw, kDwSpiDr, tx ? tx[txd] : 0u);
            ++txd; prog = 1;
            sr = spi9Rd(hw, kDwSpiSr);
        }
        while (rxd < txd && (sr & kSpiSrRfne)) {
            uint8_t b = static_cast<uint8_t>(spi9Rd(hw, kDwSpiDr) & 0xFFu);
            if (rx) rx[rxd] = b;
            ++rxd; prog = 1;
            sr = spi9Rd(hw, kDwSpiSr);
        }
        if (prog) {
            stalls = 0;
        } else if (++stalls > 200000u) {
            rc = -2;
            break;
        }
    }
    for (unsigned w = 0; w < 200000u; ++w) {
        uint32_t sr = spi9Rd(hw, kDwSpiSr);
        if ((sr & kSpiSrTfe) && !(sr & kSpiSrBusy)) break;
    }
    IODelay(1);
    gpio2Set(hw, kGpio2CsBit, true);
    if (locked) hwlockRelease(hw);
    return rc;
}

static int tcmParseHeader(const uint8_t raw[4], uint8_t *code, uint16_t *len)
{
    uint8_t wc = raw[1];
    uint16_t wl = tcmLe16(raw + 2);
    if (raw[0] != kTcmMarker || wc == kTcmContinued || wc >= kTcmCorrupted ||
        wl > kTcmPayloadMax ||
        ((wc == kTcmIdle || wc == kTcmNoReport) && wl != 0u)) {
        return -2;
    }
    *code = wc;
    *len = wl;
    return 0;
}

static int tcmReadSpi(TouchHw *hw, TcmState *tcm, size_t len)
{
    memset(tcm->tx, 0xFF, len);
    return spi9Xfer(hw, tcm->tx, tcm->rx, len);
}

static int tcmReadPacket(TouchHw *hw, TcmState *tcm)
{
    tcm->pktLen = 0;
    tcm->pktCode = 0xFFu;
    if (tcmReadSpi(hw, tcm, 4u) != 0) return -1;
    if (tcm->rx[0] == kTcmMarker && tcm->rx[1] == kTcmContinued) {
        IODelay(100);
        (void)tcmReadSpi(hw, tcm, 512u);
        return -2;
    }
    uint8_t code = 0;
    uint16_t len = 0;
    int rc = tcmParseHeader(tcm->rx, &code, &len);
    if (rc != 0) return rc;
    if (len != 0u) {
        IODelay(100);
        if (tcmReadSpi(hw, tcm, static_cast<size_t>(len) + 3u) != 0) return -1;
        if (tcm->rx[0] != kTcmMarker || tcm->rx[1] != kTcmContinued) return -2;
        memcpy(tcm->payload, tcm->rx + 2, len);
    }
    tcm->pktLen = len;
    tcm->pktCode = code;
    return 0;
}

static int tcmParseFormat(TcmFormat *fmt, const uint8_t *app, size_t appLen,
                          const uint8_t *cfg, size_t cfgLen)
{
    if (appLen < 38u || tcmLe16(app + 2) != 0u || !cfgLen ||
        cfgLen > kTcmConfigMax || cfgLen > tcmLe16(app + 12)) {
        return -3;
    }
    TcmFormat next = {};
    next.maxReport = tcmLe16(app + 14);
    next.maxX = tcmLe16(app + 32);
    next.maxY = tcmLe16(app + 34);
    uint16_t slots = tcmLe16(app + 36);
    if (!next.maxX || !next.maxY || !slots || !next.maxReport ||
        next.maxReport > kTcmPayloadMax || slots > kTcmSlots) {
        return -3;
    }
    next.slots = static_cast<uint8_t>(slots);

    unsigned fields = 0u;
    int inLoop = 0;
    for (unsigned i = 0u; i < cfgLen;) {
        unsigned op = cfg[i++];
        if (op == 0u) {
            if (!next.last || (fields & 14u) != 14u ||
                (cfg[next.first] == 1u && !(fields & 1u))) {
                return -3;
            }
            next.length = static_cast<uint16_t>(i);
            memcpy(next.bytes, cfg, i);
            *fmt = next;
            return 0;
        }
        if (op == 1u || op == 2u) {
            if (inLoop || next.last) return -3;
            next.first = static_cast<uint16_t>(i - 1u);
            inLoop = 1;
            continue;
        }
        if (op == 3u) {
            if (!inLoop) return -3;
            next.last = static_cast<uint16_t>(i - 1u);
            inLoop = 0;
            continue;
        }
        if (op == 4u) continue;
        if (i >= cfgLen || !cfg[i]) return -3;
        unsigned width = cfg[i++];
        if (next.last && cfg[next.first] == 1u && !next.hasCount) return -3;
        if (op >= 6u && op <= 9u) {
            unsigned bit = 1u << (op - 6u);
            unsigned minW = (op == 8u) ? tcmBitWidth(next.maxX) :
                            (op == 9u) ? tcmBitWidth(next.maxY) :
                            (op == 6u) ? tcmBitWidth(slots - 1u) : 2u;
            if (!inLoop || (fields & bit) || width > 32u || width < minW) return -3;
            fields |= bit;
        }
        if (op == 0x18u) {
            if (inLoop || next.last || next.hasCount || width > 32u) return -3;
            next.hasCount = 1u;
        }
    }
    return -3;
}

struct TcmBits {
    const uint8_t *data;
    size_t pos;
    size_t len;
};

static void tcmReadBits(TcmBits *b, unsigned width, uint32_t *val)
{
    if (width > b->len - b->pos) {
        if (val) *val = 0u;
        b->pos = b->len;
        return;
    }
    if (val) {
        uint32_t acc = 0u;
        for (unsigned i = 0u; i < width; ++i) {
            size_t p = b->pos + i;
            acc |= static_cast<uint32_t>((b->data[p / 8u] >> (p % 8u)) & 1u) << i;
        }
        *val = acc;
    }
    b->pos += width;
}

static void tcmReadFields(const uint8_t *bytes, unsigned start, unsigned end,
                          TcmBits *bits, uint32_t vals[4], uint32_t *count)
{
    for (unsigned i = start; i < end;) {
        uint8_t op = bytes[i++];
        if (op == 4u) {
            tcmReadBits(bits, (8u - static_cast<unsigned>(bits->pos & 7u)) & 7u, nullptr);
            continue;
        }
        uint32_t *dst = nullptr;
        if (op >= 6u && op <= 9u && vals) dst = &vals[op - 6u];
        if (op == 0x18u) dst = count;
        tcmReadBits(bits, bytes[i++], dst);
    }
}

static int tcmDecodeFrame(const TcmFormat *f, const uint8_t *data, size_t len, TcmFrame *out)
{
    if (!f->length || len > kTcmPayloadMax) return -3;
    TcmFrame next = {};
    TcmBits bits = { data, 0u, len * 8u };
    uint32_t count = 0u;
    uint32_t seen = 0u;
    tcmReadFields(f->bytes, 0u, f->first, &bits, nullptr, &count);
    int active = (f->bytes[f->first] == 1u);
    if (active && f->hasCount && count > f->slots) count = f->slots;
    unsigned limit = (!active || !f->hasCount) ? f->slots : count;
    for (unsigned n = 0u; n < limit; ++n) {
        if (bits.pos >= bits.len || (active && !f->hasCount && bits.len - bits.pos < 8u)) break;
        uint32_t v[4] = { n, 0u, 0u, 0u };
        tcmReadFields(f->bytes, f->first + 1u, f->last, &bits, v, nullptr);
        if (v[0] >= f->slots || (seen & (1u << v[0]))) continue;
        seen |= (1u << v[0]);
        if (v[1] >= 1u && v[1] <= 3u) {
            uint32_t rx = (v[2] > f->maxX) ? f->maxX : v[2];
            uint32_t ry = (v[3] > f->maxY) ? f->maxY : v[3];
            next.contact[v[0]].x = static_cast<uint16_t>((rx * 32767u + f->maxX / 2u) / f->maxX);
            next.contact[v[0]].y = static_cast<uint16_t>((ry * 32767u + f->maxY / 2u) / f->maxY);
            next.contact[v[0]].down = 1u;
        }
    }
    *out = next;
    return 0;
}

static int tcmSendQuery(TouchHw *hw, TcmState *tcm, uint8_t code)
{
    const uint8_t req[3] = { code, 0u, 0u };
    if (tcm->maxWrite && sizeof(req) > tcm->maxWrite) return -4;
    if (spi9Xfer(hw, req, nullptr, sizeof(req)) != 0) return -1;
    for (unsigned i = 0u; i < 150u; ++i) {
        IOSleep(2);
        int attn = gpio2Attn(hw);
        if (attn != 0) continue;
        int rc = tcmReadPacket(hw, tcm);
        if (rc != 0) return rc;
        uint8_t resp = tcm->pktCode;
        if (resp == kTcmOk || (code == kTcmCmdIdentify && resp == kTcmIdentify)) return 0;
        if (resp == kTcmIdentify ||
            (resp < kTcmIdentify && resp != kTcmIdle && resp != kTcmNoReport && resp != kTcmAck)) {
            return -4;
        }
    }
    return -5;
}

static int tcmSetup(TouchHw *hw, TcmState *tcm)
{
    tcm->format.length = 0u;
    tcm->maxWrite = 0u;
    tcm->buildId = 0u;
    int attn = gpio2Attn(hw);
    if (attn == 0) {
        int rc = tcmReadPacket(hw, tcm);
        if (rc != 0) return rc;
    }
    if (attn != 0 || tcm->pktCode != kTcmIdentify) {
        int rc = tcmSendQuery(hw, tcm, kTcmCmdIdentify);
        if (rc != 0) return rc;
    }
    if (tcm->pktLen < 24u || tcm->payload[0] != 1u || tcm->payload[1] != 1u) return -5;
    tcm->buildId = static_cast<uint32_t>(tcmLe16(tcm->payload + 18)) |
                   (static_cast<uint32_t>(tcmLe16(tcm->payload + 20)) << 16);
    tcm->maxWrite = tcmLe16(tcm->payload + 22);
    int rc = tcmSendQuery(hw, tcm, kTcmCmdGetAppInfo);
    if (rc != 0) return rc;
    if (tcm->pktLen < 38u) return -3;
    uint8_t app[38];
    memcpy(app, tcm->payload, sizeof(app));
    rc = tcmSendQuery(hw, tcm, kTcmCmdGetConfig);
    if (rc != 0) return rc;
    return tcmParseFormat(&tcm->format, app, sizeof(app), tcm->payload, tcm->pktLen);
}

static int tcmSetReport(TouchHw *hw, TcmState *tcm, uint8_t code, bool enable)
{
    for (unsigned d = 0u; d < 8u; ++d) {
        if (gpio2Attn(hw) != 0) break;
        (void)tcmReadPacket(hw, tcm);
        IODelay(200);
    }
    const uint8_t req[4] = {
        enable ? kTcmCmdEnableReport : kTcmCmdDisableReport,
        0x01u, 0x00u, code
    };
    if (tcm->maxWrite && sizeof(req) > tcm->maxWrite) return -4;
    if (spi9Xfer(hw, req, nullptr, sizeof(req)) != 0) return -1;
    for (unsigned i = 0u; i < 150u; ++i) {
        IOSleep(2);
        if (gpio2Attn(hw) != 0) continue;
        if (tcmReadPacket(hw, tcm) != 0) continue;
        if (tcm->pktCode == kTcmOk) return 0;
        if (tcm->pktCode == kTcmIdentify) return -5;
    }
    return -5;
}

static void pulseReset(TouchHw *hw)
{
    gpio2Set(hw, kGpio2ResetBit, false);
    hw->gpio2[kDwGpioDdr / 4u] |= (1u << kGpio2ResetBit);
    __asm__ volatile("dsb sy" ::: "memory");
    IOSleep(12);
    gpio2Set(hw, kGpio2ResetBit, true);
    IOSleep(200);
}

static void publishContacts(const TcmFrame *frame, uint32_t rot)
{
    int xs[12] = {}, ys[12] = {}, ids[12] = {};
    uint32_t count = 0u;
    uint32_t curDownMask = 0u;
    uint32_t fodMode = __atomic_load_n(&gFodMode, __ATOMIC_ACQUIRE);
    bool anyFodDown = false;

    for (unsigned s = 0u; s < kTcmSlots; ++s) {
        uint32_t bit = (1u << s);
        if (!frame->contact[s].down) {
            gFodSuppressedMask &= ~bit;
            continue;
        }
        curDownMask |= bit;
        uint16_t rawX = frame->contact[s].x;
        uint16_t rawY = frame->contact[s].y;

        if (!(gPrevDownMask & bit) && fodMode != 0u) {
            int px = static_cast<int>((static_cast<uint32_t>(rawX) * 1440u + 16383u) / 32767u);
            int py = static_cast<int>((static_cast<uint32_t>(rawY) * 3200u + 16383u) / 32767u);
            int dx = px - kDijunFodCenterX;
            int dy = py - kDijunFodCenterY;
            if (dx * dx + dy * dy <= kDijunFodRadiusPx * kDijunFodRadiusPx) {
                gFodSuppressedMask |= bit;
            }
        }
        if (gFodSuppressedMask & bit) {
            anyFodDown = true;
            continue;
        }

        uint16_t x = rawX;
        uint16_t y = rawY;
        switch (rot & 3u) {
        case 1u: { uint16_t nx = static_cast<uint16_t>(32767u - y); uint16_t ny = x; x = nx; y = ny; break; }
        case 2u: { x = static_cast<uint16_t>(32767u - x); y = static_cast<uint16_t>(32767u - y); break; }
        case 3u: { uint16_t nx = y; uint16_t ny = static_cast<uint16_t>(32767u - x); x = nx; y = ny; break; }
        default: break;
        }
        xs[count] = static_cast<int>(x);
        ys[count] = static_cast<int>(y);
        ids[count] = static_cast<int>(s + 1u);
        count++;
    }

    gPrevDownMask = curDownMask;
    uint32_t prevFodDown = __atomic_load_n(&gFodDown, __ATOMIC_RELAXED);
    uint32_t nextFodDown = anyFodDown ? 1u : 0u;
    if (nextFodDown && !prevFodDown) {
        __atomic_fetch_add(&gFodSeq, 1u, __ATOMIC_RELAXED);
    }
    __atomic_store_n(&gFodDown, nextFodDown, __ATOMIC_RELEASE);

    /* If only FOD contacts are active and nothing was previously published, avoid waking HID. */
    if (count == 0u && gPrevPublishedCount == 0u) {
        jinghu_touch_frames++;
        return;
    }
    gPrevPublishedCount = count;

    uint32_t seq = native_touch_seq;
    native_touch_seq = seq + 1u;
    __asm__ volatile("dmb ishst" ::: "memory");
    native_touch_count = count;
    for (uint32_t i = 0u; i < count; ++i) {
        native_touch_xs[i] = xs[i];
        native_touch_ys[i] = ys[i];
        native_touch_ids[i] = ids[i];
    }
    __asm__ volatile("dmb ishst" ::: "memory");
    native_touch_seq = seq + 2u;
    jinghu_touch_contacts = count;
    jinghu_touch_frames++;

    if (count > 0u) {
        if (&jinghu_dvfs_touch_kick != nullptr) jinghu_dvfs_touch_kick();
    }
    void (*fn)(void *) = __atomic_load_n(&gSinkFn, __ATOMIC_ACQUIRE);
    void *ctx = __atomic_load_n(&gSinkCtx, __ATOMIC_RELAXED);
    if (fn) fn(ctx);
}

static void touchThreadMain(void *, wait_result_t)
{
    IOSleep(1500);
    jinghu_touch_stage = 1u;

    vm_offset_t gpio2Base = ml_io_map(static_cast<vm_offset_t>(kDwGpio2Page), 0x1000u);
    vm_offset_t spiBase   = ml_io_map(static_cast<vm_offset_t>(kSpi9Phys), 0x1000u);
    vm_offset_t lockBase  = ml_io_map(static_cast<vm_offset_t>(kLpisLockPhys), 0x1000u);
    vm_offset_t spmiBase  = ml_io_map(static_cast<vm_offset_t>(kSpmiPhys), 0x1000u);
    if (!gpio2Base || !spiBase) {
        jinghu_touch_error = -10;
        printf("[DIJUN_TOUCH] FAIL: MMIO map failed\n");
        return;
    }
    gHw.gpio2  = reinterpret_cast<volatile uint32_t *>(gpio2Base + kDwGpio2Off);
    gHw.spi    = reinterpret_cast<volatile uint32_t *>(spiBase);
    gHw.hwlock = lockBase ? reinterpret_cast<volatile uint32_t *>(lockBase) : nullptr;
    gHw.spmi   = spmiBase ? reinterpret_cast<volatile uint32_t *>(spmiBase) : nullptr;

    uint32_t rot = 0u;
    (void)PE_parse_boot_argn("touch-rot", &rot, sizeof(rot));
    gHw.rotation = rot & 3u;

    /* 1. SPMI power rails: MLDO1 1.80V + HLDO7 3.30V */
    uint8_t m1 = 0u, h7 = 0u;
    bool turnedOn = false;
    if (spmiXfer(&gHw, 0x0A0Cu, &m1, false) == 0 && spmiXfer(&gHw, 0x0A38u, &h7, false) == 0) {
        if ((m1 & 0x80u) == 0u) {
            uint8_t v = 0x0Fu; (void)spmiXfer(&gHw, 0x0A0Fu, &v, true);
            v = 0x01u; (void)spmiXfer(&gHw, 0x0A0Cu, &v, true);
            IODelay(300);
            turnedOn = true;
        }
        if ((h7 & 0x80u) == 0u) {
            uint8_t v = 0x18u; (void)spmiXfer(&gHw, 0x0A3Bu, &v, true);
            v = 0x01u; (void)spmiXfer(&gHw, 0x0A38u, &v, true);
            IODelay(300);
            turnedOn = true;
        }
    }
    if (turnedOn) IOSleep(50);

    /* 2. GPIO2 CS/RESET/ATTN */
    uint32_t preExt = gHw.gpio2[kDwGpioExt / 4u];
    uint32_t preDdr = gHw.gpio2[kDwGpioDdr / 4u];
    gpio2Set(&gHw, kGpio2CsBit, true);
    gpio2Set(&gHw, kGpio2ResetBit, true);
    gHw.gpio2[kDwGpioIntMask / 4u] |= (1u << kGpio2AttnBit);
    gHw.gpio2[kDwGpioIntEn / 4u]   &= ~(1u << kGpio2AttnBit);
    gHw.gpio2[kDwGpioDdr / 4u] = (preDdr | (1u << kGpio2CsBit) | (1u << kGpio2ResetBit)) & ~(1u << kGpio2AttnBit);
    __asm__ volatile("dsb sy" ::: "memory");

    /* 3. FF-A xsp1 + EL3 SMC SPI9 pinctrl / clocks / LPIS reset deassert */
    uint64_t clkDiv = 15ULL;
    if (ffaInit(&gHw) == 0) {
        uint64_t out[8] = {};
        smcCpu0(kSmcFidSpiPinctrl, 0ULL, 0, 0, 0, 0, 0, 0, out);
        static const struct { uint32_t grp, func, ds, pull; } kPins[6] = {
            {67u, 3u, 1u, 0u}, {68u, 3u, 1u, 0u}, {69u, 3u, 1u, 0u},
            {70u, 0u, 1u, 0u}, {74u, 0u, 1u, 0u}, {76u, 0u, 1u, 2u},
        };
        for (unsigned i = 0u; i < 6u; ++i) {
            uint64_t r = 0, val = 0;
            if (ffaReq(&gHw, kFfaFidIocFuncGet, kPins[i].grp, 0, 0, 0, &r, &val) == 0 && r == 0) {
                uint32_t nv = (static_cast<uint32_t>(val) & ~7u) | (kPins[i].func & 7u);
                (void)ffaReq(&gHw, kFfaFidIocFuncSet, kPins[i].grp, nv, 0, 0, &r, nullptr);
            }
            if (ffaReq(&gHw, kFfaFidIocCfgGet, kPins[i].grp, 0, 0, 0, &r, &val) == 0 && r == 0) {
                uint32_t nv = (static_cast<uint32_t>(val) & ~0xFCu) |
                              ((kPins[i].ds & 0xFu) << 4) | ((kPins[i].pull & 3u) << 2);
                (void)ffaReq(&gHw, kFfaFidIocCfgSet, kPins[i].grp, nv, 0, 0, &r, nullptr);
            }
        }
        uint64_t r = 0;
        (void)ffaReq(&gHw, kFfaFidClkSecGate, 6ULL, 1ULL, 1ULL, 0, &r, nullptr);
        (void)ffaReq(&gHw, kFfaFidClkSecGate, 8ULL, 1ULL, 1ULL, 0, &r, nullptr);
        if (ffaReq(&gHw, kFfaFidClkSecDiv, 0ULL, 0ULL, 0, 0, &r, nullptr) == 0) clkDiv = r;
        uint32_t prst = (1u << 24) | (0x0820u << 8) | 8u;
        uint32_t srst = (1u << 24) | (0x0820u << 8) | 19u;
        (void)ffaReq(&gHw, kFfaFidResetSet, 1ULL, 0ULL, prst, 0, &r, nullptr);
        (void)ffaReq(&gHw, kFfaFidResetSet, 1ULL, 0ULL, srst, 0, &r, nullptr);
    }
    jinghu_touch_stage = 2u;

    if (turnedOn || ((preExt & (1u << kGpio2ResetBit)) == 0u)) {
        pulseReset(&gHw);
    }

    gTcm = static_cast<TcmState *>(IOMalloc(sizeof(TcmState)));
    if (!gTcm) {
        jinghu_touch_error = -11;
        return;
    }
    memset(gTcm, 0, sizeof(TcmState));

    uint64_t divNum = (clkDiv <= 63ULL) ? (clkDiv + 1ULL) : 16ULL;
    uint64_t inHz = 491520000ULL / divNum;
    uint32_t baudr = static_cast<uint32_t>(((inHz + 9999999ULL) / 10000000ULL + 1ULL) & ~1ULL);
    if (baudr < 4u) baudr = 4u;
    jinghu_touch_sclk_khz = static_cast<uint32_t>((inHz / baudr) / 1000ULL);

    int setupRc = -1;
    for (unsigned pass = 0u; pass < 2u && setupRc != 0; ++pass) {
        if (pass == 1u) pulseReset(&gHw);
        for (int endian = 1; endian >= 0; --endian) {
            spi9Init(&gHw, baudr, endian);
            setupRc = tcmSetup(&gHw, gTcm);
            if (setupRc == 0) break;
        }
    }
    if (setupRc != 0) {
        jinghu_touch_error = setupRc;
        printf("[DIJUN_TOUCH] Synaptics S3910P setup failed rc=%d (baudr=%u sclk=%u kHz)\n",
               setupRc, baudr, jinghu_touch_sclk_khz);
        return;
    }

    (void)tcmSetReport(&gHw, gTcm, kTcmThpRaw, false);
    (void)tcmSetReport(&gHw, gTcm, kTcmTouch, true);
    jinghu_touch_stage = 4u;
    printf("[DIJUN_TOUCH] Synaptics S3910P ONLINE build=0x%08x max=%ux%u slots=%u rot=%u sclk=%u kHz\n",
           gTcm->buildId, gTcm->format.maxX, gTcm->format.maxY, gTcm->format.slots,
           gHw.rotation, jinghu_touch_sclk_khz);

    bool prevActive = false;
    uint32_t idleLoops = 0u;
    for (;;) {
        if (gpio2Attn(&gHw) != 0) {
            uint32_t slp = (prevActive || idleLoops < 200u) ? 2u : 8u;
            if (idleLoops < 1000u) idleLoops++;
            IOSleep(slp);
            continue;
        }
        idleLoops = 0u;
        for (unsigned drain = 0u; drain < 6u; ++drain) {
            if (drain > 0u && gpio2Attn(&gHw) != 0) break;
            if (tcmReadPacket(&gHw, gTcm) != 0) break;
            if (gTcm->pktCode == kTcmThpRaw) {
                (void)tcmSetReport(&gHw, gTcm, kTcmThpRaw, false);
                (void)tcmSetReport(&gHw, gTcm, kTcmTouch, true);
                break;
            }
            if (gTcm->pktCode == kTcmTouch) {
                TcmFrame frame = {};
                if (tcmDecodeFrame(&gTcm->format, gTcm->payload, gTcm->pktLen, &frame) == 0) {
                    bool any = false;
                    for (unsigned s = 0u; s < kTcmSlots; ++s) {
                        if (frame.contact[s].down) any = true;
                    }
                    if (any || prevActive) {
                        publishContacts(&frame, gHw.rotation);
                    }
                    prevActive = any;
                }
            } else if (gTcm->pktCode == kTcmIdentify) {
                if (tcmSetup(&gHw, gTcm) == 0) {
                    (void)tcmSetReport(&gHw, gTcm, kTcmThpRaw, false);
                    (void)tcmSetReport(&gHw, gTcm, kTcmTouch, true);
                }
                break;
            } else if (gTcm->pktCode == kTcmIdle || gTcm->pktCode == kTcmNoReport) {
                break;
            }
        }
        if (gpio2Attn(&gHw) != 0) IOSleep(prevActive ? 2u : 4u);
    }
}

} // namespace

extern "C" void native_touch_set_sink(void (*cb)(void *), void *ctx)
{
    __atomic_store_n(&gSinkCtx, ctx, __ATOMIC_RELEASE);
    __atomic_store_n(&gSinkFn, cb, __ATOMIC_RELEASE);
}

extern "C" void native_touch_probe(void)
{
    if (gStarted) return;
    uint32_t touchArg = 1u;
    if (PE_parse_boot_argn("touch", &touchArg, sizeof(touchArg)) && touchArg == 0u) {
        printf("[DIJUN_TOUCH] disabled by boot-arg touch=0\n");
        return;
    }
    gStarted = true;
    thread_t th = nullptr;
    if (kernel_thread_start_priority(touchThreadMain, nullptr, 60, &th) == KERN_SUCCESS && th) {
        thread_deallocate(th);
    }
}

extern "C" int jinghu_touch_cmd_control(int set, int value)
{
    if (set && value >= 0 && value <= 3) {
        gHw.rotation = static_cast<uint32_t>(value);
    }
    return static_cast<int>(gHw.rotation);
}

extern "C" int jinghu_fp_fod_control(int set, int value)
{
    if (set) {
        if (value < 0 || value > 4) return -1;
        __atomic_store_n(&gFodMode, static_cast<uint32_t>(value), __ATOMIC_RELEASE);
        return 0;
    }
    uint32_t mode = __atomic_load_n(&gFodMode, __ATOMIC_ACQUIRE) & 0xFu;
    uint32_t down = __atomic_load_n(&gFodDown, __ATOMIC_ACQUIRE) & 1u;
    uint32_t seq  = __atomic_load_n(&gFodSeq,  __ATOMIC_RELAXED) & 0xFFFFu;
    return static_cast<int>(mode | (down << 4) | (seq << 8));
}
