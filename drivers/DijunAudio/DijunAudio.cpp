// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * DijunAudio.cpp — Xiaomi 15S Pro (dijun / O2S / XRING O1)
 * macOS 27.3 Dual-Speaker CoreAudio Engine (HiFi5 ADSP + 2x CS35L43 + Cirrus Halo DSP)
 * + CS47L92 Madera Codec Probe (I2C2 @ 0x1A).
 *
 * Strictly verified against F:\WOA\O1_Drivers\dijun\ready\o1audio_dijun\source\o1audio.c
 * and o1audio_smartpa.h:
 *   - PMIC MLDO8 (1.8V VA) via serialized SPMI Ch1 (0x0A1C..0x0A1F, vset=0x0F)
 *   - PERI_CRG I2C0 (bit 0) + I2C2 (bit 2) (< 0x800 PRJ-060 safe)
 *   - PERI_IOM (< 0x800 PRJ-060 safe): I2C0 (GPIO116/117), GPIO081/099/109/189 func 0
 *     (NEVER writes GPIO133/169 IOM >= 0x800 SECURE; they default to GPIO func 0!)
 *   - LPIS_IOM (< 0x800 PRJ-060 safe): I2S7 (GPIO041..044) func 2
 *   - GPIOs: LEN0=GPIO109, LEN1=GPIO189, RCV_SW=GPIO099 (HIGH=speaker),
 *            PA_B_RST=GPIO133, PA_T_RST=GPIO169, CS47L92_RST=GPIO081
 *   - HARD RED LINE: O1AUDIO_TARGET_ID_DIJUN only permits I2C0 @ 0x40 (B) & 0x42 (T)
 *     and I2C2 @ 0x1A (CS47L92). NEVER touches I2C0 @ 0x43 (CS40L26A linear motor)
 *     or I2C2 @ 0x75 (buckboost2)!
 *   - Stock dijun Halo DSP firmware (cs35l43-dsp1-spk-prot.wmfw + B/T tuning + B/T delta)
 *     embedded via DijunAudioFwBlob.S. Keeps -3.0 dB (-24 eighth-dB) clean headroom when
 *     Halo DSP is verified running; fail-closed to -15.0 dB / Gain=6 if DSP fails.
 *   - HiFi5 ADSP via VoteMng (0xE0106000) + LPIS_ACTRL (0xE1508000) + PERI_IPC1_NS
 *     (0xEC011000) + ADSP MBX (0x49280000) + ADSP PCM DMA (0x60000000, Normal NC).
 */

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <kern/processor.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSSharedPtr.h>
#include <mach/kmod.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

#include "ShengAudioAbi.h"

#ifndef _Static_assert
#define _Static_assert static_assert
#endif
#include "o1audio_smartpa.h"

#define O1HALO_I2C_BURST_MAX             60u
#define O1HALO_MAX_ALGS                  48u
#define CS35L43_DSP_PROTECTED_GAIN       18u

typedef struct {
    uint32_t id;
    uint32_t xm_base;
    uint32_t ym_base;
} O1HaloAlgEntry;

typedef struct {
    uint32_t       fw_id;
    uint32_t       fw_ver;
    uint32_t       n_algs;
    uint32_t       halo_state;
    uint32_t       audio_state;
    uint32_t       cspl_state;
    uint32_t       mbox_sts;
    uint32_t       cal_r;
    uint32_t       blocks_written;
    uint32_t       dbg_ccm;
    uint32_t       dbg_scr1;
    uint32_t       dbg_vio;
    uint8_t        booted;
    uint8_t        running;
    uint8_t        tuned;
    uint8_t        cal_applied;
    O1HaloAlgEntry algs[O1HALO_MAX_ALGS];
} O1HaloDspInfo;

extern kmod_info_t g_kernel_kmod_info;

extern "C" {
O1AudStatus dijun_halo_boot_one_pa(
    const O1AudOps *ops, O1AudState *st, uint32_t pa_idx,
    const uint8_t *wmfw, uint32_t wmfw_len,
    const uint8_t *bin1, uint32_t bin1_len,
    const uint8_t *bin2, uint32_t bin2_len,
    uint32_t cal_r, O1HaloDspInfo *info);
int printf(const char *fmt, ...);
processor_t cpu_to_processor(int cpu);
processor_t thread_bind(processor_t processor);
kern_return_t kernel_thread_start_priority(thread_continue_t continuation, void *parameter,
                                           integer_t priority, thread_t *new_thread) __attribute__((weak_import));
int jinghu_spmi_ch1_read8(uint16_t reg, uint8_t *outVal);
int jinghu_spmi_ch1_write8(uint16_t reg, uint8_t val);
void native_audio_service_static_init(void) __asm__("__GLOBAL__sub_I_ShengAudioService.cpp");
void sheng_audio_service_start(void);
extern volatile int32_t native_audio_service[8];

/* Embedded stock dijun Halo DSP firmware & B/T tuning blobs (DijunAudioFwBlob.S) */
extern const uint8_t dijun_fw_cs35l43_wmfw[];  extern const uint32_t dijun_fw_cs35l43_wmfw_sz;
extern const uint8_t dijun_fw_b_bin[];         extern const uint32_t dijun_fw_b_bin_sz;
extern const uint8_t dijun_fw_b_delta[];       extern const uint32_t dijun_fw_b_delta_sz;
extern const uint8_t dijun_fw_t_bin[];         extern const uint32_t dijun_fw_t_bin_sz;
extern const uint8_t dijun_fw_t_delta[];       extern const uint32_t dijun_fw_t_delta_sz;

volatile uint32_t jinghu_audio_stage    = 0u;
volatile uint32_t jinghu_audio_pa_mask  = 0u;
volatile uint32_t jinghu_audio_dsp_mask = 0u;
volatile uint32_t jinghu_audio_adsp_ok  = 0u;
volatile uint32_t jinghu_audio_mldo7_ok = 0u; /* MLDO8 status on dijun */
volatile uint32_t jinghu_audio_starts   = 0u;
volatile uint32_t jinghu_audio_periods  = 0u;
volatile uint32_t jinghu_audio_mic_starts  = 0u;
volatile uint32_t jinghu_audio_mic_periods = 0u;
volatile uint32_t jinghu_audio_mic_peak    = 0u;
volatile int32_t  jinghu_audio_err      = 0;
}

namespace {

constexpr uint32_t kRate           = SHENG_AUDIO_RATE;          /* 48000 */
constexpr uint32_t kChannels       = SHENG_AUDIO_OUT_CHANNELS;  /* 2 */
constexpr uint32_t kPeriodFrames   = SHENG_AUDIO_PERIOD_FRAMES; /* 480 (10 ms) */
constexpr uint32_t kPeriodBytes    = kPeriodFrames * kChannels * sizeof(int16_t); /* 1920 B */
constexpr uint32_t kCapChannels    = 4u; /* XR_TDM9_TX 4ch S16_LE (IN1L/1R/2L/2R) */
constexpr uint32_t kCapPeriodBytes = kPeriodFrames * kCapChannels * sizeof(int16_t); /* 3840 B */
constexpr uint64_t kCapDmaPa       = O1AUD_PA_ADSP_PCM_DMA + 0x00010000ULL; /* 0x60010000 (64 KiB Bank-0 CMA) */
constexpr uint32_t kCapDmaSize     = 0x00010000u;
constexpr uint32_t kLpisIomCdcClk   = 0x0100u; /* PAD_GPIO_060 (NS < 0x800, func=1 CDC_CLK 12.288 MHz) */
constexpr uint32_t kLpisIomI2s9Base = 0x0104u; /* PAD_GPIO_062..065 (NS < 0x800, func=2 I2S9) */
constexpr uint64_t kFfaSuccess32    = 0x84000061ULL;
constexpr uint64_t kFfaInterrupt32  = 0x84000062ULL;
constexpr uint64_t kFfaVersion32    = 0x84000063ULL;
constexpr uint64_t kFfaIdGet32      = 0x84000069ULL;
constexpr uint64_t kFfaRun32        = 0x8400006DULL;
constexpr uint64_t kFfaDirectReq64  = 0xC400006FULL;
constexpr uint64_t kFfaDirectResp64 = 0xC4000070ULL;
constexpr uint16_t kFfaXsp1Id       = 0x8001u;
constexpr uint64_t kFfaFidIocCfgGet = 0xC3001D00ULL;
constexpr uint64_t kFfaFidIocCfgSet = 0xC3001D01ULL;
constexpr uint64_t kFfaFidIocFuncGet= 0xC3001D02ULL;
constexpr uint64_t kFfaFidIocFuncSet= 0xC3001D03ULL;
constexpr uint8_t  kAdspSceneNormalRecord = 1u;
constexpr uint32_t kAdspPortBitIis9 = (1u << 9);
constexpr uint16_t kAdspPeriodNum  = 8u;
constexpr uint32_t kRingFrames     = SHENG_AUDIO_RING_FRAMES;   /* 65536 */
constexpr uint32_t kLeadFrames     = 4u * kPeriodFrames;        /* 1920 (40 ms) */
constexpr uint32_t kKeepWarmBlocks = 500u;                      /* 5.0 s warm PA standby */
constexpr uint32_t kOutMutedBit    = (1u << 4);

struct MmioWin {
    IOMemoryMap *map = nullptr;
    volatile uint8_t *va = nullptr;
    uint32_t limit = 0u;

    bool mapDev(uint64_t pa, uint32_t sz, uint32_t safeLimit) {
        if (va) return true;
        OSSharedPtr<IOMemoryDescriptor> d(
            IOMemoryDescriptor::withPhysicalAddress(pa, sz, kIODirectionInOut), OSNoRetain);
        if (!d) return false;
        map = d->map(kIOMapAnywhere | kIOMapInhibitCache);
        if (!map) return false;
        va = reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress());
        limit = safeLimit;
        return va != nullptr;
    }

    bool mapWc(uint64_t pa, uint32_t sz) {
        if (va) return true;
        OSSharedPtr<IOMemoryDescriptor> d(
            IOMemoryDescriptor::withPhysicalAddress(pa, sz, kIODirectionInOut), OSNoRetain);
        if (!d) return false;
        map = d->map(kIOMapAnywhere | kIOMapWriteCombineCache);
        if (!map) return false;
        va = reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress());
        limit = sz;
        return va != nullptr;
    }

    uint32_t rd32(uint32_t off) const {
        if (!va || off + 4u > limit) return 0xDEAD0600u;
        uint32_t v = *reinterpret_cast<const volatile uint32_t *>(va + off);
        __asm__ volatile("dsb ld" ::: "memory");
        return v;
    }

    void wr32(uint32_t off, uint32_t val) const {
        if (!va || off + 4u > limit) return;
        __asm__ volatile("dsb st" ::: "memory");
        *reinterpret_cast<volatile uint32_t *>(va + off) = val;
        __asm__ volatile("dsb sy" ::: "memory");
    }
};

struct DijunAudioCtx {
    MmioWin periCrg;
    MmioWin periIom;
    MmioWin lpisIoc;
    MmioWin lpisIom;
    MmioWin gpioLpis;
    MmioWin gpioPeri;
    MmioWin i2c0;
    MmioWin i2c2;
    MmioWin voteMng;
    MmioWin lpisActrl;
    MmioWin ipc;
    MmioWin adspMbx;
    MmioWin adspDma;
    MmioWin adspCapDma;

    O1AudState aud;
    O1HaloDspInfo haloDsp[O1AUDIO_MAX_SMARTPA];
    O1AudLinearCond cond;
    O1AudAdspMsg txMsg;
    O1AudAdspMsg rxMsg;
    int16_t periodScratch[kPeriodFrames * kChannels];
    int16_t capMonoScratch[kPeriodFrames];

    IOBufferMemoryDescriptor *ctlDesc = nullptr;
    IOBufferMemoryDescriptor *outDesc = nullptr;
    IOBufferMemoryDescriptor *inDesc  = nullptr;
    ShengAudioControl *ctl = nullptr;
    int16_t *outRing = nullptr;
    int16_t *inRing  = nullptr;

    IOLock *reqLock = nullptr;
    volatile uint32_t wantOut = 0u;
    volatile uint32_t wantIn  = 0u;
    volatile uint32_t hwReady = 0u;
    bool capActive = false;
    bool capAdspOk = false;
    uint32_t capConsumed = 0u;
    uint32_t capPosted = 0u;
    uint32_t capBlocks = 0u;
    uint32_t capOverruns = 0u;
    uint32_t capChPeak[4] = {};
    int16_t  capFirstSample[4] = {};
    bool     capHaveSample = false;
    uint32_t capMonoPeak = 0u;
    uint32_t capRxNotif = 0u;
    uint32_t capRxLog[4] = {};
    uint16_t cs47l92DevId = 0u;
    uint16_t cs47l92RevId = 0u;
    uint16_t cs47l92FllSrc = 0xFFFFu;
    uint16_t cs47l92RawSt2 = 0u;
    uint16_t cs47l92InSts = 0u;
    uint16_t cs47l92Vol1L = 0u;
    uint16_t cs47l92SysClk = 0u;
    uint16_t cs47l92Gpio1 = 0u;
    bool cs47l92Present = false;
    int  i2c2FfaRc = -99;
    uint32_t adspBooted = 0u;
    uint32_t adspVoteRc = 0u;
    uint32_t ipcTxCnt = 0u;
    uint32_t ipcRxCnt = 0u;
    bool started = false;
};

static DijunAudioCtx gAud;

static void delayUsImpl(void *, uint32_t us)
{
    if (us >= 2000u) {
        IOSleep(us / 1000u);
        uint32_t rem = us % 1000u;
        if (rem) IODelay(rem);
    } else if (us > 0u) {
        IODelay(us);
    }
}

static int gpioSetImpl(void *ctx, uint32_t gpio, int high)
{
    auto *e = static_cast<DijunAudioCtx *>(ctx);
    const MmioWin *bank = &e->gpioPeri;
    uint32_t bankOff = 0u, bit = 0u;
    if (gpio >= 64u && gpio <= 80u)        { bank = &e->gpioLpis; bankOff = 0x100u; bit = gpio - 64u; }
    else if (gpio >= 81u && gpio <= 112u)  { bankOff = 0x000u; bit = gpio - 81u; }
    else if (gpio >= 113u && gpio <= 144u) { bankOff = 0x080u; bit = gpio - 113u; }
    else if (gpio >= 145u && gpio <= 170u) { bankOff = 0x100u; bit = gpio - 145u; }
    else if (gpio >= 183u && gpio <= 214u) { bankOff = 0x180u; bit = gpio - 183u; }
    else return -1;
    if (!bank->va) return -1;

    uint32_t sub = bit & 15u;
    uint32_t drOff = bankOff + ((bit < 16u) ? 0x08u : 0x0Cu);
    uint32_t drVal = (1u << (sub + 16u)) | (high ? (1u << sub) : 0u);
    bank->wr32(drOff, drVal);
    uint32_t ddr = bank->rd32(bankOff + 0x04u);
    bank->wr32(bankOff + 0x04u, ddr | (1u << bit));
    return 0;
}

static bool periI2cEnableClk(DijunAudioCtx *e, uint32_t bit)
{
    if (bit >= 32u || !e->periCrg.va) return false;
    uint32_t mask = 1u << bit;
    if ((e->periCrg.rd32(0x018u) & mask) == 0u) e->periCrg.wr32(0x010u, mask);
    if ((e->periCrg.rd32(0x028u) & mask) == 0u) e->periCrg.wr32(0x020u, mask);
    if ((e->periCrg.rd32(0x118u) & mask) == 0u) e->periCrg.wr32(0x110u, mask);
    if ((e->periCrg.rd32(0x128u) & mask) == 0u) e->periCrg.wr32(0x120u, mask);
    IODelay(100);
    uint32_t all = e->periCrg.rd32(0x018u) & e->periCrg.rd32(0x028u) &
                   e->periCrg.rd32(0x118u) & e->periCrg.rd32(0x128u);
    return (all & mask) != 0u;
}

static const MmioWin *i2cBusWin(DijunAudioCtx *e, uint8_t bus)
{
    if (bus == 0u) return &e->i2c0;
    if (bus == 2u) return &e->i2c2;
    return nullptr;
}

static bool dwI2cSetEn(const MmioWin *b, bool en)
{
    b->wr32(0x6Cu, en ? 1u : 0u);
    for (uint32_t i = 0u; i < 400u; ++i) {
        if ((b->rd32(0x9Cu) & 1u) == (en ? 1u : 0u)) return true;
        IODelay(10);
    }
    return false;
}

static bool dwI2cPrepare(const MmioWin *b, uint8_t addr7)
{
    if (!b || !b->va) return false;
    if (b->rd32(0xFCu) != 0x44570140u) return false;
    for (uint32_t i = 0u; i < 2000u; ++i) {
        if ((b->rd32(0x70u) & 0x21u) == 0u) break;
        IODelay(10);
    }
    if (!dwI2cSetEn(b, false)) return false;
    b->wr32(0x30u, 0u);
    b->wr32(0x00u, 0x65u); /* Fast Master 400kHz + Restart + SlaveDis */
    b->wr32(0x1Cu, 0x58u);
    b->wr32(0x20u, 0xA4u);
    b->wr32(0x04u, static_cast<uint32_t>(addr7 & 0x7Fu));
    (void)b->rd32(0x9Cu);
    (void)b->rd32(0x40u);
    if (!dwI2cSetEn(b, true)) return false;
    for (uint32_t i = 0u; i < 64u && b->rd32(0x78u) != 0u; ++i) (void)b->rd32(0x10u);
    return true;
}

static int dwI2cXferRaw(const MmioWin *b, uint8_t addr7,
                        const uint8_t *tx, uint32_t txLen,
                        uint8_t *rx, uint32_t rxLen)
{
    if (!dwI2cPrepare(b, addr7)) return -1;
    bool aborted = false;
    for (uint32_t i = 0u; i < txLen; ++i) {
        uint32_t wait = 0u;
        while ((b->rd32(0x70u) & (1u << 1)) == 0u && wait < 2000u) {
            if (b->rd32(0x34u) & (1u << 6)) { (void)b->rd32(0x54u); aborted = true; break; }
            IODelay(10);
            ++wait;
        }
        if (aborted || wait >= 2000u) { aborted = true; break; }
        uint32_t cmd = static_cast<uint32_t>(tx[i]);
        if (rxLen == 0u && i + 1u == txLen) cmd |= 0x200u;
        b->wr32(0x10u, cmd);
    }

    uint32_t rIss = 0u, rGot = 0u, elapsed = 0u;
    while (!aborted && rGot < rxLen && elapsed < 100000u) {
        if (b->rd32(0x34u) & (1u << 6)) { (void)b->rd32(0x54u); aborted = true; break; }
        while (rIss < rxLen && (rIss - rGot) < 8u) {
            uint32_t cmd = 0x100u;
            if (rIss == 0u) cmd |= 0x400u;
            if (rIss + 1u == rxLen) cmd |= 0x200u;
            b->wr32(0x10u, cmd);
            ++rIss;
        }
        bool got = false;
        while (rGot < rxLen && (b->rd32(0x70u) & (1u << 3))) {
            rx[rGot++] = static_cast<uint8_t>(b->rd32(0x10u) & 0xFFu);
            got = true;
        }
        if (!got && rGot < rxLen) { IODelay(10); elapsed += 10u; }
    }

    bool ok = false;
    if (!aborted && rGot == rxLen) {
        for (uint32_t s = 0u; s < 2500u; ++s) {
            uint32_t raw = b->rd32(0x34u);
            if (raw & (1u << 6)) { (void)b->rd32(0x54u); break; }
            uint32_t st = b->rd32(0x70u);
            if ((raw & (1u << 9)) && (st & (1u << 5)) == 0u) { ok = true; break; }
            IODelay(10);
        }
    }
    (void)b->rd32(0x40u);
    (void)dwI2cSetEn(b, false);
    return ok ? 0 : -1;
}

static bool dijunAddrAllowed(uint8_t bus, uint8_t addr7)
{
    /* HARD IRON LAW: NEVER touch I2C0 @ 0x43 (CS40L26A linear motor) or I2C2 @ 0x75 (buckboost2)! */
    if (bus == 0u && (addr7 == 0x40u || addr7 == 0x42u)) return true;
    if (bus == 2u && addr7 == O1AUD_I2C_ADDR_CS47L92) return true;
    return false;
}

/* Silicon-exact CS47L92 Madera I2C: 32-bit BE register address + 16-bit BE data (madera-i2c.c) */
static bool cs47l92Read16(DijunAudioCtx *e, uint32_t reg32, uint16_t *outVal)
{
    if (!e || !e->i2c2.va || !outVal) return false;
    if (!dijunAddrAllowed(2u, O1AUD_I2C_ADDR_CS47L92)) return false;
    uint8_t tx[4] = {
        static_cast<uint8_t>(reg32 >> 24), static_cast<uint8_t>(reg32 >> 16),
        static_cast<uint8_t>(reg32 >> 8),  static_cast<uint8_t>(reg32 & 0xFFu)
    };
    uint8_t rx[2] = {};
    if (dwI2cXferRaw(&e->i2c2, O1AUD_I2C_ADDR_CS47L92, tx, 4u, rx, 2u) != 0) return false;
    *outVal = static_cast<uint16_t>((static_cast<uint16_t>(rx[0]) << 8) | rx[1]);
    return true;
}

static bool cs47l92Write16(DijunAudioCtx *e, uint32_t reg32, uint16_t val16)
{
    if (!e || !e->i2c2.va) return false;
    if (!dijunAddrAllowed(2u, O1AUD_I2C_ADDR_CS47L92)) return false;
    uint8_t tx[6] = {
        static_cast<uint8_t>(reg32 >> 24), static_cast<uint8_t>(reg32 >> 16),
        static_cast<uint8_t>(reg32 >> 8),  static_cast<uint8_t>(reg32 & 0xFFu),
        static_cast<uint8_t>(val16 >> 8),  static_cast<uint8_t>(val16 & 0xFFu)
    };
    return dwI2cXferRaw(&e->i2c2, O1AUD_I2C_ADDR_CS47L92, tx, 6u, nullptr, 0u) == 0;
}

static bool cs47l92ProbeInit(DijunAudioCtx *e)
{
    uint16_t devId = 0u, revId = 0u;
    if (!cs47l92Read16(e, 0x0000u, &devId)) {
        e->cs47l92Present = false;
        return false;
    }
    (void)cs47l92Read16(e, 0x0001u, &revId);
    e->cs47l92DevId = devId;
    e->cs47l92RevId = revId;
    e->aud.codec_devid = devId;
    e->aud.codec_revid = revId;
    /* CS47L92 silicon ID is 0x6370 (or 0x6371 rev/variant) */
    if (devId != 0x6370u && devId != 0x6371u) {
        e->cs47l92Present = false;
        e->aud.codec_present = 0u;
        return false;
    }
    e->cs47l92Present = true;
    e->aud.codec_present = 1u;
    /* Apply official Cirrus CS47L92 RevA silicon errata patch (cs47l92-tables.c) */
    static const struct { uint32_t reg; uint16_t val; } kCs47Patch[] = {
        { 0x03A2u, 0x2C29u }, { 0x03A3u, 0x0E00u }, { 0x0281u, 0x0000u }, { 0x0282u, 0x0000u },
        { 0x04EAu, 0x0100u }, { 0x022Bu, 0x0000u }, { 0x04A0u, 0x0080u }, { 0x04A1u, 0x0000u },
        { 0x04A2u, 0x0000u }, { 0x180Bu, 0x033Fu }, { 0x190Bu, 0x033Fu }, { 0x0442u, 0x0304u },
        { 0x034Cu, 0x0003u }, { 0x0124u, 0x0C49u }, { 0x0120u, 0x0345u }, { 0x0120u, 0x0305u },
        { 0x04FAu, 0x5064u }, { 0x1300u, 0x050Eu }, { 0x1302u, 0x0101u },
        { 0x1380u, 0x02E0u }, { 0x1381u, 0xF942u }, { 0x1382u, 0x04CEu }, { 0x1383u, 0xFF06u },
        { 0x1390u, 0x0304u }, { 0x1391u, 0xF8FFu }, { 0x1392u, 0x04F3u }, { 0x1393u, 0xFF00u },
        { 0x13A0u, 0x02E0u }, { 0x13A1u, 0xF942u }, { 0x13A2u, 0x04CEu }, { 0x13A3u, 0xFF06u },
        { 0x13B0u, 0x0304u }, { 0x13B1u, 0xF8FFu }, { 0x13B2u, 0x04F3u }, { 0x13B3u, 0xFF00u },
        { 0x0412u, 0x0005u }, { 0x041Au, 0x0005u }, { 0x0422u, 0x0005u },
    };
    for (unsigned i = 0u; i < sizeof(kCs47Patch) / sizeof(kCs47Patch[0]); ++i) {
        (void)cs47l92Write16(e, kCs47Patch[i].reg, kCs47Patch[i].val);
    }

    /* CRITICAL (pinctrl-cs47l92.c + dijun_live.dts aif1-pins):
     * CS47L92 AIF1 pins are zero-indexed {4, 5, 6, 7} (GPIO5..8 @ 0x1708..0x170F), which default
     * to GP_FN=1 (GPIO input) at POR! Switch all 4 pins to GP_FN=0 (AIF1) + bias-bus-hold (PU|PD)! */
    for (uint32_t pin = 4u; pin <= 7u; ++pin) {
        uint32_t r1 = 0x1700u + 2u * pin;
        uint32_t r2 = r1 + 1u;
        uint16_t v1 = 0x2001u, v2 = 0xF000u;
        (void)cs47l92Read16(e, r1, &v1);
        (void)cs47l92Read16(e, r2, &v2);
        (void)cs47l92Write16(e, r1, static_cast<uint16_t>(v1 & ~0x03FFu));          /* GP_FN = 0 (AIF1) */
        (void)cs47l92Write16(e, r2, static_cast<uint16_t>(v2 | 0x4000u | 0x2000u)); /* PU|PD = bus-hold */
    }

    /* Put inputs & AIF1 TX into clean muted standby until capture starts */
    (void)cs47l92Write16(e, 0x0519u, 0x0000u); /* AIF1_TX_ENABLES = 0 */
    (void)cs47l92Write16(e, 0x0300u, 0x0000u); /* INPUT_ENABLES = 0 */
    (void)cs47l92Write16(e, 0x021Cu, 0x0000u); /* MIC_BIAS_CTRL_5 = 0 */
    (void)cs47l92Write16(e, 0x021Eu, 0x0000u); /* MIC_BIAS_CTRL_6 = 0 */
    (void)cs47l92Write16(e, 0x0218u, 0x0000u); /* MIC_BIAS_CTRL_1 = 0 */
    (void)cs47l92Write16(e, 0x0219u, 0x0000u); /* MIC_BIAS_CTRL_2 = 0 */
    return true;
}

static void audSmcCpu0(uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3,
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

static int configureI2c2PinmuxFfa()
{
    /* I2C2 (PAD_GPIO_227 SCL, PAD_GPIO_228 SDA) live in TrustZone-secure HSS2 0x810/0x814 (>=0x800).
     * MUST NEVER touch NS MMIO — route strictly through EL3 FF-A xsp1 (0x8001) per XringAudioPinctrlCore.h! */
    uint64_t out[8] = {};
    audSmcCpu0(kFfaVersion32, 0x00010001ULL, 0, 0, 0, 0, 0, 0, out);
    if (static_cast<int32_t>(static_cast<uint32_t>(out[0])) < 0) {
        audSmcCpu0(kFfaVersion32, 0x00010000ULL, 0, 0, 0, 0, 0, 0, out);
        if (static_cast<int32_t>(static_cast<uint32_t>(out[0])) < 0) return -1;
    }
    audSmcCpu0(kFfaIdGet32, 0, 0, 0, 0, 0, 0, 0, out);
    if (static_cast<uint32_t>(out[0]) != static_cast<uint32_t>(kFfaSuccess32)) return -2;
    uint16_t hostId = static_cast<uint16_t>(out[2] & 0xFFFFu);
    uint64_t ids = (static_cast<uint64_t>(hostId) << 16) | static_cast<uint64_t>(kFfaXsp1Id);

    auto ffaCall = [&](uint64_t fid, uint64_t d0, uint64_t d1, uint64_t *retOut, uint64_t *valOut) -> int {
        uint64_t r[8] = {};
        audSmcCpu0(kFfaDirectReq64, ids, 0, fid, d0, d1, 0, 0, r);
        for (unsigned i = 0; i < 64u && static_cast<uint32_t>(r[0]) == static_cast<uint32_t>(kFfaInterrupt32); ++i) {
            audSmcCpu0(kFfaRun32, r[1], 0, 0, 0, 0, 0, 0, r);
        }
        if (r[0] != kFfaDirectResp64) return -3;
        if (retOut) *retOut = r[3];
        if (valOut) *valOut = r[5];
        return 0;
    };

    static const uint32_t kPads[2] = { 227u, 228u };
    for (unsigned i = 0u; i < 2u; ++i) {
        uint64_t ret = 0, cur = 0;
        if (ffaCall(kFfaFidIocFuncGet, kPads[i], 0, &ret, &cur) != 0 || ret != 0) return -10 - static_cast<int>(i);
        uint32_t nextFunc = (static_cast<uint32_t>(cur) & ~0x7u) | 1u; /* func=1 I2C2 */
        if (ffaCall(kFfaFidIocFuncSet, kPads[i], nextFunc, &ret, nullptr) != 0 || ret != 0) return -20 - static_cast<int>(i);

        if (ffaCall(kFfaFidIocCfgGet, kPads[i], 0, &ret, &cur) != 0 || ret != 0) return -30 - static_cast<int>(i);
        uint32_t nextCfg = (static_cast<uint32_t>(cur) & ~0xFCu) | (4u << 4); /* pull=none (0), ds=4 */
        if (ffaCall(kFfaFidIocCfgSet, kPads[i], nextCfg, &ret, nullptr) != 0 || ret != 0) return -40 - static_cast<int>(i);
    }
    return 0;
}

static bool cs47l92TryLockFll1(DijunAudioCtx *e, uint16_t srcCode, uint16_t nVal,
                               uint16_t fbdiv, uint16_t gains, uint16_t ctrl11)
{
    (void)cs47l92Write16(e, 0x0171u, 0x0004u); /* FLL1_CONTROL_1: HOLD=1, ENA=0 */
    (void)cs47l92Write16(e, 0x0172u, nVal & 0x03FFu); /* FLL1_CONTROL_2: N, CTRL_UPD=0 */
    (void)cs47l92Write16(e, 0x0173u, 0x0000u); /* FLL1_CONTROL_3: THETA=0 */
    (void)cs47l92Write16(e, 0x0174u, 0x0001u); /* FLL1_CONTROL_4: LAMBDA=1 */
    (void)cs47l92Write16(e, 0x0175u, fbdiv & 0x03FFu); /* FLL1_CONTROL_5: FB_DIV */
    (void)cs47l92Write16(e, 0x0176u, 0x0000u); /* FLL1_CONTROL_6: REFCLK_DIV=0 */
    (void)cs47l92Write16(e, 0x0178u, gains);   /* FLL1_GAIN */
    (void)cs47l92Write16(e, 0x017Au, 0x1000u); /* FLL1_CONTROL_10: PHASEDET_ENA=1, HP=0 */
    (void)cs47l92Write16(e, 0x017Bu, ctrl11);  /* FLL1_CONTROL_11: LOCKDET_THR | LOCKDET=1 */
    const uint16_t srcShift = static_cast<uint16_t>((srcCode & 0xFu) << 12);
    (void)cs47l92Write16(e, 0x0171u, static_cast<uint16_t>(srcShift | 0x0005u)); /* SRC | HOLD=1 | ENA=1 */
    (void)cs47l92Write16(e, 0x0172u, static_cast<uint16_t>(0x8000u | (nVal & 0x03FFu))); /* CTRL_UPD=1 | N */
    (void)cs47l92Write16(e, 0x0171u, static_cast<uint16_t>(srcShift | 0x0001u)); /* SRC | HOLD=0 | ENA=1 */

    for (uint32_t t = 0u; t < 20u; ++t) {
        uint16_t irq2 = 0u;
        if (cs47l92Read16(e, 0x1881u, &irq2)) {
            e->cs47l92RawSt2 = irq2;
            if ((irq2 & 0x0100u) != 0u) {
                e->cs47l92FllSrc = srcCode;
                return true;
            }
        }
        IOSleep(2);
    }
    return false;
}

static bool cs47l92StartCapture(DijunAudioCtx *e, bool *outFllLocked)
{
    if (outFllLocked) *outFllLocked = false;
    if (!e || !e->cs47l92Present) return false;

    /* 1. Lock CS47L92 FLL1HJ -> SYSCLK = 98.304 MHz (madera_fllhj_set_refclk halves fout -> 49.152 MHz!):
     *    First try AIF1 LRCLK (48 kHz, src=0xC): N=256 (0x100), fbdiv=4 (48k*4*256 = 49.152MHz), gains=0x23F0, thr=2.
     *    Fallback to MCLK1 (12.288 MHz, src=0x0): N=4, fbdiv=1 (12.288M*1*4 = 49.152MHz), gains=0x00F0, thr=8. */
    bool locked = cs47l92TryLockFll1(e, 0xCu, 256u, 4u, 0x23F0u, 0x0005u);
    if (!locked) {
        locked = cs47l92TryLockFll1(e, 0x0u, 4u, 1u, 0x00F0u, 0x0011u);
    }
    if (outFllLocked) *outFllLocked = locked;

    /* 2. Enable SYSCLK = 98.304 MHz (freq=4) from FLL1 (src=4) + SAMPLE_RATE_1 = 48 kHz (3) */
    (void)cs47l92Write16(e, 0x0101u, 0x0444u); /* SYSTEM_CLOCK_1: 98.304MHz | ENA | FLL1 */
    (void)cs47l92Write16(e, 0x0102u, 0x0003u); /* SAMPLE_RATE_1: 48000 Hz */

    /* 3. Configure AIF1 Slave 4-channel TDM (DSP_MODE_A, WL=16, SLOT_LEN=32, BCLK=6.144MHz, BCPF=128) */
    (void)cs47l92Write16(e, 0x0519u, 0x0000u); /* Disable AIF1 TX while configuring */
    (void)cs47l92Write16(e, 0x0500u, 0x000Fu); /* AIF1_BCLK_CTRL: Slave, BCLK_FREQ=15 (6.144 MHz) */
    (void)cs47l92Write16(e, 0x0501u, 0x0000u); /* AIF1_TX_PIN_CTRL: Slave LRCLK, TX active */
    (void)cs47l92Write16(e, 0x0503u, 0x0000u); /* AIF1_RATE_CTRL: SAMPLE_RATE_1 (48 kHz) */
    (void)cs47l92Write16(e, 0x0504u, 0x0000u); /* AIF1_FORMAT: MADERA_FMT_DSP_MODE_A (0) */
    (void)cs47l92Write16(e, 0x0506u, 0x0080u); /* AIF1_RX_BCLK_RATE: 128 BCLK/frame (6.144M / 48k) */
    (void)cs47l92Write16(e, 0x0507u, 0x1020u); /* AIF1_FRAME_CTRL_1: TX_WL=16 | SLOT_LEN=32 */
    (void)cs47l92Write16(e, 0x0508u, 0x1020u); /* AIF1_FRAME_CTRL_2: RX_WL=16 | SLOT_LEN=32 */
    (void)cs47l92Write16(e, 0x0509u, 0x0000u); /* AIF1TX1 -> slot 0 */
    (void)cs47l92Write16(e, 0x050Au, 0x0001u); /* AIF1TX2 -> slot 1 */
    (void)cs47l92Write16(e, 0x050Bu, 0x0002u); /* AIF1TX3 -> slot 2 */
    (void)cs47l92Write16(e, 0x050Cu, 0x0003u); /* AIF1TX4 -> slot 3 */

    /* 4. Power MICVDD charge pump + MICBIAS1 (2.8V, 1A..1D) + MICBIAS2 (1.8V, 2A..2B) per dijun DTS */
    (void)cs47l92Write16(e, 0x0200u, 0x0001u); /* MIC_CHARGE_PUMP_1: CPMIC_ENA=1 */
    (void)cs47l92Write16(e, 0x0218u, 0x01A5u); /* MIC_BIAS_CTRL_1: 2.8V (0xD<<5) | DISCH | ENA */
    (void)cs47l92Write16(e, 0x0219u, 0x0065u); /* MIC_BIAS_CTRL_2: 1.8V (0x3<<5) | DISCH | ENA */
    (void)cs47l92Write16(e, 0x021Cu, 0x1111u); /* MIC_BIAS_CTRL_5: MICB1A/B/C/D_ENA */
    (void)cs47l92Write16(e, 0x021Eu, 0x0011u); /* MIC_BIAS_CTRL_6: MICB2A/B_ENA */
    IOSleep(15);

    /* 5. Configure Analog MEMS Inputs IN1L/IN1R/IN2L/IN2R (+20 dB PGA) & route mixers BEFORE enable */
    (void)cs47l92Write16(e, 0x0310u, 0x0050u); /* IN1L_CONTROL: Analog, PGA=+20dB (0x28<<1) */
    (void)cs47l92Write16(e, 0x0314u, 0x0050u); /* IN1R_CONTROL */
    (void)cs47l92Write16(e, 0x0318u, 0x0050u); /* IN2L_CONTROL */
    (void)cs47l92Write16(e, 0x031Cu, 0x0050u); /* IN2R_CONTROL */
    (void)cs47l92Write16(e, 0x0311u, 0x0180u); /* ADC_DIG_VOL_1L: muted during PMU */
    (void)cs47l92Write16(e, 0x0315u, 0x0180u);
    (void)cs47l92Write16(e, 0x0319u, 0x0180u);
    (void)cs47l92Write16(e, 0x031Du, 0x0180u);

    /* 6. Route IN1L/1R/2L/2R -> AIF1TX1..4 mixers (0x0700..0x0719, 0 dB = 0x80) & enable */
    (void)cs47l92Write16(e, 0x0700u, 0x0010u); (void)cs47l92Write16(e, 0x0701u, 0x0080u);
    (void)cs47l92Write16(e, 0x0708u, 0x0011u); (void)cs47l92Write16(e, 0x0709u, 0x0080u);
    (void)cs47l92Write16(e, 0x0710u, 0x0012u); (void)cs47l92Write16(e, 0x0711u, 0x0080u);
    (void)cs47l92Write16(e, 0x0718u, 0x0013u); (void)cs47l92Write16(e, 0x0719u, 0x0080u);
    (void)cs47l92Write16(e, 0x0300u, 0x000Fu); /* INPUT_ENABLES: IN1R|IN1L|IN2R|IN2L */
    (void)cs47l92Write16(e, 0x0519u, 0x000Fu); /* AIF1_TX_ENABLES: TX1..TX4 */
    IOSleep(15);

    /* 7. Exact madera_in_ev() POST_PMU sequence: unmute AFTER INPUT_ENABLES, wait 2ms, then latch IN_VU! */
    (void)cs47l92Write16(e, 0x0311u, 0x0080u); /* MUTE=0, 0 dB */
    (void)cs47l92Write16(e, 0x0315u, 0x0080u);
    (void)cs47l92Write16(e, 0x0319u, 0x0080u);
    (void)cs47l92Write16(e, 0x031Du, 0x0080u);
    IOSleep(3);
    (void)cs47l92Write16(e, 0x0311u, 0x0280u); /* IN_VU=1 | MUTE=0 | 0 dB */
    (void)cs47l92Write16(e, 0x0315u, 0x0280u);
    (void)cs47l92Write16(e, 0x0319u, 0x0280u);
    (void)cs47l92Write16(e, 0x031Du, 0x0280u);

    /* Readback live status registers for diagnostics (gp5 = 0x1708 AIF1 pin 0 should be 0x2000!) */
    (void)cs47l92Read16(e, 0x0301u, &e->cs47l92InSts);
    (void)cs47l92Read16(e, 0x0311u, &e->cs47l92Vol1L);
    (void)cs47l92Read16(e, 0x0101u, &e->cs47l92SysClk);
    (void)cs47l92Read16(e, 0x1708u, &e->cs47l92Gpio1);
    return true;
}

static void cs47l92StopCapture(DijunAudioCtx *e)
{
    if (!e || !e->cs47l92Present) return;
    (void)cs47l92Write16(e, 0x0519u, 0x0000u); /* AIF1_TX_ENABLES = 0 */
    (void)cs47l92Write16(e, 0x0300u, 0x0000u); /* INPUT_ENABLES = 0 */
    (void)cs47l92Write16(e, 0x021Cu, 0x0000u); /* MICB1A..D off */
    (void)cs47l92Write16(e, 0x021Eu, 0x0000u); /* MICB2A..B off */
    (void)cs47l92Write16(e, 0x0218u, 0x0000u); /* MICBIAS1 off */
    (void)cs47l92Write16(e, 0x0219u, 0x0000u); /* MICBIAS2 off */
    (void)cs47l92Write16(e, 0x0200u, 0x0000u); /* CPMIC off */
    (void)cs47l92Write16(e, 0x0101u, 0x0404u); /* SYSCLK_ENA = 0 */
    (void)cs47l92Write16(e, 0x017Bu, 0x0000u); /* LOCKDET = 0 */
    (void)cs47l92Write16(e, 0x0171u, 0x0004u); /* FLL1 ENA = 0, HOLD = 1 */
}

static int i2cRd32BeImpl(void *ctx, uint8_t bus, uint8_t addr7, uint32_t reg32, uint32_t *out)
{
    auto *e = static_cast<DijunAudioCtx *>(ctx);
    if (!dijunAddrAllowed(bus, addr7) || !o1aud_i2c_target_is_allowed(e->aud.target_id, bus, addr7)) return -1;
    const MmioWin *b = i2cBusWin(e, bus);
    if (!b || !b->va || !out) return -1;
    uint8_t tx[4] = {
        static_cast<uint8_t>(reg32 >> 24), static_cast<uint8_t>(reg32 >> 16),
        static_cast<uint8_t>(reg32 >> 8),  static_cast<uint8_t>(reg32 & 0xFFu)
    };
    uint8_t rx[4] = {};
    if (dwI2cXferRaw(b, addr7, tx, 4u, rx, 4u) != 0) return -1;
    *out = (static_cast<uint32_t>(rx[0]) << 24) | (static_cast<uint32_t>(rx[1]) << 16) |
           (static_cast<uint32_t>(rx[2]) << 8)  | static_cast<uint32_t>(rx[3]);
    return 0;
}

static int i2cWr32BeImpl(void *ctx, uint8_t bus, uint8_t addr7, uint32_t reg32, uint32_t val)
{
    auto *e = static_cast<DijunAudioCtx *>(ctx);
    if (!dijunAddrAllowed(bus, addr7) || !o1aud_i2c_target_is_allowed(e->aud.target_id, bus, addr7)) return -1;
    const MmioWin *b = i2cBusWin(e, bus);
    if (!b || !b->va) return -1;
    uint8_t tx[8] = {
        static_cast<uint8_t>(reg32 >> 24), static_cast<uint8_t>(reg32 >> 16),
        static_cast<uint8_t>(reg32 >> 8),  static_cast<uint8_t>(reg32 & 0xFFu),
        static_cast<uint8_t>(val >> 24),   static_cast<uint8_t>(val >> 16),
        static_cast<uint8_t>(val >> 8),    static_cast<uint8_t>(val & 0xFFu)
    };
    return dwI2cXferRaw(b, addr7, tx, 8u, nullptr, 0u);
}

static int i2cRdBlkImpl(void *ctx, uint8_t bus, uint8_t addr7, uint32_t reg32, uint8_t *out, uint32_t len)
{
    auto *e = static_cast<DijunAudioCtx *>(ctx);
    if (!dijunAddrAllowed(bus, addr7) || !o1aud_i2c_target_is_allowed(e->aud.target_id, bus, addr7)) return -1;
    const MmioWin *b = i2cBusWin(e, bus);
    if (!b || !b->va || !out || len == 0u || len > O1HALO_I2C_BURST_MAX) return -1;
    uint8_t tx[4] = {
        static_cast<uint8_t>(reg32 >> 24), static_cast<uint8_t>(reg32 >> 16),
        static_cast<uint8_t>(reg32 >> 8),  static_cast<uint8_t>(reg32 & 0xFFu)
    };
    return dwI2cXferRaw(b, addr7, tx, 4u, out, len);
}

static int i2cWrBlkImpl(void *ctx, uint8_t bus, uint8_t addr7, uint32_t reg32, const uint8_t *data, uint32_t len)
{
    auto *e = static_cast<DijunAudioCtx *>(ctx);
    if (!dijunAddrAllowed(bus, addr7) || !o1aud_i2c_target_is_allowed(e->aud.target_id, bus, addr7)) return -1;
    const MmioWin *b = i2cBusWin(e, bus);
    if (!b || !b->va || !data || len == 0u || len > O1HALO_I2C_BURST_MAX) return -1;
    uint8_t tx[4u + O1HALO_I2C_BURST_MAX];
    tx[0] = static_cast<uint8_t>(reg32 >> 24);
    tx[1] = static_cast<uint8_t>(reg32 >> 16);
    tx[2] = static_cast<uint8_t>(reg32 >> 8);
    tx[3] = static_cast<uint8_t>(reg32 & 0xFFu);
    memcpy(tx + 4u, data, len);
    return dwI2cXferRaw(b, addr7, tx, 4u + len, nullptr, 0u);
}

static O1AudOps makeOps(DijunAudioCtx *e)
{
    O1AudOps ops = {};
    ops.ctx         = e;
    ops.i2c_rd32_be = i2cRd32BeImpl;
    ops.i2c_wr32_be = i2cWr32BeImpl;
    ops.i2c_rd_blk  = i2cRdBlkImpl;
    ops.i2c_wr_blk  = i2cWrBlkImpl;
    ops.gpio_set    = gpioSetImpl;
    ops.delay_us    = delayUsImpl;
    return ops;
}

static bool enableMldo8Va()
{
    /* dijun VA-supply is PMIC MLDO8 (0x0A1C..0x0A1F, 1800 mV) via serialized SPMI Ch1 */
    int rc0 = jinghu_spmi_ch1_write8(O1AUD_PMIC_MLDO8_SW_VSET, O1AUD_PMIC_MLDO8_VSET_1800MV);
    int rc1 = jinghu_spmi_ch1_write8(O1AUD_PMIC_MLDO8_LP_REG, 0x00u);
    int rc2 = jinghu_spmi_ch1_write8(O1AUD_PMIC_MLDO8_PWR_REG, 0x01u);
    IOSleep(2);
    uint8_t pwrRb = 0u, vsetRb = 0u;
    int rc3 = jinghu_spmi_ch1_read8(O1AUD_PMIC_MLDO8_PWR_REG, &pwrRb);
    int rc4 = jinghu_spmi_ch1_read8(O1AUD_PMIC_MLDO8_VR_VSET, &vsetRb);
    bool ok = (rc0 == 0 && rc1 == 0 && rc2 == 0 && rc3 == 0 && rc4 == 0 && (pwrRb & 0x80u) != 0u);
    printf("[DIJUN_AUD] PMIC MLDO8 (1.8V VA) ok=%u pwr=0x%02x vset=0x%02x rc=(%d,%d,%d,%d,%d)\n",
           ok ? 1u : 0u, pwrRb, vsetRb, rc0, rc1, rc2, rc3, rc4);
    return ok;
}

static void loadAllHaloDsp(DijunAudioCtx *e)
{
    O1AudOps ops = makeOps(e);
    const uint8_t *bin1Ptr[2] = { dijun_fw_b_bin,   dijun_fw_t_bin };
    const uint32_t bin1Len[2] = { dijun_fw_b_bin_sz, dijun_fw_t_bin_sz };
    const uint8_t *bin2Ptr[2] = { dijun_fw_b_delta,   dijun_fw_t_delta };
    const uint32_t bin2Len[2] = { dijun_fw_b_delta_sz, dijun_fw_t_delta_sz };

    e->aud.pa_dsp_mask = 0u;
    for (uint32_t i = 0u; i < 2u && i < e->aud.pa_count; ++i) {
        if (!e->aud.pa[i].present) continue;
        O1AudStatus drc = dijun_halo_boot_one_pa(
            &ops, &e->aud, i,
            dijun_fw_cs35l43_wmfw, dijun_fw_cs35l43_wmfw_sz,
            bin1Ptr[i], bin1Len[i],
            bin2Ptr[i], bin2Len[i],
            0u /* dijun has no factory cal_r; keep -3.0 dB headroom */,
            &e->haloDsp[i]);
        printf("[DIJUN_AUD] HALO[%u:%s] rc=%d run=%u hst=%u cspl=%u blks=%u\n",
               i, e->aud.pa[i].label, static_cast<int>(drc),
               e->haloDsp[i].running, e->haloDsp[i].halo_state,
               e->haloDsp[i].cspl_state, e->haloDsp[i].blocks_written);
    }
    jinghu_audio_dsp_mask = e->aud.pa_dsp_mask;
    printf("[DIJUN_AUD] HALO_DSP complete: pa_mask=0x%02x dsp_mask=0x%02x\n",
           e->aud.pa_present_mask, e->aud.pa_dsp_mask);
}

static int adspVotePower(DijunAudioCtx *e, bool on)
{
    if (!e->voteMng.va) return -1;
    const uint32_t bit = 1u << O1AUD_VOTE_ASP_ARB;
    for (uint32_t t = 0u; t < 200u; ++t) {
        if ((e->voteMng.rd32(O1AUD_VOTE_M1_ACK) & bit) != 0u) break;
        IOSleep(1);
    }
    e->voteMng.wr32(O1AUD_VOTE_M1_MSG_ARB2 + 0x0u, O1AUD_VOTE_ASP_REG_ID);
    e->voteMng.wr32(O1AUD_VOTE_M1_MSG_ARB2 + 0x4u, on ? 1u : 0u);
    e->voteMng.wr32(O1AUD_VOTE_M1_MSG_ARB2 + 0x8u, 0xFFu);
    e->voteMng.wr32(O1AUD_VOTE_M1_MSG_ARB2 + 0xCu, 0u);
    e->voteMng.wr32(O1AUD_VOTE_M1_EN, bit);
    bool acked = false;
    for (uint32_t t = 0u; t < 500u; ++t) {
        if ((e->voteMng.rd32(O1AUD_VOTE_M1_ACK) & bit) != 0u) { acked = true; break; }
        IOSleep(1);
    }
    if (!acked) return -3;
    e->adspVoteRc = e->voteMng.rd32(O1AUD_VOTE_M1_MSG_ARB2 + 0x8u);
    return (e->adspVoteRc == 0u) ? 0 : -4;
}

static int adspCopyImage()
{
    constexpr uint32_t kChunk = 0x100000u;
    for (uint32_t off = 0u; off < O1AUD_ADSP_IMG_SIZE; off += kChunk) {
        OSSharedPtr<IOMemoryDescriptor> sDesc(
            IOMemoryDescriptor::withPhysicalAddress(O1AUD_PA_ADSP_IMG + off, kChunk, kIODirectionIn), OSNoRetain);
        OSSharedPtr<IOMemoryDescriptor> dDesc(
            IOMemoryDescriptor::withPhysicalAddress(O1AUD_PA_ADSP_RUN + off, kChunk, kIODirectionOut), OSNoRetain);
        if (!sDesc || !dDesc) return -1;
        IOMemoryMap *sMap = sDesc->map(kIOMapAnywhere | kIOMapWriteCombineCache);
        IOMemoryMap *dMap = dDesc->map(kIOMapAnywhere | kIOMapWriteCombineCache);
        if (!sMap || !dMap) {
            if (sMap) sMap->release();
            if (dMap) dMap->release();
            return -2;
        }
        const volatile uint64_t *src = reinterpret_cast<const volatile uint64_t *>(sMap->getVirtualAddress());
        volatile uint64_t *dst       = reinterpret_cast<volatile uint64_t *>(dMap->getVirtualAddress());
        for (uint32_t i = 0u; i < kChunk / 8u; ++i) dst[i] = src[i];
        __asm__ volatile("dsb sy" ::: "memory");
        dMap->release();
        sMap->release();
    }
    return 0;
}

static int adspBoot(DijunAudioCtx *e)
{
    if (e->adspBooted) return 0;
    if (!e->voteMng.va || !e->lpisActrl.va || !e->ipc.va || !e->adspMbx.va || !e->adspDma.va) return -1;

    uint32_t magic = 0u;
    {
        OSSharedPtr<IOMemoryDescriptor> hDesc(
            IOMemoryDescriptor::withPhysicalAddress(O1AUD_PA_ADSP_IMG, 0x1000u, kIODirectionIn), OSNoRetain);
        if (hDesc) {
            IOMemoryMap *hMap = hDesc->map(kIOMapAnywhere | kIOMapInhibitCache);
            if (hMap) {
                magic = *reinterpret_cast<const volatile uint32_t *>(hMap->getVirtualAddress());
                __asm__ volatile("dsb ld" ::: "memory");
                hMap->release();
            }
        }
    }
    e->aud.adsp_shmem_magic = magic;
    if (magic == 0u || magic == 0xFFFFFFFFu) {
        printf("[DIJUN_AUD] ADSP boot aborted: no preloaded image @ 0x41680000 (magic=0x%08x)\n", magic);
        return -2;
    }

    uint32_t curSt = e->lpisActrl.rd32(O1AUD_LPIS_AUDSYS_PWR_STATE);
    if (curSt != 1u && curSt != 2u) {
        if (adspCopyImage() != 0) return -3;
        o1aud_mbx_init(e->adspMbx.va, static_cast<uint32_t>(O1AUD_PA_ADSP_MBX));
    }
    e->lpisActrl.wr32(O1AUD_LPIS_ACPU2ADSP_IRQ_LOCK, 1u);
    if (curSt == 3u) {
        for (uint32_t t = 0u; t < 500u; ++t) {
            if (e->lpisActrl.rd32(O1AUD_LPIS_AUDSYS_PD_DONE) == 0u) break;
            IOSleep(1);
        }
    }
    if (curSt != 1u && curSt != 2u) {
        int vrc = adspVotePower(e, true);
        if (vrc != 0) {
            printf("[DIJUN_AUD] ADSP vote_mng failed rc=%d ack=0x%x\n", vrc, e->adspVoteRc);
            return -4;
        }
    }

    uint32_t pwrSt = e->lpisActrl.rd32(O1AUD_LPIS_AUDSYS_PWR_STATE);
    for (uint32_t t = 0u; t < 1000u && pwrSt != 1u && pwrSt != 2u; ++t) {
        IOSleep(1);
        pwrSt = e->lpisActrl.rd32(O1AUD_LPIS_AUDSYS_PWR_STATE);
    }
    e->adspBooted = (pwrSt == 1u || pwrSt == 2u) ? 1u : 0u;
    printf("[DIJUN_AUD] ADSP boot magic=0x%08x prev_st=%u pwr_st=%u vote_rc=%u booted=%u\n",
           magic, curSt, pwrSt, e->adspVoteRc, e->adspBooted);
    return e->adspBooted ? 0 : -5;
}

static int ipcSendAdsp(DijunAudioCtx *e, const O1AudAdspMsg *msg, uint32_t len)
{
    if (!e->ipc.va || !e->adspMbx.va || !msg) return -1;
    if (o1aud_mbx_put(e->adspMbx.va, msg, len) != 0) return -2;

    const uint32_t m = O1AUD_IPC_TX_MBOX;
    const uint32_t srcMask = 1u << O1AUD_IPC_SRC_CHN;
    const uint32_t dstMask = 1u << O1AUD_IPC_DST_CHN;
    const uint32_t base = m * 0x40u;

    for (uint32_t t = 0u; t < 200u; ++t) {
        if (e->ipc.rd32(base + 0x00u) == 0u) break;
        IODelay(500);
    }
    bool gotSrc = false;
    for (uint32_t t = 0u; t < 10u; ++t) {
        e->ipc.wr32(base + 0x00u, srcMask);
        if (e->ipc.rd32(base + 0x00u) == srcMask) { gotSrc = true; break; }
        IODelay(10);
    }
    if (!gotSrc) return -3;

    e->ipc.wr32(base + 0x10u, 0u);
    e->ipc.wr32(base + 0x04u, dstMask);
    e->ipc.wr32(base + 0x14u, dstMask | srcMask);

    uint32_t copyBytes = (len > 60u) ? 60u : len;
    uint32_t nwords = (copyBytes + 3u) / 4u;
    const uint8_t *raw = reinterpret_cast<const uint8_t *>(msg);
    for (uint32_t w = 0u; w < 15u; ++w) {
        uint32_t val = 0u;
        if (w < nwords) {
            for (uint32_t b = 0u; b < 4u; ++b) {
                uint32_t idx = w * 4u + b;
                if (idx < copyBytes) val |= static_cast<uint32_t>(raw[idx]) << (b * 8u);
            }
        }
        uint32_t drOff = (w < 7u) ? (base + 0x24u + w * 4u)
                                  : (0x0A00u + m * 0x20u + (w - 7u) * 4u);
        e->ipc.wr32(drOff, val);
    }

    e->ipc.wr32(base + 0x20u, 1u);
    bool acked = false;
    for (uint32_t t = 0u; t < 400u; ++t) {
        if ((e->ipc.rd32(base + 0x20u) & 2u) != 0u) { acked = true; break; }
        IODelay(500);
    }
    e->ipc.wr32(base + 0x08u, srcMask);
    e->ipc.wr32(base + 0x20u, 0u);
    e->ipc.wr32(base + 0x00u, 0u);
    e->ipcTxCnt++;
    return acked ? 0 : -4;
}

static int ipcPollRx(DijunAudioCtx *e, O1AudAdspMsg *outMsg)
{
    if (!e->ipc.va || !e->adspMbx.va) return 0;
    const uint32_t rbase = O1AUD_IPC_RX_MBOX * 0x40u;
    const uint32_t srcMask = 1u << O1AUD_IPC_SRC_CHN;
    if (e->ipc.rd32(rbase + 0x20u) == 1u) {
        e->ipc.wr32(rbase + 0x08u, srcMask);
        if (e->ipc.rd32(rbase + 0x10u) == 0u) {
            e->ipc.wr32(rbase + 0x20u, 2u);
        }
    }
    int got = o1aud_mbx_get(e->adspMbx.va, outMsg);
    if (got == 1) {
        e->ipcRxCnt++;
        return 1;
    }
    return 0;
}

static uint64_t udiv128By64(uint64_t hi, uint64_t lo, uint64_t den)
{
    if (den == 0u) return 0u;
    uint64_t q = 0u;
    uint64_t r = hi % den;
    for (int i = 63; i >= 0; --i) {
        uint64_t bit = (lo >> i) & 1u;
        bool carry = (r >> 63) != 0u;
        r = (r << 1) | bit;
        if (carry || r >= den) {
            r -= den;
            q |= (1ULL << i);
        }
    }
    return q;
}

static uint64_t framesNow(const ShengAudioControl *c)
{
    if (!c || !c->ticks_per_frame_q32) return 0u;
    const uint64_t now = mach_absolute_time();
    const uint64_t anchor = c->out_anchor_host;
    if (now <= anchor) return 0u;
    const uint64_t dt = now - anchor;
    return udiv128By64(dt >> 32, dt << 32, c->ticks_per_frame_q32);
}

static bool allocSharedBuffers(DijunAudioCtx *e)
{
    const IOOptionBits shOpts = static_cast<IOOptionBits>(kIODirectionInOut) |
                                static_cast<IOOptionBits>(kIOMemoryKernelUserShared);
    e->ctlDesc = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shOpts, 4096u, 4096u);
    e->outDesc = IOBufferMemoryDescriptor::inTaskWithOptions(
        kernel_task, shOpts, kRingFrames * kChannels * sizeof(int16_t), 4096u);
    e->inDesc  = IOBufferMemoryDescriptor::inTaskWithOptions(
        kernel_task, shOpts, kRingFrames * SHENG_AUDIO_IN_CHANNELS * sizeof(int16_t), 4096u);
    if (!e->ctlDesc || !e->outDesc || !e->inDesc) return false;

    memset(e->ctlDesc->getBytesNoCopy(), 0, e->ctlDesc->getLength());
    memset(e->outDesc->getBytesNoCopy(), 0, e->outDesc->getLength());
    memset(e->inDesc->getBytesNoCopy(),  0, e->inDesc->getLength());

    e->ctl     = static_cast<ShengAudioControl *>(e->ctlDesc->getBytesNoCopy());
    e->outRing = static_cast<int16_t *>(e->outDesc->getBytesNoCopy());
    e->inRing  = static_cast<int16_t *>(e->inDesc->getBytesNoCopy());

    mach_timebase_info_data_t tb = {};
    clock_timebase_info(&tb);
    ShengAudioControl *c = e->ctl;
    c->rate               = kRate;
    c->out_channels       = kChannels;
    c->in_channels        = SHENG_AUDIO_IN_CHANNELS;
    c->period_frames      = kPeriodFrames;
    c->ring_frames        = kRingFrames;
    c->lead_frames        = kLeadFrames;
    c->in_lead_frames     = kLeadFrames;
    c->zero_period_frames = kRingFrames;
    const uint64_t num = 1000000000ULL * static_cast<uint64_t>(tb.denom);
    const uint64_t den = static_cast<uint64_t>(kRate) * static_cast<uint64_t>(tb.numer);
    c->ticks_per_frame_q32 = udiv128By64(num >> 32, num << 32, den);
    c->out_anchor_host    = mach_absolute_time();
    c->in_anchor_host     = c->out_anchor_host;
    c->effects_mode       = 0u;
    c->volume_gain_q24    = (1u << 24);
    c->drift_min          = 0x7FFFFFFF;
    c->drift_max          = -0x7FFFFFFF;
    c->version            = SHENG_AUDIO_VERSION;
    __atomic_store_n(&c->magic, SHENG_AUDIO_MAGIC, __ATOMIC_RELEASE);
    return true;
}

static bool probeHardware(DijunAudioCtx *e)
{
    o1aud_state_init(&e->aud, O1AUDIO_TARGET_ID_DIJUN);
    o1aud_linear_cond_init(&e->cond);

    jinghu_audio_stage = 1u;
    bool mapped =
        e->periCrg.mapDev(O1AUD_PA_PERI_CRG,        0x1000u, 0x800u) &&
        e->periIom.mapDev(O1AUD_PA_PERI_IOM,        0x1000u, 0x800u) &&
        e->lpisIoc.mapDev(O1AUD_PA_LPIS_IOC,        0x1000u, 0x800u) &&
        e->lpisIom.mapDev(O1AUD_PA_LPIS_IOM,        0x1000u, 0x800u) &&
        e->gpioLpis.mapDev(O1AUD_PA_GPIO_LPIS,      0x1000u, 0x1000u) &&
        e->gpioPeri.mapDev(O1AUD_PA_GPIO_PERI,      0x1000u, 0x1000u) &&
        e->i2c0.mapDev(O1AUD_PA_I2C0,               0x1000u, 0x1000u) &&
        e->i2c2.mapDev(O1AUD_PA_I2C2,               0x1000u, 0x1000u) &&
        e->voteMng.mapDev(O1AUD_PA_VOTE_MNG_LPCTRL, 0x1000u, 0x1000u) &&
        e->lpisActrl.mapDev(O1AUD_PA_LPIS_ACTRL,    0x1000u, 0x1000u) &&
        e->ipc.mapDev(O1AUD_PA_PERI_IPC1_NS,        0x1000u, 0x1000u) &&
        e->adspMbx.mapWc(O1AUD_PA_ADSP_MBX,         O1AUD_ADSP_MBX_SIZE) &&
        e->adspDma.mapWc(O1AUD_PA_ADSP_PCM_DMA,     O1AUD_ADSP_PCM_DMA_SIZE) &&
        e->adspCapDma.mapWc(kCapDmaPa,              kCapDmaSize);
    if (!mapped) {
        jinghu_audio_err = -10;
        printf("[DIJUN_AUD] FAIL: MMIO/ADSP mapping failed\n");
        return false;
    }

    jinghu_audio_stage = 2u;
    bool mldo8Ok = enableMldo8Va();
    jinghu_audio_mldo7_ok = mldo8Ok ? 1u : 0u;

    bool clk0 = periI2cEnableClk(e, 0u);
    bool clk2 = periI2cEnableClk(e, 2u);

    /* dijun PRJ-060 safe pinmux (<0x800): I2C0 (116/117), CS47L92_RST (81), RCV_SW (99), LEN0 (109), LEN1 (189).
     * NEVER write GPIO133 (0x870) or GPIO169 (0x83C) IOMUX (TrustZone secure; default GPIO func 0). */
    e->periIom.wr32(O1AUD_PERI_IOM_GPIO116_I2C0, 1u);
    e->periIom.wr32(O1AUD_PERI_IOM_GPIO117_I2C0, 1u);
    e->periIom.wr32(O1AUD_PERI_IOM_GPIO081, 0u);
    e->periIom.wr32(O1AUD_PERI_IOM_GPIO099, 0u);
    e->periIom.wr32(O1AUD_PERI_IOM_GPIO109, 0u);
    e->periIom.wr32(O1AUD_PERI_IOM_GPIO189, 0u);
    e->lpisIom.wr32(kLpisIomCdcClk, 1u); /* PAD_GPIO_060 -> CDC_CLK (12.288 MHz MCLK1) */
    e->lpisIoc.wr32(kLpisIomCdcClk, (e->lpisIoc.rd32(kLpisIomCdcClk) & ~0xFCu) | (4u << 4));
    for (uint32_t i = 0u; i < 4u; ++i) {
        e->lpisIom.wr32(O1AUD_LPIS_IOM_I2S7_BASE + i * 4u, 2u);
        uint32_t i2s9Off = kLpisIomI2s9Base + i * 4u;
        e->lpisIom.wr32(i2s9Off, 2u); /* I2S9 / TDM9 for CS47L92 Mic */
        e->lpisIoc.wr32(i2s9Off, (e->lpisIoc.rd32(i2s9Off) & ~0xFCu) | (4u << 4)); /* pull=NONE, ds=4 */
    }
    /* Configure TrustZone-secure I2C2 pins (PAD_GPIO_227/228) via EL3 FF-A xsp1=0x8001 */
    e->i2c2FfaRc = configureI2c2PinmuxFfa();

    /* Enable SmartPA level shifters (GPIO109/189) + Top speaker RCV switch (GPIO099=HIGH) */
    (void)gpioSetImpl(e, O1AUD_GPIO_JINGHU_LEN0, 1);
    (void)gpioSetImpl(e, O1AUD_GPIO_DIJUN_LEN1,  1);
    (void)gpioSetImpl(e, O1AUD_GPIO_DIJUN_RCV_SW, 1);

    /* Release Bottom (GPIO133), Top (GPIO169), and CS47L92 (GPIO081) resets with spec pulse */
    (void)gpioSetImpl(e, O1AUD_GPIO_DIJUN_PA_B_RST, 0);
    (void)gpioSetImpl(e, O1AUD_GPIO_DIJUN_PA_T_RST, 0);
    (void)gpioSetImpl(e, O1AUD_GPIO_CS47L92_RESET,  0);
    IOSleep(3);
    (void)gpioSetImpl(e, O1AUD_GPIO_DIJUN_PA_B_RST, 1);
    (void)gpioSetImpl(e, O1AUD_GPIO_DIJUN_PA_T_RST, 1);
    (void)gpioSetImpl(e, O1AUD_GPIO_CS47L92_RESET,  1);
    IOSleep(210);

    jinghu_audio_stage = 3u;
    O1AudOps ops = makeOps(e);
    e->aud.pa_present_mask = 0u;
    for (uint32_t i = 0u; i < e->aud.pa_count; ++i) {
        (void)o1aud_smartpa_init_one(&ops, &e->aud, i);
    }
    o1aud_smartpa_mute_all_and_powerdown(&ops, &e->aud);
    jinghu_audio_pa_mask = e->aud.pa_present_mask;

    /* Probe & init CS47L92 Madera Codec @ I2C2 0x1A using exact 16-bit BE I2C (NEVER touches 0x75!) */
    bool cOk = cs47l92ProbeInit(e);
    printf("[DIJUN_AUD] probe clk=(%u,%u) i2c2_ffa=%d pa_mask=0x%02x (B=%06x T=%06x) cs47l92=%u(id=0x%04x rev=0x%04x)\n",
           clk0 ? 1u : 0u, clk2 ? 1u : 0u, e->i2c2FfaRc, e->aud.pa_present_mask,
           e->aud.pa[0].devid & 0xFFFFFFu, e->aud.pa[1].devid & 0xFFFFFFu,
           cOk ? 1u : 0u, e->cs47l92DevId, e->cs47l92RevId);

    /* Boot stock dijun Cirrus Halo DSP firmware + B/T tuning across both CS35L43 PAs */
    loadAllHaloDsp(e);

    jinghu_audio_stage = 4u;
    int arc = adspBoot(e);
    jinghu_audio_adsp_ok = (arc == 0 && e->adspBooted != 0u) ? 1u : 0u;
    if (arc != 0) {
        jinghu_audio_err = arc;
        printf("[DIJUN_AUD] WARN: ADSP boot failed rc=%d\n", arc);
        return false;
    }

    jinghu_audio_stage = 5u;
    return (e->aud.pa_present_mask & 0x03u) != 0u;
}

static uint32_t pullPeriodFromSharedRing(DijunAudioCtx *e, uint64_t periodIdx, int16_t *dst)
{
    const uint64_t framePos = periodIdx * kPeriodFrames;
    const uint32_t at = static_cast<uint32_t>(framePos % kRingFrames);
    const uint32_t head = (kRingFrames - at < kPeriodFrames) ? (kRingFrames - at) : kPeriodFrames;
    const bool muted = (__atomic_load_n(&e->ctl->state, __ATOMIC_ACQUIRE) & kOutMutedBit) != 0u;

    if (muted) {
        memset(dst, 0, kPeriodBytes);
    } else {
        memcpy(dst, e->outRing + at * kChannels, head * kChannels * sizeof(int16_t));
        if (head < kPeriodFrames) {
            memcpy(dst + head * kChannels, e->outRing, (kPeriodFrames - head) * kChannels * sizeof(int16_t));
        }
    }
    memset(e->outRing + at * kChannels, 0, head * kChannels * sizeof(int16_t));
    if (head < kPeriodFrames) {
        memset(e->outRing, 0, (kPeriodFrames - head) * kChannels * sizeof(int16_t));
    }
    __atomic_store_n(&e->ctl->out_consumed, (periodIdx + 1u) * kPeriodFrames, __ATOMIC_RELEASE);
    __atomic_store_n(&e->ctl->out_frames, e->ctl->out_frames + kPeriodFrames, __ATOMIC_RELEASE);

    const uint64_t written = __atomic_load_n(&e->ctl->out_written, __ATOMIC_ACQUIRE);
    if (!muted && written < (periodIdx + 1u) * kPeriodFrames && e->ctl->out_written_host != 0u) {
        e->ctl->out_late = e->ctl->out_late + 1u;
    } else if (!muted && written >= (periodIdx + 1u) * kPeriodFrames) {
        uint32_t zrun = 0u, maxZ = 0u, loud = 0u;
        for (uint32_t f = 0u; f < kPeriodFrames; ++f) {
            bool q = (dst[2u * f] == 0 && dst[2u * f + 1u] == 0);
            zrun = q ? (zrun + 1u) : 0u;
            if (zrun > maxZ) maxZ = zrun;
            if (!q) loud++;
        }
        if (maxZ >= 64u && loud > 0u) {
            e->ctl->out_holes = e->ctl->out_holes + 1u;
        }
    }

    (void)o1aud_condition_wavert_pcm16(&e->cond, dst, kPeriodFrames);

    uint32_t peak = 0u;
    for (uint32_t i = 0u; i < kPeriodFrames * kChannels; ++i) {
        int32_t v = dst[i];
        uint32_t a = static_cast<uint32_t>(v < 0 ? -v : v);
        if (a > peak) peak = a;
    }
    return peak;
}

static inline void copyPeriodToAdspDma(volatile uint8_t *slot, const int16_t *src)
{
    volatile uint64_t *d64 = reinterpret_cast<volatile uint64_t *>(slot);
    const uint64_t *s64 = reinterpret_cast<const uint64_t *>(src);
    constexpr uint32_t kWords = kPeriodBytes / sizeof(uint64_t);
    for (uint32_t i = 0u; i < kWords; ++i) {
        d64[i] = s64[i];
    }
}

static inline uint32_t capSmemReadWOff(const volatile uint8_t *base)
{
    if (!base) return 0u;
    uint32_t v = *reinterpret_cast<const volatile uint32_t *>(base + 4u);
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}

static inline void capSmemWriteROff(volatile uint8_t *base, uint32_t rOff)
{
    if (!base) return;
    __asm__ volatile("dsb st" ::: "memory");
    *reinterpret_cast<volatile uint32_t *>(base + 0u) = rOff;
    __asm__ volatile("dsb sy" ::: "memory");
}

static void buildTdm9MicStartupMsg(O1AudAdspMsg *msg, uint64_t dmaPa,
                                   uint32_t periodBytes, uint16_t periodNum)
{
    volatile uint8_t *p = reinterpret_cast<volatile uint8_t *>(msg);
    for (size_t i = 0u; i < sizeof(*msg); ++i) p[i] = 0u;

    msg->hdr.scene_id   = kAdspSceneNormalRecord;
    msg->hdr.ins_id     = 0u;
    msg->hdr.cmd_id     = O1AUD_ADSP_CMD_SCENE_STARTUP;
    msg->hdr.func_id    = 0u;
    msg->hdr.len        = static_cast<uint16_t>(sizeof(O1AudAdspMsgHdr) + sizeof(O1AudAdspStartupInfo));
    msg->hdr.result     = 0u;
    msg->hdr.msg_source = 0u;

    auto *si = reinterpret_cast<O1AudAdspStartupInfo *>(msg->data);
    si->strm_info.codec_type  = 0u; /* CODEC_NONE (raw PCM) */
    si->strm_info.sample_rate = kRate;
    si->strm_info.channels    = kCapChannels;
    si->strm_info.bit_width   = 16u;

    si->smem.p_addr_head  = static_cast<uint32_t>(dmaPa);
    si->smem.p_addr       = static_cast<uint32_t>(dmaPa + O1AUD_SMEM_HEAD_SIZE);
    si->smem.blk_buf_size = periodBytes;
    si->smem.blk_buf_num  = periodNum;

    /* Matches XringFkAcoreProto.h xring_fk_build_tdm9_mic_startup() byte-for-byte */
    si->port_info.port_id              = kAdspPortBitIis9;
    si->port_info.enable_flag          = 1u;
    si->port_info.dai_info.codec_type  = 2u; /* XRING_FK_DAI_CODEC_OZO */
    si->port_info.dai_info.sample_rate = kRate;
    si->port_info.dai_info.channels    = kCapChannels;
    si->port_info.dai_info.bit_width   = 16u;

    si->port_info.ul_peri_sel.l_i2s_idx    = 9u;
    si->port_info.ul_peri_sel.l_i2s_chn    = 0u;
    si->port_info.ul_peri_sel.r_i2s_idx    = 9u;
    si->port_info.ul_peri_sel.r_i2s_chn    = 1u;
    si->port_info.ul_peri_sel.i2s9_slot    = 0x0Fu;
    si->port_info.ul_peri_sel.ch_map_info0 = 0x00003210u; /* slots 0,1,2,3 -> ch 0,1,2,3 */
    si->port_info.ul_peri_sel.ch_map_info1 = 0u;
}

static void startCaptureSession(DijunAudioCtx *e)
{
    if (!e || e->capActive || !e->inRing || !e->adspCapDma.va) return;

    memset(e->inRing, 0, kRingFrames * SHENG_AUDIO_IN_CHANNELS * sizeof(int16_t));
    for (uint32_t i = 0u; i < O1AUD_SMEM_HEAD_SIZE + kAdspPeriodNum * kCapPeriodBytes; ++i) {
        e->adspCapDma.va[i] = 0u;
    }
    /* Stock fk-acore.c NORMAL_RECORD protocol: host posts free capture buffers via r_off (= put_block_no),
     * and ADSP writes TDM9 PCM whenever (r_off > w_off) then increments w_off & sends ADSP_AUD_CTRL_READ! */
    o1aud_smem_write_head(e->adspCapDma.va, kAdspPeriodNum, 0u, 0u, kCapPeriodBytes);
    __asm__ volatile("dsb sy" ::: "memory");

    /* 1. Start ADSP NORMAL_RECORD on XR_TDM9_TX first so ADSP drives live 48kHz LRCLK + BCLK */
    buildTdm9MicStartupMsg(&e->txMsg, kCapDmaPa, kCapPeriodBytes, kAdspPeriodNum);
    int irc = ipcSendAdsp(e, &e->txMsg, e->txMsg.hdr.len);
    int startupRsp = -1;
    if (irc == 0) {
        for (uint32_t t = 0u; t < 250u && startupRsp < 0; ++t) {
            while (ipcPollRx(e, &e->rxMsg) == 1) {
                if (e->rxMsg.hdr.scene_id == kAdspSceneNormalRecord &&
                    e->rxMsg.hdr.cmd_id == O1AUD_ADSP_CMD_SCENE_STARTUP) {
                    startupRsp = static_cast<int>(e->rxMsg.hdr.result);
                    break;
                }
            }
            if (startupRsp < 0) IOSleep(1);
        }
    }
    int startRc = -1;
    int startRsp = -1;
    if (irc == 0 && startupRsp == 0) {
        o1aud_adsp_build_ctrl_msg(&e->txMsg, kAdspSceneNormalRecord,
                                  O1AUD_ADSP_CMD_AUD_CTRL, O1AUD_ADSP_FUNC_START);
        startRc = ipcSendAdsp(e, &e->txMsg, e->txMsg.hdr.len);
        if (startRc == 0) {
            for (uint32_t t = 0u; t < 40u && startRsp < 0; ++t) {
                while (ipcPollRx(e, &e->rxMsg) == 1) {
                    if (e->rxMsg.hdr.scene_id == kAdspSceneNormalRecord &&
                        e->rxMsg.hdr.cmd_id == O1AUD_ADSP_CMD_AUD_CTRL &&
                        e->rxMsg.hdr.func_id == O1AUD_ADSP_FUNC_START) {
                        startRsp = static_cast<int>(e->rxMsg.hdr.result);
                        break;
                    }
                }
                if (startRsp < 0) IOSleep(1);
            }
        }
    }
    e->capAdspOk = (irc == 0 && startupRsp == 0 && startRc == 0);
    if (e->capAdspOk) {
        IOSleep(5); /* Let ADSP TDM9 LRCLK/BCLK stabilize before locking CS47L92 FLL1 */
    }

    /* 2. Lock CS47L92 FLL1HJ to AIF1 LRCLK (48kHz) or MCLK1 (12.288MHz) -> 98.304MHz & enable analog MEMS */
    bool fllLocked = false;
    bool codecStarted = false;
    if (e->capAdspOk && e->cs47l92Present) {
        codecStarted = cs47l92StartCapture(e, &fllLocked);
    }

    /* 3. Align CoreAudio capture cursor to the shared continuous audio timeline (NEVER reset out_anchor_host!
     *    ShengAudioPlugIn.c reads at mInputTime.mSampleTime == framesNow - in_lead_frames; resetting out_anchor_host
     *    or starting in_written at 0 causes t > in_written -> 100% in_misses silence!) */
    const uint64_t startPos = framesNow(e->ctl);
    __atomic_store_n(&e->ctl->in_written, startPos, __ATOMIC_RELEASE);
    __atomic_store_n(&e->ctl->in_frames,  startPos, __ATOMIC_RELEASE);

    e->capConsumed = 0u;
    e->capPosted = kAdspPeriodNum;
    e->capBlocks = 0u;
    e->capOverruns = 0u;
    e->capRxNotif = 0u;
    e->capRxLog[0] = e->capRxLog[1] = e->capRxLog[2] = e->capRxLog[3] = 0u;
    e->capChPeak[0] = e->capChPeak[1] = e->capChPeak[2] = e->capChPeak[3] = 0u;
    e->capFirstSample[0] = e->capFirstSample[1] = e->capFirstSample[2] = e->capFirstSample[3] = 0;
    e->capHaveSample = false;
    e->capMonoPeak = 0u;
    e->capActive = true;
    __atomic_or_fetch(&e->ctl->state, ShengAudioInputRunning | ShengAudioInputReady, __ATOMIC_ACQ_REL);
    __atomic_fetch_add(&jinghu_audio_mic_starts, 1u, __ATOMIC_RELAXED);

    printf("[DIJUN_AUD] MIC START #%u (adsp=%u irc=%d rsp=%d srsp=%d ffa=%d cs47=%u(id=0x%04x) fll=%u(src=0x%x st2=0x%04x) in_sts=0x%04x v1l=0x%04x sys=0x%04x gp5=0x%04x TDM9_TX)\n",
           jinghu_audio_mic_starts, e->capAdspOk ? 1u : 0u, irc, startupRsp, startRsp, e->i2c2FfaRc,
           codecStarted ? 1u : 0u, e->cs47l92DevId, fllLocked ? 1u : 0u, e->cs47l92FllSrc, e->cs47l92RawSt2,
           e->cs47l92InSts, e->cs47l92Vol1L, e->cs47l92SysClk, e->cs47l92Gpio1);
}

static void pushMonoCaptureFrames(DijunAudioCtx *e, const int16_t *mono, uint32_t nframes)
{
    uint64_t w = __atomic_load_n(&e->ctl->in_written, __ATOMIC_RELAXED);
    for (uint32_t f = 0u; f < nframes; ++f) {
        e->inRing[static_cast<uint32_t>((w + f) % kRingFrames)] = mono ? mono[f] : 0;
    }
    __asm__ volatile("dmb ishst" ::: "memory");
    __atomic_store_n(&e->ctl->in_written, w + nframes, __ATOMIC_RELEASE);
    __atomic_store_n(&e->ctl->in_frames,  w + nframes, __ATOMIC_RELEASE);
}

static void tickCaptureSession(DijunAudioCtx *e)
{
    if (!e || !e->capActive) return;

    if (e->capAdspOk && e->adspCapDma.va) {
        uint32_t wOff = capSmemReadWOff(e->adspCapDma.va);
        uint32_t avail = static_cast<uint32_t>(wOff - e->capConsumed);
        if (avail > kAdspPeriodNum) {
            e->capOverruns += (avail - kAdspPeriodNum);
            e->capConsumed = wOff - kAdspPeriodNum;
            avail = kAdspPeriodNum;
        }
        while (avail > 0u) {
            const uint32_t slotIdx = e->capConsumed % kAdspPeriodNum;
            const volatile int16_t *src4 = reinterpret_cast<const volatile int16_t *>(
                e->adspCapDma.va + O1AUD_SMEM_HEAD_SIZE + slotIdx * kCapPeriodBytes);
            if (!e->capHaveSample) {
                e->capFirstSample[0] = src4[0];
                e->capFirstSample[1] = src4[1];
                e->capFirstSample[2] = src4[2];
                e->capFirstSample[3] = src4[3];
                e->capHaveSample = true;
            }
            for (uint32_t f = 0u; f < kPeriodFrames; ++f) {
                int32_t s0 = src4[f * 4u + 0u];
                int32_t s1 = src4[f * 4u + 1u];
                int32_t s2 = src4[f * 4u + 2u];
                int32_t s3 = src4[f * 4u + 3u];
                uint32_t a0 = static_cast<uint32_t>(s0 < 0 ? -s0 : s0);
                uint32_t a1 = static_cast<uint32_t>(s1 < 0 ? -s1 : s1);
                uint32_t a2 = static_cast<uint32_t>(s2 < 0 ? -s2 : s2);
                uint32_t a3 = static_cast<uint32_t>(s3 < 0 ? -s3 : s3);
                if (a0 > e->capChPeak[0]) e->capChPeak[0] = a0;
                if (a1 > e->capChPeak[1]) e->capChPeak[1] = a1;
                if (a2 > e->capChPeak[2]) e->capChPeak[2] = a2;
                if (a3 > e->capChPeak[3]) e->capChPeak[3] = a3;
                /* dijun primary bottom+top MEMS mic pair (IN1L + IN1R) average -> clean 48kHz mono */
                int32_t mix = (s0 + s1) >> 1;
                if (mix > 32767) mix = 32767;
                if (mix < -32768) mix = -32768;
                e->capMonoScratch[f] = static_cast<int16_t>(mix);
                uint32_t am = static_cast<uint32_t>(mix < 0 ? -mix : mix);
                if (am > e->capMonoPeak) e->capMonoPeak = am;
            }
            pushMonoCaptureFrames(e, e->capMonoScratch, kPeriodFrames);
            e->capConsumed++;
            e->capPosted = e->capConsumed + kAdspPeriodNum;
            capSmemWriteROff(e->adspCapDma.va, e->capPosted);
            e->capBlocks++;
            __atomic_store_n(&jinghu_audio_mic_periods, e->capBlocks, __ATOMIC_RELAXED);
            __atomic_store_n(&jinghu_audio_mic_peak, e->capMonoPeak, __ATOMIC_RELAXED);
            avail--;
        }
    }

    /* Keep CoreAudio capture cursor caught up only if ADSP capture is unavailable or severely lagged (>100ms) */
    const uint64_t nowF = framesNow(e->ctl);
    const uint64_t wrF  = __atomic_load_n(&e->ctl->in_written, __ATOMIC_ACQUIRE);
    const uint64_t lagLimit = e->capAdspOk ? (10u * kPeriodFrames) : (2u * kPeriodFrames);
    if (nowF > wrF + lagLimit) {
        uint64_t gap = nowF - wrF;
        if (gap > kRingFrames) gap = kPeriodFrames;
        while (gap >= kPeriodFrames) {
            pushMonoCaptureFrames(e, nullptr, kPeriodFrames);
            gap -= kPeriodFrames;
        }
    }
}

static void stopCaptureSession(DijunAudioCtx *e)
{
    if (!e || !e->capActive) return;
    __atomic_and_fetch(&e->ctl->state, ~ShengAudioInputRunning, __ATOMIC_ACQ_REL);
    cs47l92StopCapture(e);
    if (e->capAdspOk) {
        o1aud_adsp_build_ctrl_msg(&e->txMsg, kAdspSceneNormalRecord,
                                  O1AUD_ADSP_CMD_AUD_CTRL, O1AUD_ADSP_FUNC_STOP);
        (void)ipcSendAdsp(e, &e->txMsg, e->txMsg.hdr.len);
        IOSleep(2);
        o1aud_adsp_build_ctrl_msg(&e->txMsg, kAdspSceneNormalRecord,
                                  O1AUD_ADSP_CMD_SCENE_SHUTDOWN, 0u);
        (void)ipcSendAdsp(e, &e->txMsg, e->txMsg.hdr.len);
        for (uint32_t t = 0u; t < 15u; ++t) {
            (void)ipcPollRx(e, &e->rxMsg);
            IOSleep(2);
        }
    }
    uint32_t smR = e->adspCapDma.va ? *reinterpret_cast<const volatile uint32_t *>(e->adspCapDma.va + 0u) : 0u;
    uint32_t smW = e->adspCapDma.va ? *reinterpret_cast<const volatile uint32_t *>(e->adspCapDma.va + 4u) : 0u;
    uint8_t  smF = e->adspCapDma.va ? e->adspCapDma.va[8u] : 0u;
    e->capActive = false;
    e->capAdspOk = false;
    printf("[DIJUN_AUD] MIC STOP (blks=%u ovr=%u rx=%u rx0=0x%08x smem=(r=%u,w=%u,f=%u) s0=(%d,%d,%d,%d) pk=(%u,%u,%u,%u) mono_pk=%u)\n",
           e->capBlocks, e->capOverruns, e->capRxNotif, e->capRxLog[0], smR, smW, smF,
           e->capFirstSample[0], e->capFirstSample[1], e->capFirstSample[2], e->capFirstSample[3],
           e->capChPeak[0], e->capChPeak[1], e->capChPeak[2], e->capChPeak[3],
           e->capMonoPeak);
}

static void serviceCaptureState(DijunAudioCtx *e)
{
    const bool wantIn = (__atomic_load_n(&e->wantIn, __ATOMIC_ACQUIRE) != 0u);
    if (wantIn && !e->capActive) {
        startCaptureSession(e);
    } else if (!wantIn && e->capActive) {
        stopCaptureSession(e);
    } else if (e->capActive) {
        tickCaptureSession(e);
    }
}

static void runActiveOutputSession(DijunAudioCtx *e)
{
    O1AudOps ops = makeOps(e);
    o1aud_linear_cond_init(&e->cond);

    memset(e->outRing, 0, kRingFrames * kChannels * sizeof(int16_t));
    for (uint32_t i = 0u; i < O1AUD_SMEM_HEAD_SIZE + kAdspPeriodNum * kPeriodBytes; ++i) {
        e->adspDma.va[i] = 0u;
    }

    uint32_t putBlocks = 2u;
    uint32_t relBlocks = 0u;
    o1aud_smem_write_head(e->adspDma.va, 0u, putBlocks, 0u, kPeriodBytes);
    __asm__ volatile("dsb sy" ::: "memory");

    /* ADSP SCENE_STARTUP for NORMAL_PLAY -> XR_TDM7_RX (4ch 48kHz 16-bit, slot0=T(L), slot1=B(R)) */
    o1aud_adsp_build_startup_msg(
        &e->txMsg,
        O1AUD_ADSP_SCENE_NORMAL_PLAY,
        static_cast<uint32_t>(O1AUD_PA_ADSP_PCM_DMA),
        static_cast<uint32_t>(O1AUD_PA_ADSP_PCM_DMA + O1AUD_SMEM_HEAD_SIZE),
        kPeriodBytes,
        kAdspPeriodNum,
        O1AUD_ADSP_PORT_BIT_IIS7,
        4u);

    int irc = ipcSendAdsp(e, &e->txMsg, e->txMsg.hdr.len);
    int startupRsp = -1;
    if (irc == 0) {
        for (uint32_t t = 0u; t < 250u && startupRsp < 0; ++t) {
            while (ipcPollRx(e, &e->rxMsg) == 1) {
                if (e->rxMsg.hdr.cmd_id == O1AUD_ADSP_CMD_SCENE_STARTUP) {
                    startupRsp = static_cast<int>(e->rxMsg.hdr.result);
                    break;
                }
            }
            if (startupRsp < 0) IOSleep(1);
        }
    }
    if (irc != 0 || startupRsp != 0) {
        jinghu_audio_err = -20;
        printf("[DIJUN_AUD] ADSP STARTUP failed irc=%d rsp=%d\n", irc, startupRsp);
        return;
    }

    /* IRON ZERO-POP SEQUENCE: start ADSP I2S7 clocks on silence first, wait 2ms, THEN unmute B+T PAs */
    o1aud_adsp_build_ctrl_msg(&e->txMsg, O1AUD_ADSP_SCENE_NORMAL_PLAY,
                              O1AUD_ADSP_CMD_AUD_CTRL, O1AUD_ADSP_FUNC_START);
    if (ipcSendAdsp(e, &e->txMsg, e->txMsg.hdr.len) != 0) {
        jinghu_audio_err = -21;
        printf("[DIJUN_AUD] ADSP START failed\n");
        o1aud_adsp_build_ctrl_msg(&e->txMsg, O1AUD_ADSP_SCENE_NORMAL_PLAY,
                                  O1AUD_ADSP_CMD_SCENE_SHUTDOWN, 0u);
        (void)ipcSendAdsp(e, &e->txMsg, e->txMsg.hdr.len);
        return;
    }
    IOSleep(2);

    /* dijun phone speaker anti-burn headroom: -3.0 dB (-24 eighth-dB) when Halo DSP verified,
     * else strict fail-closed -15.0 dB / Gain=6 (matching verified o1audio.c:2257) */
    O1AudStatus vrc;
    if (e->aud.pa_dsp_mask != 0u) {
        vrc = o1aud_smartpa_set_volume(&ops, &e->aud, -24, CS35L43_DSP_PROTECTED_GAIN, 0, 0);
    } else {
        vrc = o1aud_smartpa_set_volume(&ops, &e->aud, O1AUDIO_CS35L43_MAX_DIG_EIGHTH_DB, 6u, 0, 0);
    }
    if (vrc != O1AUD_OK) {
        jinghu_audio_err = -22;
        printf("[DIJUN_AUD] SmartPA unmute blocked rc=%d\n", static_cast<int>(vrc));
        o1aud_smartpa_mute_all_and_powerdown(&ops, &e->aud);
        o1aud_adsp_build_ctrl_msg(&e->txMsg, O1AUD_ADSP_SCENE_NORMAL_PLAY,
                                  O1AUD_ADSP_CMD_AUD_CTRL, O1AUD_ADSP_FUNC_STOP);
        (void)ipcSendAdsp(e, &e->txMsg, e->txMsg.hdr.len);
        o1aud_adsp_build_ctrl_msg(&e->txMsg, O1AUD_ADSP_SCENE_NORMAL_PLAY,
                                  O1AUD_ADSP_CMD_SCENE_SHUTDOWN, 0u);
        (void)ipcSendAdsp(e, &e->txMsg, e->txMsg.hdr.len);
        return;
    }

    while (ipcPollRx(e, &e->rxMsg) == 1) {
        if (e->rxMsg.hdr.cmd_id == O1AUD_ADSP_CMD_AUD_CTRL &&
            e->rxMsg.hdr.func_id == O1AUD_ADSP_FUNC_WRITE) {
            relBlocks++;
        }
    }
    uint32_t hwROff = o1aud_smem_read_r_off(e->adspDma.va);
    if (static_cast<int32_t>(hwROff - relBlocks) > 0 && static_cast<uint32_t>(hwROff - relBlocks) < 16u) {
        relBlocks = hwROff;
    }
    while (putBlocks < relBlocks + 1u) {
        memset(e->periodScratch, 0, kPeriodBytes);
        volatile uint8_t *slot = e->adspDma.va + O1AUD_SMEM_HEAD_SIZE +
                                 (putBlocks % kAdspPeriodNum) * kPeriodBytes;
        copyPeriodToAdspDma(slot, e->periodScratch);
        __asm__ volatile("dsb sy" ::: "memory");
        putBlocks++;
        o1aud_smem_write_w_off(e->adspDma.va, putBlocks);
        __asm__ volatile("dsb sy" ::: "memory");
    }

    __atomic_or_fetch(&e->ctl->state, ShengAudioOutputRunning, __ATOMIC_ACQ_REL);
    __atomic_fetch_add(&jinghu_audio_starts, 1u, __ATOMIC_RELAXED);

    uint64_t nextPeriod = framesNow(e->ctl) / kPeriodFrames;
    __atomic_store_n(&e->ctl->out_consumed, nextPeriod * kPeriodFrames, __ATOMIC_RELEASE);
    uint32_t activeRunBlocks = 0u;
    bool baseLeadValid = false;
    int64_t baseLead = 0;
    uint32_t idleWarmBlocks = 0u;
    uint32_t warmHits = 0u;
    uint32_t adspUnderruns = 0u;
    bool wasActive = true;
    uint32_t faultTick = 0u;
    uint32_t maxPcmPeak = 0u;

    printf("[DIJUN_AUD] STREAM START #%u (pa=0x%02x dsp=0x%02x lead=%u ADSP TDM7 2xCS35L43 warm=5s)\n",
           jinghu_audio_starts, e->aud.pa_present_mask, e->aud.pa_dsp_mask, kLeadFrames);

    for (;;) {
        const bool active = (__atomic_load_n(&e->wantOut, __ATOMIC_ACQUIRE) != 0u);
        if (active && !wasActive) {
            wasActive = true;
            idleWarmBlocks = 0u;
            warmHits++;
            activeRunBlocks = 0u;
            baseLeadValid = false;
            nextPeriod = framesNow(e->ctl) / kPeriodFrames;
            __atomic_store_n(&e->ctl->out_consumed, nextPeriod * kPeriodFrames, __ATOMIC_RELEASE);
            __atomic_or_fetch(&e->ctl->state, ShengAudioOutputRunning, __ATOMIC_ACQ_REL);
        } else if (!active && wasActive) {
            wasActive = false;
            idleWarmBlocks = 0u;
            __atomic_and_fetch(&e->ctl->state, ~ShengAudioOutputRunning, __ATOMIC_ACQ_REL);
        }

        while (ipcPollRx(e, &e->rxMsg) == 1) {
            if (e->rxMsg.hdr.scene_id == O1AUD_ADSP_SCENE_NORMAL_PLAY &&
                e->rxMsg.hdr.cmd_id == O1AUD_ADSP_CMD_AUD_CTRL &&
                e->rxMsg.hdr.func_id == O1AUD_ADSP_FUNC_WRITE) {
                relBlocks++;
                e->ctl->periods_done = relBlocks;
            } else if (e->rxMsg.hdr.scene_id == kAdspSceneNormalRecord) {
                if (e->capRxNotif < 4u) {
                    e->capRxLog[e->capRxNotif] =
                        (static_cast<uint32_t>(e->rxMsg.hdr.cmd_id) << 24) |
                        (static_cast<uint32_t>(e->rxMsg.hdr.func_id) << 16) |
                        (static_cast<uint32_t>(e->rxMsg.hdr.result) << 8) |
                        static_cast<uint32_t>(e->rxMsg.hdr.len & 0xFFu);
                }
                e->capRxNotif++;
            }
        }
        serviceCaptureState(e);
        hwROff = o1aud_smem_read_r_off(e->adspDma.va);
        if (static_cast<int32_t>(hwROff - relBlocks) > 0 && static_cast<uint32_t>(hwROff - relBlocks) < 16u) {
            relBlocks = hwROff;
            e->ctl->periods_done = relBlocks;
        }
        if (static_cast<int32_t>(relBlocks - putBlocks) >= 0) {
            adspUnderruns++;
        }

        while (static_cast<int32_t>(putBlocks - relBlocks) < 3) {
            if (active) {
                const uint64_t nowF = framesNow(e->ctl);
                const int64_t lead = static_cast<int64_t>(nextPeriod * kPeriodFrames) - static_cast<int64_t>(nowF);
                if (activeRunBlocks == 5u && !baseLeadValid) {
                    baseLead = lead;
                    baseLeadValid = true;
                    e->ctl->base_lead = static_cast<int32_t>(baseLead);
                } else if (baseLeadValid) {
                    const int64_t drift = lead - baseLead;
                    if (drift < e->ctl->drift_min) e->ctl->drift_min = static_cast<int32_t>(drift);
                    if (drift > e->ctl->drift_max) e->ctl->drift_max = static_cast<int32_t>(drift);
                    const int64_t limit = 3 * static_cast<int64_t>(kPeriodFrames);
                    if (drift > limit || drift < -limit) {
                        int64_t snapped = static_cast<int64_t>(nowF) + baseLead + static_cast<int64_t>(kPeriodFrames / 2u);
                        if (snapped < 0) snapped = 0;
                        nextPeriod = static_cast<uint64_t>(snapped) / kPeriodFrames;
                        e->ctl->play_resyncs = e->ctl->play_resyncs + 1;
                    }
                }
                uint32_t pk = pullPeriodFromSharedRing(e, nextPeriod, e->periodScratch);
                if (pk > maxPcmPeak) maxPcmPeak = pk;
                nextPeriod++;
                activeRunBlocks++;
            } else {
                memset(e->periodScratch, 0, kPeriodBytes);
                (void)o1aud_condition_wavert_pcm16(&e->cond, e->periodScratch, kPeriodFrames);
                idleWarmBlocks++;
            }

            volatile uint8_t *slot = e->adspDma.va + O1AUD_SMEM_HEAD_SIZE +
                                     (putBlocks % kAdspPeriodNum) * kPeriodBytes;
            copyPeriodToAdspDma(slot, e->periodScratch);
            __asm__ volatile("dsb sy" ::: "memory");
            putBlocks++;
            o1aud_smem_write_w_off(e->adspDma.va, putBlocks);
            __asm__ volatile("dsb sy" ::: "memory");
            e->ctl->periods_sent = putBlocks;
            __atomic_store_n(&jinghu_audio_periods, putBlocks, __ATOMIC_RELAXED);
        }

        if (!active && idleWarmBlocks >= kKeepWarmBlocks) {
            break;
        }

        if (++faultTick >= 500u) {
            faultTick = 0u;
            if (o1aud_smartpa_check_faults(&ops, &e->aud)) {
                jinghu_audio_err = -23;
                printf("[DIJUN_AUD] CRITICAL: SmartPA fault detected -> auto-muted!\n");
                break;
            }
        }
        IOSleep(2);
    }

    __atomic_and_fetch(&e->ctl->state, ~ShengAudioOutputRunning, __ATOMIC_ACQ_REL);
    o1aud_smartpa_mute_all_and_powerdown(&ops, &e->aud);
    o1aud_adsp_build_ctrl_msg(&e->txMsg, O1AUD_ADSP_SCENE_NORMAL_PLAY,
                              O1AUD_ADSP_CMD_AUD_CTRL, O1AUD_ADSP_FUNC_STOP);
    (void)ipcSendAdsp(e, &e->txMsg, e->txMsg.hdr.len);
    IOSleep(2);
    o1aud_adsp_build_ctrl_msg(&e->txMsg, O1AUD_ADSP_SCENE_NORMAL_PLAY,
                              O1AUD_ADSP_CMD_SCENE_SHUTDOWN, 0u);
    (void)ipcSendAdsp(e, &e->txMsg, e->txMsg.hdr.len);
    for (uint32_t t = 0u; t < 20u; ++t) {
        (void)ipcPollRx(e, &e->rxMsg);
        IOSleep(2);
    }
    printf("[DIJUN_AUD] STREAM STOP (sent=%u done=%u warm=%u pk=%u ur=%u)\n",
           putBlocks, relBlocks, warmHits, maxPcmPeak, adspUnderruns);
}

static void audioWorkerThread(void *, wait_result_t)
{
    IOSleep(3500);
    if (!allocSharedBuffers(&gAud)) {
        jinghu_audio_err = -1;
        printf("[DIJUN_AUD] FAIL: shared ring allocation failed\n");
        thread_terminate(current_thread());
        return;
    }

    bool ok = probeHardware(&gAud);
    if (!ok) {
        printf("[DIJUN_AUD] hardware probe incomplete (stage=%u pa=0x%x dsp=0x%x adsp=%u err=%d)\n",
               jinghu_audio_stage, jinghu_audio_pa_mask, jinghu_audio_dsp_mask, jinghu_audio_adsp_ok, jinghu_audio_err);
        thread_terminate(current_thread());
        return;
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        jinghu_audio_err = -30;
        thread_terminate(current_thread());
        return;
    }
    native_audio_service_static_init();
    if (OSMetaClass::postModLoad(handle) != kOSReturnSuccess) {
        jinghu_audio_err = -31;
        thread_terminate(current_thread());
        return;
    }
    sheng_audio_service_start();
    if (native_audio_service[0] != 1) {
        jinghu_audio_err = -32;
        printf("[DIJUN_AUD] FAIL: ShengAudio service publish failed (%d)\n", native_audio_service[0]);
        thread_terminate(current_thread());
        return;
    }

    __atomic_or_fetch(&gAud.ctl->state, ShengAudioOutputReady | ShengAudioInputReady, __ATOMIC_ACQ_REL);
    __atomic_store_n(&gAud.hwReady, 1u, __ATOMIC_RELEASE);
    jinghu_audio_stage = 6u;
    printf("[DIJUN_AUD] PASS: ShengAudio IOService published (pa=0x%02x dsp=0x%02x adsp=%u mldo8=%u cs47l92=%u(0x%04x))\n",
           jinghu_audio_pa_mask, jinghu_audio_dsp_mask, jinghu_audio_adsp_ok,
           jinghu_audio_mldo7_ok, gAud.cs47l92Present ? 1u : 0u, gAud.cs47l92DevId);

    for (;;) {
        serviceCaptureState(&gAud);
        if (__atomic_load_n(&gAud.wantOut, __ATOMIC_ACQUIRE) != 0u) {
            runActiveOutputSession(&gAud);
            while (__atomic_load_n(&gAud.wantOut, __ATOMIC_ACQUIRE) != 0u && jinghu_audio_err != 0) {
                serviceCaptureState(&gAud);
                IOSleep(10);
            }
        } else {
            while (gAud.capActive && ipcPollRx(&gAud, &gAud.rxMsg) == 1) {
                if (gAud.rxMsg.hdr.scene_id == kAdspSceneNormalRecord) {
                    if (gAud.capRxNotif < 4u) {
                        gAud.capRxLog[gAud.capRxNotif] =
                            (static_cast<uint32_t>(gAud.rxMsg.hdr.cmd_id) << 24) |
                            (static_cast<uint32_t>(gAud.rxMsg.hdr.func_id) << 16) |
                            (static_cast<uint32_t>(gAud.rxMsg.hdr.result) << 8) |
                            static_cast<uint32_t>(gAud.rxMsg.hdr.len & 0xFFu);
                    }
                    gAud.capRxNotif++;
                }
            }
            IOSleep(gAud.capActive ? 2 : 10);
        }
    }
}

} // namespace

extern "C" IOBufferMemoryDescriptor *sheng_audio_memory(uint32_t type)
{
    IOBufferMemoryDescriptor *m = nullptr;
    if (type == ShengAudioMemoryControl)     m = gAud.ctlDesc;
    else if (type == ShengAudioMemoryOutput) m = gAud.outDesc;
    else if (type == ShengAudioMemoryInput)  m = gAud.inDesc;
    if (m) m->retain();
    return m;
}

extern "C" int sheng_audio_request(uint32_t selector)
{
    if (!__atomic_load_n(&gAud.hwReady, __ATOMIC_ACQUIRE)) return -1;
    if (selector == ShengAudioStartOutput) {
        jinghu_audio_err = 0;
        __atomic_store_n(&gAud.wantOut, 1u, __ATOMIC_RELEASE);
        return 0;
    }
    if (selector == ShengAudioStopOutput) {
        __atomic_store_n(&gAud.wantOut, 0u, __ATOMIC_RELEASE);
        return 0;
    }
    if (selector == ShengAudioStartInput) {
        __atomic_store_n(&gAud.wantIn, 1u, __ATOMIC_RELEASE);
        return 0;
    }
    if (selector == ShengAudioStopInput) {
        __atomic_store_n(&gAud.wantIn, 0u, __ATOMIC_RELEASE);
        return 0;
    }
    return -1;
}

extern "C" void sheng_audio_probe(void)
{
    uint32_t dis = 1u;
    if (PE_parse_boot_argn("jinghu-audio", &dis, sizeof(dis)) && dis == 0u) return;
    if (gAud.started) return;
    gAud.started = true;
    gAud.reqLock = IOLockAlloc();
    thread_t th = nullptr;
    kern_return_t kr = (&kernel_thread_start_priority != nullptr)
        ? kernel_thread_start_priority(audioWorkerThread, nullptr, 81, &th)
        : kernel_thread_start(audioWorkerThread, nullptr, &th);
    if (kr == KERN_SUCCESS && th != nullptr) {
        thread_deallocate(th);
    }
}

extern "C" void jinghu_audio_probe(void)
{
    sheng_audio_probe();
}
