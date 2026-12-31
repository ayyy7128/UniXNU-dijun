// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * DijunFingerprint.cpp — Xiaomi 15S Pro (dijun / O2S / XRING O1)
 * Stage 1 Native macOS 27.3 MiTEE ARM FF-A v1.1 Bridge & Goodix Side-FP REE Driver.
 *
 * Verified 1:1 against stock jinghu mitee.ko (mitee_module.bin) & live_fdt.dts:
 *   - MiTEE FF-A Partition UUID: 06bb3aea-7b38-4dad-a70f-f59986572611
 *   - MiTEE binding cores: CPUs 2..9 (runs FF-A direct calls on CPU 2 when available)
 *   - Direct Request (FFA_MSG_SEND_DIRECT_REQ_64 = 0xC400006F):
 *       0x0a -> MITEE_FFA_GET_SHM_CONFIG (returns x3=shm_pa, x4=shm_sz, x5=1)
 *       0x0b -> MITEE_FFA_GET_MEMLOG     (returns x3=log_pa, x4=log_sz)
 *       0x0c -> MITEE_FFA_REGISTER_QUEUE (x4=ring_pa, x5=0x3000)
 *       0x80000000 -> MITEE_FFA_YIELDING_CALL (x3=2 -> interrupted, resume via 0x80000002)
 *   - Ring Buffer (0x3000 B physically contiguous):
 *       +0x0000: TX header { uint64_t head, tail, size=16; }
 *       +0x0800: RX header { uint64_t head, tail, size=16; }
 *       +0x1000: TX slots[16] x 256 B (magic=0x4D49, ver=1, rsv=0, msg_id, flags, optee_msg_arg[236])
 *       +0x2000: RX slots[16] x 256 B
 *   - Side Fingerprint REE Hardware (SPI1 is TrustZone/MiTEE-owned — NEVER touch SPI1 MMIO!):
 *       Power: PMIC HLDO5 3.30V (dijun_live.dts phandle 0x14e, MPMIC_HLDO5=33, SPMI Ch1 NS < 0x2000: PWR=0x0A30, VSET_CFG=0x0A32, VSET=0x0A33=0x18)
 *       RST:   GPIO_162 (GPIO5 @ 0xEC128100, bit 17)
 *       LS_EN: GPIO_151 (GPIO5 @ 0xEC128100, bit 6, output-low)
 *       IRQ:   GPIO_005 (GPIO0 @ 0xE000C000, bit 5, input)
 *
 * Boot safety:
 *   - Boot-arg kill-switch: jinghu-fp=0 disables all FF-A/hardware activity.
 *   - Auto boot sequence performs strictly non-destructive FF-A discovery + MiTEE handshake
 *     + RO hardware telemetry. Session open & sensor power-on are also triggerable via sysctl.
 */

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/clock.h>
#include <kern/processor.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

extern "C" {
int printf(const char *fmt, ...);
int snprintf(char *str, size_t size, const char *format, ...);
vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern processor_t cpu_to_processor(int cpu);
extern processor_t thread_bind(processor_t processor);
int jinghu_spmi_ch1_read8(uint16_t reg, uint8_t *outVal);
int jinghu_spmi_ch1_write8(uint16_t reg, uint8_t val);
extern void jinghu_fp_sysctl_link_anchor(void);

/* Shared heartbeat telemetry read by JinghuSourceStorage.cpp */
volatile uint32_t jinghu_fp_stage        = 0u; /* 0=off,1=ffa,2=sp,3=shm,4=log,5=ring,6=sess */
volatile uint32_t jinghu_fp_mitee_sp     = 0u;
volatile uint32_t jinghu_fp_last_err     = 0u;
volatile uint32_t jinghu_fp_sess_ok      = 0u;
volatile uint32_t jinghu_fp_powered      = 0u;
extern volatile uint32_t jinghu_fp_irq_raw;
}

namespace {

/* ARM FF-A v1.1 SMC IDs */
constexpr uint64_t kFfaError32          = 0x84000060ULL;
constexpr uint64_t kFfaSuccess32        = 0x84000061ULL;
constexpr uint64_t kFfaInterrupt32      = 0x84000062ULL;
constexpr uint64_t kFfaVersion32        = 0x84000063ULL;
constexpr uint64_t kFfaRxRelease32      = 0x84000065ULL;
constexpr uint64_t kFfaRxTxMap64        = 0xC4000066ULL;
constexpr uint64_t kFfaRxTxUnmap32      = 0x84000067ULL;
constexpr uint64_t kFfaPartInfoGet32    = 0x84000068ULL;
constexpr uint64_t kFfaIdGet32          = 0x84000069ULL;
constexpr uint64_t kFfaRun32            = 0x8400006DULL;
constexpr uint64_t kFfaDirectReq64      = 0xC400006FULL;
constexpr uint64_t kFfaDirectResp64     = 0xC4000070ULL;
constexpr uint64_t kFfaMemShare32       = 0x84000073ULL;
constexpr uint64_t kFfaMemShare64       = 0xC4000073ULL;
constexpr uint64_t kFfaMemReclaim32     = 0x84000077ULL;
constexpr uint64_t kFfaMemOpPause32     = 0x84000078ULL;
constexpr uint64_t kFfaMemOpResume32    = 0x84000079ULL;

/* OP-TEE RPC commands & param attrs */
constexpr uint32_t kOpteeRpcCmdLoadTa   = 0u;
constexpr uint32_t kOpteeRpcCmdFs       = 2u;
constexpr uint32_t kOpteeRpcCmdGetTime  = 3u;
constexpr uint32_t kOpteeRpcCmdWait     = 5u;
constexpr uint32_t kOpteeRpcCmdShmAlloc = 6u;
constexpr uint32_t kOpteeRpcCmdShmFree  = 7u;

constexpr uint64_t kOpteeAttrValIn      = 0x1ULL;
constexpr uint64_t kOpteeAttrValOut     = 0x2ULL;
constexpr uint64_t kOpteeAttrValInOut   = 0x3ULL;
constexpr uint64_t kOpteeAttrFmemIn     = 0x5ULL; /* OPTEE_MSG_ATTR_TYPE_RMEM/FMEM_INPUT */
constexpr uint64_t kOpteeAttrFmemOut    = 0x6ULL; /* OPTEE_MSG_ATTR_TYPE_RMEM/FMEM_OUTPUT */
constexpr uint64_t kOpteeAttrFmemInOut  = 0x7ULL; /* OPTEE_MSG_ATTR_TYPE_RMEM/FMEM_INOUT */
constexpr uint64_t kOpteeAttrTmemIn     = 0x9ULL;
constexpr uint64_t kOpteeAttrTmemOut    = 0xAULL;
constexpr uint64_t kOpteeAttrTmemInOut  = 0xBULL;

/* Static SHM RPC allocator slots (carved out of MiTEE Call 0x0a 4 MiB pool 0xa0a00000..0xa0e00000) */
constexpr uint32_t kMaxStaticRpcSlots   = 16u;
constexpr uint64_t kStaticRpcBaseOff    = 0x0A0000ULL; /* [0..0x9FFFF] reserved for OPEN_SESSION & 512 KiB INVOKE TMEM */

/* Stage 3: In-kernel REE_FS virtual storage (serialized via kern.jinghu_fp_fs_blob to /var/db/jinghu-fp/reefs.bin) */
constexpr uint32_t kReeFsMaxFiles       = 128u;
constexpr uint32_t kReeFsMaxFds         = 32u;
constexpr uint32_t kReeFsMaxNameLen     = 256u;
constexpr uint32_t kReeFsMaxFileBytes   = 4u * 1024u * 1024u;  /* 4 MiB per encrypted Goodix template file */
constexpr uint32_t kReeFsMaxTotalBytes  = 32u * 1024u * 1024u; /* 32 MiB total (10+ fingers) */
constexpr uint32_t kReeFsMaxBlobBytes   = 16u * 1024u * 1024u; /* Max serialized reefs.bin blob */
constexpr uint32_t kReeFsBlobMagic      = 0x5346464Au; /* 'JFFS' */
constexpr uint32_t kReeFsBlobVer        = 1u;
constexpr uint32_t kFpInvokeMaxBuf      = 524288u;     /* Covers GF_CMD_TRANSPORT_DATA (512,008 B) & GF_CMD_IRQ (53,336 B) */

struct ReeFsFile {
    bool     used = false;
    char     name[kReeFsMaxNameLen] = {};
    uint8_t *data = nullptr;
    uint32_t size = 0u;
    uint32_t cap  = 0u;
};

struct ReeFsFd {
    bool     used = false;
    int32_t  fileIdx = -1;
};

struct ReeFsDir {
    bool     used = false;
    uint32_t cursor = 0u;
};

struct StaticRpcSlot {
    bool active = false;
    uint64_t cookie = 0ULL;
    uint64_t off = 0ULL;
    uint64_t pa = 0ULL;
    size_t size = 0u;
    size_t alignedSize = 0u;
};

/* Dynamic FF-A shared memory pool (for INVOKE / FFA_MEM_SHARE) */
constexpr uint32_t kMaxFfaShmSlots      = 16u;
constexpr uint32_t kMaxFfaShmChunks     = 240u;
constexpr uint32_t kMaxTaSizeBytes      = 16u * 1024u * 1024u;

struct FfaShmAlloc {
    bool active = false;
    uint64_t handle = 0ULL;
    size_t reqSize = 0u;
    size_t allocSize = 0u;
    uint32_t numChunks = 0u;
    IOBufferMemoryDescriptor *chunks[kMaxFfaShmChunks] = {};
    uint64_t chunkPa[kMaxFfaShmChunks] = {};
    uint8_t *chunkVa[kMaxFfaShmChunks] = {};
    uint32_t chunkLen[kMaxFfaShmChunks] = {};
};

struct __attribute__((packed)) FpInvokeReqHdr {
    uint32_t cmd_id;
    uint32_t param_types;
    uint32_t val_a;
    uint32_t val_b;
    uint32_t buf_len;
    uint32_t reserved;
};

struct __attribute__((packed)) FpInvokeRspHdr {
    uint32_t done;
    int32_t  rc;
    uint32_t tee_ret;
    uint32_t origin;
    uint32_t val_a;
    uint32_t val_b;
    uint32_t buf_len;
    uint32_t seq;
};

/* MiTEE FF-A Partition UUID: 06bb3aea-7b38-4dad-a70f-f59986572611 (verified from mitee_module.bin) */
constexpr uint32_t kMiteeUuidW1 = 0xEA3ABB06u;
constexpr uint32_t kMiteeUuidW2 = 0xAD4D387Bu;
constexpr uint32_t kMiteeUuidW3 = 0x99F50FA7u;
constexpr uint32_t kMiteeUuidW4 = 0x11265786u;

/* MiTEE Direct Request command codes (verified from mitee_module.bin) */
constexpr uint64_t kMiteeCmdGetShm      = 0x0AULL;
constexpr uint64_t kMiteeCmdGetMemlog   = 0x0BULL;
constexpr uint64_t kMiteeCmdRegQueue    = 0x0CULL;
constexpr uint64_t kMiteeCmdYieldCall   = 0x80000000ULL;
constexpr uint64_t kMiteeCmdYieldResume = 0x80000002ULL;

/* MiTEE Ring Buffer constants */
constexpr uint32_t kRingAllocBytes      = 0x4000u; /* 16 KiB page (contains 0x3000 B queue) */
constexpr uint32_t kRingQueueBytes      = 0x3000u;
constexpr uint32_t kRingSlots           = 16u;
constexpr uint32_t kRingSlotBytes       = 256u;
constexpr uint32_t kRingMagic           = 0x4D49u; /* "MI" */
constexpr uint32_t kRingVer             = 1u;
constexpr uint32_t kRingRpcFlag         = 0x80000002u;

/* OP-TEE msg_arg / param types */
constexpr uint32_t kOpteeCmdOpenSession  = 0u;
constexpr uint32_t kOpteeCmdInvoke       = 1u;
constexpr uint32_t kOpteeCmdCloseSession = 2u;
constexpr uint64_t kOpteeAttrMetaTmemIn  = 0x109ULL; /* OPTEE_MSG_ATTR_META | TMEM_INPUT */

/* Built-in bootfs ATTrustApp/secboot TA UUID (82d80280-2185-4e69-b505-9acc9b32f87e) for Stage-1 ping */
static const uint8_t kSecbootTaUuid[16] = {
    0x82, 0xD8, 0x02, 0x80, 0x21, 0x85, 0x4E, 0x69,
    0xB5, 0x05, 0x9A, 0xCC, 0x9B, 0x32, 0xF8, 0x7E
};

/* dijun PMIC HLDO5 (3.30V, MPMIC_HLDO5=33) + MLDO7 (1.80V, extension1_vreg in dijun_live.dts)
 * Both strictly SPMI Ch1, SID 0x0F, < 0x2000 NS fence. */
constexpr uint16_t kPmicMldo7Pwr        = 0x0A18u;
constexpr uint16_t kPmicMldo7VsetCfg    = 0x0A1Au;
constexpr uint16_t kPmicMldo7Vset       = 0x0A1Bu;
constexpr uint8_t  kPmicMldo7_1v80      = 0x0Fu; /* 1800 mV */
constexpr uint16_t kPmicHldo5Pwr        = 0x0A30u;
constexpr uint16_t kPmicHldo5VsetCfg    = 0x0A32u;
constexpr uint16_t kPmicHldo5Vset       = 0x0A33u;
constexpr uint8_t  kPmicHldo5_3v30      = 0x18u; /* 2700 + 24*25 = 3300 mV */

/* xsp1 (SP 0x8001) Secure IOC/IOM FF-A FIDs (verified from pinctrl-xr.ko & JinghuGoodixTouch.cpp) */
constexpr uint16_t kFfaXsp1Id           = 0x8001u;
constexpr uint64_t kFfaFidIocCfgGet     = 0xC3001D00ULL;
constexpr uint64_t kFfaFidIocCfgSet     = 0xC3001D01ULL;
constexpr uint64_t kFfaFidIocFnGet      = 0xC3001D02ULL;
constexpr uint64_t kFfaFidIocFnSet      = 0xC3001D03ULL;

/* Non-secure PERIL_IOC (0xEC138000) & PERI_IOM (0xEC130000) for PAD_GPIO_151 (LS_EN, off=0x54) */
constexpr uint64_t kPerilIocPa          = 0xEC138000ULL;
constexpr uint64_t kPeriIomPa           = 0xEC130000ULL;
constexpr uint32_t kGpio151PadOff       = 0x0054u;

/* GPIO5 @ 0xEC128100 (within 0xEC128000 4 KiB page) & GPIO0 @ 0xE000C000 */
constexpr uint64_t kGpioPeriPagePa      = 0xEC128000ULL;
constexpr uint32_t kGpio5Off            = 0x100u;
constexpr uint32_t kGpioDdr             = 0x04u;
constexpr uint32_t kGpioDr0             = 0x08u;
constexpr uint32_t kGpioDr1             = 0x0Cu;
constexpr uint32_t kGpioExt             = 0x50u;
constexpr uint32_t kGpioVer             = 0x6Cu;
constexpr uint32_t kFpLsEnBit           = 6u;  /* GPIO_151 -> GPIO5 bit 6 */
constexpr uint32_t kFpRstBit            = 17u; /* GPIO_162 -> GPIO5 bit 17 */

constexpr uint64_t kGpio0PagePa         = 0xE000C000ULL;
constexpr uint32_t kFpIrqBit            = 5u;  /* GPIO_005 -> GPIO0 bit 5 */

struct FfaPartInfoV11 {
    uint16_t id;
    uint16_t exec_ctx;
    uint32_t props;
    uint32_t uuid[4];
};

struct MiteeRingHdr {
    volatile uint64_t head;
    volatile uint64_t tail;
    volatile uint64_t size;
};

struct __attribute__((packed)) OpteeMsgParam {
    uint64_t attr;
    uint64_t a;
    uint64_t b;
    uint64_t c;
};

struct __attribute__((packed)) OpteeMsgArg {
    uint32_t cmd;
    uint32_t func;
    uint32_t session;
    uint32_t cancel_id;
    uint32_t pad;
    uint32_t ret;
    uint32_t ret_origin;
    uint32_t num_params;
    OpteeMsgParam params[6];
};

struct __attribute__((packed)) MiteeSlot {
    uint32_t magic;
    uint32_t version;
    uint32_t reserved;
    uint32_t msg_id;
    uint32_t flags;
    uint8_t  payload[236];
};
static_assert(sizeof(MiteeSlot) == 256u, "MiTEE ring slot must be 256 bytes");

struct FpState {
    IOLock *lock = nullptr;
    bool started = false;
    bool disabled = false;

    uint32_t ffaVer = 0u;
    uint16_t hostId = 0u;
    uint16_t miteeSpId = 0u;
    int32_t  rxtxMapRc = 0;
    int32_t  partGetRc = 0;
    uint32_t partCount = 0u;
    uint32_t partEntrySize = 0u;
    FfaPartInfoV11 parts[8] = {};

    IOBufferMemoryDescriptor *txBuf = nullptr;
    IOBufferMemoryDescriptor *rxBuf = nullptr;
    uint64_t txPa = 0ULL;
    uint64_t rxPa = 0ULL;

    /* Call 0x0a: static SHM pool */
    int32_t  shmCallRc = 0;
    uint64_t shmPa = 0ULL;
    uint64_t shmSz = 0ULL;
    uint64_t shmStatus = 0ULL;
    IOMemoryDescriptor *shmDesc = nullptr;
    IOMemoryMap *shmMap = nullptr;
    uint8_t *shmVa = nullptr;
    uint64_t shmMappedSz = 0ULL;

    /* Call 0x0b: live MiTEE memlog */
    int32_t  logCallRc = 0;
    uint64_t logPa = 0ULL;
    uint64_t logSz = 0ULL;
    IOMemoryDescriptor *logDesc = nullptr;
    IOMemoryMap *logMap = nullptr;
    uint8_t *logVa = nullptr;
    uint64_t logMappedSz = 0ULL;

    /* Call 0x0c: TX/RX ring buffer */
    int32_t  ringCallRc = 0;
    IOBufferMemoryDescriptor *ringBuf = nullptr;
    uint64_t ringPa = 0ULL;
    uint8_t *ringVa = nullptr;
    uint32_t nextMsgId = 1u;

    /* Session test telemetry */
    int32_t  lastSessRc = 0;
    uint32_t lastSessTeeRet = 0xFFFFFFFFu;
    uint32_t lastSessOrigin = 0u;
    uint32_t lastSessId = 0u;
    uint32_t lastRxFlags = 0u;
    uint32_t lastYieldCalls = 0u;

    /* REE hardware telemetry */
    volatile uint8_t *gpio5 = nullptr;
    volatile uint8_t *gpio0 = nullptr;
    uint32_t gpio5Ver = 0u;
    uint8_t  hldo5Pwr = 0xFFu;
    uint8_t  hldo5Vcfg = 0xFFu;
    uint8_t  hldo5Vset = 0xFFu;
    uint8_t  mldo7Pwr = 0xFFu;
    uint8_t  mldo7Vset = 0xFFu;
    uint32_t gpio5Ext = 0u;
    uint32_t gpio5Ddr = 0u;
    uint32_t irqBeforeRst = 0u;
    uint32_t irqAfterRst = 0u;
    int32_t  lastCmd = -1;

    /* Stage 2: Static RPC SHM pool + FF-A dynamic SHM + staged TA binary + persistent GF_TA session */
    StaticRpcSlot staticRpc[kMaxStaticRpcSlots] = {};
    uint64_t staticRpcNextOff = kStaticRpcBaseOff;
    uint64_t staticRpcNextCookie = 0x10000ULL;
    FfaShmAlloc ffaShms[kMaxFfaShmSlots] = {};
    uint8_t *taBuf = nullptr;
    uint32_t taTotalSize = 0u;
    uint32_t taWritten = 0u;
    uint32_t gfSessId = 0u;
    int32_t  lastShareRc = 0;
    uint64_t lastShareHandle = 0ULL;
    bool     invBusy = false;
    FpInvokeReqHdr invReqHdr = {};
    uint8_t *invReqBuf = nullptr;
    FpInvokeRspHdr invRspHdr = {};
    uint8_t *invRspBuf = nullptr;
    uint8_t *sysctlScratch = nullptr;

    /* Stage 3: In-kernel REE_FS */
    ReeFsFile fsFiles[kReeFsMaxFiles] = {};
    ReeFsFd   fsFds[kReeFsMaxFds] = {};
    ReeFsDir  fsDirs[4] = {};
    uint32_t  fsTotalBytes = 0u;
    uint32_t  fsFileCount = 0u;
    uint32_t  fsGen = 0u;
};

static FpState gFp;

static inline uint32_t rd32(volatile uint8_t *base, uint32_t off)
{
    uint32_t v = *reinterpret_cast<volatile uint32_t *>(base + off);
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}

static inline void wr32(volatile uint8_t *base, uint32_t off, uint32_t v)
{
    __asm__ volatile("dsb st" ::: "memory");
    *reinterpret_cast<volatile uint32_t *>(base + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

static void cleanInvalidateRange(void *va, size_t len)
{
    uintptr_t start = reinterpret_cast<uintptr_t>(va) & ~63ULL;
    uintptr_t end = reinterpret_cast<uintptr_t>(va) + len;
    for (uintptr_t p = start; p < end; p += 64u) {
        __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

static void smcOnCpu(int targetCpu,
                     uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3,
                     uint64_t a4, uint64_t a5, uint64_t a6, uint64_t a7,
                     uint64_t out[8])
{
    processor_t p = cpu_to_processor(targetCpu);
    if (!p) p = cpu_to_processor(0);
    processor_t prev = thread_bind(p);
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

static int miteeDirectReq(uint16_t spId, uint64_t d0, uint64_t d1, uint64_t d2,
                          uint64_t d3, uint64_t d4, uint64_t resp[5])
{
    if (spId == 0u) return -19;
    const uint64_t ids = (static_cast<uint64_t>(gFp.hostId) << 16) | static_cast<uint64_t>(spId);
    uint64_t out[8] = {};
    /* MiTEE DTS specifies binding-core = <2..9>; run on CPU 2 */
    smcOnCpu(2, kFfaDirectReq64, ids, 0ULL, d0, d1, d2, d3, d4, out);
    for (uint32_t r = 0u; r < 128u && static_cast<uint32_t>(out[0]) == static_cast<uint32_t>(kFfaInterrupt32); ++r) {
        smcOnCpu(2, kFfaRun32, out[1], 0, 0, 0, 0, 0, 0, out);
    }
    if (out[0] == kFfaDirectResp64) {
        if (resp) {
            resp[0] = out[3];
            resp[1] = out[4];
            resp[2] = out[5];
            resp[3] = out[6];
            resp[4] = out[7];
        }
        return 0;
    }
    if (static_cast<uint32_t>(out[0]) == static_cast<uint32_t>(kFfaError32)) {
        return static_cast<int32_t>(static_cast<uint32_t>(out[2]));
    }
    return -100;
}

static bool allocDmaPage(uint32_t sz, IOBufferMemoryDescriptor **outDesc, uint64_t *outPa, uint8_t **outVa)
{
    IOBufferMemoryDescriptor *d = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, kIODirectionInOut | kIOMemoryPhysicallyContiguous, sz, 0x00000000FFFFF000ULL);
    if (!d) return false;
    if (d->prepare(kIODirectionInOut) != kIOReturnSuccess) {
        d->release();
        return false;
    }
    IOByteCount segLen = 0;
    uint64_t pa = static_cast<uint64_t>(d->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone));
    uint8_t *va = static_cast<uint8_t *>(d->getBytesNoCopy());
    if (!pa || !va || segLen < sz) {
        d->complete(kIODirectionInOut);
        d->release();
        return false;
    }
    memset(va, 0, sz);
    cleanInvalidateRange(va, sz);
    *outDesc = d;
    *outPa = pa;
    if (outVa) *outVa = va;
    return true;
}

static uint8_t *mapPhysRam(uint64_t pa, uint64_t sz, bool cacheable, IOMemoryDescriptor **outDesc, IOMemoryMap **outMap)
{
    IOMemoryDescriptor *d = IOMemoryDescriptor::withPhysicalAddress(
        static_cast<IOPhysicalAddress>(pa), static_cast<IOByteCount>(sz), kIODirectionInOut);
    if (!d) return nullptr;
    /* MiTEE static SHM (0xa0a00000..0xa0e00000) is mapped Normal WB Inner-Shareable by MiTEE
     * (Linux MEMREMAP_WB); map it kIOMapCopybackCache so both worlds share coherent NS WB cache
     * lines and DC CIVAC works cleanly. Keep memlog WriteCombine (Device-GRE). */
    IOOptionBits opt = kIOMapAnywhere | (cacheable ? kIOMapCopybackCache : kIOMapWriteCombineCache);
    IOMemoryMap *m = d->map(opt);
    if (!m && cacheable) {
        m = d->map(kIOMapAnywhere | kIOMapWriteCombineCache);
    }
    if (!m) {
        d->release();
        return nullptr;
    }
    *outDesc = d;
    *outMap = m;
    return reinterpret_cast<uint8_t *>(m->getVirtualAddress());
}

static void shmWriteCoherent(uint8_t *dst, const void *src, size_t n)
{
    memcpy(dst, src, n);
    cleanInvalidateRange(dst, n);
}

static void shmZeroCoherent(uint8_t *dst, size_t n)
{
    memset(dst, 0, n);
    cleanInvalidateRange(dst, n);
}

static void shmReadCoherent(void *dst, uint8_t *src, size_t n)
{
    cleanInvalidateRange(src, n);
    memcpy(dst, src, n);
}

static void wcReadBytes(void *dst, const volatile uint8_t *src, size_t n)
{
    auto *d = static_cast<uint8_t *>(dst);
    __asm__ volatile("dsb ld" ::: "memory");
    for (size_t i = 0u; i < n; ++i) d[i] = src[i];
}

static void refreshReeHwRo()
{
    if (!gFp.gpio5) {
        vm_offset_t va = ml_io_map(static_cast<vm_offset_t>(kGpioPeriPagePa), 0x1000u);
        if (va) {
            volatile uint8_t *g5 = reinterpret_cast<volatile uint8_t *>(va) + kGpio5Off;
            gFp.gpio5Ver = rd32(g5, kGpioVer);
            gFp.gpio5 = g5;
        }
    }
    if (!gFp.gpio0) {
        vm_offset_t va = ml_io_map(static_cast<vm_offset_t>(kGpio0PagePa), 0x1000u);
        if (va) {
            gFp.gpio0 = reinterpret_cast<volatile uint8_t *>(va);
        }
    }
    if (gFp.gpio5) {
        gFp.gpio5Ddr = rd32(gFp.gpio5, kGpioDdr);
        gFp.gpio5Ext = rd32(gFp.gpio5, kGpioExt);
    }
    if (gFp.gpio0) {
        uint32_t ext0 = rd32(gFp.gpio0, kGpioExt);
        jinghu_fp_irq_raw = (ext0 >> kFpIrqBit) & 1u;
    }
    uint8_t v = 0xFFu;
    if (jinghu_spmi_ch1_read8(kPmicHldo5Pwr, &v) == 0) gFp.hldo5Pwr = v;
    if (jinghu_spmi_ch1_read8(kPmicHldo5VsetCfg, &v) == 0) gFp.hldo5Vcfg = v;
    if (jinghu_spmi_ch1_read8(kPmicHldo5Vset, &v) == 0) gFp.hldo5Vset = v;
    if (jinghu_spmi_ch1_read8(kPmicMldo7Pwr, &v) == 0) gFp.mldo7Pwr = v;
    if (jinghu_spmi_ch1_read8(kPmicMldo7Vset, &v) == 0) gFp.mldo7Vset = v;
}

static void gpio5SetOutput(uint32_t bit, bool high)
{
    if (!gFp.gpio5 || bit >= 32u) return;
    if (bit < 16u) {
        wr32(gFp.gpio5, kGpioDr0, (1u << (bit + 16u)) | (high ? (1u << bit) : 0u));
    } else {
        uint32_t b = bit - 16u;
        wr32(gFp.gpio5, kGpioDr1, (1u << (b + 16u)) | (high ? (1u << b) : 0u));
    }
    uint32_t ddr = rd32(gFp.gpio5, kGpioDdr);
    wr32(gFp.gpio5, kGpioDdr, ddr | (1u << bit));
}

static int xsp1DirectReq(uint64_t fid, uint64_t d0, uint64_t d1, uint64_t *r0, uint64_t *r2)
{
    const uint64_t ids = (static_cast<uint64_t>(gFp.hostId) << 16) | static_cast<uint64_t>(kFfaXsp1Id);
    uint64_t out[8] = {};
    /* xsp1 (0x8001) runs on CPU 0 (matching JinghuGoodixTouch.cpp) */
    smcOnCpu(0, kFfaDirectReq64, ids, 0ULL, fid, d0, d1, 0ULL, 0ULL, out);
    for (uint32_t r = 0u; r < 64u && static_cast<uint32_t>(out[0]) == static_cast<uint32_t>(kFfaInterrupt32); ++r) {
        smcOnCpu(0, kFfaRun32, out[1], 0, 0, 0, 0, 0, 0, out);
    }
    if (out[0] != kFfaDirectResp64) return -1;
    if (r0) *r0 = out[3];
    if (r2) *r2 = out[5];
    return 0;
}

static void fpConfigurePinmux()
{
    /* Exact dijun_live.dts xiaomi_fingerprint pinctrl-0..4:
     *   PAD_GPIO_163..165 (SPI1 CLK/MOSI/MISO): func=1 (SPI1), ds=1, pull=0
     *   PAD_GPIO_166 (SPI1_CS): func=0 (GPIO!! dijun ultrasonic TA drives SW CS!), ds=1, pull=0
     *   PAD_GPIO_162 (FP_RST):  func=0 (GPIO), ds=2, pull=0
     *   PAD_GPIO_005 (FP_IRQ):  func=0 (GPIO), ds=2, pull=2 (pull-down)
     *   PAD_GPIO_151 (LS_EN):   NS off 0x0054 (PERI_IOM/PERIL_IOC) -> func=0 (GPIO), ds=2, pull=0 */
    static const struct { uint32_t grp, func, ds, pull; const char *name; } kFpPins[6] = {
        {163u, 1u, 1u, 0u, "SPI1_CLK"},
        {164u, 1u, 1u, 0u, "SPI1_MOSI"},
        {165u, 1u, 1u, 0u, "SPI1_MISO"},
        {166u, 0u, 1u, 0u, "SPI1_CS_GPIO"},
        {162u, 0u, 2u, 0u, "FP_RST"},
        {  5u, 0u, 2u, 2u, "FP_IRQ"},
    };
    for (unsigned i = 0u; i < 6u; ++i) {
        uint64_t r = 0ULL, oldFn = 0ULL, newFn = 0ULL, oldCfg = 0ULL, newCfg = 0ULL;
        int rcFn = xsp1DirectReq(kFfaFidIocFnGet, kFpPins[i].grp, 0ULL, &r, &oldFn);
        if (rcFn == 0 && r == 0ULL) {
            uint32_t nv = (static_cast<uint32_t>(oldFn) & ~7u) | (kFpPins[i].func & 7u);
            (void)xsp1DirectReq(kFfaFidIocFnSet, kFpPins[i].grp, nv, &r, nullptr);
            (void)xsp1DirectReq(kFfaFidIocFnGet, kFpPins[i].grp, 0ULL, &r, &newFn);
        }
        int rcCfg = xsp1DirectReq(kFfaFidIocCfgGet, kFpPins[i].grp, 0ULL, &r, &oldCfg);
        if (rcCfg == 0 && r == 0ULL) {
            uint32_t nv = (static_cast<uint32_t>(oldCfg) & ~0xFCu) |
                          ((kFpPins[i].ds & 0xFu) << 4) | ((kFpPins[i].pull & 3u) << 2);
            (void)xsp1DirectReq(kFfaFidIocCfgSet, kFpPins[i].grp, nv, &r, nullptr);
            (void)xsp1DirectReq(kFfaFidIocCfgGet, kFpPins[i].grp, 0ULL, &r, &newCfg);
        }
        printf("[DIJUN_FP] pinmux %s(pin=%u): fn=0x%llx->0x%llx(rc=%d) cfg=0x%llx->0x%llx(rc=%d)\n",
               kFpPins[i].name, kFpPins[i].grp, oldFn, newFn, rcFn, oldCfg, newCfg, rcCfg);
    }

    /* Non-secure PAD_GPIO_151 (LS_EN): PERI_IOM+0x54 = GPIO(0), PERIL_IOC+0x54 = ds=2, pull=0 */
    static volatile uint8_t *sPeriIom = nullptr;
    static volatile uint8_t *sPerilIoc = nullptr;
    if (!sPeriIom) {
        vm_offset_t va = ml_io_map(static_cast<vm_offset_t>(kPeriIomPa), 0x1000u);
        if (va) sPeriIom = reinterpret_cast<volatile uint8_t *>(va);
    }
    if (!sPerilIoc) {
        vm_offset_t va = ml_io_map(static_cast<vm_offset_t>(kPerilIocPa), 0x1000u);
        if (va) sPerilIoc = reinterpret_cast<volatile uint8_t *>(va);
    }
    if (sPeriIom && sPerilIoc) {
        uint32_t oldFn = rd32(sPeriIom, kGpio151PadOff);
        uint32_t oldCfg = rd32(sPerilIoc, kGpio151PadOff);
        wr32(sPeriIom, kGpio151PadOff, oldFn & ~7u);
        wr32(sPerilIoc, kGpio151PadOff, (oldCfg & ~0xFCu) | (2u << 4));
        printf("[DIJUN_FP] pinmux LS_EN(pin=151): fn=0x%x->0x%x cfg=0x%x->0x%x\n",
               oldFn, rd32(sPeriIom, kGpio151PadOff), oldCfg, rd32(sPerilIoc, kGpio151PadOff));
    }
}

static int fpSensorPower(bool on)
{
    refreshReeHwRo();
    if (!on) {
        gpio5SetOutput(kFpRstBit, false);
        gpio5SetOutput(kFpLsEnBit, false);
        (void)jinghu_spmi_ch1_write8(kPmicHldo5Pwr, 0x00u);
        jinghu_fp_powered = 0u;
        refreshReeHwRo();
        printf("[DIJUN_FP] sensor OFF hldo5_pwr=0x%02x irq=%u\n", gFp.hldo5Pwr, jinghu_fp_irq_raw);
        return 0;
    }
    /* Power-on sequence matching xiaomi_fingerprint DTS (live_fdt.dts pinctrl-0..4):
     * 1. Switch SPI1_CLK/MOSI/MISO/CS (pins 163..166) -> SPI1, RST/LS_EN/IRQ -> GPIO
     * 2. LS_EN (GPIO_151) LOW, RST (GPIO_162) LOW
     * 3. HLDO5 = 3.30V (0x0A32=0x18, 0x0A33=0x18, 0x0A30=0x01)
     * 4. Settle 10ms, release RST HIGH, sample IRQ before/after */
    fpConfigurePinmux();
    gpio5SetOutput(kFpLsEnBit, false);
    gpio5SetOutput(kFpRstBit, false);
    /* dijun_live.dts: extension1_vreg = MLDO7 (1.8V), fp_3v3_vreg = HLDO5 (3.30V) */
    (void)jinghu_spmi_ch1_write8(kPmicMldo7VsetCfg, kPmicMldo7_1v80);
    (void)jinghu_spmi_ch1_write8(kPmicMldo7Vset, kPmicMldo7_1v80);
    (void)jinghu_spmi_ch1_write8(kPmicMldo7Pwr, 0x01u);
    int rc = jinghu_spmi_ch1_write8(kPmicHldo5VsetCfg, kPmicHldo5_3v30);
    if (rc == 0) rc = jinghu_spmi_ch1_write8(kPmicHldo5Vset, kPmicHldo5_3v30);
    if (rc == 0) rc = jinghu_spmi_ch1_write8(kPmicHldo5Pwr, 0x01u);
    IOSleep(10);
    refreshReeHwRo();
    gFp.irqBeforeRst = jinghu_fp_irq_raw;
    gpio5SetOutput(kFpRstBit, true);
    IOSleep(60); /* Match stock dijun fp_driver.c FP_IOC_RESET: fp_hw_reset(fp_dev, 60) */
    refreshReeHwRo();
    gFp.irqAfterRst = jinghu_fp_irq_raw;
    jinghu_fp_powered = (rc == 0 && (gFp.hldo5Pwr & 1u)) ? 1u : 0u;
    printf("[DIJUN_FP] sensor ON rc=%d hldo5=(pwr=0x%02x cfg=0x%02x vsel=0x%02x) mldo7=(pwr=0x%02x vsel=0x%02x) gpio5_ext=0x%08x irq=%u->%u\n",
           rc, gFp.hldo5Pwr, gFp.hldo5Vcfg, gFp.hldo5Vset, gFp.mldo7Pwr, gFp.mldo7Vset, gFp.gpio5Ext, gFp.irqBeforeRst, gFp.irqAfterRst);
    return rc;
}

static int fpSensorResetPulse()
{
    refreshReeHwRo();
    gFp.irqBeforeRst = jinghu_fp_irq_raw;
    gpio5SetOutput(kFpRstBit, false);
    IOSleep(10);
    gpio5SetOutput(kFpRstBit, true);
    IOSleep(60); /* Match stock dijun fp_driver.c fp_hw_reset(fp_dev, 60) */
    refreshReeHwRo();
    gFp.irqAfterRst = jinghu_fp_irq_raw;
    printf("[DIJUN_FP] sensor RST pulse gpio5_ext=0x%08x irq=%u->%u\n",
           gFp.gpio5Ext, gFp.irqBeforeRst, gFp.irqAfterRst);
    return 0;
}

static int ffaDiscoverAndHandshake()
{
    uint64_t out[8] = {};

    /* 1. FFA_VERSION & FFA_ID_GET */
    smcOnCpu(2, kFfaVersion32, 0x00010001ULL, 0, 0, 0, 0, 0, 0, out);
    if (static_cast<int32_t>(static_cast<uint32_t>(out[0])) < 0) {
        smcOnCpu(2, kFfaVersion32, 0x00010000ULL, 0, 0, 0, 0, 0, 0, out);
        if (static_cast<int32_t>(static_cast<uint32_t>(out[0])) < 0) {
            jinghu_fp_last_err = 0x101u;
            printf("[DIJUN_FP] FFA_VERSION failed out0=0x%llx\n", out[0]);
            return -1;
        }
    }
    gFp.ffaVer = static_cast<uint32_t>(out[0]);

    smcOnCpu(2, kFfaIdGet32, 0, 0, 0, 0, 0, 0, 0, out);
    if (static_cast<uint32_t>(out[0]) != static_cast<uint32_t>(kFfaSuccess32)) {
        jinghu_fp_last_err = 0x102u;
        printf("[DIJUN_FP] FFA_ID_GET failed out0=0x%llx\n", out[0]);
        return -2;
    }
    gFp.hostId = static_cast<uint16_t>(out[2] & 0xFFFFu);
    jinghu_fp_stage = 1u;

    /* 2. Map 4 KiB RX/TX buffers via FFA_RXTX_MAP_64 */
    if (!gFp.txBuf) {
        if (!allocDmaPage(0x4000u, &gFp.txBuf, &gFp.txPa, nullptr) ||
            !allocDmaPage(0x4000u, &gFp.rxBuf, &gFp.rxPa, nullptr)) {
            jinghu_fp_last_err = 0x103u;
            printf("[DIJUN_FP] RX/TX DMA alloc failed\n");
            return -3;
        }
        smcOnCpu(2, kFfaRxTxMap64, gFp.txPa, gFp.rxPa, 1ULL, 0, 0, 0, 0, out);
        if (static_cast<uint32_t>(out[0]) != static_cast<uint32_t>(kFfaSuccess32)) {
            /* If bootloader left an old RX/TX mapping, unmap and retry once */
            int32_t err1 = static_cast<int32_t>(static_cast<uint32_t>(out[2]));
            smcOnCpu(2, kFfaRxTxUnmap32, static_cast<uint64_t>(gFp.hostId) << 16, 0, 0, 0, 0, 0, 0, out);
            smcOnCpu(2, kFfaRxTxMap64, gFp.txPa, gFp.rxPa, 1ULL, 0, 0, 0, 0, out);
            if (static_cast<uint32_t>(out[0]) != static_cast<uint32_t>(kFfaSuccess32)) {
                gFp.rxtxMapRc = static_cast<int32_t>(static_cast<uint32_t>(out[2]));
                printf("[DIJUN_FP] FFA_RXTX_MAP failed err1=%d err2=%d\n", err1, gFp.rxtxMapRc);
            } else {
                gFp.rxtxMapRc = 0;
            }
        } else {
            gFp.rxtxMapRc = 0;
        }
    }

    /* 3. FFA_PARTITION_INFO_GET (UUID=0 -> list all Secure Partitions) */
    if (gFp.rxtxMapRc == 0 && gFp.rxBuf) {
        uint8_t *rxVa = static_cast<uint8_t *>(gFp.rxBuf->getBytesNoCopy());
        memset(rxVa, 0, 4096u);
        cleanInvalidateRange(rxVa, 4096u);
        smcOnCpu(2, kFfaPartInfoGet32, 0, 0, 0, 0, 0, 0, 0, out);
        if (static_cast<uint32_t>(out[0]) == static_cast<uint32_t>(kFfaSuccess32)) {
            gFp.partGetRc = 0;
            uint32_t cnt = static_cast<uint32_t>(out[2]);
            uint32_t esz = static_cast<uint32_t>(out[3]);
            if (esz == 0u) esz = 8u; /* FF-A v1.0 fallback */
            gFp.partCount = cnt;
            gFp.partEntrySize = esz;
            cleanInvalidateRange(rxVa, 4096u);
            uint32_t store = (cnt < 8u) ? cnt : 8u;
            for (uint32_t i = 0u; i < store; ++i) {
                const uint8_t *ep = rxVa + i * esz;
                FfaPartInfoV11 pi = {};
                memcpy(&pi, ep, (esz < sizeof(pi)) ? esz : sizeof(pi));
                gFp.parts[i] = pi;
                printf("[DIJUN_FP] SP[%u] id=0x%04x ctx=%u props=0x%08x uuid=%08x-%08x-%08x-%08x\n",
                       i, pi.id, pi.exec_ctx, pi.props,
                       pi.uuid[0], pi.uuid[1], pi.uuid[2], pi.uuid[3]);
                if (esz >= 24u &&
                    pi.uuid[0] == kMiteeUuidW1 && pi.uuid[1] == kMiteeUuidW2 &&
                    pi.uuid[2] == kMiteeUuidW3 && pi.uuid[3] == kMiteeUuidW4) {
                    gFp.miteeSpId = pi.id;
                }
            }
            smcOnCpu(2, kFfaRxRelease32, 0, 0, 0, 0, 0, 0, 0, out);
        } else {
            gFp.partGetRc = static_cast<int32_t>(static_cast<uint32_t>(out[2]));
            printf("[DIJUN_FP] FFA_PARTITION_INFO_GET(all) failed rc=%d\n", gFp.partGetRc);
        }

        /* Explicit query by MiTEE UUID if not already matched (e.g. FF-A v1.0 8-byte entries) */
        if (gFp.miteeSpId == 0u) {
            memset(rxVa, 0, 4096u);
            cleanInvalidateRange(rxVa, 4096u);
            smcOnCpu(2, kFfaPartInfoGet32,
                     kMiteeUuidW1, kMiteeUuidW2, kMiteeUuidW3, kMiteeUuidW4, 0, 0, 0, out);
            if (static_cast<uint32_t>(out[0]) == static_cast<uint32_t>(kFfaSuccess32) && out[2] >= 1ULL) {
                cleanInvalidateRange(rxVa, 4096u);
                uint16_t id = 0u;
                memcpy(&id, rxVa, sizeof(id));
                gFp.miteeSpId = id;
                printf("[DIJUN_FP] MiTEE UUID match -> SP id=0x%04x (cnt=%llu esz=%llu)\n",
                       id, out[2], out[3]);
                smcOnCpu(2, kFfaRxRelease32, 0, 0, 0, 0, 0, 0, 0, out);
            } else {
                printf("[DIJUN_FP] MiTEE UUID query out0=0x%llx err=%lld\n",
                       out[0], static_cast<long long>(static_cast<int32_t>(out[2])));
            }
        }
    }

    if (gFp.miteeSpId == 0u) {
        jinghu_fp_last_err = 0x104u;
        return -4;
    }
    jinghu_fp_mitee_sp = gFp.miteeSpId;
    jinghu_fp_stage = 2u;

    /* 4. Call 0x0a: MITEE_FFA_GET_SHM_CONFIG */
    uint64_t resp[5] = {};
    gFp.shmCallRc = miteeDirectReq(gFp.miteeSpId, kMiteeCmdGetShm, 0, 0, 0, 0, resp);
    if (gFp.shmCallRc == 0) {
        gFp.shmPa = resp[0];
        gFp.shmSz = resp[1];
        gFp.shmStatus = resp[2];
        printf("[DIJUN_FP] Call 0x0a SHM: pa=0x%llx sz=0x%llx st=%llu\n",
               gFp.shmPa, gFp.shmSz, gFp.shmStatus);
        if (gFp.shmStatus == 1ULL && gFp.shmPa != 0ULL && gFp.shmSz >= 0x2000ULL) {
            uint64_t paAlign = (gFp.shmPa + 0xFFFULL) & ~0xFFFULL;
            uint64_t endAlign = (gFp.shmPa + gFp.shmSz) & ~0xFFFULL;
            uint64_t szAlign = (endAlign > paAlign) ? (endAlign - paAlign) : 0ULL;
            uint64_t mapSz = (szAlign > 0x400000ULL) ? 0x400000ULL : szAlign;
            if (!gFp.shmVa && mapSz >= 0x2000ULL) {
                gFp.shmVa = mapPhysRam(paAlign, mapSz, true, &gFp.shmDesc, &gFp.shmMap);
                if (gFp.shmVa) {
                    gFp.shmPa = paAlign;
                    gFp.shmMappedSz = mapSz;
                    jinghu_fp_stage = 3u;
                }
            }
        }
    } else {
        printf("[DIJUN_FP] Call 0x0a SHM failed rc=%d\n", gFp.shmCallRc);
    }

    /* 5. Call 0x0b: MITEE_FFA_GET_MEMLOG */
    memset(resp, 0, sizeof(resp));
    gFp.logCallRc = miteeDirectReq(gFp.miteeSpId, kMiteeCmdGetMemlog, 0, 0, 0, 0, resp);
    if (gFp.logCallRc == 0) {
        gFp.logPa = resp[0];
        gFp.logSz = resp[1];
        printf("[DIJUN_FP] Call 0x0b MEMLOG: pa=0x%llx sz=0x%llx\n", gFp.logPa, gFp.logSz);
        if (gFp.logPa != 0ULL && gFp.logSz >= 0x1000ULL && gFp.logSz <= 0x2000000ULL) {
            uint64_t paAlign = (gFp.logPa + 0xFFFULL) & ~0xFFFULL;
            uint64_t endAlign = (gFp.logPa + gFp.logSz) & ~0xFFFULL;
            uint64_t szAlign = (endAlign > paAlign) ? (endAlign - paAlign) : 0ULL;
            if (!gFp.logVa && szAlign >= 0x1000ULL) {
                gFp.logVa = mapPhysRam(paAlign, szAlign, false, &gFp.logDesc, &gFp.logMap);
                if (gFp.logVa) {
                    gFp.logMappedSz = szAlign;
                    if (jinghu_fp_stage >= 3u) jinghu_fp_stage = 4u;
                }
            }
        }
    } else {
        printf("[DIJUN_FP] Call 0x0b MEMLOG failed rc=%d\n", gFp.logCallRc);
    }

    /* 6. Allocate 0x3000 B TX/RX ring buffer & register via Call 0x0c.
     * Verified from mitee_module.bin 0x6678..0x66b0 & 0x6d50/0x6e3c:
     *   RX (MiTEE->REE) = hdr @ +0x0000, slots @ +0x1000
     *   TX (REE->MiTEE) = hdr @ +0x0800, slots @ +0x2000 */
    if (!gFp.ringBuf) {
        if (allocDmaPage(kRingAllocBytes, &gFp.ringBuf, &gFp.ringPa, &gFp.ringVa)) {
            auto *rxHdr = reinterpret_cast<MiteeRingHdr *>(gFp.ringVa + 0x0000u);
            auto *txHdr = reinterpret_cast<MiteeRingHdr *>(gFp.ringVa + 0x0800u);
            rxHdr->head = 0ULL;
            rxHdr->tail = 0ULL;
            rxHdr->size = kRingSlots;
            txHdr->head = 0ULL;
            txHdr->tail = 0ULL;
            txHdr->size = kRingSlots;
            cleanInvalidateRange(gFp.ringVa, kRingQueueBytes);

            memset(resp, 0, sizeof(resp));
            gFp.ringCallRc = miteeDirectReq(gFp.miteeSpId, kMiteeCmdRegQueue,
                                            gFp.ringPa, kRingQueueBytes, 0, 0, resp);
            printf("[DIJUN_FP] Call 0x0c REG_QUEUE(pa=0x%llx sz=0x%x): rc=%d r0=0x%llx\n",
                   gFp.ringPa, kRingQueueBytes, gFp.ringCallRc, resp[0]);
            if (gFp.ringCallRc == 0 && jinghu_fp_stage >= 3u) {
                jinghu_fp_stage = 5u;
            }
        } else {
            gFp.ringCallRc = -12;
        }
    }

    return 0;
}

/* Stage 2: ARM FF-A v1.0/v1.1 dynamic memory sharing (FFA_MEM_SHARE / FFA_MEM_RECLAIM) */
static int ffaShareSlot(FfaShmAlloc *slot)
{
    if (!slot || !gFp.txBuf || gFp.rxtxMapRc != 0 || gFp.miteeSpId == 0u || slot->numChunks == 0u) {
        gFp.lastShareRc = -19;
        return -19;
    }
    uint8_t *tx = static_cast<uint8_t *>(gFp.txBuf->getBytesNoCopy());
    const bool isV11 = (gFp.ffaVer >= 0x00010001u);
    const uint32_t epOff = isV11 ? 48u : 32u;
    const uint32_t compOff = epOff + 16u;
    const uint32_t totalLen = compOff + 16u + slot->numChunks * 16u;
    if (totalLen > 4096u) {
        gFp.lastShareRc = -22;
        return -22;
    }

    memset(tx, 0, totalLen);
    /* Header: sender_id, Normal Write-Back Inner-Shareable (0x2F), flags=0, handle=0, tag=0 */
    const uint16_t senderId = gFp.hostId;
    const uint16_t memAttrs = 0x002Fu;
    const uint32_t epCount = 1u;
    memcpy(tx + 0u, &senderId, 2u);
    memcpy(tx + 2u, &memAttrs, 2u);
    if (isV11) {
        const uint32_t epMemSize = 16u;
        memcpy(tx + 24u, &epMemSize, 4u);
        memcpy(tx + 28u, &epCount, 4u);
        memcpy(tx + 32u, &epOff, 4u);
    } else {
        memcpy(tx + 28u, &epCount, 4u);
    }

    /* Endpoint memory access descriptor (16 bytes): receiver=MiTEE SP, perms=RW (0x02) */
    const uint16_t receiverId = gFp.miteeSpId;
    tx[epOff + 0u] = static_cast<uint8_t>(receiverId & 0xFFu);
    tx[epOff + 1u] = static_cast<uint8_t>((receiverId >> 8) & 0xFFu);
    tx[epOff + 2u] = 0x02u; /* FFA_MEM_RW (verified in mitee.ko:2f78) */
    tx[epOff + 3u] = 0x00u;
    memcpy(tx + epOff + 4u, &compOff, 4u);

    /* Composite memory region descriptor (4 KiB page granule) */
    uint32_t totalPages4k = 0u;
    for (uint32_t i = 0u; i < slot->numChunks; ++i) {
        uint32_t pg = slot->chunkLen[i] >> 12;
        totalPages4k += pg;
        uint8_t *range = tx + compOff + 16u + i * 16u;
        memcpy(range + 0u, &slot->chunkPa[i], 8u);
        memcpy(range + 8u, &pg, 4u);
    }
    memcpy(tx + compOff + 0u, &totalPages4k, 4u);
    memcpy(tx + compOff + 4u, &slot->numChunks, 4u);
    cleanInvalidateRange(tx, totalLen);

    uint64_t out[8] = {};
    smcOnCpu(2, kFfaMemShare64, totalLen, totalLen, 0ULL, 0ULL, 0ULL, 0ULL, 0ULL, out);
    if (static_cast<uint32_t>(out[0]) == static_cast<uint32_t>(kFfaError32) &&
        static_cast<int32_t>(static_cast<uint32_t>(out[2])) == -1) {
        smcOnCpu(2, kFfaMemShare32, totalLen, totalLen, 0ULL, 0ULL, 0ULL, 0ULL, 0ULL, out);
    }
    for (uint32_t r = 0u; r < 64u && static_cast<uint32_t>(out[0]) == static_cast<uint32_t>(kFfaMemOpPause32); ++r) {
        smcOnCpu(2, kFfaMemOpResume32, out[2], out[3], 0ULL, 0ULL, 0ULL, 0ULL, 0ULL, out);
    }
    if (static_cast<uint32_t>(out[0]) == static_cast<uint32_t>(kFfaSuccess32)) {
        slot->handle = ((out[3] & 0xFFFFFFFFULL) << 32) | (out[2] & 0xFFFFFFFFULL);
        gFp.lastShareRc = 0;
        gFp.lastShareHandle = slot->handle;
        return 0;
    }
    int32_t err = (static_cast<uint32_t>(out[0]) == static_cast<uint32_t>(kFfaError32))
                      ? static_cast<int32_t>(static_cast<uint32_t>(out[2]))
                      : -100;
    gFp.lastShareRc = err;
    printf("[DIJUN_FP] FFA_MEM_SHARE failed: out0=0x%llx err=%d len=%u chunks=%u pgs4k=%u\n",
           out[0], err, totalLen, slot->numChunks, totalPages4k);
    return err;
}

static int ffaReclaimHandle(uint64_t handle)
{
    uint64_t out[8] = {};
    smcOnCpu(2, kFfaMemReclaim32, handle & 0xFFFFFFFFULL, handle >> 32, 0ULL, 0ULL, 0ULL, 0ULL, 0ULL, out);
    if (static_cast<uint32_t>(out[0]) == static_cast<uint32_t>(kFfaSuccess32)) {
        return 0;
    }
    int32_t err = (static_cast<uint32_t>(out[0]) == static_cast<uint32_t>(kFfaError32))
                      ? static_cast<int32_t>(static_cast<uint32_t>(out[2]))
                      : -100;
    printf("[DIJUN_FP] FFA_MEM_RECLAIM(0x%llx) failed: out0=0x%llx err=%d\n", handle, out[0], err);
    return err;
}

static void ffaReleaseSlotChunks(FfaShmAlloc *slot)
{
    if (!slot) return;
    for (uint32_t i = 0u; i < slot->numChunks; ++i) {
        if (slot->chunks[i]) {
            slot->chunks[i]->complete(kIODirectionInOut);
            slot->chunks[i]->release();
            slot->chunks[i] = nullptr;
        }
        slot->chunkPa[i] = 0ULL;
        slot->chunkVa[i] = nullptr;
        slot->chunkLen[i] = 0u;
    }
    slot->numChunks = 0u;
    slot->allocSize = 0u;
    slot->reqSize = 0u;
    slot->handle = 0ULL;
    slot->active = false;
}

static FfaShmAlloc *ffaFindShm(uint64_t handle)
{
    if (handle == 0ULL || handle == ~0ULL) return nullptr;
    for (uint32_t i = 0u; i < kMaxFfaShmSlots; ++i) {
        if (gFp.ffaShms[i].active && gFp.ffaShms[i].handle == handle) {
            return &gFp.ffaShms[i];
        }
    }
    return nullptr;
}

static int ffaAllocShm(size_t reqSize, uint64_t *outHandle)
{
    if (reqSize == 0u) reqSize = 4096u;
    if (reqSize > kMaxTaSizeBytes + 0x100000u) return -12;

    FfaShmAlloc *slot = nullptr;
    for (uint32_t i = 0u; i < kMaxFfaShmSlots; ++i) {
        if (!gFp.ffaShms[i].active) {
            slot = &gFp.ffaShms[i];
            break;
        }
    }
    if (!slot) {
        printf("[DIJUN_FP] ffaAllocShm: no free slots\n");
        return -12;
    }

    size_t want = (reqSize + 0x3FFFu) & ~static_cast<size_t>(0x3FFFu); /* 16 KiB aligned */
    size_t remain = want;
    slot->reqSize = reqSize;
    slot->allocSize = 0u;
    slot->numChunks = 0u;

    while (remain > 0u && slot->numChunks < kMaxFfaShmChunks) {
        uint32_t trySizes[4] = { 1048576u, 262144u, 65536u, 16384u };
        IOBufferMemoryDescriptor *d = nullptr;
        uint32_t gotLen = 0u;
        uint64_t gotPa = 0ULL;
        uint8_t *gotVa = nullptr;
        for (uint32_t ti = 0u; ti < 4u; ++ti) {
            uint32_t csz = trySizes[ti];
            if (csz > remain) {
                if (ti < 3u) continue;
                csz = static_cast<uint32_t>(remain);
            }
            if (csz < 16384u) csz = 16384u;
            IOBufferMemoryDescriptor *cand = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
                kernel_task, kIODirectionInOut | kIOMemoryPhysicallyContiguous, csz, 0x000000FFFFFFF000ULL);
            if (!cand) continue;
            if (cand->prepare(kIODirectionInOut) != kIOReturnSuccess) {
                cand->release();
                continue;
            }
            IOByteCount segLen = 0;
            uint64_t pa = static_cast<uint64_t>(cand->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone));
            uint8_t *va = static_cast<uint8_t *>(cand->getBytesNoCopy());
            if (!pa || !va || segLen < csz) {
                cand->complete(kIODirectionInOut);
                cand->release();
                continue;
            }
            memset(va, 0, csz);
            cleanInvalidateRange(va, csz);
            d = cand;
            gotLen = csz;
            gotPa = pa;
            gotVa = va;
            break;
        }
        if (!d) {
            printf("[DIJUN_FP] ffaAllocShm(%zu): alloc failed with %zu remaining (chunks=%u)\n",
                   reqSize, remain, slot->numChunks);
            ffaReleaseSlotChunks(slot);
            return -12;
        }
        uint32_t idx = slot->numChunks++;
        slot->chunks[idx] = d;
        slot->chunkPa[idx] = gotPa;
        slot->chunkVa[idx] = gotVa;
        slot->chunkLen[idx] = gotLen;
        slot->allocSize += gotLen;
        remain = (remain > gotLen) ? (remain - gotLen) : 0u;
    }

    if (remain > 0u) {
        printf("[DIJUN_FP] ffaAllocShm(%zu): exceeded max chunks (%u)\n", reqSize, kMaxFfaShmChunks);
        ffaReleaseSlotChunks(slot);
        return -12;
    }

    int rc = ffaShareSlot(slot);
    if (rc != 0) {
        ffaReleaseSlotChunks(slot);
        return rc;
    }
    slot->active = true;
    if (outHandle) *outHandle = slot->handle;
    printf("[DIJUN_FP] ffaAllocShm(%zu -> %zu, chunks=%u) -> handle=0x%llx\n",
           reqSize, slot->allocSize, slot->numChunks, slot->handle);
    return 0;
}

static int ffaFreeShm(uint64_t handle)
{
    FfaShmAlloc *slot = ffaFindShm(handle);
    if (!slot) return -2;
    int rc = ffaReclaimHandle(handle);
    /* Only release backing pages if reclaim succeeded; otherwise avoid UAF in Secure World */
    if (rc == 0) {
        ffaReleaseSlotChunks(slot);
    } else {
        slot->active = false;
    }
    return rc;
}

static size_t ffaCopyToShm(FfaShmAlloc *slot, const void *src, size_t len)
{
    if (!slot || !src || len == 0u) return 0u;
    const auto *s = static_cast<const uint8_t *>(src);
    size_t done = 0u;
    for (uint32_t i = 0u; i < slot->numChunks && done < len; ++i) {
        size_t take = (len - done < slot->chunkLen[i]) ? (len - done) : slot->chunkLen[i];
        memcpy(slot->chunkVa[i], s + done, take);
        cleanInvalidateRange(slot->chunkVa[i], take);
        done += take;
    }
    return done;
}

static size_t ffaCopyFromShm(FfaShmAlloc *slot, void *dst, size_t len)
{
    if (!slot || !dst || len == 0u) return 0u;
    auto *d = static_cast<uint8_t *>(dst);
    size_t done = 0u;
    for (uint32_t i = 0u; i < slot->numChunks && done < len; ++i) {
        size_t take = (len - done < slot->chunkLen[i]) ? (len - done) : slot->chunkLen[i];
        cleanInvalidateRange(slot->chunkVa[i], take);
        memcpy(d + done, slot->chunkVa[i], take);
        done += take;
    }
    return done;
}

/* Stage 2: Static SHM pool allocator for MiTEE RPC SHM_ALLOC / SHM_FREE / LOAD_TA
 * Verified from mitee_svc.elf get_rpc_alloc_res (0x4270c) & rpc_load (0x441b0..0x443a8):
 *   - get_rpc_alloc_res requires attr == OPTEE_MSG_ATTR_TYPE_TMEM_OUTPUT (0x0A),
 *     a = PA inside static SHM pool (0xa0a00000..0xa0e00000), b = size, c = cookie.
 *   - rpc_load allocates 0x40000 (256 KiB) and streams the TA in chunks with p2.a = offset. */
static int staticRpcAlloc(size_t reqSize, uint64_t *outPa, uint64_t *outCookie)
{
    if (!gFp.shmVa || gFp.shmMappedSz <= kStaticRpcBaseOff + 0x1000ULL) return -19;
    if (reqSize == 0u) reqSize = 4096u;
    size_t aligned = (reqSize + 0xFFFu) & ~static_cast<size_t>(0xFFFu);

    /* Recycle bump pointer whenever all slots are free */
    bool anyActive = false;
    StaticRpcSlot *freeSlot = nullptr;
    for (uint32_t i = 0u; i < kMaxStaticRpcSlots; ++i) {
        if (gFp.staticRpc[i].active) {
            anyActive = true;
        } else if (!freeSlot) {
            freeSlot = &gFp.staticRpc[i];
        }
    }
    if (!anyActive) {
        gFp.staticRpcNextOff = kStaticRpcBaseOff;
    }
    if (!freeSlot) return -12;

    /* First-fit check: if bump pointer overflows, scan gaps or fail */
    uint64_t chosenOff = gFp.staticRpcNextOff;
    if (chosenOff + aligned > gFp.shmMappedSz) {
        bool found = false;
        for (uint64_t cand = kStaticRpcBaseOff; cand + aligned <= gFp.shmMappedSz; cand += 0x1000ULL) {
            bool overlap = false;
            for (uint32_t i = 0u; i < kMaxStaticRpcSlots; ++i) {
                if (!gFp.staticRpc[i].active) continue;
                uint64_t s0 = gFp.staticRpc[i].off;
                uint64_t s1 = s0 + gFp.staticRpc[i].alignedSize;
                if (!(cand + aligned <= s0 || cand >= s1)) {
                    overlap = true;
                    cand = (s1 - 0x1000ULL);
                    break;
                }
            }
            if (!overlap) {
                chosenOff = cand;
                found = true;
                break;
            }
        }
        if (!found) return -12;
    } else {
        gFp.staticRpcNextOff = chosenOff + aligned;
    }

    freeSlot->active = true;
    freeSlot->cookie = gFp.staticRpcNextCookie++;
    freeSlot->off = chosenOff;
    freeSlot->pa = gFp.shmPa + chosenOff;
    freeSlot->size = reqSize;
    freeSlot->alignedSize = aligned;
    shmZeroCoherent(gFp.shmVa + chosenOff, aligned);
    if (outPa) *outPa = freeSlot->pa;
    if (outCookie) *outCookie = freeSlot->cookie;
    return 0;
}

static int staticRpcFree(uint64_t cookie)
{
    bool freed = false;
    bool anyActive = false;
    for (uint32_t i = 0u; i < kMaxStaticRpcSlots; ++i) {
        if (gFp.staticRpc[i].active && (gFp.staticRpc[i].cookie == cookie || gFp.staticRpc[i].pa == cookie)) {
            gFp.staticRpc[i].active = false;
            freed = true;
        }
        if (gFp.staticRpc[i].active) anyActive = true;
    }
    if (!anyActive) {
        gFp.staticRpcNextOff = kStaticRpcBaseOff;
    }
    return freed ? 0 : -2;
}

/* Xiaomi 15S Pro (dijun) Goodix Ultrasonic Fingerprint TA UUID:
 * a734ee00-d6a1-4244-aa50-7c99719e7b7f (verified in /odm/lib64/libgf_hal.so @ 0x1cd20) */
static constexpr uint8_t kGoodixFpTaUuid[16] = {
    0xa7u, 0x34u, 0xeeu, 0x00u, 0xd6u, 0xa1u, 0x42u, 0x44u,
    0xaau, 0x50u, 0x7cu, 0x99u, 0x71u, 0x9eu, 0x7bu, 0x7fu
};

/* Stage 3: In-kernel REE_FS implementation (OPTEE_RPC_CMD_FS = 2)
 * Verified against mitee_svc.elf (0x35080..0x35b30):
 *   0=OPEN, 1=CREATE, 2=CLOSE, 3=READ, 4=WRITE, 5=TRUNCATE, 6=REMOVE,
 *   7=RENAME, 8=OPENDIR, 9=CLOSEDIR, 10=READDIR, 11=FSYNC, 12(0xC)=WRITE_SYNC */
static bool reeFsReadStrParam(const OpteeMsgParam &p, char *dst, size_t dstCap)
{
    if (!dst || dstCap < 2u || !gFp.shmVa) return false;
    dst[0] = '\0';
    if (p.a < gFp.shmPa || p.b == 0ULL || p.a + p.b > gFp.shmPa + gFp.shmMappedSz) return false;
    size_t n = (p.b < dstCap - 1u) ? static_cast<size_t>(p.b) : (dstCap - 1u);
    shmReadCoherent(dst, gFp.shmVa + (p.a - gFp.shmPa), n);
    dst[n] = '\0';
    return dst[0] != '\0';
}

static int32_t reeFsFindFile(const char *name)
{
    if (!name || !name[0]) return -1;
    for (uint32_t i = 0u; i < kReeFsMaxFiles; ++i) {
        if (gFp.fsFiles[i].used && strncmp(gFp.fsFiles[i].name, name, kReeFsMaxNameLen) == 0) {
            return static_cast<int32_t>(i);
        }
    }
    return -1;
}

static int32_t reeFsAllocFd(int32_t fileIdx)
{
    for (uint32_t i = 0u; i < kReeFsMaxFds; ++i) {
        if (!gFp.fsFds[i].used) {
            gFp.fsFds[i].used = true;
            gFp.fsFds[i].fileIdx = fileIdx;
            return static_cast<int32_t>(i + 1u);
        }
    }
    return -1;
}

static ReeFsFile *reeFsGetByFd(uint64_t fdVal)
{
    if (fdVal == 0ULL || fdVal > kReeFsMaxFds) return nullptr;
    const auto &fd = gFp.fsFds[fdVal - 1ULL];
    if (!fd.used || fd.fileIdx < 0 || static_cast<uint32_t>(fd.fileIdx) >= kReeFsMaxFiles) return nullptr;
    ReeFsFile *f = &gFp.fsFiles[fd.fileIdx];
    return f->used ? f : nullptr;
}

static bool reeFsEnsureCap(ReeFsFile *f, uint32_t need)
{
    if (!f || need > kReeFsMaxFileBytes) return false;
    if (need <= f->cap) return true;
    uint32_t newCap = (f->cap == 0u) ? 4096u : f->cap;
    while (newCap < need) {
        newCap = (newCap <= kReeFsMaxFileBytes / 2u) ? (newCap * 2u) : kReeFsMaxFileBytes;
    }
    if (gFp.fsTotalBytes - f->cap + newCap > kReeFsMaxTotalBytes) return false;
    uint8_t *nb = static_cast<uint8_t *>(IOMallocData(newCap));
    if (!nb) return false;
    memset(nb, 0, newCap);
    if (f->data && f->size > 0u) {
        memcpy(nb, f->data, f->size);
    }
    if (f->data && f->cap > 0u) {
        IOFreeData(f->data, f->cap);
    }
    gFp.fsTotalBytes = gFp.fsTotalBytes - f->cap + newCap;
    f->data = nb;
    f->cap = newCap;
    return true;
}

static void reeFsFreeFile(uint32_t idx)
{
    if (idx >= kReeFsMaxFiles || !gFp.fsFiles[idx].used) return;
    ReeFsFile *f = &gFp.fsFiles[idx];
    if (f->data && f->cap > 0u) {
        IOFreeData(f->data, f->cap);
        gFp.fsTotalBytes = (gFp.fsTotalBytes >= f->cap) ? (gFp.fsTotalBytes - f->cap) : 0u;
    }
    f->data = nullptr;
    f->size = 0u;
    f->cap = 0u;
    f->name[0] = '\0';
    f->used = false;
    if (gFp.fsFileCount > 0u) gFp.fsFileCount--;
    for (uint32_t i = 0u; i < kReeFsMaxFds; ++i) {
        if (gFp.fsFds[i].used && gFp.fsFds[i].fileIdx == static_cast<int32_t>(idx)) {
            gFp.fsFds[i].used = false;
            gFp.fsFds[i].fileIdx = -1;
        }
    }
}

static void reeFsHandleRpc(OpteeMsgArg &rxArg)
{
    const uint64_t sub = rxArg.params[0].a;
    switch (sub) {
    case 0ULL: { /* OPTEE_MRF_OPEN */
        char name[kReeFsMaxNameLen];
        if (rxArg.num_params < 3u || !reeFsReadStrParam(rxArg.params[1], name, sizeof(name))) {
            rxArg.ret = 0xFFFF0006u; /* TEE_ERROR_BAD_PARAMETERS */
            return;
        }
        int32_t idx = reeFsFindFile(name);
        if (idx < 0) {
            rxArg.ret = 0xFFFF0008u; /* TEE_ERROR_ITEM_NOT_FOUND */
            return;
        }
        int32_t fd = reeFsAllocFd(idx);
        if (fd < 0) {
            rxArg.ret = 0xFFFF000Cu; /* TEE_ERROR_OUT_OF_MEMORY */
            return;
        }
        rxArg.params[2].a = static_cast<uint64_t>(fd);
        rxArg.ret = 0u;
        return;
    }
    case 1ULL: { /* OPTEE_MRF_CREATE */
        char name[kReeFsMaxNameLen];
        if (rxArg.num_params < 3u || !reeFsReadStrParam(rxArg.params[1], name, sizeof(name))) {
            rxArg.ret = 0xFFFF0006u;
            return;
        }
        if (reeFsFindFile(name) >= 0) {
            rxArg.ret = 0xFFFF000Au; /* TEE_ERROR_ACCESS_CONFLICT */
            return;
        }
        int32_t freeIdx = -1;
        for (uint32_t i = 0u; i < kReeFsMaxFiles; ++i) {
            if (!gFp.fsFiles[i].used) {
                freeIdx = static_cast<int32_t>(i);
                break;
            }
        }
        if (freeIdx < 0) {
            rxArg.ret = 0xFFFF000Cu;
            return;
        }
        int32_t fd = reeFsAllocFd(freeIdx);
        if (fd < 0) {
            rxArg.ret = 0xFFFF000Cu;
            return;
        }
        ReeFsFile *f = &gFp.fsFiles[freeIdx];
        f->used = true;
        strlcpy(f->name, name, sizeof(f->name));
        f->data = nullptr;
        f->size = 0u;
        f->cap = 0u;
        gFp.fsFileCount++;
        gFp.fsGen++;
        rxArg.params[2].a = static_cast<uint64_t>(fd);
        rxArg.ret = 0u;
        printf("[DIJUN_FP] REE_FS CREATE \"%s\" -> fd=%d (files=%u)\n", name, fd, gFp.fsFileCount);
        return;
    }
    case 2ULL: { /* OPTEE_MRF_CLOSE */
        uint64_t fdVal = rxArg.params[0].b;
        if (fdVal >= 1ULL && fdVal <= kReeFsMaxFds && gFp.fsFds[fdVal - 1ULL].used) {
            gFp.fsFds[fdVal - 1ULL].used = false;
            gFp.fsFds[fdVal - 1ULL].fileIdx = -1;
        }
        rxArg.ret = 0u;
        return;
    }
    case 3ULL: { /* OPTEE_MRF_READ */
        ReeFsFile *f = reeFsGetByFd(rxArg.params[0].b);
        if (!f || rxArg.num_params < 2u || !gFp.shmVa) {
            rxArg.ret = 0xFFFF0006u;
            return;
        }
        const uint64_t off = rxArg.params[0].c;
        const uint64_t dstPa = rxArg.params[1].a;
        const uint64_t cap = rxArg.params[1].b;
        if (cap > 0ULL && (dstPa < gFp.shmPa || dstPa + cap > gFp.shmPa + gFp.shmMappedSz)) {
            rxArg.ret = 0xFFFF0006u;
            return;
        }
        uint64_t avail = (off < f->size) ? (f->size - off) : 0ULL;
        uint64_t take = (avail < cap) ? avail : cap;
        if (take > 0ULL && f->data) {
            shmWriteCoherent(gFp.shmVa + (dstPa - gFp.shmPa), f->data + off, static_cast<size_t>(take));
        }
        rxArg.params[1].b = take;
        rxArg.ret = 0u;
        return;
    }
    case 4ULL:  /* OPTEE_MRF_WRITE */
    case 12ULL: { /* MiTEE WRITE_SYNC (0xC) */
        ReeFsFile *f = reeFsGetByFd(rxArg.params[0].b);
        if (!f || rxArg.num_params < 2u || !gFp.shmVa) {
            rxArg.ret = 0xFFFF0006u;
            return;
        }
        const uint64_t off = rxArg.params[0].c;
        const uint64_t srcPa = rxArg.params[1].a;
        const uint64_t len = rxArg.params[1].b;
        if (len > 0ULL && (srcPa < gFp.shmPa || srcPa + len > gFp.shmPa + gFp.shmMappedSz)) {
            rxArg.ret = 0xFFFF0006u;
            return;
        }
        if (off > kReeFsMaxFileBytes || len > kReeFsMaxFileBytes - off) {
            printf("[DIJUN_FP] REE_FS WRITE OOM: file=\"%s\" off=%llu len=%llu max=%u\n",
                   f->name, off, len, kReeFsMaxFileBytes);
            rxArg.ret = 0xFFFF000Cu;
            return;
        }
        uint32_t endPos = static_cast<uint32_t>(off + len);
        if (endPos > 0u && !reeFsEnsureCap(f, endPos)) {
            printf("[DIJUN_FP] REE_FS EnsureCap FAILED: file=\"%s\" endPos=%u total=%u\n",
                   f->name, endPos, gFp.fsTotalBytes);
            rxArg.ret = 0xFFFF000Cu;
            return;
        }
        if (len > 0ULL && f->data) {
            shmReadCoherent(f->data + off, gFp.shmVa + (srcPa - gFp.shmPa), static_cast<size_t>(len));
        }
        if (endPos > f->size) f->size = endPos;
        gFp.fsGen++;
        rxArg.ret = 0u;
        return;
    }
    case 5ULL: { /* OPTEE_MRF_TRUNCATE */
        ReeFsFile *f = reeFsGetByFd(rxArg.params[0].b);
        if (!f) {
            rxArg.ret = 0xFFFF0006u;
            return;
        }
        uint64_t newSz = rxArg.params[0].c;
        if (newSz > kReeFsMaxFileBytes) {
            rxArg.ret = 0xFFFF000Cu;
            return;
        }
        if (newSz > f->size) {
            if (!reeFsEnsureCap(f, static_cast<uint32_t>(newSz))) {
                rxArg.ret = 0xFFFF000Cu;
                return;
            }
            memset(f->data + f->size, 0, static_cast<size_t>(newSz - f->size));
        }
        f->size = static_cast<uint32_t>(newSz);
        gFp.fsGen++;
        rxArg.ret = 0u;
        return;
    }
    case 6ULL: { /* OPTEE_MRF_REMOVE */
        char name[kReeFsMaxNameLen];
        if (rxArg.num_params < 2u || !reeFsReadStrParam(rxArg.params[1], name, sizeof(name))) {
            rxArg.ret = 0xFFFF0006u;
            return;
        }
        int32_t idx = reeFsFindFile(name);
        if (idx < 0) {
            rxArg.ret = 0xFFFF0008u;
            return;
        }
        reeFsFreeFile(static_cast<uint32_t>(idx));
        gFp.fsGen++;
        rxArg.ret = 0u;
        return;
    }
    case 7ULL: { /* OPTEE_MRF_RENAME */
        char oldName[kReeFsMaxNameLen], newName[kReeFsMaxNameLen];
        if (rxArg.num_params < 3u ||
            !reeFsReadStrParam(rxArg.params[1], oldName, sizeof(oldName)) ||
            !reeFsReadStrParam(rxArg.params[2], newName, sizeof(newName))) {
            rxArg.ret = 0xFFFF0006u;
            return;
        }
        int32_t oldIdx = reeFsFindFile(oldName);
        if (oldIdx < 0) {
            rxArg.ret = 0xFFFF0008u;
            return;
        }
        int32_t dstIdx = reeFsFindFile(newName);
        if (dstIdx >= 0 && dstIdx != oldIdx) {
            if (rxArg.params[0].b == 0ULL) {
                rxArg.ret = 0xFFFF000Au; /* overwrite == 0 -> ACCESS_CONFLICT */
                return;
            }
            reeFsFreeFile(static_cast<uint32_t>(dstIdx));
        }
        strlcpy(gFp.fsFiles[oldIdx].name, newName, sizeof(gFp.fsFiles[oldIdx].name));
        gFp.fsGen++;
        rxArg.ret = 0u;
        return;
    }
    case 8ULL: { /* OPTEE_MRF_OPENDIR */
        if (rxArg.num_params < 3u) {
            rxArg.ret = 0xFFFF0006u;
            return;
        }
        for (uint32_t i = 0u; i < 4u; ++i) {
            if (!gFp.fsDirs[i].used) {
                gFp.fsDirs[i].used = true;
                gFp.fsDirs[i].cursor = 0u;
                rxArg.params[2].a = static_cast<uint64_t>(i + 1u);
                rxArg.ret = 0u;
                return;
            }
        }
        rxArg.ret = 0xFFFF000Cu;
        return;
    }
    case 9ULL: { /* OPTEE_MRF_CLOSEDIR */
        uint64_t d = rxArg.params[0].b;
        if (d >= 1ULL && d <= 4ULL) gFp.fsDirs[d - 1ULL].used = false;
        rxArg.ret = 0u;
        return;
    }
    case 10ULL: { /* OPTEE_MRF_READDIR */
        uint64_t d = rxArg.params[0].b;
        if (d < 1ULL || d > 4ULL || !gFp.fsDirs[d - 1ULL].used || rxArg.num_params < 2u || !gFp.shmVa) {
            rxArg.ret = 0xFFFF0006u;
            return;
        }
        auto &dir = gFp.fsDirs[d - 1ULL];
        while (dir.cursor < kReeFsMaxFiles && !gFp.fsFiles[dir.cursor].used) {
            dir.cursor++;
        }
        if (dir.cursor >= kReeFsMaxFiles) {
            rxArg.ret = 0xFFFF0008u; /* end of directory */
            return;
        }
        const char *fn = gFp.fsFiles[dir.cursor++].name;
        const size_t nlen = strlen(fn) + 1u;
        const uint64_t dstPa = rxArg.params[1].a;
        const uint64_t cap = rxArg.params[1].b;
        if (nlen > cap || dstPa < gFp.shmPa || dstPa + nlen > gFp.shmPa + gFp.shmMappedSz) {
            rxArg.ret = 0xFFFF000Du; /* TEE_ERROR_SHORT_BUFFER */
            return;
        }
        shmWriteCoherent(gFp.shmVa + (dstPa - gFp.shmPa), fn, nlen);
        rxArg.params[1].b = nlen;
        rxArg.ret = 0u;
        return;
    }
    case 11ULL: { /* MiTEE FSYNC (0xB) */
        rxArg.ret = 0u;
        return;
    }
    default:
        printf("[DIJUN_FP] REE_FS unknown sub=%llu\n", sub);
        rxArg.ret = 0xFFFF000Au; /* TEE_ERROR_NOT_SUPPORTED */
        return;
    }
}

static int miteeSubmitOpteeMsg(const OpteeMsgArg *reqArg, size_t argBytes, OpteeMsgArg *rspArg)
{
    if (!gFp.ringVa || gFp.ringCallRc != 0 || gFp.miteeSpId == 0u) return -19;
    if (argBytes > sizeof(((MiteeSlot *)0)->payload)) return -22;

    /* Verified from mitee_module.bin 0x6678..0x66b0 & 0x6d50/0x6e3c:
     *   RX (MiTEE->REE) = hdr @ +0x0000, slots @ +0x1000
     *   TX (REE->MiTEE) = hdr @ +0x0800, slots @ +0x2000 */
    auto *rxHdr   = reinterpret_cast<MiteeRingHdr *>(gFp.ringVa + 0x0000u);
    auto *txHdr   = reinterpret_cast<MiteeRingHdr *>(gFp.ringVa + 0x0800u);
    auto *rxSlots = reinterpret_cast<MiteeSlot *>(gFp.ringVa + 0x1000u);
    auto *txSlots = reinterpret_cast<MiteeSlot *>(gFp.ringVa + 0x2000u);

    uint32_t msgId = gFp.nextMsgId++;
    uint32_t txFlags = 1u; /* msg_type = 1 (OP-TEE normal call) */
    OpteeMsgArg curTx = {};
    memcpy(&curTx, reqArg, argBytes);
    size_t curTxBytes = argBytes;
    uint32_t totalLoops = 0u;

    for (unsigned rpcTurn = 0u; rpcTurn < 4096u; ++rpcTurn) {
        uint64_t head = txHdr->head % kRingSlots;
        uint64_t nextHead = (head + 1ULL) % kRingSlots;
        if (nextHead == txHdr->tail) return -16;

        clock_sec_t nowSec = 0;
        clock_nsec_t nowNsec = 0;
        clock_get_calendar_nanotime(&nowSec, &nowNsec);
        uint64_t tsSec = static_cast<uint64_t>(nowSec);

        MiteeSlot *slot = &txSlots[head];
        memset(slot, 0, sizeof(*slot));
        slot->magic = kRingMagic;
        slot->version = kRingVer;
        slot->reserved = 0u;
        slot->msg_id = msgId;
        slot->flags = txFlags;
        memcpy(slot->payload, &curTx, curTxBytes);
        memcpy(slot->payload + 224u, &tsSec, sizeof(tsSec));
        __asm__ volatile("dmb ishst" ::: "memory");
        __atomic_store_n(&txHdr->head, nextHead, __ATOMIC_RELEASE);
        cleanInvalidateRange(gFp.ringVa, kRingQueueBytes);

        uint64_t cmd = kMiteeCmdYieldCall;
        uint64_t resp[5] = {};
        uint32_t loops = 0u;
        for (; loops < 4096u; ++loops) {
            int rc = miteeDirectReq(gFp.miteeSpId, cmd, 0, 0, 0, 0, resp);
            if (rc != 0) {
                gFp.lastYieldCalls = totalLoops + loops + 1u;
                return rc;
            }
            if (resp[0] == 2ULL) {
                cmd = kMiteeCmdYieldResume;
                continue;
            }
            break;
        }
        totalLoops += loops + 1u;
        gFp.lastYieldCalls = totalLoops;

        cleanInvalidateRange(gFp.ringVa, kRingQueueBytes);
        uint64_t rxTail = rxHdr->tail % kRingSlots;
        uint64_t rxHead = __atomic_load_n(&rxHdr->head, __ATOMIC_ACQUIRE) % kRingSlots;
        if (rxTail == rxHead) {
            printf("[DIJUN_FP] RX ring empty after yield (turn=%u loops=%u r0=0x%llx)\n", rpcTurn, totalLoops, resp[0]);
            return -5;
        }

        MiteeSlot localRx = {};
        memcpy(&localRx, &rxSlots[rxTail], sizeof(localRx));
        memset(&rxSlots[rxTail], 0, sizeof(MiteeSlot));
        __atomic_store_n(&rxHdr->tail, (rxTail + 1ULL) % kRingSlots, __ATOMIC_RELEASE);
        cleanInvalidateRange(gFp.ringVa, kRingQueueBytes);

        gFp.lastRxFlags = localRx.flags;
        if (localRx.magic != kRingMagic || localRx.version != kRingVer) {
            printf("[DIJUN_FP] RX bad magic=0x%x ver=%u\n", localRx.magic, localRx.version);
            return -74;
        }

        OpteeMsgArg rxArg = {};
        memcpy(&rxArg, localRx.payload, sizeof(localRx.payload) < sizeof(rxArg) ? sizeof(localRx.payload) : sizeof(rxArg));
        if (localRx.flags == kRingRpcFlag) {
            const bool quietCmd = (rxArg.cmd == kOpteeRpcCmdGetTime || rxArg.cmd == kOpteeRpcCmdFs ||
                                   (rxArg.cmd == kOpteeRpcCmdLoadTa && rxArg.params[1].a != 0ULL));
            if (rpcTurn < 4u || !quietCmd) {
                printf("[DIJUN_FP] RX RPC[%u] id=%u cmd=%u n=%u p0=(0x%llx,0x%llx,0x%llx,0x%llx) p1=(0x%llx,0x%llx,0x%llx,0x%llx)\n",
                       rpcTurn, localRx.msg_id, rxArg.cmd, rxArg.num_params,
                       rxArg.params[0].attr, rxArg.params[0].a, rxArg.params[0].b, rxArg.params[0].c,
                       rxArg.params[1].attr, rxArg.params[1].a, rxArg.params[1].b, rxArg.params[1].c);
            }

            rxArg.ret_origin = 2u; /* TEEC_ORIGIN_COMMS */
            switch (rxArg.cmd) {
            case kOpteeRpcCmdShmAlloc: {
                size_t reqSz = static_cast<size_t>(rxArg.params[0].b);
                uint64_t pa = 0ULL, cookie = 0ULL;
                int arc = staticRpcAlloc(reqSz, &pa, &cookie);
                if (arc == 0) {
                    rxArg.params[0].attr = kOpteeAttrTmemOut; /* 0x0A: verified in mitee_svc.elf 0x42718 */
                    rxArg.params[0].a = pa;
                    rxArg.params[0].b = reqSz;
                    rxArg.params[0].c = cookie;
                    rxArg.ret = 0u;
                } else {
                    printf("[DIJUN_FP] RPC SHM_ALLOC(sz=0x%zx) FAILED rc=%d\n", reqSz, arc);
                    rxArg.ret = 0xFFFF000Cu; /* TEE_ERROR_OUT_OF_MEMORY */
                }
                break;
            }
            case kOpteeRpcCmdShmFree: {
                uint64_t cookie = rxArg.params[0].b;
                if (cookie == 0ULL) cookie = rxArg.params[0].c;
                int frc = staticRpcFree(cookie);
                if (frc != 0) (void)ffaFreeShm(cookie);
                rxArg.ret = 0u;
                break;
            }
            case kOpteeRpcCmdLoadTa: {
                uint8_t reqUuid[16] = {};
                memcpy(reqUuid + 0u, &rxArg.params[0].a, 8u);
                memcpy(reqUuid + 8u, &rxArg.params[0].b, 8u);
                const bool uuidOk = (memcmp(reqUuid, kGoodixFpTaUuid, 16u) == 0);
                const bool taReady = (gFp.taBuf != nullptr && gFp.taTotalSize > 0u && gFp.taWritten >= gFp.taTotalSize);
                if (!uuidOk || !taReady) {
                    if (!uuidOk) {
                        printf("[DIJUN_FP] RPC LOAD_TA: skipping non-GF UUID (p0.a=0x%llx p0.b=0x%llx)\n",
                               rxArg.params[0].a, rxArg.params[0].b);
                    } else {
                        printf("[DIJUN_FP] RPC LOAD_TA: TA not staged (%u/%u)\n", gFp.taWritten, gFp.taTotalSize);
                    }
                    rxArg.ret = 0xFFFF0008u; /* TEE_ERROR_ITEM_NOT_FOUND */
                } else if (rxArg.params[1].a == 0ULL || rxArg.params[1].b == 0ULL) {
                    /* Phase 1: report total TA binary length */
                    rxArg.params[1].b = gFp.taTotalSize;
                    rxArg.ret = 0u;
                    printf("[DIJUN_FP] RPC LOAD_TA Phase1 -> total=%u\n", gFp.taTotalSize);
                } else {
                    /* Phase 2..N: stream chunk at offset p2.a into static SHM p1.a (max p1.b bytes) */
                    const uint64_t dstPa = rxArg.params[1].a;
                    const uint64_t dstCap = rxArg.params[1].b;
                    const uint64_t fileOff = (rxArg.num_params >= 3u) ? rxArg.params[2].a : 0ULL;
                    if (gFp.shmVa && dstPa >= gFp.shmPa && dstPa + dstCap <= gFp.shmPa + gFp.shmMappedSz) {
                        uint64_t rem = (fileOff < gFp.taTotalSize) ? (gFp.taTotalSize - fileOff) : 0ULL;
                        uint64_t take = (rem < dstCap) ? rem : dstCap;
                        if (take > 0ULL) {
                            shmWriteCoherent(gFp.shmVa + (dstPa - gFp.shmPa), gFp.taBuf + fileOff, static_cast<size_t>(take));
                        }
                        rxArg.params[1].b = take;
                        rxArg.ret = 0u;
                        if (fileOff == 0ULL || fileOff + take >= gFp.taTotalSize) {
                            printf("[DIJUN_FP] RPC LOAD_TA chunk off=%llu take=%llu/%u pa=0x%llx\n",
                                   fileOff, take, gFp.taTotalSize, dstPa);
                        }
                    } else {
                        printf("[DIJUN_FP] RPC LOAD_TA bad dstPa=0x%llx cap=0x%llx\n", dstPa, dstCap);
                        rxArg.ret = 0xFFFF0006u; /* TEE_ERROR_BAD_PARAMETERS */
                    }
                }
                break;
            }
            case kOpteeRpcCmdGetTime: {
                clock_sec_t sec = 0;
                clock_nsec_t nsec = 0;
                clock_get_calendar_nanotime(&sec, &nsec);
                rxArg.params[0].a = static_cast<uint64_t>(sec);
                rxArg.params[0].b = static_cast<uint64_t>(nsec);
                rxArg.ret = 0u;
                break;
            }
            case kOpteeRpcCmdWait: {
                uint32_t ms = static_cast<uint32_t>(rxArg.params[0].a);
                if (ms > 5000u) ms = 5000u;
                if (ms > 0u) IOSleep(ms);
                rxArg.ret = 0u;
                break;
            }
            case kOpteeRpcCmdFs: {
                reeFsHandleRpc(rxArg);
                break;
            }
            default:
                rxArg.ret = 0xFFFF0008u; /* TEE_ERROR_ITEM_NOT_FOUND */
                break;
            }

            curTx = rxArg;
            curTxBytes = 32u + (rxArg.num_params <= 4u ? rxArg.num_params : 4u) * 32u;
            if (curTxBytes > sizeof(slot->payload)) curTxBytes = sizeof(slot->payload);
            msgId = localRx.msg_id;
            txFlags = 2u; /* RPC return */
            continue;
        }
        if (rspArg) {
            *rspArg = rxArg;
        }
        return 0;
    }
    return -62;
}

static int miteeCloseSessionById(uint32_t sessId, const char *label)
{
    if (sessId == 0u) return 0;
    OpteeMsgArg closeReq = {};
    OpteeMsgArg closeRsp = {};
    closeReq.cmd = kOpteeCmdCloseSession;
    closeReq.session = sessId;
    closeReq.num_params = 0u;
    int crc = miteeSubmitOpteeMsg(&closeReq, 32u, &closeRsp);
    printf("[DIJUN_FP] CLOSE_SESSION(%s id=%u): rc=%d ret=0x%08x\n",
           label, sessId, crc, closeRsp.ret);
    return crc;
}

static int miteeOpenTaSession(const uint8_t uuid[16], uint32_t loginBe, const char *caPath, const char *label, bool keepOpen, uint32_t *outSess)
{
    if (!gFp.shmVa || gFp.shmMappedSz < 0x2000u || !gFp.ringVa || gFp.ringCallRc != 0) {
        gFp.lastSessRc = -19;
        return -19;
    }
    uint8_t *b0Va = gFp.shmVa + 0x1000u;
    uint64_t b0Pa = gFp.shmPa + 0x1000u;
    uint8_t *b1Va = gFp.shmVa + 0x1100u;
    uint64_t b1Pa = gFp.shmPa + 0x1100u;

    shmZeroCoherent(b0Va, 64u);
    memcpy(b0Va, uuid, 16u);
    /* client_uuid[16..31] = 0; login[32..35] is big-endian (verified in ta_mgr.elf 0x2ed38: rev w25, w15) */
    uint8_t loginBytes[4] = {
        static_cast<uint8_t>((loginBe >> 24) & 0xFFu),
        static_cast<uint8_t>((loginBe >> 16) & 0xFFu),
        static_cast<uint8_t>((loginBe >> 8) & 0xFFu),
        static_cast<uint8_t>(loginBe & 0xFFu),
    };
    memcpy(b0Va + 32u, loginBytes, 4u);
    cleanInvalidateRange(b0Va, 64u);

    /* ta-mgr params[1] = { u32 uid=0; u32 len; char path[len+1] }, b = 8 + len */
    const char *path = (caPath && caPath[0]) ? caPath : "kernel";
    uint32_t pathLen = static_cast<uint32_t>(strlen(path));
    if (pathLen > 120u) pathLen = 120u;
    shmZeroCoherent(b1Va, 192u);
    const uint32_t caHdr[2] = { 0u, pathLen };
    memcpy(b1Va, caHdr, 8u);
    memcpy(b1Va + 8u, path, pathLen);
    b1Va[8u + pathLen] = '\0';
    cleanInvalidateRange(b1Va, 192u);

    OpteeMsgArg req = {};
    req.cmd = kOpteeCmdOpenSession;
    req.num_params = 2u;
    req.params[0].attr = kOpteeAttrMetaTmemIn;
    req.params[0].a = b0Pa;
    req.params[0].b = 36ULL;
    req.params[0].c = 1ULL;
    req.params[1].attr = kOpteeAttrMetaTmemIn;
    req.params[1].a = b1Pa;
    req.params[1].b = 8ULL + pathLen;
    req.params[1].c = 2ULL;

    OpteeMsgArg rsp = {};
    int rc = miteeSubmitOpteeMsg(&req, 32u + 2u * 32u, &rsp);
    gFp.lastSessRc = rc;
    gFp.lastSessTeeRet = rsp.ret;
    gFp.lastSessOrigin = rsp.ret_origin;
    gFp.lastSessId = rsp.session;
    printf("[DIJUN_FP] OPEN_SESSION(%s login=0x%08x keep=%u): rc=%d flags=0x%x ret=0x%08x origin=%u sess=%u loops=%u\n",
           label, loginBe, keepOpen ? 1u : 0u, rc, gFp.lastRxFlags, rsp.ret, rsp.ret_origin, rsp.session, gFp.lastYieldCalls);

    if (rc == 0 && rsp.ret == 0u && rsp.session != 0u) {
        jinghu_fp_sess_ok = 1u;
        jinghu_fp_stage = 6u;
        if (keepOpen) {
            if (outSess) *outSess = rsp.session;
        } else {
            (void)miteeCloseSessionById(rsp.session, label);
        }
    }
    return rc;
}

static int miteeTestSecbootSession(int variant)
{
    if (variant == 20) {
        if (gFp.gfSessId != 0u) {
            (void)miteeCloseSessionById(gFp.gfSessId, "gf_ta_old");
            gFp.gfSessId = 0u;
        }
        return miteeOpenTaSession(kGoodixFpTaUuid, 0x00000000u, "/vendor/bin/hw/mfp-daemon", "gf_ta", true, &gFp.gfSessId);
    }
    if (variant == 21) {
        if (gFp.gfSessId != 0u) {
            int rc = miteeCloseSessionById(gFp.gfSessId, "gf_ta");
            gFp.gfSessId = 0u;
            return rc;
        }
        return 0;
    }
    if (variant == 22) {
        uint64_t h = 0ULL;
        int rc = ffaAllocShm(4096u, &h);
        printf("[DIJUN_FP] FFA_SHARE_TEST alloc rc=%d handle=0x%llx\n", rc, h);
        if (rc == 0) {
            int frc = ffaFreeShm(h);
            printf("[DIJUN_FP] FFA_SHARE_TEST reclaim(0x%llx) rc=%d\n", h, frc);
        }
        return rc;
    }
    /* Default ctrl=1: TEEC_LOGIN_REE_KERNEL (0x80000000, verified in secboot_ta.elf 0x13128) */
    uint32_t login = (variant == 12) ? 0x00000000u : 0x80000000u;
    return miteeOpenTaSession(kSecbootTaUuid, login, "kernel", "secboot", false, nullptr);
}

static bool fpEnsureInvokeBufs(void)
{
    if (!gFp.invReqBuf) {
        gFp.invReqBuf = static_cast<uint8_t *>(IOMallocData(kFpInvokeMaxBuf));
        if (gFp.invReqBuf) memset(gFp.invReqBuf, 0, kFpInvokeMaxBuf);
    }
    if (!gFp.invRspBuf) {
        gFp.invRspBuf = static_cast<uint8_t *>(IOMallocData(kFpInvokeMaxBuf));
        if (gFp.invRspBuf) memset(gFp.invRspBuf, 0, kFpInvokeMaxBuf);
    }
    return (gFp.invReqBuf != nullptr && gFp.invRspBuf != nullptr);
}

static void fpInvokeWorker(void *, wait_result_t)
{
    if (gFp.lock) IOLockLock(gFp.lock);
    FpInvokeReqHdr reqHdr = gFp.invReqHdr;
    const uint32_t bufLen = (reqHdr.buf_len <= kFpInvokeMaxBuf) ? reqHdr.buf_len : kFpInvokeMaxBuf;

    FpInvokeRspHdr rspHdr = {};
    rspHdr.seq = gFp.invRspHdr.seq + 1u;

    if (gFp.gfSessId == 0u || !fpEnsureInvokeBufs()) {
        rspHdr.rc = -19;
        rspHdr.done = 1u;
        gFp.invRspHdr = rspHdr;
        gFp.invBusy = false;
        if (gFp.lock) IOLockUnlock(gFp.lock);
        return;
    }

    uint64_t shmHandle = 0ULL;
    FfaShmAlloc *shmSlot = nullptr;
    int rc = 0;

    if (bufLen > 0u && reqHdr.param_types != 2u) {
        rc = ffaAllocShm(bufLen, &shmHandle);
        if (rc == 0) {
            shmSlot = ffaFindShm(shmHandle);
            if (shmSlot) {
                ffaCopyToShm(shmSlot, gFp.invReqBuf, bufLen);
            }
        }
    }

    if (rc == 0) {
        OpteeMsgArg msg = {};
        OpteeMsgArg rsp = {};
        msg.cmd = kOpteeCmdInvoke;
        msg.func = reqHdr.cmd_id;
        msg.session = gFp.gfSessId;

        if (reqHdr.param_types == 1u) {
            msg.num_params = 0u;
        } else if (reqHdr.param_types == 2u && gFp.shmVa && (0x2000ULL + bufLen) <= kStaticRpcBaseOff) {
            /* Static TMEM mode: params match dijun libgf_hal.so::CaEntry::sendCommand (0x537):
             *   p0 = TMEM_INOUT(buf, len) @ +0x2000, p1 = VAL_INOUT(a, b),
             *   p2 = TMEM_IN(&localtime_ms, 8) @ +0x1F00 */
            uint8_t *tVa = gFp.shmVa + 0x2000u;
            uint64_t tPa = gFp.shmPa + 0x2000u;
            if (bufLen > 0u) shmWriteCoherent(tVa, gFp.invReqBuf, bufLen);
            clock_sec_t sec = 0; clock_usec_t usec = 0;
            clock_get_calendar_microtime(&sec, &usec);
            uint64_t timeMs = static_cast<uint64_t>(sec) * 1000ULL;
            shmWriteCoherent(gFp.shmVa + 0x1F00u, &timeMs, 8u);
            msg.num_params = 3u;
            msg.params[0].attr = kOpteeAttrTmemInOut;
            msg.params[0].a = (bufLen > 0u) ? tPa : 0ULL;
            msg.params[0].b = bufLen;
            msg.params[0].c = (bufLen > 0u) ? 3ULL : 0ULL;
            msg.params[1].attr = kOpteeAttrValInOut;
            msg.params[1].a = reqHdr.val_a;
            msg.params[1].b = reqHdr.val_b;
            msg.params[2].attr = kOpteeAttrTmemIn;
            msg.params[2].a = gFp.shmPa + 0x1F00u;
            msg.params[2].b = 8ULL;
            msg.params[2].c = 4ULL;
        } else {
            /* Exact libgf_hal.so::CaEntry::sendCommand layout (paramTypes=0x537):
             *   p0 = FMEM_INOUT (buf, len), p1 = VAL_INOUT (a, out_status), p2 = TMEM_IN (&timeMs, 8) */
            clock_sec_t sec = 0; clock_usec_t usec = 0;
            clock_get_calendar_microtime(&sec, &usec);
            uint64_t timeMs = static_cast<uint64_t>(sec) * 1000ULL;
            if (gFp.shmVa) shmWriteCoherent(gFp.shmVa + 0x1F00u, &timeMs, 8u);
            msg.num_params = 3u;
            msg.params[0].attr = kOpteeAttrFmemInOut;
            msg.params[0].a = 0ULL;
            msg.params[0].b = bufLen;
            msg.params[0].c = (shmSlot != nullptr) ? shmHandle : ~0ULL;
            msg.params[1].attr = kOpteeAttrValInOut;
            msg.params[1].a = reqHdr.val_a;
            msg.params[1].b = reqHdr.val_b;
            msg.params[2].attr = gFp.shmVa ? kOpteeAttrTmemIn : kOpteeAttrFmemIn;
            msg.params[2].a = gFp.shmVa ? (gFp.shmPa + 0x1F00u) : 0ULL;
            msg.params[2].b = gFp.shmVa ? 8ULL : 0ULL;
            msg.params[2].c = gFp.shmVa ? 4ULL : ~0ULL;
        }

        size_t msgBytes = 32u + msg.num_params * 32u;
        rc = miteeSubmitOpteeMsg(&msg, msgBytes, &rsp);
        rspHdr.rc = rc;
        rspHdr.tee_ret = rsp.ret;
        rspHdr.origin = rsp.ret_origin;
        rspHdr.val_a = static_cast<uint32_t>(rsp.params[1].a);
        rspHdr.val_b = static_cast<uint32_t>(rsp.params[1].b);
        rspHdr.buf_len = bufLen;
        if (rc == 0 && bufLen > 0u) {
            if (reqHdr.param_types == 2u && gFp.shmVa && (0x2000ULL + bufLen) <= kStaticRpcBaseOff) {
                shmReadCoherent(gFp.invRspBuf, gFp.shmVa + 0x2000u, bufLen);
            } else if (shmSlot) {
                ffaCopyFromShm(shmSlot, gFp.invRspBuf, bufLen);
            }
        }
        if (rc != 0 || rspHdr.tee_ret != 0u || reqHdr.val_a != 1016u) {
            printf("[DIJUN_FP] INVOKE(sess=%u cmd=%u sub=%u len=%u mode=%u): rc=%d tee=0x%08x orig=%u out=(%u,%u)\n",
                   gFp.gfSessId, reqHdr.cmd_id, reqHdr.val_a, bufLen, reqHdr.param_types,
                   rc, rspHdr.tee_ret, rspHdr.origin, rspHdr.val_a, rspHdr.val_b);
        }
    } else {
        rspHdr.rc = rc;
    }

    if (shmHandle != 0ULL) {
        (void)ffaFreeShm(shmHandle);
    }

    rspHdr.done = 1u;
    gFp.invRspHdr = rspHdr;
    gFp.invBusy = false;
    if (gFp.lock) IOLockUnlock(gFp.lock);
}

static void fpInitWorker(void *, wait_result_t)
{
    IOSleep(2500);
    IOLockLock(gFp.lock);
    refreshReeHwRo();
    (void)ffaDiscoverAndHandshake();
    printf("[DIJUN_FP] Stage-1 boot done: st=%u ffa=0x%x host=0x%x sp=0x%04x shm=0x%llx/0x%llx log=0x%llx/0x%llx ring=0x%llx(rc=%d) hldo5=0x%02x/0x%02x irq=%u\n",
           jinghu_fp_stage, gFp.ffaVer, gFp.hostId, gFp.miteeSpId,
           gFp.shmPa, gFp.shmSz, gFp.logPa, gFp.logSz, gFp.ringPa, gFp.ringCallRc,
           gFp.hldo5Pwr, gFp.hldo5Vset, jinghu_fp_irq_raw);
    IOLockUnlock(gFp.lock);
}

} /* anonymous namespace */

extern "C" void jinghu_fp_probe(void)
{
    jinghu_fp_sysctl_link_anchor();
    uint32_t en = 1u;
    if (PE_parse_boot_argn("jinghu-fp", &en, sizeof(en)) && en == 0u) {
        gFp.disabled = true;
        return;
    }
    if (gFp.started) return;
    gFp.started = true;
    if (!gFp.lock) gFp.lock = IOLockAlloc();
    thread_t th = nullptr;
    if (kernel_thread_start(fpInitWorker, nullptr, &th) == KERN_SUCCESS && th != nullptr) {
        thread_deallocate(th);
    }
}

extern "C" size_t jinghu_fp_format_status(char *out, size_t cap)
{
    if (!out || cap < 64u) return 0u;
    bool locked = (gFp.lock != nullptr) && IOLockTryLock(gFp.lock);
    if (locked) refreshReeHwRo();
    size_t pos = 0u;
    auto add = [&](int n) {
        if (n > 0) {
            size_t u = static_cast<size_t>(n);
            pos = (pos + u < cap) ? (pos + u) : (cap - 1u);
        }
    };
    add(snprintf(out + pos, cap - pos,
                 "fp stage=%u disabled=%u err=0x%x last_cmd=%d\n"
                 "ffa ver=0x%08x host=0x%04x rxtx_rc=%d part_rc=%d parts=%u(esz=%u) mitee_sp=0x%04x\n",
                 jinghu_fp_stage, gFp.disabled ? 1u : 0u, jinghu_fp_last_err, gFp.lastCmd,
                 gFp.ffaVer, gFp.hostId, gFp.rxtxMapRc, gFp.partGetRc,
                 gFp.partCount, gFp.partEntrySize, gFp.miteeSpId));
    uint32_t show = (gFp.partCount < 8u) ? gFp.partCount : 8u;
    for (uint32_t i = 0u; i < show && pos + 80u < cap; ++i) {
        const auto &p = gFp.parts[i];
        add(snprintf(out + pos, cap - pos,
                     "sp[%u] id=0x%04x ctx=%u props=0x%08x uuid=%08x-%08x-%08x-%08x\n",
                     i, p.id, p.exec_ctx, p.props,
                     p.uuid[0], p.uuid[1], p.uuid[2], p.uuid[3]));
    }
    add(snprintf(out + pos, cap - pos,
                 "mitee shm_rc=%d shm=0x%llx/0x%llx(st=%llu,map=0x%llx) log_rc=%d log=0x%llx/0x%llx ring_rc=%d ring=0x%llx\n"
                 "sess ok=%u rc=%d flags=0x%x ret=0x%08x origin=%u id=%u loops=%u gf_sess=%u\n"
                 "stage2 ta=%u/%u share=(rc=%d,h=0x%llx) inv=(busy=%u,seq=%u,rc=%d,tee=0x%08x,out=%u) fs=(files=%u,bytes=%u,gen=%u)\n"
                 "hw hldo5=(pwr=0x%02x cfg=0x%02x vsel=0x%02x) mldo7=(pwr=0x%02x vsel=0x%02x) gpio5(ver=0x%08x ddr=0x%08x ext=0x%08x) irq=%u(rst:%u->%u) pwr=%u\n",
                 gFp.shmCallRc, gFp.shmPa, gFp.shmSz, gFp.shmStatus, gFp.shmMappedSz,
                 gFp.logCallRc, gFp.logPa, gFp.logSz, gFp.ringCallRc, gFp.ringPa,
                 jinghu_fp_sess_ok, gFp.lastSessRc, gFp.lastRxFlags,
                 gFp.lastSessTeeRet, gFp.lastSessOrigin, gFp.lastSessId, gFp.lastYieldCalls, gFp.gfSessId,
                 gFp.taWritten, gFp.taTotalSize, gFp.lastShareRc, gFp.lastShareHandle,
                 gFp.invBusy ? 1u : 0u, gFp.invRspHdr.seq, gFp.invRspHdr.rc, gFp.invRspHdr.tee_ret, gFp.invRspHdr.val_b,
                 gFp.fsFileCount, gFp.fsTotalBytes, gFp.fsGen,
                 gFp.hldo5Pwr, gFp.hldo5Vcfg, gFp.hldo5Vset, gFp.mldo7Pwr, gFp.mldo7Vset,
                 gFp.gpio5Ver, gFp.gpio5Ddr, gFp.gpio5Ext,
                 jinghu_fp_irq_raw, gFp.irqBeforeRst, gFp.irqAfterRst, jinghu_fp_powered));
    if (locked) IOLockUnlock(gFp.lock);
    return pos;
}

extern "C" size_t jinghu_fp_format_memlog(char *out, size_t cap)
{
    if (!out || cap < 128u) return 0u;
    bool locked = (gFp.lock != nullptr) && IOLockTryLock(gFp.lock);
    if (!gFp.logVa || gFp.logMappedSz < 0x1000u) {
        size_t n = static_cast<size_t>(snprintf(out, cap, "memlog not mapped (rc=%d pa=0x%llx sz=0x%llx)\n",
                                                gFp.logCallRc, gFp.logPa, gFp.logSz));
        if (locked) IOLockUnlock(gFp.lock);
        return n;
    }
    uint64_t alloc = 0, put = 0, b_alloc = 0, b_put = 0;
    uint32_t sz = 0, b_sz = 0;
    const volatile uint8_t *lv = gFp.logVa;
    wcReadBytes(&alloc,   lv + 0x00, 8u);
    wcReadBytes(&put,     lv + 0x08, 8u);
    wcReadBytes(&sz,      lv + 0x10, 4u);
    wcReadBytes(&b_alloc, lv + 0x14, 8u);
    wcReadBytes(&b_put,   lv + 0x1C, 8u);
    wcReadBytes(&b_sz,    lv + 0x24, 4u);

    size_t pos = static_cast<size_t>(snprintf(
        out, cap, "memlog pa=0x%llx map=0x%llx alloc=%llu put=%llu sz=%u b_alloc=%llu b_put=%llu b_sz=%u\n",
        gFp.logPa, gFp.logMappedSz, alloc, put, sz, b_alloc, b_put, b_sz));

    /* Dump up to remaining cap bytes from live ring data starting at +0x37E (or tail of put) */
    constexpr size_t kDataOff = 0x37Eu;
    if (gFp.logMappedSz > kDataOff + 16u && pos + 32u < cap) {
        size_t dataMax = static_cast<size_t>(gFp.logMappedSz - kDataOff);
        size_t ringSz = (sz > 0u && sz <= dataMax) ? sz : dataMax;
        size_t avail = (put < ringSz) ? static_cast<size_t>(put) : ringSz;
        size_t want = cap - pos - 2u;
        if (avail == 0u) avail = (ringSz < want) ? ringSz : want;
        size_t take = (avail < want) ? avail : want;
        size_t startOff = (put >= take && ringSz > 0u) ? static_cast<size_t>((put - take) % ringSz) : 0u;
        const volatile uint8_t *ring = lv + kDataOff;
        for (size_t i = 0u; i < take && pos + 1u < cap; ++i) {
            uint8_t c = ring[(startOff + i) % ringSz];
            if (c == '\n' || c == '\t' || (c >= 32u && c < 127u)) {
                out[pos++] = static_cast<char>(c);
            } else if (c != 0u) {
                out[pos++] = '.';
            }
        }
        out[pos] = '\0';
    }
    if (locked) IOLockUnlock(gFp.lock);
    return pos;
}

extern "C" int jinghu_buttons_trigger_fp_unlock(void) __attribute__((weak_import));
extern "C" int32_t native_aks_biometric_unlock_kernel(void) __attribute__((weak_import));
extern "C" int32_t minimal_acm_attach_verified_biometry_kernel(const uint8_t *acmBlob, size_t acmBlobLen) __attribute__((weak_import));
extern "C" void jinghu_dvfs_touch_kick(void) __attribute__((weak_import));

extern "C" int jinghu_fp_bio_unlock_sync(void)
{
    if (&jinghu_dvfs_touch_kick != nullptr) {
        jinghu_dvfs_touch_kick();
    }
    if (&native_aks_biometric_unlock_kernel == nullptr) {
        return -45; /* ENOTSUP */
    }
    int32_t aksRc = native_aks_biometric_unlock_kernel();
    if (aksRc != 0) {
        printf("[DIJUN_FP] native bio unlock refused (aks_rc=0x%x): BFU locked\n",
               static_cast<unsigned>(aksRc));
        return -1; /* EPERM */
    }
    printf("[DIJUN_FP] native AKS BioUnlocked armed (30s)\n");
    return 0;
}

extern "C" int jinghu_fp_acm_match_submit(const void *data, size_t len)
{
    if (!data || len < 16u || len > 256u) return -22;
    if (&minimal_acm_attach_verified_biometry_kernel == nullptr) {
        return -45; /* ENOTSUP */
    }
    int32_t rc = minimal_acm_attach_verified_biometry_kernel(static_cast<const uint8_t *>(data), len);
    printf("[DIJUN_FP] ACM biometry match len=%zu rc=%d\n", len, static_cast<int>(rc));
    return (rc == 0) ? 0 : -2;
}

static void fpCtrlWorker(void *arg, wait_result_t)
{
    const int value = static_cast<int>(reinterpret_cast<intptr_t>(arg));
    if (value == 30) {
        if (&jinghu_dvfs_touch_kick != nullptr) {
            jinghu_dvfs_touch_kick();
        }
        if (&native_aks_biometric_unlock_kernel != nullptr) {
            int32_t aksRc = native_aks_biometric_unlock_kernel();
            if (aksRc != 0) {
                printf("[DIJUN_FP] BFU locked (aks_rc=0x%x): password unlock required after boot\n",
                       static_cast<unsigned>(aksRc));
                return;
            }
        }
        if (&jinghu_buttons_trigger_fp_unlock != nullptr) {
            (void)jinghu_buttons_trigger_fp_unlock();
        }
        return;
    }
    if (gFp.lock) IOLockLock(gFp.lock);
    switch (value) {
    case 1:
    case 12:
    case 20:
    case 21:
    case 22:
        (void)miteeTestSecbootSession(value);
        break;
    case 2:
        (void)fpSensorPower(true);
        break;
    case 3:
        (void)fpSensorPower(false);
        break;
    case 4:
        (void)fpSensorResetPulse();
        break;
    case 5:
        (void)ffaDiscoverAndHandshake();
        break;
    case 6:
        gpio5SetOutput(kFpLsEnBit, true);
        IOSleep(5);
        (void)fpSensorResetPulse();
        break;
    case 7:
        fpConfigurePinmux();
        break;
    default:
        break;
    }
    if (gFp.lock) IOLockUnlock(gFp.lock);
}

extern "C" int jinghu_fp_control(int set, int value)
{
    if (!set) return gFp.lastCmd;
    if (gFp.disabled) return -1;
    gFp.lastCmd = value;
    /* Dispatch asynchronously so XNU global sysctl_lock is NEVER held across SMC/FF-A! */
    thread_t th = nullptr;
    if (kernel_thread_start(fpCtrlWorker, reinterpret_cast<void *>(static_cast<intptr_t>(value)), &th) == KERN_SUCCESS && th != nullptr) {
        thread_deallocate(th);
        return 0;
    }
    return -12;
}

extern "C" int jinghu_fp_ta_write_chunk(const void *data, size_t len)
{
    if (!data || len < 8u || gFp.disabled) return -22;
    uint32_t offset = 0u, totalSize = 0u;
    memcpy(&offset, static_cast<const uint8_t *>(data) + 0u, 4u);
    memcpy(&totalSize, static_cast<const uint8_t *>(data) + 4u, 4u);
    const size_t payloadLen = len - 8u;
    if (totalSize == 0u || totalSize > kMaxTaSizeBytes) return -22;
    if (offset > totalSize || payloadLen > totalSize - offset) return -22;

    if (gFp.lock) IOLockLock(gFp.lock);
    if (offset == 0u) {
        if (gFp.taBuf && gFp.taTotalSize != totalSize) {
            IOFreeData(gFp.taBuf, gFp.taTotalSize);
            gFp.taBuf = nullptr;
            gFp.taTotalSize = 0u;
            gFp.taWritten = 0u;
        }
        if (!gFp.taBuf) {
            gFp.taBuf = static_cast<uint8_t *>(IOMallocData(totalSize));
            if (!gFp.taBuf) {
                if (gFp.lock) IOLockUnlock(gFp.lock);
                return -12;
            }
            gFp.taTotalSize = totalSize;
        }
        gFp.taWritten = 0u;
    }
    if (!gFp.taBuf || gFp.taTotalSize != totalSize) {
        if (gFp.lock) IOLockUnlock(gFp.lock);
        return -22;
    }
    if (payloadLen > 0u) {
        memcpy(gFp.taBuf + offset, static_cast<const uint8_t *>(data) + 8u, payloadLen);
        uint32_t endPos = offset + static_cast<uint32_t>(payloadLen);
        if (endPos > gFp.taWritten) gFp.taWritten = endPos;
    }
    if (gFp.lock) IOLockUnlock(gFp.lock);
    return 0;
}

extern "C" size_t jinghu_fp_ta_get_info(void *out, size_t cap)
{
    if (!out || cap < 16u) return 0u;
    uint32_t info[4] = {
        gFp.taTotalSize,
        gFp.taWritten,
        (gFp.taBuf != nullptr && gFp.taTotalSize > 0u && gFp.taWritten >= gFp.taTotalSize) ? 1u : 0u,
        gFp.gfSessId
    };
    memcpy(out, info, 16u);
    return 16u;
}

extern "C" uint8_t *jinghu_fp_get_scratch_buf(size_t *outCap)
{
    if (!gFp.sysctlScratch) {
        gFp.sysctlScratch = static_cast<uint8_t *>(IOMallocData(kFpInvokeMaxBuf + 64u));
        if (gFp.sysctlScratch) memset(gFp.sysctlScratch, 0, kFpInvokeMaxBuf + 64u);
    }
    if (outCap) *outCap = gFp.sysctlScratch ? (kFpInvokeMaxBuf + 64u) : 0u;
    return gFp.sysctlScratch;
}

extern "C" int jinghu_fp_invoke_submit(const void *data, size_t len)
{
    if (!data || len < sizeof(FpInvokeReqHdr) || gFp.disabled) return -22;
    if (gFp.invBusy) return -16;
    FpInvokeReqHdr hdr = {};
    memcpy(&hdr, data, sizeof(hdr));
    if (hdr.buf_len > kFpInvokeMaxBuf) return -22;
    if (len < sizeof(hdr) + hdr.buf_len) return -22;
    if (!fpEnsureInvokeBufs()) return -12;

    gFp.invBusy = true;
    gFp.invReqHdr = hdr;
    if (hdr.buf_len > 0u) {
        memcpy(gFp.invReqBuf, static_cast<const uint8_t *>(data) + sizeof(hdr), hdr.buf_len);
    }
    gFp.invRspHdr.done = 0u;

    thread_t th = nullptr;
    if (kernel_thread_start(fpInvokeWorker, nullptr, &th) == KERN_SUCCESS && th != nullptr) {
        thread_deallocate(th);
        return 0;
    }
    gFp.invBusy = false;
    return -12;
}

extern "C" size_t jinghu_fp_invoke_get_result(void *out, size_t cap)
{
    if (!out || cap < sizeof(FpInvokeRspHdr)) return 0u;
    FpInvokeRspHdr hdr = gFp.invRspHdr;
    size_t copyBuf = hdr.buf_len;
    if (!gFp.invRspBuf) copyBuf = 0u;
    if (copyBuf > kFpInvokeMaxBuf) copyBuf = kFpInvokeMaxBuf;
    if (sizeof(hdr) + copyBuf > cap) copyBuf = cap - sizeof(hdr);
    memcpy(out, &hdr, sizeof(hdr));
    if (copyBuf > 0u) {
        memcpy(static_cast<uint8_t *>(out) + sizeof(hdr), gFp.invRspBuf, copyBuf);
    }
    return sizeof(hdr) + copyBuf;
}

extern "C" uint32_t jinghu_fp_read_irq_raw(void)
{
    if (!gFp.gpio0) return jinghu_fp_irq_raw;
    uint32_t v = (rd32(gFp.gpio0, kGpioExt) >> kFpIrqBit) & 1u;
    jinghu_fp_irq_raw = v;
    return v;
}

extern "C" int jinghu_fp_fs_import_blob(const void *data, size_t len)
{
    if (!data || len < 16u || gFp.disabled) return -22;
    const auto *p = static_cast<const uint8_t *>(data);
    uint32_t magic = 0u, ver = 0u, gen = 0u, count = 0u;
    memcpy(&magic, p + 0u, 4u);
    memcpy(&ver,   p + 4u, 4u);
    memcpy(&gen,   p + 8u, 4u);
    memcpy(&count, p + 12u, 4u);
    if (magic != kReeFsBlobMagic || ver != kReeFsBlobVer || count > kReeFsMaxFiles) return -22;

    if (gFp.lock) IOLockLock(gFp.lock);
    for (uint32_t i = 0u; i < kReeFsMaxFiles; ++i) {
        if (gFp.fsFiles[i].used) reeFsFreeFile(i);
    }
    size_t pos = 16u;
    uint32_t loaded = 0u;
    for (uint32_t i = 0u; i < count && pos + 6u <= len; ++i) {
        uint16_t nlen = 0u;
        uint32_t dlen = 0u;
        memcpy(&nlen, p + pos + 0u, 2u);
        memcpy(&dlen, p + pos + 2u, 4u);
        pos += 6u;
        if (nlen == 0u || nlen >= kReeFsMaxNameLen || dlen > kReeFsMaxFileBytes ||
            pos + nlen + dlen > len) {
            break;
        }
        ReeFsFile *f = &gFp.fsFiles[loaded];
        f->used = true;
        memcpy(f->name, p + pos, nlen);
        f->name[nlen] = '\0';
        pos += nlen;
        f->size = 0u;
        f->cap = 0u;
        f->data = nullptr;
        if (dlen > 0u) {
            if (!reeFsEnsureCap(f, dlen)) {
                f->used = false;
                break;
            }
            memcpy(f->data, p + pos, dlen);
            f->size = dlen;
        }
        pos += dlen;
        loaded++;
        gFp.fsFileCount++;
    }
    gFp.fsGen = gen;
    printf("[DIJUN_FP] REE_FS imported %u/%u files (%u bytes cap, gen=%u)\n",
           loaded, count, gFp.fsTotalBytes, gFp.fsGen);
    if (gFp.lock) IOLockUnlock(gFp.lock);
    return 0;
}

extern "C" uint8_t *jinghu_fp_alloc_fs_buf(size_t bytes)
{
    if (bytes == 0u || bytes > kReeFsMaxBlobBytes) return nullptr;
    return static_cast<uint8_t *>(IOMallocData(bytes));
}

extern "C" void jinghu_fp_free_fs_buf(uint8_t *buf, size_t bytes)
{
    if (buf && bytes > 0u) IOFreeData(buf, bytes);
}

extern "C" size_t jinghu_fp_fs_export_size(void)
{
    if (gFp.lock) IOLockLock(gFp.lock);
    size_t pos = 16u;
    for (uint32_t i = 0u; i < kReeFsMaxFiles; ++i) {
        const auto &f = gFp.fsFiles[i];
        if (!f.used) continue;
        pos += 6u + strlen(f.name) + f.size;
    }
    if (gFp.lock) IOLockUnlock(gFp.lock);
    return pos;
}

extern "C" size_t jinghu_fp_fs_export_blob(void *out, size_t cap)
{
    if (!out || cap < 16u) return 0u;
    auto *p = static_cast<uint8_t *>(out);
    if (gFp.lock) IOLockLock(gFp.lock);
    size_t pos = 16u;
    uint32_t count = 0u;
    for (uint32_t i = 0u; i < kReeFsMaxFiles; ++i) {
        const auto &f = gFp.fsFiles[i];
        if (!f.used) continue;
        uint16_t nlen = static_cast<uint16_t>(strlen(f.name));
        uint32_t dlen = f.size;
        if (pos + 6u + nlen + dlen > cap) break;
        memcpy(p + pos + 0u, &nlen, 2u);
        memcpy(p + pos + 2u, &dlen, 4u);
        pos += 6u;
        memcpy(p + pos, f.name, nlen);
        pos += nlen;
        if (dlen > 0u && f.data) {
            memcpy(p + pos, f.data, dlen);
            pos += dlen;
        }
        count++;
    }
    uint32_t magic = kReeFsBlobMagic;
    uint32_t ver = kReeFsBlobVer;
    uint32_t gen = gFp.fsGen;
    memcpy(p + 0u, &magic, 4u);
    memcpy(p + 4u, &ver, 4u);
    memcpy(p + 8u, &gen, 4u);
    memcpy(p + 12u, &count, 4u);
    if (gFp.lock) IOLockUnlock(gFp.lock);
    return pos;
}

extern "C" int jinghu_mitee_probe_ta_uuid(const uint8_t uuid[16], const char *label,
                                          uint32_t *outRet, uint32_t *outOrigin)
{
    if (!uuid || !gFp.lock) return -19;
    IOLockLock(gFp.lock);
    if (gFp.ringCallRc != 0 || gFp.miteeSpId == 0u) {
        IOLockUnlock(gFp.lock);
        return -19;
    }
    uint32_t sess = 0u;
    int rc = miteeOpenTaSession(uuid, 0x80000000u, nullptr, label ? label : "ta", false, &sess);
    if (outRet)    *outRet    = gFp.lastSessTeeRet;
    if (outOrigin) *outOrigin = gFp.lastSessOrigin;
    IOLockUnlock(gFp.lock);
    return rc;
}
