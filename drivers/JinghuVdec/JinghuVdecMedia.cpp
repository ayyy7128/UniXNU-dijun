// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * JinghuVdecMedia.cpp — XRING O1 VC9000D Hardware Video Decoder backend
 * implementing the IrisMedia.h V4L2-shaped interface for VtHost.cpp /
 * VtParavirt.cpp (AppleVideoToolboxParavirtualizationDriver) on
 * Xiaomi Pad 7 Ultra (jinghu / O80 / XRING O1), macOS 27.3 (26C5035r).
 *
 * Bridges macOS VideoToolbox H.264 (8-bit NV12) and HEVC (Main 8-bit NV12 +
 * Main10 10-bit P010LE / x420) up to 4K (3840x2176) directly onto XRING O1
 * VC9000D hardware via XringVcodecHw.cpp + XringVdecHevcCore.h +
 * XringVdecH264Core.h, with decode-order delivery (CidDecDisplayDelay=0) so
 * VideoToolbox performs native PTS reordering with zero kernel reorder lag.
 */

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>
#include <sys/errno.h>
#include <sys/sysctl.h>

#include "IrisMedia.h"
#include "XringVcodecCore.h"
#include "XringD5500AbiCore.h"
#include "XringVdecH264Core.h"
#include "XringVdecHevcCore.h"

extern "C" {
void kprintf(const char *fmt, ...);
int snprintf(char *buf, size_t size, const char *fmt, ...);

/* XringVcodecHw.cpp public hardware API */
int xring_vcodec_d5500_hw_acquire(uint32_t *out_vcd_id, uint32_t *out_vcd_bld);
int xring_vcodec_d5500_hw_exec_vcmd(uint64_t cmd_pa, uint32_t cmd_bytes,
                                    uint64_t status_pa, uint32_t *status_va,
                                    uint32_t *out_sw1, uint32_t *out_irq,
                                    uint32_t *out_cycles, uint32_t *out_dt_us);
int xring_vcodec_d5500_hw_set_vdec_div(uint32_t div_val,
                                       uint32_t *out_sw,
                                       uint32_t *out_div_before,
                                       uint32_t *out_div_after);
int xring_vcodec_d5500_hw_release(void);

/* VtParavirt.cpp / VtHost.cpp integration & telemetry */
int vt_paravirt_attach(void);
extern volatile uint32_t vt_paravirt_stage;
extern volatile uint32_t vt_paravirt_opens;
extern volatile uint32_t vt_host_sessions;
extern volatile uint32_t vt_host_frames_in;
extern volatile uint32_t vt_host_frames_out;
extern volatile uint32_t vt_host_errors;
extern volatile uint32_t vt_host_error_stage;
extern volatile int32_t  vt_host_error_value;

void sheng_video_probe(void);
}

namespace {

/* V4L2 constants matching QcomIris_ref/kernel/VtHost.cpp byte-for-byte */
constexpr uint32_t kIocGFmt             = 4u;
constexpr uint32_t kIocSFmt             = 5u;
constexpr uint32_t kIocReqbufs          = 8u;
constexpr uint32_t kIocQuerybuf         = 9u;
constexpr uint32_t kIocStreamon         = 18u;
constexpr uint32_t kIocStreamoff        = 19u;
constexpr uint32_t kIocGCtrl            = 27u;
constexpr uint32_t kIocSCtrl            = 28u;
constexpr uint32_t kIocEnumFramesizes   = 74u;
constexpr uint32_t kIocSubscribeEvent   = 90u;
constexpr uint32_t kIocDecoderCmd       = 96u;

constexpr uint32_t kTypeCaptureMplane   = 9u;
constexpr uint32_t kTypeOutputMplane    = 10u;

constexpr uint32_t kEventEos            = 2u;
constexpr uint32_t kEventSourceChange   = 5u;
constexpr uint32_t kBufFlagLast         = 0x00100000u;
constexpr uint32_t kBufFlagError        = 0x00000040u;

constexpr uint32_t kCidMinBufsCapture   = 0x00980927u;
constexpr uint32_t kCidDecDispDelay     = 0x00990b8du;
constexpr uint32_t kCidDecDispDelayEn   = 0x00990b8eu;

constexpr uint32_t kDecCmdStart         = 0u;
constexpr uint32_t kDecCmdStop          = 1u;

constexpr uint32_t kMediaEvtDqbuf       = 1u;
constexpr uint32_t kMediaEvtEvent       = 2u;

/* Little-endian V4L2 FourCCs as packed by VtHost.cpp's big-endian cc() */
constexpr uint32_t kPixFmtH264          = 0x34363248u; /* cc("462H") */
constexpr uint32_t kPixFmtHevc          = 0x43564548u; /* cc("CVEH") */
constexpr uint32_t kPixFmtNv12          = 0x3231564Eu; /* cc("21VN") */
constexpr uint32_t kPixFmtP010          = 0x30313050u; /* cc("010P") */

struct V4l2Buffer {
    uint32_t index, type, bytesused, flags, field, pad0;
    int64_t sec, usec;
    uint8_t timecode[16];
    uint32_t sequence, memory;
    uint64_t m;
    uint32_t length, reserved2, request_fd, pad1;
    struct {
        uint32_t bytesused, length;
        uint64_t m;
        uint32_t data_offset;
        uint32_t reserved[11];
    } plane;
};
static_assert(sizeof(V4l2Buffer) == 88 + 64, "V4l2Buffer layout mismatch");

struct V4l2Format {
    uint32_t type, pad;
    uint32_t width, height, pixelformat, field, colorspace;
    struct {
        uint32_t sizeimage, bytesperline;
        uint16_t reserved[6];
    } planes[8];
    uint8_t num_planes, flags, ycbcr, quantization, xfer, reserved[7];
    uint8_t rest[200 - 192];
};
static_assert(sizeof(V4l2Format) == 208, "V4l2Format layout mismatch");

/* Hardware staging sizes (matching XringAppleD5500.cpp proven silicon layout) */
constexpr size_t   kCmdBufBytes         = 16u * 1024u;
constexpr uint32_t kStatusOff           = 4096u;
constexpr uint32_t kQtableOff           = 8192u;
constexpr uint32_t kScaleListOff        = 12288u;
constexpr size_t   kInitStreamBytes     = 512u * 1024u;
constexpr size_t   kMaxStreamBytes      = 4u * 1024u * 1024u;
constexpr size_t   kVertMvBytes         = 256u * 1024u;
constexpr size_t   kAuxEdgeBytes        = 256u * 1024u;
constexpr size_t   kVertFiltBytes       = 256u * 1024u;
constexpr size_t   kSaoFiltBytes        = 256u * 1024u;
constexpr size_t   kBsdCtrlBytes        = 256u * 1024u;

/* Async background-preallocated 4K split-plane PPU + DPB pool (~160 MiB total:
 * allocated on vdecWorkerMain so LegacyDisplayProbe returns in <0.1 ms). */
constexpr uint32_t kDpbPoolTotalSlots   = 8u;
constexpr size_t   kDpbSlotYBytes       = 10240u * 1024u; /* 10.0 MiB: covers 3840x2176 10b tiled Y (10200 KiB) */
constexpr size_t   kDpbSlotUvBytes      = 5120u  * 1024u; /* 5.0 MiB: covers 3840x2176 10b tiled UV (5100 KiB) */
constexpr size_t   kDpbSlotDmvBytes     = 2064u  * 1024u; /* 2.02 MiB: covers 3840x2176 16x16 DMV (2044 KiB) */
constexpr size_t   kPreallocPpuYBytes   = 16384u * 1024u; /* 16.0 MiB: covers 3840x2176 10b P010LE Y */
constexpr size_t   kPreallocPpuUvBytes  = 8192u  * 1024u; /* 8.0 MiB: covers 3840x2176 10b P010LE UV */

/* clk_vdec_core verified live default: 1671.168 MHz (clk_gpll_media1, sel=1) / (3+1) = 417.8 MHz.
 * Adjustable live via sysctl kern.jinghu_vdec_div or boot-arg jinghu-vdec-div. */
constexpr uint32_t kVdecDefDivVal       = 3u;

constexpr uint32_t kMaxSessions         = 8u;
constexpr uint32_t kOutQueueCap         = 8u;
constexpr uint32_t kCapQueueCap         = 16u;

enum CodecKind : uint8_t {
    CodecNone = 0,
    CodecH264 = 1,
    CodecHevc = 2,
};

struct DmaBuf {
    IOBufferMemoryDescriptor *md;
    uint8_t *va;
    uint64_t pa;
    size_t   size;
};

static inline void cacheCleanPoC(const void *va, size_t len)
{
    if (!va || len == 0u) return;
    uintptr_t p = reinterpret_cast<uintptr_t>(va) & ~static_cast<uintptr_t>(63u);
    uintptr_t end = (reinterpret_cast<uintptr_t>(va) + len + 63u) & ~static_cast<uintptr_t>(63u);
    __asm__ volatile("dsb sy" ::: "memory");
    for (; p < end; p += 64u) {
        __asm__ volatile("dc cvac, %0" :: "r"(p) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

static inline void cacheCleanInvalPoC(const void *va, size_t len)
{
    if (!va || len == 0u) return;
    uintptr_t p = reinterpret_cast<uintptr_t>(va) & ~static_cast<uintptr_t>(63u);
    uintptr_t end = (reinterpret_cast<uintptr_t>(va) + len + 63u) & ~static_cast<uintptr_t>(63u);
    __asm__ volatile("dsb sy" ::: "memory");
    for (; p < end; p += 64u) {
        __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

static bool dmaAllocEx(DmaBuf *buf, size_t sizeBytes, IOOptionBits cacheMode)
{
    if (!buf || sizeBytes == 0u) return false;
    memset(buf, 0, sizeof(*buf));
    size_t allocSz = (sizeBytes + 0x3FFFu) & ~static_cast<size_t>(0x3FFFu);
    IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) |
                        static_cast<IOOptionBits>(kIOMemoryMapperNone) |
                        static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous) |
                        cacheMode;
    IOBufferMemoryDescriptor *md = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, opts, allocSz, ((1ULL << 40) - 1ULL) & ~0x3FFFULL);
    if (!md) return false;
    if (md->prepare() != kIOReturnSuccess) {
        md->release();
        return false;
    }
    IOByteCount segLen = 0u;
    uint64_t pa = static_cast<uint64_t>(md->getPhysicalSegment(0u, &segLen, kIOMemoryMapperNone));
    uint8_t *va = reinterpret_cast<uint8_t *>(md->getBytesNoCopy());
    if (!va || pa == 0ULL || segLen < allocSz || (pa & 0x3FFFULL) != 0ULL || pa >= (1ULL << 40)) {
        md->complete();
        md->release();
        return false;
    }
    memset(va, 0, allocSz);
    cacheCleanInvalPoC(va, allocSz);
    buf->md = md;
    buf->va = va;
    buf->pa = pa;
    buf->size = allocSz;
    return true;
}

static bool dmaAlloc(DmaBuf *buf, size_t sizeBytes)
{
    return dmaAllocEx(buf, sizeBytes, static_cast<IOOptionBits>(kIOMapWriteCombineCache));
}

static bool dmaAllocCacheable(DmaBuf *buf, size_t sizeBytes)
{
    return dmaAllocEx(buf, sizeBytes, static_cast<IOOptionBits>(kIOMapDefaultCache));
}

static void dmaFree(DmaBuf *buf)
{
    if (!buf) return;
    if (buf->md) {
        buf->md->complete();
        buf->md->release();
    }
    memset(buf, 0, sizeof(*buf));
}

struct QueuedOut {
    uint32_t index;
    uint32_t bytesused;
    int64_t  sec;
    int64_t  usec;
    IOMemoryDescriptor *memory;
};

struct QueuedCap {
    uint32_t index;
    uint32_t length;
    IOMemoryDescriptor *memory;
};

struct DpbSlotBuf {
    DmaBuf y;
    DmaBuf uv;
    DmaBuf dmv;
    int    poolIdx; /* >= 0 if borrowed from gDpbPool, -1 if dynamically allocated */
};

struct VdecSession {
    uint32_t id;
    bool     inUse;
    bool     closing;
    bool     busy;
    CodecKind codec;

    uint32_t initWidth;
    uint32_t initHeight;
    uint32_t outBufSize;
    uint32_t outBufCount;
    uint32_t capBufCount;
    bool     outputStreaming;
    bool     captureStreaming;
    bool     captureConfigured;
    bool     sourceChangeSent;
    bool     drainRequested;

    /* Negotiated capture geometry (from SPS) */
    uint32_t codedW;
    uint32_t codedH;
    uint32_t displayW;
    uint32_t displayH;
    uint32_t capStride;
    uint32_t capSizeImage;
    bool     is10Bit;

    /* Per-session split-plane DPB slots (borrowed from pre-allocated pool or dynamic) */
    DpbSlotBuf dpbPool[XRING_H264_MAX_DPB_POOL];
    uint32_t dpbPoolW;
    uint32_t dpbPoolH;
    uint32_t dpbPoolCount;
    uint8_t  dpbPoolBitDepth;

    /* Codec parser & DPB state */
    struct XringH264Sps         h264Sps[XRING_H264_MAX_SPS];
    struct XringH264Pps         h264Pps[XRING_H264_MAX_PPS];
    struct XringH264Dpb         h264Dpb;
    struct XringH264SliceHeader h264Sh;
    struct XringVdecH264FrameBuffers h264Fb;
    uint8_t                     h264Rbsp[4096];

    struct XringHevcVps         hevcVps[XRING_HEVC_MAX_VPS];
    struct XringHevcSps         hevcSps[XRING_HEVC_MAX_SPS];
    struct XringHevcPps         hevcPps[XRING_HEVC_MAX_PPS];
    struct XringHevcDpb         hevcDpb;
    struct XringHevcSliceHeader hevcSh;
    struct XringHevcScanScratch hevcScratch;
    struct XringVdecHevcFrameBuffers hevcFb;

    /* Queues protected by gLock */
    QueuedOut outQ[kOutQueueCap];
    uint32_t  outHead;
    uint32_t  outTail;

    QueuedCap capQ[kCapQueueCap];
    uint32_t  capHead;
    uint32_t  capTail;
};

/* Global single-engine VC9000D state */
static IOLock *gLock = nullptr;
static bool    gReady = false;
static bool    gWorkerStarted = false;
static uint32_t gNextSessionId = 1u;

static void (*gSink)(void *context, const uint8_t *event, uint32_t size) = nullptr;
static void *gSinkCtx = nullptr;

static VdecSession *gSessions[kMaxSessions] = {};

/* Shared VC9000D HW & scratch buffers (accessed strictly by worker thread) */
static bool     gHwAcquired = false;
static uint32_t gHwVcdId = 0u;
static DmaBuf   gCmdBuf = {};
static DmaBuf   gStreamBuf = {};
static DmaBuf   gVertMvBuf = {};
static DmaBuf   gAuxEdgeBuf = {};
static DmaBuf   gVertFiltBuf = {};
static DmaBuf   gSaoFiltBuf = {};
static DmaBuf   gBsdCtrlBuf = {};
static DmaBuf   gPpuYBuf = {};
static DmaBuf   gPpuUvBuf = {};
static uint8_t *gAnnexbBuf = nullptr;
static uint32_t gSwRegs[XRING_VC9000D_SWREG_COUNT] = {};

/* Global pre-allocated 4K split-plane DPB pool (allocated at boot, zero fragmentation) */
struct GlobalDpbSlot {
    DmaBuf y;
    DmaBuf uv;
    DmaBuf dmv;
    bool   ready;
    bool   inUse;
};
static GlobalDpbSlot gDpbPool[kDpbPoolTotalSlots] = {};
static uint32_t gDpbPoolReadyCount = 0u;
static uint32_t gDpbPoolUsedCount = 0u;

/* clk_vdec_core rate telemetry (programmed via XringVcodecHw.cpp's media1Crg mapping) */
static volatile uint32_t   gVdecTargetDiv = kVdecDefDivVal;
static volatile uint32_t   gVdecClkSw = 1u;
static volatile uint32_t   gVdecClkDivOrig = 0u;
static volatile uint32_t   gVdecClkDivCur = 63u;

static inline uint32_t vdecParentMhz(uint32_t sw)
{
    /* clk-o1.c: { ppll1_media1=1200, gpll_media1=1671.168, ppll2_media1=1450, ppll3_media1=960 } */
    static const uint32_t kParentMhz[4] = { 1200u, 1671u, 1450u, 960u };
    return kParentMhz[sw & 3u];
}

/* Telemetry for kern.jinghu_vdec_status */
static volatile uint32_t gStatOpens = 0u;
static volatile uint32_t gStatCloses = 0u;
static volatile uint32_t gStatFramesOk = 0u;
static volatile uint32_t gStatFramesErr = 0u;
static volatile uint32_t gStatHevc10 = 0u;
static volatile uint32_t gStatHevc8 = 0u;
static volatile uint32_t gStatH264 = 0u;
static volatile uint32_t gStatLastW = 0u;
static volatile uint32_t gStatLastH = 0u;
static volatile uint32_t gStatLastUs = 0u;
static volatile int32_t  gStatLastErr = 0;
static volatile uint32_t gStatWantSlots = 0u;
static volatile uint32_t gStatActiveSessions = 0u;
static volatile uint32_t gStatHwPowerOffs = 0u;

static inline uint32_t outCount(const VdecSession *s) { return s->outHead - s->outTail; }
static inline uint32_t capCount(const VdecSession *s) { return s->capHead - s->capTail; }

static VdecSession *findSessionLocked(uint32_t sid)
{
    for (uint32_t i = 0u; i < kMaxSessions; ++i) {
        if (gSessions[i] && gSessions[i]->inUse && gSessions[i]->id == sid) {
            return gSessions[i];
        }
    }
    return nullptr;
}

static void emitSinkEvent(uint32_t sessionId, uint32_t eventType)
{
    IOLockLock(gLock);
    auto sink = gSink;
    void *ctx = gSinkCtx;
    IOLockUnlock(gLock);
    if (!sink) return;
    uint8_t msg[12];
    uint32_t kind = kMediaEvtEvent;
    memcpy(msg + 0, &kind, 4);
    memcpy(msg + 4, &sessionId, 4);
    memcpy(msg + 8, &eventType, 4);
    sink(ctx, msg, sizeof(msg));
}

static void emitSinkDqbuf(uint32_t sessionId, uint32_t type, uint32_t index,
                          uint32_t bytesused, uint32_t flags, int64_t sec, int64_t usec)
{
    IOLockLock(gLock);
    auto sink = gSink;
    void *ctx = gSinkCtx;
    IOLockUnlock(gLock);
    if (!sink) return;
    uint8_t msg[8 + sizeof(V4l2Buffer)];
    memset(msg, 0, sizeof(msg));
    uint32_t kind = kMediaEvtDqbuf;
    V4l2Buffer b = {};
    b.index = index;
    b.type = type;
    b.bytesused = bytesused;
    b.flags = flags;
    b.sec = sec;
    b.usec = usec;
    b.length = 1u;
    b.plane.bytesused = bytesused;
    memcpy(msg + 0, &kind, 4);
    memcpy(msg + 4, &sessionId, 4);
    memcpy(msg + 8, &b, 88);
    memcpy(msg + 8 + 88, &b.plane, sizeof(b.plane));
    sink(ctx, msg, sizeof(msg));
}

static void freeSessionDpb(VdecSession *s)
{
    if (!s) return;
    for (uint32_t i = 0u; i < XRING_H264_MAX_DPB_POOL; ++i) {
        if (s->dpbPool[i].poolIdx >= 0 && s->dpbPool[i].poolIdx < static_cast<int>(kDpbPoolTotalSlots)) {
            int pi = s->dpbPool[i].poolIdx;
            IOLockLock(gLock);
            if (gDpbPool[pi].inUse) {
                gDpbPool[pi].inUse = false;
                if (gDpbPoolUsedCount > 0u) gDpbPoolUsedCount--;
            }
            IOLockUnlock(gLock);
            memset(&s->dpbPool[i], 0, sizeof(s->dpbPool[i]));
            s->dpbPool[i].poolIdx = -1;
        } else if (s->dpbPool[i].y.va || s->dpbPool[i].uv.va || s->dpbPool[i].dmv.va) {
            /* Recycle ONLY complete large (>=4 MiB Y) dynamically allocated slots into gDpbPool */
            bool cached = false;
            if (s->dpbPool[i].y.va && s->dpbPool[i].uv.va && s->dpbPool[i].dmv.va &&
                s->dpbPool[i].y.size >= (4u * 1024u * 1024u)) {
                IOLockLock(gLock);
                for (uint32_t p = 0u; p < kDpbPoolTotalSlots; ++p) {
                    if (!gDpbPool[p].ready) {
                        gDpbPool[p].y = s->dpbPool[i].y;
                        gDpbPool[p].uv = s->dpbPool[i].uv;
                        gDpbPool[p].dmv = s->dpbPool[i].dmv;
                        gDpbPool[p].ready = true;
                        gDpbPool[p].inUse = false;
                        gDpbPoolReadyCount++;
                        cached = true;
                        break;
                    }
                }
                IOLockUnlock(gLock);
            }
            if (!cached) {
                dmaFree(&s->dpbPool[i].y);
                dmaFree(&s->dpbPool[i].uv);
                dmaFree(&s->dpbPool[i].dmv);
            } else {
                memset(&s->dpbPool[i], 0, sizeof(s->dpbPool[i]));
            }
            s->dpbPool[i].poolIdx = -1;
        } else {
            s->dpbPool[i].poolIdx = -1;
        }
    }
    s->dpbPoolW = 0u;
    s->dpbPoolH = 0u;
    s->dpbPoolCount = 0u;
    s->dpbPoolBitDepth = 0u;
}

static bool borrowGlobalDpbSlot(DpbSlotBuf *out, size_t needY, size_t needUv, size_t needDmv)
{
    IOLockLock(gLock);
    for (uint32_t i = 0u; i < kDpbPoolTotalSlots; ++i) {
        if (gDpbPool[i].ready && !gDpbPool[i].inUse &&
            gDpbPool[i].y.size >= needY &&
            gDpbPool[i].uv.size >= needUv &&
            gDpbPool[i].dmv.size >= needDmv) {
            gDpbPool[i].inUse = true;
            gDpbPoolUsedCount++;
            out->y = gDpbPool[i].y;
            out->uv = gDpbPool[i].uv;
            out->dmv = gDpbPool[i].dmv;
            out->poolIdx = static_cast<int>(i);
            IOLockUnlock(gLock);
            return true;
        }
    }
    IOLockUnlock(gLock);
    return false;
}

static bool ensureSharedScratch(void);

static void preallocWorkerDmaPools(void)
{
    (void)ensureSharedScratch();
    /* PPU output buffers are CPU-read every frame: allocate Normal Cacheable (~25 GB/s memcpy)
     * instead of Write-Combine (~120 MB/s uncached reads -> eliminates ~190ms/frame 4K stall!). */
    if (!gPpuYBuf.va)  (void)dmaAllocCacheable(&gPpuYBuf, kPreallocPpuYBytes);
    if (!gPpuUvBuf.va) (void)dmaAllocCacheable(&gPpuUvBuf, kPreallocPpuUvBytes);
    uint32_t ok = 0u;
    for (uint32_t i = 0u; i < kDpbPoolTotalSlots; ++i) {
        DmaBuf ty = {}, tuv = {}, tdmv = {};
        if (dmaAlloc(&ty, kDpbSlotYBytes) &&
            dmaAlloc(&tuv, kDpbSlotUvBytes) &&
            dmaAlloc(&tdmv, kDpbSlotDmvBytes)) {
            IOLockLock(gLock);
            gDpbPool[i].y = ty;
            gDpbPool[i].uv = tuv;
            gDpbPool[i].dmv = tdmv;
            gDpbPool[i].ready = true;
            gDpbPool[i].inUse = false;
            gDpbPoolReadyCount++;
            IOLockUnlock(gLock);
            ok++;
        } else {
            dmaFree(&ty);
            dmaFree(&tuv);
            dmaFree(&tdmv);
            break;
        }
    }
    kprintf("[JINGHU_VDEC] async prealloc: ppu=%u+%uMB dpb_pool=%u/%u slots\n",
            static_cast<unsigned>(gPpuYBuf.size >> 20),
            static_cast<unsigned>(gPpuUvBuf.size >> 20), ok, kDpbPoolTotalSlots);
}

static void programVdecCoreClock(uint32_t divVal)
{
    uint32_t sw = 1u, before = 0u, after = 0u;
    int rc = xring_vcodec_d5500_hw_set_vdec_div(divVal, &sw, &before, &after);
    if (rc != 0) {
        kprintf("[JINGHU_VDEC] clk_vdec_core set_div(%u) failed rc=%d\n", divVal, rc);
        return;
    }
    gVdecClkSw = sw;
    if (gVdecClkDivOrig == 0u) {
        gVdecClkDivOrig = before;
    }
    gVdecClkDivCur = after;
    uint32_t pmhz = vdecParentMhz(sw);
    kprintf("[JINGHU_VDEC] clk_vdec_core: sw=%u(%uMHz) div=%u->%u (~%u MHz)\n",
            sw, pmhz, before, after, pmhz / (after + 1u));
}

static bool ensureSharedScratch(void)
{
    if (!gAnnexbBuf) {
        gAnnexbBuf = reinterpret_cast<uint8_t *>(IOMallocZeroData(kMaxStreamBytes));
        if (!gAnnexbBuf) return false;
    }
    if (!gCmdBuf.va && !dmaAlloc(&gCmdBuf, kCmdBufBytes)) return false;
    if (!gStreamBuf.va && !dmaAlloc(&gStreamBuf, kInitStreamBytes)) return false;
    if (!gVertMvBuf.va && !dmaAlloc(&gVertMvBuf, kVertMvBytes)) return false;
    if (!gAuxEdgeBuf.va && !dmaAlloc(&gAuxEdgeBuf, kAuxEdgeBytes)) return false;
    if (!gVertFiltBuf.va && !dmaAlloc(&gVertFiltBuf, kVertFiltBytes)) return false;
    if (!gSaoFiltBuf.va && !dmaAlloc(&gSaoFiltBuf, kSaoFiltBytes)) return false;
    if (!gBsdCtrlBuf.va && !dmaAlloc(&gBsdCtrlBuf, kBsdCtrlBytes)) return false;
    return true;
}

static bool ensureSharedStreamBuf(size_t needBytes)
{
    if (needBytes == 0u || needBytes > kMaxStreamBytes) return false;
    if (gStreamBuf.va && gStreamBuf.size >= needBytes) return true;
    size_t grow = (needBytes + (256u * 1024u) - 1u) & ~static_cast<size_t>((256u * 1024u) - 1u);
    if (grow > kMaxStreamBytes) grow = kMaxStreamBytes;
    DmaBuf next = {};
    if (!dmaAlloc(&next, grow)) return false;
    dmaFree(&gStreamBuf);
    gStreamBuf = next;
    return true;
}

static bool ensureSharedPpu(uint32_t codedW, uint32_t codedH, bool is10Bit)
{
    size_t ppuRow = is10Bit ? (static_cast<size_t>(codedW) * 2u) : static_cast<size_t>(codedW);
    size_t yBytes = ((ppuRow * static_cast<size_t>(codedH)) + 0x3FFFu) & ~static_cast<size_t>(0x3FFFu);
    size_t uvBytes = ((ppuRow * static_cast<size_t>(codedH / 2u)) + 0x3FFFu) & ~static_cast<size_t>(0x3FFFu);
    if (!gPpuYBuf.va || gPpuYBuf.size < yBytes) {
        dmaFree(&gPpuYBuf);
        if (!dmaAllocCacheable(&gPpuYBuf, yBytes)) return false;
    }
    if (!gPpuUvBuf.va || gPpuUvBuf.size < uvBytes) {
        dmaFree(&gPpuUvBuf);
        if (!dmaAllocCacheable(&gPpuUvBuf, uvBytes)) return false;
    }
    return true;
}

static bool ensureSessionDpb(VdecSession *s, uint32_t codedW, uint32_t codedH,
                             uint32_t maxRefs, uint8_t bitDepth)
{
    if (!s || codedW < 16u || codedH < 16u ||
        codedW > XRING_D5500_MAX_WIDTH || codedH > XRING_D5500_MAX_HEIGHT) {
        return false;
    }
    if (bitDepth != 8u && bitDepth != 10u) bitDepth = 8u;
    uint32_t wantSlots = maxRefs + 1u;
    if (wantSlots < 2u) wantSlots = 2u;
    if (wantSlots > XRING_H264_MAX_DPB_POOL) wantSlots = XRING_H264_MAX_DPB_POOL;
    gStatWantSlots = wantSlots;

    if (s->dpbPoolW == codedW && s->dpbPoolH == codedH &&
        s->dpbPoolCount >= wantSlots && s->dpbPoolBitDepth == bitDepth) {
        return true;
    }
    freeSessionDpb(s);

    uint32_t decStride = xring_vdec_hevc_dec_stride(static_cast<uint16_t>(codedW), bitDepth);
    size_t yRows4 = (static_cast<size_t>(codedH) + 3u) / 4u;
    size_t uvRows4 = (static_cast<size_t>(codedH / 2u) + 3u) / 4u;
    size_t dpbY = ((yRows4 * static_cast<size_t>(decStride)) + 0xFFFu) & ~static_cast<size_t>(0xFFFu);
    size_t dpbUv = ((uvRows4 * static_cast<size_t>(decStride)) + 0xFFFu) & ~static_cast<size_t>(0xFFFu);
    size_t blk16 = static_cast<size_t>((codedW + 15u) / 16u) * static_cast<size_t>((codedH + 15u) / 16u);
    size_t dmv = ((blk16 * 64u + 4096u) + 0xFFFu) & ~static_cast<size_t>(0xFFFu);

    for (uint32_t i = 0u; i < XRING_H264_MAX_DPB_POOL; ++i) {
        s->dpbPool[i].poolIdx = -1;
    }
    for (uint32_t i = 0u; i < wantSlots; ++i) {
        if (!borrowGlobalDpbSlot(&s->dpbPool[i], dpbY, dpbUv, dmv)) {
            s->dpbPool[i].poolIdx = -1;
            if (!dmaAlloc(&s->dpbPool[i].y, dpbY) ||
                !dmaAlloc(&s->dpbPool[i].uv, dpbUv) ||
                !dmaAlloc(&s->dpbPool[i].dmv, dmv)) {
                freeSessionDpb(s);
                return false;
            }
        }
    }
    s->dpbPoolW = codedW;
    s->dpbPoolH = codedH;
    s->dpbPoolCount = wantSlots;
    s->dpbPoolBitDepth = bitDepth;
    if (s->codec == CodecHevc) {
        xring_hevc_dpb_reset(&s->hevcDpb, wantSlots);
    } else {
        xring_h264_dpb_reset(&s->h264Dpb, maxRefs, wantSlots);
    }
    return true;
}

static bool ensureHwAcquired(void)
{
    if (gHwAcquired) return true;
    uint32_t vcdId = 0u, vcdBld = 0u;
    int rc = xring_vcodec_d5500_hw_acquire(&vcdId, &vcdBld);
    if (rc != 0) {
        gStatLastErr = rc;
        kprintf("[JINGHU_VDEC] hw_acquire failed rc=%d\n", rc);
        return false;
    }
    gHwAcquired = true;
    gHwVcdId = vcdId;
    programVdecCoreClock(__atomic_load_n(&gVdecTargetDiv, __ATOMIC_ACQUIRE));
    kprintf("[JINGHU_VDEC] VC9000D HW acquired vcd=0x%08x bld=0x%08x\n", vcdId, vcdBld);
    return true;
}

static void computeCaptureGeometry(VdecSession *s, uint32_t codedW, uint32_t codedH,
                                   uint32_t dispW, uint32_t dispH, bool is10Bit)
{
    s->codedW = codedW;
    s->codedH = codedH;
    s->displayW = dispW;
    s->displayH = dispH;
    s->is10Bit = is10Bit;
    /* Align stride to 64 bytes (3840*2=7680 and 3840 are already 64B-aligned) */
    uint32_t rawStride = is10Bit ? (dispW * 2u) : dispW;
    s->capStride = (rawStride + 63u) & ~63u;
    uint64_t lumaBytes = static_cast<uint64_t>(s->capStride) * dispH;
    uint64_t chromaBytes = static_cast<uint64_t>(s->capStride) * ((dispH + 1u) / 2u);
    s->capSizeImage = static_cast<uint32_t>(((lumaBytes + chromaBytes) + 4095u) & ~4095ULL);
}

/* Probe first AU for SPS/VPS/PPS to negotiate CAPTURE geometry & 8b/10b format.
 * Returns: 1 = negotiated (caller emits EventSourceChange and keeps AU queued),
 *          0 = AU had no SPS (discard AU),
 *         -1 = unsupported / fatal error. */
static int probeSessionFormat(VdecSession *s, const QueuedOut &outItem)
{
    if (!ensureSharedScratch()) return -1;
    uint32_t len = outItem.bytesused;
    if (len == 0u || len > kMaxStreamBytes || !outItem.memory) return 0;
    if (outItem.memory->readBytes(0, gAnnexbBuf, len) != len) return -1;

    if (s->codec == CodecHevc) {
        struct XringHevcAuScanResult hscan;
        int rc = xring_hevc_scan_annexb_au(gAnnexbBuf, len, s->hevcVps, s->hevcSps,
                                           s->hevcPps, &s->hevcScratch, &hscan);
        if (rc != 0) {
            /* May be SPS-only packet without slice; find any valid SPS */
            const struct XringHevcSps *found = nullptr;
            for (uint32_t i = 0u; i < XRING_HEVC_MAX_SPS; ++i) {
                if (s->hevcSps[i].valid) { found = &s->hevcSps[i]; break; }
            }
            if (!found) return 0;
            bool is10 = (found->bit_depth_luma > 8u || found->bit_depth_chroma > 8u);
            computeCaptureGeometry(s, found->pic_width, found->pic_height,
                                   found->display_width, found->display_height, is10);
            s->captureConfigured = true;
            return 1;
        }
        int shRc = xring_hevc_parse_slice_header(hscan.slice_nal_hdr0, hscan.slice_nal_hdr1,
                                                 gAnnexbBuf + hscan.slice_payload_offset,
                                                 hscan.slice_payload_len,
                                                 s->hevcSps, s->hevcPps,
                                                 s->hevcScratch.rbsp, sizeof(s->hevcScratch.rbsp),
                                                 &s->hevcSh);
        if (shRc != 0) return -1;
        const struct XringHevcPps *hpps = &s->hevcPps[s->hevcSh.pps_id];
        const struct XringHevcSps *hsps = &s->hevcSps[hpps->sps_id];
        if (!hsps->valid) return -1;
        bool is10 = (hsps->bit_depth_luma > 8u || hsps->bit_depth_chroma > 8u);
        computeCaptureGeometry(s, hsps->pic_width, hsps->pic_height,
                               hsps->display_width, hsps->display_height, is10);
        s->captureConfigured = true;
        return 1;
    } else if (s->codec == CodecH264) {
        struct XringH264AuScanResult scan;
        int rc = xring_h264_scan_annexb_au(gAnnexbBuf, len, s->h264Sps, s->h264Pps,
                                           s->h264Rbsp, &scan);
        if (rc != 0) {
            const struct XringH264Sps *found = nullptr;
            for (uint32_t i = 0u; i < XRING_H264_MAX_SPS; ++i) {
                if (s->h264Sps[i].valid) { found = &s->h264Sps[i]; break; }
            }
            if (!found) return 0;
            computeCaptureGeometry(s, found->coded_width, found->coded_height,
                                   found->display_width, found->display_height, false);
            s->captureConfigured = true;
            return 1;
        }
        int shRc = xring_h264_parse_slice_header(scan.slice_nal_hdr,
                                                 gAnnexbBuf + scan.slice_payload_offset,
                                                 scan.slice_payload_len,
                                                 s->h264Sps, s->h264Pps,
                                                 s->h264Rbsp, sizeof(s->h264Rbsp),
                                                 &s->h264Sh);
        if (shRc != 0) return -1;
        const struct XringH264Pps *pps = &s->h264Pps[s->h264Sh.pps_id];
        const struct XringH264Sps *sps = &s->h264Sps[pps->sps_id];
        if (!sps->valid) return -1;
        computeCaptureGeometry(s, sps->coded_width, sps->coded_height,
                               sps->display_width, sps->display_height, false);
        s->captureConfigured = true;
        return 1;
    }
    return -1;
}

static int decodeOneFrame(VdecSession *s, const QueuedOut &outItem, const QueuedCap &capItem,
                          uint32_t *outBytesUsed)
{
    *outBytesUsed = 0u;
    if (!ensureSharedScratch()) return -101;
    if (outItem.bytesused == 0u || outItem.bytesused > kMaxStreamBytes || !outItem.memory || !capItem.memory) {
        return -102;
    }
    if (outItem.memory->readBytes(0, gAnnexbBuf, outItem.bytesused) != outItem.bytesused) {
        return -103;
    }

    uint32_t sw1 = 0u, irq = 0u, cyc = 0u, dtUs = 0u;
    uint32_t cropL = 0u, cropT = 0u, dispW = s->displayW, dispH = s->displayH;
    uint32_t codedW = s->codedW, codedH = s->codedH;
    bool useP010 = s->is10Bit;

    if (s->codec == CodecHevc) {
        struct XringHevcAuScanResult hscan;
        if (xring_hevc_scan_annexb_au(gAnnexbBuf, outItem.bytesused,
                                      s->hevcVps, s->hevcSps, s->hevcPps,
                                      &s->hevcScratch, &hscan) != 0) {
            return -201;
        }
        int shRc = xring_hevc_parse_slice_header(hscan.slice_nal_hdr0, hscan.slice_nal_hdr1,
                                                 gAnnexbBuf + hscan.slice_payload_offset,
                                                 hscan.slice_payload_len,
                                                 s->hevcSps, s->hevcPps,
                                                 s->hevcScratch.rbsp, sizeof(s->hevcScratch.rbsp),
                                                 &s->hevcSh);
        if (shRc != 0) return -202;

        const struct XringHevcPps *hpps = &s->hevcPps[s->hevcSh.pps_id];
        const struct XringHevcSps *hsps = &s->hevcSps[hpps->sps_id];
        if (!hsps->valid) return -203;

        codedW = hsps->pic_width;
        codedH = hsps->pic_height;
        dispW = hsps->display_width;
        dispH = hsps->display_height;
        cropL = hsps->crop_left;
        cropT = hsps->crop_top;
        bool stream10 = (hsps->bit_depth_luma > 8u || hsps->bit_depth_chroma > 8u);
        useP010 = (stream10 || s->is10Bit);
        uint8_t dpbBd = stream10 ? 10u : 8u;
        uint32_t maxRefs = (hsps->max_dec_pic_buffering > 0u) ? hsps->max_dec_pic_buffering : 6u;

        if (!ensureSessionDpb(s, codedW, codedH, maxRefs, dpbBd)) return -204;
        if (!ensureSharedPpu(codedW, codedH, useP010)) return -205;
        if (!ensureSharedStreamBuf(hscan.vcl_stream_len + 64u)) return -206;
        if (!ensureHwAcquired()) return -207;

        int32_t curPoc = xring_hevc_compute_poc(&s->hevcDpb, hsps, &s->hevcSh);
        xring_hevc_dpb_prepare_refs(&s->hevcDpb, hsps, &s->hevcSh, curPoc);
        uint8_t curPoolIdx = xring_hevc_dpb_pick_free_pool_idx(&s->hevcDpb);

        memcpy(gStreamBuf.va, gAnnexbBuf + hscan.slice_sc_offset, hscan.vcl_stream_len);
        memset(gStreamBuf.va + hscan.vcl_stream_len, 0, 64u);

        uint8_t *tileVa = gCmdBuf.va + kQtableOff;
        uint8_t *scaleVa = gCmdBuf.va + kScaleListOff;
        memset(tileVa, 0, 4096u);
        if (xring_vdec_hevc_build_tile_info(hsps, hpps, reinterpret_cast<uint16_t *>(tileVa), 4096u) != 0) {
            return -208;
        }
        xring_hevc_pack_scaling_list_dma(
            hpps->pps_scaling_list_data_present ? &hpps->scaling : &hsps->scaling,
            scaleVa, 4096u);

        struct XringVdecHevcFrameBuffers &hfb = s->hevcFb;
        memset(&hfb, 0, sizeof(hfb));
        hfb.stream_pa = gStreamBuf.pa;
        hfb.stream_len = static_cast<uint32_t>(hscan.vcl_stream_len);
        hfb.stream_buf_len = static_cast<uint32_t>((hscan.vcl_stream_len + 0xFFFu) & ~static_cast<size_t>(0xFFFu));
        if (hfb.stream_buf_len > static_cast<uint32_t>(gStreamBuf.size)) {
            hfb.stream_buf_len = static_cast<uint32_t>(gStreamBuf.size);
        }
        hfb.tile_info_pa = gCmdBuf.pa + kQtableOff;
        hfb.scale_list_pa = gCmdBuf.pa + kScaleListOff;
        hfb.vert_filt_pa = gVertFiltBuf.pa;
        hfb.sao_filt_pa = gSaoFiltBuf.pa;
        hfb.bsd_ctrl_pa = gBsdCtrlBuf.pa;
        hfb.vert_mv_pa = gVertMvBuf.pa;
        hfb.aux_edge_pa = gAuxEdgeBuf.pa;
        for (uint32_t k = 0u; k < s->dpbPoolCount; ++k) {
            hfb.pool_y_pa[k] = s->dpbPool[k].y.pa;
            hfb.pool_uv_pa[k] = s->dpbPool[k].uv.pa;
            hfb.pool_dmv_pa[k] = s->dpbPool[k].dmv.pa;
        }
        hfb.cur_dpb_y_pa = hfb.pool_y_pa[curPoolIdx];
        hfb.cur_dpb_uv_pa = hfb.pool_uv_pa[curPoolIdx];
        hfb.cur_dpb_dmv_pa = hfb.pool_dmv_pa[curPoolIdx];
        hfb.ppu_y_pa = gPpuYBuf.pa;
        hfb.ppu_uv_pa = gPpuUvBuf.pa;
        hfb.ppu_out_mode = useP010 ? XRING_HEVC_PPU0_OUT_P010_10BIT : XRING_HEVC_PPU0_OUT_NV12_8BIT;
        hfb.status_pa = gCmdBuf.pa + kStatusOff;

        uint32_t cmdBytes = 0u;
        if (xring_vdec_hevc_build_regs(hsps, hpps, &s->hevcSh, &s->hevcDpb, &hfb, 1u, gSwRegs) != 0 ||
            xring_vdec_hevc_build_vcmd(gSwRegs, hfb.status_pa,
                                       reinterpret_cast<uint32_t *>(gCmdBuf.va), 4096u, &cmdBytes) != 0) {
            return -209;
        }

        uint32_t *statusVa = reinterpret_cast<uint32_t *>(gCmdBuf.va + kStatusOff);
        for (uint32_t i = 0u; i < 16u; ++i) statusVa[i] = 0xDEADBEEFu;

        cacheCleanPoC(gStreamBuf.va, hfb.stream_buf_len);
        cacheCleanPoC(tileVa, 4096u);
        cacheCleanPoC(scaleVa, XRING_HEVC_SCALING_LIST_DMA_BYTES);
        cacheCleanPoC(gCmdBuf.va, cmdBytes);
        cacheCleanInvalPoC(statusVa, 256u);

        int hwRc = xring_vcodec_d5500_hw_exec_vcmd(gCmdBuf.pa, cmdBytes, hfb.status_pa, statusVa,
                                                   &sw1, &irq, &cyc, &dtUs);
        cacheCleanInvalPoC(statusVa, 256u);
        size_t ppuYUsed = static_cast<size_t>(useP010 ? (codedW * 2u) : codedW) * static_cast<size_t>(codedH);
        size_t ppuUvUsed = static_cast<size_t>(useP010 ? (codedW * 2u) : codedW) * static_cast<size_t>(codedH / 2u);
        cacheCleanInvalPoC(gPpuYBuf.va, ppuYUsed);
        cacheCleanInvalPoC(gPpuUvBuf.va, ppuUvUsed);
        if (hwRc != 0 || (sw1 & XRING_VC9000D_SW1_DEC_RDY_INT) == 0u) {
            if (gStatFramesErr < 5u) {
                kprintf("[JINGHU_VDEC] HEVC HW FAIL rc=%d sw1=0x%08x irq=0x%x %ux%u(c=%ux%u) bd=%u slen=%u dt=%uus tiles=%u(%ux%u) slt=%u sw=%u div=%u\n",
                        hwRc, sw1, irq, dispW, dispH, codedW, codedH, static_cast<unsigned>(dpbBd),
                        hfb.stream_len, dtUs, static_cast<unsigned>(hpps->tiles_enabled),
                        static_cast<unsigned>(hpps->num_tile_columns), static_cast<unsigned>(hpps->num_tile_rows),
                        static_cast<unsigned>(s->hevcSh.slice_type), gVdecClkSw, gVdecClkDivCur);
            }
            return -210;
        }
        xring_hevc_dpb_insert_current(&s->hevcDpb, curPoolIdx, curPoc);
        if (useP010) __atomic_fetch_add(&gStatHevc10, 1u, __ATOMIC_RELAXED);
        else         __atomic_fetch_add(&gStatHevc8, 1u, __ATOMIC_RELAXED);
    } else if (s->codec == CodecH264) {
        struct XringH264AuScanResult scan;
        if (xring_h264_scan_annexb_au(gAnnexbBuf, outItem.bytesused,
                                      s->h264Sps, s->h264Pps, s->h264Rbsp, &scan) != 0) {
            return -301;
        }
        int shRc = xring_h264_parse_slice_header(scan.slice_nal_hdr,
                                                 gAnnexbBuf + scan.slice_payload_offset,
                                                 scan.slice_payload_len,
                                                 s->h264Sps, s->h264Pps,
                                                 s->h264Rbsp, sizeof(s->h264Rbsp),
                                                 &s->h264Sh);
        if (shRc != 0) return -302;
        const struct XringH264Pps *pps = &s->h264Pps[s->h264Sh.pps_id];
        const struct XringH264Sps *sps = &s->h264Sps[pps->sps_id];
        if (!sps->valid) return -303;

        codedW = sps->coded_width;
        codedH = sps->coded_height;
        dispW = sps->display_width;
        dispH = sps->display_height;
        cropL = sps->crop_left;
        cropT = sps->crop_top;
        useP010 = false;

        if (!ensureSessionDpb(s, codedW, codedH, sps->max_num_ref_frames, 8u)) return -304;
        if (!ensureSharedPpu(codedW, codedH, false)) return -305;
        if (!ensureSharedStreamBuf(scan.vcl_stream_len + 64u)) return -306;
        if (!ensureHwAcquired()) return -307;

        uint8_t curPoolIdx = xring_h264_dpb_pick_free_pool_idx(&s->h264Dpb);
        int32_t curPoc = xring_h264_compute_poc(&s->h264Dpb, sps, &s->h264Sh);

        memcpy(gStreamBuf.va, gAnnexbBuf + scan.slice_sc_offset, scan.vcl_stream_len);
        memset(gStreamBuf.va + scan.vcl_stream_len, 0, 64u);

        uint8_t *qtableVa = gCmdBuf.va + kQtableOff;
        if (xring_vdec_h264_build_qtable(&s->h264Dpb, sps, pps, curPoc,
                                         qtableVa, kCmdBufBytes - kQtableOff) != 0) {
            return -308;
        }

        struct XringVdecH264FrameBuffers &fb = s->h264Fb;
        memset(&fb, 0, sizeof(fb));
        fb.stream_pa = gStreamBuf.pa;
        fb.stream_len = static_cast<uint32_t>(scan.vcl_stream_len);
        fb.stream_buf_len = static_cast<uint32_t>((scan.vcl_stream_len + 0xFFFu) & ~static_cast<size_t>(0xFFFu));
        if (fb.stream_buf_len > static_cast<uint32_t>(gStreamBuf.size)) {
            fb.stream_buf_len = static_cast<uint32_t>(gStreamBuf.size);
        }
        fb.qtable_pa = gCmdBuf.pa + kQtableOff;
        fb.vert_mv_pa = gVertMvBuf.pa;
        fb.aux_edge_pa = gAuxEdgeBuf.pa;
        fb.vert_filt_pa = gVertFiltBuf.pa;
        for (uint32_t k = 0u; k < s->dpbPoolCount; ++k) {
            fb.pool_y_pa[k] = s->dpbPool[k].y.pa;
            fb.pool_uv_pa[k] = s->dpbPool[k].uv.pa;
            fb.pool_dmv_pa[k] = s->dpbPool[k].dmv.pa;
        }
        fb.cur_dpb_y_pa = fb.pool_y_pa[curPoolIdx];
        fb.cur_dpb_uv_pa = fb.pool_uv_pa[curPoolIdx];
        fb.cur_dpb_dmv_pa = fb.pool_dmv_pa[curPoolIdx];
        fb.ppu_y_pa = gPpuYBuf.pa;
        fb.ppu_uv_pa = gPpuUvBuf.pa;
        fb.ppu_y_stride = sps->coded_width;
        fb.ppu_uv_stride = sps->coded_width;
        fb.status_pa = gCmdBuf.pa + kStatusOff;

        uint32_t cmdBytes = 0u;
        if (xring_vdec_h264_build_regs(sps, pps, &s->h264Sh, &s->h264Dpb, &fb, 1u, gSwRegs) != 0 ||
            xring_vdec_hevc_build_vcmd(gSwRegs, fb.status_pa,
                                       reinterpret_cast<uint32_t *>(gCmdBuf.va), 4096u, &cmdBytes) != 0) {
            return -309;
        }

        uint32_t *statusVa = reinterpret_cast<uint32_t *>(gCmdBuf.va + kStatusOff);
        for (uint32_t i = 0u; i < 16u; ++i) statusVa[i] = 0xDEADBEEFu;

        cacheCleanPoC(gStreamBuf.va, fb.stream_buf_len);
        cacheCleanPoC(qtableVa, kCmdBufBytes - kQtableOff);
        cacheCleanPoC(gCmdBuf.va, cmdBytes);
        cacheCleanInvalPoC(statusVa, 256u);

        int hwRc = xring_vcodec_d5500_hw_exec_vcmd(gCmdBuf.pa, cmdBytes, fb.status_pa, statusVa,
                                                   &sw1, &irq, &cyc, &dtUs);
        cacheCleanInvalPoC(statusVa, 256u);
        size_t ppuYUsed = static_cast<size_t>(codedW) * static_cast<size_t>(codedH);
        size_t ppuUvUsed = static_cast<size_t>(codedW) * static_cast<size_t>(codedH / 2u);
        cacheCleanInvalPoC(gPpuYBuf.va, ppuYUsed);
        cacheCleanInvalPoC(gPpuUvBuf.va, ppuUvUsed);
        if (hwRc != 0 || (sw1 & XRING_VC9000D_SW1_DEC_RDY_INT) == 0u) {
            kprintf("[JINGHU_VDEC] H264 HW FAIL rc=%d sw1=0x%08x irq=0x%x %ux%u\n",
                    hwRc, sw1, irq, dispW, dispH);
            return -310;
        }
        xring_h264_dpb_mark_after_decode(&s->h264Dpb, sps, &s->h264Sh, curPoolIdx, curPoc);
        __atomic_fetch_add(&gStatH264, 1u, __ATOMIC_RELAXED);
    } else {
        return -104;
    }

    /* Copy decoded raster P010LE or NV12 into queued CAPTURE buffer */
    IOMemoryMap *capMap = capItem.memory->createMappingInTask(kernel_task, 0, kIOMapAnywhere);
    uint8_t *dstBase = capMap ? reinterpret_cast<uint8_t *>(capMap->getVirtualAddress()) : nullptr;
    if (!dstBase) {
        if (capMap) capMap->release();
        return -401;
    }

    uint32_t copyW = (dispW < s->displayW) ? dispW : s->displayW;
    uint32_t copyH = (dispH < s->displayH) ? dispH : s->displayH;
    uint32_t dstStride = s->capStride;
    size_t dstUvOff = static_cast<size_t>(dstStride) * static_cast<size_t>(s->displayH);
    size_t dstNeed = dstUvOff + static_cast<size_t>(dstStride) * static_cast<size_t>((s->displayH + 1u) / 2u);
    if (dstNeed > capItem.length) {
        capMap->release();
        return -402;
    }

    uint32_t ppuRow = useP010 ? (codedW * 2u) : codedW;
    int cprc = 0;
    if ((s->is10Bit && useP010) || (!s->is10Bit && !useP010)) {
        /* Fast native NEON memcpy path (replaces byte-by-byte xring_d5500_memcpy loop) */
        size_t bpp = s->is10Bit ? 2u : 1u;
        size_t rowBytes = static_cast<size_t>(copyW) * bpp;
        size_t cropX = static_cast<size_t>(cropL) * bpp;
        uint32_t uvH = copyH >> 1;
        if (cropL == 0u && cropT == 0u && ppuRow == dstStride && rowBytes == dstStride) {
            memcpy(dstBase, gPpuYBuf.va, rowBytes * static_cast<size_t>(copyH));
            memcpy(dstBase + dstUvOff, gPpuUvBuf.va, rowBytes * static_cast<size_t>(uvH));
        } else {
            for (uint32_t r = 0u; r < copyH; ++r) {
                memcpy(dstBase + static_cast<size_t>(r) * dstStride,
                       gPpuYBuf.va + static_cast<size_t>(cropT + r) * ppuRow + cropX,
                       rowBytes);
            }
            for (uint32_t r = 0u; r < uvH; ++r) {
                memcpy(dstBase + dstUvOff + static_cast<size_t>(r) * dstStride,
                       gPpuUvBuf.va + static_cast<size_t>((cropT >> 1) + r) * ppuRow + cropX,
                       rowBytes);
            }
        }
    } else {
        cprc = xring_d5500_copy_p010_to_nv12_cropped(gPpuYBuf.va, ppuRow,
                                                     gPpuUvBuf.va, ppuRow,
                                                     dstBase, dstStride,
                                                     dstBase + dstUvOff, dstStride,
                                                     cropL, cropT, copyW, copyH);
    }
    capMap->release();
    if (cprc != 0) return -403;

    *outBytesUsed = static_cast<uint32_t>(dstNeed);
    gStatLastW = copyW;
    gStatLastH = copyH;
    gStatLastUs = dtUs;
    return 0;
}

static void vdecWorkerMain(void *, wait_result_t)
{
    /* Pre-allocate split-plane 4K PPU + 8 DPB slots (~160 MiB) asynchronously here so
     * LegacyDisplayProbe returns in <0.1 ms while early boot physical RAM is unfragmented. */
    preallocWorkerDmaPools();

    uint32_t rrCursor = 0u;
    for (;;) {
        VdecSession *pick = nullptr;
        int workKind = 0; /* 1=probe, 2=decode, 3=drain */
        QueuedOut outItem = {};
        QueuedCap capItem = {};
        uint32_t sid = 0u;

        IOLockLock(gLock);
        for (;;) {
            for (uint32_t step = 0u; step < kMaxSessions; ++step) {
                uint32_t idx = (rrCursor + step) % kMaxSessions;
                VdecSession *s = gSessions[idx];
                if (!s || !s->inUse || s->closing || s->busy) continue;

                if (s->outputStreaming && outCount(s) > 0u) {
                    if (!s->captureConfigured && !s->sourceChangeSent) {
                        pick = s;
                        workKind = 1;
                        outItem = s->outQ[s->outTail % kOutQueueCap];
                        sid = s->id;
                        s->busy = true;
                        rrCursor = (idx + 1u) % kMaxSessions;
                        break;
                    }
                    if (s->captureConfigured && s->captureStreaming && capCount(s) > 0u) {
                        pick = s;
                        workKind = 2;
                        outItem = s->outQ[s->outTail++ % kOutQueueCap];
                        capItem = s->capQ[s->capTail++ % kCapQueueCap];
                        sid = s->id;
                        s->busy = true;
                        rrCursor = (idx + 1u) % kMaxSessions;
                        break;
                    }
                }
                if (s->drainRequested && outCount(s) == 0u) {
                    pick = s;
                    workKind = 3;
                    s->drainRequested = false;
                    if (s->captureStreaming && capCount(s) > 0u) {
                        capItem = s->capQ[s->capTail++ % kCapQueueCap];
                    }
                    sid = s->id;
                    s->busy = true;
                    rrCursor = (idx + 1u) % kMaxSessions;
                    break;
                }
            }
            if (pick) break;
            if (gHwAcquired) {
                AbsoluteTime idleDl = {};
                clock_interval_to_deadline(3000u, kMillisecondScale, &idleDl);
                int w = IOLockSleepDeadline(gLock, &gWorkerStarted, idleDl, THREAD_UNINT);
                if (w == THREAD_TIMED_OUT && gHwAcquired) {
                    /* Verify still no pending work before releasing VC9000D power rails */
                    bool anyPending = false;
                    for (uint32_t i = 0u; i < kMaxSessions; ++i) {
                        VdecSession *s = gSessions[i];
                        if (s && s->inUse && !s->closing &&
                            ((s->outputStreaming && outCount(s) > 0u) || s->drainRequested)) {
                            anyPending = true;
                            break;
                        }
                    }
                    if (!anyPending) {
                        gHwAcquired = false;
                        IOLockUnlock(gLock);
                        int offRc = xring_vcodec_d5500_hw_release();
                        uint32_t po = __atomic_add_fetch(&gStatHwPowerOffs, 1u, __ATOMIC_RELAXED);
                        kprintf("[JINGHU_VDEC] idle power-off #%u rc=%d (sess=%u)\n",
                                po, offRc, gStatActiveSessions);
                        IOLockLock(gLock);
                    }
                }
            } else {
                IOLockSleep(gLock, &gWorkerStarted, THREAD_UNINT);
            }
        }
        IOLockUnlock(gLock);

        if (workKind == 1) {
            int prc = probeSessionFormat(pick, outItem);
            bool discardOut = false;
            bool emitSrcChg = false;
            IOLockLock(gLock);
            if (!pick->closing) {
                if (prc == 1) {
                    pick->sourceChangeSent = true;
                    emitSrcChg = true;
                } else {
                    if (outCount(pick) > 0u) {
                        pick->outTail++;
                        discardOut = true;
                    }
                }
            }
            pick->busy = false;
            IOLockWakeup(gLock, pick, false);
            IOLockUnlock(gLock);

            if (emitSrcChg) {
                emitSinkEvent(sid, kEventSourceChange);
            } else if (discardOut) {
                emitSinkDqbuf(sid, kTypeOutputMplane, outItem.index, 0u, 0u, outItem.sec, outItem.usec);
            }
        } else if (workKind == 2) {
            uint32_t outBytes = 0u;
            int drc = decodeOneFrame(pick, outItem, capItem, &outBytes);
            bool wasClosing = false;
            IOLockLock(gLock);
            wasClosing = pick->closing;
            pick->busy = false;
            IOLockWakeup(gLock, pick, false);
            IOLockUnlock(gLock);

            if (!wasClosing) {
                emitSinkDqbuf(sid, kTypeOutputMplane, outItem.index, 0u, 0u, outItem.sec, outItem.usec);
                if (drc == 0) {
                    __atomic_fetch_add(&gStatFramesOk, 1u, __ATOMIC_RELAXED);
                    emitSinkDqbuf(sid, kTypeCaptureMplane, capItem.index, outBytes, 0u, outItem.sec, outItem.usec);
                } else {
                    __atomic_fetch_add(&gStatFramesErr, 1u, __ATOMIC_RELAXED);
                    gStatLastErr = drc;
                    emitSinkDqbuf(sid, kTypeCaptureMplane, capItem.index, 0u, kBufFlagError, outItem.sec, outItem.usec);
                }
            }
        } else if (workKind == 3) {
            bool wasClosing = false;
            IOLockLock(gLock);
            wasClosing = pick->closing;
            pick->busy = false;
            IOLockWakeup(gLock, pick, false);
            IOLockUnlock(gLock);

            if (!wasClosing) {
                if (capItem.memory) {
                    emitSinkDqbuf(sid, kTypeCaptureMplane, capItem.index, 0u, kBufFlagLast, 0, 0);
                }
                emitSinkEvent(sid, kEventEos);
            }
        }
    }
}

/* Sysctl kern.jinghu_vdec_status & kern.jinghu_vdec_div for live diagnostics & clock tuning */
static int jinghu_vdec_status_sysctl(struct sysctl_oid *oidp, void *, int, struct sysctl_req *req)
{
    char buf[384];
    uint32_t divCur = gVdecClkDivCur;
    uint32_t sw = gVdecClkSw;
    uint32_t pmhz = vdecParentMhz(sw);
    snprintf(buf, sizeof(buf),
             "ready=%u hw=%u(vcd=0x%08x,sw=%u,clk=%uMHz,div=%u->%u,poff=%u) pool=%u/%u(want=%u) sess=%u(open=%u,close=%u) "
             "dec(ok=%u,err=%u,hevc10=%u,hevc8=%u,h264=%u,last=%ux%u,%uus,rc=%d) "
             "vt(stg=%u,open=%u,sess=%u,in=%u,out=%u,err=%u@%u/%d)",
             gReady ? 1u : 0u,
             gHwAcquired ? 1u : 0u, gHwVcdId, sw,
             gHwAcquired ? (pmhz / (divCur + 1u)) : 0u, gVdecClkDivOrig, divCur, gStatHwPowerOffs,
             gDpbPoolUsedCount, gDpbPoolReadyCount, gStatWantSlots,
             gStatActiveSessions, gStatOpens, gStatCloses,
             gStatFramesOk, gStatFramesErr, gStatHevc10, gStatHevc8, gStatH264,
             gStatLastW, gStatLastH, gStatLastUs, gStatLastErr,
             vt_paravirt_stage, vt_paravirt_opens, vt_host_sessions,
             vt_host_frames_in, vt_host_frames_out,
             vt_host_errors, vt_host_error_stage, vt_host_error_value);
    return sysctl_handle_string(oidp, buf, sizeof(buf), req);
}

static int jinghu_vdec_div_sysctl(struct sysctl_oid *oidp, void *, int, struct sysctl_req *req)
{
    int val = static_cast<int>(__atomic_load_n(&gVdecTargetDiv, __ATOMIC_ACQUIRE));
    int err = sysctl_handle_int(oidp, &val, 0, req);
    if (err || !req->newptr) return err;
    if (val < 0 || val > 63) return EINVAL;
    __atomic_store_n(&gVdecTargetDiv, static_cast<uint32_t>(val), __ATOMIC_RELEASE);
    if (gHwAcquired) {
        programVdecCoreClock(static_cast<uint32_t>(val));
    }
    return 0;
}

static struct sysctl_oid gVdecStatusOid;
static struct sysctl_oid gVdecDivOid;

} // namespace

/* ============================================================================
 * Public IrisMedia.h Backend Implementation (C++ linkage matching IrisMedia.h)
 * ============================================================================ */

unsigned iris_media_devices(void)
{
    return 1u;
}

bool iris_media_is_up(unsigned device)
{
    return (device == IrisMediaDecoder) && __atomic_load_n(&gReady, __ATOMIC_ACQUIRE);
}

const char *iris_media_card(unsigned device)
{
    return (device == IrisMediaDecoder) ? "xring-vc9000d-decoder" : "";
}

void iris_media_set_sink(unsigned device,
                         void (*sink)(void *context, const uint8_t *event, uint32_t size),
                         void *context)
{
    if (device != IrisMediaDecoder || !gLock) return;
    IOLockLock(gLock);
    gSink = sink;
    gSinkCtx = context;
    IOLockUnlock(gLock);
}

int iris_media_open(unsigned device, uint32_t *session)
{
    if (device != IrisMediaDecoder || !session || !gLock) return -EINVAL;
    auto *s = reinterpret_cast<VdecSession *>(IOMallocZeroData(sizeof(VdecSession)));
    if (!s) return -ENOMEM;

    IOLockLock(gLock);
    int slot = -1;
    for (uint32_t i = 0u; i < kMaxSessions; ++i) {
        if (!gSessions[i]) {
            slot = static_cast<int>(i);
            break;
        }
    }
    if (slot < 0) {
        IOLockUnlock(gLock);
        IOFreeData(s, sizeof(VdecSession));
        return -ENOMEM;
    }
    uint32_t sid = gNextSessionId++;
    if (sid == 0u) sid = gNextSessionId++;
    s->id = sid;
    s->inUse = true;
    s->outBufSize = static_cast<uint32_t>(kMaxStreamBytes);
    for (uint32_t i = 0u; i < XRING_H264_MAX_DPB_POOL; ++i) {
        s->dpbPool[i].poolIdx = -1;
    }
    gSessions[slot] = s;
    __atomic_fetch_add(&gStatActiveSessions, 1u, __ATOMIC_RELAXED);
    __atomic_fetch_add(&gStatOpens, 1u, __ATOMIC_RELAXED);
    *session = sid;
    IOLockUnlock(gLock);
    return 0;
}

int iris_media_close(unsigned device, uint32_t session)
{
    if (device != IrisMediaDecoder || !gLock) return -EINVAL;
    VdecSession *s = nullptr;
    int slot = -1;

    IOLockLock(gLock);
    for (uint32_t i = 0u; i < kMaxSessions; ++i) {
        if (gSessions[i] && gSessions[i]->id == session) {
            s = gSessions[i];
            slot = static_cast<int>(i);
            break;
        }
    }
    if (!s) {
        IOLockUnlock(gLock);
        return -ENOENT;
    }
    s->closing = true;
    s->outputStreaming = false;
    s->captureStreaming = false;
    s->drainRequested = false;
    IOLockWakeup(gLock, &gWorkerStarted, false);
    while (s->busy) {
        IOLockSleep(gLock, s, THREAD_UNINT);
    }
    s->outHead = s->outTail = 0u;
    s->capHead = s->capTail = 0u;
    gSessions[slot] = nullptr;
    if (__atomic_load_n(&gStatActiveSessions, __ATOMIC_RELAXED) > 0u) {
        __atomic_fetch_sub(&gStatActiveSessions, 1u, __ATOMIC_RELAXED);
    }
    __atomic_fetch_add(&gStatCloses, 1u, __ATOMIC_RELAXED);
    IOLockUnlock(gLock);

    freeSessionDpb(s);
    IOFreeData(s, sizeof(VdecSession));
    return 0;
}

int iris_media_ioctl(unsigned device, uint32_t session, uint32_t code,
                     void *payload, uint32_t out, uint32_t in)
{
    (void)out;
    (void)in;
    if (device != IrisMediaDecoder || !gLock) return -EINVAL;

    IOLockLock(gLock);
    VdecSession *s = findSessionLocked(session);
    if (!s || s->closing) {
        IOLockUnlock(gLock);
        return -ENOENT;
    }

    int rc = 0;
    switch (code) {
    case kIocSubscribeEvent:
        rc = 0;
        break;

    case kIocEnumFramesizes: {
        if (!payload || in < 44u) { rc = -EINVAL; break; }
        auto *sizes = reinterpret_cast<uint32_t *>(payload);
        uint32_t fmt = sizes[1];
        if (fmt == kPixFmtH264 || fmt == kPixFmtHevc) {
            sizes[2] = 2u; /* V4L2_FRMSIZE_TYPE_STEPWISE */
            sizes[3] = 64u;
            sizes[4] = XRING_D5500_MAX_WIDTH;
            sizes[5] = 2u;
            sizes[6] = 64u;
            sizes[7] = XRING_D5500_MAX_HEIGHT;
            sizes[8] = 2u;
        } else {
            /* Refuse VP9 / AV1 cleanly via 0x0 size range -> SW fallback */
            sizes[2] = 2u;
            sizes[3] = 0u;
            sizes[4] = 0u;
            sizes[5] = 2u;
            sizes[6] = 0u;
            sizes[7] = 0u;
            sizes[8] = 2u;
        }
        rc = 0;
        break;
    }

    case kIocSFmt: {
        if (!payload || out < sizeof(V4l2Format)) { rc = -EINVAL; break; }
        auto *f = reinterpret_cast<V4l2Format *>(payload);
        if (f->type == kTypeOutputMplane) {
            if (f->pixelformat == kPixFmtH264) {
                s->codec = CodecH264;
            } else if (f->pixelformat == kPixFmtHevc) {
                s->codec = CodecHevc;
            } else {
                rc = -EINVAL;
                break;
            }
            s->initWidth = f->width;
            s->initHeight = f->height;
            uint32_t wantSz = f->planes[0].sizeimage;
            if (wantSz < 512u * 1024u) wantSz = 512u * 1024u;
            if (wantSz > kMaxStreamBytes) wantSz = static_cast<uint32_t>(kMaxStreamBytes);
            s->outBufSize = wantSz;
            f->num_planes = 1u;
            f->planes[0].sizeimage = wantSz;
            rc = 0;
        } else if (f->type == kTypeCaptureMplane) {
            rc = 0;
        } else {
            rc = -EINVAL;
        }
        break;
    }

    case kIocGFmt: {
        if (!payload || in < sizeof(V4l2Format)) { rc = -EINVAL; break; }
        auto *f = reinterpret_cast<V4l2Format *>(payload);
        if (f->type == kTypeCaptureMplane) {
            if (!s->captureConfigured) {
                uint32_t w = s->initWidth ? s->initWidth : 1920u;
                uint32_t h = s->initHeight ? s->initHeight : 1080u;
                computeCaptureGeometry(s, w, h, w, h, false);
            }
            f->width = s->displayW;
            f->height = s->displayH;
            f->pixelformat = s->is10Bit ? kPixFmtP010 : kPixFmtNv12;
            f->num_planes = 1u;
            f->planes[0].bytesperline = s->capStride;
            f->planes[0].sizeimage = s->capSizeImage;
            rc = 0;
        } else {
            rc = -EINVAL;
        }
        break;
    }

    case kIocGCtrl: {
        if (!payload || in < 8u) { rc = -EINVAL; break; }
        auto *ctrl = reinterpret_cast<uint32_t *>(payload);
        if (ctrl[0] == kCidMinBufsCapture) {
            ctrl[1] = 4u; /* VtHost adds +2 -> 6 capture buffers */
            rc = 0;
        } else {
            rc = -EINVAL;
        }
        break;
    }

    case kIocSCtrl: {
        if (!payload || out < 8u) { rc = -EINVAL; break; }
        auto *ctrl = reinterpret_cast<uint32_t *>(payload);
        if (ctrl[0] == kCidDecDispDelayEn || ctrl[0] == kCidDecDispDelay) {
            rc = 0; /* Advertise decode-order delivery (0 display delay) */
        } else {
            rc = -EINVAL;
        }
        break;
    }

    case kIocReqbufs: {
        if (!payload || out < 12u) { rc = -EINVAL; break; }
        auto *req = reinterpret_cast<uint32_t *>(payload);
        uint32_t cnt = req[0];
        uint32_t type = req[1];
        if (type == kTypeOutputMplane) {
            if (cnt > kOutQueueCap) cnt = kOutQueueCap;
            s->outBufCount = cnt;
            req[0] = cnt;
            rc = 0;
        } else if (type == kTypeCaptureMplane) {
            if (cnt > kCapQueueCap) cnt = kCapQueueCap;
            s->capBufCount = cnt;
            req[0] = cnt;
            rc = 0;
        } else {
            rc = -EINVAL;
        }
        break;
    }

    case kIocQuerybuf: {
        if (!payload || in < sizeof(V4l2Buffer)) { rc = -EINVAL; break; }
        auto *b = reinterpret_cast<V4l2Buffer *>(payload);
        if (b->type == kTypeOutputMplane) {
            b->plane.length = s->outBufSize ? s->outBufSize : static_cast<uint32_t>(kMaxStreamBytes);
            rc = 0;
        } else if (b->type == kTypeCaptureMplane) {
            b->plane.length = s->capSizeImage;
            rc = 0;
        } else {
            rc = -EINVAL;
        }
        break;
    }

    case kIocStreamon: {
        if (!payload || out < 4u) { rc = -EINVAL; break; }
        uint32_t type = *reinterpret_cast<uint32_t *>(payload);
        if (type == kTypeOutputMplane) {
            s->outputStreaming = true;
        } else if (type == kTypeCaptureMplane) {
            s->captureStreaming = true;
        } else {
            rc = -EINVAL;
            break;
        }
        IOLockWakeup(gLock, &gWorkerStarted, false);
        rc = 0;
        break;
    }

    case kIocStreamoff: {
        if (!payload || out < 4u) { rc = -EINVAL; break; }
        uint32_t type = *reinterpret_cast<uint32_t *>(payload);
        if (type == kTypeOutputMplane) {
            s->outputStreaming = false;
            while (s->busy) {
                IOLockSleep(gLock, s, THREAD_UNINT);
            }
            s->outHead = s->outTail = 0u;
        } else if (type == kTypeCaptureMplane) {
            s->captureStreaming = false;
            while (s->busy) {
                IOLockSleep(gLock, s, THREAD_UNINT);
            }
            s->capHead = s->capTail = 0u;
        } else {
            rc = -EINVAL;
            break;
        }
        rc = 0;
        break;
    }

    case kIocDecoderCmd: {
        if (!payload || out < 4u) { rc = -EINVAL; break; }
        uint32_t cmd = *reinterpret_cast<uint32_t *>(payload);
        if (cmd == kDecCmdStop) {
            s->drainRequested = true;
            IOLockWakeup(gLock, &gWorkerStarted, false);
            rc = 0;
        } else if (cmd == kDecCmdStart) {
            s->drainRequested = false;
            rc = 0;
        } else {
            rc = -EINVAL;
        }
        break;
    }

    default:
        rc = -EINVAL;
        break;
    }

    IOLockUnlock(gLock);
    return rc;
}

int iris_media_qbuf(unsigned device, uint32_t session, void *v4l2_buffer, IOMemoryDescriptor *memory)
{
    if (device != IrisMediaDecoder || !v4l2_buffer || !memory || !gLock) return -EINVAL;
    auto *b = reinterpret_cast<V4l2Buffer *>(v4l2_buffer);

    IOLockLock(gLock);
    VdecSession *s = findSessionLocked(session);
    if (!s || s->closing) {
        IOLockUnlock(gLock);
        return -ENOENT;
    }

    int rc = 0;
    if (b->type == kTypeOutputMplane) {
        if (outCount(s) >= kOutQueueCap) {
            rc = -EAGAIN;
        } else {
            QueuedOut &q = s->outQ[s->outHead++ % kOutQueueCap];
            q.index = b->index;
            q.bytesused = b->plane.bytesused ? b->plane.bytesused : b->bytesused;
            q.sec = b->sec;
            q.usec = b->usec;
            q.memory = memory;
            IOLockWakeup(gLock, &gWorkerStarted, false);
        }
    } else if (b->type == kTypeCaptureMplane) {
        if (capCount(s) >= kCapQueueCap) {
            rc = -EAGAIN;
        } else {
            QueuedCap &q = s->capQ[s->capHead++ % kCapQueueCap];
            q.index = b->index;
            q.length = b->plane.length ? b->plane.length : s->capSizeImage;
            q.memory = memory;
            IOLockWakeup(gLock, &gWorkerStarted, false);
        }
    } else {
        rc = -EINVAL;
    }

    IOLockUnlock(gLock);
    return rc;
}

/* Stubs for weak hooks referenced by XringVcodecHw.cpp in static Mach-O link */
extern "C" void xring_vcodec_d5500_boot_hook(uint32_t, uint32_t) {}
extern "C" void xring_vcodec_d5500_get_stats(uint32_t *out_enabled, uint32_t *out_published,
                                             uint32_t *out_sessions, uint32_t *out_frames_ok,
                                             uint32_t *out_frames_err, int32_t *out_last_err)
{
    if (out_enabled)    *out_enabled    = gReady ? 1u : 0u;
    if (out_published)  *out_published  = (vt_paravirt_stage >= 2u) ? 1u : 0u;
    if (out_sessions)   *out_sessions   = __atomic_load_n(&gStatActiveSessions, __ATOMIC_RELAXED);
    if (out_frames_ok)  *out_frames_ok  = __atomic_load_n(&gStatFramesOk, __ATOMIC_RELAXED);
    if (out_frames_err) *out_frames_err = __atomic_load_n(&gStatFramesErr, __ATOMIC_RELAXED);
    if (out_last_err)   *out_last_err   = __atomic_load_n(&gStatLastErr, __ATOMIC_RELAXED);
}

extern "C" void sheng_video_probe(void)
{
    uint32_t en = 1u;
    PE_parse_boot_argn("jinghu-vdec", &en, sizeof(en));
    if (en == 0u) {
        kprintf("[JINGHU_VDEC] disabled by jinghu-vdec=0\n");
        return;
    }
    uint32_t bootDiv = kVdecDefDivVal;
    if (PE_parse_boot_argn("jinghu-vdec-div", &bootDiv, sizeof(bootDiv)) && bootDiv <= 63u) {
        __atomic_store_n(&gVdecTargetDiv, bootDiv, __ATOMIC_RELEASE);
    }

    if (!gLock) {
        gLock = IOLockAlloc();
        if (!gLock) return;
    }

    if (!gWorkerStarted) {
        thread_t th = THREAD_NULL;
        if (kernel_thread_start(vdecWorkerMain, nullptr, &th) != KERN_SUCCESS) {
            kprintf("[JINGHU_VDEC] failed to start worker thread\n");
            return;
        }
        thread_deallocate(th);
        gWorkerStarted = true;
    }

    __atomic_store_n(&gReady, true, __ATOMIC_RELEASE);

    /* Register kern.jinghu_vdec_status sysctl */
    gVdecStatusOid.oid_parent = &sysctl__kern_children;
    gVdecStatusOid.oid_number = OID_AUTO;
    gVdecStatusOid.oid_kind = int(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gVdecStatusOid.oid_name = "jinghu_vdec_status";
    gVdecStatusOid.oid_handler = jinghu_vdec_status_sysctl;
    gVdecStatusOid.oid_fmt = "A";
    gVdecStatusOid.oid_descr = "XRING O1 VC9000D hardware video decoder status";
    gVdecStatusOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gVdecStatusOid);

    gVdecDivOid.oid_parent = &sysctl__kern_children;
    gVdecDivOid.oid_number = OID_AUTO;
    gVdecDivOid.oid_kind = int(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gVdecDivOid.oid_name = "jinghu_vdec_div";
    gVdecDivOid.oid_handler = jinghu_vdec_div_sysctl;
    gVdecDivOid.oid_fmt = "I";
    gVdecDivOid.oid_descr = "XRING O1 clk_vdec_core divider (1671MHz/(div+1))";
    gVdecDivOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gVdecDivOid);

    int vtRc = vt_paravirt_attach();
    kprintf("[JINGHU_VDEC] VC9000D VtParavirt bridge ready (vt_paravirt_attach=%d stage=%u)\n",
            vtRc, vt_paravirt_stage);
}
