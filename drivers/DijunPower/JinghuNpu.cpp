// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * JinghuNpu.cpp (Boot 6b Hardened Full-Function Upgrade) — XRING O1 NPU / HPC
 * (6-Core VeriSilicon VIP9000 NanoQI MP6, 44 TOPS INT8, 10MB VIP-SRAM, 252KB OCM)
 * Native macOS 27.3 Kernel Driver for Xiaomi 15S Pro (dijun / O2S)
 *
 * Verified against dijun_live.dts, O1-WoA-Drivers/drivers/npu_hpc/o1npu_core.c,
 * xring-modules/drivers/smmu/xring_smmuv3.c (xring_smmu_tcu_ctrl_power),
 * xring-modules/drivers/regulator/xr_ip_regulator_core.c (flowctrl 0xC3000C00),
 * and xring-modules/drivers/hpc/hrp/{hpc_boot.c,hpc_tee_ca.c,hpc_atf.c}.
 *
 * Controls via `sysctl -w kern.jinghu_npu_ctrl=N`:
 *   0    : Clean power OFF: unlink SMMU TCU Q-channel -> OCM -> VDSP -> SUBSYS -> NPU_USAGE_IDLE
 *   1    : Safe npu_subsys power ON (hwlock83 + NPU_USAGE_ACPU + Mode-3 SUBSYS ON +
 *          EL3 FlowCtrl SMC 0xC3000C00(5) + 0xC3002300/0xC3002501 check; does NOT touch SMMU yet)
 *   2    : VirtIO RPMsg ("hpc,rpmsg") vring single loopback self-test
 *   3    : Vote VDSP + OCM power domains ON (Mode 3 arb=2,6 + FlowCtrl SMC 0xC3000C00(6))
 *   4    : Probe MiTEE HPC_TA_UUID (8aaaf201-2480-0000-abe2-0002a5d5c518) session via SP 0x8003
 *   5    : 64-packet VirtIO RPMsg vring throughput/latency benchmark
 *   6    : SMMU TCU Q-channel link-up (0xE9615000 CG+PD) + live ARM SMMUv3 IDR0/1/3/5 +
 *          HPC Mailbox RIS(2..4) verification (HARD-GATED on SUBSYS active + 0x2EE!)
 *   7    : Read-only VDSP/XRP BL31 status SMC (FID_BL31_HPC_XRP_READREG = 0xC3000406)
 *   177 / 355 / 538 / 855 / 1200 : VoteMng Mode 2 5-OPP frequency vote (MHz)
 */

#include "o1npu_core.h"

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/processor.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_time.h>
#include <stdint.h>
#include <string.h>

extern "C" {
int printf(const char *fmt, ...);
vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
processor_t cpu_to_processor(int cpu);
processor_t thread_bind(processor_t processor);
int jinghu_mitee_probe_ta_uuid(const uint8_t uuid[16], const char *label,
                               uint32_t *outRet, uint32_t *outOrigin) __attribute__((weak_import));
}

namespace {

/* Stock XRING O1 HPC MiTEE TA UUID (hpc_tee_ca.c): 8aaaf201-2480-0000-abe2-0002a5d5c518 */
static const uint8_t kHpcTaUuid[16] = {
    0x8Au, 0xAAu, 0xF2u, 0x01u, 0x24u, 0x80u, 0x00u, 0x00u,
    0xABu, 0xE2u, 0x00u, 0x02u, 0xA5u, 0xD5u, 0xC5u, 0x18u
};

/* XRING SMMU TCU wrapper Q-channel registers @ 0xE9615000 (xring_smmu_wrapper_reg.h) */
constexpr uint32_t kSmmuTcuCgCtrl       = 0x08u;
constexpr uint32_t kSmmuTcuCgState      = 0x0Cu;
constexpr uint32_t kSmmuTcuPdCtrl       = 0x10u;
constexpr uint32_t kSmmuTcuPdState      = 0x14u;
constexpr uint32_t kSmmuTcuQreqnCgSet   = 0x00010100u;
constexpr uint32_t kSmmuTcuCgCtrlEn     = (1u << 17);
constexpr uint32_t kSmmuTcuQacceptnCg   = (1u << 7);
constexpr uint32_t kSmmuTcuQreqnPd      = (1u << 0);
constexpr uint32_t kSmmuTcuQacceptnPd   = (1u << 2);

struct NpuMmioWin {
    uint64_t phys = 0ULL;
    uint32_t size = 0u;
    volatile uint8_t *va = nullptr;

    bool map(uint64_t pa, uint32_t sz) {
        if (va) return true;
        vm_offset_t v = ml_io_map(static_cast<vm_offset_t>(pa), sz);
        if (!v) return false;
        phys = pa;
        size = sz;
        va   = reinterpret_cast<volatile uint8_t *>(v);
        return true;
    }
};

struct JinghuNpuState {
    IOLock *lock = nullptr;
    bool initialized = false;
    bool mapped = false;

    NpuMmioWin wVote;    /* 0xEB010000 VoteMng XCTRL_CPU */
    NpuMmioWin wHwlock;  /* 0xE1500000 LPIS hwspinlock bank 1 */
    NpuMmioWin wActrl;   /* 0xE1508000 LPIS ACTRL */
    NpuMmioWin wSmmuTcu; /* 0xE9615000 npu_smmu_tcu Q-channel wrapper (gated on SUBSYS!) */
    NpuMmioWin wSmmu;    /* 0xE9400000 ARM SMMUv3 NPU (gated on TCU link-up!) */
    NpuMmioWin wMbox;    /* 0xE9626000 HPC Mailbox IPCM (gated on SUBSYS!) */

    uint32_t stage = 0u;      /* 0=init, 3=ro_telemetry, 5=powered, 6=tcu+smmu+mbox verified */
    uint32_t powerMask = 0u;  /* active O1NPU_PWR_DOMAIN_* voted by macOS */
    uint32_t reqOppMhz = 0u;
    int32_t  lastCtrlCmd = 0;
    int32_t  lastCtrlRc  = 0;

    bool     tcuLinked = false;
    uint32_t tcuCgState = 0u;
    uint32_t tcuPdState = 0u;
    int32_t  tcuLinkRc = 0;
    uint64_t flowctrlRc = 0ULL;
    uint64_t xrpStatRc = 0ULL;
    uint64_t xrpStatVal = 0ULL;

    O1NPU_BOOT_TELEM   telem{};
    O1NPU_PROBE_RESULT probe{};
    O1NPU_VRING_QUEUE  vring{};
    uint32_t vringTestPass = 0u;
    uint32_t vringLastCrc  = 0u;
    uint64_t vringTasksDone = 0ULL;
    uint32_t vringBenchUs  = 0u;
    uint32_t vringBenchCnt = 0u;

    /* MiTEE HPC_TA_UUID probe telemetry */
    int32_t  teeRc = -1;
    uint32_t teeRet = 0xFFFFFFFFu;
    uint32_t teeOrigin = 0u;
    int32_t  vdspRc = 0;
    int32_t  ocmRc = 0;
};

static JinghuNpuState gNpu;

static uint64_t npuNowUs()
{
    uint64_t ns = 0ULL;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000ULL;
}

static void smc5OnCpu0(uint64_t fid, uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t out[5])
{
    processor_t p0 = cpu_to_processor(0);
    processor_t prev = thread_bind(p0);
    thread_block(THREAD_CONTINUE_NULL);
    register uint64_t r0 __asm__("x0") = fid;
    register uint64_t r1 __asm__("x1") = a1;
    register uint64_t r2 __asm__("x2") = a2;
    register uint64_t r3 __asm__("x3") = a3;
    register uint64_t r4 __asm__("x4") = a4;
    __asm__ volatile("smc #0"
                     : "+r"(r0), "+r"(r1), "+r"(r2), "+r"(r3), "+r"(r4)
                     :
                     : "x5", "x6", "x7", "memory");
    thread_bind(prev);
    if (out) {
        out[0] = r0; out[1] = r1; out[2] = r2; out[3] = r3; out[4] = r4;
    }
}

static volatile uint8_t *resolveNpuAperture(JinghuNpuState *s, uint64_t physBase, uint32_t off)
{
    if (!s || !o1npu_is_phys_addr_allowed(physBase, off, 4u)) return nullptr;
    switch (physBase) {
    case XRING_NPU_VOTE_MNG_BASE:    return s->wVote.va;
    case XRING_LPIS_HWSPINLOCK_BASE: return s->wHwlock.va;
    case XRING_LPIS_ACTRL_BASE:      return s->wActrl.va;
    case XRING_NPU_SMMU_BASE:        return s->wSmmu.va;
    case XRING_HPC_MBOX_BASE:        return s->wMbox.va;
    default: return nullptr;
    }
}

static uint32_t npuRd32(void *ctx, uint64_t physBase, uint32_t off)
{
    auto *s = static_cast<JinghuNpuState *>(ctx);
    volatile uint8_t *base = resolveNpuAperture(s, physBase, off);
    if (!base) return 0u;
    uint32_t v = *reinterpret_cast<volatile uint32_t *>(base + off);
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}

static void npuWr32(void *ctx, uint64_t physBase, uint32_t off, uint32_t val)
{
    auto *s = static_cast<JinghuNpuState *>(ctx);
    volatile uint8_t *base = resolveNpuAperture(s, physBase, off);
    if (!base) return;
    __asm__ volatile("dsb st" ::: "memory");
    *reinterpret_cast<volatile uint32_t *>(base + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

static void npuStallUs(void *, uint32_t us)
{
    if (us >= 1000u) IOSleep(us / 1000u);
    else IODelay(us);
}

static void npuSmc5(void *, uint64_t fid, uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t out[5])
{
    smc5OnCpu0(fid, a1, a2, a3, a4, out);
}

static O1NPU_HW_OPS makeNpuOps(JinghuNpuState *s)
{
    O1NPU_HW_OPS ops{};
    ops.ctx      = s;
    ops.rd32     = npuRd32;
    ops.wr32     = npuWr32;
    ops.stall_us = npuStallUs;
    ops.smc5     = npuSmc5;
    return ops;
}

static bool npuHwlockAcquire(const O1NPU_HW_OPS *ops)
{
    O1NPU_HWLOCK_SPEC sp{};
    if (o1npu_hwlock_compute(XRING_HPC_HWLOCK_GLOBAL_ID, XRING_HWLOCK_ACPU_MID, &sp) != 0) return false;
    const uint32_t midOff = sp.use_mid_h ? sp.mid_h_off : sp.mid_l_off;
    for (uint32_t i = 0u; i < 200u; ++i) {
        ops->wr32(ops->ctx, XRING_LPIS_HWSPINLOCK_BASE, sp.req_off, sp.req_val);
        uint32_t mid = (ops->rd32(ops->ctx, XRING_LPIS_HWSPINLOCK_BASE, midOff) >> sp.mid_shift) & 0xFFu;
        if (mid == XRING_HWLOCK_ACPU_MID) return true;
        IODelay(10);
    }
    return false;
}

static void npuHwlockRelease(const O1NPU_HW_OPS *ops)
{
    O1NPU_HWLOCK_SPEC sp{};
    if (o1npu_hwlock_compute(XRING_HPC_HWLOCK_GLOBAL_ID, XRING_HWLOCK_ACPU_MID, &sp) != 0) return;
    ops->wr32(ops->ctx, XRING_LPIS_HWSPINLOCK_BASE, sp.req_off, sp.clr_val);
}

static void npuSetUsageStatus(const O1NPU_HW_OPS *ops, uint32_t status)
{
    if (npuHwlockAcquire(ops)) {
        ops->wr32(ops->ctx, XRING_LPIS_ACTRL_BASE, XRING_LPIS_ACTRL_NPU_USAGE,
                  o1npu_encode_usage_write(status));
        npuHwlockRelease(ops);
    }
}

static void runVringSelftestLocked(JinghuNpuState *s, uint32_t count)
{
    static const uint8_t kPing[16] = {
        'O', '1', 'N', 'P', 'U', '_', 'V', 'I', 'P', '9', '0', '0', '0', '_', 'O', 'K'
    };
    const uint64_t t0 = npuNowUs();
    uint32_t okCnt = 0u, lastCrc = 0u;
    for (uint32_t i = 0u; i < count; ++i) {
        uint8_t msg[16];
        memcpy(msg, kPing, sizeof(msg));
        msg[14] = static_cast<uint8_t>(i & 0xFFu);
        msg[15] = static_cast<uint8_t>((i >> 8) & 0xFFu);
        uint32_t descIdx = 0u, crc = 0u;
        uint64_t taskId = 0ULL;
        int rc1 = o1npu_vring_enqueue(&s->vring, msg, sizeof(msg), &descIdx, &taskId, &crc);
        int rc2 = (rc1 == 0) ? o1npu_vring_complete_one(&s->vring, descIdx, sizeof(msg)) : -1;
        if (rc1 == 0 && rc2 == 0) {
            okCnt++;
            lastCrc = crc;
            s->vringTasksDone++;
        } else {
            break;
        }
    }
    const uint64_t dt = npuNowUs() - t0;
    s->vringTestPass = (okCnt == count) ? 1u : 0u;
    s->vringLastCrc  = lastCrc;
    if (count > 1u) {
        s->vringBenchCnt = okCnt;
        s->vringBenchUs  = static_cast<uint32_t>(dt);
    }
}

static uint32_t tcuRd32(JinghuNpuState *s, uint32_t off)
{
    if (!s || !s->wSmmuTcu.va || off >= 0x100u) return 0u;
    uint32_t v = *reinterpret_cast<volatile uint32_t *>(s->wSmmuTcu.va + off);
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}

static void tcuWr32(JinghuNpuState *s, uint32_t off, uint32_t val)
{
    if (!s || !s->wSmmuTcu.va || off >= 0x100u) return;
    __asm__ volatile("dsb st" ::: "memory");
    *reinterpret_cast<volatile uint32_t *>(s->wSmmuTcu.va + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

static int npuSmmuTcuCtrlPower(JinghuNpuState *s, bool on)
{
    if (!s || !s->wSmmuTcu.va) return -19;
    uint32_t pdSt = tcuRd32(s, kSmmuTcuPdState);
    s->tcuPdState = pdSt;
    s->tcuCgState = tcuRd32(s, kSmmuTcuCgState);

    if (on) {
        if ((pdSt & kSmmuTcuQacceptnPd) != 0u) {
            s->tcuLinked = true;
            return 0; /* Already linked up */
        }
        /* Step 1: CG Q-channel handshake (matches xring_smmu_tcu_ctrl_power) */
        tcuWr32(s, kSmmuTcuCgCtrl, kSmmuTcuQreqnCgSet);
        bool cgOk = false;
        for (uint32_t i = 0u; i < 1000u; ++i) {
            s->tcuCgState = tcuRd32(s, kSmmuTcuCgState);
            if ((s->tcuCgState & kSmmuTcuQacceptnCg) != 0u) {
                cgOk = true;
                break;
            }
            IODelay(50);
        }
        if (!cgOk) return -110;

        /* Step 2: PD Q-channel handshake */
        tcuWr32(s, kSmmuTcuPdCtrl, kSmmuTcuQreqnPd);
        bool pdOk = false;
        for (uint32_t i = 0u; i < 1000u; ++i) {
            s->tcuPdState = tcuRd32(s, kSmmuTcuPdState);
            if ((s->tcuPdState & kSmmuTcuQacceptnPd) != 0u) {
                pdOk = true;
                break;
            }
            IODelay(50);
        }
        if (!pdOk) return -111;

        /* Step 3: Enable automatic clock gating */
        tcuWr32(s, kSmmuTcuCgCtrl, kSmmuTcuQreqnCgSet | kSmmuTcuCgCtrlEn);
        s->tcuCgState = tcuRd32(s, kSmmuTcuCgState);
        s->tcuPdState = tcuRd32(s, kSmmuTcuPdState);
        s->tcuLinked = true;
        return 0;
    } else {
        if ((pdSt & kSmmuTcuQacceptnPd) == 0u) {
            s->tcuLinked = false;
            return 0;
        }
        tcuWr32(s, kSmmuTcuCgCtrl, kSmmuTcuQreqnCgSet);
        for (uint32_t i = 0u; i < 1000u; ++i) {
            s->tcuCgState = tcuRd32(s, kSmmuTcuCgState);
            if ((s->tcuCgState & kSmmuTcuQacceptnCg) != 0u) break;
            IODelay(50);
        }
        tcuWr32(s, kSmmuTcuPdCtrl, 0u);
        for (uint32_t i = 0u; i < 1000u; ++i) {
            s->tcuPdState = tcuRd32(s, kSmmuTcuPdState);
            if ((s->tcuPdState & kSmmuTcuQacceptnPd) == 0u) break;
            IODelay(50);
        }
        s->tcuLinked = false;
        return 0;
    }
}

static bool ensureMappedLocked(JinghuNpuState *s)
{
    if (s->mapped) return true;
    bool ok = s->wVote.map(XRING_NPU_VOTE_MNG_BASE, XRING_NPU_VOTE_MNG_SIZE) &&
              s->wHwlock.map(XRING_LPIS_HWSPINLOCK_BASE, XRING_LPIS_HWSPINLOCK_SIZE) &&
              s->wActrl.map(XRING_LPIS_ACTRL_BASE, XRING_LPIS_ACTRL_SIZE) &&
              s->wSmmuTcu.map(XRING_NPU_SMMU_TCU_BASE, 0x1000u) &&
              s->wSmmu.map(XRING_NPU_SMMU_BASE, XRING_NPU_SMMU_MAP_SIZE) &&
              s->wMbox.map(XRING_HPC_MBOX_BASE, XRING_HPC_MBOX_SIZE);
    s->mapped = ok;
    return ok;
}

static void npuBringupWorker(void *, wait_result_t)
{
    IOSleep(300);
    IOLockLock(gNpu.lock);
    if (ensureMappedLocked(&gNpu)) {
        O1NPU_HW_OPS ops = makeNpuOps(&gNpu);
        o1npu_vring_init(&gNpu.vring);
        runVringSelftestLocked(&gNpu, 1u);
        (void)o1npu_boot_telemetry_readonly(&ops, &gNpu.telem);
        gNpu.stage = 3u;
        printf("[JINGHU_NPU] VIP9000 NanoQI MP6 (6-core 44 TOPS) RO telemetry: smc_prof=(rc=%llu f0=%llukHz v=%llu act=0x%llx) xctrl=(rc=%llu x1=0x%llx) vm_opp=(%u/%u/%u MHz) m3_ack=(%u,%u,%u) usage=%u vring_crc=0x%08x\n",
               static_cast<unsigned long long>(gNpu.telem.smc.prof_rc),
               static_cast<unsigned long long>(gNpu.telem.smc.prof_freq0_khz),
               static_cast<unsigned long long>(gNpu.telem.smc.prof_volt_raw),
               static_cast<unsigned long long>(gNpu.telem.smc.prof_active_flag),
               static_cast<unsigned long long>(gNpu.telem.smc.xctrl_rc),
               static_cast<unsigned long long>(gNpu.telem.smc.xctrl_x1),
               gNpu.telem.vm_m2_min_mhz, gNpu.telem.vm_m2_max_mhz, gNpu.telem.vm_m2_dmd_mhz,
               gNpu.telem.vm_m3_ack_subsys & 1u, gNpu.telem.vm_m3_ack_vdsp & 1u, gNpu.telem.vm_m3_ack_ocm & 1u,
               gNpu.telem.lpis_usage_status, gNpu.vringLastCrc);
    } else {
        printf("[JINGHU_NPU] ERR: ml_io_map failed\n");
    }
    IOLockUnlock(gNpu.lock);
    thread_terminate(current_thread());
}

} // namespace

extern "C" void jinghu_npu_probe(void)
{
    if (gNpu.initialized) return;
    gNpu.initialized = true;
    gNpu.lock = IOLockAlloc();
    if (!gNpu.lock) return;
    thread_t th = nullptr;
    if (kernel_thread_start(npuBringupWorker, nullptr, &th) == KERN_SUCCESS && th != nullptr) {
        thread_deallocate(th);
    }
}

extern "C" int jinghu_npu_control(int set, int value)
{
    if (!gNpu.lock) return -19;
    if (!set) {
        return gNpu.lastCtrlCmd;
    }
    IOLockLock(gNpu.lock);
    if (!ensureMappedLocked(&gNpu)) {
        gNpu.lastCtrlRc = -12;
        IOLockUnlock(gNpu.lock);
        return -12;
    }
    O1NPU_HW_OPS ops = makeNpuOps(&gNpu);
    gNpu.lastCtrlCmd = value;
    int rc = 0;

    if (value == 0) {
        /* Clean power OFF: unlink SMMU TCU first -> OCM -> VDSP -> SUBSYS -> NPU_USAGE_IDLE */
        if (gNpu.tcuLinked) {
            (void)npuSmmuTcuCtrlPower(&gNpu, false);
        }
        O1NPU_M3_HANDSHAKE hs{};
        if (gNpu.powerMask & O1NPU_PWR_DOMAIN_OCM) {
            (void)o1npu_m3_vote_guarded(&ops, XRING_NPU_M3_ARB_OCM, XRING_NPU_M3_DEFAULT_CH, 0, &hs, nullptr);
            gNpu.powerMask &= ~O1NPU_PWR_DOMAIN_OCM;
        }
        if (gNpu.powerMask & O1NPU_PWR_DOMAIN_VDSP) {
            (void)o1npu_m3_vote_guarded(&ops, XRING_NPU_M3_ARB_VDSP, XRING_NPU_M3_DEFAULT_CH, 0, &hs, nullptr);
            gNpu.powerMask &= ~O1NPU_PWR_DOMAIN_VDSP;
        }
        if (gNpu.powerMask & O1NPU_PWR_DOMAIN_SUBSYS) {
            rc = o1npu_m3_vote_guarded(&ops, XRING_NPU_M3_ARB_SUBSYS, XRING_NPU_M3_DEFAULT_CH, 0, &hs, nullptr);
            gNpu.powerMask &= ~O1NPU_PWR_DOMAIN_SUBSYS;
        }
        npuSetUsageStatus(&ops, XRING_NPU_USAGE_IDLE);
        (void)o1npu_boot_telemetry_readonly(&ops, &gNpu.telem);
        if (gNpu.stage > 3u) gNpu.stage = 3u;
        printf("[JINGHU_NPU] ctrl=0 (power_off) rc=%d\n", rc);
    } else if (value == 1) {
        /* Safe npu_subsys power ON ONLY (NO SMMU/MBOX MMIO until ctrl=6 TCU link-up!):
         *   1. Arbitrate LPIS hwspinlock 83 & set NPU_USAGE_ACPU
         *   2. Vote VoteMng Mode 3 SUBSYS ON (arb=1, ch=0)
         *   3. EL3 FlowCtrl SMC 0xC3000C00(a1=5) per dijun_live.dts npu_subsys flow-ctrl=<5>
         *   4. Read EL3 SMC 0xC3002300 & 0xC3002501 to verify power/freq/volt/0x2EE */
        npuSetUsageStatus(&ops, XRING_NPU_USAGE_ACPU);
        memset(&gNpu.probe, 0, sizeof(gNpu.probe));
        rc = o1npu_m3_vote_guarded(&ops, XRING_NPU_M3_ARB_SUBSYS, XRING_NPU_M3_DEFAULT_CH, 1,
                                   &gNpu.probe.hs, &gNpu.probe.smc);
        gNpu.probe.gate_rc = rc;
        uint64_t fcout[5] = {};
        smc5OnCpu0(XRING_FID_BL31_PERF_FLOWCTRL_CFG, XRING_NPU_FLOWCTRL_SUBSYS_ID, 0ULL, 0ULL, 0ULL, fcout);
        gNpu.flowctrlRc = fcout[0];
        (void)o1npu_boot_telemetry_readonly(&ops, &gNpu.telem);
        const bool subActive = (gNpu.telem.smc.prof_rc == 0ULL &&
                                gNpu.telem.smc.prof_active_flag == XRING_NPU_PROFILE_ACTIVE_MAGIC &&
                                (gNpu.telem.smc.prof_freq0_khz > 0ULL || gNpu.telem.smc.prof_freq1_khz > 0ULL));
        if (rc == O1NPU_GATE_ALLOW || subActive) {
            gNpu.powerMask |= O1NPU_PWR_DOMAIN_SUBSYS;
            if (gNpu.stage < 5u) gNpu.stage = 5u;
            rc = 0;
        } else {
            npuSetUsageStatus(&ops, XRING_NPU_USAGE_IDLE);
        }
        printf("[JINGHU_NPU] ctrl=1 (subsys_on) gate_rc=%d fc_rc=%llu hs(%u/%u/%u) f0=%llukHz f1=%llukHz volt=%llu act=0x%llx pwr=0x%x\n",
               gNpu.probe.gate_rc, static_cast<unsigned long long>(gNpu.flowctrlRc),
               gNpu.probe.hs.ack_before, gNpu.probe.hs.saw_busy_low, gNpu.probe.hs.ack_after,
               static_cast<unsigned long long>(gNpu.telem.smc.prof_freq0_khz),
               static_cast<unsigned long long>(gNpu.telem.smc.prof_freq1_khz),
               static_cast<unsigned long long>(gNpu.telem.smc.prof_volt_raw),
               static_cast<unsigned long long>(gNpu.telem.smc.prof_active_flag), gNpu.powerMask);
    } else if (value == 2) {
        runVringSelftestLocked(&gNpu, 1u);
        (void)o1npu_boot_telemetry_readonly(&ops, &gNpu.telem);
        rc = gNpu.vringTestPass ? 0 : -5;
    } else if (value == 3) {
        /* Vote VDSP & OCM power domains ON + FlowCtrl SMC 0xC3000C00(6) */
        O1NPU_M3_HANDSHAKE hsV{}, hsO{};
        gNpu.vdspRc = o1npu_m3_vote_guarded(&ops, XRING_NPU_M3_ARB_VDSP, XRING_NPU_M3_DEFAULT_CH, 1, &hsV, nullptr);
        uint64_t fcout[5] = {};
        smc5OnCpu0(XRING_FID_BL31_PERF_FLOWCTRL_CFG, XRING_NPU_FLOWCTRL_VDSP_ID, 0ULL, 0ULL, 0ULL, fcout);
        gNpu.ocmRc  = o1npu_m3_vote_guarded(&ops, XRING_NPU_M3_ARB_OCM,  XRING_NPU_M3_DEFAULT_CH, 1, &hsO, nullptr);
        (void)o1npu_boot_telemetry_readonly(&ops, &gNpu.telem);
        const bool active = (gNpu.telem.smc.prof_rc == 0ULL &&
                             gNpu.telem.smc.prof_active_flag == XRING_NPU_PROFILE_ACTIVE_MAGIC);
        if (gNpu.vdspRc == O1NPU_GATE_ALLOW || active) gNpu.powerMask |= O1NPU_PWR_DOMAIN_VDSP;
        if (gNpu.ocmRc  == O1NPU_GATE_ALLOW || active) gNpu.powerMask |= O1NPU_PWR_DOMAIN_OCM;
        rc = active ? 0 : gNpu.vdspRc;
        printf("[JINGHU_NPU] ctrl=3 (vdsp+ocm) vdsp_rc=%d ocm_rc=%d f1=%llukHz volt=%llu act=0x%llx pwr=0x%x\n",
               gNpu.vdspRc, gNpu.ocmRc,
               static_cast<unsigned long long>(gNpu.telem.smc.prof_freq1_khz),
               static_cast<unsigned long long>(gNpu.telem.smc.prof_volt_raw),
               static_cast<unsigned long long>(gNpu.telem.smc.prof_active_flag), gNpu.powerMask);
    } else if (value == 4) {
        /* Probe MiTEE HPC_TA_UUID (8aaaf201-2480-0000-abe2-0002a5d5c518) via live SP 0x8003! */
        IOLockUnlock(gNpu.lock);
        uint32_t ret = 0xFFFFFFFFu, orig = 0u;
        int trc = (&jinghu_mitee_probe_ta_uuid != nullptr)
                      ? jinghu_mitee_probe_ta_uuid(kHpcTaUuid, "hpc_ta", &ret, &orig)
                      : -19;
        IOLockLock(gNpu.lock);
        gNpu.teeRc = trc;
        gNpu.teeRet = ret;
        gNpu.teeOrigin = orig;
        rc = trc;
        printf("[JINGHU_NPU] ctrl=4 (mitee_hpc_ta) rc=%d ret=0x%08x origin=%u\n", trc, ret, orig);
    } else if (value == 5) {
        /* 64-packet VirtIO RPMsg ("hpc,rpmsg") throughput & latency benchmark */
        runVringSelftestLocked(&gNpu, 64u);
        rc = gNpu.vringTestPass ? 0 : -5;
        printf("[JINGHU_NPU] ctrl=5 (vring_bench) cnt=%u us=%u crc=0x%08x\n",
               gNpu.vringBenchCnt, gNpu.vringBenchUs, gNpu.vringLastCrc);
    } else if (value == 6) {
        /* HARD-GATED SMMU TCU Q-channel link-up (0xE9615000) + ARM SMMUv3 IDR0/1/3/5 + HPC MBOX RIS */
        (void)o1npu_boot_telemetry_readonly(&ops, &gNpu.telem);
        const bool subActive = ((gNpu.powerMask & O1NPU_PWR_DOMAIN_SUBSYS) != 0u &&
                                gNpu.telem.smc.prof_rc == 0ULL &&
                                gNpu.telem.smc.prof_active_flag == XRING_NPU_PROFILE_ACTIVE_MAGIC &&
                                (gNpu.telem.smc.prof_freq0_khz > 0ULL || gNpu.telem.smc.prof_freq1_khz > 0ULL));
        if (!subActive) {
            gNpu.tcuLinkRc = O1NPU_GATE_ERR_NPU_CLK_VOLT_OFF;
            rc = O1NPU_GATE_ERR_NPU_CLK_VOLT_OFF;
        } else {
            gNpu.tcuLinkRc = npuSmmuTcuCtrlPower(&gNpu, true);
            if (gNpu.tcuLinkRc == 0 && gNpu.tcuLinked) {
                gNpu.probe.smmu_accessed = 1u;
                gNpu.probe.smmu_idr0 = ops.rd32(ops.ctx, XRING_NPU_SMMU_BASE, ARM_SMMU_REG_IDR0);
                gNpu.probe.smmu_idr1 = ops.rd32(ops.ctx, XRING_NPU_SMMU_BASE, ARM_SMMU_REG_IDR1);
                gNpu.probe.smmu_idr3 = ops.rd32(ops.ctx, XRING_NPU_SMMU_BASE, ARM_SMMU_REG_IDR3);
                gNpu.probe.smmu_idr5 = ops.rd32(ops.ctx, XRING_NPU_SMMU_BASE, ARM_SMMU_REG_IDR5);
                const bool mpIdrMatch = (gNpu.probe.smmu_idr0 == XRING_NPU_SMMU_EXP_IDR0 &&
                                         (gNpu.probe.smmu_idr1 == XRING_NPU_SMMU_EXP_IDR1 || gNpu.probe.smmu_idr1 == 0x0E739D18u) &&
                                         gNpu.probe.smmu_idr3 == XRING_NPU_SMMU_EXP_IDR3 &&
                                         (gNpu.probe.smmu_idr5 == XRING_NPU_SMMU_EXP_IDR5 || gNpu.probe.smmu_idr5 == 0x02000072u));
                gNpu.probe.smmu_idr_match = mpIdrMatch ? 1u : 0u;
                gNpu.probe.mbox_accessed = 1u;
                gNpu.probe.mbox_ris[0] = ops.rd32(ops.ctx, XRING_HPC_MBOX_BASE, HPC_IPCM_RIS(2u));
                gNpu.probe.mbox_ris[1] = ops.rd32(ops.ctx, XRING_HPC_MBOX_BASE, HPC_IPCM_RIS(3u));
                gNpu.probe.mbox_ris[2] = ops.rd32(ops.ctx, XRING_HPC_MBOX_BASE, HPC_IPCM_RIS(4u));
                gNpu.stage = gNpu.probe.smmu_idr_match ? 6u : 5u;
                rc = 0;
            } else {
                rc = gNpu.tcuLinkRc;
            }
        }
        printf("[JINGHU_NPU] ctrl=6 (tcu+smmu+mbox) tcu_rc=%d cg=0x%x pd=0x%x smmu(acc=%u match=%u idr=%08x/%08x/%08x/%08x) mbox(ris=%x/%x/%x)\n",
               gNpu.tcuLinkRc, gNpu.tcuCgState, gNpu.tcuPdState,
               gNpu.probe.smmu_accessed, gNpu.probe.smmu_idr_match,
               gNpu.probe.smmu_idr0, gNpu.probe.smmu_idr1, gNpu.probe.smmu_idr3, gNpu.probe.smmu_idr5,
               gNpu.probe.mbox_ris[0], gNpu.probe.mbox_ris[1], gNpu.probe.mbox_ris[2]);
    } else if (value == 7) {
        /* Read-only BL31 VDSP/XRP status query (FID_BL31_HPC_XRP_READREG = 0xC3000406) */
        uint64_t xout[5] = {};
        smc5OnCpu0(XRING_FID_BL31_HPC_XRP_READREG, 0ULL, 0ULL, 0ULL, 0ULL, xout);
        gNpu.xrpStatRc = xout[0];
        gNpu.xrpStatVal = xout[1];
        rc = (xout[0] == 0ULL) ? 0 : -5;
        printf("[JINGHU_NPU] ctrl=7 (xrp_readreg) rc=%llu val=0x%llx\n",
               static_cast<unsigned long long>(xout[0]), static_cast<unsigned long long>(xout[1]));
    } else if (o1npu_freq_is_valid_opp(static_cast<uint32_t>(value))) {
        const uint32_t mhz = static_cast<uint32_t>(value);
        const uint32_t vword = o1npu_m2_encode_vote(mhz);
        ops.wr32(ops.ctx, XRING_NPU_VOTE_MNG_BASE,
                 XRING_VM_M2_MIN_VOTE_REG(XRING_NPU_M2_ARB_FREQ, XRING_NPU_M2_MIN_CH), vword);
        ops.wr32(ops.ctx, XRING_NPU_VOTE_MNG_BASE,
                 XRING_VM_M2_MAX_VOTE_REG(XRING_NPU_M2_ARB_FREQ, XRING_NPU_M2_MAX_CH),
                 o1npu_m2_encode_vote(1200u));
        IODelay(200);
        gNpu.reqOppMhz = mhz;
        (void)o1npu_boot_telemetry_readonly(&ops, &gNpu.telem);
        printf("[JINGHU_NPU] ctrl=%u MHz -> vm_opp=(min=%u,max=%u,dmd=%u) smc_f0=%llukHz volt=%llu\n",
               mhz, gNpu.telem.vm_m2_min_mhz, gNpu.telem.vm_m2_max_mhz, gNpu.telem.vm_m2_dmd_mhz,
               static_cast<unsigned long long>(gNpu.telem.smc.prof_freq0_khz),
               static_cast<unsigned long long>(gNpu.telem.smc.prof_volt_raw));
    } else {
        rc = -22;
    }

    gNpu.lastCtrlRc = rc;
    IOLockUnlock(gNpu.lock);
    return rc;
}

extern "C" size_t jinghu_npu_format_status(char *out, size_t cap)
{
    if (!out || cap < 128u || !gNpu.lock) return 0u;
    IOLockLock(gNpu.lock);
    if (gNpu.mapped) {
        O1NPU_HW_OPS ops = makeNpuOps(&gNpu);
        (void)o1npu_boot_telemetry_readonly(&ops, &gNpu.telem);
    }
    const O1NPU_BOOT_TELEM t = gNpu.telem;
    const O1NPU_PROBE_RESULT p = gNpu.probe;
    const uint32_t stg = gNpu.stage;
    const uint32_t pmask = gNpu.powerMask;
    const uint32_t reqOpp = gNpu.reqOppMhz;
    const int32_t lcmd = gNpu.lastCtrlCmd;
    const int32_t lrc = gNpu.lastCtrlRc;
    const uint32_t vpass = gNpu.vringTestPass;
    const uint32_t vcrc = gNpu.vringLastCrc;
    const uint64_t vdone = gNpu.vringTasksDone;
    const uint32_t bcnt = gNpu.vringBenchCnt;
    const uint32_t bus  = gNpu.vringBenchUs;
    const int32_t trc = gNpu.teeRc;
    const uint32_t tret = gNpu.teeRet;
    const uint32_t torig = gNpu.teeOrigin;
    const int32_t vrc = gNpu.vdspRc;
    const int32_t orc = gNpu.ocmRc;
    const uint32_t tcuLnk = gNpu.tcuLinked ? 1u : 0u;
    const int32_t  tcuRc  = gNpu.tcuLinkRc;
    const uint32_t tcuCg  = gNpu.tcuCgState;
    const uint32_t tcuPd  = gNpu.tcuPdState;
    const uint64_t fcRc   = gNpu.flowctrlRc;
    const uint64_t xrpRc  = gNpu.xrpStatRc;
    const uint64_t xrpVal = gNpu.xrpStatVal;
    IOLockUnlock(gNpu.lock);

    int n = snprintf(out, cap,
        "npu   : VIP9000 NanoQI MP6 (6-core, 44 TOPS INT8, 10MB VIP-SRAM, 252KB OCM) stg=%u pwr=0x%x req_opp=%uMHz cmd=%d(rc=%d)\n"
        "  smc : prof(rc=%llu f0=%llukHz f1=%llukHz volt=%llu act=0x%llx) xctrl(rc=%llu x1=0x%llx) fc=%llu xrp=(%llu,0x%llx)\n"
        "  vm  : opp_mhz=(min=%u,max=%u,dmd=%u) m3_ack=(sub=%u,vdsp=%u,ocm=%u) vdsp_rc=%d ocm_rc=%d usage=%u hwlock83=0x%02x\n"
        "  hw  : gate_rc=%d hs(%u/%u/%u) tcu(lnk=%u rc=%d cg=0x%x pd=0x%x) smmu(acc=%u match=%u idr=%08x/%08x/%08x/%08x) mbox(acc=%u ris=%x/%x/%x)\n"
        "  ipc : vring(ok=%u done=%llu bench=%upkt/%uus crc=0x%08x) tee_hpc(rc=%d ret=0x%08x orig=%u)",
        stg, pmask, reqOpp, lcmd, lrc,
        static_cast<unsigned long long>(t.smc.prof_rc),
        static_cast<unsigned long long>(t.smc.prof_freq0_khz),
        static_cast<unsigned long long>(t.smc.prof_freq1_khz),
        static_cast<unsigned long long>(t.smc.prof_volt_raw),
        static_cast<unsigned long long>(t.smc.prof_active_flag),
        static_cast<unsigned long long>(t.smc.xctrl_rc),
        static_cast<unsigned long long>(t.smc.xctrl_x1),
        static_cast<unsigned long long>(fcRc),
        static_cast<unsigned long long>(xrpRc),
        static_cast<unsigned long long>(xrpVal),
        t.vm_m2_min_mhz, t.vm_m2_max_mhz, t.vm_m2_dmd_mhz,
        t.vm_m3_ack_subsys & 1u, t.vm_m3_ack_vdsp & 1u, t.vm_m3_ack_ocm & 1u,
        vrc, orc, t.lpis_usage_status, t.lpis_hwlock83_mid,
        p.gate_rc, p.hs.ack_before, p.hs.saw_busy_low, p.hs.ack_after,
        tcuLnk, tcuRc, tcuCg, tcuPd,
        p.smmu_accessed, p.smmu_idr_match,
        p.smmu_idr0, p.smmu_idr1, p.smmu_idr3, p.smmu_idr5,
        p.mbox_accessed, p.mbox_ris[0], p.mbox_ris[1], p.mbox_ris[2],
        vpass, static_cast<unsigned long long>(vdone), bcnt, bus, vcrc,
        trc, tret, torig);
    return (n > 0) ? ((static_cast<size_t>(n) < cap) ? static_cast<size_t>(n) : (cap - 1u)) : 0u;
}
