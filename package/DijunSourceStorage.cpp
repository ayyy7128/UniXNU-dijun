// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * JinghuSourceStorage.cpp — Xiaomi Pad 7 Ultra (jinghu / O80 / XRING O1)
 * macOS 27.3 (26C5035r) native storage & board watchdog coordinator.
 *
 * Responsibilities:
 *   1. Starts XRING O1 DW_APB_WDT0 (0xEC00C000) hardware watchdog feeder thread
 *      when xring-wdt-kick=1 (writes 0x76 to CRR +0x0C every 30 s so the 256 s
 *      SoC hardware watchdog never resets the tablet while macOS runs).
 *   2. Registers late-bound IOStorageFamily classes (UniXNUBlockStorageDevice,
 *      XringUfsRootWindow, NativeRamBlock) with exact macOS 27.3 TARGET_OS_OSX=1
 *      ABI after com.apple.iokit.IOStorageFamily loads.
 *   3. Loads com.apple.filesystems.apfs and invokes xring_ufs_root_start() to
 *      bring up VerifiedRoot RSA-3072 RO windows (OS, SystemOS, App) from sdc83.
 *   4. Starts NativeRamBlock (Data seed from /chosen/memory-map, backed by
 *      ViolinRamOverlayStore in-DRAM overlay by default, or 6-layer hardware-fenced
 *      UFS SHNGDATA on sdc83 when xring-ufs-data=2).
 *   5. Exports native_source_storage_parent() and native_exit_trace().
 */

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/storage/IOBlockStorageDevice.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/OSKextLib.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <string.h>

#include "XringUfsRoot.h"
#include "XringMaliCsf.h"
#include "ViolinDpuTbuCoreV2.h"

extern kmod_info_t g_kernel_kmod_info;

extern "C" {
void kprintf(const char *fmt, ...);
int printf(const char *fmt, ...);
vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
void halt_all_cpus(boolean_t reboot);
IOReturn armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *),
                           void *context, uint32_t *readback, uint64_t *router);
IOReturn armcpu_spi_mask(uint32_t intid, bool masked);
kern_return_t kernel_thread_start_priority(thread_continue_t continuation,
                                           void *parameter,
                                           integer_t priority,
                                           thread_t *new_thread);
uint64_t xring_mali_scanout_last_seq(void) __attribute__((weak_import));
uint32_t jinghu_backlight_is_display_blank(void) __attribute__((weak_import));

volatile uint64_t jinghu_dpu_tbu_flips = 0ULL;
volatile uint64_t jinghu_dpu_tbu_hits = 0ULL;
volatile uint64_t jinghu_dpu_tbu_misses = 0ULL;
volatile uint32_t jinghu_dpu_tbu_faults = 0u;
volatile uint32_t jinghu_dpu_tbu_fault_dbg = 0u;
volatile uint32_t jinghu_dpu_tbu_fault_st = 0u;
volatile uint64_t jinghu_dpu_irq_count = 0ULL;
volatile uint32_t jinghu_dpu_irq_attached = 0u;

extern volatile uint32_t armcpu_smp_requested;
extern volatile uint32_t armcpu_smp_running;
extern volatile uint64_t armcpu_timer_interrupts;
extern volatile uint64_t armcpu_ipi_interrupts;
extern volatile uint32_t armcpu_smp_step[16];
extern volatile int sheng_software_aes_state;
extern volatile int sheng_ethernet_state;
extern volatile uint64_t violin_ram_overlay_resident_pages;
extern volatile uint32_t xring_mali_stage;
extern volatile uint32_t xring_mali_ready;
extern volatile uint32_t xring_mali_hw_live;
extern volatile uint32_t xring_mali_gpu_id;
extern volatile uint32_t xring_mali_selftest_ok;
extern volatile uint32_t xring_mali_accel_published;
extern volatile uint32_t xring_mali_submits;
extern volatile uint32_t xring_mali_clients;
extern volatile uint32_t xring_mali_live_bo_count;
extern volatile uint64_t xring_mali_live_bo_bytes;
extern volatile uint64_t xring_mali_tiler_bytes;
extern volatile uint32_t xring_mali_bo_free_busy;

extern volatile uint32_t native_legacy_swap_accepted_count;
extern volatile uint32_t native_legacy_swap_rejected_count;
extern volatile uint32_t native_legacy_rej_reason;
extern volatile uint32_t native_legacy_frame_count;
extern volatile uint64_t native_legacy_rej_surfaces[4];
extern volatile uint32_t native_legacy_rej_state[3];
extern volatile uint32_t native_legacy_rej_options[3];
extern volatile uint32_t native_legacy_rej_size[2];
extern volatile uint32_t native_legacy_rej_rects[2][4];
extern volatile uint64_t native_legacy_rej_surface[7];
extern volatile uint32_t jinghu_touch_stage;
extern volatile uint32_t jinghu_touch_frames;
extern volatile uint32_t jinghu_touch_contacts;
extern volatile int jinghu_touch_error;
extern volatile uint32_t native_touch_hid_reports;
extern volatile uint32_t jinghu_usb_stage;
extern volatile uint32_t jinghu_usb_irqs;
extern volatile uint32_t jinghu_usb_ports;
extern volatile uint32_t jinghu_usb_devs;
extern volatile uint32_t jinghu_usb_portsc1;
extern volatile uint32_t jinghu_usb_portsc2;
extern volatile uint32_t jinghu_usb_vbus_ext;
extern volatile uint32_t jinghu_usb_db_calls;
extern volatile uint32_t jinghu_usb_trb_rewrites;
extern volatile uint32_t jinghu_oled_hz;
extern volatile uint32_t jinghu_bl_stage;
extern volatile uint32_t jinghu_bl_dbv;
extern volatile uint32_t jinghu_bl_reqs;
extern volatile uint32_t jinghu_bl_errs;
extern volatile uint32_t jinghu_dvfs_mode;
extern volatile uint32_t jinghu_dvfs_ddr_mbps;
extern volatile uint32_t jinghu_dvfs_cpu_mhz[5];
extern volatile uint32_t jinghu_dvfs_gpu_post_voted;
extern volatile uint64_t jinghu_fastfb_frames;
extern volatile uint64_t jinghu_fastfb_last_us;
extern volatile uint32_t jinghu_fastfb_workers;
extern volatile uint32_t xring_pcie1_stats[4];
extern volatile uint32_t xring_wifi_diag[6];
extern volatile uint32_t xring_wifinet_diag[6];
extern volatile uint32_t xring_batt_ready;
extern volatile uint32_t xring_batt_fg_mask;
extern volatile uint32_t xring_batt_soc;
extern volatile uint32_t xring_batt_mv;
extern volatile int32_t  xring_batt_ma;
extern volatile uint32_t xring_batt_charging;
extern volatile uint32_t xring_batt_ext;
extern volatile int32_t  xring_batt_temp_c10;
extern volatile uint32_t jinghu_btn_stage;
extern volatile uint32_t jinghu_btn_raw;
extern volatile uint32_t jinghu_btn_events;
extern volatile uint64_t jinghu_rtc_epoch;
extern volatile uint32_t jinghu_rtc_reads;
extern volatile uint32_t jinghu_rtc_writes;
extern void xring_mali_scanout_read_begin(IOMemoryDescriptor *memory) __attribute__((weak_import));
extern bool xring_mali_scanout_read_wait(void) __attribute__((weak_import));
extern void xring_mali_scanout_read_end(void) __attribute__((weak_import));
extern bool xring_mali_scanout_is_gpu_surface(IOMemoryDescriptor *memory) __attribute__((weak_import));
extern volatile uint32_t jinghu_audio_stage;
extern volatile uint32_t jinghu_audio_pa_mask;
extern volatile uint32_t jinghu_audio_dsp_mask;
extern volatile uint32_t jinghu_audio_adsp_ok;
extern volatile uint32_t jinghu_audio_mldo7_ok;
extern volatile uint32_t jinghu_audio_starts;
extern volatile uint32_t jinghu_audio_periods;
extern volatile int32_t  jinghu_audio_err;
extern volatile uint32_t jinghu_hall_stage;
extern volatile uint32_t jinghu_hall_lid_raw;
extern volatile uint32_t jinghu_hall_table_raw;
extern volatile uint32_t jinghu_hall_lid_closed;
extern volatile uint32_t jinghu_hall_events;
extern volatile uint32_t jinghu_stylus_stage;
extern volatile uint32_t jinghu_stylus_frames;
extern volatile uint32_t jinghu_stylus_in_range;
extern volatile uint32_t native_stylus_hid_reports;
extern volatile uint32_t jinghu_dock_mask;
extern volatile uint32_t jinghu_dock_present;
extern volatile uint32_t jinghu_sc9625_ok;
extern volatile uint32_t jinghu_sc9625_id;
extern volatile uint32_t jinghu_cam_wldo_ok;
extern volatile uint32_t jinghu_cam_wldo_id;
extern volatile uint32_t jinghu_cam_wldo_en;
extern volatile uint32_t jinghu_cam_pmic_m6;
extern volatile uint32_t jinghu_cam_pmic_h2;
extern volatile uint32_t jinghu_fp_irq_raw;
extern volatile uint32_t jinghu_fp_spi1_tee;
extern volatile uint32_t jinghu_fp_stage;
extern volatile uint32_t jinghu_fp_mitee_sp;
extern volatile uint32_t jinghu_fp_sess_ok;
extern volatile uint32_t jinghu_fp_powered;
extern size_t xring_bt_format_diag(char *out, size_t cap) __attribute__((weak_import));
extern void jinghu_dvfs_activity_kick(void) __attribute__((weak_import));
extern size_t jinghu_dp_format_brief(char *out, size_t cap) __attribute__((weak_import));

/* Built-in macOS 27.3 board boot-args (overridden by unixnu.toml when present).
 * Mirrors UniXNU-sheng/package/BootWatchdogPolicy.c:
 *  - no-lc=1: bypasses AMFI Launch Constraint checks on system/extension XPC helpers
 *  - exec-env=iconservicesagent:CI_ENABLE_MPS=0 & ci-mps=0: prevents Core Image MPS timeouts on Mali
 *  - vm_compression_limit=163840 & disable-jobs=com.apple.ReportMemoryException: matches sheng macOS 27.3
 *  - vmm-hide=...: hides kern.hv_vmm_present from ControlCenter, wifip2pd, sharingd,
 *    rapportd, corebrightnessd, FairPlay/APS/Weather so macOS enables Wi-Fi/AirPlay/Metal Tier-2.
 */
extern "C" char PE_builtin_boot_args[] =
    "no-lc=1 ci-mps=0 vm_compression_limit=163840 "
    "exec-env=iconservicesagent:CI_ENABLE_MPS=0 "
    "disable-jobs=com.apple.ReportMemoryException,com.apple.routined "
    "vmm-hide=adid,fairplayd,fairplaydeviceidentityd,akd,accountsd,amsaccountsd,"
    "amsengagementd,storeaccountd,appstoreagent,appstored,storeuid,"
    "cloudd,cdpd,AppleIDSettings,apsd,identityservicesd,imagent,"
    "corebrightnessd,sharingd,rapportd,ControlCenter";
extern void jinghu_dvfs_poll_mali(void);
extern bool xring_mali_scanout_init(void);

void jinghu_ioblockstoragedevice_init(void) __asm__("__GLOBAL__sub_I_IOBlockStorageDevice.cpp");
void jinghu_ufs_root_init(void) __asm__("__GLOBAL__sub_I_JinghuUfsRoot.cpp");
void jinghu_ram_block_init(void) __asm__("__GLOBAL__sub_I_NativeRamBlock.cpp");

volatile uint32_t jinghu_wdt_kicks = 0;
volatile uint32_t jinghu_dpu_frames = 0;
volatile uint32_t jinghu_dpu_fails = 0;
}

namespace {

constexpr uint64_t kXringDwApbWdt0Phys = 0xEC00C000ULL;
constexpr uint32_t kDwApbWdtCrrOffset  = 0x0Cu;
constexpr uint32_t kDwApbWdtRestartKey = 0x76u;

constexpr uint64_t kXringDpuBasePhys      = 0xE7000000ULL;
constexpr uint64_t kXringDpuMapSize       = 0x00100000ULL;
constexpr uint32_t kDpuScene0CtlOff       = 0x00300u;
constexpr uint32_t kDpuScene0StartOff     = 0x00310u;
constexpr uint32_t kDpuScene0Dbg0Off      = 0x00334u;
constexpr uint32_t kDpuIntrOff            = 0x00700u;
constexpr uint32_t kDpuSceneIdleVal       = 0x1FFFFFC1u;
constexpr uint32_t kDpuFrameEof           = (1u << 1);
constexpr uint32_t kDpuFrameCfg           = (1u << 5);
constexpr uint32_t kDpuFrameUnderflow     = (1u << 8);
constexpr uint32_t kDpuFrameMask          = kDpuFrameEof | kDpuFrameCfg | kDpuFrameUnderflow;

static const OSMetaClass *gStorageParent = nullptr;
static bool gStorageAttempted = false;
static bool gWdtThreadStarted = false;
static bool gDpuThreadStarted = false;
static bool gHbThreadStarted = false;
static IOLock *gDpuLock = nullptr;
static IOSimpleLock *gDpuIrqLock = nullptr;
static vm_offset_t gDpuBaseVa = 0u;
static uint64_t gBootFbPa = 0x2B819000ULL; /* dijun default GOP FB PA (dijun.dsc) */
constexpr uint32_t kDijunDpuPanelWidth   = 1440u;
constexpr uint32_t kDijunDpuPanelHeight  = 3200u;
constexpr uint64_t kDijunDpuPanelStride  = 5760ULL;     /* 1440 * 4 B minimum stride */
constexpr uint64_t kDijunDpuMaxStride    = 8192ULL;     /* accommodates 256B/512B/1024B IOSurface pitch padding */
constexpr uint64_t kDijunDpuPanelBytes   = 18432000ULL; /* 1440 * 3200 * 4 = 4500 pages */
constexpr uint32_t kDijunDpuRegRch9Stride = 0x1304Cu;   /* RCH9 stride register [15:0] (verified in o1disp.c) */
static uint32_t gBootRch9Stride = 5760u;
static uint32_t gDpuPendingStride = 5760u;
static uint32_t gDpuReqStride = 5760u;
static uint64_t gDpuReqBytes = kDijunDpuPanelBytes;
static bool gDpuCopying = false;
static bool gDpuInFlight = false;
static bool gDpuHwIsTbu = false;
static uint32_t gDpuReqSeq = 0u;
static uint32_t gDpuDoneSeq = 0u;

/* Hardware DPU ONL0 IRQ (GIC SPI 236 -> INTID 268) state */
static volatile bool gDpuIrqActive = false;
static volatile uint32_t gDpuIrqStatus = 0u;
static volatile uint32_t gDpuIrqFrameHits = 0u;
static uint32_t gDpuIrqEvent = 0u;

/* 4-slot RCH9 TBU Zero-Copy scanout state (ViolinDpuTbuCoreV2) */
static bool gTbuEnabled = true;
static bool gTbuReady = false;
static volatile bool gTbuFaultTripped = false;
static IOMemoryDescriptor *gTbuTableDesc = nullptr;
static IOMemoryMap *gTbuTableMap = nullptr;
static uint64_t gTbuTablePa[VIOLIN_DPU_TBU_SLOTS] = {};
static uint32_t *gTbuTableVa[VIOLIN_DPU_TBU_SLOTS] = {};
static uint64_t *gTbuPageScratch = nullptr;
static ViolinDpuTbuCache gTbuCache = {};
static IOMemoryDescriptor *gTbuSlotMem[VIOLIN_DPU_TBU_SLOTS] = {};
static bool gTbuSlotPrepared[VIOLIN_DPU_TBU_SLOTS] = {};
static bool gDpuReqIsTbu = false;
static int gDpuReqSlot = -1;
static uint32_t gDpuReqIova = 0u;
static uint64_t gDpuReqTlbPa = 0ULL;
static IOMemoryDescriptor *gDpuPendingTbuMem = nullptr;
static uint64_t gDpuPendingTbuPa0 = 0ULL;

static inline uint32_t dpuRead32(vm_offset_t base, uint32_t off)
{
    uint32_t v = *reinterpret_cast<volatile uint32_t *>(base + off);
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}

static inline void dpuWrite32(vm_offset_t base, uint32_t off, uint32_t val)
{
    *reinterpret_cast<volatile uint32_t *>(base + off) = val;
    __asm__ volatile("dsb st" ::: "memory");
}

static void dpuOnl0Isr(void *)
{
    if (!gDpuIrqLock || !gDpuBaseVa) return;
    IOInterruptState istate = IOSimpleLockLockDisableInterrupt(gDpuIrqLock);
    if (!__atomic_load_n(&gDpuIrqActive, __ATOMIC_RELAXED)) {
        IOSimpleLockUnlockEnableInterrupt(gDpuIrqLock, istate);
        return;
    }
    const uint32_t st = dpuRead32(gDpuBaseVa, kDpuIntrOff + 0x24u);
    const uint32_t clr = st & (kDpuFrameMask | VIOLIN_DPU_ONL0_VSYNC_BIT);
    if (clr != 0u) {
        dpuWrite32(gDpuBaseVa, kDpuIntrOff + 0x24u, clr);
    }
    gDpuIrqStatus |= (st & kDpuFrameMask);
    gDpuIrqFrameHits++;
    __atomic_add_fetch(&jinghu_dpu_irq_count, 1ULL, __ATOMIC_RELAXED);
    const bool done = ((gDpuIrqStatus & (kDpuFrameCfg | kDpuFrameEof)) == (kDpuFrameCfg | kDpuFrameEof)) ||
                      ((gDpuIrqStatus & kDpuFrameUnderflow) != 0u) ||
                      (gDpuIrqFrameHits >= 16u);
    if (done) {
        dpuWrite32(gDpuBaseVa, kDpuIntrOff, 0u);
    }
    IOSimpleLockUnlockEnableInterrupt(gDpuIrqLock, istate);
    if (done) {
        __asm__ volatile("sev" ::: "memory");
        thread_wakeup(static_cast<event_t>(&gDpuIrqEvent));
    }
}

static void dpuTbuReleaseSlotLocked(int slot)
{
    if (slot < 0 || slot >= static_cast<int>(VIOLIN_DPU_TBU_SLOTS)) return;
    if (gTbuSlotPrepared[slot] && gTbuSlotMem[slot]) {
        (void)gTbuSlotMem[slot]->complete(kIODirectionInOut);
        gTbuSlotPrepared[slot] = false;
    }
    OSSafeReleaseNULL(gTbuSlotMem[slot]);
}

static void dpuTbuReleaseAllSlotsLocked()
{
    for (int i = 0; i < static_cast<int>(VIOLIN_DPU_TBU_SLOTS); ++i) {
        dpuTbuReleaseSlotLocked(i);
    }
    violin_dpu_tbu_cache_init(&gTbuCache);
}

static void dpuTbuInit(vm_offset_t dpu)
{
    uint32_t zcArg = 1u;
    (void)PE_parse_boot_argn("jinghu-dpu-zc", &zcArg, sizeof(zcArg));
    gTbuEnabled = (zcArg != 0u);
    violin_dpu_tbu_cache_init(&gTbuCache);
    if (!gTbuEnabled) {
        printf("[JINGHU_DPU_TBU] disabled by jinghu-dpu-zc=0\n");
        return;
    }
    if (!violin_dpu_tbu_plan_slack_tables(gBootFbPa, kDijunDpuPanelBytes, gTbuTablePa)) {
        printf("[JINGHU_DPU_TBU] SKIP: dpu_logo slack planning failed boot_fb=0x%llx\n",
               static_cast<unsigned long long>(gBootFbPa));
        return;
    }
    const size_t totalBytes = static_cast<size_t>(VIOLIN_DPU_TBU_SLOTS) * VIOLIN_DPU_TBU_TABLE_BYTES;
    gTbuTableDesc = IOMemoryDescriptor::withPhysicalAddress(
        static_cast<IOPhysicalAddress>(gTbuTablePa[0]),
        static_cast<IOByteCount>(totalBytes), kIODirectionInOut);
    if (!gTbuTableDesc) return;
    gTbuTableMap = gTbuTableDesc->map(kIOMapAnywhere | kIOMapWriteCombineCache);
    if (!gTbuTableMap || !gTbuTableMap->getVirtualAddress() || gTbuTableMap->getLength() < totalBytes) {
        OSSafeReleaseNULL(gTbuTableMap);
        OSSafeReleaseNULL(gTbuTableDesc);
        printf("[JINGHU_DPU_TBU] WARN: dpu_logo WC table map failed -> FastFB only\n");
        return;
    }
    gTbuPageScratch = IONewData(uint64_t, VIOLIN_DPU_TBU_MAX_FB_PAGES);
    if (!gTbuPageScratch) {
        OSSafeReleaseNULL(gTbuTableMap);
        OSSafeReleaseNULL(gTbuTableDesc);
        return;
    }
    auto *baseVa = reinterpret_cast<uint8_t *>(gTbuTableMap->getVirtualAddress());
    /* kIOMapWriteCombineCache maps as ARM64 Device-GRE: NEVER use bzero/memset (DC ZVA traps ESR 0x96000061)! */
    volatile uint64_t *zeroPtr = reinterpret_cast<volatile uint64_t *>(baseVa);
    const size_t zeroWords = totalBytes / sizeof(uint64_t);
    for (size_t i = 0u; i < zeroWords; ++i) {
        zeroPtr[i] = 0ULL;
    }
    __asm__ volatile("dsb oshst" ::: "memory");
    (void)zeroPtr[0];
    for (uint32_t i = 0u; i < VIOLIN_DPU_TBU_SLOTS; ++i) {
        gTbuTableVa[i] = reinterpret_cast<uint32_t *>(baseVa + static_cast<size_t>(i) * VIOLIN_DPU_TBU_TABLE_BYTES);
    }
    dpuWrite32(dpu, VIOLIN_DPU_REG_RCH9_DBG_IRQ_STATUS, 0xFFFFFFFFu);
    dpuWrite32(dpu, VIOLIN_DPU_REG_RCH9_TBU_UPDATE_EN, VIOLIN_DPU_TBU_VSYNC_UPDATE_EN_BIT);
    __atomic_store_n(&gTbuReady, true, __ATOMIC_RELEASE);
    printf("[JINGHU_DPU_TBU] READY 4-slot dpu_logo WC tables=0x%llx..0x%llx boot_fb=0x%llx qos=0x%x\n",
           static_cast<unsigned long long>(gTbuTablePa[0]),
           static_cast<unsigned long long>(gTbuTablePa[VIOLIN_DPU_TBU_SLOTS - 1u] + VIOLIN_DPU_TBU_TABLE_BYTES),
           static_cast<unsigned long long>(gBootFbPa), VIOLIN_DPU_TBU_QOS);
}

static void xringDpuRefreshThread(void *, wait_result_t)
{
    vm_offset_t dpu = ml_io_map(static_cast<vm_offset_t>(kXringDpuBasePhys),
                                static_cast<vm_size_t>(kXringDpuMapSize));
    if (dpu == 0) {
        printf("[JINGHU_DPU] WARN: ml_io_map(0xE7000000) failed\n");
        return;
    }
    gDpuBaseVa = dpu;
    const uint64_t hwFb = static_cast<uint64_t>(dpuRead32(dpu, VIOLIN_DPU_REG_RCH9_BASE0_LOW)) |
                          (static_cast<uint64_t>(dpuRead32(dpu, VIOLIN_DPU_REG_RCH9_BASE0_HIGH)) << 32);
    if (hwFb >= 0x10000000ULL && hwFb < 0x100000000ULL) {
        gBootFbPa = hwFb;
    }
    gBootRch9Stride = dpuRead32(dpu, kDijunDpuRegRch9Stride);

    /* Attach hardware DPU ONL0 IRQ (GIC SPI 236 -> INTID 268) to eliminate IODelay(150) polling */
    gDpuIrqLock = IOSimpleLockAlloc();
    uint32_t dpuIrqArg = 1u;
    (void)PE_parse_boot_argn("jinghu-dpu-irq", &dpuIrqArg, sizeof(dpuIrqArg));
    if (gDpuIrqLock && dpuIrqArg != 0u) {
        dpuWrite32(dpu, kDpuIntrOff, 0u);
        dpuWrite32(dpu, kDpuIntrOff + 0x24u, 0xFFFFFFFFu);
        uint32_t rd = 0u;
        uint64_t rtr = 0ULL;
        IOReturn rc = armcpu_spi_attach(VIOLIN_DPU_GIC_INTID, false, dpuOnl0Isr, nullptr, &rd, &rtr);
        if (rc == kIOReturnSuccess) {
            __atomic_store_n(&gDpuIrqActive, true, __ATOMIC_RELEASE);
            (void)armcpu_spi_mask(VIOLIN_DPU_GIC_INTID, false);
            __atomic_store_n(&jinghu_dpu_irq_attached, 1u, __ATOMIC_RELEASE);
            printf("[JINGHU_DPU] ONL0 HW IRQ attached INTID=%u rd=0x%x\n", VIOLIN_DPU_GIC_INTID, rd);
        } else {
            printf("[JINGHU_DPU] ONL0 IRQ attach rc=0x%x -> sleep poll fallback\n", static_cast<unsigned>(rc));
        }
    }

    dpuTbuInit(dpu);
    printf("[JINGHU_DPU] XRING O1 CMD-mode OLED refresh thread online (PA=0xE7000000 VA=0x%llx, irq=%u, tbu=%u)\n",
           static_cast<unsigned long long>(dpu), jinghu_dpu_irq_attached, gTbuReady ? 1u : 0u);

    uint32_t consecFail = 0;
    for (;;) {
        if (consecFail >= 8u) {
            IOSleep(500);
            consecFail = 0;
        }
        uint32_t targetSeq = 0u;
        bool reqIsTbu = false;
        int reqSlot = -1;
        uint32_t reqIova = 0u;
        uint64_t reqTlbPa = 0ULL;
        IOMemoryDescriptor *pendingMem = nullptr;
        uint64_t pendingPa0 = 0ULL;
        uint32_t reqStride = static_cast<uint32_t>(kDijunDpuPanelStride);
        uint64_t reqBytes = kDijunDpuPanelBytes;
        const bool syncedMode = (native_legacy_swap_accepted_count != 0u);
        if (gDpuLock) {
            bool timedOut = false;
            IOLockLock(gDpuLock);
            if (syncedMode) {
                AbsoluteTime dl = {};
                clock_interval_to_deadline(2000u, kMillisecondScale, &dl);
                while (gDpuCopying || (gDpuReqSeq == gDpuDoneSeq)) {
                    int w = IOLockSleepDeadline(gDpuLock, &gDpuReqSeq, dl, THREAD_UNINT);
                    if (w == THREAD_TIMED_OUT && !gDpuCopying) {
                        timedOut = true;
                        break;
                    }
                }
            } else {
                while (gDpuCopying) {
                    IOLockSleep(gDpuLock, &gDpuReqSeq, THREAD_UNINT);
                }
            }
            if (timedOut && gDpuReqSeq == gDpuDoneSeq &&
                &jinghu_backlight_is_display_blank != nullptr &&
                jinghu_backlight_is_display_blank() != 0u) {
                IOLockUnlock(gDpuLock);
                continue; /* Screen is blanked/sleeping: skip redundant DPU hardware refresh */
            }
            targetSeq = gDpuReqSeq;
            reqIsTbu = gDpuReqIsTbu && !__atomic_load_n(&gTbuFaultTripped, __ATOMIC_ACQUIRE);
            pendingMem = gDpuPendingTbuMem;
            pendingPa0 = gDpuPendingTbuPa0;
            reqStride = gDpuPendingStride;
            reqBytes = static_cast<uint64_t>(reqStride) * static_cast<uint64_t>(kDijunDpuPanelHeight);
            gDpuPendingTbuMem = nullptr;
            gDpuPendingTbuPa0 = 0ULL;
            reqSlot = gDpuReqSlot;
            reqIova = gDpuReqIova;
            reqTlbPa = gDpuReqTlbPa;
            if (reqIsTbu) {
                gDpuReqStride = reqStride;
                gDpuReqBytes = reqBytes;
            }
            gDpuInFlight = true;
            IOLockUnlock(gDpuLock);
        }

        /* Async pipelined Mali GPU fence wait + 4-slot TBU lookup/fill off ws_main_thread! */
        bool scanoutHeld = false;
        if (reqIsTbu && pendingMem != nullptr) {
            bool maliReady = true;
            if (&xring_mali_scanout_read_begin != nullptr &&
                &xring_mali_scanout_read_wait != nullptr &&
                &xring_mali_scanout_read_end != nullptr) {
                xring_mali_scanout_read_begin(pendingMem);
                maliReady = xring_mali_scanout_read_wait();
                scanoutHeld = true;
            }
            const uint64_t maliSeq = (&xring_mali_scanout_last_seq != nullptr) ? xring_mali_scanout_last_seq() : 1ULL;
            if (!maliReady || maliSeq == 0ULL) {
                if (scanoutHeld) { xring_mali_scanout_read_end(); scanoutHeld = false; }
                pendingMem->release();
                pendingMem = nullptr;
                reqIsTbu = false;
                if (gDpuLock) {
                    IOLockLock(gDpuLock);
                    gDpuInFlight = false;
                    gDpuDoneSeq = targetSeq;
                    IOLockWakeup(gDpuLock, &gDpuInFlight, false);
                    IOLockUnlock(gDpuLock);
                }
                continue;
            }
            int slot = -1;
            bool hit = false;
            void *evicted = nullptr;
            bool slotOk = violin_dpu_tbu_cache_lookup_or_alloc(
                &gTbuCache, pendingMem, pendingPa0, pendingMem->getLength(), &slot, &hit, &evicted);
            if (slotOk) {
                if (hit) {
                    violin_dpu_tbu_cache_note_hit_seq(&gTbuCache, slot, maliSeq);
                    __atomic_store_n(&jinghu_dpu_tbu_hits, gTbuCache.hits, __ATOMIC_RELAXED);
                } else {
                    if (evicted != nullptr || gTbuSlotMem[slot] != nullptr) {
                        dpuTbuReleaseSlotLocked(slot);
                    }
                    if (pendingMem->prepare(kIODirectionInOut) != kIOReturnSuccess) {
                        slotOk = false;
                    } else {
                        uint32_t pageCount = 0u;
                        bool fillOk = true;
                        const IOByteCount scanBytes = static_cast<IOByteCount>(reqBytes);
                        for (IOByteCount off = 0u; off < scanBytes && fillOk;) {
                            IOByteCount segLen = 0u;
                            const addr64_t segPa = pendingMem->getPhysicalSegment(off, &segLen, kIOMemoryMapperNone);
                            if (!segPa || (segPa & 0xFFFu) != 0u || segLen == 0u) { fillOk = false; break; }
                            const IOByteCount remain = scanBytes - off;
                            const IOByteCount take = (segLen < remain) ? segLen : remain;
                            for (IOByteCount at = 0u; at < take; at += 4096u) {
                                if (pageCount >= VIOLIN_DPU_TBU_MAX_FB_PAGES) { fillOk = false; break; }
                                gTbuPageScratch[pageCount++] = segPa + at;
                            }
                            off += take;
                        }
                        uint32_t written = 0u;
                        if (fillOk) {
                            fillOk = violin_dpu_tbu_fill_pfn_table(
                                gTbuTableVa[slot], VIOLIN_DPU_TBU_TABLE_ENTRIES,
                                gTbuPageScratch, pageCount, &written);
                        }
                        if (!fillOk) {
                            (void)pendingMem->complete(kIODirectionInOut);
                            slotOk = false;
                        } else {
                            __asm__ volatile("dsb oshst" ::: "memory");
                            pendingMem->retain();
                            gTbuSlotMem[slot] = pendingMem;
                            gTbuSlotPrepared[slot] = true;
                            violin_dpu_tbu_cache_commit_fill(&gTbuCache, slot, pendingMem, pendingPa0, pendingMem->getLength(), maliSeq);
                            __atomic_store_n(&jinghu_dpu_tbu_misses, gTbuCache.misses, __ATOMIC_RELAXED);
                        }
                    }
                }
            }
            if (slotOk && slot >= 0) {
                violin_dpu_tbu_cache_set_pending(&gTbuCache, slot);
                reqSlot = slot;
                reqIova = gTbuCache.slots[slot].iova;
                reqTlbPa = gTbuTablePa[slot];
                gDpuReqSlot = slot;
                gDpuReqIova = reqIova;
                gDpuReqTlbPa = reqTlbPa;
            } else {
                /* Transient prepare/slot failure under memory pressure: keep currently-latched
                 * valid OLED TBU frame instead of flashing black gBootFbPa! */
                if (scanoutHeld) { xring_mali_scanout_read_end(); scanoutHeld = false; }
                pendingMem->release();
                pendingMem = nullptr;
                if (gDpuLock) {
                    IOLockLock(gDpuLock);
                    gDpuInFlight = false;
                    gDpuDoneSeq = targetSeq;
                    IOLockWakeup(gDpuLock, &gDpuInFlight, false);
                    IOLockUnlock(gDpuLock);
                }
                continue;
            }
        }

        if (reqIsTbu && reqSlot >= 0) {
            dpuWrite32(dpu, VIOLIN_DPU_REG_RCH9_DBG_IRQ_STATUS, 0xFFFFFFFFu);
            dpuWrite32(dpu, VIOLIN_DPU_REG_RCH9_TBU_UPDATE_EN, VIOLIN_DPU_TBU_VSYNC_UPDATE_EN_BIT);
            dpuWrite32(dpu, VIOLIN_DPU_REG_RCH9_TBU_BASE0_LOW, static_cast<uint32_t>(reqTlbPa & 0xFFFFFFFFULL));
            dpuWrite32(dpu, VIOLIN_DPU_REG_RCH9_TBU_BASE0_HIGH, static_cast<uint32_t>((reqTlbPa >> 32) & 0xFFFULL));
            dpuWrite32(dpu, VIOLIN_DPU_REG_RCH9_TBU_VA0, reqIova >> 12);
            dpuWrite32(dpu, VIOLIN_DPU_REG_RCH9_TBU_SIZE0, VIOLIN_DPU_TBU_SIZE0_MAX);
            dpuWrite32(dpu, VIOLIN_DPU_REG_RCH9_TBU_EN, violin_dpu_tbu_encode_en_linear());
            dpuWrite32(dpu, VIOLIN_DPU_REG_RCH9_BASE0_LOW, reqIova);
            dpuWrite32(dpu, VIOLIN_DPU_REG_RCH9_BASE0_HIGH, 0u);
            dpuWrite32(dpu, kDijunDpuRegRch9Stride, (gBootRch9Stride & ~0xFFFFu) | (gDpuReqStride & 0xFFFFu));
            gDpuHwIsTbu = true;
        } else if (gDpuHwIsTbu) {
            dpuWrite32(dpu, VIOLIN_DPU_REG_RCH9_TBU_EN, 0u);
            dpuWrite32(dpu, VIOLIN_DPU_REG_RCH9_BASE0_LOW, static_cast<uint32_t>(gBootFbPa & 0xFFFFFFFFULL));
            dpuWrite32(dpu, VIOLIN_DPU_REG_RCH9_BASE0_HIGH, static_cast<uint32_t>(gBootFbPa >> 32));
            dpuWrite32(dpu, kDijunDpuRegRch9Stride, gBootRch9Stride);
            gDpuHwIsTbu = false;
        }

        __asm__ volatile("dsb sy" ::: "memory");
        bool ok = false;
        uint32_t status = 0u;
        const bool irqOn = (gDpuIrqLock != nullptr) && __atomic_load_n(&gDpuIrqActive, __ATOMIC_ACQUIRE);
        if (irqOn) {
            IOInterruptState istate = IOSimpleLockLockDisableInterrupt(gDpuIrqLock);
            gDpuIrqStatus = 0u;
            gDpuIrqFrameHits = 0u;
            dpuWrite32(dpu, kDpuIntrOff + 0x24u, kDpuFrameMask);
            dpuWrite32(dpu, kDpuIntrOff, kDpuFrameMask);
            dpuWrite32(dpu, kDpuScene0CtlOff + 4u, dpuRead32(dpu, kDpuScene0CtlOff + 4u) | 1u);
            dpuWrite32(dpu, kDpuScene0CtlOff + 8u, dpuRead32(dpu, kDpuScene0CtlOff + 8u) | 1u);
            IOSimpleLockUnlockEnableInterrupt(gDpuIrqLock, istate);

            uint64_t dl1 = 0ULL;
            clock_interval_to_deadline(35u, kMillisecondScale, &dl1);
            for (int pass = 0; pass < 2; ++pass) {
                (void)assert_wait_deadline(static_cast<event_t>(&gDpuIrqEvent), THREAD_UNINT, dl1);
                IOInterruptState is2 = IOSimpleLockLockDisableInterrupt(gDpuIrqLock);
                status = gDpuIrqStatus;
                bool done = ((status & (kDpuFrameCfg | kDpuFrameEof)) == (kDpuFrameCfg | kDpuFrameEof)) ||
                            ((status & kDpuFrameUnderflow) != 0u);
                IOSimpleLockUnlockEnableInterrupt(gDpuIrqLock, is2);
                if (done) {
                    clear_wait(current_thread(), THREAD_AWAKENED);
                    break;
                }
                (void)thread_block(THREAD_CONTINUE_NULL);
                IOInterruptState is3 = IOSimpleLockLockDisableInterrupt(gDpuIrqLock);
                status = gDpuIrqStatus;
                IOSimpleLockUnlockEnableInterrupt(gDpuIrqLock, is3);
                if (((status & (kDpuFrameCfg | kDpuFrameEof)) == (kDpuFrameCfg | kDpuFrameEof)) ||
                    ((status & kDpuFrameUnderflow) != 0u)) {
                    break;
                }
                if (pass == 0 && status == 0u &&
                    dpuRead32(dpu, kDpuScene0Dbg0Off) == kDpuSceneIdleVal) {
                    dpuWrite32(dpu, kDpuScene0StartOff, 1u);
                    __asm__ volatile("dsb sy" ::: "memory");
                    clock_interval_to_deadline(25u, kMillisecondScale, &dl1);
                } else if (pass == 0 && (status & kDpuFrameCfg) != 0u && (status & kDpuFrameEof) == 0u) {
                    clock_interval_to_deadline(25u, kMillisecondScale, &dl1);
                } else {
                    break;
                }
            }
            IOInterruptState is4 = IOSimpleLockLockDisableInterrupt(gDpuIrqLock);
            dpuWrite32(dpu, kDpuIntrOff, 0u);
            dpuWrite32(dpu, kDpuIntrOff + 0x24u, kDpuFrameMask);
            status = gDpuIrqStatus;
            IOSimpleLockUnlockEnableInterrupt(gDpuIrqLock, is4);
            ok = ((status & kDpuFrameUnderflow) == 0u) &&
                 ((status & (kDpuFrameCfg | kDpuFrameEof)) == (kDpuFrameCfg | kDpuFrameEof));
        } else {
            uint32_t savedMask = dpuRead32(dpu, kDpuIntrOff);
            dpuWrite32(dpu, kDpuIntrOff + 0x24u, kDpuFrameMask);
            dpuWrite32(dpu, kDpuIntrOff, savedMask | kDpuFrameMask);
            dpuWrite32(dpu, kDpuScene0CtlOff + 4u, dpuRead32(dpu, kDpuScene0CtlOff + 4u) | 1u);
            dpuWrite32(dpu, kDpuScene0CtlOff + 8u, dpuRead32(dpu, kDpuScene0CtlOff + 8u) | 1u);
            __asm__ volatile("dsb sy" ::: "memory");
            for (uint32_t poll = 0; poll < 40u; ++poll) {
                status |= dpuRead32(dpu, kDpuIntrOff + 0x24u);
                if (status & kDpuFrameUnderflow) break;
                if ((status & (kDpuFrameCfg | kDpuFrameEof)) == (kDpuFrameCfg | kDpuFrameEof)) {
                    ok = true;
                    break;
                }
                if (poll == 16u && status == 0u &&
                    dpuRead32(dpu, kDpuScene0Dbg0Off) == kDpuSceneIdleVal) {
                    dpuWrite32(dpu, kDpuScene0StartOff, 1u);
                    __asm__ volatile("dsb sy" ::: "memory");
                }
                IOSleep(1);
            }
            dpuWrite32(dpu, kDpuIntrOff + 0x24u, kDpuFrameMask);
            dpuWrite32(dpu, kDpuIntrOff, savedMask);
        }

        /* Release Mali scanout read lock IMMEDIATELY after DPU EOF/frame completion so
         * WindowServer's beginScanoutWrite (Selector 23) never stalls behind post-EOF bookkeeping. */
        if (scanoutHeld) {
            xring_mali_scanout_read_end();
            scanoutHeld = false;
        }

        if (reqIsTbu) {
            static uint32_t tbuConsecTimeouts = 0u;
            const uint32_t dbgRaw = dpuRead32(dpu, VIOLIN_DPU_REG_RCH9_DBG_IRQ_RAW);
            const bool hwFault = violin_dpu_rdma_dbg_has_fault(dbgRaw) || ((status & kDpuFrameUnderflow) != 0u);
            if (!ok && !hwFault) {
                tbuConsecTimeouts++;
            } else if (ok) {
                tbuConsecTimeouts = 0u;
            }
            if (hwFault || tbuConsecTimeouts >= 3u) {
                __atomic_store_n(&gTbuFaultTripped, true, __ATOMIC_RELEASE);
                __atomic_add_fetch(&jinghu_dpu_tbu_faults, 1u, __ATOMIC_RELAXED);
                __atomic_store_n(&jinghu_dpu_tbu_fault_dbg, dbgRaw, __ATOMIC_RELAXED);
                __atomic_store_n(&jinghu_dpu_tbu_fault_st, (ok ? 0x80000000u : 0u) | status, __ATOMIC_RELAXED);
                printf("[JINGHU_DPU_TBU] FAULT ok=%u st=0x%x dbg=0x%x to=%u -> restoring linear boot_fb=0x%llx\n",
                       ok ? 1u : 0u, status, dbgRaw, tbuConsecTimeouts, static_cast<unsigned long long>(gBootFbPa));
                dpuWrite32(dpu, VIOLIN_DPU_REG_RCH9_TBU_EN, 0u);
                dpuWrite32(dpu, VIOLIN_DPU_REG_RCH9_BASE0_LOW, static_cast<uint32_t>(gBootFbPa & 0xFFFFFFFFULL));
                dpuWrite32(dpu, VIOLIN_DPU_REG_RCH9_BASE0_HIGH, static_cast<uint32_t>(gBootFbPa >> 32));
                dpuWrite32(dpu, kDijunDpuRegRch9Stride, gBootRch9Stride);
                dpuWrite32(dpu, kDpuScene0CtlOff + 4u, dpuRead32(dpu, kDpuScene0CtlOff + 4u) | 1u);
                dpuWrite32(dpu, kDpuScene0CtlOff + 8u, dpuRead32(dpu, kDpuScene0CtlOff + 8u) | 1u);
                gDpuHwIsTbu = false;
                if (gDpuLock) {
                    IOLockLock(gDpuLock);
                    gDpuReqIsTbu = false;
                    dpuTbuReleaseAllSlotsLocked();
                    IOLockUnlock(gDpuLock);
                }
            } else {
                uint64_t f = __atomic_add_fetch(&jinghu_dpu_tbu_flips, 1ULL, __ATOMIC_RELAXED);
                if (f == 1ULL) {
                    printf("[JINGHU_DPU_TBU] FIRST ZERO-COPY RCH9 TBU FRAME LATCHED OK! (slot=%d iova=0x%x)\n",
                           reqSlot, reqIova);
                }
            }
        }

        if (scanoutHeld) {
            xring_mali_scanout_read_end();
            scanoutHeld = false;
        }
        if (pendingMem != nullptr) {
            pendingMem->release();
            pendingMem = nullptr;
        }
        if (gDpuLock) {
            IOLockLock(gDpuLock);
            int unpinned = -1;
            violin_dpu_tbu_cache_on_latch(&gTbuCache, &unpinned);
            gDpuInFlight = false;
            gDpuDoneSeq = targetSeq;
            IOLockWakeup(gDpuLock, &gDpuInFlight, false);
            IOLockUnlock(gDpuLock);
        }

        if (ok) {
            consecFail = 0;
            uint32_t n = __atomic_add_fetch(&jinghu_dpu_frames, 1u, __ATOMIC_RELEASE);
            if (n == 1u) {
                printf("[JINGHU_DPU] first CMD-mode OLED frame presented OK!\n");
            }
        } else {
            consecFail++;
            __atomic_add_fetch(&jinghu_dpu_fails, 1u, __ATOMIC_RELEASE);
        }
        if (!syncedMode) {
            IOSleep(33);
        }
    }
}

static void startXringDpuRefreshIfRequested()
{
    if (gDpuThreadStarted) return;
    uint32_t dpuRefresh = 1u;
    PE_parse_boot_argn("xring-dpu-refresh", &dpuRefresh, sizeof(dpuRefresh));
    if (dpuRefresh == 0u) return;
    if (!gDpuLock) gDpuLock = IOLockAlloc();
    gDpuThreadStarted = true;
    thread_t th = nullptr;
    if (kernel_thread_start_priority(xringDpuRefreshThread, nullptr, 81, &th) == KERN_SUCCESS && th != nullptr) {
        thread_deallocate(th);
    } else if (kernel_thread_start(xringDpuRefreshThread, nullptr, &th) == KERN_SUCCESS && th != nullptr) {
        thread_deallocate(th);
    }
}

static void xringWdtKickThread(void *, wait_result_t)
{
    vm_offset_t va = ml_io_map(static_cast<vm_offset_t>(kXringDwApbWdt0Phys), static_cast<vm_size_t>(0x1000ULL));
    if (va == 0) {
        printf("[JINGHU_WDT] WARN: ml_io_map(0xEC00C000) failed\n");
        return;
    }
    volatile uint32_t *crr = reinterpret_cast<volatile uint32_t *>(va + kDwApbWdtCrrOffset);
    printf("[JINGHU_WDT] DW_APB_WDT0 feeder online (PA=0xEC00C000 VA=0x%llx period=30s)\n",
           static_cast<unsigned long long>(va));
    for (;;) {
        *crr = kDwApbWdtRestartKey;
        __asm__ volatile("dsb sy" ::: "memory");
        __atomic_fetch_add(&jinghu_wdt_kicks, 1u, __ATOMIC_RELEASE);
        IOSleep(30000);
    }
}

static void startXringWdtFeederIfRequested()
{
    if (gWdtThreadStarted) return;
    uint32_t wdtKick = 1u;
    PE_parse_boot_argn("xring-wdt-kick", &wdtKick, sizeof(wdtKick));
    if (wdtKick == 0u) return;
    gWdtThreadStarted = true;
    thread_t th = nullptr;
    if (kernel_thread_start(xringWdtKickThread, nullptr, &th) == KERN_SUCCESS && th != nullptr) {
        thread_deallocate(th);
    }
}

static void jinghuHeartbeatThread(void *, wait_result_t)
{
    uint32_t diagRebootSec = 0u;
    PE_parse_boot_argn("jinghu-diag-reboot", &diagRebootSec, sizeof(diagRebootSec));
    uint32_t elapsed = 0u;
    for (;;) {
        IOSleep(10000);
        elapsed += 10u;
        printf("[JINGHU_HB] t=%us smp=%u/%u tirq=%llu aes=%d eth=%d dpu=%u mali=st%u/hw%u/st%u/ac%u/cl%u/sub%u/flt%u/fop%u/tun%u/mk0x%x bo=%u(%lluM) til=%lluM bsy=%u ovl=%llu\n",
               elapsed,
               armcpu_smp_running, armcpu_smp_requested,
               static_cast<unsigned long long>(armcpu_timer_interrupts),
               sheng_software_aes_state, sheng_ethernet_state,
               jinghu_dpu_frames,
               xring_mali_stage, xring_mali_hw_live, xring_mali_selftest_ok,
               xring_mali_accel_published, xring_mali_clients, xring_mali_submits,
               xring_mali_faults, xring_mali_metal_diag.foreign_opens,
               xring_mali_metal_diag.tunnel_calls, xring_mali_metal_diag.last_mark,
               xring_mali_live_bo_count,
               static_cast<unsigned long long>(xring_mali_live_bo_bytes >> 20),
               static_cast<unsigned long long>(xring_mali_tiler_bytes >> 20),
               xring_mali_bo_free_busy,
               static_cast<unsigned long long>(violin_ram_overlay_resident_pages));
        if (native_legacy_swap_accepted_count != 0u || native_legacy_swap_rejected_count != 0u ||
            native_legacy_frame_count != 0u) {
            printf("[JINGHU_DISP_HB] t=%us ok=%u rej=%u frm=%u r=%u fmt=0x%llx pl=%llu %llux%llu st=%llu al=%llu/%llu m=%x/%x/%x opt=%x/%x/%x s1=%d dim=%ux%u rc=%u,%u,%u,%u->%u,%u,%u,%u\n",
                   elapsed,
                   native_legacy_swap_accepted_count, native_legacy_swap_rejected_count,
                   native_legacy_frame_count, native_legacy_rej_reason,
                   static_cast<unsigned long long>(native_legacy_rej_surface[2]),
                   static_cast<unsigned long long>(native_legacy_rej_surface[3]),
                   static_cast<unsigned long long>(native_legacy_rej_surface[0]),
                   static_cast<unsigned long long>(native_legacy_rej_surface[1]),
                   static_cast<unsigned long long>(native_legacy_rej_surface[4]),
                   static_cast<unsigned long long>(native_legacy_rej_surface[5]),
                   static_cast<unsigned long long>(native_legacy_rej_surface[6]),
                   native_legacy_rej_state[0], native_legacy_rej_state[1], native_legacy_rej_state[2],
                   native_legacy_rej_options[0], native_legacy_rej_options[1], native_legacy_rej_options[2],
                   native_legacy_rej_surfaces[1] ? 1 : 0,
                   native_legacy_rej_size[0], native_legacy_rej_size[1],
                   native_legacy_rej_rects[0][0], native_legacy_rej_rects[0][1],
                   native_legacy_rej_rects[0][2], native_legacy_rej_rects[0][3],
                   native_legacy_rej_rects[1][0], native_legacy_rej_rects[1][1],
                   native_legacy_rej_rects[1][2], native_legacy_rej_rects[1][3]);
        }
        if (jinghu_touch_stage != 0u || jinghu_usb_stage != 0u) {
            printf("[JINGHU_IO_HB] t=%us tch=st%u/frm%u/cnt%u/hid%u/err%d usb=st%u/irq%u/db%u/rw%u/p%u/d%u/vext%u/p1=0x%x/p2=0x%x\n",
                   elapsed,
                   jinghu_touch_stage, jinghu_touch_frames, jinghu_touch_contacts,
                   native_touch_hid_reports, jinghu_touch_error,
                   jinghu_usb_stage, jinghu_usb_irqs, jinghu_usb_db_calls, jinghu_usb_trb_rewrites,
                   jinghu_usb_ports, jinghu_usb_devs,
                   jinghu_usb_vbus_ext, jinghu_usb_portsc1, jinghu_usb_portsc2);
        }
        jinghu_dvfs_poll_mali();
        printf("[JINGHU_PERF_HB] t=%us oled=%uHz bl=st%u/0x%04x/r%u/e%u dvfs=m%u/cpu(%u,%u,%u,%u)/ddr%u/gp%u fastfb=w%u/f%llu/%lluus\n",
               elapsed,
               jinghu_oled_hz,
               jinghu_bl_stage, jinghu_bl_dbv, jinghu_bl_reqs, jinghu_bl_errs,
               jinghu_dvfs_mode,
               jinghu_dvfs_cpu_mhz[0], jinghu_dvfs_cpu_mhz[1],
               jinghu_dvfs_cpu_mhz[2], jinghu_dvfs_cpu_mhz[3],
               jinghu_dvfs_ddr_mbps, jinghu_dvfs_gpu_post_voted,
               jinghu_fastfb_workers,
               static_cast<unsigned long long>(jinghu_fastfb_frames),
               static_cast<unsigned long long>(jinghu_fastfb_last_us));
        printf("[JINGHU_WIFI_HB] t=%us wifi=(%08x,%08x,%08x,%08x) wdiag=sc(%u/%u/%u)/bss%u/bcn%u/prb%u/rx(%u,%u)/nv(%u,%u)/f%08x wnet=r%u/sq(%u,%u)/sr(%u,%u)/ev%u/se%u/l(%u,%u)/pa(%u,%u)\n",
               elapsed,
               xring_pcie1_stats[0], xring_pcie1_stats[1],
               xring_pcie1_stats[2], xring_pcie1_stats[3],
               xring_wifi_diag[0] & 0xFFFFu, xring_wifi_diag[0] >> 16,
               xring_wifi_diag[1] & 0xFFFFu, xring_wifi_diag[1] >> 16,
               xring_wifi_diag[2] & 0xFFFFu, xring_wifi_diag[2] >> 16,
               xring_wifi_diag[3] & 0xFFFFu, xring_wifi_diag[3] >> 16,
               xring_wifi_diag[4] & 0xFFFFu, xring_wifi_diag[4] >> 16,
               xring_wifi_diag[5],
               xring_wifinet_diag[0],
               xring_wifinet_diag[1] & 0xFFFFu, xring_wifinet_diag[1] >> 16,
               xring_wifinet_diag[2] & 0xFFFFu, xring_wifinet_diag[2] >> 16,
               xring_wifinet_diag[3] & 0xFFFFu, xring_wifinet_diag[3] >> 16,
               xring_wifinet_diag[4] & 0xFFFFu, xring_wifinet_diag[4] >> 16,
               xring_wifinet_diag[5] & 0xFFFFu, xring_wifinet_diag[5] >> 16);
        if (xring_bt_format_diag != nullptr) {
            char btDiag[448];
            btDiag[0] = '\0';
            if (xring_bt_format_diag(btDiag, sizeof(btDiag)) > 0u) {
                printf("[JINGHU_BT_HB] t=%us %s\n", elapsed, btDiag);
            }
        }
        if (&jinghu_dp_format_brief != nullptr && (elapsed <= 30u || (elapsed % 60u) == 0u)) {
            char dpDiag[256];
            dpDiag[0] = '\0';
            if (jinghu_dp_format_brief(dpDiag, sizeof(dpDiag)) > 0u) {
                printf("[JINGHU_DP_HB] t=%us %s\n", elapsed, dpDiag);
            }
        }
        printf("[JINGHU_PWR_HB] t=%us batt=r%u/fg0x%x/soc%u%%/mv%u/ma%d/chg%u/ext%u/t%d.%dC btn=st%u/raw0x%02x/ev%u rtc=%llu(r%u/w%u) aud=st%u/pa0x%02x/dsp0x%02x/adsp%u/v%u/s%u/p%u/e%d\n",
               elapsed,
               xring_batt_ready, xring_batt_fg_mask, xring_batt_soc,
               xring_batt_mv, xring_batt_ma, xring_batt_charging, xring_batt_ext,
               xring_batt_temp_c10 / 10,
               (xring_batt_temp_c10 >= 0 ? (xring_batt_temp_c10 % 10) : ((-xring_batt_temp_c10) % 10)),
               jinghu_btn_stage, jinghu_btn_raw, jinghu_btn_events,
               static_cast<unsigned long long>(jinghu_rtc_epoch), jinghu_rtc_reads, jinghu_rtc_writes,
               jinghu_audio_stage, jinghu_audio_pa_mask, jinghu_audio_dsp_mask, jinghu_audio_adsp_ok,
               jinghu_audio_mldo7_ok, jinghu_audio_starts, jinghu_audio_periods, jinghu_audio_err);
        printf("[JINGHU_P3_HB] t=%us hall=st%u/lid%u/tbl%u/cls%u/ev%u pen=st%u/frm%u/rng%u/hid%u dock=p%u/m0x%02x/sc%u(0x%02x) cam=wl%u(0x%02x,en0x%02x)/m6=0x%02x/h2=0x%02x fp=irq%u/tee%u/st%u/sp%04x/s%u/p%u\n",
               elapsed,
               jinghu_hall_stage, jinghu_hall_lid_raw, jinghu_hall_table_raw,
               jinghu_hall_lid_closed, jinghu_hall_events,
               jinghu_stylus_stage, jinghu_stylus_frames, jinghu_stylus_in_range,
               native_stylus_hid_reports,
               jinghu_dock_present, jinghu_dock_mask, jinghu_sc9625_ok, jinghu_sc9625_id,
               jinghu_cam_wldo_ok, jinghu_cam_wldo_id, jinghu_cam_wldo_en,
               jinghu_cam_pmic_m6, jinghu_cam_pmic_h2,
               jinghu_fp_irq_raw, jinghu_fp_spi1_tee,
               jinghu_fp_stage, jinghu_fp_mitee_sp, jinghu_fp_sess_ok, jinghu_fp_powered);
        if (elapsed == 10u) {
            uint32_t noLc = 0;
            char vmmHide[256] = {};
            PE_parse_boot_argn("no-lc", &noLc, sizeof(noLc));
            bool hasVmm = PE_parse_boot_arg_str("vmm-hide", vmmHide, sizeof(vmmHide));
            printf("[JINGHU_HB] smp_steps=%u,%u,%u,%u,%u,%u,%u,%u,%u,%u gpu_id=0x%08x no_lc=%u vmm_hide=%u\n",
                   armcpu_smp_step[0], armcpu_smp_step[1], armcpu_smp_step[2], armcpu_smp_step[3],
                   armcpu_smp_step[4], armcpu_smp_step[5], armcpu_smp_step[6], armcpu_smp_step[7],
                   armcpu_smp_step[8], armcpu_smp_step[9], xring_mali_gpu_id,
                   noLc, hasVmm ? static_cast<unsigned>(strlen(vmmHide)) : 0u);
        }
        if (diagRebootSec != 0u && elapsed >= diagRebootSec) {
            printf("[JINGHU_HB] jinghu-diag-reboot=%us reached; triggering clean PSCI warm reboot\n",
                   diagRebootSec);
            xring_mali_csf_prepare_reboot();
            IOSleep(200);
            halt_all_cpus(TRUE);
        }
    }
}

static void startJinghuHeartbeat()
{
    if (gHbThreadStarted) return;
    gHbThreadStarted = true;
    thread_t th = nullptr;
    if (kernel_thread_start(jinghuHeartbeatThread, nullptr, &th) == KERN_SUCCESS && th != nullptr) {
        thread_deallocate(th);
    }
}

static void startDataDisk(IOService *provider)
{
    IORegistryEntry *map = IORegistryEntry::fromPath("/chosen/memory-map", gIODTPlane);
    const bool hasSeed = map != nullptr &&
                         (map->getProperty("PackedRAMDisk") != nullptr || map->getProperty("RAMDisk") != nullptr);
    OSSafeReleaseNULL(map);
    if (!hasSeed) {
        printf("[JINGHU_STORAGE] no RAMDisk / PackedRAMDisk seed in /chosen/memory-map\n");
        return;
    }
    IOService *disk = OSDynamicCast(IOService, OSMetaClass::allocClassWithName("NativeRamBlock"));
    if (!disk) {
        panic("JinghuSourceStorage: cannot allocate NativeRamBlock");
    }
    const char *step = !disk->init() ? "init" : !disk->attach(provider) ? "attach" : !disk->start(provider) ? "start" : nullptr;
    if (step) {
        panic("JinghuSourceStorage: NativeRamBlock %s failed", step);
    }
    printf("[JINGHU_STORAGE] NativeRamBlock Data disk started\n");
}

} // namespace

extern "C" int jinghu_dpu_tbu_flip(IOMemoryDescriptor *mem, uint32_t width,
                                   uint32_t height, uint64_t stride)
{
    static uint32_t sGateLog = 0u;
    const bool ready = __atomic_load_n(&gTbuReady, __ATOMIC_ACQUIRE);
    const bool fault = __atomic_load_n(&gTbuFaultTripped, __ATOMIC_ACQUIRE);
    if (!gDpuLock || !mem || !ready || fault) {
        return 0;
    }
    const uint64_t needBytes = stride * static_cast<uint64_t>(height);
    const bool geomOk = (width == kDijunDpuPanelWidth && height == kDijunDpuPanelHeight &&
                         stride >= kDijunDpuPanelStride && stride <= kDijunDpuMaxStride &&
                         (stride & 63ULL) == 0ULL &&
                         needBytes <= static_cast<uint64_t>(VIOLIN_DPU_TBU_MAX_FB_PAGES) * 4096ULL &&
                         mem->getLength() >= needBytes);
    const bool isGpu = (&xring_mali_scanout_is_gpu_surface == nullptr) || xring_mali_scanout_is_gpu_surface(mem);
    IOByteCount seg0 = 0;
    const uint64_t pa0 = static_cast<uint64_t>(mem->getPhysicalSegment(0, &seg0, kIOMemoryMapperNone));
    if (sGateLog < 4u) {
        sGateLog++;
        printf("[DIJUN_DPU_TBU] gate #%u %ux%u stride=%llu(boot=0x%x) len=%llu isGpu=%u pa0=0x%llx geom=%u\n",
               sGateLog, width, height, static_cast<unsigned long long>(stride), gBootRch9Stride,
               static_cast<unsigned long long>(mem->getLength()), isGpu ? 1u : 0u,
               static_cast<unsigned long long>(pa0), geomOk ? 1u : 0u);
    }
    if (!geomOk || !isGpu || pa0 == 0ULL || (pa0 & 0xFFFu) != 0ULL) {
        return 0;
    }

    /* Non-blocking latest-wins handoff to xringDpuRefreshThread!
     * Never sleep on gDpuInFlight or xring_mali_scanout_read_wait() inside swap_end(),
     * eliminating ws_main_thread 35.7% kern_SwapEnd stalls & 62% vsync_callback mutex stalls. */
    IOMemoryDescriptor *oldPending = nullptr;
    IOLockLock(gDpuLock);
    if (__atomic_load_n(&gTbuFaultTripped, __ATOMIC_ACQUIRE) || gDpuCopying) {
        IOLockUnlock(gDpuLock);
        return 0;
    }
    mem->retain();
    oldPending = gDpuPendingTbuMem;
    gDpuPendingTbuMem = mem;
    gDpuPendingTbuPa0 = pa0;
    gDpuPendingStride = static_cast<uint32_t>(stride);
    gDpuReqIsTbu = true;
    ++gDpuReqSeq;
    IOLockWakeup(gDpuLock, &gDpuReqSeq, true);
    IOLockUnlock(gDpuLock);
    if (oldPending != nullptr) {
        oldPending->release();
    }
    if (&jinghu_dvfs_activity_kick != nullptr) {
        jinghu_dvfs_activity_kick();
    }
    return 1;
}

extern "C" void jinghu_dpu_copy_begin(void)
{
    if (!gDpuLock) return;
    AbsoluteTime dl = {};
    clock_interval_to_deadline(45u, kMillisecondScale, &dl);
    IOLockLock(gDpuLock);
    while (gDpuInFlight) {
        if (IOLockSleepDeadline(gDpuLock, &gDpuInFlight, dl, THREAD_UNINT) == THREAD_TIMED_OUT) {
            break;
        }
    }
    gDpuCopying = true;
    IOLockUnlock(gDpuLock);
}

extern "C" void jinghu_dpu_copy_end(void)
{
    if (!gDpuLock) return;
    IOLockLock(gDpuLock);
    gDpuCopying = false;
    gDpuReqIsTbu = false;
    violin_dpu_tbu_cache_set_pending_fastfb(&gTbuCache);
    ++gDpuReqSeq;
    IOLockWakeup(gDpuLock, &gDpuReqSeq, true);
    IOLockUnlock(gDpuLock);
    if (&jinghu_dvfs_activity_kick != nullptr) {
        jinghu_dvfs_activity_kick();
    }
}

extern "C" const OSMetaClass *native_source_storage_parent(void)
{
    if (!gStorageParent) {
        panic("JinghuSourceStorage: metaclass initialized before IOStorageFamily");
    }
    return gStorageParent;
}

extern "C" void native_exit_trace(int pid, const char *name, int status)
{
    const bool interesting = name != nullptr && (
        strcmp(name, "WindowServer") == 0 ||
        strcmp(name, "loginwindow") == 0 ||
        strcmp(name, "SecurityAgent") == 0 ||
        strcmp(name, "clocksyncd") == 0 ||
        strcmp(name, "opendirectoryd") == 0 ||
        strcmp(name, "configd") == 0 ||
        strncmp(name, "Installer-Progr", 15) == 0);
    if (interesting) {
        printf("[JINGHU_EXIT] pid=%d name=%s status=0x%x\n", pid, name ? name : "?", status);
    } else if (pid <= 64 || (status != 0 && (status & 0x7f) != 0)) {
        kprintf("[JINGHU_EXIT] pid=%d name=%s status=0x%x\n", pid, name ? name : "?", status);
    }
}

struct NativeUfsStoreRun {
    uint64_t rel;
    uint32_t blocks;
    void *dst;
};

extern "C" int native_ufs_store_read(uint64_t block, uint32_t count, void *dst);

extern "C" int native_ufs_store_readv(const NativeUfsStoreRun *runs, uint32_t count)
{
    if (!runs) return 0;
    for (uint32_t i = 0; i < count; ++i) {
        if (runs[i].blocks == 0u) continue;
        if (!native_ufs_store_read(runs[i].rel, runs[i].blocks, runs[i].dst)) {
            return 0;
        }
    }
    return 1;
}

extern "C" void native_source_storage_start(void)
{
    startXringWdtFeederIfRequested();
    startXringDpuRefreshIfRequested();
    startJinghuHeartbeat();

    unsigned enabled = 0;
    if (!PE_parse_boot_argn("native-source-storage", &enabled, sizeof(enabled)) || enabled != 1 || gStorageAttempted) {
        return;
    }
    gStorageAttempted = true;

    printf("[JINGHU_STORAGE] starting XRING O1 macOS 27.3 source storage (sdc83)\n");
    OSReturn status = OSKextLoadKextWithIdentifier("com.apple.iokit.IOStorageFamily");
    if (status != kOSReturnSuccess) {
        panic("JinghuSourceStorage: IOStorageFamily load failed 0x%x", status);
    }
    const OSSymbol *name = OSSymbol::withCString("IOBlockStorageDevice");
    gStorageParent = name ? OSMetaClass::getMetaClassWithName(name) : nullptr;
    if (name) name->release();
    if (!gStorageParent || gStorageParent->getClassSize() != sizeof(IOBlockStorageDevice)) {
        panic("JinghuSourceStorage: original IOBlockStorageDevice size %u != compiled %lu",
              gStorageParent ? gStorageParent->getClassSize() : 0u,
              static_cast<unsigned long>(sizeof(IOBlockStorageDevice)));
    }

    status = OSKextLoadKextWithIdentifier("com.apple.filesystems.apfs");
    if (status != kOSReturnSuccess) {
        panic("JinghuSourceStorage: APFS load failed 0x%x", status);
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        panic("JinghuSourceStorage: OSMetaClass::preModLoad failed");
    }
    jinghu_ioblockstoragedevice_init();
    jinghu_ufs_root_init();
    jinghu_ram_block_init();
    status = OSMetaClass::postModLoad(handle);
    if (status != kOSReturnSuccess) {
        panic("JinghuSourceStorage: OSMetaClass::postModLoad failed 0x%x", status);
    }

    OSDictionary *matching = IOService::serviceMatching("IOPlatformExpertDevice");
    IOService *provider = matching ? IOService::waitForMatchingService(matching, 5000000000ULL) : nullptr;
    OSSafeReleaseNULL(matching);
    if (!provider) {
        panic("JinghuSourceStorage: IOPlatformExpertDevice unavailable");
    }

    if (!xring_ufs_root_start(provider)) {
        panic("JinghuSourceStorage: xring_ufs_root_start failed on sdc83");
    }
    printf("[JINGHU_STORAGE] XringUfsRoot online: %u verified RO windows (sdc83)\n", xring_ufs_root_windows);

    startDataDisk(provider);

    unsigned maliEn = 0;
    if (PE_parse_boot_argn("xring-mali", &maliEn, sizeof(maliEn)) && maliEn != 0u) {
        bool scanoutOk = xring_mali_scanout_init();
        printf("[JINGHU_STORAGE] starting XRING O1 Immortalis-G925 MC16 KMD (XringMaliCsf, scanout_sync=%u)\n",
               scanoutOk ? 1u : 0u);
        xring_mali_csf_start(provider);
        jinghu_dvfs_poll_mali();
    }
}
