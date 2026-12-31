#!/usr/bin/env python3
"""
Build libNativeLegacyDisplay.late.a for Xiaomi Pad 7 Ultra (jinghu / XRING O1) on macOS 27.3 (26C5035r).

Linux-native, zero-Qualcomm-bloat counterpart of UniXNU-sheng/scripts/build-gop-legacy-display-27.py:
  1. Reads reviewed macOS 27.3 (26C5035r) IOMobileFramebufferLegacy ABI fixture (legacy-display-26C5035r.json).
  2. Generates OriginalLegacyFramebufferABI.h with exact PAC slot discriminators.
  3. Compiles UniXNU/drivers/GopFramebuffer/{NativeLegacyDisplay.cpp,NativeGOPPresenter.cpp}
     and UniXNU/drivers/AppleKeyStoreState/NativeKeyStoreEvents.cpp.
  4. Audits 100% of NativeLegacyDisplay's arm64e PAC vtable slot diversities against legacy-display-26C5035r.json.
  5. Generates BTI/B stubs for all original 26C5035r IOMobileFramebufferLegacy symbols.
  6. Compiles LegacyDisplayProbe.cpp + KeyStoreProbe.cpp + clean strong stubs for unused Qualcomm probes.
  7. Archives {tree}/build/native-legacy-display/libNativeLegacyDisplay.late.a + build-report.json.
"""
import argparse
import hashlib
import json
import os
import struct
import subprocess
import sys
from pathlib import Path


def run(cmd, **kw):
    return subprocess.check_output([str(x) for x in cmd], timeout=300, **kw)


def require(v, why):
    if not v:
        raise SystemExit(why)


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def discriminator(name):
    mask = (1 << 64) - 1
    rotl = lambda x, b: ((x << b) | (x >> (64 - b))) & mask
    key = bytes([0xb5, 0xd4, 0xc9, 0xeb, 0x79, 0x10, 0x4a, 0x79, 0x6f, 0xec, 0x8b, 0x1b, 0x42, 0x87, 0x81, 0xd4])
    k0, k1 = struct.unpack("<2Q", key)
    v = [0x736f6d6570736575 ^ k0, 0x646f72616e646f6d ^ k1, 0x6c7967656e657261 ^ k0, 0x7465646279746573 ^ k1]

    def rounds(n):
        for _ in range(n):
            v[0] = (v[0] + v[1]) & mask; v[1] = rotl(v[1], 13) ^ v[0]; v[0] = rotl(v[0], 32)
            v[2] = (v[2] + v[3]) & mask; v[3] = rotl(v[3], 16) ^ v[2]
            v[0] = (v[0] + v[3]) & mask; v[3] = rotl(v[3], 21) ^ v[0]
            v[2] = (v[2] + v[1]) & mask; v[1] = rotl(v[1], 17) ^ v[2]; v[2] = rotl(v[2], 32)

    data = name.encode()
    full = len(data) & ~7
    for i in range(0, full, 8):
        m = struct.unpack_from("<Q", data, i)[0]
        v[3] ^= m; rounds(2); v[0] ^= m
    b = len(data) << 56 & mask
    for i, c in enumerate(data[full:]):
        b |= c << (8 * i)
    v[3] ^= b; rounds(2); v[0] ^= b; v[2] ^= 0xff; rounds(4)
    return (v[0] ^ v[1] ^ v[2] ^ v[3]) % 0xffff + 1


def macho(data):
    magic, cpu, _, _, count = struct.unpack_from("<5I", data)
    require(magic == 0xfeedfacf and cpu == 0x100000c, "arm64 Mach-O object")
    commands, segments, offset = [], [], 32
    for _ in range(count):
        command, size = struct.unpack_from("<2I", data, offset)
        commands.append((command, offset, size))
        if command == 0x19:
            nsects = struct.unpack_from("<I", data, offset + 64)[0]
            sections = []
            for i in range(nsects):
                at = offset + 72 + 80 * i
                va, length, fileoff = struct.unpack_from("<QQI", data, at + 32)
                sections.append({"name": data[at:at + 16].rstrip(b"\0").decode(), "va": va, "size": length,
                                 "fileoff": fileoff, "command_offset": at})
            segments.append({"sections": sections})
        offset += size
    return {"commands": commands, "segments": segments}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--tree", type=Path, required=True)
    ap.add_argument("--sheng", type=Path, default=Path("/home/ayyy/jinghu_macos/UniXNU-sheng"))
    ap.add_argument("--device", type=Path, default=Path("/home/ayyy/dijun_macos/UniXNU-dijun"))
    ap.add_argument("--pagesize", type=int, default=16384)
    args = ap.parse_args()

    ROOT = args.tree.resolve()
    SHENG = args.sheng.resolve()
    DEVICE = args.device.resolve()
    OUT = ROOT / "build/native-legacy-display"
    OUT.mkdir(parents=True, exist_ok=True)

    BUILD = "26C5035r"
    ABI_PATH = SHENG / f"scripts/legacy-display-{BUILD}.json"
    abi = json.loads(ABI_PATH.read_text())
    BASE = abi.get("base_slots", 168)
    slide = int(abi["collection_slide"], 16)
    slots = [(int(t, 16), int(d, 16)) for t, d in abi["slots"]]
    D, R, N = abi["display"], abi["request"], abi.get("notify", {})

    PROTOTYPES = abi["prototypes"]
    by_slot = {slot: name for name, slot in abi["methods"].items()}
    PURE_TARGET = int(abi["pure_target"], 16)
    pure = {i for i, (t, _) in enumerate(slots) if t == PURE_TARGET}
    renames = []
    for base, (name, suffix) in abi["names"].items():
        mangled = f"_ZN25IOMobileFramebufferLegacy{len(name)}{name}{suffix}"
        slot = abi["methods"].get(base) or int(base[len("opaque"):])
        require(discriminator(mangled) == slots[slot][1], f"Reviewed name {name} has the diversity of slot {slot}")
        renames.append(f"#define {base} {name}\n")

    leaves = " ".join(f"LEAF({i})" for i in abi["leaves"])
    MACOS_CONSTANTS = (
        "#define NATIVE_LEGACY_MACOS 1\n"
        f"static constexpr unsigned kLegacyCurrentSwap={D['current']};\n"
        f"static constexpr unsigned kRequestDropReasons={R.get('drop_reasons', 0)},kRequestSwapInfoA={R.get('swap_info_a', 0)},kRequestSwapInfoB={R.get('swap_info_b', 0)};\n"
        f"static constexpr unsigned kLegacySwapInfoTime={D.get('swap_info_time', 0)},kLegacySwapInfoHeld={D.get('swap_info_held', 0)};\n"
        f"static constexpr unsigned kNotifyAsyncReference={N.get('async_reference', 0)},kNotifyMask={N.get('mask', 0)},kNotifyLastTime={N.get('last_time', 0)};\n"
    )
    PROTECTION_DEFINE = "#define NATIVE_LEGACY_PROTECTION_BITS 1\n" if "protectionBits" in abi["methods"] else ""

    # Read exact helper body lines (155-206) from build-gop-legacy-display-27.py to guarantee 100% identical header
    sheng_script = (SHENG / "scripts/build-gop-legacy-display-27.py").read_text()
    start_tok = " void installBootDimensions(uint32_t width,uint32_t height) {{"
    end_tok = "(OUT / 'OriginalLegacyFramebufferABI.h').write_text(header)"
    i0 = sheng_script.index(start_tok)
    i1 = sheng_script.index(end_tok)
    mid_code = sheng_script[i0:i1]
    # Assemble header using the exact upstream template
    header = f'''// SPDX-License-Identifier: BSD-2-Clause-Patent
// Generated for jinghu macOS 27.3 ({BUILD}) from {ABI_PATH.name}.
#pragma once
#include <IOKit/IOService.h>
#include <libkern/libkern.h>
extern "C" OSObject *native_legacy_default_surface_create(OSObject *,uint32_t,uint32_t);
struct OriginalLegacySwapRequest;
struct OriginalLegacyStateRequest {{uint32_t skipRequested,requested,skipPowered,powered;uint8_t changed;uint8_t pad[11];}};
static constexpr unsigned kLegacyVsyncClients={D['vsync_clients']};
static constexpr unsigned kRequestRect0={R['rect0']},kRequestRect1={R['rect1']},kRequestMasks={R['masks']},kRequestOptions={R['options']},kRequestDims={R['dims']},kRequestSurfaces={R['surfaces']},kRequestNext={R['next']};
#define NATIVE_LEGACY_LEAVES(LEAF) {leaves}
#define NATIVE_LEGACY_DEFAULT_SURFACE 1
#define NATIVE_LEGACY_CANCEL_SWAPS 1
{PROTECTION_DEFINE}{MACOS_CONSTANTS}static constexpr unsigned kLegacyDefaultSurface={D['default_surface']};
{''.join(renames)}class IOMobileFramebufferLegacy : public IOService {{
 OSDeclareAbstractStructors(IOMobileFramebufferLegacy)
 unsigned char originalPrivate[{abi['instance_size']}-sizeof(IOService)];
public:
 bool installDefaultSurface(uint32_t width,uint32_t height) {{
  auto self=reinterpret_cast<unsigned char *>(this);
  OSObject *root=nullptr,*surface=nullptr;
  memcpy(&surface,self+kLegacyDefaultSurface,sizeof(surface));
  if(surface)return true;
  memcpy(&root,self+{D['surface_root']},sizeof(root));
  if(!root)return false;
  surface=native_legacy_default_surface_create(root,width,height);
  if(!surface)return false;
  memcpy(self+kLegacyDefaultSurface,&surface,sizeof(surface));
  return true;
 }}
 void installBootDimensions(uint32_t width,uint32_t height) {{
  memcpy(reinterpret_cast<unsigned char *>(this)+{D['width']},&width,4);memcpy(reinterpret_cast<unsigned char *>(this)+{D['height']},&height,4);
 }}
 const OriginalLegacySwapRequest *pendingSwapRequest() const {{
  const OriginalLegacySwapRequest *request=nullptr;
  memcpy(&request,reinterpret_cast<const unsigned char *>(this)+{D['head']},sizeof(request));return request;
 }}
 const OriginalLegacySwapRequest *queuedAfter(const OriginalLegacySwapRequest *request) const {{
  if(!request)return nullptr;
  const OriginalLegacySwapRequest *next=nullptr;
  memcpy(&next,reinterpret_cast<const unsigned char *>(request)+kRequestNext,sizeof(next));return next;
 }}
 bool activateOnlyPendingSwap(const OriginalLegacySwapRequest *request) {{
  auto self=reinterpret_cast<unsigned char *>(this);
  auto bytes=reinterpret_cast<const unsigned char *>(request);
  const void *current=nullptr,*head=nullptr,*tail=nullptr,*next=nullptr,*previous=nullptr;
  memcpy(&current,self+{D['current']},8);memcpy(&head,self+{D['head']},8);memcpy(&tail,self+{D['tail']},8);
  if(!request || current || head!=request)return false;
  memcpy(&next,bytes+{R['next']},8);memcpy(&previous,bytes+{R['prev']},8);
  if(previous!=self+{D['head']})return false;
  if(next) {{
   const void *link=self+{D['head']};
   memcpy(const_cast<unsigned char *>(reinterpret_cast<const unsigned char *>(next))+{R['prev']},&link,8);
  }} else if(tail!=bytes+{R['next']})return false;
  memcpy(self+{D['current']},&request,8);
  if(next) {{memcpy(self+{D['head']},&next,8);}}
  else {{const void *empty=nullptr,*emptyTail=self+{D['head']};memcpy(self+{D['head']},&empty,8);memcpy(self+{D['tail']},&emptyTail,8);}}
  return true;
 }}
 void free() override;
 bool init(OSDictionary *properties=nullptr) override;
 IOReturn setProperties(OSObject *) override;
 void systemWillShutdown(IOOptionBits) override;
 IOService *probe(IOService *,SInt32 *) override;
 bool start(IOService *) override;
 void stop(IOService *) override;
 IOWorkLoop *getWorkLoop() const override;
 IOReturn newUserClient(task_t,void *,UInt32,IOUserClient **) override;
 IOReturn setPowerState(unsigned long,IOService *) override;
'''
    for slot in range(BASE, len(slots)):
        if slot in by_slot:
            header += f" virtual {PROTOTYPES[by_slot[slot]]};\n"
        elif slot in pure:
            header += f" virtual __attribute__((noreturn)) void opaque{slot}()=0;\n"
        else:
            header += f' virtual __attribute__((deprecated("Unclassified ABI: never call from source"))) void opaque{slot}();\n'
    header += f'''}};
static_assert(sizeof(IOMobileFramebufferLegacy)=={abi["instance_size"]},"Actual original instance extent");
'''
    (OUT / "OriginalLegacyFramebufferABI.h").write_text(header)
    print(f"Generated {OUT / 'OriginalLegacyFramebufferABI.h'} ({len(slots)} vtable slots, size={abi['instance_size']})")

    # Helper to compile C++ with XNU IOKit flags (Linux Clang 20 compatible)
    r = json.loads((ROOT / "build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json").read_text().strip().rstrip(","))
    rc_bsd = json.loads((ROOT / "build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/bsd/DEVELOPMENT/kern_exec.o.json").read_text().strip().rstrip(","))

    def compile_c_bsd(src, dst, extra=()):
        cmd, a, i = [], rc_bsd["arguments"], 0
        while i < len(a):
            v = a[i]
            if v == rc_bsd["file"]:
                cmd.append(str(src))
            elif v == "-o":
                cmd += ["-o", str(dst)]
                i += 1
            elif v in ("-MF", "-MT", "-MJ"):
                i += 1
            elif v == "-Xclang" and i + 1 < len(a) and a[i + 1].startswith("-W"):
                i += 1
            elif not v.startswith("-W"):
                cmd.append(v)
            i += 1
        cmd += ["-Os", "-Wall", "-Wextra", "-Wno-unused-parameter", "-Wno-sign-compare",
                "-Wno-missing-designated-field-initializers", *extra]
        run(cmd, cwd=rc_bsd["directory"])

    def compile_cpp(src, dst, extra=()):
        cmd, a, i = [], r["arguments"], 0
        while i < len(a):
            v = a[i]
            if v == r["file"]:
                cmd.append(str(src))
            elif v == "-o":
                cmd += ["-o", str(dst)]
                i += 1
            elif v in ("-MF", "-MT", "-MJ"):
                i += 1
            elif v == "-Xclang" and i + 1 < len(a) and a[i + 1].startswith("-W"):
                i += 1
            elif not v.startswith("-W"):
                cmd.append(v)
            i += 1
        cmd += ["-Os", "-Wall", "-Wextra", "-Wno-unused-parameter", "-Wno-unnecessary-virtual-specifier",
                "-Wno-c99-designator", "-Wno-reorder-init-list", "-Wno-deprecated-enum-enum-conversion",
                "-Wno-missing-designated-field-initializers",
                "-I", str(ROOT / ".cache/xnu-work/osfmk"), *extra]
        run(cmd, cwd=r["directory"])

    # Compile NativeLegacyDisplay.o directly (avoids Linux Clang 20 -Werror on kt_zearly)
    obj = OUT / "NativeLegacyDisplay.o"
    compile_cpp(ROOT / "drivers/GopFramebuffer/NativeLegacyDisplay.cpp", obj, ("-I", str(OUT)))
    print(f"Compiled {obj}")
    raw = obj.read_bytes()
    image = macho(raw)
    st = next(p for c, p, _ in image["commands"] if c == 2)
    sy, count, strings, _ = struct.unpack_from("<4I", raw, st + 8)
    symbols = []
    for i in range(count):
        ix, kind, section, _, va = struct.unpack_from("<IBBHQ", raw, sy + i * 16)
        symbols.append((raw[strings + ix:raw.index(b"\0", strings + ix)].decode(), va, kind))
    vtable = next(va for name, va, _ in symbols if name == "__ZTV19NativeLegacyDisplay")
    entries = {}
    for segment in image["segments"]:
        for sec in segment["sections"]:
            if sec["va"] <= vtable < sec["va"] + sec["size"]:
                ro, rc = struct.unpack_from("<2I", raw, sec["command_offset"] + 56)
                for i in range(rc):
                    offset, bits = struct.unpack_from("<2I", raw, ro + i * 8)
                    if bits >> 27 & 1 and bits >> 25 & 3 == 3 and bits >> 28 == 11:
                        word = struct.unpack_from("<Q", raw, sec["fileoff"] + offset)[0]
                        entries[sec["va"] + offset] = (symbols[bits & 0xffffff][0], word)
    compiled = [entries.get(vtable + 16 + i * 8) for i in range(len(slots))]
    require(all(compiled) and vtable + 16 + len(slots) * 8 not in entries, f"Exact owned {len(slots)}-entry vtable")
    for i, (name, word) in enumerate(compiled):
        require(word >> 63 and word >> 48 & 1 and word >> 49 & 3 == 0 and (word >> 32) & 0xffff == slots[i][1],
                f"Slot {i} ({name}) signed with IA, address diversity and original diversity {slots[i][1]:#x}")

    family = range(*(int(x, 16) for x in abi["family_text"]))
    bindings = {name: int(va, 16) + slide for name, va in abi["bindings"].items()}
    owned, native = [], []
    for i, (name, _) in enumerate(compiled):
        if name.startswith(("__ZN19NativeLegacyDisplay", "__ZNK19NativeLegacyDisplay")):
            owned.append(i)
        elif "25IOMobileFramebufferLegacy" in name:
            require(i not in pure, f"No unresolved original abstract target at slot {i}")
            require(bindings.get(name, slots[i][0] + slide) == slots[i][0] + slide, "One original address per name")
            bindings[name] = slots[i][0] + slide
        else:
            require(i < BASE and slots[i][0] not in family, f"Slot {i} ({name}) inherited unchanged")
            native.append(i)
    require(pure <= set(owned), "Every original abstract slot is implemented")
    undefined = {n for n, _, k in symbols if k == 1 and "IOMobileFramebufferLegacy" in n}
    require(undefined <= set(bindings), "Every original-class import is bound: " + ", ".join(sorted(undefined - set(bindings))))

    objcopy = "/home/ayyy/llvm20/root/usr/bin/llvm-objcopy-20"
    sdk = run(["xcrun", "--sdk", "iphoneos", "--show-sdk-path"], text=True).strip()
    triple = f"arm64e-apple-ios{os.environ.get('UNIXNU_IOS_VERSION', '26.0')}"

    late = OUT / "NativeLegacyDisplay.late.o"
    run([objcopy, "--remove-section=__DATA,__mod_init_func", "--globalize-symbol=__GLOBAL__sub_I_NativeLegacyDisplay.cpp", obj, late])

    # Build NativeGOPPresenter + NativeKeyStoreEvents
    (ROOT / "build/native-gop-presenter").mkdir(parents=True, exist_ok=True)
    compile_cpp(ROOT / "drivers/GopFramebuffer/NativeGOPPresenter.cpp", ROOT / "build/native-gop-presenter/NativeGOPPresenter.o")
    gop_late = ROOT / "build/native-gop-presenter/NativeGOPPresenter.late.o"
    run([objcopy, "--remove-section=__DATA,__mod_init_func", "--globalize-symbol=__GLOBAL__sub_I_NativeGOPPresenter.cpp",
         ROOT / "build/native-gop-presenter/NativeGOPPresenter.o", gop_late])

    (ROOT / "build/apple-key-store-state").mkdir(parents=True, exist_ok=True)
    compile_cpp(ROOT / "drivers/AppleKeyStoreState/NativeKeyStoreEvents.cpp", ROOT / "build/apple-key-store-state/NativeKeyStoreEvents.o")
    keyevents_late = ROOT / "build/apple-key-store-state/NativeKeyStoreEvents.late.o"
    run([objcopy, "--remove-section=__DATA,__mod_init_func", "--globalize-symbol=__GLOBAL__sub_I_NativeKeyStoreEvents.cpp",
         ROOT / "build/apple-key-store-state/NativeKeyStoreEvents.o", keyevents_late])

    # Compile LegacyDisplayProbe.cpp & KeyStoreProbe.cpp
    probe_src = SHENG / "package/LegacyDisplayProbe.cpp"
    ks_src = SHENG / "package/KeyStoreProbe.cpp"
    compile_cpp(probe_src, OUT / "LegacyDisplayProbe.o")
    compile_cpp(ks_src, OUT / "KeyStoreProbe.o", ("-I", str(ROOT / "drivers/AppleKeyStoreState"), "-I", str(SHENG / "package")))

    # Compile LegacyDisplaySupport27.cpp with default IOSurface factory + strong stubs (zero weak_import chains)
    support = OUT / "LegacyDisplaySupport27.cpp"
    support.write_text('''// SPDX-License-Identifier: BSD-2-Clause-Patent
// Generated by build_jinghu_legacy_display.py for Xiaomi Pad 7 Ultra (jinghu, macOS 27.3).
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <sys/types.h>

extern "C" {
IOMemoryDescriptor *native_legacy_surface_descriptor(OSObject *);
OSObject *native_legacy_surface_create(OSObject *, void *, OSDictionary *);
IOReturn native_legacy_surface_allocate(OSObject *);
uint64_t native_legacy_surface_width(OSObject *), native_legacy_surface_height(OSObject *);
uint64_t native_legacy_surface_stride(OSObject *);
uint32_t native_legacy_surface_format(OSObject *), native_legacy_surface_planes(OSObject *);

OSObject *native_legacy_default_surface_create(OSObject *root, uint32_t width, uint32_t height) {
    if (!root || !width || !height || width > 16384 || height > 16384) return nullptr;
    const uint64_t stride = (uint64_t(width) * 4 + 127) & ~uint64_t(127);
    const uint64_t bytes = (stride * height + 16383) & ~uint64_t(16383);
    OSDictionary *properties = OSDictionary::withCapacity(6);
    if (!properties) return nullptr;
    const char *keys[] = {"IOSurfaceWidth", "IOSurfaceHeight", "IOSurfaceBytesPerRow",
                          "IOSurfaceBytesPerElement", "IOSurfacePixelFormat", "IOSurfaceAllocSize"};
    const uint64_t values[] = {width, height, stride, 4, 0x42475241, bytes};
    bool valid = true;
    for (unsigned i = 0; i < 6 && valid; ++i) {
        OSNumber *number = OSNumber::withNumber(values[i], 64);
        valid = number && properties->setObject(keys[i], number);
        if (number) number->release();
    }
    OSObject *surface = valid ? native_legacy_surface_create(root, nullptr, properties) : nullptr;
    properties->release();
    if (!surface) { printf("jinghu-fb: default surface factory failed\\n"); return nullptr; }
    IOReturn status = native_legacy_surface_allocate(surface);
    IOMemoryDescriptor *memory = native_legacy_surface_descriptor(surface);
    valid = status == kIOReturnSuccess && memory && memory->getLength() >= bytes &&
            native_legacy_surface_width(surface) == width && native_legacy_surface_height(surface) == height &&
            native_legacy_surface_stride(surface) == stride && native_legacy_surface_format(surface) == 0x42475241 &&
            native_legacy_surface_planes(surface) == 0;
    printf("jinghu-fb: default surface %p status 0x%x valid %u %ux%u stride %llu bytes %llu\\n",
           surface, status, valid, width, height, stride, bytes);
    if (!valid) { surface->release(); return nullptr; }
    return surface;
}

uint64_t native_legacy_surface_allocation(OSObject *surface) {
    IOMemoryDescriptor *memory = native_legacy_surface_descriptor(surface);
    return memory ? memory->getLength() : 0;
}

char boot_progress_ext[8][48];
int boot_progress_prepare_scanout(void) { return 1; }
void boot_progress_cancel_scanout(void) {}
void boot_progress_stage(const char *) {}
int boot_progress_pulse_anchor(uintptr_t, uint64_t, unsigned, unsigned, unsigned) { return 0; }
int boot_kthread_report_nth(const char *, unsigned, char *, unsigned, char *, unsigned) { return 0; }

// Strong no-op stubs for unused Qualcomm/sheng probes so static arm64e link has zero weak_import chains
IOReturn qcom_dsi_backlight_set_level(int32_t) { return kIOReturnUnsupported; }
IOReturn sheng_backlight_set_level(int32_t) { return kIOReturnUnsupported; }
IOReturn qcom_dsi_backlight_set_nits(int32_t) { return kIOReturnUnsupported; }
/* sheng_backlight_display is provided by JinghuDisplayPerf.cpp */
/* native_buttons_set_sink is provided by JinghuButtons.cpp */
volatile uint32_t native_keyboard_lid_closed = 0;
volatile uint32_t sheng_system_sleeping = 0;
void sheng_als_hid_static_init(void) __asm__("__GLOBAL__sub_I_ShengAlsHidService.cpp");
void sheng_als_hid_static_init(void) {}
IOService *sheng_als_hid_allocate(void) { return nullptr; }
/* sheng_cpufreq_probe and sheng_backlight_probe are provided by JinghuDisplayPerf.cpp */
void sheng_thermal_probe(void) {}
void sheng_thermal_level_probe(void) {}
void sheng_gpu_power_probe(void) {}
/* sheng_video_probe is provided by JinghuVdecMedia.cpp (XRING O1 VC9000D + VtParavirt) */
/* sheng_camera_probe is provided by JinghuCamera.cpp (WL28661D@I2C5 + Stage-2 Front/Rear sensor probe) */
/* sheng_wifi_probe and sheng_bluetooth_probe are provided by JinghuWifiGlue.cpp (MT6639 Wi-Fi 7 + BT) */
void sheng_wifi_awdl_radio_power(int) {}
void sheng_adsp_probe(void) {}
/* sheng_battery_probe is provided by JinghuBattery.cpp */
/* sheng_audio_probe is provided by JinghuAudio.cpp */
/* sheng_buttons_probe is provided by JinghuButtons.cpp */
void sheng_devauth_probe(void) {}
/* sheng_keyboard_probe is provided by JinghuPogo.cpp (Nanosic WN8030@I2C10 magnetic keyboard/trackpad) */
void sheng_sleep_probe(void) {}
void sheng_fingerprint_probe(void) {}
void sheng_dpu9_backend_probe(void) {}
void sheng_dpu_probe(void) {}
void sheng_display_standby_probe(void) {}
/* sheng_dp_probe is provided by JinghuDp.cpp (XRING O1 USB-C DisplayPort Alt-Mode) */
void sheng_external_display_static_init(void) __asm__("__GLOBAL__sub_I_ShengExternalDisplay.cpp");
void sheng_external_display_static_init(void) {}
IOService *sheng_external_display_allocate(void) { return nullptr; }

// Strong no-op stubs for Adreno/Qualcomm DPU/trace weak_import hooks in NativeLegacyDisplay
void sheng_gpu_note_display_wait(void) {}
void sheng_gpu_pool_probe(void) {}
void sheng_board_clock_probe(void) {}
void sheng_display_standby_notify(bool) {}
void sheng_display_standby_wait_awake(void) {}
int sheng_dpu_vblank_register(void (*)(void *), void *) { return -1; }
void sheng_dpu_vblank_arm(bool) {}
uint64_t sheng_dpu_vblank_last_abs(void) { return 0; }
bool native_adreno_both_rings_fences(uint32_t *, uint32_t *, uint32_t *, uint32_t *) { return false; }
bool native_adreno_fences(uint32_t *, uint32_t *) { return false; }
bool native_adreno_fences_detail(uint32_t *, uint32_t *, uint32_t *) { return false; }
bool native_adreno_surface_fence(uint64_t, uint64_t, uint64_t, void *) { return false; }
void native_adreno_register_display_wake(void (*)(void *), void *) {}
void native_adreno_arm_display_watch(uint32_t, uint32_t, uint32_t, bool) {}
void native_adreno_disarm_display_watch(void) {}
bool native_adreno_ring_done_lockfree(uint32_t[2], uint32_t *) { return false; }
void native_adreno_scanout_released(void) {}
bool native_dpu_ubwc_ready(void) { return false; }
void native_dpu_set_scanout_slot(unsigned, uint64_t) {}
bool native_dpu_query_ubwc_surface(uint64_t, uint32_t *, uint32_t *, uint32_t *, uint32_t *) { return false; }
bool native_dpu_retain_ubwc_companion(uint64_t, uint32_t *, uint32_t *, uint32_t *, uint32_t *) { return false; }
bool native_dpu_ubwc_companion_matches(uint64_t, const IOMemoryDescriptor *, bool) { return false; }
int native_gpu_trace_enabled(void) { return 0; }
void native_gpu_trace_record(uint32_t, uint32_t, const uint64_t *, uint32_t) {}
uint32_t native_ufs_dpu_map(unsigned, const uint64_t *, unsigned) { return 0; }
volatile uint32_t native_ufs_dpu_state = 0;
uint64_t native_legacy_surface_plane_width(OSObject *, uint32_t) { return 0; }
uint64_t native_legacy_surface_plane_height(OSObject *, uint32_t) { return 0; }
uint64_t native_legacy_surface_plane_element(OSObject *, uint32_t) { return 0; }
}
''' + ('''
extern "C" {
uint64_t native_legacy_surface_plane_offset(OSObject *, uint32_t) { return 0; }
uint64_t native_legacy_surface_plane_stride(OSObject *, uint32_t) { return 0; }
uint64_t native_legacy_surface_plane_size(OSObject *, uint32_t) { return 0; }
OSObject *native_legacy_surface_copy_value(OSObject *, const char *, uint32_t *) { return nullptr; }
}
''' if "_native_legacy_surface_plane_offset" not in abi["bindings"] else ""))
    compile_cpp(support, OUT / "LegacyDisplaySupport27.o")

    def object_symbols(raw_bytes):
        img = macho(raw_bytes)
        st_off = next(p for c, p, _ in img["commands"] if c == 2)
        sy_off, sy_cnt, str_off, _ = struct.unpack_from("<4I", raw_bytes, st_off + 8)
        syms = []
        for idx in range(sy_cnt):
            ix, kind, _, _, va = struct.unpack_from("<IBBHQ", raw_bytes, sy_off + idx * 16)
            syms.append((raw_bytes[str_off + ix:raw_bytes.index(b"\0", str_off + ix)].decode(), va, kind))
        return syms

    def object_vtable(raw_bytes, syms, vt_name, nslots):
        img = macho(raw_bytes)
        vt_va = next(va for name, va, _ in syms if name == vt_name)
        emap = {}
        for segment in img["segments"]:
            for sec in segment["sections"]:
                if sec["va"] <= vt_va < sec["va"] + sec["size"]:
                    ro, rc = struct.unpack_from("<2I", raw_bytes, sec["command_offset"] + 56)
                    for idx in range(rc):
                        offset, bits = struct.unpack_from("<2I", raw_bytes, ro + idx * 8)
                        if bits >> 27 & 1 and bits >> 25 & 3 == 3 and bits >> 28 == 11:
                            word = struct.unpack_from("<Q", raw_bytes, sec["fileoff"] + offset)[0]
                            emap[sec["va"] + offset] = (syms[bits & 0xffffff][0], word)
        return [emap.get(vt_va + 16 + idx * 8) for idx in range(nslots)]

    extra_archive_objs = []

    # Build ShengEthernet (en0 IOEthernetController/IOEthernetInterface for IOTimeSyncFamily -> clocksyncd -> WindowServer)
    ETH_OUT = OUT / "ethernet"
    ETH_OUT.mkdir(parents=True, exist_ok=True)
    eth_abi = json.loads((SHENG / f"scripts/net-ether-{BUILD}.json").read_text())
    require(eth_abi["kernelcache_sha256"] == abi["kernelcache_sha256"], "Ethernet fixture of the same collection")
    macsdk = "/opt/unixnu-linux/CommandLineTools/SDKs/MacOSX.sdk"
    ionet = Path("/home/ayyy/jinghu_macos/UniXNU/.cache/IONetworkingFamily-188")
    require((ionet / "IONetworkController.h").is_file(), f"Missing {ionet}/IONetworkController.h")
    ionet_include = ETH_OUT / "include/IOKit"
    ionet_include.mkdir(parents=True, exist_ok=True)
    if not (ionet_include / "network").exists():
        (ionet_include / "network").symlink_to(ionet)
    compile_cpp(SHENG / "package/ShengEthernet.cpp", ETH_OUT / "ShengEthernet.o", (
        "-I", str(ETH_OUT / "include"),
        "-I", str(SHENG / "package"),
        "-idirafter", f"{macsdk}/System/Library/Frameworks/Kernel.framework/Headers",
        f'-DSHENG_ETHERNET_CONTROLLER_SIZE={eth_abi["instance_size"]}',
        f'-DSHENG_ETHERNET_INTERFACE_SIZE={eth_abi["interface_instance_size"]}',
    ))
    eth_raw = (ETH_OUT / "ShengEthernet.o").read_bytes()
    eth_found = object_symbols(eth_raw)
    eth_pure = int(eth_abi["pure_target"], 16)
    eth_bindings = {n: int(v, 16) + slide for n, v in eth_abi["bindings"].items()}
    eth_family = tuple(f"{len(c)}{c}" for c in (
        "IONetworkController", "IOEthernetController", "IONetworkMedium",
        "IONetworkInterface", "IOEthernetInterface", "IOOutputQueue",
    ))
    eth_used = {n for n, _, k in eth_found if k == 1 and any(c in n for c in eth_family)}

    def audit_eth_vtable(cls, base, vslots):
        vt = f"__ZTV{len(cls)}{cls}"
        own = (f"__ZN{len(cls)}{cls}", f"__ZNK{len(cls)}{cls}")
        v_entries = object_vtable(eth_raw, eth_found, vt, len(vslots) + 1)
        require(all(v_entries[:len(vslots)]) and not v_entries[len(vslots)], f"{vt}: exact {len(vslots)} {base} entries")
        override_slot = {}
        for idx, (name, word) in enumerate(v_entries[:len(vslots)]):
            require(word >> 63 and word >> 48 & 1 and word >> 49 & 3 == 0 and (word >> 32) & 0xffff == vslots[idx][1],
                    f"{vt} slot {idx} ({name}) diversity {vslots[idx][1]:#x}")
            if name.startswith(own):
                override_slot[name[len(own[0]) if name.startswith(own[0]) else len(own[1]):]] = idx
            elif any(c in name for c in eth_family):
                require(vslots[idx][0] != eth_pure, f"{vt} slot {idx}: abstract slot implemented")
                require(eth_bindings.setdefault(name, vslots[idx][0] + slide) == vslots[idx][0] + slide,
                        f"{vt} slot {idx} ({name}) original entry")
            else:
                require(idx < BASE, f"{vt} slot {idx} ({name}) within IOService slots")
        for name in sorted(eth_used - set(eth_bindings)):
            tail = next((name[len(q):] for q in (f"__ZN{len(base)}{base}", f"__ZNK{len(base)}{base}") if name.startswith(q)), None)
            if tail in override_slot:
                eth_bindings[name] = vslots[override_slot[tail]][0] + slide
        eth_used.update(e[0] for e in v_entries[:len(vslots)] if not e[0].startswith(own) and any(c in e[0] for c in eth_family))
        return vt

    eth_slots = [(int(t, 16), int(d, 16)) for t, d in eth_abi["slots"]]
    iface_slots = [(int(t, 16), int(d, 16)) for t, d in eth_abi["interface_slots"]]
    eth_vt = audit_eth_vtable("ShengEthernet", "IOEthernetController", eth_slots)
    iface_vt = audit_eth_vtable("ShengWifiInterface", "IOEthernetInterface", iface_slots)
    require(not (eth_used - set(eth_bindings)), f"Unbound Ethernet imports: {sorted(eth_used - set(eth_bindings))}")
    eth_text, eth_addrs = ".text\n.p2align 2\n", ""
    for name in sorted(eth_used):
        va = eth_bindings[name]
        if name.endswith("10gMetaClassE") or name.startswith("__ZTV"):
            eth_addrs += f".globl {name}\n.set {name}, {va:#x}\n"
        else:
            eth_addrs += f".globl {name}.original\n.set {name}.original, {va:#x}\n"
            eth_text += f".globl {name}\n{name}:\n bti c\n b {name}.original\n"
    (ETH_OUT / "eth-bindings.S").write_text(eth_text)
    (ETH_OUT / "eth-addresses.S").write_text(eth_addrs)
    for stem in ("eth-bindings", "eth-addresses"):
        run(["xcrun", "clang", "-target", triple, "-isysroot", sdk, "-c", ETH_OUT / f"{stem}.S", "-o", ETH_OUT / f"{stem}.o"])
    eth_late = ETH_OUT / "ShengEthernet.late.o"
    run([objcopy, "--remove-section=__DATA,__mod_init_func", "--globalize-symbol=__GLOBAL__sub_I_ShengEthernet.cpp",
         ETH_OUT / "ShengEthernet.o", eth_late])
    extra_archive_objs += [eth_late, ETH_OUT / "eth-bindings.o", ETH_OUT / "eth-addresses.o"]
    print(f"Ethernet PASS: {len(eth_used)} bindings, {eth_vt} ({len(eth_slots)} slots), {iface_vt} ({len(iface_slots)} slots)")

    # Build NativeAES + SoftwareAesProbe + FairPlayIdentity (IOAESAccelerator so AppleImage4 finishes matching!)
    AES_OUT = OUT / "software-aes"
    AES_OUT.mkdir(parents=True, exist_ok=True)
    aes_abi = json.loads((SHENG / f"scripts/software-aes-{BUILD}.json").read_text())
    require(aes_abi["kernelcache_sha256"] == abi["kernelcache_sha256"], "AES fixture of the same collection")
    require(int(aes_abi["instance_size"], 16) == 0x120, "IOAESAccelerator instance size")
    compile_cpp(ROOT / "drivers/SoftwareAES/NativeAES.cpp", AES_OUT / "NativeAES.o", ("-DNATIVE_AES_DARWIN26=1",))
    aes_raw = (AES_OUT / "NativeAES.o").read_bytes()
    aes_found = object_symbols(aes_raw)
    aes_slots = [(int(t, 16), int(d, 16)) for t, d in aes_abi["slots"]]
    aes_pure = int(aes_abi["pure_target"], 16)
    aes_bindings = {n: int(v, 16) + slide for n, v in aes_abi["bindings"].items()}
    aes_vt = "__ZTV9NativeAES"
    aes_family = ("19IOCryptoAccelerator", "16IOAESAccelerator")
    aes_entries = object_vtable(aes_raw, aes_found, aes_vt, len(aes_slots) + 1)
    require(all(aes_entries[:len(aes_slots)]) and not aes_entries[len(aes_slots)], f"{aes_vt}: exact {len(aes_slots)} entries")
    aes_own = ("__ZN9NativeAES", "__ZNK9NativeAES")
    for idx, (name, word) in enumerate(aes_entries[:len(aes_slots)]):
        require(word >> 63 and word >> 48 & 1 and word >> 49 & 3 == 0 and (word >> 32) & 0xffff == aes_slots[idx][1],
                f"{aes_vt} slot {idx} ({name}) diversity {aes_slots[idx][1]:#x}")
        if name.startswith(aes_own):
            continue
        if any(c in name for c in aes_family):
            require(aes_slots[idx][0] != aes_pure, f"{aes_vt} slot {idx}: abstract slot")
            require(aes_bindings.setdefault(name, aes_slots[idx][0] + slide) == aes_slots[idx][0] + slide,
                    f"{aes_vt} slot {idx} ({name}) original entry")
        else:
            require(idx < BASE, f"{aes_vt} slot {idx} ({name}) within IOService slots")
    aes_used = {n for n, _, k in aes_found if k == 1 and any(c in n for c in aes_family)}
    require(not (aes_used - set(aes_bindings)), f"Unbound AES imports: {sorted(aes_used - set(aes_bindings))}")
    aes_used |= {e[0] for e in aes_entries[:len(aes_slots)] if not e[0].startswith(aes_own) and any(c in e[0] for c in aes_family)}
    aes_text, aes_addrs = ".text\n.p2align 2\n", ""
    for name in sorted(aes_used):
        va = aes_bindings[name]
        if name.endswith("10gMetaClassE") or name.startswith("__ZTV"):
            aes_addrs += f".globl {name}\n.set {name}, {va:#x}\n"
        else:
            aes_addrs += f".globl {name}.original\n.set {name}.original, {va:#x}\n"
            aes_text += f".globl {name}\n{name}:\n bti c\n b {name}.original\n"
    (AES_OUT / "aes-bindings.S").write_text(aes_text)
    (AES_OUT / "aes-addresses.S").write_text(aes_addrs)
    for stem in ("aes-bindings", "aes-addresses"):
        run(["xcrun", "clang", "-target", triple, "-isysroot", sdk, "-c", AES_OUT / f"{stem}.S", "-o", AES_OUT / f"{stem}.o"])
    aes_late = AES_OUT / "NativeAES.late.o"
    run([objcopy, "--remove-section=__DATA,__mod_init_func", "--globalize-symbol=__GLOBAL__sub_I_NativeAES.cpp",
         AES_OUT / "NativeAES.o", aes_late])
    compile_cpp(SHENG / "package/SoftwareAesProbe.cpp", AES_OUT / "SoftwareAesProbe.o", ("-I", str(SHENG / "package")))
    compile_cpp(SHENG / "package/FairPlayIdentity.cpp", AES_OUT / "FairPlayIdentity.o", ("-I", str(SHENG / "package"), "-I", str(ROOT / "drivers/SoftwareAES")))
    extra_archive_objs += [aes_late, AES_OUT / "aes-bindings.o", AES_OUT / "aes-addresses.o",
                           AES_OUT / "SoftwareAesProbe.o", AES_OUT / "FairPlayIdentity.o"]
    print(f"AES PASS: {len(aes_used)} bindings, {aes_vt} ({len(aes_slots)} slots)")

    # Build NativeHidInput (IOHIDDevice 26C5035r PAC-audited) + HidInputProbe + JinghuGoodixTouch (SPI9 Goodix 7997F)
    HID_OUT = OUT / "hid"
    HID_OUT.mkdir(parents=True, exist_ok=True)
    hid_abi = json.loads((SHENG / f"scripts/hid-device-{BUILD}.json").read_text())
    require(hid_abi["kernelcache_sha256"] == abi["kernelcache_sha256"], "HID fixture of the same collection")
    hid_ref = (ROOT / "refer/IOHIDFamily").resolve()
    hid_inc = HID_OUT / "include"
    import shutil
    for src_dir, rel_dir in ((hid_ref / "IOHIDFamily", "IOKit/hid"),
                             (hid_ref / "IOHIDSystem/IOKit/hidsystem", "IOKit/hidsystem")):
        dst_dir = hid_inc / rel_dir
        dst_dir.mkdir(parents=True, exist_ok=True)
        for h in sorted(src_dir.glob("*.h")):
            if not (dst_dir / h.name).exists():
                shutil.copyfile(h, dst_dir / h.name)
    hid_sdk = "/home/ayyy/jinghu_macos/out/sdk/MacOSX26.1.sdk"
    hid_flags = (
        "-I", str(hid_inc),
        "-I", str(ROOT / "build/storage-abi/include"),
        "-idirafter", f"{hid_sdk}/System/Library/Frameworks/Kernel.framework/Headers",
        "-DNATIVE_HID_SOURCE_API=1",
    )
    compile_cpp(DEVICE / "drivers/DijunPower/NativeHidInput.cpp", HID_OUT / "NativeHidInput.o", hid_flags)
    hid_raw = (HID_OUT / "NativeHidInput.o").read_bytes()
    hid_found = object_symbols(hid_raw)
    hid_slots = [(int(t, 16), int(d, 16)) for t, d in hid_abi["slots"]]
    hid_pure = {idx for idx, (t, _) in enumerate(hid_slots) if t == PURE_TARGET}
    hid_bindings = {n: int(v, 16) + slide for n, v in hid_abi["bindings"].items()}
    hid_by_div = {}
    for idx, (_, d) in enumerate(hid_slots):
        hid_by_div.setdefault(d, []).append(idx)
    hid_vt = "__ZTV14NativeHidInput"
    hid_entries = object_vtable(hid_raw, hid_found, hid_vt, len(hid_slots) + 1)
    require(all(hid_entries[:len(hid_slots)]) and not hid_entries[len(hid_slots)], f"{hid_vt}: exact {len(hid_slots)} IOHIDDevice entries")
    hid_slot_of = {}
    for idx, (name, word) in enumerate(hid_entries[:len(hid_slots)]):
        require(word >> 63 and word >> 48 & 1 and word >> 49 & 3 == 0 and (word >> 32) & 0xffff == hid_slots[idx][1],
                f"{hid_vt} slot {idx} ({name}) diversity {hid_slots[idx][1]:#x}")
        if "11IOHIDDevice" in name:
            require(idx not in hid_pure, f"{hid_vt} slot {idx} ({name}) implements abstract slot")
            require(hid_bindings.setdefault(name, hid_slots[idx][0] + slide) == hid_slots[idx][0] + slide,
                    f"{hid_vt} slot {idx} ({name}) original entry")
            hid_slot_of[name] = idx
        elif not name.startswith(("__ZN14NativeHidInput", "__ZNK14NativeHidInput")):
            require(idx < BASE, f"{hid_vt} slot {idx} ({name}) within IOService slots")
    hid_used = {n for n, _, k in hid_found if k == 1 and "11IOHIDDevice" in n}
    for name in sorted(hid_used - set(hid_bindings)):
        if name in hid_slot_of:
            slot = hid_slot_of[name]
        else:
            matches = hid_by_div.get(discriminator(name[1:]), [])
            require(len(matches) == 1, f"{name}: unique IOHIDDevice slot match (got {matches})")
            slot = matches[0]
        require(slot not in hid_pure, f"{name}: concrete IOHIDDevice slot")
        hid_bindings[name] = hid_slots[slot][0] + slide
    hid_used |= {e[0] for e in hid_entries[:len(hid_slots)] if "11IOHIDDevice" in e[0]}
    hid_text, hid_addrs = ".text\n.p2align 2\n", ""
    for name in sorted(hid_used):
        va = hid_bindings[name]
        if name.endswith("10gMetaClassE") or name.startswith("__ZTV"):
            hid_addrs += f".globl {name}\n.set {name}, {va:#x}\n"
        else:
            hid_addrs += f".globl {name}.original\n.set {name}.original, {va:#x}\n"
            hid_text += f".globl {name}\n{name}:\n bti c\n b {name}.original\n"
    (HID_OUT / "hid-bindings.S").write_text(hid_text)
    (HID_OUT / "hid-addresses.S").write_text(hid_addrs)
    for stem in ("hid-bindings", "hid-addresses"):
        run(["xcrun", "clang", "-target", triple, "-isysroot", sdk, "-c", HID_OUT / f"{stem}.S", "-o", HID_OUT / f"{stem}.o"])
    hid_late = HID_OUT / "NativeHidInput.late.o"
    run([objcopy, "--remove-section=__DATA,__mod_init_func", "--globalize-symbol=__GLOBAL__sub_I_NativeHidInput.cpp",
         HID_OUT / "NativeHidInput.o", hid_late])
    compile_cpp(SHENG / "package/HidInputProbe.cpp", HID_OUT / "HidInputProbe.o", ("-DXNU_TARGET_OS_OSX=1",))
    compile_cpp(DEVICE / "drivers/DijunTouch/DijunSynapticsTouch.cpp", HID_OUT / "DijunSynapticsTouch.o",
                ("-I", str(DEVICE / "drivers/DijunTouch")))
    compile_cpp(DEVICE / "drivers/DijunDisplay/DijunDisplayPerf.cpp", OUT / "DijunDisplayPerf.o",
                ("-I", str(DEVICE / "drivers/DijunDisplay")))
    O1_DP_DIR = Path("/mnt/f/WOA/oss_staging/O1-WoA-Drivers/drivers/dp_altmode")
    O1_DWC3_DIR = Path("/mnt/f/WOA/jinghu_woa/refs/UniXNU-xring-o1-common/drivers/XringDwc3")
    dp_inc = (
        "-I", str(O1_DP_DIR),
        "-I", str(O1_DWC3_DIR),
        "-I", str(DEVICE / "drivers/DijunDisplay"),
        "-DXNU_TARGET_OS_OSX=1",
    )
    compile_cpp(DEVICE / "drivers/DijunDisplay/DijunDp.cpp", OUT / "DijunDp.o", dp_inc)
    compile_c_bsd(DEVICE / "drivers/DijunDisplay/JinghuDpSysctl.c", OUT / "JinghuDpSysctl.o", dp_inc)
    compile_cpp(DEVICE / "drivers/DijunStubs/DijunBoardStubs.cpp", OUT / "DijunBoardStubs.o",
                ("-DXNU_TARGET_OS_OSX=1",))
    extra_archive_objs += [hid_late, HID_OUT / "hid-bindings.o", HID_OUT / "hid-addresses.o",
                           HID_OUT / "HidInputProbe.o", HID_OUT / "DijunSynapticsTouch.o",
                           OUT / "DijunDisplayPerf.o", OUT / "DijunDp.o", OUT / "JinghuDpSysctl.o",
                           OUT / "DijunBoardStubs.o"]
    print(f"HID+TOUCH+DISP+DP PASS: {len(hid_used)} bindings, {hid_vt} ({len(hid_slots)} slots) + DijunSynapticsTouch (S3910P) + DijunDisplayPerf (Single-DSI0) + DijunDp (HL5281+ComboPHY, zero I2C11/GPIO099)")

    # Build MT6639 Wi-Fi 7 + Bluetooth (XringPcie + XringWifiNet + JinghuBtUart + JinghuBtTty + embedded jinghu FW blobs)
    WIFI_OUT = OUT / "wifi"
    WIFI_OUT.mkdir(parents=True, exist_ok=True)
    COMMON = Path("/home/ayyy/jinghu_macos/UniXNU-xring-o1-common")
    O1_WIFI_DIR = Path("/mnt/f/WOA/oss_staging/O1-WoA-Drivers/drivers/wifi_mt6639")
    FW_DIR = Path("/mnt/f/WOA/dijun_macos/firmware/mt6639")
    patch_fw = FW_DIR / "WIFI_MT6639_PATCH_MCU_x12_dx3_1_hdr.bin"
    ram_fw = FW_DIR / "WIFI_RAM_CODE_MT6639_x12_dx3_1.bin"
    bt_fw = FW_DIR / "BT_RAM_CODE_MT6639_x12_dx3_1_hdr.bin"
    require(patch_fw.is_file() and ram_fw.is_file() and bt_fw.is_file(), f"Missing MT6639 Wi-Fi/BT firmware in {FW_DIR}")
    (WIFI_OUT / "WifiFwBlob.S").write_text(
        ".section __TEXT,__const\n.p2align 4\n"
        ".globl _jinghu_mt6639_patch_blob\n_jinghu_mt6639_patch_blob:\n"
        f'.incbin "{patch_fw}"\n'
        "_jinghu_mt6639_patch_end:\n.p2align 2\n"
        ".globl _jinghu_mt6639_patch_size\n_jinghu_mt6639_patch_size:\n"
        ".long _jinghu_mt6639_patch_end - _jinghu_mt6639_patch_blob\n\n"
        ".p2align 4\n"
        ".globl _jinghu_mt6639_ram_blob\n_jinghu_mt6639_ram_blob:\n"
        f'.incbin "{ram_fw}"\n'
        "_jinghu_mt6639_ram_end:\n.p2align 2\n"
        ".globl _jinghu_mt6639_ram_size\n_jinghu_mt6639_ram_size:\n"
        ".long _jinghu_mt6639_ram_end - _jinghu_mt6639_ram_blob\n\n"
        ".p2align 4\n"
        ".globl _jinghu_mt6639_bt_blob\n_jinghu_mt6639_bt_blob:\n"
        f'.incbin "{bt_fw}"\n'
        "_jinghu_mt6639_bt_end:\n.p2align 2\n"
        ".globl _jinghu_mt6639_bt_size\n_jinghu_mt6639_bt_size:\n"
        ".long _jinghu_mt6639_bt_end - _jinghu_mt6639_bt_blob\n"
    )
    run(["xcrun", "clang", "-target", triple, "-isysroot", sdk, "-c", WIFI_OUT / "WifiFwBlob.S", "-o", WIFI_OUT / "WifiFwBlob.o"])
    wifi_inc = (
        "-I", str(DEVICE / "drivers/JinghuWifi"),
        "-I", str(COMMON / "drivers/XringWifi"),
        "-I", str(COMMON / "drivers/XringWifi/wifi"),
        "-I", str(COMMON / "drivers/XringSpi"),
        "-I", str(O1_WIFI_DIR),
        "-DXNU_TARGET_OS_OSX=1",
    )
    bt_inc = (
        "-I", str(DEVICE / "drivers/JinghuBt"),
        "-I", str(COMMON / "drivers/XringBt"),
        "-DXNU_TARGET_OS_OSX=1",
    )
    jinghu_nvram_inc = ("-include", str(DEVICE / "drivers/JinghuWifi/XringMt6639Nvram.h"))
    compile_cpp(DEVICE / "drivers/JinghuWifi/JinghuWifiGlue.cpp", WIFI_OUT / "JinghuWifiGlue.o", wifi_inc)
    compile_cpp(COMMON / "drivers/XringWifi/XringPcie.cpp", WIFI_OUT / "XringPcie.o", wifi_inc + jinghu_nvram_inc)
    compile_cpp(COMMON / "drivers/XringWifi/wifi/XringWifiNet.cpp", WIFI_OUT / "XringWifiNet.o", wifi_inc)
    compile_cpp(DEVICE / "drivers/JinghuBt/JinghuBtUart.cpp", WIFI_OUT / "JinghuBtUart.o", bt_inc)
    compile_c_bsd(DEVICE / "drivers/JinghuBt/JinghuBtTty.c", WIFI_OUT / "JinghuBtTty.o", bt_inc)
    extra_archive_objs += [WIFI_OUT / "WifiFwBlob.o", WIFI_OUT / "JinghuWifiGlue.o",
                           WIFI_OUT / "XringPcie.o", WIFI_OUT / "XringWifiNet.o",
                           WIFI_OUT / "JinghuBtUart.o", WIFI_OUT / "JinghuBtTty.o"]

    # Build XRING O1 VC9000D Hardware Video Decoder + macOS 27.3 VideoToolbox Paravirtualization (H.264 + HEVC 8b/10b 4K)
    VDEC_OUT = OUT / "vdec"
    VDEC_OUT.mkdir(parents=True, exist_ok=True)
    VCODEC_DIR = COMMON / "drivers/XringVcodec"
    IRIS_KERN_DIR = Path("/home/ayyy/jinghu_macos/QcomIris_ref/kernel")
    vdec_inc = (
        "-I", str(VCODEC_DIR),
        "-I", str(IRIS_KERN_DIR),
        "-I", str(DEVICE / "drivers/JinghuVdec"),
        "-DXNU_TARGET_OS_OSX=1",
    )
    compile_cpp(VCODEC_DIR / "XringVcodecHw.cpp", VDEC_OUT / "XringVcodecHw.o", vdec_inc)
    compile_cpp(DEVICE / "drivers/JinghuVdec/JinghuVdecMedia.cpp", VDEC_OUT / "JinghuVdecMedia.o", vdec_inc)
    compile_cpp(IRIS_KERN_DIR / "VtHost.cpp", VDEC_OUT / "VtHost.o", vdec_inc)
    compile_cpp(IRIS_KERN_DIR / "VtParavirt.cpp", VDEC_OUT / "VtParavirt.o", vdec_inc)
    vtpv_late = VDEC_OUT / "VtParavirt.late.o"
    run([objcopy, "--remove-section=__DATA,__mod_init_func", "--globalize-symbol=__GLOBAL__sub_I_VtParavirt.cpp",
         VDEC_OUT / "VtParavirt.o", vtpv_late])
    extra_archive_objs += [VDEC_OUT / "XringVcodecHw.o", VDEC_OUT / "JinghuVdecMedia.o",
                           VDEC_OUT / "VtHost.o", vtpv_late]
    print("VDEC PASS: XringVcodecHw + JinghuVdecMedia + VtHost + VtParavirt.late.o (4K H.264 + HEVC 8b/10b)")
    print(f"WIFI+BT-MT6639 PASS: XringPcie + XringWifiNet + JinghuBtUart + JinghuBtTty + FW ({patch_fw.stat().st_size}+{ram_fw.stat().st_size}+{bt_fw.stat().st_size} B)")

    # Build dijun Physical Buttons (SPMI Ch1) + NPU Stage 3 RO + Single-Cell Battery (bq27z561@I2C20 + SC6601A@I2C6)
    # Note: Tablet-only Pogo/SC9625 excluded; Audio (2x CS35L43, NEVER touch I2C0@0x43 haptic!), Camera, FP stubbed cleanly in DijunBoardStubs.cpp for Boot 1.
    PWR_OUT = OUT / "power"
    PWR_OUT.mkdir(parents=True, exist_ok=True)
    O1_NPU_DIR = Path("/mnt/f/WOA/oss_staging/O1-WoA-Drivers/drivers/npu_hpc")
    pwr_inc = (
        "-I", str(COMMON / "drivers/XringI2c"),
        "-I", str(COMMON / "drivers/XringBattery"),
        "-I", str(COMMON / "drivers/XringPower"),
        "-I", str(DEVICE / "drivers/DijunPower"),
        "-I", str(O1_NPU_DIR),
        "-DXNU_TARGET_OS_OSX=1",
    )
    compile_cpp(COMMON / "drivers/XringI2c/XringI2c.cpp", PWR_OUT / "XringI2c.o", pwr_inc)
    compile_cpp(DEVICE / "drivers/DijunPower/JinghuButtons.cpp", PWR_OUT / "JinghuButtons.o", pwr_inc)
    compile_c_bsd(O1_NPU_DIR / "o1npu_core.c", PWR_OUT / "o1npu_core.o", pwr_inc)
    compile_cpp(DEVICE / "drivers/DijunPower/JinghuNpu.cpp", PWR_OUT / "JinghuNpu.o", pwr_inc)
    compile_cpp(DEVICE / "drivers/DijunPower/DijunFingerprint.cpp", PWR_OUT / "DijunFingerprint.o", pwr_inc)
    compile_c_bsd(DEVICE / "drivers/DijunPower/JinghuFpSysctl.c", PWR_OUT / "JinghuFpSysctl.o", pwr_inc)
    compile_cpp(DEVICE / "drivers/DijunPower/DijunCamera.cpp", PWR_OUT / "DijunCamera.o", pwr_inc)
    compile_cpp(DEVICE / "drivers/DijunPower/DijunSensors.cpp", PWR_OUT / "DijunSensors.o", pwr_inc)
    compile_cpp(DEVICE / "drivers/DijunPower/DijunBattery.cpp", PWR_OUT / "DijunBattery.o", pwr_inc)
    batt_late = PWR_OUT / "DijunBattery.late.o"
    run([objcopy, "--remove-section=__DATA,__mod_init_func", "--globalize-symbol=__GLOBAL__sub_I_DijunBattery.cpp",
         PWR_OUT / "DijunBattery.o", batt_late])
    extra_archive_objs += [PWR_OUT / "XringI2c.o", PWR_OUT / "JinghuButtons.o",
                           PWR_OUT / "o1npu_core.o", PWR_OUT / "JinghuNpu.o",
                           PWR_OUT / "DijunFingerprint.o", PWR_OUT / "JinghuFpSysctl.o",
                           PWR_OUT / "DijunCamera.o", PWR_OUT / "DijunSensors.o", batt_late]
    print("DIJUN POWER+FP+CAM+SENS+NPU PASS: XringI2c + JinghuButtons + JinghuNpu(Full) + DijunFingerprint(HLDO5+MLDO7) + JinghuFpSysctl + DijunCamera(WL28681C1) + DijunSensors(SHUB+LowBat) + DijunBattery(SC8585+NU1652)")

    # Build MinimalAppleACM (in-kernel AppleCredentialManager for macOS 27.3 GUI PasscodeValidated auth)
    ACM_OUT = OUT / "acm"
    ACM_OUT.mkdir(parents=True, exist_ok=True)
    ACM_DIR = DEVICE / "drivers/MinimalAppleACM"
    acm_inc = ("-I", str(ACM_DIR), "-DXNU_TARGET_OS_OSX=1")
    compile_c_bsd(ACM_DIR / "MinimalAppleACMRegistry.c", ACM_OUT / "MinimalAppleACMRegistry.o", acm_inc)
    compile_cpp(ACM_DIR / "MinimalAppleACM.cpp", ACM_OUT / "MinimalAppleACM.o", acm_inc)
    acm_late = ACM_OUT / "MinimalAppleACM.late.o"
    run([objcopy, "--remove-section=__DATA,__mod_init_func", "--globalize-symbol=__GLOBAL__sub_I_MinimalAppleACM.cpp",
         ACM_OUT / "MinimalAppleACM.o", acm_late])
    compile_cpp(ACM_DIR / "MinimalAppleACMProbe.cpp", ACM_OUT / "MinimalAppleACMProbe.o", acm_inc)
    extra_archive_objs += [ACM_OUT / "MinimalAppleACMRegistry.o", acm_late, ACM_OUT / "MinimalAppleACMProbe.o"]
    print("DIJUN ACM PASS: MinimalAppleACMRegistry + MinimalAppleACM.late.o + MinimalAppleACMProbe (acm_fastsim=1 -> mode 3)")

    # Build dijun Dual-Speaker CoreAudio Engine (DijunAudio + ShengAudioService + 5x Stock dijun Halo DSP FW blobs)
    # Uses O1_Drivers/dijun/ready/o1audio_dijun headers read-only; strictly blocks I2C0@0x43 haptic & I2C2@0x75 buckboost2!
    AUD_OUT = OUT / "audio"
    AUD_OUT.mkdir(parents=True, exist_ok=True)
    O1_AUD_DIR = Path("/mnt/f/WOA/O1_Drivers/dijun/ready/o1audio_dijun/source")
    AUD_FW_DIR = Path("/mnt/f/WOA/dijun_macos/firmware/audio")
    aud_fw_blobs = [
        ("dijun_fw_cs35l43_wmfw", "cs35l43-dsp1-spk-prot.wmfw"),
        ("dijun_fw_b_bin",        "B-cs35l43-dsp1-spk-prot.bin"),
        ("dijun_fw_b_delta",      "B-cs35l43-delta-music-spk-prot.bin"),
        ("dijun_fw_t_bin",        "T-cs35l43-dsp1-spk-prot.bin"),
        ("dijun_fw_t_delta",      "T-cs35l43-delta-music-spk-prot.bin"),
    ]
    fw_asm = [".section __DATA_CONST,__const"]
    aud_fw_total = 0
    for sym, fname in aud_fw_blobs:
        fp = AUD_FW_DIR / fname
        require(fp.is_file(), f"Missing dijun audio firmware blob: {fp}")
        aud_fw_total += fp.stat().st_size
        fw_asm += [
            f".globl _{sym}, _{sym}_sz",
            ".p2align 4",
            f"_{sym}:",
            f'.incbin "{fp}"',
            f"_{sym}_end:",
            ".p2align 2",
            f"_{sym}_sz:",
            f".long _{sym}_end - _{sym}",
        ]
    (AUD_OUT / "DijunAudioFwBlob.S").write_text("\n".join(fw_asm) + "\n")
    run(["xcrun", "clang", "-target", triple, "-isysroot", sdk, "-c", AUD_OUT / "DijunAudioFwBlob.S", "-o", AUD_OUT / "DijunAudioFwBlob.o"])
    aud_inc = (
        "-I", str(SHENG / "package"),
        "-I", str(O1_AUD_DIR),
        "-I", str(DEVICE / "drivers/DijunAudio"),
        "-DXNU_TARGET_OS_OSX=1",
    )
    compile_cpp(SHENG / "package/ShengAudioService.cpp", AUD_OUT / "ShengAudioService.o", aud_inc)
    aud_svc_late = AUD_OUT / "ShengAudioService.late.o"
    run([objcopy, "--remove-section=__DATA,__mod_init_func", "--globalize-symbol=__GLOBAL__sub_I_ShengAudioService.cpp",
         AUD_OUT / "ShengAudioService.o", aud_svc_late])
    compile_c_bsd(DEVICE / "drivers/DijunAudio/DijunHaloDsp.c", AUD_OUT / "DijunHaloDsp.o", aud_inc)
    compile_cpp(DEVICE / "drivers/DijunAudio/DijunAudio.cpp", AUD_OUT / "DijunAudio.o", aud_inc)
    extra_archive_objs += [AUD_OUT / "DijunAudioFwBlob.o", aud_svc_late, AUD_OUT / "DijunHaloDsp.o", AUD_OUT / "DijunAudio.o"]
    print(f"DIJUN AUDIO PASS: ShengAudioService + DijunAudio + 5x dijun Halo DSP FW ({aud_fw_total} B, 2xCS35L43 MLDO8 + CS47L92, ZERO 0x43)")

    # Build JinghuUsbXhci (AppleUSBXHCI 26C5035r PAC-audited + slot 335 createIOBuffer non-coherent WC override)
    USB_OUT = OUT / "usb-xhci"
    USB_OUT.mkdir(parents=True, exist_ok=True)
    xhci_abi = json.loads((SHENG / f"scripts/usb-xhci-{BUILD}.json").read_text())
    require(xhci_abi["kernelcache_sha256"] == abi["kernelcache_sha256"], "xHCI fixture of the same collection")
    xhci_slots = [(int(t, 16), int(d, 16)) for t, d in xhci_abi["slots"]]
    xhci_methods = {int(k): dict(v) for k, v in xhci_abi["methods"].items()}
    xhci_names = ({int(k): v for k, v in xhci_abi["macros"].items()} if "macros" in xhci_abi else
                  {188: "XHCI_DESIRED_POWER", 315: "XHCI_READ64", 317: "XHCI_WRITE64"})
    # Synthesize an exact PAC-matching name on AppleUSBXHCI for slot 335 createIOBuffer(uint32_t, uint64_t) -> div 0xcbe1
    want_cib_div = xhci_slots[335][1]
    cib_name = None
    for n in range(4000000):
        cand = f"opaque335_{n}"
        if discriminator(f"_ZN12AppleUSBXHCI{len(cand)}{cand}Ejy") == want_cib_div:
            cib_name = cand
            break
    require(cib_name is not None, "Found PAC-matching name for slot 335 createIOBuffer")
    xhci_methods[335] = {"name": cib_name, "returns": "IOBufferMemoryDescriptor *", "parameters": "uint32_t,uint64_t"}
    xhci_names[335] = "XHCI_CREATE_IO_BUFFER"
    xhci_has_intr_hooks = {"isochronousInterrupt", "ioInterrupt", "ringDoorbell"} <= {m["name"] for m in xhci_methods.values()}
    xhci_header = (
        "// Generated for jinghu macOS 27.3 from usb-xhci-26C5035r.json.\n"
        "#pragma once\n"
        "#include <IOKit/IOService.h>\n"
        "class IOInterruptEventSource;\n"
        "class IOBufferMemoryDescriptor;\n"
    )
    if xhci_has_intr_hooks:
        xhci_header += "#define JINGHU_XHCI_HAS_INTR_HOOKS 1\n"
    for slot_i, macro in sorted(xhci_names.items()):
        xhci_header += f"#define {macro} {xhci_methods[slot_i]['name']}\n"
    xhci_header += f'''class AppleUSBXHCI : public IOService {{
 OSDeclareAbstractStructors(AppleUSBXHCI)
 unsigned char originalPrivate[{xhci_abi['instance_size']}-sizeof(IOService)];
public:
 void free() override;
 bool init(OSDictionary *properties=nullptr) override;
 IOReturn setProperties(OSObject *) override;
 bool didTerminate(IOService *,IOOptionBits,bool *) override;
 void systemWillShutdown(IOOptionBits) override;
 void registerService(IOOptionBits options=0) override;
 bool start(IOService *) override;
 void stop(IOService *) override;
 bool open(IOService *,IOOptionBits options=0,void *arg=nullptr) override;
 void close(IOService *,IOOptionBits options=0) override;
 bool handleOpen(IOService *,IOOptionBits,void *) override;
 void handleClose(IOService *,IOOptionBits) override;
 bool handleIsOpen(const IOService *) const override;
 bool terminate(IOOptionBits options=0) override;
 bool matchPropertyTable(OSDictionary *,SInt32 *) override;
 bool attach(IOService *) override;
 IOWorkLoop *getWorkLoop() const override;
 IOReturn message(UInt32,IOService *,void *arg=nullptr) override;
 void PMstop() override;
 IOReturn setPowerState(unsigned long,IOService *) override;
 unsigned long maxCapabilityForDomainState(IOPMPowerFlags) override;
 unsigned long initialPowerStateForDomainState(IOPMPowerFlags) override;
 IOReturn powerStateWillChangeTo(IOPMPowerFlags,unsigned long,IOService *) override;
 IOReturn powerStateDidChangeTo(IOPMPowerFlags,unsigned long,IOService *) override;
'''
    XHCI_BASE = xhci_abi.get("base_slots", 168)
    for idx in range(XHCI_BASE, len(xhci_slots)):
        m = xhci_methods[idx]
        xhci_header += f" virtual {m['returns']} {m['name']}({m['parameters']});\n"
    xhci_header += f'''}};
static_assert(sizeof(AppleUSBXHCI)=={xhci_abi["instance_size"]},"Original controller instance size");
'''
    (USB_OUT / "OriginalUsbXhciABI.h").write_text(xhci_header)
    compile_cpp(DEVICE / "drivers/DijunUsb/DijunUsbXhci.cpp", USB_OUT / "JinghuUsbXhci.o", ("-I", str(USB_OUT)))
    usb_raw = (USB_OUT / "JinghuUsbXhci.o").read_bytes()
    usb_found = object_symbols(usb_raw)
    xhci_bindings = {n: int(v, 16) + slide for n, v in xhci_abi["bindings"].items()}
    xhci_vt = "__ZTV14JinghuDwc3Xhci"
    xhci_entries = object_vtable(usb_raw, usb_found, xhci_vt, len(xhci_slots) + 1)
    require(all(xhci_entries[:len(xhci_slots)]) and not xhci_entries[len(xhci_slots)], f"{xhci_vt}: exact {len(xhci_slots)} entries")
    for idx, (name, word) in enumerate(xhci_entries[:len(xhci_slots)]):
        require(word >> 63 and word >> 48 & 1 and word >> 49 & 3 == 0 and (word >> 32) & 0xffff == xhci_slots[idx][1],
                f"{xhci_vt} slot {idx} ({name}) diversity {xhci_slots[idx][1]:#x}")
        if "12AppleUSBXHCI" in name:
            require(xhci_bindings.setdefault(name, xhci_slots[idx][0] + slide) == xhci_slots[idx][0] + slide,
                    f"{xhci_vt} slot {idx} ({name}) original entry")
        elif not name.startswith(("__ZN14JinghuDwc3Xhci", "__ZNK14JinghuDwc3Xhci")):
            require(idx < XHCI_BASE, f"{xhci_vt} slot {idx} ({name}) within IOService slots")
    kernel_text = range(*(int(x, 16) for x in xhci_abi["kernel_text"])) if "kernel_text" in xhci_abi else range(0xfffffe000b000000, 1 << 64)
    xhci_io = {idx for idx, (t, _) in enumerate(xhci_slots[:XHCI_BASE]) if t not in kernel_text and idx not in (0, 1, 7)}
    for idx in sorted(xhci_io):
        require("12AppleUSBXHCI" in xhci_entries[idx][0] or "JinghuDwc3Xhci" in xhci_entries[idx][0],
                f"{xhci_vt} slot {idx} ({xhci_entries[idx][0]}) reaches original override")
    xhci_slot_by_div = {d: idx for idx, (_, d) in enumerate(xhci_slots)}
    usb_used = {n for n, _, k in usb_found if k == 1 and "12AppleUSBXHCI" in n}
    for name in sorted(usb_used - set(xhci_bindings)):
        slot = xhci_slot_by_div.get(discriminator(name[1:]))
        require(slot is not None, f"{name}: concrete AppleUSBXHCI slot")
        xhci_bindings[name] = xhci_slots[slot][0] + slide
    usb_used |= {e[0] for e in xhci_entries[:len(xhci_slots)] if "12AppleUSBXHCI" in e[0]}
    usb_text, usb_addrs = ".text\n.p2align 2\n", ""
    for name in sorted(usb_used):
        va = xhci_bindings[name]
        if name.endswith("10gMetaClassE") or name.startswith("__ZTV"):
            usb_addrs += f".globl {name}\n.set {name}, {va:#x}\n"
        else:
            usb_addrs += f".globl {name}.original\n.set {name}.original, {va:#x}\n"
            usb_text += f".globl {name}\n{name}:\n bti c\n b {name}.original\n"
    (USB_OUT / "usb-bindings.S").write_text(usb_text)
    (USB_OUT / "usb-addresses.S").write_text(usb_addrs)
    for stem in ("usb-bindings", "usb-addresses"):
        run(["xcrun", "clang", "-target", triple, "-isysroot", sdk, "-c", USB_OUT / f"{stem}.S", "-o", USB_OUT / f"{stem}.o"])
    usb_late = USB_OUT / "JinghuUsbXhci.late.o"
    run([objcopy, "--remove-section=__DATA,__mod_init_func", "--globalize-symbol=__GLOBAL__sub_I_DijunUsbXhci.cpp",
         USB_OUT / "JinghuUsbXhci.o", usb_late])
    extra_archive_objs += [usb_late, USB_OUT / "usb-bindings.o", USB_OUT / "usb-addresses.o"]
    print(f"USB-XHCI PASS: {len(usb_used)} bindings, {xhci_vt} ({len(xhci_slots)} slots, slot 335={cib_name} div={want_cib_div:#x})")

    # Generate BTI/B stubs + absolute addresses for original 26C5035r IOMobileFramebufferLegacy symbols
    DATA = {"__ZN25IOMobileFramebufferLegacy10gMetaClassE", "__ZTV25IOMobileFramebufferLegacy"}
    text, addresses = ".text\n.p2align 2\n", ""
    for name, va in sorted(bindings.items()):
        if name in DATA:
            addresses += f".globl {name}\n.set {name}, {va:#x}\n"
        else:
            addresses += f".globl {name}.original\n.set {name}.original, {va:#x}\n"
            text += f".globl {name}\n{name}:\n bti c\n b {name}.original\n"
    (OUT / "original-bindings.S").write_text(text)
    (OUT / "original-addresses.S").write_text(addresses)
    run(["xcrun", "clang", "-target", triple, "-isysroot", sdk, "-c", OUT / "original-bindings.S", "-o", OUT / "original-bindings.o"])
    run(["xcrun", "clang", "-target", triple, "-isysroot", sdk, "-c", OUT / "original-addresses.S", "-o", OUT / "original-addresses.o"])

    archive = OUT / "libNativeLegacyDisplay.late.a"
    archive.unlink(missing_ok=True)
    run(["xcrun", "ar", "rcs", archive, late, OUT / "original-bindings.o", OUT / "original-addresses.o",
         OUT / "LegacyDisplayProbe.o", OUT / "LegacyDisplaySupport27.o", gop_late,
         OUT / "KeyStoreProbe.o", keyevents_late, *extra_archive_objs])

    sources = [ROOT / "drivers/GopFramebuffer/NativeLegacyDisplay.cpp",
               ROOT / "drivers/GopFramebuffer/NativeGOPPresenter.cpp",
               ROOT / "drivers/AppleKeyStoreState/NativeKeyStoreEvents.cpp"]
    def rel_name(p):
        try:
            return str(p.relative_to(ROOT))
        except ValueError:
            return str(p)

    (OUT / "build-report.json").write_text(json.dumps(dict(
        page_size=args.pagesize,
        source_sha256={rel_name(p): sha(p) for p in sources},
        generated_abi_sha256=sha(OUT / "OriginalLegacyFramebufferABI.h"),
        kernelcache_sha256=abi["kernelcache_sha256"],
        compiled_object_sha256=sha(obj),
        archive_sha256=sha(archive),
        bindings={n: hex(v) for n, v in bindings.items()},
        virtual_entries=len(slots),
        owned_entries=owned,
        inherited_native_entries=native,
        original_bindings="fixed-collection-addresses",
        original_instructions_modified=False,
    ), indent=2) + "\n")
    print(f"PASS: built {archive} ({archive.stat().st_size} B, {len(slots)} PAC slots, {len(bindings)} bindings)")


if __name__ == "__main__":
    main()
