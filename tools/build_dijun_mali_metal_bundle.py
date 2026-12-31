#!/usr/bin/env python3
"""Cross-compile, link, 16K-sign, and stage NativeMaliMetalV2.bundle for macOS 27.3
(arm64e-apple-macos26.1) on Linux/WSL2, and repack kernel.macho.gpuaddon +
kernel.macho.trustcache for Xiaomi Pad 7 Ultra (jinghu / XRING O1 Immortalis-G925 MC16).

Produces:
  - /home/ayyy/jinghu_macos/out/native-mali-metal-macos27/NativeMaliMetalV2.bundle/
      Contents/Info.plist
      Contents/MacOS/NativeMaliMetalV2  (arm64e MH_BUNDLE, 16 KiB ad-hoc signed)
  - F:\\WOA\\jinghu_macos\\out\\esp_stage\\EFI\\UniXNU\\Payloads\\kernel.macho.gpuaddon
      bootshim/apfs_boot_util
      GPUBundles/NativeMaliMetalV2.bundle/Contents/{Info.plist, MacOS/NativeMaliMetalV2}
      GPUBundles/NativeAdrenoMetal.bundle/Contents/Info.plist (stage-5 marker for kern_exec.c)
  - F:\\WOA\\jinghu_macos\\out\\esp_stage\\EFI\\UniXNU\\Payloads\\kernel.macho.trustcache
      3 official 26C5035r IPSW trustcaches + owner module [apfs_boot_util CDHash, NativeMaliMetalV2 CDHash]
"""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys

NMM_DIR = Path("/home/ayyy/jinghu_macos/NativeMaliMetal")
AIR_DIR = NMM_DIR / "air-to-nir"
COMP_DIR = NMM_DIR / "compiler"
CSF_DIR = NMM_DIR / "csf-mali"
CACHE_DIR = NMM_DIR / "cache"
RT_DIR = NMM_DIR / "runtime"
RUNNER_DIR = NMM_DIR / "runner-ios"
ABI_DIR = Path("/home/ayyy/jinghu_macos/UniXNU-xring-o1-common/drivers/XringMaliCsf")
MM_SRC = Path("/mnt/f/WOA/dijun_macos/UniXNU-dijun/drivers/NativeMaliMetal/NativeMaliMetalV2_macos27.mm")

SDK = Path("/home/ayyy/jinghu_macos/out/sdk/MacOSX26.1.sdk")
MESA_SRC = Path("/home/ayyy/jinghu_macos/out/mesa-src")
MESA_BLD = Path("/home/ayyy/jinghu_macos/out/mesa-macos27-arm64e")
WRAP_DIR = Path("/home/ayyy/jinghu_macos/out/macos27-arm64e-cross")
CC = WRAP_DIR / "cc"
CXX = WRAP_DIR / "cxx"
CLANG = Path("/opt/unixnu-linux/llvm/bin/clang")
TBIN = Path("/opt/unixnu-linux/CommandLineTools/usr/bin")
LD64 = TBIN / "ld"
STRIP = TBIN / "strip"
OTOOL = TBIN / "otool"
NM_BIN = TBIN / "nm"
LLVM_AR = Path("/home/ayyy/llvm20/root/usr/bin/llvm-ar-20")
LLD = Path("/home/ayyy/llvm20/root/usr/bin/ld64.lld-20")

UNIXNU = Path("/home/ayyy/jinghu_macos/UniXNU")
RUNTIME_OUT = Path("/home/ayyy/jinghu_macos/out/runtime")
ESP_PAYLOADS = Path("/mnt/f/WOA/dijun_macos/out/esp_stage/EFI/UniXNU/Payloads")
BUILD_OUT = Path("/home/ayyy/dijun_macos/out/native-mali-metal-macos27")

MH_MAGIC_64 = 0xFEEDFACF
CPU_TYPE_ARM64 = 0x0100000C
CPU_SUBTYPE_ARM64E = 2
MH_BUNDLE = 8

LC_SEGMENT_64 = 0x19
LC_CODE_SIGNATURE = 0x1D
LC_BUILD_VERSION = 0x32

CSMAGIC_EMBEDDED_SIGNATURE = 0xFADE0CC0
CSMAGIC_CODEDIRECTORY = 0xFADE0C02
CSSLOT_CODEDIRECTORY = 0
CS_ADHOC = 0x00000002
CS_HASHTYPE_SHA256 = 2
CS_VERSION_EXECSEG = 0x20400
SIGN_PAGE_SHIFT = 14
SIGN_PAGE_SIZE = 1 << SIGN_PAGE_SHIFT  # 16384 bytes (native macOS 27.3 16K pages)

DATA_EXACT = {
    "_MTLLibraryErrorDomain", "_NSLocalizedDescriptionKey",
    "__DefaultRuneLocale", "__NSConcreteGlobalBlock", "__NSConcreteStackBlock",
    "___CFConstantStringClassReference", "___NSArray0__struct", "___NSDictionary0__struct",
    "___stack_chk_guard", "___stderrp", "___stdoutp",
    "__objc_empty_cache", "__os_log_default",
    "_kCFBooleanFalse", "_kCFPreferencesCurrentApplication",
    "_mach_task_self_",
}


def align_up(v: int, a: int) -> int:
    return (v + a - 1) & ~(a - 1)


def is_data_sym(s: str) -> bool:
    return s in DATA_EXACT or s.startswith(("_OBJC_CLASS_$_", "_OBJC_METACLASS_$_", "__ZTI", "__ZTV"))


def run(cmd: list[str]) -> subprocess.CompletedProcess[str]:
    print("+", " ".join(cmd), flush=True)
    p = subprocess.run(cmd, text=True, capture_output=True)
    if p.returncode != 0:
        if p.stdout:
            print(p.stdout, file=sys.stderr)
        if p.stderr:
            print(p.stderr, file=sys.stderr)
        raise SystemExit(p.returncode)
    return p


def needs_rebuild(src: Path, obj: Path, deps: list[Path]) -> bool:
    if not obj.exists():
        return True
    om = obj.stat().st_mtime
    if src.stat().st_mtime > om:
        return True
    return any(d.exists() and d.stat().st_mtime > om for d in deps)


def load_tbd_symbols(tbd_path: Path, seen: set[str] | None = None, follow_reexports: bool = True):
    if seen is None:
        seen = set()
    if str(tbd_path) in seen or not tbd_path.is_file():
        return set(), None, "1.0.0", "1.0.0"
    seen.add(str(tbd_path))
    txt = tbd_path.read_text(errors="replace")
    m_in = re.search(r"install-name:\s*'?([^'\n]+)'?", txt)
    iname = m_in.group(1).strip() if m_in else None
    m_cv = re.search(r"current-version:\s*([0-9.]+)", txt)
    m_cp = re.search(r"compatibility-version:\s*([0-9.]+)", txt)
    cv = m_cv.group(1) if m_cv else "1.0.0"
    cp = m_cp.group(1) if m_cp else "1.0.0"
    if cp == "0":
        cp = "1.0.0"
    syms: set[str] = set()
    for m in re.finditer(r"objc-classes:\s*\[([^\]]+)\]", txt, re.S):
        for tok in re.findall(r"[^\s,\[\]'\"]+", m.group(1)):
            syms.add(f"_OBJC_CLASS_$_{tok}")
            syms.add(f"_OBJC_METACLASS_$_{tok}")
    for m in re.finditer(r"symbols:\s*\[([^\]]+)\]", txt, re.S):
        for tok in re.findall(r"[^\s,\[\]'\"]+", m.group(1)):
            syms.add(tok)
    if follow_reexports:
        for m in re.finditer(r"reexported-libraries:(.*?)(?=\n[a-z-]+:|\n---|\Z)", txt, re.S):
            for libp in re.findall(r"'(/[^']+)'", m.group(1)):
                cand_tbd = (SDK / libp.lstrip("/")).with_suffix(".tbd")
                if not cand_tbd.is_file() and ".framework/" in libp:
                    fw_root = libp.split(".framework/")[0] + ".framework"
                    cand_tbd = SDK / fw_root.lstrip("/") / f"{Path(fw_root).stem}.tbd"
                if cand_tbd.is_file():
                    sub_syms, _, _, _ = load_tbd_symbols(cand_tbd, seen, True)
                    syms |= sub_syms
    return syms, iname, cv, cp


def sign_macho_bundle_16k_adhoc(raw_bytes: bytes, ident: str) -> tuple[bytes, bytes]:
    buf = bytearray(raw_bytes)
    magic, cputype, cpusubtype, filetype, ncmds, sizeofcmds, flags, reserved = struct.unpack_from("<8I", buf, 0)
    assert magic == MH_MAGIC_64 and cputype == CPU_TYPE_ARM64 and (cpusubtype & 0xFFFFFF) == CPU_SUBTYPE_ARM64E
    assert filetype == MH_BUNDLE, f"Expected MH_BUNDLE (8), got {filetype}"

    cmds = []
    off = 32
    text_seg = None
    linkedit_idx = None
    first_section_off = len(buf)
    old_sig_off = None
    for _ in range(ncmds):
        cmd, cmdsize = struct.unpack_from("<2I", buf, off)
        payload = bytes(buf[off:off + cmdsize])
        if cmd == LC_SEGMENT_64:
            segname = payload[8:24].split(b"\0", 1)[0].decode("ascii", errors="replace")
            vmaddr, vmsize, fileoff, filesize = struct.unpack_from("<4Q", payload, 24)
            nsects = struct.unpack_from("<I", payload, 64)[0]
            if segname == "__TEXT":
                text_seg = (vmaddr, vmsize, fileoff, filesize)
                for s in range(nsects):
                    sec_off = struct.unpack_from("<I", payload, 72 + s * 80 + 48)[0]
                    if sec_off and sec_off < first_section_off:
                        first_section_off = sec_off
            elif segname == "__LINKEDIT":
                linkedit_idx = len(cmds)
        elif cmd == LC_CODE_SIGNATURE:
            old_sig_off, _ = struct.unpack_from("<2I", payload, 8)
            off += cmdsize
            continue
        cmds.append((cmd, payload))
        off += cmdsize

    assert text_seg is not None and linkedit_idx is not None
    if old_sig_off is not None and old_sig_off < len(buf):
        del buf[old_sig_off:]

    sig_cmd_idx = len(cmds)
    cmds.append((LC_CODE_SIGNATURE, struct.pack("<4I", LC_CODE_SIGNATURE, 16, 0, 0)))

    new_sizeofcmds = sum(len(p) for _, p in cmds)
    assert 32 + new_sizeofcmds <= first_section_off, (
        f"Load commands ({32 + new_sizeofcmds}) overflow first section ({first_section_off})"
    )

    code_limit = align_up(len(buf), 16)
    if len(buf) < code_limit:
        buf.extend(b"\0" * (code_limit - len(buf)))

    ident_bytes = ident.encode("ascii") + b"\0"
    cd_header_len = 88
    ident_offset = cd_header_len
    hash_offset = align_up(ident_offset + len(ident_bytes), 16)
    n_code_slots = (code_limit + SIGN_PAGE_SIZE - 1) // SIGN_PAGE_SIZE
    cd_length = hash_offset + n_code_slots * 32
    superblob_len = 12 + 8 + cd_length

    le_raw = bytearray(cmds[linkedit_idx][1])
    le_vmaddr, _, le_fileoff, _ = struct.unpack_from("<4Q", le_raw, 24)
    new_le_filesize = (code_limit + superblob_len) - le_fileoff
    new_le_vmsize = align_up(new_le_filesize, SIGN_PAGE_SIZE)
    struct.pack_into("<4Q", le_raw, 24, le_vmaddr, new_le_vmsize, le_fileoff, new_le_filesize)
    cmds[linkedit_idx] = (LC_SEGMENT_64, bytes(le_raw))
    cmds[sig_cmd_idx] = (LC_CODE_SIGNATURE, struct.pack("<4I", LC_CODE_SIGNATURE, 16, code_limit, superblob_len))

    struct.pack_into("<8I", buf, 0, magic, cputype, cpusubtype, filetype, len(cmds), new_sizeofcmds, flags, reserved)
    cursor = 32
    for _, payload in cmds:
        buf[cursor:cursor + len(payload)] = payload
        cursor += len(payload)
    if cursor < 32 + sizeofcmds:
        buf[cursor:32 + sizeofcmds] = b"\0" * (32 + sizeofcmds - cursor)

    page_hashes = bytearray()
    for page_off in range(0, code_limit, SIGN_PAGE_SIZE):
        chunk = bytes(buf[page_off:min(page_off + SIGN_PAGE_SIZE, code_limit)])
        page_hashes.extend(hashlib.sha256(chunk).digest())

    text_fileoff, text_filesize = text_seg[2], text_seg[3]
    cd_header = struct.pack(
        ">9I4B4IQ3Q",
        CSMAGIC_CODEDIRECTORY, cd_length, CS_VERSION_EXECSEG, CS_ADHOC,
        hash_offset, ident_offset, 0, n_code_slots, code_limit,
        32, CS_HASHTYPE_SHA256, 0, SIGN_PAGE_SHIFT, 0, 0, 0, 0, 0,
        text_fileoff, text_filesize, 0,  # execseg_flags = 0 for MH_BUNDLE
    )
    cd_blob = cd_header + ident_bytes + b"\0" * (hash_offset - (ident_offset + len(ident_bytes))) + bytes(page_hashes)
    superblob = struct.pack(">5I", CSMAGIC_EMBEDDED_SIGNATURE, superblob_len, 1, CSSLOT_CODEDIRECTORY, 20) + cd_blob
    final_bytes = bytes(buf) + superblob
    cdhash = hashlib.sha256(cd_blob).digest()[:20]

    for idx in range(n_code_slots):
        p0 = idx * SIGN_PAGE_SIZE
        p1 = min(p0 + SIGN_PAGE_SIZE, code_limit)
        assert hashlib.sha256(final_bytes[p0:p1]).digest() == cd_blob[hash_offset + idx * 32:hash_offset + (idx + 1) * 32]
    return final_bytes, cdhash


def build_tbd_stubs(objs: list[Path], mesa_libs: list[Path]) -> list[Path]:
    stub_dir = BUILD_OUT / "tbd_stubs"
    stub_dir.mkdir(parents=True, exist_ok=True)

    r = subprocess.run(
        [str(LD64), "-arch", "arm64e", "-platform_version", "macos", "26.1", "26.1",
         "-bundle", "-dead_strip", "-o", "/tmp/nmm_dry.bundle",
         *[str(o) for o in objs], *[str(a) for a in mesa_libs]],
        capture_output=True, text=True,
    )
    undef = sorted({
        l.split('"')[1] for l in r.stderr.splitlines()
        if l.startswith('  "') and '", referenced from:' in l
    })
    assert undef, f"Expected undefined system symbols from dry link; stderr:\n{r.stderr[:1000]}"

    # Direct-first order: CoreFoundation, libobjc.A, libc++abi BEFORE Foundation & libc++.1
    # so every imported symbol binds directly to its defining Apple library (no reliance on re-exports).
    tbd_specs = [
        ("Metal", SDK / "System/Library/Frameworks/Metal.framework/Metal.tbd", False),
        ("IOSurface", SDK / "System/Library/Frameworks/IOSurface.framework/IOSurface.tbd", False),
        ("CoreFoundation", SDK / "System/Library/Frameworks/CoreFoundation.framework/CoreFoundation.tbd", False),
        ("libobjc.A", SDK / "usr/lib/libobjc.A.tbd", False),
        ("Foundation", SDK / "System/Library/Frameworks/Foundation.framework/Foundation.tbd", False),
        ("libc++abi", SDK / "usr/lib/libc++abi.tbd", False),
        ("libc++.1", SDK / "usr/lib/libc++.1.tbd", False),
        ("libSystem.B", SDK / "usr/lib/libSystem.B.tbd", True),
    ]
    tbd_info = {name: load_tbd_symbols(tp, follow_reexports=fr) for name, tp, fr in tbd_specs}

    assigned: dict[str, list[str]] = {name: [] for name, _, _ in tbd_specs}
    for s in undef:
        for name, _, _ in tbd_specs:
            if s in tbd_info[name][0]:
                assigned[name].append(s)
                break
        else:
            raise RuntimeError(f"Unmapped external symbol not in MacOSX26.1.sdk TBDs: {s}")

    stub_dylibs: list[Path] = []
    for name, _, _ in tbd_specs:
        syms = assigned[name]
        if not syms:
            continue
        _, iname, cv, cp = tbd_info[name]
        asm_lines: list[str] = []
        text_syms = [s for s in syms if not is_data_sym(s)]
        data_syms = [s for s in syms if is_data_sym(s)]
        if text_syms:
            asm_lines.append(".section __TEXT,__text,regular,pure_instructions")
            for s in text_syms:
                asm_lines.append(f'.p2align 2\n.globl "{s}"\n"{s}":\n\tret')
        if data_syms:
            asm_lines.append(".section __DATA,__data")
            asm_lines.append(".p2align 3")
            for s in data_syms:
                asm_lines.append(f'.globl "{s}"\n"{s}":\n\t.quad 0')
        asm_p = stub_dir / f"{name}.S"
        obj_p = stub_dir / f"{name}.o"
        dy_p = stub_dir / f"libstub_{name}.dylib"
        asm_p.write_text("\n".join(asm_lines) + "\n")
        run([str(CLANG), "-target", "arm64e-apple-macos26.1", "-c", str(asm_p), "-o", str(obj_p)])
        run([
            str(LLD), "-arch", "arm64e", "-platform_version", "macos", "26.1", "26.1",
            "-dylib", "-install_name", iname,
            "-current_version", cv, "-compatibility_version", cp,
            str(obj_p), "-o", str(dy_p),
        ])
        # lld emits arm64 (subtype=0); mark stub dylib header as arm64e (subtype=2) for ld64-956.6
        raw = bytearray(dy_p.read_bytes())
        struct.pack_into("<I", raw, 8, CPU_SUBTYPE_ARM64E)
        dy_p.write_bytes(raw)
        stub_dylibs.append(dy_p)
        print(f"  stub {dy_p.name}: {len(text_syms)} text, {len(data_syms)} data -> {iname}")
    return stub_dylibs


def main() -> int:
    for p in (AIR_DIR, MESA_SRC, MESA_BLD, CC, CXX, ABI_DIR, MM_SRC, SDK, LD64, LLVM_AR, LLD):
        if not p.exists():
            print(f"ERROR: missing prerequisite: {p}", file=sys.stderr)
            return 2

    BUILD_OUT.mkdir(parents=True, exist_ok=True)
    jinghu_bld = Path("/home/ayyy/jinghu_macos/out/native-mali-metal-macos27")
    BUILD_OUT.mkdir(parents=True, exist_ok=True)
    for sub in ("obj_arm64e", "mesa_darwin_libs"):
        sdir = jinghu_bld / sub
        ddir = BUILD_OUT / sub
        if sdir.is_dir() and not ddir.exists():
            shutil.copytree(sdir, ddir)
            mm_stale = ddir / "NativeMaliMetalV2_macos27.o"
            if mm_stale.exists():
                mm_stale.unlink()
    obj_dir = BUILD_OUT / "obj_arm64e"
    obj_dir.mkdir(parents=True, exist_ok=True)
    gen_dir = BUILD_OUT / "gen"
    gen_dir.mkdir(parents=True, exist_ok=True)

    staged_air = gen_dir / "air_to_nir.cpp"
    src_air = AIR_DIR / "src/air_to_nir.cpp"
    if not staged_air.exists() or src_air.stat().st_mtime > staged_air.stat().st_mtime:
        shutil.copy2(src_air, staged_air)
    sys.path.insert(0, str(COMP_DIR / "tools"))
    from stage_bitcode_reader import stage_bitcode_reader
    staged_bc = stage_bitcode_reader(AIR_DIR / "src/bitcode_reader.cpp", gen_dir)

    mesa_inc = [
        "-isystem", str(MESA_BLD / "include"),
        "-isystem", str(MESA_SRC / "include"),
        "-isystem", str(MESA_SRC / "include/drm-uapi"),
        "-isystem", str(MESA_BLD / "src"),
        "-isystem", str(MESA_SRC / "src"),
        "-isystem", str(MESA_BLD / "src/compiler"),
        "-isystem", str(MESA_SRC / "src/compiler"),
        "-isystem", str(MESA_BLD / "src/compiler/nir"),
        "-isystem", str(MESA_SRC / "src/compiler/nir"),
        "-isystem", str(MESA_BLD / "src/panfrost"),
        "-isystem", str(MESA_SRC / "src/panfrost"),
        "-isystem", str(MESA_BLD / "src/panfrost/lib"),
        "-isystem", str(MESA_SRC / "src/panfrost/lib"),
        "-isystem", str(MESA_BLD / "src/panfrost/genxml"),
        "-isystem", str(MESA_SRC / "src/panfrost/genxml"),
        "-isystem", str(MESA_BLD / "src/panfrost/compiler"),
        "-isystem", str(MESA_SRC / "src/panfrost/compiler"),
        "-isystem", str(MESA_BLD / "src/panfrost/compiler/bifrost"),
        "-isystem", str(MESA_SRC / "src/panfrost/compiler/bifrost"),
        "-isystem", str(MESA_BLD / "src/panfrost/model"),
        "-isystem", str(MESA_SRC / "src/panfrost/model"),
        "-isystem", str(MESA_BLD / "src/util"),
        "-isystem", str(MESA_BLD / "src/util/format"),
    ]
    common_defs = [
        "-D_DARWIN_C_SOURCE", "-DNM_AIR_HAS_MESA=1", "-DNDEBUG", "-DMESA_DEBUG=0",
        "-DUTIL_ARCH_LITTLE_ENDIAN=1", "-DUTIL_ARCH_BIG_ENDIAN=0",
        "-DHAVE_TIMESPEC_GET=1", "-DHAVE_PTHREAD=1", "-DHAVE_STRUCT_TIMESPEC=1",
        "-DHAVE_FUNC_ATTRIBUTE_PACKED=1", "-DHAVE_FUNC_ATTRIBUTE_UNUSED=1",
        "-D__STDC_CONSTANT_MACROS", "-D__STDC_FORMAT_MACROS", "-D__STDC_LIMIT_MACROS",
    ]
    inc_flags = [
        f"-I{COMP_DIR / 'src/shim_inc'}",
        f"-I{COMP_DIR / 'include'}",
        f"-I{CSF_DIR / 'include'}",
        f"-I{CACHE_DIR / 'include'}",
        f"-I{RT_DIR / 'include'}",
        f"-I{RUNNER_DIR / 'include'}",
        f"-I{ABI_DIR}",
        f"-I{AIR_DIR / 'include'}",
    ]

    objs: list[Path] = []
    for name, src in [
        ("bitcode_reader", staged_bc),
        ("air_metadata", AIR_DIR / "src/air_metadata.cpp"),
        ("mtlb_parser", AIR_DIR / "src/mtlb_parser.cpp"),
        ("air_to_nir", staged_air),
    ]:
        obj = obj_dir / f"{name}.o"
        if needs_rebuild(src, obj, [COMP_DIR / "src/shim_inc/air_to_nir_internal.hpp"]):
            run([str(CXX), "-std=c++20", "-O2", "-fPIC", "-Wno-unused-parameter",
                 "-Wno-missing-field-initializers", "-Wno-deprecated-declarations",
                 *common_defs, *inc_flags, *mesa_inc, "-c", str(src), "-o", str(obj)])
        objs.append(obj)

    p1_orig = COMP_DIR / "src/mali_valhall_pipeline.cpp"
    p1_src = gen_dir / "mali_valhall_pipeline.cpp"
    p1_txt = p1_orig.read_text().replace(
        "pan_varying_collect_formats(&varying_layout, nir, arch, false);",
        "pan_varying_collect_formats(&varying_layout, nir, arch);",
    )
    # Skip wasted double-compile on massive uber-shaders (e.g. QuartzCore fixed_frag_* with
    # fc_generic=1) that always exceed 126 FAU words when promote_immediates=true.
    p1_txt = p1_txt.replace(
        "nir_shader *nir_retry = pan_inputs.fau.promote_immediates ? nir_shader_clone(nullptr, nir) : nullptr;",
        "if (pan_inputs.fau.promote_immediates) {\n"
        "        nir_function_impl *ep_impl = nir_shader_get_entrypoint(nir);\n"
        "        if (ep_impl && ep_impl->num_blocks > 128u) {\n"
        "            pan_inputs.fau.promote_immediates = false;\n"
        "        }\n"
        "    }\n"
        "    nir_shader *nir_retry = pan_inputs.fau.promote_immediates ? nir_shader_clone(nullptr, nir) : nullptr;",
        1,
    )
    if not p1_src.exists() or p1_src.read_text() != p1_txt:
        p1_src.write_text(p1_txt)
    p1_obj = obj_dir / "mali_valhall_pipeline.o"
    if needs_rebuild(p1_src, p1_obj, [COMP_DIR / "include/nm_mali_compiler.h"]):
        run([str(CXX), "-std=c++20", "-O2", "-fPIC", "-Wall", "-Wextra",
             "-Wno-deprecated-declarations", *common_defs, *inc_flags, *mesa_inc,
             "-c", str(p1_src), "-o", str(p1_obj)])
    objs.append(p1_obj)

    csf_src = CSF_DIR / "src/csf_mali_v13.c"
    csf_obj = obj_dir / "csf_mali_v13.o"
    if needs_rebuild(csf_src, csf_obj, [CSF_DIR / "include/nm_mali_csf.h"]):
        run([str(CC), "-std=gnu11", "-DPAN_ARCH=13", "-O2", "-fPIC", "-Wall", "-Wextra",
             "-Wno-unused-function", "-Wno-deprecated-declarations",
             *common_defs, f"-I{CSF_DIR / 'include'}", *mesa_inc,
             "-c", str(csf_src), "-o", str(csf_obj)])
    objs.append(csf_obj)

    cache_src = CACHE_DIR / "src/nm_valhall_cache.cpp"
    cache_obj = obj_dir / "nm_valhall_cache.o"
    if needs_rebuild(cache_src, cache_obj, [CACHE_DIR / "include/nm_valhall_cache.hpp"]):
        run([str(CXX), "-std=c++20", "-O2", "-fPIC", "-Wall", "-Wextra",
             "-Wno-deprecated-declarations", *common_defs, *inc_flags, *mesa_inc,
             "-c", str(cache_src), "-o", str(cache_obj)])
    objs.append(cache_obj)

    rt_src = RT_DIR / "src/nm_mali_runtime.cpp"
    rt_obj = obj_dir / "nm_mali_runtime.o"
    rt_deps = [
        RT_DIR / "include/nm_mali_runtime.hpp",
        CSF_DIR / "include/nm_mali_csf.h",
        CSF_DIR / "include/nm_mali_csf_bridge.hpp",
        CSF_DIR / "include/nm_mali_blit_kernels.hpp",
        CACHE_DIR / "include/nm_valhall_cache.hpp",
    ]
    if needs_rebuild(rt_src, rt_obj, rt_deps):
        run([str(CXX), "-std=c++20", "-O2", "-fPIC", "-Wall", "-Wextra",
             "-Wno-deprecated-declarations", *common_defs, *inc_flags, *mesa_inc,
             "-c", str(rt_src), "-o", str(rt_obj)])
    objs.append(rt_obj)

    mm_obj = obj_dir / "NativeMaliMetalV2_macos27.o"
    mm_deps = rt_deps + [
        RT_DIR / "include/nm_mali_xring_backend.hpp",
        RUNNER_DIR / "include/xring_mali_transport.hpp",
        ABI_DIR / "XringMaliCsfABI.h",
    ]
    if needs_rebuild(MM_SRC, mm_obj, mm_deps):
        run([str(CXX), "-ObjC++", "-std=c++20", "-fobjc-arc", "-O2", "-fPIC",
             "-Wall", "-Wextra", "-Wno-deprecated-declarations",
             *common_defs, *inc_flags, *mesa_inc,
             "-c", str(MM_SRC), "-o", str(mm_obj)])
    objs.append(mm_obj)

    mesa_libs_raw = [
        MESA_BLD / "src/panfrost/lib/libpan-arch-v13.a",
        MESA_BLD / "src/panfrost/lib/libpan-format-v13.a",
        MESA_BLD / "src/panfrost/lib/libpanfrost_lib.a",
        MESA_BLD / "src/panfrost/compiler/libpanfrost_compiler.a",
        MESA_BLD / "src/panfrost/compiler/bifrost/libpanfrost_bifrost.a",
        MESA_BLD / "src/panfrost/compiler/bifrost/libpanfrost_bifrost_disasm.a",
        MESA_BLD / "src/panfrost/compiler/bifrost/valhall/libpanfrost_valhall_disasm.a",
        MESA_BLD / "src/panfrost/compiler/midgard/libpanfrost_midgard.a",
        MESA_BLD / "src/panfrost/compiler/midgard/libpanfrost_midgard_disasm.a",
        MESA_BLD / "src/panfrost/model/libpanfrost_model_lib.a",
        MESA_BLD / "src/compiler/nir/libnir.a",
        MESA_BLD / "src/compiler/libcompiler.a",
        MESA_BLD / "src/util/libmesa_util.a",
        MESA_BLD / "src/util/libmesa_util_simd.a",
        MESA_BLD / "src/util/blake3/libblake3.a",
        MESA_BLD / "src/c11/impl/libmesa_util_c11.a",
    ]
    repack_dir = BUILD_OUT / "mesa_darwin_libs"
    repack_dir.mkdir(parents=True, exist_ok=True)
    mesa_libs: list[Path] = []
    for a in mesa_libs_raw:
        if not a.is_file():
            continue
        pdir = Path(str(a) + ".p")
        o_files = sorted(pdir.rglob("*.o")) if pdir.is_dir() else []
        if not o_files:
            mesa_libs.append(a)
            continue
        dst_a = repack_dir / a.name
        latest_o = max(o.stat().st_mtime for o in o_files)
        if not dst_a.exists() or dst_a.stat().st_mtime < latest_o:
            if dst_a.exists():
                dst_a.unlink()
            run([str(LLVM_AR), "--format=darwin", "rcs", str(dst_a), *[str(o) for o in o_files]])
        mesa_libs.append(dst_a)

    stub_dylibs = build_tbd_stubs(objs, mesa_libs)

    # Standard macOS CFBundle layout
    gpu_bundles_stage = BUILD_OUT / "GPUBundles_stage"
    if gpu_bundles_stage.exists():
        shutil.rmtree(gpu_bundles_stage)
    bundle_dir = gpu_bundles_stage / "NativeMaliMetalV2.bundle"
    contents_dir = bundle_dir / "Contents"
    macos_dir = contents_dir / "MacOS"
    macos_dir.mkdir(parents=True, exist_ok=True)
    unsigned_bin = BUILD_OUT / "NativeMaliMetalV2.unsigned"
    out_bin = macos_dir / "NativeMaliMetalV2"

    (contents_dir / "Info.plist").write_text("""<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
\t<key>CFBundleDevelopmentRegion</key>
\t<string>en</string>
\t<key>CFBundleExecutable</key>
\t<string>NativeMaliMetalV2</string>
\t<key>CFBundleIdentifier</key>
\t<string>org.unixnu.NativeMaliMetalV2</string>
\t<key>CFBundleInfoDictionaryVersion</key>
\t<string>6.0</string>
\t<key>CFBundleName</key>
\t<string>NativeMaliMetalV2</string>
\t<key>CFBundlePackageType</key>
\t<string>BNDL</string>
\t<key>CFBundleShortVersionString</key>
\t<string>2.0</string>
\t<key>CFBundleVersion</key>
\t<string>1</string>
\t<key>LSMinimumSystemVersion</key>
\t<string>26.1</string>
\t<key>NSPrincipalClass</key>
\t<string>NativeMaliMetalV2Device</string>
\t<key>CFBundlePrincipalClass</key>
\t<string>NativeMaliMetalV2Device</string>
</dict>
</plist>
""", encoding="utf-8")

    # Stage-5 marker for XNU kern_exec.c:9918 so gpu-bundle-system=1 union mount
    # (/Library/GPUBundles -> /System/Library/Extensions) and UID-88 shader cache activate cleanly.
    marker_dir = gpu_bundles_stage / "NativeAdrenoMetal.bundle/Contents"
    marker_dir.mkdir(parents=True, exist_ok=True)
    (marker_dir / "Info.plist").write_text("""<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
\t<key>CFBundleIdentifier</key>
\t<string>org.unixnu.jinghu.gpubundles-marker</string>
\t<key>CFBundlePackageType</key>
\t<string>BNDL</string>
</dict>
</plist>
""", encoding="utf-8")

    # Link with Apple ld64-956.6 (native arm64e PAC + LC_DYLD_CHAINED_FIXUPS)
    run([
        str(LD64), "-arch", "arm64e", "-platform_version", "macos", "26.1", "26.1",
        "-bundle", "-dead_strip", "-no_adhoc_codesign",
        "-o", str(unsigned_bin),
        *[str(o) for o in objs],
        *[str(a) for a in mesa_libs],
        *[str(d) for d in stub_dylibs],
    ])
    run([str(STRIP), "-x", str(unsigned_bin)])

    # 16 KiB-paged ad-hoc Mach-O code signature (CS_ADHOC, page_shift=14, execseg_flags=0)
    signed_bytes, mali_cdhash = sign_macho_bundle_16k_adhoc(
        unsigned_bin.read_bytes(), "org.unixnu.NativeMaliMetalV2"
    )
    out_bin.write_bytes(signed_bytes)
    os.chmod(out_bin, 0o755)

    hdr_out = run([str(OTOOL), "-hv", str(out_bin)]).stdout
    dylibs_out = run([str(OTOOL), "-L", str(out_bin)]).stdout
    exports_out = run([str(NM_BIN), "-gU", str(out_bin)]).stdout
    assert "BUNDLE" in hdr_out and "ARM64" in hdr_out and " E " in hdr_out, f"Not arm64e MH_BUNDLE:\n{hdr_out}"
    assert "_OBJC_CLASS_$_NativeMaliMetalV2Device" in exports_out, "Missing NativeMaliMetalV2Device"
    for bad in ("vulkan", "molten", "llvm", "rustc", "freedreno"):
        assert bad not in dylibs_out.lower(), f"Forbidden dylib dependency {bad}:\n{dylibs_out}"

    # Repack NGPUADD2 kernel.macho.gpuaddon (bootshim/apfs_boot_util + GPUBundles/* + preserved runtime overlays)
    bootshim_dir = RUNTIME_OUT / "boot-shims-work/bootshim"
    boot_shim_report = json.loads((RUNTIME_OUT / "boot-shim-report.json").read_text())
    apfs_cdhash = boot_shim_report["apfs_boot_util_cdhash"]
    assert (bootshim_dir / "apfs_boot_util").is_file(), f"Missing {bootshim_dir / 'apfs_boot_util'}"

    def _extract_macho_cdhash_hex(bin_path: Path) -> str:
        raw = bin_path.read_bytes()
        ncmds = struct.unpack_from("<I", raw, 16)[0]
        off = 32
        for _ in range(ncmds):
            cmd, sz = struct.unpack_from("<2I", raw, off)
            if cmd == LC_CODE_SIGNATURE:
                doff, dsz = struct.unpack_from("<2I", raw, off + 8)
                sb = raw[doff:doff + dsz]
                magic, _, count = struct.unpack_from(">3I", sb, 0)
                assert magic == CSMAGIC_EMBEDDED_SIGNATURE, f"Bad CS magic in {bin_path}"
                for i in range(count):
                    stype, soff = struct.unpack_from(">2I", sb, 12 + i * 8)
                    if stype == CSSLOT_CODEDIRECTORY:
                        _, bl = struct.unpack_from(">2I", sb, soff)
                        return hashlib.sha256(sb[soff:soff + bl]).digest()[:20].hex()
            off += sz
        raise RuntimeError(f"No LC_CODE_SIGNATURE CodeDirectory in {bin_path}")

    empty_addon = BUILD_OUT / "empty.bin"
    empty_addon.write_bytes(b"NGPUADD2" + struct.pack("<IIQ", 0, 0, 24))
    addon_out = BUILD_OUT / "dijun-macos27-gpu.addon"
    addon_pairs: list[str] = [
        "bootshim", str(bootshim_dir),
        "GPUBundles", str(gpu_bundles_stage),
    ]
    trust_cdhashes: list[str] = [apfs_cdhash, mali_cdhash.hex()]

    absentd_bin = RUNTIME_OUT / "absentd-work/bin/unixnu-absentd"
    if absentd_bin.is_file():
        addon_pairs.extend(["bin", str(absentd_bin.parent)])
        trust_cdhashes.append(_extract_macho_cdhash_hex(absentd_bin))

    bt_work = RUNTIME_OUT / "bt-work"
    for rel_dir in ("sbin", "lib", "Library"):
        d = bt_work / rel_dir
        if d.is_dir():
            addon_pairs.extend([rel_dir, str(d)])
    for rel_bin in (
        "sbin/BlueTool",
        "lib/QcaBTType0.dylib",
        "sbin/bluetoothd",
        "Library/Audio/Plug-Ins/HAL/ShengAudio.driver/Contents/MacOS/ShengAudio",
    ):
        bp = bt_work / rel_bin
        if bp.is_file():
            trust_cdhashes.append(_extract_macho_cdhash_hex(bp))

    # Deduplicate while preserving order
    seen_cd: set[str] = set()
    uniq_cdhashes = [h for h in trust_cdhashes if not (h in seen_cd or seen_cd.add(h))]

    run([
        "python3", str(UNIXNU / "scripts/addon-add-dir.py"),
        str(empty_addon), str(addon_out),
        *addon_pairs,
    ])

    # Rebuild 4-module TrustCache (3 official 26C5035r IPSW modules + owner module with ALL preserved CDHashes)
    base_tc = Path("/mnt/f/WOA/jinghu_macos/out/esp_stage/EFI/UniXNU/Payloads/kernel.macho.trustcache")
    owner_bundle = BUILD_OUT / "dijun-owner-trust-gpu.bundle"
    run([
        "python3", "/mnt/f/WOA/jinghu_macos/scripts/update_jinghu_trustcache.py",
        str(base_tc), str(owner_bundle), *uniq_cdhashes,
    ])

    # Stage to ESP staging directory
    ESP_PAYLOADS.mkdir(parents=True, exist_ok=True)
    staged_addon = ESP_PAYLOADS / "kernel.macho.gpuaddon"
    staged_trust = ESP_PAYLOADS / "kernel.macho.trustcache"
    shutil.copy2(addon_out, staged_addon)
    shutil.copy2(owner_bundle, staged_trust)

    bin_sha = hashlib.sha256(signed_bytes).hexdigest()
    addon_sha = hashlib.sha256(staged_addon.read_bytes()).hexdigest()
    trust_sha = hashlib.sha256(staged_trust.read_bytes()).hexdigest()
    report = {
        "bundle_binary": str(out_bin),
        "bundle_bytes": len(signed_bytes),
        "bundle_sha256": bin_sha,
        "mali_cdhash": mali_cdhash.hex(),
        "apfs_boot_util_cdhash": apfs_cdhash,
        "gpuaddon_bytes": staged_addon.stat().st_size,
        "gpuaddon_sha256": addon_sha,
        "trustcache_bytes": staged_trust.stat().st_size,
        "trustcache_sha256": trust_sha,
    }
    (BUILD_OUT / "mali-bundle-report.json").write_text(json.dumps(report, indent=2) + "\n")

    print("\n=== PASS: NativeMaliMetalV2.bundle + gpuaddon + trustcache staged ===")
    print(f"  NativeMaliMetalV2 : {len(signed_bytes):,} B  CDHash={mali_cdhash.hex()}")
    print(f"  kernel.macho.gpuaddon   : {staged_addon.stat().st_size:,} B  sha256={addon_sha}")
    print(f"  kernel.macho.trustcache : {staged_trust.stat().st_size:,} B  sha256={trust_sha}")
    print("Header:\n" + hdr_out.strip())
    print("Dylibs:\n" + dylibs_out.strip())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
