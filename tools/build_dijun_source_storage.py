#!/usr/bin/env python3
"""
Build libDijunSourceStorage.a for Xiaomi Pad 7 Ultra (jinghu / XRING O1) on macOS 27.3 (26C5035r).

Compiles with exact macOS TARGET_OS_OSX=1 IOStorageFamily ABI and audits every arm64e
PAC vtable slot diversity of IOBlockStorageDevice, XringUfsRootWindow, and NativeRamBlock
directly against the stock 26C5035r kernelcache.decompressed IOStorageFamily kext!

Objects archived into {tree}/build/dijun-source-storage/libDijunSourceStorage.a:
  - IOBlockStorageDevice.late.o  (late-bound metaclass "UniXNUBlockStorageDevice")
  - JinghuUfsRoot.late.o         (sdc83 "linux" SHNGROOT v2 3-window RO + fenced SHNGDATA)
  - NativeRamBlock.late.o        (macOS 27.3 Data volume seed + overlay/SHNGDATA persistence)
  - ViolinRamOverlayStore.o      (in-DRAM sparse overlay by default; UFS SHNGDATA on xring-ufs-data=2)
  - SourceRootBinding.o          (mounts <-> VerifiedRoot volume UUID authorization)
  - verified_root.o + xnu_crypto.o + RootAnchor.o (RSA-3072-SHA256 root verifier)
  - JinghuSourceStorage.o        (coordinator + DW_APB_WDT0@0xEC00C000 watchdog feeder)
"""
import argparse
import hashlib
import importlib.util
import json
import os
import struct
import subprocess
import sys
from pathlib import Path


def load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def run(cmd, **kw):
    return subprocess.run([str(x) for x in cmd], check=True, **kw)


def make_compile_cmd(record: dict, src: Path, out_o: Path, extra_flags: list[str]) -> list[str]:
    cmd = []
    args = record["arguments"]
    i = 0
    while i < len(args):
        v = args[i]
        if v == record["file"]:
            cmd.append(str(src))
        elif v == "-o":
            cmd.extend(["-o", str(out_o)])
            i += 1
        elif v in ("-MF", "-MT", "-MQ", "-MJ"):
            i += 1
        elif v in ("-MD", "-MMD", "-MP"):
            pass
        elif v == "-Xclang" and i + 1 < len(args) and args[i + 1].startswith("-W"):
            i += 1
        elif not v.startswith("-W"):
            cmd.append(v)
        i += 1
    cmd.extend(extra_flags)
    return cmd


def parse_macho_object(data: bytes):
    magic, cpu, _, filetype, ncmds, _, _, _ = struct.unpack_from("<8I", data, 0)
    if magic != 0xFEEDFACF or cpu != 0x0100000C or filetype != 1:
        raise SystemExit(f"Not an arm64/arm64e MH_OBJECT (magic={magic:#x})")
    sections, symbols = [], []
    pos = 32
    for _ in range(ncmds):
        cmd, cmdsize = struct.unpack_from("<2I", data, pos)
        if cmd == 0x19:
            nsects = struct.unpack_from("<I", data, pos + 64)[0]
            spos = pos + 72
            for _ in range(nsects):
                sname = data[spos:spos + 16].split(b"\0", 1)[0].decode()
                segname = data[spos + 16:spos + 32].split(b"\0", 1)[0].decode()
                addr, size, offset, align, reloff, nreloc, sflags = struct.unpack_from("<2Q5I", data, spos + 32)
                sections.append(dict(name=sname, seg=segname, addr=addr, size=size, offset=offset,
                                     reloff=reloff, nreloc=nreloc, flags=sflags))
                spos += 80
        elif cmd == 0x2:
            symoff, nsyms, stroff, _ = struct.unpack_from("<4I", data, pos + 8)
            for idx in range(nsyms):
                strx, ntype, nsect, ndesc, nval = struct.unpack_from("<IBBHQ", data, symoff + idx * 16)
                end = data.index(b"\0", stroff + strx)
                symbols.append(dict(index=idx, name=data[stroff + strx:end].decode(),
                                    type=ntype, sect=nsect, desc=ndesc, val=nval))
        pos += cmdsize
    return sections, symbols


def extract_obj_vtable_divs(raw_obj: bytes, ztv_name: str) -> list[tuple[int, str, int]]:
    sections, symbols = parse_macho_object(raw_obj)
    vt_sym = next((s for s in symbols if s["name"] == ztv_name and s["sect"] != 0), None)
    if vt_sym is None:
        raise SystemExit(f"Missing vtable symbol {ztv_name}")
    vt_sec = sections[vt_sym["sect"] - 1]
    vt_off = vt_sym["val"] - vt_sec["addr"]
    next_offs = sorted(
        s["val"] - vt_sec["addr"]
        for s in symbols
        if s["sect"] == vt_sym["sect"] and (s["val"] - vt_sec["addr"]) > vt_off
    )
    vt_end = next_offs[0] if next_offs else vt_sec["size"]

    slots = {}
    for i in range(vt_sec["nreloc"]):
        r_addr, r_info = struct.unpack_from("<2I", raw_obj, vt_sec["reloff"] + i * 8)
        r_sym = r_info & 0xFFFFFF
        r_type = (r_info >> 28) & 0xF
        if vt_off + 16 <= r_addr < vt_end and (r_addr - (vt_off + 16)) % 8 == 0:
            slot = (r_addr - (vt_off + 16)) // 8
            if r_type != 11:
                raise SystemExit(f"{ztv_name} slot {slot}: expected ARM64_RELOC_AUTHENTICATED_POINTER (11), got {r_type}")
            w = struct.unpack_from("<Q", raw_obj, vt_sec["offset"] + r_addr)[0]
            auth, key, ad, div, addend = (w >> 63) & 1, (w >> 49) & 3, (w >> 48) & 1, (w >> 32) & 0xFFFF, w & 0xFFFFFFFF
            if (auth, key, ad, addend) != (1, 0, 1, 0):
                raise SystemExit(f"{ztv_name} slot {slot}: unexpected auth encoding {w:#018x}")
            slots[slot] = (symbols[r_sym]["name"], div)
    nslots = len(slots)
    if set(slots) != set(range(nslots)):
        raise SystemExit(f"{ztv_name}: non-contiguous vtable slots")
    return [(s, slots[s][0], slots[s][1]) for s in range(nslots)]


def audit_vtable_in_kernelcache(kc_bytes: bytes, unixnu_dir: Path, expected_divs: list[int]) -> dict:
    sys.path.insert(0, str(unixnu_dir / "kits/XnuPrelink"))
    from kc_image import Image

    kc = Image(kc_bytes)
    _, entry_fileoff = kc.entries["com.apple.iokit.IOStorageFamily"]
    entry = Image(kc_bytes, at=entry_fileoff)
    fixups = kc.fixups()
    const_sec = next(s for s in entry.sections if s["segment"] == "__DATA_CONST" and s["name"] == "__const")
    nslots = len(expected_divs)
    matches = []
    for off in range(0, const_sec["size"] - (nslots + 2) * 8, 8):
        va = const_sec["va"] + off
        if va in fixups or (va + 8) in fixups:
            continue
        ok = True
        for s in range(nslots):
            f = fixups.get(va + 16 + s * 8)
            if not f or f[1] != 1 or f[2] != 0 or f[4] != 1 or f[3] != expected_divs[s]:
                ok = False
                break
        if not ok:
            continue
        nxt = fixups.get(va + 16 + nslots * 8)
        if nxt and nxt[1] == 1:
            continue
        matches.append(hex(va))
    if not matches:
        raise SystemExit(f"NO {nslots}/{nslots} PAC-matching IOBlockStorageDevice vtable found in 26C5035r IOStorageFamily!")
    return {"slots": nslots, "matching_vtables": matches}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--unixnu", type=Path, default=Path("/home/ayyy/jinghu_macos/UniXNU"))
    ap.add_argument("--common", type=Path, default=Path("/home/ayyy/jinghu_macos/UniXNU-xring-o1-common"))
    ap.add_argument("--violin", type=Path, default=Path("/home/ayyy/jinghu_macos/UniXNU-violin"))
    ap.add_argument("--sheng", type=Path, default=Path("/home/ayyy/jinghu_macos/UniXNU-sheng"))
    ap.add_argument("--device", type=Path, default=Path("/home/ayyy/dijun_macos/UniXNU-dijun"))
    ap.add_argument("--tree", type=Path, required=True)
    ap.add_argument("--kernelcache", type=Path, default=Path("/home/ayyy/jinghu_macos/UniXNU/out/ipsw/26C5035r/kernelcache.decompressed"))
    args = ap.parse_args()

    tree = args.tree.resolve()
    out = tree / "build/dijun-source-storage"
    out.mkdir(parents=True, exist_ok=True)

    obj_dir = tree / "build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837"
    cpp_rec = json.loads((obj_dir / "iokit/DEVELOPMENT/IOPlatformExpert.cpo.json").read_text().strip().rstrip(","))
    c_rec = json.loads((obj_dir / "osfmk/DEVELOPMENT/startup.o.json").read_text().strip().rstrip(","))

    # macOS 27.3 IOStorageFamily ABI override header (crucial for TARGET_OS_OSX=1 3 extra vtable slots!)
    # Plus XNU 12377 private VM headers needed by XringUfsRoot.cpp
    osx_h = out / "macos-target.h"
    osx_h.write_text(
        "/* Generated: macOS 27.3 IOStorageFamily TARGET_OS_OSX=1 ABI + XNU 12377 VM compat. */\n"
        "#include <TargetConditionals.h>\n"
        "#undef TARGET_OS_OSX\n"
        "#define TARGET_OS_OSX 1\n"
        "#ifdef __cplusplus\n"
        "#include <mach/vm_types.h>\n"
        "#include <mach/vm_prot.h>\n"
        "#include <vm/vm_kern_xnu.h>\n"
        "extern \"C\" kern_return_t vm_map_protect(vm_map_t map, vm_map_offset_t start, vm_map_offset_t end, boolean_t set_max, vm_prot_t new_prot);\n"
        "#endif\n"
    )

    # Prepare late-bound IOBlockStorageDevice.cpp from pinned IOStorageFamily
    storage_src = (tree / "refer/IOStorageFamily").resolve()
    orig_bsd = (storage_src / "IOBlockStorageDevice.cpp").read_text()
    macro = "OSDefineMetaClassAndAbstractStructors(IOBlockStorageDevice,IOService)"
    assert macro in orig_bsd, "Unexpected IOBlockStorageDevice.cpp macro"
    bsd_cpp = out / "IOBlockStorageDevice.cpp"
    bsd_cpp.write_text(orig_bsd.replace(macro, '''
extern "C" const OSMetaClass *native_source_storage_parent(void);
OSDefineMetaClassWithInit(IOBlockStorageDevice, IOService, )
IOBlockStorageDevice::MetaClass::MetaClass()
    : OSMetaClass("UniXNUBlockStorageDevice", native_source_storage_parent(), sizeof(IOBlockStorageDevice)) {}
OSDefineAbstractStructors(IOBlockStorageDevice, IOService)
OSDefineOperatorMethods(IOBlockStorageDevice)
'''))

    storage_inc = tree / "build/storage-abi/include"
    assert (storage_inc / "IOKit/storage/IOBlockStorageDevice.h").is_file(), f"Missing {storage_inc}"

    common_cpp_flags = [
        "-I", str(storage_inc),
        "-I", str(tree / ".cache/xnu-work/osfmk"),
        "-I", str(args.unixnu / "kits/VerifiedRoot/include"),
        "-I", str(args.common / "drivers/XringUfs"),
        "-I", str(args.common / "drivers/XringMaliCsf"),
        "-I", str(args.common / "drivers/XringPerf/include"),
        "-I", str(args.device / "drivers/XringUfs"),
        "-I", str(args.device / "drivers/XringMaliCsf"),
        "-I", str(args.device / "drivers/JinghuRamOverlay"),
        "-I", str(args.violin / "drivers/ViolinRamOverlay"),
        "-I", str(args.unixnu / "drivers/RamBlock"),
        "-include", str(osx_h),
        "-DNATIVE_UFS_SOURCE_API=1",
        "-DNATIVE_VERIFIED_BLOCK=1",
        "-DNATIVE_VERIFIED_BLOCK_MULTI_POLICY=1",
        "-Wall", "-Wextra", "-Wno-missing-designated-field-initializers",
        "-Wno-unused-parameter", "-Wno-c99-designator", "-Wno-reorder-init-list",
        "-Wno-deprecated-enum-enum-conversion", "-Wno-unnecessary-virtual-specifier",
    ]

    # 1. Compile IOBlockStorageDevice.cpp, JinghuUfsRoot.cpp, NativeRamBlock.cpp (strip __mod_init_func)
    objcopy = "/home/ayyy/llvm20/root/usr/bin/llvm-objcopy-20"
    late_items = [
        ("IOBlockStorageDevice", bsd_cpp, "__GLOBAL__sub_I_IOBlockStorageDevice.cpp", "__ZTV20IOBlockStorageDevice"),
        ("JinghuUfsRoot", args.device / "drivers/XringUfs/JinghuUfsRoot.cpp", "__GLOBAL__sub_I_JinghuUfsRoot.cpp", "__ZTV18XringUfsRootWindow"),
        ("NativeRamBlock", args.unixnu / "drivers/RamBlock/NativeRamBlock.cpp", "__GLOBAL__sub_I_NativeRamBlock.cpp", "__ZTV14NativeRamBlock"),
    ]
    all_objs = []
    vt_divs = {}
    for stem, src, ctor_sym, ztv in late_items:
        raw_o = out / f"{stem}.o"
        late_o = out / f"{stem}.late.o"
        run(make_compile_cmd(cpp_rec, src, raw_o, common_cpp_flags), cwd=cpp_rec["directory"])
        raw_bytes = raw_o.read_bytes()
        vt = extract_obj_vtable_divs(raw_bytes, ztv)
        vt_divs[stem] = vt
        if stem == "JinghuUfsRoot":
            vt_esp = extract_obj_vtable_divs(raw_bytes, "__ZTV17XringUfsEspWindow")
            vt_divs["JinghuUfsEsp"] = vt_esp
            print(f"Verified JinghuUfsEspWindow vtable ({len(vt_esp)} PAC vtable slots)")
        run([objcopy, "--remove-section=__DATA,__mod_init_func", f"--globalize-symbol={ctor_sym}", str(raw_o), str(late_o)])
        all_objs.append(late_o)
        print(f"Compiled & stripped {stem}.late.o ({len(vt)} PAC vtable slots)")

    # Verify ALL FOUR classes have IDENTICAL vtable slot count and 100% matching PAC diversities vs 26C5035r!
    bsd_divs = [d for _, _, d in vt_divs["IOBlockStorageDevice"]]
    for stem in ("JinghuUfsRoot", "JinghuUfsEsp", "NativeRamBlock"):
        divs = [d for _, _, d in vt_divs[stem]]
        assert len(divs) == len(bsd_divs), f"{stem} slots {len(divs)} != IOBlockStorageDevice {len(bsd_divs)}"
        diffs = [(i, hex(bsd_divs[i]), hex(divs[i])) for i in range(len(bsd_divs)) if bsd_divs[i] != divs[i]]
        assert not diffs, f"{stem} PAC diffs vs IOBlockStorageDevice: {diffs[:8]}"

    kc_audit = audit_vtable_in_kernelcache(args.kernelcache.read_bytes(), args.unixnu, bsd_divs)
    print(f"26C5035r PAC AUDIT PASS: {kc_audit['slots']}/{kc_audit['slots']} slots match IOStorageFamily vtable(s) {kc_audit['matching_vtables']}")

    # 2. Compile non-late C++ objects (JinghuRamOverlayStore, SourceRootBinding, JinghuSourceStorage, JinghuMaliCsf)
    plain_cpp = [
        ("JinghuRamOverlayStore", args.device / "drivers/JinghuRamOverlay/JinghuRamOverlayStore.cpp"),
        ("SourceRootBinding", args.device / "package/SourceRootBinding.cpp"),
        ("DijunSourceStorage", args.device / "package/DijunSourceStorage.cpp"),
        ("JinghuMaliCsf", args.device / "drivers/XringMaliCsf/JinghuMaliCsf.cpp"),
    ]
    for stem, src in plain_cpp:
        o = out / f"{stem}.o"
        run(make_compile_cmd(cpp_rec, src, o, common_cpp_flags), cwd=cpp_rec["directory"])
        all_objs.append(o)
        print(f"Compiled {stem}.o")

    # 2b. Compile late JinghuMaliAccelerator (AGXAccelerator : public IOAccelerator for macOS 27.3 26C5035r)
    accel_abi = json.loads((args.unixnu / "scripts/data/ioaccelerator-base-abi-26C5035r.json").read_text())
    accel_slide = int(accel_abi["collection_slide"], 16)
    accel_raw = out / "JinghuMaliAccelerator.o"
    accel_late = out / "JinghuMaliAccelerator.late.o"
    run(make_compile_cmd(cpp_rec, args.device / "drivers/XringMaliCsf/JinghuMaliAccelerator.cpp", accel_raw, common_cpp_flags), cwd=cpp_rec["directory"])
    run([objcopy, "--remove-section=__DATA,__mod_init_func", "--globalize-symbol=__GLOBAL__sub_I_JinghuMaliAccelerator.cpp",
         str(accel_raw), str(accel_late)])
    # Generate BTI/B stubs + metaclass address for IOGraphicsFamily IOAccelerator (26C5035r)
    meta_va = int(accel_abi["metaclass"], 16) + accel_slide
    ctor_va = int(accel_abi["protected_compatible_constructor_aliases"][0], 16) + accel_slide
    dtor_va = int(accel_abi["nondeleting_destructor"], 16) + accel_slide
    (out / "mali-accel-addresses.S").write_text(
        f".globl __ZN13IOAccelerator10gMetaClassE\n.set __ZN13IOAccelerator10gMetaClassE, {meta_va:#x}\n"
        f".globl __ZN13IOAcceleratorC2EPK11OSMetaClass.original\n.set __ZN13IOAcceleratorC2EPK11OSMetaClass.original, {ctor_va:#x}\n"
        f".globl __ZN13IOAcceleratorD2Ev.original\n.set __ZN13IOAcceleratorD2Ev.original, {dtor_va:#x}\n"
    )
    (out / "mali-accel-bindings.S").write_text(
        ".text\n.p2align 2\n"
        ".globl __ZN13IOAcceleratorC2EPK11OSMetaClass\n__ZN13IOAcceleratorC2EPK11OSMetaClass:\n bti c\n b __ZN13IOAcceleratorC2EPK11OSMetaClass.original\n"
        ".globl __ZN13IOAcceleratorD2Ev\n__ZN13IOAcceleratorD2Ev:\n bti c\n b __ZN13IOAcceleratorD2Ev.original\n"
    )
    mali_fw = Path("/mnt/f/WOA/jinghu_macos/firmware/mali_csffw.bin")
    assert mali_fw.is_file(), f"Missing OEM Mali CSF firmware: {mali_fw}"
    (out / "MaliCsfFwBlob.S").write_text(
        ".section __TEXT,__const\n.p2align 4\n"
        ".globl _xring_mali_fw_blob\n_xring_mali_fw_blob:\n"
        f'.incbin "{mali_fw}"\n'
        "_xring_mali_fw_blob_end:\n.p2align 2\n"
        ".globl _xring_mali_fw_size\n_xring_mali_fw_size:\n"
        ".long _xring_mali_fw_blob_end - _xring_mali_fw_blob\n"
    )
    sdk_path = subprocess.check_output(["xcrun", "--sdk", "iphoneos", "--show-sdk-path"], text=True).strip()
    for stem in ("mali-accel-addresses", "mali-accel-bindings", "MaliCsfFwBlob"):
        o = out / f"{stem}.o"
        run(["xcrun", "clang", "-target", "arm64e-apple-ios26.0", "-isysroot", sdk_path, "-c", str(out / f"{stem}.S"), "-o", str(o)])
        all_objs.append(o)
    all_objs.append(accel_late)
    print(f"Compiled JinghuMaliAccelerator.late.o + IOAccelerator 26C5035r bindings + MaliCsfFwBlob.o ({mali_fw.stat().st_size} B)")

    # 3. Compile C objects (verified_root.c, xnu_crypto.c, RootAnchor.c, XringMaliCsfCore.c, XringMaliCsfKmdCore.c)
    c_flags = [
        "-I", str(args.unixnu / "kits/VerifiedRoot/include"),
        "-I", str(args.common / "drivers/XringMaliCsf"),
        "-I", str(tree / ".cache/xnu-work/osfmk"),
        "-mgeneral-regs-only",
        "-Wno-missing-designated-field-initializers",
    ]
    anchor_c = args.device / "scripts/policies/macos-27.3-26C5035r/RootAnchor.c"
    assert anchor_c.is_file(), f"Missing {anchor_c}"
    for stem, src in [
        ("verified_root", args.unixnu / "kits/VerifiedRoot/src/verified_root.c"),
        ("xnu_crypto", args.unixnu / "kits/VerifiedRoot/adapters/xnu_crypto.c"),
        ("RootAnchor", anchor_c),
        ("XringMaliCsfCore", args.common / "drivers/XringMaliCsf/XringMaliCsfCore.c"),
        ("XringMaliCsfKmdCore", args.common / "drivers/XringMaliCsf/XringMaliCsfKmdCore.c"),
    ]:
        o = out / f"{stem}.o"
        run(make_compile_cmd(c_rec, src, o, c_flags), cwd=c_rec["directory"])
        all_objs.append(o)
        print(f"Compiled {stem}.o")

    # 4. Archive libDijunSourceStorage.a
    archive = out / "libDijunSourceStorage.a"
    archive.unlink(missing_ok=True)
    run(["xcrun", "ar", "rcs", str(archive), *[str(o) for o in all_objs]])
    sha = hashlib.sha256(archive.read_bytes()).hexdigest()
    (out / "build-report.json").write_text(json.dumps({
        "archive": str(archive),
        "archive_sha256": sha,
        "archive_bytes": archive.stat().st_size,
        "pac_audit": kc_audit,
        "objects": [o.name for o in all_objs],
    }, indent=2) + "\n")
    print(f"PASS: built {archive} ({archive.stat().st_size} B, sha256={sha[:16]}...)")


if __name__ == "__main__":
    main()
