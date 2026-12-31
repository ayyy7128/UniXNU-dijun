#!/usr/bin/env python3
"""Repack dijun kernel.macho.gpuaddon (updating libexec/biometrickitd) and
kernel.macho.trustcache (adding new dijun-biometricd CDHash) in-place for dijun ONLY.
NEVER modifies any jinghu files!
"""
import hashlib
import shutil
import struct
import subprocess
import tempfile
import zlib
from pathlib import Path

BIO_BIN = Path("/mnt/f/WOA/dijun_macos/scripts/fp/native_touchid/dijun-biometricd")
OTA_DIR = Path("/mnt/f/WOA/dijun_macos/ota_stage")
ESP_DIR = Path("/mnt/f/WOA/dijun_macos/out/esp_stage/EFI/UniXNU/Payloads")
ADDON_TOOL = Path("/home/ayyy/jinghu_macos/UniXNU/scripts/addon-add-dir.py")
TC_TOOL = Path("/mnt/f/WOA/jinghu_macos/scripts/update_jinghu_trustcache.py")


def extract_cdhash(bin_path: Path) -> str:
    b = bin_path.read_bytes()
    magic, _, _, _, ncmds, _, _, _ = struct.unpack_from("<8I", b, 0)
    assert magic == 0xFEEDFACF, f"Bad Mach-O magic 0x{magic:x}"
    off = 32
    for _ in range(ncmds):
        cmd, csz = struct.unpack_from("<2I", b, off)
        if cmd == 0x1D:
            doff, dsz = struct.unpack_from("<2I", b, off + 8)
            sb = b[doff:doff + dsz]
            _, _, cnt = struct.unpack_from(">3I", sb, 0)
            for i in range(cnt):
                bt, bo = struct.unpack_from(">2I", sb, 12 + i * 8)
                _, bl = struct.unpack_from(">2I", sb, bo)
                if bt == 0:
                    return hashlib.sha256(sb[bo:bo + bl]).hexdigest()[:40]
        off += csz
    raise RuntimeError("No CodeDirectory found")


def main() -> None:
    assert BIO_BIN.is_file(), f"Missing {BIO_BIN}"
    base_addon = OTA_DIR / "kernel.macho.gpuaddon"
    base_tc = OTA_DIR / "kernel.macho.trustcache"
    assert base_addon.is_file() and base_tc.is_file()

    cdhash = extract_cdhash(BIO_BIN)
    print(f"[INFO] dijun-biometricd: {BIO_BIN.stat().st_size:,} B  CDHash={cdhash}")

    with tempfile.TemporaryDirectory(prefix="dijun_addon_") as td:
        tdir = Path(td)
        libexec = tdir / "libexec"
        libexec.mkdir()
        dst_bio = libexec / "biometrickitd"
        shutil.copy2(BIO_BIN, dst_bio)
        dst_bio.chmod(0o755)

        out_addon = tdir / "kernel.macho.gpuaddon"
        out_tc = tdir / "kernel.macho.trustcache"

        subprocess.check_call([
            "python3", str(ADDON_TOOL),
            str(base_addon), str(out_addon),
            "libexec", str(libexec),
        ])
        subprocess.check_call([
            "python3", str(TC_TOOL),
            str(base_tc), str(out_tc),
            cdhash,
        ])

        # Verify libexec/biometrickitd entry in repacked NGPUADD2 (zlib-compressed)
        raw = out_addon.read_bytes()
        assert raw[:8] == b"NGPUADD2", "Bad NGPUADD2 magic"
        cnt = struct.unpack_from("<I", raw, 8)[0]
        at = 24
        found_bio = False
        bio_bytes = BIO_BIN.read_bytes()
        for _ in range(cnt):
            plen, mode, size, packed = struct.unpack_from("<IIQQ", raw, at)
            at += 24
            name = raw[at:at + plen - 1].decode()
            at += (plen + 7) & ~7
            body = zlib.decompress(raw[at:at + packed])
            at += (packed + 7) & ~7
            if name == "libexec/biometrickitd":
                assert mode == 0o755, f"Unexpected mode {oct(mode)}"
                assert body == bio_bytes, "biometrickitd content mismatch in NGPUADD2!"
                found_bio = True
        assert found_bio, "libexec/biometrickitd missing from repacked gpuaddon!"

        # Verify CDHash is present in repacked trustcache
        tc_raw = out_tc.read_bytes()
        assert bytes.fromhex(cdhash) in tc_raw, "New CDHash not found in repacked trustcache!"

        # Also sync Boot 6f kernel.macho to OTA_DIR and verify FOD + libexec bindfs markers
        ksrc = ESP_DIR / "kernel.macho"
        assert ksrc.is_file(), f"Missing {ksrc}"
        kb = ksrc.read_bytes()
        assert b"jinghu_fp_fod" in kb, "Missing kern.jinghu_fp_fod in Boot 6f kernel!"
        assert b"/private/var/ngpu/libexec" in kb, "Missing /private/var/ngpu/libexec bindfs in Boot 6f kernel!"
        shutil.copy2(ksrc, OTA_DIR / "kernel.macho")
        print(f"[PASS] kernel.macho: {len(kb):,} B  sha256={hashlib.sha256(kb).hexdigest()}")

        for dst_dir in (OTA_DIR, ESP_DIR):
            dst_dir.mkdir(parents=True, exist_ok=True)
            shutil.copy2(out_addon, dst_dir / "kernel.macho.gpuaddon")
            shutil.copy2(out_tc, dst_dir / "kernel.macho.trustcache")

        addon_sha = hashlib.sha256(raw).hexdigest()
        tc_sha = hashlib.sha256(tc_raw).hexdigest()
        print(f"[PASS] gpuaddon   : {len(raw):,} B ({cnt} entries) sha256={addon_sha}")
        print(f"[PASS] trustcache : {len(tc_raw):,} B  sha256={tc_sha}")


if __name__ == "__main__":
    main()
