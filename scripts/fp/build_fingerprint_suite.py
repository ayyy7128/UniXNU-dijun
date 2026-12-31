#!/usr/bin/env python3
"""Build & ad-hoc sign the full Xiaomi Pad 7 Ultra (jinghu) fingerprint suite on macOS arm64."""
from pathlib import Path
import hashlib
import os
import plistlib
import shutil
import subprocess
import sys

def run(*args):
    print("+", " ".join(map(str, args)), flush=True)
    subprocess.run(list(map(str, args)), check=True)

def main():
    if len(sys.argv) != 3:
        raise SystemExit("usage: build_fingerprint_suite.py SRC_DIR OUT_DIR")
    src = Path(sys.argv[1]).resolve()
    out = Path(sys.argv[2]).resolve()
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True, exist_ok=True)

    sdk = subprocess.check_output(["xcrun", "--show-sdk-path"], text=True).strip()
    pagesize = os.environ.get("UNIXNU_PAGE_SIZE", "16384")
    c_flags = ["-Wall", "-Wextra", "-Werror", "-O2", "-arch", "arm64", "-mmacosx-version-min=13.0", "-isysroot", sdk, f"-I{src}"]
    swift_flags = ["-O", "-target", "arm64-apple-macos13.0", "-sdk", sdk]

    # 1. Xiaomi Fingerprint.app
    app = out / "Xiaomi Fingerprint.app"
    app_mac = app / "Contents/MacOS"
    app_mac.mkdir(parents=True, exist_ok=True)
    app_src = out / "_app_src"
    app_src.mkdir(exist_ok=True)
    shutil.copy2(src / "XiaomiFingerprint.swift", app_src / "main.swift")
    run("swiftc", *swift_flags, "-framework", "AppKit", src / "FingerprintIPC.swift", app_src / "main.swift", "-o", app_mac / "XiaomiFingerprint")
    shutil.rmtree(app_src)
    (app / "Contents/Info.plist").write_bytes(plistlib.dumps({
        "CFBundleIdentifier": "org.unixnu.jinghu.fingerprint",
        "CFBundleName": "Xiaomi Fingerprint",
        "CFBundleDisplayName": "Xiaomi Fingerprint",
        "CFBundleExecutable": "XiaomiFingerprint",
        "CFBundlePackageType": "APPL",
        "CFBundleVersion": "1",
        "CFBundleShortVersionString": "1.0",
        "LSMinimumSystemVersion": "13.0",
        "NSHighResolutionCapable": True,
    }))

    # 2. jinghu-fp-manager (root IPC daemon + manager)
    mgr_src = out / "_mgr_src"
    mgr_src.mkdir(exist_ok=True)
    shutil.copy2(src / "FingerprintManager.swift", mgr_src / "main.swift")
    run("swiftc", *swift_flags, "-framework", "IOKit", src / "FingerprintIPC.swift", mgr_src / "main.swift", "-o", out / "jinghu-fp-manager")
    shutil.rmtree(mgr_src)

    # 2b. jinghu-fp-hud (Lock Screen Liquid-Glass Touch ID HUD)
    hud_src = out / "_hud_src"
    hud_src.mkdir(exist_ok=True)
    shutil.copy2(src / "JinghuFpHud.swift", hud_src / "main.swift")
    run("swiftc", *swift_flags, "-framework", "AppKit", "-framework", "IOKit", "-framework", "QuartzCore",
        hud_src / "main.swift", "-o", out / "jinghu-fp-hud")
    shutil.rmtree(hud_src)

    # 3. jinghu-fp-cli
    run("clang", *c_flags, src / "jinghu-fp-cli.c", "-o", out / "jinghu-fp-cli")

    # 4. pam_jinghu_fp.so
    run("clang", *c_flags, "-bundle", src / "pam_jinghu_fp.c", "-lpam", "-o", out / "pam_jinghu_fp.so")

    # 5. jinghu-fp-login-policy
    run("swiftc", *swift_flags, src / "FingerprintLoginPolicy.swift", "-o", out / "jinghu-fp-login-policy")

    # 6. JinghuFingerprint.bundle (SecurityAgent AuthorizationPlugin)
    plugin = out / "JinghuFingerprint.bundle"
    plugin_mac = plugin / "Contents/MacOS"
    plugin_mac.mkdir(parents=True, exist_ok=True)
    run("clang", *c_flags, "-bundle", "-framework", "Security", "-framework", "IOKit", "-framework", "CoreFoundation",
        src / "FingerprintAuthorization.c", "-o", plugin_mac / "JinghuFingerprint")
    (plugin / "Contents/Info.plist").write_bytes(plistlib.dumps({
        "CFBundleIdentifier": "org.unixnu.jinghu.fingerprint.authorization",
        "CFBundleName": "JinghuFingerprint",
        "CFBundleExecutable": "JinghuFingerprint",
        "CFBundlePackageType": "BNDL",
        "CFBundleVersion": "1",
    }))

    # Copy support scripts
    shutil.copy2(src / "bootstrap.sh", out / "bootstrap.sh")
    (out / "bootstrap.sh").chmod(0o755)
    shutil.copy2(src / "org.unixnu.jinghu-fingerprint.plist", out / "org.unixnu.jinghu-fingerprint.plist")
    shutil.copy2(src / "org.unixnu.jinghu-fp-hud.plist", out / "org.unixnu.jinghu-fp-hud.plist")

    # Ad-hoc sign all 7 artifacts with 16 KiB pagesize and verify
    targets = [
        ("jinghu-fp-cli", "org.unixnu.jinghu.fp.cli"),
        ("jinghu-fp-manager", "org.unixnu.jinghu.fp.manager"),
        ("jinghu-fp-hud", "org.unixnu.jinghu.fp.hud"),
        ("pam_jinghu_fp.so", "org.unixnu.jinghu.fp.pam"),
        ("jinghu-fp-login-policy", "org.unixnu.jinghu.fp.login-policy"),
        ("JinghuFingerprint.bundle", "org.unixnu.jinghu.fingerprint.authorization"),
        ("Xiaomi Fingerprint.app", "org.unixnu.jinghu.fingerprint"),
    ]
    for name, ident in targets:
        p = out / name
        run("codesign", "--force", "--sign", "-", "--pagesize", pagesize, "--identifier", ident, p)
        run("codesign", "--verify", "--strict", p)

    files = sorted(p for p in out.rglob("*") if p.is_file() and p.name != "SHA256SUMS")
    (out / "SHA256SUMS").write_text("".join(
        f"{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.relative_to(out)}\n" for p in files
    ))
    print("BUILD_OK:", out)

if __name__ == "__main__":
    main()
