#!/usr/bin/env python3
"""Create a first-install macOS 27.3 (26C5035r) APFS Data seed (.dbr) 100% on Linux/WSL2.

Linux counterpart of UniXNU/scripts/make-macos-data-seed.py:
  - Uses precompiled apfsprogs (mkapfs + apfsck) + Linux APFS RW kernel VM (apfs.ko).
  - Produces a raw APFS container (NXSB at offset 32, matching hdiutil -layout NONE -fs APFS)
    with exact KEEP/READONLY symlink layout, .AppleSetupDone, SkipSetupItems, local admin
    account (SALTED-SHA512-PBKDF2, uid 501, /Users/<name> + .skipbuddy), optional auto-login,
    and packs it with DarwinBoot's packed_ramdisk.pack() into a compact .dbr seed.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import plistlib
import shutil
import subprocess
import sys
import tempfile
import uuid

UNIXNU_ROOT = Path("/home/ayyy/jinghu_macos/UniXNU")
APFS_VM_DIR = Path("/home/ayyy/xnudroid-macos-build/apfs-vm")
VMLINUZ = APFS_VM_DIR / "sysroot/boot/vmlinuz-6.8.0-149-generic"
INITRAMFS = APFS_VM_DIR / "initramfs-v1.cpio.gz"
MKAPFS = Path("/home/ayyy/xnudroid-macos-build/src/apfsprogs/mkapfs/mkapfs")
APFSCK = Path("/home/ayyy/xnudroid-macos-build/src/apfsprogs/apfsck/apfsck")

sys.path.insert(0, str(UNIXNU_ROOT / "drivers/DarwinBoot/Test"))
import packed_ramdisk  # noqa: E402

KCPASSWORD_KEY = bytes.fromhex("7d895223d2bcddeaa3b91f")
SETUP_SKIP_ITEMS = [
    "Accessibility", "AdditionalPrivacySettings", "Appearance", "AppleID", "AppStore",
    "Biometric", "Diagnostics", "DisplayTone", "EnableLockdownMode", "FileVault",
    "iCloudDiagnostics", "iCloudStorage", "Intelligence", "Location", "OSShowcase",
    "Privacy", "Restore", "Safety", "ScreenTime", "Siri", "SoftwareUpdate",
    "TermsOfAddress", "TextSize", "TOS", "TouchIDPrompt", "UnlockWithWatch",
    "Wallpaper", "Welcome",
]


def kcpassword(password: str) -> bytes:
    data = password.encode("utf-8") + b"\0"
    data += bytes(-len(data) % 12)
    return bytes(b ^ KCPASSWORD_KEY[i % len(KCPASSWORD_KEY)] for i, b in enumerate(data))


def run_apfs_vm(job_dir: Path, drives: list[tuple[Path, bool]], mem_mb: int = 2048) -> None:
    cmd = [
        "qemu-system-x86_64",
        "-machine", "q35",
        "-cpu", "max",
        "-smp", "4",
        "-m", str(mem_mb),
        "-nographic",
        "-no-reboot",
        "-kernel", str(VMLINUZ),
        "-initrd", str(INITRAMFS),
        "-append", "console=ttyS0 panic=-1 quiet",
        "-virtfs", f"local,path={job_dir},mount_tag=work,security_model=none",
    ]
    for idx, (img, ro) in enumerate(drives):
        ro_str = "on" if ro else "off"
        cmd += ["-drive", f"file={img},format=raw,if=virtio,readonly={ro_str},cache=writeback"]

    serial_log = job_dir / "serial.log"
    with serial_log.open("wb") as sf:
        p = subprocess.run(cmd, stdout=sf, stderr=subprocess.STDOUT, timeout=600)
    rc_file = job_dir / "job.rc"
    if p.returncode != 0 or not rc_file.is_file() or rc_file.read_text().strip() != "0":
        log_txt = (job_dir / "job.log").read_text(errors="replace") if (job_dir / "job.log").is_file() else ""
        ser_txt = serial_log.read_text(errors="replace")[-3000:]
        raise SystemExit(f"APFS VM job failed (qemu_rc={p.returncode}, job_rc={rc_file.read_text().strip() if rc_file.is_file() else 'missing'})\n--- job.log ---\n{log_txt}\n--- serial ---\n{ser_txt}")


def build_user_files(stage_dir: Path, group_dir: Path, name: str, password: str, real_name: str, auto_login: bool, skip_setup: bool) -> None:
    if skip_setup:
        (stage_dir / "private/var/db").mkdir(parents=True, exist_ok=True)
        (stage_dir / "private/var/db/.AppleSetupDone").write_bytes(b"")
        (stage_dir / "Library/Managed Preferences").mkdir(parents=True, exist_ok=True)
        (stage_dir / "Library/Managed Preferences/com.apple.SetupAssistant.managed.plist").write_bytes(
            plistlib.dumps({"SkipSetupItems": SETUP_SKIP_ITEMS}, fmt=plistlib.FMT_XML)
        )

    salt, iterations = os.urandom(32), 50000
    entropy = hashlib.pbkdf2_hmac("sha512", password.encode("utf-8"), salt, iterations, 128)
    shadow = plistlib.dumps(
        {"SALTED-SHA512-PBKDF2": {"entropy": entropy, "iterations": iterations, "salt": salt}},
        fmt=plistlib.FMT_BINARY,
    )
    guid = str(uuid.uuid4()).upper()
    dslocal = stage_dir / "private/var/db/dslocal/nodes/Default"
    (dslocal / "users").mkdir(parents=True, exist_ok=True)
    (dslocal / "groups").mkdir(parents=True, exist_ok=True)
    (dslocal / "users" / f"{name}.plist").write_bytes(plistlib.dumps({
        "name": [name],
        "realname": [real_name],
        "uid": ["501"],
        "gid": ["20"],
        "home": [f"/Users/{name}"],
        "shell": ["/bin/zsh"],
        "generateduid": [guid],
        "passwd": ["********"],
        "authentication_authority": [";ShadowHash;HASHLIST:<SALTED-SHA512-PBKDF2>", ";DisabledTags;SecureToken"],
        "ShadowHashData": [shadow],
        "_writers_passwd": [name],
        "_writers_realname": [name],
        "_writers_hint": [name],
    }, fmt=plistlib.FMT_BINARY))

    for group in ("admin", "staff"):
        src_plist = group_dir / f"{group}.plist"
        record = plistlib.loads(src_plist.read_bytes())
        record["users"] = [u for u in record.get("users", []) if u != name] + [name]
        record["groupmembers"] = [g for g in record.get("groupmembers", []) if g != guid] + [guid]
        (dslocal / "groups" / f"{group}.plist").write_bytes(plistlib.dumps(record, fmt=plistlib.FMT_BINARY))

    if auto_login:
        (stage_dir / "Library/Preferences").mkdir(parents=True, exist_ok=True)
        (stage_dir / "Library/Preferences/com.apple.loginwindow.plist").write_bytes(
            plistlib.dumps({"autoLoginUser": name}, fmt=plistlib.FMT_BINARY)
        )
        (stage_dir / "private/etc").mkdir(parents=True, exist_ok=True)
        (stage_dir / "private/etc/kcpassword").write_bytes(kcpassword(password))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("os_raw", type=Path, help="Raw disk image of macOS 27.3 OS (from udif.Image)")
    ap.add_argument("output", type=Path, help="Output packed .dbr Data seed")
    ap.add_argument("--gib", type=int, default=64)
    ap.add_argument("--volume-uuid", type=uuid.UUID, required=True)
    ap.add_argument("--user", default="unixnu:password")
    ap.add_argument("--real-name", default="UniXNU")
    ap.add_argument("--skip-setup", action="store_true", default=True)
    ap.add_argument("--auto-login", action="store_true", default=True)
    args = ap.parse_args()

    for req in (args.os_raw, VMLINUZ, INITRAMFS, MKAPFS, APFSCK):
        if not req.is_file():
            raise SystemExit(f"Missing required file: {req}")

    user_name, user_pass = args.user.split(":", 1)
    args.output.parent.mkdir(parents=True, exist_ok=True)

    with tempfile.TemporaryDirectory(prefix="jinghu-macos-seed-", dir="/var/tmp") as td:
        work = Path(td)
        # Step 1: Export dslocal group plists (admin.plist, staff.plist) read-only from OS.raw
        job1 = work / "job1_export"
        job1.mkdir()
        (job1 / "job.sh").write_text(r"""#!/bin/sh
set -eu
mkdir -p /mnt/os /work/export
MOUNTED=0
for dev in /dev/vda /dev/vda1 /dev/vda2 /dev/vda3; do
    [ -b "$dev" ] || continue
    if mount -t apfs -o ro,vol=0 "$dev" /mnt/os 2>/dev/null; then
        if [ -f /mnt/os/sbin/launchd ] && [ -d /mnt/os/System/Library/Templates/Data ]; then
            MOUNTED=1
            echo "OS_DEV=$dev"
            break
        fi
        umount /mnt/os
    fi
done
[ "$MOUNTED" = "1" ] || { echo "FATAL: could not mount OS APFS volume"; exit 1; }
cp -a /mnt/os/System/Library/Templates/Data/private/var/db/dslocal/nodes/Default/groups/admin.plist /work/export/
cp -a /mnt/os/System/Library/Templates/Data/private/var/db/dslocal/nodes/Default/groups/staff.plist /work/export/
umount /mnt/os
echo "JOB1_EXPORT_OK"
""", encoding="utf-8")
        print("[1/4] Exporting dslocal admin/staff group templates from OS.raw...", flush=True)
        run_apfs_vm(job1, [(args.os_raw, True)])

        # Step 2: Prepare overlay files on host (Python plistlib + PBKDF2)
        job2 = work / "job2_build"
        job2.mkdir()
        overlay = job2 / "overlay"
        overlay.mkdir()
        build_user_files(overlay, job1 / "export", user_name, user_pass, args.real_name, args.auto_login, args.skip_setup)

        # Step 3: Format sparse <gib> GiB raw APFS container with mkapfs and exact Volume UUID
        data_raw = work / "data.raw"
        size_bytes = args.gib * (1 << 30)
        with data_raw.open("wb") as f:
            f.truncate(size_bytes)
        vol_uuid_str = str(args.volume_uuid).upper()
        print(f"[2/4] Formatting {args.gib} GiB sparse APFS Data volume (UUID={vol_uuid_str})...", flush=True)
        subprocess.run([str(MKAPFS), "-L", "Data", "-u", vol_uuid_str, str(data_raw)], check=True)

        # Step 4: Populate APFS Data volume inside Linux APFS RW VM (KEEP real files, symlink rest)
        (job2 / "job.sh").write_text(f"""#!/bin/sh
set -eu
mkdir -p /mnt/os /mnt/data
MOUNTED=0
for dev in /dev/vda /dev/vda1 /dev/vda2 /dev/vda3; do
    [ -b "$dev" ] || continue
    if mount -t apfs -o ro,vol=0 "$dev" /mnt/os 2>/dev/null; then
        if [ -f /mnt/os/sbin/launchd ] && [ -d /mnt/os/System/Library/Templates/Data ]; then
            MOUNTED=1
            break
        fi
        umount /mnt/os
    fi
done
[ "$MOUNTED" = "1" ] || {{ echo "FATAL: OS mount failed"; exit 1; }}
mount -t apfs -o readwrite,vol=0 /dev/vdb /mnt/data

TPL="/mnt/os/System/Library/Templates/Data"
# 1. Copy KEEP trees as real files preserving numeric uid/gid/mode/symlinks
for keep in private Users Library/Preferences Library/Keychains; do
    if [ -e "$TPL/$keep" ]; then
        mkdir -p "/mnt/data/$(dirname "$keep")"
        rsync -aH --numeric-ids "$TPL/$keep" "/mnt/data/$(dirname "$keep")/"
    fi
done

# 2. Link top-level READONLY signed bundles to template directory
mkdir -p /mnt/data/Library "/mnt/data/Library/Application Support"
for rodir in "Library/Apple" "Library/Application Support/Apple" "Library/Documentation" "Library/WebServer"; do
    if [ -d "$TPL/$rodir" ]; then
        rm -rf "/mnt/data/$rodir"
        ln -s "/System/Library/Templates/Data/$rodir" "/mnt/data/$rodir"
    fi
done

# 3. Mirror remaining directory skeleton and symlink regular files outside KEEP & READONLY
cd "$TPL"
find . -mindepth 1 \\
    \\( -path './private' -o -path './Users' -o -path './Library/Preferences' -o -path './Library/Keychains' \\
       -o -path './Library/Apple' -o -path './Library/Application Support/Apple' \\
       -o -path './Library/Documentation' -o -path './Library/WebServer' \\) -prune \\
    -o -print | while IFS= read -r rel; do
    rel="${{rel#./}}"
    src="$TPL/$rel"
    dst="/mnt/data/$rel"
    if [ -L "$src" ]; then
        target="$(readlink "$src")"
        mkdir -p "$(dirname "$dst")"
        ln -sfn "$target" "$dst"
    elif [ -d "$src" ]; then
        mkdir -p "$dst"
    elif [ -f "$src" ]; then
        mkdir -p "$(dirname "$dst")"
        ln -sfn "/System/Library/Templates/Data/$rel" "$dst"
    fi
done

# 4. Ensure essential runtime dirs exist
for d in tmp log run vm folders db/dslocal/nodes/Default; do
    mkdir -p "/mnt/data/private/var/$d"
done
mkdir -p /mnt/data/private/tmp /mnt/data/System /mnt/data/Library/GPUBundles
chmod 1777 /mnt/data/private/var/tmp /mnt/data/private/tmp
ln -sfn /System/Cryptexes /mnt/data/System/Cryptexes

# 5. Apply host-prepared setup/user/autologin overlay WITHOUT clobbering existing
#    directory uid/gid/mode (rsync -a from 9p host would set uid 1000 & mode 0755
#    on /, private, var, db, dslocal, nodes, Default, users, groups, breaking
#    opendirectoryd which requires root:wheel 0700 on Default/users/groups!).
install -d -o 0 -g 0 -m 755 "/mnt/data/Library/Managed Preferences"
if [ -f /work/overlay/private/var/db/.AppleSetupDone ]; then
    install -o 0 -g 0 -m 644 /work/overlay/private/var/db/.AppleSetupDone /mnt/data/private/var/db/.AppleSetupDone
fi
if [ -f "/work/overlay/Library/Managed Preferences/com.apple.SetupAssistant.managed.plist" ]; then
    install -o 0 -g 0 -m 644 "/work/overlay/Library/Managed Preferences/com.apple.SetupAssistant.managed.plist" \\
        "/mnt/data/Library/Managed Preferences/com.apple.SetupAssistant.managed.plist"
fi
install -o 0 -g 0 -m 600 "/work/overlay/private/var/db/dslocal/nodes/Default/users/{user_name}.plist" \\
    "/mnt/data/private/var/db/dslocal/nodes/Default/users/{user_name}.plist"
install -o 0 -g 0 -m 600 /work/overlay/private/var/db/dslocal/nodes/Default/groups/admin.plist \\
    /mnt/data/private/var/db/dslocal/nodes/Default/groups/admin.plist
install -o 0 -g 0 -m 600 /work/overlay/private/var/db/dslocal/nodes/Default/groups/staff.plist \\
    /mnt/data/private/var/db/dslocal/nodes/Default/groups/staff.plist
if [ -f /work/overlay/Library/Preferences/com.apple.loginwindow.plist ]; then
    install -o 0 -g 0 -m 644 /work/overlay/Library/Preferences/com.apple.loginwindow.plist \\
        /mnt/data/Library/Preferences/com.apple.loginwindow.plist
    install -o 0 -g 0 -m 600 /work/overlay/private/etc/kcpassword /mnt/data/private/etc/kcpassword
fi
chown 0:0 /mnt/data /mnt/data/Library /mnt/data/Library/Preferences /mnt/data/private /mnt/data/private/etc /mnt/data/private/var /mnt/data/private/var/db /mnt/data/private/var/db/dslocal /mnt/data/private/var/db/dslocal/nodes /mnt/data/private/var/db/dslocal/nodes/Default /mnt/data/private/var/db/dslocal/nodes/Default/users /mnt/data/private/var/db/dslocal/nodes/Default/groups
chmod 700 /mnt/data/private/var/db/dslocal/nodes/Default /mnt/data/private/var/db/dslocal/nodes/Default/users /mnt/data/private/var/db/dslocal/nodes/Default/groups
BAD_UID="$(find /mnt/data -user 1000 2>/dev/null | head -n 5 || true)"
if [ -n "$BAD_UID" ]; then
    echo "FATAL: uid 1000 leaked into Data seed:"
    echo "$BAD_UID"
    exit 1
fi
ls -lan /mnt/data/private/var/db/dslocal/nodes/Default

# 6. Create user home from User Template with .skipbuddy
USER_HOME="/mnt/data/Users/{user_name}"
mkdir -p "$USER_HOME"
for part in Non_localized English.lproj; do
    if [ -d "$TPL/Library/User Template/$part" ]; then
        rsync -aH "$TPL/Library/User Template/$part/" "$USER_HOME/"
    fi
done
touch "$USER_HOME/.skipbuddy"
chown -R 501:20 "$USER_HOME"
chmod 750 "$USER_HOME"
for priv in Desktop Documents Downloads Library Movies Music Pictures; do
    [ -d "$USER_HOME/$priv" ] && chmod 700 "$USER_HOME/$priv"
done

sync
cd /
df -h /mnt/data
umount /mnt/data
umount /mnt/os
echo "JOB2_DATA_SEED_OK"
""", encoding="utf-8")
        print("[3/4] Populating APFS Data seed inside Linux APFS RW VM...", flush=True)
        run_apfs_vm(job2, [(args.os_raw, True), (data_raw, False)])

        print("[4/4] Verifying APFS integrity with apfsck & packing .dbr...", flush=True)
        subprocess.run([str(APFSCK), "-u", str(data_raw)], check=True)
        packed_ramdisk.pack(data_raw, args.output)
        print(json.dumps({
            "output": str(args.output),
            "bytes": args.output.stat().st_size,
            "volume_uuid": vol_uuid_str,
            "gib": args.gib,
            "user": user_name,
        }, indent=2))


if __name__ == "__main__":
    main()
