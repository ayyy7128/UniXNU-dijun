#!/usr/bin/env python3
"""Build, 16K-sign, extract CDHash, and deploy dijun-login-kb on Xiaomi 15S Pro (dijun).

Note: Because dijun-login-kb is built as arm64e (16 KiB pages), its 20-byte CodeDirectory
CDHash MUST be registered in mod[3] of kernel.macho.trustcache via tools/update_jinghu_trustcache.py
before macOS AMFI will permit execution on the LoginWindow screen.
"""
import argparse
import hashlib
import struct
import subprocess
import sys
from pathlib import Path

try:
    import paramiko
except ImportError:
    paramiko = None

REPO_ROOT = Path(__file__).resolve().parent.parent
SRC_C = REPO_ROOT / "scripts" / "od" / "dijun_login_kb.c"
SRC_WATCH = REPO_ROOT / "scripts" / "od" / "dijun-login-kb-watch.sh"
SRC_PLIST = REPO_ROOT / "scripts" / "od" / "org.unixnu.dijun-login-keyboard.plist"
SRC_DESKTOP_WATCH = REPO_ROOT / "scripts" / "od" / "dijun-desktop-kb-watch.sh"
SRC_DESKTOP_PLIST = REPO_ROOT / "scripts" / "od" / "org.unixnu.dijun-desktop-keyboard.plist"
TC_TOOL = REPO_ROOT / "tools" / "update_jinghu_trustcache.py"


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
    raise RuntimeError("No CodeDirectory found in Mach-O binary")


def main() -> None:
    ap = argparse.ArgumentParser(description="Build & deploy dijun-login-kb on Xiaomi 15S Pro (dijun)")
    ap.add_argument("host", nargs="?", default="192.168.137.X", help="SSH host/IP of dijun running macOS")
    ap.add_argument("--user", default="unixnu", help="SSH username")
    ap.add_argument("--key", default=str(Path.home() / ".ssh" / "id_ed25519"), help="SSH private key path")
    ap.add_argument("--out", default=str(REPO_ROOT / "out" / "dijun-login-kb"), help="Local output binary path")
    ap.add_argument("--trustcache-in", default="", help="Optional input kernel.macho.trustcache to patch")
    ap.add_argument("--trustcache-out", default="", help="Optional output kernel.macho.trustcache path")
    args = ap.parse_args()

    if paramiko is None:
        raise SystemExit("paramiko is required: pip install paramiko")

    out_bin = Path(args.out)
    out_bin.parent.mkdir(parents=True, exist_ok=True)

    ssh = paramiko.SSHClient()
    ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    ssh.connect(args.host, username=args.user, key_filename=args.key, timeout=12)

    def run(cmd: str, timeout: int = 120):
        _, out, err = ssh.exec_command(cmd, timeout=timeout)
        rc = out.channel.recv_exit_status()
        return rc, out.read().decode("utf-8", "replace"), err.read().decode("utf-8", "replace")

    try:
        rc, out, _ = run("ioreg -rd1 -c IOPlatformExpertDevice | grep compatible", timeout=15)
        assert rc == 0 and "o2s" in out.lower() and "jinghu" not in out.lower(), f"Not dijun: {out}"
        print(f"[OK] Target verified as dijun: {args.host}")

        run("rm -rf /tmp/dijun_login_kb && mkdir -p /tmp/dijun_login_kb")
        sftp = ssh.open_sftp()
        sftp.put(str(SRC_C), "/tmp/dijun_login_kb/dijun_login_kb.c")
        sftp.put(str(SRC_WATCH), "/tmp/dijun_login_kb/dijun-login-kb-watch.sh")
        sftp.put(str(SRC_PLIST), "/tmp/dijun_login_kb/org.unixnu.dijun-login-keyboard.plist")
        sftp.put(str(SRC_DESKTOP_WATCH), "/tmp/dijun_login_kb/dijun-desktop-kb-watch.sh")
        sftp.put(str(SRC_DESKTOP_PLIST), "/tmp/dijun_login_kb/org.unixnu.dijun-desktop-keyboard.plist")
        sftp.close()

        build_cmd = r"""
set -eu
cd /tmp/dijun_login_kb
SDK=$(xcrun --show-sdk-path)
echo "SDK=$SDK"

clang -Wall -Wextra -Werror -O2 -arch arm64e -mmacosx-version-min=15.0 -isysroot "$SDK" \
  dijun_login_kb.c -o dijun-login-kb
strip -x dijun-login-kb
codesign --force --sign - --pagesize 16384 --identifier org.unixnu.dijun-login-kb dijun-login-kb
codesign --verify --strict dijun-login-kb
otool -hv dijun-login-kb
codesign -dvv dijun-login-kb 2>&1 | grep -E 'Identifier|CDHash|Page size|Format|Signature'

sudo -S sh -c '
  install -o root -g wheel -m 755 /tmp/dijun_login_kb/dijun-login-kb /Library/PrivilegedHelperTools/dijun-login-kb
  install -o root -g wheel -m 755 /tmp/dijun_login_kb/dijun-login-kb-watch.sh /Library/PrivilegedHelperTools/dijun-login-kb-watch.sh
  install -o root -g wheel -m 644 /tmp/dijun_login_kb/org.unixnu.dijun-login-keyboard.plist /Library/LaunchAgents/org.unixnu.dijun-login-keyboard.plist
  install -o root -g wheel -m 755 /tmp/dijun_login_kb/dijun-desktop-kb-watch.sh /Library/PrivilegedHelperTools/dijun-desktop-kb-watch.sh
  install -o root -g wheel -m 644 /tmp/dijun_login_kb/org.unixnu.dijun-desktop-keyboard.plist /Library/LaunchAgents/org.unixnu.dijun-desktop-keyboard.plist
  plutil -lint /Library/LaunchAgents/org.unixnu.dijun-login-keyboard.plist
  plutil -lint /Library/LaunchAgents/org.unixnu.dijun-desktop-keyboard.plist
'
"""
        rc, out, err = run(build_cmd, timeout=120)
        print(out)
        if err:
            print("STDERR:\n" + err)
        if rc != 0:
            raise SystemExit(rc)

        sftp = ssh.open_sftp()
        sftp.get("/tmp/dijun_login_kb/dijun-login-kb", str(out_bin))
        sftp.close()
        run("rm -rf /tmp/dijun_login_kb")

        cdhash = extract_cdhash(out_bin)
        print(f"[PASS] Downloaded {out_bin} ({out_bin.stat().st_size:,} B), CDHash={cdhash}")

        if args.trustcache_in:
            tc_in = Path(args.trustcache_in)
            tc_out = Path(args.trustcache_out) if args.trustcache_out else tc_in
            subprocess.check_call([sys.executable, str(TC_TOOL), str(tc_in), str(tc_out), cdhash])
        else:
            print(
                f"[NEXT] Register CDHash in kernel.macho.trustcache:\n"
                f"       python3 {TC_TOOL} <in.trustcache> <out.trustcache> {cdhash}"
            )
    finally:
        ssh.close()


if __name__ == "__main__":
    main()
