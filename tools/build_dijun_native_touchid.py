#!/usr/bin/env python3
"""Build & 16K-sign Native Touch ID biometrickitd + fixed ultrasonic jinghu-fp-cli on dijun."""
import hashlib
import struct
import sys
from pathlib import Path
import paramiko

HOST = sys.argv[1] if len(sys.argv) > 1 else "192.168.137.X"
USER = "unixnu"
KEY = str(Path.home() / ".ssh" / "id_ed25519")
SRC_NTID = Path(r"F:\WOA\dijun_macos\scripts\fp\native_touchid")
SRC_CLI = Path(r"F:\WOA\dijun_macos\scripts\fp\jinghu-fp-cli.c")
OUT_BIN = SRC_NTID / "dijun-biometricd"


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
    ssh = paramiko.SSHClient()
    ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    ssh.connect(HOST, username=USER, key_filename=KEY, timeout=12)

    def run(cmd: str, timeout: int = 120):
        _, out, err = ssh.exec_command(cmd, timeout=timeout)
        rc = out.channel.recv_exit_status()
        return rc, out.read().decode("utf-8", "replace"), err.read().decode("utf-8", "replace")

    try:
        rc, out, _ = run("ioreg -rd1 -c IOPlatformExpertDevice | grep compatible", timeout=15)
        assert rc == 0 and "o2s" in out.lower() and "jinghu" not in out.lower(), f"Not dijun: {out}"
        print(f"[OK] Target verified: {HOST}")

        run("rm -rf /tmp/dijun_ntid && mkdir -p /tmp/dijun_ntid/stubs/BiometricKit.framework /tmp/dijun_ntid/stubs/BiometricSupport.framework")
        sftp = ssh.open_sftp()
        for p in SRC_NTID.rglob("*"):
            if p.is_file() and p.name not in ("jinghu-biometricd", "dijun-biometricd"):
                rel = p.relative_to(SRC_NTID).as_posix()
                sftp.put(str(p), f"/tmp/dijun_ntid/{rel}")
        sftp.put(str(SRC_CLI), "/tmp/dijun_ntid/jinghu-fp-cli.c")
        sftp.close()

        build_cmd = r"""
set -eu
cd /tmp/dijun_ntid
SDK=$(xcrun --show-sdk-path)
echo "SDK=$SDK"

clang -Wall -Wextra -Werror -O2 -arch arm64 -mmacosx-version-min=13.0 -isysroot "$SDK" jinghu-fp-cli.c -o jinghu-fp-cli
codesign --force --sign - --pagesize 16384 --identifier org.unixnu.jinghu.fp.cli jinghu-fp-cli
codesign --verify --strict jinghu-fp-cli

swiftc -O -target arm64-apple-macosx14.0 -sdk "$SDK" -framework Cocoa DijunFodOverlay.swift -o dijun-fod-overlay
codesign --force --sign - --pagesize 16384 --identifier org.unixnu.dijun.fod-overlay dijun-fod-overlay
codesign --verify --strict dijun-fod-overlay

clang -O2 -arch arm64e -mmacosx-version-min=15.0 -isysroot "$SDK" \
  -fobjc-arc -Wall -Wextra -Wno-unused-parameter -Wno-deprecated-declarations \
  -I. -Fstubs \
  jinghu_biometricd.m jinghu_goodix_bridge.c \
  -framework BiometricKit -framework BiometricSupport \
  -framework Foundation -framework AppKit -framework CoreGraphics -framework IOKit \
  -lobjc \
  -o biometrickitd
strip -x biometrickitd
codesign --force --sign - --pagesize 16384 \
  --identifier org.unixnu.jinghu.fp.biometrickitd \
  --entitlements entitlements.plist \
  biometrickitd
codesign --verify --strict biometrickitd
otool -hv biometrickitd
codesign -dvv biometrickitd 2>&1 | grep -E 'Identifier|CDHash|Page size|Format|Signature'

sudo -S sh -c '
  install -o root -g wheel -m 755 /tmp/dijun_ntid/jinghu-fp-cli /usr/local/bin/jinghu-fp-cli
  install -o root -g wheel -m 755 /tmp/dijun_ntid/dijun-fod-overlay /usr/local/bin/dijun-fod-overlay
  cat > /Library/LaunchAgents/org.unixnu.dijun-fod-overlay.plist << "PLIST"
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
  <key>Label</key>
  <string>org.unixnu.dijun-fod-overlay</string>
  <key>ProgramArguments</key>
  <array>
    <string>/usr/local/bin/dijun-fod-overlay</string>
  </array>
  <key>RunAtLoad</key>
  <true/>
  <key>KeepAlive</key>
  <true/>
  <key>LimitLoadToSessionType</key>
  <array>
    <string>Aqua</string>
    <string>LoginWindow</string>
  </array>
</dict>
</plist>
PLIST
  chown root:wheel /Library/LaunchAgents/org.unixnu.dijun-fod-overlay.plist
  chmod 644 /Library/LaunchAgents/org.unixnu.dijun-fod-overlay.plist

  echo "=== TEST CLI INIT WITH UPDATE_BASE ==="
  /usr/local/bin/jinghu-fp-cli init --force
  echo "=== TEST CLI LIST ==="
  /usr/local/bin/jinghu-fp-cli list
  echo "=== CHECK MITEE UPDATE_BASE LOG ==="
  sysctl -n kern.jinghu_mitee_log | grep -E "request token|base|update_base|err=" | tail -n 30
'
"""
        rc, out, err = run(build_cmd, timeout=120)
        print(out)
        if err:
            print("STDERR:\n" + err)
        if rc != 0:
            raise SystemExit(rc)

        sftp = ssh.open_sftp()
        sftp.get("/tmp/dijun_ntid/biometrickitd", str(OUT_BIN))
        sftp.close()
        cdhash = extract_cdhash(OUT_BIN)
        print(f"[PASS] Downloaded {OUT_BIN} ({OUT_BIN.stat().st_size:,} B), CDHash={cdhash}")
    finally:
        ssh.close()


if __name__ == "__main__":
    main()
