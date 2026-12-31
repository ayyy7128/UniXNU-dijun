#!/usr/bin/env python3
"""Build, 16K-sign, install, and launch DijunStatus.app + updated jinghu-fp-cli on Xiaomi 15S Pro (dijun)."""
import sys
from pathlib import Path
import paramiko

HOST = sys.argv[1] if len(sys.argv) > 1 else "192.168.137.X"
USER = "unixnu"
KEY = str(Path.home() / ".ssh" / "id_ed25519")
SRC_STATUS = Path(r"F:\WOA\dijun_macos\UniXNU-dijun\scripts\status\DijunStatus.swift")
SRC_OTA = Path(r"F:\WOA\dijun_macos\UniXNU-dijun\scripts\status\dijun_ota_updater.pl")
SRC_CLI = Path(r"F:\WOA\dijun_macos\scripts\fp\jinghu-fp-cli.c")
SRC_BRIDGE = Path(r"F:\WOA\dijun_macos\scripts\fp\native_touchid\jinghu_goodix_bridge.c")
SRC_HDR = Path(r"F:\WOA\dijun_macos\scripts\fp\native_touchid\sheng_fpc_bridge.h")


def main() -> None:
    ssh = paramiko.SSHClient()
    ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    ssh.connect(HOST, username=USER, key_filename=KEY, timeout=12)

    def run(cmd: str, timeout: int = 180):
        _, out, err = ssh.exec_command(cmd, timeout=timeout)
        rc = out.channel.recv_exit_status()
        return rc, out.read().decode("utf-8", "replace"), err.read().decode("utf-8", "replace")

    try:
        rc, out, _ = run("ioreg -rd1 -c IOPlatformExpertDevice | grep compatible", timeout=15)
        assert rc == 0 and "o2s" in out.lower() and "jinghu" not in out.lower(), f"Not dijun: {out}"
        print(f"[OK] Target verified as dijun: {HOST}")

        run("rm -rf /tmp/dijun_status_build && mkdir -p /tmp/dijun_status_build")
        sftp = ssh.open_sftp()
        sftp.put(str(SRC_STATUS), "/tmp/dijun_status_build/DijunStatus.swift")
        sftp.put(str(SRC_OTA), "/tmp/dijun_status_build/dijun_ota_updater.pl")
        sftp.put(str(SRC_CLI), "/tmp/dijun_status_build/jinghu-fp-cli.c")
        sftp.put(str(SRC_BRIDGE), "/tmp/dijun_status_build/jinghu_goodix_bridge.c")
        sftp.put(str(SRC_HDR), "/tmp/dijun_status_build/sheng_fpc_bridge.h")
        sftp.close()

        build_cmd = r"""
set -eu
cd /tmp/dijun_status_build
SDK=$(xcrun --show-sdk-path)
echo "SDK=$SDK"

# 1. Build & verify updated jinghu-fp-cli + compile-check jinghu_goodix_bridge.c
clang -Wall -Wextra -Werror -O2 -arch arm64 -mmacosx-version-min=13.0 -isysroot "$SDK" jinghu-fp-cli.c -o jinghu-fp-cli
codesign --force --sign - --pagesize 16384 --identifier org.unixnu.jinghu.fp.cli jinghu-fp-cli
codesign --verify --strict jinghu-fp-cli

clang -Wall -Wextra -Werror -O2 -arch arm64e -mmacosx-version-min=15.0 -isysroot "$SDK" -I. -c jinghu_goodix_bridge.c -o jinghu_goodix_bridge.o
echo "[OK] jinghu_goodix_bridge.c compile-checked with -Werror"

# 2. Build DijunStatus.app (v1.1 with embedded OTA updater)
perl -c dijun_ota_updater.pl
APP="/tmp/dijun_status_build/DijunStatus.app"
mkdir -p "$APP/Contents/MacOS" "$APP/Contents/Resources"
install -m 755 dijun_ota_updater.pl "$APP/Contents/Resources/dijun_ota_updater.pl"
swiftc -O -target arm64-apple-macosx14.0 -sdk "$SDK" \
  -framework AppKit -framework CoreAudio -framework CoreGraphics \
  -framework CryptoKit -framework IOKit -framework Metal -framework QuartzCore \
  -framework UniformTypeIdentifiers \
  DijunStatus.swift -o "$APP/Contents/MacOS/DijunStatus"

cat > "$APP/Contents/Info.plist" << "PLIST"
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
  <key>CFBundleIdentifier</key>
  <string>org.unixnu.dijun.status</string>
  <key>CFBundleName</key>
  <string>DijunStatus</string>
  <key>CFBundleDisplayName</key>
  <string>Xiaomi 15S Pro 硬件助手</string>
  <key>CFBundleExecutable</key>
  <string>DijunStatus</string>
  <key>CFBundlePackageType</key>
  <string>APPL</string>
  <key>CFBundleVersion</key>
  <string>2</string>
  <key>CFBundleShortVersionString</key>
  <string>1.1</string>
  <key>LSMinimumSystemVersion</key>
  <string>14.0</string>
  <key>LSUIElement</key>
  <true/>
  <key>NSHighResolutionCapable</key>
  <true/>
</dict>
</plist>
PLIST

codesign --force --sign - --pagesize 16384 --identifier org.unixnu.dijun.status "$APP"
codesign --verify --strict "$APP"
echo "[OK] DijunStatus.app v1.1 built & 16K-signed"
perl "$APP/Contents/Resources/dijun_ota_updater.pl" --status

# 3. Install jinghu-fp-cli, DijunStatus.app, and LaunchAgent
sudo -S sh -c '
  install -o root -g wheel -m 755 /tmp/dijun_status_build/jinghu-fp-cli /usr/local/bin/jinghu-fp-cli
  pkill -x DijunStatus 2>/dev/null || true
  rm -rf /Applications/DijunStatus.app
  cp -R /tmp/dijun_status_build/DijunStatus.app /Applications/DijunStatus.app
  chown -R root:wheel /Applications/DijunStatus.app
  chmod -R a+rX /Applications/DijunStatus.app

  cat > /Library/LaunchAgents/org.unixnu.dijun-status.plist << "LAPLIST"
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
  <key>Label</key>
  <string>org.unixnu.dijun-status</string>
  <key>ProgramArguments</key>
  <array>
    <string>/Applications/DijunStatus.app/Contents/MacOS/DijunStatus</string>
    <string>--menubar-only</string>
  </array>
  <key>RunAtLoad</key>
  <true/>
  <key>KeepAlive</key>
  <false/>
  <key>LimitLoadToSessionType</key>
  <array>
    <string>Aqua</string>
  </array>
</dict>
</plist>
LAPLIST
  chown root:wheel /Library/LaunchAgents/org.unixnu.dijun-status.plist
  chmod 644 /Library/LaunchAgents/org.unixnu.dijun-status.plist
  plutil -lint /Library/LaunchAgents/org.unixnu.dijun-status.plist
'

# 4. Launch DijunStatus visibly in current Aqua desktop session
UID_NUM=$(id -u)
launchctl bootout "gui/$UID_NUM/org.unixnu.dijun-status" 2>/dev/null || true
launchctl bootstrap "gui/$UID_NUM" /Library/LaunchAgents/org.unixnu.dijun-status.plist 2>/dev/null || true
# Open the dashboard window immediately so user sees it right away
open -a /Applications/DijunStatus.app
sleep 2
ps aux | grep -E 'DijunStatus|biometrickitd|dijun-fod-overlay' | grep -v grep
rm -rf /tmp/dijun_status_build
"""
        rc, out, err = run(build_cmd, timeout=180)
        print(out)
        if err:
            print("STDERR:\n" + err)
        if rc != 0:
            raise SystemExit(rc)
    finally:
        ssh.close()


if __name__ == "__main__":
    main()
