#!/bin/sh
# Uninstall Xiaomi Pad 7 Ultra (jinghu) fingerprint suite (preserves /var/db/jinghu-fp/reefs.bin).
set -eu
[ "$(id -u)" = 0 ] || { echo "Root required"; exit 1; }

helper=/Library/PrivilegedHelperTools/org.unixnu.jinghu-fingerprint
if [ -x "$helper/jinghu-fp-login-policy" ]; then
    "$helper/jinghu-fp-login-policy" --disable || true
fi

launchctl bootout system/org.unixnu.jinghu-fingerprint 2>/dev/null || true
rm -f /Library/LaunchDaemons/org.unixnu.jinghu-fingerprint.plist
rm -f /var/run/org.unixnu.jinghu-fingerprint.sock
rm -rf '/Applications/Xiaomi Fingerprint.app'
rm -rf /Library/Security/SecurityAgentPlugins/JinghuFingerprint.bundle
rm -rf "$helper"
rm -f /usr/local/lib/pam/pam_jinghu_fp.so /usr/local/bin/jinghu-fp-cli
rm -f /var/db/jinghu-fp/screensaver_enabled

if [ -f /etc/pam.d/sudo_local ]; then
    tmp=$(mktemp /etc/pam.d/.jinghu-fp.XXXXXX)
    awk '/^# BEGIN jinghu fingerprint$/{skip=1;next}/^# END jinghu fingerprint$/{skip=0;next}!skip' /etc/pam.d/sudo_local > "$tmp"
    chown root:wheel "$tmp"
    chmod 644 "$tmp"
    mv "$tmp" /etc/pam.d/sudo_local
fi

echo "UNINSTALL_OK (enrolled DB preserved in /var/db/jinghu-fp)"
