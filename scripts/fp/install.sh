#!/bin/sh
# Install Xiaomi Pad 7 Ultra (jinghu) full fingerprint suite from built output directory.
set -eu
[ "$(id -u)" = 0 ] || { echo "Root required (run with sudo)"; exit 1; }

base=${1:-/tmp/jinghu_fp_out}
helper=/Library/PrivilegedHelperTools/org.unixnu.jinghu-fingerprint
plugin=/Library/Security/SecurityAgentPlugins
db=/var/db/jinghu-fp

for f in jinghu-fp-cli jinghu-fp-manager pam_jinghu_fp.so jinghu-fp-login-policy bootstrap.sh org.unixnu.jinghu-fingerprint.plist; do
    [ -e "$base/$f" ] || { echo "Missing $base/$f"; exit 1; }
done
for b in "Xiaomi Fingerprint.app" "JinghuFingerprint.bundle"; do
    [ -d "$base/$b" ] || { echo "Missing $base/$b"; exit 1; }
done

codesign --verify --strict "$base/jinghu-fp-cli"
codesign --verify --strict "$base/jinghu-fp-manager"
codesign --verify --strict "$base/pam_jinghu_fp.so"
codesign --verify --strict "$base/jinghu-fp-login-policy"
codesign --verify --strict "$base/JinghuFingerprint.bundle"
codesign --verify --strict "$base/Xiaomi Fingerprint.app"

install -d -o root -g wheel -m 755 "$helper"
install -d -o root -g wheel -m 755 "$plugin"
install -d -o root -g wheel -m 755 /usr/local/bin /usr/local/lib/pam
install -d -o root -g wheel -m 700 "$db"

install -o root -g wheel -m 755 "$base/jinghu-fp-cli" "$helper/jinghu-fp-cli"
install -o root -g wheel -m 755 "$base/jinghu-fp-manager" "$helper/jinghu-fp-manager"
install -o root -g wheel -m 755 "$base/pam_jinghu_fp.so" "$helper/pam_jinghu_fp.so"
install -o root -g wheel -m 755 "$base/pam_jinghu_fp.so" /usr/local/lib/pam/pam_jinghu_fp.so
install -o root -g wheel -m 755 "$base/jinghu-fp-login-policy" "$helper/jinghu-fp-login-policy"
install -o root -g wheel -m 755 "$base/bootstrap.sh" "$helper/bootstrap.sh"
ln -sf "$helper/jinghu-fp-cli" /usr/local/bin/jinghu-fp-cli

rm -rf "$plugin/JinghuFingerprint.bundle"
ditto "$base/JinghuFingerprint.bundle" "$plugin/JinghuFingerprint.bundle"
chown -R root:wheel "$plugin/JinghuFingerprint.bundle"
chmod -R go-w "$plugin/JinghuFingerprint.bundle"

rm -rf "/Applications/Xiaomi Fingerprint.app"
ditto "$base/Xiaomi Fingerprint.app" "/Applications/Xiaomi Fingerprint.app"
chown -R root:wheel "/Applications/Xiaomi Fingerprint.app"
chmod -R go-w "/Applications/Xiaomi Fingerprint.app"

# Bind owner_uid once if missing (preserve existing owner and enrolled reefs.bin)
if [ ! -e "$db/owner_uid" ]; then
    uid=$(stat -f '%u' /dev/console 2>/dev/null || echo 501)
    if [ "$uid" -lt 500 ] || [ "$uid" -ge 65534 ]; then
        uid=$(id -u unixnu 2>/dev/null || echo 501)
    fi
    printf '%s\n' "$uid" > "$db/owner_uid"
    chown root:wheel "$db/owner_uid"
    chmod 600 "$db/owner_uid"
fi

# Update /etc/pam.d/sudo_local cleanly
tmp=$(mktemp /etc/pam.d/.jinghu-fp.XXXXXX)
{
    echo '# BEGIN jinghu fingerprint'
    echo "auth sufficient $helper/pam_jinghu_fp.so"
    echo '# END jinghu fingerprint'
} > "$tmp"
chown root:wheel "$tmp"
chmod 644 "$tmp"
mv "$tmp" /etc/pam.d/sudo_local

# Install & restart LaunchDaemon
install -o root -g wheel -m 644 "$base/org.unixnu.jinghu-fingerprint.plist" /Library/LaunchDaemons/org.unixnu.jinghu-fingerprint.plist
launchctl bootout system/org.unixnu.jinghu-fingerprint 2>/dev/null || true
sleep 1
launchctl bootstrap system /Library/LaunchDaemons/org.unixnu.jinghu-fingerprint.plist

echo "INSTALL_OK"
