#!/bin/sh
# System boot provisioning & daemon launcher for Xiaomi Pad 7 Ultra (jinghu) fingerprint service.
set -eu
[ "$(id -u)" = 0 ] || exit 1

helper=/Library/PrivilegedHelperTools/org.unixnu.jinghu-fingerprint
db=/var/db/jinghu-fp

install -d -o root -g wheel -m 700 "$db"

# Bind owner_uid once to the first regular local admin console account (typically 501).
if [ ! -e "$db/owner_uid" ]; then
    uid=$(stat -f '%u' /dev/console 2>/dev/null || echo 0)
    if [ "$uid" -lt 500 ] || [ "$uid" -ge 65534 ]; then
        uid=$(id -u unixnu 2>/dev/null || echo 0)
    fi
    if [ "$uid" -ge 500 ] && [ "$uid" -lt 65534 ]; then
        user=$(id -nu "$uid")
        if id -Gn "$user" | tr ' ' '\n' | grep -qx admin; then
            printf '%s\n' "$uid" > "$db/owner_uid"
            chown root:wheel "$db/owner_uid"
            chmod 600 "$db/owner_uid"
        fi
    fi
fi

# Warm up Goodix 3956 TA, DL models, and REE_FS in background/foreground at boot.
if [ -x "$helper/jinghu-fp-cli" ]; then
    "$helper/jinghu-fp-cli" init >/var/log/jinghu-fp-init.log 2>&1 || true
fi

# Ensure sudo_local PAM entry points to the protected helper module.
if grep -q sudo_local /etc/pam.d/sudo 2>/dev/null; then
    if ! grep -q '^# BEGIN jinghu fingerprint$' /etc/pam.d/sudo_local 2>/dev/null; then
        tmp=$(mktemp /etc/pam.d/.jinghu-fp.XXXXXX)
        {
            echo '# BEGIN jinghu fingerprint'
            echo "auth sufficient $helper/pam_jinghu_fp.so"
            echo '# END jinghu fingerprint'
        } > "$tmp"
        chown root:wheel "$tmp"
        chmod 644 "$tmp"
        mv "$tmp" /etc/pam.d/sudo_local
    fi
fi

# Synchronize lockscreen SecurityAgent policy with /var/db/jinghu-fp/screensaver_enabled.
if [ -x "$helper/jinghu-fp-login-policy" ]; then
    if [ -f "$db/screensaver_enabled" ] && [ ! -L "$db/screensaver_enabled" ] && [ ! -e "$db/lockscreen_disabled" ]; then
        "$helper/jinghu-fp-login-policy" --enable >/dev/null 2>&1 || true
    else
        "$helper/jinghu-fp-login-policy" --disable >/dev/null 2>&1 || true
    fi
fi

exec "$helper/jinghu-fp-manager" --daemon
