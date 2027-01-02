#!/bin/sh
# SPDX-License-Identifier: BSD-2-Clause-Patent
# dijun-desktop-kb-watch.sh — Minimal, safe Aqua desktop virtual keyboard launcher for Xiaomi 15S Pro (dijun).
# Uses the already-trustcached native dijun-login-kb binary (UniversalAccess.framework
# UAVirtualKeyboardSetEnabled(true)) so the native macOS Accessibility Keyboard appears
# automatically and stays fixed on screen after logging into the desktop.
PATH=/usr/bin:/bin:/usr/sbin:/sbin

# Wait briefly for user Aqua session (Dock / WindowServer / universalaccessd) to settle
sleep 3

# Enable Accessibility Virtual Keyboard unconditionally once, then verify/retry for current user
me="$(/usr/bin/id -u 2>/dev/null || echo 501)"
/Library/PrivilegedHelperTools/dijun-login-kb >/dev/null 2>&1 || true

for attempt in 1 2 3 4; do
    sleep 4
    if ! /usr/bin/pgrep -u "$me" -x AssistiveControl >/dev/null 2>&1; then
        /Library/PrivilegedHelperTools/dijun-login-kb >/dev/null 2>&1 || true
    fi
done
exit 0
