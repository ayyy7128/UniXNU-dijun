#!/bin/sh
# SPDX-License-Identifier: BSD-2-Clause-Patent
# dijun-login-kb-watch.sh — Minimal, safe LoginWindow virtual keyboard launcher for Xiaomi 15S Pro (dijun).
# Waits for the boot loading screen ("Installer Progress") to finish and the Lock Screen
# to settle before invoking dijun-login-kb. Never kills or restarts system daemons.
PATH=/usr/bin:/bin:/usr/sbin:/sbin

# 1. Wait for boot loading progress screen ("Installer Progress") to finish (max 45s)
saw_progress=0
i=0
while [ "$i" -lt 45 ]; do
    if /usr/bin/pgrep -x "Installer Progress" >/dev/null 2>&1; then
        saw_progress=1
        sleep 1
        i=$((i + 1))
    else
        break
    fi
done

# 2. Wait for loginwindow Lock Screen UI to finish appearing
if [ "$saw_progress" -eq 1 ]; then
    sleep 5
else
    sleep 8
fi

# 3. Gently enable Accessibility Virtual Keyboard (retry up to 4 times if AssistiveControl is not yet running)
for attempt in 1 2 3 4; do
    con_user="$(/usr/bin/stat -f '%Su' /dev/console 2>/dev/null || true)"
    case "$con_user" in
        ''|root|loginwindow|_windowserver) ;;
        *) exit 0 ;;
    esac
    if ! /usr/bin/pgrep -x AssistiveControl >/dev/null 2>&1; then
        /Library/PrivilegedHelperTools/dijun-login-kb >/dev/null 2>&1 || true
    fi
    sleep 5
done
exit 0
