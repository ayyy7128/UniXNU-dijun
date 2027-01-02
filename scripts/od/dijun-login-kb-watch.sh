#!/bin/sh
# SPDX-License-Identifier: BSD-2-Clause-Patent
# dijun-login-kb-watch.sh — LoginWindow virtual keyboard launcher & guardian for Xiaomi 15S Pro (dijun).
# Waits for the macOS boot loading screen ("Installer Progress") to finish and the Lock Screen
# to settle before launching dijun-login-kb, then keeps AssistiveControl alive while on LoginWindow.
PATH=/usr/bin:/bin:/usr/sbin:/sbin
LOG=/tmp/dijun-login-kb.log

log() {
    printf '%s [dijun-login-kb] %s\n' "$(date '+%Y-%m-%d %H:%M:%S')" "$1" >> "$LOG" 2>/dev/null || true
}

# 1. Wait for boot loading progress screen ("Installer Progress") to finish (max 45s)
saw_progress=0
i=0
while [ "$i" -lt 45 ]; do
    if /usr/bin/pgrep -x "Installer Progress" >/dev/null 2>&1; then
        if [ "$saw_progress" -eq 0 ]; then
            saw_progress=1
            log "waiting for Installer Progress to finish..."
        fi
        sleep 1
        i=$((i + 1))
    else
        break
    fi
done

# Give loginwindow time to finish transitioning from loading screen to Lock Screen UI
if [ "$saw_progress" -eq 1 ]; then
    log "Installer Progress exited after ${i}s; waiting 5s for Lock Screen to settle"
    sleep 5
else
    log "Installer Progress not observed; waiting 10s for Lock Screen to settle"
    sleep 10
fi

# 2. Disable AssistiveControl auto-hide / inactivity fade
/usr/bin/defaults write com.apple.universalaccess virtualKeyboardHideEnabled -bool false 2>/dev/null || true
/usr/bin/defaults write com.apple.universalaccess virtualKeyboardHideOutput -bool false 2>/dev/null || true
/usr/bin/defaults write com.apple.AssistiveControl virtualKeyboardHideEnabled -bool false 2>/dev/null || true

launch_kb() {
    reason="$1"
    log "invoking dijun-login-kb ($reason)"
    /Library/PrivilegedHelperTools/dijun-login-kb >/dev/null 2>&1 || true
    sleep 2
    if ! /usr/bin/pgrep -x AssistiveControl >/dev/null 2>&1; then
        log "AssistiveControl not running after dijun-login-kb; opening AssistiveControl.app directly"
        /usr/bin/open /System/Library/CoreServices/AssistiveControl.app >/dev/null 2>&1 || true
        sleep 2
    fi
    if ! /usr/bin/pgrep -x AssistiveControl >/dev/null 2>&1; then
        log "AssistiveControl still absent; cycling universalaccessd and retrying dijun-login-kb"
        /usr/bin/killall universalaccessd >/dev/null 2>&1 || true
        sleep 2
        /Library/PrivilegedHelperTools/dijun-login-kb >/dev/null 2>&1 || true
    fi
    pid="$(/usr/bin/pgrep -x AssistiveControl 2>/dev/null | /usr/bin/head -n 1 || true)"
    log "post-launch AssistiveControl pid=${pid:-none}"
}

# 3. If an early pre-LockScreen AssistiveControl was left behind, respawn it on top of Lock Screen
if /usr/bin/pgrep -x AssistiveControl >/dev/null 2>&1; then
    log "restarting pre-LockScreen AssistiveControl so window appears above Lock Screen"
    /usr/bin/killall AssistiveControl >/dev/null 2>&1 || true
    sleep 1
fi
launch_kb "initial-lockscreen"

# 4. Watchdog loop while still on LoginWindow (exits cleanly once a desktop user logs in)
checks=0
while [ "$checks" -lt 180 ]; do
    sleep 3
    checks=$((checks + 1))
    con_user="$(/usr/bin/stat -f '%Su' /dev/console 2>/dev/null || true)"
    case "$con_user" in
        ''|root|loginwindow|_windowserver) ;;
        *)
            log "user '$con_user' logged in; exiting LoginWindow guardian"
            exit 0
            ;;
    esac
    if ! /usr/bin/pgrep -x AssistiveControl >/dev/null 2>&1; then
        launch_kb "watchdog-respawn-#${checks}"
    fi
done
exit 0
