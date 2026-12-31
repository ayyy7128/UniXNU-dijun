#!/bin/sh
# Self-healing watchdog for Xiaomi 15S Pro (dijun) macOS 27.3:
#   1. Early-boot opendirectoryd SystemCache refresh wedges (UID 501 / _trustd)
#      that stall getpwuid/getpwnam and deadlock dasd/cloudd/accountsd/akd.
#   2. Early-boot iconservicesagent ClearCacheOperation <-> tccd.system sandbox
#      XPC deadlock (boot+~15s) that freezes Activity Monitor, Dock, and
#      System Settings tabs (About, Wi-Fi, Network, Control Center, etc.).
PATH=/usr/bin:/bin:/usr/sbin:/sbin
LOG=/var/log/dijun-od-health.log

RESTART_WHITELIST="dasd cloudd accountsd secd akd bird apsd coreduetd duetexpertd nsurlsessiond"

is_whitelisted() {
    case " $RESTART_WHITELIST " in
        *" $1 "*) return 0 ;;
        *) return 1 ;;
    esac
}

list_stuck_od_procs() {
    /usr/bin/odutil show requests 2>/dev/null | /usr/bin/awk '
        /^[0-9]+[[:space:]]+--[[:space:]]+[^[:space:]]+[[:space:]]+--/ {
            cur_pid = $1
            cur_name = $3
            next
        }
        /^[[:space:]]+[0-9]+[[:space:]]+[0-9]+[[:space:]]+[^[:space:]]+[[:space:]]+[0-9]+/ {
            if (cur_pid != "" && ($4 + 0) >= 4000000) {
                print cur_pid, cur_name
            }
        }
    ' | /usr/bin/sort -u
}

probe_lookup_ms() {
    expr="$1"
    /usr/bin/perl -MTime::HiRes=time -e '
        my $t = time;
        my $pid = fork();
        exit 9999 unless defined $pid;
        if ($pid == 0) { eval $ARGV[0]; exit 0; }
        my $deadline = $t + 2.0;
        while (time < $deadline) {
            my $r = waitpid($pid, 1);
            if ($r == $pid) {
                printf "%.0f\n", (time - $t) * 1000;
                exit 0;
            }
            select(undef, undef, undef, 0.02);
        }
        kill 9, $pid;
        waitpid($pid, 0);
        print "2000\n";
    ' "$expr" 2>/dev/null || echo 0
}

# Detect if iconservicesagent is deadlocked in TCCAccessCheck / tccd_send_message
# (early-boot ClearCacheOperation sandbox XPC hang). Sampling takes ~0.5s only
# when an active user iconservicesagent exists; killing it causes launchd to
# respawn a clean worker immediately, unblocking Activity Monitor & Settings.
check_and_heal_iconservices() {
    reason="$1"
    for pid in $(/usr/bin/pgrep -x iconservicesagent 2>/dev/null); do
        case "$pid" in
            ''|*[!0-9]*) continue ;;
        esac
        # Quick 1-second sample to check if ClearCacheOperation is stuck in tccd_send_message
        tmpf="/tmp/.dijun_isa_${pid}.txt"
        /usr/bin/sample "$pid" 1 50 -file "$tmpf" >/dev/null 2>&1 || true
        if [ -f "$tmpf" ]; then
            if /usr/bin/grep -q 'tccd_send_message' "$tmpf" && /usr/bin/grep -q 'ClearCacheOperation\|SLSIconAppearanceConfiguration' "$tmpf"; then
                /bin/kill -9 "$pid" >/dev/null 2>&1 || true
                printf '%s [%s] healed wedged iconservicesagent pid=%s (ClearCacheOperation/tccd_send_message deadlock)\n' \
                    "$(date '+%Y-%m-%d %H:%M:%S')" "$reason" "$pid" >> "$LOG"
            fi
            /bin/rm -f "$tmpf"
        fi
    done
}

# Detect if nehelper is deadlocked in its macOS 27.3 beta self-reentrancy loop
# (nehelper cache manager blocked on NELaunchServices/com.apple.neagent.lsproxy
# while NEHelperCacheCopyAppUUIDMappingForUIDExtended re-enters nehelper), which
# stalls jetpackassetd/App Store/nsurlsessiond with NSURLErrorDomain -1001.
check_and_heal_nehelper() {
    reason="$1"
    for pid in $(/usr/bin/pgrep -x nehelper 2>/dev/null); do
        case "$pid" in
            ''|*[!0-9]*) continue ;;
        esac
        tmpf="/tmp/.dijun_neh_${pid}.txt"
        /usr/bin/sample "$pid" 1 100 -file "$tmpf" >/dev/null 2>&1 || true
        if [ -f "$tmpf" ]; then
            if /usr/bin/grep -q 'NEHelperCacheCopyAppUUIDMappingForUIDExtended' "$tmpf" && /usr/bin/grep -q 'bundleProxyForIdentifier\|NELaunchServices\|nehelper cache manager' "$tmpf"; then
                /bin/kill -9 "$pid" >/dev/null 2>&1 || true
                /usr/bin/killall -9 jetpackassetd >/dev/null 2>&1 || true
                printf '%s [%s] healed wedged nehelper pid=%s (NEHelperCache/NELaunchServices deadlock)\n' \
                    "$(date '+%Y-%m-%d %H:%M:%S')" "$reason" "$pid" >> "$LOG"
            fi
            /bin/rm -f "$tmpf"
        fi
    done
}

check_and_heal() {
    reason="$1"
    ms501=$(probe_lookup_ms 'getpwuid(501)')
    mstr=$(probe_lookup_ms 'getpwnam("_trustd")')
    stale=0
    u501=$(/usr/bin/id -un 501 2>/dev/null || echo "")
    lr=0
    if [ -n "$u501" ]; then
        lr=$(/usr/bin/odutil show cache 2>/dev/null | /usr/bin/awk -v u="\"$u501\"" 'index($0, u){f=1} f && /"Last Refresh"/{gsub(/[^0-9]/,"",$0); print; exit}' 2>/dev/null || echo 0)
    fi
    case "$lr" in
        ''|*[!0-9]*) lr=0 ;;
    esac
    if [ "$lr" -ge 3600 ]; then
        stale=1
    fi

    stuck_list=$(list_stuck_od_procs)
    has_stuck=0
    if [ -n "$stuck_list" ]; then
        has_stuck=1
    fi

    if [ "$ms501" -ge 250 ] || [ "$mstr" -ge 250 ] || [ "$stale" -eq 1 ] || [ "$has_stuck" -eq 1 ]; then
        /usr/bin/dscacheutil -flushcache >/dev/null 2>&1 || true
        sleep 1
        ms501_2=$(probe_lookup_ms 'getpwuid(501)')
        mstr_2=$(probe_lookup_ms 'getpwnam("_trustd")')

        kicked=""
        still_stuck=$(list_stuck_od_procs)
        if [ -n "$still_stuck" ]; then
            OLDIFS="$IFS"
            IFS='
'
            for entry in $still_stuck; do
                pid=$(printf '%s\n' "$entry" | /usr/bin/awk '{print $1}')
                name=$(printf '%s\n' "$entry" | /usr/bin/awk '{print $2}')
                case "$pid" in
                    ''|*[!0-9]*) continue ;;
                esac
                if [ -n "$name" ] && is_whitelisted "$name"; then
                    /bin/kill -TERM "$pid" >/dev/null 2>&1 || true
                    kicked="${kicked}${name}(${pid}) "
                fi
            done
            IFS="$OLDIFS"
        fi

        printf '%s [%s] healed od: ms501=%s->%s mstr=%s->%s lr=%s kicked=[%s]\n' \
            "$(date '+%Y-%m-%d %H:%M:%S')" "$reason" "$ms501" "$ms501_2" "$mstr" "$mstr_2" "$lr" "$kicked" >> "$LOG"
    fi

    check_and_heal_iconservices "$reason"
    check_and_heal_nehelper "$reason"
}

sleep 6
check_and_heal "boot+6s"
sleep 12
check_and_heal "boot+18s"
sleep 12
check_and_heal "boot+30s"
while true; do
    sleep 180
    check_and_heal "periodic"
done
