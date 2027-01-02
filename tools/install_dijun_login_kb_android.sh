#!/system/bin/sh
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Xiaomi 15S Pro (dijun / XRING O1) — 安卓端一键写入锁屏自动弹出虚拟键盘补丁
#
# 使用前请将以下 3 个文件放在手机同一目录下（例如 /sdcard/Download/dijun-login-keyboard-patch/）：
#   1. install_login_kb_android.sh   (本脚本)
#   2. kernel.macho.trustcache       (已追加 dijun-login-kb CDHash 的信任缓存)
#   3. o1-system-overlay.tar         (包含 dijun-login-kb 与 LoginWindow LaunchAgent)
#
# 用法（任选其一，需要 Root 权限）：
#   1. MT 管理器：点击本脚本 ->「执行」-> 勾选「Root 权限」
#   2. Termux / 安卓终端：su -c 'sh /sdcard/Download/dijun-login-keyboard-patch/install_login_kb_android.sh'
#   3. 电脑 ADB：adb shell su -c 'sh /sdcard/Download/dijun-login-keyboard-patch/install_login_kb_android.sh'

set -u

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
SRC_TC="$SCRIPT_DIR/kernel.macho.trustcache"
SRC_OV="$SCRIPT_DIR/o1-system-overlay.tar"

# 1. 自动提权到 Root
if [ "$(id -u)" != "0" ]; then
    echo "[*] 当前非 Root，尝试自动提权..."
    if command -v su >/dev/null 2>&1; then
        exec su -c "sh \"$0\""
    else
        echo "[!] 错误：未检测到 su，请在 Root 环境下运行（例如 MT 管理器勾选 Root 执行）！"
        exit 1
    fi
fi

echo "========================================================"
echo "  Xiaomi 15S Pro (dijun) 锁屏虚拟键盘补丁 一键写入工具"
echo "========================================================"

if [ ! -f "$SRC_TC" ]; then
    echo "[!] 错误：同目录缺少 kernel.macho.trustcache ($SRC_TC)"
    exit 1
fi
if [ ! -f "$SRC_OV" ]; then
    echo "[!] 错误：同目录缺少 o1-system-overlay.tar ($SRC_OV)"
    exit 1
fi

# 2. 定位 ESP 分区
ESP_DEV=""
for cand in \
    /dev/block/by-name/esp \
    /dev/block/bootdevice/by-name/esp \
    /dev/block/platform/*/by-name/esp; do
    if [ -e "$cand" ]; then
        ESP_DEV="$cand"
        break
    fi
done

if [ -z "$ESP_DEV" ]; then
    echo "[!] 错误：未找到 esp 分区（/dev/block/by-name/esp 不存在）！"
    exit 1
fi
echo "[1/5] 已定位 ESP 分区：$ESP_DEV"

# 3. 挂载 ESP
MNT="/data/local/tmp/dijun_kb_esp_$$"
BAK_DIR="/data/local/tmp/dijun_kb_bak_$$"
MOUNTED=0

cleanup() {
    sync 2>/dev/null || true
    if [ "$MOUNTED" = "1" ]; then
        umount "$MNT" 2>/dev/null || umount -l "$MNT" 2>/dev/null || true
    fi
    rmdir "$MNT" 2>/dev/null || true
    rm -rf "$BAK_DIR" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

mkdir -p "$MNT" "$BAK_DIR" || {
    echo "[!] 错误：无法创建临时目录 $MNT"
    exit 1
}

if mount -t vfat -o rw "$ESP_DEV" "$MNT" 2>/dev/null || mount -o rw "$ESP_DEV" "$MNT" 2>/dev/null; then
    MOUNTED=1
    echo "[2/5] 已挂载 ESP -> $MNT"
else
    echo "[!] 错误：挂载 ESP 分区失败（请确认已授权 Root 且无其他程序独占占用）！"
    exit 1
fi

# 4. 查找 UniXNU 目录并做 dijun 机型校验
TOML=""
for rel in \
    "EFI/UniXNU/unixnu.toml" \
    "efi/unixnu/unixnu.toml" \
    "EFI/UNIXNU/unixnu.toml"; do
    if [ -f "$MNT/$rel" ]; then
        TOML="$MNT/$rel"
        break
    fi
done
if [ -z "$TOML" ]; then
    TOML="$(find "$MNT" -maxdepth 4 -iname unixnu.toml 2>/dev/null | head -n 1)"
fi
if [ -z "$TOML" ] || [ ! -f "$TOML" ]; then
    echo "[!] 错误：ESP 分区内未找到 EFI/UniXNU/unixnu.toml！"
    exit 1
fi

if grep -qi 'jinghu' "$TOML" && ! grep -qi 'dijun' "$TOML"; then
    echo "[!] 安全拦截：检测到当前 ESP 为 jinghu（小米平板 7 Ultra），拒绝写入 dijun 补丁！"
    exit 1
fi

UNIXNU_DIR="$(dirname "$TOML")"
PAYLOADS_DIR="$UNIXNU_DIR/Payloads"
if [ ! -d "$PAYLOADS_DIR" ]; then
    PAYLOADS_DIR="$(find "$UNIXNU_DIR" -maxdepth 1 -iname payloads -type d 2>/dev/null | head -n 1)"
fi
if [ -z "$PAYLOADS_DIR" ] || [ ! -d "$PAYLOADS_DIR" ]; then
    echo "[!] 错误：未找到 $UNIXNU_DIR/Payloads 目录！"
    exit 1
fi
echo "[3/5] 已验证 dijun ESP 载荷目录：$PAYLOADS_DIR"

DST_TC="$PAYLOADS_DIR/kernel.macho.trustcache"
DST_OV="$PAYLOADS_DIR/o1-system-overlay.tar"

# 备份旧 trustcache
if [ -f "$DST_TC" ]; then
    cp -f "$DST_TC" "$BAK_DIR/kernel.macho.trustcache.orig" || {
        echo "[!] 错误：备份原 kernel.macho.trustcache 失败！"
        exit 1
    }
    if [ -d /sdcard/Download ]; then
        cp -f "$DST_TC" "/sdcard/Download/kernel.macho.trustcache.bak.$(date +%Y%m%d_%H%M%S)" 2>/dev/null || true
    fi
fi

# 5. 写入 trustcache 与 o1-system-overlay.tar 并执行回读校验
echo "[4/5] 正在写入 kernel.macho.trustcache 与 o1-system-overlay.tar..."
if ! cp -f "$SRC_TC" "$DST_TC"; then
    [ -f "$BAK_DIR/kernel.macho.trustcache.orig" ] && cp -f "$BAK_DIR/kernel.macho.trustcache.orig" "$DST_TC" 2>/dev/null || true
    echo "[!] 写入 kernel.macho.trustcache 失败，已自动回滚！"
    exit 1
fi

if ! cp -f "$SRC_OV" "$DST_OV"; then
    rm -f "$DST_OV" 2>/dev/null || true
    [ -f "$BAK_DIR/kernel.macho.trustcache.orig" ] && cp -f "$BAK_DIR/kernel.macho.trustcache.orig" "$DST_TC" 2>/dev/null || true
    echo "[!] 写入 o1-system-overlay.tar 失败，已自动回滚！"
    exit 1
fi
sync

# 回读字节级校验
verify_pair() {
    a="$1"
    b="$2"
    if command -v cmp >/dev/null 2>&1; then
        cmp -s "$a" "$b"
        return $?
    elif command -v sha256sum >/dev/null 2>&1; then
        h1="$(sha256sum "$a" | awk '{print $1}')"
        h2="$(sha256sum "$b" | awk '{print $1}')"
        [ "$h1" = "$h2" ]
        return $?
    else
        s1="$(wc -c < "$a")"
        s2="$(wc -c < "$b")"
        [ "$s1" = "$s2" ]
        return $?
    fi
}

if ! verify_pair "$SRC_TC" "$DST_TC" || ! verify_pair "$SRC_OV" "$DST_OV"; then
    echo "[!] 回读校验不一致，正在自动回滚！"
    rm -f "$DST_OV" 2>/dev/null || true
    [ -f "$BAK_DIR/kernel.macho.trustcache.orig" ] && cp -f "$BAK_DIR/kernel.macho.trustcache.orig" "$DST_TC" 2>/dev/null || true
    sync
    exit 1
fi

echo "[5/5] 写入并回读核验 100% 通过！"
echo "========================================================"
echo "  ✓ 锁屏虚拟键盘补丁写入成功！"
echo "  接下来请按以下两步操作："
echo "    1) 重启进入 macOS，在锁屏界面停留约 20 秒"
echo "       （后台 esp-bootstrap 会自动解包安装并清理 ESP 暂存包）；"
echo "    2) 再次重启进入 macOS，到达锁屏界面后等待 2~6 秒，"
echo "       系统原生虚拟键盘即会自动弹出，触屏输密码即可进入桌面！"
echo "========================================================"
exit 0
