#!/usr/bin/env python3
r"""
Build Xiaomi 15S Pro (dijun / XRING O1) Project Silicium UEFI v84 OLED Multi-Boot with macOS 27.3:
  - Source baseline : /home/ayyy/silicium_o1_release_v024_oled (NEVER modified!)
  - Isolated work   : /home/ayyy/silicium_dijun_v84_oled_macos
  - UniXNU sources  : /home/ayyy/jinghu_macos/UniXNU (UniXNUPkg + DarwinBootPkg)
  - Output image    : F:\WOA\dijun_macos\out\Mu-dijun-v84-oled-macos.img (4,202,496 B)
  - Output FD       : F:\WOA\dijun_macos\out\SILICIUM_UEFI-dijun-v84-oled-macos.fd (4,194,304 B)
  - Output EFIs     : F:\WOA\dijun_macos\out\{UniXNU,DarwinBoot,BdsDxe,O1AcpiDxe}-dijun-v84-oled-macos.efi

Preserves 100% of dijun Windows 11 + Android HyperOS + Android Recovery multi-boot,
adds macOS (UniXNU.efi + DarwinBoot.efi) entry cleanly using v024_oled native O1_ACT_MACOS!
"""
import base64
import hashlib
import subprocess
import sys
from pathlib import Path

sys.stdout.reconfigure(encoding="utf-8", errors="replace")

OUT_DIR = Path(r"F:\WOA\dijun_macos\out")
OUT_DIR.mkdir(parents=True, exist_ok=True)

WSL_BUILD_SCRIPT = r"""#!/usr/bin/env bash
set -euo pipefail

SRC_TREE="/home/ayyy/silicium_o1_release_v024_oled"
WORK="/home/ayyy/silicium_dijun_v84_oled_macos"
UNIXNU="/home/ayyy/jinghu_macos/UniXNU"
OUT="/mnt/f/WOA/dijun_macos/out"

if [ ! -d "$SRC_TREE/Mu_Basecore" ]; then
  echo "FATAL: Missing baseline WSL tree $SRC_TREE" >&2
  exit 1
fi
if [ ! -f "$UNIXNU/package/UniXNUPkg/Application/UniXNU/UniXNU.inf" ] || \
   [ ! -f "$UNIXNU/drivers/DarwinBoot/DarwinBootPkg/Driver/DarwinBoot.inf" ]; then
  echo "FATAL: Missing UniXNUPkg or DarwinBootPkg under $UNIXNU" >&2
  exit 1
fi

echo "[1/5] Preparing isolated WSL build tree $WORK from $SRC_TREE..."
rm -rf "$WORK"
mkdir -p "$WORK"
rsync -a --exclude='Build/' --exclude='.git/' "$SRC_TREE/" "$WORK/"

echo "[2/5] Enabling ENABLE_MACOS in dijunPkg (dijun.dsc + Include/Extra.inc)..."
python3 - <<'PY'
from pathlib import Path

root = Path('/home/ayyy/silicium_dijun_v84_oled_macos')

# 1. dijun.dsc: add DEFINE ENABLE_MACOS = 0, PcdO1MenuShowMacOs, UniXNULib, DarwinBoot.inf, UniXNU.inf
dsc = root / 'Platforms/Xiaomi/dijunPkg/dijun.dsc'
txt = dsc.read_text(encoding='utf-8')
if 'DEFINE ENABLE_MACOS' not in txt:
    anchor = '  FLASH_DEFINITION               = dijunPkg/dijun.fdf\n'
    assert anchor in txt, 'dijun.dsc FLASH_DEFINITION anchor missing'
    txt = txt.replace(anchor, anchor + '  DEFINE ENABLE_MACOS            = 0\n', 1)

old_pcd = '  gO1PkgTokenSpaceGuid.PcdO1MenuShowMacOs|FALSE\n'
new_pcd = (
    '!if $(ENABLE_MACOS) == 1\n'
    '  gO1PkgTokenSpaceGuid.PcdO1MenuShowMacOs|TRUE\n'
    '!else\n'
    '  gO1PkgTokenSpaceGuid.PcdO1MenuShowMacOs|FALSE\n'
    '!endif\n'
)
assert old_pcd in txt, 'dijun.dsc PcdO1MenuShowMacOs anchor missing'
txt = txt.replace(old_pcd, new_pcd, 1)

if 'UniXNULib' not in txt:
    anchor = '  PlatformBootOptionsLib|O1Pkg/Library/O1BootOptionsLib/O1BootOptionsLib.inf\n'
    assert anchor in txt, 'dijun.dsc LibraryClasses anchor missing'
    txt = txt.replace(
        anchor,
        anchor + '!if $(ENABLE_MACOS) == 1\n  UniXNULib|UniXNUPkg/Library/UniXNULib/UniXNULib.inf\n!endif\n',
        1,
    )

if 'DarwinBoot.inf' not in txt:
    anchor = '  O1Pkg/Applications/O1LinuxBoot/O1LinuxBoot.inf'
    assert anchor in txt, 'dijun.dsc Components anchor missing'
    txt = txt.replace(
        anchor,
        anchor + '\n!if $(ENABLE_MACOS) == 1\n  DarwinBootPkg/Driver/DarwinBoot.inf\n  UniXNUPkg/Application/UniXNU/UniXNU.inf\n!endif',
        1,
    )
dsc.write_text(txt, encoding='utf-8')
print('[OK] dijun.dsc')

# 2. dijunPkg/Include/Extra.inc: embed DarwinBoot.inf + UniXNU.inf under ENABLE_MACOS == 1
extra = root / 'Platforms/Xiaomi/dijunPkg/Include/Extra.inc'
txt = extra.read_text(encoding='utf-8')
if 'DarwinBoot.inf' not in txt:
    anchor = '  INF MdeModulePkg/Universal/SetupBrowserDxe/SetupBrowserDxe.inf\n'
    assert anchor in txt, 'Extra.inc SetupBrowserDxe anchor missing'
    txt = txt.replace(
        anchor,
        anchor + '!if $(ENABLE_MACOS) == 1\n  INF DarwinBootPkg/Driver/DarwinBoot.inf\n!endif\n',
        1,
    )
if 'UniXNU.inf' not in txt:
    anchor = '  INF O1Pkg/Applications/O1LinuxBoot/O1LinuxBoot.inf\n'
    assert anchor in txt, 'Extra.inc O1LinuxBoot anchor missing'
    txt = txt.replace(
        anchor,
        anchor + '!if $(ENABLE_MACOS) == 1\n  INF UniXNUPkg/Application/UniXNU/UniXNU.inf\n!endif\n',
        1,
    )
extra.write_text(txt, encoding='utf-8')
print('[OK] dijunPkg/Include/Extra.inc')
PY

echo "[3/5] Building dijunPkg UEFI v84-oled-macos with CLANGDWARF..."
cd "$WORK"
export WORKSPACE="$WORK"
export EDK_TOOLS_PATH="$WORKSPACE/Mu_Basecore/BaseTools"
export PACKAGES_PATH="$WORKSPACE:$WORKSPACE/Mu_Basecore:$WORKSPACE/Silicon/Xring:$WORKSPACE/Silicon/Silicium:$WORKSPACE/Common/Mu:$WORKSPACE/Common/Mu_OEM_Sample:$WORKSPACE/Platforms:$WORKSPACE/Platforms/Xiaomi:$UNIXNU/package:$UNIXNU/drivers/DarwinBoot"
export PATH="$EDK_TOOLS_PATH/BinWrappers/PosixLike:$EDK_TOOLS_PATH/Source/c/bin:$PATH"
export PYTHON_COMMAND=python3
export CLANG_BIN=/usr/bin/
export CLANG_HOST_BIN=/usr/bin/

build -p Platforms/Xiaomi/dijunPkg/dijun.dsc -a AARCH64 -t CLANGDWARF -b DEBUG \
  -D ENABLE_SECUREBOOT=0 -D ENABLE_MACOS=1 \
  -D FD_BASE=0x100000000 -D FD_SIZE=0x400000 -D FD_BLOCKS=0x400 \
  2>&1 | tee /tmp/dijun_build_v84_oled_macos.log | tail -60

echo "[4/5] Packing Mu-dijun-v84-oled-macos.img..."
FD="$WORK/Build/dijunPkg/DEBUG_CLANGDWARF/FV/SILICIUM_UEFI.fd"
UNI_EFI="$WORK/Build/dijunPkg/DEBUG_CLANGDWARF/AARCH64/UniXNU.efi"
DB_EFI="$WORK/Build/dijunPkg/DEBUG_CLANGDWARF/AARCH64/DarwinBoot.efi"
BDS_EFI="$WORK/Build/dijunPkg/DEBUG_CLANGDWARF/AARCH64/BdsDxe.efi"
ACPI_EFI="$WORK/Build/dijunPkg/DEBUG_CLANGDWARF/AARCH64/O1AcpiDxe.efi"
KERNEL="/tmp/dijun_v84_oled_macos_kernel"
IMG="/tmp/Mu-dijun-v84-oled-macos.img"

for f in "$FD" "$UNI_EFI" "$DB_EFI" "$BDS_EFI" "$ACPI_EFI"; do
  test -f "$f"
done

cat BootShim/BootShim.bin "$FD" > "$KERNEL"
python3 Resources/Scripts/mkbootimg.py --kernel "$KERNEL" -o "$IMG" --header_version 4
python3 - "$KERNEL" "$IMG" <<'PY'
import os, sys
kernel, image = sys.argv[1], sys.argv[2]
ks = os.path.getsize(kernel)
size = 4096 + ((ks + 4095) // 4096) * 4096
with open(image, "r+b") as f:
    f.truncate(size)
print(f"kernel={ks} image={os.path.getsize(image)} target={size}")
PY

echo "[5/5] Copying artifacts to $OUT..."
mkdir -p "$OUT"
cp -f "$IMG" "$OUT/Mu-dijun-v84-oled-macos.img"
cp -f "$FD" "$OUT/SILICIUM_UEFI-dijun-v84-oled-macos.fd"
cp -f "$UNI_EFI" "$OUT/UniXNU-dijun-v84-oled-macos.efi"
cp -f "$DB_EFI" "$OUT/DarwinBoot-dijun-v84-oled-macos.efi"
cp -f "$BDS_EFI" "$OUT/BdsDxe-dijun-v84-oled-macos.efi"
cp -f "$ACPI_EFI" "$OUT/O1AcpiDxe-dijun-v84-oled-macos.efi"
sha256sum "$OUT/Mu-dijun-v84-oled-macos.img" "$OUT/SILICIUM_UEFI-dijun-v84-oled-macos.fd" \
          "$OUT/UniXNU-dijun-v84-oled-macos.efi" "$OUT/DarwinBoot-dijun-v84-oled-macos.efi"
"""


def main() -> None:
    b64 = base64.b64encode(WSL_BUILD_SCRIPT.replace("\r", "").encode("utf-8")).decode("ascii")
    p = subprocess.run(["wsl", "-d", "Ubuntu", "--", "bash", "-c", f"echo {b64} | base64 -d | bash"])
    if p.returncode != 0:
        raise SystemExit(p.returncode)

    img = OUT_DIR / "Mu-dijun-v84-oled-macos.img"
    fd = OUT_DIR / "SILICIUM_UEFI-dijun-v84-oled-macos.fd"
    uni = OUT_DIR / "UniXNU-dijun-v84-oled-macos.efi"
    db = OUT_DIR / "DarwinBoot-dijun-v84-oled-macos.efi"
    bds = OUT_DIR / "BdsDxe-dijun-v84-oled-macos.efi"

    assert img.is_file() and img.stat().st_size == 4202496, f"Bad img size: {img.stat().st_size if img.exists() else 'missing'}"
    assert fd.is_file() and fd.stat().st_size == 4194304, f"Bad fd size: {fd.stat().st_size if fd.exists() else 'missing'}"

    bds_bytes = bds.read_bytes()
    for tok in (b"Loading macOS (UniXNU)...", b"Xiaomi 15S Pro"):
        assert tok in bds_bytes, f"Missing token {tok!r} in BdsDxe!"

    for f in (img, fd, uni, db, bds):
        sha = hashlib.sha256(f.read_bytes()).hexdigest()
        print(f"[VERIFIED] {f.name} ({f.stat().st_size} B) sha256={sha}")
    print("[VERIFIED] Mu-dijun-v84-oled-macos.img built cleanly!")


if __name__ == "__main__":
    main()
