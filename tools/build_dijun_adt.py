#!/usr/bin/env python3
import hashlib
import struct
import sys
from pathlib import Path

sys.path.insert(0, "/home/ayyy/jinghu_macos/UniXNU/scripts")
from unixnu.cli import parser as make_parser, Context
from unixnu.devicetree import compile_hardware, generate

args = make_parser().parse_args([
    "build", "payload", "-D", "/home/ayyy/dijun_macos/UniXNU-dijun", "--os", "macos-27"
])
ctx = Context(args)
dtb = compile_hardware(ctx)

out = Path("/mnt/f/WOA/dijun_macos/out/esp_stage/EFI/UniXNU/Payloads/kernel.macho.adt")
out.parent.mkdir(parents=True, exist_ok=True)

# Deterministic unique-chip-id for Xiaomi 15S Pro (dijun)
seed_hex = "44494a554e313553"
if out.is_file():
    old_adt = out.read_bytes()
    idx = old_adt.find(b"unique-chip-id\0")
    if idx != -1:
        prop_len = struct.unpack_from("<I", old_adt, idx + 32)[0]
        seed_bytes = old_adt[idx + 36 : idx + 36 + prop_len]
        seed_hex = f"{int.from_bytes(seed_bytes, 'little'):016x}"
        print(f"Preserved existing unique-chip-id: 0x{seed_hex}")

adt = generate(dtb, ctx.board, unique_chip_id=seed_hex, data=True, trust=True, addon=True, root_policies=False)
for tok in (b"Mac17,11", b"Xiaomi 15S Pro", b"asmb\0", b"bluetooth\0", b"mediatek,mt6639-bt"):
    assert tok in adt, f"Missing {tok!r} in dijun ADT!"
out.write_bytes(adt)
print(f"PASS: generated {out} ({len(adt)} B) sha256={hashlib.sha256(adt).hexdigest()}")
