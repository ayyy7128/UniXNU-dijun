#!/usr/bin/env python3
"""Update mod[3] (owner trustcache module) in jinghu kernel.macho.trustcache with additional 20-byte CDHashes.
Original Apple modules (mod[0..2]) are preserved byte-for-byte unchanged.
"""
import hashlib
import struct
import sys
import uuid
from pathlib import Path

def valid_like_darwinboot(data: bytes) -> bool:
    if len(data) < 8:
        return False
    count = struct.unpack_from("<I", data, 0)[0]
    if not (0 < count <= 128) or len(data) < 4 + 4 * count:
        return False
    for index in range(count):
        start = struct.unpack_from("<I", data, 4 + 4 * index)[0]
        end = struct.unpack_from("<I", data, 8 + 4 * index)[0] if index + 1 < count else len(data)
        if start < 4 + 4 * count or (start & 3) or end > len(data) or end - start < 24:
            return False
        if struct.unpack_from("<I", data, start)[0] != 2:
            return False
        entries = struct.unpack_from("<I", data, start + 20)[0]
        if end - start != 24 + entries * 24:
            return False
        for entry in range(entries):
            at = start + 24 + entry * 24
            if not (1 <= data[at + 20] <= 4):
                return False
            if entry and data[at - 24:at - 4] >= data[at:at + 20]:
                return False
    return True

def main():
    if len(sys.argv) < 4:
        raise SystemExit("usage: update_jinghu_trustcache.py IN_TC OUT_TC CDHASH1 [CDHASH2 ...]")
    in_path = Path(sys.argv[1])
    out_path = Path(sys.argv[2])
    add_hex = sys.argv[3:]

    raw = in_path.read_bytes()
    assert valid_like_darwinboot(raw), "Input trustcache failed DarwinBoot validation"

    count = struct.unpack_from("<I", raw, 0)[0]
    assert count == 4, f"Expected 4 modules (3 Apple + 1 owner), got {count}"
    offs = list(struct.unpack_from(f"<{count}I", raw, 4))
    modules = [raw[offs[i]:(offs[i + 1] if i + 1 < count else len(raw))] for i in range(count)]

    # Preserve modules[0..2] (Apple static/System/App cryptex) byte-for-byte
    own_raw = modules[3]
    ver, _, n_own = struct.unpack_from("<I16sI", own_raw, 0)
    assert ver == 2 and len(own_raw) == 24 + n_own * 24

    existing = {}
    for j in range(n_own):
        at = 24 + j * 24
        h = own_raw[at:at + 20]
        meta = own_raw[at + 20:at + 24]
        existing[h] = meta

    for hx in add_hex:
        hx = hx.strip().lower()
        assert len(hx) == 40, f"CDHash must be 40 hex chars (20 bytes), got {hx!r}"
        h = bytes.fromhex(hx)
        if h not in existing:
            existing[h] = bytes([2, 0, 0, 0])  # hash_type=2 (SHA-256), flags=0

    sorted_hashes = sorted(existing.keys())
    ident = uuid.uuid5(uuid.NAMESPACE_URL, "org.unixnu.jinghu.owner-trust:" + "".join(h.hex() for h in sorted_hashes))
    new_own = struct.pack("<I16sI", 2, ident.bytes, len(sorted_hashes)) + b"".join(h + existing[h] for h in sorted_hashes)

    new_mods = [modules[0], modules[1], modules[2], new_own]
    cursor = 4 + 4 * len(new_mods)
    starts = []
    for m in new_mods:
        starts.append(cursor)
        cursor += len(m)
    bundle = struct.pack(f"<I{len(new_mods)}I", len(new_mods), *starts) + b"".join(new_mods)
    assert valid_like_darwinboot(bundle), "Output trustcache failed DarwinBoot validation!"

    out_path.write_bytes(bundle)
    print(f"TRUSTCACHE_OK: {out_path} size={len(bundle)} own_entries={n_own}->{len(sorted_hashes)} sha256={hashlib.sha256(bundle).hexdigest()}")

if __name__ == "__main__":
    main()
