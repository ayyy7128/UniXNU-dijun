/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * JinghuShngPartition.h — Named GPT partition ("unixnu" or "linux") discovery
 * for Xiaomi Pad 7 Ultra (jinghu) zero-GPT-modification multi-boot.
 *
 * Unlike violin (which places SHNGROOT+SHNGDATA in raw unallocated space after
 * userdata), jinghu has existing multi-boot partitions:
 *   #80 userdata (Android)
 *   #81 esp      (UEFI FAT32 ESP)
 *   #82 win      (Windows 11 ARM64)
 *   #83 linux    (88.96 GiB dedicated target reused for macOS 27 SHNGROOT+SHNGDATA)
 *
 * This header locates the named partition (checking "unixnu" first, then "linux"),
 * validates Primary & Backup GPT CRC32, proves ZERO overlap with every other GPT
 * entry, and populates ShngTailRegion with userdata_last_lba = part.first_lba - 1
 * so shng_compute_write_guard() and shng_write_allowed() hardware-fence EVERY write
 * strictly inside the target partition (protecting Android, ESP, Windows 11, and GPT).
 */
#ifndef JINGHU_SHNG_PARTITION_H
#define JINGHU_SHNG_PARTITION_H

#include "ShngDataCore.h"

#ifdef __cplusplus
extern "C" {
#endif

static inline ShngStatus jinghu_parse_gpt_named_partition(
    const uint8_t *lba1_hdr,
    const uint8_t *entries_buf,
    size_t entries_bytes,
    uint64_t disk_last_lba,
    const char *part_name,
    ShngTailRegion *out)
{
    if (!lba1_hdr || !entries_buf || !part_name || !out) return SHNG_ERR_ARG;
    memset(out, 0, sizeof(*out));

    if (memcmp(lba1_hdr, "EFI PART", 8) != 0) return SHNG_ERR_MAGIC;
    uint32_t hdr_size = shng_get_le32(lba1_hdr + 12);
    if (hdr_size < 92u || hdr_size > 128u) return SHNG_ERR_BOUNDS;

    uint32_t expected_hdr_crc = shng_get_le32(lba1_hdr + 16);
    uint8_t hdr_copy[128];
    memcpy(hdr_copy, lba1_hdr, hdr_size);
    hdr_copy[16] = hdr_copy[17] = hdr_copy[18] = hdr_copy[19] = 0u;
    if (shng_crc32(hdr_copy, hdr_size) != expected_hdr_crc) return SHNG_ERR_GPT_CRC;

    uint64_t first_usable = shng_get_le64(lba1_hdr + 40);
    uint64_t last_usable = shng_get_le64(lba1_hdr + 48);
    uint32_t num_entries = shng_get_le32(lba1_hdr + 80);
    uint32_t entry_size = shng_get_le32(lba1_hdr + 84);
    uint32_t expected_ent_crc = shng_get_le32(lba1_hdr + 88);

    if (first_usable == 0ULL || last_usable <= first_usable || last_usable > disk_last_lba) {
        return SHNG_ERR_BOUNDS;
    }
    if (num_entries == 0u || num_entries > 128u || entry_size != 128u) {
        return SHNG_ERR_BOUNDS;
    }
    size_t array_bytes = (size_t)num_entries * (size_t)entry_size;
    if (entries_bytes < array_bytes) return SHNG_ERR_ARG;
    if (shng_crc32(entries_buf, array_bytes) != expected_ent_crc) return SHNG_ERR_GPT_CRC;

    bool found = false;
    uint32_t found_idx = 0u;
    uint64_t p_first = 0ULL, p_last = 0ULL;
    for (uint32_t i = 0; i < num_entries; i++) {
        const uint8_t *e = entries_buf + (size_t)i * 128u;
        if (!shng_gpt_type_nonzero(e)) continue;
        if (shng_utf16le_equals_ascii(e + 56, 36u, part_name)) {
            if (found) return SHNG_ERR_OVERLAP; /* Reject duplicate partition names */
            p_first = shng_get_le64(e + 32);
            p_last = shng_get_le64(e + 40);
            found = true;
            found_idx = i;
        }
    }
    if (!found) return SHNG_ERR_NO_TAIL;
    if (p_first < first_usable || p_last < p_first || p_last > last_usable) {
        return SHNG_ERR_BOUNDS;
    }

    uint64_t p_lbas = p_last - p_first + 1ULL;
    if (p_lbas < SHNG_MIN_TAIL_LBAS) return SHNG_ERR_NO_TAIL;

    /* Ironclad check: NO other active GPT partition may overlap [p_first .. p_last] */
    for (uint32_t i = 0; i < num_entries; i++) {
        if (i == found_idx) continue;
        const uint8_t *e = entries_buf + (size_t)i * 128u;
        if (!shng_gpt_type_nonzero(e)) continue;
        uint64_t o_first = shng_get_le64(e + 32);
        uint64_t o_last = shng_get_le64(e + 40);
        if (o_last < o_first) return SHNG_ERR_BOUNDS;
        if (o_first <= p_last && o_last >= p_first) return SHNG_ERR_OVERLAP;
    }

    /* Protect everything strictly below p_first (Android, userdata, ESP, Windows 11, Primary GPT). */
    out->num_entries = num_entries;
    out->userdata_first_lba = first_usable;
    out->userdata_last_lba = p_first - 1ULL;
    out->tail_first_lba = p_first;
    out->tail_last_lba = p_last;
    out->tail_lbas = p_lbas;
    out->tail_bytes = p_lbas * SHNG_LBA_BYTES;
    return SHNG_OK;
}

/*
 * Strict EFI System Partition ("esp") discovery for unattended macOS OTA updates
 * (xring-ufs-esp=1 only). Validates Primary GPT header & entries CRC32, requires:
 *   - Unique partition named "esp"
 *   - Exact EFI System Partition type GUID (C12A7328-F81F-11D2-BA4B-00A0C93EC93B)
 *   - Size within [16 MiB .. 1 GiB] (jinghu sdc81 = 512 MiB)
 *   - ZERO overlap with EVERY other active GPT partition (userdata, win, linux, boot_a/b, etc.)
 * Populates ShngWriteGuard strictly covering [esp.first_lba .. esp.last_lba].
 */
static inline ShngStatus jinghu_parse_gpt_esp_partition(
    const uint8_t *lba1_hdr,
    const uint8_t *entries_buf,
    size_t entries_bytes,
    uint64_t disk_last_lba,
    ShngWriteGuard *guard_out,
    uint64_t *esp_lbas_out)
{
    static const uint8_t kEspTypeGuid[16] = {
        0x28u, 0x73u, 0x2Au, 0xC1u, 0x1Fu, 0xF8u, 0xD2u, 0x11u,
        0xBAu, 0x4Bu, 0x00u, 0xA0u, 0xC9u, 0x3Eu, 0xC9u, 0x3Bu
    };
    if (!lba1_hdr || !entries_buf || !guard_out || !esp_lbas_out) return SHNG_ERR_ARG;
    memset(guard_out, 0, sizeof(*guard_out));
    *esp_lbas_out = 0ULL;

    if (memcmp(lba1_hdr, "EFI PART", 8) != 0) return SHNG_ERR_MAGIC;
    uint32_t hdr_size = shng_get_le32(lba1_hdr + 12);
    if (hdr_size < 92u || hdr_size > 128u) return SHNG_ERR_BOUNDS;

    uint32_t expected_hdr_crc = shng_get_le32(lba1_hdr + 16);
    uint8_t hdr_copy[128];
    memcpy(hdr_copy, lba1_hdr, hdr_size);
    hdr_copy[16] = hdr_copy[17] = hdr_copy[18] = hdr_copy[19] = 0u;
    if (shng_crc32(hdr_copy, hdr_size) != expected_hdr_crc) return SHNG_ERR_GPT_CRC;

    uint64_t first_usable = shng_get_le64(lba1_hdr + 40);
    uint64_t last_usable = shng_get_le64(lba1_hdr + 48);
    uint32_t num_entries = shng_get_le32(lba1_hdr + 80);
    uint32_t entry_size = shng_get_le32(lba1_hdr + 84);
    uint32_t expected_ent_crc = shng_get_le32(lba1_hdr + 88);

    if (first_usable == 0ULL || last_usable <= first_usable || last_usable > disk_last_lba) {
        return SHNG_ERR_BOUNDS;
    }
    if (num_entries == 0u || num_entries > 128u || entry_size != 128u) {
        return SHNG_ERR_BOUNDS;
    }
    size_t array_bytes = (size_t)num_entries * (size_t)entry_size;
    if (entries_bytes < array_bytes) return SHNG_ERR_ARG;
    if (shng_crc32(entries_buf, array_bytes) != expected_ent_crc) return SHNG_ERR_GPT_CRC;

    bool found = false;
    uint32_t found_idx = 0u;
    uint64_t p_first = 0ULL, p_last = 0ULL;
    for (uint32_t i = 0; i < num_entries; i++) {
        const uint8_t *e = entries_buf + (size_t)i * 128u;
        if (!shng_gpt_type_nonzero(e)) continue;
        if (shng_utf16le_equals_ascii(e + 56, 36u, "esp")) {
            if (found) return SHNG_ERR_OVERLAP;
            if (memcmp(e, kEspTypeGuid, 16u) != 0) return SHNG_ERR_MAGIC;
            p_first = shng_get_le64(e + 32);
            p_last = shng_get_le64(e + 40);
            found = true;
            found_idx = i;
        }
    }
    if (!found) return SHNG_ERR_NO_TAIL;
    if (p_first <= first_usable || p_last < p_first || p_last >= last_usable) {
        return SHNG_ERR_BOUNDS;
    }
    uint64_t p_lbas = p_last - p_first + 1ULL;
    /* Require 16 MiB .. 1 GiB (4096 .. 262144 4 KiB LBAs) */
    if (p_lbas < 4096ULL || p_lbas > 262144ULL) return SHNG_ERR_BOUNDS;

    /* Ironclad check: ZERO overlap with every other active GPT partition */
    for (uint32_t i = 0; i < num_entries; i++) {
        if (i == found_idx) continue;
        const uint8_t *e = entries_buf + (size_t)i * 128u;
        if (!shng_gpt_type_nonzero(e)) continue;
        uint64_t o_first = shng_get_le64(e + 32);
        uint64_t o_last = shng_get_le64(e + 40);
        if (o_last < o_first) return SHNG_ERR_BOUNDS;
        if (o_first <= p_last && o_last >= p_first) return SHNG_ERR_OVERLAP;
    }

    guard_out->userdata_last_lba = p_first - 1ULL;
    guard_out->write_min_lba = p_first;
    guard_out->write_max_lba = p_last;
    *esp_lbas_out = p_lbas;
    return SHNG_OK;
}

/*
 * Auto-select backing region for jinghu:
 *   1. Dedicated GPT partition "unixnu" (if present)
 *   2. Dedicated GPT partition "linux"  (jinghu sdc83, 88.96 GiB)
 *   3. Upstream raw unallocated tail after "userdata" (violin D1 compatibility)
 */
static inline ShngStatus jinghu_parse_gpt_region(
    const uint8_t *lba1_hdr,
    const uint8_t *entries_buf,
    size_t entries_bytes,
    uint64_t disk_last_lba,
    ShngTailRegion *out)
{
    ShngStatus st = jinghu_parse_gpt_named_partition(
        lba1_hdr, entries_buf, entries_bytes, disk_last_lba, "unixnu", out);
    if (st == SHNG_OK) return SHNG_OK;
    if (st != SHNG_ERR_NO_TAIL) return st;

    st = jinghu_parse_gpt_named_partition(
        lba1_hdr, entries_buf, entries_bytes, disk_last_lba, "linux", out);
    if (st == SHNG_OK) return SHNG_OK;
    if (st != SHNG_ERR_NO_TAIL) return st;

    return shng_parse_gpt_tail(lba1_hdr, entries_buf, entries_bytes, disk_last_lba, out);
}

/*
 * Jinghu counterpart to shng_gpt_integrity_check(): validates Primary GPT +
 * named partition ("unixnu" / "linux") stability + Backup GPT + 4 KiB SHNGROOT
 * manifest header SHA-256 before arming SHNGDATA persistent writes.
 */
static inline unsigned jinghu_gpt_integrity_check(
    const uint8_t *pri_hdr_4k,
    const uint8_t *pri_entries,
    size_t pri_entries_bytes,
    const uint8_t *bak_hdr_4k,
    const uint8_t *shngroot_hdr_4k,
    uint64_t disk_last_lba,
    const ShngTailRegion *expected_tail,
    const uint8_t expected_shngroot_sha256[32],
    ShngSha256Fn sha256_fn)
{
    unsigned mask = 0u;
    if (!pri_hdr_4k || !pri_entries || !bak_hdr_4k || !shngroot_hdr_4k ||
        !expected_tail || !expected_shngroot_sha256 || !sha256_fn) {
        return SHNG_GPT_CHK_PRIMARY_FAIL | SHNG_GPT_CHK_BACKUP_FAIL | SHNG_GPT_CHK_SHNGROOT_FAIL;
    }

    ShngTailRegion now_tail;
    if (jinghu_parse_gpt_region(pri_hdr_4k, pri_entries, pri_entries_bytes, disk_last_lba, &now_tail) != SHNG_OK) {
        mask |= SHNG_GPT_CHK_PRIMARY_FAIL;
    } else if (now_tail.num_entries != expected_tail->num_entries ||
               now_tail.userdata_first_lba != expected_tail->userdata_first_lba ||
               now_tail.userdata_last_lba != expected_tail->userdata_last_lba ||
               now_tail.tail_first_lba != expected_tail->tail_first_lba ||
               now_tail.tail_last_lba != expected_tail->tail_last_lba) {
        mask |= SHNG_GPT_CHK_TAIL_DRIFT;
    }

    if (shng_verify_backup_gpt(bak_hdr_4k, pri_hdr_4k, disk_last_lba) != SHNG_OK) {
        mask |= SHNG_GPT_CHK_BACKUP_FAIL;
    }

    uint8_t digest[32];
    if (sha256_fn(shngroot_hdr_4k, 4096u, digest) != 0 ||
        memcmp(digest, expected_shngroot_sha256, 32u) != 0) {
        mask |= SHNG_GPT_CHK_SHNGROOT_FAIL;
    }
    return mask;
}

/*
 * Parse SHNGROOT v2 manifest in upstream UniXNU userdata.py wire format:
 *   Header [0..48): "<8sIIIQQ" -> magic("SHNGROOT"), version(2), count, block_size(4096), image_bytes, reserved(0)
 *   Entries [48 + i*96]: "<32sQQII8s32s" -> name(32), offset(8), size(8), block_size(4), flags(4), rsvd(8), sha256(32)
 *   Tail [4064..4096): SHA-256 of bytes [0..4064)
 * Falls back to legacy ShngRootCore.h 24+128 layout if header[16..20] != 4096.
 */
static inline ShngStatus jinghu_parse_manifest(
    const uint8_t manifest_4k[4096],
    uint64_t tail_bytes,
    ShngSha256Fn sha256_fn,
    ShngManifest *out)
{
    if (!manifest_4k || !sha256_fn || !out) return SHNG_ERR_ARG;

    uint32_t hdr_version = shng_get_le32(manifest_4k + 8);
    uint32_t hdr_lba_bytes = shng_get_le32(manifest_4k + 16);
    if (memcmp(manifest_4k, "SHNGROOT", 8) != 0 || hdr_version != 2u || hdr_lba_bytes != 4096u) {
        return shng_parse_manifest(manifest_4k, tail_bytes, sha256_fn, out);
    }

    memset(out, 0, sizeof(*out));
    uint8_t digest[32];
    if (sha256_fn(manifest_4k, 4064u, digest) != 0) return SHNG_ERR_MANIFEST_HASH;
    if (memcmp(digest, manifest_4k + 4064u, 32u) != 0) return SHNG_ERR_MANIFEST_HASH;

    uint32_t count = shng_get_le32(manifest_4k + 12);
    uint64_t image_bytes = shng_get_le64(manifest_4k + 20);
    if (count == 0u || count > SHNG_MAX_ENTRIES) return SHNG_ERR_BOUNDS;
    if (image_bytes < 0x100000ULL || image_bytes > tail_bytes || (image_bytes % SHNG_LBA_BYTES) != 0ULL) {
        return SHNG_ERR_BOUNDS;
    }

    out->version = hdr_version;
    out->count = count;
    out->image_bytes = image_bytes;
    memcpy(out->header_sha256, digest, 32u);

    for (uint32_t i = 0; i < count; i++) {
        const uint8_t *raw = manifest_4k + 48u + (size_t)i * 96u;
        ShngEntry *e = &out->entries[i];
        memcpy(e->name, raw, 31u);
        e->name[31] = '\0';
        if (e->name[0] == '\0') return SHNG_ERR_BOUNDS;
        e->offset = shng_get_le64(raw + 32);
        e->size = shng_get_le64(raw + 40);
        e->block_size = shng_get_le32(raw + 48);
        e->flags = shng_get_le32(raw + 52);
        memcpy(e->sha256, raw + 64, 32u);

        if (e->offset < 0x100000ULL || (e->offset % SHNG_LBA_BYTES) != 0ULL) return SHNG_ERR_BOUNDS;
        if (e->size == 0ULL || e->size > image_bytes || e->offset > image_bytes - e->size) {
            return SHNG_ERR_BOUNDS;
        }
        if (e->flags == SHNG_FLAG_WINDOW_RO) {
            if (e->block_size != 512u || (e->size % 512ULL) != 0ULL) return SHNG_ERR_BOUNDS;
        } else if (e->flags == SHNG_FLAG_OBJECT_RO) {
            if (e->block_size != 4096u) return SHNG_ERR_BOUNDS;
        } else {
            return SHNG_ERR_BOUNDS;
        }
    }
    return SHNG_OK;
}

#ifdef __cplusplus
}
#endif

#endif /* JINGHU_SHNG_PARTITION_H */
