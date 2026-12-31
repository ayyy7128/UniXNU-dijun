/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "JinghuShngPartition.h"

static void read_exact(const char *path, uint8_t *buf, size_t n)
{
    FILE *fp = fopen(path, "rb");
    assert(fp != NULL);
    size_t got = fread(buf, 1, n, fp);
    fclose(fp);
    assert(got == n);
}

int main(int argc, char **argv)
{
    assert(argc == 3);
    const char *lba0_5_path = argv[1];
    const char *bak_path = argv[2];

    uint8_t lba0_5[6 * 4096];
    uint8_t bak_hdr[4096];
    read_exact(lba0_5_path, lba0_5, sizeof(lba0_5));
    read_exact(bak_path, bak_hdr, sizeof(bak_hdr));

    const uint8_t *pri_hdr = lba0_5 + 4096;
    const uint8_t *entries = lba0_5 + 2 * 4096;
    const uint64_t disk_last_lba = 129089535ULL;

    /* 1. Verify live Backup GPT matches Primary GPT */
    assert(shng_verify_backup_gpt(bak_hdr, pri_hdr, disk_last_lba) == SHNG_OK);

    /* 2. Verify live jinghu GPT selects sdc83 ("linux") cleanly */
    ShngTailRegion reg;
    assert(jinghu_parse_gpt_region(pri_hdr, entries, 4 * 4096, disk_last_lba, &reg) == SHNG_OK);
    printf("LIVE JINGHU GPT OK: entries=%u protected_below=%llu region=[%llu..%llu] (%.2f GiB)\n",
           reg.num_entries,
           (unsigned long long)reg.userdata_last_lba,
           (unsigned long long)reg.tail_first_lba,
           (unsigned long long)reg.tail_last_lba,
           (double)reg.tail_bytes / (double)(1ULL << 30));

    assert(reg.tail_first_lba == 105767680ULL);
    assert(reg.tail_last_lba == 129089279ULL);
    assert(reg.userdata_last_lba == 105767679ULL);

    /* 3. Simulate 16.5 GiB macOS 27.3 SHNGROOT v2 + 64 GiB persistent APFS Data */
    ShngManifest man;
    memset(&man, 0, sizeof(man));
    man.version = 2;
    man.count = 6;
    man.image_bytes = 17ULL * (1ULL << 30); /* 17 GiB */

    ShngDataWindow dwin;
    uint64_t data_blocks_64g = (64ULL << 30) / 4096ULL;
    assert(shng_data_open(&reg, &man, data_blocks_64g, false, &dwin) == SHNG_OK);
    printf("LIVE SHNGDATA 64 GiB WINDOW: first=%llu last=%llu fence=[%llu..%llu]\n",
           (unsigned long long)dwin.first_lba,
           (unsigned long long)dwin.last_lba,
           (unsigned long long)dwin.guard.write_min_lba,
           (unsigned long long)dwin.guard.write_max_lba);

    /* 4. Exhaustive negative fence tests: MUST block GPT, Android, userdata, ESP, Windows 11, SHNGROOT, log reserve, Backup GPT */
    assert(!shng_write_allowed(&dwin.guard, 0, 1));             /* Protective MBR */
    assert(!shng_write_allowed(&dwin.guard, 1, 5));             /* Primary GPT */
    assert(!shng_write_allowed(&dwin.guard, 3400200, 1));       /* Android userdata start */
    assert(!shng_write_allowed(&dwin.guard, 66315008, 1));      /* ESP start */
    assert(!shng_write_allowed(&dwin.guard, 66446080, 1));      /* Windows 11 start */
    assert(!shng_write_allowed(&dwin.guard, 105767679, 1));     /* Windows 11 last LBA */
    assert(!shng_write_allowed(&dwin.guard, 105767680, 1));     /* SHNGROOT manifest LBA (RO) */
    assert(!shng_write_allowed(&dwin.guard, dwin.guard.write_min_lba - 1, 1)); /* Guard zone */
    assert(!shng_write_allowed(&dwin.guard, dwin.guard.write_max_lba + 1, 1)); /* Log reserve */
    assert(!shng_write_allowed(&dwin.guard, disk_last_lba, 1)); /* Backup GPT */

    /* 5. Positive boundary tests */
    assert(shng_write_allowed(&dwin.guard, dwin.guard.write_min_lba, 1));
    assert(shng_write_allowed(&dwin.guard, dwin.guard.write_max_lba, 1));
    assert(!shng_write_allowed(&dwin.guard, dwin.guard.write_max_lba, 2));

    uint8_t cdb[10];
    assert(shng_build_scsi_write10_cdb(&dwin.guard, dwin.first_lba, 64, true, cdb) == SHNG_OK);
    assert(shng_build_scsi_write10_cdb(&dwin.guard, 66446080, 1, true, cdb) == SHNG_ERR_BOUNDS);

    printf("ALL JINGHU LIVE GPT + WRITE FENCE TESTS PASSED!\n");
    return 0;
}
