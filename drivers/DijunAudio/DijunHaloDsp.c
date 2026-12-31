/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* C11 wrapper around O1_Drivers/dijun/ready/o1audio_dijun/source/o1audio_halodsp.h */
#include "o1audio_smartpa.h"
#include "o1audio_halodsp.h"

O1AudStatus dijun_halo_boot_one_pa(
    const O1AudOps *ops, O1AudState *st, uint32_t pa_idx,
    const uint8_t *wmfw, uint32_t wmfw_len,
    const uint8_t *bin1, uint32_t bin1_len,
    const uint8_t *bin2, uint32_t bin2_len,
    uint32_t cal_r, O1HaloDspInfo *info)
{
    return o1halo_boot_one_pa(ops, st, pa_idx, wmfw, wmfw_len,
                              bin1, bin1_len, bin2, bin2_len, cal_r, info);
}
