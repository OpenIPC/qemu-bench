/*
 * The register lists Molchip's FY10P engines (BGM, NNA) fetch from memory
 *
 * A list is a run of packets: a header with the first register's word
 * index in 15:0, the number of words in 30:24 and "more follow" in bit 31,
 * then that many register values.  Every packet starts on 8 bytes.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_MC_DMU_H
#define HW_MISC_MC_DMU_H

#include "system/address-spaces.h"
#include "system/dma.h"

#define MC_DMU_MAX_PACKETS  0x10000     /* 2048 nodes, 8 to 12 packets each */

typedef void McDmuWrite(void *opaque, hwaddr reg, uint32_t val);

/* False when the list leaves memory or never ends. */
static inline bool mc_dmu_run(hwaddr at, McDmuWrite *wr, void *opaque)
{
    for (int i = 0; i < MC_DMU_MAX_PACKETS; i++) {
        uint32_t w[128];
        unsigned n;

        if (dma_memory_read(&address_space_memory, at, w, 4,
                            MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            return false;
        }
        w[0] = le32_to_cpu(w[0]);
        n = extract32(w[0], 24, 7);
        if (dma_memory_read(&address_space_memory, at + 4, w + 1, 4 * n,
                            MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            return false;
        }
        for (unsigned k = 0; k < n; k++) {
            wr(opaque, 4 * (hwaddr)(extract32(w[0], 0, 16) + k),
               le32_to_cpu(w[k + 1]));
        }
        if (!(w[0] >> 31)) {
            return true;
        }
        at += ROUND_UP(4 * (n + 1), 8);
    }
    return false;
}

#endif
