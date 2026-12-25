/*
 * SigmaStar MSPI and its share of the BDMA (hw/ssi/sstar-mspi.c).
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_SSI_SSTAR_MSPI_H
#define HW_SSI_SSTAR_MSPI_H

/*
 * Moves len bytes between buf and the memory of the BDMA channel that waits
 * for the MSPI, and finishes the channel. False when none waits.
 */
bool sstar_bdma_mspi_xfer(uint8_t *buf, uint32_t len, bool to_mspi);

#endif
