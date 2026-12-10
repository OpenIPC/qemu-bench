/*
 * Fullhan V200 VPU: what other media blocks call on it.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_FH_V200_VPU_H
#define HW_MISC_FH_V200_VPU_H

#include "qom/object.h"

#define TYPE_FH_V200_VPU "fh-v200-vpu"

/*
 * rows rows of a picture were written to the loop window whose luma
 * starts at ya (FT-C203's ISP window, hw/misc/fh-v200-isp.c): the loop
 * block on with that window (+0x28) counts them in and interrupts once
 * its threshold is reached.
 */
void fh_v200_vpu_loop_written(Object *vpu, uint32_t ya, int rows);

/*
 * Whether a is in the window of a loop block that is on: 1 mapped on the
 * media bus, -1 too large to model (nothing may be written there), 0 not.
 */
int fh_v200_vpu_loop_window(Object *vpu, uint32_t a);

#endif
