/*
 * Grain Media GM8126 AHB controller and PMU.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_GM_SYS8126_H
#define HW_MISC_GM_SYS8126_H

#include "exec/hwaddr.h"
#include "qom/object.h"

#define TYPE_GM_SYS8126 "gm-sys8126"

uint32_t gm_sys8126_pmu(Object *sys, hwaddr off);
/* the ADDA300's record or playback rate in Hz, 0 while its clock is off */
uint32_t gm_sys8126_audio_rate(Object *sys, bool playback);

#endif
