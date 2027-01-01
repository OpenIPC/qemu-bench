/*
 * The X6E-WEQ's pan/tilt head (xm-ptz-head.c), which xm-isp2 asks where its
 * second lens looks, and the person both lenses see.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_XM_PTZ_HEAD_H
#define HW_MISC_XM_PTZ_HEAD_H

#include "hw/qdev-core.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_XM_PTZ_HEAD "xm-ptz-head"
OBJECT_DECLARE_SIMPLE_TYPE(XmPtzHeadState, XM_PTZ_HEAD)

/* [0] pan, [1] tilt */
struct XmPtzHeadState {
    DeviceState parent_obj;
    QEMUTimer *settle;          /* the coils as they are now take hold */
    uint8_t coils[2];
    int phase[2];
    uint32_t pos[2];            /* half steps from the left / bottom stop */
    uint32_t travel[2];         /* steps from stop to stop */
    uint32_t frame[2];
};

/* The person's colour in the test picture (xm-isp2's `person-*`), which
 * nothing else there has: what xm-nn, computing no network, finds it by. */
#define XM_PERSON_Y     170
#define XM_PERSON_CB    90
#define XM_PERSON_CR    200

#endif
