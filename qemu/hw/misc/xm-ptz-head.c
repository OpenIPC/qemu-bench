/*
 * A pan/tilt head on two 4-wire steppers, as the X6E-WEQ's: pan on GPIO
 * 80..83, tilt on 87..84 (coils a, b, c, d), driven in half steps by
 * OpenIPC's gpiostep.ko. A step there is a whole cycle of eight.
 *
 * Each input is a coil. The coils turn the rotor to the nearest half step
 * they hold it at, once they have been left alone for SETTLE_US: a rotor is
 * too slow for the sets in between, as the pins change one after another
 * (and as a reset of the GPIO block lets them go); no coil on leaves it where it is, and
 * a stop is a wall: the rotor slips there, as it does when the driver looks
 * for the end of the travel. The travel is the camera's, measured on one
 * (OpenIPC/firmware#3376). Forward is right, and up.
 *
 * The head has no feedback for the guest. `pan` and `tilt` are where it is,
 * in half steps from the left and the bottom stop, for a test to read or
 * set, and for xm-isp2, whose second lens hangs from it.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/irq.h"
#include "hw/misc/xm-ptz-head.h"
#include "hw/qdev-properties.h"
#include "qapi/error.h"
#include "qemu/module.h"

#define SETTLE_US 50

/* the half step a set of coils holds, a = bit 0; -1 for none or a set the
 * sequence has not */
static int xm_ptz_phase(uint8_t coils)
{
    static const uint8_t seq[8] = { 1, 3, 2, 6, 4, 12, 8, 9 };

    for (int i = 0; i < 8; i++) {
        if (seq[i] == coils) {
            return i;
        }
    }
    return -1;
}

static void xm_ptz_turn(XmPtzHeadState *s, int ax)
{
    int phase, d;

    phase = xm_ptz_phase(s->coils[ax]);
    if (phase < 0) {
        return;
    }
    d = (phase - s->phase[ax] + 8) % 8;
    s->phase[ax] = phase;
    if (d == 4) {
        return;                 /* as far either way: it stays */
    }
    d = d > 4 ? d - 8 : d;
    s->pos[ax] = MIN(MAX((int)s->pos[ax] + d, 0), (int)s->travel[ax] * 8);
}

static void xm_ptz_settled(void *opaque)
{
    xm_ptz_turn(opaque, 0);
    xm_ptz_turn(opaque, 1);
}

static void xm_ptz_coil(void *opaque, int n, int level)
{
    XmPtzHeadState *s = XM_PTZ_HEAD(opaque);

    /* the set before this one held long enough, but on a busy host its timer
     * has not run yet: without this its half step would be lost */
    if (timer_expired(s->settle, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL))) {
        timer_del(s->settle);
        xm_ptz_settled(s);
    }
    s->coils[n / 4] = deposit32(s->coils[n / 4], n % 4, 1, !!level);
    timer_mod(s->settle, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              SETTLE_US * SCALE_US);
}

static void xm_ptz_head_realize(DeviceState *dev, Error **errp)
{
    XmPtzHeadState *s = XM_PTZ_HEAD(dev);

    for (int i = 0; i < 2; i++) {
        if (!s->frame[i] || !s->travel[i] || s->travel[i] > INT32_MAX / 8) {
            error_setg(errp, "xm-ptz-head: %s-frame and %s-travel must be at "
                       "least 1, and the travel at most %d",
                       i ? "tilt" : "pan", i ? "tilt" : "pan", INT32_MAX / 8);
            return;
        }
    }
    s->settle = timer_new_ns(QEMU_CLOCK_VIRTUAL, xm_ptz_settled, s);
    /* left anywhere, as a head is: a third of the way, not the middle */
    s->pos[0] = s->travel[0] * 8 / 3;
    s->pos[1] = s->travel[1] * 8 / 3;
}

static void xm_ptz_head_init(Object *obj)
{
    XmPtzHeadState *s = XM_PTZ_HEAD(obj);

    qdev_init_gpio_in(DEVICE(obj), xm_ptz_coil, 8);
    object_property_add_uint32_ptr(obj, "pan", &s->pos[0],
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "tilt", &s->pos[1],
                                   OBJ_PROP_FLAG_READWRITE);
}

static const Property xm_ptz_head_props[] = {
    DEFINE_PROP_UINT32("pan-travel", XmPtzHeadState, travel[0], 377),
    DEFINE_PROP_UINT32("tilt-travel", XmPtzHeadState, travel[1], 145),
    /* the steps that turn the lens by one whole picture */
    DEFINE_PROP_UINT32("pan-frame", XmPtzHeadState, frame[0], 92),
    DEFINE_PROP_UINT32("tilt-frame", XmPtzHeadState, frame[1], 52),
};

static void xm_ptz_head_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = xm_ptz_head_realize;
    device_class_set_props(dc, xm_ptz_head_props);
}

static const TypeInfo xm_ptz_head_info = {
    .name          = TYPE_XM_PTZ_HEAD,
    .parent        = TYPE_DEVICE,
    .instance_size = sizeof(XmPtzHeadState),
    .instance_init = xm_ptz_head_init,
    .class_init    = xm_ptz_head_class_init,
};

static void xm_ptz_head_register_types(void)
{
    type_register_static(&xm_ptz_head_info);
}

type_init(xm_ptz_head_register_types)
