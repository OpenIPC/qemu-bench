/*
 * What the person detectors behind fh-xbus and fh-vbus "find": the
 * "hd-boxes" property, "x,y,w,h,confidence;...": the box in per mille of
 * the picture, the confidence 0 to 100.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_FH_HD_BOXES_H
#define HW_MISC_FH_HD_BOXES_H

#include "qemu/bswap.h"
#include "qapi/error.h"

static inline bool fh_hd_box(const char *item, unsigned b[5])
{
    int end = 0;

    return sscanf(item, "%u,%u,%u,%u,%u%n", &b[0], &b[1], &b[2], &b[3],
                  &b[4], &end) == 5 && !item[end] && b[0] <= 1000 &&
           b[1] <= 1000 && b[2] <= 1000 - b[0] && b[3] <= 1000 - b[1] &&
           b[4] <= 100;
}

/*
 * A setter's value: the boxes, without the quotes the human monitor leaves
 * around a value; NULL and an error if fh_hd_boxes() would not use them all.
 */
static inline char *fh_hd_boxes_parse(const char *v, Error **errp)
{
    size_t len = strlen(v);
    bool quoted = len >= 2 && v[0] == '"' && v[len - 1] == '"';
    g_autofree char *spec = quoted ? g_strndup(v + 1, len - 2) : g_strdup(v);
    g_auto(GStrv) items = g_strsplit(spec, ";", 0);
    unsigned b[5];
    int n = 0;

    for (; items[n]; n++) {
        if (!fh_hd_box(items[n], b)) {
            error_setg(errp, "hd-boxes: '%s' is not x,y,w,h,confidence "
                       "(per mille of the picture, confidence 0 to 100)",
                       items[n]);
            return NULL;
        }
    }
    if (n > 8) {
        error_setg(errp, "hd-boxes: %d boxes, a detector gives up to 8", n);
        return NULL;
    }
    return g_steal_pointer(&spec);
}

/*
 * The boxes of "spec", up to 8, scaled to a w x h picture; five u16 each
 * into "out": x, y, w, h, confidence.
 */
static inline int fh_hd_boxes(const char *spec, uint32_t w, uint32_t h,
                              uint8_t *out)
{
    g_auto(GStrv) items = NULL;
    int n = 0;

    if (!spec[0]) {
        return 0;
    }
    items = g_strsplit(spec, ";", 0);
    for (int i = 0; items[i] && n < 8; i++) {
        unsigned b[5];

        if (!fh_hd_box(items[i], b)) {
            continue;
        }
        stw_le_p(out + n * 10 + 0, b[0] * w / 1000);
        stw_le_p(out + n * 10 + 2, b[1] * h / 1000);
        stw_le_p(out + n * 10 + 4, b[2] * w / 1000);
        stw_le_p(out + n * 10 + 6, b[3] * h / 1000);
        stw_le_p(out + n * 10 + 8, b[4]);
        n++;
    }
    return n;
}

#endif /* HW_MISC_FH_HD_BOXES_H */
