/*
 * Novatek models: pixel work split into bands of rows, each on a thread
 * of its own, for filters whose rows are independent (each output row a
 * function of an input copy).  The result is the same as one pass over
 * all rows, whatever the number of threads.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_NVT_ROWS_H
#define HW_MISC_NVT_ROWS_H

#include "qemu/thread.h"

#define NVT_ROWS_MAX_THREADS    16
#define NVT_ROWS_MIN_BAND       16      /* rows: smaller work stays whole */

/* rows [y0, y1) of the work opaque describes */
typedef void NvtRowsFn(void *opaque, uint32_t y0, uint32_t y1);

typedef struct NvtRowsBand {
    NvtRowsFn *fn;
    void *opaque;
    uint32_t y0, y1;
} NvtRowsBand;

static inline void *nvt_rows_thread(void *opaque)
{
    NvtRowsBand *b = opaque;

    b->fn(b->opaque, b->y0, b->y1);
    return NULL;
}

/* fn over rows [0, h) in up to threads bands, the first on the caller */
static inline void nvt_rows(unsigned threads, uint32_t h, NvtRowsFn *fn,
                            void *opaque)
{
    NvtRowsBand band[NVT_ROWS_MAX_THREADS];
    QemuThread t[NVT_ROWS_MAX_THREADS];
    unsigned n = MIN(MIN(threads, NVT_ROWS_MAX_THREADS),
                     h / NVT_ROWS_MIN_BAND), i;

    if (n <= 1) {
        fn(opaque, 0, h);
        return;
    }
    for (i = 0; i < n; i++) {
        band[i] = (NvtRowsBand) { fn, opaque, (uint64_t)h * i / n,
                                  (uint64_t)h * (i + 1) / n };
    }
    for (i = 1; i < n; i++) {
        qemu_thread_create(&t[i], "nvt-rows", nvt_rows_thread, &band[i],
                           QEMU_THREAD_JOINABLE);
    }
    fn(opaque, band[0].y0, band[0].y1);
    for (i = 1; i < n; i++) {
        qemu_thread_join(&t[i]);
    }
}

#endif
