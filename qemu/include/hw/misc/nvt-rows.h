/*
 * Novatek models: pixel work split into bands of rows, each on a thread
 * of a pool kept for them, for filters whose rows are independent (each
 * output row a function of an input copy).  The result is the same as one pass over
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

/* one call's bands: how many are still out on the pool */
typedef struct NvtRowsCall {
    QemuMutex lock;
    QemuCond done;
    unsigned left;
} NvtRowsCall;

typedef struct NvtRowsBand {
    NvtRowsFn *fn;
    void *opaque;
    uint32_t y0, y1;
    NvtRowsCall *call;
} NvtRowsBand;

static inline void nvt_rows_run(gpointer data, gpointer user)
{
    NvtRowsBand *b = data;

    b->fn(b->opaque, b->y0, b->y1);
    qemu_mutex_lock(&b->call->lock);
    if (!--b->call->left) {
        qemu_cond_signal(&b->call->done);
    }
    qemu_mutex_unlock(&b->call->lock);
}

/*
 * The threads the bands run on: a pool made once and kept, not threads
 * made and joined at each call (a VPE job makes some 30 calls).  The
 * bands never wait for one another, so callers can share it.
 */
static inline GThreadPool *nvt_rows_pool(void)
{
    static gsize once;
    static GThreadPool *pool;

    if (g_once_init_enter(&once)) {
        pool = g_thread_pool_new(nvt_rows_run, NULL,
                                 NVT_ROWS_MAX_THREADS - 1, FALSE, NULL);
        g_once_init_leave(&once, 1);
    }
    return pool;
}

/* fn over rows [0, h) in up to threads bands, the first on the caller */
static inline void nvt_rows(unsigned threads, uint32_t h, NvtRowsFn *fn,
                            void *opaque)
{
    NvtRowsBand band[NVT_ROWS_MAX_THREADS];
    NvtRowsCall call;
    unsigned n = MIN(MIN(threads, NVT_ROWS_MAX_THREADS),
                     h / NVT_ROWS_MIN_BAND), i;
    GThreadPool *pool;

    if (n <= 1) {
        fn(opaque, 0, h);
        return;
    }
    pool = nvt_rows_pool();
    qemu_mutex_init(&call.lock);
    qemu_cond_init(&call.done);
    call.left = n - 1;
    for (i = 0; i < n; i++) {
        band[i] = (NvtRowsBand) { fn, opaque, (uint64_t)h * i / n,
                                  (uint64_t)h * (i + 1) / n, &call };
    }
    for (i = 1; i < n; i++) {
        g_thread_pool_push(pool, &band[i], NULL);
    }
    fn(opaque, band[0].y0, band[0].y1);
    qemu_mutex_lock(&call.lock);
    while (call.left) {
        qemu_cond_wait(&call.done, &call.lock);
    }
    qemu_mutex_unlock(&call.lock);
    qemu_cond_destroy(&call.done);
    qemu_mutex_destroy(&call.lock);
}

#endif
