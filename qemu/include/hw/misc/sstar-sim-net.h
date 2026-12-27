/*
 * A SigmaStar "SIM2" network, run from its graph (sstar-sim-net.c).
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_SSTAR_SIM_NET_H
#define HW_MISC_SSTAR_SIM_NET_H

typedef struct SstarSimNet SstarSimNet;

/* What the network gives, the last axis inmost */
typedef struct SstarSimTensor {
    int nd;
    int dim[6];
    int bytes;                  /* 1 (unsigned), 2 (signed) or 4 (float) */
    size_t count;
    float scale;
    const int16_t *data;        /* after a run; a float is this x scale */
} SstarSimTensor;

/*
 * NULL, with the reason in *why, for a file this cannot run.  @fb is the graph
 * with its constants; for @ifado, the whole file.
 */
SstarSimNet *sstar_sim_net_new(const uint8_t *fb, size_t len, bool ifado,
                               const char **why);
void sstar_sim_net_free(SstarSimNet *net);

/* The picture it takes, NV12 with lines a multiple of 16 bytes apart */
size_t sstar_sim_net_input_bytes(SstarSimNet *net);
int sstar_sim_net_outputs(SstarSimNet *net);
const SstarSimTensor *sstar_sim_net_output(SstarSimNet *net, int n);

/*
 * Takes a while (0.2 s for a stock camera's detector): not for the main loop.
 * Once another thread sets @cancel, atomically, it returns soon, with the
 * outputs unfinished.
 */
void sstar_sim_net_run(SstarSimNet *net, const uint8_t *in,
                       const bool *cancel);

#endif
