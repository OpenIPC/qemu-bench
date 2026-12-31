/*
 * Fullhan FH885xV200 video encoder (the VEU, "HHE": H.264 and H.265,
 * 0xE7000000, IRQ 4), at the interface the vendor's enc.ko sees.
 *
 * The VEU has an ARC of its own: enc.ko copies its firmware into the
 * block's RAM (0xE70C0000, 32 KiB), writes the boot words (0xE7080020..2C)
 * and pulses 0xE7080030 bit 4, then waits 100 ms for the firmware to say it
 * runs -- status 0xE7080000 bit 1, IRQ 4 -- or /dev/enc does not open.  The
 * firmware is not run here; what it shows the driver is:
 *   - 0xE7080000 status, write 1 to clear: bit 1 booted, bit 0 a frame
 *     done, bit 31 a ping's answer; 0xE7080018 the enable (~0 at boot);
 *     0xE7080014 the doorbell into 0xE7080010: bit 0 encode the job, bit 3
 *     halt, bit 4 ping; 0xE7080034 the job's DMA base in KiB;
 *   - 0xE7000030 / 0xE7000034 an idle handshake (34 follows 30's bit 1);
 *   - the job: a 0x3C0-byte struct ("F") the driver copies to 0xE70C7500
 *     before every doorbell, addresses in it 22-bit KiB offsets from the
 *     base F+0x170.  F+0x40/42 the coded size - 1, F+0x50 bit 1 H.264 (else
 *     H.265) and bits 5:4 2 = IDR, F+0x51 the QP, F+0x174/178 the input's
 *     Y and C, F+0x1E8 its stride / 16, F+0x100 its format (bit 0 the
 *     VPU's tiles, hw/misc/fh-v200-tile.h, bits 3:2 and 6:4 which; else
 *     NV12), F+0x360 (H.264) or F+0x1DC (H.265) the stream buffer, whose
 *     first F+0x250 16-byte units hold the parameter sets the driver writes
 *     before an IDR; F+0x254 is the room after them, in 16-byte units
 *     (enc.ko: the buffer's size / 16 - F+0x250);
 *   - the result: after the parameter sets, each NAL a 16-byte prefix
 *     ending in its start code and header, then the payload, padded to 16;
 *     F+0x260 the units written, F+0x27C the padding, F+0x290 the NAL count,
 *     F+0x291 the QP, F+0x264 non-zero on overflow, on FT-C203's die
 *     F+0x2F4 the NAL's type ([7:0]) and H.264's nal_ref_idc ([15:8]), from
 *     which its driver writes the prefix again; the NAL table at
 *     0xE70C7B00, {offset of the start code from the base, size}.
 * The slices are coded by hantro-h264.c / hevc-enc.c with slice headers for
 * the parameter sets the driver wrote, which only come with an IDR: they,
 * and the reconstruction a P picture refers to, are kept per channel, keyed
 * by the channel's own buffer at F+0x1D0 -- the CTU table the ARC625 writes
 * for smart mode, whose QP deltas a P picture follows (veu_qp_map()).  The
 * driver starts each frame through the ARC625's softcore ("HEVC_CB" from
 * hw/misc/fh-xbus.c) for H.264 too.
 *
 * FT-C203's enc.ko gives the VEU's interrupts to the ARC625
 * (ft_veu_register_interrupt(), hw/misc/fh-xbus.c) and takes a finished
 * frame from it in a PMU word instead (hw/misc/fh-pmu.c "veu-done-reg"),
 * so with "done-via-arc" a frame done pulses "arc-done" and leaves the
 * mailbox's bit 0 alone; the boot and ping answers stay in the mailbox.
 *
 * Molchip's FY01 (hw/arm/molchip.c) has the same block under another
 * memory map: "fw-size" and "job-offset" say where the job is, "linear"
 * that its input's pitch is the coded width, there being no F+0x1E8, and
 * that a compressed input with a chroma plane of its own is NV12
 * (hw/misc/mc-media.h).  Its driver does not look at the NAL table.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qapi/error.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "hantro-h264.h"
#include "hevc-enc.h"
#include "fh-v200-tile.h"

#define TYPE_FH_V200_VEU "fh-v200-veu"
OBJECT_DECLARE_SIMPLE_TYPE(FhV200VeuState, FH_V200_VEU)

#define FW_SIZE         0x8000  /* "fw-size" */
#define F_OFF           0x7500  /* "job-offset" */
#define F_SIZE          0x3C0
#define NALTAB_OFF      0x600   /* from the job */

#define MB_STATUS       0x00
#define MB_SET          0x04
#define MB_PENDING      0x10
#define MB_DOORBELL     0x14
#define MB_ENABLE       0x18
#define MB_RUN          0x30
#define MB_AXI          0x34

#define ST_DONE         (1u << 0)
#define ST_RUN          (1u << 1)
#define ST_PING         (1u << 31)

#define BOOT_NS         (100 * SCALE_US)
#define JOB_NS          (1 * SCALE_MS)
#define NCHAN           8
#define VEU_MAX_UNITS       (16 * MiB / 16)
#define VEU_MAX_HDR_UNITS   (64 * KiB / 16)

typedef struct VeuChan {
    uint32_t key;
    bool h265;
    int w, h;
    H264Enc h264;
    HevcEncHdr hevc;
    bool have_hevc;
    int poc;
    uint8_t *ry, *ruv;
    HevcEncRef *ref;
    bool have_ref;
} VeuChan;

struct FhV200VeuState {
    SysBusDevice parent_obj;

    MemoryRegion fw, mbox, top, lambda;
    qemu_irq irq;
    qemu_irq arc_done;
    bool done_via_arc;
    bool linear;
    uint32_t fw_size, job_off;
    QEMUTimer boot_timer, job_timer;
    uint32_t mb[0x40 / 4];
    uint32_t topr[0x100 / 4];
    uint32_t lam[0x100 / 4];
    VeuChan chan[NCHAN];
    unsigned next_slot;
    char *dump_dir;
    char *job_log;
    FILE *job_fp;               /* job_log, opened at realize */
    MemoryRegion *media_bus;    /* "media-bus": where it reads pictures */
    AddressSpace media_as, *as;
};

static void veu_update(FhV200VeuState *s)
{
    qemu_set_irq(s->irq, !!(s->mb[MB_STATUS / 4] & s->mb[MB_ENABLE / 4]));
}

static void veu_raise(FhV200VeuState *s, uint32_t bits)
{
    s->mb[MB_STATUS / 4] |= bits;
    veu_update(s);
}

/* a job finished, to wherever this SoC's driver takes it from */
static void veu_done(FhV200VeuState *s)
{
    if (s->done_via_arc) {
        qemu_irq_pulse(s->arc_done);
    } else {
        veu_raise(s, ST_DONE);
    }
}

static uint8_t *veu_f(FhV200VeuState *s)
{
    return (uint8_t *)memory_region_get_ram_ptr(&s->fw) + s->job_off;
}

static void veu_chan_free(VeuChan *c)
{
    g_free(c->ry);
    g_free(c->ruv);
    if (c->ref) {
        hevc_enc_ref_free(c->ref);
    }
    memset(c, 0, sizeof(*c));
}

static VeuChan *veu_chan(FhV200VeuState *s, uint32_t key, bool h265, int w,
                         int h)
{
    VeuChan *c;
    int i;

    for (i = 0; i < NCHAN; i++) {
        c = &s->chan[i];
        if (c->key == key && c->key) {
            if (c->h265 != h265 || c->w != w || c->h != h) {
                veu_chan_free(c);
                break;
            }
            return c;
        }
    }
    c = &s->chan[s->next_slot++ % NCHAN];
    veu_chan_free(c);
    c->key = key;
    c->h265 = h265;
    c->w = w;
    c->h = h;
    return c;
}

/* the job's input as NV12 at the coded size, edges repeated */
static void veu_input(FhV200VeuState *s, const uint8_t *F, int w, int h,
                      uint8_t *y, uint8_t *uv)
{
    const hwaddr base = (hwaddr)(ldl_le_p(F + 0x170) & 0x3FFFFF) << 10;
    const hwaddr ya = base + ((hwaddr)(ldl_le_p(F + 0x174) & 0x3FFFFF) << 10);
    const hwaddr ca = base + ((hwaddr)(ldl_le_p(F + 0x178) & 0x3FFFFF) << 10);
    const uint32_t fmt = ldl_le_p(F + 0x100);
    const int sw = s->linear ? w : MAX(lduw_le_p(F + 0x1E8) * 16, 16);
    int r, x;

    if ((fmt & 1) && (!s->linear || ya == ca)) {
        const unsigned t2 = extract32(fmt, 2, 2), t3 = extract32(fmt, 4, 3);
        const unsigned unit = t3 == 2 || t2 == 2 ? 256 : t2 ? 224 : 192;
        const int aw = ROUND_UP(sw, 64), ah = ROUND_UP(h, 4);
        const unsigned stride = fh_tile_stride(unit, sw);
        g_autofree uint8_t *ty = g_malloc((size_t)aw * ah);
        g_autofree uint8_t *tb = g_malloc((size_t)aw / 2 * ah / 2);
        g_autofree uint8_t *tr = g_malloc((size_t)aw / 2 * ah / 2);
        g_autofree uint8_t *row = g_malloc(stride);
        int tx;

        for (r = 0; r < ah / 4; r++) {
            dma_memory_read(s->as, ya + (hwaddr)r * stride,
                            row, stride, MEMTXATTRS_UNSPECIFIED);
            for (tx = 0; tx < aw / 64; tx++) {
                fh_tile_unpack(row + tx * unit, unit,
                               ty + (size_t)r * 4 * aw + tx * 64, aw,
                               tb + (size_t)r * 2 * (aw / 2) + tx * 32,
                               tr + (size_t)r * 2 * (aw / 2) + tx * 32,
                               aw / 2);
            }
        }
        for (r = 0; r < h; r++) {
            const uint8_t *src = ty + (size_t)MIN(r, ah - 1) * aw;

            for (x = 0; x < w; x++) {
                y[(size_t)r * w + x] = src[MIN(x, aw - 1)];
            }
        }
        for (r = 0; r < h / 2; r++) {
            const size_t sr = (size_t)MIN(r, ah / 2 - 1) * (aw / 2);

            for (x = 0; x < w / 2; x++) {
                const int sx = MIN(x, aw / 2 - 1);

                uv[(size_t)r * w + 2 * x] = tb[sr + sx];
                uv[(size_t)r * w + 2 * x + 1] = tr[sr + sx];
            }
        }
    } else {
        for (r = 0; r < h; r++) {
            dma_memory_read(s->as, ya + (hwaddr)r * sw,
                            y + (size_t)r * w, MIN(w, sw),
                            MEMTXATTRS_UNSPECIFIED);
        }
        for (r = 0; r < h / 2; r++) {
            dma_memory_read(s->as, ca + (hwaddr)r * sw,
                            uv + (size_t)r * w, MIN(w, sw),
                            MEMTXATTRS_UNSPECIFIED);
        }
    }
}

/* the length of the start code and NAL header leading an encoder's output */
static size_t veu_nal_lead(const uint8_t *p, size_t n, bool h265)
{
    size_t sc = n >= 4 && !p[0] && !p[1] && !p[2] && p[3] == 1 ? 4 :
                n >= 3 && !p[0] && !p[1] && p[2] == 1 ? 3 : 0;

    return sc ? sc + (h265 ? 2 : 1) : 0;
}

/* "job-log": one line per job -- the channel's key, the codec, IDR or P,
 * the QP the driver asked for and the bytes coded (0 on overflow) -- so a
 * test sees the vendor's rate control at work: the QP is the driver's
 * choice, made from the sizes this model reports back. */
static void veu_log_job(FhV200VeuState *s, uint32_t key, bool h265,
                        bool idr, int qp, size_t bytes)
{
    if (!s->job_fp) {
        return;
    }
    fprintf(s->job_fp, "%" PRId64 " %08x %s %s %d %zu\n",
            qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL), key,
            h265 ? "h265" : "h264", idr ? "I" : "P", qp, bytes);
    fflush(s->job_fp);
}

/*
 * Smart mode's QP map for a w x h picture: F+0x1D0 is the CTU table the
 * ARC625 writes for the frame before the driver rings the doorbell (176
 * bytes a 64 x 64 CTU, raster; "v_venc" 0x017C4305, hw/misc/fh-xbus.c),
 * and the twin's ARC puts a QP delta for each of the CTU's 16 16x16s in
 * bytes 0..15 under the mark "TWQP" at the end.  A delta per 16x16 of the
 * picture, or NULL where any record lacks the mark (no table written: a
 * normal encoder's buffer, or one from before the ARC ran) or every delta
 * is 0.  The first record's mark is cleared once read, so a table serves
 * the one frame it was written for.
 */
#define VEU_CTU_REC     176
#define VEU_CTU_MARK    0x50515754u

static int8_t *veu_qp_map(FhV200VeuState *s, hwaddr tab, int w, int h)
{
    const int cw = (w + 63) / 64, ch = (h + 63) / 64;
    const int mw = (w + 15) / 16, mh = (h + 15) / 16;
    g_autofree uint8_t *rec = g_malloc((size_t)cw * ch * VEU_CTU_REC);
    g_autofree int8_t *map = g_malloc0((size_t)mw * mh);
    bool any = false;
    int cx, cy, k;

    if (dma_memory_read(&address_space_memory, tab, rec,
                        (size_t)cw * ch * VEU_CTU_REC,
                        MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
        return NULL;
    }
    for (cy = 0; cy < ch; cy++) {
        for (cx = 0; cx < cw; cx++) {
            const uint8_t *r = rec + ((size_t)cy * cw + cx) * VEU_CTU_REC;

            if (ldl_le_p(r + VEU_CTU_REC - 4) != VEU_CTU_MARK) {
                return NULL;
            }
            for (k = 0; k < 16; k++) {
                const int mx = cx * 4 + (k & 3), my = cy * 4 + (k >> 2);

                if (mx < mw && my < mh) {
                    map[my * mw + mx] = (int8_t)r[k];
                    any |= r[k] != 0;
                }
            }
        }
    }
    /* Read once: the ARC writes the table for every frame it is asked
     * about, and a frame it was not asked about (a normal channel's) must
     * not take an older one's deltas. */
    address_space_stl_le(&address_space_memory, tab + VEU_CTU_REC - 4, 0,
                         MEMTXATTRS_UNSPECIFIED, NULL);
    return any ? g_steal_pointer(&map) : NULL;
}

static void veu_job(void *opaque)
{
    FhV200VeuState *s = opaque;
    uint8_t *F = veu_f(s);
    uint8_t *tab = F + NALTAB_OFF;
    const bool h265 = !(F[0x50] & 2), idr = extract32(F[0x50], 4, 2) == 2;
    const int qp = F[0x51] & 0x3F;
    const int w = ((lduw_le_p(F + 0x40) & 0xFFF) + 1) & ~15;
    const int h = ((lduw_le_p(F + 0x42) & 0xFFF) + 1) & ~15;
    const uint32_t base_kb = ldl_le_p(F + 0x170) & 0x3FFFFF;
    const hwaddr base = (hwaddr)base_kb << 10;
    const hwaddr S = base +
        ((hwaddr)(ldl_le_p(F + (h265 ? 0x1DC : 0x360)) & 0x3FFFFF) << 10);
    const uint32_t hdr16 = ldl_le_p(F + 0x250), cap16 = ldl_le_p(F + 0x254);
    const uint32_t key = (base_kb + (ldl_le_p(F + 0x1D0) & 0x3FFFFF)) << 10;
    const hwaddr P = S + (hwaddr)hdr16 * 16;
    g_autofree uint8_t *y = NULL, *uv = NULL, *out = NULL;
    g_autofree int8_t *qmap = NULL;
    size_t cap, n = 0, lead, payload;
    uint32_t units, pad;
    VeuChan *c;

    s->mb[MB_AXI / 4] = base_kb;
    /* the room after the parameter sets (F+0x254), and those (F+0x250):
     * a stream buffer is at most a few MiB, so anything else is a job the
     * firmware would refuse too */
    if (w < 16 || h < 16 || cap16 < 2 || cap16 > VEU_MAX_UNITS ||
        hdr16 > VEU_MAX_HDR_UNITS) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "fh-v200-veu: job %dx%d, %u + %u units\n",
                      w, h, hdr16, cap16);
        stl_le_p(F + 0x264, 1);
        stl_le_p(F + 0x260, 0);
        F[0x290] = 0;
        veu_done(s);
        return;
    }
    c = veu_chan(s, key, h265, w, h);
    if (idr && hdr16) {
        g_autofree uint8_t *hb = g_malloc((size_t)hdr16 * 16);

        dma_memory_read(&address_space_memory, S, hb, (size_t)hdr16 * 16,
                        MEMTXATTRS_UNSPECIFIED);
        if (h265) {
            c->have_hevc = hevc_enc_parse_headers(&c->hevc, hb,
                                                  (size_t)hdr16 * 16);
        } else {
            h264_enc_parse_headers(&c->h264, hb, (size_t)hdr16 * 16);
        }
    }
    /* zeroed: an NV12 stride narrower than the picture leaves the rest */
    y = g_malloc0((size_t)w * h);
    uv = g_malloc0((size_t)w * h / 2);
    veu_input(s, F, w, h, y, uv);
    cap = (size_t)(cap16 - 1) * 16;
    out = g_malloc(cap + 64);
    qmap = idr ? NULL : veu_qp_map(s, base + ((hwaddr)(ldl_le_p(F + 0x1D0) &
                                                    0x3FFFFF) << 10), w, h);
    if (h265) {
        HevcEncRef *recon = hevc_enc_ref_new();

        if (idr) {
            c->poc = 0;
        } else {
            c->poc++;
        }
        if (c->have_hevc) {
            c->hevc.prm.qp_delta = qmap;
            c->hevc.prm.qp_delta_w = (w + 15) / 16;
            c->hevc.prm.qp_delta_h = (h + 15) / 16;
            n = hevc_enc_hdr_frame(&c->hevc, qp, !idr && c->have_ref, c->poc,
                                   c->have_ref ? c->ref : NULL, recon,
                                   y, w, h, w, uv, w, out, cap);
            c->hevc.prm.qp_delta = NULL;
        }
        if (c->ref) {
            hevc_enc_ref_free(c->ref);
        }
        c->ref = recon;
        c->have_ref = n > 0;
    } else {
        if (!c->ry) {
            c->ry = g_malloc0((size_t)w * h);
            c->ruv = g_malloc0((size_t)w * h / 2);
        }
        c->h264.qp_delta = qmap;
        n = h264_enc_frame_ref(&c->h264, idr, !idr, qp, w / 16, h / 16,
                               y, w, uv, w, c->ry, c->ruv, c->ry, c->ruv,
                               out, cap);
        c->h264.qp_delta = NULL;
    }
    lead = veu_nal_lead(out, n, h265);
    if (!n || n > cap || !lead) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "fh-v200-veu: %s %dx%d %s: %zu bytes of %zu%s\n",
                      h265 ? "H.265" : "H.264", w, h, idr ? "IDR" : "P", n,
                      cap, n ? "" : " (no parameter sets yet)");
        /* overflow -- also for a P picture with no parameter sets yet
         * (before the first IDR, or after a restore): the driver then
         * drops the frame and makes the next an IDR */
        stl_le_p(F + 0x264, 1);
        stl_le_p(F + 0x260, 0);
        stl_le_p(F + 0x27C, 0);
        F[0x290] = 0;
        F[0x291] = qp;
        veu_log_job(s, key, h265, idr, qp, 0);
        veu_done(s);
        return;
    }
    payload = n - lead;
    veu_log_job(s, key, h265, idr, qp, n);
    /* the 16-byte prefix ends in the start code and header */
    {
        uint8_t prefix[16] = { 0 };
        const size_t sc = lead - (h265 ? 2 : 1);

        memcpy(prefix + 16 - lead, out, lead);
        if (sc == 3) {
            prefix[16 - lead - 1] = 0;
        }
        dma_memory_write(&address_space_memory, P, prefix, 16,
                         MEMTXATTRS_UNSPECIFIED);
    }
    dma_memory_write(&address_space_memory, P + 16, out + lead, payload,
                     MEMTXATTRS_UNSPECIFIED);
    pad = (16 - payload % 16) % 16;
    if (pad) {
        static const uint8_t zero[16];

        dma_memory_write(&address_space_memory, P + 16 + payload, zero, pad,
                         MEMTXATTRS_UNSPECIFIED);
    }
    units = 1 + (payload + 15) / 16;
    stl_le_p(F + 0x260, units);
    stl_le_p(F + 0x264, 0);
    stl_le_p(F + 0x27C, pad);
    stl_le_p(F + 0x284, 0);
    stq_le_p(F + 0x288, (uint64_t)w * h * 4);
    F[0x290] = 1;
    F[0x291] = qp;
    stl_le_p(F + 0x294, 1000000);
    stl_le_p(F + 0x2EC, 0);
    if (s->done_via_arc) {
        const uint8_t nh = out[lead - (h265 ? 2 : 1)];

        stl_le_p(F + 0x2F4, h265 ? extract32(nh, 1, 6) :
                 extract32(nh, 0, 5) | extract32(nh, 5, 2) << 8);
    }
    /* the start code's offset from the base: 11 (H.264) / 10 (H.265) in */
    stl_le_p(tab, P - base + (h265 ? 10 : 11));
    stl_le_p(tab + 4, (h265 ? 6 : 5) + payload);
    if (s->dump_dir) {
        g_autofree char *f = g_strdup_printf("%s/veu-%08x.%s", s->dump_dir,
                                             key, h265 ? "h265" : "h264");
        FILE *fp = fopen(f, "ab");

        if (fp) {
            if (idr && hdr16) {
                g_autofree uint8_t *hb = g_malloc((size_t)hdr16 * 16);

                dma_memory_read(&address_space_memory, S, hb,
                                (size_t)hdr16 * 16, MEMTXATTRS_UNSPECIFIED);
                fwrite(hb, 1, (size_t)hdr16 * 16, fp);
            }
            fwrite(out, 1, n, fp);
            fclose(fp);
        }
    }
    veu_done(s);
}

static void veu_boot(void *opaque)
{
    FhV200VeuState *s = opaque;

    s->mb[MB_AXI / 4] = 0x280000;
    veu_raise(s, ST_RUN);
}

static uint64_t mbox_read(void *opaque, hwaddr off, unsigned size)
{
    FhV200VeuState *s = opaque;

    return off < sizeof(s->mb) ? s->mb[off / 4] : 0;
}

static void mbox_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    FhV200VeuState *s = opaque;
    uint32_t old;

    if (off >= sizeof(s->mb)) {
        return;
    }
    switch (off) {
    case MB_STATUS:
        s->mb[off / 4] &= ~val;
        veu_update(s);
        return;
    case MB_SET:
        veu_raise(s, val);
        return;
    case MB_PENDING:
        s->mb[off / 4] &= ~val;
        return;
    case MB_DOORBELL:
        if (val & 1) {
            timer_mod(&s->job_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + JOB_NS);
        }
        if (val & 8) {
            timer_del(&s->job_timer);
        }
        if (val & 0x10) {
            veu_raise(s, ST_PING);
        }
        return;
    case MB_ENABLE:
        s->mb[off / 4] = val;
        veu_update(s);
        return;
    case MB_RUN:
        old = s->mb[off / 4];
        s->mb[off / 4] = val;
        if ((old & 0x10) && !(val & 0x10)) {
            /* the ARC out of reset: it runs the firmware and says so */
            timer_del(&s->job_timer);
            timer_mod(&s->boot_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + BOOT_NS);
        }
        return;
    }
    s->mb[off / 4] = val;
}

static const MemoryRegionOps mbox_ops = {
    .read = mbox_read,
    .write = mbox_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static uint64_t top_read(void *opaque, hwaddr off, unsigned size)
{
    FhV200VeuState *s = opaque;

    if (off == 0x34) {
        return !!(s->topr[0x30 / 4] & 2);
    }
    return s->topr[off / 4];
}

static void top_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    FhV200VeuState *s = opaque;

    s->topr[off / 4] = val;
}

static const MemoryRegionOps top_ops = {
    .read = top_read,
    .write = top_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static uint64_t lam_read(void *opaque, hwaddr off, unsigned size)
{
    return ((uint32_t *)opaque)[off / 4];
}

static void lam_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    ((uint32_t *)opaque)[off / 4] = val;
}

static const MemoryRegionOps lam_ops = {
    .read = lam_read,
    .write = lam_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void fh_v200_veu_reset(DeviceState *dev)
{
    FhV200VeuState *s = FH_V200_VEU(dev);
    int i;

    timer_del(&s->boot_timer);
    timer_del(&s->job_timer);
    memset(s->mb, 0, sizeof(s->mb));
    memset(s->topr, 0, sizeof(s->topr));
    memset(s->lam, 0, sizeof(s->lam));
    for (i = 0; i < NCHAN; i++) {
        veu_chan_free(&s->chan[i]);
    }
    s->next_slot = 0;
    veu_update(s);
}

static void fh_v200_veu_realize(DeviceState *dev, Error **errp)
{
    FhV200VeuState *s = FH_V200_VEU(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    if (s->fw_size < NALTAB_OFF + 8 ||
        s->job_off > s->fw_size - NALTAB_OFF - 8) {
        error_setg(errp, "fh-v200-veu: job at 0x%x of 0x%x", s->job_off,
                   s->fw_size);
        return;
    }
    if (!memory_region_init_ram(&s->fw, OBJECT(dev), "fh-v200-veu.fw",
                                s->fw_size, errp)) {
        return;
    }
    /* appended to: a reboot the guest asks for is the same run.  A path
     * that cannot be written fails here rather than leaving a test with an
     * empty log that reads as no jobs */
    if (s->job_log && !(s->job_fp = fopen(s->job_log, "a"))) {
        error_setg_errno(errp, errno, "fh-v200-veu: job-log %s", s->job_log);
        return;
    }
    memory_region_init_io(&s->mbox, OBJECT(dev), &mbox_ops, s,
                          "fh-v200-veu.mailbox", 0x40);
    memory_region_init_io(&s->top, OBJECT(dev), &top_ops, s,
                          "fh-v200-veu.top", 0x100);
    memory_region_init_io(&s->lambda, OBJECT(dev), &lam_ops, s->lam,
                          "fh-v200-veu.lambda", 0x100);
    sysbus_init_mmio(sbd, &s->fw);
    sysbus_init_mmio(sbd, &s->mbox);
    sysbus_init_mmio(sbd, &s->top);
    sysbus_init_mmio(sbd, &s->lambda);
    sysbus_init_irq(sbd, &s->irq);
    qdev_init_gpio_out_named(dev, &s->arc_done, "arc-done", 1);
    if (s->media_bus) {
        address_space_init(&s->media_as, s->media_bus, "fh-v200-veu.media");
        s->as = &s->media_as;
    } else {
        s->as = &address_space_memory;
    }
    timer_init_ns(&s->boot_timer, QEMU_CLOCK_VIRTUAL, veu_boot, s);
    timer_init_ns(&s->job_timer, QEMU_CLOCK_VIRTUAL, veu_job, s);
}

/*
 * The channels' parameter sets and reconstructions are not migrated: the
 * first P picture after a restore finds none and overflows, and the
 * driver's IDR that follows sets them up again.
 */
static int fh_v200_veu_post_load(void *opaque, int version_id)
{
    FhV200VeuState *s = opaque;
    int i;

    for (i = 0; i < NCHAN; i++) {
        veu_chan_free(&s->chan[i]);
    }
    veu_update(s);
    return 0;
}

static const VMStateDescription vmstate_fh_v200_veu = {
    .name = TYPE_FH_V200_VEU,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = fh_v200_veu_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(mb, FhV200VeuState, 0x40 / 4),
        VMSTATE_UINT32_ARRAY(topr, FhV200VeuState, 0x100 / 4),
        VMSTATE_UINT32_ARRAY(lam, FhV200VeuState, 0x100 / 4),
        VMSTATE_TIMER(boot_timer, FhV200VeuState),
        VMSTATE_TIMER(job_timer, FhV200VeuState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property fh_v200_veu_props[] = {
    /* DIR/veu-<channel>.h264 / .h265: each channel's stream as coded */
    DEFINE_PROP_STRING("dump-dir", FhV200VeuState, dump_dir),
    /* FILE: a line per job, veu_log_job() */
    DEFINE_PROP_STRING("job-log", FhV200VeuState, job_log),
    /* a frame done goes to "arc-done", not the mailbox (FT-C203) */
    DEFINE_PROP_BOOL("done-via-arc", FhV200VeuState, done_via_arc, false),
    DEFINE_PROP_UINT32("fw-size", FhV200VeuState, fw_size, FW_SIZE),
    DEFINE_PROP_UINT32("job-offset", FhV200VeuState, job_off, F_OFF),
    DEFINE_PROP_BOOL("linear", FhV200VeuState, linear, false),
    /* the bus it reads its pictures through, when not the system's
     * (FT-C203's loop window, hw/arm/fullhan.c); the stream is DDR's */
    DEFINE_PROP_LINK("media-bus", FhV200VeuState, media_bus,
                     TYPE_MEMORY_REGION, MemoryRegion *),
};

static void fh_v200_veu_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = fh_v200_veu_realize;
    dc->vmsd = &vmstate_fh_v200_veu;
    device_class_set_legacy_reset(dc, fh_v200_veu_reset);
    device_class_set_props(dc, fh_v200_veu_props);
}

static const TypeInfo fh_v200_veu_info = {
    .name           = TYPE_FH_V200_VEU,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(FhV200VeuState),
    .class_init     = fh_v200_veu_class_init,
};

static void fh_v200_veu_register_types(void)
{
    type_register_static(&fh_v200_veu_info);
}

type_init(fh_v200_veu_register_types)
