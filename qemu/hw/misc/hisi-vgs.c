/*
 * HiSilicon V4 / V5 VGS (graphics / scaling engine): Hi3516CV608 / CV610 /
 * CV613, and XMedia xm720 (GK7205V510) whose xm_vgs.ko VGS_HAL_* has the
 * same front end
 *
 * VGS is what produces a VPSS *extended* channel's picture: VPSS paints
 * only its physical channels, and mod_vpp.o's vpp_submit_ext_chn_frame_to_vgs
 * hands that frame to vpp_add_online_task -> vgs_add_online_task, which
 * scales it into the extended channel's buffer (#273).  majestic's motion
 * detection reads extended channel 3, and the SDK's sample_ive case 7
 * ("VI->VPSS->IVE->VGS->VENC") takes the same path.
 *
 * A job is a list of register images in DDR, as on VPSS and VEDU.  From
 * mod_vgs.o:
 *
 *   - the "HAL" setters write into a *node image*, not the device:
 *     vgs_hal_set_mask -> image + 0xf0, vgs_hal_set_node_id -> + 0xf4,
 *     vgs_hal_set_next -> + 0xf8.  vgs_drv_comm_working chains the list by
 *     writing each node's physical address into the previous node's + 0xf8
 *     and 0 into the last one's;
 *   - only vgs_hal_start, _get_int_status, _clr_int, _get_node_id and
 *     _set_miscellaneous touch the device.  Start writes the first node's
 *     physical address to + 0xf8, *reads it back* and complains ("not
 *     match") if it did not stick, then writes 1 to + 0x300;
 *   - vgs_drv_comm_irq_proc takes any non-zero bit of + 0x314 [9:0] as a
 *     completion, reads + 0xf4 for the node that finished -- comparing it
 *     against the id it recorded, and logging if they differ -- and clears
 *     + 0x310 with the status it read.
 *
 * So the device raises bit 1 (node done) for the job, and reports the last
 * node of the chain in + 0xf4.  xm_vgs.ko is stricter than mod_vgs.o: its
 * VGS_DRV_IsWrongInt wants + 0x314 [11:0] to be exactly 0x2.
 *
 * layout=1 is the Hi3536DV100's VGS (0x13100000, SPI 28; its vgs.o), the
 * engine its VPSS module has instead of hardware of its own: every VPSS
 * channel picture is a VGS "online" task.  The same chain, other offsets:
 *
 *   - MMIO: 0x2fc the first node (VGS_HAL_Start reads it back), 0x300
 *     START (1), 0x304 the status, its low byte 1 = done (IsWrongInt: 2
 *     timeout, 4 bus error, 0x80 decompression), 0x308 written 1s clear,
 *     0xf4 the id of the node that finished (checked against the last);
 *   - the node (0x670 bytes): + 0xf4 its id, + 0xfc its interrupt mask
 *     (bit 0, done, on the last node only), + 0x2fc the next;
 *   - the picture (VGS_DRV_SetVgsReg): + 0x000 bit 3 writes the output,
 *     bit 16 letterboxes it; + 0x004 [15:12] / [20:16] the output's /
 *     input's format, 0 semi-planar 4:2:0; + 0x00c the input size, (w - 1)
 *     | (h - 1) << 16, 13 bits each; + 0x020 bit 0 compressed, bit 6 in
 *     64x16 tiles; + 0x02c / 0x030 / 0x034 its Y, C and strides (Y | C <<
 *     16; a crop is already in the addresses); + 0x070 / 0x074 / 0x078 /
 *     0x07c the output's size, Y, C and strides; letterboxed, + 0x154 the
 *     picture's x | y << 16 in it, + 0x158 its size, + 0x15c the colour
 *     around it (RGB).
 *
 * Inputs in tiles or compressed (VDEC can be set to give either) are not
 * modelled: such a node completes with nothing written.  Nodes that draw
 * on a picture in place (cover, OSD, lines, the luma sums) complete as
 * they are.
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "qom/object.h"

#define TYPE_HISI_VGS "hisi-vgs"
OBJECT_DECLARE_SIMPLE_TYPE(HisiVgsState, HISI_VGS)

#define VGS_REG_SIZE        0x1000
#define VGS_MMIO_SIZE       0x10000  /* vgs.o dumps 0x4100 bytes of it */
#define VGS_NODE_SIZE       0x690    /* xm_vgs.ko's node stride */
#define VGS_NODE_MAX        64

#define VGS_MASK            0x0f0
#define VGS_NODE_ID         0x0f4
#define VGS_NEXT            0x0f8
#define VGS_START           0x300
#define VGS_INT_CLR         0x310
#define VGS_INT_STATUS      0x314
#define VGS_MISC            0x330

/* xm720 node: the picture in, scaled to the picture out (see vgs_scale) */
#define VGS_SRC_SIZE        0x404    /* (w - 1) | (h - 1) << 16 */
#define VGS_SRC_CTRL        0x408    /* bit 31: load YUV */
#define VGS_SRC_Y           0x464
#define VGS_SRC_C           0x46c
#define VGS_SRC_STRIDE      0x474    /* Y | C << 16 */
#define VGS_DST_SIZE        0x538
#define VGS_DST_CTRL        0x53c    /* bit 31: write YUV, [17:12] format */
#define VGS_DST_Y           0x544
#define VGS_DST_C           0x55c
#define VGS_DST_STRIDE      0x564
#define VGS_CTRL_YUV        (1u << 31)
#define VGS_DST_FMT(c)      (((c) >> 12) & 0x3f)    /* 0: semi-planar 4:2:0 */
#define VGS_MAX_DIM         4096
#define VGS_INT_DONE        (1u << 1)
#define VGS_INT_BUS_ERR     (1u << 3)   /* an error xm_vgs.ko reports */
/* pixels one START may scale: the camera's jobs are ~1 MP */
#define VGS_JOB_PIXELS      (16 * 1024 * 1024)

/* Hi3536DV100 (layout 1) */
#define DV_NODE_SIZE        0x670
#define DV_NODE_ID          0x0f4
#define DV_MASK             0x0fc
#define DV_NEXT             0x2fc
#define DV_START            0x300
#define DV_INT_STATUS       0x304
#define DV_INT_CLR          0x308
#define DV_CTRL             0x000    /* bit 3 write, bit 16 letterbox */
#define DV_FMT              0x004
#define DV_SRC_SIZE         0x00c
#define DV_SRC_FMT          0x020    /* bit 0 compressed, bit 6 tile64 */
#define DV_SRC_Y            0x02c
#define DV_SRC_C            0x030
#define DV_SRC_STRIDE       0x034
#define DV_DST_SIZE         0x070
#define DV_DST_Y            0x074
#define DV_DST_C            0x078
#define DV_DST_STRIDE       0x07c
#define DV_BOX_XY           0x154
#define DV_BOX_SIZE         0x158
#define DV_BOX_COLOUR       0x15c
#define DV_INT_DONE         (1u << 0)
#define DV_INT_BUS_ERR      (1u << 2)

/* a job takes about this long; completion is never raised inside START */
#define VGS_JOB_NS          200000

struct HisiVgsState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *timer;

    uint32_t regs[VGS_REG_SIZE / 4];
    uint32_t status;                /* raised when the job's timer fires */
    uint32_t done_id;
    bool busy;

    char *dump_dir;
    uint32_t dumped;
    bool trace;
    uint32_t layout;                /* 1: Hi3536DV100 */
};

/* the layout's offsets: MMIO and node share them */
static uint32_t vgs_off_next(HisiVgsState *s)
{
    return s->layout ? DV_NEXT : VGS_NEXT;
}

static uint32_t vgs_off_id(HisiVgsState *s)
{
    return s->layout ? DV_NODE_ID : VGS_NODE_ID;
}

static uint32_t vgs_off_status(HisiVgsState *s)
{
    return s->layout ? DV_INT_STATUS : VGS_INT_STATUS;
}

/*
 * Each node is dumped as its own file, so the layout can be read off a
 * real run (-global hisi-vgs.dump-dir=DIR).
 */
static void vgs_dump_node(HisiVgsState *s, uint32_t addr,
                          const uint32_t *node)
{
    g_autofree char *path = NULL;

    if (!s->dump_dir) {
        return;
    }
    path = g_strdup_printf("%s/vgs-node-%04u-%08x.bin", s->dump_dir,
                           s->dumped++, addr);
    g_file_set_contents(path, (const char *)node,
                        s->layout ? DV_NODE_SIZE : VGS_NODE_SIZE, NULL);
}

/* one plane, nearest neighbour; bpp 2 moves a 4:2:0 chroma pair */
static bool vgs_scale_plane(uint32_t src, int sw, int sh, int ss,
                            uint32_t dst, int dw, int dh, int ds, int bpp)
{
    g_autofree uint8_t *in = g_malloc((size_t)ss * sh);
    g_autofree uint8_t *row = g_malloc((size_t)dw * bpp);
    int x, y;

    if (dma_memory_read(&address_space_memory, src, in, (size_t)ss * sh,
                        MEMTXATTRS_UNSPECIFIED)) {
        return false;
    }
    for (y = 0; y < dh; y++) {
        const uint8_t *line = in + (size_t)(y * sh / dh) * ss;

        for (x = 0; x < dw; x++) {
            memcpy(row + x * bpp, line + (x * sw / dw) * bpp, bpp);
        }
        if (dma_memory_write(&address_space_memory, dst + (uint32_t)y * ds,
                             row, (size_t)dw * bpp, MEMTXATTRS_UNSPECIFIED)) {
            return false;
        }
    }
    return true;
}

/*
 * xm_vgs.ko's VGS_DRV_SetReg_CurImg / _DestImg write the pictures into the
 * node: sizes as (w - 1) | (h - 1) << 16, Y and C addresses, strides Y |
 * C << 16 -- the layout read off dumped nodes, scaling VPSS channel 1
 * (1280x720) into the extended channels and the JPEG channels' pictures.
 * Crop, CSC and the filter coefficients are not applied: the picture is
 * scaled whole, nearest neighbour, which is all the snapshot and the
 * extended channels need.  Only semi-planar 4:2:0 is written.
 *
 * The scaling runs inside the START write, so a job may scale at most
 * *budget pixels; nodes past it complete unscaled (logged), and a guest
 * cannot hold the machine with a long chain of large pictures.  Returns
 * false when a picture cannot be read or written, which the node reports
 * as an error.
 */
static bool vgs_scale(HisiVgsState *s, const uint32_t *node,
                      uint64_t *budget)
{
    uint32_t sz = node[VGS_SRC_SIZE / 4], dz = node[VGS_DST_SIZE / 4];
    uint32_t sst = node[VGS_SRC_STRIDE / 4], dst = node[VGS_DST_STRIDE / 4];
    int sw = (sz & 0xffff) + 1, sh = (sz >> 16) + 1;
    int dw = (dz & 0xffff) + 1, dh = (dz >> 16) + 1;
    int sys = sst & 0xffff, scs = sst >> 16;
    int dys = dst & 0xffff, dcs = dst >> 16;

    if (!(node[VGS_SRC_CTRL / 4] & VGS_CTRL_YUV) ||
        !(node[VGS_DST_CTRL / 4] & VGS_CTRL_YUV) ||
        VGS_DST_FMT(node[VGS_DST_CTRL / 4])) {
        return true;
    }
    if (sw > VGS_MAX_DIM || sh > VGS_MAX_DIM || dw > VGS_MAX_DIM ||
        dh > VGS_MAX_DIM || sys < sw || scs < sw || dys < dw || dcs < dw ||
        sys > 2 * VGS_MAX_DIM || scs > 2 * VGS_MAX_DIM ||
        (sw | sh | dw | dh) & 1) {
        qemu_log_mask(LOG_GUEST_ERROR, "hisi-vgs: bad picture %dx%d/%d,%d "
                      "-> %dx%d/%d,%d\n", sw, sh, sys, scs, dw, dh, dys, dcs);
        return true;
    }
    if ((uint64_t)dw * dh > *budget) {
        qemu_log_mask(LOG_GUEST_ERROR, "hisi-vgs: job over %d pixels, "
                      "%dx%d left unscaled\n", VGS_JOB_PIXELS, dw, dh);
        return true;
    }
    *budget -= (uint64_t)dw * dh;
    if (!vgs_scale_plane(node[VGS_SRC_Y / 4], sw, sh, sys,
                         node[VGS_DST_Y / 4], dw, dh, dys, 1) ||
        !vgs_scale_plane(node[VGS_SRC_C / 4], sw / 2, sh / 2, scs,
                         node[VGS_DST_C / 4], dw / 2, dh / 2, dcs, 2)) {
        qemu_log_mask(LOG_GUEST_ERROR, "hisi-vgs: picture %08x -> %08x "
                      "not accessible\n", node[VGS_SRC_Y / 4],
                      node[VGS_DST_Y / 4]);
        return false;
    }
    if (s->trace) {
        fprintf(stderr, "hisi-vgs: scale %dx%d %08x -> %dx%d %08x\n",
                sw, sh, node[VGS_SRC_Y / 4], dw, dh, node[VGS_DST_Y / 4]);
    }
    return true;
}

/* fill a w x h picture with one colour: Y, then C pairs */
static void vgs_fill(uint32_t y, uint32_t c, int w, int h, int ys, int cs,
                     uint8_t ly, uint8_t cb, uint8_t cr)
{
    g_autofree uint8_t *row = g_malloc(w);
    int r, x;

    memset(row, ly, w);
    for (r = 0; r < h; r++) {
        dma_memory_write(&address_space_memory, y + (uint32_t)r * ys, row, w,
                         MEMTXATTRS_UNSPECIFIED);
    }
    for (x = 0; x + 1 < w; x += 2) {
        row[x] = cr;                /* V first: SP420 is NV21 */
        row[x + 1] = cb;
    }
    for (r = 0; r < h / 2; r++) {
        dma_memory_write(&address_space_memory, c + (uint32_t)r * cs, row,
                         w & ~1, MEMTXATTRS_UNSPECIFIED);
    }
}

/*
 * A Hi3536DV100 node: its input scaled into its output (or into the
 * letterbox there), nearest neighbour.  Returns false when a picture
 * cannot be read or written.
 */
static bool vgs_scale_dv(HisiVgsState *s, const uint32_t *node,
                         uint64_t *budget)
{
    uint32_t ctrl = node[DV_CTRL / 4], fmt = node[DV_FMT / 4];
    uint32_t sz = node[DV_SRC_SIZE / 4], dz = node[DV_DST_SIZE / 4];
    uint32_t sst = node[DV_SRC_STRIDE / 4], dst = node[DV_DST_STRIDE / 4];
    uint32_t sy = node[DV_SRC_Y / 4], sc = node[DV_SRC_C / 4];
    uint32_t dy = node[DV_DST_Y / 4], dc = node[DV_DST_C / 4];
    int sw = (sz & 0x1fff) + 1, sh = ((sz >> 16) & 0x1fff) + 1;
    int dw = (dz & 0x1fff) + 1, dh = ((dz >> 16) & 0x1fff) + 1;
    int sys = sst & 0xffff, scs = sst >> 16;
    int dys = dst & 0xffff, dcs = dst >> 16;
    int bx = 0, by = 0, bw = dw, bh = dh;

    if (!(ctrl & (1u << 3)) || (sy == dy && sc == dc)) {
        return true;                /* nothing written, or in place */
    }
    if ((fmt >> 12) & 0x1ff) {
        qemu_log_mask(LOG_UNIMP, "hisi-vgs: 4:2:2 (format %08x) not "
                      "modelled\n", fmt);
        return true;
    }
    if (node[DV_SRC_FMT / 4] & 0x41) {
        qemu_log_mask(LOG_UNIMP, "hisi-vgs: tiled or compressed input "
                      "(%08x) not modelled\n", node[DV_SRC_FMT / 4]);
        return true;
    }
    if (ctrl & (1u << 16)) {
        uint32_t xy = node[DV_BOX_XY / 4], bz = node[DV_BOX_SIZE / 4];
        uint32_t rgb = node[DV_BOX_COLOUR / 4];
        int r = (rgb >> 16) & 0xff, g = (rgb >> 8) & 0xff, b = rgb & 0xff;

        bx = (xy & 0x1fff) & ~1;
        by = ((xy >> 16) & 0x1fff) & ~1;
        bw = ((bz & 0x1fff) + 1) & ~1;
        bh = (((bz >> 16) & 0x1fff) + 1) & ~1;
        if (dw <= VGS_MAX_DIM && dh <= VGS_MAX_DIM && dys >= dw &&
            dcs >= dw && (bx || by || bw != dw || bh != dh)) {
            /* BT.601, limited range, as the rest of the pipeline */
            vgs_fill(dy, dc, dw, dh, dys, dcs,
                     (66 * r + 129 * g + 25 * b + 128) / 256 + 16,
                     (-38 * r - 74 * g + 112 * b + 128) / 256 + 128,
                     (112 * r - 94 * g - 18 * b + 128) / 256 + 128);
        }
        if (bx + bw > dw || by + bh > dh) {
            qemu_log_mask(LOG_GUEST_ERROR, "hisi-vgs: box %d,%d %dx%d "
                          "outside %dx%d\n", bx, by, bw, bh, dw, dh);
            return true;
        }
    }
    if (sw > VGS_MAX_DIM || sh > VGS_MAX_DIM || dw > VGS_MAX_DIM ||
        dh > VGS_MAX_DIM || sys < sw || scs < sw || dys < dw || dcs < dw ||
        sys > 2 * VGS_MAX_DIM || scs > 2 * VGS_MAX_DIM ||
        bw < 2 || bh < 2 || (sw | sh) & 1) {
        qemu_log_mask(LOG_GUEST_ERROR, "hisi-vgs: bad picture %dx%d/%d,%d "
                      "-> %dx%d/%d,%d\n", sw, sh, sys, scs, dw, dh, dys, dcs);
        return true;
    }
    if ((uint64_t)bw * bh > *budget) {
        qemu_log_mask(LOG_GUEST_ERROR, "hisi-vgs: job over %d pixels, "
                      "%dx%d left unscaled\n", VGS_JOB_PIXELS, bw, bh);
        return true;
    }
    *budget -= (uint64_t)bw * bh;
    if (!vgs_scale_plane(sy, sw, sh, sys, dy + by * dys + bx, bw, bh, dys,
                         1) ||
        !vgs_scale_plane(sc, sw / 2, sh / 2, scs,
                         dc + (by / 2) * dcs + bx, bw / 2, bh / 2, dcs, 2)) {
        qemu_log_mask(LOG_GUEST_ERROR, "hisi-vgs: picture %08x -> %08x "
                      "not accessible\n", sy, dy);
        return false;
    }
    if (s->trace) {
        fprintf(stderr, "hisi-vgs: scale %dx%d %08x -> %dx%d at %d,%d of "
                "%dx%d %08x\n", sw, sh, sy, bw, bh, bx, by, dw, dh, dy);
    }
    return true;
}

static void vgs_run_job(HisiVgsState *s)
{
    uint32_t node[VGS_NODE_SIZE / 4];
    uint32_t a = s->regs[vgs_off_next(s) / 4];
    uint32_t nsize = s->layout ? DV_NODE_SIZE : VGS_NODE_SIZE;
    uint32_t bits = 0;
    uint64_t budget = VGS_JOB_PIXELS;
    int k;

    for (k = 0; k < VGS_NODE_MAX && a; k++) {
        if (dma_memory_read(&address_space_memory, a, node, nsize,
                            MEMTXATTRS_UNSPECIFIED)) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "hisi-vgs: node %d at 0x%08x unreadable\n", k, a);
            break;
        }
        if (s->trace) {
            fprintf(stderr, "hisi-vgs: node %d at %08x id %u mask %03x "
                    "next %08x\n", k, a, node[vgs_off_id(s) / 4],
                    node[(s->layout ? DV_MASK : VGS_MASK) / 4] & 0x3ff,
                    node[vgs_off_next(s) / 4]);
        }
        vgs_dump_node(s, a, node);
        if (s->layout) {
            /* done (bit 0) raised for the chain; an unreadable picture a
             * bus error (bit 2) */
            bits |= DV_INT_DONE;
            if (!vgs_scale_dv(s, node, &budget)) {
                bits |= DV_INT_BUS_ERR;
            }
            s->done_id = node[DV_NODE_ID / 4];
            a = node[DV_NEXT / 4];
            continue;
        }
        /*
         * Bit 1 is "node done"; the node's mask (the driver writes 0x34a)
         * also enables the error interrupts (bits 3, 6, 8, 9).  mod_vgs.o
         * takes any bit as a completion, but xm_vgs.ko's
         * VGS_DRV_IsWrongInt accepts a status of exactly 0x2 and fails
         * the job (ProcErr, the clock turned off) on anything else, so
         * a node that finished cleanly raises bit 1 alone, and one whose
         * picture was not accessible an error bit with it.
         */
        bits |= VGS_INT_DONE;
        if (!vgs_scale(s, node, &budget)) {
            bits |= VGS_INT_BUS_ERR;
        }
        s->done_id = node[VGS_NODE_ID / 4];
        a = node[VGS_NEXT / 4];
    }
    if (!k) {
        return;
    }
    /*
     * A START while a job is still running queues behind it: both jobs
     * complete together when the first one's time is up, so neither
     * job's status bits are lost.
     */
    if (s->busy) {
        s->status |= bits;
        return;
    }
    s->status = bits;
    s->busy = true;
    timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + VGS_JOB_NS);
}

static void vgs_job_done(void *opaque)
{
    HisiVgsState *s = opaque;

    s->busy = false;
    s->regs[vgs_off_id(s) / 4] = s->done_id;
    s->regs[vgs_off_status(s) / 4] = s->status;
    qemu_set_irq(s->irq, 1);
}

static uint64_t hisi_vgs_read(void *opaque, hwaddr offset, unsigned size)
{
    HisiVgsState *s = HISI_VGS(opaque);
    uint32_t val = offset < VGS_REG_SIZE ? s->regs[offset / 4] : 0;

    if (s->trace) {
        fprintf(stderr, "hisi-vgs R %04x = %08x\n", (int)offset, val);
    }
    return val;
}

static void hisi_vgs_write(void *opaque, hwaddr offset, uint64_t val64,
                           unsigned size)
{
    HisiVgsState *s = HISI_VGS(opaque);
    uint32_t val = val64;

    if (offset >= VGS_REG_SIZE) {
        return;
    }
    if (s->trace) {
        fprintf(stderr, "hisi-vgs W %04x : %08x\n", (int)offset, val);
    }
    if (s->layout) {
        switch (offset) {
        case DV_START:
            if (val & 1) {
                vgs_run_job(s);
            }
            return;
        case DV_INT_CLR:
            s->regs[DV_INT_STATUS / 4] &= ~val;
            if (!s->regs[DV_INT_STATUS / 4]) {
                qemu_set_irq(s->irq, 0);
            }
            return;
        case DV_INT_STATUS:
        case DV_NODE_ID:
            return;                 /* the engine's */
        default:
            s->regs[offset / 4] = val;
            return;
        }
    }
    switch (offset) {
    case VGS_START:
        s->regs[offset / 4] = 0;    /* an action, not a bit that stays */
        if (val & 1) {
            vgs_run_job(s);
        }
        break;
    case VGS_INT_CLR:
        s->regs[VGS_INT_STATUS / 4] &= ~(val & 0x3ff);
        if (!s->regs[VGS_INT_STATUS / 4]) {
            qemu_set_irq(s->irq, 0);
        }
        break;
    case VGS_INT_STATUS:
        break;                      /* raised by the engine only */
    default:
        s->regs[offset / 4] = val;
        break;
    }
}

static const MemoryRegionOps hisi_vgs_ops = {
    .read = hisi_vgs_read,
    .write = hisi_vgs_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void hisi_vgs_reset(DeviceState *dev)
{
    HisiVgsState *s = HISI_VGS(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->status = 0;
    s->done_id = 0;
    s->busy = false;
    timer_del(s->timer);
    qemu_set_irq(s->irq, 0);
}

static void hisi_vgs_realize(DeviceState *dev, Error **errp)
{
    HisiVgsState *s = HISI_VGS(dev);

    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, vgs_job_done, s);
}

static void hisi_vgs_init(Object *obj)
{
    HisiVgsState *s = HISI_VGS(obj);

    memory_region_init_io(&s->iomem, obj, &hisi_vgs_ops, s, TYPE_HISI_VGS,
                          VGS_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static int hisi_vgs_post_load(void *opaque, int version_id)
{
    HisiVgsState *s = opaque;

    qemu_set_irq(s->irq, s->regs[vgs_off_status(s) / 4] != 0);
    return 0;
}

static const VMStateDescription vmstate_hisi_vgs = {
    .name = TYPE_HISI_VGS,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = hisi_vgs_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, HisiVgsState, VGS_REG_SIZE / 4),
        VMSTATE_UINT32(status, HisiVgsState),
        VMSTATE_UINT32(done_id, HisiVgsState),
        VMSTATE_BOOL(busy, HisiVgsState),
        VMSTATE_TIMER_PTR(timer, HisiVgsState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property hisi_vgs_properties[] = {
    DEFINE_PROP_STRING("dump-dir", HisiVgsState, dump_dir),
    DEFINE_PROP_BOOL("trace", HisiVgsState, trace, false),
    DEFINE_PROP_UINT32("layout", HisiVgsState, layout, 0),
};

static void hisi_vgs_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = hisi_vgs_realize;
    device_class_set_legacy_reset(dc, hisi_vgs_reset);
    dc->vmsd = &vmstate_hisi_vgs;
    device_class_set_props(dc, hisi_vgs_properties);
}

static const TypeInfo hisi_vgs_info = {
    .name = TYPE_HISI_VGS,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(HisiVgsState),
    .instance_init = hisi_vgs_init,
    .class_init = hisi_vgs_class_init,
};

static void hisi_vgs_register_types(void)
{
    type_register_static(&hisi_vgs_info);
}

type_init(hisi_vgs_register_types)
