/*
 * Novatek NA51103 (NT98331) VCAP316 video capture ("nvt,vcap316",
 * 0x2_F0700000 / 0xF0700000 in AArch32, SPI 4), as the vendor's
 * vcap316_common.ko and OpenIPC's open_vcap316 drive it: the register file,
 * the sync-timer tick that is its interrupt, the timestamp timer, and the
 * link-list (LLI) engine that captures a frame per path.  There is no
 * video input: each captured frame is a test pattern.
 *
 *   0x00000 + ch*0x240  per-channel registers (16 channels, 4 paths each):
 *            +0x000 SUBCH halfword a path (bit 1 run, 11 YUV420, 12 no DMA)
 *            +0x018 DMA_W halfword a path (line width in pixels)
 *            +0x190 TC_X / TC_Y a path (x/y start [11:0], end [27:16])
 *            +0x1B0 DMA_ADDR0, ADDR1, SKIP (bytes after a line), UVOFS
 *            +0x230 LL_CUR / +0x238 LL_NEXT halfword a path (slot*8)
 *   0x06000  VI ports (VI_CH_CFG bit 4 progressive, VI_CH_SIZE w/h)
 *   0x06400  GCTRL0: bit 3 holds the timers
 *   0x06404  GCTRL1: bit 24 capture enable, 28 single fire (reads 0),
 *            bits 8..10 DMA stop requests (answered in 0x6618 bits 2/10/18)
 *   0x06408  channel enable, a bit a channel
 *   0x06410  path stop, 4 bits a channel (cancels the frame in flight)
 *   0x06458  timestamp divider: 0x6704 counts at 12 MHz / (n + 1)
 *   0x0645C  timestamp preset
 *   0x06468  sync divider: a tick (0x664C bit 16) every (n + 1) / 12 MHz
 *   0x06500  status masks, 1 = masked; SPI 4 = any flag & ~mask
 *   0x06600  status flags, write 1 to clear (0x6600..0x667C, 0x6718);
 *            0x663C bit ch: a frame of channel ch ended
 *   0x10000  LLI SRAM: 0xE00 slots {DATA, CTRL}; CTRL [31:29] opcode
 *            (0 NULL, 1 STATUS0, 2 UPDATE, 3 STATUS1, 4 NEXT_LLI,
 *            5 NEXT_CMD), [28:24] channel, [23:20] byte enables or
 *            [23:22] path, [19:0] register offset or [16:0] target
 *
 * Frames: every 1/fps s, for each enabled channel and each path, the frame
 * that was loaded at the previous one completes -- its pattern is written
 * to the DMA addresses, its STATUS0 / STATUS1 slots are overwritten (ready,
 * frame counter, measured size; the timestamp; the channel and path) and
 * 0x663C bit ch is set -- and the next one loads: the commands run from
 * LL_NEXT (LL_CUR set to it) up to a NEXT_LLI, which becomes LL_NEXT, or a
 * NULL, which parks the path (its masked write of 0 to the SUBCH halfword
 * stops it).  The pattern of channel ch, path p, frame n is YUV422 UYVY
 * (or YUV420 semi-planar, Y then CbCr; interlaced, each field's Y and
 * CbCr from ADDR0 / ADDR1) with Y = (x + y) & 0xFF,
 * Cb = 0x40 + ch * 8 + p * 2 and Cr = n & 0xFF.
 *
 * Border extension (SUBCH bit 14): EXT_V (C+0x200 + p*8: [2:0] palette
 * colour, [23:16] top, [31:24] bottom lines a field) and EXT_H (+4: left,
 * right pixels) put the palette colour around the pattern; DMA_W is then
 * the whole width, the target crop the picture's lines.
 *
 * Motion detection, for a channel with 0x6438 bit ch set: its frames carry
 * a 32x32 square of inverted luma that moves 32 pixels right each frame
 * (x = 16 + (n % 8) * 32, y = 16), and each frame end writes the EVT map
 * (C+0x1F8: 64-byte rows, 2 bits a MB of the C+0x138 / C+0x13C region)
 * with 3 (learning and difference event) for every MB the square covers
 * now or covered in the previous frame, and 0 elsewhere; the GAU trailer
 * word (C+0x1F0 + MBs * 32) counts the MD frames; STATUS1 gets bits 13,
 * 16 and 21 (MD DMA done, MD done, MD ran) and 0x6630 / 0x6634 bit ch are
 * set.  A 0x643C bit restarts it (no previous frame).  With the property
 * tamper=on every MD frame also reports tamper: STATUS1 bit 18, 0x662C.
 *
 * NA51068 (NT98321/NT98323, "nvt,vcap316" at 0xF9D00000, SPI 5) has the
 * same block with another per-channel layout; the property na51068=on
 * selects it: channels 0x280 apart, 16 mask windows (0x28..0xA7) moving
 * every block from the source crop on up by 0x40 (TC C+0x1D0, DMA
 * C+0x1F0, MD region C+0x178, MD DMA C+0x230, EXT C+0x240), LL_CUR /
 * LL_NEXT at C+0x260 / C+0x268, a 0x18000 window and the LLI SRAM to its
 * end.  Offsets below and in the code are NA51103's; ch_off() maps them.
 *
 * Register behaviour: OpenIPC opennovatek drivers/na51103/docs/vcap316-hw.md
 * (NA51068: drivers/na51068/docs/vcap316-68.md).
 *
 * Video source (the "ahd" links ahd, ahd1 .. ahd3: xm-ahd receivers such as
 * nvp6158, chip 0 .. 3 of the board; the nt98331 and nt98321 / nt98323
 * machines set them).  VI v (channels 4v .. 4v + 3) takes the BT.656 pad
 * XCAP x its input mux selects; channel ch is then the camera that the
 * receiver port wired to XCAP x sends in time slot ch % 4, as the
 * receiver's driver programmed its port (nvp6158: bank 1 0xC0 + 2 * port;
 * tp2830: 0xF6 + port, 0x50 + port).
 * The pattern's Cb is 0x40 + (chip * 4 + camera) * 8 + p * 2.  A channel
 * whose slot carries no camera, or whose VI has no pad, captures black
 * (Y 0x10, Cb / Cr 0x80) -- the frames still complete, so the driver's job
 * flow runs.  Without a link every channel is its own camera.
 *
 *   - The wiring is the "xcap" property, a byte a pad (x * 8): chip << 4 |
 *     receiver port, 0xFF for a pad without one.  Default 0x03020100:
 *     chip 0's port n on XCAP n.  The machines set their boards'.
 *   - The input mux: NA51103 takes XCAP v for VI v (its 0x6208 words are
 *     not modelled).  NA51068 selects it in TOP (the "top-mux" address,
 *     TOP 0xC0, a nibble a VI: the kernel's pinmux_config_vcapint, which
 *     the driver sets from HOST_INIT's vi_src): 0 the VI's own XCAP v, 1
 *     XCAP 0 for VI 2 and XCAP 1 for VI 3; 2 .. 4 are the BT.1120 pairs,
 *     which no decoder here drives (black).  VCAP 0x6478 / 0x647C (clock
 *     delay, clock invert, port-1 clock / data source, data swap) are the
 *     VI's pad timing and lane order: stored, no effect on the picture.
 *     Without top-mux (and on NA51103) VI v reads XCAP v.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "hw/arm/xiongmai.h"

#define TYPE_NVT_VCAP316 "nvt-vcap316"
OBJECT_DECLARE_SIMPLE_TYPE(NvtVcap316State, NVT_VCAP316)

#define VCAP_SIZE           0x1A000
#define VCAP_REGS           0x17000     /* what the driver maps */
#define VCAP_REGS_68        0x18000     /* NA51068: the DT window */
#define VCAP_CHS            16
#define VCAP_PATHS          4
#define VCAP_AHDS           4       /* receivers, 4 channels each */
#define VCAP_XCAPS          4       /* BT.656 pads */
#define CH_STRIDE           0x240
#define CH_STRIDE_68        0x280
#define CH(ch, off)         ch_off(s, ch, off)

#define VI_CH_CFG(ch)       (0x6000 + ((ch) / 4) * 0x28 + 0x08 + ((ch) % 4) * 8)
#define VI_CH_SIZE(ch)      (VI_CH_CFG(ch) + 4)
#define GCTRL0              0x6400
#define GCTRL0_TIMER_HOLD   (1u << 3)
#define GCTRL1              0x6404
#define GCTRL1_DMA_STOP     (7u << 8)
#define GCTRL1_CAPTURE      (1u << 24)
#define GCTRL1_SINGLE_FIRE  (1u << 28)
#define CH_EN               0x6408
#define PATH_STOP0          0x6410
#define PATH_STOP1          0x6414
#define TS_DIV              0x6458
#define TS_PRESET           0x645C
#define SYNC_DIV            0x6468
#define MASK_BASE           0x6500
#define FLAG_BASE           0x6600
#define FLAG_END            0x667C
#define FLAG_DMA            0x6618
#define FLAG_DMA_STOPPED    0x00040404
#define FLAG_FRAME_END      0x663C
#define FLAG_SYNC           0x664C
#define FLAG_SYNC_TICK      (1u << 16)
#define FLAG_6718           0x6718
#define TS_NOW              0x6704
#define CH_2ND_EN           0x6734
#define HW_CAPABILITY       0x67DC
#define MD_EN               0x6438
#define MD_RESET            0x643C
#define FLAG_MD_TAMPER      0x662C
#define FLAG_MD_DONE        0x6630
#define FLAG_MD_DMA_DONE    0x6634
#define MD_SQ               32
#define LLI_BASE            0x10000

#define OP_NULL             0
#define OP_STATUS0          1
#define OP_UPDATE           2
#define OP_STATUS1          3
#define OP_NEXT_LLI         4
#define OP_NEXT_CMD         5

#define SUBCH_RUN           (1u << 1)
#define SUBCH_YUV420        (1u << 11)
#define SUBCH_NO_DMA        (1u << 12)
#define SUBCH_EXT           (1u << 14)

#define TCLK_HZ             12000000ULL
#define MAX_CMDS            1024        /* a list longer than this is a loop */

struct NvtVcap316State {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *tick;            /* the sync timer */
    QEMUTimer *frame;           /* frame boundaries */
    uint32_t fps;
    bool tamper;
    bool na51068;               /* NA51068's per-channel layout */
    uint32_t regs_size;         /* the window: registers, LLI SRAM to its end */
    Object *ahd[VCAP_AHDS];     /* the video sources (chip 0 .. 3), or NULL */
    uint32_t xcap;              /* XCAP x: chip << 4 | port (byte x), 0xFF */
    uint64_t top_mux;           /* NA51068: TOP's VI source word, 0 none */
    uint32_t md_prev[VCAP_CHS];     /* the square's previous frame + 1, 0 none */
    uint32_t regs[VCAP_SIZE / 4];
    uint32_t ts_base;           /* 0x6704 at ts_base_ns */
    int64_t ts_base_ns;
    uint32_t frame_cnt[VCAP_CHS];
    /* the frame each path has in flight, as loaded */
    uint32_t busy[VCAP_CHS * VCAP_PATHS];
    uint32_t s0[VCAP_CHS * VCAP_PATHS], s1[VCAP_CHS * VCAP_PATHS];
    uint32_t subch[VCAP_CHS * VCAP_PATHS];
    uint32_t addr0[VCAP_CHS * VCAP_PATHS], addr1[VCAP_CHS * VCAP_PATHS];
    uint32_t skip[VCAP_CHS * VCAP_PATHS], uvofs[VCAP_CHS * VCAP_PATHS];
    uint32_t width[VCAP_CHS * VCAP_PATHS], height[VCAP_CHS * VCAP_PATHS];
    uint32_t ext_l[VCAP_CHS * VCAP_PATHS], ext_r[VCAP_CHS * VCAP_PATHS];
    uint32_t ext_t[VCAP_CHS * VCAP_PATHS], ext_b[VCAP_CHS * VCAP_PATHS];
    uint32_t ext_c[VCAP_CHS * VCAP_PATHS];
};

/* a channel register, given by its NA51103 offset, in this chip's layout */
static hwaddr ch_off(NvtVcap316State *s, int ch, hwaddr off)
{
    if (!s->na51068) {
        return ch * CH_STRIDE + off;
    }
    if (off >= 0x230 && off < 0x240) {
        off += 0x30;            /* LL_CUR / LL_NEXT */
    } else if (off >= 0x68) {
        off += 0x40;            /* after the 8 more mask windows */
    }
    return ch * CH_STRIDE_68 + off;
}

static uint32_t *reg(NvtVcap316State *s, hwaddr off)
{
    return &s->regs[off / 4];
}

static uint32_t half(NvtVcap316State *s, hwaddr off)
{
    return (*reg(s, off & ~3) >> ((off & 2) * 8)) & 0xFFFF;
}

static void set_half(NvtVcap316State *s, hwaddr off, uint32_t v)
{
    uint32_t sh = (off & 2) * 8, *r = reg(s, off & ~3);

    *r = (*r & ~(0xFFFFu << sh)) | (v & 0xFFFF) << sh;
}

static uint32_t ts_now(NvtVcap316State *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t per_ns = (*reg(s, TS_DIV) + 1ULL) * NANOSECONDS_PER_SECOND / TCLK_HZ;

    if (*reg(s, GCTRL0) & GCTRL0_TIMER_HOLD || !per_ns) {
        return s->ts_base;
    }
    return s->ts_base + (now - s->ts_base_ns) / per_ns;
}

static void vcap_update_irq(NvtVcap316State *s)
{
    uint32_t pending = 0;
    hwaddr i;

    for (i = 0; i <= FLAG_END - FLAG_BASE; i += 4) {
        pending |= *reg(s, FLAG_BASE + i) & ~*reg(s, MASK_BASE + i);
    }
    qemu_set_irq(s->irq, pending != 0);
}

/* ---- the sync tick ---- */

static void vcap_tick_arm(NvtVcap316State *s)
{
    uint32_t div = *reg(s, SYNC_DIV);

    if (*reg(s, GCTRL0) & GCTRL0_TIMER_HOLD || !div) {
        timer_del(s->tick);
        return;
    }
    timer_mod(s->tick, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              (div + 1ULL) * NANOSECONDS_PER_SECOND / TCLK_HZ);
}

static void vcap_tick(void *opaque)
{
    NvtVcap316State *s = opaque;

    *reg(s, FLAG_SYNC) |= FLAG_SYNC_TICK;
    vcap_update_irq(s);
    vcap_tick_arm(s);
}

/* ---- the LLI engine ---- */

/* reg = (reg & ~M) | (data & M), M from the byte enables */
static void masked_write(NvtVcap316State *s, uint32_t off, uint32_t be,
                         uint32_t data)
{
    uint32_t m = 0;
    int i;

    off &= ~3;
    if (off >= s->regs_size) {
        qemu_log_mask(LOG_GUEST_ERROR, "nvt-vcap316: LLI write to 0x%x\n",
                      off);
        return;
    }
    for (i = 0; i < 4; i++) {
        if (be & (1u << i)) {
            m |= 0xFFu << (8 * i);
        }
    }
    *reg(s, off) = (*reg(s, off) & ~m) | (data & m);
}

static void put_line(hwaddr a, const uint8_t *buf, uint32_t n)
{
    dma_memory_write(&address_space_memory, a, buf, n,
                     MEMTXATTRS_UNSPECIFIED);
}

static bool md_on(NvtVcap316State *s, int ch)
{
    return *reg(s, MD_EN) & (1u << ch);
}

static uint32_t md_sq_x(uint32_t n)
{
    return 16 + (n % 8) * MD_SQ;
}

static bool in_sq(uint32_t n, uint32_t x, uint32_t y)
{
    return x >= md_sq_x(n) && x < md_sq_x(n) + MD_SQ && y >= 16 && y < 16 + MD_SQ;
}

/* does the MB at (x, y), s x s, meet the square of frame n */
static bool mb_sq(uint32_t n, uint32_t x, uint32_t y, uint32_t sz)
{
    return x < md_sq_x(n) + MD_SQ && x + sz > md_sq_x(n) && y < 16 + MD_SQ &&
           y + sz > 16;
}

/* the EVT map and the GAU trailer of a channel's MD frame */
static void vcap_md_frame(NvtVcap316State *s, int ch)
{
    uint32_t start = *reg(s, CH(ch, 0x138)), mb = *reg(s, CH(ch, 0x13C));
    uint32_t xs = start & 0xFFF, ys = (start >> 16) & 0xFFF, sz = mb & 0x3F;
    uint32_t xn = ((mb >> 16) & 0xFF) + 1, yn = ((mb >> 24) & 0xFF) + 1;
    uint32_t n = s->frame_cnt[ch], x, y, cnt;
    hwaddr evt = *reg(s, CH(ch, 0x1F8)) & ~0xF, gau = *reg(s, CH(ch, 0x1F0)) & ~0xF;
    bool prev;
    uint8_t row[64];

    if (*reg(s, MD_RESET) & (1u << ch)) {
        *reg(s, MD_RESET) &= ~(1u << ch);
        s->md_prev[ch] = 0;
    }
    prev = s->md_prev[ch] != 0;
    if (!sz || !evt) {
        return;
    }
    for (y = 0; y < yn; y++) {
        memset(row, 0, sizeof(row));
        for (x = 0; x < xn && x < 256; x++) {
            uint32_t px = xs + x * sz, py = ys + y * sz;

            if (mb_sq(n, px, py, sz) || (prev && mb_sq(s->md_prev[ch] - 1, px, py, sz))) {
                row[x / 4] |= 3 << ((x % 4) * 2);
            }
        }
        dma_memory_write(&address_space_memory, evt + y * 64, row, 64,
                         MEMTXATTRS_UNSPECIFIED);
    }
    if (gau) {
        cnt = cpu_to_le32(n);
        dma_memory_write(&address_space_memory, gau + xn * yn * 32, &cnt, 4,
                         MEMTXATTRS_UNSPECIFIED);
    }
    s->md_prev[ch] = n + 1;
    *reg(s, FLAG_MD_DONE) |= 1u << ch;
    *reg(s, FLAG_MD_DMA_DONE) |= 1u << ch;
    if (s->tamper) {
        *reg(s, FLAG_MD_TAMPER) |= 1u << ch;
    }
}

/* the test pattern of a completed frame */
/* one pixel of the extended picture: the border, or the pattern */
static void vcap_pixel(NvtVcap316State *s, int i, bool md, uint32_t n,
                       uint32_t x, uint32_t py, uint32_t pic_h, uint8_t *yv,
                       bool *border, bool novid)
{
    uint32_t px;

    *border = x < s->ext_l[i] || x >= s->width[i] - s->ext_r[i] ||
              py < s->ext_t[i] || py >= s->ext_t[i] + pic_h;
    if (*border) {
        *yv = *reg(s, 0x6300 + (s->ext_c[i] & 7) * 4);
        return;
    }
    if (novid) {
        *yv = 0x10;
        return;
    }
    px = x - s->ext_l[i];
    py -= s->ext_t[i];
    *yv = md && in_sq(n, px, py) ? 255 - (uint8_t)(px + py) : px + py;
}

/* the XCAP pad VI vi reads (see "Video source"), -1 none */
static int vcap_vi_pad(NvtVcap316State *s, int vi)
{
    uint32_t sel;

    if (!s->na51068 || !s->top_mux) {
        return vi;
    }
    sel = address_space_ldl_le(&address_space_memory, s->top_mux,
                               MEMTXATTRS_UNSPECIFIED, NULL) >> (vi * 4) & 0xF;
    if (sel == 0) {
        return vi;
    }
    if (sel == 1 && vi >= 2) {
        return vi - 2;          /* VI 2 from XCAP 0, VI 3 from XCAP 1 */
    }
    return -1;                  /* a BT.1120 pair, or reserved */
}

/*
 * The camera on channel ch (see "Video source"): chip * 4 + its camera,
 * -1 none.
 */
static int vcap_camera(NvtVcap316State *s, int ch)
{
    int pad, chip, cam;
    uint8_t w;
    Object *ahd;

    if (!s->ahd[0]) {
        return ch;
    }
    pad = vcap_vi_pad(s, ch / 4);
    if (pad < 0) {
        return -1;
    }
    w = s->xcap >> (pad * 8);
    chip = w >> 4;
    ahd = w == 0xFF || chip >= VCAP_AHDS ? NULL : s->ahd[chip];
    if (!ahd) {
        return -1;
    }
    cam = XM_AHD_GET_CLASS(ahd)->camera(ahd, w & 0xF, ch % 4);
    return cam < 0 ? -1 : chip * 4 + cam;
}

static void vcap_write_frame(NvtVcap316State *s, int ch, int p, int i)
{
    uint32_t w = s->width[i], h = s->height[i], skip = s->skip[i];
    bool prog = *reg(s, VI_CH_CFG(ch)) & (1u << 4);
    bool yuv420 = s->subch[i] & SUBCH_YUV420;
    int cam = vcap_camera(s, ch);
    bool novid = cam < 0;
    uint8_t cb = novid ? 0x80 : 0x40 + cam * 8 + p * 2;
    uint8_t cr = novid ? 0x80 : s->frame_cnt[ch];
    int fields = prog ? 1 : 2;
    bool md = md_on(s, ch), bd;
    uint32_t n = s->frame_cnt[ch], pal = *reg(s, 0x6300 + (s->ext_c[i] & 7) * 4);
    /* the picture's lines in the frame, the border's added per field */
    uint32_t pic_h = (h - s->ext_t[i] - s->ext_b[i]) * fields;
    uint32_t et = s->ext_t[i];
    g_autofree uint8_t *buf = NULL;
    uint32_t x, y, f, line;

    if (!w || !h || w > 8192 || h > 4096 || s->ext_l[i] + s->ext_r[i] >= w ||
        s->ext_t[i] + s->ext_b[i] >= h) {
        qemu_log_mask(LOG_GUEST_ERROR, "nvt-vcap316: ch%d p%d: %ux%u\n",
                      ch, p, w, h);
        return;
    }
    s->ext_t[i] = et * fields;      /* frame lines for vcap_pixel */
    /* an odd width: the last 4:2:2 pair is built whole, w * 2 bytes go out */
    buf = g_malloc((w + 1) * 2);
    for (f = 0; f < fields; f++) {
        hwaddr a = f ? s->addr1[i] : s->addr0[i];

        for (y = 0; y < h; y++) {
            uint32_t py = fields == 2 ? y * 2 + f : y;
            uint8_t y0, y1;

            if (yuv420) {
                for (x = 0; x < w; x++) {
                    vcap_pixel(s, i, md, n, x, py, pic_h, &buf[x], &bd, novid);
                }
                line = w;
            } else {
                for (x = 0; x < w; x += 2) {
                    vcap_pixel(s, i, md, n, x, py, pic_h, &y0, &bd, novid);
                    buf[x * 2] = bd ? pal >> 8 : cb;
                    buf[x * 2 + 2] = bd ? pal >> 16 : cr;
                    vcap_pixel(s, i, md, n, x + 1, py, pic_h, &y1, &bd, novid);
                    buf[x * 2 + 1] = y0;
                    buf[x * 2 + 3] = y1;
                }
                line = w * 2;
            }
            put_line(a, buf, line);
            a += line + skip;
        }
    }
    /* CbCr: a line for two of each field's, at its Y start + UVOFS */
    for (f = 0; yuv420 && f < fields; f++) {
        hwaddr a = (f ? s->addr1[i] : s->addr0[i]) + s->uvofs[i];

        for (y = 0; y < h / 2; y++) {
            /* the field's luma lines 2y and 2y+1, as frame lines */
            uint32_t py = fields == 2 ? y * 4 + f : y * 2;
            uint8_t yv;

            for (x = 0; x < w; x += 2) {
                vcap_pixel(s, i, md, n, x, py, pic_h, &yv, &bd, novid);
                buf[x] = bd ? pal >> 8 : cb;
                buf[x + 1] = bd ? pal >> 16 : cr;
            }
            put_line(a, buf, w);
            a += w + skip;
        }
    }
    s->ext_t[i] = et;
}

static void lli_slot_write(NvtVcap316State *s, uint32_t addr, uint32_t data,
                           uint32_t ctrl)
{
    if (addr >= LLI_BASE && addr + 8 <= s->regs_size) {
        *reg(s, addr) = data;
        *reg(s, addr + 4) = ctrl;
    }
}

static void vcap_complete(NvtVcap316State *s, int ch, int p)
{
    int i = ch * VCAP_PATHS + p;
    uint32_t size = *reg(s, VI_CH_SIZE(ch));
    bool prog = *reg(s, VI_CH_CFG(ch)) & (1u << 4);

    if ((s->subch[i] & SUBCH_RUN) && !(s->subch[i] & SUBCH_NO_DMA)) {
        vcap_write_frame(s, ch, p, i);
    }
    if (s->s0[i]) {
        lli_slot_write(s, s->s0[i],
                       1 | (prog ? 1u << 5 : 0) | (s->frame_cnt[ch] << 16),
                       OP_STATUS0 << 29 | ch << 24 | p << 22 | (size & 0x1FFF));
    }
    if (s->s1[i]) {
        lli_slot_write(s, s->s1[i], ts_now(s),
                       OP_STATUS1 << 29 | ch << 24 | p << 22 | 1u << 14 |
                       1u << 15 | ((size >> 16) & 0x1FFF) |
                       (md_on(s, ch) ? (1u << 13 | 1u << 16 | 1u << 21 |
                                        (s->tamper ? 1u << 18 : 0)) : 0));
    }
    *reg(s, FLAG_FRAME_END) |= 1u << ch;
}

/* run the path's list from LL_NEXT: the next frame, or park */
static void vcap_load(NvtVcap316State *s, int ch, int p)
{
    int i = ch * VCAP_PATHS + p, n;
    uint32_t start = half(s, CH(ch, 0x238 + p * 2)) & 0xFFF8;
    uint32_t addr = LLI_BASE + start, tc_x, tc_y;

    set_half(s, CH(ch, 0x230 + p * 2), start);
    s->busy[i] = 0;
    s->s0[i] = s->s1[i] = 0;
    for (n = 0; n < MAX_CMDS; n++) {
        uint32_t data, ctrl, op;

        if (addr < LLI_BASE || addr + 8 > s->regs_size) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "nvt-vcap316: ch%d p%d: LLI at 0x%x\n", ch, p, addr);
            return;
        }
        data = *reg(s, addr);
        ctrl = *reg(s, addr + 4);
        op = ctrl >> 29;
        switch (op) {
        case OP_NULL:
            /* parked: the masked write of 0 stops the path */
            masked_write(s, ctrl & 0xFFFFF, (ctrl >> 20) & 0xF, data);
            return;
        case OP_STATUS0:
            s->s0[i] = addr;
            break;
        case OP_STATUS1:
            s->s1[i] = addr;
            break;
        case OP_UPDATE:
            masked_write(s, ctrl & 0xFFFFF, (ctrl >> 20) & 0xF, data);
            break;
        case OP_NEXT_CMD:
            addr = ctrl & 0x1FFFF;
            continue;
        case OP_NEXT_LLI:
            set_half(s, CH(ch, 0x238 + p * 2), ctrl & 0xFFF8);
            s->subch[i] = half(s, CH(ch, p * 2));
            s->busy[i] = (s->subch[i] & SUBCH_RUN) != 0;
            s->addr0[i] = *reg(s, CH(ch, 0x1B0 + p * 0x10));
            s->addr1[i] = *reg(s, CH(ch, 0x1B4 + p * 0x10));
            s->skip[i] = *reg(s, CH(ch, 0x1B8 + p * 0x10));
            s->uvofs[i] = *reg(s, CH(ch, 0x1BC + p * 0x10));
            s->width[i] = half(s, CH(ch, 0x18 + p * 2));
            tc_x = *reg(s, CH(ch, 0x190 + p * 8));
            tc_y = *reg(s, CH(ch, 0x194 + p * 8));
            if (!s->width[i]) {
                s->width[i] = ((tc_x >> 16) & 0xFFF) - (tc_x & 0xFFF) + 1;
            }
            s->height[i] = ((tc_y >> 16) & 0xFFF) - (tc_y & 0xFFF) + 1;
            s->ext_l[i] = s->ext_r[i] = s->ext_t[i] = s->ext_b[i] = 0;
            s->ext_c[i] = 0;
            if (s->subch[i] & SUBCH_EXT) {
                uint32_t ev = *reg(s, CH(ch, 0x200 + p * 8));
                uint32_t eh = *reg(s, CH(ch, 0x204 + p * 8));

                s->ext_c[i] = ev & 7;
                s->ext_t[i] = (ev >> 16) & 0xFF;
                s->ext_b[i] = ev >> 24;
                s->ext_l[i] = eh & 0xFFFF;
                s->ext_r[i] = eh >> 16;
                s->height[i] += s->ext_t[i] + s->ext_b[i];
            }
            return;
        default:
            qemu_log_mask(LOG_GUEST_ERROR,
                          "nvt-vcap316: ch%d p%d: LLI opcode %u at 0x%x\n",
                          ch, p, op, addr);
            return;
        }
        addr += 8;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "nvt-vcap316: ch%d p%d: LLI loops\n",
                  ch, p);
}

static void vcap_frame_arm(NvtVcap316State *s)
{
    timer_mod(s->frame, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              NANOSECONDS_PER_SECOND / (s->fps ? s->fps : 25));
}

static void vcap_frame(void *opaque)
{
    NvtVcap316State *s = opaque;
    int ch, p;

    if (*reg(s, GCTRL1) & GCTRL1_CAPTURE) {
        for (ch = 0; ch < VCAP_CHS; ch++) {
            bool done = false;

            if (!(*reg(s, CH_EN) & (1u << ch))) {
                continue;
            }
            if (md_on(s, ch)) {
                vcap_md_frame(s, ch);
            }
            for (p = 0; p < VCAP_PATHS; p++) {
                if (s->busy[ch * VCAP_PATHS + p]) {
                    vcap_complete(s, ch, p);
                    done = true;
                }
                vcap_load(s, ch, p);
            }
            if (done || md_on(s, ch)) {
                s->frame_cnt[ch]++;
            }
        }
        vcap_update_irq(s);
    }
    vcap_frame_arm(s);
}

/* ---- registers ---- */

static uint64_t nvt_vcap316_read(void *opaque, hwaddr off, unsigned size)
{
    NvtVcap316State *s = opaque;
    uint32_t v;

    if (off >= s->regs_size) {
        return 0;
    }
    switch (off & ~3) {
    case GCTRL1:
        v = *reg(s, GCTRL1) & ~GCTRL1_SINGLE_FIRE;
        break;
    case TS_NOW:
        v = ts_now(s);
        break;
    case FLAG_SYNC:
        v = *reg(s, FLAG_SYNC) | 0xFF;      /* demux sync ready */
        break;
    case CH_2ND_EN:
        v = 0;
        break;
    case HW_CAPABILITY:
        /* 4 VIs, 8 (NA51068: 16) mask windows, 4 scalers */
        v = s->na51068 ? 0x00401044 : 0x00400844;
        break;
    default:
        v = *reg(s, off & ~3);
        break;
    }
    return extract32(v, (off & 3) * 8, size * 8);
}

static bool is_w1c(hwaddr off)
{
    return (off >= FLAG_BASE && off <= FLAG_END) || off == FLAG_6718;
}

static void nvt_vcap316_write(void *opaque, hwaddr off, uint64_t val,
                              unsigned size)
{
    NvtVcap316State *s = opaque;
    hwaddr w = off & ~3;
    uint32_t sh = (off & 3) * 8, m = size == 4 ? ~0u : ((1u << (size * 8)) - 1) << sh;
    uint32_t v = (uint32_t)val << sh, old, ts;
    int ch, p;

    if (off >= s->regs_size) {
        return;
    }
    /* the timestamp so far, by the hold and divider before this write */
    ts = ts_now(s);
    old = *reg(s, w);
    if (is_w1c(w)) {
        *reg(s, w) &= ~(v & m);
        vcap_update_irq(s);
        return;
    }
    *reg(s, w) = (old & ~m) | (v & m);
    switch (w) {
    case GCTRL0:
    case SYNC_DIV:
        if (w == GCTRL0 && ((old ^ *reg(s, w)) & GCTRL0_TIMER_HOLD)) {
            /* the timestamp timer stops and restarts with the hold */
            s->ts_base = ts;
            s->ts_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        }
        vcap_tick_arm(s);
        break;
    case GCTRL1:
        if (*reg(s, w) & GCTRL1_DMA_STOP) {
            *reg(s, FLAG_DMA) |= FLAG_DMA_STOPPED;
        }
        *reg(s, w) &= ~GCTRL1_SINGLE_FIRE;
        break;
    case TS_PRESET:
        s->ts_base = *reg(s, w);
        s->ts_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        break;
    case TS_DIV:
        s->ts_base = ts;
        s->ts_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        break;
    case PATH_STOP0:
    case PATH_STOP1:
        /* a stopped path drops the frame it has in flight */
        for (ch = (w - PATH_STOP0) * 2; ch < (w - PATH_STOP0) * 2 + 8; ch++) {
            for (p = 0; p < VCAP_PATHS; p++) {
                if (*reg(s, w) & (1u << ((ch % 8) * 4 + p))) {
                    s->busy[ch * VCAP_PATHS + p] = 0;
                }
            }
        }
        break;
    default:
        if (w >= MASK_BASE && w < FLAG_BASE) {
            vcap_update_irq(s);
        }
        break;
    }
}

static const MemoryRegionOps nvt_vcap316_ops = {
    .read = nvt_vcap316_read,
    .write = nvt_vcap316_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static void nvt_vcap316_reset(DeviceState *dev)
{
    NvtVcap316State *s = NVT_VCAP316(dev);

    timer_del(s->tick);
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->busy, 0, sizeof(s->busy));
    memset(s->frame_cnt, 0, sizeof(s->frame_cnt));
    memset(s->md_prev, 0, sizeof(s->md_prev));
    s->ts_base = 0;
    s->ts_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    qemu_irq_lower(s->irq);
    vcap_frame_arm(s);
}

static void nvt_vcap316_init(Object *obj)
{
    NvtVcap316State *s = NVT_VCAP316(obj);

    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    s->tick = timer_new_ns(QEMU_CLOCK_VIRTUAL, vcap_tick, s);
    s->frame = timer_new_ns(QEMU_CLOCK_VIRTUAL, vcap_frame, s);
}

static void nvt_vcap316_realize(DeviceState *dev, Error **errp)
{
    NvtVcap316State *s = NVT_VCAP316(dev);

    /* NA51103 decodes the 0x1A000 DT window and uses 0x17000 of it */
    s->regs_size = s->na51068 ? VCAP_REGS_68 : VCAP_REGS;
    memory_region_init_io(&s->iomem, OBJECT(dev), &nvt_vcap316_ops, s,
                          TYPE_NVT_VCAP316,
                          s->na51068 ? VCAP_REGS_68 : VCAP_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
}

static const Property nvt_vcap316_props[] = {
    DEFINE_PROP_UINT32("fps", NvtVcap316State, fps, 25),
    DEFINE_PROP_BOOL("tamper", NvtVcap316State, tamper, false),
    DEFINE_PROP_BOOL("na51068", NvtVcap316State, na51068, false),
    DEFINE_PROP_LINK("ahd", NvtVcap316State, ahd[0], TYPE_XM_AHD, Object *),
    DEFINE_PROP_LINK("ahd1", NvtVcap316State, ahd[1], TYPE_XM_AHD, Object *),
    DEFINE_PROP_LINK("ahd2", NvtVcap316State, ahd[2], TYPE_XM_AHD, Object *),
    DEFINE_PROP_LINK("ahd3", NvtVcap316State, ahd[3], TYPE_XM_AHD, Object *),
    DEFINE_PROP_UINT32("xcap", NvtVcap316State, xcap, 0x03020100),
    DEFINE_PROP_UINT64("top-mux", NvtVcap316State, top_mux, 0),
};

#define VCAP_PATH_ARRAY(f) \
    VMSTATE_UINT32_ARRAY(f, NvtVcap316State, VCAP_CHS * VCAP_PATHS)

static const VMStateDescription vmstate_nvt_vcap316 = {
    .name = TYPE_NVT_VCAP316,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NvtVcap316State, VCAP_SIZE / 4),
        VMSTATE_UINT32(ts_base, NvtVcap316State),
        VMSTATE_INT64(ts_base_ns, NvtVcap316State),
        VMSTATE_UINT32_ARRAY(frame_cnt, NvtVcap316State, VCAP_CHS),
        VMSTATE_UINT32_ARRAY(md_prev, NvtVcap316State, VCAP_CHS),
        VCAP_PATH_ARRAY(busy),
        VCAP_PATH_ARRAY(s0),
        VCAP_PATH_ARRAY(s1),
        VCAP_PATH_ARRAY(subch),
        VCAP_PATH_ARRAY(addr0),
        VCAP_PATH_ARRAY(addr1),
        VCAP_PATH_ARRAY(skip),
        VCAP_PATH_ARRAY(uvofs),
        VCAP_PATH_ARRAY(width),
        VCAP_PATH_ARRAY(height),
        VCAP_PATH_ARRAY(ext_l),
        VCAP_PATH_ARRAY(ext_r),
        VCAP_PATH_ARRAY(ext_t),
        VCAP_PATH_ARRAY(ext_b),
        VCAP_PATH_ARRAY(ext_c),
        VMSTATE_TIMER_PTR(tick, NvtVcap316State),
        VMSTATE_TIMER_PTR(frame, NvtVcap316State),
        VMSTATE_END_OF_LIST()
    }
};

static void nvt_vcap316_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, nvt_vcap316_reset);
    device_class_set_props(dc, nvt_vcap316_props);
    dc->realize = nvt_vcap316_realize;
    dc->vmsd = &vmstate_nvt_vcap316;
}

static const TypeInfo nvt_vcap316_info = {
    .name = TYPE_NVT_VCAP316,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NvtVcap316State),
    .instance_init = nvt_vcap316_init,
    .class_init = nvt_vcap316_class_init,
};

static void nvt_vcap316_register_types(void)
{
    type_register_static(&nvt_vcap316_info);
}

type_init(nvt_vcap316_register_types)
