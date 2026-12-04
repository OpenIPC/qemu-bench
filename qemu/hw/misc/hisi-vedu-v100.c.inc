/*
 * gen 1: the Hi3520 V100 VEDU (VEDU0 0x100e0000, VEDU1 0x100f0000; the
 * slave's VIC sources 20 / 21), as the SDVR611Z firmware's slave modules
 * drive it: hi3520_chnl.ko owns the block (VPU_*), hi3520_group.ko starts
 * a job per captured picture, hi3520_h264e.ko (H264E_DRV_*) programs the
 * streams.  Everything is MMIO, no register image:
 *
 *   0x000  status: [0] job done, [1] / [2] the main / minor stream failed
 *          (no room in its ring)
 *   0x004  interrupt enable (0x1f a job), 0x00c write 1 to clear
 *   0x010  job: [1] / [2] code the main / minor stream as H.264, [3] VPP
 *          outputs, [4] / [5] JPEG instead, [6] the source is one field
 *   0x01c  [0] START (last write of a job; reads 0)
 *   0x020  size in macroblocks: width - 1 [7:0], height - 1 [23:16]
 *   0x030 / 0x034  source luma / chroma (semi-planar 4:2:0, Cr first),
 *          0x050 strides: luma [15:3], chroma [31:19] (bytes)
 *   0x028 / 0x02c, 0x058  VPP copy of the source and its strides;
 *          0x128 / 0x12c, 0x158 the scaled copy (0x708 / 0x70c ratio
 *          codes: 1 full, 2 half, 3 quarter)
 * and per stream, the main at +0x000 and the minor (the source scaled by
 * the same ratios) at +0x100:
 *   0x014  [18] I slice, [20:19] nal_ref_idc, [21] deblocking control
 *          present, [23:22] disable_deblocking_filter_idc, [27:24] /
 *          [31:28] slice_alpha_c0 / beta offset_div2
 *   0x018  [7:0] the channel the packets carry
 *   0x060  stream ring base, 0x06c its size, 0x064 / 0x068 the addresses
 *          of its read / write offset cells
 *   0x080  [5:0] the picture's QP, [28:24] chroma_qp_index_offset
 *   0x0a0..0x0bc  the slice header the driver packed: part 1 (0x0a0, up
 *          to 128 bits: slice_type .. num_ref_idx_override), part 2
 *          (0x0b0, ref_pic_list_reordering), part 3 (0x0b8,
 *          dec_ref_pic_marking); 0x0c0 [1] IDR, [14:8] / [21:16] / [27:22]
 *          their lengths in bits - 1.  Bits run from bit 31 down in full
 *          words; a last partial word holds its n bits right-aligned.
 *   0x0e8 / 0x0ec  PTS
 *   0xad0 / 0xbd0  the main's / minor's stream bits, 0xad8 / 0xbd8 QP
 *          (read back for the rate control)
 * The ring and its packets are V4's (above): the driver writes SPS, PPS
 * and SEI packets at the write offset, the engine appends the picture as
 * one slice and moves the write offset past it.  The slice is the
 * driver's header completed as the hardware does (first_mb_in_slice
 * before part 1; part 2 for P slices, part 3 for reference pictures;
 * slice_qp_delta against pic_init_qp 26, which the driver's PPS has; the
 * deblocking fields) over CAVLC slice data from hantro-h264.c: Baseline
 * for frames, Main with field pictures (PAFF) for interlaced sources.
 *
 * Slice data: an I picture is I_16x16 DC macroblocks; a P picture
 * compares each macroblock with the stream's last reference picture's
 * source and codes it P_Skip where nothing changed, I_PCM where it did --
 * cheap enough for sixteen D1 and sixteen CIF streams of test cards, and
 * a decoder never refers to a picture the encoder did not keep.  The
 * driver moves a stream between the two engines from job to job, so that
 * source (per field parity) is kept per ring, shared by both.  A P field
 * compares with the last field of its own parity, or, the first time
 * after an IDR, the other one.  JPEG snapshots (same job, [4] / [5]) are
 * not coded: the job completes without them.
 */

#define V1_STATUS           0x000
#define V1_INTEN            0x004
#define V1_CLR              0x00c
#define V1_JOB              0x010
#define V1_START            0x01c
#define V1_SIZE             0x020
#define V1_VPP_Y            0x028
#define V1_VPP_C            0x02c
#define V1_SRC_Y            0x030
#define V1_SRC_C            0x034
#define V1_SRC_STRIDE       0x050
#define V1_VPP_STRIDE       0x058
#define V1_VPP2_Y           0x128
#define V1_VPP2_C           0x12c
#define V1_VPP2_STRIDE      0x158
#define V1_ZME_H            0x708
#define V1_ZME_V            0x70c
/* per stream, + 0x100 for the minor */
#define V1_SLICE            0x014
#define V1_CHN              0x018
#define V1_RING_BASE        0x060
#define V1_RING_RP          0x064
#define V1_RING_WP          0x068
#define V1_RING_SIZE        0x06c
#define V1_QP               0x080
#define V1_HDR1             0x0a0
#define V1_HDR2             0x0b0
#define V1_HDR3             0x0b8
#define V1_HDR_LEN          0x0c0
#define V1_PTS_LO           0x0e8
#define V1_PTS_HI           0x0ec
#define V1_BITS             0xad0
#define V1_AVG_QP           0xad8

#define V1_DONE             (1u << 0)
#define V1_ERR(k)           (1u << (1 + (k)))
#define V1_JOB_H264(k)      (1u << (1 + (k)))
#define V1_JOB_VPP          (1u << 3)
#define V1_JOB_JPEG(k)      (1u << (4 + (k)))
#define V1_JOB_FIELD        (1u << 6)

/* the registers of a job, as START left them: 0x000..0xfff */
#define V1_JOB_WORDS        IMG_WORDS

/*
 * How long a job takes: about 2 us a macroblock, the main stream's and
 * the minor's, a millisecond at least.  The scheduler records a job as
 * the engine's current one only after START, with interrupts on: a
 * completion before that finds no job, is not cleared, and its level
 * interrupt then holds the slave.  The hardware is never that fast.
 */
#define V1_NS_PER_MB        2000
#define V1_MIN_NS           (1 * SCALE_MS)

/* per stream, shared by both engines */
#define V1_MAX_STREAMS      64

typedef struct V1Stream {
    uint32_t ring;
    int mbw, mbh;
    uint8_t *ref_y[2], *ref_uv[2];  /* the last reference picture's source,
                                     * by field parity; frames use 0 */
    bool have_ref[2];
    uint32_t dumped;                /* dump-dir: ring offset written up to */
    bool dumping;
} V1Stream;

static V1Stream v1_streams[V1_MAX_STREAMS];
static unsigned v1_nstreams;

static V1Stream *v1_stream(uint32_t ring, int mbw, int mbh)
{
    V1Stream *st = NULL;

    for (unsigned i = 0; i < v1_nstreams; i++) {
        if (v1_streams[i].ring == ring) {
            st = &v1_streams[i];
            break;
        }
    }
    if (!st) {
        if (v1_nstreams == V1_MAX_STREAMS) {
            /* the oldest: a channel destroyed long ago */
            for (int p = 0; p < 2; p++) {
                g_free(v1_streams[0].ref_y[p]);
                g_free(v1_streams[0].ref_uv[p]);
            }
            memmove(&v1_streams[0], &v1_streams[1],
                    sizeof(v1_streams[0]) * --v1_nstreams);
        }
        st = &v1_streams[v1_nstreams++];
        memset(st, 0, sizeof(*st));
        st->ring = ring;
    }
    if (st->mbw != mbw || st->mbh != mbh) {
        for (int p = 0; p < 2; p++) {
            g_free(st->ref_y[p]);
            g_free(st->ref_uv[p]);
            st->ref_y[p] = g_malloc0(mbw * mbh * 256);
            st->ref_uv[p] = g_malloc0(mbw * mbh * 128);
            st->have_ref[p] = false;
        }
        st->mbw = mbw;
        st->mbh = mbh;
    }
    return st;
}

static void v1_update_irq(HisiVeduState *s)
{
    qemu_set_irq(s->vedu_irq,
                 (s->vedu_raw & s->vedu_regs[V1_INTEN / 4]) != 0);
}

/* a packed part of the driver's slice header (see above) */
static void v1_hdr_part(BitWriter *bw, const uint32_t *w, int nbits)
{
    int i;

    for (i = 0; i < nbits / 32; i++) {
        bw_bits(bw, w[i], 32);
    }
    if (nbits % 32) {
        bw_bits(bw, w[i] & ((1u << (nbits % 32)) - 1), nbits % 32);
    }
}

static inline int sext(uint32_t v, int bits)
{
    return (int32_t)(v << (32 - bits)) >> (32 - bits);
}

/* NV12 picture w x h (mbw * 16 stride) halved by fx, fy: box filter */
static void v1_scale(const uint8_t *y, const uint8_t *uv, int mbw, int mbh,
                     int fx, int fy, uint8_t *oy, uint8_t *ouv, int ombw,
                     int ombh)
{
    const int ps = mbw * 16, os = ombw * 16;

    for (int r = 0; r < ombh * 16; r++) {
        for (int x = 0; x < os; x++) {
            int sum = 0;

            for (int j = 0; j < fy; j++) {
                const uint8_t *p = y + (size_t)MIN(r * fy + j,
                                                   mbh * 16 - 1) * ps;

                for (int i = 0; i < fx; i++) {
                    sum += p[MIN(x * fx + i, ps - 1)];
                }
            }
            oy[(size_t)r * os + x] = sum / (fx * fy);
        }
    }
    for (int r = 0; r < ombh * 8; r++) {
        for (int x = 0; x < os / 2; x++) {
            for (int c = 0; c < 2; c++) {
                int sum = 0;

                for (int j = 0; j < fy; j++) {
                    const uint8_t *p = uv + (size_t)MIN(r * fy + j,
                                                        mbh * 8 - 1) * ps;

                    for (int i = 0; i < fx; i++) {
                        sum += p[MIN(x * fx + i, ps / 2 - 1) * 2 + c];
                    }
                }
                ouv[(size_t)r * os + x * 2 + c] = sum / (fx * fy);
            }
        }
    }
}

/* NV12 (stride mbw * 16) to the guest as NV21 at ya / ca */
static void v1_store_nv21(const uint8_t *y, const uint8_t *uv, int mbw,
                          int w, int h, uint32_t ya, uint32_t ca, int ys,
                          int cs)
{
    g_autofree uint8_t *line = g_malloc(w + 1);

    for (int r = 0; r < h; r++) {
        vedu_dma_write(ya + (uint64_t)r * ys, y + (size_t)r * mbw * 16, w);
    }
    for (int r = 0; r < h / 2; r++) {
        const uint8_t *p = uv + (size_t)r * mbw * 16;

        for (int x = 0; x + 1 < w; x += 2) {
            line[x] = p[x + 1];
            line[x + 1] = p[x];
        }
        vedu_dma_write(ca + (uint64_t)r * cs, line, w & ~1);
    }
}

/*
 * dump-dir: the stream as the guest reads it, DIR/vedu-chn<n>.h264: the
 * driver's packets (parameter sets, SEI) up to the engine's start, then
 * the picture.  The first time, from the oldest packet not yet released.
 */
static void v1_dump(HisiVeduState *s, V1Stream *st, uint32_t chn,
                    uint32_t base, uint32_t size, uint32_t rp, uint32_t wp,
                    const uint8_t *nal, size_t n)
{
    g_autofree char *path = g_strdup_printf("%s/vedu-chn%u.h264",
                                            s->dump_dir, chn);
    uint32_t off = st->dumping ? st->dumped : rp, walked = 0;
    FILE *f = fopen(path, "ab");

    if (!f) {
        qemu_log_mask(LOG_GUEST_ERROR, "hisi-vedu: cannot write %s\n", path);
        return;
    }
    while (off != wp && walked < size) {
        uint32_t hdr[2], len, pad;
        g_autofree uint8_t *p = NULL;

        ring_read(base, size, off, hdr, sizeof(hdr));
        len = le32_to_cpu(hdr[0]);
        pad = le32_to_cpu(hdr[1]);
        if (len < PKT_HDR || len % 64 || len > size || pad > len - PKT_HDR) {
            break;
        }
        p = g_malloc(len - PKT_HDR - pad);
        ring_read(base, size, off + PKT_HDR, p, len - PKT_HDR - pad);
        fwrite(p, 1, len - PKT_HDR - pad, f);
        off = (off + len) % size;
        walked += len;
    }
    fwrite(nal, 1, n, f);
    fclose(f);
    st->dumping = true;
}

/* one stream of the job; returns its error bit or 0 */
static uint32_t v1_encode_stream(HisiVeduState *s, const uint32_t *r, int k,
                                 int mbw, int mbh, const uint8_t *y,
                                 const uint8_t *uv)
{
    const uint32_t o = 0x100 * k;
    const uint32_t base = r[(V1_RING_BASE + o) / 4];
    const uint32_t size = r[(V1_RING_SIZE + o) / 4];
    const uint32_t rp_cell = r[(V1_RING_RP + o) / 4];
    const uint32_t wp_cell = r[(V1_RING_WP + o) / 4];
    const uint32_t slice = r[(V1_SLICE + o) / 4];
    const uint32_t lens = r[(V1_HDR_LEN + o) / 4];
    const bool intra = slice & (1u << 18), idr = lens & 2;
    const int nri = (slice >> 19) & 3;
    const int qp = r[(V1_QP + o) / 4] & 0x3f;
    const int cqp = sext(r[(V1_QP + o) / 4] >> 24, 5);
    const bool field = r[V1_JOB / 4] & V1_JOB_FIELD;
    const int parity = field ? (slice >> 17) & 1 : 0;
    const uint32_t pts_lo = r[(V1_PTS_LO + o) / 4] ? r[(V1_PTS_LO + o) / 4]
                                                   : r[V1_PTS_LO / 4];
    const uint32_t pts_hi = r[(V1_PTS_LO + o) / 4] ? r[(V1_PTS_HI + o) / 4]
                                                   : r[V1_PTS_HI / 4];
    const int ys = mbw * 16, plane = mbw * mbh * 256;
    uint32_t wp, rp, room, total, hdr[PKT_HDR / 4] = { 0 };
    g_autofree uint8_t *rbsp = NULL, *nal = NULL;
    g_autofree uint8_t *tmp_y = NULL, *tmp_uv = NULL;
    uint8_t *ry, *ruv;
    size_t cap, n;
    BitWriter bw;
    V1Stream *st;
    int ref = parity;

    if (!base || base & 0x3f || size < 4 * PKT_HDR || size > RING_MAX ||
        !wp_cell || !rp_cell) {
        qemu_log_mask(LOG_GUEST_ERROR, "hisi-vedu: stream %d of the job "
                      "has no ring (0x%x+0x%x)\n", k, base, size);
        return V1_ERR(k);
    }
    wp = vedu_ldl(wp_cell) % size;
    rp = vedu_ldl(rp_cell) % size;
    /* the free space as the driver counts it */
    room = rp > wp ? rp - wp : size - (wp - rp);
    room = room > 2 * PKT_HDR ? room - 2 * PKT_HDR : 0;
    cap = MIN((size_t)mbw * mbh * 400 + 4096, (size_t)room);
    if (cap < 1024) {
        return V1_ERR(k);
    }

    st = v1_stream(base, mbw, mbh);
    if (idr) {
        st->have_ref[0] = st->have_ref[1] = false;
    }
    if (!intra && !st->have_ref[parity] && field && st->have_ref[!parity]) {
        ref = !parity;                  /* the frame's other field */
    }
    if (!intra && !st->have_ref[ref]) {
        /* nothing kept to compare with: (nearly) every macroblock coded */
        memset(st->ref_y[ref], 0, plane);
        memset(st->ref_uv[ref], 0, plane / 2);
    }

    /* slice_header(): the hardware's parts around the driver's */
    rbsp = g_malloc0(cap);
    bw = (BitWriter){ rbsp, cap, 0 };
    bw_ue(&bw, 0);                              /* first_mb_in_slice */
    v1_hdr_part(&bw, &r[(V1_HDR1 + o) / 4], ((lens >> 8) & 0x7f) + 1);
    if (!intra) {
        v1_hdr_part(&bw, &r[(V1_HDR2 + o) / 4], ((lens >> 16) & 0x3f) + 1);
    }
    if (nri) {
        v1_hdr_part(&bw, &r[(V1_HDR3 + o) / 4], ((lens >> 22) & 0x3f) + 1);
    }
    bw_se(&bw, qp - 26);                        /* slice_qp_delta */
    if (slice & (1u << 21)) {
        int idc = (slice >> 22) & 3;

        bw_ue(&bw, idc);
        if (idc != 1) {
            bw_se(&bw, sext(slice >> 24, 4));
            bw_se(&bw, sext(slice >> 28, 4));
        }
    }

    /*
     * The source compared with: the stream's kept one, updated in place
     * when this picture is kept too, else a copy
     */
    if (nri && ref == parity) {
        ry = st->ref_y[parity];
        ruv = st->ref_uv[parity];
    } else if (nri) {
        ry = st->ref_y[parity];
        ruv = st->ref_uv[parity];
        memcpy(ry, st->ref_y[ref], plane);
        memcpy(ruv, st->ref_uv[ref], plane / 2);
    } else {
        ry = tmp_y = g_memdup2(st->ref_y[ref], plane);
        ruv = tmp_uv = g_memdup2(st->ref_uv[ref], plane / 2);
    }
    {
        /* the coders start mid-byte but do not keep the bits before */
        const uint8_t keep = 0xff00 >> (bw.bits % 8);
        const uint8_t hdr_bits = rbsp[bw.bits / 8] & keep;

        if (intra) {
            n = h264_slice_i16dc_cavlc(qp, cqp, mbw, mbh, y, ys, uv, ys,
                                       bw.bits % 8, rbsp + bw.bits / 8,
                                       cap - bw.bits / 8);
            memcpy(ry, y, plane);       /* what the next P compares with */
            memcpy(ruv, uv, plane / 2);
        } else {
            n = h264_slice_ppcm_cavlc(mbw, mbh, y, ys, uv, ys, ry, ruv,
                                      bw.bits % 8, rbsp + bw.bits / 8,
                                      cap - bw.bits / 8);
        }
        rbsp[bw.bits / 8] = hdr_bits | (rbsp[bw.bits / 8] & ~keep);
        n = (bw.bits / 8 * 8 + n + 7) / 8;
    }
    if (n > cap) {
        return V1_ERR(k);
    }
    if (nri) {
        st->have_ref[parity] = true;
    }

    nal = g_malloc(n * 3 / 2 + 16);
    n = nal_wrap(nri << 5 | (idr ? 5 : 1), rbsp, n, nal);
    total = PKT_HDR + ROUND_UP(n, 64);
    if (total > room) {
        return V1_ERR(k);
    }
    hdr[0] = cpu_to_le32(total);
    hdr[1] = cpu_to_le32(total - PKT_HDR - n);
    hdr[2] = cpu_to_le32((idr ? 5 : 1) |
                         (!field || parity ? 1u << 8 : 0) |  /* frame ends */
                         (field ? 1u << 16 : 0) |
                         1u << 24);                         /* picture ends */
    hdr[3] = cpu_to_le32(r[(V1_CHN + o) / 4] & 0xff);
    hdr[4] = cpu_to_le32(pts_lo);
    hdr[5] = cpu_to_le32(pts_hi);
    ring_write(base, size, wp, hdr, PKT_HDR);
    nal = g_realloc(nal, total - PKT_HDR);
    memset(nal + n, 0, total - PKT_HDR - n);
    ring_write(base, size, wp + PKT_HDR, nal, total - PKT_HDR);
    vedu_stl(wp_cell, (wp + total) % size);
    if (s->dump_dir) {
        v1_dump(s, st, r[(V1_CHN + o) / 4] & 0xff, base, size, rp, wp, nal,
                n);
        st->dumped = (wp + total) % size;
    }
    s->vedu_regs[(V1_BITS + o) / 4] = n * 8;
    s->vedu_regs[(V1_AVG_QP + o) / 4] = qp;
    return 0;
}

/* the job START began, a millisecond later: the raw status it ends with */
static uint32_t v1_vedu_job(HisiVeduState *s)
{
    const uint32_t *r = s->img;
    const uint32_t job = r[V1_JOB / 4];
    const uint32_t sz = r[V1_SIZE / 4];
    const int mbw = (sz & 0xff) + 1, mbh = ((sz >> 16) & 0xff) + 1;
    const int fx = 1 << (MAX(r[V1_ZME_H / 4] & 3, 1) - 1);
    const int fy = 1 << (MAX(r[V1_ZME_V / 4] & 3, 1) - 1);
    const int mbw2 = MAX(1, DIV_ROUND_UP(mbw * 16 / fx, 16));
    const int mbh2 = MAX(1, DIV_ROUND_UP(mbh * 16 / fy, 16));
    const uint32_t ss = r[V1_SRC_STRIDE / 4];
    g_autofree uint8_t *y = NULL, *uv = NULL, *y2 = NULL, *uv2 = NULL;
    uint32_t raw = V1_DONE;

    if (!r[V1_SRC_Y / 4] || !r[V1_SRC_C / 4] || !(ss & 0xfff8)) {
        return raw;                 /* motion detection and the like */
    }
    y = g_malloc(mbw * mbh * 256);
    uv = g_malloc(mbw * mbh * 128);
    vedu_load_nv12(r[V1_SRC_Y / 4], r[V1_SRC_C / 4], ss & 0xfff8,
                   (ss >> 16) & 0xfff8, mbw * 16, mbh * 16, true, mbw, mbh,
                   y, uv, false);
    if ((job & (V1_JOB_H264(1) | V1_JOB_VPP)) && (fx > 1 || fy > 1)) {
        y2 = g_malloc(mbw2 * mbh2 * 256);
        uv2 = g_malloc(mbw2 * mbh2 * 128);
        v1_scale(y, uv, mbw, mbh, fx, fy, y2, uv2, mbw2, mbh2);
    }
    if (job & V1_JOB_VPP) {
        uint32_t vs = r[V1_VPP_STRIDE / 4], vs2 = r[V1_VPP2_STRIDE / 4];

        if (r[V1_VPP_Y / 4] && (vs & 0xfff8)) {
            v1_store_nv21(y, uv, mbw, mbw * 16, mbh * 16, r[V1_VPP_Y / 4],
                          r[V1_VPP_C / 4], vs & 0xfff8, (vs >> 16) & 0xfff8);
        }
        if (r[V1_VPP2_Y / 4] && (vs2 & 0xfff8)) {
            v1_store_nv21(y2 ? y2 : y, y2 ? uv2 : uv, y2 ? mbw2 : mbw,
                          (y2 ? mbw2 : mbw) * 16, (y2 ? mbh2 : mbh) * 16,
                          r[V1_VPP2_Y / 4], r[V1_VPP2_C / 4], vs2 & 0xfff8,
                          (vs2 >> 16) & 0xfff8);
        }
    }
    if (job & V1_JOB_H264(0)) {
        raw |= v1_encode_stream(s, r, 0, mbw, mbh, y, uv);
    }
    if (job & V1_JOB_H264(1)) {
        raw |= y2 ? v1_encode_stream(s, r, 1, mbw2, mbh2, y2, uv2)
                  : v1_encode_stream(s, r, 1, mbw, mbh, y, uv);
    }
    if (job & (V1_JOB_JPEG(0) | V1_JOB_JPEG(1))) {
        qemu_log_mask(LOG_UNIMP, "hisi-vedu: Hi3520 V100 JPEG snapshot "
                      "not coded\n");
    }
    return raw;
}

static uint32_t v1_vedu_read(HisiVeduState *s, hwaddr offset)
{
    if (offset == V1_STATUS) {
        return s->vedu_raw;
    }
    return s->vedu_regs[offset / 4];
}

static void v1_vedu_write(HisiVeduState *s, hwaddr offset, uint32_t val)
{
    switch (offset) {
    case V1_STATUS:
        return;
    case V1_CLR:
        s->vedu_raw &= ~val;
        v1_update_irq(s);
        return;
    case V1_INTEN:
        s->vedu_regs[offset / 4] = val;
        v1_update_irq(s);
        return;
    case V1_START:
        s->vedu_regs[offset / 4] = val & ~1u;
        if (val & 1) {
            uint32_t sz = s->vedu_regs[V1_SIZE / 4];
            int64_t mbs = ((sz & 0xff) + 1) * (((sz >> 16) & 0xff) + 1);

            if (s->vedu_regs[V1_JOB / 4] & V1_JOB_H264(1)) {
                mbs += mbs / 4;
            }
            memcpy(s->img, s->vedu_regs, sizeof(s->img));
            timer_mod(s->vedu_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      MAX(V1_MIN_NS, mbs * V1_NS_PER_MB));
        }
        return;
    }
    s->vedu_regs[offset / 4] = val;
}
