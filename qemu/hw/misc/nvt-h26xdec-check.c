/*
 * Novatek NA51103 / NA51068 H.26x decoder: the register image of a job
 * checked against the access unit it decodes.
 *
 * The hardware parses slice headers and slice data itself; software gives
 * it the sequence / picture words, the picture order count, the reference
 * frames and lists and the scaling matrices it derives from the same
 * bitstream (open_h26xdec's docs/h26xdec.md and h26xdec-h265.md, which
 * describe the words as the vendor h26xdec.ko programs them).  This file
 * parses the access unit itself -- parameter sets, the first slice
 * header -- keeps each stream's decoded pictures (where they went, their
 * picture order count, their reference marking) and derives what those
 * words must hold:
 *
 *   H.264: 0x1004 picture size, 0x100C / 0x1010 / 0x1014 sequence and
 *   picture words, 0x101C / 0x1020 the top / bottom POC (8.2.1, types 0,
 *   1, 2), 0x1008's line offsets against the width, 0x1018's 224-byte
 *   scaling matrix (coded order) when the SPS or PPS carries one, the
 *   reference frame table (0x1024) and lists (0x1028: the list after
 *   initialisation 8.2.4.2 and modification 8.2.4.3, its first
 *   num_ref_idx_active entries, each entry's POC word (top POC in bits
 *   15:0, bottom POC in 31:16, as the vendor h26xdec.ko's
 *   H264DecModifyDPBFrmBuf packs them; the entry's first word, its frame
 *   number by the vendor's tables, is not looked at; the two words top,
 *   bottom that open_h26xdec writes before its fix pass too), Y, UV, co-located
 *   and long-term bit those of the picture the list names;
 *   the marking 8.2.5 with sliding window, MMCO and long-term frames),
 *   0x180C from the list block, the descriptor's length in 0x1030, and
 *   that the picture is not written over one of its references.
 *
 *   H.265: 0x004 .. 0x018, 0x088, 0x0FC, 0x0F4, the tile boundaries (low
 *   bits in both stages, bit 8 of the rows in both, bit 9 on NA51103),
 *   0x0D0 (slice address length, the slice's RPS sizes, long-term
 *   counts) and 0x0D4 (list entry length), BIN 0x08C the POC (8.3.1), the
 *   reference picture table 0x098 and lists 0x09C (RefPicListTemp0 / 1 of
 *   8.3.4 repeated over 16 slots, long-term and POC <= current flags;
 *   the RPS of 8.3.2 with inter-RPS prediction and long-term pictures),
 *   BIN 0x0C4's 1000-byte scaling table when scaling lists are on, and
 *   that the picture is not written over a reference.
 *
 * Words software cannot get wrong from the bitstream (buffers, SRAM
 * offsets, interrupt enables, the reduced copy) are not looked at.  A
 * stream is checked from its first IDR / IRAP on; a gap in frame_num
 * without gaps allowed, a field picture, or a reference that is not in
 * the decoded pictures stops the reference checks until the next IDR /
 * IRAP (the words are still checked).
 *
 * Streams: the open driver keeps its tables in one buffer for all its
 * channels, so a job is matched to a stream by its references -- the
 * stream that holds, as a reference, the buffer the list's first entry
 * points at -- and an IDR / IDR, BLA starts a stream of its own; a
 * picture without references continues the stream last checked.  A
 * buffer a picture is written to is no reference of any other stream
 * from then on.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "hw/misc/nvt-h26xdec-check.h"

#define CHK_CTXS        16
#define RBSP_MAX        4096            /* what a header needs */

#define R(off)          (regs[(off) / 4])

static void rd(uint32_t addr, void *buf, size_t n)
{
    address_space_read(&address_space_memory, addr, MEMTXATTRS_UNSPECIFIED,
                       buf, n);
}

/* ---- bits ---- */

typedef struct Bits {
    uint8_t buf[RBSP_MAX];
    size_t len, pos;                    /* bytes, bits read */
    bool err;
} Bits;

/* the RBSP of a NAL unit's payload (after its header) */
static void bits_init(Bits *b, const uint8_t *p, size_t n)
{
    size_t i, z = 0;

    b->len = b->pos = 0;
    b->err = false;
    for (i = 0; i < n && b->len < RBSP_MAX; i++) {
        if (z >= 2 && p[i] == 3) {
            z = 0;
            continue;
        }
        z = p[i] ? 0 : z + 1;
        b->buf[b->len++] = p[i];
    }
}

static uint32_t bu(Bits *b, int n)
{
    uint32_t v = 0;

    while (n-- > 0) {
        v <<= 1;
        if (b->pos >= b->len * 8) {
            b->err = true;
            continue;
        }
        v |= (b->buf[b->pos >> 3] >> (7 - (b->pos & 7))) & 1;
        b->pos++;
    }
    return v;
}

static uint32_t bue(Bits *b)
{
    int lz = 0;

    while (!bu(b, 1)) {
        if (b->err || ++lz > 31) {
            b->err = true;
            return 0;
        }
    }
    return lz ? (uint32_t)((1ULL << lz) - 1 + bu(b, lz)) : 0;
}

static int32_t bse(Bits *b)
{
    uint32_t k = bue(b);

    return k & 1 ? (int32_t)((k + 1) / 2) : -(int32_t)(k / 2);
}

static int ceil_log2(uint32_t v)
{
    int n = 0;

    while ((1ULL << n) < v) {
        n++;
    }
    return n;
}

/* the NAL unit at or after *pos: its header byte and length */
static bool next_nal(const uint8_t *au, size_t len, size_t *pos,
                     const uint8_t **nal, size_t *nlen)
{
    size_t i = *pos, s;

    for (; i + 3 <= len; i++) {
        if (!au[i] && !au[i + 1] && au[i + 2] == 1) {
            break;
        }
    }
    if (i + 3 >= len) {
        return false;
    }
    s = i + 3;
    for (i = s; i + 3 <= len; i++) {
        if (!au[i] && !au[i + 1] && au[i + 2] <= 1) {
            break;
        }
    }
    if (i + 3 > len) {
        i = len;
    }
    *nal = au + s;
    *nlen = i - s;
    *pos = i;
    return true;
}

/* ---- reporting ---- */

typedef struct Chk {
    uint32_t bad;                       /* first offset found wrong */
    const char *codec;
} Chk;

static void G_GNUC_PRINTF(3, 4) mismatch(Chk *k, uint32_t off,
                                         const char *fmt, ...)
{
    g_autofree char *msg = NULL;
    va_list ap;

    va_start(ap, fmt);
    msg = g_strdup_vprintf(fmt, ap);
    va_end(ap);
    qemu_log_mask(LOG_GUEST_ERROR, "nvt-h26xdec: %s image 0x%04x: %s\n",
                  k->codec, off, msg);
    if (!k->bad) {
        k->bad = off;
    }
}

static void expect(Chk *k, uint32_t off, const char *what, uint32_t have,
                   uint32_t want, uint32_t mask)
{
    if ((have ^ want) & mask) {
        mismatch(k, off, "%s: 0x%x, the bitstream gives 0x%x", what,
                 have & mask, want & mask);
    }
}

/* ======================= H.264 ======================= */

typedef struct H4Sps {
    uint8_t profile, chroma, poc_type, log2_mfn, log2_mpl;
    bool sep_colour, dpoaz, frame_mbs_only, mbaff, d8x8, gaps;
    uint32_t max_refs, w_mbs, h_maps;   /* minus 1 */
    int32_t off_nonref, off_t2b;
    uint32_t n_cycle;
    int32_t off_ref[256];
    bool sm;                            /* seq_scaling_matrix_present */
    uint8_t sl4[6][16], sl8[2][64];
} H4Sps;

typedef struct H4Pps {
    uint8_t sps_id;
    bool cabac, bfpo, wp, dfc, cip, rpc, t8x8, sm;
    uint8_t wbi;
    uint32_t groups, l0def, l1def;      /* minus 1 */
    int32_t qp, cqo, cqo2;
    uint8_t sl4[6][16], sl8[2][64];
} H4Pps;

#define H4_MMCO_MAX     66
#define H4_MOD_MAX      33

typedef struct H4Slice {
    uint8_t nal_type, ref_idc;
    uint32_t type, pps_id, frame_num, poc_lsb;
    bool field, bottom;
    int32_t dpoc_bottom, dpoc[2];
    uint32_t nref[2];
    uint32_t nmod[2];
    uint8_t mod_idc[2][H4_MOD_MAX];
    uint32_t mod_val[2][H4_MOD_MAX];
    bool lt_ref, adaptive;
    uint32_t nmmco;
    uint8_t mmco_op[H4_MMCO_MAX];
    uint32_t mmco_a[H4_MMCO_MAX], mmco_b[H4_MMCO_MAX];
} H4Slice;

typedef struct H4Pic {
    bool used, lt, nonexist;
    uint32_t frame_num, lt_idx;
    int32_t fnw;                        /* FrameNumWrap */
    int32_t top, bot;
    uint32_t y, uv, col;
} H4Pic;

#define H4_DPB          17

typedef struct H4State {
    H4Sps *sps[32];
    H4Pps *pps[256];
    bool sync;                          /* an IDR seen, refs known */
    H4Pic dpb[H4_DPB];
    int32_t max_ltfi;                   /* -1: no long-term frame index */
    int32_t prev_msb, prev_lsb;
    uint32_t prev_fno, prev_fn, prev_ref_fn;
    bool prev_mmco5;
} H4State;

/* Table 7-3 / 7-4, in zig-zag order as coded */
static const uint8_t h4_def4[2][16] = {
    { 6, 13, 13, 20, 20, 20, 28, 28, 28, 28, 32, 32, 32, 37, 37, 42 },
    { 10, 14, 14, 20, 20, 20, 24, 24, 24, 24, 27, 27, 27, 30, 30, 34 },
};
static const uint8_t h4_def8[2][64] = {
    { 6, 10, 10, 13, 11, 13, 16, 16, 16, 16, 18, 18, 18, 18, 18, 23,
      23, 23, 23, 23, 23, 25, 25, 25, 25, 25, 25, 25, 27, 27, 27, 27,
      27, 27, 27, 27, 29, 29, 29, 29, 29, 29, 29, 31, 31, 31, 31, 31,
      31, 33, 33, 33, 33, 33, 36, 36, 36, 36, 38, 38, 38, 40, 40, 42 },
    { 9, 13, 13, 15, 13, 15, 17, 17, 17, 17, 19, 19, 19, 19, 19, 21,
      21, 21, 21, 21, 21, 22, 22, 22, 22, 22, 22, 22, 24, 24, 24, 24,
      24, 24, 24, 24, 25, 25, 25, 25, 25, 25, 25, 27, 27, 27, 27, 27,
      27, 28, 28, 28, 28, 28, 30, 30, 30, 30, 32, 32, 32, 33, 33, 35 },
};

/* scaling_list(): true when useDefaultScalingMatrixFlag */
static bool h4_scaling_list(Bits *b, uint8_t *l, int n)
{
    int last = 8, next = 8, j;

    for (j = 0; j < n; j++) {
        if (next) {
            next = (last + bse(b) + 256) % 256;
            if (!j && !next) {
                return true;
            }
        }
        l[j] = next ? next : last;
        last = l[j];
    }
    return false;
}

/*
 * The lists of an SPS (fall-back rule A: fb NULL) or a PPS (rule B: the
 * SPS's); n lists coded, the first 8 kept (4:2:0)
 */
static void h4_matrix(Bits *b, int n, uint8_t sl4[6][16], uint8_t sl8[2][64],
                      uint8_t (*fb4)[16], uint8_t (*fb8)[64])
{
    uint8_t tmp[64];
    int i;

    for (i = 0; i < 12; i++) {
        bool present = i < n && bu(b, 1);

        if (i < 6) {
            if (present) {
                if (h4_scaling_list(b, sl4[i], 16)) {
                    memcpy(sl4[i], h4_def4[i >= 3], 16);
                }
            } else if (i == 0 || i == 3) {
                memcpy(sl4[i], fb4 ? fb4[i] : h4_def4[i == 3], 16);
            } else {
                memcpy(sl4[i], sl4[i - 1], 16);
            }
        } else if (i < 8) {
            if (present) {
                if (h4_scaling_list(b, sl8[i - 6], 64)) {
                    memcpy(sl8[i - 6], h4_def8[i == 7], 64);
                }
            } else {
                memcpy(sl8[i - 6], fb8 ? fb8[i - 6] : h4_def8[i == 7], 64);
            }
        } else if (present) {
            h4_scaling_list(b, tmp, 64);    /* 4:4:4's Cb / Cr 8x8 */
        }
    }
}

static void h4_parse_sps(H4State *st, const uint8_t *p, size_t n)
{
    g_autofree Bits *b = g_new(Bits, 1);
    H4Sps s = { 0 };
    uint32_t id, i;

    bits_init(b, p, n);
    s.profile = bu(b, 8);
    bu(b, 16);
    id = bue(b);
    s.chroma = 1;
    memset(s.sl4, 16, sizeof(s.sl4));
    memset(s.sl8, 16, sizeof(s.sl8));
    if (s.profile == 100 || s.profile == 110 || s.profile == 122 ||
        s.profile == 244 || s.profile == 44 || s.profile == 83 ||
        s.profile == 86 || s.profile == 118 || s.profile == 128 ||
        s.profile == 138 || s.profile == 139 || s.profile == 134 ||
        s.profile == 135) {
        s.chroma = bue(b);
        if (s.chroma == 3) {
            s.sep_colour = bu(b, 1);
        }
        bue(b);
        bue(b);
        bu(b, 1);
        s.sm = bu(b, 1);
        if (s.sm) {
            h4_matrix(b, s.chroma != 3 ? 8 : 12, s.sl4, s.sl8, NULL, NULL);
        }
    }
    s.log2_mfn = bue(b) + 4;
    s.poc_type = bue(b);
    if (s.poc_type == 0) {
        s.log2_mpl = bue(b) + 4;
    } else if (s.poc_type == 1) {
        s.dpoaz = bu(b, 1);
        s.off_nonref = bse(b);
        s.off_t2b = bse(b);
        s.n_cycle = bue(b);
        for (i = 0; i < s.n_cycle && i < 256; i++) {
            s.off_ref[i] = bse(b);
        }
    }
    s.max_refs = bue(b);
    s.gaps = bu(b, 1);
    s.w_mbs = bue(b);
    s.h_maps = bue(b);
    s.frame_mbs_only = bu(b, 1);
    if (!s.frame_mbs_only) {
        s.mbaff = bu(b, 1);
    }
    s.d8x8 = bu(b, 1);
    if (b->err || id >= 32 || s.log2_mfn > 16 || s.log2_mpl > 16 ||
        s.n_cycle > 255) {
        return;
    }
    if (!st->sps[id]) {
        st->sps[id] = g_new(H4Sps, 1);
    }
    *st->sps[id] = s;
}

static bool h4_more_rbsp(Bits *b)
{
    size_t last = b->len;
    int i;

    while (last && !b->buf[last - 1]) {
        last--;
    }
    if (!last) {
        return false;
    }
    for (i = 0; i < 8 && !(b->buf[last - 1] & (1 << i)); i++) {
    }
    return b->pos < (last - 1) * 8 + (7 - i);
}

static void h4_parse_pps(H4State *st, const uint8_t *p, size_t n)
{
    g_autofree Bits *b = g_new(Bits, 1);
    H4Pps q = { 0 };
    uint32_t id;
    H4Sps *s;

    bits_init(b, p, n);
    id = bue(b);
    q.sps_id = bue(b);
    if (id >= 256 || q.sps_id >= 32 || !st->sps[q.sps_id]) {
        return;
    }
    s = st->sps[q.sps_id];
    q.cabac = bu(b, 1);
    q.bfpo = bu(b, 1);
    q.groups = bue(b);
    if (q.groups) {
        return;                         /* FMO: not checked */
    }
    q.l0def = bue(b);
    q.l1def = bue(b);
    q.wp = bu(b, 1);
    q.wbi = bu(b, 2);
    q.qp = bse(b);
    bse(b);
    q.cqo = bse(b);
    q.dfc = bu(b, 1);
    q.cip = bu(b, 1);
    q.rpc = bu(b, 1);
    q.cqo2 = q.cqo;
    memcpy(q.sl4, s->sl4, sizeof(q.sl4));
    memcpy(q.sl8, s->sl8, sizeof(q.sl8));
    if (h4_more_rbsp(b)) {
        q.t8x8 = bu(b, 1);
        q.sm = bu(b, 1);
        if (q.sm) {
            h4_matrix(b, 6 + (s->chroma != 3 ? 2 : 6) * q.t8x8, q.sl4, q.sl8,
                      s->sm ? s->sl4 : NULL, s->sm ? s->sl8 : NULL);
        }
        q.cqo2 = bse(b);
    }
    if (b->err) {
        return;
    }
    if (!st->pps[id]) {
        st->pps[id] = g_new(H4Pps, 1);
    }
    *st->pps[id] = q;
}

static bool h4_parse_slice(H4State *st, const uint8_t *nal, size_t n,
                           H4Slice *sh)
{
    g_autofree Bits *b = g_new(Bits, 1);
    H4Sps *s;
    H4Pps *q;
    uint32_t t, x, i;

    memset(sh, 0, sizeof(*sh));
    sh->ref_idc = (nal[0] >> 5) & 3;
    sh->nal_type = nal[0] & 0x1F;
    bits_init(b, nal + 1, n - 1);
    bue(b);                             /* first_mb_in_slice */
    sh->type = bue(b) % 5;
    sh->pps_id = bue(b);
    if (sh->pps_id >= 256 || !(q = st->pps[sh->pps_id]) ||
        !(s = st->sps[q->sps_id])) {
        return false;
    }
    if (s->sep_colour) {
        bu(b, 2);
    }
    sh->frame_num = bu(b, s->log2_mfn);
    if (!s->frame_mbs_only) {
        sh->field = bu(b, 1);
        if (sh->field) {
            sh->bottom = bu(b, 1);
        }
    }
    if (sh->nal_type == 5) {
        bue(b);
    }
    if (s->poc_type == 0) {
        sh->poc_lsb = bu(b, s->log2_mpl);
        if (q->bfpo && !sh->field) {
            sh->dpoc_bottom = bse(b);
        }
    }
    if (s->poc_type == 1 && !s->dpoaz) {
        sh->dpoc[0] = bse(b);
        if (q->bfpo && !sh->field) {
            sh->dpoc[1] = bse(b);
        }
    }
    if (q->rpc) {
        bue(b);
    }
    t = sh->type;
    if (t == 1) {
        bu(b, 1);                       /* direct_spatial_mv_pred */
    }
    sh->nref[0] = q->l0def + 1;
    sh->nref[1] = q->l1def + 1;
    if (t == 0 || t == 1 || t == 3) {
        if (bu(b, 1)) {
            sh->nref[0] = bue(b) + 1;
            if (t == 1) {
                sh->nref[1] = bue(b) + 1;
            }
        }
    }
    if (t == 2 || t == 4) {
        sh->nref[0] = sh->nref[1] = 0;
    } else if (t != 1) {
        sh->nref[1] = 0;
    }
    if (sh->nref[0] > 32 || sh->nref[1] > 32) {
        return false;
    }
    for (x = 0; x < 2; x++) {
        if (!sh->nref[x] || !bu(b, 1)) {
            continue;
        }
        for (i = 0; i < H4_MOD_MAX; i++) {
            uint32_t idc = bue(b);

            if (idc == 3 || b->err) {
                break;
            }
            if (idc > 5) {
                return false;
            }
            sh->mod_idc[x][i] = idc;
            sh->mod_val[x][i] = bue(b);
        }
        sh->nmod[x] = i;
    }
    if ((q->wp && (t == 0 || t == 3)) || (q->wbi == 1 && t == 1)) {
        uint32_t ca = s->sep_colour ? 0 : s->chroma;

        bue(b);
        if (ca) {
            bue(b);
        }
        for (x = 0; x < 2; x++) {
            for (i = 0; i < sh->nref[x]; i++) {
                if (bu(b, 1)) {
                    bse(b);
                    bse(b);
                }
                if (ca && bu(b, 1)) {
                    bse(b);
                    bse(b);
                    bse(b);
                    bse(b);
                }
            }
        }
    }
    if (sh->ref_idc) {
        if (sh->nal_type == 5) {
            bu(b, 1);
            sh->lt_ref = bu(b, 1);
        } else if ((sh->adaptive = bu(b, 1))) {
            for (i = 0; i < H4_MMCO_MAX; i++) {
                uint32_t op = bue(b);

                if (!op || b->err) {
                    break;
                }
                if (op > 6) {
                    return false;
                }
                sh->mmco_op[i] = op;
                if (op == 1 || op == 3 || op == 2 || op == 4) {
                    sh->mmco_a[i] = bue(b);
                }
                if (op == 3 || op == 6) {
                    sh->mmco_b[i] = bue(b);
                }
            }
            sh->nmmco = i;
        }
    }
    return !b->err;
}

static void h4_poc(H4State *st, const H4Sps *s, const H4Slice *sh,
                   int32_t *top, int32_t *bot, int32_t *msb, uint32_t *fno)
{
    bool idr = sh->nal_type == 5;
    uint32_t mfn = 1u << s->log2_mfn;

    *msb = 0;
    *fno = 0;
    if (s->poc_type == 0) {
        int32_t max = 1 << s->log2_mpl, plsb = st->prev_lsb;
        int32_t pmsb = st->prev_msb, lsb = sh->poc_lsb;

        if (idr) {
            pmsb = plsb = 0;
        }
        if (lsb < plsb && plsb - lsb >= max / 2) {
            *msb = pmsb + max;
        } else if (lsb > plsb && lsb - plsb > max / 2) {
            *msb = pmsb - max;
        } else {
            *msb = pmsb;
        }
        *top = *msb + lsb;
        *bot = *top + sh->dpoc_bottom;
        return;
    }
    if (!idr) {
        uint32_t pfno = st->prev_mmco5 ? 0 : st->prev_fno;

        *fno = st->prev_fn > sh->frame_num ? pfno + mfn : pfno;
    }
    if (s->poc_type == 1) {
        int64_t abs = s->n_cycle ? *fno + sh->frame_num : 0, exp = 0;
        uint32_t i;

        if (!sh->ref_idc && abs > 0) {
            abs--;
        }
        if (abs > 0) {
            int64_t delta = 0, cyc = (abs - 1) / s->n_cycle;
            uint32_t in = (abs - 1) % s->n_cycle;

            for (i = 0; i < s->n_cycle; i++) {
                delta += s->off_ref[i];
            }
            exp = cyc * delta;
            for (i = 0; i <= in; i++) {
                exp += s->off_ref[i];
            }
        }
        if (!sh->ref_idc) {
            exp += s->off_nonref;
        }
        *top = exp + sh->dpoc[0];
        *bot = *top + s->off_t2b + sh->dpoc[1];
        return;
    }
    if (idr) {
        *top = *bot = 0;
    } else {
        *top = *bot = 2 * (int32_t)(*fno + sh->frame_num) -
                      (sh->ref_idc ? 0 : 1);
    }
}

static int h4_count(H4State *st, bool lt)
{
    int i, n = 0;

    for (i = 0; i < H4_DPB; i++) {
        n += st->dpb[i].used && st->dpb[i].lt == lt;
    }
    return n;
}

static void h4_sliding(H4State *st, const H4Sps *s)
{
    int i, min = -1;

    if (h4_count(st, false) + h4_count(st, true) < MAX(s->max_refs, 1)) {
        return;
    }
    for (i = 0; i < H4_DPB; i++) {
        if (st->dpb[i].used && !st->dpb[i].lt &&
            (min < 0 || st->dpb[i].fnw < st->dpb[min].fnw)) {
            min = i;
        }
    }
    if (min >= 0) {
        st->dpb[min].used = false;
    }
}

static H4Pic *h4_free_slot(H4State *st)
{
    int i;

    for (i = 0; i < H4_DPB; i++) {
        if (!st->dpb[i].used) {
            return &st->dpb[i];
        }
    }
    return NULL;
}

/* PicNum / FrameNumWrap of the short-term frames for frame_num cur */
static void h4_wrap(H4State *st, const H4Sps *s, uint32_t cur)
{
    int i;

    for (i = 0; i < H4_DPB; i++) {
        H4Pic *p = &st->dpb[i];

        if (p->used && !p->lt) {
            p->fnw = p->frame_num > cur ?
                (int32_t)p->frame_num - (1 << s->log2_mfn) : p->frame_num;
        }
    }
}

static H4Pic *h4_find_st(H4State *st, int32_t picnum)
{
    int i;

    for (i = 0; i < H4_DPB; i++) {
        if (st->dpb[i].used && !st->dpb[i].lt && st->dpb[i].fnw == picnum) {
            return &st->dpb[i];
        }
    }
    return NULL;
}

static H4Pic *h4_find_lt(H4State *st, uint32_t ltpn)
{
    int i;

    for (i = 0; i < H4_DPB; i++) {
        if (st->dpb[i].used && st->dpb[i].lt && st->dpb[i].lt_idx == ltpn) {
            return &st->dpb[i];
        }
    }
    return NULL;
}

static int h4_cmp_desc_pn(const void *a, const void *b)
{
    const H4Pic *x = *(H4Pic * const *)a, *y = *(H4Pic * const *)b;

    return x->fnw < y->fnw ? 1 : x->fnw > y->fnw ? -1 : 0;
}

static int h4_cmp_asc_lt(const void *a, const void *b)
{
    const H4Pic *x = *(H4Pic * const *)a, *y = *(H4Pic * const *)b;

    return x->lt_idx > y->lt_idx ? 1 : x->lt_idx < y->lt_idx ? -1 : 0;
}

static int32_t h4_pic_poc(const H4Pic *p)
{
    return MIN(p->top, p->bot);
}

static int h4_cmp_desc_poc(const void *a, const void *b)
{
    int32_t x = h4_pic_poc(*(H4Pic * const *)a);
    int32_t y = h4_pic_poc(*(H4Pic * const *)b);

    return x < y ? 1 : x > y ? -1 : 0;
}

static int h4_cmp_asc_poc(const void *a, const void *b)
{
    return -h4_cmp_desc_poc(a, b);
}

/* the initial lists (8.2.4.2.1, 8.2.4.2.3) of a frame; returns lengths */
static void h4_init_lists(H4State *st, const H4Slice *sh, int32_t poc,
                          H4Pic *l[2][H4_DPB + 1], int n[2])
{
    H4Pic *sts[H4_DPB], *lts[H4_DPB], *bef[H4_DPB], *aft[H4_DPB];
    int ns = 0, nl = 0, nb = 0, na = 0, i, x;

    for (i = 0; i < H4_DPB; i++) {
        H4Pic *p = &st->dpb[i];

        if (!p->used) {
            continue;
        }
        if (p->lt) {
            lts[nl++] = p;
        } else {
            sts[ns++] = p;
            if (h4_pic_poc(p) < poc) {
                bef[nb++] = p;
            } else {
                aft[na++] = p;
            }
        }
    }
    qsort(lts, nl, sizeof(lts[0]), h4_cmp_asc_lt);
    n[0] = n[1] = 0;
    if (sh->type != 1) {
        qsort(sts, ns, sizeof(sts[0]), h4_cmp_desc_pn);
        for (i = 0; i < ns; i++) {
            l[0][n[0]++] = sts[i];
        }
        for (i = 0; i < nl; i++) {
            l[0][n[0]++] = lts[i];
        }
        return;
    }
    qsort(bef, nb, sizeof(bef[0]), h4_cmp_desc_poc);
    qsort(aft, na, sizeof(aft[0]), h4_cmp_asc_poc);
    for (x = 0; x < 2; x++) {
        H4Pic **first = x ? aft : bef, **second = x ? bef : aft;
        int nf = x ? na : nb, ns2 = x ? nb : na;

        for (i = 0; i < nf; i++) {
            l[x][n[x]++] = first[i];
        }
        for (i = 0; i < ns2; i++) {
            l[x][n[x]++] = second[i];
        }
        for (i = 0; i < nl; i++) {
            l[x][n[x]++] = lts[i];
        }
    }
    if (n[1] > 1 && n[0] == n[1] && !memcmp(l[0], l[1], n[0] * sizeof(l[0][0]))) {
        H4Pic *t = l[1][0];

        l[1][0] = l[1][1];
        l[1][1] = t;
    }
}

/* 8.2.4.3: the modifications of list x, nact entries */
static bool h4_modify(H4State *st, const H4Sps *s, const H4Slice *sh, int x,
                      H4Pic **l, uint32_t nact)
{
    int32_t maxpn = 1 << s->log2_mfn, cur = sh->frame_num;
    int32_t pred = cur;
    uint32_t ref = 0, i, c, nidx;

    for (i = 0; i < sh->nmod[x]; i++) {
        uint32_t idc = sh->mod_idc[x][i];
        H4Pic *pic;

        if (ref >= nact) {
            return false;
        }
        if (idc < 2) {
            int32_t abs = sh->mod_val[x][i] + 1, nw, pn;

            if (idc == 0) {
                nw = pred - abs;
                if (nw < 0) {
                    nw += maxpn;
                }
            } else {
                nw = pred + abs;
                if (nw >= maxpn) {
                    nw -= maxpn;
                }
            }
            pred = nw;
            pn = nw > cur ? nw - maxpn : nw;
            pic = h4_find_st(st, pn);
            for (c = nact; c > ref; c--) {
                l[c] = l[c - 1];
            }
            l[ref++] = pic;
            for (c = nidx = ref; c <= nact; c++) {
                if (!l[c] || l[c]->lt || l[c]->fnw != pn) {
                    l[nidx++] = l[c];
                }
            }
        } else if (idc == 2) {
            uint32_t ltpn = sh->mod_val[x][i];

            pic = h4_find_lt(st, ltpn);
            for (c = nact; c > ref; c--) {
                l[c] = l[c - 1];
            }
            l[ref++] = pic;
            for (c = nidx = ref; c <= nact; c++) {
                if (!l[c] || !l[c]->lt || l[c]->lt_idx != ltpn) {
                    l[nidx++] = l[c];
                }
            }
        } else {
            return false;               /* MVC */
        }
        if (!pic) {
            return false;
        }
    }
    return true;
}

/* 8.2.5 for the frame just decoded */
static void h4_mark(H4State *st, const H4Sps *s, const H4Slice *sh,
                    const H4Pic *cur, bool *mmco5)
{
    bool cur_lt = false;
    uint32_t cur_lt_idx = 0, i;
    int k;
    H4Pic *slot;

    *mmco5 = false;
    if (!sh->ref_idc) {
        return;
    }
    if (sh->nal_type == 5) {
        for (k = 0; k < H4_DPB; k++) {
            st->dpb[k].used = false;
        }
        if (sh->lt_ref) {
            cur_lt = true;
            st->max_ltfi = 0;
        } else {
            st->max_ltfi = -1;
        }
    } else if (sh->adaptive) {
        for (i = 0; i < sh->nmmco; i++) {
            uint32_t a = sh->mmco_a[i], bb = sh->mmco_b[i];
            H4Pic *p;

            switch (sh->mmco_op[i]) {
            case 1:
                p = h4_find_st(st, (int32_t)sh->frame_num - (int32_t)(a + 1));
                if (p) {
                    p->used = false;
                }
                break;
            case 2:
                p = h4_find_lt(st, a);
                if (p) {
                    p->used = false;
                }
                break;
            case 3:
                p = h4_find_lt(st, bb);
                if (p) {
                    p->used = false;
                }
                p = h4_find_st(st, (int32_t)sh->frame_num - (int32_t)(a + 1));
                if (p) {
                    p->lt = true;
                    p->lt_idx = bb;
                }
                break;
            case 4:
                st->max_ltfi = (int32_t)a - 1;
                for (k = 0; k < H4_DPB; k++) {
                    if (st->dpb[k].used && st->dpb[k].lt &&
                        (int32_t)st->dpb[k].lt_idx > st->max_ltfi) {
                        st->dpb[k].used = false;
                    }
                }
                break;
            case 5:
                for (k = 0; k < H4_DPB; k++) {
                    st->dpb[k].used = false;
                }
                st->max_ltfi = -1;
                *mmco5 = true;
                break;
            case 6:
                p = h4_find_lt(st, bb);
                if (p) {
                    p->used = false;
                }
                cur_lt = true;
                cur_lt_idx = bb;
                break;
            }
        }
    } else {
        h4_sliding(st, s);
    }
    slot = h4_free_slot(st);
    if (!slot) {
        st->sync = false;
        return;
    }
    *slot = *cur;
    slot->used = true;
    slot->lt = cur_lt;
    slot->lt_idx = cur_lt_idx;
    slot->frame_num = *mmco5 ? 0 : sh->frame_num;
    if (*mmco5) {
        int32_t t = MIN(slot->top, slot->bot);

        slot->top -= t;
        slot->bot -= t;
    }
}

/* a buffer now holds another picture: no stream keeps it as a reference */
static void h4_drop_buffer(H4State *st, uint32_t y)
{
    int i;

    for (i = 0; i < H4_DPB; i++) {
        if (st->dpb[i].used && st->dpb[i].y == y) {
            st->dpb[i].used = false;
        }
    }
}

static bool h4_holds(H4State *st, uint32_t y)
{
    int i;

    for (i = 0; i < H4_DPB; i++) {
        if (st->dpb[i].used && !st->dpb[i].nonexist && st->dpb[i].y == y) {
            return true;
        }
    }
    return false;
}

static void h4_free_state(H4State *st)
{
    int i;

    for (i = 0; i < 32; i++) {
        g_free(st->sps[i]);
    }
    for (i = 0; i < 256; i++) {
        g_free(st->pps[i]);
    }
    g_free(st);
}

/* ======================= H.265 ======================= */

typedef struct H5Rps {
    uint8_t nneg, npos;
    int32_t d0[16], d1[16];
    bool u0[16], u1[16];
} H5Rps;

typedef struct H5Sps {
    uint8_t chroma, log2_mpl, log2_min_cb, log2_diff_cb, log2_min_tb;
    uint8_t log2_diff_tb, depth_inter, depth_intra;
    uint8_t pcm_bd_y, pcm_bd_c, log2_min_pcm, log2_diff_pcm;
    bool sep_colour, sl_enabled, sl_present, amp, sao, pcm, pcm_lf_off;
    bool lt_present, tmvp, sis;
    uint32_t w, h, nst, nlt;
    H5Rps rps[65];
    uint32_t lt_lsb[33];
    bool lt_used[33];
    uint8_t sl[4][6][64], dc[4][6];
} H5Sps;

typedef struct H5Pps {
    uint8_t sps_id, extra_bits, cu_qp_depth, log2_pml;
    bool dep_slices, out_flag, sdh, cabac_init, cip, tskip, cu_qp, sl_cqo;
    bool wp, wbp, tq_bypass, tiles, wpp, uniform, lf_tiles, lf_slices;
    bool dfc, dfo, dfd, sl_present, lists_mod, she;
    uint32_t l0def, l1def, ncols, nrows;    /* minus 1 */
    int32_t qp, cb, cr, beta, tc;
    uint32_t colw[20], rowh[22];
    uint8_t sl[4][6][64], dc[4][6];
} H5Pps;

typedef struct H5Slice {
    uint8_t nal_type, tid;
    uint32_t pps_id, type, poc_lsb;
    bool sps_rps;                       /* short_term_ref_pic_set_sps_flag */
    H5Rps rps;
    uint32_t ref_ndp;                   /* NumDeltaPocs[RefRpsIdx], inter */
    bool inter_rps;
    uint32_t nlt_sps, nlt;              /* nlt: sps + pics */
    uint32_t lt_lsb[32];
    bool lt_used[32], lt_msb_present[32];
    int32_t lt_msb_cycle[32];
} H5Slice;

typedef struct H5Pic {
    bool used, lt;
    int32_t poc;
    uint32_t y, uv, mv;
} H5Pic;

#define H5_DPB          17

typedef struct H5State {
    H5Sps *sps[16];
    H5Pps *pps[64];
    bool sync, first;
    H5Pic dpb[H5_DPB];
    int32_t prev_tid0_poc;
} H5State;

/* Table 7-6, sizeId 1..3, as coded (up-right diagonal) */
static const uint8_t h5_def_intra[64] = {
    16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 17, 16, 17, 16, 17, 18,
    17, 18, 18, 17, 18, 21, 19, 20, 21, 20, 19, 21, 24, 22, 22, 24,
    24, 22, 22, 24, 25, 25, 27, 30, 27, 25, 25, 29, 31, 35, 35, 31,
    29, 36, 41, 44, 41, 36, 47, 54, 54, 47, 65, 70, 65, 88, 88, 115,
};
static const uint8_t h5_def_inter[64] = {
    16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 17, 17, 17, 17, 17, 18,
    18, 18, 18, 18, 18, 20, 20, 20, 20, 20, 20, 20, 24, 24, 24, 24,
    24, 24, 24, 24, 25, 25, 25, 25, 25, 25, 25, 28, 28, 28, 28, 28,
    28, 33, 33, 33, 33, 33, 41, 41, 41, 41, 54, 54, 54, 71, 71, 91,
};

static void h5_default_lists(uint8_t sl[4][6][64], uint8_t dc[4][6])
{
    int s, m;

    for (s = 0; s < 4; s++) {
        for (m = 0; m < 6; m++) {
            if (!s) {
                memset(sl[s][m], 16, 64);
            } else {
                memcpy(sl[s][m], m < 3 ? h5_def_intra : h5_def_inter, 64);
            }
            dc[s][m] = 16;
        }
    }
}

static void h5_scaling_data(Bits *b, uint8_t sl[4][6][64], uint8_t dc[4][6])
{
    int s, m, i;

    for (s = 0; s < 4; s++) {
        int n = MIN(64, 1 << (4 + (s << 1)));

        for (m = 0; m < 6; m += s == 3 ? 3 : 1) {
            if (!bu(b, 1)) {
                uint32_t delta = bue(b);

                if (!delta) {
                    if (!s) {
                        memset(sl[s][m], 16, 64);
                    } else {
                        memcpy(sl[s][m], m < 3 ? h5_def_intra : h5_def_inter,
                               64);
                    }
                    dc[s][m] = 16;
                } else {
                    int r = m - (int)delta * (s == 3 ? 3 : 1);

                    if (r < 0) {
                        b->err = true;
                        return;
                    }
                    memcpy(sl[s][m], sl[s][r], 64);
                    dc[s][m] = dc[s][r];
                }
            } else {
                int next = 8;

                if (s > 1) {
                    next = bse(b) + 8;
                    dc[s][m] = next;
                }
                for (i = 0; i < n; i++) {
                    next = (next + bse(b) + 256) % 256;
                    sl[s][m][i] = next;
                }
                if (s <= 1) {
                    dc[s][m] = 16;
                }
            }
        }
    }
}

/* st_ref_pic_set(idx) of an SPS (rps[0..idx-1] known) or a slice */
static bool h5_st_rps(Bits *b, const H5Rps *rps, uint32_t idx, uint32_t nst,
                      H5Rps *out, bool *inter, uint32_t *ref_ndp)
{
    uint32_t i, j;

    memset(out, 0, sizeof(*out));
    *inter = idx && bu(b, 1);
    *ref_ndp = 0;
    if (*inter) {
        uint32_t di = idx == nst ? bue(b) : 0;
        int32_t ri = (int32_t)idx - (int32_t)(di + 1), drps;
        const H5Rps *r;
        bool used[33], use[33];
        uint32_t ndp, sign;

        if (ri < 0) {
            return false;
        }
        r = &rps[ri];
        sign = bu(b, 1);
        drps = (1 - 2 * (int32_t)sign) * (int32_t)(bue(b) + 1);
        ndp = r->nneg + r->npos;
        *ref_ndp = ndp;
        for (j = 0; j <= ndp; j++) {
            used[j] = bu(b, 1);
            use[j] = used[j] ? true : bu(b, 1);
        }
        i = 0;
        for (j = r->npos; j-- > 0;) {
            int32_t d = r->d1[j] + drps;

            if (d < 0 && use[r->nneg + j] && i < 16) {
                out->d0[i] = d;
                out->u0[i++] = used[r->nneg + j];
            }
        }
        if (drps < 0 && use[ndp] && i < 16) {
            out->d0[i] = drps;
            out->u0[i++] = used[ndp];
        }
        for (j = 0; j < r->nneg; j++) {
            int32_t d = r->d0[j] + drps;

            if (d < 0 && use[j] && i < 16) {
                out->d0[i] = d;
                out->u0[i++] = used[j];
            }
        }
        out->nneg = i;
        i = 0;
        for (j = r->nneg; j-- > 0;) {
            int32_t d = r->d0[j] + drps;

            if (d > 0 && use[j] && i < 16) {
                out->d1[i] = d;
                out->u1[i++] = used[j];
            }
        }
        if (drps > 0 && use[ndp] && i < 16) {
            out->d1[i] = drps;
            out->u1[i++] = used[ndp];
        }
        for (j = 0; j < r->npos; j++) {
            int32_t d = r->d1[j] + drps;

            if (d > 0 && use[r->nneg + j] && i < 16) {
                out->d1[i] = d;
                out->u1[i++] = used[r->nneg + j];
            }
        }
        out->npos = i;
    } else {
        uint32_t nn = bue(b), np = bue(b);
        int32_t poc = 0;

        if (nn > 16 || np > 16 || nn + np > 16) {
            return false;
        }
        out->nneg = nn;
        out->npos = np;
        for (i = 0; i < nn; i++) {
            poc -= (int32_t)bue(b) + 1;
            out->d0[i] = poc;
            out->u0[i] = bu(b, 1);
        }
        poc = 0;
        for (i = 0; i < np; i++) {
            poc += (int32_t)bue(b) + 1;
            out->d1[i] = poc;
            out->u1[i] = bu(b, 1);
        }
    }
    return !b->err;
}

static void h5_ptl(Bits *b, uint32_t maxsub)
{
    bool pp[8] = { 0 }, lp[8] = { 0 };
    uint32_t i;

    bu(b, 8);                           /* space, tier, profile_idc */
    bu(b, 32);
    bu(b, 4);
    bu(b, 32);                          /* the 43 + 1 reserved bits */
    bu(b, 12);
    bu(b, 8);                           /* general_level_idc */
    for (i = 0; i < maxsub; i++) {
        pp[i] = bu(b, 1);
        lp[i] = bu(b, 1);
    }
    if (maxsub) {
        for (i = maxsub; i < 8; i++) {
            bu(b, 2);
        }
    }
    for (i = 0; i < maxsub; i++) {
        if (pp[i]) {
            bu(b, 32);
            bu(b, 32);
            bu(b, 24);
        }
        if (lp[i]) {
            bu(b, 8);
        }
    }
}

static void h5_parse_sps(H5State *st, const uint8_t *p, size_t n)
{
    g_autofree Bits *b = g_new(Bits, 1);
    g_autofree H5Sps *s = g_new0(H5Sps, 1);
    uint32_t maxsub, id, i, ndp;
    bool inter;

    bits_init(b, p, n);
    bu(b, 4);
    maxsub = bu(b, 3);
    bu(b, 1);
    h5_ptl(b, maxsub);
    id = bue(b);
    s->chroma = bue(b);
    if (s->chroma == 3) {
        s->sep_colour = bu(b, 1);
    }
    s->w = bue(b);
    s->h = bue(b);
    if (bu(b, 1)) {
        bue(b);
        bue(b);
        bue(b);
        bue(b);
    }
    bue(b);
    bue(b);
    s->log2_mpl = bue(b) + 4;
    for (i = bu(b, 1) ? 0 : maxsub; i <= maxsub; i++) {
        bue(b);
        bue(b);
        bue(b);
    }
    s->log2_min_cb = bue(b);            /* minus 3 */
    s->log2_diff_cb = bue(b);
    s->log2_min_tb = bue(b);            /* minus 2 */
    s->log2_diff_tb = bue(b);
    s->depth_inter = bue(b);
    s->depth_intra = bue(b);
    s->sl_enabled = bu(b, 1);
    h5_default_lists(s->sl, s->dc);
    if (s->sl_enabled) {
        s->sl_present = bu(b, 1);
        if (s->sl_present) {
            h5_scaling_data(b, s->sl, s->dc);
        }
    }
    s->amp = bu(b, 1);
    s->sao = bu(b, 1);
    s->pcm = bu(b, 1);
    if (s->pcm) {
        s->pcm_bd_y = bu(b, 4);         /* minus 1 */
        s->pcm_bd_c = bu(b, 4);
        s->log2_min_pcm = bue(b);       /* minus 3 */
        s->log2_diff_pcm = bue(b);
        s->pcm_lf_off = bu(b, 1);
    }
    s->nst = bue(b);
    if (s->nst > 64) {
        return;
    }
    for (i = 0; i < s->nst; i++) {
        if (!h5_st_rps(b, s->rps, i, s->nst, &s->rps[i], &inter, &ndp)) {
            return;
        }
    }
    s->lt_present = bu(b, 1);
    if (s->lt_present) {
        s->nlt = bue(b);
        if (s->nlt > 32) {
            return;
        }
        for (i = 0; i < s->nlt; i++) {
            s->lt_lsb[i] = bu(b, s->log2_mpl);
            s->lt_used[i] = bu(b, 1);
        }
    }
    s->tmvp = bu(b, 1);
    s->sis = bu(b, 1);
    if (b->err || id >= 16 || s->log2_mpl > 16) {
        return;
    }
    if (!st->sps[id]) {
        st->sps[id] = g_new(H5Sps, 1);
    }
    *st->sps[id] = *s;
}

static void h5_parse_pps(H5State *st, const uint8_t *p, size_t n)
{
    g_autofree Bits *b = g_new(Bits, 1);
    g_autofree H5Pps *q = g_new0(H5Pps, 1);
    uint32_t id, i;
    H5Sps *s;

    bits_init(b, p, n);
    id = bue(b);
    q->sps_id = bue(b);
    if (id >= 64 || q->sps_id >= 16 || !(s = st->sps[q->sps_id])) {
        return;
    }
    q->dep_slices = bu(b, 1);
    q->out_flag = bu(b, 1);
    q->extra_bits = bu(b, 3);
    q->sdh = bu(b, 1);
    q->cabac_init = bu(b, 1);
    q->l0def = bue(b);
    q->l1def = bue(b);
    q->qp = bse(b);
    q->cip = bu(b, 1);
    q->tskip = bu(b, 1);
    q->cu_qp = bu(b, 1);
    if (q->cu_qp) {
        q->cu_qp_depth = bue(b);
    }
    q->cb = bse(b);
    q->cr = bse(b);
    q->sl_cqo = bu(b, 1);
    q->wp = bu(b, 1);
    q->wbp = bu(b, 1);
    q->tq_bypass = bu(b, 1);
    q->tiles = bu(b, 1);
    q->wpp = bu(b, 1);
    q->lf_tiles = true;
    if (q->tiles) {
        q->ncols = bue(b);
        q->nrows = bue(b);
        if (q->ncols >= 20 || q->nrows >= 22) {
            return;
        }
        q->uniform = bu(b, 1);
        if (!q->uniform) {
            for (i = 0; i < q->ncols; i++) {
                q->colw[i] = bue(b) + 1;
            }
            for (i = 0; i < q->nrows; i++) {
                q->rowh[i] = bue(b) + 1;
            }
        }
        q->lf_tiles = bu(b, 1);
    }
    q->lf_slices = bu(b, 1);
    q->dfc = bu(b, 1);
    if (q->dfc) {
        q->dfo = bu(b, 1);
        q->dfd = bu(b, 1);
        if (!q->dfd) {
            q->beta = bse(b);
            q->tc = bse(b);
        }
    }
    memcpy(q->sl, s->sl, sizeof(q->sl));
    memcpy(q->dc, s->dc, sizeof(q->dc));
    q->sl_present = bu(b, 1);
    if (q->sl_present) {
        h5_scaling_data(b, q->sl, q->dc);
    }
    q->lists_mod = bu(b, 1);
    q->log2_pml = bue(b);               /* minus 2 */
    q->she = bu(b, 1);
    if (b->err) {
        return;
    }
    if (!st->pps[id]) {
        st->pps[id] = g_new(H5Pps, 1);
    }
    *st->pps[id] = *q;
}

static bool h5_parse_slice(H5State *st, const uint8_t *nal, size_t n,
                           H5Slice *sh)
{
    g_autofree Bits *b = g_new(Bits, 1);
    H5Sps *s;
    H5Pps *q;
    uint32_t i;

    memset(sh, 0, sizeof(*sh));
    sh->nal_type = (nal[0] >> 1) & 0x3F;
    sh->tid = (nal[1] & 7) - 1;
    bits_init(b, nal + 2, n - 2);
    if (!bu(b, 1)) {
        return false;                   /* not the picture's first segment */
    }
    if (sh->nal_type >= 16 && sh->nal_type <= 23) {
        bu(b, 1);
    }
    sh->pps_id = bue(b);
    if (sh->pps_id >= 64 || !(q = st->pps[sh->pps_id]) ||
        !(s = st->sps[q->sps_id])) {
        return false;
    }
    bu(b, q->extra_bits);
    sh->type = bue(b);
    if (q->out_flag) {
        bu(b, 1);
    }
    if (s->sep_colour) {
        bu(b, 2);
    }
    if (sh->nal_type != 19 && sh->nal_type != 20) {
        sh->poc_lsb = bu(b, s->log2_mpl);
        sh->sps_rps = bu(b, 1);
        if (!sh->sps_rps) {
            if (!h5_st_rps(b, s->rps, s->nst, s->nst, &sh->rps,
                           &sh->inter_rps, &sh->ref_ndp)) {
                return false;
            }
        } else {
            uint32_t idx = s->nst > 1 ? bu(b, ceil_log2(s->nst)) : 0;

            if (idx >= s->nst) {
                return false;
            }
            sh->rps = s->rps[idx];
        }
        if (s->lt_present) {
            if (s->nlt) {
                sh->nlt_sps = bue(b);
            }
            sh->nlt = sh->nlt_sps + bue(b);
            if (sh->nlt > 32 || sh->nlt_sps > s->nlt) {
                return false;
            }
            for (i = 0; i < sh->nlt; i++) {
                if (i < sh->nlt_sps) {
                    uint32_t k = s->nlt > 1 ? bu(b, ceil_log2(s->nlt)) : 0;

                    if (k >= s->nlt) {
                        return false;
                    }
                    sh->lt_lsb[i] = s->lt_lsb[k];
                    sh->lt_used[i] = s->lt_used[k];
                } else {
                    sh->lt_lsb[i] = bu(b, s->log2_mpl);
                    sh->lt_used[i] = bu(b, 1);
                }
                sh->lt_msb_present[i] = bu(b, 1);
                if (sh->lt_msb_present[i]) {
                    sh->lt_msb_cycle[i] = bue(b);
                }
                if (i && i != sh->nlt_sps) {
                    sh->lt_msb_cycle[i] += sh->lt_msb_cycle[i - 1];
                }
            }
        }
    }
    return !b->err;
}

static void h5_free_state(H5State *st)
{
    int i;

    for (i = 0; i < 16; i++) {
        g_free(st->sps[i]);
    }
    for (i = 0; i < 64; i++) {
        g_free(st->pps[i]);
    }
    g_free(st);
}

static bool h5_holds(H5State *st, uint32_t y)
{
    int i;

    for (i = 0; i < H5_DPB; i++) {
        if (st->dpb[i].used && st->dpb[i].y == y) {
            return true;
        }
    }
    return false;
}

static void h5_drop_buffer(H5State *st, uint32_t y)
{
    int i;

    for (i = 0; i < H5_DPB; i++) {
        if (st->dpb[i].used && st->dpb[i].y == y) {
            st->dpb[i].used = false;
        }
    }
}

/* ======================= streams ======================= */

typedef struct ChkCtx {
    bool used, hevc;
    uint32_t lru;
    H4State *h4;
    H5State *h5;
} ChkCtx;

struct NvtDecCheck {
    ChkCtx ctx[CHK_CTXS];
    uint32_t tick;
};

static void ctx_clear(ChkCtx *x)
{
    if (x->h4) {
        h4_free_state(x->h4);
    }
    if (x->h5) {
        h5_free_state(x->h5);
    }
    memset(x, 0, sizeof(*x));
}

NvtDecCheck *nvt_dec_check_new(void)
{
    return g_new0(NvtDecCheck, 1);
}

void nvt_dec_check_reset(NvtDecCheck *c)
{
    int i;

    for (i = 0; i < CHK_CTXS; i++) {
        ctx_clear(&c->ctx[i]);
    }
}

void nvt_dec_check_free(NvtDecCheck *c)
{
    if (c) {
        nvt_dec_check_reset(c);
        g_free(c);
    }
}

static ChkCtx *ctx_new(NvtDecCheck *c, bool hevc)
{
    ChkCtx *x = NULL;
    int i;

    for (i = 0; i < CHK_CTXS; i++) {
        if (!x || !c->ctx[i].used ||
            (x->used && c->ctx[i].lru < x->lru)) {
            x = &c->ctx[i];
        }
    }
    ctx_clear(x);
    x->used = true;
    x->hevc = hevc;
    if (hevc) {
        x->h5 = g_new0(H5State, 1);
        x->h5->first = true;
    } else {
        x->h4 = g_new0(H4State, 1);
        x->h4->max_ltfi = -1;
    }
    return x;
}

/*
 * The stream of a job: the one holding a reference in buffer y (the
 * list's first entry), else the last one checked, else a new one; a new
 * one for an IDR (fresh).
 */
static ChkCtx *ctx_find(NvtDecCheck *c, bool hevc, bool fresh,
                        const uint32_t *ys, int nys)
{
    ChkCtx *mru = NULL;
    int i, k;

    if (!fresh) {
        for (i = 0; i < CHK_CTXS; i++) {
            ChkCtx *x = &c->ctx[i];

            if (!x->used || x->hevc != hevc) {
                continue;
            }
            for (k = 0; k < nys; k++) {
                if (ys[k] && (hevc ? h5_holds(x->h5, ys[k]) :
                              h4_holds(x->h4, ys[k]))) {
                    x->lru = ++c->tick;
                    return x;
                }
            }
            if (!mru || x->lru > mru->lru) {
                mru = x;
            }
        }
    }
    if (!mru) {
        mru = ctx_new(c, hevc);
    }
    mru->lru = ++c->tick;
    return mru;
}

static void drop_buffer(NvtDecCheck *c, ChkCtx *own, uint32_t y)
{
    int i;

    for (i = 0; i < CHK_CTXS; i++) {
        ChkCtx *x = &c->ctx[i];

        if (!x->used || x == own) {
            continue;
        }
        if (x->h4) {
            h4_drop_buffer(x->h4, y);
        }
        if (x->h5) {
            h5_drop_buffer(x->h5, y);
        }
    }
}

/* ======================= H.264 check ======================= */

#define H4_SIZE         0x1004
#define H4_LINE         0x1008
#define H4_SEQ          0x100C
#define H4_PIC1         0x1010
#define H4_PIC2         0x1014
#define H4_QMAT         0x1018
#define H4_TOP          0x101C
#define H4_BOT          0x1020
#define H4_RPIC         0x1024
#define H4_LIST         0x1028
#define H4_BSDMA        0x102C
#define H4_MAXLEN       0x1030
#define H4_Y            0x1040
#define H4_UV           0x1044
#define H4_COL          0x1048
#define H4_BINLIST      0x180C

static void h4_check_words(Chk *k, const uint32_t *regs, const H4Sps *s,
                           const H4Pps *q)
{
    uint32_t seq = (s->chroma & 3) | (s->poc_type & 3) << 2 |
                   ((s->log2_mfn - 4) & 0xF) << 4 |
                   (s->poc_type ? 0 : ((s->log2_mpl - 4) & 0xF) << 8) |
                   (uint32_t)(s->poc_type == 1 && s->dpoaz) << 12 |
                   (uint32_t)s->frame_mbs_only << 13 |
                   (uint32_t)s->mbaff << 14 | (uint32_t)s->d8x8 << 15;
    uint32_t seq_mask = 0xFFFF & ~(s->poc_type ? 0xF00u : 0) &
                        ~(s->poc_type != 1 ? 1u << 12 : 0);
    uint32_t pic1 = q->cabac | (uint32_t)q->wp << 1 |
                    (uint32_t)(q->wbi & 3) << 2 | (uint32_t)q->bfpo << 4 |
                    (uint32_t)q->dfc << 5 | (uint32_t)q->cip << 6 |
                    (uint32_t)q->rpc << 7 | (q->l0def & 0x1F) << 8 |
                    (q->l1def & 0x1F) << 13 | (uint32_t)q->t8x8 << 18;
    uint32_t pic2 = (uint8_t)q->qp | (uint32_t)(uint8_t)q->cqo << 8 |
                    (uint32_t)(uint8_t)q->cqo2 << 16;
    uint32_t w = (s->w_mbs + 1) * 16, line = R(H4_LINE);

    expect(k, H4_SIZE, "pic_width_in_mbs_minus1 [10:4]", R(H4_SIZE),
           s->w_mbs << 4, 0x7F0);
    expect(k, H4_SIZE, "pic_height_in_map_units_minus1 [26:20]",
           R(H4_SIZE), s->h_maps << 20, 0x7F00000);
    expect(k, H4_SEQ, "sequence word", R(H4_SEQ), seq, seq_mask);
    expect(k, H4_PIC1, "picture word I", R(H4_PIC1), pic1, 0x7FFFF);
    expect(k, H4_PIC2, "picture word II (qp, chroma qp offsets)",
           R(H4_PIC2), pic2, 0x00FF3F3F & ~0xC0u);
    if ((line & 0x1FFC) < w || ((line >> 16) & 0x1FFC) < w) {
        mismatch(k, H4_LINE, "line offsets %u / %u under the width %u",
                 line & 0x1FFC, (line >> 16) & 0x1FFC, w);
    }
    if (s->sm || q->sm) {
        uint8_t m[224], want[224];
        int i;

        for (i = 0; i < 6; i++) {
            memcpy(want + 16 * i, q->sl4[i], 16);
        }
        memcpy(want + 96, q->sl8[0], 64);
        memcpy(want + 160, q->sl8[1], 64);
        rd(R(H4_QMAT), m, sizeof(m));
        for (i = 0; i < 224; i++) {
            if (m[i] != want[i]) {
                mismatch(k, H4_QMAT, "scaling matrix byte %d (%s %d, "
                         "coefficient %d in coded order): %u, the "
                         "bitstream gives %u", i, i < 96 ? "4x4" : "8x8",
                         i < 96 ? i / 16 : (i - 96) / 64,
                         i < 96 ? i % 16 : (i - 96) % 64, m[i], want[i]);
                break;
            }
        }
    }
}

/*
 * A reference table entry's POCs: the vendor's word 1 (top POC in bits
 * 15:0, bottom in 31:16; word 0 its frame number), or the two words 0 / 1
 * that open_h26xdec up to its fix writes (top, bottom, 32 bits each).
 */
static bool h4_rpic_poc_ok(const uint32_t *t, const H4Pic *p)
{
    uint32_t w0 = le32_to_cpu(t[0]), w1 = le32_to_cpu(t[1]);

    return ((int16_t)w1 == (int16_t)p->top &&
            (int16_t)(w1 >> 16) == (int16_t)p->bot) ||
           ((int32_t)w0 == p->top && (int32_t)w1 == p->bot);
}

uint32_t nvt_dec_check_h264(NvtDecCheck *c, const uint32_t *regs,
                            const uint8_t *au, size_t len)
{
    Chk k = { 0, "H.264" };
    size_t pos = 0, nlen;
    const uint8_t *nal;
    g_autofree H4Slice *sh = g_new0(H4Slice, 1);
    bool have = false, fresh, mmco5, refs_ok;
    uint32_t tbl[80], blk[27], ys[2], desc[129], i, sum;
    H4Pic *l[2][H4_DPB + 1], cur = { 0 };
    int n[2], x;
    int32_t top, bot, msb;
    uint32_t fno;
    const H4Sps *s;
    const H4Pps *q;
    H4State *st;
    ChkCtx *cx;

    /* the slice comes first: an IDR starts a stream of its own */
    while (next_nal(au, len, &pos, &nal, &nlen)) {
        if (nlen && ((nal[0] & 0x1F) == 1 || (nal[0] & 0x1F) == 5)) {
            have = true;
            break;
        }
    }
    if (!have) {
        return 0;
    }
    fresh = (nal[0] & 0x1F) == 5;
    rd(R(H4_RPIC), tbl, sizeof(tbl));
    rd(R(H4_LIST), blk, sizeof(blk));
    for (x = 0; x < 2; x++) {
        uint8_t e = ((uint8_t *)blk)[32 * x] & 0x7F;

        ys[x] = e < 16 ? (le32_to_cpu(tbl[5 * e + 2]) & 0x7FFFFFFF) << 3 : 0;
    }
    cx = ctx_find(c, false, fresh, ys, 2);
    st = cx->h4;

    pos = 0;
    while (next_nal(au, len, &pos, &nal, &nlen)) {
        uint8_t t;

        if (!nlen) {
            continue;
        }
        t = nal[0] & 0x1F;
        if (t == 7) {
            h4_parse_sps(st, nal + 1, nlen - 1);
        } else if (t == 8) {
            h4_parse_pps(st, nal + 1, nlen - 1);
        } else if (t == 1 || t == 5) {
            break;
        }
    }
    if (!h4_parse_slice(st, nal, nlen, sh)) {
        return 0;                       /* parameter sets not seen */
    }
    q = st->pps[sh->pps_id];
    s = st->sps[q->sps_id];
    if (sh->nal_type == 5) {
        st->sync = true;
    }
    if (!s->frame_mbs_only && sh->field) {
        st->sync = false;               /* field pictures: not checked */
        return 0;
    }

    h4_check_words(&k, regs, s, q);

    /* the descriptor: its lengths add up to 0x1030 */
    rd(R(H4_BSDMA), desc, sizeof(desc));
    for (i = 0, sum = 0; i < MIN(le32_to_cpu(desc[0]), 64); i++) {
        sum += le32_to_cpu(desc[2 + 2 * i]);
    }
    expect(&k, H4_MAXLEN, "the descriptor's length", R(H4_MAXLEN), sum,
           ~0u);
    expect(&k, H4_BINLIST, "list summary", R(H4_BINLIST),
           (le32_to_cpu(blk[0]) & 0xF) | (le32_to_cpu(blk[8]) & 0xF) << 4 |
           (le32_to_cpu(blk[16]) & 0xF) << 8 |
           (le32_to_cpu(blk[16]) & 0xF00) << 4, ~0u);

    /* frame_num gaps */
    if (sh->nal_type != 5 && st->sync &&
        sh->frame_num != st->prev_ref_fn &&
        sh->frame_num != (st->prev_ref_fn + 1) % (1u << s->log2_mfn)) {
        if (!s->gaps) {
            st->sync = false;
        } else {
            uint32_t f = (st->prev_ref_fn + 1) % (1u << s->log2_mfn);

            while (f != sh->frame_num) {
                H4Pic *p;

                h4_wrap(st, s, f);
                h4_sliding(st, s);
                p = h4_free_slot(st);
                if (!p) {
                    break;
                }
                memset(p, 0, sizeof(*p));
                p->used = p->nonexist = true;
                p->frame_num = f;
                f = (f + 1) % (1u << s->log2_mfn);
            }
            st->prev_ref_fn = (sh->frame_num + (1u << s->log2_mfn) - 1) %
                              (1u << s->log2_mfn);
        }
    }

    h4_poc(st, s, sh, &top, &bot, &msb, &fno);
    if (st->sync) {
        expect(&k, H4_TOP, "top field order count", R(H4_TOP), top, ~0u);
        expect(&k, H4_BOT, "bottom field order count", R(H4_BOT), bot,
               ~0u);
    }

    /* the references */
    h4_wrap(st, s, sh->frame_num);
    refs_ok = st->sync;
    memset(l, 0, sizeof(l));
    if (refs_ok && sh->nref[0]) {
        h4_init_lists(st, sh, MIN(top, bot), l, n);
        for (x = 0; x < 2 && refs_ok; x++) {
            if (!sh->nref[x]) {
                continue;
            }
            for (i = n[x]; i <= H4_DPB; i++) {
                l[x][i] = NULL;
            }
            if (!h4_modify(st, s, sh, x, l[x], MIN(sh->nref[x], H4_DPB))) {
                refs_ok = false;
            }
        }
    }
    for (x = 0; x < 2 && refs_ok; x++) {
        for (i = 0; i < MIN(sh->nref[x], H4_DPB); i++) {
            const H4Pic *p = l[x][i];
            uint8_t e = ((uint8_t *)blk)[32 * x + i] & 0x7F;
            uint32_t *t = &tbl[5 * MIN(e, 15)];
            uint32_t ty = le32_to_cpu(t[2]), tu = le32_to_cpu(t[3]);
            uint32_t tc = le32_to_cpu(t[4]);

            if (!p || p->nonexist) {
                continue;
            }
            if (e >= 16) {
                mismatch(&k, H4_LIST, "list %d entry %u: table index %u",
                         x, i, e);
                continue;
            }
            if ((ty & 0x7FFFFFFF) << 3 != p->y ||
                (tu & 0x7FFFFFFF) << 3 != p->uv ||
                (tc & 0x7FFFFFFF) << 3 != p->col) {
                mismatch(&k, H4_LIST, "list %d entry %u (frame_num %u, POC "
                         "%d): table entry %u is Y 0x%x UV 0x%x col 0x%x, "
                         "the picture is at Y 0x%x UV 0x%x col 0x%x", x, i,
                         p->frame_num, h4_pic_poc(p), e,
                         (ty & 0x7FFFFFFF) << 3, (tu & 0x7FFFFFFF) << 3,
                         (tc & 0x7FFFFFFF) << 3, p->y, p->uv, p->col);
            } else if (!h4_rpic_poc_ok(t, p)) {
                mismatch(&k, H4_RPIC, "list %d entry %u, table entry %u: "
                         "POC %d / %d, the picture's %d / %d", x, i, e,
                         (int16_t)le32_to_cpu(t[1]),
                         (int16_t)(le32_to_cpu(t[1]) >> 16), p->top, p->bot);
            } else if (((ty >> 31) != p->lt) || ((tu >> 31) != p->lt) ||
                       ((tc >> 31) != p->lt)) {
                mismatch(&k, H4_RPIC, "list %d entry %u, table entry %u: "
                         "long-term bits %u%u%u, the picture is %s", x, i,
                         e, ty >> 31, tu >> 31, tc >> 31,
                         p->lt ? "long-term" : "short-term");
            }
            if (p->y == R(H4_Y)) {
                mismatch(&k, H4_Y, "the picture goes to 0x%x, which holds "
                         "its reference (list %d entry %u)", p->y, x, i);
            }
        }
    }

    /* the picture joins the stream's pictures */
    cur.y = R(H4_Y);
    cur.uv = R(H4_UV);
    cur.col = R(H4_COL);
    cur.top = top;
    cur.bot = bot;
    drop_buffer(c, cx, cur.y);
    h4_drop_buffer(st, cur.y);
    h4_mark(st, s, sh, &cur, &mmco5);
    if (s->poc_type == 0 && sh->ref_idc) {
        st->prev_msb = mmco5 ? 0 : msb;
        st->prev_lsb = mmco5 ? top - MIN(top, bot) : (int32_t)sh->poc_lsb;
    }
    st->prev_fno = fno;
    st->prev_fn = mmco5 ? 0 : sh->frame_num;
    st->prev_mmco5 = mmco5;
    if (sh->ref_idc) {
        st->prev_ref_fn = mmco5 ? 0 : sh->frame_num;
    }
    return k.bad;
}

/* ======================= H.265 check ======================= */

#define H5_AD           0x2000
#define H5_BIN          0x2800

/* tile boundaries in 16-sample units: x[32], y[64] */
static void h5_tiles(const H5Sps *s, const H5Pps *q, uint32_t *x, uint32_t *y)
{
    uint32_t ctb = 1u << (s->log2_min_cb + 3 + s->log2_diff_cb);
    uint32_t cw = (s->w + ctb - 1) / ctb, ch = (s->h + ctb - 1) / ctb;
    uint32_t cb[24], rb[24], nc = q->tiles ? q->ncols + 1 : 1;
    uint32_t nr = q->tiles ? q->nrows + 1 : 1, i, sum;

    cb[0] = rb[0] = 0;
    for (i = 0, sum = 0; i < 23; i++) {
        uint32_t wdt = 0;

        if (i < nc) {
            if (!q->tiles) {
                wdt = cw;
            } else if (q->uniform) {
                wdt = (i + 1) * cw / nc - i * cw / nc;
            } else {
                wdt = i + 1 < nc ? q->colw[i] : cw - sum;
            }
            sum += wdt;
            cb[i + 1] = cb[i] + wdt;
        } else {
            cb[i + 1] = cw;
        }
    }
    for (i = 0, sum = 0; i < 23; i++) {
        uint32_t hgt = 0;

        if (i < nr) {
            if (!q->tiles) {
                hgt = ch;
            } else if (q->uniform) {
                hgt = (i + 1) * ch / nr - i * ch / nr;
            } else {
                hgt = i + 1 < nr ? q->rowh[i] : ch - sum;
            }
            sum += hgt;
            rb[i + 1] = rb[i] + hgt;
        } else {
            rb[i + 1] = ch;
        }
    }
    for (i = 0; i < 32; i++) {
        x[i] = (cb[MIN(i + 1, 20)] * ctb) >> 4;
    }
    for (i = 0; i < 64; i++) {
        y[i] = (rb[MIN(i + 1, 22)] * ctb) >> 4;
    }
}

static void h5_check_stage(Chk *k, const uint32_t *regs, uint32_t base,
                           const H5Sps *s, const H5Pps *q, const H5Slice *sh,
                           uint32_t ntc, bool na51068)
{
    uint32_t log2ctb = s->log2_min_cb + 3 + s->log2_diff_cb;
    uint32_t ctb = 1u << log2ctb;
    uint32_t pic = ((s->w + ctb - 1) >> log2ctb) * ((s->h + ctb - 1) >> log2ctb);
    uint32_t w8 = (q->lists_mod ? 1u << 8 : 0) | 1 | (s->log2_mpl - 4) << 4 |
                  (uint32_t)s->pcm << 3 | (uint32_t)s->pcm_bd_y << 12 |
                  (uint32_t)s->pcm_bd_c << 16;
    uint32_t m8 = 0x1F7 | 0x108 | (s->pcm ? 0xFF000 : 0);
    uint32_t wc = s->log2_min_cb | (log2ctb - 3) << 4 | s->log2_min_tb << 8 |
                  (s->log2_min_tb + s->log2_diff_tb) << 12 |
                  (s->pcm ? s->log2_min_pcm << 16 |
                   (s->log2_min_pcm + s->log2_diff_pcm) << 20 : 0) |
                  (uint32_t)s->depth_inter << 24 |
                  (uint32_t)s->depth_intra << 28 |
                  (uint32_t)s->sl_enabled << 31;
    uint32_t mc = 0xF7777777 & ~(s->pcm ? 0 : 0x770000u);
    uint32_t w10 = s->amp | (uint32_t)s->sao << 1 |
                   (uint32_t)(s->pcm && s->pcm_lf_off) << 2 |
                   (uint32_t)s->lt_present << 3 | (uint32_t)s->tmvp << 4 |
                   (uint32_t)q->sdh << 5 | (uint32_t)q->cabac_init << 6 |
                   (uint32_t)q->cip << 7 | (q->l0def & 0xF) << 8 |
                   (q->l1def & 0xF) << 12 | (s->nst & 0x7F) << 16 |
                   (s->nlt & 0x3F) << 24;
    uint32_t w14 = ((uint32_t)q->qp & 0x3F) | (uint32_t)q->tskip << 6 |
                   (uint32_t)q->cu_qp << 7 | (uint32_t)q->cu_qp_depth << 8 |
                   (uint32_t)q->sl_cqo << 11 | ((uint32_t)q->cb & 0x1F) << 12 |
                   ((uint32_t)q->cr & 0x1F) << 20 |
                   (((uint32_t)q->qp >> 6) & 1) << 25;
    uint32_t m14 = 0x03FFFFFF & ~0xE0000u & ~(q->cu_qp ? 0 : 0x700u) & ~0x800000u;
    uint32_t w18 = q->wp | (uint32_t)q->wbp << 1 | (uint32_t)q->out_flag << 2 |
                   (uint32_t)q->tq_bypass << 3 | (uint32_t)q->dep_slices << 4 |
                   (uint32_t)q->wpp << 5 | (uint32_t)q->she << 6 |
                   (uint32_t)q->tiles << 7 |
                   (q->tiles ? q->ncols << 8 | q->nrows << 16 : 0);
    uint32_t m18 = 0xFF | (q->tiles ? 0x3F1F00 : 0);
    uint32_t w88 = (q->tiles ? (uint32_t)q->lf_tiles : 0) |
                   (uint32_t)q->lf_slices << 1 | (uint32_t)q->dfc << 2 |
                   (uint32_t)q->dfo << 3 | (uint32_t)q->dfd << 4 |
                   (q->log2_pml & 7) << 5 |
                   ((uint32_t)q->beta & 0xF) << 8 | ((uint32_t)q->tc & 0xF) << 12;
    uint32_t m88 = 0xFFFE | (q->tiles ? 1 : 0);
    uint32_t wd0 = (pic > 1 ? ceil_log2(pic) : 0) |
                   (uint32_t)(sh->rps.nneg & 0x1F) << 5 |
                   (uint32_t)(sh->rps.npos & 0x1F) << 10 |
                   (sh->inter_rps && !sh->sps_rps ? sh->ref_ndp : 0) << 15 |
                   (sh->nlt_sps & 0x3F) << 20 | (sh->nlt & 0x3F) << 26;
    uint32_t wfc = ((uint32_t)q->cb & 0x1F) | ((uint32_t)q->cr & 0x1F) << 5 |
                   (uint32_t)s->sis << 10 | (q->extra_bits & 7) << 11;
    uint32_t x[32], y[64], i;
    char what[64];

#define CHK(off, name, want, mask) \
    expect(k, base + (off), name, R(base + (off)), (want), (mask))

    CHK(0x004, "picture width / height", s->w | s->h << 16, ~0u);
    CHK(0x008, "sequence word (0x008)", w8, m8);
    CHK(0x00C, "coding / transform block sizes (0x00C)", wc, mc);
    CHK(0x010, "SPS / PPS flags, list sizes, RPS counts (0x010)", w10,
        0x3F7FFFFF);
    CHK(0x014, "QP word (0x014)", w14, m14);
    CHK(0x018, "PPS word (0x018)", w18, m18);
    CHK(0x088, "loop filter word (0x088)", w88, m88);
    CHK(0x0D0, "slice address length, RPS and long-term counts (0x0D0)",
        wd0, ~0u);
    CHK(0x0D4, "list entry length (0x0D4)",
        ntc ? ceil_log2(ntc) : 0, 0xF);
    CHK(0x0F4, "picture size in CTBs - 1 (0x0F4)", pic - 1, ~0u);
    CHK(0x0FC, "chroma offsets, smoothing, extra bits (0x0FC)", wfc,
        0x3FFF);
    h5_tiles(s, q, x, y);
    for (i = 0; i < 32; i++) {
        uint32_t off = 0x01C + 4 * (i / 3), sh9 = 9 * (i % 3);

        snprintf(what, sizeof(what), "tile column boundary %u", i);
        CHK(off, what, (x[i] & 0x1FF) << sh9, 0x1FFu << sh9);
        if (!na51068) {
            snprintf(what, sizeof(what), "tile column boundary %u bit 9", i);
            if (base == H5_AD) {
                CHK(off, what, ((x[i] >> 9) & 1) << (27 + i % 3),
                    1u << (27 + i % 3));
            } else {
                CHK(0x208, what, ((x[i] >> 9) & 1) << i, 1u << i);
            }
        }
    }
    for (i = 0; i < 64; i++) {
        uint32_t off = 0x048 + 4 * (i / 4), b8 = base == H5_AD ? 0x128 : 0x1FC;

        snprintf(what, sizeof(what), "tile row boundary %u", i);
        CHK(off, what, (y[i] & 0xFF) << (8 * (i % 4)), 0xFFu << (8 * (i % 4)));
        snprintf(what, sizeof(what), "tile row boundary %u bit 8", i);
        CHK(b8 + 4 * (i / 32), what, ((y[i] >> 8) & 1) << (i % 32),
            1u << (i % 32));
        if (!na51068) {
            snprintf(what, sizeof(what), "tile row boundary %u bit 9", i);
            CHK((base == H5_AD ? 0x140 : 0x20C) + 4 * (i / 32), what,
                ((y[i] >> 9) & 1) << (i % 32), 1u << (i % 32));
        }
    }
#undef CHK
}

/* the reference with this POC (all of it, or its lsb with a lsb mask) */
static H5Pic *h5_find(H5State *st, int32_t poc, uint32_t lsb_mask)
{
    int i;

    for (i = 0; i < H5_DPB; i++) {
        H5Pic *p = &st->dpb[i];

        if (p->used &&
            (lsb_mask ? (p->poc & lsb_mask) == (poc & lsb_mask) :
             p->poc == poc)) {
            return p;
        }
    }
    return NULL;
}

uint32_t nvt_dec_check_h265(NvtDecCheck *c, const uint32_t *regs,
                            const uint8_t *au, size_t len, bool na51068)
{
    Chk k = { 0, "H.265" };
    size_t pos = 0, nlen;
    const uint8_t *nal;
    g_autofree H5Slice *sh = g_new0(H5Slice, 1);
    bool have = false, fresh, irap, norasl, refs_ok = true;
    uint32_t rpic[64], rl[6], ys[1], i, ntc = 0, lsbmask;
    int32_t poc, msb;
    H5Pic *bef[16], *aft[16], *ltc[32], *temp[2][48];
    H5Pic *keep[H5_DPB];
    int nb = 0, na = 0, nl = 0, nk = 0, x;
    const H5Sps *s;
    const H5Pps *q;
    H5State *st;
    ChkCtx *cx;
    uint8_t t;

    while (next_nal(au, len, &pos, &nal, &nlen)) {
        if (nlen > 2 && ((nal[0] >> 1) & 0x3F) < 32) {
            have = true;
            break;
        }
    }
    if (!have) {
        return 0;
    }
    t = (nal[0] >> 1) & 0x3F;
    irap = t >= 16 && t <= 23;
    fresh = irap && t != 21;            /* IDR, BLA; a CRA may go on */
    rd(R(H5_BIN + 0x098), rpic, sizeof(rpic));
    rd(R(H5_BIN + 0x09C), rl, sizeof(rl));
    ys[0] = le32_to_cpu(rpic[4 * (le32_to_cpu(rl[0]) & 0xF) + 2]);
    cx = ctx_find(c, true, fresh, ys, 1);
    st = cx->h5;

    pos = 0;
    while (next_nal(au, len, &pos, &nal, &nlen)) {
        if (nlen < 3) {
            continue;
        }
        t = (nal[0] >> 1) & 0x3F;
        if (t == 33) {
            h5_parse_sps(st, nal + 2, nlen - 2);
        } else if (t == 34) {
            h5_parse_pps(st, nal + 2, nlen - 2);
        } else if (t < 32) {
            break;
        }
    }
    if (!h5_parse_slice(st, nal, nlen, sh)) {
        return 0;
    }
    q = st->pps[sh->pps_id];
    s = st->sps[q->sps_id];
    norasl = irap && (t != 21 || st->first);
    if (irap) {
        st->sync = true;
    }
    lsbmask = (1u << s->log2_mpl) - 1;

    /* POC (8.3.1) */
    if (irap && norasl) {
        msb = 0;
    } else {
        int32_t plsb = st->prev_tid0_poc & lsbmask;
        int32_t pmsb = st->prev_tid0_poc - plsb, max = lsbmask + 1;
        int32_t lsb = sh->poc_lsb;

        if (lsb < plsb && plsb - lsb >= max / 2) {
            msb = pmsb + max;
        } else if (lsb > plsb && lsb - plsb > max / 2) {
            msb = pmsb - max;
        } else {
            msb = pmsb;
        }
    }
    poc = msb + (int32_t)sh->poc_lsb;
    if (st->sync) {
        expect(&k, H5_BIN + 0x08C, "picture order count (BIN 0x08C)",
               R(H5_BIN + 0x08C), poc, ~0u);
    }

    /* the RPS (8.3.2) */
    if (irap && norasl) {
        for (i = 0; i < H5_DPB; i++) {
            st->dpb[i].used = false;
        }
    }
    if (st->sync) {
        for (i = 0; i < sh->nlt; i++) {
            int32_t p = sh->lt_lsb[i];
            H5Pic *pic;

            if (sh->lt_msb_present[i]) {
                p += poc - sh->lt_msb_cycle[i] * (int32_t)(lsbmask + 1) -
                     (int32_t)sh->poc_lsb;
            }
            pic = h5_find(st, p, sh->lt_msb_present[i] ? 0 : lsbmask);
            if (pic) {
                pic->lt = true;
                keep[nk++] = pic;
                if (sh->lt_used[i]) {
                    ltc[nl++] = pic;
                }
            } else if (sh->lt_used[i]) {
                refs_ok = false;
            }
        }
        for (i = 0; i < sh->rps.nneg + sh->rps.npos; i++) {
            bool neg = i < sh->rps.nneg;
            uint32_t j = neg ? i : i - sh->rps.nneg;
            int32_t p = poc + (neg ? sh->rps.d0[j] : sh->rps.d1[j]);
            bool used = neg ? sh->rps.u0[j] : sh->rps.u1[j];
            H5Pic *pic = NULL;
            int m;

            for (m = 0; m < H5_DPB; m++) {
                if (st->dpb[m].used && !st->dpb[m].lt &&
                    st->dpb[m].poc == p) {
                    pic = &st->dpb[m];
                }
            }
            if (pic) {
                keep[nk++] = pic;
                if (used && neg && nb < 16) {
                    bef[nb++] = pic;
                } else if (used && !neg && na < 16) {
                    aft[na++] = pic;
                }
            } else if (used) {
                refs_ok = false;
            }
        }
        /* everything else is no reference now */
        for (i = 0; i < H5_DPB; i++) {
            bool in = false;
            int m;

            for (m = 0; m < nk; m++) {
                in |= keep[m] == &st->dpb[i];
            }
            if (!in) {
                st->dpb[i].used = false;
            }
        }
    }
    for (i = 0; i < sh->rps.nneg; i++) {
        ntc += sh->rps.u0[i];
    }
    for (i = 0; i < sh->rps.npos; i++) {
        ntc += sh->rps.u1[i];
    }
    for (i = 0; i < sh->nlt; i++) {
        ntc += sh->lt_used[i];
    }

    h5_check_stage(&k, regs, H5_AD, s, q, sh, ntc, na51068);
    h5_check_stage(&k, regs, H5_BIN, s, q, sh, ntc, na51068);

    /* the reference lists: RefPicListTemp0 / 1 over 16 slots */
    if (st->sync && refs_ok && ntc == (uint32_t)(nb + na + nl)) {
        int n = 0;

        for (x = 0; x < nb; x++) {
            temp[0][n++] = bef[x];
        }
        for (x = 0; x < na; x++) {
            temp[0][n++] = aft[x];
        }
        for (x = 0; x < nl; x++) {
            temp[0][n++] = ltc[x];
        }
        n = 0;
        for (x = 0; x < na; x++) {
            temp[1][n++] = aft[x];
        }
        for (x = 0; x < nb; x++) {
            temp[1][n++] = bef[x];
        }
        for (x = 0; x < nl; x++) {
            temp[1][n++] = ltc[x];
        }
        for (x = 0; x < 2; x++) {
            if (x && sh->type != 0) {
                break;                  /* list 1: B slices only */
            }
            for (i = 0; i < 16; i++) {
                uint32_t e = (le32_to_cpu(rl[2 * x + i / 8]) >> (4 * (i % 8))) & 0xF;
                uint32_t lt = (le32_to_cpu(rl[4]) >> (16 * x + i)) & 1;
                uint32_t le = (le32_to_cpu(rl[5]) >> (16 * x + i)) & 1;
                H5Pic *p;
                uint32_t *r = &rpic[4 * e];

                if (!ntc) {
                    if (e || lt || le) {
                        mismatch(&k, H5_BIN + 0x09C, "list %d slot %u of a "
                                 "picture without references: index %u, "
                                 "flags %u%u", x, i, e, lt, le);
                    }
                    continue;
                }
                p = temp[x][i % ntc];
                if (le32_to_cpu(r[2]) != p->y || le32_to_cpu(r[3]) != p->uv ||
                    le32_to_cpu(r[1]) != p->mv) {
                    mismatch(&k, H5_BIN + 0x09C, "list %d slot %u (POC %d): "
                             "picture table entry %u is Y 0x%x UV 0x%x MV "
                             "0x%x, the picture is at Y 0x%x UV 0x%x MV 0x%x",
                             x, i, p->poc, e, le32_to_cpu(r[2]),
                             le32_to_cpu(r[3]), le32_to_cpu(r[1]), p->y,
                             p->uv, p->mv);
                } else if ((le32_to_cpu(r[0]) & 0xFFFF) !=
                           ((uint32_t)p->poc & 0xFFFF)) {
                    mismatch(&k, H5_BIN + 0x098, "list %d slot %u, picture "
                             "table entry %u: POC %u, the picture's %d", x, i,
                             e, le32_to_cpu(r[0]) & 0xFFFF, p->poc);
                } else if (lt != p->lt || le != (p->poc <= poc)) {
                    mismatch(&k, H5_BIN + 0x09C, "list %d slot %u (POC %d): "
                             "long-term %u, POC <= current %u", x, i,
                             p->poc, lt, le);
                }
                if (p->y == R(H5_BIN + 0x0B8)) {
                    mismatch(&k, H5_BIN + 0x0B8, "the picture goes to 0x%x, "
                             "which holds its reference POC %d", p->y,
                             p->poc);
                }
            }
        }
    } else if (st->sync && refs_ok && !ntc) {
        for (i = 0; i < 6; i++) {
            if (rl[i]) {
                mismatch(&k, H5_BIN + 0x09C, "list word %u of a picture "
                         "without references: 0x%x", i, le32_to_cpu(rl[i]));
                break;
            }
        }
    }

    /* scaling lists */
    if (s->sl_enabled) {
        g_autofree uint8_t *tb = g_malloc(1000);
        uint8_t want[1000];
        const uint8_t (*sl)[6][64] = q->sl_present || s->sl_present ?
            (const uint8_t (*)[6][64])q->sl : NULL;
        const uint8_t (*dc)[6] = (const uint8_t (*)[6])q->dc;
        uint8_t def[4][6][64], ddc[4][6];
        int m;

        if (!sl) {
            h5_default_lists(def, ddc);
            sl = (const uint8_t (*)[6][64])def;
            dc = (const uint8_t (*)[6])ddc;
        }
        memset(want, 0, sizeof(want));
        for (m = 0; m < 6; m++) {
            memcpy(want + 16 * m, sl[0][m], 16);
            memcpy(want + 96 + 64 * m, sl[1][m], 64);
            memcpy(want + 480 + 64 * m, sl[2][m], 64);
            want[992 + m] = dc[2][m];
        }
        memcpy(want + 864, sl[3][0], 64);
        memcpy(want + 928, sl[3][3], 64);
        want[998] = dc[3][0];
        want[999] = dc[3][3];
        rd(R(H5_BIN + 0x0C4), tb, 1000);
        for (i = 0; i < 1000; i++) {
            if (tb[i] != want[i]) {
                mismatch(&k, H5_BIN + 0x0C4, "scaling table byte %u: %u, the "
                         "bitstream gives %u", i, tb[i], want[i]);
                break;
            }
        }
    }

    /* the picture: a short-term reference from now on */
    {
        H5Pic cur = { true, false, poc, R(H5_BIN + 0x0B8), R(H5_BIN + 0x0BC),
                      R(H5_BIN + 0x0A4) };

        drop_buffer(c, cx, cur.y);
        h5_drop_buffer(st, cur.y);
        for (i = 0; i < H5_DPB; i++) {
            if (!st->dpb[i].used) {
                st->dpb[i] = cur;
                break;
            }
        }
        if (i == H5_DPB) {
            st->sync = false;
        }
    }
    t = sh->nal_type;
    if (sh->tid == 0 && !(t >= 6 && t <= 9) && !(t < 16 && !(t & 1))) {
        st->prev_tid0_poc = poc;
    }
    st->first = false;
    return k.bad;
}
