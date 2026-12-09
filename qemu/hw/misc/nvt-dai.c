/*
 * Novatek NA51103 audio interface (DAI): I2S/TDM with its own DMA.
 *
 * Five instances on NA51103 (the tree's "nvt,nvt_dai" node: 0x2_F0850000,
 * 0x2_F0860000, 0x2_F0220000, 0x2_F0230000, 0x2_F0870000; SPI 15, 34..37),
 * driven by the HDAL's kdrv_audioio/nvt_audio.ko.  Registers, from that
 * module's dai_* functions (it is not stripped), field names from the GPL
 * NA51102 sound/soc/novatek dai_reg.h:
 *
 *   0x00  CTRL     bit 4/5 TX DMA ch 0/1 (TX1/TX2), bit 6 RX DMA, bit 7 TXLB
 *                  DMA, bit 12/13 TX ch 0/1, bit 14 RX, bit 15 TXLB
 *   0x04  CONFIG   bit 9 the TX mixer (see TX2 below)
 *   0x10  FMTCFG0  TX1 [15:0], TX2 [31:16]; 0x18 FMTCFG2 the TXLB format,
 *                  bit 11 "DRAM data mono"
 *   0x20/0x28      interrupt enable / status 0: bit 0 TX ch 0 buffer done,
 *                  bit 1 TX ch 1, bit 2 RX buffer done
 *   0x24/0x2C      enable / status 2, TXLB: bit 0 buffer done, bit 4 load,
 *                  bit 8 stop
 *   0x30/0xC0      per-DMA enable / status, buffer done: bit 0 TX ch 0,
 *                  bit k + 1 RX multi-channel buffer k (dai_isr()'s
 *                  numbering: it hands bit 0 to playback, bits 1..20 to
 *                  record).  TX ch 1 has no bit here
 *   0x34/0xC4      per-DMA enable / status, the same bits: "load done" -- the
 *                  queued buffer was taken.  aud_record_rx() and the
 *                  playback path poll [19:0] after enabling the DMA, for
 *                  up to a second; that poll timing out is what took the
 *                  whole HDAL down before this model
 *   0x38/0xC8      enable / status (storage)
 *   0x100/0x110    TX ch 0 buffer address / size in words; 0x108 reads the
 *                  address in use.  TX ch 1 at 0x120/0x130/0x128
 *   0x140/0x150    RX buffer (dai_set_rx_dma_para); 0x148 in use.  A second
 *                  at 0x160/0x170/0x168
 *   0x180/0x190    TXLB buffer address / size in words; 0x188 in use
 *   0x200 + 0x20k  RX multi-channel buffer k, k = 0..20: address, and its
 *   0x210 + 0x20k  size in words (dai_set_rx_muti_ch_dma_para), which ids
 *                  0/1 use
 *
 * Every status register is write-1-to-clear (dai_isr() writes back what it
 * read); the line is up while any status bit is enabled.  Buffers are
 * double-buffered: the driver queues the next one while the current one
 * runs, and each completion takes what is queued.  Here a DMA enable takes
 * the queued buffers at once (load done), and the buffers complete on a
 * timer at the DAI's sample rate (dai_fs(): a master's from its CG divider,
 * a slave's the nominal 8 kHz the vendor boards' codecs run at) in the
 * format FMTCFG gives (sample size, mono or stereo; a multi-channel record
 * buffer one slot); a completion uses the size registers as they are then
 * (the drivers queue buffers of one size).  There is no codec behind it
 * and no host audio:
 *
 *   "tone-hz"  RX buffers are a tone, s16le, multi-channel buffer k at
 *              tone-hz x (k + 1) Hz (the single RX buffer at tone-hz),
 *              sampled at the sample rate and amplitude 0x2000; the
 *              phase runs on across buffers.  0 (the default): silence
 *   "tx-file"  the DAI's output -- every TX buffer that completes, as the
 *              guest laid it out -- is appended to this file (the
 *              machines' audio-out=)
 *
 * The vendor nvt_audio.ko plays DAI0 and DAI1 (ids 0 / 1) through the
 * multi-channel DMA, not 0x100: aud_playback_tx1() queues their TX1
 * buffers with dai_set_rx_muti_ch_dma_para() channel 0 (0x200 / 0x210,
 * 0x208 in use) and records slot n on channel n + 1 (EXACT; dai_isr()
 * refills TX from channel 0's bit, record slot n from bit n + 1).  So a
 * TX DMA (CTRL bit 4) that comes on while 0x110 is 0 and 0x210 holds a
 * buffer makes channel 0 TX1's from then on (until a reset), and channel
 * 0 is no record channel; open_nvt_audio plays through 0x100 / 0x110 and
 * records slot k on channel k, which is left as it was.  The record done
 * and load bits and the tones go by slot: slot n at bit n + 1 and
 * tone-hz x (n + 1), whichever channel holds it.
 *
 * Raw load bits in status 0 (EXACT, the vendor's polls; names from the
 * open driver's register map): TX1 / TX2 taking a buffer raise bit 4 /
 * 5, the single RX buffer (0x140) bit 6.  dai_3/4/5_get_tx_config() --
 * DAI2..4's TX start -- poll bit 4 for up to a second before they queue
 * the second buffer.
 *
 * I2SCONFIG (0x08) bit 12, "clock ratio match", reads 1 while the DAI is
 * a slave (bit 0): aud_get_config_rx / _tx1(5) refuse an I2S slave
 * without it ("CKRatio Not Match", and kflow_audio's FD_OPEN fails: the
 * AHB80N04R-MH-V3's DAI1, a 16-slot TDM slave).  A slave measures the
 * clocks it is given; there is no codec here to give others (INFERRED).
 *
 * TX2 (TX ch 1): the vendor module never uses it (every dai_* call passes
 * channel 0), but its dai_* layer has it: FMTCFG0 [31:16], CTRL bits 5 and
 * 13, 0x120/0x130, done in status 0 bit 1 (EXACT).  Its buffers complete
 * on the TX clock with TX1's: both channels run on one tick, as long as the
 * longer buffer in time (each at its own FMTCFG0 half).  What is heard is INFERRED from the GPL dai_debug()'s
 * "Playback Mixer output" and CONFIG bit 9's name: with the mixer bit the
 * output is TX1 + TX2, s16le sample by sample, saturating, the shorter
 * buffer padded with silence (TX2 alone while TX1 is idle); without it
 * only TX1 is heard and TX2 plays into nothing.
 *
 * TXLB (TX loopback record, the vendor's engines 0x6010..0x6013): CTRL
 * bit 7 rising takes 0x180/0x190 (0x188 follows) and raises status 2 bit
 * 4 (load) -- aud_record_txlb() polls that raw bit before it queues the
 * second buffer and sets bit 15 (EXACT).  While bits 7 and 15 are set, a
 * timer at the buffer's nominal duration fills it, raises status 2 bit 0
 * and takes 0x180/0x190 again (and bit 4); bit 15 falling raises bit 8.
 * What it records is INFERRED: the DAI's output as above, looped back, in
 * FMTCFG2's layout (bit 11 set: one 16-bit sample a word as played; clear:
 * each played sample as a left / right pair).  The output reaches it
 * through a FIFO (64 KiB) fed while the loopback runs: a TX buffer's
 * samples go in when the TX clock takes it (so a running playback is
 * always ahead of the recording), and stopping the playback mid-buffer
 * takes back what was not played yet.  A loopback buffer the FIFO cannot
 * fill gets silence for the rest.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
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
#include "hw/misc/nvt-cg.h"
#include <math.h>

#define TYPE_NVT_DAI "nvt-dai"
OBJECT_DECLARE_SIMPLE_TYPE(NvtDaiState, NVT_DAI)

#define DAI_REGS_SIZE       0x1000

#define DAI_CTRL            0x00
#define DAI_CONFIG          0x04
#define DAI_I2SCONFIG       0x08
#define DAI_FMT2            0x18
#define DAI_INT_EN0         0x20
#define DAI_INT_EN1         0x24
#define DAI_CH_EN_DONE      0x30
#define DAI_CH_EN_LOAD      0x34
#define DAI_CH_EN_C8        0x38
#define DAI_STS0            0x28
#define DAI_STS1            0x2C
#define DAI_CH_STS_DONE     0xC0
#define DAI_CH_STS_LOAD     0xC4
#define DAI_CH_STS_C8       0xC8

#define DAI_TX_ADDR(n)      (0x100 + 0x20 * (n))
#define DAI_TX_CUR(n)       (0x108 + 0x20 * (n))
#define DAI_TX_SIZE(n)      (0x110 + 0x20 * (n))
#define DAI_RX_ADDR(n)      (0x140 + 0x20 * (n))
#define DAI_RX_CUR(n)       (0x148 + 0x20 * (n))
#define DAI_RX_SIZE(n)      (0x150 + 0x20 * (n))
#define DAI_RXM_ADDR(k)     (0x200 + 0x20 * (k))
#define DAI_RXM_SIZE(k)     (0x210 + 0x20 * (k))
#define DAI_RXM_CHANNELS    21
#define DAI_LB_ADDR         0x180
#define DAI_LB_CUR          0x188
#define DAI_LB_SIZE         0x190

#define CTRL_TX_DMA(n)      (1u << (4 + (n)))
#define CTRL_RX_DMA         (1u << 6)
#define CTRL_TX(n)          (1u << (12 + (n)))
#define CTRL_RX             (1u << 14)
#define CTRL_LB_DMA         (1u << 7)
#define CTRL_LB             (1u << 15)

#define CONFIG_TX_MIXER     (1u << 9)
#define FMT_DRAM_MONO       (1u << 11)

#define STS0_TX_DONE(n)     (1u << (n))
#define STS0_RX_DONE        (1u << 2)
#define STS0_TX_LOAD(n)     (1u << (4 + (n)))
#define STS0_RX_LOAD        (1u << 6)
#define I2S_SLAVE           (1u << 0)
#define I2S_RATIO_MATCH     (1u << 12)
#define STS1_LB_DONE        (1u << 0)
#define STS1_LB_LOAD        (1u << 4)
#define STS1_LB_STOP        (1u << 8)

#define DAI_SIZE_MASK       0x7FFFF     /* words */
#define DAI_NOMINAL_FS      8000        /* a slave's, or without the CG */
#define DAI_TXFMT           0x10        /* TX1 [15:0] */
#define DAI_RXFMT           0x14
#define FMT_PCMLEN(f)       (((f) >> 8) & 3)
#define DAI_MIN_PERIOD_NS   (1 * SCALE_MS)
#define DAI_LB_FIFO         0x10000     /* bytes of output for the loopback */

struct NvtDaiState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *tx_timer;
    QEMUTimer *rx_timer;
    QEMUTimer *lb_timer;
    uint32_t regs[DAI_REGS_SIZE / 4];
    uint64_t rx_phase[DAI_RXM_CHANNELS]; /* tone samples written per channel */
    /* the output on its way to the loopback: lb_count bytes from lb_head */
    uint8_t lb_fifo[DAI_LB_FIFO];
    uint32_t lb_head;
    uint32_t lb_count;

    bool ch0_tx;                /* multi-channel 0 is TX1's (the vendor's) */

    uint32_t tone_hz;
    char *tx_file;
    DeviceState *cg;            /* the clock generator: the DAI clock */
    uint32_t cg_dai;            /* which of its DAI dividers */
    FILE *tx_fp;
};

static uint32_t *reg(NvtDaiState *s, hwaddr off)
{
    return &s->regs[off / 4];
}

static void nvt_dai_update_irq(NvtDaiState *s)
{
    bool level = (*reg(s, DAI_STS0) & *reg(s, DAI_INT_EN0)) ||
                 (*reg(s, DAI_STS1) & *reg(s, DAI_INT_EN1)) ||
                 (*reg(s, DAI_CH_STS_DONE) & *reg(s, DAI_CH_EN_DONE)) ||
                 (*reg(s, DAI_CH_STS_LOAD) & *reg(s, DAI_CH_EN_LOAD)) ||
                 (*reg(s, DAI_CH_STS_C8) & *reg(s, DAI_CH_EN_C8));

    qemu_set_irq(s->irq, level);
}

static uint32_t buf_bytes(NvtDaiState *s, hwaddr size_reg)
{
    return (*reg(s, size_reg) & DAI_SIZE_MASK) * 4;
}

/*
 * TX ch n's register set: 0x100 + 0x20 n, or for TX1 multi-channel 0
 * (0x200) once the vendor's driver played through it and 0x110 is unset.
 * The address, in use and size are at +0, +8 and +0x10 in either.
 */
static hwaddr tx_set(NvtDaiState *s, int n)
{
    if (!n && s->ch0_tx && !buf_bytes(s, DAI_TX_SIZE(0))) {
        return DAI_RXM_ADDR(0);
    }
    return DAI_TX_ADDR(n);
}

#define TX_ADDR(s, n)       (tx_set(s, n))
#define TX_CUR(s, n)        (tx_set(s, n) + 8)
#define TX_SIZE(s, n)       (tx_set(s, n) + 0x10)

/* the first record channel: 0 when channel 0 records (open_nvt_audio) */
static int rx_first(NvtDaiState *s)
{
    return s->ch0_tx || !buf_bytes(s, DAI_RXM_SIZE(0)) ? 1 : 0;
}

/*
 * The sample rate: a master's clock is the CG's DAI clock, 256 x fs
 * (nvt_cg_dai_clock(): PLL12 over the DAI's divider, what the drivers'
 * clk_set_rate() programs -- the vendor's 8 kHz I2S 0xB3, 48 kHz HDMI
 * 0x1D); a slave (I2SCONFIG bit 0) takes its clocks from the codec,
 * which is not modelled: the nominal 8 kHz, as before without a CG.
 */
static uint32_t dai_fs(NvtDaiState *s)
{
    static const uint32_t rates[] = {
        8000, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000,
        96000,
    };
    uint64_t clk, fs;
    uint32_t best = DAI_NOMINAL_FS, i;

    if (!s->cg || (*reg(s, DAI_I2SCONFIG) & I2S_SLAVE)) {
        return DAI_NOMINAL_FS;
    }
    clk = nvt_cg_dai_clock(s->cg, s->cg_dai);
    fs = clk / 256;
    if (fs < 7000 || fs > 100000) {
        return DAI_NOMINAL_FS;          /* not a divider for audio */
    }
    for (i = 0; i < ARRAY_SIZE(rates); i++) {
        if (llabs((int64_t)fs - rates[i]) < llabs((int64_t)fs - best)) {
            best = rates[i];
        }
    }
    return best;
}

/*
 * Bytes a second a format field (FMTCFG: [1:0] sound mode, [9:8] sample
 * size, bit 11 DRAM mono) moves at the sample rate; a field never written
 * is 16-bit mono.
 */
static uint64_t fmt_bps(NvtDaiState *s, uint32_t fmt)
{
    uint32_t bytes = FMT_PCMLEN(fmt) == 2 ? 4 : 2;
    uint32_t ch = !fmt || (fmt & FMT_DRAM_MONO) || (fmt & 3) >= 2 ? 1 : 2;

    return (uint64_t)dai_fs(s) * bytes * ch;
}

/* The time a buffer of len bytes lasts at bps bytes a second. */
static int64_t buf_period_ns(uint32_t len, uint64_t bps)
{
    return MAX((int64_t)muldiv64(len, NANOSECONDS_PER_SECOND, bps),
               DAI_MIN_PERIOD_NS);
}

/* TX n's (TX1 0, TX2 1) bytes a second: FMTCFG0's half of it */
static uint64_t tx_bps(NvtDaiState *s, int n)
{
    return fmt_bps(s, (*reg(s, DAI_TXFMT) >> (16 * n)) & 0xFFFF);
}

/*
 * Whether a record mask (rx_channels()) is the single RX buffer: channel
 * 0 alone with no multi-channel buffer 0, or with that one TX1's.
 */
static bool rx_single(NvtDaiState *s, uint32_t mask)
{
    return mask == 1 && (s->ch0_tx || !buf_bytes(s, DAI_RXM_SIZE(0)));
}

/* a record buffer: a multi-channel one holds one slot, mono */
static uint64_t rx_bps(NvtDaiState *s, uint32_t mask)
{
    uint32_t fmt = *reg(s, DAI_RXFMT) & 0xFFFF;

    if (rx_single(s, mask)) {
        return fmt_bps(s, fmt);
    }
    return (uint64_t)dai_fs(s) * (FMT_PCMLEN(fmt) == 2 ? 4 : 2);
}

/*
 * The RX multi-channel buffers that are set up: bit k for channel k.  The
 * single RX buffer, when it is the one in use, counts as channel 0.
 */
static uint32_t rx_channels(NvtDaiState *s)
{
    uint32_t mask = 0;
    int k;

    for (k = s->ch0_tx ? 1 : 0; k < DAI_RXM_CHANNELS; k++) {
        if (buf_bytes(s, DAI_RXM_SIZE(k))) {
            mask |= 1u << k;
        }
    }
    if (!mask && buf_bytes(s, DAI_RX_SIZE(0))) {
        mask = 1;
    }
    return mask;
}

static uint32_t tx_channels(NvtDaiState *s)
{
    uint32_t ctrl = *reg(s, DAI_CTRL), mask = 0;
    int n;

    for (n = 0; n < 2; n++) {
        if ((ctrl & CTRL_TX_DMA(n)) && buf_bytes(s, TX_SIZE(s, n))) {
            mask |= 1u << n;
        }
    }
    return mask;
}

/*
 * The per-DMA done / load bits of the record channels in mask: slot n
 * (channel n + rx_first()) at bit n + 1.  The single RX buffer, mask 1
 * with no multi-channel one, is slot 0.
 */
static uint32_t rx_bits(NvtDaiState *s, uint32_t mask)
{
    return rx_first(s) && (mask & ~1u) ? mask : mask << 1;
}

/* Take the queued buffers: the "in use" address follows, load done rises. */
static void nvt_dai_rx_load(NvtDaiState *s)
{
    uint32_t mask = rx_channels(s);

    *reg(s, DAI_RX_CUR(0)) = *reg(s, DAI_RX_ADDR(0));
    *reg(s, DAI_RX_CUR(1)) = *reg(s, DAI_RX_ADDR(1));
    *reg(s, DAI_CH_STS_LOAD) |= rx_bits(s, mask ? mask : 1);
    if (rx_single(s, mask ? mask : 1) && buf_bytes(s, DAI_RX_SIZE(0))) {
        *reg(s, DAI_STS0) |= STS0_RX_LOAD;  /* the single RX buffer's */
    }
}

/* The TX channels that play: enabled, their DMA on, a buffer set up. */
static uint32_t tx_playing(NvtDaiState *s)
{
    uint32_t mask = 0;
    int n;

    for (n = 0; n < 2; n++) {
        if ((*reg(s, DAI_CTRL) & CTRL_TX(n)) &&
            (tx_channels(s) & (1u << n))) {
            mask |= 1u << n;
        }
    }
    return mask;
}

static void nvt_dai_tx_load(NvtDaiState *s)
{
    uint32_t mask = tx_channels(s);
    int n;

    for (n = 0; n < 2; n++) {
        *reg(s, TX_CUR(s, n)) = *reg(s, TX_ADDR(s, n));
        if (mask & (1u << n)) {
            *reg(s, DAI_STS0) |= STS0_TX_LOAD(n);
        }
    }
    /* only TX ch 0 has a bit (0) in the per-DMA registers */
    if (!mask || (mask & 1)) {
        *reg(s, DAI_CH_STS_LOAD) |= 1;
    }
}

/*
 * Fill an RX buffer of channel k: the tone, or silence without one, in
 * the record format (RXFMT): 16- or 32-bit samples (the tone in the top
 * 16 bits), stereo frames (both channels the tone) for the single RX
 * buffer when the format says so; one tone step a frame.
 */
static void rx_fill(NvtDaiState *s, int k, hwaddr addr, uint32_t len,
                    bool single)
{
    uint8_t buf[4096];
    uint32_t fmt = *reg(s, DAI_RXFMT) & 0xFFFF;
    uint32_t bytes = FMT_PCMLEN(fmt) == 2 ? 4 : 2;
    uint32_t ch = !single || !fmt || (fmt & FMT_DRAM_MONO) ||
                  (fmt & 3) >= 2 ? 1 : 2;
    uint32_t frame = bytes * ch;
    int slot = MAX(k - rx_first(s), 0);
    uint32_t fs = dai_fs(s);

    while (len) {
        uint32_t n = MIN(len, sizeof(buf) / frame * frame), i, c;

        memset(buf, 0, n);
        for (i = 0; i + frame <= n; i += frame) {
            double t = (double)s->rx_phase[k]++ / fs;
            int16_t v = s->tone_hz ?
                (int16_t)(0x2000 * sin(2 * M_PI * s->tone_hz * (slot + 1) *
                                       t)) : 0;

            for (c = 0; c < ch; c++) {
                if (bytes == 4) {
                    stl_le_p(buf + i + c * 4, (uint32_t)(uint16_t)v << 16);
                } else {
                    stw_le_p(buf + i + c * 2, v);
                }
            }
        }
        dma_memory_write(&address_space_memory, addr, buf, n,
                         MEMTXATTRS_UNSPECIFIED);
        addr += n;
        len -= n;
    }
}

static bool lb_running(NvtDaiState *s)
{
    uint32_t ctrl = *reg(s, DAI_CTRL);

    return (ctrl & CTRL_LB_DMA) && (ctrl & CTRL_LB);
}

/* Output on its way to the loopback, while it runs; the oldest goes first. */
static void lb_push(NvtDaiState *s, const uint8_t *buf, uint32_t n)
{
    uint32_t tail, part;

    if (!lb_running(s)) {
        return;
    }
    if (n > DAI_LB_FIFO) {
        buf += n - DAI_LB_FIFO;
        n = DAI_LB_FIFO;
    }
    if (s->lb_count + n > DAI_LB_FIFO) {
        uint32_t drop = s->lb_count + n - DAI_LB_FIFO;

        s->lb_head = (s->lb_head + drop) % DAI_LB_FIFO;
        s->lb_count -= drop;
    }
    tail = (s->lb_head + s->lb_count) % DAI_LB_FIFO;
    part = MIN(n, DAI_LB_FIFO - tail);
    memcpy(s->lb_fifo + tail, buf, part);
    memcpy(s->lb_fifo, buf + part, n - part);
    s->lb_count += n;
}

static uint32_t lb_pop(NvtDaiState *s, uint8_t *buf, uint32_t n)
{
    uint32_t part;

    n = MIN(n, s->lb_count);
    part = MIN(n, DAI_LB_FIFO - s->lb_head);
    memcpy(buf, s->lb_fifo + s->lb_head, part);
    memcpy(buf + part, s->lb_fifo, n - part);
    s->lb_head = (s->lb_head + n) % DAI_LB_FIFO;
    s->lb_count -= n;
    return n;
}

/*
 * The DAI's output from the buffers in use of the TX channels in mask
 * (bit n: TX ch n), chunk by chunk, to tx-file and / or the loopback.
 * TX ch 1 is heard only through the mixer (INFERRED, see the header):
 * then the channels are summed, s16le, saturating, the shorter buffer
 * padded with silence.  TX ch 0 alone comes out as it was laid out.
 */
static void tx_output(NvtDaiState *s, uint32_t mask, bool to_file, bool to_lb)
{
    int16_t out[1024], in[1024];
    uint32_t len[2] = { 0, 0 }, total = 0, off;
    int n;

    if (!(*reg(s, DAI_CONFIG) & CONFIG_TX_MIXER)) {
        mask &= 1;
    }
    for (n = 0; n < 2; n++) {
        if (mask & (1u << n)) {
            len[n] = buf_bytes(s, TX_SIZE(s, n));
            total = MAX(total, len[n]);
        }
    }
    to_file = to_file && s->tx_fp;
    to_lb = to_lb && lb_running(s);
    for (off = 0; off < total && (to_file || to_lb); off += sizeof(out)) {
        uint32_t c = MIN(total - off, sizeof(out)), i;

        memset(out, 0, sizeof(out));
        for (n = 0; n < 2; n++) {
            if (len[n] <= off) {
                continue;
            }
            memset(in, 0, sizeof(in));
            dma_memory_read(&address_space_memory, *reg(s, TX_CUR(s, n)) + off,
                            in, MIN(c, len[n] - off), MEMTXATTRS_UNSPECIFIED);
            for (i = 0; i < c / 2; i++) {
                int v = (int16_t)le16_to_cpu(out[i]) +
                        (int16_t)le16_to_cpu(in[i]);

                out[i] = cpu_to_le16(MIN(MAX(v, INT16_MIN), INT16_MAX));
            }
        }
        if (to_file && fwrite(out, 1, c, s->tx_fp) != c) {
            qemu_log_mask(LOG_UNIMP, "nvt-dai: tx-file write failed\n");
        }
        if (to_lb) {
            lb_push(s, (const uint8_t *)out, c);
        }
    }
    if (to_file) {
        fflush(s->tx_fp);
    }
}

/*
 * The playback stops before the end of its buffers: what the loopback was
 * given but was not played yet is taken back (the end of the FIFO).
 */
static void tx_cut(NvtDaiState *s, uint32_t old)
{
    /* what fed the FIFO: TX1 when it played, else TX2 (through the mixer) */
    int n = (old & CTRL_TX(0)) ? 0 : 1;
    int64_t left;
    uint64_t bytes;

    if (!timer_pending(s->tx_timer)) {
        return;
    }
    left = timer_expire_time_ns(s->tx_timer) -
           qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (left <= 0) {
        return;
    }
    bytes = muldiv64(left, tx_bps(s, n), NANOSECONDS_PER_SECOND) & ~1ull;
    s->lb_count -= MIN(bytes, s->lb_count);
}

/*
 * The longest RX buffer set up: every active channel completes on the same
 * tick, so the tick is as long as the longest of them (the vendor queues
 * the same size on every channel).  0 when there is none.
 */
static uint32_t rx_len(NvtDaiState *s, uint32_t mask)
{
    uint32_t len = 0;
    int k;

    if (rx_single(s, mask)) {
        return buf_bytes(s, DAI_RX_SIZE(0));
    }
    for (k = 0; k < DAI_RXM_CHANNELS; k++) {
        if (mask & (1u << k)) {
            len = MAX(len, buf_bytes(s, DAI_RXM_SIZE(k)));
        }
    }
    return len ? len : buf_bytes(s, DAI_RX_SIZE(0));
}

static bool rx_running(NvtDaiState *s)
{
    uint32_t ctrl = *reg(s, DAI_CTRL);

    return (ctrl & CTRL_RX_DMA) && (ctrl & CTRL_RX);
}

/* Start the RX clock: a running receiver with a buffer to fill. */
static void nvt_dai_rx_arm(NvtDaiState *s)
{
    uint32_t len = rx_len(s, rx_channels(s));

    if (rx_running(s) && len && !timer_pending(s->rx_timer)) {
        timer_mod(s->rx_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  buf_period_ns(len, rx_bps(s, rx_channels(s))));
    }
}

static void nvt_dai_rx_tick(void *opaque)
{
    NvtDaiState *s = opaque;
    uint32_t mask = rx_channels(s), len = rx_len(s, mask);
    int k;

    /* No buffer, no completion: a later one restarts the clock. */
    if (!rx_running(s) || !len) {
        return;
    }
    if (rx_single(s, mask)) {
        /* the single RX buffer (multi-channel 0, if any, is TX1's) */
        rx_fill(s, 0, *reg(s, DAI_RX_ADDR(0)), buf_bytes(s, DAI_RX_SIZE(0)),
                true);
    } else {
        for (k = 0; k < DAI_RXM_CHANNELS; k++) {
            if (mask & (1u << k)) {
                rx_fill(s, k, *reg(s, DAI_RXM_ADDR(k)),
                        buf_bytes(s, DAI_RXM_SIZE(k)), false);
            }
        }
    }
    *reg(s, DAI_STS0) |= STS0_RX_DONE;
    *reg(s, DAI_CH_STS_DONE) |= rx_bits(s, mask);
    nvt_dai_rx_load(s);
    nvt_dai_update_irq(s);
    timer_mod(s->rx_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              buf_period_ns(len, rx_bps(s, mask)));
}

/*
 * The TX tick's period: the longest buffer, in time, of the transmitters
 * that play (each at its own FMTCFG0 half); 0 when none does.
 */
static int64_t tx_period_ns(NvtDaiState *s)
{
    int64_t ns = 0;
    int n;

    for (n = 0; n < 2; n++) {
        if ((*reg(s, DAI_CTRL) & CTRL_TX(n)) &&
            (tx_channels(s) & (1u << n))) {
            ns = MAX(ns, buf_period_ns(buf_bytes(s, TX_SIZE(s, n)),
                                       tx_bps(s, n)));
        }
    }
    return ns;
}

static void nvt_dai_tx_tick(void *opaque)
{
    NvtDaiState *s = opaque;
    uint32_t mask = 0;
    int n;

    for (n = 0; n < 2; n++) {
        if ((*reg(s, DAI_CTRL) & CTRL_TX(n)) &&
            (tx_channels(s) & (1u << n))) {
            mask |= STS0_TX_DONE(n);
        }
    }
    if (!mask) {
        return;
    }
    *reg(s, DAI_STS0) |= mask;
    /* the buffers that were in use are the ones that finished */
    tx_output(s, mask, true, false);
    if (mask & STS0_TX_DONE(0)) {
        *reg(s, DAI_CH_STS_DONE) |= 1;
    }
    nvt_dai_tx_load(s);
    /* the next ones play from now on */
    tx_output(s, tx_playing(s), false, true);
    nvt_dai_update_irq(s);
    if (tx_period_ns(s)) {
        timer_mod(s->tx_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  tx_period_ns(s));
    }
}

/* Start the TX clock: a running transmitter with a buffer to play. */
static void nvt_dai_tx_arm(NvtDaiState *s)
{
    int64_t ns = tx_period_ns(s);

    if (ns && !timer_pending(s->tx_timer)) {
        /* the clock starts: the buffers in use play from now on */
        tx_output(s, tx_playing(s), false, true);
        timer_mod(s->tx_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ns);
    }
}

/* ---- TXLB ---- */

static bool lb_stereo(NvtDaiState *s)
{
    return !(*reg(s, DAI_FMT2) & FMT_DRAM_MONO);
}

/* a loopback buffer of len bytes lasts as long as the output it holds */
static int64_t lb_period_ns(NvtDaiState *s, uint32_t len)
{
    return buf_period_ns(len, (uint64_t)dai_fs(s) * 2 * (lb_stereo(s) ? 2 : 1));
}

/* Take the queued loopback buffer: the "in use" address follows, load. */
static void nvt_dai_lb_load(NvtDaiState *s)
{
    *reg(s, DAI_LB_CUR) = *reg(s, DAI_LB_ADDR);
    *reg(s, DAI_STS1) |= STS1_LB_LOAD;
}

static void nvt_dai_lb_arm(NvtDaiState *s)
{
    uint32_t len = buf_bytes(s, DAI_LB_SIZE);

    if (lb_running(s) && len && !timer_pending(s->lb_timer)) {
        timer_mod(s->lb_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  lb_period_ns(s, len));
    }
}

/* Fill a loopback buffer from the FIFO in FMTCFG2's layout; silence after. */
static void lb_fill(NvtDaiState *s, hwaddr addr, uint32_t len)
{
    uint8_t buf[4096], smp[2048];

    while (len) {
        uint32_t n = MIN(len, sizeof(buf)), got, i;

        memset(buf, 0, sizeof(buf));
        if (lb_stereo(s)) {
            got = lb_pop(s, smp, n / 2 & ~1u);
            for (i = 0; i + 1 < got; i += 2) {
                memcpy(buf + 2 * i, smp + i, 2);
                memcpy(buf + 2 * i + 2, smp + i, 2);
            }
        } else {
            lb_pop(s, buf, n & ~1u);
        }
        dma_memory_write(&address_space_memory, addr, buf, n,
                         MEMTXATTRS_UNSPECIFIED);
        addr += n;
        len -= n;
    }
}

static void nvt_dai_lb_tick(void *opaque)
{
    NvtDaiState *s = opaque;
    uint32_t len = buf_bytes(s, DAI_LB_SIZE);

    if (!lb_running(s) || !len) {
        return;
    }
    lb_fill(s, *reg(s, DAI_LB_CUR), len);
    *reg(s, DAI_STS1) |= STS1_LB_DONE;
    nvt_dai_lb_load(s);
    nvt_dai_update_irq(s);
    timer_mod(s->lb_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              lb_period_ns(s, len));
}

static void nvt_dai_ctrl(NvtDaiState *s, uint32_t old, uint32_t val)
{
    uint32_t rise = val & ~old;
    int n;

    /*
     * The receiver stops with its DMA: RX DMA (bit 6) going off takes RX
     * (bit 14) off too.  The vendor nvt_audio.ko's record stop, on the
     * DMA-done interrupt of a stopping session, writes only bit 6 off
     * (0x4041 -> 0x4001, then the same again); its next aud_record_rx
     * refuses while bit 14 reads 1 ("already record", -66), so on the chip
     * the bit drops by itself, or no second recording of a boot would run
     * (INFERRED; the register file kept it and every later recording got
     * nothing).  open_nvt_audio clears both bits itself.
     */
    if ((old & CTRL_RX_DMA) && !(val & CTRL_RX_DMA) && (val & CTRL_RX)) {
        val &= ~CTRL_RX;
        *reg(s, DAI_CTRL) = val;
    }

    /* channel 0's owner first: a write enabling RX and TX DMA together */
    if ((rise & CTRL_TX_DMA(0)) && !buf_bytes(s, DAI_TX_SIZE(0)) &&
        buf_bytes(s, DAI_RXM_SIZE(0))) {
        s->ch0_tx = true;               /* the vendor's TX1, see the header */
    }
    if (rise & CTRL_RX_DMA) {
        nvt_dai_rx_load(s);
    }
    for (n = 0; n < 2; n++) {
        if (rise & CTRL_TX_DMA(n)) {
            nvt_dai_tx_load(s);
        }
    }
    if (rise & CTRL_LB_DMA) {
        nvt_dai_lb_load(s);
    }
    if (old & ~val & CTRL_LB) {
        *reg(s, DAI_STS1) |= STS1_LB_STOP;
    }
    if (lb_running(s)) {
        nvt_dai_lb_arm(s);
    } else {
        timer_del(s->lb_timer);
        s->lb_head = s->lb_count = 0;
    }
    if (rx_running(s)) {
        nvt_dai_rx_arm(s);
    } else {
        timer_del(s->rx_timer);
    }
    if (val & (CTRL_TX(0) | CTRL_TX(1))) {
        nvt_dai_tx_arm(s);
    } else {
        tx_cut(s, old);
        timer_del(s->tx_timer);
    }
    nvt_dai_update_irq(s);
}

static uint64_t nvt_dai_read(void *opaque, hwaddr offset, unsigned size)
{
    NvtDaiState *s = opaque;

    offset &= ~3;
    if (offset == DAI_I2SCONFIG && (*reg(s, offset) & I2S_SLAVE)) {
        return *reg(s, offset) | I2S_RATIO_MATCH;
    }
    return *reg(s, offset);
}

static void nvt_dai_write(void *opaque, hwaddr offset, uint64_t value,
                          unsigned size)
{
    NvtDaiState *s = opaque;
    uint32_t val = value, old;

    offset &= ~3;
    old = *reg(s, offset);
    switch (offset) {
    case DAI_STS0:
    case DAI_STS1:
    case DAI_CH_STS_DONE:
    case DAI_CH_STS_LOAD:
    case DAI_CH_STS_C8:
        *reg(s, offset) = old & ~val;
        nvt_dai_update_irq(s);
        return;
    case DAI_TX_CUR(0):
    case DAI_TX_CUR(1):
    case DAI_RX_CUR(0):
    case DAI_RX_CUR(1):
    case DAI_LB_CUR:
        return;                             /* read-only */
    }
    *reg(s, offset) = val;
    switch (offset) {
    case DAI_CTRL:
        nvt_dai_ctrl(s, old, val);
        break;
    case DAI_TX_SIZE(0):
    case DAI_TX_SIZE(1):
        nvt_dai_tx_arm(s);
        break;
    case DAI_RXM_SIZE(0):
        nvt_dai_tx_arm(s);
        nvt_dai_rx_arm(s);
        break;
    case DAI_RX_SIZE(0):
    case DAI_RX_SIZE(1):
        nvt_dai_rx_arm(s);
        break;
    case DAI_LB_SIZE:
        nvt_dai_lb_arm(s);
        break;
    case DAI_INT_EN0:
    case DAI_INT_EN1:
    case DAI_CH_EN_DONE:
    case DAI_CH_EN_LOAD:
    case DAI_CH_EN_C8:
        nvt_dai_update_irq(s);
        break;
    default:
        if (offset >= DAI_RXM_SIZE(0) &&
            offset <= DAI_RXM_SIZE(DAI_RXM_CHANNELS - 1) &&
            (offset - DAI_RXM_SIZE(0)) % 0x20 == 0) {
            nvt_dai_rx_arm(s);
        }
        break;
    }
}

static const MemoryRegionOps nvt_dai_ops = {
    .read = nvt_dai_read,
    .write = nvt_dai_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void nvt_dai_reset(DeviceState *dev)
{
    NvtDaiState *s = NVT_DAI(dev);

    timer_del(s->rx_timer);
    timer_del(s->tx_timer);
    timer_del(s->lb_timer);
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->rx_phase, 0, sizeof(s->rx_phase));
    s->lb_head = s->lb_count = 0;
    s->ch0_tx = false;
    qemu_irq_lower(s->irq);
}

static void nvt_dai_init(Object *obj)
{
    NvtDaiState *s = NVT_DAI(obj);

    memory_region_init_io(&s->iomem, obj, &nvt_dai_ops, s, TYPE_NVT_DAI,
                          DAI_REGS_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    s->rx_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, nvt_dai_rx_tick, s);
    s->tx_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, nvt_dai_tx_tick, s);
    s->lb_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, nvt_dai_lb_tick, s);
}

static void nvt_dai_realize(DeviceState *dev, Error **errp)
{
    NvtDaiState *s = NVT_DAI(dev);

    if (s->tx_file && *s->tx_file) {
        s->tx_fp = fopen(s->tx_file, "wb");
        if (!s->tx_fp) {
            error_setg_errno(errp, errno, "nvt-dai: %s", s->tx_file);
        }
    }
}

static void nvt_dai_unrealize(DeviceState *dev)
{
    NvtDaiState *s = NVT_DAI(dev);

    if (s->tx_fp) {
        fclose(s->tx_fp);
        s->tx_fp = NULL;
    }
}

static const Property nvt_dai_properties[] = {
    DEFINE_PROP_UINT32("tone-hz", NvtDaiState, tone_hz, 0),
    DEFINE_PROP_STRING("tx-file", NvtDaiState, tx_file),
    DEFINE_PROP_LINK("cg", NvtDaiState, cg, TYPE_DEVICE, DeviceState *),
    DEFINE_PROP_UINT32("cg-dai", NvtDaiState, cg_dai, 0),
};

/*
 * The tone's phase, in a subsection sent only once a tone has been
 * written, so a stream from before tone-hz (version 1) still loads (its
 * phase then starts at 0) and one without a tone loads into such a QEMU.
 */
static bool nvt_dai_rx_phase_needed(void *opaque)
{
    NvtDaiState *s = opaque;
    int k;

    for (k = 0; k < DAI_RXM_CHANNELS; k++) {
        if (s->rx_phase[k]) {
            return true;
        }
    }
    return false;
}

static const VMStateDescription vmstate_nvt_dai_rx_phase = {
    .name = TYPE_NVT_DAI "/rx-phase",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = nvt_dai_rx_phase_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT64_ARRAY(rx_phase, NvtDaiState, DAI_RXM_CHANNELS),
        VMSTATE_END_OF_LIST()
    }
};

/*
 * The loopback's clock and the output on its way to it, in a subsection
 * sent only while it has either: a machine that never ran a loopback
 * writes the version 1 layout, and a stream from before TXLB loads.
 */
static bool nvt_dai_txlb_needed(void *opaque)
{
    NvtDaiState *s = opaque;

    return timer_pending(s->lb_timer) || s->lb_count;
}

static int nvt_dai_txlb_post_load(void *opaque, int version_id)
{
    NvtDaiState *s = opaque;

    return s->lb_head < DAI_LB_FIFO && s->lb_count <= DAI_LB_FIFO ?
           0 : -EINVAL;
}

static const VMStateDescription vmstate_nvt_dai_txlb = {
    .name = TYPE_NVT_DAI "/txlb",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = nvt_dai_txlb_needed,
    .post_load = nvt_dai_txlb_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(lb_timer, NvtDaiState),
        VMSTATE_UINT32(lb_head, NvtDaiState),
        VMSTATE_UINT32(lb_count, NvtDaiState),
        VMSTATE_UINT8_ARRAY(lb_fifo, NvtDaiState, DAI_LB_FIFO),
        VMSTATE_END_OF_LIST()
    }
};

/* multi-channel 0 as TX1, in a subsection sent only once it is */
static bool nvt_dai_ch0_tx_needed(void *opaque)
{
    return ((NvtDaiState *)opaque)->ch0_tx;
}

static const VMStateDescription vmstate_nvt_dai_ch0_tx = {
    .name = TYPE_NVT_DAI "/ch0-tx",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = nvt_dai_ch0_tx_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(ch0_tx, NvtDaiState),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_nvt_dai = {
    .name = TYPE_NVT_DAI,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NvtDaiState, DAI_REGS_SIZE / 4),
        VMSTATE_TIMER_PTR(rx_timer, NvtDaiState),
        VMSTATE_TIMER_PTR(tx_timer, NvtDaiState),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_nvt_dai_rx_phase,
        &vmstate_nvt_dai_txlb,
        &vmstate_nvt_dai_ch0_tx,
        NULL
    }
};

static void nvt_dai_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, nvt_dai_reset);
    dc->realize = nvt_dai_realize;
    dc->unrealize = nvt_dai_unrealize;
    device_class_set_props(dc, nvt_dai_properties);
    dc->vmsd = &vmstate_nvt_dai;
}

static const TypeInfo nvt_dai_info = {
    .name           = TYPE_NVT_DAI,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(NvtDaiState),
    .instance_init  = nvt_dai_init,
    .class_init     = nvt_dai_class_init,
};

static void nvt_dai_register_types(void)
{
    type_register_static(&nvt_dai_info);
}

type_init(nvt_dai_register_types)
