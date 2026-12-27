/*
 * Molchip I2S (0x19700000, one a megabyte), as the vendor's i2s.ko
 * programs it:
 *
 *   0x00  the FIFO, for the DMA controller (hw/dma/mc-dma64.c)
 *   0x08  bit 3 slave, [7:6] 1 receive, 2 transmit; bit 14 runs a master
 *   0x0C  bits 15, 14 run a slave's receiver, transmitter
 *   0x50, 0x58 and 0x5C  N, and D's low 16 bits and the rest: a master's
 *         bit clock is "mclk" * N / 2D (0x04 has it as a whole divider)
 *   0x60  [15:0] half the bits in a frame
 * and FIFO thresholds, which do nothing here.
 *
 * The bytes move at the rate the registers give; a slave's is the other
 * end's, "slave-rate".  Samples have 16 bits, or "sample-bits".  What is
 * played goes to "audiodev", and to WAV files, "out-wav" with "-i2sN.wav"
 * after it; what is recorded is a sine of "tone-hz", a quarter of full
 * scale, on every channel (0: silence).
 *
 * The request lines are up while the time gone by is worth more bytes than
 * have moved.  A guest that comes late loses what is over LATE_MAX.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <math.h>
#include "qemu/audio.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qapi/error.h"
#include "qom/object.h"

#define TYPE_MC_I2S "mc-i2s"
OBJECT_DECLARE_SIMPLE_TYPE(McI2sState, MC_I2S)

#define REGS_SIZE       0x1000
#define NREGS           (0x100 / 4)

#define R_FIFO          0x00
#define R_CTRL          0x08
#define R_RUN           0x0C
#define R_CLK_N         0x50
#define R_CLK_D         0x58
#define R_CLK_D_HIGH    0x5C
#define R_FRAME         0x60

#define CTRL_SLAVE      (1u << 3)
#define CTRL_MODE(v)    extract32(v, 6, 2)
#define MODE_RX         1
#define MODE_TX         2
#define CTRL_RUN        (1u << 14)
#define RUN_RX          (1u << 15)
#define RUN_TX          (1u << 14)

#define TICK_NS         (2 * SCALE_MS)
#define LATE_MAX        (NANOSECONDS_PER_SECOND / 10)
#define RING            65536           /* bytes for the backend */

struct McI2sState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq req[2];                    /* receive, transmit */
    QEMUTimer timer;
    uint32_t regs[NREGS];
    int64_t last_ns;
    int64_t credit;                     /* bytes due */
    uint64_t owed;                      /* and the part of one, in ns */
    uint64_t pos;                       /* bytes since the start */

    uint32_t mclk, slave_rate, tone_hz;
    uint8_t sample_bits;
    uint32_t index;

    char *out_wav;
    FILE *wav;
    uint32_t wav_bytes, wav_rate, wav_ch;

    AudioBackend *audio_be;             /* "audiodev" */
    SWVoiceOut *vout;
    uint32_t vout_rate, vout_ch;
    uint8_t ring[RING];
    uint32_t head, count;
};

#define REG(s, off) ((s)->regs[(off) / 4])

static bool mc_i2s_running(McI2sState *s)
{
    const uint32_t ctrl = REG(s, R_CTRL), run = REG(s, R_RUN);

    if (!(ctrl & CTRL_SLAVE)) {
        return (ctrl & CTRL_RUN) && CTRL_MODE(ctrl);
    }
    return CTRL_MODE(ctrl) == MODE_RX ? !!(run & RUN_RX) :
           CTRL_MODE(ctrl) == MODE_TX ? !!(run & RUN_TX) : false;
}

static uint32_t mc_i2s_frame(McI2sState *s)
{
    return MAX((REG(s, R_FRAME) & 0xFFFF) * 2, s->sample_bits) / 8;
}

static uint32_t mc_i2s_rate(McI2sState *s)
{
    static const uint32_t usual[] = {
        8000, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000, 96000,
    };
    const uint32_t div = REG(s, R_CLK_D_HIGH) << 16 | (uint16_t)REG(s, R_CLK_D);
    uint32_t rate;

    if (REG(s, R_CTRL) & CTRL_SLAVE) {
        return s->slave_rate;
    }
    rate = (uint64_t)s->mclk * REG(s, R_CLK_N) / 2 / MAX(div, 1) /
           (mc_i2s_frame(s) * 8);
    /* the driver rounds D */
    for (int i = 0; i < ARRAY_SIZE(usual); i++) {
        if (abs((int)rate - (int)usual[i]) <= usual[i] / 200) {
            return usual[i];
        }
    }
    return MIN(rate, 192000);
}

/* ---- where the sound goes -------------------------------------------- */

static void mc_i2s_wav_header(McI2sState *s)
{
    const uint32_t align = s->wav_ch * s->sample_bits / 8;
    uint8_t h[44];

    memcpy(h, "RIFF", 4);
    stl_le_p(h + 4, 36 + s->wav_bytes);
    memcpy(h + 8, "WAVEfmt ", 8);
    stl_le_p(h + 16, 16);
    stw_le_p(h + 20, 1);
    stw_le_p(h + 22, s->wav_ch);
    stl_le_p(h + 24, s->wav_rate);
    stl_le_p(h + 28, s->wav_rate * align);
    stw_le_p(h + 32, align);
    stw_le_p(h + 34, s->sample_bits);
    memcpy(h + 36, "data", 4);
    stl_le_p(h + 40, s->wav_bytes);
    if (fseek(s->wav, 0, SEEK_SET) == 0) {
        fwrite(h, 1, sizeof(h), s->wav);
    }
    fseek(s->wav, 0, SEEK_END);
    fflush(s->wav);
}

/* The first samples settle the file's format. */
static void mc_i2s_wav(McI2sState *s, const uint8_t *buf, unsigned len)
{
    if (!s->out_wav || !*s->out_wav) {
        return;
    }
    if (!s->wav) {
        g_autofree char *name = g_strdup_printf("%s-i2s%u.wav", s->out_wav,
                                                s->index);

        s->wav = fopen(name, "wb");
        if (!s->wav) {
            warn_report("mc-i2s: %s: %s", name, strerror(errno));
            g_clear_pointer(&s->out_wav, g_free);
            return;
        }
        s->wav_rate = mc_i2s_rate(s);
        s->wav_ch = mc_i2s_frame(s) * 8 / s->sample_bits;
        mc_i2s_wav_header(s);
    }
    if (fwrite(buf, 1, len, s->wav) == len) {
        s->wav_bytes += len;
    }
}

static void mc_i2s_out_cb(void *opaque, int avail)
{
    McI2sState *s = opaque;

    while (avail > 0 && s->count) {
        size_t n = MIN(MIN(s->count, RING - s->head), (uint32_t)avail);

        n = AUD_write(s->vout, s->ring + s->head, n);
        if (!n) {
            break;
        }
        s->head = (s->head + n) % RING;
        s->count -= n;
        avail -= n;
    }
}

static void mc_i2s_voice(McI2sState *s, bool on)
{
    struct audsettings as = {
        .freq = mc_i2s_rate(s),
        .nchannels = mc_i2s_frame(s) * 8 / s->sample_bits,
        .fmt = s->sample_bits == 32 ? AUDIO_FORMAT_S32 : AUDIO_FORMAT_S16,
        .endianness = 0,
    };

    if (!s->audio_be) {
        return;
    }
    on = on && CTRL_MODE(REG(s, R_CTRL)) == MODE_TX && as.freq > 0;
    if (on && (s->vout_rate != as.freq || s->vout_ch != as.nchannels)) {
        if (s->vout) {
            AUD_close_out(s->audio_be, s->vout);
        }
        s->vout = AUD_open_out(s->audio_be, NULL, "mc-i2s.out", s,
                               mc_i2s_out_cb, &as);
        s->vout_rate = as.freq;
        s->vout_ch = as.nchannels;
        s->head = s->count = 0;
    }
    if (s->vout) {
        AUD_set_active_out(s->vout, on);
    }
}

/* ---- the FIFO -------------------------------------------------------- */

static void mc_i2s_update_req(McI2sState *s)
{
    const unsigned mode = CTRL_MODE(REG(s, R_CTRL));
    const bool due = mc_i2s_running(s) && s->credit > 0;

    /* the DMA controller moves the data from within these */
    qemu_set_irq(s->req[0], due && mode == MODE_RX);
    qemu_set_irq(s->req[1], due && mode == MODE_TX);
}

static void mc_i2s_moved(McI2sState *s, unsigned size)
{
    s->pos += size;
    s->credit -= size;
    if (s->credit <= 0) {
        mc_i2s_update_req(s);
    }
}

static void mc_i2s_put(McI2sState *s, uint32_t val, unsigned size)
{
    uint8_t b[4];

    stl_le_p(b, val);
    mc_i2s_wav(s, b, size);
    for (unsigned i = 0; s->vout && i < size && s->count < RING; i++) {
        s->ring[(s->head + s->count++) % RING] = b[i];
    }
    mc_i2s_moved(s, size);
}

static uint32_t mc_i2s_get(McI2sState *s, unsigned size)
{
    const uint32_t frame = mc_i2s_frame(s), rate = MAX(mc_i2s_rate(s), 1);
    const unsigned bytes = s->sample_bits / 8;
    uint32_t val = 0;

    for (unsigned i = 0; s->tone_hz && i < size; i++) {
        const uint64_t at = s->pos + i;
        const uint64_t phase = at / frame * s->tone_hz % rate;
        const int32_t v = 0x20000000 * sin(2 * M_PI * phase / rate);

        val |= (uint32_t)extract32(v, 32 - 8 * (bytes - at % bytes), 8)
               << (8 * i);
    }
    mc_i2s_moved(s, size);
    return val;
}

static void mc_i2s_tick(void *opaque)
{
    McI2sState *s = opaque;
    const int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    const uint64_t bps = (uint64_t)mc_i2s_rate(s) * mc_i2s_frame(s);

    if (!mc_i2s_running(s)) {
        return;
    }
    s->owed += MIN(now - s->last_ns, LATE_MAX) * bps;
    s->last_ns = now;
    s->credit = MIN(s->credit + (int64_t)(s->owed / NANOSECONDS_PER_SECOND),
                    (int64_t)(bps / (NANOSECONDS_PER_SECOND / LATE_MAX)));
    s->owed %= NANOSECONDS_PER_SECOND;
    timer_mod(&s->timer, now + TICK_NS);
    mc_i2s_update_req(s);
}

static void mc_i2s_start_stop(McI2sState *s, bool was)
{
    const bool on = mc_i2s_running(s);

    if (on == was) {
        return;
    }
    s->credit = 0;
    s->owed = 0;
    s->pos = 0;
    s->last_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    mc_i2s_voice(s, on);
    if (on) {
        timer_mod(&s->timer, s->last_ns + TICK_NS);
    } else {
        timer_del(&s->timer);
        if (s->wav) {
            mc_i2s_wav_header(s);
        }
    }
    mc_i2s_update_req(s);
}

static uint64_t mc_i2s_read(void *opaque, hwaddr off, unsigned size)
{
    McI2sState *s = opaque;

    if (off == R_FIFO) {
        return mc_i2s_get(s, size);
    }
    return off / 4 < NREGS ? REG(s, off) : 0;
}

static void mc_i2s_write(void *opaque, hwaddr off, uint64_t val,
                         unsigned size)
{
    McI2sState *s = opaque;
    const bool was = mc_i2s_running(s);

    if (off == R_FIFO) {
        mc_i2s_put(s, val, size);
        return;
    }
    if (off / 4 >= NREGS || size != 4) {
        qemu_log_mask(LOG_GUEST_ERROR, "mc-i2s: write +0x%" HWADDR_PRIx
                      " size %u\n", off, size);
        return;
    }
    REG(s, off) = val;
    mc_i2s_start_stop(s, was);
}

static const MemoryRegionOps mc_i2s_ops = {
    .read = mc_i2s_read,
    .write = mc_i2s_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void mc_i2s_reset(DeviceState *dev)
{
    McI2sState *s = MC_I2S(dev);
    const bool was = mc_i2s_running(s);

    memset(s->regs, 0, sizeof(s->regs));
    mc_i2s_start_stop(s, was);
}

static void mc_i2s_realize(DeviceState *dev, Error **errp)
{
    McI2sState *s = MC_I2S(dev);

    if (s->sample_bits != 16 && s->sample_bits != 32) {
        error_setg(errp, "mc-i2s: sample-bits is 16 or 32");
        return;
    }
    if (s->audio_be && !AUD_backend_check(&s->audio_be, errp)) {
        return;
    }
}

static void mc_i2s_unrealize(DeviceState *dev)
{
    McI2sState *s = MC_I2S(dev);

    timer_del(&s->timer);
    if (s->wav) {
        mc_i2s_wav_header(s);
        fclose(s->wav);
        s->wav = NULL;
    }
}

static void mc_i2s_init(Object *obj)
{
    McI2sState *s = MC_I2S(obj);

    memory_region_init_io(&s->iomem, obj, &mc_i2s_ops, s, TYPE_MC_I2S,
                          REGS_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    qdev_init_gpio_out_named(DEVICE(obj), s->req, "req", 2);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, mc_i2s_tick, s);
}

static int mc_i2s_post_load(void *opaque, int version_id)
{
    McI2sState *s = opaque;

    mc_i2s_voice(s, mc_i2s_running(s));
    return 0;
}

static const VMStateDescription vmstate_mc_i2s = {
    .name = TYPE_MC_I2S,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = mc_i2s_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, McI2sState, NREGS),
        VMSTATE_INT64(last_ns, McI2sState),
        VMSTATE_INT64(credit, McI2sState),
        VMSTATE_UINT64(owed, McI2sState),
        VMSTATE_UINT64(pos, McI2sState),
        VMSTATE_TIMER(timer, McI2sState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property mc_i2s_properties[] = {
    DEFINE_PROP_UINT32("mclk", McI2sState, mclk, 24000000),
    DEFINE_PROP_UINT32("slave-rate", McI2sState, slave_rate, 8000),
    DEFINE_PROP_UINT32("tone-hz", McI2sState, tone_hz, 440),
    DEFINE_PROP_UINT8("sample-bits", McI2sState, sample_bits, 16),
    DEFINE_PROP_STRING("out-wav", McI2sState, out_wav),
    DEFINE_PROP_UINT32("index", McI2sState, index, 0),
    DEFINE_AUDIO_PROPERTIES(McI2sState, audio_be),
};

static void mc_i2s_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->vmsd = &vmstate_mc_i2s;
    dc->realize = mc_i2s_realize;
    dc->unrealize = mc_i2s_unrealize;
    device_class_set_legacy_reset(dc, mc_i2s_reset);
    device_class_set_props(dc, mc_i2s_properties);
}

static const TypeInfo mc_i2s_info = {
    .name = TYPE_MC_I2S,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(McI2sState),
    .instance_init = mc_i2s_init,
    .class_init = mc_i2s_class_init,
};

static void mc_i2s_register_types(void)
{
    type_register_static(&mc_i2s_info);
}

type_init(mc_i2s_register_types)
