/*
 * Realtek RTS3903 audio (0x18500000): the DMA between memory and the codec
 * or I2S, their registers, and a tone at the microphone.
 *
 *   0x08-0x14 capture buffer: start, length, read and write pointer
 *   0x18-0x24 playback, the same
 *   0x28  bit 0 playback runs, bit 1 capture does
 *   0x30  bit 0 capture from I2S, 4:2 capture channels (2 and up: one),
 *         6:5 playback's (2 and up: one), 12:11 playback to (1: I2S)
 *   0x38 / 0x3c  capture's frames since its last interrupt; bit 20 enables
 *         the interrupt, every 19:0 frames
 *   0x44 / 0x48  playback's
 *   0x4c / 0x50  interrupt enable; flags, write 1 to clear: bit 0 capture,
 *         bit 4 playback
 *   0x68  I2S: 31:28 the rate      0x98  codec: 26:23 capture's rate, 19:16
 *         playback's
 *
 * A sample takes a 32-bit word in memory whatever its width, its top bit at
 * bit 24.  Playback runs on whatever the write pointer says, since ALSA
 * drains a stream by waiting for the read pointer to pass the last sample.
 * It is heard when the machine has an audiodev.  The codec's analogue side
 * is storage.  Contract: the vendor kernel's sound/soc/rlx, GPL.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <math.h>
#include "qemu/audio.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "system/address-spaces.h"
#include "system/dma.h"

#define TYPE_RTS_AUDIO "rts-audio"
OBJECT_DECLARE_SIMPLE_TYPE(RtsAudioState, RTS_AUDIO)

#define AUDIO_SIZE      0x1000
#define AUDIO_REGS      0x120
#define R_START(c)      (0x08 + 0x10 * (c))
#define R_LEN(c)        (0x0c + 0x10 * (c))
#define R_PTR(c)        ((c) == CAPTURE ? 0x14 : 0x20)
#define R_RUN           0x28
#define R_FLUSH         0x2c
#define R_CTL           0x30
#define R_COUNT(c)      (0x38 + 0x0c * (c))
#define R_PERIOD(c)     (0x3c + 0x0c * (c))
#define   PERIOD_EN     (1u << 20)
#define R_INT_EN        0x4c
#define R_INT_FLAG      0x50
#define R_I2S           0x68
#define R_CODEC_RATE    0x98

#define TICK_NS         (5 * SCALE_MS)
#define RING            16384

enum { CAPTURE, PLAYBACK };

struct RtsAudioState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *timer;
    uint32_t regs[AUDIO_REGS / 4];
    int64_t last[2];        /* up to when each direction has run */
    uint32_t phase;
    uint32_t tone_hz;
    AudioBackend *audio_be;
    SWVoiceOut *vout;
    int vout_rate;
    int16_t ring[RING];     /* stereo, on its way to the host */
    uint32_t head, fill;
};

static void rts_audio_update_irq(RtsAudioState *s)
{
    qemu_set_irq(s->irq, s->regs[R_INT_FLAG / 4] & s->regs[R_INT_EN / 4]);
}

static bool rts_audio_running(RtsAudioState *s, int dir)
{
    return s->regs[R_RUN / 4] & (dir == PLAYBACK ? 1 : 2);
}

static int rts_audio_rate(RtsAudioState *s, int dir)
{
    static const int codec[16] = {
        48000, 96000, 192000, 32000, 24000, 16000, 12000, 8000,
        44100, 88200, 176400, 48000, 22050, 48000, 11025, 48000,
    };
    static const int i2s[16] = {
        8000, 16000, 32000, 12000, 24000, 48000, 96000, 192000,
        11025, 22050, 44100, 88200, 176400, 48000, 48000, 48000,
    };
    uint32_t ctl = s->regs[R_CTL / 4], rate = s->regs[R_CODEC_RATE / 4];

    if (dir == CAPTURE ? ctl & 1 : extract32(ctl, 11, 2) == 1) {
        return i2s[s->regs[R_I2S / 4] >> 28];
    }
    return codec[extract32(rate, dir == CAPTURE ? 23 : 16, 4)];
}

static int rts_audio_channels(RtsAudioState *s, int dir)
{
    uint32_t ctl = s->regs[R_CTL / 4];

    return (dir == CAPTURE ? extract32(ctl, 2, 3) : extract32(ctl, 5, 2)) >= 2
           ? 1 : 2;
}

static void rts_audio_heard(RtsAudioState *s, const int32_t *frame, int ch)
{
    int i;

    if (!s->vout || s->fill + 2 > RING) {
        return;
    }
    for (i = 0; i < 2; i++) {
        s->ring[(s->head + s->fill++) % RING] = frame[i % ch] >> 9;
    }
}

static void rts_audio_run(RtsAudioState *s, int dir)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    const int rate = rts_audio_rate(s, dir), ch = rts_audio_channels(s, dir);
    const uint32_t start = s->regs[R_START(dir) / 4];
    const uint32_t len = s->regs[R_LEN(dir) / 4] & ~(4u * ch - 1);
    const uint32_t period = s->regs[R_PERIOD(dir) / 4];
    uint32_t *count = &s->regs[R_COUNT(dir) / 4];
    uint32_t at = s->regs[R_PTR(dir) / 4] - start;
    int64_t n = muldiv64(now - s->last[dir], rate, NANOSECONDS_PER_SECOND);
    int32_t frame[2];
    int i;

    if (!len || n <= 0) {
        return;
    }
    s->last[dir] += muldiv64(n, NANOSECONDS_PER_SECOND, rate);
    n = MIN(n, rate / 4);
    if (at >= len) {
        at = 0;
    }
    while (n--) {
        if (dir == CAPTURE) {
            int v = lrint(sin(s->phase * 2 * M_PI / rate) * 4096);

            s->phase = (s->phase + s->tone_hz) % rate;
            for (i = 0; i < ch; i++) {
                frame[i] = cpu_to_le32((uint32_t)(v * 512));
            }
            dma_memory_write(&address_space_memory, start + at, frame, 4 * ch,
                             MEMTXATTRS_UNSPECIFIED);
        } else if (s->vout) {
            dma_memory_read(&address_space_memory, start + at, frame, 4 * ch,
                            MEMTXATTRS_UNSPECIFIED);
            for (i = 0; i < ch; i++) {
                frame[i] = sextract32(le32_to_cpu(frame[i]), 0, 25);
            }
            rts_audio_heard(s, frame, ch);
        }
        at = (at + 4 * ch) % len;
        if ((period & PERIOD_EN) && (period & (PERIOD_EN - 1)) &&
            ++*count >= (period & (PERIOD_EN - 1))) {
            *count = 0;
            s->regs[R_INT_FLAG / 4] |= dir == CAPTURE ? 1u << 0 : 1u << 4;
        }
    }
    s->regs[R_PTR(dir) / 4] = start + at;
}

static void rts_audio_advance(RtsAudioState *s)
{
    int dir;

    for (dir = CAPTURE; dir <= PLAYBACK; dir++) {
        if (rts_audio_running(s, dir)) {
            rts_audio_run(s, dir);
        }
    }
    rts_audio_update_irq(s);
}

static void rts_audio_tick(void *opaque)
{
    RtsAudioState *s = opaque;

    rts_audio_advance(s);
    if (s->regs[R_RUN / 4] & 3) {
        timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + TICK_NS);
    }
}

static void rts_audio_out_cb(void *opaque, int avail)
{
    RtsAudioState *s = opaque;

    while (avail >= 4 && s->fill) {
        uint32_t n = MIN(MIN((uint32_t)avail / 2, s->fill), RING - s->head);
        size_t done = AUD_write(s->vout, s->ring + s->head, n * 2) / 2;

        if (!done) {
            break;
        }
        s->head = (s->head + done) % RING;
        s->fill -= done;
        avail -= done * 2;
    }
}

static void rts_audio_voice(RtsAudioState *s)
{
    const bool on = rts_audio_running(s, PLAYBACK);
    struct audsettings as = {
        .freq = rts_audio_rate(s, PLAYBACK), .nchannels = 2,
        .fmt = AUDIO_FORMAT_S16, .endianness = HOST_BIG_ENDIAN,
    };

    if (!s->audio_be) {
        return;
    }
    if (on && (!s->vout || s->vout_rate != as.freq)) {
        s->vout = AUD_open_out(s->audio_be, s->vout, "rts-audio.out", s,
                               rts_audio_out_cb, &as);
        s->vout_rate = as.freq;
    }
    if (s->vout) {
        AUD_set_active_out(s->vout, on);
    }
}

static uint64_t rts_audio_read(void *opaque, hwaddr off, unsigned size)
{
    RtsAudioState *s = opaque;

    if (off == R_PTR(CAPTURE) || off == R_PTR(PLAYBACK) ||
        off == R_INT_FLAG) {
        rts_audio_advance(s);
    }
    return off < AUDIO_REGS ? s->regs[off / 4] : 0;
}

static void rts_audio_write(void *opaque, hwaddr off, uint64_t val,
                            unsigned size)
{
    RtsAudioState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint32_t old;

    if (off >= AUDIO_REGS) {
        return;
    }
    switch (off) {
    case R_RUN:
        rts_audio_advance(s);
        old = s->regs[off / 4];
        s->regs[off / 4] = val;
        if (val & ~old & 2) {
            s->last[CAPTURE] = now;
        }
        if (val & ~old & 1) {
            s->last[PLAYBACK] = now;
        }
        rts_audio_voice(s);
        if (val & 3) {
            timer_mod(s->timer, now + TICK_NS);
        } else {
            timer_del(s->timer);
        }
        return;
    case R_FLUSH:
        return;                         /* self-clearing */
    case R_INT_FLAG:
        s->regs[off / 4] &= ~val;
        break;
    default:
        s->regs[off / 4] = val;
        break;
    }
    rts_audio_update_irq(s);
}

static const MemoryRegionOps rts_audio_ops = {
    .read = rts_audio_read,
    .write = rts_audio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void rts_audio_reset(DeviceState *dev)
{
    RtsAudioState *s = RTS_AUDIO(dev);

    timer_del(s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    s->phase = s->head = s->fill = 0;
    rts_audio_voice(s);
    rts_audio_update_irq(s);
}

static void rts_audio_realize(DeviceState *dev, Error **errp)
{
    RtsAudioState *s = RTS_AUDIO(dev);

    if (s->audio_be && !AUD_backend_check(&s->audio_be, errp)) {
        return;
    }
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rts_audio_tick, s);
    memory_region_init_io(&s->iomem, OBJECT(s), &rts_audio_ops, s,
                          TYPE_RTS_AUDIO, AUDIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq);
}

static const Property rts_audio_props[] = {
    DEFINE_AUDIO_PROPERTIES(RtsAudioState, audio_be),
    DEFINE_PROP_UINT32("tone-hz", RtsAudioState, tone_hz, 1000),
};

static void rts_audio_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rts_audio_realize;
    dc->desc = "Realtek RTS3903 audio DMA, I2S and codec";
    device_class_set_legacy_reset(dc, rts_audio_reset);
    device_class_set_props(dc, rts_audio_props);
}

static const TypeInfo rts_audio_info = {
    .name = TYPE_RTS_AUDIO,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RtsAudioState),
    .class_init = rts_audio_class_init,
};

static void rts_audio_register(void)
{
    type_register_static(&rts_audio_info);
}

type_init(rts_audio_register)
