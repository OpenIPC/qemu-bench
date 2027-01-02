/*
 * Anyka AK39xx codec: the DAC and the ADC2 behind the L2 common buffers,
 * as OpenIPC's kernel drives them (sound/arm/ak39_codec.c under ak_pcm.c,
 * the "ADDA" ALSA card).  OpenIPC/majestic#418.
 *
 * The block's own registers are few (0x20110000):
 *
 *   +0x0000 DAC_CONFIG    bit 0 CTRL_EN, 1 L2_EN, 2 MUTE, 3 ARM_INT,
 *                         4 FORMAT
 *   +0x0004 I2S_CONFIG    +0x0008 CPU_DATA
 *   +0x8000 ADC2_CONFIG   bit 0 CTRL_EN, 1 L2_EN, 2 HOST_RD_INT_EN,
 *                         3 CH_POLARITY, 4 I2S_EN, 11:8 word length
 *   +0x8004 ADC2_DATA
 *
 * Everything that decides the rate is in the system controller, which this
 * model reads (ak_sysctrl_reg()):
 *
 *   0x08  ASIC PLL: 12 MHz * m / (n * 2^od), m 7:0, n 11:8, od 13:12
 *   0x0C  DAC: clock enable bit 28, integer divider 11:4
 *   0x10  ADC2: clock enable bit 8, divider 7:0
 *   0x70  DAC oversampling, 2:0 indexing {256,272,264,248,240,136,128,120}
 *
 *   DAC rate = PLL / (div + 1) / OSR      ADC rate = PLL / (div + 1) / 256
 *
 * (400 MHz and the driver's dividers give 7992 Hz and 8012 Hz for 8 kHz.)
 *
 * The AK3918AV100 ("clk-v2", its vendor ak_pcm.ko on "anyka,ak3918av100-
 * adc-dac") has the same block at the same address: DAC_CONFIG and
 * ADC2_CONFIG with these bits, the microphone gain in ANALOG_CTRL2 17:15,
 * the DAC and ADC on L2 buffers in the same BUFASSIGN fields (the kernel's
 * ak_l2_dual.c numbers them 5 and 6).  Only its clocks are another tree's,
 * the kernel's ak3918av100_factor_clk.c, from PLL3 rather than the ASIC PLL:
 *
 *   0x14  PLL3: 24 MHz * (nf + 1) / (nr + 1) / (od + 1), nf 12:0, nr 18:13,
 *         od 22:19 (348.16 MHz for every audio rate)
 *   0x0C  SD DAC: clock enable bit 28, divider 27:20
 *   0x10  SD ADC: clock enable bit 8, divider 7:0
 *   0x70  DAC oversampling 2:0 (the table above); bit 31 the ADC's, 256 set,
 *         512 clear
 *
 *   DAC rate = PLL3 / (div + 1) / OSR      ADC rate = PLL3 / (div + 1) / OSR
 *
 * which is the rate the kernel's sdadc_get_clk() / sddac_get_clk() report
 * (its 48 kHz is 348.16 MHz / 28 / 256, 48571 Hz).
 *
 * Data moves through the common buffer the driver assigned the device
 * (BUFASSIGN: DAC 9, ADC 14), a 64-byte block at a time, at the rate:
 *
 *  - The DAC runs while DAC_CONFIG has L2_EN and its clock is on.  It does
 *    not gate on CTRL_EN, because ak39_codec.c sets and clears that bit at
 *    the system controller's offset 0 instead of here.  It drains one block
 *    of 16 stereo S16 frames every 16 / rate seconds, and appends it to
 *    "dac-sink" (raw s16le stereo) when that is set.  An empty buffer is an
 *    underrun: nothing is written, and the time goes on.
 *  - The ADC runs while ADC2_CONFIG has CTRL_EN and L2_EN and its clock is
 *    on.  It fills one block of 32 mono S16 samples every 32 / rate
 *    seconds from "adc-source" (raw s16le mono, looped) or, without one, a
 *    sine of "tone-hz" (1000 by default, 0 for silence) at half scale.  A
 *    full buffer drops the block, as an overrun does.
 *
 * Every block moved kicks the L2 engine, whose transfer completes when the
 * last of its eight blocks has gone, and raises the buffer's interrupt:
 * one per 512-byte ALSA period.
 *
 * What the ADC hears goes through the microphone gain the kernel's "Mic
 * Capture Volume" sets, 3.4 dB a step with 7 at the level given, and gets the
 * ADC's DC offset, "adc-dc" at gain 7 (-630, a V3089-V2's), scaled with it.
 *
 * Not modelled: line-in, routes, the headphone gain (the DAC sink is the
 * digital samples), mute, U8 samples, and the CPU data path.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <math.h>
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/sysbus.h"
#include "hw/qdev-properties.h"
#include "hw/misc/ak-l2.h"
#include "hw/misc/ak-sysctrl.h"
#include "migration/vmstate.h"
#include "system/runstate.h"
#include "qom/object.h"

#define TYPE_AK_ADDA "ak-adda"
OBJECT_DECLARE_SIMPLE_TYPE(AkAddaState, AK_ADDA)

#define AK_ADDA_SIZE        0x10000
#define R_DAC_CONFIG        0x0000
#define R_ADC_CONFIG        0x8000
#define CFG_CTRL_EN         (1u << 0)
#define CFG_L2_EN           (1u << 1)

#define SYS_ASIC_PLL        0x08
#define SYS_DAC_CLK         0x0C
#define SYS_ADC_CLK         0x10
#define SYS_DAC_OSR         0x70
#define SYS_PLL3            0x14        /* clk-v2 */
#define ADC_OSR_256         (1u << 31)  /* clk-v2: 0x70 */
#define SYS_ANALOG_CTRL2    0xA0        /* ANALOG_CTRL_REG2 */
#define MIC_GAIN(v)         (((v) >> 15) & 7)
#define DAC_CLK_EN          (1u << 28)
#define ADC2_CLK_EN         (1u << 8)

/* a block: 16 stereo or 32 mono S16 frames */
#define DAC_FRAMES          (AK_L2_BLOCK / 4)
#define ADC_FRAMES          (AK_L2_BLOCK / 2)
/* while a side is enabled but its clock is not yet on */
#define IDLE_POLL_NS        (1 * 1000 * 1000)

struct AkAddaState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    QEMUTimer *dac_timer, *adc_timer;
    uint32_t dac_cfg, i2s_cfg, adc_cfg;

    AkL2State *l2;
    DeviceState *sysctrl;

    char *dac_sink;
    FILE *sink_f;
    char *adc_source;
    FILE *src_f;
    uint32_t tone_hz;
    uint32_t phase;             /* of the tone: 2^32 is one turn */
    int32_t adc_dc;             /* the ADC's offset at MIC_GAIN 7 */
    bool clk_v2;                /* the AV100's clock tree (above) */
};

static double ak_adda_pll(AkAddaState *s)
{
    uint32_t v;

    if (s->clk_v2) {
        v = ak_sysctrl_reg(s->sysctrl, SYS_PLL3);
        return 24e6 * ((v & 0x1FFF) + 1) / (((v >> 13) & 0x3F) + 1) /
               (((v >> 19) & 0xF) + 1);
    }
    v = ak_sysctrl_reg(s->sysctrl, SYS_ASIC_PLL);
    unsigned m = v & 0xFF, n = (v >> 8) & 0xF, od = (v >> 12) & 3;

    return n ? 12e6 * m / (n << od) : 0;
}

/* The DAC's rate as the system controller sets it, 0 while its clock is off */
static double ak_adda_dac_rate(AkAddaState *s)
{
    static const unsigned osr[8] = { 256, 272, 264, 248, 240, 136, 128, 120 };
    uint32_t clk = ak_sysctrl_reg(s->sysctrl, SYS_DAC_CLK);
    unsigned div = (clk >> (s->clk_v2 ? 20 : 4)) & 0xFF;

    if (!(clk & DAC_CLK_EN)) {
        return 0;
    }
    return ak_adda_pll(s) / (div + 1) /
           osr[ak_sysctrl_reg(s->sysctrl, SYS_DAC_OSR) & 7];
}

static double ak_adda_adc_rate(AkAddaState *s)
{
    uint32_t clk = ak_sysctrl_reg(s->sysctrl, SYS_ADC_CLK);
    unsigned osr = 256;

    if (!(clk & ADC2_CLK_EN)) {
        return 0;
    }
    if (s->clk_v2 &&
        !(ak_sysctrl_reg(s->sysctrl, SYS_DAC_OSR) & ADC_OSR_256)) {
        osr = 512;
    }
    return ak_adda_pll(s) / ((clk & 0xFF) + 1) / osr;
}

static void ak_adda_arm(QEMUTimer *t, double rate, unsigned frames)
{
    int64_t ns = rate > 0 ? (int64_t)(frames * 1e9 / rate) : IDLE_POLL_NS;

    timer_mod(t, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + MAX(ns, 1000));
}

static void ak_adda_dac_tick(void *opaque)
{
    AkAddaState *s = opaque;
    double rate;
    uint8_t blk[AK_L2_BLOCK];
    int n;

    if (!(s->dac_cfg & CFG_L2_EN)) {
        return;
    }
    rate = ak_adda_dac_rate(s);
    n = ak_l2_dev_buf(s->l2, AK_L2_DEV_DAC);
    if (rate > 0 && n >= 0 && ak_l2_pop(s->l2, n, blk, sizeof(blk))) {
        if (s->sink_f) {
            fwrite(blk, 1, sizeof(blk), s->sink_f);
            fflush(s->sink_f);
        }
        ak_l2_kick(s->l2);
    }
    ak_adda_arm(s->dac_timer, rate, DAC_FRAMES);
}

/*
 * The analog front end, on what the ADC hears: the microphone preamp's gain
 * (ANALOG_CTRL_REG2 bits 17:15, which the kernel's "Mic Capture Volume" sets)
 * and the ADC's DC offset, which comes before the gain and grows with it.
 * Measured on a V3089-V2 (OpenIPC/majestic#425): 6 -> 7 is +3.4 dB, and the
 * offset -427 -> -630.  The other steps are taken as the same 3.4 dB; 7, the
 * kernel's default, is the level the samples are given at.
 */
static void ak_adda_front_end(AkAddaState *s, int16_t *pcm)
{
    unsigned g = MIC_GAIN(ak_sysctrl_reg(s->sysctrl, SYS_ANALOG_CTRL2));
    double k = pow(10.0, (double)((int)g - 7) * 3.4 / 20.0);

    for (int i = 0; i < ADC_FRAMES; i++) {
        long v = lround(((double)pcm[i] + s->adc_dc) * k);

        pcm[i] = v > 32767 ? 32767 : (v < -32768 ? -32768 : (int16_t)v);
    }
}

static void ak_adda_fill(AkAddaState *s, int16_t *pcm, double rate)
{
    if (s->src_f) {
        size_t got = 0;

        /* looped however short the file: silence only for an empty one */
        while (got < ADC_FRAMES) {
            size_t n = fread(pcm + got, 2, ADC_FRAMES - got, s->src_f);

            if (!n) {
                rewind(s->src_f);
                n = fread(pcm + got, 2, ADC_FRAMES - got, s->src_f);
                if (!n) {
                    break;
                }
            }
            got += n;
        }
        while (got < ADC_FRAMES) {
            pcm[got++] = 0;
        }
        ak_adda_front_end(s, pcm);
        return;
    }
    {
        /* a fixed-point phase, so it migrates with the rest */
        const uint32_t step = (uint32_t)llround(s->tone_hz / rate * 4294967296.0);

        for (int i = 0; i < ADC_FRAMES; i++) {
            pcm[i] = s->tone_hz ? (int16_t)lround(16383 *
                         sin(s->phase * (2 * M_PI / 4294967296.0))) : 0;
            s->phase += step;
        }
    }
    ak_adda_front_end(s, pcm);
}

static void ak_adda_adc_tick(void *opaque)
{
    AkAddaState *s = opaque;
    double rate;
    int16_t pcm[ADC_FRAMES];
    int n;

    if ((s->adc_cfg & (CFG_CTRL_EN | CFG_L2_EN)) !=
        (CFG_CTRL_EN | CFG_L2_EN)) {
        return;
    }
    rate = ak_adda_adc_rate(s);
    n = ak_l2_dev_buf(s->l2, AK_L2_DEV_ADC);
    if (rate > 0 && n >= 0) {
        ak_adda_fill(s, pcm, rate);
        /* a full buffer is an overrun: the block is lost */
        if (ak_l2_push(s->l2, n, (const uint8_t *)pcm, sizeof(pcm))) {
            ak_l2_kick(s->l2);
        }
    }
    ak_adda_arm(s->adc_timer, rate, ADC_FRAMES);
}

static uint64_t ak_adda_read(void *opaque, hwaddr off, unsigned size)
{
    AkAddaState *s = opaque;

    switch (off) {
    case R_DAC_CONFIG:
        return s->dac_cfg;
    case 0x4:
        return s->i2s_cfg;
    case R_ADC_CONFIG:
        return s->adc_cfg;
    default:
        return 0;
    }
}

static void ak_adda_write(void *opaque, hwaddr off, uint64_t val,
                          unsigned size)
{
    AkAddaState *s = opaque;

    switch (off) {
    case R_DAC_CONFIG:
        if ((val & CFG_L2_EN) && !(s->dac_cfg & CFG_L2_EN)) {
            ak_adda_arm(s->dac_timer, 0, 0);
        }
        s->dac_cfg = val;
        break;
    case 0x4:
        s->i2s_cfg = val;
        break;
    case R_ADC_CONFIG:
        if ((val & (CFG_CTRL_EN | CFG_L2_EN)) == (CFG_CTRL_EN | CFG_L2_EN) &&
            (s->adc_cfg & (CFG_CTRL_EN | CFG_L2_EN)) !=
            (CFG_CTRL_EN | CFG_L2_EN)) {
            ak_adda_arm(s->adc_timer, 0, 0);
        }
        s->adc_cfg = val;
        break;
    default:
        break;      /* CPU data path: not modelled */
    }
}

static const MemoryRegionOps ak_adda_ops = {
    .read = ak_adda_read,
    .write = ak_adda_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void ak_adda_realize(DeviceState *dev, Error **errp)
{
    AkAddaState *s = AK_ADDA(dev);

    if (!s->l2 || !s->sysctrl) {
        error_setg(errp, "ak-adda: needs its l2 and sysctrl links");
        return;
    }
    memory_region_init_io(&s->iomem, OBJECT(s), &ak_adda_ops, s,
                          TYPE_AK_ADDA, AK_ADDA_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
    s->dac_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ak_adda_dac_tick, s);
    s->adc_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ak_adda_adc_tick, s);
    if (s->dac_sink && *s->dac_sink) {
        /* an incoming migration goes on with the recording it was given */
        s->sink_f = fopen(s->dac_sink,
                          runstate_check(RUN_STATE_INMIGRATE) ? "ab" : "wb");
        if (!s->sink_f) {
            error_setg_errno(errp, errno, "ak-adda: dac-sink %s", s->dac_sink);
            return;
        }
    }
    if (s->adc_source && *s->adc_source) {
        s->src_f = fopen(s->adc_source, "rb");
        if (!s->src_f) {
            error_setg_errno(errp, errno, "ak-adda: adc-source %s",
                             s->adc_source);
            return;
        }
    }
}

static void ak_adda_unrealize(DeviceState *dev)
{
    AkAddaState *s = AK_ADDA(dev);

    timer_free(s->dac_timer);
    timer_free(s->adc_timer);
    if (s->sink_f) {
        fclose(s->sink_f);
    }
    if (s->src_f) {
        fclose(s->src_f);
    }
}

static void ak_adda_reset(DeviceState *dev)
{
    AkAddaState *s = AK_ADDA(dev);

    timer_del(s->dac_timer);
    timer_del(s->adc_timer);
    s->dac_cfg = s->i2s_cfg = s->adc_cfg = 0;
    s->phase = 0;
}

/* "tone-hz" can be changed while the guest runs (qom-set) */
static void ak_adda_init(Object *obj)
{
    AkAddaState *s = AK_ADDA(obj);

    s->tone_hz = 1000;
    object_property_add_uint32_ptr(obj, "tone-hz", &s->tone_hz,
                                   OBJ_PROP_FLAG_READWRITE);
}

static const VMStateDescription ak_adda_vmstate = {
    .name = TYPE_AK_ADDA,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(dac_cfg, AkAddaState),
        VMSTATE_UINT32(i2s_cfg, AkAddaState),
        VMSTATE_UINT32(adc_cfg, AkAddaState),
        VMSTATE_UINT32(tone_hz, AkAddaState),
        VMSTATE_UINT32(phase, AkAddaState),
        VMSTATE_TIMER_PTR(dac_timer, AkAddaState),
        VMSTATE_TIMER_PTR(adc_timer, AkAddaState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property ak_adda_props[] = {
    DEFINE_PROP_LINK("l2", AkAddaState, l2, TYPE_AK_L2, AkL2State *),
    DEFINE_PROP_LINK("sysctrl", AkAddaState, sysctrl, TYPE_AK_SYSCTRL,
                     DeviceState *),
    DEFINE_PROP_STRING("dac-sink", AkAddaState, dac_sink),
    DEFINE_PROP_STRING("adc-source", AkAddaState, adc_source),
    DEFINE_PROP_INT32("adc-dc", AkAddaState, adc_dc, -630),
    DEFINE_PROP_BOOL("clk-v2", AkAddaState, clk_v2, false),
};

static void ak_adda_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = ak_adda_realize;
    dc->unrealize = ak_adda_unrealize;
    dc->vmsd = &ak_adda_vmstate;
    device_class_set_legacy_reset(dc, ak_adda_reset);
    device_class_set_props(dc, ak_adda_props);
}

static const TypeInfo ak_adda_info = {
    .name          = TYPE_AK_ADDA,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(AkAddaState),
    .instance_init = ak_adda_init,
    .class_init    = ak_adda_class_init,
};

static void ak_adda_register_types(void)
{
    type_register_static(&ak_adda_info);
}

type_init(ak_adda_register_types)
