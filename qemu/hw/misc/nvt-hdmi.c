/*
 * Novatek NA51103 HDMI 2.0 transmitter (0x2_F0880000, SPI 52): the status
 * its drivers wait on, a monitor that can be plugged in and out, and the
 * monitor's EDID on the DDC bus.
 *
 * The HDAL's kdrv_videoout/hdmi/nvt_hdmi20.ko (not stripped) and the
 * vendor U-Boot's bootlogo code drive it.  What they poll:
 *
 *   0x00   bit 12  video clock stable: hdmitx_check_video_stable() spins
 *                  on it 0x1800000 times ("HDMI Clk No Stable!Timeout!")
 *          bit 13  hotplug (hdmitx_check_hotplug(): (0x00 & 0x3FFF) >> 13)
 *          bit 14  receiver sense (a powered TMDS receiver on the link)
 *   0x20/0x24      interrupt status (write 1 to clear) / enable; bit 1 a
 *                  receiver sense change, bit 2 a hotplug change
 *   0x88   bit 10  the mute state as applied, polled after a write to
 *                  0x1B0 (bit 4 mute) by hdmitx_set_config() ("HDMI MUTE
 *                  STS!Timeout!"): it reads back as the inverse of bit 4
 *   0x200 + 4n     the PHY's registers (hdmitx_read/write_phy): storage
 *
 * The clock reads stable.  The monitor: "hotplug" (on / off, settable at
 * run time, e.g. HMP "qom-set /machine/hdmi hotplug off") is the cable;
 * bits 13 and 14 follow it, and each change raises interrupt bits 2 and 1.
 * The vendor's hdmi_isr() takes bit 2 with bit 13 low as an unplug and its
 * polling thread (50 ms) finds a plug-in; the open nvt_hdmi20 checks the
 * bits on the interrupt and every 100 ms.  "edid" picks the monitor (also
 * at run time): hdmi-1080p, hdmi-720p, hdmi-2160p30 (HDMI sinks: a CEA
 * block with their VICs and the HDMI VSDB), dvi-1024x768 (no extension:
 * a DVI monitor), qemu (QEMU's generated EDID, 1280x800 preferred, the
 * default) or none (the monitor does not answer DDC).  A new EDID while
 * plugged in is a monitor swap: hotplug drops for 200 ms (two interrupts)
 * and comes back with the new one.  The EDID is served by nvt-hdmi-ddc,
 * an I2C slave at 0x50 the machines put on the DDC bus (I2C 3,
 * i2c_get_adapter(3) in both vendors' modules), linked to this device:
 * it does not answer (NAK) while the monitor is out.  trace=on logs every
 * write (-d unimp), the sequence a boot logo or a driver programs.
 * Everything else is storage.
 *
 * NA51068 (NT98321 / NT98323) has the same transmitter, HDMI 1.4 only,
 * at 0xFD900000, SPI 8 (NT9832x_DataSheet_Register_Map.pdf "HDMI-TX").
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/qdev-properties.h"
#include "hw/irq.h"
#include "hw/i2c/i2c.h"
#include "hw/sysbus.h"
#include "hw/display/edid.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_NVT_HDMI "nvt-hdmi"
OBJECT_DECLARE_SIMPLE_TYPE(NvtHdmiState, NVT_HDMI)

#define TYPE_NVT_HDMI_DDC "nvt-hdmi-ddc"
OBJECT_DECLARE_SIMPLE_TYPE(NvtHdmiDdcState, NVT_HDMI_DDC)

#define HDMI_SIZE           0x1000
#define HDMI_STS            0x00
#define HDMI_INT_STS        0x20
#define HDMI_INT_EN         0x24
#define HDMI_MUTE_STS       0x88
#define HDMI_MUTE           0x1B0

#define STS_CLK_STABLE      (1u << 12)
#define STS_HOTPLUG         (1u << 13)
#define STS_RSEN            (1u << 14)
#define INT_RSEN            (1u << 1)
#define INT_HOTPLUG         (1u << 2)
#define MUTE_STS_BIT        (1u << 10)
#define MUTE_BIT            (1u << 4)

#define EDID_MAX            256
#define HDMI_SWAP_NS        (200 * SCALE_MS)    /* hotplug low on a swap */

struct NvtHdmiState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *swap;
    uint32_t regs[HDMI_SIZE / 4];
    bool hotplug;               /* the cable */
    bool hpd;                   /* what bit 13 reads */
    bool trace;
    char *edid_name;
    uint8_t edid[EDID_MAX];
    uint32_t edid_len;          /* 0: no answer on DDC */
};

struct NvtHdmiDdcState {
    I2CSlave parent_obj;

    NvtHdmiState *hdmi;
    bool first;
    uint8_t ptr;
};

/* ---- the monitors ---- */

typedef struct NvtEdidMode {
    uint16_t w, h, hz;
    uint32_t pclk_khz;
    uint16_t hfp, hsync, hbp, vfp, vsync, vbp;
    bool pos;                           /* both syncs positive */
} NvtEdidMode;

typedef struct NvtEdidPreset {
    const char *name;
    const char *monitor;
    NvtEdidMode mode;                   /* the preferred one */
    bool hdmi;
    uint8_t vics[8];                    /* the CEA block's, 0-terminated */
} NvtEdidPreset;

static const NvtEdidPreset nvt_edid_presets[] = {
    { "hdmi-1080p", "QB HDMI 1080",
      { 1920, 1080, 60, 148500, 88, 44, 148, 4, 5, 36, true },
      true, { 16, 4, 31, 19, 2, 0 } },
    { "hdmi-720p", "QB HDMI 720",
      { 1280, 720, 60, 74250, 110, 40, 220, 5, 5, 20, true },
      true, { 4, 2, 0 } },
    { "hdmi-2160p30", "QB HDMI 4K",
      { 3840, 2160, 30, 297000, 176, 88, 296, 8, 10, 72, true },
      true, { 95, 16, 4, 0 } },
    { "dvi-1024x768", "QB DVI XGA",
      { 1024, 768, 60, 65000, 24, 136, 160, 3, 6, 29, false },
      false, { 0 } },
};

static void edid_dtd(uint8_t *d, const NvtEdidMode *m)
{
    uint32_t hb = m->hfp + m->hsync + m->hbp, vb = m->vfp + m->vsync + m->vbp;
    uint32_t pc = m->pclk_khz / 10;

    d[0] = pc;
    d[1] = pc >> 8;
    d[2] = m->w;
    d[3] = hb;
    d[4] = (m->w >> 8) << 4 | (hb >> 8);
    d[5] = m->h;
    d[6] = vb;
    d[7] = (m->h >> 8) << 4 | (vb >> 8);
    d[8] = m->hfp;
    d[9] = m->hsync;
    d[10] = (m->vfp & 0xF) << 4 | (m->vsync & 0xF);
    d[11] = (m->hfp >> 8) << 6 | (m->hsync >> 8) << 4 |
            (m->vfp >> 4) << 2 | (m->vsync >> 4);
    d[12] = 0x10;                       /* 528 x 297 mm */
    d[13] = 0x29;
    d[14] = 0x21;
    d[15] = d[16] = 0;
    d[17] = 0x18 | (m->pos ? 0x06 : 0);
}

/* a text descriptor: up to 13 characters, a line feed, spaces */
static void edid_text(uint8_t *d, uint8_t tag, const char *s)
{
    size_t n = MIN(strlen(s), 13);

    memset(d, 0, 5);
    d[3] = tag;
    memset(d + 5, 0x20, 13);
    memcpy(d + 5, s, n);
    if (n < 13) {
        d[5 + n] = 0x0A;
    }
}

static void edid_sum(uint8_t *b)
{
    uint8_t s = 0;
    int i;

    for (i = 0; i < 127; i++) {
        s += b[i];
    }
    b[127] = -s;
}

/* a preset's EDID: the base block, and a CEA block for an HDMI sink */
static uint32_t nvt_edid_build(uint8_t *e, const NvtEdidPreset *p)
{
    static const uint8_t hdr[8] = { 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0 };
    static const uint8_t chroma[10] = {
        0xEE, 0x91, 0xA3, 0x54, 0x4C, 0x99, 0x26, 0x0F, 0x50, 0x54,
    };
    uint8_t *c = e + 128, *x;
    int i, n;

    memset(e, 0, EDID_MAX);
    memcpy(e, hdr, 8);
    e[8] = ('Q' - '@') << 2 | ('B' - '@') >> 3;     /* "QBN" */
    e[9] = ('B' - '@') << 5 | ('N' - '@');
    e[10] = p->mode.w >> 4;
    e[11] = p->hdmi;
    e[16] = 1;
    e[17] = 30;                                     /* 2020 */
    e[18] = 1;
    e[19] = 3;
    e[20] = 0x80;                                   /* digital */
    e[21] = 53;
    e[22] = 30;
    e[23] = 120;                                    /* gamma 2.2 */
    e[24] = 0x0A;
    memcpy(e + 25, chroma, 10);
    e[35] = 0x21;                       /* 640x480@60, 800x600@60 */
    e[36] = 0x08;                       /* 1024x768@60 */
    for (i = 38; i < 54; i++) {
        e[i] = 1;                       /* no standard timings */
    }
    edid_dtd(e + 54, &p->mode);
    /* range limits: 24..75 Hz, 15..140 kHz, 300 MHz */
    x = e + 72;
    x[3] = 0xFD;
    x[5] = 24;
    x[6] = 75;
    x[7] = 15;
    x[8] = 140;
    x[9] = 30;
    x[11] = 0x0A;
    memset(x + 12, 0x20, 6);
    edid_text(e + 90, 0xFC, p->monitor);
    edid_text(e + 108, 0xFF, "0001");
    e[126] = p->hdmi;
    edid_sum(e);
    if (!p->hdmi) {
        return 128;
    }
    c[0] = 2;
    c[1] = 3;
    c[3] = 0x70 | 1;                    /* YCbCr, audio, one native DTD */
    for (n = 0; p->vics[n]; n++) {
        c[5 + n] = p->vics[n] | (n ? 0 : 0x80);     /* the first native */
    }
    c[4] = 2 << 5 | n;                  /* video data block */
    x = c + 5 + n;
    x[0] = 3 << 5 | 5;                  /* vendor block: HDMI, 1.0.0.0 */
    x[1] = 0x03;
    x[2] = 0x0C;
    x[3] = 0x00;
    x[4] = 0x10;
    x[5] = 0x00;
    c[2] = x + 6 - c;                   /* no DTDs here */
    edid_sum(c);
    return 256;
}

static bool nvt_hdmi_set_edid_blob(NvtHdmiState *s, const char *name,
                                   Error **errp)
{
    int i;

    if (!strcmp(name, "none")) {
        s->edid_len = 0;
        return true;
    }
    if (!strcmp(name, "qemu")) {
        qemu_edid_info info = { 0 };

        qemu_edid_generate(s->edid, EDID_MAX, &info);
        s->edid_len = EDID_MAX;
        return true;
    }
    for (i = 0; i < ARRAY_SIZE(nvt_edid_presets); i++) {
        if (!strcmp(name, nvt_edid_presets[i].name)) {
            s->edid_len = nvt_edid_build(s->edid, &nvt_edid_presets[i]);
            return true;
        }
    }
    error_setg(errp, "nvt-hdmi: edid '%s': hdmi-1080p, hdmi-720p, "
               "hdmi-2160p30, dvi-1024x768, qemu or none", name);
    return false;
}

/* ---- the transmitter ---- */

static void nvt_hdmi_update_irq(NvtHdmiState *s)
{
    qemu_set_irq(s->irq, (s->regs[HDMI_INT_STS / 4] &
                          s->regs[HDMI_INT_EN / 4]) != 0);
}

/* hotplug (and receiver sense with it) now reads level: a change raises both */
static void nvt_hdmi_set_hpd(NvtHdmiState *s, bool level)
{
    if (s->hpd == level) {
        return;
    }
    s->hpd = level;
    s->regs[HDMI_INT_STS / 4] |= INT_HOTPLUG | INT_RSEN;
    nvt_hdmi_update_irq(s);
}

static void nvt_hdmi_swap_done(void *opaque)
{
    NvtHdmiState *s = opaque;

    nvt_hdmi_set_hpd(s, s->hotplug);
}

static uint64_t nvt_hdmi_read(void *opaque, hwaddr offset, unsigned size)
{
    NvtHdmiState *s = opaque;
    uint32_t val = s->regs[offset / 4];

    switch (offset) {
    case HDMI_STS:
        val &= ~(STS_HOTPLUG | STS_RSEN);
        return val | STS_CLK_STABLE |
               (s->hpd ? STS_HOTPLUG | STS_RSEN : 0);
    case HDMI_MUTE_STS:
        return (val & ~MUTE_STS_BIT) |
               (s->regs[HDMI_MUTE / 4] & MUTE_BIT ? 0 : MUTE_STS_BIT);
    }
    return val;
}

static void nvt_hdmi_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    NvtHdmiState *s = opaque;

    if (s->trace) {
        qemu_log_mask(LOG_UNIMP, "nvt-hdmi: 0x%03x <- 0x%08x\n",
                      (unsigned)offset, (uint32_t)value);
    }
    if (offset == HDMI_INT_STS) {
        s->regs[offset / 4] &= ~value;
    } else {
        s->regs[offset / 4] = value;
    }
    nvt_hdmi_update_irq(s);
}

static const MemoryRegionOps nvt_hdmi_ops = {
    .read = nvt_hdmi_read,
    .write = nvt_hdmi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static bool nvt_hdmi_realized(NvtHdmiState *s)
{
    return DEVICE(s)->realized;
}

static bool nvt_hdmi_get_hotplug(Object *obj, Error **errp)
{
    return NVT_HDMI(obj)->hotplug;
}

static void nvt_hdmi_set_hotplug(Object *obj, bool value, Error **errp)
{
    NvtHdmiState *s = NVT_HDMI(obj);

    s->hotplug = value;
    if (nvt_hdmi_realized(s)) {
        timer_del(s->swap);
        nvt_hdmi_set_hpd(s, value);
    } else {
        s->hpd = value;
    }
}

static char *nvt_hdmi_get_edid(Object *obj, Error **errp)
{
    NvtHdmiState *s = NVT_HDMI(obj);

    return g_strdup(s->edid_name ? s->edid_name : "qemu");
}

static void nvt_hdmi_set_edid(Object *obj, const char *value, Error **errp)
{
    NvtHdmiState *s = NVT_HDMI(obj);

    if (!nvt_hdmi_set_edid_blob(s, value, errp)) {
        return;
    }
    g_free(s->edid_name);
    s->edid_name = g_strdup(value);
    if (nvt_hdmi_realized(s) && s->hotplug) {
        /* another monitor on the cable: hotplug low a moment */
        nvt_hdmi_set_hpd(s, false);
        timer_mod(s->swap, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  HDMI_SWAP_NS);
    }
}

static void nvt_hdmi_reset(DeviceState *dev)
{
    NvtHdmiState *s = NVT_HDMI(dev);

    timer_del(s->swap);
    memset(s->regs, 0, sizeof(s->regs));
    s->hpd = s->hotplug;
    qemu_irq_lower(s->irq);
}

static void nvt_hdmi_init(Object *obj)
{
    NvtHdmiState *s = NVT_HDMI(obj);

    memory_region_init_io(&s->iomem, obj, &nvt_hdmi_ops, s, TYPE_NVT_HDMI,
                          HDMI_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    s->swap = timer_new_ns(QEMU_CLOCK_VIRTUAL, nvt_hdmi_swap_done, s);
    nvt_hdmi_set_edid_blob(s, "qemu", &error_abort);
}

static void nvt_hdmi_finalize(Object *obj)
{
    NvtHdmiState *s = NVT_HDMI(obj);

    timer_free(s->swap);
    g_free(s->edid_name);
}

/*
 * The cable and the monitor, in a subsection sent only when they are not
 * the reset state's (hotplug as configured, QEMU's EDID), so a version 1
 * stream still loads and one of an untouched machine loads into an older
 * QEMU.
 */
static bool nvt_hdmi_monitor_needed(void *opaque)
{
    NvtHdmiState *s = opaque;

    return s->hpd != s->hotplug || timer_pending(s->swap) ||
           (s->edid_name && strcmp(s->edid_name, "qemu"));
}

static int nvt_hdmi_monitor_post_load(void *opaque, int version_id)
{
    NvtHdmiState *s = opaque;

    if (s->edid_len > EDID_MAX) {
        return -EINVAL;
    }
    return 0;
}

static const VMStateDescription vmstate_nvt_hdmi_monitor = {
    .name = TYPE_NVT_HDMI "/monitor",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = nvt_hdmi_monitor_needed,
    .post_load = nvt_hdmi_monitor_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(hotplug, NvtHdmiState),
        VMSTATE_BOOL(hpd, NvtHdmiState),
        VMSTATE_UINT32(edid_len, NvtHdmiState),
        VMSTATE_UINT8_ARRAY(edid, NvtHdmiState, EDID_MAX),
        VMSTATE_TIMER_PTR(swap, NvtHdmiState),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_nvt_hdmi = {
    .name = TYPE_NVT_HDMI,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NvtHdmiState, HDMI_SIZE / 4),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_nvt_hdmi_monitor,
        NULL
    }
};

static const Property nvt_hdmi_properties[] = {
    DEFINE_PROP_BOOL("trace", NvtHdmiState, trace, false),
};

static void nvt_hdmi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, nvt_hdmi_reset);
    device_class_set_props(dc, nvt_hdmi_properties);
    dc->vmsd = &vmstate_nvt_hdmi;
    object_class_property_add_bool(klass, "hotplug", nvt_hdmi_get_hotplug,
                                   nvt_hdmi_set_hotplug);
    object_class_property_set_description(klass, "hotplug",
        "a monitor on the cable (on, off; settable at run time)");
    object_class_property_add_str(klass, "edid", nvt_hdmi_get_edid,
                                  nvt_hdmi_set_edid);
    object_class_property_set_description(klass, "edid",
        "the monitor's EDID: hdmi-1080p, hdmi-720p, hdmi-2160p30, "
        "dvi-1024x768, qemu (default), none; settable at run time");
}

/* ---- the DDC side: the EDID at 0x50 ---- */

static bool nvt_hdmi_ddc_present(NvtHdmiDdcState *d)
{
    return d->hdmi && d->hdmi->hpd && d->hdmi->edid_len;
}

static int nvt_hdmi_ddc_event(I2CSlave *i2c, enum i2c_event event)
{
    NvtHdmiDdcState *d = NVT_HDMI_DDC(i2c);

    switch (event) {
    case I2C_START_SEND:
    case I2C_START_SEND_ASYNC:
        d->first = true;
        /* fall through */
    case I2C_START_RECV:
        return nvt_hdmi_ddc_present(d) ? 0 : -1;    /* no monitor: NAK */
    default:
        return 0;
    }
}

static uint8_t nvt_hdmi_ddc_recv(I2CSlave *i2c)
{
    NvtHdmiDdcState *d = NVT_HDMI_DDC(i2c);
    uint8_t v;

    if (!nvt_hdmi_ddc_present(d)) {
        return 0xFF;
    }
    v = d->hdmi->edid[d->ptr % d->hdmi->edid_len];
    d->ptr++;
    return v;
}

static int nvt_hdmi_ddc_send(I2CSlave *i2c, uint8_t data)
{
    NvtHdmiDdcState *d = NVT_HDMI_DDC(i2c);

    if (d->first) {
        d->ptr = data;                  /* the word offset */
        d->first = false;
    }
    return 0;
}

static void nvt_hdmi_ddc_reset(DeviceState *dev)
{
    NvtHdmiDdcState *d = NVT_HDMI_DDC(dev);

    d->first = false;
    d->ptr = 0;
}

static const VMStateDescription vmstate_nvt_hdmi_ddc = {
    .name = TYPE_NVT_HDMI_DDC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, NvtHdmiDdcState),
        VMSTATE_BOOL(first, NvtHdmiDdcState),
        VMSTATE_UINT8(ptr, NvtHdmiDdcState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property nvt_hdmi_ddc_properties[] = {
    DEFINE_PROP_LINK("hdmi", NvtHdmiDdcState, hdmi, TYPE_NVT_HDMI,
                     NvtHdmiState *),
};

static void nvt_hdmi_ddc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *isc = I2C_SLAVE_CLASS(klass);

    device_class_set_legacy_reset(dc, nvt_hdmi_ddc_reset);
    device_class_set_props(dc, nvt_hdmi_ddc_properties);
    dc->vmsd = &vmstate_nvt_hdmi_ddc;
    isc->event = nvt_hdmi_ddc_event;
    isc->recv = nvt_hdmi_ddc_recv;
    isc->send = nvt_hdmi_ddc_send;
}

static const TypeInfo nvt_hdmi_types[] = {
    {
        .name           = TYPE_NVT_HDMI,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(NvtHdmiState),
        .instance_init  = nvt_hdmi_init,
        .instance_finalize = nvt_hdmi_finalize,
        .class_init     = nvt_hdmi_class_init,
    }, {
        .name           = TYPE_NVT_HDMI_DDC,
        .parent         = TYPE_I2C_SLAVE,
        .instance_size  = sizeof(NvtHdmiDdcState),
        .class_init     = nvt_hdmi_ddc_class_init,
    },
};

DEFINE_TYPES(nvt_hdmi_types)
