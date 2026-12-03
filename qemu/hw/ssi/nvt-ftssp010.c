/*
 * Faraday FTSSP010 as an I2S / TDM audio port on Novatek NA51068
 * (NT98321 / NT98323): SSP0 0xFA300000, SSP1 0xFA320000, SSP2 0xFE500000,
 * SSP6 0xFE4C0000 (the HDMI transmitter's audio).  Driven by the HDAL's
 * kdrv_audioio/nvt_audio.ko and OpenIPC's open_nvt_audio, always through
 * DMA handshakes (FTDMAC020 for record, FTDMAC030 for playback).
 *
 *   0x00 CR0   [13:12] format (3 I2S), [3:2] mode: bit 3 master, bit 2
 *              stereo (two halves a frame)
 *   0x04 CR1   [15:0] SCLK divider, [22:16] serial data length - 1 (SDL),
 *              [31:24] padding
 *   0x08 CR2   bit 0 SSP enable, 1 TX data out, 2/3 RX/TX FIFO clear,
 *              6 reset, 7 RX enable, 8 TX enable
 *   0x0C STATUS [9:4] RX FIFO entries (channel 0), [17:12] TX entries,
 *              bit 1 TX FIFO not full, bit 0 RX FIFO full
 *   0x10 ICR   bit 4 RX DMA, bit 5 TX DMA, [11:7] RX threshold, [16:12]
 *              TX threshold
 *   0x14 ISR   bit 0 RX overrun, bit 1 TX underrun (read clears)
 *   0x18 DATA  channel 0; 0x70 + 4 (k - 1) channel k = 1..15
 *   0xB0 CR3   [14:8] RX sample length - 1, bit 15 channel expand, bit 16
 *              one TX channel
 *
 * A frame carries SDL + 1 bits (twice in stereo).  With channel expand
 * (CR3 bit 15) the frame is cut into samples of CR3 [14:8] + 1 bits, each
 * a channel with its own FIFO, data register and DMA request: the vendor
 * records the boards' 16-slot TDM this way (SDL 127, stereo, 16-bit
 * samples: channels 0..15).  Without it every sample goes to channel 0.
 *
 * Here frames run at "frame-rate" (default 8000 Hz) while the port is
 * enabled; the clocks are not checked.  Record: channel k hears a sine at
 * "tone-hz" x (k + 1), amplitude 0x2000 (16-bit samples, the low bits of
 * a DATA read; a read pops one).  Playback: TX samples of 16 bits, one a
 * frame with CR3 bit 16 (as the vendor sets it on SSP1 and the HDMI SSP;
 * what the hardware then puts in the other slots is not known), else one
 * a frame half, are consumed and appended to "tx-file" as raw
 * s16le when that is set, and counted.  The requests: RX channel k's
 * "rx-drq" k is up while its FIFO holds at least the RX threshold (1 if
 * 0); "tx-drq" is up while the TX FIFO has room.  An RX FIFO that fills
 * (64 samples) drops samples and sets ISR bit 0; a TX FIFO that runs dry
 * plays zeros and sets bit 1.
 *
 * Model-only registers: 0xF0 TX samples consumed, 0xF4 RX samples dropped.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/main-loop.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include <math.h>

#define TYPE_NVT_FTSSP010 "nvt-ftssp010"
OBJECT_DECLARE_SIMPLE_TYPE(NvtSspState, NVT_FTSSP010)

#define SSP_CR0         0x00
#define SSP_CR1         0x04
#define SSP_CR2         0x08
#define SSP_STATUS      0x0C
#define SSP_ICR         0x10
#define SSP_ISR         0x14
#define SSP_DATA        0x18
#define SSP_INFO        0x1C
#define SSP_REVISION    0x60
#define SSP_FEATURE     0x64
#define SSP_DATA1       0x70
#define SSP_DATA15      0xA8
#define SSP_CR3         0xB0
#define SSP_TX_COUNT    0xF0
#define SSP_RX_DROPPED  0xF4
#define SSP_SIZE        0x1000

#define CR0_STEREO      (1u << 2)
#define CR2_SSPEN       (1u << 0)
#define CR2_RXFCLR      (1u << 2)
#define CR2_TXFCLR      (1u << 3)
#define CR2_RESET       (1u << 6)
#define CR2_RXEN        (1u << 7)
#define CR2_TXEN        (1u << 8)
#define ICR_RXDMA       (1u << 4)
#define ICR_TXDMA       (1u << 5)
#define CR3_EXPAND      (1u << 15)
#define CR3_TX_ONE      (1u << 16)
#define ISR_RXOR        (1u << 0)
#define ISR_TXUR        (1u << 1)

#define SSP_CHANNELS    16
#define SSP_FIFO        64
#define SSP_TICK_NS     (SCALE_MS)

struct NvtSspState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    QEMUTimer *timer;
    QEMUBH *drq_bh;
    qemu_irq rx_drq[SSP_CHANNELS];
    qemu_irq tx_drq;
    uint32_t frame_rate;
    uint32_t tone_hz;
    char *tx_file;
    FILE *tx_fp;

    uint32_t cr0, cr1, cr2, icr, isr, cr3;
    uint16_t rx[SSP_CHANNELS][SSP_FIFO];
    uint32_t rx_head[SSP_CHANNELS], rx_count[SSP_CHANNELS];
    uint16_t tx[SSP_FIFO];
    uint32_t tx_head, tx_count;
    uint64_t frames;            /* since the port started */
    int64_t start_ns;
    uint32_t tx_consumed, rx_dropped;
};

static bool ssp_on(NvtSspState *s)
{
    return (s->cr2 & CR2_SSPEN) && (s->cr2 & (CR2_RXEN | CR2_TXEN));
}

/* samples a frame carries, and how many channels they spread over */
static unsigned ssp_slots(NvtSspState *s)
{
    unsigned sdl = ((s->cr1 >> 16) & 0x7F) + 1;
    unsigned len = ((s->cr3 >> 8) & 0x7F) + 1;
    unsigned halves = (s->cr0 & CR0_STEREO) ? 2 : 1;

    if (len > sdl || !(s->cr3 & CR3_EXPAND)) {
        len = sdl > 32 ? 16 : sdl;
    }
    return MAX(1u, MIN(SSP_CHANNELS, halves * (sdl / len)));
}

static unsigned ssp_threshold(uint32_t icr, int shift)
{
    unsigned t = (icr >> shift) & 0x1F;

    return t ? t : 1;
}

/*
 * The requests.  Raising one makes the DMA controller move data at once,
 * through this device's registers; from inside a register access that
 * would re-enter it, so there only falling requests are passed on and a
 * bottom half raises the others.
 */
static void ssp_set_drq(NvtSspState *s, bool in_mmio)
{
    bool on = s->cr2 & CR2_SSPEN;
    unsigned k, rt = ssp_threshold(s->icr, 7);
    bool raise = false, up;

    for (k = 0; k < SSP_CHANNELS; k++) {
        up = on && (s->cr2 & CR2_RXEN) && (s->icr & ICR_RXDMA) &&
             s->rx_count[k] >= rt;
        if (up && in_mmio) {
            raise = true;
        } else {
            qemu_set_irq(s->rx_drq[k], up);
        }
    }
    up = on && (s->cr2 & CR2_TXEN) && (s->icr & ICR_TXDMA) &&
         s->tx_count < SSP_FIFO;
    if (up && in_mmio) {
        raise = true;
    } else {
        qemu_set_irq(s->tx_drq, up);
    }
    if (raise) {
        qemu_bh_schedule(s->drq_bh);
    }
}

static void ssp_update(NvtSspState *s)
{
    ssp_set_drq(s, false);
}

static void ssp_update_mmio(NvtSspState *s)
{
    ssp_set_drq(s, true);
}

static void ssp_drq_bh(void *opaque)
{
    ssp_update(opaque);
}

static void ssp_rx_push(NvtSspState *s, unsigned k, int16_t v)
{
    if (s->rx_count[k] >= SSP_FIFO) {
        s->isr |= ISR_RXOR;
        s->rx_dropped++;
        return;
    }
    s->rx[k][(s->rx_head[k] + s->rx_count[k]) % SSP_FIFO] = v;
    s->rx_count[k]++;
}

static int16_t ssp_tone(NvtSspState *s, unsigned k, uint64_t frame)
{
    double f = (double)s->tone_hz * (k + 1);
    double t = (double)frame / s->frame_rate;

    return (int16_t)(0x2000 * sin(2 * M_PI * f * t));
}

static void ssp_frame(NvtSspState *s)
{
    unsigned slots = ssp_slots(s), k;
    bool expand = s->cr3 & CR3_EXPAND;
    int16_t v;

    if (s->cr2 & CR2_RXEN) {
        for (k = 0; k < slots; k++) {
            ssp_rx_push(s, expand ? k : 0, ssp_tone(s, k, s->frames));
        }
    }
    if (s->cr2 & CR2_TXEN) {
        unsigned n = (s->cr3 & CR3_TX_ONE) ? 1 : (s->cr0 & CR0_STEREO) ? 2 : 1;

        for (k = 0; k < n; k++) {
            if (s->tx_count) {
                v = s->tx[s->tx_head];
                s->tx_head = (s->tx_head + 1) % SSP_FIFO;
                s->tx_count--;
            } else {
                v = 0;
                s->isr |= ISR_TXUR;
            }
            s->tx_consumed++;
            if (s->tx_fp) {
                uint8_t b[2] = { v & 0xFF, (uint16_t)v >> 8 };

                fwrite(b, 1, 2, s->tx_fp);
            }
        }
    }
    s->frames++;
}

static void ssp_tick(void *opaque)
{
    NvtSspState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t due;

    if (!ssp_on(s)) {
        return;
    }
    due = muldiv64(now - s->start_ns, s->frame_rate, NANOSECONDS_PER_SECOND);
    while (s->frames < due) {
        ssp_frame(s);
        ssp_update(s);      /* the DMA drains between frames */
    }
    if (s->tx_fp) {
        fflush(s->tx_fp);
    }
    timer_mod(s->timer, now + SSP_TICK_NS);
}

static void ssp_start_stop(NvtSspState *s, bool was)
{
    bool on = ssp_on(s);

    if (on && !was) {
        s->frames = 0;
        s->start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        timer_mod(s->timer, s->start_ns + SSP_TICK_NS);
    } else if (!on && was) {
        timer_del(s->timer);
    }
}

static void ssp_clear(NvtSspState *s, bool rx, bool tx)
{
    if (rx) {
        memset(s->rx_head, 0, sizeof(s->rx_head));
        memset(s->rx_count, 0, sizeof(s->rx_count));
    }
    if (tx) {
        s->tx_head = s->tx_count = 0;
    }
}

static int ssp_data_channel(hwaddr offset)
{
    if (offset == SSP_DATA) {
        return 0;
    }
    if (offset >= SSP_DATA1 && offset <= SSP_DATA15 && !(offset & 3)) {
        return 1 + (offset - SSP_DATA1) / 4;
    }
    return -1;
}

static uint64_t ssp_read(void *opaque, hwaddr offset, unsigned size)
{
    NvtSspState *s = opaque;
    int k = ssp_data_channel(offset & ~3);
    uint32_t v;

    if (k >= 0) {
        if (!s->rx_count[k]) {
            ssp_update_mmio(s);     /* a request still up falls now */
            return 0;
        }
        v = (uint16_t)s->rx[k][s->rx_head[k]];
        s->rx_head[k] = (s->rx_head[k] + 1) % SSP_FIFO;
        s->rx_count[k]--;
        ssp_update_mmio(s);
        return v;
    }
    switch (offset) {
    case SSP_CR0:
        return s->cr0;
    case SSP_CR1:
        return s->cr1;
    case SSP_CR2:
        return s->cr2;
    case SSP_STATUS:
        return MIN(s->rx_count[0], 63u) << 4 | MIN(s->tx_count, 63u) << 12 |
               (s->tx_count < SSP_FIFO ? 2 : 0) |
               (s->rx_count[0] >= SSP_FIFO ? 1 : 0);
    case SSP_ICR:
        return s->icr;
    case SSP_ISR:
        v = s->isr;
        s->isr = 0;
        return v;
    case SSP_INFO:
        return 0x00001010;          /* 16-entry FIFOs */
    case SSP_REVISION:
        return 0x00011900;
    case SSP_FEATURE:
        return 0x00F0F10F;
    case SSP_CR3:
        return s->cr3;
    case SSP_TX_COUNT:
        return s->tx_consumed;
    case SSP_RX_DROPPED:
        return s->rx_dropped;
    }
    return 0;
}

static void ssp_write(void *opaque, hwaddr offset, uint64_t val, unsigned size)
{
    NvtSspState *s = opaque;
    bool was = ssp_on(s);

    if (ssp_data_channel(offset & ~3) == 0) {
        if (s->tx_count < SSP_FIFO) {
            s->tx[(s->tx_head + s->tx_count) % SSP_FIFO] = val;
            s->tx_count++;
        }
        ssp_update_mmio(s);
        return;
    }
    switch (offset) {
    case SSP_CR0:
        s->cr0 = val;
        break;
    case SSP_CR1:
        s->cr1 = val;
        break;
    case SSP_CR2:
        if (val & CR2_RESET) {
            ssp_clear(s, true, true);
        }
        ssp_clear(s, val & CR2_RXFCLR, val & CR2_TXFCLR);
        s->cr2 = val & ~(CR2_RXFCLR | CR2_TXFCLR | CR2_RESET);
        ssp_start_stop(s, was);
        break;
    case SSP_ICR:
        s->icr = val;
        break;
    case SSP_ISR:
        s->isr &= ~val;
        break;
    case SSP_CR3:
        s->cr3 = val;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "nvt-ftssp010: write 0x%" HWADDR_PRIx
                      " = 0x%" PRIx64 "\n", offset, val);
        return;
    }
    ssp_update_mmio(s);
}

static const MemoryRegionOps ssp_ops = {
    .read = ssp_read,
    .write = ssp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 2,
    .valid.max_access_size = 4,
    .impl.min_access_size = 2,
    .impl.max_access_size = 4,
};

static void ssp_reset(DeviceState *dev)
{
    NvtSspState *s = NVT_FTSSP010(dev);

    timer_del(s->timer);
    s->cr0 = s->cr1 = s->cr2 = s->icr = s->isr = s->cr3 = 0;
    ssp_clear(s, true, true);
    s->frames = 0;
    s->tx_consumed = s->rx_dropped = 0;
    qemu_bh_cancel(s->drq_bh);
    ssp_update(s);                  /* the requests fall with CR2 */
}

static void ssp_realize(DeviceState *dev, Error **errp)
{
    NvtSspState *s = NVT_FTSSP010(dev);

    if (!s->frame_rate) {
        error_setg(errp, "nvt-ftssp010: frame-rate must not be 0");
        return;
    }
    if (s->tx_file && *s->tx_file) {
        s->tx_fp = fopen(s->tx_file, "wb");
        if (!s->tx_fp) {
            error_setg_errno(errp, errno, "nvt-ftssp010: %s", s->tx_file);
        }
    }
}

static void ssp_unrealize(DeviceState *dev)
{
    NvtSspState *s = NVT_FTSSP010(dev);

    if (s->tx_fp) {
        fclose(s->tx_fp);
        s->tx_fp = NULL;
    }
}

static void ssp_init(Object *obj)
{
    NvtSspState *s = NVT_FTSSP010(obj);

    memory_region_init_io(&s->iomem, obj, &ssp_ops, s, TYPE_NVT_FTSSP010,
                          SSP_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ssp_tick, s);
    s->drq_bh = qemu_bh_new(ssp_drq_bh, s);
    qdev_init_gpio_out_named(DEVICE(obj), s->rx_drq, "rx-drq", SSP_CHANNELS);
    qdev_init_gpio_out_named(DEVICE(obj), &s->tx_drq, "tx-drq", 1);
}

static const Property ssp_props[] = {
    DEFINE_PROP_UINT32("frame-rate", NvtSspState, frame_rate, 8000),
    DEFINE_PROP_UINT32("tone-hz", NvtSspState, tone_hz, 250),
    DEFINE_PROP_STRING("tx-file", NvtSspState, tx_file),
};

static const VMStateDescription vmstate_ssp = {
    .name = TYPE_NVT_FTSSP010,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(cr0, NvtSspState),
        VMSTATE_UINT32(cr1, NvtSspState),
        VMSTATE_UINT32(cr2, NvtSspState),
        VMSTATE_UINT32(icr, NvtSspState),
        VMSTATE_UINT32(isr, NvtSspState),
        VMSTATE_UINT32(cr3, NvtSspState),
        VMSTATE_UINT16_2DARRAY(rx, NvtSspState, SSP_CHANNELS, SSP_FIFO),
        VMSTATE_UINT32_ARRAY(rx_head, NvtSspState, SSP_CHANNELS),
        VMSTATE_UINT32_ARRAY(rx_count, NvtSspState, SSP_CHANNELS),
        VMSTATE_UINT16_ARRAY(tx, NvtSspState, SSP_FIFO),
        VMSTATE_UINT32(tx_head, NvtSspState),
        VMSTATE_UINT32(tx_count, NvtSspState),
        VMSTATE_UINT64(frames, NvtSspState),
        VMSTATE_INT64(start_ns, NvtSspState),
        VMSTATE_UINT32(tx_consumed, NvtSspState),
        VMSTATE_UINT32(rx_dropped, NvtSspState),
        VMSTATE_TIMER_PTR(timer, NvtSspState),
        VMSTATE_END_OF_LIST()
    }
};

static void ssp_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = ssp_realize;
    dc->unrealize = ssp_unrealize;
    device_class_set_legacy_reset(dc, ssp_reset);
    device_class_set_props(dc, ssp_props);
    dc->vmsd = &vmstate_ssp;
}

static const TypeInfo ssp_info = {
    .name          = TYPE_NVT_FTSSP010,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NvtSspState),
    .instance_init = ssp_init,
    .class_init    = ssp_class_init,
};

static void ssp_register_types(void)
{
    type_register_static(&ssp_info);
}

type_init(ssp_register_types)
