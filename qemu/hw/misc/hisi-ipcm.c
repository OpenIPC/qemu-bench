/*
 * HiSilicon IPCM: the inter-processor mailbox of the Hi3520 V100, laid
 * out as ARM's PrimeCell IPCM (PL320).
 *
 * The two cores of the Hi3520 V100 (an ARM1176 master and an ARM926
 * slave) talk through it: each side's ipcmcom.ko ("ipcm-1.0.0.0")
 * claims a mailbox, writes two data words and a destination, and sends;
 * the other side's interrupt handler reads the words and frees the
 * mailbox. Read from that driver:
 *
 *   mailbox m at 0x40 * m:
 *     0x00 SOURCE   the owner's channel mask. Written when 0, it claims
 *                   the mailbox; written again (the driver writes back
 *                   what it reads, PL320's clear is a write of 0) it
 *                   frees the mailbox and clears all of it
 *     0x04 DSET  0x08 DCLEAR  0x0c DSTATUS    destination channels
 *     0x10 MODE
 *     0x14 MSET  0x18 MCLEAR  0x1c MSTATUS    channels whose interrupt
 *                                             this mailbox may raise
 *     0x20 SEND     bit 0 sends to the destinations, bit 1 acknowledges
 *                   to the source
 *     0x24-0x3c DR0-DR6
 *   0x800 + 8 * c MIS (masked), 0x804 + 8 * c RIS (raw) of channel c,
 *   one bit per mailbox
 *   0x900 CFGSTAT, 0xfe0-0xffc the PrimeCell IDs (part 0x320)
 *
 * The driver's channel is its cpuid parameter's bit 0: the master loads
 * it with cpuid=36 (channel 0) and sends through mailbox 1, the slave
 * with cpuid=37 (channel 1) and sends through mailbox 0. Output c is
 * channel c's interrupt: on the Hi3520 V100, 0 goes to the master's VIC
 * and 1 to the slave's, both on line 31.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"

#define TYPE_HISI_IPCM "hisi-ipcm"
OBJECT_DECLARE_SIMPLE_TYPE(HisiIpcmState, HISI_IPCM)

#define IPCM_MAILBOXES  32
#define IPCM_CHANNELS   32
#define IPCM_DATA       7

enum {
    MB_SOURCE = 0x00, MB_DSET = 0x04, MB_DCLEAR = 0x08, MB_DSTATUS = 0x0c,
    MB_MODE = 0x10, MB_MSET = 0x14, MB_MCLEAR = 0x18, MB_MSTATUS = 0x1c,
    MB_SEND = 0x20, MB_DR0 = 0x24,
};

#define IPCM_MIS        0x800
#define IPCM_CFGSTAT    0x900
#define IPCM_ID         0xfe0

typedef struct {
    uint32_t source;
    uint32_t dstatus;
    uint32_t mode;
    uint32_t mstatus;
    uint32_t send;
    uint32_t data[IPCM_DATA];
} IpcmMailbox;

struct HisiIpcmState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    IpcmMailbox mb[IPCM_MAILBOXES];
    uint32_t num_channels;
    qemu_irq irq[IPCM_CHANNELS];
};

static const uint8_t hisi_ipcm_id[8] = {
    0x20, 0x13, 0x04, 0x00, 0x0d, 0xf0, 0x05, 0xb1
};

/* The mailboxes whose interrupt to channel c is pending, unmasked. */
static uint32_t hisi_ipcm_ris(HisiIpcmState *s, int c)
{
    uint32_t ris = 0;

    for (int m = 0; m < IPCM_MAILBOXES; m++) {
        IpcmMailbox *b = &s->mb[m];
        if (((b->send & 1) && (b->dstatus & (1u << c))) ||
            ((b->send & 2) && (b->source & (1u << c)))) {
            ris |= 1u << m;
        }
    }
    return ris;
}

static uint32_t hisi_ipcm_mis(HisiIpcmState *s, int c)
{
    uint32_t ris = hisi_ipcm_ris(s, c), mis = 0;

    for (int m = 0; m < IPCM_MAILBOXES; m++) {
        if ((ris & (1u << m)) && (s->mb[m].mstatus & (1u << c))) {
            mis |= 1u << m;
        }
    }
    return mis;
}

static void hisi_ipcm_update(HisiIpcmState *s)
{
    for (int c = 0; c < s->num_channels; c++) {
        qemu_set_irq(s->irq[c], hisi_ipcm_mis(s, c) != 0);
    }
}

static uint64_t hisi_ipcm_read(void *opaque, hwaddr offset, unsigned size)
{
    HisiIpcmState *s = HISI_IPCM(opaque);

    if (offset < IPCM_MAILBOXES * 0x40) {
        IpcmMailbox *b = &s->mb[offset / 0x40];
        unsigned r = offset & 0x3f;

        switch (r) {
        case MB_SOURCE:
            return b->source;
        case MB_DSTATUS:
            return b->dstatus;
        case MB_MODE:
            return b->mode;
        case MB_MSTATUS:
            return b->mstatus;
        case MB_SEND:
            return b->send;
        case MB_DR0 ... MB_DR0 + 4 * (IPCM_DATA - 1):
            return b->data[(r - MB_DR0) / 4];
        default:                        /* the set and clear registers */
            return 0;
        }
    }
    if (offset >= IPCM_MIS && offset < IPCM_MIS + 8 * IPCM_CHANNELS) {
        int c = (offset - IPCM_MIS) / 8;
        return offset & 4 ? hisi_ipcm_ris(s, c) : hisi_ipcm_mis(s, c);
    }
    if (offset == IPCM_CFGSTAT) {
        /* data registers, channels and mailboxes, as the PL320 reports */
        return (IPCM_DATA << 16) | ((IPCM_CHANNELS - 1) << 8) |
               (IPCM_MAILBOXES - 1);
    }
    if (offset >= IPCM_ID && offset < IPCM_ID + 0x20) {
        return hisi_ipcm_id[(offset - IPCM_ID) / 4];
    }
    qemu_log_mask(LOG_GUEST_ERROR, "hisi-ipcm: read of 0x%" HWADDR_PRIx "\n",
                  offset);
    return 0;
}

static void hisi_ipcm_write(void *opaque, hwaddr offset, uint64_t val,
                            unsigned size)
{
    HisiIpcmState *s = HISI_IPCM(opaque);
    IpcmMailbox *b;

    if (offset >= IPCM_MAILBOXES * 0x40) {
        qemu_log_mask(LOG_GUEST_ERROR, "hisi-ipcm: write of 0x%" HWADDR_PRIx
                      "\n", offset);
        return;
    }
    b = &s->mb[offset / 0x40];
    switch (offset & 0x3f) {
    case MB_SOURCE:
        if (!b->source) {
            b->source = val;
        } else if (!val || val == b->source) {
            memset(b, 0, sizeof(*b));
        }
        break;
    case MB_DSET:
        b->dstatus |= val;
        break;
    case MB_DCLEAR:
        b->dstatus &= ~val;
        break;
    case MB_MODE:
        b->mode = val & 3;
        break;
    case MB_MSET:
        b->mstatus |= val;
        break;
    case MB_MCLEAR:
        b->mstatus &= ~val;
        break;
    case MB_SEND:
        b->send = val & 3;
        break;
    case MB_DR0 ... MB_DR0 + 4 * (IPCM_DATA - 1):
        b->data[((offset & 0x3f) - MB_DR0) / 4] = val;
        break;
    default:                            /* the status registers */
        return;
    }
    hisi_ipcm_update(s);
}

static const MemoryRegionOps hisi_ipcm_ops = {
    .read = hisi_ipcm_read,
    .write = hisi_ipcm_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void hisi_ipcm_reset(DeviceState *dev)
{
    HisiIpcmState *s = HISI_IPCM(dev);

    memset(s->mb, 0, sizeof(s->mb));
    hisi_ipcm_update(s);
}

static void hisi_ipcm_realize(DeviceState *dev, Error **errp)
{
    HisiIpcmState *s = HISI_IPCM(dev);

    if (!s->num_channels || s->num_channels > IPCM_CHANNELS) {
        error_setg(errp, "hisi-ipcm: num-channels must be 1 to %d",
                   IPCM_CHANNELS);
        return;
    }
    memory_region_init_io(&s->iomem, OBJECT(dev), &hisi_ipcm_ops, s,
                          TYPE_HISI_IPCM, 0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    for (int c = 0; c < s->num_channels; c++) {
        sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq[c]);
    }
}

static const Property hisi_ipcm_properties[] = {
    DEFINE_PROP_UINT32("num-channels", HisiIpcmState, num_channels, 2),
};

static const VMStateDescription vmstate_ipcm_mailbox = {
    .name = "hisi-ipcm-mailbox",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(source, IpcmMailbox),
        VMSTATE_UINT32(dstatus, IpcmMailbox),
        VMSTATE_UINT32(mode, IpcmMailbox),
        VMSTATE_UINT32(mstatus, IpcmMailbox),
        VMSTATE_UINT32(send, IpcmMailbox),
        VMSTATE_UINT32_ARRAY(data, IpcmMailbox, IPCM_DATA),
        VMSTATE_END_OF_LIST()
    }
};

/* the interrupt lines follow the restored mailboxes */
static int hisi_ipcm_post_load(void *opaque, int version_id)
{
    hisi_ipcm_update(opaque);
    return 0;
}

static const VMStateDescription vmstate_hisi_ipcm = {
    .name = TYPE_HISI_IPCM,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = hisi_ipcm_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(mb, HisiIpcmState, IPCM_MAILBOXES, 1,
                             vmstate_ipcm_mailbox, IpcmMailbox),
        VMSTATE_END_OF_LIST()
    }
};

static void hisi_ipcm_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_props(dc, hisi_ipcm_properties);
    device_class_set_legacy_reset(dc, hisi_ipcm_reset);
    dc->vmsd = &vmstate_hisi_ipcm;
    dc->realize = hisi_ipcm_realize;
}

static const TypeInfo hisi_ipcm_info = {
    .name          = TYPE_HISI_IPCM,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(HisiIpcmState),
    .class_init    = hisi_ipcm_class_init,
};

static void hisi_ipcm_register_types(void)
{
    type_register_static(&hisi_ipcm_info);
}

type_init(hisi_ipcm_register_types)
