/*
 * SigmaStar MoveDMA (RIU bank 0x100B, 0x1F201600): one memory to memory
 * copier that can step both sides by lines.
 *
 * On Mercury6 the kernel's msys_dma_copy and msys_dma_blit run on it
 * (HalMoveDma_MoveData) and sleep until its interrupt, SPI 92 in the DTS
 * ("sstar,movdma").  mi_rgn blits every OSD canvas this way, so without it
 * the first MI_RGN_UpdateCanvas holds the region lock for ever.
 *
 * Registers, as that function writes them:
 *   0x00     bit 0 start
 *   0x01     bit 0 step by lines
 *   0x03/04  source, 0x05/06 destination, 0x07/08 length in bytes
 *            (the high word has 12 bits)
 *   0x09/0A  source width, 0x0B/0C source line, 0x0D/0E destination width,
 *            0x0F/10 destination line; the high words have 12 bits
 *   0x26     bit 0 masks the interrupt
 *   0x28     bit 0 clears it
 *   0x2A     bit 0 done
 *   0x30     bit 0 set for every copy, bits 1 and 2 the MIU of the source
 *            and of the destination: there is one here
 *   0x50-52  a device on one side (direction, enable, which): not modelled,
 *            nothing seen uses it
 *
 * The addresses go through the MIU's MMU.  A copy completes inside the write
 * that starts it.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/irq.h"
#include "hw/sysbus.h"
#include "hw/misc/sstar-riu.h"
#include "migration/vmstate.h"

#define TYPE_SSTAR_MOVEDMA "sstar-movedma"
OBJECT_DECLARE_SIMPLE_TYPE(SstarMovedmaState, SSTAR_MOVEDMA)

#define MOVEDMA_REGS        0x80

#define R_START             0x00
#define R_LINES             0x01
#define R_SRC               0x03
#define R_DST               0x05
#define R_LEN               0x07
#define R_SRC_WIDTH         0x09
#define R_SRC_LINE          0x0B
#define R_DST_WIDTH         0x0D
#define R_DST_LINE          0x0F
#define R_MASK              0x26
#define R_CLEAR             0x28
#define R_STATUS            0x2A
#define R_DEV_ENABLE        0x51

#define HI12                0x0FFF

struct SstarMovedmaState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    uint16_t regs[MOVEDMA_REGS];
};

static uint32_t reg32(SstarMovedmaState *s, int lo, uint16_t hi_mask)
{
    return s->regs[lo] | ((uint32_t)(s->regs[lo + 1] & hi_mask) << 16);
}

static void movedma_update_irq(SstarMovedmaState *s)
{
    qemu_set_irq(s->irq, (s->regs[R_STATUS] & ~s->regs[R_MASK]) & 1);
}

static void movedma_run(SstarMovedmaState *s)
{
    uint64_t src = reg32(s, R_SRC, 0xFFFF), dst = reg32(s, R_DST, 0xFFFF);
    uint32_t len = reg32(s, R_LEN, HI12);
    uint32_t swidth = len, dwidth = len, sline = 0, dline = 0;
    uint32_t sx = 0, dx = 0;
    uint8_t buf[4096];

    if (s->regs[R_DEV_ENABLE] & 1) {
        qemu_log_mask(LOG_UNIMP, "sstar-movedma: a device's copy\n");
        len = 0;
    } else if (s->regs[R_LINES] & 1) {
        swidth = reg32(s, R_SRC_WIDTH, HI12);
        sline = reg32(s, R_SRC_LINE, HI12);
        dwidth = reg32(s, R_DST_WIDTH, HI12);
        dline = reg32(s, R_DST_LINE, HI12);
        if (!swidth || !dwidth) {
            qemu_log_mask(LOG_GUEST_ERROR, "sstar-movedma: lines of 0\n");
            len = 0;
        }
    }

    while (len) {
        uint32_t n = MIN(MIN(len, sizeof(buf)), MIN(swidth - sx, dwidth - dx));

        sstar_miu_rw(src + sx, buf, n, false);
        sstar_miu_rw(dst + dx, buf, n, true);
        len -= n;
        sx += n;
        dx += n;
        if (sx == swidth) {
            sx = 0;
            src += sline;
        }
        if (dx == dwidth) {
            dx = 0;
            dst += dline;
        }
    }
    s->regs[R_STATUS] |= 1;
    movedma_update_irq(s);
}

static uint64_t movedma_read(void *opaque, hwaddr off, unsigned size)
{
    SstarMovedmaState *s = opaque;
    uint16_t v;

    if ((off & 3) >= 2) {
        return 0;
    }
    v = s->regs[off >> 2];
    if (off & 1) {
        return v >> 8;
    }
    return size == 1 ? (v & 0xFF) : v;
}

static void movedma_write(void *opaque, hwaddr off, uint64_t val,
                          unsigned size)
{
    SstarMovedmaState *s = opaque;
    int reg = off >> 2;
    uint16_t v = val;

    if ((off & 3) >= 2) {
        return;
    }
    if (size == 1) {
        v = (off & 1) ? (s->regs[reg] & 0x00FF) | ((val & 0xFF) << 8)
                      : (s->regs[reg] & 0xFF00) | (val & 0xFF);
    }
    switch (reg) {
    case R_START:
        s->regs[reg] = v & ~1;
        if (v & 1) {
            movedma_run(s);
        }
        break;
    case R_CLEAR:
        s->regs[R_STATUS] &= ~(v & 1);
        movedma_update_irq(s);
        break;
    case R_STATUS:
        break;
    default:
        s->regs[reg] = v;
        if (reg == R_MASK) {
            movedma_update_irq(s);
        }
        break;
    }
}

static const MemoryRegionOps movedma_ops = {
    .read = movedma_read,
    .write = movedma_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void movedma_reset(DeviceState *dev)
{
    SstarMovedmaState *s = SSTAR_MOVEDMA(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[R_MASK] = 1;
    qemu_set_irq(s->irq, 0);
}

static void movedma_init(Object *obj)
{
    SstarMovedmaState *s = SSTAR_MOVEDMA(obj);

    memory_region_init_io(&s->iomem, obj, &movedma_ops, s, TYPE_SSTAR_MOVEDMA,
                          MOVEDMA_REGS * 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const VMStateDescription vmstate_movedma = {
    .name = TYPE_SSTAR_MOVEDMA,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SstarMovedmaState, MOVEDMA_REGS),
        VMSTATE_END_OF_LIST()
    }
};

static void movedma_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, movedma_reset);
    dc->vmsd = &vmstate_movedma;
    dc->desc = "SigmaStar MoveDMA";
}

static const TypeInfo movedma_info = {
    .name = TYPE_SSTAR_MOVEDMA,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SstarMovedmaState),
    .instance_init = movedma_init,
    .class_init = movedma_class_init,
};

static void movedma_register_types(void)
{
    type_register_static(&movedma_info);
}

type_init(movedma_register_types)
