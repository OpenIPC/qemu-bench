/*
 * SigmaStar MSPI, the SPI master (RIU banks 0x1110 and 0x1111, 0x1F222000
 * and 0x1F222200, on Ifado).
 *
 * Registers, as drivers/sstar/mspi drives them:
 *   0x30/31  DMA length, 0x32 bit 0 DMA on, 0x33 bit 0 DMA reads
 *   0x34/35  bit 0 LSB first, read and write
 *   0x40-43  write buffer, 8 bytes; 0x44-47 read buffer
 *   0x48     [7:0] bytes to write, [15:8] bytes to read after them
 *   0x49     bit 0 enable, bit 1 out of reset, bit 2 interrupt enable,
 *            6 phase, 7 polarity, [15:8] divider, 2 << n
 *   0x4C/4D  bits - 1 of each written byte, 3 bits a byte; 0x4E/4F of
 *            each read one
 *   0x5A     bit 0 starts, 0x5B bit 0 done, 0x5C bit 0 clears done
 *   0x5F     chip selects, low is selected
 *   0x78-7B  what came in while the write buffer went out
 *
 * With DMA on, the bytes come from or go to the BDMA channel the driver has
 * started on the MSPI's port before. A transfer takes its bits at 54 MHz over
 * the divider, then sets done; the driver waits 30 s for its interrupt.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "hw/irq.h"
#include "hw/ssi/ssi.h"
#include "hw/ssi/sstar-mspi.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"

#define TYPE_SSTAR_MSPI "sstar-mspi"
OBJECT_DECLARE_SIMPLE_TYPE(SstarMspiState, SSTAR_MSPI)

#define MSPI_REGS       0x80
#define MSPI_CS         3
#define MSPI_BUF        8
#define MSPI_DMA_MAX    (16 * MiB)
#define MSPI_CLOCK      54000000

#define R_DMA_LEN       0x30
#define R_DMA_EN        0x32
#define R_DMA_READ      0x33
#define R_WBUF          0x40
#define R_RBUF          0x44
#define R_SIZE          0x48
#define R_CTRL          0x49
#define   CTRL_ENABLE   BIT(0)
#define   CTRL_INT_EN   BIT(2)
#define R_WBITS         0x4C
#define R_RBITS         0x4E
#define R_TRIGGER       0x5A
#define R_DONE          0x5B
#define R_DONE_CLEAR    0x5C
#define R_CS            0x5F
#define R_DUPLEX        0x78

struct SstarMspiState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    SSIBus *bus;
    qemu_irq irq;
    qemu_irq cs[MSPI_CS];
    QEMUTimer timer;
    uint16_t regs[MSPI_REGS];
};

static void mspi_update(SstarMspiState *s)
{
    int i;

    qemu_set_irq(s->irq, (s->regs[R_DONE] & 1) &&
                         (s->regs[R_CTRL] & CTRL_INT_EN));
    for (i = 0; i < MSPI_CS; i++) {
        qemu_set_irq(s->cs[i], !!(s->regs[R_CS] & BIT(i)));
    }
}

static int mspi_bits(SstarMspiState *s, int reg, int n)
{
    return ((s->regs[reg + n / 4] >> (3 * (n % 4))) & 7) + 1;
}

static uint8_t mspi_get(SstarMspiState *s, int reg, int n)
{
    return s->regs[reg + n / 2] >> (8 * (n % 2));
}

static void mspi_put(SstarMspiState *s, int reg, int n, uint8_t v)
{
    s->regs[reg + n / 2] = deposit32(s->regs[reg + n / 2], 8 * (n % 2), 8, v);
}

static uint64_t mspi_run_dma(SstarMspiState *s)
{
    uint32_t len = MIN(s->regs[R_DMA_LEN] |
                       (uint32_t)(s->regs[R_DMA_LEN + 1] & 0xFF) << 16,
                       MSPI_DMA_MAX);
    g_autofree uint8_t *buf = g_malloc0(len);
    bool read = s->regs[R_DMA_READ] & 1;
    uint32_t i;

    if (!read && !sstar_bdma_mspi_xfer(buf, len, true)) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-mspi: no BDMA channel feeds "
                      "%u bytes\n", len);
    }
    for (i = 0; i < len; i++) {
        buf[i] = ssi_transfer(s->bus, read ? 0 : buf[i]);
    }
    if (read && !sstar_bdma_mspi_xfer(buf, len, false)) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-mspi: no BDMA channel takes "
                      "%u bytes\n", len);
    }
    return (uint64_t)len * 8;
}

static uint64_t mspi_run_buffer(SstarMspiState *s)
{
    int out = MIN(s->regs[R_SIZE] & 0xFF, MSPI_BUF);
    int in = MIN(s->regs[R_SIZE] >> 8, MSPI_BUF);
    uint64_t bits = 0;
    int i, n;

    for (i = 0; i < out; i++) {
        uint8_t v = mspi_get(s, R_WBUF, i);

        n = mspi_bits(s, R_WBITS, i);
        v = s->regs[0x35] & 1 ? v & MAKE_64BIT_MASK(0, n) : v >> (8 - n);
        mspi_put(s, R_DUPLEX, i, ssi_transfer(s->bus, v) &
                                 MAKE_64BIT_MASK(0, n));
        bits += n;
    }
    for (i = 0; i < in; i++) {
        n = mspi_bits(s, R_RBITS, i);
        mspi_put(s, R_RBUF, i, ssi_transfer(s->bus, 0) &
                               MAKE_64BIT_MASK(0, n));
        bits += n;
    }
    return bits;
}

static void mspi_trigger(SstarMspiState *s)
{
    uint64_t bits;

    if (!(s->regs[R_CTRL] & CTRL_ENABLE)) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-mspi: started while off\n");
        return;
    }
    bits = s->regs[R_DMA_EN] & 1 ? mspi_run_dma(s) : mspi_run_buffer(s);
    bits <<= 1 + (s->regs[R_CTRL] >> 8 & 7);
    timer_mod(&s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + SCALE_US +
                         muldiv64(bits, NANOSECONDS_PER_SECOND, MSPI_CLOCK));
}

static void mspi_done(void *opaque)
{
    SstarMspiState *s = opaque;

    s->regs[R_DONE] |= 1;
    mspi_update(s);
}

static uint64_t mspi_read(void *opaque, hwaddr off, unsigned size)
{
    SstarMspiState *s = opaque;

    return off & 2 ? 0 : s->regs[off >> 2] >> (off & 1 ? 8 : 0);
}

static void mspi_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SstarMspiState *s = opaque;
    int reg = off >> 2;
    uint16_t v = val;

    if (off & 2) {
        return;
    }
    if (size == 1) {
        v = deposit32(s->regs[reg], off & 1 ? 8 : 0, 8, val);
    }
    switch (reg) {
    case R_TRIGGER:
        if (v & 1) {
            mspi_trigger(s);
        }
        return;
    case R_DONE:
        return;
    case R_DONE_CLEAR:
        if (v & 1) {
            s->regs[R_DONE] = 0;
        }
        break;
    default:
        s->regs[reg] = v;
        break;
    }
    mspi_update(s);
}

static const MemoryRegionOps mspi_ops = {
    .read = mspi_read,
    .write = mspi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 2,
};

static void mspi_reset(DeviceState *dev)
{
    SstarMspiState *s = SSTAR_MSPI(dev);

    timer_del(&s->timer);
    memset(s->regs, 0, sizeof(s->regs));
    s->regs[R_WBITS] = s->regs[R_WBITS + 1] = 0xFFF;
    s->regs[R_RBITS] = s->regs[R_RBITS + 1] = 0xFFF;
    s->regs[R_CS] = 0xFF;
    mspi_update(s);
}

static void mspi_init(Object *obj)
{
    SstarMspiState *s = SSTAR_MSPI(obj);

    memory_region_init_io(&s->iomem, obj, &mspi_ops, s, TYPE_SSTAR_MSPI,
                          MSPI_REGS * 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_out_named(DEVICE(obj), s->cs, "cs", MSPI_CS);
    s->bus = ssi_create_bus(DEVICE(obj), "spi");
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, mspi_done, s);
}

static const VMStateDescription vmstate_mspi = {
    .name = TYPE_SSTAR_MSPI,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER(timer, SstarMspiState),
        VMSTATE_UINT16_ARRAY(regs, SstarMspiState, MSPI_REGS),
        VMSTATE_END_OF_LIST()
    },
};

static void mspi_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, mspi_reset);
    dc->vmsd = &vmstate_mspi;
    dc->desc = "SigmaStar MSPI master";
}

static const TypeInfo mspi_info = {
    .name = TYPE_SSTAR_MSPI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SstarMspiState),
    .instance_init = mspi_init,
    .class_init = mspi_class_init,
};

static void mspi_register(void)
{
    type_register_static(&mspi_info);
}

type_init(mspi_register)
