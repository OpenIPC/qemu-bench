/*
 * Fullhan UART: a DesignWare APB UART.
 *
 * The 16550 registers four bytes apart (drivers/tty/serial/fh_serial.c:
 * RBR/THR/DLL 0x00, IER/DLH 0x04, IIR/FCR 0x08, LCR 0x0C, MCR 0x10,
 * LSR 0x14, MSR 0x18, SCR 0x1C), then the DesignWare extras from 0x70:
 * USR 0x7C (bit 0 busy, 1 TX FIFO not full, 2 TX FIFO empty, 3 RX FIFO
 * not empty, 4 RX FIFO full), TFL 0x80, RFL 0x84, SRR 0x88, and the
 * component registers CPR 0xF4, UCV 0xF8, CTR 0xFC.
 *
 * The vendor drivers poll USR rather than LSR: the console and the TX
 * path wait for "TX FIFO not full", the RX path reads while "RX FIFO not
 * empty", and LCR / divisor writes are refused while "busy".  Bytes leave
 * at once here, so USR reports an idle UART with an empty TX FIFO, and
 * the RX bits follow the 16550's receive FIFO.
 *
 * With "dma-requests", for a DMA controller (hw/dma/mc-dma64.c), "dma-rx" is
 * up while there is something to read, its interrupt enabled or not, and
 * "dma-tx" while the transmitter is free.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/fifo8.h"
#include "qemu/timer.h"
#include "hw/char/serial-mm.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_FH_UART "fh-uart"
OBJECT_DECLARE_SIMPLE_TYPE(FhUartState, FH_UART)

#define FH_UART_SIZE        0x100
#define FH_UART_EXTRA       0x70

#define USR_TFNF            (1u << 1)
#define USR_TFE             (1u << 2)
#define USR_RFNE            (1u << 3)
#define USR_RFF             (1u << 4)

/* hw/char/serial.c keeps these to itself. */
#define UART_LSR_DR         0x01
#define UART_LSR_BI         0x10
#define UART_FCR_FE         0x01

#define SRR_UR              (1u << 0)
#define SRR_RFR             (1u << 1)
#define SRR_XFR             (1u << 2)

struct FhUartState {
    SysBusDevice parent_obj;

    MemoryRegion container;
    MemoryRegion extra;
    SerialMM serial;
    uint32_t clock;
    qemu_irq irq;
    qemu_irq dma_rx, dma_tx;
    bool irq_level;
    bool dma_requests;          /* the two above are used */
    IOReadHandler *core_receive;
    MemoryRegion data;
    QEMUTimer tx_timer;
};

static uint32_t fh_uart_rx_level(FhUartState *s)
{
    SerialState *ss = &s->serial.serial;

    if (ss->fcr & UART_FCR_FE) {
        return fifo8_num_used(&ss->recv_fifo);
    }
    return (ss->lsr & UART_LSR_DR) ? 1 : 0;
}

static void fh_uart_update_rx(FhUartState *s)
{
    qemu_set_irq(s->dma_rx, s->dma_requests && fh_uart_rx_level(s));
}

/*
 * The serial core's interrupt.  A DMA channel armed on "dma-rx" empties the
 * FIFO from in here, and then the CPU sees no interrupt.
 */
static void fh_uart_serial_irq(void *opaque, int n, int level)
{
    FhUartState *s = opaque;

    s->irq_level = level;
    fh_uart_update_rx(s);
    qemu_set_irq(s->irq, s->irq_level);
}

/* U-Boot receives by DMA with the UART's interrupts off. */
static void fh_uart_receive(void *opaque, const uint8_t *buf, int size)
{
    SerialMM *mm = container_of(opaque, SerialMM, serial);
    FhUartState *s = container_of(mm, FhUartState, serial);

    s->core_receive(opaque, buf, size);
    fh_uart_update_rx(s);
}

/*
 * With "dma-requests", "dma-tx" is up while the transmitter is free: a DMA
 * channel can write faster than the character device takes it, and what
 * the serial core has no room for is lost.
 */
static void fh_uart_update_tx(void *opaque)
{
    FhUartState *s = opaque;
    SerialState *ss = &s->serial.serial;
    bool room = !ss->tsr_retry && fifo8_is_empty(&ss->xmit_fifo);

    if (!room) {
        timer_mod(&s->tx_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + SCALE_MS);
    }
    qemu_set_irq(s->dma_tx, room);
}

/* RBR, THR and DLL, over the serial core's own */
static uint64_t fh_uart_data_read(void *opaque, hwaddr off, unsigned size)
{
    FhUartState *s = opaque;
    uint64_t val = 0;

    memory_region_dispatch_read(&s->serial.serial.io, 0, &val,
                                size_memop(size) | MO_LE,
                                MEMTXATTRS_UNSPECIFIED);
    fh_uart_update_rx(s);
    return val;
}

static void fh_uart_data_write(void *opaque, hwaddr off, uint64_t val,
                               unsigned size)
{
    FhUartState *s = opaque;

    memory_region_dispatch_write(&s->serial.serial.io, 0, val,
                                 size_memop(size) | MO_LE,
                                 MEMTXATTRS_UNSPECIFIED);
    fh_uart_update_tx(s);
}

static const MemoryRegionOps fh_uart_data_ops = {
    .read = fh_uart_data_read,
    .write = fh_uart_data_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static uint64_t fh_uart_extra_read(void *opaque, hwaddr off, unsigned size)
{
    FhUartState *s = opaque;
    uint32_t rfl = fh_uart_rx_level(s);
    uint32_t v;

    switch (off + FH_UART_EXTRA) {
    case 0x7C:                  /* USR */
        v = USR_TFNF | USR_TFE;
        if (rfl) {
            v |= USR_RFNE;
        }
        if (rfl >= UART_FIFO_LENGTH) {
            v |= USR_RFF;
        }
        return v;
    case 0x84:                  /* RFL */
        return rfl;
    case 0xF4:                  /* CPR: 16-byte FIFOs, APB 32 bit, THRE mode */
        return 0x00010000 | (1 << 4) | 2;
    case 0xF8:                  /* UCV */
        return 0x3331312A;
    case 0xFC:                  /* CTR */
        return 0x44570110;
    default:                    /* TFL, shadow registers: empty */
        return 0;
    }
}

static void fh_uart_extra_write(void *opaque, hwaddr off, uint64_t val,
                                unsigned size)
{
    FhUartState *s = opaque;
    SerialState *ss = &s->serial.serial;

    if (off + FH_UART_EXTRA == 0x88) {  /* SRR */
        if (val & (SRR_UR | SRR_RFR)) {
            fifo8_reset(&ss->recv_fifo);
            ss->lsr &= ~(UART_LSR_DR | UART_LSR_BI);
        }
    }
}

static const MemoryRegionOps fh_uart_extra_ops = {
    .read = fh_uart_extra_read,
    .write = fh_uart_extra_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void fh_uart_init(Object *obj)
{
    FhUartState *s = FH_UART(obj);

    object_initialize_child(obj, "serial", &s->serial, TYPE_SERIAL_MM);
    object_property_add_alias(obj, "chardev", OBJECT(&s->serial), "chardev");
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_in_named(DEVICE(obj), fh_uart_serial_irq, "serial-irq", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->dma_rx, "dma-rx", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->dma_tx, "dma-tx", 1);
    timer_init_ns(&s->tx_timer, QEMU_CLOCK_VIRTUAL, fh_uart_update_tx, s);
}

static void fh_uart_realize(DeviceState *dev, Error **errp)
{
    FhUartState *s = FH_UART(dev);
    DeviceState *sdev = DEVICE(&s->serial);

    qdev_prop_set_uint8(sdev, "regshift", 2);
    qdev_prop_set_uint32(sdev, "baudbase", s->clock / 16);
    qdev_prop_set_uint8(sdev, "endianness", DEVICE_LITTLE_ENDIAN);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->serial), errp)) {
        return;
    }
    /* DMA started by an access to the UART accesses it again */
    s->serial.serial.io.disable_reentrancy_guard = true;
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->serial), 0,
                       qdev_get_gpio_in_named(dev, "serial-irq", 0));

    memory_region_init(&s->container, OBJECT(s), "fh-uart", FH_UART_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->container);
    memory_region_add_subregion(&s->container, 0,
        sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->serial), 0));
    memory_region_init_io(&s->extra, OBJECT(s), &fh_uart_extra_ops, s,
                          "fh-uart.extra", FH_UART_SIZE - FH_UART_EXTRA);
    memory_region_add_subregion(&s->container, FH_UART_EXTRA, &s->extra);
    if (s->dma_requests) {
        CharFrontend *fe = &s->serial.serial.chr;

        s->core_receive = fe->chr_read;
        qemu_chr_fe_set_handlers(fe, fe->chr_can_read, fh_uart_receive,
                                 fe->chr_event, fe->chr_be_change,
                                 fe->opaque, NULL, true);
        memory_region_init_io(&s->data, OBJECT(s), &fh_uart_data_ops, s,
                              "fh-uart.data", 4);
        s->data.disable_reentrancy_guard = true;
        memory_region_add_subregion_overlap(&s->container, 0, &s->data, 1);
    }
}

static void fh_uart_reset(DeviceState *dev)
{
    FhUartState *s = FH_UART(dev);

    if (s->dma_requests) {
        fh_uart_update_tx(s);
    }
}

static bool fh_uart_tx_needed(void *opaque)
{
    return FH_UART(opaque)->dma_requests;
}

static const VMStateDescription vmstate_fh_uart = {
    .name = TYPE_FH_UART,
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = fh_uart_tx_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER(tx_timer, FhUartState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property fh_uart_props[] = {
    /* sysp_div12 / 6: the 16666667 Hz of the DTS and the U-Boot header */
    DEFINE_PROP_UINT32("clock", FhUartState, clock, 16666667),
    DEFINE_PROP_BOOL("dma-requests", FhUartState, dma_requests, false),
};

static void fh_uart_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = fh_uart_realize;
    dc->vmsd = &vmstate_fh_uart;
    device_class_set_legacy_reset(dc, fh_uart_reset);
    device_class_set_props(dc, fh_uart_props);
}

static const TypeInfo fh_uart_info = {
    .name           = TYPE_FH_UART,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(FhUartState),
    .instance_init  = fh_uart_init,
    .class_init     = fh_uart_class_init,
};

static void fh_uart_register_types(void)
{
    type_register_static(&fh_uart_info);
}

type_init(fh_uart_register_types)
