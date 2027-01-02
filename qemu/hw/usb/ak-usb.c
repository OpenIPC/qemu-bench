/*
 * Anyka AK39xx USB 2.0 OTG controller, with nothing plugged in.
 *
 * A Mentor MUSB-style core at 0x20200000 (kernel include/plat-anyka/
 * usb-reg-define.h): FADDR / POWER at 0, the TX / RX / common interrupt
 * status at 0x02 / 0x04 / 0x0A (read to clear), DEVCTL at 0x60, the DMA
 * interrupt status at 0x200.  The cameras' vendor scripts load the host
 * driver to look for a USB Wi-Fi dongle; as plain storage this block
 * handed the driver back its own bits as connect events and line state,
 * and the hub layer retried "enumerating" a device forever.  Here the
 * registers keep what is written, the interrupt status never reports
 * anything and DEVCTL never sees a device on the line, which is what the
 * driver finds on a board with the port empty.
 *
 * With "host" set (the AV130, whose two interrupts the machine wires) the
 * core is a Mentor MUSB host instead (hw/usb/hcd-musb.c) with one port on
 * its own USB bus, so `-device usb-kbd` and the like plug in and the
 * vendor's prebuilt ak_hcd enumerates them over EP0 through the FIFO, as
 * on the cameras' Wi-Fi dongles.  Interrupt 0 is the core's (ak_hcd's
 * usb_add_hcd()), 1 the DMA's.  The MUSB state is not in the migration
 * stream: with the port empty there is none to keep, and a device on the
 * port blocks migration (hcd-musb.c).
 *
 * The registers at 0x200 are the DMA controller, MUSB HSDMA's layout:
 * 0x200 the interrupt status (a bit a channel, read to clear), then per
 * channel n at 0x204 + 0x10 n CNTL (0 enable, 1 direction, 1 = memory to
 * FIFO, 2 request mode 1, 3 interrupt enable, 7:4 the endpoint), ADDR and
 * COUNT.  On the AV100 (with "l2" linked: the second L2 controller,
 * hw/misc/ak-l2.c) it moves data between an endpoint's FIFO and the L2
 * common buffer of that endpoint's L2 port, which the L2 DMA moves to and
 * from DDR: ak_hcd's ADDR is 0x70000000 + 0x01000000 (n - 1) for FIFO n,
 * the port ak_l2_dual.c's ADDR_USB_EPn selects a buffer for.  ADDR counts
 * the bytes moved, COUNT what is left; at 0 the channel interrupts.
 * Received max-size packets and packets to send go through it in DMA
 * request mode 1 (hcd-musb.c musb_set_dma()); a short packet ends a
 * receive in the FIFO, where ak_hcd reads it by CPU, as on silicon.  64
 * bytes move at a time, the L2 buffer's block, so a full L2 buffer holds
 * the FIFO's packet back until the L2 DMA drains it.  Without "l2" (EV200,
 * AV130) the registers are storage.
 *
 * With "rail" set, the module on the port is behind a power switch the
 * board drives from a GPIO ("port-power", wired by the machine: the oQo
 * ICF001's RTL8733BU on GPIO 98): it is off the bus until the line goes
 * high and leaves it when it falls, as a dongle does when its 3.3 V goes.
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/usb/hcd-musb.h"
#include "hw/misc/ak-l2.h"
#include "qemu/log.h"

#define TYPE_AK_USB "ak-usb"
OBJECT_DECLARE_SIMPLE_TYPE(AkUsbState, AK_USB)

#define AK_USB_SIZE         0x1000

#define R_INTRTX            0x02
#define R_INTRRX            0x04
#define R_INTRUSB           0x0A
#define R_DEVCTL            0x60
#define R_DMA_INTR          0x200
#define R_DMA_CH(n)         (0x204 + 0x10 * (n))
#define R_DMA_END           R_DMA_CH(AK_USB_DMA_CHANNELS)
#define R_RQPKTCOUNT        0x300
#define R_RQPKTCOUNT_END    0x340

#define AK_USB_DMA_CHANNELS 8
#define DMA_CNTL_ENABLE     (1u << 0)
#define DMA_CNTL_TX         (1u << 1)
#define DMA_CNTL_INTE       (1u << 3)
#define DMA_CNTL_EP(c)      (((c) >> 4) & 0xf)
/* ADDR: the L2 port of FIFO 1 + (bits 31:24 - 0x70) */
#define DMA_L2_WINDOW       0x70
#define DMA_MAXP            1024

/* DEVCTL: VBUS level (4:3), low / full speed device on the line (5 / 6). */
#define DEVCTL_LINE_STATE   0x78

typedef struct AkUsbDma {
    uint32_t cntl;
    uint32_t addr;
    uint32_t count;
    uint8_t stage[DMA_MAXP];    /* bytes between the FIFO and the L2 */
    uint32_t staged;
} AkUsbDma;

struct AkUsbState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint8_t regs[AK_USB_SIZE];

    bool host;
    MUSBState *musb;
    uint32_t lines;             /* level of each musb_irq_* source */
    qemu_irq irq;
    qemu_irq dma_irq;

    AkL2State *l2;              /* the L2 controller the DMA streams through */
    bool rail;                  /* the port's module is on a switched rail */
    bool powered;
    AkUsbDma dma[AK_USB_DMA_CHANNELS];
    uint8_t dma_intr;
};

/* The musb_irq_* sources that are interrupts (not VBUS / session). */
#define AK_USB_CORE_LINES   (((1u << musb_irq_max) - 1) & \
                             ~(1u << musb_set_vbus | 1u << musb_set_session))

static void ak_usb_musb_line(void *opaque, int line, int level)
{
    AkUsbState *s = opaque;

    if (level) {
        s->lines |= 1u << line;
    } else {
        s->lines &= ~(1u << line);
    }
    qemu_set_irq(s->irq, !!(s->lines & AK_USB_CORE_LINES));
}

static void ak_usb_dma_update(AkUsbState *s)
{
    uint8_t en = 0;
    int n;

    for (n = 0; n < AK_USB_DMA_CHANNELS; n++) {
        if (s->dma[n].cntl & DMA_CNTL_INTE) {
            en |= 1u << n;
        }
    }
    qemu_set_irq(s->dma_irq, !!(s->dma_intr & en));
}

/* The L2 buffer channel n's ADDR names, or -1. */
static int ak_usb_dma_l2buf(AkUsbState *s, AkUsbDma *d, int n)
{
    int port = (d->addr >> 24) - DMA_L2_WINDOW + 1;

    if (port < 1 || port > 6) {
        qemu_log_mask(LOG_GUEST_ERROR, "ak-usb: DMA channel %d at 0x%08x, "
                      "no L2 port\n", n, d->addr);
        d->cntl &= ~DMA_CNTL_ENABLE;
        return -1;
    }
    return ak_l2_dev_buf(s->l2, AK_L2_1_DEV_USB_EP(port));
}

static void ak_usb_dma_moved(AkUsbState *s, AkUsbDma *d, int n, int bytes)
{
    d->addr += bytes;
    d->count -= MIN(d->count, bytes);
    if (!d->count) {
        s->dma_intr |= 1u << n;
        ak_usb_dma_update(s);
    }
}

/*
 * One step of channel n: a 64-byte block between its endpoint's FIFO and
 * its L2 buffer, or a whole packet into the TX FIFO.  True on progress.
 */
static bool ak_usb_dma_step(AkUsbState *s, int n)
{
    AkUsbDma *d = &s->dma[n];
    int ep = DMA_CNTL_EP(d->cntl);
    int buf, len;

    if (!(d->cntl & DMA_CNTL_ENABLE) || !d->count || !ep) {
        return false;
    }
    buf = ak_usb_dma_l2buf(s, d, n);
    if (buf < 0) {
        return false;
    }
    if (!(d->cntl & DMA_CNTL_TX)) {
        /* FIFO to L2: a block out of the packet, then into the buffer */
        if (!d->staged) {
            len = MIN(AK_L2_BLOCK, d->count);
            d->staged = musb_dma_rx_read(s->musb, ep, d->stage, len);
            if (!d->staged) {
                return false;
            }
        }
        if (!ak_l2_push(s->l2, buf, d->stage, d->staged)) {
            return false;
        }
        len = d->staged;
        d->staged = 0;
        ak_usb_dma_moved(s, d, n, len);
        return true;
    }
    /* L2 to FIFO: a packet's worth gathered, then written at once */
    len = MIN(musb_dma_tx_room(s->musb, ep), d->count);
    len = MIN(len, DMA_MAXP);
    if (!len) {
        return false;
    }
    if (d->staged < len) {
        int take = MIN(AK_L2_BLOCK, len - d->staged);

        if (!ak_l2_pop(s->l2, buf, d->stage + d->staged, take)) {
            return false;
        }
        d->staged += take;
        if (d->staged < len) {
            return true;
        }
    }
    len = d->staged;
    d->staged = 0;
    ak_usb_dma_moved(s, d, n, len);
    musb_dma_tx_write(s->musb, ep, d->stage, len);
    return true;
}

/* ak-l2's pump: called whenever an L2 block moved, or to restart us. */
static bool ak_usb_dma_pump(void *opaque)
{
    AkUsbState *s = opaque;
    bool progress = false;
    int n;

    for (n = 0; n < AK_USB_DMA_CHANNELS; n++) {
        while (ak_usb_dma_step(s, n)) {
            progress = true;
        }
    }
    return progress;
}

/* the board's switch for the module on the port */
static void ak_usb_port_power(void *opaque, int n, int level)
{
    AkUsbState *s = opaque;

    if (!s->musb || s->powered == !!level) {
        return;
    }
    s->powered = level;
    musb_port_power(s->musb, level);
}

/* the core's DMA request: a packet to take, or room for one */
static void ak_usb_dma_request(void *opaque, int ep, int dir)
{
    AkUsbState *s = opaque;

    ak_l2_kick(s->l2);
}

static uint32_t ak_usb_dma_read(AkUsbState *s, hwaddr offset)
{
    AkUsbDma *d;
    uint32_t v;

    if (offset == R_DMA_INTR) {
        v = s->dma_intr;
        s->dma_intr = 0;
        ak_usb_dma_update(s);
        return v;
    }
    d = &s->dma[(offset - R_DMA_CH(0)) / 0x10];
    switch ((offset - R_DMA_CH(0)) % 0x10) {
    case 0:
        return d->cntl;
    case 4:
        return d->addr;
    case 8:
        return d->count;
    default:
        return 0;
    }
}

static void ak_usb_dma_write(AkUsbState *s, hwaddr offset, uint32_t val)
{
    AkUsbDma *d;

    if (offset == R_DMA_INTR) {
        return;
    }
    d = &s->dma[(offset - R_DMA_CH(0)) / 0x10];
    switch ((offset - R_DMA_CH(0)) % 0x10) {
    case 0:
        d->cntl = val;
        if (!(val & DMA_CNTL_ENABLE)) {
            d->staged = 0;
        }
        ak_usb_dma_update(s);
        break;
    case 4:
        d->addr = val;
        break;
    case 8:
        d->count = val;
        break;
    default:
        return;
    }
    ak_l2_kick(s->l2);
}

static unsigned ak_usb_size_index(unsigned size)
{
    return size == 1 ? 0 : size == 2 ? 1 : 2;
}

static bool ak_usb_is_status(hwaddr offset)
{
    return (offset >= R_INTRTX && offset < R_INTRTX + 4) ||
           offset == R_INTRUSB ||
           (offset >= R_DMA_INTR && offset < R_DMA_INTR + 4);
}

static uint64_t ak_usb_read(void *opaque, hwaddr offset, unsigned size)
{
    AkUsbState *s = opaque;
    uint64_t val = 0;
    unsigned i;

    if (s->host && (offset < R_DMA_INTR ||
                    (offset >= R_RQPKTCOUNT && offset < R_RQPKTCOUNT_END))) {
        return musb_read[ak_usb_size_index(size)](s->musb, offset);
    }
    if (s->l2 && offset >= R_DMA_INTR && offset < R_DMA_END) {
        if (size != 4 || (offset & 3)) {
            qemu_log_mask(LOG_GUEST_ERROR, "ak-usb: %u-byte DMA register "
                          "access at 0x%03x\n", size, (unsigned)offset);
            return 0;
        }
        return ak_usb_dma_read(s, offset);
    }

    for (i = 0; i < size; i++) {
        hwaddr a = offset + i;
        uint8_t b = s->regs[a];

        if (ak_usb_is_status(a)) {
            b = 0;
        } else if (a == R_DEVCTL) {
            b &= ~DEVCTL_LINE_STATE;
        }
        val |= (uint64_t)b << (8 * i);
    }
    return val;
}

static void ak_usb_write(void *opaque, hwaddr offset, uint64_t val,
                         unsigned size)
{
    AkUsbState *s = opaque;
    unsigned i;

    if (s->host && (offset < R_DMA_INTR ||
                    (offset >= R_RQPKTCOUNT && offset < R_RQPKTCOUNT_END))) {
        musb_write[ak_usb_size_index(size)](s->musb, offset, val);
        return;
    }
    if (s->l2 && offset >= R_DMA_INTR && offset < R_DMA_END) {
        if (size != 4 || (offset & 3)) {
            qemu_log_mask(LOG_GUEST_ERROR, "ak-usb: %u-byte DMA register "
                          "access at 0x%03x\n", size, (unsigned)offset);
            return;
        }
        ak_usb_dma_write(s, offset, val);
        return;
    }
    for (i = 0; i < size; i++) {
        s->regs[offset + i] = val >> (8 * i);
    }
}

static const MemoryRegionOps ak_usb_ops = {
    .read = ak_usb_read,
    .write = ak_usb_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

static void ak_usb_reset(DeviceState *dev)
{
    AkUsbState *s = AK_USB(dev);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->dma, 0, sizeof(s->dma));
    s->dma_intr = 0;
    if (s->musb) {
        musb_reset(s->musb);
        s->lines = 0;
        qemu_irq_lower(s->irq);
    }
}

static void ak_usb_realize(DeviceState *dev, Error **errp)
{
    AkUsbState *s = AK_USB(dev);

    if (!s->host) {
        return;
    }
    qdev_init_gpio_in(dev, ak_usb_musb_line, musb_irq_max);
    if (s->rail) {
        /* until the line says otherwise: the first low takes it off */
        s->powered = true;
        qdev_init_gpio_in_named(dev, ak_usb_port_power, "port-power", 1);
    }
    s->musb = musb_init(dev, 0);
    /* ak_hcd addresses the device through FADDR, not TXFUNCADDR. */
    musb_set_single_point(s->musb, true);
    /* and takes EP0's completions with INTRTXE bit 0 clear */
    musb_set_ep0_irq(s->musb, true);
    if (s->l2) {
        musb_set_dma(s->musb, ak_usb_dma_request, s);
        ak_l2_register_client(s->l2, ak_usb_dma_pump, s);
    }
}

static void ak_usb_init(Object *obj)
{
    AkUsbState *s = AK_USB(obj);

    memory_region_init_io(&s->iomem, obj, &ak_usb_ops, s, TYPE_AK_USB,
                          AK_USB_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->dma_irq);
}

static const Property ak_usb_properties[] = {
    DEFINE_PROP_BOOL("host", AkUsbState, host, false),
    DEFINE_PROP_LINK("l2", AkUsbState, l2, TYPE_AK_L2, AkL2State *),
    DEFINE_PROP_BOOL("rail", AkUsbState, rail, false),
};

static const VMStateDescription vmstate_ak_usb_dma = {
    .name = TYPE_AK_USB "-dma",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(cntl, AkUsbDma),
        VMSTATE_UINT32(addr, AkUsbDma),
        VMSTATE_UINT32(count, AkUsbDma),
        VMSTATE_UINT8_ARRAY(stage, AkUsbDma, DMA_MAXP),
        VMSTATE_UINT32(staged, AkUsbDma),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_ak_usb = {
    .name = TYPE_AK_USB,
    .version_id = 2,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(regs, AkUsbState, AK_USB_SIZE),
        VMSTATE_BOOL_V(powered, AkUsbState, 2),
        VMSTATE_STRUCT_ARRAY(dma, AkUsbState, AK_USB_DMA_CHANNELS, 2,
                             vmstate_ak_usb_dma, AkUsbDma),
        VMSTATE_UINT8_V(dma_intr, AkUsbState, 2),
        VMSTATE_END_OF_LIST()
    }
};

static void ak_usb_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->vmsd = &vmstate_ak_usb;
    dc->realize = ak_usb_realize;
    device_class_set_legacy_reset(dc, ak_usb_reset);
    device_class_set_props(dc, ak_usb_properties);
}

static const TypeInfo ak_usb_info = {
    .name          = TYPE_AK_USB,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(AkUsbState),
    .instance_init = ak_usb_init,
    .class_init    = ak_usb_class_init,
};

static void ak_usb_register_types(void)
{
    type_register_static(&ak_usb_info);
}

type_init(ak_usb_register_types)
