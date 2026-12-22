/*
 * Anyka AK39xx I2C master.
 *
 * Registers (kernel mach-ak39 include/mach/i2c.h, drivers/i2c/busses/
 * i2c-ak39.c):
 *
 *   0x00 CTRL   17 NACK enable, 16 no STOP, 15 ACK enable, 14 START (go),
 *               13 1 = read, 12:9 data bytes - 1, 8:7 delays, 6 divider,
 *               5 interrupt enable, 4 transfer done, 3:0 divider
 *   0x10..0x1C  CMD1..CMD4: 18 enable, 17 START condition, 7:0 the byte;
 *               the driver puts the address byte (addr << 1 | R/W) in CMD1
 *   0x20..0x2C  DATA0..DATA3: up to 16 data bytes, little endian
 *
 * Writing CTRL with START runs the whole transaction: the address from
 * CMD1, then the data bytes to or from DATA.  The vendor driver polls the
 * done flag with no timeout (ak39_poll_status()), so it must always come;
 * a missing device does not acknowledge, and reads from it see 0xFF.
 * Nothing in these drivers looks at the acknowledge.
 *
 * The EV330 has a later controller ("anyka,ak3790d-i2c" in its vendor
 * ak_i2c.ko), selected with layout=2: the address byte (| 0x300) at 0x08,
 * DATA at 0x10..0x1C, and in CTRL the count in 21:17, bit 23 starting a
 * write, bit 26 a read, bit 13 done (the driver clears it before each
 * start) and bit 27 "not acknowledged", which the driver checks after a
 * read -- so a sensor that is not there fails its probe cleanly.
 *
 * The AK3918EV300L and AV100 have a third ("anyka,ak3918ev300l-i2cN" in
 * their vendor ak_i2c.ko), layout=3, read from that module's transfer
 * helpers: the address byte (| 0x300) at 0x14, once per message; up to 16
 * data bytes at 0x24..0x33; CTRL with the count in 19:15, bit 21 starting
 * a chunk, bit 20 a read, bit 23 keeping the bus for the message's next
 * chunk (no STOP); STATUS at 0x0C with bit 13 the chunk done and bit 14
 * "not acknowledged", both cleared by writing them back.  The driver polls
 * bit 13 200000 times ("TXRDY timeout" / "RXRDY timeout") and fails a
 * transfer with -ETIMEDOUT on bit 14, so an absent sensor fails its probe.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/i2c/i2c.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_AK_I2C "ak-i2c"
OBJECT_DECLARE_SIMPLE_TYPE(AkI2cState, AK_I2C)

#define R_CTRL          0x00
#define R_CMD1          0x10
#define R_DATA0         0x20

#define CTRL_NOSTOP     (1u << 16)
#define CTRL_START      (1u << 14)
#define CTRL_READ       (1u << 13)
#define CTRL_COUNT(v)   ((((v) >> 9) & 0xF) + 1)
#define CTRL_INTEN      (1u << 5)
#define CTRL_DONE       (1u << 4)

#define AK_I2C_DATA     16

#define V2_ADDR         0x08
#define V2_DATA0        0x10
#define V2_COUNT(v)     (((v) >> 17) & 0x1F)
#define V2_WRITE_GO     (1u << 23)
#define V2_READ_GO      (1u << 26)
#define V2_DONE         (1u << 13)
#define V2_NAK          (1u << 27)

#define V3_STATUS       0x0C
#define V3_ADDR         0x14
#define V3_DATA0        0x24
#define V3_COUNT(v)     (((v) >> 15) & 0x1F)
#define V3_READ         (1u << 20)
#define V3_GO           (1u << 21)
#define V3_MORE         (1u << 23)
#define V3_DONE         (1u << 13)
#define V3_NAK          (1u << 14)
#define V3_REGS         0x40
#define AK_I2C_TARGETS  4

struct AkI2cState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    I2CBus *bus;
    qemu_irq irq;

    uint32_t ctrl;
    uint32_t cmd[4];
    uint8_t data[AK_I2C_DATA];
    bool in_transfer;
    uint32_t layout;
    /* layout 3 */
    uint32_t status;
    bool addr_pending;          /* 0x14 written: the next chunk addresses */
    uint32_t regs[V3_REGS / 4]; /* the rest, as written (clock, timing) */
    /* layout 3: the devices the message in progress addresses (rebuilt
     * from its address after a migration) */
    I2CSlave *tgt[AK_I2C_TARGETS];
    int ntgt;
    uint8_t tgt_addr;           /* the address they answered at */
};

static void ak_i2c_update_irq(AkI2cState *s)
{
    if (s->layout >= 2) {
        return;                 /* polled by its driver */
    }
    qemu_set_irq(s->irq, (s->ctrl & CTRL_INTEN) && (s->ctrl & CTRL_DONE));
}

/* One transaction: address byte, n data bytes.  False if not acked. */
static bool ak_i2c_xfer(AkI2cState *s, uint8_t ab, unsigned n, bool stop)
{
    bool read = ab & 1;
    unsigned i;
    bool nak;

    /*
     * A new address phase every time, as the drivers issue the address
     * per message; a held bus (no STOP) gets a repeated start.
     */
    nak = i2c_start_transfer(s->bus, ab >> 1, read) != 0;
    s->in_transfer = !nak;
    for (i = 0; i < MIN(n, AK_I2C_DATA); i++) {
        if (read) {
            s->data[i] = nak ? 0xFF : i2c_recv(s->bus);
        } else if (!nak) {
            i2c_send(s->bus, s->data[i]);
        }
    }
    if (stop && s->in_transfer) {
        i2c_end_transfer(s->bus);
        s->in_transfer = false;
    }
    return !nak;
}

static void ak_i2c_run(AkI2cState *s)
{
    ak_i2c_xfer(s, s->cmd[0] & 0xFF, CTRL_COUNT(s->ctrl),
                !(s->ctrl & CTRL_NOSTOP));
    s->ctrl = (s->ctrl & ~CTRL_START) | CTRL_DONE;
}

static void ak_i2c_v2_run(AkI2cState *s)
{
    unsigned n = V2_COUNT(s->ctrl) ? V2_COUNT(s->ctrl) : AK_I2C_DATA;
    bool ack = ak_i2c_xfer(s, s->cmd[0] & 0xFF, n, true);

    s->ctrl = (s->ctrl & ~(V2_WRITE_GO | V2_READ_GO | V2_NAK)) | V2_DONE |
              (ack ? 0 : V2_NAK);
}

/*
 * One chunk of a message: the address phase if this is the message's
 * first, then the chunk's bytes; the bus is released unless the driver
 * said more of the message follows.
 */
/*
 * The bus as wires: every device at the address sees the message, any one
 * acknowledging acknowledges it, and a read is what they drive together,
 * open drain, so the AND of their bytes.  QEMU's own transfers address only
 * the first device that matches; on the V380 dual-lens AK3918EV300L both
 * SC1346 answer at 0x30 out of reset, and its vendor driver writes the two
 * at once there (OpenIPC/firmware#3312).
 */
static void ak_i2c_v3_finish(AkI2cState *s)
{
    for (int i = 0; i < s->ntgt; i++) {
        I2C_SLAVE_GET_CLASS(s->tgt[i])->event(s->tgt[i], I2C_FINISH);
    }
    s->ntgt = 0;
    s->in_transfer = false;
}

static void ak_i2c_v3_start(AkI2cState *s, uint8_t addr, bool read)
{
    BusChild *kid;

    /*
     * A held bus (the last chunk had bit 23 set) and the same address: a
     * repeated START to the devices already addressed, no STOP between, as
     * a register read's write-then-read goes on the wire.
     */
    if (s->in_transfer && addr == s->tgt_addr) {
        int n = 0;

        for (int i = 0; i < s->ntgt; i++) {
            I2CSlaveClass *sc = I2C_SLAVE_GET_CLASS(s->tgt[i]);

            if (!sc->event ||
                !sc->event(s->tgt[i], read ? I2C_START_RECV
                                           : I2C_START_SEND)) {
                s->tgt[n++] = s->tgt[i];
            }
        }
        s->ntgt = n;
        s->in_transfer = n > 0;
        return;
    }
    ak_i2c_v3_finish(s);
    s->tgt_addr = addr;
    QTAILQ_FOREACH(kid, &BUS(s->bus)->children, sibling) {
        I2CSlave *d = I2C_SLAVE(kid->child);
        I2CSlaveClass *sc = I2C_SLAVE_GET_CLASS(d);

        if (d->address != addr || s->ntgt == AK_I2C_TARGETS) {
            continue;
        }
        if (!sc->event ||
            !sc->event(d, read ? I2C_START_RECV : I2C_START_SEND)) {
            s->tgt[s->ntgt++] = d;
        }
    }
    s->in_transfer = s->ntgt > 0;
}

static uint8_t ak_i2c_v3_recv(AkI2cState *s)
{
    uint8_t v = 0xFF;

    for (int i = 0; i < s->ntgt; i++) {
        I2CSlaveClass *sc = I2C_SLAVE_GET_CLASS(s->tgt[i]);

        if (sc->recv) {
            v &= sc->recv(s->tgt[i]);
        }
    }
    return v;
}

static void ak_i2c_v3_send(AkI2cState *s, uint8_t b)
{
    for (int i = 0; i < s->ntgt; i++) {
        I2CSlaveClass *sc = I2C_SLAVE_GET_CLASS(s->tgt[i]);

        if (sc->send) {
            sc->send(s->tgt[i], b);
        }
    }
}

static void ak_i2c_v3_run(AkI2cState *s)
{
    uint8_t ab = s->cmd[0] & 0xFF;
    bool read = ab & 1;
    unsigned n = MIN(V3_COUNT(s->ctrl), AK_I2C_DATA);

    if (s->addr_pending) {
        /*
         * A new message starts with no "not acknowledged" left over: the
         * driver clears bit 14 only on its write path, and its read path
         * fails on it, so a NAK from a probe at one address would fail
         * every later read.  The V380 dual-lens camera's stock sensor probe
         * reads 0x30 right after 0x31 NAKs (OpenIPC/firmware#3312).
         */
        s->status &= ~V3_NAK;
        s->addr_pending = false;
        ak_i2c_v3_start(s, ab >> 1, read);
        if (!s->in_transfer) {
            s->status |= V3_NAK;
        }
    }
    for (unsigned i = 0; i < n; i++) {
        if (read) {
            s->data[i] = s->in_transfer ? ak_i2c_v3_recv(s) : 0xFF;
        } else if (s->in_transfer) {
            ak_i2c_v3_send(s, s->data[i]);
        }
    }
    if (!(s->ctrl & V3_MORE) && s->in_transfer) {
        ak_i2c_v3_finish(s);
    }
    s->ctrl &= ~V3_GO;
    s->status |= V3_DONE;
}

static uint64_t ak_i2c_v3_read(AkI2cState *s, hwaddr offset)
{
    if (offset == R_CTRL) {
        return s->ctrl;
    }
    if (offset == V3_STATUS) {
        return s->status;
    }
    if (offset == V3_ADDR) {
        return s->cmd[0];
    }
    if (offset >= V3_DATA0 && offset < V3_DATA0 + AK_I2C_DATA) {
        return ldl_le_p(s->data + (offset - V3_DATA0));
    }
    return offset < V3_REGS ? s->regs[offset / 4] : 0;
}

static void ak_i2c_v3_write(AkI2cState *s, hwaddr offset, uint32_t val)
{
    if (offset == R_CTRL) {
        s->ctrl = val;
        if (val & V3_GO) {
            ak_i2c_v3_run(s);
        }
    } else if (offset == V3_STATUS) {
        s->status &= ~(val & (V3_DONE | V3_NAK));
    } else if (offset == V3_ADDR) {
        /* a new message: a held bus gets a repeated start */
        s->cmd[0] = val;
        s->addr_pending = true;
    } else if (offset >= V3_DATA0 && offset < V3_DATA0 + AK_I2C_DATA) {
        stl_le_p(s->data + (offset - V3_DATA0), val);
    } else if (offset < V3_REGS) {
        s->regs[offset / 4] = val;
    }
}

static uint64_t ak_i2c_read(void *opaque, hwaddr offset, unsigned size)
{
    AkI2cState *s = opaque;

    if (s->layout == 3) {
        return ak_i2c_v3_read(s, offset);
    }

    if (s->layout == 2) {
        if (offset == V2_ADDR) {
            return s->cmd[0];
        }
        if (offset >= V2_DATA0 && offset < V2_DATA0 + AK_I2C_DATA) {
            return ldl_le_p(s->data + (offset - V2_DATA0));
        }
        if (offset != R_CTRL) {
            return s->cmd[1 + (offset & 4) / 4];
        }
    }
    if (offset == R_CTRL) {
        return s->ctrl;
    }
    if (offset >= R_CMD1 && offset < R_CMD1 + 16) {
        return s->cmd[(offset - R_CMD1) / 4];
    }
    if (offset >= R_DATA0 && offset < R_DATA0 + AK_I2C_DATA) {
        return ldl_le_p(s->data + (offset - R_DATA0));
    }
    qemu_log_mask(LOG_UNIMP, "ak-i2c: read of 0x%02" HWADDR_PRIx "\n",
                  offset);
    return 0;
}

static void ak_i2c_write(void *opaque, hwaddr offset, uint64_t val,
                         unsigned size)
{
    AkI2cState *s = opaque;

    if (s->layout == 3) {
        ak_i2c_v3_write(s, offset, val);
        return;
    }
    if (s->layout == 2) {
        if (offset == R_CTRL) {
            s->ctrl = val;
            if ((val & (V2_WRITE_GO | V2_READ_GO)) && !(val & V2_DONE)) {
                ak_i2c_v2_run(s);
            }
        } else if (offset == V2_ADDR) {
            s->cmd[0] = val;
        } else if (offset >= V2_DATA0 && offset < V2_DATA0 + AK_I2C_DATA) {
            stl_le_p(s->data + (offset - V2_DATA0), val);
        } else {
            s->cmd[1 + (offset & 4) / 4] = val;
        }
        return;
    }
    if (offset == R_CTRL) {
        s->ctrl = val;
        if (val & CTRL_START) {
            ak_i2c_run(s);
        }
        ak_i2c_update_irq(s);
        return;
    }
    if (offset >= R_CMD1 && offset < R_CMD1 + 16) {
        s->cmd[(offset - R_CMD1) / 4] = val;
        return;
    }
    if (offset >= R_DATA0 && offset < R_DATA0 + AK_I2C_DATA) {
        stl_le_p(s->data + (offset - R_DATA0), val);
        return;
    }
    qemu_log_mask(LOG_UNIMP, "ak-i2c: write 0x%08" PRIx64 " to 0x%02"
                  HWADDR_PRIx "\n", val, offset);
}

static const MemoryRegionOps ak_i2c_ops = {
    .read = ak_i2c_read,
    .write = ak_i2c_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void ak_i2c_reset(DeviceState *dev)
{
    AkI2cState *s = AK_I2C(dev);

    if (s->layout == 3) {
        ak_i2c_v3_finish(s);
    } else if (s->in_transfer) {
        i2c_end_transfer(s->bus);
    }
    s->in_transfer = false;
    s->addr_pending = false;
    s->status = 0;
    memset(s->regs, 0, sizeof(s->regs));
    s->ctrl = 0;
    memset(s->cmd, 0, sizeof(s->cmd));
    memset(s->data, 0, sizeof(s->data));
    ak_i2c_update_irq(s);
}

static const Property ak_i2c_properties[] = {
    DEFINE_PROP_UINT32("layout", AkI2cState, layout, 1),
};

static void ak_i2c_init(Object *obj)
{
    AkI2cState *s = AK_I2C(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &ak_i2c_ops, s, TYPE_AK_I2C,
                          0x10000);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    s->bus = i2c_init_bus(DEVICE(obj), "i2c");
}

static int ak_i2c_post_load(void *opaque, int version_id)
{
    AkI2cState *s = opaque;

    /*
     * Layout 3: a message held across the snapshot (bit 23) goes on with
     * the devices at its address; they were addressed before it was taken
     * and keep their own transfer state.
     */
    s->ntgt = 0;
    if (s->layout == 3 && s->in_transfer) {
        BusChild *kid;

        s->tgt_addr = (s->cmd[0] & 0xFF) >> 1;
        QTAILQ_FOREACH(kid, &BUS(s->bus)->children, sibling) {
            I2CSlave *d = I2C_SLAVE(kid->child);

            if (d->address == s->tgt_addr && s->ntgt < AK_I2C_TARGETS) {
                s->tgt[s->ntgt++] = d;
            }
        }
        s->in_transfer = s->ntgt > 0;
    }
    ak_i2c_update_irq(s);
    return 0;
}

static const VMStateDescription vmstate_ak_i2c = {
    .name = TYPE_AK_I2C,
    .version_id = 2,
    .minimum_version_id = 1,
    .post_load = ak_i2c_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(ctrl, AkI2cState),
        VMSTATE_UINT32_ARRAY(cmd, AkI2cState, 4),
        VMSTATE_UINT8_ARRAY(data, AkI2cState, AK_I2C_DATA),
        VMSTATE_BOOL(in_transfer, AkI2cState),
        VMSTATE_UINT32_V(status, AkI2cState, 2),
        VMSTATE_BOOL_V(addr_pending, AkI2cState, 2),
        VMSTATE_UINT32_ARRAY_V(regs, AkI2cState, V3_REGS / 4, 2),
        VMSTATE_END_OF_LIST()
    }
};

static void ak_i2c_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->vmsd = &vmstate_ak_i2c;
    device_class_set_legacy_reset(dc, ak_i2c_reset);
    device_class_set_props(dc, ak_i2c_properties);
}

static const TypeInfo ak_i2c_info = {
    .name          = TYPE_AK_I2C,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(AkI2cState),
    .instance_init = ak_i2c_init,
    .class_init    = ak_i2c_class_init,
};

static void ak_i2c_register_types(void)
{
    type_register_static(&ak_i2c_info);
}

type_init(ak_i2c_register_types)
