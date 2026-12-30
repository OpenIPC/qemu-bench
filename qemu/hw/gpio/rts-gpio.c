/*
 * Realtek RTS3903 GPIO and pin controller (0x18800000).
 *
 * GPIO 0-7 have a bank of their own at 0x00; GPIO 8-30 share pins with
 * other functions and sit in a second bank at 0x4c, whose interrupts are
 * split over two register pairs (8-22, then 23-30).  An interrupt register
 * holds falling edges in bits 15:0 and rising ones in 31:16.  The data
 * register reads the pins.  From the vendor kernel's pinctrl-rts.c.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"

#define TYPE_RTS_GPIO "rts-gpio"
OBJECT_DECLARE_SIMPLE_TYPE(RtsGpioState, RTS_GPIO)

#define GPIO_PINS       31
#define GPIO_BANK0      8
#define GPIO_SIZE       0x100

#define R_OE            0x00
#define R_DATA          0x08
#define R_INT_EN        0x0c
#define R_INT_FLAG      0x10
#define R_SHARE_OE      0x50
#define R_SHARE_DATA    0x58
#define R_SHARE_INT_EN  0x5c
#define R_SHARE_FLAG    0x60
#define R_SHARE_INT_EN1 0x74
#define R_SHARE_FLAG1   0x78

struct RtsGpioState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq out[GPIO_PINS];

    uint32_t regs[GPIO_SIZE / 4];
    uint32_t data;              /* output latch */
    uint32_t oe;
    uint32_t level;             /* what drives the inputs */
    uint32_t pins;
    uint32_t in_reset;
};

/* The interrupt pairs: first pin and pins held */
static const struct {
    uint8_t first, count, en, flag;
} gpio_int[] = {
    { 0, 8, R_INT_EN, R_INT_FLAG },
    { 8, 15, R_SHARE_INT_EN, R_SHARE_FLAG },
    { 23, 8, R_SHARE_INT_EN1, R_SHARE_FLAG1 },
};

static void rts_gpio_update(RtsGpioState *s)
{
    uint32_t pins = (s->data & s->oe) | (s->level & ~s->oe);
    uint32_t diff = pins ^ s->pins;
    bool irq = false;

    s->pins = pins;
    for (int i = 0; i < ARRAY_SIZE(gpio_int); i++) {
        uint32_t *flag = &s->regs[gpio_int[i].flag / 4];
        uint32_t edge = extract32(diff, gpio_int[i].first,
                                  gpio_int[i].count);
        uint32_t now = pins >> gpio_int[i].first;

        *flag |= (edge & ~now) | (edge & now) << 16;
        irq |= *flag & s->regs[gpio_int[i].en / 4];
    }
    for (int i = 0; i < GPIO_PINS; i++) {
        if (diff & s->oe & (1u << i)) {
            qemu_set_irq(s->out[i], extract32(pins, i, 1));
        }
    }
    qemu_set_irq(s->irq, irq);
}

static void rts_gpio_set(void *opaque, int n, int level)
{
    RtsGpioState *s = opaque;

    s->level = deposit32(s->level, n, 1, !!level);
    rts_gpio_update(s);
}

static uint64_t rts_gpio_read(void *opaque, hwaddr addr, unsigned size)
{
    RtsGpioState *s = opaque;

    switch (addr) {
    case R_DATA:
        return extract32(s->pins, 0, GPIO_BANK0);
    case R_SHARE_DATA:
        return s->pins >> GPIO_BANK0;
    default:
        return s->regs[addr / 4];
    }
}

static void rts_gpio_write(void *opaque, hwaddr addr, uint64_t val,
                           unsigned size)
{
    RtsGpioState *s = opaque;
    uint32_t mask = MAKE_64BIT_MASK(0, GPIO_PINS);

    switch (addr) {
    case R_INT_FLAG:
    case R_SHARE_FLAG:
    case R_SHARE_FLAG1:
        s->regs[addr / 4] &= ~val;
        break;
    case R_DATA:
        s->data = deposit32(s->data, 0, GPIO_BANK0, val);
        break;
    case R_SHARE_DATA:
        s->data = (s->data & 0xff) | ((val << GPIO_BANK0) & mask);
        break;
    default:
        s->regs[addr / 4] = val;
        break;
    }
    s->oe = ((s->regs[R_SHARE_OE / 4] << GPIO_BANK0) & mask) |
            (s->regs[R_OE / 4] & 0xff);
    rts_gpio_update(s);
}

static const MemoryRegionOps rts_gpio_ops = {
    .read = rts_gpio_read,
    .write = rts_gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static void rts_gpio_reset(DeviceState *dev)
{
    RtsGpioState *s = RTS_GPIO(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->data = 0;
    s->oe = 0;
    s->level = s->pins = s->in_reset;
    qemu_irq_lower(s->irq);
}

static void rts_gpio_realize(DeviceState *dev, Error **errp)
{
    RtsGpioState *s = RTS_GPIO(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &rts_gpio_ops, s,
                          TYPE_RTS_GPIO, GPIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);
    qdev_init_gpio_in(dev, rts_gpio_set, GPIO_PINS);
    qdev_init_gpio_out(dev, s->out, GPIO_PINS);
}

static const Property rts_gpio_props[] = {
    /* Pulled up: keys, the reset button among them, read as released */
    DEFINE_PROP_UINT32("inputs", RtsGpioState, in_reset, 0x7fffffff),
};

static void rts_gpio_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rts_gpio_realize;
    device_class_set_legacy_reset(dc, rts_gpio_reset);
    device_class_set_props(dc, rts_gpio_props);
}

static const TypeInfo rts_gpio_info = {
    .name = TYPE_RTS_GPIO,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RtsGpioState),
    .class_init = rts_gpio_class_init,
};

static void rts_gpio_register(void)
{
    type_register_static(&rts_gpio_info);
}

type_init(rts_gpio_register)
