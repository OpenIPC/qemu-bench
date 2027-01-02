/*
 * Anyka AK39xx GPIO controller.
 *
 * Up to 96 pins in three 32-bit banks, each register a bank every 4 bytes
 * (kernel mach-ak39 gpio.h, U-Boot drivers/gpio/ak39_gpio.c):
 *
 *   0x00 DIR (1 = output)   0x0C OUT   0x18 IN
 *   0x24 interrupt enable   0x30 mode (1 = edge)   0x3C polarity (1 = low /
 *   falling)                0x48 edge status
 *
 * The AK3918EV300L, AV100 and AV130 ("aspen": kernel drivers/pinctrl/
 * anyka/ak_3918av100_pinctrl.c, the same file in the AnyCloud39AV130 SDK)
 * have five banks, so each register group is 0x14 bytes: DIR 0x00, OUT
 * 0x14, IN 0x28, interrupt enable 0x3C, mode 0x50, polarity 0x64, edge
 * status 0x78, double-edge enable 0x8C; banks=5 selects it.  With the
 * three-bank spacing the kernel's OUT writes for pads 0..31 (0x14) landed
 * in bank 2's OUT, and a sensor's reset never rose (OpenIPC/firmware#3312).
 *
 * Nothing drives the pins from outside, so an input reads what its pull-up
 * gives it, 1, unless input-low (a mask of pins 0..63) or input-low-hi
 * (pins 64..127) names it: that is "button not pressed" and "no SD card"
 * (both active low on the boards seen), and a pad the board pulls down.  The kernel's level interrupts are compared against that level;
 * edges never happen.
 *
 * Each pin is also an output line carrying its level, for things wired to
 * a GPIO: the EV330 kernels drive the boot flash's chip select on GPIO 25
 * (cs-gpios in its device tree).  The lines are set one at a time, so a
 * consumer of two of them sees a state in between that the silicon -- the
 * bits of one register -- never shows; "commit" pulses once every line of a
 * write is set, for a consumer that judges pins together (the IR-cut coil
 * bridge in ak-isp.c).
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_AK_GPIO "ak-gpio"
OBJECT_DECLARE_SIMPLE_TYPE(AkGpioState, AK_GPIO)

#define AK_GPIO_BANKS   5               /* at most: the aspen layout */
#define AK_GPIO_PINS    (32 * AK_GPIO_BANKS)

enum {
    R_DIR = 0, R_OUT, R_IN, R_INTEN, R_MODE, R_POL, R_EDGE, R_DBLEDGE, R_NUM
};

struct AkGpioState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq out[AK_GPIO_PINS];
    qemu_irq commit;            /* every out[] is set: pulsed after each update */

    uint32_t regs[R_NUM][AK_GPIO_BANKS];
    uint64_t input_low;
    uint64_t input_low_hi;      /* pins 64..127 */
    uint32_t banks;             /* 3, or 5 on the aspen parts */
    /* migration: version 1's 7 x 3 registers, and whether a stream had
     * the five-bank set (subsection) */
    uint32_t legacy[R_DBLEDGE][3];
    bool all_loaded;
};

/* The register and bank an offset addresses; false past the last group */
static bool ak_gpio_decode(AkGpioState *s, hwaddr offset, unsigned *r,
                           unsigned *b)
{
    unsigned stride = 4 * s->banks;

    *r = offset / stride;
    *b = (offset % stride) / 4;
    /* the three-bank part has no double-edge group */
    return *r < (s->banks == 5 ? R_NUM : R_DBLEDGE);
}

static uint32_t ak_gpio_level(AkGpioState *s, int b)
{
    uint32_t in = b < 2 ? ~(uint32_t)(s->input_low >> (32 * b)) :
                  b < 4 ? ~(uint32_t)(s->input_low_hi >> (32 * (b - 2))) :
                  0xFFFFFFFF;

    return (s->regs[R_DIR][b] & s->regs[R_OUT][b]) |
           (~s->regs[R_DIR][b] & in);
}

static void ak_gpio_update(AkGpioState *s)
{
    bool level = false;
    int b, n;

    for (b = 0; b < s->banks; b++) {
        uint32_t v = ak_gpio_level(s, b);

        for (n = 0; n < 32; n++) {
            qemu_set_irq(s->out[32 * b + n], (v >> n) & 1);
        }
        uint32_t active = v ^ s->regs[R_POL][b];
        uint32_t pend = (~s->regs[R_MODE][b] & active) |
                        (s->regs[R_MODE][b] & s->regs[R_EDGE][b]);

        level |= !!(pend & s->regs[R_INTEN][b]);
    }
    qemu_set_irq(s->irq, level);
    qemu_irq_pulse(s->commit);
}

static uint64_t ak_gpio_read(void *opaque, hwaddr offset, unsigned size)
{
    AkGpioState *s = opaque;
    unsigned r, b;

    if (!ak_gpio_decode(s, offset, &r, &b)) {
        qemu_log_mask(LOG_UNIMP, "ak-gpio: read of 0x%03" HWADDR_PRIx "\n",
                      offset);
        return 0;
    }
    if (r == R_IN) {
        return ak_gpio_level(s, b);
    }
    return s->regs[r][b];
}

static void ak_gpio_write(void *opaque, hwaddr offset, uint64_t val,
                          unsigned size)
{
    AkGpioState *s = opaque;
    unsigned r, b;

    if (!ak_gpio_decode(s, offset, &r, &b)) {
        qemu_log_mask(LOG_UNIMP, "ak-gpio: write 0x%08" PRIx64 " to 0x%03"
                      HWADDR_PRIx "\n", val, offset);
        return;
    }
    switch (r) {
    case R_IN:
        return;
    case R_EDGE:
        s->regs[R_EDGE][b] &= ~val;
        break;
    default:
        s->regs[r][b] = val;
        break;
    }
    ak_gpio_update(s);
}

static const MemoryRegionOps ak_gpio_ops = {
    .read = ak_gpio_read,
    .write = ak_gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void ak_gpio_reset(DeviceState *dev)
{
    AkGpioState *s = AK_GPIO(dev);

    memset(s->regs, 0, sizeof(s->regs));
    ak_gpio_update(s);
}

static void ak_gpio_init(Object *obj)
{
    AkGpioState *s = AK_GPIO(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &ak_gpio_ops, s, TYPE_AK_GPIO,
                          0x10000);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    qdev_init_gpio_out(DEVICE(obj), s->out, AK_GPIO_PINS);
    qdev_init_gpio_out_named(DEVICE(obj), &s->commit, "commit", 1);
}

static const Property ak_gpio_properties[] = {
    DEFINE_PROP_UINT64("input-low", AkGpioState, input_low, 0),
    DEFINE_PROP_UINT64("input-low-hi", AkGpioState, input_low_hi, 0),
    DEFINE_PROP_UINT32("banks", AkGpioState, banks, 3),
};

static void ak_gpio_realize(DeviceState *dev, Error **errp)
{
    AkGpioState *s = AK_GPIO(dev);

    if (s->banks != 3 && s->banks != 5) {
        error_setg(errp, "ak-gpio: banks is 3 or 5");
    }
}

/*
 * The stream keeps version 1's layout, seven register groups of three
 * banks, so older snapshots of the three-bank parts still load; the aspen
 * parts' five banks and double-edge group travel in a subsection.
 */
static int ak_gpio_pre_save(void *opaque)
{
    AkGpioState *s = opaque;

    for (int r = 0; r < R_DBLEDGE; r++) {
        for (int b = 0; b < 3; b++) {
            s->legacy[r][b] = s->regs[r][b];
        }
    }
    return 0;
}

static int ak_gpio_pre_load(void *opaque)
{
    AK_GPIO(opaque)->all_loaded = false;
    return 0;
}

static int ak_gpio_post_load(void *opaque, int version_id)
{
    AkGpioState *s = opaque;

    if (!s->all_loaded) {
        memset(s->regs, 0, sizeof(s->regs));
        for (int r = 0; r < R_DBLEDGE; r++) {
            for (int b = 0; b < 3; b++) {
                s->regs[r][b] = s->legacy[r][b];
            }
        }
    }
    ak_gpio_update(s);
    return 0;
}

static bool ak_gpio_all_needed(void *opaque)
{
    return AK_GPIO(opaque)->banks > 3;
}

static int ak_gpio_all_post_load(void *opaque, int version_id)
{
    AK_GPIO(opaque)->all_loaded = true;
    return 0;
}

static const VMStateDescription vmstate_ak_gpio_all = {
    .name = TYPE_AK_GPIO "/banks5",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = ak_gpio_all_needed,
    .post_load = ak_gpio_all_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_2DARRAY(regs, AkGpioState, R_NUM, AK_GPIO_BANKS),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_ak_gpio = {
    .name = TYPE_AK_GPIO,
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = ak_gpio_pre_save,
    .pre_load = ak_gpio_pre_load,
    .post_load = ak_gpio_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_2DARRAY(legacy, AkGpioState, R_DBLEDGE, 3),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_ak_gpio_all,
        NULL
    }
};

static void ak_gpio_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->vmsd = &vmstate_ak_gpio;
    dc->realize = ak_gpio_realize;
    device_class_set_legacy_reset(dc, ak_gpio_reset);
    device_class_set_props(dc, ak_gpio_properties);
}

static const TypeInfo ak_gpio_info = {
    .name          = TYPE_AK_GPIO,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(AkGpioState),
    .instance_init = ak_gpio_init,
    .class_init    = ak_gpio_class_init,
};

static void ak_gpio_register_types(void)
{
    type_register_static(&ak_gpio_info);
}

type_init(ak_gpio_register_types)
