/*
 * Novatek NA51055 / NA51089 GPIO controller.
 *
 * plat-na51089/nvt-gpio.h and drivers/gpio/gpio-nvt-na51089.c.  Pins are
 * numbered in groups of 32, one register word per group: C_GPIO at 0,
 * P 0x20, S 0x40, L 0x60, D 0x80, H 0xA0, A 0xC0, DSI 0xE0.
 *
 *   0x00..0x1C DATA   pad level (writes set the output latch)
 *   0x20..0x3C DIR    1 = output
 *   0x40..0x5C SET    write 1s to drive high
 *   0x60..0x7C CLR    write 1s to drive low
 *   0x80 STS_CPU      interrupt status, write 1 to clear
 *   0x90 INTEN_CPU    0xA0 INT_TYPE (1 level) 0xA4 INT_POL (1 low/falling)
 *   0xA8 EDGE_TYPE    1 = both edges
 *   0xC0..0xE8        the same for the eight DGPIO lines
 *
 * Only 40 pins can interrupt: status bit n stands for the pin in
 * nvt_gpio_irq_table[n] (bits 32..39 being DGPIO bits 0..7).  All of them
 * share one GIC line.
 *
 * "layout" 1 is NA51103 (plat-na51103_a32/nvt-gpio.h, gpio-nvt.c): twelve
 * words per array, so
 *
 *   0x00..0x2C DATA   0x30..0x5C DIR   0x60..0x8C SET   0x90..0xBC CLR
 *   0xC0..0xCC STS_CPU1   0xD0..0xDC STS_CPU2   (write 1 to clear)
 *   0x100..0x10C INTEN_CPU1   0x110..0x11C INTEN_CPU2
 *   0x120 INT_TYPE   0x130 INT_POL   0x140 EDGE_TYPE   (4 words each)
 *   0x150 / 0x160 TO_CPU1 / TO_CPU2 (stored only)
 *
 * with pins C_GPIO 0, J 0x20, P 0x40, E 0x60, D 0x80, S 0xA0 and 99
 * interrupt sources, bit n of the four-word arrays standing for the pin in
 * its nvt_gpio_irq_table[n].  A source sets its bit in both CPUs' status;
 * the one GIC line is up while either CPU has a status bit enabled.
 *
 * GPIO lines, by pin number: "in" 0..255 drive the pads of input pins;
 * "out" 0..255 are the pad drivers, the latch while a pin is an output
 * and low while it is an input.
 *
 * "pull-up" lists the pins with a pull-up on the board, the open-drain
 * lines (bit-banged I2C, 1-Wire) whose drivers release a line by making
 * the pin an input: such a pin's "out" line is high while it is an input,
 * so it carries what the SoC puts on the wire (low or released), and its
 * pad reads high until something drives its "in" line low.
 *
 * "read" 0..7 go high just before the CPU reads a bank's DATA word and low
 * after it: the moment the SoC samples those pads, for a device that
 * drives a line until then (or starts to).
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/irq.h"
#include "hw/qdev-core.h"
#include "hw/qdev-properties.h"
#include "qapi/error.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_NVT_GPIO "nvt-gpio"
OBJECT_DECLARE_SIMPLE_TYPE(NvtGpioState, NVT_GPIO)

#define NVT_GPIO_BANKS      8
#define NVT_GPIO_PINS       (NVT_GPIO_BANKS * 32)

#define NVT_GPIO_LAYOUT_NA51089  0
#define NVT_GPIO_LAYOUT_NA51103  1

#define GPIO_REGS_END       0x200   /* interrupt words, either layout */

typedef struct NvtGpioLayout {
    hwaddr words;           /* words in DATA, DIR, SET and CLR each */
    hwaddr sts[2];          /* status, write 1 to clear (0: none) */
    hwaddr inten[2];        /* enables matching sts[] */
    hwaddr int_type;        /* 1 = level */
    hwaddr int_pol;         /* 1 = low / falling */
    hwaddr edge_type;       /* 1 = both edges */
    hwaddr istride;         /* from one interrupt word to the next */
    hwaddr end;             /* first offset past the registers */
    int nints;
    const uint8_t *int_pin;
} NvtGpioLayout;

#define C_GPIO(p)   (p)
#define P_GPIO(p)   ((p) + 0x20)
#define S_GPIO(p)   ((p) + 0x40)
#define L_GPIO(p)   ((p) + 0x60)
#define D_GPIO(p)   ((p) + 0x80)
#define H_GPIO(p)   ((p) + 0xA0)
#define DSI_GPIO(p) ((p) + 0xE0)

/* gpio-nvt-na51089.c nvt_gpio_irq_table */
static const uint8_t nvt_gpio_int_pin[40] = {
    C_GPIO(3),   C_GPIO(5),   C_GPIO(7),   C_GPIO(9),   C_GPIO(12),
    C_GPIO(14),  C_GPIO(16),  C_GPIO(18),  C_GPIO(20),  C_GPIO(22),
    H_GPIO(0),   H_GPIO(11),  S_GPIO(1),   S_GPIO(4),   S_GPIO(6),
    S_GPIO(8),   S_GPIO(2),   P_GPIO(3),   P_GPIO(7),   P_GPIO(8),
    P_GPIO(9),   P_GPIO(11),  P_GPIO(20),  P_GPIO(17),  P_GPIO(18),
    P_GPIO(24),  DSI_GPIO(1), DSI_GPIO(6), DSI_GPIO(10), L_GPIO(4),
    L_GPIO(8),   L_GPIO(0),   D_GPIO(0),   D_GPIO(1),   D_GPIO(2),
    D_GPIO(3),   D_GPIO(4),   D_GPIO(5),   D_GPIO(6),   D_GPIO(7),
};

/* plat-na51103_a32/nvt-gpio-internal.h nvt_gpio_irq_table */
#define N3_C(p)     (p)
#define N3_J(p)     ((p) + 0x20)
#define N3_P(p)     ((p) + 0x40)
#define N3_E(p)     ((p) + 0x60)
#define N3_D(p)     ((p) + 0x80)
#define N3_S(p)     ((p) + 0xA0)

static const uint8_t na51103_int_pin[] = {
    N3_C(3),  N3_C(5),  N3_C(7),
    N3_J(0),  N3_J(1),  N3_J(2),  N3_J(3),  N3_J(4),
    N3_P(0),  N3_P(1),  N3_P(2),  N3_P(3),  N3_P(5),
    N3_P(6),  N3_P(7),  N3_P(8),  N3_P(9),  N3_P(10), N3_P(11),
    N3_P(12), N3_P(14), N3_P(15), N3_P(16), N3_P(17),
    N3_P(18), N3_P(19), N3_P(20), N3_P(21), N3_P(23),
    N3_P(24), N3_P(25), N3_P(26),
    N3_D(0),  N3_D(1),  N3_D(2),  N3_D(3),  N3_D(4),  N3_D(5),
    N3_D(6),  N3_D(7),  N3_D(8),  N3_D(9),
    N3_E(0),  N3_E(1),  N3_E(2),  N3_E(3),  N3_E(4),  N3_E(5),
    N3_E(6),  N3_E(7),  N3_E(8),  N3_E(9),  N3_E(10), N3_E(11),
    N3_E(12), N3_E(13), N3_E(14), N3_E(15),
    N3_S(0),  N3_S(1),  N3_S(2),  N3_S(3),  N3_S(4),  N3_S(5),
    N3_S(6),  N3_S(7),  N3_S(8),  N3_S(9),  N3_S(10), N3_S(11),
    N3_S(12), N3_S(13), N3_S(14), N3_S(15), N3_S(16), N3_S(17),
    N3_S(18), N3_S(19), N3_S(20), N3_S(21), N3_S(22), N3_S(23),
    N3_S(24), N3_S(25), N3_S(26), N3_S(27), N3_S(28), N3_S(29),
    N3_S(30), N3_S(31), N3_S(32), N3_S(33), N3_S(34), N3_S(35),
    N3_P(27), N3_P(28), N3_P(29), N3_P(30), N3_P(31),
};

static const NvtGpioLayout nvt_gpio_layouts[] = {
    /* The GPIO word at 0x80.., the DGPIO one (eight lines) 0x40 on. */
    [NVT_GPIO_LAYOUT_NA51089] = {
        .words = 8, .sts = { 0x80 }, .inten = { 0x90 },
        .int_type = 0xA0, .int_pol = 0xA4, .edge_type = 0xA8,
        .istride = 0x40, .end = 0x100,
        .nints = ARRAY_SIZE(nvt_gpio_int_pin), .int_pin = nvt_gpio_int_pin,
    },
    [NVT_GPIO_LAYOUT_NA51103] = {
        .words = 12, .sts = { 0xC0, 0xD0 }, .inten = { 0x100, 0x110 },
        .int_type = 0x120, .int_pol = 0x130, .edge_type = 0x140,
        .istride = 4, .end = 0x170,
        .nints = ARRAY_SIZE(na51103_int_pin), .int_pin = na51103_int_pin,
    },
};

struct NvtGpioState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq out[NVT_GPIO_PINS];
    qemu_irq read[NVT_GPIO_BANKS];      /* a bank's pads sampled */
    uint8_t layout;
    const NvtGpioLayout *l;
    uint32_t n_pull_up;
    uint8_t *pull_up_pins;
    uint32_t pull_up[NVT_GPIO_BANKS];   /* from pull_up_pins */

    uint32_t latch[NVT_GPIO_BANKS];
    uint32_t dir[NVT_GPIO_BANKS];
    uint32_t input[NVT_GPIO_BANKS];
    uint32_t pad[NVT_GPIO_BANKS];       /* last level seen, for edges */
    uint32_t driven[NVT_GPIO_BANKS];    /* what the "out" lines carry */
    /* The interrupt words, by offset */
    uint32_t regs[GPIO_REGS_END / 4];
};

static uint32_t nvt_gpio_level(NvtGpioState *s, int bank)
{
    return (s->latch[bank] & s->dir[bank]) | (s->input[bank] & ~s->dir[bank]);
}

static uint32_t *nvt_gpio_ireg(NvtGpioState *s, int n, hwaddr base)
{
    return &s->regs[(base + (n / 32) * s->l->istride) / 4];
}

static void nvt_gpio_update_irq(NvtGpioState *s)
{
    const NvtGpioLayout *l = s->l;
    bool level = false;
    int c, w;

    for (c = 0; c < 2 && l->sts[c]; c++) {
        for (w = 0; w * 32 < l->nints; w++) {
            level |= (s->regs[(l->sts[c] + w * l->istride) / 4] &
                      s->regs[(l->inten[c] + w * l->istride) / 4]) != 0;
        }
    }
    qemu_set_irq(s->irq, level);
}

static bool nvt_gpio_is_sts(NvtGpioState *s, hwaddr offset)
{
    const NvtGpioLayout *l = s->l;
    int c, w;

    for (c = 0; c < 2 && l->sts[c]; c++) {
        for (w = 0; w * 32 < l->nints; w++) {
            if (offset == l->sts[c] + w * l->istride) {
                return true;
            }
        }
    }
    return false;
}

/*
 * The "out" lines: the latch of an output pin, low for an input, high for
 * an input with a board pull-up (released).
 */
static void nvt_gpio_drive(NvtGpioState *s)
{
    int b, n;

    for (b = 0; b < NVT_GPIO_BANKS; b++) {
        const uint32_t drive = (s->latch[b] & s->dir[b]) |
                               (s->pull_up[b] & ~s->dir[b]);
        const uint32_t changed = drive ^ s->driven[b];

        s->driven[b] = drive;
        for (n = 0; n < 32; n++) {
            if (changed & (1u << n)) {
                qemu_set_irq(s->out[b * 32 + n], (drive >> n) & 1);
            }
        }
    }
}

/* Latch interrupt status from pad changes, then drive outputs. */
static void nvt_gpio_update(NvtGpioState *s)
{
    uint32_t level[NVT_GPIO_BANKS];
    int b, c, n;

    for (b = 0; b < NVT_GPIO_BANKS; b++) {
        level[b] = nvt_gpio_level(s, b);
    }

    for (n = 0; n < s->l->nints; n++) {
        const int pin = s->l->int_pin[n];
        const uint32_t bit = 1u << (n & 31);
        const bool now = level[pin / 32] & (1u << (pin % 32));
        const bool was = s->pad[pin / 32] & (1u << (pin % 32));
        const bool low = *nvt_gpio_ireg(s, n, s->l->int_pol) & bit;
        bool fire;

        if (*nvt_gpio_ireg(s, n, s->l->int_type) & bit) {
            fire = now != low;
        } else if (*nvt_gpio_ireg(s, n, s->l->edge_type) & bit) {
            fire = now != was;
        } else {
            fire = now != was && now != low;
        }
        if (fire) {
            for (c = 0; c < 2 && s->l->sts[c]; c++) {
                *nvt_gpio_ireg(s, n, s->l->sts[c]) |= bit;
            }
        }
    }

    for (b = 0; b < NVT_GPIO_BANKS; b++) {
        s->pad[b] = level[b];
    }
    nvt_gpio_drive(s);
    nvt_gpio_update_irq(s);
}

/*
 * DATA, DIR, SET and CLR: which of the four arrays an offset is in, or -1,
 * and its word; words past the pins the model keeps read 0.
 */
static int nvt_gpio_array(NvtGpioState *s, hwaddr offset, int *bank)
{
    const hwaddr span = s->l->words * 4;

    if (offset >= 4 * span) {
        return -1;
    }
    *bank = (offset % span) / 4;
    return offset / span;
}

enum { ARR_DATA, ARR_DIR, ARR_SET, ARR_CLR };

static uint64_t nvt_gpio_read(void *opaque, hwaddr offset, unsigned size)
{
    NvtGpioState *s = opaque;
    int bank;

    uint32_t v;

    switch (nvt_gpio_array(s, offset, &bank)) {
    case ARR_DATA:
        if (bank >= NVT_GPIO_BANKS) {
            return 0;
        }
        qemu_irq_raise(s->read[bank]);
        v = nvt_gpio_level(s, bank);
        qemu_irq_lower(s->read[bank]);
        return v;
    case ARR_DIR:
        return bank < NVT_GPIO_BANKS ? s->dir[bank] : 0;
    case ARR_SET:
    case ARR_CLR:
        return 0;
    default:
        return offset < s->l->end ? s->regs[offset / 4] : 0;
    }
}

static void nvt_gpio_write(void *opaque, hwaddr offset, uint64_t val,
                           unsigned size)
{
    NvtGpioState *s = opaque;
    int bank;
    int arr = nvt_gpio_array(s, offset, &bank);

    if (arr >= 0 && bank >= NVT_GPIO_BANKS) {
        return;     /* a word with no pins behind it */
    }
    switch (arr) {
    case ARR_DATA:
        s->latch[bank] = val;
        break;
    case ARR_DIR:
        s->dir[bank] = val;
        break;
    case ARR_SET:
        s->latch[bank] |= val;
        break;
    case ARR_CLR:
        s->latch[bank] &= ~val;
        break;
    default:
        if (offset >= s->l->end) {
            qemu_log_mask(LOG_GUEST_ERROR, "nvt-gpio: write 0x%08" PRIx64
                          " to 0x%03" HWADDR_PRIx "\n", val, offset);
            return;
        }
        if (nvt_gpio_is_sts(s, offset)) {
            s->regs[offset / 4] &= ~val;
        } else {
            s->regs[offset / 4] = val;
        }
        break;
    }
    nvt_gpio_update(s);
}

static const MemoryRegionOps nvt_gpio_ops = {
    .read = nvt_gpio_read,
    .write = nvt_gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void nvt_gpio_set_input(void *opaque, int line, int level)
{
    NvtGpioState *s = opaque;
    const uint32_t bit = 1u << (line % 32);

    if (level) {
        s->input[line / 32] |= bit;
    } else {
        s->input[line / 32] &= ~bit;
    }
    nvt_gpio_update(s);
}

static void nvt_gpio_reset(DeviceState *dev)
{
    NvtGpioState *s = NVT_GPIO(dev);

    /*
     * Every pin comes out of reset an input: release what was driven
     * (a pin with a pull-up goes, or stays, high).
     */
    memset(s->latch, 0, sizeof(s->latch));
    memset(s->dir, 0, sizeof(s->dir));
    memset(s->regs, 0, sizeof(s->regs));
    memcpy(s->pad, s->input, sizeof(s->pad));
    nvt_gpio_drive(s);
    qemu_irq_lower(s->irq);
}

static void nvt_gpio_init(Object *obj)
{
    NvtGpioState *s = NVT_GPIO(obj);
    DeviceState *dev = DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &nvt_gpio_ops, s, TYPE_NVT_GPIO,
                          0x10000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_in_named(dev, nvt_gpio_set_input, "in", NVT_GPIO_PINS);
    qdev_init_gpio_out_named(dev, s->out, "out", NVT_GPIO_PINS);
    qdev_init_gpio_out_named(dev, s->read, "read", NVT_GPIO_BANKS);
}

static void nvt_gpio_realize(DeviceState *dev, Error **errp)
{
    NvtGpioState *s = NVT_GPIO(dev);
    uint32_t n;

    if (s->layout >= ARRAY_SIZE(nvt_gpio_layouts)) {
        error_setg(errp, "nvt-gpio: no layout %u", s->layout);
        return;
    }
    s->l = &nvt_gpio_layouts[s->layout];
    for (n = 0; n < s->n_pull_up; n++) {
        const unsigned pin = s->pull_up_pins[n];

        s->pull_up[pin / 32] |= 1u << (pin % 32);
        s->input[pin / 32] |= 1u << (pin % 32);    /* released: high */
    }
}

static const Property nvt_gpio_properties[] = {
    DEFINE_PROP_UINT8("layout", NvtGpioState, layout, NVT_GPIO_LAYOUT_NA51089),
    DEFINE_PROP_ARRAY("pull-up", NvtGpioState, n_pull_up, pull_up_pins,
                      qdev_prop_uint8, uint8_t),
};

/* NA51103's interrupt words past 0x100, which NA51089 does not have */
static bool nvt_gpio_hi_needed(void *opaque)
{
    NvtGpioState *s = opaque;

    return s->l->end > 0x100;
}

static const VMStateDescription vmstate_nvt_gpio_hi = {
    .name = TYPE_NVT_GPIO "/regs-hi",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = nvt_gpio_hi_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_SUB_ARRAY(regs, NvtGpioState, 0x100 / 4,
                                 (GPIO_REGS_END - 0x100) / 4),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_nvt_gpio = {
    .name = TYPE_NVT_GPIO,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(latch, NvtGpioState, NVT_GPIO_BANKS),
        VMSTATE_UINT32_ARRAY(dir, NvtGpioState, NVT_GPIO_BANKS),
        VMSTATE_UINT32_ARRAY(input, NvtGpioState, NVT_GPIO_BANKS),
        VMSTATE_UINT32_ARRAY(pad, NvtGpioState, NVT_GPIO_BANKS),
        VMSTATE_UINT32_ARRAY(driven, NvtGpioState, NVT_GPIO_BANKS),
        VMSTATE_UINT32_SUB_ARRAY(regs, NvtGpioState, 0, 0x100 / 4),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_nvt_gpio_hi,
        NULL
    }
};

static void nvt_gpio_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, nvt_gpio_reset);
    dc->realize = nvt_gpio_realize;
    dc->vmsd = &vmstate_nvt_gpio;
    device_class_set_props(dc, nvt_gpio_properties);
}

static const TypeInfo nvt_gpio_info = {
    .name = TYPE_NVT_GPIO,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NvtGpioState),
    .instance_init = nvt_gpio_init,
    .class_init = nvt_gpio_class_init,
};

static void nvt_gpio_register_types(void)
{
    type_register_static(&nvt_gpio_info);
}

type_init(nvt_gpio_register_types)
