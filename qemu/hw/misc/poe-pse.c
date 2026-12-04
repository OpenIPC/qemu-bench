/*
 * PoE PSE controllers of Xiongmai's NVR/DVR boards, as XmPse.ko and
 * libXmDvr drive them (OpenIPC/opennovatek drivers/na51103/docs/
 * board-peripherals.md, "PoE PSE controller"): eight ports each, on a
 * GPIO-I2C bus at 7-bit 0x74 (8-bit 0xE8).
 *
 * "ip808ar", IC Plus IP808AR.  Register 0x00 bit 6 selects page 0 / 1
 * (0x00 reads the same on both); 16-bit values big endian:
 *
 *   page 1  0x01       bits 7:6 system mode (strap): 0 auto, 1 manual
 *           0x03-04    hardware revision 0x808A
 *           0x90+p     port state, bits 4:0: 0 off, 4 detecting, 15
 *                      powered
 *           0x98+p     port control, bits 1:0 = 1 power on
 *   page 0  0xA0+2p    current, 10.2 fixed point mA
 *           0xB0+2p    voltage drop, 12.4 fixed point V (port voltage =
 *                      supply - drop: the supply while the port is off)
 *           0xC0+2p    temperature, 9.4 fixed point degC
 *           0xE0       main supply, 12.4 fixed point V
 *           0xE2, 0xE3 measurement control / polling (storage)
 *
 * "tme7628r", TME7628R; one page, 16-bit values little endian:
 *
 *   0x14+p     bits 2:0 detection (4 good), bits 7:4 class
 *   0x1C, 0x1D bit p: classification done, power good
 *   0x1F-20    2 bits a port: 0 shutdown, 1 manual, 2 semi-auto, 3 auto
 *   0x21..0x23 DC detection / detection / classification enables
 *   0x24, 0x2D ATL mode, class 4+ enable (storage)
 *   0x2C       revision 0xD0
 *   0x33+4p    current, bits 12:3 x 0.978 mA
 *   0x35+4p    voltage, bits 13:4 x 62.25 mV
 *   0xE0+2p    temperature, (raw - 280) / 1.0876 degC
 *
 * The register pointer advances after each byte.  Read-only and computed
 * registers ignore writes; everything else is storage.  A port is powered
 * when the chip enables it (IP808AR: control = 1 in manual mode, or a
 * device in auto mode; TME7628R: any mode but shutdown) and "pd-ports" has
 * a powered device on it (a bit a port, default port 0): such a port draws
 * "pd-ma" (default 120 mA) at the supply ("supply-mv", default 52000 mV)
 * minus 500 mV, at 38 degC.  An enabled port without a device detects.
 *
 * GPIO input "reset" is the chip's active-low reset pin (XmPse's g_aRest,
 * J_GPIO3 on the NA51103 boards: low 100 ms, then high): while it is low
 * the chip does not answer on the bus and its registers return to their
 * power-on values.  Unconnected, the chip runs.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "hw/i2c/i2c.h"
#include "hw/qdev-properties.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_POE_PSE    "poe-pse"
#define TYPE_IP808AR    "ip808ar"
#define TYPE_TME7628R   "tme7628r"
OBJECT_DECLARE_TYPE(PoePseState, PoePseClass, POE_PSE)

#define PSE_PORTS       8
#define PSE_TEMP_C      38
#define PSE_DROP_MV     500

/* IP808AR */
#define IP_PAGE         0x00
#define IP_PAGE_BIT     0x40
#define IP1_MODE        0x01
#define IP1_REV_HI      0x03
#define IP1_REV_LO      0x04
#define IP1_STATUS      0x90
#define IP1_CTL         0x98
#define IP0_CURRENT     0xA0
#define IP0_VDROP       0xB0
#define IP0_TEMP        0xC0
#define IP0_VMAIN       0xE0
#define IP_ST_OFF       0
#define IP_ST_DETECT    4
#define IP_ST_POWERED   15

/* TME7628R */
#define TME_PORT        0x14
#define TME_CLASS_DONE  0x1C
#define TME_POWER_GOOD  0x1D
#define TME_MODE        0x1F
#define TME_REV         0x2C
#define TME_CURRENT     0x33
#define TME_VOLTAGE     0x35
#define TME_TEMP        0xE0
#define TME_DET_GOOD    4
#define TME_PD_CLASS    3

struct PoePseState {
    I2CSlave parent_obj;

    uint8_t regs[2][256];       /* the IP808AR's two pages; [0] TME7628R */
    uint8_t ptr;
    bool addr_phase;
    bool held;                  /* the reset pin low */

    uint8_t pd_ports;
    uint8_t mode;               /* IP808AR system mode strap */
    uint32_t pd_ma;
    uint32_t supply_mv;
};

struct PoePseClass {
    I2CSlaveClass parent_class;
    uint8_t (*read)(PoePseState *s, uint8_t reg);
    void (*write)(PoePseState *s, uint8_t reg, uint8_t v);
};

/* ---- IP808AR ---- */

static int ip808_page(PoePseState *s)
{
    return !!(s->regs[0][IP_PAGE] & IP_PAGE_BIT);
}

static bool ip808_enabled(PoePseState *s, int p)
{
    if (s->mode == 0) {
        return true;                    /* auto: the chip runs the ports */
    }
    return (s->regs[1][IP1_CTL + p] & 3) == 1;
}

static bool ip808_powered(PoePseState *s, int p)
{
    return ip808_enabled(s, p) && (s->pd_ports & (1u << p));
}

static uint16_t ip808_word(PoePseState *s, uint8_t reg)
{
    int p = (reg & 0x0F) / 2;

    switch (reg & 0xF0) {
    case IP0_CURRENT:
        return ip808_powered(s, p) ? s->pd_ma * 4 : 0;
    case IP0_VDROP:
        return ip808_powered(s, p) ? PSE_DROP_MV * 16 / 1000
                                   : s->supply_mv * 16 / 1000;
    case IP0_TEMP:
        return PSE_TEMP_C * 16;
    default:
        return s->supply_mv * 16 / 1000;
    }
}

static uint8_t ip808_read(PoePseState *s, uint8_t reg)
{
    int page = ip808_page(s);

    if (reg == IP_PAGE) {
        return s->regs[0][IP_PAGE];
    }
    if (page == 1) {
        switch (reg) {
        case IP1_MODE:
            return (s->regs[1][reg] & 0x3F) | s->mode << 6;
        case IP1_REV_HI:
            return 0x80;
        case IP1_REV_LO:
            return 0x8A;
        case IP1_STATUS ... IP1_STATUS + PSE_PORTS - 1:
            if (!ip808_enabled(s, reg - IP1_STATUS)) {
                return IP_ST_OFF;
            }
            return ip808_powered(s, reg - IP1_STATUS) ? IP_ST_POWERED
                                                       : IP_ST_DETECT;
        }
    } else if ((reg >= IP0_CURRENT && reg < IP0_TEMP + 2 * PSE_PORTS) ||
               reg == IP0_VMAIN || reg == IP0_VMAIN + 1) {
        uint16_t w = ip808_word(s, reg & ~1);

        return reg & 1 ? w & 0xFF : w >> 8;
    }
    return s->regs[page][reg];
}

static void ip808_write(PoePseState *s, uint8_t reg, uint8_t v)
{
    int page = ip808_page(s);

    if (reg == IP_PAGE) {
        s->regs[0][IP_PAGE] = s->regs[1][IP_PAGE] = v;
        return;
    }
    if (page == 1 && ((reg >= IP1_REV_HI && reg <= IP1_REV_LO) ||
                      (reg >= IP1_STATUS && reg < IP1_STATUS + PSE_PORTS))) {
        return;
    }
    if (page == 0 && ((reg >= IP0_CURRENT && reg < IP0_TEMP + 2 * PSE_PORTS) ||
                      reg == IP0_VMAIN || reg == IP0_VMAIN + 1)) {
        return;
    }
    s->regs[page][reg] = v;
}

/* ---- TME7628R ---- */

static int tme_mode(PoePseState *s, int p)
{
    uint16_t m = s->regs[0][TME_MODE] | s->regs[0][TME_MODE + 1] << 8;

    return (m >> (2 * p)) & 3;
}

static bool tme_powered(PoePseState *s, int p)
{
    return tme_mode(s, p) != 0 && (s->pd_ports & (1u << p));
}

static uint16_t tme_word(PoePseState *s, uint8_t reg)
{
    int p;

    if (reg >= TME_TEMP) {
        return 280 + PSE_TEMP_C * 10876 / 10000;
    }
    p = (reg - TME_CURRENT) / 4;
    if (!tme_powered(s, p)) {
        return 0;
    }
    if ((reg - TME_CURRENT) % 4 == 0) {
        return (s->pd_ma * 1000 / 978) << 3;
    }
    return ((s->supply_mv - PSE_DROP_MV) * 100 / 6225) << 4;
}

/* the first byte of the 16-bit measurement reg is in, or -1 */
static int tme_word_reg(uint8_t reg)
{
    if (reg >= TME_CURRENT && reg < TME_CURRENT + 4 * PSE_PORTS &&
        (reg - TME_CURRENT) % 2 == 0) {
        return reg;
    }
    if (reg > TME_CURRENT && reg < TME_CURRENT + 4 * PSE_PORTS &&
        (reg - TME_CURRENT) % 2 == 1) {
        return reg - 1;
    }
    if (reg >= TME_TEMP && reg < TME_TEMP + 2 * PSE_PORTS) {
        return reg & ~1;
    }
    return -1;
}

static uint8_t tme_read(PoePseState *s, uint8_t reg)
{
    int w = tme_word_reg(reg), p;
    uint8_t bits = 0;

    if (w >= 0) {
        uint16_t v = tme_word(s, w);

        return reg == w ? v & 0xFF : v >> 8;
    }
    switch (reg) {
    case TME_PORT ... TME_PORT + PSE_PORTS - 1:
        p = reg - TME_PORT;
        return tme_powered(s, p) ? TME_DET_GOOD | TME_PD_CLASS << 4 : 0;
    case TME_CLASS_DONE:
    case TME_POWER_GOOD:
        for (p = 0; p < PSE_PORTS; p++) {
            bits |= tme_powered(s, p) << p;
        }
        return bits;
    case TME_REV:
        return 0xD0;
    }
    return s->regs[0][reg];
}

static void tme_write(PoePseState *s, uint8_t reg, uint8_t v)
{
    if (tme_word_reg(reg) >= 0 || reg == TME_REV ||
        (reg >= TME_PORT && reg <= TME_POWER_GOOD)) {
        return;
    }
    s->regs[0][reg] = v;
}

/* ---- I2C ---- */

static int poe_pse_event(I2CSlave *i2c, enum i2c_event event)
{
    PoePseState *s = POE_PSE(i2c);

    if (s->held && (event == I2C_START_SEND || event == I2C_START_RECV)) {
        return -1;              /* in reset: no acknowledge */
    }
    if (event == I2C_START_SEND) {
        s->addr_phase = true;
    }
    return 0;
}

static uint8_t poe_pse_recv(I2CSlave *i2c)
{
    PoePseState *s = POE_PSE(i2c);

    return POE_PSE_GET_CLASS(s)->read(s, s->ptr++);
}

static int poe_pse_send(I2CSlave *i2c, uint8_t data)
{
    PoePseState *s = POE_PSE(i2c);

    if (s->addr_phase) {
        s->ptr = data;
        s->addr_phase = false;
    } else {
        POE_PSE_GET_CLASS(s)->write(s, s->ptr++, data);
    }
    return 0;
}

static void poe_pse_reset(DeviceState *dev)
{
    PoePseState *s = POE_PSE(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->ptr = 0;
    s->addr_phase = false;
}

/* the reset pin: low holds the chip in reset */
static void poe_pse_set_reset(void *opaque, int n, int level)
{
    PoePseState *s = opaque;

    s->held = !level;
    if (s->held) {
        poe_pse_reset(DEVICE(s));
    }
}

static void poe_pse_init(Object *obj)
{
    qdev_init_gpio_in_named(DEVICE(obj), poe_pse_set_reset, "reset", 1);
}

static const Property poe_pse_properties[] = {
    DEFINE_PROP_UINT8("pd-ports", PoePseState, pd_ports, 0x01),
    DEFINE_PROP_UINT8("mode", PoePseState, mode, 1),
    DEFINE_PROP_UINT32("pd-ma", PoePseState, pd_ma, 120),
    DEFINE_PROP_UINT32("supply-mv", PoePseState, supply_mv, 52000),
};

static const VMStateDescription poe_pse_vmstate = {
    .name = TYPE_POE_PSE,
    .version_id = 2,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, PoePseState),
        VMSTATE_UINT8_2DARRAY(regs, PoePseState, 2, 256),
        VMSTATE_UINT8(ptr, PoePseState),
        VMSTATE_BOOL(addr_phase, PoePseState),
        VMSTATE_BOOL_V(held, PoePseState, 2),
        VMSTATE_END_OF_LIST()
    }
};

static void poe_pse_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);

    k->event = poe_pse_event;
    k->recv = poe_pse_recv;
    k->send = poe_pse_send;
    device_class_set_legacy_reset(dc, poe_pse_reset);
    device_class_set_props(dc, poe_pse_properties);
    dc->vmsd = &poe_pse_vmstate;
}

static void ip808ar_class_init(ObjectClass *oc, const void *data)
{
    PoePseClass *pc = POE_PSE_CLASS(oc);

    pc->read = ip808_read;
    pc->write = ip808_write;
    DEVICE_CLASS(oc)->desc = "IC Plus IP808AR PoE PSE controller";
}

static void tme7628r_class_init(ObjectClass *oc, const void *data)
{
    PoePseClass *pc = POE_PSE_CLASS(oc);

    pc->read = tme_read;
    pc->write = tme_write;
    DEVICE_CLASS(oc)->desc = "TME7628R PoE PSE controller";
}

static const TypeInfo poe_pse_types[] = {
    {
        .name = TYPE_POE_PSE,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(PoePseState),
        .instance_init = poe_pse_init,
        .class_size = sizeof(PoePseClass),
        .class_init = poe_pse_class_init,
        .abstract = true,
    }, {
        .name = TYPE_IP808AR,
        .parent = TYPE_POE_PSE,
        .class_init = ip808ar_class_init,
    }, {
        .name = TYPE_TME7628R,
        .parent = TYPE_POE_PSE,
        .class_init = tme7628r_class_init,
    },
};

DEFINE_TYPES(poe_pse_types)
