/*
 * Texas Instruments TLV320AIC31 low-power stereo audio codec, its I2C
 * control port.  QOM type "tlv320aic31"; the chip answers at 7-bit
 * address 0x18 (0x30 in the 8-bit form HiSilicon's driver uses).
 *
 * The HiSilicon NVR boards that take sound in (AI device 0 on the
 * Hi3536DV100, an I2S port with no converter of its own) carry one on
 * I2C 0, and the SDK's extdrv/tlv320aic31 (tlv_320aic31.ko, openhisilicon
 * kernel/tlv320aic31) drives it: at load it writes 0xaa to register 2
 * and reads it back (a board without the chip fails the load, so
 * /dev/tlv320aic31 is the sign the board has an input), then its ioctls
 * read, modify and write the clock, serial port, ADC and output
 * registers.
 *
 * Datasheet (SLAS497): two pages of 128 8-bit registers, register 0 the
 * page select on both; a write is the register address, then data that
 * auto-increments the address, and a read starts where the last write
 * left the address.  Register 1 bit 7 is a self-clearing soft reset.
 * Reset values are the datasheet's for the registers the driver touches
 * (PLL P / Q / J / R, the ADC PGAs and DAC volumes muted, the inputs not
 * connected to the ADCs, the clock source); the others reset to 0.
 * Registers 94 / 95 read back the power state the control registers ask
 * for (DACs, output drivers) and no short circuit.
 *
 * The sound itself does not pass through here: the I2S data is the SoC's
 * AIAO model's (hisi-aiao "in-wav", "tone" or an audiodev).
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/i2c/i2c.h"
#include "hw/qdev-properties.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_TLV320AIC31 "tlv320aic31"
OBJECT_DECLARE_SIMPLE_TYPE(Tlv320aic31State, TLV320AIC31)

#define AIC31_REGS          128
#define AIC31_PAGE_SEL      0
#define AIC31_RESET         1
#define AIC31_RESET_SOFT    0x80
#define AIC31_PWR_STATUS    94
#define AIC31_SHORT_STATUS  95

struct Tlv320aic31State {
    I2CSlave parent_obj;

    uint8_t regs[2][AIC31_REGS];
    uint8_t page;
    uint8_t ptr;
    bool addr_phase;
    bool trace;
};

/* page 0's reset values, from SLAS497C's register map */
static const struct {
    uint8_t reg, val;
} aic31_defaults[] = {
    { 3, 0x10 },        /* PLL A: Q = 2, P = 8, PLL off */
    { 4, 0x04 },        /* PLL J = 1 */
    { 11, 0x01 },       /* overflow flags, PLL R = 1 */
    { 15, 0x80 },       /* left ADC PGA muted */
    { 16, 0x80 },       /* right ADC PGA muted */
    { 17, 0xff },       /* IN2L/R not connected to the left ADC */
    { 18, 0xff },       /* ...nor to the right */
    { 19, 0x78 },       /* IN1L not connected, left ADC powered down */
    { 20, 0x78 },       /* reserved */
    { 21, 0x78 },       /* IN1R to the left ADC */
    { 22, 0x78 },       /* IN1R, right ADC powered down */
    { 23, 0x78 },       /* reserved */
    { 24, 0x78 },       /* IN1L to the right ADC */
    { 27, 0xfe },       /* left AGC maximum gain */
    { 30, 0xfe },       /* right AGC maximum gain */
    { 43, 0x80 },       /* left DAC digital volume muted */
    { 44, 0x80 },       /* right DAC digital volume muted */
    { 51, 0x06 },       /* HPLOUT muted, powered down */
    { 58, 0x06 },       /* HPLCOM */
    { 65, 0x06 },       /* HPROUT */
    { 72, 0x06 },       /* HPRCOM */
    { 79, 0x02 },       /* reserved */
    { 86, 0x02 },       /* LEFT_LOP/M muted */
    { 93, 0x02 },       /* RIGHT_LOP/M muted */
    { 102, 0x02 },      /* clock generation: CLKDIV_IN from MCLK */
};

static void aic31_reset_regs(Tlv320aic31State *s)
{
    memset(s->regs, 0, sizeof(s->regs));
    for (int i = 0; i < ARRAY_SIZE(aic31_defaults); i++) {
        s->regs[0][aic31_defaults[i].reg] = aic31_defaults[i].val;
    }
    s->page = 0;
}

/*
 * Registers 94 and 95: what is powered up, at once, from the bits that
 * power it (register 37 the DACs, bit 0 of each output's level control);
 * no short circuit in 95's top nibble
 */
static uint8_t aic31_power_status(Tlv320aic31State *s)
{
    const uint8_t *r = s->regs[0];

    return (r[37] & 0xc0) |                 /* left / right DAC */
           (r[86] & 0x01 ? 0x10 : 0) |      /* LEFT_LOP/M */
           (r[93] & 0x01 ? 0x08 : 0) |      /* RIGHT_LOP/M */
           (r[51] & 0x01 ? 0x04 : 0) |      /* HPLOUT */
           (r[65] & 0x01 ? 0x02 : 0);       /* HPROUT */
}

static uint8_t aic31_short_status(Tlv320aic31State *s)
{
    const uint8_t *r = s->regs[0];

    return (r[58] & 0x01 ? 0x08 : 0) |      /* HPLCOM */
           (r[72] & 0x01 ? 0x04 : 0);       /* HPRCOM */
}

static int aic31_event(I2CSlave *i2c, enum i2c_event event)
{
    Tlv320aic31State *s = TLV320AIC31(i2c);

    if (event == I2C_START_SEND) {
        s->addr_phase = true;
    }
    return 0;
}

static uint8_t aic31_recv(I2CSlave *i2c)
{
    Tlv320aic31State *s = TLV320AIC31(i2c);
    const uint8_t reg = s->ptr;
    uint8_t v;

    s->ptr = (s->ptr + 1) % AIC31_REGS;
    if (reg == AIC31_PAGE_SEL) {
        v = s->page;
    } else if (s->page == 0 && reg == AIC31_PWR_STATUS) {
        v = aic31_power_status(s);
    } else if (s->page == 0 && reg == AIC31_SHORT_STATUS) {
        v = aic31_short_status(s);
    } else {
        v = s->regs[s->page][reg];
    }
    if (s->trace) {
        qemu_log("tlv320aic31: read  %u:%u = 0x%02x\n", s->page, reg, v);
    }
    return v;
}

static int aic31_send(I2CSlave *i2c, uint8_t data)
{
    Tlv320aic31State *s = TLV320AIC31(i2c);
    uint8_t reg;

    if (s->addr_phase) {
        s->addr_phase = false;
        if (data >= AIC31_REGS) {
            qemu_log_mask(LOG_GUEST_ERROR, "tlv320aic31: register %u "
                          "does not exist\n", data);
        }
        s->ptr = data % AIC31_REGS;
        return 0;
    }
    reg = s->ptr;
    s->ptr = (s->ptr + 1) % AIC31_REGS;
    if (s->trace) {
        qemu_log("tlv320aic31: write %u:%u = 0x%02x\n", s->page, reg, data);
    }
    if (reg == AIC31_PAGE_SEL) {
        s->page = data & 1;
    } else if (s->page == 0 && reg == AIC31_RESET) {
        if (data & AIC31_RESET_SOFT) {
            aic31_reset_regs(s);        /* and the bit clears itself */
        }
    } else if (s->page == 0 && (reg == AIC31_PWR_STATUS ||
                                reg == AIC31_SHORT_STATUS)) {
        /* read only */
    } else {
        s->regs[s->page][reg] = data;
    }
    return 0;
}

static void aic31_reset(DeviceState *dev)
{
    Tlv320aic31State *s = TLV320AIC31(dev);

    aic31_reset_regs(s);
    s->ptr = 0;
    s->addr_phase = false;
}

static const Property aic31_props[] = {
    DEFINE_PROP_BOOL("trace", Tlv320aic31State, trace, false),
};

static const VMStateDescription aic31_vmstate = {
    .name = TYPE_TLV320AIC31,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, Tlv320aic31State),
        VMSTATE_UINT8_2DARRAY(regs, Tlv320aic31State, 2, AIC31_REGS),
        VMSTATE_UINT8(page, Tlv320aic31State),
        VMSTATE_UINT8(ptr, Tlv320aic31State),
        VMSTATE_BOOL(addr_phase, Tlv320aic31State),
        VMSTATE_END_OF_LIST()
    }
};

static void aic31_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);

    k->event = aic31_event;
    k->recv = aic31_recv;
    k->send = aic31_send;
    device_class_set_legacy_reset(dc, aic31_reset);
    device_class_set_props(dc, aic31_props);
    dc->vmsd = &aic31_vmstate;
    dc->desc = "TI TLV320AIC31 audio codec (I2C control port)";
}

static const TypeInfo aic31_info = {
    .name = TYPE_TLV320AIC31,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(Tlv320aic31State),
    .class_init = aic31_class_init,
};

static void aic31_register_types(void)
{
    type_register_static(&aic31_info);
}

type_init(aic31_register_types)
