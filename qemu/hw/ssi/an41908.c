/*
 * AN41908A-family lens driver on SPI: two micro-stepping motor drivers
 * (channels AB and CD) for a zoom / focus lens, plus an iris block.  The
 * MS41908 and MS41929 are register-compatible parts.  Sources: [ds] the
 * register tables published with the part's application data (the
 * camthink-ai neoruntime af_an41908a.h / ms41908m_reg.h transcriptions),
 * [rk] Rockchip's drivers/media/spi/ms41908.c, [maf] OpenIPC majestic-af's
 * act_ms41908.c, which quotes the AN41908A application note, and [fw] a
 * Reolink E340's stock nvt_mtr_an41908.ko with a trace of its start-up.
 *
 * Frames [ds][rk][fw]: three bytes per register while CS is high (the chip
 * selects active high, SSI_CS_HIGH here, on the pin level the master
 * drives).  The first byte holds the address in bits 5:0 and a read in
 * bit 6; bit 7 is unused.  The next two bytes are the 16-bit value, low
 * byte first, sent by the master for a write and returned by the chip for
 * a read.  More triplets may follow in the same frame, each its own
 * register: the stock driver writes two registers per frame, the OpenIPC
 * an41908a tool seven.  The wire order is LSB first; the SSI words carry
 * the bytes as the driver writes them, so the bit order does not show.
 * Every register stores 16 bits and reads back, except 0x0C (IRSAD, the
 * iris ADC), which is read-only and reads 0 here.
 *
 * The motor registers [ds], with xx = AB (0x22..0x25) or CD (0x27..0x2A):
 *
 *   0x20     [7:0] DT1, the start-point wait; [12:8] PWMMODE, [14:13]
 *            PWMRES set the micro-step PWM and are stored
 *   0x22/27  [7:0] DT2x, the start-point excitation wait; [13:8] phase
 *            correction, stored
 *   0x23/28  peak pulse widths of the two coils (the drive current),
 *            stored
 *   0x24/29  [7:0] PSUMxx, the burst length; [8] CCWCWxx, the direction;
 *            [9] BRAKExx, stored; [10] ENDISxx, the outputs on; [11] an LED
 *            output, stored; [13:12] MICROxx, the micro-step division (256,
 *            256, 128, 64), which changes the smoothness and leaves the
 *            distance alone
 *   0x25/2A  INTCTxx, the step cycle
 *
 * A burst starts on the active edge of the "vd-fz" input [ds][rk][fw].
 * At that edge each channel takes 0x24 / 0x29 and its INTCT; with ENDIS
 * set it then turns PSUM units of 1/32 electrical cycle (one eighth of a
 * full step) in its direction, so that INTCT x PSUM x 24 = OSCIN x the
 * rotation time [ds][maf].  The units start after the two start-point
 * waits, (DT1 + DT2xx) x 8192 cycles of OSCIN [ds].  Writes between edges
 * wait for the next one, and an edge with the registers unchanged starts
 * the same burst again [maf][rk].  OSCIN is the "oscin" property,
 * 27 MHz, the clock the stock driver and [rk] work out INTCT for.
 *
 * Behind the chip sits a small model of the lens.  "pos-ab" / "pos-cd"
 * are the two motors' positions in PSUM units, counting up for CCWCW set
 * ("invert-ab" / "invert-cd" turn that around).  With "travel-ab" /
 * "travel-cd" set, a motor has hard stops at 0 and at its travel, units
 * driven into a stop are lost, and "lost-ab" / "lost-cd" count them; the
 * chip cannot tell, as the real one cannot.  "moving-ab" / "moving-cd"
 * read true during a burst.  The positions are mechanical state: a reset
 * keeps them, and writing the properties places the lens.
 *
 * The MS41929 adds a DC output at 0x2C, which an MSC316DM camera wires to
 * its IR-cut filter: bit 2 enables it, bits 0 and 1 drive it one way or the
 * other, and the stock firmware writes 5 or 6, waits 100 ms and writes 4
 * (OpenIPC/majestic#527).  On that camera 6 puts the filter in and 5 takes
 * it out.  With "dc-ircut" set, "ircut" reads where the filter stands
 * (closed is in) and "ircut-moves" counts its pulses; the 50 ms a pulse
 * needs here are assumed.  "msb-first" is for a master
 * that can only send the high bit first, whose driver reverses the bytes.
 * The "rstb" input holds the chip in reset while low; unconnected, it is
 * never asserted.
 *
 * Not known, and so only assumed here:
 *   - the active edge of VD_FZ.  0x0B bit 9 (MODESEL_FZ) selects its
 *     polarity [ds]; falling with the bit clear is taken from the two
 *     earlier readings of this family (OpenIPC's ms41908-lens notes and
 *     qemu-bench's Ingenic MS41929 model), neither of them measured.  The
 *     stock driver raises and drops the pin at once, so the choice does
 *     not move its timing;
 *   - what an edge during a burst does.  [maf] reads the application note
 *     as cancelling the rest of the burst.  Here the burst stops where it
 *     is, the new one starts, "cut-ab" / "cut-cd" count such edges, and
 *     each is logged as a guest error;
 *   - that both start-point waits run one after the other before the
 *     first unit;
 *   - the reset values (0 here), and whether a reset keeps the registers
 *     (it clears them);
 *   - BRAKE, the iris block (0x00..0x0F are storage) and the PLS1 / PLS2
 *     test outputs (0x21), none of which is modelled;
 *   - INTCT 0, taken as no motion and logged.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/host-utils.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/qdev-properties.h"
#include "hw/ssi/ssi.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_AN41908 "an41908"
OBJECT_DECLARE_SIMPLE_TYPE(An41908State, AN41908)

#define NREGS           64
#define ADDR_MASK       0x3f
#define ADDR_READ       0x40

#define REG_IRSAD       0x0C
#define REG_MODE        0x0B
#define REG_DT1         0x20
#define REG_DC          0x2C        /* MS41929: the DC output */

#define DC_ENABLE       (1u << 2)
#define DC_PULSE_NS     (50 * SCALE_MS)
#define DC_MOVED        INT64_MAX

#define MODE_FZ_POL     (1u << 9)
#define CH_PSUM         0xffu
#define CH_CCW          (1u << 8)
#define CH_ENABLE       (1u << 10)

/* OSCIN cycles a unit of a start-point wait */
#define DT_CYCLES       8192
/* OSCIN cycles a PSUM unit, per INTCT */
#define UNIT_CYCLES     24

static const uint8_t ch_dt2[2] = { 0x22, 0x27 };
static const uint8_t ch_psum[2] = { 0x24, 0x29 };
static const uint8_t ch_intct[2] = { 0x25, 0x2A };
static const char ch_name[2][3] = { "AB", "CD" };

typedef struct An41908Channel {
    int32_t pos;                /* PSUM units */
    uint32_t lost;              /* units driven into a stop */
    uint32_t cut;               /* bursts an edge cut short */
    int64_t start_ns;           /* when the burst's first unit starts */
    uint32_t intct;             /* of this burst */
    int32_t psum;               /* units of this burst */
    int32_t done;               /* units of it counted so far */
    int32_t dir;                /* +1 / -1, as the motor moves */
} An41908Channel;

struct An41908State {
    SSIPeripheral parent_obj;

    uint16_t regs[NREGS];
    uint8_t addr;               /* the triplet's address byte */
    uint8_t byte;               /* bytes of this triplet so far */
    uint16_t value;
    uint32_t vd;
    An41908Channel ch[2];

    uint32_t oscin;
    uint32_t travel[2];
    bool invert[2];
    bool msb_first;             /* the master sends the high bit first */
    bool ircut;                 /* an MS41929 with a filter on its DC output */

    bool in_reset;
    bool ircut_open;
    int64_t dc_since;           /* DC output switched on; DC_MOVED: done */
    uint32_t ircut_moves;
};

/* Count the units channel i has turned by now. */
static void an_settle(An41908State *s, int i)
{
    An41908Channel *c = &s->ch[i];
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t n = 0;
    int32_t moved, delta;

    if (c->done >= c->psum) {
        return;
    }
    if (now > c->start_ns) {
        uint64_t cycles = muldiv64(now - c->start_ns, s->oscin,
                                   NANOSECONDS_PER_SECOND);

        n = MIN(cycles / ((uint64_t)c->intct * UNIT_CYCLES),
                (uint64_t)c->psum);
    }
    delta = n - c->done;
    if (delta <= 0) {
        return;
    }
    c->done = n;
    moved = delta;
    if (s->travel[i]) {
        int32_t room = c->dir > 0 ? (int32_t)s->travel[i] - c->pos : c->pos;

        moved = MIN(delta, MAX(room, 0));
        c->lost += delta - moved;
    }
    c->pos += c->dir * moved;
}

static void an_burst(An41908State *s, int i)
{
    An41908Channel *c = &s->ch[i];
    uint16_t v = s->regs[ch_psum[i]];
    uint32_t dt = (s->regs[REG_DT1] & 0xff) + (s->regs[ch_dt2[i]] & 0xff);

    an_settle(s, i);
    if (c->done < c->psum) {
        c->cut++;
        qemu_log_mask(LOG_GUEST_ERROR, "an41908: VD_FZ during a burst on "
                      "%s, after %d of %d units\n", ch_name[i], c->done,
                      c->psum);
    }
    c->psum = c->done = 0;
    if (!(v & CH_ENABLE) || !(v & CH_PSUM)) {
        return;
    }
    c->intct = s->regs[ch_intct[i]];
    if (!c->intct) {
        qemu_log_mask(LOG_GUEST_ERROR, "an41908: a burst on %s with "
                      "INTCT 0\n", ch_name[i]);
        return;
    }
    c->psum = v & CH_PSUM;
    c->dir = (!!(v & CH_CCW) ^ s->invert[i]) ? 1 : -1;
    c->start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  muldiv64(dt * DT_CYCLES, NANOSECONDS_PER_SECOND, s->oscin);
}

static void an41908_vd(void *opaque, int n, int level)
{
    An41908State *s = opaque;
    /* MODESEL_FZ clear: the falling edge (assumed, see above) */
    bool rising = s->regs[REG_MODE] & MODE_FZ_POL;

    level = !!level;
    if (level != s->vd && level == rising) {
        an_burst(s, 0);
        an_burst(s, 1);
    }
    s->vd = level;
}

/* Registers back to 0; the motors stop where they are. */
/* The DC output moves the filter once it has driven one way long enough. */
static void an_dc_settle(An41908State *s)
{
    uint16_t dc = s->regs[REG_DC];
    int dir = dc & 3;

    if (s->ircut && (dc & DC_ENABLE) && (dir == 1 || dir == 2) &&
        s->dc_since != DC_MOVED &&
        qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->dc_since >= DC_PULSE_NS) {
        s->ircut_open = dir == 1;
        s->ircut_moves++;
        s->dc_since = DC_MOVED;
    }
}

static void an41908_clear(An41908State *s)
{
    int i;

    an_dc_settle(s);
    for (i = 0; i < 2; i++) {
        an_settle(s, i);
        s->ch[i].psum = s->ch[i].done = 0;
    }
    memset(s->regs, 0, sizeof(s->regs));
    s->byte = 0;
}

/* The chip's RSTB pin, low in reset. */
static void an41908_rstb(void *opaque, int n, int level)
{
    An41908State *s = opaque;

    s->in_reset = !level;
    if (s->in_reset) {
        an41908_clear(s);
    }
}

/* Both inputs alike brake the DC output. */
static void an_dc_write(An41908State *s, uint16_t old, uint16_t val)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int dir = old & 3;

    if (old == val) {
        return;
    }
    an_dc_settle(s);
    if ((old & DC_ENABLE) && (dir == 1 || dir == 2) &&
        s->dc_since != DC_MOVED) {
        qemu_log_mask(LOG_GUEST_ERROR, "an41908: a pulse of %" PRId64
                      " ms does not move the filter\n",
                      (now - s->dc_since) / SCALE_MS);
    }
    s->dc_since = now;
}

static uint32_t an41908_transfer(SSIPeripheral *dev, uint32_t tx)
{
    An41908State *s = AN41908(dev);
    uint8_t a = s->addr & ADDR_MASK;
    uint32_t rx = 0;

    if (s->in_reset) {
        return 0;
    }
    tx = s->msb_first ? revbit8(tx) : tx & 0xff;
    switch (s->byte) {
    case 0:
        s->addr = tx;
        s->value = 0;
        break;
    case 1:
    case 2:
        if (s->addr & ADDR_READ) {
            rx = (a == REG_IRSAD ? 0 : s->regs[a]) >> (8 * (s->byte - 1));
            rx &= 0xff;
        } else {
            s->value |= tx << (8 * (s->byte - 1));
            if (s->byte == 2 && a == REG_DC && s->ircut) {
                an_dc_write(s, s->regs[a], s->value);
            }
            if (s->byte == 2 && a != REG_IRSAD) {
                s->regs[a] = s->value;
            }
        }
        break;
    }
    s->byte = (s->byte + 1) % 3;
    return s->msb_first ? revbit8(rx) : rx;
}

static int an41908_set_cs(SSIPeripheral *dev, bool level)
{
    AN41908(dev)->byte = 0;     /* each frame starts with an address */
    return 0;
}

static void an41908_reset(DeviceState *dev)
{
    an41908_clear(AN41908(dev));
}

static void an41908_get_pos(Object *obj, Visitor *v, const char *name,
                            void *opaque, Error **errp)
{
    An41908State *s = AN41908(obj);
    int i = (uintptr_t)opaque;

    an_settle(s, i);
    visit_type_int32(v, name, &s->ch[i].pos, errp);
}

static void an41908_set_pos(Object *obj, Visitor *v, const char *name,
                            void *opaque, Error **errp)
{
    An41908State *s = AN41908(obj);
    int i = (uintptr_t)opaque;
    int32_t val;

    if (!visit_type_int32(v, name, &val, errp)) {
        return;
    }
    if (s->travel[i] && (val < 0 || val > s->travel[i])) {
        error_setg(errp, "%s: outside 0..%u", name, s->travel[i]);
        return;
    }
    an_settle(s, i);
    s->ch[i].pos = val;
    s->ch[i].lost = 0;
}

static void an41908_get_lost(Object *obj, Visitor *v, const char *name,
                             void *opaque, Error **errp)
{
    An41908State *s = AN41908(obj);
    int i = (uintptr_t)opaque;

    an_settle(s, i);
    visit_type_uint32(v, name, &s->ch[i].lost, errp);
}

static void an41908_get_cut(Object *obj, Visitor *v, const char *name,
                            void *opaque, Error **errp)
{
    An41908State *s = AN41908(obj);

    visit_type_uint32(v, name, &s->ch[(uintptr_t)opaque].cut, errp);
}

static void an41908_get_moving(Object *obj, Visitor *v, const char *name,
                               void *opaque, Error **errp)
{
    An41908State *s = AN41908(obj);
    int i = (uintptr_t)opaque;
    bool moving;

    an_settle(s, i);
    moving = s->ch[i].done < s->ch[i].psum;
    visit_type_bool(v, name, &moving, errp);
}

static void an41908_realize(SSIPeripheral *dev, Error **errp)
{
    An41908State *s = AN41908(dev);

    if (!s->oscin) {
        error_setg(errp, "an41908: oscin must be set");
        return;
    }
    /* the step loop compares positions as int32_t */
    if (s->travel[0] > INT32_MAX || s->travel[1] > INT32_MAX) {
        error_setg(errp, "an41908: travel-ab and travel-cd must be at most "
                   "%d", INT32_MAX);
        return;
    }
    qdev_init_gpio_in_named(DEVICE(dev), an41908_vd, "vd-fz", 1);
    qdev_init_gpio_in_named(DEVICE(dev), an41908_rstb, "rstb", 1);
}

static char *an41908_get_ircut(Object *obj, Error **errp)
{
    an_dc_settle(AN41908(obj));
    return g_strdup(AN41908(obj)->ircut_open ? "open" : "closed");
}

static void an41908_get_moves(Object *obj, Visitor *v, const char *name,
                              void *opaque, Error **errp)
{
    an_dc_settle(AN41908(obj));
    visit_type_uint32(v, name, &AN41908(obj)->ircut_moves, errp);
}

static void an41908_init(Object *obj)
{
    static const char *const suffix[2] = { "ab", "cd" };
    int i;

    object_property_add_str(obj, "ircut", an41908_get_ircut, NULL);
    object_property_add(obj, "ircut-moves", "uint32", an41908_get_moves,
                        NULL, NULL, NULL);
    for (i = 0; i < 2; i++) {
        g_autofree char *pos = g_strdup_printf("pos-%s", suffix[i]);
        g_autofree char *lost = g_strdup_printf("lost-%s", suffix[i]);
        g_autofree char *cut = g_strdup_printf("cut-%s", suffix[i]);
        g_autofree char *moving = g_strdup_printf("moving-%s", suffix[i]);
        void *n = (void *)(uintptr_t)i;

        object_property_add(obj, pos, "int32", an41908_get_pos,
                            an41908_set_pos, NULL, n);
        object_property_add(obj, lost, "uint32", an41908_get_lost,
                            NULL, NULL, n);
        object_property_add(obj, cut, "uint32", an41908_get_cut,
                            NULL, NULL, n);
        object_property_add(obj, moving, "bool", an41908_get_moving,
                            NULL, NULL, n);
    }
}

static const VMStateDescription vmstate_an41908_channel = {
    .name = "an41908-channel",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_INT32(pos, An41908Channel),
        VMSTATE_UINT32(lost, An41908Channel),
        VMSTATE_UINT32(cut, An41908Channel),
        VMSTATE_INT64(start_ns, An41908Channel),
        VMSTATE_UINT32(intct, An41908Channel),
        VMSTATE_INT32(psum, An41908Channel),
        VMSTATE_INT32(done, An41908Channel),
        VMSTATE_INT32(dir, An41908Channel),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_an41908 = {
    .name = TYPE_AN41908,
    .version_id = 2,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_SSI_PERIPHERAL(parent_obj, An41908State),
        VMSTATE_UINT16_ARRAY(regs, An41908State, NREGS),
        VMSTATE_UINT8(addr, An41908State),
        VMSTATE_UINT8(byte, An41908State),
        VMSTATE_UINT16(value, An41908State),
        VMSTATE_UINT32(vd, An41908State),
        VMSTATE_STRUCT_ARRAY(ch, An41908State, 2, 1,
                             vmstate_an41908_channel, An41908Channel),
        VMSTATE_BOOL_V(in_reset, An41908State, 2),
        VMSTATE_BOOL_V(ircut_open, An41908State, 2),
        VMSTATE_INT64_V(dc_since, An41908State, 2),
        VMSTATE_UINT32_V(ircut_moves, An41908State, 2),
        VMSTATE_END_OF_LIST()
    }
};

static const Property an41908_properties[] = {
    DEFINE_PROP_UINT32("oscin", An41908State, oscin, 27000000),
    DEFINE_PROP_UINT32("travel-ab", An41908State, travel[0], 0),
    DEFINE_PROP_UINT32("travel-cd", An41908State, travel[1], 0),
    DEFINE_PROP_BOOL("invert-ab", An41908State, invert[0], false),
    DEFINE_PROP_BOOL("invert-cd", An41908State, invert[1], false),
    DEFINE_PROP_BOOL("msb-first", An41908State, msb_first, false),
    DEFINE_PROP_BOOL("dc-ircut", An41908State, ircut, false),
};

static void an41908_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    SSIPeripheralClass *k = SSI_PERIPHERAL_CLASS(klass);

    k->realize = an41908_realize;
    k->transfer = an41908_transfer;
    k->set_cs = an41908_set_cs;
    k->cs_polarity = SSI_CS_HIGH;
    device_class_set_legacy_reset(dc, an41908_reset);
    device_class_set_props(dc, an41908_properties);
    dc->vmsd = &vmstate_an41908;
}

static const TypeInfo an41908_info = {
    .name = TYPE_AN41908,
    .parent = TYPE_SSI_PERIPHERAL,
    .instance_size = sizeof(An41908State),
    .instance_init = an41908_init,
    .class_init = an41908_class_init,
};

static void an41908_register_types(void)
{
    type_register_static(&an41908_info);
}

type_init(an41908_register_types)
