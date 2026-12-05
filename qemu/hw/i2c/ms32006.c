/*
 * MS32006 dual stepper driver with an IR-cut coil output, on I2C
 * (address 0x10), a TMI8150-family part.  No public register map for
 * the I2C variant is known.  Every field below names its source: [hw]
 * seen on the chip in a Reolink E340, [fw] read from that camera's
 * vendor code, [sdk] the Ingenic SDKs' sample_motor_i2c (motor.c), which
 * drives a chip of the same name with the same registers.
 *
 * Bus access [hw]: the first byte of a write is the register number, the
 * next byte its value.  A read returns the addressed register for every
 * byte: sixteen bytes read at register 0 are sixteen copies of it.  The
 * vendor code reads its two status bytes at 0x8B and 0x8D [fw], so bit 7
 * of the register number is taken to select auto-increment.  The Ingenic
 * sample sends the register number and the value as two writes with a
 * repeated start between them [sdk], and that form is accepted as well.
 *
 *   0x00  bit 0 the chip out of reset [hw][sdk]; bit 7 the motor type,
 *         set by both drivers [fw][sdk]; bit 2 / bit 1 stop motor A / B
 *         [fw][sdk]
 *   0x01 / 0x02  motor A step period, 14 bits, bits 13:8 in 0x02 bits
 *         5:0 [hw].  A step takes period * 128 cycles of the reference
 *         clock [hw at 15 MHz, sdk at 24 MHz].  0x02 bit 7 selects half
 *         steps [sdk] and has no effect here; bit 6 is stored
 *   0x03 / 0x04  motor A step count, 12 bits, bits 11:8 in 0x04 bits
 *         3:0 [fw][sdk]; 0x04 bit 7 arms the output, bit 6 is the
 *         direction [hw]; bits 5:4 are stored
 *   0x05..0x08   the same for motor B
 *   0x09  bit 7 / bit 6 load and run motor A / B, reading 1 until the
 *         run ends [hw]; bit 3 / bit 2 drive the IR-cut coil one way or
 *         the other for as long as they are set [hw].  A run takes its
 *         period, count and direction when its bit is written.  Written
 *         during a run, the bit queues one more run, which starts when
 *         the current one ends [fw]: the vendor code starts every move
 *         with 20 steps at a low speed and writes the rest of the move,
 *         at full speed, within a millisecond of them.  A run bit
 *         written with a count of 0, or with the output not armed, ends
 *         the run, drops the queued one and starts the counter again.
 *         The sample stops a motor that way, writing 0 to 0x04 / 0x08
 *         and then register 9 back as it reads, run bit set [sdk]
 *   0x0A  reads 0x21 on a running chip and 0x00 on one without its
 *         clock [hw]; meaning unknown
 *   0x0B / 0x0C  motor A status: 0x0B bit 7 set once the chip has left
 *         reset with a clock, bit 4 while it steps [hw], bit 6 while a
 *         run is queued (0xD0 was seen at the start of moves [hw]);
 *         0x0B bits 3:0 and 0x0C count the steps of the current run
 *         [fw][hw]
 *   0x0D / 0x0E  the same for motor B
 *
 * The reference clock is the "clk" input.  Without it the chip still
 * answers and stores writes, a run bit reads back clear at once, nothing
 * moves, and the status bytes read 0x00 after a reset [hw].
 *
 * Behind the chip sits a small model of what it drives.  "pos-a" /
 * "pos-b" are the motors' positions in steps, a set direction bit
 * counting down ("invert-a" / "invert-b" turn that around).  With
 * "travel-a" / "travel-b" set, each axis has hard stops at 0 and at the
 * travel, steps driven into a stop are lost, and "lost-a" / "lost-b"
 * count them.  The chip cannot tell, as the real one cannot.  The
 * positions are mechanical state: a reset keeps them, and writing the
 * properties places the head.  "ircut" is the coil drive now ("off",
 * "both" or one of the names in "ircut-name-lo" / "ircut-name-hi" for
 * bit 2 / bit 3), "ircut-pos" the side the filter was last driven to,
 * "ircut-on-ms" how long the coil has been energised, "ircut-last-ms"
 * the length of the last pulse and "ircut-pulses" their number.  A coil
 * left on for longer than "ircut-max-ms", or both bits set at once, is
 * logged as a guest error.
 *
 * Not known, and so only assumed here:
 *   - whether the reset in 0x00 clears registers 0x01..0x08 (they are
 *     kept; without the clock 0x02 still read 0x80 after it [hw]);
 *   - the value of the status bytes at power-on (0x00 here), and whether
 *     a clock that returns sets bit 7 again without a new reset (it does
 *     here);
 *   - what a run in progress does when the clock stops (it is dropped);
 *   - what writing a run bit as 0 does (nothing);
 *   - the queue.  It is the one reading under which the vendor code's
 *     order of writes moves the head as far as that code then believes
 *     it has, and no capture shows it directly.  Assumed with it: one
 *     queued run a motor, a later write replacing it, and the counter
 *     starting again with each run;
 *   - the stop bits.  The vendor code sets one, reads the status twice,
 *     writes a run of no steps and clears the bit again, to stop a jog.
 *     Here a stop bit drops the motor's run and its queued one, and
 *     holds it while set.  The sample calls the bits pause;
 *   - 0x0F, registers above it, and writes of more than one byte;
 *   - how long a pulse the filter needs (any pulse moves it here), and
 *     whether the coil output works without the clock (it does here).
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/clock.h"
#include "hw/qdev-clock.h"
#include "hw/qdev-properties.h"
#include "hw/i2c/i2c.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_MS32006 "ms32006"
OBJECT_DECLARE_SIMPLE_TYPE(Ms32006State, MS32006)

#define NREGS           16
#define REG_CTRL        0x00
#define REG_RUN         0x09
#define REG_CHIP        0x0A
#define REG_STATUS_A    0x0B

#define CTRL_ON         0x01
#define CTRL_STOP_A     0x04
#define CTRL_STOP_B     0x02
#define ARM             0x80
#define DIR             0x40
#define RUN_A           0x80
#define RUN_B           0x40
#define IRCUT_HI        0x08
#define IRCUT_LO        0x04
#define IRCUT_MASK      (IRCUT_HI | IRCUT_LO)
#define STATUS_READY    0x80
#define STATUS_QUEUED   0x40
#define STATUS_RUNNING  0x10
#define CHIP_CLOCKED    0x21
#define ADDR_INC        0x80

typedef struct Ms32006Motor {
    int32_t pos;                /* steps */
    int32_t left;               /* steps still to go */
    int32_t dir;                /* +1 / -1, as the head moves */
    int32_t done;               /* steps of this run */
    uint32_t period;            /* of this run */
    uint8_t queued;             /* a run waits for this one to end */
    int32_t next_left;
    int32_t next_dir;
    uint32_t next_period;
    uint32_t lost;              /* steps driven into a stop */
    int64_t last_ns;            /* when the last step was counted */
} Ms32006Motor;

struct Ms32006State {
    I2CSlave parent_obj;

    Clock *clk;
    uint32_t clk_hz;            /* the rate the runs are timed by */
    uint8_t regs[NREGS];
    uint8_t ptr;
    uint8_t nbytes;             /* bytes of this write transfer */
    uint8_t ptr_only;           /* the last write set only the pointer */
    uint8_t stopped;            /* a stop since the last transfer */
    uint8_t ready;              /* left reset with a clock */
    Ms32006Motor m[2];
    QEMUTimer *timer;

    uint8_t ircut_pos;          /* 0 unknown, else the bit last driven */
    uint8_t ircut_warned;
    int64_t ircut_since_ns;
    int64_t ircut_last_ns;
    uint32_t ircut_pulses;
    QEMUTimer *ircut_timer;

    uint32_t travel[2];
    bool invert[2];
    uint32_t ircut_max_ms;
    char *ircut_name[2];
};

static bool ms_running(Ms32006State *s)
{
    return s->clk_hz && (s->regs[REG_CTRL] & CTRL_ON);
}

static bool ms_stopped(Ms32006State *s, int i)
{
    return s->regs[REG_CTRL] & (i ? CTRL_STOP_B : CTRL_STOP_A);
}

static int64_t ms_step_ns(Ms32006State *s, uint32_t period)
{
    return MAX(muldiv64(MAX(period, 1) * 128, NANOSECONDS_PER_SECOND,
                        s->clk_hz), 1);
}

/* the queued run becomes the current one */
static void ms_next_run(Ms32006Motor *m)
{
    m->left = m->next_left;
    m->dir = m->next_dir;
    m->period = m->next_period;
    m->done = 0;
    m->queued = 0;
}

static void ms_move(Ms32006State *s, int i, int64_t n)
{
    Ms32006Motor *m = &s->m[i];
    int64_t to = m->pos + n * m->dir;
    int64_t at = to;

    if (s->travel[i]) {
        at = MIN(MAX(to, 0), (int64_t)s->travel[i]);
    }
    m->lost += llabs(to - at);
    m->pos = at;
    m->left -= n;
    m->done += n;
}

/* bring each running motor's count up to now */
static void ms_advance(Ms32006State *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int i;

    for (i = 0; i < 2; i++) {
        Ms32006Motor *m = &s->m[i];
        int64_t step, n;

        while (m->left && ms_running(s)) {
            step = ms_step_ns(s, m->period);
            n = MIN(MAX(now - m->last_ns, 0) / step, m->left);
            ms_move(s, i, n);
            m->last_ns += n * step;
            if (m->left || !m->queued) {
                break;
            }
            ms_next_run(m);
        }
        if (!m->left) {
            m->last_ns = now;
        }
    }
}

static void ms_schedule(Ms32006State *s)
{
    int64_t next = INT64_MAX;
    int i;

    for (i = 0; i < 2; i++) {
        Ms32006Motor *m = &s->m[i];

        if (m->left && ms_running(s)) {
            next = MIN(next, m->last_ns +
                       ms_step_ns(s, m->period) * m->left +
                       (m->queued ? ms_step_ns(s, m->next_period) *
                                    m->next_left : 0));
        }
    }
    if (next == INT64_MAX) {
        timer_del(s->timer);
    } else {
        timer_mod(s->timer, next);
    }
}

static void ms_tick(void *opaque)
{
    Ms32006State *s = opaque;

    ms_advance(s);
    ms_schedule(s);
}

static void ms_drop_run(Ms32006State *s, int i)
{
    s->m[i].left = 0;
    s->m[i].queued = 0;
}

/* register 9 written: load the motors whose bits are set */
static void ms_load(Ms32006State *s, uint8_t v)
{
    int i;

    for (i = 0; i < 2; i++) {
        Ms32006Motor *m = &s->m[i];
        uint8_t hi = s->regs[4 + 4 * i];

        if (!(v & (i ? RUN_B : RUN_A)) || !ms_running(s) ||
            ms_stopped(s, i)) {
            continue;
        }
        if (hi & 0x30) {
            qemu_log_mask(LOG_UNIMP, "ms32006: motor %c count bits 5:4 "
                          "(0x%02x) have no known use\n", 'A' + i, hi);
        }
        m->next_left = (hi & ARM) ?
                       (s->regs[3 + 4 * i] | ((hi & 0x0f) << 8)) : 0;
        m->next_dir = ((hi & DIR) ? -1 : 1) * (s->invert[i] ? -1 : 1);
        m->next_period = (s->regs[1 + 4 * i] | (s->regs[2 + 4 * i] << 8)) &
                         0x3fff;
        if (m->left && m->next_left) {
            m->queued = 1;
        } else {
            ms_next_run(m);
            m->last_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        }
    }
}

static const char *ms_ircut_name(Ms32006State *s, uint8_t bits)
{
    switch (bits & IRCUT_MASK) {
    case IRCUT_LO:
        return s->ircut_name[0];
    case IRCUT_HI:
        return s->ircut_name[1];
    case IRCUT_MASK:
        return "both";
    default:
        return "off";
    }
}

static void ms_ircut_tick(void *opaque)
{
    Ms32006State *s = opaque;

    s->ircut_warned = 1;
    qemu_log_mask(LOG_GUEST_ERROR, "ms32006: the IR-cut coil (%s) has been "
                  "energised for %u ms\n",
                  ms_ircut_name(s, s->regs[REG_RUN]), s->ircut_max_ms);
}

static void ms_ircut(Ms32006State *s, uint8_t old, uint8_t new)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    old &= IRCUT_MASK;
    new &= IRCUT_MASK;
    if (old == new) {
        return;
    }
    if (old) {
        s->ircut_last_ns = now - s->ircut_since_ns;
        timer_del(s->ircut_timer);
    }
    if (new == IRCUT_MASK) {
        qemu_log_mask(LOG_GUEST_ERROR, "ms32006: both IR-cut coil bits "
                      "set\n");
    } else if (new) {
        s->ircut_pos = new;
    }
    if (new) {
        s->ircut_since_ns = now;
        s->ircut_pulses++;
        s->ircut_warned = 0;
        if (s->ircut_max_ms) {
            timer_mod(s->ircut_timer, now + s->ircut_max_ms * SCALE_MS);
        }
    }
}

static void ms_update_ready(Ms32006State *s)
{
    if (ms_running(s)) {
        s->ready = 1;
    }
}

static void ms_write(Ms32006State *s, uint8_t r, uint8_t v)
{
    if (r >= NREGS) {
        qemu_log_mask(LOG_UNIMP, "ms32006: write 0x%02x to register "
                      "0x%02x\n", v, r);
        return;
    }
    ms_advance(s);
    switch (r) {
    case REG_CTRL:
        s->regs[r] = v;
        if (!(v & CTRL_ON)) {
            ms_drop_run(s, 0);
            ms_drop_run(s, 1);
            s->m[0].done = s->m[1].done = 0;
            s->ready = 0;
        }
        if (v & CTRL_STOP_A) {
            ms_drop_run(s, 0);
        }
        if (v & CTRL_STOP_B) {
            ms_drop_run(s, 1);
        }
        ms_update_ready(s);
        break;
    case REG_RUN:
        ms_ircut(s, s->regs[r], v);
        s->regs[r] = v & IRCUT_MASK;
        ms_load(s, v);
        break;
    case REG_CHIP ... NREGS - 1:
        break;                          /* the chip's own, read-only */
    default:
        s->regs[r] = v;
        break;
    }
    ms_schedule(s);
}

static uint8_t ms_read(Ms32006State *s, uint8_t r)
{
    Ms32006Motor *m;

    if (r >= NREGS) {
        qemu_log_mask(LOG_UNIMP, "ms32006: read of register 0x%02x\n", r);
        return 0;
    }
    ms_advance(s);
    switch (r) {
    case REG_RUN:
        return s->regs[r] | (s->m[0].left ? RUN_A : 0) |
               (s->m[1].left ? RUN_B : 0);
    case REG_CHIP:
        return ms_running(s) ? CHIP_CLOCKED : 0;
    case REG_STATUS_A:
    case REG_STATUS_A + 2:
        m = &s->m[(r - REG_STATUS_A) / 2];
        return (s->ready ? STATUS_READY : 0) |
               (m->left && m->queued ? STATUS_QUEUED : 0) |
               (m->left && ms_running(s) ? STATUS_RUNNING : 0) |
               ((m->done >> 8) & 0x0f);
    case REG_STATUS_A + 1:
    case REG_STATUS_A + 3:
        return s->m[(r - REG_STATUS_A) / 2].done & 0xff;
    default:
        return s->regs[r];
    }
}

static void ms_next(Ms32006State *s)
{
    if (s->ptr & ADDR_INC) {
        s->ptr = ADDR_INC | ((s->ptr + 1) & ~ADDR_INC);
    }
}

static int ms32006_event(I2CSlave *i2c, enum i2c_event event)
{
    Ms32006State *s = MS32006(i2c);

    switch (event) {
    case I2C_START_SEND:
        /* a write right after a pointer-only one, no stop between: data */
        s->nbytes = (!s->stopped && s->ptr_only) ? 1 : 0;
        s->ptr_only = 0;
        s->stopped = 0;
        break;
    case I2C_START_RECV:
        s->ptr_only = 0;
        s->stopped = 0;
        break;
    case I2C_FINISH:
        s->stopped = 1;
        break;
    default:
        break;
    }
    return 0;
}

static int ms32006_send(I2CSlave *i2c, uint8_t data)
{
    Ms32006State *s = MS32006(i2c);

    if (s->nbytes == 0) {
        s->ptr = data;
        s->ptr_only = 1;
    } else {
        ms_write(s, s->ptr & ~ADDR_INC, data);
        ms_next(s);
        s->ptr_only = 0;
    }
    if (s->nbytes < 2) {
        s->nbytes++;
    }
    return 0;
}

static uint8_t ms32006_recv(I2CSlave *i2c)
{
    Ms32006State *s = MS32006(i2c);
    uint8_t v = ms_read(s, s->ptr & ~ADDR_INC);

    ms_next(s);
    return v;
}

static void ms32006_clk_update(void *opaque, ClockEvent event)
{
    Ms32006State *s = opaque;
    uint32_t hz = clock_get_hz(s->clk);

    if (hz == s->clk_hz) {
        return;
    }
    ms_advance(s);
    s->clk_hz = hz;
    if (!hz) {
        ms_drop_run(s, 0);
        ms_drop_run(s, 1);
    }
    ms_update_ready(s);
    ms_schedule(s);
}

static void ms32006_get_pos(Object *obj, Visitor *v, const char *name,
                            void *opaque, Error **errp)
{
    Ms32006State *s = MS32006(obj);
    int32_t val;

    ms_advance(s);
    val = s->m[(uintptr_t)opaque].pos;
    visit_type_int32(v, name, &val, errp);
}

static void ms32006_set_pos(Object *obj, Visitor *v, const char *name,
                            void *opaque, Error **errp)
{
    Ms32006State *s = MS32006(obj);
    int i = (uintptr_t)opaque;
    int32_t val;

    if (!visit_type_int32(v, name, &val, errp)) {
        return;
    }
    if (s->travel[i] && (val < 0 || val > s->travel[i])) {
        error_setg(errp, "%s: outside 0..%u", name, s->travel[i]);
        return;
    }
    ms_advance(s);
    s->m[i].pos = val;
    s->m[i].lost = 0;
}

static void ms32006_get_lost(Object *obj, Visitor *v, const char *name,
                             void *opaque, Error **errp)
{
    Ms32006State *s = MS32006(obj);
    uint32_t val;

    ms_advance(s);
    val = s->m[(uintptr_t)opaque].lost;
    visit_type_uint32(v, name, &val, errp);
}

static char *ms32006_get_ircut(Object *obj, Error **errp)
{
    Ms32006State *s = MS32006(obj);

    return g_strdup(ms_ircut_name(s, s->regs[REG_RUN]));
}

static char *ms32006_get_ircut_pos(Object *obj, Error **errp)
{
    Ms32006State *s = MS32006(obj);

    return g_strdup(s->ircut_pos ? ms_ircut_name(s, s->ircut_pos)
                                 : "unknown");
}

static void ms32006_set_ircut_pos(Object *obj, const char *value,
                                  Error **errp)
{
    Ms32006State *s = MS32006(obj);

    if (!strcmp(value, "unknown")) {
        s->ircut_pos = 0;
    } else if (!strcmp(value, s->ircut_name[0])) {
        s->ircut_pos = IRCUT_LO;
    } else if (!strcmp(value, s->ircut_name[1])) {
        s->ircut_pos = IRCUT_HI;
    } else {
        error_setg(errp, "ircut-pos: %s, %s or unknown", s->ircut_name[0],
                   s->ircut_name[1]);
    }
}

static void ms32006_get_ircut_ms(Object *obj, Visitor *v, const char *name,
                                 void *opaque, Error **errp)
{
    Ms32006State *s = MS32006(obj);
    int64_t ns = s->ircut_last_ns;
    uint32_t val;

    if (!opaque) {
        ns = (s->regs[REG_RUN] & IRCUT_MASK) ?
             qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->ircut_since_ns : 0;
    }
    val = ns / SCALE_MS;
    visit_type_uint32(v, name, &val, errp);
}

static void ms32006_get_ircut_pulses(Object *obj, Visitor *v,
                                     const char *name, void *opaque,
                                     Error **errp)
{
    Ms32006State *s = MS32006(obj);

    visit_type_uint32(v, name, &s->ircut_pulses, errp);
}

/* the chip's reset: the head and the filter stay where they are */
static void ms32006_reset(DeviceState *dev)
{
    Ms32006State *s = MS32006(dev);
    int i;

    ms_advance(s);
    timer_del(s->timer);
    timer_del(s->ircut_timer);
    ms_ircut(s, s->regs[REG_RUN], 0);
    memset(s->regs, 0, sizeof(s->regs));
    for (i = 0; i < 2; i++) {
        ms_drop_run(s, i);
        s->m[i].done = 0;
    }
    s->ptr = s->nbytes = s->ptr_only = s->ready = 0;
    s->stopped = 1;
    s->clk_hz = clock_get_hz(s->clk);
}

static void ms32006_init(Object *obj)
{
    Ms32006State *s = MS32006(obj);

    s->clk = qdev_init_clock_in(DEVICE(obj), "clk", ms32006_clk_update, s,
                                ClockUpdate);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ms_tick, s);
    s->ircut_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ms_ircut_tick, s);
    object_property_add(obj, "pos-a", "int32", ms32006_get_pos,
                        ms32006_set_pos, NULL, (void *)0);
    object_property_add(obj, "pos-b", "int32", ms32006_get_pos,
                        ms32006_set_pos, NULL, (void *)1);
    object_property_add(obj, "lost-a", "uint32", ms32006_get_lost,
                        NULL, NULL, (void *)0);
    object_property_add(obj, "lost-b", "uint32", ms32006_get_lost,
                        NULL, NULL, (void *)1);
    object_property_add_str(obj, "ircut", ms32006_get_ircut, NULL);
    object_property_add_str(obj, "ircut-pos", ms32006_get_ircut_pos,
                            ms32006_set_ircut_pos);
    object_property_add(obj, "ircut-on-ms", "uint32", ms32006_get_ircut_ms,
                        NULL, NULL, (void *)0);
    object_property_add(obj, "ircut-last-ms", "uint32", ms32006_get_ircut_ms,
                        NULL, NULL, (void *)1);
    object_property_add(obj, "ircut-pulses", "uint32",
                        ms32006_get_ircut_pulses, NULL, NULL, NULL);
}

static const VMStateDescription vmstate_ms32006_motor = {
    .name = "ms32006-motor",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_INT32(pos, Ms32006Motor),
        VMSTATE_INT32(left, Ms32006Motor),
        VMSTATE_INT32(dir, Ms32006Motor),
        VMSTATE_INT32(done, Ms32006Motor),
        VMSTATE_UINT32(period, Ms32006Motor),
        VMSTATE_UINT8(queued, Ms32006Motor),
        VMSTATE_INT32(next_left, Ms32006Motor),
        VMSTATE_INT32(next_dir, Ms32006Motor),
        VMSTATE_UINT32(next_period, Ms32006Motor),
        VMSTATE_UINT32(lost, Ms32006Motor),
        VMSTATE_INT64(last_ns, Ms32006Motor),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_ms32006 = {
    .name = TYPE_MS32006,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, Ms32006State),
        VMSTATE_CLOCK(clk, Ms32006State),
        VMSTATE_UINT32(clk_hz, Ms32006State),
        VMSTATE_UINT8_ARRAY(regs, Ms32006State, NREGS),
        VMSTATE_UINT8(ptr, Ms32006State),
        VMSTATE_UINT8(nbytes, Ms32006State),
        VMSTATE_UINT8(ptr_only, Ms32006State),
        VMSTATE_UINT8(stopped, Ms32006State),
        VMSTATE_UINT8(ready, Ms32006State),
        VMSTATE_STRUCT_ARRAY(m, Ms32006State, 2, 1,
                             vmstate_ms32006_motor, Ms32006Motor),
        VMSTATE_TIMER_PTR(timer, Ms32006State),
        VMSTATE_UINT8(ircut_pos, Ms32006State),
        VMSTATE_UINT8(ircut_warned, Ms32006State),
        VMSTATE_INT64(ircut_since_ns, Ms32006State),
        VMSTATE_INT64(ircut_last_ns, Ms32006State),
        VMSTATE_UINT32(ircut_pulses, Ms32006State),
        VMSTATE_TIMER_PTR(ircut_timer, Ms32006State),
        VMSTATE_END_OF_LIST()
    }
};

static const Property ms32006_properties[] = {
    DEFINE_PROP_UINT32("travel-a", Ms32006State, travel[0], 0),
    DEFINE_PROP_UINT32("travel-b", Ms32006State, travel[1], 0),
    DEFINE_PROP_BOOL("invert-a", Ms32006State, invert[0], false),
    DEFINE_PROP_BOOL("invert-b", Ms32006State, invert[1], false),
    DEFINE_PROP_UINT32("ircut-max-ms", Ms32006State, ircut_max_ms, 1000),
    DEFINE_PROP_STRING("ircut-name-lo", Ms32006State, ircut_name[0]),
    DEFINE_PROP_STRING("ircut-name-hi", Ms32006State, ircut_name[1]),
};

static void ms32006_realize(DeviceState *dev, Error **errp)
{
    Ms32006State *s = MS32006(dev);

    if (!s->ircut_name[0]) {
        s->ircut_name[0] = g_strdup("cw");
    }
    if (!s->ircut_name[1]) {
        s->ircut_name[1] = g_strdup("ccw");
    }
}

static void ms32006_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);

    k->event = ms32006_event;
    k->send = ms32006_send;
    k->recv = ms32006_recv;
    dc->realize = ms32006_realize;
    device_class_set_legacy_reset(dc, ms32006_reset);
    device_class_set_props(dc, ms32006_properties);
    dc->vmsd = &vmstate_ms32006;
}

static const TypeInfo ms32006_info = {
    .name = TYPE_MS32006,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(Ms32006State),
    .instance_init = ms32006_init,
    .class_init = ms32006_class_init,
};

/*
 * ingenic-ms32006: the name the Ingenic machines gave this chip before
 * the model was shared, kept so that -device lines and migration streams
 * that use it still work.  Its reference clock is 24 MHz, the rate
 * sample_motor_i2c computes its speeds for, unless the clock input is
 * connected.  Its vmstate starts with the layout of the earlier model at
 * version 1, and version 2 adds this model's state after it.
 */
#define TYPE_INGENIC_MS32006 "ingenic-ms32006"
#define INGENIC_MS32006_HZ 24000000

static const VMStateDescription vmstate_ingenic_ms32006_motor_v1 = {
    .name = "ingenic-ms32006-motor",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_INT32(pos, Ms32006Motor),
        VMSTATE_INT32(left, Ms32006Motor),
        VMSTATE_INT32(dir, Ms32006Motor),
        VMSTATE_INT64(last_ns, Ms32006Motor),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_ingenic_ms32006_motor_v2 = {
    .name = "ingenic-ms32006-motor-v2",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_INT32(done, Ms32006Motor),
        VMSTATE_UINT32(period, Ms32006Motor),
        VMSTATE_UINT8(queued, Ms32006Motor),
        VMSTATE_INT32(next_left, Ms32006Motor),
        VMSTATE_INT32(next_dir, Ms32006Motor),
        VMSTATE_UINT32(next_period, Ms32006Motor),
        VMSTATE_UINT32(lost, Ms32006Motor),
        VMSTATE_END_OF_LIST()
    }
};

/*
 * A version 1 stream carries the registers as the earlier model kept
 * them, with the run bits of register 9 stored, and the motors' runs
 * without their period.  That model ran at a fixed 24 MHz and moved its
 * register pointer on every byte.
 */
static int ingenic_ms32006_post_load(void *opaque, int version_id)
{
    Ms32006State *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint8_t coil = s->regs[REG_RUN] & IRCUT_MASK;
    int i;

    if (version_id >= 2) {
        return 0;
    }
    s->clk_hz = clock_get_hz(s->clk);
    s->ready = ms_running(s);
    if (s->ptr < NREGS) {
        s->ptr |= ADDR_INC;     /* a transfer in flight still increments */
    }
    s->regs[REG_RUN] = coil;
    for (i = 0; i < 2; i++) {
        Ms32006Motor *m = &s->m[i];

        /* the earlier model timed a period below 32 as 32 */
        m->period = MAX((s->regs[1 + 4 * i] | (s->regs[2 + 4 * i] << 8)) &
                        0x3fff, 32);
        m->done = 0;
        m->queued = 0;
        m->lost = 0;
        /*
         * that model paused a run under a stop bit; this one drops the
         * run at the stop write, which a loaded stream never makes
         */
        if (ms_stopped(s, i)) {
            ms_drop_run(s, i);
        }
    }
    if (coil) {
        if (coil != IRCUT_MASK) {
            s->ircut_pos = coil;
        }
        s->ircut_since_ns = now;
        s->ircut_pulses = 1;
        if (s->ircut_max_ms) {
            timer_mod(s->ircut_timer, now + s->ircut_max_ms * SCALE_MS);
        }
    }
    return 0;
}

static const VMStateDescription vmstate_ingenic_ms32006 = {
    .name = TYPE_INGENIC_MS32006,
    .version_id = 2,
    .minimum_version_id = 1,
    .post_load = ingenic_ms32006_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, Ms32006State),
        VMSTATE_UINT8_ARRAY(regs, Ms32006State, NREGS),
        VMSTATE_UINT8(ptr, Ms32006State),
        VMSTATE_UINT8(nbytes, Ms32006State),
        VMSTATE_UINT8(ptr_only, Ms32006State),
        VMSTATE_UINT8(stopped, Ms32006State),
        VMSTATE_STRUCT_ARRAY(m, Ms32006State, 2, 1,
                             vmstate_ingenic_ms32006_motor_v1, Ms32006Motor),
        VMSTATE_TIMER_PTR(timer, Ms32006State),
        VMSTATE_CLOCK_V(clk, Ms32006State, 2),
        VMSTATE_UINT32_V(clk_hz, Ms32006State, 2),
        VMSTATE_UINT8_V(ready, Ms32006State, 2),
        VMSTATE_STRUCT_ARRAY(m, Ms32006State, 2, 2,
                             vmstate_ingenic_ms32006_motor_v2, Ms32006Motor),
        VMSTATE_UINT8_V(ircut_pos, Ms32006State, 2),
        VMSTATE_UINT8_V(ircut_warned, Ms32006State, 2),
        VMSTATE_INT64_V(ircut_since_ns, Ms32006State, 2),
        VMSTATE_INT64_V(ircut_last_ns, Ms32006State, 2),
        VMSTATE_UINT32_V(ircut_pulses, Ms32006State, 2),
        VMSTATE_TIMER_PTR_V(ircut_timer, Ms32006State, 2),
        VMSTATE_END_OF_LIST()
    }
};

static void ingenic_ms32006_realize(DeviceState *dev, Error **errp)
{
    Ms32006State *s = MS32006(dev);

    if (!clock_has_source(s->clk)) {
        clock_set_hz(s->clk, INGENIC_MS32006_HZ);
    }
    ms32006_realize(dev, errp);
}

static void ingenic_ms32006_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = ingenic_ms32006_realize;
    dc->vmsd = &vmstate_ingenic_ms32006;
}

static const TypeInfo ingenic_ms32006_info = {
    .name = TYPE_INGENIC_MS32006,
    .parent = TYPE_MS32006,
    .class_init = ingenic_ms32006_class_init,
};

static void ms32006_register_types(void)
{
    type_register_static(&ms32006_info);
    type_register_static(&ingenic_ms32006_info);
}

type_init(ms32006_register_types)
