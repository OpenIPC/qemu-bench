/*
 * SigmaStar Ifado CMDQ: the command queues that write registers for the
 * ISP, scaler and encoder drivers.
 *
 * Four engines, one RIU bank each (sstar_mi.ko g_halRegCmdCtlBase: banks
 * 0x1120, 0x1123, 0x1124, 0x1125), 16-bit registers on a 4-byte stride
 * (Hal_cmdq_*; byte offsets):
 *
 *   +0x04 bit 0     enable                 +0x0C bit 1  start, bit 8
 *   +0x10/+0x14     buffer start               latch the read pointer
 *   +0x18/+0x1C     buffer end              +0x28/+0x2C  read pointer
 *   +0x20/+0x24     write pointer           +0x30/+0x34  buffer read ptr
 *   +0x110/+0x114   interrupt status; bits 27 and 28 of the 32-bit
 *                   word are idle (Hal_cmdq_ReadIdleDone)
 *   +0x118/+0x11C   interrupt mask          +0x120/+0x124 clear
 *   +0xF0/+0xF4     the failing command's type, [23:16] of +0xF4
 *
 * The pointers are MIU addresses in 16-byte units; the driver writes the
 * write pointer's high half first, so the low half's write kicks.
 *
 * The queue holds 8-byte commands (MHal_cmdq_InsertOneCommand): the low
 * word is data << 16 | the bits to keep (0xFFFF for a plain write, which
 * keeps none), the high word type << 24 | the register's RIU word index.
 * Types: 0x10 masked write, 0x11-0x13 the same raising software interrupt
 * 1-3 (MHal_cmdq_WriteRegCmdqMaskWithInt), 0x20 wait for a trigger event,
 * 0x30 poll equal, 0xB0 poll not equal, 0x90/0x80 a 32-bit write's mask
 * and data, 0 nothing.  A moved write pointer runs the commands up to it
 * at once; polls do not block, and waits only for the events in
 * "wait-events" (the low half is the event's bit inverted): the engine
 * stops at such a wait until sstar_cmdq_trigger() raises its event, and a
 * write of event bits to reg 0x54 (MDrvCmdqClearTriggerEvent) drops any
 * already raised.  "trace" logs each command.
 *
 * "infinity3" is the MSC313E's CMDQ (one engine, bank 0x1120, GIC SPI 49,
 * the scaler driver's drivers/mstar/scl/infinity3/src/mxlib/hal/cmdq): the
 * same registers and commands, but the driver only moves the write
 * pointer when it queues commands (_Drv_CMDQ_Fire: the low half first),
 * and starts the engine at the scaler's next frame end with reg 0x03 bit 1
 * (Drv_CMDQ_BeTrigger), which runs the queue up to the write pointer.
 * Its interrupt bits are 0x44 bit 0, the engine triggered, and bit 2,
 * done (drvCMDQ.h CMDQ_IRQ_STATE_*): on done the scaler driver applies a
 * size change (CHANGESIZEDONE) that a VSRC port's reconfiguration waits
 * for.  The mask is reg 0x47 (Hal_CMDQ_SetISRMSK).
 * "mask-hi" (infinity6c): the mask is reg 0x47 there too.  mi.ko's
 * HalCmdqSetIsrMsk writes its 16 bits to +0x11C, the high half of the
 * 32-bit mask, and keeps +0x118; HalCmdqReadFinalIrqStatus returns +0x110
 * (reg 0x44), the status after the mask, which MDrvCmdqStatusIsr handles
 * and clears; HalCmdqReadIrqStatus returns +0x114 (reg 0x45), the raw
 * status, here the same bits unmasked [assumed: only the final status is
 * read by the ISR], with the idle bits.
 *
 * "end-inclusive": the end pointer names the ring's last 16 bytes, not the
 * byte after it.  MDrvCmdqSetBufInfo programs start + size - 16 on all of
 * the infinity6 dies and Mercury6, but only infinity6's
 * _MDrvCmdqInsertOneCommand wraps there; infinity6b0's, 6c's, 6e's and
 * Mercury6's fill those two commands and wrap 16 bytes on.  Skipping them
 * loses whatever lands there, mi_sys's fence once every few laps: "CMDQ is
 * idle while u16LastKickOffFence is not written out".
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "hw/misc/sstar-riu.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "qom/object.h"

#define TYPE_SSTAR_CMDQ "sstar-cmdq"
OBJECT_DECLARE_SIMPLE_TYPE(SstarCmdqState, SSTAR_CMDQ)

#define CMDQ_ENGINES        12       /* infinity6c; Iford 8, Ifado 4 */
#define CMDQ_REGS           0x80

/* register indices (byte offset / 4) */
#define R_CTRL_HI           0x01        /* bit 0 enable */
#define R_TRIG_HI           0x03        /* bit 1 start, bit 8 latch */
#define R_START_LO          0x04
#define R_START_HI          0x05
#define R_END_LO            0x06
#define R_END_HI            0x07
#define R_WPTR_LO           0x08
#define R_WPTR_HI           0x09
#define R_RPTR_LO           0x0A
#define R_RPTR_HI           0x0B
#define R_BRPTR_LO          0x0C
#define R_BRPTR_HI          0x0D
#define R_STATUS_LO         0x44
#define R_STATUS_HI         0x45
#define R_MASK_LO           0x46
#define R_MASK_I3           0x47
#define R_CLEAR_LO          0x48
#define R_TRIG_CLR          0x54
#define R_TRIG_MUX          0x60        /* 8 bits a line, in engine 0 on Ifado
                                         * and in each fourth on infinity6c */
#define TRIG_MUX_MASK       0x3F
#define CMDQ_BUSES          128

/*
 * Idle, in the status's high half: bits 27 and 28 of the word on Ifado, and
 * only bit 27 on infinity6c, where HAL_SCL_UTILITY_RegFire takes bit 28, in
 * 0x1700 of the high half, for a queue still busy or in error.
 */
#define STATUS_HI_IDLE      (3u << 11)
#define SW_INT(n)           (1u << (n))     /* a guess; see the ISR */
#define I3_STATE_TRIG       (1u << 0)
#define I3_STATE_DONE       (1u << 2)
#define I3_START            (1u << 1)

#define SS_RIU_BASE         0x1F000000
#define CMDQ_MAX_RUN        0x40000     /* commands per kick */

typedef struct SstarCmdqEngine {
    uint16_t regs[CMDQ_REGS];
    uint32_t rptr;
    uint32_t x32_mask;
    uint16_t events;
    uint16_t wait;
} SstarCmdqEngine;

typedef struct SstarCmdqBank {
    SstarCmdqState *s;
    int n;
} SstarCmdqBank;

struct SstarCmdqState {
    SysBusDevice parent_obj;

    MemoryRegion iomem[CMDQ_ENGINES];
    SstarCmdqBank bank[CMDQ_ENGINES];
    qemu_irq irq;
    qemu_irq irq1;
    SstarCmdqEngine eng[CMDQ_ENGINES];
    bool trace;
    bool infinity3;
    bool mask_hi;
    uint32_t idle_bits;
    uint32_t irq_split;
    uint32_t wait_events;
    bool end_inclusive;
    bool trig_mux;
    bool mux_i6c;
    DECLARE_BITMAP(bus_known, CMDQ_BUSES);
    DECLARE_BITMAP(bus_level, CMDQ_BUSES);
    QEMUTimer wake;
};

static SstarCmdqState *sstar_cmdq_dev;

static uint32_t eng32(SstarCmdqEngine *e, int lo)
{
    return e->regs[lo] | ((uint32_t)e->regs[lo + 1] << 16);
}

/* the register that masks the status: 0x47 on infinity3 and infinity6c */
static int sstar_cmdq_mask_reg(SstarCmdqState *s)
{
    return s->infinity3 || s->mask_hi ? R_MASK_I3 : R_MASK_LO;
}

static void sstar_cmdq_update_irq(SstarCmdqState *s)
{
    bool level[2] = { false, false };
    int n;

    for (n = 0; n < CMDQ_ENGINES; n++) {
        SstarCmdqEngine *e = &s->eng[n];

        level[s->irq_split && n >= s->irq_split] |=
            !!(e->regs[R_STATUS_LO] & ~e->regs[sstar_cmdq_mask_reg(s)]);
    }
    qemu_set_irq(s->irq, level[0]);
    qemu_set_irq(s->irq1, level[1]);
}

static uint64_t sstar_cmdq_read(void *opaque, hwaddr off, unsigned size);
static void sstar_cmdq_write(void *opaque, hwaddr off, uint64_t val,
                             unsigned size);

/* A command naming one of the engines' own banks (their dummy registers) */
static SstarCmdqBank *cmdq_own_bank(SstarCmdqState *s, hwaddr a, hwaddr *off)
{
    int n;

    for (n = 0; n < CMDQ_ENGINES; n++) {
        MemoryRegion *mr = &s->iomem[n];

        if (mr->container && a >= mr->addr && a < mr->addr + CMDQ_REGS * 4) {
            *off = a - mr->addr;
            return &s->bank[n];
        }
    }
    return NULL;
}

static uint16_t riu_read16(SstarCmdqState *s, hwaddr a)
{
    uint16_t v = 0;
    SstarCmdqBank *b;
    hwaddr off;

    b = cmdq_own_bank(s, a, &off);
    if (b) {
        return sstar_cmdq_read(b, off, 2);
    }
    address_space_read(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED,
                       &v, 2);
    return le16_to_cpu(v);
}

static void riu_write16(SstarCmdqState *s, hwaddr a, uint16_t v)
{
    SstarCmdqBank *b;
    hwaddr off;

    b = cmdq_own_bank(s, a, &off);
    if (b) {
        sstar_cmdq_write(b, off, v, 2);
        return;
    }
    v = cpu_to_le16(v);
    address_space_write(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED,
                        &v, 2);
}

/* The register a command names: a 16-bit RIU register's word index. */
static hwaddr cmdq_reg(uint32_t hi)
{
    return SS_RIU_BASE + (hwaddr)(hi & 0xFFFFFF) * 4;
}

/*
 * What a line's mux selects, by the event numbers of the driver's table
 * (Hal_cmdq_GetPhyTrigEvnt): ISP_CMDQ_DONE, GP_INT0 to 4, SC_LV_TRIG0,
 * DIP_TRIG, JPE0_TRIG, CODEC_INT, CMDQ_0_INT2.  The driver counts on line n
 * being input n and never writes the mux for these.
 */
static const uint8_t cmdq_inputs[] = {
    100, 51, 52, 53, 54, 55, 42, 17, 33, 87, 74,
};

/*
 * infinity6c (HalCmdqGetPhyTrigEvnt): ISP0_GP_INT1 and 2 and SC_LV_TRIG0
 * (sstar-isp "cmdq-lines") and JPE0_TRIG are followed.
 */
static const uint8_t cmdq_inputs_i6c[] = {
    [2] = 52,
    [3] = 53,
    [7] = 42,
    [12] = 33,
};

static bool cmdq_lines_up(SstarCmdqState *s, int n, uint16_t lines)
{
    const uint8_t *inputs = s->mux_i6c ? cmdq_inputs_i6c : cmdq_inputs;
    int count = s->mux_i6c ? ARRAY_SIZE(cmdq_inputs_i6c)
                           : ARRAY_SIZE(cmdq_inputs);
    const uint16_t *regs = s->eng[s->mux_i6c ? n & ~3 : 0].regs;
    int i;

    for (i = 0; i < 16; i++) {
        uint16_t mux = regs[R_TRIG_MUX + i / 4 * 2 + (i % 4) / 2];
        int in = (i & 1 ? mux >> 8 : mux) & TRIG_MUX_MASK;

        if ((lines & (1 << i)) && in < count && inputs[in] &&
            test_bit(inputs[in], s->bus_known) &&
            !test_bit(inputs[in], s->bus_level)) {
            return false;
        }
    }
    return true;
}

static bool sstar_cmdq_exec(SstarCmdqState *s, int n, uint32_t lo,
                            uint32_t hi)
{
    SstarCmdqEngine *e = &s->eng[n];
    uint8_t type = hi >> 24;
    uint16_t data = lo >> 16;
    /* the bits written; the driver writes 0xFFFF for all of them */
    uint16_t mask = (lo & 0xFFFF) == 0xFFFF ? 0xFFFF : ~lo & 0xFFFF;
    hwaddr a = cmdq_reg(hi);
    uint16_t cur;

    if (s->trace && type) {
        qemu_log("sstar-cmdq%d: %02x reg 0x%06x (0x%08" PRIx64 ") data "
                 "0x%04x mask 0x%04x\n", n, type, hi & 0xFFFFFF,
                 (uint64_t)a, data, mask);
    }
    switch (type) {
    case 0x00:
        break;
    case 0x10: case 0x11: case 0x12: case 0x13:
        cur = mask == 0xFFFF ? 0 : riu_read16(s, a);
        riu_write16(s, a, (cur & ~mask) | (data & mask));
        if (type & 3) {
            e->regs[R_STATUS_LO] |= SW_INT(type & 3);
            sstar_cmdq_update_irq(s);
        }
        break;
    case 0x20: {
        uint16_t ev = ~lo & 0xFFFF;

        if (s->trig_mux) {
            e->wait = cmdq_lines_up(s, n, ev) ? 0 : ev;
            return !e->wait;
        }
        if (!(ev & s->wait_events)) {
            break;
        }
        if (!(e->events & ev)) {
            e->wait = ev;
            return false;
        }
        e->events &= ~ev;
        e->wait = 0;
        break;
    }
    case 0x30:
    case 0xB0:
        cur = riu_read16(s, a);
        if (((cur & mask) == (data & mask)) != (type == 0x30)) {
            qemu_log_mask(LOG_UNIMP, "sstar-cmdq%d: poll %s 0x%04x/0x%04x "
                          "at 0x%08" PRIx64 " reads 0x%04x; going on\n", n,
                          type == 0x30 ? "for" : "past", data, mask,
                          (uint64_t)a, cur);
        }
        break;
    case 0x90:
        e->x32_mask = ~lo;
        break;
    case 0x80: {
        uint32_t v = 0;

        address_space_read(&address_space_memory, a,
                           MEMTXATTRS_UNSPECIFIED, &v, 4);
        v = (le32_to_cpu(v) & ~e->x32_mask) | (lo & e->x32_mask);
        v = cpu_to_le32(v);
        address_space_write(&address_space_memory, a,
                            MEMTXATTRS_UNSPECIFIED, &v, 4);
        e->x32_mask = UINT32_MAX;
        break;
    }
    default:
        qemu_log_mask(LOG_UNIMP, "sstar-cmdq%d: command type 0x%02x\n", n,
                      type);
        break;
    }
    return true;
}

/*
 * Run the queue from the read pointer up to the write pointer.  A
 * program may fill the ring to its end, so the read pointer may rest at
 * the end itself, and moves to the start only for a command there: that
 * keeps a ring filled from start to end distinct from an empty one.
 */
static void sstar_cmdq_run(SstarCmdqState *s, int n)
{
    SstarCmdqEngine *e = &s->eng[n];
    uint32_t start = eng32(e, R_START_LO) << 4, end = eng32(e, R_END_LO) << 4;
    uint32_t wptr = eng32(e, R_WPTR_LO) << 4;
    int count = 0;

    if (s->end_inclusive) {
        end += 16;
    }
    if (!(e->regs[R_CTRL_HI] & 1) || end <= start ||
        wptr < start || wptr > end) {
        return;
    }
    if (e->rptr < start || e->rptr > end) {
        e->rptr = start;
    }
    while (e->rptr != wptr && count++ < CMDQ_MAX_RUN) {
        uint32_t cmd[2];

        if (e->rptr == end) {
            e->rptr = start;
            if (wptr == start) {
                break;
            }
        }
        if (sstar_miu_rw_cpu(e->rptr, cmd, sizeof(cmd), false) != MEMTX_OK) {
            qemu_log_mask(LOG_GUEST_ERROR, "sstar-cmdq%d: command at "
                          "0x%08x unreadable\n", n, e->rptr);
            break;
        }
        if (!sstar_cmdq_exec(s, n, le32_to_cpu(cmd[0]),
                             le32_to_cpu(cmd[1]))) {
            break;
        }
        e->rptr += 8;
    }
    /*
     * Caught up, the read pointer is the write pointer as the driver
     * wrote it, the ring's end included: read == write is an empty ring
     * to MHal_cmdq_CheckBufferAvailTimeout, and its start a full one.
     */
    e->regs[R_RPTR_LO] = (e->rptr >> 4) & 0xFFFF;
    e->regs[R_RPTR_HI] = e->rptr >> 20;
    e->regs[R_BRPTR_LO] = (e->rptr >> 4) & 0xFFFF;
    e->regs[R_BRPTR_HI] = e->rptr >> 20;
    sstar_cmdq_update_irq(s);
}

static uint64_t sstar_cmdq_read(void *opaque, hwaddr off, unsigned size)
{
    SstarCmdqBank *b = opaque;
    SstarCmdqEngine *e = &b->s->eng[b->n];
    uint16_t v;
    int reg = (off >> 2) & (CMDQ_REGS - 1);

    if ((off & 3) >= 2) {
        return 0;
    }
    v = e->regs[reg];
    if (b->s->mask_hi && reg == R_STATUS_LO) {
        v &= ~e->regs[R_MASK_I3];           /* HalCmdqReadFinalIrqStatus */
    } else if (b->s->mask_hi && reg == R_STATUS_HI) {
        v |= e->regs[R_STATUS_LO];          /* HalCmdqReadIrqStatus, raw */
    }
    if (reg == R_STATUS_HI && !e->wait) {
        v |= b->s->idle_bits;
    }
    if (off & 1) {
        return v >> 8;
    }
    return size == 1 ? (v & 0xFF) : v;
}

static void sstar_cmdq_write(void *opaque, hwaddr off, uint64_t val,
                             unsigned size)
{
    SstarCmdqBank *b = opaque;
    SstarCmdqState *s = b->s;
    SstarCmdqEngine *e = &s->eng[b->n];
    int reg = (off >> 2) & (CMDQ_REGS - 1);
    uint16_t mask, v;

    if ((off & 3) >= 2) {
        return;
    }
    if (size == 1) {
        mask = off & 1 ? 0xFF00 : 0x00FF;
        v = off & 1 ? (val & 0xFF) << 8 : val & 0xFF;
    } else {
        mask = 0xFFFF;
        v = val;
    }
    switch (reg) {
    case R_RPTR_LO: case R_RPTR_HI:
    case R_BRPTR_LO: case R_BRPTR_HI:
    case R_STATUS_LO: case R_STATUS_HI:
        return;
    case R_CLEAR_LO:
        e->regs[R_STATUS_LO] &= ~(v & mask);
        sstar_cmdq_update_irq(s);
        return;
    case R_TRIG_CLR:
        e->events &= ~(v & mask);
        return;
    case R_START_LO: case R_START_HI:
        e->regs[reg] = (e->regs[reg] & ~mask) | (v & mask);
        e->rptr = eng32(e, R_START_LO) << 4;
        e->wait = 0;
        e->regs[R_RPTR_LO] = (e->rptr >> 4) & 0xFFFF;
        e->regs[R_RPTR_HI] = e->rptr >> 20;
        return;
    }
    e->regs[reg] = (e->regs[reg] & ~mask) | (v & mask);
    if (s->infinity3) {
        switch (reg) {
        case R_TRIG_HI:
            if (e->regs[reg] & I3_START) {
                e->regs[reg] &= ~I3_START;
                e->regs[R_STATUS_LO] |= I3_STATE_TRIG;
                sstar_cmdq_run(s, b->n);
                e->regs[R_STATUS_LO] |= I3_STATE_DONE;
            }
            sstar_cmdq_update_irq(s);
            break;
        case R_MASK_I3:
            sstar_cmdq_update_irq(s);
            break;
        }
        return;
    }
    if (reg == R_CTRL_HI && !(e->regs[reg] & 1)) {
        e->wait = 0;
    }
    switch (reg) {
    case R_WPTR_LO:
    case R_CTRL_HI:
    case R_TRIG_HI:
        sstar_cmdq_run(s, b->n);
        break;
    case R_MASK_LO:
    case R_MASK_I3:
        sstar_cmdq_update_irq(s);
        break;
    }
}

/*
 * An event for the engines that stand at a wait for it, and for nobody else:
 * one kept for later would end a wait for something that came after it.
 */
void sstar_cmdq_release(uint16_t events)
{
    SstarCmdqState *s = sstar_cmdq_dev;
    int n;

    for (n = 0; s && n < CMDQ_ENGINES; n++) {
        if (s->eng[n].wait & events) {
            s->eng[n].events |= events;
            sstar_cmdq_run(s, n);
        }
    }
}

void sstar_cmdq_trigger(uint16_t events)
{
    SstarCmdqState *s = sstar_cmdq_dev;
    int n;

    if (!s) {
        return;
    }
    for (n = 0; n < CMDQ_ENGINES; n++) {
        SstarCmdqEngine *e = &s->eng[n];

        e->events |= events;
        if (e->wait & events) {
            sstar_cmdq_run(s, n);
        }
    }
}

static void sstar_cmdq_wake(void *opaque)
{
    SstarCmdqState *s = opaque;
    int n;

    for (n = 0; n < CMDQ_ENGINES; n++) {
        if (s->eng[n].wait) {
            sstar_cmdq_run(s, n);
        }
    }
}

void sstar_cmdq_set_bus(int bus, bool level)
{
    SstarCmdqState *s = sstar_cmdq_dev;

    if (!s || bus < 0 || bus >= CMDQ_BUSES) {
        return;
    }
    set_bit(bus, s->bus_known);
    if (!level) {
        clear_bit(bus, s->bus_level);
    } else if (!test_and_set_bit(bus, s->bus_level)) {
        timer_mod(&s->wake, 0);
    }
}

static const MemoryRegionOps sstar_cmdq_ops = {
    .read = sstar_cmdq_read,
    .write = sstar_cmdq_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 2,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void sstar_cmdq_reset(DeviceState *dev)
{
    SstarCmdqState *s = SSTAR_CMDQ(dev);

    int n;

    memset(s->eng, 0, sizeof(s->eng));
    for (n = 0; n < CMDQ_ENGINES; n++) {
        s->eng[n].x32_mask = UINT32_MAX;
    }
    for (n = 0; s->trig_mux && !s->mux_i6c && n < 16; n++) {
        s->eng[0].regs[R_TRIG_MUX + n / 4 * 2 + (n % 4) / 2] |=
            n << (n & 1 ? 8 : 0);
    }
    sstar_cmdq_update_irq(s);
}

static void sstar_cmdq_init(Object *obj)
{
    SstarCmdqState *s = SSTAR_CMDQ(obj);
    int n;

    for (n = 0; n < CMDQ_ENGINES; n++) {
        s->bank[n].s = s;
        s->bank[n].n = n;
        s->eng[n].x32_mask = UINT32_MAX;
        memory_region_init_io(&s->iomem[n], obj, &sstar_cmdq_ops, &s->bank[n],
                              TYPE_SSTAR_CMDQ, CMDQ_REGS * 4);
        sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem[n]);
    }
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq1);
}

static void sstar_cmdq_realize(DeviceState *dev, Error **errp)
{
    SstarCmdqState *s = SSTAR_CMDQ(dev);

    timer_init_ns(&s->wake, QEMU_CLOCK_VIRTUAL, sstar_cmdq_wake, s);
    sstar_cmdq_dev = s;
}

static void sstar_cmdq_unrealize(DeviceState *dev)
{
    timer_del(&SSTAR_CMDQ(dev)->wake);
    if (sstar_cmdq_dev == SSTAR_CMDQ(dev)) {
        sstar_cmdq_dev = NULL;
    }
}

static const Property sstar_cmdq_props[] = {
    DEFINE_PROP_BOOL("trace", SstarCmdqState, trace, false),
    DEFINE_PROP_UINT32("idle-bits", SstarCmdqState, idle_bits, STATUS_HI_IDLE),
    DEFINE_PROP_BOOL("infinity3", SstarCmdqState, infinity3, false),
    DEFINE_PROP_BOOL("mask-hi", SstarCmdqState, mask_hi, false),
    DEFINE_PROP_BOOL("end-inclusive", SstarCmdqState, end_inclusive, false),
    DEFINE_PROP_UINT32("irq-split", SstarCmdqState, irq_split, 0),
    DEFINE_PROP_UINT32("wait-events", SstarCmdqState, wait_events, 0),
    DEFINE_PROP_BOOL("trig-mux", SstarCmdqState, trig_mux, false),
    DEFINE_PROP_BOOL("mux-i6c", SstarCmdqState, mux_i6c, false),
};

static const VMStateDescription vmstate_sstar_cmdq_engine = {
    .name = TYPE_SSTAR_CMDQ "-engine",
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SstarCmdqEngine, CMDQ_REGS),
        VMSTATE_UINT32(rptr, SstarCmdqEngine),
        VMSTATE_UINT32(x32_mask, SstarCmdqEngine),
        VMSTATE_UINT16(events, SstarCmdqEngine),
        VMSTATE_UINT16(wait, SstarCmdqEngine),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_sstar_cmdq = {
    .name = TYPE_SSTAR_CMDQ,
    .version_id = 3,
    .minimum_version_id = 3,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(eng, SstarCmdqState, CMDQ_ENGINES, 1,
                             vmstate_sstar_cmdq_engine, SstarCmdqEngine),
        VMSTATE_END_OF_LIST()
    }
};

static void sstar_cmdq_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, sstar_cmdq_reset);
    device_class_set_props(dc, sstar_cmdq_props);
    dc->vmsd = &vmstate_sstar_cmdq;
    dc->realize = sstar_cmdq_realize;
    dc->unrealize = sstar_cmdq_unrealize;
}

static const TypeInfo sstar_cmdq_info = {
    .name           = TYPE_SSTAR_CMDQ,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(SstarCmdqState),
    .instance_init  = sstar_cmdq_init,
    .class_init     = sstar_cmdq_class_init,
};

static void sstar_cmdq_register_types(void)
{
    type_register_static(&sstar_cmdq_info);
}

type_init(sstar_cmdq_register_types)
