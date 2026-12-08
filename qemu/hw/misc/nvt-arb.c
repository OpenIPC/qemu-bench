/*
 * Novatek NA51103 DRAM arbiter ("nvt,nvt_arb", 0x2_F0080000, SPI 33):
 * its address-range protection, the "TZASC" BL31 sets up.
 *
 * BL31 v2.2 on the NT98332 boards ("TZASC config: 0x00100000@0x01f00000
 * (RW/N) Ree") keeps the normal world out of its own 1 MiB: protection
 * set 2 write-protects it and set 3 read-protects it for the DMA channel
 * CPU_NS.  The layout is the one of the vendor ddr_arb.ko (arb_enable_wp,
 * arb_disable_wp, arb_isr, its "dram_protect" help: sets 0..4 "IN", 5
 * "OUT", levels WP / WD / RP / RD), which BL31 carries too:
 *
 *   0x190 INT_EN    0x194 INT_STS (write 1 to clear):  bit p an access
 *                   outside set 5's range by port p, bit 8 + p one inside
 *                   an IN set's (p 0..5; port 0 is the CPU's channels)
 *   0x440 + 8n      set n's channel mask, channels 0..31; +4: 32..63
 *                   (channel 0 CPU_S, 1 CPU_NS)
 *   0x48C           set n's level at [4n + 1 : 4n] (set 5 at [21:20]):
 *                   0 WP write protect, 1 WD write detect, 2 RP read
 *                   protect, 3 RD read detect
 *   0x490 + 8n      IN set n's first and last byte (n 0..4)
 *   0x4B8 / 0x4BC   the OUT set's
 *   0x4D0 / 0x4D4   per port, byte p: the IN sets an access hit
 *   0x4E0 + 8p      port p's offending address; +4 [4:0] its channel
 *                   within the port
 *
 * A set with an empty mask is off.  The model knows two requesters, the
 * CPUs: secure accesses are channel 0, non-secure ones channel 1; device
 * DMA is not told apart and never checked.  A protected access is not
 * done and answers with a bus error, so the CPU takes an external abort
 * (MEMTX_FAULT: qemu/patches/0033, as the board ignores other failures);
 * a detected one is done; both are logged and interrupt when INT_EN says
 * so.  The DRAM is mapped as it is; the ranges the sets watch are
 * covered by windows onto an I/O region that checks each access and does
 * the allowed ones on the DRAM (MMIO 1, a container the board maps over
 * the DRAM with a higher priority; empty when no set with a CPU channel
 * is on).  The windows change only when a set does, with the usual
 * memory-map update under the big lock -- not with IOMMU notifications
 * into running TCG code, which crashed vCPU threads now and then while
 * BL31 set the protection up.  A watched range is watched for every requester (a
 * secure access through it is checked and passes; device DMA through it
 * is done as it is, 8 bytes at most an access), so code run from it
 * (BL31's own) runs one instruction a block, as TCG runs code from I/O;
 * the OUT set, when on, watches all the DRAM outside its range.
 *
 * The arbiter's other registers (priorities, monitors, the loader's
 * set-up) read as zero and ignore writes, as before this model, apart
 * from the priorities 0x540..0x564 and the grant counts 0x61C / 0x620,
 * which keep what is written (ddr_arb.ko's dram_info shows them).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "system/memory.h"

#define TYPE_NVT_ARB "nvt-arb"
OBJECT_DECLARE_SIMPLE_TYPE(NvtArbState, NVT_ARB)

#define ARB_SIZE        0x1000
#define ARB_INT_EN      0x190
#define ARB_INT_STS     0x194
#define ARB_MASK(n)     (0x440 + 8 * (n))
#define ARB_LEVEL       0x48C
#define ARB_IN(n)       (0x490 + 8 * (n))
#define ARB_OUT         0x4B8
#define ARB_HIT         0x4D0
#define ARB_LOG(p)      (0x4E0 + 8 * (p))

#define ARB_SETS        6       /* 0..4 IN, 5 OUT */
#define ARB_OUT_SET     5
#define ARB_PORTS       6

enum { LVL_WP, LVL_WD, LVL_RP, LVL_RD };

#define ARB_WINS        (ARB_SETS + 1)  /* the OUT set may need two */
#define ARB_CPU_CHS     3ULL            /* channels 0 CPU_S, 1 CPU_NS */
#define ARB_PAGE        0x1000ULL

struct NvtArbState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    MemoryRegion over;          /* over the DRAM: the windows */
    MemoryRegion check;         /* the checking I/O region, DRAM-sized */
    MemoryRegion win[ARB_WINS];
    MemoryRegion *dram;
    AddressSpace dram_as;
    qemu_irq irq;
    uint32_t regs[ARB_SIZE / 4];
};

static uint32_t *reg(NvtArbState *s, hwaddr off)
{
    return &s->regs[off / 4];
}

static uint64_t arb_mask(NvtArbState *s, int n)
{
    return *reg(s, ARB_MASK(n)) | (uint64_t)*reg(s, ARB_MASK(n) + 4) << 32;
}

static int arb_level(NvtArbState *s, int n)
{
    return (*reg(s, ARB_LEVEL) >> (4 * n)) & 3;
}

/* set n's range, first and last byte */
static void arb_range(NvtArbState *s, int n, uint64_t *lo, uint64_t *hi)
{
    hwaddr r = n == ARB_OUT_SET ? ARB_OUT : ARB_IN(n);

    *lo = *reg(s, r);
    *hi = *reg(s, r + 4);
}

/* Does set n watch [a, a + len) for channel ch? */
static bool arb_watches(NvtArbState *s, int n, int ch, uint64_t a,
                        uint64_t len)
{
    uint64_t lo, hi;

    if (ch < 0 || !(arb_mask(s, n) >> ch & 1)) {
        return false;
    }
    arb_range(s, n, &lo, &hi);
    if (n == ARB_OUT_SET) {
        /* anything not wholly inside the range */
        return lo > hi || a < lo || a + len - 1 > hi;
    }
    return lo <= hi && a <= hi && a + len - 1 >= lo;
}

static void arb_update_irq(NvtArbState *s)
{
    qemu_set_irq(s->irq, !!(*reg(s, ARB_INT_STS) & *reg(s, ARB_INT_EN) &
                            0xFFFFF));
}

/*
 * A window onto the checking region over [lo, hi] of the DRAM, in pages;
 * the windows are made once and only moved, sized and switched on or off.
 */
static void arb_window(NvtArbState *s, int *w, uint64_t lo, uint64_t hi)
{
    uint64_t size = memory_region_size(s->dram);

    if (*w >= ARB_WINS || lo > hi || lo >= size) {
        return;
    }
    lo &= ~(ARB_PAGE - 1);
    hi = MIN(hi | (ARB_PAGE - 1), size - 1);
    memory_region_set_size(&s->win[*w], hi - lo + 1);
    memory_region_set_alias_offset(&s->win[*w], lo);
    memory_region_set_address(&s->win[*w], lo);
    memory_region_set_enabled(&s->win[*w], true);
    (*w)++;
}

/* the windows over the ranges the sets watch now */
static void arb_remap(NvtArbState *s)
{
    uint64_t size = memory_region_size(s->dram), lo, hi;
    int n, w = 0;

    memory_region_transaction_begin();
    for (n = 0; n < ARB_SETS; n++) {
        if (!(arb_mask(s, n) & ARB_CPU_CHS)) {
            continue;                   /* it checks nothing the model has */
        }
        arb_range(s, n, &lo, &hi);
        if (n != ARB_OUT_SET) {
            arb_window(s, &w, lo, hi);
        } else if (lo > hi) {
            arb_window(s, &w, 0, size - 1);
        } else {
            if (lo) {
                arb_window(s, &w, 0, lo - 1);
            }
            if (hi + 1 < size) {
                arb_window(s, &w, hi + 1, size - 1);
            }
        }
    }
    for (; w < ARB_WINS; w++) {
        memory_region_set_enabled(&s->win[w], false);
    }
    memory_region_transaction_commit();
}

/*
 * An access the sets watch: logged for each set it falls foul of (an IN
 * set when inside, the OUT set when outside); false when one protects
 * against it.
 */
static bool arb_check(NvtArbState *s, hwaddr addr, unsigned size,
                      MemTxAttrs attrs, bool write)
{
    int ch = attrs.unspecified ? -1 : !attrs.secure;
    const int port = 0, id = ch;        /* CPU_S / CPU_NS: port 0 */
    uint32_t in_hit = 0, sts = 0;
    bool ok = true;
    int n, lvl;

    for (n = 0; n < ARB_SETS; n++) {
        if (!arb_watches(s, n, ch, addr, size)) {
            continue;
        }
        lvl = arb_level(s, n);
        if (write != (lvl == LVL_WP || lvl == LVL_WD)) {
            continue;
        }
        if (lvl == LVL_WP || lvl == LVL_RP) {
            ok = false;
        }
        if (n == ARB_OUT_SET) {
            sts |= 1u << port;
        } else {
            sts |= 1u << (8 + port);
            in_hit |= 1u << n;
        }
    }
    if (sts) {
        hwaddr hit = ARB_HIT + (port / 4) * 4;

        *reg(s, hit) |= in_hit << (8 * (port % 4));
        *reg(s, ARB_LOG(port)) = addr;
        *reg(s, ARB_LOG(port) + 4) = id;
        *reg(s, ARB_INT_STS) |= sts;
        arb_update_irq(s);
        qemu_log_mask(LOG_GUEST_ERROR, "nvt-arb: %s %s 0x%" HWADDR_PRIx
                      " by CPU_%s\n", ok ? "detected" : "protected against",
                      write ? "write" : "read", addr, ch ? "NS" : "S");
    }
    return ok;
}

static MemTxResult arb_check_read(void *opaque, hwaddr addr, uint64_t *data,
                                  unsigned size, MemTxAttrs attrs)
{
    NvtArbState *s = opaque;

    *data = 0;
    if (!arb_check(s, addr, size, attrs, false)) {
        return MEMTX_ERROR | MEMTX_FAULT;
    }
    switch (size) {
    case 1:
        *data = address_space_ldub(&s->dram_as, addr, attrs, NULL);
        break;
    case 2:
        *data = address_space_lduw_le(&s->dram_as, addr, attrs, NULL);
        break;
    case 4:
        *data = address_space_ldl_le(&s->dram_as, addr, attrs, NULL);
        break;
    default:
        *data = address_space_ldq_le(&s->dram_as, addr, attrs, NULL);
        break;
    }
    return MEMTX_OK;
}

static MemTxResult arb_check_write(void *opaque, hwaddr addr, uint64_t data,
                                   unsigned size, MemTxAttrs attrs)
{
    NvtArbState *s = opaque;

    if (!arb_check(s, addr, size, attrs, true)) {
        return MEMTX_ERROR | MEMTX_FAULT;
    }
    switch (size) {
    case 1:
        address_space_stb(&s->dram_as, addr, data, attrs, NULL);
        break;
    case 2:
        address_space_stw_le(&s->dram_as, addr, data, attrs, NULL);
        break;
    case 4:
        address_space_stl_le(&s->dram_as, addr, data, attrs, NULL);
        break;
    default:
        address_space_stq_le(&s->dram_as, addr, data, attrs, NULL);
        break;
    }
    return MEMTX_OK;
}

static const MemoryRegionOps arb_check_ops = {
    .read_with_attrs = arb_check_read,
    .write_with_attrs = arb_check_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,
    .impl.min_access_size = 1,
    .impl.max_access_size = 8,
};

/* the registers this model keeps; the rest read as zero */
static bool arb_kept(hwaddr off)
{
    return off == ARB_INT_EN || off == ARB_INT_STS ||
           (off >= ARB_MASK(0) && off < ARB_MASK(ARB_SETS)) ||
           (off >= ARB_LEVEL && off < ARB_LOG(ARB_PORTS)) ||
           (off >= 0x540 && off <= 0x564) || off == 0x61C || off == 0x620;
}

static uint64_t nvt_arb_read(void *opaque, hwaddr off, unsigned size)
{
    NvtArbState *s = opaque;

    if (!arb_kept(off)) {
        qemu_log_mask(LOG_UNIMP, "nvt-arb: read 0x%03" HWADDR_PRIx "\n", off);
        return 0;
    }
    return *reg(s, off);
}

static void nvt_arb_write(void *opaque, hwaddr off, uint64_t val,
                          unsigned size)
{
    NvtArbState *s = opaque;

    if (!arb_kept(off)) {
        qemu_log_mask(LOG_UNIMP, "nvt-arb: write 0x%03" HWADDR_PRIx
                      " = 0x%08" PRIx64 "\n", off, val);
        return;
    }
    if (off == ARB_INT_STS) {
        *reg(s, off) &= ~val;
    } else if (off >= ARB_HIT && off < ARB_LOG(0)) {
        *reg(s, off) &= ~val;           /* the hit bitmaps clear likewise */
    } else if (off >= ARB_LOG(0) && off < ARB_LOG(ARB_PORTS)) {
        return;                         /* the logs are the arbiter's */
    } else {
        *reg(s, off) = val;
        if (off >= ARB_MASK(0) && off < ARB_HIT) {
            arb_remap(s);
        }
    }
    arb_update_irq(s);
}

static const MemoryRegionOps nvt_arb_ops = {
    .read = nvt_arb_read,
    .write = nvt_arb_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void nvt_arb_reset(DeviceState *dev)
{
    NvtArbState *s = NVT_ARB(dev);

    memset(s->regs, 0, sizeof(s->regs));
    if (s->dram) {
        arb_remap(s);
    }
    qemu_irq_lower(s->irq);
}

static void nvt_arb_realize(DeviceState *dev, Error **errp)
{
    NvtArbState *s = NVT_ARB(dev);
    Object *obj = OBJECT(dev);
    uint64_t size;
    int n;

    if (!s->dram) {
        error_setg(errp, "nvt-arb: the 'dram' link is not set");
        return;
    }
    size = memory_region_size(s->dram);
    memory_region_init(&s->over, obj, "nvt-arb-over", size);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->over);
    memory_region_init_io(&s->check, obj, &arb_check_ops, s,
                          "nvt-arb-check", size);
    for (n = 0; n < ARB_WINS; n++) {
        memory_region_init_alias(&s->win[n], obj, "nvt-arb-window",
                                 &s->check, 0, ARB_PAGE);
        memory_region_set_enabled(&s->win[n], false);
        memory_region_add_subregion_overlap(&s->over, 0, &s->win[n], 0);
    }
    address_space_init(&s->dram_as, s->dram, "nvt-arb-dram");
}

static void nvt_arb_init(Object *obj)
{
    NvtArbState *s = NVT_ARB(obj);

    memory_region_init_io(&s->iomem, obj, &nvt_arb_ops, s, TYPE_NVT_ARB,
                          ARB_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static int nvt_arb_post_load(void *opaque, int version_id)
{
    arb_remap(opaque);
    return 0;
}

static const VMStateDescription vmstate_nvt_arb = {
    .name = TYPE_NVT_ARB,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = nvt_arb_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NvtArbState, ARB_SIZE / 4),
        VMSTATE_END_OF_LIST()
    }
};

static const Property nvt_arb_properties[] = {
    DEFINE_PROP_LINK("dram", NvtArbState, dram, TYPE_MEMORY_REGION,
                     MemoryRegion *),
};

static void nvt_arb_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Novatek NA51103 DRAM arbiter (address-range protection)";
    dc->realize = nvt_arb_realize;
    dc->vmsd = &vmstate_nvt_arb;
    device_class_set_legacy_reset(dc, nvt_arb_reset);
    device_class_set_props(dc, nvt_arb_properties);
}

static const TypeInfo nvt_arb_types[] = {
    {
        .name = TYPE_NVT_ARB,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(NvtArbState),
        .instance_init = nvt_arb_init,
        .class_init = nvt_arb_class_init,
    },
};

DEFINE_TYPES(nvt_arb_types)
