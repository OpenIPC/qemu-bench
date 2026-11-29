/*
 * Novatek NA51089 (NT9856x) TOP block: pinmux, pad, chip version.
 *
 * Storage for the pinmux and GPIO-function registers the vendor pinctrl
 * driver (drivers/pinctrl/novatek/na51089) and the loader program, plus
 * the read-only version word:
 *
 *   0x00 the boot straps as latched at reset: BS[3:0] the boot source the
 *        loader's utl_get_bootsrc() reads, BS[9:8] the Ethernet PHY
 *   0xF0 TOP_VERSION_REG  bits [31:16] CHIP_ID, 0x7021 on NA51089
 *                         (plat-na51089/top.h, CHIP_NA51089); the low
 *                         half is the die revision and reads 0.
 *
 * One pad function is followed, for a board with a chip that needs it:
 * SP2_CLK on its third pad, D_GPIO4 (PIN_MISC_CFG_SP2CLK_3RD).  The
 * "sp2-clk" clock input, from nvt-cg, reaches the "sp2-clk-pad" output
 * while 0x18 [11:10] is 3 and 0xD0 bit 4, the pad's GPIO function, is
 * clear.
 *
 * nvt_get_chip_id() reads it through the "nvt,nvt_top" node's first reg
 * entry (drivers/pinctrl/novatek/na51089/na51089_pinmux_host.c), and
 * nvt_serial branches on it; U-Boot's nvt_get_chip_id() (mach-novatek/nvt_na51089_a32/soc.c)
 * reads 0xF00100F0 directly.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/clock.h"
#include "hw/qdev-clock.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_NVT_TOP "nvt-top"
OBJECT_DECLARE_SIMPLE_TYPE(NvtTopState, NVT_TOP)

#define NVT_TOP_SIZE        0x2000
#define NVT_TOP_VERSION     0xF0
#define NVT_TOP_REG6        0x18
#define NVT_TOP_SP2CLK      (3u << 10)  /* all ones: the third pad */
#define NVT_TOP_DGPIO       0xD0
#define NVT_TOP_DGPIO4      (1u << 4)

struct NvtTopState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t regs[NVT_TOP_SIZE / 4];
    uint32_t chip_id;
    uint32_t strap;
    Clock *sp2_clk;
    Clock *sp2_clk_pad;
};

static uint64_t nvt_top_sp2_pad_period(NvtTopState *s)
{
    bool routed = (s->regs[NVT_TOP_REG6 / 4] & NVT_TOP_SP2CLK) ==
                  NVT_TOP_SP2CLK &&
                  !(s->regs[NVT_TOP_DGPIO / 4] & NVT_TOP_DGPIO4);

    return routed ? clock_get(s->sp2_clk) : 0;
}

static void nvt_top_sp2_update(void *opaque, ClockEvent event)
{
    NvtTopState *s = opaque;

    clock_update(s->sp2_clk_pad, nvt_top_sp2_pad_period(s));
}

static uint64_t nvt_top_read(void *opaque, hwaddr offset, unsigned size)
{
    NvtTopState *s = opaque;

    if (offset == NVT_TOP_VERSION) {
        return s->chip_id << 16;
    }
    return s->regs[offset / 4];
}

static void nvt_top_write(void *opaque, hwaddr offset, uint64_t val,
                          unsigned size)
{
    NvtTopState *s = opaque;

    if (offset == NVT_TOP_VERSION) {
        qemu_log_mask(LOG_GUEST_ERROR, "nvt-top: write to TOP_VERSION\n");
        return;
    }
    s->regs[offset / 4] = val;
    if (offset == NVT_TOP_REG6 || offset == NVT_TOP_DGPIO) {
        nvt_top_sp2_update(s, ClockUpdate);
    }
}

static const MemoryRegionOps nvt_top_ops = {
    .read = nvt_top_read,
    .write = nvt_top_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    /* NA51103's loader reads the BL31 entry at 0x1200 with one 64-bit load */
    .valid.max_access_size = 8,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void nvt_top_reset(DeviceState *dev)
{
    NvtTopState *s = NVT_TOP(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[0] = s->strap;
    nvt_top_sp2_update(s, ClockUpdate);
}

static void nvt_top_init(Object *obj)
{
    NvtTopState *s = NVT_TOP(obj);

    memory_region_init_io(&s->iomem, obj, &nvt_top_ops, s, TYPE_NVT_TOP,
                          NVT_TOP_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    s->sp2_clk = qdev_init_clock_in(DEVICE(obj), "sp2-clk",
                                    nvt_top_sp2_update, s, ClockUpdate);
    s->sp2_clk_pad = qdev_init_clock_out(DEVICE(obj), "sp2-clk-pad");
}

/* set, with no update: whatever takes the pad's clock migrates its own */
static int nvt_top_post_load(void *opaque, int version_id)
{
    NvtTopState *s = opaque;

    clock_set(s->sp2_clk_pad, nvt_top_sp2_pad_period(s));
    return 0;
}

static const VMStateDescription vmstate_nvt_top = {
    .name = TYPE_NVT_TOP,
    .version_id = 2,
    .minimum_version_id = 1,
    .post_load = nvt_top_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NvtTopState, NVT_TOP_SIZE / 4),
        VMSTATE_CLOCK_V(sp2_clk, NvtTopState, 2),
        VMSTATE_END_OF_LIST()
    }
};

static const Property nvt_top_properties[] = {
    DEFINE_PROP_UINT32("chip-id", NvtTopState, chip_id, 0x7021),
    DEFINE_PROP_UINT32("strap", NvtTopState, strap, 0),
};

static void nvt_top_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, nvt_top_reset);
    device_class_set_props(dc, nvt_top_properties);
    dc->vmsd = &vmstate_nvt_top;
}

static const TypeInfo nvt_top_info = {
    .name = TYPE_NVT_TOP,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NvtTopState),
    .instance_init = nvt_top_init,
    .class_init = nvt_top_class_init,
};

static void nvt_top_register_types(void)
{
    type_register_static(&nvt_top_info);
}

type_init(nvt_top_register_types)
