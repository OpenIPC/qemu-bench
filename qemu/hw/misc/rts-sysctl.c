/*
 * Realtek RTS3903 system controller (0x18860000): resets, clocks, PLLs,
 * watchdog, eFuse and the chip ID.
 *
 *   0x0000  bus resets, self-clearing    0x0004 / 0x0008  held resets
 *   0x0010  bit 0: the DDR PHY's PLL is locked
 *   0x0028  boot strap: bits 7:4 are the load mode, 0 = SPI NOR
 *   0x1000  clock changes and gates (plain storage)
 *   0x2000  watchdog
 *   0x4100 / 0x4200 / 0x4300 / 0x4400  PLL0-3: CTRL bit 0 enables,
 *           0x0c the ratio, 0x14 bit 0 = locked
 *   0x5000  eFuse (all zero)
 *   0xf010  chip ID: version, revision << 16, ISP version << 24
 *
 * From the vendor kernel's arch/rlx/bsp (clock.c, force-reset.c, prom.c)
 * and drivers/watchdog/rtsx_wdt.c.  The ID is the one RTS3903N cameras
 * print at boot.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "hw/sysbus.h"
#include "system/watchdog.h"

#define TYPE_RTS_SYSCTL "rts-sysctl"
OBJECT_DECLARE_SIMPLE_TYPE(RtsSysctlState, RTS_SYSCTL)

#define SYSCTL_SIZE     0x10000
#define R_BUS_RESET     0x0000
#define R_DDR_STATUS    0x0010
#define R_WDT_CFG       0x2000
#define   WDT_EN        0x1
#define   WDT_RST_EN    0x2
#define   WDT_RST_PMU   0x10    /* through the PMU, on some boards */
#define R_WDT_CTL       0x2004
#define R_PLL0          0x4100
#define   PLL_STATUS    0x14
#define   PLL_RATIO     0x0c    /* 25 MHz x (this + 2) */
#define R_CPU_CLK       0x1010
#define   CPU_CLK_500M  0x01000003  /* on, PLL1 / 2, not divided */
#define R_CHIP_ID       0xf010
#define   CHIP_ID       0x01010002

struct RtsSysctlState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    QEMUTimer *wdt;
    uint32_t regs[SYSCTL_SIZE / 4];
};

static void rts_wdt_expired(void *opaque)
{
    watchdog_perform_action();
}

static void rts_wdt_restart(RtsSysctlState *s)
{
    uint32_t cfg = s->regs[R_WDT_CFG / 4];

    if ((cfg & WDT_EN) && (cfg & (WDT_RST_EN | WDT_RST_PMU))) {
        /* 1, 2, 4 or 8 seconds */
        timer_mod(s->wdt, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  (NANOSECONDS_PER_SECOND << extract32(cfg, 2, 2)));
    } else {
        timer_del(s->wdt);
    }
}

static uint64_t rts_sysctl_read(void *opaque, hwaddr addr, unsigned size)
{
    RtsSysctlState *s = opaque;

    if (addr == R_DDR_STATUS) {
        return 1;
    }
    if (addr >= R_PLL0 && addr < R_PLL0 + 0x400 &&
        (addr & 0xff) == PLL_STATUS) {
        return 1;
    }
    return s->regs[addr / 4];
}

static void rts_sysctl_write(void *opaque, hwaddr addr, uint64_t val,
                             unsigned size)
{
    RtsSysctlState *s = opaque;

    switch (addr) {
    case R_BUS_RESET:
    case R_CHIP_ID:
        return;
    case R_WDT_CTL:
        if (val & 1) {
            rts_wdt_restart(s);
        }
        return;
    }
    s->regs[addr / 4] = val;
    if (addr == R_WDT_CFG) {
        rts_wdt_restart(s);
    }
}

static const MemoryRegionOps rts_sysctl_ops = {
    .read = rts_sysctl_read,
    .write = rts_sysctl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static void rts_sysctl_reset(DeviceState *dev)
{
    RtsSysctlState *s = RTS_SYSCTL(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[R_CHIP_ID / 4] = CHIP_ID;
    /*
     * What the vendor U-Boot leaves: PLL0 at 1.2 GHz, PLL1 at 1 GHz, the
     * CPU at 500 MHz.  The kernel takes its timer rate from here.
     */
    s->regs[(R_PLL0 + PLL_RATIO) / 4] = 46;
    s->regs[(R_PLL0 + 0x100 + PLL_RATIO) / 4] = 38;
    s->regs[R_CPU_CLK / 4] = CPU_CLK_500M;
    timer_del(s->wdt);
}

static void rts_sysctl_realize(DeviceState *dev, Error **errp)
{
    RtsSysctlState *s = RTS_SYSCTL(dev);

    memory_region_init_io(&s->iomem, OBJECT(s), &rts_sysctl_ops, s,
                          TYPE_RTS_SYSCTL, SYSCTL_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    s->wdt = timer_new_ns(QEMU_CLOCK_VIRTUAL, rts_wdt_expired, s);
}

static void rts_sysctl_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rts_sysctl_realize;
    device_class_set_legacy_reset(dc, rts_sysctl_reset);
}

static const TypeInfo rts_sysctl_info = {
    .name = TYPE_RTS_SYSCTL,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RtsSysctlState),
    .class_init = rts_sysctl_class_init,
};

static void rts_sysctl_register(void)
{
    type_register_static(&rts_sysctl_info);
}

type_init(rts_sysctl_register)
