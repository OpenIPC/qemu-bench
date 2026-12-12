/*
 * Axera AX_WDT: the real reset mechanism on this SoC -- the real
 * devicetree has NO "arm,psci*" node and NO "syscon-reboot"/
 * "syscon-poweroff" node anywhere (and a live trace of
 * TYPE_AXERA_A64's own PSCI-over-SMC conduit across an entire
 * boot+reboot cycle showed zero calls), but it does have
 * watchdog@4840000 { compatible = "axera,ax-wdt"; interrupts = <0
 * 0x95 4>; }, exactly this device's own base address.
 *
 * Confirmed live: without this device, reboot(RB_AUTOBOOT) prints
 * "reboot: Restarting system" and then the kernel falls all the way
 * through its own generic machine_restart() to a bare "while (1);"
 * fallback forever (confirmed via gdb: PC parked on a tight branch-
 * to-self, not even WFI) -- real silicon never reaches that fallback
 * because the watchdog genuinely resets it first.
 *
 * The "axera,ax-wdt" driver is in the AX620E SDK's 4.19 kernel
 * (drivers/watchdog/ax_wdt.c), and this models its register map:
 *
 *   0x00 EN             bit 0 runs the counter
 *   0x0c TIMEOUT_COUNT  the period, in units of 2^16 counter ticks
 *   0x18 COUNT_CTRL     1 then 0 loads it (the driver pulses it)
 *   0x24 CURRENT_COUNT  ticks left
 *   0x30 RESTART        0x61696370 then 0 reloads the counter (ping)
 *   0x3c INTR_CLR       1 clears the interrupt
 *   0x54 INTR           bit 0 enables it
 *
 * A period running out raises the interrupt (when enabled) and starts
 * again; the next one resets the SoC -- the driver's "suspend reboot
 * time" is twice its keep-alive timeout. Its restart handler switches
 * the counter to 24 MHz and writes a period of 0, so a reset follows at
 * once; reboot depends on nothing else (the SDK kernel's
 * machine_restart() skips PSCI, `if (0) arm_pm_restart(...)`).
 *
 * The tick rate is chosen in PERI_SYS (clk_set), outside this block:
 * the driver runs at its "clock-frequency", 32 kHz when the node has
 * none, as on the AX630C Uniview boards (OpenIPC/firmware#3176). That is
 * the model's rate. A guest at 24 MHz gets a longer period than it
 * asked for, never a shorter one. This replaces a heuristic from before
 * the source was at hand (ignore the first TIMEOUT_COUNT write, reset on
 * the next): the 5.15 Xiongmai kernel writes the count once at probe
 * (0x80be: 90 s at 24 MHz) and 0 to reboot, which this still serves, but
 * the 4.19 driver writes the count before it sets EN, so the restart's
 * write was the "first" and the board never rebooted.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/misc/axera-wdt.h"
#include "hw/sysbus.h"
#include "qom/object.h"
#include "system/runstate.h"

OBJECT_DECLARE_SIMPLE_TYPE(AxeraWdtState, AXERA_WDT)

#define AXERA_WDT_SIZE          0x400

#define WDT_CR                  0x00
#define WDT_TORR                0x04
#define WDT_CCVR                0x08
#define WDT_CRR                 0x0c
#define WDT_STAT                0x10
#define WDT_EOI                 0x14

#define AX_WDT_EN               0x00
#define AX_WDT_TIMEOUT_COUNT    0x0c
#define AX_WDT_COUNT_CTRL       0x18
#define AX_WDT_CURRENT_COUNT    0x24
#define AX_WDT_RESTART          0x30
#define AX_WDT_INTR_CLR         0x3c
#define AX_WDT_INTR             0x54
#define AX_WDT_KICK             0x61696370
#define AX_WDT_RATE             32000

#define WDT_CR_EN               BIT(0)
#define WDT_CR_RMOD             BIT(1)
#define WDT_CRR_KICK            0x76

/*
 * TIMEOUT_COUNT out of reset. The silicon's value is not known; the
 * driver's own largest (AX_MAX_COUNT >> 16) keeps an EN before the first
 * count write -- the 5.15 Xiongmai driver's order -- from resetting.
 */
#define AX_WDT_COUNT_RESET      0xffff

struct AxeraWdtState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer reset_timer;
    uint32_t cr;
    uint32_t torr;

    /* axera,ax-wdt (dw-apb=off): see the top comment */
    uint32_t ax_count;
    bool ax_intr_en;
    bool ax_expired;        /* one period ran out since the last reload */

    /*
     * dw-apb=on: a plain Synopsys DW_APB_WDT as driven by upstream
     * drivers/watchdog/dw_wdt.c ("snps,dw-wdt" -- AX620U's
     * watchdog@49aa000). Unlike AX620E's vendor driver above, that
     * driver's restart handler is the documented one: TORR=0, then
     * kick (0x76) if already enabled or set CR.WDT_EN if not, then
     * mdelay(500) waiting for the reset. So this mode counts down for
     * real: 2^(16 + TORR.TOP) cycles of clock-hz from every enable or
     * kick, then a system reset (or, with CR.RMOD, an interrupt first
     * and the reset on the following timeout). WDT_EN is sticky until
     * reset, as on the real IP. clock-hz only needs to be no faster
     * than what the guest believes the clock is, so a guest pinging
     * on schedule never times out; the restart handler's TOP=0 period
     * is 65536 cycles (~66 ms at the 1 MHz default).
     */
    bool dw_apb;
    uint32_t clock_hz;
    bool stat;
};

static void axera_wdt_dw_restart(AxeraWdtState *s)
{
    uint32_t top = s->torr & 0xf;
    uint64_t cycles = 1ULL << (16 + top);

    timer_mod(&s->reset_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              muldiv64(cycles, NANOSECONDS_PER_SECOND, s->clock_hz));
}

static uint64_t axera_wdt_ax_period_ns(AxeraWdtState *s)
{
    return muldiv64((uint64_t)s->ax_count << 16, NANOSECONDS_PER_SECOND,
                    AX_WDT_RATE);
}

/* Reload the counter: a full period from now */
static void axera_wdt_ax_reload(AxeraWdtState *s)
{
    s->ax_expired = false;
    if (s->cr & WDT_CR_EN) {
        timer_mod(&s->reset_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  axera_wdt_ax_period_ns(s));
    } else {
        timer_del(&s->reset_timer);
    }
}

static void axera_wdt_reset_fire(void *opaque)
{
    AxeraWdtState *s = opaque;

    if (!s->dw_apb && s->ax_count && !s->ax_expired) {
        s->ax_expired = true;
        if (s->ax_intr_en) {
            qemu_irq_raise(s->irq);
        }
        timer_mod(&s->reset_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  axera_wdt_ax_period_ns(s));
        return;
    }

    if (s->dw_apb && (s->cr & WDT_CR_RMOD) && !s->stat) {
        s->stat = true;
        qemu_irq_raise(s->irq);
        axera_wdt_dw_restart(s);
        return;
    }
    qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
}

static uint64_t axera_wdt_dw_read(AxeraWdtState *s, hwaddr offset)
{
    switch (offset) {
    case WDT_CR:
        return s->cr;
    case WDT_TORR:
        return s->torr;
    case WDT_CCVR:
        if (timer_pending(&s->reset_timer)) {
            int64_t ns = timer_expire_time_ns(&s->reset_timer) -
                         qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

            return ns > 0 ? muldiv64(ns, s->clock_hz,
                                     NANOSECONDS_PER_SECOND) : 0;
        }
        return 0;
    case WDT_STAT:
        return s->stat;
    case WDT_EOI:
        s->stat = false;
        qemu_irq_lower(s->irq);
        return 0;
    default:
        return 0;
    }
}

static void axera_wdt_dw_write(AxeraWdtState *s, hwaddr offset,
                               uint32_t value)
{
    switch (offset) {
    case WDT_CR:
        if ((value & WDT_CR_EN) && !(s->cr & WDT_CR_EN)) {
            s->cr = value;
            axera_wdt_dw_restart(s);
        }
        s->cr = value | (s->cr & WDT_CR_EN);
        break;
    case WDT_TORR:
        s->torr = value;
        break;
    case WDT_CRR:
        if ((s->cr & WDT_CR_EN) && (value & 0xff) == WDT_CRR_KICK) {
            s->stat = false;
            qemu_irq_lower(s->irq);
            axera_wdt_dw_restart(s);
        }
        break;
    default:
        break;
    }
}

static uint64_t axera_wdt_read(void *opaque, hwaddr offset, unsigned size)
{
    AxeraWdtState *s = opaque;

    if (s->dw_apb) {
        return axera_wdt_dw_read(s, offset);
    }
    switch (offset) {
    case AX_WDT_EN:
        return s->cr & WDT_CR_EN;
    case AX_WDT_TIMEOUT_COUNT:
        return s->ax_count;
    case AX_WDT_CURRENT_COUNT:
        if (timer_pending(&s->reset_timer)) {
            int64_t ns = timer_expire_time_ns(&s->reset_timer) -
                         qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

            return ns > 0 ? muldiv64(ns, AX_WDT_RATE,
                                     NANOSECONDS_PER_SECOND) : 0;
        }
        return 0;
    case AX_WDT_INTR:
        return s->ax_intr_en;
    default:
        return 0;
    }
}

static void axera_wdt_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size)
{
    AxeraWdtState *s = opaque;

    if (s->dw_apb) {
        axera_wdt_dw_write(s, offset, value);
        return;
    }
    switch (offset) {
    case AX_WDT_EN:
        if ((value & WDT_CR_EN) != (s->cr & WDT_CR_EN)) {
            s->cr = value & WDT_CR_EN;
            axera_wdt_ax_reload(s);
        }
        break;
    case AX_WDT_TIMEOUT_COUNT:
        /* the 5.15 Xiongmai driver writes it without COUNT_CTRL */
        s->ax_count = value;
        axera_wdt_ax_reload(s);
        break;
    case AX_WDT_COUNT_CTRL:
        if (value & 1) {
            axera_wdt_ax_reload(s);
        }
        break;
    case AX_WDT_RESTART:
        if (value == AX_WDT_KICK) {
            axera_wdt_ax_reload(s);
        }
        break;
    case AX_WDT_INTR_CLR:
        if (value & 1) {
            qemu_irq_lower(s->irq);
        }
        break;
    case AX_WDT_INTR:
        s->ax_intr_en = value & 1;
        break;
    default:
        break;
    }
}

static const MemoryRegionOps axera_wdt_ops = {
    .read = axera_wdt_read,
    .write = axera_wdt_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void axera_wdt_reset(DeviceState *dev)
{
    AxeraWdtState *s = AXERA_WDT(dev);

    timer_del(&s->reset_timer);
    s->cr = 0;
    s->torr = 0;
    s->ax_count = AX_WDT_COUNT_RESET;
    s->ax_intr_en = false;
    s->ax_expired = false;
    s->stat = false;
    qemu_set_irq(s->irq, 0);
}

static void axera_wdt_realize(DeviceState *dev, Error **errp)
{
    AxeraWdtState *s = AXERA_WDT(dev);

    timer_init_ns(&s->reset_timer, QEMU_CLOCK_VIRTUAL,
                 axera_wdt_reset_fire, s);
    memory_region_init_io(&s->iomem, OBJECT(s), &axera_wdt_ops, s,
                          TYPE_AXERA_WDT, AXERA_WDT_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq);
}

static const Property axera_wdt_properties[] = {
    DEFINE_PROP_BOOL("dw-apb", AxeraWdtState, dw_apb, false),
    DEFINE_PROP_UINT32("clock-hz", AxeraWdtState, clock_hz, 1000000),
};

static void axera_wdt_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = axera_wdt_realize;
    device_class_set_props(dc, axera_wdt_properties);
    device_class_set_legacy_reset(dc, axera_wdt_reset);
}

static const TypeInfo axera_wdt_info = {
    .name = TYPE_AXERA_WDT,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(AxeraWdtState),
    .class_init = axera_wdt_class_init,
};

static void axera_wdt_register_types(void)
{
    type_register_static(&axera_wdt_info);
}

type_init(axera_wdt_register_types)
