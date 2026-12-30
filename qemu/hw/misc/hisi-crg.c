/*
 * HiSilicon Clock/Reset Generator (CRG).
 *
 * Provides a simple read/write register bank so the kernel's clock
 * driver can probe without hanging. PLL status registers always
 * report "locked" (bit 28 set).
 *
 * When cpu_srst_offset is set (e.g. 0x78 for CV500/DV300), the CPU1
 * soft-reset request bit of that register drives the "cpu1-reset" GPIO
 * output (1 = held in reset).  The machine wires it to CPU1's power
 * state, so the kernel releasing the bit starts CPU1 like silicon does.
 * "cpu-srst-mask" picks the bits that hold CPU1 in reset (any set = in
 * reset; default bit 2) and "cpu-srst-reset" the register's reset value,
 * for the SoCs that moved them (Goke xmorca: bits 7 and 20).
 *
 * Clock gates: for each block given to hisi_crg_add_clk_gate() an overlay
 * covers the block's registers while its gate bit is 0, and an access then
 * does what it does on silicon: the CPU hangs, or the read returns 0.
 * Without that a guest that turns off a clock somebody still needs runs
 * fine here and hangs on the camera (OpenIPC/firmware#3399: Linux's
 * clk_disable_unused() turned the OTP clock off under open_sys.ko).
 *
 * Copyright (c) 2026 OpenIPC.
 * Written by Dmitry Ilyin
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "system/address-spaces.h"
#include "migration/vmstate.h"
#include "hw/arm/hisilicon.h"

#define TYPE_HISI_CRG "hisi-crg"
OBJECT_DECLARE_SIMPLE_TYPE(HisiCrgState, HISI_CRG)

#define HISI_CRG_REG_SIZE  0x10000
#define HISI_CRG_REG_COUNT (HISI_CRG_REG_SIZE / 4)

/*
 * CPU soft-reset register bits (from SDK: arch/arm/mach-hibvt/).
 * Bit 2 = CPU1 reset request, bit 4 = CPU1 debug reset request.
 * Clearing CPU1_SRST_REQ releases CPU1 from reset.
 */
#define CPU1_SRST_REQ  (1 << 2)
#define DBG1_SRST_REQ  (1 << 4)

/*
 * PLL lock bit — HiSilicon CRG drivers check bit 28 of PLL status
 * registers to confirm PLL has locked before using the clock.
 */
#define PLL_LOCK_BIT  (1 << 28)

/* Known PLL status register offsets (from SDK clock drivers) */
#define HISI_PLL_APLL_STATUS  0x0004  /* APLL */
#define HISI_PLL_DPLL_STATUS  0x0014  /* DPLL */
#define HISI_PLL_VPLL_STATUS  0x0024  /* VPLL */
#define HISI_PLL_EPLL_STATUS  0x0034  /* EPLL */

typedef struct {
    HisiCrgState *crg;
    HisiClkGate cfg;
    MemoryRegion overlay;   /* enabled while the gate is off */
    void (*stall)(void);
    bool warn_only;
    bool reported;          /* once per turn-off, not once per poll */
    bool forwarding;        /* warn_only: served until the next turn-off */
    bool boot_known;
    bool boot_on;           /* gate state the boot loader left */
} HisiCrgGate;

struct HisiCrgState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    uint32_t regs[HISI_CRG_REG_COUNT];
    uint32_t cpu_srst_offset;   /* 0 = disabled, e.g. 0x78 for CV500 */
    uint32_t pll_lock_offset;   /* per-PLL lock status, 0 = none */
    uint32_t pll_lock_bits;     /* bits that read as locked there */
    uint32_t cpu_srst_mask;     /* bits holding CPU1 in reset */
    uint32_t cpu_srst_reset;    /* that register's reset value */
    qemu_irq cpu1_reset;        /* CPU1 reset level, 1 = in reset */
    /*
     * Reset handshakes: a write to one of these mirrors its bit 0 into
     * the register after it at once.  The V5 sys driver resets VPSS
     * (0x9b40 / 0x9b44) and VGS (0x9ec0 / 0x9ec4) that way and polls the
     * status ten times with no delay ("vpss0 reset failed").
     */
    uint32_t num_rst_ack;
    uint32_t *rst_ack;
    /*
     * Clock-select status: a write to one of these is reported, whole, by
     * the register after it once the mux has switched, at once here.
     * Hi3521DV100/Hi3520DV400 select the bus and peripheral clocks in
     * CRG20 (0x50) and their U-Boot reg_info table waits for CRG21 (0x54)
     * to read back what it wrote.
     */
    uint32_t num_sel_sta;
    uint32_t *sel_sta;
    /*
     * One reset status register that reports each block's reset request
     * back (xmorca: CRG+0x1e4).  Each rst-sta entry is
     * request offset << 16 | request bit << 8 | status bit.
     */
    uint32_t rst_sta_offset;
    uint32_t num_rst_sta;
    uint32_t *rst_sta;
    /*
     * The PWM block's soft reset ("pwm-rst-offset" / "pwm-rst-mask"),
     * forwarded as the "pwm-reset" level: hisi-pwm returns its channels
     * to their defaults while it is held, as silicon does, and a pulse
     * the PWM block never sees an access during would otherwise be lost.
     */
    uint32_t pwm_rst_offset;
    uint32_t pwm_rst_mask;
    qemu_irq pwm_reset;
    /* Video capture front end (PPC), separate from the ISP backend. */
    uint32_t ppc_rst_offset;
    qemu_irq ppc_reset;
    /*
     * The JPEG decoder's soft reset ("jpgd-rst-offset" / "jpgd-rst-mask"),
     * forwarded as the "jpgd-reset" level: hisi-jpgd drops a decode and
     * its registers while it is held (the Hi3536 U-Boot pulses it around
     * every picture).
     */
    uint32_t jpgd_rst_offset;
    uint32_t jpgd_rst_mask;
    qemu_irq jpgd_reset;
    /*
     * HiGMAC port soft reset ("gmac-rst-offset" / "gmac-rst-mask"),
     * forwarded as the "gmac-reset" level: hisi-gmac drops its queue
     * pointers while it is held (the higmac driver resets the port at
     * probe and on open, after U-Boot has used the rings).
     */
    uint32_t gmac_rst_offset;
    uint32_t gmac_rst_mask;
    qemu_irq gmac_reset;
    HisiCrgGate *gates[HISI_MAX_CLK_GATES];
    unsigned num_gates;
};

static bool hisi_crg_gate_on(HisiCrgGate *g)
{
    return (g->crg->regs[g->cfg.crg_offset / 4] >> g->cfg.bit) & 1;
}

static void hisi_crg_gate_update(HisiCrgGate *g)
{
    bool cover;

    if (hisi_crg_gate_on(g)) {
        g->forwarding = false;
    }
    cover = !hisi_crg_gate_on(g) && !g->forwarding;
    if (cover != memory_region_is_mapped(&g->overlay)) {
        if (cover) {
            g->reported = false;
            memory_region_add_subregion_overlap(get_system_memory(),
                                                g->cfg.base, &g->overlay, 10);
        } else {
            memory_region_del_subregion(get_system_memory(), &g->overlay);
        }
    }
}

static void hisi_crg_gates_update(HisiCrgState *s)
{
    for (unsigned i = 0; i < s->num_gates; i++) {
        hisi_crg_gate_update(s->gates[i]);
    }
}

static void hisi_crg_gated_access(HisiCrgGate *g, hwaddr offset,
                                  const char *what)
{
    if (!g->reported) {
        g->reported = true;
        warn_report("hisi-crg: %s of %s at 0x%" HWADDR_PRIx " with its clock "
                    "off (CRG+0x%x bit %d): %s", what, g->cfg.name,
                    g->cfg.base + offset, g->cfg.crg_offset, g->cfg.bit,
                    g->warn_only ? "served, silicon may hang or read 0" :
                    g->cfg.access == HISI_GATED_STALL ? "the CPU hangs" :
                    "reads 0, writes are lost");
    }
    if (!g->warn_only && g->cfg.access == HISI_GATED_STALL && g->stall) {
        g->stall();
    }
}

/* warn_only: hand the access to whatever the overlay hides */
static uint64_t hisi_crg_gated_forward(HisiCrgGate *g, hwaddr offset,
                                       uint64_t val, unsigned size, bool wr)
{
    uint8_t buf[8] = { 0 };

    g->forwarding = true;
    memory_region_del_subregion(get_system_memory(), &g->overlay);
    if (wr) {
        stn_le_p(buf, size, val);
    }
    address_space_rw(&address_space_memory, g->cfg.base + offset,
                     MEMTXATTRS_UNSPECIFIED, buf, size, wr);
    /* Reported once: the overlay stays away until the next turn-off */
    return wr ? 0 : ldn_le_p(buf, size);
}

static uint64_t hisi_crg_gated_read(void *opaque, hwaddr offset, unsigned size)
{
    HisiCrgGate *g = opaque;

    hisi_crg_gated_access(g, offset, "read");
    return g->warn_only ? hisi_crg_gated_forward(g, offset, 0, size, false) : 0;
}

static void hisi_crg_gated_write(void *opaque, hwaddr offset, uint64_t val,
                                 unsigned size)
{
    HisiCrgGate *g = opaque;

    hisi_crg_gated_access(g, offset, "write");
    if (g->warn_only) {
        hisi_crg_gated_forward(g, offset, val, size, true);
    }
}

static const MemoryRegionOps hisi_crg_gated_ops = {
    .read = hisi_crg_gated_read,
    .write = hisi_crg_gated_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

void hisi_crg_add_clk_gate(DeviceState *crg, const HisiClkGate *gate,
                           bool warn_only, void (*stall)(void))
{
    HisiCrgState *s = HISI_CRG(crg);
    HisiCrgGate *g = g_new0(HisiCrgGate, 1);
    g_autofree char *name = g_strdup_printf("hisi-gated-%s", gate->name);

    assert(s->num_gates < ARRAY_SIZE(s->gates));
    g->crg = s;
    g->cfg = *gate;
    g->warn_only = warn_only;
    g->stall = stall;
    memory_region_init_io(&g->overlay, OBJECT(s), &hisi_crg_gated_ops, g,
                          name, gate->size);
    s->gates[s->num_gates++] = g;
    hisi_crg_gate_update(g);
}

static bool is_pll_status_reg(hwaddr offset)
{
    switch (offset) {
    case HISI_PLL_APLL_STATUS:
    case HISI_PLL_DPLL_STATUS:
    case HISI_PLL_VPLL_STATUS:
    case HISI_PLL_EPLL_STATUS:
        return true;
    default:
        return false;
    }
}

static uint64_t hisi_crg_read(void *opaque, hwaddr offset, unsigned size)
{
    HisiCrgState *s = HISI_CRG(opaque);

    if (offset >= HISI_CRG_REG_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "hisi_crg_read: offset 0x%x out of range\n",
                      (int)offset);
        return 0;
    }

    uint32_t val = s->regs[offset / 4];

    /* PLL status registers always report locked */
    if (is_pll_status_reg(offset)) {
        val |= PLL_LOCK_BIT;
    }

    /*
     * V1 keeps one lock bit per PLL in a single status register
     * (CRG+0xe8), and its U-Boot reg_info table waits there for all four
     * after reprogramming them.  There is no PLL to lose lock.
     */
    if (s->pll_lock_offset && offset == s->pll_lock_offset) {
        val |= s->pll_lock_bits;
    }

    /*
     * Reset status: each mapped bit reads 1 while its block's reset
     * request is set; several requests may share a bit (xmorca's IVE and
     * GDC both read bit 5).
     */
    if (s->rst_sta_offset && offset == s->rst_sta_offset) {
        uint32_t i;

        for (i = 0; i < s->num_rst_sta; i++) {
            val &= ~(1u << (s->rst_sta[i] & 31));
        }
        for (i = 0; i < s->num_rst_sta; i++) {
            uint32_t req = s->rst_sta[i] >> 16;
            uint32_t rbit = (s->rst_sta[i] >> 8) & 31;

            if (req < HISI_CRG_REG_SIZE && (s->regs[req / 4] >> rbit) & 1) {
                val |= 1u << (s->rst_sta[i] & 31);
            }
        }
    }

    return val;
}

static void hisi_crg_write(void *opaque, hwaddr offset,
                            uint64_t val, unsigned size)
{
    HisiCrgState *s = HISI_CRG(opaque);

    if (offset >= HISI_CRG_REG_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "hisi_crg_write: offset 0x%x out of range\n",
                      (int)offset);
        return;
    }

    uint32_t old = s->regs[offset / 4];
    uint32_t i;

    s->regs[offset / 4] = (uint32_t)val;
    for (i = 0; i < s->num_rst_ack; i++) {
        if (offset == s->rst_ack[i] && offset + 4 < HISI_CRG_REG_SIZE) {
            s->regs[offset / 4 + 1] = (s->regs[offset / 4 + 1] & ~1u) |
                                      (val & 1);
        }
    }
    for (i = 0; i < s->num_sel_sta; i++) {
        if (offset == s->sel_sta[i] && offset + 4 < HISI_CRG_REG_SIZE) {
            s->regs[offset / 4 + 1] = (uint32_t)val;
        }
    }

    /*
     * CPU soft-reset register: the vendor kernel's SMP bringup
     * (mach-hibvt/platsmp.c hi35xx_boot_secondary) writes an
     * "ldr pc, [pc, #-4]; .word secondary_startup" trampoline at
     * physical 0x0, then clears CPU1_SRST_REQ (bit 2) to release CPU1,
     * which leaves reset at PC 0.  cpu_die sets the bit again.  Only
     * edges are forwarded; the machine owns what "reset" means for the
     * CPU.
     */
    hisi_crg_gates_update(s);
    if (s->cpu_srst_offset && offset == s->cpu_srst_offset &&
        !(old & s->cpu_srst_mask) != !(val & s->cpu_srst_mask)) {
        qemu_set_irq(s->cpu1_reset, !!(val & s->cpu_srst_mask));
    }
    if (s->pwm_rst_mask && offset == s->pwm_rst_offset &&
        !(old & s->pwm_rst_mask) != !(val & s->pwm_rst_mask)) {
        qemu_set_irq(s->pwm_reset, !!(val & s->pwm_rst_mask));
    }
    if (s->ppc_rst_offset && offset == s->ppc_rst_offset && ((old ^ val) & 1)) {
        qemu_set_irq(s->ppc_reset, val & 1);
    }
    if (s->jpgd_rst_mask && offset == s->jpgd_rst_offset &&
        !(old & s->jpgd_rst_mask) != !(val & s->jpgd_rst_mask)) {
        qemu_set_irq(s->jpgd_reset, !!(val & s->jpgd_rst_mask));
    }
    if (s->gmac_rst_mask && offset == s->gmac_rst_offset &&
        !(old & s->gmac_rst_mask) != !(val & s->gmac_rst_mask)) {
        qemu_set_irq(s->gmac_reset, !!(val & s->gmac_rst_mask));
    }
}

static const MemoryRegionOps hisi_crg_ops = {
    .read = hisi_crg_read,
    .write = hisi_crg_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void hisi_crg_init(Object *obj)
{
    HisiCrgState *s = HISI_CRG(obj);

    memory_region_init_io(&s->iomem, obj, &hisi_crg_ops, s,
                          TYPE_HISI_CRG, HISI_CRG_REG_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    qdev_init_gpio_out_named(DEVICE(obj), &s->cpu1_reset, "cpu1-reset", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->pwm_reset, "pwm-reset", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->ppc_reset, "ppc-reset", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->jpgd_reset, "jpgd-reset", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->gmac_reset, "gmac-reset", 1);
}

static void hisi_crg_reset(DeviceState *dev)
{
    HisiCrgState *s = HISI_CRG(dev);

    /*
     * Don't zero regs — CRG defaults (clock enables for UART, FMC, ETH)
     * are written during machine init and must survive machine reset.
     * Only reinitialize the CPU reset register for SMP bringup detection.
     */
    if (s->cpu_srst_offset) {
        s->regs[s->cpu_srst_offset / 4] = s->cpu_srst_reset;
    }

    /*
     * The gates do go back to what the boot loader leaves: a kernel that
     * turned one off and restarted finds it on again, as on the camera.
     * The first reset comes after machine init has seeded the registers.
     */
    for (unsigned i = 0; i < s->num_gates; i++) {
        HisiCrgGate *g = s->gates[i];
        uint32_t *reg = &s->regs[g->cfg.crg_offset / 4];

        if (!g->boot_known) {
            g->boot_known = true;
            g->boot_on = hisi_crg_gate_on(g);
        }
        *reg = deposit32(*reg, g->cfg.bit, 1, g->boot_on);
        g->reported = false;
        g->forwarding = false;
        hisi_crg_gate_update(g);
    }
}

static const Property hisi_crg_properties[] = {
    DEFINE_PROP_UINT32("cpu-srst-offset", HisiCrgState, cpu_srst_offset, 0),
    DEFINE_PROP_UINT32("cpu-srst-mask", HisiCrgState, cpu_srst_mask,
                       CPU1_SRST_REQ),
    DEFINE_PROP_UINT32("cpu-srst-reset", HisiCrgState, cpu_srst_reset,
                       CPU1_SRST_REQ | DBG1_SRST_REQ),
    DEFINE_PROP_UINT32("pll-lock-offset", HisiCrgState, pll_lock_offset, 0),
    DEFINE_PROP_UINT32("pwm-rst-offset", HisiCrgState, pwm_rst_offset, 0),
    DEFINE_PROP_UINT32("pwm-rst-mask", HisiCrgState, pwm_rst_mask, 0),
    DEFINE_PROP_UINT32("ppc-rst-offset", HisiCrgState, ppc_rst_offset, 0),
    DEFINE_PROP_UINT32("jpgd-rst-offset", HisiCrgState, jpgd_rst_offset, 0),
    DEFINE_PROP_UINT32("jpgd-rst-mask", HisiCrgState, jpgd_rst_mask, 0),
    DEFINE_PROP_UINT32("gmac-rst-offset", HisiCrgState, gmac_rst_offset, 0),
    DEFINE_PROP_UINT32("gmac-rst-mask", HisiCrgState, gmac_rst_mask, 0),
    DEFINE_PROP_UINT32("pll-lock-bits", HisiCrgState, pll_lock_bits, 0),
    DEFINE_PROP_ARRAY("rst-ack", HisiCrgState, num_rst_ack, rst_ack,
                      qdev_prop_uint32, uint32_t),
    DEFINE_PROP_ARRAY("sel-sta", HisiCrgState, num_sel_sta, sel_sta,
                      qdev_prop_uint32, uint32_t),
    DEFINE_PROP_UINT32("rst-sta-offset", HisiCrgState, rst_sta_offset, 0),
    DEFINE_PROP_ARRAY("rst-sta", HisiCrgState, num_rst_sta, rst_sta,
                      qdev_prop_uint32, uint32_t),
};

/*
 * The register file is the whole state. The reset lines it drives
 * follow edges of these bits. The blocks on the other end migrate
 * what the lines did to them, so restoring the bits preserves the
 * next write's edge.
 */
static int hisi_crg_post_load(void *opaque, int version_id)
{
    hisi_crg_gates_update(opaque);
    return 0;
}

static const VMStateDescription vmstate_hisi_crg = {
    .name = TYPE_HISI_CRG,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = hisi_crg_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, HisiCrgState, HISI_CRG_REG_COUNT),
        VMSTATE_END_OF_LIST()
    }
};

static void hisi_crg_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    device_class_set_props(dc, hisi_crg_properties);
    device_class_set_legacy_reset(dc, hisi_crg_reset);
    dc->vmsd = &vmstate_hisi_crg;
}

static const TypeInfo hisi_crg_info = {
    .name          = TYPE_HISI_CRG,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(HisiCrgState),
    .instance_init = hisi_crg_init,
    .class_init    = hisi_crg_class_init,
};

static void hisi_crg_register_types(void)
{
    type_register_static(&hisi_crg_info);
}

type_init(hisi_crg_register_types)
