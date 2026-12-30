/*
 * Hi3519DV500 EL3 boot peripherals for the opt-in -bios path.
 * See OpenIPC U-Boot gsl_hi3519dv500/{boot/main.c,drivers/ipc/ipc.c,
 * include/platform.h} and Hi3519DV500 TF-A's cores_pwr_domain_on().
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
typedef struct DV500Boot {
    ARMCPU *secondary;
    uint32_t rvbar;
    uint32_t core1;
    uint32_t ipc[0x60 / 4];
    uint32_t clock[0x3000 / 4];
    uint32_t ddr[0x20000 / 4];
    unsigned phy_inits;
    unsigned ddr_writes;
    bool trace;
    bool powerdown;
    uint8_t digest[32];
} DV500Boot;

/*
 * CPU1 runs the decompressor and U-Boot, then parks via the GSL SMC.
 * TF-A on CPU0 later restarts it at the PSCI warm entry. A normal idle
 * WFI after that must still wake on an interrupt.
 */
static void dv500_wfi(ARMCPU *cpu, void *opaque)
{
    DV500Boot *s = opaque;

    if (s->powerdown) {
        s->powerdown = false;
        cpu->power_state = PSCI_OFF;
        if (s->trace) {
            fprintf(stderr, "dv500: CPU1 power down on WFI\n");
        }
    }
}

static uint64_t dv500_power_read(CPUARMState *env, const ARMCPRegInfo *ri)
{
    DV500Boot *s = env_archcpu(env)->wfi_hook_opaque;

    return s->powerdown;
}

static void dv500_power_write(CPUARMState *env, const ARMCPRegInfo *ri,
                              uint64_t val)
{
    DV500Boot *s = env_archcpu(env)->wfi_hook_opaque;

    s->powerdown = val & 1;
}

static const ARMCPRegInfo dv500_cpu_power = {
    .name = "CPUPWRCTLR_EL1", .state = ARM_CP_STATE_AA64,
    .opc0 = 3, .opc1 = 0, .crn = 15, .crm = 2, .opc2 = 7,
    .access = PL1_RW, .type = ARM_CP_IO | ARM_CP_NO_RAW,
    .readfn = dv500_power_read, .writefn = dv500_power_write,
};

static void dv500_reset(void *opaque)
{
    DV500Boot *s = opaque;

    cpu_reset(CPU(s->secondary));
    memset(s->digest, 0, sizeof(s->digest));
    s->powerdown = false;
    s->phy_inits = 0;
    s->ddr_writes = 0;
    s->rvbar = 0;
    s->core1 = 3;
    memset(s->ipc, 0, sizeof(s->ipc));
    memset(s->clock, 0, sizeof(s->clock));
    memset(s->ddr, 0, sizeof(s->ddr));
}

/*
 * Private service of the development ROM. Only the retention region is
 * visible here. No guest-provided pointers, lengths or DMA destinations.
 */
static uint64_t dv500_rom_read(void *opaque, hwaddr off, unsigned size)
{
    DV500Boot *s = opaque;

    return off ? ldl_le_p(s->digest + off - 4) : 0;
}

static void dv500_rom_write(void *opaque, hwaddr off, uint64_t value,
                            unsigned size)
{
    DV500Boot *s = opaque;
    uint8_t data[224];
    gsize len = sizeof(s->digest);
    GChecksum *sum;

    if (off || value != 1) {
        return;
    }
    for (unsigned i = 0; i < sizeof(data); i += 4) {
        stl_le_p(data + i, address_space_ldl_le(&address_space_memory,
                 0x11120030 + i, MEMTXATTRS_UNSPECIFIED, NULL));
    }
    sum = g_checksum_new(G_CHECKSUM_SHA256);
    g_checksum_update(sum, data, sizeof(data));
    g_checksum_get_digest(sum, s->digest, &len);
    g_checksum_free(sum);
}

static uint64_t dv500_ipc_read(void *opaque, hwaddr off, unsigned size)
{
    DV500Boot *s = opaque;

    return s->ipc[off / 4];
}

static void dv500_ipc_write(void *opaque, hwaddr off, uint64_t value,
                            unsigned size)
{
    DV500Boot *s = opaque;

    switch (off) {
    case 0: /* SET and CLEAR take a node number, STATUS holds a bitmask. */
        if (value < 9) {
            s->ipc[2] |= 1U << value;
            if (s->trace) {
                GString *line = g_string_new(NULL);

                g_string_printf(line, "dv500: cpu%d -> node%u cmd=0x%x len=%u",
                                current_cpu ? current_cpu->cpu_index : -1,
                                (unsigned)value, s->ipc[8], s->ipc[9]);
                /* The last word is the XOR, not part of the payload. */
                for (unsigned i = 0; i < MIN(13U, s->ipc[9]); i++) {
                    g_string_append_printf(line, " %08x", s->ipc[10 + i]);
                }
                fprintf(stderr, "%s xor=%08x\n", line->str, s->ipc[23]);
                g_string_free(line, true);
            }
        }
        break;
    case 4:
        if (value < 9) {
            s->ipc[2] &= ~(1U << value);
        }
        break;
    case 8:
        break;
    default:
        s->ipc[off / 4] = value;
    }
}

static uint64_t dv500_vector_read(void *opaque, hwaddr off, unsigned size)
{
    DV500Boot *s = opaque;

    return s->rvbar;
}

static void dv500_vector_write(void *opaque, hwaddr off, uint64_t value,
                               unsigned size)
{
    DV500Boot *s = opaque;

    s->rvbar = value;
}

static uint64_t dv500_clk_read(void *opaque, hwaddr off, unsigned size)
{
    DV500Boot *s = opaque;

    switch (off) {
    case 0x38:
    case 0xb8:
    case 0x1b8:
        return s->clock[off / 4] | BIT(4); /* PLL locked */
    case 0x204c:
        return s->core1;
    /* Fixed clock handshakes for the DMEB DDR4 register table. */
    case 0x2044:
        return s->clock[0x2040 / 4] == 0x2600 ? 0x406 : 0;
    case 0x2284:
        return s->clock[0x2280 / 4] == 0x3110 ? 0x300 : 0;
    case 0x2020:
        return s->clock[0x2000 / 4];
    }
    return s->clock[off / 4];
}

static void dv500_clk_write(void *opaque, hwaddr off, uint64_t value,
                            unsigned size)
{
    DV500Boot *s = opaque;

    s->clock[off / 4] = value;
    if (off == 0x204c) {
        uint32_t old = s->core1;
        uint64_t mpidr = arm_cpu_mp_affinity(s->secondary);

        s->core1 = value;
        if ((value & 3) && !(old & 3)) {
            arm_set_cpu_off(mpidr);
        } else if ((value & 0x13) == 0x10 && (old & 0x13) != 0x10) {
            uint64_t entry = (uint64_t)s->rvbar << 2;

            if (s->trace) {
                fprintf(stderr, "dv500: DDR writes=%u PHY starts=%u\n",
                        s->ddr_writes, s->phy_inits);
                fprintf(stderr, "dv500: CPU1 release EL3 at 0x%" PRIx64 "\n",
                        entry);
            }
            object_property_set_uint(OBJECT(s->secondary), "rvbar", entry,
                                     &error_abort);
            arm_set_cpu_on_and_reset(mpidr);
        }
    }
}

static uint64_t dv500_ddr_read(void *opaque, hwaddr off, unsigned size)
{
    DV500Boot *s = opaque;

    return s->ddr[off / 4];
}

static void dv500_ddr_write(void *opaque, hwaddr off, uint64_t value,
                            unsigned size)
{
    DV500Boot *s = opaque;

    s->ddr_writes++;
    switch (off) {
    case 0x10004: /* PHYINITCTRL: hardware clears INIT_EN on completion */
        s->phy_inits += value & 1;
        value &= ~1U;
        break;
    case 0x8000:
    case 0x9000:
        s->ddr[(off + 0x294) / 4] = value & 1;
        break;
    }
    s->ddr[off / 4] = value;
}

#define DV500_OPS(name) \
static const MemoryRegionOps dv500_##name##_ops = { \
    .read = dv500_##name##_read, .write = dv500_##name##_write, \
    .endianness = DEVICE_LITTLE_ENDIAN, \
    .valid = { .min_access_size = 4, .max_access_size = 4 }, \
}
DV500_OPS(rom);
DV500_OPS(ipc);
DV500_OPS(vector);
DV500_OPS(clk);
DV500_OPS(ddr);
#undef DV500_OPS

static void dv500_map(MemoryRegion *sysmem, DV500Boot *s, hwaddr addr,
                      unsigned size, const MemoryRegionOps *ops,
                      const char *name)
{
    MemoryRegion *mr = g_new(MemoryRegion, 1);

    memory_region_init_io(mr, NULL, ops, s, name, size);
    memory_region_add_subregion_overlap(sysmem, addr, mr, 2);
}

/*
 * DMEB also writes three pad/PHY setup words before starting the DMC.
 * Retain those writes, without claiming to model the camera data path.
 */
static void dv500_regbank(const char *name, hwaddr base, uint32_t size)
{
    DeviceState *dev = qdev_new("hisi-regbank");

    qdev_prop_set_string(dev, "name", name);
    qdev_prop_set_uint32(dev, "size", size);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, base);
}

static void dv500_init_rom(MachineState *machine, MemoryRegion *sysmem,
                           ARMCPU **cpu)
{
    MemoryRegion *rom = g_new(MemoryRegion, 1);
    MemoryRegion *misc = g_new(MemoryRegion, 1);
    HisiMaskromReset *info = g_new0(HisiMaskromReset, 1);
    DV500Boot *s = g_new0(DV500Boot, 1);
    uint64_t entry, low, high;
    ssize_t loaded;

    memory_region_init_rom(rom, NULL, "dv500.rom", 0x10000, &error_fatal);
    memory_region_add_subregion(sysmem, 0, rom);
    memory_region_init_ram(misc, NULL, "dv500.ca-misc", 0x1000, &error_fatal);
    memory_region_add_subregion(sysmem, 0x101e8000, misc);
    loaded = load_elf(machine->firmware, NULL, NULL, NULL, &entry, &low, &high,
                      NULL, 0, EM_AARCH64, 0, 0);
    if (loaded <= 0 || high > 0x10000 || entry < low || entry >= high) {
        error_report("hi3519dv500: expected AArch64 ELF in first 64 KiB");
        exit(1);
    }
    info->cpu = cpu[0];
    info->entry = entry;
    s->trace = getenv("HISI_DV500_TRACE") != NULL;
    s->secondary = cpu[1];
    cpu[1]->wfi_hook = dv500_wfi;
    cpu[1]->wfi_hook_opaque = s;
    define_one_arm_cp_reg(cpu[1], &dv500_cpu_power);
    dv500_regbank("dv500.misc", 0x10272000, 0x1000);
    dv500_map(sysmem, s, 0x10000, 36, &dv500_rom_ops, "dv500.rom-checksum");
    dv500_map(sysmem, s, 0x1103e000, sizeof(s->ipc),
              &dv500_ipc_ops, "dv500.ipc");
    dv500_map(sysmem, s, 0x11024204, 4, &dv500_vector_ops, "dv500.rvbar");
    dv500_map(sysmem, s, 0x11010000, sizeof(s->clock),
              &dv500_clk_ops, "dv500.crg");
    dv500_map(sysmem, s, 0x11140000, sizeof(s->ddr),
              &dv500_ddr_ops, "dv500.ddr");
    qemu_register_reset(dv500_reset, s);
    qemu_register_reset(hisilicon_maskrom_cpu_reset, info);
}
