/*
 * HiSilicon IP camera SoC family definitions.
 *
 * Table-driven configuration for all supported SoC variants.
 * Add new SoCs by defining a HisiSoCConfig instance — the shared
 * hisilicon_common_init() handles the rest.
 *
 * Copyright (c) 2020-2021, 2026 OpenIPC.
 * Written by Dmitry Ilyin
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_HISILICON_H
#define HW_ARM_HISILICON_H

#include "qemu/units.h"
#include "exec/hwaddr.h"

/* Maximum peripheral counts */
#define HISI_MAX_UARTS    5
#define HISI_MAX_TIMERS   4
#define HISI_MAX_SPIS     4
#define HISI_MAX_HIMCI    3
#define HISI_MAX_SDHCI    3
#define HISI_MAX_I2C      8
#define HISI_MAX_REGBANKS 20
#define HISI_MAX_CRG_DEFAULTS 16
#define HISI_MAX_CLK_GATES    8

/* What an access to a block does on silicon while its clock gate is off */
typedef enum {
    HISI_GATED_READ_ZERO,   /* reads 0, drops writes */
    HISI_GATED_STALL,       /* the bus never answers: the CPU hangs for good */
} HisiGatedAccess;

/*
 * A CRG clock-gate bit and the block behind it.  .measured says that
 * .access was observed on a real chip; an entry without it only warns, so a
 * guess can not fail a guest that silicon would run.
 */
typedef struct {
    const char     *name;
    uint32_t        crg_offset;
    uint8_t         bit;            /* 1 = clock on */
    HisiGatedAccess access;
    bool            measured;
    hwaddr          base;           /* 0 ends the list */
    uint32_t        size;
} HisiClkGate;

/* hisi-crg.c: call on the realized CRG, before its registers are seeded.
 * With @warn_only an access is reported and then served as if clocked. */
void hisi_crg_add_clk_gate(DeviceState *crg, const HisiClkGate *gate,
                           bool warn_only, void (*stall)(void));
#define HISI_MAX_REG_PRESETS 8
#define HISI_MAX_GPIO_EXTRAS 4

typedef struct HisiRegbankEntry {
    const char *name;
    hwaddr      base;     /* 0 = skip */
    uint32_t    size;
    /* bits of the word at autoclear_offset a write clears at once: a
     * "start" a driver then polls until it is done (0 = none) */
    uint32_t    autoclear_offset;
    uint32_t    autoclear_mask;
    /* bits the word at set_offset always reads as set: a status a driver
     * polls for "done" or "passed" (0 = none) */
    uint32_t    set_offset;
    uint32_t    set_bits;
} HisiRegbankEntry;

/*
 * The PWM controller (hisi-pwm), one per SoC.  channels == 0 leaves a
 * "hisi-pwm" regbank entry a plain register bank.  The clock word is
 * crg_offset into the CRG, or none at all when crg_offset is 0; the
 * model reads it on every access, so whatever the guest writes there is
 * what gates and clocks the block.
 */
typedef struct HisiPwmConfig {
    uint8_t     layout;      /* 0 classic 0x20, 1 av100 split bank, 2 V5 */
    uint8_t     channels;
    bool        edge_latch;  /* V1: the duty loads on the enable edge only */
    uint32_t    crg_offset;
    uint32_t    gate_mask;   /* bits that must be set for a clock */
    uint32_t    reset_mask;  /* bits that hold the block in reset */
    uint8_t     mux_shift, mux_width;
    uint32_t    rates[4];    /* Hz per mux value; rates[0] without a mux */
    uint32_t    cfg0_reset, cfg1_reset;
} HisiPwmConfig;

typedef struct HisiSoCConfig {
    const char     *name;
    const char     *desc;
    const char     *cpu_type;       /* full QOM type, set at runtime */
    uint32_t        soc_id;
    ram_addr_t      ram_size_default;
    int             max_cpus;       /* 0 = 1 (default) */
    int             default_cpus;   /* 0 = QEMU default (1); else cores at boot */

    /*
     * Default image sensor model name, applied when the user did not
     * pass -machine sensor=... on the command line.  Should match the
     * sensor wired to the typical OpenIPC reference board for this SoC,
     * so vanilla firmware boots out-of-the-box.  NULL = no default
     * (user must specify explicitly to attach any sensor).
     */
    const char     *default_sensor;

    /*
     * Size in MiB the Linux kernel is told to use via "mem=<N>M".
     * OpenIPC's /usr/bin/load_hisilicon defaults to osmem=32 (and rejects
     * boots where mem= exceeds the totalmem U-Boot env, which is unset on
     * QEMU and falls back to 64), so 32 is the safe value across chips.
     * Setting this to 0 leaves the kernel with the full ram_size_default.
     */
    uint32_t        kernel_mem_mb;

    /*
     * Extra kernel command-line arguments injected by machine init
     * — the HiSilicon-patched kernel reserves a CMA region from the
     * mmz= hint, and the vendor mmz.ko / open_osal.ko then claim it.
     * Pin MMZ at ram_base+32M with size = ram_size - 32M to match the
     * canonical OpenIPC layout (osmem=32, mmz=rest).  NULL = none.
     */
    const char     *extra_cmdline;

    /* Memory regions */
    hwaddr          ram_base;
    hwaddr          sram_base;
    size_t          sram_size;

    /* Interrupt controller — VIC or GIC, selected by use_gic */
    bool            use_gic;
    hwaddr          vic_base;       /* PL190, when !use_gic */
    hwaddr          gic_dist_base;  /* GICv2 dist / GICv3 GICD, when use_gic */
    hwaddr          gic_cpu_base;   /* GICv2 only */
    int             gic_num_spi;
    /* GIC architecture version: 0/2 = GICv2 (default), 3 = GICv3.  GICv3
     * (e.g. Hi3519DV500/Hi3516DV500) has a redistributor instead of a CPU
     * interface MMIO; gic_cpu_base is then ignored and gic_redist_base used. */
    int             gic_version;
    hwaddr          gic_redist_base; /* GICv3 GICR base, when gic_version == 3 */
    /* Cortex-A9 family: use combined a9mpcore_priv (SCU + GIC + gtimer +
     * mptimer + wdt at MPCORE_PERIPHBASE+0x000/0x100/0x200/0x600/0x1000).
     * When set, gic_dist_base / gic_cpu_base are ignored.  Plain GIC is
     * used otherwise (A7-family pattern). */
    hwaddr          gic_mpcore_base; /* 0 = plain GIC */

    /* System controller + CRG */
    hwaddr          sysctl_base;
    hwaddr          crg_base;

    /*
     * SCSYSID register layout selector.
     *   false — V4+: SCSYSID0 returns the full 32-bit soc_id as a word.
     *   true  — V1/V2/V2A/V3/V3A: SCSYSID0..3 each return one byte of
     *           soc_id (low byte first), matching real silicon and the
     *           layout expected by vendor V3 sys.ko / ipctool.
     */
    bool            chipid_byte_layout;

    /*
     * Chip sub-variant byte placed in SCSYSID0[31:24] when
     * chipid_byte_layout is set.  ipctool / vendor sys.ko use it to
     * disambiguate SoCs that share a family ID — e.g. 0x3518E200
     * is CV200 (variant 1), 18EV200 (2), or 18EV201 (3).  A value of
     * 0 covers CV300, AV100 and 19V101 whose default sub-variant maps
     * to the expected chip name.
     */
    uint8_t         chip_variant;

    /*
     * V1-family chip identification at non-standard sysctl offsets.
     * ipctool's get_chip_V1() reads SCSYSID0 (giving the family ID
     * 0x35180100) and then disambiguates the four V1 variants via
     * sysctl_base + 0x88 and sysctl_base + 0x8C — see hisi-sysctl.c
     * and ipctool's hal_hisi.c get_chip_V1().  Both default to 0
     * (= unmatched) for non-V1 SoCs.
     */
    uint32_t        v1_chip_id_88; /* 1=CV100, 2=18EV100, 3=18AV100 */
    uint32_t        v1_chip_id_8c; /* bits[14:8]: 0x10=18CV100, 0x57=18EV100 */

    /*
     * V1 flash boot runs U-Boot in place from the SPI NOR window, the way
     * the silicon does, instead of copying it to DDR first.  Its start.S
     * only walks the reg_info table at image offset 0x40 (PLL, DDR
     * controller, pin mux) when it finds itself outside DDR, so a copy
     * to DDR skipped that table and an image whose table was empty booted
     * here and bricked real boards (OpenIPC/firmware#2593).  It also
     * creates the hisi-ddrc-v1 controller: DDR reads as zero and drops
     * writes until the table has started the DDR PHY.
     */
    bool            v1_xip_boot;
    /*
     * Flash boot through the boot ROM's remap, without the V1 DDR model:
     * the stub jumps into the flash window, so start.S runs its reg_info
     * table (PLLs, DDR controller, pin mux) and its DDR init as on silicon,
     * where the copy-to-DDR stub would skip both.  Hi3536 V100, Hi3535.
     */
    bool            flash_xip_boot;

    /*
     * CRG register that reports PLL lock, one bit per PLL, and the bits
     * that read as locked.  V1 reg_info tables poll CRG+0xe8 for 0xf
     * after programming the four PLLs.  0 = no such register.
     */
    uint32_t        crg_pll_lock_offset;
    uint32_t        crg_pll_lock_bits;

    /* UARTs (PL011) */
    int             num_uarts;
    hwaddr          uart_bases[HISI_MAX_UARTS];
    int             uart_irqs[HISI_MAX_UARTS];

    /* Timers (SP804) */
    int             num_timers;
    hwaddr          timer_bases[HISI_MAX_TIMERS];
    int             timer_irqs[HISI_MAX_TIMERS];
    /*
     * GIC SPI of each block's second timer, where it has its own line
     * (Hi3536: timer 1 -> 73, timer 5 -> 75, ...).  Set, each timer
     * raises only its own SPI, through the sp804's "timer-irq" outputs
     * (patches/0032-arm-sp804-per-timer-irq.patch).  0 = none: the ORed
     * output on timer_irqs[].
     */
    int             timer_irqs_hi[HISI_MAX_TIMERS];
    uint32_t        timer_freq;     /* 0 = device default */
    /*
     * Reference clock the SP804s count until SC_CTRL TIMERENxOV switches
     * each one to timer_freq (hisi-sysctl "timer-clk-sel" -> sp804
     * "clk-sel"); 0 = timers fixed at timer_freq.  A -kernel boot has no
     * bootloader to make that switch, so machine init presets the bits
     * the vendor U-Boot sets (timers 0-2); a flash boot leaves it to the
     * U-Boot under test, as on silicon.
     */
    uint32_t        timer_ref_freq;
    /*
     * ARM generic timer (CNTFRQ) rate.  QEMU's Cortex-A7 counter runs at
     * 62.5 MHz unless told otherwise, but vendor DTS arm,armv7-timer nodes
     * pin clock-frequency (50 MHz V4/V4A, 24 MHz V3A), and the kernel then
     * converts counter ticks to time at the DT rate.  0 = QEMU default.
     */
    uint32_t        arch_timer_freq;
    /*
     * Goke V500 "xmsp804": one hisi-xmsp804 device (4 single-timer blocks at
     * 0x100 stride) at timer_bases[0] instead of the stock dual-timer sp804s.
     * When set, the sp804 loop above is skipped.  See hisi-xmsp804.c.
     */
    bool            xmsp804_timer;

    /* SPI (PL022) */
    int             num_spis;
    hwaddr          spi_bases[HISI_MAX_SPIS];
    int             spi_irqs[HISI_MAX_SPIS];

    /* Flash Memory Controller (HiFMC or HISFC350) */
    hwaddr          fmc_ctrl_base;  /* 0 = no flash controller */
    hwaddr          fmc_mem_base;
    const char     *fmc_type;       /* NULL = "hisi-fmc", or "hisi-sfc350" */
    /* hisi-fmc register-map variant: 0 = HiFMC V100 (default), 1 = fmc100
     * ("lotus,fmc" on Goke xmorca / GK7206 — same IP, shuffled offsets). */
    uint32_t        fmc_variant;
    uint8_t         fmc_flash_cs;   /* hisi-sfc350: chip select with the NOR (default 0) */
    uint32_t        fmc_version;    /* hisi-sfc350: 0 = 0x350; 0x300 = godarm, no DMA */
    uint32_t        fmc_reg_window; /* hisi-fmc reg-window: 0x200 on the small-map FMC */
    /* FMC op/DMA-done IRQ (GIC SPI).  0 = unconnected (V100 users poll);
     * the fmc100 driver waits on an interrupt for DMA completion. */
    int             fmc_irq;
    hwaddr          snfc_ctrl_base; /* HISNFC100 SPI NAND controller, 0 = none */
    hwaddr          snfc_mem_base;

    /* GPIO (PL061) */
    hwaddr          gpio_base;
    int             gpio_count;
    int             gpio_stride;    /* address step between ports (0x1000 or 0x10000) */
    int             gpio_irq;       /* VIC: shared IRQ for all ports */
    int             gpio_irq_start; /* GIC: first SPI, one per port */
    uint32_t        gpio0_input_high; /* mask of GPIO0 input pins to drive high
                                       * (board pull-ups, e.g. update button) */
    uint8_t         gpio_input_high[16]; /* per bank: board pull-ups */

    /*
     * Extra GPIO ports at non-contiguous addresses or with
     * non-sequential IRQs (e.g. AV100 port 15, CV500 port 11).
     * An entry with .base == 0 terminates the list.
     */
    struct { hwaddr base; int irq; } gpio_extras[HISI_MAX_GPIO_EXTRAS];

    /* DMA (PL080 by default; "hisi-regbank" stubs the DVR/NVR HiSilicon DW
     * DMAC instead, since a PL080 at the same address responds with PL080
     * PrimeCell IDs that the vendor hisi-dmac driver rejects, then probes
     * forever).  NULL = "pl080". */
    hwaddr          dma_base;       /* 0 = no DMA controller */
    int             dma_irq;
    const char     *dma_type;       /* NULL = "pl080", or "hisi-regbank" */

    /* FEMAC (Fast Ethernet MAC) */
    hwaddr          femac_base;     /* 0 = no FEMAC */
    int             femac_irq;
    const char     *femac_type;     /* NULL = "hisi-femac", or "ftgmac030" */
    uint32_t        sysctl_sysres;  /* SC_SYSRES offset; 0 = 0x04 */

    /* GMAC (Gigabit Ethernet MAC) — for AV100, 3519V101 */
    hwaddr          gmac_base;      /* 0 = no GMAC */
    int             gmac_irq;
    /* NULL = "hisi-gmac" (higmac); "xm-dwmac" = a Synopsys GMAC with
     * enhanced descriptors (its "gmac" property), the TOE GMAC of the
     * Hi3521V100/Hi3520AV100 ("stmmac" in their SDK) */
    const char     *gmac_type;
    /* Descriptor stride in bytes (0 = device default of 32).  Set to 16
     * for SoCs whose vendor higmacv300 driver defines
     * CONFIG_HIGMAC_DESC_4_WORD — currently hi3536cv100. */
    uint32_t        gmac_desc_size;
    /* RX DMA offset (NET_IP_ALIGN) the MAC writes each frame at.  0 (default)
     * for hi_gmac_v200; 2 for the gmac-v5 driver (Hi3519DV500/Hi3516DV500). */
    int             gmac_rx_offset;
    /* MDIO address of the emulated PHY (0 = device default of 1).  Set to 2
     * for hi3536cv100, whose NVR device trees place the PHY there. */
    int             gmac_phy_addr;
    /* HiGMAC port soft reset: CRG offset and bit (0 = not wired).  The
     * driver pulses it before programming the queues, which then start
     * empty (hisi-crg "gmac-reset" -> hisi-gmac "reset"). */
    uint32_t        gmac_crg_rst_offset;
    uint32_t        gmac_crg_rst_mask;

    /* SD/MMC — himciv200 (older SoCs) */
    int             num_himci;
    hwaddr          himci_bases[HISI_MAX_HIMCI];
    int             himci_irqs[HISI_MAX_HIMCI];

    /* SD/MMC — SDHCI (newer SoCs) */
    int             num_sdhci;
    hwaddr          sdhci_bases[HISI_MAX_SDHCI];
    int             sdhci_irqs[HISI_MAX_SDHCI];
    /* PRNSTS bit 19 the other way round from the SDHCI spec, set when the
     * kernel's driver carries SDHCI_QUIRK_INVERTED_WRITE_PROTECT: without it
     * a writable card reads back as write-protected and mounts read-only. */
    bool            sdhci_wp_inverted;

    /* I2C (HiBVT for V2+, register-poll "hisi-i2c-v1" for CV100 family) */
    int             num_i2c;
    hwaddr          i2c_bases[HISI_MAX_I2C];
    const char     *i2c_type;       /* NULL = "hisi-i2c", or "hisi-i2c-v1" */
    /* GIC SPI of each controller; 0 = not wired. A kernel whose device tree
     * gives the controllers interrupts runs i2c-hibvt in interrupt mode and
     * waits for them -- 1 s per message, then "rx/tx timeout", when the line
     * goes nowhere. */
    int             i2c_irqs[HISI_MAX_I2C];

    /* MIPI RX (CSI-2 / LVDS receiver) */
    hwaddr          mipi_rx_base;   /* 0 = no MIPI RX */
    int             mipi_rx_irq;
    hwaddr          aiao_base;      /* 0 = AIAO stays a regbank, if listed */
    int             aiao_irq;
    const char     *aiao_type;      /* NULL = "hisi-aiao", or "xm-aiao" */
    uint32_t        aiao_clk_hz;    /* hisi-aiao "clk-hz": 0 = its default */

    /* RTC (SPI-bridge internal RTC) */
    hwaddr          rtc_base;       /* 0 = no RTC */
    int             rtc_irq;
    const char     *rtc_type;       /* NULL = "hisi-rtc", or "lotus-rtc" */

    /* VEDU (Video Encoder) + JPGE */
    hwaddr          vedu_base;      /* 0 = no VEDU */
    hwaddr          jpge_base;
    int             vedu_irq;
    int             jpge_irq;
    /* media register layouts (hisi-vedu / -vi / -vpss "gen"): 0 = 4,
     * the Hi3516EV200 family; 5 = Hi3516CV610 */
    uint8_t         media_gen;
    /* hisi-vedu's own layout when it differs from media_gen's (0: the
     * same): 2 = Hi3516CV200 / Hi3518EV200, 7 = GK7206 / Xiongmai xmorca */
    uint8_t         vedu_gen;
    /* CRG reset handshakes: request registers whose bit 0 the next one
     * echoes (hisi-crg "rst-ack"); 0 ends the list */
    uint32_t        crg_rst_ack[4];
    /* CRG clock-select registers whose next word reads back the selection
     * (hisi-crg "sel-sta"; 0 ends the list) */
    uint32_t        crg_sel_sta[2];
    uint32_t        crg_rst_sta_offset; /* see hisi-crg rst-sta */
    uint32_t        crg_rst_sta[16];
    /* V5 IVE: tasks on the SVP NPU's scheduler (hisi-ive-npu); its first
     * 64 KiB, over the "hisi-npu" bank.  IRQs: the svp_npu driver's group
     * and IVE's */
    hwaddr          ive_npu_base;
    int             ive_npu_irq[2];
    hwaddr          vpss_base;         /* 0 = none; online-mode frame source */
    int             vpss_irq;
    hwaddr          vi_cap_base;       /* 0 = none; VI as the frame clock */
    hwaddr          vi_proc_base;
    int             vi_cap_irq;
    int             vi_proc_irq;
    /* XMedia lotus SPC030 media (GK7206 xmorca): VI (VICAP 0x11000000 +
     * VIPROC 0x11200000), VPSS 0x11400000 and VGS 0x11300000 as lotus-vi,
     * lotus-vpss and lotus-vgs, on the stock XM firmware's GIC SPIs */
    bool            lotus_media;

    /* Watchdog (SP805 / cmsdk-apb-watchdog) */
    hwaddr          wdt_base;       /* 0 = no watchdog */
    int             wdt_irq;        /* -1 = no IRQ */
    uint32_t        wdt_freq;       /* clock frequency in Hz */
    /* NULL = cmsdk-apb-watchdog; "lotus-wdt" = xmorca 3-core SP805 block,
     * wdt_irq/wdt_irq+1 for cores 0/1 */
    const char     *wdt_type;

    /* Hardware GZIP decompressor */
    hwaddr          gzip_base;      /* 0 = no GZIP engine */
    uint32_t        gzip_layout;    /* hisi-gzip "layout": 1 = xmorca map */
    /* SYSSTAT[1:0] is the boot device strap (00 eMMC 4-bit, 01 SPI NOR,
     * 10 eMMC 8-bit, 11 SPI NAND), as on Goke xmorca / GK7206. */
    bool            sysstat_boot_dev;
    /* Extra SYSSTAT bits that read "SPI NAND" on a NAND flash-file boot,
     * where the SoC's strap is neither bit 6 nor bit 10 (set for all). */
    uint32_t        sysstat_nand_strap;
    /* The SPI-NAND chip the FMC reports when the SoC's boards carry one
     * other than the hisi-fmc default (GD5F1GM7): its READ_ID bytes and
     * spare bytes per page, unless -global hisi-fmc.nand-jedec chose. */
    uint32_t        fmc_nand_jedec;
    uint32_t        fmc_nand_oob_size;
    /* Boot ROM UART-download protocol used in fastboot mode (no -kernel,
     * no flash).  false = the classic HiSilicon protocol (ROM sends 0x20,
     * host uploads DDR/SPL/U-Boot).  true = the HiSilicon V500 protocol
     * the Goke GK7206 ROM speaks: the host sends the BD-00-FF-01 handshake,
     * the ROM replies with its chip id (= soc_id) and then does a plaintext
     * verify of the uploaded key/HEAD area (magic 0x12345678, not RSA) —
     * "Verify key fail" without it, "Bootrom success" with it.  The model
     * reproduces both branches.  See hisi-fastboot.c. */
    bool            fastboot_v500;
    /* XMedia xm720 die code, SYSCTRL+0x18 bits [7:4].  The xm720xxx
     * kernel's get_chipid() maps it to the chip ID (6 GK7205V500, 7 V510,
     * 8 V530, 12 GK7202V330) and returns 0 for 0; xm_pm.ko then refuses
     * to load, and xm_vi / xm_venc with it.  0 = not stored. */
    uint8_t         xm_die_code;
    /* VGS interrupt (GIC SPI): instantiate hisi-vgs for the "hisi-vgs"
     * register bank instead of a stub.  0 = stub. */
    uint32_t        vgs_irq;
    uint32_t        vgs_layout;     /* hisi-vgs "layout": 1 = Hi3536DV100 */
    /* VOU interrupt (GIC SPI): instantiate hisi-vou, the display engine
     * with its console, for the "hisi-vou" register bank instead of a
     * stub (Hi3536CV100 / DV100, Hi3520DV200).  0 = stub. */
    uint32_t        vou_irq;
    uint32_t        vou_layout;     /* hisi-vou "layout": 1 = Hi3520DV200 */
    /* HDMI TX controller and PHY (hisi-hdmitx, the "hisiv100" HDMI v2
     * transmitter).  0 = none. */
    hwaddr          hdmi_base;
    hwaddr          hdmi_phy_base;
    /* HDMI TX, the Hi3520DV200's SiI9134 core (hisi-hdmi-sii9134).
     * 0 = none. */
    hwaddr          hdmi_sii_base;
    /* HDMI TX, the Hi3536 V100's SiI "imagev200" core (hisi-hdmi-imagev200).
     * 0 = none. */
    hwaddr          hdmi_iv200_base;
    /* JPGD interrupt (GIC SPI): instantiate hisi-jpgd, the hardware JPEG
     * decoder, for the "hisi-jpgd" register bank instead of a stub, its
     * soft reset at CRG + jpgd_crg_offset bit 0.  0 = stub. */
    uint32_t        jpgd_irq;
    uint32_t        jpgd_crg_offset;
    /* Video decoder interrupts (GIC SPI): instantiate hisi-vdec, the VDH
     * ("vdm") and SCD ("scd") of vfmw, for the "hisi-vdec" register bank
     * instead of a stub.  0 = stub. */
    uint32_t        vdec_irq;
    uint32_t        vdec_scd_irq;
    /* hisi-vdec "variant" 1 (Hi3520DV200): the bank is the SCD's, the
     * decoder is the VEDU at vdec_vedu_base, vdec_irq its interrupt */
    uint32_t        vdec_variant;
    hwaddr          vdec_vedu_base;
    /* TDE interrupt (GIC SPI): instantiate hisi-tde, the node-list 2D
     * engine (HiSTB tde_v1_0), for the "hisi-tde" register bank instead
     * of a stub.  0 = stub. */
    uint32_t        tde_irq;
    /* CIPHER v1 (hisi-cipher, the CV200 family's hi_cipher.ko): 0 = none */
    hwaddr          cipher_base;
    int             cipher_irq;
    /* CV200 VIU + ISP (hisi-viu) over the "hisi-viu" bank: its VIC line,
     * 0 = the bank stays a stub */
    int             viu_irq;
    /* CV200 VPSS node engine (hisi-vpss-v2) over the "hisi-vpss" bank:
     * its VIC line, 0 = the bank stays a stub */
    int             vpss_v2_irq;
    uint32_t        vpss_v2_layout; /* hisi-vpss-v2 "layout": 1 = Hi3520DV200,
                                       2 = Hi3536CV100 */
    /* CV200 VGS: the same node front end (a second hisi-vpss-v2), which
     * VPSS's extended channels go through; 0 = absent */
    hwaddr          vgs_v2_base;
    int             vgs_v2_irq;

    /* SATA AHCI controller (sysbus-ahci) — DVR/NVR family.
     * Vendor SATA module busy-loops if the controller is absent; even a
     * stub regbank is insufficient because libahci probes CAP/PI/HBAR. */
    hwaddr          sata_base;      /* 0 = no SATA */
    int             sata_irq;
    int             sata_num_ports; /* 0 = 1 port (default) */

    /* USB host (sysbus-EHCI + sysbus-OHCI) — DVR/NVR family.
     * Stub-OK: with no devices attached, the kernel cleanly probes and
     * reports an empty bus.  Required because vendor usb_storage / mass-
     * storage modules autoload and busy-loop on a missing controller. */
    hwaddr          usb_ehci_base;  /* 0 = no EHCI */
    int             usb_ehci_irq;
    hwaddr          usb_ohci_base;  /* 0 = no OHCI */
    int             usb_ohci_irq;

    /* USB 3.0 XHCI (sysbus-XHCI) — declared but currently unused.  Will be
     * populated in Phase 3 for Hi3531A / Hi3535 / Hi3536-flagship which
     * expose XHCI. */
    hwaddr          xhci_base;      /* 0 = no XHCI */
    int             xhci_irq;
    int             xhci_slots;     /* 0 = default 4 */
    int             xhci_intrs;     /* 0 = default 1 */
    /* The xHCI sits in a DWC3 core the kernel probes with "snps,dwc3"
     * (dwc3/core.c), not as a bare generic-xhci: it reads the core's ID
     * and hardware parameters past the xHCI window and soft-resets it
     * first.  The "hisi-usb3" regbank over the window then answers them. */
    bool            xhci_dwc3_core;

    /* HiSilicon HIL2V200 L2 cache controller — used by Hi3520D family
     * (CONFIG_CACHE_HIL2V200).  Vendor 3.0.x driver hangs in early init
     * polling REG_L2_RINT.AUTO_END after writing maintenance ops.  The
     * `hisi-l2cache` model latches AUTO_END on every maintenance write
     * so the spin-wait completes immediately. */
    hwaddr          l2cache_base;
    /* An ARM PL310 there instead (QEMU's "l2x0"): Hi3535, whose 3.4.35
     * mach-hi3535 calls l2x0_init() and polls the PL310's way registers. */
    bool            l2cache_pl310;   /* 0 = no L2 cache controller */

    /* PL011 UARTEN pre-enable — set true when the SoC ships vendor Linux
     * 3.0/3.4/3.10 kernels that rely on U-Boot to set UARTCR before
     * jumping to the kernel.  Real boards' U-Boot writes UARTCR=0x301
     * (UARTEN | TXE | RXE).  Without this, those kernels write to UART
     * with UARTEN clear and we see "PL011 data written to disabled UART"
     * with no console output.  Linux 3.18+ and 4.9 don't need this — the
     * PL011 driver's startup path sets UARTCR itself. */
    bool            uart_pre_enable;

    /* PL011 MMIO window size — set when the vendor's mach amba_device
     * resource is sized larger than the PL011's actual 0x1000 register
     * block (Hi3520Dv200's HIL_AMBA_DEVICE macro hardcodes 0x10000).
     * The AMBA bus probe reads PrimeCell ID at `tmp + size - 0x20` and
     * `tmp + size - 0x10`, i.e. at the END of the resource — outside
     * the PL011's modeled 0x1000 region for these SoCs, so periphid
     * reads back as 0 and the AMBA driver fails to bind.  Real silicon
     * mirrors PL011 across the larger window; we model that with an
     * alias subregion at (base + window_size - 0x1000).
     * 0 = use PL011's native 0x1000 (default). */
    uint32_t        uart_window_size;

    /* HiSilicon SF (single-FIFO) Ethernet controller — used by Hi3520D
     * family and other vendor 3.0/3.4 kernels via drivers/net/hieth-sf/.
     * Register layout matches FEMAC byte-for-byte; the `hisi-hieth-sf`
     * model subclasses `hisi-femac` and only overrides the PHY MDIO
     * address (3 instead of 1, where vendor `drivers/net/hieth-sf/
     * mdio.c` scans the himii bus).  Full TX/RX rings and IRQ path
     * are inherited from the FEMAC model. */
    hwaddr          hieth_sf_base; /* 0 = no HiSilicon SF Ethernet */
    int             hieth_sf_irq;  /* GIC SPI for the hieth-sf controller */

    /* Hardware True Random Number Generator
     * (HISEC_TRNG_CTRL on V3+, RNG_GEN on V2) */
    hwaddr          hwrng_base;        /* 0 = no HWRNG on this SoC */
    uint32_t        hwrng_data_offset; /* 0x204 V3+, 0x004 V2 */

    /* VI frame producer — periodic VI/VPSS IRQ pulses to wake the
     * vendor MPP pipeline so VENC stops timing out.  MVP scaffolding,
     * wired only on hi3516ev300 for now. */

    /* CPU soft-reset register offset in CRG (for SMP bringup) */
    uint32_t        cpu_srst_offset; /* 0 = disabled, e.g. 0x78 for CV500 */
    uint32_t        cpu_srst_mask;   /* bits holding CPU1 in reset; 0 = bit 2 */
    uint32_t        cpu_srst_reset;  /* its reset value; 0 = bits 2|4 */

    /* ATAGs board ID (machine_arch_type) for non-DT boots.  0 = unset; the
     * kernel uses DT compatible string instead (preferred for V3+ SoCs).
     * Required for older Linux 3.10 board-config kernels (e.g. Hi3536). */
    uint32_t        board_id;

    /* PSCI conduit: 0 = DISABLED (V1–V5 IPC + DVR/NVR), or set to a non-zero
     * value to indicate ARMv8 STB family (Hi3798CV200) which uses PSCI/SMC
     * for SMP bringup.  When set, the upstream "smpboot" stub at 0x0 is
     * suppressed (it would collide with the bootloader stub) and secondary
     * CPUs are released by PSCI calls into QEMU's SMC handler. */
    int             psci_conduit;

    /* ARMv8/aarch64 V5 SoCs (Cortex-A55, Hi3519DV500/Hi3516DV500): boot the
     * gzip self-extracting u-boot-z.bin directly from DDR instead of the
     * ARMv7/v5 flash->DDR copy stub.  uboot_load_addr is the image link/entry
     * address (CONFIG_SYS_TEXT_BASE_ORI, e.g. 0x48700000). */
    bool            aarch64;
    hwaddr          uboot_load_addr;

    /* CRG register defaults (mimics U-Boot clock init before kernel boot) */
    int             num_crg_defaults;
    struct { uint32_t offset; uint32_t value; } crg_defaults[HISI_MAX_CRG_DEFAULTS];
    /* Blocks that stop answering when Linux turns their clock off */
    HisiClkGate     clk_gates[HISI_MAX_CLK_GATES];
    /* Words stored into register banks once they exist: status a vendor
     * driver polls that nothing models (0 address ends the list) */
    struct { hwaddr addr; uint32_t value; } reg_presets[HISI_MAX_REG_PRESETS];

    /* The PWM controller behind the "hisi-pwm" regbank entry */
    HisiPwmConfig   pwm;

    /* Generic RAM-backed register banks (pin mux, DDR PHY, PWM, etc.) */
    int             num_regbanks;
    HisiRegbankEntry regbanks[HISI_MAX_REGBANKS];
} HisiSoCConfig;

/*
 * SoC identification values — written to SCSYSID register at
 * sysctl_base + 0xEE0.  Software (U-Boot, kernel, ipctool)
 * reads this to auto-detect the chip model.
 */
#define HISI_SOC_ID_CV300       0x3516C300
#define HISI_SOC_ID_EV200       0x3516E200
#define HISI_SOC_ID_EV300       0x3516E300
#define HISI_SOC_ID_18EV300     0x3518E300
#define HISI_SOC_ID_DV200       0x3516D200

/* V1 generation */
#define HISI_SOC_ID_CV100       0x35180100

/* V2 generation */
#define HISI_SOC_ID_CV200       0x3518E200

/* V2A generation (Cortex-A7 + GIC, V1-era 0x20xxxxxx address map) */
#define HISI_SOC_ID_AV100       0x3516A100

/* V3.5 generation (Cortex-A7 + GIC, but V3-era address map) */
#define HISI_SOC_ID_CV500       0x3516C500

/* V4A generation — same architecture as CV500 with 4K + bigger NPU */
#define HISI_SOC_ID_AV300       0x3516A300

/* V4A generation — DV300, sibling of AV300/CV500 (per ipctool's
 * hal_hisi.c chip-id table: case 0x3516D300 → "3516DV300", HISI_V4A). */
#define HISI_SOC_ID_DV300       0x3516D300

/* V3A generation (Cortex-A7/A17 big.LITTLE + GIC, V3-era address map) */
#define HISI_SOC_ID_19V101      0x35190101
/* AV200 shares 19V101's family ID; sub-variant byte 5/6/0x15/0x16
 * in SCSYSID0 distinguishes 3516AV200 from 3519V101 (0/1/2/0x11/0x12). */

/* DVR/NVR family — surveillance back-end SoCs (separate product line from IPC).
 * Word-layout SCSYSID0, same encoding as V4 IPC.  Hi3536DV100 / Hi3536CV100 /
 * Hi3521V100 confirmed against ipctool's hal_hisi.c chip-id table; Hi3531A
 * value is a placeholder (vendor SDK does not read SCSYSID for boot). */
#define HISI_SOC_ID_3536DV100   0x3536D100
#define HISI_SOC_ID_3536CV100   0x3536C100
#define HISI_SOC_ID_3520DV200   0x3520D100  /* yes, V200 reports 0x3520D100 */
#define HISI_SOC_ID_3521V100    0x35210100
#define HISI_SOC_ID_3520AV100   0x3520A100  /* placeholder; Hi3521V100 die, own DDR table */
#define HISI_SOC_ID_3531A       0x3531A100  /* SC_SYSID0..3 bytes (ipctool #304) */
#define HISI_SOC_ID_3536        0x35360100  /* Hi3536 flagship; placeholder */
/* Hi3521DV100, Hi3536CV100 and Hi3520DV400 share one family ID, byte-wise in
 * SCSYSID3..1 (0xBD, 0xA9, 0xD1), told apart by SCSYSID0[31:24]: 0/1, 2, 3
 * (OpenIPC ipctool, src/hal/hisi/hal_hisi.c) */
#define HISI_SOC_ID_3521DV100   0xBDA9D100
/* Hi3521A and Hi3520DV300, one die: SC_SYSID 0x3521A100 (byte registers,
 * Hi3521A/Hi3520D V300 data sheet 3.5) */
#define HISI_SOC_ID_3521AV100   0x3521A100
#define HISI_SOC_ID_3520DV400   0xBDA9D100  /* SCSYSID0[31:24] = 3 */
#define HISI_SOC_ID_3531DV100   0x3531D100  /* placeholder; A9 H.265 sibling of Hi3531A */
#define HISI_SOC_ID_3535        0x35350100  /* placeholder; A9 dual NVR-only */
#define HISI_SOC_ID_3798CV200   0x3798C200  /* Hi3798CV200 STB; placeholder */
#define HISI_SOC_ID_3796MV100   0x3796D100  /* Hi3796M V100 STB; placeholder */

/*
 * V5 generation (Cortex-A7 MP2 + GIC, new 0x11xxxxxx address map, ~2023)
 * Same die, different feature tiers.  Model suffixes:
 *   10B=CV610, 20S=CV613, 00S/20G/00G=unknown IDs (not yet in lab)
 * Also HISI_OT: Hi3516DV500 (0x3516D500), Hi3519DV500 (0x3519D500)
 */
#define HISI_SOC_ID_CV608       0x3516C608  /* consumer, 0.2 TOPS, 3M */
#define HISI_SOC_ID_CV610       0x3516C610  /* 10B: 0.5 TOPS, 5M */
#define HISI_SOC_ID_CV613       0x3516C613  /* 20S: 1 TOPS, 4K */

/* V5 HISI_OT aarch64 die (Cortex-A55, ~2024) — shares the V5 0x11xxxxxx
 * peripheral map with CV610 but is 64-bit and boots a gzip-compressed u-boot. */
#define HISI_SOC_ID_DV500       0x3519D500  /* Hi3519DV500 */
#define HISI_SOC_ID_3516DV500   0x3516D500  /* Hi3516DV500 */

/* Goke chips — die-identical V4 silicon with different SoC IDs */
#define GOKE_SOC_ID_7205V200    0x72050200  /* = hi3516ev200 */
#define GOKE_SOC_ID_7205V300    0x72050300  /* = hi3516ev300 */
#define GOKE_SOC_ID_7202V300    0x72020300  /* = hi3518ev300 */
#define GOKE_SOC_ID_7605V100    0x76050100  /* = hi3516dv200 */
#define GOKE_SOC_ID_7201V200    0x72010200  /* ~hi3516ev200 stripped (1M/2M IPC) */
#define GOKE_SOC_ID_7201V300    0x72010300  /* GK7201V200 under another version code */

/* Goke next-gen — own design, V4-compatible address map + NPU (2022+) */
#define GOKE_SOC_ID_7205V500    0x72050500  /* 5M, 0.5 TOPS, 512Mb DDR2 */
#define GOKE_SOC_ID_7205V510    0x72050510  /* 5M, 1.0 TOPS, 1Gb DDR3 */
#define GOKE_SOC_ID_7205V530    0x72050530  /* 5M, 1.0 TOPS, ext DDR */
#define GOKE_SOC_ID_7202V330    0x72020330  /* 5M, 0.5 TOPS, no FEPHY */

/*
 * Goke third generation (2025-2026) — Goke's own designs on the XMedia
 * "Lotus" SDK (ShiMetaPi shimetapi_pico_gx), split into two product lines
 * the way HiSilicon splits 3516 (mainstream) / 3519 (high-end):
 *   GK7206 — codename "xmorca",  Cortex-A7 MP2, embedded DDR, 5M (V10) / 4K (V11+).
 *   GK7606 — codename "xmfalcon", Cortex-A55, external DDR, 4K.
 * Both keep the gk7205v5xx-style 0x12xxxxxx control block (sysctl
 * 0x12020000, CRG 0x12010000, UART 0x12040000, xmedia,sp804 0x12000000),
 * RAM @0x40000000, an ATF BL1->BL31->BL33(u-boot) chain, and a RISC-V MCU
 * coprocessor.  The chip ID is read from REG_SC_CHIPID = sysctl_base + 0xEE0
 * (= 0x12020EE0, verified in the SDK u-boot arch-xmorca/platform.h).  The
 * ID *values* below are PLACEHOLDERS pending a live SCSYSID/CHIPID capture —
 * the xmorca values are not in the SDK source (u-boot and the kernel just
 * print whatever they read).  They follow the encoding the SDK kernel's
 * lotus/machine/xmfalcon/include/platform.h uses for its siblings
 * (CHIPID_XM7605V12 = 0x76050120, CHIPID_XM7606V13 = 0x76060130): part
 * number, then the Vxy version as 0xxy0.  The "A" suffix's encoding is
 * unknown.  The 5.10 kernel only prints the xmorca ID (/proc/soc_info);
 * no driver branches on it. */
#define GOKE_SOC_ID_7206V10     0x72060100  /* GK7206V10, dual A7 MP2, 1.0 TOPS; placeholder */
#define GOKE_SOC_ID_7206V11A    0x72060110  /* GK7206V11A, 1Gb DDR3L, 4K; placeholder */
#define GOKE_SOC_ID_7206V12A    0x72060120  /* GK7206V12A, 2Gb DDR3L, 4K; placeholder */
#define GOKE_SOC_ID_7606V1      0x76060100  /* GK7606V1, A55 4K; placeholder */

#endif /* HW_ARM_HISILICON_H */
