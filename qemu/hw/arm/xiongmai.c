/*
 * Xiongmai XM510 / XM530 / XM550 IP-camera SoC machines.
 *
 * Table-driven like hisilicon.c: one XmSoCConfig per SoC and one shared
 * init.  See include/hw/arm/xiongmai.h for why this is a family of its own.
 *
 * Boots the OpenIPC xm510_lite kernel (vendor 3.0.101, ATAGs, MACH 8888)
 * and the xm530_lite one (vendor 3.10.103, same machine number) with
 * -kernel/-initrd to a shell, and a camera's own flash through its U-Boot.
 */

#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "qapi/error.h"
#include "qemu/units.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qapi/visitor.h"
#include "hw/arm/boot.h"
#include "hw/arm/machines-qom.h"
#include "hw/arm/xiongmai.h"
#include "hw/nvram/eeprom_at24c.h"
#include "hw/ide/ahci-sysbus.h"
#include "hw/boards.h"
#include "hw/char/pl011.h"
#include "hw/clock.h"
#include "hw/qdev-clock.h"
#include "hw/qdev-properties.h"
#include "hw/sd/sd.h"
#include "hw/irq.h"
#include "hw/i2c/i2c.h"
#include "hw/i2c/image-sensor.h"
#include "hw/misc/xm-ptz-head.h"
#include "hw/misc/xm-regtrace.h"
#include "hw/sysbus.h"
#include "qobject/qlist.h"
#include "target/arm/arm-powerctl.h"
#include "system/blockdev.h"
#include "system/block-backend.h"
#include "net/net.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "system/system.h"
#include "target/arm/cpu.h"

/*
 * XM510: one Cortex-A5 (MIDR 410fc051), no L2, 32 MB DDR at 0x80000000.
 * QEMU has no Cortex-A5 model; the 3.0 kernel is generic ARMv7 (proc-v7)
 * and runs on the Cortex-A9 stand-in, which only differs in MIDR here.
 *
 * mach-xm510/include/mach/platform.h, irqs.h, time.h.
 */
static const XmSoCConfig xm510_soc = {
    .desc               = "Xiongmai XM510 (Cortex-A5 stand-in A9, PL190)",
    .cpu_type           = ARM_CPU_TYPE_NAME("cortex-a9"),
    .ram_base           = 0x80000000,
    .ram_size_default   = 32 * MiB,
    .board_id           = 8888,
    .sys_base           = 0x20000000,           /* SYS_CTRL_BASE */
    .sys_rsten          = 0x30,
    .sys_rst            = 0x34,
    /* PLL status words polled by U-Boot 2014.04's lowlevel init. */
    .sys_pll_lock_mask  = (1u << (0x08 / 4)) | (1u << (0x1c / 4)) |
                          (1u << (0x28 / 4)),
    /* U-Boot sets sp = 0x04001000 before DDR training. */
    .sram_base          = 0x04000000,
    .sram_size          = 64 * KiB,
    .vic_base           = 0x20010000,           /* INTC_BASE */
    .num_uarts          = 3,
    .uart_bases         = { 0x10030000, 0x10040000, 0x10050000 },
    .uart_irqs          = { 0, 1, 2 },
    .num_timers         = 2,
    .timer_bases        = { 0x100C0000, 0x100D0000 },   /* TIMER01, TIMER23 */
    .timer_irqs         = { 4, 5 },
    .timer_freq         = 24000000,             /* CFG_TIMER_CLK */
    .sfc_base           = 0x100F0000,           /* XMSFC_REG_BASE_ADDR */
    .sfc_window         = 0x00000000,           /* XMSF_BASE_ADDR, 16 MiB */
    .mac_base           = 0x20040000,           /* GMAC_BASE */
    .mac_irq            = 3,
    .num_sdhci          = 2,
    .sdhci_bases        = { 0x50000000, 0x50010000 },
    .sdhci_irqs         = { 24, 25 },
    .wdt_base           = 0x20060000,
    /* xm_wdt.ko loads 93750 * t / 2 for a t-second timeout, and an SP805
     * resets on its second expiry: a 24 MHz / 256 clock. */
    .wdt_freq           = 93750,
    .ddrc_base          = 0x100B0000,           /* from U-Boot, see xm-ddrc */
    .num_ddrc_done      = 2,
    .ddrc_done          = { 0x0048, 0x1038 },
    /* Banked, eight pins a port: xm510-gpio, not XM530's xm-gpio. */
    .gpio_base          = 0x10020000,
    .gpio_type          = "xm510-gpio",
    .num_regbanks       = 3,
    /* The XM530 I2C controller; XM510 boards carry an SOI JX-H62, which
     * ipcinfo and the vendor libsns find at 0x30. */
    .i2c_base           = 0x10000000,
    .sensor_type        = "hisi-jxh62",
    .sensor_addr        = 0x30,
    /* xm510_vi.ko and the ISP share 0x40000000: vi_back_v is IRQ 18, and
     * vi_front_v with isp_irq IRQ 16. */
    .vi_base            = 0x40000000,
    .vi_layout          = "xm510",
    .vi_irq             = 18,
    .vi_irqs            = 1,
    .isp_irq            = 16,
    .isp_irqs           = 1,
    /* hx280enc on XM510: base_port=0x20070000 irq=26. */
    .h1_base            = 0x20070000,
    .h1_irq             = 26,
    .regbanks           = {
        { "xm-dma",      0x20020000, 0x10000 },  /* PL330, until modelled */
        { "xm-rtc",      0x100A0000, 0x10000 },
        { "xm-i2s",      0x10060000, 0x10000 },
    },
};

/*
 * XM530: two Cortex-A5 in an MPCore with the A9's private-region layout
 * (SCU, GIC CPU interface, TWD, GIC distributor), a PL310, 64 MB DDR.
 * The device lines keep their XM510 numbers, now as GIC SPIs.  The flash
 * window moved to 0x60000000 with the v2 controller; address 0 aliases it
 * at reset and becomes RAM once the kernel sets REG_SC_REMAP.
 *
 * mach-xm530/include/mach/platform.h, irqs.h; core.c (clocks, TWD rate
 * from the PLL words); platsmp.c, hotplug.c (CPU1 release).
 */
static const XmSoCConfig xm530_soc = {
    .desc               = "Xiongmai XM530 (2x Cortex-A5 stand-in A9, GIC)",
    .cpu_type           = ARM_CPU_TYPE_NAME("cortex-a9"),
    .max_cpus           = 2,
    .ram_base           = 0x80000000,
    .ram_size_default   = 64 * MiB,
    .board_id           = 8888,
    .sys_base           = 0x20000000,
    .sys_rsten          = 0x80,
    .sys_rst            = 0x84,
    .sys_remap          = 0x204,                /* REG_SC_REMAP */
    .sys_cpu1_rst       = 0x8C,                 /* REG_CPU1_SOFT_RST */
    /*
     * core.c: pll = 12 MHz / refdiv * fbdiv / (postdiv + 1) from PLLA_CTRL,
     * twd = pll / (div + 1) from CPUCLK_CTRL.  QEMU's TWD ticks at 100 MHz
     * (10 ns per prescaler step), so: refdiv 1, fbdiv 100 -> 1.2 GHz, /12.
     */
    .num_sys_init       = 2,
    .sys_init_offsets   = { 0x08, 0x28 },
    .sys_init_values    = { (100 << 6) | 1, 11 },
    /* U-Boot 2014.04 ("Mar 15 2019") programs four PLLs and spins until
     * each control word reads negative: bit 31 is LOCK. */
    .sys_pll_lock31_mask = (1u << (0x08 / 4)) | (1u << (0x10 / 4)) |
                           (1u << (0x18 / 4)) | (1u << (0x20 / 4)),
    /* U-Boot's first stack, sp = 0x04001000 as on XM510. */
    .sram_base          = 0x04000000,
    .sram_size          = 64 * KiB,
    .mpcore_base        = 0x20200000,           /* ARM_INTNL_BASE */
    .num_spi            = 64,
    .l2x0_base          = 0x20210000,           /* REG_BASE_L2CACHE */
    .num_uarts          = 3,
    .uart_bases         = { 0x10030000, 0x10040000, 0x10050000 },
    .uart_irqs          = { 0, 1, 2 },
    .num_timers         = 2,
    .timer_bases        = { 0x100C0000, 0x100D0000 },
    .timer_irqs         = { 4, 5 },
    .timer_freq         = 12000000,             /* sp804_clk */
    .sfc_base           = 0x100F4000,           /* XM_SFC_V2_CTRL */
    .sfc_window         = 0x60000000,           /* XMSF_BASE_ADDR */
    .sfc_version        = 2,
    /*
     * The XM550 U-Boot 2014.04 ("Mar 15 2019") is linked at 0x08000000, and
     * a flash boot starts CPU0 at this alias (xm_flash_boot_reset): before
     * it relocates, U-Boot runs here and reads init_sequence (0x08022cbc)
     * and its board tables through it.  Without the alias that walk reads
     * 0, every init step is skipped -- dram_init included -- and U-Boot
     * relocates below 0x80000000.
     */
    .sfc_text_alias     = 0x08000000,
    .mac_base           = 0x10010000,           /* GMAC_BASE */
    .mac_irq            = 3,
    .num_sdhci          = 2,
    .sdhci_bases        = { 0x50000000, 0x50100000 },
    .sdhci_irqs         = { 41, 42 },
    /* xm_i2c.ko's bus 0, with a Sony IMX335 at 0x1A (ipctool probes 0x34
     * >> 1) -- the sensor of the lab XM550 and OpenIPC's X50 profile. */
    .i2c_base           = 0x10000000,
    .sensor_type        = "hisi-imx335",
    .sensor_addr        = 0x1A,
    /* xm530_vi.ko: ioremap(0x30000000, 1 MiB), IRQ 65..68 for chn 0..3. */
    .vi_base            = 0x30000000,
    .vi_layout          = "xm530",
    .vi_irq             = 33,
    .vi_irqs            = 4,
    .isp_irq            = 25,
    .isp_irqs           = 2,
    /* hx280enc's module defaults: base_port=0x20070000 irq=77 (SPI 45). */
    .h1_base            = 0x20070000,
    .h1_irq             = 45,
    .wdt_base           = 0x20060000,
    /* xm_wdt.ko: 46875 * t / 2, so 12 MHz / 256.  Unfed, it resets the
     * camera 60 s after insmod (the default timeout), as in the lab. */
    .wdt_freq           = 46875,
    .ddrc_base          = 0x100B0000,           /* same uPCTL as XM510 */
    /* XM550 U-Boot: spins on +0xF4, then +0xF8, reading 1. */
    .num_ddrc_done      = 2,
    .ddrc_done          = { 0x00F4, 0x00F8 },
    /* ...then programs PHY +0xA8 and waits for +0xB8 to echo it. */
    .ddrc_mirror        = 0x10B8,
    .ddrc_mirror_of     = 0x10A8,
    /* 64 MB: ipcinfo --chip-name says xm530 */
    .ddrc_bank_size     = 2,
    .gpio_base          = 0x10020000,
    /* dwc_otg.ko registers the platform device itself: the DWC2 OTG core
     * at 0x50300000, IRQ 76 (SPI 44), the same as the V200 series' xm_usb0.
     * The USB Wi-Fi of these boards (XM711, ATBM6032 / XM713G) sits on it,
     * powered by wifi_pdn.ko's pad. */
    .usb_base           = 0x50300000,
    .usb_irq            = 44,
    .num_regbanks       = 5,
    .regbanks           = {
        { "xm-i2c1",     0x10001000, 0x0F000 },  /* xm_i2c1, unmodelled */
        { "xm-dma",      0x20020000, 0x10000 },  /* DMAC_BASE */
        { "xm-rtc",      0x100A0000, 0x10000 },
        { "xm-i2s",      0x10060000, 0x10000 },
        { "xm-isp",      0x40000000, 0x400000 }, /* ISP / VI, 0x4004..0x4020 */
    },
};

/* XM550: the XM530 die with 128 MB DDR. */
static const XmSoCConfig *xm550_config(void)
{
    static XmSoCConfig c;

    if (!c.desc) {
        c = xm530_soc;
        c.desc = "Xiongmai XM550 (2x Cortex-A5 stand-in A9, GIC, 128 MB)";
        c.ram_size_default = 128 * MiB;
        /* 128 MB: what makes ipcinfo --chip-name say xm550 */
        c.ddrc_bank_size = 3;
    }
    return &c;
}

/*
 * The second generation: XM530V200 (its U-Boot reports XM550V200WX2), XM533
 * and XM535, read from camera dumps (#154).  The XM530 map with:
 *   - the boot ROM entering flash at the window, 0x60000000, where their
 *     U-Boot is linked -- there is no 0x08000000 text alias to start from;
 *   - DDR behind a DesignWare uMCTL2 and its PHY at 0x20050000 (xm-umctl2)
 *     instead of the uPCTL at 0x100B0000;
 *   - an SP804 that latches its count (xm_sp804_latch_ops);
 *   - the SDIO (Wi-Fi) controller moved from 0x50100000, to 0x50300000 on
 *     XM530V200 and XM535, to 0x50200000 on XM533 (the kernels' platform
 *     resources: IRQ 76 / 74).
 * The kernels' static I/O map (0x10000000 and 0x20000000) is the same on
 * all three.  Only the XM530V200 kernel is built SMP; -smp 2 is allowed on
 * the others too, as nothing says their die has one core.
 */
static XmSoCConfig xm53x_v2_base(const char *desc)
{
    XmSoCConfig c = xm530_soc;

    c.desc = desc;
    /*
     * The V200 series' fixed peripheral clock is 24 MHz, not the XM530's
     * 12: the vendor U-Boots program the UART for it (IBRD 13 at 115200)
     * and the vendor kernels give the UART, SP804 and PL330 24 MHz and the
     * SP805 24 MHz / 256 (XM530V200 V5.04, XM535D2 V5.02, XM535W1 V5.00,
     * XM232 V5.03). An older XM535 image (U-Boot of April 2021) runs both
     * at 12 MHz: -M xm535,timer-clock=12000000.
     */
    c.timer_freq = 24000000;
    c.wdt_freq = 93750;
    c.sfc_text_alias = 0;
    c.flash_entry = 0x60000000;
    c.ddrc_base = 0;
    c.num_ddrc_done = 0;
    c.ddrc_mirror = 0;
    c.ddrc_mirror_of = 0;
    c.umctl2_base = 0x20050000;
    /* xm_i2c.ko's bus 2 (bus n at 0x10000000 + n * 0x1000): XM535D2's two
     * phy-0 sensors (Isp.json I2cInfo dev 2, 0x30 / 0x32) */
    c.i2c2_base = 0x10002000;
    c.timer_latch = true;
    /* xm_usb0.ko's "dwc2" platform device: the DWC2 OTG core at
     * 0x50300000, IRQ 76 (SPI 44), where XM530 had the SDIO controller;
     * the Wi-Fi of these boards is a USB dongle (atbm, xm713g.ko), or an
     * SDIO card on the second SDHCI, at 0x50200000 (the machines below). */
    c.num_sdhci = 1;
    c.usb_base = 0x50300000;
    c.usb_irq = 44;
    /* Isp.json probes I2C 0x30 and 0x32, one 2 MP SmartSens part per lens
     * (isp.ko insists on 1080p timing: 1125 lines).  The "6M" in Sofia's
     * config is the VPSS upscaling the pair.  SC2336, ID 0xCB3A. */
    c.sensor_type = "hisi-smartsens";
    c.sensor_addr = 0x30;
    c.sensor_addr2 = 0x32;
    c.sensor_id = 0xCB3A;
    /* hx280enc as on XM530, moved: base_port 0x21100000, irq 78. */
    c.h1_base = 0x21100000;
    c.h1_irq = 46;
    c.h1_max_width = 4080;  /* the main stream is 2304 wide */
    /* VI / ISP moved too (0x32000000, 0x34000000): not modelled yet. */
    c.vi_base = 0;
    /* XM530's ISP regbank at 0x40000000 is last; the I2S one before it
     * is xm-audio here */
    c.num_regbanks = 3;
    /* i2s.ko's AI and AO blocks, IRQ 48 / 49; XM535's and XM533's move 20
     * ms (160 samples) an interrupt */
    c.audio_base = 0x10060000;
    c.audio_irqs[0] = 16;
    c.audio_irqs[1] = 17;
    c.audio_chunk = 160;
    /* VI + ISP as isp.ko drives them (xm-isp2): VICU end / start, BPU,
     * NR3D, VPSS store 0..3 (isp.ko's and vi.ko's request_irq) */
    c.isp2 = true;
    {
        static const int irqs[XM_ISP2_IRQS] = { 55, 56, 30, 37, 25, 26, 35, 36, -1 };
        memcpy(c.isp2_irqs, irqs, sizeof(irqs));
    }
    /* Pads up to 166 (XM533's AoEn 138, WifiPdn 166); adc.ko's ADC */
    c.gpio_pads = 200;
    c.gpio_adc_off = 0xCC4;
    /* hevc.ko's HEVC engine (xm-hevc): 0x21000000 and 0x21010000, SPI 45 */
    c.hevc_base = 0x21000000;
    c.hevc_irq = 45;
    /* rgn.ko's OSD engine (xm-osd), osd_int SPI 62 */
    c.osd_base = 0x21200000;
    c.osd_irq = 62;
    /* isp.ko's timer45 (SPI 6) and timer7 (SPI 54): two more SP804s. */
    c.num_timers = 4;
    c.timer_bases[2] = 0x100D1000;
    c.timer_irqs[2] = 6;
    c.timer_bases[3] = 0x100D2000;
    c.timer_irqs[3] = 54;
    return c;
}

static const XmSoCConfig *xm530v200_config(void)
{
    static XmSoCConfig c;

    if (!c.desc) {
        c = xm53x_v2_base("Xiongmai XM530V200 / XM550V200 "
                          "(2x Cortex-A5 stand-in A9, GIC, uMCTL2)");
        /* as read on an X6E-WEQ (XM535D1) and an X4C-WQ-BL (XM530V200),
         * OpenIPC/firmware#3377: OTG with HNP and SRP, 11 host channels */
        c.usb_ghwcfg2 = 0x228ea150;
        c.usb_ghwcfg4 = 0xd3f08020;
        /* SDIO1 as on XM533 (sdio1_sd.ko of the X2S-WR-BL, wifi_pdn.ko
         * of the X4-WEQ): -drive if=sd,index=1 or wifi-slot=1 */
        c.num_sdhci = 2;
        c.sdhci_bases[1] = 0x50200000;
        c.sdhci_irqs[1] = 42;
        /* 128 MiB: the loader script's MEM_ALL, Linux mem=63M and the MMZ
         * from 0x83F00000 to the top */
        c.ram_size_default = 128 * MiB;
        /* its isp.ko: XM535's VI blocks, the VICU interrupt words
         * moved; vicu_bayer_irq0/1 SPI 55 / 56, bpu_hvgen_irq SPI 31;
         * and vpss.ko's memory-to-memory VPSS, vpss_int SPI 40 */
        c.isp2_layout = "xm530v200";
        /* its HEVC engine: an earlier revision of XM533's */
        c.hevc_layout = "xm530v200";
        /* pads up to 240: its second MCLK (236) and the DVP input's */
        c.gpio_pads = 241;
        /* rgn.ko's OSD engine at 0x21300000 (osd_int SPI 62 as XM535) */
        c.osd_base = 0x21300000;
        /* vo.ko's video output: 0x31000000, IRQ 59 (SPI 27) */
        c.vo_base = 0x31000000;
        c.vo_irq = 27;
        /* The boards' reset keys (Sofia's Device json Key: 80 on X2-WQ2,
         * 74 on X6C-WEQ), active low: low makes Sofia restore defaults and
         * reboot (type 10). */
        c.num_gpio_high = 2;
        c.gpio_high[0] = 80;
        c.gpio_high[1] = 74;
        /* its i2s.ko moves 256 samples an interrupt */
        c.audio_chunk = 256;
        /* nn.ko's NN accelerator (xm-nn), where XM535 has the OSD */
        c.nn_base = 0x21200000;
        c.nn_irq = 43;
        /* no hx280enc here: 0x21100000 / SPI 46 is jpeg.ko's JPEG engine */
        c.h1_base = 0;
        c.jpeg_base = 0x21100000;
        c.jpeg_irq = 46;
        {
            static const int irqs[XM_ISP2_IRQS] = { 55, 56, 31, -1, 36, -1, -1, -1, 40 };
            memcpy(c.isp2_irqs, irqs, sizeof(irqs));
        }
        /* vi.ko's online store: one line, SPI 36, for every channel's
         * stored and frame-start words */
        c.isp2_store_one_line = true;
    }
    return &c;
}

/*
 * XM8536E, the NVR part ("NBD88X16S"; kernel mach-xm8520v200, Sofia's module
 * loader says xm580): the second-generation map with a decoder/display
 * instead of a camera pipeline -- no VI, ISP, sensor or encoder.  256 MB at
 * 0x80000000.  Read from the board's dump: stage 0 (flash 0), a gzip U-Boot
 * at 0x4000 and the kernel inside the root squashfs.
 *   - DDR: the same uMCTL2 and PHY one window lower, at 0x20040000.
 *   - A fifth PLL: stage 0 also waits on +0x28.
 */
static const XmSoCConfig *xm8536e_config(void)
{
    static XmSoCConfig c;

    if (!c.desc) {
        c = xm53x_v2_base("Xiongmai XM8536E NVR "
                          "(2x Cortex-A5 stand-in A9, GIC, uMCTL2)");
        c.ram_size_default = 256 * MiB;
        c.umctl2_base = 0x20040000;
        c.sys_pll_lock31_mask |= 1u << (0x28 / 4);
        c.sensor_type = NULL;
        c.sensor_addr = 0;
        c.sensor_addr2 = 0;
        c.sensor_id = 0;
        c.isp2 = false;
        c.h1_base = 0;
        /* hevc.ko's engine (xm-hevc, 0x21000000, IRQ 77 = SPI 45) is the
         * v2 base's; the DVRs (XM8521DV200) encode with it.  jpeg.ko's at
         * 0x21100000, IRQ 78, its registers moved (status +0x030) */
        c.jpeg_base = 0x21100000;
        c.jpeg_irq = 46;
        c.jpeg_layout = "xm8521";
        /* the engine hevc.ko drives here is XM533's ("v3": registers
         * 2..188, 1 to +0x004, status +0x058, length +0x1D8) */
        c.hevc_layout = "xm533";
        /* xm_rgn.ko maps 0x34000000 and 0x21010000: not XM535's OSD */
        c.osd_base = 0;
        /* xm_i2s.ko / xm_i2s_ext.ko (2022): the eight-channel capture at
         * +0x3000 on Linux IRQ 94, four more blocks on 47, 48, 49, 95 */
        c.audio_base = 0x10060000;
        c.audio_layout = "dvr2";
        c.audio_irqs[0] = 62;
        c.audio_irqs[1] = 15;
        c.audio_irqs[2] = 16;
        c.audio_irqs[3] = 17;
        c.audio_irqs[4] = 63;
        c.audio_chunk = 0;
        c.num_timers = 2;
        c.num_sdhci = 0;
        /* xm_i2s_ext.ko's ES8311 codec: bus 3, 0x18; chip ID FD/FE */
        c.codec_i2c_base = 0x10003000;
        /* the DVRs' (XM8521DV200) AHD receivers: Sofia's /dev/xm_i2c1 */
        c.i2c1_base = 0x10001000;
        c.codec_addr = 0x18;
        c.codec_regs = "0xfd:0x83,0xfe:0x11";
        /* loadxm580 on this board variant: at24c.ko SCL=70 SDA=69 */
        c.eeprom_scl = 70;
        c.eeprom_sda = 69;
        /* xm_usb.ko's two dwc2 hosts: IRQ 76 and 45 */
        c.usb_base = 0x50300000;
        c.usb_irq = 44;
        c.usb2_base = 0x50400000;
        c.usb2_irq = 13;
        /* xm_rtc.ko's 32.768 kHz counter */
        c.rtc2_base = 0x100A0000;
        /* the kernel's ahci.0 platform device: IRQ 46 */
        c.ahci_base = 0x50500000;
        c.ahci_irq = 14;
        /* xm_h265d.ko's hantrodec: VC8000D at 0x21200800, IRQ 84 (SPI 52) */
        c.vc8000d_base = 0x21200000;
        /* xm_dma.ko: a stock PL330, IRQ 50 */
        c.pl330_base = 0x20020000;
        c.pl330_irq = 18;
        /* xm_vo.ko: IRQ 58, 60, 61 and 88 */
        c.vo2_base = 0x31000000;
        c.vo2_irqs[0] = 26;
        c.vo2_irqs[1] = 28;
        c.vo2_irqs[2] = 29;
        c.vo2_irqs[3] = 56;
        /* xm_vi.ko: 0x30000000, IRQ 69 / 70; xm_vpss.ko: 0x33000000, IRQ 65 */
        c.dvr_vi_base = 0x30000000;
        c.dvr_vi_irqs[0] = 37;
        c.dvr_vi_irqs[1] = 38;
        c.dvr_vpss_base = 0x33000000;
        c.dvr_vpss_irq = 33;
        /* xm_rgn.ko's OSD engine: 0x34000000, IRQ 89 */
        c.dvr_osd_base = 0x34000000;
        c.dvr_osd_irq = 57;
        /* 24 ticks a microsecond (stage 0's delay, sched_clock: 24 MHz);
         * the watchdog is that / 256 */
        c.timer_freq = 24000000;
        c.wdt_freq = 93750;
        /*
         * The kernel derives gt_clk (TWD, global timer) from +0x30: PLL
         * select [18:17], divider [7:0], /4 at bit 20.  Stage 0's 0x001F0101
         * gives 199.5 MHz, but QEMU's MPCore timers tick at 100 MHz; reading
         * the divider as 3 gives 99.75 MHz.
         */
        c.sys_read_or_offset = 0x30;
        c.sys_read_or = 2;
    }
    return &c;
}

/*
 * XM8520D, the AHD DVR part ("AHB88X04R"; kernel arch/arm/mach-xm580): the
 * XM8536E's peripheral map (U-Boot 2014.04 at the flash window, the latched
 * 24 MHz SP804, VO at 0x31000000, PL330, RTC counter) with the XM530's uPCTL
 * DDR and 128 MB, two SATA hosts and the kernel's own IRQ numbers.
 */
static const XmSoCConfig *xm8520d_config(void)
{
    static XmSoCConfig c;

    if (!c.desc) {
        c = *xm8536e_config();
        c.desc = "Xiongmai XM8520D DVR (2x Cortex-A7 stand-in A9, GIC)";
        c.ram_size_default = 128 * MiB;
        c.umctl2_base = 0;
        c.ddrc_base = xm530_soc.ddrc_base;
        c.num_ddrc_done = xm530_soc.num_ddrc_done;
        c.ddrc_done[0] = xm530_soc.ddrc_done[0];
        c.ddrc_done[1] = xm530_soc.ddrc_done[1];
        c.ddrc_mirror = xm530_soc.ddrc_mirror;
        c.ddrc_mirror_of = xm530_soc.ddrc_mirror_of;
        /* acodec.ko: the codec is on the die, not on I2C */
        c.codec_i2c_base = 0;
        /* the kernel's ahci.0 and ahci.1: IRQ 93 and 94 */
        c.ahci_irq = 61;
        /* xm_i2s.ko (2020): the AHD capture at +0x5000, HDMI at +0x6000,
         * the codec at +0x7000; Linux IRQs 47, 48, 49 */
        c.audio_layout = "dvr";
        c.audio_irqs[0] = 15;
        c.audio_irqs[1] = 16;
        c.audio_irqs[2] = 17;
        c.audio_irqs[3] = 0;
        c.audio_irqs[4] = 0;
        /* Sofia's NVP6158C on /dev/xm_i2c2 */
        c.ahd_bus = 2;
        c.ahd_chips = 1;
        /* Sofia's camera k comes from VI engine (k + 2) & 3: lane A
         * carries the NVP's port 3 (cameras 3, 4), lane B port 2 (1, 2) */
        c.dvr_vi_vports = 0x12;
        c.ahci2_base = 0x50600000;
        c.ahci2_irq = 62;
        /* xm_h265e.ko's hantroenc (H2) at 0x21000000, IRQ 77, and
         * xm_h265d.ko's Hantro G2 at 0x21100000 (IRQ 108) instead of
         * hevc.ko, jpeg.ko and the VC8000D */
        c.vc8000d_base = 0;
        c.hevc_base = 0;
        c.jpeg_base = 0;
        c.g2_base = 0x21100000;
        c.h2_base = 0x21000000;
        c.h2_irq = 45;
        c.vo2_layout = 1;
        /* its xm_vi.ko: IRQ 101 / 102, older VI and VPSS layouts */
        c.dvr_layout = 1;
        /* its xm_rgn.ko: IRQ 105 */
        c.dvr_osd_irq = 73;
        c.dvr_vi_irqs[0] = 69;
        c.dvr_vi_irqs[1] = 70;
        c.g2_irq = 76;
        /* xm_vo.ko: IRQ 58, 60, 61 and 107 */
        c.vo2_irqs[3] = 75;
        /* its xm_usb.ko: the second dwc2 host (0x50400000) on IRQ 91,
         * not the XM8521DV200's 45 */
        c.usb2_irq = 59;
        /* xm_vi.ko's 101/102, the codecs' 108, xm_var.ko's 118; 96 SPIs,
         * as the kernel (NR_IRQS 128) takes no more */
        c.num_spi = 96;
    }
    return &c;
}

/*
 * XM8521DV200, the 8-channel AHD DVR part ("AHB88X08R-LM-V3"; kernel
 * mach-xm8520v200): the XM8536E's map, with two TP2830 AHD receivers on
 * Sofia's /dev/xm_i2c1 (0x44, 0x45) and loadxm580's at24c.ko SCL=131
 * SDA=130.
 */
static const XmSoCConfig *xm8521dv200_config(void)
{
    static XmSoCConfig c;

    if (!c.desc) {
        c = *xm8536e_config();
        c.desc = "Xiongmai XM8521DV200 DVR (2x Cortex-A7 stand-in A9, GIC, "
                 "uMCTL2)";
        c.ahd_bus = 1;
        c.ahd_chips = 2;
        /* two TP2830: this firmware runs motion detection only with
         * Techpoint chips, and crashes without it (Product_01B8: 8x 1080N,
         * 4-channel multiplex) */
        c.ahd_type = "tp2830";
        c.eeprom_scl = 131;
        c.eeprom_sda = 130;
        /* hevc.ko's engine as Sofia's DVR library programs it: the
         * stream at +0x200, source strides +0x214 / +0x218 (+0x210 is a
         * table of the library's; CTBs 32x32 without SAO) */
        c.hevc_layout = "xm8521dv200";
    }
    return &c;
}

static const XmSoCConfig *xm535_config(void)
{
    static XmSoCConfig c;

    if (!c.desc) {
        c = xm53x_v2_base("Xiongmai XM535 "
                          "(Cortex-A5 stand-in A9, GIC, uMCTL2)");
        /* the same core as the XM530V200's, see there */
        c.usb_ghwcfg2 = 0x228ea150;
        c.usb_ghwcfg4 = 0xd3f08020;
        /* SDIO1, the X4C-WER-A's Wi-Fi slot (its wifi_pdn.ko) */
        c.num_sdhci = 2;
        c.sdhci_bases[1] = 0x50200000;
        c.sdhci_irqs[1] = 42;
        /* The X6E-WEQ board's reset key (Sofia's Device json: Key=95),
         * active low: low at boot makes Sofia reboot to factory reset. */
        c.num_gpio_high = 1;
        c.gpio_high[0] = 95;
        /* and its pan/tilt head's coils, a to d: pan, then tilt */
        for (int i = 0; i < 4; i++) {
            c.ptz_pads[i] = 80 + i;
            c.ptz_pads[4 + i] = 87 - i;
        }
        /* nn.ko's NN accelerator (xm-nn) */
        c.nn_base = 0x21500000;
        c.nn_irq = 43;
        /* rgn.ko writes 2-bit colours 1 and 2 the other way round */
        c.osd_swap12 = true;
        /* The clock registers below +0x80 take writes only while +0 is 1,
         * and the sensors answer only once GPIO37 is muxed to MCLK: both
         * seen on an X6E-WEQ (OpenIPC/firmware#3376).  That the divider
         * +0x44 has to be set too is measured on XM530V200's die, not here.
         * The vendor's D1, D2 and W1 firmware all do this. */
        c.sys_lock_size = 0x80;
        c.mclk_pad = 37;
        c.mclk_div = 0x44;
    }
    return &c;
}

/*
 * XM232 (U-Boot "CPU: XM232W1", kernel mach-xm232, uniprocessor), read from
 * the X6S-WEQ-H dump (V5.03.C01, 2026): the second-generation map -- U-Boot
 * 2014.04 at the flash window, the uMCTL2, the latching SP804, the same
 * UARTs, GMAC and SFC -- with its own interrupt lines and media blocks.
 *   - Flash 0 is a 32-byte header (a signature word pair, then zeros); the
 *     vector table is at +0x20 and its literals point into 0x600001xx, so
 *     U-Boot is linked with the header in front and the boot ROM enters at
 *     window + 0x20.  Entered at the window itself the CPU runs the header
 *     and branches to 0x60b8d908.
 *   - 64 MB: the loader script's MEM_ALL; Linux mem=33M, the MMZ above it.
 *   - The kernel (the cramfs romfs's /boot/uImage) is built UP.
 *   - Interrupts, from each module's request_irq() and platform resources
 *     (Linux number - 32 = SPI): sdio0_sd.ko IRQ 51, xm_usb0.ko's dwc2 at
 *     0x50200000 IRQ 55 (not XM530V200's 0x50300000 / 76), i2s.ko AI / AO
 *     45 / 46, xm_wdt.ko 48, dma.ko 47, hevc.ko 56.
 *   - Media: VI + ISP in one window at 0x30000000 (xm-vimu), the HEVC /
 *     H.264 engine at 0x21000000 with its own overlay regions (xm-hevc,
 *     layout xm232), the NN accelerator at 0x22000000 (xm-vta), dma.ko's
 *     copy engine at 0x20020000 (xm-dmac); no
 *     hx280enc or JPEG engine.  The media blocks address the DDR at
 *     0x90000000 as well.
 */
static const XmSoCConfig *xm232_config(void)
{
    static XmSoCConfig c;

    if (!c.desc) {
        c = xm53x_v2_base("Xiongmai XM232 (Cortex-A stand-in A9, GIC, "
                          "uMCTL2)");
        c.max_cpus = 1;
        c.flash_entry = 0x60000020;
        c.ram_size_default = 64 * MiB;
        c.sdhci_irqs[0] = 19;
        c.usb_base = 0x50200000;
        c.usb_irq = 23;
        c.audio_irqs[0] = 13;
        c.audio_irqs[1] = 14;
        c.h1_base = 0;
        /* hevc.ko's engine (xm-hevc, layout xm232), h265 SPI 24 */
        c.hevc_base = 0x21000000;
        c.hevc_irq = 24;
        c.hevc_layout = "xm232";
        c.osd_base = 0;
        c.isp2 = false;
        /* Isp.json: two SC2336 on xm_i2c bus 0, 0x30 and 0x32 */
        c.i2c2_base = 0;
        /* isp.ko's vicu_bayer_irq SPI 32 and bpu_hvgen_irq SPI 56,
         * vi_mu.ko's vi_sel SPI 57, isp.ko's mux_timer_irq SPI 58 */
        c.vimu = true;
        /* vb.ko's buffers, as VI, ISP and the HEVC engine are given them:
         * the MMZ (0x82300000 up) at 0x92300000 */
        c.ram_media_alias = 0x90000000;
        /* XmVtaMte.ko's vta_ip_base and vta_irq_num 59 (SPI 27) */
        c.vta_base = 0x22000000;
        c.vta_irq = 27;
        /* dma.ko's copy engine (Sofia's AI frame fetch), IRQ 47 (SPI 15) */
        c.dmac_irq = 15;
        c.vimu_irqs[0] = 32;
        c.vimu_irqs[1] = 56;
        c.vimu_irqs[2] = 57;
        c.vimu_irqs[3] = 58;
    }
    return &c;
}

static const XmSoCConfig *xm533_config(void)
{
    static XmSoCConfig c;

    if (!c.desc) {
        c = xm53x_v2_base("Xiongmai XM533 (XM530V300, \"qiandaohu\"; "
                          "Cortex-A5 stand-in A9, GIC, uMCTL2)");
        c.num_sdhci = 2;
        c.sdhci_bases[1] = 0x50200000;
        c.sdhci_irqs[1] = 42;
        /* ...and it is the card slot (sdio1_sd.ko), Wi-Fi the first */
        c.sd_slot = 1;
        c.usb_base = 0;
        /* XM530V300's own layout and lines: vicu_bayer_irq0 SPI 25,
         * vi_yuv_store SPI 27 / 28; no BPU, NR3D or second VICU line */
        c.isp2_layout = "xm533";
        c.hevc_layout = "xm533";
        c.isp2_store_lines_by_event = true;
        /* nn.ko's defaults: cnn_base 0x21500000, int_irq 75 (SPI 43), as
         * XM535's */
        c.nn_base = 0x21500000;
        c.nn_irq = 43;
        /* ive.ko's FFT engine: 0x21300000, IRQ 95 (SPI 63) */
        c.fft_base = 0x21300000;
        c.fft_irq = 63;
        {
            static const int irqs[XM_ISP2_IRQS] = { 25, -1, -1, -1, 27, 28, -1, -1, -1 };
            memcpy(c.isp2_irqs, irqs, sizeof(irqs));
        }
    }
    return &c;
}

typedef struct XmMachineState {
    MachineState parent_obj;
    char *flash_file;
    uint32_t sensor_id;         /* 0: the SoC config's */
    char *sensor;               /* NULL: the SoC's; "none"; or a QOM type */
    uint32_t sensor_addr;       /* with sensor_addr_set; else the SoC's */
    bool sensor_addr_set;
    int32_t ahd_chips;          /* with ahd_chips_set; else the SoC's */
    bool ahd_chips_set;
    Object *ahd0;               /* the first AHD receiver, for the VI */
    uint32_t sensor_ext;        /* 0x801e, 0x1ff: the model's default */
    uint32_t timer_clock;       /* SP804 Hz (SP805 / 256); 0: the SoC's */
    int32_t wifi_slot;          /* with wifi_slot_set: SDHCI with an SDIO card */
    bool wifi_slot_set;
    bool sensor_dvp;            /* the second sensor is on the DVP input */
} XmMachineState;

#define XM_MACHINE(obj) ((XmMachineState *)(obj))

static char *xm_machine_get_flash_file(Object *obj, Error **errp)
{
    return g_strdup(XM_MACHINE(obj)->flash_file);
}

static void xm_machine_set_flash_file(Object *obj, const char *value,
                                      Error **errp)
{
    XmMachineState *s = XM_MACHINE(obj);
    g_free(s->flash_file);
    s->flash_file = g_strdup(value);
}

static char *xm_machine_get_sensor_id(Object *obj, Error **errp)
{
    XmMachineState *s = XM_MACHINE(obj);

    /* the /EXT the setter took, so the value can be set back as is */
    return s->sensor_id && s->sensor_ext <= 0xff ?
        g_strdup_printf("%04x/%02x", s->sensor_id, s->sensor_ext) :
        g_strdup_printf("%04x", s->sensor_id);
}

static void xm_machine_set_sensor_id(Object *obj, const char *value,
                                     Error **errp)
{
    uint64_t v, ext = 0x1ff;
    const char *end;

    /* "cb3a", or "9b3a/00": the chip ID and the value of 0x801e, which
     * tells SmartSens variants apart (SC2336P / SC2337P) */
    if (qemu_strtou64(value, &end, 16, &v) || v > 0xffff ||
        (*end == '/' && (qemu_strtou64(end + 1, NULL, 16, &ext) || ext > 0xff)) ||
        (*end && *end != '/')) {
        error_setg(errp, "sensor-id: a 16-bit hex chip ID, e.g. cb3a or 9b3a/00");
        return;
    }
    XM_MACHINE(obj)->sensor_id = v;
    XM_MACHINE(obj)->sensor_ext = ext;
}

static bool xm_machine_get_sensor_dvp(Object *obj, Error **errp)
{
    return XM_MACHINE(obj)->sensor_dvp;
}

static void xm_machine_set_sensor_dvp(Object *obj, bool value, Error **errp)
{
    XM_MACHINE(obj)->sensor_dvp = value;
}

static char *xm_machine_get_sensor(Object *obj, Error **errp)
{
    return g_strdup(XM_MACHINE(obj)->sensor);
}

static void xm_machine_set_sensor(Object *obj, const char *value,
                                  Error **errp)
{
    XmMachineState *s = XM_MACHINE(obj);
    g_free(s->sensor);
    s->sensor = g_strdup(value);
}

static void xm_machine_get_sensor_addr(Object *obj, Visitor *v,
                                       const char *name, void *opaque,
                                       Error **errp)
{
    visit_type_uint32(v, name, &XM_MACHINE(obj)->sensor_addr, errp);
}

static void xm_machine_set_sensor_addr(Object *obj, Visitor *v,
                                       const char *name, void *opaque,
                                       Error **errp)
{
    uint32_t addr;

    if (!visit_type_uint32(v, name, &addr, errp)) {
        return;
    }
    if (!addr || addr > 0x7f) {
        /* 0 is the general call: every device on the bus answers it */
        error_setg(errp, "sensor-addr is a 7-bit I2C address, 1-0x7f");
        return;
    }
    XM_MACHINE(obj)->sensor_addr = addr;
    XM_MACHINE(obj)->sensor_addr_set = true;
}

/*
 * The board's sensor (and its identical twin, if any) on an I2C bus, or the
 * one sensor= and sensor-addr= name instead.  sensor-id picks the part of
 * the SoC's own model (hisi-smartsens).
 */
/* A DVR's AHD receivers: NVP6158C at 0x30.. or Techpoint at 0x44.., four
 * 1080p25 cameras each */
static void xm_attach_ahd(const XmSoCConfig *c, XmMachineState *ms, int bus,
                          I2CBus *i2c)
{
    int n, chips = ms->ahd_chips_set ? ms->ahd_chips : c->ahd_chips;

    if (c->ahd_bus != bus) {
        return;
    }
    for (n = 0; n < chips && n < 4; n++) {
        I2CSlave *d = c->ahd_type ?
            i2c_slave_create_simple(i2c, c->ahd_type, 0x44 + n) :
            i2c_slave_create_simple(i2c, "nvp6158", 0x30 + n);

        if (!n) {
            ms->ahd0 = OBJECT(d);
        }
    }
}

static void xm_machine_get_timer_clock(Object *obj, Visitor *v,
                                       const char *name, void *opaque,
                                       Error **errp)
{
    visit_type_uint32(v, name, &XM_MACHINE(obj)->timer_clock, errp);
}

static void xm_machine_set_timer_clock(Object *obj, Visitor *v,
                                       const char *name, void *opaque,
                                       Error **errp)
{
    visit_type_uint32(v, name, &XM_MACHINE(obj)->timer_clock, errp);
}

static void xm_machine_get_wifi_slot(Object *obj, Visitor *v,
                                     const char *name, void *opaque,
                                     Error **errp)
{
    XmMachineState *s = XM_MACHINE(obj);
    int32_t slot = s->wifi_slot_set ? s->wifi_slot : -1;

    visit_type_int32(v, name, &slot, errp);
}

static void xm_machine_set_wifi_slot(Object *obj, Visitor *v,
                                     const char *name, void *opaque,
                                     Error **errp)
{
    XmMachineState *s = XM_MACHINE(obj);
    int32_t slot;

    if (!visit_type_int32(v, name, &slot, errp)) {
        return;
    }
    s->wifi_slot = slot;
    s->wifi_slot_set = slot >= 0;
}

static void xm_machine_get_ahd_chips(Object *obj, Visitor *v,
                                     const char *name, void *opaque,
                                     Error **errp)
{
    visit_type_int32(v, name, &XM_MACHINE(obj)->ahd_chips, errp);
}

static void xm_machine_set_ahd_chips(Object *obj, Visitor *v,
                                     const char *name, void *opaque,
                                     Error **errp)
{
    if (visit_type_int32(v, name, &XM_MACHINE(obj)->ahd_chips, errp)) {
        XM_MACHINE(obj)->ahd_chips_set = true;
    }
}

char xm_regtrace_mode(void)
{
    if (!current_cpu) {
        return '-';
    }
    return (ARM_CPU(current_cpu)->env.uncached_cpsr & 0x1f) == 0x10 ? 'U' : 'K';
}

static void xm_attach_sensors(const XmSoCConfig *c, XmMachineState *ms,
                              I2CBus *bus, uint8_t busno)
{
    const char *type = ms->sensor ? ms->sensor : c->sensor_type;
    uint16_t id = ms->sensor_id ? ms->sensor_id : c->sensor_id;
    uint8_t addrs[2] = { c->sensor_addr, c->sensor_addr2 };

    if (!type || !strcmp(type, "none")) {
        return;
    }
    if (image_sensor_known(ms->sensor)) {   /* sensor= the catalogue's name */
        image_sensor_create_at(bus, ms->sensor,
                               ms->sensor_addr_set ? ms->sensor_addr : 0);
        return;
    }
    if (!object_class_dynamic_cast(object_class_by_name(type),
                                   TYPE_I2C_SLAVE)) {
        error_report("sensor=%s: not an I2C device model", type);
        exit(1);
    }
    if (ms->sensor_addr_set) {
        addrs[0] = ms->sensor_addr;
        addrs[1] = 0;
    } else if (ms->sensor) {
        addrs[1] = 0;           /* the twin is the SoC's own model */
    }
    for (int i = 0; i < 2 && (i == 0 || addrs[i]); i++) {
        I2CSlave *sns = i2c_slave_new(type, addrs[i]);

        if (id && !ms->sensor) {    /* hisi-smartsens: which SC part */
            qdev_prop_set_uint8(DEVICE(sns), "id_high", id >> 8);
            qdev_prop_set_uint8(DEVICE(sns), "id_low", id & 0xff);
            if (ms->sensor_id && ms->sensor_ext <= 0xff) {
                qdev_prop_set_uint8(DEVICE(sns), "reg_801e", ms->sensor_ext);
            }
        }
        if (!strcmp(type, "hisi-smartsens")) {
            qdev_prop_set_uint8(DEVICE(sns), "bus", busno);
        }
        i2c_slave_realize_and_unref(sns, bus, &error_fatal);
    }
}

/*
 * The sensors' clock: a pad muxed to MCLK (xm-gpio) and the divider
 * (xm-sysctl).  Without it a part answers no address, as on the camera.
 * Models without an "mclk" input stay clocked.
 */
static void xm_clock_sensors(DeviceState *sys, DeviceState *gpio,
                             I2CBus **buses, int num_buses)
{
    int line = 0;

    qdev_connect_gpio_out_named(gpio, "mclk", 0,
                                qdev_get_gpio_in_named(sys, "mclk-pad", 0));
    for (int i = 0; i < num_buses; i++) {
        BusChild *kid;

        QTAILQ_FOREACH(kid, &BUS(buses[i])->children, sibling) {
            if (object_property_find(OBJECT(kid->child), "mclk[0]")) {
                qdev_connect_gpio_out_named(sys, "mclk", line++,
                    qdev_get_gpio_in_named(kid->child, "mclk", 0));
            }
        }
    }
}

/* sensor-dvp=on: the board's second sensor is wired to the DVP pads (the
 * X2-WQ2, some X6C-WEQ), which it drives while it streams in a DVP mode */
static void xm_wire_dvp(const XmSoCConfig *c, DeviceState *gpio,
                        I2CBus **buses, int num_buses)
{
    for (int i = 0; i < num_buses; i++) {
        BusChild *kid;

        QTAILQ_FOREACH(kid, &BUS(buses[i])->children, sibling) {
            if (c->sensor_addr2 && c->gpio_pads > 237 &&
                object_dynamic_cast(OBJECT(kid->child), "hisi-smartsens") &&
                I2C_SLAVE(kid->child)->address == c->sensor_addr2) {
                qdev_connect_gpio_out_named(kid->child, "dvp", 0,
                    qdev_get_gpio_in_named(gpio, "dvp", 0));
                return;
            }
        }
    }
    error_report("sensor-dvp: this board has no second SmartSens sensor or "
                 "no DVP pads");
    exit(1);
}

/*
 * REG_SC_REMAP: address 0 is the boot flash until the guest asks for RAM
 * there, which the kernel does to plant CPU1's trampoline.
 */
static void xm_remap(void *opaque, int n, int level)
{
    memory_region_set_enabled(opaque, level);
}

/*
 * A flash boot runs with EL3 (the 2023+ U-Boots write NSACR), and U-Boot
 * leaves CPU0 in secure SVC for the kernel.  arm_set_cpu_on() at EL1 would
 * start CPU1 non-secure instead: its GIC bank and CPU0's then disagree on
 * interrupt groups, the IPIs between them are lost, and the kernel stalls
 * once both CPUs are up.  CPU1 starts in the security state CPU0 is in.
 */
static ARMCPU *xm_cpu0;

static int xm_cpu1_target_el(void)
{
    if (xm_cpu0 && arm_feature(&xm_cpu0->env, ARM_FEATURE_EL3) &&
        !(xm_cpu0->env.cp15.scr_el3 & SCR_NS)) {
        return 3;   /* secure SVC: what a reset leaves an AArch32 core in */
    }
    return 1;
}

/*
 * REG_CPU1_SOFT_RST: CPU1 leaves reset at PC 0, in the state CPU0 runs in
 * (SVC; secure or not as CPU0 is, see above).
 */
static void xm_cpu1_on(CPUState *cs, run_on_cpu_data data)
{
    const int ret = arm_set_cpu_on(arm_cpu_mp_affinity(ARM_CPU(cs)),
                                   0, 0, xm_cpu1_target_el(), false);

    if (ret != QEMU_ARM_POWERCTL_RET_SUCCESS) {
        qemu_log_mask(LOG_GUEST_ERROR, "xm: CPU1 release failed (%d)\n", ret);
    }
}

static void xm_cpu1_reset(void *opaque, int n, int level)
{
    ARMCPU *cpu1 = ARM_CPU(opaque);
    const uint64_t mpidr = arm_cpu_mp_affinity(cpu1);
    int ret;

    if (level) {
        ret = arm_set_cpu_off(mpidr);
        if (ret != QEMU_ARM_POWERCTL_RET_SUCCESS &&
            ret != QEMU_ARM_POWERCTL_IS_OFF) {
            qemu_log_mask(LOG_GUEST_ERROR, "xm: CPU1 hold failed (%d)\n", ret);
        }
        return;
    }
    ret = arm_set_cpu_on(mpidr, 0, 0, xm_cpu1_target_el(), false);
    if (ret == QEMU_ARM_POWERCTL_ALREADY_ON) {
        /*
         * Hold and release are two back-to-back register writes, and the
         * power-off a hold asks for runs later, on CPU1 itself.  A release
         * that finds CPU1 still on queues behind that power-off on the same
         * CPU, so it lands once CPU1 really is off.
         */
        async_run_on_cpu(CPU(cpu1), xm_cpu1_on, RUN_ON_CPU_NULL);
    } else if (ret != QEMU_ARM_POWERCTL_RET_SUCCESS) {
        qemu_log_mask(LOG_GUEST_ERROR, "xm: CPU1 release failed (%d)\n", ret);
    }
}

/*
 * Flash boot on XM530: U-Boot is linked at the text alias (0x08000000) and
 * is not position-independent across its relocation -- it returns into the
 * relocated copy at "here + reloc_off", which only lands if it was already
 * running at its link address.  So on silicon the CPU starts there, which
 * points at a mask ROM jumping to flash; nothing documents it, and the
 * U-Boot is the evidence.  Without -kernel, reset starts CPU0 there.
 */
static hwaddr xm_flash_boot_pc;

static void xm_flash_boot_reset(void *opaque)
{
    CPUState *cs = CPU(opaque);

    cpu_reset(cs);
    cpu_set_pc(cs, xm_flash_boot_pc);
}

/*
 * The SP804 on the later XM53x parts latches its count.  The XM530V200
 * kernel's clocksource writes TimerControl with bit 8 set (0x1C2), waits for
 * bit 8 to read back clear, then reads the snapshot at +0x1C and inverts
 * it.  A stock SP804 has no such bit or register: bit 8 stays set, the
 * kernel gives up after six polls, and +0x1C reads 0 -- the clock never
 * moves and the kernel prints nothing.  This window sits over each timer's
 * control and snapshot words (timer 1's at +0x28 / +0x3C likewise) and
 * forwards the rest to the stock model.
 */
#define XM_SP804_LATCH  (1u << 8)

typedef struct XmSp804Latch {
    MemoryRegion iomem;
    MemoryRegion *timer;
    uint32_t snap[2];
} XmSp804Latch;

static uint64_t xm_sp804_latch_read(void *opaque, hwaddr offset,
                                    unsigned size)
{
    XmSp804Latch *l = opaque;
    int n = offset >= 0x20;
    hwaddr reg = offset & 0x1f;
    uint64_t val = 0;

    if (reg == 0x1c) {
        return l->snap[n];
    }
    memory_region_dispatch_read(l->timer, offset, &val, MO_32,
                                MEMTXATTRS_UNSPECIFIED);
    return val;
}

static void xm_sp804_latch_write(void *opaque, hwaddr offset, uint64_t val,
                                 unsigned size)
{
    XmSp804Latch *l = opaque;
    int n = offset >= 0x20;
    hwaddr reg = offset & 0x1f;

    if (reg == 0x1c) {
        return;
    }
    if (reg == 0x08 && (val & XM_SP804_LATCH)) {
        uint64_t count = 0, ctrl = 0;

        memory_region_dispatch_read(l->timer, offset - 0x08 + 0x04, &count,
                                    MO_32, MEMTXATTRS_UNSPECIFIED);
        l->snap[n] = count;
        val &= ~XM_SP804_LATCH;
        /* The stock model reloads on every control write; a latch request
         * that leaves the control bits as they are must not restart it. */
        memory_region_dispatch_read(l->timer, offset, &ctrl, MO_32,
                                    MEMTXATTRS_UNSPECIFIED);
        if (ctrl == val) {
            return;
        }
    }
    memory_region_dispatch_write(l->timer, offset, val, MO_32,
                                 MEMTXATTRS_UNSPECIFIED);
}

static const MemoryRegionOps xm_sp804_latch_ops = {
    .read = xm_sp804_latch_read,
    .write = xm_sp804_latch_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

/*
 * Beneath every model, the peripheral space (0x10000000-0x5fffffff): an
 * access that no model takes reads 0 and drops writes, as QEMU's unassigned
 * memory does, but is logged (-d unimp). On silicon most such addresses are
 * an external abort, so a driver that reaches one is wrong even when it
 * works here.
 */
static uint64_t xm_unassigned_read(void *opaque, hwaddr offset, unsigned size)
{
    qemu_log_mask(LOG_UNIMP, "xm-unassigned: read%u 0x%08" HWADDR_PRIx "\n",
                  size * 8, 0x10000000 + offset);
    return 0;
}

static void xm_unassigned_write(void *opaque, hwaddr offset, uint64_t value,
                                unsigned size)
{
    qemu_log_mask(LOG_UNIMP, "xm-unassigned: write%u 0x%08" HWADDR_PRIx
                  " = 0x%" PRIx64 "\n", size * 8, 0x10000000 + offset, value);
}

static const MemoryRegionOps xm_unassigned_ops = {
    .read = xm_unassigned_read,
    .write = xm_unassigned_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,     /* wider ones are split and logged */
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

/* Secondaries wait for REG_CPU1_SOFT_RST, never for boot.c's pen: at 0 it
 * would overwrite the trampoline the kernel writes there itself. */
static void xm_write_secondary_boot(ARMCPU *cpu,
                                    const struct arm_boot_info *info)
{
}

static void xm_reset_secondary(ARMCPU *cpu, const struct arm_boot_info *info)
{
}

static void xiongmai_common_init(MachineState *machine, const XmSoCConfig *c)
{
    DeviceState *sys = NULL;
    I2CBus *sensor_bus[2];
    int num_sensor_buses = 0;
    static struct arm_boot_info binfo;
    MemoryRegion *sysmem = get_system_memory();
    const int smp_cpus = machine->smp.cpus;
    qemu_irq pic[XM_MAX_IRQ];
    ARMCPU *cpus[2] = { NULL };
    ARMCPU *cpu;
    int n;
    MemoryRegion *unassigned = g_new(MemoryRegion, 1);

    memory_region_init_io(unassigned, NULL, &xm_unassigned_ops, NULL,
                          "xm-unassigned", 0x50000000);
    memory_region_add_subregion_overlap(sysmem, 0x10000000, unassigned, -1000);

    for (n = 0; n < smp_cpus; n++) {
        Object *o = object_new(machine->cpu_type);
        /*
         * -kernel enters the vendor kernel in SVC with no secure world.  A
         * flash boot keeps EL3, as the A5 has it: the 2023+ U-Boots write
         * NSACR in start.S to open the FPU, which is UNDEF without it, and
         * die on the exception before printing a byte.
         */
        if (object_property_find(o, "has_el3")) {
            object_property_set_bool(o, "has_el3",
                                     XM_MACHINE(machine)->flash_file != NULL,
                                     &error_fatal);
        }
        /*
         * The stand-in A9 lacks the A5's VFPv4: MVFR1.SIMDFMAC is 0 on the
         * A9 (0x01111111) and 1 on the A5 (0x11111111).  The vendor Sofia
         * on the second-generation parts uses VFMA, an Illegal instruction
         * on a plain A9.  Only the -cpu default (an A9) is touched.
         */
        if (!strcmp(machine->cpu_type, ARM_CPU_TYPE_NAME("cortex-a9"))) {
            ARM_CPU(o)->isar.mvfr1 = 0x11111111;
        }
        if (object_property_find(o, "reset-cbar")) {
            object_property_set_int(o, "reset-cbar", c->mpcore_base,
                                    &error_fatal);
        }
        /* CPU1 waits for REG_CPU1_SOFT_RST, as on silicon. */
        if (n > 0) {
            object_property_set_bool(o, "start-powered-off", true,
                                     &error_fatal);
        }
        qdev_realize(DEVICE(o), NULL, &error_fatal);
        cpus[n] = ARM_CPU(o);
    }
    cpu = cpus[0];
    xm_cpu0 = cpu;

    memory_region_add_subregion(sysmem, c->ram_base, machine->ram);
    if (c->ram_media_alias) {
        MemoryRegion *alias = g_new(MemoryRegion, 1);

        memory_region_init_alias(alias, NULL, "xm.ram-media", machine->ram, 0,
                                 memory_region_size(machine->ram));
        memory_region_add_subregion(sysmem, c->ram_media_alias, alias);
    }

    if (c->sram_size) {
        MemoryRegion *sram = g_new(MemoryRegion, 1);
        memory_region_init_ram(sram, NULL, "xiongmai.sram", c->sram_size,
                               &error_fatal);
        memory_region_add_subregion(sysmem, c->sram_base, sram);
    }

    if (c->mpcore_base) {
        DeviceState *mp = qdev_new("a9mpcore_priv");
        SysBusDevice *mpbus = SYS_BUS_DEVICE(mp);

        qdev_prop_set_uint32(mp, "num-cpu", smp_cpus);
        qdev_prop_set_uint32(mp, "num-irq", c->num_spi + 32);
        sysbus_realize_and_unref(mpbus, &error_fatal);
        sysbus_mmio_map(mpbus, 0, c->mpcore_base);
        /* Outputs grouped per kind: IRQ 0..N-1, FIQ N..2N-1, ... */
        for (n = 0; n < smp_cpus; n++) {
            sysbus_connect_irq(mpbus, n,
                qdev_get_gpio_in(DEVICE(cpus[n]), ARM_CPU_IRQ));
            sysbus_connect_irq(mpbus, n + smp_cpus,
                qdev_get_gpio_in(DEVICE(cpus[n]), ARM_CPU_FIQ));
            sysbus_connect_irq(mpbus, n + 2 * smp_cpus,
                qdev_get_gpio_in(DEVICE(cpus[n]), ARM_CPU_VIRQ));
            sysbus_connect_irq(mpbus, n + 3 * smp_cpus,
                qdev_get_gpio_in(DEVICE(cpus[n]), ARM_CPU_VFIQ));
        }
        for (n = 0; n < c->num_spi; n++) {
            pic[n] = qdev_get_gpio_in(mp, n);
        }
    } else {
        /* PL190-layout VIC: the vendor entry macro reads IRQSTATUS at +0
         * and nothing else, and init writes INTENCLEAR/INTSELECT/
         * SOFTINTCLEAR at the PL190 offsets (REG_INTC_* in platform.h). */
        DeviceState *vic = sysbus_create_varargs("pl190", c->vic_base,
                qdev_get_gpio_in(DEVICE(cpu), ARM_CPU_IRQ),
                qdev_get_gpio_in(DEVICE(cpu), ARM_CPU_FIQ),
                NULL);
        for (n = 0; n < 32; n++) {
            pic[n] = qdev_get_gpio_in(vic, n);
        }
    }

    if (c->l2x0_base) {
        sysbus_create_simple("l2x0", c->l2x0_base, NULL);
    }

    if (c->sys_base) {
        sys = qdev_new("xm-sysctl");
        qdev_prop_set_uint32(sys, "rsten-offset", c->sys_rsten);
        qdev_prop_set_uint32(sys, "rst-offset", c->sys_rst);
        qdev_prop_set_uint32(sys, "pll-lock-mask", c->sys_pll_lock_mask);
        qdev_prop_set_uint32(sys, "pll-lock31-mask", c->sys_pll_lock31_mask);
        qdev_prop_set_uint32(sys, "read-or-offset", c->sys_read_or_offset);
        qdev_prop_set_uint32(sys, "read-or", c->sys_read_or);
        qdev_prop_set_uint32(sys, "remap-offset", c->sys_remap);
        qdev_prop_set_uint32(sys, "cpu1-offset", c->sys_cpu1_rst);
        qdev_prop_set_uint32(sys, "lock-size", c->sys_lock_size);
        qdev_prop_set_uint32(sys, "mclk-div-offset", c->mclk_div);
        if (c->num_sys_init) {
            QList *offs = qlist_new(), *vals = qlist_new();
            for (n = 0; n < c->num_sys_init; n++) {
                qlist_append_int(offs, c->sys_init_offsets[n]);
                qlist_append_int(vals, c->sys_init_values[n]);
            }
            qdev_prop_set_array(sys, "init-offsets", offs);
            qdev_prop_set_array(sys, "init-values", vals);
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(sys), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(sys), 0, c->sys_base);
    }

    if (c->ddrc_base) {
        DeviceState *ddrc = qdev_new("xm-ddrc");
        QList *done = qlist_new();

        for (n = 0; n < c->num_ddrc_done; n++) {
            qlist_append_int(done, c->ddrc_done[n]);
        }
        qdev_prop_set_array(ddrc, "done-offsets", done);
        if (c->ddrc_mirror) {
            QList *m = qlist_new(), *mo = qlist_new();

            qlist_append_int(m, c->ddrc_mirror);
            qlist_append_int(mo, c->ddrc_mirror_of);
            qdev_prop_set_array(ddrc, "mirror-reads", m);
            qdev_prop_set_array(ddrc, "mirror-of", mo);
        }
        qdev_prop_set_uint32(ddrc, "bank-size", c->ddrc_bank_size);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(ddrc), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(ddrc), 0, c->ddrc_base);
    }
    if (c->umctl2_base) {
        sysbus_create_simple("xm-umctl2", c->umctl2_base, NULL);
    }

    for (n = 0; n < c->num_uarts; n++) {
        pl011_create(c->uart_bases[n], pic[c->uart_irqs[n]], serial_hd(n));
    }

    for (n = 0; n < c->num_timers; n++) {
        DeviceState *t = qdev_new("sp804");
        const uint32_t freq = XM_MACHINE(machine)->timer_clock ?
                              XM_MACHINE(machine)->timer_clock : c->timer_freq;

        qdev_prop_set_uint32(t, "freq0", freq);
        qdev_prop_set_uint32(t, "freq1", freq);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(t), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(t), 0, c->timer_bases[n]);
        sysbus_connect_irq(SYS_BUS_DEVICE(t), 0, pic[c->timer_irqs[n]]);
        if (c->timer_latch) {
            XmSp804Latch *l = g_new0(XmSp804Latch, 1);

            l->timer = sysbus_mmio_get_region(SYS_BUS_DEVICE(t), 0);
            memory_region_init_io(&l->iomem, NULL, &xm_sp804_latch_ops,
                                  l, "xm-sp804-latch", 0x40);
            memory_region_add_subregion_overlap(sysmem, c->timer_bases[n],
                                                &l->iomem, 1);
        }
    }

    if (c->sfc_base) {
        XmMachineState *ms = XM_MACHINE(machine);
        DeviceState *sfc = qdev_new("xm-sfc");
        if (ms->flash_file) {
            qdev_prop_set_string(sfc, "flash-file", ms->flash_file);
        }
        qdev_prop_set_uint32(sfc, "version", c->sfc_version ? c->sfc_version : 1);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(sfc), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(sfc), 0, c->sfc_base);
        sysbus_mmio_map(SYS_BUS_DEVICE(sfc), 1, c->sfc_window);

        if (c->sfc_window && c->sys_remap && sys) {
            MemoryRegion *win = sysbus_mmio_get_region(SYS_BUS_DEVICE(sfc), 1);
            MemoryRegion *boot = g_new(MemoryRegion, 1);
            MemoryRegion *low = g_new(MemoryRegion, 1);
            const uint64_t span = MIN(memory_region_size(win),
                                      memory_region_size(machine->ram));

            memory_region_init_alias(boot, NULL, "xiongmai.boot-alias", win, 0,
                                     memory_region_size(win));
            memory_region_add_subregion(sysmem, 0, boot);
            /* Remapped, address 0 is DDR itself, as REG_SC_REMAP is on the
             * HiSilicon parts these were templated on: what the kernel
             * writes there is what CPU1 fetches, and is in DDR too. */
            memory_region_init_alias(low, NULL, "xiongmai.remap-ddr",
                                     machine->ram, 0, span);
            memory_region_add_subregion_overlap(sysmem, 0, low, 1);
            memory_region_set_enabled(low, false);
            qdev_connect_gpio_out_named(sys, "remap", 0,
                                        qemu_allocate_irq(xm_remap, low, 0));
        }
        if (c->sfc_text_alias) {
            MemoryRegion *win = sysbus_mmio_get_region(SYS_BUS_DEVICE(sfc), 1);
            MemoryRegion *text = g_new(MemoryRegion, 1);

            memory_region_init_alias(text, NULL, "xiongmai.text-alias", win, 0,
                                     memory_region_size(win));
            memory_region_add_subregion(sysmem, c->sfc_text_alias, text);
            if (!machine->kernel_filename) {
                xm_flash_boot_pc = c->sfc_text_alias;
            }
        }
        if (c->flash_entry && !machine->kernel_filename) {
            xm_flash_boot_pc = c->flash_entry;
        }
    }

    if (sys && c->sys_cpu1_rst && smp_cpus > 1) {
        qdev_connect_gpio_out_named(sys, "cpu1-reset", 0,
                                    qemu_allocate_irq(xm_cpu1_reset, cpus[1], 0));
    }

    if (c->mac_base) {
        DeviceState *mac = qdev_new("xm-dwmac");
        qemu_configure_nic_device(mac, true, NULL);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(mac), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(mac), 0, c->mac_base);
        sysbus_connect_irq(SYS_BUS_DEVICE(mac), 0, pic[c->mac_irq]);
    }

    if (XM_MACHINE(machine)->wifi_slot_set &&
        XM_MACHINE(machine)->wifi_slot >= c->num_sdhci) {
        error_report("wifi-slot=%d: this SoC has %d SDHCI(s)",
                     XM_MACHINE(machine)->wifi_slot, c->num_sdhci);
        exit(1);
    }
    for (n = 0; n < c->num_sdhci; n++) {
        DeviceState *sd = qdev_new("generic-sdhci");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(sd), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(sd), 0, c->sdhci_bases[n]);
        sysbus_connect_irq(SYS_BUS_DEVICE(sd), 0, pic[c->sdhci_irqs[n]]);

        /* the first SD drive goes in the board's card slot */
        DriveInfo *di = drive_get(IF_SD, 0, n == c->sd_slot ? 0 :
                                  n == 0 ? c->sd_slot : n);
        if (XM_MACHINE(machine)->wifi_slot_set &&
            n == XM_MACHINE(machine)->wifi_slot) {
            /*
             * An SDIO card for the slot's host (xm_v200_sdio_wifi): the
             * WS73 model stands in, the boards' SSV6020 is not modelled.
             */
            DeviceState *card;

            if (di) {
                error_report("wifi-slot=%d: that SDHCI already has the SD "
                             "drive of -drive if=sd,index=%d",
                             n, n == c->sd_slot ? 0 : n == 0 ? c->sd_slot : n);
                exit(1);
            }
            if (!object_class_by_name("ws73-sdio")) {
                error_report("wifi-slot: this build has no ws73-sdio");
                exit(1);
            }
            card = qdev_new("ws73-sdio");
            qemu_configure_nic_device(card, true, NULL);
            object_property_add_child(OBJECT(machine), "sdio-card",
                                      OBJECT(card));
            qdev_realize_and_unref(card, qdev_get_child_bus(sd, "sd-bus"),
                                   &error_fatal);
        } else if (di) {
            DeviceState *card = qdev_new(TYPE_SD_CARD);
            qdev_prop_set_drive_err(card, "drive", blk_by_legacy_dinfo(di),
                                    &error_fatal);
            qdev_realize_and_unref(card, qdev_get_child_bus(sd, "sd-bus"),
                                   &error_fatal);
        }
    }

    for (n = 0; n < 2; n++) {
        hwaddr base = n ? c->usb2_base : c->usb_base;
        DeviceState *usb;

        if (!base) {
            continue;
        }
        usb = qdev_new("dwc2-usb");
        if (c->usb_ghwcfg2) {
            qdev_prop_set_uint32(usb, "ghwcfg2", c->usb_ghwcfg2);
            /* NumHstChnl, less one */
            qdev_prop_set_uint32(usb, "host-channels",
                                 extract32(c->usb_ghwcfg2, 14, 4) + 1);
        }
        if (c->usb_ghwcfg4) {
            qdev_prop_set_uint32(usb, "ghwcfg4", c->usb_ghwcfg4);
        }
        object_property_add_const_link(OBJECT(usb), "dma-mr",
                                       OBJECT(sysmem));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(usb), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(usb), 0, base);
        sysbus_connect_irq(SYS_BUS_DEVICE(usb), 0,
                           pic[n ? c->usb2_irq : c->usb_irq]);
    }

    if (c->i2c_base) {
        DeviceState *i2c = sysbus_create_simple("xm-i2c", c->i2c_base, NULL);

        xm_attach_sensors(c, XM_MACHINE(machine),
                          I2C_BUS(qdev_get_child_bus(i2c, "i2c")), 0);
        sensor_bus[num_sensor_buses++] =
            I2C_BUS(qdev_get_child_bus(i2c, "i2c"));
    }
    if (c->codec_i2c_base) {
        DeviceState *i2c = qdev_new("xm-i2c");
        I2CSlave *codec = i2c_slave_new("xm-sensor", c->codec_addr);

        sysbus_realize_and_unref(SYS_BUS_DEVICE(i2c), &error_fatal);
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(i2c), 0, c->codec_i2c_base, 1);
        qdev_prop_set_uint8(DEVICE(codec), "addr-bytes", 1);
        qdev_prop_set_string(DEVICE(codec), "regs", c->codec_regs);
        i2c_slave_realize_and_unref(codec,
                                    I2C_BUS(qdev_get_child_bus(i2c, "i2c")),
                                    &error_fatal);
    }
    if (c->i2c1_base) {
        /* over the bus-1.. placeholder regbank */
        DeviceState *i2c = qdev_new("xm-i2c");

        sysbus_realize_and_unref(SYS_BUS_DEVICE(i2c), &error_fatal);
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(i2c), 0, c->i2c1_base, 1);
        xm_attach_ahd(c, XM_MACHINE(machine), 1,
                      I2C_BUS(qdev_get_child_bus(i2c, "i2c")));
    }
    if (c->i2c2_base) {
        /* over the bus-1.. placeholder regbank */
        DeviceState *i2c = qdev_new("xm-i2c");

        sysbus_realize_and_unref(SYS_BUS_DEVICE(i2c), &error_fatal);
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(i2c), 0, c->i2c2_base, 1);
        xm_attach_sensors(c, XM_MACHINE(machine),
                          I2C_BUS(qdev_get_child_bus(i2c, "i2c")),
                          (c->i2c2_base >> 12) & 0xf);
        sensor_bus[num_sensor_buses++] =
            I2C_BUS(qdev_get_child_bus(i2c, "i2c"));
        xm_attach_ahd(c, XM_MACHINE(machine), 2,
                      I2C_BUS(qdev_get_child_bus(i2c, "i2c")));
    }

    if (c->audio_base) {
        DeviceState *au = qdev_new("xm-audio");

        if (c->audio_chunk) {
            qdev_prop_set_uint32(au, "chunk", c->audio_chunk);
        }
        if (c->audio_layout) {
            qdev_prop_set_string(au, "layout", c->audio_layout);
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(au), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(au), 0, c->audio_base);
        for (n = 0; n < ARRAY_SIZE(c->audio_irqs); n++) {
            if (c->audio_irqs[n]) {
                sysbus_connect_irq(SYS_BUS_DEVICE(au), n,
                                   pic[c->audio_irqs[n]]);
            }
        }
    }
    if (c->nn_base) {
        sysbus_create_simple("xm-nn", c->nn_base, pic[c->nn_irq]);
    }
    if (c->vo_base) {
        sysbus_create_simple("xm-vo", c->vo_base, pic[c->vo_irq]);
    }
    if (c->fft_base) {
        sysbus_create_simple("xm-fft", c->fft_base, pic[c->fft_irq]);
    }
    if (c->jpeg_base) {
        DeviceState *jpeg = qdev_new("xm-jpeg");

        if (c->jpeg_layout) {
            qdev_prop_set_string(jpeg, "layout", c->jpeg_layout);
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(jpeg), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(jpeg), 0, c->jpeg_base);
        sysbus_connect_irq(SYS_BUS_DEVICE(jpeg), 0, pic[c->jpeg_irq]);
    }

    if (c->hevc_base) {
        DeviceState *hevc = qdev_new("xm-hevc");
        if (c->hevc_layout) {
            qdev_prop_set_string(hevc, "layout", c->hevc_layout);
        }

        sysbus_realize_and_unref(SYS_BUS_DEVICE(hevc), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(hevc), 0, c->hevc_base);
        sysbus_mmio_map(SYS_BUS_DEVICE(hevc), 1, c->hevc_base + 0x10000);
        sysbus_connect_irq(SYS_BUS_DEVICE(hevc), 0, pic[c->hevc_irq]);
    }
    if (c->osd_base) {
        DeviceState *osd = qdev_new("xm-osd");

        qdev_prop_set_bit(osd, "swap12", c->osd_swap12);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(osd), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(osd), 0, c->osd_base);
        sysbus_connect_irq(SYS_BUS_DEVICE(osd), 0, pic[c->osd_irq]);
    }
    if (c->isp2) {
        DeviceState *isp = qdev_new("xm-isp2");
        const int *isp2_irqs = c->isp2_irqs;

        if (c->isp2_layout) {
            qdev_prop_set_string(isp, "layout", c->isp2_layout);
        }
        if (c->isp2_store_lines_by_event) {
            qdev_prop_set_uint32(isp, "store-lines", 0);
        }
        if (c->isp2_store_one_line) {
            qdev_prop_set_uint32(isp, "store-lines", 1);
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(isp), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(isp), 0, 0x30000000);
        sysbus_mmio_map(SYS_BUS_DEVICE(isp), 1, 0x32000000);
        sysbus_mmio_map(SYS_BUS_DEVICE(isp), 2, 0x34000000);
        for (n = 0; n < XM_ISP2_IRQS; n++) {
            if (isp2_irqs[n] >= 0) {
                sysbus_connect_irq(SYS_BUS_DEVICE(isp), n, pic[isp2_irqs[n]]);
            }
        }
    }
    if (c->vta_base) {
        sysbus_create_simple("xm-vta", c->vta_base, pic[c->vta_irq]);
    }
    if (c->dmac_irq) {
        DeviceState *dmac = qdev_new("xm-dmac");

        sysbus_realize_and_unref(SYS_BUS_DEVICE(dmac), &error_fatal);
        /* over the "xm-dma" placeholder regbank */
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dmac), 0, 0x20020000, 1);
        sysbus_connect_irq(SYS_BUS_DEVICE(dmac), 0, pic[c->dmac_irq]);
    }
    if (c->vimu) {
        DeviceState *vimu = qdev_new("xm-vimu");

        sysbus_realize_and_unref(SYS_BUS_DEVICE(vimu), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(vimu), 0, 0x30000000);
        for (n = 0; n < ARRAY_SIZE(c->vimu_irqs); n++) {
            sysbus_connect_irq(SYS_BUS_DEVICE(vimu), n, pic[c->vimu_irqs[n]]);
        }
    }
    if (c->vi_base) {
        DeviceState *vi = qdev_new("xm-vi");

        qdev_prop_set_string(vi, "soc", c->vi_layout);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(vi), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(vi), 0, c->vi_base);
        for (n = 0; n < c->vi_irqs; n++) {
            sysbus_connect_irq(SYS_BUS_DEVICE(vi), n, pic[c->vi_irq + n]);
        }
        for (n = 0; n < c->isp_irqs; n++) {
            sysbus_connect_irq(SYS_BUS_DEVICE(vi), 4 + n, pic[c->isp_irq + n]);
        }
    }

    if (c->h1_base) {
        DeviceState *h1 = qdev_new("xm-h1");

        if (c->h1_max_width) {
            qdev_prop_set_uint32(h1, "max-width", c->h1_max_width);
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(h1), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(h1), 0, c->h1_base);
        sysbus_connect_irq(SYS_BUS_DEVICE(h1), 0, pic[c->h1_irq]);
    }

    if (c->gpio_base) {
        /* A named child, so qtest and a board can reach its input lines at
         * /machine/xm-gpio, whichever of the two layouts the part has. */
        DeviceState *gpio = qdev_new(c->gpio_type ? c->gpio_type : "xm-gpio");

        object_property_add_child(OBJECT(machine), "xm-gpio", OBJECT(gpio));
        if (c->gpio_pads) {
            qdev_prop_set_uint32(gpio, "pads", c->gpio_pads);
        }
        if (c->gpio_adc_off) {
            qdev_prop_set_uint32(gpio, "adc-offset", c->gpio_adc_off);
        }
        if (c->eeprom_scl) {
            qdev_prop_set_uint32(gpio, "i2c-scl", c->eeprom_scl);
            qdev_prop_set_uint32(gpio, "i2c-sda", c->eeprom_sda);
        }
        if (c->mclk_div) {
            qdev_prop_set_uint32(gpio, "mclk-pad", c->mclk_pad);
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(gpio), &error_fatal);
        if (c->mclk_div) {
            xm_clock_sensors(sys, gpio, sensor_bus, num_sensor_buses);
        }
        if (XM_MACHINE(machine)->sensor_dvp) {
            xm_wire_dvp(c, gpio, sensor_bus, num_sensor_buses);
        }
        if (c->eeprom_scl) {
            /* AT24C16: 2 KiB as eight 256-byte slaves, 0x50..0x57 */
            I2CBus *bus = I2C_BUS(qdev_get_child_bus(gpio, "i2c"));

            for (n = 0; n < 8; n++) {
                at24c_eeprom_init(bus, 0x50 + n, 256);
            }
        }
        sysbus_mmio_map(SYS_BUS_DEVICE(gpio), 0, c->gpio_base);
        if (c->ptz_pads[0]) {
            DeviceState *head = qdev_new(TYPE_XM_PTZ_HEAD);

            object_property_add_child(OBJECT(machine), "ptz-head",
                                      OBJECT(head));
            qdev_realize_and_unref(head, NULL, &error_fatal);
            for (n = 0; n < ARRAY_SIZE(c->ptz_pads); n++) {
                qdev_connect_gpio_out(gpio, c->ptz_pads[n],
                                      qdev_get_gpio_in(head, n));
            }
        }
        /* Pulled-up inputs: an idle active-low button reads high. */
        for (n = 0; n < c->num_gpio_high; n++) {
            qemu_set_irq(qdev_get_gpio_in(gpio, c->gpio_high[n]), 1);
        }
    }

    if (c->wdt_base) {
        Clock *wdt_clk = clock_new(OBJECT(machine), "wdt-clk");
        clock_set_hz(wdt_clk, XM_MACHINE(machine)->timer_clock ?
                              XM_MACHINE(machine)->timer_clock / 256 :
                              c->wdt_freq);
        /* The SP805 identity, not the CMSDK one: Linux's sp805_wdt binds
         * on the AMBA ID, and that driver is what gives /dev/watchdog. */
        DeviceState *wdt = qdev_new("arm-sp805");
        qdev_connect_clock_in(wdt, "WDOGCLK", wdt_clk);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(wdt), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(wdt), 0, c->wdt_base);
    }

    if (c->rtc2_base) {
        DeviceState *rtc = qdev_new("xm-rtc2");

        sysbus_realize_and_unref(SYS_BUS_DEVICE(rtc), &error_fatal);
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(rtc), 0, c->rtc2_base, 1);
    }
    if (c->vc8000d_base) {
        sysbus_create_simple("xm-vc8000d", c->vc8000d_base, pic[52]);
    }
    if (c->dvr_vi_base) {
        DeviceState *vi = qdev_new("xm-dvr-vi");

        qdev_prop_set_uint32(vi, "layout", c->dvr_layout);
        if (c->dvr_vi_vports && XM_MACHINE(machine)->ahd0 &&
            object_dynamic_cast(XM_MACHINE(machine)->ahd0, TYPE_XM_AHD)) {
            qdev_prop_set_uint32(vi, "vports", c->dvr_vi_vports);
            object_property_set_link(OBJECT(vi), "ahd",
                                     XM_MACHINE(machine)->ahd0, &error_fatal);
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(vi), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(vi), 0, c->dvr_vi_base);
        sysbus_connect_irq(SYS_BUS_DEVICE(vi), 0, pic[c->dvr_vi_irqs[0]]);
        sysbus_connect_irq(SYS_BUS_DEVICE(vi), 1, pic[c->dvr_vi_irqs[1]]);
    }
    if (c->dvr_osd_base) {
        sysbus_create_simple("xm-dvr-osd", c->dvr_osd_base,
                             pic[c->dvr_osd_irq]);
    }
    if (c->dvr_vpss_base) {
        DeviceState *vp = qdev_new("xm-dvr-vpss");

        qdev_prop_set_uint32(vp, "layout", c->dvr_layout);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(vp), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(vp), 0, c->dvr_vpss_base);
        sysbus_connect_irq(SYS_BUS_DEVICE(vp), 0, pic[c->dvr_vpss_irq]);
    }
    if (c->h2_base) {
        sysbus_create_simple("xm-h2", c->h2_base, pic[c->h2_irq]);
    }
    if (c->g2_base) {
        DeviceState *g2 = qdev_new("xm-vc8000d");

        qdev_prop_set_uint32(g2, "id", 0x80010000);
        /* a build ID its Sofia's libvdec knows (0x1F41..0x1F66,
         * 0xFFFC..0xFFFF): every feature, four PPUs */
        qdev_prop_set_uint32(g2, "build-id", 0xffff);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(g2), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(g2), 0, c->g2_base - 0x800);
        sysbus_connect_irq(SYS_BUS_DEVICE(g2), 0, pic[c->g2_irq]);
    }
    if (c->pl330_base) {
        DeviceState *dma = qdev_new("pl330");

        object_property_set_link(OBJECT(dma), "memory", OBJECT(sysmem),
                                 &error_fatal);
        /* xm_dma.ko starts its channel non-secure (DMAGO ns=1) and ends
         * with DMASEV 0: the boot strap must make the events non-secure */
        qdev_prop_set_uint32(dma, "INS", 0xffff);
        qdev_prop_set_uint32(dma, "PNS", 0xffffffff);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dma), &error_fatal);
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dma), 0, c->pl330_base, 1);
        /* Output 0 is the abort; 1.. are events.  xm_dma.ko uses event 0 */
        sysbus_connect_irq(SYS_BUS_DEVICE(dma), 1, pic[c->pl330_irq]);
    }
    if (c->vo2_base) {
        DeviceState *vo = qdev_new("xm-vo2");

        qdev_prop_set_uint32(vo, "layout", c->vo2_layout);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(vo), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(vo), 0, c->vo2_base);
        for (n = 0; n < 4; n++) {
            sysbus_connect_irq(SYS_BUS_DEVICE(vo), n, pic[c->vo2_irqs[n]]);
        }
    }
    for (n = 0; n < 2; n++) {
        hwaddr base = n ? c->ahci2_base : c->ahci_base;
        DeviceState *ahci;
        DriveInfo *hd = drive_get(IF_IDE, n, 0);

        if (!base) {
            continue;
        }
        ahci = qdev_new("sysbus-ahci");
        qdev_prop_set_uint32(ahci, "num-ports", 1);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(ahci), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(ahci), 0, base);
        sysbus_connect_irq(SYS_BUS_DEVICE(ahci), 0,
                           pic[n ? c->ahci2_irq : c->ahci_irq]);
        if (hd) {
            ahci_ide_create_devs(&SYSBUS_AHCI(ahci)->ahci, &hd);
        }
    }

    for (n = 0; n < c->num_regbanks; n++) {
        DeviceState *rb = qdev_new("hisi-regbank");
        qdev_prop_set_uint32(rb, "size", c->regbanks[n].size);
        qdev_prop_set_string(rb, "name", c->regbanks[n].name);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(rb), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(rb), 0, c->regbanks[n].base);
    }

    binfo.ram_size = machine->ram_size;
    binfo.loader_start = c->ram_base;
    binfo.board_id = c->board_id;
    binfo.write_secondary_boot = xm_write_secondary_boot;
    binfo.secondary_cpu_reset_hook = xm_reset_secondary;
    arm_load_kernel(cpu, machine, &binfo);
    /* After arm_load_kernel(): its own per-CPU reset hook runs in
     * registration order and would put the PC back to 0. */
    if (xm_flash_boot_pc) {
        qemu_register_reset(xm_flash_boot_reset, cpu);
    }
}

#define DEFINE_XM_MACHINE(namestr, tag, config)                      \
    static void tag##_init(MachineState *machine)                    \
    {                                                                \
        xiongmai_common_init(machine, &config);                      \
    }                                                                \
    static void tag##_class_init(MachineClass *mc)                   \
    {                                                                \
        mc->desc = config.desc;                                      \
        mc->init = tag##_init;                                       \
        mc->default_cpu_type = config.cpu_type;                      \
        mc->default_ram_size = config.ram_size_default;              \
        mc->default_ram_id = "xiongmai.ram";                         \
        mc->max_cpus = config.max_cpus ? config.max_cpus : 1;        \
        mc->ignore_memory_transaction_failures = true;               \
        object_class_property_add_str(OBJECT_CLASS(mc), "flash-file", \
            xm_machine_get_flash_file, xm_machine_set_flash_file);   \
        object_class_property_set_description(OBJECT_CLASS(mc),      \
            "flash-file", "SPI NOR image behind the xmsfc controller; " \
            "erases and programs are written back to it");            \
        object_class_property_add_str(OBJECT_CLASS(mc), "sensor-id", \
            xm_machine_get_sensor_id, xm_machine_set_sensor_id);     \
        object_class_property_set_description(OBJECT_CLASS(mc),      \
            "sensor-id", "the SmartSens sensor's chip ID, hex (later " \
            "XM53x boards; e.g. da4d for SC1346)");                  \
        object_class_property_add_str(OBJECT_CLASS(mc), "sensor",    \
            xm_machine_get_sensor, xm_machine_set_sensor);           \
        object_class_property_set_description(OBJECT_CLASS(mc),      \
            "sensor", "image sensor model in place of the board's: an " \
            "I2C device type (xm-sensor for a generic one), or none");            \
        object_class_property_add_bool(OBJECT_CLASS(mc), "sensor-dvp", \
            xm_machine_get_sensor_dvp, xm_machine_set_sensor_dvp);   \
        object_class_property_set_description(OBJECT_CLASS(mc),      \
            "sensor-dvp", "the second sensor is wired to the DVP pads, " \
            "not to a MIPI input");                                  \
        object_class_property_add(OBJECT_CLASS(mc), "sensor-addr",   \
            "uint32", xm_machine_get_sensor_addr,                    \
            xm_machine_set_sensor_addr, NULL, NULL);                 \
        object_class_property_set_description(OBJECT_CLASS(mc),      \
            "sensor-addr", "the sensor's 7-bit I2C address");           \
        object_class_property_add(OBJECT_CLASS(mc), "ahd-chips",     \
            "int32", xm_machine_get_ahd_chips,                       \
            xm_machine_set_ahd_chips, NULL, NULL);                   \
        object_class_property_set_description(OBJECT_CLASS(mc),      \
            "ahd-chips", "NVP6158C AHD receivers on a DVR, 4 cameras " \
            "each (default: the board's)");                          \
        object_class_property_add(OBJECT_CLASS(mc), "timer-clock",   \
            "uint32", xm_machine_get_timer_clock,                    \
            xm_machine_set_timer_clock, NULL, NULL);                 \
        object_class_property_set_description(OBJECT_CLASS(mc),      \
            "timer-clock", "the SP804 timers' clock in Hz, the SP805 " \
            "watchdog's that / 256 (default: the SoC's; 12000000 for " \
            "an XM535 image of 2021)");                              \
        object_class_property_add(OBJECT_CLASS(mc), "wifi-slot",     \
            "int32", xm_machine_get_wifi_slot,                       \
            xm_machine_set_wifi_slot, NULL, NULL);                   \
        object_class_property_set_description(OBJECT_CLASS(mc),      \
            "wifi-slot", "the SDHCI (0, 1) that gets an SDIO card in "  \
            "place of an SD drive: a WS73 standing in for the boards' " \
            "SSV6020; -1 (default): none");                                              \
    }                                                                \
    DEFINE_MACHINE_EXTENDED(namestr, MACHINE, XmMachineState,        \
                            tag##_class_init, false,                  \
                            arm_machine_interfaces)

DEFINE_XM_MACHINE("xm510", xm510, xm510_soc)
DEFINE_XM_MACHINE("xm530", xm530, xm530_soc)
DEFINE_XM_MACHINE("xm550", xm550, (*xm550_config()))
DEFINE_XM_MACHINE("xm530v200", xm530v200, (*xm530v200_config()))
DEFINE_XM_MACHINE("xm533", xm533, (*xm533_config()))
DEFINE_XM_MACHINE("xm535", xm535, (*xm535_config()))
DEFINE_XM_MACHINE("xm232", xm232, (*xm232_config()))
DEFINE_XM_MACHINE("xm8536e", xm8536e, (*xm8536e_config()))
DEFINE_XM_MACHINE("xm8520d", xm8520d, (*xm8520d_config()))
DEFINE_XM_MACHINE("xm8521dv200", xm8521dv200, (*xm8521dv200_config()))
