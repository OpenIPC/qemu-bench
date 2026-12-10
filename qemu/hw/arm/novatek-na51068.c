/*
 * Novatek NT98321 / NT98323 (NA51068) DVR / NVR SoC machine.
 *
 * Unlike the NA51089 family in novatek.c, NA51068 is built from
 * Faraday-derived blocks (FTTMR010, FTGPIO010, FTDMAC030, SPI020, FTI2C010)
 * around a dual Cortex-A9 MPCore at 0xF9C00000.  The kernel maps three
 * windows statically (plat-na51068/hardware.h): 0xFA000000 (10 MiB),
 * 0xFC000000 and 0xFE000000 (13 MiB).  Sources: the NT9832x SDK
 * v1.02.024 (kernel 4.9.118, board trees cfg_9832{1,3}_*), its
 * NT9832x_DataSheet_Register_Map.pdf.
 *
 * -kernel needs the SDK's board tree (-dtb): cfg_98323_DDR4_4GX1_NOR_EVB's
 * nvt-na51068-evb.dts built.  flash-file= alone boots the flash through
 * novatek.c's loader stand-in and the SDK's U-Boot.  Modelled: the MPCore,
 * PL310, the clock generator, TOP and PAD, the four UARTs, the FTTMR010,
 * the watchdog, the OTP, the RTC and the hash / crypto / RSA engines
 * (NA51055's blocks, models shared with novatek.c), four FTGPIO010 banks,
 * six FTIIC010s (EEPROMs on I2C 0 and 2), the FTDMAC030, the SDHCI, both
 * USB 2.0 hosts (nvt-usb), both SATA hosts (QEMU's AHCI), both MACs
 * (nvt-eqos), the SPI020 flash controller (nvt-flash's engine, NOR or
 * NAND), the PWM, IR receiver and thermal sensor
 * (hw/misc/nvt-na51068-misc.c), the bus glue as storage, the second
 * core's release word, and the display path a boot logo uses: LCD310
 * (nvt-lcd300, vtc=on) and the HDMI transmitter (nvt-hdmi, a monitor
 * plugged in, its EDID on I2C 3 through nvt-hdmi-ddc), the video capture
 * block (nvt-vcap316, na51068=on: a test pattern a frame, motion
 * detection), the encoders: the H.26x encoder's codec (nvt-media
 * "venc", NA51103's engine generation) and the FTMCP100 JPEG codec
 * (nvt-media "jpg68", encode and decode), the H.264 / H.265 decoder
 * (nvt-h26xdec, na51068=on), the audio ports (nvt-ftssp010 SSP0/1/2/6
 * on the two nvt-ftdmac020s and the FTDMAC030), and the HDAL media
 * engines the open video-process drivers use (nvt-engine): the VPE321
 * scaler (work=vpe321), the OSG, the DEI321 deinterlacer, and the GM2D
 * 2D engine with the SSCA scaler, and the CVBS path: LCD210 and the
 * TVE100 (nvt-lcd210.c), and the TS demuxer (nvt-tse).  What is left is
 * the other media blocks (DSP, CNN): their windows read as zero and are
 * logged under -d unimp.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "hw/arm/boot.h"
#include "hw/arm/novatek.h"
#include "hw/arm/xiongmai.h"
#include "hw/arm/machines-qom.h"
#include "hw/boards.h"
#include "hw/char/serial-mm.h"
#include "hw/i2c/i2c.h"
#include "hw/ide/ahci.h"
#include "hw/ide/ahci-sysbus.h"
#include "hw/misc/unimp.h"
#include "net/net.h"
#include "hw/qdev-properties.h"
#include "hw/sd/sd.h"
#include "hw/sd/sdhci.h"
#include "hw/sysbus.h"
#include "hw/ssi/nvt-flash.h"
#include "system/address-spaces.h"
#include "system/block-backend.h"
#include "system/blockdev.h"
#include "system/system.h"
#include "target/arm/cpu.h"
#include "target/arm/arm-powerctl.h"

#define NA51068_MPCORE_BASE     0xF9C00000
#define NA51068_L2_BASE         0xF9C20000
#define NA51068_CG_BASE         0xFE000000
#define NA51068_TOP_BASE        0xFE030000
#define NA51068_TIMER_BASE      0xFE8C0000
#define NA51068_WDT_BASE        0xFE8A0000
#define NA51068_OTP_BASE        0xFECE0000
#define NA51068_FLASH_BASE      0xFA900000  /* SPI020 */
#define NA51068_IRQ_FLASH       32
#define NA51068_RELEASE_BASE    0xFE0B9000  /* nvt-na51068-evb.dts cpu1 */
#define NA51068_RELEASE_SIZE    0x1000
#define NA51068_SRAM_BASE       0xFE080000  /* the loader's (Memory.h) */
#define NA51068_SRAM_SIZE       0x80000

#define NA51068_IRQ_TIMER       35
#define NA51068_VPE321_BASE     0xFE2A0000
#define NA51068_IRQ_VPE321      4
#define NA51068_DEI321_BASE     0xFD800000  /* dei321@fd800000 */
#define NA51068_IRQ_DEI321      18
#define NA51068_TSE_BASE        0xFE6E0000  /* tse@fe6e0000, SPI 13 */
#define NA51068_IRQ_TSE         13
#define NA51068_GM2D_BASE       0xFAA00000  /* gm2d@faa00000, SPI 22 */
#define NA51068_IRQ_GM2D        22
#define NA51068_SSCA_BASE       0xFD500000  /* ssca@fd500000, SPI 28 */
#define NA51068_IRQ_SSCA        28
#define NA51068_NUM_IRQ         256

/* The kernel's static windows, read as zero where nothing is modelled. */
static const struct {
    const char *name;
    hwaddr base;
    uint64_t size;
} na51068_windows[] = {
    { "na51068-periph1", 0xFA000000, 0x00A00000 },
    { "na51068-periph2", 0xFC000000, 0x01000000 },
    { "na51068-periph3", 0xFD000000, 0x01000000 },
    { "na51068-tve",     0xFAD00000, 0x00100000 },  /* around TVE100 */
    { "na51068-periph",  0xFE000000, 0x00D00000 },
    { "na51068-media",   0xF8000000, 0x01C00000 },  /* DSP, VCAP, SATA, USB */
};

/* nvt-na51068-peri.dtsi: 16550s, reg-shift 2, all at 48 MHz */
static const struct {
    hwaddr base;
    int irq;
} na51068_uarts[] = {
    { 0xFE200000, 29 },
    { 0xFE220000, 30 },
    { 0xFE240000, 56 },
    { 0xFE260000, 67 },
};

/*
 * The two SATA hosts ("novatech,nvt_sata100", NVT_SATA100_AHCI, the driver
 * NA51103 has): a one-port AHCI and its PHY window (storage).  The disks
 * are -drive if=ide,index=0/1.
 */
static const struct {
    hwaddr ahci, phy;
    int irq;
} na51068_sata[] = {
    { 0xF9E00000, 0xFDC00000, 15 },
    { 0xF9F00000, 0xFDD00000, 16 },
};

/*
 * GHC: the driver sets AE | IE and later writes GHC = 0
 * (nvt_ahci_save_initial_config()), which on QEMU's AHCI drops IE for good.
 * The silicon keeps them, as novatek.c's NA51103 notes; so does this.
 */
#define NA51068_AHCI_GHC        0x04
#define NA51068_AHCI_GHC_KEEP   0x80000002u

static uint64_t na51068_ghc_read(void *opaque, hwaddr addr, unsigned size)
{
    uint64_t val = 0;

    memory_region_dispatch_read(opaque, NA51068_AHCI_GHC, &val, MO_32,
                                MEMTXATTRS_UNSPECIFIED);
    return val;
}

static void na51068_ghc_write(void *opaque, hwaddr addr, uint64_t val,
                              unsigned size)
{
    memory_region_dispatch_write(opaque, NA51068_AHCI_GHC,
                                 val | NA51068_AHCI_GHC_KEEP, MO_32,
                                 MEMTXATTRS_UNSPECIFIED);
}

static const MemoryRegionOps na51068_ghc_ops = {
    .read = na51068_ghc_read,
    .write = na51068_ghc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

/* FTGPIO010 banks of 32 (pin_base 0 / 32 / 64 / 96) */
static const struct {
    hwaddr base;
    int irq;
} na51068_gpio[] = {
    { 0xFE400000, 31 },
    { 0xFE420000, 54 },
    { 0xFE440000, 55 },
    { 0xFE640000, 87 },
};

/* FTIIC010 0..5 (nvt-na51068-i2c.dtsi) */
static const struct {
    hwaddr base;
    int irq;
} na51068_i2c[] = {
    { 0xFE300000, 21 }, { 0xFE320000, 36 }, { 0xFE340000, 63 },
    { 0xFE360000, 66 }, { 0xFE380000, 86 }, { 0xFE3A0000, 19 },
};

/*
 * The two USB 2.0 hosts ("nvt,ehci-nvtivot", ehci-na51068.c): NA51089's
 * FOTG200 (nvt-usb), its UTMI PHY in a separate window (phy_reg).
 */
static const struct {
    hwaddr base, phy;
    int irq;
} na51068_usb[] = {
    { 0xF9100000, 0xFCF00000, 61 },
    { 0xF9200000, 0xFD000000, 62 },
};

/* The security engines: NA51055's blocks (na51068_{crypto,hash,rsa}.c) */
static const struct {
    const char *type;
    hwaddr base;
    int irq;
} na51068_crypto[] = {
    { "nvt-crypto", 0xFEC60000, 44 },
    { "nvt-hash",   0xFEC80000, 45 },
    { "nvt-rsa",    0xFECA0000, 46 },
};

/* Bus glue the drivers program and never read back: storage. */
static const struct {
    const char *name;
    hwaddr base;
    uint64_t size;
} na51068_storage[] = {
    { "na51068-pad",    0xFE040000, 0x1000 },  /* TOP's second window */
    { "na51068-ahbc",   0xFE840000, 0x1000 },  /* nvt_ahbc_drv.c */
};

#define NA51068_SDHCI_BASE      0xFA600000
#define NA51068_IRQ_SDHCI       64
#define NA51068_SDHCI_VENDOR    0x100       /* SDC_VENDOR0..3 */
#define NA51068_DMAC_BASE       0xFCA00000
#define NA51068_IRQ_DMAC        14
#define NA51068_RTC_BASE        0xFE880000
#define NA51068_IRQ_RTC         95
#define NA51068_PWM_BASE        0xFE6C0000
#define NA51068_IRQ_PWM         43
#define NA51068_IR_BASE         0xFE540000
#define NA51068_IRQ_IR          65
#define NA51068_THERMAL_BASE    0xFE2C0000
#define NA51068_OSG_BASE        0xFD100000
#define NA51068_IRQ_OSG         23
#define NA51068_LCD300_BASE     0xFDA00000  /* LCD310 in the data sheet */
#define NA51068_IRQ_LCD300      10
#define NA51068_LCD210_BASE     0xFDB00000  /* lcd200@fdb00000, SPI 12 */
#define NA51068_IRQ_LCD210      12
#define NA51068_TVE_BASE        0xFAD00000  /* tve100@0, SPI 33 */
#define NA51068_IRQ_TVE         33
/* the codecs: h26xenc@fc600000 (its codec 0x3000 in), jpg@fac00000 */
#define NA51068_VENC_BASE       0xFC603000
#define NA51068_IRQ_VENC        7
#define NA51068_JPG_BASE        0xFAC00000
#define NA51068_IRQ_JPG         26
#define NA51068_HDMI_BASE       0xFD900000
#define NA51068_IRQ_HDMI        8
#define NA51068_VCAP_BASE       0xF9D00000  /* "nvt,vcap316", reg 0x18000 */
#define NA51068_IRQ_VCAP        5
#define NA51068_H26XDEC_BASE    0xFCB00000  /* "nvt,h26xdec" */
#define NA51068_IRQ_H26XDEC     27
#define NA51068_HDMI_DDC_BUS    3   /* nvt_hdmi20.ko: i2c_get_adapter(3) */

static char *na51068_audio_out;     /* audio-out= */

/*
 * Audio: FTSSP010 I2S/TDM ports, recorded through the two FTDMAC020s (one
 * DMA channel per TDM channel) and played through the FTDMAC030 -- the
 * request wiring nvt_audio.ko's route tables (dma_route_reqsel) give:
 * FTDMAC020 #0 requests 0..7 SSP0 RX channels 0..7, 8..15 SSP1 RX 8..15;
 * #1 requests 0..7 SSP0 RX 8..15, 8..15 SSP1 RX 0..7; FTDMAC030 request
 * 2 SSP0 TX, 3 SSP1 TX, 4 SSP2 TX, 5 SSP2 RX channel 0, 6 SSP6 TX.
 */
static const struct {
    hwaddr base;
    int id;
    uint32_t rate;
} na51068_ssp[] = {
    { 0xFA300000, 0, 8000 },
    { 0xFA320000, 1, 8000 },
    { 0xFE500000, 2, 8000 },
    { 0xFE4C0000, 6, 48000 },   /* HDMI audio */
};

static void na51068_audio(MachineState *machine, qemu_irq *pic,
                          DeviceState *dmac030)
{
    DeviceState *d20[2], *ssp[ARRAY_SIZE(na51068_ssp)];
    static const hwaddr d20_base[2] = { 0xFA100000, 0xFA200000 };
    static const int tx_req[] = { 2, 3, 4, 6 };
    char name[32];
    int n, k;

    for (n = 0; n < 2; n++) {
        d20[n] = qdev_new("nvt-ftdmac020");
        snprintf(name, sizeof(name), "dma20%d", n);
        object_property_add_child(OBJECT(machine), name, OBJECT(d20[n]));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(d20[n]), &error_fatal);
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(d20[n]), 0, d20_base[n], 1);
    }
    for (n = 0; n < ARRAY_SIZE(na51068_ssp); n++) {
        ssp[n] = qdev_new("nvt-ftssp010");
        qdev_prop_set_uint32(ssp[n], "frame-rate", na51068_ssp[n].rate);
        if (na51068_audio_out && *na51068_audio_out) {
            g_autofree char *f = g_strdup_printf("%s-ssp%d.raw",
                                                 na51068_audio_out,
                                                 na51068_ssp[n].id);

            qdev_prop_set_string(ssp[n], "tx-file", f);
        }
        snprintf(name, sizeof(name), "ssp%d", na51068_ssp[n].id);
        object_property_add_child(OBJECT(machine), name, OBJECT(ssp[n]));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(ssp[n]), &error_fatal);
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(ssp[n]), 0,
                                na51068_ssp[n].base, 1);
        qdev_connect_gpio_out_named(ssp[n], "tx-drq", 0,
            qdev_get_gpio_in_named(dmac030, "drq", tx_req[n]));
    }
    for (k = 0; k < 8; k++) {
        /* SSP0 */
        qdev_connect_gpio_out_named(ssp[0], "rx-drq", k,
            qdev_get_gpio_in_named(d20[0], "drq", k));
        qdev_connect_gpio_out_named(ssp[0], "rx-drq", k + 8,
            qdev_get_gpio_in_named(d20[1], "drq", k));
        /* SSP1 */
        qdev_connect_gpio_out_named(ssp[1], "rx-drq", k,
            qdev_get_gpio_in_named(d20[1], "drq", k + 8));
        qdev_connect_gpio_out_named(ssp[1], "rx-drq", k + 8,
            qdev_get_gpio_in_named(d20[0], "drq", k + 8));
    }
    qdev_connect_gpio_out_named(ssp[2], "rx-drq", 0,
        qdev_get_gpio_in_named(dmac030, "drq", 5));
}
#define NA51068_EEPROM_ADDR     0x50        /* a 24C02 on I2C 0 and 2 */
/*
 * The buses an EEPROM sits on, a mask (eeprom-buses=): bus 0 a 24C02 for
 * the SDK's tests and its at24 binding; bus 2, where Xiongmai's firmware
 * looks (at24c.ko), an AT24C08 for experiments only.  The Xiongmai boards
 * fit none -- their hardware ID is the crypto HWID in the SPI NOR, and
 * Sofia misreads the board when an EEPROM answers --, so bus 0 alone by
 * default.
 */
#define NA51068_EEPROM_BUSES    (1 << 0)

/*
 * The two MACs ("nvt,synopsys_eth", drivers/net/ethernet/novatek/na51068):
 * NA51089's DWC Ethernet QoS core with its Novatek glue at +0x3000 and the
 * embedded PHY's analog block at +0x3800, so nvt-eqos serves both.  MAC 0
 * runs RGMII to an external PHY, MAC 1 the embedded one (nvt_eth_env_probe
 * by the ETH pinmux); either way the PHY is nvt-eqos's MII PHY.  -nic
 * fills MAC 0 (eth0) first.
 */
static const struct {
    hwaddr base;
    int irq;
} na51068_eth[] = {
    { 0xFCC00000, 59 },
    { 0xFCD00000, 60 },
};

/* -M nt98323,flash-file=: the boot flash image (SPI NOR, or SPI NAND) */
static char *na51068_flash_file;

static char *na51068_boot_file;
static uint32_t na51068_boot_strap;
static uint32_t na51068_eeprom_buses = NA51068_EEPROM_BUSES;

static void na51068_get_eeprom_buses(Object *obj, Visitor *v,
                                     const char *name, void *opaque,
                                     Error **errp)
{
    visit_type_uint32(v, name, &na51068_eeprom_buses, errp);
}

static void na51068_set_eeprom_buses(Object *obj, Visitor *v,
                                     const char *name, void *opaque,
                                     Error **errp)
{
    uint32_t mask;

    if (!visit_type_uint32(v, name, &mask, errp)) {
        return;
    }
    if (mask >> ARRAY_SIZE(na51068_i2c)) {
        error_setg(errp, "eeprom-buses 0x%x: the I2C buses are 0..%zu",
                   mask, ARRAY_SIZE(na51068_i2c) - 1);
        return;
    }
    na51068_eeprom_buses = mask;
}

static void na51068_get_boot_strap(Object *obj, Visitor *v, const char *name,
                                   void *opaque, Error **errp)
{
    visit_type_uint32(v, name, &na51068_boot_strap, errp);
}

static void na51068_set_boot_strap(Object *obj, Visitor *v, const char *name,
                                   void *opaque, Error **errp)
{
    visit_type_uint32(v, name, &na51068_boot_strap, errp);
}

static char *na51068_get_boot_file(Object *obj, Error **errp)
{
    return g_strdup(na51068_boot_file);
}

static void na51068_set_boot_file(Object *obj, const char *value,
                                  Error **errp)
{
    g_free(na51068_boot_file);
    na51068_boot_file = g_strdup(value);
}

static char *na51068_get_audio_out(Object *obj, Error **errp)
{
    return g_strdup(na51068_audio_out);
}

static void na51068_set_audio_out(Object *obj, const char *value,
                                  Error **errp)
{
    g_free(na51068_audio_out);
    na51068_audio_out = g_strdup(value);
}

static char *na51068_get_flash_file(Object *obj, Error **errp)
{
    return g_strdup(na51068_flash_file);
}

static void na51068_set_flash_file(Object *obj, const char *value,
                                   Error **errp)
{
    g_free(na51068_flash_file);
    na51068_flash_file = g_strdup(value);
}

/*
 * Xiongmai's boards on this die and the chips around them, as their
 * firmware loads drivers for them (vg_boot.sh / load-modules.sh in
 * usr/lib/modules.tar.lzma: insmod extdrv/at24c.ko, rtc_BM.ko, fvideo.ko
 * on the AHB DVRs, es8310.ko in place of fvideo.ko on the NBD NVR) and
 * where the per-chip driver builds put them (opennovatek
 * include/xm/xm68_plan.h):
 *
 *                     NT98321 (AHB80N04R-MH,  NT98323 (AHB80N16T-LM-V2,
 *                              AHB88N04R-LM)           NBD80N32RA-KL)
 *   EEPROM            none: at24c.ko looks at I2C 2, 0x50 and finds
 *                     nothing (the HWID is in the SPI NOR); eeprom-buses=
 *                     bit 2 puts an AT24C08 there for experiments
 *   BM8563 RTC        I2C 0, 0x51             I2C 1, 0x51
 *   AHD decoders      I2C 1, 0x30 (one:       I2C 0, 0x30..0x33 (AHB)
 *                     4-channel DVRs)
 *   ES8310 codec      -                       NBD: GPIO 20 / 21, 0x10
 *
 * The decoders are NVP61xx (fvideo's "nvp61xx_rstb"; the boards' Sofia
 * probes NVP6158 / 6168 and TP28xx), at the addresses the vendor fvideo
 * builds reserve.  The AHB80N16T-LM-V2's and the NBD80N32RA-KL's trees are
 * identical, so the board is a machine option (board=), not read from
 * the tree.
 */
#define NA51068_STR_PROP(var)                                               \
    static char *var##_get(Object *obj, Error **errp)                       \
    {                                                                       \
        return g_strdup(var ? var : "auto");                                \
    }                                                                       \
    static void var##_set(Object *obj, const char *value, Error **errp)     \
    {                                                                       \
        g_free(var);                                                        \
        var = g_strdup(value);                                              \
    }

/*
 * The decoders' video ports on the BT.656 pads (nvt-vcap316 "xcap", a byte
 * a pad: chip << 4 | port).  The AHB80N16T-LM-V2's Sofia (libfvideo,
 * NVP6158_OUTMODE 3: 4-mux 1080N) programs every NVP6158C alike: each port
 * sends its four inputs (bank 1 0xC0 + 2 * port = 0x98, 0xBA: slots 0..3
 * inputs 0, 2, 1, 3, nvp6158.c) and enables port 1 (VPORT B) only (0xCA =
 * 0x22); so chip k's port 1 feeds XCAP k, VI k's four channels.
 * The AHB80N04R-MH's Sofia (NVP6158_OUTMODE 11, CAPTURE_SIZE_5M_N) drives
 * its four cameras through chip 0 alone: ports 1 and 2 in 2-mux (bank 1
 * 0xC2 / 0xC3 = 0x10: inputs 0 / 1; 0xC4 / 0xC5 = 0x32: inputs 2 / 3),
 * 0xCA = 0x66 (VPORT B and C), and captures them on VI 0 / 1 channels 0 and
 * 2 (2CH_DUALEDGE on their own pads, TOP 0xC0 = 0, port 1 on its own clock,
 * 0x647C = 0xE3E3); its channel table (ad ch 0 = VCAP channel 0, ad 2 = 4)
 * puts port 1 on XCAP 0 and port 2 on XCAP 1.  The board, a 4-channel DVR,
 * fits that one decoder: nothing answers at 0x31.  The AHB88N04R-LM is a
 * 4-channel DVR with one decoder too: its Sofia (on an image with a HWID
 * for the board) sets up 0x30's port 1 in 4-mux (as the AHB80N16T-LM-V2's
 * chips) on XCAP 0.
 */
#define XCAP_MH     0xFFFF0201
#define XCAP_LM     0xFFFFFF01
#define XCAP_323    0x31211101

typedef struct {
    const char *name;
    bool ahd;                   /* AHD decoders (fvideo) */
    bool es8310;                /* the codec (es8310) */
    uint32_t xcap;              /* nvt-vcap316 "xcap": decoder ports on XCAP */
    int ahd_chips;              /* decoders fitted, 0: the SoC's video_chips */
    uint64_t ram;               /* the board's DDR (its loader's tree) */
} Na51068Board;

static const Na51068Board na51068_boards_321[] = {
    { "ahb80n04r-mh", true, false, XCAP_MH, 1, 256 * MiB },
    { "ahb88n04r-lm", true, false, XCAP_LM, 1, 128 * MiB },
};

static const Na51068Board na51068_boards_323[] = {
    { "ahb80n16t-lm-v2", true, false, XCAP_323, 0, 512 * MiB },
    { "nbd80n32ra-kl", false, true, 0xFFFFFFFF, 0, 512 * MiB },
};

typedef struct {
    const char *desc;
    uint32_t chip_id;
    uint64_t ram_size_default;
    uint64_t linux_mem;         /* the tree's /memory; the rest is HDAL's */
    const Na51068Board *boards; /* the first is the default */
    const char *board_names;    /* for the option's description */
    unsigned n_boards;
    int video_bus, video_chips; /* the AHD decoders' bus, how many */
    int rtc_bus;
} Na51068SoCConfig;

#define NA51068_ES8310_SCL      20  /* Linux GPIO, bank 0 */
#define NA51068_ES8310_SDA      21
#define NA51068_XM_EEPROM_BUS   2

static char *na51068_board, *na51068_eeprom_file, *na51068_rtc;
static char *na51068_es8310, *na51068_ahd;
static uint32_t na51068_ahd_cameras = 1;    /* chip k's camera n: bit 4k + n */
static uint32_t na51068_ahd_xcap;           /* 0: the board's */
static bool na51068_venc_fast;              /* venc-fast=on */

static bool na51068_venc_fast_get(Object *obj, Error **errp)
{
    return na51068_venc_fast;
}

static void na51068_venc_fast_set(Object *obj, bool value, Error **errp)
{
    na51068_venc_fast = value;
}

static void na51068_u32_prop(Object *obj, Visitor *v, const char *name,
                             void *opaque, Error **errp)
{
    visit_type_uint32(v, name, opaque, errp);
}

NA51068_STR_PROP(na51068_board)
NA51068_STR_PROP(na51068_rtc)
NA51068_STR_PROP(na51068_es8310)
NA51068_STR_PROP(na51068_ahd)

static char *na51068_eeprom_file_get(Object *obj, Error **errp)
{
    return g_strdup(na51068_eeprom_file);
}

static void na51068_eeprom_file_set(Object *obj, const char *value,
                                    Error **errp)
{
    g_free(na51068_eeprom_file);
    na51068_eeprom_file = g_strdup(value);
}

static void na51068_board_props(ObjectClass *oc, const char *boards)
{
    static const struct {
        const char *name;
        char *(*get)(Object *, Error **);
        void (*set)(Object *, const char *, Error **);
        const char *desc;
    } p[] = {
        { "ext-rtc", na51068_rtc_get, na51068_rtc_set,
          "external RTC on I2C 0 (NT98321) / 1 (NT98323): bm8563, rsm4337, "
          "none; auto: a BM8563 (rtc_BM) on every board" },
        { "es8310", na51068_es8310_get, na51068_es8310_set,
          "ES8310 codec at 0x10 on GPIO-I2C GPIO 20/21 (on, off; auto: the "
          "NBD80N32RA-KL); -global es8310.address=0x11 for the other strap" },
        { "ahd", na51068_ahd_get, na51068_ahd_set,
          "AHD decoders on I2C 1 at 0x30 (NT98321, one) / I2C 0 at "
          "0x30..0x33 (NT98323): nvp6158c, nvp6158, nvp6168c, nvp6168, "
          "tp2830 (one, 0x44), none; auto: NVP6158Cs on the AHB DVRs" },
        { "eeprom-file", na51068_eeprom_file_get, na51068_eeprom_file_set,
          "1 KiB image the AT24C08 on I2C 2 holds (default: a synthetic "
          "licence block in libXMcrypto's layout, no real board's "
          "data)" },
    };
    g_autofree char *desc = g_strdup_printf("Xiongmai board whose chips to "
                                            "model: %s, none; auto: the "
                                            "first", boards);
    int n;

    object_class_property_add_str(oc, "board", na51068_board_get,
                                  na51068_board_set);
    object_class_property_set_description(oc, "board", desc);
    for (n = 0; n < ARRAY_SIZE(p); n++) {
        object_class_property_add_str(oc, p[n].name, p[n].get, p[n].set);
        object_class_property_set_description(oc, p[n].name, p[n].desc);
    }
    object_class_property_add(oc, "ahd-cameras", "uint32",
                              na51068_u32_prop, na51068_u32_prop, NULL,
                              &na51068_ahd_cameras);
    object_class_property_set_description(oc, "ahd-cameras",
        "the AHD decoders' inputs with a camera: bit 4 * chip + channel "
        "(default 1: chip 0's channel 0, VCAP channel 0); the format is "
        "the model's (-global nvp6158.format=, 0x31 AHD 1080p25)");
    object_class_property_add_bool(oc, "venc-fast", na51068_venc_fast_get,
                                   na51068_venc_fast_set);
    object_class_property_set_description(oc, "venc-fast",
        "H.26x encoder: code the IDRs, every other picture filler data "
        "(default off: every picture coded)");
    object_class_property_add(oc, "ahd-xcap", "uint32", na51068_u32_prop,
                              na51068_u32_prop, NULL, &na51068_ahd_xcap);
    object_class_property_set_description(oc, "ahd-xcap",
        "which decoder port feeds each BT.656 pad XCAP 0..3: a byte a pad, "
        "chip << 4 | port, 0xFF none (default 0: the board's; chip k's "
        "port 1 on XCAP k, the AHB80N04R-MH's chip 0 ports 1 / 2 on XCAP "
        "0 / 1)");
}

static const Na51068Board *na51068_find_board(const Na51068SoCConfig *c)
{
    unsigned n;

    if (!na51068_board || !strcmp(na51068_board, "auto")) {
        return &c->boards[0];
    }
    for (n = 0; n < c->n_boards; n++) {
        if (!g_ascii_strcasecmp(na51068_board, c->boards[n].name)) {
            return &c->boards[n];
        }
    }
    if (!strcmp(na51068_board, "none")) {
        return NULL;
    }
    error_report("na51068: board=%s: auto, none, %s or %s", na51068_board,
                 c->boards[0].name, c->boards[1].name);
    exit(1);
}

static const Na51068Board *na51068_board_chips(MachineState *machine,
                                               const Na51068SoCConfig *c,
                                               DeviceState **gpio,
                                               DeviceState **i2c,
                                               Object **ahd_chips)
{
    const Na51068Board *b = na51068_find_board(c);
    Object *mo = OBJECT(machine);
    I2CBus *bus;
    DeviceState *dev;
    const NvtAhdChip *ahd;
    const char *rtc;
    uint8_t addr = 0;
    int k, chips;

    rtc = nvt_xm_rtc_type(na51068_rtc, b ? "bm8563" : NULL, &addr);
    if (rtc) {
        nvt_need_type("ext-rtc", rtc);
        dev = DEVICE(i2c_slave_new(rtc, addr));
        object_property_add_child(mo, "xm-ext-rtc", OBJECT(dev));
        i2c_slave_realize_and_unref(I2C_SLAVE(dev),
            (I2CBus *)qdev_get_child_bus(i2c[c->rtc_bus], "i2c"),
            &error_fatal);
    }
    if (nvt_xm_onoff("es8310", na51068_es8310, b && b->es8310)) {
        nvt_need_type("es8310", "es8310");
        bus = nvt_gpio_i2c_create(mo, "xm-gpio-i2c", gpio[0], NULL, NULL,
                                  NA51068_ES8310_SCL, NA51068_ES8310_SDA);
        dev = DEVICE(i2c_slave_new("es8310", 0x10));
        object_property_add_child(mo, "xm-es8310", OBJECT(dev));
        i2c_slave_realize_and_unref(I2C_SLAVE(dev), bus, &error_fatal);
    }
    ahd = nvt_ahd_chip(na51068_ahd, b && b->ahd);
    if (!ahd) {
        return b;
    }
    bus = (I2CBus *)qdev_get_child_bus(i2c[c->video_bus], "i2c");
    chips = ahd->id < 0 ? 1 : b && b->ahd_chips ? b->ahd_chips : c->video_chips;
    for (k = 0; k < chips; k++) {
        g_autofree char *name = g_strdup_printf("ahd-chip[%d]", k);

        ahd_chips[k] = nvt_ahd_create(mo, name, bus, ahd, k,
                                      na51068_ahd_cameras >> (k * 4) & 0xF);
    }
    return b;
}

/*
 * The EVBs: NT98323 with DDR4 4 Gb x 1 (cfg_98323_DDR4_4GX1_NOR_EVB:
 * nvt_memory_cfg/dram 512 MB, Linux 192 MB).  The chip ID is not in the
 * SDK's sources and nothing there compares it; 0 until it is read off a
 * part.
 */
static const Na51068SoCConfig nt98323_soc = {
    .desc               = "Novatek NT98323 (2x Cortex-A9, NA51068, 512 MB)",
    .chip_id            = 0,
    .ram_size_default   = 512 * MiB,
    .linux_mem          = 0x0C000000,   /* nvt-na51068-mem-tbl.dtsi */
    .boards             = na51068_boards_323,
    .board_names        = "ahb80n16t-lm-v2 (default), nbd80n32ra-kl",
    .n_boards           = ARRAY_SIZE(na51068_boards_323),
    .video_bus          = 0,
    .video_chips        = 4,
    .rtc_bus            = 1,
};

/*
 * NT98321: the same die (U-Boot's _CHIP_NAME_ is the only difference),
 * cfg_98321_DDR3_4GX1_NAND_EVB: DDR3 512 MB, Linux the first 160 MB.
 * The RAM is the default board's: the AHB80N04R-MH has 256 MB (its loader
 * "321_DRAM1_800_2048Gb", U-Boot "DRAM: 256 MiB", tree's
 * /nvt_memory_cfg/dram 0x10000000), the AHB88N04R-LM 128 MB (-m 128M).
 */
static const Na51068SoCConfig nt98321_soc = {
    .desc               = "Novatek NT98321 (2x Cortex-A9, NA51068, 256 MB)",
    .chip_id            = 0,
    .ram_size_default   = 256 * MiB,
    .linux_mem          = 0x0A000000,   /* nvt-na51068-mem-tbl.dtsi */
    .boards             = na51068_boards_321,
    .board_names        = "ahb80n04r-mh (default), ahb88n04r-lm",
    .n_boards           = ARRAY_SIZE(na51068_boards_321),
    .video_bus          = 1,
    .video_chips        = 2,
    .rtc_bus            = 0,
};

/*
 * The second core: as on NA51055, mach-nvt-ivot/platsmp.c writes the
 * entry to cpu-release-addr and releases the core from its pen.  The core
 * stays off until the first non-zero write there.
 */
static uint64_t na51068_release_read(void *opaque, hwaddr addr, unsigned size)
{
    return ((uint32_t *)opaque)[addr / 4];
}

static void na51068_release_write(void *opaque, hwaddr addr, uint64_t val,
                                  unsigned size)
{
    CPUState *cs = qemu_get_cpu(1);

    ((uint32_t *)opaque)[addr / 4] = val;
    if (addr == 0 && val && cs && ARM_CPU(cs)->power_state == PSCI_OFF) {
        arm_set_cpu_on(ARM_CPU(cs)->mp_affinity, (uint32_t)val, 0, 1, false);
    }
}

static const MemoryRegionOps na51068_release_ops = {
    .read = na51068_release_read,
    .write = na51068_release_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void na51068_write_secondary(ARMCPU *cpu,
                                    const struct arm_boot_info *info)
{
}

static void na51068_reset_secondary(ARMCPU *cpu,
                                    const struct arm_boot_info *info)
{
}

static void na51068_init(MachineState *machine, const Na51068SoCConfig *c)
{
    static struct arm_boot_info binfo;
    MemoryRegion *sysmem = get_system_memory();
    MemoryRegion *rel = g_new(MemoryRegion, 1);
    unsigned int smp_cpus = machine->smp.cpus;
    qemu_irq pic[NA51068_NUM_IRQ - 32];
    DeviceState *mp, *dev, *flash;
    DeviceState *gpio[ARRAY_SIZE(na51068_gpio)];
    DeviceState *i2c[ARRAY_SIZE(na51068_i2c)];
    Object *ahd_chips[4] = { NULL };
    const Na51068Board *board;
    SysBusDevice *mpbus;
    ARMCPU *cpu[2];
    int n;

    for (n = 0; n < smp_cpus; n++) {
        Object *cpuobj = object_new(machine->cpu_type);

        /* Entered in SVC by the loader and U-Boot; no TEE. */
        if (object_property_find(cpuobj, "has_el3")) {
            object_property_set_bool(cpuobj, "has_el3", false, &error_fatal);
        }
        object_property_set_int(cpuobj, "reset-cbar", NA51068_MPCORE_BASE,
                                &error_fatal);
        /* r4p1, as novatek.c: arm_global_timer wants r2p0 or later */
        object_property_set_uint(cpuobj, "midr", 0x414fc091, &error_fatal);
        if (n > 0) {
            object_property_set_bool(cpuobj, "start-powered-off", true,
                                     &error_fatal);
        }
        qdev_realize(DEVICE(cpuobj), NULL, &error_fatal);
        cpu[n] = ARM_CPU(cpuobj);
    }

    memory_region_add_subregion(sysmem, 0, machine->ram);
    for (n = 0; n < ARRAY_SIZE(na51068_windows); n++) {
        create_unimplemented_device(na51068_windows[n].name,
                                    na51068_windows[n].base,
                                    na51068_windows[n].size);
    }

    mp = qdev_new("a9mpcore_priv");
    mpbus = SYS_BUS_DEVICE(mp);
    qdev_prop_set_uint32(mp, "num-cpu", smp_cpus);
    qdev_prop_set_uint32(mp, "num-irq", NA51068_NUM_IRQ);
    sysbus_realize_and_unref(mpbus, &error_fatal);
    sysbus_mmio_map(mpbus, 0, NA51068_MPCORE_BASE);
    for (n = 0; n < smp_cpus; n++) {
        DeviceState *cpudev = DEVICE(cpu[n]);

        sysbus_connect_irq(mpbus, n, qdev_get_gpio_in(cpudev, ARM_CPU_IRQ));
        sysbus_connect_irq(mpbus, n + smp_cpus,
                           qdev_get_gpio_in(cpudev, ARM_CPU_FIQ));
        sysbus_connect_irq(mpbus, n + 2 * smp_cpus,
                           qdev_get_gpio_in(cpudev, ARM_CPU_VIRQ));
        sysbus_connect_irq(mpbus, n + 3 * smp_cpus,
                           qdev_get_gpio_in(cpudev, ARM_CPU_VFIQ));
    }
    for (n = 0; n < NA51068_NUM_IRQ - 32; n++) {
        pic[n] = qdev_get_gpio_in(mp, n);
    }

    sysbus_create_simple("l2x0", NA51068_L2_BASE, NULL);

    memory_region_init_io(rel, OBJECT(machine), &na51068_release_ops,
                          g_malloc0(NA51068_RELEASE_SIZE), "na51068-release",
                          NA51068_RELEASE_SIZE);
    memory_region_add_subregion_overlap(sysmem, NA51068_RELEASE_BASE, rel, 1);

    dev = qdev_new("nvt-cg");
    qdev_prop_set_uint8(dev, "layout", 3);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, NA51068_CG_BASE, 1);

    dev = qdev_new("nvt-top");
    qdev_prop_set_uint32(dev, "chip-id", c->chip_id);
    qdev_prop_set_uint32(dev, "strap", na51068_boot_strap);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, NA51068_TOP_BASE, 1);

    /* NA51089's OTP controller: efuse_open() (shipped) polls its status. */
    sysbus_create_simple("nvt-otp", NA51068_OTP_BASE, NULL);

    /* The keyed watchdog of NA51089; the restart hook's MANUAL reset. */
    dev = qdev_new("nvt-wdt");
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, NA51068_WDT_BASE, 1);

    dev = qdev_new("nvt-fttmr010");
    qdev_prop_set_uint32(dev, "freq", 12000000);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, NA51068_TIMER_BASE, 1);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[NA51068_IRQ_TIMER]);

    /* The boot flash on the SPI020: nvt-flash's engine, Faraday registers */
    flash = qdev_new(TYPE_NVT_FLASH);
    qdev_prop_set_bit(flash, "spi020", true);
    if (na51068_flash_file) {
        qdev_prop_set_string(flash, "flash-file", na51068_flash_file);
    }
    object_property_add_child(OBJECT(machine), "nvt-flash", OBJECT(flash));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(flash), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(flash), 0, NA51068_FLASH_BASE, 1);
    sysbus_connect_irq(SYS_BUS_DEVICE(flash), 0, pic[NA51068_IRQ_FLASH]);

    for (n = 0; n < ARRAY_SIZE(na51068_sata); n++) {
        DriveInfo *hd[1] = { drive_get(IF_IDE, 0, n) };
        MemoryRegion *ghc = g_new(MemoryRegion, 1);
        DeviceState *bank;

        dev = qdev_new(TYPE_SYSBUS_AHCI);
        qdev_prop_set_uint32(dev, "num-ports", 1);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, na51068_sata[n].ahci,
                                1);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[na51068_sata[n].irq]);
        ahci_ide_create_devs(&SYSBUS_AHCI(dev)->ahci, hd);
        /* Not owned by the AHCI: its re-entrancy guard would block the
         * forwarded access. */
        memory_region_init_io(ghc, OBJECT(machine), &na51068_ghc_ops,
                              sysbus_mmio_get_region(SYS_BUS_DEVICE(dev), 0),
                              "na51068-sata.ghc", 4);
        memory_region_add_subregion_overlap(sysmem, na51068_sata[n].ahci +
                                            NA51068_AHCI_GHC, ghc, 2);

        bank = qdev_new("hisi-regbank");
        qdev_prop_set_uint32(bank, "size", 0x1000);
        qdev_prop_set_string(bank, "name", n ? "na51068-sata2-phy" :
                                              "na51068-sata-phy");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(bank), &error_fatal);
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(bank), 0, na51068_sata[n].phy,
                                1);
    }

    for (n = 0; n < ARRAY_SIZE(na51068_eth); n++) {
        dev = qdev_new("nvt-eqos");
        qemu_configure_nic_device(dev, true, NULL);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, na51068_eth[n].base,
                                1);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[na51068_eth[n].irq]);
    }

    for (n = 0; n < ARRAY_SIZE(na51068_gpio); n++) {
        char name[16];

        dev = qdev_new("nvt-ftgpio010");
        snprintf(name, sizeof(name), "gpio%d", n);
        object_property_add_child(OBJECT(machine), name, OBJECT(dev));
        if (n == 0) {
            /* the ES8310's bit-banged I2C (open drain, pulled up) */
            qdev_prop_set_uint32(dev, "pull-up",
                                 1u << NA51068_ES8310_SCL |
                                 1u << NA51068_ES8310_SDA);
        }
        gpio[n] = dev;
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, na51068_gpio[n].base,
                                1);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[na51068_gpio[n].irq]);
    }

    for (n = 0; n < ARRAY_SIZE(na51068_i2c); n++) {
        char name[16];

        dev = qdev_new("nvt-ftiic010");
        snprintf(name, sizeof(name), "i2c%d", n);
        object_property_add_child(OBJECT(machine), name, OBJECT(dev));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, na51068_i2c[n].base,
                                1);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[na51068_i2c[n].irq]);
        i2c[n] = dev;
        if (n == NA51068_XM_EEPROM_BUS &&
            (na51068_eeprom_buses & (1u << n))) {
            /* an AT24C08 where at24c.ko looks (not on the boards) */
            nvt_xm_eeprom_create((I2CBus *)qdev_get_child_bus(dev, "i2c"),
                                 na51068_eeprom_file);
        } else if (na51068_eeprom_buses & (1u << n)) {
            I2CSlave *ee = i2c_slave_new("at24c-eeprom",
                                         NA51068_EEPROM_ADDR);

            qdev_prop_set_uint32(DEVICE(ee), "rom-size", 256);
            i2c_slave_realize_and_unref(ee, (I2CBus *)qdev_get_child_bus(
                                        dev, "i2c"), &error_fatal);
        }
    }
    board = na51068_board_chips(machine, c, gpio, i2c, ahd_chips);
    /*
     * The RAM comes from -m (QEMU sizes it before board= is read): say
     * so when it is not the board's.
     */
    if (board && machine->ram_size != board->ram) {
        warn_report("na51068: board=%s has %" PRIu64 " MiB of DDR, the "
                    "machine %" PRIu64 " MiB (-m %" PRIu64 "M for the "
                    "board)", board->name, board->ram / MiB,
                    (uint64_t)machine->ram_size / MiB, board->ram / MiB);
    }

    dev = qdev_new("nvt-ftdmac030");
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, NA51068_DMAC_BASE, 1);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[NA51068_IRQ_DMAC]);
    /* the SPI020's DMA request is handshake 0 (the loader's NAND driver) */
    qdev_connect_gpio_out_named(flash, "drq", 0,
                                qdev_get_gpio_in_named(dev, "drq", 0));
    na51068_audio(machine, pic, dev);

    /* The SD host: a standard SDHCI 3.0, its vendor registers storage. */
    {
        DriveInfo *di = drive_get(IF_SD, 0, 0);
        DeviceState *bank = qdev_new("hisi-regbank");

        qdev_prop_set_uint32(bank, "size", 0x1000 - NA51068_SDHCI_VENDOR);
        qdev_prop_set_string(bank, "name", "na51068-sdc-vendor");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(bank), &error_fatal);
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(bank), 0, NA51068_SDHCI_BASE +
                                NA51068_SDHCI_VENDOR, 1);

        dev = qdev_new(TYPE_SYSBUS_SDHCI);
        qdev_prop_set_uint8(dev, "sd-spec-version", 3);
        qdev_prop_set_uint64(dev, "capareg", 0x057834b4);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, NA51068_SDHCI_BASE, 1);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[NA51068_IRQ_SDHCI]);
        if (di) {
            DeviceState *card = qdev_new(TYPE_SD_CARD);

            qdev_prop_set_drive_err(card, "drive", blk_by_legacy_dinfo(di),
                                    &error_fatal);
            qdev_realize_and_unref(card, qdev_get_child_bus(dev, "sd-bus"),
                                   &error_fatal);
        }
    }

    for (n = 0; n < ARRAY_SIZE(na51068_usb); n++) {
        DeviceState *bank;

        dev = qdev_new("nvt-usb");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        /* the EHCI over the glue it leaves unclaimed (nvt-usb.c) */
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 1, na51068_usb[n].base,
                                1);
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, na51068_usb[n].base,
                                2);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[na51068_usb[n].irq]);

        bank = qdev_new("hisi-regbank");
        qdev_prop_set_uint32(bank, "size", 0x1000);
        qdev_prop_set_string(bank, "name", n ? "na51068-u2phy1" :
                                              "na51068-u2phy0");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(bank), &error_fatal);
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(bank), 0, na51068_usb[n].phy,
                                1);
    }

    dev = qdev_new("nvt-rtc");
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, NA51068_RTC_BASE, 1);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[NA51068_IRQ_RTC]);

    for (n = 0; n < ARRAY_SIZE(na51068_crypto); n++) {
        dev = qdev_new(na51068_crypto[n].type);
        if (!strcmp(na51068_crypto[n].type, "nvt-hash")) {
            qdev_prop_set_bit(dev, "iv-reversed", true);    /* NA51055's */
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0,
                                na51068_crypto[n].base, 1);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           pic[na51068_crypto[n].irq]);
    }

    dev = qdev_new("nvt-na51068-pwm");
    object_property_add_child(OBJECT(machine), "pwm", OBJECT(dev));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, NA51068_PWM_BASE, 1);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[NA51068_IRQ_PWM]);

    dev = qdev_new("nvt-na51068-ir");
    object_property_add_child(OBJECT(machine), "ir", OBJECT(dev));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, NA51068_IR_BASE, 1);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[NA51068_IRQ_IR]);

    dev = qdev_new("nvt-thermal");
    object_property_add_child(OBJECT(machine), "thermal", OBJECT(dev));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, NA51068_THERMAL_BASE, 1);

    /*
     * VPE321, the scaler ("nvt,vpe321", vpe321_drv.ko; the SDK's GPL
     * vpe321_drv_hw.h / _ll.h): GLOCTL bit 31 fires the link list at
     * 0x300 (bit 30 a single job), 0x400 the status, bit 0 frame done,
     * bit 2 list done, written back to clear; no enable register.  The
     * list is NA51103's VPE format (VPE321_LLCMD_*: 0x8F000000 | offset
     * writes, 1 << 29 "next", 0 the end); every job of a list ("next",
     * end) is scaled (work=vpe321, see nvt-engine.c).
     */
    dev = qdev_new("nvt-engine");
    qdev_prop_set_string(dev, "name", "nvt-vpe321");
    qdev_prop_set_uint32(dev, "size", 0x2000);
    qdev_prop_set_uint32(dev, "fire-reg", 0x000);
    qdev_prop_set_uint32(dev, "fire-mask", 0xC0000000);
    qdev_prop_set_uint32(dev, "sts-reg", 0x400);
    qdev_prop_set_uint32(dev, "done-bits", 0x5);
    qdev_prop_set_uint32(dev, "ll-reg", 0x300);
    qdev_prop_set_uint32(dev, "ll-fire-mask", 0x80000000);
    qdev_prop_set_uint32(dev, "ll-hi-reg", 0x1FFC); /* 32-bit: none */
    qdev_prop_set_uint32(dev, "ll-off-mask", 0x1FFC);
    qdev_prop_set_string(dev, "work", "vpe321");
    /*
     * HDAL's YUV420 is NV21 on this chip (the NT9832x SDK's
     * vendor_common.h): the engines with no order of their own -- VPE321,
     * the OSG, DEI321, the capture, the decoder, the LCD310 and the JPEG
     * codec -- hold 4:2:0 chroma Cr first (docs/novatek.md, "YUV 4:2:0
     * chroma order")
     */
    qdev_prop_set_bit(dev, "yuv420-nv21", true);
    object_property_add_child(OBJECT(machine), "vpe321", OBJECT(dev));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, NA51068_VPE321_BASE, 1);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[NA51068_IRQ_VPE321]);

    /*
     * The OSG ("nvt,nvt_osg", kdrv_osg.ko 1.02.2): NA51103's engine
     * (the SDK's GPL osg_drv_reg_int.h is the same map) without the
     * address bits 35:32 at 0x340.  Writing the list address to 0x30
     * starts it; 0x70 the status, bit 0 done, written back; the lists
     * are NA51103's (ll-format 2: writes 0x8000F000 | offset, 0x2 "run
     * the job", 0x3 first for a rotation pass, 0 the end); GLB bit 3
     * fires a single job.  Masks are drawn (work=osg).
     */
    dev = qdev_new("nvt-engine");
    qdev_prop_set_string(dev, "name", "nvt-osg");
    qdev_prop_set_uint32(dev, "size", 0x1000);
    qdev_prop_set_uint32(dev, "fire-reg", 0x030);
    qdev_prop_set_uint32(dev, "fire-mask", 0xFFFFFFF8);
    qdev_prop_set_uint32(dev, "sts-reg", 0x070);
    qdev_prop_set_uint32(dev, "done-bits", 0x1);
    qdev_prop_set_uint32(dev, "ll-reg", 0x030);
    qdev_prop_set_uint32(dev, "ll-fire-mask", 0xFFFFFFF8);
    qdev_prop_set_uint32(dev, "ll-hi-reg", 0xFFC);  /* 32-bit: none */
    qdev_prop_set_uint32(dev, "ll-off-mask", 0xFFC);
    qdev_prop_set_uint32(dev, "ll-format", 2);
    qdev_prop_set_string(dev, "work", "osg");
    qdev_prop_set_bit(dev, "yuv420-nv21", true);
    qdev_prop_set_uint32(dev, "single-reg", 0x000);
    qdev_prop_set_uint32(dev, "single-mask", 0x8);
    object_property_add_child(OBJECT(machine), "osg", OBJECT(dev));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, NA51068_OSG_BASE, 1);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[NA51068_IRQ_OSG]);

    /*
     * The display path: LCD310 (the SDK's "lcd300") scans out over the
     * VGA DAC and the HDMI transmitter; a monitor is on HDMI.  LCD210
     * and the TVE100 (CVBS) come after it: theirs is the second console.
     */
    dev = qdev_new("nvt-lcd300");
    qdev_prop_set_bit(dev, "vtc", true);
    qdev_prop_set_bit(dev, "yuv420-nv21", true);
    object_property_add_child(OBJECT(machine), "lcd300", OBJECT(dev));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, NA51068_LCD300_BASE, 1);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[NA51068_IRQ_LCD300]);

    dev = qdev_new("nvt-hdmi");
    qdev_prop_set_bit(dev, "hotplug", true);
    object_property_add_child(OBJECT(machine), "hdmi", OBJECT(dev));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, NA51068_HDMI_BASE, 1);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[NA51068_IRQ_HDMI]);
    {
        /* the monitor's EDID on the DDC bus, while it is plugged in */
        I2CSlave *ddc = i2c_slave_new("nvt-hdmi-ddc", 0x50);

        object_property_set_link(OBJECT(ddc), "hdmi", OBJECT(dev),
                                 &error_fatal);
        i2c_slave_realize_and_unref(ddc, (I2CBus *)qdev_get_child_bus(
                                    i2c[NA51068_HDMI_DDC_BUS], "i2c"),
                                    &error_fatal);
    }
    nvt_cvbs_create(machine, NA51068_LCD210_BASE, pic[NA51068_IRQ_LCD210],
                    NA51068_TVE_BASE, pic[NA51068_IRQ_TVE]);

    /*
     * The video capture block (vcap316_common.ko): NA51103's VCAP316
     * model in NA51068's per-channel layout; its sync tick is SPI 5 and
     * each frame is a test pattern (hw/misc/nvt-vcap316.c).
     */
    dev = qdev_new("nvt-vcap316");
    qdev_prop_set_bit(dev, "na51068", true);
    qdev_prop_set_bit(dev, "yuv420-nv21", true);
    object_property_add_child(OBJECT(machine), "vcap", OBJECT(dev));
    /* the AHD decoders' ports on the XCAP pads; TOP 0xC0 picks a VI's pad */
    qdev_prop_set_uint64(dev, "top-mux", NA51068_TOP_BASE + 0xC0);
    if (na51068_ahd_xcap) {
        qdev_prop_set_uint32(dev, "xcap", na51068_ahd_xcap);
    } else if (board) {
        qdev_prop_set_uint32(dev, "xcap", board->xcap);
    }
    for (n = 0; n < ARRAY_SIZE(ahd_chips); n++) {
        static const char *const links[] = { "ahd", "ahd1", "ahd2", "ahd3" };

        if (ahd_chips[n] && object_dynamic_cast(ahd_chips[n], TYPE_XM_AHD)) {
            object_property_set_link(OBJECT(dev), links[n], ahd_chips[n],
                                     &error_fatal);
        }
    }
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, NA51068_VCAP_BASE, 1);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[NA51068_IRQ_VCAP]);

    /*
     * The H.26x encoder (h26xenc.ko) is NA51103's engine generation with a
     * wrapper in front: its codec registers sit 0x3000 into the tree's
     * window, which nvt-media's "venc" models (link lists, the report,
     * nvt-h26x.c's pictures); the wrapper stays unimplemented.  The JPEG
     * codec is a Faraday FTMCP100: nvt-media's "jpg68".
     */
    dev = qdev_new("nvt-media");
    qdev_prop_set_string(dev, "engine", "venc");
    qdev_prop_set_uint32(dev, "size", 0x2000);
    /* SCE sources: the stand-in nvt-vcap316 / VPE321 write (nvt-sce.h) */
    qdev_prop_set_bit(dev, "sce-standin", true);
    qdev_prop_set_bit(dev, "venc-fast", na51068_venc_fast);
    object_property_add_child(OBJECT(machine), "venc", OBJECT(dev));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, NA51068_VENC_BASE, 1);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[NA51068_IRQ_VENC]);

    dev = qdev_new("nvt-media");
    qdev_prop_set_string(dev, "engine", "jpg68");
    qdev_prop_set_uint32(dev, "size", 0x100000);
    qdev_prop_set_bit(dev, "yuv420-nv21", true);
    object_property_add_child(OBJECT(machine), "jpg", OBJECT(dev));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, NA51068_JPG_BASE, 1);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[NA51068_IRQ_JPG]);

    /*
     * The H.264 / H.265 decoder (h26xdec.ko): NA51103's block in a 16 KiB
     * window (nvt-h26xdec.c, na51068=on); H.265 out as the hardware's
     * 16x2 tiles, as nothing here reads it back raster.
     */
    dev = qdev_new("nvt-h26xdec");
    qdev_prop_set_bit(dev, "na51068", true);
    qdev_prop_set_bit(dev, "hevc-16x2", true);
    qdev_prop_set_bit(dev, "yuv420-nv21", true);
    object_property_add_child(OBJECT(machine), "h26xdec", OBJECT(dev));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, NA51068_H26XDEC_BASE, 1);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[NA51068_IRQ_H26XDEC]);

    /*
     * DEI321, the deinterlacer (dei321_drv.ko, "nvt,dei321", SPI 18): the
     * list's address at 0x180, CTRL (0x000) bit 31 fires it; 0x01C the
     * status, which the driver writes 5 to before each fire and its ISR
     * reads: bits 0 and 2 (frame and list done) complete the jobs, bits 1
     * and 3 are errors; written back to clear.  No address bits above 31,
     * no interrupt enable.  Commands: 0x8000F000 | offset writes, 0x2..
     * "next" (address bits 31:24 in hi[7:0]), 0 the end -- nvt-engine's
     * list format 0.  The fields are woven into the destination (work=dei).
     */
    dev = qdev_new("nvt-engine");
    qdev_prop_set_string(dev, "name", "nvt-dei321");
    qdev_prop_set_uint32(dev, "size", 0x1000);
    qdev_prop_set_uint32(dev, "fire-reg", 0x000);
    qdev_prop_set_uint32(dev, "fire-mask", 0x80000000);
    qdev_prop_set_uint32(dev, "sts-reg", 0x01C);
    qdev_prop_set_uint32(dev, "done-bits", 0x5);
    qdev_prop_set_uint32(dev, "ll-reg", 0x180);
    qdev_prop_set_uint32(dev, "ll-fire-mask", 0x80000000);
    qdev_prop_set_uint32(dev, "ll-hi-reg", 0x184);
    qdev_prop_set_uint32(dev, "ll-off-mask", 0xFFC);
    qdev_prop_set_string(dev, "work", "dei");
    qdev_prop_set_bit(dev, "yuv420-nv21", true);
    object_property_add_child(OBJECT(machine), "dei321", OBJECT(dev));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, NA51068_DEI321_BASE, 1);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[NA51068_IRQ_DEI321]);

    /* The TS demuxer (nvt_tse.ko; hw/misc/nvt-tse.c) */
    dev = qdev_new("nvt-tse");
    object_property_add_child(OBJECT(machine), "tse", OBJECT(dev));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, NA51068_TSE_BASE, 1);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[NA51068_IRQ_TSE]);

    /*
     * 2D graphics (the open driver's docs/gm2d.md): the GM2D, whose
     * command lists also program the SSCA scaler beside it; the SSCA is
     * NA51103's (nvt-engine work=ssca) without the UV address registers.
     * gm2d.ko fires the SSCA with CTRL bit 1 from the GM2D's list, with
     * its interrupt (INTEN 0x08 [31]) off.
     */
    dev = qdev_new("nvt-gm2d");
    qdev_prop_set_uint64(dev, "ssca-base", NA51068_SSCA_BASE);
    object_property_add_child(OBJECT(machine), "gm2d", OBJECT(dev));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, NA51068_GM2D_BASE, 1);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[NA51068_IRQ_GM2D]);

    dev = qdev_new("nvt-engine");
    qdev_prop_set_string(dev, "name", "nvt-ssca");
    qdev_prop_set_string(dev, "work", "ssca");
    qdev_prop_set_uint32(dev, "size", 0x100);
    qdev_prop_set_uint32(dev, "fire-reg", 0x000);
    qdev_prop_set_uint32(dev, "fire-mask", 0x2);
    qdev_prop_set_uint32(dev, "sts-reg", 0x00C);
    qdev_prop_set_uint32(dev, "en-reg", 0x008);
    qdev_prop_set_uint32(dev, "done-bits", 0x80000000);
    qdev_prop_set_uint32(dev, "delay-us", 10);
    qdev_prop_set_bit(dev, "uv-follows", true);
    object_property_add_child(OBJECT(machine), "ssca", OBJECT(dev));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, NA51068_SSCA_BASE, 1);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, pic[NA51068_IRQ_SSCA]);

    /*
     * The two DDR controllers with their arbiters (the tree's nvt_arb
     * windows) and their paged DDR3 / DDR4 PHYs at +0x8000, which the
     * loader trains.
     */
    for (n = 0; n < 2; n++) {
        dev = qdev_new("nvt-ddrc");
        qdev_prop_set_bit(dev, "phy-pages", true);
        qdev_prop_set_uint32(dev, "phy-offset", 0x8000);
        qdev_prop_set_bit(dev, "vref-strobe", true);
        /* the PHY's per-lane sweep and QSEN are NA51090's */
        qdev_prop_set_bit(dev, "psdk", true);
        qdev_prop_set_bit(dev, "qsen-match", true);
        qdev_prop_set_bit(dev, "na51090", true);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0,
                                n ? 0xFD600000 : 0xFC400000, 1);
    }

    for (n = 0; n < ARRAY_SIZE(na51068_storage); n++) {
        dev = qdev_new("hisi-regbank");
        qdev_prop_set_uint32(dev, "size", na51068_storage[n].size);
        qdev_prop_set_string(dev, "name", na51068_storage[n].name);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0,
                                na51068_storage[n].base, 1);
    }

    for (n = 0; n < ARRAY_SIZE(na51068_uarts); n++) {
        serial_mm_init(sysmem, na51068_uarts[n].base, 2,
                       pic[na51068_uarts[n].irq], 48000000 / 16,
                       serial_hd(n), DEVICE_LITTLE_ENDIAN);
    }

    if (machine->kernel_filename && !machine->dtb) {
        error_report("novatek: %s needs a board device tree (-dtb), such "
                     "as the SDK's cfg_98323_DDR4_4GX1_NOR_EVB "
                     "nvt-na51068-evb.dts built",
                     MACHINE_GET_CLASS(machine)->name);
        exit(1);
    }
    /* arm_load_kernel() rewrites the tree's /memory with this */
    binfo.ram_size = MIN(c->linux_mem, machine->ram_size);
    binfo.loader_start = 0;
    binfo.write_secondary_boot = na51068_write_secondary;
    binfo.secondary_cpu_reset_hook = na51068_reset_secondary;
    arm_load_kernel(cpu[0], machine, &binfo);

    /*
     * No -kernel: boot the flash the way the SDK's loader does (the same
     * fdt / uboot partitions and SHMINFO handoff as NA51089).
     */
    if (!machine->kernel_filename && na51068_flash_file) {
        nvt_rom_set_loader_file(na51068_boot_file);
        /* the loader in its SRAM (LDS_LZ.lds 0xFE080000), or the stand-in */
        static const NvtRomConfig rc = {
            NA51068_SRAM_BASE, NA51068_SRAM_SIZE, 0xFE0F8000, 0xFE200000, 2,
        };

        if (nvt_flash_has_loader(NVT_FLASH(flash), rc.sram_base,
                                 rc.sram_size)) {
            nvt_rom_boot(NVT_FLASH(flash), &rc);
        } else {
            nvt_flash_boot(NVT_FLASH(flash), machine->ram_size, false);
        }
    }
}

#define DEFINE_NA51068_MACHINE(namestr, tag, config)                 \
    static void tag##_init(MachineState *machine)                    \
    {                                                                \
        na51068_init(machine, &config);                              \
    }                                                                \
    static void tag##_machine_init(MachineClass *mc)                 \
    {                                                                \
        mc->desc = config.desc;                                      \
        mc->init = tag##_init;                                       \
        mc->default_ram_size = config.ram_size_default;              \
        mc->default_ram_id = "na51068.ram";                          \
        mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-a9");       \
        mc->max_cpus = 2;                                            \
        mc->default_cpus = 2;                                        \
        mc->ignore_memory_transaction_failures = true;               \
        object_class_property_add(OBJECT_CLASS(mc), "boot-strap",    \
            "uint32", na51068_get_boot_strap, na51068_set_boot_strap,\
            NULL, NULL);                                             \
        object_class_property_add_str(OBJECT_CLASS(mc), "boot-file", \
            na51068_get_boot_file, na51068_set_boot_file);           \
        object_class_property_set_description(OBJECT_CLASS(mc),      \
            "boot-file", "loader image the mask ROM got by TFTP or " \
            "UART, in place of the flash's");                        \
        object_class_property_add_str(OBJECT_CLASS(mc), "flash-file",\
            na51068_get_flash_file, na51068_set_flash_file);         \
        object_class_property_set_description(OBJECT_CLASS(mc),      \
            "flash-file", "SPI NOR image on the SPI020 (or a 128 / "  \
            "256 MiB SPI NAND image); writes go back to it");        \
        object_class_property_add_str(OBJECT_CLASS(mc), "audio-out", \
            na51068_get_audio_out, na51068_set_audio_out);           \
        object_class_property_set_description(OBJECT_CLASS(mc),      \
            "audio-out", "prefix of the files the SSPs' playback "   \
            "goes to (<prefix>-ssp<n>.raw, s16le)");                 \
        object_class_property_add(OBJECT_CLASS(mc), "eeprom-buses",  \
            "uint32", na51068_get_eeprom_buses,                      \
            na51068_set_eeprom_buses, NULL, NULL);                   \
        object_class_property_set_description(OBJECT_CLASS(mc),      \
            "eeprom-buses", "I2C buses with an EEPROM at 0x50, a "  \
            "mask (default 0x1): bus 0 a 24C02, the SDK's; bus 2 an " \
            "AT24C08 where Xiongmai's at24c.ko looks (0x50..0x53, "  \
            "eeprom-file), which the boards do not fit");            \
        na51068_board_props(OBJECT_CLASS(mc), config.board_names);   \
    }                                                                \
    DEFINE_MACHINE_ARM(namestr, tag##_machine_init)

DEFINE_NA51068_MACHINE("nt98323", nt98323, nt98323_soc)
DEFINE_NA51068_MACHINE("nt98321", nt98321, nt98321_soc)
