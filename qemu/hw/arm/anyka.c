/*
 * Anyka AK39xx IP-camera SoC machines.
 *
 * Table-driven like hisilicon.c, xiongmai.c and goke.c; include/hw/arm/
 * anyka.h has the family.  Boots a camera's SPI-NOR image (flash-file=)
 * the way the mask ROM does, or a kernel with -kernel.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "qemu/bswap.h"
#include "qemu/cutils.h"
#include "hw/arm/boot.h"
#include "hw/arm/machines-qom.h"
#include "hw/arm/anyka.h"
#include "hw/boards.h"
#include "hw/irq.h"
#include "hw/loader.h"
#include "hw/i2c/i2c.h"
#include "hw/i2c/image-sensor.h"
#include "hw/misc/ak-l2.h"
#include "hw/misc/ak-sysctrl.h"
#include "hw/misc/unimp.h"
#include "hw/qdev-properties.h"
#include "hw/sd/sd.h"
#include "hw/ssi/ssi.h"
#include "hw/sysbus.h"
#include "net/net.h"
#include "system/address-spaces.h"
#include "system/block-backend.h"
#include "system/blockdev.h"
#include "system/system.h"
#include "target/arm/cpu.h"

#define AK_SYSCTRL_BASE     0x08000000
#define AK_SPI0_BASE        0x20120000
#define AK_ASPEN_SPI0_BASE  0x21100000
#define AK_SPI1_BASE        0x20128000
#define AK_UART0_BASE       0x20130000
#define AK_UART1_BASE       0x20138000
#define AK_L2_CTRL_BASE     0x20140000
#define AK_GPIO_BASE        0x20170000
#define AK_USB_BASE         0x20200000
#define AK_DDRC_BASE        0x21000000
#define AK_MAC_BASE         0x20300000
#define AK_AV130_MAC_BASE   0x20240000      /* ethernet@0x20240000 */
#define AK_AV130_INTC_BASE  0x21100000
#define AK_AV130_IRQ_SYSCTRL 3              /* top bit: bank 1, SYSCTRL */
#define AK_IRQ_USB          18              /* the DTs' usb@20200000: */
#define AK_IRQ_USB_DMA      19              /*   <0x12 0>, <0x13 0> */
#define AK_AV130_L2_VA      0xF1000000      /* the kernel's AK_VA_L2MEM */
#define AK_L2_MEM_BASE      0x48000000
#define AK_DDR_BASE         0x80000000

#define AK_IRQ_SPI0         8
#define AK_IRQ_SPI1         9
#define AK_IRQ_UART0        10
#define AK_IRQ_UART1        11
#define AK_ASPEN_UART2_BASE 0x201A0000
#define AK_ASPEN_IRQ_UART2  24
#define AK_ASPEN_L2_1_BASE  0x201A8000      /* l2-buffer_1: */
#define AK_ASPEN_L2_1_MEM   0x58000000      /*   its SRAM */
#define AK_ASPEN_IRQ_L2_1   25
#define AK_IRQ_L2           12
#define AK_IRQ_ISP          1
#define AK_IRQ_GPIO         15
#define AK_IRQ_MAC          16
#define AK_IRQ_VENC         2
#define AK_VENC_BASE        0x20020000
#define AK_EV300L_VENC_BASE 0x21400000

/* arch/arm/tools/mach-types: anyka_ak39xx, every board file uses it. */
#define AK_MACH_AK39XX      3892

/*
 * Blocks with no model: plain storage, so the vendor drivers' read-modify-
 * writes and probes find their registers (mach-ak39 map.h, the EV330 DTS).
 */
static const struct {
    const char *name;
    hwaddr base;
    uint32_t size;
} ak_regbanks[] = {
    { "ak-isp",     0x20000000, 0x20000 },
    { "ak-venc",    AK_VENC_BASE, 0x10000 },  /* EV200: ak-h8290 */
    { "ak-dac",     0x20110000, 0x8000 },
    { "ak-adc",     0x20118000, 0x8000 },
    { "ak-irda",    0x20160000, 0x10000 },
    { "ak-encrypt", 0x20180000, 0x10000 },
    { "ak-mipi",    0x20400000, 0x100000 },
};

/*
 * AK3918EV200: 64 MiB DDR2.  Its boards report one of two IDs (the 4.4
 * port's mach-ak39ev330.c accepts both); 0x20150200 is the one the
 * EV200 camera dumps carry.
 */
static const AkSoCConfig ak3918ev200_soc = {
    .desc               = "Anyka AK3918EV200 (ARM926EJ-S, 64 MB DDR2)",
    .chip_id            = 0x20150200,
    .ram_size_default   = 64 * MiB,
    .num_timers         = 5,
    .flash_cs_gpio      = -1,
    .i2c_layout         = 1,
    .isp2               = true,
    .adda               = true,
    /* the lab board's (and the Gwell boards'): OpenIPC's sc1345 driver */
    .default_sensor     = "sc1345",
    .sensor_reset_gpio  = -1,
    .venc_h8290         = true,
    .usb_host           = true,
    /* 80 pins: SPI0's WP and HOLD are not bonded out (OpenIPC/linux#409) */
    .spi0_no_quad       = true,
    /*
     * The IR-cut filter on one pad, 42, held high for night: the
     * A03AK2H1N_JW_SC1345's, as its owner measured it (OpenIPC/majestic#468:
     * 42 high swings the filter out and holds it, low lets its spring bring
     * it back, 41 is not wired), and the one pad the Yoosee stock firmware
     * names (ioremap_ircut=00042).  OpenIPC's EV200 device tree, from the
     * SDK board, names two, ircut_a 42 / ircut_b 41: ircut-gpios=42:41 is
     * that bridge.
     */
    .ircut_gpio         = { 42, -1 },
};

/*
 * The EV300's L2 prefetch memory: no more than 0x50000 bytes is known to
 * be used on it (the EV330's library gives any core but the EV330's
 * 0x50000; the EV300 SDK's gives 0x48000, and the EV300 codes cleanly).
 */
#define AK_EV300_L2         0x50000

/* AnyCloud39EV300: mach-ak39 cpu.c AKCPU_VALUE for all three parts. */
static const AkSoCConfig ak3916ev300_soc = {
    .desc               = "Anyka AK3916EV300 (ARM926EJ-S, 64 MB DDR2)",
    .chip_id            = 0x20160100,
    .ram_size_default   = 64 * MiB,
    .num_timers         = 5,
    .flash_cs_gpio      = -1,
    .i2c_layout         = 1,
    .venc_allegro       = true,
    .venc_l2_size       = AK_EV300_L2,
    .sar_ev300          = true,
};

/*
 * The camera input is the HeimVision PE3020-W's (ak3918ev300-heimvision-
 * pe3020w.dts, OpenIPC/builder#234): a JX-F37 on I2C 0 at 0x40, one MIPI
 * lane, 25 fps, its reset on GPIO 79 (active low).  Other EV300 boards
 * differ: the TECKIN TC100 has a JX-F23 with its reset on the EVB's GPIO 49
 * (sensor=jxf23,sensor-reset=49).
 */
static const AkSoCConfig ak3918ev300_soc = {
    .desc               = "Anyka AK3918EV300 (ARM926EJ-S, 64 MB DDR2)",
    .chip_id            = 0x20160100,
    .ram_size_default   = 64 * MiB,
    .num_timers         = 5,
    .flash_cs_gpio      = -1,
    .i2c_layout         = 1,
    .venc_allegro       = true,
    .venc_l2_size       = AK_EV300_L2,
    .sar_ev300          = true,
    .isp2               = true,
    .adda               = true,
    .isp2_ev300         = true,
    .isp_fps            = 25,
    .default_sensor     = "jxf37",
    .sensor_reset_gpio  = 79,
};

static const AkSoCConfig ak3919ev300_soc = {
    .desc               = "Anyka AK3919EV300 (ARM926EJ-S, 128 MB DDR2)",
    .chip_id            = 0x20160100,
    .ram_size_default   = 128 * MiB,
    .num_timers         = 5,
    .flash_cs_gpio      = -1,
    .i2c_layout         = 1,
    .venc_allegro       = true,
    .venc_l2_size       = AK_EV300_L2,
    .sar_ev300          = true,
};

/*
 * AnyCloud V500: mach-ak39ev330.c AKCPU_VALUE, ten timers, and the boot
 * flash's chip select on GPIO 25 (the dumps' DTS: spi0 cs-gpios).
 *
 * Its encoder is the EV300's Allegro core at 0x20020000 (the same
 * anycloud_ak39ev330_common.dtsi vencoder node, uio_vcodec, interrupt 2),
 * but with less L2: the EV330's own libakv_encode (V3.0.35, in the stock
 * firmware of AK3918EV330 cameras) reads ID3 at 0x2002800C, and where it
 * is 0xC0FC73FC -- what an AK3918EV330 reads (OpenIPC/majestic#521) --
 * gives the scheduler 0x28000 bytes of L2 prefetch, where any other core
 * gets 0x50000 and the EV300 SDK's library (V2.2.21) 0x48000 everywhere.
 * With 0x48000 an EV330 codes coloured blocks into its P pictures, with
 * 0x28000 not: the model's L2 is 0x28000 (ingenic-avpu "l2-size").
 *
 * The ISP2 and the sensor are those of OpenIPC's generic EV330 board
 * (ak3918ev330-demb.dts on the EVB tree EVB_CBD_AK3918EV330_V1.0.0.dts:
 * the open ISP2 host on isp@20000000, the sensor on I2C 0 with its reset
 * on GPIO 49).  The ISP is the EV300's core with a longer register table
 * (ak-isp "ev330"), which a kernel has to know (OpenIPC/linux#932); the
 * encoder needs that kernel's ION carve-out and uio_vcodec binding too.  The reporter's Rollei IPC-88 has a CV2003, which that
 * kernel has no driver for; its sensors are the EV300 SDK's, so the
 * machine's default is the JX-F37 OpenIPC ships a tuning for.
 */
static const AkSoCConfig ak3918ev330_soc = {
    .desc               = "Anyka AK3918EV330 (ARM926EJ-S, 64 MB DDR2)",
    .chip_id            = 0x20160101,
    .ram_size_default   = 64 * MiB,
    .num_timers         = 10,
    .has_efuse          = true,
    .flash_cs_gpio      = 25,
    .i2c_layout         = 2,
    .venc_allegro       = true,
    .venc_id3           = 0xC0FC73FC,
    .venc_l2_size       = 0x28000,
    .isp2               = true,
    .adda               = true,
    .isp2_ev300         = true,
    .isp2_ev330         = true,
    .isp_fps            = 25,
    .default_sensor     = "jxf37",
    .sensor_reset_gpio  = 49,
};

static const AkSoCConfig ak3919ev330_soc = {
    .desc               = "Anyka AK3919EV330 (ARM926EJ-S, 128 MB DDR2)",
    .chip_id            = 0x20160101,
    .ram_size_default   = 128 * MiB,
    .num_timers         = 10,
    .has_efuse          = true,
    .flash_cs_gpio      = 25,
    .i2c_layout         = 2,
    .venc_allegro       = true,
    .venc_id3           = 0xC0FC73FC,
    .venc_l2_size       = 0x28000,
};

/*
 * AK3918EV300L: the AnyCloud39AV130 SDK's unified tree (arch-ak3918ev300l,
 * anycloud_ak3918ev300l*.dtsi), 64 MiB, ten timers in the EV330 layout,
 * the EV200 / EV300 interrupt controller (ak_irq_v2.c falls back to it),
 * SPI0 at 0x21100000.  Chip ID: anyka-socinfo.c reads SYSCTRL +0 >> 8 =
 * 0x535434 ("4TS"); ipctool sees 0x53543400.
 */
static const AkSoCConfig ak3918ev300l_soc = {
    .desc               = "Anyka AK3918EV300L (ARM926EJ-S, 64 MB DDR2)",
    /*
     * 0x18 as a V380 dual-lens camera read it under OpenIPC U-Boot and
     * kernel (OpenIPC/firmware#3312): CSI0_SCLK on from the crystal with
     * divider 9, CSI1_SCLK off.  The sensors probe at boot, before anything
     * enables a clock, so one is on from power-on or U-Boot.
     */
    .csi_reset          = 0x049C2507,
    .chip_id            = 0x53543400,
    .ram_size_default   = 64 * MiB,
    .num_timers         = 10,
    .flash_cs_gpio      = -1,
    .i2c_layout         = 2,
    .aspen              = true,
    .venc_regmode       = true,
    .venc_id3           = 0xE2BF9BBC,
};

/*
 * AK3918AV100: the AnyCloud39AV100 SDK V1.12 (kernel 4.4.282, U-Boot
 * 2019.10, anycloud_ak3918av100*.dtsi).  The EV300L's map and drivers,
 * socinfo 0x535335.  Two DDR sizes, one die: AK3918AV100N / P and KM01N
 * have 64 MiB (anycloud_ak3918av100np.dtsi), AK3918AV100X / XP and KM01D
 * 128 MiB (anycloud_ak3918av100x.dtsi); the SDK's DDR scripts differ only
 * in the DDRC row setting.  Names as OpenIPC's: ak3918av100 (64 MiB),
 * ak3918av100x (128 MiB).
 */
static const AkSoCConfig ak3918av100_soc = {
    .desc               = "Anyka AK3918AV100N/P, KM01N (ARM926EJ-S, 64 MB DDR2)",
    .chip_id            = 0x53533500,
    .ram_size_default   = 64 * MiB,
    .num_timers         = 10,
    .flash_cs_gpio      = -1,
    .i2c_layout         = 2,
    .has_efuse          = true,
    .aspen              = true,
    .av100              = true,
    .adda               = true,
    .venc_regmode       = true,
    .venc_id3           = 0x2FB246AF,
    .usb_host           = true,
};

/*
 * AK3918AV130 (anyka,ak3918av130; EVB_CBDM_AK3918av130 in the first dump,
 * owner report r-5uwdebux): U-Boot 2019.10.0-V4.0.x, the AV100 map and
 * blocks, plus a tick timer at 0x21110000 and a FIFO UART.  64 MiB: its
 * U-Boot prints "DRAM: 64 MiB" (the DT's 128 MiB /memory is a placeholder;
 * the AV130 SDK's 64 MiB burn configs name the AV130N).  SYSCTRL + 0 reads
 * the AV100's ID; the AV130's is at SYSCTRL + 0x3FC (0x565735xx, as ipctool
 * reads it).  The kernel (4.4.302, CONFIG_MACH_AK3918AV130 in the AnyCloud39
 * AV130 SDK) takes its interrupts and timers from 0x21100000 instead of the
 * system controller (ak_irq_v2.c, ak_timer_common.h): ak-av130-intc.
 */
static const AkSoCConfig ak3918av130_soc = {
    .desc               = "Anyka AK3918AV130N (ARM926EJ-S, 64 MB DDR2)",
    .chip_id            = 0x53533500,
    .chip_id_av         = 0x56573500,
    .ram_size_default   = 64 * MiB,
    .num_timers         = 10,
    .flash_cs_gpio      = -1,
    .i2c_layout         = 2,
    .has_efuse          = true,
    .aspen              = true,
    .av100              = true,
    .av130              = true,
    .usb_host           = true,
};

static const AkSoCConfig ak3918av100x_soc = {
    .desc               = "Anyka AK3918AV100X/XP, KM01D (ARM926EJ-S, 128 MB DDR2)",
    .chip_id            = 0x53533500,
    .ram_size_default   = 128 * MiB,
    .num_timers         = 10,
    .flash_cs_gpio      = -1,
    .i2c_layout         = 2,
    .has_efuse          = true,
    .aspen              = true,
    .av100              = true,
    .adda               = true,
    .venc_regmode       = true,
    .venc_id3           = 0x2FB246AF,
    .usb_host           = true,
};

#define TYPE_AK_MACHINE MACHINE_TYPE_NAME("anyka")
OBJECT_DECLARE_SIMPLE_TYPE(AkMachineState, AK_MACHINE)

struct AkMachineState {
    MachineState parent_obj;
    char *flash_file;
    uint32_t flash_jedec;
    char *sensor;
    char *sensor_reset;
    char *sensors;
    char *ircut_gpios;
    /* ircut-gpios as parsed: set, and the pads ([1] -1 for one pad) */
    bool ircut_set;
    int ircut_pad[2];
    /* usb-power-gpio: the pad switching the USB port's module, or -1 */
    char *usb_power;
    int usb_power_pad;
};

static char *ak_machine_get_sensor(Object *obj, Error **errp)
{
    return g_strdup(AK_MACHINE(obj)->sensor);
}

static void ak_machine_set_sensor(Object *obj, const char *value,
                                  Error **errp)
{
    AkMachineState *s = AK_MACHINE(obj);

    g_free(s->sensor);
    s->sensor = g_strdup(value);
}

static char *ak_machine_get_sensors(Object *obj, Error **errp)
{
    return g_strdup(AK_MACHINE(obj)->sensors);
}

static void ak_machine_set_sensors(Object *obj, const char *value,
                                   Error **errp)
{
    AkMachineState *s = AK_MACHINE(obj);

    g_free(s->sensors);
    s->sensors = g_strdup(value);
}

/*
 * sensors=NAME@ADDR:RESET[;...]: several sensors on I2C 0, each at its
 * own address with its own active-low reset (RESET a GPIO, or none).
 * The AK3918EV300L V380 dual-lens board (OpenIPC/firmware#3312) has two
 * SC1346 behind one MIPI switch: sc1346@0x30:19;sc1346@0x32:18, the
 * addresses and resets of its stock device tree, and the two the vendor
 * driver probes on the generic image with check_id=1.  Returns how many
 * it created.
 */
#define AK_MAX_SENSORS 4

static int ak_create_sensors(const char *list, I2CBus *bus,
                             DeviceState **sns, int *reset, int *mclk)
{
    g_auto(GStrv) items = g_strsplit(list, ";", -1);
    int n = 0;

    for (char **it = items; *it && **it; it++) {
        char *at = strchr(*it, '@');
        char *colon = at ? strchr(at, ':') : NULL;
        char *clk = colon ? strchr(colon + 1, ':') : NULL;
        uint64_t addr, pin = 0, clkn = 0;

        if (n == AK_MAX_SENSORS || !at || !colon) {
            error_report("sensors: NAME@ADDR:RESET[;...], at most %d "
                         "(\"%s\")", AK_MAX_SENSORS, *it);
            exit(1);
        }
        *at = *colon = '\0';
        if (clk) {
            *clk++ = '\0';
            if (qemu_strtou64(clk, NULL, 0, &clkn) || clkn > 1) {
                error_report("sensors: %s: the sensor clock is 0 (CSI0_SCLK) "
                             "or 1 (CSI1_SCLK)", *it);
                exit(1);
            }
        }
        if (!image_sensor_known(*it)) {
            error_report("sensors: %s is not in the image-sensor "
                         "catalogue", *it);
            exit(1);
        }
        if (qemu_strtou64(at + 1, NULL, 0, &addr) || addr < 0x08 ||
            addr > 0x77 ||
            (strcmp(colon + 1, "none") &&
             (qemu_strtou64(colon + 1, NULL, 0, &pin) || pin >= 96))) {
            error_report("sensors: %s: an address 0x08..0x77 and a GPIO "
                         "0..95 or none", *it);
            exit(1);
        }
        sns[n] = image_sensor_create_at(bus, *it, addr);
        reset[n] = strcmp(colon + 1, "none") ? (int)pin : -1;
        mclk[n] = clk ? (int)clkn : -1;
        n++;
    }
    return n;
}

static char *ak_machine_get_sensor_reset(Object *obj, Error **errp)
{
    return g_strdup(AK_MACHINE(obj)->sensor_reset);
}

static void ak_machine_set_sensor_reset(Object *obj, const char *value,
                                        Error **errp)
{
    AkMachineState *s = AK_MACHINE(obj);
    uint64_t pin;

    if (strcmp(value, "none") &&
        (qemu_strtou64(value, NULL, 0, &pin) || pin >= 96)) {
        error_setg(errp, "sensor-reset: a GPIO number 0..95, or none");
        return;
    }
    g_free(s->sensor_reset);
    s->sensor_reset = g_strdup(value);
}

static char *ak_machine_get_usb_power(Object *obj, Error **errp)
{
    return g_strdup(AK_MACHINE(obj)->usb_power);
}

static void ak_machine_set_usb_power(Object *obj, const char *value,
                                     Error **errp)
{
    AkMachineState *s = AK_MACHINE(obj);
    uint64_t pin = 0;

    if (strcmp(value, "none") &&
        (qemu_strtou64(value, NULL, 0, &pin) || pin >= 128)) {
        error_setg(errp, "usb-power-gpio: a GPIO number 0..127, or none");
        return;
    }
    g_free(s->usb_power);
    s->usb_power = g_strdup(value);
    s->usb_power_pad = strcmp(value, "none") ? pin : -1;
}

static char *ak_machine_get_ircut_gpios(Object *obj, Error **errp)
{
    return g_strdup(AK_MACHINE(obj)->ircut_gpios);
}

/* One pad number, the whole of @tok, base 10, 0..95 */
static bool ak_ircut_pad(const char *tok, unsigned *pad)
{
    return *tok && qemu_strtoui(tok, NULL, 10, pad) == 0 && *pad < 96;
}

/*
 * Parsed here once, strictly, into numbers: the wiring is built from these,
 * never from the string again, so what was checked is what gets wired.
 */
static void ak_machine_set_ircut_gpios(Object *obj, const char *value,
                                       Error **errp)
{
    AkMachineState *s = AK_MACHINE(obj);
    g_auto(GStrv) part = g_strsplit(value, ":", 0);
    guint n = g_strv_length(part);
    unsigned a = 0, b = 0;
    int pad[2] = { 0, 0 };              /* equal: none */

    if (strcmp(value, "none")) {
        if (!((n == 1 && ak_ircut_pad(part[0], &a)) ||
              (n == 2 && ak_ircut_pad(part[0], &a) &&
               ak_ircut_pad(part[1], &b) && a != b))) {
            error_setg(errp, "ircut-gpios: PAD (one pad, high for night), "
                       "OUT:IN (a coil's two sides, two different GPIOs "
                       "0..95), or none");
            return;
        }
        /*
         * One pad is held low by the board until it is driven (input-low,
         * below), and ak-gpio models a pull-down on banks 0 and 1 only.
         */
        if (n == 1 && a >= 64) {
            error_setg(errp, "ircut-gpios: one pad must be GPIO 0..63, "
                       "where the board's pull-down is modelled");
            return;
        }
        pad[0] = a;
        pad[1] = n == 1 ? -1 : (int)b;
    }
    g_free(s->ircut_gpios);
    s->ircut_gpios = g_strdup(value);
    s->ircut_set = true;
    s->ircut_pad[0] = pad[0];
    s->ircut_pad[1] = pad[1];
}

static char *ak_machine_get_flash_file(Object *obj, Error **errp)
{
    return g_strdup(AK_MACHINE(obj)->flash_file);
}

static void ak_machine_set_flash_file(Object *obj, const char *value,
                                      Error **errp)
{
    AkMachineState *s = AK_MACHINE(obj);

    g_free(s->flash_file);
    s->flash_file = g_strdup(value);
}

static void ak_machine_get_flash_jedec(Object *obj, Visitor *v,
                                      const char *name, void *opaque,
                                      Error **errp)
{
    visit_type_uint32(v, name, &AK_MACHINE(obj)->flash_jedec, errp);
}

static void ak_machine_set_flash_jedec(Object *obj, Visitor *v,
                                      const char *name, void *opaque,
                                      Error **errp)
{
    visit_type_uint32(v, name, &AK_MACHINE(obj)->flash_jedec, errp);
}

/*
 * The mask ROM's boot header, the first 512 bytes of the SPI NOR (the
 * U-Boot port's mkaksh.py, and the dumps):
 *
 *   +0x00  branch, for a ROM that enters at the header
 *   +0x04  magic: "AKSH_240" (EV200), "ANYKA_H3" (EV300), "ANYKAH3B" (EV330),
 *          "AK_H322L" / "AKH322LS" (EV300L), "ANYKA322" (AV100)
 *   +0x0C  length of what follows the header      +0x20  load address
 *   +0x2C  register script, {address, value} pairs, with markers in the
 *          address word: 0x66668888 = wait <value> (delay units),
 *          0x66668881 = poll <value> for <next word> (three words),
 *          0x66668880 = a read-modify-write of <value> with the mask in
 *          <next word> (three words, as the poll; the AV130 dump, owner
 *          report r-5uwdebux, clears bit 2 of DDRC +0x24 with it),
 *          0x66668882 = a ROM operation of one word; both skipped,
 *          0x88888888 = end
 *   +0x18C "SPIP" + the SPI NOR descriptor the vendor drivers use
 *
 * The ROM replays the script -- DDR controller and PLLs -- then copies
 * the payload from flash offset 0x200 to the load address and enters it.
 * EV200 / EV300 load U-Boot itself into DDR (0x80E00000, U-Boot's
 * TEXT_BASE 0x80DFFE00 being the header's address); the EV330 loads a
 * 4 KiB first stage into L2 memory, which repeats the exercise from the
 * second header at 0x200 and loads U-Boot the same way.
 */
#define AK_HDR_LEN          0x200
#define AK_HDR_SCRIPT       0x2C
#define AK_HDR_SPIP         0x18C
#define AK_SCRIPT_DELAY     0x66668888
#define AK_SCRIPT_POLL      0x66668881
#define AK_SCRIPT_RMW       0x66668880
#define AK_SCRIPT_OP_MASK   0xFFFFFF00
#define AK_SCRIPT_OP        0x66668800
#define AK_SCRIPT_END       0x88888888

#define AK_BOOTROM_SIZE     0x8000

/*
 * What stands in for the mask ROM at 0, run by the CPU out of reset like
 * the real one: store each {address, value} of the table that follows it,
 * up to a {0, 0}, then jump to the word after that.  The register script
 * has to be replayed by the CPU rather than at machine reset: the device
 * resets run after reset handlers and would undo it -- and the EV330's
 * script leaves the first stage its load parameters in timer registers.
 *
 *     add   r2, pc, #32        @ r2 = table, at 0x28
 *  1: ldmia r2!, {r0, r1}
 *     cmp   r0, #0
 *     strne r1, [r0]
 *     bne   1b
 *     ldr   pc, [r2]
 *
 * Word 0x24 is a pointer into the ROM itself.  The EV300L vendor U-Boot's
 * ak_spi_set_mode() takes the platdata of the SPI bus's parent, which is
 * NULL, and so read-modify-writes SPICON at (ROM word 0x24) + 0: harmless
 * on silicon, an alignment abort if a script word sits there.
 */
#define AK_BOOTROM_SCRATCH  0x7F00
static const uint32_t ak_bootrom_stub[] = {
    0xE28F2020, 0xE8B20003, 0xE3500000, 0x15801000, 0x1AFFFFFB, 0xE592F000,
    0, 0, 0, AK_BOOTROM_SCRATCH,
};

static bool ak_boot_header_ok(const uint8_t *img, gsize len)
{
    static const char *const magic[] = {
        "AKSH_240", "ANYKA_H3", "ANYKAH3B", "AK_H322L", "AKH322LS", "ANYKA322",
    };
    int i;

    if (len < AK_HDR_LEN) {
        return false;
    }
    for (i = 0; i < ARRAY_SIZE(magic); i++) {
        if (!memcmp(img + 4, magic[i], 8)) {
            return true;
        }
    }
    return false;
}

/*
 * The AV100 is no exception: its ROM copies from flash 0x200 as the others'
 * do. vectors.S reserves 1 KiB of secure-boot space behind the header
 * (CONFIG_3918AV100_CODE), and the vendor's header covers it: load address
 * 0x80DFFC00, length from 0x200, so U-Boot at flash 0x600 lands at
 * 0x80E00000 and the ROM enters through the zeroes (andeq). That is the
 * one AV100 dump seen, owner report r-s9hgnp86 (AK3918AV100N), as it is
 * the AV130's; a model copying from 0x600 left that dump's U-Boot 0x400
 * below where it runs, and booted a header the ROM would not.
 */
static void ak_boot_rom_setup(const uint8_t *img, gsize len,
                              MachineState *machine, const char *path)
{
    uint32_t hlen = AK_HDR_LEN;
    uint32_t plen = ldl_le_p(img + 0x0C);
    uint32_t load = ldl_le_p(img + 0x20);
    GArray *rom = g_array_new(false, false, sizeof(uint32_t));
    bool in_ddr = load >= AK_DDR_BASE &&
                  load - AK_DDR_BASE + plen <= machine->ram_size;
    bool in_l2 = load >= AK_L2_MEM_BASE &&
                 load - AK_L2_MEM_BASE + plen <= AK_L2_MEM_SIZE;
    const uint32_t end = 0;
    uint32_t off;

    if (!plen || hlen + (uint64_t)plen > len || (!in_ddr && !in_l2)) {
        error_report("anyka: %s: boot header does not fit (0x%x bytes to "
                     "0x%08x)", path, plen, load);
        exit(1);
    }
    g_array_append_vals(rom, ak_bootrom_stub, ARRAY_SIZE(ak_bootrom_stub));
    for (off = AK_HDR_SCRIPT; off + 8 <= AK_HDR_SPIP; ) {
        uint32_t a = ldl_le_p(img + off);
        uint32_t v = ldl_le_p(img + off + 4);

        if (a == AK_SCRIPT_END) {
            break;
        }
        if (a == AK_SCRIPT_POLL) {
            /* Waits for the DDR controller: done at once here. */
            off += 12;
            continue;
        }
        if (a == AK_SCRIPT_RMW) {
            /*
             * {marker, register, mask}: the stub only stores, and the one
             * seen clears a bit the script has just left clear.  Read as a
             * pair it made {mask, end} a store to 0xFFFFFFFB.  (The other
             * reading -- a one-word op, then a plain store of 0xFFFFFFFB
             * to DDRC + 0x24 -- also boots; a mask fits the value better.
             * The SDK's SDK_CPU_DDR2.ini would settle it.)
             */
            off += 12;
            continue;
        }
        off += 8;
        if ((a & AK_SCRIPT_OP_MASK) == AK_SCRIPT_OP || !a) {
            continue;
        }
        g_array_append_val(rom, a);
        g_array_append_val(rom, v);
    }
    g_array_append_val(rom, end);
    g_array_append_val(rom, end);
    g_array_append_val(rom, load);
    for (off = 0; off < rom->len; off++) {
        g_array_index(rom, uint32_t, off) =
            cpu_to_le32(g_array_index(rom, uint32_t, off));
    }
    rom_add_blob_fixed("anyka.bootrom", rom->data, rom->len * 4, 0);
    g_array_free(rom, true);

    rom_add_blob_fixed("anyka.boot", img + hlen, plen, load);
    if (in_ddr) {
        /*
         * The ROM reads the header into L2 memory at +0x200 and leaves it
         * there: spiboot takes its SPI NOR parameters from that copy
         * (configs.h SPIBOOT_PARAM_ADDR_BASE).  U-Boot is linked with the
         * header in front of it (TEXT_BASE = load - 0x200).
         */
        rom_add_blob_fixed("anyka.boot-header-l2", img, AK_HDR_LEN,
                           AK_L2_MEM_BASE + AK_HDR_LEN);
        if (load - AK_DDR_BASE >= hlen) {
            rom_add_blob_fixed("anyka.boot-header", img, hlen, load - hlen);
        }
    }
}

/*
 * The JEDEC ID the flash answers with: flash-jedec=, else the part the boot
 * header's SPIP descriptor names -- the vendor drivers take the geometry
 * from that descriptor and expect the flash to match it.
 */
static uint32_t ak_flash_jedec(const uint8_t *img, gsize len)
{
    if (len >= AK_HDR_SPIP + 8 && !memcmp(img + AK_HDR_SPIP, "SPIP", 4)) {
        uint32_t id = ldl_le_p(img + AK_HDR_SPIP + 4);

        /*
         * Stored as read: manufacturer in the low byte.  The EV300L's
         * descriptor is all zeroes (its drivers probe the part instead).
         */
        if (id) {
            return ((id & 0xFF) << 16) | (id & 0xFF00) | ((id >> 16) & 0xFF);
        }
    }
    return 0xC84017;            /* GD25Q64, the commonest fit */
}


static void anyka_common_init(MachineState *machine, const AkSoCConfig *c)
{
    AkMachineState *ams = AK_MACHINE(machine);
    static struct arm_boot_info binfo;
    MemoryRegion *sysmem = get_system_memory();
    MemoryRegion *bootrom = g_new(MemoryRegion, 1);
    g_autofree uint8_t *img = NULL;
    gsize img_len = 0;
    DeviceState *sysctrl, *irqc, *l2, *l2_1 = NULL, *dev, *gpio, *usb;
    DeviceState *spi[2] = { NULL, NULL };
    DeviceState *sensor = NULL;
    DeviceState *board_sns[AK_MAX_SENSORS] = { NULL };
    int extra_reset[AK_MAX_SENSORS];
    int extra_mclk[AK_MAX_SENSORS];
    int nextra = 0;
    int reset_gpio;
    Object *cpuobj;
    ARMCPU *cpu;
    int n;

    if (ams->flash_file) {
        GError *gerr = NULL;

        if (!g_file_get_contents(ams->flash_file, (gchar **)&img, &img_len,
                                 &gerr)) {
            error_report("anyka: cannot read %s: %s", ams->flash_file,
                         gerr->message);
            g_error_free(gerr);
            exit(1);
        }
    }

    cpuobj = object_new(machine->cpu_type);
    qdev_realize(DEVICE(cpuobj), NULL, &error_fatal);
    cpu = ARM_CPU(cpuobj);

    memory_region_add_subregion(sysmem, AK_DDR_BASE, machine->ram);

    sysctrl = qdev_new("ak-sysctrl");
    /* /machine/sysctrl, for qom-set /machine/sysctrl ain0 (its SAR ADC) */
    object_property_add_child(OBJECT(machine), "sysctrl", OBJECT(sysctrl));
    qdev_prop_set_uint32(sysctrl, "chip-id", c->chip_id);
    qdev_prop_set_uint32(sysctrl, "chip-id-av", c->chip_id_av);
    qdev_prop_set_bit(sysctrl, "cascade", c->av130);
    qdev_prop_set_uint32(sysctrl, "num-timers", c->num_timers);
    qdev_prop_set_bit(sysctrl, "has-efuse", c->has_efuse);
    qdev_prop_set_bit(sysctrl, "clk-v2", c->aspen);
    qdev_prop_set_uint32(sysctrl, "csi-reset", c->csi_reset);
    qdev_prop_set_bit(sysctrl, "sar-ev300", c->sar_ev300);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(sysctrl), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(sysctrl), 0, AK_SYSCTRL_BASE);
    if (c->av130) {
        /*
         * The AV130's interrupt controller and timers, at 0x21100000
         * (hw/misc/ak-av130-intc.c).  The top bank numbers the devices as
         * the system controller does.  The system controller's own events
         * (its timers, the RTC) are bank 1 there, with the mask and status
         * left in the system controller (0x0800002C / 0x30): it raises top
         * bit 3, the kernel's SYSCTRL_IRQ (ak_irq_v2.c).
         */
        irqc = qdev_new("ak-av130-intc");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(irqc), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(irqc), 0, AK_AV130_INTC_BASE);
        sysbus_connect_irq(SYS_BUS_DEVICE(sysctrl), 0,
                           qdev_get_gpio_in(irqc, AK_AV130_IRQ_SYSCTRL));
    } else {
        irqc = sysctrl;
    }
    sysbus_connect_irq(SYS_BUS_DEVICE(irqc), 0,
                       qdev_get_gpio_in(DEVICE(cpu), ARM_CPU_IRQ));
    sysbus_connect_irq(SYS_BUS_DEVICE(irqc), 1,
                       qdev_get_gpio_in(DEVICE(cpu), ARM_CPU_FIQ));

    l2 = qdev_new(TYPE_AK_L2);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(l2), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(l2), 0, AK_L2_CTRL_BASE);
    /* The SRAM and its seven mirrors fill the 64 KiB window. */
    for (n = 0; n < 8; n++) {
        sysbus_mmio_map(SYS_BUS_DEVICE(l2), 1 + n,
                        AK_L2_MEM_BASE + n * AK_L2_MEM_SIZE);
    }
    sysbus_connect_irq(SYS_BUS_DEVICE(l2), 0,
                       qdev_get_gpio_in(irqc, AK_IRQ_L2));
    /*
     * The EV300L / AV100 / AV130 second L2 controller (l2-buffer_1,
     * ak_l2_dual.c): the same block, whose common buffers SPI1 / SPI2 and
     * the USB endpoints' DMA use.  Its registers' 64 KiB window would
     * cover MCI2 at 0x201B0000; the DT gives it 0x1000, so MCI2 wins.
     */
    if (c->aspen) {
        l2_1 = qdev_new(TYPE_AK_L2);
        qdev_prop_set_uint8(l2_1, "index", 1);
        object_property_add_child(OBJECT(machine), "l2-1", OBJECT(l2_1));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(l2_1), &error_fatal);
        sysbus_mmio_map_overlap(SYS_BUS_DEVICE(l2_1), 0, AK_ASPEN_L2_1_BASE,
                                -1);
        for (n = 0; n < 8; n++) {
            sysbus_mmio_map(SYS_BUS_DEVICE(l2_1), 1 + n,
                            AK_ASPEN_L2_1_MEM + n * AK_L2_MEM_SIZE);
        }
        sysbus_connect_irq(SYS_BUS_DEVICE(l2_1), 0,
                           qdev_get_gpio_in(irqc, AK_ASPEN_IRQ_L2_1));
    }
    if (c->av100) {
        /*
         * The AV100 and AV130 kernels reboot from code they copy into L2
         * memory and run at its mapping, AK_VA_L2MEM = 0xF1000000 (ak_pm.c,
         * REBOOT_DISABLE_CACHE_MMU): an mcr turns the MMU off and the next
         * instruction, a mov pc to the same code at 0x480000xx, is the one
         * the ARM926 had already fetched.  QEMU fetches it again, at
         * physical 0xF1000000, so L2 memory answers there too.  Then the
         * code puts the DRAM in self-refresh and lets the watchdog reset
         * the chip.
         */
        MemoryRegion *va = g_new(MemoryRegion, 1);

        memory_region_init_alias(va, NULL, "anyka.l2-at-va",
                                 sysbus_mmio_get_region(SYS_BUS_DEVICE(l2), 1),
                                 0, AK_L2_MEM_SIZE);
        memory_region_add_subregion(sysmem, AK_AV130_L2_VA, va);
    }

    /*
     * UART 2 on the EV300L and AV100 (their DTs: 0x201A0000, interrupt 24,
     * its L2 rings after UART 1's), where the EV330 has I2C 2.
     */
    for (n = 0; n < (c->aspen ? 3 : 2); n++) {
        static const hwaddr base[3] = {
            AK_UART0_BASE, AK_UART1_BASE, AK_ASPEN_UART2_BASE,
        };
        static const int irq[3] = {
            AK_IRQ_UART0, AK_IRQ_UART1, AK_ASPEN_IRQ_UART2,
        };

        if (c->av130) {
            /* the AV130's FIFO UART (ak-uart.c, ak-uart2) */
            dev = qdev_new("ak-uart2");
        } else {
            dev = qdev_new("ak-uart");
        }
        qdev_prop_set_chr(dev, "chardev", serial_hd(n));
        qdev_prop_set_uint32(dev, "index", n);
        object_property_set_link(OBJECT(dev), "l2", OBJECT(l2), &error_fatal);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, base[n]);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           qdev_get_gpio_in(irqc, irq[n]));
    }

    /*
     * The AV130 has no SPI0 at 0x21100000: its boot NOR is on the SPI
     * flash controller at 0x20120000 (sfc@20120000, interrupt 8), whose
     * XIP window maps the flash at 0x30000000 (hw/ssi/ak-sfc.c).
     */
    for (n = c->av130 ? 1 : 0; n < 2; n++) {
        const hwaddr base[2] = {
            c->aspen ? AK_ASPEN_SPI0_BASE : AK_SPI0_BASE, AK_SPI1_BASE,
        };
        static const int irq[2] = { AK_IRQ_SPI0, AK_IRQ_SPI1 };
        static const uint32_t rx_dev[2] = { AK_L2_DEV_SPI0_RX,
                                            AK_L2_DEV_SPI1_RX };
        static const uint32_t tx_dev[2] = { AK_L2_DEV_SPI0_TX,
                                            AK_L2_DEV_SPI1_TX };

        spi[n] = qdev_new("ak-spi");
        qdev_prop_set_uint32(spi[n], "l2-rx-dev", rx_dev[n]);
        qdev_prop_set_uint32(spi[n], "l2-tx-dev", tx_dev[n]);
        if (n == 0 && c->spi0_no_quad) {
            qdev_prop_set_bit(spi[n], "quad-lanes", false);
        }
        object_property_set_link(OBJECT(spi[n]), "l2", OBJECT(l2),
                                 &error_fatal);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(spi[n]), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(spi[n]), 0, base[n]);
        sysbus_connect_irq(SYS_BUS_DEVICE(spi[n]), 0,
                           qdev_get_gpio_in(irqc, irq[n]));
    }

    /* The boot SPI NOR on SPI0's chip select, or on the AV130's SFC. */
    {
        DeviceState *master = spi[0];
        BusState *bus;

        if (c->av130) {
            master = qdev_new("ak-sfc");
            object_property_set_link(OBJECT(master), "l2", OBJECT(l2),
                                     &error_fatal);
            sysbus_realize_and_unref(SYS_BUS_DEVICE(master), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(master), 0, 0x20120000);
            sysbus_mmio_map(SYS_BUS_DEVICE(master), 1, 0x30000000);
            sysbus_connect_irq(SYS_BUS_DEVICE(master), 0,
                               qdev_get_gpio_in(irqc, AK_IRQ_SPI0));
        }
        bus = qdev_get_child_bus(master, "ssi");

        dev = qdev_new("ak-spinor");
        if (ams->flash_file) {
            qdev_prop_set_string(dev, "flash-file", ams->flash_file);
        }
        qdev_prop_set_uint32(dev, "jedec", ams->flash_jedec
                             ? ams->flash_jedec
                             : ak_flash_jedec(img, img_len));
        qdev_realize_and_unref(dev, bus, &error_fatal);
        qdev_connect_gpio_out_named(master, SSI_GPIO_CS, 0,
                                    qdev_get_gpio_in_named(dev, SSI_GPIO_CS,
                                                           0));
    }

    /*
     * I2C 0, and the EV330's extra two (its DTS; harmless on the rest).
     * EV300L: I2C 2 at 0x201C0000, UART 2 (above) being at 0x201A0000.
     */
    for (n = 0; n < 3; n++) {
        const hwaddr base[3] = {
            0x20150000, 0x20190000, c->aspen ? 0x201C0000 : 0x201A0000,
        };
        static const int irq[3] = { 13, 20, 29 };

        dev = qdev_new("ak-i2c");
        /*
         * The EV300L and AV100 run the vendor ak_i2c.ko's third
         * controller (ak-i2c.c, layout 3); the AV130 keeps the EV330's
         * until its own driver is read.
         */
        qdev_prop_set_uint32(dev, "layout",
                             c->aspen && !c->av130 ? 3 : c->i2c_layout);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, base[n]);
        if (n == 0 && ams->sensors) {
            nextra = ak_create_sensors(ams->sensors,
                (I2CBus *)qdev_get_child_bus(dev, "i2c"), board_sns,
                extra_reset, extra_mclk);
            for (int k = 0; k < nextra; k++) {
                if (extra_mclk[k] >= 0 &&
                    object_property_find(OBJECT(board_sns[k]), "mclk[0]")) {
                    qdev_connect_gpio_out_named(sysctrl, "csi-sclk",
                        extra_mclk[k],
                        qdev_get_gpio_in_named(board_sns[k], "mclk", 0));
                }
            }
        } else if (n == 0 && c->isp2) {
            const char *sns = ams->sensor ? ams->sensor : c->default_sensor;

            if (sns && strcmp(sns, "none")) {
                if (!image_sensor_known(sns)) {
                    error_report("sensor=%s: not in the image-sensor "
                                 "catalogue", sns);
                    exit(1);
                }
                sensor = image_sensor_create(
                    (I2CBus *)qdev_get_child_bus(dev, "i2c"), sns);
            }
        }
        /* the AV130's I2C interrupts are its controller's TWI bank */
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           qdev_get_gpio_in(irqc, c->av130 ? 32 + n
                                                           : irq[n]));
    }
    /*
     * The SD slot (-drive if=sd) and an empty SDIO Wi-Fi controller: the
     * slot is MCI0 on the older parts, MCI1 on the EV300L and AV100, whose
     * vendor device trees put the TF card on mmc1 (0x20108000, pads 31-36,
     * power on GPIO 50) and leave MCI0 to SDIO.
     */
    for (n = 0; n < 2; n++) {
        DriveInfo *di = n == (c->aspen ? 1 : 0) ? drive_get(IF_SD, 0, 0)
                                                 : NULL;

        dev = sysbus_create_simple("ak-mci", 0x20100000 + 0x8000 * n,
                                   qdev_get_gpio_in(irqc, 4 + n));
        if (di) {
            DeviceState *card = qdev_new(TYPE_SD_CARD);

            qdev_prop_set_drive_err(card, "drive", blk_by_legacy_dinfo(di),
                                    &error_fatal);
            qdev_realize_and_unref(card, qdev_get_child_bus(dev, "sd-bus"),
                                   &error_fatal);
        }
    }
    /*
     * MCI2 (mmc2@201B0000 in the EV300L and AV100 device trees, interrupt
     * 22): the SDIO Wi-Fi slot, with no module in it.  The controller is
     * part of the SoC, so it answers whether or not a module is fitted;
     * with an empty slot no card answers a command, and a host reports a
     * response timeout once the SD spec's N_CR (64 clocks, ~164 us at the
     * 390 kHz probe clock) has passed -- which ak-mci's no-card path
     * reports.  Without a device here the reads were the ak-apb
     * catch-all's zeros, and ak_mci waited out its own software timeout on
     * every command instead.
     */
    if (c->aspen && !c->av130) {
        sysbus_create_simple("ak-mci", 0x201B0000,
                             qdev_get_gpio_in(irqc, 22));
    }
    /*
     * The USB core: a MUSB host (hw/usb/hcd-musb.c behind ak-usb) where the
     * part's interrupts are known -- the AV100's and AV130's DTs and the
     * EV200's (anycloud_ak39ev330_common.dtsi, which the EV200's includes)
     * put usb@20200000 on 18 and its DMA on 19 -- so a -device on its bus
     * is what ak_hcd (AV100, AV130) or akotg (EV200, plat-anyka/usb-hc.c)
     * enumerates.  The other parts keep the empty port.
     */
    /* the board's switch for the module on the port (usb-power-gpio) */
    if (ams->usb_power_pad >= 0 && !c->usb_host) {
        error_report("usb-power-gpio: this machine's USB core is not a "
                     "host");
        exit(1);
    }
    dev = qdev_new("ak-usb");
    qdev_prop_set_bit(dev, "host", c->usb_host);
    qdev_prop_set_bit(dev, "rail", ams->usb_power_pad >= 0);
    usb = dev;
    /* ak_hcd's DMA streams through the second L2 controller's buffers */
    if (c->usb_host && l2_1) {
        object_property_set_link(OBJECT(dev), "l2", OBJECT(l2_1),
                                 &error_fatal);
    }
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, AK_USB_BASE);
    if (c->usb_host) {
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           qdev_get_gpio_in(irqc, AK_IRQ_USB));
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 1,
                           qdev_get_gpio_in(irqc, AK_IRQ_USB_DMA));
    }
    sysbus_create_simple("ak-ddrc", AK_DDRC_BASE, NULL);
    /* the IR-cut filter's pads (ak-isp.c), resolved here for ak-gpio too */
    int ircut[2] = { c->ircut_gpio[0], c->ircut_gpio[1] };

    if (ams->ircut_set) {
        ircut[0] = ams->ircut_pad[0];
        ircut[1] = ams->ircut_pad[1];
    }
    bool ircut_fitted = ircut[0] != ircut[1];
    bool ircut_single = ircut_fitted && ircut[1] < 0;

    /*
     * The sensor's reset, where the model has one: held while the pad is
     * low.  The pad reads high (its pull-up) until the kernel drives it.
     * Resolved before the GPIO block, so the filter can be checked against
     * it before anything is wired or pulled.
     */
    reset_gpio = c->sensor_reset_gpio;
    if (ams->sensor_reset) {
        reset_gpio = strcmp(ams->sensor_reset, "none") ?
                     strtol(ams->sensor_reset, NULL, 0) : -1;
    }
    /*
     * Everything that can refuse the filter, before a pull-down is put on
     * any pad: a machine with no ISP model has no picture for a filter to
     * change, and on the EV330 pad 25 is the boot flash's chip select, which
     * a pull-down would hold asserted.  An ak-gpio pin drives one line, so a
     * pad that already carries something cannot be the filter's too.
     */
    if (ircut_fitted) {
        if (!c->isp2) {
            error_report("ircut-gpios: this machine has no ISP model, so no "
                         "IR-cut filter: use none");
            exit(1);
        }
        for (int i = 0; i < (ircut_single ? 1 : 2); i++) {
            if (ircut[i] == reset_gpio && sensor) {
                error_report("ircut-gpios: GPIO %d is the sensor's "
                             "reset (sensor-reset)", ircut[i]);
                exit(1);
            }
            if (ircut[i] == c->flash_cs_gpio) {
                error_report("ircut-gpios: GPIO %d is the boot "
                             "flash's chip select", ircut[i]);
                exit(1);
            }
        }
    }

    dev = qdev_new("ak-gpio");
    qdev_prop_set_uint32(dev, "banks", c->aspen ? 5 : 3);
    /*
     * A single pad drives the filter's transistor, whose base the board
     * holds low: until the pad is an output driven high, the filter stays
     * in.  input-low says so for the pad, and so what it reads as an input.
     */
    /*
     * The V380 dual-lens board's MIPI switch select (GPIO 17, two sensors
     * on sensors=): until the kernel drives it, the model takes it as held
     * low, the first sensor's lanes, as a pull-down would.  Not measured
     * on the board; the stock firmware drives it before every frame.
     */
    /*
     * The USB module's power switch (usb-power-gpio): its enable is held
     * low until the pad drives it, so the pad reads low as an input too
     * (the oQo ICF001's rail stays off until the rootfs raises GPIO 98).
     */
    if (ams->usb_power_pad >= 0) {
        int p = ams->usb_power_pad;

        if ((ircut_fitted && (p == ircut[0] || p == ircut[1])) ||
            p == reset_gpio || p == c->flash_cs_gpio || (nextra > 1 && p == 17)) {
            error_report("usb-power-gpio: GPIO %d already carries something "
                         "else", p);
            exit(1);
        }
        if (p >= (c->aspen ? 5 : 3) * 32) {
            error_report("usb-power-gpio: this SoC has no GPIO %d", p);
            exit(1);
        }
        if (p >= 64) {
            qdev_prop_set_uint64(dev, "input-low-hi", 1ULL << (p - 64));
        }
    }
    if (ircut_single || nextra > 1 ||
        (ams->usb_power_pad >= 0 && ams->usb_power_pad < 64)) {
        qdev_prop_set_uint64(dev, "input-low",
                             (ircut_single ? 1ULL << ircut[0] : 0) |
                             (nextra > 1 ? 1ULL << 17 : 0) |
                             (ams->usb_power_pad >= 0 && ams->usb_power_pad < 64
                              ? 1ULL << ams->usb_power_pad : 0));
    }
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, AK_GPIO_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                       qdev_get_gpio_in(irqc, AK_IRQ_GPIO));
    gpio = dev;
    if (ams->usb_power_pad >= 0) {
        qdev_connect_gpio_out(dev, ams->usb_power_pad,
                              qdev_get_gpio_in_named(usb, "port-power", 0));
    }
    if (c->flash_cs_gpio >= 0) {
        qdev_connect_gpio_out(dev, c->flash_cs_gpio,
                              qdev_get_gpio_in_named(spi[0], "cs-gpio", 0));
    }
    if (sensor && reset_gpio >= 0 &&
        object_property_find(OBJECT(sensor), "reset-n[0]")) {
        qdev_connect_gpio_out(dev, reset_gpio,
                              qdev_get_gpio_in_named(sensor, "reset-n", 0));
    }
    for (n = 0; n < nextra; n++) {
        if (extra_reset[n] >= 0 &&
            object_property_find(OBJECT(board_sns[n]), "reset-n[0]")) {
            qdev_connect_gpio_out(dev, extra_reset[n],
                qdev_get_gpio_in_named(board_sns[n], "reset-n", 0));
        }
    }

    if (c->isp2) {
        DeviceState *isp = qdev_new("ak-isp");

        /* /machine/isp, for qom-set /machine/isp light (ak-isp.c) */
        object_property_add_child(OBJECT(machine), "isp", OBJECT(isp));
        qdev_prop_set_bit(isp, "ev300", c->isp2_ev300);
        qdev_prop_set_bit(isp, "ev330", c->isp2_ev330);
        qdev_prop_set_bit(isp, "ircut-single", ircut_single);
        qdev_prop_set_bit(isp, "ircut", ircut_fitted);
        if (c->isp_fps) {
            qdev_prop_set_uint32(isp, "fps", c->isp_fps);
        }
        if (sensor) {
            object_property_set_link(OBJECT(isp), "sensor", OBJECT(sensor),
                                     &error_fatal);
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(isp), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(isp), 0, 0x20000000);
        sysbus_connect_irq(SYS_BUS_DEVICE(isp), 0,
                           qdev_get_gpio_in(irqc, AK_IRQ_ISP));

        /* the IR-cut filter: a coil's two sides, or one pad (ak-isp.c) */
        if (ircut_fitted) {
            int pads = ircut_single ? 1 : 2;

            for (int i = 0; i < pads; i++) {
                qdev_connect_gpio_out(gpio, ircut[i],
                                      qdev_get_gpio_in_named(isp, "ircut", i));
            }
            qdev_connect_gpio_out_named(gpio, "commit", 0,
                qdev_get_gpio_in_named(isp, "ircut-commit", 0));
        }
    }
    /*
     * The AK3918EV300L / AV100 ISP ("anyka,ak3918ev300l-vi" at 0x21200000,
     * interrupt 1) and its MIPI receiver at 0x20400000 (ak-isp.c, aspen).
     * With two sensors (sensors=), they are the V380 dual-lens board's,
     * behind a MIPI switch whose select is GPIO 17 (its device tree's
     * cis0-switch-sel-gpio, OpenIPC/firmware#3312).  The AV130 keeps the
     * catch-all until its own driver is read.
     */
    if (c->aspen && !c->av130) {
        DeviceState *isp = qdev_new("ak-isp");

        object_property_add_child(OBJECT(machine), "isp", OBJECT(isp));
        qdev_prop_set_bit(isp, "aspen", true);
        qdev_prop_set_uint32(isp, "fps", 25);
        if (nextra > 0) {
            object_property_set_link(OBJECT(isp), "sensor",
                                     OBJECT(board_sns[0]), &error_fatal);
        }
        if (nextra > 1) {
            object_property_set_link(OBJECT(isp), "sensor1",
                                     OBJECT(board_sns[1]), &error_fatal);
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(isp), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(isp), 0, 0x21200000);
        sysbus_mmio_map(SYS_BUS_DEVICE(isp), 1, 0x20400000);
        sysbus_connect_irq(SYS_BUS_DEVICE(isp), 0,
                           qdev_get_gpio_in(irqc, AK_IRQ_ISP));
        if (nextra > 1) {
            qdev_connect_gpio_out(gpio, 17,
                                  qdev_get_gpio_in_named(isp, "switch-sel", 0));
        }
    }
    if (c->adda) {
        /*
         * The codec: ak_pcm's ADC and DAC through the L2 buffers, clocked
         * by the system controller (OpenIPC/majestic#418).  /machine/adda,
         * for qom-set /machine/adda tone-hz; -global ak-adda.dac-sink=FILE
         * records what is played.
         */
        DeviceState *adda = qdev_new("ak-adda");

        object_property_add_child(OBJECT(machine), "adda", OBJECT(adda));
        object_property_set_link(OBJECT(adda), "l2", OBJECT(l2),
                                 &error_fatal);
        object_property_set_link(OBJECT(adda), "sysctrl", OBJECT(sysctrl),
                                 &error_fatal);
        /* the AV100's codec is clocked from PLL3 (ak-adda.c) */
        qdev_prop_set_bit(adda, "clk-v2", c->aspen);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(adda), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(adda), 0, 0x20110000);
    }
    for (n = 0; n < ARRAY_SIZE(ak_regbanks); n++) {
        DeviceState *rb;

        if (c->isp2 && ak_regbanks[n].base == 0x20000000) {
            continue;
        }
        /* the MIPI receiver is ak-isp's (aspen, below) */
        if (c->aspen && !c->av130 && ak_regbanks[n].base == 0x20400000) {
            continue;
        }
        if (c->adda && (ak_regbanks[n].base == 0x20110000 ||
                        ak_regbanks[n].base == 0x20118000)) {
            continue;
        }
        if ((c->venc_h8290 || c->venc_allegro) &&
            ak_regbanks[n].base == AK_VENC_BASE) {
            continue;
        }
        rb = qdev_new("hisi-regbank");
        qdev_prop_set_uint32(rb, "size", ak_regbanks[n].size);
        qdev_prop_set_string(rb, "name", ak_regbanks[n].name);
        qdev_prop_set_bit(rb, "sub-word", true);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(rb), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(rb), 0, ak_regbanks[n].base);
    }
    /*
     * EV200's video encoder, a Hantro 8290 (OpenIPC's ak-venc: "8290
     * encoder at /dev/video0, irq 2").
     */
    if (c->venc_h8290) {
        sysbus_create_simple("ak-h8290", AK_VENC_BASE,
                             qdev_get_gpio_in(irqc, AK_IRQ_VENC));
    }
    /*
     * EV300's and EV330's Allegro core (OpenIPC's uio_vcodec: "Allegro
     * encoder at [mem 0x20020000-0x2002ffff], irq 2"), interrupt mask and status at +0x8014
     * and +0x8018: the AVPU's common registers from reg-base 0x8000, its
     * cores, list entries and L2 prefetch as libakv_encode drives them
     * ("anyka"), the whole 64 KiB window.
     */
    if (c->venc_allegro) {
        dev = qdev_new("ingenic-avpu");
        qdev_prop_set_uint32(dev, "reg-base", 0x8000);
        qdev_prop_set_bit(dev, "anyka", true);
        if (c->venc_id3) {
            qdev_prop_set_uint32(dev, "id3", c->venc_id3);
        }
        /*
         * the part's L2, unless -global ingenic-avpu.l2-size gave one
         * (0 included: not modelled); UINT32_MAX is the property's "unset"
         */
        if (object_property_get_uint(OBJECT(dev), "l2-size", NULL) ==
            UINT32_MAX) {
            qdev_prop_set_uint32(dev, "l2-size", c->venc_l2_size);
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, AK_VENC_BASE);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           qdev_get_gpio_in(irqc, AK_IRQ_VENC));
        qdev_connect_gpio_out_named(sysctrl, "video-reset", 0,
                                    qdev_get_gpio_in_named(dev, "reset", 0));
    }
    /*
     * EV300L's and AV100's video encoder (anycloud_ak3918ev300l_common.dtsi
     * venc, interrupt 2): the Allegro core ak_venc_adapter.ko drives in
     * register mode (EV300L) or from command lists (AV100), told apart by
     * its ID3, and beside it the bridge that hands it the ISP's frames
     * (ak_venc_bridge.ko), registers only: nothing reads a timeout there.
     */
    if (c->venc_regmode) {
        DeviceState *rb;

        dev = qdev_new("ingenic-avpu");
        qdev_prop_set_uint32(dev, "reg-base", 0);
        qdev_prop_set_uint8(dev, "gen", 2);
        qdev_prop_set_bit(dev, "regmode", true);
        qdev_prop_set_uint32(dev, "id3", c->venc_id3);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, AK_EV300L_VENC_BASE);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           qdev_get_gpio_in(irqc, AK_IRQ_VENC));
        rb = qdev_new("hisi-regbank");
        qdev_prop_set_uint32(rb, "size", 0x10000);
        qdev_prop_set_string(rb, "name", "ak-venc-bridge");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(rb), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(rb), 0, AK_EV300L_VENC_BASE + 0x100000);
    }
    /*
     * AV100 extras (anycloud_ak3918av100_common.dtsi): the second MIPI/CSI
     * receiver (0x20500000, the GPIO node's third reg).  The NPU and the
     * 0x212-0x215 video pipe stay in the catch-all: the vendor modules
     * probe them but no frames flow.
     */
    if (c->av100) {
        static const struct {
            const char *name;
            hwaddr base;
            uint32_t size;
        } extra[] = {
            { "ak-mipi1",      0x20500000, 0x100000 },
        };

        for (n = 0; n < ARRAY_SIZE(extra); n++) {
            DeviceState *rb = qdev_new("hisi-regbank");

            qdev_prop_set_uint32(rb, "size", extra[n].size);
            qdev_prop_set_string(rb, "name", extra[n].name);
            qdev_prop_set_bit(rb, "sub-word", true);
            sysbus_realize_and_unref(SYS_BUS_DEVICE(rb), &error_fatal);
            sysbus_mmio_map(SYS_BUS_DEVICE(rb), 0, extra[n].base);
        }
    }
    /*
     * Ethernet: a Synopsys GMAC driven by a synopGMAC-derived driver
     * (SDK drivers/net/ethernet/ak-ethernet), normal descriptors two
     * software words apart (DmaDescriptorSkip2), an RMII PHY at MDIO
     * address 1 (the DTS phy-address).  The driver takes 4 off every
     * received length, so the core keeps the FCS.
     */
    dev = qdev_new("xm-dwmac");
    qemu_configure_nic_device(dev, true, NULL);
    qdev_prop_set_uint32(dev, "regs-size", 0x2000);
    qdev_prop_set_bit(dev, "rx-fcs", true);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0,
                    c->av130 ? AK_AV130_MAC_BASE : AK_MAC_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                       qdev_get_gpio_in(irqc, AK_IRQ_MAC));
    /* The mask ROM.  Without a flash image to boot it stays empty. */
    memory_region_init_rom(bootrom, NULL, "anyka.bootrom", AK_BOOTROM_SIZE,
                           &error_fatal);
    memory_region_add_subregion(sysmem, 0, bootrom);
    create_unimplemented_device("ak-apb", 0x20000000, 0x02000000);

    binfo.ram_size = machine->ram_size;
    binfo.loader_start = AK_DDR_BASE;
    binfo.board_id = AK_MACH_AK39XX;
    arm_load_kernel(cpu, machine, &binfo);

    if (!machine->kernel_filename && img) {
        if (!ak_boot_header_ok(img, img_len)) {
            error_report("anyka: %s has no Anyka boot header",
                         ams->flash_file);
            exit(1);
        }
        ak_boot_rom_setup(img, img_len, machine, ams->flash_file);
    }
}

static void ak_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->default_ram_id = "anyka.ram";
    mc->ignore_memory_transaction_failures = true;
    object_class_property_add_str(oc, "flash-file",
        ak_machine_get_flash_file, ak_machine_set_flash_file);
    object_class_property_set_description(oc, "flash-file",
        "SPI NOR image as dumped from the camera (boot header at 0); "
        "erases and programs are written back to it");
    object_class_property_add(oc, "flash-jedec", "uint32",
        ak_machine_get_flash_jedec, ak_machine_set_flash_jedec, NULL, NULL);
    object_class_property_set_description(oc, "flash-jedec",
        "JEDEC ID the SPI NOR answers with (e.g. 0xEF4017); default: the "
        "part the boot header's SPIP descriptor names");
    object_class_property_add_str(oc, "sensor",
        ak_machine_get_sensor, ak_machine_set_sensor);
    object_class_property_set_description(oc, "sensor",
        "EV200, AK3918EV300: the image sensor on I2C 0, by its catalogue "
        "name (default sc1345 / jxf37), or none");
    object_class_property_add_str(oc, "sensors",
        ak_machine_get_sensors, ak_machine_set_sensors);
    object_class_property_set_description(oc, "sensors",
        "several image sensors on I2C 0, NAME@ADDR:RESET[:CLK];... (RESET "
        "the active-low reset's GPIO or none; CLK the EV300L sensor clock "
        "feeding it, 0 CSI0_SCLK or 1 CSI1_SCLK, without which it does not "
        "answer), in place of sensor=; e.g. the V380 dual-lens AK3918EV300L: "
        "sc1346@0x30:19:0;sc1346@0x30:18:1");
    object_class_property_add_str(oc, "sensor-reset",
        ak_machine_get_sensor_reset, ak_machine_set_sensor_reset);
    object_class_property_set_description(oc, "sensor-reset",
        "the GPIO wired to the sensor's active-low reset (AK3918EV300 "
        "default 79, the PE3020-W's), or none");
    object_class_property_add_str(oc, "usb-power-gpio",
        ak_machine_get_usb_power, ak_machine_set_usb_power);
    object_class_property_set_description(oc, "usb-power-gpio",
        "the GPIO that switches the power of the module on the USB port "
        "(the oQo ICF001's RTL8733BU: 98): the -device on the port is off "
        "the bus until the pad is driven high; default none, always on");
    object_class_property_add_str(oc, "ircut-gpios",
        ak_machine_get_ircut_gpios, ak_machine_set_ircut_gpios);
    object_class_property_set_description(oc, "ircut-gpios",
        "EV200, AK3918EV300: the IR-cut filter's GPIOs: PAD, one pad held "
        "high for night and a spring for day (EV200 default 42), or OUT:IN, "
        "a coil's two sides (42:41, OpenIPC's EV200 device tree), or none");
}

static void ak_machine_instance_init(Object *obj)
{
    AK_MACHINE(obj)->usb_power_pad = -1;
}

static const TypeInfo ak_machine_info = {
    .name           = TYPE_AK_MACHINE,
    .parent         = TYPE_MACHINE,
    .abstract       = true,
    .instance_size  = sizeof(AkMachineState),
    .instance_init  = ak_machine_instance_init,
    .class_init     = ak_machine_class_init,
    .interfaces     = arm_machine_interfaces,
};

static void ak_machine_register_types(void)
{
    type_register_static(&ak_machine_info);
}

type_init(ak_machine_register_types)

#define DEFINE_AK_MACHINE(namestr, tag, config)                      \
    static void tag##_init(MachineState *machine)                    \
    {                                                                \
        anyka_common_init(machine, &config);                         \
    }                                                                \
    static void tag##_class_init(MachineClass *mc)                   \
    {                                                                \
        mc->desc = config.desc;                                      \
        mc->init = tag##_init;                                       \
        mc->default_cpu_type = ARM_CPU_TYPE_NAME("arm926");          \
        mc->default_ram_size = config.ram_size_default;              \
    }                                                                \
    DEFINE_MACHINE_EXTENDED(namestr, AK_MACHINE, AkMachineState,     \
                            tag##_class_init, false,                  \
                            arm_machine_interfaces)

DEFINE_AK_MACHINE("ak3918ev200", ak3918ev200, ak3918ev200_soc)
DEFINE_AK_MACHINE("ak3916ev300", ak3916ev300, ak3916ev300_soc)
DEFINE_AK_MACHINE("ak3918ev300", ak3918ev300, ak3918ev300_soc)
DEFINE_AK_MACHINE("ak3919ev300", ak3919ev300, ak3919ev300_soc)
DEFINE_AK_MACHINE("ak3918ev330", ak3918ev330, ak3918ev330_soc)
DEFINE_AK_MACHINE("ak3919ev330", ak3919ev330, ak3919ev330_soc)
DEFINE_AK_MACHINE("ak3918ev300l", ak3918ev300l, ak3918ev300l_soc)
DEFINE_AK_MACHINE("ak3918av100", ak3918av100, ak3918av100_soc)
DEFINE_AK_MACHINE("ak3918av100x", ak3918av100x, ak3918av100x_soc)
DEFINE_AK_MACHINE("ak3918av130", ak3918av130, ak3918av130_soc)
