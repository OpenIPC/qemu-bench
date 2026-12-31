/*
 * The image sensor catalogue: every sensor= name any machine takes, with
 * the model that answers for it, its usual 7-bit I2C address and the chip
 * ID its driver probes for.  A sensor is the same part on any SoC, so a
 * machine names one here instead of keeping a table of its own.
 *
 * The IDs come from the vendor sensor drivers (Sensor_id_table in the
 * MStar libdrv_ms_cus_*.so; the Ingenic, FullHan and Axera SDKs; Sofia).
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/i2c/image-sensor.h"
#include "hw/qdev-properties.h"

#define GALAXYCORE      "galaxycore-sensor"
#define SMARTSENS       "hisi-smartsens"
#define OV2735          "ingenic-ov2735"
#define OMNIVISION      "axera-ov-sensor"
#define IMAGEDESIGN     "imagedesign-mis"
#define OV2710          "ov2710-sensor"
#define OV9715          "ov9715-sensor"

typedef struct ImageSensorSpec {
    const char *name;
    const char *type;
    uint8_t addr;
    uint32_t id;        /* GALAXYCORE, SMARTSENS, OMNIVISION (3 bytes);
                         * OV2735: its revision */
    uint16_t id_reg;    /* GALAXYCORE, OMNIVISION, OV2710: the ID's high
                         * byte */
    bool reg16;         /* GALAXYCORE: 16-bit register addresses */
    uint8_t disc;       /* SMARTSENS: 0x3109 where parts share an ID */
    uint8_t gain_fine;  /* SMARTSENS: 0x3E09 at 1x, on the SC2310's layout */
    uint32_t pclk;      /* SMARTSENS, GALAXYCORE, OV2710, OMNIVISION: clock,
                         * when known:
                         * frame timing */
    uint16_t hts;       /* SMARTSENS: HTS at reset, where a mode leaves it */
    uint16_t vts, width, height;    /* and the frame length and window */
    uint32_t pclk_20;   /* SMARTSENS: pixel clock with 0x36E9 = 0x20 */
    bool exp_rows;      /* SMARTSENS: exposure in rows, not half rows */
    uint16_t gain_hcg;  /* SMARTSENS: the SC465SL's gain layout, its HCG
                         * factor in 1/1024 */
    bool addr_reg;      /* SMARTSENS: 0x3004 moves it on the bus */
    uint16_t alt_id_reg; /* OMNIVISION: a second, four-byte ID where the */
    uint32_t alt_id;     /* part has one */
} ImageSensorSpec;

/* GalaxyCore's register pairs; OmniVision's OV4689/OV97x5 have the same */
#define GC8(n, a, i)        { n, GALAXYCORE, a, i, 0xF0, false }
#define GC16(n, a, i)       { n, GALAXYCORE, a, i, 0x03F0, true }
#define OV16(n, a, i)       { n, GALAXYCORE, a, i, 0x300A, true }
#define SC(n, i)            { n, SMARTSENS, 0x30, i }
#define SC_DISC(n, i, d)    { n, SMARTSENS, 0x30, i, .disc = d }

static const ImageSensorSpec image_sensors[] = {
    /* Sony */
    { "imx291", "hisi-imx291", 0x1A },
    { "imx307", "hisi-imx307", 0x1A },
    { "imx323", "imx323", 0x1A },
    { "imx335", "hisi-imx335", 0x1A },
    { "imx347", "hisi-imx347", 0x1A },
    { "imx385", "hisi-imx385", 0x1A },
    { "imx415", "hisi-imx415", 0x1A },
    { "imx585", "hisi-imx585", 0x1A },
    { "imx577", "imx577-sensor", 0x1A },

    /* SOI / JX */
    { "f37", "hisi-f37", 0x40 },
    { "jxf37", "hisi-f37", 0x40 },
    { "jxf22", "hisi-jxf22", 0x40 },
    { "jxf23", "hisi-jxf23", 0x40 },
    { "jxq03", "hisi-jxq03", 0x40 },
    { "jxk05", "hisi-jxk05", 0x40 },
    { "jxh42", "hisi-jxh42", 0x30 },
    { "jxh62", "hisi-jxh62", 0x30 },

    /* GalaxyCore */
    GC8("gc1054", 0x21, 0x1054),
    { "gc2053", GALAXYCORE, 0x37, 0x2053, 0xF0, false,
      .pclk = 74250000, .hts = 2200 },
    { "gc2053s1", GALAXYCORE, 0x3F, 0x2053, 0xF0, false,
      .pclk = 74250000, .hts = 2200 },  /* T23 SDK's second sensor */
    GC8("gc2063", 0x37, 0x2063),
    /* 100 MHz: the 24 MHz reference setting's pixel clock (galaxycore.c) */
    { "gc2083", GALAXYCORE, 0x37, 0x2083, 0x03F0, true,
      .pclk = 100000000 },
    /* 2222 x 2 clocks x 750 rows x 30 fps (openingenic t23/gc1084.c) */
    { "gc1084", GALAXYCORE, 0x37, 0x1084, 0x03F0, true,
      .pclk = 99990000 },
    GC16("gc2093", 0x37, 0x2093),
    GC16("gc4653", 0x29, 0x4653),
    GC16("gc4663", 0x29, 0x4653),
    { "gc5623", GALAXYCORE, 0x31, 0x5623, 0x03F2, true },
    { "gc5603", GALAXYCORE, 0x31, 0x5603, 0x03F0, true, .pclk = 168000000, .hts = 3200 },

    /* SmartSens */
    /* OpenIPC's Anyka EV200 driver (sensor_sc1345.c), which programs the
     * SC2310's gain layout: coarse 0x3E08 0x03 / 0x07 / 0x0F / 0x1F (x1 to
     * x8), fine 0x3E09 from 0x20, exposure in half rows.  Without it the
     * ISP model saw 1x whatever the AE asked for, and an EV200 twin that
     * went to night never came back (OpenIPC/majestic#420). */
    { "sc1345", SMARTSENS, 0x30, 0xDA23, .gain_fine = 0x20 },
    /* 720p; the ID is from the sensor table of an RTS3903 camera's isp.fw */
    SC("sc1245", 0x1245),
    SC("sc2235", 0x2235),
    SC_DISC("sc2235e", 0x2232, 0x20),
    SC_DISC("sc2235p", 0x2232, 0x01),
    SC("sc2239", 0xCB10),
    /* The parts of the MSC316DM cameras of OpenIPC/majestic#527, with their
     * stock drivers' IDs and gain layout (coarse 0x3E08, fine 0x3E09 from
     * 0x20 on the SC5235, from 0x10 on the SC4236). The SC4236's SID pin
     * puts it at 0x30 or 0x32; the stock firmware probes both.  Clocks from
     * the same drivers: the SC5235's VTS is 39600 / fps with HTS 1500, the
     * SC4236's 43500 / fps with HTS 3000. */
    { "sc5235", SMARTSENS, 0x30, 0x5235, .gain_fine = 0x20,
      .pclk = 59400000, .width = 2560, .height = 1920 },
    { "sc4236", SMARTSENS, 0x30, 0x3235, .gain_fine = 0x10,
      .pclk = 130500000, .width = 2304, .height = 1536 },
    { "sc4236s1", SMARTSENS, 0x32, 0x3235, .gain_fine = 0x10,
      .pclk = 130500000, .width = 2304, .height = 1536 },
    /* 74.25 MHz: the SC2315E's init table runs HTS 2200 x VTS 1125 at
     * 1080p30 (sc2315e_sensor_ctl.c), and its driver's VTS is 33750 / fps */
    { "sc2310", SMARTSENS, 0x30, 0x2311, .gain_fine = 0x20,
      .pclk = 74250000 },
    { "sc2315", SMARTSENS, 0x30, 0x2311, .gain_fine = 0x20,
      .pclk = 74250000 },
    { "sc2315e", SMARTSENS, 0x30, 0x2238, .disc = 0x20, .gain_fine = 0x10,
      .pclk = 74250000 },
    SC("sc2335", 0xCB14),
    { "sc2336", SMARTSENS, 0x30, 0xCB3A, .pclk = 79200000, .hts = 2200,
      .exp_rows = true },
    { "sc2336p", SMARTSENS, 0x30, 0x9B3A, .pclk = 79200000, .hts = 2200,
      .exp_rows = true },
    { "sc2336ps1", SMARTSENS, 0x32, 0x9B3A, .pclk = 79200000, .hts = 2200,
      .exp_rows = true },
    /* SSC373 cameras' driver leaves the timing at reset, 27 MHz in: 1125
     * rows of 29.629 us */
    { "sc2337p", SMARTSENS, 0x30, 0x9B3A, .pclk = 79200000, .hts = 2200,
      .exp_rows = true, .vts = 1125, .width = 1920, .height = 1080,
      .pclk_20 = 74250000 },
    { "sc2337ps1", SMARTSENS, 0x32, 0x9B3A, .pclk = 79200000, .hts = 2200,
      .exp_rows = true },
    /* the SC1346 reads the SC1A4T's ID: AliOS's camera_sc1346 takes it */
    { "sc1346", SMARTSENS, 0x30, 0xDA4D, .pclk = 72000000, .hts = 1600,
      .exp_rows = true, .addr_reg = true },
    { "sc1a4t", SMARTSENS, 0x30, 0xDA4D, .pclk = 72000000, .hts = 1600,
      .exp_rows = true },
    { "sc1a4ts1", SMARTSENS, 0x32, 0xDA4D, .pclk = 72000000, .hts = 1600,
      .exp_rows = true },
    /* RV1106 camera boards' (Rockchip kernel drivers/media/i2c: CHIP_ID
     * at 0x3107:0x3108) */
    SC("sc231hai", 0xCB6A),
    SC("sc3336", 0xCC41),
    SC("sc530ai", 0x8E39),
    SC("sc307h", 0xCB1C),
    SC("sc401ai", 0xCD2E),
    /*
     * SigmaStar's drv_ss_sc431hai_mipi.c: 2560x1440 at 30 fps is VTS 1500 of
     * 22.222 us rows, with HTS left at reset; 4 lanes of 315 Mbps at 10 bits
     * are 126 Mpixel/s, so HTS is 2800.  The exposure counts half rows.
     * Its gains are the SC465SL's layout with an HCG factor of 1.54, as
     * OpenIPC's Ifado driver, Rockchip's kernel and openhisilicon's
     * hi3516cv6xx driver write them.
     */
    { "sc431hai", SMARTSENS, 0x30, 0xCD6B, .pclk = 126000000, .hts = 2800,
      .vts = 1500, .width = 2560, .height = 1440, .gain_hcg = 1577 },
    /* the AX620E camera boards' (sc450ai_reg.h: 0x3107:0x3108 = 0xbd2f) */
    SC("sc450ai", 0xBD2F),
    /*
     * AX630C Uniview IPC_G6218 boards (OpenIPC/firmware#3176):
     * maix_ax620e_sdk sc850sl_reg.h, SC850SL_SENSOR_ID 0x9d1e at
     * 0x3107:0x3108, slave 0x30 (0x32 with SID1 high).  The rest is
     * SigmaStar's infinity6c driver (sc850sl_MIPI_30FPS_20230821.ko of an
     * Anjoy MC-J86): HTS 1100, VTS 2250 at 30 fps, a line of 14815 ns, so
     * 74.25 MHz; the window stays at reset.  pCus_SetAEUSecs writes rows;
     * pCus_SetAEGain has the SC2310's coarse steps in 0x3E08, 0x40 = 1x in
     * 0x3E09, and an HCG of 3200 / 1024.
     */
    { "sc850sl", SMARTSENS, 0x30, 0x9D1E, .pclk = 74250000, .hts = 1100,
      .exp_rows = true, .vts = 2250, .width = 3840, .height = 2160,
      .gain_fine = 0x40, .gain_hcg = 3200 },
    /*
     * hi3516cv6xx: load_hisilicon's default.  Its 4M mode (sc4336p_cfg.h,
     * "27M input, 2 lanes, 10 bit, 630 Mbps, 2560x1440 30 fps") writes VTS
     * 1500 but leaves HTS at reset: 630 Mbps x 2 / 10 = 126 Mpixel/s, so
     * HTS is 2800 (0x0af0, which the 2M mode writes) for 30 fps.
     */
    { "sc4336p", SMARTSENS, 0x30, 0x9C42, .pclk = 126000000, .hts = 2800,
      .exp_rows = true, .vts = 1500, .width = 2560, .height = 1440 },
    /*
     * GK7206 SDK smartsens_sc465sl: 27 MHz in, 2560x1440 12-bit; its 30 fps
     * modes write HTS 0x546 x VTS 0xA6A, so 1350 x 2666 x 30 = 108 Mpixel/s.
     * The ID (0x3107:0x3108 = 0xBD82) is what XM's App compares against.
     * Its exposure counts rows (sc465sl.c: max VTS - 8), its gains are
     * again_table / dgain_table's layout, HCG x3.41 (3492 / 1024).
     */
    { "sc465sl", SMARTSENS, 0x30, 0xBD82, .pclk = 108000000, .hts = 1350,
      .exp_rows = true, .gain_hcg = 3492 },
    SC("sc501ai", 0xCE1F),
    /*
     * An SSC385 Anjoy camera's driver: 2592x1944 at 30 fps is HTS 1500 x
     * VTS 2000, 90 Mpixel/s.  Exposure in rows, the SC465SL's gain layout
     * with an HCG factor of 2.53.
     */
    { "sc535hai", SMARTSENS, 0x30, 0xCE78, .pclk = 90000000, .hts = 1500,
      .exp_rows = true, .gain_hcg = 2591 },
    SC("sc5035", 0x5035),
    SC("sc5238", 0x5235),

    /* OmniVision */
    { "os04d10", "os04d10", 0x3C },
    /* exposure, gain and timing from the Grain Media fisp_ov2715.ko
     * (ov2710.c): 90 MHz from a 27 MHz XCLK */
    { "ov2710", OV2710, 0x36, 0x2710, 0x300A, .pclk = 90000000 },
    { "ov2715", OV2710, 0x36, 0x2715, 0x300A, .pclk = 90000000 },
    OV16("ov4689", 0x36, 0x4688),
    /* one-byte registers; exposure, gain and timing from the Grain Media
     * fisp_ov9715.ko (ov9715.c) */
    { "ov9715", OV9715, 0x30 },
    /* GK7102C EYEPLUS pan/tilt (OpenIPC/firmware#3255): the GK710x SDK
     * ov9732_reg_tbl.c probes 0x6C>>1 for 0x97 0x32 at 0x300A/0x300B */
    OV16("ov9732", 0x36, 0x9732),
    /* PID / VER at 0x0A / 0x0B (fcap200_ov7720.ko of the GM8126) */
    { "ov7725", GALAXYCORE, 0x21, 0x7721, 0x0A, false },
    /* the GM8128 TRENDnet TV-IP862IC's (ipctool#321): one-byte registers
     * at 0x30, PID / VER 0x97 0x11 at 0x0A / 0x0B and OmniVision's 0x7F
     * 0xA2 at 0x1C / 0x1D, as the camera answers; fisp_ov9710.ko itself
     * reads no ID */
    { "ov9710", GALAXYCORE, 0x30, 0x9711, 0x0A, false },
    /* the AX620U boards' (Axera SDK ov_os04a10/os04a10.c: 0x36, chip ID
     * 0x300A:0x300B:0x300C = 0x530441) */
    { "os04a10", OMNIVISION, 0x36, 0x530441, 0x300A },
    /* SSC385D Anjoy cameras' driver: it compares 0x300A:0x300B = 0x5304 and
     * no third byte, here the OS04A10's.  Its 2560x1440 30 fps mode is
     * HTS 1388 x VTS 1728: 72 MHz */
    { "os03a10", OMNIVISION, 0x36, 0x530441, 0x300A, .pclk = 72000000 },
    /* the Reolink E340's, as its sensor reads: 0x530541 at 0x300A, and
     * 0x1c050a01 at 0x6000, the ID Novatek's nvt_sen_os05a10.ko probes */
    { "os05a10", OMNIVISION, 0x36, 0x530541, 0x300A,
      .alt_id_reg = 0x6000, .alt_id = 0x1c050a01 },
    { "ov2735", OV2735, 0x3C, 0x05 },
    { "ov2735b", OV2735, 0x3C, 0x07 },

    /* ImageDesign: MIS2008 and MIS2009 are one die and both read 0x2008
     * at 0x3000 (ipctool's "mis2008_i2c" on a GK7205V510 MIS2009 camera) */
    { "mis2008", IMAGEDESIGN, 0x30, 0x2008 },
    { "mis2009", IMAGEDESIGN, 0x30, 0x2008 },
    /* MIS4001, 2560x1440 MIPI: the same 16-bit register file at 0x30, its
     * ID 0x1311 at 0x3000 (the Tuya F1602-D2's FH8852V200 library probes
     * 8-bit 0x60 then 0x62).  Its window and VTS are at 0x3110 / 0x310C,
     * its line rate the AV100 table's 30000 rows/s (imagedesign-mis.c). */
    { "mis4001", IMAGEDESIGN, 0x30, 0x1311 },

    /* others */
    { "mis2006", "hisi-mis2006", 0x30 },
    { "cv2003", "cvsens-cv2003", 0x35 },
    { "sp2305", "hisi-sp2305", 0x3C },
    /* a decoder in the sensor's place: Nextchip's 0x60 is the 8-bit write
     * address, 0x30 on the bus (the vendor 3.10 i2c-hisilicon.c writes
     * TAR = addr >> 1 for nvp6124.ko's 0x60) */
    { "nvp6124b", "hisi-nvp6124b", 0x30 },
};

static const ImageSensorSpec *image_sensor_find(const char *name)
{
    int n;

    for (n = 0; n < ARRAY_SIZE(image_sensors); n++) {
        if (!strcmp(name, image_sensors[n].name)) {
            return &image_sensors[n];
        }
    }
    return NULL;
}

bool image_sensor_known(const char *name)
{
    return name && image_sensor_find(name);
}

DeviceState *image_sensor_create_at(I2CBus *bus, const char *name,
                                    uint8_t addr)
{
    const ImageSensorSpec *spec;
    DeviceState *dev;
    int n;

    if (!name || !strcmp(name, "none")) {
        return NULL;
    }
    spec = image_sensor_find(name);
    if (!spec) {
        error_report("unknown sensor '%s'; one of: none", name);
        for (n = 0; n < ARRAY_SIZE(image_sensors); n++) {
            error_printf("  %s\n", image_sensors[n].name);
        }
        exit(1);
    }
    dev = DEVICE(i2c_slave_new(spec->type, addr ? addr : spec->addr));
    if (!strcmp(spec->type, GALAXYCORE)) {
        qdev_prop_set_bit(dev, "reg16", spec->reg16);
        qdev_prop_set_uint16(dev, "id-reg", spec->id_reg);
        qdev_prop_set_uint16(dev, "id", spec->id);
        qdev_prop_set_uint32(dev, "pclk", spec->pclk);
        qdev_prop_set_uint16(dev, "hts", spec->hts);
    } else if (!strcmp(spec->type, SMARTSENS)) {
        qdev_prop_set_uint8(dev, "id_high", spec->id >> 8);
        qdev_prop_set_uint8(dev, "id_low", spec->id & 0xFF);
        qdev_prop_set_uint8(dev, "disc", spec->disc);
        qdev_prop_set_uint8(dev, "gain-fine", spec->gain_fine);
        qdev_prop_set_uint32(dev, "pclk", spec->pclk);
        qdev_prop_set_uint32(dev, "pclk-20", spec->pclk_20);
        qdev_prop_set_uint16(dev, "hts", spec->hts);
        qdev_prop_set_uint16(dev, "reset-vts", spec->vts);
        qdev_prop_set_uint16(dev, "reset-width", spec->width);
        qdev_prop_set_uint16(dev, "reset-height", spec->height);
        qdev_prop_set_bit(dev, "exp-rows", spec->exp_rows);
        qdev_prop_set_uint16(dev, "gain-hcg", spec->gain_hcg);
        qdev_prop_set_bit(dev, "addr-reg", spec->addr_reg);
    } else if (!strcmp(spec->type, OMNIVISION)) {
        qdev_prop_set_uint16(dev, "id_reg_base", spec->id_reg);
        qdev_prop_set_uint8(dev, "id0", spec->id >> 16);
        qdev_prop_set_uint8(dev, "id1", (spec->id >> 8) & 0xFF);
        qdev_prop_set_uint8(dev, "id2", spec->id & 0xFF);
        qdev_prop_set_uint16(dev, "id_alt_reg", spec->alt_id_reg);
        qdev_prop_set_uint32(dev, "id_alt", spec->alt_id);
        qdev_prop_set_uint32(dev, "pclk", spec->pclk);
    } else if (!strcmp(spec->type, OV2710)) {
        qdev_prop_set_uint16(dev, "id-reg", spec->id_reg);
        qdev_prop_set_uint16(dev, "id", spec->id);
        qdev_prop_set_uint32(dev, "pclk", spec->pclk);
    } else if (!strcmp(spec->type, IMAGEDESIGN)) {
        qdev_prop_set_uint16(dev, "id", spec->id);
    } else if (!strcmp(spec->type, OV2735)) {
        qdev_prop_set_uint8(dev, "rev", spec->id);
    }
    i2c_slave_realize_and_unref(I2C_SLAVE(dev), bus, &error_fatal);
    return dev;
}

DeviceState *image_sensor_create(I2CBus *bus, const char *name)
{
    return image_sensor_create_at(bus, name, 0);
}

bool image_sensor_exposure(Object *sensor, ImageSensorExposure *e)
{
    if (!sensor || !object_dynamic_cast(sensor, TYPE_IMAGE_SENSOR)) {
        return false;
    }
    memset(e, 0, sizeof(*e));
    IMAGE_SENSOR_GET_CLASS(sensor)->exposure(sensor, e);
    return true;
}

bool image_sensor_frame_start(Object *sensor)
{
    ImageSensorClass *k;

    if (!sensor || !object_dynamic_cast(sensor, TYPE_IMAGE_SENSOR)) {
        return false;
    }
    k = IMAGE_SENSOR_GET_CLASS(sensor);
    return k->frame_start && k->frame_start(sensor);
}

int64_t image_sensor_frame_ns(Object *sensor)
{
    ImageSensorClass *k;

    if (!sensor || !object_dynamic_cast(sensor, TYPE_IMAGE_SENSOR)) {
        return 0;
    }
    k = IMAGE_SENSOR_GET_CLASS(sensor);
    return k->frame_ns ? k->frame_ns(sensor) : 0;
}

bool image_sensor_streaming(Object *sensor)
{
    ImageSensorClass *k;

    if (!object_dynamic_cast(sensor, TYPE_IMAGE_SENSOR)) {
        return true;
    }
    k = IMAGE_SENSOR_GET_CLASS(sensor);
    return !k->streaming || k->streaming(sensor);
}

bool image_sensor_bt656(Object *sensor)
{
    ImageSensorClass *k;

    if (!sensor || !object_dynamic_cast(sensor, TYPE_IMAGE_SENSOR)) {
        return false;
    }
    k = IMAGE_SENSOR_GET_CLASS(sensor);
    return k->bt656 && k->bt656(sensor);
}

static const TypeInfo image_sensor_info = {
    .name       = TYPE_IMAGE_SENSOR,
    .parent     = TYPE_INTERFACE,
    .class_size = sizeof(ImageSensorClass),
};

static void image_sensor_register_types(void)
{
    type_register_static(&image_sensor_info);
}

type_init(image_sensor_register_types)
