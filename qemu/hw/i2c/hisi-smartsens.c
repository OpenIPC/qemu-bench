/*
 * SmartSens (SC*) image sensor I2C stub.
 *
 * Generic model for SmartSens sensors that share the same probe protocol:
 * 16-bit register addresses, 8-bit data, ID at 0x3107/0x3108 with optional
 * discriminator at 0x3109.
 *
 * Sofia (XiongMai) detects these sensors at I2C addr 0x60 (8-bit) =
 * 0x30 (7-bit slave addr).  All variants are identified by a unique
 * 16-bit ID composed of regs 0x3107 (high) and 0x3108 (low).  Several
 * variants share the same ID (e.g. SC2235P and SC2235E both report
 * 0x2232) and are disambiguated by the value of reg 0x3109.
 *
 * The instance properties select the variant:
 *   id_high       — value returned for reg 0x3107
 *   id_low        — value returned for reg 0x3108
 *   disc          — value returned for reg 0x3109 (discriminator)
 *
 * Sofia variants currently supported (instance type names):
 *   hisi-sc2235p   ID 0x2232  disc 0x01
 *   hisi-sc2235e   ID 0x2232  disc 0x20
 *   hisi-sc2315    ID 0x2311  disc 0x00
 *   hisi-sc2315e   ID 0x2238  disc 0x00
 *   hisi-sc2335    ID 0xCB14  disc 0x00
 *   hisi-sc2239    ID 0xCB10  disc 0x00
 *   hisi-sc307h    ID 0xCB1C  disc 0x00
 *
 * Copyright (c) 2026 OpenIPC.
 * Written by Dmitry Ilyin
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/misc/xm-regtrace.h"
#include "hw/irq.h"
#include "hw/i2c/i2c.h"
#include "hw/i2c/image-sensor.h"
#include "hw/i2c/ingenic-sensor.h"
#include "hw/i2c/sensor-sync.h"
#include "hw/qdev-properties.h"
#include "qapi/visitor.h"
#include "migration/vmstate.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"

#define TYPE_HISI_SMARTSENS "hisi-smartsens"
OBJECT_DECLARE_SIMPLE_TYPE(HisiSmartSensState, HISI_SMARTSENS)

#define SS_REG_BASE  0x3000
#define SS_REG_COUNT 0x1000

struct HisiSmartSensState {
    I2CSlave parent_obj;

    /* Variant selection (set via qdev properties) */
    uint8_t  id_high;
    uint8_t  id_low;
    uint8_t  disc;
    uint8_t  gain_fine;    /* 0x3E09 at 1x; 0: the SC2336's gain registers */

    uint32_t pclk;         /* pixel clock: HTS x VTS / pclk is the frame */
    uint32_t pclk_20;      /* the same with 0x36E9 = 0x20 (0: no other) */
    uint16_t hts;          /* 0x320C/D at reset (0: none) */
    uint16_t vts, width, height;    /* 0x320E/F, 0x3208/9, 0x320A/B */
    bool     exp_rows;     /* 0x3E00-02 counts rows, not half rows */
    uint16_t gain_hcg;     /* HCG factor, 1/1024: the SC465SL's gains, or
                            * with gain_fine the SC2310's layout */
    uint8_t reg_801e;  /* SC2336P/SC2337P variant register */
    bool    addr_reg;  /* 0x3004 moves the part on the bus (the SC1346) */
    uint8_t strap;     /* the address its SID pin gives it, at realize */
    bool    held;      /* reset-n low: no acknowledge, registers lost */
    bool    noclk;     /* mclk low: no acknowledge, registers kept */
    qemu_irq dvp;      /* high while it drives its DVP outputs */
    uint8_t bus;       /* board bus number (XM_REGTRACE) */

    /* I2C state */
    uint8_t  reg_buf[2];   /* register address accumulator (big-endian) */
    uint8_t  reg_ptr;      /* bytes received for register address */
    uint16_t cur_reg;      /* current register address */
    uint8_t  regs[SS_REG_COUNT];        /* what the driver wrote */
    uint8_t  applied[SS_REG_COUNT];     /* what the frame in progress uses */
    bool     streaming;    /* 0x0100 bit 0 */
    char     name[16];
    SensorSync sync;
};

/*
 * Registers a frame takes at its start, all together, the ones the
 * HiSilicon drivers write every frame (sc2315e_cmos.c's sync list):
 * exposure, analog / digital gain, frame length and the two analog
 * settings that follow the gain.  0x3812 opens (0x00) and closes (0x30) a
 * group hold around them.
 */
static const uint16_t ss_latched[] = {
    0x3E00, 0x3E01, 0x3E02, 0x3E06, 0x3E07, 0x3E08, 0x3E09,
    0x320E, 0x320F, 0x3301, 0x3632,
    0x3E20, 0x326D,     /* the SC465SL's exposure / frame length, bits 19+ */
};
#define SS_GROUP_HOLD       0x3812

/* Registers that set the mode: changing them while streaming corrupts
 * frames on silicon (window, HTS, MIPI, PLL, bit depth) */
static bool ss_mode_reg(uint16_t a)
{
    return (a >= 0x3200 && a <= 0x320D) || a == 0x3018 || a == 0x3019 ||
           a == 0x3031 || a == 0x36E9 || a == 0x36F9;
}

static bool ss_is_latched(uint16_t a)
{
    int i;

    for (i = 0; i < ARRAY_SIZE(ss_latched); i++) {
        if (ss_latched[i] == a) {
            return true;
        }
    }
    return false;
}

/*
 * The "dvp" output: streaming, with the parallel outputs enabled (0x3000,
 * 0x3001: the SC2331, SC2336 and SC2336P tables set them in their DVP modes
 * only).  A board that wires the part to a DVP input connects it.
 */
static void hisi_smartsens_update_dvp(HisiSmartSensState *s)
{
    qemu_set_irq(s->dvp, s->streaming && s->regs[0x3000 - SS_REG_BASE] &&
                         s->regs[0x3001 - SS_REG_BASE]);
}

static void hisi_smartsens_reset_regs(HisiSmartSensState *s)
{
    memset(s->regs, 0, sizeof(s->regs));
    /* Sofia checks reg 0x3107/0x3108 (ID) and optionally reg 0x3109 (discriminator) */
    s->regs[0x3107 - SS_REG_BASE] = s->id_high;
    s->regs[0x3108 - SS_REG_BASE] = s->id_low;
    s->regs[0x3109 - SS_REG_BASE] = s->disc;
    /* the line length a mode's init table leaves at its reset value */
    stw_be_p(s->regs + 0x320C - SS_REG_BASE, s->hts);
    stw_be_p(s->regs + 0x320E - SS_REG_BASE, s->vts);
    stw_be_p(s->regs + 0x3208 - SS_REG_BASE, s->width);
    stw_be_p(s->regs + 0x320A - SS_REG_BASE, s->height);
    if (s->addr_reg) {
        s->regs[0x3004 - SS_REG_BASE] = s->strap << 1;
    }
    memcpy(s->applied, s->regs, sizeof(s->applied));
}

/*
 * Back to the part's power-on state: the registers, the stream and, on a
 * part that can move (addr-reg), the SID pin's address.  The AnyCloud39
 * AV130 SDK's SC1346 driver relies on the last: its init writes 0x0103 = 1
 * and then talks to the part at 0x30 again before moving it with 0x3004.
 */
static void hisi_smartsens_power_on(HisiSmartSensState *s)
{
    s->reg_ptr = 0;
    s->cur_reg = 0;
    memset(s->reg_buf, 0, sizeof(s->reg_buf));
    s->streaming = false;
    sensor_sync_reset(&s->sync);
    hisi_smartsens_reset_regs(s);
    hisi_smartsens_update_dvp(s);
    if (s->addr_reg && s->strap &&
        I2C_SLAVE(s)->address != s->strap) {
        i2c_slave_set_address(I2C_SLAVE(s), s->strap);
    }
}

static int hisi_smartsens_event(I2CSlave *i2c, enum i2c_event event)
{
    HisiSmartSensState *s = HISI_SMARTSENS(i2c);

    if ((s->held || s->noclk) &&
        (event == I2C_START_SEND || event == I2C_START_RECV)) {
        return -1;              /* in reset, or no clock: no acknowledge */
    }
    switch (event) {
    case I2C_START_SEND:
        s->reg_ptr = 0;
        break;
    case I2C_START_RECV:
        s->cur_reg = ((uint16_t)s->reg_buf[0] << 8) | s->reg_buf[1];
        break;
    default:
        break;
    }
    return 0;
}

static int hisi_smartsens_send(I2CSlave *i2c, uint8_t data)
{
    HisiSmartSensState *s = HISI_SMARTSENS(i2c);

    if (s->reg_ptr < 2) {
        s->reg_buf[s->reg_ptr++] = data;
    } else {
        uint16_t addr = ((uint16_t)s->reg_buf[0] << 8) | s->reg_buf[1];

        xm_regtrace("sensor", ((uint32_t)s->bus << 24) |
                    ((uint32_t)i2c->address << 16) | addr, data);
        sensor_sync_write(&s->sync, addr, data);
        if (addr == 0x0100) {
            s->streaming = data & 1;
        } else if (addr == 0x0103 && (data & 1) && s->addr_reg) {
            /* software reset: what reset-n does, address included */
            hisi_smartsens_power_on(s);
            return 0;
        } else if (addr == 0x3004 && s->addr_reg) {
            /*
             * The 8-bit address: the part answers at data / 2 from the
             * next transfer on (the SDK's SC1346 driver writes the
             * new 7-bit address times two, then reads 0x3004 back at the
             * new address).
             */
            s->regs[addr - SS_REG_BASE] = data;
            s->applied[addr - SS_REG_BASE] = data;
            if (data >> 1) {
                i2c_slave_set_address(i2c, data >> 1);
            }
        } else if (addr >= SS_REG_BASE &&
                   addr < SS_REG_BASE + SS_REG_COUNT) {
            if (s->streaming && ss_mode_reg(addr) &&
                s->regs[addr - SS_REG_BASE] != data) {
                sensor_sync_violation(&s->sync, "mode register %04x changed "
                                      "while streaming (%02x -> %02x)", addr,
                                      s->regs[addr - SS_REG_BASE], data);
            }
            s->regs[addr - SS_REG_BASE] = data;
            /* a register the frame latches waits for the next frame */
            if (!s->sync.latching || !ss_is_latched(addr)) {
                s->applied[addr - SS_REG_BASE] = data;
            }
            if (addr == SS_GROUP_HOLD) {
                sensor_sync_hold(&s->sync, data == 0x00);
            }
        }
        hisi_smartsens_update_dvp(s);
        s->reg_buf[1]++;
        if (s->reg_buf[1] == 0) {
            s->reg_buf[0]++;
        }
    }
    return 0;
}

static uint8_t hisi_smartsens_recv(I2CSlave *i2c)
{
    HisiSmartSensState *s = HISI_SMARTSENS(i2c);
    uint8_t val = 0xFF;

    if (s->cur_reg == 0x0100) {
        val = s->streaming;
    } else if (s->cur_reg == 0x801e) {
        val = s->reg_801e;
    } else if (s->cur_reg == 0x8037) {
        /* the SC535HAI's SigmaStar driver gives up unless it reads 0 */
        val = 0;
    } else if (s->cur_reg >= SS_REG_BASE &&
               s->cur_reg < SS_REG_BASE + SS_REG_COUNT) {
        val = s->regs[s->cur_reg - SS_REG_BASE];
    }
    s->cur_reg++;
    return val;
}

/*
 * The exposure as the T31 SDK's sensor_sc2336 programs it (sc2336_set_expo):
 * rows in 0x3E00[3:0]:0x3E01:0x3E02[7:4], the analog gain's coarse step in
 * 0x3E09 (0x00 1x, 0x08 2x, 0x09 4x, 0x0B 8x, 0x0F 16x, 0x1F 32x) and its
 * fine part in 0x3E07, 0x80 = 1.0.  The SC4336P's driver (Hi3516CV610 SDK,
 * sc4336p_cmos.c dgain_table) also steps the digital gain's coarse part
 * in 0x3E06: 0x00, 0x01, 0x03, 0x07 for x1, x2, x4, x8.
 */
bool smartsens_exposure(Object *sensor, IngenicSensorExposure *e)
{
    HisiSmartSensState *s = (HisiSmartSensState *)
        object_dynamic_cast(sensor, TYPE_HISI_SMARTSENS);
    uint32_t coarse;

    if (!s) {
        return false;
    }
#define R(a) s->applied[(a) - SS_REG_BASE]
    e->lines = (R(0x3E00) & 0xF) << 12 | R(0x3E01) << 4 | R(0x3E02) >> 4;
    switch (R(0x3E09)) {
    case 0x08: coarse = 2; break;
    case 0x09: coarse = 4; break;
    case 0x0B: coarse = 8; break;
    case 0x0F: coarse = 16; break;
    case 0x1F: coarse = 32; break;
    default:   coarse = 1; break;
    }
    e->gain = coarse * (R(0x3E07) ? R(0x3E07) : 0x80) * 8 *
              ((R(0x3E06) & 0xF) + 1);
#undef R
    return true;
}

/* the SC465SL's registers: its own gain layout, and more exposure bits */
static bool smartsens_is_sc465sl(HisiSmartSensState *s)
{
    return s->gain_hcg && !s->gain_fine;
}

/*
 * The frame length the frame in progress uses: 0x320E/F, with the
 * SC465SL's bits 23:16 in 0x326D (sc465sl.c).
 */
static uint32_t smartsens_vts(HisiSmartSensState *s)
{
    uint32_t vts = s->applied[0x320E - SS_REG_BASE] << 8 |
                   s->applied[0x320F - SS_REG_BASE];

    if (smartsens_is_sc465sl(s)) {
        vts |= (uint32_t)s->applied[0x326D - SS_REG_BASE] << 16;
    }
    return vts;
}

/*
 * The frame around that exposure: 0x320E/F the frame length, 0x3208-B the
 * output window, as every SmartSens driver's mode tables set them.
 */
static void smartsens_sensor_exposure(Object *sensor, ImageSensorExposure *e)
{
    HisiSmartSensState *s = HISI_SMARTSENS(sensor);
    IngenicSensorExposure x = { 0 };

#define R(a) s->applied[(a) - SS_REG_BASE]
#define R16(a) (R(a) << 8 | R((a) + 1))
    smartsens_exposure(sensor, &x);
    e->lines = x.lines;
    e->gain = x.gain;
    if (s->gain_fine) {
        /*
         * The SC2310's pCus_GetAEGain, with the half rows its
         * pCus_SetAEUSecs writes (capped at twice the frame less 6):
         * coarse 0x3E08[4:2] + 1 (bit 5: HCG, x2.72), fine 0x3E09, digital
         * 0x3E07 / 0x80 and 0x3E06[3:0] + 1.  The SC850SL's has the same,
         * its HCG x3.125, and whole rows.
         */
        uint8_t fine = R(0x3E09) ? R(0x3E09) : s->gain_fine;
        uint8_t dig = R(0x3E07) ? R(0x3E07) : 0x80;
        double gain = (((R(0x3E08) >> 2) & 7) + 1) *
                      ((double)fine / s->gain_fine) * (dig / 128.0) *
                      ((R(0x3E06) & 0xF) + 1) *
                      (!(R(0x3E08) & 0x20) ? 1.0 :
                       s->gain_hcg ? s->gain_hcg / 1024.0 : 2.72);

        e->lines = s->exp_rows ? x.lines : x.lines / 2;
        e->gain = gain * 1024;
    }
    e->vts = smartsens_vts(s);
    if (smartsens_is_sc465sl(s)) {
        /*
         * The SC465SL (GK7206 SDK sc465sl.c): rows in 0x3E20:0x3E00:
         * 0x3E01:0x3E02[7:4] (sc465sl_update_inttime), the frame length's
         * bits 23:16 in 0x326D; analog gain 0x3E08:0x3E09 as its
         * again_table: coarse 0x3E08[3:0] + 1 (0, 1, 3, 7, F: x1 .. x16),
         * bit 7 the HCG (x3.41), fine 0x3E09 / 0x20; digital gain
         * 0x3E06[3:0] + 1 times 0x3E07 / 0x80 (dgain_table).  The
         * SC431HAI's gains are the same, its exposure in half rows.
         */
        uint8_t fine = R(0x3E09) ? R(0x3E09) : 0x20;
        uint8_t dig = R(0x3E07) ? R(0x3E07) : 0x80;
        double gain = ((R(0x3E08) & 0xF) + 1) * (fine / 32.0) *
                      (R(0x3E08) & 0x80 ? s->gain_hcg / 1024.0 : 1.0) *
                      ((R(0x3E06) & 0xF) + 1) * (dig / 128.0);

        e->lines = (uint32_t)R(0x3E20) << 20 | R(0x3E00) << 12 |
                   R(0x3E01) << 4 | R(0x3E02) >> 4;
        if (!s->exp_rows) {
            e->lines /= 2;
        }
        e->gain = gain * 1024;
    }
    e->width = R16(0x3208);
    e->height = R16(0x320A);
#undef R16
#undef R
}

static int64_t smartsens_frame_ns(Object *sensor)
{
    HisiSmartSensState *s = HISI_SMARTSENS(sensor);
    const uint64_t hts = s->applied[0x320C - SS_REG_BASE] << 8 |
                         s->applied[0x320D - SS_REG_BASE];
    const uint64_t vts = smartsens_vts(s);

    uint32_t pclk = s->pclk;

    if (s->pclk_20 && s->applied[0x36E9 - SS_REG_BASE] == 0x20) {
        pclk = s->pclk_20;
    }
    if (!pclk || !hts || !vts) {
        return 0;
    }
    return hts * vts * NANOSECONDS_PER_SECOND / pclk;
}

/*
 * A frame starts: the registers written for it take effect, unless a
 * group hold is still open; then the datasheet's rules on the frame
 * (sc2315e_cmos.c: the exposure is in half rows, at most 2 x VTS - 4).
 */
static bool smartsens_frame_start(Object *sensor)
{
    HisiSmartSensState *s = HISI_SMARTSENS(sensor);
    ImageSensorExposure e = { 0 };
    IngenicSensorExposure raw = { 0 };
    bool pending = false;
    int i;

    for (i = 0; i < ARRAY_SIZE(ss_latched); i++) {
        if (s->applied[ss_latched[i] - SS_REG_BASE] !=
            s->regs[ss_latched[i] - SS_REG_BASE]) {
            pending = true;
        }
    }
    if (sensor_sync_frame_start(&s->sync, smartsens_frame_ns(sensor),
                                smartsens_vts(s), pending)) {
        for (i = 0; i < ARRAY_SIZE(ss_latched); i++) {
            s->applied[ss_latched[i] - SS_REG_BASE] =
                s->regs[ss_latched[i] - SS_REG_BASE];
        }
    }
    s->sync.vts = smartsens_vts(s);
    s->sync.frame_ns = smartsens_frame_ns(sensor);
    if (!s->streaming) {
        return true;
    }
    IMAGE_SENSOR_GET_CLASS(sensor)->exposure(sensor, &e);
    smartsens_exposure(sensor, &raw);
    if (smartsens_is_sc465sl(s)) {
        /* the SC465SL: rows with 0x3E20's high bits (sc465sl.c) */
        raw.lines = s->exp_rows ? e.lines : e.lines * 2;
    }
    if (!s->exp_rows) {
        /* most parts count half rows (decoded before any conversion) */
        if (e.vts && raw.lines + 4 > 2 * e.vts) {
            sensor_sync_violation(&s->sync, "exposure %u half rows beyond "
                                  "the frame (2 x VTS %u - 4)", raw.lines,
                                  e.vts);
        }
    } else if (e.vts && raw.lines > e.vts) {
        sensor_sync_violation(&s->sync, "exposure %u rows longer than the "
                              "frame (VTS %u)", raw.lines, e.vts);
    }
    if (e.vts && e.height && e.vts <= e.height) {
        sensor_sync_violation(&s->sync, "frame of %u rows shorter than its "
                              "window of %u", e.vts, e.height);
    }
    return true;
}

/* "lines" / "vts": the exposure and frame length the frame in progress
 * uses, for a twin's tooling (qom-get) */
static void smartsens_get_applied(Object *obj, Visitor *v, const char *name,
                                  void *opaque, Error **errp)
{
    ImageSensorExposure e = { 0 };
    uint32_t value;

    IMAGE_SENSOR_GET_CLASS(obj)->exposure(obj, &e);
    value = !strcmp(name, "lines") ? e.lines : e.vts;
    visit_type_uint32(v, name, &value, errp);
}

/*
 * "exposure" (read-only): what the frame in progress uses (applied[]), as integration
 * rows times total gain, gain 1.0 = 1024 -- for an ISP model to scale
 * its statistics by, so the AE loop closes. The SC450AI's coding
 * (its SDK sc450ai_ae_ctrl.c tables), shared by the SC*AI family:
 * rows in 0x3E00[3:0]:0x3E01:0x3E02[7:4]; analog gain 0x3E08 coarse
 * (bit 5 the x3.8125 HCG step, each of bits 2-4 a x2 step) times
 * 0x3E09 / 64; digital gain 0x3E06 coarse (0, 1, 3, 7 = x1, 2, 4, 8)
 * times 0x3E07 / 128. Unprogrammed fine gains count as 1.0.
 */
static void hisi_smartsens_get_exposure(Object *obj, Visitor *v,
                                        const char *name, void *opaque,
                                        Error **errp)
{
    HisiSmartSensState *s = HISI_SMARTSENS(obj);
#define SSR(a) (s->applied[(a) - SS_REG_BASE])
    uint64_t rows = ((SSR(0x3e00) & 0xf) << 12) | (SSR(0x3e01) << 4) |
                    (SSR(0x3e02) >> 4);
    uint8_t ac = SSR(0x3e08), af = SSR(0x3e09) ? SSR(0x3e09) : 0x40;
    uint8_t dc = SSR(0x3e06) & 0xf, df = SSR(0x3e07) ? SSR(0x3e07) : 0x80;
    /* gain, 1.0 = 1024 << 13: coarse x3.8125 is 61/16 */
    uint64_t g = (uint64_t)(1u << ctpop8((ac >> 2) & 7)) *
                 ((ac & 0x20) ? 61 : 16) * af * (dc + 1) * df;
    uint64_t e = rows * g * 1024 / (16 * 64 * 128);
#undef SSR

    visit_type_uint64(v, name, &e, errp);
}

static void hisi_smartsens_set_reset_n(void *opaque, int n, int level);

/*
 * The master clock, where a board wires it to a switchable SoC clock: an
 * SC1346 without one does not answer on I2C, which is how the V380
 * dual-lens camera's stock sensor probe tells its lenses apart (one clock
 * off at a time, then a probe at 0x30; OpenIPC/firmware#3312).  Unwired,
 * the part is clocked.
 */
static void hisi_smartsens_set_mclk(void *opaque, int n, int level)
{
    HisiSmartSensState *s = opaque;

    s->noclk = !level;
}

static void hisi_smartsens_init(Object *obj)
{
    HisiSmartSensState *s = HISI_SMARTSENS(obj);

    sensor_sync_add_properties(obj, &s->sync);
    qdev_init_gpio_in_named(DEVICE(obj), hisi_smartsens_set_reset_n,
                            "reset-n", 1);
    qdev_init_gpio_in_named(DEVICE(obj), hisi_smartsens_set_mclk, "mclk", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->dvp, "dvp", 1);
    object_property_add(obj, "lines", "uint32", smartsens_get_applied, NULL,
                        NULL, NULL);
    object_property_add(obj, "vts", "uint32", smartsens_get_applied, NULL,
                        NULL, NULL);
    object_property_add(obj, "exposure", "uint64",
                        hisi_smartsens_get_exposure, NULL, NULL, NULL);
}

static void hisi_smartsens_realize(DeviceState *dev, Error **errp)
{
    HisiSmartSensState *s = HISI_SMARTSENS(dev);

    snprintf(s->name, sizeof(s->name), "smartsens-%02x%02x", s->id_high,
             s->id_low);
    s->strap = I2C_SLAVE(dev)->address;
    s->sync.name = s->name;
}

static void hisi_smartsens_reset(DeviceState *dev)
{
    HisiSmartSensState *s = HISI_SMARTSENS(dev);

    s->held = false;
    hisi_smartsens_power_on(s);
}

/*
 * RESETB, active low, where a board wires it: held low the part answers
 * nothing (a read sees the bus's 0xFF); released, it comes back as at
 * power-on.  Two SC1346 behind the AK3918EV300L's MIPI switch each have
 * one (GPIO 19 and 18 in the V380's device tree, OpenIPC/firmware#3312).
 */
static void hisi_smartsens_set_reset_n(void *opaque, int n, int level)
{
    HisiSmartSensState *s = opaque;
    bool held = !level;

    /*
     * Edges only: the GPIO block drives every pad again after each
     * register write, and a part moved with 0x3004 keeps its address
     * while its reset stays high (the switch on GPIO 17 flips between
     * every pair of frames).
     */
    if (held == s->held) {
        return;
    }
    s->held = held;
    if (held) {
        hisi_smartsens_power_on(s);
    }
    /*
     * A part in reset does not drive the bus.  QEMU fails a transfer that
     * any device at the address refuses, so a held part leaves the bus
     * (an address no 7-bit transfer names) and comes back at its strap:
     * the vendor driver moves one SC1346 onto the other's address while
     * the other is held, and silicon answers it.
     */
    if (s->strap) {
        i2c_slave_set_address(I2C_SLAVE(s), s->held ? 0xFF : s->strap);
    }
}

/* a stream from before applied[] (version 1): the frame uses what was
 * written */
static int hisi_smartsens_post_load(void *opaque, int version_id)
{
    HisiSmartSensState *s = opaque;

    if (version_id < 2) {
        memcpy(s->applied, s->regs, sizeof(s->applied));
    }
    return 0;
}

static const Property hisi_smartsens_props[] = {
    DEFINE_PROP_UINT8("id_high", HisiSmartSensState, id_high, 0x00),
    DEFINE_PROP_UINT8("id_low",  HisiSmartSensState, id_low,  0x00),
    DEFINE_PROP_UINT8("gain-fine", HisiSmartSensState, gain_fine, 0),
    DEFINE_PROP_UINT8("disc",    HisiSmartSensState, disc,    0x00),
    /* the pixel clock, when the part's is known (the catalogue's): 0 for
     * none, then the ISP keeps its own frame rate */
    DEFINE_PROP_UINT32("pclk",   HisiSmartSensState, pclk,    0),
    /* 0x320C/D's reset value, for modes whose init table leaves it: 0
     * for none */
    DEFINE_PROP_UINT32("pclk-20", HisiSmartSensState, pclk_20, 0),
    DEFINE_PROP_UINT16("reset-vts", HisiSmartSensState, vts, 0),
    DEFINE_PROP_UINT16("reset-width", HisiSmartSensState, width, 0),
    DEFINE_PROP_UINT16("reset-height", HisiSmartSensState, height, 0),
    DEFINE_PROP_UINT16("hts",    HisiSmartSensState, hts,     0),
    /* the exposure registers count whole rows (the SC4336P: its driver
     * bounds them by VTS - 10), not half rows as most parts do */
    DEFINE_PROP_BOOL("exp-rows", HisiSmartSensState, exp_rows, false),
    /* not 0: the SC465SL's gain registers, with this HCG factor (1/1024) */
    DEFINE_PROP_UINT16("gain-hcg", HisiSmartSensState, gain_hcg, 0),
    DEFINE_PROP_UINT8("reg_801e", HisiSmartSensState, reg_801e, 0xff),
    /* 0x3004 holds the bus address, and 0x0103 resets it (the SC1346) */
    DEFINE_PROP_BOOL("addr-reg", HisiSmartSensState, addr_reg, false),
    /* the board's bus number, for the XM_REGTRACE log only */
    DEFINE_PROP_UINT8("bus",     HisiSmartSensState, bus,     0x00),
};

/* What the guest programmed: the register file and the address pointer. */
static const VMStateDescription vmstate_hisi_smartsens = {
    .name = TYPE_HISI_SMARTSENS,
    .version_id = 5,
    .minimum_version_id = 1,
    .post_load = hisi_smartsens_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, HisiSmartSensState),
        VMSTATE_UINT8_ARRAY(reg_buf, HisiSmartSensState, 2),
        VMSTATE_UINT8(reg_ptr, HisiSmartSensState),
        VMSTATE_UINT16(cur_reg, HisiSmartSensState),
        VMSTATE_UINT8_ARRAY(regs, HisiSmartSensState, SS_REG_COUNT),
        VMSTATE_UINT8_ARRAY_V(applied, HisiSmartSensState, SS_REG_COUNT, 2),
        VMSTATE_BOOL_V(streaming, HisiSmartSensState, 2),
        VMSTATE_BOOL_V(sync.latching, HisiSmartSensState, 2),
        VMSTATE_BOOL_V(sync.hold, HisiSmartSensState, 2),
        VMSTATE_UINT32_V(sync.frame, HisiSmartSensState, 2),
        VMSTATE_UINT32_V(sync.violations, HisiSmartSensState, 2),
        VMSTATE_UINT32_V(sync.latches, HisiSmartSensState, 3),
        VMSTATE_UINT32_V(sync.late_latch, HisiSmartSensState, 3),
        VMSTATE_BOOL_V(held, HisiSmartSensState, 4),
        VMSTATE_UINT8_V(strap, HisiSmartSensState, 4),
        VMSTATE_BOOL_V(noclk, HisiSmartSensState, 5),
        VMSTATE_END_OF_LIST()
    }
};

/* A part in reset or without its clock sends nothing, whatever it was told */
static bool smartsens_streaming(Object *sensor)
{
    HisiSmartSensState *s = HISI_SMARTSENS(sensor);

    return s->streaming && !s->held && !s->noclk;
}

static void hisi_smartsens_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);

    device_class_set_legacy_reset(dc, hisi_smartsens_reset);
    dc->realize = hisi_smartsens_realize;
    dc->vmsd = &vmstate_hisi_smartsens;
    device_class_set_props(dc, hisi_smartsens_props);
    k->event = hisi_smartsens_event;
    k->recv  = hisi_smartsens_recv;
    k->send  = hisi_smartsens_send;
    IMAGE_SENSOR_CLASS(klass)->exposure = smartsens_sensor_exposure;
    IMAGE_SENSOR_CLASS(klass)->frame_start = smartsens_frame_start;
    IMAGE_SENSOR_CLASS(klass)->frame_ns = smartsens_frame_ns;
    IMAGE_SENSOR_CLASS(klass)->streaming = smartsens_streaming;
}

static const TypeInfo hisi_smartsens_info = {
    .name          = TYPE_HISI_SMARTSENS,
    .parent        = TYPE_I2C_SLAVE,
    .instance_size = sizeof(HisiSmartSensState),
    .instance_init = hisi_smartsens_init,
    .class_init    = hisi_smartsens_class_init,
    .interfaces    = (const InterfaceInfo[]) {
        { TYPE_IMAGE_SENSOR },
        { }
    },
};

static void hisi_smartsens_register_types(void)
{
    type_register_static(&hisi_smartsens_info);
}

type_init(hisi_smartsens_register_types)
