/*
 * Novatek LCD210 display controller and TVE100 TV encoder: the second
 * display path of NA51103 (lcd2@0x2_F0820000 SPI 20, tve@0x2_F0840000 SPI
 * 51) and NA51068 (lcd200@0xFDB00000 SPI 12, tve100@0xFAD00000 SPI 33).
 *
 * LCD210 ("nvt,lcd200", the SDK's "lcd200") is a Faraday FTLCDC210.  It
 * sends BT.656 to the TV encoder (CVBS) or parallel RGB to the VGA DAC.
 * Programmed by kdrv_videoout/lcd210/flcd200-{common,drv}.ko and
 * kflow_videoout/lcd210/flcd200-pip.ko (NA51068: flcd200-pip.ko holds the
 * controller) and by opennovatek's open_flcd200-*; register names from
 * the NA51068 SDK's lcd210/dev.h.
 *
 *   0x000  FEATURE: bit 0 enable, 1 panel on (RGB out), 3 YUV, [9:8]
 *          blending, [11:10] sub pictures shown (0..2), 13 BT.656 out,
 *          14 the pattern generator (colour bars)
 *   0x004  PANEL_PARAM: [2:0] image 0's bits a pixel (0..3 1 / 2 / 4 / 8
 *          through the palette, 4 RGB565, 5 RGB888 in 32 bits), [6:5]
 *          endian (0: the lowest bits are the first pixel of a byte)
 *   0x008 / 0x00C / 0x010  interrupt mask / clear (write 1) / status;
 *          bit 2 frame done, the one the drivers enable
 *   0x018 + 0xC n  image n's frame base (images 0..2)
 *   0x100  [7:0] the line length / 16 - 1; 0x104 [11:0] lines - 1: the
 *          size image 0 has (the "desk")
 *   0x208  BT.656 [23:12] lines a frame (525 NTSC, 625 PAL)
 *   0x300  blending: [7:0] sub picture 1's weight, [15:8] sub picture 2's
 *   0x304 / 0x308  sub picture 1 position x << 16 | y, size w << 16 | h
 *          (11 bits each; bit 27 of 0x308 is the vendor's update strobe)
 *   0x30C / 0x310  the same for sub picture 2
 *   0x314  image n's priority in [2n+1:2n]: higher is drawn over lower
 *   0x318  image n's format in [4n+3:4n]: 0..3 1 / 2 / 4 / 8 bits a pixel
 *          through the palette, 4 RGB565, 5 RGB888 (32 bits), 6
 *          ARGB8888, 7 RGB555 ([25+2n:24+2n] 1: ARGB1555, 2: RGB444), 8
 *          YUV422 UYVY.  Image 0: YUV422 while FEATURE bit 3 is set, else
 *          [3:0] here, or PANEL_PARAM's bits a pixel while that is 0 --
 *          the vendor U-Boot's boot logo sets only PANEL_PARAM (0x84:
 *          RGB565), the kernel drivers write this register
 *   0x320  colour key: [23:0] RGB888, bit 24 on, for both sub pictures
 *          (the vendor's pip_set_ckey() writes it for either); 0x324 a
 *          second one, sub picture 2's (the vendor sets it on, black)
 *   0xA00  palette RAM, 256 RGB565 entries two a word (even in [15:0])
 *
 * A sub picture's lines are its width apart, image 0's the desk's.
 * Palette index 0 is transparent (the vendor's API keeps it for that), as
 * are ARGB pixels with alpha 0 and the key colours.  A blended sub picture
 * (FEATURE [9:8] >= its number) is mixed with what is below by its weight
 * in 0x300 (255 opaque, 0 invisible).  The vendor's flcd200-pip starts at
 * 0x00FF (sub picture 1 opaque, 2 invisible) and Sofia sets 0xFFFF.
 *
 * The frame interrupt comes at 30 (NTSC) or 25 (PAL) frames a second in
 * BT.656, 60 in RGB, while the controller is enabled.
 *
 * The picture is a console of its own (QOM id "lcd210": "screendump
 * file.ppm lcd210"; the first console stays LCD310's).  In BT.656 it is
 * what the TV encoder sends: 720x480 or 720x576 as TVE100's standard says,
 * black while either is off, the CVBS DAC is powered down, the encoder is
 * in reset or set to send black, or the LCD210's frame has the other
 * standard's line count.  In RGB it is what the VGA DAC shows from
 * LCD210 (DAC_TOP_CTRL source 0): the desk at its size.
 *
 * Frame bases (0x018 + 0xC n, and image 0's U / V at 0x01C / 0x020) are
 * taken at the start of a frame (the frame interrupt's tick) while the
 * controller runs, at once while it is off or as it starts: the vendor
 * writes them from its frame-done handler, with no strobe (EXACT); when
 * the hardware takes them is INFERRED (Faraday's "next base" latch).
 *
 * Colour management (0x400..0x40C, the vendor's words: 0x400 [7:0]
 * brightness sign / magnitude, [13:8] saturation, 32 unity; 0x404 hue
 * cos [13:8] / sign 14, sin [5:0] / sign 6, in 32nds; 0x408 sharpness,
 * not applied; 0x40C contrast slope [20:16] in quarters and the offset
 * [11:0] (bit 12 its sign: set, subtracted) -- EXACT) acts on the picture
 * in YCbCr (BT.601): Y + brightness, CbCr x saturation / 32, CbCr turned
 * by (cos, sin) / 32, Y x slope / 4 less the offset / 4 -- the arithmetic
 * APPROXIMATE.  Reset is the vendor's defaults (0x2000, 0x2000, 0x422008,
 * 0x40000: unchanged), which leave the pixels exact.
 *
 * Gamma: 0x600 / 0x700 / 0x800, 256 R / G / B entries four a word (entry
 * 4k in [7:0]), on the RGB output only -- the vendor loads its table
 * (within 2 of identity) when it starts an RGB / VGA mode, never in
 * BT.656 (EXACT); there is no enable bit.  Reset: identity.
 *
 * The hardware cursor (FEATURE bit 12; the vendor's dev_cursor() for
 * LCD200_IOC_SET_IOCURSOR, a struct fb_cursor): 0x1200 [27:16] x, [11:0]
 * y of its top left, bit 29 32x32 (else 12x16), bit 28 set by the vendor;
 * 0x1204 / 0x1208 / 0x120C colours 1..3, Y << 16 | Cb << 8 | Cr; the
 * 32x32 image at 2 bits a pixel, a line 16 pixels a word in two halves
 * (0x1300 + 4r left / 0x1340 + 4r right for lines 0..15, 0x1380 / 0x13C0
 * for 16..31) -- EXACT; the first pixel in a word's [31:30], 0
 * transparent, the 12x16 layout (a line a word from 0x1300) INFERRED.  It
 * is drawn last, over the desk.
 *
 * Never used by either vendor and modelled as the FTLCDC210's features
 * would suggest (INFERRED): YUV420 (FEATURE bit 2 with bit 3: image 0
 * planar, Y at 0x018, Cb at 0x01C, Cr at 0x020, each 0 meaning right
 * after the previous plane); POP (FEATURE bit 7: images 0..3 at half size
 * in the desk's quarters, image 3 at 0x03C with its format in 0x318
 * [15:12]); the scaler (FEATURE bit 5: the images make a 0x1100 x 0x1104
 * picture, scaled, nearest pixel, to 0x1108 x 0x110C at the desk's top
 * left).
 *
 * Not modelled: sharpness, underrun / bus-error interrupts.
 *
 * trace=on logs every register write (-d unimp).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "system/address-spaces.h"
#include "ui/console.h"

/* ---- TVE100 ---- */

#define TYPE_NVT_TVE100 "nvt-tve100"
OBJECT_DECLARE_SIMPLE_TYPE(NvtTve100State, NVT_TVE100)

/*
 * TVE100 (the NA51068 SDK's tve100_reg.h):
 *   0x00  FORMAT_CTRL [1:0] standard: 0 NTSC, 2 PAL (1 / 3: their
 *         525 / 625-line variants)
 *   0x08  OUTPUT_CTRL bit 4 send black, bit 5 send blue
 *   0x10  SWRST bit 0: the encoder held in reset
 *   0x44  CVBS DAC: bit 0 analog, bit 1 digital power down
 *   0x58  VGA DAC bit 0 analog power down; 0x5C / 0x60 / 0x64 R / G / B
 *         DAC bit 0 power down
 *   0x68  DAC_TOP_CTRL [1:0] the VGA DAC's source: 0 LCD210, 1 / 2 LCD310
 *   0x6C  TEST_CTRL [1:0] test mode: 2 holds the CVBS DAC at 0x48's
 *         [9:0] (the plug detection's level): a flat grey picture
 * Everything else is storage.  Reset leaves every register 0: the DACs
 * powered, NTSC.  The boards load the drivers with plug detection off,
 * and neither NA51103's vendor module nor the Apps then power the CVBS
 * DAC on: on silicon it must come up powered.
 *
 * CVBS plug detection (the vendor's nvt_tve100.ko plug_in_init(),
 * tve100_handle_irq() and plug task, both chips; tve100_reg.h's names):
 *   0x40  AUTO_DET_EN: bit 0 op_en_sel, 1 fw_op_en (the firmware's
 *         plug-in check), 2 hw_op_en (the hardware's plug-out watch); 4 /
 *         5 clear the plug-in / plug-out status (strobes, read 0)
 *   0x4C  DET_INTEN, 0x50 DET_INTSTS: bit 0 plug in, bit 1 plug out; the
 *         status is cleared only through 0x40 bits 4 / 5
 * "cvbs-plugged" (on / off, settable at run time: HMP "qom-set
 * /machine/tve100 cvbs-plugged off") is the cable, a TV on it by default.
 * The plug-in status latches while a TV is on the cable, fw_op_en is set
 * and the CVBS DAC is powered (0x44 [1:0] 0: the vendor powers it for
 * 100 us around each arming); the plug-out status while none is and
 * hw_op_en is set; a clear while the condition holds latches it again.
 * The interrupt is 0x50 & 0x4C.  EXACT as the vendor's code reads and
 * writes the bits; the comparator behind them (0x44 [13:12] reference,
 * 0x48 level, 0x54 inversion, bits 30 / 31 its outputs, never read) is
 * not modelled.  The picture does not depend on the cable.
 */
#define TVE_SIZE            0x1000
#define TVE_FORMAT          0x00
#define TVE_OUTPUT          0x08
#define TVE_SWRST           0x10
#define TVE_CVBS_DAC        0x44
#define TVE_DAC_VAL         0x48
#define TVE_VGA_DAC         0x58
#define TVE_VGA_R_DAC       0x5C
#define TVE_VGA_G_DAC       0x60
#define TVE_VGA_B_DAC       0x64
#define TVE_DAC_TOP         0x68
#define TVE_TEST            0x6C
#define TVE_DET_EN          0x40
#define TVE_DET_INTEN       0x4C
#define TVE_DET_INTSTS      0x50

#define DET_FW_OP           (1u << 1)
#define DET_HW_OP           (1u << 2)
#define DET_CLR_IN          (1u << 4)
#define DET_CLR_OUT         (1u << 5)
#define DET_IN              (1u << 0)
#define DET_OUT             (1u << 1)

#define TVE_OUT_BLACK       (1u << 4)
#define TVE_OUT_BLUE        (1u << 5)

struct NvtTve100State {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    uint32_t regs[TVE_SIZE / 4];
    bool trace;
    bool plugged;               /* a TV on the CVBS output */
};

static uint64_t nvt_tve100_read(void *opaque, hwaddr offset, unsigned size)
{
    NvtTve100State *s = opaque;

    return s->regs[offset / 4];
}

/* the plug detection's status latches, and the interrupt */
static void nvt_tve100_detect(NvtTve100State *s)
{
    uint32_t en = s->regs[TVE_DET_EN / 4];

    if (s->plugged && (en & DET_FW_OP) && !(s->regs[TVE_CVBS_DAC / 4] & 3)) {
        s->regs[TVE_DET_INTSTS / 4] |= DET_IN;
    }
    if (!s->plugged && (en & DET_HW_OP)) {
        s->regs[TVE_DET_INTSTS / 4] |= DET_OUT;
    }
    qemu_set_irq(s->irq, (s->regs[TVE_DET_INTSTS / 4] &
                          s->regs[TVE_DET_INTEN / 4] & 3) != 0);
}

static void nvt_tve100_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size)
{
    NvtTve100State *s = opaque;

    if (s->trace) {
        qemu_log_mask(LOG_UNIMP, "nvt-tve100: 0x%03x <- 0x%08x\n",
                      (unsigned)offset, (uint32_t)value);
    }
    switch (offset) {
    case TVE_DET_INTSTS:
        return;                         /* cleared through 0x40 only */
    case TVE_DET_EN:
        if (value & DET_CLR_IN) {
            s->regs[TVE_DET_INTSTS / 4] &= ~DET_IN;
        }
        if (value & DET_CLR_OUT) {
            s->regs[TVE_DET_INTSTS / 4] &= ~DET_OUT;
        }
        value &= ~(DET_CLR_IN | DET_CLR_OUT);
        break;
    }
    s->regs[offset / 4] = value;
    nvt_tve100_detect(s);
}

static const MemoryRegionOps nvt_tve100_ops = {
    .read = nvt_tve100_read,
    .write = nvt_tve100_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

/* the standard's active lines */
static uint32_t nvt_tve100_lines(NvtTve100State *s)
{
    return s->regs[TVE_FORMAT / 4] & 2 ? 576 : 480;
}

/* the lines a frame of the standard has, BT.656 blanking included */
static uint32_t nvt_tve100_total(NvtTve100State *s)
{
    return s->regs[TVE_FORMAT / 4] & 2 ? 625 : 525;
}

static bool nvt_tve100_cvbs_on(NvtTve100State *s)
{
    return !(s->regs[TVE_SWRST / 4] & 1) &&
           !(s->regs[TVE_CVBS_DAC / 4] & 3);
}

static bool nvt_tve100_vga_from_lcd210(NvtTve100State *s)
{
    return !(s->regs[TVE_DAC_TOP / 4] & 3) &&
           !((s->regs[TVE_VGA_DAC / 4] | s->regs[TVE_VGA_R_DAC / 4] |
              s->regs[TVE_VGA_G_DAC / 4] | s->regs[TVE_VGA_B_DAC / 4]) & 1);
}

static void nvt_tve100_reset(DeviceState *dev)
{
    NvtTve100State *s = NVT_TVE100(dev);

    memset(s->regs, 0, sizeof(s->regs));
    qemu_irq_lower(s->irq);
}

static bool nvt_tve100_get_plugged(Object *obj, Error **errp)
{
    return NVT_TVE100(obj)->plugged;
}

static void nvt_tve100_set_plugged(Object *obj, bool value, Error **errp)
{
    NvtTve100State *s = NVT_TVE100(obj);

    s->plugged = value;
    if (DEVICE(s)->realized) {
        nvt_tve100_detect(s);
    }
}

static void nvt_tve100_instance_init(Object *obj)
{
    NVT_TVE100(obj)->plugged = true;
}

static void nvt_tve100_init(Object *obj)
{
    NvtTve100State *s = NVT_TVE100(obj);

    nvt_tve100_instance_init(obj);
    memory_region_init_io(&s->iomem, obj, &nvt_tve100_ops, s,
                          TYPE_NVT_TVE100, TVE_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const Property nvt_tve100_properties[] = {
    DEFINE_PROP_BOOL("trace", NvtTve100State, trace, false),
};

/* the cable, sent only when no TV is on it (the default has one) */
static bool nvt_tve100_cable_needed(void *opaque)
{
    return !((NvtTve100State *)opaque)->plugged;
}

static const VMStateDescription vmstate_nvt_tve100_cable = {
    .name = TYPE_NVT_TVE100 "/cable",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = nvt_tve100_cable_needed,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(plugged, NvtTve100State),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_nvt_tve100 = {
    .name = TYPE_NVT_TVE100,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NvtTve100State, TVE_SIZE / 4),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_nvt_tve100_cable,
        NULL
    }
};

static void nvt_tve100_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, nvt_tve100_reset);
    device_class_set_props(dc, nvt_tve100_properties);
    dc->vmsd = &vmstate_nvt_tve100;
    object_class_property_add_bool(klass, "cvbs-plugged",
                                   nvt_tve100_get_plugged,
                                   nvt_tve100_set_plugged);
    object_class_property_set_description(klass, "cvbs-plugged",
        "a TV on the CVBS output, for the plug detection (on, off; "
        "settable at run time)");
}

/* ---- LCD210 ---- */

#define TYPE_NVT_LCD210 "nvt-lcd210"
OBJECT_DECLARE_SIMPLE_TYPE(NvtLcd210State, NVT_LCD210)

#define LCD_SIZE            0x10000
#define LCD_FEATURE         0x000
#define LCD_PANEL_PARAM     0x004
#define LCD_INT_MASK        0x008
#define LCD_INT_CLEAR       0x00C
#define LCD_INT_STATUS      0x010
#define LCD_FB_BASE(n)      (0x018 + 0x0C * (n))
#define LCD_HTIMING         0x100
#define LCD_VTIMING0        0x104
#define LCD_CCIR_RES        0x208
#define LCD_PIP_BLEND       0x300
#define LCD_PIP_POS(n)      (0x304 + 8 * ((n) - 1))
#define LCD_PIP_DIM(n)      (0x308 + 8 * ((n) - 1))
#define LCD_PIP_PRI         0x314
#define LCD_IMG_FMT         0x318
#define LCD_COLOR_KEY       0x320
#define LCD_COLOR_KEY2      0x324
#define LCD_COLOR_MP(n)     (0x400 + 4 * (n))
#define LCD_GAMMA(c)        (0x600 + 0x100 * (c))
#define LCD_PALETTE         0xA00
#define LCD_SCALER_HIN      0x1100
#define LCD_SCALER_VIN      0x1104
#define LCD_SCALER_HOUT     0x1108
#define LCD_SCALER_VOUT     0x110C
#define LCD_CURSOR_POS      0x1200
#define LCD_CURSOR_COL(k)   (0x1200 + 4 * (k))
#define LCD_CURSOR_DATA     0x1300
#define LCD_BASES           0x018           /* 0x018..0x047: latched */
#define LCD_NBASES          12

#define FEAT_EN             (1u << 0)
#define FEAT_ON             (1u << 1)
#define FEAT_YUV420         (1u << 2)
#define FEAT_YUV            (1u << 3)
#define FEAT_SCALER         (1u << 5)
#define FEAT_POP            (1u << 7)
#define FEAT_CURSOR         (1u << 12)
#define FEAT_BLEND_SHIFT    8
#define FEAT_PIP_SHIFT      10
#define FEAT_CCIR           (1u << 13)
#define FEAT_PATGEN         (1u << 14)

#define INT_VSTATUS         (1u << 2)

#define LCD_IMAGES          3
#define LCD_MAX_W           2048
#define LCD_MAX_H           2048
#define LCD_TV_W            720

struct NvtLcd210State {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QemuConsole *con;
    QEMUTimer *vsync;
    NvtTve100State *tve;
    uint32_t regs[LCD_SIZE / 4];
    uint32_t base[LCD_NBASES];          /* the frame bases taken */
    uint32_t width, height;
    uint32_t *desk;
    uint32_t desk_w, desk_h;
    bool trace;
    bool warned_std;
    bool base_loaded;
};

static uint32_t *lreg(NvtLcd210State *s, hwaddr off)
{
    return &s->regs[off / 4];
}

static void nvt_lcd210_update_irq(NvtLcd210State *s)
{
    qemu_set_irq(s->irq, (*lreg(s, LCD_INT_STATUS) &
                          *lreg(s, LCD_INT_MASK) & 0xF) != 0);
}

static bool nvt_lcd210_tv(NvtLcd210State *s)
{
    return *lreg(s, LCD_FEATURE) & FEAT_CCIR;
}

/* frames a second: from the BT.656 line count, else 60 */
static int64_t nvt_lcd210_period(NvtLcd210State *s)
{
    uint32_t fps = 60;

    if (nvt_lcd210_tv(s)) {
        fps = ((*lreg(s, LCD_CCIR_RES) >> 12) & 0xFFF) >= 600 ? 25 : 30;
    }
    return NANOSECONDS_PER_SECOND / fps;
}

/* the frame bases as the controller takes them */
static void nvt_lcd210_latch(NvtLcd210State *s)
{
    memcpy(s->base, lreg(s, LCD_BASES), sizeof(s->base));
}

static uint32_t lbase(NvtLcd210State *s, hwaddr off)
{
    return s->base[(off - LCD_BASES) / 4];
}

static void nvt_lcd210_vsync(void *opaque)
{
    NvtLcd210State *s = opaque;

    if (*lreg(s, LCD_FEATURE) & FEAT_EN) {
        nvt_lcd210_latch(s);                /* the frame that starts */
        *lreg(s, LCD_INT_STATUS) |= INT_VSTATUS;
        nvt_lcd210_update_irq(s);
    }
    timer_mod(s->vsync, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              nvt_lcd210_period(s));
}

static uint8_t clamp8(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

static uint32_t yuv2rgb(int y, int u, int v)
{
    int c = y - 16;

    u -= 128;
    v -= 128;
    return 0xFF000000 |
           clamp8((298 * c + 409 * v + 128) >> 8) << 16 |
           clamp8((298 * c - 100 * u - 208 * v + 128) >> 8) << 8 |
           clamp8((298 * c + 516 * u + 128) >> 8);
}

static uint32_t expand5(uint32_t v)
{
    return v << 3 | v >> 2;
}

static uint32_t rgb565_to_argb(uint16_t p)
{
    uint32_t g = (p >> 5) & 0x3F;

    return 0xFF000000 | expand5(p >> 11) << 16 | (g << 2 | g >> 4) << 8 |
           expand5(p & 0x1F);
}

/* bytes a line of w pixels of format fmt takes; 0 for one not modelled */
static uint32_t nvt_lcd210_line_bytes(uint32_t fmt, uint32_t w)
{
    switch (fmt) {
    case 0 ... 3:
        return DIV_ROUND_UP(w << fmt, 8);
    case 4:
    case 7:
        return w * 2;
    case 8:                         /* UYVY: four bytes a pixel pair */
        return DIV_ROUND_UP(w, 2) * 4;
    case 9:                         /* YUV420: the Y plane's line */
        return w;
    case 5:
    case 6:
        return w * 4;
    default:
        return 0;
    }
}

/*
 * Line sy of image n (w pixels, fmt) as ARGB, alpha 0 transparent.
 * ext: the RGB555 variant ([25+2n:24+2n]).
 */
static void nvt_lcd210_fetch(NvtLcd210State *s, int n, uint32_t fmt,
                             uint32_t ext, uint32_t w, uint32_t h,
                             uint32_t sy, uint8_t *tmp, uint32_t *out)
{
    uint32_t bytes = nvt_lcd210_line_bytes(fmt, w), x;
    hwaddr a = lbase(s, LCD_FB_BASE(n)) + (hwaddr)sy * bytes;

    address_space_read(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED,
                       tmp, bytes);
    if (fmt == 9) {                 /* planar 4:2:0: Y, then Cb, then Cr */
        hwaddr y0 = lbase(s, LCD_FB_BASE(n));
        hwaddr cb = lbase(s, LCD_FB_BASE(n) + 4), cr = lbase(s,
                                                   LCD_FB_BASE(n) + 8);
        uint32_t cw = DIV_ROUND_UP(w, 2);

        cb = cb ? cb : y0 + (hwaddr)w * h;
        cr = cr ? cr : cb + (hwaddr)cw * DIV_ROUND_UP(h, 2);
        address_space_read(&address_space_memory, cb + (sy / 2) * cw,
                           MEMTXATTRS_UNSPECIFIED, tmp + w, cw);
        address_space_read(&address_space_memory, cr + (sy / 2) * cw,
                           MEMTXATTRS_UNSPECIFIED, tmp + w + cw, cw);
        for (x = 0; x < w; x++) {
            out[x] = yuv2rgb(tmp[x], tmp[w + x / 2], tmp[w + cw + x / 2]);
        }
        return;
    }
    for (x = 0; x < w; x++) {
        switch (fmt) {
        case 0 ... 3: {             /* palette indexes, the low bits first */
            uint32_t bits = 1u << fmt, per = 8 / bits;
            uint32_t i = (tmp[x / per] >> (x % per * bits)) &
                         ((1u << bits) - 1);
            uint32_t word = *lreg(s, LCD_PALETTE + (i >> 1) * 4);

            out[x] = i ? rgb565_to_argb(i & 1 ? word >> 16 : word & 0xFFFF)
                       : 0;
            break;
        }
        case 4:
            out[x] = rgb565_to_argb(lduw_le_p(tmp + x * 2));
            break;
        case 5:
            out[x] = 0xFF000000 | ldl_le_p(tmp + x * 4);
            break;
        case 6: {
            uint32_t p = ldl_le_p(tmp + x * 4);

            out[x] = p >> 24 ? 0xFF000000 | p : 0;
            break;
        }
        case 7: {
            uint16_t p = lduw_le_p(tmp + x * 2);

            if (ext == 2) {         /* RGB444 */
                out[x] = 0xFF000000 | ((p >> 8) & 0xF) * 0x110000 |
                         ((p >> 4) & 0xF) * 0x1100 | (p & 0xF) * 0x11;
            } else if (ext == 1 && !(p & 0x8000)) {
                out[x] = 0;         /* ARGB1555, alpha clear */
            } else {
                out[x] = 0xFF000000 | expand5((p >> 10) & 0x1F) << 16 |
                         expand5((p >> 5) & 0x1F) << 8 | expand5(p & 0x1F);
            }
            break;
        }
        case 8: {                   /* UYVY: Cb Y0 Cr Y1 */
            uint8_t *p = tmp + (x & ~1) * 2;

            out[x] = yuv2rgb(p[1 + (x & 1) * 2], p[0], p[2]);
            break;
        }
        }
    }
}

/*
 * image n onto the desk, at its place, over what the lower ones drew;
 * whole: the image at the desk's size, alone (POP)
 */
static void nvt_lcd210_draw_image(NvtLcd210State *s, int n, uint32_t *desk,
                                  uint32_t dw, uint32_t dh, bool whole)
{
    uint32_t feat = *lreg(s, LCD_FEATURE);
    uint32_t fmts = *lreg(s, LCD_IMG_FMT);
    uint32_t fmt = (fmts >> (4 * n)) & 0xF;
    uint32_t ext = (fmts >> (24 + 2 * n)) & 3;
    uint32_t px = 0, py = 0, w = dw, h = dh, x, y;
    uint32_t key = whole ? 0 : *lreg(s, LCD_COLOR_KEY);
    uint32_t key2 = n == 2 && !whole ? *lreg(s, LCD_COLOR_KEY2) : 0;
    bool blended = n && !whole && ((feat >> FEAT_BLEND_SHIFT) & 3) >= n;
    /* sub picture n's weight, PIP_BLEND [8n-1:8n-8]; image 0 has none */
    uint32_t a = blended ? (*lreg(s, LCD_PIP_BLEND) >> (8 * (n - 1))) & 0xFF
                         : 255;
    g_autofree uint8_t *tmp = NULL;
    g_autofree uint32_t *line = NULL;

    if (!lbase(s, LCD_FB_BASE(n))) {
        return;
    }
    if (!n && (feat & FEAT_YUV)) {
        fmt = feat & FEAT_YUV420 ? 9 : 8;
    } else if (!n && !fmt) {
        static const uint8_t bpp_fmt[8] = { 0, 1, 2, 3, 4, 5, 15, 15 };

        fmt = bpp_fmt[*lreg(s, LCD_PANEL_PARAM) & 7];
    }
    if (!nvt_lcd210_line_bytes(fmt, 1)) {
        qemu_log_mask(LOG_UNIMP, "nvt-lcd210: image %d format %u\n", n, fmt);
        return;
    }
    if (n && !whole) {
        uint32_t pos = *lreg(s, LCD_PIP_POS(n));
        uint32_t dim = *lreg(s, LCD_PIP_DIM(n));

        px = (pos >> 16) & 0x7FF;
        py = pos & 0x7FF;
        w = (dim >> 16) & 0x7FF;
        h = dim & 0x7FF;
    }
    if (!w || !h) {
        return;
    }
    tmp = g_malloc(w * 4 + 4);
    line = g_malloc(w * 4);
    for (y = 0; y < h && py + y < dh; y++) {
        uint32_t *d = desk + (size_t)(py + y) * dw;

        nvt_lcd210_fetch(s, n, fmt, ext, w, h, y, tmp, line);
        for (x = 0; x < w && px + x < dw; x++) {
            uint32_t p = line[x], q = d[px + x];
            int c;

            if (!p) {
                continue;
            }
            if (n && (((key & (1u << 24)) && !((p ^ key) & 0xFFFFFF)) ||
                      ((key2 & (1u << 24)) && !((p ^ key2) & 0xFFFFFF)))) {
                continue;           /* the colour keys */
            }
            if (blended) {
                uint32_t r = 0xFF000000;

                for (c = 0; c < 24; c += 8) {
                    r |= ((((p >> c) & 0xFF) * a +
                           ((q >> c) & 0xFF) * (255 - a) + 127) / 255) << c;
                }
                p = r;
            }
            d[px + x] = p;
        }
    }
}

static void nvt_lcd210_fill(uint32_t *dst, uint32_t w, uint32_t h,
                            uint32_t stride, uint32_t rgb)
{
    uint32_t x, y;

    for (y = 0; y < h; y++) {
        uint32_t *d = (uint32_t *)((uint8_t *)dst + y * stride);

        for (x = 0; x < w; x++) {
            d[x] = 0xFF000000 | rgb;
        }
    }
}

/* the pattern generator's eight colour bars, full intensity */
static const uint32_t nvt_lcd210_bars[8] = {
    0xFFFFFF, 0xFFFF00, 0x00FFFF, 0x00FF00,
    0xFF00FF, 0xFF0000, 0x0000FF, 0x000000,
};

/* the images shown, lowest priority first (equal: by number), on desk */
static void nvt_lcd210_compose(NvtLcd210State *s, uint32_t *desk,
                               uint32_t dw, uint32_t dh)
{
    uint32_t feat = *lreg(s, LCD_FEATURE);
    uint32_t pip = (feat >> FEAT_PIP_SHIFT) & 3, pri = *lreg(s, LCD_PIP_PRI);
    int order[LCD_IMAGES], n, i, lvl;

    for (n = 0, lvl = 0; lvl < 4; lvl++) {
        for (i = 0; i <= MIN(pip, 2u); i++) {
            if (((pri >> (2 * i)) & 3) == lvl) {
                order[n++] = i;
            }
        }
    }
    for (i = 0; i < n; i++) {
        nvt_lcd210_draw_image(s, order[i], desk, dw, dh, false);
    }
}

/* POP (INFERRED): images 0..3, each at half size in a quarter */
static void nvt_lcd210_pop(NvtLcd210State *s, uint32_t dw, uint32_t dh)
{
    g_autofree uint32_t *img = g_new(uint32_t, (size_t)dw * dh);
    uint32_t x, y;
    int n;

    for (n = 0; n < 4; n++) {
        uint32_t ox = (n & 1) * (dw / 2), oy = (n >> 1) * (dh / 2);

        memset(img, 0, (size_t)dw * dh * 4);
        nvt_lcd210_draw_image(s, n, img, dw, dh, true);
        for (y = 0; y < dh / 2; y++) {
            for (x = 0; x < dw / 2; x++) {
                s->desk[(size_t)(oy + y) * dw + ox + x] =
                    img[(size_t)(2 * y) * dw + 2 * x];
            }
        }
    }
}

/*
 * The scaler (INFERRED): the images make a HIN x VIN picture, scaled
 * (nearest pixel) to HOUT x VOUT at the desk's top left. false: not set up
 */
static bool nvt_lcd210_scaled(NvtLcd210State *s, uint32_t dw, uint32_t dh)
{
    uint32_t iw = *lreg(s, LCD_SCALER_HIN) & 0xFFF;
    uint32_t ih = *lreg(s, LCD_SCALER_VIN) & 0xFFF;
    uint32_t ow = MIN(*lreg(s, LCD_SCALER_HOUT) & 0x1FFF, dw);
    uint32_t oh = MIN(*lreg(s, LCD_SCALER_VOUT) & 0x1FFF, dh);
    g_autofree uint32_t *img = NULL;
    uint32_t x, y;

    if (!iw || !ih || !ow || !oh) {
        return false;
    }
    img = g_new0(uint32_t, (size_t)iw * ih);
    nvt_lcd210_compose(s, img, iw, ih);
    for (y = 0; y < oh; y++) {
        for (x = 0; x < ow; x++) {
            s->desk[(size_t)y * dw + x] =
                img[(size_t)(y * ih / oh) * iw + x * iw / ow];
        }
    }
    return true;
}

static int signmag(uint32_t v, uint32_t mag_mask, uint32_t sign)
{
    return v & sign ? -(int)(v & mag_mask) : (int)(v & mag_mask);
}

/*
 * Colour management in YCbCr (APPROXIMATE arithmetic, the header), then
 * on the RGB output the gamma tables
 */
static void nvt_lcd210_colour(NvtLcd210State *s, uint32_t *desk,
                              uint32_t dw, uint32_t dh, bool rgb)
{
    uint32_t m0 = *lreg(s, LCD_COLOR_MP(0)), m1 = *lreg(s, LCD_COLOR_MP(1));
    uint32_t m3 = *lreg(s, LCD_COLOR_MP(3));
    int bright = signmag(m0, 0x7F, 0x80), sat = (m0 >> 8) & 0x3F;
    int hcos = signmag(m1 >> 8, 0x3F, 0x40), hsin = signmag(m1, 0x3F, 0x40);
    /* bit 12 set: a positive offset, subtracted */
    int slope = (m3 >> 16) & 0x1F, off = -signmag(m3, 0xFFF, 0x1000);
    bool cm = bright || sat != 32 || hcos != 32 || hsin || slope != 4 || off;
    bool gamma = false;
    uint8_t lut[3][256];
    size_t i, n = (size_t)dw * dh;
    int c, k;

    if (rgb) {
        for (c = 0; c < 3; c++) {
            for (k = 0; k < 256; k++) {
                lut[c][k] = *lreg(s, LCD_GAMMA(c) + (k & ~3)) >> (8 * (k & 3));
                gamma |= lut[c][k] != k;
            }
        }
    }
    if (!cm && !gamma) {
        return;
    }
    for (i = 0; i < n; i++) {
        uint32_t p = desk[i];

        if (cm) {
            int y = 16 + ((66 * ((p >> 16) & 0xFF) + 129 * ((p >> 8) & 0xFF) +
                           25 * (p & 0xFF) + 128) >> 8);
            int u = ((-38 * (int)((p >> 16) & 0xFF) -
                      74 * (int)((p >> 8) & 0xFF) +
                      112 * (int)(p & 0xFF) + 128) >> 8);
            int v = ((112 * (int)((p >> 16) & 0xFF) -
                      94 * (int)((p >> 8) & 0xFF) -
                      18 * (int)(p & 0xFF) + 128) >> 8);
            int u2, v2;

            y += bright;
            u = u * sat / 32;
            v = v * sat / 32;
            u2 = (u * hcos + v * hsin) / 32;
            v2 = (v * hcos - u * hsin) / 32;
            y = (y * slope - off) / 4;
            p = yuv2rgb(clamp8(y), clamp8(u2 + 128), clamp8(v2 + 128));
        }
        if (gamma) {
            p = (uint32_t)lut[0][(p >> 16) & 0xFF] << 16 |
                (uint32_t)lut[1][(p >> 8) & 0xFF] << 8 | lut[2][p & 0xFF];
        }
        desk[i] = 0xFF000000 | p;
    }
}

/* the hardware cursor over the desk */
static void nvt_lcd210_cursor(NvtLcd210State *s, uint32_t *desk,
                              uint32_t dw, uint32_t dh)
{
    uint32_t pos = *lreg(s, LCD_CURSOR_POS);
    uint32_t x0 = (pos >> 16) & 0xFFF, y0 = pos & 0xFFF, x, y;
    bool big = pos & (1u << 29);
    uint32_t cw = big ? 32 : 12, ch = big ? 32 : 16;

    if (!(*lreg(s, LCD_FEATURE) & FEAT_CURSOR)) {
        return;
    }
    for (y = 0; y < ch && y0 + y < dh; y++) {
        for (x = 0; x < cw && x0 + x < dw; x++) {
            hwaddr w;
            uint32_t k, c;

            if (big) {
                w = LCD_CURSOR_DATA + (y >= 16 ? 0x80 : 0) +
                    (x >= 16 ? 0x40 : 0) + 4 * (y & 15);
            } else {
                w = LCD_CURSOR_DATA + 4 * y;
            }
            k = (*lreg(s, w) >> (30 - 2 * (x & 15))) & 3;
            if (!k) {
                continue;
            }
            c = *lreg(s, LCD_CURSOR_COL(k));
            desk[(size_t)(y0 + y) * dw + x0 + x] =
                yuv2rgb((c >> 16) & 0xFF, (c >> 8) & 0xFF, c & 0xFF);
        }
    }
}

/* what the screen shows */
static void nvt_lcd210_scanout(NvtLcd210State *s, uint32_t *dst,
                               uint32_t w, uint32_t h, uint32_t stride)
{
    uint32_t feat = *lreg(s, LCD_FEATURE);
    uint32_t dw = ((*lreg(s, LCD_HTIMING) & 0xFF) + 1) * 16;
    uint32_t dh = (*lreg(s, LCD_VTIMING0) & 0xFFF) + 1;
    uint32_t cw, ch, x, y;

    nvt_lcd210_fill(dst, w, h, stride, 0);
    if (!(feat & FEAT_EN)) {
        return;
    }
    if (nvt_lcd210_tv(s)) {
        uint32_t lines = (*lreg(s, LCD_CCIR_RES) >> 12) & 0xFFF;

        if (!s->tve || !nvt_tve100_cvbs_on(s->tve)) {
            return;
        }
        if (lines && lines != nvt_tve100_total(s->tve)) {
            if (!s->warned_std) {
                qemu_log_mask(LOG_GUEST_ERROR, "nvt-lcd210: %u-line BT.656 "
                              "frames, the TV encoder is set for %u: no "
                              "picture\n", lines, nvt_tve100_total(s->tve));
                s->warned_std = true;
            }
            return;
        }
        s->warned_std = false;
        if (s->tve->regs[TVE_OUTPUT / 4] & TVE_OUT_BLUE) {
            nvt_lcd210_fill(dst, w, h, stride, 0x0000FF);
            return;
        }
        if (s->tve->regs[TVE_OUTPUT / 4] & TVE_OUT_BLACK) {
            return;
        }
        if ((s->tve->regs[TVE_TEST / 4] & 3) == 2) {
            uint32_t v = (s->tve->regs[TVE_DAC_VAL / 4] & 0x3FF) >> 2;

            nvt_lcd210_fill(dst, w, h, stride, v * 0x010101);
            return;
        }
    } else if (!(feat & FEAT_ON) ||
               (s->tve && !nvt_tve100_vga_from_lcd210(s->tve))) {
        return;
    }
    cw = MIN(w, dw);
    ch = MIN(h, dh);
    if (feat & FEAT_PATGEN) {
        for (y = 0; y < ch; y++) {
            uint32_t *d = (uint32_t *)((uint8_t *)dst + y * stride);

            for (x = 0; x < cw; x++) {
                d[x] = 0xFF000000 | nvt_lcd210_bars[x * 8 / cw];
            }
        }
        return;
    }
    if (dw != s->desk_w || dh != s->desk_h) {
        g_free(s->desk);
        s->desk = g_new(uint32_t, (size_t)dw * dh);
        s->desk_w = dw;
        s->desk_h = dh;
    }
    memset(s->desk, 0, (size_t)dw * dh * 4);
    if (feat & FEAT_POP) {
        nvt_lcd210_pop(s, dw, dh);
    } else if ((feat & FEAT_SCALER) && nvt_lcd210_scaled(s, dw, dh)) {
        /* drawn and scaled */
    } else {
        nvt_lcd210_compose(s, s->desk, dw, dh);
    }
    nvt_lcd210_colour(s, s->desk, dw, dh, !nvt_lcd210_tv(s));
    nvt_lcd210_cursor(s, s->desk, dw, dh);
    for (y = 0; y < ch; y++) {
        uint32_t *d = (uint32_t *)((uint8_t *)dst + y * stride);

        for (x = 0; x < cw; x++) {
            d[x] = 0xFF000000 | s->desk[(size_t)y * dw + x];
        }
    }
}

static void nvt_lcd210_gfx_update(void *opaque)
{
    NvtLcd210State *s = opaque;
    DisplaySurface *surface;
    uint32_t w = s->width, h = s->height;

    if (nvt_lcd210_tv(s) || !(*lreg(s, LCD_FEATURE) & FEAT_EN)) {
        /* the TV's picture; off: the TV encoder's standard too */
        w = LCD_TV_W;
        h = s->tve ? nvt_tve100_lines(s->tve) : 576;
    } else {
        w = ((*lreg(s, LCD_HTIMING) & 0xFF) + 1) * 16;
        h = (*lreg(s, LCD_VTIMING0) & 0xFFF) + 1;
        if (w > LCD_MAX_W || h > LCD_MAX_H) {
            w = LCD_TV_W;
            h = 576;
        }
    }
    if (w != s->width || h != s->height) {
        s->width = w;
        s->height = h;
        qemu_console_resize(s->con, w, h);
    }
    surface = qemu_console_surface(s->con);
    nvt_lcd210_scanout(s, (uint32_t *)surface_data(surface), w, h,
                       surface_stride(surface));
    dpy_gfx_update_full(s->con);
}

static const GraphicHwOps nvt_lcd210_gfx_ops = {
    .gfx_update = nvt_lcd210_gfx_update,
};

static uint64_t nvt_lcd210_read(void *opaque, hwaddr offset, unsigned size)
{
    NvtLcd210State *s = opaque;

    if (offset == LCD_INT_CLEAR) {
        return 0;
    }
    return *lreg(s, offset);
}

static void nvt_lcd210_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size)
{
    NvtLcd210State *s = opaque;
    uint32_t val = value;

    if (s->trace) {
        qemu_log_mask(LOG_UNIMP, "nvt-lcd210: 0x%04x <- 0x%08x\n",
                      (unsigned)offset, val);
    }
    switch (offset) {
    case LCD_INT_STATUS:
        return;                             /* read-only */
    case LCD_INT_CLEAR:
        *lreg(s, LCD_INT_STATUS) &= ~val;
        nvt_lcd210_update_irq(s);
        return;
    }
    if (offset == LCD_FEATURE && (val & FEAT_EN) &&
        !(*lreg(s, LCD_FEATURE) & FEAT_EN)) {
        *lreg(s, offset) = val;
        nvt_lcd210_latch(s);                /* starting: the bases now */
        return;
    }
    *lreg(s, offset) = val;
    if (offset == LCD_INT_MASK) {
        nvt_lcd210_update_irq(s);
    }
    if (offset >= LCD_BASES && offset < LCD_BASES + 4 * LCD_NBASES &&
        !(*lreg(s, LCD_FEATURE) & FEAT_EN)) {
        nvt_lcd210_latch(s);                /* off: taken at once */
    }
}

static const MemoryRegionOps nvt_lcd210_ops = {
    .read = nvt_lcd210_read,
    .write = nvt_lcd210_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void nvt_lcd210_reset(DeviceState *dev)
{
    NvtLcd210State *s = NVT_LCD210(dev);
    int c, k;

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->base, 0, sizeof(s->base));
    /* colour management unchanged, gamma identity */
    *lreg(s, LCD_COLOR_MP(0)) = 0x2000;
    *lreg(s, LCD_COLOR_MP(1)) = 0x2000;
    *lreg(s, LCD_COLOR_MP(2)) = 0x422008;
    *lreg(s, LCD_COLOR_MP(3)) = 0x40000;
    for (c = 0; c < 3; c++) {
        for (k = 0; k < 256; k += 4) {
            *lreg(s, LCD_GAMMA(c) + k) = k | (k + 1) << 8 | (k + 2) << 16 |
                                         (uint32_t)(k + 3) << 24;
        }
    }
    s->warned_std = false;
    qemu_irq_lower(s->irq);
}

static void nvt_lcd210_realize(DeviceState *dev, Error **errp)
{
    NvtLcd210State *s = NVT_LCD210(dev);

    s->width = LCD_TV_W;
    s->height = 480;
    s->con = graphic_console_init(dev, 0, &nvt_lcd210_gfx_ops, s);
    qemu_console_resize(s->con, s->width, s->height);
    s->vsync = timer_new_ns(QEMU_CLOCK_VIRTUAL, nvt_lcd210_vsync, s);
    timer_mod(s->vsync, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              nvt_lcd210_period(s));
}

static void nvt_lcd210_finalize(Object *obj)
{
    NvtLcd210State *s = NVT_LCD210(obj);

    g_free(s->desk);
}

static void nvt_lcd210_init(Object *obj)
{
    NvtLcd210State *s = NVT_LCD210(obj);

    memory_region_init_io(&s->iomem, obj, &nvt_lcd210_ops, s,
                          TYPE_NVT_LCD210, LCD_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const Property nvt_lcd210_properties[] = {
    DEFINE_PROP_BOOL("trace", NvtLcd210State, trace, false),
    DEFINE_PROP_LINK("tve", NvtLcd210State, tve, TYPE_NVT_TVE100,
                     NvtTve100State *),
};

/*
 * The frame bases taken, when they differ from the registers (a base
 * written since the last frame start); a stream without it (version 1)
 * takes the registers' values.
 */
static bool nvt_lcd210_base_needed(void *opaque)
{
    NvtLcd210State *s = opaque;

    return memcmp(s->base, lreg(s, LCD_BASES), sizeof(s->base)) != 0;
}

static int nvt_lcd210_pre_load(void *opaque)
{
    NvtLcd210State *s = opaque;

    s->base_loaded = false;
    return 0;
}

static int nvt_lcd210_post_load(void *opaque, int version_id)
{
    NvtLcd210State *s = opaque;

    if (!s->base_loaded) {
        nvt_lcd210_latch(s);
    }
    return 0;
}

static int nvt_lcd210_base_post_load(void *opaque, int version_id)
{
    ((NvtLcd210State *)opaque)->base_loaded = true;
    return 0;
}

static const VMStateDescription vmstate_nvt_lcd210_base = {
    .name = TYPE_NVT_LCD210 "/base",
    .version_id = 1,
    .minimum_version_id = 1,
    .needed = nvt_lcd210_base_needed,
    .post_load = nvt_lcd210_base_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(base, NvtLcd210State, LCD_NBASES),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_nvt_lcd210 = {
    .name = TYPE_NVT_LCD210,
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_load = nvt_lcd210_pre_load,
    .post_load = nvt_lcd210_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, NvtLcd210State, LCD_SIZE / 4),
        VMSTATE_TIMER_PTR(vsync, NvtLcd210State),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_nvt_lcd210_base,
        NULL
    }
};

static void nvt_lcd210_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = nvt_lcd210_realize;
    device_class_set_legacy_reset(dc, nvt_lcd210_reset);
    device_class_set_props(dc, nvt_lcd210_properties);
    dc->vmsd = &vmstate_nvt_lcd210;
}

static const TypeInfo nvt_lcd210_types[] = {
    {
        .name           = TYPE_NVT_TVE100,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(NvtTve100State),
        .instance_init  = nvt_tve100_init,
        .class_init     = nvt_tve100_class_init,
    }, {
        .name           = TYPE_NVT_LCD210,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(NvtLcd210State),
        .instance_init  = nvt_lcd210_init,
        .instance_finalize = nvt_lcd210_finalize,
        .class_init     = nvt_lcd210_class_init,
    },
};

DEFINE_TYPES(nvt_lcd210_types)
