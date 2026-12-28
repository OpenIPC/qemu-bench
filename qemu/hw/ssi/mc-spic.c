/*
 * Molchip SPI flash controller (SPIC), at 0x1F000000 on FY01 and FY10P
 *
 * One controller for both flash types: the kernel binds "mc,spi-nor"
 * (drivers/mtd/spi-nor/mc-sfc.c) or "mc, spi-nand-controller"
 * (drivers/mtd/nand/mc_spic.c) to the same registers.
 *
 *   0x000-0x0FC  a DesignWare SSI's registers; the drivers use the
 *                interrupt ones, whose bit 5 is "command done"
 *   0x100 CMD_MODE  bit 0 write, 1 read, 4:3 data (1 data, 2 data +
 *                spare), 9:8 bus width, 10 DMA
 *   0x104 bit 0 starts the command
 *   0x108 CMD_SET0  2:0 address bytes, dummy ones included, 13:8 spare
 *                bytes - 1, 27:16 data bytes - 1
 *   0x10C / 0x110   the opcode, then up to five address bytes
 *   0xF00 spare buffer, 0x1000 data buffer (4 KiB)
 *
 * A command runs at once.  With DMA set, the controller raises its Rx
 * request once the buffer is full, or its Tx request to have it filled
 * before the command goes out ("dma-rx" / "dma-tx").
 *
 * The NOR is an m25p80 on the "ssi" bus.  Every read opcode goes out as a
 * plain READ (or READ4): the bus here has neither lanes nor dummy clocks.
 * The NAND is part of this model, its image without OOB.
 *
 * The controller's ECC (CMD_MODE bit 2) covers each KiB of data and the
 * CMD_SET2 31:24 bytes of its spare before the code, which starts at
 * CMD_SET2 23:16.  The code here is a checksum of the same 14 bytes, not the
 * hardware's BCH: a page read with another layout than it was written with,
 * or written without ECC, is uncorrectable, as on the chip, and so is an
 * erased one; a flipped bit is not corrected.  The image's pages get the
 * code at start, in the layout the mask ROM reads.
 *
 * With nand-planes=2, the odd blocks' pages are in the second plane's cache,
 * which bit 12 of the column selects.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "qemu/crc32c.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/qdev-properties-system.h"
#include "hw/ssi/ssi.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "system/block-backend.h"
#include "qom/object.h"

#define TYPE_MC_SPIC "mc-spic"
OBJECT_DECLARE_SIMPLE_TYPE(McSpicState, MC_SPIC)

#define NFC_SIZE            0x4000
#define NFC_NREGS           (0x120 / 4)
#define NFC_SPARE_BASE      0xF00
#define NFC_SPARE_SIZE      0x100
#define NFC_DATA_BASE       0x1000
#define NFC_DATA_SIZE       0x1000
#define NFC_SPARE_STRIDE    0x40

#define R_SR                (0x28 / 4)
#define R_IMR               (0x2C / 4)
#define R_ISR               (0x30 / 4)
#define R_RISR              (0x34 / 4)
#define R_ICR               (0x48 / 4)
#define R_CMD_MODE          (0x100 / 4)
#define R_ACCESS_START      (0x104 / 4)
#define R_CMD_SET0          (0x108 / 4)
#define R_CMD_SET1          (0x10C / 4)
#define R_CMD_SET2          (0x110 / 4)
#define R_ECC_INFO          (0x114 / 4)

#define SR_TFNF             (1u << 1)
#define SR_TFE              (1u << 2)
#define INT_CMD_DONE        (1u << 5)
#define MODE_WRITE          (1u << 0)
#define MODE_ECC            (1u << 2)
#define MODE_DMA            (1u << 10)
#define MODE_TYPE(m)        (((m) >> 3) & 3)
#define TYPE_DATA_ONLY      1
#define TYPE_DATA_SPARE     2

#define NAND_PAGE           2048
#define NAND_OOB            64
#define NAND_BLOCK_PAGES    64
#define NAND_STEP           1024
#define NAND_STEP_OOB       32
#define NAND_ECC_BYTES      14
#define NAND_ECC_POS        18
#define NAND_RAW            (NAND_PAGE + NAND_OOB)

#define FEAT_LOCK           0xA0
#define FEAT_CFG            0xB0
#define FEAT_STATUS         0xC0
#define CFG_ECC             (1u << 4)
#define LOCK_BP             0x78
#define ST_WEL              (1u << 1)
#define ST_E_FAIL           (1u << 2)
#define ST_P_FAIL           (1u << 3)

struct McSpicState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq dma_rx, dma_tx;
    SSIBus *ssi;
    qemu_irq cs;
    bool nor;
    BlockBackend *blk;
    uint32_t id;
    uint32_t pages;
    uint32_t planes;

    uint32_t regs[NFC_NREGS];
    uint8_t data[NFC_DATA_SIZE];
    uint8_t spare[NFC_SPARE_SIZE];
    uint8_t cache[NAND_RAW];
    uint8_t plane;
    uint8_t lock, cfg, status;
    bool addr4;
    uint8_t *main;
    uint8_t *oob;
    uint32_t oob_size;
};

static uint8_t nand_plane(McSpicState *s, uint32_t page)
{
    return s->planes > 1 ? page / NAND_BLOCK_PAGES & 1 : 0;
}

/* Of one KiB and its spare, the code that belongs at oob + pos */
static void nfc_code(const uint8_t *data, const uint8_t *oob, uint32_t info,
                     uint8_t *code)
{
    uint32_t a = crc32c(0xffffffff, data, NAND_STEP);
    uint32_t b;

    a = crc32c(a, oob, info);
    for (int i = 0; i < NAND_ECC_BYTES; i++) {
        b = crc32c(a, (uint8_t[]) { i, info }, 2);
        code[i] = b;
    }
}

static void nfc_ecc(McSpicState *s, uint32_t spare, bool write)
{
    uint32_t set2 = s->regs[R_CMD_SET2];
    uint32_t pos = (set2 >> 16) & 0xFF, info = set2 >> 24;
    uint8_t code[NAND_ECC_BYTES];

    if (pos + NAND_ECC_BYTES > spare || info > pos) {
        qemu_log_mask(LOG_GUEST_ERROR, "mc-spic: ECC at %u of %u spare bytes, "
                      "%u covered\n", pos, spare, info);
        s->regs[R_ECC_INFO] = write ? 0 : 0xA;
        return;
    }
    for (int i = 0; i < NAND_PAGE / NAND_STEP; i++) {
        uint8_t *oob = s->spare + i * NFC_SPARE_STRIDE;

        nfc_code(s->data + i * NAND_STEP, oob, info, code);
        if (write) {
            memcpy(oob + pos, code, sizeof(code));
        } else if (memcmp(oob + pos, code, sizeof(code))) {
            s->regs[R_ECC_INFO] |= 2 << 2 * i;
        }
    }
}

static void nand_read_page(McSpicState *s, uint32_t page)
{
    page %= s->pages;
    s->plane = nand_plane(s, page);
    if (s->main) {
        memcpy(s->cache, s->main + (size_t)page * NAND_PAGE, NAND_PAGE);
    } else if (blk_pread(s->blk, (int64_t)page * NAND_PAGE, NAND_PAGE,
                         s->cache, 0) < 0) {
        qemu_log_mask(LOG_GUEST_ERROR, "mc-spic: read page %u failed\n",
                      page);
        memset(s->cache, 0xFF, NAND_PAGE);
    }
    memcpy(s->cache + NAND_PAGE, s->oob + page * NAND_OOB, NAND_OOB);
}

static bool nand_store(McSpicState *s, uint32_t page, const uint8_t *buf)
{
    if (s->main) {
        memcpy(s->main + (size_t)page * NAND_PAGE, buf, NAND_PAGE);
        return true;
    }
    return blk_pwrite(s->blk, (int64_t)page * NAND_PAGE, NAND_PAGE, buf,
                      0) >= 0;
}

static bool nand_writable(McSpicState *s, uint8_t fail)
{
    if (!(s->status & ST_WEL) || (s->lock & LOCK_BP)) {
        s->status |= fail;
        return false;
    }
    return true;
}

static void nand_program(McSpicState *s, uint32_t page)
{
    uint8_t new[NAND_RAW];

    s->status &= ~ST_P_FAIL;
    if (s->plane != nand_plane(s, page % s->pages)) {
        qemu_log_mask(LOG_GUEST_ERROR, "mc-spic: page %u programmed from the "
                      "other plane's cache\n", page);
        memset(s->cache, 0xFF, NAND_RAW);
    }
    if (nand_writable(s, ST_P_FAIL)) {
        page %= s->pages;
        memcpy(new, s->cache, NAND_RAW);
        nand_read_page(s, page);
        for (int i = 0; i < NAND_RAW; i++) {
            new[i] &= s->cache[i];
        }
        memcpy(s->oob + page * NAND_OOB, new + NAND_PAGE, NAND_OOB);
        if (!nand_store(s, page, new)) {
            s->status |= ST_P_FAIL;
        }
    }
    s->status &= ~ST_WEL;
}

static void nand_erase(McSpicState *s, uint32_t page)
{
    uint8_t ff[NAND_PAGE];

    s->status &= ~ST_E_FAIL;
    if (nand_writable(s, ST_E_FAIL)) {
        page = QEMU_ALIGN_DOWN(page % s->pages, NAND_BLOCK_PAGES);
        memset(ff, 0xFF, sizeof(ff));
        memset(s->oob + page * NAND_OOB, 0xFF, NAND_BLOCK_PAGES * NAND_OOB);
        for (int i = 0; i < NAND_BLOCK_PAGES; i++) {
            if (!nand_store(s, page + i, ff)) {
                s->status |= ST_E_FAIL;
            }
        }
    }
    s->status &= ~ST_WEL;
}

static uint8_t *nand_feature(McSpicState *s, uint8_t reg)
{
    switch (reg) {
    case FEAT_LOCK:
        return &s->lock;
    case FEAT_CFG:
        return &s->cfg;
    case FEAT_STATUS:
        return &s->status;
    default:
        return NULL;
    }
}

static void nfc_xfer(McSpicState *s, uint32_t col, uint32_t len,
                     uint32_t spare, bool spares, bool write)
{
    uint32_t main = MIN(len, NAND_RAW - MIN(col, NAND_RAW));

    main = MIN(main, NFC_DATA_SIZE);
    if (write) {
        memcpy(s->cache + col, s->data, main);
    } else {
        memset(s->data, 0xFF, MIN(len, NFC_DATA_SIZE));
        memcpy(s->data, s->cache + col, main);
    }
    if (!spares) {
        return;
    }
    for (int i = 0; i < NAND_PAGE / 1024; i++) {
        uint32_t off = i * spare;
        uint32_t n = MIN(spare, NAND_OOB - MIN(off, NAND_OOB));

        n = MIN(n, NFC_SPARE_STRIDE);
        if (write) {
            memcpy(s->cache + NAND_PAGE + off,
                   s->spare + i * NFC_SPARE_STRIDE, n);
        } else {
            memcpy(s->spare + i * NFC_SPARE_STRIDE,
                   s->cache + NAND_PAGE + off, n);
        }
    }
}

static void nor_start(McSpicState *s)
{
    uint32_t mode = s->regs[R_CMD_MODE], set0 = s->regs[R_CMD_SET0];
    uint32_t set1 = s->regs[R_CMD_SET1], set2 = s->regs[R_CMD_SET2];
    uint8_t a[5] = { set1 >> 8, set1 >> 16, set1 >> 24, set2, set2 >> 8 };
    uint8_t op = set1;
    uint32_t len = MODE_TYPE(mode) ? ((set0 >> 16) & 0xFFF) + 1 : 0;
    uint32_t naddr = MIN(set0 & 7, ARRAY_SIZE(a));

    switch (op) {
    case 0x0B: case 0x3B: case 0x6B: case 0xBB: case 0xEB:
        op = 0x03;
        /* the rest are dummies; after EN4B the fourth is an address byte */
        naddr = MIN(naddr, s->addr4 ? 4 : 3);
        break;
    case 0x0C: case 0x3C: case 0x6C: case 0xBC: case 0xEC:
        op = 0x13;
        naddr = MIN(naddr, 4);
        break;
    case 0xB7:
        s->addr4 = true;
        break;
    case 0xE9: case 0x99:
        s->addr4 = false;
        break;
    }
    qemu_set_irq(s->cs, 0);
    ssi_transfer(s->ssi, op);
    for (int i = 0; i < naddr; i++) {
        ssi_transfer(s->ssi, a[i]);
    }
    for (int i = 0; i < len; i++) {
        if (mode & MODE_WRITE) {
            ssi_transfer(s->ssi, s->data[i]);
        } else {
            s->data[i] = ssi_transfer(s->ssi, 0);
        }
    }
    qemu_set_irq(s->cs, 1);
}

static void nand_start(McSpicState *s)
{
    uint32_t mode = s->regs[R_CMD_MODE], set0 = s->regs[R_CMD_SET0];
    uint32_t set1 = s->regs[R_CMD_SET1], set2 = s->regs[R_CMD_SET2];
    uint8_t a[5] = { set1 >> 8, set1 >> 16, set1 >> 24, set2, set2 >> 8 };
    uint32_t row = a[0] << 16 | a[1] << 8 | a[2];
    uint32_t col = (a[0] << 8 | a[1]) & 0xFFF;
    uint32_t len = 0, spare = 0;
    uint8_t plane = a[0] >> 4 & 1;
    bool spares = MODE_TYPE(mode) == TYPE_DATA_SPARE;
    bool ecc = spares && (mode & MODE_ECC);
    uint8_t *feat;

    if (MODE_TYPE(mode)) {
        len = ((set0 >> 16) & 0xFFF) + 1;
    }
    if (spares) {
        spare = ((set0 >> 8) & 0x3F) + 1;
    }
    s->regs[R_ECC_INFO] = 0;

    switch (set1 & 0xFF) {
    case 0x9F:
        memset(s->data, 0, MIN(MAX(len, 4), NFC_DATA_SIZE));
        for (int i = 0; i < 3; i++) {
            s->data[i] = s->id >> (16 - 8 * i);
        }
        break;
    case 0x0F:
        feat = nand_feature(s, a[0]);
        memset(s->data, feat ? *feat : 0, MIN(MAX(len, 1), NFC_DATA_SIZE));
        break;
    case 0x1F:
        feat = nand_feature(s, a[0]);
        if (feat && feat != &s->status) {
            *feat = s->data[0];
        }
        break;
    case 0xFF:
        s->status = 0;
        break;
    case 0x06:
        s->status |= ST_WEL;
        break;
    case 0x04:
        s->status &= ~ST_WEL;
        break;
    case 0x13:
        nand_read_page(s, row);
        break;
    case 0x03: case 0x0B: case 0x3B: case 0x6B: case 0xBB: case 0xEB:
        nfc_xfer(s, col, len, spare, spares, false);
        if (s->planes > 1 && plane != s->plane) {
            qemu_log_mask(LOG_GUEST_ERROR, "mc-spic: read from the other "
                          "plane's cache\n");
            memset(s->data, 0xFF, sizeof(s->data));
            memset(s->spare, 0xFF, sizeof(s->spare));
        }
        if (ecc) {
            nfc_ecc(s, spare, false);
        }
        break;
    case 0x02: case 0x32:
        memset(s->cache, 0xFF, NAND_RAW);
        s->plane = s->planes > 1 ? plane : 0;
        if (ecc) {
            nfc_ecc(s, spare, true);
        }
        if (ecc && (s->cfg & CFG_ECC)) {
            qemu_log_mask(LOG_GUEST_ERROR, "mc-spic: the chip's ECC is on as "
                          "well, and writes over the controller's\n");
            memset(s->spare, 0, sizeof(s->spare));
        }
        nfc_xfer(s, col, len, spare, spares, true);
        break;
    case 0x84: case 0x34: case 0xC4:
        nfc_xfer(s, col, len, spare, spares, true);
        break;
    case 0x10:
        nand_program(s, row);
        break;
    case 0xD8:
        nand_erase(s, row);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "mc-spic: command 0x%02x\n", set1 & 0xFF);
        break;
    }
}

static void spic_start(McSpicState *s)
{
    uint32_t mode = s->regs[R_CMD_MODE];
    bool dma = (mode & MODE_DMA) && MODE_TYPE(mode);

    if (dma && (mode & MODE_WRITE)) {
        qemu_irq_pulse(s->dma_tx);
    }
    if (s->nor) {
        nor_start(s);
    } else {
        nand_start(s);
    }
    if (dma && !(mode & MODE_WRITE)) {
        qemu_irq_pulse(s->dma_rx);
    }
    s->regs[R_RISR] |= INT_CMD_DONE;
}

static void nfc_update_irq(McSpicState *s)
{
    qemu_set_irq(s->irq, !!(s->regs[R_RISR] & s->regs[R_IMR]));
}

static uint8_t *nfc_window(McSpicState *s, hwaddr off, unsigned size)
{
    if (off >= NFC_SPARE_BASE && off + size <= NFC_DATA_BASE) {
        return s->spare + off - NFC_SPARE_BASE;
    }
    if (off >= NFC_DATA_BASE && off + size <= NFC_DATA_BASE + NFC_DATA_SIZE) {
        return s->data + off - NFC_DATA_BASE;
    }
    return NULL;
}

static uint64_t mc_spic_read(void *opaque, hwaddr off, unsigned size)
{
    McSpicState *s = opaque;
    uint8_t *p = nfc_window(s, off, size);
    uint32_t val;

    if (p) {
        return ldn_le_p(p, size);
    }
    if (off >= NFC_NREGS * 4) {
        return 0;
    }
    switch (off / 4) {
    case R_SR:
        val = SR_TFNF | SR_TFE;
        break;
    case R_ISR:
        val = s->regs[R_RISR];
        break;
    case R_ICR:
        val = s->regs[R_RISR];
        s->regs[R_RISR] = 0;
        nfc_update_irq(s);
        break;
    default:
        val = s->regs[off / 4];
        break;
    }
    return extract32(val, (off & 3) * 8, size * 8);
}

static void mc_spic_write(void *opaque, hwaddr off, uint64_t val,
                             unsigned size)
{
    McSpicState *s = opaque;
    uint8_t *p = nfc_window(s, off, size);

    if (p) {
        stn_le_p(p, size, val);
        return;
    }
    if (off >= NFC_NREGS * 4 || size != 4) {
        return;
    }
    switch (off / 4) {
    case R_SR: case R_ISR: case R_RISR: case R_ICR: case R_ECC_INFO:
        return;
    case R_ACCESS_START:
        if (val & 1) {
            spic_start(s);
        }
        break;
    default:
        s->regs[off / 4] = val;
        break;
    }
    nfc_update_irq(s);
}

static const MemoryRegionOps mc_spic_ops = {
    .read = mc_spic_read,
    .write = mc_spic_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void mc_spic_reset(DeviceState *dev)
{
    McSpicState *s = MC_SPIC(dev);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->data, 0, sizeof(s->data));
    memset(s->spare, 0xFF, sizeof(s->spare));
    memset(s->cache, 0xFF, sizeof(s->cache));
    s->lock = 0x7C;
    s->cfg = 0x18;
    s->status = 0;
    s->addr4 = false;
    qemu_set_irq(s->cs, 1);
}

/* An image has no OOB: its pages get what a programmer writes there */
static void nand_image_ecc(McSpicState *s)
{
    g_autofree uint8_t *block = g_malloc(NAND_BLOCK_PAGES * NAND_PAGE);

    for (uint32_t p = 0; p < s->pages; p++) {
        uint8_t *data = block + p % NAND_BLOCK_PAGES * NAND_PAGE;
        uint8_t *oob = s->oob + p * NAND_OOB;

        if (!(p % NAND_BLOCK_PAGES) &&
            blk_pread(s->blk, (int64_t)p * NAND_PAGE,
                      NAND_BLOCK_PAGES * NAND_PAGE, block, 0) < 0) {
            return;
        }
        if (data[0] == 0xFF && !memcmp(data, data + 1, NAND_PAGE - 1)) {
            continue;
        }
        for (int i = 0; i < NAND_PAGE / NAND_STEP; i++) {
            nfc_code(data + i * NAND_STEP, oob + i * NAND_STEP_OOB,
                     NAND_ECC_POS, oob + i * NAND_STEP_OOB + NAND_ECC_POS);
        }
    }
}

static void mc_spic_realize(DeviceState *dev, Error **errp)
{
    McSpicState *s = MC_SPIC(dev);
    int64_t size = 128 * MiB;

    if (s->nor) {
        if (s->blk) {
            error_setg(errp, "mc-spic: a NOR image goes on the ssi bus");
        }
        return;
    }
    if (s->blk) {
        uint64_t perm = BLK_PERM_CONSISTENT_READ |
                        (blk_supports_write_perm(s->blk) ? BLK_PERM_WRITE : 0);

        if (blk_set_perm(s->blk, perm, BLK_PERM_ALL, errp) < 0) {
            return;
        }
        size = blk_getlength(s->blk);
        if (size <= 0 || size % (NAND_PAGE * NAND_BLOCK_PAGES)) {
            error_setg(errp, "mc-spic: the image must be whole 128 KiB "
                       "blocks, without OOB");
            return;
        }
    }
    s->pages = size / NAND_PAGE;
    s->oob_size = s->pages * NAND_OOB;
    s->oob = g_malloc(s->oob_size);
    memset(s->oob, 0xFF, s->oob_size);
    if (!s->blk) {
        s->main = g_malloc(size);
        memset(s->main, 0xFF, size);
        return;
    }
    nand_image_ecc(s);
}

static void mc_spic_init(Object *obj)
{
    McSpicState *s = MC_SPIC(obj);

    memory_region_init_io(&s->iomem, obj, &mc_spic_ops, s, TYPE_MC_SPIC,
                          NFC_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    /* the DMA controller reads the data buffer from within a command */
    s->iomem.disable_reentrancy_guard = true;
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    s->ssi = ssi_create_bus(DEVICE(obj), "ssi");
    qdev_init_gpio_out_named(DEVICE(obj), &s->cs, SSI_GPIO_CS, 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->dma_rx, "dma-rx", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->dma_tx, "dma-tx", 1);
}

static const VMStateDescription vmstate_mc_spic = {
    .name = TYPE_MC_SPIC,
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, McSpicState, NFC_NREGS),
        VMSTATE_UINT8_ARRAY(data, McSpicState, NFC_DATA_SIZE),
        VMSTATE_UINT8_ARRAY(spare, McSpicState, NFC_SPARE_SIZE),
        VMSTATE_UINT8_ARRAY(cache, McSpicState, NAND_RAW),
        VMSTATE_UINT8(plane, McSpicState),
        VMSTATE_UINT8(lock, McSpicState),
        VMSTATE_UINT8(cfg, McSpicState),
        VMSTATE_UINT8(status, McSpicState),
        VMSTATE_BOOL(addr4, McSpicState),
        VMSTATE_VBUFFER_UINT32(oob, McSpicState, 1, NULL, oob_size),
        VMSTATE_END_OF_LIST()
    }
};

static const Property mc_spic_props[] = {
    DEFINE_PROP_BOOL("nor", McSpicState, nor, false),
    DEFINE_PROP_DRIVE("drive", McSpicState, blk),
    DEFINE_PROP_UINT32("nand-id", McSpicState, id, 0xEFAA21),
    DEFINE_PROP_UINT32("nand-planes", McSpicState, planes, 1),
};

static void mc_spic_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = mc_spic_realize;
    dc->vmsd = &vmstate_mc_spic;
    device_class_set_legacy_reset(dc, mc_spic_reset);
    device_class_set_props(dc, mc_spic_props);
}

static const TypeInfo mc_spic_info = {
    .name          = TYPE_MC_SPIC,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(McSpicState),
    .instance_init = mc_spic_init,
    .class_init    = mc_spic_class_init,
};

static void mc_spic_register_types(void)
{
    type_register_static(&mc_spic_info);
}

type_init(mc_spic_register_types)
