/*
 * AT24C04 / AT24C08 / AT24C16 serial EEPROMs: one chip that answers on
 * two, four or eight consecutive I2C addresses, the byte address bits
 * above 7 travelling in the device address (QEMU's at24c-eeprom is one
 * address with its own counter, which these parts are not: their
 * sequential reads run across the 256-byte blocks, as Xiongmai's
 * XmE2prom reads its whole 1 KiB in one transfer).  QOM type "at24c08";
 * "size" (default 1024) picks the part, "page" the write page (16).
 *
 *   write:  START, dev | block, word address, data... (inside one page,
 *           wrapping in it), STOP
 *   read:   [dummy write to set the address,] START, dev | block | 1,
 *           data... (the address counter runs over the whole chip)
 *
 * The contents are "file" (the part's size; writes are not saved back), or
 * with "xm-licence" a synthetic block of the layout Xiongmai's libXMcrypto
 * checks on its boards' AT24C08 (below): its integrity checks pass and it
 * unpacks to 128 bytes of placeholder text.  No real owner's data.
 * Otherwise the part is erased (0xFF).
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/i2c/i2c.h"
#include "hw/qdev-properties.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "crypto/hash.h"

#define TYPE_AT24C_BLOCKS "at24c08"
OBJECT_DECLARE_SIMPLE_TYPE(At24cBlocksState, AT24C_BLOCKS)

#define AT24C_MAX   2048

struct At24cBlocksState {
    I2CSlave parent_obj;

    uint32_t size, page;
    char *file;
    bool xm_licence;

    uint8_t mem[AT24C_MAX];
    uint8_t block;              /* the address the transfer matched */
    uint16_t cur;
    bool addr_phase;
};

/* CRC-32, zlib's crc32(0, p, n) (libXMcrypto's xmcrc32) */
static uint32_t at24c_crc32(const uint8_t *p, uint32_t n)
{
    uint32_t crc = 0xFFFFFFFF;
    int b;

    while (n--) {
        crc ^= *p++;
        for (b = 0; b < 8; b++) {
            crc = crc & 1 ? (crc >> 1) ^ 0xEDB88320 : crc >> 1;
        }
    }
    return ~crc;
}

/*
 * The licence block's layout, as libXMcrypto's CryptoDecryptFlashData()
 * checks and unpacks it (positions in the 1 KiB):
 *
 *   - 0..1         d2 d4, the EEPROM driver's probe signature
 *   - four 64-byte blocks at 24, 312, 600, 888; the first 32 bytes of
 *     each are the 128 bytes of "flash data" handed back (bytes 0..5 less
 *     1, 3, 5, 7, 9, 11), the rest filler
 *   - after each block 8 check bytes: the first 8 bytes of its MD5 (blocks
 *     0 and 3) or its CRC-32 little endian (1 and 2), computed with the
 *     block's byte 63 / 62 / 61 / 60 less one
 *   - 128 bytes after blocks 0..2 (and 118 after block 3, its first 8
 *     bytes only) their bytes as ~(b ^ 0x5A), bytes 87 / 374 / 661 less one
 *   - bytes 28..33 trade places with 889, 891, .. 899 before any of that
 *     is checked
 *   - 1020..1023 the CRC-32 of 0..1019, little endian
 *
 * Everything else is filler.  The data here is synthetic: no real board's
 * hardware ID, MAC or licence.
 */
#define XM_FLASH_DATA \
    "OpenIPC qemu-bench synthetic XM licence block: no real board's data."

static void at24c_md5_8(const uint8_t *p, uint8_t *out)
{
    g_autofree uint8_t *md5 = NULL;
    size_t len = 0;

    qcrypto_hash_bytes(QCRYPTO_HASH_ALGO_MD5, p, 64, &md5, &len,
                       &error_abort);
    memcpy(out, md5, 8);
}

static void at24c_xm_licence(uint8_t *buf, uint32_t size)
{
    static const uint8_t bias[6] = { 1, 3, 5, 7, 9, 11 };
    uint8_t data[128] = { 0 }, blk[64], t;
    uint32_t x = 0x4F504950;    /* any non-zero seed */
    uint32_t n, i, base;

    for (n = 0; n < size; n++) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        buf[n] = x >> 24;
    }
    buf[0] = 0xD2;
    buf[1] = 0xD4;
    if (size < 1024) {
        return;
    }
    memcpy(data, XM_FLASH_DATA, MIN(sizeof(XM_FLASH_DATA), sizeof(data)));
    for (i = 0; i < 4; i++) {
        base = (9 * i + 1) * 32 - 8;
        memcpy(buf + base, data + 32 * i, 32);
        if (i == 0) {
            for (n = 0; n < 6; n++) {
                buf[base + n] += bias[n];
            }
        }
        memcpy(blk, buf + base, 64);
        blk[63 - i]--;
        if (i == 0 || i == 3) {
            at24c_md5_8(blk, buf + base + 64);
        } else {
            stl_le_p(buf + base + 64, at24c_crc32(blk, 64));
        }
        for (n = 0; n < (i < 3 ? 64 : 8); n++) {
            uint8_t b = buf[base + n] - (i < 3 && n == 63 - i);

            buf[base + (i < 3 ? 128 : 118) + n] = ~(b ^ 0x5A);
        }
    }
    for (n = 0; n < 6; n++) {
        t = buf[28 + n];
        buf[28 + n] = buf[889 + 2 * n];
        buf[889 + 2 * n] = t;
    }
    stl_le_p(buf + 1020, at24c_crc32(buf, 1020));
}

static bool at24c_blocks_match(I2CSlave *i2c, uint8_t address, bool broadcast,
                               I2CNodeList *current_devs)
{
    At24cBlocksState *s = AT24C_BLOCKS(i2c);
    uint8_t base = i2c->address;

    if (broadcast || (address >= base && address < base + s->size / 256)) {
        I2CNode *node = g_new(struct I2CNode, 1);

        if (!broadcast) {
            s->block = address - base;
        }
        node->elt = i2c;
        QLIST_INSERT_HEAD(current_devs, node, next);
        return true;
    }
    return false;
}

static int at24c_blocks_event(I2CSlave *i2c, enum i2c_event event)
{
    At24cBlocksState *s = AT24C_BLOCKS(i2c);

    if (event == I2C_START_SEND) {
        s->addr_phase = true;
    }
    return 0;
}

static uint8_t at24c_blocks_recv(I2CSlave *i2c)
{
    At24cBlocksState *s = AT24C_BLOCKS(i2c);
    uint8_t v = s->mem[s->cur];

    s->cur = (s->cur + 1) % s->size;
    return v;
}

static int at24c_blocks_send(I2CSlave *i2c, uint8_t data)
{
    At24cBlocksState *s = AT24C_BLOCKS(i2c);

    if (s->addr_phase) {
        s->cur = (s->block << 8 | data) % s->size;
        s->addr_phase = false;
        return 0;
    }
    s->mem[s->cur] = data;
    s->cur = (s->cur & ~(s->page - 1)) | ((s->cur + 1) & (s->page - 1));
    return 0;
}

static void at24c_blocks_realize(DeviceState *dev, Error **errp)
{
    At24cBlocksState *s = AT24C_BLOCKS(dev);

    if (s->size < 512 || s->size > AT24C_MAX || !is_power_of_2(s->size) ||
        !s->page || !is_power_of_2(s->page) || s->page > 256) {
        error_setg(errp, "at24c08: size 512, 1024 or 2048, page a power "
                   "of two up to 256");
        return;
    }
    memset(s->mem, 0xFF, sizeof(s->mem));
    if (s->file) {
        g_autofree char *data = NULL;
        gsize len;

        if (!g_file_get_contents(s->file, &data, &len, NULL) ||
            len != s->size) {
            error_setg(errp, "at24c08: %s: not a %u-byte image", s->file,
                       s->size);
            return;
        }
        memcpy(s->mem, data, s->size);
    } else if (s->xm_licence) {
        at24c_xm_licence(s->mem, s->size);
    }
}

static const Property at24c_blocks_properties[] = {
    DEFINE_PROP_UINT32("size", At24cBlocksState, size, 1024),
    DEFINE_PROP_UINT32("page", At24cBlocksState, page, 16),
    DEFINE_PROP_STRING("file", At24cBlocksState, file),
    DEFINE_PROP_BOOL("xm-licence", At24cBlocksState, xm_licence, false),
};

static const VMStateDescription at24c_blocks_vmstate = {
    .name = TYPE_AT24C_BLOCKS,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, At24cBlocksState),
        VMSTATE_UINT8_ARRAY(mem, At24cBlocksState, AT24C_MAX),
        VMSTATE_UINT8(block, At24cBlocksState),
        VMSTATE_UINT16(cur, At24cBlocksState),
        VMSTATE_BOOL(addr_phase, At24cBlocksState),
        VMSTATE_END_OF_LIST()
    }
};

static void at24c_blocks_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);

    k->event = at24c_blocks_event;
    k->recv = at24c_blocks_recv;
    k->send = at24c_blocks_send;
    k->match_and_add = at24c_blocks_match;
    dc->realize = at24c_blocks_realize;
    dc->vmsd = &at24c_blocks_vmstate;
    dc->desc = "AT24C04/08/16 EEPROM (block-select addressing)";
    device_class_set_props(dc, at24c_blocks_properties);
}

static const TypeInfo at24c_blocks_info = {
    .name = TYPE_AT24C_BLOCKS,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(At24cBlocksState),
    .class_init = at24c_blocks_class_init,
};

static void at24c_blocks_register_types(void)
{
    type_register_static(&at24c_blocks_info);
}

type_init(at24c_blocks_register_types)
