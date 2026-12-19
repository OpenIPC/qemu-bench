#ifndef HW_BLOCK_SPINAND_ONFI_H
#define HW_BLOCK_SPINAND_ONFI_H

#include "qemu/bswap.h"

/*
 * The ONFI parameter page SPI NANDs that have one keep in OTP page 1
 * (W25N, Micron MT29F): this geometry, one LUN, one plane, three copies
 * in buf (768 bytes).
 */
static inline void spinand_onfi_page(uint8_t *buf, uint32_t page,
                                     uint16_t oob, uint32_t ppb,
                                     uint32_t blocks, uint8_t mfr)
{
    uint8_t p[256] = { 'O', 'N', 'F', 'I', 0x02, 0x00 };
    uint16_t crc = 0x4F4E;
    const uint8_t *q = p;
    int len = 254;

    memcpy(&p[32], "QEMU        ", 12);
    memcpy(&p[44], "SPI NAND            ", 20);
    p[64] = mfr;
    stl_le_p(&p[80], page);
    stw_le_p(&p[84], oob);
    stl_le_p(&p[92], ppb);
    stl_le_p(&p[96], blocks);
    p[100] = 1;
    p[101] = 0x23;
    p[102] = 1;
    while (len--) {
        crc ^= *q++ << 8;
        for (int i = 0; i < 8; i++) {
            crc = (crc << 1) ^ (crc & 0x8000 ? 0x8005 : 0);
        }
    }
    stw_le_p(&p[254], crc);
    for (int i = 0; i < 3; i++) {
        memcpy(buf + i * 256, p, 256);
    }
}

#endif
