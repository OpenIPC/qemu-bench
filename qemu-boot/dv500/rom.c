/*
 * SPDX-License-Identifier: GPL-2.0-or-later
 * Small UART and SPI NAND ROM for qemu-bench. Only the development, no-TEE
 * configuration is modelled. No OTP programming or ECC simulation.
 */
#include <stdint.h>
#include <stddef.h>

#define REG(a) (*(volatile uint32_t *)(uintptr_t)(a))
#define DR REG(0x11040000)
#define FR REG(0x11040018)
#define OK 0xa5
#define FAIL 0x5a
#define DATA_CHANNEL REG(0x1102031c)
#define BOOT_SEL_UART 0x69a5b478
#define BOOT_SEL_FLASH 0x96a54b78
#define SPI_BASE 0x0f000000
/* Hi3519DV500 data sheet 5.3.4. The board's boot partition can be smaller. */
#define BOOT_WINDOW 0x100000
#define GSL 0x04021a00
#define GSL_ENTRY (GSL + 0x1400)
#define TIMER_BASE (*(volatile uint64_t *)0x04021000)
#define LPDS_DIGEST 0x11120110

void put_char(unsigned uart, uint8_t c)
{
    (void)uart;
    while (FR & (1 << 5)) {
    }
    DR = c;
}

int has_char(void)
{
    return !(FR & (1 << 4));
}

int get_char(void)
{
    while (!has_char()) {
    }
    return DR & 255;
}

void put_string(const char *s)
{
    while (*s) {
        put_char(0, *s++);
    }
}

__attribute__((noreturn)) void unsupported(void)
{
    put_string("\r\nDV500 ROM: unsupported request\r\n");
    for (;;) {
        __asm__ volatile ("wfi");
    }
}

static uint16_t update(uint16_t crc, unsigned byte)
{
    crc ^= byte << 8;
    for (unsigned i = 0; i < 8; ++i) {
        crc = (crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0);
    }
    return crc;
}

static int frame(unsigned tag, uint8_t seq, uint8_t *dst, unsigned len)
{
    uint16_t crc = 0;
    unsigned c, i;

    do {
        c = get_char();
    } while (c != tag);
    crc = update(crc, c);
    for (i = 0; i < len + 2; ++i) {
        c = get_char();
        crc = update(crc, c);
        if (i < 2) {
            if (c != (i == 0 ? seq : (seq ^ 255))) {
                return 0;
            }
        } else {
            dst[i - 2] = c;
        }
    }
    c = get_char() << 8;
    return (c | get_char()) == crc;
}

static uint32_t be32(const uint8_t *b)
{
    return ((uint32_t)b[0] << 24) | (b[1] << 16) | (b[2] << 8) | b[3];
}

int receive(uint8_t *dest, size_t *count, unsigned limit)
{
    uint8_t head[9], seq = 1;
    unsigned left, chunk;
    uint32_t address = (uintptr_t)dest == GSL ? GSL : 0x41000000;

    if (!frame(0xfe, 0, head, sizeof(head)) || head[0] != 1 ||
        be32(head + 5) != address) {
        return FAIL;
    }
    left = be32(head + 1);
    if (!left || left > limit) {
        return FAIL;
    }
    *count = left;
    put_char(0, 0xaa);
    while (left) {
        chunk = left > 1024 ? 1024 : left;
        if (!frame(0xda, seq, dest, chunk)) {
            return FAIL;
        }
        dest += chunk;
        left -= chunk;
        ++seq;
        put_char(0, 0xaa);
    }
    if (!frame(0xed, seq, NULL, 0)) {
        return FAIL;
    }
    put_char(0, 0xaa);
    return OK;
}

void boot(void)
{
    static const uint8_t hello[] = {
        0xef, 0xbe, 0xad, 0xde, 0x12, 0, 0xf0, 0x0f, 0, 0xc2, 1, 0, 8, 1, 0, 9
    };
    uint16_t crc = 0;
    size_t count;
    REG(0x1104002c) = 0x70; /* PL011, FIFO, 8N1 */
    REG(0x11040030) = 0x301;

    if (DATA_CHANNEL == BOOT_SEL_FLASH) {
        /* Only the first stage is loaded by the ROM. GSL itself fetches
         * DDR parameters and U-Boot from the same FMC boot window. */
        uint32_t size = REG(SPI_BASE + 0x1224);
        if (!size || size > 0x04040000 - GSL_ENTRY || (size & 3) ||
            REG(SPI_BASE + 0x1200) != 0x4bb4d22d) {
            unsupported();
        }
        put_string("spi nand\r\n");
        for (size_t n = 0; n < 0x1400 + size; n += 4) {
            REG(GSL + n) = REG(SPI_BASE + n);
        }
    } else {
        for (size_t i = 0; i < sizeof(hello); ++i) {
            crc = update(crc, hello[i]);
        }
        for (;;) {
            size_t i;
            for (i = 0; i < sizeof(hello) && get_char() == hello[i]; ++i) {
            }
            if (i == sizeof(hello) && get_char() == (crc & 255) &&
                get_char() == (crc >> 8)) {
                break;
            }
        }
        put_string("uart ddr\r\n");
        if (receive((uint8_t *)GSL, &count, 0x04040000 - GSL) != OK ||
            count <= GSL_ENTRY - GSL || REG(GSL + 0x1200) != 0x4bb4d22d) {
            unsupported();
        }
        DATA_CHANNEL = BOOT_SEL_UART;
    }
    __asm__ volatile("dsb sy; ic iallu; dsb sy; isb" ::: "memory");
    ((void (*)(void))GSL_ENTRY)();
    unsupported();
}

int copy_s(uint8_t *dest, size_t capacity, const uint8_t *src, size_t count)
{
    if (count > capacity) {
        return -1;
    }
    for (size_t i = 0; i < count; ++i) {
        dest[i] = src[i];
    }
    return 0;
}

int fill_s(uint8_t *dest, size_t capacity, uint8_t byte, size_t count)
{
    if (count > capacity) {
        return -1;
    }
    for (size_t i = 0; i < count; ++i) {
        dest[i] = byte;
    }
    return 0;
}

int fill_checked(uint8_t *dest, size_t capacity, uint8_t byte, size_t count)
{
    return fill_s(dest, capacity, byte, count) ? FAIL : OK;
}

int copy_checked(uint8_t *d, size_t cap, const uint8_t *s, size_t n)
{
    return copy_s(d, cap, s, n) ? FAIL : OK;
}

int cmp_checked(const uint8_t *a, const uint8_t *b, size_t len)
{
    for (size_t i = 0; i < len; ++i) {
        if (a[i] != b[i]) {
            return FAIL;
        }
    }
    return OK;
}

int copy_dma(uint8_t **dest, const uint8_t **src, unsigned len)
{
    uintptr_t offset = (uintptr_t)*src - SPI_BASE;
    if (offset < 0x01000000 &&
        (offset >= BOOT_WINDOW || len > BOOT_WINDOW - offset)) {
        put_string("FMC boot window exceeded\r\n");
        return FAIL;
    }
    return copy_checked(*dest, len, *src, len);
}

static uint64_t ticks(void)
{
    uint64_t t;
    __asm__ volatile ("mrs %0, cntpct_el0" : "=r"(t));
    return t;
}

static uint64_t frequency(void)
{
    uint64_t f;
    __asm__ volatile ("mrs %0, cntfrq_el0" : "=r"(f));
    return f;
}

void timer_start(void)
{
    TIMER_BASE = ticks();
}

uint64_t timer_elapsed(void)
{
    return (ticks() - TIMER_BASE) * 3000000 / frequency();
}

void delay_us(unsigned us)
{
    uint64_t start = ticks();
    uint64_t delta = us * frequency() / 1000000;
    while (ticks() - start < delta) {
    }
}

void delay_ms(unsigned ms)
{
    delay_us(1000 * ms);
}

int random_word(uint32_t *out)
{
    *out = ticks(); /* simulation only */
    return OK;
}

int otp_word(unsigned off, uint32_t *out)
{
    if (off >= 0x1000 || (off & 3)) {
        return FAIL;
    }
    *out = REG(0x101e0000 + off);
    return OK;
}

int otp_byte(unsigned off, uint8_t *out)
{
    uint32_t v;
    if (otp_word(off & ~3U, &v) != OK) {
        return FAIL;
    }
    *out = v >> (8 * (off & 3));
    return OK;
}

/* Model only the LPDS retention checksum requested during cold boot. */
int hash_init(uint32_t *handle)
{
    *handle = 1;
    return OK;
}

int hash_update(unsigned handle, const uint8_t **src, unsigned len)
{
    if (handle != 1 || (uintptr_t)*src != 0x11120030 || len != 224) {
        unsupported();
    }
    REG(0x10000) = 1; /* qemu-bench ROM service, SHA256 of retention words */
    return OK;
}

int hash_final(unsigned handle, uint8_t *out, unsigned *length)
{
    if (handle != 1 || *length != 32 || (uintptr_t)out != LPDS_DIGEST) {
        unsupported();
    }
    for (int i = 0; i < 32; i += 4) {
        REG(LPDS_DIGEST + i) = REG(0x10004 + i);
    }
    return OK;
}

int idle_service(void)
{
    return OK;
}
