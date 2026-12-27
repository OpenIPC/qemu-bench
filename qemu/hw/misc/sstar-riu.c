/*
 * SigmaStar / MStar RIU (register interface unit) catch-all.
 *
 * Every SigmaStar block sits behind the RIU at 0x1F000000: banks of 128
 * 16-bit registers, each register on a 4-byte stride, so register r of
 * bank b is at 0x1F000000 + b * 0x200 + r * 4.  The vendor code names
 * banks by their RIU number (PM banks 0x0000-0x0FFF, the rest from
 * 0x1000 at 0x1F200000: "BASE_REG_CHIPTOP_PA ... 0x101E00" is bank
 * 0x101E).  A register's high byte is at +1 (INREG8(reg + 1)).
 *
 * This device is the storage behind every bank no model claims, mapped
 * under them: firmware read-modify-writes clock gates, pad muxes and PLL
 * words and expects to read its own writes back.  On top of that it
 * answers the few status bits the IPL, U-Boot and the kernel poll on
 * otherwise unmodelled banks -- PLL locks, MIU (DDR controller)
 * initialisation done, the chip ID -- each with the vendor source that
 * waits on it.  The machine maps the modelled blocks over it.
 *
 * LOG_UNIMP reports the first access to each bank no model claims, and
 * a "hot poll": one register read 64k times in a row, which is firmware
 * waiting on hardware that is not modelled.  The "trace" property, a
 * comma-separated list of bank numbers (-global sstar-riu.trace=0x1246),
 * logs every access to those banks.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/atomic.h"
#include "qemu/guest-random.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/cutils.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "hw/qdev-properties.h"
#include "hw/misc/sstar-riu.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "system/runstate.h"

#define RIU_NREGS           (SSTAR_RIU_SIZE / 4)
#define RIU_NBANKS          (SSTAR_RIU_SIZE / 0x200)

/* bank 0x0E PM_SLEEP: reg 0x2E is the software reset key (reset.S) */
#define BANK_PMSLEEP        0x000E
#define PMSLEEP_SWRST       0x2E

static inline uint32_t riu_bank(hwaddr off)
{
    return off >> 9;
}

static inline uint32_t riu_reg(hwaddr off)
{
    return (off >> 2) & 0x7F;
}

uint16_t sstar_riu_get(SstarRiuState *s, uint32_t bank, uint32_t reg)
{
    return s->regs[(bank << 7) | (reg & 0x7F)];
}

static uint16_t sstar_riu_status(SstarRiuState *s, uint32_t bank,
                                 uint32_t reg, uint16_t v);

uint16_t sstar_riu_read16(SstarRiuState *s, uint32_t bank, uint32_t reg)
{
    return sstar_riu_status(s, bank, reg, sstar_riu_get(s, bank, reg));
}

void sstar_riu_set(SstarRiuState *s, uint32_t bank, uint32_t reg,
                   uint16_t val)
{
    s->regs[(bank << 7) | (reg & 0x7F)] = val;
}

/* The registers of bank 0x000F that are pads on infinity6b0 */
static bool sstar_i6b0_pm_pad(uint32_t reg)
{
    switch (reg) {
    case 0x00 ... 0x04:     /* gpio 62-66: PM_GPIO0-4 */
    case 0x07 ... 0x09:     /* 67-69 */
    case 0x14:              /* 61 */
    case 0x18 ... 0x1B:     /* 70-73 */
    case 0x44 ... 0x45:     /* 74, 75 */
    case 0x47:              /* 60 */
    case 0x4A ... 0x4B:     /* 76, 77 */
        return true;
    default:
        return false;
    }
}

/*
 * What reads differently from what was written: status bits the boot
 * chain spins on and read-only straps, on banks no model claims.  The
 * MIU and l3bridge answers are the ones Daniel Palmer found the SSD202D
 * boot chain blocking on (github.com/fifteenhex/qemu mstar-clean,
 * docs/system/arm/mstarv7/ddr.rst); DRAM here needs no training.
 */
static uint16_t sstar_riu_status(SstarRiuState *s, uint32_t bank,
                                 uint32_t reg, uint16_t v)
{
    /*
     * Input pads: firmware writes these registers, the level stays.  A pad
     * in a GPIO bank (Iford's SD card detect) is not then read back as
     * the GPIO rule below would.
     */
    for (int p = 0; p < ARRAY_SIZE(s->pad_addr); p++) {
        if (s->pad_addr[p] &&
            s->pad_addr[p] == SSTAR_RIU_ADDR(bank, reg)) {
            return (v & ~s->pad_mask[p]) | s->pad_level[p];
        }
    }
    /* ALBANY0 where infinity6e and infinity6c put it */
    if (s->phy_bank && bank == s->phy_bank) {
        bank = 0x0031;
    }
    switch (bank) {
    case 0x1012:            /* MIU digital */
        if (reg == 0x00) {
            v |= 0x8000;    /* CNTRL0: DRAM init done */
        } else if (reg == 0x70) {
            v |= 0x8000;    /* BIST control: done, no error */
        }
        break;
    case 0x1032:            /* CPU PLL: reg 0x5D bit 0 = LPF glide done */
        /*
         * The cpufreq driver moves the ARM PLL by its low-pass filter:
         * the target into regs 0x50-0x55, then it waits for this bit.
         */
        if (reg == 0x5D) {
            v |= 0x0001;
        }
        break;
    case 0x1022:            /* l3bridge: reg 0x10 bit 12 = flush done */
        if (reg == 0x10) {
            v |= 0x1000;
        }
        break;
    case 0x1421:            /* UTMI0-2 PHYs (ehci-mstar-chip.h) */
    case 0x1425:
    case 0x1429:
        /*
         * reg 0x1E: analog calibration.  ehci-mstar.c sets CA_START (bit
         * 0), spins on CA_END (bit 1), and takes a result in [15:4] of
         * all zeroes or all ones for a failed calibration.
         */
        if (reg == 0x1E) {
            v |= 0x0002;
            if ((v & 0xFFF0) == 0 || (v & 0xFFF0) == 0xFFF0) {
                v = (v & 0x000F) | 0x0600;
            }
        }
        break;
    case 0x1518:            /* ALBANY0 on Iford (DTS emac0's third reg) */
        if (!s->iford) {
            break;
        }
        /* fall through */
    case 0x0031:            /* ALBANY0: the EMAC's internal PHY, sstar-emac */
        switch (reg) {
        case 0x00:          /* BMCR: reset and AN restart self-clear */
            v &= ~0x8200;
            break;
        case 0x01:          /* BMSR: 10/100 half/full, AN done, link up */
            v = 0x786D;
            break;
        case 0x02:          /* PHY ID, as the kernel's Albany ops fake it */
            v = 0x1111;
            break;
        case 0x03:
            v = 0x2222;
            break;
        case 0x05:          /* ANLPAR: partner 100/10 full and half */
            v = 0x45E1;
            break;
        }
        break;
    case 0x1121:
        /*
         * Ifado: the IPL's SMF stub (the secure-world shim it enters
         * before IPL_CUST) sets reg 0x37 bit 2, spins until reg 0x38
         * reads 3, then trades bit 2 for bit 1.  What the block is the
         * stub does not say; the answer is all it needs.
         */
        if (s->smf_ack && reg == 0x38 && (s->regs[(bank << 7) | 0x37] & 4)) {
            v = 3;
        }
        break;
    case 0x1402:
    case 0x1410:
        /*
         * infinity3 FCIE (SD host) soft reset, reg 0x3F: bit 0 is the reset
         * (active low) and [3:1] the MIU, MIE and MCU reset states, which
         * follow it inverted.  Hal_SDMMC_Reset waits for them, and so does
         * the IPL ("[HSD] IP Reset Switch", its table at IPL 0x7670 names
         * FCIE1 and FCIE2).
         */
        if ((s->infinity3 || s->fcie_ack) && reg == 0x3F) {
            v = (v & ~0x000E) | ((v & 1) ? 0 : 0x000E);
        }
        break;
    case 0x1210:
    case 0x1211:
    case 0x1212:
        /* infinity3 HVSP0-2: reg 0x41 bit 8, filter SRAM load busy */
        if (s->infinity3 && reg == 0x41) {
            v &= ~0x0100;
        }
        break;
    case 0x0042:
    case 0x1413:
        /* Iford FCIE, SDIO and SD: as infinity3 below, the same registers */
        if ((s->iford || s->fcie_ack) && reg == 0x3F) {
            v = (v & ~0x001E) | ((v & 1) ? 0 : 0x001E);
        }
        break;
    case 0x1013:
        /* infinity6e MMU: its reset's init done, Mercury6's at bit 6 */
        if (s->i6e_mmu && reg == 0x50 && (v & 0x10)) {
            v |= s->m6_mmu ? 0x0040 : 0x0080;
        }
        break;
    case 0x1659:
        /*
         * Iford's and infinity6c's MIU MMU: reg 0 bit 4 resets it, and
         * [13:12] (Iford) or bit 9 (infinity6c) say its RAMs are up
         */
        if (s->miu_mmu && reg == 0x00 && (v & 0x0010)) {
            v |= s->iford ? 0x3000 : 0x0200;
        }
        break;
    case 0x112F:            /* Iford: the RNG (halAESDMA.c HAL_RNG_Read) */
        if (s->iford && reg == 0x23) {
            v = 0x8000;         /* a word is ready */
        } else if (s->iford && reg == 0x22) {
            qemu_guest_getrandom_nofail(&v, sizeof(v));
        }
        break;
    case 0x101E:            /* chiptop: reg 0x48 is the package bond strap */
        if (reg == 0x48) {
            v = s->bond;
        }
        /*
         * Iford, the IPU's power switch: bit 4 of 0x6C asks for power off
         * and bit 8 reads back that the supply is up.  Hal_Ipu_MtcmosPowerOn,
         * DisableIsoEn and MtcmosPowerOff spin on it.
         */
        if (s->iford && reg == 0x6C && !(v & 0x10)) {
            v |= 0x0100;
        }
        /*
         * infinity6e's switch for its IPU: bits 0-1 hold it off, bit 2 says
         * it is on, which MHAL_IPU_DLA_PowerOn waits for without a timeout.
         */
        if (s->i6e_mmu && !s->m6_mmu && reg == 0x6C && !(v & 3)) {
            v |= 0x0004;
        }
        break;
    }
    /*
     * OTP2: regs 0x7C-0x7F hold the die's unique ID, low word first.
     * The SSC375 kernel's msys_read_uuid reads them at bank 0x0022
     * (0x1F0045F0), not at the 0x101F bank of the Ifliegen SDK's Ifado
     * header; Mercury6's and infinity6c's at 0x101F ("uuid-bank"),
     * Infinity6E's 48 bits at bank 0x1018 regs 0x54-0x56 (0x1F203150),
     * infinity6b0's 48 at bank 0x0020 regs 0x16-0x18 (0x1F004058).  Vendor licences
     * are signed for it, so it is the board's own, given as uuid=; unset,
     * the fuses read as stored, zero.
     */
    if (s->uuid && s->smf_ack && bank == 0x0023 && reg == 0x7C) {
        v = s->uuid;
    }
    if (s->uuid && bank == s->uuid_bank && reg >= s->uuid_reg &&
        reg < s->uuid_reg + s->uuid_words) {
        v = s->uuid >> ((reg - s->uuid_reg) * 16);
    }
    /*
     * Ifado PADTOP GPIO, one register per pad (pad 58 at reg 0x41, the
     * kernel's gpio table): bit 0 the level read, bit 1 the level driven,
     * bit 2 output disabled, bit 3 the pad in its function mode (the I2C
     * pads' "mask0x8").  An input or a function pad reads high, as the
     * board's pull-ups hold the I2C lines the MIIC driver checks before
     * each transfer; a GPIO output reads what it drives.
     */
    if ((s->gpio_bank && bank == s->gpio_bank) ||
        (s->pm_gpio && bank == 0x003F)) {  /* PM pads, the same format */
        v &= ~1;
        v |= (v & 0xC) ? 1 : (v >> 1) & 1;
    }
    /*
     * infinity6b0's pads, from the gpio table of a stock camera's kernel:
     * PADTOP (bank 0x103C) bit 0 the level read, bit 4 the level driven and
     * bit 5 output disabled; PM (bank 0x000F) bit 2, bit 1 and bit 0.  An
     * input reads high, as above.
     */
    if (s->i6b0_gpio && bank == 0x103C) {
        v = (v & ~0x0001) | ((v & 0x0020) ? 1 : (v >> 4) & 1);
    } else if (s->i6b0_gpio && bank == 0x000F && sstar_i6b0_pm_pad(reg)) {
        v = (v & ~0x0004) | ((v & 0x0001) ? 0x0004 : (v & 0x0002) << 1);
    }
    /*
     * The SAR pads as GPIOs (gpio 81.., PAD_SAR_GPIO0..), in the PM SAR
     * bank: reg 0x11 [15:8] output disabled, reg 0x12 [7:0] the level
     * driven, [15:8] the level read.  An input reads high: the camera's
     * reset button on SAR_GPIO0 is pulled up, and reading it low is a
     * held button, a factory reset and a reboot.
     */
    if (s->gpio_bank && bank == 0x0014 && reg == 0x12) {
        uint16_t oen = s->regs[(bank << 7) | 0x11] >> 8;

        v = (v & 0xFF) | (uint16_t)((oen | (v & ~oen)) & 0xFF) << 8;
    }
    return v;
}

#define RIU_HOT_POLL        0x10000

/*
 * Iford's MIU MMU (hal_miu.c struct reg_miu_mmu): bus masters' addresses
 * in the VPA region go through a table of 4096 pages.  Reg 0: bit 0 enable,
 * [2:1] the page size (32, 64, 128 KiB); reg 1: the VPA region [7:0] and
 * the PA region [15:8], a region being a table's reach; reg 2 [11:0] the
 * entry and bit 15 write; reg 3 the entry's PA page to write, reg 4 the
 * one read; reg 0x0A = 3 does the access.
 */
#define MMU_BANK            0x1659
#define MMU_ENTRIES         4096
#define MMU_INVALID         0x0FFF

/*
 * infinity6e's MMU (regMIU.h, mhal_miu.c), in the MIU's own bank: 1024
 * entries.  Reg 0x50: bit 0 enable, 1 256 KiB pages (else 128), 4 and 5 reset,
 * 7 init done, [11:8] the VPA region, [15:12] the PA region; reg 0x51 [9:0]
 * the entry and bit 15 write; 0x52 the PA page to write, 0x53 the one read;
 * 0x5B bit 0 does the access.
 */
#define I6E_MMU_BANK        0x1013
#define I6E_MMU_CTRL        0x50
#define I6E_MMU_ENTRY       0x51
#define I6E_MMU_WDATA       0x52
#define I6E_MMU_RDATA       0x53
#define I6E_MMU_ACCESS      0x5B
#define I6E_MMU_ENTRIES     1024
#define I6E_MMU_INVALID     0x03FF

static SstarRiuState *sstar_miu_riu;

/*
 * The MIU MMU's view of a bus master's address: SSTAR_MIU_PASS when the
 * MMU is off or the address is outside its VPA region (unchanged), else
 * SSTAR_MIU_HIT with *pa translated, or SSTAR_MIU_MISS for a page with no
 * entry.  *page is log2 of the MMU's page while it is on, else 0.
 */
enum { SSTAR_MIU_PASS, SSTAR_MIU_HIT, SSTAR_MIU_MISS };

static int sstar_miu_lookup(SstarRiuState *s, uint64_t a, uint64_t *pa,
                            unsigned *page)
{
    uint16_t ctl, region, replace, e;
    unsigned pg, reach;

    *pa = a;
    *page = 0;
    if (!s) {
        return SSTAR_MIU_PASS;
    }
    if (s->i6e_mmu) {
        ctl = qatomic_read(&s->regs[(I6E_MMU_BANK << 7) | I6E_MMU_CTRL]);
        if (!(ctl & 1)) {
            return SSTAR_MIU_PASS;
        }
        if (s->m6_mmu) {
            pg = 17 + ((ctl >> 1) & 3);
            region = (ctl >> 7) & 0x1F;
        } else {
            pg = (ctl & 2) ? 18 : 17;
            region = (ctl >> 8) & 0xF;
        }
        reach = pg + 10;
        replace = ctl >> 12;
        *page = pg;
        if ((a >> reach) != region) {
            return SSTAR_MIU_PASS;
        }
        e = qatomic_read(&s->mmu[(a >> pg) & (I6E_MMU_ENTRIES - 1)]);
        if (e >= I6E_MMU_INVALID) {
            return SSTAR_MIU_MISS;
        }
    } else {
        ctl = qatomic_read(&s->regs[MMU_BANK << 7]);
        if (!(ctl & 1)) {
            return SSTAR_MIU_PASS;
        }
        /* Iford packs both regions in reg 1, infinity6c has regs 5 and 6 */
        if (s->iford) {
            region = s->regs[(MMU_BANK << 7) | 1] & 0xFF;
            replace = s->regs[(MMU_BANK << 7) | 1] >> 8;
        } else {
            region = s->regs[(MMU_BANK << 7) | 5];
            replace = s->regs[(MMU_BANK << 7) | 6];
        }
        pg = 15 + ((ctl >> 1) & 3);
        reach = pg + 12;
        *page = pg;
        if ((a >> reach) != region) {
            return SSTAR_MIU_PASS;
        }
        e = qatomic_read(&s->mmu[(a >> pg) & (MMU_ENTRIES - 1)]);
        /* a reset leaves all ones, wider than an entry the driver writes */
        if (e >= MMU_INVALID) {
            return SSTAR_MIU_MISS;
        }
    }
    *pa = ((uint64_t)replace << reach) | ((uint64_t)e << pg) |
          (a & ((1ull << pg) - 1));
    return SSTAR_MIU_HIT;
}

/* A VPA address with no entry: nothing is behind it on the bus. */
bool sstar_miu_missed(uint64_t a)
{
    uint64_t pa;
    unsigned page;

    return sstar_miu_lookup(sstar_miu_riu, a, &pa, &page) == SSTAR_MIU_MISS;
}

static void (*sstar_miu_flush)(void);

void sstar_miu_set_flush(void (*flush)(void))
{
    sstar_miu_flush = flush;
}

/*
 * Called from a vCPU's TLB fill, which does not hold the BQL: the page is
 * marked before its entry is read, and sstar_miu_changed() looks at the mark
 * after the entry is written, so a remap is never missed.  The page's number
 * hangs on the control register: if that changed on the way, the mark is on
 * another page, and it starts over.
 */
void sstar_miu_cpu_page(uint64_t a, uint64_t *pa, uint64_t *mask, bool *missed)
{
    SstarRiuState *s = sstar_miu_riu;
    unsigned page, marked;
    unsigned entries = s && s->i6e_mmu ? I6E_MMU_ENTRIES : MMU_ENTRIES;
    int r;

    r = sstar_miu_lookup(s, a, pa, &page);
    if (s) {
        do {
            marked = page;
            if (page) {
                qatomic_set(&s->mmu_held[(a >> page) & (entries - 1)], true);
            }
            qatomic_set(&s->mmu_any_held, true);
            /* the mark before the entry: pairs with sstar_miu_changed() */
            smp_mb();
            r = sstar_miu_lookup(s, a, pa, &page);
        } while (page != marked);
    }
    *mask = r != SSTAR_MIU_PASS ? (1ull << page) - 1 : 0xFFF;
    *missed = r == SSTAR_MIU_MISS;
}

/* Entry @n of the table changed, or with -1 all of it or its control */
static void sstar_miu_changed(SstarRiuState *s, int n)
{
    int i;

    /* the entry before the mark: pairs with sstar_miu_cpu_page() */
    smp_mb();
    if (!sstar_miu_flush || !qatomic_read(&s->mmu_any_held) ||
        (n >= 0 && !qatomic_read(&s->mmu_held[n]))) {
        return;
    }
    /* the flush drops every page, so none is held after it */
    for (i = 0; i < ARRAY_SIZE(s->mmu_held); i++) {
        qatomic_set(&s->mmu_held[i], false);
    }
    qatomic_set(&s->mmu_any_held, false);
    sstar_miu_flush();
}

static void sstar_i6e_mmu_write(SstarRiuState *s, uint32_t reg, uint16_t v)
{
    uint32_t base = I6E_MMU_BANK << 7;
    int i;

    if (reg == I6E_MMU_CTRL) {
        for (i = 0; (v & 0x10) && i < ARRAY_SIZE(s->mmu); i++) {
            qatomic_set(&s->mmu[i], 0xFFFF);
        }
        sstar_miu_changed(s, -1);
    } else if (reg == I6E_MMU_ACCESS && (v & 1)) {
        uint16_t e = s->regs[base | I6E_MMU_ENTRY];
        unsigned n = e & (I6E_MMU_ENTRIES - 1);

        if (e & 0x8000) {
            uint16_t d = s->regs[base | I6E_MMU_WDATA] & I6E_MMU_INVALID;

            if (s->mmu[n] != d) {
                qatomic_set(&s->mmu[n], d);
                sstar_miu_changed(s, n);
            }
        } else {
            s->regs[base | I6E_MMU_RDATA] = s->mmu[n] & I6E_MMU_INVALID;
        }
    }
}

uint64_t sstar_miu_xlate(uint64_t a)
{
    uint64_t pa;
    unsigned page;

    if (sstar_miu_lookup(sstar_miu_riu, a, &pa, &page) == SSTAR_MIU_MISS) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-riu: MMU miss at 0x%" PRIx64 "\n",
                      a);
    }
    return pa;
}

size_t sstar_miu_page(uint64_t a, size_t len, uint64_t *pa, bool *missed)
{
    unsigned page;

    *missed = sstar_miu_lookup(sstar_miu_riu, a, pa, &page) == SSTAR_MIU_MISS;
    if (page) {
        len = MIN(len, (1ull << page) - (a & ((1ull << page) - 1)));
    }
    if (*missed) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-riu: MMU miss at 0x%" PRIx64
                      ", %zu bytes skipped\n", a, len);
    }
    return len;
}

#define MIU_DRAM_BASE       0x20000000

static MemTxResult sstar_miu_dma(uint64_t a, void *buf, size_t len,
                                 bool write, bool cpu_form)
{
    uint8_t *p = buf;
    MemTxResult r = MEMTX_OK;

    while (len) {
        uint64_t pa;
        bool missed;
        size_t n = sstar_miu_page(a, len, &pa, &missed);

        if (missed) {
            if (!write) {
                memset(p, 0, n);
            }
            r |= MEMTX_DECODE_ERROR;
        } else {
            if (!cpu_form || pa < MIU_DRAM_BASE) {
                pa += MIU_DRAM_BASE;
            }
            r |= dma_memory_rw(&address_space_memory, pa, p, n,
                               write ? DMA_DIRECTION_FROM_DEVICE
                                     : DMA_DIRECTION_TO_DEVICE,
                               MEMTXATTRS_UNSPECIFIED);
        }
        a += n;
        p += n;
        len -= n;
    }
    return r;
}

MemTxResult sstar_miu_rw(uint64_t addr, void *buf, size_t len, bool write)
{
    return sstar_miu_dma(addr, buf, len, write, false);
}

MemTxResult sstar_miu_rw_cpu(uint64_t addr, void *buf, size_t len, bool write)
{
    return sstar_miu_dma(addr, buf, len, write, true);
}

static void sstar_miu_mmu_write(SstarRiuState *s, uint32_t reg, uint16_t v)
{
    uint32_t base = MMU_BANK << 7;

    if (reg == 0x00 && (v & 0x0010)) {
        for (int i = 0; i < ARRAY_SIZE(s->mmu); i++) {
            qatomic_set(&s->mmu[i], 0xFFFF);
        }
    }
    if (reg == 0x00 || reg == 0x01 || reg == 0x05 || reg == 0x06) {
        /* on or off, the page size, the regions */
        sstar_miu_changed(s, -1);
    } else if (reg == 0x0A && (v & 3) == 3) {
        uint16_t e = s->regs[base | 2];
        unsigned n = e & (MMU_ENTRIES - 1);

        if (e & 0x8000) {
            uint16_t d = s->regs[base | 3] & MMU_INVALID;

            if (s->mmu[n] != d) {
                qatomic_set(&s->mmu[n], d);
                sstar_miu_changed(s, n);
            }
        } else {
            s->regs[base | 4] = s->mmu[n] & MMU_INVALID;
        }
    }
}

static uint64_t sstar_riu_read(void *opaque, hwaddr off, unsigned size)
{
    SstarRiuState *s = opaque;
    uint32_t bank = riu_bank(off);
    uint32_t reg = riu_reg(off);
    uint32_t idx = off >> 2;
    uint16_t v;

    if ((off & 3) >= 2 || idx >= RIU_NREGS) {
        return 0;
    }
    if (!test_and_set_bit(bank, s->seen)) {
        qemu_log_mask(LOG_UNIMP, "sstar-riu: bank 0x%04x first read "
                      "(reg 0x%02x)\n", bank, reg);
    }
    v = sstar_riu_status(s, bank, reg, s->regs[idx]);
    if (idx == s->poll_idx) {
        if (++s->poll_count == RIU_HOT_POLL) {
            qemu_log_mask(LOG_UNIMP, "sstar-riu: hot poll on bank 0x%04x "
                          "reg 0x%02x (0x%08" HWADDR_PRIx "), reads 0x%04x\n",
                          bank, reg, SSTAR_RIU_BASE + off, v);
        }
    } else {
        s->poll_idx = idx;
        s->poll_count = 0;
    }
    if (s->trace_banks && test_bit(bank, s->trace_banks)) {
        qemu_log("sstar-riu: R %04x:%02x (0x%08" HWADDR_PRIx ") = 0x%04x\n",
                 bank, reg, SSTAR_RIU_BASE + off, v);
    }
    if (off & 1) {
        return v >> 8;
    }
    return size == 1 ? (v & 0xFF) : v;
}

/*
 * The MIU's memory BIST, which the IPL runs on every boot, cold or warm: it
 * leaves its pattern in DRAM.  Regs 0x72/0x73 are the length in 16-byte units
 * (the IPL gives 0x3EFFFF on a 64 MiB part, 63 MiB exactly), 0x74 the pattern.
 * An inference: no vendor source documents them.  It matters because IPL_CUST
 * on these dies reads a header byte at 0x23D0001F before it has put anything
 * there, and takes a zero for a chained image; zeroed DRAM never boots twice.
 */
#define MIU_BANK        0x1012
#define MIU_REG(r)      s->regs[MIU_BANK * 128 + (r)]

/*
 * Iford: the DRAM test engine at reg 0x50 of banks 0x1668/0x1669, whose
 * mode 0x18 in reg 0x52 is a fill (seen in the SDK's NOR IPLs, which size
 * DRAM with it): reg 0x56 the 16-bit pattern, regs 0x54/0x55 the length in
 * 16-byte units, regs 0x57/0x58 the MIU address in KiB.  The IPL fills 16
 * bytes at 32 MiB, 64 MiB and up, and reads DRAM's first word to find
 * where the decode wraps.
 */
static void sstar_iford_fill(SstarRiuState *s, uint32_t bank)
{
    uint16_t *r = &s->regs[bank << 7];
    uint64_t len = ((uint64_t)r[0x54] | ((uint64_t)r[0x55] << 16)) << 4;
    uint64_t addr = ((uint64_t)r[0x57] | ((uint64_t)r[0x58] << 16)) << 10;
    uint16_t pattern = cpu_to_le16(r[0x56]);
    uint16_t buf[2048];
    int i;

    for (i = 0; i < ARRAY_SIZE(buf); i++) {
        buf[i] = pattern;
    }
    len = MIN(len, 1 * GiB);
    while (len && addr < 1 * GiB) {
        hwaddr n = MIN(len, sizeof(buf));

        address_space_write(&address_space_memory, 0x20000000 + addr,
                            MEMTXATTRS_UNSPECIFIED, buf, n);
        addr += n;
        len -= n;
    }
}

static void sstar_miu_bist(SstarRiuState *s)
{
    uint64_t len = (MIU_REG(0x72) | ((uint32_t)MIU_REG(0x73) << 16)) + 1ULL;
    uint16_t pattern = cpu_to_le16(MIU_REG(0x74));
    uint16_t buf[2048];
    hwaddr addr = 0x20000000;
    int i;

    len = MIN(len * 16, 1 * GiB);
    if (MIU_REG(0x71)) {
        qemu_log_mask(LOG_UNIMP, "sstar-riu: MIU BIST base 0x%04x\n",
                      MIU_REG(0x71));
        return;
    }
    for (i = 0; i < ARRAY_SIZE(buf); i++) {
        buf[i] = pattern;
    }
    while (len) {
        hwaddr n = MIN(len, sizeof(buf));

        address_space_write(&address_space_memory, addr,
                            MEMTXATTRS_UNSPECIFIED, buf, n);
        addr += n;
        len -= n;
    }
}

static void sstar_riu_write(void *opaque, hwaddr off, uint64_t val,
                            unsigned size)
{
    SstarRiuState *s = opaque;
    uint32_t bank = riu_bank(off);
    uint32_t reg = riu_reg(off);
    uint32_t idx = off >> 2;
    uint16_t v;

    if ((off & 3) >= 2 || idx >= RIU_NREGS) {
        return;
    }
    if (!test_and_set_bit(bank, s->seen)) {
        qemu_log_mask(LOG_UNIMP, "sstar-riu: bank 0x%04x first write "
                      "(reg 0x%02x = 0x%04" PRIx64 ")\n", bank, reg, val);
    }
    s->poll_idx = UINT32_MAX;
    if (s->trace_banks && test_bit(bank, s->trace_banks)) {
        qemu_log("sstar-riu: W %04x:%02x (0x%08" HWADDR_PRIx ") = 0x%04"
                 PRIx64 "%s\n", bank, reg, SSTAR_RIU_BASE + off, val,
                 size == 1 ? (off & 1 ? " (high byte)" : " (low byte)") : "");
    }
    v = s->regs[idx];
    if (size == 1) {
        if (off & 1) {
            v = (v & 0x00FF) | ((val & 0xFF) << 8);
        } else {
            v = (v & 0xFF00) | (val & 0xFF);
        }
    } else {
        v = val;
    }
    /* atomic: a vCPU's TLB fill reads the MMU's control with no lock */
    qatomic_set(&s->regs[idx], v);
    /*
     * Iford: the IPL's DRAM access test (MIU_MEMAUTOK): reg 0x50 bit 0
     * starts it, and reg 0x59 [2:0] reads 4 once it has passed, until the
     * next start.  The QFN128 DDR3 IPL polls with the start bit still set;
     * the BGA2 DDR4 one clears it first, then polls bit 2, and keeps its
     * own mode in [4:3] of the same register, and runs a second test in
     * the next bank, 0x1669, the same way.
     */
    if (s->iford && (bank == 0x1668 || bank == 0x1669) && reg == 0x50 &&
        (v & 1)) {
        uint32_t st = (bank << 7) | 0x59;

        s->regs[st] = (s->regs[st] & ~7) | 4;
        if ((s->regs[(bank << 7) | 0x52] & 0xFF) == 0x18) {
            sstar_iford_fill(s, bank);
        }
    }
    /* Ifliegen's IPU ring, "end task": each bit clears once it has ended */
    if (s->iford && bank == 0x1532 && reg == 0x01) {
        s->regs[idx] = v & ~0xF;
    }
    if (s->miu_bist && bank == 0x1012 && reg == 0x70 && (v & 1)) {
        sstar_miu_bist(s);
    }

    if (s->i6e_mmu && bank == I6E_MMU_BANK) {
        sstar_i6e_mmu_write(s, reg, v);
    }
    if (s->miu_mmu && bank == MMU_BANK) {
        sstar_miu_mmu_write(s, reg, v);
    }

    /*
     * reset_cpu (U-Boot reset.S) and the kernel's restart hook write 0xFF
     * then 0x79 to PM_SLEEP 0x2E: the second write resets the chip.
     */
    if (bank == BANK_PMSLEEP && reg == PMSLEEP_SWRST && v == 0x79) {
        qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
    }
}

static const MemoryRegionOps sstar_riu_ops = {
    .read = sstar_riu_read,
    .write = sstar_riu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static void sstar_riu_reset(DeviceState *dev)
{
    SstarRiuState *s = SSTAR_RIU(dev);
    uint32_t i;
    /* PMPOR reg 1, Iford: the warm-reset flag sram suspend leaves the IPL */
    uint32_t por = (SSTAR_RIU_ADDR(0x0600, 1) - SSTAR_RIU_BASE) >> 2;
    uint16_t keep = s->iford ? s->regs[por] : 0;

    memset(s->regs, 0, RIU_NREGS * sizeof(uint16_t));
    s->regs[por] = keep;
    for (i = 0; i < s->num_defaults; i++) {
        const SstarRegDefault *d;

        for (d = s->defaults[i]; d->addr; d++) {
            assert(d->addr - SSTAR_RIU_BASE < SSTAR_RIU_SIZE);
            s->regs[(d->addr - SSTAR_RIU_BASE) >> 2] = d->val;
        }
    }
}

void sstar_riu_add_defaults(SstarRiuState *s, const SstarRegDefault *table)
{
    assert(s->num_defaults < ARRAY_SIZE(s->defaults));
    s->defaults[s->num_defaults++] = table;
}

static void sstar_riu_realize(DeviceState *dev, Error **errp)
{
    SstarRiuState *s = SSTAR_RIU(dev);

    if (s->miu_mmu || s->i6e_mmu) {
        memset(s->mmu, 0xFF, sizeof(s->mmu));
        sstar_miu_riu = s;
    }

    s->poll_idx = UINT32_MAX;
    if (s->trace && *s->trace) {
        g_auto(GStrv) banks = g_strsplit(s->trace, ",", -1);
        int i;

        s->trace_banks = bitmap_new(RIU_NBANKS);
        for (i = 0; banks[i]; i++) {
            uint64_t b;

            if (qemu_strtou64(banks[i], NULL, 0, &b) < 0 || b >= RIU_NBANKS) {
                error_setg(errp, "sstar-riu: bad bank '%s' in trace",
                           banks[i]);
                g_free(s->trace_banks);
                s->trace_banks = NULL;
                return;
            }
            set_bit(b, s->trace_banks);
        }
    }
    s->regs = g_new0(uint16_t, RIU_NREGS);
    s->seen = bitmap_new(RIU_NBANKS);
    memory_region_init_io(&s->iomem, OBJECT(s), &sstar_riu_ops, s,
                          "sstar-riu", SSTAR_RIU_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
}

static const Property sstar_riu_props[] = {
    DEFINE_PROP_UINT16("bond", SstarRiuState, bond, 0),
    DEFINE_PROP_BOOL("smf-ack", SstarRiuState, smf_ack, false),
    DEFINE_PROP_BOOL("infinity3", SstarRiuState, infinity3, false),
    DEFINE_PROP_BOOL("iford", SstarRiuState, iford, false),
    DEFINE_PROP_BOOL("miu-bist", SstarRiuState, miu_bist, false),
    DEFINE_PROP_BOOL("fcie-ack", SstarRiuState, fcie_ack, false),
    DEFINE_PROP_BOOL("miu-mmu", SstarRiuState, miu_mmu, false),
    DEFINE_PROP_BOOL("i6e-mmu", SstarRiuState, i6e_mmu, false),
    DEFINE_PROP_BOOL("m6-mmu", SstarRiuState, m6_mmu, false),
    DEFINE_PROP_UINT16("phy-bank", SstarRiuState, phy_bank, 0),
    DEFINE_PROP_UINT32("pad0-addr", SstarRiuState, pad_addr[0], 0),
    DEFINE_PROP_UINT16("pad0-mask", SstarRiuState, pad_mask[0], 0),
    DEFINE_PROP_UINT16("pad0-level", SstarRiuState, pad_level[0], 0),
    DEFINE_PROP_UINT32("pad1-addr", SstarRiuState, pad_addr[1], 0),
    DEFINE_PROP_UINT16("pad1-mask", SstarRiuState, pad_mask[1], 0),
    DEFINE_PROP_UINT16("pad1-level", SstarRiuState, pad_level[1], 0),
    DEFINE_PROP_UINT16("gpio-bank", SstarRiuState, gpio_bank, 0),
    DEFINE_PROP_BOOL("pm-gpio", SstarRiuState, pm_gpio, false),
    DEFINE_PROP_BOOL("i6b0-gpio", SstarRiuState, i6b0_gpio, false),
    DEFINE_PROP_UINT64("uuid", SstarRiuState, uuid, 0),
    DEFINE_PROP_UINT16("uuid-bank", SstarRiuState, uuid_bank, 0x0022),
    DEFINE_PROP_UINT8("uuid-reg", SstarRiuState, uuid_reg, 0x7C),
    DEFINE_PROP_UINT8("uuid-words", SstarRiuState, uuid_words, 4),
    DEFINE_PROP_STRING("trace", SstarRiuState, trace),
};

static const VMStateDescription vmstate_sstar_riu = {
    .name = TYPE_SSTAR_RIU,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BUFFER_POINTER_UNSAFE(regs, SstarRiuState, 1,
                                      RIU_NREGS * sizeof(uint16_t)),
        VMSTATE_END_OF_LIST()
    }
};

static void sstar_riu_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = sstar_riu_realize;
    device_class_set_legacy_reset(dc, sstar_riu_reset);
    device_class_set_props(dc, sstar_riu_props);
    dc->vmsd = &vmstate_sstar_riu;
}

static const TypeInfo sstar_riu_info = {
    .name           = TYPE_SSTAR_RIU,
    .parent         = TYPE_SYS_BUS_DEVICE,
    .instance_size  = sizeof(SstarRiuState),
    .class_init     = sstar_riu_class_init,
};

static void sstar_riu_register_types(void)
{
    type_register_static(&sstar_riu_info);
}

type_init(sstar_riu_register_types)
