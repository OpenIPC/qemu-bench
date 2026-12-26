/*
 * SigmaStar / MStar RIU register file (hw/misc/sstar-riu.c).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_SSTAR_RIU_H
#define HW_MISC_SSTAR_RIU_H

#include "hw/sysbus.h"
#include "qom/object.h"

#define TYPE_SSTAR_RIU "sstar-riu"
OBJECT_DECLARE_SIMPLE_TYPE(SstarRiuState, SSTAR_RIU)

#define SSTAR_RIU_BASE      0x1F000000
#define SSTAR_RIU_SIZE      0x00400000

/* Byte address of register @reg of RIU bank @bank. */
#define SSTAR_RIU_ADDR(bank, reg) \
    (SSTAR_RIU_BASE + (hwaddr)(bank) * 0x200 + (reg) * 4)

/* A reset value: absolute address of a 16-bit RIU register, value. */
typedef struct SstarRegDefault {
    hwaddr addr;
    uint16_t val;
} SstarRegDefault;

#define SSTAR_RIU_MAX_DEFAULTS  16

struct SstarRiuState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint16_t *regs;
    unsigned long *seen;
    char *trace;
    unsigned long *trace_banks;
    uint32_t poll_idx;
    uint32_t poll_count;
    uint16_t bond;
    bool smf_ack;               /* Ifado: bank 0x1121 handshake */
    bool infinity3;
    bool iford;                 /* Iford status bits (FCIE, DRAM test) */
    bool miu_bist;              /* the IPL's MIU BIST writes its pattern */
    bool fcie_ack;              /* bank 0x1413's FCIE soft reset, as on Iford */
    bool miu_mmu;
    bool i6e_mmu;               /* the MIU MMU in bank 0x1013 */
    bool m6_mmu;                /* Mercury6: 5-bit region, 512 KiB pages */
    uint16_t phy_bank;          /* ALBANY0 at another bank than 0x0031 */
    uint32_t pad_addr[2];       /* input pads: the bits under mask read level */
    uint16_t pad_mask[2];
    uint16_t pad_level[2];
    uint16_t mmu[4096];         /* Iford's MIU MMU */
    bool mmu_held[1024];        /* infinity6e: in a CPU's TLB */
    bool mmu_any_held;
    uint16_t gpio_bank;         /* Ifado PADTOP GPIO: input levels */
    bool pm_gpio;               /* bank 0x003F's PM pads in that format */
    bool i6b0_gpio;             /* infinity6b0's PADTOP and PM pads */
    uint64_t uuid;              /* the die's unique ID, in its fuses */
    uint16_t uuid_bank;         /* their bank */
    uint8_t uuid_reg;           /* the low word's register */
    uint8_t uuid_words;         /* and how many 16-bit words there are */
    /* tables of reset values, each ended by a zero address */
    const SstarRegDefault *defaults[SSTAR_RIU_MAX_DEFAULTS];
    uint32_t num_defaults;
};

uint16_t sstar_riu_get(SstarRiuState *s, uint32_t bank, uint32_t reg);
/* What a guest read sees, status bits included. */
uint16_t sstar_riu_read16(SstarRiuState *s, uint32_t bank, uint32_t reg);
void sstar_riu_set(SstarRiuState *s, uint32_t bank, uint32_t reg,
                   uint16_t val);

/* Before realize: reset values for registers the RIU stores. */
void sstar_riu_add_defaults(SstarRiuState *s, const SstarRegDefault *table);

/* Iford's MIU MMU: a bus master's address as MIU sees it; else unchanged */
uint64_t sstar_miu_xlate(uint64_t addr);
bool sstar_miu_missed(uint64_t addr);
/*
 * For infinity6e's CPU window, whose translations QEMU's TLBs keep: as
 * sstar_miu_page() for one address, noting that a CPU holds the page.  When
 * such a page changes the function set with sstar_miu_set_flush() is called.
 */
void sstar_miu_cpu_page(uint64_t addr, uint64_t *pa, uint64_t *mask,
                        bool *missed);
void sstar_miu_set_flush(void (*flush)(void));
/*
 * The part of [addr, addr + len) up to the MMU's next page boundary (all of
 * it while the MMU is off), its translation in *pa, and whether that page
 * has no entry (*missed: nothing is behind it, so the access is skipped).
 */
size_t sstar_miu_page(uint64_t addr, size_t len, uint64_t *pa, bool *missed);
/*
 * A bus master's transfer through the MIU MMU, a page at a time: a page with
 * no entry is skipped (a read gives zeros) and reported as a decode error.
 * The second takes an untranslated address from DRAM's CPU base up as the
 * CPU's own, for the blocks whose drivers program either.
 */
MemTxResult sstar_miu_rw(uint64_t addr, void *buf, size_t len, bool write);
MemTxResult sstar_miu_rw_cpu(uint64_t addr, void *buf, size_t len, bool write);
void sstar_cmdq_trigger(uint16_t events);
void sstar_cmdq_release(uint16_t events);
/* A line of the CMDQ's trigger bus ("trig-mux"), as the die numbers them */
void sstar_cmdq_set_bus(int bus, bool level);

#endif /* HW_MISC_SSTAR_RIU_H */
