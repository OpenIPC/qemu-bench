/*
 * Novatek NA51089 / NA51055 true random number generator at 0xF0680000.
 *
 * The registers, as the kernel's drivers/char/hw_random/nvt-rng.c uses
 * them:
 *
 *   0x00  control.  The driver's init reads it and writes it back with
 *         bit 8 (CASR) and bit 9 (POST) set.  The driver also names
 *         bit 10 (SEED_UPDATE) and bit 16 (TDES_DONE) and uses neither.
 *   0x0C  a random word.  The driver reads it once for every four bytes
 *         it was asked for and polls nothing in between, so every read
 *         has to return a new word.
 *
 * What a Reolink E340 (NT98566) reads back from the block under that
 * driver: control 0x00180370 after init, which is the reset value
 * 0x00180070 here with the driver's two bits added; a fresh word at 0x0C
 * on every read; 0 at 0x04, 0x08 and 0x10 to 0x20.  Bit 16 is set in
 * about one control read in ten, clears itself, does not follow the data
 * reads and is clear after the block has sat idle.  Its real period is
 * shorter than the polling could resolve, so the model sets it on a
 * control read with probability 1/10 and stores no state for it.
 *
 * The words and the bit 16 draws come from QEMU's guest random source,
 * so -seed and record / replay cover them.  The seed registers
 * and the ring oscillator settings of the vendor's own trng.h are left
 * out, and so is any dependence on the block's two clocks.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/guest-random.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_NVT_RNG "nvt-rng"
OBJECT_DECLARE_SIMPLE_TYPE(NvtRngState, NVT_RNG)

#define RNG_REGS_SIZE   0x100
#define RNG_CTRL        0x00
#define RNG_RAND_NUM    0x0C
#define RNG_LAST_REG    0x20

#define RNG_CTRL_RESET      0x00180070
#define RNG_CTRL_TDES_DONE  (1u << 16)

struct NvtRngState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t ctrl;
};

static uint64_t nvt_rng_read(void *opaque, hwaddr off, unsigned size)
{
    NvtRngState *s = opaque;
    uint32_t word;
    uint8_t draw;

    switch (off) {
    case RNG_CTRL:
        qemu_guest_getrandom_nofail(&draw, sizeof(draw));
        /* 25 in 256: about one read in ten. */
        if (draw < 25) {
            return s->ctrl | RNG_CTRL_TDES_DONE;
        }
        return s->ctrl;
    case RNG_RAND_NUM:
        qemu_guest_getrandom_nofail(&word, sizeof(word));
        return word;
    default:
        if (off > RNG_LAST_REG) {
            qemu_log_mask(LOG_UNIMP, "nvt-rng: read of 0x%" HWADDR_PRIx "\n",
                          off);
        }
        return 0;
    }
}

static void nvt_rng_write(void *opaque, hwaddr off, uint64_t val,
                          unsigned size)
{
    NvtRngState *s = opaque;

    if (off == RNG_CTRL) {
        s->ctrl = val & ~RNG_CTRL_TDES_DONE;
    } else {
        qemu_log_mask(LOG_UNIMP, "nvt-rng: write of 0x%" PRIx64 " to 0x%"
                      HWADDR_PRIx "\n", val, off);
    }
}

static const MemoryRegionOps nvt_rng_ops = {
    .read = nvt_rng_read,
    .write = nvt_rng_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void nvt_rng_reset(DeviceState *dev)
{
    NvtRngState *s = NVT_RNG(dev);

    s->ctrl = RNG_CTRL_RESET;
}

static void nvt_rng_init(Object *obj)
{
    NvtRngState *s = NVT_RNG(obj);

    memory_region_init_io(&s->iomem, obj, &nvt_rng_ops, s, TYPE_NVT_RNG,
                          RNG_REGS_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const VMStateDescription nvt_rng_vmstate = {
    .name = TYPE_NVT_RNG,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(ctrl, NvtRngState),
        VMSTATE_END_OF_LIST()
    },
};

static void nvt_rng_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, nvt_rng_reset);
    dc->vmsd = &nvt_rng_vmstate;
}

static const TypeInfo nvt_rng_info = {
    .name          = TYPE_NVT_RNG,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(NvtRngState),
    .instance_init = nvt_rng_init,
    .class_init    = nvt_rng_class_init,
};

static void nvt_rng_register_types(void)
{
    type_register_static(&nvt_rng_info);
}

type_init(nvt_rng_register_types)
