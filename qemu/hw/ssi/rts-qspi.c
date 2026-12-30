/*
 * Realtek RTS39xx quad-SPI flash controller
 *
 * A DesignWare SSI with Realtek's extensions, as the vendor kernel's
 * rts-quadspi and U-Boot drive it.  The registers they use:
 *
 *   0x000 CTRLR0   9:8 mode (0 transmit, 3 write the command then read),
 *                  17:16 / 19:18 / 21:20 lanes of address / data / command
 *   0x004 CTRLR1   bytes to read
 *   0x008 SSIENR   bit 0 starts the transfer queued in the FIFO; bit 1
 *                  (U-Boot) polls the flash's status until it is ready
 *   0x014 BAUDR    SCK = clock / (2 * BAUDR)
 *   0x028 SR       bit 0 busy
 *   0x034 RISR     bit 11: the flash is ready; ICR (0x048) clears it
 *   0x060 DR       FIFO, written and read in bytes, halfwords or words
 *   0x118 ADDR_LENGTH   address bytes that follow the opcode
 *   0x11C AUTO_LENGTH   11:0 dummy time, 2 * BAUDR per cycle, plus 1
 *
 * A transfer is whole: opcode, address, dummy cycles, then the data that
 * was queued (transmit) or CTRLR1 bytes into the receive FIFO, with the
 * chip select low from first to last.  It runs inside the SSIENR write,
 * so SR never reads busy.  The drivers poll; no interrupt is raised.
 *
 * QEMU's m25p80 takes one byte per dummy cycle, whatever the lanes.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/irq.h"
#include "hw/ssi/ssi.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_RTS_QSPI "rts-qspi"
OBJECT_DECLARE_SIMPLE_TYPE(RtsQspiState, RTS_QSPI)

#define QSPI_SIZE       0x200
#define QSPI_FIFO       4096

#define R_CTRLR0        0x000
#define R_CTRLR1        0x004
#define R_SSIENR        0x008
#define R_BAUDR         0x014
#define R_TXFLR         0x020
#define R_RXFLR         0x024
#define R_SR            0x028
#define R_DR            0x060
#define R_DR_END        0x0E0
#define R_AUTO_LENGTH   0x11C
#define R_RISR          0x034
#define R_ICR           0x048

#define SSIENR_EN       (1u << 0)
#define SSIENR_ATCK     (1u << 1)
#define RISR_ACSIR      (1u << 11)

#define SR_TFNF         (1u << 1)
#define SR_TFE          (1u << 2)
#define SR_RFNE         (1u << 3)

struct RtsQspiState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq cs;
    SSIBus *ssi;

    uint8_t regs[QSPI_SIZE];
    uint8_t tx[QSPI_FIFO];
    uint8_t rx[QSPI_FIFO];
    uint32_t tx_len;
    uint32_t rx_len;
    uint32_t rx_pos;
};

static void rts_qspi_run(RtsQspiState *s)
{
    uint32_t baud = MAX(ldl_le_p(s->regs + R_BAUDR), 1);
    uint32_t dummy = extract32(ldl_le_p(s->regs + R_AUTO_LENGTH), 0, 12);
    uint32_t mode = extract32(ldl_le_p(s->regs + R_CTRLR0), 8, 2);
    uint32_t len = ldl_le_p(s->regs + R_CTRLR1);

    s->rx_len = s->rx_pos = 0;
    if (!s->tx_len) {
        return;
    }
    qemu_irq_lower(s->cs);
    for (uint32_t i = 0; i < s->tx_len; i++) {
        ssi_transfer(s->ssi, s->tx[i]);
    }
    s->tx_len = 0;
    if (mode == 3) {
        if (len > QSPI_FIFO) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "rts-qspi: read of %u bytes overruns the FIFO\n",
                          len);
            len = QSPI_FIFO;
        }
        for (dummy /= 2 * baud; dummy; dummy--) {
            ssi_transfer(s->ssi, 0);
        }
        while (s->rx_len < len) {
            s->rx[s->rx_len++] = ssi_transfer(s->ssi, 0);
        }
    }
    qemu_irq_raise(s->cs);
}

static uint64_t rts_qspi_read(void *opaque, hwaddr addr, unsigned size)
{
    RtsQspiState *s = opaque;
    uint64_t val = 0;

    if (addr >= R_DR && addr < R_DR_END) {
        for (unsigned i = 0; i < size && s->rx_pos < s->rx_len; i++) {
            val |= (uint64_t)s->rx[s->rx_pos++] << (8 * i);
        }
        return val;
    }
    switch (addr) {
    case R_SR:
        val = SR_TFNF | (s->tx_len ? 0 : SR_TFE) |
              (s->rx_pos < s->rx_len ? SR_RFNE : 0);
        break;
    case R_TXFLR:
        val = s->tx_len;
        break;
    case R_RXFLR:
        val = s->rx_len - s->rx_pos;
        break;
    default:
        val = ldn_le_p(s->regs + addr, size);
        break;
    }
    return val;
}

static void rts_qspi_write(void *opaque, hwaddr addr, uint64_t val,
                           unsigned size)
{
    RtsQspiState *s = opaque;

    if (addr >= R_DR && addr < R_DR_END) {
        for (unsigned i = 0; i < size; i++) {
            if (s->tx_len == QSPI_FIFO) {
                qemu_log_mask(LOG_GUEST_ERROR, "rts-qspi: TX FIFO overrun\n");
                break;
            }
            s->tx[s->tx_len++] = val >> (8 * i);
        }
        return;
    }
    stn_le_p(s->regs + addr, size, val);
    if (addr == R_ICR) {
        stl_le_p(s->regs + R_RISR, 0);
    } else if (addr == R_SSIENR && (val & SSIENR_ATCK)) {
        /* m25p80 finishes an erase or a program inside its command */
        stl_le_p(s->regs + R_RISR, RISR_ACSIR);
    } else if (addr == R_SSIENR && (val & SSIENR_EN)) {
        rts_qspi_run(s);
    }
}

static const MemoryRegionOps rts_qspi_ops = {
    .read = rts_qspi_read,
    .write = rts_qspi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void rts_qspi_reset(DeviceState *dev)
{
    RtsQspiState *s = RTS_QSPI(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->tx_len = s->rx_len = s->rx_pos = 0;
    qemu_irq_raise(s->cs);
}

static void rts_qspi_init(Object *obj)
{
    RtsQspiState *s = RTS_QSPI(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &rts_qspi_ops, s, TYPE_RTS_QSPI,
                          QSPI_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    sysbus_init_irq(sbd, &s->cs);
    s->ssi = ssi_create_bus(DEVICE(obj), "spi");
}

static const VMStateDescription vmstate_rts_qspi = {
    .name = TYPE_RTS_QSPI,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(regs, RtsQspiState, QSPI_SIZE),
        VMSTATE_UINT8_ARRAY(tx, RtsQspiState, QSPI_FIFO),
        VMSTATE_UINT8_ARRAY(rx, RtsQspiState, QSPI_FIFO),
        VMSTATE_UINT32(tx_len, RtsQspiState),
        VMSTATE_UINT32(rx_len, RtsQspiState),
        VMSTATE_UINT32(rx_pos, RtsQspiState),
        VMSTATE_END_OF_LIST()
    }
};

static void rts_qspi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->vmsd = &vmstate_rts_qspi;
    device_class_set_legacy_reset(dc, rts_qspi_reset);
}

static const TypeInfo rts_qspi_info = {
    .name = TYPE_RTS_QSPI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RtsQspiState),
    .instance_init = rts_qspi_init,
    .class_init = rts_qspi_class_init,
};

static void rts_qspi_register_types(void)
{
    type_register_static(&rts_qspi_info);
}

type_init(rts_qspi_register_types)
