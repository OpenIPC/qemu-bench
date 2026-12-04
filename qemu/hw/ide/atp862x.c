/*
 * Acard ATP862x PCI SATA controller (ATP8624: 1191:0014, four ports;
 * ATP8620: 1191:000d, two), the disk controller of the Hi3520 V100 DVRs,
 * as their firmware's atp8624.ko ("atp862x SATA low-level driver", a fork
 * of the 2.6.24 ahci.c) drives it.
 *
 * It is AHCI (host registers and ports in BAR5, PxCI to issue, legacy
 * INTx) with its own PRD format: the command header's PRD count is 0;
 * the table runs from the command table + 0x80 to the entry with DW3 bit
 * 31, at most 128, and DW3 [16:0] is the entry's byte count itself, not
 * count - 1.  The driver also expects the command-list override to clear
 * at once, writes PxCMD a byte at a time, and touches vendor registers
 * at port + 0x44 / 0x70 / 0x74 (read as zero, writes ignored).  These are
 * the "prd_acard" variant of QEMU's AHCI core (patch 0033); the rest is
 * ich9-ahci's, without its I/O BAR and MSI.  No NCQ (as mainline
 * acard-ahci), no port multiplier.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/pci/pci.h"
#include "hw/qdev-properties.h"
#include "migration/vmstate.h"
#include "qemu/module.h"
#include "hw/ide/ahci-pci.h"
#include "ahci-internal.h"

#define TYPE_ATP862X "atp862x"

#define ATP862X_MEM_BAR     5

typedef struct Atp862xState {
    AHCIPCIState ahci_pci;
    uint16_t device_id;
} Atp862xState;

#define ATP862X(obj) OBJECT_CHECK(Atp862xState, (obj), TYPE_ATP862X)

static void atp862x_reset(DeviceState *dev)
{
    AHCIPCIState *d = ICH9_AHCI(dev);

    ahci_reset(&d->ahci);
    d->ahci.control_regs.cap &= ~HOST_CAP_NCQ;
}

static void atp862x_realize(PCIDevice *dev, Error **errp)
{
    Atp862xState *s = ATP862X(dev);
    AHCIPCIState *d = &s->ahci_pci;

    if (s->device_id != 0x0014 && s->device_id != 0x000d) {
        error_setg(errp, "atp862x: device-id must be 0x14 (ATP8624) or 0xd "
                   "(ATP8620)");
        return;
    }
    pci_set_word(dev->config + PCI_DEVICE_ID, s->device_id);
    d->ahci.ports = s->device_id == 0x0014 ? 4 : 2;
    d->ahci.prd_acard = true;
    ahci_realize(&d->ahci, DEVICE(dev), pci_get_address_space(dev));
    pci_config_set_prog_interface(dev->config, AHCI_PROGMODE_MAJOR_REV_1);
    pci_config_set_interrupt_pin(dev->config, 1);
    pci_register_bar(dev, ATP862X_MEM_BAR, PCI_BASE_ADDRESS_SPACE_MEMORY,
                     &d->ahci.mem);
}

static const Property atp862x_properties[] = {
    DEFINE_PROP_UINT16("device-id", Atp862xState, device_id, 0x0014),
};

static const VMStateDescription vmstate_atp862x = {
    .name = TYPE_ATP862X,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_PCI_DEVICE(ahci_pci.parent_obj, Atp862xState),
        VMSTATE_AHCI(ahci_pci.ahci, Atp862xState),
        VMSTATE_END_OF_LIST()
    },
};

static void atp862x_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->realize = atp862x_realize;
    k->vendor_id = 0x1191;                  /* Acard */
    k->device_id = 0x0014;
    k->revision = 0x01;
    k->class_id = PCI_CLASS_STORAGE_SATA;
    dc->vmsd = &vmstate_atp862x;
    device_class_set_props(dc, atp862x_properties);
    device_class_set_legacy_reset(dc, atp862x_reset);
    set_bit(DEVICE_CATEGORY_STORAGE, dc->categories);
}

static const TypeInfo atp862x_info = {
    .name          = TYPE_ATP862X,
    .parent        = TYPE_ICH9_AHCI,     /* its interrupt and AHCI set-up */
    .instance_size = sizeof(Atp862xState),
    .class_init    = atp862x_class_init,
};

static void atp862x_register_types(void)
{
    type_register_static(&atp862x_info);
}

type_init(atp862x_register_types)
