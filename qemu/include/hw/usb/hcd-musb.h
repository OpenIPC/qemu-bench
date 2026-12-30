/*
 * "Inventra" High-speed Dual-Role Controller (MUSB-HDRC), Mentor Graphics,
 * USB2.0 OTG compliant core used in various chips.
 *
 * Only host-mode and non-DMA accesses are currently supported.
 *
 * Copyright (C) 2008 Nokia Corporation
 * Written by Andrzej Zaborowski <balrog@zabor.org>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_USB_HCD_MUSB_H
#define HW_USB_HCD_MUSB_H

#include "exec/hwaddr.h"

enum musb_irq_source_e {
    musb_irq_suspend = 0,
    musb_irq_resume,
    musb_irq_rst_babble,
    musb_irq_sof,
    musb_irq_connect,
    musb_irq_disconnect,
    musb_irq_vbus_request,
    musb_irq_vbus_error,
    musb_irq_rx,
    musb_irq_tx,
    musb_set_vbus,
    musb_set_session,
    /* Add new interrupts here */
    musb_irq_max /* total number of interrupts defined */
};

/* TODO convert hcd-musb to QOM/qdev and remove MUSBReadFunc/MUSBWriteFunc */
typedef void MUSBWriteFunc(void *opaque, hwaddr addr, uint32_t value);
typedef uint32_t MUSBReadFunc(void *opaque, hwaddr addr);
extern MUSBReadFunc * const musb_read[];
extern MUSBWriteFunc * const musb_write[];

typedef struct MUSBState MUSBState;

MUSBState *musb_init(DeviceState *parent_device, int gpio_base);
void musb_reset(MUSBState *s);
uint32_t musb_core_intr_get(MUSBState *s);
void musb_core_intr_clear(MUSBState *s, uint32_t mask);
void musb_set_size(MUSBState *s, int epnum, int size, int is_tx);
void musb_set_single_point(MUSBState *s, bool on);
/* the device on the port powered (attached) or not (detached) */
void musb_port_power(MUSBState *s, bool on);
/* EP0's interrupt is not gated by INTRTXE bit 0 (the Anyka cores) */
void musb_set_ep0_irq(MUSBState *s, bool ungated);

/*
 * The SoC's DMA controller on the core's FIFOs, DMA request mode 1
 * (hcd-musb.c).  request(opaque, ep, dir) is called when endpoint ep has a
 * max-size packet for the DMA in its RX FIFO (dir 1) or its TX FIFO is
 * free again after a packet the DMA wrote (dir 0).
 */
void musb_set_dma(MUSBState *s,
                  void (*request)(void *opaque, int ep, int dir),
                  void *opaque);
/* RX: bytes of the DMA's packet still in the FIFO (0: none), and reading */
int musb_dma_rx_pending(MUSBState *s, int ep);
int musb_dma_rx_read(MUSBState *s, int ep, uint8_t *buf, int len);
/* TX: room in the FIFO for the DMA's packet (0: not now), and writing */
int musb_dma_tx_room(MUSBState *s, int ep);
void musb_dma_tx_write(MUSBState *s, int ep, const uint8_t *buf, int len);

#endif
