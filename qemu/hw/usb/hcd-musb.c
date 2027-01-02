/*
 * "Inventra" High-speed Dual-Role Controller (MUSB-HDRC), Mentor Graphics,
 * USB2.0 OTG compliant core used in various chips.
 *
 * Copyright (C) 2008 Nokia Corporation
 * Written by Andrzej Zaborowski <andrew@openedhand.com>
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License as
 * published by the Free Software Foundation; either version 2 or
 * (at your option) version 3 of the License.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program; if not, see <http://www.gnu.org/licenses/>.
 *
 * Only host-mode and non-DMA accesses are currently supported.
 *
 * qemu-bench: QEMU v9.0.0's hw/usb/hcd-musb.c, which upstream dropped with
 * the TUSB6010 machines that used it; brought back for the Anyka cores
 * (hw/usb/ak-usb.c), whose vendor driver ak_hcd showed where it fell short:
 *   - single-point mode: FADDR, not the per-endpoint TXFUNCADDR /
 *     RXFUNCADDR, names the device addressed (a core built without
 *     multipoint);
 *   - high-speed devices on the port;
 *   - byte access to the CSRs and MAXPs, and 32-bit access to register
 *     pairs (TX / RX FIFOADDR);
 *   - INTRUSB / INTRTX / INTRRX latch whatever their enables say;
 *   - every REQPKT is an IN token; FLUSHFIFO is a strobe;
 *   - a transaction to an address nobody has fails with H_ERROR;
 *   - EP0's FIFO at 0 from reset, and no FIFO access or packet beyond
 *     FIFO RAM, whatever the guest programs;
 *   - wide FIFO reads take the bytes in order;
 *   - reset cancels transfers and clears every endpoint; detaching stops
 *     a device's scheduled completions too;
 *   - a device on the port blocks migration (none of it is in the stream);
 *   - a NAK is retried by the core, not reported, until the endpoint's NAK
 *     limit runs out (musb_nak_retry());
 *   - a packet the device completes later (USB_RET_ASYNC) reports its own
 *     length, not the one it was sent out with;
 *   - a device taken off the bus (musb_port_power(), a switched rail) is
 *     not on the line: no session, DEVCTL's line state cleared;
 * and where the AV100's ak_hcd moves bulk data at high speed:
 *   - FIFOs of their real size: EP0's 64 bytes, the others' 512 (or what
 *     TXFIFOSZ / RXFIFOSZ say once a driver sizes them), each at its own
 *     place in FIFO RAM until FIFOADDR moves it; a packet is what was
 *     written to the FIFO before TXPKTRDY, not TXMAXP's worth;
 *   - TXTYPE / RXTYPE speed 0 is the core's own speed (the port's device);
 *   - AUTOCLEAR clears RXPKTRDY once a whole packet is read out, not when
 *     RXCSR is read; AUTOREQ asks again while RQPKTCOUNT (0x300 + 4 n)
 *     lasts;
 *   - DMA request mode 1 (musb_set_dma()): with DMAENAB and DMAMODE set a
 *     received max-size packet is the DMA's, with no RX interrupt (a short
 *     one interrupts as without DMA), and with AUTOSET a packet the DMA
 *     wrote to the FIFO goes out when it reaches TXMAXP and completes with
 *     no TX interrupt.  The DMA controller itself is the SoC's: the core
 *     only raises its requests (hw/usb/ak-usb.c).
 */
#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "hw/usb.h"
#include "hw/usb/hcd-musb.h"
#include "hw/irq.h"
#include "hw/hw.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "migration/blocker.h"

/* Common USB registers */
#define MUSB_HDRC_FADDR         0x00    /* 8-bit */
#define MUSB_HDRC_POWER         0x01    /* 8-bit */

#define MUSB_HDRC_INTRTX        0x02    /* 16-bit */
#define MUSB_HDRC_INTRRX        0x04
#define MUSB_HDRC_INTRTXE       0x06
#define MUSB_HDRC_INTRRXE       0x08
#define MUSB_HDRC_INTRUSB       0x0a    /* 8 bit */
#define MUSB_HDRC_INTRUSBE      0x0b    /* 8 bit */
#define MUSB_HDRC_FRAME         0x0c    /* 16-bit */
#define MUSB_HDRC_INDEX         0x0e    /* 8 bit */
#define MUSB_HDRC_TESTMODE      0x0f    /* 8 bit */

/* Per-EP registers in indexed mode */
#define MUSB_HDRC_EP_IDX        0x10    /* 8-bit */

/* EP FIFOs */
#define MUSB_HDRC_FIFO          0x20

/* Additional Control Registers */
#define MUSB_HDRC_DEVCTL        0x60    /* 8 bit */

/* These are indexed */
#define MUSB_HDRC_TXFIFOSZ      0x62    /* 8 bit (see masks) */
#define MUSB_HDRC_RXFIFOSZ      0x63    /* 8 bit (see masks) */
#define MUSB_HDRC_TXFIFOADDR    0x64    /* 16 bit offset shifted right 3 */
#define MUSB_HDRC_RXFIFOADDR    0x66    /* 16 bit offset shifted right 3 */

/* Some more registers */
#define MUSB_HDRC_VCTRL         0x68    /* 8 bit */
#define MUSB_HDRC_HWVERS        0x6c    /* 8 bit */

/* Added in HDRC 1.9(?) & MHDRC 1.4 */
/* ULPI pass-through */
#define MUSB_HDRC_ULPI_VBUSCTL  0x70
#define MUSB_HDRC_ULPI_REGDATA  0x74
#define MUSB_HDRC_ULPI_REGADDR  0x75
#define MUSB_HDRC_ULPI_REGCTL   0x76

/* Extended config & PHY control */
#define MUSB_HDRC_ENDCOUNT      0x78    /* 8 bit */
#define MUSB_HDRC_DMARAMCFG     0x79    /* 8 bit */
#define MUSB_HDRC_PHYWAIT       0x7a    /* 8 bit */
#define MUSB_HDRC_PHYVPLEN      0x7b    /* 8 bit */
#define MUSB_HDRC_HS_EOF1       0x7c    /* 8 bit, units of 546.1 us */
#define MUSB_HDRC_FS_EOF1       0x7d    /* 8 bit, units of 533.3 ns */
#define MUSB_HDRC_LS_EOF1       0x7e    /* 8 bit, units of 1.067 us */

/* Per-EP BUSCTL registers */
#define MUSB_HDRC_BUSCTL        0x80

/* Per-EP registers in flat mode */
#define MUSB_HDRC_EP            0x100

/* Per-EP RX request counts, 16 bits every 4 bytes from EP1 (MHDRC) */
#define MUSB_HDRC_RQPKTCOUNT    0x300

/* offsets to registers in flat model */
#define MUSB_HDRC_TXMAXP        0x00    /* 16 bit apparently */
#define MUSB_HDRC_TXCSR         0x02    /* 16 bit apparently */
#define MUSB_HDRC_CSR0          MUSB_HDRC_TXCSR         /* re-used for EP0 */
#define MUSB_HDRC_RXMAXP        0x04    /* 16 bit apparently */
#define MUSB_HDRC_RXCSR         0x06    /* 16 bit apparently */
#define MUSB_HDRC_RXCOUNT       0x08    /* 16 bit apparently */
#define MUSB_HDRC_COUNT0        MUSB_HDRC_RXCOUNT       /* re-used for EP0 */
#define MUSB_HDRC_TXTYPE        0x0a    /* 8 bit apparently */
#define MUSB_HDRC_TYPE0         MUSB_HDRC_TXTYPE        /* re-used for EP0 */
#define MUSB_HDRC_TXINTERVAL    0x0b    /* 8 bit apparently */
#define MUSB_HDRC_NAKLIMIT0     MUSB_HDRC_TXINTERVAL    /* re-used for EP0 */
#define MUSB_HDRC_RXTYPE        0x0c    /* 8 bit apparently */
#define MUSB_HDRC_RXINTERVAL    0x0d    /* 8 bit apparently */
#define MUSB_HDRC_FIFOSIZE      0x0f    /* 8 bit apparently */
#define MUSB_HDRC_CONFIGDATA    MGC_O_HDRC_FIFOSIZE     /* re-used for EP0 */

/* "Bus control" registers */
#define MUSB_HDRC_TXFUNCADDR    0x00
#define MUSB_HDRC_TXHUBADDR     0x02
#define MUSB_HDRC_TXHUBPORT     0x03

#define MUSB_HDRC_RXFUNCADDR    0x04
#define MUSB_HDRC_RXHUBADDR     0x06
#define MUSB_HDRC_RXHUBPORT     0x07

/*
 * MUSBHDRC Register bit masks
 */

/* POWER */
#define MGC_M_POWER_ISOUPDATE           0x80
#define MGC_M_POWER_SOFTCONN            0x40
#define MGC_M_POWER_HSENAB              0x20
#define MGC_M_POWER_HSMODE              0x10
#define MGC_M_POWER_RESET               0x08
#define MGC_M_POWER_RESUME              0x04
#define MGC_M_POWER_SUSPENDM            0x02
#define MGC_M_POWER_ENSUSPEND           0x01

/* INTRUSB */
#define MGC_M_INTR_SUSPEND              0x01
#define MGC_M_INTR_RESUME               0x02
#define MGC_M_INTR_RESET                0x04
#define MGC_M_INTR_BABBLE               0x04
#define MGC_M_INTR_SOF                  0x08
#define MGC_M_INTR_CONNECT              0x10
#define MGC_M_INTR_DISCONNECT           0x20
#define MGC_M_INTR_SESSREQ              0x40
#define MGC_M_INTR_VBUSERROR            0x80    /* FOR SESSION END */
#define MGC_M_INTR_EP0                  0x01    /* FOR EP0 INTERRUPT */

/* DEVCTL */
#define MGC_M_DEVCTL_BDEVICE            0x80
#define MGC_M_DEVCTL_FSDEV              0x40
#define MGC_M_DEVCTL_LSDEV              0x20
#define MGC_M_DEVCTL_VBUS               0x18
#define MGC_S_DEVCTL_VBUS               3
#define MGC_M_DEVCTL_HM                 0x04
#define MGC_M_DEVCTL_HR                 0x02
#define MGC_M_DEVCTL_SESSION            0x01

/* TESTMODE */
#define MGC_M_TEST_FORCE_HOST           0x80
#define MGC_M_TEST_FIFO_ACCESS          0x40
#define MGC_M_TEST_FORCE_FS             0x20
#define MGC_M_TEST_FORCE_HS             0x10
#define MGC_M_TEST_PACKET               0x08
#define MGC_M_TEST_K                    0x04
#define MGC_M_TEST_J                    0x02
#define MGC_M_TEST_SE0_NAK              0x01

/* CSR0 */
#define MGC_M_CSR0_FLUSHFIFO            0x0100
#define MGC_M_CSR0_TXPKTRDY             0x0002
#define MGC_M_CSR0_RXPKTRDY             0x0001

/* CSR0 in Peripheral mode */
#define MGC_M_CSR0_P_SVDSETUPEND        0x0080
#define MGC_M_CSR0_P_SVDRXPKTRDY        0x0040
#define MGC_M_CSR0_P_SENDSTALL          0x0020
#define MGC_M_CSR0_P_SETUPEND           0x0010
#define MGC_M_CSR0_P_DATAEND            0x0008
#define MGC_M_CSR0_P_SENTSTALL          0x0004

/* CSR0 in Host mode */
#define MGC_M_CSR0_H_NO_PING            0x0800
#define MGC_M_CSR0_H_WR_DATATOGGLE      0x0400  /* set to allow setting: */
#define MGC_M_CSR0_H_DATATOGGLE         0x0200  /* data toggle control */
#define MGC_M_CSR0_H_NAKTIMEOUT         0x0080
#define MGC_M_CSR0_H_STATUSPKT          0x0040
#define MGC_M_CSR0_H_REQPKT             0x0020
#define MGC_M_CSR0_H_ERROR              0x0010
#define MGC_M_CSR0_H_SETUPPKT           0x0008
#define MGC_M_CSR0_H_RXSTALL            0x0004

/* CONFIGDATA */
#define MGC_M_CONFIGDATA_MPRXE          0x80    /* auto bulk pkt combining */
#define MGC_M_CONFIGDATA_MPTXE          0x40    /* auto bulk pkt splitting */
#define MGC_M_CONFIGDATA_BIGENDIAN      0x20
#define MGC_M_CONFIGDATA_HBRXE          0x10    /* HB-ISO for RX */
#define MGC_M_CONFIGDATA_HBTXE          0x08    /* HB-ISO for TX */
#define MGC_M_CONFIGDATA_DYNFIFO        0x04    /* dynamic FIFO sizing */
#define MGC_M_CONFIGDATA_SOFTCONE       0x02    /* SoftConnect */
#define MGC_M_CONFIGDATA_UTMIDW         0x01    /* Width, 0 => 8b, 1 => 16b */

/* TXCSR in Peripheral and Host mode */
#define MGC_M_TXCSR_AUTOSET             0x8000
#define MGC_M_TXCSR_ISO                 0x4000
#define MGC_M_TXCSR_MODE                0x2000
#define MGC_M_TXCSR_DMAENAB             0x1000
#define MGC_M_TXCSR_FRCDATATOG          0x0800
#define MGC_M_TXCSR_DMAMODE             0x0400
#define MGC_M_TXCSR_CLRDATATOG          0x0040
#define MGC_M_TXCSR_FLUSHFIFO           0x0008
#define MGC_M_TXCSR_FIFONOTEMPTY        0x0002
#define MGC_M_TXCSR_TXPKTRDY            0x0001

/* TXCSR in Peripheral mode */
#define MGC_M_TXCSR_P_INCOMPTX          0x0080
#define MGC_M_TXCSR_P_SENTSTALL         0x0020
#define MGC_M_TXCSR_P_SENDSTALL         0x0010
#define MGC_M_TXCSR_P_UNDERRUN          0x0004

/* TXCSR in Host mode */
#define MGC_M_TXCSR_H_WR_DATATOGGLE     0x0200
#define MGC_M_TXCSR_H_DATATOGGLE        0x0100
#define MGC_M_TXCSR_H_NAKTIMEOUT        0x0080
#define MGC_M_TXCSR_H_RXSTALL           0x0020
#define MGC_M_TXCSR_H_ERROR             0x0004

/* RXCSR in Peripheral and Host mode */
#define MGC_M_RXCSR_AUTOCLEAR           0x8000
#define MGC_M_RXCSR_DMAENAB             0x2000
#define MGC_M_RXCSR_DISNYET             0x1000
#define MGC_M_RXCSR_DMAMODE             0x0800
#define MGC_M_RXCSR_INCOMPRX            0x0100
#define MGC_M_RXCSR_CLRDATATOG          0x0080
#define MGC_M_RXCSR_FLUSHFIFO           0x0010
#define MGC_M_RXCSR_DATAERROR           0x0008
#define MGC_M_RXCSR_FIFOFULL            0x0002
#define MGC_M_RXCSR_RXPKTRDY            0x0001

/* RXCSR in Peripheral mode */
#define MGC_M_RXCSR_P_ISO               0x4000
#define MGC_M_RXCSR_P_SENTSTALL         0x0040
#define MGC_M_RXCSR_P_SENDSTALL         0x0020
#define MGC_M_RXCSR_P_OVERRUN           0x0004

/* RXCSR in Host mode */
#define MGC_M_RXCSR_H_AUTOREQ           0x4000
#define MGC_M_RXCSR_H_WR_DATATOGGLE     0x0400
#define MGC_M_RXCSR_H_DATATOGGLE        0x0200
#define MGC_M_RXCSR_H_RXSTALL           0x0040
#define MGC_M_RXCSR_H_REQPKT            0x0020
#define MGC_M_RXCSR_H_ERROR             0x0004

/* HUBADDR */
#define MGC_M_HUBADDR_MULTI_TT          0x80

/* ULPI: Added in HDRC 1.9(?) & MHDRC 1.4 */
#define MGC_M_ULPI_VBCTL_USEEXTVBUSIND  0x02
#define MGC_M_ULPI_VBCTL_USEEXTVBUS     0x01
#define MGC_M_ULPI_REGCTL_INT_ENABLE    0x08
#define MGC_M_ULPI_REGCTL_READNOTWRITE  0x04
#define MGC_M_ULPI_REGCTL_COMPLETE      0x02
#define MGC_M_ULPI_REGCTL_REG           0x01

/* #define MUSB_DEBUG */

#ifdef MUSB_DEBUG
#define TRACE(fmt, ...) fprintf(stderr, "%s@%d: " fmt "\n", __func__, \
                                __LINE__, ##__VA_ARGS__)
#else
#define TRACE(...)
#endif


static void musb_attach(USBPort *port);
static void musb_detach(USBPort *port);
static void musb_child_detach(USBPort *port, USBDevice *child);
static void musb_schedule_cb(USBPort *port, USBPacket *p);
static void musb_async_complete(USBPort *port, USBPacket *p);
static void musb_async_cancel_device(MUSBState *s, USBDevice *dev);

static USBPortOps musb_port_ops = {
    .attach = musb_attach,
    .detach = musb_detach,
    .child_detach = musb_child_detach,
    .complete = musb_async_complete,
};

static USBBusOps musb_bus_ops = {
};

typedef struct MUSBPacket MUSBPacket;
typedef struct MUSBEndPoint MUSBEndPoint;

struct MUSBPacket {
    USBPacket p;
    MUSBEndPoint *ep;
    int dir;
};

struct MUSBEndPoint {
    uint16_t faddr[2];
    uint16_t reqpkt_count;      /* RQPKTCOUNT: IN tokens AUTOREQ may send */
    uint8_t fifosz[2];          /* TXFIFOSZ / RXFIFOSZ, 0: never sized */
    bool dma_rx;                /* the packet in the RX FIFO is the DMA's */
    bool dma_tx;                /* the packet in flight came from the DMA */
    uint8_t haddr[2];
    uint8_t hport[2];
    uint16_t csr[2];
    uint16_t maxp[2];
    uint16_t rxcount;
    uint8_t type[2];
    uint8_t interval[2];
    uint8_t config;
    uint8_t fifosize;
    int timeout[2];     /* Always in microframes */

    uint8_t *buf[2];
    int fifolen[2];
    int fifostart[2];
    int fifoaddr[2];
    MUSBPacket packey[2];
    int status[2];
    int ext_size[2];

    /* For callbacks' use */
    int epnum;
    int interrupt[2];
    MUSBState *musb;
    USBCallback *delayed_cb[2];
    QEMUTimer *intv_timer[2];
    int64_t nak_since[2];   /* first NAK of the run being retried, or 0 */
};

struct MUSBState {
    qemu_irq irqs[musb_irq_max];
    USBBus bus;
    USBPort port;

    int idx;
    uint8_t devctl;
    uint8_t power;
    uint8_t faddr;

    uint8_t intr;
    uint8_t mask;
    uint16_t tx_intr;
    uint16_t tx_mask;
    uint16_t rx_intr;
    uint16_t rx_mask;

    int setup_len;
    int session;
    bool single_point;
    uint16_t ep0_irq_ungated;   /* 1: EP0 interrupts whatever INTRTXE says */

    /*
     * 32 KiB of FIFO RAM, as FIFOADDR (8-byte units, 12 bits) can name.
     * Every FIFO access and packet is bounded by its end
     * (musb_fifo_room()), whatever FIFOADDR and the FIFO offsets say.
     */
    uint8_t buf[0x8000];

    Error *migration_blocker;   /* while a device is on the port */
    bool rail_off;              /* the port's device being powered down */

    void (*dma_request)(void *opaque, int ep, int dir);
    void *dma_opaque;

        /* Duplicating the world since 2008!...  probably we should have 32
         * logical, single endpoints instead.  */
    MUSBEndPoint ep[16];
};

static void musb_usb_irq_update(MUSBState *s);
static void musb_txrx_irq_update(MUSBState *s);

void musb_reset(MUSBState *s)
{
    int i, dir;

    /*
     * Endpoints back to their reset state: what a transfer left in flight
     * or scheduled is cancelled first, then everything but the packet and
     * timer objects themselves is cleared.
     */
    for (i = 0; i < 16; i ++) {
        MUSBEndPoint *ep = &s->ep[i];

        for (dir = 0; dir < 2; dir++) {
            if (usb_packet_is_inflight(&ep->packey[dir].p)) {
                usb_cancel_packet(&ep->packey[dir].p);
            }
            if (ep->intv_timer[dir]) {
                timer_del(ep->intv_timer[dir]);
            }
            ep->faddr[dir] = 0;
            ep->haddr[dir] = 0;
            ep->hport[dir] = 0;
            ep->csr[dir] = 0;
            ep->type[dir] = 0;
            ep->interval[dir] = 0;
            ep->timeout[dir] = 0;
            ep->nak_since[dir] = 0;
            /*
             * EP0's FIFO is fixed at 0; each other endpoint's has its own
             * place, two 512-byte FIFOs an endpoint after EP0's, until
             * FIFOADDR moves it.
             */
            ep->buf[dir] = s->buf + (i ? 64 + (i - 1) * 1024 + dir * 512 : 0);
            ep->fifosz[dir] = 0;
            ep->fifolen[dir] = 0;
            ep->fifostart[dir] = 0;
            ep->fifoaddr[dir] = 0;
            ep->status[dir] = 0;
            ep->ext_size[dir] = 0;
            ep->interrupt[dir] = 0;
            ep->delayed_cb[dir] = NULL;
            ep->maxp[dir] = 0x40;
        }
        ep->rxcount = 0;
        ep->reqpkt_count = 0;
        ep->dma_rx = false;
        ep->dma_tx = false;
        ep->config = 0;
        ep->fifosize = 64;
    }

    s->faddr = 0x00;
    s->devctl = 0;
    s->power = MGC_M_POWER_HSENAB;
    s->tx_intr = 0x0000;
    s->rx_intr = 0x0000;
    s->tx_mask = 0xffff;
    s->rx_mask = 0xffff;
    s->intr = 0x00;
    s->mask = 0x06;
    s->idx = 0;

    s->setup_len = 0;
    s->session = 0;
    memset(s->buf, 0, sizeof(s->buf));

    /* TODO: _DW */
    s->ep[0].config = MGC_M_CONFIGDATA_SOFTCONE | MGC_M_CONFIGDATA_DYNFIFO;
    musb_usb_irq_update(s);
    musb_txrx_irq_update(s);
}

struct MUSBState *musb_init(DeviceState *parent_device, int gpio_base)
{
    MUSBState *s = g_malloc0(sizeof(*s));
    int i;

    for (i = 0; i < musb_irq_max; i++) {
        s->irqs[i] = qdev_get_gpio_in(parent_device, gpio_base + i);
    }
    for (i = 0; i < 16; i ++) {
        s->ep[i].musb = s;
        s->ep[i].epnum = i;
        usb_packet_init(&s->ep[i].packey[0].p);
        usb_packet_init(&s->ep[i].packey[1].p);
    }

    musb_reset(s);

    usb_bus_new(&s->bus, sizeof(s->bus), &musb_bus_ops, parent_device);
    usb_register_port(&s->bus, &s->port, s, 0, &musb_port_ops,
                      USB_SPEED_MASK_LOW | USB_SPEED_MASK_FULL |
                      USB_SPEED_MASK_HIGH);

    return s;
}

static void musb_vbus_set(MUSBState *s, int level)
{
    if (level)
        s->devctl |= 3 << MGC_S_DEVCTL_VBUS;
    else
        s->devctl &= ~MGC_M_DEVCTL_VBUS;

    qemu_set_irq(s->irqs[musb_set_vbus], level);
}

/*
 * INTRUSB latches its events whatever INTRUSBE says, as INTRTX / INTRRX
 * do below; the enables only gate the interrupt lines, and a later write
 * of INTRUSBE raises what was latched while masked.
 */
static void musb_usb_irq_update(MUSBState *s)
{
    int i;

    for (i = 0; i <= musb_irq_vbus_error; i++) {
        qemu_set_irq(s->irqs[i], (s->intr & s->mask) >> i & 1);
    }
}

static void musb_intr_set(MUSBState *s, int line, int level)
{
    if (!level) {
        s->intr &= ~(1 << line);
    } else {
        s->intr |= 1 << line;
    }
    musb_usb_irq_update(s);
}

/*
 * INTRTX / INTRRX latch an endpoint's event whether or not INTRTXE /
 * INTRRXE enable it; the enables only gate the interrupt line.  On the
 * Anyka cores EP0's interrupt is not gated at all (musb_set_ep0_irq()):
 * the AV100's ak_hcd clears INTRTXE and never sets bit 0, yet takes EP0's
 * completions in its interrupt handler, and Realtek's driver gives a
 * control transfer 500 ms -- which the root hub's 250 ms status poll, the
 * only other thing that ran the handler, could not meet.
 */
static void musb_txrx_irq_update(MUSBState *s)
{
    qemu_set_irq(s->irqs[musb_irq_tx],
                 !!(s->tx_intr & (s->tx_mask | s->ep0_irq_ungated)));
    qemu_set_irq(s->irqs[musb_irq_rx], !!(s->rx_intr & s->rx_mask));
}

static void musb_tx_intr_set(MUSBState *s, int line, int level)
{
    if (!level) {
        s->tx_intr &= ~(1 << line);
    } else {
        s->tx_intr |= 1 << line;
    }
    musb_txrx_irq_update(s);
}

static void musb_rx_intr_set(MUSBState *s, int line, int level)
{
    if (line) {
        if (!level) {
            s->rx_intr &= ~(1 << line);
        } else {
            s->rx_intr |= 1 << line;
        }
        musb_txrx_irq_update(s);
    } else
        musb_tx_intr_set(s, line, level);
}

uint32_t musb_core_intr_get(MUSBState *s)
{
    return (s->rx_intr << 15) | s->tx_intr;
}

void musb_core_intr_clear(MUSBState *s, uint32_t mask)
{
    if (s->rx_intr) {
        s->rx_intr &= mask >> 15;
        if (!s->rx_intr)
            qemu_irq_lower(s->irqs[musb_irq_rx]);
    }

    if (s->tx_intr) {
        s->tx_intr &= mask & 0xffff;
        if (!s->tx_intr)
            qemu_irq_lower(s->irqs[musb_irq_tx]);
    }
}

void musb_set_single_point(MUSBState *s, bool on)
{
    s->single_point = on;
}

/*
 * The device on the port loses or gets its power (a board's switched rail
 * for the module on the port): it goes off the bus, or comes on it.
 */
void musb_port_power(MUSBState *s, bool on)
{
    USBDevice *dev = s->port.dev;

    if (!dev) {
        return;
    }
    if (!on && dev->attached) {
        /* still fitted: its state stays unmigratable while the rail is off */
        s->rail_off = true;
        usb_device_detach(dev);
        s->rail_off = false;
    } else if (on && !dev->attached) {
        usb_device_attach(dev, &error_abort);
    }
}

void musb_set_ep0_irq(MUSBState *s, bool ungated)
{
    s->ep0_irq_ungated = ungated;
    musb_txrx_irq_update(s);
}

void musb_set_dma(MUSBState *s,
                  void (*request)(void *opaque, int ep, int dir),
                  void *opaque)
{
    s->dma_request = request;
    s->dma_opaque = opaque;
}

void musb_set_size(MUSBState *s, int epnum, int size, int is_tx)
{
    s->ep[epnum].ext_size[!is_tx] = size;
    s->ep[epnum].fifostart[0] = 0;
    s->ep[epnum].fifostart[1] = 0;
    s->ep[epnum].fifolen[0] = 0;
    s->ep[epnum].fifolen[1] = 0;
}

/*
 * Whether a device is on the port: one that is plugged in and attached.
 * A device taken off the bus (usb_device_detach(): its power went,
 * musb_port_power()) stays the port's device, detached.
 */
static bool musb_dev_present(MUSBState *s)
{
    return s->port.dev && s->port.dev->attached;
}

static void musb_session_update(MUSBState *s, int prev_dev, int prev_sess,
                                int dev_now)
{
    int detect_prev = prev_dev && prev_sess;
    int detect = dev_now && s->session;

    if (detect && !detect_prev) {
        /* Let's skip the ID pin sense and VBUS sense formalities and
         * and signal a successful SRP directly.  This should work at least
         * for the Linux driver stack.  */
        musb_intr_set(s, musb_irq_connect, 1);

        if (s->port.dev->speed == USB_SPEED_LOW) {
            s->devctl &= ~MGC_M_DEVCTL_FSDEV;
            s->devctl |= MGC_M_DEVCTL_LSDEV;
        } else {
            s->devctl |= MGC_M_DEVCTL_FSDEV;
            s->devctl &= ~MGC_M_DEVCTL_LSDEV;
        }

        /* A-mode?  */
        s->devctl &= ~MGC_M_DEVCTL_BDEVICE;

        /* Host-mode bit?  */
        s->devctl |= MGC_M_DEVCTL_HM;
#if 1
        musb_vbus_set(s, 1);
#endif
    } else if (!detect && detect_prev) {
#if 1
        musb_vbus_set(s, 0);
#endif
        /* nothing on the line now */
        s->devctl &= ~(MGC_M_DEVCTL_FSDEV | MGC_M_DEVCTL_LSDEV);
    }
}

/* Attach or detach a device on our only port.  */
static void musb_attach(USBPort *port)
{
    MUSBState *s = (MUSBState *) port->opaque;
    Error *err = NULL;

    /*
     * Nothing of a transfer (packets in flight, endpoint timers, FIFO
     * contents) is in the migration stream, so a machine with a device on
     * the port does not migrate; with the port empty it does.
     */
    if (!s->migration_blocker) {
        error_setg(&s->migration_blocker,
                   "musb: USB host state with a device attached is not "
                   "migrated");
        /* Refused only while a migration runs: say so and carry on. */
        if (migrate_add_blocker(&s->migration_blocker, &err) < 0) {
            warn_report_err(err);
        }
    }
    musb_intr_set(s, musb_irq_vbus_request, 1);
    musb_session_update(s, 0, s->session, 1);
}

static void musb_detach(USBPort *port)
{
    MUSBState *s = (MUSBState *) port->opaque;

    musb_async_cancel_device(s, port->dev);
    if (s->migration_blocker && !s->rail_off) {
        migrate_del_blocker(&s->migration_blocker);
    }

    musb_intr_set(s, musb_irq_disconnect, 1);
    musb_session_update(s, 1, s->session, 0);
}

static void musb_child_detach(USBPort *port, USBDevice *child)
{
    MUSBState *s = (MUSBState *) port->opaque;

    musb_async_cancel_device(s, child);
}

static void musb_cb_tick0(void *opaque)
{
    MUSBEndPoint *ep = (MUSBEndPoint *) opaque;

    ep->delayed_cb[0](&ep->packey[0].p, opaque);
}

static void musb_cb_tick1(void *opaque)
{
    MUSBEndPoint *ep = (MUSBEndPoint *) opaque;

    ep->delayed_cb[1](&ep->packey[1].p, opaque);
}

#define musb_cb_tick    (dir ? musb_cb_tick1 : musb_cb_tick0)

/*
 * A frame of the device's speed, in microframes: 1 high speed, else 8.
 * Speed 0 in TXTYPE / RXTYPE is the core's own: the device on the port.
 */
static int musb_frame_uframes(MUSBEndPoint *ep, int dir)
{
    int idx = ep->epnum && dir;
    int speed = ep->type[idx] >> 6;

    if (!speed) {
        USBDevice *dev = ep->musb->port.dev;

        return dev && dev->speed == USB_SPEED_HIGH ? 1 : 8;
    }
    return speed == 1 ? 1 : 8;
}

/*
 * Whether the core asks again after a NAK rather than reporting it.  An
 * interrupt endpoint is polled at its interval for as long as REQPKT
 * stands.  For bulk and control the interval register is the NAK limit
 * (TXINTERVAL / RXINTERVAL, NAKLIMIT0 on EP0): m in 2..16 gives up after
 * 2^(m-1) frames (microframes at high speed) of NAKs and raises the NAK
 * timeout with the endpoint's interrupt, and 0 or 1 never gives up -- the
 * core goes on sending the token with no interrupt at all, which is the
 * case a driver that waits for one forgets (OpenIPC/linux#382: akotg's
 * bulk IN, RXINTERVAL 0).  Isochronous endpoints do not retry.
 */
static bool musb_nak_retry(MUSBEndPoint *ep, int dir)
{
    int idx = ep->epnum && dir;
    int ttype = ep->epnum ? (ep->type[idx] >> 4) & 3 : 0;
    /* NAKLIMIT is 2..16 (2^(m-1) frames); 0 / 1 turn the limit off */
    int m = MIN(ep->interval[idx], 16);
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t frame = musb_frame_uframes(ep, dir) * (NANOSECONDS_PER_SECOND /
                                                    8000);

    if (ep->interrupt[dir]) {
        return true;
    }
    if (ttype == USB_ENDPOINT_XFER_ISOC) {
        return false;
    }
    if (!ep->nak_since[dir]) {
        ep->nak_since[dir] = now;
    }
    if (m < 2 || now - ep->nak_since[dir] < ((int64_t)1 << (m - 1)) * frame) {
        return true;
    }
    ep->nak_since[dir] = 0;
    return false;
}

static void musb_schedule_cb(USBPort *port, USBPacket *packey)
{
    MUSBPacket *p = container_of(packey, MUSBPacket, p);
    MUSBEndPoint *ep = p->ep;
    int dir = p->dir;
    int timeout = 0;

    if (ep->status[dir] == USB_RET_NAK) {
        /*
         * An interrupt endpoint is asked again at its interval; bulk and
         * control in the next (micro)frame (musb_nak_retry()).
         */
        timeout = ep->interrupt[dir] ? MAX(ep->timeout[dir], 1)
                                     : musb_frame_uframes(ep, dir);
    } else if (ep->interrupt[dir]) {
        timeout = 8;
    } else {
        musb_cb_tick(ep);
        return;
    }

    if (!ep->intv_timer[dir])
        ep->intv_timer[dir] = timer_new_ns(QEMU_CLOCK_VIRTUAL, musb_cb_tick, ep);

    timer_mod(ep->intv_timer[dir], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                   muldiv64(timeout, NANOSECONDS_PER_SECOND, 8000));
}

/*
 * A packet the device completed later (USB_RET_ASYNC: usb-storage's data
 * and status stages): its outcome is the packet's own, not the length
 * musb_packet() set it out with, so a 13-byte CSW is not reported as a
 * full 512-byte packet.
 */
static void musb_async_complete(USBPort *port, USBPacket *packey)
{
    MUSBPacket *p = container_of(packey, MUSBPacket, p);

    p->ep->status[p->dir] = packey->status == USB_RET_SUCCESS ?
                            packey->actual_length : packey->status;
    musb_schedule_cb(port, packey);
}

static int musb_timeout(int ttype, int speed, int val)
{
#if 1
    return val << 3;
#endif

    switch (ttype) {
    case USB_ENDPOINT_XFER_CONTROL:
        if (val < 2)
            return 0;
        else if (speed == USB_SPEED_HIGH)
            return 1 << (val - 1);
        else
            return 8 << (val - 1);

    case USB_ENDPOINT_XFER_INT:
        if (speed == USB_SPEED_HIGH)
            if (val < 2)
                return 0;
            else
                return 1 << (val - 1);
        else
            return val << 3;

    case USB_ENDPOINT_XFER_BULK:
    case USB_ENDPOINT_XFER_ISOC:
        if (val < 2)
            return 0;
        else if (speed == USB_SPEED_HIGH)
            return 1 << (val - 1);
        else
            return 8 << (val - 1);
        /* TODO: what with low-speed Bulk and Isochronous?  */
    }

    hw_error("bad interval\n");
}

/* Bytes of FIFO RAM from the start of an endpoint's FIFO to its end. */
static int musb_fifo_room(MUSBEndPoint *ep, int dir)
{
    return sizeof(ep->musb->buf) - (ep->buf[dir] - ep->musb->buf);
}

/*
 * The size of an endpoint's FIFO, one packet's room: EP0's is 64 bytes;
 * the others' 512 until TXFIFOSZ / RXFIFOSZ size them (8 << SZ, bits 3:0),
 * and never past the end of FIFO RAM.
 */
static int musb_fifo_cap(MUSBEndPoint *ep, int dir)
{
    int idx = ep->epnum && dir;
    int cap = !ep->epnum ? 64 :
              ep->fifosz[idx] ? 8 << MIN(ep->fifosz[idx] & 0xf, 9) : 512;

    return MIN(cap, musb_fifo_room(ep, idx));
}

static void musb_packet(MUSBState *s, MUSBEndPoint *ep,
                int epnum, int pid, int len, USBCallback cb, int dir)
{
    USBDevice *dev;
    USBEndpoint *uep;
    int idx = epnum && dir;
    int id;
    int ttype;

    /* ep->type[0,1] contains:
     * in bits 7:6 the speed (0 - invalid, 1 - high, 2 - full, 3 - slow)
     * in bits 5:4 the transfer type (BULK / INT)
     * in bits 3:0 the EP num
     */
    ttype = epnum ? (ep->type[idx] >> 4) & 3 : 0;

    ep->timeout[dir] = musb_timeout(ttype,
                    ep->type[idx] >> 6, ep->interval[idx]);
    ep->interrupt[dir] = ttype == USB_ENDPOINT_XFER_INT;
    ep->delayed_cb[dir] = cb;

    /* A wild guess on the FADDR semantics... */
    ep->packey[dir].ep = ep;
    ep->packey[dir].dir = dir;
    dev = usb_find_device(&s->port,
                          s->single_point ? s->faddr : ep->faddr[idx]);
    if (dev == NULL) {
        /*
         * Nobody answers at that address: the transaction fails as the
         * core's do after their retries (H_ERROR and the endpoint's
         * interrupt), and its FIFO state is reset.
         */
        ep->status[dir] = USB_RET_NODEV;
        cb(&ep->packey[dir].p, ep);
        return;
    }
    len = MIN(len, musb_fifo_room(ep, idx));
    uep = usb_ep_get(dev, pid, ep->type[idx] & 0xf);
    id = pid | (dev->addr << 16) | (uep->nr << 8);
    usb_packet_setup(&ep->packey[dir].p, pid, uep, 0, id, false, true);
    usb_packet_addbuf(&ep->packey[dir].p, ep->buf[idx], len);

    usb_handle_packet(dev, &ep->packey[dir].p);

    if (ep->packey[dir].p.status == USB_RET_ASYNC) {
        usb_device_flush_ep_queue(dev, uep);
        ep->status[dir] = len;
        return;
    }

    if (ep->packey[dir].p.status == USB_RET_SUCCESS) {
        ep->status[dir] = ep->packey[dir].p.actual_length;
    } else {
        ep->status[dir] = ep->packey[dir].p.status;
    }
    musb_schedule_cb(&s->port, &ep->packey[dir].p);
}

static void musb_tx_packet_complete(USBPacket *packey, void *opaque)
{
    /* Unfortunately we can't use packey->devep because that's the remote
     * endpoint number and may be different than our local.  */
    MUSBEndPoint *ep = (MUSBEndPoint *) opaque;
    int epnum = ep->epnum;
    MUSBState *s = ep->musb;

    if (ep->status[0] == USB_RET_NAK && musb_nak_retry(ep, 0)) {
        /* TXPKTRDY stays set: the core sends the packet again */
        musb_packet(s, ep, epnum, packey->pid, packey->iov.size,
                    musb_tx_packet_complete, 0);
        return;
    }
    if (ep->status[0] != USB_RET_NAK) {
        ep->nak_since[0] = 0;
    }

    ep->fifostart[0] = 0;
    ep->fifolen[0] = 0;
#ifdef CLEAR_NAK
    if (ep->status[0] != USB_RET_NAK) {
#endif
        if (epnum)
            ep->csr[0] &= ~(MGC_M_TXCSR_FIFONOTEMPTY | MGC_M_TXCSR_TXPKTRDY);
        else
            ep->csr[0] &= ~MGC_M_CSR0_TXPKTRDY;
#ifdef CLEAR_NAK
    }
#endif

    /* Clear all of the error bits first */
    if (epnum)
        ep->csr[0] &= ~(MGC_M_TXCSR_H_ERROR | MGC_M_TXCSR_H_RXSTALL |
                        MGC_M_TXCSR_H_NAKTIMEOUT);
    else
        ep->csr[0] &= ~(MGC_M_CSR0_H_ERROR | MGC_M_CSR0_H_RXSTALL |
                        MGC_M_CSR0_H_NAKTIMEOUT | MGC_M_CSR0_H_NO_PING);

    if (ep->status[0] == USB_RET_STALL) {
        /* Command not supported by target! */
        ep->status[0] = 0;

        if (epnum)
            ep->csr[0] |= MGC_M_TXCSR_H_RXSTALL;
        else
            ep->csr[0] |= MGC_M_CSR0_H_RXSTALL;
    }

    if (ep->status[0] == USB_RET_NAK) {
        /* the NAK limit ran out (musb_nak_retry()) */
        ep->status[0] = 0;

        if (epnum)
            ep->csr[0] |= MGC_M_TXCSR_H_NAKTIMEOUT;
        else
            ep->csr[0] |= MGC_M_CSR0_H_NAKTIMEOUT;
    }

    if (ep->status[0] < 0) {
        if (ep->status[0] == USB_RET_BABBLE)
            musb_intr_set(s, musb_irq_rst_babble, 1);

        /* Pretend we've tried three times already and failed (in
         * case of USB_TOKEN_SETUP).  */
        if (epnum)
            ep->csr[0] |= MGC_M_TXCSR_H_ERROR;
        else
            ep->csr[0] |= MGC_M_CSR0_H_ERROR;

        ep->dma_tx = false;
        musb_tx_intr_set(s, epnum, 1);
        return;
    }
    /* TODO: check len for over/underruns of an OUT packet?  */

#ifdef SETUPLEN_HACK
    if (!epnum && ep->packey[0].pid == USB_TOKEN_SETUP)
        s->setup_len = ep->packey[0].data[6];
#endif

    /*
     * A packet the DMA put in the FIFO (DMA request mode 1, AUTOSET): the
     * FIFO is free again, which is the DMA's request for the next, and no
     * interrupt.  The DMA controller interrupts at the end of its count.
     */
    if (ep->dma_tx && !(ep->csr[0] & (MGC_M_TXCSR_H_RXSTALL |
                                      MGC_M_TXCSR_H_NAKTIMEOUT))) {
        ep->dma_tx = false;
        if (s->dma_request) {
            s->dma_request(s->dma_opaque, epnum, 0);
        }
        return;
    }
    ep->dma_tx = false;
    musb_tx_intr_set(s, epnum, 1);
}

static void musb_rx_packet_complete(USBPacket *packey, void *opaque)
{
    /* Unfortunately we can't use packey->devep because that's the remote
     * endpoint number and may be different than our local.  */
    MUSBEndPoint *ep = (MUSBEndPoint *) opaque;
    int epnum = ep->epnum;
    MUSBState *s = ep->musb;

    if (ep->status[1] == USB_RET_NAK && musb_nak_retry(ep, 1)) {
        /* REQPKT stays set: the core sends the IN token again */
        musb_packet(s, ep, epnum, USB_TOKEN_IN, packey->iov.size,
                    musb_rx_packet_complete, 1);
        return;
    }
    if (ep->status[1] != USB_RET_NAK) {
        ep->nak_since[1] = 0;
    }

    ep->fifostart[1] = 0;
    ep->fifolen[1] = 0;

#ifdef CLEAR_NAK
    if (ep->status[1] != USB_RET_NAK) {
#endif
        ep->csr[1] &= ~MGC_M_RXCSR_H_REQPKT;
        if (!epnum)
            ep->csr[0] &= ~MGC_M_CSR0_H_REQPKT;
#ifdef CLEAR_NAK
    }
#endif

    /* Clear all of the imaginable error bits first */
    ep->csr[1] &= ~(MGC_M_RXCSR_H_ERROR | MGC_M_RXCSR_H_RXSTALL |
                    MGC_M_RXCSR_DATAERROR);
    if (!epnum)
        ep->csr[0] &= ~(MGC_M_CSR0_H_ERROR | MGC_M_CSR0_H_RXSTALL |
                        MGC_M_CSR0_H_NAKTIMEOUT | MGC_M_CSR0_H_NO_PING);

    if (ep->status[1] == USB_RET_STALL) {
        ep->status[1] = 0;

        ep->csr[1] |= MGC_M_RXCSR_H_RXSTALL;
        if (!epnum)
            ep->csr[0] |= MGC_M_CSR0_H_RXSTALL;
    }

    if (ep->status[1] == USB_RET_NAK) {
        /*
         * The NAK limit ran out (musb_nak_retry()): NAK timeout on bulk,
         * data error on isochronous -- the same bit.
         */
        ep->status[1] = 0;

        ep->csr[1] |= MGC_M_RXCSR_DATAERROR;
        if (!epnum)
            ep->csr[0] |= MGC_M_CSR0_H_NAKTIMEOUT;
    }

    if (ep->status[1] < 0) {
        if (ep->status[1] == USB_RET_BABBLE) {
            musb_intr_set(s, musb_irq_rst_babble, 1);
            return;
        }

        /* Pretend we've tried three times already and failed (in
         * case of a control transfer).  */
        ep->csr[1] |= MGC_M_RXCSR_H_ERROR;
        if (!epnum)
            ep->csr[0] |= MGC_M_CSR0_H_ERROR;

        musb_rx_intr_set(s, epnum, 1);
        return;
    }
    /* TODO: check len for over/underruns of an OUT packet?  */
    /* TODO: perhaps make use of e->ext_size[1] here.  */

    if (!(ep->csr[1] & (MGC_M_RXCSR_H_RXSTALL | MGC_M_RXCSR_DATAERROR))) {
        ep->csr[1] |= MGC_M_RXCSR_FIFOFULL | MGC_M_RXCSR_RXPKTRDY;
        if (!epnum)
            ep->csr[0] |= MGC_M_CSR0_RXPKTRDY;

        ep->rxcount = ep->status[1]; /* XXX: MIN(packey->len, ep->maxp[1]); */
        /* a block of RQPKTCOUNT packets, which a short one ends */
        if (ep->rxcount < (ep->maxp[1] & 0x7ff)) {
            ep->reqpkt_count = 0;
        } else if (ep->reqpkt_count) {
            ep->reqpkt_count--;
        }
        /*
         * DMA request mode 1: a max-size packet is the DMA's, and raises
         * no interrupt; a short one (the end of a transfer) interrupts.
         */
        if (epnum && s->dma_request &&
            (ep->csr[1] & (MGC_M_RXCSR_DMAENAB | MGC_M_RXCSR_DMAMODE)) ==
                (MGC_M_RXCSR_DMAENAB | MGC_M_RXCSR_DMAMODE) &&
            ep->rxcount && ep->rxcount == (ep->maxp[1] & 0x7ff)) {
            ep->dma_rx = true;
            s->dma_request(s->dma_opaque, epnum, 1);
            return;
        }
    }

    musb_rx_intr_set(s, epnum, 1);
}

static void musb_async_cancel_device(MUSBState *s, USBDevice *dev)
{
    int ep, dir;

    for (ep = 0; ep < 16; ep++) {
        for (dir = 0; dir < 2; dir++) {
            USBPacket *p = &s->ep[ep].packey[dir].p;

            if (!p->ep || p->ep->dev != dev) {
                continue;
            }
            if (usb_packet_is_inflight(p)) {
                usb_cancel_packet(p);
            }
            /* A completion already scheduled must not report either. */
            if (s->ep[ep].intv_timer[dir]) {
                timer_del(s->ep[ep].intv_timer[dir]);
            }

        }
    }
}

static void musb_tx_rdy(MUSBState *s, int epnum)
{
    MUSBEndPoint *ep = s->ep + epnum;
    int pid;
    int total, valid = 0;
    TRACE("start %d, len %d",  ep->fifostart[0], ep->fifolen[0] );
    ep->fifostart[0] += ep->fifolen[0];
    ep->fifolen[0] = 0;

    /*
     * The packet is what was written to the FIFO since the last one went
     * (the upstream model waited for TXMAXP's worth, a TUSB6010 segment
     * scheme, so a short bulk OUT never left).
     */
    total = ep->fifostart[0];
    if (ep->ext_size[0]) {
        total = ep->ext_size[0];
        ep->ext_size[0] = 0;
        valid = 1;
    }
    (void)valid;

    pid = USB_TOKEN_OUT;
    if (!epnum && (ep->csr[0] & MGC_M_CSR0_H_SETUPPKT)) {
        pid = USB_TOKEN_SETUP;
        if (total != 8) {
            TRACE("illegal SETUPPKT length of %i bytes", total);
        }
        /* Controller should retry SETUP packets three times on errors
         * but it doesn't make sense for us to do that.  */
    }

    musb_packet(s, ep, epnum, pid, total, musb_tx_packet_complete, 0);
}

static void musb_rx_req(MUSBState *s, int epnum)
{
    MUSBEndPoint *ep = s->ep + epnum;
    int total;

    /*
     * Every REQPKT is an IN token to the device.  (The upstream model took
     * one after a short packet for the rest of that packet, so a control
     * transfer's status stage never reached the device: SET_ADDRESS was
     * not applied and the next request went to an address nobody had.)
     */
    /* The driver sets maxp[1] to 64 or less because it knows the hardware
     * FIFO is this deep.  Bigger packets get split in
     * usb_generic_handle_packet but we can also do the splitting locally
     * for performance.  It turns out we can also have a bigger FIFO and
     * ignore the limit set in ep->maxp[1].  The Linux MUSB driver deals
     * OK with single packets of even 32KB and we avoid splitting, however
     * usb_msd.c sometimes sends a packet bigger than what Linux expects
     * (e.g. 8192 bytes instead of 4096) and we get an OVERRUN.  Splitting
     * hides this overrun from Linux.  Up to 4096 everything is fine
     * though.  Currently this is disabled.
     *
     * XXX: mind ep->fifosize.  */
    total = MIN(ep->maxp[1] & 0x3ff, sizeof(s->buf));

#ifdef SETUPLEN_HACK
    /* Why should *we* do that instead of Linux?  */
    if (!epnum) {
        if (ep->packey[0].p.devaddr == 2) {
            total = MIN(s->setup_len, 8);
        } else {
            total = MIN(s->setup_len, 64);
        }
        s->setup_len -= total;
    }
#endif

    musb_packet(s, ep, epnum, USB_TOKEN_IN, total, musb_rx_packet_complete, 1);
}

/*
 * A whole max-size packet has been read out of an endpoint's RX FIFO (by
 * the CPU or the DMA): with AUTOCLEAR that clears RXPKTRDY, and with
 * AUTOREQ the core asks for the next while RQPKTCOUNT lasts.
 */
static void musb_rx_unloaded(MUSBEndPoint *ep)
{
    MUSBState *s = ep->musb;

    if (!ep->epnum || !(ep->csr[1] & MGC_M_RXCSR_RXPKTRDY) ||
        ep->fifolen[1] < (ep->maxp[1] & 0x7ff) ||
        !(ep->csr[1] & MGC_M_RXCSR_AUTOCLEAR)) {
        return;
    }
    ep->csr[1] &= ~(MGC_M_RXCSR_RXPKTRDY | MGC_M_RXCSR_FIFOFULL);
    ep->dma_rx = false;
    ep->fifostart[1] = 0;
    ep->fifolen[1] = 0;
    if ((ep->csr[1] & MGC_M_RXCSR_H_AUTOREQ) && ep->reqpkt_count) {
        ep->csr[1] |= MGC_M_RXCSR_H_REQPKT;
        musb_rx_req(s, ep->epnum);
    }
}

static uint8_t musb_read_fifo(MUSBEndPoint *ep)
{
    uint8_t value;

    if (ep->fifolen[1] >= musb_fifo_cap(ep, 1)) {
        /* We have a FIFO underrun */
        TRACE("EP%d FIFO is now empty, stop reading", ep->epnum);
        return 0x00000000;
    }
    ep->csr[1] &= ~MGC_M_RXCSR_FIFOFULL;
    value=ep->buf[1][ep->fifostart[1] + ep->fifolen[1] ++];
    TRACE("EP%d 0x%02x, %d", ep->epnum, value, ep->fifolen[1] );
    musb_rx_unloaded(ep);
    return value;
}

static void musb_write_fifo(MUSBEndPoint *ep, uint8_t value)
{
    TRACE("EP%d = %02x", ep->epnum, value);
    if (ep->fifostart[0] + ep->fifolen[0] >= musb_fifo_cap(ep, 0)) {
        /* We have a FIFO overrun */
        TRACE("EP%d FIFO is full, stop feeding data", ep->epnum);
        return;
    }
    ep->buf[0][ep->fifostart[0] + ep->fifolen[0] ++] = value;
    ep->csr[0] |= MGC_M_TXCSR_FIFONOTEMPTY;
}

/*
 * The DMA's side of the FIFOs (request mode 1).  The packet waiting for
 * it in endpoint epnum's RX FIFO: its length, or 0 when there is none.
 */
int musb_dma_rx_pending(MUSBState *s, int epnum)
{
    MUSBEndPoint *ep = &s->ep[epnum & 0xf];

    return ep->dma_rx ? ep->rxcount - ep->fifolen[1] : 0;
}

/* Up to len bytes of that packet; reading the last of it unloads it. */
int musb_dma_rx_read(MUSBState *s, int epnum, uint8_t *buf, int len)
{
    MUSBEndPoint *ep = &s->ep[epnum & 0xf];
    int n = MIN(len, musb_dma_rx_pending(s, epnum));
    int i;

    for (i = 0; i < n; i++) {
        buf[i] = musb_read_fifo(ep);
    }
    return n;
}

/*
 * Whether endpoint epnum's TX FIFO takes a packet from the DMA: DMAENAB,
 * DMAMODE and AUTOSET set, and the last packet gone.  Its room in bytes.
 */
int musb_dma_tx_room(MUSBState *s, int epnum)
{
    MUSBEndPoint *ep = &s->ep[epnum & 0xf];
    uint16_t want = MGC_M_TXCSR_DMAENAB | MGC_M_TXCSR_DMAMODE |
                    MGC_M_TXCSR_AUTOSET;

    if (!epnum || (ep->csr[0] & want) != want ||
        (ep->csr[0] & MGC_M_TXCSR_TXPKTRDY) || ep->dma_tx) {
        return 0;
    }
    return MAX((ep->maxp[0] & 0x7ff) - ep->fifolen[0], 0);
}

/* Bytes into that FIFO; at TXMAXP AUTOSET sends the packet. */
void musb_dma_tx_write(MUSBState *s, int epnum, const uint8_t *buf, int len)
{
    MUSBEndPoint *ep = &s->ep[epnum & 0xf];
    int i;

    len = MIN(len, musb_dma_tx_room(s, epnum));
    for (i = 0; i < len; i++) {
        musb_write_fifo(ep, buf[i]);
    }
    if (ep->fifolen[0] && ep->fifolen[0] >= (ep->maxp[0] & 0x7ff)) {
        ep->csr[0] |= MGC_M_TXCSR_TXPKTRDY;
        ep->dma_tx = true;
        musb_tx_rdy(s, epnum);
    }
}

static void musb_ep_frame_cancel(MUSBEndPoint *ep, int dir)
{
    if (ep->intv_timer[dir])
        timer_del(ep->intv_timer[dir]);
    ep->nak_since[dir] = 0;
}

/* Bus control */
static uint8_t musb_busctl_readb(void *opaque, int ep, int addr)
{
    MUSBState *s = (MUSBState *) opaque;

    switch (addr) {
    /* For USB2.0 HS hubs only */
    case MUSB_HDRC_TXHUBADDR:
        return s->ep[ep].haddr[0];
    case MUSB_HDRC_TXHUBPORT:
        return s->ep[ep].hport[0];
    case MUSB_HDRC_RXHUBADDR:
        return s->ep[ep].haddr[1];
    case MUSB_HDRC_RXHUBPORT:
        return s->ep[ep].hport[1];

    default:
        TRACE("unknown register 0x%02x", addr);
        return 0x00;
    };
}

static void musb_busctl_writeb(void *opaque, int ep, int addr, uint8_t value)
{
    MUSBState *s = (MUSBState *) opaque;

    switch (addr) {
    case MUSB_HDRC_TXFUNCADDR:
        s->ep[ep].faddr[0] = value;
        break;
    case MUSB_HDRC_RXFUNCADDR:
        s->ep[ep].faddr[1] = value;
        break;
    case MUSB_HDRC_TXHUBADDR:
        s->ep[ep].haddr[0] = value;
        break;
    case MUSB_HDRC_TXHUBPORT:
        s->ep[ep].hport[0] = value;
        break;
    case MUSB_HDRC_RXHUBADDR:
        s->ep[ep].haddr[1] = value;
        break;
    case MUSB_HDRC_RXHUBPORT:
        s->ep[ep].hport[1] = value;
        break;

    default:
        TRACE("unknown register 0x%02x", addr);
        break;
    };
}

static uint16_t musb_busctl_readh(void *opaque, int ep, int addr)
{
    MUSBState *s = (MUSBState *) opaque;

    switch (addr) {
    case MUSB_HDRC_TXFUNCADDR:
        return s->ep[ep].faddr[0];
    case MUSB_HDRC_RXFUNCADDR:
        return s->ep[ep].faddr[1];

    default:
        return musb_busctl_readb(s, ep, addr) |
                (musb_busctl_readb(s, ep, addr | 1) << 8);
    };
}

static void musb_busctl_writeh(void *opaque, int ep, int addr, uint16_t value)
{
    MUSBState *s = (MUSBState *) opaque;

    switch (addr) {
    case MUSB_HDRC_TXFUNCADDR:
        s->ep[ep].faddr[0] = value;
        break;
    case MUSB_HDRC_RXFUNCADDR:
        s->ep[ep].faddr[1] = value;
        break;

    default:
        musb_busctl_writeb(s, ep, addr, value & 0xff);
        musb_busctl_writeb(s, ep, addr | 1, value >> 8);
    };
}

/* Endpoint control */
static uint16_t musb_ep_readh(void *opaque, int ep, int addr);

static uint8_t musb_ep_readb(void *opaque, int ep, int addr)
{
    MUSBState *s = (MUSBState *) opaque;

    switch (addr) {
    case MUSB_HDRC_TXTYPE:
        return s->ep[ep].type[0];
    case MUSB_HDRC_TXINTERVAL:
        return s->ep[ep].interval[0];
    case MUSB_HDRC_RXTYPE:
        return s->ep[ep].type[1];
    case MUSB_HDRC_RXINTERVAL:
        return s->ep[ep].interval[1];
    case (MUSB_HDRC_FIFOSIZE & ~1):
        return 0x00;
    case MUSB_HDRC_FIFOSIZE:
        return ep ? s->ep[ep].fifosize : s->ep[ep].config;
    case MUSB_HDRC_RXCOUNT:
        return s->ep[ep].rxcount;

    case MUSB_HDRC_TXMAXP ... (MUSB_HDRC_RXCSR + 1):
        /* A byte of a 16-bit register, as ak_hcd reads them. */
        return musb_ep_readh(s, ep, addr & ~1) >> ((addr & 1) * 8);

    default:
        TRACE("unknown register 0x%02x", addr);
        return 0x00;
    };
}

static void musb_ep_writeh(void *opaque, int ep, int addr, uint16_t value);

/*
 * A byte write to one half of TXMAXP, TXCSR, RXMAXP or RXCSR (ak_hcd
 * writes the CSRs a byte at a time): the register is written whole, the
 * other half as it stands, less the bits whose writing starts a
 * transaction, so a write to the high byte does not send a packet again.
 */
static void musb_ep_write_half(MUSBState *s, int ep, int addr, uint8_t value)
{
    int reg = addr & ~1;
    uint16_t cur, kick;

    switch (reg) {
    case MUSB_HDRC_TXMAXP:
        cur = s->ep[ep].maxp[0];
        kick = 0;
        break;
    case MUSB_HDRC_TXCSR:
        cur = s->ep[ep].csr[0];
        kick = ep ? MGC_M_TXCSR_TXPKTRDY
                  : MGC_M_CSR0_TXPKTRDY | MGC_M_CSR0_H_REQPKT;
        break;
    case MUSB_HDRC_RXMAXP:
        cur = s->ep[ep].maxp[1];
        kick = 0;
        break;
    default: /* MUSB_HDRC_RXCSR */
        cur = s->ep[ep].csr[1];
        kick = MGC_M_RXCSR_H_REQPKT;
        break;
    }
    if (addr & 1) {
        musb_ep_writeh(s, ep, reg, value << 8 | (cur & 0xff & ~kick));
    } else {
        musb_ep_writeh(s, ep, reg, (cur & 0xff00 & ~kick) | value);
    }
}

static void musb_ep_writeb(void *opaque, int ep, int addr, uint8_t value)
{
    MUSBState *s = (MUSBState *) opaque;

    switch (addr) {
    case MUSB_HDRC_TXMAXP ... (MUSB_HDRC_RXCSR + 1):
        musb_ep_write_half(s, ep, addr, value);
        break;
    case MUSB_HDRC_TXTYPE:
        s->ep[ep].type[0] = value;
        break;
    case MUSB_HDRC_TXINTERVAL:
        s->ep[ep].interval[0] = value;
        musb_ep_frame_cancel(&s->ep[ep], 0);
        break;
    case MUSB_HDRC_RXTYPE:
        s->ep[ep].type[1] = value;
        break;
    case MUSB_HDRC_RXINTERVAL:
        s->ep[ep].interval[1] = value;
        musb_ep_frame_cancel(&s->ep[ep], 1);
        break;
    case (MUSB_HDRC_FIFOSIZE & ~1):
        break;
    case MUSB_HDRC_FIFOSIZE:
        TRACE("somebody messes with fifosize (now %i bytes)", value);
        s->ep[ep].fifosize = value;
        break;
    default:
        TRACE("unknown register 0x%02x", addr);
        break;
    };
}

static uint16_t musb_ep_readh(void *opaque, int ep, int addr)
{
    MUSBState *s = (MUSBState *) opaque;
    uint16_t ret;

    switch (addr) {
    case MUSB_HDRC_TXMAXP:
        return s->ep[ep].maxp[0];
    case MUSB_HDRC_TXCSR:
        return s->ep[ep].csr[0];
    case MUSB_HDRC_RXMAXP:
        return s->ep[ep].maxp[1];
    case MUSB_HDRC_RXCSR:
        /* AUTOCLEAR acts when a packet is read out (musb_rx_unloaded()) */
        ret = s->ep[ep].csr[1];
        return ret;
    case MUSB_HDRC_RXCOUNT:
        return s->ep[ep].rxcount;

    default:
        return musb_ep_readb(s, ep, addr) |
                (musb_ep_readb(s, ep, addr | 1) << 8);
    };
}

static void musb_ep_writeh(void *opaque, int ep, int addr, uint16_t value)
{
    MUSBState *s = (MUSBState *) opaque;

    switch (addr) {
    case MUSB_HDRC_TXMAXP:
        s->ep[ep].maxp[0] = value;
        break;
    case MUSB_HDRC_TXCSR:
        if (ep) {
            s->ep[ep].csr[0] &= value & 0xa6;
            s->ep[ep].csr[0] |= value & 0xff59;
        } else {
            s->ep[ep].csr[0] &= value & 0x85;
            s->ep[ep].csr[0] |= value & 0xf7a;
        }

        musb_ep_frame_cancel(&s->ep[ep], 0);
        /*
         * EP0's IN (control read) retries on the receive side's timer: a
         * write that drops REQPKT or flushes the FIFO abandons that read,
         * and a retry still armed must not complete it later.
         */
        if (!ep && (!(value & MGC_M_CSR0_H_REQPKT) ||
                    (value & MGC_M_CSR0_FLUSHFIFO))) {
            musb_ep_frame_cancel(&s->ep[0], 1);
        }

        if ((ep && (value & MGC_M_TXCSR_FLUSHFIFO)) ||
                        (!ep && (value & MGC_M_CSR0_FLUSHFIFO))) {
            s->ep[ep].fifolen[0] = 0;
            s->ep[ep].fifostart[0] = 0;
            if (ep)
                s->ep[ep].csr[0] &=
                        ~(MGC_M_TXCSR_FIFONOTEMPTY | MGC_M_TXCSR_TXPKTRDY);
            else
                s->ep[ep].csr[0] &=
                        ~(MGC_M_CSR0_TXPKTRDY | MGC_M_CSR0_RXPKTRDY);
        }
        /* FLUSHFIFO is a strobe; it reads back as 0. */
        s->ep[ep].csr[0] &= ~(ep ? MGC_M_TXCSR_FLUSHFIFO
                                 : MGC_M_CSR0_FLUSHFIFO);
        if (
                        (ep &&
#ifdef CLEAR_NAK
                         (value & MGC_M_TXCSR_TXPKTRDY) &&
                         !(value & MGC_M_TXCSR_H_NAKTIMEOUT)) ||
#else
                         (value & MGC_M_TXCSR_TXPKTRDY)) ||
#endif
                        (!ep &&
#ifdef CLEAR_NAK
                         (value & MGC_M_CSR0_TXPKTRDY) &&
                         !(value & MGC_M_CSR0_H_NAKTIMEOUT)))
#else
                         (value & MGC_M_CSR0_TXPKTRDY)))
#endif
            musb_tx_rdy(s, ep);
        if (!ep &&
                        (value & MGC_M_CSR0_H_REQPKT) &&
#ifdef CLEAR_NAK
                        !(value & (MGC_M_CSR0_H_NAKTIMEOUT |
                                        MGC_M_CSR0_RXPKTRDY)))
#else
                        !(value & MGC_M_CSR0_RXPKTRDY))
#endif
            musb_rx_req(s, ep);
        break;

    case MUSB_HDRC_RXMAXP:
        s->ep[ep].maxp[1] = value;
        break;
    case MUSB_HDRC_RXCSR:
        /*
         * AUTOREQ: clearing RXPKTRDY asks for the next packet while
         * RQPKTCOUNT lasts; a short packet ended the block.
         */
        if (
                (value & MGC_M_RXCSR_H_AUTOREQ) &&
                !(value & MGC_M_RXCSR_RXPKTRDY) &&
                (s->ep[ep].csr[1] & MGC_M_RXCSR_RXPKTRDY) &&
                s->ep[ep].reqpkt_count)
            value |= MGC_M_RXCSR_H_REQPKT;
        if (!(value & MGC_M_RXCSR_RXPKTRDY)) {
            s->ep[ep].dma_rx = false;
        }

        s->ep[ep].csr[1] &= 0x102 | (value & 0x4d);
        s->ep[ep].csr[1] |= value & 0xfeb0;

        musb_ep_frame_cancel(&s->ep[ep], 1);

        if (value & MGC_M_RXCSR_FLUSHFIFO) {
            s->ep[ep].fifolen[1] = 0;
            s->ep[ep].fifostart[1] = 0;
            s->ep[ep].csr[1] &= ~(MGC_M_RXCSR_FIFOFULL | MGC_M_RXCSR_RXPKTRDY);
            /* If double buffering and we have two packets ready, flush
             * only the first one and set up the fifo at the second packet.  */
        }
        s->ep[ep].csr[1] &= ~MGC_M_RXCSR_FLUSHFIFO;  /* a strobe, too */
#ifdef CLEAR_NAK
        if ((value & MGC_M_RXCSR_H_REQPKT) && !(value & MGC_M_RXCSR_DATAERROR))
#else
        if (value & MGC_M_RXCSR_H_REQPKT)
#endif
            musb_rx_req(s, ep);
        break;
    case MUSB_HDRC_RXCOUNT:
        s->ep[ep].rxcount = value;
        break;

    default:
        musb_ep_writeb(s, ep, addr, value & 0xff);
        musb_ep_writeb(s, ep, addr | 1, value >> 8);
    };
}

/* Generic control */
static uint32_t musb_readb(void *opaque, hwaddr addr)
{
    MUSBState *s = (MUSBState *) opaque;
    int ep, i;
    uint8_t ret;

    switch (addr) {
    case MUSB_HDRC_FADDR:
        return s->faddr;
    case MUSB_HDRC_POWER:
        return s->power;
    case MUSB_HDRC_INTRUSB:
        ret = s->intr;
        for (i = 0; i < sizeof(ret) * 8; i ++)
            if (ret & (1 << i))
                musb_intr_set(s, i, 0);
        return ret;
    case MUSB_HDRC_INTRUSBE:
        return s->mask;
    case MUSB_HDRC_INDEX:
        return s->idx;
    case MUSB_HDRC_TESTMODE:
        return 0x00;

    case MUSB_HDRC_EP_IDX ... (MUSB_HDRC_EP_IDX + 0xf):
        return musb_ep_readb(s, s->idx, addr & 0xf);

    case MUSB_HDRC_DEVCTL:
        return s->devctl;

    case MUSB_HDRC_TXFIFOSZ:
        return s->ep[s->idx].fifosz[0];
    case MUSB_HDRC_RXFIFOSZ:
        return s->ep[s->idx].fifosz[1];
    case MUSB_HDRC_VCTRL:
        /* TODO */
        return 0x00;

    case MUSB_HDRC_HWVERS:
        return (1 << 10) | 400;

    case (MUSB_HDRC_VCTRL | 1):
    case (MUSB_HDRC_HWVERS | 1):
    case (MUSB_HDRC_DEVCTL | 1):
        return 0x00;

    case MUSB_HDRC_BUSCTL ... (MUSB_HDRC_BUSCTL + 0x7f):
        ep = (addr >> 3) & 0xf;
        return musb_busctl_readb(s, ep, addr & 0x7);

    case MUSB_HDRC_EP ... (MUSB_HDRC_EP + 0xff):
        ep = (addr >> 4) & 0xf;
        return musb_ep_readb(s, ep, addr & 0xf);

    case MUSB_HDRC_FIFO ... (MUSB_HDRC_FIFO + 0x3f):
        ep = ((addr - MUSB_HDRC_FIFO) >> 2) & 0xf;
        return musb_read_fifo(s->ep + ep);

    default:
        TRACE("unknown register 0x%02x", (int) addr);
        return 0x00;
    };
}

static void musb_writeb(void *opaque, hwaddr addr, uint32_t value)
{
    MUSBState *s = (MUSBState *) opaque;
    int ep;

    switch (addr) {
    case MUSB_HDRC_FADDR:
        s->faddr = value & 0x7f;
        break;
    case MUSB_HDRC_POWER:
        s->power = (value & 0xef) | (s->power & 0x10);
        /* MGC_M_POWER_RESET is also read-only in Peripheral Mode */
        if ((value & MGC_M_POWER_RESET) && musb_dev_present(s)) {
            usb_device_reset(s->port.dev);
            /* Negotiate high-speed operation if MGC_M_POWER_HSENAB is set.  */
            if ((value & MGC_M_POWER_HSENAB) &&
                            s->port.dev->speed == USB_SPEED_HIGH)
                s->power |= MGC_M_POWER_HSMODE; /* Success */
            /* Restart frame counting.  */
        }
        if (value & MGC_M_POWER_SUSPENDM) {
            /* When all transfers finish, suspend and if MGC_M_POWER_ENSUSPEND
             * is set, also go into low power mode.  Frame counting stops.  */
            /* XXX: Cleared when the interrupt register is read */
        }
        if (value & MGC_M_POWER_RESUME) {
            /* Wait 20ms and signal resuming on the bus.  Frame counting
             * restarts.  */
        }
        break;
    case MUSB_HDRC_INTRUSB:
        break;
    case MUSB_HDRC_INTRUSBE:
        s->mask = value & 0xff;
        musb_usb_irq_update(s);
        break;
    case MUSB_HDRC_INDEX:
        s->idx = value & 0xf;
        break;
    case MUSB_HDRC_TESTMODE:
        break;

    case MUSB_HDRC_EP_IDX ... (MUSB_HDRC_EP_IDX + 0xf):
        musb_ep_writeb(s, s->idx, addr & 0xf, value);
        break;

    case MUSB_HDRC_DEVCTL:
        s->session = !!(value & MGC_M_DEVCTL_SESSION);
        musb_session_update(s,
                        musb_dev_present(s),
                        !!(s->devctl & MGC_M_DEVCTL_SESSION),
                        musb_dev_present(s));

        /* It seems this is the only R/W bit in this register?  */
        s->devctl &= ~MGC_M_DEVCTL_SESSION;
        s->devctl |= value & MGC_M_DEVCTL_SESSION;
        break;

    case MUSB_HDRC_TXFIFOSZ:
        s->ep[s->idx].fifosz[0] = value & 0x1f;
        break;
    case MUSB_HDRC_RXFIFOSZ:
        s->ep[s->idx].fifosz[1] = value & 0x1f;
        break;
    case MUSB_HDRC_VCTRL:
        /* TODO */
        break;

    case (MUSB_HDRC_VCTRL | 1):
    case (MUSB_HDRC_DEVCTL | 1):
        break;

    case MUSB_HDRC_BUSCTL ... (MUSB_HDRC_BUSCTL + 0x7f):
        ep = (addr >> 3) & 0xf;
        musb_busctl_writeb(s, ep, addr & 0x7, value);
        break;

    case MUSB_HDRC_EP ... (MUSB_HDRC_EP + 0xff):
        ep = (addr >> 4) & 0xf;
        musb_ep_writeb(s, ep, addr & 0xf, value);
        break;

    case MUSB_HDRC_FIFO ... (MUSB_HDRC_FIFO + 0x3f):
        ep = ((addr - MUSB_HDRC_FIFO) >> 2) & 0xf;
        musb_write_fifo(s->ep + ep, value & 0xff);
        break;

    default:
        TRACE("unknown register 0x%02x", (int) addr);
        break;
    };
}

static uint32_t musb_readh(void *opaque, hwaddr addr)
{
    MUSBState *s = (MUSBState *) opaque;
    int ep, i;
    uint16_t ret;

    switch (addr) {
    case MUSB_HDRC_INTRTX:
        ret = s->tx_intr;
        /* Auto clear */
        for (i = 0; i < sizeof(ret) * 8; i ++)
            if (ret & (1 << i))
                musb_tx_intr_set(s, i, 0);
        return ret;
    case MUSB_HDRC_INTRRX:
        ret = s->rx_intr;
        /* Auto clear */
        for (i = 0; i < sizeof(ret) * 8; i ++)
            if (ret & (1 << i))
                musb_rx_intr_set(s, i, 0);
        return ret;
    case MUSB_HDRC_INTRTXE:
        return s->tx_mask;
    case MUSB_HDRC_INTRRXE:
        return s->rx_mask;

    case MUSB_HDRC_FRAME:
        /* TODO */
        return 0x0000;
    case MUSB_HDRC_TXFIFOADDR:
        return s->ep[s->idx].fifoaddr[0];
    case MUSB_HDRC_RXFIFOADDR:
        return s->ep[s->idx].fifoaddr[1];

    case MUSB_HDRC_EP_IDX ... (MUSB_HDRC_EP_IDX + 0xf):
        return musb_ep_readh(s, s->idx, addr & 0xf);

    case MUSB_HDRC_BUSCTL ... (MUSB_HDRC_BUSCTL + 0x7f):
        ep = (addr >> 3) & 0xf;
        return musb_busctl_readh(s, ep, addr & 0x7);

    case MUSB_HDRC_EP ... (MUSB_HDRC_EP + 0xff):
        ep = (addr >> 4) & 0xf;
        return musb_ep_readh(s, ep, addr & 0xf);

    case MUSB_HDRC_FIFO ... (MUSB_HDRC_FIFO + 0x3f):
        ep = ((addr - MUSB_HDRC_FIFO) >> 2) & 0xf;
        /* One byte after the other, the first in the low byte. */
        i = musb_read_fifo(s->ep + ep);
        return i | musb_read_fifo(s->ep + ep) << 8;

    case MUSB_HDRC_RQPKTCOUNT ... (MUSB_HDRC_RQPKTCOUNT + 0x3f):
        return s->ep[((addr - MUSB_HDRC_RQPKTCOUNT) >> 2) & 0xf].reqpkt_count;

    default:
        return musb_readb(s, addr) | (musb_readb(s, addr | 1) << 8);
    };
}

static void musb_writeh(void *opaque, hwaddr addr, uint32_t value)
{
    MUSBState *s = (MUSBState *) opaque;
    int ep;

    switch (addr) {
    case MUSB_HDRC_INTRTXE:
        s->tx_mask = value;
        musb_txrx_irq_update(s);
        /* XXX: the masks seem to apply on the raising edge like with
         * edge-triggered interrupts, thus no need to update.  I may be
         * wrong though.  */
        break;
    case MUSB_HDRC_INTRRXE:
        s->rx_mask = value;
        musb_txrx_irq_update(s);
        break;

    case MUSB_HDRC_FRAME:
        /* TODO */
        break;
    case MUSB_HDRC_TXFIFOADDR:
        s->ep[s->idx].fifoaddr[0] = value;
        s->ep[s->idx].buf[0] =
                s->buf + ((value << 3) & 0x7fff);
        break;
    case MUSB_HDRC_RXFIFOADDR:
        s->ep[s->idx].fifoaddr[1] = value;
        s->ep[s->idx].buf[1] =
                s->buf + ((value << 3) & 0x7fff);
        break;

    case MUSB_HDRC_EP_IDX ... (MUSB_HDRC_EP_IDX + 0xf):
        musb_ep_writeh(s, s->idx, addr & 0xf, value);
        break;

    case MUSB_HDRC_BUSCTL ... (MUSB_HDRC_BUSCTL + 0x7f):
        ep = (addr >> 3) & 0xf;
        musb_busctl_writeh(s, ep, addr & 0x7, value);
        break;

    case MUSB_HDRC_EP ... (MUSB_HDRC_EP + 0xff):
        ep = (addr >> 4) & 0xf;
        musb_ep_writeh(s, ep, addr & 0xf, value);
        break;

    case MUSB_HDRC_FIFO ... (MUSB_HDRC_FIFO + 0x3f):
        ep = ((addr - MUSB_HDRC_FIFO) >> 2) & 0xf;
        musb_write_fifo(s->ep + ep, value & 0xff);
        musb_write_fifo(s->ep + ep, (value >> 8) & 0xff);
        break;

    case MUSB_HDRC_RQPKTCOUNT ... (MUSB_HDRC_RQPKTCOUNT + 0x3f):
        s->ep[((addr - MUSB_HDRC_RQPKTCOUNT) >> 2) & 0xf].reqpkt_count = value;
        break;

    default:
        musb_writeb(s, addr, value & 0xff);
        musb_writeb(s, addr | 1, value >> 8);
    };
}

static uint32_t musb_readw(void *opaque, hwaddr addr)
{
    MUSBState *s = (MUSBState *) opaque;
    int ep;

    switch (addr) {
    case MUSB_HDRC_FIFO ... (MUSB_HDRC_FIFO + 0x3f):
        ep = ((addr - MUSB_HDRC_FIFO) >> 2) & 0xf;
        {
            uint32_t v = 0;
            int b;

            /* One byte after the other, the first in the low byte. */
            for (b = 0; b < 4; b++) {
                v |= (uint32_t)musb_read_fifo(s->ep + ep) << (8 * b);
            }
            return v;
        }
    default:
        return musb_readh(s, addr) | musb_readh(s, addr + 2) << 16;
    };
}

static void musb_writew(void *opaque, hwaddr addr, uint32_t value)
{
    MUSBState *s = (MUSBState *) opaque;
    int ep;

    switch (addr) {
    case MUSB_HDRC_FIFO ... (MUSB_HDRC_FIFO + 0x3f):
        ep = ((addr - MUSB_HDRC_FIFO) >> 2) & 0xf;
        musb_write_fifo(s->ep + ep, value & 0xff);
        musb_write_fifo(s->ep + ep, (value >> 8 ) & 0xff);
        musb_write_fifo(s->ep + ep, (value >> 16) & 0xff);
        musb_write_fifo(s->ep + ep, (value >> 24) & 0xff);
            break;
    default:
        /* As two halfwords: ak_hcd sets TXFIFOADDR and RXFIFOADDR at once. */
        musb_writeh(s, addr, value & 0xffff);
        musb_writeh(s, addr + 2, value >> 16);
        break;
    };
}

MUSBReadFunc * const musb_read[] = {
    musb_readb,
    musb_readh,
    musb_readw,
};

MUSBWriteFunc * const musb_write[] = {
    musb_writeb,
    musb_writeh,
    musb_writew,
};
