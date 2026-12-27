/*
 * AIC8800 USB Wi-Fi device (AICSemi), minimal model for the OpenIPC
 * aic8800 driver (aic_load_fw + aic8800_fdrv).
 *
 * Stage 1: VID 0xA69C, PID 0x8D80 (loader).  The driver uploads firmware
 * with DBG_MEM_BLOCK_WRITE_REQ messages over bulk OUT; the model acks each
 * with DBG_MEM_BLOCK_WRITE_CFM over bulk IN.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/queue.h"
#include "qemu/timer.h"
#include "hw/qdev-properties.h"
#include "hw/usb.h"
#include "hw/usb/desc.h"
#include "qom/object.h"

#define TYPE_AIC8800_WIFI "aic8800-wifi"
OBJECT_DECLARE_SIMPLE_TYPE(Aic8800State, AIC8800_WIFI)

#define AIC_VID             0xA69C
#define AIC_PID_LOADER      0x8D80
#define AIC_PID_MAIN        0x8d81

#define EP_IN               1
#define EP_OUT              2

/* LMAC message ids: LMAC_FIRST_MSG(TASK_DBG) = TASK_DBG << 10 = 1024 */
#define DBG_BASE                    1024
#define DBG_MEM_READ_REQ            (DBG_BASE + 0)
#define DBG_MEM_READ_CFM            (DBG_BASE + 1)
#define DBG_MEM_WRITE_REQ           (DBG_BASE + 2)
#define DBG_MEM_WRITE_CFM           (DBG_BASE + 3)
#define DBG_MEM_BLOCK_WRITE_REQ     (DBG_BASE + 11)
#define DBG_MEM_BLOCK_WRITE_CFM     (DBG_BASE + 12)
#define DBG_START_APP_REQ           (DBG_BASE + 13)
#define DBG_START_APP_CFM           (DBG_BASE + 14)
#define DBG_MEM_MASK_WRITE_REQ      (DBG_BASE + 17)
#define DBG_MEM_MASK_WRITE_CFM      (DBG_BASE + 18)

#define MM_BASE                     0
#define MM_RESET_REQ                (MM_BASE + 0)
#define MM_RESET_CFM                (MM_BASE + 1)
#define MM_VERSION_REQ              (MM_BASE + 4)
#define MM_VERSION_CFM              (MM_BASE + 5)
#define MM_SET_RF_CALIB_REQ         (MM_BASE + 105)
#define MM_SET_RF_CALIB_CFM         (MM_BASE + 106)
#define MM_GET_MAC_ADDR_REQ         (MM_BASE + 115)
#define MM_GET_MAC_ADDR_CFM         (MM_BASE + 116)
#define MM_SET_TXPWR_IDX_LVL_REQ    (MM_BASE + 119)
#define MM_SET_TXPWR_IDX_LVL_CFM    (MM_BASE + 120)
#define MM_SET_STACK_START_REQ      (MM_BASE + 123)
#define MM_SET_STACK_START_CFM      (MM_BASE + 124)
#define MM_START_REQ                (MM_BASE + 2)
#define MM_START_CFM                (MM_BASE + 3)
#define MM_ADD_IF_REQ               (MM_BASE + 6)
#define MM_ADD_IF_CFM               (MM_BASE + 7)
#define SCANU_START_REQ             4096
#define SCANU_START_CFM_ADDTIONAL   4105
#define SCANU_RESULT_IND            4100
#define SCANU_START_CFM             4097
#define SM_CONNECT_REQ              6144
#define SM_CONNECT_CFM              6145
#define SM_CONNECT_IND              6146

#define USB_TYPE_CFG                0x10
#define USB_TYPE_CFG_CMD_RSP        0x11
#define TX_HDR_LEN                  8   /* len(2) type(1) pad(1) dummy(4) */
#define E2A_HDR_LEN                 12  /* id,dest,src,param_len,pattern */
#define FRAME_HDR_LEN               4

typedef struct AicMsg {
    QSIMPLEQ_ENTRY(AicMsg) next;
    uint8_t *data;
    size_t len;
} AicMsg;

struct Aic8800State {
    USBDevice dev;
    USBDesc desc;

    QSIMPLEQ_HEAD(, AicMsg) rxq;
    size_t rxq_bytes;
    bool trace;
    uint32_t block_writes;
    uint16_t pid;
    QEMUTimer *reenum_timer;
};

static const USBDescStrings aic_strings = {
    [1] = "AICSemi",
    [2] = "AIC8800 USB Wi-Fi",
    [3] = "1",
};

#define AIC_IFACE(mps) {                                        \
    .bInterfaceNumber   = 0,                                    \
    .bNumEndpoints      = 4,                                    \
    .bInterfaceClass    = USB_CLASS_VENDOR_SPEC,                \
    .bInterfaceSubClass = 0xff,                                 \
    .bInterfaceProtocol = 0xff,                                 \
    .eps = (USBDescEndpoint[]) {                                \
        { .bEndpointAddress = USB_DIR_IN | 1,                   \
          .bmAttributes     = USB_ENDPOINT_XFER_BULK,           \
          .wMaxPacketSize   = mps },                            \
        { .bEndpointAddress = USB_DIR_OUT | 1,                  \
          .bmAttributes     = USB_ENDPOINT_XFER_BULK,           \
          .wMaxPacketSize   = mps },                            \
        { .bEndpointAddress = USB_DIR_IN | 2,                   \
          .bmAttributes     = USB_ENDPOINT_XFER_BULK,           \
          .wMaxPacketSize   = mps },                            \
        { .bEndpointAddress = USB_DIR_OUT | 2,                  \
          .bmAttributes     = USB_ENDPOINT_XFER_BULK,           \
          .wMaxPacketSize   = mps },                            \
    },                                                          \
}

#define AIC_IFACE_DUMMY(n, cls, sub, proto) {                   \
    .bInterfaceNumber   = (n),                                  \
    .bNumEndpoints      = 0,                                    \
    .bInterfaceClass    = (cls),                                \
    .bInterfaceSubClass = (sub),                                \
    .bInterfaceProtocol = (proto),                              \
}

static const USBDescIface aic_ifaces_full[] = {
    AIC_IFACE(64),
    AIC_IFACE_DUMMY(1, 0xe0, 0x01, 0x01),
    AIC_IFACE_DUMMY(2, 0xff, 0xff, 0xff),
};

static const USBDescIface aic_ifaces_high[] = {
    AIC_IFACE(512),
    AIC_IFACE_DUMMY(1, 0xe0, 0x01, 0x01),
    AIC_IFACE_DUMMY(2, 0xff, 0xff, 0xff),
};

static const USBDescConfig aic_conf_full = {
    .bNumInterfaces      = 3,
    .bConfigurationValue = 1,
    .bmAttributes        = USB_CFG_ATT_ONE,
    .bMaxPower           = 250,
    .nif = 3,
    .ifs = aic_ifaces_full,
};

static const USBDescConfig aic_conf_high = {
    .bNumInterfaces      = 3,
    .bConfigurationValue = 1,
    .bmAttributes        = USB_CFG_ATT_ONE,
    .bMaxPower           = 250,
    .nif = 3,
    .ifs = aic_ifaces_high,
};

static const USBDescDevice aic_dev_full = {
    .bcdUSB = 0x0200,
    .bMaxPacketSize0 = 64,
    .bNumConfigurations = 1,
    .confs = &aic_conf_full,
};

static const USBDescDevice aic_dev_high = {
    .bcdUSB = 0x0200,
    .bMaxPacketSize0 = 64,
    .bNumConfigurations = 1,
    .confs = &aic_conf_high,
};

static const USBDesc aic_desc = {
    .id = {
        .idVendor      = AIC_VID,
        .idProduct     = AIC_PID_LOADER,
        .bcdDevice     = 0x0100,
        .iManufacturer = 1,
        .iProduct      = 2,
        .iSerialNumber = 3,
    },
    .full = &aic_dev_full,
    .high = &aic_dev_high,
    .str  = aic_strings,
};

/* A guest that sends requests and never reads bulk IN would otherwise grow
 * the queue without bound: drop responses past this many queued bytes. */
#define AIC_RXQ_MAX (256 * 1024)

static void aic_queue(Aic8800State *s, const uint8_t *data, size_t len)
{
    AicMsg *m;

    if (s->rxq_bytes + len > AIC_RXQ_MAX) {
        return;
    }
    m = g_new0(AicMsg, 1);
    m->data = g_memdup2(data, len);
    m->len = len;
    s->rxq_bytes += len;
    QSIMPLEQ_INSERT_TAIL(&s->rxq, m, next);
    usb_wakeup(usb_ep_get(&s->dev, USB_TOKEN_IN, 1), 0);
    usb_wakeup(usb_ep_get(&s->dev, USB_TOKEN_IN, 2), 0);
}

static void aic_cfm(Aic8800State *s, uint16_t id,
                    const uint8_t *param, size_t param_len)
{
    size_t pkt = E2A_HDR_LEN + param_len;
    size_t total = FRAME_HDR_LEN + pkt;
    uint8_t *buf = g_malloc0(total);

    stw_le_p(buf + 0, pkt);
    buf[2] = USB_TYPE_CFG_CMD_RSP;
    buf[3] = 0;
    stw_le_p(buf + 4, id);
    stw_le_p(buf + 6, 0);
    stw_le_p(buf + 8, 0);
    stw_le_p(buf + 10, param_len);
    stl_le_p(buf + 12, 0);              /* pattern */
    if (param_len) {
        memcpy(buf + FRAME_HDR_LEN + E2A_HDR_LEN, param, param_len);
    }
    aic_queue(s, buf, total);
    g_free(buf);
}

static void aic_reenumerate(void *opaque)
{
    Aic8800State *s = opaque;

    if (s->desc.id.idProduct == AIC_PID_MAIN) {
        return;
    }
    usb_device_detach(&s->dev);
    s->desc.id.idProduct = AIC_PID_MAIN;
    s->pid = AIC_PID_MAIN;
    usb_device_attach(&s->dev, &error_fatal);
    if (s->trace) {
        qemu_log("aic8800: re-enumerated as 0x%04x\n", AIC_PID_MAIN);
    }
}

static void aic_ind(Aic8800State *s, uint16_t id,
                    const uint8_t *param, size_t param_len)
{
    aic_cfm(s, id, param, param_len);
}

static void aic_scan_result(Aic8800State *s, const char *ssid, uint16_t freq,
                            int8_t rssi, uint8_t chan)
{
    uint8_t beacon[160];
    uint8_t param[12 + sizeof(beacon)];
    size_t ssidlen = strlen(ssid);
    size_t n = 0;
    uint8_t bssid[6] = { 0x02, 0xaa, 0xbb, 0xcc, 0xdd, 0xee };
    static const uint8_t rates[8] = { 0x82, 0x84, 0x8b, 0x96,
                                      0x24, 0x30, 0x48, 0x6c };

    memset(beacon, 0, sizeof(beacon));
    if (freq >= 5000) {
        bssid[5] = 0xef;
    }
    beacon[0] = 0x80;                       /* frame control: beacon */
    memset(beacon + 4, 0xff, 6);            /* DA broadcast */
    memcpy(beacon + 10, bssid, 6);          /* SA */
    memcpy(beacon + 16, bssid, 6);          /* BSSID */
    beacon[32] = 0x64;                      /* beacon interval 100 */
    beacon[34] = 0x01; beacon[35] = 0x04;   /* capability ESS */
    n = 36;
    beacon[n++] = 0; beacon[n++] = ssidlen; memcpy(beacon + n, ssid, ssidlen);
    n += ssidlen;
    beacon[n++] = 1; beacon[n++] = sizeof(rates); memcpy(beacon + n, rates, sizeof(rates));
    n += sizeof(rates);
    beacon[n++] = 3; beacon[n++] = 1; beacon[n++] = chan;
    beacon[n++] = 0;                        /* end of IEs */

    memset(param, 0, sizeof(param));
    stw_le_p(param + 0, n);                 /* length */
    stw_le_p(param + 2, 0x0080);            /* framectrl */
    stw_le_p(param + 4, freq);              /* center_freq */
    param[6] = freq >= 5000 ? 1 : 0;        /* band */
    param[7] = 0xff;                        /* sta_idx */
    param[8] = 0;                           /* inst_nbr */
    param[9] = (uint8_t)rssi;
    memcpy(param + 12, beacon, n);
    aic_ind(s, SCANU_RESULT_IND, param, 12 + n);
}

static void aic_handle_data(USBDevice *dev, USBPacket *p)
{
    Aic8800State *s = AIC8800_WIFI(dev);

    if (p->pid == USB_TOKEN_IN) {
        if (p->ep->nr != 1 && p->ep->nr != 2) {
            p->status = USB_RET_STALL;
            return;
        }
        if (!QSIMPLEQ_EMPTY(&s->rxq)) {
            AicMsg *m = QSIMPLEQ_FIRST(&s->rxq);
            size_t n = MIN(m->len, p->iov.size);

            QSIMPLEQ_REMOVE_HEAD(&s->rxq, next);
            s->rxq_bytes -= m->len;
            usb_packet_copy(p, m->data, n);
            g_free(m->data);
            g_free(m);
            return;
        }
        p->status = USB_RET_NAK;
        return;
    }

    if (p->pid == USB_TOKEN_OUT) {
        g_autofree uint8_t *buf = NULL;
        uint16_t id;

        if (p->ep->nr != 1 && p->ep->nr != 2) {
            p->status = USB_RET_STALL;
            return;
        }
        buf = g_malloc(p->iov.size);
        usb_packet_copy(p, buf, p->iov.size);
        if (p->iov.size < TX_HDR_LEN + 8) {
            return;
        }
        /* The header's type byte: 0x11 is a command (rwnx_cmds.c), 0x01 a
         * data frame (aicwf_usb_bus_txdata()).  The model has no data path,
         * so drop data frames rather than reading their payload as a message
         * id and queueing a bogus CFM. */
        if (buf[2] != USB_TYPE_CFG_CMD_RSP) {
            return;
        }
        id = lduw_le_p(buf + TX_HDR_LEN);
        if (s->trace) {
            qemu_log("aic8800: msg id=%u len=%zu\n", id, (size_t)p->iov.size);
        }
        switch (id) {
        case DBG_MEM_READ_REQ: {
            uint32_t addr;

            if (p->iov.size < TX_HDR_LEN + 12) {
                break;
            }
            addr = ldl_le_p(buf + TX_HDR_LEN + 8);
            uint8_t r[8];

            stl_le_p(r, addr);
            /* 0x40500000: chip id in bits 16..23 (U02 = 3) */
            stl_le_p(r + 4, addr == 0x40500000 ? (3u << 16) : 0);
            aic_cfm(s, DBG_MEM_READ_CFM, r, sizeof(r));
            break;
        }
        case DBG_MEM_WRITE_REQ: {
            uint8_t r[8] = { 0 };
            uint32_t addr, val;

            if (p->iov.size < TX_HDR_LEN + 16) {
                break;
            }
            addr = ldl_le_p(buf + TX_HDR_LEN + 8);
            val = ldl_le_p(buf + TX_HDR_LEN + 12);
            stl_le_p(r, addr);
            stl_le_p(r + 4, val);
            aic_cfm(s, DBG_MEM_WRITE_CFM, r, sizeof(r));
            break;
        }
        case DBG_MEM_BLOCK_WRITE_REQ: {
            uint8_t r[4] = { 0 };
            s->block_writes++;
            aic_cfm(s, DBG_MEM_BLOCK_WRITE_CFM, r, sizeof(r));
            break;
        }
        case DBG_MEM_MASK_WRITE_REQ: {
            uint8_t r[8] = { 0 };
            uint32_t addr;

            if (p->iov.size < TX_HDR_LEN + 12) {
                break;
            }
            addr = ldl_le_p(buf + TX_HDR_LEN + 8);
            stl_le_p(r, addr);
            aic_cfm(s, DBG_MEM_MASK_WRITE_CFM, r, sizeof(r));
            break;
        }
        case DBG_START_APP_REQ: {
            uint8_t r[4] = { 0 };
            aic_cfm(s, DBG_START_APP_CFM, r, sizeof(r));
            timer_mod(s->reenum_timer,
                      qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 100);
            break;
        }
        case MM_VERSION_REQ: {
            uint8_t r[28] = { 0 };
            stl_le_p(r + 0, 0x01020304);      /* version_lmac */
            stl_le_p(r + 4, 0x12345678);      /* version_machw_1 */
            stl_le_p(r + 8, 0x9abcdef0);      /* version_machw_2 */
            stl_le_p(r + 12, 0x11223344);     /* version_phy_1 */
            stl_le_p(r + 16, 0x55667788);     /* version_phy_2 */
            stl_le_p(r + 20, (1u << 15) | (1u << 6) | (1u << 9) |
                              (1u << 10) | (1u << 12) | (1u << 16) |
                              (1u << 25) | (1u << 30) | (1u << 7) |
                              (1u << 17));    /* features: UMAC, PS, ... */
            stw_le_p(r + 24, 32);             /* max_sta_nb */
            r[26] = 4;                        /* max_vif_nb */
            aic_cfm(s, MM_VERSION_CFM, r, sizeof(r));
            break;
        }
        case MM_GET_MAC_ADDR_REQ: {
            uint8_t r[6] = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
            aic_cfm(s, MM_GET_MAC_ADDR_CFM, r, sizeof(r));
            break;
        }
        case MM_SET_STACK_START_REQ: {
            uint8_t r[2] = { 0, 0 };
            aic_cfm(s, MM_SET_STACK_START_CFM, r, sizeof(r));
            break;
        }
        case MM_SET_RF_CALIB_REQ: {
            uint8_t r[16] = { 0 };
            aic_cfm(s, MM_SET_RF_CALIB_CFM, r, sizeof(r));
            break;
        }
        case MM_SET_TXPWR_IDX_LVL_REQ: {
            aic_cfm(s, MM_SET_TXPWR_IDX_LVL_CFM, NULL, 0);
            break;
        }
        case SM_CONNECT_REQ: {
            uint8_t r[1] = { 0 };          /* status = 0 */
            uint8_t ind[852];
            const uint8_t *param = buf + TX_HDR_LEN + 8;
            size_t plen = p->iov.size - (TX_HDR_LEN + 8);
            uint8_t bssid[6] = { 0x02, 0xaa, 0xbb, 0xcc, 0xdd, 0xee };
            uint16_t freq = 2412;
            uint8_t band = 0;

            /* struct sm_connect_req: ssid (length + 32 bytes), then bssid
             * (mac_addr, u16-aligned, so at 34), then chan at 40 (freq u16,
             * band, flags, tx_power). The driver sends 0xFFFF for no channel. */
            if (plen >= 33) {
                size_t slen = MIN(param[0], 32);
                if (slen == strlen("OpenIPC-Test5") &&
                    !memcmp(param + 1, "OpenIPC-Test5", slen)) {
                    bssid[5] = 0xef;
                    freq = 5180;
                    band = 1;
                }
            }
            if (plen >= 42) {
                uint16_t rfreq = lduw_le_p(param + 40);
                if (rfreq != 0xffff && rfreq >= 5000) {
                    bssid[5] = 0xef;
                    freq = 5180;
                    band = 1;
                }
            }

            memset(ind, 0, sizeof(ind));
            stw_le_p(ind + 0, 0);          /* status_code */
            memcpy(ind + 2, bssid, 6);     /* mac_addr (3 x u16) */
            ind[8] = 0;                    /* roamed */
            ind[9] = 0;                    /* vif_idx */
            ind[10] = 0;                   /* ap_idx */
            ind[11] = 0;                   /* ch_idx */
            ind[12] = 1;                   /* qos */
            ind[13] = 0;                   /* acm */
            stw_le_p(ind + 14, 0);         /* assoc_req_ie_len */
            stw_le_p(ind + 16, 0);         /* assoc_rsp_ie_len */
            stw_le_p(ind + 820, 1);        /* aid */
            ind[822] = band;               /* band */
            stw_le_p(ind + 824, freq);     /* center_freq */
            ind[826] = 0;                  /* width */
            stl_le_p(ind + 828, freq);     /* center_freq1 */
            stl_le_p(ind + 832, 0);        /* center_freq2 */
            aic_cfm(s, SM_CONNECT_CFM, r, sizeof(r));
            aic_ind(s, SM_CONNECT_IND, ind, sizeof(ind));
            break;
        }
        case SCANU_START_REQ: {
            aic_cfm(s, SCANU_START_CFM_ADDTIONAL, NULL, 0);
            aic_scan_result(s, "OpenIPC-Test", 2412, -40, 1);
            aic_scan_result(s, "OpenIPC-Test5", 5180, -55, 36);
            aic_ind(s, SCANU_START_CFM, NULL, 0);
            break;
        }
        case MM_ADD_IF_REQ: {
            uint8_t r[2] = { 0, 0 };   /* status, inst_nbr */
            aic_cfm(s, MM_ADD_IF_CFM, r, sizeof(r));
            break;
        }
        case MM_START_REQ: {
            aic_cfm(s, MM_START_CFM, NULL, 0);
            break;
        }
        case MM_RESET_REQ: {
            aic_cfm(s, MM_RESET_CFM, NULL, 0);
            break;
        }
        default: {
            /* generic REQ -> CFM: the CFM id is the REQ id + 1 */
            if (s->trace) {
                qemu_log("aic8800: generic ack id=%u -> %u\n", id, id + 1);
            }
            aic_cfm(s, id + 1, NULL, 0);
            break;
        }
        }
        return;
    }
    p->status = USB_RET_STALL;
}

static void aic_handle_control(USBDevice *dev, USBPacket *p, int request,
                               int value, int index, int length, uint8_t *data)
{
    int ret = usb_desc_handle_control(dev, p, request, value, index, length,
                                      data);
    if (ret >= 0) {
        return;
    }
    p->status = USB_RET_STALL;
}

static void aic_handle_reset(USBDevice *dev)
{
    Aic8800State *s = AIC8800_WIFI(dev);
    AicMsg *m;

    while ((m = QSIMPLEQ_FIRST(&s->rxq))) {
        QSIMPLEQ_REMOVE_HEAD(&s->rxq, next);
        g_free(m->data);
        g_free(m);
    }
    s->rxq_bytes = 0;
}

static void aic_realize(USBDevice *dev, Error **errp)
{
    Aic8800State *s = AIC8800_WIFI(dev);

    s->desc = aic_desc;
    s->desc.id.idProduct = s->pid;
    dev->usb_desc = &s->desc;
    usb_desc_create_serial(dev);
    usb_desc_init(dev);
    QSIMPLEQ_INIT(&s->rxq);
    s->reenum_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, aic_reenumerate, s);
}

static void aic_unrealize(USBDevice *dev)
{
    Aic8800State *s = AIC8800_WIFI(dev);
    AicMsg *m;

    if (s->reenum_timer) {
        timer_free(s->reenum_timer);
        s->reenum_timer = NULL;
    }
    while ((m = QSIMPLEQ_FIRST(&s->rxq))) {
        QSIMPLEQ_REMOVE_HEAD(&s->rxq, next);
        g_free(m->data);
        g_free(m);
    }
    s->rxq_bytes = 0;
}

static const Property aic_props[] = {
    DEFINE_PROP_BOOL("trace", Aic8800State, trace, false),
    DEFINE_PROP_UINT16("pid", Aic8800State, pid, AIC_PID_LOADER),
};

static void aic_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    USBDeviceClass *uc = USB_DEVICE_CLASS(klass);

    uc->realize        = aic_realize;
    uc->unrealize      = aic_unrealize;
    uc->product_desc   = "AIC8800 USB Wi-Fi";
    uc->handle_attach  = usb_desc_attach;
    uc->handle_reset   = aic_handle_reset;
    uc->handle_control = aic_handle_control;
    uc->handle_data    = aic_handle_data;
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
    device_class_set_props(dc, aic_props);
}

static const TypeInfo aic_info = {
    .name          = TYPE_AIC8800_WIFI,
    .parent        = TYPE_USB_DEVICE,
    .instance_size = sizeof(Aic8800State),
    .class_init    = aic_class_init,
};

static void aic_register_types(void)
{
    type_register_static(&aic_info);
}

type_init(aic_register_types)
