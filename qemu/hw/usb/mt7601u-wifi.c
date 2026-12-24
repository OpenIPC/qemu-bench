/*
 * MediaTek MT7601U USB Wi-Fi (148f:7601), as MediaTek's own STA driver
 * (OpenIPC/mt7601u, mt7601sta.ko) drives it.
 *
 * The driver's MLME runs on the host; the chip is a register file, a small
 * MCU and a MAC.  The driver talks to it:
 *   - over EP0 vendor requests: 7 / 6 read / write registers, 2 writes the
 *     low half and latches with the high half, 0x42 / 0x47 the same for the
 *     configuration space, 9 the EEPROM, 1 the device mode (1 a reset, 0x12
 *     the interrupt vectors, after which the MCU runs);
 *   - bulk OUT 0x08: the firmware, then MCU commands; bulk IN 0x85: their
 *     responses;
 *   - bulk OUT 0x04..0x07, 0x09: 802.11 frames behind TXINFO and TXWI;
 *     bulk IN 0x84: received frames behind RXINFO and RXWI.
 *
 * Here no firmware runs: the device answers the commands itself.  The access
 * point (open or WPA2-PSK CCMP) is the one of the AltoBeam models
 * (../net/atbm-wpa.c).  The CCMP engine is the chip's: a frame is only taken
 * or marked decrypted when the key the driver wrote to the chip's key table
 * is the one the handshake derived.
 *
 * Not modelled: the radio (every channel hears the AP, whose beacons name
 * its own), A-MPDU, transmit status, power save, calibration results.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/cutils.h"
#include "hw/qdev-properties.h"
#include "hw/usb.h"
#include "desc.h"
#include "qom/object.h"
#include "net/net.h"
#include "../net/atbm-wpa.h"

#define TYPE_MT7601U "mt7601u-wifi"
OBJECT_DECLARE_SIMPLE_TYPE(Mt7601State, MT7601U)

/* vendor requests */
#define REQ_DEV_MODE        0x01
#define REQ_WRITE           0x02
#define REQ_MULTI_WRITE     0x06
#define REQ_MULTI_READ      0x07
#define REQ_EEPROM_READ     0x09
#define REQ_WRITE_FCE       0x42
#define REQ_READ_CFG        0x47
#define DEV_MODE_RESET      0x01
#define DEV_MODE_IVB        0x12

/* registers with a behaviour; the rest are memory */
#define REG_ASIC_VERSION    0x0000
#define REG_CMB_CTRL        0x0020
#define   CMB_READY         (3u << 22)      /* XTAL_RDY, PLL_LD */
#define REG_EFUSE_CTRL      0x0024
#define   EFUSE_KICK        (1u << 30)
#define REG_EFUSE_DATA      0x0028
#define REG_WPDMA_GLO       0x0208
#define REG_RF_CSR          0x0500
#define   RF_KICK           (1u << 31)
#define   RF_WR             (1u << 30)
#define REG_COM0            0x0730          /* 1: the MCU runs */
#define REG_COM1            0x0734          /* bit 31: FCE DMA done */
#define REG_MAC_CSR0        0x1000
#define REG_MAC_SYS_CTRL    0x1004
#define   MAC_RX_EN         (1u << 3)
#define REG_BBP_CSR         0x101c
#define   BBP_BUSY          (1u << 17)
#define   BBP_READ          (1u << 16)
#define REG_WCID_ADDR       0x1800          /* 8 bytes a station */
#define REG_PAIRWISE_KEY    0x8000          /* 32 bytes a station */
#define REG_WCID_ATTR       0xa800
#define REG_SHARED_KEY      0xac00          /* 32 bytes a key, 4 a BSS */

#define MAC_VERSION         0x76010500      /* MAC_CSR0 of the cameras' */

/* MCU commands (TXINFO bits 20..26) */
#define CMD_RANDOM_READ     10
#define CMD_BURST_READ      11
#define CMD_RANDOM_WRITE    12
#define CMD_BURST_WRITE     8
#define CMD_RMW             9
#define MCU_WLAN_BASE       0x410000

#define EP_IN_DATA          4
#define EP_IN_CMD           5
#define EP_OUT_CMD          8

#define RXINFO_DATA         (1u << 1)
#define RXINFO_U2M          (1u << 4)
#define RXINFO_MCAST        (1u << 5)
#define RXINFO_BCAST        (1u << 6)
#define RXINFO_MYBSS        (1u << 7)
#define RXINFO_DECRYPTED    (1u << 16)

#define TXWI_LEN            20
#define RXWI_LEN            24
#define EEPROM_LEN          0x200
#define RXQ_MAX             256
#define BEACON_MS           102

/* atbm-wpa.c's key types, in WSM_ADD_KEY's body */
#define KEY_AES_GROUP       4
#define KEY_AES_PAIRWISE    5

typedef struct MtMsg {
    QSIMPLEQ_ENTRY(MtMsg) next;
    size_t len;
    uint8_t data[];
} MtMsg;

typedef struct MtQueue {
    QSIMPLEQ_HEAD(, MtMsg) q;
    unsigned len;
} MtQueue;

struct Mt7601State {
    USBDevice dev;
    uint32_t reg[0x10000 / 4];
    uint8_t rf[16][64];
    uint8_t bbp[256];
    uint8_t bbp_ind[2][256];        /* behind R158/R159 and R195/R196 */
    uint8_t eeprom[EEPROM_LEN];
    MtQueue data, cmd;
    QEMUTimer *beacon;
    bool mcu;
    NICConf conf;
    NICState *nic;
    char *ssid;
    char *psk;
    AtbmWpaOpts wpa_opts;
    AtbmWpa wpa;
    uint8_t channel;
    uint8_t bssid[6];
    uint8_t sta[6];
    uint16_t ap_seq;
    bool associated;
    bool trace;
};

#define FC_ASSOC_REQ        0x00
#define FC_ASSOC_RESP       0x10
#define FC_REASSOC_REQ      0x20
#define FC_REASSOC_RESP     0x30
#define FC_PROBE_REQ        0x40
#define FC_PROBE_RESP       0x50
#define FC_BEACON           0x80
#define FC_DISASSOC         0xa0
#define FC_AUTH             0xb0
#define FC_DEAUTH           0xc0
#define FC_ACTION           0xd0
#define FC_DATA             0x08
#define FC_QOS_DATA         0x88
#define FC1_PROTECTED       0x40

static const uint8_t bcast[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
static const uint8_t llc_snap[6] = { 0xaa, 0xaa, 0x03, 0x00, 0x00, 0x00 };

/* ---- queues to the host ------------------------------------------------ */

static void mt_queue(Mt7601State *s, MtQueue *q, int ep, const void *d,
                     size_t n)
{
    MtMsg *m;

    if (q->len >= RXQ_MAX) {
        return;                     /* nobody reads: the chip's FIFO is full */
    }
    m = g_malloc(sizeof(*m) + n);
    m->len = n;
    memcpy(m->data, d, n);
    QSIMPLEQ_INSERT_TAIL(&q->q, m, next);
    q->len++;
    usb_wakeup(usb_ep_get(&s->dev, USB_TOKEN_IN, ep), 0);
}

static void mt_flush(MtQueue *q)
{
    MtMsg *m;

    while ((m = QSIMPLEQ_FIRST(&q->q))) {
        QSIMPLEQ_REMOVE_HEAD(&q->q, next);
        g_free(m);
    }
    q->len = 0;
}

/* ---- keys -------------------------------------------------------------- */

static const uint8_t *mt_regs(Mt7601State *s, uint32_t addr)
{
    return (const uint8_t *)s->reg + addr;
}

/* the station-table entry that holds addr, 0xff for none */
static uint8_t mt_wcid(Mt7601State *s, const uint8_t *addr)
{
    int i;

    for (i = 0; i < 128; i++) {
        if (!memcmp(mt_regs(s, REG_WCID_ADDR + i * 8), addr, 6)) {
            return i;
        }
    }
    return 0xff;
}

/* tell the access point what the chip's key tables hold now */
static bool mt_pairwise_ok(Mt7601State *s, uint8_t wcid)
{
    uint8_t b[4 + 24] = { KEY_AES_PAIRWISE };
    bool was = s->wpa.ptk_installed;

    if (wcid == 0xff) {
        return false;
    }
    memcpy(b + 12, mt_regs(s, REG_PAIRWISE_KEY + wcid * 32), 16);
    if (memcmp(b + 12, s->wpa.ptk + 32, 16)) {
        s->wpa.ptk_installed = false;
    } else if (!was) {
        atbm_wpa_add_key(&s->wpa, b, sizeof(b));
    }
    return s->wpa.ptk_installed;
}

static bool mt_group_ok(Mt7601State *s, uint8_t id)
{
    uint8_t b[4 + 24] = { KEY_AES_GROUP };
    bool was = s->wpa.gtk_installed;

    memcpy(b + 4, mt_regs(s, REG_SHARED_KEY + id * 32), 16);
    b[20] = id;
    if (memcmp(b + 4, s->wpa.gtk, 16)) {
        s->wpa.gtk_installed = false;
    } else if (!was) {
        atbm_wpa_add_key(&s->wpa, b, sizeof(b));
    }
    return s->wpa.gtk_installed;
}

/* ---- the access point -------------------------------------------------- */

/*
 * A frame from the air to the driver.  A protected one arrives here with
 * its CCMP header and MIC room; the chip strips both when it holds the key,
 * and otherwise hands up what it cannot decrypt.
 */
static void mt_rx(Mt7601State *s, const uint8_t *f, size_t n)
{
    const bool group = f[4] & 1;
    const size_t hl = f[0] == FC_QOS_DATA ? 26 : 24;
    g_autofree uint8_t *b = NULL;
    uint32_t info = 0;
    uint8_t wcid = mt_wcid(s, f + 10);
    uint8_t key = 0;
    size_t body = n - hl, skip = 0, len, dma;

    if (!(s->reg[REG_MAC_SYS_CTRL / 4] & MAC_RX_EN)) {
        return;
    }
    if (f[1] & FC1_PROTECTED) {
        key = group ? s->wpa.gtk_id : 0;
        if (group ? mt_group_ok(s, key) : mt_pairwise_ok(s, wcid)) {
            skip = ATBM_WPA_CCMP_HDR;
            body -= ATBM_WPA_CCMP_HDR + ATBM_WPA_CCMP_MIC;
            info |= RXINFO_DECRYPTED;
        } else if (s->trace) {
            qemu_log("mt7601u: rx %s frame, no key in the chip\n",
                     group ? "group" : "unicast");
        }
    }
    len = hl + body;
    dma = 4 + RXWI_LEN + ROUND_UP(len, 4);
    b = g_malloc0(4 + dma + 4);
    stw_le_p(b, dma);
    info |= !group ? RXINFO_U2M :
            !memcmp(f + 4, bcast, 6) ? RXINFO_BCAST : RXINFO_MCAST;
    if ((f[0] & 0x0c) == 0x08) {
        info |= RXINFO_DATA;
    }
    if (s->associated) {
        info |= RXINFO_MYBSS;
    }
    stl_le_p(b + 4, info);
    stl_le_p(b + 8, wcid | key << 8 | (uint32_t)len << 16);
    stl_le_p(b + 12, (lduw_le_p(f + 22) & 0xffff));     /* rate: CCK 1 Mb/s */
    b[16] = (uint8_t)-40;                               /* RSSI, dBm */
    b[17] = b[18] = (uint8_t)-40;
    b[20] = 0x30;                                       /* SNR */
    memcpy(b + 8 + RXWI_LEN, f, hl);
    memcpy(b + 8 + RXWI_LEN + hl, f + hl + skip, body);
    stl_le_p(b + 4 + dma, dma | 1u << 19);              /* an 802.11 frame */
    mt_queue(s, &s->data, EP_IN_DATA, b, 4 + dma + 4);
}

static size_t ap_hdr(Mt7601State *s, uint8_t *f, uint8_t fc, const uint8_t *da)
{
    memset(f, 0, 24);
    f[0] = fc;
    memcpy(f + 4, da, 6);
    memcpy(f + 10, s->bssid, 6);
    memcpy(f + 16, s->bssid, 6);
    stw_le_p(f + 22, s->ap_seq++ << 4);
    return 24;
}

static size_t ap_rates(uint8_t *f)
{
    static const uint8_t r[] = {
        0x01, 8, 0x82, 0x84, 0x8b, 0x96, 0x0c, 0x12, 0x18, 0x24,
        0x32, 4, 0x30, 0x48, 0x60, 0x6c,
    };

    memcpy(f, r, sizeof(r));
    return sizeof(r);
}

static void ap_beacon(Mt7601State *s, const uint8_t *da)
{
    uint8_t f[256];
    size_t n = ap_hdr(s, f, da ? FC_PROBE_RESP : FC_BEACON, da ? da : bcast);
    const size_t len = MIN(strlen(s->ssid), 32);

    stq_le_p(f + n, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL));
    stw_le_p(f + n + 8, 100);
    stw_le_p(f + n + 10, 0x0401 | atbm_wpa_capability(&s->wpa));
    n += 12;
    f[n++] = 0;
    f[n++] = len;
    memcpy(f + n, s->ssid, len);
    n += len;
    n += ap_rates(f + n);
    f[n++] = 3;                         /* DS parameter set */
    f[n++] = 1;
    f[n++] = s->channel;
    f[n++] = 0x2a;                      /* ERP */
    f[n++] = 1;
    f[n++] = 0;
    n += atbm_wpa_ie(&s->wpa, f + n);
    if (!da) {
        static const uint8_t tim[] = { 5, 4, 0, 1, 0, 0 };

        memcpy(f + n, tim, sizeof(tim));
        n += sizeof(tim);
    }
    mt_rx(s, f, n);
}

static void mt_beacon_tick(void *opaque)
{
    Mt7601State *s = opaque;

    /* a driver that has stopped reading finds a few, not a backlog */
    if (s->data.len < 8) {
        ap_beacon(s, NULL);
    }
    timer_mod(s->beacon, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + BEACON_MS);
}

static void wpa_rx(void *opaque, const uint8_t *f, size_t n, uint32_t flags)
{
    mt_rx(opaque, f, n);
}

static void wpa_deauth(void *opaque, uint16_t reason)
{
    Mt7601State *s = opaque;
    uint8_t f[32];
    size_t n = ap_hdr(s, f, FC_DEAUTH, s->sta);

    stw_le_p(f + n, reason);
    mt_rx(s, f, n + 2);
    s->associated = false;
}

static void ap_assoc(Mt7601State *s, const uint8_t *sta, bool re)
{
    uint8_t f[128];
    size_t n = ap_hdr(s, f, re ? FC_REASSOC_RESP : FC_ASSOC_RESP, sta);

    stw_le_p(f + n, 0x0401 | atbm_wpa_capability(&s->wpa));
    stw_le_p(f + n + 2, 0);
    stw_le_p(f + n + 4, 0xc001);
    n += 6;
    n += ap_rates(f + n);
    memcpy(s->sta, sta, 6);
    s->associated = true;
    if (s->trace) {
        qemu_log("mt7601u: %02x:%02x:%02x:%02x:%02x:%02x associated\n",
                 sta[0], sta[1], sta[2], sta[3], sta[4], sta[5]);
    }
    mt_rx(s, f, n);
    atbm_wpa_associated(&s->wpa, s->bssid, sta);
}

static void ap_data(Mt7601State *s, const uint8_t *f, size_t n, uint8_t wcid)
{
    const size_t hl = f[0] == FC_QOS_DATA ? 26 : 24;
    g_autofree uint8_t *air = NULL;
    uint8_t eth[2048];
    size_t p, end;

    /* an access point takes data only from the station that associated */
    if (!s->associated || n < hl || !(f[1] & 1) || memcmp(f + 10, s->sta, 6)) {
        return;
    }
    if (f[1] & FC1_PROTECTED) {
        /* the driver leaves the CCMP header and the MIC to the chip, which
         * encrypts with the key it holds for the peer: the access point */
        if (memcmp(mt_regs(s, REG_WCID_ADDR + wcid * 8), s->bssid, 6) ||
            !mt_pairwise_ok(s, wcid)) {
            if (s->trace) {
                qemu_log("mt7601u: tx with a wrong key, wcid %u\n", wcid);
            }
            return;
        }
        air = g_malloc0(n + ATBM_WPA_CCMP_HDR + ATBM_WPA_CCMP_MIC);
        memcpy(air, f, hl);
        memcpy(air + hl + ATBM_WPA_CCMP_HDR, f + hl, n - hl);
        f = air;
        n += ATBM_WPA_CCMP_HDR + ATBM_WPA_CCMP_MIC;
    }
    /* with WPA2 only EAPOL, which the authenticator keeps, may be in clear */
    if (atbm_wpa_from_sta(&s->wpa, f, n, hl, &p, &end) != ATBM_WPA_PASS ||
        (s->wpa.enabled && !(f[1] & FC1_PROTECTED)) ||
        end - p - 6 + 12 > sizeof(eth)) {
        return;
    }
    memcpy(eth, f + 16, 6);
    memcpy(eth + 6, f + 10, 6);
    memcpy(eth + 12, f + p + 6, end - p - 6);
    qemu_send_packet(qemu_get_queue(s->nic), eth, 12 + end - p - 6);
}

static void ap_tx(Mt7601State *s, const uint8_t *f, size_t n, uint8_t wcid)
{
    if (n < 24) {
        return;
    }
    if (s->trace) {
        qemu_log("mt7601u: tx fc 0x%02x%02x len %zu wcid %u\n", f[1], f[0], n,
                 wcid);
    }
    if (memcmp(f + 4, s->bssid, 6) && memcmp(f + 4, bcast, 6)) {
        return;
    }
    switch (f[0]) {
    case FC_PROBE_REQ:
        ap_beacon(s, f + 10);
        break;
    case FC_AUTH: {
        uint8_t r[32];
        size_t m = ap_hdr(s, r, FC_AUTH, f + 10);

        stw_le_p(r + m, 0);             /* open system, 2, success */
        stw_le_p(r + m + 2, 2);
        stw_le_p(r + m + 4, 0);
        mt_rx(s, r, m + 6);
        break;
    }
    case FC_ASSOC_REQ:
    case FC_REASSOC_REQ:
        ap_assoc(s, f + 10, f[0] == FC_REASSOC_REQ);
        break;
    case FC_DEAUTH:
    case FC_DISASSOC:
        s->associated = false;
        atbm_wpa_reset(&s->wpa);
        break;
    case FC_ACTION:
        atbm_wpa_action_from_sta(&s->wpa, f, n);
        break;
    case FC_DATA:
    case FC_QOS_DATA:
        ap_data(s, f, n, wcid);
        break;
    }
}

static bool mt_can_receive(NetClientState *nc)
{
    Mt7601State *s = qemu_get_nic_opaque(nc);

    return s->mcu;
}

static ssize_t mt_receive(NetClientState *nc, const uint8_t *buf, size_t size)
{
    Mt7601State *s = qemu_get_nic_opaque(nc);
    uint8_t f[24 + 8 + 6 + 2048 + ATBM_WPA_TRAILER_MAX];
    const bool group = buf[0] & 1;
    uint32_t flags = 0;
    size_t n = 24, mic;

    if (size < 14 || !s->associated || !atbm_wpa_port_open(&s->wpa) ||
        24 + 8 + 6 + size - 12 + ATBM_WPA_TRAILER_MAX > sizeof(f) ||
        (!group && memcmp(buf, s->sta, 6))) {
        return size;
    }
    memset(f, 0, 24);
    f[0] = FC_DATA;
    f[1] = 0x02;                        /* FromDS */
    memcpy(f + 4, buf, 6);
    memcpy(f + 10, s->bssid, 6);
    memcpy(f + 16, buf + 6, 6);
    stw_le_p(f + 22, s->ap_seq++ << 4);
    mic = atbm_wpa_to_sta(&s->wpa, group, f + n, &flags);
    if (mic) {
        f[1] |= FC1_PROTECTED;
        n += mic;
    }
    memcpy(f + n, llc_snap, 6);
    memcpy(f + n + 6, buf + 12, size - 12);
    n += 6 + size - 12;
    if (mic) {
        memset(f + n, 0, ATBM_WPA_CCMP_MIC);
        n += ATBM_WPA_CCMP_MIC;
    }
    mt_rx(s, f, n);
    return size;
}

static NetClientInfo mt_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = mt_can_receive,
    .receive = mt_receive,
};

/* ---- registers --------------------------------------------------------- */

static uint8_t mt_bbp_read(Mt7601State *s, uint8_t r)
{
    switch (r) {
    case 47:
        return s->bbp[47] & ~0x10;      /* the temperature is measured */
    case 49:
        return 0x20;                    /* which is this */
    case 159:
        /* R158 = 0x8c: 0x0c says the RX DC offset calibration is done */
        return s->bbp[158] == 0x8c ? 0x0c : s->bbp_ind[0][s->bbp[158]];
    case 196:
        return s->bbp_ind[1][s->bbp[195]];
    }
    return s->bbp[r];
}

static void mt_bbp_write(Mt7601State *s, uint8_t r, uint8_t v)
{
    s->bbp[r] = v;
    if (r == 159) {
        s->bbp_ind[0][s->bbp[158]] = v;
    } else if (r == 196) {
        s->bbp_ind[1][s->bbp[195]] = v;
    }
}

static uint32_t mt_read(Mt7601State *s, uint32_t addr)
{
    uint32_t v = s->reg[(addr & 0xffff) / 4];

    switch (addr & ~3) {
    case REG_ASIC_VERSION:
        return 0x76010000;
    case REG_CMB_CTRL:
        return v | CMB_READY;
    case REG_COM0:
        return s->mcu;
    case REG_COM1:
        return v | 1u << 31;
    case REG_MAC_CSR0:
        return MAC_VERSION;
    case REG_WPDMA_GLO:
        return v & ~0xau;               /* the DMA is never busy */
    case 0x1200:                        /* MAC_STATUS: idle */
    case 0x1718:                        /* TX_STA_FIFO: empty */
    case 0x0438:                        /* the queues: empty */
    case 0x043c:
    case 0x0a30:
    case 0x0a34:
        return 0;
    }
    return v;
}

static void mt_write(Mt7601State *s, uint32_t addr, uint32_t v)
{
    addr &= 0xfffc;
    switch (addr) {
    case REG_EFUSE_CTRL:
        if (v & EFUSE_KICK) {
            uint32_t a = (v >> 16) & 0x1f0;
            int i;

            for (i = 0; i < 4; i++) {
                s->reg[REG_EFUSE_DATA / 4 + i] = ldl_le_p(s->eeprom + a + i * 4);
            }
            v &= ~(EFUSE_KICK | 0x3f);
        }
        break;
    case REG_RF_CSR:
        if (v & RF_KICK) {
            uint8_t *r = &s->rf[(v >> 14) & 15][(v >> 8) & 63];

            if (v & RF_WR) {
                *r = v;
            } else {
                v = (v & ~0xffu) | *r;
            }
            v &= ~RF_KICK;
        }
        break;
    case REG_BBP_CSR:
        if (v & BBP_BUSY) {
            uint8_t r = v >> 8;

            if (v & BBP_READ) {
                v = (v & ~0xffu) | mt_bbp_read(s, r);
            } else {
                mt_bbp_write(s, r, v);
            }
            v &= ~BBP_BUSY;
        }
        break;
    }
    s->reg[addr / 4] = v;
}

/* ---- MCU commands ------------------------------------------------------ */

static uint32_t mcu_read(Mt7601State *s, uint32_t addr)
{
    if ((addr & 0xffff0000) == MCU_WLAN_BASE) {
        return mt_read(s, addr & 0xffff);
    } else if (addr & (1u << 31)) {     /* RF: bank << 16 | register */
        return s->rf[(addr >> 16) & 15][addr & 63];
    } else if (addr & (1u << 30)) {     /* BBP */
        return mt_bbp_read(s, addr);
    }
    return 0;
}

static void mcu_write(Mt7601State *s, uint32_t addr, uint32_t v)
{
    if ((addr & 0xffff0000) == MCU_WLAN_BASE) {
        mt_write(s, addr & 0xffff, v);
    } else if (addr & (1u << 31)) {     /* RF: bank << 16 | register */
        s->rf[(addr >> 16) & 15][addr & 63] = v;
    } else if (addr & (1u << 30)) {     /* BBP */
        mt_bbp_write(s, addr, v);
    }
}

static void mt_command(Mt7601State *s, uint32_t info, const uint8_t *d,
                       size_t n)
{
    const uint8_t seq = (info >> 16) & 15, type = (info >> 20) & 0x7f;
    uint8_t r[4 + 1024 + 4] = { 0 };
    size_t rn = 8, i;                   /* an acknowledgement is 8 bytes */

    n = MIN(n, 1024);
    if (s->trace) {
        qemu_log("mt7601u: command %u seq %u len %zu\n", type, seq, n);
    }
    switch (type) {
    case CMD_RANDOM_WRITE:
        for (i = 0; i + 8 <= n; i += 8) {
            mcu_write(s, ldl_le_p(d + i), ldl_le_p(d + i + 4));
        }
        break;
    case CMD_BURST_WRITE:
        for (i = 4; i + 4 <= n; i += 4) {
            mcu_write(s, ldl_le_p(d) + i - 4, ldl_le_p(d + i));
        }
        break;
    case CMD_RANDOM_READ:
        for (i = 0; i + 8 <= n; i += 8) {
            uint32_t a = ldl_le_p(d + i);

            stl_le_p(r + 4 + i, a);
            stl_le_p(r + 4 + i + 4, mcu_read(s, a));
        }
        rn = i;
        break;
    case CMD_BURST_READ:
        if (n >= 8) {
            uint32_t a = ldl_le_p(d), cnt = MIN(ldl_le_p(d + 4), 255);

            stl_le_p(r + 4, a);
            for (i = 0; i < cnt; i++) {
                stl_le_p(r + 8 + i * 4, mcu_read(s, a + i * 4));
            }
            rn = 4 + cnt * 4;
        }
        break;
    case CMD_RMW:
        for (i = 0; i + 12 <= n; i += 12) {
            uint32_t a = ldl_le_p(d + i);

            mcu_write(s, a, (mcu_read(s, a) & ~ldl_le_p(d + i + 4)) |
                            ldl_le_p(d + i + 8));
        }
        break;
    }
    if (seq) {
        /* RXFCE_INFO: length, sequence, event 0 (done), a command packet */
        stl_le_p(r, rn | (uint32_t)seq << 16 | 1u << 30);
        mt_queue(s, &s->cmd, EP_IN_CMD, r, 4 + rn + 4);
    }
}

/* ---- USB --------------------------------------------------------------- */

static void mt_reset(Mt7601State *s)
{
    mt_flush(&s->data);
    mt_flush(&s->cmd);
    s->mcu = false;
    s->associated = false;
    atbm_wpa_reset(&s->wpa);
    memset(s->reg, 0, sizeof(s->reg));
}

static void mt_handle_control(USBDevice *dev, USBPacket *p, int request,
                              int value, int index, int length, uint8_t *data)
{
    Mt7601State *s = MT7601U(dev);
    int i;

    if (usb_desc_handle_control(dev, p, request, value, index, length,
                                data) >= 0) {
        return;
    }
    switch (request) {
    case VendorDeviceRequest | REQ_MULTI_READ:
    case VendorDeviceRequest | REQ_READ_CFG:
        for (i = 0; i < length; i += 4) {
            uint8_t w[4];

            stl_le_p(w, mt_read(s, index + i));
            memcpy(data + i, w, MIN(4, length - i));
        }
        p->actual_length = length;
        break;
    case VendorDeviceRequest | REQ_EEPROM_READ:
        for (i = 0; i < length; i++) {
            data[i] = s->eeprom[(index + i) % EEPROM_LEN];
        }
        p->actual_length = length;
        break;
    case VendorDeviceOutRequest | REQ_WRITE:
    case VendorDeviceOutRequest | REQ_WRITE_FCE: {
        /* halves: the low one is held, the high one completes the write */
        uint32_t *r = &s->reg[(index & 0xffff) / 4];

        if (index & 2) {
            mt_write(s, index, (*r & 0xffff) | (uint32_t)value << 16);
        } else {
            *r = (*r & 0xffff0000) | value;
        }
        break;
    }
    case VendorDeviceOutRequest | REQ_MULTI_WRITE:
        for (i = 0; i + 4 <= length; i += 4) {
            mt_write(s, index + i, ldl_le_p(data + i));
        }
        break;
    case VendorDeviceOutRequest | REQ_DEV_MODE:
        if (value == DEV_MODE_RESET) {
            mt_reset(s);
        } else if (value == DEV_MODE_IVB) {
            s->mcu = true;
            timer_mod(s->beacon,
                      qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + BEACON_MS);
        }
        if (s->trace) {
            qemu_log("mt7601u: device mode 0x%x\n", value);
        }
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "mt7601u: control 0x%04x value 0x%x index "
                      "0x%x len %d\n", request, value, index, length);
        p->status = USB_RET_STALL;
        break;
    }
}

/* frames, each TXINFO, TXWI, the 802.11 header padded to a word, the body */
static void mt_tx(Mt7601State *s, const uint8_t *d, size_t n)
{
    while (n >= 4 + TXWI_LEN) {
        size_t len = lduw_le_p(d);
        const uint8_t *wi = d + 4, *f = wi + TXWI_LEN;
        size_t mpdu = lduw_le_p(wi + 6) & 0xfff, hl, pad;
        g_autofree uint8_t *b = NULL;

        if (len < TXWI_LEN || 4 + len > n || mpdu < 24) {
            break;
        }
        hl = f[0] == FC_QOS_DATA ? 26 : 24;
        pad = hl & 3 ? 4 - (hl & 3) : 0;
        if (mpdu >= hl && mpdu + pad <= len - TXWI_LEN) {
            b = g_malloc(mpdu);
            memcpy(b, f, hl);
            memcpy(b + hl, f + hl + pad, mpdu - hl);
            ap_tx(s, b, mpdu, wi[5]);
        }
        d += 4 + ROUND_UP(len, 4);
        n -= MIN(n, 4 + ROUND_UP(len, 4));
    }
}

static void mt_handle_data(USBDevice *dev, USBPacket *p)
{
    Mt7601State *s = MT7601U(dev);

    if (p->pid == USB_TOKEN_IN) {
        MtQueue *q = p->ep->nr == EP_IN_DATA ? &s->data : &s->cmd;
        MtMsg *m = QSIMPLEQ_FIRST(&q->q);

        if (!m) {
            p->status = USB_RET_NAK;
            return;
        }
        QSIMPLEQ_REMOVE_HEAD(&q->q, next);
        q->len--;
        usb_packet_copy(p, m->data, MIN(m->len, p->iov.size));
        g_free(m);
    } else {
        g_autofree uint8_t *b = g_malloc(p->iov.size + 1);
        size_t n = p->iov.size;

        usb_packet_copy(p, b, n);
        if (p->ep->nr != EP_OUT_CMD) {
            mt_tx(s, b, n);
        } else if (s->mcu && n >= 4) {      /* before that, the firmware */
            uint32_t info = ldl_le_p(b);

            mt_command(s, info, b + 4, MIN(n - 4, info & 0xffff));
        }
    }
}

static void mt_handle_reset(USBDevice *dev)
{
    mt_reset(MT7601U(dev));
}

enum { STR_MANUFACTURER = 1, STR_PRODUCT, STR_SERIAL };

static const USBDescStrings mt_strings = {
    [STR_MANUFACTURER] = "MediaTek",
    [STR_PRODUCT]      = "802.11 n WLAN",
    [STR_SERIAL]       = "1.0",
};

#define MT_EP(addr, mps) {                              \
        .bEndpointAddress = addr,                       \
        .bmAttributes     = USB_ENDPOINT_XFER_BULK,     \
        .wMaxPacketSize   = mps,                        \
    }

/* the driver takes the endpoints by position: the first bulk OUT is for
 * commands, the second bulk IN for their responses */
#define MT_IFACE(mps) {                                 \
    .bInterfaceNumber   = 0,                            \
    .bNumEndpoints      = 8,                            \
    .bInterfaceClass    = USB_CLASS_VENDOR_SPEC,        \
    .bInterfaceSubClass = 0xff,                         \
    .bInterfaceProtocol = 0xff,                         \
    .eps = (USBDescEndpoint[]) {                        \
        MT_EP(USB_DIR_IN | EP_IN_DATA, mps),            \
        MT_EP(USB_DIR_IN | EP_IN_CMD, mps),             \
        MT_EP(EP_OUT_CMD, mps),                         \
        MT_EP(4, mps), MT_EP(5, mps), MT_EP(6, mps),    \
        MT_EP(7, mps), MT_EP(9, mps),                   \
    },                                                  \
}

static const USBDescIface mt_iface_full = MT_IFACE(64);
static const USBDescIface mt_iface_high = MT_IFACE(512);

#define MT_DEVICE(iface) {                              \
    .bcdUSB             = 0x0201,                       \
    .bMaxPacketSize0    = 64,                           \
    .bNumConfigurations = 1,                            \
    .confs = (USBDescConfig[]) {                        \
        {                                               \
            .bNumInterfaces      = 1,                   \
            .bConfigurationValue = 1,                   \
            .bmAttributes        = USB_CFG_ATT_ONE,     \
            .bMaxPower           = 80,                  \
            .nif = 1,                                   \
            .ifs = &(iface),                            \
        },                                              \
    },                                                  \
}

static const USBDescDevice mt_dev_full = MT_DEVICE(mt_iface_full);
static const USBDescDevice mt_dev_high = MT_DEVICE(mt_iface_high);

static const USBDesc mt_desc = {
    .id = {
        .idVendor          = 0x148f,
        .idProduct         = 0x7601,
        .bcdDevice         = 0x0000,
        .iManufacturer     = STR_MANUFACTURER,
        .iProduct          = STR_PRODUCT,
        .iSerialNumber     = STR_SERIAL,
    },
    .full = &mt_dev_full,
    .high = &mt_dev_high,
    .str  = mt_strings,
};

/* a blank part's EEPROM but for what the driver cannot do without */
static void mt_eeprom_init(Mt7601State *s)
{
    uint8_t *e = s->eeprom;

    memset(e, 0xff, EEPROM_LEN);
    stw_le_p(e + 0x00, 0x7601);
    stw_le_p(e + 0x02, 0x0c00);         /* version */
    memcpy(e + 0x04, s->conf.macaddr.a, 6);
    stw_le_p(e + 0x34, 0xff11);         /* one antenna each way */
    stw_le_p(e + 0x36, 0x0804);         /* bit 13 clear: no TX ALC */
    stw_le_p(e + 0x38, 0xffff);
    stw_le_p(e + 0x3a, 0x012c);         /* frequency offset */
    memset(e + 0x52, 0x0a, 14);         /* TX power, channels 1..14 */
    memset(e + 0xde, 0x00, 18);         /* power per rate */
}

static void mt_realize(USBDevice *dev, Error **errp)
{
    Mt7601State *s = MT7601U(dev);

    if (!s->ssid) {
        s->ssid = g_strdup("OpenIPC");
    }
    dev->usb_desc = &mt_desc;
    usb_desc_create_serial(dev);
    usb_desc_init(dev);
    QSIMPLEQ_INIT(&s->data.q);
    QSIMPLEQ_INIT(&s->cmd.q);
    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    memcpy(s->bssid, s->conf.macaddr.a, 6);
    s->bssid[0] = 0x02;
    s->bssid[5] ^= 0x80;
    mt_eeprom_init(s);
    if (!atbm_wpa_init(&s->wpa, s->psk, s->ssid, &s->wpa_opts, "mt7601u",
                       s->trace, s, wpa_rx, wpa_deauth, &s->ap_seq, errp)) {
        return;
    }
    if (s->wpa.tkip) {
        error_setg(errp, "mt7601u-wifi: only cipher=ccmp is modelled");
        atbm_wpa_free(&s->wpa);
        return;
    }
    s->beacon = timer_new_ms(QEMU_CLOCK_VIRTUAL, mt_beacon_tick, s);
    s->nic = qemu_new_nic(&mt_net_info, &s->conf,
                          object_get_typename(OBJECT(s)),
                          DEVICE(s)->id, &DEVICE(s)->mem_reentrancy_guard, s);
}

static void mt_unrealize(USBDevice *dev)
{
    Mt7601State *s = MT7601U(dev);

    timer_free(s->beacon);
    atbm_wpa_free(&s->wpa);
    qemu_del_nic(s->nic);
    mt_flush(&s->data);
    mt_flush(&s->cmd);
}

static const Property mt_props[] = {
    DEFINE_NIC_PROPERTIES(Mt7601State, conf),
    DEFINE_PROP_STRING("ssid", Mt7601State, ssid),
    /* a WPA2-PSK passphrase (8..63 characters); unset, the network is open */
    DEFINE_PROP_STRING("psk", Mt7601State, psk),
    DEFINE_ATBM_WPA_PROPERTIES(Mt7601State, wpa_opts),
    DEFINE_PROP_UINT8("channel", Mt7601State, channel, 6),
    DEFINE_PROP_BOOL("trace", Mt7601State, trace, false),
};

static void mt_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    USBDeviceClass *uc = USB_DEVICE_CLASS(klass);

    uc->realize        = mt_realize;
    uc->unrealize      = mt_unrealize;
    uc->product_desc   = "MediaTek MT7601U USB Wi-Fi";
    uc->usb_desc       = &mt_desc;
    uc->handle_attach  = usb_desc_attach;
    uc->handle_reset   = mt_handle_reset;
    uc->handle_control = mt_handle_control;
    uc->handle_data    = mt_handle_data;
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
    device_class_set_props(dc, mt_props);
}

static const TypeInfo mt_info = {
    .name          = TYPE_MT7601U,
    .parent        = TYPE_USB_DEVICE,
    .instance_size = sizeof(Mt7601State),
    .class_init    = mt_class_init,
};

static void mt_register_types(void)
{
    type_register_static(&mt_info);
}

type_init(mt_register_types)
