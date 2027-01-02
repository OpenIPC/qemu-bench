/*
 * Realtek RTL8733BU USB Wi-Fi (0bda:b733), as Realtek's own driver drives
 * it: 8733bu.ko, OpenIPC/realtek-wlan branch rtl8733bu (v5.13.0.1-112,
 * HALMAC 87xx), the radio of the oQo ICF001.
 *
 * The driver's MLME runs on the host; the chip is a register file, an MCU
 * whose firmware the driver downloads, a MAC with its TX / RX DMA and a key
 * table.  The driver talks to it:
 *   - over EP0 vendor request 5: a 1, 2 or 4 byte read (0xC0) or write
 *     (0x40) of the register at wValue -- MAC, baseband, and the RF
 *     registers, which are mapped at 0x3C00 / 0x4C00 + 4 n (path A / B);
 *   - bulk OUT 0x05 / 0x06 / 0x07 (HALMAC's high, normal and low queues,
 *     3 endpoints as on devourer's 0bda:f72b): frames behind a 40-byte TX
 *     descriptor, several to a transfer; queue 0x10 is the reserved-page
 *     buffer the firmware is downloaded through, 4 KiB a chunk;
 *   - bulk IN 0x84: received frames behind a 24-byte RX descriptor and
 *     PHY status, several to a transfer (RX aggregation), and C2H
 *     messages from the firmware.  A transfer is sent a packet at a time,
 *     ending with a short (or zero-length) packet; with nothing to send
 *     the endpoint NAKs.
 *
 * Here no firmware runs: the model does what the driver waits on it for.
 *   - Identity: chip ID 0x16 (REG_SYS_CFG2), cut D, USB 2.0 high speed.
 *   - Power: the chip comes up off (REG_CR reads 0xEA); APFM_ONMAC /
 *     APFM_OFF (0x05 bits 0 / 1) clear as the power sequence polls, and
 *     power-off resets the MAC, its firmware state and the queues -- the
 *     driver powers the chip off at probe and whenever it idles (IPS).
 *   - eFuse: 512 physical bytes behind EFUSE_CTRL (0x30), packed from a
 *     logical map with the MAC address at 0x108, channel plan, crystal,
 *     thermal, RFE type 4 and TSSI-offset power mode as LB-LINK's
 *     BL-M8733BU2 reads (devourer's docs/rtl8733b.md), board option 0
 *     (no BT coexistence).
 *   - Firmware download: a queue-0x10 transfer sets BCN_VALID (0x20A
 *     bit 0); the DDMA (0x1208) is done at once and its checksum good; the
 *     "firmware" is ready (MCUFW_CTRL 0x80 bit 15) once the CPU is enabled
 *     after the download (0x80 bit 14).  The MAC hidden report (0xFD to
 *     REG_C2HEVT 0x1A0) is answered: 1 antenna, 2.4 / 5 GHz 802.11n up to
 *     40 MHz, a solo Wi-Fi function (BT and its coexistence are not
 *     modelled).
 *   - The H2C message boxes are always free (0x1CC); LLT init (0x224
 *     bit 16) completes at once; the TX FIFO is always empty (0x41A /
 *     0x41B); the RX FIFO pointers agree and RXDMA is idle.
 *   - Calibration: the RF's PLL locks on a channel switch (RF 0xC5
 *     bit 15), the NCTL one-shot (0x1B00 bit 0) reports done (0x2D9C =
 *     0x55) and passes (0x1B08 bit 26), the hardware TX counter (0x2DE0)
 *     runs, RF 0x42 reads the eFuse thermal value.
 *   - CAM (0x670 / 0x674 / 0x678): 64 entries of 8 words, written and
 *     read through the command register, which completes at once.
 *   - Security: with RXDEC (SECCFG 0x680 bit 3) a protected frame from
 *     the AP whose key the CAM holds is handed up decrypted (SWDEC 0, the
 *     CCMP header and the MIC's room left), one whose key it does not hold
 *     encrypted, for the driver to decrypt; with TXENC (bit 2) a frame the
 *     descriptor asks the chip to encrypt (SEC_TYPE) is encrypted with the
 *     CAM's key for the peer.  The driver encrypts in software until it
 *     has seen a frame the chip decrypted, and the access point decrypts
 *     those (atbm_ccmp()).
 *   - TX reports: a frame with SPE_RPT gets the firmware's CCX report
 *     (C2H 0xFF / 0x0F) once it is sent, acknowledged when it was to the
 *     access point.
 *
 * The access point (open or WPA2-PSK CCMP) is the one of the AltoBeam and
 * MediaTek models (../net/atbm-wpa.c): netdev= bridges its data, so a
 * -netdev user gives the station DHCP.  It is heard only while the RF is
 * tuned to its channel (RF 0x18), as on the air; its beacons come every
 * 102.4 ms.
 *
 * Not modelled: the radio itself, A-MPDU / BlockAck, power save (the chip
 * stays awake whatever LPS asks: the firmware's acknowledgement of leaving
 * it, C2H 0x32, is not sent, which the driver only warns about), the BT
 * function of the 0bda:b733 combo and BT coexistence, 5 GHz, rate
 * adaptation and the firmware's other reports.  The register file holds
 * what is written; reads of registers with no behaviour return it.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/qdev-properties.h"
#include "hw/usb.h"
#include "desc.h"
#include "qom/object.h"
#include "net/net.h"
#include "../net/atbm-wpa.h"
#include <zlib.h>

#define TYPE_RTL8733BU "rtl8733bu-wifi"
OBJECT_DECLARE_SIMPLE_TYPE(Rtl8733State, RTL8733BU)

#define REQ_REG             0x05

#define EP_IN_DATA          4
#define EP_OUT_HIGH         5
#define EP_OUT_NORMAL       6
#define EP_OUT_LOW          7
#define EP_IN_INT           8

/* registers with a behaviour (dword addresses); the rest are memory */
#define REG_SYS_FUNC_EN     0x0000      /* 0x03 bit 2: the MCU runs */
#define   CPU_EN            (1u << 26)
#define REG_APS_FSMCO       0x0004      /* 0x05 bit 0 APFM_ONMAC, 1 OFF; */
#define   APFM_ONMAC        (1u << 8)   /*   0x06 bit 1: power ready */
#define   APFM_OFF          (1u << 9)
#define   PWR_READY         (1u << 17)
#define REG_SYS_ISO         0x0008      /* 0x0A bit 5: eFuse autoloaded */
#define   AUTOLOAD_SUS      (1u << 21)
#define REG_SECURE_CTRL     0x0014
#define REG_EFUSE_CTRL      0x0030
#define   EF_FLAG           (1u << 31)
#define REG_WL_FUNC         0x0068      /* bit 2: Wi-Fi enabled */
#define REG_MCUFW_CTRL      0x0080
#define   FW_DW_RDY         (1u << 14)
#define   FW_INIT_RDY       (1u << 15)
#define REG_BT_SCOREBOARD   0x00AC
#define REG_SYS_CFG1        0x00F0
#define REG_SYS_CFG3        0x00F4
#define REG_SYS_CFG2        0x00FC
#define REG_CR              0x0100
#define   CR_MAC_OFF        0xEA        /* REG_CR's low byte, powered off */
#define   CR_RX_ON          0x8A        /* HCI_RXDMA, RXDMA, MACRX */
#define REG_TXDMA_PQ_MAP    0x010C      /* bit 2: RX aggregation */
#define REG_RXFF_PTR        0x011C
#define REG_C2HEVT          0x01A0
#define   C2H_DEFEATURE_RSVD 0xFD
#define   C2H_MAC_HIDDEN_RPT 0x19
#define REG_HMETFR          0x01CC
#define REG_DWBCN0_CTRL     0x0208      /* 0x20A bit 0: BCN_VALID */
#define   BCN_VALID         (1u << 16)
#define REG_TXDMA_STATUS    0x0210
#define REG_AUTO_LLT        0x0224
#define   AUTO_INIT_LLT     (1u << 16)
#define REG_RXDMA_AGG_PG_TH 0x0280
#define REG_RXDMA_CTRL      0x0284
#define   RXDMA_IDLE        (1u << 17)
#define REG_RXDMA_STATUS    0x0288
#define REG_TXPKT_EMPTY     0x0418      /* 0x41A all queues, 0x41B */
#define REG_BT_STATUS       0x049C
#define REG_CAMCMD          0x0670
#define   CAM_POLL          (1u << 31)
#define   CAM_CLR           (1u << 30)
#define   CAM_WE            (1u << 16)
#define REG_CAMWRITE        0x0674
#define REG_CAMREAD         0x0678
#define REG_SECCFG          0x0680
#define   SEC_TXENC         (1u << 2)
#define   SEC_RXDEC         (1u << 3)
#define REG_DDMA_CTRL       0x1208
#define   DDMA_OWN          (1u << 31)
#define   DDMA_CHKSUM_STS   (1u << 27)
#define REG_NCTL_CTRL       0x1B00      /* bit 0: the one-shot */
#define REG_NCTL_RPT        0x1B08      /* bit 26: it failed */
#define REG_NCTL_RST        0x1B10
#define REG_HWTX_CTRL       0x1E70
#define REG_NCTL_DONE       0x2D9C
#define REG_HWTX_CNT        0x2DE0
#define REG_USB_SPEED       0xFE10      /* 0xFE11 bits 1:0: 1 high speed */

#define RF_A                0x3C00      /* RF register n at base + 4 n */
#define RF_B                0x4C00
#define RF_MASK             0xFFFFF
#define RF_CHANNEL          0x18
#define RF_LOCK             0xC5        /* bit 15: the synthesizer locked */
#define RF_THERMAL          0x42        /* bits 6:1 */

#define CHIP_ID_8733B       0x16
#define CUT_D               3

#define TXDESC_LEN          40
#define RXDESC_LEN          24
#define DRVINFO_LEN         32          /* DRV_INFO_SIZE 4: the PHY status */
#define QSEL_BCN            0x10
#define QSEL_H2C            0x13
#define EFUSE_PHYS          512
#define EFUSE_LOGICAL       768
#define CAM_ENTRIES         64
#define RXQ_MAX             256
#define XFER_MAX            16384       /* well inside the 20 KiB URBs */
#define TXBUF_MAX           32768       /* the driver's are 20 KiB */
#define BEACON_US           102400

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

typedef struct RtMsg {
    QSIMPLEQ_ENTRY(RtMsg) next;
    size_t len;
    uint8_t data[];
} RtMsg;

typedef struct RtQueue {
    QSIMPLEQ_HEAD(, RtMsg) q;
    unsigned len;
} RtQueue;

struct Rtl8733State {
    USBDevice dev;
    uint8_t reg[0x10000];
    uint32_t cam[CAM_ENTRIES][8];
    uint8_t efuse[EFUSE_PHYS];
    uint8_t logical[EFUSE_LOGICAL];
    bool fw_ready;
    /* what goes up the bulk IN: frames, firmware messages, the transfer
     * being sent a packet at a time */
    RtQueue rx, c2h;
    uint8_t xfer[XFER_MAX];
    size_t xfer_len, xfer_pos;
    bool xfer_zlp;
    /* a bulk OUT transfer being put together, a packet at a time */
    uint8_t txbuf[3][TXBUF_MAX];
    size_t txlen[3];
    uint8_t c2h_seq;
    QEMUTimer *beacon;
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

static const uint8_t bcast[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
static const uint8_t llc_snap[6] = { 0xaa, 0xaa, 0x03, 0x00, 0x00, 0x00 };

static uint32_t rt_raw(Rtl8733State *s, uint32_t a)
{
    return ldl_le_p(s->reg + (a & 0xfffc));
}

static void rt_set_raw(Rtl8733State *s, uint32_t a, uint32_t v)
{
    stl_le_p(s->reg + (a & 0xfffc), v);
}

static bool rt_rx_on(Rtl8733State *s)
{
    return s->fw_ready && (s->reg[REG_CR] & CR_RX_ON) == CR_RX_ON;
}

/* ---- queues to the host ------------------------------------------------ */

static void rt_queue(Rtl8733State *s, RtQueue *q, const void *d, size_t n)
{
    RtMsg *m;

    if (q->len >= RXQ_MAX) {
        return;                     /* nobody reads: the chip's FIFO is full */
    }
    m = g_malloc(sizeof(*m) + n);
    m->len = n;
    memcpy(m->data, d, n);
    QSIMPLEQ_INSERT_TAIL(&q->q, m, next);
    q->len++;
    usb_wakeup(usb_ep_get(&s->dev, USB_TOKEN_IN, EP_IN_DATA), 0);
}

static void rt_flush(RtQueue *q)
{
    RtMsg *m;

    while ((m = QSIMPLEQ_FIRST(&q->q))) {
        QSIMPLEQ_REMOVE_HEAD(&q->q, next);
        g_free(m);
    }
    q->len = 0;
}

/* A firmware message (C2H), behind an RX descriptor with C2H set. */
static void rt_c2h(Rtl8733State *s, const uint8_t *msg, size_t n)
{
    uint8_t b[RXDESC_LEN + 64] = { 0 };

    n = MIN(n, 64);
    stl_le_p(b, n);
    stl_le_p(b + 8, 1u << 28);
    memcpy(b + RXDESC_LEN, msg, n);
    rt_queue(s, &s->c2h, b, RXDESC_LEN + n);
}

/* the CCX report of a frame sent with SPE_RPT: TX_STATE 0, acknowledged */
static void rt_ccx(Rtl8733State *s, uint8_t qsel, uint8_t macid, bool acked)
{
    uint8_t m[16] = { 0xff, s->c2h_seq++, 0x0f, 12 };

    stl_le_p(m + 4, (uint32_t)qsel << 8 | (uint32_t)macid << 16);
    stl_le_p(m + 8, (acked ? 0 : 1u) << 30);
    rt_c2h(s, m, sizeof(m));
}

/* ---- keys -------------------------------------------------------------- */

/*
 * The CAM entry holding the key for frames from or to addr: a pairwise
 * one, or the group key keyid.  Entry word 0 is the control (bit 15
 * valid, bit 6 group, bits 4:2 the cipher, 1:0 the key ID) and the first
 * two bytes of the address, word 1 the rest, words 2..5 the key.
 */
static const uint32_t *rt_cam_find(Rtl8733State *s, const uint8_t *addr,
                                   bool group, uint8_t keyid)
{
    int i;

    for (i = 0; i < CAM_ENTRIES; i++) {
        const uint32_t *e = s->cam[i];
        uint8_t mac[6];

        if (!(e[0] & 0x8000) || !!(e[0] & 0x40) != group ||
            (group && (e[0] & 3) != keyid)) {
            continue;
        }
        mac[0] = e[0] >> 16;
        mac[1] = e[0] >> 24;
        stl_le_p(mac + 2, e[1]);
        if (!memcmp(mac, addr, 6)) {
            return e;
        }
    }
    return NULL;
}

static void rt_cam_key(const uint32_t *e, uint8_t key[16])
{
    int i;

    for (i = 0; i < 4; i++) {
        stl_le_p(key + 4 * i, e[2 + i]);
    }
}

/* tell the access point when the chip holds the handshake's keys */
static void rt_keys_installed(Rtl8733State *s)
{
    const uint32_t *pw = rt_cam_find(s, s->bssid, false, 0);
    const uint32_t *gr = rt_cam_find(s, s->bssid, true, s->wpa.gtk_id);
    uint8_t b[4 + 24];

    if (!s->wpa.enabled) {
        return;
    }
    if (pw && !s->wpa.ptk_installed) {
        memset(b, 0, sizeof(b));
        b[0] = 5;                       /* atbm-wpa.c: AES pairwise */
        rt_cam_key(pw, b + 12);
        atbm_wpa_add_key(&s->wpa, b, sizeof(b));
    }
    if (gr && !s->wpa.gtk_installed) {
        memset(b, 0, sizeof(b));
        b[0] = 4;                       /* AES group */
        rt_cam_key(gr, b + 4);
        b[20] = s->wpa.gtk_id;
        atbm_wpa_add_key(&s->wpa, b, sizeof(b));
    }
}

/* ---- to the host ------------------------------------------------------- */

/*
 * A frame from the air to the driver: RX descriptor, PHY status, the
 * MPDU and its FCS.  A protected one arrives with its CCMP header, the
 * plaintext and the MIC's room (atbm_wpa_to_sta()); the chip decrypts it
 * when the CAM holds its key and RXDEC is on, and otherwise hands it up
 * encrypted -- for which the plaintext is encrypted here with the access
 * point's key, as the air carried it.
 */
static void rt_rx(Rtl8733State *s, const uint8_t *frame, size_t n)
{
    const bool group = frame[4] & 1;
    const bool data = (frame[0] & 0x0c) == 0x08;
    const bool qos = data && (frame[0] & 0x80);
    const size_t hl = qos ? 26 : 24;
    g_autofree uint8_t *b = g_malloc0(RXDESC_LEN + DRVINFO_LEN + n + 4);
    uint8_t *f = b + RXDESC_LEN + DRVINFO_LEN;
    uint32_t dw0, swdec = 1, icv = 0;

    if (!rt_rx_on(s) || n < 24) {
        return;
    }
    memcpy(f, frame, n);
    if ((frame[1] & FC1_PROTECTED) && s->wpa.enabled &&
        n >= hl + ATBM_WPA_CCMP_HDR + ATBM_WPA_CCMP_MIC) {
        const uint8_t *tk = group ? s->wpa.gtk : s->wpa.ptk + 32;
        const uint32_t *e = rt_cam_find(s, frame + 10, group,
                                        frame[hl + 3] >> 6);
        uint8_t key[16];

        if (e && (rt_raw(s, REG_SECCFG) & SEC_RXDEC)) {
            rt_cam_key(e, key);
            swdec = 0;
            icv = memcmp(key, tk, 16) != 0;   /* a wrong key: MIC fails */
        } else {
            atbm_ccmp(tk, f, hl, n, true);
        }
    }
    stl_le_p(f + n, crc32(0, f, n));
    dw0 = (n + 4) | icv << 15 | (DRVINFO_LEN / 8) << 16 |
          (frame[1] & FC1_PROTECTED ? 4u << 20 : 0) | (qos ? 1u << 23 : 0) |
          1u << 26 | swdec << 27;
    stl_le_p(b, dw0);
    stl_le_p(b + 4, (qos ? (frame[24] & 0xf) << 8 : 0) |
                    (uint32_t)((frame[0] >> 2) & 3) << 28 |
                    (group ? (memcmp(frame + 4, bcast, 6) ? 1u << 30
                                                          : 1u << 31) : 0));
    stl_le_p(b + 8, (lduw_le_p(frame + 22) >> 4) |
                    (uint32_t)(frame[22] & 0xf) << 12 | 1u << 31);
    stl_le_p(b + 12, 4);                        /* OFDM 6 Mb/s */
    stl_le_p(b + 20, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL));
    /* PHY status page 1 (OFDM): PWDB 70, -40 dBm */
    b[RXDESC_LEN] = 1;
    b[RXDESC_LEN + 1] = 70;
    rt_queue(s, &s->rx, b, RXDESC_LEN + DRVINFO_LEN + n + 4);
}

/*
 * The next transfer: a firmware message on its own, or received frames,
 * each 8-byte aligned, as many as RX aggregation (REG_TXDMA_PQ_MAP bit 2,
 * up to RXDMA_AGG_PG_TH's KiB) takes.
 */
static bool rt_next_xfer(Rtl8733State *s)
{
    RtMsg *m = QSIMPLEQ_FIRST(&s->c2h.q);
    RtQueue *q = m ? &s->c2h : &s->rx;
    size_t limit = XFER_MAX, n = 0, cnt = 0;

    if (!m) {
        m = QSIMPLEQ_FIRST(&s->rx.q);
    }
    if (!m) {
        return false;
    }
    if (q == &s->rx && (s->reg[REG_TXDMA_PQ_MAP] & 4)) {
        limit = MIN(limit, MAX(1, s->reg[REG_RXDMA_AGG_PG_TH]) * 1024);
    }
    while ((m = QSIMPLEQ_FIRST(&q->q))) {
        size_t at = ROUND_UP(n, 8);

        if (cnt && (q == &s->c2h || !(s->reg[REG_TXDMA_PQ_MAP] & 4) ||
                    at + m->len > limit)) {
            break;
        }
        if (at + m->len > XFER_MAX) {
            QSIMPLEQ_REMOVE_HEAD(&q->q, next);  /* cannot be: too long */
            q->len--;
            g_free(m);
            continue;
        }
        memset(s->xfer + n, 0, at - n);
        memcpy(s->xfer + at, m->data, m->len);
        n = at + m->len;
        cnt++;
        QSIMPLEQ_REMOVE_HEAD(&q->q, next);
        q->len--;
        g_free(m);
    }
    if (!cnt) {
        return false;
    }
    if (q == &s->rx) {
        s->xfer[14] = cnt;                     /* DMA_AGG_NUM, first desc */
    }
    s->xfer_len = n;
    s->xfer_pos = 0;
    s->xfer_zlp = false;
    return true;
}

/* ---- the access point -------------------------------------------------- */

/* whether the radio hears the access point: RF 0x18 on its channel */
static bool rt_tuned(Rtl8733State *s)
{
    uint32_t rf18 = rt_raw(s, RF_A + 4 * RF_CHANNEL) & RF_MASK;

    return !(rf18 & (1u << 16)) && (rf18 & 0xff) == s->channel;
}

static size_t ap_hdr(Rtl8733State *s, uint8_t *f, uint8_t fc,
                     const uint8_t *da)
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

static void ap_beacon(Rtl8733State *s, const uint8_t *da)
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
    rt_rx(s, f, n);
}

static void rt_beacon_tick(void *opaque)
{
    Rtl8733State *s = opaque;

    /* a driver that has stopped reading finds a few, not a backlog */
    if (rt_tuned(s) && s->rx.len < 8) {
        ap_beacon(s, NULL);
    }
    timer_mod(s->beacon, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + BEACON_US);
}

static void wpa_rx(void *opaque, const uint8_t *f, size_t n, uint32_t flags)
{
    rt_rx(opaque, f, n);
}

static void wpa_deauth(void *opaque, uint16_t reason)
{
    Rtl8733State *s = opaque;
    uint8_t f[32];
    size_t n = ap_hdr(s, f, FC_DEAUTH, s->sta);

    stw_le_p(f + n, reason);
    rt_rx(s, f, n + 2);
    s->associated = false;
}

static void ap_assoc(Rtl8733State *s, const uint8_t *sta, bool re)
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
        qemu_log("rtl8733bu: %02x:%02x:%02x:%02x:%02x:%02x associated\n",
                 sta[0], sta[1], sta[2], sta[3], sta[4], sta[5]);
    }
    rt_rx(s, f, n);
    atbm_wpa_associated(&s->wpa, s->bssid, sta);
}

/*
 * A data frame from the station.  Protected, it is either the chip's to
 * encrypt (sec: the descriptor's SEC_TYPE, TXENC on; header, CCMP header,
 * plaintext), which it does with the CAM's key for the access point, or
 * the driver's own CCMP, with the MIC.  Either way the access point is
 * handed the plaintext between the CCMP header and the MIC's room.
 */
static void ap_data(Rtl8733State *s, const uint8_t *frame, size_t n,
                    bool sec)
{
    const size_t hl = frame[0] == FC_QOS_DATA ? 26 : 24;
    g_autofree uint8_t *f = g_malloc0(n + ATBM_WPA_CCMP_MIC);
    uint8_t eth[2048];
    size_t p, end;

    /* an access point takes data only from the station that associated */
    if (!s->associated || n < hl || !(frame[1] & 1) ||
        memcmp(frame + 10, s->sta, 6)) {
        return;
    }
    memcpy(f, frame, n);
    if (frame[1] & FC1_PROTECTED) {
        if (!s->wpa.enabled || n < hl + ATBM_WPA_CCMP_HDR) {
            return;
        }
        if (sec && (rt_raw(s, REG_SECCFG) & SEC_TXENC)) {
            const uint32_t *e = rt_cam_find(s, s->bssid, false, 0);
            uint8_t key[16];

            if (!e) {
                return;
            }
            rt_cam_key(e, key);
            if (memcmp(key, s->wpa.ptk + 32, 16)) {
                if (s->trace) {
                    qemu_log("rtl8733bu: tx encrypted with a wrong key\n");
                }
                return;
            }
            n += ATBM_WPA_CCMP_MIC;     /* the MIC the chip appends */
        } else if (!atbm_ccmp(s->wpa.ptk + 32, f, hl, n, false)) {
            if (s->trace) {
                qemu_log("rtl8733bu: tx with a bad CCMP MIC\n");
            }
            return;
        }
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

/* A frame the station sent: true when the access point acknowledged it. */
static bool ap_tx(Rtl8733State *s, const uint8_t *f, size_t n, bool sec)
{
    if (n < 24 || !rt_tuned(s)) {
        return false;
    }
    if (s->trace) {
        qemu_log("rtl8733bu: tx fc 0x%02x%02x len %zu%s\n", f[1], f[0], n,
                 sec ? " (chip encrypts)" : "");
    }
    if (memcmp(f + 4, s->bssid, 6) && memcmp(f + 4, bcast, 6)) {
        return false;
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
        rt_rx(s, r, m + 6);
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
        ap_data(s, f, n, sec);
        break;
    }
    return !memcmp(f + 4, s->bssid, 6);
}

static bool rt_can_receive(NetClientState *nc)
{
    Rtl8733State *s = qemu_get_nic_opaque(nc);

    return rt_rx_on(s);
}

static ssize_t rt_receive(NetClientState *nc, const uint8_t *buf, size_t size)
{
    Rtl8733State *s = qemu_get_nic_opaque(nc);
    uint8_t f[24 + 8 + 6 + 2048 + ATBM_WPA_TRAILER_MAX];
    bool group;
    uint32_t flags = 0;
    size_t n = 24, mic;

    if (size < 14) {
        return size;
    }
    group = buf[0] & 1;
    if (!s->associated || !atbm_wpa_port_open(&s->wpa) ||
        24 + 8 + 6 + size - 12 + ATBM_WPA_TRAILER_MAX > sizeof(f) ||
        (!group && memcmp(buf, s->sta, 6)) || !rt_tuned(s)) {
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
    rt_rx(s, f, n);
    return size;
}

static NetClientInfo rt_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = rt_can_receive,
    .receive = rt_receive,
};

/* ---- bulk OUT: frames behind TX descriptors ---------------------------- */

/*
 * One transfer: TX descriptors, each followed (OFFSET bytes from its start,
 * plus PKT_OFFSET 8-byte units of padding) by TXPKTSIZE bytes, the next
 * descriptor 8-byte aligned after.
 */
static void rt_tx(Rtl8733State *s, const uint8_t *d, size_t n)
{
    size_t at = 0;

    while (at + TXDESC_LEN <= n) {
        const uint8_t *desc = d + at;
        uint32_t dw0 = ldl_le_p(desc), dw1 = ldl_le_p(desc + 4);
        uint32_t dw2 = ldl_le_p(desc + 8);
        size_t size = dw0 & 0xffff, off = (dw0 >> 16) & 0xff;
        size_t pad = ((dw1 >> 24) & 0x1f) * 8;
        uint8_t qsel = (dw1 >> 8) & 0x1f;
        bool acked;

        if (!size || off < TXDESC_LEN || at + off + pad + size > n) {
            break;
        }
        if (qsel == QSEL_BCN) {
            /* the reserved pages: the firmware, or the driver's templates */
            rt_set_raw(s, REG_DWBCN0_CTRL,
                       rt_raw(s, REG_DWBCN0_CTRL) | BCN_VALID);
        } else if (qsel != QSEL_H2C) {
            acked = ap_tx(s, desc + off + pad, size, (dw1 >> 22) & 3);
            if (dw2 & (1u << 19)) {
                rt_ccx(s, qsel, dw1 & 0x7f, acked);
            }
        }
        at = ROUND_UP(at + off + pad + size, 8);
    }
}

/* ---- the eFuse --------------------------------------------------------- */

/*
 * The logical map: what the driver parses (include/hal_pg.h, 8733B), as an
 * RTL8733BU module carries it.  TX power: 2.4 GHz CCK and BW40 bases and
 * the per-rate differences of path A, then path B, then 5 GHz.
 */
static void rt_logical_init(Rtl8733State *s)
{
    uint8_t *e = s->logical;
    int path;

    memset(e, 0xff, EFUSE_LOGICAL);
    stw_le_p(e + 0x00, 0x8129);         /* the map's ID */
    for (path = 0; path < 2; path++) {
        uint8_t *p = e + 0x10 + path * 42;

        memset(p, 0x2d, 6);             /* CCK, channel groups */
        memset(p + 6, 0x2d, 5);         /* BW40 */
        p[11] = 0xfe;                   /* HT20 / OFDM differences */
        memset(p + 12, 0xee, 6);
        memset(p + 18, 0x2a, 14);       /* 5 GHz BW40, groups */
        p[32] = 0xfe;
        memset(p + 33, 0xee, 9);
    }
    e[0xb8] = 0x20;                     /* channel plan: worldwide */
    e[0xb9] = 0x20;                     /* crystal cap */
    e[0xba] = 0x1a;                     /* thermal at calibration */
    e[0xbb] = 0xff;
    e[0xbc] = 0x00;                     /* PA / LNA types */
    e[0xbd] = e[0xbe] = e[0xbf] = e[0xc0] = 0x00;
    e[0xc1] = 0x00;                     /* board: no BT coexistence */
    e[0xc3] = 0xff;
    e[0xc4] = 0x01;                     /* version */
    e[0xc5] = 0x00;                     /* customer */
    e[0xc8] = 0x40;                     /* TSSI-offset power mode */
    e[0xc9] = 0x11;                     /* one antenna */
    e[0xca] = 0x04;                     /* RFE type */
    e[0xcb] = 0xff;
    stw_le_p(e + 0x100, 0x0bda);
    stw_le_p(e + 0x102, 0xb733);
    e[0x104] = 0x00;
    memcpy(e + 0x108, s->conf.macaddr.a, 6);
}

/*
 * Pack it into physical eFuse words the way PG tools do: a header per
 * 8-byte block that has anything (block << 4 | word-enable; blocks from 16
 * on take two bytes, ((block & 7) << 5) | 0xF then ((block >> 3) << 4) |
 * word-enable), then the enabled words; 0xFF ends it.
 */
static void rt_efuse_pack(Rtl8733State *s)
{
    size_t at = 0;
    int blk, w;

    memset(s->efuse, 0xff, EFUSE_PHYS);
    for (blk = 0; blk < EFUSE_LOGICAL / 8; blk++) {
        const uint8_t *l = s->logical + blk * 8;
        uint8_t wen = 0xf;

        for (w = 0; w < 4; w++) {
            if (l[2 * w] != 0xff || l[2 * w + 1] != 0xff) {
                wen &= ~(1u << w);
            }
        }
        if (wen == 0xf) {
            continue;
        }
        if (blk < 16) {
            s->efuse[at++] = blk << 4 | wen;
        } else {
            s->efuse[at++] = (blk & 7) << 5 | 0x0f;
            s->efuse[at++] = (blk >> 3) << 4 | wen;
        }
        for (w = 0; w < 4; w++) {
            if (!(wen & (1u << w))) {
                s->efuse[at++] = l[2 * w];
                s->efuse[at++] = l[2 * w + 1];
            }
        }
        assert(at < EFUSE_PHYS - 124);  /* inside the unprotected part */
    }
}

/* ---- registers --------------------------------------------------------- */

/* power-up, and APFM_OFF: the MAC's registers and state as from reset */
static void rt_power_off(Rtl8733State *s)
{
    memset(s->reg, 0, sizeof(s->reg));
    memset(s->cam, 0, sizeof(s->cam));
    s->reg[REG_CR] = CR_MAC_OFF;
    s->reg[0xF5] = 1;                   /* the power state: off */
    s->fw_ready = false;
    rt_flush(&s->rx);
    rt_flush(&s->c2h);
    s->xfer_len = s->xfer_pos = 0;
    s->xfer_zlp = false;
    memset(s->txlen, 0, sizeof(s->txlen));
    if (s->associated) {
        /* the access point stops hearing the station */
        s->associated = false;
        atbm_wpa_reset(&s->wpa);
    }
}

static uint32_t rt_read32(Rtl8733State *s, uint32_t a)
{
    uint32_t v = rt_raw(s, a);

    switch (a) {
    case REG_APS_FSMCO:
        return v | PWR_READY;
    case REG_SYS_ISO:
        return v | AUTOLOAD_SUS;
    case REG_SECURE_CTRL:
        return v | 1;                   /* the normal (not secure) download */
    case REG_WL_FUNC:
        return v | 1u << 2;
    case REG_MCUFW_CTRL:
        return (v & ~FW_INIT_RDY) | (s->fw_ready ? FW_INIT_RDY : 0);
    case REG_BT_SCOREBOARD:
    case REG_TXDMA_STATUS:
    case REG_RXDMA_STATUS:
    case REG_RXFF_PTR:
        return 0;
    case REG_SYS_CFG1:
        return CUT_D << 12;             /* not a test chip, 1T1R */
    case REG_SYS_CFG3:
        return 0;
    case REG_SYS_CFG2:
        return CHIP_ID_8733B;           /* and 0xFF is not USB 3 */
    case REG_HMETFR:
        return v & ~0xfu;               /* the four boxes are free */
    case REG_RXDMA_CTRL:
        return v | RXDMA_IDLE;
    case REG_TXPKT_EMPTY:
        return (v & 0xff0000ffu) | 0xff0000u | 0x06000000u;
    case REG_BT_STATUS:
        return v & ~1u;
    case REG_CAMCMD:
        return v & ~CAM_POLL;
    case REG_DDMA_CTRL:
        return v & ~(DDMA_OWN | DDMA_CHKSUM_STS);
    case REG_NCTL_RPT:
        return v & ~(1u << 26);
    case REG_HWTX_CNT:
        return (v & 0xffff0000u) | 100;
    case REG_USB_SPEED:
        return (v & ~0x300u) | 0x100u;  /* 0xFE11: high speed */
    case RF_A + 4 * RF_LOCK:
        return (v & RF_MASK) | 1u << 15;
    case RF_A + 4 * RF_THERMAL:
        return (v & RF_MASK & ~0x7eu) | (s->logical[0xba] & 0x3f) << 1;
    case RF_A:
    case RF_B:
        /* RF mode: the hardware TX the DPK started has stopped */
        if (((v >> 16) & 0xf) == 2 && (rt_raw(s, REG_HWTX_CTRL) & 0xf) == 2) {
            v = (v & ~0xf0000u) | 0x30000u;
        }
        return v & RF_MASK;
    }
    if ((a >= RF_A && a < RF_A + 0x400) || (a >= RF_B && a < RF_B + 0x400)) {
        return v & RF_MASK;
    }
    return v;
}

static void rt_cam_cmd(Rtl8733State *s, uint32_t v)
{
    unsigned id = (v >> 3) & (CAM_ENTRIES - 1), w = v & 7;

    if (!(v & CAM_POLL)) {
        return;
    }
    if (v & CAM_CLR) {
        memset(s->cam, 0, sizeof(s->cam));
    } else if (v & CAM_WE) {
        s->cam[id][w] = rt_raw(s, REG_CAMWRITE);
        if (w == 0) {
            rt_keys_installed(s);       /* word 0 goes last: the valid bit */
        }
    } else {
        rt_set_raw(s, REG_CAMREAD, s->cam[id][w]);
    }
}

/* a write of the bytes in mask of the dword at a, then what it starts */
static void rt_write32(Rtl8733State *s, uint32_t a, uint32_t val,
                       uint32_t mask)
{
    uint32_t old = rt_raw(s, a), v = (old & ~mask) | (val & mask);

    switch (a) {
    case REG_SYS_FUNC_EN:
        /* the MCU starts: the firmware is ready when it was downloaded */
        if ((v & CPU_EN) && !(old & CPU_EN) &&
            (rt_raw(s, REG_MCUFW_CTRL) & FW_DW_RDY)) {
            s->fw_ready = true;
            if (s->trace) {
                qemu_log("rtl8733bu: firmware running\n");
            }
        }
        if (!(v & CPU_EN)) {
            s->fw_ready = false;
        }
        break;
    case REG_APS_FSMCO:
        if (v & APFM_OFF) {
            rt_power_off(s);
            return;
        }
        if (v & APFM_ONMAC) {
            if (s->reg[REG_CR] == CR_MAC_OFF) {
                s->reg[REG_CR] = 0;
            }
            v &= ~APFM_ONMAC;
        }
        break;
    case REG_EFUSE_CTRL:
        if (!(v & EF_FLAG) && (mask & 0xff00)) {
            unsigned addr = (v >> 8) & 0x3ff;

            v = (v & ~0xffu) | (addr < EFUSE_PHYS ? s->efuse[addr] : 0xff) |
                EF_FLAG;
        }
        break;
    case REG_CR:
        if ((old & 0xff) == CR_MAC_OFF && !(mask & 0xff)) {
            v = (v & ~0xffu) | CR_MAC_OFF;
        }
        break;
    case REG_C2HEVT:
        if ((mask & 0xff) && (v & 0xff) == C2H_DEFEATURE_RSVD) {
            /*
             * The MAC hidden report: UUID, then hci_type 1 (a solo Wi-Fi
             * function), all Wi-Fi functions, BW up to 40 MHz and one
             * antenna, 802.11n; then 5 GHz support and no BT.
             */
            static const uint8_t rpt[13] = {
                0x00, 0x00, 0x00, 0x00, 0x01, 0x0f, 0x26, 0x08,
                0x00, 0x00, 0x00, 0x00, 0x02,
            };

            memcpy(s->reg + REG_C2HEVT + 2, rpt, sizeof(rpt));
            v = (v & ~0xffu) | C2H_MAC_HIDDEN_RPT;
        }
        break;
    case REG_DWBCN0_CTRL:
        /* BCN_VALID: write 1 to clear */
        if ((mask & BCN_VALID) && (val & BCN_VALID)) {
            v &= ~BCN_VALID;
        } else {
            v = (v & ~BCN_VALID) | (old & BCN_VALID);
        }
        break;
    case REG_AUTO_LLT:
        v &= ~AUTO_INIT_LLT;            /* the LLT is built at once */
        break;
    case REG_CAMCMD:
        rt_set_raw(s, a, v);
        rt_cam_cmd(s, v);
        return;
    case REG_DDMA_CTRL:
        v &= ~(DDMA_OWN | DDMA_CHKSUM_STS);  /* moved, and its sum good */
        break;
    case REG_NCTL_CTRL:
        if ((v & 1) && !(old & 1)) {
            rt_set_raw(s, REG_NCTL_DONE,
                       (rt_raw(s, REG_NCTL_DONE) & ~0xffu) | 0x55);
        }
        break;
    case REG_NCTL_RST:
        if (mask & 0xff) {
            rt_set_raw(s, REG_NCTL_DONE, rt_raw(s, REG_NCTL_DONE) & ~0xffu);
        }
        break;
    case REG_SECCFG:
        rt_set_raw(s, a, v);
        rt_keys_installed(s);
        return;
    }
    rt_set_raw(s, a, v);
}

static void rt_reg_read(Rtl8733State *s, uint32_t addr, uint8_t *data,
                        int len)
{
    int i;

    for (i = 0; i < len; i++) {
        uint32_t a = (addr + i) & 0xffff;

        data[i] = rt_read32(s, a & ~3) >> (8 * (a & 3));
    }
}

static void rt_reg_write(Rtl8733State *s, uint32_t addr, const uint8_t *data,
                         int len)
{
    int i = 0;

    /* a dword at a time, the bytes written in it masked */
    while (i < len) {
        uint32_t a = (addr + i) & 0xffff, base = a & ~3, val = 0, mask = 0;

        for (; i < len && ((addr + i) & 0xfffc) == base; i++) {
            unsigned sh = 8 * ((addr + i) & 3);

            val |= (uint32_t)data[i] << sh;
            mask |= 0xffu << sh;
        }
        rt_write32(s, base, val, mask);
    }
}

/* ---- USB --------------------------------------------------------------- */

static void rt_reset(Rtl8733State *s)
{
    rt_power_off(s);
    s->c2h_seq = 0;
}

static void rt_handle_control(USBDevice *dev, USBPacket *p, int request,
                              int value, int index, int length, uint8_t *data)
{
    Rtl8733State *s = RTL8733BU(dev);

    if (usb_desc_handle_control(dev, p, request, value, index, length,
                                data) >= 0) {
        return;
    }
    switch (request) {
    case VendorDeviceRequest | REQ_REG:
        length = MIN(length, 254);
        rt_reg_read(s, value, data, length);
        p->actual_length = length;
        break;
    case VendorDeviceOutRequest | REQ_REG:
        rt_reg_write(s, value, data, MIN(length, 254));
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "rtl8733bu: control 0x%04x value 0x%x index "
                      "0x%x len %d\n", request, value, index, length);
        p->status = USB_RET_STALL;
        break;
    }
}

static void rt_handle_data(USBDevice *dev, USBPacket *p)
{
    Rtl8733State *s = RTL8733BU(dev);

    if (p->pid == USB_TOKEN_IN) {
        size_t n;

        if (p->ep->nr != EP_IN_DATA) {
            p->status = USB_RET_NAK;    /* the interrupt endpoint: silent */
            return;
        }
        if (s->xfer_zlp) {
            s->xfer_zlp = false;        /* ends a transfer of whole packets */
            return;
        }
        if (s->xfer_pos >= s->xfer_len && !rt_next_xfer(s)) {
            p->status = USB_RET_NAK;
            return;
        }
        n = MIN(s->xfer_len - s->xfer_pos, p->iov.size);
        usb_packet_copy(p, s->xfer + s->xfer_pos, n);
        s->xfer_pos += n;
        if (s->xfer_pos >= s->xfer_len && n == p->iov.size &&
            !(n % 512)) {
            s->xfer_zlp = true;
        }
    } else {
        /*
         * A transfer ends with a packet shorter than the endpoint's 512
         * bytes (the driver never sends a multiple of it); a host may hand
         * over several packets at once.
         */
        int i = p->ep->nr - EP_OUT_HIGH;
        size_t n = p->iov.size;

        if (i < 0 || i > 2) {
            p->status = USB_RET_STALL;
            return;
        }
        if (n > TXBUF_MAX - s->txlen[i]) {
            s->txlen[i] = 0;            /* nothing the driver sends */
            if (n > TXBUF_MAX) {
                p->status = USB_RET_STALL;
                return;
            }
        }
        usb_packet_copy(p, s->txbuf[i] + s->txlen[i], n);
        s->txlen[i] += n;
        /* a zero-length packet ends a transfer of whole packets */
        if ((n % 512 || !n) && s->txlen[i]) {
            rt_tx(s, s->txbuf[i], s->txlen[i]);
            s->txlen[i] = 0;
        }
    }
}

static void rt_handle_reset(USBDevice *dev)
{
    rt_reset(RTL8733BU(dev));
}

enum { STR_MANUFACTURER = 1, STR_PRODUCT, STR_SERIAL };

static const USBDescStrings rt_strings = {
    [STR_MANUFACTURER] = "Realtek",
    [STR_PRODUCT]      = "802.11n WLAN Adapter",
    [STR_SERIAL]       = "00e04c000001",
};

#define RT_EP(addr, attr, mps, intv) {                  \
        .bEndpointAddress = addr,                       \
        .bmAttributes     = attr,                       \
        .wMaxPacketSize   = mps,                        \
        .bInterval        = intv,                       \
    }

/*
 * The driver takes the IN endpoints in order (the first is the bulk IN it
 * receives on) and maps the bulk OUTs to HALMAC's queues by count.
 */
#define RT_IFACE(mps) {                                                 \
    .bInterfaceNumber   = 0,                                            \
    .bNumEndpoints      = 5,                                            \
    .bInterfaceClass    = USB_CLASS_VENDOR_SPEC,                        \
    .bInterfaceSubClass = 0xff,                                         \
    .bInterfaceProtocol = 0xff,                                         \
    .eps = (USBDescEndpoint[]) {                                        \
        RT_EP(USB_DIR_IN | EP_IN_DATA, USB_ENDPOINT_XFER_BULK, mps, 0), \
        RT_EP(EP_OUT_HIGH, USB_ENDPOINT_XFER_BULK, mps, 0),             \
        RT_EP(EP_OUT_NORMAL, USB_ENDPOINT_XFER_BULK, mps, 0),           \
        RT_EP(EP_OUT_LOW, USB_ENDPOINT_XFER_BULK, mps, 0),              \
        RT_EP(USB_DIR_IN | EP_IN_INT, USB_ENDPOINT_XFER_INT, 64, 3),    \
    },                                                                  \
}

static const USBDescIface rt_iface_full = RT_IFACE(64);
static const USBDescIface rt_iface_high = RT_IFACE(512);

#define RT_DEVICE(iface) {                              \
    .bcdUSB             = 0x0200,                       \
    .bMaxPacketSize0    = 64,                           \
    .bNumConfigurations = 1,                            \
    .confs = (USBDescConfig[]) {                        \
        {                                               \
            .bNumInterfaces      = 1,                   \
            .bConfigurationValue = 1,                   \
            .bmAttributes        = USB_CFG_ATT_ONE,     \
            .bMaxPower           = 250,                 \
            .nif = 1,                                   \
            .ifs = &(iface),                            \
        },                                              \
    },                                                  \
}

static const USBDescDevice rt_dev_full = RT_DEVICE(rt_iface_full);
static const USBDescDevice rt_dev_high = RT_DEVICE(rt_iface_high);

static const USBDesc rt_desc = {
    .id = {
        .idVendor          = 0x0bda,
        .idProduct         = 0xb733,
        .bcdDevice         = 0x0200,
        .iManufacturer     = STR_MANUFACTURER,
        .iProduct          = STR_PRODUCT,
        .iSerialNumber     = STR_SERIAL,
    },
    .full = &rt_dev_full,
    .high = &rt_dev_high,
    .str  = rt_strings,
};

static void rt_realize(USBDevice *dev, Error **errp)
{
    Rtl8733State *s = RTL8733BU(dev);

    if (!s->ssid) {
        s->ssid = g_strdup("OpenIPC");
    }
    dev->speed = USB_SPEED_HIGH;
    dev->speedmask = USB_SPEED_MASK_HIGH;
    dev->usb_desc = &rt_desc;
    usb_desc_init(dev);
    QSIMPLEQ_INIT(&s->rx.q);
    QSIMPLEQ_INIT(&s->c2h.q);
    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    memcpy(s->bssid, s->conf.macaddr.a, 6);
    s->bssid[0] = 0x02;
    s->bssid[5] ^= 0x80;
    rt_logical_init(s);
    rt_efuse_pack(s);
    if (!atbm_wpa_init(&s->wpa, s->psk, s->ssid, &s->wpa_opts, "rtl8733bu",
                       s->trace, s, wpa_rx, wpa_deauth, &s->ap_seq, errp)) {
        return;
    }
    if (s->wpa.tkip || s->wpa.pmf) {
        error_setg(errp, "rtl8733bu-wifi: only cipher=ccmp, pmf=off is "
                   "modelled");
        atbm_wpa_free(&s->wpa);
        return;
    }
    rt_reset(s);
    s->beacon = timer_new_us(QEMU_CLOCK_VIRTUAL, rt_beacon_tick, s);
    timer_mod(s->beacon, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + BEACON_US);
    s->nic = qemu_new_nic(&rt_net_info, &s->conf,
                          object_get_typename(OBJECT(s)),
                          DEVICE(s)->id, &DEVICE(s)->mem_reentrancy_guard, s);
}

static void rt_unrealize(USBDevice *dev)
{
    Rtl8733State *s = RTL8733BU(dev);

    timer_free(s->beacon);
    atbm_wpa_free(&s->wpa);
    qemu_del_nic(s->nic);
    rt_flush(&s->rx);
    rt_flush(&s->c2h);
}

static bool rt_get_selftest(Object *obj, Error **errp)
{
    return atbm_wpa_selftest();
}

static const Property rt_props[] = {
    DEFINE_NIC_PROPERTIES(Rtl8733State, conf),
    DEFINE_PROP_STRING("ssid", Rtl8733State, ssid),
    /* a WPA2-PSK passphrase (8..63 characters); unset, the network is open */
    DEFINE_PROP_STRING("psk", Rtl8733State, psk),
    DEFINE_ATBM_WPA_PROPERTIES(Rtl8733State, wpa_opts),
    DEFINE_PROP_UINT8("channel", Rtl8733State, channel, 6),
    DEFINE_PROP_BOOL("trace", Rtl8733State, trace, false),
};

static void rt_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    USBDeviceClass *uc = USB_DEVICE_CLASS(klass);

    uc->realize        = rt_realize;
    uc->unrealize      = rt_unrealize;
    uc->product_desc   = "Realtek RTL8733BU USB Wi-Fi";
    uc->usb_desc       = &rt_desc;
    uc->handle_attach  = usb_desc_attach;
    uc->handle_reset   = rt_handle_reset;
    uc->handle_control = rt_handle_control;
    uc->handle_data    = rt_handle_data;
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
    device_class_set_props(dc, rt_props);
    object_class_property_add_bool(klass, "selftest", rt_get_selftest, NULL);
}

static const TypeInfo rt_info = {
    .name          = TYPE_RTL8733BU,
    .parent        = TYPE_USB_DEVICE,
    .instance_size = sizeof(Rtl8733State),
    .class_init    = rt_class_init,
};

static void rt_register_types(void)
{
    type_register_static(&rt_info);
}

type_init(rt_register_types)
