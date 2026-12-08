/*
 * Anyka AK39xx UART.
 *
 * Not a 16550: the UART has no data register.  Its TX and RX buffers are
 * fixed 128-byte areas of L2 memory (UART n at 0x48001000 + 0x100 n and
 * + 0x80, hw/misc/ak-l2.c), and the registers only start and account for
 * transfers (kernel drivers/tty/serial/ak_uart.[ch], U-Boot serial_ak39.c):
 *
 *   0x00 CONF1  15:0 baud divider, 21 enable; 28 / 29 clear the TX / RX
 *               state (29 also restarts the RX ring at 0), 30 / 31 the
 *               RX / TX address
 *   0x04 CONF2  status and enables: 0 TX empty, 1 RX buffer full, 2 RX
 *               timeout, 3 RX error, 15:4 bytes to send, 16 start sending
 *               them, 19 TX done; enables 21 RX full, 22 timeout, 23 error,
 *               24 TX empty, 27 TX done, 28 RX threshold, 29 TX threshold;
 *               30 / 31 RX / TX threshold reached.  1, 2, 3, 30 and 31 are
 *               write-1-to-clear
 *   0x08 DATA   19:13 where the next received byte goes in the RX ring,
 *               12:0 bytes still to send
 *   0x0C THRESH 4:0 RX threshold, 5 clear the RX count, 31 receive on
 *   0x18 STOP / TIMEOUT    stored
 *
 * TX done (19) is a live "transmitter idle" flag, not a latched event:
 * U-Boot clears the TX state, starts a byte and waits for 19; the 3.4
 * kernel's start_tx() only enables the TX-done interrupt and expects it to
 * fire straight away when idle -- also after set_termios() has cleared the
 * TX state, which would otherwise stall the tty for good.  A send completes
 * at once here, so the transmitter is always idle.
 *
 * Received bytes go into the ring, with the timeout status raised (the
 * drivers' signal to drain it) and the threshold one once enough have
 * come.  U-Boot's tstc() looks only at the
 * threshold status and nothing ever clears it there, so a read of DATA --
 * which is how both U-Boot and the kernel find the new bytes -- clears it
 * too; the kernel acknowledges it explicitly anyway.
 *
 * Bytes arrive here as fast as the chardev sends them, not at the line's
 * baud rate, so the ring would be overrun by any burst the driver has not
 * had the time to drain.  The model takes at most half a ring of bytes
 * the driver has not yet been told about (it learns where the ring has got
 * to by reading DATA, and copies up to there), and the chardev waits.
 *
 * A break on the line (the chardev's CHR_EVENT_BREAK: a telnet IAC BREAK,
 * or QMP's "send-break") is what a UART samples when RX is held low past a
 * stop bit: a 0x00 byte with a framing error.  It goes into the ring like
 * any byte, and RX error (3) is raised with the timeout status, so the
 * driver sees both in one interrupt -- the error, and the NUL to drop
 * (OpenIPC/linux#383's ak_uart.c treats exactly that as BREAK and arms
 * Magic SysRq).  This UART has no separate break status.  Nothing is
 * latched while RX is off.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "chardev/char-fe.h"
#include "hw/irq.h"
#include "hw/misc/ak-l2.h"
#include "hw/qdev-properties.h"
#include "hw/qdev-properties-system.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_AK_UART "ak-uart"
OBJECT_DECLARE_SIMPLE_TYPE(AkUartState, AK_UART)

#define R_CONF1         0x00
#define R_CONF2         0x04
#define R_DATA          0x08
#define R_THRESH        0x0C
#define R_RXBUF         0x10
#define R_STOP          0x18

#define CONF1_RX_CLR    (1u << 29)
#define CONF1_RXADDR_CLR (1u << 30)
#define CONF1_CMDS      0xF0000000u

#define CONF2_TX_EMPTY  (1u << 0)
#define CONF2_RX_FULL   (1u << 1)
#define CONF2_TIMEOUT   (1u << 2)
#define CONF2_RX_ERR    (1u << 3)
#define CONF2_TX_CNT(v) (((v) >> 4) & 0xFFF)
#define CONF2_TX_GO     (1u << 16)
#define CONF2_TX_END    (1u << 19)
#define CONF2_EN_RXFULL (1u << 21)
#define CONF2_EN_TMO    (1u << 22)
#define CONF2_EN_ERR    (1u << 23)
#define CONF2_EN_TXEMP  (1u << 24)
#define CONF2_EN_TXEND  (1u << 27)
#define CONF2_EN_RXTH   (1u << 28)
#define CONF2_EN_TXTH   (1u << 29)
#define CONF2_RX_TH     (1u << 30)
#define CONF2_TX_TH     (1u << 31)
#define CONF2_W1C       (CONF2_RX_FULL | CONF2_TIMEOUT | CONF2_RX_ERR | \
                         CONF2_RX_TH | CONF2_TX_TH)
#define CONF2_STATUS    (CONF2_W1C | CONF2_TX_EMPTY | CONF2_TX_END)

#define THRESH_RX_CLR   (1u << 5)
#define THRESH_RX_ON    (1u << 31)

#define AK_UART_TX_SIZE 128

struct AkUartState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    CharFrontend chr;
    qemu_irq irq;
    AkL2State *l2;

    uint32_t conf1;
    uint32_t conf2;
    uint32_t thresh;
    uint32_t stop;
    uint32_t rx_pos;        /* producer index in the RX ring */
    uint32_t rx_count;      /* bytes since the RX count was cleared */
    uint32_t rx_untold;     /* bytes since the driver last read DATA */
    uint32_t index;
};

static void ak_uart_update_irq(AkUartState *s)
{
    uint32_t c = s->conf2;
    bool level = ((c & CONF2_RX_TH) && (c & CONF2_EN_RXTH)) ||
                 ((c & CONF2_TX_END) && (c & CONF2_EN_TXEND)) ||
                 ((c & CONF2_TIMEOUT) && (c & CONF2_EN_TMO)) ||
                 ((c & CONF2_RX_ERR) && (c & CONF2_EN_ERR)) ||
                 ((c & CONF2_RX_FULL) && (c & CONF2_EN_RXFULL)) ||
                 ((c & CONF2_TX_EMPTY) && (c & CONF2_EN_TXEMP)) ||
                 ((c & CONF2_TX_TH) && (c & CONF2_EN_TXTH));

    qemu_set_irq(s->irq, level);
}

static void ak_uart_send(AkUartState *s, unsigned count)
{
    const uint8_t *tx = ak_l2_mem(s->l2) + AK_L2_UART_TX(s->index);
    uint8_t buf[AK_UART_TX_SIZE];
    unsigned i;

    for (i = 0; i < count; i++) {
        buf[i % AK_UART_TX_SIZE] = tx[i % AK_UART_TX_SIZE];
        if (i % AK_UART_TX_SIZE == AK_UART_TX_SIZE - 1 || i == count - 1) {
            qemu_chr_fe_write_all(&s->chr, buf, i % AK_UART_TX_SIZE + 1);
        }
    }
}

static int ak_uart_can_receive(void *opaque)
{
    AkUartState *s = opaque;

    if (!(s->thresh & THRESH_RX_ON) ||
        s->rx_untold >= AK_L2_UART_RX_SIZE / 2) {
        return 0;
    }
    return MIN(AK_L2_UART_RX_SIZE / 4, AK_L2_UART_RX_SIZE / 2 - s->rx_untold);
}

static void ak_uart_receive(void *opaque, const uint8_t *buf, int size);

static void ak_uart_event(void *opaque, QEMUChrEvent event)
{
    AkUartState *s = opaque;
    static const uint8_t nul;

    if (event != CHR_EVENT_BREAK || !(s->thresh & THRESH_RX_ON)) {
        return;
    }
    s->conf2 |= CONF2_RX_ERR;
    ak_uart_receive(s, &nul, 1);
}

static void ak_uart_receive(void *opaque, const uint8_t *buf, int size)
{
    AkUartState *s = opaque;
    uint8_t *rx = ak_l2_mem(s->l2) + AK_L2_UART_RX(s->index);
    uint32_t th = MAX(s->thresh & 0x1F, 1);
    int i;

    for (i = 0; i < size; i++) {
        rx[s->rx_pos] = buf[i];
        s->rx_pos = (s->rx_pos + 1) % AK_L2_UART_RX_SIZE;
    }
    s->rx_count += size;
    s->rx_untold += size;
    s->conf2 |= CONF2_TIMEOUT;
    if (s->rx_count >= th) {
        s->conf2 |= CONF2_RX_TH;
    }
    ak_uart_update_irq(s);
}

static uint64_t ak_uart_read(void *opaque, hwaddr offset, unsigned size)
{
    AkUartState *s = opaque;

    switch (offset) {
    case R_CONF1:
        return s->conf1;
    case R_CONF2:
        return s->conf2;
    case R_DATA:
        if (s->conf2 & CONF2_RX_TH) {
            s->conf2 &= ~CONF2_RX_TH;
            ak_uart_update_irq(s);
        }
        if (s->rx_untold) {
            /* the driver copies up to here next: room for more */
            s->rx_untold = 0;
            qemu_chr_fe_accept_input(&s->chr);
        }
        return s->rx_pos << 13;
    case R_THRESH:
        return (s->thresh & ~(0xFFFu << 12)) |
               (MIN(s->rx_count, 0xFFF) << 12);
    case R_STOP:
        return s->stop;
    case R_RXBUF:
        return 0;
    default:
        qemu_log_mask(LOG_UNIMP, "ak-uart: read of 0x%02" HWADDR_PRIx "\n",
                      offset);
        return 0;
    }
}

static void ak_uart_write(void *opaque, hwaddr offset, uint64_t val,
                          unsigned size)
{
    AkUartState *s = opaque;

    switch (offset) {
    case R_CONF1:
        s->conf1 = val & ~CONF1_CMDS;
        if (val & (CONF1_RX_CLR | CONF1_RXADDR_CLR)) {
            s->rx_pos = 0;
            s->rx_count = 0;
            s->rx_untold = 0;
            s->conf2 &= ~(CONF2_TIMEOUT | CONF2_RX_TH | CONF2_RX_FULL);
        }
        break;
    case R_CONF2:
        s->conf2 = (s->conf2 & CONF2_STATUS & ~(val & CONF2_W1C)) |
                   (val & ~(CONF2_STATUS | CONF2_TX_GO));
        if (val & CONF2_TX_GO) {
            ak_uart_send(s, CONF2_TX_CNT(val));
        }
        break;
    case R_THRESH:
        s->thresh = val & ~THRESH_RX_CLR;
        if (val & THRESH_RX_CLR) {
            s->rx_count = 0;
        }
        if (val & THRESH_RX_ON) {
            qemu_chr_fe_accept_input(&s->chr);
        }
        break;
    case R_STOP:
        s->stop = val;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "ak-uart: write 0x%08" PRIx64 " to 0x%02"
                      HWADDR_PRIx "\n", val, offset);
        return;
    }
    ak_uart_update_irq(s);
}

static const MemoryRegionOps ak_uart_ops = {
    .read = ak_uart_read,
    .write = ak_uart_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void ak_uart_reset(DeviceState *dev)
{
    AkUartState *s = AK_UART(dev);

    s->conf1 = 0;
    s->conf2 = CONF2_TX_EMPTY | CONF2_TX_END;
    s->thresh = 0;
    s->stop = 0;
    s->rx_pos = 0;
    s->rx_count = 0;
    s->rx_untold = 0;
    ak_uart_update_irq(s);
}

static void ak_uart_realize(DeviceState *dev, Error **errp)
{
    AkUartState *s = AK_UART(dev);

    if (!s->l2) {
        error_setg(errp, "ak-uart: the 'l2' link is required");
        return;
    }
    qemu_chr_fe_set_handlers(&s->chr, ak_uart_can_receive, ak_uart_receive,
                             ak_uart_event, NULL, s, NULL, true);
}

static void ak_uart_init(Object *obj)
{
    AkUartState *s = AK_UART(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &ak_uart_ops, s, TYPE_AK_UART,
                          0x8000);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
}

static const Property ak_uart_properties[] = {
    DEFINE_PROP_CHR("chardev", AkUartState, chr),
    DEFINE_PROP_LINK("l2", AkUartState, l2, TYPE_AK_L2, AkL2State *),
    DEFINE_PROP_UINT32("index", AkUartState, index, 0),
};

static int ak_uart_post_load(void *opaque, int version_id)
{
    ak_uart_update_irq(opaque);
    return 0;
}

static const VMStateDescription vmstate_ak_uart = {
    .name = TYPE_AK_UART,
    .version_id = 2,
    .minimum_version_id = 1,
    .post_load = ak_uart_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(conf1, AkUartState),
        VMSTATE_UINT32(conf2, AkUartState),
        VMSTATE_UINT32(thresh, AkUartState),
        VMSTATE_UINT32(stop, AkUartState),
        VMSTATE_UINT32(rx_pos, AkUartState),
        VMSTATE_UINT32(rx_count, AkUartState),
        VMSTATE_UINT32_V(rx_untold, AkUartState, 2),
        VMSTATE_END_OF_LIST()
    }
};

static void ak_uart_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = ak_uart_realize;
    dc->vmsd = &vmstate_ak_uart;
    device_class_set_legacy_reset(dc, ak_uart_reset);
    device_class_set_props(dc, ak_uart_properties);
}

static const TypeInfo ak_uart_info = {
    .name          = TYPE_AK_UART,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(AkUartState),
    .instance_init = ak_uart_init,
    .class_init    = ak_uart_class_init,
};


/*
 * The AV130's UART ("anyka,ak3918av100plus-uart" in its U-Boot DT,
 * "anyka,ak3918av130-uart0" in the kernel's), as its U-Boot driver
 * (ak_serialv2.c) and the AV130 SDK's kernel driver (drivers/tty/serial/
 * ak_uartv2.c) use it:
 *
 *   0x00  CFG: 25 enable, 26 / 27 RX / TX enable; 28 / 29 clear the RX /
 *         TX FIFO, self-clearing (the kernel waits on 28 at open)
 *   0x04  RX threshold: 31 on, 11:0 the threshold less one; 27:16 the
 *         bytes received since the last threshold (read only)
 *   0x0C  data: a write sends bits 23:16, a read takes the next received
 *         byte in 7:0
 *   0x14  baud divider (15:0) and fraction
 *   0x18  status: 0 TX threshold, 1 TX FIFO empty (always: sending is
 *         instant), 2 TX FIFO full (never); 8 RX threshold, 9 break, 10 RX
 *         timeout, 17 TX end, set by a send; 3..18 are write-1-to-clear
 *   0x1C  17: received bytes go to L2 memory (below)
 *   0x20  interrupt enables, each at its status bit's position
 *   0x30  31: RX timeout on, 15:0 its length (stored)
 *   0x38  25:16 bytes in the RX FIFO
 *
 * Received bytes go one of two ways.  U-Boot reads them from the data
 * register: a FIFO, whose RX threshold and timeout status stay raised
 * while bytes wait.  The kernel sets 0x1C bit 17 instead, and the UART
 * writes them into its 128-byte ring in L2 memory (UART n's at 0x1080 +
 * 0x100 n, as on the older UARTs), where the driver copies them from.  It
 * finds how far the UART got from the count in 0x04 and from how many RX
 * threshold interrupts it has taken ("rxcount + rx_th_int_cnt * rx_th" --
 * the core has no readable ring offset, the SDK's own comment says), so
 * the count starts again at 0 at each threshold, and the threshold and
 * timeout are events the driver clears, not levels.  Clearing the ring's
 * L2 buffer (CONBUF8_15 bit 17 + 2n) starts the ring at 0; turning the
 * threshold off (0x04 bit 31) starts the count at 0 -- the driver does
 * both together when the port opens.  The model takes no more than one
 * threshold's worth of bytes the driver has not yet been told about, so a
 * chardev that sends faster than the guest drains loses nothing.
 *
 * A break on the line (CHR_EVENT_BREAK) raises the break status (9) with
 * the 0x00 byte a UART samples from a held-low line, into whichever of the
 * two the bytes go to (OpenIPC/linux#384 enables it as an interrupt and
 * drops that NUL).
 */
#define TYPE_AK_UART2 "ak-uart2"
OBJECT_DECLARE_SIMPLE_TYPE(AkUart2State, AK_UART2)

#define AK_UART2_FIFO 64

struct AkUart2State {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    CharFrontend chr;
    qemu_irq irq;
    AkL2State *l2;
    uint32_t index;
    uint32_t regs[0x40 / 4];
    uint8_t rx[AK_UART2_FIFO];
    uint32_t rx_head, rx_len;
    /* L2 mode: the ring's next byte, the threshold count, bytes not told */
    uint32_t ring_pos, th_count, untold;
};

#define AK_UART2_CFG_RX_CLR     (1u << 28)
#define AK_UART2_CFG_TX_CLR     (1u << 29)
#define AK_UART2_TH_ON          (1u << 31)
#define AK_UART2_ST_TX_TH       (1u << 0)
#define AK_UART2_ST_TX_EMPTY    (1u << 1)
#define AK_UART2_ST_RX_TH       (1u << 8)
#define AK_UART2_ST_BREAK       (1u << 9)
#define AK_UART2_ST_RX_TIMEOUT  (1u << 10)
#define AK_UART2_ST_TX_END      (1u << 17)
#define AK_UART2_ST_W1C         0x0007FFF8u
#define AK_UART2_ALT_DMA_RX     (1u << 17)

/* Status: the sticky bits kept in regs[], and the levels. */
static uint32_t ak_uart2_status(AkUart2State *s)
{
    return s->regs[0x18 / 4] | AK_UART2_ST_TX_TH | AK_UART2_ST_TX_EMPTY;
}

static void ak_uart2_update_irq(AkUart2State *s)
{
    qemu_set_irq(s->irq, !!(ak_uart2_status(s) & s->regs[0x20 / 4] &
                            0x7FFFF));
}

static bool ak_uart2_to_l2(AkUart2State *s)
{
    return s->l2 && (s->regs[0x1C / 4] & AK_UART2_ALT_DMA_RX);
}

static int ak_uart2_can_receive(void *opaque)
{
    AkUart2State *s = opaque;

    if (ak_uart2_to_l2(s)) {
        uint32_t room = s->untold < AK_L2_UART_RX_SIZE / 2 ?
                        AK_L2_UART_RX_SIZE / 2 - s->untold : 0;

        if (s->regs[0x04 / 4] & AK_UART2_TH_ON) {
            /*
             * The driver counts threshold crossings one interrupt at a
             * time, from a single sticky status bit: a line at its baud
             * rate never crosses twice before it is told.  So bytes come
             * up to the next crossing, and while one is unacknowledged
             * only up to the one after it.
             */
            uint32_t th = (s->regs[0x04 / 4] & 0xFFF) + 1;
            uint32_t to_cross = th - MIN(s->th_count, th - 1);

            room = MIN(room, (s->regs[0x18 / 4] & AK_UART2_ST_RX_TH) ?
                             to_cross - 1 : to_cross);
        }
        return room;
    }
    return AK_UART2_FIFO - s->rx_len;
}

/* Bytes into the L2 ring, counting towards the RX threshold */
static void ak_uart2_ring(AkUart2State *s, const uint8_t *buf, int size)
{
    uint8_t *ring = ak_l2_mem(s->l2) + AK_L2_UART_RX(s->index);
    uint32_t th = (s->regs[0x04 / 4] & 0xFFF) + 1;
    int i;

    if (ak_l2_uart_cleared(s->l2, 2 * s->index + 1)) {
        s->ring_pos = 0;
    }
    for (i = 0; i < size; i++) {
        ring[s->ring_pos] = buf[i];
        s->ring_pos = (s->ring_pos + 1) % AK_L2_UART_RX_SIZE;
        if ((s->regs[0x04 / 4] & AK_UART2_TH_ON) && ++s->th_count >= th) {
            s->th_count = 0;
            s->regs[0x18 / 4] |= AK_UART2_ST_RX_TH;
        }
    }
    s->untold += size;
    s->regs[0x18 / 4] |= AK_UART2_ST_RX_TIMEOUT;
}

static void ak_uart2_receive(void *opaque, const uint8_t *buf, int size)
{
    AkUart2State *s = opaque;
    int i;

    if (ak_uart2_to_l2(s)) {
        ak_uart2_ring(s, buf, size);
    } else {
        for (i = 0; i < size && s->rx_len < AK_UART2_FIFO; i++) {
            s->rx[(s->rx_head + s->rx_len++) % AK_UART2_FIFO] = buf[i];
        }
        s->regs[0x18 / 4] |= AK_UART2_ST_RX_TH | AK_UART2_ST_RX_TIMEOUT;
    }
    ak_uart2_update_irq(s);
}

static void ak_uart2_event(void *opaque, QEMUChrEvent event)
{
    AkUart2State *s = opaque;
    static const uint8_t nul;

    if (event != CHR_EVENT_BREAK) {
        return;
    }
    s->regs[0x18 / 4] |= AK_UART2_ST_BREAK;
    ak_uart2_receive(s, &nul, 1);
}

static uint64_t ak_uart2_read(void *opaque, hwaddr offset, unsigned size)
{
    AkUart2State *s = opaque;
    uint8_t c;

    switch (offset) {
    case 0x04:
        return (s->regs[0x04 / 4] & ~0x0FFF0000u) | (s->th_count << 16);
    case 0x0C:
        if (!s->rx_len) {
            return 0;
        }
        c = s->rx[s->rx_head];
        s->rx_head = (s->rx_head + 1) % AK_UART2_FIFO;
        if (!--s->rx_len) {
            /* the RX events last only while bytes wait */
            s->regs[0x18 / 4] &= ~(AK_UART2_ST_RX_TH | AK_UART2_ST_RX_TIMEOUT);
        }
        ak_uart2_update_irq(s);
        qemu_chr_fe_accept_input(&s->chr);
        return c;
    case 0x18:
        return ak_uart2_status(s);
    case 0x38:
        return (s->regs[0x38 / 4] & ~0x03FF0000u) | (s->rx_len << 16);
    }
    return offset < sizeof(s->regs) ? s->regs[offset / 4] : 0;
}

static void ak_uart2_write(void *opaque, hwaddr offset, uint64_t val,
                           unsigned size)
{
    AkUart2State *s = opaque;
    uint8_t c;

    switch (offset) {
    case 0x00:
        if (val & AK_UART2_CFG_RX_CLR) {
            s->rx_head = s->rx_len = 0;
            s->regs[0x18 / 4] &= ~(AK_UART2_ST_RX_TH | AK_UART2_ST_RX_TIMEOUT);
            qemu_chr_fe_accept_input(&s->chr);
        }
        s->regs[0] = val & ~(AK_UART2_CFG_RX_CLR | AK_UART2_CFG_TX_CLR);
        break;
    case 0x04:
        if (!(val & AK_UART2_TH_ON)) {
            s->th_count = 0;
        }
        s->regs[0x04 / 4] = val & ~0x0FFF0000u;
        break;
    case 0x0C:
        c = val >> 16;
        qemu_chr_fe_write_all(&s->chr, &c, 1);
        s->regs[0x18 / 4] |= AK_UART2_ST_TX_END;
        break;
    case 0x18:
        s->regs[0x18 / 4] &= ~((uint32_t)val & AK_UART2_ST_W1C);
        if (ak_uart2_to_l2(s)) {
            if (val & (AK_UART2_ST_RX_TH | AK_UART2_ST_RX_TIMEOUT)) {
                /* the driver is told: it copies the ring next */
                s->untold = 0;
                qemu_chr_fe_accept_input(&s->chr);
            }
        } else if (s->rx_len) {
            /* bytes still waiting raise the RX events again */
            s->regs[0x18 / 4] |= AK_UART2_ST_RX_TH | AK_UART2_ST_RX_TIMEOUT;
        }
        break;
    default:
        if (offset < sizeof(s->regs)) {
            s->regs[offset / 4] = val;
        }
        break;
    }
    ak_uart2_update_irq(s);
}

static const MemoryRegionOps ak_uart2_ops = {
    .read = ak_uart2_read,
    .write = ak_uart2_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void ak_uart2_reset(DeviceState *dev)
{
    AkUart2State *s = AK_UART2(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[0x18 / 4] = AK_UART2_ST_TX_END;
    s->rx_head = s->rx_len = 0;
    s->ring_pos = s->th_count = s->untold = 0;
    ak_uart2_update_irq(s);
}

static void ak_uart2_realize(DeviceState *dev, Error **errp)
{
    AkUart2State *s = AK_UART2(dev);

    qemu_chr_fe_set_handlers(&s->chr, ak_uart2_can_receive, ak_uart2_receive,
                             ak_uart2_event, NULL, s, NULL, true);
}

static void ak_uart2_init(Object *obj)
{
    AkUart2State *s = AK_UART2(obj);

    memory_region_init_io(&s->iomem, obj, &ak_uart2_ops, s, TYPE_AK_UART2,
                          0x8000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const Property ak_uart2_properties[] = {
    DEFINE_PROP_CHR("chardev", AkUart2State, chr),
    DEFINE_PROP_LINK("l2", AkUart2State, l2, TYPE_AK_L2, AkL2State *),
    DEFINE_PROP_UINT32("index", AkUart2State, index, 0),
};

static int ak_uart2_post_load(void *opaque, int version_id)
{
    AkUart2State *s = opaque;

    if (s->rx_head >= AK_UART2_FIFO || s->rx_len > AK_UART2_FIFO ||
        s->ring_pos >= AK_L2_UART_RX_SIZE) {
        return -EINVAL;
    }
    ak_uart2_update_irq(s);
    return 0;
}

static const VMStateDescription vmstate_ak_uart2 = {
    .name = TYPE_AK_UART2,
    .version_id = 2,
    .minimum_version_id = 1,
    .post_load = ak_uart2_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, AkUart2State, 0x40 / 4),
        VMSTATE_UINT8_ARRAY(rx, AkUart2State, AK_UART2_FIFO),
        VMSTATE_UINT32(rx_head, AkUart2State),
        VMSTATE_UINT32(rx_len, AkUart2State),
        VMSTATE_UINT32_V(ring_pos, AkUart2State, 2),
        VMSTATE_UINT32_V(th_count, AkUart2State, 2),
        VMSTATE_UINT32_V(untold, AkUart2State, 2),
        VMSTATE_END_OF_LIST()
    }
};

static void ak_uart2_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = ak_uart2_realize;
    dc->vmsd = &vmstate_ak_uart2;
    device_class_set_legacy_reset(dc, ak_uart2_reset);
    device_class_set_props(dc, ak_uart2_properties);
}

static const TypeInfo ak_uart2_info = {
    .name          = TYPE_AK_UART2,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(AkUart2State),
    .instance_init = ak_uart2_init,
    .class_init    = ak_uart2_class_init,
};

static void ak_uart_register_types(void)
{
    type_register_static(&ak_uart_info);
    type_register_static(&ak_uart2_info);
}

type_init(ak_uart_register_types)
