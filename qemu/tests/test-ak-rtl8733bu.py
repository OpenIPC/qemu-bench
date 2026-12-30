#!/usr/bin/env python3
"""The AV100's USB host and the RTL8733BU on it, register by register.

QEMU runs the ak3918av100 machine as the oQo ICF001 has it
(usb-power-gpio=98) with an rtl8733bu-wifi on its port, under qtest, and
this script plays the vendor drivers -- ak_hcd for the MUSB core and its
DMA, ak_l2_dual.c for the second L2 controller, Realtek's 8733bu for the
chip (docs/anyka.md):

  - the rail: with GPIO 98 low the port is empty (no connect, no line
    state in DEVCTL); driven high the module connects, low again it
    disconnects;
  - enumeration over EP0 with EP0's interrupt left disabled in INTRTXE, as
    ak_hcd runs it: the completion still raises the core's interrupt (18);
    0bda:b733, a vendor-class interface with one bulk IN and three bulk
    OUT;
  - Realtek's register access, vendor request 5: chip ID 0x16, cut D, the
    chip off (REG_CR 0xEA) until APFM_ONMAC, which clears itself; the
    eFuse through EFUSE_CTRL, its logical map carrying 0x8129, the
    device's MAC at 0x108 and RFE type 4; the firmware ready once the MCU
    runs after a download; a CAM write and read;
  - a bulk OUT of more than 512 bytes as ak_hcd sends one: the max-size
    packets by the USB DMA (DMA request mode 1, AUTOSET) from the L2_1
    buffer of USB_EP1, filled from DDR by the L2 DMA, the tail by CPU --
    a probe request the access point answers, so it crossed intact;
  - a bulk IN: a short transfer (the probe response) by CPU, with its RX
    descriptor and PHY status; then aggregated beacons longer than a
    packet, the full packets by the USB DMA (AUTOCLEAR, AUTOREQ while
    RQPKTCOUNT lasts) into the L2_1 buffer of USB_EP2 and on to DDR, the
    short end left in the FIFO with RX's interrupt; the L2 DMA's progress
    reads back as far as the USB DMA got.
"""
import argparse, os, struct, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from qtest_harness import QTest

USB = 0x20200000
GPIO = 0x20170000
L2_1 = 0x201A8000
SYSCTRL = 0x08000000
DDR = 0x80000000
MAC = bytes.fromhex('00e04c873301')

failures = 0


def check(what, got, want):
    global failures
    ok = got == want
    failures += not ok
    print('  %s: %s (%s)' % ('PASS' if ok else 'FAIL', what,
                             got.hex() if isinstance(got, bytes) else got))


class Host:
    """ak_hcd's side of the MUSB core."""

    def __init__(self, qt):
        self.qt = qt

    def rb(self, a):
        return int(self.qt.cmd('readb 0x%x' % (USB + a)).split()[1], 16)

    def wb(self, a, v):
        self.qt.cmd('writeb 0x%x 0x%x' % (USB + a, v))

    def rw(self, a):
        return int(self.qt.cmd('readw 0x%x' % (USB + a)).split()[1], 16)

    def ww(self, a, v):
        self.qt.cmd('writew 0x%x 0x%x' % (USB + a, v))

    def ep0(self, setup=None, csr0=None, data=None):
        self.wb(0x0E, 0)
        for b in (setup or []) + (data or []):
            self.wb(0x20, b)
        self.wb(0x12, csr0)
        self.qt.cmd("clock_step %d" % (100000))
        return self.rw(0x02), self.rb(0x12)

    def control_in(self, setup):
        tx, csr = self.ep0(setup, 0x0A)                 # SETUP
        ok = tx & 1 and not csr & 0x12
        data = b''
        want = setup[6] | setup[7] << 8
        while len(data) < want:
            tx, csr = self.ep0(csr0=0x20)               # IN: REQPKT
            if not csr & 1:
                return None
            n = self.rw(0x18)
            data += bytes(self.rb(0x20) for _ in range(n))
            self.ep0(csr0=0x00)
            if n < 64:
                break
        tx, csr = self.ep0(csr0=0x42)                   # status OUT
        return data if ok and tx & 1 and not csr & 0x14 else None

    def control_out(self, setup, data=b''):
        tx, csr = self.ep0(setup, 0x0A)
        ok = tx & 1 and not csr & 0x12
        for i in range(0, len(data), 64):
            tx, csr = self.ep0(csr0=0x02, data=list(data[i:i + 64]))
            ok = ok and tx & 1 and not csr & 0x14
        tx, csr = self.ep0(csr0=0x60)                   # status IN
        self.ep0(csr0=0x00)
        return ok and tx & 1 and not csr & 0x14

    def read(self, addr, n):
        return self.control_in([0xC0, 5, addr & 0xff, addr >> 8, 0, 0, n, 0])

    def r8(self, addr):
        return self.read(addr, 1)[0]

    def r32(self, addr):
        return struct.unpack('<I', self.read(addr, 4))[0]

    def write(self, addr, data):
        return self.control_out([0x40, 5, addr & 0xff, addr >> 8, 0, 0,
                                 len(data), 0], data)

    def w8(self, addr, v):
        return self.write(addr, bytes([v]))

    def w16(self, addr, v):
        return self.write(addr, struct.pack('<H', v))

    def w32(self, addr, v):
        return self.write(addr, struct.pack('<I', v))


def gpio98(qt, high):
    """GPIO 98 an output, driven (aspen layout: DIR 0x00, OUT 0x14)."""
    qt.writel(GPIO + 0x0C, qt.readl(GPIO + 0x0C) | 1 << 2)
    out = qt.readl(GPIO + 0x20)
    qt.writel(GPIO + 0x20, out | 1 << 2 if high else out & ~(1 << 2))


def efuse_logical(phys):
    """Realtek's eFuse packets (halmac eeprom_parser_87xx) to the map."""
    log = bytearray(b'\xff' * 768)
    i = 0
    while i < len(phys) and phys[i] != 0xff:
        hdr = phys[i]
        if hdr & 0x1f == 0x0f:
            hdr2 = phys[i + 1]
            blk = (hdr2 & 0xf0) >> 1 | (hdr >> 5 & 7)
            wen = hdr2 & 0x0f
            i += 2
        else:
            blk, wen = hdr >> 4, hdr & 0x0f
            i += 1
        for w in range(4):
            if not wen >> w & 1:
                log[blk * 8 + 2 * w:blk * 8 + 2 * w + 2] = phys[i:i + 2]
                i += 2
    return bytes(log)


def txdesc(size, qsel, pad=0):
    """A 40-byte TX descriptor with its checksum (halmac 8733B)."""
    d = bytearray(40)
    struct.pack_into('<I', d, 0, size | 40 << 16)
    struct.pack_into('<I', d, 4, qsel << 8 | pad << 24)
    s = 0
    for k in range(16):
        s ^= struct.unpack_from('<H', d, 2 * k)[0]
    struct.pack_into('<H', d, 0x1C, s ^ 0xffff)
    return bytes(d)


def l2_buf(qt, field_shift, assign, buf, ddr, nbytes, to_l2):
    """ak_l2_dual.c: buffer buf for a USB port, and its DMA to / from DDR."""
    con = qt.readl(L2_1 + 0x88)
    qt.writel(L2_1 + 0x88, con | 1 << buf | 1 << (16 + buf) | 1 << (24 + buf))
    v = qt.readl(L2_1 + assign) & ~(7 << field_shift)
    qt.writel(L2_1 + assign, v | buf << field_shift)
    qt.writel(L2_1 + 4 * buf, ddr)
    qt.writel(L2_1 + 0x40 + 4 * buf, nbytes // 64)
    con = qt.readl(L2_1 + 0x88)
    qt.writel(L2_1 + 0x88, con | 1 << (8 + buf) if to_l2
              else con & ~(1 << (8 + buf)))
    qt.writel(L2_1 + 0x80, qt.readl(L2_1 + 0x80) | 1 << (24 + buf))


def test(qemu):
    global failures
    print('ak3918av100,usb-power-gpio=98: the oQo ICF001\'s RTL8733BU')
    qt = QTest(qemu, 'ak3918av100,usb-power-gpio=98',
               ['-netdev', 'user,id=w,restrict=on',
                '-device', 'rtl8733bu-wifi,netdev=w,port=1,'
                'mac=00:e0:4c:87:33:01,ssid=OpenIPC,psk=openipc-twin'])
    h = Host(qt)
    try:
        qt.writel(SYSCTRL + 0x24, qt.readl(SYSCTRL + 0x24) | 3 << 18)
        h.wb(0x01, 0x21)                        # POWER: HSENAB | SUSPENDM
        h.wb(0x0B, 0xF7)                        # INTRUSBE, but SOF
        h.ww(0x06, 0)                           # INTRTXE: EP0's bit clear
        h.ww(0x08, 0)
        h.wb(0x60, 1)                           # DEVCTL: session
        check('GPIO 98 low: nothing connects, no line state',
              (h.rb(0x0A) & 0x10, h.rb(0x60) & 0x60), (0, 0))
        gpio98(qt, True)
        check('GPIO 98 high: the module connects, high speed on the line',
              (h.rb(0x0A) & 0x10, h.rb(0x60) & 0x40), (0x10, 0x40))
        gpio98(qt, False)
        check('GPIO 98 low again: it disconnects', h.rb(0x0A) & 0x20, 0x20)
        gpio98(qt, True)
        h.rb(0x0A)
        h.wb(0x01, 0x29)                        # bus reset
        h.wb(0x01, 0x21)
        check('POWER: HSMODE', h.rb(0x01) & 0x10, 0x10)

        h.wb(0x00, 0)
        h.wb(0x0E, 0)
        for b in [0x80, 6, 0, 1, 0, 0, 0x12, 0]:
            h.wb(0x20, b)
        h.wb(0x12, 0x0A)                        # SETUPPKT | TXPKTRDY
        qt.cmd('clock_step 100000')
        line = qt.readl(SYSCTRL + 0x4C) >> 18 & 1
        check('EP0 interrupts on 18 with INTRTXE bit 0 clear; reading '
              'INTRTX takes it down',
              (line, h.rw(0x02), qt.readl(SYSCTRL + 0x4C) >> 18 & 1),
              (1, 1, 0))
        h.ep0(csr0=0x20)
        n = h.rw(0x18)
        dev = bytes(h.rb(0x20) for _ in range(n))
        h.ep0(csr0=0x00)
        h.ep0(csr0=0x42)
        check('the device descriptor: 0bda:b733',
              (len(dev), dev[8:12]), (18, bytes.fromhex('da0b33b7')))
        check('SET_ADDRESS 2',
              h.control_out([0, 5, 2, 0, 0, 0, 0, 0]), True)
        h.wb(0x00, 2)
        cfg = h.control_in([0x80, 6, 0, 2, 0, 0, 53, 0])
        eps = [cfg[i + 2:i + 4] for i in range(18, len(cfg), 7)]
        check('one vendor interface: bulk IN 0x84, bulk OUT 5 / 6 / 7, '
              'interrupt IN 0x88',
              (cfg[14:17], eps), (b'\xff\xff\xff',
               [b'\x84\x02', b'\x05\x02', b'\x06\x02', b'\x07\x02',
                b'\x88\x03']))
        check('SET_CONFIGURATION 1',
              h.control_out([0, 9, 1, 0, 0, 0, 0, 0]), True)

        print('the chip, over vendor request 5')
        check('REG_SYS_CFG2: chip ID 0x16; 0xFF not USB 3; cut D',
              (h.r8(0xFC), h.r8(0xFF), h.r8(0xF1) >> 4), (0x16, 0, 3))
        check('powered off: REG_CR reads 0xEA', h.r8(0x100), 0xEA)
        h.w8(0x05, h.r8(0x05) | 1)              # APFM_ONMAC
        check('APFM_ONMAC clears itself, power ready, REG_CR 0',
              (h.r8(0x05) & 1, h.r8(0x06) & 2, h.r8(0x100)), (0, 2, 0))
        check('eFuse autoloaded (0x0A bit 5)', h.r8(0x0A) & 0x20, 0x20)
        phys = bytearray()
        for a in range(512):
            h.w32(0x30, a << 8)
            v = h.r32(0x30)
            if not v >> 31:
                break
            phys.append(v & 0xff)
        log = efuse_logical(bytes(phys))
        check('512 eFuse bytes, each read with EF_FLAG set', len(phys), 512)
        check('the logical map: 0x8129, the MAC at 0x108, RFE type 4',
              (log[0:2], log[0x108:0x10e], log[0xca]),
              (b'\x29\x81', MAC, 4))

        h.w16(0x80, 0x4078)                     # FW_DW_RDY, the checksums
        h.w8(0x03, h.r8(0x03) | 4)              # the MCU runs
        check('MCUFW_CTRL: the firmware is ready (0xC078)',
              struct.unpack('<H', h.read(0x80, 2))[0] & 0xC078, 0xC078)
        h.w32(0x674, 0x12345678)
        h.w32(0x670, 1 << 31 | 1 << 16 | 0x0b)  # CAM entry 1, word 3
        check('a CAM write completes at once', h.r32(0x670) >> 31, 0)
        h.w32(0x670, 1 << 31 | 0x0b)
        check('... and reads back', h.r32(0x678), 0x12345678)

        # the MAC's receive path on, the RF on the access point's channel
        h.w8(0x100, 0xFF)
        h.w32(0x3C00 + 4 * 0x18, 6)

        print('bulk OUT through the USB DMA and L2_1')
        ssid = b'\x00\x07OpenIPC'
        frame = bytearray(1000)
        frame[0] = 0x40                          # probe request, broadcast
        frame[4:10] = b'\xff' * 6
        frame[10:16] = MAC
        frame[16:22] = b'\xff' * 6
        frame[24:24 + len(ssid)] = ssid
        at = 33
        while at < len(frame):                  # vendor IEs to its end
            n = min(255, len(frame) - at - 2)
            frame[at:at + 2] = bytes([0xdd, n])
            for i in range(at + 2, at + 2 + n):
                frame[i] = i & 0xff
            at += 2 + n
        xfer = txdesc(len(frame), 0x12) + bytes(frame)  # 1040 bytes
        qt.write(DDR + 0x100000, xfer)
        l2_buf(qt, 0, 0x90, 1, DDR + 0x100000, 1024, True)   # USB_EP1
        h.wb(0x0E, 1)
        h.ww(0x10, 512)                         # TXMAXP
        h.wb(0x1A, 0x25)                        # TXTYPE: bulk, EP5
        h.wb(0x13, 0xB4)                        # AUTOSET MODE DMAENAB DMAMODE
        qt.writel(USB + 0x208, 0x70000000)      # ch 0: USB_EP1's L2 port
        qt.writel(USB + 0x20C, 1024)
        qt.writel(USB + 0x204, 0x0D | 2 | 1 << 4 | 0x600)
        qt.cmd("clock_step %d" % (1000000))
        check('the DMA sent 1024 bytes: channel 0 done on interrupt 19',
              (qt.readl(USB + 0x20C), qt.readl(USB + 0x208) - 0x70000000,
               qt.readl(SYSCTRL + 0x4C) >> 19 & 1), (0, 1024, 1))
        check('DMA interrupt status, read to clear',
              (qt.readl(USB + 0x200), qt.readl(USB + 0x200)), (1, 0))
        check('no TX interrupt for the DMA\'s packets', h.rw(0x02) & 2, 0)
        h.wb(0x13, 0x20)                        # TXCSR2: back to MODE
        h.wb(0x0E, 1)
        for b in xfer[1024:]:
            h.wb(0x24, b)
        h.wb(0x12, 0x01)                        # the 16-byte tail
        qt.cmd("clock_step %d" % (1000000))
        check('the tail by CPU: TX interrupt', h.rw(0x02) & 2, 2)

        print('bulk IN: the probe response, a short transfer')
        h.wb(0x0E, 2)
        h.ww(0x14, 512)                         # RXMAXP
        h.wb(0x1C, 0x24)                        # RXTYPE: bulk, EP4
        for _ in range(4):                      # a beacon may come first
            h.wb(0x0E, 2)
            h.wb(0x16, 0x20)                    # REQPKT
            qt.cmd("clock_step %d" % (1000000))
            rx = h.rw(0x04)
            h.wb(0x0E, 2)
            n = h.rw(0x18)
            pkt = bytes(h.rb(0x28) for _ in range(n))
            h.wb(0x16, 0)
            dw0 = struct.unpack_from('<I', pkt, 0)[0]
            f = pkt[24 + 32:]
            if f[0] == 0x50:
                break
        check('RX interrupt on EP2, one packet shorter than 512',
              (rx & 4, n < 512), (4, True))
        check('RX descriptor: the frame and FCS, PHY status, 32 bytes of '
              'it (DRV_INFO_SIZE 4)',
              (dw0 & 0x3fff, dw0 >> 16 & 0xf, dw0 >> 26 & 1),
              (len(f), 4, 1))
        check('a probe response to us, from the access point, "OpenIPC"',
              (f[0], f[4:10], f[36:36 + len(ssid)]), (0x50, MAC, ssid))

        print('bulk IN: aggregated beacons, the full packets by DMA')
        h.w8(0x10C, h.r8(0x10C) | 4)            # RX aggregation
        h.w8(0x280, 4)                          # up to 4 KiB
        qt.cmd("clock_step %d" % (900 * 1000000))                  # some eight beacons
        l2_buf(qt, 3, 0x90, 2, DDR + 0x200000, 2048, False)  # USB_EP2
        h.wb(0x0E, 2)
        h.wb(0x17, 0xE8)                        # AUTOCLEAR AUTOREQ DMA mode 1
        h.ww(0x308, 4)                          # RQPKTCOUNT, EP2
        qt.writel(USB + 0x218, 0x71000000)      # ch 1: USB_EP2's L2 port
        qt.writel(USB + 0x21C, 2048)
        qt.writel(USB + 0x214, 0x0D | 2 << 4 | 0x600)
        h.wb(0x16, 0x20)                        # REQPKT
        qt.cmd("clock_step %d" % (10 * 1000000))
        moved = qt.readl(USB + 0x218) - 0x71000000
        con = qt.readl(L2_1 + 0x40 + 4 * 2)
        l2 = (con >> 24) * (con & 0xff) * 64 + (con >> 8 & 0xff) * 64
        h.wb(0x0E, 2)
        tail = h.rw(0x18)
        check('the DMA took whole packets; the L2 DMA moved them on',
              (moved > 0, moved % 512, l2), (True, 0, moved))
        check('the short end in the FIFO, with RX\'s interrupt',
              (h.rb(0x16) & 1, tail < 512, h.rw(0x04) & 4), (1, True, 4))
        head = qt.read(DDR + 0x200000, moved)
        rest = bytes(h.rb(0x28) for _ in range(tail))
        h.wb(0x16, 0)
        agg = head + rest
        frames, at = [], 0
        while at + 24 <= len(agg):
            ln = struct.unpack_from('<I', agg, at)[0] & 0x3fff
            frames.append(agg[at + 56:at + 56 + ln])
            at = (at + 56 + ln + 7) & ~7
        check('one transfer of several beacons, each 8-byte aligned, '
              'DMA_AGG_NUM in the first',
              (len(agg) > 512, at == (len(agg) + 7) & ~7,
               agg[14] == len(frames) > 1,
               all(b[0] == 0x80 and b[36:36 + len(ssid)] == ssid
                   for b in frames)),
              (True, True, True, True))
    finally:
        qt.close()


def main():
    ap = argparse.ArgumentParser()
    root = os.path.dirname(os.path.dirname(os.path.dirname(
        os.path.abspath(__file__))))
    ap.add_argument('--qemu', default=os.path.join(
        root, 'qemu-src/build/qemu-system-arm'))
    args = ap.parse_args()
    test(args.qemu)
    if failures:
        print('FAIL: %d failure(s)' % failures)
        sys.exit(1)
    print('PASS')


if __name__ == '__main__':
    main()
