#!/usr/bin/env python3
"""Checks of the Realtek RTS3903 machine (docs/realtek.md) that need
no firmware.

Under qtest, this script playing U-Boot and the kernel's drivers:
  - rts-sysctl: chip ID, PLL lock, the clocks U-Boot leaves, the watchdog
  - rts-ddrc: the status bits U-Boot's DDR training waits for
  - the flash at the reset vector, and DRAM repeating up to 256 MiB
  - rts-qspi: JEDEC ID, erase, program and read back, through to the file,
    and U-Boot's automatic status check
  - fh-ahb-dmac: U-Boot's memory copy
  - rts-gpio, rts-xb2 (ADC, RTC), rts-r8168 (chip version, MAC address)
  - rts-sdhc: register access, a command list, a block written and read

Under TCG, a hand-assembled kernel run from a uImage: the bootm hand-over,
and the Lexra instructions the camera's programs use -- mazl, mflxc0 of
UserLocal, mthc1, Radiax arithmetic, twin loads and the hardware loop.

    python3 qemu/tests/test-realtek-rts.py [--qemu PATH]
"""
import argparse, os, struct, subprocess, sys, tempfile, time

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(__file__))
from qtest_harness import QTest  # noqa: E402

DDRC, DMAC, QSPI, DDRPHY = 0x18010000, 0x18020000, 0x18030000, 0x18080000
SD, ETH, GPIO, ADC = 0x18300000, 0x18400000, 0x18800000, 0x18840000
RTC, SYS, XIP = 0x18850000, 0x18860000, 0x1fc00000
MIB = 1 << 20
fails = 0


def check(ok, what):
    global fails
    print(('ok   ' if ok else 'FAIL ') + what)
    fails += not ok


def equal(got, want, what):
    check(got == want, what if got == want else
          '%s: got %s, want %s' % (what, *('0x%x' % v if isinstance(v, int)
                                          else v for v in (got, want))))


def spi(q, cmd, read=0, dummy=0):
    """One transfer as the kernel's rts-quadspi does it."""
    q.writel(QSPI + 0x08, 0)
    q.writel(QSPI + 0x14, 1)
    q.writel(QSPI + 0x00, 0x300 if read else 0)
    q.writel(QSPI + 0x04, read)
    q.writel(QSPI + 0x11c, dummy)
    for b in cmd:
        q.cmd('writeb 0x%x 0x%x' % (QSPI + 0x60, b))
    q.writel(QSPI + 0x08, 1)
    return bytes(int(q.cmd('readb 0x%x' % (QSPI + 0x60)).split()[1], 16)
                 for _ in range(read))


def sd_reg(q, reg, val=None):
    if val is None:
        q.writel(SD + 0x10, 1 << 31 | (reg & 0x3fff) << 16)
    else:
        q.writel(SD + 0x10, 3 << 30 | (reg & 0x3fff) << 16 | 0xff00 | val)
    return q.readl(SD + 0x10) & 0xff


def sd_cmd(q, idx, arg, rsp=1, mode=8):
    """A command list in DRAM, as rtsx-icr.c builds it; its response."""
    words = []

    def w(reg, val):
        words.append(1 << 30 | (reg & 0x3fff) << 16 | 0xff00 | val)

    w(0xff09, 0x40 | idx)
    for i in range(4):
        w(0xff0a + i, arg >> (24 - 8 * i) & 0xff)
    w(0xff01, rsp)
    w(0xff13, 0x80 | mode)
    if mode != 8:                       # its data moves later
        q.write(0x1000, struct.pack('<%dI' % len(words), *words))
        q.writel(SD + 0x00, 0x1000)
        q.writel(SD + 0x04, 1 << 31 | 4 * len(words))
        return None
    words.append(2 << 30 | 0x3f13 << 16 | 0x4040)
    words += [(0x3f0a + i) << 16 for i in range(4)]
    q.write(0x1000, struct.pack('<%dI' % len(words), *words))
    q.writel(SD + 0x14, 0xf0000000)
    q.writel(SD + 0x00, 0x1000)
    q.writel(SD + 0x04, 1 << 31 | 4 * len(words))
    if q.readl(SD + 0x14) >> 28 & 3 != 2:       # CMD_DONE aside, OK
        return None
    return struct.unpack('>I', q.read(0x1001, 4))[0]


def sd_data(q, idx, block, buf, read):
    """One 512-byte block through a scatter list; rtsx-icr reads with the
    command and its data in one transfer and writes in two."""
    sd_reg(q, 0xfd5b, 0)
    for reg, val in ((0xff0f, 0), (0xff10, 2), (0xff11, 1), (0xff12, 0)):
        sd_reg(q, reg, val)
    q.write(0x2000, struct.pack('<II', 512 << 16 | 0x23, buf))
    if read:
        sd_cmd(q, idx, block, mode=0xe)
    else:
        sd_cmd(q, idx, block)
        sd_reg(q, 0xff13, 0x81)
    q.writel(SD + 0x14, 0xffffffff)
    q.writel(SD + 0x08, 0x2000)
    q.writel(SD + 0x0c, 1 << 31 | read << 29 | 8)
    return q.readl(SD + 0x14)


def devices(qemu, tmp):
    flash = os.path.join(tmp, 'flash.bin')
    card = os.path.join(tmp, 'card.img')
    image = bytes(range(256)) * (8 * MIB // 256)
    open(flash, 'wb').write(image)
    open(card, 'wb').write(bytes(MIB))
    q = QTest(qemu, 'rts3903,flash-file=' + flash, (
        '-drive', 'if=sd,format=raw,file=' + card, '-rtc',
        'base=2018-10-31T00:00:00,clock=vm',
        '-nic', 'user,restrict=on,mac=52:54:00:aa:bb:cc'))
    try:
        equal(q.readl(SYS + 0xf010), 0x01010002, 'sysctl: chip ID')
        equal(q.readl(SYS + 0x4214) & 1, 1, 'sysctl: PLL1 locked')
        equal(25 * (q.readl(SYS + 0x420c) + 2) // 2, 500,
              'sysctl: PLL1 / 2 is the 500 MHz the CPU runs at')
        equal(q.readl(SYS + 0x1010) & 0x7f001f, 3,
              'sysctl: the CPU takes PLL1 / 2 undivided')
        check(q.readl(SYS + 0x10) & 1 and q.readl(DDRC) & 1 and
              q.readl(DDRPHY + 0x220) >> 31 and q.readl(DDRPHY + 0x388) & 1,
              'ddrc: PLL, training and calibration done')
        equal(q.read(XIP, 256), image[:256], 'the flash at the reset vector')
        for top in (256, 128, 64):
            q.writel(top * MIB - 4, top)
        equal(q.readl(256 * MIB - 4), 64, 'DRAM repeats every 64 MiB')

        equal(spi(q, [0x9f], 3), b'\xef\x40\x17', 'qspi: JEDEC ID')
        equal(spi(q, [0x03, 0, 1, 2], 8), image[0x102:0x10a], 'qspi: read')
        spi(q, [6])
        spi(q, [0x20, 0x01, 0, 0])
        equal(spi(q, [0x03, 0x01, 0, 0], 4), b'\xff' * 4, 'qspi: erase')
        spi(q, [6])
        spi(q, [0x02, 0x01, 0, 0, *b'camera'])
        equal(spi(q, [0x03, 0x01, 0, 0], 6), b'camera', 'qspi: program')
        q.writel(QSPI + 0xe4, 0x3b)
        equal(spi(q, [0x9f], 3), b'\xef\x40\x17',
              'qspi: the command registers are not the FIFO')
        q.writel(QSPI + 0x08, 3)
        check(q.readl(QSPI + 0x34) & 1 << 11, 'qspi: status check: ready')
        q.writel(QSPI + 0x48, 1)
        equal(q.readl(QSPI + 0x34), 0, 'qspi: ... and cleared')

        q.write(0x100000, image[:4096])
        q.writel(DMAC + 0x398, 1)
        q.writel(DMAC + 0x00, 0x100000)
        q.writel(DMAC + 0x08, 0x200000)
        q.writel(DMAC + 0x18, 0xd825)
        q.writel(DMAC + 0x1c, 1024)
        q.writel(DMAC + 0x3a0, 0x101)
        for _ in range(100):
            if q.readl(DMAC + 0x2c0) & 1:
                break
            time.sleep(0.01)
        equal(q.read(0x200000, 4096), image[:4096], 'dmac: memory copy')

        check(q.readl(GPIO + 0x58) & 1 << 14,
              'gpio: GPIO 22, the reset key, is up')
        q.writel(ADC, 1 << 21)
        check(q.readl(ADC + 4) != 0, 'saradc: stable once enabled')
        t = q.readl(RTC + 0x18)
        q.cmd('clock_step 3000000000')
        equal(q.readl(RTC + 0x18) - t, 3, 'rtc: counts seconds')
        equal(q.readl(ETH + 0x40) & 0x7cf00000, 0x50900000,
              'r8168: the version the driver knows')
        equal(q.read(ETH, 6), bytes.fromhex('525400aabbcc'),
              'r8168: MAC address')

        check(q.readl(SD + 0x14) & 1 << 16, 'sdhc: a card is in')
        equal(sd_reg(q, 0xff55) & 1, 1, 'sdhc: PLL stable')
        sd_cmd(q, 0, 0, rsp=0)
        equal(sd_cmd(q, 8, 0x1aa), 0x1aa, 'sdhc: CMD8 by command list')
        equal(sd_cmd(q, 2, 0), None, 'sdhc: no answer to CMD2 yet is an error')
        for _ in range(10):
            sd_cmd(q, 55, 0)
            ocr = sd_cmd(q, 41, 0x40ff8000)
            if ocr and ocr >> 31:
                break
        check(ocr and ocr >> 31, 'sdhc: ACMD41, the card is ready')
        sd_cmd(q, 2, 0, rsp=2)
        rca = sd_cmd(q, 3, 0) or 0
        sd_cmd(q, 7, rca & 0xffff0000)
        sd_cmd(q, 16, 512)
        q.write(0x300000, image[7:519])
        equal(sd_data(q, 24, 512, 0x300000, 0) >> 28 & 7, 6,
              'sdhc: a block written')
        equal(sd_data(q, 17, 512, 0x310000, 1) >> 28 & 7, 6,
              'sdhc: a block read')
        equal(q.read(0x310000, 512), image[7:519], 'sdhc: ... is the same')

        q.writel(SYS + 0x2000, 7)       # 2 s, reset
        q.cmd('clock_step 1500000000')
        q.writel(SYS + 0x2004, 1)
        q.cmd('clock_step 1500000000')
        equal(q.readl(SYS + 0x2000), 7, 'watchdog: fed, no reset')
        q.cmd('clock_step 1000000000')
        for _ in range(100):
            if q.readl(SYS + 0x2000) == 0:
                break
            time.sleep(0.01)
        equal(q.readl(SYS + 0x2000), 0, 'watchdog: resets the machine')
    finally:
        q.close()
    equal(open(flash, 'rb').read()[0x10000:0x10006], b'camera',
          'qspi: written through to the image')
    equal(open(card, 'rb').read()[512:1024], image[7:519],
          'sdhc: written through to the card image')


# --- the CPU -----------------------------------------------------------------

T0, T1, T2, T3, T4, S0, S1, S2, A0, A1, A2, A3 = (
    8, 9, 10, 11, 12, 16, 17, 18, 4, 5, 6, 7)
LOAD = 0x80100000
LPS0, LPE0, LPC0 = 16, 17, 18


class Asm:
    def __init__(self):
        self.code, self.want = [], []

    def pc(self):
        return LOAD + 4 * len(self.code)

    def __call__(self, *words):
        self.code += words

    def li(self, r, v):
        self(0x3c000000 | r << 16 | v >> 16 & 0xffff,           # lui
             0x34000000 | r << 21 | r << 16 | v & 0xffff)       # ori

    def out(self, r, want, what):
        """The register to the console UART, low byte first."""
        for i in range(4):
            self(0x00000002 | r << 16 | T4 << 11 | 8 * i << 6,  # srl
                 0xa0000000 | S0 << 21 | T4 << 16)              # sb
        self.want.append((want & 0xffffffff, what))

    def radiax(self, fn, s, t, d, sa=0):
        self(0x7c000000 | s << 21 | t << 16 | d << 11 | sa << 6 | fn)


def cpu(qemu, tmp):
    a = Asm()
    a.li(S0, 0xb8810100)                                # UART1
    a.out(A0, 3, 'bootm: argc')
    a(0x8ca80004 | T0 << 16)                            # lw t0, 4(a1)
    a(0x8d080000)                                       # lw t0, 0(t0)
    a.out(T0, struct.unpack('<I', b'one=')[0], 'bootm: argv[1]')
    a.out(A3, 64 * MIB, 'bootm: memory size')
    a(0x40087800)                                       # mfc0 t0, PRId
    a.out(T0, 0xdc02, 'PRId')

    a.li(T0, 0xffff7fff)
    a.li(T1, 0x1234fffe)
    a(0xf0000006 | T0 << 21 | T1 << 16, 0x00005012, 0x00005810)
    a.out(T2, 0x7fff * -2, 'mazl: LO, signed 16 x 16')
    a.out(T3, -1, 'mazl: HI, the sign')
    a.li(T0, 0x7fee1234)
    a(0x40e84000, 0x406a4000)                           # mtlxc0 / mflxc0 $8
    a.out(T2, 0x7fee1234, 'UserLocal, LXC0 register 8')
    a(0x40086000)                                       # CU1 on
    a.li(T1, 0x20000000)
    a(0x01094025, 0x40886000, 0, 0)
    a.li(T0, 0x3ff80000)                                # 1.5
    a(0x4480b000, 0x44e8b000, 0x4636b080, 0, 0x4468 << 16 | 2 << 11)
    a.out(T0, 0x40080000, 'mthc1 / mfhc1: 1.5 + 1.5')

    # Radiax
    a.li(T0, 0x7fff8000)
    a.li(T1, 0x0001ffff)
    a.radiax(0x21, T0, T1, T2, 1)
    a.out(T2, 0x80007fff, 'addr2 wraps')
    a.radiax(0x21, T0, T1, T2, 3)
    a.out(T2, 0x7fff8000, 'addr2.s saturates')
    a.radiax(0x28, T0, T1, T2, 1)
    a.out(T2, 0x00018000, 'min2')
    a.radiax(0x0f, 0, T1, T2, 1)
    a.out(T2, 0x00010001, 'absr2')
    a.radiax(0x0e, 0, T1, T2)
    a.out(T2, 14, 'cls')
    a.li(T0, 100000)
    a.li(T1, -7 & 0xffffffff)
    a.radiax(0x1a, T0, T1, 4)                           # diva m1
    a.radiax(0x1c, 0, 4 | 1, T2)
    a.radiax(0x1c, 0, 4 | 2, T3)
    a.out(T2, -14285, 'diva: the quotient')
    a.out(T3, 5, 'diva: the remainder')

    a.li(S1, 0x80200000)
    a.li(T0, 0x11223344)
    a(0xae280000)                                       # sw t0, 0(s1)
    a.li(T0, 0x55667788)
    a(0xae280004)
    a.radiax(0x32, S1, A2, 0, 1 << 2 | 3)               # ltp a2, (s1)8
    a.out(A2, 0x11223344, 'ltp: the first word')
    a.out(A3, 0x55667788, 'ltp: the second')
    a.out(S1, 0x80200008, 'ltp: the base moved on')

    a.li(T3, 0)
    # nine instructions from here to the loop, which is two long
    a.li(T0, a.pc() + 4 * 9)
    a(0x7c000025 | T0 << 16 | LPS0 << 11)               # mtru
    a.li(T0, a.pc() + 4 * 7)
    a(0x7c000025 | T0 << 16 | LPE0 << 11)
    a.li(T0, 4)
    a(0x7c000025 | T0 << 16 | LPC0 << 11)
    a(0x256b0001, 0x256b0100)                           # addiu t3, 1 / 0x100
    a.out(T3, 5 * 0x101, 'the hardware loop: count + 1 passes')
    a(0x1000ffff, 0)                                    # b .

    code = struct.pack('<%dI' % len(a.code), *a.code)
    img = os.path.join(tmp, 'uImage')
    open(img, 'wb').write(struct.pack('>7I4B32s', 0x27051956, 0, 0, len(code),
                                      LOAD, LOAD, 0, 5, 5, 2, 0,
                                      b'test') + code)
    log = os.path.join(tmp, 'uart')
    p = subprocess.Popen([qemu, '-M', 'rts3903', '-kernel', img, '-append',
                          'one=1 two', '-display', 'none', '-monitor', 'none',
                          '-nic', 'none', '-serial', 'file:' + log],
                         stderr=subprocess.PIPE, text=True)
    got = b''
    for _ in range(100):
        time.sleep(0.1)
        got = open(log, 'rb').read() if os.path.exists(log) else b''
        if len(got) >= 4 * len(a.want) or p.poll() is not None:
            break
    p.kill()
    err = p.communicate()[1]
    if len(got) != 4 * len(a.want):
        check(False, 'the test kernel: %d of %d bytes %s' % (
            len(got), 4 * len(a.want), err))
    for (want, what), v in zip(a.want, struct.unpack(
            '<%dI' % (len(got) // 4), got[:len(got) & ~3])):
        equal(v, want, what)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--qemu', default=os.path.join(os.path.dirname(__file__),
                    '..', '..', 'qemu-src', 'build', 'qemu-system-mipsel'))
    a = ap.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        devices(a.qemu, tmp)
        cpu(a.qemu, tmp)
    print('%d failure(s)' % fails)
    sys.exit(fails != 0)


main()
