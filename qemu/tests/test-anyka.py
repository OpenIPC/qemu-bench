#!/usr/bin/env python3
"""Register-level checks of the Anyka AK39xx models, no guest needed.

QEMU runs the ak3918ev300 (and ak3919ev330) machine under qtest and this
script plays the vendor drivers (docs/anyka.md):

  - the mask ROM: a synthetic boot header's register script and payload are
    staged where the ROM puts them (stub + table at 0, U-Boot at its load
    address, the header behind it and in L2 memory at 0x48000200);
  - ak-sysctrl: chip ID, a one-shot timer expiring into the timer's
    sub-interrupt and the cascaded module interrupt, an expiry between the
    kernel handler's read and its CLEAR kept pending, the RTC link, the
    SAR-ADC1 samples from the ain0 / ain1 / bat properties (millivolts):
    EV330's three packed 10-bit fields, EV300's 12-bit conversion on
    demand of a powered, enabled AIN0;
  - ak-uart: a byte put in L2 memory and started from CONF2 reaches the
    serial backend, TX-done reads as idle;
  - ak-spi + ak-spinor: JEDEC ID by PIO, a fast read whose dummy byte is a
    plain TX byte, a 256-byte read streamed through L2 buffer 1 by DMA,
    sector erase and page program written back to the image;
  - ak-gpio pull-ups, the DDRC init-done flag, both I2C layouts against an
    empty bus;
  - the GMAC (xm-dwmac): the PHY over MDIO, and a TX ring of the driver's
    24-byte descriptors (descriptor skip length 2) walked to its end;
  - ak-mci with no card: a command times out, interrupting through MASK,
    and reading STATUS clears it;
  - a full-duplex PIO transfer that fills the RX FIFO loses no TX byte, and
    an L2 read whose DMA ends in a short fraction drains the buffer;
  - ak3918ev300l: an AK_H322L header whose script carries the one-word
    ROM operations, the chip ID, the clock block's self-clearing apply /
    valid bits, SPI0 at 0x21100000 with WORK_MODE, ROM word 0x24 a
    harmless in-ROM pointer;
  - ak3918ev300l with the V380 dual-lens board's two SC1346
    (OpenIPC/firmware#3312): the EV300L I2C controller (layout 3) as its
    vendor ak_i2c.ko drives it, a NAK that does not fail the next message,
    each sensor answering only with its clock on (SYSCTRL 0x18 bits 19 /
    29), a reset held through the five-bank GPIO's OUT at 0x14, the SC1346
    moving with 0x3004 and back with 0x0103, the VI reading back GEN_CTRL
    and loading its table, the MIPI receiver's ready bit and the Allegro
    encoder's ID;
  - ak3918av100 / ak3918av100x: the ANYKA322 header whose payload the ROM
    copies from flash 0x600 (secure-boot keys behind the 0x200 header), the
    chip ID, and the eFuse read the vendor ak_efuse.ko polls;
  - ak3918av100's codec, as the vendor ak_pcm.ko drives it: rates from
    PLL3 and the kernel's dividers / OSR, the ADC's sine into its L2 buffer
    and the DAC's buffer drained into the sink;
  - the ak-sysctrl watchdog: a feed defers expiry, magic close disables it,
    an expiry is reported with when it was last fed, and the kernel's
    two-count restart resets without being reported;
  - ak3918av130's USB, a MUSB host (hcd-musb behind ak-usb) with a
    high-speed 007a:6162 on its port, driven as the vendor's ak_hcd drives
    it: CSRs written a byte at a time, EP0's interrupt disabled and INTRTX
    polled, the device named by FADDR; GET_DESCRIPTOR, SET_ADDRESS with
    its status stage reaching the device, and the descriptor again at the
    new address (OpenIPC/firmware#2962);
  - a break on the line (telnet IAC BREAK): ak-uart puts a NUL in its L2
    ring with RX error and timeout raised (OpenIPC/linux#383); ak-uart2
    raises its break status (OpenIPC/linux#384); a burst longer than the
    ring is held back until the driver reads where the ring got to;
  - ak3918av130's UART receiving into its L2 ring as the kernel's
    ak_uartv2.c sets it up: the count since the last threshold, the
    threshold event, the ring and count started again by an L2 clear and
    by turning the threshold off;
  - ak3918ev200's USB host (akotg's core on interrupt 18): a bulk IN the
    device NAKs is asked again, with no interrupt, for as long as REQPKT
    stands and the NAK limit is 0 (OpenIPC/linux#382), and a limit runs
    out into the NAK timeout;
  - ak3918ev200's IR-cut filter (OpenIPC/majestic#468), by default on one
    pad, 42: held high it is out and stays out with no watchdog, low or let
    go (the board's pull-down) it springs back, a pulse leaves it in, and 41
    is not wired; as the bridge on 42:41, one side high swings it out or
    in, both high moves nothing, a write
    moving both pads together is no pulse, back-to-back writes are, a
    coil turned straight round logs both pulses, one left on past 400 ms
    is reported, a reset leaves the filter where it was, and ircut-gpios
    refuses one pad twice or the EV300's sensor reset;
  - outside qtest: a flash image smaller than an erase block is refused,
    machine state migrates to a file and back on five- and ten-timer
    parts, and a file-backed flash blocks migration.

    python3 qemu/tests/test-anyka.py [--qemu PATH]
"""
import argparse
import json
import atexit
import os
import re
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import time

SYSCTRL = 0x08000000
SPI0 = 0x20120000
UART0 = 0x20130000
L2 = 0x20140000
L2MEM = 0x48000000
I2C0 = 0x20150000
GPIO = 0x20170000
DDRC = 0x21000000
DDR = 0x80000000
MAC = 0x20300000
MCI0 = 0x20100000

LOAD = 0x80E00000
JEDEC = 0xC84017                    # GD25Q64, as the SPIP descriptor says


class QTest:
    def __init__(self, qemu, machine, extra=()):
        self.dir = tempfile.mkdtemp()
        path = os.path.join(self.dir, 'qtest.sock')
        srv = socket.socket(socket.AF_UNIX)
        srv.bind(path)
        srv.listen(1)
        self.proc = subprocess.Popen(
            [qemu, '-M', machine, '-machine', 'accel=qtest',
             '-display', 'none', '-nodefaults', '-qtest', 'unix:' + path] +
            list(extra),
            stdout=subprocess.DEVNULL,
            stderr=open(os.path.join(self.dir, 'qemu.err'), 'w'))
        srv.settimeout(20)
        self.sock, _ = srv.accept()
        self.f = self.sock.makefile('rw', buffering=1)

    def cmd(self, line):
        self.f.write(line + '\n')
        self.f.flush()
        while True:
            r = self.f.readline().strip()
            if r.startswith(('OK', 'FAIL', 'ERR')):
                return r

    def writel(self, a, v):
        self.cmd('writel 0x%x 0x%x' % (a, v))

    def readl(self, a):
        return int(self.cmd('readl 0x%x' % a).split()[1], 16)

    def writeb(self, a, v):
        self.cmd('writeb 0x%x 0x%x' % (a, v))

    def readb(self, a):
        return int(self.cmd('readb 0x%x' % a).split()[1], 16)

    def writew(self, a, v):
        self.cmd('writew 0x%x 0x%x' % (a, v))

    def readw(self, a):
        return int(self.cmd('readw 0x%x' % a).split()[1], 16)

    def step(self, ns):
        self.cmd('clock_step %d' % ns)

    def close(self):
        self.proc.kill()
        self.proc.wait()
        shutil.rmtree(self.dir, ignore_errors=True)


failures = 0


def shown(v):
    if isinstance(v, (bool, str)):
        return v
    if isinstance(v, tuple):
        return '(%s)' % ', '.join(str(shown(x)) for x in v)
    if isinstance(v, bytes):
        return v[:8].hex() + ('...' if len(v) > 8 else '')
    return hex(v)


def check(what, got, want):
    global failures
    ok = got == want
    failures += not ok
    print('  %s: %s (%s)' % ('PASS' if ok else 'FAIL', what, shown(got)))


def make_image(path, magic=b'ANYKA_H3'):
    """8 MiB: a boot header with a two-pair register script and an SPIP
    descriptor, a two-word "U-Boot" after it, a pattern from 0x10000 on."""
    code = [0xE1A00000, 0xEAFFFFFE]         # nop; b .
    img = bytearray(b'\xFF' * (8 << 20))
    hdr = bytearray(0x200)
    struct.pack_into('<I', hdr, 0, 0xEA00007E)
    hdr[4:12] = magic
    struct.pack_into('<I', hdr, 0x0C, 4 * len(code))
    struct.pack_into('<I', hdr, 0x20, LOAD)
    script = [DDRC + 0x04, 0x0D493315,      # a DDR timing register
              0x66668888, 0xC8,             # a delay, skipped
              DDRC + 0x0C, 0x00000A8B,
              0x88888888, 0x88888888]
    struct.pack_into('<%dI' % len(script), hdr, 0x2C, *script)
    hdr[0x18C:0x190] = b'SPIP'
    struct.pack_into('<I', hdr, 0x190, 0x001740C8)
    img[:0x200] = hdr
    struct.pack_into('<%dI' % len(code), img, 0x200, *code)
    for i in range(0x10000, 0x20000):
        img[i] = i * 7 & 0xFF
    open(path, 'wb').write(img)
    return code


def test_boot_rom(qt, code):
    print('mask ROM')
    stub = [0xE28F2020, 0xE8B20003, 0xE3500000, 0x15801000, 0x1AFFFFFB,
            0xE592F000, 0, 0, 0, 0x7F00]
    check('ROM stub at 0', [qt.readl(4 * i) for i in range(10)] == stub, True)
    table = [qt.readl(0x28 + 4 * i) for i in range(7)]
    check('script table, delay dropped, then {0, 0} and the entry',
          table == [DDRC + 0x04, 0x0D493315, DDRC + 0x0C, 0x00000A8B,
                    0, 0, LOAD], True)
    check('U-Boot word 0 at the load address', qt.readl(LOAD), code[0])
    check('U-Boot word 1', qt.readl(LOAD + 4), code[1])
    check('header in front of U-Boot (TEXT_BASE)', qt.readl(LOAD - 0x200 + 4),
          0x4B594E41)
    check('header left in L2 memory: SPIP at 0x4800038C',
          qt.readl(L2MEM + 0x200 + 0x18C), 0x50495053)


def test_sysctrl(qt):
    print('ak-sysctrl')
    check('chip ID', qt.readl(SYSCTRL), 0x20160100)
    # Timer 1 (CTRL1/2 at 0xB4/0xB8) one-shot, 1 ms; its sub-interrupt is
    # bit 5, the sub-controller is module input 3.
    qt.writel(SYSCTRL + 0x2C, 1 << 5)
    qt.writel(SYSCTRL + 0x24, 1 << 3)
    qt.writel(SYSCTRL + 0xB4, 12000)
    qt.writel(SYSCTRL + 0xB8, (1 << 28) | (1 << 24) | (1 << 29))
    check('not expired yet', (qt.readl(SYSCTRL + 0xB8) >> 27) & 1, 0)
    qt.writel(SYSCTRL + 0xB8, (1 << 28) | (1 << 24) | (1 << 26))
    live = qt.readl(SYSCTRL + 0xB4)
    check('READ_SEL: CTRL1 is the live count', 0 < live <= 12000, True)
    qt.writel(SYSCTRL + 0xB8, (1 << 28) | (1 << 24))
    qt.step(2000000)
    check('expired flag', (qt.readl(SYSCTRL + 0xB8) >> 27) & 1, 1)
    check('timer 1 sub-interrupt', qt.readl(SYSCTRL + 0x30) & (1 << 5),
          1 << 5)
    check('module interrupt 3', qt.readl(SYSCTRL + 0x4C) & (1 << 3), 1 << 3)
    qt.writel(SYSCTRL + 0xB8, (1 << 28) | (1 << 24) | (1 << 30))
    check('CLEAR drops it', qt.readl(SYSCTRL + 0x4C) & (1 << 3), 0)
    # The kernel's handler: read CTRL2, program the next one-shot (FEED),
    # then write back what it read with CLEAR. A one-shot that expires in
    # between -- the virtual clock outrunning a descheduled vCPU -- must not
    # be wiped with the old one, or the clockevent never fires again.
    qt.writel(SYSCTRL + 0xB4, 12000)
    qt.writel(SYSCTRL + 0xB8, (1 << 28) | (1 << 24) | (1 << 29))
    qt.step(2000000)
    read = qt.readl(SYSCTRL + 0xB8)
    qt.writel(SYSCTRL + 0xB4, 1200)
    qt.writel(SYSCTRL + 0xB8, (1 << 28) | (1 << 24) | (1 << 29))
    qt.step(200000)
    qt.writel(SYSCTRL + 0xB8, read | (1 << 30))
    check('an expiry after the handler read survives its CLEAR',
          (qt.readl(SYSCTRL + 0xB8) >> 27) & 1, 1)
    check('...and keeps the module interrupt up',
          qt.readl(SYSCTRL + 0x4C) & (1 << 3), 1 << 3)
    qt.writel(SYSCTRL + 0xB8, qt.readl(SYSCTRL + 0xB8) | (1 << 30))
    check('the next handler pass clears it',
          qt.readl(SYSCTRL + 0x4C) & (1 << 3), 0)
    # RTC: write register 3, read it back through the serial link.
    qt.writel(SYSCTRL + 0x50, (1 << 21) | (2 << 18) | (3 << 14) | 0x1234)
    qt.writel(SYSCTRL + 0x50, (1 << 21) | (2 << 18) | (1 << 17) | (3 << 14))
    check('RTC register round trip', qt.readl(SYSCTRL + 0x54) & 0x3FFF,
          0x1234)
    check('RTC ready', (qt.readl(SYSCTRL + 0x30) >> 7) & 1, 1)
    # SAR-ADC1 on an EV300: nothing in the sample register until a
    # conversion -- what the EV330 reader got here (0 mV, builder#234) --
    # then a lit room, saturating the 3.0 V reference.
    check('EV300 SAR: no sample without a conversion',
          qt.readl(SYSCTRL + 0x68), 0)
    check('EV300 SAR: AIN0 in a lit room', ev300_sar_ain0(qt),
          (True, 0xFFF))


WDT_CFG1 = SYSCTRL + 0xE4
WDT_CFG2 = SYSCTRL + 0xE8
WDT_HZ = 46875                      # ak_top_wdt.c: 21.333 us a count


def wdt_feed(qt, counts):
    """What ak_top_wdt.c's wdt_keepalive() writes: the load, enable, then
    enable + feed."""
    qt.writel(WDT_CFG1, 0x55 << 24 | counts)
    qt.writel(WDT_CFG2, 0xAA << 24 | 1)
    qt.writel(WDT_CFG2, 0xAA << 24 | 3)


def test_watchdog(qemu, path):
    print('ak-sysctrl watchdog')
    qt = QTest(qemu, 'ak3918ev300,flash-file=%s' % path)
    err = os.path.join(qt.dir, 'qemu.err')

    def log():
        return open(err).read()

    try:
        wdt_feed(qt, WDT_HZ)                    # 1 s
        qt.step(500 * 1000000)
        wdt_feed(qt, WDT_HZ)                    # fed again at 0.5 s
        qt.step(800 * 1000000)
        check('a feed defers expiry', log().count('watchdog expired'), 0)
        qt.step(500 * 1000000)
        check('unfed, it expires and says so',
              log().count('watchdog expired'), 1)
        m = re.search(r'last fed ([0-9.]+) s ago with a ([0-9.]+) s timeout',
                      log())
        check('... with when it was last fed and the timeout',
              bool(m) and abs(float(m.group(1)) - 1) < 0.01 and
              m.group(2) == '1.000', True)
        # Disabled after a feed, as the driver's magic close does.
        wdt_feed(qt, WDT_HZ)
        qt.writel(WDT_CFG2, 0xAA << 24)
        qt.step(2000 * 1000000)
        check('disabled, it stays quiet', log().count('watchdog expired'), 1)
        # The kernel's restart hook: wdt_keepalive(2). A reboot, not an
        # expiry worth reporting.
        wdt_feed(qt, 2)
        qt.step(1000000)
        check('restart (2 counts) is not reported',
              log().count('watchdog expired'), 1)
    finally:
        qt.close()


def test_watchdog_migration(qemu, tmp):
    """An armed watchdog migrated mid-count is still an expiry on the other
    side -- reported, and through -action watchdog= -- not a reboot."""
    print('ak-sysctrl watchdog across migration')
    mon = os.path.join(tmp, 'wdt-mon.sock')
    mig = os.path.join(tmp, 'wdt.mig')
    src = QTest(qemu, 'ak3918ev300',
                ['-monitor', 'unix:%s,server=on,wait=off' % mon])
    try:
        wdt_feed(src, WDT_HZ)                   # 1 s
        src.step(200 * 1000000)
        m = socket.socket(socket.AF_UNIX)
        m.connect(mon)
        m.sendall(('migrate file:%s\n' % mig).encode())
        for _ in range(100):
            m.sendall(b'info migrate\n')
            time.sleep(0.1)
            m.settimeout(0.2)
            try:
                if b'completed' in m.recv(65536):
                    break
            except socket.timeout:
                pass
        m.close()
    finally:
        src.close()
    dst = QTest(qemu, 'ak3918ev300',
                ['-incoming', 'file:' + mig, '-action', 'watchdog=none'])
    try:
        time.sleep(1)
        dst.step(2000 * 1000000)
        log = open(os.path.join(dst.dir, 'qemu.err')).read()
        check('migrated, a run-out is still an expiry',
              log.count('watchdog expired'), 1)
    finally:
        dst.close()


def ev300_sar_ain0(qt, power=True, enable=True):
    """mach-anycloud ak_adc1.c's EV300 sequence (adc1_ev300_init(), then
    adc1_ev300_read() of AIN0): returns (ready, 12-bit sample)."""
    def update(off, mask, val):
        v = qt.readl(SYSCTRL + off)
        qt.writel(SYSCTRL + off, (v & ~mask) | (val & mask))
    update(0x0C, 1 << 3, 0)                     # clock off, divider, on
    update(0x0C, 7, 7)
    update(0x0C, 1 << 3, 1 << 3)
    update(0x20, 1 << 30, 1 << 30)              # out of reset
    update(0x60, 0xFFFFFF, 1500 | 18 << 16)
    update(0x5C, 0x3FFFFF, 1 << 8 | 1 << 14)    # idle
    update(0xA0, 1 | 1 << 3 | 1 << 5, 1)        # powered down, 3.0 V ref
    update(0x6C, 1, 0)
    update(0xA0, 1 | 1 << 5, (0 if power else 1) | (1 << 5 if enable else 0))
    update(0x5C, 7 << 5, 1 << 5)                # AIN0
    update(0x6C, 1, 0)
    update(0x5C, 1, 1)                          # start
    ready = bool(qt.readl(SYSCTRL + 0x6C) & 1)
    sample = qt.readl(SYSCTRL + 0x68) & 0xFFF
    update(0x5C, 1 | 7 << 5, 0)
    update(0xA0, 1 | 1 << 5, 1)
    update(0x6C, 1, 0)
    return ready, sample


def test_sar_inputs(qemu, path, path330):
    print('ak-sysctrl SAR inputs')
    # The properties are millivolts at the pin; a covered photocell is
    # about 39 mV on the PE3020-W (builder#234).
    extra = ['-global', 'ak-sysctrl.ain0=39',
             '-global', 'ak-sysctrl.bat=3300']
    qt = QTest(qemu, 'ak3919ev330,flash-file=%s' % path330, extra)
    try:
        check('EV330: AIN0 covered, AIN1 lit, BAT full, 10 bits of 3.3 V',
              qt.readl(SYSCTRL + 0x68), 12 | 930 << 10 | 0x3ff << 20)
    finally:
        qt.close()
    qt = QTest(qemu, 'ak3918ev300,flash-file=%s' % path, extra)
    try:
        check('EV300: AIN0 covered, 12 bits of 3.0 V', ev300_sar_ain0(qt),
              (True, 39 * 4096 // 3000))
        check('EV300: an input left disabled reads 0',
              ev300_sar_ain0(qt, enable=False), (True, 0))
        check('EV300: powered down, it reads 0',
              ev300_sar_ain0(qt, power=False), (True, 0))
    finally:
        qt.close()


def test_uart(qt, out):
    print('ak-uart')
    qt.writel(L2MEM + 0x1000, ord('K'))
    qt.writel(UART0 + 0x00, 1 << 28)                # clear the TX state
    qt.writel(UART0 + 0x04, (1 << 4) | (1 << 16))   # 1 byte, go
    check('TX done reads as idle', (qt.readl(UART0 + 0x04) >> 19) & 1, 1)
    time.sleep(0.2)
    check('byte reached the backend', open(out, 'rb').read(), b'K')


def spi_tx(qt, data):
    """The drivers' PIO write: ARRM, CNT, then OUT words while half empty."""
    qt.writel(SPI0, 0x272)
    qt.writel(SPI0 + 0x0C, len(data))
    for i in range(0, len(data), 4):
        qt.writel(SPI0 + 0x18, int.from_bytes(data[i:i + 4], 'little'))
    return qt.readl(SPI0 + 0x04) & (1 << 8)


def spi_rx(qt, n):
    qt.writel(SPI0, 0x271)
    qt.writel(SPI0 + 0x0C, n)
    got = b''
    while len(got) < n:
        got += qt.readl(SPI0 + 0x1C).to_bytes(4, 'little')
    return got[:n]


def spi_end(qt):
    qt.writel(SPI0, 0x250)


def test_spi(qt, path):
    print('ak-spi + ak-spinor')
    spi_tx(qt, b'\x9F')
    check('RDID', int.from_bytes(spi_rx(qt, 3), 'big'), JEDEC)
    spi_end(qt)
    img = open(path, 'rb').read()
    check('fast read: TRANSF after the command', spi_tx(
        qt, b'\x0B\x01\x00\x10\x00'), 1 << 8)
    check('fast read, dummy as a TX byte', spi_rx(qt, 12),
          img[0x10010:0x1001C])
    spi_end(qt)

    # 256 bytes through L2 buffer 1: buffer and its DMA on, SPI0 RX
    # (device 7) assigned to it, then the transfer and a 4-block DMA.
    qt.writel(L2 + 0x88, (1 << 1) | (1 << 17))
    qt.writel(L2 + 0x90, 1 << 21)
    qt.writel(L2 + 0x88, (1 << 1) | (1 << 17) | (1 << 25))
    spi_tx(qt, b'\x03\x01\x80\x00')
    qt.writel(SPI0, 0x271)
    qt.writel(SPI0 + 0x14, 0x10001)
    qt.writel(SPI0 + 0x0C, 256)
    check('L2 buffer full, SPI stalled', (qt.readl(L2 + 0xA0) >> 4) & 0xF,
          4)
    qt.writel(L2 + 0x04, DDR + 0x100000)
    qt.writel(L2 + 0x44, 4)
    qt.writel(L2 + 0x80, (1 << 25) | 1)
    check('DMA done', qt.readl(L2 + 0x80) & (1 << 25), 0)
    check('SPI count drained', qt.readl(SPI0 + 0x0C), 0)
    got = b''.join(qt.readl(DDR + 0x100000 + i).to_bytes(4, 'little')
                   for i in range(0, 256, 4))
    check('256 bytes via L2 DMA', got, img[0x18000:0x18100])
    qt.writel(SPI0 + 0x14, 0)
    qt.writel(L2 + 0x88, 0)
    spi_end(qt)

    # Erase the 4 KiB sector at 0x11000, program 4 bytes into it.
    spi_tx(qt, b'\x06')
    spi_end(qt)
    spi_tx(qt, b'\x20\x01\x10\x00')
    spi_end(qt)
    spi_tx(qt, b'\x06')
    spi_end(qt)
    spi_tx(qt, b'\x02\x01\x10\x00' + b'\x11\x22\x33\x44')
    spi_end(qt)
    spi_tx(qt, b'\x05')
    check('WEL cleared after the program', spi_rx(qt, 1)[0] & 2, 0)
    spi_end(qt)
    img = open(path, 'rb').read()
    check('programmed bytes in the image file', img[0x11000:0x11004],
          b'\x11\x22\x33\x44')
    check('rest of the sector erased', img[0x11004:0x12000],
          b'\xFF' * 0xFFC)
    check('next sector untouched', img[0x12000:0x12004],
          bytes(i * 7 & 0xFF for i in range(0x12000, 0x12004)))


def test_spi_more(qt, path):
    print('ak-spi: duplex with a full RX FIFO, L2 fraction tail')
    img = open(path, 'rb').read()
    # RDID shifted out with 11 filler bytes, both directions, OUT written
    # three words ahead of IN: the third waits for FIFO room, intact.
    qt.writel(SPI0, 0x270)
    qt.writel(SPI0 + 0x0C, 12)
    for w in (0x9F, 0, 0):
        qt.writel(SPI0 + 0x18, w)
    got = b''.join(qt.readl(SPI0 + 0x1C).to_bytes(4, 'little')
                   for _ in range(3))
    check('12 bytes in step with the 12 sent', got,
          b'\xFF' + bytes.fromhex('c84017') * 3 + bytes.fromhex('c840'))
    spi_end(qt)

    # 100 bytes: one 64-byte block by DMA, the 36-byte tail by fraction
    # DMA out of block 1 of buffer 1.
    dst = DDR + 0x300000
    qt.writel(L2 + 0x88, (1 << 1) | (1 << 17))
    qt.writel(L2 + 0x90, 1 << 21)
    qt.writel(L2 + 0x88, (1 << 1) | (1 << 17) | (1 << 25))
    spi_tx(qt, b'\x03\x01\x90\x00')
    qt.writel(SPI0, 0x271)
    qt.writel(SPI0 + 0x14, 0x10001)
    qt.writel(SPI0 + 0x0C, 100)
    qt.writel(L2 + 0x04, dst)
    qt.writel(L2 + 0x44, 1)
    qt.writel(L2 + 0x80, (1 << 25) | 1)
    qt.writel(L2 + 0x84, (3 << 28) | ((dst + 64) & 0x0FFFFFFF))
    qt.writel(L2 + 0x80, 1 | (1 << 9) | (35 << 10) | (((1 << 3) | 1) << 1))
    check('fraction DMA done', qt.readl(L2 + 0x80) & (1 << 9), 0)
    check('buffer drained', (qt.readl(L2 + 0xA0) >> 4) & 0xF, 0)
    got = b''.join(qt.readl(dst + i).to_bytes(4, 'little')
                   for i in range(0, 100, 4))
    check('100 bytes via block + fraction DMA', got, img[0x19000:0x19064])
    qt.writel(SPI0 + 0x14, 0)
    qt.writel(L2 + 0x88, 0)
    spi_end(qt)


def hmp(qemu, args, cmds):
    """Run QEMU with an HMP monitor on stdio; return what it printed."""
    p = subprocess.run([qemu] + args + ['-display', 'none', '-nodefaults',
                                        '-monitor', 'stdio'],
                       input='\n'.join(cmds + ['quit']) + '\n',
                       capture_output=True, text=True, timeout=60)
    return p.stdout + p.stderr


def test_rejections_and_migration(qemu, tmp, path):
    print('flash size, migration')
    small = os.path.join(tmp, 'small.bin')
    open(small, 'wb').write(b'\xFF' * 0x8000)
    out = subprocess.run([qemu, '-M', 'ak3918ev300,flash-file=' + small,
                          '-display', 'none', '-nodefaults', '-S'],
                         capture_output=True, text=True, timeout=30)
    check('a 32 KiB flash image is refused',
          out.returncode != 0 and '64 KiB' in out.stderr, True)
    for m in ('ak3918ev300', 'ak3918ev330', 'ak3919ev330', 'ak3918av130'):
        mig = os.path.join(tmp, m + '.mig')
        out = hmp(qemu, ['-M', m, '-S'],
                  ['migrate file:' + mig, 'info migrate'])
        check('%s: state saved' % m, 'completed' in out and
              'Assertion' not in out and os.path.getsize(mig) > 0, True)
        out = hmp(qemu, ['-M', m, '-S', '-incoming', 'file:' + mig],
                  ['info status'])
        check('%s: and loaded back' % m, 'error' not in out.lower() and
              'Assertion' not in out, True)
    # a recording chosen with "play" goes with the state: the destination,
    # started with no source=, plays it on; one whose file is gone refuses
    y4m = os.path.join(tmp, 'play.y4m')
    with open(y4m, 'wb') as f:
        f.write(b'YUV4MPEG2 W64 H32 F15:1 C420jpeg\n')
        for i in range(3):
            f.write(b'FRAME\n' + bytes([i * 60]) * (64 * 32 * 3 // 2))
    mig = os.path.join(tmp, 'play.mig')
    out = hmp(qemu, ['-M', 'ak3918ev330', '-S'],
              ['qom-set /machine/isp play ' + y4m, 'migrate file:' + mig,
               'info migrate'])
    check('ak-isp play: state saved', 'completed' in out, True)
    out = hmp(qemu, ['-M', 'ak3918ev330', '-S', '-incoming', 'file:' + mig],
              ['qom-get /machine/isp play'])
    check('... and the destination plays the same recording', y4m in out,
          True)
    os.rename(y4m, y4m + '.gone')
    out = hmp(qemu, ['-M', 'ak3918ev330', '-S', '-incoming', 'file:' + mig],
              ['info status'])
    check('... which, gone, fails the load', 'does not open here' in out,
          True)
    # l2-size: unset the part's, 0 forced (not modelled), any other forced
    for arg, want in ((None, '0x28000'), ('0', '0x0'),
                      ('4096', '0x1000')):
        g = ['-global', 'ingenic-avpu.l2-size=' + arg] if arg else []
        out = hmp(qemu, ['-M', 'ak3918ev330', '-S'] + g, ['info qtree'])
        m = re.search(r'dev: ingenic-avpu.*?l2-size = \d+ \((0x[0-9a-f]+)\)',
                      out, re.S)
        check('ak3918ev330 l2-size %s: %s' % (arg or 'unset', want),
              m and m.group(1), want)
    out = hmp(qemu, ['-M', 'ak3918ev300,flash-file=' + path, '-S'],
              ['migrate file:' + os.path.join(tmp, 'blocked.mig')])
    check('file-backed flash blocks migration', 'written through' in out,
          True)
    out = hmp(qemu, ['-M', 'ak3918av130', '-S',
                     '-device', 'atbm-wifi,pid=0x6162,port=1'],
              ['migrate file:' + os.path.join(tmp, 'usb.mig')])
    check('ak3918av130: a USB device on the port blocks migration',
          'not migrated' in out, True)
    out = hmp(qemu, ['-M', 'ak3918av130', '-S',
                     '-device', 'atbm-wifi,pid=0x6162,port=1,id=w'],
              ['device_del w', 'info usb',
               'migrate file:' + os.path.join(tmp, 'unplugged.mig'),
               'info migrate'])
    check('... unplugged, it migrates again',
          'completed' in out and 'not migrated' not in out, True)


def test_misc(qt):
    print('ak-gpio, ak-ddrc, ak-i2c')
    check('GPIO inputs pulled up', qt.readl(GPIO + 0x18), 0xFFFFFFFF)
    qt.writel(GPIO + 0x00, 1 << 5)
    qt.writel(GPIO + 0x0C, 0)
    check('an output pin reads its level', qt.readl(GPIO + 0x18),
          0xFFFFFFDF)
    check('DDR init done', qt.readl(DDRC + 0x24) & 6, 2)
    # Read 2 bytes from 0x30, which is not there.
    qt.writel(I2C0 + 0x10, (1 << 18) | (1 << 17) | (0x30 << 1) | 1)
    qt.writel(I2C0, (1 << 14) | (1 << 15) | (1 << 13) | (1 << 9))
    check('I2C done', qt.readl(I2C0) & (1 << 4), 1 << 4)
    check('absent device reads 0xFF', qt.readl(I2C0 + 0x20) & 0xFFFF,
          0xFFFF)


def mdio_read(qt, reg):
    qt.writel(MAC + 0x10, (1 << 11) | (reg << 6) | 1)
    return qt.readl(MAC + 0x14)


def test_mac(qt):
    print('GMAC (xm-dwmac)')
    check('PHY ID1', mdio_read(qt, 2), 0x0007)
    check('BMSR: link up, autonegotiation done',
          mdio_read(qt, 1) & 0x24, 0x24)
    check('ANER: partner negotiates', mdio_read(qt, 6) & 1, 1)
    # Two TX descriptors, 4 words + 2 software words each, the second
    # ending the ring; a 60-byte frame in each.
    ring = DDR + 0x200000
    for i in range(2):
        d = ring + 24 * i
        qt.writel(d, 1 << 31)
        qt.writel(d + 4, (1 << 29) | (1 << 30) | (1 << 31) | 60 |
                  ((1 << 25) if i else 0))
        qt.writel(d + 8, DDR + 0x210000)
        qt.writel(d + 12, 0)
    qt.writel(MAC + 0x1000, 2 << 2)                 # DSL = 2
    qt.writel(MAC + 0x1010, ring)
    qt.writel(MAC + 0x00, 1 << 3)                   # TE
    qt.writel(MAC + 0x1018, 1 << 13)                # ST
    check('descriptor 0 handed back', qt.readl(ring) >> 31, 0)
    check('descriptor 1 (24 bytes on) handed back', qt.readl(ring + 24) >> 31,
          0)
    check('back at the ring base', qt.readl(MAC + 0x1048), ring)
    check('TX interrupt status', qt.readl(MAC + 0x1014) & 1, 1)


def test_mci(qt):
    print('ak-mci, no card')
    qt.writel(MCI0 + 0x38, 1 << 2)                  # RESPTIMEOUT
    qt.writel(MCI0 + 0x08, 0x1AA)
    qt.writel(MCI0 + 0x0C, 1 | (8 << 1) | (1 << 7)) # CMD8, short response
    check('module interrupt 4 raised', qt.readl(SYSCTRL + 0x4C) & (1 << 4),
          1 << 4)
    check('response timeout', qt.readl(MCI0 + 0x34) & 0x14, 1 << 2)
    check('STATUS read cleared it', qt.readl(MCI0 + 0x34) & 0x14, 0)
    check('and the interrupt', qt.readl(SYSCTRL + 0x4C) & (1 << 4), 0)


def test_ev330(qemu, path):
    print('ak3919ev330: I2C v2, eFuse')
    qt = QTest(qemu, 'ak3919ev330,flash-file=%s' % path)
    try:
        check('chip ID', qt.readl(SYSCTRL), 0x20160101)
        qt.writel(SYSCTRL + 0x8C, 0xA0000000)
        check('eFuse read done', qt.readl(SYSCTRL + 0x8C) >> 30, 0)
        qt.writel(I2C0 + 0x08, (0x30 << 1) | 1 | 0x300)
        qt.writel(I2C0, (2 << 17) | (7 << 22) | (3 << 15) | (1 << 26))
        st = qt.readl(I2C0)
        check('I2C v2 done', st & (1 << 13), 1 << 13)
        check('I2C v2 NAK from an absent device', st & (1 << 27), 1 << 27)
    finally:
        qt.close()


SPI0_ASPEN = 0x21100000
UART2_ASPEN = 0x201A0000


def test_ev300l(qemu, path):
    print('ak3918ev300l: AK_H322L header, clocks, SPI0 at 0x21100000')
    img = bytearray(open(path, 'rb').read())
    script = [DDRC + 0x14, 0x00423E71,
              0x66668881, DDRC + 0xA4, 0x10000,     # poll: three words
              DDRC + 0x0C, 0x00001A5D,
              0x66668882, 0x54535150,               # a one-word ROM op
              0x66668880, DDRC + 0x24, 0xFFFFFFFB,  # RMW: three words
              0x88888888, 0]
    img[0x2C:0x18C] = b'\0' * 0x160
    struct.pack_into('<%dI' % len(script), img, 0x2C, *script)
    img[0x190:0x194] = b'\0' * 4                   # SPIP with no ID
    open(path, 'wb').write(img)
    out2 = path + '.uart2'
    qt = QTest(qemu, 'ak3918ev300l,flash-file=%s' % path,
               ['-serial', 'null', '-serial', 'null',
                '-serial', 'file:' + out2])
    try:
        table = [qt.readl(0x28 + 4 * i) for i in range(7)]
        check('script: poll and ROM ops dropped', table ==
              [DDRC + 0x14, 0x00423E71, DDRC + 0x0C, 0x00001A5D,
               0, 0, LOAD], True)
        check('ROM word 0x24 points into the ROM', qt.readl(0x24), 0x7F00)
        check('chip ID', qt.readl(SYSCTRL), 0x53543400)
        qt.writel(SYSCTRL + 0x04, 0x40000024)
        check('PLL1 adjust bit self-clears', qt.readl(SYSCTRL + 0x04),
              0x24)
        qt.writel(SYSCTRL + 0x08, 0x02280063)
        check('GCLK divider valid bit self-clears',
              qt.readl(SYSCTRL + 0x08), 0x00280063)
        qt.writel(SYSCTRL + 0x0C, (1 << 19) | (1 << 18) | (2 << 10))
        check('SPI0 HS clock divider valid bit self-clears',
              qt.readl(SYSCTRL + 0x0C), (1 << 18) | (2 << 10))
        qt.writel(SYSCTRL + 0x264, 0x1234)
        check('pad registers past 0x200 are storage',
              qt.readl(SYSCTRL + 0x264), 0x1234)
        s = SPI0_ASPEN
        qt.writel(s + 0x24, qt.readl(s + 0x24) | 1)
        check('WORK_MODE normal mode reads back', qt.readl(s + 0x24) & 1, 1)
        qt.writel(s, 0x72)
        qt.writel(s + 0x0C, 1)
        qt.writel(s + 0x18, 0x9F)
        qt.writel(s, 0x71)
        qt.writel(s + 0x0C, 3)
        jedec = qt.readl(s + 0x1C) & 0xFFFFFF
        qt.writel(s, 0x51)
        check('RDID through SPI0 at 0x21100000 (empty SPIP: GD25Q64)',
              int.from_bytes(jedec.to_bytes(3, 'little'), 'big'), 0xC84017)
        # UART 2 at 0x201A0000, its TX ring at L2 + 0x1200
        qt.writel(L2MEM + 0x1200, ord('2'))
        qt.writel(UART2_ASPEN + 0x00, 1 << 28)
        qt.writel(UART2_ASPEN + 0x04, (1 << 4) | (1 << 16))
        check('UART2: TX done reads as idle',
              (qt.readl(UART2_ASPEN + 0x04) >> 19) & 1, 1)
        time.sleep(0.2)
        check('UART2: byte reached the third serial port',
              open(out2, 'rb').read(), b'2')
    finally:
        qt.close()
VI_ASPEN = 0x21200000
MIPI_ASPEN = 0x20400000
VENC_ASPEN = 0x21400000


def i2c3(qt, addr, read, data=b'', n=0, hold=False):
    """One message on the EV300L controller, as ak_i2c.ko's helpers send
    it (hold: bit 23, the bus kept for the next message); returns
    (STATUS, the data window's bytes)."""
    qt.writel(I2C0 + 0x14, 0x300 | addr << 1 | (1 if read else 0))
    if read:
        ctrl = n << 15 | 7 << 20 | 1 << 24
    else:
        buf = data.ljust(16, b'\0')
        for i in range(4):
            qt.writel(I2C0 + 0x24 + 4 * i,
                      int.from_bytes(buf[4 * i:4 * i + 4], 'little'))
        ctrl = len(data) << 15 | 1 << 21 | (1 << 23 if hold else 0)
    qt.writel(I2C0, ctrl)
    st = qt.readl(I2C0 + 0x0C)
    qt.writel(I2C0 + 0x0C, st & (1 << 13))     # the driver clears done only
    out = b''.join(qt.readl(I2C0 + 0x24 + 4 * i).to_bytes(4, 'little')
                   for i in range(4))
    return st, out


def sensor_reg(qt, addr, reg):
    """A 16-bit register's byte; -1 if the part does not acknowledge."""
    st, _ = i2c3(qt, addr, False, reg.to_bytes(2, 'big'))
    if st & (1 << 14):
        return -1
    st, out = i2c3(qt, addr, True, n=1)
    return -1 if st & (1 << 14) else out[0]


def test_ev300l_dual(qemu, path):
    print('ak3918ev300l: two SC1346, their clocks, I2C layout 3, VI, VENC')
    qt = QTest(qemu, 'ak3918ev300l,flash-file=%s,'
               'sensors=sc1346@0x30:19:0;sc1346@0x30:18:1' % path,
               ['-serial', 'null'])
    try:
        check('0x18 at power-on: CSI0_SCLK on, CSI1_SCLK off',
              qt.readl(SYSCTRL + 0x18), 0x049C2507)
        check('the CSI0 lens answers at 0x30: chip ID high',
              sensor_reg(qt, 0x30, 0x3107), 0xDA)
        st, _ = i2c3(qt, 0x31, True, n=1)
        check('nothing at 0x31: NAK', st & (1 << 14), 1 << 14)
        check('the next message is not failed by it: chip ID low',
              sensor_reg(qt, 0x30, 0x3108), 0x4D)
        clk = qt.readl(SYSCTRL + 0x18)
        qt.writel(SYSCTRL + 0x18, clk & ~(1 << 19))
        check('no sensor clock: 0x30 does not acknowledge',
              sensor_reg(qt, 0x30, 0x3107), -1)
        qt.writel(SYSCTRL + 0x18, (clk & ~(1 << 19)) | 1 << 29)
        check('CSI1_SCLK alone: the other lens answers',
              sensor_reg(qt, 0x30, 0x3107), 0xDA)
        # its reset on GPIO 18: bank 0's OUT is at 0x14 on the 5-bank block
        qt.writel(GPIO + 0x00, 1 << 18)
        qt.writel(GPIO + 0x14, 0)
        check('its reset held low: no acknowledge',
              sensor_reg(qt, 0x30, 0x3107), -1)
        qt.writel(GPIO + 0x14, 1 << 18)
        check('released: it answers again',
              sensor_reg(qt, 0x30, 0x3107), 0xDA)
        qt.writel(SYSCTRL + 0x18, clk | 1 << 29)
        check('both lenses clocked: their IDs read together',
              sensor_reg(qt, 0x30, 0x3107), 0xDA)
        i2c3(qt, 0x30, False, bytes([0x30, 0x04, 0x62]))
        check('0x3004 = 0x62: nothing left at 0x30',
              sensor_reg(qt, 0x30, 0x3107), -1)
        check('both moved to 0x31', sensor_reg(qt, 0x31, 0x3107), 0xDA)
        st, _ = i2c3(qt, 0x31, False, bytes([0x31, 0x08]), hold=True)
        st, out = i2c3(qt, 0x31, True, n=1)
        check('a held write, then a repeated START read: chip ID low',
              (st & (1 << 14), out[0]), (0, 0x4D))
        qt.writel(GPIO + 0x14, qt.readl(GPIO + 0x14) ^ (1 << 17))
        check('a GPIO write (the switch on 17) leaves them at 0x31',
              sensor_reg(qt, 0x31, 0x3107), 0xDA)
        i2c3(qt, 0x31, False, bytes([0x01, 0x03, 0x01]))
        check('0x0103 soft reset: back at the SID address',
              sensor_reg(qt, 0x30, 0x3107), 0xDA)
        check('and gone from 0x31', sensor_reg(qt, 0x31, 0x3107), -1)
        qt.writel(VI_ASPEN + 0x00, 1 << 13)
        check('VI GEN_CTRL reads back (continuous mode)',
              qt.readl(VI_ASPEN + 0x00), 1 << 13)
        qt.writel(VI_ASPEN + 0x18, DDR + 0x100000)
        qt.writel(VI_ASPEN + 0x1C, 1 | 1 << 23)
        check('VI table load: its bits clear themselves',
              qt.readl(VI_ASPEN + 0x1C) & 7, 0)
        check('VI table load: STATUS bit 15',
              qt.readl(VI_ASPEN + 0x10) & (1 << 15), 1 << 15)
        check('MIPI receiver +0x40 bit 9 (the recovery poll) reads set',
              qt.readl(MIPI_ASPEN + 0x40) & (1 << 9), 1 << 9)
        check('Allegro encoder ID at 0x0C',
              qt.readl(VENC_ASPEN + 0x0C), 0xE2BF9BBC)
    finally:
        qt.close()


def test_aspen_osd(qemu, path):
    """The EV300L / AV100 ISP's OSD (OpenIPC/majestic#511), as the vendor
    ak_isp.ko lays it into the register table: a 4-bit region on the main
    output, its colours A << 24 | Y << 16 | U << 8 | V, entry 0 clear."""
    print('aspen: the vendor ISP OSD, blended into the main picture')
    qt = QTest(qemu, 'ak3918ev300l,flash-file=%s,sensors=sc1346@0x30:19:0'
               % path, ['-serial', 'null'])
    w, h = 320, 180
    table, buf, bm = DDR + 0x100000, DDR + 0x200000, DDR + 0x300000

    def qwrite(a, data):
        qt.cmd('write 0x%x 0x%x 0x%s' % (a, len(data), data.hex()))

    def qread(a, n):
        return bytes.fromhex(qt.cmd('read 0x%x 0x%x' % (a, n)).split()[1][2:])

    try:
        # the output window an init table sets (1280 x 720), then stream on
        for reg, val in ((0x3208, 0x05), (0x3209, 0x00), (0x320A, 0x02),
                         (0x320B, 0xD0), (0x0100, 0x01)):
            i2c3(qt, 0x30, False, reg.to_bytes(2, 'big') + bytes([val]))
        qt.writel(MIPI_ASPEN + 0x04, 1)
        qt.writel(MIPI_ASPEN + 0x100, 1)
        qt.writel(VI_ASPEN + 0x404, 1 << 4)             # main slot 0 armed
        qt.writel(VI_ASPEN + 0x408, 1 << 29)            # main written

        def frame(region_on, alpha=0xFF):
            t = bytearray(0x1198)
            put = lambda off, v: struct.pack_into('<I', t, off, v)
            put(0x140, (w - 1) | (h - 1) << 16)         # main size
            put(0xE28 + 25 * 4, buf)                    # slot 0: Y, then UV
            put(0xE28 + 26 * 4, buf + w * h)
            put(0xD88 + 4 * 1, alpha << 24 | 200 << 16 | 90 << 8 | 160)
            # region 0: 16 x 4 at (8, 6), 4 bits a pixel, mode 2 (colour)
            put(0xDE8, 8 | 6 << 13)
            put(0xDEC, 23 | 9 << 13 | 2 << 28 |
                ((2 if region_on else 0) << 30))
            put(0xDD8, 8 - 1)                           # stride 8 bytes
            put(0xFF8, bm & 0x3FFFFFFF)                 # as the driver strips it
            qwrite(table, bytes(t))
            qt.writel(VI_ASPEN + 0x18, table)
            qt.writel(VI_ASPEN + 0x1C, 1)               # load the table
            qt.writel(VI_ASPEN + 0x404, 1 << 4)
            qt.writel(VI_ASPEN + 0x00, 1 << 20)         # one frame
            qt.cmd('clock_step 400000000')
            return qread(buf + 6 * w, w), qread(buf + 5 * w, w), \
                qread(buf + w * h + 3 * w, w)

        # columns alternate index 1 and index 0 (pixel 2n, the low nibble)
        qwrite(bm, bytes([0x01] * 8 * 4))
        off, _, _ = frame(False)
        check('aspen OSD: mode 0, the picture as it was (8 %d, 9 %d)'
              % (off[8], off[9]), off[8] != 200, True)
        row, above, uv = frame(True)
        want = bytearray(off)
        for x in range(8, 24, 2):
            want[x] = 200
        check('aspen OSD: index 1 at even pixels, index 0 clear',
              row == bytes(want), True)
        check('aspen OSD: nothing above the region', above == off or
              above[8] != 200, True)
        check('aspen OSD: NV12 chroma from each 2x2 block\'s top-left pixel',
              (uv[8], uv[9], uv[22], uv[23]), (90, 160, 90, 160))
        row, _, _ = frame(True, alpha=0)
        check('aspen OSD: alpha 0 draws nothing', row == off, True)
    finally:
        qt.close()


def test_ev300l_dual_migration(qemu, tmp, path):
    """The EV300L's five GPIO banks, the moved SC1346 and an I2C message
    held across the snapshot (bit 23) all survive a migration."""
    print('ak3918ev300l: GPIO banks, sensors and a held I2C message, migrated')
    # no flash-file: a written-through NOR blocks migration, by design
    machine = 'ak3918ev300l,sensors=sc1346@0x30:19:0;sc1346@0x30:18:1'
    mon = os.path.join(tmp, 'dual-mon.sock')
    mig = os.path.join(tmp, 'dual.mig')
    src = QTest(qemu, machine,
                ['-serial', 'null',
                 '-monitor', 'unix:%s,server=on,wait=off' % mon])
    try:
        src.writel(SYSCTRL + 0x18, src.readl(SYSCTRL + 0x18) | 1 << 29)
        i2c3(src, 0x30, False, bytes([0x30, 0x04, 0x62]))
        src.writel(GPIO + 0x10, 0x5A5A0000)       # bank 4's DIR
        i2c3(src, 0x31, False, bytes([0x31, 0x07]), hold=True)
        m = socket.socket(socket.AF_UNIX)
        m.connect(mon)
        m.sendall(('migrate file:%s\n' % mig).encode())
        for _ in range(100):
            m.sendall(b'info migrate\n')
            time.sleep(0.1)
            m.settimeout(0.2)
            try:
                if b'completed' in m.recv(65536):
                    break
            except socket.timeout:
                pass
        m.close()
    finally:
        src.close()
    dst = QTest(qemu, machine, ['-serial', 'null', '-incoming', 'file:' + mig])
    try:
        time.sleep(1)
        check('bank 4 DIR came across (the five-bank subsection)',
              dst.readl(GPIO + 0x10), 0x5A5A0000)
        st, out = i2c3(dst, 0x31, True, n=1)
        check('the held message goes on: repeated START read of 0x3107',
              (st & (1 << 14), out[0]), (0, 0xDA))
        check('the sensors are still at 0x31',
              sensor_reg(dst, 0x31, 0x3108), 0x4D)
    finally:
        dst.close()


def test_av100(qemu, tmp):
    print('ak3918av100 / ak3918av100x: ANYKA322 header, eFuse')
    # The AV100 keeps 0x400 bytes for secure boot behind the 0x200 header
    # (pubkey 0x200, signature 0x300). The ROM copies from flash 0x200, as
    # on the other chips; the vendor's header covers the secure-boot space
    # (load 0x80DFFC00), so U-Boot at 0x600 lands at 0x80E00000.
    code = [0xE1A00000, 0xEAFFFFFE]
    img = bytearray(b'\xFF' * (8 << 20))
    struct.pack_into('<I', img, 0, 0xEA00017E)
    img[4:12] = b'ANYKA322'
    struct.pack_into('<I', img, 0x0C, 0x400 + 4 * len(code))
    struct.pack_into('<I', img, 0x20, LOAD - 0x400)
    script = [DDRC + 0x14, 0x00423E71,
              0x66668881, DDRC + 0xA4, 0x10000,
              0x88888888, 0]
    struct.pack_into('<%dI' % len(script), img, 0x2C, *script)
    img[0x200:0x600] = bytes(0x400)    # unsigned: no key, no signature
    struct.pack_into('<%dI' % len(code), img, 0x600, *code)
    path = os.path.join(tmp, 'av100.bin')
    open(path, 'wb').write(img)

    for machine, ram, chip in (('ak3918av100', 64, 0x53533500),
                               ('ak3918av100x', 128, 0x53533500)):
        qt = QTest(qemu, '%s,flash-file=%s' % (machine, path))
        try:
            check('%s chip ID' % machine, qt.readl(SYSCTRL), chip)
            check('%s: flash 0x600 at 0x80E00000' % machine,
                  qt.readl(LOAD), code[0])
            check('%s: secure-boot space copied in front of it' % machine,
                  qt.readl(LOAD - 0x400), 0)
            check('%s: header in front of that (TEXT_BASE)' % machine,
                  qt.readl(LOAD - 0x600 + 4), 0x4B594E41)
            # DDR size is the one difference between the two: the last word
            # of RAM holds a value, the word past it does not.
            end = 0x80000000 + (ram << 20)
            qt.writel(end - 4, 0x5AA5C33C)
            check('%s: RAM up to %d MiB' % (machine, ram),
                  qt.readl(end - 4), 0x5AA5C33C)
            qt.writel(end, 0x5AA5C33C)
            check('%s: no RAM past %d MiB' % (machine, ram),
                  qt.readl(end) != 0x5AA5C33C, True)
            # eFuse read: bit 31 start/busy, cleared when done (the AV100's
            # ak_efuse.ko polls SYSCTRL + 0x8C the way the EV330 reader does).
            qt.writel(SYSCTRL + 0x8C, (1 << 31) | (1 << 21))
            check('%s: eFuse read completes' % machine,
                  qt.readl(SYSCTRL + 0x8C) & (3 << 30), 0)
            # the AV100's Allegro core: the ID its V1.1.06 library takes
            # (AL_SchedulerCpu_Create refuses the EV300L's 0xE2BF9BBC)
            check('%s: Allegro encoder ID at 0x0C' % machine,
                  qt.readl(VENC_ASPEN + 0x0C), 0x2FB246AF)
        finally:
            qt.close()


L2C = 0x20140000
L2MEM = 0x48000000
ADDA = 0x20110000


def test_av100_codec(qemu, tmp):
    """The AV100's codec (ak-adda clk-v2) as its vendor ak_pcm.ko drives it:
    clocks from PLL3 (the kernel's ak3918av100_factor_clk.c), the ADC filling
    and the DAC draining their L2 buffers at those rates, the DAC to the
    sink.  The block's own registers are the EV200's."""
    print('ak3918av100: the codec on PLL3, ADC and DAC through L2')
    sink = os.path.join(tmp, 'av100-dac.raw')
    qt = QTest(qemu, 'ak3918av100',
               ['-global', 'ak-adda.dac-sink=%s' % sink])
    try:
        # ak_set_pll3_freq(): 24 MHz * 2176 / 25 / 6 = 348.16 MHz, nf / nr /
        # od less one in 12:0 / 18:13 / 22:19
        qt.writel(SYSCTRL + 0x14, 5 << 19 | 24 << 13 | 2175)
        # sdadc_set_div_osr() for 48 kHz: divider 28, OSR 256 (0x70 bit 31)
        qt.writel(SYSCTRL + 0x70, 1 << 31)
        qt.writel(SYSCTRL + 0x10, 1 << 8 | 27)
        qt.writel(SYSCTRL + 0xA0, 7 << 15)          # the mic gain, at 7
        # l2_alloc(ADDR_ADC = 6): buffer 1 in BUFASSIGN2 14:12, enabled
        qt.writel(L2C + 0x94, 1 << 12)
        qt.writel(L2C + 0x88, 1 << 17 | 1 << 18)
        qt.writel(ADDA + 0x8000, 0xF0B)              # adc_open(): 1, 2, 8, 0xF00
        qt.step(1100000)                             # the first block, 1 ms on
        check('ADC: a block in its L2 buffer', qt.readl(L2C + 0xA0) >> 4 & 0xF, 1)
        t = 7 * 32 * 1e9 / (348.16e6 / 28 / 256)    # seven more at 48571 Hz
        qt.step(int(t) - 200000)
        check('ADC at PLL3 / 28 / 256: not full 0.2 ms early',
              qt.readl(L2C + 0xA0) >> 4 & 0xF, 7)
        qt.step(400000)
        check('ADC: and full on time', qt.readl(L2C + 0xA0) >> 4 & 0xF, 8)
        pcm = struct.unpack('<32h', bytes.fromhex(
            qt.cmd('read 0x%x 64' % (L2MEM + 512)).split()[1][2:]))
        check('ADC: the 1 kHz sine at half scale, the offset on it',
              (pcm[0], max(pcm) > 0, min(pcm) < -600),
              (-630, True, True))
        # OSR 512 (bit 31 clear) halves it: one block in 1.4 ms, not two
        qt.writel(ADDA + 0x8000, 0)
        qt.writel(L2C + 0x88, 1 << 25 | 1 << 17 | 1 << 18)     # clear buf 1
        qt.writel(SYSCTRL + 0x70, 0)
        qt.writel(ADDA + 0x8000, 0xF0B)
        qt.step(1000000 + int(1.5 * 32 * 1e9 / (348.16e6 / 28 / 256)))
        check('ADC at OSR 512: half the rate',
              qt.readl(L2C + 0xA0) >> 4 & 0xF, 1)
        qt.writel(ADDA + 0x8000, 0)
        # l2_alloc(ADDR_DAC = 5): buffer 2 in BUFASSIGN1 29:27; the DAC at
        # sddac_set_div_osr()'s 48 kHz: divider 57, OSR 128 (0x70 2:0 = 6)
        qt.writel(L2C + 0x90, 2 << 27)
        qt.writel(SYSCTRL + 0x70, 1 << 31 | 1 << 3 | 6)
        qt.writel(SYSCTRL + 0x0C, 1 << 28 | 56 << 20)
        data = bytes(range(128))
        for i in range(0, 128, 4):                  # two blocks, CPU-filled
            qt.writel(L2MEM + 1024 + i, int.from_bytes(data[i:i + 4], 'little'))
        check('DAC: two blocks waiting', qt.readl(L2C + 0xA0) >> 8 & 0xF, 2)
        qt.writel(ADDA + 0x0, 0x13)                  # dac_open(): 1, 2, 0x10
        qt.step(1000000 + int(2 * 16 * 1e9 / (348.16e6 / 57 / 128)) + 50000)
        check('DAC at PLL3 / 57 / 128: drained', qt.readl(L2C + 0xA0) >> 8 & 0xF, 0)
        check('DAC: what it played is in the sink', open(sink, 'rb').read(), data)
    finally:
        qt.close()


def test_av130(qemu, tmp):
    print('ak3918av130: an AKH322LS header as the first AV130 dump has it, '
          'timers and interrupts at 0x21100000, FIFO UART')
    # As owner report r-5uwdebux's flash has it: magic AKH322LS, the payload
    # from flash 0x200 (0x400 of secure-boot space, then U-Boot at 0x600) to
    # 0x80DFFC00, so U-Boot lands at 0x80E00000; the script ends with the
    # three-word read-modify-write that a pair-wise reading made a store to
    # 0xFFFFFFFB.
    code = [0xE1A00000, 0xEAFFFFFE]
    img = bytearray(b'\xFF' * (8 << 20))
    struct.pack_into('<I', img, 0, 0xEA000238)
    img[4:12] = b'AKH322LS'
    struct.pack_into('<I', img, 0x0C, 0x400 + 4 * len(code))
    struct.pack_into('<I', img, 0x20, LOAD - 0x400)
    script = [DDRC + 0x14, 0x00423E71,
              0x66668881, DDRC + 0xA4, 0x10000,
              DDRC + 0x24, 0x1,
              0x66668882, 0x54535150,
              0x66668880, DDRC + 0x24, 0xFFFFFFFB,
              0x88888888, 0]
    struct.pack_into('<%dI' % len(script), img, 0x2C, *script)
    img[0x200:0x600] = b'\0' * 0x400
    struct.pack_into('<%dI' % len(code), img, 0x600, *code)
    for i in range(0x10000, 0x10100):          # what the SFC reads back
        img[i] = i * 7 & 0xFF
    path = os.path.join(tmp, 'av130.bin')
    open(path, 'wb').write(img)
    out = os.path.join(tmp, 'av130-uart0.txt')
    rx = os.path.join(tmp, 'av130-uart0-in.txt')
    open(rx, 'wb').write(b'hi')                 # what UART0 receives
    qt = QTest(qemu, 'ak3918av130,flash-file=%s' % path,
               ['-chardev', 'file,id=u0,path=%s,input-path=%s' % (out, rx),
                '-serial', 'chardev:u0'])
    try:
        table = [qt.readl(0x28 + 4 * i) for i in range(9)]
        check('script: poll, ROM op and RMW dropped, nothing at 0xFFFFFFFB',
              table[:7] == [DDRC + 0x14, 0x00423E71, DDRC + 0x24, 0x1,
                            0, 0, LOAD - 0x400], True)
        check('U-Boot lands at 0x80E00000', qt.readl(LOAD), code[0])
        qt.writel(0x80000000 + (64 << 20) - 4, 0x5AA5C33C)
        check('64 MiB of RAM', qt.readl(0x80000000 + (64 << 20) - 4),
              0x5AA5C33C)
        qt.writel(0x80000000 + (64 << 20), 0x5AA5C33C)
        check('none past 64 MiB', qt.readl(0x80000000 + (64 << 20)) !=
              0x5AA5C33C, True)
        # The timers and interrupt controller at 0x21100000, as the AV130
        # SDK's kernel drives them (ak_timer_common.h, ak_irq_v2.c) and its
        # U-Boot's get_timer() reads timer 0: LOAD 0x00, VALUE 0x04, CTRL
        # 0x08 (0 enable, 2:1 mode, 3 reload now), INTCLR 0x0C, INT_EN 0x10.
        intc, t0, t1 = 0x21100000, 0x21110000, 0x21111000
        qt.writel(t0 + 0x00, 12000)             # U-Boot's timer_init()
        qt.writel(t0 + 0x14, 1)
        qt.writel(t0 + 0x10, 1)
        qt.writel(t0 + 0x08, 1)                 # free running
        a = qt.readl(t0 + 0x04)
        qt.step(250000)                         # 250 us at 12 MHz
        qt.writel(t0 + 0x08, 1)                 # get_timer() sets bit 0 again
        b = qt.readl(t0 + 0x04)
        check('timer 0 counts down 3000 in 250 us', (a - b) & 0xFFFFFFFF,
              3000)
        check('CTRL bit 0 is the enable: it stays set',
              qt.readl(t0 + 0x08) & 1, 1)
        qt.writel(t0 + 0x08, (1 << 3) | 1)       # the kernel's clocksource
        check('reload: VALUE starts again from LOAD',
              qt.readl(t0 + 0x04), 12000)
        qt.writel(intc + 0x04, 1 << 28)          # IRQ mask: timer 1
        qt.writel(t1 + 0x00, 12000)
        qt.writel(t1 + 0x10, 1)
        qt.writel(t1 + 0x08, (2 << 1) | (1 << 3) | 1)  # one-shot clock event
        qt.step(500000)
        check('timer 1 one-shot: not before it expires',
              qt.readl(t1 + 0x18), 0)
        qt.step(600000)
        check('timer 1 one-shot: INT_STA', qt.readl(t1 + 0x18), 1)
        check('top status bit 28 is timer 1', qt.readl(intc + 0x08) >> 28 & 1,
              1)
        qt.writel(t1 + 0x0C, 1)
        check('INTCLR clears it', qt.readl(intc + 0x08) >> 28 & 1, 0)
        # The kernel's handler: read INT_STA, re-arm (LOAD, CTRL + RELOAD),
        # then INTCLR. A one-shot expiring in between stays pending.
        qt.writel(t1 + 0x00, 1200)
        qt.writel(t1 + 0x08, (2 << 1) | (1 << 3) | 1)
        qt.step(200000)
        check('re-armed one-shot expired', qt.readl(t1 + 0x18), 1)
        qt.writel(t1 + 0x00, 1200)
        qt.writel(t1 + 0x08, (2 << 1) | (1 << 3) | 1)
        qt.step(200000)
        qt.writel(t1 + 0x0C, 1)
        check('an expiry after the handler read survives its INTCLR',
              qt.readl(intc + 0x08) >> 28 & 1, 1)
        qt.readl(t1 + 0x18)
        qt.writel(t1 + 0x0C, 1)
        check('the next handler pass clears it',
              qt.readl(intc + 0x08) >> 28 & 1, 0)
        qt.writel(intc + 0x0C, 1)                # TWI bank mask: I2C 0
        check('an idle TWI bank raises no cascade bit (13)',
              qt.readl(intc + 0x08) >> 13 & 1, 0)
        check('chip ID at SYSCTRL + 0x3FC', qt.readl(SYSCTRL + 0x3FC),
              0x56573500)
        # Periodic: VALUE runs LOAD..0, a period of LOAD + 1 ticks, and
        # INT_STA comes as it reaches 0, not a tick before.
        t2 = 0x21112000
        qt.writel(t2 + 0x00, 1199)               # 100 us at 12 MHz
        qt.writel(t2 + 0x10, 1)
        qt.writel(t2 + 0x08, (1 << 1) | (1 << 3) | 1)
        qt.step(99916)                           # tick 1198
        check('periodic: not before VALUE reaches 0',
              (qt.readl(t2 + 0x18), qt.readl(t2 + 0x04)), (0, 1))
        qt.step(1)
        check('periodic: INT_STA as VALUE reaches 0',
              (qt.readl(t2 + 0x18), qt.readl(t2 + 0x04)), (1, 0))
        qt.writel(t2 + 0x0C, 1)
        qt.step(100000)                          # one period, LOAD + 1 ticks
        check('periodic: the next one LOAD + 1 ticks later',
              (qt.readl(t2 + 0x18), qt.readl(t2 + 0x04)), (1, 0))
        qt.writel(t2 + 0x0C, 1)
        qt.writel(t2 + 0x00, 599)                # a new LOAD, at VALUE 0
        qt.step(49999)
        check('new LOAD: not before its period ends', qt.readl(t2 + 0x18), 0)
        qt.step(1)
        check('new LOAD: INT_STA after LOAD + 1 = 600 ticks',
              (qt.readl(t2 + 0x18), qt.readl(t2 + 0x04)), (1, 0))
        qt.writel(t2 + 0x08, 0)
        qt.writel(t2 + 0x0C, 1)
        # The system controller's own events are bank 1: their mask and
        # status stay at SYSCTRL + 0x2C / 0x30, and top bit 3 raises them.
        qt.writel(intc + 0x04, 1 << 3)
        qt.writel(SYSCTRL + 0x2C, 1 << 5)        # its timer 1
        qt.writel(SYSCTRL + 0xB4, 12000)
        qt.writel(SYSCTRL + 0xB8, (1 << 28) | (1 << 24) | (1 << 29))
        qt.writel(SYSCTRL + 0xB8, (1 << 28) | (1 << 24))
        qt.step(2000000)
        check('a system controller timer reaches top bit 3',
              qt.readl(intc + 0x08) >> 3 & 1, 1)
        qt.writel(SYSCTRL + 0xB8, (1 << 28) | (1 << 24) | (1 << 30))
        check('and clearing it there drops it', qt.readl(intc + 0x08) >> 3 & 1,
              0)
        # The kernel's reboot (ak_pm.c REBOOT_DISABLE_CACHE_MMU and
        # REBOOT_SELF_REFRESH): the instruction after the MMU goes off is
        # fetched from L2 memory at its virtual address, 0xF1000000, and the
        # DRAM's self-refresh request (0x21000010 bit 23) reads back done.
        qt.writel(0x48000040, 0xE1A0F001)        # mov pc, r1
        check('L2 memory answers at the kernel\'s AK_VA_L2MEM',
              qt.readl(0xF1000040), 0xE1A0F001)
        qt.writel(0x21000010, (1 << 26) | (1 << 23) | (1 << 22))
        check('DDRC: the self-refresh request (bit 23) reads back done',
              qt.readl(0x21000010), (1 << 26) | (1 << 22))
        uart = 0x20130000
        check('UART: TX FIFO never full', qt.readl(uart + 0x18) & 4, 0)
        for ch in b'OK':
            qt.writel(uart + 0x0C, ch << 16)
        check('UART: bits 23:16 of DATA go out', open(out, 'rb').read(),
              b'OK')
        check('UART: TX FIFO empty and TX end after a send',
              qt.readl(uart + 0x18) & ((1 << 1) | (1 << 17)),
              (1 << 1) | (1 << 17))
        qt.writel(uart + 0x18, 1 << 17)
        check('UART: TX end is write-1-to-clear',
              qt.readl(uart + 0x18) >> 17 & 1, 0)
        test_av130_sfc(qt)
        # RX: two bytes from the input file, their events on UART0's
        # interrupt (top bit 10) only while bytes wait.
        qt.writel(intc + 0x04, 1 << 10)
        qt.writel(uart + 0x20, (1 << 8) | (1 << 10))
        check('UART: two bytes received', (qt.readl(uart + 0x38) >> 16) & 0x3FF,
              2)
        check('UART: RX threshold and timeout raised',
              (qt.readl(uart + 0x18) >> 8) & 5, 5)
        check('UART: on interrupt 10', qt.readl(intc + 0x08) >> 10 & 1, 1)
        got = bytes(qt.readl(uart + 0x0C) & 0xFF for _ in range(2))
        check('UART: the bytes, in order', got, b'hi')
        check('UART: the RX events end with the FIFO',
              ((qt.readl(uart + 0x18) >> 8) & 5, qt.readl(intc + 0x08) >> 10 & 1),
              (0, 0))
        qt.writel(uart + 0x00, (1 << 28) | (1 << 25))
        check('UART: the RX FIFO clear (CFG 28) self-clears',
              qt.readl(uart + 0x00), 1 << 25)
    finally:
        qt.close()


SFC = 0x20120000
SFC_XIP = 0x30000000


USB = 0x20200000
AV130_INTC = 0x21100000


def usb_ep0(qt, setup=None, csr0=None):
    """One EP0 stage as ak_hcd runs it; returns INTRTX and CSR0 after."""
    qt.writeb(USB + 0x0E, 0)                    # INDEX
    if setup is not None:
        for b in setup:
            qt.writeb(USB + 0x20, b)            # the EP0 FIFO
    qt.writeb(USB + 0x12, csr0)                 # CSR0, a byte write
    qt.step(1000000)
    return qt.readw(USB + 0x02), qt.readb(USB + 0x12)


def usb_read_fifo0(qt, n, width):
    """n bytes from the EP0 FIFO, read width bytes at a time."""
    data = b''
    while len(data) < n:
        if width == 4:
            data += struct.pack('<I', qt.readl(USB + 0x20))
        elif width == 2:
            data += struct.pack('<H', qt.readw(USB + 0x20))
        else:
            data += bytes([qt.readb(USB + 0x20)])
    return data[:n]


def usb_get_device_descriptor(qt, width=1):
    tx, csr = usb_ep0(qt, [0x80, 6, 0, 1, 0, 0, 0x40, 0], 0x0A)
    ok = tx == 1 and not csr & 0x02             # SETUPPKT | TXPKTRDY sent
    tx, csr = usb_ep0(qt, csr0=0x20)            # REQPKT
    n = qt.readw(USB + 0x18)                    # COUNT0
    data = usb_read_fifo0(qt, n, width)
    ok = ok and tx == 1 and csr & 0x01          # RXPKTRDY
    usb_ep0(qt, csr0=0x00)                      # RXPKTRDY cleared
    tx, _ = usb_ep0(qt, csr0=0x42)              # STATUSPKT | TXPKTRDY
    return ok and tx == 1, data


def test_av130_usb(qemu):
    print('ak3918av130: USB host, a high-speed 007a:6162 enumerated over '
          'EP0 as ak_hcd does it')
    qt = QTest(qemu, 'ak3918av130',
               ['-device', 'atbm-wifi,pid=0x6162,port=1'])
    try:
        qt.writeb(USB + 0x01, 0x21)             # POWER: HSENAB | SUSPENDM
        qt.writeb(USB + 0x0B, 0xF7)             # INTRUSBE, but SOF
        qt.writew(USB + 0x06, 0)                # INTRTXE: EP0 polled
        qt.writew(USB + 0x08, 0)                # INTRRXE
        qt.writeb(USB + 0x60, 1)                # DEVCTL: session
        check('connect on interrupt 18 (the DT\'s first)',
              qt.readl(AV130_INTC + 0x08) >> 18 & 1, 1)
        check('INTRUSB: connect, cleared by the read',
              (qt.readb(USB + 0x0A), qt.readb(USB + 0x0A)), (0x10, 0))
        check('DEVCTL: host, a full / high-speed device',
              qt.readb(USB + 0x60) & 0x44, 0x44)
        qt.writeb(USB + 0x01, 0x29)             # bus reset
        qt.writeb(USB + 0x01, 0x21)
        check('POWER: high speed negotiated (HSENAB | HSMODE)',
              qt.readb(USB + 0x01) & 0x30, 0x30)

        qt.writeb(USB + 0x00, 0)                # FADDR: the default address
        ok, desc = usb_get_device_descriptor(qt)
        check('GET_DESCRIPTOR at address 0: SETUP, IN, status, INTRTX '
              'latched with INTRTXE clear', ok, True)
        check('the 18-byte device descriptor, 007a:6162, EP0 64 bytes',
              (len(desc), desc[:2], desc[7], desc[8:12]),
              (18, b'\x12\x01', 64, b'\x7a\x00\x62\x61'))
        check('no interrupt line once INTRTX is read',
              (qt.readw(USB + 0x02), qt.readl(AV130_INTC + 0x08) >> 18 & 1),
              (0, 0))

        tx, _ = usb_ep0(qt, [0, 5, 5, 0, 0, 0, 0, 0], 0x0A)
        st, csr = usb_ep0(qt, csr0=0x60)        # status IN: REQPKT
        check('SET_ADDRESS 5: SETUP, and a status IN to the device',
              (tx, st, csr & 0x41), (1, 1, 0x41))
        check('the status IN carried no data', qt.readw(USB + 0x18), 0)
        usb_ep0(qt, csr0=0x00)
        qt.writeb(USB + 0x13, 0x01)             # CSR0 high byte: FLUSHFIFO
        check('a write to the high byte of CSR0 sends nothing',
              qt.readw(USB + 0x02), 0)

        qt.writeb(USB + 0x00, 5)                # FADDR names the device
        ok, desc = usb_get_device_descriptor(qt)
        check('GET_DESCRIPTOR at address 5 (FADDR, not TXFUNCADDR)',
              (ok, desc[8:12]), (True, b'\x7a\x00\x62\x61'))

        for width in (2, 4):
            ok, wide = usb_get_device_descriptor(qt, width)
            check('the descriptor read %d bytes at a time, in order' % width,
                  (ok, wide), (True, desc))

        qt.writeb(USB + 0x00, 9)                # nobody at address 9
        tx, csr = usb_ep0(qt, [0x80, 6, 0, 1, 0, 0, 0x40, 0], 0x0A)
        check('a SETUP to an absent address fails: INTRTX, CSR0 H_ERROR',
              (tx, csr & 0x12), (1, 0x10))
        usb_ep0(qt, csr0=0x00)

        qt.writeb(USB + 0x0E, 1)                # INDEX 1
        qt.writel(USB + 0x64, 0x0010 << 16 | 0x0008)
        check('TX / RX FIFOADDR set by one 32-bit write',
              (qt.readw(USB + 0x64), qt.readw(USB + 0x66)), (0x0008, 0x0010))
        # EP1's FIFO at the last 8 bytes of FIFO RAM, filled and sent to
        # the absent address again and again: nothing is written past the
        # end, and EP0 still works after.
        qt.writew(USB + 0x64, 0x0FFF)
        for _ in range(40):
            for b in range(80):
                qt.writeb(USB + 0x24, b)
            qt.writeb(USB + 0x12, 0x01)         # TXCSR: TXPKTRDY
        # each TXPKTRDY sent the FIFO's 8 bytes to nobody: H_ERROR on EP1
        check('a packet is what the FIFO held: sent, and failed (H_ERROR)',
              (qt.readw(USB + 0x02), qt.readb(USB + 0x12) & 0x04), (2, 0x04))
        qt.writeb(USB + 0x00, 5)
        ok, again = usb_get_device_descriptor(qt)
        check('FIFO writes past the end of FIFO RAM are dropped; EP0 works',
              (ok, again), (True, desc))

        # A machine reset (the watchdog's two-count restart, as the kernel
        # reboots) leaves no endpoint state behind: CSR0 left with H_ERROR
        # reads clear, the device is back at address 0, and it enumerates
        # again.
        qt.writeb(USB + 0x00, 9)
        usb_ep0(qt, [0x80, 6, 0, 1, 0, 0, 0x40, 0], 0x0A)
        wdt_feed(qt, 2)
        qt.step(10 * 1000000)
        qt.writeb(USB + 0x0E, 0)
        check('after a reset: CSR0, FADDR, DEVCTL clear',
              (qt.readb(USB + 0x12), qt.readb(USB + 0x00),
               qt.readb(USB + 0x60) & 0x01), (0, 0, 0))
        qt.writeb(USB + 0x01, 0x21)
        qt.writeb(USB + 0x0B, 0xF7)
        qt.writeb(USB + 0x60, 1)
        qt.readb(USB + 0x0A)
        qt.writeb(USB + 0x01, 0x29)
        qt.writeb(USB + 0x01, 0x21)
        ok, again = usb_get_device_descriptor(qt)
        check('... and the device enumerates again at address 0',
              (ok, again), (True, desc))
    finally:
        qt.close()

    # A connect while INTRUSBE masks it is latched, and raises the line
    # once enabled.
    qt = QTest(qemu, 'ak3918av130',
               ['-device', 'atbm-wifi,pid=0x6162,port=1'])
    try:
        qt.writeb(USB + 0x0B, 0)                # INTRUSBE: nothing
        qt.writeb(USB + 0x60, 1)                # session: the connect
        line = qt.readl(AV130_INTC + 0x08) >> 18 & 1
        qt.writeb(USB + 0x0B, 0xF7)
        check('a masked connect: no line, latched, raised when enabled',
              (line, qt.readl(AV130_INTC + 0x08) >> 18 & 1,
               qt.readb(USB + 0x0A) & 0x10), (0, 1, 0x10))
    finally:
        qt.close()


def telnet_serial():
    """A telnet chardev for serial 0, and a function that connects to it."""
    s = socket.socket()
    s.bind(('127.0.0.1', 0))
    port = s.getsockname()[1]
    s.close()
    args = ['-chardev', 'socket,id=u0,host=127.0.0.1,port=%d,server=on,'
            'wait=off,telnet=on' % port, '-serial', 'chardev:u0']

    def connect():
        c = socket.create_connection(('127.0.0.1', port))
        time.sleep(0.3)                     # QEMU's telnet negotiation
        return c
    return args, connect


def poll(fn, want, tries=50):
    for _ in range(tries):
        got = fn()
        if got == want:
            break
        time.sleep(0.05)
    return got


def test_uart_break(qemu, path):
    print('ak-uart: a break, and a burst longer than the RX ring')
    args, connect = telnet_serial()
    qt = QTest(qemu, 'ak3918ev300,flash-file=%s' % path, args)
    try:
        ring = L2MEM + 0x1080
        qt.writel(UART0 + 0x00, (1 << 29) | (1 << 30))  # RX state, ring at 0
        qt.writel(UART0 + 0x0C, (1 << 31) | 4)          # receive, threshold 4
        qt.writel(UART0 + 0x04, (1 << 22) | (1 << 23))  # timeout, error IRQs
        c = connect()
        c.sendall(b'ab')
        pos = poll(lambda: qt.readl(UART0 + 0x08) >> 13 & 0x7F, 2)
        check('two bytes in the ring', (pos, qt.readb(ring), qt.readb(ring + 1)),
              (2, ord('a'), ord('b')))
        check('no RX error for plain bytes', qt.readl(UART0 + 0x04) >> 3 & 1, 0)
        qt.writel(UART0 + 0x04, (1 << 22) | (1 << 23) | (1 << 2))
        c.sendall(b'\xff\xf3')                          # IAC BREAK
        pos = poll(lambda: qt.readl(UART0 + 0x08) >> 13 & 0x7F, 3)
        check('a break: a NUL in the ring, RX error and timeout raised',
              (pos, qt.readb(ring + 2), qt.readl(UART0 + 0x04) >> 2 & 3),
              (3, 0, 3))
        qt.writel(UART0 + 0x04, (1 << 22) | (1 << 23) | (1 << 2) | (1 << 3))
        check('RX error is write-1-to-clear', qt.readl(UART0 + 0x04) >> 3 & 1, 0)
        # 200 bytes at once: the ring is 128, so the model must hold the
        # rest back until the driver has read DATA (and copies the ring)
        data = bytes((0x30 + i % 64) for i in range(200))
        c.sendall(data)
        time.sleep(0.5)
        start = pos
        got = b''
        held = None
        for _ in range(200):
            now = qt.readl(UART0 + 0x08) >> 13 & 0x7F
            n = (now - pos) % 128
            if held is None:
                held = (now - start) % 128
            got += bytes(qt.readb(ring + (pos + i) % 128) for i in range(n))
            pos = now
            if len(got) >= len(data):
                break
            time.sleep(0.05)
        check('a burst: at most half the ring before the driver reads DATA',
              held <= 64, True)
        check('... and every byte of it arrives, in order', got, data)
        c.close()
    finally:
        qt.close()


def test_av130_uart_l2(qemu):
    print('ak3918av130: UART RX into L2 memory, as ak_uartv2.c sets it up')
    args, connect = telnet_serial()
    qt = QTest(qemu, 'ak3918av130', args)
    try:
        uart, ring, intc = 0x20130000, L2MEM + 0x1080, AV130_INTC
        qt.writel(intc + 0x04, 1 << 10)                 # UART0 unmasked
        qt.writel(L2 + 0x8C, 1 << 17)                   # clear UART0's RX
        qt.writel(uart + 0x04, 63)                      # threshold off
        qt.writel(uart + 0x04, (1 << 31) | 63)          # 64, on
        qt.writel(uart + 0x1C, 1 << 17)                 # RX into L2
        qt.writel(uart + 0x30, (1 << 31) | 0x280)       # RX timeout on
        qt.writel(uart + 0x20, (1 << 8) | (1 << 9) | (1 << 10))
        qt.writel(uart + 0x00, (1 << 25) | (1 << 26) | (1 << 27))
        c = connect()
        c.sendall(b'hi')
        n = poll(lambda: qt.readl(uart + 0x04) >> 16 & 0x3FF, 2)
        check('two bytes counted in 27:16, in the ring, FIFO empty',
              (n, qt.readb(ring), qt.readb(ring + 1),
               qt.readl(uart + 0x38) >> 16 & 0x3FF),
              (2, ord('h'), ord('i'), 0))
        check('RX timeout, no threshold yet, on interrupt 10',
              (qt.readl(uart + 0x18) >> 8 & 5, qt.readl(intc + 0x08) >> 10 & 1),
              (4, 1))
        qt.writel(uart + 0x18, (1 << 8) | (1 << 10))   # the driver is told
        check('the RX events are events: cleared, the line drops',
              (qt.readl(uart + 0x18) >> 8 & 5, qt.readl(intc + 0x08) >> 10 & 1),
              (0, 0))
        burst = bytes(range(0x40, 0x40 + 70))
        c.sendall(burst)
        n = poll(lambda: qt.readl(uart + 0x18) >> 8 & 1, 1)
        held = qt.readl(uart + 0x04) >> 16 & 0x3FF
        check('64 bytes on: the threshold event, the count starts again',
              (n, held), (1, 2))
        qt.writel(uart + 0x18, (1 << 8) | (1 << 10))
        n = poll(lambda: qt.readl(uart + 0x04) >> 16 & 0x3FF, 8)
        check('the rest once told, the ring wrapping at 128',
              (n, bytes(qt.readb(ring + (2 + i) % 128) for i in range(70))),
              (8, burst))
        qt.writel(uart + 0x18, (1 << 8) | (1 << 10))
        qt.writel(uart + 0x04, 63)                      # threshold off ...
        check('turning the threshold off starts the count again',
              qt.readl(uart + 0x04) >> 16 & 0x3FF, 0)
        qt.writel(uart + 0x04, (1 << 31) | 63)
        qt.writel(L2 + 0x8C, 1 << 17)                   # ... the L2 clear
        c.sendall(b'\xff\xf3')                          # IAC BREAK
        n = poll(lambda: qt.readl(uart + 0x04) >> 16 & 0x3FF, 1)
        check('a break: status 9 on interrupt 10, its NUL at the ring\'s 0',
              (n, qt.readl(uart + 0x18) >> 9 & 1,
               qt.readl(intc + 0x08) >> 10 & 1, qt.readb(ring)),
              (1, 1, 1, 0))
        qt.writel(uart + 0x18, 1 << 9)
        check('break status is write-1-to-clear',
              qt.readl(uart + 0x18) >> 9 & 1, 0)
        c.close()
    finally:
        qt.close()


def test_ev200_usb_nak(qemu):
    print('ak3918ev200: USB host on 18; a NAKed bulk IN is retried '
          'silently while the NAK limit is 0 (OpenIPC/linux#382)')
    qt = QTest(qemu, 'ak3918ev200',
               ['-netdev', 'user,id=un', '-device',
                'usb-net,netdev=un,port=1'])
    try:
        qt.writeb(USB + 0x01, 0x21)             # POWER: HSENAB | SUSPENDM
        qt.writeb(USB + 0x0B, 0xF7)
        qt.writeb(USB + 0x60, 1)                # session
        check('connect on interrupt 18', qt.readl(SYSCTRL + 0x4C) >> 18 & 1, 1)
        qt.readb(USB + 0x0A)
        qt.writeb(USB + 0x01, 0x29)             # bus reset
        qt.writeb(USB + 0x01, 0x21)
        qt.writeb(USB + 0x00, 0)
        ok, desc = usb_get_device_descriptor(qt)
        check('usb-net enumerates over EP0 (0525:a4a2)', (ok, desc[8:12]),
              (True, b'\x25\x05\xa2\xa4'))
        for setup in ([0, 5, 5, 0, 0, 0, 0, 0],         # SET_ADDRESS 5
                      [0, 9, 1, 0, 0, 0, 0, 0],         # SET_CONFIGURATION 1
                      [1, 11, 1, 0, 1, 0, 0, 0]):       # data iface alt 1
            usb_ep0(qt, setup, 0x0A)
            usb_ep0(qt, csr0=0x60)
            usb_ep0(qt, csr0=0x00)
            qt.writeb(USB + 0x00, 5)
        qt.writew(USB + 0x08, 1 << 1)           # INTRRXE: EP1
        qt.writeb(USB + 0x0E, 1)                # INDEX 1: the bulk IN
        qt.writeb(USB + 0x1C, 0x62)             # high speed, bulk, EP 2
        qt.writew(USB + 0x14, 512)
        qt.writeb(USB + 0x1D, 0)                # RXINTERVAL: no NAK limit
        qt.readw(USB + 0x04)
        qt.writeb(USB + 0x16, 0x20)             # RXCSR: REQPKT
        qt.step(50 * 1000000)
        check('NAK limit 0: no interrupt in 50 ms, REQPKT still set',
              (qt.readw(USB + 0x04), qt.readb(USB + 0x16) & 0x28,
               qt.readl(SYSCTRL + 0x4C) >> 18 & 1), (0, 0x20, 0))
        qt.writeb(USB + 0x16, 0x10)             # FLUSHFIFO (what dequeue does)
        qt.step(50 * 1000000)
        check('flushed: REQPKT gone, and nothing reported after',
              (qt.readb(USB + 0x16) & 0x20, qt.readw(USB + 0x04)), (0, 0))
        qt.writeb(USB + 0x1D, 4)                # 2^3 microframes
        qt.writeb(USB + 0x16, 0x20)
        qt.step(5 * 1000000)
        check('NAK limit 4 at high speed: NAK timeout (DATAERROR) on INTRRX',
              (qt.readw(USB + 0x04), qt.readb(USB + 0x16) & 0x08), (2, 0x08))
    finally:
        qt.close()


def qom_get(path, obj, prop):
    """qom-get over a -qmp unix: socket"""
    m = socket.socket(socket.AF_UNIX)
    m.settimeout(5)
    m.connect(path)
    f = m.makefile('rw', buffering=1)
    f.readline()                                # the greeting
    for c in ({'execute': 'qmp_capabilities'},
              {'execute': 'qom-get',
               'arguments': {'path': obj, 'property': prop}}):
        f.write(json.dumps(c) + '\n')
        f.flush()
        while True:
            r = json.loads(f.readline())
            if 'return' in r or 'error' in r:
                break
    m.close()
    return r.get('return', r.get('error'))


def qmp_cmd(path, cmd, args=None):
    """One QMP command over a -qmp unix: socket; its return"""
    m = socket.socket(socket.AF_UNIX)
    m.settimeout(5)
    m.connect(path)
    f = m.makefile('rw', buffering=1)
    f.readline()                                # the greeting
    c = {'execute': cmd}
    if args:
        c['arguments'] = args
    for c in ({'execute': 'qmp_capabilities'}, c):
        f.write(json.dumps(c) + '\n')
        f.flush()
        while True:
            r = json.loads(f.readline())
            if 'return' in r or 'error' in r:
                break
    m.close()
    return r.get('return', r.get('error'))


def qom_get(path, obj, prop):
    return qmp_cmd(path, 'qom-get', {'path': obj, 'property': prop})


def test_ev200_ircut(qemu):
    print('ak3918ev200,ircut-gpios=42:41: an IR-cut coil bridge on GPIO '
          '42 / 41 (OpenIPC/majestic#468)')
    mon = os.path.join(tempfile.mkdtemp(), 'qmp.sock')
    qt = QTest(qemu, 'ak3918ev200,ircut-gpios=42:41',
               ['-qmp', 'unix:%s,server=on,wait=off' % mon,
                '-d', 'guest_errors,unimp'])
    errlog = os.path.join(qt.dir, 'qemu.err')

    def pos():
        return qom_get(mon, '/machine/isp', 'ircut-pos')

    def pulses():
        return qom_get(mon, '/machine/isp', 'ircut-pulses')

    def drive(a, b):
        # 42 is bank 1 bit 10, 41 bank 1 bit 9: both outputs
        qt.writel(GPIO + 0x0C + 4, (a << 10) | (b << 9))

    def log():
        return open(errlog).read()

    try:
        # one write takes both pads from their pull-up high to low: no pulse
        qt.writel(GPIO + 0x00 + 4, (1 << 10) | (1 << 9))
        check('the filter starts in; making both pads outputs is no pulse',
              (pos(), pulses()), ('in', 0))
        drive(1, 0)
        qt.step(150 * 1000000)
        drive(0, 0)
        check('42 high, 41 low: the filter swings out', (pos(), pulses()),
              ('out', 1))
        drive(1, 1)
        qt.step(150 * 1000000)
        drive(0, 0)
        check('both high moves nothing', (pos(), pulses()), ('out', 1))
        drive(0, 1)
        qt.step(150 * 1000000)
        drive(0, 0)
        check('41 high, 42 low: back in', (pos(), pulses()), ('in', 2))
        check('the pulse is logged', 'IR-cut in after a 150 ms pulse' in
              log(), True)
        drive(1, 0)
        drive(0, 0)
        check('a pulse with no time between the writes still swings it',
              (pos(), pulses()), ('out', 3))
        drive(0, 1)
        qt.step(70 * 1000000)
        drive(1, 0)
        qt.step(90 * 1000000)
        drive(0, 0)
        check('turned straight round: both pulses are logged',
              ('IR-cut in after a 70 ms pulse' in log(),
               'IR-cut out after a 90 ms pulse' in log(), pos(), pulses()),
              (True, True, 'out', 5))
        drive(0, 1)
        qt.step(500 * 1000000)
        drive(0, 0)
        check('a coil held past 400 ms is reported',
              'energised for more than 400 ms' in log(), True)
        drive(1, 0)
        qt.step(100 * 1000000)
        qmp_cmd(mon, 'system_reset')
        qt.step(600 * 1000000)
        check('a reset leaves the filter where it was, and stops the coil '
              'watchdog', (pos(), log().count('energised for more than')),
              ('out', 1))
    finally:
        qt.close()
    for bad in ('42:', ':41', '96', '42:41:40', 'x', '42x', '4294967338',
                '42:41x'):
        out = subprocess.run([qemu, '-M', 'ak3918ev200,ircut-gpios=' + bad,
                              '-display', 'none', '-nodefaults', '-S'],
                             capture_output=True, text=True, timeout=30)
        check('ircut-gpios=%s is refused' % bad,
              'PAD (one pad' in out.stderr, True)
    out = subprocess.run([qemu, '-M', 'ak3918ev200,ircut-gpios=42:42',
                          '-display', 'none', '-nodefaults', '-S'],
                         capture_output=True, text=True, timeout=30)
    check('ircut-gpios with one pad twice is refused',
          'two different GPIOs' in out.stderr, True)
    out = subprocess.run([qemu, '-M', 'ak3918ev300,ircut-gpios=79:78',
                          '-display', 'none', '-nodefaults', '-S'],
                         capture_output=True, text=True, timeout=30)
    check("ircut-gpios on the EV300's sensor reset (79) is refused",
          "GPIO 79 is the sensor's reset" in out.stderr, True)
    out = subprocess.run([qemu, '-M', 'ak3918ev200,ircut-gpios=43:44', '-S',
                          '-display', 'none', '-nodefaults', '-monitor',
                          'stdio'], input='info qtree\nquit\n',
                         capture_output=True, text=True, timeout=30)
    check('ircut-gpios 43:44 is taken (another board\'s pads)',
          out.returncode == 0 and 'ircut-gpios' not in out.stderr, True)
    mig = os.path.join(tempfile.mkdtemp(), 'bridge.mig')
    hmp(qemu, ['-M', 'ak3918ev200,ircut-gpios=42:41', '-S'],
        ['migrate file:' + mig])
    out = hmp(qemu, ['-M', 'ak3918ev200', '-S', '-incoming', 'file:' + mig],
              ['info status'])
    check('a bridge\'s saved state is refused on one pad, saying so',
          'saved with the IR-cut filter on a coil bridge' in out, True)
    out = hmp(qemu, ['-M', 'ak3918ev200,ircut-gpios=42:41', '-S',
                     '-incoming', 'file:' + mig], ['info status'])
    check('...and loads on the bridge it was saved with',
          'IR-cut' not in out and 'error' not in out.lower(), True)
    out = subprocess.run([qemu, '-M', 'ak3918ev300,ircut-gpios=79',
                          '-display', 'none', '-nodefaults', '-S'],
                         capture_output=True, text=True, timeout=30)
    check("one pad above 63 is refused: no pull-down is modelled there",
          'must be GPIO 0..63' in out.stderr, True)
    out = subprocess.run([qemu, '-M', 'ak3918ev300,ircut-gpios=70:79',
                          '-display', 'none', '-nodefaults', '-S'],
                         capture_output=True, text=True, timeout=30)
    check("a bridge side on the EV300's sensor reset (79) is refused",
          "GPIO 79 is the sensor's reset" in out.stderr, True)
    out = subprocess.run([qemu, '-M', 'ak3919ev330,ircut-gpios=25',
                          '-display', 'none', '-nodefaults', '-S'],
                         capture_output=True, text=True, timeout=30)
    check('a machine with no ISP model refuses a filter, before its flash '
          'chip select (25) is pulled', 'no ISP model' in out.stderr and
          out.returncode != 0, True)
    out = subprocess.run([qemu, '-M', 'ak3918ev330,ircut-gpios=25',
                          '-display', 'none', '-nodefaults', '-S'],
                         capture_output=True, text=True, timeout=30)
    check('the AK3918EV330, which has one, refuses it on the flash chip '
          'select (25)', "boot flash's chip select" in out.stderr and
          out.returncode != 0, True)


def test_ev200_ircut_single(qemu):
    print('ak3918ev200: the IR-cut filter on one pad, GPIO 42, held high for '
          'night (the A03AK2H1N_JW_SC1345, OpenIPC/majestic#468)')
    mon = os.path.join(tempfile.mkdtemp(), 'qmp.sock')
    qt = QTest(qemu, 'ak3918ev200',
               ['-qmp', 'unix:%s,server=on,wait=off' % mon,
                '-d', 'guest_errors,unimp'])
    errlog = os.path.join(qt.dir, 'qemu.err')

    def pos():
        return qom_get(mon, '/machine/isp', 'ircut-pos')

    def log():
        return open(errlog).read()

    bit = 1 << 10                       # 42: bank 1 bit 10
    try:
        check('the board holds the pad low: it reads 0 as an input, and the '
              'filter is in', (qt.readl(GPIO + 0x18 + 4) & bit, pos()),
              (0, 'in'))
        qt.writel(GPIO + 0x00 + 4, bit)         # an output, low
        check('an output driven low: still in', pos(), 'in')
        qt.writel(GPIO + 0x0C + 4, bit)
        qt.step(2000 * 1000000)
        check('held high: out, and it stays out for as long as it is held',
              pos(), 'out')
        check('holding is what a single pad is for: no coil watchdog',
              'energised for more than' in log(), False)
        qt.writel(GPIO + 0x0C + 4, 0)
        check('low: the spring brings it back', pos(), 'in')
        check('and the hold is logged', 'IR-cut in after 2000 ms held out'
              in log(), True)
        qt.writel(GPIO + 0x0C + 4, bit)
        qt.step(150 * 1000000)
        qt.writel(GPIO + 0x0C + 4, 0)
        check('a 150 ms pulse is two clicks and leaves it in',
              (pos(), qom_get(mon, '/machine/isp', 'ircut-pulses')),
              ('in', 2))
        qt.writel(GPIO + 0x00 + 4 , (1 << 9) | bit)
        qt.writel(GPIO + 0x0C + 4, 1 << 9)
        check('41 is not wired to it', pos(), 'in')
        qt.writel(GPIO + 0x0C + 4, bit)
        qt.writel(GPIO + 0x00 + 4, 1 << 9)      # 42 back to an input
        check('the pad let go (an input again): the board pulls it low, in',
              pos(), 'in')
        qt.writel(GPIO + 0x00 + 4, bit)
        qt.writel(GPIO + 0x0C + 4, bit)
        check('held out again', pos(), 'out')
        qmp_cmd(mon, 'system_reset')
        qt.step(10 * 1000000)
        check('a reset lets go of the pad: the spring brings it back in',
              pos(), 'in')
    finally:
        qt.close()



def sfc_bank(qt, n, op, iface, length=0, addr=0, mask=0, match=0):
    b = SFC + 0x200 + 0x40 * n
    qt.writel(b + 0x00, op)
    qt.writel(b + 0x04, addr)
    qt.writel(b + 0x18, mask)
    qt.writel(b + 0x1C, match)
    qt.writel(b + 0x20, iface)
    qt.writel(b + 0x24, length)


def sfc_run(qt, last, dma=False):
    qt.writel(SFC + 0x180, last | (1 << 31) | ((1 << 30) if dma else 0))


def test_av130_sfc(qt):
    # The AV130 U-Boot's SFC v2 driver, as hw/ssi/ak-sfc.c models it.
    qt.writel(SFC + 0x100, 1)
    check('SFC: XIP stop acknowledged (0x100 bit 1)',
          qt.readl(SFC + 0x100) & 2, 2)
    qt.writel(SFC + 0x100, 0x10)
    check('SFC: FIFO reset self-clears', qt.readl(SFC + 0x100) & 0x10, 0)
    check('SFC: idle', qt.readl(SFC + 0xD0) & 0x20, 0x20)
    qt.writel(SFC + 0xC0, 0x0504)
    # RDID: 6 bytes clocked through the bank's data register, first 4 kept
    sfc_bank(qt, 0, 0x9F, 0x10000440, 5 << 6)
    sfc_run(qt, 0, dma=True)
    check('SFC: RDID done (0x0D0 bit 4)', qt.readl(SFC + 0xD0) & 0x10, 0x10)
    check('SFC: RDID in bank 0 +0x0C, first byte low',
          qt.readl(SFC + 0x200 + 0x0C) & 0xFFFFFF, 0x1740C8)
    qt.writel(SFC + 0xD0, 0x10)
    check('SFC: done is write-1-to-clear', qt.readl(SFC + 0xD0) & 0x10, 0)
    check('SFC: start clears itself', qt.readl(SFC + 0x180) >> 31, 0)
    # a FIFO read of 16 bytes from the pattern at 0x10000
    qt.writel(SFC + 0x100, 0x10)
    sfc_bank(qt, 0, 0x03, 0x4C0, 8 | (15 << 6), 0x10000)
    sfc_run(qt, 0)
    words = [qt.readl(SFC + 0x184) for _ in range(4)]
    want = [struct.unpack_from('<I', bytes((0x10000 + i) * 7 & 0xFF
                                           for i in range(16)), 4 * k)[0]
            for k in range(4)]
    check('SFC: FIFO read returns the flash, little-endian', words == want,
          True)
    check('SFC: an empty FIFO reads 0', qt.readl(SFC + 0x184), 0)
    # WREN, then a FIFO page program: it waits for its bytes
    sfc_bank(qt, 0, 0x06, 0x10004040)
    sfc_run(qt, 0, dma=True)
    qt.writel(SFC + 0xD0, 0x10)
    sfc_bank(qt, 0, 0x02, 0x44C0, 8 | (7 << 6), 0x20000)
    sfc_run(qt, 0)
    check('SFC: a program waits for the FIFO', qt.readl(SFC + 0xD0) & 0x30, 0)
    qt.writel(SFC + 0x184, 0x44332211)
    qt.writel(SFC + 0x184, 0x88776655)
    check('SFC: then completes', qt.readl(SFC + 0xD0) & 0x30, 0x30)
    check('SFC: XIP window reads what was programmed',
          (qt.readl(SFC_XIP + 0x20000), qt.readl(SFC_XIP + 0x20004)) ==
          (0x44332211, 0x88776655), True)
    qt.writel(SFC + 0xD0, 0x10)
    # WREN, then a 4 KiB erase with an RDSR poll bank behind it
    sfc_bank(qt, 0, 0x06, 0x10004040)
    sfc_run(qt, 0, dma=True)
    qt.writel(SFC + 0xD0, 0x10)
    sfc_bank(qt, 0, 0x20, 0x100040C0, 8, 0x20000)
    sfc_bank(qt, 1, 0x05, 0x18000040, 0, 0, 0xFFFFFFFE, 0)
    sfc_run(qt, 1, dma=True)
    check('SFC: erase and its status poll complete',
          qt.readl(SFC + 0xD0) & 0x10, 0x10)
    check('SFC: the sector reads erased', qt.readl(SFC_XIP + 0x20000),
          0xFFFFFFFF)
    qt.writel(SFC + 0xD0, 0x10)
    # programs one after another, no FIFO reset between: the FIFO recycles
    ok = True
    for k in range(3):
        sfc_bank(qt, 0, 0x06, 0x10004040)
        sfc_run(qt, 0, dma=True)
        qt.writel(SFC + 0xD0, 0x10)
        sfc_bank(qt, 0, 0x02, 0x44C0, 8 | (5 << 6), 0x21000 + 0x10 * k)
        sfc_run(qt, 0)
        qt.writel(SFC + 0x184, 0xA0A0A000 | k)
        qt.writel(SFC + 0x184, 0x0000B0B0)        # 6 bytes, 2 of padding
        ok &= bool(qt.readl(SFC + 0xD0) & 0x10)
        ok &= qt.readl(SFC_XIP + 0x21000 + 0x10 * k) == 0xA0A0A000 | k
        ok &= qt.readl(SFC_XIP + 0x21004 + 0x10 * k) & 0xFFFF == 0xB0B0
        qt.writel(SFC + 0xD0, 0x10)
    check('SFC: repeated FIFO programs, padding dropped', ok, True)
    # 4-byte addressing (0xB7 ... 0xE9): the XIP window follows the NOR
    sfc_bank(qt, 0, 0xB7, 0x10004040)
    sfc_run(qt, 0, dma=True)
    qt.writel(SFC + 0xD0, 0x10)
    b4 = qt.readl(SFC_XIP + 0x10000)
    sfc_bank(qt, 0, 0xE9, 0x10004040)
    sfc_run(qt, 0, dma=True)
    qt.writel(SFC + 0xD0, 0x10)
    check('SFC: XIP reads right in 4-byte mode and after it',
          (b4, qt.readl(SFC_XIP + 0x10000)) == (want[0], want[0]), True)
    # a poll for a status the NOR never shows: busy, not done, until the
    # FIFO reset abandons it
    sfc_bank(qt, 0, 0x05, 0x18000040, 0, 0, 0xFFFFFFFE, 1)
    sfc_run(qt, 0, dma=True)
    check('SFC: a poll that never matches is not done',
          qt.readl(SFC + 0xD0) & 0x30, 0)
    qt.writel(SFC + 0x100, 0x10)
    check('SFC: the FIFO reset abandons it', qt.readl(SFC + 0xD0) & 0x20,
          0x20)


def main():
    ap = argparse.ArgumentParser()
    root = os.path.dirname(os.path.dirname(os.path.dirname(
        os.path.abspath(__file__))))
    ap.add_argument('--qemu', default=os.path.join(
        root, 'qemu-src/build/qemu-system-arm'))
    args = ap.parse_args()

    tmp = tempfile.mkdtemp()
    atexit.register(shutil.rmtree, tmp, True)
    path = os.path.join(tmp, 'flash.bin')
    out = os.path.join(tmp, 'uart0.txt')
    code = make_image(path)
    qt = QTest(args.qemu, 'ak3918ev300,flash-file=%s' % path,
               ['-serial', 'file:' + out])
    try:
        test_boot_rom(qt, code)
        test_sysctrl(qt)
        test_uart(qt, out)
        test_spi(qt, path)
        test_spi_more(qt, path)
        test_misc(qt)
        test_mac(qt)
        test_mci(qt)
    finally:
        qt.close()
    path330 = os.path.join(tmp, 'flash330.bin')
    make_image(path330, b'ANYKAH3B')
    test_ev330(args.qemu, path330)
    path300l = os.path.join(tmp, 'flash300l.bin')
    make_image(path300l, b'AK_H322L')
    test_ev300l(args.qemu, path300l)
    path300l2 = os.path.join(tmp, 'flash300l-dual.bin')
    make_image(path300l2, b'AK_H322L')
    test_ev300l_dual(args.qemu, path300l2)
    test_ev300l_dual_migration(args.qemu, tmp, path300l2)
    test_aspen_osd(args.qemu, path300l2)
    test_sar_inputs(args.qemu, path, path330)
    test_watchdog(args.qemu, path)
    test_watchdog_migration(args.qemu, tmp)
    test_av100(args.qemu, tmp)
    test_av100_codec(args.qemu, tmp)
    test_av130(args.qemu, tmp)
    test_av130_usb(args.qemu)
    test_uart_break(args.qemu, path)
    test_av130_uart_l2(args.qemu)
    test_ev200_usb_nak(args.qemu)
    test_ev200_ircut(args.qemu)
    test_ev200_ircut_single(args.qemu)
    test_rejections_and_migration(args.qemu, tmp, path)
    print('%s: %d failure(s)' % ('FAIL' if failures else 'PASS', failures))
    sys.exit(1 if failures else 0)


if __name__ == '__main__':
    main()
