#!/usr/bin/env python3
"""Register-level checks of the Fullhan FH885xV200 models, no guest needed.

QEMU runs the fh8856v200 machine under qtest and this script plays the
vendor drivers (docs/fullhan.md):

  - the mask ROM: a synthetic "2BL*" boot header's uboot record is staged
    at its load address, with the stub at 0 that enters it -- also from a
    header longer than 0x300;
  - the V100 GMAC's receive start: the first SR after the ring is set up
    waits for the descriptor fetch, later ones take a waiting frame at once;
  - fh-pmu: chip, package and DDR IDs, the NOR boot strap U-Boot keys its
    environment on, resets that read back finished, the PTS latch; the
    words a ramboot fills, preset when QEMU skips the ramboot, 0 when the
    ROM starts U-Boot itself, and written only under their bit in 0x32C;
  - fh-intc: a timer interrupt through enable and mask, FINALSTATUS read a
    byte at a time as the kernel's find_first_bit() does;
  - fh-timer: a disabled channel reads 0, a periodic one interrupts until
    EOI;
  - fh-uart: USR's FIFO bits;
  - fh-spi + the W25Q64 on GPIO 6: JEDEC ID by TX+RX, a fast read whose one
    dummy byte stands for 8 cycles, an RX-only read in 16-bit swapped
    frames, and one drained by the AXI DMAC through the data window on
    handshake 4;
  - fh-axi-dmac: the kernel's channel count probe, a memory-to-memory list;
  - fh-i2c: an absent target aborts with 7B_ADDR_NOACK, then STOP_DET;
  - every machine: its chip / package IDs, then a migration round trip;
  - fh-aes: FIPS-197 / SP 800-38A vectors through the DMA engine (ECB,
    CBC chained across two transfers, CTR, CFB, OFB, DES), its interrupt;
  - fh-sadc: a v3 conversion's done bit and interrupt;
  - sensor=: the default sensors' chip IDs read through I2C0 the way the
    vendor apps read them (GC4653's 16-bit registers, GC2053's 8-bit), and
    a 16-bit part ignoring ipctool's one-byte probe; a CV2003's two IDs,
    the one ipctool reads and the one the FH8852V201 app does;
  - fh-rtc: the packed counter, a written time read back, the offset LUT
    words beside it;
  - fh-wdt: interrupt on the first expiry in response mode, paused by the
    PMU;
  - the GMAC: an IP101G at MDIO address 0;
  - fh8852v100: its chip IDs, the timer clock the PMU's divider sets (the
    kernel's 50 MHz), and a flash read on GPIO 54 drained by the AHB DMAC
    on handshake 2 through a descriptor list;
  - ftc203: the ARC runs a VEU job the ARM staged in DDR when PMU 0x1D8
    bit 16 rings it, copies the result back, and says so in PMU 0x1DC bit 0
    on SPI 9, acknowledged at 0x1D8, the NAL table copied to its own DDR
    buffer; the ISP runs while ISPP+0x34 and +0x100 both have bit 0 set
    (5 / 5), at one clock across pauses, its core reset reads done at
    +0x44, and its picture start, frame end and the VPU come as bits 16, 0
    and 17 of ISPP+0x04, a pause before the end posting none; fh8652 keeps
    the mailbox.
  - fh8652: the GIC-400 distributor where its kernel's init_irq maps it;
  - fh8626v200 (the FT-C203 die): its XM25QH64C, or a P25Q64H with
    flash-type=, on GPIO 6, which a flash boot leaves an output as the
    mask ROM does, read in EEPROM mode the way upstream designware_spi
    does it (the command queued with SER 0, the read started by SER); the ISP as the open fh8626-camera driver drives it --
    both core resets read done at +0x44, ISPF END (cause bit 1) only once
    enabled at +0x08 (the frames are written either way), channel 0's
    NV12 from the VPU in the ISP window at the address latched at the
    frame's start, and never outside RAM, lit by the SC2336's exposure and
    the white balance at +0x570 / +0x574;
  - fh8626v100: the block resets at 0x04C, UART0 answering across its
    1 MB slot, SPI0 at 0xF0E00000 reading the flash's ID, and the
    timer clock: 10 MHz from reset (the vendor kernel), 50 MHz once
    DIV5[7:0] is 1 (OpenIPC's 4.19);
  - fh8626v100's ARC600 (fh-arc): a program booted through the PMU's
    boot words, run and reset bits -- ALU, shifts, flags and conditions,
    BL / J / BRcc, loads and stores, LR, the doorbells both ways and IRQ
    32, the instruction-error exception, a second boot after a reset;
  - fh8626v100's vendor ARC firmware (fh-vbus), from rtvbus.ko's side: the
    rings found through the image, the ready words, channels opened,
    refused and closed, calls answered later and never in the doorbell,
    messages in several packets, around the rings' end and with the ARM
    not reading, the vendor's own reset bit, a call across a migration;
  - fh8626v100's CSI, ISP and VPU (fh-csi, fh-isp) behind a GC1054,
    programmed as OpenIPC's drivers do: frames only with the CSI out of
    reset, at the sensor's 40 ms, their interrupts, NV12 at the address
    latched at the frame's start, zone and AWB statistics at the light's
    ratios, a sensor exposure showing three frame events later;
  - fh8626v100's JPEG (fh-jpeg) and H.264 (fh-pae) engines, programmed as
    OpenIPC's drivers do: the JPEG's ID, a whole JFIF at the coded size,
    rotation, decoded by PIL where it is installed; the PAE's reset, its
    header FIFO leading the escaped payload, the bit count and interrupt,
    a P picture predicted from the IDR's reconstruction, a small ring;
  - fh8632: its chip and variant IDs, the PTS counter at 0xE7000040, and
    the RTC v1's direct counter, sync bits and set-up magic;
  - FH885xV200's media (docs/fullhan.md): the ARC625's services (fh-xbus)
    booted through PMU 0x078 / 0x2010, its sysinfo posted in PMU 0x1F0 on
    IRQ 32 through the DDR's top alias, a vbus channel opened by name, the
    softcore version and a CTU table answered, "HEVC_CB" pushed after it;
    the VEU's boot answer (fh-v200-veu) and its idle handshake; a VPU
    package (fh-v200-vpu) applied at a frame start, its start before its
    done; the JPEG engine's ID (fh-v200-jpeg);
  - outside qtest: machine state migrates to a file and back.

    python3 qemu/tests/test-fullhan.py [--qemu PATH]
"""
import argparse
import atexit
import json
import os
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import time

PMU = 0xF0000000
INTC = 0xE0200000
DMAC = 0xE0300000
GMAC = 0xE0600000
SDC0 = 0xE2000000
I2C0 = 0xF0200000
GPIO0 = 0xF0300000
SPI0 = 0xF0500000
UART0 = 0xF0700000
TIMER = 0xF0C00000
WDT = 0xF0D00000
RTC = 0xF1500000
DDR = 0xA0000000

LOAD = 0xA0800000
JEDEC = 0xEF4017                    # W25Q64, for an 8 MiB image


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
        self.irq = None             # an intercepted line's last level

    def cmd(self, line):
        self.f.write(line + '\n')
        self.f.flush()
        while True:
            r = self.f.readline()
            if not r:
                with open(os.path.join(self.dir, 'qemu.err')) as f:
                    raise RuntimeError('QEMU died: ' + f.read()[-300:])
            r = r.strip()
            if r.startswith('IRQ raise'):
                self.irq = 1
            elif r.startswith('IRQ lower'):
                self.irq = 0
            if r.startswith(('OK', 'FAIL', 'ERR')):
                return r

    def writel(self, a, v):
        self.cmd('writel 0x%x 0x%x' % (a, v))

    def readl(self, a):
        return int(self.cmd('readl 0x%x' % a).split()[1], 16)

    def readb(self, a):
        return int(self.cmd('readb 0x%x' % a).split()[1], 16)

    def readw(self, a):
        return int(self.cmd('readw 0x%x' % a).split()[1], 16)

    def write(self, a, data):
        self.cmd('write 0x%x 0x%x 0x%s' % (a, len(data), data.hex()))

    def read(self, a, n):
        return bytes.fromhex(self.cmd('read 0x%x 0x%x' % (a, n)).split()[1][2:])

    def step(self, ns):
        self.cmd('clock_step %d' % ns)

    def close(self):
        self.proc.kill()
        self.proc.wait()
        shutil.rmtree(self.dir, ignore_errors=True)


failures = 0


def shown(v):
    if isinstance(v, (bool, str)) or v is None:
        return v
    if isinstance(v, tuple) or (isinstance(v, list) and
                                not all(isinstance(x, int) for x in v)):
        return '(' + ', '.join(str(shown(x)) for x in v) + ')'
    if isinstance(v, list) and any(x > 255 for x in v):
        return ', '.join(hex(x) for x in v)
    if isinstance(v, (bytes, list)):
        return bytes(v)[:8].hex() + ('...' if len(v) > 8 else '')
    return hex(v)


def check(what, got, want):
    global failures
    ok = got == want
    failures += not ok
    print('  %s: %s (%s)' % ('PASS' if ok else 'FAIL', what, shown(got)))


def make_image(path):
    """8 MiB: a 2BL header whose uboot record points at a two-word "U-Boot"
    at flash 0x10000, and a pattern from 0x100000 on."""
    code = [0xE1A00000, 0xEAFFFFFE]         # nop; b .
    img = bytearray(b'\xFF' * (8 << 20))
    img[0:8] = b'2BL*OABD'
    struct.pack_into('<3I', img, 8, 1, 1, 7)
    rec = 0x2C0
    img[rec:rec + 0x40] = bytes(0x40)
    img[rec:rec + 5] = b'uboot'
    struct.pack_into('<4I', img, rec + 0x20, 4 * len(code), 0x10000, LOAD,
                     LOAD)
    struct.pack_into('<%dI' % len(code), img, 0x10000, *code)
    for i in range(0x100000, 0x110000):
        img[i] = i * 7 & 0xFF
    open(path, 'wb').write(img)
    return code, img


def test_boot_rom(qt, code):
    print('mask ROM')
    check('stub at 0: ldr pc, [pc, #-4]', qt.readl(0), 0xE51FF004)
    check('the entry after it', qt.readl(4), LOAD)
    check('U-Boot at its load address', [qt.readl(LOAD), qt.readl(LOAD + 4)]
          == code, True)


def test_pmu(qt):
    print('fh-pmu')
    check('platform ID', qt.readl(PMU), 0x19112201)
    check('package ID (FH8856V200)', qt.readl(PMU + 0x33C), 0x00100001)
    check('DDR size in Mbit', qt.readl(PMU + 0x334), 1024)
    check('boot strap: SPI NOR', qt.readl(PMU + 0x330), 2)
    qt.writel(PMU + 0x48, 0xFFFFFFFB)
    check('an AHB reset reads finished', qt.readl(PMU + 0x48), 0xFFFFFFFF)
    qt.writel(PMU + 0x22C, 1)
    a = qt.readl(PMU + 0x22C)
    qt.step(5000000)
    qt.writel(PMU + 0x22C, 1)
    b = qt.readl(PMU + 0x22C)
    check('PTS latch counts microseconds', 4900 <= b - a <= 5100, True)


def test_timer_intc(qt):
    print('fh-timer, fh-intc')
    check('a disabled channel reads 0', qt.readl(TIMER + 0x04), 0)
    qt.writel(INTC + 0x00, 1 << 3)          # enable the timer source
    qt.writel(TIMER + 0x00, 1000)           # 1 ms at 1 MHz
    qt.writel(TIMER + 0x08, 0x3)            # enable, periodic, unmasked
    v = qt.readl(TIMER + 0x04)
    check('it counts down from LOADCOUNT', 0 < v <= 1000, True)
    qt.step(1500000)
    check('raw interrupt', qt.readl(TIMER + 0xA8) & 1, 1)
    check('INTC raw status bit 3', qt.readl(INTC + 0x18) & (1 << 3), 1 << 3)
    check('FINALSTATUS byte 0', qt.readb(INTC + 0x30), 1 << 3)
    check('FINALSTATUS byte 1', qt.readb(INTC + 0x31), 0)
    qt.writel(INTC + 0x08, 1 << 3)          # mask it
    check('masked: FINALSTATUS clear', qt.readl(INTC + 0x30), 0)
    qt.writel(INTC + 0x08, 0)
    qt.readl(TIMER + 0x0C)                  # EOI
    check('EOI clears it', qt.readl(INTC + 0x30), 0)
    qt.step(1000000)
    check('periodic: again a period later', qt.readl(INTC + 0x30), 1 << 3)
    qt.writel(TIMER + 0x08, 0)
    qt.readl(TIMER + 0x0C)


def test_uart(qt):
    print('fh-uart')
    check('USR: TX FIFO empty and not full, RX empty',
          qt.readl(UART0 + 0x7C), 0x6)
    check('component type', qt.readl(UART0 + 0xFC), 0x44570110)
    check('no slot mirror off FH8626V100', qt.readl(UART0 + 0x20014), 0)


def spi_cs(qt, low):
    """GPIO 6, the flash's select, as gpio_direction_output() drives it."""
    qt.writel(GPIO0 + 0x00, 0 if low else 1 << 6)
    qt.writel(GPIO0 + 0x04, 1 << 6)


def spi_mode(qt, ctrlr0):
    qt.writel(SPI0 + 0x08, 0)
    qt.writel(SPI0 + 0x00, ctrlr0)
    qt.writel(SPI0 + 0x08, 1)


def spi_txrx(qt, data):
    spi_mode(qt, 0x07)                      # 8-bit frames, TX+RX
    for b in data:
        qt.writel(SPI0 + 0x60, b)
    return [qt.readl(SPI0 + 0x60) for _ in data]


def test_spi(qt, img):
    print('fh-spi, W25Q64 on GPIO 6')
    spi_cs(qt, True)
    rx = spi_txrx(qt, [0x9F, 0, 0, 0])
    spi_cs(qt, False)
    check('JEDEC ID', (rx[1] << 16) | (rx[2] << 8) | rx[3], JEDEC)
    spi_cs(qt, True)
    rx = spi_txrx(qt, [0x0B, 0x10, 0x00, 0x00, 0x00] + [0xFF] * 4)
    spi_cs(qt, False)
    check('fast read: one dummy byte is its 8 cycles', bytes(rx[5:]),
          bytes(img[0x100000:0x100004]))
    # RX-only in 16-bit frames with the swap: the command goes out in
    # TX-only mode, then CTRLR1 + 1 frames come in on a dummy write.
    spi_cs(qt, True)
    spi_mode(qt, 0x107)
    for b in (0x03, 0x10, 0x00, 0x10):
        qt.writel(SPI0 + 0x60, b)
    qt.writel(SPI0 + 0x08, 0)
    qt.writel(SPI0 + 0xF4, 1 << 12)
    qt.writel(SPI0 + 0x00, 0x20F)
    qt.writel(SPI0 + 0x04, 3)
    qt.writel(SPI0 + 0x08, 1)
    qt.writel(SPI0 + 0x60, 0xFFFFFFFF)
    check('RX FIFO holds the 4 frames', qt.readl(SPI0 + 0x24), 4)
    got = b''.join(struct.pack('<H', qt.readl(SPI0 + 0x60))
                   for _ in range(4))
    spi_cs(qt, False)
    check('swapped frames are memory order', got,
          bytes(img[0x100010:0x100018]))
    qt.writel(SPI0 + 0x08, 0)
    qt.writel(SPI0 + 0xF4, 0)


def lli(qt, at, sar, dar, items, ctl_lo, last=True, nxt=0):
    words = [sar, 0, dar, 0, items - 1, 0, nxt, 0, ctl_lo,
             (1 << 31) | ((1 << 30) if last else 0)]
    for i, w in enumerate(words):
        qt.writel(at + 4 * i, w)


def test_dmac(qt, img):
    print('fh-axi-dmac')
    qt.writel(DMAC + 0x58, 1)
    check('RESET self-clears', qt.readl(DMAC + 0x58), 0)
    qt.writel(DMAC + 0x10, 1)
    n = 0
    for i in range(8):
        qt.writel(DMAC + 0x18, (1 << i) | (1 << (8 + i)))
        if qt.readl(DMAC + 0x18) < (1 << i):
            break
        n += 1
    check('the kernel\'s probe counts 8 channels', n, 8)
    qt.writel(DMAC + 0x58, 1)
    check('RESET drops them', qt.readl(DMAC + 0x18), 0)
    qt.writel(DMAC + 0x10, 1)

    # Memory to memory, 32-bit items, both sides incrementing.
    src, dst, desc = DDR + 0x100000, DDR + 0x200000, DDR + 0x300000
    for i in range(16):
        qt.writel(src + 4 * i, 0x01010101 * i)
    lli(qt, desc, src, dst, 16, (2 << 8) | (2 << 11))
    ch = DMAC + 0x100
    qt.writel(ch + 0x20, 0xF)
    qt.writel(ch + 0x24, 0)
    qt.writel(ch + 0x28, desc)
    qt.writel(ch + 0x80, 3)
    qt.writel(DMAC + 0x18, 0x101)
    qt.step(1000)
    check('DMA_TFR', qt.readl(ch + 0x88) & 2, 2)
    check('the channel enable dropped', qt.readl(DMAC + 0x18) & 1, 0)
    check('data copied', [qt.readl(dst + 4 * i) for i in range(16)] ==
          [0x01010101 * i for i in range(16)], True)
    qt.writel(ch + 0x98, 0xFFFFFFFF)

    # SPI0 to memory on handshake 4, U-Boot's flash read: 16-bit swapped
    # frames from the data window, its address reloaded per descriptor.
    dst = DDR + 0x400000
    lli(qt, desc, SPI0 + 0x1000, dst, 8, (1 << 8) | (1 << 11) | (1 << 4))
    qt.writel(ch + 0x24, 2 | (4 << 7))
    qt.writel(ch + 0x28, desc)
    qt.writel(DMAC + 0x18, 0x101)
    spi_cs(qt, True)
    spi_mode(qt, 0x107)
    for b in (0x03, 0x10, 0x00, 0x20):
        qt.writel(SPI0 + 0x60, b)
    qt.writel(SPI0 + 0x08, 0)
    qt.writel(SPI0 + 0xF4, 1 << 12)
    qt.writel(SPI0 + 0x00, 0x20F)
    qt.writel(SPI0 + 0x04, 7)
    qt.writel(SPI0 + 0x08, 1)
    qt.writel(SPI0 + 0x4C, 1)               # RX DMA on
    qt.writel(SPI0 + 0x60, 0xFFFFFFFF)
    qt.step(1000)
    spi_cs(qt, False)
    check('handshake transfer done', qt.readl(ch + 0x88) & 2, 2)
    got = b''.join(struct.pack('<I', qt.readl(dst + 4 * i)) for i in range(4))
    check('flash bytes in memory order', got, bytes(img[0x100020:0x100030]))
    qt.writel(SPI0 + 0x4C, 0)
    qt.writel(SPI0 + 0x08, 0)
    qt.writel(SPI0 + 0xF4, 0)


def test_i2c(qt):
    print('fh-i2c')
    check('FIFO depths in COMP_PARAM_1', (qt.readl(I2C0 + 0xF4) >> 8) & 0xFF,
          15)
    qt.writel(I2C0 + 0x6C, 0)
    qt.writel(I2C0 + 0x04, 0x30)
    qt.writel(I2C0 + 0x6C, 1)
    qt.writel(I2C0 + 0x10, 0x100 | 0x200)   # read one byte, then STOP
    raw = qt.readl(I2C0 + 0x34)
    check('TX_ABRT', raw & (1 << 6), 1 << 6)
    check('STOP_DET', raw & (1 << 9), 1 << 9)
    check('7B_ADDR_NOACK', qt.readl(I2C0 + 0x80), 1)
    qt.readl(I2C0 + 0x54)
    check('CLR_TX_ABRT clears it', qt.readl(I2C0 + 0x34) & (1 << 6), 0)


def i2c_xfer(qt, addr, wr, nrd):
    """Write wr, then read nrd bytes (a restart), the way I2C_RDWR does."""
    qt.writel(I2C0 + 0x6C, 0)
    qt.writel(I2C0 + 0x04, addr)
    qt.writel(I2C0 + 0x6C, 1)
    for b in wr:
        qt.writel(I2C0 + 0x10, b)
    for i in range(nrd):
        qt.writel(I2C0 + 0x10, 0x100 | (0x200 if i == nrd - 1 else 0))
    return [qt.readl(I2C0 + 0x10) & 0xFF for _ in range(nrd)]


def test_sensor(qt, name, addr, reg16, idreg, ident):
    print('sensor: %s at 0x%02x' % (name, addr))
    a = [idreg >> 8, idreg & 0xFF] if reg16 else [idreg]
    check('chip ID', i2c_xfer(qt, addr, a, 2), [ident >> 8, ident & 0xFF])
    if reg16:
        # ipctool's narrow probe: one address byte must not find the ID
        check('8-bit probe of a 16-bit part', i2c_xfer(qt, addr, [0xF0], 2),
              [0, 0])
    a = [0x03, 0x40] if reg16 else [0x40]
    i2c_xfer(qt, addr, a + [0x5A, 0xA5], 0)
    check('init table writes read back', i2c_xfer(qt, addr, a, 2),
          [0x5A, 0xA5])


def test_cv2003(qemu):
    print('sensor: cv2003 at 0x35')
    qt = QTest(qemu, 'fh8852v201,sensor=cv2003')
    try:
        for who, reg, want in (('ipctool: 0x3002 / 0x3003', 0x3002,
                                [0x04, 0x20]),
                               ('stock app: 0x307A', 0x307A, [0x02]),
                               ('stock app: 0x3138', 0x3138, [0x03])):
            check(who, i2c_xfer(qt, 0x35, [reg >> 8, reg & 0xFF], len(want)),
                  want)
    finally:
        qt.close()


AES = 0xE8200000


def aes_run(qt, ctl, key, iv, data):
    """One transfer, programmed the way fh_aes.c does it."""
    src, dst = DDR + 0x100000, DDR + 0x110000
    qt.writel(AES + 0x00, ctl)
    for i in range(0, len(key), 4):
        qt.writel(AES + 0x10 + i, int.from_bytes(key[i:i + 4], 'big'))
    if iv:
        for i in range(0, len(iv), 4):
            qt.writel(AES + 0x30 + i, int.from_bytes(iv[i:i + 4], 'big'))
    qt.write(src, data)
    qt.write(dst, bytes(len(data)))
    qt.writel(AES + 0x48, src)
    qt.writel(AES + 0x4C, dst)
    qt.writel(AES + 0x50, len(data))
    qt.writel(AES + 0x5C, 1)
    qt.writel(AES + 0x54, 1)
    return qt.read(dst, len(data))


def test_aes(qt):
    print('fh-aes')
    h = bytes.fromhex
    qt.writel(INTC + 0x00, 1 << 16)
    # FIPS-197 C.1
    out = aes_run(qt, 4 << 1, h('000102030405060708090a0b0c0d0e0f'), None,
                  h('00112233445566778899aabbccddeeff'))
    check('AES-128 ECB', out.hex(), '69c4e0d86a7b0430d8cdb78070b4c55a')
    check('done interrupt (IRQ 16)', qt.readl(INTC + 0x18) & (1 << 16),
          1 << 16)
    qt.writel(AES + 0x68, 7)
    check('cleared', qt.readl(INTC + 0x18) & (1 << 16), 0)
    out = aes_run(qt, 4 << 1 | 1, h('000102030405060708090a0b0c0d0e0f'),
                  None, out)
    check('AES-128 ECB decrypt', out.hex(), '00112233445566778899aabbccddeeff')
    # SP 800-38A F.2.1, the second block in a transfer of its own
    key = h('2b7e151628aed2a6abf7158809cf4f3c')
    out = aes_run(qt, 1 << 7 | 1 << 4 | 4 << 1, key,
                  h('000102030405060708090a0b0c0d0e0f'),
                  h('6bc1bee22e409f96e93d7e117393172a'))
    check('AES-128 CBC', out.hex(), '7649abac8119b246cee98e9b12e9197d')
    out = aes_run(qt, 1 << 4 | 4 << 1, key, None,
                  h('ae2d8a571e03ac9c9eb76fac45af8e51'))
    check('CBC chains across transfers', out.hex(),
          '5086cb9b507219ee95db113a917678b2')
    check('LAST_IV', qt.readl(AES + 0x80), 0x5086cb9b)
    # F.5.1
    out = aes_run(qt, 1 << 7 | 2 << 4 | 4 << 1, key,
                  h('f0f1f2f3f4f5f6f7f8f9fafbfcfdfeff'),
                  h('6bc1bee22e409f96e93d7e117393172a'
                    'ae2d8a571e03ac9c9eb76fac45af8e51'))
    check('AES-128 CTR', out.hex(),
          '874d6191b620e3261bef6864990db6ce'
          '9806f66b7970fdff8617187bb9fffdff')
    # F.3.13 CFB128, F.4.1 OFB
    out = aes_run(qt, 1 << 7 | 4 << 4 | 4 << 1, key,
                  h('000102030405060708090a0b0c0d0e0f'),
                  h('6bc1bee22e409f96e93d7e117393172a'))
    check('AES-128 CFB', out.hex(), '3b3fd92eb72dad20333449f8e83cfb4a')
    out = aes_run(qt, 1 << 7 | 5 << 4 | 4 << 1, key,
                  h('000102030405060708090a0b0c0d0e0f'),
                  h('6bc1bee22e409f96e93d7e117393172a'
                    'ae2d8a571e03ac9c9eb76fac45af8e51'))
    check('AES-128 OFB', out.hex(),
          '3b3fd92eb72dad20333449f8e83cfb4a'
          '7789508d16918f03f53c52dac54ed825')
    out = aes_run(qt, 0, h('133457799bbcdff1'), None, h('0123456789abcdef'))
    if out == bytes(8):
        # DES comes from QEMU's crypto backend; a build without one has none
        print('  SKIP: DES ECB (no crypto backend in this build)')
    else:
        check('DES ECB', out.hex(), '85e813540f0ab405')
    qt.writel(AES + 0x68, 7)


SADC = 0xF1200000


def test_sadc(qt):
    print('fh-sadc (v3)')
    qt.writel(INTC + 0x00, 1 << 16 | 1 << 20)
    qt.writel(SADC + 0x00, 1)                   # enable
    qt.writel(SADC + 0x40, 1 << 3)              # input 3's done interrupt
    qt.writel(SADC + 0x04, 1)                   # take the configuration
    check('not done at once', qt.readl(SADC + 0x44), 0)
    qt.step(200000)
    check('input 3 done', qt.readl(SADC + 0x44), 1 << 3)
    check('interrupt 20', qt.readl(INTC + 0x18) & (1 << 20), 1 << 20)
    qt.writel(SADC + 0x44, ~(1 << 3) & 0xFFFFFFFF)
    check('cleared by the complement', qt.readl(INTC + 0x18) & (1 << 20), 0)

XB_SYS = 0xBFFFE000
XB_N = 0x2000


def xb_sum(b):
    tail = len(b) & 3
    s = 0
    for i in range(tail, 0, -1):
        s = (s << 8) | b[len(b) - tail + i - 1]
    for i in range(0, len(b) - tail, 4):
        s += struct.unpack_from('<I', b, i)[0]
    return s & 0xFFFFFFFF


def xb_send(qt, svc, seq, pl):
    """xbus_rpc.ko's xbus_send(): a packet into the TX ring, the doorbell"""
    reg = XB_SYS + XB_N // 2
    data, size = reg + 0x40, XB_N // 4 - 0x40
    wr = qt.readl(reg + 0x20)
    hdr = bytearray(struct.pack('<IHBBIII', 0x6B706278, len(pl), 0xAA, 0,
                                0, svc, seq))
    struct.pack_into('<I', hdr, 8, (xb_sum(bytes(hdr)) + xb_sum(pl)) &
                     0xFFFFFFFF)
    qt.write(data + wr, bytes(hdr) + pl)
    qt.writel(reg + 0x20, (wr + ((len(pl) + 51) & ~31)) % size)
    qt.writel(PMU + 0x1E4, 1)


def xb_recv(qt):
    """xbus_rx_proc(): the packets the ARC put in the RX ring"""
    reg = XB_SYS + XB_N // 4 * 3
    data, size = reg + 0x40, XB_N // 4 - 0x40
    rd, wr = qt.readl(reg + 0x04), qt.readl(reg + 0x20)
    out = []
    while rd != wr:
        hdr = qt.read(data + rd, 20)
        magic, n, typ, q, cs, svc, seq = struct.unpack('<IHBBIII', hdr)
        pl = qt.read(data + rd + 20, n)
        zero = hdr[:8] + b'\0\0\0\0' + hdr[12:]
        check('RX packet %d checksum' % seq, (xb_sum(zero) + xb_sum(pl)) &
              0xFFFFFFFF, cs)
        out.append((typ, seq, pl))
        rd = (rd + ((n + 51) & ~31)) % size
    qt.writel(reg + 0x04, rd)
    qt.writel(PMU + 0x1F0, 0)
    return out


def test_v200_media(qt):
    print('fh-xbus: the ARC625 firmware\'s services')
    qt.writel(PMU + 0x078, ~(1 << 22) & 0xFFFFFFFF)  # fh_pmu_arxc_reset()
    qt.writel(PMU + 0x2010, 0)
    qt.writel(PMU + 0x078, 0xFFFFFFFF)
    qt.writel(PMU + 0x2010, 0x10)                     # kickoff
    check('no sysinfo before it boots', qt.readl(PMU + 0x1F0), 0)
    qt.step(3000000)
    check('sysinfo posted in 0x1F0', qt.readl(PMU + 0x1F0), XB_SYS)
    check('IRQ 32', qt.readl(INTC + 0x1C) & 1, 1)
    check('its magic, through the DDR alias', qt.readl(XB_SYS), 0x5B5BB5B5)
    check('the RX ring\'s magic', qt.readl(XB_SYS + XB_N // 4 * 3),
          0x5B5BB5B9)
    qt.writel(PMU + 0x1F0, 0)
    xb_send(qt, 0x10000000, 1,
            struct.pack('<II', 0, 1) + b'v_venc'.ljust(20, b'\0'))
    qt.step(100000)
    r = xb_recv(qt)
    check('vbus init answered', str([(t, q) for t, q, _ in r]), str([(0x2B, 1)]))
    ch = struct.unpack_from('<I', r[0][2], 4)[0]
    check('"v_venc" has a channel', 1 <= ch <= 3, True)
    xb_send(qt, 0x10000000, 2, struct.pack('<IIII', ch, 4, 0x0004430A, 0))
    qt.step(100000)
    r = xb_recv(qt)
    check('softcore version', str(struct.unpack('<IIII', r[0][2])[1:4:2]),
          str((0, 0x091C70B3)))
    xb_send(qt, 0x10000000, 3,
            struct.pack('<III', ch, 4, 0x017C4305) + bytes(0x17C))
    qt.step(100000)
    r = xb_recv(qt)
    check('CTU table answered, then HEVC_CB', str([t for t, _, _ in r]),
          str([0x2B, 0x2A]))
    check('HEVC_CB', r[1][2][:8], b'HEVC_CB\0')
    # FH8852V201's: 96 words, the buffers five words later, "use the maps"
    # one.  A 64x64 picture, its left half still in both of them
    TAB, CONF, PREV = 0xA1300000, 0xA1301000, 0xA1302000
    for a in (CONF, PREV):
        qt.write(a, bytes([1, 1, 7, 7]) * 4)
    w = [0] * 96
    w[0], w[1], w[3], w[4], w[20] = 64, 64, 30, 8, 38
    w[42], w[44], w[46], w[48], w[50], w[52] = TAB, 176, CONF, 16, PREV, 16
    w[59] = 1
    xb_send(qt, 0x10000000, 9,
            struct.pack('<III', ch, 4, 0x01804305) + struct.pack('<96I', *w))
    qt.step(100000)
    r = xb_recv(qt)
    check('FH8852V201\'s CTU table answered, then HEVC_CB',
          str([t for t, _, _ in r]), str([0x2B, 0x2A]))
    check('its QP deltas: 8 on what is still', qt.read(TAB, 16),
          bytes([8, 8, 0, 0]) * 4)
    # FT-C203's enc.ko: ft_veu_register_interrupt(), 32 bytes, five
    # interrupt numbers from the media base 0x20; it wants status >= 0 and
    # keeps the words that come back (+0x0C) for the unregister
    irqs = (0x24, 0x25, 0x26, 0x29, 0x20)
    for seq, cmd in ((4, 0x00144307), (5, 0x00144308)):
        xb_send(qt, 0x10000000, seq,
                struct.pack('<III5I', ch, 4, cmd, *irqs))
        qt.step(100000)
        r = xb_recv(qt)
        check('softcore 0x%08x: one reply, status 0' % cmd,
              str([(t, struct.unpack_from('<i', p, 4)[0]) for t, _, p in r]),
              str([(0x2B, 0)]))
        check('softcore 0x%08x: the words back' % cmd,
              str(struct.unpack_from('<5I', r[0][2], 12)), str(irqs))
    # and hhe_sys_init()'s ft_veu_core_init_mem(): 128 bytes, answered 0
    mem = bytes(range(128))
    xb_send(qt, 0x10000000, 6, struct.pack('<III', ch, 4, 0x00804306) + mem)
    qt.step(100000)
    r = xb_recv(qt)
    check('softcore 0x00804306: one reply, status 0',
          str([(t, struct.unpack_from('<i', p, 4)[0]) for t, _, p in r]),
          str([(0x2B, 0)]))

    print('fh-v200-veu: boot and idle handshakes')
    VEU = 0xE7080000
    qt.writel(VEU + 0x18, 0xFFFFFFFF)
    qt.writel(VEU + 0x30, 0x10)
    qt.writel(VEU + 0x30, 0)
    check('not running at once', qt.readl(VEU + 0x00) & 2, 0)
    qt.step(200000)
    check('"HHE RUN"', qt.readl(VEU + 0x00) & 2, 2)
    check('IRQ 4', qt.readl(INTC + 0x18) & (1 << 4), 1 << 4)
    qt.writel(VEU + 0x00, 2)
    check('cleared by writing it back', qt.readl(INTC + 0x18) & (1 << 4), 0)
    qt.writel(0xE7000030, 2)
    check('idle acknowledged', qt.readl(0xE7000034), 1)
    qt.writel(0xE7000030, 0x10000)
    check('and released', qt.readl(0xE7000034), 0)

    print('fh-v200-vpu: a package at a frame start')
    VPU, PKG = 0xEC000000, 0xA1000000
    qt.write(PKG, struct.pack('<IIIIII', 0x8100003C, PKG,     # 0xF0: itself
                              0x82000022, 1, 0,               # 0x88, 0x8C
                              0x01000025) + struct.pack('<I', (35 << 16) | 63))
    qt.writel(VPU + 0x0C, 0x101)
    qt.writel(VPU + 0x0F0, PKG)
    qt.writel(VPU + 0x04, 0x01010019)                         # one from memory
    qt.step(100000)
    check('started', qt.readl(VPU + 0x08), 0x100)
    check('0xEC names the package', qt.readl(VPU + 0xEC), PKG)
    check('its writes applied', qt.readl(VPU + 0x88), 1)
    check('IRQ 9', qt.readl(INTC + 0x18) & (1 << 9), 1 << 9)
    qt.step(2000000)
    check('no done before the start is taken', qt.readl(VPU + 0x08), 0x100)
    qt.writel(VPU + 0x08, 0x100)
    qt.step(2000000)
    check('then done', qt.readl(VPU + 0x08), 1)
    check('reset done reads 1', qt.readl(VPU + 0x404) & 2, 2)

    print('fh-v200-jpeg')
    check('its ID', qt.readl(0xE8300000), 0x00038401)


rtc_busy = 0


def rtc_cmd(qt, cmd, data=None):
    """The driver's handshake: clear CORE_IDLE, command, poll it back."""
    global rtc_busy
    st = qt.readl(RTC + 0x00)
    qt.writel(RTC + 0x00, st & ~(1 << 5))
    if data is not None:
        qt.writel(RTC + 0x1C, data)
    qt.writel(RTC + 0x14, cmd)
    rtc_busy += not qt.readl(RTC + 0x00) & (1 << 5)
    return qt.readl(RTC + 0x18)


def test_rtc(qt):
    print('fh-rtc')
    v = rtc_cmd(qt, 1)
    now = int(time.time())
    secs = (v >> 17) * 86400 + ((v >> 12) & 0x1F) * 3600 + \
        ((v >> 6) & 0x3F) * 60 + (v & 0x3F)
    check('counter is the host time', abs(secs - now) < 5, True)
    t = (20000 << 17) | (12 << 12) | (34 << 6) | 56
    rtc_cmd(qt, 2, t)
    for i in range(12):                     # rtc_adjust()'s offset LUT
        rtc_cmd(qt, (9 + i) << 4 | 2, 0x11111111 * (i & 0xF))
    check('a written time reads back', rtc_cmd(qt, 1) >> 6, t >> 6)
    check('the last LUT word', rtc_cmd(qt, (20 << 4) | 1), 0xBBBBBBBB)
    check('every command left the core idle', rtc_busy, 0)


def test_wdt(qt):
    print('fh-wdt')
    qt.writel(INTC + 0x00, 1 << 2)
    qt.writel(WDT + 0x04, 0)                # 2^16 cycles: 65.5 ms
    qt.writel(WDT + 0x00, 3)                # enable, interrupt first
    qt.writel(WDT + 0x0C, 0x76)
    qt.writel(PMU + 0x1FC, 0x100)           # paused
    qt.step(100000000)
    check('paused: no expiry', qt.readl(WDT + 0x10), 0)
    qt.writel(PMU + 0x1FC, 0)
    qt.step(70000000)
    check('first expiry interrupts', qt.readl(WDT + 0x10), 1)
    check('on INTC source 2', qt.readl(INTC + 0x30) & (1 << 2), 1 << 2)
    qt.writel(WDT + 0x0C, 0x76)
    check('a kick clears it', qt.readl(WDT + 0x10), 0)
    qt.writel(PMU + 0x1FC, 0x100)


def mdio_read(qt, phy, reg):
    qt.writel(GMAC + 0x10, (phy << 11) | (reg << 6) | 1)
    return qt.readl(GMAC + 0x14)


def test_gmac_sd(qt):
    print('GMAC, SD')
    check('IP101G at MDIO address 0',
          (mdio_read(qt, 0, 2) << 16) | mdio_read(qt, 0, 3), 0x02430C54)
    check('nothing at address 1', mdio_read(qt, 1, 2), 0xFFFF)
    check('SD0 empty: CDETECT reads no card', qt.readl(SDC0 + 0x50) & 1, 1)


def make_long_header(path):
    """A header longer than 0x300, as a Vatilon PB4's (FH8856V200): ten
    DDR parameter records, then "ram" (type 0x10, in SRAM) at 0x380 and
    "uboot" (type 0x11, in DDR) at 0x3C0, the size 0x400 at +0x14."""
    code = [0xE1A00000, 0xE1A00000, 0xEAFFFFFE]
    img = bytearray(b'\xFF' * (8 << 20))
    img[0:8] = b'2BL*OABD'
    struct.pack_into('<4I', img, 8, 1, 2, 10, 0x400)
    for i in range(10):
        rec = 0x100 + 0x40 * i
        img[rec:rec + 0x40] = bytes(0x40)
        img[rec:rec + 4] = b'DDR%d' % (i // 3)
        struct.pack_into('<5I', img, rec + 0x20, 0x1080, 0x1000 + 0x1400 * i,
                         0x10000800, 0x10000800, 0x43)
    for rec, name, size, off, load, typ in (
            (0x380, b'ram', 0x3600, 0x10000, 0x10008000, 0x10),
            (0x3C0, b'uboot', 4 * len(code), 0x14000, LOAD, 0x11)):
        img[rec:rec + 0x40] = bytes(0x40)
        img[rec:rec + len(name)] = name
        struct.pack_into('<5I', img, rec + 0x20, size, off, load, load, typ)
    struct.pack_into('<%dI' % len(code), img, 0x14000, *code)
    open(path, 'wb').write(img)
    return code


def test_long_header(qemu, path):
    print('fh8856v200: a boot header longer than 0x300')
    code = make_long_header(path)
    qt = QTest(qemu, 'fh8856v200,flash-file=%s' % path)
    try:
        check('the entry is the uboot record past 0x300', qt.readl(4), LOAD)
        check('U-Boot at its load address',
              [qt.readl(LOAD + 4 * i) for i in range(len(code))] == code, True)
        check('the ramboot QEMU skips leaves the chip info',
              qt.readl(PMU + 0x33C), 0x00100001)
        check('and the DDR size', qt.readl(PMU + 0x334), 1024)
    finally:
        qt.close()


def test_loader_slots(qemu, tmp):
    """FH885xV200's ramboot fills PMU 0x334, 0x33C and the eFuse words,
    each under its bit in 0x32C.  A boot header whose ROM image is U-Boot
    itself, in DDR, has no ramboot: the words stay 0 for U-Boot to fill."""
    print('fh8856v200: the ramboot\'s PMU words, U-Boot started by the ROM')
    path = os.path.join(tmp, 'flash-direct.bin')
    code, img = make_image(path)
    img = bytearray(img)
    struct.pack_into('<I', img, 0x2C0 + 0x30, 0x10)
    open(path, 'wb').write(img)
    qt = QTest(qemu, 'fh8856v200,flash-file=%s' % path)
    try:
        check('U-Boot at its load address', [qt.readl(LOAD), qt.readl(LOAD + 4)]
              == code, True)
        check('the package ID in IP_VER', qt.readl(PMU + 0x004), 0x7850B)
        check('the DDR size is left 0', qt.readl(PMU + 0x334), 0)
        check('the chip info is left 0', qt.readl(PMU + 0x33C), 0)
        for off, bit, val in ((0x334, 1, 1024), (0x33C, 3, 0x00100001),
                              (0x340, 4, 0x1B), (0x344, 5, 0x0A34),
                              (0x348, 6, 0x0A34), (0x364, 13, 3)):
            qt.writel(PMU + off, val)
            check('0x%03X: no write without its bit in 0x32C' % off,
                  qt.readl(PMU + off), 0)
            qt.writel(PMU + 0x32C, 1 << bit)
            qt.writel(PMU + off, val)
            qt.writel(PMU + 0x32C, 0)
            check('0x%03X: written under bit %d' % (off, bit),
                  qt.readl(PMU + off), val)
            qt.writel(PMU + off, 0)
            check('0x%03X: and kept once the bit is clear' % off,
                  qt.readl(PMU + off), val)
    finally:
        qt.close()


def test_gmac_rx_start(qemu):
    """Receive DMA (SR) on the V100 GMAC.  Linux sets SR once after setting
    up the ring and needs the first descriptor fetch to come later; the V100
    U-Boot sets and clears SR around every poll, so later starts must take a
    waiting frame at once.  Frames come in over a dgram netdev; under qtest
    the virtual clock moves only by clock_step, so a frame taken without one
    was taken without the delay."""
    print('fh8852v100: GMAC receive start')
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(('127.0.0.1', 0))
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tx.bind(('127.0.0.1', 0))
    qport = tx.getsockname()[1]
    tx.close()
    qt = QTest(qemu, 'fh8852v100', (
        '-netdev', 'dgram,id=n0,local.type=inet,local.host=127.0.0.1,'
        'local.port=%d,remote.type=inet,remote.host=127.0.0.1,'
        'remote.port=%d' % (qport, rx.getsockname()[1]),
        '-net', 'nic,netdev=n0'))
    ring, bufs = DDR + 0x500000, DDR + 0x510000
    dma = GMAC + 0x1000

    def setup_ring():
        for i in range(4):
            qt.writel(ring + 16 * i, 1 << 31)
            qt.writel(ring + 16 * i + 4, 1536 | ((1 << 25) if i == 3 else 0))
            qt.writel(ring + 16 * i + 8, bufs + 0x800 * i)
            qt.writel(ring + 16 * i + 12, 0)
        qt.writel(dma + 0x0C, ring)                 # RX_BASE

    def send(tag):
        frame = b'\xff' * 6 + bytes(range(6)) + b'\x88\xb5' + tag * 50
        rx.sendto(frame, ('127.0.0.1', qport))
        time.sleep(0.2)
        return len(frame)

    def taken(i):
        return not qt.readl(ring + 16 * i) >> 31

    try:
        qt.writel(GMAC + 0x00, 1 << 2)              # RE
        setup_ring()
        qt.writel(dma + 0x18, 1 << 1)               # SR
        n = send(b'a')
        check('first SR after the ring: no frame before the fetch delay',
              taken(0), False)
        qt.step(1500000)
        time.sleep(0.2)
        check('... and the frame once it has passed', taken(0), True)
        check('... whole with its FCS, first and last',
              qt.readl(ring) & 0x3FFF0300, ((n + 4) << 16) | 0x300)
        qt.writel(dma + 0x18, 0)                    # SR off, as U-Boot does
        send(b'b')
        check('SR off: the frame waits', taken(1), False)
        qt.writel(dma + 0x18, 1 << 1)
        time.sleep(0.2)
        check('SR on again: taken with no clock step', taken(1), True)
        check('... the next frame, in the next buffer',
              qt.read(bufs + 0x800 + 14, 4), b'bbbb')
        qt.writel(dma + 0x18, 0)
        setup_ring()
        qt.writel(dma + 0x18, 1 << 1)
        send(b'c')
        check('a new ring: the first SR is delayed again', taken(0), False)
    finally:
        qt.close()
        rx.close()


def test_v100(qemu, path, img):
    print('fh8852v100: AHB DMAC, timer clock')
    qt = QTest(qemu, 'fh8852v100,flash-file=%s' % path)
    gpio1 = 0xF4000000
    try:
        check('platform ID', qt.readl(PMU), 0x17092901)
        check('package ID (FH8852)', qt.readl(PMU + 0x004), 0xC)
        # The kernel's clk_set_rate(tmr0_clk, 50 MHz): DIV5[23:16] = 1.
        div5 = qt.readl(PMU + 0x38)
        qt.writel(PMU + 0x38, (div5 & ~0xFF0000) | (1 << 16))
        qt.writel(TIMER + 0x00, 50000)          # 1 ms at 50 MHz
        qt.writel(TIMER + 0x08, 0x3)
        qt.step(900000)
        check('50 MHz: not yet at 0.9 ms', qt.readl(TIMER + 0xA8) & 1, 0)
        qt.step(200000)
        check('expired by 1.1 ms', qt.readl(TIMER + 0xA8) & 1, 1)
        qt.writel(TIMER + 0x08, 0)

        dmac = DMAC
        check('FH_PARAMS: encoded, 8 channels',
              qt.readl(dmac + 0x3F4) & ((1 << 28) | (7 << 8)),
              (1 << 28) | (7 << 8))
        # Two descriptors of 4 16-bit items each, from SPI0's DR to memory.
        desc, dst = DDR + 0x300000, DDR + 0x400000
        ctl = (1 << 4) | (1 << 1) | (2 << 9) | (2 << 20)
        for i, (sar, dar, nxt, lo) in enumerate((
                (SPI0 + 0x60, dst, desc + 0x20, ctl | (3 << 27)),
                (SPI0 + 0x60, dst + 8, 0, ctl))):
            for j, w in enumerate((sar, dar, nxt, lo, 4)):
                qt.writel(desc + 0x20 * i + 4 * j, w)
        qt.writel(dmac + 0x398, 1)
        qt.writel(dmac + 0x44, 2 << 7)          # SRC_PER 2: SPI0 RX
        qt.writel(dmac + 0x10, desc)
        qt.writel(dmac + 0x18, 3 << 27)         # LLP enabled: fetch first
        qt.writel(dmac + 0x3A0, 0x101)
        # GPIO 54 (GPIO1 bit 22) selects the flash.
        qt.writel(gpio1 + 0x00, 0)
        qt.writel(gpio1 + 0x04, 1 << 22)
        spi_mode(qt, 0x107)
        for b in (0x03, 0x10, 0x00, 0x40):
            qt.writel(SPI0 + 0x60, b)
        qt.writel(SPI0 + 0x08, 0)
        qt.writel(SPI0 + 0xF4, 1 << 12)
        qt.writel(SPI0 + 0x00, 0x20F)
        qt.writel(SPI0 + 0x04, 7)
        qt.writel(SPI0 + 0x08, 1)
        qt.writel(SPI0 + 0x4C, 1)
        qt.writel(SPI0 + 0x60, 0xFF)
        qt.step(1000)
        qt.writel(gpio1 + 0x00, 1 << 22)
        check('RAW.XFER for channel 0', qt.readl(dmac + 0x2C0) & 1, 1)
        check('the channel enable dropped', qt.readl(dmac + 0x3A0) & 1, 0)
        check('DONE written back to the first descriptor',
              (qt.readl(desc + 16) >> 12) & 1, 1)
        got = b''.join(struct.pack('<I', qt.readl(dst + 4 * i))
                       for i in range(4))
        check('flash bytes in memory order', got,
              bytes(img[0x100040:0x100050]))
    finally:
        qt.close()


def test_fh8652(qemu):
    print('fh8652: GIC')
    qt = QTest(qemu, 'fh8652')
    gicd = 0x30001000
    try:
        check('platform ID', qt.readl(PMU), 0x20031601)
        # The distributor where init_irq maps it.  qtest's accesses are
        # non-secure, and the interrupts reset to secure group 0, so
        # delivery itself is left to booting the dump.
        check('GICD_TYPER at 0x30001004: 64 SPIs',
              qt.readl(gicd + 0x004) & 0x1F, 2)
    finally:
        qt.close()


def xb_boot_venc(qt):
    """Boot the ARC625 stand-in and open its "v_venc" vbus channel."""
    qt.writel(PMU + 0x078, ~(1 << 22) & 0xFFFFFFFF)
    qt.writel(PMU + 0x2010, 0)
    qt.writel(PMU + 0x078, 0xFFFFFFFF)
    qt.writel(PMU + 0x2010, 0x10)
    qt.step(3000000)
    qt.writel(PMU + 0x1F0, 0)
    xb_send(qt, 0x10000000, 1,
            struct.pack('<II', 0, 1) + b'v_venc'.ljust(20, b'\0'))
    qt.step(100000)
    return struct.unpack_from('<I', xb_recv(qt)[0][2], 4)[0]


def test_ftc203_veu_done(qemu):
    """FT-C203's enc.ko leaves the VEU to the ARC625 (OpenIPC/qemu-bench#427):
    it stages its job in DDR, at the address 0x00804306 gave, rings the ARC
    with bit 16 of PMU 0x1D8, and takes the frame done from PMU 0x1DC bit 0
    on SPI 9, acknowledged by writing the word back to 0x1D8 with bits 30, 7
    and 0 cleared."""
    print('ftc203: a VEU job through the ARC and the PMU')
    qt = QTest(qemu, 'ftc203')
    VEU, RAM, JOB, NALT = 0xE7080000, 0xE70C7500, 0xA1000000, 0xA1001000
    try:
        ch = xb_boot_venc(qt)
        # hhe_ctrl+0x60: the job's address at word 0, the NAL table's at 8
        mem = struct.pack('<I', JOB) + bytes(28) + struct.pack('<I', NALT) + \
            bytes(92)
        xb_send(qt, 0x10000000, 2,
                struct.pack('<III', ch, 4, 0x00804306) + mem)
        qt.step(100000)
        xb_recv(qt)
        qt.cmd('irq_intercept_out /machine/pmu veu-irq')
        qt.writel(VEU + 0x18, 0xFFFFFFFF)
        # an empty job, marked: the VEU refuses it as an overflow, and is done
        qt.write(JOB, bytes(0x3BC) + b'\x5a\x5a\x5a\x5a')
        qt.write(0xE70C7B00, b'NALTABLE')              # what the VEU left
        qt.writel(PMU + 0x1D8, 0)                      # hhe_kickoff_fw()
        qt.writel(PMU + 0x1D8, 0x10000)
        check('the job in the VEU\'s RAM', qt.readl(RAM + 0x3BC), 0x5A5A5A5A)
        check('not done yet', qt.readl(PMU + 0x1DC), 0)
        qt.step(2000000)
        check('0x1DC bit 0', qt.readl(PMU + 0x1DC), 1)
        check('SPI 9 up', qt.irq, 1)
        check('not in the mailbox', qt.readl(VEU + 0x00) & 1, 0)
        check('the result back in DDR (overflow, F+0x264)',
              qt.readl(JOB + 0x264), 1)
        check('the NAL table at its DDR address', qt.read(NALT, 8),
              b'NALTABLE')
        st = qt.readl(PMU + 0x1DC)
        qt.writel(PMU + 0x1D8, st & ~0x40000081 & 0xFFFFFFFF)
        check('acknowledged at 0x1D8', qt.readl(PMU + 0x1DC), 0)
        check('SPI 9 down', qt.irq, 0)
        qt.writel(PMU + 0x1D8, 0)
        qt.writel(PMU + 0x1D8, 0x10000)
        qt.step(2000000)
        check('the next job sets it again', qt.readl(PMU + 0x1DC), 1)
        # the VEU's own doorbell, rung by someone else, is not the ARC's job
        qt.writel(PMU + 0x1D8, 0)
        qt.writel(VEU + 0x14, 1)
        qt.step(2000000)
        check('a job the ARC did not start says nothing', qt.readl(PMU + 0x1DC),
              0)
    finally:
        qt.close()

    print('ftc203: the ISP started and paused at ISPP+0x34 / +0x100, its '
          'events in ISPP+0x04')
    qt = QTest(qemu, 'ftc203')
    ISPP, VPU, PKG = 0xE8400000, 0xEC000000, 0xA1000000

    def starts(ms):
        # picture starts seen in MS, each taken and acknowledged at once
        n = 0
        for _ in range(ms // 5):
            qt.step(5000000)
            cause = qt.readl(ISPP + 0x04)
            if cause & 0x10000:
                n += 1
            qt.writel(ISPP + 0x04, cause)          # as isp_interrupt does
        return n

    def starts_left(ms):
        # picture starts in MS, taken without touching a pending end
        n = 0
        for _ in range(ms // 5):
            qt.step(5000000)
            if qt.readl(ISPP + 0x04) & 0x10000:
                n += 1
                qt.writel(ISPP + 0x04, 0x10000)
        return n

    try:
        qt.cmd('irq_intercept_out /machine/isp sysbus-irq')
        qt.writel(ISPP + 0x10, 1)                      # FH885xV200's gates:
        qt.writel(ISPP + 0x48, 1)                      # not FT-C203's
        check('ISPP+0x10 / +0x48 start nothing', starts(200), 0)
        qt.writel(ISPP + 0x40, 2)                      # isp_core_reset()
        check('the core reset reads done at +0x44', qt.readl(ISPP + 0x44) & 2,
              2)
        qt.writel(ISPP + 0x34, 5)
        qt.writel(ISPP + 0x100, 0)
        check('5 / 0 (reset recovery) starts nothing', starts(200), 0)
        qt.writel(ISPP + 0x100, 4)
        check('5 / 4 starts nothing', starts(200), 0)
        qt.writel(ISPP + 0x100, 5)
        qt.step(50000000)
        check('5 / 5: picture start is bit 16', qt.readl(ISPP + 0x04),
              0x10000)
        check('SPI 7 up', qt.irq, 1)
        qt.writel(ISPP + 0x04, 0x10000)
        check('written back, it clears', qt.readl(ISPP + 0x04), 0)
        check('SPI 7 down', qt.irq, 0)
        qt.step(25000000)
        check('the frame end is bit 0', qt.readl(ISPP + 0x04) & 0x10001, 1)
        check('SPI 7 up for it', qt.irq, 1)
        qt.writel(ISPP + 0x04, 1)
        check('written back, it clears', qt.readl(ISPP + 0x04) & 1, 0)
        check('no frame end in ISPP+0x08', qt.readl(ISPP + 0x08) & (1 << 11),
              0)
        n = starts(1000)
        check('25 a second', 24 <= n <= 26, True)
        qt.writel(ISPP + 0x100, 0)                     # the pause
        qt.writel(ISPP + 0x34, 4)
        qt.step(50000000)
        qt.writel(ISPP + 0x04, qt.readl(ISPP + 0x04))
        check('paused, none', starts(200), 0)
        qt.writel(ISPP + 0x34, 5)                      # and on again, twice
        qt.writel(ISPP + 0x100, 5)
        qt.writel(ISPP + 0x100, 0)
        qt.writel(ISPP + 0x100, 5)
        n = starts(1000)
        check('resumed: one clock, not two (%d a second)' % n, 24 <= n <= 26,
              True)
        # paused between a start and its end: no end
        for _ in range(20):
            qt.step(2000000)
            if qt.readl(ISPP + 0x04) & 0x10000:
                break
        qt.writel(ISPP + 0x04, qt.readl(ISPP + 0x04))
        qt.writel(ISPP + 0x100, 0)
        qt.step(50000000)
        check('paused before the end: none', qt.readl(ISPP + 0x04) & 1, 0)
        qt.writel(ISPP + 0x04, qt.readl(ISPP + 0x04))
        # paused with the start not yet taken, resumed, then taken: the end
        # of the frame the pause cut is not posted
        qt.writel(ISPP + 0x100, 5)
        for _ in range(30):
            qt.step(2000000)
            if qt.readl(ISPP + 0x04) & 0x10000:
                break
        qt.writel(ISPP + 0x100, 0)
        qt.step(30000000)
        qt.writel(ISPP + 0x100, 5)
        qt.writel(ISPP + 0x04, 0x10000)
        qt.step(3000000)
        check('the cut frame\'s end is not posted after a resume',
              qt.readl(ISPP + 0x04) & 1, 0)
        # an end left untaken holds the next frame, as on the other machines
        for _ in range(30):
            qt.step(2000000)
            if qt.readl(ISPP + 0x04) & 1:
                break
        qt.writel(ISPP + 0x04, qt.readl(ISPP + 0x04) & ~1)
        check('an end left untaken holds the next start', starts_left(200), 0)
        qt.writel(ISPP + 0x04, 1)
        check('taken, the frames come again', starts(200) > 0, True)
        qt.writel(ISPP + 0x100, 0)
        qt.step(50000000)
        qt.writel(ISPP + 0x04, qt.readl(ISPP + 0x04))
        qt.write(PKG, struct.pack('<IIIIII', 0x8100003C, PKG,
                                  0x82000022, 1, 0, 0x01000025) +
                 struct.pack('<I', (35 << 16) | 63))
        qt.writel(VPU + 0x0C, 0x101)
        qt.writel(VPU + 0x0F0, PKG)
        qt.writel(VPU + 0x04, 0x01010019)
        qt.step(100000)
        check('the VPU is bit 17', qt.readl(ISPP + 0x04), 0x20000)
        qt.writel(ISPP + 0x04, 0x20000)
        check('written back, it clears', qt.readl(ISPP + 0x04), 0)
    finally:
        qt.close()
    print('fh8652: a VEU frame done in the mailbox, as before')
    qt = QTest(qemu, 'fh8652')
    VEU = 0xE7080000
    try:
        qt.writel(VEU + 0x18, 0xFFFFFFFF)
        qt.writel(VEU + 0x14, 1)
        qt.step(2000000)
        check('mailbox bit 0', qt.readl(VEU + 0x00) & 1, 1)
        check('PMU 0x1DC untouched', qt.readl(PMU + 0x1DC), 0)
    finally:
        qt.close()


def test_fh8626v200_audio_controls(qemu):
    """FH8626V200's libacw_mpi sends its audio controls (op 23: HPF, AEC
    and the AO controls; op 19: noise reduction) with the reply's minimum
    and maximum both the request's length; xbus_rpc.ko fails any other
    length with 0x804F0007 (OpenIPC/firmware#3149)."""
    print('fh8626v200: audio controls answered as long as they were asked')
    qt = QTest(qemu, 'fh8626v200')
    seq = [10]

    def rpc(cmd, args=b''):
        seq[0] += 1
        xb_send(qt, 0, seq[0], struct.pack('<II', cmd, 0) + args)
        qt.step(100000)
        r = [p for t, _, p in xb_recv(qt) if t == 0x2B]
        return r[0] if r else b''

    try:
        xb_boot_venc(qt)
        rpc(0x01000004)                                  # Init
        hpf = struct.pack('<10I', 2, 0, 1, 0, 0, 0, 0, 0, 0, 0)
        def len_ret(r):
            # a missing or short reply fails the check, not the suite
            return (len(r), struct.unpack_from('<I', r, 4)[0]
                    if len(r) >= 8 else None)

        r = rpc(0x01040017, hpf)                         # FH_AC_AI_HPF_Ctrl
        check('op 23 (HPF): 48 bytes back, ret 0', len_ret(r) == (48, 0),
              True)
        check('its arguments kept', r[8:] == hpf, True)
        r = rpc(0x01040013, struct.pack('<2I', 1, 3))    # NR, level 3
        check('op 19 (NR): 16 bytes back, ret 0', len_ret(r) == (16, 0),
              True)
        r = rpc(0x0100000F, struct.pack('<I', 31))       # AI volume
        check('a volume call stays 12 bytes', len(r), 12)
    finally:
        qt.close()


def test_ftc203_raw_audio(qemu):
    """FT-C20X's ARC (rtthread_arc_FT-C20X_v3.bin, OpenIPC/qemu-bench#427)
    keeps a 0x9000 pool at 0xBFFF5000 and hands the application its
    microphone as batches of 0x520-byte records from a raw ring at +0x4000:
    raw setup 0x01000018, raw GetFrame 0x01008001."""
    print('ftc203: FT-C20X raw microphone records')
    qt = QTest(qemu, 'ftc203')
    seq = [10]

    def rpc(cmd, args=b'', wait=100000):
        seq[0] += 1
        xb_send(qt, 0, seq[0], struct.pack('<II', cmd, 0) + args)
        qt.step(wait)
        r = [p for t, _, p in xb_recv(qt) if t == 0x2B]
        return r[0] if r else b''

    try:
        xb_boot_venc(qt)
        r = rpc(0x01000018, struct.pack('<4I', 1, 1, 2, 0))
        check('raw setup before Init refused', struct.unpack_from('<I', r, 4)[0],
              0x80130006)
        r = rpc(0x01000004)
        check('Init: the pool at 0xBFFF5000, 0x9000 of it',
              struct.unpack_from('<3I', r, 12), (0xBFFF5000, 0x9000, 0x800))
        r = rpc(0x01000005, struct.pack('<7I', 0, 16000, 16, 0, 1, 640, 50))
        check('AI 16 kHz, 640-sample periods', struct.unpack_from('<I', r, 4)[0],
              0)
        r = rpc(0x01000018, struct.pack('<4I', 1, 0, 2, 0))
        check('a mode without the enable bit refused',
              struct.unpack_from('<I', r, 4)[0], 0x80130009)
        r = rpc(0x01000018, struct.pack('<4I', 1, 1, 2, 3))
        check('selector 3 refused', struct.unpack_from('<I', r, 4)[0],
              0x80130009)
        r = rpc(0x01000018, struct.pack('<4I', 1, 1, 2, 0))
        check('raw setup, batch 2', struct.unpack_from('<I', r, 4)[0], 0)
        r = rpc(0x01008001, wait=1000000)
        check('GetFrame with AI off: none, at once',
              struct.unpack_from('<3I', r, 4), (0x80130014, 0, 0))
        rpc(0x01000006)                                  # AI on
        r = rpc(0x01000018, struct.pack('<4I', 1, 1, 2, 0))
        check('raw setup while AI runs refused',
              struct.unpack_from('<I', r, 4)[0], 0x80130007)
        r = rpc(0x01008001, wait=100000000)
        st, addr, n = struct.unpack_from('<3I', r, 4)
        check('a batch of two records', (st, addr, n), (0, 0xBFFF9000, 2))
        hdr = struct.unpack('<8I', qt.read(addr, 32))
        check('header: 160 samples, 1, no second plane',
              hdr[:4], (160, 1, 0, 0))
        pcm = struct.unpack('<160h', qt.read(addr + 0x20, 320))
        check('the tone in the samples', max(pcm) > 4000 and min(pcm) < -4000,
              True)
        pts = []
        for i in range(6):                  # across a 640-sample period
            h = struct.unpack('<8I', qt.read(addr + i * 0x520, 32))
            pts.append(h[4] | h[5] << 32)
        check('records 10 ms apart across periods (%s)' %
              [b - a for a, b in zip(pts, pts[1:])],
              all(b - a == 10000 for a, b in zip(pts, pts[1:])), True)
        r = rpc(0x01008001, wait=100000000)
        check('the next batch starts two records on',
              struct.unpack_from('<3I', r, 4), (0, 0xBFFF9000 + 2 * 0x520, 2))
        qt.step(2000000000)                              # let the ring fill
        got = []
        for _ in range(4):
            r = rpc(0x01008001)
            got.append(struct.unpack_from('<I', r, 8)[0])
        idx = [(a - 0xBFFF9000) // 0x520 for a in got]
        check('after 2 s unread, batches still in order (%s)' % idx,
              all(((b - a) % 14) == 2 for a, b in zip(idx, idx[1:])), True)
        rpc(0x01000007)                                  # AI off
        r = rpc(0x01000018, struct.pack('<4I', 1, 1, 9, 0))
        rpc(0x01000006)
        r = rpc(0x01008001, wait=100000000)
        check('a batch of nine is clamped to four',
              struct.unpack_from('<I', r, 12)[0], 4)

        # a read waiting when AI stops and starts again is not the new run's
        rpc(0x01000007)
        rpc(0x01000018, struct.pack('<4I', 1, 1, 2, 0))
        rpc(0x01000006)
        seq[0] += 1
        old = seq[0]
        xb_send(qt, 0, old, struct.pack('<II', 0x01008001, 0))
        seq[0] += 1
        xb_send(qt, 0, seq[0], struct.pack('<II', 0x01000007, 0))
        seq[0] += 1
        xb_send(qt, 0, seq[0], struct.pack('<II', 0x01000006, 0))
        qt.step(100000000)
        reps = {struct.unpack_from('<I', p, 0)[0]: p
                for t, _, p in xb_recv(qt) if t == 0x2B}
        got = [p for p in reps.values()
               if struct.unpack_from('<I', p, 0)[0] == 0x01008001]
        check('a read from before the restart gets nothing',
              str([struct.unpack_from('<3I', p, 4) for p in got]),
              str([(0x80130014, 0, 0)]))

        # 256-sample periods: 1.6 records each, carried over, none lost
        rpc(0x01000007)
        rpc(0x01000005, struct.pack('<7I', 0, 16000, 16, 0, 1, 256, 50))
        rpc(0x01000018, struct.pack('<4I', 1, 1, 2, 0))
        rpc(0x01000006)
        r = rpc(0x01008001, wait=100000000)
        st, addr, n = struct.unpack_from('<3I', r, 4)
        check('256-sample periods still give batches', (st, n), (0, 2))
        pts = []
        for i in range(2):
            h = struct.unpack('<8I', qt.read(addr + i * 0x520, 32))
            pts.append(h[4] | h[5] << 32)
        r = rpc(0x01008001, wait=100000000)
        h = struct.unpack('<8I', qt.read(struct.unpack_from('<I', r, 8)[0], 32))
        pts.append(h[4] | h[5] << 32)
        check('their records 10 ms apart (%s)' %
              [b - a for a, b in zip(pts, pts[1:])],
              all(b - a == 10000 for a, b in zip(pts, pts[1:])), True)

        # with AI off, a read is answered at once, even behind a blocked send
        rpc(0x01000007)
        rpc(0x01000005, struct.pack('<7I', 2, 16000, 16, 0, 1, 640, 50))
        rpc(0x01000008)                                  # AO on
        SRC = 0xA1200000
        qt.write(SRC, bytes(2048))
        for _ in range(4):                               # fill its 8 KiB
            seq[0] += 1
            xb_send(qt, 0, seq[0],
                    struct.pack('<IIII', 0x01008002, 0, 2048, SRC))
        seq[0] += 1
        xb_send(qt, 0, seq[0], struct.pack('<IIII', 0x01008002, 0, 2048, SRC))
        seq[0] += 1
        rd = seq[0]
        xb_send(qt, 0, rd, struct.pack('<II', 0x01008001, 0))
        qt.step(1000000)                                 # 1 ms
        order = [(struct.unpack_from('<I', p, 0)[0], struct.unpack_from('<I', p, 4)[0])
                 for t, _, p in xb_recv(qt) if t == 0x2B]
        check('the idle read answered within 1 ms',
              (0x01008001, 0x80130014) in order, True)
        check('while the fifth send still waits for room',
              [c for c, _ in order].count(0x01008002), 4)
    finally:
        qt.close()


def test_fh8626v200(qemu, tmp):
    """FH8626V200: the flash parts and the open fh8626-camera driver's ISP
    (peterheinrich-zhaw/cleanFirmwarePoC, OpenIPC/firmware#3149)."""
    print('fh8626v200: the NOR on GPIO 6, as the mask ROM leaves it')
    path = os.path.join(tmp, 'flash-v200.bin')
    make_image(path)
    img = open(path, 'rb').read()
    for extra, jedec in (('', 0x204017), (',flash-type=p25q64h', 0x856017)):
        qt = QTest(qemu, 'fh8626v200,flash-file=%s%s' % (path, extra))
        try:
            if not extra:
                check('GPIO 6 an output, high', (qt.readl(GPIO0 + 0x04),
                      qt.readl(GPIO0 + 0x00)) == (1 << 6, 1 << 6), True)
                # the open loader only writes the data bit
                qt.writel(GPIO0 + 0x00, 0)
                rx = spi_txrx(qt, [0x9F, 0, 0, 0])
                qt.writel(GPIO0 + 0x00, 1 << 6)
            else:
                spi_cs(qt, True)
                rx = spi_txrx(qt, [0x9F, 0, 0, 0])
                spi_cs(qt, False)
            check('JEDEC ID %s' % (extra[1:] or '(default, XM25QH64C)'),
                  (rx[1] << 16) | (rx[2] << 8) | rx[3], jedec)
            if extra:
                # upstream designware_spi's EEPROM read: the command
                # queued with SER 0 (here 1 ms apart, a host stall), the
                # read started by SER -- not cut short by the drain time
                qt.writel(SPI0 + 0x08, 0)
                qt.writel(SPI0 + 0x00, 0x307)
                qt.writel(SPI0 + 0x04, 3)
                qt.writel(SPI0 + 0x08, 1)
                qt.writel(SPI0 + 0x10, 0)
                qt.writel(GPIO0 + 0x00, 0)
                for b in (0x03, 0x10, 0x00, 0x10):
                    qt.writel(SPI0 + 0x60, b)
                    qt.step(1000000)
                qt.writel(SPI0 + 0x10, 1)
                got = bytes(qt.readl(SPI0 + 0x60) & 0xFF for _ in range(4))
                qt.writel(SPI0 + 0x10, 0)
                qt.writel(GPIO0 + 0x00, 1 << 6)
                check('EEPROM read, command queued with SER 0', got,
                      bytes(img[0x100010:0x100014]))
        finally:
            qt.close()
    qt = QTest(qemu, 'fh8626v200')
    try:
        check('no flash boot: GPIO 6 an input', qt.readl(GPIO0 + 0x04), 0)
        check('sensor: SC2336 (the default) at 0x30, chip ID',
              i2c_xfer(qt, 0x30, [0x31, 0x07], 2), [0xCB, 0x3A])
    finally:
        qt.close()

    print('fh8626v200: the ISP and the VPU in its window, as the open '
          'fh8626-camera driver drives them')
    ISPP = 0xE8400000
    W, H = 64, 32
    Y0, Y1 = 0xA1000000, 0xA1100000
    qt = QTest(qemu, 'fh8626v200')

    def frame_end(limit_ms=200):
        # frames until ISPF END, every cause taken as fh_cam_irq() does
        for _ in range(limit_ms):
            qt.step(1000000)
            cause = qt.readl(ISPP + 0x04)
            if cause:
                qt.writel(ISPP + 0x04, cause)
            if cause & 2:
                return True
        return False

    def mean_y(addr):
        body = qt.read(addr + W * 4, W * (H - 4))
        return sum(body) / len(body)

    def mean_vu(addr):
        c = qt.read(addr + W * H + W * 2, W * (H // 2 - 2))
        return (sum(c[1::2]) / (len(c) // 2), sum(c[0::2]) / (len(c) // 2))

    def sensor(reg, val):
        i2c_xfer(qt, 0x30, [reg >> 8, reg & 0xFF, val], 0)

    try:
        qt.cmd('irq_intercept_out /machine/isp sysbus-irq')
        sensor(0x0100, 1)                            # streaming
        for bit in (0, 1):                           # fh_cam_isp_reset()
            qt.writel(ISPP + 0x40, qt.readl(ISPP + 0x40) | 1 << bit)
            check('core reset bit %d reads done at +0x44' % bit,
                  qt.readl(ISPP + 0x44) >> bit & 1, 1)
        # channel 0, W x H, 1:1 (fh_cam_isp_start())
        qt.writel(ISPP + 0xF04, (W - 1) << 16 | (W - 1))
        qt.writel(ISPP + 0xF0C, (H // 2 - 1) << 16 | (H - 1))
        for i in range(4):
            qt.writel(ISPP + 0xF2C + 4 * i, 1 << 20)
        qt.writel(ISPP + 0xF08, W - 1)
        qt.writel(ISPP + 0xF10, H - 1)
        qt.writel(ISPP + 0x1358, W << 16 | W)
        qt.writel(ISPP + 0x1350, Y0)
        qt.writel(ISPP + 0x1354, Y0 + W * H)
        qt.writel(ISPP + 0x30, 0x0086DF83 | 1 << 20)
        qt.write(Y0, bytes(W * H * 3 // 2))
        qt.writel(ISPP + 0x100, 4)
        qt.writel(ISPP + 0x34, 5)
        qt.writel(ISPP + 0x100, 5)
        check('ISPF END not enabled: no bit 1', frame_end(150), False)
        check('the frames are written all the same',
              qt.read(Y0 + W * 4, 16) != bytes(16), True)
        qt.writel(ISPP + 0x04, 0xFFFFFFFF)
        qt.writel(ISPP + 0x08, 2)
        qt.step(1000)
        check('+0x08 reads nothing', qt.readl(ISPP + 0x08), 0)
        check('enabled: ISPF END is bit 1', frame_end(), True)
        top = qt.read(Y0, W)
        check('the frame number along the top', set(top) <= {16, 235}, True)
        check('the scene below it', 16 < mean_y(Y0) < 235, True)
        # a buffer switched during a frame: that frame keeps the address
        # latched at its start, the next one takes the new
        qt.write(Y1, bytes(W * H * 3 // 2))
        qt.write(Y0 + W * 4, b'\x01' * 16)
        for _ in range(200):
            qt.step(1000000)
            cause = qt.readl(ISPP + 0x04)
            qt.writel(ISPP + 0x04, cause)
            if cause & 0x10000:
                break
        qt.writel(ISPP + 0x1350, Y1)
        qt.writel(ISPP + 0x1354, Y1 + W * H)
        frame_end()
        check('the frame under way still went to the old buffer',
              qt.read(Y0 + W * 4, 16) != b'\x01' * 16 and
              qt.read(Y1 + W * 4, 16) == bytes(16), True)
        frame_end()
        check('the next one to the new', mean_y(Y1) > 16, True)
        # the sensor's exposure lights the frame (rows in half rows
        # 0x3E00-02, latched at a frame start), and the white balance
        lum = []
        for rows in (40, 160):
            raw = 2 * rows
            sensor(0x3E00, raw >> 12 & 0xF)
            sensor(0x3E01, raw >> 4 & 0xFF)
            sensor(0x3E02, (raw & 0xF) << 4)
            for _ in range(3):
                frame_end()
            lum.append(mean_y(Y1))
        check('4x the exposure: brighter (%.0f -> %.0f)' % tuple(lum),
              lum[1] > lum[0] + 10, True)
        vu = []
        for r in (0x200, 0x400):
            qt.writel(ISPP + 0x28, 2 << 3 | 2 << 1)     # BGGR
            qt.writel(ISPP + 0x570, 0x200 << 16 | 0x200)
            qt.writel(ISPP + 0x574, r << 16 | 0x200)
            for _ in range(2):
                frame_end()
            vu.append(mean_vu(Y1)[0])
        check('red gain 2x: Cr up (%.0f -> %.0f)' % tuple(vu),
              vu[1] > vu[0] + 5, True)
        # a buffer outside RAM is the guest's error: GPIO1's registers
        # keep what they had
        qt.writel(ISPP + 0x1350, 0xF4000000)
        qt.writel(ISPP + 0x1354, 0xF4000000 + W * H)
        for _ in range(2):
            frame_end()
        check('no frame into device registers', qt.readl(0xF4000000), 0)
        # RAM in DDR's first 4 MiB is RAM here: FT-C203's loop window is
        # not this die's under the open driver
        LOW = 0xA0100000
        qt.write(LOW, bytes(W * H * 3 // 2))
        qt.writel(ISPP + 0x1350, LOW)
        qt.writel(ISPP + 0x1354, LOW + W * H)
        for _ in range(2):
            frame_end()
        check('a buffer in DDR\'s first 4 MiB is written',
              qt.read(LOW + W * 4, 16) != bytes(16), True)
        # channel 2, the stock application's RGB888 plane for its person
        # detector (isp.ko VOMODE 5): an address at 0x1368, the line
        # stride in 0x136C [31:16], 32-bit pixels, no chroma
        RGB, RS = 0xA1200000, W * 4 + 64
        C2 = ISPP + 0xF00 + 2 * 0x38
        qt.writel(C2 + 0x04, (W - 1) << 16 | (W - 1))
        qt.writel(C2 + 0x0C, (H // 2 - 1) << 16 | (H - 1))
        for i in range(4):
            qt.writel(C2 + 0x2C + 4 * i, 1 << 20)
        qt.writel(C2 + 0x08, W - 1)
        qt.writel(C2 + 0x10, H - 1)
        qt.write(RGB, bytes(RS * H))
        qt.writel(ISPP + 0x1368, RGB)
        qt.writel(ISPP + 0x136C, RS << 16)
        qt.writel(ISPP + 0x30, qt.readl(ISPP + 0x30) | 1 << 22)
        for _ in range(2):
            frame_end()
        row = qt.read(RGB + 8 * RS, RS)
        check('channel 2: 32-bit pixels, the fourth byte 0xFF',
              row[3:W * 4:4] == b'\xff' * W, True)
        check('the scene in them', any(row[i] for i in range(0, W * 4, 4)),
              True)
        check('the line\'s padding left alone', row[W * 4:] == bytes(64),
              True)
        qt.writel(ISPP + 0x30, qt.readl(ISPP + 0x30) & ~(1 << 22))
        qt.writel(ISPP + 0x08, 0)                    # fh_cam_isp_stop()
        qt.writel(ISPP + 0x100, 0)
        qt.writel(ISPP + 0x34, 4)
        qt.step(100000000)
        qt.writel(ISPP + 0x04, 0xFFFFFFFF)
        check('stopped: SPI 7 down', qt.irq, 0)
    finally:
        qt.close()


def test_ftc203_window(qemu):
    """FT-C203's isp.ko drives the VPU in the ISP's window too (#427): its
    1920x1080 channel 0 points at the loop buffer's window (Y 0xA0000000,
    CbCr 0xA01FE000), whose DDR is the kernel's, and its 640x360 channel 1
    at a DDR buffer through the second block (0xF38) and buffers (0x135C /
    0x1360 / 0x1364), enabled by ISPP+0x30 bit 21.  A frame ends with the
    VPU's done (cause bit 17), and a frame into the window is the loop
    block's: its rows written (+0x14 bit 8, +0xC4) on SPI 15, which is what
    hands it to the encoder."""
    print('ftc203: the VPU in the ISP window, channel 1 to DDR, channel 0 to '
          'the loop block, the CPU\'s DDR there left alone')
    ISPP, LOOPVEU, LOOPJPG = 0xE8400000, 0xE7400000, 0xE8700000
    W, H = 64, 32
    Y1, LOOP = 0xA1000000, 0xA0000000
    qt = QTest(qemu, 'ftc203')
    try:
        qt.cmd('irq_intercept_out /machine/vpu loop-irq')
        i2c_xfer(qt, 0x30, [0x01, 0x00, 1], 0)          # streaming
        blk = 0xF00 + 0x38                              # channel 1
        qt.writel(ISPP + blk + 0x04, (W - 1) << 16 | (W - 1))
        qt.writel(ISPP + blk + 0x0C, (H // 2 - 1) << 16 | (H - 1))
        for i in range(4):
            qt.writel(ISPP + blk + 0x2C + 4 * i, 1 << 20)
        qt.writel(ISPP + blk + 0x08, W - 1)
        qt.writel(ISPP + blk + 0x10, H - 1)
        qt.writel(ISPP + 0x1364, W << 16 | W)
        qt.writel(ISPP + 0x135C, Y1)
        qt.writel(ISPP + 0x1360, Y1 + W * H)
        # channel 0 at the loop window, sized as FT-C203's main stream
        qt.writel(ISPP + 0xF04, 0x077F077F)
        qt.writel(ISPP + 0xF0C, 0x021B0437)
        qt.writel(ISPP + 0xF08, W - 1)
        qt.writel(ISPP + 0xF10, H - 1)
        qt.writel(ISPP + 0x1358, 0x07800780)
        qt.writel(ISPP + 0x1350, LOOP)
        qt.writel(ISPP + 0x1354, LOOP + 0x1FE000)
        # its loop block, as vpu_loopbuf_init_cfg() leaves it: the window's
        # luma size (h - 1 in 27:16) and the block on (+0x18 bit 31)
        qt.writel(LOOPVEU + 0x04, (H - 1) << 16 | (W - 1))
        qt.writel(LOOPVEU + 0x18, 0xC00006A0)
        qt.writel(LOOPVEU + 0x28, LOOP)
        qt.writel(LOOPVEU + 0x2C, LOOP + 0x1FE000)
        qt.writel(LOOPVEU + 0x38, 0x1FE000)             # the window's sizes
        qt.writel(LOOPVEU + 0x3C, 0xFF000)
        qt.writel(LOOPVEU + 0x60, H)                    # all its rows
        # the JPEG's block on too, but for another window
        qt.writel(LOOPJPG + 0x04, (H - 1) << 16 | (W - 1))
        qt.writel(LOOPJPG + 0x18, 0xC00006A0)
        qt.writel(LOOPJPG + 0x28, LOOP + 0x300000)
        qt.writel(LOOPJPG + 0x2C, LOOP + 0x310000)
        qt.writel(LOOPJPG + 0x38, 0x10000)
        qt.writel(LOOPJPG + 0x3C, 0x8000)
        STAT = 0xA1200000
        qt.write(STAT, bytes(0x4000))
        qt.writel(ISPP + 0x4EC, STAT)                   # ispp_set_stat_addr()
        mark = b'kernel!!' * 8
        qt.write(LOOP, mark)
        qt.write(LOOP + 0x1FE000, mark)
        qt.write(Y1, bytes(W * H * 3 // 2))
        qt.writel(ISPP + 0x30, 0x0036DF83)              # FT-C203's value
        qt.writel(ISPP + 0x34, 5)
        qt.writel(ISPP + 0x100, 5)
        ends = vpu = 0
        for _ in range(300):
            qt.step(1000000)
            cause = qt.readl(ISPP + 0x04)
            if cause:
                qt.writel(ISPP + 0x04, cause)
            if cause & 1:
                ends += 1
            if cause & 0x20000:
                vpu += 1
            if ends >= 2:
                break
        check('two frames ended', ends >= 2, True)
        check('the VPU\'s done with each (cause bit 17)', vpu >= 2, True)
        st = qt.readl(LOOPVEU + 0x14)
        check('the loop block: its rows written (+0x14 bit 8)', st & 0x100,
              0x100)
        check('+0xC4 the rows', qt.readl(LOOPVEU + 0xC4), H)
        check('its line (SPI 15) up', qt.irq, 1)
        qt.writel(LOOPVEU + 0x14, st)                   # as the driver does
        check('written back: cleared', qt.readl(LOOPVEU + 0x14) & 0xFF00, 0)
        check('and down', qt.irq, 0)
        check('the JPEG\'s block, on for another window, says nothing',
              qt.readl(LOOPJPG + 0x14), 0)
        glb = struct.unpack('<4096I', qt.read(STAT, 0x4000))
        check('global statistics at ISPP+0x4EC: 256 windows of each Bayer '
              'site, a count of 256 each',
              all(glb[i] == 256 for i in range(1, 4096, 4)), True)
        check('sums lit (the vendor AE sees the scene)',
              all(glb[i] == glb[i + 1] * glb[i + 2] and glb[i + 2] > 0
                  for i in range(0, 4096, 4)), True)
        check('of 10-bit samples', max(glb[2::4]) <= 1023, True)
        check('the two greens in the middle planes (RGGB)',
              glb[1024:2048] == glb[2048:3072] and
              glb[:1024] != glb[1024:2048], True)
        check('channel 1 painted in DDR', qt.read(Y1 + W * 4, 16) != bytes(16),
              True)
        check('the loop window\'s DDR untouched',
              (qt.read(LOOP, 64), qt.read(LOOP + 0x1FE000, 64)) == (mark, mark),
              True)

        def frames(n):
            ends = 0
            for _ in range(300):
                qt.step(1000000)
                cause = qt.readl(ISPP + 0x04)
                if cause:
                    qt.writel(ISPP + 0x04, cause)
                ends += cause & 1
                if ends >= n:
                    break

        # a threshold past the window's rows: written, not yet enough
        qt.writel(LOOPVEU + 0x60, H + 1)
        frames(2)
        check('rows short of +0x60: counted, no interrupt',
              (qt.readl(LOOPVEU + 0xC4), qt.readl(LOOPVEU + 0x14) & 0x100),
              (H, 0))
        # a CbCr plane that is not RAM: nothing written, nothing handed over
        qt.writel(LOOPVEU + 0x60, H)
        qt.writel(ISPP + 0x1354, 0x08000000)
        frames(2)
        check('a plane the VPU cannot write: no interrupt',
              qt.readl(LOOPVEU + 0x14) & 0x100, 0)
        # the block off: its window is the DDR again, as the CPU sees it
        qt.writel(ISPP + 0x1354, LOOP + 0x1FE000)
        qt.writel(LOOPVEU + 0x18, 0)
        qt.writel(LOOPJPG + 0x18, 0)
        frames(2)
        check('blocks off: the channel lands in the DDR at its address',
              qt.read(LOOP, 64) != mark, True)
        # a window larger than the twin models: not mapped, nothing painted
        # into it, nothing handed over, the CPU's DDR left alone
        qt.write(LOOP, mark)
        qt.writel(LOOPVEU + 0x38, 0x900000)
        qt.writel(LOOPVEU + 0x18, 0xC00006A0)
        frames(2)
        check('a window past what is modelled: DDR untouched, no interrupt',
              (qt.read(LOOP, 64) == mark, qt.readl(LOOPVEU + 0x14) & 0x100),
              (True, 0))
    finally:
        qt.close()


class Bits:
    """An RBSP bit writer for the parameter sets the tests write."""
    def __init__(self):
        self.v, self.n = 0, 0

    def u(self, v, n):
        self.v, self.n = self.v << n | v, self.n + n

    def ue(self, v):
        v += 1
        self.u(v, 2 * v.bit_length() - 1)

    def se(self, v):
        self.ue(2 * v - 1 if v > 0 else -2 * v)

    def rbsp(self):
        self.u(1, 1)
        self.u(0, -self.n % 8)
        return self.v.to_bytes(self.n // 8, 'big')


def test_veu_scaling_lists(qemu, where='sps', soc='fh8852v200'):
    """The parameter sets FT-C203's enc.ko writes (OpenIPC/qemu-bench#427)
    are High profile with seq_scaling_matrix_present_flag and every list
    absent: the default matrices of fall-back rule A, which a decoder
    dequantises with (6 for an intra DC, not 16).  The VEU codes to them:
    a flat picture decodes at its own level, an intra one and a P one.
    where='pps': the lists in the PPS alone, all absent -- rule A again,
    as no SPS lists are there to fall back to.  On FT-C203's die the job
    also says what the NAL is (F+0x2F4), for the driver to write its start
    code and header from."""
    print('fh-v200-veu: H.264 with the default scaling lists (%s, %s)' %
          (where, soc))
    ffmpeg = shutil.which('ffmpeg')
    if not ffmpeg:
        print('  SKIP: no ffmpeg')
        return
    VEU, F, NALT = 0xE7080000, 0xE70C7500, 0xE70C7B00
    W, H, BASE = 64, 32, 0xA1000000
    Y, C, STRM, KEY = BASE, BASE + 0x10000, BASE + 0x20000, BASE + 0x40000
    sps = Bits()
    sps.u(100, 8)                           # High
    sps.u(0, 8)
    sps.u(40, 8)
    sps.ue(0)
    sps.ue(1)                               # 4:2:0
    sps.ue(0)
    sps.ue(0)
    sps.u(0, 1)
    sps.u(where == 'sps', 1)                # seq_scaling_matrix_present
    if where == 'sps':
        sps.u(0, 8)                         # ... every list absent
    sps.ue(0)                               # log2_max_frame_num - 4
    sps.ue(0)                               # POC type 0
    sps.ue(0)
    sps.ue(1)                               # one reference
    sps.u(0, 1)
    sps.ue(W // 16 - 1)
    sps.ue(H // 16 - 1)
    sps.u(1, 1)                             # frame_mbs_only
    sps.u(1, 1)                             # direct_8x8_inference
    sps.u(0, 1)
    sps.u(0, 1)
    pps = Bits()
    pps.ue(0)
    pps.ue(0)
    pps.u(1, 1)                             # CABAC
    pps.u(0, 1)
    pps.ue(0)
    pps.ue(0)
    pps.ue(0)
    pps.u(0, 3)
    pps.se(0)
    pps.se(0)
    pps.se(0)
    pps.u(1, 1)                             # deblocking control
    pps.u(0, 2)
    if where == 'pps':
        pps.u(0, 1)                         # transform_8x8_mode
        pps.u(1, 1)                         # pic_scaling_matrix_present
        pps.u(0, 6)                         # ... every list absent
        pps.se(0)                           # second_chroma_qp_index_offset
    hdr = b'\0\0\0\1\x67' + sps.rbsp() + b'\0\0\0\1\x68' + pps.rbsp()
    hdr += bytes(-len(hdr) % 16)
    ft = soc != 'fh8852v200'
    qt = QTest(qemu, soc)
    tmp = tempfile.mkdtemp()
    try:
        qt.writel(VEU + 0x18, 0xFFFFFFFF)
        qt.writel(VEU + 0x30, 0x10)
        qt.writel(VEU + 0x30, 0)
        qt.step(200000)
        qt.writel(VEU + 0x00, 0xFFFFFFFF)
        stream = hdr
        for idr, level in ((True, 100), (False, 140)):
            qt.write(Y, bytes([level]) * (W * H))
            qt.write(C, bytes([128]) * (W * H // 2))
            qt.write(STRM, hdr)
            job = bytearray(0x3C0)
            struct.pack_into('<HH', job, 0x40, W - 1, H - 1)
            job[0x50] = 0x22 if idr else 0x02   # H.264, IDR / P
            job[0x51] = 26
            struct.pack_into('<III', job, 0x170, BASE >> 10, 0,
                             (C - BASE) >> 10)
            struct.pack_into('<I', job, 0x1D0, (KEY - BASE) >> 10)
            struct.pack_into('<H', job, 0x1E8, W // 16)
            struct.pack_into('<II', job, 0x250, len(hdr) // 16, 0x800)
            struct.pack_into('<I', job, 0x360, (STRM - BASE) >> 10)
            qt.write(F, bytes(job))
            qt.writel(VEU + 0x14, 1)
            qt.step(20000000)
            done = qt.readl(VEU + 0x00) & 1
            qt.writel(VEU + 0x00, 0xFFFFFFFF)
            check('%s: done, no overflow' % ('IDR' if idr else 'P'),
                  (done, qt.readl(F + 0x264)), (0 if ft else 1, 0))
            off, size = struct.unpack('<II', qt.read(NALT, 8))
            nh = qt.read(BASE + off, 5)[4]
            check('F+0x2F4: %s' % ('the NAL\'s type and nal_ref_idc' if ft
                                   else 'left alone'), qt.readl(F + 0x2F4),
                  (nh & 0x1F) | (nh >> 5 & 3) << 8 if ft else 0)
            check('an IDR or a P slice', nh & 0x1F, 5 if idr else 1)
            stream += qt.read(BASE + off, size)
        path = os.path.join(tmp, 'veu.h264')
        with open(path, 'wb') as f:
            f.write(stream)
        r = subprocess.run([ffmpeg, '-v', 'error', '-f', 'h264', '-i', path,
                            '-f', 'rawvideo', '-pix_fmt', 'gray', '-'],
                           capture_output=True)
        pics = [r.stdout[i:i + W * H] for i in range(0, len(r.stdout), W * H)]
        means = [round(sum(p) / len(p)) for p in pics]
        check('decodes cleanly, two pictures',
              not r.stderr and len(pics) == 2, True)
        check('at their own levels (100, 140)',
              all(abs(m - v) <= 3 for m, v in zip(means, (100, 140))), True)
    finally:
        qt.close()
        shutil.rmtree(tmp, ignore_errors=True)


def test_sd_late_cmd_done(qemu):
    """A command completes after the CMD write, in the silicon's order: the
    response (CD) first, the data (DTO) after it.  The Wyze Window Cam's
    ft_mci (FH865x, #427) issues ACMD51 with only the data events unmasked
    (INTMASK 0xA088), unmasks CD once the command is started and waits for
    it, and its data interrupt clears RINTSTS whole: CD and DTO raised
    inside the write -- or together -- had the data interrupt clear CD
    first, and the card init timed out."""
    print('fh8652: SD completion after the response')
    tmp = tempfile.mkdtemp()
    img = os.path.join(tmp, 'sd.img')
    with open(img, 'wb') as f:
        f.truncate(8 << 20)
    qt = QTest(qemu, 'fh8652',
               ('-drive', 'if=sd,index=0,format=raw,file=' + img))
    M, R, US = SDC0, 1 << 6, 1000
    try:
        def cmd(idx, arg=0, flags=R):
            qt.writel(M + 0x44, 0xFFFFFFFF)
            qt.writel(M + 0x28, arg)
            qt.writel(M + 0x2C, 1 << 31 | flags | idx)
            qt.step(100 * US)
            return qt.readl(M + 0x30)

        qt.writel(M + 0x04, 1)                      # PWREN
        cmd(0, 0, 0)
        cmd(8, 0x1AA)
        for _ in range(10):
            cmd(55)
            if cmd(41, 0x40FF8000) & 1 << 31:
                break
        cmd(2, 0, R | 1 << 7)
        rca = cmd(3) & 0xFFFF0000
        cmd(7, rca)
        buf, desc = 0xA1000000, 0xA1100000
        qt.write(buf, bytes(8))
        qt.write(desc, struct.pack('<4I', 1 << 31 | 1 << 2 | 1 << 3,
                                   8, buf, 0))  # OWN, LD, FS
        qt.writel(M + 0x00, 1 << 25 | 1 << 4)       # CTRL: IDMAC, INT_EN
        qt.writel(M + 0x80, 1 << 7 | 1 << 1)        # BMOD: DE, FB
        qt.writel(M + 0x88, desc)
        qt.writel(M + 0x1C, 8)                      # BLKSIZ
        qt.writel(M + 0x20, 8)                      # BYTCNT
        cmd(55, rca)
        qt.writel(M + 0x44, 0xFFFFFFFF)
        qt.writel(M + 0x8C, 0xFFFFFFFF)             # IDSTS
        qt.writel(M + 0x24, 0xA088)                 # INTMASK: data only
        qt.writel(M + 0x2C, 1 << 31 | R | 1 << 9 | 51)
        at_write = qt.readl(M + 0x44)
        qt.step(25 * US)
        response = qt.readl(M + 0x44)
        idsts_response = qt.readl(M + 0x8C)
        qt.writel(M + 0x24, 0xA08C)                 # the driver: CD too
        masked = qt.readl(M + 0x40)
        qt.step(25 * US)
        data = qt.readl(M + 0x44)
        idsts_data = qt.readl(M + 0x8C)
        scr = qt.read(buf, 8)
        # an older CD the guest has not cleared yet, cleared while the
        # next command is in flight: that command's CD still comes
        qt.writel(M + 0x24, 0)
        qt.writel(M + 0x28, rca)
        qt.writel(M + 0x2C, 1 << 31 | R | 13)       # CMD13, CD still set
        qt.writel(M + 0x44, 0xFFFFFFFF)
        cleared = qt.readl(M + 0x44)
        qt.step(25 * US)
        again = qt.readl(M + 0x44)
    finally:
        qt.close()
        shutil.rmtree(tmp, ignore_errors=True)
    check('ACMD51: no CD / DTO inside the CMD write', at_write & 0xC, 0)
    check('ACMD51: the response first: CD, no DTO', response & 0xC, 0x4)
    check('ACMD51: no IDMAC done with the response', idsts_response & 0x3,
          0)
    check('ACMD51: CD unmasked after the start reaches MINTSTS',
          masked & 0x4, 0x4)
    check('ACMD51: then the data: DTO', data & 0x8, 0x8)
    check('ACMD51: and the IDMAC receive done', idsts_data & 0x2, 0x2)
    check('ACMD51: the SCR in DDR (SD spec 2.0)', scr[0] & 0xF, 2)
    check('CMD13: an older CD cleared while it runs', cleared & 0x4, 0)
    check('CMD13: its own CD still comes', again & 0x4, 0x4)


def test_fh8626(qemu, path):
    print('fh8626v100: resets, SPI0, timer clock')
    qt = QTest(qemu, 'fh8626v100,flash-file=%s' % path)
    spi0, gpio1 = 0xF0E00000, 0xF4000000
    try:
        test_sensor(qt, 'gc2053 (FH8626V100 default)', 0x37, False, 0xF0,
                    0x2053)
        check('platform ID', qt.readl(PMU), 0x18112301)
        qt.writel(PMU + 0x54, 0xFFFFEFFF)       # the SD0 reset
        check('AHB resets at 0x054 read finished', qt.readl(PMU + 0x54),
              0xFFFFFFFF)
        qt.writel(gpio1 + 0x00, 0)
        qt.writel(gpio1 + 0x04, 1 << 22)        # GPIO 54
        qt.writel(spi0 + 0x08, 0)
        qt.writel(spi0 + 0x00, 0x07)
        qt.writel(spi0 + 0x08, 1)
        for b in (0x9F, 0, 0, 0):
            qt.writel(spi0 + 0x60, b)
        rx = [qt.readl(spi0 + 0x60) for _ in range(4)]
        qt.writel(gpio1 + 0x00, 1 << 22)
        check('JEDEC ID through SPI0 at 0xF0E00000',
              (rx[1] << 16) | (rx[2] << 8) | rx[3], JEDEC)
        # tmr0_clk: PLL1 600 / 6 / (DIV5[7:0] + 1) (OpenIPC 4.19's
        # clk-fh8626v100.c) -- 10 MHz from the reset value, which the vendor
        # 3.0.8 kernel runs at without touching the divider.
        div5 = qt.readl(PMU + 0x38)
        check('DIV5[7:0] at reset', div5 & 0xFF, 9)
        check('DIV5[23:16] at reset', (div5 >> 16) & 0xFF, 0x3B)
        qt.writel(TIMER + 0x00, 10000)          # 1 ms at 10 MHz
        qt.writel(TIMER + 0x08, 0x3)
        qt.step(900000)
        check('10 MHz: not yet at 0.9 ms', qt.readl(TIMER + 0xA8) & 1, 0)
        qt.step(200000)
        check('expired by 1.1 ms', qt.readl(TIMER + 0xA8) & 1, 1)
        # The 4.19 kernel asks for its DT's 50 MHz: DIV5[7:0] = 1.
        qt.writel(TIMER + 0x08, 0)
        qt.writel(PMU + 0x38, (div5 & ~0xFF) | 1)
        qt.writel(TIMER + 0x00, 50000)          # 1 ms at 50 MHz
        qt.writel(TIMER + 0x08, 0x3)
        qt.readl(TIMER + 0x0C)
        qt.step(900000)
        check('50 MHz: not yet at 0.9 ms', qt.readl(TIMER + 0xA8) & 1, 0)
        qt.step(200000)
        check('expired by 1.1 ms', qt.readl(TIMER + 0xA8) & 1, 1)
        # Its kernel's DEBUG_LL polls LSR through a 1 MB section at
        # 0xF0720000; UART0 answers across its slot.
        check('LSR mirrored at 0xF0720014: THRE | TEMT',
              qt.readl(UART0 + 0x20014) & 0x60, 0x60)
        qt.writel(UART0 + 0x2001C, 0xA5)        # SCR through the mirror
        check('SCR written through the mirror', qt.readl(UART0 + 0x1C), 0xA5)
        check('UART2 mirrored at 0xF13FFF14', qt.readl(0xF13FFF14) & 0x60,
              0x60)
    finally:
        qt.close()


# fh-arc: an ARCompact encoder for the formats the model decodes. Every
# format was checked against binutils' ARC assembler: the echo firmware's
# own words come out of it unchanged.
ARC_LIMM = 62


def arc_b(b):
    return (b & 7) << 24 | (b >> 3) << 12


def arc_alu(op, a, b, c=None, u6=None, s12=None, f=0, major=4, limm=None,
            cc=None):
    w = major << 27 | arc_b(b) | op << 16 | f << 15
    if cc is not None:
        w |= 3 << 22 | cc | ((u6 << 6 | 0x20) if u6 is not None else c << 6)
    elif s12 is not None:
        v = s12 & 0xFFF
        w |= 2 << 22 | (v & 0x3F) << 6 | v >> 6
    elif u6 is not None:
        w |= 1 << 22 | u6 << 6 | a
    else:
        w |= c << 6 | a
    return [w] + ([limm & 0xFFFFFFFF] if limm is not None else [])


def arc_mov(b, u6=None, s12=None, limm=None, cc=None):
    if limm is not None:
        return arc_alu(0x0A, 0, b, ARC_LIMM, limm=limm)
    return arc_alu(0x0A, 0, b, u6=u6, s12=s12, cc=cc)


def arc_ld(a, b, s9=0, zz=0, x=0, aa=0):
    v = s9 & 0x1FF
    return [2 << 27 | arc_b(b) | (v & 0xFF) << 16 | (v >> 8) << 15 |
            1 << 11 | aa << 9 | zz << 7 | x << 6 | a]


def arc_st(c, b, s9=0, zz=0, aa=0):
    v = s9 & 0x1FF
    return [3 << 27 | arc_b(b) | (v & 0xFF) << 16 | (v >> 8) << 15 |
            c << 6 | 1 << 5 | aa << 3 | zz << 1]


def arc_bcc(disp, cc):
    d = disp & 0x1FFFFF
    return [((d >> 1) & 0x3FF) << 17 | ((d >> 11) & 0x3FF) << 6 | cc]


def arc_bself():
    return [1 << 16]                          # b 0


def arc_bl(disp):
    d = disp & 0x1FFFFFF
    return [1 << 27 | ((d >> 2) & 0x1FF) << 18 | 1 << 17 |
            ((d >> 11) & 0x3FF) << 6 | d >> 21]


def arc_br(b, disp, cc, c=None, u6=None):
    d = disp & 0x1FF
    w = 1 << 27 | arc_b(b) | ((d >> 1) & 0x7F) << 17 | (d >> 8) << 15 | \
        1 << 16 | cc
    return [w | ((u6 << 6 | 0x10) if u6 is not None else c << 6)]


def arc_j(limm):
    return arc_alu(0x20, 0, 0, ARC_LIMM, limm=limm)


def arc_words(words):
    """An instruction is stored as halfwords, the most significant first."""
    return b''.join(struct.pack('<HH', w >> 16, w & 0xFFFF) for w in words)


class ArcProg:
    """Words at known addresses, so branches can name their targets."""
    def __init__(self, base):
        self.base, self.words, self.fix = base, [], []

    def pc(self):
        return self.base + 4 * len(self.words)

    def add(self, words):
        self.words += words

    def branch(self, make, label):
        self.fix.append((len(self.words), make, label))
        self.words += make(0)

    def link(self, labels):
        for i, make, label in self.fix:
            disp = labels[label] - ((self.base + 4 * i) & ~3)
            self.words[i:i + len(make(0))] = make(disp)
        return arc_words(self.words)


def test_fh8626_arc(qemu):
    """FH8626V100's ARC600: booted as OpenIPC's fh8626_arc.c boots it."""
    print('fh8626v100: the ARC (fh-arc)')
    entry, data = 0xA1000000, 0xA1002000
    a, L = ArcProg(entry), {}
    a.add(arc_j(entry + 0x100))                 # vector 0: reset
    a.branch(lambda d: arc_j(0), 'x')           # 0x08: memory error
    a.branch(lambda d: arc_j(0), 'x')           # 0x10: instruction error
    a.words += [0] * ((0x100 - 4 * len(a.words)) // 4)
    a.add(arc_mov(25, limm=data))
    a.add(arc_ld(0, 25))                        # runs, counted in memory
    a.add(arc_alu(0x00, 0, 0, u6=1))
    a.add(arc_st(0, 25))
    a.add(arc_mov(1, limm=0x12345678))
    a.add(arc_mov(2, s12=-5))
    a.add(arc_alu(0x00, 3, 1, 2))                       # add
    a.add(arc_alu(0x02, 4, 1, u6=8))                    # sub
    a.add(arc_alu(0x04, 5, 1, ARC_LIMM, limm=0xFF00FF00))   # and
    a.add(arc_alu(0x05, 6, 5, u6=0x3F))                 # or
    a.add(arc_alu(0x06, 7, 1, ARC_LIMM, limm=0xFFFF))   # bic
    a.add(arc_alu(0x00, 8, 1, u6=4, major=5))           # asl
    a.add(arc_alu(0x01, 9, 1, u6=8, major=5))           # lsr
    a.add(arc_alu(0x02, 10, 2, u6=1, major=5))          # asr
    a.add(arc_alu(0x03, 11, 1, u6=4, major=5))          # ror
    for n, r in enumerate(range(3, 12)):
        a.add(arc_st(r, 25, 4 + 4 * n))
    # cmp -5, 0x12345678: unsigned higher, signed less
    a.add(arc_alu(0x0C, 0, 2, 1, f=1))
    a.add(arc_mov(12, u6=0))
    a.branch(lambda d: arc_bcc(d, 0x0D), 'hi')         # bhi
    a.add(arc_mov(12, u6=0x10))
    L['hi'] = a.pc()
    a.add(arc_mov(13, u6=1, cc=0x0B))                   # mov.lt
    a.add(arc_mov(13, u6=2, cc=0x0A))                   # mov.ge: not
    a.add(arc_st(12, 25, 40))
    a.add(arc_st(13, 25, 44))
    a.branch(lambda d: arc_bl(d), 'sub')                # bl, j [blink]
    a.add(arc_st(14, 25, 48))
    a.add(arc_mov(15, u6=7))
    a.branch(lambda d: arc_br(2, d, 2, c=1), 'lt')      # brlt r2, r1
    a.add(arc_mov(15, u6=0x30))
    L['lt'] = a.pc()
    a.add(arc_st(15, 25, 52))
    # loads and stores: sizes, sign extension, post-increment
    a.add(arc_mov(16, limm=data + 0x100))
    a.add(arc_st(1, 16))
    a.add(arc_st(2, 16, 4))
    a.add(arc_st(1, 16, 8, zz=1))                       # stb
    a.add(arc_st(1, 16, 10, zz=2))                      # sth
    a.add(arc_ld(17, 16, 4, zz=1, x=1))                 # ldb.x
    a.add(arc_ld(18, 16, 2, zz=2))                      # ldh
    a.add(arc_ld(19, 16, 4, aa=2))                      # ld.ab
    a.add(arc_st(17, 25, 56))
    a.add(arc_st(18, 25, 60))
    a.add(arc_st(19, 25, 64))
    a.add(arc_st(16, 25, 68))
    a.add(arc_alu(0x2A, 0, 20, u6=4))                   # lr IDENTITY
    a.add(arc_st(20, 25, 72))
    a.add(arc_ld(20, 16, 1, aa=3))                      # ld.as [r16, 1]
    a.add(arc_ld(21, 16, 1, zz=2, aa=3))                # ldh.as [r16, 1]
    a.add(arc_st(20, 25, 84))
    a.add(arc_st(21, 25, 88))
    # faults: the handler ('x') logs ILINK2 and the bases, goes on at r28
    a.add(arc_mov(24, limm=data + 0x80))
    a.add(arc_mov(26, limm=0x40000000))         # nothing there
    a.add(arc_mov(27, limm=data))
    a.branch(lambda d: arc_mov(28, limm=entry + d), 'f1')
    L['memerr'] = a.pc()
    a.add(arc_ld(23, 26, 4, aa=2))              # ld.ab: memory error
    L['f1'] = a.pc()
    a.branch(lambda d: arc_mov(28, limm=entry + d), 'f2')
    L['rsv'] = a.pc()
    a.add(arc_ld(23, 27, 4, zz=3, aa=1))        # ld.a, reserved size
    L['f2'] = a.pc()
    # the doorbell to the ARM, then wait for the ARM's
    a.add(arc_mov(21, limm=0xF00001F0))
    a.add(arc_mov(22, u6=1))
    a.add(arc_st(22, 21))
    a.add(arc_mov(21, limm=0xF00001E4))
    L['kick'] = a.pc()
    a.add(arc_ld(23, 21))
    a.branch(lambda d: arc_br(23, d, 0, u6=0), 'kick')  # breq r23, 0
    a.add(arc_st(23, 25, 76))
    a.branch(lambda d: arc_mov(28, limm=entry + d), 'end')
    L['bad'] = a.pc()
    a.add([0x78E078E0])                         # nop_s: 16-bit, not modelled
    L['sub'] = a.pc()
    a.add(arc_mov(14, u6=0x2A))
    a.add(arc_alu(0x20, 0, 0, 31))                      # j [blink]
    L['x'] = a.pc()
    a.add(arc_st(30, 24, 4, aa=2))              # ILINK2: where it faulted
    a.add(arc_st(26, 24, 4, aa=2))
    a.add(arc_st(27, 24, 4, aa=2))
    a.add(arc_alu(0x20, 0, 0, 28))                      # j [r28]
    L['end'] = a.pc()
    a.add(arc_bself())
    # the continuations are absolute: mov r28, limm
    for i, make, label in a.fix:
        if a.words[i] >> 27 == 4:
            a.words[i + 1] = L[label]
    a.fix = [f for f in a.fix if a.words[f[0]] >> 27 != 4]
    prog = a.link(L)
    # the error vectors' long immediates: both go to 'x'
    prog = prog[:8] + arc_words(arc_j(L['x'])) * 2 + prog[24:]

    qt = QTest(qemu, 'fh8626v100')
    try:
        qt.write(entry, prog)
        qt.write(data, bytes(0x200))

        def ror16(w):
            return (w >> 16 | w << 16) & 0xFFFFFFFF
        for i, w in enumerate((0x266B7940, entry, 0x20200F80, entry)):
            qt.writel(PMU + 0x2000 + 4 * i, ror16(w))
        qt.writel(PMU + 0x2010, 1 << 4)         # run, still in reset
        qt.step(2000000)
        check('held in reset: nothing ran', qt.readl(data), 0)
        qt.writel(PMU + 0x1C4, 1 << 18)         # released
        qt.step(2000000)
        d = [qt.readl(data + 4 * i) for i in range(21)]

        def w(v):
            return struct.pack('<%dI' % len(v), *v)
        check('ran once from the PMU boot words', d[0], 1)
        check('add, sub, and, or, bic',
              w(d[1:6]), w([0x12345673, 0x12345670, 0x12005600, 0x1200563F,
                          0x12340000]))
        check('asl, lsr, asr, ror',
              w(d[6:10]), w([0x23456780, 0x00123456, 0xFFFFFFFD, 0x81234567]))
        check('cmp then bhi taken', d[10], 0)
        check('mov.lt taken, mov.ge not', d[11], 1)
        check('bl, j [blink]', d[12], 0x2A)
        check('brlt taken', d[13], 7)
        check('ldb.x, ldh, ld.ab', w(d[14:17]),
              w([0xFFFFFFFB, 0x1234, 0x12345678]))
        check('ld.ab wrote the base back', d[17], data + 0x104)
        check('stb and sth', qt.readl(data + 0x108), 0x56780078)
        check('LR IDENTITY: ARC600', d[18], 0x22)
        # from r16 = data + 0x104, after the ld.ab
        check('ld.as, ldh.as: scaled by the size (+4, +2)',
              w([qt.readl(data + 84), qt.readl(data + 88)]),
              w([0x56780078, 0xFFFF]))
        f = [qt.readl(data + 0x80 + 4 * i) for i in range(9)]
        check('ld.ab from nothing: memory error, base kept',
              w(f[0:2]), w([L['memerr'], 0x40000000]))
        check('ld.a of a reserved size: instruction error, base kept',
              w([f[3], f[5]]), w([L['rsv'], data]))
        check('doorbell 0x1F0 bit 0', qt.readl(PMU + 0x1F0), 1)
        check('raises IRQ 32', qt.readl(INTC + 0x1C) & 1, 1)
        qt.writel(PMU + 0x1F0, 0)
        check('cleared by the ARM', qt.readl(INTC + 0x1C) & 1, 0)
        check('waits for its doorbell', d[19], 0)
        qt.writel(PMU + 0x1E4, 5)
        qt.step(1000)
        check('kicked: goes on at once', qt.readl(data + 76), 5)
        check('16-bit nop_s: instruction error, ILINK2',
              qt.readl(data + 0x80 + 24), L['bad'])
        qt.writel(PMU + 0x1C4, 0)               # reset, then again
        qt.writel(PMU + 0x1C4, 1 << 18)
        qt.step(2000000)
        check('a reset runs it again from the boot words', qt.readl(data), 2)
    finally:
        qt.close()


class VBus:
    """The ARM's side of the vendor ARC's rings, as rtvbus.ko plays it."""
    FW, RINGS, SIZE = 0xA3F00000, 0xA3E00000, 0x10000
    MAGIC = 0xA753357A

    def __init__(self, qt, size=SIZE):
        self.qt, self.size = qt, size
        self.a, self.b = self.RINGS, self.RINGS + size // 2
        self.nr = (size // 2 - 128) // 128
        self.data = b''

    def load(self):
        """An image that reads its rings' place from its last two words, and
        driver_load() and the start of init_module()"""
        qt, end = self.qt, 0x1000

        def limm(v):
            return struct.pack('<HH', v >> 16, v & 0xFFFF)
        img = bytearray(end)
        at = 0x7F0
        img[at:at + 8] = b'\x00\x16\x02\x70' + limm(self.FW + end - 4)
        img[at + 8:at + 16] = b'\x00\x16\x01\x70' + limm(self.FW + end - 8)
        img[end - 8:] = struct.pack('<II', self.RINGS, self.size)
        qt.write(self.FW, bytes(img))
        qt.write(self.a, b'\xEE' * self.size)       # what DDR held before
        qt.writel(self.a + 124, 0)
        qt.writel(self.b + 124, 0)
        ror = (self.FW >> 16 | self.FW << 16) & 0xFFFFFFFF
        qt.writel(PMU + 0x1C4, 0xFFBFFFFF)
        for i, w in enumerate((0x7940266B, ror, 0x0F802020, ror)):
            qt.writel(PMU + 0x2000 + 4 * i, w)
        qt.writel(PMU + 0x1C4, 0xFFFFFFFF)
        qt.writel(PMU + 0x2010, 0x10)

    def post(self, chan, data, ring=True):
        qt = self.qt
        while data:
            part, data = data[:1020], data[1020:]
            put = qt.readl(self.b)
            pkt = struct.pack('<BBH', chan, 0, len(part)) + part
            room = (self.nr - put) * 128
            qt.write(self.b + 128 + put * 128, pkt[:room])
            if pkt[room:]:
                qt.write(self.b + 128, pkt[room:])
            put += (len(part) + 4 + 127) // 128
            qt.writel(self.b, put % self.nr)
        if ring:
            qt.writel(PMU + 0x1E4, 1)

    def get(self):
        """The next packet: (channel, data), or None"""
        qt = self.qt
        get, put = qt.readl(self.b + 4), qt.readl(self.a)
        if get == put:
            return None
        head = qt.readl(self.a + 128 + get * 128)
        n = head >> 16
        room = (self.nr - get) * 128 - 4
        data = qt.read(self.a + 132 + get * 128, min(n, room))
        if n > room:
            data += qt.read(self.a + 128, n - room)
        qt.writel(self.b + 4, (get + (n + 131) // 128) % self.nr)
        return head & 0xFF, data

    def open(self, name):
        self.post(0, b'\x00' + name + b'\0')
        self.qt.step(1000000)
        self.qt.writel(PMU + 0x1F0, 0)
        r = self.get()
        if r and r[1][:1] == b'\x02':
            self.post(0, b'\x03' + r[1])
        return r

    def msg(self, code, cookie, data=b''):
        return (struct.pack('<III', code, cookie, len(data)) + data +
                bytes(-len(data) % 4) + struct.pack('<I', self.MAGIC))


def check_vbus_detector(qt, v):
    """libvbus's image buffer and person detector calls, on channel 5"""
    def usr(cmd, *a):
        v.post(5, v.msg(4, 0x55, struct.pack('<I%dI' % len(a), cmd, *a)))
        qt.step(1000000)
        got = b''
        while True:
            p = v.get()
            if not p:
                break
            got += p[1]
        qt.writel(PMU + 0x1F0, 0)
        return struct.unpack('<i%dI' % (len(got) // 4 - 1), got)

    pic, model, w, h = 0xA1000000, 0xA1100000, 640, 368
    qt.write(pic, bytes([200]) * (w * h))
    qt.write(pic, bytes([40]) * (w * h // 2))
    ids = 86185422, 86185770
    for i, n in enumerate(ids):
        qt.write(model + i * 0x1000, bytes(16) + struct.pack('<I', n) +
                 bytes(108))
    ret, _, n, _, _, im, _ = usr(0x453, w, h, 0)
    check('image buffer: arguments back, a handle in them',
          (ret, n, im != 0), (0, 12, True))
    check('its picture', usr(0x455, im, pic, 9)[5], 0)
    part = usr(0x450, im, 0, 0, w, h, *[0] * 7)[3:15]
    check('all of it', part[5:], (im, pic, 0, 0, w, h, 0))
    check('a part past the edge is cut', usr(0x450, im, 600, 100, 100, 100,
                                             *[0] * 7)[8:15],
          (im, pic + 100 * w + 600, 600, 100, 40, 100, 0))
    mk = usr(0x190, w, h, 2, model, model + 0x1000, 0, 0, 0, 128, 128, 0, 0,
             0, *[0] * 13)[3:29]
    hd = mk[24]
    check('detector: both models taken, a handle', (mk[3:8], hd != 0),
          ((0, 0, 0, 0, 0), True))
    bad = usr(0x190, w, h, 1, ISP, 0, 0, 0, 0, 128, 0, 0, 0, 0,
              *[0] * 13)[3:29]
    check('a model outside RAM: its error, no handle',
          (bad[3] != 0, bad[24]), (True, 0))

    def detect(sub):
        rec = [0] * 26
        r = usr(0x194, hd, im, sub, 0, 0, w, h, 2, ids[0], *rec[1:],
                ids[1], *rec[1:])[3:63]
        return r[3], r[9], r[10:13], r[9 + 26]
    check('nobody there', detect(pic), (0, 0, (0, 0, 0), 0))
    usr(0x191, hd, 0)
    check('a destroyed detector: an error', detect(pic)[0], 0xFFFFFE6E)
    n = 3
    boxes = [100, 100, 50, 100, 70, 105, 100, 50, 100, 90,
             400, 10, 50, 100, 60]
    r = usr(0x19A, n, *boxes, *[0] * 42)[3:]
    check('two overlapping boxes and one apart: two left', (r[0], r[16],
          r[17:27]), (0, 2, tuple(boxes[5:10] + boxes[10:15])))


def check_vbus_audio(qt, v, wav):
    """vbus_ac.ko's ioctls, reads and writes, on channel 3"""
    def answers():
        got = []
        while True:
            p = v.get()
            if not p:
                break
            got.append(p[1])
        qt.writel(PMU + 0x1F0, 0)
        return got

    def ctl(cmd, *a, ms=1):
        v.post(3, v.msg(4, 0x66, struct.pack('<I%dI' % len(a), cmd, *a)))
        qt.step(ms * 1000000)
        return [struct.unpack('<i%dI' % (len(p) // 4 - 1), p)
                for p in answers()]

    buf, out = 0xA1200000, 0xA1210000
    cfg = (0, 60, 8000, 16, 1, 2560, 320, 0)
    check('audio: no settings before the open', ctl(0, *cfg)[0][0], -12)
    v.post(3, v.msg(0, 1))
    qt.step(1000000)
    check('opened', answers(), [v.msg(0, 1)])
    check('no start before the settings', ctl(5)[0][0], -22)
    check('microphone off: a frame of 0 bytes at once',
          ctl(23, 0x2000, buf, 9, 9)[0][:5], (0, 0x66, 16, 0, buf))
    check('settings taken', ctl(0, *cfg)[0][:11], (0, 0x66, 32) + cfg)
    check('microphone on', ctl(5)[0][0], 0)
    check('settings refused while it runs', ctl(0, *cfg)[0][0], -22)
    check('no frame for the first 40 ms', ctl(23, 0x2000, buf, 0, 0, ms=30),
          [])
    qt.step(10000000)
    a = [struct.unpack('<iIIIIQ', p[:28]) for p in answers()]
    qt.step(40000000)
    v.post(3, v.msg(4, 0x66, struct.pack('<IIIII', 23, 0x2000, buf, 0, 0)))
    qt.step(1000000)
    a += [struct.unpack('<iIIIIQ', p[:28]) for p in answers()]
    check('then one of 640 bytes, and another', [r[:5] for r in a],
          [(0, 0x66, 16, 640, buf)] * 2)
    check('the next is 40 ms on', a[1][5] - a[0][5], 40000)
    pcm = struct.unpack('<320h', qt.read(buf, 640))
    check('a 1 kHz tone at 8 kHz', (pcm[:3], pcm[:8] == pcm[8:16]),
          ((0, 5657, 8000), True))
    qt.step(500000000)
    v.post(3, v.msg(7, 5, struct.pack('<III', 0, 0x2000, buf)))
    qt.step(1000000)
    check('a read: the size, no data', answers(), [struct.pack(
        '<IIII', 640, 5, 0, v.MAGIC)])
    for _ in range(7):                          # 8 periods are kept
        ctl(23, 0x2000, buf, 0, 0)
    n = len(answers())
    v.post(3, v.msg(4, 7, struct.pack('<IIIII', 23, 0x2000, buf, 0, 0)))
    qt.step(1000000)
    v.post(3, v.msg(4, 8, struct.pack('<I', 7)))
    qt.step(1000000)
    got = [struct.unpack_from('<iIII', p) for p in answers()]
    check('off: a waiting call has nothing, and nobody is left waiting',
          (n, sorted(got)),
          (0, [(0, 7, 16, 0), (0, 8, 0, v.MAGIC)]))

    # the speaker: 12 periods, 8 of which fit
    want = struct.pack('<3840h', *[(i * 37) % 20000 - 10000
                                   for i in range(3840)])
    qt.write(out, want)
    ctl(1, 2, *cfg[1:])
    check('speaker on', ctl(6)[0][0], 0)
    t = 0
    v.post(3, v.msg(8, 6, struct.pack('<III', 0, 7680, out)))
    while t < 400:
        qt.step(10000000)
        t += 10
        r = answers()
        if r:
            break
    check('a write of 12 periods returns when the last is in, 160 ms',
          (r, 150 <= t <= 170), ([struct.pack('<IIII', 7680, 6, 0, v.MAGIC)],
                                 True))
    qt.step(400000000)
    with open(wav, 'rb') as f:
        f = f.read()
    check('out-wav: 8 kHz, and every sample', (struct.unpack_from(
          '<I', f, 24)[0], f[44:] == want), (8000, True))
    ctl(8)
    def wide():
        r = ctl(1, 2, 60, 16000, 16, 1, 5120, 640, 0)[0]
        return r[0], r[5], r[9]

    def users(code):
        v.post(3, v.msg(code, 1))
        qt.step(1000000)
        answers()
    check('16 kHz is made from 8: the settings say so', wide(),
          (0, 8000, 320))
    ctl(22, 1)
    check('or not, when told', wide(), (0, 16000, 640))
    users(0)
    users(1)
    check('still, while somebody has it open', wide(), (0, 16000, 640))
    users(1)
    users(0)
    check('the next first open forgets that', wide(), (0, 8000, 320))
    ctl(0, *cfg)
    ctl(5)
    users(1)
    users(0)
    check('a close stops nothing: the settings are still refused',
          ctl(0, *cfg)[0][0], -22)
    ctl(7)


def test_hd_boxes(qemu):
    """The detectors' hd-boxes: what a setter takes and what it refuses."""
    print('fh-vbus, fh-xbus: hd-boxes')
    for dev, machine in (('fh-vbus', 'fh8626v100'), ('fh-xbus', 'fh8852v200')):
        for val, ok in (('', True), ('""', True), ('0,0,1000,1000,100', True),
                        ('"1,2,3,4,5;6,7,8,9,10"', True),
                        ('1,2,3,4,101', False), ('600,0,401,10,50', False),
                        ('1,2,3,4', False), ('1,2,3,4,5x', False),
                        (';'.join(['1,2,3,4,5'] * 9), False)):
            r = subprocess.run(
                [qemu, '-M', machine, '-display', 'none', '-serial', 'null',
                 '-monitor', 'none', '-kernel', '/dev/null', '-global',
                 'driver=%s,property=hd-boxes,value=%s' % (
                     dev, val.replace(',', ',,'))],
                capture_output=True, text=True, timeout=20)
            check('%s hd-boxes=%.24s' % (dev, val),
                  'hd-boxes:' in r.stderr, not ok)


def test_fh8626_vbus(qemu, tmp):
    """FH8626V100's vendor ARC firmware: rtvbus.ko against fh-vbus."""
    print("fh8626v100: the vendor ARC's services (fh-vbus)")
    wav = os.path.join(tmp, 'vbus.wav')
    qt = QTest(qemu, 'fh8626v100', extra=['-global', 'fh-vbus.out-wav=' + wav])
    try:
        v = VBus(qt)
        v.load()
        check('not ready at once', qt.readl(v.a + 124), 0)
        qt.step(10000000)
        check('ready in both rings', (qt.readl(v.a + 124) ==
              qt.readl(v.b + 124) == 0xA4B7C9F8), True)
        check('rings cleared', [qt.readl(v.a), qt.readl(v.a + 4),
              qt.readl(v.b), qt.readl(v.b + 0x84)], [0, 0, 0, 0])
        for i, name in enumerate((b'v_score', b'v_venc', b'audio_serv',
                                  b'H264_CB', b'usr_vbus_serv'), 1):
            check('open %s' % name.decode(), v.open(name),
                  (0, b'\x02' + name + b'\0' + bytes([i])))
        check('nobody serves "nope": NAK', v.open(b'nope'),
              (0, b'\x04\x00nope\0'))
        # media_process.ko's first call on each
        v.post(1, v.msg(0, 0xC1234567))
        check('no answer inside the doorbell', v.get(), None)
        qt.step(1000000)
        check('IRQ 32', qt.readl(INTC + 0x1C) & 1, 1)
        check('the empty call answered', v.get(), (1, v.msg(0, 0xC1234567)))
        qt.writel(PMU + 0x1F0, 0)
        check('IRQ cleared by the ARM', qt.readl(INTC + 0x1C) & 1, 0)
        v.post(1, v.msg(4, 1, struct.pack('<II', 0x00304301, 7)))
        qt.step(1000000)
        check('a command not computed: -1',
              v.get()[1][:12], struct.pack('<iII', -1, 1, 4))
        # a message of three packets, both ways: a control on audio_serv,
        # whose arguments come back without the command
        big = bytes((i * 7) & 0xFF for i in range(2501))
        v.post(3, v.msg(4, 2, b'\x18\0\0\0' + big))
        qt.step(1000000)
        got = [v.get() for _ in range(3)]
        check('2501 bytes come back in packets of 1020',
              [len(p[1]) for p in got if p], [1020, 1020, 480])
        check('and whole', b''.join(p[1] for p in got) ==
              v.msg(0, 2, big), True)
        # past the end of both rings, several times
        good = 0
        for i in range(120):
            d = bytes((i + k) & 0xFF for k in range(900))
            v.post(3, v.msg(4, i, b'\x18\0\0\0' + d))
            qt.step(1000000)
            good += v.get() == (3, v.msg(0, i, d))
        check('120 calls of 8 blocks around a ring of 255', good, 120)
        # the ARM not reading: nothing lost, nothing overwritten
        d = bytes(1000)
        sent = 0
        for i in range(100):
            put, get = qt.readl(v.b), qt.readl(v.a + 4)
            if (get - put - 1) % v.nr < 8:
                break
            v.post(3, v.msg(4, 1000 + i, b'\x18\0\0\0' + d))
            sent += 1
            qt.step(1000000)
        check('31 answers a ring, 16 held by the ARC, 31 calls a ring',
              sent, 78)
        check('the ARC says it waits', qt.readl(v.a + 8), 1)
        qt.writel(v.b + 8, 1)
        qt.writel(PMU + 0x1F0, 0)
        seen = []
        while True:
            p = v.get()
            if not p:
                qt.step(3000000)
                p = v.get()
            if not p:
                break
            seen.append(struct.unpack_from('<I', p[1], 4)[0])
        check('every answer, in order', seen ==
              list(range(1000, 1000 + sent)), True)
        check('and the waiting ARM was rung', qt.readl(PMU + 0x1F0), 1)
        # a bad message is dropped, the next one is not
        v.post(5, v.msg(0, 9)[:-4] + b'\0\0\0\0')
        v.post(5, v.msg(0, 10))
        qt.step(1000000)
        check('a wrong magic is not answered', v.get(), (5, v.msg(0, 10)))
        v.post(0, b'\x01\x05')
        qt.step(1000000)
        check('close acknowledged', v.get(), (0, b'\x03\x01\x05'))
        v.post(5, v.msg(0, 11))
        qt.step(1000000)
        check('nothing on a closed channel', v.get(), None)
        check('opened again on the free number', v.open(b'usr_vbus_serv'),
              (0, b'\x02usr_vbus_serv\0\x05'))
        check_vbus_detector(qt, v)
        check_vbus_audio(qt, v, wav)
        # rmmod, insmod: the vendor's reset bit, the run bit left set
        v.load()
        qt.step(10000000)
        check('the driver loaded again: ready',
              qt.readl(v.a + 124), 0xA4B7C9F8)
        check('with every channel free', v.open(b'v_venc'),
              (0, b'\x02v_venc\0\x01'))
    finally:
        qt.close()

    # a call under way goes with the machine
    mig = os.path.join(tmp, 'vbus.mig')
    qt = QTest(qemu, 'fh8626v100', ['-qmp', 'unix:%s,server,wait=off' %
                                    os.path.join(tmp, 'vbus.qmp')])
    try:
        v = VBus(qt)
        v.load()
        qt.step(10000000)
        v.open(b'v_score')
        # a full output ring, stopped, then settings with a shorter period
        v.open(b'audio_serv')
        for m in (v.msg(0, 1),
                  v.msg(4, 1, struct.pack('<9I', 1, 2, 60, 8000, 16, 1, 2560,
                                          320, 0)),
                  v.msg(4, 1, struct.pack('<I', 6)),
                  v.msg(8, 1, struct.pack('<III', 0, 5120, 0xA1210000)),
                  v.msg(4, 1, struct.pack('<I', 8)),
                  v.msg(4, 1, struct.pack('<9I', 1, 2, 60, 8000, 16, 1, 1280,
                                          160, 0))):
            v.post(2, m)
            qt.step(1000000)
            ret = struct.unpack_from('<i', v.get()[1])[0]
        check('the settings after a stop', ret, 0)
        v.post(1, v.msg(0, 0x77))
        qmp_migrate(os.path.join(tmp, 'vbus.qmp'), mig)
    finally:
        qt.close()
    qt = QTest(qemu, 'fh8626v100', ['-incoming', 'file:' + mig])
    try:
        v = VBus(qt)
        for _ in range(100):
            if qt.readl(v.a + 124):
                break
            time.sleep(0.05)
        qt.step(50000000)           # qtest's clock starts at 0 again
        check('a call answered after migration', v.get(), (1, v.msg(0, 0x77)))
    finally:
        qt.close()


ISP = 0xE8400000
CSI = 0xF1100000


def gc1054_write(qt, page, regs):
    i2c_xfer(qt, 0x21, [0xFE, page], 0)
    for reg, val in regs:
        i2c_xfer(qt, 0x21, [reg, val], 0)


def isp_frame_words(qt, addr, n):
    return struct.unpack('<%dI' % n, qt.read(addr, 4 * n))


def test_fh8626_isp(qemu):
    """FH8626V100's CSI -> ISP -> VPU path, programmed as OpenIPC's
    fh8626-csi.c / fh8626-isp.c / fh8626-vpu.c do it, a GC1054 in front."""
    print('fh8626v100: CSI, ISP and VPU frames, statistics (fh-isp)')
    qt = QTest(qemu, 'fh8626v100,sensor=gc1054')
    buf_a, buf_b, stat = 0xA1000000, 0xA1200000, 0xA1400000
    buf_c, w2, h2 = 0xA1600000, 320, 180         # channel 2's default
    w, h = 1280, 720
    try:
        qt.write(buf_a, bytes(w * h * 3 // 2))
        qt.write(buf_b, bytes(64))
        # GC1054: VB 160 (25 frames/s), 891 rows, 1x, MIPI on (gc1054.c)
        gc1054_write(qt, 0, [(0x07, 0), (0x08, 160), (0x03, 891 >> 8),
                             (0x04, 891 & 0xFF)])
        gc1054_write(qt, 1, [(0xB6, 0), (0xB1, 1), (0xB2, 0)])
        # ISP: geometry, statistics on, RGGB, gains 1x, VPU channel 0
        qt.writel(ISP + 0x30, (h - 1) << 16 | (w - 1))
        qt.writel(ISP + 0x24, 1 << 13)
        qt.writel(ISP + 0x168, 64 << 3)
        qt.writel(ISP + 0x224, 512 | 512 << 16)
        qt.writel(ISP + 0x228, 512 | 512 << 16)
        qt.writel(ISP + 0x1D8, stat)
        qt.writel(ISP + 0x62C, w - 1)
        qt.writel(ISP + 0x634, h - 1)
        qt.writel(ISP + 0x9B4, w | w << 16)
        qt.writel(ISP + 0x9AC, buf_a)
        qt.writel(ISP + 0x9B0, buf_a + w * h)
        qt.write(buf_c, bytes(w2 * h2 * 3 // 2))
        qt.writel(ISP + 0x958, (h2 - 1) << 16 | (w2 - 1))
        qt.writel(ISP + 0x9B4 + 24, w2 | w2 << 16)
        qt.writel(ISP + 0x9AC + 24, buf_c)
        qt.writel(ISP + 0x9B0 + 24, buf_c + w2 * h2)
        # block means of channel 0 as vpu_set_stat_mean_*() sets them up
        mean_y, mean_c, cols, rows = 0xA1700000, 0xA1704000, w // 16, h // 16
        qt.writel(ISP + 0x5FC, 0)                   # 16x16 blocks
        qt.writel(ISP + 0x600, mean_y)
        qt.writel(ISP + 0x604, cols << 16)
        qt.writel(ISP + 0x608, mean_c)
        qt.writel(ISP + 0x60C, 2 * cols << 16)
        qt.writel(ISP + 0x2C, 1 << 17 | 1 << 19)    # channels 0 and 2
        qt.writel(ISP + 0x08, ~(1 << 3) & 0xFFFFFFFF)
        qt.writel(ISP + 0x18, 1)
        qt.writel(ISP + 0x68, 1)
        gc1054_write(qt, 3, [(0x10, 0x90)])
        qt.step(100000000)
        check('CSI in reset: no frames', qt.readl(ISP + 0x04), 0)
        for off in (0x08, 0x40, 0x44):             # RESETN, PHY, D-PHY
            qt.writel(CSI + off, 1)
        qt.step(1000)
        st = qt.readl(ISP + 0x04)
        check('frame start: PICTURE_START, stage 2, VPU_START', st, 7 << 13)
        check('ISP IRQ 5', qt.readl(INTC + 0x18) & (1 << 5), 1 << 5)
        qt.writel(ISP + 0x04, st)
        check('write one to clear', qt.readl(INTC + 0x18) & (1 << 5), 0)
        # the next frame's address, written at the start as the driver does
        qt.writel(ISP + 0x9AC, buf_b)
        qt.writel(ISP + 0x9B0, buf_b + w * h)
        qt.step(33000000)                       # 720 of 896 rows: 32.1 ms
        check('frame end: FRAME_END, stage 2, VPU_END, means',
              qt.readl(ISP + 0x04), 1 << 0 | 1 << 1 | 1 << 2 | 1 << 10)
        y = qt.read(buf_a, w * h)
        c = qt.read(buf_a + w * h, w * h // 2)
        check('the frame went to the address latched at its start',
              qt.read(buf_b, 64), bytes(64))
        check('Y plane: picture, limited range',
              16 < sum(y[::97]) // len(y[::97]) < 235 and min(y) >= 16, True)
        check('CbCr plane written', c[0] != 0 and c[1] != 0, True)
        want = bytes(sum(sum(y[(by * 16 + j) * w + bx * 16:][:16])
                         for j in range(16)) // 256
                     for by in range(rows) for bx in range(cols))
        check('Y means of the 16x16 blocks',
              qt.read(mean_y, cols * rows) == want, True)
        want = bytes(sum(sum(c[(by * 8 + j) * w + bx * 16 + k:][:16:2])
                         for j in range(8)) // 64
                     for by in range(rows) for bx in range(cols)
                     for k in range(2))
        check('CbCr means', qt.read(mean_c, 2 * cols * rows) == want, True)
        y2 = qt.read(buf_c, w2 * h2 * 3 // 2)
        check('channel 2, 320x180: its last row and CbCr written',
              min(y2[(h2 - 1) * w2:h2 * w2]) >= 16 and
              min(y2[w2 * h2:]) > 0, True)
        cells = isp_frame_words(qt, stat, 4 * 16)       # bank 0 (R), row 0
        g = isp_frame_words(qt, stat + 0x1000, 4)       # bank 1 (Gr)
        b = isp_frame_words(qt, stat + 0x3000, 4)       # bank 3 (B)
        check('zone cell: count per site', cells[1], (w // 16) * (h // 16) // 4)
        check('R / G at the light (0.739), %', round(100 * cells[0] / g[0]), 74)
        check('B / G at the light (0.399), %', round(100 * b[0] / g[0]), 40)
        awb = [qt.readl(ISP + 0xAE0 + 4 * i) for i in range(4)]
        check('AWB block 0: G (two sites) / R, %',
              round(100 * awb[1] / awb[0]), round(200 / 0.739))
        g0 = g[0]
        qt.writel(ISP + 0x04, 0xFFFFFFFF)
        # half the rows, written after frame 2's start event: the stats
        # published 3 events later -- frame 4's -- show it (fh8626-3ad's
        # README, measured on a GC1054 board)
        qt.step(8000000)                        # frame 2 starts
        check('40 ms frames', qt.readl(ISP + 0x04) & (1 << 13), 1 << 13)
        gc1054_write(qt, 0, [(0x03, 445 >> 8), (0x04, 445 & 0xFF)])
        qt.step(33000000)                       # frame 2 ends
        check('frame 2 at the old exposure',
              isp_frame_words(qt, stat + 0x1000, 1)[0], g0)
        check('frame 2 went to the new address',
              qt.read(buf_b, 16) != bytes(16), True)
        qt.step(40000000)                       # frame 3 ends
        check('frame 3 still at the old exposure',
              isp_frame_words(qt, stat + 0x1000, 1)[0], g0)
        qt.step(40000000)                       # frame 4 ends
        g4 = isp_frame_words(qt, stat + 0x1000, 1)[0]
        check('frame 4 at half the exposure, %', round(100 * g4 / g0), 50)
        if os.environ.get('FH_ISP_PPM'):
            with open(os.environ['FH_ISP_PPM'], 'wb') as f:
                f.write(b'P5 %d %d 255\n' % (w, h) + y)
        # with channel 0 off its frame is not written, its means are
        qt.writel(ISP + 0x2C, 1 << 19)
        qt.step(40000000)
        qt.write(buf_b, bytes(64))
        qt.write(mean_y, bytes(cols))
        qt.writel(ISP + 0x04, 0xFFFFFFFF)
        qt.step(80000000)
        check('channel 0 off: not written, its means still taken',
              (qt.read(buf_b, 64) == bytes(64), min(qt.read(mean_y, cols)) > 0,
               qt.readl(ISP + 0x04) & (1 << 10)), (True, True, 1 << 10))
        qt.writel(ISP + 0x2C, 1 << 17 | 1 << 19)
        # no means with lines too short for them
        qt.writel(ISP + 0x604, (cols - 1) << 16)
        qt.step(80000000)
        qt.writel(ISP + 0x04, 0xFFFFFFFF)
        qt.step(80000000)
        check('means with a stride too short: refused',
              qt.readl(ISP + 0x04) & (1 << 10), 0)
        # a stride past the largest frame is not written (host memory)
        qt.write(buf_c, bytes(64))
        qt.writel(ISP + 0x9B4 + 24, 0xFFFF)
        qt.step(80000000)
        check('channel 2 with a 65535-byte stride: not written',
              qt.read(buf_c, 64), bytes(64))
        qt.writel(CSI + 0x08, 0)
        qt.writel(ISP + 0x04, 0xFFFFFFFF)
        qt.step(100000000)
        check('CSI back in reset: frames stop', qt.readl(ISP + 0x04), 0)
    finally:
        qt.close()


def gc2083_write(qt, regs):
    for reg, val in regs:
        i2c_xfer(qt, 0x37, [reg >> 8, reg & 0xFF, val], 0)


def isp_wait_start(qt, limit_ns, step_ns=100000):
    """Step until PICTURE_START; the ns it took, 0 past @limit_ns."""
    t = 0
    while t < limit_ns:
        qt.step(step_ns)
        t += step_ns
        if qt.readl(ISP + 0x04) & (1 << 13):
            return t
    return 0


def test_fh8626_gc2083(qemu):
    """A GC2083 in front of FH8626V100's CSI and ISP, programmed as
    OpenIPC/linux's 4.19 gc2083.c does: its frame length and line length
    set the frame period, its column gain and pregain the exposure."""
    print('fh8626v100: GC2083 (galaxycore-sensor) frames through fh-isp')
    qt = QTest(qemu, 'fh8626v100,sensor=gc2083')
    stat, w, h = 0xA1400000, 1920, 1080
    try:
        check('chip ID at 0x03F0', i2c_xfer(qt, 0x37, [0x03, 0xF0], 2),
              [0x20, 0x83])
        check('frame length at reset: 1125', i2c_xfer(qt, 0x37, [0x0D, 0x41],
                                                       2), [0x04, 0x65])
        # the reference 1080p30 timing, 300 rows, 1x; MIPI still off
        gc2083_write(qt, [(0x0D05, 0x05), (0x0D06, 0xC9),
                          (0x0D41, 1125 >> 8), (0x0D42, 1125 & 0xFF),
                          (0x0D03, 300 >> 8), (0x0D04, 300 & 0xFF),
                          (0x00B8, 0x01), (0x00B9, 0x00),
                          (0x00B1, 0x01), (0x00B2, 0x00)])
        qt.writel(ISP + 0x30, (h - 1) << 16 | (w - 1))
        qt.writel(ISP + 0x24, 1 << 13)
        qt.writel(ISP + 0x168, 64 << 3)
        qt.writel(ISP + 0x224, 512 | 512 << 16)
        qt.writel(ISP + 0x228, 512 | 512 << 16)
        qt.writel(ISP + 0x1D8, stat)
        qt.writel(ISP + 0x08, ~(1 << 3) & 0xFFFFFFFF)
        qt.writel(ISP + 0x18, 1)
        qt.writel(ISP + 0x68, 1)
        for off in (0x08, 0x40, 0x44):             # RESETN, PHY, D-PHY
            qt.writel(CSI + off, 1)
        check('MIPI output off: no frames', isp_wait_start(qt, 100000000,
                                                           10000000), 0)
        gc2083_write(qt, [(0x023E, 0x99)])
        check('stream on: a frame starts',
              isp_wait_start(qt, 50000000) > 0, True)
        qt.writel(ISP + 0x04, 0xFFFFFFFF)
        # 1125 rows of 2 x 0x5C9 clocks at 100 MHz: 33.3225 ms
        t = isp_wait_start(qt, 50000000)
        check('30 frames/s: the next start 33.3 ms on, ms', round(t / 1e6), 33)
        qt.writel(ISP + 0x04, 0xFFFFFFFF)
        g1 = isp_frame_words(qt, stat + 0x1000, 1)[0]
        # twice the frame length and 3x (column gain 2x, pregain 1.5x),
        # written at this frame's start: the frame after it takes them
        gc2083_write(qt, [(0x0D41, 2250 >> 8), (0x0D42, 2250 & 0xFF),
                          (0x00B8, 0x02), (0x00B9, 0x00),
                          (0x00B1, 0x01), (0x00B2, 32 << 2)])
        t = isp_wait_start(qt, 50000000)
        check('the frame in progress keeps its length, ms', round(t / 1e6),
              33)
        qt.writel(ISP + 0x04, 0xFFFFFFFF)
        t = isp_wait_start(qt, 100000000)
        check('the next one takes 2250 rows (66.6 ms), ms', round(t / 1e6),
              67)
        qt.writel(ISP + 0x04, 0xFFFFFFFF)
        for _ in range(3):
            isp_wait_start(qt, 100000000)
            qt.writel(ISP + 0x04, 0xFFFFFFFF)
        qt.step(70000000)
        g3 = isp_frame_words(qt, stat + 0x1000, 1)[0]
        check('statistics at 2x column gain x 1.5x pregain, %',
              round(100 * g3 / g1), 300)
        gc2083_write(qt, [(0x023E, 0x00)])
        qt.step(70000000)
        qt.writel(ISP + 0x04, 0xFFFFFFFF)
        check('MIPI output off again: frames stop',
              isp_wait_start(qt, 100000000, 10000000), 0)
    finally:
        qt.close()


def test_fh8626_gc2083_vts_delay(qemu):
    """The opt-in vts-delay: the GC2083's frame length a frame behind the
    exposure and gain written with it (a what-if, not the chip's known
    behaviour)."""
    print('fh8626v100: GC2083 with vts-delay=1')
    qt = QTest(qemu, 'fh8626v100,sensor=gc2083',
               ['-global', 'galaxycore-sensor.vts-delay=1'])
    w, h = 1920, 1080
    try:
        gc2083_write(qt, [(0x0D05, 0x05), (0x0D06, 0xC9),
                          (0x0D41, 1125 >> 8), (0x0D42, 1125 & 0xFF)])
        qt.writel(ISP + 0x30, (h - 1) << 16 | (w - 1))
        qt.writel(ISP + 0x08, ~(1 << 3) & 0xFFFFFFFF)
        qt.writel(ISP + 0x18, 1)
        qt.writel(ISP + 0x68, 1)
        for off in (0x08, 0x40, 0x44):
            qt.writel(CSI + off, 1)
        gc2083_write(qt, [(0x023E, 0x99)])
        check('stream on: a frame starts', isp_wait_start(qt, 50000000) > 0,
              True)
        qt.writel(ISP + 0x04, 0xFFFFFFFF)
        check('1125 rows, ms', round(isp_wait_start(qt, 50000000) / 1e6), 33)
        qt.writel(ISP + 0x04, 0xFFFFFFFF)
        gc2083_write(qt, [(0x0D41, 2250 >> 8), (0x0D42, 2250 & 0xFF)])
        got = []
        for _ in range(3):
            got.append(round(isp_wait_start(qt, 100000000) / 1e6))
            qt.writel(ISP + 0x04, 0xFFFFFFFF)
        check('2250 rows a frame later than without the delay',
              got == [33, 33, 67], True)
    finally:
        qt.close()


JPEG = 0xE8300000
PAE = 0xE7000000
# Annex K luminance and chrominance quantisers, natural order, and the
# zigzag scan the driver writes them in (fh8626-jpeg.c)
JPEG_ZIGZAG = [
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5,
    12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63]
JPEG_QL = [
    16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55,
    14, 13, 16, 24, 40, 57, 69, 56, 14, 17, 22, 29, 51, 87, 80, 62,
    18, 22, 37, 56, 68, 109, 103, 77, 24, 35, 55, 64, 81, 104, 113, 92,
    49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99]


def jpeg_picture(qt, w, h, rot, src, dst, stride=None):
    """Program a picture the way fh8626_jpeg_worker() does; its SOF0 size."""
    cw, ch = (h, w) if rot & 1 else (w, h)
    q = bytes(JPEG_QL[z] for z in JPEG_ZIGZAG) * 2
    for i in range(0, 128, 4):
        qt.writel(JPEG + 0x80 + i, struct.unpack('<I', q[i:i + 4])[0])
    qt.writel(JPEG + 0x14, ch << 16 | 0x0112)
    qt.writel(JPEG + 0x1C, cw << 16)
    qt.writel(JPEG + 0x3C, src)
    stride = stride or w
    qt.writel(JPEG + 0x40, src + stride * h)
    qt.writel(JPEG + 0x58, stride << 16 | rot << 8 | 2 << 4 | 1)
    qt.writel(JPEG + 0x08, 3)
    qt.writel(JPEG + 0x34, dst)
    qt.writel(JPEG + 0x38, dst)
    qt.writel(JPEG + 0x50, 0x10000)
    qt.writel(JPEG + 0x10, 0x80000001)
    qt.step(3000000)
    n = qt.readl(JPEG + 0x0C)
    data = qt.read(dst, n)
    i = data.find(b'\xff\xc0')
    sof = data[i + 5:i + 9] if i > 0 else b''
    return n, data, sof


def test_fh8626_jpeg(qemu):
    """FH8626V100's JPEG engine as OpenIPC's fh8626-jpeg.c drives it."""
    print('fh8626v100: the JPEG encoder (fh-jpeg)')
    qt = QTest(qemu, 'fh8626v100')
    src, dst = 0xA1000000, 0xA1100000
    w, h = 64, 32
    try:
        check('HW_ID', qt.readl(JPEG), 0x00038401)
        # a horizontal ramp, grey chroma
        qt.write(src, bytes(4 * x for x in range(w)) * h +
                 bytes([128]) * (w * h // 2))
        n, data, sof = jpeg_picture(qt, w, h, 0, src, dst)
        check('done: INT_STATUS bit 0, IRQ 8',
              (qt.readl(JPEG + 0x04), qt.readl(INTC + 0x18) >> 8 & 1) ==
              (1, 1), True)
        qt.writel(JPEG + 0x04, 1)
        check('cleared', qt.readl(INTC + 0x18) >> 8 & 1, 0)
        check('a whole JFIF: SOI ... EOI', data[:2] + data[-2:],
              b'\xff\xd8\xff\xd9')
        check('SOF0 at the coded size', sof, struct.pack('>HH', h, w))
        try:
            from PIL import Image
            import io
            im = Image.open(io.BytesIO(data)).convert('L')
            row = [im.getpixel((x, 16)) for x in (2, 32, 61)]
            check('decodes, the ramp rising left to right',
                  im.size == (w, h) and row[0] < row[1] < row[2], True)
        except ImportError:
            print('  SKIP: decoding (no PIL)')
        n, data, sof = jpeg_picture(qt, w, h, 1, src, dst)
        check('rotated 90 degrees: SOF0 turned', sof,
              struct.pack('>HH', w, h))
        try:
            from PIL import Image
            import io
            im = Image.open(io.BytesIO(data)).convert('L')
            col = [im.getpixel((16, y)) for y in (2, 32, 61)]
            check('the ramp runs top to bottom', col[0] < col[1] < col[2],
                  True)
        except ImportError:
            pass
        # 40 rows, two and a half macroblocks, as jpeg.ko codes 640x360
        qt.write(src, bytes(4 * y for y in range(40) for x in range(w)) +
                 bytes([128]) * (w * 40 // 2))
        n, data, sof = jpeg_picture(qt, w, 40, 0, src, dst)
        check('a height of 40: SOF0, a whole JFIF', (sof, data[-2:]),
              (struct.pack('>HH', 40, w), b'\xff\xd9'))
        try:
            from PIL import Image
            import io
            im = Image.open(io.BytesIO(data)).convert('L')
            col = [im.getpixel((16, y)) for y in (2, 20, 38)]
            check('its last rows too', im.size == (w, 40) and
                  col[0] < col[1] < col[2] and abs(col[2] - 152) < 12, True)
        except ImportError:
            pass
        # 180 degrees from rows padded to 96 bytes with white: the padding
        # stays out of the picture
        st = 96
        qt.write(src, (bytes(4 * x for x in range(w)) + b'\xff' * (st - w))
                 * h + (bytes([128]) * w + b'\xff' * (st - w)) * (h // 2))
        n, data, sof = jpeg_picture(qt, w, h, 2, src, dst, stride=st)
        try:
            from PIL import Image
            import io
            im = Image.open(io.BytesIO(data)).convert('L')
            row = [im.getpixel((x, 16)) for x in (2, 32, 61)]
            check('180 degrees from padded rows: the ramp falling, no '
                  'padding', row[0] > row[1] > row[2] and row[0] < 250, True)
        except ImportError:
            check('180 degrees from padded rows: a whole JFIF',
                  data[:2] + data[-2:], b'\xff\xd8\xff\xd9')
    finally:
        qt.close()


def pae_bits(fields):
    """An unescaped bit string from (value, width) and ('ue', v) fields."""
    bits = ''
    for f in fields:
        if f[0] == 'ue':
            v = f[1] + 1
            bits += '0' * (v.bit_length() - 1) + format(v, 'b')
        elif f[0] == 'se':
            v = f[1]
            v = 2 * v - 1 if v > 0 else -2 * v
            v += 1
            bits += '0' * (v.bit_length() - 1) + format(v, 'b')
        else:
            bits += format(f[0], '0%db' % f[1])
    bits += '1' * (-len(bits) % 8)                  # cabac_alignment_one_bit
    return bytes(int(bits[i:i + 8], 2) for i in range(0, len(bits), 8))


def pae_picture(qt, idr, hdr, src, w, h, ring, ring_bytes, qp=30,
                at=None, win=None, run=True):
    """Program a picture the way program_frame() does; the payload."""
    bus = 0xA0000000
    p = bytearray(0x1BC)
    struct.pack_into('<HH', p, 4, w, h)
    p[0x0C] = p[0x0D] = qp
    p[0xC3] = 2 if idr else 0
    struct.pack_into('<II', p, 0x134, (src - bus) >> 10,
                     (src + w * h - bus) >> 10)
    struct.pack_into('<I', p, 0x140, 0x1234)           # the context
    struct.pack_into('<I', p, 0x14C, (ring - bus) >> 10)
    struct.pack_into('<H', p, 0x15A, ring_bytes >> 10)
    qt.write(0x10007E00, bytes(p))
    qt.writel(PAE + 0x08, 3)
    qt.writel(PAE + 0x0C, 0x3F)
    if at is not None:                  # enc.ko's setBufferReg()
        qt.writel(PAE + 0x3000 + 0xA4, at)
        qt.writel(PAE + 0x3000 + 0xA8, (win or ring_bytes - at) >> 4)
        qt.writel(PAE + 0x3000 + 0xD0, 0x100000)
    qt.writel(PAE + 0x3000 + 0xD0, 0x01011000)
    for i in range(0, len(hdr), 4):
        chunk = hdr[i:i + 4]
        qt.writel(PAE + 0x3000 + 0xB0, int.from_bytes(chunk, 'big'))
        qt.writel(PAE + 0x3000 + 0xD0, 2 * 8 * len(chunk) - 1)
    qt.writel(PAE + 0x3000 + 0xD0, 0x10000000)
    if not run:
        return None
    qt.step(11000000)
    bits = qt.readl(PAE + 0x3000 + 0x110)
    return (qt.readl(PAE + 0x08), bits,
            qt.read(ring + (16 if at is None else at), (bits + 7) // 8))


def test_fh8626_pae(qemu):
    """FH8626V100's PAE H.264 engine as OpenIPC's fh8626-pae-hw.c drives
    it; ffmpeg decodes what it makes in test-fullhan-boot.sh."""
    print('fh8626v100: the H.264 encoder (fh-pae)')
    qt = QTest(qemu, 'fh8626v100')
    src, ring = 0xA1000000, 0xA1100000
    w, h = 64, 32
    try:
        check('engine reset acknowledged',
              (qt.writel(PAE + 0x18, 1 << 16), qt.readl(PAE + 0x20))[1], 1)
        qt.write(src, bytes((x * 3 + y) & 0xFF for y in range(h)
                            for x in range(w)) + bytes([128]) * (w * h // 2))
        # first_mb 0, IDR (7), PPS 0, frame_num, idr_pic_id 0, POC, the two
        # IDR flags, slice_qp_delta (QP 30 on pic_init_qp 26)
        idr_hdr = pae_bits([('ue', 0), ('ue', 7), ('ue', 0), (0, 16),
                            ('ue', 0), (0, 16), (0, 2), ('se', 4)])
        st, bits, out = pae_picture(qt, True, idr_hdr, src, w, h, ring,
                                    64 * 1024)
        check('IDR: SLICE done, IRQ 4',
              st & 1 == 1 and qt.readl(INTC + 0x18) >> 4 & 1 == 1, True)
        check('the pushed header leads the payload',
              out[:len(idr_hdr)], idr_hdr)
        check('slice data follows it', len(out) > len(idr_hdr) + 8, True)
        check('emulation prevention: no 00 00 0x (x <= 3) left',
              any(out[i:i + 2] == b'\0\0' and out[i + 2] <= 3
                  for i in range(len(out) - 2)), False)
        idr_len = len(out)
        # the vendor's enc.ko: behind another picture in the same ring
        before = qt.read(ring, 0x5010)
        st, bits, there = pae_picture(qt, True, idr_hdr, src, w, h, ring,
                                      64 * 1024, at=0x5010)
        check('at its output window: the same picture', there == out, True)
        check('and nothing before it', qt.read(ring, 0x5010) == before, True)
        # P, frame_num 1, POC 2; the same picture: it codes much smaller
        p_hdr = pae_bits([('ue', 0), ('ue', 5), ('ue', 0), (1, 16),
                          (2, 16), (0, 2), (0, 1), ('ue', 0), ('se', 4)])
        st, bits, out = pae_picture(qt, False, p_hdr, src, w, h, ring,
                                    64 * 1024)
        check('P from the IDR\'s reconstruction: smaller', len(out) <
              idr_len // 2 and out[:len(p_hdr)] == p_hdr, True)
        # a P picture lost to a reset is not what the next one refers to
        other = src + 0x10000
        qt.write(other, bytes([16, 235] * (w * h // 2)) +
                 bytes([128]) * (w * h // 2))
        pae_picture(qt, True, idr_hdr, src, w, h, ring, 64 * 1024)
        pae_picture(qt, False, p_hdr, other, w, h, ring, 64 * 1024, run=False)
        qt.writel(PAE + 0x18, 1 << 16)
        st, bits, again = pae_picture(qt, False, p_hdr, src, w, h, ring,
                                      64 * 1024)
        check('P after a reset refers to the last picture that came out',
              again == out, True)
        # a window smaller than the slice header
        long_hdr = idr_hdr + bytes([0x55]) * (60 - len(idr_hdr))
        qt.write(ring, b'\xa5' * 256)
        st, bits, _ = pae_picture(qt, True, long_hdr, src, w, h, ring,
                                  64 * 1024, at=64, win=16)
        check('a 16-byte window and a 60-byte header: does not fit',
              (st & 1, bits > 16 * 8), (1, True))
        check('16 bytes of it there, no more',
              (qt.read(ring, 64), qt.read(ring + 64, 16),
               qt.read(ring + 80, 176)),
              (b'\xa5' * 64, long_hdr[:16], b'\xa5' * 176))
        # noise at QP 0, 256x128: far more than a 1 KiB ring
        qt.write(src, bytes((i * 7919 + (i >> 5) * 104729) & 0xFF
                            for i in range(256 * 128 * 3 // 2)))
        qt.write(ring + 1024, b'\xa5' * 64)
        st, bits, out = pae_picture(qt, True, idr_hdr, src, 256, 128, ring,
                                    1024, qp=0)
        check('a 1 KiB ring: more bits reported than it holds (-ENOSPC)',
              bits > (1024 - 16) * 8, True)
        check('and nothing written past it', qt.read(ring + 1024, 64),
              b'\xa5' * 64)
    finally:
        qt.close()


def test_fh8632(qemu):
    print('fh8632: PTS, RTC v1')
    qt = QTest(qemu, 'fh8632')
    pts = 0xE7000040
    try:
        check('platform ID', qt.readl(PMU), 0x46488302)
        check('variant FH8632 (PMU 0x054)', qt.readl(PMU + 0x54) & 0x3F, 0x37)
        a = qt.readl(pts)
        qt.step(2000000)
        b = qt.readl(pts)
        check('PTS counts microseconds', 1900 <= (b - a) & 0xFFFFFFFF <= 2100,
              True)
        check('RTC v1 set up (USER_REG)', qt.readl(RTC + 0x20), 0x55555555)
        check('sync bits read done', qt.readl(RTC + 0x18) & 3, 3)
        t = (20000 << 17) | (1 << 12) | (2 << 6) | 3
        qt.writel(RTC + 0x00, t)
        check('a written counter reads back', qt.readl(RTC + 0x00) >> 6,
              t >> 6)
    finally:
        qt.close()


def hmp(qemu, args, cmds):
    """Run QEMU with an HMP monitor on stdio; return what it printed."""
    p = subprocess.run([qemu] + args + ['-display', 'none', '-nodefaults',
                                        '-monitor', 'stdio'],
                       input='\n'.join(cmds + ['quit']) + '\n',
                       capture_output=True, text=True, timeout=60)
    return p.stdout + p.stderr


def qmp_migrate(path, to):
    s = socket.socket(socket.AF_UNIX)
    s.settimeout(30)
    s.connect(path)
    f = s.makefile('rw', buffering=1)

    def cmd(name, **a):
        f.write(json.dumps({'execute': name, 'arguments': a}) + '\n')
        while True:
            r = json.loads(f.readline())
            if 'return' in r or 'error' in r:
                return r
    f.readline()
    cmd('qmp_capabilities')
    cmd('migrate', uri='file:' + to)
    for _ in range(300):
        st = cmd('query-migrate')['return'].get('status')
        if st in ('completed', 'failed'):
            break
        time.sleep(0.05)
    s.close()
    check('state saved', st, 'completed')


# Every machine, with its PMU chip ID and the package register that tells
# the die's siblings apart.
MACHINES = (
    ('fh8852v200', 0x19112201, 0x33C, 0x00000001),
    ('fh8856v200', 0x19112201, 0x33C, 0x00100001),
    ('fh8858v200', 0x19112201, 0x33C, 0x00410001),
    ('fh8652', 0x20031601, 0x33C, 0xC),
    ('fh8656', 0x20031601, 0x33C, 0x8),
    ('fh8658', 0x20031601, 0x33C, 0x4),
    ('ftc203', 0x20102801, 0x33C, 0x00010003),
    ('fh8626v200', 0x20102801, 0x33C, 0x00020003),
    ('fh8852v201', 0x20102801, 0x33C, 0x00000003),
    ('fh8852v100', 0x17092901, 0x004, 0xC),
    ('fh8856v100', 0x17092901, 0x004, 0x7840D),
    ('fh8626v100', 0x18112301, None, None),
    ('fh8632', 0x46488302, 0x054, 0x37),
)


def test_all_machines(qemu):
    print('every machine comes up')
    for m, chip, preg, pval in MACHINES:
        qt = QTest(qemu, m)
        try:
            check('%s: chip ID' % m, qt.readl(PMU), chip)
            if preg is not None:
                check('%s: package register 0x%03x' % (m, preg),
                      qt.readl(PMU + preg) & 0xFFFFFF, pval)
            check('%s: NOR boot strap' % m, qt.readl(PMU + 0x330), 2)
        finally:
            qt.close()


def test_migration(qemu, tmp):
    print('migration')
    for m, _, _, _ in MACHINES:
        mig = os.path.join(tmp, m + '.mig')
        out = hmp(qemu, ['-M', m, '-S'],
                  ['migrate file:' + mig, 'info migrate'])
        check('%s: state saved' % m, 'completed' in out and
              'Assertion' not in out and os.path.getsize(mig) > 0, True)
        out = hmp(qemu, ['-M', m, '-S', '-incoming', 'file:' + mig],
                  ['info status'])
        check('%s: and loaded back' % m, 'error' not in out.lower() and
              'Assertion' not in out, True)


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
    code, img = make_image(path)
    qt = QTest(args.qemu, 'fh8856v200,flash-file=%s' % path)
    try:
        test_boot_rom(qt, code)
        test_pmu(qt)
        test_timer_intc(qt)
        test_uart(qt)
        test_spi(qt, img)
        test_dmac(qt, img)
        test_i2c(qt)
        test_sensor(qt, 'gc4653 (FH885xV200 default)', 0x29, True, 0x03F0,
                    0x4653)
        test_aes(qt)
        test_sadc(qt)
        test_v200_media(qt)
        test_rtc(qt)
        test_wdt(qt)
        test_gmac_sd(qt)
    finally:
        qt.close()
    path = os.path.join(tmp, 'flash100.bin')
    code, img = make_image(path)
    test_v100(args.qemu, path, img)
    test_gmac_rx_start(args.qemu)
    test_long_header(args.qemu, os.path.join(tmp, 'flash-long.bin'))
    test_loader_slots(args.qemu, tmp)
    test_fh8652(args.qemu)
    test_ftc203_veu_done(args.qemu)
    test_ftc203_raw_audio(args.qemu)
    test_fh8626v200_audio_controls(args.qemu)
    test_ftc203_window(args.qemu)
    test_veu_scaling_lists(args.qemu)
    test_veu_scaling_lists(args.qemu, 'pps')
    test_veu_scaling_lists(args.qemu, soc='fh8852v201')
    test_fh8626v200(args.qemu, tmp)
    test_sd_late_cmd_done(args.qemu)
    test_fh8626(args.qemu, path)
    test_fh8626_arc(args.qemu)
    test_fh8626_vbus(args.qemu, tmp)
    test_hd_boxes(args.qemu)
    test_fh8626_isp(args.qemu)
    test_fh8626_gc2083(args.qemu)
    test_fh8626_gc2083_vts_delay(args.qemu)
    test_fh8626_jpeg(args.qemu)
    test_fh8626_pae(args.qemu)
    test_cv2003(args.qemu)
    test_fh8632(args.qemu)
    test_all_machines(args.qemu)
    test_migration(args.qemu, tmp)
    print('%s: %d failure(s)' % ('FAIL' if failures else 'PASS', failures))
    sys.exit(1 if failures else 0)


if __name__ == '__main__':
    main()
