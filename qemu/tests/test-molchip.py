#!/usr/bin/env python3
"""Register-level checks of the Molchip FY01 / FY10P models, no guest needed.

QEMU runs the machines under qtest and this script plays the vendor boot
loaders and drivers (docs/molchip.md):

  - the mask ROM: a synthetic "PERF" image at flash 0 is staged in SRAM, the
    word at 0 enters it, FY10P's ROM routine at 0x264 is there; the boot
    strap reads NOR or NAND;
  - mc-spic with a NOR: the JEDEC ID, a dual read with its dummy byte by
    PIO, the same by a DMA channel armed before the command starts, as the
    SPL does it, and an erase and program that reach the image;
  - mc-spic with a NAND: its ID, a page through the cache, the controller's
    ECC in the layout it was written with and in another, two planes;
  - fh-uart + mc-dma64: bytes received one fragment each into the driver's
    ring, the length register counting down, the request mapped last;
  - axera-eqos: the bus width probe on the tail pointer, the PHY's ID;
  - the timers, GPIO, RTC (time, alarm), watchdog, and the resets: the
    watchdog's and FY10P's keyed one;
  - under TCG, a synthetic SPL that starts core 1, which reports its MPIDR;
  - FY01's media path: H.264 and H.265 through mc-vdu against ffmpeg's own
    decode, mc-vppu's scaling, blending and copying, mc-vou's screen, the
    encoders, I2S, the background model; the IR receiver, PWM and VDSP;
  - FY10P's: mc-vdu2 slice by slice, mc-vpu's masks and overlays, the
    encoders, mc-bgm's and mc-nna's register lists; the ADC, spinlocks and
    the codec on I2C.
"""
import argparse
import json
import os
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from qtest_harness import QTest  # noqa: E402

SPIC = 0x1F000000
DMA = 0x10200000
TIMER = 0x1A000000
SYSTIMER = 0x1A700000
RTC = 0x1A800000
WDT = 0x1A900000
GPIO = 0x1B000000
GLB = 0x28000000
UART1 = {'fy01': 0x18400000, 'fy10p': 0x18300000}
UART1_REQ = {'fy01': 4, 'fy10p': 2}
UART0 = {'fy01': 0x18300000, 'fy10p': 0x18400000}
GMAC = {'fy01': (0x1B900000, 10, 0x00177C01),
        'fy10p': (0x1B800000, 1, 0x001CC916)}
SRAM = {'fy01': 0x38B00000, 'fy10p': 0x38A00000}
RAM = {'fy01': 0x80000000, 'fy10p': 0x40000000}
STRAP = {'fy01': 0x74, 'fy10p': 0x6C}
MPIDR1 = {'fy01': 0xF01, 'fy10p': 0x101}
CPU1 = {'fy01': (0x10000000, 0x3C, 0x5C), 'fy10p': (0x02E00000, 0x0C, 0x14)}

failures = 0


def check(what, got, want):
    global failures
    ok = got == want
    failures += not ok

    def show(v):
        return hex(v) if type(v) is int else \
            v[:16].hex() if isinstance(v, bytes) else str(v)
    print('%s %s%s' % ('ok  ' if ok else 'FAIL', what,
                       '' if ok else ': got %s, want %s' %
                       (show(got), show(want))))


def perf(m, code):
    return (struct.pack('<III', 0x46524550, SRAM[m] + 0x100, len(code)) +
            bytes(0x100 - 12) + code)


def make_nor(path, m, code=b'\x00\x01\x02\x03' * 64):
    img = bytearray(b'\xff' * (16 << 20))
    img[0:0x100 + len(code)] = perf(m, code)
    img[0x20000:0x21000] = bytes(i * 7 & 0xFF for i in range(4096))
    with open(path, 'wb') as f:
        f.write(img)
    return img


def cmd(qt, op, addr=None, dummy=0, rlen=0, data=b'', dma=False):
    """One flash command, as mc_sfc.c issues it."""
    a = [] if addr is None else list(addr.to_bytes(3, 'big')) + [0] * dummy
    n = len(data) or rlen
    a5 = a + [0] * (5 - len(a))
    if data:
        qt.write(SPIC + 0x1000, data + bytes(-len(data) % 4))
    qt.writel(SPIC + 0x108, (n - 1 if n else 0) << 16 | len(a))
    qt.writel(SPIC + 0x10C, op | a5[0] << 8 | a5[1] << 16 | a5[2] << 24)
    qt.writel(SPIC + 0x110, a5[3] | a5[4] << 8)
    qt.writel(SPIC + 0x100, (1 if data else 2) | (8 if n else 0) |
              (0x400 if dma else 0))
    qt.writel(SPIC + 0x104, 1)
    done = qt.readl(SPIC + 0x34) >> 5 & 1
    qt.readl(SPIC + 0x48)
    return done, qt.read(SPIC + 0x1000, rlen) if rlen else b''


def chan(n, r):
    return DMA + 0x1000 + 0x40 * n + 4 * r


def test_nor(qemu, m, tmp):
    path = os.path.join(tmp, m + '.bin')
    img = make_nor(path, m)
    qt = QTest(qemu, '%s,flash-file=%s' % (m, path))
    check(m + ': the SPL in SRAM', qt.read(SRAM[m] + 0x100, 256),
          bytes(img[0x100:0x200]))
    check(m + ': the ROM enters it', (qt.readl(0), qt.readl(4)),
          (0xE51FF004, SRAM[m] + 0x100))
    if m == 'fy10p':
        check(m + ': the ROM routine at 0x264', qt.readl(0x264), 0x47086841)
    check(m + ': strapped for NOR', qt.readl(GLB + STRAP[m]) & 2, 0)

    qt.writel(SPIC + 0x10, 1)
    done, ident = cmd(qt, 0x9F, rlen=3)
    check(m + ': JEDEC ID', (done, ident), (1, bytes.fromhex('c22018')))
    check(m + ': a dual read, one dummy byte',
          cmd(qt, 0x3B, 0x20010, 1, rlen=256)[1], bytes(img[0x20010:0x20110]))

    # The SPL's order: channel 31 first, then the command.
    dst = RAM[m] + 0x100000
    for r, v in ((4, SPIC + 0x1000), (5, dst), (6, 2 << 24 | 0xA << 28 | 256),
                 (7, 256), (8, 4096), (9, 4 << 16 | 4), (3, 0x0F)):
        qt.writel(chan(31, r), v)
    qt.writel(DMA + 0x2000 + 4 * 20, 32)
    qt.writel(chan(31, 2), 1)
    check(m + ': a channel waits for its request',
          qt.readl(chan(31, 3)) >> 16 & 0x1F, 0)
    cmd(qt, 0x3B, 0x20000, 1, rlen=4096, dma=True)
    check(m + ': the page by DMA', qt.read(dst, 4096),
          bytes(img[0x20000:0x21000]))
    check(m + ': its transaction interrupt', qt.readl(chan(31, 3)) >> 18 & 1,
          1)

    cmd(qt, 0x06)
    cmd(qt, 0xD8, data=(0x20000).to_bytes(3, 'big'))
    check(m + ': erased', cmd(qt, 0x03, 0x20000, rlen=16)[1], b'\xff' * 16)
    cmd(qt, 0x06)
    cmd(qt, 0x02, 0x20000, data=b'molchip-program!')
    check(m + ': programmed', cmd(qt, 0x03, 0x20000, rlen=16)[1],
          b'molchip-program!')
    want = b'molchip-program!\xff\xff\xff\xff'
    for _ in range(250):                # QEMU writes it in the background
        with open(path, 'rb') as f:
            f.seek(0x20000)
            got = f.read(20)
        if got == want:
            break
        time.sleep(0.02)
    check(m + ': written back to the image', got, want)
    qt.close()


def nand(qt, op, addr=b'', rlen=0, data=b'', ecc=None):
    """One NAND command; ecc is (the code's place, the spare bytes covered).
    Returns the data and ECC_INFO, two bits for each KiB."""
    a = addr + bytes(5 - len(addr))
    n = len(data) or rlen
    if data:
        qt.write(SPIC + 0x1000, data + bytes(-len(data) % 4))
        qt.write(SPIC + 0xF00, b'\xff' * 0x80)
    pos, info = ecc or (0, 0)
    qt.writel(SPIC + 0x108, (n - 1 if n else 0) << 16 | 31 << 8 | len(addr))
    qt.writel(SPIC + 0x10C, op | a[0] << 8 | a[1] << 16 | a[2] << 24)
    qt.writel(SPIC + 0x110, a[3] | a[4] << 8 | pos << 16 | info << 24)
    qt.writel(SPIC + 0x100, (1 if data else 2) |
              ((0x10 | 4 if ecc else 0x08) if n else 0))
    qt.writel(SPIC + 0x104, 1)
    return (qt.read(SPIC + 0x1000, rlen) if rlen else b'',
            qt.readl(SPIC + 0x114))


def test_nand_ecc(qt, m, page):
    rom, other = (18, 18), (16, 16)     # the mask ROM's layout, another one

    def read(row, ecc):
        nand(qt, 0x13, row.to_bytes(3, 'big'))
        data, info = nand(qt, 0x03, bytes(3), 2048, ecc=ecc)
        return data == page, info

    def program(row, ecc):
        nand(qt, 0x06)
        nand(qt, 0x02, bytes(2), data=page, ecc=ecc)
        nand(qt, 0x10, row.to_bytes(3, 'big'))

    check(m + ' NAND ECC: the image, as the ROM reads it', read(5, rom),
          (True, 0))
    check(m + ' NAND ECC: in another layout', read(5, other), (True, 0xA))
    check(m + ' NAND ECC: an erased page', read(200, rom)[1], 0xA)
    nand(qt, 0x1F, b'\xa0', data=b'\0')         # unlocked
    nand(qt, 0x1F, b'\xb0', data=b'\x08')       # the chip's own ECC off
    program(130, other)
    check(m + ' NAND ECC: written and read alike', read(130, other), (True, 0))
    check(m + ' NAND ECC: and as the ROM would', read(130, rom), (True, 0xA))
    program(131, None)
    check(m + ' NAND ECC: written without', read(131, rom), (True, 0xA))
    nand(qt, 0x1F, b'\xb0', data=b'\x18')
    program(132, rom)
    check(m + " NAND ECC: written with the chip's on too", read(132, rom),
          (True, 0xA))


def test_nand(qemu, m, tmp):
    path = os.path.join(tmp, m + '-nand.bin')
    page = bytes(i * 3 & 0xFF for i in range(2048))
    with open(path, 'wb') as f:
        f.write(perf(m, bytes(64)))
        f.seek(5 * 2048)
        f.write(page)
        f.seek(64 * 2048)
        f.write(page)
        f.seek(128 * 2048)              # two erased blocks
        f.write(b'\xff' * (128 * 2048))
        f.truncate(128 << 20)
    qt = QTest(qemu, '%s,flash-file=%s' % (m, path))
    check(m + ' NAND: strapped for NAND', qt.readl(GLB + STRAP[m]) & 2, 2)
    qt.writel(SPIC + 0x10, 1)
    ident = cmd(qt, 0x9F, rlen=4)[1]
    check(m + ' NAND: its ID', bytes.fromhex('efaa21') in ident, True)
    cmd(qt, 0x13, 5)
    a = SPIC
    qt.writel(a + 0x108, 2047 << 16 | 3)        # column, a dummy byte
    qt.writel(a + 0x10C, 0x03)
    qt.writel(a + 0x110, 0)
    qt.writel(a + 0x100, 2 | 8)
    qt.writel(a + 0x104, 1)
    check(m + ' NAND: page 5', qt.read(a + 0x1000, 2048), page)
    test_nand_ecc(qt, m, page)
    qt.close()
    qt = QTest(qemu, '%s,flash-file=%s' % (m, path),
               ['-global', 'mc-spic.nand-planes=2'])
    qt.writel(SPIC + 0x10, 1)
    for p, col, want in ((5, 0, page), (5, 0x1000, b'\xff' * 2048),
                         (64, 0x1000, page), (64, 0, b'\xff' * 2048)):
        nand(qt, 0x13, p.to_bytes(3, 'big'))
        check('%s NAND, two planes: page %d at column 0x%x' % (m, p, col),
              nand(qt, 0x03, col.to_bytes(2, 'big') + b'\0', 2048)[0], want)
    qt.close()


def connect(path):
    """To a socket QEMU makes, which may not have got to it yet."""
    s = socket.socket(socket.AF_UNIX)
    for _ in range(500):
        try:
            s.connect(path)
            break
        except (FileNotFoundError, ConnectionRefusedError):
            time.sleep(0.02)
    return s


def test_uart_dma(qemu, m, tmp):
    path = os.path.join(tmp, 'ser')
    if os.path.exists(path):
        os.unlink(path)
    qt = QTest(qemu, m, ['-serial', 'unix:%s,server=on,wait=off' % path])
    s = connect(path)
    u, ring, lli = UART1[m], 0x00101000, RAM[m] + 0x200000
    # mc_dma64_uart.c's receive node: a byte per request, without an end
    qt.write(lli, struct.pack('<12I', u, ring, 0x00180001, 1, 0x0FFFFFFF,
                              0x00010001, *[0] * 6))
    qt.writel(u + 0x04, 1)
    qt.writel(chan(0, 12), lli)
    qt.writel(chan(0, 3), 1)
    qt.writel(chan(0, 2), 0x11)
    qt.writel(DMA + 0x2000 + 4 * UART1_REQ[m], 1)
    msg = b'hello, molchip'
    for i in range(len(msg)):
        s.sendall(msg[i:i + 1])
    for _ in range(100):
        if qt.readl(chan(0, 5)) == ring + len(msg):
            break
        qt.cmd('clock_step 1000000')
        time.sleep(0.02)
    check(m + ': received by DMA', qt.read(ring, len(msg)), msg)
    check(m + ': the length counted down', qt.readl(chan(0, 8)),
          0x0FFFFFFF - len(msg))
    check(m + ': a fragment interrupt', qt.readl(chan(0, 3)) >> 16 & 1, 1)
    # U-Boot's console does the same with the UART's interrupts off
    qt.writel(u + 0x04, 0)
    s.sendall(b'boot')
    for _ in range(100):
        if qt.readl(chan(0, 5)) == ring + len(msg) + 4:
            break
        qt.cmd('clock_step 1000000')
        time.sleep(0.02)
    check(m + ': and without interrupts', qt.read(ring + len(msg), 4),
          b'boot')
    # Tx, a byte a request; more than the socket takes at once, so that the
    # request has to go down.  It is mapped after the channel is enabled
    msg = bytes(i * 7 >> 3 & 0xFF for i in range(1 << 18))
    s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4096)
    qt.write(lli + 64, struct.pack('<12I', lli + 256, u, 0x00380001, 1,
                                   len(msg), 0x00010001, *[0] * 6))
    qt.write(lli + 256, msg)
    for r, v in ((12, lli + 64), (3, 8), (2, 0x11)):
        qt.writel(chan(1, r), v)
    qt.writel(DMA + 0x2000 + 4 * (UART1_REQ[m] + 1), 2)
    check(m + ': the transmitter holds the DMA up', qt.readl(chan(1, 8)) > 0,
          True)
    got = b''
    s.settimeout(0.1)
    for _ in range(4000):
        try:
            got += s.recv(1 << 16)
        except TimeoutError:
            pass
        if len(got) >= len(msg):
            break
        qt.cmd('clock_step 1000000')
    check(m + ': all of it sent by DMA', (len(got), msg.startswith(got)),
          (len(msg), True))
    s.close()
    qt.close()


def test_devices(qemu, m):
    qt = QTest(qemu, m)
    g, pa, ident = GMAC[m]
    qt.writel(g + 0x1120, 0xF)
    check(m + ': the MAC is on a 64-bit bus', qt.readl(g + 0x1120), 8)
    phy = []
    for ra in (2, 3):
        qt.writel(g + 0x200, pa << 21 | ra << 16 | 1 << 8 | 0xD)
        phy.append(qt.readl(g + 0x204) & 0xFFFF)
    check(m + ': the PHY', phy[0] << 16 | phy[1], ident)
    if m == 'fy01':
        def mdio(ra, val=None):
            if val is not None:
                qt.writel(g + 0x204, val)
            op = 0xD if val is None else 5
            qt.writel(g + 0x200, pa << 21 | ra << 16 | 1 << 8 | op)
            return qt.readl(g + 0x204) & 0xFFFF
        mdio(0x14, 0x2000)
        mdio(31, 1)
        mdio(0x14, 0x3780)
        mdio(31, 4)
        lock = mdio(0x14)
        mdio(31, 0)
        check(m + ': its pages, and the lock on page 4', (lock, mdio(0x14)),
              (0x8000, 0x2000))

    t0 = qt.readl(SYSTIMER + 4)
    qt.cmd('clock_step 250000000')
    check(m + ': the system timer counts ms', qt.readl(SYSTIMER + 4) - t0,
          250)
    if m == 'fy01':
        for turn in ('a delay', 'the next, with no EOI'):   # udelay(100)
            qt.writel(TIMER + 0x30, 0)
            qt.writel(TIMER + 0x28, 2400)
            qt.writel(TIMER + 0x30, 3)
            early = qt.readl(TIMER + 0x38)
            qt.cmd('clock_step 101000')
            check(m + ': ' + turn, (early, qt.readl(TIMER + 0x38)), (0, 1))
        qt.writel(TIMER + 0x30, 0)
        check(m + ': none left pending', qt.readl(TIMER + 0xA8), 0)

    qt.writel(GPIO + 0x04, 0xFFFF)
    qt.writel(GPIO + 0x08, 0x0001)
    qt.writel(GPIO + 0x00, 0x0000)
    check(m + ': GPIO out low, inputs up', qt.readl(GPIO), 0xFFFE)
    qt.writel(GPIO + 0x14, 1)
    qt.writel(GPIO + 0x00, 1)
    check(m + ': a rising edge latched, masked',
          (qt.readl(GPIO + 0x1C), qt.readl(GPIO + 0x20)), (1, 0))
    qt.writel(GPIO + 0x24, 1)
    check(m + ': and cleared', qt.readl(GPIO + 0x1C), 0)

    def core(op, r, v=0):
        qt.writel(RTC + 0x1C, v)
        qt.writel(RTC + 0x14, r << 4 | op)
        return qt.readl(RTC + 0x18)
    when = 20000 << 17 | 23 << 12 | 59 << 6 | 30
    core(2, 0, when)
    check(m + ': the RTC, set and read', core(1, 0) - when in (0, 1), True)
    check(m + ': its commands are done', qt.readl(RTC) >> 8 & 0x101, 0)

    # The kernel's restart: 1 tick, interrupt off, reset on.
    def armed():
        return qt.readl(WDT + 0x04), qt.readl(WDT)
    qt.writel(WDT + 0x18, 0)
    qt.writel(WDT, 5)
    check(m + ': a locked watchdog', armed(), (0, 0xFFFFFFFF))
    qt.writel(WDT + 0x18, 0x1ACCE551)
    qt.writel(WDT, 32768)
    qt.writel(WDT + 0x04, 0xE)
    qt.cmd('clock_step 900000000')
    check(m + ': still counting', armed(), (0xE, 32768))
    qt.cmd('clock_step 200000000')
    for _ in range(100):
        if armed()[0] == 0:
            break
        time.sleep(0.02)
    check(m + ': the watchdog reset the chip', armed(), (0, 0xFFFFFFFF))
    if m == 'fy10p':
        qt.writel(WDT, 7)
        qt.writel(GLB + 0xAC, 1)
        time.sleep(0.1)
        check(m + ': no reset without the key', qt.readl(WDT), 7)
        qt.writel(GLB + 0xB0, 0x5A5A5A5A)
        qt.writel(GLB + 0xAC, 1)
        for _ in range(100):
            if qt.readl(WDT) != 7:
                break
            time.sleep(0.02)
        check(m + ': the keyed reset', qt.readl(WDT), 0xFFFFFFFF)
    qt.close()


def test_smp(qemu, m, tmp):
    """Core 0 starts core 1, which prints its MPIDR's low 12 bits."""
    base, rst, start = CPU1[m]
    code = [
        0xE59F0040,     # ldr r0, =control base
        0xE59F1040,     # ldr r1, =core 1's entry
        0xE5801000 | start,     # str r1, [r0, #start]
        0xE3A01000,     # mov r1, #0
        0xE5801000 | rst,       # str r1, [r0, #reset]
        0xEAFFFFFE,     # b .
        0xEE100FB0,     # core 1: mrc p15, 0, r0, c0, c0, 5
        0xE59F1028,     # ldr r1, =uart
        0xE3A02008,     # mov r2, #8
        0xE1A03230,     # 1: lsr r3, r0, r2
        0xE203300F,     # and r3, r3, #15
        0xE2833030,     # add r3, r3, #'0'
        0xE3530039,     # cmp r3, #'9'
        0xC2833007,     # addgt r3, r3, #7
        0xE5813000,     # str r3, [r1]
        0xE2522004,     # subs r2, r2, #4
        0x5AFFFFF7,     # bpl 1b
        0xEAFFFFFE,     # b .
        base,
        SRAM[m] + 0x100 + 6 * 4,
        0,
        UART0[m],
    ]
    # the three literals, where the loads above look for them
    for i, v in ((0, 18), (1, 19), (7, 21)):
        code[i] = (code[i] & ~0xFFF) | (v - i - 2) * 4
    path, out = os.path.join(tmp, m + '-smp.bin'), os.path.join(tmp, 'out')
    make_nor(path, m, struct.pack('<%dI' % len(code), *code))
    open(out, 'wb').close()
    p = subprocess.Popen([qemu, '-M', '%s,flash-file=%s' % (m, path),
                          '-display', 'none', '-monitor', 'none', '-nic',
                          'none', '-serial', 'file:' + out],
                         stderr=subprocess.DEVNULL)
    want, got = b'%03X' % MPIDR1[m], b''
    for _ in range(200):
        with open(out, 'rb') as f:
            got = f.read()
        if len(got) >= 3:
            break
        time.sleep(0.05)
    p.kill()
    p.wait()
    check(m + ': core 1 runs from where core 0 sent it', got, want)


# ---- the media path ----

VPPU, VDMA = 0x30200000, 0x30300000
VOU = 0x34101000
HDMI = 0x34200000
VDU = 0x24900000
ENCODERS = {                            # JPEG, VPU, VEU
    'fy01': (0x24300000, 0x30D00000, 0x38A00000),
    'fy10p': (0x26000000, 0x33000000, 0x38C00000)}
IR, PWM, VDSP = 0x18500000, 0x1C000000, 0x20000000
VDU2, BGM3, NNA = 0x24100000, 0x26200000, 0x39000000
ADC, SPINLOCK, I2C = 0x28400000, 0x10C00000, 0x18D00000
I2S, BGM = 0x19700000, 0x11806000
MEDIA = 0x90000000                      # RAM the tests use


def ffmpeg(*args, data=None):
    return subprocess.run(['ffmpeg', '-v', 'error', *args], input=data,
                          stdout=subprocess.PIPE, check=True).stdout


def regs(qt, base, words):
    for off, v in words.items():
        qt.writel(base + off, v & 0xFFFFFFFF)


def wait_reg(qt, addr, bit, ms=100):
    for _ in range(ms):
        v = qt.readl(addr)
        if v & bit:
            return v
        qt.cmd('clock_step 1000000')
    return 0


def screendump(qt, qmp, path, head=0):
    qmp('screendump', filename=path, device='vou', head=head, format='ppm')
    with open(path, 'rb') as f:
        magic, size, _, px = f.read().split(b'\n', 3)
    w, h = map(int, size.split())
    return w, h, px


class Vdu:
    """The decoder as libmpi drives it."""

    def __init__(self, qt):
        self.qt = qt
        qt.writel(VDU + 0x48, 0x8140)
        regs(qt, VDU, {0x70: 1, 0x100: 1, 0x6C: 1})     # INIT_VPU

    def cmd(self, op, inst, std, words=()):
        regs(self.qt, VDU, {**dict(words), 0x110: std << 16 | inst, 0x70: 1,
                            0x100: op, 0x38: 1})
        return self.qt.readl(VDU + 0x108)

    def irq(self):
        """What vpu_irq_handler() does: (reason, instances)."""
        qt = self.qt
        if not wait_reg(qt, VDU + 0x44, 1):
            return 0, 0
        r, i = qt.readl(VDU + 0x4C), qt.readl(VDU + 0x1E8)
        regs(qt, VDU, {0x1E8: 0, 0x34: r, 0x3C: 1})
        return r, i

    def result(self, inst, std):
        ok = self.cmd(0x4000, inst, std, {0x104: 2, 0x118: 0, 0x11C: 0})
        return ok, {k: self.qt.readl(VDU + a) for k, a in (
            ('size', 0x14C), ('crop_y', 0x150), ('crop_x', 0x154),
            ('min', 0x138), ('change', 0x144), ('dec', 0x170),
            ('disp', 0x174), ('ok', 0x1DC), ('start', 0x158))}


def access_units(stream, hevc):
    """Split at parameter sets / slices: each unit ends with its slice."""
    units, cur, i = [], b'', 0
    marks = []
    while True:
        i = stream.find(b'\0\0\1', i)
        if i < 0:
            break
        marks.append(i - 1 if i and stream[i - 1] == 0 else i)
        i += 3
    marks.append(len(stream))
    for a, b in zip(marks, marks[1:]):
        nal = stream[a:b]
        h = nal[nal.index(b'\1') + 1]
        cur += nal
        if (h >> 1 & 0x3F) < 32 if hevc else (h & 0x1F) in (1, 5):
            units.append(cur)
            cur = b''
    return units


def test_vdu(qt, vdu, inst, std, w, h, nfb=4, frames=10):
    name = 'H.264' if std else 'H.265'
    what = 'fy01: %s %dx%d: ' % (name, w, h)
    enc = (['-c:v', 'libx264', '-profile:v', 'main', '-x264-params',
            'slices=1:sliced-threads=0:keyint=5'] if std else
           ['-c:v', 'libx265', '-x265-params', 'log-level=none:keyint=5'])
    stream = ffmpeg('-f', 'lavfi', '-i', 'testsrc2=s=%dx%d:r=25' % (w, h),
                    '-frames:v', str(frames), '-pix_fmt', 'yuv420p', *enc,
                    '-tune', 'zerolatency', '-preset', 'veryfast', '-f',
                    'h264' if std else 'hevc', '-')
    want = ffmpeg('-f', 'h264' if std else 'hevc', '-i', '-', '-pix_fmt',
                  'nv12', '-f', 'rawvideo', '-', data=stream)
    units = access_units(stream, not std)
    check(what + 'the test stream', len(units), frames)
    base = MEDIA + inst * 0x2000000
    bs, fb = base, base + 0x400000
    vdu.cmd(8, inst, std, {0x114: base + 0x300000, 0x118: 0x80000,
                           0x11C: bs, 0x120: 0x300000})
    qt.write(bs, units[0])
    regs(qt, VDU, {0x104: 1})
    vdu.cmd(0x40, inst, std, {0x118: bs, 0x11C: bs + len(units[0]),
                              0x120: 0x80000001})
    check(what + 'the header interrupt', vdu.irq(), (0x40, 1 << inst))
    ok, r = vdu.result(inst, std)
    cw, chh = r['size'] >> 16, r['size'] & 0xFFFF
    check(what + 'the picture without its crop',
          (ok, r['ok'], cw - (r['crop_x'] >> 16) - (r['crop_x'] & 0xFFFF),
           chh - (r['crop_y'] >> 16) - (r['crop_y'] & 0xFFFF)), (1, 1, w, h))
    pitch = (cw + 15) & ~15
    size = pitch * ((chh + 31) & ~31)
    words = {0x104: 0x18, 0x118: 0x800000 | pitch, 0x11C: r['size'],
             0x120: nfb - 1}
    for i in range(nfb):
        words[0x134 + 16 * i] = fb + i * size * 2
        words[0x138 + 16 * i] = fb + i * size * 2 + size
    vdu.cmd(0x80, inst, std, words)
    good, starts, pos = [], [], bs
    for n, u in enumerate(units):
        qt.write(pos, u)
        vdu.cmd(0x100, inst, std, {0x118: pos, 0x11C: pos + len(u), 0x120: 1,
                                   0x104: 0x10})
        vdu.irq()
        ok, r = vdu.result(inst, std)
        i = r['disp']
        if i >= nfb:
            good.append(False)
            continue
        a = fb + i * size * 2
        y, c = qt.read(a, pitch * h), qt.read(a + size, pitch * h // 2)
        got = b''.join(y[k * pitch:k * pitch + w] for k in range(h)) + \
            b''.join(c[k * pitch:k * pitch + w] for k in range(h // 2))
        f = w * h * 3 // 2
        good.append(got == want[n * f:n * f + f])
        starts.append(r['start'] == pos)
        pos += len(u) + 64
        regs(qt, VDU, {0x118: 0})
        vdu.cmd(0x4000, inst, std, {0x104: 3, 0x118: 0, 0x11C: 1 << i})
    check(what + 'every picture as ffmpeg decodes it', good, [True] * frames)
    check(what + 'where its stream was', starts, [True] * frames)
    return a, a + size, pitch


def test_vdu_buffers(qt, vdu, inst, std):
    """Held pictures use the buffers up; a cleared flag lets one go on."""
    what = 'fy01: decoder buffers: '
    base = MEDIA + inst * 0x2000000
    stream = ffmpeg('-f', 'lavfi', '-i', 'testsrc2=s=320x240:r=25',
                    '-frames:v', '4', '-pix_fmt', 'yuv420p', '-c:v',
                    'libx264', '-x264-params', 'slices=1:sliced-threads=0',
                    '-tune', 'zerolatency', '-preset', 'veryfast', '-f',
                    'h264', '-')
    units = access_units(stream, False)
    got = []
    # The buffers still are the last stream's size: told so first.
    qt.write(base, units[0])
    vdu.cmd(0x100, inst, std, {0x118: base, 0x11C: base + len(units[0]),
                               0x120: 1, 0x104: 0x10})
    vdu.irq()
    r = vdu.result(inst, std)[1]
    check(what + 'a new picture size', (r['change'], r['size']),
          (0x10000, 320 << 16 | 240))
    words = {0x104: 0x18, 0x118: 0x800140, 0x11C: r['size'], 0x120: 1}
    for i in range(2):
        words[0x134 + 16 * i] = base + 0x400000 + i * 0x40000
        words[0x138 + 16 * i] = base + 0x420000 + i * 0x40000
    vdu.cmd(0x80, inst, std, words)
    for u in units[1:]:
        qt.write(base, u)
        vdu.cmd(0x100, inst, std, {0x118: base, 0x11C: base + len(u),
                                   0x120: 1, 0x104: 0x10})
        vdu.irq()
        got.append(vdu.result(inst, std)[1]['dec'])
    check(what + 'two, then none', got, [0, 1, 0xFFFFFFFF])
    vdu.cmd(0x4000, inst, std, {0x104: 3, 0x118: 0, 0x11C: 2})
    vdu.irq()
    check(what + 'the freed one', vdu.result(inst, std)[1]['dec'], 1)
    check(what + 'nothing more to report', vdu.result(inst, std)[0], 0)
    vdu.cmd(0x20, inst, std)


def yuv_rgb(y, u, v):
    c, u, v = 298 * (y - 16) + 128, u - 128, v - 128
    return tuple(max(0, min(255, x >> 8)) for x in (
        c + 459 * v, c - 55 * u - 136 * v, c + 541 * u))


def test_vppu(qt):
    """The scaler's two channels and the DMA copier."""
    cmdlist, src, dst = MEDIA, MEDIA + 0x10000, MEDIA + 0x100000

    def job(ch, words):
        base = VPPU + (0xA00 if ch else 0x100)
        qt.write(cmdlist, bytes(0x400))
        for off, v in words.items():
            qt.writel(cmdlist + off, v)
        regs(qt, base, {0x14: 1, 0x04: 0, 0x08: cmdlist, 0x00: 1})
        done = wait_reg(qt, base + 0x10, 1)
        qt.writel(base + 0x18, 1)
        return done, qt.readl(base + 0x10)

    # Channel 0: 64x32 NV12 to 32x16, with an ARGB1555 overlay on top.
    y = bytes((16 + 2 * x + r) & 0xFF for r in range(32) for x in range(64))
    c = bytes((100, 150)) * (32 * 16)
    qt.write(src, y)
    qt.write(src + 0x1000, c)
    qt.write(src + 0x2000, struct.pack('<4H', 0x8000, 0x0000, 0xFFFF, 0x7FFF))
    done = job(0, {
        0x00: 5, 0x08: 0, 0x0C: 32 << 16 | 64, 0x10: 64, 0x14: src,
        0x18: src + 0x1000, 0x1C: 0, 0x20: 16 << 16 | 32,
        0x40: 0x190, 0x44: 0, 0x48: 1 << 16 | 4, 0x4C: 4, 0x50: src + 0x2000,
        0x54: 0x80008001, 0x58: 0,
        0x60: 0x1000, 0x64: 16 << 16 | 32, 0x68: 0, 0x6C: 32, 0x70: dst,
        0x74: dst + 0x1000})
    check('fy01: vppu: done, then cleared', done, (1, 0))
    out = qt.read(dst, 32 * 16)
    want = bytearray(y[2 * r * 64 + 2 * x] for r in range(16)
                     for x in range(32))
    want[0], want[2] = 16, 235
    check('fy01: vppu: a picture at half size, with an overlay', out,
          bytes(want))
    check('fy01: vppu: its chroma', qt.read(dst + 0x1020, 224), c[:224])

    # Channel 1: ARGB1555 to ARGB8888, over a background.
    qt.write(src, struct.pack('<4H', 0xFC00, 0x83E0, 0x801F, 0x0000))
    qt.writel(VPPU + 0xA0C, 0xFF102030)
    job(1, {0x00: 1, 0x04: 0x190, 0x0C: 1 << 16 | 4, 0x10: 4, 0x14: src,
            0x18: 0x80008001, 0x1C: 0, 0x20: 1 << 16 | 4,
            0x60: 0x1096, 0x64: 1 << 16 | 6, 0x6C: 6, 0x70: dst})
    check('fy01: vppu: RGB, over the background',
          struct.unpack('<3I', qt.read(dst, 12)),
          (0xFFFF0000, 0xFF00FF00, 0xFF0000FF))
    check('fy01: vppu: the background beside it', qt.readl(dst + 20),
          0xFF102030)

    # VDMA: a rectangle copied, one filled.
    data = bytes(range(256)) * 4
    qt.write(src, data)
    qt.write(dst, bytes(1024))
    regs(qt, VDMA, {0x104: 0, 0x108: src + 4, 0x10C: dst, 0x114: 4 << 16 | 16,
                    0x118: 32 << 16 | 64, 0x100: 0x1C000})
    check('fy01: vdma: done', wait_reg(qt, VDMA + 4, 1), 1)
    qt.writel(VDMA + 8, 0xFF)
    check('fy01: vdma: a rectangle',
          b''.join(qt.read(dst + 32 * r, 32) for r in range(4)),
          b''.join(data[64 * r + 4:64 * r + 20] + bytes(16)
                   for r in range(4)))
    regs(qt, VDMA, {0x50: 0x11223344, 0x104: 1 << 30, 0x114: 2 << 16 | 8,
                    0x118: 32 << 16, 0x100: 0x1C000})
    wait_reg(qt, VDMA + 4, 1)
    check('fy01: vdma: a fill', qt.read(dst + 32, 12),
          bytes.fromhex('44332211') * 2 + data[76:80])


def test_vou(qt, qmp, tmp, luma, chroma, pitch):
    """A decoded picture, the GUI and the background on the HD output."""
    w, h, gui = 640, 360, MEDIA + 0x1F00000
    qt.write(gui, struct.pack('<2H', 0xFC00, 0x7FFF) * 8)
    regs(qt, VOU, {
        0x14: 8, 0x20: 0x00808000, 0x24: h << 16 | w,
        0x200: 0x40, 0x204: 0, 0x208: 180 << 16 | 320, 0x20C: pitch,
        0x210: luma, 0x214: chroma, 0x218: 0, 0x21C: 180 << 16 | 320,
        0x120: 0x190, 0x124: 0x80008001, 0x128: 0, 0x12C: 1 << 16 | 16,
        0x130: 16, 0x134: gui, 0x138: 200 << 16 | 400,
        0x04: 0x80800001, 0x00: 0x19, 0x08: 1 << 16 | 1 << 5 | 1 << 11,
        0x0C: 0x801})
    check('fy01: vou: a frame interrupt', wait_reg(qt, VOU + 0x10, 8) & 8, 8)
    check('fy01: vou: the update taken', qt.readl(VOU + 8), 0)
    path = os.path.join(tmp, 'vou.ppm')
    pw, ph, px = screendump(qt, qmp, path)
    check('fy01: vou: the mode', (pw, ph), (w, h))

    def at(x, y):
        return tuple(px[(y * w + x) * 3:][:3])
    want = []
    for x, y in ((0, 0), (101, 57), (319, 179)):
        yy = qt.read(luma + y * pitch + x, 1)[0]
        u, v = qt.read(chroma + y // 2 * pitch + (x & ~1), 2)
        want.append(yuv_rgb(yy, u, v))
    check('fy01: vou: the video', [at(0, 0), at(101, 57), at(319, 179)], want)
    check('fy01: vou: the GUI and through it',
          (at(400, 200), at(401, 200), at(500, 300)),
          ((255, 0, 0), (0, 0, 0), (0, 0, 0)))


def test_hdmi(qt):
    """The monitor's EDID over the transmitter's I2C master."""
    def rd(a):
        return qt.read(HDMI + a, 1)[0]
    check('fy01: hdmi: a monitor, its PHY locked', rd(0x3004), 0xF3)
    edid = b''
    for i in range(8):
        for a, v in ((0x7E00, 0x50), (0x7E01, i), (0x7E04, 1)):
            qt.write(HDMI + a, bytes([v]))
        qt.cmd('clock_step 1000000')
        edid += bytes([rd(0x7E03)])
        qt.write(HDMI + 0x105, b'\x03')
    check('fy01: hdmi: an EDID', edid, bytes.fromhex('00ffffffffffff00'))


def mean_diff(a, b):
    return sum(abs(x - y) for x, y in zip(a, b)) / max(len(b), 1) \
        if len(a) == len(b) else 'sizes %d, %d' % (len(a), len(b))


def test_encoders(qt, m):
    """A picture through mc-vpu, at half size and in the encoder's tiles, to
    mc-jpeg and the VEU; what they write is ffmpeg's to decode."""
    w, h = 320, 192
    JPEG, VPU, VEU = ENCODERS[m]
    pic = ffmpeg('-f', 'lavfi', '-i', 'testsrc2=size=%dx%d' % (2 * w, 2 * h),
                 '-frames:v', '1', '-pix_fmt', 'nv12', '-f', 'rawvideo', '-')
    src, tiles, linear = MEDIA, MEDIA + 0x100000, MEDIA + 0x180000
    pkg, out, planes = MEDIA + 0x200000, MEDIA + 0x300000, MEDIA + 0x400000
    c0 = 4 * w * h
    luma = bytes(pic[2 * r * 2 * w + 2 * x] for r in range(h)
                 for x in range(w))
    chroma = b''.join(pic[c0 + 2 * r * 2 * w + 2 * x:][:2]
                      for r in range(h // 2) for x in range(0, w, 2))
    uv = chroma[0::2] + chroma[1::2]
    qt.write(src, pic)

    # Channel 0 in tiles of 224 bytes, channel 1 as NV12.
    if m == 'fy01':
        first, on = 0xA0, {0x0A4: 1 << 1 | 0xF << 20, 0x0A8: 1 << 4}
    else:
        first, on = 0x8C, {0x0A0: 1 << 1 | 3 << 10 | 3 << 26, 0x0A4: 1 << 4}
    words = {**on, 0x0B0: (2 * h - 1) << 16 | (2 * w - 1),
             0x0B4: 2 * w << 16, 0x0B8: 2 * w << 16, 0x0BC: src,
             0x0FC: src + c0, 0x120: 1 << 16,
             0x7B0: tiles, 0x7B8: tiles, 0x7C0: linear, 0x7C4: w << 16,
             0x7C8: linear + w * h, 0x7CC: w << 16}
    for n in range(2):
        c = 0x384 + 0x38 * n
        words.update({c: w - 1, c + 4: w - 1, c + 8: h - 1, c + 12: h - 1,
                      c + 0x28: 2 << 20, c + 0x30: 2 << 20})
    qt.write(pkg, b''.join(
        struct.pack('<2I', (i + 1 < len(words)) << 31 | 1 << 24 | off // 4, v)
        for i, (off, v) in enumerate(words.items())))
    regs(qt, VPU, {0x0C: 1, first: pkg, 0x04: 1})
    check(m + ': vpu: done', wait_reg(qt, VPU + 8, 1) & 1, 1)
    qt.writel(VPU + 8, 0xFFFFFFFF)
    check(m + ': vpu: cleared', qt.readl(VPU + 8), 0)
    check(m + ': vpu: half size', qt.read(linear, w * h * 3 // 2),
          luma + chroma)

    def jpeg(what, y, c, fmt, diff):
        regs(qt, JPEG, {
            **{0x80 + i: 0x02020202 for i in range(0, 0x80, 4)}, 0x08: 1,
            0x14: h << 16 | 1 << 12 | 1 << 8 | 2, 0x18: w * h // 256 - 1,
            0x1C: w << 16, 0x34: out, 0x3C: y, 0x40: c, 0x50: 0x80000,
            0x58: w << 16 | fmt << 4, 0x10: 1})
        check(m + ': jpeg: %s: done' % what, wait_reg(qt, JPEG + 4, 1), 1)
        qt.writel(JPEG + 4, 1)
        data = qt.read(out, qt.readl(JPEG + 0x5C) & 0xFFFFFF)
        got = ffmpeg('-f', 'mjpeg', '-i', '-', '-f', 'rawvideo', '-pix_fmt',
                     'yuvj420p', '-', data=data)
        check(m + ': jpeg: %s: the picture' % what,
              mean_diff(got, luma + uv) < diff, True)
        return got
    jpeg('NV12', linear, linear + w * h, 2, 0.5)
    want = jpeg('tiles', tiles, 0, 0, 3)
    regs(qt, JPEG, {0x14: 2, 0x34: planes, 0x3C: out, 0x40: planes + w * h,
                    0x10: 1})
    check(m + ': jpeg: decoded', wait_reg(qt, JPEG + 4, 1), 1)
    got = qt.read(planes, w * h * 3 // 2)
    check(m + ': jpeg: the same as ffmpeg decodes',
          mean_diff(got[:w * h] + got[w * h::2] + got[w * h + 1::2],
                    want) < 1, True)

    # The encoder: an H.264 IDR and a P picture.
    def ue(v):
        return format(v + 1, 'b').rjust(2 * (v + 1).bit_length() - 1, '0')

    def nal(head, *bits):
        b = ''.join(bits) + '1'
        b += '0' * (-len(b) % 8)
        return b'\0\0\0\1' + bytes([head]) + int(b, 2).to_bytes(
            len(b) // 8, 'big')
    hdr = nal(0x67, format(77 << 16 | 40, '024b'), ue(0), ue(0), ue(0), ue(0),
              ue(1), '0', ue(w // 16 - 1), ue(h // 16 - 1), '1100') + \
        nal(0x68, ue(0), ue(0), '10', ue(0), ue(0), ue(0), '000', ue(0),
            ue(0), ue(0), '100')
    hdr += bytes(-len(hdr) % 16)
    mb = VEU + 0x80000
    job = VEU + (0xC9000 if m == 'fy01' else 0xC7500)
    regs(qt, mb, {0x18: 0xFFFFFFFF, 0x30: 0x10})
    qt.writel(mb + 0x30, 0)
    check(m + ': veu: its firmware runs', wait_reg(qt, mb, 2) & 2, 2)
    qt.writel(mb, 0xFFFFFFFF)
    stream = hdr
    for idr, y, c, fmt in ((1, linear, linear + w * h, 0),
                           (0, tiles, tiles, 5)):
        qt.write(out, hdr)
        f = bytearray(0x3C0)
        struct.pack_into('<HH', f, 0x40, w - 1, h - 1)
        f[0x50], f[0x51] = (0x22 if idr else 2), 20
        struct.pack_into('<I', f, 0x100, fmt)
        struct.pack_into('<3I', f, 0x170, MEDIA >> 10, y - MEDIA >> 10,
                         c - MEDIA >> 10)
        struct.pack_into('<I', f, 0x1D0, planes - MEDIA >> 10)
        struct.pack_into('<H', f, 0x1E8, w // 16)           # FY10P's pitch
        struct.pack_into('<2I', f, 0x250, len(hdr) // 16, 0x8000)
        struct.pack_into('<I', f, 0x360, out - MEDIA >> 10)
        qt.write(job, bytes(f))
        qt.writel(mb + 0x14, 1)
        check(m + ': veu: a frame done', (wait_reg(qt, mb, 1) & 1,
                                          qt.readl(job + 0x264)), (1, 0))
        qt.writel(mb, 0xFFFFFFFF)
        off, size = struct.unpack('<II', qt.read(job + 0x600, 8))
        stream += qt.read(MEDIA + off, size)
    got = ffmpeg('-f', 'h264', '-i', '-', '-f', 'rawvideo', '-pix_fmt',
                 'yuv420p', '-', data=stream)
    n = w * h * 3 // 2
    check(m + ': veu: two pictures', len(got), 2 * n)
    # hantro-h264.c codes an intra picture at 4x4 blocks' resolution; the
    # tiles keep 5 bits of luma, 4 of chroma
    check(m + ': veu: an IDR from NV12, a P from tiles',
          [mean_diff(got[i * n:(i + 1) * n], luma + uv) < d
           for i, d in ((0, 8), (1, 3))], [True, True])


def test_i2s(qt):
    """The HDMI output fed by a DMA ring, and the tone the codec records."""
    ring, lli = MEDIA + 0x800000, MEDIA + 0x7F0000
    data = struct.pack('<3840I', *(i << 8 for i in range(1, 3841)))
    qt.write(ring, data)
    qt.write(lli, struct.pack('<12I', ring, I2S + 0x300000, 0xA0300080, 0x80,
                              len(data), 0x00040004, 0, 0, lli, 0, 0, 0))
    regs(qt, I2S + 0x300000, {0x50: 0x200, 0x58: 0x208D, 0x5C: 0, 0x60: 0x20,
                              0x08: 0x0980})
    for r, v in ((12, lli), (3, 4), (2, 0x3011)):
        qt.writel(chan(2, r), v)
    qt.writel(DMA + 0x2000 + 4 * 17, 3)
    qt.writel(I2S + 0x300008, 0x4980)
    qt.cmd('clock_step 20000000')
    left = qt.readl(chan(2, 8))
    # 48 kHz, two channels of 32 bits: 7680 bytes in 20 ms
    check('fy01: i2s: played at its rate', abs(len(data) - left - 7680) < 1100,
          True)
    qt.writel(chan(2, 2), 0)

    buf = ring + 0x10000
    for r, v in ((4, I2S), (5, buf), (6, 0x50180020), (7, 0x20), (8, 0x400),
                 (9, 0x00020002), (3, 4), (2, 1)):
        qt.writel(chan(3, r), v)
    qt.writel(DMA + 0x2000 + 4 * 10, 4)
    regs(qt, I2S, {0x60: 0x80, 0x08: 0x48, 0x0C: 0x8000})
    for _ in range(20):
        qt.cmd('clock_step 2000000')
    got = struct.unpack('<512h', qt.read(buf, 0x400))
    check('fy01: i2s: a tone recorded', max(got) > 6000 and min(got) < -6000,
          True)
    return data


def test_bgm(qt):
    """The background model with FY01's package: a square that moved in."""
    pkg, pic = MEDIA + 0x900000, MEDIA + 0x910000
    w, h, runs = 64, 32, pic + 0x5000
    cur = bytearray(b'\x40' * (w * h))
    for r in range(8, 16):
        cur[r * w + 16:r * w + 32] = b'\xC0' * 16
    qt.write(pic, b'\x40' * (w * h))
    qt.write(pic + 0x1000, bytes(cur))
    r = dict.fromkeys(range(0x38, 0xBC, 4), 0)
    r.update({0x38: pkg, 0x40: (h - 1) << 16 | (w - 1), 0x50: 15, 0x94: pic,
              0x98: pic + 0x1000, 0x9C: pic, 0xA4: pic + 0x2000,
              0xA8: pic + 0x3000, 0xAC: pic + 0x4000, 0xB0: runs + 0x2000,
              0xB4: runs, 0xB8: runs + 0x1000})
    qt.write(pkg, struct.pack('<38I', 0x81001802, 0x80, 0x8100180C, 0,
                              0x2100180E, *(r[a] for a in sorted(r))))
    regs(qt, BGM, {0x00: 1, 0x38: pkg, 0x2C: 1})
    check('fy01: bgm: done', wait_reg(qt, BGM + 4, 0x80) & 0x80, 0x80)
    qt.writel(BGM + 4, 0x80)
    check('fy01: bgm: the square counted',
          struct.unpack('<3I', qt.read(runs + 0x1000, 12)), (128,) * 3)
    check('fy01: bgm: its runs', qt.read(runs, 32),
          struct.pack('<2H', 16, 31) * 8)


def machine(qemu, m, tmp, extra=()):
    path = os.path.join(tmp, 'media.bin')
    make_nor(path, m)
    sock = os.path.join(tmp, 'qmp-' + m)
    qt = QTest(qemu, '%s,flash-file=%s' % (m, path),
               ['-qmp', 'unix:%s,server=on,wait=off' % sock, *extra])
    s = connect(sock)
    f = s.makefile('rw')
    f.readline()

    def qmp(op, **args):
        f.write(json.dumps({'execute': op, 'arguments': args}) + '\n')
        f.flush()
        while True:
            r = json.loads(f.readline())
            if 'return' in r or 'error' in r:
                return r
    qmp('qmp_capabilities')
    return qt, qmp


def qom(qmp, path, prop, val=None):
    if val is None:
        return qmp('qom-get', path=path, property=prop).get('return')
    return qmp('qom-set', path=path, property=prop, value=val)


def test_small_fy01(qt, qmp):
    """The IR receiver, PWM and the DSP's handshake."""
    check('fy01: ir: off, so no key', 'error' in
          qom(qmp, '/machine/ir', 'scancode', 0x1234), True)
    regs(qt, IR, {0x04: 1000 << 16, 0x28: 0, 0x00: 1, 0x34: 1})
    qom(qmp, '/machine/ir', 'scancode', 0xA55A1234)
    check('fy01: ir: a key', (qt.readl(IR + 0x2C), qt.readl(IR + 0x24)),
          (0x10001, 0xA55A1234))
    qt.writel(IR + 0x30, 1)
    qom(qmp, '/machine/ir', 'scancode', 0xA55A1234)
    check('fy01: ir: held', qt.readl(IR + 0x2C), 0x100010)
    qt.writel(IR + 0x30, 0x10)
    qt.cmd('clock_step 11000000')
    check('fy01: ir: released', qt.readl(IR + 0x2C), 0x80008)

    def pwm():
        return qom(qmp, '/machine/pwm', 'period[1]'), \
            qom(qmp, '/machine/pwm', 'duty[1]')
    regs(qt, PWM, {0x204: 2400, 0x208: 600})
    check('fy01: pwm: off', pwm(), (0, 0))
    regs(qt, PWM, {0x08: 2, 0x00: 2})
    check('fy01: pwm: a quarter of 100 us', pwm() + (qt.readl(PWM + 0x228),),
          (2400, 600, 0x10))
    qt.writel(PWM + 0x04, 1 << 9)
    check('fy01: pwm: stopped', pwm(), (0, 0))

    regs(qt, VDSP, {0x20: 0, 0x24: 4, 0x00: 1})
    qt.cmd('clock_step 2000000')
    check('fy01: vdsp: stalled, no answer', qt.readl(VDSP + 0x30), 0)
    regs(qt, VDSP, {0x24: 0, 0x00: 1})
    check('fy01: vdsp: a request answered', wait_reg(qt, VDSP + 0x30, 1), 1)


def test_small_fy10p(qt, qmp):
    """The ADC, the spinlocks and the codec on I2C."""
    regs(qt, ADC, {0x40: 0xFFFFFF, 0x18: 3, 0x14: 2, 0x2C: 0xE00, 0x00: 1})
    qom(qmp, '/machine/adc', 'ch1', 700)
    check('fy10p: adc: a key pressed', (qt.readl(ADC + 0x44),
                                        qt.readl(ADC + 0x50) >> 16),
          (1 << 9, 700))
    qt.writel(ADC + 0x44, 0)
    qom(qmp, '/machine/adc', 'ch1', 4095)
    check('fy10p: adc: released', qt.readl(ADC + 0x44), 1 << 17)
    qt.writel(ADC + 0x44, 0)
    qom(qmp, '/machine/adc', 'ch0', 1234)
    regs(qt, ADC, {0x10: 1, 0x04: 1})
    check('fy10p: adc: a conversion', (qt.readl(ADC + 0x44) & 1,
                                       qt.readl(ADC + 0x50) & 0xFFFF),
          (1, 1234))
    lock = SPINLOCK + 0x3000
    got = [qt.readl(lock), qt.readl(lock)]
    qt.writel(lock, 0x55AA10C5)
    check('fy10p: spinlock: taken, held, freed', got + [qt.readl(lock)],
          [0, 1, 0])
    # dw-i2c: the target, enable, then a register written and read back
    regs(qt, I2C, {0x6C: 0, 0x04: 0x10, })
    qt.writel(I2C + 0x6C, 1)
    for v in (0x19, 0x5A, 0x200 | 0xC3):
        qt.writel(I2C + 0x10, v)
    for v in (0x19, 0x500, 0x300):
        qt.writel(I2C + 0x10, v)
    check('fy10p: codec: its registers over I2C',
          [qt.readl(I2C + 0x10) & 0xFF for _ in range(2)], [0x5A, 0xC3])


def packets(*groups):
    """A register list (mc-dmu.h): (first register, values...) each."""
    out = b''
    for i, (reg, *v) in enumerate(groups):
        out += struct.pack('<%dI' % (len(v) + 1), (i + 1 < len(groups)) << 31 |
                           len(v) << 24 | reg // 4, *v)
        out += bytes(-len(out) % 8)
    return out


def test_bgm3(qt):
    """FY10P's: the model, then regions, then the confidence map, each
    register list naming the next."""
    li, pic = MEDIA + 0x900000, MEDIA + 0x910000
    w, h = 64, 32
    cur = bytearray(b'\x40' * (w * h))
    for r in range(8, 16):
        cur[r * w + 16:r * w + 32] = b'\xC0' * 16
    qt.write(pic, b'\x40' * (w * h))
    qt.write(pic + 0x1000, bytes(cur))
    out = [pic + 0x1000 * i for i in range(2, 12)]
    size = (h - 1) << 16 | (w - 1)
    # The driver's 0x7C has bit 16 set in the first list, which is not the end
    qt.write(li, packets(
        (0x7C, 1 << 16), (0x88, li + 0x400), (0x90, size), (0x1108, 15),
        (0x112C, out[0], out[1], pic, pic + 0x1000, pic), (0x1144, out[2]),
        (0x1220, out[3], out[4], out[5]), (0x1004, out[6])))
    qt.write(li + 0x400, packets(
        (0x88, li + 0x800), (0x3000, 127 << 16 | (h - 1) << 4, out[3], out[4],
                             out[7])))
    qt.write(li + 0x800, packets(
        (0x90, size), (0x4004, 5 << 16 | 9 << 20), (0x4018, out[1]),
        (0x4020, out[7]), (0x402C, out[8])))
    regs(qt, BGM3, {0x08: 0x100, 0x88: li, 0x94: 0 | 2 << 3 | 3 << 6,
                    0x98: 2, 0x78: 7})
    check('fy10p: bgm: done', wait_reg(qt, BGM3 + 4, 0x100) & 0x100, 0x100)
    qt.writel(BGM3 + 4, 0x100)
    check('fy10p: bgm: cleared', qt.readl(BGM3 + 4), 0)
    check('fy10p: bgm: the square counted', qt.readl(out[6]), 128)
    check('fy10p: bgm: its runs', qt.read(out[4], 32),
          struct.pack('<2H', 16, 31) * 8)
    check('fy10p: bgm: its region, and no other', qt.read(out[7], 16),
          struct.pack('<4H', 16, 8, 31, 15) + b'\xff' * 8)
    conf = bytearray(w * h)
    for r in range(8, 16):
        conf[r * w + 16:r * w + 32] = b'\x09' * 16
    check('fy10p: bgm: the confidence map', qt.read(out[8], w * h),
          bytes(conf))


def test_nna(qt):
    """The command side only: a list is walked to its end and finishes."""
    li = MEDIA + 0xA00000
    qt.write(li, packets((0x20, 1, 2, 3, 4), (0x34, 0x55), (0x1C, 15),
                         (0x04, 0xFFFF), (0x38, 0x66, 0x77)))
    regs(qt, NNA, {0x08: 1 << 9, 0x10: 1, 0x44: li, 0x1C: 3})
    check('fy10p: nna: done, and only that', wait_reg(qt, NNA + 4, 1 << 9),
          1 << 9)
    check('fy10p: nna: every packet taken',
          [qt.readl(NNA + a) for a in (0x20, 0x2C, 0x34, 0x38, 0x3C)],
          [1, 4, 0x55, 0x66, 0x77])


def nals(unit):
    """Where each NAL's bytes are in an access unit: after its start code."""
    at, i = [], unit.find(b'\0\0\1')
    while i >= 0:
        n = unit.find(b'\0\0\1', i + 3)
        end = len(unit) if n < 0 else n - (unit[n - 1] == 0)
        at.append((i + 3, end))
        i = n
    return at


def test_vdu2(qt, h264, w, h, comp, frames=6):
    """FY10P's slice decoder, as vdu.ko drives it: a start a slice."""
    what = 'fy10p: %s %dx%d%s: ' % ('H.264' if h264 else 'H.265', w, h,
                                    ', compressed' if comp else '')
    enc = ['-c:v', 'libx264', '-profile:v', 'main', '-x264-params',
           'slices=2:sliced-threads=0:keyint=4'] if h264 else \
          ['-c:v', 'libx265', '-x265-params', 'log-level=none:keyint=4']
    fmt = 'h264' if h264 else 'hevc'
    stream = ffmpeg('-f', 'lavfi', '-i', 'testsrc2=s=%dx%d:r=25' % (w, h),
                    '-frames:v', str(frames), '-pix_fmt', 'yuv420p', *enc,
                    '-tune', 'zerolatency', '-preset', 'veryfast', '-f', fmt,
                    '-')
    want = ffmpeg('-f', fmt, '-i', '-', '-pix_fmt', 'nv12', '-f', 'rawvideo',
                  '-', data=stream)
    # one unit: up to the slice that starts the next picture
    units, cur = [], b''
    for u in access_units(stream, not h264):
        a, _ = nals(u)[-1]
        # first_mb_in_slice or first_slice_segment_in_pic_flag
        if u[a + (1 if h264 else 2)] & 0x80 and cur:
            units.append(cur)
            cur = b''
        cur += u
    units.append(cur)
    check(what + 'the test stream', len(units), frames)
    ring, bufs = MEDIA + 0x10000, MEDIA + 0x1000000
    pitch = (w + 15) & ~15 if comp else (w + 63) & ~63
    unit = 16 if h264 else 64
    wb, hb = -(-w // unit), -(-h // unit)
    size, pos, good, lasts, ints = pitch * h * 2, ring, [], [], set()
    regs(qt, VDU2, {0x08: 3, 0x14: 0x7F})
    for n, u in enumerate(units):
        qt.write(pos, u + bytes(64))        # no other stream's in between
        buf = bufs + (n % 4) * size
        ref = bufs + ((n - 1) % 4) * size
        for a, b in nals(u):
            typ = u[a] & 0x1F if h264 else u[a] >> 1 & 0x3F
            if not (typ in (1, 5) if h264 else typ < 32):
                continue
            intra = typ == 5 if h264 else typ >= 16
            at = pos + a
            # emulation prevention does not count
            clean = u[a:b].replace(b'\0\0\3', b'\0\0')
            regs(qt, VDU2, {
                0x100: (1 if h264 else 0) | (0 if intra else 1 << 4) |
                (1 << 7 | 1 << 9 if comp else 1 << 8),
                0x104: h << 16 | w, 0x108: len(clean), 0x10C: wb * hb,
                0x118: 0 if h264 else 2 << 24,
                0x144: buf >> 4, 0x148: buf + pitch * h >> 4,
                0x14C: buf >> 4, 0x150: buf + pitch * h >> 4,
                0x160: 1 << 31 | (b - a) + 0x400 + (at & 15),
                0x164: 1 << 31 | (at & 15), 0x16C: at >> 4,
                0x1400: 0 if intra else ref >> 4, 0x38: 1})
            ints.add(wait_reg(qt, VDU2 + 0x10, 1))
            raw = qt.readl(VDU2 + 0x1C)
            qt.writel(VDU2 + 0x18, raw)
            ints.add(qt.readl(VDU2 + 0x10))
        last = qt.readl(VDU2 + 0x20)
        lasts.append((last & 0xFF, last >> 8 & 0xFF))
        y, c = qt.read(buf, pitch * h), qt.read(buf + pitch * h,
                                                pitch * h // 2)
        got = b''.join(y[k * pitch:k * pitch + w] for k in range(h)) + \
            b''.join(c[k * pitch:k * pitch + w] for k in range(h // 2))
        f = w * h * 3 // 2
        good.append(got == want[n * f:n * f + f])
        pos += len(u) + 64
    check(what + 'every picture as ffmpeg decodes it', good, [True] * frames)
    check(what + 'the last block', lasts, [(wb - 1, hb - 1)] * frames)
    check(what + 'its interrupt, and clear', ints, {0, 1})
    qt.writel(VDU2 + 0x28, 0xA001)
    check(what + 'the picture is whole', qt.readl(VDU2 + 0x70) >> 28, 3)
    qt.writel(VDU2 + 0x28, 0)


def test_vpu2(qt):
    """FY10P's scaler started from its registers, with a mask, a mosaic, a
    16-bit and a palette overlay on a grey ramp."""
    w, h, VPU = 64, 48, ENCODERS['fy10p'][1]
    src, dst, osd = MEDIA, MEDIA + 0x10000, MEDIA + 0x20000
    y = bytes(16 + 2 * x + r for r in range(h) for x in range(w))
    qt.write(src, y + b'\x80' * (w * h // 2))
    qt.write(osd, struct.pack('<4H', 0xFFFF, 0x7FFF, 0x8000, 0xFFFF) * 2)
    qt.write(osd + 0x100, b'\x02\x02')          # 1 bit a pixel
    words = {off: 0 for r in (range(0x500, 0x544, 4),
                              range(0x3400, 0x3600, 4)) for off in r}
    words.update({
        0x0A0: 1 << 1 | 1 << 10 | 1 << 26 | 1 << 16 | 1 << 21, 0x0A4: 0,
        0x0A8: 0, 0x120: 0, 0x0B0: (h - 1) << 16 | (w - 1), 0x0B4: w << 16,
        0x0B8: w << 16, 0x0BC: src, 0x0FC: src + w * h,
        0x384: w - 1, 0x388: w - 1, 0x38C: h - 1, 0x390: h - 1, 0x394: 0,
        0x3A0: 0, 0x3AC: 1 << 20, 0x3B4: 1 << 20,
        0x7B0: dst, 0x7B4: w << 16, 0x7B8: dst + w * h, 0x7BC: w << 16,
        # mask 0, x 32 to 40, y 0 to 8, luma 0xA0
        0x500: 1 | 0xA << 16 | 8 << 20 | 8 << 24, 0x504: 20 << 16 | 16,
        0x508: 4 << 16,
        # ARGB1555, 4 x 2 at 8, 16
        0x3400: 1 << 30 | 4 << 24 | 8, 0x3404: 2 << 24, 0x3408: osd,
        0x340C: 1 << 16 | 3, 0x3410: 16 << 16 | 8,
        # a palette's two colours, 2 x 2 at 20, 16
        0x3420: 1 << 30 | 1, 0x3428: osd + 0x100, 0x342C: 1 << 16 | 1,
        0x3430: 16 << 16 | 20, 0x3000: 0, 0x3004: 0xFFFFFFFF})
    regs(qt, VPU, {0x0C: 1, 0x08: 0xFFFFFFFF, **words, 0x04: 1})
    check('fy10p: vpu: started from its registers',
          wait_reg(qt, VPU + 8, 1) & 1, 1)
    qt.writel(VPU + 8, 0xFFFFFFFF)
    want = bytearray(y)
    for r in range(8):
        want[r * w + 32:r * w + 40] = b'\xa0' * 8
    for r in (16, 17):
        for x, v in ((8, 235), (10, 16), (11, 235), (21, 235)):
            want[r * w + x] = v
    check('fy10p: vpu: a mask and two overlays', qt.read(dst, w * h),
          bytes(want))
    # the same mask as a mosaic: each 16 x 16 block's first pixel
    regs(qt, VPU, {0x0A0: 1 << 1 | 1 << 10 | 1 << 26 | 1 << 16,
                   0x500: 1 | 1 << 8, 0x04: 1})
    wait_reg(qt, VPU + 8, 1)
    want = bytearray(y)
    for r in range(8):
        want[r * w + 32:r * w + 40] = y[32:33] * 8
    check('fy10p: vpu: a mosaic', qt.read(dst, w * h), bytes(want))
    qt.writel(VPU + 8, 0xFFFFFFFF)


def decodes(qemu, dev):
    """Whether the decoder was built with libavcodec."""
    out = subprocess.run([qemu, '-M', 'none', '-device', dev + ',help'],
                         capture_output=True, text=True).stdout
    return any('libavcodec=' in line and 'read-only, on:' in line
               for line in out.splitlines())


def test_picture(qt, w, h, pitch):
    """A picture in memory for the display, where nothing decodes one."""
    pic = ffmpeg('-f', 'lavfi', '-i', 'testsrc2=s=%dx%d' % (w, h),
                 '-frames:v', '1', '-pix_fmt', 'nv12', '-f', 'rawvideo', '-')
    rows = b''.join(pic[k * w:(k + 1) * w].ljust(pitch, b'\0')
                    for k in range(h * 3 // 2))
    qt.write(MEDIA, rows)
    return MEDIA, MEDIA + pitch * h, pitch


def test_media_fy10p(qemu, tmp):
    global MEDIA
    MEDIA = 0x50000000
    qt, qmp = machine(qemu, 'fy10p', tmp)
    test_small_fy10p(qt, qmp)
    test_bgm3(qt)
    test_nna(qt)
    test_vpu2(qt)
    check('fy10p: jpeg: its bus is idle', qt.readl(0x24000014) >> 17 & 1, 1)
    if not shutil.which('ffmpeg'):
        print('skip fy10p: the decoder and the encoders: no ffmpeg')
    else:
        if decodes(qemu, 'mc-vdu2'):
            test_vdu2(qt, True, 320, 176, False)
            test_vdu2(qt, False, 256, 128, True)
        else:
            print('skip fy10p: the decoder: built without libavcodec')
        test_encoders(qt, 'fy10p')
    qt.close()


def test_media(qemu, tmp):
    qt, qmp = machine(qemu, 'fy01', tmp, [
        '-global', 'mc-i2s.out-wav=' + os.path.join(tmp, 'out')])
    test_small_fy01(qt, qmp)
    test_vppu(qt)
    test_hdmi(qt)
    played = test_i2s(qt)
    test_bgm(qt)
    if not shutil.which('ffmpeg'):
        print('skip fy01: the decoder and the display: no ffmpeg')
    else:
        if decodes(qemu, 'mc-vdu'):
            vdu = Vdu(qt)
            test_vdu(qt, vdu, 0, 2, 640, 360)
            test_vou(qt, qmp, tmp, *test_vdu(qt, vdu, 1, 0, 320, 180))
            test_vdu_buffers(qt, vdu, 0, 2)
        else:
            print('skip fy01: the decoder: built without libavcodec')
            test_vou(qt, qmp, tmp, *test_picture(qt, 320, 180, 320))
        test_encoders(qt, 'fy01')
    qt.close()
    with open(os.path.join(tmp, 'out-i2s3.wav'), 'rb') as f:
        wav = f.read()
    check('fy01: i2s: the file: 48 kHz, 32 bits, what was played',
          struct.unpack('<HI', wav[22:28]) + (wav[34], played[:4096] in wav),
          (2, 48000, 32, True))


def main():
    root = os.path.join(os.path.dirname(os.path.abspath(__file__)), '../..')
    ap = argparse.ArgumentParser()
    ap.add_argument('--qemu', default=os.path.join(
        root, 'qemu-src/build/qemu-system-arm'))
    qemu = ap.parse_args().qemu
    with tempfile.TemporaryDirectory() as tmp:
        for m in ('fy01', 'fy10p'):
            test_nor(qemu, m, tmp)
            test_nand(qemu, m, tmp)
            test_uart_dma(qemu, m, tmp)
            test_devices(qemu, m)
            test_smp(qemu, m, tmp)
        test_media(qemu, tmp)
        test_media_fy10p(qemu, tmp)
    print('%s: %d failure(s)' % ('FAIL' if failures else 'PASS', failures))
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
