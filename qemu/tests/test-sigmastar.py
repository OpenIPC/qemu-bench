#!/usr/bin/env python3
"""Register-level checks of the SigmaStar infinity2m models, no guest needed.

QEMU runs the ssr621q machine under qtest and this script plays the vendor
IPL, U-Boot and kernel drivers (docs/sigmastar.md):

  - the mask ROM: the IPL is staged in IMI and the ROM stub at 0 ends in a
    jump to it;
  - sstar-riu: storage with byte lanes, the MIU / l3bridge / UTMI status
    bits, the bond strap and chip ID;
  - sstar-timer: timer 0 counts the 12 MHz crystal, its high half latched
    by a low read; timer 1 expiring into the main-intc FIQ status;
  - sstar-uart: a byte reaches the backend, USR reads idle;
  - sstar-fsp: RDID and READ through the FSP, WREN+SE+RDSR as three
    commands, a page programmed from DRAM through BDMA and the FSP's outside
    buffer, all written back to the image and seen in the XIU window;
  - sstar-bdma: SPI to DRAM;
  - sstar-emac: MDIO through the RIU view's 16-bit halves, the MAC address
    in both views, a frame sent with TAR/TCR captured on the netdev;
  - sstar-uhc: EHCI capability registers through the halves, a USB
    keyboard on the root port;
  - SATA: the AHCI capability registers, a disk on port 0;
  - mstar-ge reads idle; mstar-disp latches vsync and clears it on W1C,
    and shows a MOP window cropped at even and odd ADDR16 offsets;
  - outside qtest: machine state migrates to a file and back, and a
    file-backed flash blocks migration.

and then the msc313e (infinity3) machine: the ROM stages the IPL from NOR
0x4000, the chip ID, the IPL's "[HSD] IP Reset Switch" acknowledge,
sstar-rtc (latch, load, count, alarm), the VIP gamma SRAM ports, the JPEG
encoder (Q table port, the stale start the reset cancels, a scan into DRAM
ending in EOI with its size and interrupt), the H.265 encoder (a frame
from its trigger to swreg1 = IRQ | FRAME_RDY, the size in swreg9, the
interrupt and its mask, IDR then TRAIL_R NALs in DRAM), sstar-i3-gpio (pad
levels in and out, the SAR ADC, PM-sleep edges cascaded into MS_IRQ 2 with
mask and ack, daynight= through qom-set), sstar-i3-bach (capture and
playback levels, TRIG, the period and XRUN interrupts on MS_IRQ 42 rising
and falling as the ISR masks them) and the ISP pipeline (a JX-F22 exposure
set over MIIC1 into AE/AWB block statistics that scale with it, WB gains
that neutralise the logo's white in the scaler's NV12 output, a gamma table
through the menuload, the test pattern with the ISP off).

Then the infinity6 dies (ssc325, ssc337, ssc338q, ssc377): chip IDs and boot
straps, the MIU BIST's pattern in DRAM, the I6E MMU, the I6E FSP following
the bond, and card detect as an input pad; SPI NAND in place of the NOR.
On ssc337 BDMA1 at its own 16-register spacing, and mi_ao's playback
reader: TRIG and the level, its drain rate, RD_UNDERRUN and RD_EMPTY on
MS_IRQ 42 as the ISR masks and clears them.

Ifliegen (ssc034a, ssc034b): the bond defaults, the GIC-400 and its 224
interrupts, a timer on a level MS_IRQ line, the URDMA TX FIFO, the AES and
RSA reset-done bits, CPU1 started Secure by TF-A's smpctrl wake; both SD
slots with their card-detect pads and a write by auto-trigger, and the
encoder firmware's start, command handshake and an encode command
through its ring to a result block and an H.265 stream.

Mercury6 (ssc359g): the VIF's frame start and its end of active lines as
two interrupts, the scaler's write DMA (kick, crop, 2:1), and the LDC's
warp map: a block's DELTA table moves it by dx/16 and dy/16 pixels.

infinity6c's IPU (ssc378de): a small network in the format of SigmaStar's
compiler, written and worked out here, run by a job, and damaged ones.
infinity6e's (ssc30kq): the same in its file, by requests to the firmware.
Ifado's (ssc373, ssc375): the same in its own file, a detector down to its
list of boxes.

Ifado (ssc373, ssc375): chip ID, bond and card detect, the SAR ADC,
AES against FIPS-197
and SP 800-38A, SHA-256, the random numbers, an SPI master's transfer, a
CMDQ list that waits for the scaler, and the IPLs
the mask ROM's stand-in refuses; and the camera path: an SC2337P's
stream-on starts the frames, a scaler port writes one, the 32 x 32 AE grid
follows the exposure, and the encoder's H.264 and H.265 with its picture
type, its scaled-down second output and an output buffer that fills up.

    python3 qemu/tests/test-sigmastar.py [--qemu PATH]
"""
import re
import argparse
import base64
import json
import lzma
import math
import atexit
import os
import random
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import time
import zlib

RIU = 0x1F000000
IMI = 0xA0000000
DDR = 0x20000000
DRAM = 0x20000000
XIU = 0x14000000


def riu(bank, reg):
    return RIU + bank * 0x200 + reg * 4


ISP = riu(0x0008, 0)
FSP = riu(0x0016, 0)
TIMER = riu(0x0030, 0)
BDMA = riu(0x1002, 0)
INTC = riu(0x1009, 0)
UART0 = 0x1F221000
EMAC = 0x1F2A2000
EMAC_X32 = 0x1F343C00
UHC0 = riu(0x1424, 0)
SATA = 0x1F345000
VPU = 0x1F344800
GE = riu(0x1409, 0)
TOP = riu(0x1128, 0)
MOP = riu(0x1405, 0)

IPL_SIZE = 0x200
JEDEC = 0xC22018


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
        self.irqs = []

    def cmd(self, line):
        self.f.write(line + '\n')
        self.f.flush()
        while True:
            r = self.f.readline().strip()
            if r.startswith('IRQ'):
                self.irqs.append(r)
            elif r.startswith(('OK', 'FAIL', 'ERR')):
                return r

    def writel(self, a, v):
        self.cmd('writel 0x%x 0x%x' % (a, v))

    def writew(self, a, v):
        self.cmd('writew 0x%x 0x%x' % (a, v))

    def writeb(self, a, v):
        self.cmd('writeb 0x%x 0x%x' % (a, v))

    def readl(self, a):
        return int(self.cmd('readl 0x%x' % a).split()[1], 16)

    def readw(self, a):
        return int(self.cmd('readw 0x%x' % a).split()[1], 16)

    def readb(self, a):
        return int(self.cmd('readb 0x%x' % a).split()[1], 16)

    def write(self, a, data):
        self.cmd('write 0x%x %d 0x%s' % (a, len(data), data.hex()))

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
    if isinstance(v, bytes):
        return v[:8].hex() + ('...' if len(v) > 8 else '')
    if isinstance(v, (list, tuple)):
        return ' '.join(str(shown(x)) for x in v)
    return hex(v)


def check(what, got, want):
    global failures
    ok = got == want
    failures += not ok
    print('  %s: %s (%s)' % ('PASS' if ok else 'FAIL', what, shown(got)))


def make_image(path):
    """16 MiB: an IPL header and body at 0, a pattern from 0x10000 on."""
    img = bytearray(b'\xFF' * (16 << 20))
    struct.pack_into('<IIHHI', img, 0, 0xEA000002, 0x5F4C5049, IPL_SIZE,
                     0, 0x12345678)
    for i in range(0x10, IPL_SIZE):
        img[i] = i & 0xFF
    for i in range(0x10000, 0x20000):
        img[i] = i * 7 & 0xFF
    open(path, 'wb').write(img)


def test_boot_rom(qt):
    print('mask ROM')
    check('ROM stub: sp, then the table runner',
          [qt.readl(4 * i) for i in range(4)],
          [0xE59FD014, 0xE28F2014, 0xE8B20003, 0xE3500000])
    check('stack in IMI', qt.readl(0x1C), 0xA000D000)
    check('first ROM write: watchdog MAX_PRD_L', qt.readl(0x20), 0x1F006010)
    check('IPL magic in IMI', qt.readl(IMI + 4), 0x5F4C5049)
    check('IPL body in IMI', qt.readl(IMI + 0x1FC), 0xFFFEFDFC)
    check('nothing past the IPL size', qt.readl(IMI + IPL_SIZE), 0)


def test_riu(qt):
    print('sstar-riu')
    a = riu(0x1033, 0x10)
    qt.writew(a, 0x1234)
    qt.writeb(a + 1, 0xAB)
    check('16-bit storage, byte write to the high lane', qt.readw(a), 0xAB34)
    check('bytes 2-3 of a slot are not there', qt.readw(a + 2), 0)
    check('MIU init done', qt.readw(riu(0x1012, 0x00)) & 0x8000, 0x8000)
    check('MIU BIST done', qt.readw(riu(0x1012, 0x70)) & 0x8000, 0x8000)
    check('l3bridge flush done', qt.readw(riu(0x1022, 0x10)) & 0x1000,
          0x1000)
    check('bond strap', qt.readw(riu(0x101E, 0x48)), 0x1B)  # SSR621Q
    check('chip ID', qt.readw(riu(0x001E, 0x00)), 0xF0)
    check('UTMI calibration done', qt.readw(riu(0x1425, 0x1E)) & 2, 2)
    check('clkgen reset value', qt.readw(riu(0x1038, 0x33)), 0x1101)


def test_timer(qt):
    print('sstar-timer + sstar-intc')
    t0 = TIMER + 0x40
    qt.writew(t0 + 0x00, 0)
    qt.writew(t0 + 0x08, 0xFFFF)
    qt.writew(t0 + 0x0C, 0xFFFF)
    qt.writew(t0 + 0x00, 1)
    qt.step(10000000)                               # 10 ms
    lo = qt.readw(t0 + 0x10)
    hi = qt.readw(t0 + 0x14)
    check('12 MHz: 120000 ticks in 10 ms', (hi << 16) | lo, 120000)
    # Timer 1, interrupt enabled, wraps after 12000 ticks (1 ms): MS_FIQ 1.
    t1 = TIMER + 0x80
    qt.writew(INTC + 0x4C * 4, 0xFFFF)              # clear FIQ status
    qt.writew(t1 + 0x08, 11999)
    qt.writew(t1 + 0x0C, 0)
    qt.writew(t1 + 0x00, 0x101)
    check('not expired yet', qt.readw(INTC + 0x4C * 4) & 2, 0)
    qt.step(1500000)
    check('timer 1 latched in the FIQ status', qt.readw(INTC + 0x4C * 4) & 2,
          2)
    qt.writew(INTC + 0x4C * 4, 2)
    check('write 1 clears it', qt.readw(INTC + 0x4C * 4) & 2, 0)
    check('IRQ lines come out masked', qt.readw(INTC + 0x54 * 4), 0xFFFF)


def test_uart(qt, out):
    print('sstar-uart')
    check('USR: TX FIFO empty, not full', qt.readb(UART0 + 0x38), 0x06)
    qt.writeb(UART0, ord('S'))
    time.sleep(0.2)
    check('byte reached the backend', open(out, 'rb').read(), b'S')


def fsp_run(qt, wbytes, wsizes, rsizes, out=None):
    for i in range(0, 10, 2):
        lo = wbytes[i] if i < len(wbytes) else 0
        hi = wbytes[i + 1] if i + 1 < len(wbytes) else 0
        qt.writew(FSP + (0x60 + i // 2) * 4, lo | (hi << 8))
    qt.writew(FSP + 0x6A * 4, wsizes[0] | (wsizes[1] << 4) | (wsizes[2] << 8))
    qt.writew(FSP + 0x6B * 4, rsizes[0] | (rsizes[1] << 4) | (rsizes[2] << 8))
    ctrl = 0x7 | (0x8000 if wsizes[1] else 0) | (0x4000 if wsizes[2] else 0)
    qt.writew(FSP + 0x6C * 4, ctrl)
    if out:
        qt.writew(FSP + 0x78 * 4, out[0])
        qt.writew(FSP + 0x79 * 4, 0x1000 | (1 << 8) | out[1])
    qt.writew(FSP + 0x6D * 4, 1)
    done = qt.readw(FSP + 0x6E * 4) & 1
    qt.writew(FSP + 0x6F * 4, 1)
    qt.writew(FSP + 0x78 * 4, 0)
    qt.writew(FSP + 0x79 * 4, 0)
    rbf = []
    for i in range(10):
        w = qt.readw(FSP + (0x65 + i // 2) * 4)
        rbf.append(w >> 8 if i & 1 else w & 0xFF)
    return done, rbf


def bdma_run(qt, ch, path, src, dst, size, misc=0):
    b = BDMA + ch * 0x80
    qt.writew(b + 0x02 * 4, path)
    qt.writew(b + 0x03 * 4, misc)
    qt.writew(b + 0x04 * 4, src & 0xFFFF)
    qt.writew(b + 0x05 * 4, src >> 16)
    qt.writew(b + 0x06 * 4, dst & 0xFFFF)
    qt.writew(b + 0x07 * 4, dst >> 16)
    qt.writew(b + 0x08 * 4, size & 0xFFFF)
    qt.writew(b + 0x09 * 4, size >> 16)
    qt.writew(b + 0x00 * 4, 1)
    st = qt.readw(b + 0x01 * 4)
    qt.writew(b + 0x01 * 4, 8)
    return st


def test_flash(qt, path):
    print('sstar-fsp + sstar-bdma')
    done, rbf = fsp_run(qt, [0x9F], (1, 0, 0), (3, 0, 0))
    check('FSP done', done, 1)
    check('RDID', (rbf[0] << 16) | (rbf[1] << 8) | rbf[2], JEDEC)
    done, rbf = fsp_run(qt, [0x03, 0x01, 0x00, 0x10], (4, 0, 0), (4, 0, 0))
    check('READ 0x10010', rbf[:4], [0x10010 * 7 + i * 7 & 0xFF
                                     for i in range(4)])
    check('XIU window', qt.readl(XIU + 0x10010),
          int.from_bytes(bytes(rbf[:4]), 'little'))
    # BDMA SPI -> DRAM (bus address 0x100000)
    st = bdma_run(qt, 0, 0x0005, 0x10000, 0x100000, 0x40)
    check('BDMA done', st & 8, 8)
    check('SPI -> DRAM copied', qt.readl(DRAM + 0x100000 + 4),
          int.from_bytes(bytes(0x10004 * 7 + i * 7 & 0xFF for i in range(4)),
                         'little'))
    # Sector erase at 0x11000: WREN; SE a2 a1 a0; RDSR
    done, rbf = fsp_run(qt, [0x06, 0x20, 0x01, 0x10, 0x00, 0x05],
                        (1, 4, 1), (0, 0, 1))
    check('erase: RDSR after it, WIP and WEL clear', rbf[0] & 3, 0)
    check('erased in the XIU window', qt.readl(XIU + 0x11000), 0xFFFFFFFF)
    # Page program from DRAM: BDMA MIU -> FSP outside buffer, then
    # WREN; PP a2 a1 a0 <outside>; RDSR (U-Boot's HAL_FSP_Write_BDMA).
    for i in range(4):
        qt.writel(DRAM + 0x200000 + 4 * i, 0xC0DE0000 + i)
    st = bdma_run(qt, 0, 0x2B40, 0x200000, 0, 16)
    check('BDMA MIU -> FSP done', st & 8, 8)
    fsp_run(qt, [0x06, 0x02, 0x01, 0x10, 0x00, 0x00, 0x05],
            (1, 5, 1), (0, 0, 1), out=(16, 5))
    check('programmed, XIU window', qt.readl(XIU + 0x11004), 0xC0DE0001)
    data = open(path, 'rb').read()
    check('erase written back', data[0x11010:0x11014], b'\xFF' * 4)
    check('program written back', data[0x11000:0x11004],
          struct.pack('<I', 0xC0DE0000))


def emac_riu_write(qt, g, v):
    qt.writew(EMAC + 2 * g, v & 0xFFFF)
    qt.writew(EMAC + 2 * g + 4, v >> 16)


def test_emac(qt, pcap):
    print('sstar-emac')
    qt.writew(EMAC + 0x00, 0x10)                    # CTL: MDIO enable
    emac_riu_write(qt, 0x34, 0x60020000 | (1 << 18))    # read PHY 0 reg 1
    check('MDIO idle (SR bit 2)', qt.readw(EMAC + 2 * 0x08) & 4, 4)
    check('BMSR: link up, autoneg done', qt.readw(EMAC + 2 * 0x34), 0x786D)
    check('same PHY at 0x1F006200', qt.readw(0x1F006204), 0x786D)
    emac_riu_write(qt, 0x34, 0x60020000 | (1 << 23) | (1 << 18))
    check('no PHY at address 1', qt.readw(EMAC + 2 * 0x34), 0xFFFF)
    emac_riu_write(qt, 0x98, 0x3F0B0000)
    check('SA1 written in the RIU view, read in X32',
          qt.readl(EMAC_X32 + 2 * 0x98), 0x3F0B0000)
    check('TSR: TX free', qt.readl(EMAC_X32 + 2 * 0x14), 0x1F98)
    frame = bytes.fromhex('ffffffffffff000b3f000001' '0806') + bytes(46)
    for i in range(0, len(frame), 4):
        qt.writel(DRAM + 0x300000 + i,
                  int.from_bytes(frame[i:i + 4], 'little'))
    qt.writel(EMAC_X32 + 2 * 0x00, 0x0C)            # RE | TE
    qt.writel(EMAC_X32 + 2 * 0x0C, 0x300000)        # TAR, bus address
    qt.writel(EMAC_X32 + 2 * 0x10, len(frame))      # TCR sends
    time.sleep(0.3)
    data = open(pcap, 'rb').read()
    check('frame on the wire', data[-len(frame):], frame)
    check('one frame sent, and the count clears on read',
          [qt.readl(EMAC_X32 + 2 * 0x40) for _ in range(2)], [1, 0])


def test_uhc(qt):
    print('sstar-uhc')
    check('CAPLENGTH', qt.readw(UHC0) & 0xFF, 0x10)
    check('HCIVERSION (high half)', qt.readw(UHC0 + 4), 0x0100)
    check('HCSPARAMS: one port', qt.readw(UHC0 + 8) & 0xF, 1)
    portsc = qt.readw(UHC0 + 2 * 0x30)
    check('PORTSC: the keyboard is connected', portsc & 1, 1)
    check('bmcs: high speed', (qt.readw(UHC0 + 2 * 0x40) >> 9) & 3, 2)
    # USBCMD run, through the halves; USBSTS no longer halted.
    qt.writew(UHC0 + 2 * 0x10, 1)
    qt.writew(UHC0 + 2 * 0x10 + 4, 0x0008)
    check('USBCMD reads back', qt.readw(UHC0 + 2 * 0x10) & 1, 1)
    check('USBSTS: running', qt.readw(UHC0 + 2 * 0x14) & 0x1000, 0)
    # A lone low half (U-Boot's stack writes them) lands at once.
    qt.writew(UHC0 + 2 * 0x10, 0)
    check('lone low-half write stops it', qt.readw(UHC0 + 2 * 0x14) & 0x1000,
          0x1000)


def test_sata(qt):
    print('SATA (sysbus-ahci)')
    cap = qt.readl(SATA)
    check('CAP: one port', cap & 0x1F, 0)
    check('PI: port 0', qt.readl(SATA + 0x0C), 1)
    check('port 0 SStatus: the disk is there, PHY up',
          qt.readl(SATA + 0x100 + 0x28) & 0xF, 3)


def test_display(qt):
    print('mstar-ge + mstar-disp')
    check('GE idle, command queue free', qt.readw(GE + 0x1C), 0xF880)
    qt.writew(TOP + 0x0C, 0)                        # unmask vsync
    qt.step(20000000)
    check('vsync latched', qt.readw(TOP + 0x08) & 8, 8)
    qt.writew(TOP + 0x08, 8)
    check('W1C clears it', qt.readw(TOP + 0x08) & 8, 0)
    # MOP vsync, INT_IRQ_DISP0 (SPI 52, MS_IRQ 20): the flag is the line
    check('MOP vsync masked from reset', qt.readw(MOP + 0x30) & 1, 1)
    check('nothing latched while masked',
          (qt.readw(MOP + 0x08) & 1, intc_raw(qt, 20)), (0, 0))
    qt.writew(MOP + 0x30, 0)                        # MHAL_DISP_EnableDevIrq
    qt.step(20000000)
    check('MOP vsync latched, the line up',
          (qt.readw(MOP + 0x08) & 1, intc_raw(qt, 20)), (1, 1))
    qt.writew(MOP + 0x30, 1)                        # the HAL's ack: mask,
    qt.writew(MOP + 0x30, 0)                        # unmask
    check('the ack drops flag and line until the next frame',
          (qt.readw(MOP + 0x08) & 1, intc_raw(qt, 20)), (0, 0))
    qt.step(20000000)
    check('and the next frame raises them again',
          (qt.readw(MOP + 0x08) & 1, intc_raw(qt, 20)), (1, 1))
    qt.writew(MOP + 0x30, 1)


def screendump(qt, mon, name):
    """The console as (width, height, RGB bytes), through the monitor."""
    ppm = os.path.join(qt.dir, name)
    c = socket.socket(socket.AF_UNIX)
    c.connect(mon)
    c.sendall(('screendump %s\n' % ppm).encode())
    data = b''
    for i in range(50):
        if os.path.exists(ppm):
            data = open(ppm, 'rb').read()
            hdr = data.split(b'\n', 3)
            if len(hdr) == 4:
                w, h = map(int, hdr[1].split())
                if len(hdr[3]) >= w * h * 3:
                    c.close()
                    return w, h, hdr[3]
        time.sleep(0.1)
    c.close()
    raise RuntimeError('no screendump in ' + ppm)


def test_mop_crop(qt, mon):
    print('mstar-disp: MOP window crop (ADDR16)')
    # One 16x2 NV12 window, nothing else on: the console is the window.
    # Luma 128; every chroma pair Cb 0x40, Cr 0xc0 (red, little blue).
    Y, C = 0x100000, 0x101000                       # DRAM offsets
    qt.write(DRAM + Y, bytes([128]) * 64)
    qt.write(DRAM + C, bytes([0x40, 0xc0]) * 32)
    w0 = MOP + 0x200
    for reg, v in ((0x08, Y >> 4 & 0xffff), (0x0c, Y >> 20),
                   (0x10, C >> 4 & 0xffff), (0x14, C >> 20),
                   (0x18, 0), (0x1c, 15), (0x20, 0), (0x24, 1),
                   (0x28, 2), (0x2c, 15), (0x30, 1),     # pitch 32, 16x2
                   (0x34, 0x1000), (0x38, 0x1000), (0x00, 1)):
        qt.writew(w0 + reg, v)
    for xoff in (0, 1, 2, 15):
        # mi_disp's crop: x & 15 in ADDR16, the rest in the addresses
        # (left at the pair the crop starts in, which the hardware does).
        qt.writew(w0 + 0x04, xoff << 9)
        w, h, px = screendump(qt, mon, 'mop%d.ppm' % xoff)
        first, last = px[0:3], px[(w - 1) * 3:w * 3]
        check('crop x+%d: %dx%d, Cb and Cr in place, first and last pixel'
              % (xoff, w, h),
              [p[0] > 200 and p[2] < 40 for p in (first, last)], [True] * 2)
    qt.writew(w0, 0)


def vpu_cmd(qt, cmd, inst=None, opt=None):
    """Issue a WAVE5 command; return RET_SUCCESS."""
    if inst is not None:
        qt.writel(VPU + 0x110, inst)
    if opt is not None:
        qt.writel(VPU + 0x104, opt)
    qt.writel(VPU + 0x70, 1)                        # BUSY_STATUS
    qt.writel(VPU + 0x100, cmd)
    qt.writel(VPU + 0x38, 1)                        # HOST_INT_REQ
    check('command 0x%x: not busy after' % cmd, qt.readl(VPU + 0x70), 0)
    return qt.readl(VPU + 0x108)


def test_vpu(qt):
    print('sstar-vpu')
    qt.writel(VPU + 0x20, 0xFE14)                   # FIO read, bus status
    check('FIO ready', qt.readl(VPU + 0x20) >> 31, 1)
    check('backbone bus idle', qt.readl(VPU + 0x24), 0x3F)
    check('firmware not running', qt.readl(VPU + 0x04), 0)
    qt.writel(VPU + 0x100, 1)                       # INIT_VPU
    qt.writel(VPU + 0x6C, 1)                        # REMAP_CORE_START
    check('INIT_VPU done', (qt.readl(VPU + 0x70), qt.readl(VPU + 0x108)),
          (0, 1))
    check('firmware running', qt.readl(VPU + 0x04) != 0, True)
    check('GET_VPU_INFO', vpu_cmd(qt, 0x4000, opt=0), 1)
    check('decoders: AVC and HEVC', qt.readl(VPU + 0x128), 0x0C)
    check('product name', qt.readl(VPU + 0x11C), 0x57353131)
    qt.writel(VPU + 0x48, 0x8940)                   # VINT_ENABLE, as mi_vdec
    # a ring QEMU would have to copy gigabytes out of: refused
    qt.writel(VPU + 0x11C, 0)
    qt.writel(VPU + 0x120, 0xFFFFFFFF)
    check('CREATE_INSTANCE: 4 GiB ring refused',
          vpu_cmd(qt, 0x08, inst=0x20000), 0)
    BS, BS_SIZE = 0x400000, 0x100000
    qt.writel(VPU + 0x11C, BS)
    qt.writel(VPU + 0x120, BS_SIZE)
    check('CREATE_INSTANCE, H.264', vpu_cmd(qt, 0x08, inst=0x20000), 1)
    # INIT_SEQ on an empty ring: queued, done from the timer
    qt.writel(VPU + 0x118, BS)
    qt.writel(VPU + 0x11C, BS)
    qt.writel(VPU + 0x120, 0x80000001)
    check('INIT_SEQ queued', vpu_cmd(qt, 0x40, inst=0x20000, opt=1), 1)
    check('instance queue: 1', (qt.readl(VPU + 0x1F4) >> 16) & 0xFF, 1)
    check('no interrupt yet', qt.readl(VPU + 0x44), 0)
    qt.step(10000000)
    check('done: INIT_SEQ reason, instance 0 in QUEUE_CMD_DONE_INST',
          (qt.readl(VPU + 0x44), qt.readl(VPU + 0x4C), qt.readl(VPU + 0x1E8)),
          (1, 0x40, 1))
    qt.writel(VPU + 0x1E8, 0)
    qt.writel(VPU + 0x34, 0x40)                     # VINT_REASON_CLR
    qt.writel(VPU + 0x3C, 1)                        # VINT_CLEAR
    check('interrupt cleared', qt.readl(VPU + 0x44), 0)
    check('GET_RESULT', vpu_cmd(qt, 0x4000, inst=0x20000, opt=2), 1)
    check('empty ring: no sequence', qt.readl(VPU + 0x1DC), 0)
    check('a second GET_RESULT: not ready',
          (vpu_cmd(qt, 0x4000, inst=0x20000, opt=2), qt.readl(VPU + 0x10C)),
          (0, 0x800))
    vpu_decode(qt, BS)


def vpu_decode(qt, bs):
    """Decode the fake camera's first picture, if libavcodec is built in."""
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(
        __file__)), '../../qemu-boot'))
    import importlib
    sys.dont_write_bytecode = True
    cam = importlib.import_module('fake-ipcam')
    pat = cam.H264Pattern(64, 48)
    idr, p1 = pat.picture()[0], pat.picture()[0]
    stream = idr + p1
    stream += bytes(-len(stream) % 4)
    for i in range(0, len(stream), 4):
        qt.writel(DRAM + bs + i, int.from_bytes(stream[i:i + 4], 'little'))
    qt.writel(VPU + 0x118, bs)
    qt.writel(VPU + 0x11C, bs + len(idr))
    qt.writel(VPU + 0x120, 0x80000001)
    vpu_cmd(qt, 0x40, inst=0x20000, opt=1)
    qt.step(10000000)
    qt.writel(VPU + 0x1E8, 0)
    vpu_cmd(qt, 0x4000, inst=0x20000, opt=2)
    if not qt.readl(VPU + 0x1DC):
        print('  decoding skipped: built without libavcodec')
        return
    check('sequence: 64x48', qt.readl(VPU + 0x14C), (64 << 16) | 48)
    # SET_FB, the compressed group: three buffers (only counted)
    qt.writel(VPU + 0x118, 0)
    qt.writel(VPU + 0x120, 2)
    check('SET_FB', vpu_cmd(qt, 0x80, inst=0x20000, opt=0x18), 1)
    # Two DEC_PICs: the host's chunks need not be pictures.  The first
    # holds half the IDR, the second its rest and the next picture's start.
    OUT, VLC = 0x600000, 0x5F0000
    half = len(idr) // 2

    def dec_pic(wr):
        qt.writel(VPU + 0x11C, bs + wr)
        qt.writel(VPU + 0x120, 0x80000001)
        qt.writel(VPU + 0x150, 0x8221)
        qt.writel(VPU + 0x154, (32 << 16) | 24)
        qt.writel(VPU + 0x158, OUT)
        qt.writel(VPU + 0x15C, OUT + 32 * 24)
        qt.writel(VPU + 0x164, 32)
        qt.writel(VPU + 0x168, VLC)
        check('DEC_PIC queued', vpu_cmd(qt, 0x100, inst=0x20000, opt=0), 1)
        qt.step(10000000)
        qt.writel(VPU + 0x1E8, 0)
        vpu_cmd(qt, 0x4000, inst=0x20000, opt=2)

    dec_pic(half)
    check('half a picture: nothing decoded, black shown',
          (qt.readl(VPU + 0x170), qt.readl(VPU + 0x174),
           qt.readb(DRAM + OUT)), (0xFFFFFFFE, 0, 16))
    check('done: instance index in 0x1FC', qt.readl(VPU + 0x1FC), 0)
    dec_pic(len(stream))
    check('the IDR, once the next picture starts: decoded, displayed',
          (qt.readl(VPU + 0x170), qt.readl(VPU + 0x174)), (0, 0))
    check('picture: IDR', qt.readl(VPU + 0x160), (5 << 4) | 1)
    check('output buffer and VLC buffer given back',
          (qt.readl(VPU + 0x188), qt.readl(VPU + 0x1A0)), (OUT, VLC))
    # row 5, left of the counter: the first colour bar, Y 235, Cb/Cr 128
    check('NV12 written: luma', qt.readb(DRAM + OUT + 5 * 32), 235)
    check('NV12 written: chroma', qt.readw(DRAM + OUT + 32 * 24 + 2 * 32),
          0x8080)


def make_i3_image(path):
    """8 MiB, blank but for an IPL at 0x4000, where the I3 ROM looks."""
    img = bytearray(b'\xFF' * (8 << 20))
    struct.pack_into('<IIHHI', img, 0x4000, 0xEA000002, 0x5F4C5049,
                     IPL_SIZE, 0, 0x12345678)
    for i in range(0x10, IPL_SIZE):
        img[0x4000 + i] = i & 0xFF
    open(path, 'wb').write(img)


def test_msc313e(qemu, tmp):
    print('msc313e (infinity3)')
    path = os.path.join(tmp, 'i3.bin')
    make_i3_image(path)
    qt = QTest(qemu, 'msc313e,flash-file=' + path, ['-rtc', 'clock=vm'])
    try:
        check('IPL from NOR 0x4000 in IMI', qt.readl(IMI + 4), 0x5F4C5049)
        check('its body', qt.readl(IMI + 0x1FC), 0xFFFEFDFC)
        check('chip ID', qt.readw(riu(0x001E, 0x00)), 0xC2)
        for bank in (0x1410, 0x1402):
            a = riu(bank, 0x3F)
            qt.writew(a, 0)
            check('bank 0x%x: IP reset switch low acknowledged' % bank,
                  qt.readw(a) & 0xE, 0xE)
            qt.writew(a, 1)
            check('bank 0x%x: and high' % bank, qt.readw(a) & 0xE, 0)

        rtc = riu(0x0012, 0)
        qt.writew(rtc + 0x0C, 0x5678)               # LOAD_VAL
        qt.writew(rtc + 0x10, 0x1234)
        qt.writew(rtc, 0x0B | 0x20)                 # RSTZ CNT_EN LOAD_EN
        check('RTC: LOAD_EN clears itself', qt.readw(rtc) & 0x08, 0)
        qt.writew(rtc, 0x13 | 0x20)                 # READ_EN
        check('RTC: READ_EN clears itself', qt.readw(rtc) & 0x10, 0)
        check('RTC: the loaded count latched',
              qt.readw(rtc + 0x20) | qt.readw(rtc + 0x24) << 16, 0x12345678)
        qt.step(3 * 10 ** 9)
        qt.writew(rtc, 0x13 | 0x20)
        check('RTC: three seconds later',
              qt.readw(rtc + 0x20) | qt.readw(rtc + 0x24) << 16, 0x1234567B)
        qt.writew(rtc + 0x14, 0x567D)               # MATCH_VAL = now + 2
        qt.writew(rtc + 0x18, 0x1234)
        qt.writew(riu(0x1009, 0x54 + 2), 0)         # unmask MS_IRQ 32-47
        qt.writew(rtc, 0x03)                        # INT_MASK clear
        qt.step(3 * 10 ** 9)
        check('RTC: the alarm reaches GIC SPI 76 (intc IRQ 44)',
              qt.readw(riu(0x1009, 0x5C + 2)) >> 12 & 1, 1)
        qt.writew(rtc, 0x83)                        # INT_CLEAR
        check('RTC: INT_CLEAR drops it',
              qt.readw(riu(0x1009, 0x5C + 2)) >> 12 & 1, 0)

        g = riu(0x1226, 0x40)                       # YUV gamma port
        qt.writew(g + 0x10, 0x0505)                 # V address 5
        qt.writew(g + 0x24, 0x0ABC)                 # V even, odd data
        qt.writew(g + 0x28, 0x0DEF)
        qt.writew(g + 0x04, 0x30)                   # V write enables
        qt.writew(g, (4 << 3) | 4)                  # read V even
        check('YUV gamma SRAM: V even entry reads back',
              qt.readw(g + 0x3C), 0xABC)
        qt.writew(g, (5 << 3) | 4)
        check('and V odd', qt.readw(g + 0x3C), 0xDEF)
        qt.writew(g, (0 << 3) | 4)
        check('Y untouched', qt.readw(g + 0x3C), 0)

        r = riu(0x1211, 0x7D)                       # GM12to10 port
        qt.writew(r + 4, 0x0123)
        qt.writew(r, 0x07 | 3 << 8 | 1 << 11)       # entry 7 of table 3
        qt.writew(r, 0x07 | 3 << 8 | 1 << 12)
        check('RGB gamma SRAM: entry reads back', qt.readw(r + 8), 0x123)
        qt.writew(riu(0x1211, 0x7A), 0x07 | 3 << 8 | 1 << 12)
        check('the other port has its own SRAM', qt.readw(riu(0x1211, 0x7C)),
              0)
        test_i3_gpio(qt)
        test_i3_pmsleep(qt)
        test_i3_bach_capture(qt)
        test_i3_bach_playback(qt)
        test_i3_jpe(qt)
        test_i3_vhe(qt)
        test_i3_mfe(qt)
        test_i3_isp(qt)
    finally:
        qt.close()
    out = hmp(qemu, ['-M', 'msc313e', '-S'],
              ['xp /1hx 0x%x' % riu(0x0014, 0x42),
               'qom-set /machine daynight night',
               'xp /1hx 0x%x' % riu(0x0014, 0x42),
               'xp /1hx 0x%x' % riu(0x000F, 0x14)])
    vals = [int(l.split(':')[1], 16) for l in out.splitlines()
            if l.startswith('00000000%08x' % riu(0x0014, 0x42)) or
            l.startswith('00000000%08x' % riu(0x000F, 0x14))]
    check('daynight: the light sensor bright, then dark after qom-set, '
          'PM_IRIN low', vals, [0x3FF, 0x8, 0x11])


def i2c_device_at(qtree, model):
    """The I2C address of a @model in `info qtree` output; None if absent."""
    m = re.search(r'dev: %s, id ""[\s\S]*?address = \d+ \(0x([0-9a-f]+)\)'
                  % model, qtree)
    return int(m.group(1), 16) if m else None


def test_msc316(qemu, tmp):
    print('msc316dc, msc316dm: the DDR comes from the IPL, not from presets')
    path = os.path.join(tmp, 'i3-316.bin')
    make_i3_image(path)
    for machine in ('msc316dc', 'msc316dm'):
        qt = QTest(qemu, machine + ',flash-file=' + path, [])
        try:
            check(machine + ': IPL from NOR 0x4000', qt.readl(IMI + 4),
                  0x5F4C5049)
            check(machine + ': chip ID', qt.readw(riu(0x001E, 0x00)), 0xC2)
            check(machine + ': 128 MiB, no wrap at 64',
                  qt.writel(DRAM + 0x4000000, 0x31364D53) or
                  qt.writel(DRAM, 0) or qt.readl(DRAM + 0x4000000),
                  0x31364D53)
            # 0x0809 here, the SSD202D capture's, sends its IPL round the
            # DDR set-up altogether: "D-ff" and nothing written to the PHY
            check(machine + ': no SSD202D efuse', qt.readw(0x1F004014), 0)
            check(machine + ': SPI NOR on the DID key strap',
                  qt.readw(0x1F0071C0), 0x20)
            check(machine + ': nothing presets the DDR',
                  [qt.readw(riu(0x1010, r)) for r in (0x00, 0x18, 0x19)] +
                  [qt.readw(riu(0x1012, 0x69))], [0, 0, 0, 0])
        finally:
            qt.close()


def i3_lens_xfer(qt, data):
    """Three bytes to the lens chip over MSPI0, each bit-reversed, as
    majestic-af sends them; returns what came back, reversed again."""
    spi = 0x1F222000
    rev = lambda v: int('{:08b}'.format(v)[::-1], 2)
    b = [rev(v) for v in data]
    qt.writew(spi + 0x49 * 4, 3)
    qt.writew(spi + 0x48 * 4, 3)
    qt.writew(spi + 0x4C * 4, 0x0FFF)
    qt.writew(spi + 0x40 * 4, b[0] | b[1] << 8)
    qt.writew(spi + 0x41 * 4, b[2])
    qt.writew(spi + 0x5F * 4, 0xFFFE)           # CS0 low
    qt.writew(spi + 0x5A * 4, 1)
    qt.step(1000000)
    qt.writew(spi + 0x5C * 4, 1)
    qt.writew(spi + 0x5F * 4, 0xFFFF)
    rx = qt.readw(spi + 0x78 * 4), qt.readw(spi + 0x79 * 4)
    return [rev(rx[0] & 0xFF), rev(rx[0] >> 8), rev(rx[1] & 0xFF)]


def test_msc316_lens(qemu, tmp):
    print('msc316dm,lens=ms41929: the IR-cut filter on the lens chip')
    path = os.path.join(tmp, 'i3-lens.bin')
    make_i3_image(path)
    mon = os.path.join(tmp, 'i3-lens.sock')
    qt = QTest(qemu, 'msc316dm,lens=ms41929,flash-file=' + path,
               ['-qmp', 'unix:%s,server=on,wait=off' % mon])
    get = lambda p: qmp(mon, 'qom-get', path='/machine/lens-chip', property=p)
    wr = lambda a, v: i3_lens_xfer(qt, [a, v & 0xFF, v >> 8])

    def rd(a):
        rx = i3_lens_xfer(qt, [a | 0x40, 0, 0])
        return rx[1] | rx[2] << 8

    def pulse(v, ms):
        wr(0x2C, v)
        qt.step(ms * 1000 * 1000)
        wr(0x2C, 4)
        return get('ircut'), get('ircut-moves')

    try:
        wr(0x20, 0x1E03)
        check('a register written bit-reversed reads back', rd(0x20), 0x1E03)
        check('5 for 100 ms takes the filter out', pulse(5, 100), ('open', 1))
        check('6 for 100 ms puts it in', pulse(6, 100), ('closed', 2))
        check('a pulse of 10 ms does not move it', pulse(5, 10),
              ('closed', 2))
        wr(0x2C, 5)
        qt.step(60 * 1000 * 1000)
        check('it has moved before the pulse ends',
              (get('ircut'), get('ircut-moves')), ('open', 3))
        wr(0x2C, 4)
        check('and is counted once', get('ircut-moves'), 3)
        r = qmp(mon, 'qom-set', path='/machine', property='lens', value='none')
        check('no other lens on a running machine', 'before' in str(r), True)
        qt.writeb(SAR + 0x11 * 4 + 1, 0x0E)     # SAR_GPIO0, the reset: low
        qt.writeb(SAR + 0x12 * 4, 0)
        check('held in reset, it does not answer', rd(0x20), 0)
    finally:
        qt.close()
    out = hmp(qemu, ['-M', 'msc316dm,lens=nosuch', '-S'], [])
    check('another lens is refused', 'lens is ms41929 or none' in out, True)
    out = hmp(qemu, ['-M', 'ssc338q,lens=ms41929', '-S'], [])
    check('and a lens on another chip', "lens= is infinity3's" in out, True)


IVE0 = 0x1F2A4000
IVE1 = 0x1F2A4200
IVE_SRC = DRAM + 0x100000
IVE_SRC2 = DRAM + 0x110000
IVE_DST = DRAM + 0x120000
IVE_DST2 = DRAM + 0x130000


def ive_run(qt, op, mode, w, h, a, b=b'', regs=(), fmt=0, sa=None, da=None,
            stride=None):
    """hal_ive.c's order: reset, operation, images, coefficients, fire."""
    b64write(qt, IVE_SRC, a)
    if b:
        b64write(qt, IVE_SRC2, b)
    qt.writew(IVE0 + 0x02 * 4, 1)
    qt.writew(IVE0 + 0x02 * 4, 0)
    qt.writew(IVE0 + 0x10 * 4, 0xFE)
    qt.writew(IVE1 + 0x04 * 4, op | mode << 8)
    qt.writew(IVE1 + 0x05 * 4, fmt)
    qt.writew(IVE1 + 0x06 * 4, w - 1)
    qt.writew(IVE1 + 0x07 * 4, h - 1)
    src = sa if sa is not None else IVE_SRC - DRAM
    for reg, addr in ((0x08, src), (0x0A, IVE_DST - DRAM),
                      (0x0C, IVE_SRC2 - DRAM), (0x0E, IVE_DST2 - DRAM)):
        qt.writew(IVE1 + reg * 4, addr & 0xFFFF)
        qt.writew(IVE1 + (reg + 1) * 4, addr >> 16)
    for reg in (0x14, 0x15, 0x16, 0x17):
        qt.writew(IVE1 + reg * 4, (stride or w) - 1)
    for reg, v in regs:
        qt.writew(IVE1 + reg * 4, v)
    qt.writew(IVE0, 1)
    check('IVE op 0x%x: frame done' % op, qt.readw(IVE0 + 0x13 * 4) & 1, 1)
    qt.writew(IVE0 + 0x15 * 4, 1)
    return b64read(qt, IVE_DST, 0x400)


def ive_mask(values, shift=0):
    regs = []
    v = [x & 0xFF for x in values]
    for i in range(0, 24, 2):
        regs.append((0x1A + i // 2, v[i] | v[i + 1] << 8))
    regs.append((0x26, v[24] | shift << 8))
    return regs


def test_ive_irq(qemu, machine, IVE0, spi):
    print('IVE: %s, frame done on SPI %d' % (machine, spi))
    IVE1 = IVE0 + 0x200
    qt = QTest(qemu, machine, [])
    try:
        w, h = 16, 5
        ramp = bytes((x * 10 + y) & 0xFF for y in range(h) for x in range(w))

        def irq():                              # main-intc IRQ: the SPI less 32
            return qt.readw(riu(0x1009, 0x5C + (spi - 32) // 16)) >> spi % 16 & 1

        b64write(qt, IVE_SRC, ramp)
        qt.writew(IVE0 + 0x02 * 4, 1)
        qt.writew(IVE0 + 0x02 * 4, 0)
        qt.writew(IVE0 + 0x10 * 4, 0xFE)
        qt.writew(IVE1 + 0x04 * 4, 0x00)
        qt.writew(IVE1 + 0x05 * 4, 0)
        qt.writew(IVE1 + 0x06 * 4, w - 1)
        qt.writew(IVE1 + 0x07 * 4, h - 1)
        for reg, addr in ((0x08, IVE_SRC - DRAM), (0x0A, IVE_DST - DRAM)):
            qt.writew(IVE1 + reg * 4, addr & 0xFFFF)
            qt.writew(IVE1 + (reg + 1) * 4, addr >> 16)
        for reg in (0x14, 0x15):
            qt.writew(IVE1 + reg * 4, w - 1)
        for reg, v in ive_mask([0] * 12 + [1] + [0] * 12):
            qt.writew(IVE1 + reg * 4, v)
        check('no interrupt before the fire', irq(), 0)
        qt.writew(IVE0, 1)
        check('frame done', qt.readw(IVE0 + 0x13 * 4) & 1, 1)
        check('raises main-intc IRQ %d' % (spi - 32), irq(), 1)
        check('filter: identity', b64read(qt, IVE_DST, w * h), ramp)
        qt.writew(IVE0 + 0x15 * 4, 1)
        check('clearing drops it', irq(), 0)
    finally:
        qt.close()


def test_i3_ive(qemu, tmp):
    print('infinity3 IVE: the driver\'s sequence, each operation')
    path = os.path.join(tmp, 'i3-ive.bin')
    make_i3_image(path)
    qt = QTest(qemu, 'msc313e,flash-file=' + path, [])
    try:
        w, h = 16, 5
        ramp = bytes((x * 10 + y) & 0xFF for y in range(h) for x in range(w))
        other = bytes((x + y * 3) & 0xFF for y in range(h) for x in range(w))
        n = w * h
        check('interrupts masked from reset', qt.readw(IVE0 + 0x10 * 4), 0xFF)

        # identity filter
        out = ive_run(qt, 0x00, 0, w, h, ramp,
                      regs=ive_mask([0] * 12 + [1] + [0] * 12))
        check('filter: identity', out[:n], ramp)
        # a shift of 1 halves a mask of 2
        out = ive_run(qt, 0x00, 0, w, h, ramp,
                      regs=ive_mask([0] * 12 + [2] + [0] * 12, shift=1))
        check('filter: the mask\'s shift', out[:n], ramp)
        # negative coefficients clip to 0
        out = ive_run(qt, 0x00, 0, w, h, bytes([100] * n),
                      regs=ive_mask([0] * 12 + [-1] + [0] * 12))
        check('filter: clips at 0', out[:4], bytes(4))

        # 2x2 matrix in Q15: the second row is in the mask's registers
        q = [16384, 8192, -16384, 32768]
        regs = [(r + i, q[k] >> 16 * i & 0xFFFF)
                for k, r in enumerate((0x40, 0x42, 0x1A, 0x1C))
                for i in (0, 1)]
        m, k = (100, -200, 3000, 65536), (4, 800, -1200, 65536)
        out = ive_run(qt, 0x1F, 0, 4, 1, struct.pack('<4i', *m),
                      struct.pack('<4i', *k), regs=regs, fmt=14 | 14 << 8)
        check('matrix 2x2: first plane', struct.unpack('<4i', out[:16]),
              (51, 100, 1200, 49152))
        check('matrix 2x2: second plane',
              struct.unpack('<4i', b64read(qt, IVE_DST2, 16)),
              (-46, 900, -2700, 32768))

        # stride in pixels
        padded = b''.join(ramp[y * w:(y + 1) * w] + b'\xEE' * 4
                          for y in range(h))
        out = ive_run(qt, 0x00, 0, w, h, padded,
                      regs=ive_mask([0] * 12 + [1] + [0] * 12), stride=w + 4)
        check('source and destination strides', out[w + 4:2 * w + 4],
              ramp[w:2 * w])

        # dilate and erode a single bright pixel
        dot = bytearray(n)
        dot[2 * w + 8] = 255
        out = ive_run(qt, 0x07, 0, w, h, bytes(dot),
                      regs=ive_mask([0] * 7 + [255] * 3 + [0, 255, 255, 255, 0]
                                    + [255] * 3 + [0] * 7 + [0] * 0))
        check('dilate spreads under the mask', out[2 * w + 7], 255)
        check('dilate stops at its edge', out[2 * w + 5], 0)
        out = ive_run(qt, 0x08, 0, w, h, bytes(dot),
                      regs=ive_mask([255] * 25))
        check('erode removes it', out[2 * w + 8], 0)

        # thresholds: mi_ive_datatype.h's table
        src = bytes(range(0, 160, 2))
        for mode, want in ((0, (1, 3, 3)), (1, (10, 3, 3)), (2, (1, 40, 90)),
                           (3, (1, 2, 3)), (4, (10, 2, 3)), (5, (1, 2, 90)),
                           (6, (1, 40, 3)), (7, (10, 2, 90))):
            out = ive_run(qt, 0x09, mode, w, h, src,
                          regs=((0x1A, 1 | 2 << 8), (0x1B, 3),
                                (0x28, 20), (0x29, 60)))
            check('threshold mode %d' % mode,
                  (out[5], out[20], out[45]), want)

        # logic and arithmetic
        out = ive_run(qt, 0x0C, 0, w, h, ramp, other)
        check('and', out[:n], bytes(a & b for a, b in zip(ramp, other)))
        out = ive_run(qt, 0x0D, 0, w, h, ramp, other)
        check('or', out[:n], bytes(a | b for a, b in zip(ramp, other)))
        out = ive_run(qt, 0x0E, 0, w, h, ramp, other)
        check('xor', out[:n], bytes(a ^ b for a, b in zip(ramp, other)))
        out = ive_run(qt, 0x0F, 0, w, h, ramp, other,
                      regs=((0x2B, 0x4000), (0x2C, 0xC000)))
        check('add: xA + yB in Q16', out[:n],
              bytes(min(255, (a * 0x4000 + b * 0xC000 + 0x8000) >> 16)
                    for a, b in zip(ramp, other)))
        out = ive_run(qt, 0x10, 0, w, h, ramp, other)
        check('sub: absolute', out[:n],
              bytes(abs(a - b) for a, b in zip(ramp, other)))
        out = ive_run(qt, 0x10, 1, w, h, ramp, other)
        check('sub: shifted, sign kept', out[:n],
              bytes(((a - b) >> 1) & 0xFF for a, b in zip(ramp, other)))

        # the map table in source 1, the image in source 2
        table = bytes(255 - i for i in range(256))
        out = ive_run(qt, 0x12, 0, w, h, table, ramp)
        check('map', out[:n], bytes(255 - a for a in ramp))

        out = ive_run(qt, 0x13, 0, w, h, bytes([7] * 30 + [9] * 50))
        check('histogram', struct.unpack('<256I', out[:1024])[7:10],
              (30, 0, 50))

        # integral image, sum only
        out = ive_run(qt, 0x14, 1, w, h, bytes([2] * n))
        check('integral: bottom right', struct.unpack('<I', out[n * 4 - 4:n * 4])[0],
              2 * n)

        # SAD over 4x4 blocks into 16 bits
        a = bytes([10] * 64)
        b = bytes([13] * 64)
        out = ive_run(qt, 0x15, 0, 16, 4, a + b'\0' * 0, b,
                      regs=((0x05, 2 << 8), ))
        check('SAD: 4x4 of 3', struct.unpack('<H', out[:2])[0], 48)

        out = ive_run(qt, 0x16, 0, w, h, bytes([2] * n), bytes([3] * n))
        check('NCC: numerator, sum1, sum2',
              struct.unpack('<3Q', out[:24]), (6 * n, 4 * n, 9 * n))

        # LBP: a brighter neighbour at the top left sets bit 0
        lbp = bytearray([50] * n)
        lbp[1 * w + 3] = 90
        out = ive_run(qt, 0x18, 0, w, h, bytes(lbp), regs=((0x28, 9),))
        check('LBP: a neighbour over the threshold', out[2 * w + 4], 1)

        out = ive_run(qt, 0x18, 0, w, h, bytes(lbp), regs=((0x28, 40),))
        check('LBP: the driver\'s thresh - 1, so at it is not over',
              out[2 * w + 4], 0)

        # strides count pixels, 16-bit ones too
        rows = [struct.pack('<%dH' % w, *([300 + 20 * y] * w)) + b'\xEE' * 8
                for y in range(h)]
        out = ive_run(qt, 0x11, 3, w, h, b''.join(rows),
                      regs=((0x2A, 0x8000),), stride=w + 4)
        check('16 to 8: a 16-bit stride', out[w + 4], 160)

        # 16 to 8: 1/2 of a 16-bit value
        v = struct.pack('<%dH' % n, *([300] * n))
        out = ive_run(qt, 0x11, 3, w, h, v, regs=((0x2A, 0x8000),))
        check('16 to 8: U16 scaled', out[:2], bytes([150, 150]))

        # order statistics
        spot = bytearray([10] * n)
        spot[2 * w + 8] = 200
        out = ive_run(qt, 0x05, 0, w, h, bytes(spot))
        check('median removes a spot', out[2 * w + 8], 10)
        out = ive_run(qt, 0x05, 1, w, h, bytes(spot))
        check('max spreads it', out[2 * w + 7], 200)

        # Sobel, horizontal gradient of a ramp
        s = [0, 0, 0, 0, 0, 0, -1, 0, 1, 0, 0, -2, 0, 2, 0, 0, -1, 0, 1, 0,
             0, 0, 0, 0, 0]
        grad = bytes(x * 10 for _ in range(h) for x in range(w))
        out = ive_run(qt, 0x03, 0, w, h, grad, regs=ive_mask(s) +
                      [(0x05, 1 << 8)])
        check('sobel: horizontal, S16',
              struct.unpack('<h', out[(2 * w + 5) * 2:(2 * w + 5) * 2 + 2])[0],
              80)

        # Bernsen 3x3: the local midpoint
        out = ive_run(qt, 0x06, 0, w, h, bytes(spot))
        check('bernsen: over the midpoint', out[2 * w + 8], 255)
        check('bernsen: under it', out[2 * w + 7], 0)

        # the 16-bit thresholds: low, between, high
        v = struct.pack('<%dh' % n, *([-100, 5, 100] * n)[:n])
        out = ive_run(qt, 0x0A, 0, w, h, v,
                      regs=((0x1A, 1 | 2 << 8), (0x1B, 3),
                            (0x28, 0xFFF6), (0x29, 50)))
        check('threshold S16: signed against signed', out[:3],
              bytes([1, 2, 3]))
        v = struct.pack('<%dH' % n, *([10, 300, 4000] * n)[:n])
        out = ive_run(qt, 0x0B, 1, w, h, v,
                      regs=((0x1A, 1 | 2 << 8), (0x1B, 3),
                            (0x28, 200), (0x29, 500)))
        check('threshold U16: the original between', out[:3],
              bytes([1, 44, 3]))

        # magnitude, the angle second
        out = ive_run(qt, 0x04, 1, w, h, grad, regs=ive_mask(s) +
                      [(0x05, 1 << 8), (0x28, 1)])
        check('magnitude: |Gx| + |Gy|',
              struct.unpack('<H', out[(2 * w + 5) * 2:(2 * w + 5) * 2 + 2])[0],
              80)
        check('magnitude: a horizontal gradient\'s angle is 0',
              qt.readb(IVE_DST2 + 2 * w + 5), 0)

        # integral, sum and square sum together
        out = ive_run(qt, 0x14, 0, w, h, bytes([2] * n))
        q = struct.unpack('<Q', out[(n - 1) * 8:n * 8])[0] if n * 8 <= 0x400 \
            else 0
        check('integral both: sum under the square sum',
              (q & 0xFFFFFFF, q >> 28), (2 * n, 4 * n))

        # CSC, packed: unity with an offset and a clamp
        rgb = bytes([10, 20, 30] * n)
        regs = [(0x30, 0x100), (0x31, 0), (0x32, 0), (0x33, 0), (0x34, 0x100),
                (0x35, 0), (0x36, 0), (0x37, 0), (0x38, 0x100),
                (0x39, 5), (0x3A, 0), (0x3B, 0xFFF),
                (0x3C, 0xFF00), (0x3D, 0x0F00), (0x3E, 0xFF21)]
        out = ive_run(qt, 0x01, 0, w, h, rgb, regs=regs, fmt=4 | 4 << 8)
        check('CSC: Q8, signed offsets, both clamps', out[:3],
              bytes([15, 15, 33]))

        # filter and CSC together: the filter reaches the first channel
        b64write(qt, IVE_SRC2 + 0x8000, bytes([30] * n))
        out = ive_run(qt, 0x02, 0, w, h, bytes([100] * n), bytes([20] * n),
                      regs=ive_mask([0] * 12 + [2] + [0] * 12) + regs +
                      [(0x10, (IVE_SRC2 + 0x8000 - DRAM) & 0xFFFF),
                       (0x11, (IVE_SRC2 + 0x8000 - DRAM) >> 16),
                       (0x18, w - 1), (0x19, w - 1)],
                      fmt=2 | 4 << 8)
        check('filter and CSC: the filtered channel', out[:3],
              bytes([205, 15, 33]))

        # bits 0 clear: the interrupt masked in, then cleared
        check('frame done cleared', qt.readw(IVE0 + 0x13 * 4) & 1, 0)
        check('cycle counter ran', qt.readw(IVE0 + 0x40 * 4) != 0, True)
    finally:
        qt.close()


def test_sensor_catalogue(qemu):
    print('image sensor catalogue (hw/i2c/image-sensor.c)')
    for name, model, addr in (('imx307', 'hisi-imx307', 0x1A),
                              ('imx323', 'imx323', 0x1A),
                              ('sc2310', 'hisi-smartsens', 0x30),
                              ('sc2315e', 'hisi-smartsens', 0x30),
                              ('gc4653', 'galaxycore-sensor', 0x29),
                              ('ov2735', 'ingenic-ov2735', 0x3C),
                              ('imx347', 'hisi-imx347', 0x1A),
                              ('imx577', 'imx577-sensor', 0x1A),
                              ('sc535hai', 'hisi-smartsens', 0x30),
                              ('os03a10', 'axera-ov-sensor', 0x36)):
        out = hmp(qemu, ['-M', 'msc313e,sensor=' + name, '-S'], ['info qtree'])
        check('sensor=%s: %s at 0x%02x' % (name, model, addr),
              i2c_device_at(out, model), addr)
    out = hmp(qemu, ['-M', 'msc313e,sensor=nosuch', '-S'], [])
    check('an unknown sensor is refused, the catalogue listed',
          "unknown sensor 'nosuch'" in out and 'imx307' in out, True)
    out = hmp(qemu, ['-M', 'msc313e,rtc=ds1338', '-S'], ['info qtree'])
    check('rtc=ds1338: a DS1307 at 0x68', i2c_device_at(out, 'ds1338'), 0x68)
    out = hmp(qemu, ['-M', 'msc313e,rtc=nosuch', '-S'], [])
    check('an unknown rtc is refused', "unknown rtc 'nosuch'" in out, True)
    out = hmp(qemu, ['-M', 'ssd201,rtc=ds1338', '-S'], [])
    check('rtc= is refused where there is no I2C bus',
          'no I2C bus for an rtc' in out, True)
    p = subprocess.run([qemu, '-M', 'none', '-display', 'none', '-nodefaults',
                        '-qmp', 'stdio'], capture_output=True, text=True,
                       timeout=60,
                       input='{"execute":"qmp_capabilities"}\n'
                             '{"execute":"qom-list-types","arguments":'
                             '{"implements":"image-sensor"}}\n'
                             '{"execute":"quit"}\n')
    for model in ('galaxycore-sensor', 'ingenic-ov2735', 'hisi-smartsens',
                  'hisi-imx307', 'hisi-imx347', 'imx323', 'hisi-jxf22'):
        check('%s gives an ISP its exposure' % model,
              '"%s"' % model in p.stdout, True)


PMGPIO = riu(0x000F, 0)
PADGPIO = riu(0x103C, 0)
SAR = riu(0x0014, 0)
PMSLEEP = riu(0x000E, 0)
BACH1 = riu(0x1502, 0)
BACH2 = riu(0x1503, 0)


SDIO0 = riu(0x1410, 0)
SDIO0_CIFD = riu(0x1411, 0)
SD_BLOCKS = 8192                                # a 4 MiB card


def sd_pattern(block):
    return bytes((block * 7 + i) & 0xFF for i in range(512))


def sd_cmd(qt, idx, arg, rsp=5, data=0, mode=0):
    """One FCIE5 job as hal_sdmmc_v5.c runs it; (MIE_EVENT, SD_STS, rsp bytes)"""
    r = lambda n: SDIO0 + n * 4
    qt.writew(r(0x20), (arg >> 24 & 0xFF) << 8 | 0x40 | idx)
    qt.writew(r(0x21), (arg >> 8 & 0xFF) << 8 | (arg >> 16 & 0xFF))
    qt.writew(r(0x22), arg & 0xFF)
    qt.writew(r(0x0A), 5 << 8 | rsp)
    qt.writew(r(0x07), 0x04)                    # SDIO_MODE
    qt.writew(r(0x0B), 0x03 | mode)             # CLK_EN, 4-bit
    qt.writew(r(0x0D), 0x3F)                    # SD_STS clear
    qt.writew(r(0x00), 0x3F)                    # MIE_EVENT clear
    ctl = (3 if rsp == 16 else 2 if rsp else 0) | data
    qt.writew(r(0x0C), ctl)
    qt.writew(r(0x0C), ctl | 0x04 | 0x40)       # CMD_EN, JOB_START
    ev, sts = qt.readw(r(0x00)), qt.readw(r(0x0D)) & 0x3F
    out = []
    for i in range(rsp):
        w = qt.readw(r(0x20 + i // 2))
        out.append(w >> 8 if i & 1 else w & 0xFF)
    return ev, sts, out


def sd_job(qt, blocks, size, addr):
    r = lambda n: SDIO0 + n * 4
    qt.writew(r(0x09), size)
    qt.writew(r(0x08), blocks)
    qt.writew(r(0x05), blocks * size & 0xFFFF)
    qt.writew(r(0x06), blocks * size >> 16 & 0xFFFF)
    qt.writew(r(0x03), addr & 0xFFFF)
    qt.writew(r(0x04), addr >> 16 & 0xFFFF)


def sd_card_init(qt):
    sd_cmd(qt, 0, 0, rsp=0)
    ev, sts, rsp = sd_cmd(qt, 8, 0x1AA)
    check('SD: CMD8 echoes its check pattern', rsp[4] if rsp else None, 0xAA)
    for _ in range(20):
        sd_cmd(qt, 55, 0)
        ev, sts, rsp = sd_cmd(qt, 41, 0x00300000)
        if rsp[1] & 0x80:
            break
        qt.step(10 ** 8)
    check('SD: ACMD41 reports the card powered up', rsp[1] >> 7 & 1, 1)
    ev, sts, rsp = sd_cmd(qt, 2, 0, rsp=16)
    check('SD: CMD2 (R2) returns 0x3F, then the CID', rsp[0], 0x3F)
    ev, sts, rsp = sd_cmd(qt, 3, 0)
    rca = rsp[1] << 8 | rsp[2]
    sd_cmd(qt, 7, rca << 16)
    sd_cmd(qt, 16, 512)
    return rca


def test_msc313e_sd(qemu, tmp):
    print('msc313e SD card on SDIO0 (hal_sdmmc_v5.c, hal_card_platform_iNF3.c)')
    path = os.path.join(tmp, 'i3.bin')
    make_i3_image(path)
    card = os.path.join(tmp, 'sd.img')
    with open(card, 'wb') as f:
        for b in range(SD_BLOCKS):
            f.write(sd_pattern(b))
    r = lambda n: SDIO0 + n * 4

    qt = QTest(qemu, 'msc313e,flash-file=' + path, ['-rtc', 'clock=vm'])
    try:
        check('SD: no card -> PM_SD_CDZ reads high',
              qt.readw(riu(0x000F, 0x47)) >> 2 & 1, 1)
        ev, sts, rsp = sd_cmd(qt, 8, 0x1AA)
        check('SD: no card -> CMD_END with CMD_NORSP', (ev & 2, sts & 8), (2, 8))
    finally:
        qt.close()

    qt = QTest(qemu, 'msc313e,flash-file=' + path,
               ['-rtc', 'clock=vm', '-drive', 'if=sd,format=raw,file=' + card])
    try:
        check('SD: card in -> PM_SD_CDZ reads low',
              qt.readw(riu(0x000F, 0x47)) >> 2 & 1, 0)
        qt.writew(r(0x3F), 0)
        qt.writew(r(0x3F), 1)
        sd_card_init(qt)

        sd_job(qt, 2, 512, 0x100000)            # DMA read, blocks 5-6
        ev, sts, _ = sd_cmd(qt, 18, 5 * 512, data=0x08)
        got = bytes(qt.readb(DRAM + 0x100000 + i) for i in (0, 1, 511, 512, 1023))
        want = sd_pattern(5)[0:2] + sd_pattern(5)[511:512] + \
            sd_pattern(6)[0:1] + sd_pattern(6)[511:512]
        check('SD: DMA read of two blocks ends with DATA_END', (ev & 3, sts), (3, 0))
        check('SD: and lands in DDR', got, want)
        sd_cmd(qt, 12, 0)

        for i in range(0, 512, 4):              # DMA write, block 9
            qt.writel(DRAM + 0x200000 + i, 0xA5A50000 | i)
        sd_job(qt, 1, 512, 0x200000)
        ev, sts, _ = sd_cmd(qt, 24, 9 * 512, data=0x10)
        qt.writew(r(0x00), 0x3F)
        qt.writew(r(0x0C), 0x10 | 0x08 | 0x40)  # JOB_DIR, DTRX_EN, JOB_START
        check('SD: DMA write ends with DATA_END', qt.readw(r(0x00)) & 1, 1)
        sd_job(qt, 1, 512, 0x300000)
        sd_cmd(qt, 17, 9 * 512, data=0x08)
        check('SD: and reads back', qt.readl(DRAM + 0x300000 + 0x40), 0xA5A50040)

        # A buffered (CIFD, DEST_R2N) read that fits one 64-byte buffer
        sd_cmd(qt, 16, 64)
        sd_job(qt, 1, 64, 0)
        ev, sts, _ = sd_cmd(qt, 17, 3 * 512, data=0x08, mode=0x10)
        check('SD: CIFD read fills the buffer', qt.readw(r(0x30)) & 1, 1)
        check('SD: its first bytes', qt.readw(SDIO0_CIFD), (3 * 7 + 1) << 8 | 3 * 7)
        qt.writew(r(0x30), 0x01)                # WBUF_FULL done
        qt.writew(r(0x30), 0x02)                # WBUF_EMPTY_TRIG
        check('SD: a one-buffer CIFD read ends with DATA_END', qt.readw(r(0x00)) & 1, 1)
        sd_cmd(qt, 16, 512)

        # A single-block read with a job of 0xFFFF blocks of 0xFFFF bytes:
        # the card sends one block, then nothing
        sd_job(qt, 0xFFFF, 0xFFFF, 0x100000)
        ev, sts, _ = sd_cmd(qt, 17, 1 * 512, data=0x08)
        check('SD: a ~4 GiB job on a one-block read ends in RD_TOUT, no DATA_END',
              (ev & 1, sts & 0x20), (0, 0x20))
        sd_job(qt, 1, 512, 0x100000)
        ev, sts, _ = sd_cmd(qt, 17, 2 * 512, data=0x08)
        check('SD: and the host still reads after it', (ev & 1, qt.readb(DRAM + 0x100001)),
              (1, (2 * 7 + 1) & 0xFF))

        # DMA to and from an address with nothing behind it (MIU 0x50000000)
        sd_job(qt, 1, 512, 0x50000000)
        ev, sts, _ = sd_cmd(qt, 17, 4 * 512, data=0x08)
        check('SD: DMA read to nowhere: an error, no DATA_END',
              (ev & 5, sts & 0x20), (4, 0x20))
        sd_job(qt, 1, 512, 0x50000000)
        ev, sts, _ = sd_cmd(qt, 24, 10 * 512, data=0x10)
        qt.writew(r(0x00), 0x3F)
        qt.writew(r(0x0C), 0x10 | 0x08 | 0x40)
        check('SD: DMA write from nowhere: an error, no DATA_END',
              (qt.readw(r(0x00)) & 5, qt.readw(r(0x0D)) & 0x04), (4, 0x04))
        qt.writew(r(0x3F), 0)
        qt.writew(r(0x3F), 1)
        sd_cmd(qt, 12, 0)
        sd_job(qt, 1, 512, 0x300000)
        sd_cmd(qt, 17, 10 * 512, data=0x08)
        check('SD: and block 10 kept its data', qt.readb(DRAM + 0x300000 + 3),
              (10 * 7 + 3) & 0xFF)
    finally:
        qt.close()


def intc_raw(qt, n):
    """The main intc's raw MS_IRQ input n (the GIC SPI 32 + n)."""
    return qt.readw(riu(0x1009, 0x5C + n // 16)) >> (n % 16) & 1


def test_i3_gpio(qt):
    print('msc313e GPIO pads and SAR (mhal_gpio.c, mdrv_sar.c)')
    check('PM_SD_CDZ input, high: no SD card',
          qt.readb(PMGPIO + 0x47 * 4) & 5, 5)
    check('PM_IRIN by day: input, high', qt.readb(PMGPIO + 0x14 * 4) & 5, 5)
    a = PMGPIO + 0x01 * 4                       # PM_GPIO1, the amp enable
    qt.writeb(a, qt.readb(a) & ~1 | 2)          # Set_High: OEN off, OUT on
    check('PM_GPIO1 driven high reads high', qt.readb(a) & 4, 4)
    qt.writeb(a, qt.readb(a) & ~2)
    check('and driven low reads low', qt.readb(a) & 4, 0)
    qt.writeb(a, qt.readb(a) | 1)               # Pad_Odn: an input again
    check('released, its pull-up', qt.readb(a) & 4, 4)
    a = PADGPIO + 0x05 * 4                      # GPIO5
    check('PADGPIO GPIO5 input reads high', qt.readb(a) & 0x31, 0x21)
    qt.writeb(a, qt.readb(a) & ~0x20 & ~0x10)
    check('driven low reads low', qt.readb(a) & 1, 0)
    qt.writeb(a, qt.readb(a) | 0x10)
    check('driven high reads high', qt.readb(a) & 1, 1)
    check('a register that is no pad is storage',
          (qt.writew(PADGPIO + 0x12 * 4, 0x1234),
           qt.readw(PADGPIO + 0x12 * 4))[1], 0x1234)
    check('SAR_GPIO0-3 inputs read high', qt.readb(SAR + 0x12 * 4 + 1), 0x0F)
    qt.writeb(SAR + 0x11 * 4 + 1, 0x0C)         # SAR_GPIO0/1 outputs
    qt.writeb(SAR + 0x12 * 4, 0x02)             # 0 low, 1 high
    check('SAR_GPIO0/1 (the IR-cut motor) read what they drive',
          qt.readb(SAR + 0x12 * 4 + 1), 0x0E)
    qt.writew(SAR, 0x0A20 | 0x4000)             # ms_sar_get: start
    check('SAR conversion done at once', qt.readw(SAR) & 0x4000, 0)
    check('SAR channel 2, the light sensor, by day', qt.readw(SAR + 0x42 * 4),
          0x3FF)


def test_i3_pmsleep(qt):
    print('msc313e PM-sleep interrupts (irqchip.c, ms_ircut.c)')
    irin = PMGPIO + 0x14 * 4                    # hwirq 22
    qt.writew(riu(0x1009, 0x54), 0xFFFB)        # unmask MS_IRQ 2
    check('nothing pending: the cascade low', intc_raw(qt, 2), 0)
    qt.writew(irin, qt.readw(irin) | 0x80)      # falling edge
    qt.writew(irin, qt.readw(irin) & ~0x10)     # unmask
    check('unmasked with no edge: still low', intc_raw(qt, 2), 0)
    qt.cmd('set_irq_in /machine/gpio pm-pad 20 0')  # night falls
    check('PM_IRIN reads low', qt.readw(irin) & 4, 0)
    check('the falling edge in the final status (bit 22)',
          qt.readw(PMSLEEP + 4 * 4) | qt.readw(PMSLEEP + 5 * 4) << 16,
          1 << 22)
    check('and on MS_IRQ 2, GIC SPI 34', intc_raw(qt, 2), 1)
    qt.writew(irin, qt.readw(irin) | 0x10)      # mask
    check('masked: final status clear', qt.readw(PMSLEEP + 5 * 4), 0)
    check('and the cascade low', intc_raw(qt, 2), 0)
    qt.writew(irin, qt.readw(irin) & ~0x10)
    check('unmasked: the edge is still latched', intc_raw(qt, 2), 1)
    qt.writew(irin, qt.readw(irin) | 0x40)      # ack (SETREG16 BIT6)
    check('ack clears it', (qt.readw(PMSLEEP + 5 * 4), intc_raw(qt, 2)),
          (0, 0))
    check('and the clear bit reads 0', qt.readw(irin) & 0x40, 0)
    qt.cmd('set_irq_in /machine/gpio pm-pad 20 1')  # day: a rising edge
    check('a rising edge with the falling polarity: nothing',
          intc_raw(qt, 2), 0)
    qt.writew(irin, qt.readw(irin) & ~0x80)     # the handler: rising next
    qt.cmd('set_irq_in /machine/gpio pm-pad 20 0')
    qt.cmd('set_irq_in /machine/gpio pm-pad 20 1')
    check('the next rising edge raises it', intc_raw(qt, 2), 1)
    qt.writew(irin, qt.readw(irin) | 0x40 | 0x10)
    check('acked and masked: low', intc_raw(qt, 2), 0)
    qt.cmd('set_irq_in /machine/gpio pm-irq 1 1')   # SAR, hwirq 79
    check('a PM IRQ-group input while masked: low', intc_raw(qt, 2), 0)
    qt.writeb(PMSLEEP + 8 * 4, 0xFD)            # unmask hwirq 79
    check('unmasked: in 0x0E and on the cascade',
          (qt.readw(PMSLEEP + 0x0E * 4), intc_raw(qt, 2)), (2, 1))
    qt.cmd('set_irq_in /machine/gpio pm-irq 1 0')
    check('and gone with its level', intc_raw(qt, 2), 0)
    qt.writeb(PMSLEEP + 8 * 4, 0xFF)


def test_i3_bach_capture(qt):
    print('msc313e BACH capture (infinity.c, infinity_pcm.c)')
    buf = DRAM + 0x01000000                     # MIU 0x01000000
    ctl0, wr, flags = BACH1 + 0x40 * 4, BACH1 + 0x49 * 4, BACH1 + 0x48 * 4

    def level():
        qt.writew(wr, qt.readw(wr) | 0x1000)    # latch
        v = qt.readw(BACH1 + 0x4F * 4)
        qt.writew(wr, qt.readw(wr) & ~0x1000)
        return v

    qt.writew(BACH2 + 0x07 * 4, 0x0002)         # REG_DMA_INT_EN
    qt.writew(BACH1 + 0x01 * 4, 1 << 8 | 1 << 10)   # writer 16 kHz
    qt.writew(BACH1 + 0x77 * 4, 0x4000)         # WR_MONO
    qt.writew(wr, 0x000)                        # address (8-byte units)
    qt.writew(BACH1 + 0x4A * 4, 0x200)
    qt.writew(BACH1 + 0x4B * 4, 4096 // 8)      # 4 KiB buffer
    qt.writew(BACH1 + 0x4D * 4, 1024 // 8)      # overrun: the period
    qt.writew(BACH1 + 0x4E * 4, 256 // 8)       # underrun: 256 bytes
    qt.writew(ctl0, 0x0200)                     # WR_FULL clear pulse
    qt.writew(ctl0, 0x0000)
    qt.writew(ctl0, 0x4800)                     # FULL, OVERRUN enables
    qt.writew(wr, 0x8000)                       # WR_ENABLE
    qt.step(20 * 10 ** 6)
    check('20 ms into a 32 ms period: nothing yet', (level(),
          intc_raw(qt, 42)), (0, 0))
    qt.step(15 * 10 ** 6)
    check('a period in, plus the local buffer', level(), 128 + 8)
    check('WR_OVERRUN raises GIC SPI 74 (MS_IRQ 42)',
          (qt.readw(flags) & 0x23, intc_raw(qt, 42)), (0x02, 1))
    check('the tone in DRAM', qt.readw(buf + 4), 5656)
    qt.writew(BACH2 + 0x07 * 4, 0)
    check('BANK2 0x0E bit 1 gates it', intc_raw(qt, 42), 0)
    qt.writew(BACH2 + 0x07 * 4, 0x0002)
    qt.writew(ctl0, 0x8800)                     # ISR: OVERRUN off, UNDER on
    check('the ISR masks the overrun: low', intc_raw(qt, 42), 0)
    qt.writew(BACH1 + 0x4C * 4, 128)            # WR_SIZE: a period read
    qt.writew(wr, qt.readw(wr) ^ 0x2000)        # TRIG toggles
    check('TRIG takes WR_SIZE off the level', level(), 8)
    check('WR_UNDERRUN re-arms', (qt.readw(flags) & 1, intc_raw(qt, 42)),
          (1, 1))
    qt.writew(ctl0, 0x4800)                     # ISR: back to OVERRUN
    check('swapped back: low', intc_raw(qt, 42), 0)
    qt.step(200 * 10 ** 6)
    check('nobody reads: WR_FULL latches (an XRUN)',
          (qt.readw(flags) & 0x20, intc_raw(qt, 42)), (0x20, 1))
    qt.writew(ctl0, 0)                          # stop: enables off
    qt.writew(wr, qt.readw(wr) & ~0x8000)
    qt.writew(wr, qt.readw(wr) | 0x4000)        # INIT pulse
    qt.writew(wr, qt.readw(wr) & ~0x4000)
    qt.writew(ctl0, 0x0200)
    qt.writew(ctl0, 0x0000)
    check('stopped and INIT: level 0, FULL cleared, low',
          (level(), qt.readw(flags) & 0x20, intc_raw(qt, 42)), (0, 0, 0))


def test_i3_bach_playback(qt):
    print('msc313e BACH playback')
    ctl0, rd, flags = BACH1 + 0x40 * 4, BACH1 + 0x41 * 4, BACH1 + 0x48 * 4

    def level():
        qt.writew(rd, qt.readw(rd) | 0x1000)
        v = qt.readw(BACH1 + 0x47 * 4)
        qt.writew(rd, qt.readw(rd) & ~0x1000)
        return v

    def trig(units):
        qt.writew(BACH1 + 0x44 * 4, units)      # RD_SIZE
        qt.writew(rd, qt.readw(rd) ^ 0x2000)

    qt.writew(BACH1 + 0x01 * 4, 0 << 4)         # reader 8 kHz
    qt.writew(BACH1 + 0x77 * 4, 0xA000)         # RD_MONO | MONO_COPY
    qt.writew(rd, 0x000)
    qt.writew(BACH1 + 0x42 * 4, 0x220)          # MIU 0x01100000
    qt.writew(BACH1 + 0x43 * 4, 2048 // 8)
    qt.writew(BACH1 + 0x45 * 4, (2048 + 1024) // 8)
    qt.writew(BACH1 + 0x46 * 4, (2048 - 512) // 8)
    trig(2048 // 8)                             # the prefill
    check('TRIG adds RD_SIZE to the level', level(), 256)
    qt.writew(ctl0, 0x0100)                     # RD_EMPTY clear pulse
    qt.writew(ctl0, 0x0000)
    qt.writew(ctl0, 0x2400 | 0x0002)            # EMPTY, UNDERRUN; prefetch
    qt.writew(rd, qt.readw(rd) | 0x8000)        # RD_ENABLE
    qt.step(20 * 10 ** 6)
    check('20 ms at 16000 bytes/s played', level(), 256 - 40)
    check('above buffer - period: low', intc_raw(qt, 42), 0)
    qt.step(20 * 10 ** 6)
    check('a period played: RD_UNDERRUN raises it',
          (qt.readw(flags) & 0x1C, intc_raw(qt, 42)), (0x04, 1))
    qt.writew(ctl0, qt.readw(ctl0) & ~0x2000)   # ISR masks the underrun
    check('masked: low', intc_raw(qt, 42), 0)
    trig(512 // 8)                              # the copy refills a period
    qt.writew(ctl0, qt.readw(ctl0) | 0x2000)
    check('refilled and unmasked: low', (qt.readw(flags) & 0x04,
          intc_raw(qt, 42)), (0, 0))
    qt.step(300 * 10 ** 6)
    check('run dry: RD_EMPTY latches', qt.readw(flags) & 0x10, 0x10)
    qt.writew(ctl0, 0x0000)
    qt.writew(rd, qt.readw(rd) & ~0x8000)
    qt.writew(rd, qt.readw(rd) | 0x4000)
    qt.writew(rd, qt.readw(rd) & ~0x4000)
    check('stopped: low', intc_raw(qt, 42), 0)


I3_JPE = 0x1F264000
I3_VHE_CONF = 0x1F265000
I3_VHE_SW = 0x1F265200
I3_MFE = 0x1F264800                     # banks 0x1324-0x1325


def b64write(qt, a, data):
    qt.cmd('b64write 0x%x 0x%x %s' % (a, len(data),
                                       base64.b64encode(data).decode()))


def b64read(qt, a, n):
    return base64.b64decode(qt.cmd('b64read 0x%x 0x%x' % (a, n)).split()[1])


M6_VIF = riu(0x1304, 0)
M6_LDC0, M6_LDC1 = riu(0x12F0, 0), riu(0x12F1, 0)
M6_SCL_IN, M6_SCL_CROP = riu(0x1212, 0), riu(0x1217, 0)
M6_SCL_OUT = riu(0x1223, 0)


def m6_ldc_block(qt, ix, iy, ow, oh, out, delta, ldc0=M6_LDC0, ldc1=M6_LDC1):
    pos, dt = 0x00300000, 0x003000A0
    hdr = [0, 16, 32] + [0xFFFF] * 45 + [0, 16] + [0xFFFF] * 30
    b64write(qt, DRAM + pos, struct.pack('<80H', *hdr))
    b64write(qt, DRAM + dt, struct.pack('<2h', *delta) * (16 * 21 * 4))
    for reg, v in ((0x0B, 64), (0x0C, ix), (0x0D, iy), (0x54, 1),
                   (0x05, 0x00400000 // 32 & 0xFFFF), (0x06, 0),
                   (0x10, pos // 32 & 0xFFFF), (0x11, pos // 32 >> 16),
                   (0x03, dt // 32 & 0xFFFF), (0x04, dt // 32 >> 16)):
        qt.writew(ldc1 + reg * 4, v)
    for reg, v in ((0x0F, ow), (0x10, oh), (0x4C, ow), (0x4D, ow),
                   (0x24, out // 8 & 0xFFFF), (0x25, out // 8 >> 16),
                   (0x26, (out + 0x10000) // 8 & 0xFFFF),
                   (0x27, (out + 0x10000) // 8 >> 16)):
        qt.writew(ldc0 + reg * 4, v)
    qt.writew(ldc1 + 0x01 * 4, 1)
    return b64read(qt, DRAM + out, ow * oh)


def m6_sensor(qt, reg, val):
    """one GC5623 register over MIIC1, 16-bit address"""
    i2c = 0x1F223200
    qt.writew(i2c + 0x00 * 4, 0)
    qt.writeb(i2c + 0x01 * 4, 1)
    for v in (0x31 << 1, reg >> 8, reg & 0xFF, val):
        qt.writew(i2c + 0x02 * 4, v)
    qt.writeb(i2c + 0x01 * 4 + 1, 1)


def test_mercury6(qemu, tmp):
    print('Mercury6 (ssc359g): VIF frame start / end, scaler write DMA, '
          'LDC warp map')
    qt = QTest(qemu, 'ssc359g', [])
    try:
        m6_sensor(qt, 0x0202, 0x00)             # exposure: 64 lines
        m6_sensor(qt, 0x0203, 0x40)
        period = 1000000000 // 30
        qt.writew(M6_VIF + 0x60 * 4, 0xFFFC)
        qt.step(period + period // 8)
        check('VIF: frame start raised at the frame',
              qt.readw(M6_VIF + 0x70 * 4) & 3, 1)
        qt.step(period * 7 // 8)
        check('VIF: frame end at its active lines\' end',
              qt.readw(M6_VIF + 0x70 * 4) & 3, 3)
        qt.writew(M6_VIF + 0x6A * 4, 3)
        check('VIF: cleared', qt.readw(M6_VIF + 0x70 * 4) & 3, 0)
        qt.writew(M6_VIF + 0x60 * 4, 0xFFFF)

        iw, ih, src, dst = 32, 8, 0x00100000, 0x00200000
        ramp = bytes((y * 32 + x) & 0xFF for y in range(ih) for x in range(iw))
        b64write(qt, DRAM + src, ramp)
        b64write(qt, DRAM + src + 0x10000, bytes(iw * ih // 2))
        for reg, v in ((0x04, iw), (0x05, ih), (0x30, iw),
                       (0x08, src >> 4 & 0xFFFF), (0x09, src >> 20),
                       (0x10, (src + 0x10000) >> 4 & 0xFFFF),
                       (0x11, (src + 0x10000) >> 20)):
            qt.writew(M6_SCL_IN + reg * 4, v)
        for reg, v in ((0x13, 8), (0x14, 16), (0x15, 2), (0x16, 4),
                       (0x10, 1)):
            qt.writew(M6_SCL_CROP + reg * 4, v)
        for reg, v in ((0x04, 8), (0x05, 2), (0x30, 8),
                       (0x08, dst >> 4 & 0xFFFF), (0x09, dst >> 20),
                       (0x10, (dst + 0x10000) >> 4 & 0xFFFF),
                       (0x11, (dst + 0x10000) >> 20)):
            qt.writew(M6_SCL_OUT + reg * 4, v)
        qt.writew(M6_SCL_OUT + 0x01 * 4, 1)
        check('scaler: the kick clears itself',
              qt.readw(M6_SCL_OUT + 0x01 * 4) & 1, 0)
        check('scaler: the crop, scaled 2:1',
              b64read(qt, DRAM + dst, 16),
              bytes(ramp[(2 + 2 * y) * iw + 8 + 2 * x]
                    for y in range(2) for x in range(8)))

        ow, oh = 32, 16
        a = m6_ldc_block(qt, 24, 14, ow, oh, 0x00500000, (0, 0))
        check('LDC: done after the kick, the kick cleared',
              (qt.readw(M6_LDC1 + 0x38 * 4) >> 10 & 1,
               qt.readw(M6_LDC1 + 0x01 * 4) & 1), (1, 0))
        b = m6_ldc_block(qt, 24, 14, ow, oh, 0x00600000, (0, 8 * 16))
        c = m6_ldc_block(qt, 24, 14, ow, oh, 0x00700000, (4 * 16, 0))
        check('LDC: the scene is not flat there', len(set(a)) > 4, True)
        check('LDC: dx is in 1/16 pixel (+8 columns)',
              bytes(b[y * ow + x] for y in range(oh) for x in range(ow - 8)),
              bytes(a[y * ow + x + 8] for y in range(oh)
                    for x in range(ow - 8)))
        check('LDC: dy is in 1/16 pixel (+4 rows)',
              c[:(oh - 4) * ow], a[4 * ow:])
    finally:
        qt.close()


def test_m6_scl_jobs(qemu, tmp):
    print('Mercury6: scaler jobs queued within one frame, a buffer each')
    path = i6_image(tmp, 'm6jobs.bin')
    qt = QTest(qemu, 'ssc359g,flash-file=' + path, [])
    try:
        w, h, cq, ring = 64, 32, riu(0x1123, 0), 0x300000
        bufs = (0x1000000, 0x1100000, 0x1200000)
        cmds = []

        def reg(bank, r, v):
            cmds.append((v << 16 | 0xFFFF,
                         0x10 << 24 | (riu(bank, r) - RIU) // 4))
        for ya in bufs:
            for r, v in ((0x04, w), (0x05, h), (0x30, w),
                         (0x08, ya >> 4 & 0xFFFF), (0x09, ya >> 20),
                         (0x10, ya + w * h >> 4 & 0xFFFF),
                         (0x11, ya + w * h >> 20)):
                reg(0x1220, r, v)
            reg(0x1210, 0x23, 0x0100)
            reg(0x1220, 0x01, 0x800F)
            cmds.append((0xFFFF & ~0x0400, 0x20 << 24))     # WDMA_0_DONE
        reg(0x1033, 0x10, 0x1234)
        reg(0x1033, 0x11, 0)
        for i, (lo, hi) in enumerate(cmds):
            qt.writel(DRAM + ring + 8 * i, lo)
            qt.writel(DRAM + ring + 8 * i + 4, hi)
        for r, v in ((0x04, ring), (0x06, ring + 0x1000)):
            qt.writew(cq + r * 4, v >> 4 & 0xFFFF)
            qt.writew(cq + (r + 1) * 4, v >> 20)

        def state():
            return ([qt.readl(DRAM + a) != 0x01010101 for a in bufs],
                    qt.readw(riu(0x1033, 0x10)) == 0x1234,
                    qt.readw(cq + 0x45 * 4) >> 11 & 1)
        for a in bufs:
            for i in range(0, w * h, 4):
                qt.writel(DRAM + a + i, 0x01010101)
        qt.writew(riu(0x1033, 0x10), 0)
        end = ring + 8 * len(cmds)
        qt.writew(cq + 0x01 * 4, 1)
        qt.writew(cq + 0x09 * 4, end >> 20)
        qt.writew(cq + 0x08 * 4, end >> 4 & 0xFFFF)
        check('no frame yet: the queue waits, not idle', state(),
              ([False] * 3, False, 0))
        qt.writew(riu(0x1302, 0x28), 0)
        qt.writew(riu(0x1302, 0), 1)
        seen = []
        for _ in range(60):
            qt.step(5 * 1000000)
            v = state()
            if not seen or seen[-1] != v:
                seen.append(v)
        check('a frame fills one buffer, and the next job follows',
              seen[-3:], [([True, False, False], False, 0),
                          ([True, True, False], False, 0),
                          ([True] * 3, True, 1)])
        # the driver's way out of a wait with no frame to come
        qt.writew(riu(0x1302, 0), 0)
        qt.step(100 * 1000000)
        qt.writel(DRAM + end, 0xFFFF & ~0x0400)
        qt.writel(DRAM + end + 4, 0x20 << 24)
        qt.writel(DRAM + end + 8, 0)
        qt.writel(DRAM + end + 12, 0)
        qt.writew(cq + 0x08 * 4, end + 16 >> 4 & 0xFFFF)
        idle = [qt.readw(cq + 0x45 * 4) >> 11 & 1]
        qt.writew(riu(0x1210, 0x21), 0x0100)
        check('a forced event ends the wait',
              idle + [qt.readw(cq + 0x45 * 4) >> 11 & 1], [0, 1])
    finally:
        qt.close()


def test_m6_scl_rgb(qemu, tmp):
    print('Mercury6: a realtime scaler port with 4 bytes a pixel')
    path = i6_image(tmp, 'm6rgb.bin')

    def clip(v):
        return min(max(v >> 8, 0), 255)
    # reg 3 as the driver has it for ARGB, ABGR, BGRA, RGBA; B, G, R's bytes
    for fmt, b, g, r in ((0xA100, 0, 1, 2), (0x8900, 2, 1, 0),
                         (0x9E00, 3, 2, 1), (0xB600, 1, 2, 3)):
        qt = QTest(qemu, 'ssc359g,flash-file=' + path, [])
        try:
            w, h, pitch = 64, 32, 80
            nv12, rgb = 0x1000000, 0x1100000
            # an NV12 port of twice the size has a chroma pair a pixel
            for bank, at, second, ow, oh, stride, f in (
                    (0x1220, nv12, nv12 + 4 * w * h, 2 * w, 2 * h, 2 * w, 0),
                    (0x1222, rgb, rgb + 16, w, h, pitch, fmt)):
                for reg, v in ((0x03, f), (0x04, ow), (0x05, oh),
                               (0x30, stride),
                               (0x08, at >> 4 & 0xFFFF), (0x09, at >> 20),
                               (0x10, second >> 4 & 0xFFFF),
                               (0x11, second >> 20), (0x01, 0x800F)):
                    qt.writew(riu(bank, reg), v)
            b64write(qt, DRAM + rgb, b'\x11' * (pitch * h * 4))
            m6_sensor(qt, 0x0202, 0x01)         # or the picture is black
            m6_sensor(qt, 0x0203, 0x00)
            qt.writew(riu(0x1302, 0x28), 0)
            qt.writew(riu(0x1302, 0), 1)
            for _ in range(60):
                qt.step(5 * 1000000)
                if not qt.readw(riu(0x1222, 1)) & 1:
                    break
            y = b64read(qt, DRAM + nv12, w * h * 6)
            got = b64read(qt, DRAM + rgb, pitch * h * 4)
            bad, colours = 0, set()
            for i in range(h):
                for j in range(w):
                    k = 4 * w * h + i * 2 * w + 2 * j
                    l = 298 * (y[4 * i * w + 2 * j] - 16)
                    u, v = y[k] - 128, y[k + 1] - 128
                    want = [255] * 4
                    want[r] = clip(l + 409 * v + 128)
                    want[g] = clip(l - 100 * u - 208 * v + 128)
                    want[b] = clip(l + 516 * u + 128)
                    at = (i * pitch + j) * 4
                    bad += got[at:at + 4] != bytes(want)
                    colours.add(bytes(want))
            check('format 0x%04x: pixels unlike the NV12 port\'s' % fmt,
                  (bad, min(len(colours), 9)), (0, 9))
            check('format 0x%04x: nothing past the width' % fmt,
                  got[w * 4:pitch * 4], b'\x11' * ((pitch - w) * 4))
        finally:
            qt.close()


def test_ssc359g_nand(qemu, tmp):
    print('SSC359G on SPI NAND: the PNI\'s IPL, MoveDMA, IVE, the scaler\'s '
          'second interrupt, scatter-gather transmit')
    path = os.path.join(tmp, 'm6.nand')
    pcap = os.path.join(tmp, 'm6.pcap')
    # as a stock MC-H12S: no IPL blocks in the SNI, copies from 10 by the PNI
    img = bytearray(b'\xFF' * (64 * NAND_BLOCK))
    img[0:16] = b'MSTARSEMIUSFDCIS'
    img[0x10:0x13] = bytes([2, 0xC8, 0x51])
    img[0x20:0x26] = struct.pack('<HHH', 64, 2048, 64)
    img[0x2F:0x31] = bytes(2)
    img[NAND_RAW:NAND_RAW + 0x20] = b'PNI!' + bytes(8) + struct.pack(
        '<HH4H4H', 2, 0, 0, 10, 1, 0, 10, 1, 3, 5)
    img[10 * NAND_BLOCK:10 * NAND_BLOCK + 2048] = bytes(2048)
    img[11 * NAND_BLOCK:11 * NAND_BLOCK + 16] = (
        b'\x06\x00\x00\xEAIPL_' + struct.pack('<I', 0x200) + b'PNI1')
    open(path, 'wb').write(img)
    qt = QTest(qemu, 'ssc359g,sensor=imx577,flash-file=' + path,
               ['-netdev', 'user,id=n0,restrict=on',
                '-net', 'nic,netdev=n0,model=sstar-emac',
                '-object', 'filter-dump,id=f0,netdev=n0,file=' + pcap])

    def spi(n):                                 # through the intc's raw status
        n -= 32
        bank = 0x1009 if n < 64 else 0x1015
        return qt.readw(riu(bank, 0x5C + (n % 64 >> 4))) >> (n % 16) & 1

    def wr(base, regs):
        for reg, v in regs:
            qt.writew(base + reg * 4, v)

    try:
        check('the second copy of the PNI\'s IPL is staged',
              qt.readl(IMI + 12), int.from_bytes(b'PNI1', 'little'))
        for n in (77, 91, 92):
            qt.writew(riu(0x1009, 0x54 + (n - 32 >> 4)), 0)

        # MoveDMA: 4 lines of 8 from a pitch of 16 to one of 32
        dma, src, dst = riu(0x100B, 0), 0x00100000, 0x00200000
        ramp = bytes(range(64))
        b64write(qt, DRAM + src, ramp)
        b64write(qt, DRAM + dst, bytes(128))
        wr(dma, ((0x26, 0), (0x01, 1), (0x03, src & 0xFFFF), (0x04, src >> 16),
                 (0x05, dst & 0xFFFF), (0x06, dst >> 16), (0x07, 32), (0x08, 0),
                 (0x09, 8), (0x0A, 0), (0x0B, 16), (0x0C, 0),
                 (0x0D, 8), (0x0E, 0), (0x0F, 32), (0x10, 0), (0x00, 1)))
        out = b64read(qt, DRAM + dst, 128)
        check('MoveDMA: lines at both pitches',
              [out[32 * y:32 * y + 9] for y in range(4)],
              [ramp[16 * y:16 * y + 8] + b'\0' for y in range(4)])
        check('MoveDMA: done, SPI 92', (qt.readw(dma + 0x2A * 4), spi(92)),
              (1, 1))
        qt.writew(dma + 0x28 * 4, 1)
        check('MoveDMA: cleared', (qt.readw(dma + 0x2A * 4), spi(92)), (0, 0))
        wr(dma, ((0x01, 0), (0x07, 64), (0x00, 1)))
        check('MoveDMA: a plain copy', b64read(qt, DRAM + dst, 64), ramp)
        qt.writew(dma + 0x28 * 4, 1)

        # IVE at its Mercury6 place: x & x
        ive0, ive1 = riu(0x1190, 0), riu(0x1191, 0)
        a = src >> 16
        wr(ive1, ((0x04, 12), (0x05, 0), (0x06, 15), (0x07, 3),
                  (0x08, 0), (0x09, a), (0x0C, 0), (0x0D, a),
                  (0x0A, 0), (0x0B, dst >> 16), (0x14, 15), (0x15, 15),
                  (0x16, 15)))
        b64write(qt, DRAM + dst, bytes(64))
        qt.writew(ive0 + 0x10 * 4, 0xFE)
        qt.writew(ive0, 1)
        check('IVE: SPI 77, the picture', (spi(77), b64read(qt, DRAM + dst, 64)),
              (1, ramp))
        qt.writew(ive0 + 0x15 * 4, 1)
        check('IVE: cleared', spi(77), 0)

        # the memory-fed scaler device: its own mask group and interrupt
        top = riu(0x1210, 0)
        wr(M6_SCL_IN, ((0x04, 16), (0x05, 4), (0x30, 16), (0x08, src >> 4),
                       (0x09, src >> 20), (0x10, src >> 4), (0x11, src >> 20)))
        wr(M6_SCL_OUT, ((0x04, 16), (0x05, 4), (0x30, 16), (0x08, dst >> 4),
                        (0x09, dst >> 20), (0x10, dst + 0x1000 >> 4 & 0xFFFF),
                        (0x11, dst >> 20)))
        qt.writew(M6_SCL_OUT + 4, 1)
        qt.step(1000000)
        check('scaler: masked, no interrupt', spi(91), 0)
        qt.writew(top + 0x60 * 4, 0xF7FF)
        check('scaler: SPI 91, not the realtime device\'s 52',
              (spi(91), spi(52)), (1, 0))
        check('scaler: each group reads the one flag',
              [qt.readw(top + (0x46 + 0x10 * g) * 4) & 0x0800
               for g in range(4)], [0x0800] * 4)
        qt.writew(top + 0x49 * 4, 0x0804)
        check('scaler: the shared clear drops it', spi(91), 0)

        # two parts through the FIFO; TAR has only the driver's tag
        frame = bytes.fromhex('ffffffffffff000b3f0000010806') + bytes(range(50))
        parts = ((0x00300000, frame[:14]), (0x00310040, frame[14:]))
        qt.writew(EMAC + 0x2E4, 0x10)
        for i, (addr, data) in enumerate(parts):
            b64write(qt, DRAM + addr, data)
            v = len(data) | (0x800 if i == len(parts) - 1 else 0)
            for reg, val in ((0x2C4, addr & 0xFFFF), (0x2C8, addr >> 16),
                             (0x2CC, v), (0x2CC, v | 0x1000), (0x2CC, v)):
                qt.writew(EMAC + reg, val)
        qt.writel(EMAC_X32 + 2 * 0x00, 0x0C)
        qt.writel(EMAC_X32 + 2 * 0x0C, 0x00110000)
        qt.writel(EMAC_X32 + 2 * 0x10, len(frame))
        time.sleep(0.3)
        check('EMAC: a frame gathered from two parts',
              open(pcap, 'rb').read()[-len(frame):], frame)

        # the IPU's mailbox, where infinity6e has it
        ipu = 0x18000000
        qt.writel(ipu + 0x42004C, 1)
        qt.step(10 * 1000000)
        check('IPU: says it is up', qt.readl(ipu + 0x410014) & 1, 1)
        qt.writel(ipu + 0x611020, 2)
        check('IPU: stops', qt.readl(ipu + 0x611020) & 1, 1)

        # MoveDMA in slices: lines of one byte, more than one slice's worth
        n = 10000
        ramp = bytes(i * 7 & 0xFF for i in range(n))
        b64write(qt, DRAM + src, ramp)
        b64write(qt, DRAM + dst, bytes(n))
        wr(dma, ((0x01, 1), (0x07, n), (0x08, 0), (0x09, 1), (0x0B, 1),
                 (0x0D, 1), (0x0F, 1), (0x00, 1)))
        check('MoveDMA: a long copy is not done in the write',
              (qt.readw(dma + 0x2A * 4), spi(92)), (0, 0))
        qt.step(1000000)
        check('MoveDMA: done later, SPI 92',
              (qt.readw(dma + 0x2A * 4), spi(92)), (1, 1))
        check('MoveDMA: all of it', b64read(qt, DRAM + dst, n), ramp)
        qt.writew(dma + 0x28 * 4, 1)
        # the longest: 2^28 - 1 lines of one byte, all onto one
        t = time.monotonic()
        wr(dma, ((0x07, 0xFFFF), (0x08, 0x0FFF), (0x0B, 0), (0x0F, 0),
                 (0x00, 1)))
        check('MoveDMA: the longest copy does not hold QEMU',
              (qt.readw(dma + 0x2A * 4), time.monotonic() - t < 2), (0, True))
    finally:
        qt.close()

    # one-page blocks, the SNI in the last too, leave no page for a PNI:
    # nothing is read past the image's end
    one = bytearray(b'\xFF' * 0x240)
    one[0:16] = b'MSTARSEMIUSFDCIS'
    one[0x20:0x26] = struct.pack('<HHH', 0x40, 0x200, 1)
    one[0x2F:0x31] = bytes(2)
    short = os.path.join(tmp, 'm6-short.nand')
    open(short, 'wb').write(one * 8)
    p = subprocess.run([qemu, '-M', 'ssc359g,flash-file=' + short, '-display',
                        'none', '-nodefaults', '-S', '-monitor', 'stdio'],
                       input='quit\n', capture_output=True, text=True,
                       timeout=60)
    check('a block with no room for a PNI is refused, no crash',
          (p.returncode, 'naming a good IPL block' in p.stderr), (1, True))


def test_i3_jpe(qt):
    def r(i):
        return I3_JPE + 4 * i

    def irq():                                  # GIC SPI 61, intc IRQ 29
        return qt.readw(riu(0x1009, 0x5C + 1)) >> 13 & 1

    w, h, src, out = 64, 32, 0x00100000, 0x00200000
    qt.writew(riu(0x1009, 0x54 + 1), 0)         # unmask MS_IRQ 16-31
    b64write(qt, DRAM + src,
             bytes([200] * (w * h)) + bytes([128] * (w * h // 2)))
    b64write(qt, DRAM + out, bytes(256))
    qt.writew(r(0x1C), 0)
    qt.writew(r(0x00), 0x03)                    # the stale start of _EncFire
    qt.writew(r(0x00), 0x00)                    # soft_rstz low
    qt.writew(r(0x00), 0x02)
    for i, (a, v) in enumerate(((out, 0), (out + 0xFFF, 1))):
        qt.writew(r(0x3C), a >> 2 & 0xFFFF)
        qt.writew(r(0x3D), a >> 18 | v << 14)
        qt.writew(r(0x3E), 1)
    qt.writew(r(0x3B), 1)                       # set_adr
    qt.writew(r(0x1D), 0x1FF)
    check('JPE: irq clear reads back 0', qt.readw(r(0x1D)), 0)
    qt.writew(r(0x01), w)
    qt.writew(r(0x02), h)
    qt.writew(r(0x5E), (w >> 4) * 0x101)
    qt.writew(r(0x03), 0)                       # tbc_mode: software
    for i in range(128):
        qt.writew(r(0x4A), 1 + (i & 7))
        qt.writew(r(0x49), 1 | i << 8)          # write entry i
        qt.writew(r(0x48), 1 << 12)
    check('JPE: table write done', qt.readw(r(0x49)) & 4, 4)
    qt.writew(r(0x49), qt.readw(r(0x49)) | 2)
    check('JPE: done_clr clears it', qt.readw(r(0x49)) & 4, 0)
    qt.writew(r(0x49), 77 << 8)                 # read entry 77 back
    qt.writew(r(0x48), 1 << 12)
    check('JPE: Q table entry reads back', (qt.readw(r(0x49)) & 4,
                                            qt.readw(r(0x4B))), (4, 6))
    qt.writew(r(0x03), 1 << 6)
    qt.writew(r(0x06), src >> 8 & 0xFFFF)
    qt.writew(r(0x07), src >> 24)
    qt.writew(r(0x0A), (src + w * h) >> 8 & 0xFFFF)
    qt.writew(r(0x0B), (src + w * h) >> 24)
    qt.step(10 ** 7)
    check('JPE: the stale start was cancelled by the reset',
          (qt.readw(r(0x1E)), irq()), (0, 0))
    qt.writew(r(0x00), 0x03)                    # frame_start
    check('JPE: frame_start reads back 0', qt.readw(r(0x00)) & 1, 0)
    qt.step(10 ** 7)
    check('JPE: frame done, GIC SPI 61 (intc IRQ 29)',
          (qt.readw(r(0x1E)), irq()), (1, 1))
    qt.writew(r(0x3B), 1 << 13)                 # rchk_en: s0 instead
    s0 = (qt.readw(r(0x44)) | qt.readw(r(0x45)) << 16) << 2
    qt.writew(r(0x3B), 0)
    wptr = (qt.readw(r(0x44)) | qt.readw(r(0x45)) << 16) << 2
    size = wptr - s0 + (qt.readw(r(0x42)) & 3) + 1
    check('JPE: rchk_en reads the start back', s0, out)
    scan = b64read(qt, DRAM + out, size + 4)
    check('JPE: a scan of more than the EOI', size > 16, True)
    check('JPE: it ends in EOI at the reported size',
          scan[size - 2:size + 1], b'\xff\xd9\x00')
    qt.writew(r(0x1D), 1)
    check('JPE: clearing frame done drops the line',
          (qt.readw(r(0x1E)), irq()), (0, 0))


def test_i3_vhe(qt):
    def sw(i, v):
        qt.writel(I3_VHE_SW + 8 * i, v & 0xFFFF)
        qt.writel(I3_VHE_SW + 8 * i + 4, v >> 16)

    def swr(i):
        return (qt.readl(I3_VHE_SW + 8 * i) & 0xFFFF |
                (qt.readl(I3_VHE_SW + 8 * i + 4) & 0xFFFF) << 16)

    def irq():                                  # GIC SPI 53, intc IRQ 21
        return qt.readw(riu(0x1009, 0x5C + 1)) >> 5 & 1

    w, h, src, out, nals = 64, 64, 0x00300000, 0x00400000, 0x00500000
    rec = (0x00600000, 0x00700000)
    pic = bytes((x * 4 if y < 32 else 255 - x * 4) & 0xFF
                for y in range(h) for x in range(w))
    b64write(qt, DRAM + src, pic + bytes([128] * (w * h // 2)))
    check('VHE: swreg0, the H2 product ID', swr(0) >> 16, 0x4832)
    for f in range(2):
        qt.writew(I3_VHE_CONF + 4 * 0x01, 0)    # _sw_rst
        qt.writew(I3_VHE_CONF + 4 * 0x01, 1)
        qt.writew(I3_VHE_CONF + 4 * 0x04, 0xF00)
        qt.writew(I3_VHE_CONF + 4 * 0x48, 0)
        if not f:
            check('VHE: conf irq clear reads back 0',
                  qt.readw(I3_VHE_CONF + 4 * 0x04), 0)
        regs = {
            4: 1 << 29 | 3 << 23 | 2 << 19 | 1 << 6 | 2 << 3 | 4,
            5: (w // 8) << 22 | (h // 8) << 11 | (0 if f else 1) << 1,
            6: 2 << 20 | 0xE << 11 | 5 << 7 | 1 << 1,
            7: 30 << 26 | 30 << 8,
            8: out + 100, 9: 0x10000, 10: nals, 11: f,
            12: src, 13: src + w * h,
            15: rec[f], 16: rec[f] + w * h,
            17: 1 << 6, 18: rec[0], 19: rec[0] + w * h,
            38: 1 << 28 | w << 6,
            164: (1 if f else 19) << 26,
        }
        for i in range(1, 165):
            sw(i, regs.get(i, 0))
        sw(5, regs[5] | 1)                      # ENC_E
        qt.step(2 * 10 ** 7)
        size = swr(9)
        data = b64read(qt, DRAM + out + 100, size)
        what = 'VHE: %s frame: ' % ('P' if f else 'I')
        check(what + 'swreg1 = IRQ | FRAME_RDY, ENC_E cleared',
              (swr(1), swr(5) & 1), (5, 0))
        check(what + 'interrupt on GIC SPI 53 (intc IRQ 21)', irq(), 1)
        check(what + 'NAL at BASE_OUTBS_ADDR (start code, type)',
              data[:6], bytes.fromhex('00000001' + ('0201' if f else '2601')))
        check(what + 'swreg9 bytes, ending in the trailing bits',
              size > 8 and data[-1] != 0, True)
        check(what + 'the NAL size table', struct.unpack(
            '<II', b64read(qt, DRAM + nals, 8)), (size, 0))
        qt.writew(I3_VHE_CONF + 4 * 0x48, 0xF)
        check(what + 'conf 0x48 masks the line', irq(), 0)
        sw(1, 0)                                # what _isr_func() does
        qt.writew(I3_VHE_CONF + 4 * 0x48, 0)
        check(what + 'swreg1 = 0 drops it', irq(), 0)
    check('VHE: the reconstruction is in DRAM for the next frame',
          b64read(qt, DRAM + rec[0], 4) != bytes(4), True)
    # a row length of 1, YUYV then NV12: chroma read inside the row
    for fmt in (2, 1):
        sw(38, fmt << 28 | 1 << 6)
        sw(9, 0x10000)                          # swreg9 holds the last size
        sw(5, regs[5] | 1)
        qt.step(2 * 10 ** 7)
        check('VHE: a row length of 1 (%s) still codes a frame' %
              ('YUYV' if fmt == 2 else 'NV12'), (swr(1), swr(5) & 1), (5, 0))
        sw(1, 0)


# The header bits h264_enc.c writes for a 32x32 stream at QP 26: SPS, PPS
# and the IDR slice header, Main profile with CABAC (ending in the
# cabac_alignment_one_bits), then a P slice header (cabac_init_idc 0); and
# Baseline with CAVLC, 225 bits.
MFE_CABAC_IDR = bytes.fromhex('00000001674d401e95a25a6c040000000168ee388000'
                              '00000165b804ff')
MFE_CABAC_P = bytes.fromhex('0000000141e023')
MFE_CAVLC_IDR = bytes.fromhex('000000016742401e95a25a6c040000000168ce388000'
                              '00000165b80480')
MFE_W, MFE_H, MFE_SRC, MFE_OUT = 32, 32, 0x00800000, 0x00900000
MFE_REC = (0x00A00000, 0x00B00000)


def mfe_frame(qt, f, pic, hdr, nbits, cabac=True, pitch=MFE_W, yuyv=False):
    """One frame as mfe6_ios.c _enc_fire() runs it; returns the output."""
    def r(i):
        return I3_MFE + 4 * i

    w, h, src, rec = MFE_W, MFE_H, MFE_SRC, MFE_REC
    b64write(qt, DRAM + src, pic)
    b64write(qt, DRAM + rec[f & 1], bytes(w * h * 3 // 2))
    qt.writew(r(0x1C), 0)
    qt.writew(r(0x03), cabac << 13 | 1 << 6)
    reg00 = 2 << 2 | (1 if f else 0) << 4 | 26 << 8     # H.264, P, qscale
    qt.writew(r(0x00), reg00)                   # soft_rstz low, then high
    qt.writew(r(0x00), reg00 | 2)
    qt.writew(r(0x01), w)
    qt.writew(r(0x02), h)
    qt.writew(r(0x90), pitch)
    qt.writew(r(0xF3), int(yuyv))
    for reg, a in ((0x06, src), (0x08, src + w * h),
                   (0x0A, rec[~f & 1]), (0x0E, rec[~f & 1] + w * h),
                   (0x12, rec[f & 1]), (0x14, rec[f & 1] + w * h)):
        qt.writew(r(reg), a >> 8 & 0xFFFF)
        qt.writew(r(reg + 1), a >> 24)
    for a, i in ((MFE_OUT, 0), (MFE_OUT + 0xFFFF, 1)):  # set_outbs_addr
        qt.writew(r(0x3E), 0)
        qt.writew(r(0x3C), a >> 3 & 0xFFFF)
        qt.writew(r(0x3D), a >> 19 | i << 14)
        qt.writew(r(0x3E), 1)
    qt.writew(r(0x1D), 0xFF)
    qt.writew(r(0x00), reg00 | 3)               # frame start
    words = (nbits + 15) // 16
    qt.writew(r(0x47), (words - 1) << 5)
    for i in range(words):                      # put_coded_bits()
        n = min(16, nbits - 16 * i)
        qt.writew(r(0x46), hdr[2 * i] << 8 | (hdr[2 * i + 1] if n > 8 else 0))
        qt.writew(r(0x47), (words - 1) << 5 | (n if i == words - 1 else 15))
        qt.writew(r(0x48), 1 << 11)
    qt.step(2 * 10 ** 7)
    bits = qt.readw(r(0x42)) | (qt.readw(r(0x43)) & 0xFF) << 16
    return bits, b64read(qt, DRAM + MFE_OUT, bits // 8)


def test_i3_mfe(qt):
    def irq():                                  # GIC SPI 60, intc IRQ 28
        return qt.readw(riu(0x1009, 0x5C + 1)) >> 12 & 1

    w, h = MFE_W, MFE_H
    size = w * h * 3 // 2
    # luma 100, chroma 128: MB 0 has no neighbours to predict 100 from
    # (I_PCM), the others are Intra16x16 with H or V prediction
    flat = bytes([100] * (w * h)) + bytes([128] * (w * h // 2))
    moved = bytearray(flat)
    for y in range(16, 32):                     # MB 3 changes: I_PCM
        moved[y * w + 16:y * w + 32] = bytes(range(y, y + 16))
    moved = bytes(moved)

    hdr = MFE_CABAC_IDR
    bits, data = mfe_frame(qt, 0, flat, hdr, 8 * len(hdr))
    what = 'MFE: CABAC IDR frame: '
    check(what + 'frame done, GIC SPI 60 (intc IRQ 28)',
          (qt.readw(I3_MFE + 4 * 0x1E) & 0xFF, irq()), (1, 1))
    check(what + 'the FDC header bits lead the output', data[:len(hdr)], hdr)
    pcm = data.find(bytes([100] * 256))
    check(what + 'I_PCM samples from a byte boundary after the flush, '
          'whole bytes, the trailing bits', (bits % 8, pcm, data[-1] != 0),
          (0, len(hdr) + 2, True))
    # what ffmpeg -err_detect explode decodes to the picture (the I_PCM
    # bin and flush before the samples, the Intra16x16 mb_types, chroma
    # modes, mb_qp_delta, coded_block_flags and end_of_slice after them)
    check(what + 'the slice data', (data[len(hdr):pcm].hex(),
                                    data[pcm + 384:].hex()),
          ('fef8', 'fac9242e0e'))
    check(what + 'the reconstruction', b64read(qt, DRAM + MFE_REC[0], size),
          flat)
    check('MFE: the sum of the qsteps of all MBs but the first (msb2)',
          qt.readw(I3_MFE + 4 * 0xF5) | qt.readw(I3_MFE + 4 * 0xF6) << 16, 0)
    qt.writew(I3_MFE + 4 * 0x27, 650)           # qp2qs(26)
    bits, data = mfe_frame(qt, 0, flat, hdr, 8 * len(hdr))
    check('MFE: ... with the frame qstep set, 3 x it',
          qt.readw(I3_MFE + 4 * 0xF5) | qt.readw(I3_MFE + 4 * 0xF6) << 16,
          3 * 650)
    qt.writew(I3_MFE + 4 * 0x27, 0)
    qt.writew(I3_MFE + 4 * 0x1D, 1)
    check('MFE: clearing frame done drops the line',
          (qt.readw(I3_MFE + 4 * 0x1E), irq()), (0, 0))

    hdr = MFE_CABAC_P
    bits, data = mfe_frame(qt, 1, flat, hdr, 8 * len(hdr))
    check('MFE: CABAC P frame, nothing moved: P_Skip, end_of_slice_flag',
          (qt.readw(I3_MFE + 4 * 0x1E) & 0xFF, data[:len(hdr)],
           data[len(hdr):].hex()), (1, hdr, '2fa0'))
    bits, data = mfe_frame(qt, 2, moved, hdr, 8 * len(hdr))
    pcm = data.find(moved[16 * w + 16:16 * w + 32])
    check('MFE: CABAC P frame, one MB moved: three P_Skip and an I_PCM',
          (data[len(hdr):pcm].hex(), data[pcm + 384:].hex()),
          ('45ec40', 'fe80'))
    check('MFE: the reconstruction, the reference of the next frame',
          b64read(qt, DRAM + MFE_REC[0], size), moved)

    hdr = MFE_CAVLC_IDR
    bits, data = mfe_frame(qt, 0, flat, hdr, 225, cabac=False)
    check('MFE: CAVLC IDR frame: its header, then the slice data',
          (qt.readw(I3_MFE + 4 * 0x1E) & 0xFF, data[:len(hdr) - 1],
           data.find(bytes([100] * 256)) > 0), (1, hdr[:-1], True))
    # a YUYV source with a pitch shorter than its row: what lies past the
    # pitch reads as 0, nothing past the model's row buffer
    qt.writew(I3_MFE + 4 * 0x1D, 1)
    bits, data = mfe_frame(qt, 0, flat, hdr, 225, cabac=False, pitch=1,
                           yuyv=True)
    check('MFE: a YUYV pitch of 1 still codes a frame',
          (qt.readw(I3_MFE + 4 * 0x1E) & 0xFF, data[:len(hdr) - 1]),
          (1, hdr[:-1]))
    qt.writew(I3_MFE + 4 * 0xF3, 0)


I3_ISP0 = riu(0x1302, 0)
I3_MIIC1 = 0x1F223200
ISP_W, ISP_H = 320, 240
ISP_AE = 0x02000000                             # MIU addresses
ISP_AWB = 0x02002000
ISP_ML = 0x02004000
ISP_HIS = 0x02006000
ISP_Y = 0x02010000
ISP_C = 0x02020000


def i3_sensor(qt, reg, val):
    """One JX-F22 register over MIIC1 in byte mode (START, 0x80, reg, val)."""
    for r, v in ((0x01, 1), (0x02, 0x80), (0x02, reg), (0x02, val),
                 (0x01, 0x100)):
        qt.writew(I3_MIIC1 + 4 * r, v)


def i3_isp_frames(qt, n):
    qt.step(n * 10 ** 9 // 30 + 1)


def i3_isp_block(qt, base, i, bpb):
    return list(b64read(qt, DRAM + base + i * bpb, bpb))


def test_i3_isp(qt):
    print('msc313e ISP pipeline and statistics, scaler output')
    w, h = ISP_W, ISP_H
    # the sensor: 1x gain, 300 rows of 1125, a 320x240 window
    for reg, val in ((0x00, 0), (0x01, 300 & 0xFF), (0x02, 300 >> 8),
                     (0x22, 0x65), (0x23, 0x04), (0x24, w // 2),
                     (0x25, h), (0x26, 0)):
        i3_sensor(qt, reg, val)
    # ISP on with OBC and WBG1, BGGR, the crop; the app's BT.601 matrix
    # (rows Cr, Y, Cb) with Cb/Cr + 128; both gammas off
    qt.writew(I3_ISP0 + 4 * 0x00, 0x17)
    qt.writew(I3_ISP0 + 4 * 0x11, 2)
    qt.writew(I3_ISP0 + 4 * 0x14, w - 1)
    qt.writew(I3_ISP0 + 4 * 0x15, h - 1)
    for i, v in enumerate((0x200, 0x1E53, 0x1FAD, 0x132, 0x259, 0x75,
                           0x1F53, 0x1EAD, 0x200)):
        qt.writew(I3_ISP0 + 4 * (0x3D + i), v)
    qt.writew(I3_ISP0 + 4 * 0x3C, 0x181)
    qt.writew(riu(0x1303, 0x67), 0x4040)        # black 0x40 (10-bit)
    qt.writew(riu(0x1303, 0x69), 0x4040)
    for reg in range(0x6A, 0x6E):               # OBC gains 1.0
        qt.writew(riu(0x1303, reg), 0x400)
    for reg in (0x48, 0x4A, 0x4C, 0x4E):        # WBG1 gains 1.0
        qt.writew(riu(0x1308, reg), 0x400)
    # 8x8 AE and AWB blocks of 40x30, and where they go
    for reg, v in ((0x01, w // 8 - 1), (0x02, h // 8 - 1), (0x03, 0x0707),
                   (0x51, w // 8 - 1), (0x52, h // 8 - 1), (0x53, 0x0707)):
        qt.writew(riu(0x1305, reg), v)
    # the histogram on the same 8x8 grid: window 0 all of it, window 1
    # the 2x2 blocks from (2, 2)
    for reg, v in ((0x61, w // 8 - 1), (0x62, h // 8 - 1), (0x63, 0x0707),
                   (0x70, 0x0700), (0x71, 0x0700), (0x72, 0x0102),
                   (0x73, 0x0102), (0x60, 0x0C)):
        qt.writew(riu(0x1305, reg), v)
    for reg, a in ((0x06, ISP_AE), (0x10, ISP_AE + 0x1000),
                   (0x08, ISP_AWB), (0x12, ISP_AWB + 0x1000),
                   (0x0A, ISP_HIS), (0x14, ISP_HIS + 0x2F0)):
        qt.writew(riu(0x1305, reg), a >> 4 & 0xFFFF)
        qt.writew(riu(0x1305, reg + 1), a >> 20)
    # SC1 FRM, one 64x48 NV12 buffer
    dma = 0x1213
    for reg, v in ((0x08, ISP_Y >> 3 & 0xFFFF), (0x09, ISP_Y >> 19),
                   (0x10, ISP_C >> 3 & 0xFFFF), (0x11, ISP_C >> 19),
                   (0x18, 0), (0x1A, 64), (0x1B, 48), (0x1E, 0x8),
                   (0x01, 0x8000)):
        qt.writew(riu(dma, reg), v)
    # the R, G, B histograms in front of the luma windows are not the
    # model's to write: mark them and see the mark survive the frames
    b64write(qt, DRAM + ISP_HIS, b'\x5a' * 240)
    qt.writew(I3_ISP0 + 4 * 0x28, 0xBFFF)       # unmask VSYNC: streaming
    i3_isp_frames(qt, 2)

    # block (2, 3), the middle of the logo: its 80 % white under the
    # tungsten light (R 0.82, B 0.40 of G) over the navy, less black 0 by
    # OBC, as 12 bits >> 4
    logo = i3_isp_block(qt, ISP_AE, 26, 4)
    check('ISP AE block: R, G, B, Y of the logo under tungsten', logo,
          [36, 45, 19, 39])
    check('ISP AWB block: R, G, B', i3_isp_block(qt, ISP_AWB, 26, 3),
          [36, 45, 19])
    his = struct.unpack('<256H', b64read(qt, DRAM + ISP_HIS + 240, 512))
    check('ISP histogram: window 0 counts its 64 blocks by Y / 2, the '
          'logo block among them; window 1 its 4',
          (sum(his[:128]), his[39 >> 1] >= 1, sum(his[128:])), (64, True, 4))
    check('ISP histogram: the R, G, B parts before the windows untouched',
          b64read(qt, DRAM + ISP_HIS, 240), b'\x5a' * 240)
    i3_sensor(qt, 0x01, 600 & 0xFF)             # twice the exposure
    i3_sensor(qt, 0x02, 600 >> 8)
    i3_isp_frames(qt, 1)
    check('ISP AE block: twice the exposure, twice the statistics',
          i3_isp_block(qt, ISP_AE, 26, 4), [73, 91, 39, 79])
    i3_sensor(qt, 0x00, 0x10)                   # and 2x gain: B doubles,
    i3_isp_frames(qt, 1)                        # R and G clip in the white
    check('ISP AE block: and 2x analog gain',
          i3_isp_block(qt, ISP_AE, 26, 4)[2], 79)
    i3_sensor(qt, 0x00, 0)
    i3_sensor(qt, 0x01, 300 & 0xFF)
    i3_sensor(qt, 0x02, 300 >> 8)
    i3_isp_frames(qt, 1)

    def nv12(x, y):
        yy = b64read(qt, DRAM + ISP_Y + y * 64 + x, 1)[0]
        c = b64read(qt, DRAM + ISP_C + y // 2 * 64 + (x & ~1), 2)
        return [yy, c[0], c[1]]

    # a stroke of the logo, linear (no gamma): yellow-green before WB
    check('scaler: the ISP picture, the logo yellow-green before WB',
          nv12(17, 19), [90, 101, 124])
    qt.writew(riu(0x1308, 0x48), 1249)          # WBG1 R 1/0.82
    qt.writew(riu(0x1308, 0x4C), 2560)          # WBG1 B 1/0.40
    i3_isp_frames(qt, 1)
    check('scaler: WB gains make it neutral', nv12(17, 19), [102, 128, 128])
    check('ISP statistics stay before WB', i3_isp_block(qt, ISP_AE, 26, 4),
          logo)

    # a 10-to-10 gamma through the menuload (SRAMs 10-12): all to 512
    qt.cmd('b64write 0x%x 0x200 %s' % (DRAM + ISP_ML, base64.b64encode(
        struct.pack('<256H', *[512] * 256)).decode()))
    for sram in (10, 11, 12):
        for reg, v in ((0x00, 0x9100 | sram), (0x03, ISP_ML >> 4 & 0xFFFF),
                       (0x04, ISP_ML >> 20), (0x01, 255), (0x02, 0),
                       (0x07, 1)):
            qt.writew(riu(0x1306, reg), v)
    qt.writew(riu(0x1306, 0x07), 2)
    qt.writew(I3_ISP0 + 4 * 0x46, 0xFFF)        # on, the top at 0x3FF
    i3_isp_frames(qt, 1)
    check('ISP gamma from the menuload: a flat curve, a flat picture',
          [nv12(4, 44), nv12(36, 20)], [[128, 128, 128]] * 2)
    qt.writew(I3_ISP0 + 4 * 0x46, 0)
    qt.writew(I3_ISP0 + 4 * 0x00, 0)            # ISP off: the test pattern
    i3_isp_frames(qt, 1)
    check('scaler: the test pattern with the ISP off: navy, the logo',
          [nv12(0, 0), nv12(14, 18)[0]], [[50, 146, 122], 235])
    qt.writew(I3_ISP0 + 4 * 0x28, 0xFFFF)
    qt.writew(riu(dma, 0x01), 0)


def hmp(qemu, args, cmds):
    """Run QEMU with an HMP monitor on stdio; return what it printed."""
    p = subprocess.run([qemu] + args + ['-display', 'none', '-nodefaults',
                                        '-monitor', 'stdio'],
                       input='\n'.join(cmds + ['quit']) + '\n',
                       capture_output=True, text=True, timeout=60)
    return p.stdout + p.stderr


def qmp(sock_path, cmd, **args):
    """One QMP command on the monitor socket; returns its 'return'."""
    with socket.socket(socket.AF_UNIX) as sk:
        sk.settimeout(30)
        sk.connect(sock_path)
        f = sk.makefile('rw', buffering=1)
        f.readline()                            # greeting
        for c, a in (('qmp_capabilities', {}), (cmd, args)):
            f.write(json.dumps({'execute': c, 'arguments': a}) + '\n')
            while True:
                r = json.loads(f.readline())
                if 'return' in r or 'error' in r:
                    break
    return r.get('return', r.get('error'))


def test_migration(qemu, tmp, path):
    print('migration')
    mig = os.path.join(tmp, 'ssr621q.mig')
    out = hmp(qemu, ['-M', 'ssr621q', '-S'],
              ['migrate file:' + mig, 'info migrate'])
    check('state saved', 'completed' in out and 'Assertion' not in out and
          os.path.getsize(mig) > 0, True)
    out = hmp(qemu, ['-M', 'ssr621q', '-S', '-incoming', 'file:' + mig],
              ['info status', 'xp /1hx 0x%x' % riu(0x1038, 0x33)])
    check('and loaded back, RIU state included',
          'error' not in out.lower() and '0x1101' in out, True)
    out = hmp(qemu, ['-M', 'ssr621q,flash-file=' + path, '-S'],
              ['migrate file:' + os.path.join(tmp, 'blocked.mig')])
    check('file-backed flash blocks migration', 'written through' in out,
          True)


def sxz_rc_literals(data, pb=2):
    """LZMA2 chunk of literals as the vendor's sz codes them: direct bits."""
    low, rng, cache, cache_size, out = 0, 0xFFFFFFFF, 0, 1, bytearray()
    prob = [1024] * (12 * 16)

    def shift():
        nonlocal low, cache, cache_size
        if low < 0xFF000000 or low >= 1 << 32:
            carry = low >> 32
            byte = cache
            while cache_size:
                out.append((byte + carry) & 0xFF)
                byte = 0xFF
                cache_size -= 1
            cache = (low >> 24) & 0xFF
        cache_size += 1
        low = (low << 8) & 0xFFFFFFFF

    def norm():
        nonlocal rng
        while rng < 1 << 24:
            rng = (rng << 8) & 0xFFFFFFFF
            shift()

    for pos, byte in enumerate(data):
        i = pos & ((1 << pb) - 1)           # state 0: is_match is 0
        bound = (rng >> 11) * prob[i]
        rng = bound
        prob[i] += (2048 - prob[i]) >> 5
        norm()
        for bit in range(7, -1, -1):
            rng >>= 1
            if (byte >> bit) & 1:
                low += rng
            norm()
    for _ in range(5):
        shift()
    packed = bytes(out)
    un, pk = len(data) - 1, len(packed) - 1
    return bytes([0xE0 | (un >> 16), (un >> 8) & 0xFF, un & 0xFF,
                  pk >> 8, pk & 0xFF, 0x5D]) + packed + b'\0'


def sxz_vli(v):
    out = bytearray()
    while v >= 0x80:
        out.append((v & 0x7F) | 0x80)
        v >>= 7
    out.append(v)
    return bytes(out)


def sxz_block(data, stored):
    """An XZ block: header, LZMA2, padding, CRC32 of the unpacked data."""
    if stored:
        lz = bytes([1, (len(data) - 1) >> 8, (len(data) - 1) & 0xFF]) + data + b'\0'
    else:
        lz = sxz_rc_literals(data)
    hdr = b'\xC0' + sxz_vli(len(lz)) + sxz_vli(len(data)) + b'\x21\x01\x00'
    hdr = bytes([4]) + hdr
    hdr = hdr.ljust(16, b'\0')
    hdr += struct.pack('<I', zlib.crc32(hdr))
    return hdr + lz + bytes(-len(lz) & 3) + struct.pack('<I', zlib.crc32(data))


def sxz_file(blocks):
    """The vendor's multi-core file: the blocks round-robin in 0x20 chunks."""
    head = b'sstarXZ' + bytes([len(blocks), 0x20])
    for packed, data in blocks:
        head += sxz_vli(len(packed)) + sxz_vli(len(data))
    head = head.ljust((len(head) + 15) & ~15, b'\0')
    body, off, more = bytearray(), 0, True
    while more:
        more = False
        for packed, _ in blocks:
            if off < len(packed):
                body += packed[off:off + 0x20].ljust(0x20, b'\0')
                more = True
        off += 0x20
    return head + bytes(body) + b'SZ'


def test_ssc029_rtcpwc(qemu, tmp):
    print('ssc029: RTC, the alarm, power down and wake on it')
    path = os.path.join(tmp, 'iford-rtc.bin')
    img = b'\x06\x00\x00\xEAIPL_' + struct.pack('<I', 0x200)
    open(path, 'wb').write(img.ljust(0x1000000, b'\xFF'))
    qt = QTest(qemu, 'ssc029,flash-file=' + path, ['-rtc', 'clock=vm'])
    pwc = riu(0x0034, 0)
    iso = lambda: (qt.writew(pwc + 0x30 * 4, 1), qt.writew(pwc + 0x32 * 4, 1))

    def write32(flag, val):
        qt.writew(pwc + 0x04 * 4, val & 0xFFFF)
        qt.writew(pwc + 0x05 * 4, val >> 16)
        qt.writew(pwc + 0x00 * 4, flag)
        iso()
        qt.writew(pwc + 0x00 * 4, 0)

    def count():
        qt.writew(pwc + 0x0E * 4, 1)
        return qt.readw(pwc + 0x0C * 4) | qt.readw(pwc + 0x0D * 4) << 16

    def alarm_int():
        return qt.readw(pwc + 0x08 * 4) >> 1 & 1

    try:
        check('RTC: its 32 kHz clock', qt.readw(pwc + 0x13 * 4) & 2, 2)
        qt.writew(pwc + 0x30 * 4, 1)
        check('RTC: ISO acks', qt.readw(pwc + 0x31 * 4) & 1, 1)
        qt.writew(pwc + 0x32 * 4, 1)
        check('RTC: and clears', qt.readw(pwc + 0x31 * 4) & 1, 0)
        write32(1 << 1, 0x12345678)
        qt.writew(pwc + 0x00 * 4, 1 << 2)
        iso()
        qt.writew(pwc + 0x00 * 4, 0)
        check('RTC: the base reads back',
              qt.readw(pwc + 0x0A * 4) << 16 | qt.readw(pwc + 0x09 * 4),
              0x12345678)
        write32(1 << 5, 0xBABE)
        qt.writew(pwc + 0x00 * 4, 1 << 7)
        iso()
        qt.writew(pwc + 0x00 * 4, 0)
        check('RTC: SW0 reads back', qt.readw(pwc + 0x09 * 4), 0xBABE)
        write32(1 << 3, 0)
        qt.step(3 * 10 ** 9)
        check('RTC: the counter counts seconds', count(), 3)

        qt.writew(riu(0x1009, 0x54), 0xFEFF)        # MS_IRQ 8: SPI 40
        qt.writew(pwc + 0x01 * 4, 1 << 2)
        write32(1 << 4, 5)
        check('RTC: alarm enabled', qt.readw(pwc + 0x08 * 4) & 1, 1)
        qt.step(10 ** 9)
        check('RTC: not yet', alarm_int(), 0)
        qt.step(10 ** 9)
        check('RTC: the alarm at second 5', alarm_int(), 1)
        check('RTC: on MS_IRQ 8', qt.readw(riu(0x1009, 0x5C)) >> 8 & 1, 1)
        qt.writew(pwc + 0x01 * 4, (1 << 2) | (1 << 3))
        iso()
        qt.writew(pwc + 0x01 * 4, 1 << 2)
        check('RTC: the alarm clears', alarm_int(), 0)

    finally:
        qt.close()

    # Power down pauses the guest's clock, so this runs on the host's.
    qt = QTest(qemu, 'ssc029,flash-file=' + path, [])
    try:
        write32(1 << 1, 0x12345678)
        write32(1 << 3, 0)
        qt.writew(pwc + 0x01 * 4, 1 << 2)
        write32(1 << 4, 2)
        # sram_suspend_imi's last steps
        qt.writew(riu(0x0600, 1), 8)
        qt.writew(riu(0x1659, 0x0D), 0x5A)
        qt.writeb(pwc + 0x0F * 4, 0)
        qt.writew(pwc + 0x32 * 4, 1)
        check('power down: not awake before its alarm',
              qt.readw(riu(0x1659, 0x0D)) & 0xFF, 0x5A)
        time.sleep(3)
        check('power down: the alarm reset the chip',
              qt.readw(riu(0x1659, 0x0D)) & 0xFF != 0x5A, True)
        check('power down: the warm-reset flag survives',
              qt.readw(riu(0x0600, 1)) & 8, 8)
        check('power down: the alarm is pending', alarm_int(), 1)
        qt.writew(pwc + 0x00 * 4, 1 << 2)
        iso()
        qt.writew(pwc + 0x00 * 4, 0)
        check('power down: the RTC domain keeps its base',
              qt.readw(pwc + 0x0A * 4) << 16 | qt.readw(pwc + 0x09 * 4),
              0x12345678)
    finally:
        qt.close()


# CPU0 sets CPU1's entry in smpctrl and wakes it Non-secure; CPU1 stores
# 0x5A000000 | MPIDR.Aff0 << 8 | its mode at 0x20100000, then both idle.
IFORD_SMP_IPL = bytes.fromhex(
    '060000ea49504c5f000200000000000000000000000000000000000000000000'
    '84009fe584109fe52128a0e14c2080e50128a0e12228a0e1502080e50c20a0e3'
    '542080e503f020e3fdffffea0000000000000000000000000000000000000000'
    '0000000000000000000000000000000000000000000000000000000000000000'
    '2c009fe500100fe11f1001e2b02f10ee032002e2021481e15a24a0e3021081e1'
    '001080e503f020e3fdffffea0040201f800000a000001020')


def test_ssc029_power_off(qemu, tmp):
    print('ssc029: power off, with and without an alarm to come')
    path = os.path.join(tmp, 'iford-off.bin')
    img = b'\x06\x00\x00\xEAIPL_' + struct.pack('<I', 0x200)
    open(path, 'wb').write(img.ljust(0x1000000, b'\xFF'))
    pwc = riu(0x0034, 0)

    def write32(qt, flag, val):
        qt.writew(pwc + 0x04 * 4, val & 0xFFFF)
        qt.writew(pwc + 0x05 * 4, val >> 16)
        qt.writew(pwc + 0x00 * 4, flag)
        qt.writew(pwc + 0x30 * 4, 1)
        qt.writew(pwc + 0x32 * 4, 1)
        qt.writew(pwc + 0x00 * 4, 0)

    # hal_rtc_power_off with the alarm enabled, as it is from init, but with
    # no alarm to come: the chip stays off
    qt = QTest(qemu, 'ssc029,flash-file=' + path, [])
    try:
        write32(qt, 1 << 3, 0)
        qt.writew(pwc + 0x01 * 4, 1 << 2)
        write32(qt, 1 << 4, 0)
        time.sleep(1.2)
        qt.writew(pwc + 0x01 * 4, 1 << 2)
        write32(qt, 0, 0)
        qt.writeb(pwc + 0x0F * 4, 2)
        try:
            qt.writew(pwc + 0x32 * 4, 1)
        except OSError:
            pass
        try:
            rc = qt.proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            rc = 'still running'
        check('power off: a stale alarm does not wake it', rc, 0)
    finally:
        qt.close()

    # an alarm due between the suspend request and the suspend itself: all
    # of this reaches QEMU at once, so its main loop has not suspended yet.
    # The wake that follows needs the host's clock, which cannot be raced.
    qt = QTest(qemu, 'ssc029,flash-file=' + path, ['-rtc', 'clock=vm'])
    try:
        write32(qt, 1 << 3, 0)
        qt.writew(pwc + 0x01 * 4, 1 << 2)
        write32(qt, 1 << 4, 1)
        qt.f.write('writeb 0x%x 0x0\nwritew 0x%x 0x1\nclock_step %d\n' %
                   (pwc + 0x0F * 4, pwc + 0x32 * 4, 2 * 10 ** 9))
        qt.f.flush()
        for _ in range(3):
            qt.f.readline()
        check('power off: an alarm that races it does not abort QEMU',
              qt.proc.poll() is None, True)
    finally:
        qt.close()


def test_infinity2m_rtcpwc(qemu, tmp):
    print('infinity2m: the RTCPWC, as ms_rtcpwc.c drives it')
    path = os.path.join(tmp, 'i2m-rtc.bin')
    img = b'\x06\x00\x00\xEAIPL_' + struct.pack('<I', 0x200)
    open(path, 'wb').write(img.ljust(0x1000000, b'\xFF'))
    qt = QTest(qemu, 'ssd201,flash-file=' + path,
               ['-rtc', 'clock=vm,base=2021-08-26T00:42:00'])
    pwc = riu(0x0034, 0)
    seq = (0, 1, 3, 7, 5, 1, 0)

    def iso():
        acks = []
        for state in seq:
            qt.writew(pwc + 0x03 * 4, state)
            acks.append(qt.readw(pwc + 0x08 * 4) >> 3 & 1)
        return acks

    def read32(flag):
        qt.writew(pwc + 0x00 * 4, flag)
        iso()
        qt.writew(pwc + 0x00 * 4, 0)
        return qt.readw(pwc + 0x0A * 4) << 16 | qt.readw(pwc + 0x09 * 4)

    def write32(flag, val):
        qt.writew(pwc + 0x00 * 4, flag)
        qt.writew(pwc + 0x04 * 4, val & 0xFFFF)
        qt.writew(pwc + 0x05 * 4, val >> 16)
        iso()
        qt.writew(pwc + 0x00 * 4, 0)

    def count():
        qt.writew(pwc + 0x01 * 4, 1)
        iso()
        qt.writew(pwc + 0x0E * 4, 1)
        v = qt.readw(pwc + 0x0D * 4) << 16 | qt.readw(pwc + 0x0C * 4)
        qt.writew(pwc + 0x01 * 4, 0)
        return v

    try:
        check('RTC: ISO_EN and the 1 kHz clock, no power warning',
              qt.readw(pwc + 0x15 * 4) & 0x21, 0x21)
        check('RTC: each ISO step acks as the driver waits for',
              iso(), [0, 1, 0, 1, 0, 1, 0])
        check('RTC: the battery kept the driver\'s magic in SW0',
              read32(1 << 7), 0xBABE)
        check('RTC: the base is the machine\'s RTC time',
              read32(1 << 2), 1629938520)
        write32(1 << 1, 0x12345678)
        check('RTC: a new base reads back', read32(1 << 2), 0x12345678)
        write32(1 << 5, 0xCAFE)
        check('RTC: SW0 writes back', read32(1 << 7), 0xCAFE)
        write32(1 << 3, 0)
        qt.step(3 * 10 ** 9)
        check('RTC: the counter counts seconds', count(), 3)
        qt.writew(pwc + 0x00 * 4, 1 << 3)
        for state in (0, 1, 3):
            qt.writew(pwc + 0x03 * 4, state)
        qt.writew(pwc + 0x03 * 4, 0)
        qt.writew(pwc + 0x00 * 4, 0)
        check('RTC: a sequence cut short sends nothing', count(), 3)
        for cut, name in (((0, 1, 3, 7, 0), 'after 111'),
                          ((0, 1, 3, 7, 5, 0), 'after 101'),
                          ((0, 1, 3, 7, 1, 0), 'that skips 101')):
            qt.writew(pwc + 0x00 * 4, 1 << 3)
            for state in cut:
                qt.writew(pwc + 0x03 * 4, state)
            qt.writew(pwc + 0x00 * 4, 0)
            check('RTC: a sequence cut ' + name + ' sends nothing',
                  count(), 3)
        qt.writew(pwc + 0x00 * 4, 1 << 3)
        for state in (0, 1, 3, 0):
            qt.writew(pwc + 0x03 * 4, state)
        iso()
        qt.writew(pwc + 0x00 * 4, 0)
        check('RTC: the sequence retried from 000 sends', count(), 0)
    finally:
        qt.close()

    # The counter survives a change of rtc_clock; a saved reading would not
    mig = os.path.join(tmp, 'i2m-rtc.mig')
    started = time.monotonic()
    out = hmp(qemu, ['-M', 'ssd201', '-machine', 'accel=qtest', '-S', '-rtc',
                     'clock=host,base=2015-01-01T00:00:00'],
              ['migrate file:' + mig, 'info migrate'])
    late = int(time.monotonic() - started) + 1
    check('RTC: ssd201 migrates', 'completed' in out, True)
    qt = QTest(qemu, 'ssd201', ['-rtc', 'clock=vm,base=2021-08-26T00:42:00',
                                '-incoming', 'file:' + mig])
    try:
        # The source's base is its RTC time at reset, and -rtc clock=host runs
        # on from 2015-01-01T00:00:00 while QEMU starts: the base is late by
        # the seconds that tick over, at most those the source ran for.  The
        # incoming machine's own base is 2021's until the stream is loaded.
        for _ in range(500):
            base = read32(1 << 2)
            if 0 <= base - 1420070400 <= late:
                break
            time.sleep(0.01)
        check('RTC: the base came across (0x%x, at most %d s late)' %
              (base, late), 0 <= base - 1420070400 <= late, True)
        qt.writew(pwc + 0x0E * 4, 1)
        c = qt.readw(pwc + 0x0D * 4) << 16 | qt.readw(pwc + 0x0C * 4)
        check('RTC: the counter came across', c < 60, True)
    finally:
        qt.close()


def monitor_word(p, addr, seconds=60):
    """The word at addr as soon as the guest has stored one there."""
    word = 0
    end = time.time() + seconds
    while not word and time.time() < end:
        time.sleep(0.2)
        p.stdin.write('xp /1xw 0x%x\n' % addr)
        p.stdin.flush()
        m = None
        while not m:
            line = p.stdout.readline()
            if not line:
                return 0
            m = re.search(r'%016x: (0x[0-9a-f]+)' % addr, line)
        word = int(m.group(1), 16)
    p.communicate('quit\n', timeout=60)
    return word


def test_ssc029_smp(qemu, tmp):
    print('ssc029: CPU1 wakes through smpctrl')
    path = os.path.join(tmp, 'iford-smp.bin')
    open(path, 'wb').write(IFORD_SMP_IPL.ljust(0x1000000, b'\xFF'))
    p = subprocess.Popen([qemu, '-M', 'ssc029,flash-file=' + path,
                          '-display', 'none', '-nodefaults',
                          '-monitor', 'stdio'], stdin=subprocess.PIPE,
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         text=True)
    word = monitor_word(p, 0x20100000)
    check('CPU1 ran from the address in smpctrl, Non-secure SVC or lower',
          word & 0xFFFFFF00, 0x5A000100)


# The same smpctrl wake as Ifliegen's TF-A gives for PSCI CPU_ON, 0x15 = 0x0C;
# CPU1 switches to Monitor mode, which only a Secure core reaches, and stores
# 0x5A000000 | MPIDR.Aff0 << 8 | its mode at 0x20100000.
IFLIEGEN_SMP_IPL = bytes.fromhex(
    '060000ea49504c5f000200000000000000000000000000000000000000000000'
    '24009fe524109fe52128a0e14c2080e50128a0e12228a0e1502080e50c20a0e3'
    '542080e503f020e3fdffffea0040201f800000a0000000000000000000000000'
    '0000000000000000000000000000000000000000000000000000000000000000'
    '160002f120009fe500100fe11f1001e2b02f10ee032002e2021481e15a1481e3'
    '001080e503f020e3fdffffea00001020')


def test_ssc034(qemu, tmp):
    print('ssc034a/b (Ifliegen): GIC-400, its lines, the URDMA TX FIFO, '
          'crypto resets, CPU1')
    path = os.path.join(tmp, 'ifliegen.bin')
    img = b'\x06\x00\x00\xEAIPL_' + struct.pack('<I', 0x200)
    open(path, 'wb').write(img.ljust(0x1000000, b'\xFF'))
    out = os.path.join(tmp, 'ifliegen-uart.out')
    for m, bond in (('ssc034a', 0x09), ('ssc034b', 0x00)):
        qt = QTest(qemu, m + ',flash-file=' + path, ['-serial', 'file:' + out])
        try:
            check(m + ': bond, the IPL DRAM profile of its size',
                  qt.readw(riu(0x101E, 0x48)), bond)
            if m == 'ssc034b':
                continue
            check('IPL in IMI', qt.readl(IMI + 4), 0x5F4C5049)
            check('GIC-400: the distributor at 0x16001000, 224 interrupts',
                  qt.readl(0x16001004) & 0x1F, 6)
            check('and its CPU interface at 0x16002000 (GICC_IIDR)',
                  qt.readl(0x16002000 + 0xFC) & 0xFFF, 0x43B)
            # timer1, INT_IRQ_TIMER1: an MS_IRQ line, SPI 102, intc line 70
            t1 = TIMER + 0x80
            qt.cmd('irq_intercept_out /machine/intc')
            qt.writew(riu(0x1009, 0x54 + 70 // 16), ~(1 << 70 % 16) & 0xFFFF)
            qt.writew(t1 + 0x08, 11999)
            qt.writew(t1 + 0x0C, 0)
            qt.writew(t1 + 0x00, 0x101)
            qt.step(1500000)
            check('timer1 raises MS_IRQ 70', intc_raw(qt, 70), 1)
            check('out of the intc, to GIC SPI 102', 'IRQ raise 70' in qt.irqs,
                  True)
            check('a level: it stays up until HIT is cleared',
                  qt.irqs.count('IRQ raise 70'), 1)
            qt.writew(t1 + 0x04, 1)
            check('and clearing HIT drops it', qt.irqs[-1], 'IRQ lower 70')
            ur = 0x1F220E00
            check('URDMA TX FIFO: both FIFOs empty', qt.readw(ur + 0x1C * 4),
                  0x0011)
            qt.writeb(ur + 0x17 * 4, ord('L'))
            time.sleep(0.2)
            check('a byte written to it goes out', open(out, 'rb').read(),
                  b'L')
            aes = riu(0x1122, 0)
            qt.writew(aes + 0x79 * 4, 0x8000)
            check('AES: software reset shows done in 0x7F bit 4',
                  qt.readw(aes + 0x7F * 4) & 0x10, 0x10)
            qt.writew(aes + 0x28 * 4, 1)
            check('RSA: reset shows done in 0x29 bit 3',
                  qt.readw(aes + 0x29 * 4) & 0xC, 0x8)
        finally:
            qt.close()

    path = os.path.join(tmp, 'ifliegen-smp.bin')
    open(path, 'wb').write(IFLIEGEN_SMP_IPL.ljust(0x1000000, b'\xFF'))
    p = subprocess.Popen([qemu, '-M', 'ssc034a,flash-file=' + path,
                          '-display', 'none', '-nodefaults',
                          '-monitor', 'stdio'], stdin=subprocess.PIPE,
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         text=True)
    word = monitor_word(p, 0x20100000)
    check('CPU1 woken with 0x0C starts Secure: it reached Monitor mode',
          word, 0x5A000116)


def test_ssc034_sd_venc(qemu, tmp):
    print('ssc034a: SD on both FCIEs, card detect, a write by auto-trigger; '
          'the encoder\'s firmware handshake')
    global SDIO0
    path = os.path.join(tmp, 'ifliegen-sd.bin')
    img = b'\x06\x00\x00\xEAIPL_' + struct.pack('<I', 0x200)
    open(path, 'wb').write(img.ljust(0x1000000, b'\xFF'))
    card = os.path.join(tmp, 'ifliegen-sd.img')
    with open(card, 'wb') as f:
        for b in range(SD_BLOCKS):
            f.write(sd_pattern(b))
    qt = QTest(qemu, 'ssc034a,flash-file=' + path, [])
    try:
        check('SD: no cards -> PAD_PM_SD_CDZ and PAD_SD1_IO6 read high',
              (qt.readw(riu(0x103E, 0x16)) & 1, qt.readw(riu(0x103E, 0x06)) & 1),
              (1, 1))
        ctrl = 0x1F34C800
        qt.writel(ctrl + 0x14, 0)
        check('VENC: the firmware reports itself running (ctrl+0x14)',
              qt.readl(ctrl + 0x14), 2)
        qt.writel(ctrl + 0x18, 1)
        check('VENC: a synchronous command is taken (ctrl+0x18 bit 0)',
              qt.readl(ctrl + 0x18) & 1, 0)
        check('VENC: the wrapper has its buffers in MIU (0x1F34E404)',
              qt.readl(0x1F34E404) & 0x18000000, 0x10000000)

        # One encode command, as mi_venc.ko queues it (sstar-venc.c, cmd-ring)
        ring, src, ctl, bsb = 0x00100000, 0x00200000, 0x00300000, 0x00400000
        e = DRAM + ring
        for off, val in ((0x00, 0), (0x10, 8), (0x4C, 64), (0x58, src),
                         (0x64, 64), (0x70, src + 0x1000), (0xD0, ctl),
                         (0x19C, 2), (0xFC4, 64 | 64 << 16)):
            qt.writel(e + off, val)
        for i in range(0, 0x1800, 4):
            qt.writel(DRAM + src + i, 0x80808080)
        qt.writel(DRAM + ctl + 0x00, bsb)
        qt.writel(DRAM + ctl + 0x08, 0x10000)
        qt.writel(DRAM + ctl + 0x40, 0)
        res = DRAM + ring + 7 * 0x1B40
        qt.writel(res + 0x160, 1)
        qt.writel(ctrl + 0x04, ring)                # the ring, then indexes
        qt.writel(ctrl + 0x04, 1)
        qt.step(6000000)
        check('VENC: the firmware took the command (ctrl+0x08)',
              qt.readl(ctrl + 0x08), 1)
        check('VENC: and says so, message 9 for stream 0 (ctrl+0x10)',
              qt.readl(ctrl + 0x10), 0x90001)
        check('VENC: the result block: done, a picture out, at the ring',
              (qt.readl(res + 0x160), qt.readl(res + 0x08) >> 24,
               qt.readl(res + 0x10)), (2, 1, bsb))
        bits = qt.readl(res + 0x18)
        check('VENC: its size in bits, whole bytes', bits > 0 and bits % 8, 0)
        check('VENC: the write offset moved past it, 16-byte aligned',
              qt.readl(DRAM + ctl + 0x40),
              (bits // 8 + 15) // 16 * 16)
        check('VENC: an H.265 stream, a VPS first',
              qt.readl(DRAM + bsb) | qt.readw(DRAM + bsb + 4) << 32,
              0x0140_01000000)
        # a ring too small for the picture: an error, nothing written
        qt.writel(DRAM + ctl + 0x08, 8)
        qt.writel(DRAM + ctl + 0x40, 0)
        qt.writel(res + 0x160, 1)
        qt.writel(ctrl + 0x04, 2)                   # the same entry again
        e1 = DRAM + ring + 0x1B40
        for off in range(0, 0x1B40, 4):
            qt.writel(e1 + off, qt.readl(e + off))
        qt.step(6000000)
        check('VENC: a picture that does not fit is an error (status 7), '
              'the ring untouched',
              (qt.readl(res + 0x160), qt.readl(res + 0x08) >> 24,
               qt.readl(DRAM + ctl + 0x40)), (7, 0, 0))
    finally:
        qt.close()

    saved = SDIO0
    try:
        for index, bank, cdz in ((0, 0x1413, 0x16), (1, 0x1416, 0x06)):
            SDIO0 = riu(bank, 0)
            r = lambda n: SDIO0 + n * 4
            qt = QTest(qemu, 'ssc034a,flash-file=' + path,
                       ['-rtc', 'clock=vm', '-drive',
                        'if=sd,index=%d,format=raw,file=%s' % (index, card)])
            try:
                check('SD slot %d: a card -> its detect pad reads low' % index,
                      qt.readw(riu(0x103E, cdz)) & 1, 0)
                qt.writew(r(0x3F), 0)
                qt.writew(r(0x3F), 1)
                sd_card_init(qt)
                if index:
                    continue
                for i in range(0, 512, 4):
                    qt.writel(DRAM + 0x200000 + i, 0x5A5A0000 | i)
                sd_job(qt, 1, 512, 0x200000)
                # EN_AUTO_TRIG: the data follows the command in one job
                ev, sts, _ = sd_cmd(qt, 24, 9 * 512, data=0x10 | 0x1000)
                check('SD: a write with CMD_END_AUTO_TRIG_EN ends with '
                      'DATA_END', (ev & 3, sts), (3, 0))
                sd_job(qt, 1, 512, 0x300000)
                sd_cmd(qt, 17, 9 * 512, data=0x08)
                check('SD: and reads back', qt.readl(DRAM + 0x300000 + 0x40),
                      0x5A5A0040)
            finally:
                qt.close()
    finally:
        SDIO0 = saved


# IFLIEGEN_SMP_IPL with 0x15 = 0x04, a Secure wake: on Iford CPU1 leaves the
# ROM through the model's stub, then stores its mode as above.
IFORD_SMP_SECURE_IPL = IFLIEGEN_SMP_IPL.replace(bytes.fromhex('0c20a0e3'),
                                                bytes.fromhex('0420a0e3'))


def ifl_cmdq(qt, bank, buf, cmds):
    """Give an engine a ring of (type, address, data) commands and start it."""
    e = riu(bank, 0)
    for i, (kind, addr, data) in enumerate(cmds):
        qt.writel(DRAM + buf + i * 8, data << 16 | 0xFFFF)
        qt.writel(DRAM + buf + i * 8 + 4, kind << 24 | (addr - RIU) // 4)
    end, wptr = buf + 0x1000 - 16, buf + len(cmds) * 8
    for reg, v in ((0x04, buf), (0x06, end)):
        qt.writew(e + reg * 4, v >> 4 & 0xFFFF)
        qt.writew(e + (reg + 1) * 4, v >> 20)
    qt.writew(e + 0x47 * 4, 0xFF0F)             # EnableRunCmdInt
    qt.writew(e + 0x01 * 4, 1)
    qt.writew(e + 0x09 * 4, wptr >> 20)
    qt.writew(e + 0x08 * 4, wptr >> 4 & 0xFFFF)


def hevc_luma(path, data, w, h):
    """A stream's first picture's luma, None where there is no ffmpeg."""
    if not shutil.which('ffmpeg'):
        return None
    open(path, 'wb').write(data)
    p = subprocess.run(['ffmpeg', '-v', 'error', '-f', 'hevc', '-i', path,
                        '-frames:v', '1', '-pix_fmt', 'yuv420p', '-f',
                        'rawvideo', '-'], capture_output=True, timeout=60)
    return p.stdout[:w * h] if len(p.stdout) >= w * h else b''


def test_ssc385(qemu, tmp):
    print('ssc385/ssc385d (Ifliegen): bonds, sensors, CMDQ, IPU, the '
          'encoder\'s scaled-down picture and overlays')
    path = os.path.join(tmp, 'ssc385.bin')
    img = b'\x06\x00\x00\xEAIPL_' + struct.pack('<I', 0x200)
    open(path, 'wb').write(img.ljust(0x1000000, b'\xFF'))
    for m, bond, model, addr in (('ssc385', 0, 'hisi-smartsens', 0x30),
                                 ('ssc385d', 1, 'axera-ov-sensor', 0x36)):
        qt = QTest(qemu, m + ',flash-file=' + path, [])
        try:
            check(m + ': bond', qt.readw(riu(0x101E, 0x48)), bond)
        finally:
            qt.close()
        out = hmp(qemu, ['-M', m, '-S'], ['info qtree'])
        check('%s: its sensor, %s at 0x%02x' % (m, model, addr),
              i2c_device_at(out, model), addr)

    qt = QTest(qemu, 'ssc385d,flash-file=' + path, [])
    try:
        # The ISP's engines: one polls for what another writes, then writes
        # its fence with the interrupt the driver collects the job on
        flag, fence = riu(0x1033, 0x10), riu(0x1033, 0x11)
        ifl_cmdq(qt, 0x1120, 0x300000, ((0x30, flag, 5), (0x11, fence, 0x77)))
        check('CMDQ: engine 0 waits for a register', qt.readw(fence), 0)
        ifl_cmdq(qt, 0x1123, 0x310000, ((0x10, flag, 5), (0x00, RIU, 0)))
        check('CMDQ: and goes on as soon as engine 1 writes it',
              qt.readw(fence), 0x77)
        for bank, line in ((0x1120, 17), (0x1126, 45)):
            if bank == 0x1126:              # the second group
                ifl_cmdq(qt, bank, 0x320000,
                         ((0x12, fence, 0x78), (0x00, RIU, 0)))
            bit = 0x20 if bank == 0x1126 else 0x10
            check('CMDQ: bank 0x%04x, status bit %d on MS_IRQ %d'
                  % (bank, bit.bit_length() - 1, line),
                  (qt.readw(riu(bank, 0x44)) & 0xF0, intc_raw(qt, line)),
                  (bit, 1))
            qt.writew(riu(bank, 0x48), bit)
            check('CMDQ: cleared', intc_raw(qt, line), 0)

        for n, line in ((0, 53), (1, 35)):
            core = 0x18000000 + 0x1000000 + n * 0x800000
            qt.writel(core + 0x70, 0xFFFFFFFE)
            qt.writel(core + 0x24, 1)
            check('IPU core %d: a job runs' % n, intc_raw(qt, line), 0)
            qt.step(6000000)
            check('IPU core %d: and is done' % n,
                  (qt.readl(core + 0x6C), intc_raw(qt, line)), (1, 1))
            qt.writel(core + 0x74, 1)
            check('IPU core %d: cleared' % n, intc_raw(qt, line), 0)

        ctrl = 0x1F34C800
        for ask, state in ((4, 5), (6, 0xF7), (0, 2)):
            qt.writel(ctrl + 0x14, ask)
            check('VENC: firmware state %d brings 0x%x' % (ask, state),
                  qt.readl(ctrl + 0x14), state)

        # A 128x128 picture, dark above and bright below, and a 64x64 stream
        # bound to it: its command comes first, and the encoder's scaler
        # hands it the picture through a ring of only 16 rows.
        ring, src, small = 0x100000, 0x200000, 0x240000
        for i in range(0, 0x4000, 4):
            qt.writel(DRAM + src + i, 0x40404040 if i < 0x2000 else 0xC0C0C0C0)
        for i in range(0x4000, 0x6000, 4):
            qt.writel(DRAM + src + i, 0x80808080)
        osd, ge = 0x250000, 0x260000
        for i in range(0, 512, 4):
            qt.writel(DRAM + osd + i, 0xFFFFFFFF)       # 16x16, RGB565
        regs = ((0xD4, 1 << 31), (0xD8, 16 << 16 | 31), (0xDC, 16 << 16 | 31),
                (0x11C, 5), (0x120, osd >> 4), (0x140, 2 << 16),
                (0x150, 0xFFFF0000))
        for i, (reg, v) in enumerate(regs):
            qt.writel(DRAM + ge + i * 8, v)
            qt.writel(DRAM + ge + i * 8 + 4, 0xC000 + reg)

        def entry(n, regs):
            e = DRAM + ring + n * 0x1B40
            for off in range(0, 0x1B40, 4):
                qt.writel(e + off, 0)
            for off, v in regs:
                qt.writel(e + off, v)

        bsb, ctl = (0x400000, 0x440000), (0x480000, 0x481000)
        for n in range(2):
            qt.writel(DRAM + ctl[n], bsb[n])
            qt.writel(DRAM + ctl[n] + 8, 0x40000)
            qt.writel(DRAM + ctl[n] + 0x40, 0)
        entry(0, ((0x00, 1), (0x10, 8), (0x4C, 64), (0x58, small),
                  (0x64, 64), (0x70, small + 0x400), (0xD0, ctl[1]),
                  (0x19C, 2), (0xFC4, 64 | 64 << 16)))
        entry(1, ((0x00, 0), (0x04, 1), (0x10, 8), (0x14, 64 << 16),
                  (0x18, 64), (0x4C, 128), (0x58, src), (0x64, 128),
                  (0x70, src + 0x4000), (0xD0, ctl[0]), (0x118, ge),
                  (0x12C, len(regs) * 8), (0x19C, 2),
                  (0xF64, 64 << 16), (0xF68, 64), (0xF70, small),
                  (0xF78, small + 0x400), (0xF80, 0x400), (0xF84, 0x200),
                  (0xFC4, 128 | 128 << 16)))
        # At start the ring holds the firmware's parameters, and the firmware
        # answers with the default rate control the driver gives a channel
        rc = 0x4C0000
        for off, v in ((0, 0xF1F2F3FA), (0x1E8, 0x1900), (0x1F8, rc)):
            qt.writel(DRAM + ring + off, v)
        qt.writel(ctrl + 0x04, ring)
        for name, at, codec in (('H.264', rc, 2), ('H.265', rc + 0xC80, 1)):
            check('VENC: %s default rate control: codec, VBR change '
                  'position, QP bounds' % name,
                  (qt.readb(DRAM + at + 0xA05), qt.readb(DRAM + at + 0xFA),
                   qt.readl(DRAM + at + 0x120), qt.readl(DRAM + at + 0x124)),
                  (codec, 80, 12, 48))
        for off in (0, 0x1E8, 0x1F8):           # the stream, then nothing
            qt.writel(DRAM + ring + off, 1 if off == 0 else 0)
        qt.writel(ctrl + 0x04, 2)
        for _ in range(4):
            qt.step(6000000)
        check('VENC: both commands taken', qt.readl(ctrl + 0x08), 2)
        check('VENC: the small picture\'s ring holds its last rows',
              (qt.readl(DRAM + small), qt.readl(DRAM + small + 0x3FC)),
              (0xC0C0C0C0, 0xC0C0C0C0))
        check('VENC: and nothing went past it',
              qt.readl(DRAM + small + 0x600), 0)
        for n, w in ((0, 128), (1, 64)):
            res = DRAM + ring + 7 * 0x1B40 + n * 2 * 0x180
            size = qt.readl(res + 0x18) // 8
            check('VENC: stream %d done' % n,
                  (qt.readl(res + 0x160), size > 0), (2, True))
            y = hevc_luma(os.path.join(tmp, 'ifl%d.h265' % n),
                          b64read(qt, DRAM + bsb[n], size), w, w)
            if y is None:
                print('  (no ffmpeg: the pictures are not checked)')
                continue
            check('VENC: stream %d decodes' % n, len(y), w * w)
            if len(y) != w * w:
                continue
            at = lambda a, b: y[b * w // 128 * w + a * w // 128]
            check('VENC: stream %d is dark above, bright below' % n,
                  [abs(at(100, r) - v) < 12 for r, v in
                   ((8, 0x40), (50, 0x40), (80, 0xC0), (120, 0xC0))],
                  [True] * 4)
            check('VENC: stream %d %s' % (n, 'has no overlay of the other'
                                          if n else 'has its overlay'),
                  at(24, 24) > 200, n == 0)

        # The firmware counts the GOP: the driver only says how long it is,
        # and learns each picture's type and the next one's from the result
        bs, ct, at0 = 0x4D0000, 0x4E0000, DRAM + ring + 7 * 0x1B40 + 4 * 0x180
        qt.writel(DRAM + ct, bs)
        qt.writel(DRAM + ct + 8, 0x10000)
        qt.writel(DRAM + ct + 0x40, 0)
        kinds = []
        for n, force in enumerate((0, 0, 0, 0, 1, 0)):
            idx = 2 + n
            entry(idx % 6, ((0x00, 2 | force << 24), (0x10, 8), (0x4C, 64),
                            (0x58, small), (0x64, 64), (0x70, small + 0x400),
                            (0xD0, ct), (0x19C, 2), (0xFC4, 64 | 64 << 16),
                            (0x1014, 3)))
            qt.writel(ctrl + 0x04, idx + 1)
            qt.step(6000000)
            first = b64read(qt, qt.readl(at0 + 0x10) + DRAM, 8)
            nal = first[first.index(b'\0\0\1') + 3] >> 1 & 0x3F
            kinds.append((nal in (19, 20, 32), qt.readl(at0 + 0x94),
                          qt.readl(at0 + 0x98), qt.readw(at0 + 0x0C)))
        i, p = (True, 0, 2, 0), lambda k, last: (False, 2, 0 if last else 2, k)
        check('VENC: a GOP of 3, and an I picture on request (IDR, type, '
              'next, place)', kinds,
              [i, p(1, False), p(2, True), i, i, p(1, False)])
    finally:
        qt.close()


def test_ssc385_scl_overlay(qemu, tmp):
    print('ssc385: the scaler\'s overlay, on the port 0x1210 reg 0x0F names')
    path = os.path.join(tmp, 'ssc385o.bin')
    img = b'\x06\x00\x00\xEAIPL_' + struct.pack('<I', 0x200)
    open(path, 'wb').write(img.ljust(0x1000000, b'\xFF'))
    qt = QTest(qemu, 'ssc385,flash-file=' + path, [])
    try:
        w, h, osd = 640, 360, 0x1080000
        qt.writew(riu(0x1308, 0x60), 0)
        qt.writew(riu(0x1308, 0), 0x8000)
        qt.writew(riu(0x1302, 0), 1)
        for reg, v in ((0x3208, (0x07, 0x80, 0x04, 0x38)),
                       (0x3E00, (0x00, 0x40, 0x00)), (0x0100, (1,))):
            for i, b in enumerate(v):
                ifado_sensor(qt, reg + i, b, miic=0x1F222A00)
        # a black window of 16x16 at (16, 16), RGB565, for one port
        qt.write(DRAM + osd, bytes(512))
        for reg, v in ((0x11, 0xFFFF), (0x12, 16), (0x13, 16), (0x14, 2),
                       (0x15, osd >> 4 & 0xFFFF), (0x16, osd >> 20),
                       (0x18, 16), (0x19, 31), (0x1A, 16), (0x1B, 31),
                       (0x10, 0x51)):
            qt.writew(riu(0x1281, reg), v)
        for port in range(3):
            qt.writew(riu(0x1215 + port, 0x50), 1)
        for bound in (1, 2, 0):
            qt.writew(riu(0x1210, 0x0F), bound << 9)
            for port in range(3):
                y = 0x1100000 + port * 0x100000
                for reg, v in ((0x03, h), (0x04, w // 16), (0x05, w),
                               (0x06, y >> 4 & 0xFFFF), (0x07, y >> 20),
                               (0x26, y + w * h >> 4 & 0xFFFF),
                               (0x27, y + w * h >> 20), (0x00, 0x11)):
                    qt.writew(riu(0x1253 + port, reg), v)
            qt.step(200 * 1000000)
            seen = []
            for port in range(3):
                row = b64read(qt, DRAM + 0x1100000 + port * 0x100000 +
                              24 * w, w)
                seen.append(max(row[16:32]) < 32 < min(row[40:56]))
            check('SCL: a window for port %d is on that one only' % bound,
                  seen, [port == bound for port in range(3)])
    finally:
        qt.close()


def test_iford_storage(qemu, tmp):
    print('Iford: SD card detect, DRAM size, the DRAM fill engine, CPU1 '
          'Secure; W25N continuous read; infinity6c FCIE ECC decode')
    path = os.path.join(tmp, 'iford-st.bin')
    img = b'\x06\x00\x00\xEAIPL_' + struct.pack('<I', 0x200)
    open(path, 'wb').write(img.ljust(0x1000000, b'\xFF'))
    card = os.path.join(tmp, 'iford-sd.img')
    open(card, 'wb').write(bytes(SD_BLOCKS * 512))
    for extra, want in (([], 1), (['-drive', 'if=sd,format=raw,file=' + card], 0)):
        qt = QTest(qemu, 'ssc029,flash-file=' + path, extra)
        try:
            check('Iford SD: PAD_SD0_CDZ (0x103E reg 0x14) %s'
                  % ('high, no card' if want else 'low, a card'),
                  qt.readw(riu(0x103E, 0x14)) & 1, want)
        finally:
            qt.close()
    for m, log2 in (('ssc029a', 9), ('ssc029b,bond=0x10', 8), ('ssc034b', 6)):
        qt = QTest(qemu, m + ',flash-file=' + path, [])
        try:
            check(m + ': the MIU size register is its DRAM, log2 MiB',
                  qt.readw(riu(0x1659, 0x0D)) & 0xFF, log2)
        finally:
            qt.close()

    qt = QTest(qemu, 'ssc029,flash-file=' + path, [])
    try:
        bist = riu(0x1668, 0)
        qt.writel(DRAM + 0x10000, 0)
        qt.writel(DRAM + 0x100FC, 0)
        qt.writel(DRAM + 0x10100, 0x11223344)
        qt.writew(bist + 0x52 * 4, 0x18)            # fill
        qt.writew(bist + 0x56 * 4, 0xA55A)
        qt.writew(bist + 0x54 * 4, 16)              # 256 bytes
        qt.writew(bist + 0x55 * 4, 0)
        qt.writew(bist + 0x57 * 4, 64)              # at 64 KiB
        qt.writew(bist + 0x58 * 4, 0)
        qt.writew(bist + 0x50 * 4, 1)
        check('DRAM fill: done in 0x59 [2:0]', qt.readw(bist + 0x59 * 4) & 7, 4)
        check('DRAM fill: the pattern from 64 KiB, 256 bytes',
              (qt.readl(DRAM + 0x10000), qt.readl(DRAM + 0x100FC),
               qt.readl(DRAM + 0x10100)), (0xA55AA55A, 0xA55AA55A, 0x11223344))
        # at 128 MiB on a 128 MiB part the MIU wraps: what the IPL sizes by
        qt.writew(bist + 0x56 * 4, 0x5AA5)
        qt.writew(bist + 0x57 * 4, (128 << 10) & 0xFFFF)
        qt.writew(bist + 0x58 * 4, (128 << 10) >> 16)
        qt.writew(bist + 0x50 * 4, 0)
        qt.writew(bist + 0x50 * 4, 1)
        check('DRAM fill: past the end it lands at 0, where DRAM wraps',
              qt.readl(DRAM + 0x10000) & 0xFFFF, 0xA55A)
        check('and at its start', qt.readl(DRAM), 0x5AA55AA5)
    finally:
        qt.close()

    smp = os.path.join(tmp, 'iford-smp-s.bin')
    open(smp, 'wb').write(IFORD_SMP_SECURE_IPL.ljust(0x1000000, b'\xFF'))
    p = subprocess.Popen([qemu, '-M', 'ssc029,flash-file=' + smp,
                          '-display', 'none', '-nodefaults',
                          '-monitor', 'stdio'], stdin=subprocess.PIPE,
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         text=True)
    word = monitor_word(p, 0x20100000)
    check('Iford CPU1 woken Secure (0x15 = 0x04) runs its entry Secure, '
          'through the ROM stub', word, 0x5A000116)

    # W25N: with BUF clear a read runs on into the next page
    nand = nand_image(tmp, 'w25n.nand')
    data = bytearray(open(nand, 'rb').read())
    tail = 5 * NAND_BLOCK + 2 * NAND_RAW + 2048 - 16
    data[tail:tail + 16] = b'TAIL-OF-PAGE-TWO'
    open(nand, 'wb').write(data)
    qt = QTest(qemu, 'ssc337,flash-file=' + nand + ',flash-nand-id=0xEFAA21',
               [])
    try:
        check('W25N: BUF (feature 0xB0 bit 3) set at power-up',
              fsp_run(qt, [0x0F, 0xB0], (2, 0, 0), (1, 0, 0))[1][0] & 8, 8)
        nand_page_read(qt, 5 * 64 + 2)
        bdma_run(qt, 0, 0x4035, 2048 - 16, 0x100000, 32)
        check('W25N buffer mode: the page and its spare',
              bytes(qt.readb(DRAM + 0x100000 + i) for i in range(20)),
              b'TAIL-OF-PAGE-TWO\xff\xff\xff\xff')
        fsp_run(qt, [0x1F, 0xB0, 0x00], (3, 0, 0), (0, 0, 0))
        nand_page_read(qt, 5 * 64 + 2)
        bdma_run(qt, 0, 0x4035, 2048 - 16, 0x200000, 32)
        check('W25N continuous read: on into the next page, no spare',
              bytes(qt.readb(DRAM + 0x200000 + i) for i in range(20)),
              b'TAIL-OF-PAGE-TWOPAGE')
    finally:
        qt.close()

    # infinity6c SoC ECC: a decode job copies a sector and its spare
    i6c = i6_image(tmp, 'i6c.bin')
    qt = QTest(qemu, 'ssc377,flash-file=' + i6c, [])
    try:
        nc = lambda n: riu(0x1410, n)
        for i in range(0, 512, 4):
            qt.writel(DRAM + 0x100000 + i, 0xC0DE0000 | i)
        for i in range(0, 16, 4):
            qt.writel(DRAM + 0x101000 + i, 0x5EA50000 | i)
        for reg, v in ((0x78, 0x100000 >> 4), (0x7A, 0x101000 >> 4),
                       (0x64, 0x200000), (0x68, 0x201000)):
            qt.writew(nc(reg), v & 0xFFFF)
            qt.writew(nc(reg + 1), v >> 16)
        qt.writew(nc(0x47), 0)                      # one sector
        qt.writew(nc(0x7C), 0)                      # of 512 bytes
        qt.writew(nc(0x7D), 16)
        qt.writew(nc(0x60), 1)
        qt.writew(nc(0x44), 0x98)                   # SER_DIN, decode
        qt.writew(nc(0x45), 1)
        check('FCIE ECC decode: JOB_END', qt.readw(nc(0x60)) & 1, 1)
        check('FCIE ECC decode: the sector and its spare where asked',
              (qt.readl(DRAM + 0x200000 + 0x1FC), qt.readl(DRAM + 0x20100C)),
              (0xC0DE01FC, 0x5EA5000C))
    finally:
        qt.close()


def test_iford_imx335(qemu, tmp):
    print('Iford image pipe with an IMX335: its exposure and gain registers')
    path = os.path.join(tmp, 'iford-imx335.bin')
    img = bytearray(b'\xFF' * 0x1000000)
    img[0:12] = b'\x06\x00\x00\xEAIPL_' + struct.pack('<I', 0x200)
    open(path, 'wb').write(img)
    qt = QTest(qemu, 'ssc029,flash-file=' + path + ',sensor=imx335', [])
    try:
        st = riu(0x131B, 0)
        ae, awb, histo = 0x500000, 0x501000, 0x509700
        for reg, base in ((0x08, ae), (0x0A, awb), (0x0C, histo)):
            qt.writew(st + reg * 4, (base >> 4) & 0xFFFF)
            qt.writew(st + (reg + 1) * 4, base >> 20)
        for reg, val in ((0x30, 79), (0x31, 44), (0x32, 31), (0x33, 31),
                         (0x40, 19), (0x41, 15), (0x42, 127), (0x43, 89),
                         (0x02, 0x1111)):
            qt.writew(st + reg * 4, val)
        qt.writew(riu(0x1302, 0x28), 0xEFFF)

        def sensor(reg, val):
            """one register over MIIC, 16-bit address as the IMX335 takes"""
            i2c = 0x1F222A00
            qt.writew(i2c + 0x00 * 4, 0)
            qt.writeb(i2c + 0x01 * 4, 1)
            for b in (0x1A << 1, reg >> 8, reg & 0xFF, val):
                qt.writew(i2c + 0x02 * 4, b)
            qt.writeb(i2c + 0x01 * 4 + 1, 1)

        def mean():
            qt.step(50000000)
            d = [qt.readb(DDR + ae + 4 * i + 3) for i in range(32 * 32)]
            return sum(d) / len(d)

        def expose(rows, gain=0):
            """VMAX 1125 and SHR0 below it, low byte first, as
            sensor_imx335_mipi.c writes them; the gain in 0.3 dB steps"""
            for base, v in ((0x3030, 1125), (0x3058, 1125 - rows)):
                for i in range(3):
                    sensor(base + i, (v >> (8 * i)) & 0xFF)
            sensor(0x30E8, gain & 0xFF)
            sensor(0x30E9, gain >> 8)
            return mean()

        dark = mean()
        low = expose(50)
        high = expose(100)
        check('IMX335: out of reset one row, darker than 50 (%.1f, %.1f)' %
              (dark, low), dark < low, True)
        check('IMX335: twice the rows (VMAX - SHR0), twice the mean Y '
              '(%.1f, %.1f)' % (low, high),
              low > 0 and 1.7 < high / low < 2.3, True)
        gained = expose(50, 20)
        check('IMX335: 6 dB of gain (20 steps of 0.3), twice the mean Y '
              '(%.1f, %.1f)' % (low, gained),
              low > 0 and 1.7 < gained / low < 2.3, True)

        # The scene keeps its shape in a 4:3 window: through the scaler, at
        # 4:3 the dot is round, and an output stretched to 16:9 stretches it,
        # as an uncropped 4:3 sensor does on silicon.  The window here is the
        # AE grid, 32 x 32 blocks: 80 x 45 pixels each is 2560x1440 (16:9),
        # 80 x 60 is 2560x1920 (4:3).
        expose(1000)
        scl = riu(0x1253, 0)

        def dot_shape(w, h, rows):
            """the dot's width over its height in a w x h output; @rows the
            band of the height that holds it, below the logo and above the
            wedge"""
            ya, ca = 0x600000, 0x700000
            qt.writew(scl + 0x02 * 4, w // 16)
            qt.writew(scl + 0x03 * 4, h)
            qt.writew(scl + 0x05 * 4, w)
            for n, a in ((0, ya), (0x20, ca)):
                qt.writew(scl + (n + 0x06) * 4, (a >> 4) & 0xFFFF)
                qt.writew(scl + (n + 0x07) * 4, a >> 20)
            qt.writew(scl, 0x10)
            y0, y1 = int(h * rows[0]), int(h * rows[1])
            reply = qt.cmd('read 0x%x 0x%x' % (DDR + ya + y0 * w,
                                               (y1 - y0) * w))
            pix = bytes.fromhex(reply.split()[1][2:])
            top = max(pix)
            xs = [i % w for i, v in enumerate(pix) if v > top * 0.6]
            ys = [i // w for i, v in enumerate(pix) if v > top * 0.6]
            if not xs:
                return 0.0
            return (max(xs) - min(xs) + 1) / (max(ys) - min(ys) + 1)

        # a 16:9 window: the scene fills it, as it always did (dot 74-86 %)
        wide_win = dot_shape(640, 360, (0.72, 0.875))
        check('Scene: a 16:9 window and output, the dot round (w/h %.2f)' %
              wide_win, 0.9 < wide_win < 1.1, True)
        # a 4:3 window: the scene at one scale, centred (dot 68-77 %)
        qt.writew(st + 0x31 * 4, 59)
        expose(1000)
        square = dot_shape(640, 480, (0.66, 0.785))
        wide = dot_shape(640, 360, (0.66, 0.785))
        check('Scene: a 4:3 window keeps its shape, a 4:3 output\'s dot '
              'round (w/h %.2f)' % square, 0.9 < square < 1.1, True)
        check('Scene: a 16:9 output of it stretches it 4/3 wide (w/h %.2f)' %
              wide, 1.2 < wide < 1.45, True)
    finally:
        qt.close()


def test_ssc029(qemu, tmp):
    print('ssc029 (Iford): GICv3, the boot FSP, the DRAM test and the XZ decoder')
    path = os.path.join(tmp, 'iford.bin')
    img = bytearray(b'\xFF' * 0x1000000)
    img[0:12] = b'\x06\x00\x00\xEAIPL_' + struct.pack('<I', 0x200)
    for i in range(0x10, 0x200):
        img[i] = i & 0xFF
    img[0x1234:0x1238] = b'NOR!'
    open(path, 'wb').write(img)
    qt = QTest(qemu, 'ssc029,flash-file=' + path, [])
    try:
        qt.cmd('irq_intercept_out /machine/intc')
        check('IPL in IMI', qt.readl(IMI + 4), 0x5F4C5049)
        check('GICv3: GICD_TYPER names 224 SPIs', qt.readl(0x16000004) & 0x1F, 7)
        check('GICv3: redistributor at the DTS address',
              qt.readl(0x16040008) & 0xFF != 0xFF, True)
        check('boot FSP is at bank 0x100D: done clears',
              qt.readw(riu(0x100D, 0x6E)) & 1, 0)
        # the DMA that overwrote the IPL when IMI addresses wrapped at 64 KiB
        qt.writel(IMI + 0x980, 0xC0FFEE00)
        st = bdma_run(qt, 0, 0x0005, 0x1234, 0x10980, 4, misc=0x2000)
        check('BDMA SPI -> IMI above 64 KiB done', st & 8, 8)
        check('and lands there', qt.readl(IMI + 0x10980), 0x21524F4E)
        check('not 64 KiB below it', qt.readl(IMI + 0x980), 0xC0FFEE00)
        a = riu(0x1668, 0x50)
        check('DRAM test idle', qt.readw(riu(0x1668, 0x59)) & 7, 0)
        qt.writew(a, 1)
        check('DRAM test passes', qt.readw(riu(0x1668, 0x59)) & 7, 4)
        qt.writew(riu(0x1659, 0x00), 0x30)
        check('MIU MMU: reset says its RAMs are up',
              qt.readw(riu(0x1659, 0x00)) & 0x3000, 0x3000)
        check('MIU: 128 MiB', qt.readw(riu(0x1659, 0x0D)) & 0xFF, 7)
        qt.writew(riu(0x0042, 0x3F), 0)
        check('SDIO FCIE reset acknowledged',
              qt.readw(riu(0x0042, 0x3F)) & 0xE, 0xE)

        # MIU -> XZ decoder (port 6): the output's address is in 16-byte units
        def unpack(file, dsts):
            file = file + bytes(-len(file) & 3)
            for i in range(0, len(file), 4):
                qt.writel(DDR + 0x200000 + i,
                          struct.unpack_from('<I', file, i)[0])
            xz = riu(0x11D7, 0)
            qt.writew(xz + 0x01 * 4, 7)
            qt.writew(xz + 0x01 * 4, 0)
            for n, dst in enumerate(dsts):
                out = riu(0x11DC, 0x06 + 0x20 * n)
                qt.writew(out, (dst >> 4) & 0xFFFF)
                qt.writew(out + 4, dst >> 20)
            qt.writew(xz, 3)
            bdma_run(qt, 0, 0x0600, 0x200000, 0, len(file))
            return qt.readw(riu(0x11D7, 0x13)), qt.readw(riu(0x11D7, 0x1B))

        data = [bytes(range(64)) * 3, b'SigmaStar direct literals. ' * 9]
        st, ok = unpack(sxz_file([(sxz_block(data[0], True), data[0]),
                                  (sxz_block(data[1], False), data[1])]),
                        [0x300000, 0x310000])
        check('XZ: two blocks done', st, 2)
        check('XZ: their CRCs passed', ok & 0xF, 0xF)
        check('XZ: stored block in DRAM', qt.readl(DDR + 0x300000 + 64),
              struct.unpack_from('<I', data[0], 64)[0])
        check('XZ: LZMA literals in DRAM', qt.readl(DDR + 0x310000 + 4),
              struct.unpack_from('<I', data[1], 4)[0])

        bad = bytearray(sxz_block(data[1], False))
        bad[-1] ^= 1
        st, ok = unpack(sxz_file([(bytes(bad), data[1])]), [0x320000])
        check('XZ: a bad CRC still ends', st, 1)
        check('XZ: and fails its check', ok, 0)
        check('XZ: and writes nothing', qt.readl(DDR + 0x320000), 0)
        st, ok = unpack(b'not an sxz file'.ljust(0x80, b'x'), [0x320000])
        check('XZ: a stranger is refused', (st, ok), (1, 0))

        # plain .xz, as a stock xz writes it: real literals, control 0x07
        def unpack_plain(file, dst):
            xz = riu(0x11D7, 0)
            qt.writew(xz + 0x02 * 4, len(file) & 0xFFFF)
            qt.writew(xz + 0x03 * 4, len(file) >> 16)
            out = riu(0x11DC, 0x06)
            qt.writew(out, (dst >> 4) & 0xFFFF)
            qt.writew(out + 4, dst >> 20)
            pad = file + bytes(-len(file) & 3)
            for i in range(0, len(pad), 4):
                qt.writel(DDR + 0x200000 + i,
                          struct.unpack_from('<I', pad, i)[0])
            qt.writew(xz, 7)
            bdma_run(qt, 0, 0x0600, 0x200000, 0, len(pad))
            return qt.readw(riu(0x11D7, 0x13)), qt.readw(riu(0x11D7, 0x1B))

        text = (b'plain xz needs its context literals, ' * 40 +
                bytes((i * i) & 0xFF for i in range(256)))
        for name, check_id in (('CRC64', lzma.CHECK_CRC64),
                               ('CRC32', lzma.CHECK_CRC32)):
            st, ok = unpack_plain(lzma.compress(text, check=check_id),
                                  0x340000)
            check('plain XZ %s: done' % name, st, 1)
            check('plain XZ %s: its check passed' % name, ok & 3, 3)
            check('plain XZ %s: the text in DRAM' % name,
                  qt.readl(DDR + 0x340000 + 4),
                  struct.unpack_from('<I', text, 4)[0])
            check('plain XZ %s: its tail in DRAM' % name,
                  qt.readl(DDR + 0x340000 + len(text) - 4),
                  struct.unpack_from('<I', text, len(text) - 4)[0])
            qt.writel(DDR + 0x340000 + 4, 0)
        odd = bytearray(lzma.compress(text))
        odd[len(odd) // 2] ^= 1
        st, ok = unpack_plain(bytes(odd), 0x350000)
        check('plain XZ: damage fails its check', (st, ok & 3), (1, 0))
        good = lzma.compress(text)
        idx = (struct.unpack_from('<I', good, len(good) - 8)[0] + 1) * 4
        cut = len(good) - 12 - idx
        for name, file in (
                ('no index', good[:cut]),
                ('only the index byte', good[:cut + 1]),
                ('a stray byte for a block', good[:cut] + b'\x01'),
                ('no footer', good[:-12])):
            st, ok = unpack_plain(file, 0x350000)
            check('plain XZ: refused, %s' % name, (st, ok & 3), (1, 0))
        for name, at in (('stream header', 8),
                         ('block header', 12 + (good[12] + 1) * 4 - 1),
                         ('index', cut + idx - 1),
                         ('footer', len(good) - 12)):
            bad = bytearray(good)
            bad[at] ^= 1
            st, ok = unpack_plain(bytes(bad), 0x350000)
            check('plain XZ: refused, a bad %s CRC' % name, (st, ok & 3),
                  (1, 0))
        st, ok = unpack_plain(good + bytes(4), 0x340000)
        check('plain XZ: stream padding is fine', (st, ok & 3), (1, 3))

        # the main intc: XZ's line (MS_IRQ 54, GIC SPI 86) stays behind it
        unpack_plain(lzma.compress(text), 0x340000)
        def line(n):
            qt.step(1)
            up = [i for i in qt.irqs if i.split()[-1] == str(n)]
            return bool(up) and up[-1].startswith('IRQ raise')

        check('intc: Iford\'s upper lines come out masked',
              qt.readw(riu(0x1009, 0x5B)), 0xFFFF)
        check('intc: XZ raw high', qt.readw(riu(0x1009, 0x5C + 3)) >> 6 & 1, 1)
        check('intc: masked, nothing out', line(54), False)
        qt.writew(riu(0x1009, 0x54 + 3), 0xFFBF)
        check('intc: unmasked, it leaves for SPI 86', line(54), True)
        qt.writew(riu(0x1009, 0x54 + 3), 0xFFFF)
        check('intc: masked again, it stops', line(54), False)

        # the MIU MMU: 32 KiB pages, VPA region 8 (MIU 0x40000000), PA 0
        mmu = riu(0x1659, 0)
        qt.writew(mmu + 0x01 * 4, 0x0008)
        for vpa, pa in ((0, 0x800), (1, 0x7FF)):    # out of order in DRAM
            qt.writew(mmu + 0x03 * 4, pa)
            qt.writew(mmu + 0x02 * 4, 0x8000 | vpa)
            qt.writew(mmu + 0x0A * 4, 3)
        qt.writew(mmu, 1)
        qt.writel(0x60000010, 0x5AFE0001)
        qt.writel(0x60008010, 0x5AFE0002)
        check('MMU: the CPU window reaches page 0x800',
              qt.readl(DDR + 0x04000010), 0x5AFE0001)
        check('MMU: and the next VPA page 0x7FF, not 0x801',
              qt.readl(DDR + 0x03FF8010), 0x5AFE0002)
        check('MMU: reads back through the window',
              qt.readl(0x60008010), 0x5AFE0002)

        # the scaler's frame reaches that MMU memory, in order, across pages
        scl = riu(0x1253, 0)
        qt.writew(scl + 0x02 * 4, 0x50)             # 1280
        qt.writew(scl + 0x03 * 4, 16)
        qt.writew(scl + 0x05 * 4, 0x500)
        qt.writew(scl + 0x06 * 4, 0)                # Y: MIU 0x40000000
        qt.writew(scl + 0x07 * 4, 0x400)
        qt.writew(scl + (0x20 + 0x06) * 4, 0x0200)  # C: 8 KiB on
        qt.writew(scl + (0x20 + 0x07) * 4, 0x400)
        qt.writew(scl, 0x10)
        check('SCL: a frame in the Y buffer, not blank',
              qt.readl(0x60000000) != 0, True)
        check('SCL: chroma is the scene\'s, not zero',
              qt.readb(0x60002000) != 0, True)

        # Port 2, the next bank but one, writes its own buffers (majestic's
        # second stream), and port 0's start does not write them
        qt.writew(mmu, 0)
        p2 = riu(0x1255, 0)
        y2, c2 = 0x800000, 0x806000
        qt.writew(p2 + 0x02 * 4, 0x50)              # 1280
        qt.writew(p2 + 0x03 * 4, 16)
        qt.writew(p2 + 0x05 * 4, 0x500)
        for n, a in ((0, y2), (0x20, c2)):
            qt.writew(p2 + (n + 0x06) * 4, (a >> 4) & 0xFFFF)
            qt.writew(p2 + (n + 0x07) * 4, a >> 20)
        qt.writew(scl, 0x10)
        check('SCL: port 0\'s start leaves port 2\'s buffer alone',
              qt.readl(DDR + y2), 0)
        qt.writew(p2, 0x10)
        check('SCL: port 2 writes a frame to its own buffer',
              qt.readl(DDR + y2) != 0, True)
        check('SCL: port 2\'s chroma is the scene\'s, not zero',
              qt.readb(DDR + c2) != 0, True)
        # start triggers one frame: a later write to the control register
        # (mi_scl's masked disable) does not write the buffer again
        qt.writel(DDR + y2, 0)
        qt.writeb(p2 + 1, 0x00)                     # the low byte kept
        check('SCL: the start bit does not stay set', qt.readw(p2) & 0x10, 0)
        check('SCL: disabling the port writes no frame', qt.readl(DDR + y2), 0)
        # Iford: bit 15 changes nothing.  Its encoder, sstar-venc, reads
        # memory and never takes a ring from the scaler, so the frame is
        # written as before (infinity6c's ring: test_i6c_scl_ring)
        qt.writew(p2, 0x8011)
        check('SCL (Iford): a port with bit 15 still writes its frame',
              qt.readl(DDR + y2) != 0, True)

        # The image pipe: sensor, statistics, white balance, the scaler.  The
        # ISP's frame clock, group 0 bit 12, with the stats grids the driver
        # sets; the sensor's exposure over I2C, as the vendor's AE writes it.
        st = riu(0x131B, 0)
        ae, awb, histo = 0x500000, 0x501000, 0x509700
        for reg, base in ((0x08, ae), (0x0A, awb), (0x0C, histo)):
            qt.writew(st + reg * 4, (base >> 4) & 0xFFFF)
            qt.writew(st + (reg + 1) * 4, base >> 20)
        for reg, val in ((0x30, 79), (0x31, 44), (0x32, 31), (0x33, 31),
                         (0x40, 19), (0x41, 15), (0x42, 127), (0x43, 89),
                         (0x02, 0x1111)):
            qt.writew(st + reg * 4, val)

        def sensor(page, reg, val):
            i2c = 0x1F222A00
            for r, v in ((0xFD, page), (reg, val)):
                qt.writew(i2c + 0x00 * 4, 0)
                qt.writeb(i2c + 0x01 * 4, 1)
                for b in (0x3C << 1, r, v):
                    qt.writew(i2c + 0x02 * 4, b)
                qt.writeb(i2c + 0x01 * 4 + 1, 1)

        def frame():
            qt.step(50000000)

        def means():
            d = [qt.readb(DDR + ae + 4 * i + 3) for i in range(32 * 32)]
            return sum(d) / len(d), max(d)

        def expose(lines):
            sensor(1, 0x03, lines >> 8)
            sensor(1, 0x04, lines & 0xFF)
            frame()

        qt.writew(riu(0x1302, 0x28), 0xEFFF)
        expose(50)
        low, _ = means()
        check('ISP: AE statistics reach DRAM', low > 0, True)
        expose(100)
        high, peak = means()
        check('ISP: twice the rows, twice the mean Y (%.1f, %.1f)' %
              (low, high), 1.7 < high / low < 2.3, True)
        check('ISP: the logo is brighter than the mean', peak > high * 2, True)
        expose(1500)
        rgb = [qt.readb(DDR + awb + 3 * (128 * 80 + 2) + c) for c in range(3)]
        check('ISP: AWB at the wedge\'s band, the light\'s colour %r' % rgb,
              rgb[1] > rgb[2] > rgb[0] > 0, True)
        bins = [qt.readw(DDR + histo + 2 * i) for i in range(128)]
        check('ISP: the histogram counts AWB\'s 128 x 90 blocks', sum(bins),
              128 * 90)
        check('ISP: histogram 1 likewise',
              sum(qt.readw(DDR + histo + 0x200 + 2 * i) for i in range(128)),
              128 * 90)

        def chroma():
            """U, V of the band at the foot of the picture, through SCL"""
            qt.writew(scl + 0x03 * 4, 720)
            for n, a in ((0, 0x600000), (0x20, 0x700000)):
                qt.writew(scl + (n + 0x06) * 4, (a >> 4) & 0xFFFF)
                qt.writew(scl + (n + 0x07) * 4, a >> 20)
            frame()
            qt.writew(scl, 0x10)
            o = DDR + 0x700000 + 330 * 0x500 + 8
            return qt.readb(o), qt.readb(o + 1)

        wbg = riu(0x1312, 0)
        qt.writew(wbg + 0x40 * 4, 0)
        u, v = chroma()
        check('ISP: gains off, the band keeps the light\'s tint (%d, %d)' %
              (u, v), v < 124 or u > 132, True)
        qt.writew(wbg + 0x41 * 4, 2089)
        qt.writew(wbg + 0x44 * 4, 1024)
        qt.writew(wbg + 0x47 * 4, 1024)
        qt.writew(wbg + 0x4A * 4, 1765)
        qt.writew(wbg + 0x40 * 4, 1)
        u, v = chroma()
        check('ISP: WBG takes the 5000 K tint out (%d, %d)' % (u, v),
              abs(u - 128) <= 2 and abs(v - 128) <= 2, True)

        # VIF's write DMA: a queued buffer takes the frame
        wd, di = riu(0x1358, 0), riu(0x130C, 0)
        qt.writew(wd + 0x04 * 4, 3200 // 16)
        qt.writew(wd, 1)
        qt.writew(wd + 0x06 * 4, (0x800000 >> 4) & 0xFFFF)
        qt.writew(wd + 0x07 * 4, 0x800000 >> 20)
        qt.writeb(wd + 0x0C * 4 + 1, 1)
        qt.writew(wd, 0x11)
        check('WDMA: the buffer in the FIFO', qt.readw(wd + 0x0E * 4) & 7, 1)
        qt.writew(di + 0x03 * 0, 0xFFFE)
        qt.step(50000000)
        check('WDMA: the frame\'s end raised', qt.readw(di + 0x03 * 4) & 1, 1)
        check('WDMA: and its start', qt.readw(di + 0x17 * 4) & 1, 1)
        check('WDMA: the FIFO emptied', qt.readw(wd + 0x0E * 4) & 7, 0)
        qt.writeb(wd + 0x0C * 4 + 1, 0)
        check('WDMA: reports the buffer done',
              qt.readw(wd + 0x0E * 4) | qt.readw(wd + 0x0F * 4) << 16,
              0x800000 >> 4)
        check('WDMA: Bayer data at the row of the logo',
              any(qt.readl(DDR + 0x800000 + 700 * 3200 + x) for x in
                  range(800, 2400, 80)), True)
        qt.writew(di + 0x02 * 4, 1)
        check('WDMA: the status clears', qt.readw(di + 0x03 * 4) & 1, 0)

        # the IPU's supply and space, the RNG
        chip = riu(0x101E, 0x6C)
        qt.writew(chip, 1)
        check('IPU: the supply reads up', qt.readw(chip) & 0x100, 0x100)
        qt.writew(chip, 0x11)
        check('IPU: power off takes it down', qt.readw(chip) & 0x100, 0)
        qt.writew(chip, 0)
        qt.writel(0x19000000 + 0x1360000 - 0x1000000 + 0xA4, 0x4000)
        check('IPU: its registers hold (storage: no block behind them)',
              qt.readl(0x19000000 + 0x1360000 - 0x1000000 + 0xA4), 0x4000)
        check('RNG: ready', qt.readw(riu(0x112F, 0x23)) >> 15, 1)
        a = [qt.readw(riu(0x112F, 0x22)) for i in range(8)]
        check('RNG: its words change', len(set(a)) > 1, True)
    finally:
        qt.close()


def seal_ipl(img, at=0, end=b'_LPI'):
    """The end mark and the CRC of an image that has its header and size."""
    size = struct.unpack_from('<H', img, at + 8)[0]
    img[at + size - 4:at + size] = end
    crc = 0xFFFF
    for b in img[at + 0x10:at + size]:
        crc ^= b
        for _ in range(8):
            crc = crc >> 1 ^ (0xA001 if crc & 1 else 0)
    struct.pack_into('<H', img, at + 12, crc)


def i6_image(tmp, name):
    path = os.path.join(tmp, name)
    img = bytearray(b'\xFF' * 0x1000000)
    img[0:12] = b'\x06\x00\x00\xEAIPL_' + struct.pack('<I', 0x200)
    img[0x1234:0x1238] = b'NOR!'
    seal_ipl(img)
    open(path, 'wb').write(img)
    return path


def test_i6e_media(qemu, tmp):
    print('infinity6e media: VIF, ISP, the Wave5 encoder, SCL interrupts')
    path = i6_image(tmp, 'i6m.bin')
    wave = 0x1F345200
    bs = 0x01000000     # MIU; DRAM holds it at +0x20000000
    src = 0x01100000
    qt = QTest(qemu, 'ssc338q,flash-file=' + path, [])
    try:
        # MIIC1 DMA: a NACK is reported, as HAL_HWI2C_DMA_WaitDone reads it
        i2c = 0x1F223200
        def dma_read(addr):
            qt.writew(i2c + 0x2A * 4, 1)
            qt.writew(i2c + 0x29 * 4, 0)
            qt.writew(i2c + 0x23 * 4, 1 << 6)
            qt.writew(i2c + 0x21 * 4, 0)
            qt.writew(i2c + 0x22 * 4, 0x0120)
            qt.writew(i2c + 0x2E * 4, addr)
            qt.writew(i2c + 0x2F * 4, 1)
            qt.writew(i2c + 0x24 * 4, 1)
            return (qt.readw(i2c + 0x02 * 4) >> 8) & 1
        check('MIIC DMA: nobody at 0x40 is a NACK', dma_read(0x40), 1)
        check('MIIC DMA: the imx415 at 0x1A answers', dma_read(0x1A), 0)
        # VIF: unmasked but not enabled, no frames
        vif = riu(0x1304, 0)
        qt.writew(vif + 0x0B * 4, 0xFFDE)
        qt.step(100 * 1000000)
        check('VIF: no frames before the channel is enabled',
              qt.readw(vif + 0x0E * 4), 0)
        qt.writew(vif, 0x8000)
        qt.step(50 * 1000000)
        check('VIF: frame start and frame end once enabled',
              qt.readw(vif + 0x0E * 4) & 0x21, 0x21)
        qt.writew(vif + 0x0D * 4, 0x21)
        check('VIF: status clears', qt.readw(vif + 0x0E * 4) & 0x21, 0)
        # the sensor mask reads as in force: MHal_VIF_InputMask waits for it,
        # and channel 1, masked by MHal_VIF_Init with no sensor, stays 0
        vif1 = riu(0x1304, 0x40)
        for v in (vif, vif1):
            qt.writeb(v + 0x08 * 4, 1)
        check('VIF: a sensor mask waits for the frame',
              [qt.readw(v + 0x08 * 4) for v in (vif, vif1)], [0, 0])
        qt.step(50 * 1000000)
        check('VIF: and without frames never applies',
              [qt.readw(v + 0x08 * 4) for v in (vif, vif1)], [1, 0])
        qt.writeb(vif + 0x08 * 4, 0)
        check('VIF: unmasking waits too', qt.readw(vif + 0x08 * 4), 1)
        qt.step(50 * 1000000)
        check('VIF: unmasked', qt.readw(vif + 0x08 * 4), 0)
        # disabled before the frame that was due: no frame, no new mask
        qt.writeb(vif + 0x08 * 4, 1)
        qt.writew(vif, 0)
        qt.writew(vif + 0x0D * 4, 0x21)
        qt.step(100 * 1000000)
        check('VIF: a disabled channel has no late frame',
              [qt.readw(vif + r * 4) for r in (0x0E, 0x08)], [0, 0])
        qt.writew(vif, 0x8000)
        qt.step(50 * 1000000)
        check('VIF: enabled again, a frame and the mask',
              [qt.readw(vif + r * 4) for r in (0x0E, 0x08)], [0x21, 1])
        qt.writeb(vif + 0x08 * 4, 0)
        qt.step(50 * 1000000)
        qt.writew(vif, 0)
        qt.writew(vif + 0x0D * 4, 0x21)
        # ISP: five groups, so reg 0x40 is not a mask reset to all ones
        isp = riu(0x1302, 0)
        check('ISP: group 1 masked from reset', qt.readw(isp + 0x28 * 4), 0xFFFF)
        check('ISP: reg 0x40 (WDMA status, polled for bit 9) idle',
              qt.readw(isp + 0x40 * 4) & 0x200, 0)
        qt.writew(isp + 0x28 * 4, 0)
        qt.step(100 * 1000000)
        check('ISP: no frames before ISP_EnableISP', qt.readw(isp + 0x2B * 4), 0)
        qt.writew(isp, 1)
        qt.step(50 * 1000000)
        check('ISP: frames once enabled',
              (qt.readw(isp + 0x2B * 4) >> 12) & 1, 1)
        qt.writew(isp, 0)
        # Wave5: boot
        check('Wave5: not running before INIT_VPU', qt.readl(wave + 0x04), 0)
        qt.writel(wave + 0x70, 1)
        qt.writel(wave + 0x100, 1)
        qt.writel(wave + 0x6C, 1)
        check('Wave5: INIT_VPU ends busy', qt.readl(wave + 0x70), 0)
        check('Wave5: INIT_VPU succeeded', qt.readl(wave + 0x108), 1)
        check('Wave5: running', qt.readl(wave + 0x04) != 0, True)
        check('Wave5: FIO ready', qt.readl(wave + 0x20) >> 31, 1)

        def cmd(c, opt=0, inst=0):
            qt.writel(wave + 0x104, opt)
            qt.writel(wave + 0x110, inst)
            qt.writel(wave + 0x70, 1)
            qt.writel(wave + 0x100, c)
            qt.writel(wave + 0x38, 1)

        cmd(0x0008)
        qt.writel(wave + 0x11C, 64 << 16 | 64)
        qt.writel(wave + 0x130, 2 << 16)
        cmd(0x0200)
        cmd(0x4000, 0x40)
        check('Wave5: sequence query succeeds', qt.readl(wave + 0x1DC), 1)
        check('Wave5: one framebuffer asked for', qt.readl(wave + 0x11C), 1)
        # headers
        qt.writel(wave + 0x118, bs)
        qt.writel(wave + 0x11C, 0x10000)
        cmd(0x0100, 0x10)
        qt.step(10 * 1000000)
        cmd(0x4000, 0x02)
        n = qt.readl(wave + 0x14C)
        check('Wave5: headers written', n > 0, True)
        head = [qt.readl(0x20000000 + bs + i) for i in range(0, 8, 4)]
        check('Wave5: headers start with a VPS',
              [head[0], head[1] & 0x7E], [0x01000000, 32 << 1])
        # pictures: a source, IDR then P with a GOP of 2
        for i in range(0, 64 * 96, 4):
            qt.writel(0x20000000 + src + i, 0x80808080 if i >= 64 * 64
                      else 0x20406080)
        sizes = []
        for f in range(3):
            qt.writel(wave + 0x118, bs)
            qt.writel(wave + 0x11C, 0x10000)
            qt.writel(wave + 0x148, src)
            qt.writel(wave + 0x14C, src + 64 * 64)
            qt.writel(wave + 0x154, 64 << 16 | 64)
            qt.writel(wave + 0x1E8, 0)
            qt.writel(wave + 0x34, 0xFFFFFFFF)
            qt.writel(wave + 0x48, 0x100)
            cmd(0x0100, 0x02)
            # busy is the command's, taken into the queue at once: a stock
            # driver spins on it, and must not spin for a whole picture
            check('Wave5: picture %d accepted at once' % f,
                  qt.readl(wave + 0x70), 0)
            check('Wave5: picture %d not done yet' % f,
                  qt.readl(wave + 0x1E8), 0)
            qt.step(10 * 1000000)
            check('Wave5: picture %d done' % f, qt.readl(wave + 0x70), 0)
            check('Wave5: picture %d in the done-instance bits' % f,
                  qt.readl(wave + 0x1E8), 1)
            check('Wave5: picture %d raises the encoder bit' % f,
                  qt.readl(wave + 0x4C) & 0x100, 0x100)
            cmd(0x4000, 0x02)
            check('Wave5: picture %d type' % f, qt.readl(wave + 0x124),
                  [0, 1, 0][f])
            check('Wave5: no stale warning', qt.readl(wave + 0x1D4), 0)
            sizes.append(qt.readl(wave + 0x14C))
            w = qt.readl(0x20000000 + bs)
            b = qt.readl(0x20000000 + bs + 4) & 0xFF
            check('Wave5: picture %d starts with %s' % (f, ['a VPS', 'a slice',
                                                            'a VPS'][f]),
                  [w, (b >> 1) & 0x3F], [0x01000000, [32, 1, 32][f]])
        check('Wave5: a P picture of the same source is smaller',
              sizes[1] < sizes[0], True)
        # strides narrower than the picture, and a stream buffer of 4 GiB
        qt.writel(wave + 0x118, bs)
        qt.writel(wave + 0x11C, 0xFFFFFFFF)
        qt.writel(wave + 0x148, src)
        qt.writel(wave + 0x14C, src + 64 * 64)
        qt.writel(wave + 0x154, 1 << 16 | 1)
        cmd(0x0100, 0x02)
        qt.step(10 * 1000000)
        check('Wave5: survives them', qt.proc.poll() is None, True)
        cmd(0x4000, 0x02)
        # a header with a picture right behind it, and results nobody took yet
        q = 3
        cmd(0x0008, 0, q)
        qt.writel(wave + 0x11C, 64 << 16 | 64)
        qt.writel(wave + 0x130, 30 << 16)
        cmd(0x0200, 0, q)

        def queue(opt, at):
            qt.writel(wave + 0x118, at)
            qt.writel(wave + 0x11C, 0x10000)
            qt.writel(wave + 0x148, src)
            qt.writel(wave + 0x14C, src + 64 * 64)
            qt.writel(wave + 0x154, 64 << 16 | 64)
            cmd(0x0100, opt, q)

        def result():
            cmd(0x4000, 0x02, q)
            return [qt.readl(wave + r) for r in (0x168, 0x14C, 0x124)]
        queue(0x10, bs + 0x20000)
        queue(0x02, bs + 0x40000)
        qt.step(6 * 1000000)
        at, hdr, _ = result()
        check('Wave5: a header queued before a picture is its own result',
              [at, 0 < hdr < 256], [bs + 0x20000, True])
        qt.step(6 * 1000000)
        at, idr, kind = result()
        check('Wave5: then the picture, an IDR',
              [at, idr > hdr, kind], [bs + 0x40000, True, 0])
        check('Wave5: and it is in its buffer',
              qt.readl(0x20000000 + bs + 0x40000), 0x01000000)
        queue(0x02, bs + 0x60000)
        qt.step(10 * 1000000)
        queue(0x02, bs + 0x80000)
        at, n, kind = result()
        check('Wave5: a new picture leaves the last one\'s result',
              [at, n > 0, kind], [bs + 0x60000, True, 1])
        qt.step(10 * 1000000)
        check('Wave5: until it is done', result()[0], bs + 0x80000)
        # headers asked for mid-GOP, as mi_venc does, leave the stream alone
        mid = 2
        cmd(0x0008, 0, mid)
        qt.writel(wave + 0x11C, 64 << 16 | 64)
        qt.writel(wave + 0x130, 30 << 16)
        cmd(0x0200, 0, mid)
        pocs = []
        for f in range(4):
            qt.writel(wave + 0x118, bs)
            qt.writel(wave + 0x11C, 0x10000)
            if f == 2:
                cmd(0x0100, 0x10, mid)
                qt.step(10 * 1000000)
                cmd(0x4000, 0x02, mid)
                qt.writel(wave + 0x118, bs)
                qt.writel(wave + 0x11C, 0x10000)
            qt.writel(wave + 0x148, src)
            qt.writel(wave + 0x14C, src + 64 * 64)
            qt.writel(wave + 0x154, 64 << 16 | 64)
            cmd(0x0100, 0x02, mid)
            qt.step(10 * 1000000)
            cmd(0x4000, 0x02, mid)
            pocs.append(qt.readl(wave + 0x128))
        check('Wave5: POC runs on across a header request',
              pocs[3] - pocs[0], 3)
        # A cascade (infinity6c's VENC to VENC bind): 0x144's high half names
        # the channel a picture comes from [31:24] and goes to [23:16].  The
        # sub's own source is flat; the main's is noise.  Every picture intra.
        main, sub = 3, 4
        flat, noisy = 0x01200000, 0x01300000
        for n, size in ((main, 64), (sub, 32)):
            cmd(0x0008, 0, n)
            qt.writel(wave + 0x11C, size << 16 | size)
            qt.writel(wave + 0x130, 1 << 16)
            cmd(0x0200, 0, n)
        for i in range(0, 64 * 96, 4):
            qt.writel(0x20000000 + flat + i, 0x80808080)
            v = (i * 2654435761) & 0xFFFFFFFF
            qt.writel(0x20000000 + noisy + i, v ^ (v >> 13))

        def pic(n, source, w, chans):
            qt.writel(wave + 0x118, bs)
            qt.writel(wave + 0x11C, 0x10000)
            qt.writel(wave + 0x144, chans << 16)
            qt.writel(wave + 0x148, source)
            qt.writel(wave + 0x14C, source + w * w)
            qt.writel(wave + 0x154, w << 16 | w)
            cmd(0x0100, 0x02, n)
            qt.step(10 * 1000000)
            cmd(0x4000, 0x02, n)
            return qt.readl(wave + 0x14C)

        alone = pic(sub, flat, 32, 0xFFFF)
        pic(main, flat, 64, 0xFF00 | sub)
        check('Wave5 cascade: a flat main gives the sub the same picture',
              pic(sub, noisy, 32, main << 8 | 0xFF), alone)
        pic(main, noisy, 64, 0xFF00 | sub)
        fed = pic(sub, flat, 32, main << 8 | 0xFF)
        check('Wave5 cascade: the sub encodes its main\'s picture, not its '
              'own flat source (%d bytes, alone %d)' % (fed, alone),
              fed > alone, True)
        check('Wave5 cascade: a high half of 0 names no channel',
              pic(sub, flat, 32, 0), alone)
        qt.writel(wave + 0x144, 0)
        # H.264: the instance register's high half, as mi_venc writes it
        avc = 3 << 16 | 1
        cmd(0x0008, 0, avc)
        qt.writel(wave + 0x11C, 64 << 16 | 64)
        qt.writel(wave + 0x130, 2 << 16)
        cmd(0x0200, 0, avc)
        qt.writel(wave + 0x118, bs)
        qt.writel(wave + 0x11C, 0x10000)
        cmd(0x0100, 0x10, avc)
        qt.step(10 * 1000000)
        cmd(0x4000, 0x02, avc)
        check('AVC: headers are an SPS', [qt.readl(0x20000000 + bs),
              qt.readb(0x20000000 + bs + 4)], [0x01000000, 0x67])
        check('AVC: and no VPS', qt.readb(0x20000000 + bs + 4) >> 1 & 0x3F != 32,
              True)
        nal = []
        for f in range(2):
            qt.writel(wave + 0x118, bs)
            qt.writel(wave + 0x11C, 0x10000)
            qt.writel(wave + 0x148, src)
            qt.writel(wave + 0x14C, src + 64 * 64)
            qt.writel(wave + 0x154, 64 << 16 | 64)
            cmd(0x0100, 0x02, avc)
            qt.step(10 * 1000000)
            cmd(0x4000, 0x02, avc)
            nal.append(qt.readb(0x20000000 + bs + 4))
        check('AVC: the IDR brings its SPS, the next is a slice', nal,
              [0x67, 0x41])
        # SCL interrupts
        sc = riu(0x1218, 0)
        check('SCL: masked from reset', qt.readw(sc + 0x08 * 4), 0xFFFF)
    finally:
        qt.close()


def test_sd2(qemu, tmp):
    print('second SD hosts: their bank, their own card')
    card = os.path.join(tmp, 'card2.img')
    with open(card, 'wb') as f:
        f.truncate(16 * 1024 * 1024)
    extra = ['-drive', 'if=sd,index=1,format=raw,file=' + card]
    path = i6_image(tmp, 'i6sd.bin')
    for machine in ('ssc325', 'ssc337', 'ssc338q', 'ssc377'):
        qt = QTest(qemu, machine + ',flash-file=' + path, extra)
        try:
            check(machine + ': a host at bank 0x1410 answers its reset',
                  (qt.writew(riu(0x1410, 0x3F), 0) or
                   qt.readw(riu(0x1410, 0x3F))) & 0xE, 0xE)
        finally:
            qt.close()


def test_i6_media(qemu, tmp):
    print('infinity6 media: the wiring OpenIPC\'s mhal.ko expects')
    path = i6_image(tmp, 'i6m.bin')
    qt = QTest(qemu, 'ssc325,flash-file=' + path, [])
    try:
        isp = riu(0x1302, 0)
        for reg in (0x28, 0x56, 0x4A, 0x5B, 0x2D):
            check('ISP: a group masked from reset at reg 0x%x' % reg,
                  qt.readw(isp + reg * 4), 0xFFFF)
        qt.writew(isp + 0x28 * 4, 0)
        qt.writew(isp, 1)
        qt.step(50 * 1000000)
        check('ISP: frame start and process done, DrvIspISR',
              qt.readw(isp + 0x2B * 4) >> 14, 3)
        check('ISP: no ROT ERROR in the fifth group',
              qt.readw(isp + 0x30 * 4), 0)
        vif = riu(0x1319, 0)
        qt.writew(vif, 0x8000)
        qt.writew(vif + 0x0B * 4, 0)
        qt.step(50 * 1000000)
        check('VIF: at bank 0x1319, frame end on bit 1',
              qt.readw(vif + 0x0E * 4) & 3, 3)
        cq = riu(0x1120, 0)
        check('CMDQ: idle, with HAL_CMDQ_Read_Irq_Status\'s error bits clear',
              qt.readw(cq + 0x45 * 4) & 0x1F00, 0x0800)
        check('H.265 is not modelled here: no Wave5 at 0x1F345200',
              qt.readl(0x1F345204), 0)
        mfe = 0x1F264E00
        qt.writew(mfe + 0x1C * 4, 0xFE)
        check('MFE: at the DTS "mfe-0"', qt.readw(mfe + 0x1C * 4) & 0xFF, 0xFE)
    finally:
        qt.close()


def test_i6_jpe(qemu, tmp):
    print('infinity6 family JPE: jpe2\'s registers, its own interrupt mask')
    path = i6_image(tmp, 'i6j.bin')
    jpe = 0x1F2C4000
    qt = QTest(qemu, 'ssc337,flash-file=' + path, [])
    try:
        check('masked from reset', qt.readw(jpe + 0x22 * 4), 0xFF)
        qt.writew(jpe + 0x01 * 4, 64)
        qt.writew(jpe + 0x02 * 4, 64)
        qt.writew(jpe + 0x5E * 4, 0x0404)
        for i in range(0, 64 * 96, 4):
            qt.writel(DRAM + 0x100000 + i, 0x80808080)
        qt.writew(jpe + 0x06 * 4, 0x1000)
        qt.writew(jpe + 0x07 * 4, 0)
        qt.writew(jpe + 0x0A * 4, 0x1100)
        qt.writew(jpe + 0x0B * 4, 0)
        out, end = 0x200000 >> 2, 0x20FFFF >> 2
        for addr, name in ((out, 0), (end, 1)):
            qt.writew(jpe + 0x3C * 4, addr & 0xFFFF)
            qt.writew(jpe + 0x3D * 4, addr >> 16 | name << 14)
            qt.writew(jpe + 0x3E * 4, 1)
        qt.writew(jpe + 0x22 * 4, 0xFE)
        qt.writew(jpe + 0x00 * 4, 3)
        qt.step(100 * 1000000)
        check('frame done, past the mask at 0x22',
              qt.readw(jpe + 0x1E * 4) & 1, 1)
        check('a scan in DRAM', qt.readl(DRAM + 0x200000) != 0, True)
        qt.writew(jpe + 0x1D * 4, 1)
        check('0x1D clears it', qt.readw(jpe + 0x1E * 4) & 1, 0)
        # infinity6e's driver resets just after the start it means
        qt.writew(jpe + 0x00 * 4, 3)
        qt.writew(jpe + 0x06 * 4, 1)
        qt.writew(jpe + 0x00 * 4, 0xF0)
        qt.writew(jpe + 0x00 * 4, 0xF2)
        qt.step(100 * 1000000)
        check('a reset after the start leaves the frame',
              qt.readw(jpe + 0x1E * 4) & 1, 1)
        check('and its source', qt.readw(jpe + 0x06 * 4), 0x1000)
        # a source past DRAM, unmapped: the scaler's pattern, not wrapped DRAM
        def scan(page):
            qt.writew(jpe + 0x06 * 4, page & 0xFFFF)
            qt.writew(jpe + 0x07 * 4, page >> 16)
            qt.writew(jpe + 0x1D * 4, 0xFF)
            qt.writew(jpe + 0x00 * 4, 3)
            qt.step(100 * 1000000)
            return qt.readw(jpe + 0x44 * 4)

        # 128 MiB here: past it reads as nothing, unless it is the pattern
        check('a source past DRAM is the test pattern',
              scan(0x100000) != scan(0x7000), True)
        qt.writew(jpe + 0x06 * 4, 0x1000)
        qt.writew(jpe + 0x07 * 4, 0)
        # infinity6e's driver finishes a picture from a record the engine
        # writes: _IsrFunc() and _EncDone()
        dump = 0x300000
        qt.writew(jpe + 0x52 * 4, (dump >> 4) & 0xFFFF)
        qt.writew(jpe + 0x53 * 4, dump >> 20)
        qt.writew(jpe + 0x1D * 4, 1)
        qt.writew(jpe + 0x00 * 4, 3)
        qt.step(100 * 1000000)
        check('no record while 0x53 bit 15 is off',
              qt.readl(DRAM + dump + 4), 0)
        qt.writew(jpe + 0x53 * 4, dump >> 20 | 0x8000)
        # a size that ends inside a word, so the index is not 0
        for height in range(64, 160, 8):
            qt.writew(jpe + 0x02 * 4, height)
            qt.writel(DRAM + 0x100000 + height, 0x8000FF40 + height)
            qt.writew(jpe + 0x1D * 4, 1)
            qt.writew(jpe + 0x00 * 4, 3)
            qt.step(100 * 1000000)
            if qt.readw(jpe + 0x42 * 4) & 3:
                break
        check('a scan ending inside a word',
              qt.readw(jpe + 0x42 * 4) & 3 != 0, True)
        word = qt.readl(DRAM + dump + 4)
        check('the record names a finished picture', word & 0x1FF, 1)
        check('from the output buffer\'s start',
              qt.readl(DRAM + dump + 8), out)
        wptr = qt.readw(jpe + 0x44 * 4) | qt.readw(jpe + 0x45 * 4) << 16
        check('to the last word', qt.readl(DRAM + dump + 12), wptr)
        check('and the byte in it', word >> 24 & 3,
              qt.readw(jpe + 0x42 * 4) & 3)
        # a full buffer is a picture in progress to the driver
        qt.writel(DRAM + dump + 4, 0)
        for addr, name in ((out, 0), (out + 4, 1)):
            qt.writew(jpe + 0x3C * 4, addr & 0xFFFF)
            qt.writew(jpe + 0x3D * 4, addr >> 16 | name << 14)
            qt.writew(jpe + 0x3E * 4, 1)
        qt.writew(jpe + 0x1D * 4, 0xFF)
        qt.writew(jpe + 0x22 * 4, 0xFC)
        qt.writew(jpe + 0x00 * 4, 3)
        qt.step(100 * 1000000)
        check('buffer full', qt.readw(jpe + 0x1E * 4) & 2, 2)
        check('leaves no record', qt.readl(DRAM + dump + 4), 0)
    finally:
        qt.close()


def test_i6_mask(qemu, tmp):
    print('infinity6 proper: JPE and the scaler\'s first interrupt')
    path = i6_image(tmp, 'i6m.bin')
    jpe = 0x1F264000
    qt = QTest(qemu, 'ssc325,flash-file=' + path, [])
    try:
        check('the JPE mask stays at 0x1C', qt.readw(jpe + 0x1C * 4), 0xFF)
        check('0x22 is free', qt.readw(jpe + 0x22 * 4), 0)
        scl = riu(0x1218, 0)
        # no buffer programmed: the driver waits for this one to set it
        for r in range(3):
            qt.writew(scl + (0x08 + r) * 4, 0)
        isp = riu(0x1302, 0)
        qt.writew(isp + 0x28 * 4, 0)
        qt.writew(isp, 1)
        qt.step(100 * 1000000)
        check('the scaler interrupts with no buffer',
              qt.readw(scl + 0x13 * 4) != 0, True)
    finally:
        qt.close()


def test_i6_mfe(qemu, tmp):
    print('infinity6 MFE: the ven banks, the record, I and P')
    path = i6_image(tmp, 'i6f.bin')
    mfe, ven, out = 0x1F264E00, riu(0x1329, 0), riu(0x132B, 0)
    w, h, src, obuf = 128, 96, 0x100000, 0x200000
    rec_a, rec_b = 0x300000, 0x310000

    def job(qt, rec, intra, start=True):
        for r, v in ((0x11, w), (0x12, h), (0x15, w),
                     (0x20, src & 0xFFFF), (0x21, src >> 16),
                     (0x22, (src + w * h) & 0xFFFF),
                     (0x23, (src + w * h) >> 16)):
            qt.writew(ven + r * 4, v)
        for r, v in ((0x03, obuf & 0xFFFF), (0x04, obuf >> 16),
                     (0x05, 0xFFF0), (0x06, (obuf >> 16))):
            qt.writew(out + r * 4, v)
        qt.writew(mfe + 0x1C * 4, 0)
        qt.writew(mfe + 0x1D * 4, 0xFF)
        qt.writew(mfe + 0x00 * 4, 0xE200)
        qt.writew(mfe + 0x01 * 4, (rec >> 4) & 0xFFFF)
        qt.writew(mfe + 0x02 * 4, rec >> 20)
        qt.writew(mfe + 0x03 * 4, 0x0243)
        qt.writew(mfe + 0x39 * 4, 0x9C if intra else 0x8C)
        qt.writew(ven + 0x10 * 4, 0x0609 if start else 0x0608)
        qt.writew(mfe + 0x47 * 4, 0x10)
        qt.writew(mfe + 0x46 * 4, 0x1234)
        qt.writew(mfe + 0x48 * 4, 0x0800)
        return qt.readw(mfe + 0x42 * 4) | qt.readw(mfe + 0x43 * 4) << 16

    qt = QTest(qemu, 'ssc325,flash-file=' + path, [])
    try:
        x = 1
        # noise in Y only, so that the planes cannot be swapped unseen
        for i in range(0, w * h, 4):
            x = (x * 1103515245 + 12345) & 0xFFFFFFFF
            qt.writel(DRAM + src + i, x)
        for i in range(0, w * h // 2, 4):
            qt.writel(DRAM + src + w * h + i, 0x80808080)
        job(qt, rec_a, True, start=False)
        check('no start bit, no frame', qt.readw(mfe + 0x1E * 4) & 1, 0)
        check('and no record', qt.readl(DRAM + rec_a), 0)
        bits_i = job(qt, rec_a, True)
        check('frame done', qt.readw(mfe + 0x1E * 4) & 1, 1)
        check('the record: the bit count',
              qt.readw(DRAM + rec_a) | qt.readw(DRAM + rec_a + 2) << 16,
              bits_i)
        check('more bits than 16 can hold', bits_i > 0xFFFF, True)
        check('the record: done', qt.readw(DRAM + rec_a + 0xBE) & 1, 1)
        check('the header, at the output buffer in 0x132B',
              qt.readw(DRAM + obuf), 0x3412)
        check('a whole picture of noise, at 0x1329\'s size',
              bits_i > w * h * 8, True)
        qt.writew(mfe + 0x90 * 4, 1)
        check('the pitch is 0x1329\'s, not 0x90\'s',
              job(qt, rec_a, True), bits_i)
        bits_p = job(qt, rec_a, False)
        check('0x39 bit 4 clear: P, skipped against its reference',
              bits_p < bits_i / 8, True)
        bits_other = job(qt, rec_b, False)
        check('another stream has its own reference',
              bits_other > bits_i / 2, True)
        check('its record is its own',
              qt.readw(DRAM + rec_b + 0xBE) & 1, 1)
        qt.writew(mfe + 0x1D * 4, 0xFF)
        qt.writew(mfe + 0x1C * 4, 0x0100)
        check('CMDQ\'s force raises frame done',
              qt.readw(mfe + 0x1E * 4) & 1, 1)
    finally:
        qt.close()


def test_i6_mhe(qemu, tmp):
    print('infinity6 MHE: the packer, the record, I and P')
    path = i6_image(tmp, 'i6h.bin')
    mhe, ven, out = 0x1F264800, riu(0x1329, 0), riu(0x132B, 0)
    w, h, src, obuf = 640, 480, 0x100000, 0x200000
    rec_a, rec_b = 0x300000, 0x310000
    idr = (0x0000, 0x0001, 0x2601, 0xAC10, 0xC000)
    trail = (0x0000, 0x0001, 0x0201, 0xD00C, 0x8218)

    def job(qt, rec, words, qp=30, start=True, rec_on=True):
        for r, v in ((0x13, w - 1), (0x14, h - 1), (0x15, w),
                     (0x20, src & 0xFFFF), (0x21, src >> 16),
                     (0x22, (src + w * h) & 0xFFFF),
                     (0x23, (src + w * h) >> 16)):
            qt.writew(ven + r * 4, v)
        for r, v in ((0x03, obuf & 0xFFFF), (0x04, obuf >> 16),
                     (0x05, 0xFFF0), (0x06, (obuf >> 16))):
            qt.writew(out + r * 4, v)
        qt.writew(mhe + 0x1C * 4, 0)
        qt.writew(mhe + 0x1D * 4, 0xFF)
        qt.writew(mhe + 0x48 * 4, qp)
        qt.writew(mhe + 0x400 + 0x65 * 4, rec & 0xFFFF)
        qt.writew(mhe + 0x400 + 0x66 * 4, rec >> 16)
        qt.writew(mhe + 0x400 + 0x67 * 4, 1 if rec_on else 0)
        qt.writew(ven + 0x10 * 4, 0x0603 if start else 0x0602)
        qt.writew(mhe + 0x4A * 4, (len(words) - 1) << 5 | 8)
        for v in words:
            qt.writew(mhe + 0x49 * 4, v)
            qt.writew(mhe + 0x4B * 4, 0x2F38)
        return (qt.readw(mhe + 0x200 + 0x73 * 4) |
                qt.readw(mhe + 0x200 + 0x74 * 4) << 16)

    qt = QTest(qemu, 'ssc325,flash-file=' + path, [])
    try:
        # hevc-enc codes a block's level, so flat 8x8 blocks of noise
        x = 1
        for by in range(0, h, 8):
            row = []
            for bx in range(0, w, 8):
                x = (x * 1103515245 + 12345) & 0xFFFFFFFF
                row.append(((x >> 16) & 0xFF) * 0x01010101)
            for line in range(8):
                base = DRAM + src + (by + line) * w
                for i, v in enumerate(row):
                    qt.writel(base + i * 8, v)
                    qt.writel(base + i * 8 + 4, v)
        for i in range(0, w * h // 2, 4):
            qt.writel(DRAM + src + w * h + i, 0x80808080)
        job(qt, rec_a, idr, start=False)
        check('no start bit, no frame', qt.readw(mhe + 0x1E * 4) & 1, 0)
        job(qt, rec_a, idr, rec_on=False)
        check('frame done', qt.readw(mhe + 0x1E * 4) & 1, 1)
        check('no record while 0x67 bit 0 is off', qt.readl(DRAM + rec_a + 8),
              0)
        bits_i = job(qt, rec_a, idr)
        check('the record: the bit count',
              qt.readw(DRAM + rec_a + 8) | qt.readw(DRAM + rec_a + 10) << 16,
              bits_i)
        check('more bits than 16 can hold', bits_i > 0xFFFF, True)
        check('the record: done', qt.readw(DRAM + rec_a + 0x10) & 1, 1)
        check('the packer\'s bytes first, in 0x132B\'s buffer',
              qt.readl(DRAM + obuf + 4), 0x10AC0126)
        check('the slice data past them',
              qt.readl(DRAM + obuf + 9) != 0, True)
        check('0x48 is the QP', job(qt, rec_a, idr, qp=8) > bits_i * 5 / 4,
              True)
        bits_p = job(qt, rec_a, trail)
        check('a TRAIL NAL: P, skipped against its reference',
              bits_p < bits_i / 8, True)
        bits_other = job(qt, rec_b, trail)
        check('another stream has its own reference',
              bits_other > bits_i / 2, True)
        qt.writew(mhe + 0x1D * 4, 0xFF)
        qt.writew(mhe + 0x1C * 4, 0x0100)
        check('CMDQ\'s force raises frame done',
              qt.readw(mhe + 0x1E * 4) & 1, 1)
    finally:
        qt.close()


def test_i6_all_machines(qemu, tmp):
    print('every infinity6 family and msc316 machine starts')
    i6 = i6_image(tmp, 'i6all.bin')
    for machine in ('ssc325', 'ssc325de', 'ssc333', 'ssc335', 'ssc335de',
                    'ssc337', 'ssc337de', 'ssc338q', 'ssc339g', 'ssc30kd',
                    'ssc30kq',
                    'ssc377', 'ssc377d', 'ssc377de', 'ssc377qe', 'ssc378de',
                    'ssc378qe'):
        qt = QTest(qemu, machine + ',flash-file=' + i6, [])
        try:
            qt.step(1000000)
            check(machine + ': starts', qt.proc.poll() is None, True)
        finally:
            qt.close()


def test_ssc339g(qemu, tmp):
    print('SSC339G: IDs, pads, the IPU mailbox, DIVP, three scaler ports')
    path = i6_image(tmp, 'i6g.bin')
    uuid = 0x123456789ABC
    qt = QTest(qemu, 'ssc339g,uuid=0x%x,flash-file=%s' % (uuid, path), [])
    try:
        check('uuid: 48 bits at bank 0x1018 reg 0x54, low word first',
              [qt.readw(riu(0x1018, 0x54 + i)) for i in range(4)],
              [0x9ABC, 0x5678, 0x1234, 0])
        # a floating pad reads high: low is the reset button held
        for name, bank in (('PM', 0x003F), ('PADTOP', 0x103C)):
            pad = riu(bank, 4)
            qt.writew(pad, 0x0004)
            check(name + ' pad: an input reads high', qt.readw(pad) & 1, 1)
            qt.writew(pad, 0x0000)
            check(name + ' pad: driven low reads low', qt.readw(pad) & 1, 0)

        # the IPU's power switch, polled for ever for bit 2
        qt.writew(riu(0x101E, 0x6C), 0x0003)
        check('IPU: held off', qt.readw(riu(0x101E, 0x6C)) & 4, 0)
        qt.writew(riu(0x101E, 0x6C), 0x0000)
        check('IPU: on', qt.readw(riu(0x101E, 0x6C)) & 4, 4)
        ipu = 0x18000000
        check('IPU: silent before it runs', qt.readl(ipu + 0x410014), 0)
        qt.writel(ipu + 0x42004C, 1)
        qt.step(10 * 1000000)
        check('IPU: says it is up', qt.readl(ipu + 0x410014) & 1, 1)
        check('IPU: with an empty packet',
              [qt.readl(ipu + 0x410040 + 4 * i) for i in range(10)], [0] * 10)
        qt.writel(ipu + 0x410010, 1)
        check('IPU: doorbell clears', qt.readl(ipu + 0x410014), 0)
        for i, v in enumerate((0x0103, 4 << 16 | 7, 0x55)):
            qt.writel(ipu + 0x410018 + 4 * i, v)
        qt.writel(ipu + 0x410000, 1)
        qt.step(10 * 1000000)
        check('IPU: a request is answered', qt.readl(ipu + 0x410014) & 1, 1)
        check('IPU: with a status that is not success',
              qt.readl(ipu + 0x410048) != 0, True)
        qt.writel(ipu + 0x410010, 1)
        qt.writel(ipu + 0x621020, 2)
        check('IPU: stops', qt.readl(ipu + 0x621020) & 1, 1)

        # DIVP: NV12 64x32 to 32x16, addresses the CPU's in 16-byte units
        divp = riu(0x123B, 0)
        src, dst = DRAM + 0x1000000, DRAM + 0x1100000
        for y in range(32):
            for x in range(0, 64, 4):
                qt.writel(src + y * 64 + x, 0x01010101 * (0x20 + y))
        for i in range(0, 64 * 16, 4):
            qt.writel(src + 64 * 32 + i, 0x60906090)
        for i in range(0, 32 * 24, 4):
            qt.writel(dst + i, 0)

        def addr(reg, a):
            qt.writew(divp + reg * 4, (a >> 4) & 0xFFFF)
            qt.writew(divp + (reg + 1) * 4, a >> 20)
        addr(0x78, src)
        addr(0x7A, src + 64 * 32)
        addr(0x10, dst)
        addr(0x20, dst + 32 * 16)
        for reg, v in ((0x01, 3 << 4), (0x7D, 3 << 6), (0x27, 64), (0x37, 32),
                       (0x74, 64), (0x1F, 32), (0x2F, 16), (0x3F, 32),
                       (0x59, 1), (0x7C, 0x8000)):
            qt.writew(divp + reg * 4, v)
        check('DIVP: not done at once', qt.readw(divp + 0x0A * 4) & 1, 0)
        qt.step(100 * 1000000)
        check('DIVP: done', qt.readw(divp + 0x0A * 4) & 1, 1)
        rows = [qt.readl(dst + y * 32) & 0xFF for y in (0, 8, 15)]
        check('DIVP: every other row', [0x20 <= rows[0] <= 0x21,
              0x30 <= rows[1] <= 0x31, 0x3E <= rows[2] <= 0x3F], [True] * 3)
        check('DIVP: chroma', qt.readl(dst + 32 * 16), 0x60906090)
        check('DIVP: nothing past the picture', qt.readl(dst + 32 * 24 + 16),
              qt.readl(dst + 32 * 24 + 32))

        # RGB565, red and blue swapped on the way in or out
        def job(fmt, w, h, pitch, swap_in=0, swap_out=0):
            for reg, v in ((0x01, fmt << 4), (0x7D, fmt << 6), (0x27, w),
                           (0x37, h), (0x74, pitch), (0x1F, w), (0x2F, h),
                           (0x3F, pitch), (0x7E, swap_out << 13), (0x59, 1),
                           (0x7C, 0x8000 | swap_in << 1)):
                qt.writew(divp + reg * 4, v)
            qt.step(100 * 1000000)
        for i in range(0, 64, 4):
            qt.writel(src + i, 0xF800F800)
        for a, b, want in ((0, 0, 0xF800F800), (1, 0, 0x001F001F),
                           (0, 1, 0x001F001F), (1, 1, 0xF800F800)):
            job(1, 8, 2, 8, a, b)
            check('DIVP: RGB565, R/B swap in %d out %d' % (a, b),
                  qt.readl(dst), want)
        # an odd NV12 row moves one chroma byte more than its width
        for pitch, drawn in ((3, False), (4, True)):
            qt.writel(dst, 0xA5A5A5A5)
            job(3, 3, 2, pitch)
            check('DIVP: NV12 3 wide at pitch %d %s' % (
                  pitch, 'is drawn' if drawn else 'is refused'),
                  qt.readl(dst) != 0xA5A5A5A5, drawn)

        # ports 1 and 2 are drawn when armed (bit 6), at their own stride
        stride = riu(0x1215, 0)
        ports = ((1, 0x1213, 0x04, 0x50, 0x58, 0x62, 0x58, 0x1200000, 128),
                 (2, 0x1214, 0x01, 0x08, 0x10, 0x1A, 0x71, 0x1300000, 64))
        blank = 0xA5A5A5A5
        for n, bank, ctl, y, c, size, st, miu, w in ports:
            b = riu(bank, 0)
            h, pitch = 32, w + 32
            for reg, a in ((y, miu), (c, miu + pitch * h)):
                qt.writew(b + reg * 4, (a >> 3) & 0xFFFF)
                qt.writew(b + (reg + 1) * 4, a >> 19)
            qt.writew(b + size * 4, w)
            qt.writew(b + (size + 1) * 4, h)
            qt.writew(stride + st * 4, pitch)
            qt.writew(b + ctl * 4, 0x9880)
            for a in (0, w, pitch):
                qt.writel(DRAM + miu + a, blank)
        qt.writew(riu(0x1302, 0x28), 0)
        qt.writew(riu(0x1302, 0), 1)
        qt.step(200 * 1000000)
        for p in ports:
            check('port %d: not armed, not drawn' % p[0],
                  qt.readl(DRAM + p[7]), blank)
            qt.writew(riu(p[1], p[2]), 0x98C0)
        qt.step(200 * 1000000)
        for p in ports:
            miu, w = p[7], p[8]
            check('port %d: drawn once armed' % p[0],
                  [qt.readl(DRAM + miu) != blank,
                   qt.readl(DRAM + miu + w + 32) != blank], [True, True])
            check('port %d: the gap in the stride is left' % p[0],
                  qt.readl(DRAM + miu + w), blank)
    finally:
        qt.close()
    # a job in the command queue waits for the frame that ends it
    qt = QTest(qemu, 'ssc339g,flash-file=' + path, [])
    try:
        q, buf = riu(0x1123, 0), 0x1400000
        mark = riu(0x1212, 0x70)

        def put(i, lo, hi):
            qt.writel(DRAM + buf + 8 * i, lo)
            qt.writel(DRAM + buf + 8 * i + 4, hi)
        idx = (mark - 0x1F000000) >> 2
        ctl = (riu(0x1214, 0x01) - 0x1F000000) >> 2
        put(0, 0x0040 << 16, 0x10 << 24 | ctl)
        put(1, 0x1111 << 16, 0x10 << 24 | idx)
        put(2, 0xFFFB, 0x20 << 24)
        put(3, 0x2222 << 16, 0x10 << 24 | idx)
        for off, v in ((0x10, buf), (0x18, buf + 0x1000)):
            qt.writew(q + off, (v >> 4) & 0xFFFF)
            qt.writew(q + off + 4, v >> 20)
        qt.writew(q + 0x04, 1)

        def kick(n):
            end = buf + 8 * n
            qt.writew(q + 0x24, end >> 20)
            qt.writew(q + 0x20, (end >> 4) & 0xFFFF)
        # armed, and frames go by before the job gets to its wait
        kick(2)
        qt.writew(riu(0x1302, 0x28), 0)
        qt.writew(riu(0x1302, 0), 1)
        qt.step(200 * 1000000)
        qt.writew(riu(0x1302, 0), 0)
        qt.step(100 * 1000000)
        kick(4)
        check('CMDQ: stops at the wait, whatever frames went before',
              qt.readw(mark), 0x1111)
        qt.writew(riu(0x1302, 0), 1)
        qt.step(200 * 1000000)
        check('CMDQ: goes on at the frame', qt.readw(mark), 0x2222)
    finally:
        qt.close()


# CPU0 stores 0x5A000001 at 0x20100000 and wakes CPU1 through smpctrl
# (entry in regs 0x13/0x14, 0xBABE in 0x16); CPU1 stores 0x5A000002 next to it.
I6E_SMP_IPL = bytes.fromhex(
    '060000ea49504c5f000200000000000000000000000000000000000000000000'
    '68009fe568109fe5b015c0e12128a0e1bc24c0e15c309fe55c409fe5004083e5'
    '58209fe5b825c0e1feffffea0000000000000000000000000000000000000000'
    '0000000000000000000000000000000000000000000000000000000000000000'
    '10309fe518409fe5044083e5feffffea0040201f800000a0000010200100005a'
    'beba00000200005a')


def test_ssc30kq(qemu, tmp):
    print('SSC30KQ: one core with a GIC for two, straps, the IMX347')
    path = os.path.join(tmp, 'i6e-smp.bin')
    open(path, 'wb').write(I6E_SMP_IPL.ljust(0x1000000, b'\xFF'))
    for machine, cpu1 in (('ssc338q', 0x5A000002), ('ssc30kq', 0)):
        p = subprocess.Popen([qemu, '-M', machine + ',flash-file=' + path,
                              '-display', 'none', '-nodefaults',
                              '-monitor', 'stdio'], stdin=subprocess.PIPE,
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                             text=True)
        time.sleep(2)
        out, _ = p.communicate('xp /2xw 0x20100000\nquit\n', timeout=30)
        m = re.search(r'0000000020100000: (0x[0-9a-f]+) (0x[0-9a-f]+)', out)
        check('%s: CPU1 %s' % (machine, 'starts' if cpu1 else 'never starts'),
              m and [int(m.group(i), 16) for i in (1, 2)], [0x5A000001, cpu1])

    path = i6_image(tmp, 'i6kq.bin')
    qt = QTest(qemu, 'ssc30kq,sensor=imx347,flash-file=' + path, [])
    try:
        # zero, as a one-CPU GIC reads, and the kernel's IPI to itself is lost
        check('GIC: the distributor names its CPU (ITARGETSR0)',
              qt.readl(0x16001800), 0x01010101)
        check('chip revision 2 (bank 0x001E reg 0x67, high byte + 1)',
              (qt.readw(riu(0x001E, 0x67)) >> 8) + 1, 2)
        check('bond 0x11', qt.readw(riu(0x101E, 0x48)) & 0x3F, 0x11)

        i2c = 0x1F223200

        def start(*data):
            qt.writew(i2c + 0x00 * 4, 0)
            qt.writeb(i2c + 0x01 * 4, 1)
            for b in data:
                qt.writew(i2c + 0x02 * 4, b)

        def stop():
            qt.writeb(i2c + 0x01 * 4 + 1, 1)

        def sensor(reg, val=None):
            """one IMX347 register over MIIC1"""
            start(0x1A << 1, reg >> 8, reg & 0xFF)
            if val is not None:
                qt.writew(i2c + 0x02 * 4, val)
            else:
                start(0x1A << 1 | 1)
                qt.writew(i2c + 0x03 * 4, 0x0300)
                val = qt.readw(i2c + 0x03 * 4) & 0xFF
            stop()
            return val
        check('IMX347: what ipctool tells it from an IMX335 by',
              [sensor(r) for r in (0x3057, 0x3072, 0x3074)],
              [0x06, 0x14, 0x3C])

        st, base = riu(0x131B, 0), 0x1000000
        qt.writew(st + 0x02 * 4, 1)
        qt.writew(st + 0x08 * 4, (base >> 4) & 0xFFFF)
        qt.writew(st + 0x09 * 4, base >> 20)
        # the pipe runs for an armed scaler port: port 1, 128x32
        scl, buf, w, h = riu(0x1213, 0), 0x1200000, 128, 32
        for reg, v in ((0x50, buf), (0x58, buf + w * h)):
            qt.writew(scl + reg * 4, (v >> 3) & 0xFFFF)
            qt.writew(scl + (reg + 1) * 4, v >> 19)
        for reg, v in ((0x62, w), (0x63, h), (0x04, 0x98C0)):
            qt.writew(scl + reg * 4, v)
        qt.writew(riu(0x1215, 0x58), w)
        qt.writew(riu(0x1302, 0x28), 0)
        qt.writew(riu(0x1302, 0), 1)

        def expose(rows, gain):
            """as imx347_MIPI.ko writes them: VMAX, SHR0 = VMAX - rows, the
            gain in 0.3 dB steps"""
            for reg, v in ((0x3030, 1650), (0x3058, 1650 - rows)):
                for i in range(3):
                    sensor(reg + i, v >> 8 * i & 0xFF)
            sensor(0x30E8, gain)
            qt.step(200 * 1000000)
            d = [qt.readb(DRAM + base + 4 * i + 3) for i in range(32 * 32)]
            return sum(d) / len(d)
        low, rows, gained = expose(50, 0), expose(100, 0), expose(50, 20)
        for what, v in (('twice the rows', rows), ('6 dB of gain', gained)):
            check('IMX347: %s, twice the mean Y (%.1f, %.1f)' % (what, low, v),
                  low > 0 and 1.7 < v / low < 2.3, True)
    finally:
        qt.close()


class SimNet:
    """
    A small network as SigmaStar's compiler writes its graph (a "SIM2"
    FlatBuffer), and its results worked out here, so that the model is
    compared with the format's rules and not with itself.
    """

    U8, S16, S8, S32 = 3, 7, 9, 2
    CODES = {'add': 0, 'concat': 2, 'conv': 3, 'pool': 17, 'reshape': 32,
             'transpose': 39, 'resize': 97}

    def __init__(self):
        self.tensors, self.buffers, self.ops, self.val = [], [b''], [], {}
        self.rnd = random.Random(555)

    # FlatBuffers, parents before children: a table is {field: value}, a
    # value ('b'|'i'|'f', number), a list (of a scalar kind or of tables),
    # bytes or a table
    def write(self, out, v):
        def align(n, extra=0):
            while (len(out) + extra) % n:
                out.append(0)
        if isinstance(v, dict):
            n = max(v) + 1 if v else 0
            align(4)
            vt = len(out)
            out.extend(bytes(4 + 2 * n))
            align(4)
            at = len(out)
            out.extend(struct.pack('<i', at - vt))
            later = []
            for k, x in sorted(v.items()):
                struct.pack_into('<H', out, vt + 4 + 2 * k, len(out) - at)
                if isinstance(x, tuple):
                    out.extend(struct.pack('<Bxxx' if x[0] == 'b' else
                                           '<' + x[0], x[1]))
                else:
                    later.append((len(out), x))
                    out.extend(bytes(4))
            struct.pack_into('<HH', out, vt, 4 + 2 * n, len(out) - at)
        elif isinstance(v, bytes):
            align(32, 4)
            at = len(out)
            out.extend(struct.pack('<I', len(v)) + v)
            later = []
        else:
            align(4)
            at = len(out)
            out.extend(struct.pack('<I', len(v)))
            later = []
            for x in v:
                if isinstance(x, tuple):
                    out.extend(struct.pack('<' + x[0], x[1]))
                else:
                    later.append((len(out), x))
                    out.extend(bytes(4))
        for where, x in later:
            struct.pack_into('<I', out, where, self.write(out, x) - where)
        return at

    def tensor(self, shape, kind, scale=0.0, low=0.0, data=None, extra=None):
        t = {0: [('i', n) for n in shape], 1: ('b', kind),
             2: ('i', len(self.buffers) if data is not None else 0)}
        if scale:
            t[4] = {0: [('f', low)], 2: [('f', scale)]}
        t.update(extra or {})
        if data is not None:
            self.buffers.append(data)
        self.tensors.append((shape, kind, scale, low, t))
        return len(self.tensors) - 1

    def op(self, name, inputs, out, options=None):
        self.ops.append({0: ('i', list(self.CODES).index(name)),
                         1: [('i', n) for n in inputs], 2: [('i', out)],
                         4: options or {0: ('i', 0)}})

    def clamp(self, t, v):
        shape, kind, scale, low, _ = self.tensors[t]
        lo, hi = (0, 255) if kind == self.U8 else \
            (0 if low >= 0 else -32768, 32767)
        return max(lo, min(hi, v))

    @staticmethod
    def pad(b, n=32):
        return b + bytes(-len(b) % n)

    def pack(self, w, k, ci, group=0):
        """
        filters of k pixels of ci channels, as the unit loads them: a list
        of parts for each group
        """
        if group:
            return [self.pack(w[i:i + group], k, ci)[0]
                    for i in range(0, len(w), group)]
        if k == 1 and ci <= 32:         # one part: padded filters
            return [[self.pad(b''.join(self.pad(bytes(
                x & 255 for x in g[0]), 16) for g in w))]]
        parts = []
        width = 16 if k > 1 else 48 if ci == 60 else 32
        for c0 in range(0, ci, width):
            c1, b = min(ci, c0 + width), b''
            if k == 1 and width == 48:
                for f in range(0, len(w), 16):
                    for c in range(c0, c1, 16):
                        for g in w[f:f + 16]:
                            b += bytes(x & 255 for x in g[0][c:min(c + 16,
                                                                   c1)])
            elif k == 1:
                for g in w:
                    b += bytes(x & 255 for x in g[0][c0:c1])
            else:
                for f in range(0, len(w), 4):
                    for c in range(c0, c1, 8):
                        for g in w[f:f + 4]:
                            for px in g:
                                r = px[c:min(c + 8, c1)]
                                b += self.pad(bytes(x & 255 for x in r), 4)
                        if ci > 3:      # the first layer has no padding
                            b = self.pad(b)
            parts.append(self.pad(b))
        return [parts]

    @staticmethod
    def shifts(before, after):
        return bytes(before) + bytes(after)

    def conv(self, x, n, k, stride, kind, low, scale, group=0, marks=False,
             ranges=True, options=None):
        (_, h, w, ci), xs = self.tensors[x][0], self.tensors[x][2]
        top = k // 2
        oh, ow = [(d + 2 * top - k) // stride + 1 for d in (h, w)]
        o = self.tensor([1, oh, ow, n], kind, scale, low)
        r = self.rnd
        weights = [[[r.randint(-127, 127) for _ in range(ci)]
                    for _ in range(k * k)] for _ in range(n)]
        before = [r.randint(2, 5) for _ in range(n)]
        after = [r.randint(16, 18) for _ in range(n)]
        mult = [r.randint(9000, 32767) for _ in range(n)]
        bias = [r.randint(-900, 900) for _ in range(n)]
        groups, table, at = self.pack(weights, k * k, ci, group), [], 0
        for parts in groups:
            for p in parts:
                table.append({0: ('i', at), 1: ('i', len(p))})
                at += len(p)
            if marks:
                table.append({3: ('b', 1)})
        wt = self.tensor([n, k, k, ci], self.S8, 0.01, -1,
                         b''.join(p for g in groups for p in g))
        if ranges:
            flat = [[v for px in w for v in px] for w in weights]
            self.tensors[wt][4][4] = {
                0: [('f', min(w) * 0.01) for w in flat],
                1: [('f', max(w) * 0.01) for w in flat],
                2: [('f', 0.01)] * n}
        bt = self.tensor([n * 4], self.S16, 0, 0,
                         struct.pack('<%dh%dh' % (n, n), *bias, *mult) +
                         self.shifts(before, after) + bytes(2 * n))
        self.op('conv', [x, wt, bt], o,
                {1: ('i', stride), 2: ('i', stride), 6: ('i', top),
                 7: ('i', top), 8: ('i', top), 9: ('i', top), 40: table,
                 **(options or {})})
        v, out = self.val[x], []
        for y in range(oh):
            for z in range(ow):
                px = []
                for i in range(k):
                    for j in range(k):
                        a, b = y * stride - top + i, z * stride - top + j
                        at = (a * w + b) * ci
                        px.append(v[at:at + ci] if 0 <= a < h and
                                  0 <= b < w else [0] * ci)
                for f in range(n):
                    t = sum(p * q for a, b in zip(px, weights[f])
                            for p, q in zip(a, b))
                    t = ((t + (1 << before[f] - 1)) >> before[f]) + bias[f]
                    t = (t * mult[f] + (1 << after[f] - 1)) >> after[f]
                    out.append(self.clamp(o, t))
        self.val[o] = out
        return o

    def requant(self, o, terms):
        return self.clamp(o, math.floor(sum(
            v * (f32(self.tensors[t][2]) / f32(self.tensors[o][2]))
            for t, v in terms) + 0.5))

    def add(self, a, b, scale):
        o = self.tensor(self.tensors[a][0], self.S16, scale, -1)
        self.op('add', [a, b], o)
        self.val[o] = [self.requant(o, [(a, p), (b, q)])
                       for p, q in zip(self.val[a], self.val[b])]
        return o

    def concat(self, xs, scale):
        shape = self.tensors[xs[0]][0]
        n = [self.tensors[x][0][3] for x in xs]
        o = self.tensor(shape[:3] + [sum(n)], self.U8, scale)
        self.op('concat', xs, o)
        self.val[o] = [self.requant(o, [(x, v)])
                       for i in range(shape[1] * shape[2])
                       for x, c in zip(xs, n)
                       for v in self.val[x][i * c:i * c + c]]
        return o

    def pool(self, x, k):
        shape, kind, scale, low, _ = self.tensors[x]
        _, h, w, n = shape
        o = self.tensor(shape, kind, scale, low)
        self.op('pool', [x], o, {1: ('i', 1), 2: ('i', 1), 3: ('i', k),
                                 4: ('i', k)})
        v, e = self.val[x], k // 2
        self.val[o] = [max(v[(a * w + b) * n + c]
                           for a in range(max(0, y - e), min(h, y + e + 1))
                           for b in range(max(0, z - e), min(w, z + e + 1)))
                       for y in range(h) for z in range(w) for c in range(n)]
        return o

    def resize(self, x):
        (_, h, w, n), kind, scale, low, _ = self.tensors[x]
        o = self.tensor([1, 2 * h, 2 * w, n], kind, scale, low)
        self.op('resize', [x], o)
        v = self.val[x]
        self.val[o] = [v[(y // 2 * w + z // 2) * n + c]
                       for y in range(2 * h) for z in range(2 * w)
                       for c in range(n)]
        return o

    def split(self, x, n):
        """[1, h, w, 3 * n] to [1, 3, h, w, n], as a detector's outputs"""
        (_, h, w, _), kind, scale, low, _ = self.tensors[x]
        a = self.tensor([1, h, w, 3, n], kind, scale, low)
        self.op('reshape', [x], a)
        order = self.tensor([5], self.S32, 0, 0,
                            struct.pack('<5i', 0, 3, 1, 2, 4))
        o = self.tensor([1, 3, h, w, n], kind, scale, low)
        self.op('transpose', [a, order], o)
        v = self.val[x]
        self.val[a] = v
        self.val[o] = [v[((y * w + z) * 3 + k) * n + c] for k in range(3)
                       for y in range(h) for z in range(w) for c in range(n)]
        return o

    def input(self, h, w, nv12, pitch):
        x = self.tensor([1, h, w, 3], self.U8, 1 / 255, 0, None,
                        {8: ('b', 5), 11: ('b', 1)})
        v = []
        for y in range(h):
            for z in range(w):
                luma = nv12[y * pitch + z]
                u, c = [nv12[(h + y // 2) * pitch + (z & ~1) + i] - 128
                        for i in (0, 1)]
                v += [max(0, min(255, k)) for k in (
                    luma + (1613 * c + 512 >> 10),
                    luma - (192 * u + 479 * c + 512 >> 10),
                    luma + (1900 * u + 512 >> 10))]
        self.val[x] = v
        self.x = x
        return x

    def file(self, outputs, custom=b'Reshape_Alias'):
        out = bytearray(8)
        out[4:8] = b'SIM2'
        graph = {0: [t[4] for t in self.tensors], 1: [('i', self.x)],
                 2: [('i', o) for o in outputs], 3: self.ops}
        root = {0: ('i', 3), 1: [
            {1: custom if c == 32 else b'', 3: ('i', c)}
            for c in self.CODES.values()],
                2: [graph], 4: [{0: b} if b else {} for b in self.buffers]}
        struct.pack_into('<I', out, 0, self.write(out, root))
        return bytes(self.pad(bytes(out)))


def f32(v):
    return struct.unpack('<f', struct.pack('<f', v))[0]


def flex_map(values):
    """a FlexBuffer: a map of names to integers and floats"""
    names, out, at = sorted(values), b'', []
    for n in names:
        at.append(len(out))
        out += n.encode() + b'\0'
    out += bytes(-len(out) % 4) + struct.pack('<I', len(names))
    keys = len(out)
    for i, a in enumerate(at):
        out += struct.pack('<I', keys + 4 * i - a)
    out += struct.pack('<3I', len(out) - keys, 4, len(names))
    top = len(out)
    for n in names:
        v = values[n]
        out += struct.pack('<f' if isinstance(v, float) else '<i', v)
    out += bytes((3 if isinstance(values[n], float) else 1) << 2 | 2
                 for n in names)
    return out + bytes([len(out) - top, 9 << 2 | 2, 1])


class IfadoNet(SimNet):
    """The same as Ifado's compiler writes it, in its file"""

    F32 = 0
    CODES = {**SimNet.CODES, 'logistic': 14, 'mul': 18, 'sub': 41,
             'Reshape_Alias': 32, 'PostProcess_Unpack': 32,
             'TFLite_Detection_NMS': 32, 'Fix2Float': 32}
    GRAPH = 0x2000

    def __init__(self):
        super().__init__()
        self.buffers = [None]

    def tensor(self, shape, kind, scale=0.0, low=0.0, data=None, extra=None):
        extra = {k: v for k, v in (extra or {}).items() if k != 11}
        o = super().tensor(shape, kind, scale, low, data, extra)
        self.tensors[o][4].get(4, {}).pop(0, None)
        return o

    def op(self, name, inputs, outs, options=None, custom=None):
        outs = outs if isinstance(outs, list) else [outs]
        super().op(name, inputs, outs[0], options)
        self.ops[-1][2] = [('i', o) for o in outs]
        if custom:
            self.ops[-1][5] = flex_map(custom)

    @staticmethod
    def shifts(before, after):
        return bytes(b for pair in zip(before, after) for b in pair)

    def pack(self, w, k, ci, group=0):
        parts = []
        nf, nc = (2, 4) if self.small else (8, 8)
        for f0 in range(0, len(w), self.tf):
            for c0 in range(0, ci, self.tc):
                b, end = b'', min(ci, c0 + self.tc)
                for f in range(f0, min(len(w), f0 + self.tf), nf):
                    g = w[f:min(f + nf, f0 + self.tf)]
                    for c in range(c0, end, nc):
                        cut = slice(c, min(c + nc, end))
                        rows = [h[i][cut] for h in g for i in range(k)] \
                            if self.small else \
                            [h[i][cut] for i in range(k) for h in g]
                        for r in rows:
                            b += self.pad(bytes(x & 255 for x in r),
                                          nc if self.small else 1)
                        if self.small:
                            b = self.pad(b, 80)
                parts.append(b)
        return [parts]

    def tiled(self, x, n, k, stride, kind, scale, tf=16, tc=16, small=False,
              relu=True):
        self.tf, self.tc, self.small = tf, tc, small
        o = {}
        if tc != 16:
            o[10] = ('i', tc)
        if tf != 16:
            o[12] = ('i', tf)
        if relu:
            o[3] = ('i', 0x101)
        if stride == 2:
            o[7] = o[9] = ('i', 0)
        return self.conv(x, n, k, stride, kind, 0 if relu else -1, scale,
                         ranges=False, options=o)

    def constant(self, shape, scale, v):
        o = self.tensor(shape, self.S16, scale, -1,
                        struct.pack('<%dh' % len(v), *v))
        self.val[o] = v
        return o

    def binary(self, name, a, b, scale):
        sign = {'add': 1, 'sub': -1, 'mul': 0}[name]
        o = self.tensor(self.tensors[a][0], self.S16, scale, -1)
        self.op(name, [a, b], o, {1: ('i', 4)})
        ka, kb, ko = [f32(self.tensors[t][2]) for t in (a, b, o)]
        self.val[o] = [self.clamp(o, math.floor((
            p * (ka / ko) + sign * q * (kb / ko) if sign else
            p * q * (ka * kb / ko)) + 0.5))
            for p, q in zip(self.val[a], self.val[b])]
        return o

    def logistic(self, x, scale):
        o = self.tensor(self.tensors[x][0], self.S16, scale, -1)
        self.op('logistic', [x], o)
        k = f32(self.tensors[x][2])
        self.val[o] = [self.clamp(o, math.floor(
            1 / (1 + math.exp(-v * k)) / f32(scale) + 0.5))
            for v in self.val[x]]
        return o

    def join(self, xs, axis, scale, kind=SimNet.S16):
        shapes = [self.tensors[x][0] for x in xs]
        shape = list(shapes[0])
        shape[axis] = sum(s[axis] for s in shapes)
        o = self.tensor(shape, kind, scale, -1)
        self.op('concat', xs, o, {0: ('i', axis)})
        n = [math.prod(s[axis:]) for s in shapes]
        self.val[o] = [self.requant(o, [(x, v)])
                       for i in range(math.prod(shape[:axis]))
                       for x, c in zip(xs, n)
                       for v in self.val[x][i * c:i * c + c]]
        return o

    def flat(self, x, shape):
        o = self.tensor(shape, *self.tensors[x][1:3], -1)
        order = self.tensor([len(shape)], self.S32, 1, 0,
                            struct.pack('<%di' % len(shape), *shape))
        self.op('Reshape_Alias', [x, order], o)
        self.val[o] = self.val[x]
        return o

    def unpack(self, x, classes):
        (_, n, row), _, scale = self.tensors[x][:3]
        outs = [self.tensor([1, n], self.S16, s, -1)
                for s in [scale] * 6 + [1]]
        names = ('x', 'y', 'w', 'h', 'confidence', 'scores')
        o = {a + '_offset': i for i, a in enumerate(names)}
        o.update({a + '_lengh': 1 for a in names})
        self.op('PostProcess_Unpack', [x], outs, None,
                {**o, 'scores_lengh': classes, 'max_score': 1})
        rows = [self.val[x][i * row:(i + 1) * row] for i in range(n)]
        for i in range(5):
            self.val[outs[i]] = [r[i] for r in rows]
        self.val[outs[5]] = [max(r[5:]) for r in rows]
        self.val[outs[6]] = [r[5:].index(max(r[5:])) for r in rows]
        return outs

    def nms(self, xs, most, score, iou):
        """xs: x1, y1, x2, y2, confidence, score, class"""
        s = [f32(self.tensors[x][2]) for x in xs]
        shapes = (([1, most, 4], s[0]), ([1, most], 1),
                  ([1, most], self.tensors[xs[5]][2]), ([1], 1))
        outs = [self.tensor(a, self.S16, b, -1) for a, b in shapes]
        self.op('TFLite_Detection_NMS', xs, outs, None, {
            'input_coordinate_x1': 0, 'input_coordinate_y1': 1,
            'input_coordinate_x2': 2, 'input_coordinate_y2': 3,
            'input_confidence_idx': 4, 'input_score_idx': 5,
            'input_class_idx': 6, 'input_facecoordinate_idx': -1,
            'output_detection_boxes_idx': 0,
            'output_detection_classes_idx': 1,
            'output_detection_scores_idx': 2, 'output_num_detection_idx': 3,
            'output_detection_boxes_index_idx': -1, 'max_detections': most,
            'nms_score_threshold': score, 'nms_iou_threshold': iou,
            'clip': 1.0})
        v = [self.val[x] for x in xs]

        def area(b):
            return max(b[2] - b[0], 0) * max(b[3] - b[1], 0)

        def over(a, b):
            both = area([max(a[0], b[0]), max(a[1], b[1]),
                         min(a[2], b[2]), min(a[3], b[3])])
            total = area(a) + area(b) - both
            return both / total if total > 0 else 0
        good = [i for i in range(len(v[4])) if v[4][i] * s[4] >= f32(score)]
        kept = []
        for i in sorted(good, key=lambda i: (-v[4][i], i)):
            box = [v[k][i] * s[k] for k in range(4)]
            if len(kept) < most and \
                    all(over(b, box) <= f32(iou) for _, b in kept):
                kept.append((i, box))
        self.found = len(good), len(kept)
        ko = [f32(self.tensors[o][2]) for o in outs]
        self.val[outs[0]] = [
            self.clamp(outs[0], math.floor(min(max(b[k], 0), 1) / ko[0] +
                                           0.5))
            for _, b in kept for k in (1, 0, 3, 2)]
        self.val[outs[1]] = [v[6][i] for i, _ in kept]
        self.val[outs[2]] = [v[5][i] for i, _ in kept]
        self.val[outs[3]] = [len(kept)]
        for o, (shape, _) in zip(outs, shapes):
            self.val[o] += [0] * (math.prod(shape) - len(self.val[o]))
        return outs

    def float(self, x):
        shape, _, scale = self.tensors[x][:3]
        o = self.tensor(shape, self.F32)
        self.op('Fix2Float', [x], o)
        self.val[o] = [f32(v * f32(scale)) for v in self.val[x]]
        return o

    def file(self, outputs):
        def custom(name, c):
            return {1: name.encode(), 3: ('i', c)} if c == 32 else \
                {3: ('i', c)}
        graph = {0: [t[4] for t in self.tensors], 1: [('i', self.x)],
                 2: [('i', o) for o in outputs], 3: self.ops}
        root = {0: ('i', 3), 1: [custom(*c) for c in self.CODES.items()],
                2: [graph]}
        for _ in range(2):              # the constants' place by its length
            at = getattr(self, 'consts', 0)
            table, blob = [], b''
            for b in self.buffers:
                table.append({} if b is None else
                             {1: ('Q', at + len(blob)), 2: ('Q', len(b))})
                blob = self.pad(blob + (b or b''), 16)
            out = bytearray(8)
            out[4:8] = b'SIM2'
            struct.pack_into('<I', out, 0,
                             self.write(out, {**root, 4: table}))
            out = self.pad(bytes(out), 64)
            self.cmds = self.GRAPH + len(out)
            self.consts = self.cmds + 64
        head = bytearray(self.GRAPH)
        head[:4] = b'SGSI'
        struct.pack_into('<3I', head, 4, 1, 4, self.consts)
        struct.pack_into('<I', head, 0x10, len(blob))
        struct.pack_into('<I', head, 0x44, self.cmds)
        return bytes(head) + out + bytes(64) + blob


def ifado_detector(nv12, most):
    """a detector as YOLO's are built, on 16x16; its outputs"""
    n = IfadoNet()
    x = n.input(16, 16, nv12, 16)
    a = n.tiled(x, 20, 3, 2, n.U8, 0.02, small=True)    # 3 channels, tiles
    b = n.tiled(a, 20, 3, 1, n.U8, 0.02, tf=12, tc=8)   # of 16 and 4
    c = n.tiled(b, 20, 3, 1, n.S16, 0.001, tf=8, small=True)
    d = n.binary('add', c, n.tiled(b, 20, 1, 1, n.S16, 0.001, tc=32,
                                   relu=False), 0.002)
    rows, one = [], 1 / 16384
    for y, size in ((n.join([a, n.pool(b, 5)], 3, 0.03, n.U8), 8),
                    (n.tiled(b, 24, 3, 2, n.U8, 0.02, tf=6), 4)):
        reg = n.logistic(n.tiled(y, 4, 1, 1, n.S16, 0.0002, tf=2, tc=8,
                                 relu=False), one)
        cls = n.logistic(n.tiled(y, 6, 1, 1, n.S16, 0.0002, tf=6, tc=48,
                                 relu=False), one)
        sure = n.constant([1, size, size, 1], one, [16384] * size * size)
        rows.append(n.flat(n.join([reg, sure, cls], -1, one),
                           [1, size * size, 11]))
    u = n.unpack(n.join(rows, 1, one), 6)
    at = [(i, j, s) for s in (8, 4) for j in range(s) for i in range(s)]
    boxes = []
    for k, (side, how, sign) in enumerate(((0, 'sub', -1), (1, 'sub', -1),
                                           (0, 'add', 1), (1, 'add', 1))):
        p = n.constant([80], 0.001, [500 * p[side] + 250 for p in at])
        s = n.constant([80], 1 / 32768,
                       [sign * 65536 // p[2] for p in at])
        boxes.append(n.binary('mul', n.binary(how, u[k], p, 0.001), s,
                              1 / 16384))
    sure = n.binary('mul', u[4], u[5], 1 / 32000)
    found = n.nms(boxes + [sure, u[5], u[6]], most, 0.55, 0.3)
    return n, [n.float(o) for o in found] + [d]


def test_i6c_ipu_net(qemu, tmp):
    print('infinity6c IPU: a job runs the graph in front of its commands')
    rnd = random.Random(1)
    # 12 pixels a line, 16 bytes apart
    nv12 = bytes(rnd.randrange(256) for _ in range(12 * 16 * 3 // 2))
    n = SimNet()
    x = n.input(12, 12, nv12, 16)
    # 3x3: a part of 3 channels; parts of 16 and 4 in one group, a ReLU; in
    # groups of 16 filters and 4
    a = n.conv(x, 20, 3, 2, n.U8, 0, 0.02)
    b = n.conv(a, 20, 3, 1, n.S16, 0, 0.001, marks=True)
    c = n.conv(a, 20, 3, 1, n.S16, -6, 0.001, group=16)
    d = n.add(b, c, 0.002)
    e = n.concat([a, n.pool(a, 5), n.pool(a, 3)], 0.03)     # 60 channels
    # 1x1: parts of 48 and 12 channels in groups of 16 filters; one part of
    # 20 and one of 12; parts of 32 and 12
    f = n.conv(e, 20, 1, 1, n.U8, 0, 0.02, group=16, marks=True)
    f = n.conv(n.conv(f, 12, 1, 1, n.U8, 0, 0.02), 24, 1, 1, n.U8,
               0, 0.02)
    g = n.concat([f, a], 0.02)                      # 44 channels
    h = n.conv(n.resize(g), 21, 1, 1, n.S16, -20, 0.001)
    outs = [n.split(h, 7), d]
    net = n.file(outs)
    check('the test\'s ReLU has something to cut', (
        0 in n.val[b], min(n.val[c]) < 0), (True, True))

    ipu, mem = 0x19000000, DRAM + 0x1000000
    model, pic, out = mem, mem + 0x100000, [mem + 0x200000, mem + 0x300000]
    size = [len(n.val[o]) for o in outs]
    want = [struct.pack('<%dh' % len(n.val[o]), *n.val[o]) for o in outs]
    path = i6_image(tmp, 'i6cnet.bin')
    qt = QTest(qemu, 'ssc378de,flash-file=%s' % path, [])

    def slot(addr):
        return (addr - DRAM) >> 4

    def fire(graph, length=None):
        qt.write(model, graph)
        for o, k in zip(out, size):
            qt.write(o, b'\xa5' * (2 * k + 2))
        qt.writel(ipu + 0x70, 0xFFFFFFFE)
        qt.writel(ipu + 0x74, 1)
        for i, v in ((0, model), (4, pic), (5, out[0]), (6, out[1])):
            qt.writel(ipu + 0x10600 + 4 * i, slot(v))
        qt.writel(ipu + 0x0C, slot(model + (length or len(graph))))
        qt.writel(ipu + 0x10, 4)
        qt.writel(ipu + 0x24, 1)

    def ends(wait=False):
        qt.step(6 * 1000000)
        for _ in range(500 if wait else 0):
            if qt.readl(ipu + 0x6C) & 1:
                return True
            time.sleep(0.01)
        # a second of the guest's time after it was fired, whatever the host
        qt.step(1000 * 1000000)
        return bool(qt.readl(ipu + 0x6C) & 1)

    def outputs():
        return [bytes.fromhex(qt.cmd('read 0x%x %d' % (o, 2 * k + 2))
                              .split()[1][2:]) for o, k in zip(out, size)]

    left = [b'\xa5' * (2 * k + 2) for k in size]
    try:
        qt.write(pic, nv12)
        for run in ('a job', 'a second job, the network kept'):
            fire(net)
            check('%s ends' % run, ends(run == 'a job'), True)
            got = outputs()
            for i, name in enumerate(('int16, split in three',
                                      'the sum of two')):
                check('%s: output %d, %s, is right' % (run, i, name),
                      got[i][:-2] == want[i], True)
            check('%s: nothing past the outputs' % run,
                  [g[-2:] for g in got], [b'\xa5\xa5'] * 2)

        # what it cannot run ends too, and writes nothing
        root = struct.unpack_from('<I', net)[0]
        bad = {
            'another file': net[:4] + b'TFL3' + net[8:],
            'an offset past the end':
                struct.pack('<I', 0x7FFFFFF0) + net[4:],
            'a table of nonsense':
                net[:root] + b'\xff' * 64 + net[root + 64:],
            'half of the file': net[:len(net) // 2 & ~31],
            'another custom operator': n.file(outs, b'Reshape_Other'),
        }

        def other(change):
            """a file with the network's tables changed, then restored"""
            saved = [(t[4], dict(t[4])) for t in n.tensors]
            change()
            f = n.file(outs)
            for t, was in saved:
                t.clear()
                t.update(was)
            return f

        def batch_of_two():
            for t in (b, c, d):
                n.tensors[t][4][0] = [('i', 2)] + n.tensors[t][4][0][1:]

        def scaled_pool():
            pool = next(o for o in n.ops if o[0][1] == 3)
            n.tensors[pool[2][0][1]][4][4] = {0: [('f', 0)], 2: [('f', 0.5)]}
        bad['two pictures at once'] = other(batch_of_two)
        bad['a pool that scales'] = other(scaled_pool)
        # 32 filters of 64 channels in four parts of 512 bytes: two groups of
        # 16 filters, or one with parts of 16 channels
        twins = {}
        for told in ('marks', 'ranges', 'nothing'):
            m = SimNet()
            t = m.input(12, 12, nv12, 16)
            t = m.conv(t, 64, 3, 2, m.U8, 0, 0.02)
            o = m.conv(t, 32, 1, 1, m.S16, -6, 0.001, group=16,
                       marks=told == 'marks', ranges=told == 'ranges')
            twins[told] = m.file([o, o]), m.val[o]
        bad['weights in one of two orders'] = twins.pop('nothing')[0]
        m = SimNet()
        o = m.conv(m.input(12, 12, nv12, 16), 16, 3, 1, m.S16, -6, 0.001)
        wt = m.tensors[m.ops[0][1][1][1]][4]
        wt[4][1] = [('f', 0.5)] * 16
        bad['weights that are not in the ranges'] = m.file([o, o])
        for name, graph in bad.items():
            fire(graph)
            check('%s: the job ends' % name, ends(), True)
            check('%s: the outputs are left' % name, outputs() == left, True)
        for told, (graph, val) in twins.items():
            fire(graph)
            k = 2 * len(val)
            check('two orders, but the file has %s: runs' % told, (
                ends(), bytes.fromhex(qt.cmd('read 0x%x %d' % (out[0], k))
                                      .split()[1][2:]) ==
                struct.pack('<%dh' % (k // 2), *val)), (True, True))
        fire(net, 0x4000000)
        check('commands far off: the job ends', ends(), True)
        check('commands far off: the outputs are left', outputs() == left,
              True)

        # every byte of the tables damaged in turn must not hurt QEMU
        for _ in range(150):
            graph = bytearray(net)
            for _ in range(3):
                graph[rnd.randrange(len(graph))] = rnd.randrange(256)
            fire(bytes(graph))
            if not ends():
                break
        check('damaged networks: every job ends', qt.readl(ipu + 0x6C) & 1, 1)

        # fired and ended over and over: each job is stopped, none piles up
        for _ in range(200):
            fire(net)
            qt.writel(ipu + 0xD0, 1)
        threads = os.listdir('/proc/%d/task' % qt.proc.pid) \
            if os.path.isdir('/proc/%d/task' % qt.proc.pid) else []
        check('200 jobs ended at once: no threads left', len(threads) < 20,
              True)
        fire(net)
        time.sleep(0.2)
        check('the network done before the job\'s time is over: nothing '
              'written yet', outputs() == left, True)
        qt.writel(ipu + 0xD0, 1)
        qt.step(6 * 1000000)
        time.sleep(0.2)
        qt.step(1000000)
        check('a job ended by software: not reported done',
              qt.readl(ipu + 0x6C) & 1, 0)
        check('and its outputs are left', outputs() == left, True)
        fire(net)
        check('the next one runs', (ends(), outputs()[1][:-2] == want[1]),
              (True, True))
    finally:
        qt.close()


class I6eNet(SimNet):
    """
    The same as infinity6e's compiler writes it, a "TFL3" graph 0x2000 bytes
    into its file: zero points, one pair of shifts a convolution, weights in
    nested cuts, upsampling by a tile
    """

    CODES = {'add': 0, 'concat': 2, 'conv': 3, 'pool': 17, 'reshape': 32,
             'transpose': 39, 'tile': 69, 'leaky': 98, 'logistic': 14}

    def tensor(self, shape, kind, scale=0.0, low=0.0, data=None, extra=None,
               zero=0):
        # recorded ranges are no ReLU here: low is only passed on
        t = super().tensor(shape, kind, scale, low, data, extra)
        table = self.tensors[t][4]
        table[3] = b'tensor %d' % t
        if scale:
            table[4][3] = [('q', zero)]
        return t

    def zero(self, t):
        q = self.tensors[t][4].get(4)
        return q[3][0][1] if q else 0

    def clamp(self, t, v):
        lo, hi = (0, 255) if self.tensors[t][1] == self.U8 else \
            (-32768, 32767)
        return max(lo, min(hi, v))

    def requant(self, o, terms):
        return self.clamp(o, math.floor(sum(
            (v - self.zero(t)) *
            (f32(self.tensors[t][2]) / f32(self.tensors[o][2]))
            for t, v in terms) + self.zero(o) + 0.5))

    def conv(self, x, n, k, stride, cuts=None):
        """@cuts: options 13 and 11, 12 and 10; filters by channels"""
        (_, h, w, ci), zero = self.tensors[x][0], self.zero(x)
        top, r = k // 2, self.rnd
        oh, ow = [(d + 2 * top - k) // stride + 1 for d in (h, w)]
        o = self.tensor([1, oh, ow, n], self.S16, 0.001, -20)
        weights = [[[r.randint(-127, 127) for _ in range(ci)]
                    for _ in range(k * k)] for _ in range(n)]
        before, after = r.randint(2, 4), r.randint(15, 16)
        mult = [r.randint(9000, 32767) for _ in range(n)]
        bias = [r.randint(-900, 900) for _ in range(n)]
        cuts = cuts or {}
        steps = [(cuts.get(13, n), cuts.get(11, ci)),
                 (cuts.get(12, 16), cuts.get(10, 16)), (16, 16)]

        def pack(f0, f1, c0, c1, level):
            if level == 3:
                return b''.join(self.pad(b''.join(
                    bytes(v & 255 for v in weights[f][j][c0:c1])
                    for f in range(f0, f1))) for j in range(k * k))
            df, dc = steps[level]
            return b''.join(
                pack(f, min(f + df, f1), c, min(c + dc, c1), level + 1)
                for f in range(f0, f1, df) for c in range(c0, c1, dc))
        wt = self.tensor([n, k, k, ci], self.S8, 0.01, -1,
                         pack(0, n, 0, ci, 0))
        flat = [[v for px in f for v in px] for f in weights]
        self.tensors[wt][4][4] = {
            0: [('f', min(f) * 0.01) for f in flat],
            1: [('f', max(f) * 0.01) for f in flat],
            2: [('f', 0.01)] * n, 3: [('q', 0)] * n}
        rows = n + -n % 8
        bt = self.tensor([2, rows], self.S16, 0, 0, struct.pack(
            '<%dh' % (2 * rows), *bias, *[0] * (rows - n), *mult,
            *[0] * (rows - n)))
        self.op('conv', [x, wt, bt], o,
                {1: ('i', stride), 2: ('i', stride), 6: ('i', top),
                 7: ('i', top), 8: ('i', top), 9: ('i', top),
                 35: ('i', before), 37: ('i', after),
                 **{i: ('i', c) for i, c in cuts.items()}})
        v, out = self.val[x], []
        for y in range(oh):
            for z in range(ow):
                px = []
                for i in range(k):
                    for j in range(k):
                        a, b = y * stride - top + i, z * stride - top + j
                        at = (a * w + b) * ci
                        px += v[at:at + ci] if 0 <= a < h and 0 <= b < w \
                            else [zero] * ci
                for f in range(n):
                    t = sum(p * q for p, q in zip(px, flat[f]))
                    t = ((t + (1 << before - 1)) >> before) + bias[f]
                    out.append(self.clamp(o, (t * mult[f] +
                                              (1 << after - 1)) >> after))
        self.val[o] = out
        return o

    def leaky(self, x, kind, scale, zero=0):
        o = self.tensor(self.tensors[x][0], kind, scale, -1, zero=zero)
        self.op('leaky', [x], o, {0: ('f', 0.1)})
        k = f32(self.tensors[x][2]) / f32(scale)
        self.val[o] = [self.clamp(o, math.floor(
            v * (k * f32(0.1) if v < 0 else k) + zero + 0.5))
            for v in self.val[x]]
        return o

    def sigmoid(self, x, scale, zero):
        o = self.tensor(self.tensors[x][0], self.U8, scale, -1, zero=zero)
        self.op('logistic', [x], o)
        k = f32(self.tensors[x][2])
        self.val[o] = [self.clamp(o, math.floor(
            1 / (1 + math.exp(-(v - self.zero(x)) * k)) / f32(scale) + zero +
            0.5)) for v in self.val[x]]
        return o

    def add(self, a, b, scale, zero):
        o = self.tensor(self.tensors[a][0], self.U8, scale, -1, zero=zero)
        self.op('add', [a, b], o)
        self.val[o] = [self.requant(o, [(a, p), (b, q)])
                       for p, q in zip(self.val[a], self.val[b])]
        return o

    def pool(self, x, k):
        o = super().pool(x, k)
        self.tensors[o][4][4][3] = [('q', self.zero(x))]
        return o

    def upsample(self, x):
        """[1, h, w, n] to [1, h, 2 * w, 2 * n], in fact [1, 2h, 2w, n]"""
        (_, h, w, n), kind, scale, low, _ = self.tensors[x]
        times = self.tensor([4], self.S32, 0, 0,
                            struct.pack('<4i', 1, 1, 2, 2))
        o = self.tensor([1, h, 2 * w, 2 * n], kind, scale, low,
                        zero=self.zero(x))
        self.op('tile', [x, times], o)
        v = self.val[x]
        self.val[o] = [v[(y // 2 * w + z // 2) * n + c]
                       for y in range(2 * h) for z in range(2 * w)
                       for c in range(n)]
        return o

    def concat(self, xs, shape, scale, zero):
        pixels = shape[0] * shape[1] * shape[2]
        n = [len(self.val[x]) // pixels for x in xs]
        o = self.tensor(shape[:3] + [sum(n)], self.U8, scale, zero=zero)
        self.op('concat', xs, o, {0: ('i', 3)})
        self.val[o] = [self.requant(o, [(x, v)]) for i in range(pixels)
                       for x, c in zip(xs, n)
                       for v in self.val[x][i * c:i * c + c]]
        return o

    def picture(self, h, w, bgra):
        x = self.tensor([1, h, w, 3], self.U8, 1 / 255)
        self.val[x] = [bgra[i + c] for i in range(0, len(bgra), 4)
                       for c in (2, 1, 0)]
        self.x = x
        return x

    def file(self, outputs, custom=b'Reshape_Alias', magic=b'TFL3'):
        graph = {0: [t[4] for t in self.tensors], 1: [('i', self.x)],
                 2: [('i', o) for o in outputs], 3: self.ops}
        root = {0: ('i', 3), 1: [
            {0: ('b', c), 1: custom if c == 32 else b''}
            for c in self.CODES.values()],
                2: [graph], 4: [{0: b} if b else {} for b in self.buffers]}
        out = bytearray(8)
        out[4:8] = magic
        struct.pack_into('<I', out, 0, self.write(out, root))
        return b'SGSI'.ljust(0x2000, b'\0') + bytes(out)


class M6Net(I6eNet):
    """
    The same from Mercury6's older compiler: shifts a filter, a ReLU in the
    convolution, rows of 3 and 12 channels padded, one 3x3 layout without
    cuts, a scale for a whole tensor, a real upsampling
    """

    CODES = {**I6eNet.CODES, 'resize': 97, 'mul': 18}

    def conv(self, x, n, k, stride, relu=True, whole=False, mid=None):
        (_, h, w, ci), r = self.tensors[x][0], self.rnd
        top = k // 2
        oh, ow = [(d + 2 * top - k) // stride + 1 for d in (h, w)]
        o = self.tensor([1, oh, ow, n], self.S16, 0.001, 0)
        weights = [[[r.randint(-126, 126) for _ in range(ci)]
                    for _ in range(k * k)] for _ in range(n)]
        # a filter in each row of 16 whose ends tell its place
        for f in weights:
            f[0][0], f[-1][-1] = r.randint(-126, -90), r.randint(90, 126)
        before = [r.randint(2, 4) for _ in range(n)]
        after = [r.randint(15, 17) for _ in range(n)]
        mult = [r.randint(9000, 32767) for _ in range(n)]
        bias = [r.randint(-900, 900) for _ in range(n)]
        step, data = mid or 16, b''
        if whole:
            data = b''.join(bytes(v & 255 for v in px)
                            for f in weights for px in f)
        for f in range(0, 0 if whole else n, 16):
            for c0 in range(0, ci, step):
                for c in range(c0, min(ci, c0 + step), 16):
                    nc = min(16, c0 + step - c, ci - c)
                    wide = {3: 4, 12: 16}.get(nc, nc)
                    for j in range(k * k):
                        data += self.pad(b''.join(
                            bytes(v & 255 for v in g[j][c:c + nc]).ljust(
                                wide, b'\0') for g in weights[f:f + 16]))
        wt = self.tensor([n, k, k, ci], self.S8, 0.01, -1, data)
        flat = [[v for px in f for v in px] for f in weights]
        self.tensors[wt][4][4] = {
            0: [('f', min(f) * 0.01) for f in flat],
            1: [('f', max(f) * 0.01) for f in flat],
            2: [('f', 0.01)] * n, 3: [('q', 0)] * n}
        bt = self.tensor([4, n], self.S16, 0, 0, b''.join(
            self.pad(v, 16) for v in (
                struct.pack('<%dh' % n, *bias),
                struct.pack('<%dh' % n, *mult), bytes(before),
                bytes(after))))
        self.op('conv', [x, wt, bt], o,
                {1: ('i', stride), 2: ('i', stride), 3: ('b', int(relu)),
                 6: ('i', top), 7: ('i', top), 8: ('i', top), 9: ('i', top),
                 **({10: ('i', mid)} if mid else {})})
        v, out = self.val[x], []
        for y in range(oh):
            for z in range(ow):
                px = []
                for i in range(k):
                    for j in range(k):
                        a, b = y * stride - top + i, z * stride - top + j
                        at = (a * w + b) * ci
                        px += v[at:at + ci] if 0 <= a < h and 0 <= b < w \
                            else [0] * ci
                for f in range(n):
                    t = sum(p * q for p, q in zip(px, flat[f]))
                    t = ((t + (1 << before[f] - 1)) >> before[f]) + bias[f]
                    t = (t * mult[f] + (1 << after[f] - 1)) >> after[f]
                    out.append(self.clamp(o, max(t, 0) if relu else t))
        self.val[o] = out
        return o

    def resize(self, x):
        (_, h, w, n), kind, scale, low, _ = self.tensors[x]
        size = self.tensor([2], self.S32, 0, 0,
                           struct.pack('<2i', 2 * h, 2 * w))
        o = self.tensor([1, 2 * h, 2 * w, n], kind, scale, low)
        self.op('resize', [x, size], o)
        v = self.val[x]
        self.val[o] = [v[(y // 2 * w + z // 2) * n + c]
                       for y in range(2 * h) for z in range(2 * w)
                       for c in range(n)]
        return o

    def scaled(self, x, factor, scale):
        """to U8, by a constant for all elements"""
        c = self.tensor([1], self.S16, 0.0001, -1, struct.pack(
            '<h', factor).ljust(64, b'\0'))
        o = self.tensor(self.tensors[x][0], self.U8, scale)
        self.op('mul', [x, c], o)
        k = f32(self.tensors[x][2]) * f32(0.0001) / f32(scale)
        self.val[o] = [self.clamp(o, math.floor(v * factor * k + 0.5))
                       for v in self.val[x]]
        return o


def m6_net(bgra):
    n = M6Net()
    x = n.picture(12, 12, bgra)
    a = n.conv(x, 16, 3, 2)                 # rows of 3 channels
    b = n.conv(n.scaled(a, 9000, 0.05), 12, 3, 1, whole=True)
    c = n.conv(n.scaled(b, 11000, 0.05), 24, 1, 2)      # and of 12
    d = n.conv(n.scaled(c, 10000, 0.05), 40, 1, 1, mid=16)
    e = n.scaled(n.resize(d), 9000, 0.05)
    return n, [n.split(n.conv(e, 33, 1, 1, relu=False, mid=32), 11),
               n.conv(e, 8, 1, 1)]


def i6e_net(bgra):
    n = I6eNet()
    x = n.picture(12, 12, bgra)
    a = n.leaky(n.conv(x, 20, 3, 2), n.U8, 0.02, 7)             # 6x6
    b = n.leaky(n.conv(a, 40, 3, 2, {12: 24, 10: 8}), n.U8, 0.03, 90)
    b = n.concat([b, n.pool(b, 3), n.pool(b, 5)], [1, 3, 3], 0.04, 80)
    # 120 channels, 40 filters: every cut in use
    b = n.conv(b, 40, 1, 1, {13: 24, 11: 80, 12: 16, 10: 48})
    b = n.leaky(b, n.U8, 0.05, 100)
    c = n.concat([n.upsample(b), a], [1, 6, 6], 0.05, 60)
    d = n.leaky(n.conv(c, 20, 1, 1), n.S16, 0.002)
    e = n.add(a, d, 0.05, 110)
    f = n.conv(e, 33, 1, 1, {12: 32})       # 20 channels: 16, then 4
    g = n.sigmoid(e, 1 / 200, 30)
    return n, [n.split(f, 11), n.conv(g, 8, 1, 1)]


def test_i6e_ipu_net(qemu, tmp):
    print('infinity6e IPU: a network is run by requests to its firmware')
    rnd = random.Random(3)
    size = 12 * 12 * 4
    pics = [bytes(rnd.randrange(256) for _ in range(size)) for _ in range(2)]
    n, outs = i6e_net(pics[0])
    net, second = n.file(outs), i6e_net(pics[1])
    ipu, mem = 0x18000000, DRAM + 0x1000000
    digits = b'0123456789abcdef0123456789abcdef'
    fw, model, desc, pic, block, ver = (
        mem + i * 0x100000 for i in (0, 1, 2, 3, 4, 5))
    out = [mem + 0x600000, mem + 0x700000]

    def rows(net, o):
        """an output as the unit writes it, rows a multiple of eight long"""
        k, v = net.tensors[o][0][-1], net.val[o]
        return b''.join(struct.pack('<%dh' % k, *v[i:i + k]).ljust(
            2 * (k + -k % 8), b'\0') for i in range(0, len(v), k))
    want = [[rows(m, o) for o in p] for m, p in ((n, outs), second)]
    check('the test\'s two pictures differ in what they give',
          want[0][0] != want[1][0], True)
    path = i6_image(tmp, 'i6enet.bin')
    mon = os.path.join(tmp, 'i6enet.mon')
    qt = QTest(qemu, 'ssc30kq,flash-file=%s' % path,
               ['-monitor', 'unix:%s,server=on,wait=off' % mon])

    def monitor(cmd):
        with socket.socket(socket.AF_UNIX) as s:
            s.settimeout(20)
            s.connect(mon)
            got = b''
            for line in (b'', cmd.encode() + b'\n'):
                s.sendall(line)
                while not got.endswith(b'(qemu) '):
                    got += s.recv(4096)
                got = got[:-1]

    def read(addr, k):
        return bytes.fromhex(qt.cmd('read 0x%x %d' % (addr, k))
                             .split()[1][2:])

    def start(first=0xA0000000 | (fw - DRAM), last=0xFFF):
        qt.writel(ipu + 0x621020, 2)
        qt.writel(ipu + 0x410010, 1)
        for i, v in enumerate((first, first + last, 0)):
            qt.writel(ipu + 0x624114 + 4 * i, v)
        qt.writel(ipu + 0x42004C, 1)
        qt.step(2 * 1000000)
        qt.writel(ipu + 0x410010, 1)

    def send(cmd, *arg, channel=0):
        for i, v in enumerate((0x100 | channel, 4 * len(arg) << 16 | 0xB00 |
                               cmd) + arg):
            qt.writel(ipu + 0x410018 + 4 * i, v)
        qt.writel(ipu + 0x410000, 1)

    def reply(wait=0):
        """the status, None without an answer"""
        qt.step(1000000 if not wait else 40 * 1000000)
        if wait:
            # a second of the guest's time later, whatever the host does
            qt.step(1000 * 1000000)
        if not qt.readl(ipu + 0x410014) & 1:
            return None
        qt.writel(ipu + 0x410010, 1)
        return qt.readl(ipu + 0x410048)

    def ask(cmd, *arg, **kw):
        send(cmd, *arg, **kw)
        return reply()

    def create(data, channel=0):
        qt.write(model, data)
        return ask(0, 0, model - DRAM, desc - DRAM, 0, 0, channel=channel)

    def run_send(channel=0, inputs=1, outputs=2, at=None):
        b = bytearray(b'\xee' * 1984)
        struct.pack_into('<Q', b, 0, channel)
        struct.pack_into('<IIQQ', b, 8, inputs, 0,
                         (pic if at is None else at) - DRAM, 0)
        struct.pack_into('<IIQQQQ', b, 992, outputs, 0, out[0] - DRAM, 0,
                         out[1] - DRAM, 0)
        qt.write(block, bytes(b))
        for o, w in zip(out, want[0]):
            qt.write(o, b'\xa5' * (len(w) + 2))
        send(2, block - DRAM, channel=channel)

    def run(**kw):
        run_send(**kw)
        return reply(wait=1)

    def outputs():
        return [read(o, len(w) + 2) for o, w in zip(out, want[0])]

    def right(k):
        return outputs() == [w + b'\xa5\xa5' for w in want[k]]
    try:
        qt.write(fw, b'%s\n\0version=1\0' + digits + b'\0')
        qt.write(pic, pics[0])
        # without its firmware's digits nothing is done
        start(last=0x10)
        check('firmware not known: refused', (ask(7), ask(6, ver - DRAM, 128),
                                              create(net)), (1, 1, 1))
        start()
        check('the first request', ask(7), 0)
        check('the version', (ask(6, ver - DRAM, 128), read(ver, 43)),
              (0, digits + b'-version=1\0'))
        check('a buffer it does not fit in: refused',
              ask(6, ver - DRAM, 42), 1)
        # the digits are aligned, so the version has one to four zeros after it
        # (three is the MC-D80's)
        for v in (b'version=22', b'version=333', b'version=4444',
                  b'version=Q_0.1.0_verified_21110517'):
            pad = 4 - len(v) % 4
            qt.write(fw, b'%s\n\0\0\0\0\0' + v + b'\0' * pad + digits + b'\0')
            check('the version, %d zeros before the digits' % pad,
                  (ask(6, ver - DRAM, 128), read(ver, 34 + len(v))),
                  (0, digits + b'-' + v + b'\0'))
        qt.write(fw, b'%s\n\0version=1\0' + digits + b'\0')
        check('parameters', ask(4, 0x10, 2, 0x10, 0, 0, 0, 0, 0xFFC), 0)
        check('a channel that is not there: refused', run(), 1)
        check('a network is taken', create(net), 0)

        def bits(v):
            return struct.unpack('<I', struct.pack('<f', v))[0]

        def described(at):
            v = struct.unpack('<6IqI', read(desc + at, 36))
            nd = v[0]
            return (v, struct.unpack('<%dI' % nd, read(desc + at + 32,
                                                       4 * nd)),
                    read(desc + at + 64, 16).split(b'\0')[0])
        check('it has 1 input, 2 outputs',
              (qt.readl(desc), qt.readl(desc + 4)), (1, 2))
        check('its input', described(8),
              ((4, 3, 432, 0, 0, bits(1 / 255), 0, 1), (1, 12, 12, 3),
               b'tensor 0'))
        # 11 elements a row padded to 16, room for floats
        check('its first output', described(8 + 61 * 320),
              ((5, 32, 2 * 3 * 36 * 32, 2, 1, bits(0.001), 0, 1),
               (1, 3, 6, 6, 11), b'tensor %d' % outs[0]))
        check('its second', described(8 + 62 * 320)[0][:5],
              (4, 16, 2 * 36 * 16, 2, 1))
        for k, what in ((0, 'a run'), (0, 'the same picture again'),
                        (1, 'another picture')):
            qt.write(pic, pics[k])
            check('%s: ends' % what, run(), 0)
            check('%s: the outputs are right' % what, right(k), True)
        check('two inputs: refused', run(inputs=2), 1)
        check('three outputs: refused', run(outputs=3), 1)
        # mi_sys hands out buffers in the MIU MMU's region: 128 KiB pages,
        # here MIU 0x30000000, its pages 0 and 1 mapped the wrong way round
        mmu, big = riu(0x1013, 0), 0x20000
        qt.writew(mmu + 0x50 * 4, 6 << 8 | 1)
        for page, to in ((0, 0x91), (1, 0x90)):
            qt.writew(mmu + 0x52 * 4, to)
            qt.writew(mmu + 0x51 * 4, 0x8000 | page)
            qt.writew(mmu + 0x5B * 4, 1)
        mapped, half = 0x30000000, big - size // 2
        for i, v in enumerate((pics[0][:size // 2], pics[0][size // 2:])):
            qt.write(DRAM + (0x91 - i) * big + (0 if i else half), v)
        check('a picture across two mapped pages', (
            run(at=DRAM + mapped + half), right(0)), (0, True))
        check('a picture in a page that is not mapped: refused',
              run(at=DRAM + mapped + 2 * big), 1)
        check('the version, to a mapped page', (
            ask(6, mapped + 0x100, 128), read(DRAM + 0x91 * big + 0x100, 43)),
              (0, digits + b'-version=1\0'))
        qt.write(DRAM + 0x90 * big, net)
        check('a network whose mapping ends soon after it is taken',
              ask(0, 0, mapped + big, desc - DRAM, 0, 0, channel=5), 0)
        short = mapped + 2 * big - len(net)
        qt.write(DRAM + 0x91 * big - len(net), net)
        check('a file that ends where its mapping does', (short % 0x1000 > 0,
              ask(0, 0, short, desc - DRAM, 0, 0, channel=5)), (True, 0))

        # one channel's request while another's network runs
        def answer():
            """who is answered: channel, command and status"""
            for _ in range(1200):
                if qt.readl(ipu + 0x410014) & 1:
                    v = [qt.readl(ipu + 0x410040 + 4 * i) for i in range(3)]
                    return v[0] & 0xFF, v[1] & 0xFF, v[2]
                qt.step(1000000)
        qt.write(pic, pics[1])
        run_send()
        qt.step(1000000)
        send(6, ver - DRAM, 128, channel=5)
        send(9, channel=7)
        check('two requests during a run are taken',
              qt.readl(ipu + 0x410008) & 1, 0)
        got = []
        for _ in range(3):
            got.append(answer())
            qt.step(1000000)
            # the reply stays until the CPU has cleared the doorbell
            check('its reply stays', answer(), got[-1])
            qt.writel(ipu + 0x410010, 1)
        check('all three are answered, in turn', got,
              [(0, 2, 0), (5, 6, 0), (7, 9, 1)])
        check('and the run\'s outputs are right', right(1), True)
        check('nothing more comes', reply() is None, True)

        # a machine that stops, as before its state is saved
        qt.write(pic, pics[0])
        run_send()
        qt.step(1000000)
        check('a run has not ended yet', qt.readl(ipu + 0x410014) & 1, 0)
        monitor('stop')
        check('a stopped machine has its outputs and the reply',
              (qt.readl(ipu + 0x410014) & 1, qt.readl(ipu + 0x410048),
               right(0)), (1, 0, True))
        monitor('cont')
        qt.writel(ipu + 0x410010, 1)
        qt.write(pic, pics[1])
        check('and goes on', (run(), right(1)), (0, True))

        check('another channel: refused', run(channel=3), 1)
        check('and takes the network too', create(net, channel=3), 0)
        check('the first one ends', ask(1), 0)
        check('and is gone', run(), 1)
        qt.write(pic, pics[0])
        check('the other one runs', (run(channel=3), right(0)), (0, True))
        check('no such channel: refused', create(net, channel=200), 1)
        check('no such request: refused', ask(9), 1)

        # what it cannot run is refused when the channel is made
        root = 0x2000 + struct.unpack_from('<I', net, 0x2000)[0]
        bad = {
            'another file': n.file(outs, magic=b'SIM2'),
            'an offset past the end': net[:0x2000] +
                struct.pack('<I', 0x7FFFFFF0) + net[0x2004:],
            'a table of nonsense':
                net[:root] + b'\xff' * 64 + net[root + 64:],
            'another custom operator': n.file(outs, b'Reshape_Other'),
        }
        m, mo = i6e_net(pics[0])
        m.tensors[m.ops[0][1][1][1]][4][4][1] = [('f', 0.5)] * 20
        bad['weights that are not in the ranges'] = m.file(mo)
        m, mo = i6e_net(pics[0])
        q = m.tensors[m.ops[0][1][1][1]][4][4]
        q[0], q[1] = ([('f', s * 127 * q[2][0][1])] * 20 for s in (-1, 1))
        bad['no filter with a range to check'] = m.file(mo)
        m, mo = i6e_net(pics[0])
        m.tensors[mo[0]][4][4][3] = [('q', 1)]
        bad['an int16 with a zero point'] = m.file(mo)
        for name, field in (('conv', 3), ('pool', 5), ('concat', 1)):
            m, mo = i6e_net(pics[0])
            code = list(m.CODES).index(name)
            next(o for o in m.ops if o[0][1] == code)[4][field] = (
                'b', 2 if name == 'conv' else 1)    # a conv may have a ReLU
            bad['a %s with an activation' % name] = m.file(mo)
        for name, data in bad.items():
            check('%s: refused' % name, create(data), 1)
            check('%s: no channel' % name, run(), 1)
        for _ in range(150):
            data = bytearray(net)
            for _ in range(3):
                data[rnd.randrange(0x2000, len(data))] = rnd.randrange(256)
            ok = create(bytes(data))
            if ok is None or (ok == 0 and run() is None):
                break
        check('damaged networks: every request is answered', ok is not None,
              True)

        # stopped while it runs: nothing is written, no thread is left
        for i in range(50):
            start()
            create(net)
            qt.write(pic, pics[i & 1])
            run_send()
            qt.step(1000000)
        qt.writel(ipu + 0x621020, 2)
        qt.step(1100 * 1000000)
        check('stopped: no answer', qt.readl(ipu + 0x410014) & 1, 0)
        check('stopped: the outputs are left',
              outputs() == [b'\xa5' * (len(w) + 2) for w in want[0]], True)
        task = '/proc/%d/task' % qt.proc.pid
        check('stopped 50 times: no threads left', not os.path.isdir(task) or
              len(os.listdir(task)) < 20, True)
        start()
        check('its channels are gone', run(), 1)
        check('and it starts again', (create(net), run()), (0, 0))
    finally:
        qt.close()


def test_m6_ipu_net(qemu, tmp):
    print('mercury6 IPU: its registers, older interface and network format')
    rnd = random.Random(6)
    pic = bytes(rnd.randrange(256) for _ in range(12 * 12 * 4))
    n, outs = m6_net(pic)
    # one filter's recorded range may be wider than its weights
    q = n.tensors[n.ops[0][1][1][1]][4][4]
    q[0][3], q[1][3] = ('f', -1.27), ('f', 1.27)
    flat = [v for o in outs for v in n.val[o]]
    check('the test\'s network has an answer', len(set(flat)) > 200, True)
    ipu, mem = 0x18000000, DRAM + 0x1000000
    fw, model, desc, at, block, ver, out0, out1 = (
        mem + i * 0x100000 for i in range(8))

    def asked(digits, entry, window):
        """describes the network and runs it, with this interface"""
        qt = QTest(qemu, 'ssc359g', [])

        def ask(cmd, *arg, ms=1):
            for i, v in enumerate((0x100, 4 * len(arg) << 16 | 0xB00 | cmd) +
                                  arg):
                qt.writel(ipu + 0x410018 + 4 * i, v)
            qt.writel(ipu + 0x410000, 1)
            qt.step(ms * 1000000)
            if not qt.readl(ipu + 0x410014) & 1:
                return -1
            qt.writel(ipu + 0x410010, 1)
            return qt.readl(ipu + 0x410048)

        def read(addr, k):
            return bytes.fromhex(qt.cmd('read 0x%x %d' % (addr, k))
                                 .split()[1][2:])
        try:
            qt.write(fw, b'\0version=0\0' + digits + b'\0')
            qt.write(model, n.file(outs))
            qt.write(at, pic)
            for i, v in enumerate((0x20000000, 0x20000FFF, fw - DRAM)):
                qt.writel(ipu + window + 4 * i, v)
            qt.writel(ipu + 0x42004C, 1)
            qt.step(2000000)
            qt.writel(ipu + 0x410010, 1)
            if ask(6, ver - DRAM, 128) or \
                    ask(0, 0, model - DRAM, desc - DRAM, 0, 0):
                return None
            names = [read(desc + 8 + i * entry + 64, 12).split(b'\0')[0]
                     for i in (0, 61, 62)]
            b = bytearray(1984)
            struct.pack_into('<II', b, 8, 1, 0)
            struct.pack_into('<Q', b, 16, at - DRAM)
            struct.pack_into('<II4Q', b, 992, 2, 0, out0 - DRAM, 0,
                             out1 - DRAM, 0)
            qt.write(block, bytes(b))
            if ask(2, block - DRAM, ms=40) == -1:
                qt.step(1000000000)
                qt.writel(ipu + 0x410010, 1)
            got = []
            for o, to in zip(outs, (out0, out1)):
                k, v = n.tensors[o][0][-1], n.val[o]
                want = b''.join(struct.pack('<%dh' % k, *v[i:i + k]).ljust(
                    2 * (k + -k % 8), b'\0') for i in range(0, len(v), k))
                got.append(read(to, len(want)) == want)
            return names, got
        finally:
            qt.close()
    names = [b'tensor %d' % t for t in (n.x, *outs)]
    old = b'579e2d5fa321b41c4f00ea5d76ec9fc8'
    check('the older interface: 328 bytes a tensor, the outputs right',
          asked(old, 328, 0x614114) == (names, [True, True]), True)
    other = b'0123456789abcdef' * 2
    check('another interface, named as infinity6e does: 320 bytes',
          asked(other, 320, 0x624114) == (names, [True, True]), True)
    check('another of Mercury6\'s: the network refused',
          asked(other, 320, 0x614114) is None, True)


def test_ifado_ipu_net(qemu, tmp):
    print('Ifado IPU: a job runs the graph in the file its table points into')
    rnd = random.Random(2)
    nv12 = bytes(rnd.randrange(256) for _ in range(16 * 16 * 3 // 2))
    n, outs = ifado_detector(nv12, 50)
    few, few_outs = ifado_detector(nv12, 3)
    check('the test\'s NMS has something to drop and to keep',
          3 < n.found[1] < n.found[0] and few.found[1] == 3 and
          len(set(n.val[outs[1]])) > 2 and n.found[1] < 50, True)

    def packed(n, outs):
        return [struct.pack('<%d%s' % (len(n.val[o]),
                                       'f' if n.tensors[o][1] == n.F32 else
                                       'h'), *n.val[o]) for o in outs]

    want, net = packed(n, outs), n.file(outs)
    few_want, few_net = packed(few, few_outs), few.file(few_outs)
    mem = DRAM + 0x1000000
    model, pic = mem, mem + 0x100000
    out = [mem + 0x200000 + 0x10000 * i for i in range(5)]
    path = i6_image(tmp, 'ifadonet.bin')
    names = ('boxes', 'classes', 'scores', 'count', 'the sum, int16')

    for machine in ('ssc373', 'ssc375'):
        qt = QTest(qemu, '%s,flash-file=%s' % (machine, path), [])

        def reg(a):
            qt.writew(riu(0x1530, 0x2D), 0x8000 + (a >> 9))
            return 0x1F366000 + (a & 0x1FF)

        def fire(file, cmds, consts):
            qt.write(model, file)
            for o, w in zip(out, want):
                qt.write(o, b'\xa5' * (len(w) + 4))
            qt.writel(reg(0x70), 0xFFFFFFFE)
            qt.writel(reg(0x74), 1)
            for i, v in [(0, model + consts), (4, pic)] + \
                    [(5 + i, o) for i, o in enumerate(out)]:
                qt.writel(reg(0x10080 + 4 * i), (v - DRAM) >> 4)
            qt.writel(reg(0x0C), (model + cmds - DRAM) >> 4)
            qt.writel(reg(0x10), 4)
            qt.writel(reg(0x24), 1)

        def ends(wait=True):
            qt.step(6 * 1000000)
            for _ in range(500 if wait else 0):
                if qt.readl(reg(0x6C)) & 1:
                    return True
                time.sleep(0.01)
            # a second of the guest's time after it was fired
            qt.step(1000 * 1000000)
            return bool(qt.readl(reg(0x6C)) & 1)

        def outputs(want):
            return [bytes.fromhex(qt.cmd('read 0x%x %d' % (o, len(w) + 4))
                                  .split()[1][2:])
                    for o, w in zip(out, want)]

        left = [b'\xa5' * (len(w) + 4) for w in want]
        try:
            qt.write(pic, nv12)
            for run, f, w, i in (
                    ('a detector', net, want, n),
                    ('one that keeps three', few_net, few_want, few),
                    ('the first again', net, want, n)):
                fire(f, i.cmds, i.consts)
                check('%s: %s: the job ends' % (machine, run),
                      ends(i is n), True)
                got = outputs(w)
                for k, name in enumerate(names):
                    check('%s: %s: %s' % (machine, run, name),
                          got[k][:-4] == w[k], True)
                check('%s: %s: nothing past the outputs' % (machine, run),
                      [g[-4:] for g in got], [b'\xa5' * 4] * 5)
            if machine == 'ssc375':
                continue

            root = n.GRAPH + struct.unpack_from('<I', net, n.GRAPH)[0]
            bad = {
                'no header': bytes(4) + net[4:],
                'a header of another file': net[:12] + b'\1' + net[13:],
                'constants of 4 GiB': net[:16] + b'\xff' * 4 + net[20:],
                'another graph': net[:n.GRAPH + 4] + b'TFL3' +
                                 net[n.GRAPH + 8:],
                'an offset past the end': net[:n.GRAPH] +
                    struct.pack('<I', 0x7FFFFFF0) + net[n.GRAPH + 4:],
                'a table of nonsense': net[:root] + b'\xff' * 64 +
                                       net[root + 64:],
                'a custom operator of another name':
                    net.replace(b'Fix2Float', b'Fix2Fixed'),
                'an option of another name':
                    net.replace(b'max_detections', b'max_detectionz'),
                'constants cut short': net[:16] + struct.pack('<I', 64) +
                                       net[20:],
            }
            far = 0xFFFFFFF0        # far + bytes is the file's length again
            bad['constants 4 GiB away'] = net[:12] + struct.pack(
                '<2I', far, len(net) + 16) + net[20:]
            for name, f in bad.items():
                fire(f, n.cmds, far if 'away' in name else n.consts)
                check('%s: the job ends' % name, ends(), True)
                check('%s: the outputs are left' % name,
                      outputs(want) == left, True)

            for _ in range(150):
                f = bytearray(net)
                for _ in range(3):
                    f[rnd.randrange(n.GRAPH, n.cmds)] = rnd.randrange(256)
                fire(bytes(f), n.cmds, n.consts)
                if not ends():
                    break
            check('damaged networks: every job ends',
                  qt.readl(reg(0x6C)) & 1, 1)

            fire(net, n.cmds, n.consts)
            time.sleep(0.2)
            check('the network done before the job\'s time is over: nothing '
                  'written yet', outputs(want) == left, True)
            qt.writel(reg(0xD0), 1)
            qt.step(6 * 1000000)
            time.sleep(0.2)
            qt.step(1000000)
            check('a job ended by software: not reported done',
                  qt.readl(reg(0x6C)) & 1, 0)
            check('and its outputs are left', outputs(want) == left, True)
            fire(net, n.cmds, n.consts)
            check('the next one runs',
                  (ends(), outputs(want)[0][:-4] == want[0]), (True, True))
        finally:
            qt.close()


def test_ssc378de(qemu, tmp):
    print('SSC378DE: die ID, pads, IPU, the MMU window and the SC850SL')
    path = i6_image(tmp, 'i6c378.bin')
    uuid = 0x0123456789ABCDEF
    qt = QTest(qemu, 'ssc378de,sensor=sc850sl,uuid=0x%x,flash-file=%s' %
               (uuid, path), [])
    try:
        # msys_read_uuid: phys 0x1F203FF0..0x1F203FFC, low word first
        check('die ID, bank 0x101F regs 0x7C-0x7F',
              sum(qt.readw(riu(0x101F, 0x7C + i)) << 16 * i
                  for i in range(4)), uuid)

        # the kernel's gpio table: every pad in bank 0x103E, PM ones too
        button = riu(0x103E, 0x1F)
        qt.writew(button, 4)
        check('PAD_PM_GPIO4, the reset button, reads released',
              qt.readw(button) & 1, 1)
        for level in (0, 1):
            qt.writew(button, level << 1)
            check('a pad driven %d reads it' % level,
                  qt.readw(button) & 1, level)

        # Hal_Ipu_Trigger, then Hal_Ipu_GetIpuDoneIrqStat and its clear
        ipu = 0x19000000
        qt.writel(ipu + 0x70, 0xFFFFFFFE)
        qt.writel(ipu + 0x0C, 0x20000000)
        qt.writel(ipu + 0x10, 4)
        check('IPU: idle', qt.readl(ipu + 0x6C) & 1, 0)
        qt.writel(ipu + 0x24, 1)
        qt.step(20 * 1000000)
        check('IPU: a fired job is done', qt.readl(ipu + 0x6C) & 1, 1)
        qt.writel(ipu + 0x74, 1)
        check('IPU: and acknowledged', qt.readl(ipu + 0x6C) & 1, 0)

        # the CPU's window on the MMU: 32 KiB pages, region 8 (MIU
        # 0x40000000, CPU 0x60000000), as mi_sys sets it
        mmu = riu(0x1659, 0)

        def entry(n, page):
            qt.writew(mmu + 0x03 * 4, page)
            qt.writew(mmu + 0x02 * 4, 0x8000 | n)
            qt.writew(mmu + 0x0A * 4, 3)
        cpu, first, second = 0x60000000 + 5 * 0x8000 + 0x10, 0x200, 0x300
        qt.writel(cpu, 0x11111111)
        check('MMU off: nothing in the window', qt.readl(cpu), 0)
        qt.writew(mmu + 0x05 * 4, 8)
        qt.writew(mmu + 0x06 * 4, 0)
        qt.writew(mmu, 1)
        entry(5, first)
        qt.writel(cpu, 0x22222222)
        check('MMU: a write lands in the entry\'s page',
              qt.readl(DRAM + first * 0x8000 + 0x10), 0x22222222)
        entry(5, second)
        qt.writel(cpu, 0x33333333)
        check('MMU: remapped, in the new page',
              [qt.readl(DRAM + p * 0x8000 + 0x10) for p in (first, second)],
              [0x22222222, 0x33333333])
        check('MMU: a page with no entry reads 0',
              qt.readl(cpu + 0x8000), 0)
        qt.writel(0x68000010, 0x44444444)
        check('MMU: nothing past the region', qt.readl(0x68000010), 0)

        i2c = 0x1F222A00

        def start(*data):
            qt.writew(i2c, 0)
            qt.writeb(i2c + 0x01 * 4, 1)
            for b in data:
                qt.writew(i2c + 0x02 * 4, b)

        def sensor(reg, val=None):
            """one SC850SL register over MIIC1"""
            start(0x30 << 1, reg >> 8, reg & 0xFF)
            if val is not None:
                qt.writew(i2c + 0x02 * 4, val)
            else:
                start(0x30 << 1 | 1)
                qt.writew(i2c + 0x03 * 4, 0x0300)
                val = qt.readw(i2c + 0x03 * 4) & 0xFF
            qt.writeb(i2c + 0x01 * 4 + 1, 1)
            return val
        check('SC850SL: chip ID', sensor(0x3107) << 8 | sensor(0x3108),
              0x9D1E)
        check('SC850SL: a 2250-row frame',
              sensor(0x320E) << 8 | sensor(0x320F), 2250)

        scl, buf, w, h = riu(0x1253, 0), 0x600000, 640, 360
        qt.writew(riu(0x1302, 0x28), 0)
        qt.writew(riu(0x1302, 0), 1)

        def mean(rows, coarse, fine):
            """the mean Y of a frame at @rows of exposure, the gain as
            pCus_SetAEGain writes it"""
            for reg, v in ((0x3E00, rows >> 12), (0x3E01, rows >> 4 & 0xFF),
                           (0x3E02, rows << 4 & 0xF0), (0x3E08, coarse),
                           (0x3E09, fine), (0x3E06, 0), (0x3E07, 0x80)):
                sensor(reg, v)
            qt.step(200 * 1000000)
            for reg, v in ((0x02, w // 16), (0x03, h), (0x05, w),
                           (0x06, buf >> 4 & 0xFFFF), (0x07, buf >> 20)):
                qt.writew(scl + reg * 4, v)
            qt.writew(scl, 0x11)
            r = qt.cmd('read 0x%x 0x%x' % (DRAM + buf, w * h))
            y = bytes.fromhex(r.split()[1][2:])
            return sum(y) / len(y)
        dark = mean(100, 0x03, 0x40)
        for what, args in (('rows', (400, 0x03, 0x40)),
                           ('coarse gain', (100, 0x07, 0x40)),
                           ('fine gain', (100, 0x03, 0x7F)),
                           ('the HCG', (100, 0x23, 0x40))):
            v = mean(*args)
            check('SC850SL: more %s, a brighter picture (%.1f, %.1f)' %
                  (what, dark, v), v > dark + 1, True)
    finally:
        qt.close()


def test_i6e_two_sensors(qemu, tmp):
    print('infinity6e with two sensors: raw frames to memory, ISP, LDC and '
          'scaler from memory')
    path = i6_image(tmp, 'i6e2s.bin')
    for args, why in (('ssc335,sensor=gc2053,sensor2=gc2053', 'another die'),
                      ('ssc30kq,sensor=none,sensor2=gc2053', 'no first one')):
        r = subprocess.run([qemu, '-M', args + ',flash-file=' + path,
                            '-display', 'none', '-nodefaults'],
                           capture_output=True, text=True, timeout=30)
        check('sensor2= refused: %s' % why,
              (r.returncode, 'sensor2=' in r.stderr), (1, True))

    def vif_frames(qt, chan, bank=0x1304):
        """a VIF channel's frame starts in a second"""
        v, got = riu(bank, chan * 0x40), 0
        qt.writew(v + 0x0B * 4, 0xFFFE)
        qt.writew(v, 0x8000)
        for _ in range(200):
            qt.writew(v + 0x0D * 4, 0xFF)
            qt.step(5 * 1000000)
            got += qt.readw(v + 0x0E * 4) & 1
        return got
    # the first sensor left to the machine: an IMX415, with its own timing
    qt = QTest(qemu, 'ssc30kq,sensor2=gc2053,flash-file=' + path, [])
    try:
        check('sensor2= next to the default sensor: that one at 30 fps',
              29 <= vif_frames(qt, 0) <= 31, True)
    finally:
        qt.close()
    for args, chans in (('ssc335', 1), ('ssc30kq', 2)):
        qt = QTest(qemu, args + ',flash-file=' + path, [])
        try:
            check('%s: VIF channels with a frame clock' % args,
                  sum(vif_frames(qt, n) > 0 for n in (0, 1)), chans)
        finally:
            qt.close()

    qt = QTest(qemu, 'ssc30kq,sensor=gc2053,sensor2=gc2053,flash-file=' + path,
               [])
    try:
        def group_write(i2c, pairs, group):
            """register/value pairs in one DMA, as N_Write_Register sends"""
            buf = 0x300000
            data = bytes(b for p in pairs for b in p)
            b64write(qt, DRAM + buf, data)
            for reg, v in ((0x00, 0x6A), (0x20, 4), (0x21, buf & 0xFFFF),
                           (0x22, buf >> 16), (0x23, 0), (0x29, 0),
                           (0x2A, len(data)), (0x2B, 0), (0x2E, 0x37),
                           (0x32, group), (0x33, 1 if group else 0),
                           (0x2F, 1)):
                qt.writew(i2c + reg * 4, v)
            done = qt.readw(i2c + 0x24 * 4) & 1
            qt.writew(i2c + 0x24 * 4, 1)
            qt.writew(i2c + 0x33 * 4, 0)
            return done

        def sensor(i2c, reg):
            qt.writew(i2c, 0)
            for data in ((0x37 << 1, reg), (0x37 << 1 | 1,)):
                qt.writeb(i2c + 0x01 * 4, 1)
                for b in data:
                    qt.writew(i2c + 0x02 * 4, b)
            qt.writew(i2c + 0x03 * 4, 0x0300)
            v = qt.readw(i2c + 0x03 * 4) & 0xFF
            qt.writeb(i2c + 0x01 * 4 + 1, 1)
            return v
        buses = {'first': 0x1F223200, 'second': 0x1F223000}
        for name, i2c in buses.items():
            check('%s sensor: a GC2053' % name,
                  [sensor(i2c, r) for r in (0xF0, 0xF1)], [0x20, 0x53])
        for name, i2c in buses.items():
            check('%s sensor: a grouped DMA write' % name,
                  group_write(i2c, ((0xFE, 0), (0x41, 0x08), (0x42, 0xCA)), 2),
                  1)
            check('%s sensor: each pair its own message' % name,
                  [sensor(i2c, r) for r in (0x41, 0x42)], [0x08, 0xCA])
        # not grouped, one message: the bytes after the first run on from it
        group_write(buses['first'], ((0x03, 0x01), (0x55, 0x66)), 0)
        check('an ungrouped write is one message',
              [sensor(buses['first'], r) for r in (0x03, 0x04)], [0x01, 0x55])

        vif = [riu(0x1304, 0), riu(0x1304, 0x40)]
        top, store = riu(0x1302, 0), riu(0x1308, 0)
        st4 = top + 0x3B * 4                    # group 4's status
        frame = 1000000000 * 2250 // 33750      # VTS 0x8CA at 33750 rows/s
        for v in vif:
            qt.writew(v + 0x0B * 4, 0xFFDE)
            qt.writew(v, 0x8000)                # HalVif_SensorChannelEnable
        qt.step(2 * frame + frame // 2)         # between two frames

        def frames(v, n):
            """frame starts in n steps of an eighth of a frame"""
            got = 0
            for _ in range(n):
                qt.writew(v + 0x0D * 4, 0xFF)
                qt.step(frame // 8)
                got += qt.readw(v + 0x0E * 4) & 1
            return got
        for n, v in enumerate(vif):
            check('VIF channel %d: frames of VTS rows (15 fps)' % n,
                  frames(v, 32), 4)

        qt.writew(top + 0x3A * 4, 0xFFFF)
        qt.step(2 * frame)
        check('nothing stored, no interrupt', qt.readw(st4) & 0x1B, 0)
        for n, bits in ((1, 0x18), (0, 0x03)):
            qt.writew(store + n * 0x20 * 4, 1)
            qt.step(2 * frame + frame // 4)
            check('channel %d stored: its frame and sensor bits' % n,
                  qt.readw(st4) & 0x1B, bits)
            qt.writew(store + n * 0x20 * 4, 0)
            qt.step(2 * frame)
            qt.writew(top + 0x3A * 4, 0xFFFF)

        # the ISP from memory
        for n in (0, 1):
            qt.writew(store + n * 0x20 * 4, 1)
        qt.step(2 * frame)
        qt.writew(top, 1)
        for g in (0, 1):
            qt.writew(top + (0x28 + 4 * g) * 4, 0)
            qt.writew(top + (0x2A + 4 * g) * 4, 0xFFFF)
        qt.step(3 * frame)
        check('ISP: no frames of its own while they go to memory',
              [qt.readw(top + (0x2B + 4 * g) * 4) for g in (0, 1)], [0, 0])
        trig = top + 0x57 * 4
        qt.writew(top + 0x56 * 4, 0xFFFF)
        check('ISP: idle before a fetch', qt.readw(trig), 0x8000)
        qt.writew(riu(0x130A, 0x10), 1)
        qt.writew(top + 0x56 * 4, 0xFFFF)
        check('fetch: the trigger clears itself, a frame starts, not idle',
              (qt.readw(riu(0x130A, 0x10)) & 1,
               qt.readw(top + 0x2B * 4) != 0, qt.readw(top + 0x2F * 4),
               qt.readw(trig)), (0, True, 0, 0))
        qt.step(20 * 1000000)
        check('fetch: the frame ends', (qt.readw(top + 0x2F * 4) != 0,
                                        qt.readw(trig)), (True, 0x8002))

        # LDC, Mercury6's block at another address
        ldc0, ldc1 = riu(0x143C, 0), riu(0x143D, 0)
        a = m6_ldc_block(qt, 24, 14, 32, 16, 0x00500000, (0, 0), ldc0, ldc1)
        check('LDC: done where its jobs poll, the kick cleared',
              (qt.readw(ldc1 + 0x2F * 4) & 1, qt.readw(ldc1 + 0x01 * 4) & 1),
              (1, 0))
        check('LDC: a picture', len(set(a)) > 4, True)

        # the scaler from memory: 32x8, one port cropped, one off
        iw, ih, src, dst = 32, 8, 0x00100000, 0x00200000
        ramp = bytes((y * 32 + x) & 0xFF for y in range(ih) for x in range(iw))
        b64write(qt, DRAM + src, ramp)
        b64write(qt, DRAM + src + 0x10000, bytes(range(iw * ih // 2)))
        b64write(qt, DRAM + dst, bytes([0xEE]) * 0x100)
        b64write(qt, DRAM + dst + 0x20000, bytes([0xEE]) * 0x100)

        def plane(bank, reg, a):
            qt.writew(riu(bank, reg), a >> 3 & 0xFFFF)
            qt.writew(riu(bank, reg + 1), a >> 19)
        plane(0x122F, 0x20, src)
        plane(0x122F, 0x28, src + 0x10000)
        for bank, y, c, out in ((0x1213, 0x08, 0x10, dst),
                                (0x1213, 0x50, 0x58, dst + 0x20000)):
            plane(bank, y, out)
            plane(bank, c, out + 0x10000)
        for bank, reg, v in ((0x122F, 0x32, iw), (0x122F, 0x33, ih),
                             (0x1215, 0x55, iw), (0x1215, 0x54, 8),
                             (0x1215, 0x58, iw), (0x1213, 0x1A, 8),
                             (0x1213, 0x1B, 2), (0x1213, 0x62, iw),
                             (0x1213, 0x63, ih), (0x1219, 0x00, 1),
                             (0x1219, 0x03, 8), (0x1219, 0x04, 16),
                             (0x1219, 0x05, 2), (0x1219, 0x06, 4),
                             (0x1213, 0x01, 0x8000), (0x1213, 0x04, 0)):
            qt.writew(riu(bank, reg), v)
        qt.writew(riu(0x1211, 0x5D), 2)
        qt.step(100 * 1000000)
        check('scaler: port 0, the crop scaled 2:1',
              b64read(qt, DRAM + dst, 16),
              bytes(ramp[(2 + 2 * y) * iw + 8 + 2 * x]
                    for y in range(2) for x in range(8)))
        check('scaler: its chroma, pairs kept',
              b64read(qt, DRAM + dst + 0x10000, 8),
              bytes(iw + c + i for c in (8, 12, 16, 20) for i in (0, 1)))
        check('scaler: a port that is off writes nothing',
              b64read(qt, DRAM + dst + 0x20000, 16), bytes([0xEE]) * 16)

        # whoever reads port 0's buffer gets what is in it, not the ISP's
        # picture of the first sensor: flat here, and the scene is not
        w, h, src, out, ref = 1280, 720, 0x800000, 0xA00000, 0xC00000
        for base in (src, ref):
            qt.cmd('memset 0x%x 0x%x 0x80' % (DRAM + base, w * h * 3 // 2))
        plane(0x122F, 0x20, src)
        plane(0x122F, 0x28, src + w * h)
        plane(0x1213, 0x08, out)
        plane(0x1213, 0x10, out + w * h)
        for bank, reg, v in ((0x122F, 0x32, w), (0x122F, 0x33, h),
                             (0x1215, 0x55, w), (0x1215, 0x54, w),
                             (0x1213, 0x1A, w), (0x1213, 0x1B, h),
                             (0x1219, 0x00, 0)):
            qt.writew(riu(bank, reg), v)
        qt.writew(riu(0x1211, 0x5D), 0)
        qt.writew(riu(0x1211, 0x5D), 2)
        qt.step(100 * 1000000)
        jpe, bits = 0x1F2C4000, 0x2000000 >> 2
        for reg, v in ((0x01, w), (0x02, h), (0x5E, 0x5050), (0x22, 0xFE)):
            qt.writew(jpe + reg * 4, v)
        for addr, name in ((bits, 0), (0x20FFFFF >> 2, 1)):
            qt.writew(jpe + 0x3C * 4, addr & 0xFFFF)
            qt.writew(jpe + 0x3D * 4, addr >> 16 | name << 14)
            qt.writew(jpe + 0x3E * 4, 1)

        def jpeg(y):
            for reg, v in ((0x06, y >> 8 & 0xFFFF), (0x07, y >> 24),
                           (0x0A, y + w * h >> 8 & 0xFFFF),
                           (0x0B, y + w * h >> 24), (0x1D, 0xFF), (0, 3)):
                qt.writew(jpe + reg * 4, v)
            qt.step(300 * 1000000)
            return (qt.readw(jpe + 0x1E * 4) & 1,
                    (qt.readw(jpe + 0x44 * 4) |
                     qt.readw(jpe + 0x45 * 4) << 16) - bits)
        flat = jpeg(ref)
        check('an encoder on port 0 reads its buffer, not the ISP',
              jpeg(out), flat)
    finally:
        qt.close()


def test_ssc335(qemu, tmp):
    print('SSC335: ID, pads, JPEG mask, DIVP, Wave5 sequence, scaler ports')
    path = i6_image(tmp, 'i6b335.bin')
    uuid = 0x123456789ABC
    blank = 0xA5A5A5A5

    def pending(qt, spi):                       # the intc's raw status
        n = spi - 32
        return qt.readw(riu(0x1009, 0x5C + (n >> 4))) >> (n % 16) & 1

    qt = QTest(qemu, 'ssc335,uuid=0x%x,flash-file=%s' % (uuid, path), [])
    try:
        check('uuid: 48 bits at bank 0x0020 reg 0x16, low word first',
              [qt.readw(riu(0x0020, 0x16 + i)) for i in range(4)],
              [0x9ABC, 0x5678, 0x1234, 0])
        # a floating pad reads high: low is the reset button held
        for name, reg, off, high, ibit in (
                ('PADTOP', riu(0x103C, 4), 0x20, 0x10, 0),
                ('PM_GPIO4', riu(0x000F, 4), 0x01, 0x02, 2)):
            for what, v, want in (('an input reads high', off, 1),
                                  ('driven low reads low', 0, 0),
                                  ('driven high reads high', high, 1)):
                qt.writew(reg, v)
                check('%s: %s' % (name, what), qt.readw(reg) >> ibit & 1, want)
        qt.writew(riu(0x000F, 0x05), 0x0001)
        check('PM: a register that is no pad is storage',
              qt.readw(riu(0x000F, 0x05)), 0x0001)

        # JPEG: a stock driver unmasks at 0x1C, OpenIPC's at 0x22
        jpe = 0x1F2C4000
        for reg, v in ((0x01, 64), (0x02, 64), (0x5E, 0x0404), (0x06, 0x1000),
                       (0x07, 0), (0x0A, 0x1100), (0x0B, 0)):
            qt.writew(jpe + reg * 4, v)
        for addr, name in ((0x200000 >> 2, 0), (0x20FFFF >> 2, 1)):
            qt.writew(jpe + 0x3C * 4, addr & 0xFFFF)
            qt.writew(jpe + 0x3D * 4, addr >> 16 | name << 14)
            qt.writew(jpe + 0x3E * 4, 1)
        qt.writew(jpe, 3)
        qt.step(100 * 1000000)
        check('JPEG: masked from reset', pending(qt, 61), 0)
        for reg in (0x1C, 0x22):
            qt.writew(jpe + reg * 4, 0xFE)
            check('JPEG: unmasked at 0x%X' % reg, pending(qt, 61), 1)
            qt.writew(jpe + reg * 4, 0xFF)
            check('JPEG: and masked again', pending(qt, 61), 0)

        # DIVP: infinity6e's, but for the interrupt registers
        divp = riu(0x123B, 0)
        src, dst = DRAM + 0x1000000, DRAM + 0x1100000
        for i in range(0, 32 * 24, 4):
            qt.writel(src + i, 0x01010101 * (0x20 + i // 32))
            qt.writel(dst + i, 0)
        for reg, a in ((0x78, src), (0x7A, src + 512), (0x10, dst),
                       (0x20, dst + 512)):
            qt.writew(divp + reg * 4, (a >> 4) & 0xFFFF)
            qt.writew(divp + (reg + 1) * 4, a >> 20)
        for reg, v in ((0x01, 3 << 4), (0x7D, 3 << 6), (0x27, 32), (0x37, 16),
                       (0x74, 32), (0x1F, 32), (0x2F, 16), (0x3F, 32),
                       (0x7C, 0x8000)):
            qt.writew(divp + reg * 4, v)
        qt.step(100 * 1000000)
        check('DIVP: a picture copied',
              [qt.readl(dst + y * 32) for y in (0, 15, 23)],
              [qt.readl(src + y * 32) for y in (0, 15, 23)])
        check('DIVP: masked from reset', pending(qt, 95), 0)
        qt.writew(divp + 0x58 * 4, 0xFE)
        check('DIVP: 0x58 is not the mask here', pending(qt, 95), 0)
        qt.writew(divp + 0x08 * 4, 0xFE)
        check('DIVP: 0x08 is', pending(qt, 95), 1)
        qt.writew(divp + 0x09 * 4, 1)
        check('DIVP: 0x09 clears it',
              [qt.readw(divp + 0x0A * 4) & 1, pending(qt, 95)], [0, 0])

        # the older Wave5 firmware interface: option 2 for the sequence too
        wave = 0x1F345200
        qt.writel(wave + 0x100, 1)
        qt.writel(wave + 0x6C, 1)

        def cmd(c, opt):
            qt.writel(wave + 0x104, opt)
            qt.writel(wave + 0x110, 0)
            qt.writel(wave + 0x70, 1)
            qt.writel(wave + 0x100, c)
            qt.writel(wave + 0x38, 1)
        cmd(0x0008, 0)
        qt.writel(wave + 0x11C, 64 << 16 | 64)
        qt.writel(wave + 0x130, 1 << 16)
        cmd(0x0200, 0)
        cmd(0x0040, 0)
        for r in (0x11C, 0x120):
            qt.writel(wave + r, 0xFF)
        cmd(0x4000, 0x02)
        check('Wave5: option 2 before a picture is the sequence',
              [qt.readl(wave + r) for r in (0x11C, 0x120)], [1, 1])
    finally:
        qt.close()

    # the ports: 0 and 1 drawn when armed; a short buffer is a ring
    qt = QTest(qemu, 'ssc335,flash-file=' + path, [])
    try:
        b, w, h = riu(0x1213, 0), 128, 32
        p0, p1 = 0x1000000, 0x1200000

        def planes(reg, a, lines):
            for r, v in ((reg, a), (reg + 8, a + w * lines)):
                qt.writew(b + r * 4, (v >> 3) & 0xFFFF)
                qt.writew(b + (r + 1) * 4, v >> 19)

        def frames():
            for a in (p0, p1):
                qt.writel(DRAM + a, blank)
            qt.step(200 * 1000000)
            return [qt.readl(DRAM + a) != blank for a in (p0, p1)]
        planes(0x08, p0, h)
        planes(0x50, p1, h)
        for reg, v in ((0x01, 0x9880), (0x04, 0x9880), (0x62, w), (0x63, h)):
            qt.writew(b + reg * 4, v)
        qt.writew(riu(0x1215, 0x54), w)
        qt.writew(riu(0x1215, 0x58), w)
        qt.writew(riu(0x1302, 0x28), 0)
        qt.writew(riu(0x1302, 0), 1)
        check('scaler: not armed, not drawn', frames(), [False, False])
        qt.writew(b + 0x01 * 4, 0x98C0)
        qt.writew(b + 0x04 * 4, 0x98C0)
        check('scaler: ports 0 and 1 drawn once armed', frames(), [True, True])
        planes(0x50, p1, h // 2)
        check('scaler: half the lines is a ring, not a picture',
              frames(), [True, False])

        # the JPEG engine reads the ring as the scaler's picture
        jpe = 0x1F2C4000
        for i in range(0, w * h * 3 // 2, 4):
            qt.writel(DRAM + p1 + i, 0x80808080)

        def scan():
            for reg, v in ((0x01, w), (0x02, h), (0x5E, 0x0808),
                           (0x06, p1 >> 8 & 0xFFFF), (0x07, p1 >> 24),
                           (0x0A, p1 + w * h >> 8 & 0xFFFF),
                           (0x0B, p1 >> 24), (0x1D, 0xFF)):
                qt.writew(jpe + reg * 4, v)
            for addr, name in ((0x200000 >> 2, 0), (0x20FFFF >> 2, 1)):
                qt.writew(jpe + 0x3C * 4, addr & 0xFFFF)
                qt.writew(jpe + 0x3D * 4, addr >> 16 | name << 14)
                qt.writew(jpe + 0x3E * 4, 1)
            qt.writew(jpe, 3)
            qt.step(100 * 1000000)
            return qt.readw(jpe + 0x44 * 4)
        qt.writew(riu(0x1302, 0), 0)            # one picture for both scans
        qt.step(100 * 1000000)
        ring = scan()
        # the job zeroes its registers behind it, and the reader comes later
        planes(0x50, 0, 0)
        check('scaler: the ring outlives its job\'s registers', scan(), ring)

        def frame(buf, lines):                  # one job on port 1
            planes(0x50, buf, lines)
            qt.writew(riu(0x1302, 0), 1)
            qt.step(200 * 1000000)
            qt.writew(riu(0x1302, 0), 0)
            qt.step(100 * 1000000)
            for i in range(0, w * h * 3 // 2, 4):
                qt.writel(DRAM + p1 + i, 0x80808080)
        # port 2 on a ring of its own takes nothing from port 1's
        p2, b2 = 0x1400000, riu(0x1214, 0)
        for r, v in ((0x08, p2), (0x10, p2 + w * (h // 2))):
            qt.writew(b2 + r * 4, (v >> 3) & 0xFFFF)
            qt.writew(b2 + (r + 1) * 4, v >> 19)
        qt.writew(b2 + 0x1A * 4, w)
        qt.writew(b2 + 0x1B * 4, h)
        qt.writew(riu(0x1215, 0x71), w)
        qt.writew(b2 + 0x01 * 4, 0x98C0)
        frame(p1, h // 2)
        live = scan()
        for name, buf in (('there', p1), ('elsewhere', 0x1300000)):
            frame(buf, h)
            flat = scan()
            check('scaler: a whole buffer %s ends the ring' % name,
                  flat < live, True)
            frame(p1, h // 2)
            check('scaler: and the ring comes back, beside port 2\'s',
                  scan() > flat, True)

        # port 0 at the address of port 1's ring: whose covers are on it
        live = scan()
        for i, v in enumerate((1, 0, w, 0, h, 128 << 8 | 128, 128)):
            qt.writew(riu(0x122D, 0x48 + i), v)
        check('scaler: port 1\'s ring under its cover', scan() < live, True)
        planes(0x08, p1, h)
        check('scaler: the same address is port 0\'s once it writes there',
              scan(), live)
        qt.writew(b + 0x01 * 4, 0x9880)
        check('scaler: and port 1\'s while port 0 is off', scan() < live, True)
    finally:
        qt.close()


def test_i6_osd(qemu, tmp):
    print('infinity6e and 6b0 overlays: planes, colour key, binding, covers')
    path = i6_image(tmp, 'i6osd.bin')
    canvas = 0x1800000
    inked = b'\x60\xff\x00\xff'             # key, white, black, white

    def setup(qt, gop):
        """a plane with a 16x4 I2 window at 8, 4 and a 4x1 one at 0, 0"""
        for i in range(0, 256, 4):
            qt.writel(DRAM + canvas + i, 0x64646464)
        for i, argb in enumerate((0xFF232323, 0xFFFFFFFF, 0xFF000000)):
            qt.writew(riu(gop, 3), argb & 0xFFFF)
            qt.writew(riu(gop, 4), argb >> 16)
            for v in (0x8000, 0x8100, 0x8000):
                qt.writew(riu(gop, 5), v | i)
        for r, v in ((0x24, 0x2323), (0x25, 0x23), (0, 0x0C02)):
            qt.writew(riu(gop, r), v)
        for bank, win in ((gop + 1, (8, 23, 4, 7)), (gop + 2, (0, 3, 0, 0))):
            for i, v in enumerate((canvas >> 4 & 0xFFFF, canvas >> 20) + win +
                                  (1,)):
                qt.writew(riu(bank, 1 + i), v)
            qt.writew(riu(bank, 0), 0x0023)

    def divp(qt):
        """a flat 32x16 picture through the DIVP, its luma"""
        src, dst = DRAM + 0x1000000, DRAM + 0x1100000
        for i in range(0, 32 * 24, 4):
            qt.writel(src + i, 0x60606060)
        for r, at in ((0x78, src), (0x7A, src + 512), (0x10, dst),
                      (0x20, dst + 512)):
            qt.writew(riu(0x123B, r), (at >> 4) & 0xFFFF)
            qt.writew(riu(0x123B, r + 1), at >> 20)
        for r, v in ((0x01, 3 << 4), (0x7D, 3 << 6), (0x27, 32), (0x37, 16),
                     (0x74, 32), (0x1F, 32), (0x2F, 16), (0x3F, 32),
                     (0x59, 1), (0x09, 1), (0x7C, 0x8000)):
            qt.writew(riu(0x123B, r), v)
        qt.step(100 * 1000000)
        return b64read(qt, dst, 512)

    plain = b'\x60' * 512

    def drawn(cover=False):
        want = bytearray(plain)
        for y in range(4, 8):
            want[y * 32 + 8:y * 32 + 24] = inked * 4
        want[0:4] = inked
        if cover:
            for y in (10, 11):
                want[y * 32 + 26:y * 32 + 30] = b'\x64' * 4
        return bytes(want)

    for args, gop, wrong in (
            ('ssc30kq,sensor=gc2053,sensor2=gc2053', 0x1237, 0x1231),
            ('ssc335', 0x1220, 0x1237)):
        soc = args.split(',')[0]
        qt = QTest(qemu, args + ',flash-file=' + path, [])
        try:
            qt.writew(riu(0x123A, 0x10), 1)
            setup(qt, wrong)
            check('%s DIVP: not the plane of a port' % soc, divp(qt) == plain,
                  True)
            setup(qt, gop)
            check('%s DIVP: the overlay, its key see-through' % soc,
                  divp(qt) == drawn(), True)
            for i, v in enumerate((1, 26, 30, 10, 12, 100 << 8 | 30, 200)):
                qt.writew(riu(0x123D, 8 + i), v)
            check('%s DIVP: a cover' % soc, divp(qt) == drawn(True), True)
            qt.writew(riu(0x123D, 8), 0)
            qt.writew(riu(0x123A, 0x10), 0)
            check('%s DIVP: switched off' % soc, divp(qt) == plain, True)
            if soc == 'ssc335':
                # a port the ISP feeds: port 1's plane is the second
                w, h, ya = 640, 360, 0x1300000
                setup(qt, 0x1234)
                qt.writew(riu(0x121A, 0x64), 1)
                for r, v in ((0x50, ya), (0x58, ya + w * h)):
                    qt.writew(riu(0x1213, r), (v >> 3) & 0xFFFF)
                    qt.writew(riu(0x1213, r + 1), v >> 19)
                for bank, r, v in ((0x1213, 0x62, w), (0x1213, 0x63, h),
                                   (0x1215, 0x58, w), (0x1213, 0x04, 0x98C0),
                                   (0x1302, 0x28, 0), (0x1302, 0, 1)):
                    qt.writew(riu(bank, r), v)
                qt.step(200 * 1000000)
                row = b64read(qt, DRAM + ya + 4 * w + 8, 16)
                check('ssc335 port 1: the overlay', [row[i::4] for i in
                      (1, 2, 3)], [b'\xff' * 4, b'\0' * 4, b'\xff' * 4])
                continue

            # the scaler from memory; the binding says whose plane it is
            src, dst = 0x1000000, 0x1200000

            def scaled(bind, iw=32):
                qt.writew(riu(0x1218, 0x03), bind)
                for bank, r, v in ((0x122F, 0x20, src),
                                   (0x122F, 0x28, src + 512),
                                   (0x1213, 0x08, dst),
                                   (0x1213, 0x10, dst + 512)):
                    qt.writew(riu(bank, r), v >> 3 & 0xFFFF)
                    qt.writew(riu(bank, r + 1), v >> 19)
                for bank, r, v in ((0x122F, 0x32, iw), (0x122F, 0x33, 16),
                                   (0x1215, 0x55, 32), (0x1215, 0x54, 32),
                                   (0x1213, 0x1A, 32), (0x1213, 0x1B, 16),
                                   (0x1213, 0x01, 0x8000), (0x1211, 0x5D, 0),
                                   (0x1211, 0x5D, 2)):
                    qt.writew(riu(bank, r), v)
                qt.step(100 * 1000000)
                return b64read(qt, DRAM + dst, 512)
            check('%s port 0: off' % soc, scaled(0x10) == plain, True)
            qt.writew(riu(0x121A, 0x60), 1)
            check('%s port 0: the first plane' % soc,
                  scaled(0x10) == drawn(), True)
            check('%s port 0: not when it is bound to port 1' % soc,
                  scaled(0x20) == plain, True)
            check('%s port 0: nor on what a refused job left there' % soc,
                  scaled(0x10, 40) == plain, True)
            qt.writew(riu(0x123A, 0x10), 1)
            check('%s DIVP: the third plane given to the LDC' % soc,
                  (qt.writew(riu(0x1218, 0x03), 0x80), divp(qt) == plain)[1],
                  True)
        finally:
            qt.close()


IFADO_MIIC1 = 0x1F223200


def ifado_sensor(qt, reg, *vals, miic=IFADO_MIIC1):
    """SmartSens registers over MIIC1, byte mode."""
    qt.writew(miic + 4, 1)
    for b in (0x60, reg >> 8, reg & 0xFF) + vals:
        qt.writew(miic + 8, b)
    qt.writew(miic + 4, 0x100)


def ifado_prog(qt, at, regs):
    """An encoder program: value, register number, up to a pair of zeros."""
    data = b''.join(struct.pack('<II', v, r) for r, v in regs)
    qt.write(DRAM + at, data + b'\0' * 8)


def nal_types(data, h265=False):
    return [((data[i + 3] >> 1) & 0x3F) if h265 else data[i + 3] & 0x1F
            for i in range(len(data) - 4) if data[i:i + 3] == b'\0\0\1']


def test_ifado(qemu, tmp):
    print('Ifado: straps, card detect, crypto, SPI master, CMDQ waits')
    path = i6_image(tmp, 'ifado.bin')
    card = os.path.join(tmp, 'ifado-sd.img')
    open(card, 'wb').truncate(16 << 20)
    for machine, bond in (('ssc373', 0x14), ('ssc375', 0x15)):
        for sd in (True, False):
            qt = QTest(qemu, machine + ',flash-file=' + path,
                       ['-drive', 'if=sd,format=raw,file=' + card] if sd
                       else [])
            try:
                if sd:
                    check(machine + ': chip ID', qt.readw(riu(0x001E, 0)) &
                          0xFF, 0xFF)
                    check(machine + ': bond', qt.readw(riu(0x101E, 0x48)) &
                          0xFF, bond)
                check('%s: card detect with%s a card' %
                      (machine, '' if sd else 'out'),
                      qt.readw(riu(0x103E, 0x16)) & 1, 0 if sd else 1)
            finally:
                qt.close()

    big = os.path.join(tmp, 'ifado-32m.bin')
    with open(path, 'rb') as f, open(big, 'wb') as g:
        g.write(f.read())
        g.truncate(32 << 20)
        g.seek(0x1010000)
        g.write(b'BANK')
    qt = QTest(qemu, 'ssc375,flash-file=' + big, [])
    try:
        read = ([0x03, 0x01, 0x00, 0x00], (4, 0, 0), (4, 0, 0))
        words = []
        for bank in (0, 1):
            fsp_run(qt, [0x06, 0xC5, bank], (1, 2, 0), (0, 0, 0))
            bdma_run(qt, 0, 0x0005, 0x10000, 0x100000, 0x40)
            words.append([bytes(fsp_run(qt, *read)[1][:4]),
                          struct.pack('<I', qt.readl(DRAM + 0x100000)),
                          struct.pack('<I', qt.readl(XIU + 0x10000))])
        check('ssc375: a 32 MiB NOR by its bank register: FSP, BDMA, window',
              words, [[b'\xFF' * 4] * 3, [b'BANK'] * 3])
    finally:
        qt.close()

    qt = QTest(qemu, 'ssc373,flash-file=' + path,
               ['-global', 'sstar-adclp.adc1=300',
                '-global', 'sstar-gpio.gpio30=off'])
    try:
        sar = riu(0x0014, 0)
        qt.writew(sar, 0x4A20)
        check('SAR: a pulled-up pad, one set to 300, the die at 46 C',
              [qt.readw(sar + (0x40 + n) * 4) for n in (0, 1, 6)],
              [0x3FF, 300, 381])
        qt.writew(sar + 0x11 * 4, 0xFF00)
        check('SAR: the same pads as GPIO inputs',
              qt.readw(sar + 0x12 * 4) >> 8 & 3, 1)
        qt.writew(sar + 0x14 * 4, 0xFD)
        qt.writew(sar + 0x31 * 4, 299)
        check('SAR: within its bounds', intc_raw(qt, 43), 0)
        qt.writew(sar + 0x31 * 4, 301)
        check('SAR: under the lower one, on SPI 75',
              [qt.readw(sar + 0x17 * 4), intc_raw(qt, 43)], [2, 1])
        qt.writew(sar + 0x15 * 4, 2)
        check('SAR: cleared', intc_raw(qt, 43), 0)

        pad, gpi = riu(0x103E, 0), riu(0x103D, 0)
        qt.writew(pad + 26 * 4, 0x4)
        qt.writew(pad + 31 * 4, 0x4)
        check('GPIO: inputs, pulled up and held low',
              [qt.readw(pad + n * 4) for n in (26, 31)], [5, 4])
        qt.writew(pad + 26 * 4, 0)
        qt.writew(gpi + 4, 0xFFFF & ~(1 << 10))
        check('GPI: a falling edge is not the rising one asked for',
              [qt.readw(gpi + 0x31 * 4), intc_raw(qt, 56)], [0, 0])
        qt.writew(pad + 26 * 4, 2)
        check('GPI: GPIO 25 rises, interrupt 26 on SPI 88',
              [qt.readw(gpi + 0x31 * 4), intc_raw(qt, 56)], [1 << 10, 1])
        qt.writew(gpi + 0x0D * 4, 1 << 10)
        check('GPI: cleared once', [qt.readw(gpi + 0x31 * 4),
              qt.readw(gpi + 0x0D * 4), intc_raw(qt, 56)], [0, 0, 0])
        qt.writew(gpi + 0x13 * 4, 1 << 10)
        qt.writew(pad + 26 * 4, 0)
        check('GPI: and falls', intc_raw(qt, 56), 1)
        qt.writew(gpi + 0x0D * 4, 1 << 10)
        qt.writew(gpi + 5 * 4, 0xFFFF & ~(1 << 8))
        qt.writew(sar + 0x11 * 4, 0xFE00)
        qt.writew(sar + 0x12 * 4, 0)
        qt.writew(sar + 0x12 * 4, 1)
        check('GPI: SAR_GPIO0 is interrupt 88',
              [qt.readw(gpi + 0x35 * 4), intc_raw(qt, 56)], [1 << 8, 1])
        fiq = riu(0x1009, 0)
        qt.writew(fiq + 0x4D * 4, 0xFFFF)
        qt.writew(sar + 0x12 * 4, 0)
        qt.writew(sar + 0x12 * 4, 1)
        check('GPI: and interrupt 120 of its own',
              qt.readw(fiq + 0x4D * 4) >> 8 & 1, 1)
        aes = riu(0x1122, 0)
        src, dst = 0x200000, 0x210000

        def words(reg, data):
            for i in range(0, 16, 2):
                qt.writew(aes + (reg + 7 - i // 2) * 4,
                          struct.unpack_from('>H', data, i)[0])

        def crypt(key, mode, data, iv=b'\0' * 16):
            qt.write(DRAM + src, data)
            sel = {16: 0, 24: 1, 32: 2}[len(key)] << 12
            if len(key) > 16:
                qt.writew(aes + 0x77 * 4, sel | 0x800)
                words(0x60, key[16:].ljust(16, b'\0'))
            qt.writew(aes + 0x77 * 4, sel)
            words(0x60, key[:16])
            words(0x68, iv)
            qt.writew(aes + 0x51 * 4, 0x100 | mode)
            for reg, v in ((0x52, src), (0x54, len(data)), (0x56, dst),
                           (0x58, dst + len(data) - 1)):
                qt.writew(aes + reg * 4, v & 0xFFFF)
                qt.writew(aes + (reg + 1) * 4, v >> 16)
            qt.writew(aes + 0x50 * 4, 0x180)
            qt.writew(aes + 0x50 * 4, 0x100)
            qt.writew(aes + 0x50 * 4, 0x101)
            qt.step(1000000)
            return b64read(qt, DRAM + dst, len(data))

        # FIPS-197 appendix C, SP 800-38A F.2.1 and F.5.1
        pt = bytes.fromhex('00112233445566778899aabbccddeeff')
        for n, ct in ((16, '69c4e0d86a7b0430d8cdb78070b4c55a'),
                      (24, 'dda97ca4864cdfe06eaf70a0ec0d7191'),
                      (32, '8ea2b7ca516745bfeafc49904b496089')):
            key = bytes(range(n))
            check('AES-%d: encrypts' % (n * 8), crypt(key, 0, pt).hex(), ct)
            check('AES-%d: decrypts' % (n * 8),
                  crypt(key, 0x200, bytes.fromhex(ct)).hex(), pt.hex())
        key = bytes.fromhex('2b7e151628aed2a6abf7158809cf4f3c')
        pt = bytes.fromhex('6bc1bee22e409f96e93d7e117393172a'
                           'ae2d8a571e03ac9c9eb76fac45af8e51')
        check('AES-CBC: two blocks', crypt(key, 0x2000, pt,
                                           bytes(range(16))).hex(),
              '7649abac8119b246cee98e9b12e9197d'
              '5086cb9b507219ee95db113a917678b2')
        check('AES-CTR: two blocks', crypt(key, 0x1000, pt,
                                           bytes(range(0xF0, 0x100))).hex(),
              '874d6191b620e3261bef6864990db6ce'
              '9806f66b7970fdff8617187bb9fffdff')
        qt.writew(aes + 0x5E * 4, 0x80)
        check('AES: done interrupts on SPI 55', intc_raw(qt, 23), 1)
        qt.writew(aes + 0x50 * 4, 0x180)
        check('AES: and its reset clears it', intc_raw(qt, 23), 0)

        qt.write(DRAM + src, b'abc')
        for reg, v in ((0x0A, src & 0xFFFF), (0x0B, src >> 16), (0x0C, 3),
                       (0x0D, 0), (0x08, 0x80), (0x08, 0x200), (0x08, 0x201)):
            qt.writew(aes + reg * 4, v)
        digest = b''.join(struct.pack('<H', qt.readw(aes + r * 4))
                          for r in range(0x10, 0x20))[::-1]
        check('SHA-256: "abc"', digest.hex(), 'ba7816bf8f01cfea414140de5dae'
              '2223b00361a396177a9cb410ff61f20015ad')
        qt.writew(aes + 3 * 4, 0)
        check('random numbers: ready', qt.readw(aes + 3 * 4) & 1, 1)
        check('random numbers: 16 reads are not one value',
              len({qt.readw(aes + 2 * 4) for _ in range(16)}) > 1, True)

        spi = 0x1F222000
        qt.writew(spi + 0x49 * 4, 5)
        qt.writew(spi + 0x48 * 4, 2)
        qt.writew(spi + 0x4C * 4, 0x0FFF)
        qt.writew(spi + 0x40 * 4, 0x1234)
        qt.writew(spi + 0x5A * 4, 1)
        check('MSPI: not done before the bits are out',
              qt.readw(spi + 0x5B * 4) & 1, 0)
        qt.step(1000000)
        check('MSPI: done, on SPI 70', [qt.readw(spi + 0x5B * 4) & 1,
                                        intc_raw(qt, 38)], [1, 1])
        qt.writew(spi + 0x5C * 4, 1)
        check('MSPI: cleared', [qt.readw(spi + 0x5B * 4) & 1,
                                intc_raw(qt, 38)], [0, 0])

        # a list that waits for line 6, by default the scaler's trigger
        cq, scl = riu(0x1120, 0), riu(0x1218, 0)
        target = riu(0x1033, 0x10)
        word = (target - RIU) // 4
        buf = 0x300000
        qt.writew(scl + 0x1C * 4, 0)
        qt.write(DRAM + buf, struct.pack(
            '<8I', 0x1111 << 16 | 0xFFFF, 0x10 << 24 | word,
            0xFFFF & ~(1 << 6), 0x20 << 24,
            0x2222 << 16 | 0xFFFF, 0x10 << 24 | word, 0, 0))
        for reg, v in ((0x04, buf), (0x06, buf + 0xFF0)):
            qt.writew(cq + reg * 4, v >> 4 & 0xFFFF)
            qt.writew(cq + (reg + 1) * 4, v >> 20)
        qt.writew(cq + 4, 1)
        qt.writew(cq + 0x09 * 4, buf + 32 >> 20)
        qt.writew(cq + 0x08 * 4, buf + 32 >> 4 & 0xFFFF)
        qt.step(1000000)
        check('CMDQ: a list stops at its wait', qt.readw(target), 0x1111)
        qt.writew(scl + 0x1D * 4, 2)
        qt.step(1000000)
        check('CMDQ: and goes on when the scaler raises the line',
              qt.readw(target), 0x2222)
    finally:
        qt.close()


def test_ipl_seal(qemu, tmp):
    print('Mask ROM: which IPL it refuses, by the die')
    good = bytearray(b'\x06\x00\x00\xEAIPL_' + struct.pack('<I', 0x200) +
                     bytes(0x1F4)).ljust(0x1000000, b'\xFF')
    seal_ipl(good)
    crc, mark, cut = bytearray(good), bytearray(good), bytearray(good)
    crc[0x40] ^= 1
    seal_ipl(mark, end=bytes(4))
    cut[8:10] = b'\x10\x00'
    images = ((good, None), (crc, b"IPL's CRC is"), (mark, b'"_LPI"'),
              (cut, b'IPL size 0x10'))
    path = os.path.join(tmp, 'seal.bin')
    for machine, strict in (('ssc373', True), ('ssc375', True),
                            ('ssc377', True), ('ssc338q', False),
                            ('ssc029', False)):
        got = []
        for img, says in images:
            open(path, 'wb').write(img)
            r = subprocess.run(
                [qemu, '-M', machine + ',flash-file=' + path, '-machine',
                 'accel=qtest', '-display', 'none', '-monitor', 'stdio'],
                input=b'quit\n', stderr=subprocess.PIPE,
                stdout=subprocess.DEVNULL, timeout=60)
            got.append(says in r.stderr if r.returncode else 'starts')
        check(machine + ': an IPL that is good, damaged, unmarked, empty',
              got, ['starts'] + [True if strict else 'starts'] * 3)


def test_ifado_sc431hai(qemu, tmp):
    print("Ifado's SC431HAI: AE sees its gain registers and half rows")
    path = i6_image(tmp, 'ifado-sc431.bin')
    qt = QTest(qemu, 'ssc375,flash-file=' + path, [])
    try:
        st, ae = riu(0x131B, 0), 0x1000000
        qt.writew(riu(0x1308, 0x60), 0)
        qt.writew(riu(0x1308, 0), 0x8000)
        qt.writew(riu(0x1302, 0), 1)
        for reg, v in ((0x02, 0x0001), (0x08, ae >> 4 & 0xFFFF),
                       (0x09, ae >> 20), (0x30, 79), (0x31, 44)):
            qt.writew(st + reg * 4, v)
        ifado_sensor(qt, 0x0100, 1)

        def level(half_rows, again=0x00, fine=0x20, coarse=0x00, dig=0x80):
            """mean and highest Y, the registers as sc431hai_set_gain() has
            them"""
            for reg, v in ((0x3E00, half_rows >> 12),
                           (0x3E01, half_rows >> 4 & 0xFF),
                           (0x3E02, half_rows << 4 & 0xF0),
                           (0x3E06, coarse), (0x3E07, dig),
                           (0x3E08, again), (0x3E09, fine)):
                ifado_sensor(qt, reg, v)
            qt.step(200 * 1000000)
            d = b64read(qt, DRAM + ae, 4096)[3::4]
            return sum(d) / len(d), max(d)

        # a white is full scale after 125 rows (light 8000, mLSB a row)
        top = level(100)[1]
        check('SC431HAI: 100 half rows are 50 rows, at most 0.4 of full '
              'scale (%d)' % top, 0.2 * 255 < top <= 0.4 * 255, True)
        # a gain gives what as much more exposure does
        for what, gain, regs in (
                ('fine 0x3E09 = 0x3F', 63 / 32, {'fine': 0x3F}),
                ('the HCG, 0x3E08 = 0x80', 1.54, {'again': 0x80}),
                ('8x, 0x3E08 = 0x83 and 0x3E09 = 0x29', 1.54 * 4 * 41 / 32,
                 {'again': 0x83, 'fine': 0x29}),
                ('digital 0x3E06 = 1', 2, {'coarse': 1}),
                ('digital 0x3E07 = 0xC0', 1.5, {'dig': 0xC0})):
            got = level(200, **regs)[0]
            want = level(round(200 * gain))[0]
            check('SC431HAI: %s is x%.2f (mean Y %.1f, %.1f)' %
                  (what, gain, got, want),
                  want > 0 and abs(got / want - 1) < 0.03, True)
    finally:
        qt.close()


def test_ifado_media(qemu, tmp):
    print('Ifado media: sensor to VIF, ISP, scaler, 3A and the encoder')
    path = i6_image(tmp, 'ifado-m.bin')
    qt = QTest(qemu, 'ssc373,flash-file=' + path, [])
    try:
        vif, isp, st = riu(0x1308, 0), riu(0x1302, 0), riu(0x131B, 0)
        scl, sc13 = riu(0x1218, 0), riu(0x1213, 0)
        ae, his = 0x1000000, 0x1020000
        ya, ca = 0x1100000, 0x1140000

        csi = riu(0x153B, 0)
        qt.writew(csi, 0x000C)
        check('CSI: its interrupts are masked after reset',
              [qt.readw(csi + r * 4) for r in (3, 6)], [0x7FFF, 0x7F])
        qt.writew(csi + 6 * 4, 0x3F)

        qt.writew(vif + 0x60 * 4, 0)
        qt.writew(vif, 0x8000)
        qt.writew(isp, 1)
        for reg, v in ((0x02, 0x0101), (0x08, ae >> 4 & 0xFFFF),
                       (0x09, ae >> 20), (0x0C, his >> 4 & 0xFFFF),
                       (0x0D, his >> 20), (0x30, 59), (0x31, 32),
                       (0x40, 14), (0x41, 11), (0x42, 127), (0x43, 89),
                       (0x61, 19), (0x62, 11), (0x63, 95), (0x64, 89)):
            qt.writew(st + reg * 4, v)

        def port0(w, h):
            for reg, v in ((0x08, ya >> 3 & 0xFFFF), (0x09, ya >> 19),
                           (0x10, ca >> 3 & 0xFFFF), (0x11, ca >> 19),
                           (0x1A, w), (0x1B, h), (0x1E, 8), (0x01, 0x40)):
                qt.writew(sc13 + reg * 4, v)
            qt.writew(riu(0x1215, 0x54), w)

        port0(640, 360)
        qt.step(200 * 1000000)
        check('VIF: no frame before the sensor streams',
              qt.readw(vif + 0x75 * 4), 0)
        for reg, v in ((0x3208, (0x07, 0x80, 0x04, 0x38)),
                       (0x3E00, (0x00, 0x40, 0x00))):
            for i, b in enumerate(v):
                ifado_sensor(qt, reg + i, b)
        ifado_sensor(qt, 0x0100, 1)
        qt.step(200 * 1000000)
        check('VIF: a frame start and end', qt.readw(vif + 0x75 * 4) & 9, 9)
        check('VIF: on SPI 89', intc_raw(qt, 57), 1)
        check('CSI: channel 0 done, on SPI 65',
              [qt.readw(csi + 0x0E * 4), intc_raw(qt, 33)], [0x40, 1])
        qt.writew(csi + 6 * 4, 0x7F)
        check('CSI: masked, the raw bit stays',
              [qt.readw(csi + r * 4) for r in (0x0E, 0x0F)] +
              [intc_raw(qt, 33)], [0, 0x40, 0])
        check('CSI: the size it received',
              [qt.readw(csi + r * 4) for r in (0x7E, 0x7F)], [1080, 1920])
        qt.writew(csi + 8 * 4, 0x40)
        qt.writew(csi + 4 * 4, 0x80)
        qt.writew(csi + 3 * 4, 0x7F7F)
        check('CSI: cleared, and a CRC error forced',
              [qt.readw(csi + r * 4) for r in (0x0F, 0x0C)] +
              [intc_raw(qt, 33)], [0, 0x80, 1])
        qt.writew(csi + 4 * 4, 0)
        check('ISP: vsync and the busy edges',
              qt.readw(isp + 0x48 * 4) & 0x1600, 0x1600)
        check('SCL: the port disarmed', qt.readw(sc13 + 4) & 0x40, 0)
        check('SCL: its frame done', qt.readw(scl + 0x13 * 4) & 4, 4)
        row = b64read(qt, DRAM + ya + 100 * 640, 640)
        check('SCL: port 0 wrote a picture', len(set(row)) > 4, True)
        check('SCL: and no more than its lines',
              qt.readl(DRAM + ya + 640 * 360), 0)

        def brightest():
            return max(b64read(qt, DRAM + ae, 4096)[3::4])

        qt.writel(DRAM + ae + 4096, 0xAAAAAAAA)
        check('AE: every block of the 32 x 32 is filled',
              min(b64read(qt, DRAM + ae, 4096)[3::4]) > 0, True)
        bins = struct.unpack('<128H', b64read(qt, DRAM + his, 256))
        check('histogram: 96 x 90 blocks', sum(bins), 96 * 90)
        ifado_sensor(qt, 0x3E01, 0x04)
        qt.step(200 * 1000000)
        full = brightest()
        ifado_sensor(qt, 0x3E01, 0x02)
        qt.step(200 * 1000000)
        check('AE: half the exposure, half the level of a block not clipped',
              16 < full < 255 and abs(brightest() - full / 2) <= 1, True)
        ifado_sensor(qt, 0x3E01, 0x40)
        check('AE: nothing past the last block',
              qt.readl(DRAM + ae + 4096), 0xAAAAAAAA)

        # the ISP's input mask, its idle event and its own output
        def idle():
            return qt.readw(isp + (0x100 + 0x70) * 4) & 0x40

        def clear_events():
            qt.writew(isp + (0x100 + 0x62) * 4, 0xFFFF)
            qt.writew(isp + 0x56 * 4, 0xFFFF)

        clear_events()
        check('ISP: idle is an event, cleared', idle(), 0)
        qt.step(100 * 1000000)
        check('ISP: and set by the next frame', idle(), 0x40)
        qt.writew(isp + 0x0E * 4, 1)
        check('ISP: a mask waits for vsync', qt.readw(isp + 0x0E * 4), 1)
        qt.step(100 * 1000000)
        check('ISP: then reads back in force', qt.readw(isp + 0x0E * 4), 0x101)
        clear_events()
        qt.step(100 * 1000000)
        check('ISP: no frame while masked', idle(), 0)
        qt.writew(isp + 0x0C * 4, 0x2000)
        qt.writew(isp + 0x0E * 4, 0)
        check('ISP: at once without the shadow', qt.readw(isp + 0x0E * 4), 0)
        qt.writew(isp + 0x0C * 4, 0)

        # the driver's lists: a frame each, however late the timers run
        cq, target, buf = riu(0x1120, 0), riu(0x1033, 0x10), 0x300000

        def put(a, v, bits=0xFFFF):
            keep = 0xFFFF if bits == 0xFFFF else ~bits & 0xFFFF
            return struct.pack('<2I', v << 16 | keep,
                               0x10 << 24 | (a - RIU) // 4)

        def wait(line):
            return struct.pack('<2I', 0xFFFF & ~(1 << line), 0x20 << 24)

        idles = isp + (0x100 + 0x60) * 4
        qt.writew(isp + 0x0E * 4, 1)
        qt.step(100 * 1000000)
        qt.writew(scl + 0x1C * 4, 0)
        qt.writew(scl + 0x1E * 4, 0xFFFF)
        clear_events()
        rounds = b''.join(
            put(sc13 + 4, 0x40, 0x40) + put(isp + 0x0E * 4, 0, 1) +
            put(idles, 0xFFBF) + wait(3) + put(idles, 0xFFFF) +
            put(idles + 8, 0x40) + put(isp + 0x0E * 4, 1, 1) + wait(6) +
            put(scl + 0x1E * 4, 2) + put(target, n) for n in range(1, 5))
        qt.write(DRAM + buf, rounds)
        for reg, v in ((0x04, buf), (0x06, buf + 0xFF0)):
            qt.writew(cq + reg * 4, v >> 4 & 0xFFFF)
            qt.writew(cq + (reg + 1) * 4, v >> 20)
        qt.writew(cq + 4, 1)
        qt.writew(cq + 0x09 * 4, buf + len(rounds) >> 20)
        qt.writew(cq + 0x08 * 4, buf + len(rounds) >> 4 & 0xFFFF)
        qt.step(500 * 1000000)
        check('CMDQ: four frames, the mask opened and closed for each',
              qt.readw(target), 4)
        qt.writew(isp + 0x0C * 4, 0x2000)
        qt.writew(isp + 0x0E * 4, 0)
        qt.writew(isp + 0x0C * 4, 0)

        wy, wc = 0x1400000, 0x1700000
        wdma, wfmt = riu(0x134E, 0), riu(0x134F, 2)

        def output(fmt, sample):
            for base, a, lines in ((0, wy, 1080), (0x20, wc, 540)):
                for reg, v in ((4, 1920 * sample // 16), (5, 1920),
                               (3, lines), (6, a >> 4 & 0xFFFF), (7, a >> 20)):
                    qt.writew(wdma + (base + reg) * 4, v)
                qt.writew(wdma + base * 4, 0x101 if sample == 1 or not base
                          else 0)
            qt.writew(wfmt, fmt)
            clear_events()
            qt.step(100 * 1000000)
            return qt.readw(isp + 0x5D * 4)

        check('ISP output: done', output(0x0C, 1), 0x8000)
        check('ISP output: one frame an arm', qt.readw(wdma), 1)
        clear_events()
        qt.step(100 * 1000000)
        check('ISP output: none unarmed', qt.readw(isp + 0x5D * 4), 0)
        at = 1920 * 400
        luma = b64read(qt, DRAM + wy + at, 1920)
        nv12 = b64read(qt, DRAM + wc + at // 2, 1920)
        check('ISP output: a picture', len(set(luma)) > 4, True)
        output(0x0D, 1)
        nv21 = b64read(qt, DRAM + wc + at // 2, 1920)
        check('ISP output: NV21 swaps the chroma',
              nv21[0::2] == nv12[1::2] and nv21[1::2] == nv12[0::2], True)
        for fmt, name, yc, uv in ((0x84, 'YUYV', 0, 0), (0x85, 'YVYU', 0, 1),
                                  (0x86, 'UYVY', 1, 0), (0x87, 'VYUY', 1, 1)):
            output(fmt, 2)
            pk = b64read(qt, DRAM + wy + at * 2, 3840)
            c = pk[1 - yc::2]
            check('ISP output: ' + name,
                  pk[yc::2] == luma and
                  (c[0::2], c[1::2]) == (nv12[uv::2], nv12[1 - uv::2]), True)

        # VIF's write DMA: raw frames into queued buffers
        raw, wr = riu(0x1358, 0), 0x1900000
        ints = riu(0x130C, 0)
        step = 0x400000

        def push(ch, i, pitch, width, height=1080):
            at = wr + i * step
            for reg, v in ((3, height), (4, pitch), (5, width),
                           (6, at >> 4 & 0xFFFF), (7, at >> 20),
                           (0x17, 0x40 + i), (0, 0x11)):
                qt.writew(raw + (ch * 0x20 + reg) * 4, v)

        def info(sel, ch=0):
            qt.writew(raw + (ch * 0x20 + 0x0C) * 4, sel << 8)
            return (qt.readw(raw + (ch * 0x20 + 0x0E) * 4) |
                    qt.readw(raw + (ch * 0x20 + 0x0F) * 4) << 16)

        def finished(ch=0):
            """(address, id, how many) of the oldest finished frame"""
            r = [qt.readw(raw + (ch * 0x20 + 0x1A + i) * 4) for i in range(6)]
            if not r[4] & 0x8000 and not r[5] & 0x80:
                return ()
            return ((r[0] | r[1] << 16) << 4, r[4] & 0xFF, r[5] >> 4 & 7)

        def unpack(data, bits):
            v = int.from_bytes(data, 'little')
            return [v >> i * bits & (1 << bits) - 1
                    for i in range(len(data) * 8 // bits)]

        qt.writew(riu(0x1350, 0), 2)
        push(0, 1, 240, 1920)
        push(0, 0, 240, 1920)
        check('VIF DMA: without the queue the last push counts',
              (info(1) & 7, info(5) << 4), (1, wr))
        for n in range(2):
            qt.writel(DRAM + wr, 0xAAAAAAAA)
            qt.step(100 * 1000000)
            check('VIF DMA: and serves every frame', (
                info(1) & 7, qt.readl(DRAM + wr) != 0xAAAAAAAA), (1, True))
        qt.writew(raw, 0x29)
        qt.writew(raw + 4, 0xD0)
        push(0, 0, 240, 1920)
        check('VIF DMA: one buffer waits', info(1) & 7, 1)
        check('VIF DMA: at its address', info(5) << 4, wr)
        qt.step(100 * 1000000)
        check('VIF DMA: and is taken', info(1) & 7, 0)
        check('VIF DMA: idle', info(0x12), 1)
        check('VIF DMA: the frame that finished', finished(), (wr, 0x40, 1))
        check('VIF DMA: frame start and end', (
            qt.readw(ints + 0x20 * 4) & 1, qt.readw(ints + 0x25 * 4) & 1),
            (1, 1))
        check('VIF DMA: masked by its group alone',
              (qt.writew(ints, 0xFFFE), qt.writew(ints + 4 * 4, 0xFFFF),
               qt.writew(ints + 0x14 * 4, 0xFFFF), intc_raw(qt, 52))[-1], 1)

        def samples(y, base=wr, bits=16):
            row = 1920 * bits // 8
            return unpack(b64read(qt, DRAM + base + y * row, row), bits)

        even, odd = samples(400), samples(401)
        check('raw picture: 12 bits at the top of 16',
              max(even) > 0x1000 and not any(v & 15 for v in even + odd), True)
        check('raw picture: rows of B G and of G R',
              even[0::2] != even[1::2] and even[1::2] != odd[1::2], True)
        qt.writel(DRAM + wr, 0xAAAAAAAA)
        qt.step(100 * 1000000)
        check('raw picture: none without a buffer', qt.readl(DRAM + wr),
              0xAAAAAAAA)
        for n, (fmt, bits, width) in enumerate(((5, 10, 480), (3, 12, 1920),
                                                (0, 8, 1920)), 1):
            qt.writew(riu(0x1350, 0), fmt)
            push(0, n, 1920 * bits // 128, width)
            qt.step(100 * 1000000)
            check('raw picture: the same in %d bits' % bits,
                  samples(400, wr + n * step, bits) ==
                  [v >> 16 - bits for v in even], True)
        check('VIF DMA: four finished', finished(), (wr, 0x40, 4))
        qt.writew(raw + 0x0C * 4, 0x80)
        check('VIF DMA: the next after a pop', finished(),
              (wr + step, 0x41, 3))
        qt.writew(raw, 0x21)
        check('VIF DMA: none after a clear', finished(), ())
        for n in range(3):
            push(0, n, 120, 1920)
        check('VIF DMA: three wait', info(1) & 7, 3)
        qt.writew(raw, 9)
        check('VIF DMA: and are dropped', info(1) & 7, 0)
        qt.writew(raw, 0)

        # the ISP's read DMA: the picture again, from memory
        def frame(w, h, *regs):
            port0(w, h)
            for a, v in regs:
                qt.writew(a, v)
            qt.step(100 * 1000000)
            return [b64read(qt, DRAM + ya + y * w, w) for y in (0, h // 2)]

        rd = riu(0x1368, 0)
        qt.writew(riu(0x1350, 0), 3)
        push(0, 0, 180, 1920)
        live = frame(960, 540)
        port0(960, 540)
        qt.writew(isp + 0x10 * 4, 2)
        for a in (DRAM + ya, DRAM + ya + 270 * 960):
            qt.writel(a, 0)
        qt.step(100 * 1000000)
        check('ISP from memory: the sensor does not start it',
              qt.readl(DRAM + ya + 270 * 960), 0)
        qt.writew(riu(0x1364, 0), 3)
        qt.writew(isp + 0x58 * 4, 0xFFFF)
        for reg, v in ((3, 1080), (4, 180), (5, 1920), (6, wr >> 4 & 0xFFFF),
                       (7, wr >> 20), (0, 0x101)):
            qt.writew(rd + reg * 4, v)
        check('ISP from memory: takes its time',
              qt.readw(isp + 0x5C * 4) & 0x4000, 0)
        qt.step(20 * 1000000)
        check('ISP from memory: read done', qt.readw(isp + 0x5C * 4) & 0x4000,
              0x4000)
        again = [b64read(qt, DRAM + ya + y * 960, 960) for y in (0, 270)]
        check('ISP from memory: the same picture', again == live, True)
        qt.writew(isp + 0x10 * 4, 0)

        # the loader of the ISP's tables
        ml, tab = riu(0x130D, 0), 0x1800000
        for i in range(8):
            qt.writel(DRAM + tab + 4 * i, 0x01010101 * i + 0x100)
        qt.writew(isp + (0x80 + 0x52) * 4, 0xFFFF)
        for reg, v in ((0x0B, 0x201), (0, 0x0403), (1, 7), (2, 16),
                       (3, tab >> 4 & 0xFFFF), (4, tab >> 20), (9, 1),
                       (0, 0x0303), (5, 18)):
            qt.writew(ml + reg * 4, v)
        check('table loader: waits for its start',
              qt.readw(isp + (0x80 + 0x60) * 4) & 0x8000, 0)
        qt.writew(ml + 9 * 4, 2)
        check('table loader: busy', qt.readw(ml + 0x0A * 4) & 2, 2)
        qt.step(1000000)
        check('table loader: done', (
            qt.readw(ml + 0x0A * 4) & 2,
            qt.readw(isp + (0x80 + 0x60) * 4) & 0x8000), (0, 0x8000))
        qt.writew(ml + 9 * 4, 4)
        check('table loader: the table reads back', (
            qt.readw(ml + 6 * 4), qt.readw(ml + 7 * 4)), (0x0302, 0x0202))

        # crops: a port's part of the stream is the same picture's part
        crop = riu(0x1219, 0)

        def window(base, on, x, w, y, h):
            return [(crop + (base + i) * 4, v) for i, v in
                    enumerate((on, 1920, 1080, x, w, y, h))]

        whole = frame(960, 540)
        part = frame(480, 270, *window(0, 1, 960, 960, 0, 540))
        check('SCL: port 0 crops', part[0] == whole[0][480:] and
              part[1] != whole[1][480:], True)
        check('SCL: and does not when off', frame(
              960, 540, *window(0, 0, 960, 960, 0, 540)) == whole, True)

        # the DIP, port 2's scaler: the stream, then memory to memory
        dtop, dip, dsc = riu(0x123A, 0), riu(0x123B, 0), riu(0x123C, 0)
        dy, dc = 0x1480000, 0x14C0000

        def dip_out(w, h, fmt=0x30):
            for reg, v in ((0x01, fmt), (0x10, dy >> 4 & 0xFFFF),
                           (0x11, dy >> 20), (0x20, dc >> 4 & 0xFFFF),
                           (0x21, dc >> 20), (0x1F, w + 15 & ~15), (0x2F, h),
                           (0x3F, w + 15 & ~15)):
                qt.writew(dip + reg * 4, v)
            qt.writew(dsc + 0x24 * 4, w)

        qt.writew(scl + 3 * 4, 0x8000)
        qt.writew(dtop + 0x7C * 4, 0x8000)
        dip_out(960, 540)
        qt.writew(dtop + 0x33 * 4, 1)
        qt.step(100 * 1000000)
        check("DIP: the ISP's stream", b64read(qt, DRAM + dy, 960) == whole[0],
              True)
        check('DIP: its output disarms', qt.readw(dtop + 0x33 * 4), 0)
        for i, v in enumerate((3, 961, 1920, 541, 1080)):
            qt.writew(dtop + (0x60 + i) * 4, v)
        dip_out(480, 270)
        qt.writew(dtop + 0x33 * 4, 1)
        qt.step(100 * 1000000)
        check('DIP: cropped', b64read(qt, DRAM + dy, 480) == whole[1][480:],
              True)
        for i, v in enumerate((3, 1, 960, 1, 540)):
            qt.writew(dtop + (0x60 + i) * 4, v)
        for a, v in window(8, 1, 960, 960, 540, 540):
            qt.writew(a, v)
        qt.writew(riu(0x1211, 0x22), 960)
        qt.writew(riu(0x1211, 0x23), 540)
        qt.writew(scl + 3 * 4, 0)
        qt.writel(DRAM + dy, 0)
        qt.writew(dtop + 0x33 * 4, 1)
        qt.step(100 * 1000000)
        check('DIP: cropped before it, in two levels',
              b64read(qt, DRAM + dy, 480) == whole[1][480:], True)
        qt.writew(scl + 3 * 4, 0x8000)
        qt.writew(dtop + 0x60 * 4, 0)
        qt.writew(dtop + 0x7C * 4, 0)
        qt.writew(dtop + 0x33 * 4, 1)
        qt.step(100 * 1000000)
        check('DIP: no stream with the input at memory',
              qt.readw(dtop + 0x33 * 4), 1)
        qt.writew(dtop + 0x33 * 4, 0)

        src = 0x1500000
        for i in range(0, 64 * 48, 4):
            qt.writel(DRAM + src + i, (i * 0x01010101 + 0x03020100) & 0x7F7F7F7F)

        def memory(w, h, fmt, *regs):
            qt.writew(dip + 0x59 * 4, 1)
            qt.writew(dip + 0x69 * 4, 1)
            for reg, v in ((0x7D, 0xC0), (0x78, src >> 4 & 0xFFFF),
                           (0x79, src >> 20),
                           (0x7A, src + 64 * 32 >> 4 & 0xFFFF),
                           (0x7B, src + 64 * 32 >> 20), (0x27, 64), (0x37, 32),
                           (0x74, 64), (0x02, 0), (0x0B, 0)) + regs:
                qt.writew(dip + reg * 4, v)
            dip_out(w, h, fmt)
            qt.writew(dtop + 0x33 * 4, 1)
            qt.writew(dip + 0x7C * 4, 0x8000)
            qt.step(10 * 1000000)
            return qt.readw(dip + 0x5A * 4) & 1

        line = b64read(qt, DRAM + src, 64)
        uv = b64read(qt, DRAM + src + 64 * 32, 64)
        qt.writew(dip + 0x58 * 4, 0xFE)
        check('DIP: memory to memory, done', memory(64, 32, 0x30), 1)
        check('DIP: on SPI 95', intc_raw(qt, 63), 1)
        check("DIP: the queue's flag", qt.readw(dip + 0x6A * 4) & 1, 1)
        qt.writew(dip + 0x59 * 4, 1)
        check("DIP: the CPU's clear", intc_raw(qt, 63), 0)
        check('DIP: leaves the other flag', qt.readw(dip + 0x6A * 4) & 1, 1)
        check('DIP: the picture', b64read(qt, DRAM + dy, 64) == line and
              b64read(qt, DRAM + dc, 64) == uv, True)
        memory(56, 32, 0x30)
        check('DIP: a width of 56 is not stretched to 64',
              b64read(qt, DRAM + dy, 56) ==
              bytes(line[x * 64 // 56] for x in range(56)), True)
        memory(64, 32, 0x30, (0x0B, 0x200))
        check('DIP: a mirror swaps the chroma pair as well',
              b64read(qt, DRAM + dc, 64) == uv[::-1], True)
        memory(64, 32, 0x30, (0x0B, 0x200), (0x02, 0x4000))
        check('DIP: until told to swap it back',
              b64read(qt, DRAM + dc, 2) == uv[62:], True)
        memory(64, 32, 0)
        got = b64read(qt, DRAM + dy, 128)
        check('DIP: to YUYV', got[0::2] == line and got[1::2] == uv, True)
        qt.writew(dtop + 0x7C * 4, 0x8000)

        # OSD: a 16 x 8 window of a palette format, and a cover beside it
        canvas = 0x1180000
        for i in range(32):
            qt.writel(DRAM + canvas + 4 * i, 0x02020101)

        def palette(gop, index, argb):
            qt.writew(riu(gop, 3), argb & 0xFFFF)
            qt.writew(riu(gop, 4), argb >> 16)
            qt.writew(riu(gop, 5), 0x8000 | index)
            qt.writew(riu(gop, 5), 0x8100 | index)
            qt.writew(riu(gop, 5), 0x8000 | index)

        gwin = (0x0003, canvas >> 4 & 0xFFFF, canvas >> 20, 32, 47, 40, 47, 1)

        def picture(y, x, n=16):
            return b64read(qt, DRAM + ya + y * 640 + x, n)

        def colour(y, x):
            return b64read(qt, DRAM + ca + y // 2 * 640 + x, 2)

        palette(0x1231, 1, 0xFFFFFFFF)
        palette(0x1231, 2, 0xFF0000FF)
        for i, v in enumerate(gwin):
            qt.writew(riu(0x1232, i), v)
        for i, v in enumerate((1, 64, 80, 40, 48, 100 << 8 | 30, 200)):
            qt.writew(riu(0x122D, 8 + i), v)
        qt.writew(riu(0x121A, 0x60), 1)
        qt.writew(riu(0x121A, 0x6C), 1)
        port0(640, 360)
        qt.step(100 * 1000000)
        before = picture(40, 32)
        check('OSD: not on a port the GOP is not routed to',
              before == b'\xff\xff\x1d\x1d' * 4, False)
        check('OSD: a cover', picture(40, 63, 18)[1:17] == b'\x64' * 16 and
              picture(39, 64)[0] != 100 and picture(48, 64)[0] != 100, True)
        check('OSD: its colour, U then V', colour(40, 64), b'\xc8\x1e')
        qt.writew(riu(0x121A, 0x6C), 0)
        port0(640, 360)
        qt.step(100 * 1000000)
        check('OSD: a window of a palette format',
              picture(40, 32), b'\xff\xff\x1d\x1d' * 4)
        check('OSD: to its last line and no further',
              (picture(47, 32) == picture(40, 32),
               picture(48, 32) == picture(40, 32)), (True, False))
        check('OSD: colour of white and blue', b64read(
            qt, DRAM + ca + 20 * 640 + 32, 4), b'\x80\x80\xff\x6b')
        qt.writew(riu(0x1232, 0), 0)
        qt.writew(riu(0x122D, 8), 0)

        # the encoder: a program of value and register pairs, one job slot
        enc, prog, status, out = 0x1F34C800, 0x1200000, 0x1210000, 0x1300000
        dy, dc = 0x1500000, 0x1580000

        def fire(ref, h265, base=out, units=0x10000, cfg=0, what=0):
            port0(640, 360)
            qt.step(100 * 1000000)
            qt.writel(DRAM + status + 0x20, 0)
            ifado_prog(qt, prog, (
                (0x00A0, 360 << 16 | 640), (0x008C, ref),
                (0x00D4, cfg >> 4), (0x0300, what << 5),
                (0x1080, 2 if h265 else 0), (0x10A8, 0),
                (0x10BC, status >> 4), (0x0208, base >> 4),
                (0x020C, units - 1), (0x1254, 640 << 16 | 640),
                (0x1258, ya >> 4), (0x125C, ca >> 4),
                (0xB048, 1), (0xB078, 320 << 16 | 176),
                (0xB07C, 320 << 16 | 320), (0xB080, dy >> 4),
                (0xB084, dc >> 4)))
            qt.writel(enc + 0x08, prog >> 4)
            qt.writel(enc, 1)
            qt.step(20 * 1000000)
            return qt.readl(enc + 0x460)

        def stream():
            n = qt.readl(enc + 0x210) // 8
            return b64read(qt, DRAM + out, n)

        qt.writel(enc + 0x134, 1)
        check('VENC: the firmware boots', qt.readl(enc + 0x134) >> 4 & 1, 1)
        check('VENC: a frame done', fire(0, False), 1)
        check('VENC: on SPI 53', intc_raw(qt, 21), 1)
        check('VENC: register 0x8C of 0 is an IDR',
              [t for t in nal_types(stream()) if t in (1, 5, 7)][:2], [7, 5])
        a = b64read(qt, DRAM + ya + 90 * 640, 640)
        b = b64read(qt, DRAM + dy + 44 * 320, 320)
        check('VENC: the picture scaled down beside it',
              max(abs(b[x] - a[2 * x]) for x in range(320)) < 64 and
              len(set(b)) > 4, True)

        def ack():
            qt.writel(enc + 0x464, 0xFFFFFFFF)
            qt.step(5 * 1000000)

        def second(y, x, n):
            return b64read(qt, DRAM + dy + y * 320 + x, n)

        # the frame's own command list puts a window on what is encoded
        cfg, cmds = 0x1190000, 0x1191000
        palette(0x1683, 1, 0xFFFFFFFF)
        palette(0x1683, 2, 0xFF0000FF)
        regs = [(0x1684, i, v) for i, v in enumerate(gwin)]
        regs += [(0x1683, 0x30, 640), (0x1683, 0x48, 1)]
        for i, (bank, reg, v) in enumerate(regs):
            qt.writel(DRAM + cmds + 8 * i, v << 16 | 0xFFFF)
            qt.writel(DRAM + cmds + 8 * i + 4,
                      0x10 << 24 | (bank * 0x200 + reg * 4) >> 2)
        for i, v in enumerate((cmds >> 4, (cmds + 8 * len(regs)) >> 4)):
            qt.writew(DRAM + cfg + 0x106 + 4 * i, v & 0xFFFF)
            qt.writew(DRAM + cfg + 0x108 + 4 * i, v >> 16)
        ack()
        fire(0x55555555, False, cfg=cfg)
        check('OSD: on the picture that is encoded', second(20, 16, 8),
              b'\xff\x1d' * 4)
        check('OSD: the trigger serves one picture',
              qt.readw(riu(0x1683, 0x48)) & 1, 0)
        ack()
        fire(0x55555555, False)
        check('OSD: and the next one is without',
              second(20, 16, 8) == b'\xff\x1d' * 4, False)

        ack()
        check('VENC: and the interrupt clears', intc_raw(qt, 21), 0)
        fire(0x55555555, False)
        check('VENC: anything else a P frame',
              [t for t in nal_types(stream()) if t in (1, 5, 7)][:1], [1])
        ack()
        qt.writel(DRAM + dy, 0)
        qt.writel(DRAM + out, 0xAAAAAAAA)
        check('VENC: the smaller picture alone, done',
              fire(0x55555555, False, 0, 1, 0, 2), 1)
        check('VENC: is written, and no stream', (
            qt.readl(DRAM + dy) != 0, qt.readl(enc + 0x210),
            qt.readl(DRAM + out)), (True, 0, 0xAAAAAAAA))
        ack()
        fire(0, True)
        whole = stream()
        check('VENC: H.265, its parameter sets and an IDR',
              [t for t in nal_types(whole, True) if t in (19, 20, 32, 33, 34)
               ][:3], [32, 33, 34])
        ack()

        check('VENC: a buffer that is full, bit 5',
              fire(0, True, out, 4), 0x20)
        check('VENC: with the bytes it took', qt.readl(enc + 0x210), 64 * 8)
        got = stream()
        qt.writel(enc + 0x464, 0xFFFFFFFF)
        qt.writel(enc + 0x208, (out >> 4) + 0x100)
        qt.writel(enc + 0x20C, 0xFFFF)
        qt.writel(enc + 0x204, 1)
        qt.step(5 * 1000000)
        check('VENC: goes on in the next one', qt.readl(enc + 0x460), 1)
        check('VENC: which holds the rest',
              nal_types(got + b64read(qt, DRAM + out + 0x1000,
                                      qt.readl(enc + 0x210) // 8), True)[:3],
              [32, 33, 34])
    finally:
        qt.close()


def test_guest_limits(qemu, tmp):
    print('what a guest or an image cannot do to the host')
    path = os.path.join(tmp, 'i3-lim.bin')
    make_i3_image(path)
    qt = QTest(qemu, 'msc313e,flash-file=' + path, [])
    try:
        ive = ((0x00, 0, 0xFFFF, 0xFFFF, 'a 65536-square picture'),
               (0x00, 0, 0xFFFF, 0, 'a 65536-wide picture'),
               (0x01, 0, 0, 4, 'colour conversion one pixel wide'))
        for op, mode, w, h, name in ive:
            qt.writew(IVE1 + 0x04 * 4, op | mode << 8)
            qt.writew(IVE1 + 0x05 * 4, 0)
            qt.writew(IVE1 + 0x06 * 4, w)
            qt.writew(IVE1 + 0x07 * 4, h)
            qt.writew(IVE0, 1)
            check('IVE: ' + name + ' is refused',
                  qt.readw(IVE0 + 0x40 * 4), 0)
        qt.writew(IVE1 + 0x04 * 4, 0x15 | 30 << 8)
        qt.writew(IVE1 + 0x06 * 4, 63)
        qt.writew(IVE1 + 0x07 * 4, 63)
        qt.writew(IVE0, 1)
        check('IVE: an absurd SAD block mode', qt.proc.poll() is None, True)
    finally:
        qt.close()
    bad = os.path.join(tmp, 'nand-bad.bin')
    with open(bad, 'wb') as f:
        f.write(b'MSTARSEMIUSFDCIS' + bytes(0x10000 - 16))
    p = subprocess.run([qemu, '-M', 'ssc337,flash-file=' + bad, '-display',
                        'none', '-nodefaults', '-S'], capture_output=True,
                       timeout=30)
    check('NAND: a zero geometry is an error, not a crash', p.returncode, 1)
    boot = os.path.join(tmp, 'boot.bin')
    with open(boot, 'wb') as f:
        f.write(bytes(4096))
    tool = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..',
                        'tools', 'sstar-nand-image.py')
    p = subprocess.run([sys.executable, '-I', tool,
                        os.path.join(tmp, 'o.nand'), boot, '--bad', '0'],
                       capture_output=True, timeout=30)
    check('NAND tool: a bad block under an image is refused',
          p.returncode != 0, True)
    i6 = i6_image(tmp, 'i6lim.bin')
    out = hmp(qemu, ['-M', 'ssc338q,flash-file=' + i6, '-machine',
                     'accel=qtest', '-S'],
              ['migrate file:' + bad + '.mig', 'info migrate'])
    check('Wave5: migration is refused, not lossy',
          'sstar-wave5' in out, True)


def test_i6e_ring(qemu, tmp):
    print('infinity6e scaler ring: what the MMU maps, and who reads it')
    path = i6_image(tmp, 'i6r.bin')
    mmu = riu(0x1013, 0)
    w, h, ya = 1280, 736, 0x30100000
    ca = ya + w * h
    guard = 0x1000000

    def map_pages(qt, pages):
        qt.writew(mmu + 0x50 * 4, 0x0610)
        qt.writew(mmu + 0x50 * 4, 0x0601)
        for i, pa in enumerate(pages):
            qt.writew(mmu + 0x51 * 4, 0x8000 | ((ya >> 17) + i) & 0x3FF)
            qt.writew(mmu + 0x52 * 4, pa)
            qt.writew(mmu + 0x5B * 4, 1)

    def frame(qt):
        dma, stride = riu(0x1213, 0), riu(0x1215, 0)
        qt.writew(dma + 0x08 * 4, (ya >> 3) & 0xFFFF)
        qt.writew(dma + 0x09 * 4, ya >> 19)
        qt.writew(dma + 0x10 * 4, (ca >> 3) & 0xFFFF)
        qt.writew(dma + 0x11 * 4, ca >> 19)
        qt.writew(stride + 0x54 * 4, w)
        isp = riu(0x1302, 0)
        qt.writew(isp + 0x28 * 4, 0)
        qt.writew(isp, 1)
        qt.step(200 * 1000000)

    qt = QTest(qemu, 'ssc338q,flash-file=' + path, [])
    try:
        map_pages(qt, range(0x80, 0x80 + 12))
        qt.writel(DRAM + guard, 0xAAAAAAAA)
        frame(qt)
        check('a whole buffer is written',
              qt.readl(DRAM + guard) != 0xAAAAAAAA, True)
    finally:
        qt.close()
    qt = QTest(qemu, 'ssc338q,flash-file=' + path, [])
    try:
        # the pages wrap, as a ring's few lines do: nothing unmapped
        map_pages(qt, [0x80, 0x81, 0x82] * 4)
        qt.writel(DRAM + guard, 0xAAAAAAAA)
        frame(qt)
        check('a ring that wraps is not written',
              qt.readl(DRAM + guard), 0xAAAAAAAA)

        def jpe_size(y, c):
            qt.writew(jpe + 0x06 * 4, (y >> 8) & 0xFFFF)
            qt.writew(jpe + 0x07 * 4, y >> 24)
            qt.writew(jpe + 0x0A * 4, (c >> 8) & 0xFFFF)
            qt.writew(jpe + 0x0B * 4, c >> 24)
            qt.writew(jpe + 0x1D * 4, 0xFF)
            qt.writew(jpe + 0x00 * 4, 3)
            qt.step(300 * 1000000)
            check('the JPE got a picture', qt.readw(jpe + 0x1E * 4) & 1, 1)
            return (qt.readw(jpe + 0x44 * 4) |
                    qt.readw(jpe + 0x45 * 4) << 16) - out
        jpe = 0x1F2C4000
        qt.writew(jpe + 0x01 * 4, 1280)
        qt.writew(jpe + 0x02 * 4, 720)
        qt.writew(jpe + 0x5E * 4, 0x5050)
        out, end = 0x2000000 >> 2, 0x20FFFFF >> 2
        for addr, name in ((out, 0), (end, 1)):
            qt.writew(jpe + 0x3C * 4, addr & 0xFFFF)
            qt.writew(jpe + 0x3D * 4, addr >> 16 | name << 14)
            qt.writew(jpe + 0x3E * 4, 1)
        qt.writew(jpe + 0x22 * 4, 0xFE)
        flat = jpe_size(0x300000, 0x400000)
        scene = jpe_size(ya, ca)
        check('the scene, not the ring\'s flat memory (%d > %d)' % (scene, flat),
              scene > flat * 3 / 2, True)
        # a realtime bind (majestic's snapshot channel): 0x5F bit 14, the
        # scaler feeding the engine with the source left at 0, which is DRAM
        zero = jpe_size(0, 0)
        qt.writew(jpe + 0x5F * 4, 0x4000)
        rt = jpe_size(0, 0)
        check('a realtime bind takes the scaler\'s picture (%d)' % rt,
              rt, scene)
        check('not DRAM at 0 (%d)' % zero, rt != zero, True)
        # packed 4:2:2, as the driver starts it on this path
        qt.writew(jpe + 0x1D * 4, 0xFF)
        qt.writew(jpe + 0x00 * 4, 0x0B)
        qt.step(300 * 1000000)
        check('and as 4:2:2', qt.readw(jpe + 0x1E * 4) & 3, 1)
        qt.writew(jpe + 0x5F * 4, 0)
        qt.writew(jpe + 0x01 * 4, 1)
        qt.writew(jpe + 0x1D * 4, 0xFF)
        qt.writew(jpe + 0x00 * 4, 3)
        qt.step(300 * 1000000)
        check('a picture one pixel wide', qt.proc.poll() is None, True)
        # one row from the ring: no chroma row to convert
        qt.writew(jpe + 0x01 * 4, 1280)
        qt.writew(jpe + 0x02 * 4, 1)
        jpe_size(ya, ca)
        check('a ring picture one row high', qt.proc.poll() is None, True)
    finally:
        qt.close()
    # A realtime bind with no scaler buffer programmed anywhere: each
    # snapshot is the scaler's picture of its frame, not the first one's.
    mon = os.path.join(tmp, 'rt-mon.sock')
    qt = QTest(qemu, 'ssc338q,flash-file=' + path,
               ['-monitor', 'unix:%s,server=on,wait=off' % mon])
    try:
        jpe = 0x1F2C4000

        def light(level):
            m = socket.socket(socket.AF_UNIX)
            m.connect(mon)
            m.settimeout(5)
            m.recv(4096)
            m.sendall(b'qom-set /machine/isp light %d\n' % level)
            time.sleep(0.3)
            m.close()

        def realtime_snapshot():
            isp = riu(0x1302, 0)
            qt.writew(isp + 0x28 * 4, 0)
            qt.writew(isp, 1)
            qt.step(200 * 1000000)
            qt.writew(jpe + 0x1D * 4, 0xFF)
            qt.writew(jpe + 0x00 * 4, 3)
            qt.step(300 * 1000000)
            check('a realtime picture', qt.readw(jpe + 0x1E * 4) & 1, 1)
            return (qt.readw(jpe + 0x44 * 4) |
                    qt.readw(jpe + 0x45 * 4) << 16) - out
        qt.writew(jpe + 0x01 * 4, 1280)
        qt.writew(jpe + 0x02 * 4, 720)
        qt.writew(jpe + 0x5E * 4, 0x5050)
        qt.writew(jpe + 0x5F * 4, 0x4000)
        out, end = 0x2000000 >> 2, 0x20FFFFF >> 2
        for addr, name in ((out, 0), (end, 1)):
            qt.writew(jpe + 0x3C * 4, addr & 0xFFFF)
            qt.writew(jpe + 0x3D * 4, addr >> 16 | name << 14)
            qt.writew(jpe + 0x3E * 4, 1)
        qt.writew(jpe + 0x22 * 4, 0xFE)
        lit = realtime_snapshot()
        light(1)
        dark = realtime_snapshot()
        check('the next snapshot is the next frame\'s (%d, then %d in the '
              'dark)' % (lit, dark), dark < lit, True)
    finally:
        qt.close()
    qt = QTest(qemu, 'ssc338q,flash-file=' + path, [])
    try:
        # the same with the pages past the first few not mapped at all
        map_pages(qt, [0x80, 0x81, 0x82])
        qt.writel(DRAM + guard, 0xAAAAAAAA)
        frame(qt)
        check('a ring with pages missing is not written',
              qt.readl(DRAM + guard), 0xAAAAAAAA)
    finally:
        qt.close()


def test_i6_stats_audio(qemu, tmp):
    print('infinity6 family: the AE grid, frame done, audio units')
    path = i6_image(tmp, 'i6s.bin')
    qt = QTest(qemu, 'ssc377,flash-file=' + path, [])
    try:
        st = riu(0x131B, 0)
        base = 0x1000000
        qt.writew(st + 0x02 * 4, 1)
        qt.writew(st + 0x08 * 4, (base >> 4) & 0xFFFF)
        qt.writew(st + 0x09 * 4, base >> 20)
        last = DRAM + base + (32 * 32 - 1) * 4
        beyond = DRAM + base + 32 * 32 * 4
        qt.writel(last, 0xAAAAAAAA)
        qt.writel(beyond, 0xAAAAAAAA)
        isp = riu(0x1302, 0)
        qt.writew(isp + 0x28 * 4, 0)
        qt.writew(isp, 1)
        qt.step(100 * 1000000)
        check('AE: the 32 x 32 grid reaches its last block',
              qt.readl(last) != 0xAAAAAAAA, True)
        check('AE: and stops there', qt.readl(beyond), 0xAAAAAAAA)
    finally:
        qt.close()
    qt = QTest(qemu, 'ssc377,flash-file=' + path, [])
    try:
        isp = riu(0x1302, 0)
        qt.writew(isp + 0x28 * 4, 0)
        qt.writew(isp, 1)
        qt.step(100 * 1000000)
        check('infinity6c ISP: frame done and its arming, HalIspIsr',
              (qt.readw(isp + 0x2B * 4) >> 9) & 3, 3)
        bach = riu(0x1502, 0)
        qt.writew(bach + (0x94 >> 1) * 4, 0x10)
        qt.writew(bach + (0x96 >> 1) * 4, 0x100)
        qt.writew(bach + (0x92 >> 1) * 4, 0x8000)
        qt.step(100 * 1000000)
        tone = [qt.readw(DRAM + 0x100000 + i) for i in (4, 6, 8, 10)]
        check('audio: 16-byte units, the ring where the driver put it',
              tone != [0, 0, 0, 0], True)
        check('audio: not at twice the address',
              qt.readl(DRAM + 0x200000 + 8), 0)
        check('audio: two interleaved channels', tone[0], tone[1])
        check('audio: and the next sample differs', tone[2] != tone[0], True)
    finally:
        qt.close()
    qt = QTest(qemu, 'ssc337,flash-file=' + path, [])
    try:
        bach = riu(0x1502, 0)
        qt.writew(bach + (0x94 >> 1) * 4, 0x20)
        qt.writew(bach + (0x96 >> 1) * 4, 0x200)
        qt.writew(bach + (0x92 >> 1) * 4, 0x8000)
        qt.step(100 * 1000000)
        check('audio: 8-byte units elsewhere',
              qt.readl(DRAM + 0x100000 + 8) != 0, True)
    finally:
        qt.close()


def test_i6b0_media(qemu, tmp):
    print('infinity6b0 media: the frame mi_vpe counts')
    path = i6_image(tmp, 'i6b.bin')
    qt = QTest(qemu, 'ssc337,flash-file=' + path, [])
    try:
        isp = riu(0x1302, 0)
        qt.writew(isp + 0x28 * 4, 0)
        qt.writew(isp, 1)
        qt.step(50 * 1000000)
        # HalIspCheckIrqMapTable: without it mi_vpe drops a realtime channel
        check('ISP: group 0 bit 1, _MI_VPE_IspIsr\'s frame count',
              (qt.readw(isp + 0x2B * 4) >> 1) & 1, 1)
    finally:
        qt.close()


def test_i6b0_audio_out(qemu, tmp):
    print('infinity6b0 audio out: mi_ao\'s reader (mhal HalAudDma*, DMA 1)')
    path = i6_image(tmp, 'i6o.bin')
    qt = QTest(qemu, 'ssc337,flash-file=' + path, [])
    try:
        # msys_dma_fill: a pattern fill on BDMA1, banks 0x100220 on this die
        b1 = riu(0x1002, 0x10)
        qt.writew(riu(0x1009, 0x54 + 2), 0)     # unmask MS_IRQ 32-47
        qt.writew(b1 + 0x02 * 4, 0x0004)        # memory fill -> MIU0
        qt.writew(b1 + 0x03 * 4, 0x0002)        # interrupt enable
        qt.writew(b1 + 0x06 * 4, 0x0000)
        qt.writew(b1 + 0x07 * 4, 0x0010)        # bus 0x100000
        qt.writew(b1 + 0x08 * 4, 0x40)
        qt.writew(b1 + 0x09 * 4, 0)
        qt.writew(b1 + 0x0A * 4, 0xA5A5)
        qt.writew(b1 + 0x0B * 4, 0xA5A5)
        qt.writew(b1 + 0x00 * 4, 1)
        check('BDMA1 0x10 registers on: the fill lands',
              qt.readl(DRAM + 0x100000 + 0x3C), 0xA5A5A5A5)
        check('and raises BdmaIsr, SPI 73',
              (qt.readw(b1 + 0x01 * 4) & 8, intc_raw(qt, 41)), (8, 1))
        qt.writew(b1 + 0x01 * 4, 0x1C)
        check('cleared: low', intc_raw(qt, 41), 0)

        bach = riu(0x1502, 0)
        ctl0, rd, flags = bach + 0x40 * 4, bach + 0x41 * 4, bach + 0x48 * 4

        def level():
            qt.writew(rd, qt.readw(rd) | 0x1000)
            v = qt.readw(bach + 0x47 * 4)
            qt.writew(rd, qt.readw(rd) & ~0x1000)
            return v

        def trig(units):
            qt.writew(bach + 0x44 * 4, units)   # what the CPU added
            qt.writew(rd, qt.readw(rd) ^ 0x2000)

        qt.writew(bach + 0x01 * 4, 0 << 4)      # reader 8 kHz
        qt.writew(bach + 0x77 * 4, 0xE000)      # mono, as the camera has it
        qt.writew(rd, 0x4000)                   # HalAudDmaReset
        qt.writew(rd, 0x0000)
        qt.writew(bach + 0x42 * 4, 0x0022)      # MIU 0x110000
        qt.writew(bach + 0x43 * 4, 2048 // 8)
        qt.writew(bach + 0x46 * 4, (2048 - 512) // 8)
        check('idle: RD_UNDERRUN, and RD_OVERRUN against a zero threshold',
              qt.readw(flags) & 0x1C, 0x0C)
        trig(2048 // 8)
        check('TRIG adds 0x88 to the level', level(), 256)
        qt.writew(ctl0, 0x0100)                 # RD_EMPTY clear pulse
        qt.writew(ctl0, 0x0000)
        qt.writew(ctl0, 0x2400 | 0x0002)        # UNDERRUN, EMPTY; enable
        qt.writew(rd, qt.readw(rd) | 0x8000)
        qt.step(20 * 10 ** 6)
        check('20 ms at 8 kHz mono: 320 bytes played', level(), 256 - 40)
        check('above the threshold: RD_OVERRUN only, low',
              (qt.readw(flags) & 0x1C, intc_raw(qt, 42)), (0x08, 0))
        qt.step(20 * 10 ** 6)
        check('under it: RD_UNDERRUN raises the line',
              (qt.readw(flags) & 0x1C, intc_raw(qt, 42)), (0x0C, 1))
        qt.writew(ctl0, qt.readw(ctl0) & ~0x2000)
        check('the ISR masks it: low', intc_raw(qt, 42), 0)
        qt.step(200 * 10 ** 6)
        check('run dry: RD_EMPTY latches and raises it',
              (qt.readw(flags) & 0x10, intc_raw(qt, 42)), (0x10, 1))
        qt.writew(ctl0, qt.readw(ctl0) | 0x0100)
        qt.writew(ctl0, qt.readw(ctl0) & ~0x0100)
        check('cleared while still dry: it latches again',
              qt.readw(flags) & 0x10, 0x10)
        qt.writew(bach + 0x01 * 4, 3 << 4)      # 16 kHz
        trig(1024 // 8)
        qt.writew(ctl0, qt.readw(ctl0) | 0x0100)
        qt.writew(ctl0, qt.readw(ctl0) & ~0x0100)
        check('refilled, then cleared: low',
              (qt.readw(flags) & 0x10, intc_raw(qt, 42)), (0, 0))
        qt.step(10 * 10 ** 6)
        check('16 kHz mono: 320 bytes in 10 ms', level(), 128 - 40)
        qt.writew(rd, qt.readw(rd) & ~0x8000)
        qt.step(50 * 10 ** 6)
        check('stopped: the level holds', level(), 128 - 40)
        qt.writew(rd, qt.readw(rd) | 0x4000)
        qt.writew(rd, qt.readw(rd) & ~0x4000)
        check('reset: the level is gone', level(), 0)

        # a clear pulse on a dry running reader, with nothing read after it
        qt.writew(ctl0, 0x0400 | 0x0002)        # EMPTY enabled only
        qt.writew(rd, qt.readw(rd) | 0x8000)
        qt.writew(ctl0, qt.readw(ctl0) | 0x0100)
        qt.writew(ctl0, qt.readw(ctl0) & ~0x0100)
        check('cleared while dry, no read after: the line is back up',
              intc_raw(qt, 42), 1)
        qt.writew(ctl0, 0)
        qt.writew(rd, 0x4000)
        qt.writew(rd, 0x0000)

        # set up in the other order: run and TRIG first, the size last
        qt.writew(bach + 0x43 * 4, 0)
        qt.writew(rd, 0x8000)
        trig(0)
        qt.writew(bach + 0x44 * 4, 512 // 8)
        qt.writew(rd, qt.readw(rd) ^ 0x2000)    # 512 bytes, but no buffer
        qt.writew(bach + 0x43 * 4, 2048 // 8)   # the size arrives
        trig(1024 // 8)
        qt.step(20 * 10 ** 6)
        check('size written last: it still drains (16 kHz, 640 bytes in '
              '20 ms)', level(), 128 - 80)
    finally:
        qt.close()
    qt = QTest(qemu, 'ssc338q,flash-file=' + path, [])
    try:
        b1 = riu(0x1002, 0x20)
        qt.writew(b1 + 0x02 * 4, 0x0004)
        qt.writew(b1 + 0x07 * 4, 0x0010)
        qt.writew(b1 + 0x08 * 4, 0x40)
        qt.writew(b1 + 0x0A * 4, 0x5A5A)
        qt.writew(b1 + 0x0B * 4, 0x5A5A)
        qt.writew(b1 + 0x00 * 4, 1)
        check('infinity6e keeps BDMA1 0x20 registers on',
              qt.readl(DRAM + 0x100000), 0x5A5A5A5A)
        bach = riu(0x1502, 0)
        qt.writew(bach + 0x47 * 4, 0x1234)
        qt.writew(bach + 0x41 * 4, 0x8000 | 0x2000)
        check('infinity6e: no reader, its registers are storage',
              (qt.readw(bach + 0x47 * 4), qt.readw(bach + 0x48 * 4) & 0x1C),
              (0x1234, 0))
    finally:
        qt.close()


def test_i6c_media(qemu, tmp):
    print('infinity6c media: CMDQ, MIU MMU, the Wave5 queue and results')
    path = i6_image(tmp, 'i6c.bin')
    wave = 0x1F34D000
    base = 0x3FF00000       # mem-base: the addresses the firmware is given
    dram = 0x22000000       # what the MMU maps it to, from the CPU
    src = 0x01100000        # absolute
    qt = QTest(qemu, 'ssc377,flash-file=' + path, [])
    try:
        # bit 28 would stall HAL_SCL_UTILITY_RegFire
        cmdq = riu(0x1120, 0)
        check('CMDQ: idle is bit 11 of the high half alone',
              qt.readw(cmdq + 0x45 * 4) & 0x1800, 0x0800)
        check('CMDQ: the twelfth engine is mapped',
              qt.readw(riu(0x1363, 0x45)) & 0x1800, 0x0800)
        # the MMU: bank 0x1659, regions in regs 5 and 6, init done bit 9
        mmu = riu(0x1659, 0)
        qt.writew(mmu, 0x0030)
        check('MMU: reset reports init done', (qt.readw(mmu) >> 9) & 1, 1)
        qt.writew(mmu, 0)
        qt.writew(mmu + 0x05 * 4, 1)        # 0x20000000 up
        qt.writew(mmu + 0x06 * 4, 0)
        for n in range(3):                  # 128 KiB pages
            qt.writew(mmu + 0x03 * 4, 0x100 + n)
            qt.writew(mmu + 0x02 * 4, 0x8000 | ((base >> 17) + n) & 0xFFF)
            qt.writew(mmu + 0x0A * 4, 3)
        qt.writew(mmu, (2 << 1) | 1)
        # boot; the queue's address is taken at INIT_VPU
        qt.writel(wave + 0x48, 0xBD40)
        qt.writel(wave + 0x16C, 0)
        qt.writel(wave + 0x100, 1)
        qt.writel(wave + 0x6C, 1)
        check('Wave5: running', qt.readl(wave + 0x04) != 0, True)

        def cmd(c, opt=0, inst=0):
            qt.writel(wave + 0x104, opt)
            qt.writel(wave + 0x110, inst)
            qt.writel(wave + 0x70, 1)
            qt.writel(wave + 0x100, c)
            qt.writel(wave + 0x38, 1)

        cmd(0x4000)
        check('Wave5: the version chagall.bin must match',
              qt.readl(wave + 0x118), 0x23121119)
        qt.writel(wave + 0x14C, 0x20000)    # the results' buffer
        cmd(0x0008)
        check('Wave5: a polled command raises no reason',
              qt.readl(wave + 0x4C), 0)
        qt.writel(wave + 0x11C, 64 << 16 | 64)
        qt.writel(wave + 0x130, 2 << 16)
        cmd(0x0200)
        for i in range(0, 64 * 96, 4):
            qt.writel(0x20000000 + src + i, 0x20406080)

        def page(n, fire):
            p = dram + n * 0x100
            for i in range(0, 0x100, 4):
                qt.writel(p + i, 0)
            qt.writel(p + 0x00, 0x0100)
            qt.writel(p + 0x04, 0x02)
            qt.writel(p + 0x18, 0x40000)
            qt.writel(p + 0x1C, 0x10000)
            qt.writel(p + 0x48, src)
            qt.writel(p + 0x4C, src + 64 * 64)
            qt.writel(p + 0x54, 64 << 16 | 64)
            qt.writel(p + 0xC0, fire)

        for n, fire in enumerate((0x55, 0x66)):
            page(n, fire)
            qt.writel(wave + 0x1F8, n + 1)
            qt.step(10 * 1000000)
            check('Wave5: queue page %d taken' % n, qt.readl(wave + 0x1F4),
                  n + 1)
            check('Wave5: done, bit 24 with the instance, not a bitmask',
                  qt.readl(wave + 0x1E8), 1 << 24)
            check('Wave5: the picture raises the encoder bit',
                  qt.readl(wave + 0x4C), 0x100)
            qt.writel(wave + 0x34, 0x100)
            qt.writel(wave + 0x3C, 1)
            dump = dram + 0x20000
            check('Wave5: results name the picture', qt.readl(dump), fire)
            check('Wave5: results carry no error bits', qt.readl(dump + 4), 0)
            check('Wave5: results succeed', qt.readl(dump + 8), 1)
            check('Wave5: results hold its bytes', qt.readl(dump + 0x4C) > 0,
                  True)
        check('Wave5: the stream is relative to mem-base, and starts a VPS',
              qt.readl(dram + 0x40000), 0x01000000)
    finally:
        qt.close()


def i6c_mmu(qt, pages):
    """infinity6c's MIU MMU: VPA region 1 in 128 KiB pages, VPA page
    0xFF8 + n (MIU 0x3FF00000 up) to the PA page pages[n]."""
    mmu = riu(0x1659, 0)
    qt.writew(mmu, 0)
    qt.writew(mmu + 0x05 * 4, 1)
    qt.writew(mmu + 0x06 * 4, 0)
    for n, pa in enumerate(pages):
        qt.writew(mmu + 0x03 * 4, pa)
        qt.writew(mmu + 0x02 * 4, 0x8000 | (0xFF8 + n))
        qt.writew(mmu + 0x0A * 4, 3)
    qt.writew(mmu, (2 << 1) | 1)


def test_i6c_bdma_mmu(qemu, tmp):
    print('infinity6c BDMA: MIU ports through the MIU MMU')
    path = i6_image(tmp, 'i6cb.bin')
    qt = QTest(qemu, 'ssc377,flash-file=' + path, [])
    try:
        i6c_mmu(qt, (0x100, 0x105))         # two pages, not adjacent
        for a in (0x22000000, 0x2201FF00, 0x220A0000, 0x3FF1FF00):
            qt.writel(a, 0)
        b = BDMA
        qt.writew(b + 0x0A * 4, 0x0323)
        qt.writew(b + 0x0B * 4, 0x0323)
        # a pattern fill (port 4) into MIU 0, across a VPA page boundary
        st = bdma_run(qt, 0, 0x0004, 0, 0x3FF1FF00, 0x200)
        check('BDMA: the fill completes', st & 8, 8)
        check('BDMA: the first page as the MMU maps it',
              qt.readl(0x2201FF00), 0x03230323)
        check('BDMA: the next page, mapped elsewhere',
              qt.readl(0x220A0000), 0x03230323)
        check('BDMA: nothing at the untranslated address',
              qt.readl(0x3FF1FF00), 0)
        # and a copy out of the VPA region, back to plain DRAM
        qt.writel(0x220A0004, 0x12345678)
        bdma_run(qt, 0, 0x0000, 0x3FF20004, 0x00300000, 4)
        check('BDMA: a copy reads through the MMU too',
              qt.readl(DRAM + 0x300000), 0x12345678)
        # a VPA page with no entry: nothing is behind it, nothing written
        # (all ones, 0xFFFF << 17, in the bits that reach DRAM)
        reset = DRAM + (0xFFFF << 17 & 0x07FFFFFF)
        qt.writel(reset, 0)
        qt.writel(0x3FF40000, 0)
        st = bdma_run(qt, 0, 0x0004, 0, 0x3FF40000, 0x100)
        check('BDMA: a fill into an unmapped page completes', st & 8, 8)
        check('BDMA: and lands nowhere, not at the untranslated address',
              qt.readl(0x3FF40000), 0)
        check('BDMA: nor where a reset entry would point',
              qt.readl(reset), 0)
    finally:
        qt.close()


def test_i6c_bdma_irq(qemu, tmp):
    print('infinity6c BDMA: the four channels on one interrupt, SPI 72')
    path = i6_image(tmp, 'i6ci.bin')
    qt = QTest(qemu, 'ssc377,flash-file=' + path, [])
    try:
        for ch in (0, 1, 2, 3):
            qt.writel(DRAM + 0x300000, 0)
            b = BDMA + ch * 0x80
            qt.writew(b + 0x0A * 4, 0x5A5A)
            qt.writew(b + 0x0B * 4, 0x5A5A)
            bdma_run(qt, ch, 0x0004, 0, 0x300000, 4, misc=2)
            # bdma_run clears done (bit 3); the interrupt is bit 2
            check('BDMA ch%d: done raises MS_IRQ 40 (SPI 72)' % ch,
                  intc_raw(qt, 40), 1)
            check('BDMA ch%d: not SPI 73, bdma1\'s' % ch, intc_raw(qt, 41), 0)
            qt.writew(b + 0x01 * 4, 4)
            check('BDMA ch%d: clearing bit 2 drops it' % ch,
                  intc_raw(qt, 40), 0)
    finally:
        qt.close()


def test_i6c_ispscl(qemu, tmp):
    print('infinity6c IspScl: VIF in realtime, the frame events on SPI 56')
    path = i6_image(tmp, 'i6cs.bin')
    qt = QTest(qemu, 'ssc377,flash-file=' + path, [])
    try:
        di = riu(0x130C, 0)
        check('the write DMA is off', qt.readw(riu(0x1358, 0)) & 1, 0)
        isp = riu(0x1302, 0)
        qt.writew(isp + 0x28 * 4, 0)
        qt.writew(isp, 1)
        qt.step(100 * 1000000)
        check('HalIspSclIsr group 1 (0x00): the frame\'s end',
              qt.readw(di + 0x03 * 4) & 1, 1)
        check('group 2 (0x04): its line-count hit',
              qt.readw(di + 0x07 * 4) & 1, 1)
        check('group 6 (0x14): its start', qt.readw(di + 0x17 * 4) & 1, 1)
        check('MS_IRQ 24, SPI 56, the "ispscl" node', intc_raw(qt, 24), 1)
        for g in (0x00, 0x04, 0x14):
            qt.writew(di + (g + 2) * 4, 0xFFFF)
        check('cleared, the line drops', intc_raw(qt, 24), 0)
        for g in (0x00, 0x04, 0x14):
            qt.writew(di + g * 4, 0xFFFF)
        qt.step(100 * 1000000)
        check('masked, it stays down', intc_raw(qt, 24), 0)
        for g in (0x00, 0x04, 0x14):
            qt.writew(di + (g + 2) * 4, 0xFFFF)
            qt.writew(di + g * 4, 0)
        qt.writew(riu(0x1358, 0), 1)        # write DMA on, no buffer queued
        qt.step(100 * 1000000)
        check('write DMA on, no buffer: the frame end all the same',
              qt.readw(di + 0x03 * 4) & 1, 1)
        check('and its start', qt.readw(di + 0x17 * 4) & 1, 1)
    finally:
        qt.close()


def test_i6c_jpe_mmu(qemu, tmp):
    print('infinity6c JPE: the output buffer through the MIU MMU')
    path = i6_image(tmp, 'i6cj.bin')
    jpe = riu(0x1232, 0)
    qt = QTest(qemu, 'ssc377,flash-file=' + path, [])
    try:
        i6c_mmu(qt, (0x100, 0x101))       # MIU 0x3FF00000 is the CPU's
                                          # 0x22000000
        for a in (0x22000000, 0x2200000C, 0x3FF00000, 0x3FF0000C):
            qt.writel(a, 0)
        out, end = 0x3FF00000 >> 4, (0x3FF00000 + 0x10000 - 1) >> 4
        qt.writew(jpe + 0x51 * 4, out & 0xFFFF)
        qt.writew(jpe + 0x52 * 4, out >> 16)
        qt.writew(jpe + 0x53 * 4, end & 0xFFFF)
        qt.writew(jpe + 0x54 * 4, end >> 16)
        qt.writew(jpe + 0x20 * 4, 0)
        qt.writew(jpe, 1)
        qt.step(100 * 1000000)
        check('JPE: frame done', qt.readw(jpe + 0x22 * 4) & 1, 1)
        check('JPE: the end-of-image marker where the MMU maps the buffer',
              qt.readw(0x2200000E), 0xD9FF)
        check('JPE: nothing at the untranslated address',
              qt.readl(0x3FF0000C), 0)
    finally:
        qt.close()


def test_i6c_jpe_queue(qemu, tmp):
    print('infinity6c JPE: a list waits for it, and its record in DRAM')
    path = i6_image(tmp, 'i6cw.bin')
    qt = QTest(qemu, 'ssc377,flash-file=' + path, [])
    try:
        mux, e = riu(0x1126, 0), riu(0x1127, 0)     # engines 4 and 5
        jpe = riu(0x1232, 0)
        target = riu(0x1033, 0x10)
        word = (target - RIU) // 4
        buf, out, rec = 0x300000, 0x320000, 0x310000
        qt.writel(DRAM + rec, 0)
        qt.write(DRAM + buf, struct.pack(
            '<8I', 0x1111 << 16 | 0xFFFF, 0x10 << 24 | word,
            0xFFFF & ~1, 0x20 << 24,
            0x2222 << 16 | 0xFFFF, 0x10 << 24 | word, 0, 0))
        qt.writew(mux + 0x60 * 4, 12)               # line 0 is JPE0_TRIG
        for reg, v in ((0x51, out), (0x53, out + 0xFFF0), (0x61, rec)):
            qt.writew(jpe + reg * 4, v >> 4 & 0xFFFF)
            qt.writew(jpe + (reg + 1) * 4, v >> 20)
        qt.writew(jpe + 0x60 * 4, 1)
        qt.writew(jpe + 0x28 * 4, 0)
        for reg, v in ((0x04, buf), (0x06, buf + 0xFF0)):
            qt.writew(e + reg * 4, v >> 4 & 0xFFFF)
            qt.writew(e + (reg + 1) * 4, v >> 20)
        qt.writew(e + 4, 1)
        qt.writew(e + 0x09 * 4, buf + 32 >> 20)
        qt.writew(e + 0x08 * 4, buf + 32 >> 4 & 0xFFFF)
        qt.step(1000000)
        check('CMDQ: a list stops at its wait for the JPE',
              qt.readw(target), 0x1111)
        qt.writew(jpe, 1)
        qt.step(100 * 1000000)
        check('CMDQ: and goes on at frame done', qt.readw(target), 0x2222)
        check('JPE: frame done and the size in the record',
              (qt.readl(DRAM + rec) & 1, qt.readl(DRAM + rec + 12)), (1, 16))
        # no header to copy: one flat MCU, Y 138 / 16, Cb 132 / 32, Cr 124 / 8
        src, qtab = 0x330000, 0x340000
        b64write(qt, DRAM + src, bytes([138] * 128 + [132, 124] * 32))
        b64write(qt, DRAM + qtab, bytes([16] * 64 + [32] * 64 + [8] * 64))
        for reg, v in ((0x08, src), (0x0A, src + 128), (0x41, qtab)):
            qt.writew(jpe + reg * 4, v >> 4 & 0xFFFF)
            qt.writew(jpe + (reg + 1) * 4, v >> 20)
        for reg, v in ((0x01, 16), (0x02, 8), (0x03, 1), (0x0C, 1), (0x0D, 1),
                       (0x0E, 0x24), (0x40, 1), (0x00, 1)):
            qt.writew(jpe + reg * 4, v)
        qt.step(100 * 1000000)
        check('JPE: a scan coded from the registers and the tables in memory',
              (b64read(qt, DRAM + out, 6), qt.readl(DRAM + rec + 12)),
              (bytes.fromhex('968a6667ffd9'), 6))
    finally:
        qt.close()


def test_i6c_cmdq_frame(qemu, tmp):
    print('infinity6c CMDQ: a scaler job takes a frame, not no time')
    path = i6_image(tmp, 'i6cf.bin')
    qt = QTest(qemu, 'ssc377,flash-file=' + path, [])
    try:
        e = riu(0x1120, 0)                          # engine 0, with its mux
        isp, line, scl = riu(0x1302, 0), riu(0x1304, 0x60), riu(0x1210, 0x20)
        target = riu(0x1033, 0x10)
        word = (target - RIU) // 4
        buf = 0x300000

        def job(n, v):
            """MI_SCL's end of a list: wait for the ISP, then for the ports"""
            qt.write(DRAM + buf + n * 32, struct.pack(
                '<8I', 0xFFFF & ~1, 0x20 << 24, 0xFFFF & ~2, 0x20 << 24,
                v << 16 | 0xFFFF, 0x10 << 24 | word, 0, 0))
            qt.writew(e + 0x09 * 4, buf + n * 32 + 32 >> 20)
            qt.writew(e + 0x08 * 4, buf + n * 32 + 32 >> 4 & 0xFFFF)

        for reg, v in ((0x04, buf), (0x06, buf + 0xFF0)):
            qt.writew(e + reg * 4, v >> 4 & 0xFFFF)
            qt.writew(e + (reg + 1) * 4, v >> 20)
        qt.writew(e + 0x60 * 4, 0x0703)     # ISP0_GP_INT2, SC_LV_TRIG0
        qt.writew(e + 4, 1)
        job(0, 0x1111)
        qt.step(1000000)
        check('CMDQ: nothing to wait for while no frames come',
              qt.readw(target), 0x1111)

        qt.writew(isp + 0x28 * 4, 0xEFFF)           # HalIspIsr's frame start
        qt.writew(line + 0x08, 0xFFFF)
        qt.writew(line, 0xFFBF)                     # event 0x400: bit 6
        qt.writew(scl + 4, 0x0400)
        qt.writew(scl, 0x00FB)
        job(1, 0x2222)
        qt.step(20 * 1000000)
        check('CMDQ: held in the middle of a frame', qt.readw(target), 0x1111)
        qt.step(30 * 1000000)
        check('CMDQ: on at its end', qt.readw(target), 0x2222)
        check('ISP: idle in the status', qt.readw(line + 0x0C) & 0x40, 0x40)

        qt.writew(line + 0x08, 0x0040)              # the scaler's is left
        check('ISP: and cleared', qt.readw(line + 0x0C) & 0x40, 0)
        job(2, 0x3333)
        qt.step(10 * 1000000)
        check('CMDQ: held by the ISP alone', qt.readw(target), 0x2222)
        qt.step(40 * 1000000)
        check('CMDQ: until the next frame', qt.readw(target), 0x3333)

        qt.writew(scl + 4, 0x0400)                  # the ISP's is left
        job(3, 0x4444)
        qt.step(1000000)
        check('CMDQ: held by the scaler alone', qt.readw(target), 0x3333)
        qt.writew(isp + 0x28 * 4, 0xFFFF)
        qt.step(100 * 1000000)
        check('CMDQ: let go when the frames stop', qt.readw(target), 0x4444)

        si = riu(0x1211, 0x40)
        check('SCL: masked, no interrupt', intc_raw(qt, 20), 0)
        check('SCL: the frame\'s start and end in the status',
              qt.readw(si + 0x09 * 4) & 5, 5)
        qt.writew(si + 0x03 * 4, 0xFEFA)            # as mi_scl leaves it
        check('SCL: MS_IRQ 20, SPI 52, the DTS\'s vpe', intc_raw(qt, 20), 1)
        qt.writew(si, 0x0001)
        check('SCL: the end alone keeps it up', intc_raw(qt, 20), 1)
        qt.writew(si, 0x0004)
        check('SCL: cleared', intc_raw(qt, 20), 0)
        qt.writew(isp + 0x28 * 4, 0xEFFF)
        qt.step(50 * 1000000)
        check('SCL: raised again by the next frame', intc_raw(qt, 20), 1)
    finally:
        qt.close()


def test_i6c_mmu_miss(qemu, tmp):
    print('infinity6c: a page with no MMU entry takes nothing')
    path = i6_image(tmp, 'i6cm.bin')
    qt = QTest(qemu, 'ssc377,flash-file=' + path, [])
    try:
        # VPA region 0, MIU 0 up, so that an untranslated address is DRAM:
        # 0x300000 is mapped to 0x2000000, the pages after it nowhere
        mmu = riu(0x1659, 0)
        qt.writew(mmu, 0)
        qt.writew(mmu + 0x05 * 4, 0)
        qt.writew(mmu + 0x06 * 4, 0)
        qt.writew(mmu + 0x03 * 4, 0x100)
        qt.writew(mmu + 0x02 * 4, 0x8000 | 0x18)
        qt.writew(mmu + 0x0A * 4, 3)
        qt.writew(mmu, (2 << 1) | 1)
        # CMDQ: a ring in an unmapped page is not fetched from DRAM instead
        e = riu(0x1126, 0)                  # engine 4
        buf, target = 0x360000, riu(0x1033, 0x10)
        old = qt.readw(target)
        qt.writel(DRAM + buf, 0x1234 << 16 | 0xFFFF)
        qt.writel(DRAM + buf + 4, 0x11 << 24 | (target - RIU) // 4)
        for reg, v in ((0x04, buf >> 4), (0x06, ((buf + 0x1000) >> 4) - 1)):
            qt.writew(e + reg * 4, v & 0xFFFF)
            qt.writew(e + (reg + 1) * 4, v >> 16)
        qt.writew(e + 0x01 * 4, 1)
        qt.writew(e + 0x09 * 4, (buf + 16) >> 20)
        qt.writew(e + 0x08 * 4, ((buf + 16) >> 4) & 0xFFFF)
        check('CMDQ: no command from an unmapped page', qt.readw(target), old)
        # the scaler: 1280x128 Y over a mapped page and a missing one
        scl = riu(0x1253, 0)
        ya, ca = 0x310000, 0x340000
        for a in (0x22010000, 0x20320000, 0x20340000):
            qt.writel(a, 0)
        qt.writew(scl + 0x02 * 4, 0x50)
        qt.writew(scl + 0x03 * 4, 128)
        qt.writew(scl + 0x05 * 4, 0x500)
        for n, a in ((0, ya), (0x20, ca)):
            qt.writew(scl + (n + 0x06) * 4, (a >> 4) & 0xFFFF)
            qt.writew(scl + (n + 0x07) * 4, a >> 20)
        qt.writew(scl, 0x10)
        check('SCL: the mapped page has its rows',
              qt.readl(0x22010000) != 0, True)
        check('SCL: the missing one lands nowhere', qt.readl(0x20320000), 0)
        check('SCL: nor the chroma', qt.readl(0x20340000), 0)
    finally:
        qt.close()


def test_i6c_scl_unset(qemu, tmp):
    print('infinity6c scaler: an output with no buffer set writes nothing')
    path = i6_image(tmp, 'i6cs.bin')
    qt = QTest(qemu, 'ssc377,flash-file=' + path, [])
    try:
        scl = riu(0x1253, 0)
        mark = 0xC0DEC0DE
        for a in (0x20000000, 0x20000500, 0x20300000):
            qt.writel(a, mark)
        qt.writew(scl + 0x02 * 4, 0x50)
        qt.writew(scl + 0x03 * 4, 16)
        qt.writew(scl + 0x05 * 4, 0x500)
        for n in (0x06, 0x07, 0x26, 0x27):
            qt.writew(scl + n * 4, 0)
        qt.writew(scl, 0x10)
        check('SCL: MIU 0 is left alone', qt.readl(0x20000000), mark)
        check('SCL: and the row after', qt.readl(0x20000500), mark)
        qt.writew(scl + 0x07 * 4, 0x3)      # Y at MIU 0x300000, no chroma
        qt.writew(scl, 0x10)
        check('SCL: with a Y buffer, the frame is there',
              qt.readl(0x20300000) != mark, True)
        check('SCL: the chroma with none is not', qt.readl(0x20000000), mark)
        qt.writew(scl + 0x07 * 4, 0)        # and the other way round
        qt.writew(scl + 0x27 * 4, 0x4)
        qt.writel(0x20400000, mark)
        qt.writew(scl, 0x10)
        check('SCL: with a C buffer alone, the chroma is there',
              qt.readl(0x20400000) != mark, True)
        check('SCL: and the luma is not', qt.readl(0x20000000), mark)
    finally:
        qt.close()


def test_i6c_scl_pitch(qemu, tmp):
    print('infinity6c scaler: 720 pixels in rows of 736 bytes')
    path = i6_image(tmp, 'i6cp.bin')
    qt = QTest(qemu, 'ssc377,flash-file=' + path, [])
    try:
        scl, ya, ca = riu(0x1254, 0), 0x600000, 0x700000
        mark = 0xC0DEC0DE
        for a in (ya, ca):
            for y in range(4):
                qt.writel(DRAM + a + y * 736 + 720, mark)
        qt.writew(scl + 0x03 * 4, 8)
        for n, a in ((0, ya), (0x20, ca)):
            qt.writew(scl + (n + 0x02) * 4, 45)         # as on an MC-J86
            qt.writew(scl + (n + 0x04) * 4, 46)
            qt.writew(scl + (n + 0x05) * 4, 720)
            qt.writew(scl + (n + 0x06) * 4, (a >> 4) & 0xFFFF)
            qt.writew(scl + (n + 0x07) * 4, a >> 20)
        qt.writew(scl, 0x11)
        for name, a in (('luma', ya), ('chroma', ca)):
            check('SCL: %s rows start 736 bytes apart' % name,
                  sum(qt.readl(DRAM + a + y * 736) != 0 for y in range(4)), 4)
            check('SCL: and the 16 bytes after each are left alone',
                  sum(qt.readl(DRAM + a + y * 736 + 720) == mark
                      for y in range(4)), 4)
        # OpenIPC's driver: 512 pixels of two bytes, at an address of the
        # kernel's.  Drawn as NV12 it was the end of the kernel.
        qt.writel(DRAM + 0x38800, mark)
        qt.writew(scl, 0)
        for r, v in ((0x01, 0x0200), (0x02, 0x40), (0x03, 8), (0x04, 0x40),
                     (0x05, 0x200), (0x06, 0x3880), (0x07, 0)):
            qt.writew(scl + r * 4, v)
        qt.writew(scl, 0x11)
        check('SCL: a format of two bytes a pixel is not drawn',
              qt.readl(DRAM + 0x38800), mark)
    finally:
        qt.close()


def i6c_plane(put, bank, canvas, win, on=True):
    """infinity6c's plane at bank: an I2 window, 16 bytes a row"""
    for i, argb in enumerate((0xFF232323, 0xFFFFFFFF, 0xFF000000)):
        put(bank, 0x03, argb & 0xFFFF)
        put(bank, 0x04, argb >> 16)
        put(bank, 0x05, 0x100 | i)
        put(bank, 0x05, i)
    for r, v in ((0x24, 0x2323), (0x25, 0x23), (0x00, 0x0C02)):
        put(bank, r, v)
    for i, v in enumerate((canvas >> 4 & 0xFFFF, canvas >> 20) + win +
                          (1,)):
        put(bank + 1, 1 + i, v)
    put(bank + 1, 0, 0x0022 | on)


def test_i6c_osd(qemu, tmp):
    print("infinity6c overlays: the scaler's plane and covers, the encoder's")
    path = i6_image(tmp, 'i6co.bin')
    canvas, w, h = 0x1800000, 64, 16
    qt = QTest(qemu, 'ssc377,flash-file=' + path, [])

    def put(bank, r, v):
        qt.writew(riu(bank, r), v)

    def drawn(plain):
        """key, white, black, white; the key see-through"""
        want = bytearray(plain)
        for y in range(4, 8):
            for x in range(8, 24):
                if x % 4:
                    want[y * w + x] = 0 if x % 4 == 2 else 0xFF
        return bytes(want)

    try:
        for i in range(0, 64, 4):
            qt.writel(DRAM + canvas + i, 0x64646464)

        def scaled(port, ya=0x600000, rows=h):
            for r, v in ((0x02, w // 16), (0x03, rows), (0x05, w),
                         (0x06, ya >> 4 & 0xFFFF), (0x07, ya >> 20)):
                put(0x1253 + port, r, v)
            put(0x1253 + port, 0, 0x11)
            return b64read(qt, DRAM + ya, w * rows)

        plain = scaled(1)
        i6c_plane(put, 0x1281, canvas, (8, 23, 4, 7))
        put(0x1210, 0x0F, 0x0300)                   # port 1, as on an MC-J86
        check('SCL: the plane is off at its port', scaled(1) == plain, True)
        put(0x1216, 0x50, 1)
        check("SCL port 1: the overlay, its key see-through",
              scaled(1) == drawn(plain), True)
        put(0x1217, 0x50, 1)
        check('SCL port 2: not the plane of port 1', scaled(2) == plain, True)
        put(0x1210, 0x0F, 2 << 9)
        check('SCL port 2: the plane sent there',
              scaled(2) == drawn(plain), True)
        check('SCL port 1: and gone from here', scaled(1) == plain, True)
        for r, v in enumerate((1, 40, 44, 10, 12, 100 << 8 | 30, 200)):
            put(0x1216, 0x28 + r, v)                # port 1's second cover
        want = bytearray(plain)
        for y in (10, 11):
            want[y * w + 40:y * w + 44] = bytes([100]) * 4
        check('SCL port 1: a cover', scaled(1) == bytes(want), True)
        # one row has no NV12 picture to draw on; the window's height, or its
        # end, must not be taken for the picture's
        put(0x1216, 0x28, 0)
        put(0x1210, 0x0F, 1 << 9)
        for r, v in ((0x03, 0), (0x04, w - 1), (0x05, 0), (0x06, 8000),
                     (0x07, 0)):                    # row 0 again and again
            put(0x1282, r, v)
        check('SCL port 1: a picture of one row, a window of 8001',
              scaled(1, rows=1) == plain[:w], True)
        check('SCL port 1: and a whole one after it', scaled(1) != plain,
              True)
    finally:
        qt.close()

    # the encoder: its plane is set by the list that comes with a picture
    wave, dram, bs = 0x1F34D000, 0x22000000, 0x40000
    src, lst = 0x01100000, 0x01200000
    qt = QTest(qemu, 'ssc377,flash-file=' + path, [])
    try:
        i6c_mmu(qt, (0x100, 0x101, 0x102))
        for r, v in ((0x48, 0xBD40), (0x16C, 0), (0x100, 1), (0x6C, 1)):
            qt.writel(wave + r, v)
        for c, regs in ((0x0008, ((0x14C, 0x20000),)),
                        (0x0200, ((0x11C, 64 << 16 | 64),
                                  (0x130, 1 << 16)))):  # every one intra
            for r, v in regs + ((0x104, 0), (0x110, 0), (0x70, 1),
                                (0x100, c), (0x38, 1)):
                qt.writel(wave + r, v)
        # a white square: the coder keeps the means of large blocks
        for i in range(0, 32 * 16, 4):
            qt.writel(DRAM + canvas + i, 0x55555555)
        flat = b'\x60' * (64 * 64)
        done = [0]

        def picture(luma, cmds=()):
            for i in range(0, len(luma), 4):
                qt.writel(DRAM + src + i, struct.unpack_from('<I', luma, i)[0])
            for i in range(0, 64 * 32, 4):
                qt.writel(DRAM + src + 64 * 64 + i, 0x80808080)
            for i, (bank, r, v) in enumerate(cmds):
                qt.writel(DRAM + lst + i * 8, v << 16)
                qt.writel(DRAM + lst + i * 8 + 4, 0x10 << 24 | bank << 7 | r)
            end = lst + len(cmds) * 8
            p = dram + done[0] * 0x100
            for i in range(0, 0x100, 4):
                qt.writel(p + i, 0)
            for r, v in ((0x00, 0x0100), (0x04, 0x02), (0x18, bs),
                         (0x1C, 0x10000), (0x48, src), (0x4C, src + 64 * 64),
                         (0x54, 64 << 16 | 64),
                         (0xB0, lst >> 4 if cmds else 0),
                         (0xB4, end >> 4 if cmds else 0)):
                qt.writel(p + r, v)
            for i in range(0, 0x800, 4):
                qt.writel(dram + bs + i, 0)
            done[0] += 1
            qt.writel(wave + 0x1F8, done[0])
            qt.step(20 * 1000000)
            qt.writel(wave + 0x3C, 1)
            qt.step(1000000)
            return b64read(qt, dram + bs, 0x800)

        def plane(on, trigger=True):
            cmds = []
            i6c_plane(lambda *c: cmds.append(c), 0x1687, canvas,
                      (32, 63, 0, 31), on)
            cmds.append((0x1687, 0x48, 5 if trigger else 4))
            return cmds + [(0x168C, 0x25, 0xC3D9)] * (len(cmds) % 2)

        bare = picture(flat)
        inked = picture((b'\x60' * 32 + b'\xFF' * 32) * 32 + flat[:32 * 64])
        check('Wave5: the two pictures differ', bare != inked and any(bare),
              True)
        check("Wave5: a list's overlay is on the picture",
              picture(flat, plane(True)) == inked, True)
        check('Wave5: and on that one alone', picture(flat) == bare, True)
        check('Wave5: a list without the trigger draws none',
              picture(flat, plane(True, False)) == bare, True)
        check('Wave5: nor does one with the window off',
              picture(flat, plane(False)) == bare, True)
    finally:
        qt.close()


def test_i6c_scl_ring(qemu, tmp):
    print('infinity6c scaler: a ring port writes no frame to memory')
    path = i6_image(tmp, 'i6cr2.bin')
    qt = QTest(qemu, 'ssc377,flash-file=' + path, [])
    try:
        p2 = riu(0x1255, 0)
        y2 = 0x800000
        qt.writew(p2 + 0x02 * 4, 0x50)              # 1280
        qt.writew(p2 + 0x03 * 4, 16)
        qt.writew(p2 + 0x05 * 4, 0x500)
        qt.writew(p2 + 0x06 * 4, (y2 >> 4) & 0xFFFF)
        qt.writew(p2 + 0x07 * 4, y2 >> 20)
        # bit 15, the encoder's hardware ring: its buffer holds a few
        # lines, and the encoder takes the picture from the scaler
        # (sstar_iford_scl_ring(), test_i6c_wave5_ring_port)
        qt.writew(p2, 0x8011)
        check('SCL: a ring port\'s start writes no frame to memory',
              qt.readl(0x20000000 + y2), 0)
        # a stock SSC378DE camera's port 0: the ring is regs 0x18 / 0x19
        # (length, bit 15 on) alone, bit 15 of the control register clear
        qt.writew(p2 + 0x19 * 4, 0x8001)
        qt.writew(p2, 0x0011)
        check('SCL: a ring by its length registers writes none either',
              qt.readl(0x20000000 + y2), 0)
        qt.writew(p2 + 0x19 * 4, 0)
        qt.writew(p2, 0x0011)
        check('SCL: the same port in frame mode writes it',
              qt.readl(0x20000000 + y2) != 0, True)
    finally:
        qt.close()


def test_i6c_imx335_window(qemu, tmp):
    print('infinity6c with an IMX335: the window its mode registers set')
    path = i6_image(tmp, 'i6cw2.bin')
    qt = QTest(qemu, 'ssc377,flash-file=' + path + ',sensor=imx335', [])
    try:
        def sensor(reg, val):
            """one register over MIIC1, 16-bit address as the IMX335
            takes"""
            i2c = 0x1F222A00
            qt.writew(i2c + 0x00 * 4, 0)
            qt.writeb(i2c + 0x01 * 4, 1)
            for b in (0x1A << 1, reg >> 8, reg & 0xFF, val):
                qt.writew(i2c + 0x02 * 4, b)
            qt.writeb(i2c + 0x01 * 4 + 1, 1)

        def sensor16(reg, v):
            sensor(reg, v & 0xFF)
            sensor(reg + 1, v >> 8)

        # bright enough to find the dot: VMAX 1125, SHR0 125
        for base, v in ((0x3030, 1125), (0x3058, 125)):
            for i in range(3):
                sensor(base + i, (v >> (8 * i)) & 0xFF)
        isp = riu(0x1302, 0)
        qt.writew(isp + 0x28 * 4, 0)
        qt.writew(isp, 1)
        scl = riu(0x1253, 0)

        def dot_shape(w, h, rows):
            """the dot's width over its height in a w x h frame from scaler
            port 0; @rows the band of the height that holds it"""
            qt.step(100 * 1000000)
            ya, ca = 0x600000, 0x700000
            qt.writew(scl + 0x02 * 4, w // 16)
            qt.writew(scl + 0x03 * 4, h)
            qt.writew(scl + 0x05 * 4, w)
            for n, a in ((0, ya), (0x20, ca)):
                qt.writew(scl + (n + 0x06) * 4, (a >> 4) & 0xFFFF)
                qt.writew(scl + (n + 0x07) * 4, a >> 20)
            qt.writew(scl, 0x11)
            y0, y1 = int(h * rows[0]), int(h * rows[1])
            reply = qt.cmd('read 0x%x 0x%x' % (0x20000000 + ya + y0 * w,
                                               (y1 - y0) * w))
            pix = bytes.fromhex(reply.split()[1][2:])
            top = max(pix)
            xs = [i % w for i, v in enumerate(pix) if v > top * 0.6]
            ys = [i // w for i, v in enumerate(pix) if v > top * 0.6]
            if not xs:
                return 0.0
            return (max(xs) - min(xs) + 1) / (max(ys) - min(ys) + 1)

        # out of reset, WINMODE 0: the full 2592x1944, 4:3.  A 16:9 frame of
        # it stretches the dot 4/3 wide
        full = dot_shape(640, 360, (0.66, 0.785))
        check('IMX335 WINMODE 0: the full 4:3 window, a 16:9 frame '
              'stretches the dot (w/h %.2f)' % full, 1.2 < full < 1.45, True)
        # OpenIPC's 1920x1080@120 mode: WINMODE 4, HNUM 1944, Y_OUT_SIZE
        # 1080, nearly 16:9; the same frame of it keeps the dot round
        sensor(0x3018, 4)
        sensor16(0x302E, 1944)
        sensor16(0x3056, 1080)
        crop = dot_shape(640, 360, (0.72, 0.875))
        check('IMX335 WINMODE 4, 1944x1080: the dot round in a 16:9 frame '
              '(w/h %.2f)' % crop, 0.9 < crop < 1.1, True)
    finally:
        qt.close()


def i6c_wave5_two(qemu, tmp, ack):
    """Two instances' pictures queued at once; the host takes the first
    picture's end by ack: 'reason' (REASON_CLEAR with ENC_PIC), 'vint'
    (VINT_CLEAR only), 'poll' (the ENC_PIC interrupt switched off) or
    'destroy' (its instance destroyed)."""
    path = i6_image(tmp, 'i6cw.bin')
    wave = 0x1F34D000
    base = 0x3FF00000
    dram = 0x22000000
    src = 0x01100000
    qt = QTest(qemu, 'ssc377,flash-file=' + path, [])
    try:
        i6c_mmu(qt, (0x100, 0x101, 0x102))  # base, 0x3FF00000, is VPA
        qt.writel(wave + 0x48, 0xBD40)
        qt.writel(wave + 0x16C, 0)
        qt.writel(wave + 0x100, 1)
        qt.writel(wave + 0x6C, 1)

        def cmd(c, opt=0, inst=0):
            qt.writel(wave + 0x104, opt)
            qt.writel(wave + 0x110, inst)
            qt.writel(wave + 0x70, 1)
            qt.writel(wave + 0x100, c)
            qt.writel(wave + 0x38, 1)

        for inst, dump in ((0, 0x20000), (1, 0x24000)):
            qt.writel(wave + 0x14C, dump)
            cmd(0x0008, inst=inst)
            qt.writel(wave + 0x11C, 64 << 16 | 64)
            qt.writel(wave + 0x130, 2 << 16)
            cmd(0x0200, inst=inst)
        for i in range(0, 64 * 96, 4):
            qt.writel(0x20000000 + src + i, 0x20406080)
        for n, (inst, bs, fire) in enumerate(((0, 0x40000, 0x55),
                                              (1, 0x50000, 0x66))):
            p = dram + n * 0x100
            for i in range(0, 0x100, 4):
                qt.writel(p + i, 0)
            qt.writel(p + 0x00, 0x0100)
            qt.writel(p + 0x04, 0x02)
            qt.writel(p + 0x10, inst)
            qt.writel(p + 0x18, bs)
            qt.writel(p + 0x1C, 0x10000)
            qt.writel(p + 0x48, src)
            qt.writel(p + 0x4C, src + 64 * 64)
            qt.writel(p + 0x54, 64 << 16 | 64)
            qt.writel(p + 0xC0, fire)
        qt.writel(wave + 0x1F8, 2)          # both pictures queued at once
        qt.step(20 * 1000000)
        check('Wave5: the first picture done',
              qt.readl(wave + 0x1E8), 1 << 24 | 0)
        check('Wave5: the second waits for the host to take it',
              qt.readl(wave + 0x1F4), 1)
        check('Wave5: the first one\'s results', qt.readl(dram + 0x20000),
              0x55)
        # another instance coming or going does not take it
        cmd(0x0008, inst=2)
        qt.writel(wave + 0x1F8, 2)          # the queue's doorbell again
        qt.step(20 * 1000000)
        check('Wave5 (%s): still held after a third instance\'s CREATE' % ack,
              qt.readl(wave + 0x1E8), 1 << 24 | 0)
        check('Wave5 (%s): and the second not started' % ack,
              qt.readl(wave + 0x1F4), 1)
        cmd(0x0020, inst=2)
        qt.step(20 * 1000000)
        check('Wave5 (%s): nor after its DESTROY' % ack,
              qt.readl(wave + 0x1F4), 1)
        if ack == 'reason':
            qt.writel(wave + 0x34, 0x100)
            qt.writel(wave + 0x3C, 1)
        elif ack == 'destroy':
            cmd(0x0020, inst=0)
        elif ack == 'vint':
            qt.writel(wave + 0x3C, 1)
        else:
            qt.writel(wave + 0x48, 0xBD40 & ~0x100)
        qt.step(20 * 1000000)
        check('Wave5 (%s): then the second, named on its own' % ack,
              qt.readl(wave + 0x1E8), 1 << 24 | 1)
        check('Wave5 (%s): the queue drained' % ack, qt.readl(wave + 0x1F4), 2)
        check('Wave5: the second one\'s results', qt.readl(dram + 0x24000),
              0x66)
    finally:
        qt.close()


def test_i6c_wave5_two(qemu, tmp):
    print('infinity6c Wave5: two instances queued, one done at a time')
    for ack in ('reason', 'vint', 'poll', 'destroy'):
        i6c_wave5_two(qemu, tmp, ack)


def test_i6c_wave5_ring_port(qemu, tmp):
    print('infinity6c Wave5: a source on a scaler ring port, whichever port')
    path = i6_image(tmp, 'i6cr.bin')
    wave = 0x1F34D000
    dram = 0x22000000
    src = 0x01100000
    qt = QTest(qemu, 'ssc377,flash-file=' + path, [])
    try:
        i6c_mmu(qt, (0x100, 0x101, 0x102))
        qt.writel(wave + 0x48, 0xBD40)
        qt.writel(wave + 0x16C, 0)
        qt.writel(wave + 0x100, 1)
        qt.writel(wave + 0x6C, 1)

        def cmd(c, opt=0, inst=0):
            qt.writel(wave + 0x104, opt)
            qt.writel(wave + 0x110, inst)
            qt.writel(wave + 0x70, 1)
            qt.writel(wave + 0x100, c)
            qt.writel(wave + 0x38, 1)

        qt.writel(wave + 0x14C, 0x20000)
        cmd(0x0008)
        qt.writel(wave + 0x11C, 64 << 16 | 64)
        qt.writel(wave + 0x130, 1 << 16)    # every picture intra
        cmd(0x0200)
        for i in range(0, 64 * 96, 4):
            qt.writel(0x20000000 + src + i, 0x80808080)
        bs = 0x40000

        def picture(k):
            p = dram + k * 0x100
            for i in range(0, 0x100, 4):
                qt.writel(p + i, 0)
            qt.writel(p + 0x00, 0x0100)
            qt.writel(p + 0x04, 0x02)
            qt.writel(p + 0x18, bs)
            qt.writel(p + 0x1C, 0x10000)
            qt.writel(p + 0x48, src)
            qt.writel(p + 0x4C, src + 64 * 64)
            qt.writel(p + 0x54, 64 << 16 | 64)
            for i in range(0, 0x400, 4):
                qt.writel(dram + bs + i, 0)
            qt.writel(wave + 0x1F8, k + 1)
            qt.step(20 * 1000000)
            qt.writel(wave + 0x3C, 1)       # VINT_CLEAR: taken
            qt.step(1000000)
            return [qt.readl(dram + bs + i) for i in range(0, 0x400, 4)]

        flat = picture(0)
        check('Wave5: a picture from memory', any(flat), True)
        # port 2 bound to the encoder as a ring at the source's address
        p2 = riu(0x1255, 0)
        qt.writew(p2 + 0x02 * 4, 0x04)              # 64
        qt.writew(p2 + 0x03 * 4, 16)
        qt.writew(p2 + 0x05 * 4, 64)
        qt.writew(p2 + 0x06 * 4, (src >> 4) & 0xFFFF)
        qt.writew(p2 + 0x07 * 4, src >> 20)
        qt.writew(p2, 0x8001)
        ring = picture(1)
        check("Wave5: a source on ring port 2 is the scaler's picture, "
              'not the memory behind it', ring != flat, True)
        qt.writew(p2, 0x0001)                       # frame mode: memory
        check('Wave5: the same port in frame mode is read from memory',
              picture(2) == flat, True)
    finally:
        qt.close()


def test_i6c_wave5_cascade(qemu, tmp):
    print('infinity6c Wave5: a cascade through the queue, as mi.ko sends it')
    path = i6_image(tmp, 'i6cc.bin')
    wave = 0x1F34D000
    dram = 0x22000000
    # the sources in pages the MIU MMU maps (VPA pages 0xFFB, 0xFFC), so
    # what is read is what the test wrote
    flat, noisy = 0x3FF60000, 0x3FF80000
    host = {flat: dram + 0x60000, noisy: dram + 0x80000}
    main, sub = 0, 1
    dumps = {main: 0x20000, sub: 0x24000}
    qt = QTest(qemu, 'ssc377,flash-file=' + path, [])
    try:
        i6c_mmu(qt, (0x100, 0x101, 0x102, 0x103, 0x104))
        qt.writel(wave + 0x48, 0xBD40)
        qt.writel(wave + 0x16C, 0)
        qt.writel(wave + 0x100, 1)
        qt.writel(wave + 0x6C, 1)

        def cmd(c, opt=0, inst=0):
            qt.writel(wave + 0x104, opt)
            qt.writel(wave + 0x110, inst)
            qt.writel(wave + 0x70, 1)
            qt.writel(wave + 0x100, c)
            qt.writel(wave + 0x38, 1)

        # the main 64x64, the sub 32x32 it feeds; every picture intra
        for n, size in ((main, 64), (sub, 32)):
            qt.writel(wave + 0x14C, dumps[n])
            cmd(0x0008, inst=n)
            qt.writel(wave + 0x11C, size << 16 | size)
            qt.writel(wave + 0x130, 1 << 16)
            cmd(0x0200, inst=n)
        for i in range(0, 64 * 96, 4):
            qt.writel(host[flat] + i, 0x80808080)
            v = (i * 2654435761) & 0xFFFFFFFF
            qt.writel(host[noisy] + i, v ^ (v >> 13))
        bs = 0x40000
        k = [0]

        def pic(n, source, w, neighbours):
            """one picture queued as DrvVcodecVdiWriteCmd writes it: 0x144's
            high half (page 0x44) the VPU instances it comes from and goes
            to; returns its bytes from the results the firmware leaves"""
            p = dram + (k[0] % 16) * 0x100
            for i in range(0, 0x100, 4):
                qt.writel(p + i, 0)
            qt.writel(p + 0x00, 0x0100)
            qt.writel(p + 0x04, 0x02)
            qt.writel(p + 0x10, n)
            qt.writel(p + 0x18, bs)
            qt.writel(p + 0x1C, 0x10000)
            qt.writel(p + 0x44, neighbours << 16)
            qt.writel(p + 0x48, source)
            qt.writel(p + 0x4C, source + w * w)
            qt.writel(p + 0x54, w << 16 | w)
            k[0] += 1
            qt.writel(wave + 0x1F8, k[0] % 16)
            qt.step(20 * 1000000)
            qt.writel(wave + 0x3C, 1)       # VINT_CLEAR: taken
            qt.step(1000000)
            return qt.readl(dram + dumps[n] + 0x4C)

        alone = pic(sub, flat, 32, 0xFFFF)
        check('Wave5 queue: the sub alone encodes its own source (%d bytes)'
              % alone, alone > 0, True)
        pic(main, flat, 64, 0xFF00 | sub)
        check('Wave5 queue cascade: a flat main gives the sub the same '
              'picture', pic(sub, noisy, 32, main << 8 | 0xFF), alone)
        pic(main, noisy, 64, 0xFF00 | sub)
        fed = pic(sub, flat, 32, main << 8 | 0xFF)
        check('Wave5 queue cascade: the sub encodes its main\'s picture, not '
              'its own flat source (%d bytes, alone %d)' % (fed, alone),
              fed > alone, True)
        check('Wave5 queue: a high half of 0 names no neighbour',
              pic(sub, flat, 32, 0), alone)
    finally:
        qt.close()


def test_cmdq_ring_end(qemu, tmp):
    print('CMDQ: the ring\'s last 16 bytes, run or wrapped before by the die')
    path = i6_image(tmp, 'i6re.bin')
    for machine, inclusive in (('ssc325', False), ('ssc337de', True),
                               ('ssc338q', True), ('ssc377', True),
                               ('ssc359g', True), ('ssc375', True),
                               ('ssc029', True)):
        qt = QTest(qemu, machine + ',flash-file=' + path, [])
        try:
            e = riu(0x1123, 0)
            buf, end = 0x300000, 0x300030       # as programmed: size - 16
            target = riu(0x1033, 0x10)
            word = (target - RIU) // 4

            def put(at, v):
                qt.writel(DRAM + at, v << 16 | 0xFFFF)
                qt.writel(DRAM + at + 4, 0x10 << 24 | word)

            def kick(at):
                qt.writew(e + 0x09 * 4, at >> 20)
                qt.writew(e + 0x08 * 4, at >> 4 & 0xFFFF)

            for at in range(buf, end + 16, 8):
                put(at, 0)
            for reg, v in ((0x04, buf), (0x06, end)):
                qt.writew(e + reg * 4, v >> 4 & 0xFFFF)
                qt.writew(e + (reg + 1) * 4, v >> 20)
            qt.writew(e + 0x01 * 4, 1)
            kick(end)
            put(end, 0x1111)
            put(end + 8, 0x2222)
            kick(buf)
            check(machine + ': the two commands at the end pointer',
                  qt.readw(target), 0x2222 if inclusive else 0)
            check(machine + ': and the read pointer is back at the start',
                  qt.readw(e + 0x0A * 4) | qt.readw(e + 0x0B * 4) << 16,
                  buf >> 4)
            put(buf, 0x3333)
            put(buf + 8, 0x4444)
            kick(buf + 16)
            check(machine + ': the next lap runs', qt.readw(target), 0x4444)
        finally:
            qt.close()


def test_i6c_cmdq_mask(qemu, tmp):
    print('infinity6c CMDQ: the interrupt mask is reg 0x47')
    path = i6_image(tmp, 'i6cq.bin')
    qt = QTest(qemu, 'ssc377,flash-file=' + path, [])
    try:
        e = riu(0x1126, 0)                  # engine 4
        buf = 0x300000
        target = riu(0x1033, 0x10)
        word = (target - RIU) // 4
        qt.writel(DRAM + buf, 0x1234 << 16 | 0xFFFF)
        qt.writel(DRAM + buf + 4, 0x11 << 24 | word)   # write, INT_SEL0
        qt.writel(DRAM + buf + 8, 0)
        qt.writel(DRAM + buf + 12, 0)
        qt.writew(e + 0x47 * 4, 0xFFFF)     # HalCmdqSetIsrMsk(all)
        qt.writew(e + 0x04 * 4, (buf >> 4) & 0xFFFF)
        qt.writew(e + 0x05 * 4, buf >> 20)
        qt.writew(e + 0x06 * 4, ((buf + 0x1000) >> 4) - 1 & 0xFFFF)
        qt.writew(e + 0x07 * 4, ((buf + 0x1000) >> 4) - 1 >> 16)
        qt.writew(e + 0x01 * 4, 1)
        qt.writew(e + 0x09 * 4, (buf + 16) >> 20)
        qt.writew(e + 0x08 * 4, ((buf + 16) >> 4) & 0xFFFF)
        check('CMDQ: the command ran', qt.readw(target), 0x1234)
        check('CMDQ: its run-command interrupt in the raw status, reg 0x45',
              qt.readw(e + 0x45 * 4) & 0x10, 0x10)
        check('CMDQ: not in the final status, reg 0x44, while masked',
              qt.readw(e + 0x44 * 4) & 0x10, 0)
        check('CMDQ: masked in reg 0x47, no interrupt (MS_IRQ 17, SPI 49)',
              intc_raw(qt, 17), 0)
        qt.writew(e + 0x47 * 4, 0xFF0F)
        check('CMDQ: unmasked there, it is raised', intc_raw(qt, 17), 1)
        check('CMDQ: and in the final status',
              qt.readw(e + 0x44 * 4) & 0x10, 0x10)
        qt.writew(e + 0x48 * 4, 0x10)
        check('CMDQ: and the clear drops it', intc_raw(qt, 17), 0)
    finally:
        qt.close()


NAND_RAW = 2048 + 64
NAND_BLOCK = 64 * NAND_RAW


def nand_image(tmp, name, bad_bl0=False):
    """A CIS in block 0, the IPL in blocks 2 and 4, as the writer lays them."""
    path = os.path.join(tmp, name)
    img = bytearray(b'\xFF' * (64 * NAND_BLOCK))
    img[0:16] = b'MSTARSEMIUSFDCIS'
    img[0x10:0x13] = bytes([2, 0xC8, 0xF1])
    img[0x20:0x26] = struct.pack('<HHH', 64, 2048, 64)
    img[0x2F:0x31] = bytes([2, 4])
    img[NAND_RAW:NAND_RAW + 4] = b'PNI!'
    ipl = b'\x06\x00\x00\xEAIPL_' + struct.pack('<I', 0x200)
    img[2 * NAND_BLOCK:2 * NAND_BLOCK + 12] = ipl
    img[4 * NAND_BLOCK:4 * NAND_BLOCK + 12] = ipl
    img[2 * NAND_BLOCK + 12:2 * NAND_BLOCK + 16] = b'BL-0'
    img[4 * NAND_BLOCK + 12:4 * NAND_BLOCK + 16] = b'BL-1'
    img[5 * NAND_BLOCK + 3 * NAND_RAW:
        5 * NAND_BLOCK + 3 * NAND_RAW + 4] = b'PAGE'
    if bad_bl0:
        img[2 * NAND_BLOCK + 2048] = 0
    open(path, 'wb').write(img)
    return path


def nand_page_read(qt, page):
    fsp_run(qt, [0x13, page >> 16, (page >> 8) & 0xFF, page & 0xFF],
            (4, 0, 0), (0, 0, 0))


def nand_status(qt):
    return fsp_run(qt, [0x0F, 0xC0], (2, 0, 0), (1, 0, 0))[1][0]


def nand_erase(qt, page):
    fsp_run(qt, [0x06], (1, 0, 0), (0, 0, 0))
    fsp_run(qt, [0xD8, page >> 16, (page >> 8) & 0xFF, page & 0xFF],
            (4, 0, 0), (0, 0, 0))


def nand_unlock(qt):
    fsp_run(qt, [0x1F, 0xA0, 0x00], (3, 0, 0), (0, 0, 0))


def nand_program_bdma(qt, page, src, size):
    """HAL_SPINAND_PROGRAM_BY_BDMA, the load open across two fires."""
    qspi = riu(0x0017, 0)
    fsp_run(qt, [0x06], (1, 0, 0), (0, 0, 0))
    fsp_run(qt, [0x02, 0, 0], (3, 0, 0), (0, 0, 0))
    qt.writew(qspi + 0x0A * 4, 1)
    bdma_run(qt, 0, 0x2B40, src, 0, size)
    fsp_run(qt, [], (0, 0, 0), (0, 0, 0), out=(size + 1, 0))
    qt.writew(qspi + 0x0A * 4, 2)
    fsp_run(qt, [0x10, page >> 16, (page >> 8) & 0xFF, page & 0xFF],
            (4, 0, 0), (0, 0, 0))


def test_nand(qemu, tmp):
    print('SPI NAND: the straps, the ROM\'s CIS, reads, programs, failures')
    path = nand_image(tmp, 'nand.bin')
    qt = QTest(qemu, 'ssc337,flash-file=' + path +
               ',flash-nand-id=0xC8F1',
               ['-global', 'sstar-fsp.ecc-flip-page=%d' % (5 * 64 + 3),
                '-global', 'sstar-fsp.ecc-err-page=%d' % (5 * 64 + 4),
                '-global', 'sstar-fsp.fail-block=7'])
    try:
        check('strap: U-Boot sees SPI NAND',
              (qt.readw(0x1F001C7C) >> 10) & 0x19, 0x11)
        check('strap: the kernel sees SPI NAND',
              qt.readw(0x1F0071C0) & 0x3C, 0x04)
        check('the IPL staged from block 2', qt.readl(IMI + 12),
              int.from_bytes(b'BL-0', 'little'))
        check('the ROM left the SNI in IMI', qt.readl(IMI + 0x10000),
              int.from_bytes(b'MSTA', 'little'))
        check('the ROM left the PNI in IMI', qt.readl(IMI + 0x10A00),
              int.from_bytes(b'PNI!', 'little'))
        check('READ ID after its dummy',
              fsp_run(qt, [0x9F, 0], (2, 0, 0), (2, 0, 0))[1][:2],
              [0xC8, 0xF1])
        check('BP bits set at power-on',
              fsp_run(qt, [0x0F, 0xA0], (2, 0, 0), (1, 0, 0))[1][0], 0x38)
        page = 5 * 64 + 3
        nand_page_read(qt, page)
        check('corrected read reports its bitflips',
              (nand_status(qt) >> 4) & 3, 1)
        check('read from cache by column',
              fsp_run(qt, [0x03, 0, 0, 0], (4, 0, 0), (4, 0, 0))[1][:4],
              list(b'PAGE'))
        bdma_run(qt, 0, 0x4035, 2, 0x100000, 4)
        check('BDMA reads the page register by column',
              qt.readw(DRAM + 0x100000), int.from_bytes(b'GE', 'little'))
        nand_page_read(qt, page + 1)
        check('uncorrectable read reports it',
              (nand_status(qt) >> 4) & 3, 2)
        nand_page_read(qt, page + 2)
        check('a clean read clears the ECC field',
              (nand_status(qt) >> 4) & 3, 0)

        nand_erase(qt, 6 * 64)
        check('erase of a locked block: E_FAIL', nand_status(qt) & 4, 4)
        nand_unlock(qt)
        nand_erase(qt, 2 * 64)
        check('erase: no E_FAIL', nand_status(qt) & 4, 0)
        check('erase spends the write latch', nand_status(qt) & 2, 0)
        nand_erase(qt, 7 * 64)
        check('erase of the failing block: E_FAIL', nand_status(qt) & 4, 4)
        for i in range(64):
            qt.writel(DRAM + 0x200000 + i * 4, 0xC0DE0000 + i)
        nand_program_bdma(qt, 6 * 64 + 1, 0x200000, 256)
        check('program: no P_FAIL', nand_status(qt) & 8, 0)
        data = open(path, 'rb').read()
        off = 6 * NAND_BLOCK + NAND_RAW
        check('program through BDMA written to the file',
              data[off + 4:off + 8], struct.pack('<I', 0xC0DE0001))
        check('the load left the rest of the page erased',
              data[off + 256:off + 260], b'\xFF' * 4)
        check('erase wrote the file, spare included',
              data[2 * NAND_BLOCK:2 * NAND_BLOCK + 4] +
              data[2 * NAND_BLOCK + 2048:2 * NAND_BLOCK + 2052], b'\xFF' * 8)
        # a bad-block mark in the spare, loaded at column 2048 through the RIU
        fsp_run(qt, [0x06], (1, 0, 0), (0, 0, 0))
        fsp_run(qt, [0x02, 0x08, 0x00, 0x00], (4, 0, 0), (0, 0, 0))
        fsp_run(qt, [0x10, 0, 0x01, 0x40], (4, 0, 0), (0, 0, 0))
        data = open(path, 'rb').read()
        check('a page load closed by the next fire programs the spare',
              data[5 * NAND_BLOCK + 2048], 0)
        # the page register full of "PAGE" from the read: a load wipes it
        page = 6 * 64 + 2
        nand_page_read(qt, 5 * 64 + 3)
        for byte in (0xF0, 0x0F):
            fsp_run(qt, [0x06], (1, 0, 0), (0, 0, 0))
            fsp_run(qt, [0x02, 0x00, 0x10, byte], (4, 0, 0), (0, 0, 0))
            fsp_run(qt, [0x10, page >> 16, (page >> 8) & 0xFF, page & 0xFF],
                    (4, 0, 0), (0, 0, 0))
        data = open(path, 'rb').read()
        off = page * NAND_RAW
        check('PROGRAM LOAD clears the page register, a read\'s bytes gone',
              data[off:off + 4], b'\xFF' * 4)
        check('programming only clears bits', data[off + 16], 0)
    finally:
        qt.close()

    path = nand_image(tmp, 'nand-bad.bin', bad_bl0=True)
    qt = QTest(qemu, 'ssc337,flash-file=' + path, [])
    try:
        check('the bad IPL block skipped for its copy', qt.readl(IMI + 12),
              int.from_bytes(b'BL-1', 'little'))
        check('the part the SNI names',
              fsp_run(qt, [0x9F, 0], (2, 0, 0), (2, 0, 0))[1][:2],
              [0xC8, 0xF1])
    finally:
        qt.close()

    # a 4 KiB page part: the geometry comes from the SNI
    raw4 = 4096 + 128
    img = bytearray(b'\xFF' * (64 * 8 * raw4))
    img[0:16] = b'MSTARSEMIUSFDCIS'
    img[0x10:0x13] = bytes([2, 0xC8, 0xF1])
    img[0x20:0x26] = struct.pack('<HHH', 128, 4096, 64)
    img[0x2F:0x31] = bytes([2, 4])
    img[raw4:raw4 + 4] = b'PNI!'
    block = 64 * raw4
    img[2 * block:2 * block + 12] = (b'\x06\x00\x00\xEAIPL_' +
                                     struct.pack('<I', 0x200))
    img[2 * block + 16 * 0 + 12:2 * block + 16] = b'BL4K'
    img[5 * raw4 + 4100:5 * raw4 + 4104] = b'SPAR'
    path = os.path.join(tmp, 'nand4k.bin')
    open(path, 'wb').write(img)
    qt = QTest(qemu, 'ssc337,flash-file=' + path, [])
    try:
        check('4 KiB pages: the IPL found by the SNI\'s geometry',
              qt.readl(IMI + 12), int.from_bytes(b'BL4K', 'little'))
        nand_page_read(qt, 5)
        check('4 KiB pages: a read past 4096 reaches the spare',
              fsp_run(qt, [0x03, 0x10, 0x04, 0], (4, 0, 0), (4, 0, 0))[1][:4],
              list(b'SPAR'))
    finally:
        qt.close()

    path = nand_image(tmp, 'nand-e.bin')
    qt = QTest(qemu, 'ssc338q,flash-file=' + path, [])
    try:
        check('infinity6e strap: DID key BIT4',
              qt.readw(0x1F0071C0) & 0x10BE, 0x10)
    finally:
        qt.close()

    for machine, says in (('ssc338q', b'DRAM size is unknown'),
                          ('ssc325de', b'DRAM size is unknown'),
                          ('ssc337de', b'')):
        r = subprocess.run([qemu, '-M', machine, '-display', 'none', '-S',
                            '-nodefaults', '-qmp', 'stdio'],
                           input=b'{"execute":"qmp_capabilities"}'
                                 b'{"execute":"quit"}',
                           capture_output=True, timeout=20)
        check(machine + ': says when its DRAM size is a guess',
              b'DRAM size is unknown' in r.stderr, bool(says))
    r = subprocess.run([qemu, '-M', 'ssc338q', '-m', '128M', '-display',
                        'none', '-S', '-nodefaults', '-qmp', 'stdio'],
                       input=b'{"execute":"qmp_capabilities"}'
                             b'{"execute":"quit"}',
                       capture_output=True, timeout=20)
    check('ssc338q: -m settles it', b'DRAM size is unknown' in r.stderr,
          False)

    path = os.path.join(tmp, 'nand-short.bin')
    data = bytearray(open(nand_image(tmp, 'nand-s.bin'), 'rb').read())
    open(path, 'wb').write(data[:0x200000])
    r = subprocess.run([qemu, '-M', 'ssc337,flash-file=' + path,
                        '-display', 'none', '-S'], capture_output=True,
                       stdin=subprocess.DEVNULL, timeout=20)
    check('an image without spares is refused by name',
          b'sstar-nand-image' in r.stderr, True)


def test_i6_bios(qemu, tmp):
    print('-bios: infinity6 has a 32 KiB mask ROM, the others 16 KiB')
    tag = b'MVX1##I6ga0348edCMN_ROM######XVM'
    path = os.path.join(tmp, 'rom32.bin')
    open(path, 'wb').write(bytes(0x7FE0) + tag)
    qt = QTest(qemu, 'ssc325', ['-bios', path])
    try:
        check('ssc325: the end of a 32 KiB ROM',
              b''.join(struct.pack('<I', qt.readl(0x7FE0 + i))
                       for i in range(0, 32, 4)), tag)
    finally:
        qt.close()
    big = os.path.join(tmp, 'rom33.bin')
    open(big, 'wb').write(bytes(0x8001))
    for machine, rom, size in (('ssc325', big, b'32 KiB'),
                               ('ssc337', path, b'16 KiB')):
        r = subprocess.run([qemu, '-M', machine, '-bios', rom, '-display',
                            'none', '-S'], capture_output=True,
                           stdin=subprocess.DEVNULL, timeout=20)
        check(machine + ': a longer ROM is refused, with the size',
              (r.returncode, size in r.stderr), (1, True))


def test_i6(qemu, tmp):
    print('infinity6 dies: straps, the MIU BIST, BDMA, card detect, the bond')
    path = i6_image(tmp, 'i6.bin')
    want = {'ssc325': 0xEF, 'ssc337': 0xF2, 'ssc338q': 0xF1, 'ssc377': 0xF9}
    for machine, chip in want.items():
        qt = QTest(qemu, machine + ',flash-file=' + path, [])
        try:
            check(machine + ': chip ID', qt.readw(riu(0x001E, 0)) & 0xFF, chip)
            check(machine + ': SPI NOR on the PM clkgen strap',
                  qt.readw(0x1F001C7C) >> 14 & 1, 1)
            check(machine + ': SPI NOR on the DID key strap',
                  qt.readw(0x1F0071C0) & 0x10BE, 0x20)
            check(machine + ': none of the SSD202D fuses',
                  qt.readw(0x1F004014), 0)
            check(machine + ': the IPL sets the DRAM size, not the model',
                  qt.readw(riu(0x1012, 0x69)), 0)
            # the BIST: 63 MiB of 0x5AA5, as the IPL runs it on 64 MiB
            qt.writew(riu(0x1012, 0x71), 0)
            qt.writew(riu(0x1012, 0x72), 0xFFFF)
            qt.writew(riu(0x1012, 0x73), 0x003E)
            qt.writew(riu(0x1012, 0x74), 0x5AA5)
            qt.writew(riu(0x1012, 0x70), 1)
            check(machine + ': BIST done', qt.readw(riu(0x1012, 0x70)) >> 15, 1)
            check(machine + ': BIST pattern in DRAM',
                  (qt.readb(0x20000000), qt.readb(0x20000001)), (0xA5, 0x5A))
            check(machine + ': BIST reaches IPL_CUST\'s header byte',
                  qt.readb(0x23D0001F), 0x5A)
            check(machine + ': BIST stops at 63 MiB',
                  qt.readb(0x20000000 + 0x3F00000), 0)
        finally:
            qt.close()

    # The I6E MMU: BDMA and the CPU reach the region through the table, an
    # address with no entry reaches nothing, and low DRAM is left alone.
    qt = QTest(qemu, 'ssc338q,flash-file=' + path, ['-m', '256M'])
    try:
        ctl = riu(0x1013, 0x50)
        qt.writew(ctl, 0x30)
        check('MMU: reset, init done', qt.readw(ctl) >> 7 & 1, 1)
        qt.writew(ctl, 0)
        qt.writew(ctl, 0x0333)
        qt.writew(riu(0x1013, 0x52), 0x186)
        qt.writew(riu(0x1013, 0x51), 0x8000)
        qt.writew(riu(0x1013, 0x5B), 1)
        qt.writel(0x20004000, 0x11223344)
        ch = riu(0x1002, 0)
        qt.writew(ch + 0x02 * 4, 0x4035)
        qt.writew(ch + 0x03 * 4, 0)
        qt.writew(ch + 0x04 * 4, 0x1234)
        qt.writew(ch + 0x05 * 4, 0)
        qt.writew(ch + 0x06 * 4, 0x0100)
        qt.writew(ch + 0x07 * 4, 0x3000)
        qt.writew(ch + 0x08 * 4, 4)
        qt.writew(ch + 0x09 * 4, 0)
        qt.writew(ch, 1)
        pa = 0x20000000 + (0x186 << 18) + 0x100
        check('MMU: BDMA to MIU 0x30000100 lands on the mapped page',
              qt.readl(pa), 0x21524F4E)
        check('MMU: the CPU sees it at 0x50000100', qt.readl(0x50000100),
              0x21524F4E)
        qt.writel(0x50000104, 0xCAFEF00D)
        check('MMU: a CPU write goes through', qt.readl(pa + 4), 0xCAFEF00D)
        qt.writel(0x50040000, 0xDEADBEEF)
        check('MMU: no entry reads nothing', qt.readl(0x50040000), 0)
        check('MMU: and no write reached DRAM', qt.readl(0x20000000 + 0x40000),
              0)
        qt.writew(ch + 0x06 * 4, 0x4000)
        qt.writew(ch + 0x07 * 4, 0x3004)
        qt.writew(ch, 1)
        check('MMU: a DMA miss spares the kernel\'s page table',
              qt.readl(0x20004000), 0x11223344)
        check('outside the region DRAM still repeats, for the IPL\'s sizing',
              qt.readl(0x30004000), 0x11223344)
    finally:
        qt.close()

    # the I6E FSP follows the bond, vendor halSERFLASH.c
    for bond, bank in ((0x00, 0x0016), (0x10, 0x100D), (0x30, 0x100D)):
        qt = QTest(qemu, 'ssc338q,bond=0x%x,flash-file=%s' % (bond, path), [])
        try:
            check('bond 0x%02x in CHIPTOP' % bond,
                  qt.readw(riu(0x101E, 0x48)), bond)
            base = riu(bank, 0)
            qt.writew(base + 0x60 * 4, 0x9F)
            qt.writew(base + 0x6A * 4, 1)
            qt.writew(base + 0x6B * 4, 3)
            qt.writew(base + 0x6C * 4, 0x0007)
            qt.writew(base + 0x6D * 4, 1)
            check('bond 0x%02x: RDID on FSP 0x%04x' % (bond, bank),
                  qt.readw(base + 0x65 * 4) & 0xFF, 0xEF)
        finally:
            qt.close()

    # Card detect is an input: firmware's writes do not move it
    card = os.path.join(tmp, 'i6-sd.img')
    open(card, 'wb').truncate(16 << 20)
    pad = {'ssc337': (riu(0x000F, 0x47), 4), 'ssc338q': (riu(0x103C, 0x11), 1),
           'ssc377': (riu(0x103E, 0x06), 1), 'ssd202d': (riu(0x000F, 0x47), 4)}
    for machine, (addr, bit) in pad.items():
        for sd, level in ((True, 0), (False, bit)):
            qt = QTest(qemu, machine, ['-drive', 'if=sd,format=raw,file=' + card]
                       if sd else [])
            try:
                qt.writew(addr, 0xFFFF if sd else 0)
                check('%s: CDZ %s a card' % (machine, 'with' if sd else
                                             'without'),
                      qt.readw(addr) & bit, level)
            finally:
                qt.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--qemu', default=os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        '../../qemu-src/build/qemu-system-arm'))
    args = ap.parse_args()
    tmp = tempfile.mkdtemp()
    atexit.register(shutil.rmtree, tmp, True)
    path = os.path.join(tmp, 'nor.bin')
    out = os.path.join(tmp, 'uart.out')
    pcap = os.path.join(tmp, 'net.pcap')
    disk = os.path.join(tmp, 'disk.img')
    mon = os.path.join(tmp, 'mon.sock')
    make_image(path)
    open(disk, 'wb').truncate(1 << 20)
    qt = QTest(args.qemu, 'ssr621q,flash-file=' + path,
               ['-chardev', 'file,id=c0,path=' + out, '-serial', 'chardev:c0',
                '-netdev', 'user,id=n0,restrict=on',
                '-net', 'nic,netdev=n0,model=sstar-emac',
                '-object', 'filter-dump,id=f0,netdev=n0,file=' + pcap,
                '-device', 'usb-kbd,bus=usb-bus.0',
                '-drive', 'if=ide,index=0,format=raw,file=' + disk,
                '-monitor', 'unix:%s,server=on,wait=off' % mon])
    try:
        test_boot_rom(qt)
        test_riu(qt)
        test_timer(qt)
        test_uart(qt, out)
        test_flash(qt, path)
        test_emac(qt, pcap)
        test_uhc(qt)
        test_sata(qt)
        test_display(qt)
        test_mop_crop(qt, mon)
        test_vpu(qt)
    finally:
        qt.close()
    test_migration(args.qemu, tmp, path)
    test_msc313e(args.qemu, tmp)
    test_msc316(args.qemu, tmp)
    test_msc316_lens(args.qemu, tmp)
    test_i3_ive(args.qemu, tmp)
    test_ive_irq(args.qemu, 'ssc373', IVE0, 85)
    test_ive_irq(args.qemu, 'ssc377d', 0x1F232000, 87)
    test_mercury6(args.qemu, tmp)
    test_m6_scl_jobs(args.qemu, tmp)
    test_m6_scl_rgb(args.qemu, tmp)
    test_ssc359g_nand(args.qemu, tmp)
    test_sensor_catalogue(args.qemu)
    test_msc313e_sd(args.qemu, tmp)
    test_ssc029(args.qemu, tmp)
    test_iford_imx335(args.qemu, tmp)
    test_ssc029_rtcpwc(args.qemu, tmp)
    test_ssc029_power_off(args.qemu, tmp)
    test_ssc029_smp(args.qemu, tmp)
    test_ssc034(args.qemu, tmp)
    test_ssc034_sd_venc(args.qemu, tmp)
    test_ssc385(args.qemu, tmp)
    test_ssc385_scl_overlay(args.qemu, tmp)
    test_iford_storage(args.qemu, tmp)
    test_infinity2m_rtcpwc(args.qemu, tmp)
    test_i6(args.qemu, tmp)
    test_i6_bios(args.qemu, tmp)
    test_nand(args.qemu, tmp)
    test_i6e_media(args.qemu, tmp)
    test_i6_media(args.qemu, tmp)
    test_sd2(args.qemu, tmp)
    test_i6_jpe(args.qemu, tmp)
    test_i6e_ring(args.qemu, tmp)
    test_i6_mask(args.qemu, tmp)
    test_i6_mfe(args.qemu, tmp)
    test_i6_mhe(args.qemu, tmp)
    test_i6_all_machines(args.qemu, tmp)
    test_ssc339g(args.qemu, tmp)
    test_ssc30kq(args.qemu, tmp)
    test_ssc378de(args.qemu, tmp)
    test_i6c_ipu_net(args.qemu, tmp)
    test_i6e_ipu_net(args.qemu, tmp)
    test_m6_ipu_net(args.qemu, tmp)
    test_ifado_ipu_net(args.qemu, tmp)
    test_i6e_two_sensors(args.qemu, tmp)
    test_ssc335(args.qemu, tmp)
    test_i6_osd(args.qemu, tmp)
    test_ifado(args.qemu, tmp)
    test_ipl_seal(args.qemu, tmp)
    test_ifado_sc431hai(args.qemu, tmp)
    test_ifado_media(args.qemu, tmp)
    test_guest_limits(args.qemu, tmp)
    test_i6_stats_audio(args.qemu, tmp)
    test_i6b0_media(args.qemu, tmp)
    test_i6b0_audio_out(args.qemu, tmp)
    test_i6c_media(args.qemu, tmp)
    test_i6c_cmdq_mask(args.qemu, tmp)
    test_cmdq_ring_end(args.qemu, tmp)
    test_i6c_wave5_two(args.qemu, tmp)
    test_i6c_wave5_ring_port(args.qemu, tmp)
    test_i6c_wave5_cascade(args.qemu, tmp)
    test_i6c_jpe_mmu(args.qemu, tmp)
    test_i6c_jpe_queue(args.qemu, tmp)
    test_i6c_cmdq_frame(args.qemu, tmp)
    test_i6c_ispscl(args.qemu, tmp)
    test_i6c_mmu_miss(args.qemu, tmp)
    test_i6c_scl_unset(args.qemu, tmp)
    test_i6c_scl_pitch(args.qemu, tmp)
    test_i6c_scl_ring(args.qemu, tmp)
    test_i6c_osd(args.qemu, tmp)
    test_i6c_imx335_window(args.qemu, tmp)
    test_i6c_bdma_irq(args.qemu, tmp)
    test_i6c_bdma_mmu(args.qemu, tmp)
    print('%d failure(s)' % failures)
    sys.exit(1 if failures else 0)


if __name__ == '__main__':
    main()
