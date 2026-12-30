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
  - rts-isp: the MCU's start and commands, frames of the scene in memory
  - rts-osd2: every pixel format blended; rts-jpgenc: a file Pillow decodes
  - xm-h1: a picture without headers in front of it, which ffmpeg decodes
  - rts-crypto: known answers; rts-audio: the tone, the pointers, the rate

Under TCG, a hand-assembled kernel run from a uImage: the bootm hand-over,
and the Lexra instructions the camera's programs use -- mazl, mflxc0 of
UserLocal, mthc1, a TLB entry's page frame, Radiax arithmetic, twin loads
and the hardware loop, and a LOPI interrupt unmasked while it is pending.
An -initrd is found through the command line, or refused.

    python3 qemu/tests/test-realtek-rts.py [--qemu PATH]
"""
import argparse, os, signal, struct, subprocess, sys, tempfile, time

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(__file__))
from qtest_harness import QTest  # noqa: E402

DDRC, DMAC, QSPI, DDRPHY = 0x18010000, 0x18020000, 0x18030000, 0x18080000
SD, ETH, GPIO, ADC = 0x18300000, 0x18400000, 0x18800000, 0x18840000
RTC, SYS, XIP = 0x18850000, 0x18860000, 0x1fc00000
XB2 = 0x18870000
ISP, OSD, JPG, H1 = 0x18040000, 0x1805c000, 0x1805e000, 0x18060000
AUDIO, CIPHER = 0x18500000, 0x18600000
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


# --- the media blocks --------------------------------------------------------

def isp_cmd(q, code, index=0, length=0, param=0, addr=0):
    """A mailbox command as rtscam_soc_exec_command() sends it."""
    q.writel(ISP + 0x44, param << 16 | addr)
    q.writel(ISP + 0x40, code << 16 | index << 8 | length)
    busy = q.readl(ISP + 0x48) >> 31
    q.cmd('clock_step 1000000')
    st = q.readl(ISP + 0x48)
    check(busy == 1 and not st >> 30 and q.readl(ISP + 0x508) & 1,
          'isp: command 0x%03x is done after a while' % code)
    q.writel(ISP + 0x508, 1)
    return b''.join(struct.pack('<I', q.readl(ISP + 0x1100 + i))
                    for i in range(0, length, 4))[:length]


def isp(q):
    w, h = 1280, 720
    q.writel(ISP + 0x500, 0xffffffff)
    q.writel(ISP + 0x504, 0xffffffff)
    q.writel(ISP + 0x404, 1)                            # stop the MCU
    equal(q.readl(ISP + 0x404) & 2, 2, 'isp: the MCU stops for its firmware')
    q.writel(ISP + 0x404, 4)
    q.cmd('clock_step 50000000')
    equal(q.readl(ISP + 0x48) >> 30, 0, 'isp: the firmware is up')
    q.writel(ISP + 0x508, 0xffffffff)
    equal(isp_cmd(q, 0x18e, length=8).split(b'\0')[0].lower(), b'sc1245',
          'isp: the sensor its firmware names')
    # a name of no length: refused, with nothing written past the answer
    q.writel(ISP + 0x40, 0x18e << 16)
    q.cmd('clock_step 1000000')
    equal(q.readl(ISP + 0x48) >> 30, 1, 'isp: a name of length 0 is refused')
    q.writel(ISP + 0x508, 1)
    # rtscam_soc_submit_buffer(), then the reset, as the driver starts
    q.writel(ISP + 0x260, 2)
    for i, at in enumerate((0x1000000, 0x1200000)):
        q.writel(ISP + 0x100 + 4 * i, at)
        q.writel(ISP + 0x180 + 4 * i, at + w * h)
        q.writel(ISP + 0x2a4, 0xc << 4 * i)
    q.writel(ISP + 0x264, 1)
    q.writel(ISP + 0x264, 0x100)
    isp_cmd(q, 0x202, 0, 0, w, h)
    q.cmd('clock_step 200000000')
    equal(q.readl(ISP + 0x2a4) & 0x88, 0x88,
          'isp: both buffers queued before the reset are filled')
    equal(q.readl(ISP + 0x50c) & 8, 8, 'isp: stream 0 raises its frame flag')
    y = q.read(0x1000000 + w * 360, w)
    bars = [y[w * (2 * i + 1) // 16] for i in range(8)]
    check(all(a > b for a, b in zip(bars, bars[1:])),
          'isp: the scene, eight grey bars %s' % bars)
    c = q.read(0x1000000 + w * h + w * 180, w)
    check(all(abs(v - 128) < 12 for v in c), 'isp: grey chroma')
    isp_cmd(q, 0x203)                                   # stop
    q.writel(ISP + 0x2a4, 0xcc)
    q.cmd('clock_step 200000000')
    equal(q.readl(ISP + 0x2a4) & 0x88, 0, 'isp: a stopped stream is still')
    # a buffer queued and never filled is the driver's again after a stop
    isp_cmd(q, 0x203)
    q.write(0x1000000, b'\x5a' * 64)
    q.write(0x1200000, b'\x5a' * 64)
    isp_cmd(q, 0x202, 0, 0, w, h)
    q.cmd('clock_step 200000000')
    check(q.read(0x1000000, 64) + q.read(0x1200000, 64) == b'\x5a' * 128,
          'isp: a restart does not fill the buffers of the run before')
    isp_cmd(q, 0x203)


def osd2(q):
    w, h, luma, chroma = 64, 16, 0x1400000, 0x1410000
    # a matrix whose rows are R, B and G alone: 1.0 is out of ten bits' reach
    for i, v in enumerate((256, 0, 0, 0, 0, 256, 0, 256, 0)):
        q.writel(OSD + 0x0c + 4 * i, v)
    table = bytearray(194)
    for at, bits in ((0, 5), (32, 5), (64, 5), (96, 1), (104, 4), (120, 4),
                     (136, 4), (152, 4), (168, 2), (172, 2), (176, 2),
                     (180, 2), (184, 1), (186, 1), (188, 1), (190, 1),
                     (192, 1)):
        for i in range(1 << bits):
            table[at + i] = i * 255 // ((1 << bits) - 1)
    q.write(0x1420000, bytes(table))

    def blend(fmt, pixels, bw, colour=0):
        q.write(luma, b'\x20' * (w * h))
        q.write(chroma, b'\x80' * (w * h // 2))
        q.write(0x1421000, pixels)
        base = 0x1422000
        cmds = [(0x00090000, w, h, luma, chroma, 0, 0, base + 32),
                (0x01090000, 0x1420000, 0, 0, 0, 0, 0, base + 64),
                (0x02030000, 8 << 16 | 2, bw << 16 | 1, 0x1421000,
                 2 << 8 | fmt, colour, 0, 0)]
        q.write(base, b''.join(struct.pack('<8I', *c) for c in cmds))
        q.writel(OSD + 0x40, 0xffffffff)
        q.writel(OSD + 0x04, base)
        q.writel(OSD, 1)
        busy = not q.readl(OSD + 0x38) & 1
        q.cmd('clock_step 1000000')
        check(busy and q.readl(OSD + 0x38) & 1 and
              q.readl(OSD + 0x40) == 3, 'osd2: format %d, the list ends' % fmt)
        return q.read(luma + 2 * w + 8, bw), q.read(luma + 2 * w, 8)

    red = lambda v: min(v + 16, 255)                    # noqa: E731
    y, left = blend(0, b'\xa0', 8, 0x00800000)
    equal(y, bytes([red(128), 32, red(128)] + [32] * 5),
          'osd2: 1 bpp, the first pixel at the top bit')
    equal(left, b'\x20' * 8, 'osd2: the picture beside it untouched')
    # opaque red, then transparent, in each format's ARGB
    for fmt, px in ((1, b'\xc4'), (2, b'\xf0\x30'),
                    (3, struct.pack('<2H', 0xfc00, 0x7c00)),
                    (4, struct.pack('<2H', 0xff00, 0x0f00)),
                    (5, struct.pack('<2I', 0xffff0000, 0x00ff0000))):
        y, _ = blend(fmt, px, 2)
        equal(y, bytes([255, 32]), 'osd2: format %d, opaque and clear' % fmt)
    y, _ = blend(5, struct.pack('<I', 0x80600000), 1)
    check(abs(y[0] - (32 * 127 + (0x60 + 16) * 128) // 255) <= 1,
          'osd2: half alpha mixes')


def picture(w, h):
    """NV12: a ramp and two flat colours"""
    y = bytes(min(16 + x * 200 // w + r, 235) for r in range(h)
              for x in range(w))
    uv = b''.join(b'\x60\xa0' * (w // 4) + b'\xa0\x60' * (w // 4)
                  for _ in range(h // 2))
    return y, uv


def jpgenc(q):
    w, h, src, out = 64, 48, 0x1500000, 0x1510000
    y, uv = picture(w, h)
    q.write(src, y + uv)
    q.writel(JPG + 0x1c, 2)
    for i in range(128):
        q.writel(JPG + 0x20, i << 24 | 2)
        q.writel(JPG + 0x1c, 3)
    for reg, v in ((0x04, 1 << 3), (0x08, h << 16 | w), (0x30, w),
                   (0x34, src), (0x38, src + w * h), (0x3c, out),
                   (0x40, 0x10000), (0x60, 6), (0x64, 0xffffffff), (0x00, 1)):
        q.writel(JPG + reg, v)
    busy = not q.readl(JPG) & 4
    q.cmd('clock_step 10000000')
    check(busy and q.readl(JPG) & 4 and q.readl(JPG + 0x64) == 4,
          'jpgenc: done after a while')
    data = q.read(out, q.readl(JPG + 0x44))
    check(data[:2] == b'\xff\xd8' and data[-2:] == b'\xff\xd9',
          'jpgenc: a whole file, %d bytes' % len(data))
    try:
        from PIL import Image
        import io
    except ImportError:
        print('skip jpgenc: no Pillow to decode the file')
    else:
        im = Image.open(io.BytesIO(data))
        im.draft('YCbCr', None)
        raw = im.convert('YCbCr').tobytes()
        px = [raw[i:i + 3] for i in range(0, len(raw), 3)]
        check(im.size == (w, h) and
              max(abs(px[i][0] - y[i]) for i in range(w * h)) <= 6 and
              abs(px[8][1] - 0x60) < 4 and abs(px[8][2] - 0xa0) < 4,
              'jpgenc: the picture decodes to the source')
    q.writel(JPG + 0x64, 0xffffffff)
    q.writel(JPG + 0x40, 700)
    q.writel(JPG, 1)
    q.cmd('clock_step 10000000')
    equal(q.readl(JPG + 0x64), 2, 'jpgenc: a buffer too small is reported')


class Bits:
    def __init__(self):
        self.s = ''

    def u(self, v, n):
        self.s += format(v, '0%db' % n)
        return self

    def ue(self, v):
        self.s += '0' * (len(bin(v + 1)) - 3) + bin(v + 1)[2:]
        return self

    def nal(self, head):
        s = self.s + '1'
        s += '0' * (-len(s) % 8)
        body = bytes(int(s[i:i + 8], 2) for i in range(0, len(s), 8))
        out = bytearray()
        for b in body:
            if len(out) > 1 and not out[-1] | out[-2] and b < 4:
                out.append(3)
            out.append(b)
        return b'\0\0\0\1' + bytes([head]) + bytes(out)


def h264(q, tmp):
    w, h, src, out, qp = 64, 48, 0x1600000, 0x1610000, 26
    equal(q.readl(H1) >> 16, 0x4831, 'h1: the product the library takes')
    y, uv = picture(w, h)
    q.write(src, y + uv)
    q.write(out - 512, bytes(512))
    ctrl = w // 16 << 19 | h // 16 << 10 | 1 << 3 | 3 << 1
    for reg, v in ((0x14, out), (0x2c, src), (0x30, src + w * h),
                   (0x3c, w << 12 | 1 << 2), (0x40, 30 << 26 | 2 << 13),
                   (0x44, 0), (0x48, 1 << 21 | 1 << 18), (0x60, 0x10000),
                   (0x6c, qp << 26), (0x38, ctrl), (0x38, ctrl | 1)):
        q.writel(H1 + reg, v)
    equal(q.readl(H1 + 4), 0, 'h1: a job takes time')
    q.cmd('clock_step 1000000')
    equal(q.readl(H1 + 4) & 5, 5, 'h1: the picture is done')
    data = q.read(out, q.readl(H1 + 0x60) // 8)
    equal(data[:5], b'\0\0\0\1\x65', 'h1: an IDR slice')
    # the headers the vendor's library writes elsewhere: High, 16-bit
    # frame_num, POC type 2; CABAC, QP 30, chroma offset 2, 8x8 transform
    sps = Bits().u(100, 8).u(0, 8).u(41, 8).ue(0).ue(1).ue(0).ue(0).u(0, 2)
    sps.ue(12).ue(2).ue(1).u(0, 1).ue(w // 16 - 1).ue(h // 16 - 1)
    sps.u(1, 1).u(1, 1).u(0, 1).u(0, 1)
    pps = Bits().ue(0).ue(0).u(1, 1).u(0, 1).ue(0).ue(0).ue(0).u(0, 3)
    pps.ue(7).ue(0).ue(3).u(1, 1).u(0, 2).u(1, 1).u(0, 1).ue(3)
    path = os.path.join(tmp, 'h1.h264')
    open(path, 'wb').write(sps.nal(0x67) + pps.nal(0x68) + data)
    try:
        r = subprocess.run(['ffmpeg', '-v', 'error', '-i', path, '-pix_fmt',
                            'yuv420p', '-f', 'rawvideo', '-'],
                           capture_output=True)
    except FileNotFoundError:
        print('skip h1: no ffmpeg to decode the picture')
        return
    got = r.stdout
    check(not r.stderr and len(got) == w * h * 3 // 2 and
          sum(abs(a - b) for a, b in zip(got, y)) / (w * h) < 8,
          'h1: ffmpeg decodes it to the source %s' % r.stderr.decode()[:200])


def cipher(q, ctl, key, iv, data):
    for i in range(0, len(key), 4):
        q.writel(CIPHER + i, int.from_bytes(key[i:i + 4], 'big'))
    for i in range(0, len(iv), 4):
        q.writel(CIPHER + 0x20 + i, int.from_bytes(iv[i:i + 4], 'big'))
    a, b, tables = 0x1700000, 0x1710000, 0x1720000
    q.write(a, data)
    q.write(b, bytes(len(data)))
    # the input in two pieces, as a scatterlist is
    n = len(data) // 2 & ~7
    q.write(tables, struct.pack('<6I', a, n, a + n, len(data) - n, b,
                                len(data)))
    for reg, v in ((0x40, tables), (0x44, 2), (0x48, tables + 16), (0x4c, 1),
                   (0x64, len(data)), (0x58, 1), (0x50, ctl | 1)):
        q.writel(CIPHER + reg, v)
    q.cmd('clock_step 1000000')
    if q.readl(CIPHER + 0x58) != 1 or not q.readl(CIPHER + 0x5c) & 1:
        return None
    return q.read(b, len(data))


def crypto(q):
    h = bytes.fromhex
    k128 = h('2b7e151628aed2a6abf7158809cf4f3c')
    text = h('6bc1bee22e409f96e93d7e117393172aae2d8a571e03ac9c9eb76fac45af8e51')
    ivec = bytes(range(16))
    plain = b'I would like the '
    ker = b'chicken teriyaki'
    cs3 = h('c6353568f2bf8cb4d8a580362da7ff7f97')
    known = (                                   # SP 800-38A, RFC 3962
        ('AES-128 ECB', 0, k128, b'', text,
         h('3ad77bb40d7a3660a89ecaf32466ef97f5d3d58503b9699de785895a96fdbaaf')),
        ('AES-256 ECB', 2 << 10,
         h('603deb1015ca71be2b73aef0857d77811f352c073b6108d72d9810a30914dff4'),
         b'', text,
         h('f3eed1bdb5d2a03c064b5a7e3db181f8591ccb10d410ed26dc5ba74a31362870')),
        ('AES-192 ECB', 1 << 10,
         h('8e73b0f7da0e6452c810f32b809079e562f8ead2522c6b7b'), b'', text,
         h('bd334f1d6e45f25ff712a214571fa5cc974104846d0ad3ad7734ecb3ecee4eef')),
        ('AES-128 CBC', 1 << 5, k128, ivec, text,
         h('7649abac8119b246cee98e9b12e9197d5086cb9b507219ee95db113a917678b2')),
        ('AES-128 CTR', 5 << 5, k128, h('f0f1f2f3f4f5f6f7f8f9fafbfcfdfeff'),
         text,
         h('874d6191b620e3261bef6864990db6ce9806f66b7970fdff8617187bb9fffdff')),
        ('AES-128 CBC-CS3', 4 << 5, ker, bytes(16), plain, cs3),
        ('AES-128 CBC-CS2', 3 << 5, ker, bytes(16), plain, cs3),
        ('AES-128 CBC-CS1', 2 << 5, ker, bytes(16), plain,
         cs3[16:] + cs3[:16]),
    )
    for name, ctl, key, iv, pt, ct in known:
        equal(cipher(q, ctl, key, iv, pt), ct, 'crypto: %s encrypts' % name)
        equal(cipher(q, ctl | 8, key, iv, ct), pt, 'crypto: and decrypts')
    key, pt = h('133457799bbcdff1'), h('0123456789abcdef') * 2
    got = cipher(q, 1 << 8, key, b'', pt)
    if got is None:
        print('skip crypto: this QEMU has no DES')
    else:
        equal(got, h('85e813540f0ab405') * 2, 'crypto: DES encrypts')
        got = cipher(q, 2 << 8, key * 3, b'', pt)
        equal(got, h('85e813540f0ab405') * 2, 'crypto: 3DES encrypts')


def audio(q):
    buf, size = 0x1800000, 0x2000
    q.writel(AUDIO + 0x98, 7 << 23 | 7 << 16)           # 8 kHz
    q.writel(AUDIO + 0x30, 2 << 2)                      # one channel
    for reg, v in ((0x08, buf), (0x0c, size), (0x14, buf),
                   (0x3c, 1 << 20 | 160), (0x4c, 0x11), (0x50, 0xff),
                   (0x28, 2)):
        q.writel(AUDIO + reg, v)
    q.cmd('clock_step 10000000')
    equal(q.readl(AUDIO + 0x50) & 1, 0, 'audio: half a period, no interrupt')
    q.cmd('clock_step 90000000')
    equal(q.readl(AUDIO + 0x50) & 1, 1, 'audio: capture interrupts')
    equal(q.readl(AUDIO + 0x14) - buf, 800 * 4,
          'audio: 100 ms at 8 kHz are 800 samples')
    q.writel(AUDIO + 0x28, 0)
    # as rlx_pcm_copy() turns them into 16 bits
    v = [((x << 7 & 0xffffffff) >> 16 ^ 0x8000) - 0x8000
         for x in struct.unpack('<800I', q.read(buf, 3200))]
    up = sum(a < 0 <= b for a, b in zip(v, v[1:]))
    check(max(v) > 2000 and min(v) < -2000 and 98 <= up <= 100,
          'audio: a 1 kHz tone')
    for reg, x in ((0x18, buf), (0x1c, size), (0x20, buf), (0x50, 0xff),
                   (0x48, 1 << 20 | 160), (0x28, 1)):
        q.writel(AUDIO + reg, x)
    q.cmd('clock_step 50000000')
    equal(q.readl(AUDIO + 0x50) & 0x10, 0x10, 'audio: playback interrupts')


def rtc_alarm(qemu, tmp):
    """The host's clock runs on while QEMU does not: an alarm still comes."""
    q = QTest(qemu, 'rts3903,flash-file=' + os.path.join(tmp, 'flash.bin'))
    try:
        now = q.readl(RTC + 0x18)
        for i, at in enumerate((now + 2, now + 60, now - 5)):
            q.writel(RTC + 0x44 + 4 * i, at)
        q.writel(RTC + 0x40, 7)
        equal(q.readl(XB2 + 0x14) >> 4 & 7, 0, 'rtc: no alarm yet')
        q.proc.send_signal(signal.SIGSTOP)
        time.sleep(4)
        q.proc.send_signal(signal.SIGCONT)
        for _ in range(100):
            if q.readl(XB2 + 0x14) >> 4 & 7:
                break
            time.sleep(0.01)
        equal(q.readl(XB2 + 0x14) >> 4 & 7, 1,
              'rtc: a late alarm, and neither a future nor a past one')
    finally:
        q.close()


def media(qemu, tmp):
    q = QTest(qemu, 'rts3903,flash-file=' + os.path.join(tmp, 'flash.bin'))
    try:
        isp(q)
        osd2(q)
        jpgenc(q)
        h264(q, tmp)
        crypto(q)
        audio(q)
    finally:
        q.close()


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

    a.li(T0, 0x18840f00)
    a(0x40801000 | T0 << 16, 0, 0, 0)                   # mtc0 t0, EntryLo0
    a(0x40001000 | T1 << 16, 0)                         # mfc0 t1, EntryLo0
    a.out(T1, 0x18840f00, "EntryLo0: a page frame among the peripherals")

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

    # The CP0 timer, LOPI 7, comes while it is masked and is taken once it
    # is not: its vector is IntVec + 8 * 7
    a.li(T0, 0x00ff0000)
    a(0x40e80000, 0x40e00000, 0x40690000)               # EStatus: on, off
    a.out(T1, 0, 'mtlxc0 of $zero')
    a.li(T0, a.pc() + 4 * 25 - 8 * 7)                   # 25 words on
    a(0x40e81000)                                       # IntVec
    a(0x40086000, 0x35080001, 0x40886000, 0, 0)         # Status.IEc on
    a(0x40084800, 0x25084000, 0x40885800)               # Compare: soon
    a(0x40680800, 0x00084dc2, 0x31290001,               # t1 = ECause bit 23
      0x1120fffc, 0)                                    # beqz t1, back
    a(0x240b0000)                                       # li t3, 0
    a(0x3c080080, 0x40e80000)                           # EStatus: bit 23
    a(0x24091000, 0x2529ffff, 0x1520fffe, 0)            # wait a little
    a(0x10000003, 0)                                    # b done
    a(0x240b0001, 0)                                    # the vector: t3 = 1
    a(0x40e00000)                                       # done: masked again
    a.out(T3, 1, 'a LOPI line unmasked while it is pending')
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


def initrd(qemu, tmp):
    """Over the uImage that cpu() leaves."""
    img, rd = os.path.join(tmp, 'uImage'), os.path.join(tmp, 'initrd')
    data = os.urandom(10001)
    open(rd, 'wb').write(data)
    q = QTest(qemu, 'rts3903', ('-kernel', img, '-initrd', rd, '-append',
                                'one=1'))
    try:
        words = q.read(0x2800, 0x200).split(b'\0')
        want = [w.split(b'=')[1] for w in words if w.startswith(b'rd_')]
        check(len(want) == 2 and int(want[1]) == len(data),
              'initrd: rd_start and rd_size %s' % want)
        at = int(want[0], 16) - 0x80000000 if want else 0
        check(at % 4096 == 0 and q.read(at, len(data)) == data,
              'initrd: in the RAM at rd_start')
    finally:
        q.close()
    check('error' not in q.err and 'initrd' not in q.err,
          'initrd: loaded without a word')
    with open(rd, 'wb') as f:
        f.truncate(100 * MIB)
    for path, what in ((rd, 'larger than the RAM'),
                       (rd + '.none', 'that is not there')):
        p = subprocess.run([qemu, '-M', 'rts3903', '-S', '-kernel', img,
                            '-initrd', path, '-display', 'none', '-nic',
                            'none', '-monitor', 'none', '-serial', 'null'],
                           stdin=subprocess.DEVNULL, capture_output=True,
                           text=True, timeout=20)
        check(p.returncode == 1 and path in p.stderr,
              'initrd: one %s is refused' % what)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--qemu', default=os.path.join(os.path.dirname(__file__),
                    '..', '..', 'qemu-src', 'build', 'qemu-system-mipsel'))
    a = ap.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        devices(a.qemu, tmp)
        rtc_alarm(a.qemu, tmp)
        media(a.qemu, tmp)
        cpu(a.qemu, tmp)
        initrd(a.qemu, tmp)
    print('%d failure(s)' % fails)
    sys.exit(fails != 0)


main()
