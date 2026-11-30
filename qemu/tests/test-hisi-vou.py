#!/usr/bin/env python3
"""hisi-vou / hisi-hdmitx: the Hi3536CV100 / DV100 display, no guest needed.

QEMU runs each machine under qtest and this script plays the vendor U-Boot
VO driver (product/hiosd/vo/hi3536c, hi3536dv100: startvo / startgx /
startvl) register by register, then reads the picture back with the
monitor's screendump:

  - the channel's sync generator set to 720p60 (HAL_DISP_SetIntfSync's
    fields) gives a 1280x720 console;
  - the background is the mixer's YCbCr colour (the driver's
    Rgb2Yuv_full());
  - a graphics layer in ARGB1555 from a buffer in DRAM, at its display
    position, pixel alpha from va0 / va1 (A = 0 shows the background);
  - the same layer in ARGB8888 with half alpha, blended over it;
  - a video layer in YCbCr 4:2:0 semi-planar (NV21) under the graphics,
    in the mixer's priority order;
  - the vertical timing interrupt: latched each frame, masked status,
    write 1 to clear, the GIC line; regup cleared by the next frame;
  - HDMI TX: hot plug and PHY lock, and the sink's EDID read through the
    DDC master the driver uses (arbiter grant, FIFO, checksums).

The Hi3536CV100 drives channel DHD0 (0xc000) with G0 and V0 (VHD0); the
Hi3536DV100 driver's one channel ("DHD1") is the block's second (0xc400)
with G4 and V3 ("VHD1") on mixer 2.

    python3 qemu/tests/test-hisi-vou.py [--qemu PATH] [--out DIR]

--out keeps each machine's screendump (<machine>-argb1555.ppm, ...).
"""
import argparse
import os
import shutil
import socket
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from qtest_harness import QTest     # noqa: E402

VOU = 0x13020000
HDMI = 0x13000000
HDMI_PHY = 0x13030000
GICD = 0x10301000
DRAM = 0x80000000

MACHINES = {
    # channel base, mixer bkg/mix, mixer codes (video, gfx), layers,
    # the channel's interrupt bit, GIC SPI
    'hi3536cv100': dict(dhd=0xc000, bkg=0xb400, mix=0xb408, vcode=1,
                        gcode=2, g=0x6000, v=0x0800, bit=0x1, spi=30),
    'hi3536dv100': dict(dhd=0xc400, bkg=0xb420, mix=0xb428, vcode=3,
                        gcode=4, g=0x8000, v=0x3800, bit=0x10, spi=34),
}

failures = 0


def check(what, got, want):
    global failures
    ok = got == want
    failures += not ok
    print('  %s: %s (%s)' % ('PASS' if ok else 'FAIL', what,
                             hex(got) if isinstance(got, int) else got))


def near(a, b, tol=6):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


def rgb2yuv_full(r, g, b):
    """vou.c's Rgb2Yuv_full()"""
    y = (r * 76 + g * 150 + b * 29) >> 8
    cb = ((b * 130 - r * 44 - g * 86) >> 8) + 128
    cr = ((r * 130 - g * 109 - b * 21) >> 8) + 128
    return [max(0, min(255, v)) for v in (y, cb, cr)]


class VouTest(QTest):
    def step(self, ns):
        self.cmd('clock_step %d' % ns)


def screendump(qt, mon, path):
    """The console as (width, height, RGB bytes), through the monitor."""
    if os.path.exists(path):
        os.unlink(path)
    c = socket.socket(socket.AF_UNIX)
    c.connect(mon)
    c.sendall(('screendump %s\n' % path).encode())
    try:
        for _ in range(100):
            if os.path.exists(path):
                data = open(path, 'rb').read()
                hdr = data.split(b'\n', 3)
                if len(hdr) == 4:
                    w, h = map(int, hdr[1].split())
                    if len(hdr[3]) >= w * h * 3:
                        return w, h, hdr[3]
            time.sleep(0.1)
    finally:
        c.close()
    raise RuntimeError('no screendump in ' + path)


def px(img, x, y):
    w, h, d = img
    o = (y * w + x) * 3
    return tuple(d[o:o + 3])


def start_vo_720p60(qt, m):
    """VOU_DRV_Open for 720p60 (g_stSyncTiming), HDMI, background blue"""
    d = VOU + m['dhd']
    vact, vbb, vfb, hact, hbb, hfb = 720, 25, 5, 1280, 260, 110
    qt.writel(d + 0x08, (hact - 1) | (hbb - 1) << 16)       # HSYNC1
    qt.writel(d + 0x0c, (hfb - 1))                          # HSYNC2
    qt.writel(d + 0x04, (vact - 1) | (vbb - 1) << 12 | (vfb - 1) << 20)
    qt.writel(d + 0x10, 0)                                  # VPLUS
    qt.writel(d + 0x14, (40 - 1) | (5 - 1) << 16)           # PWR
    qt.writel(d + 0x1c, vact - 240)                         # VTTHD
    y, cb, cr = rgb2yuv_full(0, 0, 0xc0)
    qt.writel(VOU + m['bkg'], (y << 2) << 20 | (cb << 2) << 10 | (cr << 2))
    # VOU_DRV_DefLayerBindDev: video at priority 0, graphics at 2
    qt.writel(VOU + m['mix'], m['vcode'] | m['gcode'] << 8)
    qt.writel(d + 0x00, 1 << 31 | 1 << 4 | 1)               # intf_en, iop,
                                                            # regup


def start_gx(qt, m, addr, stride, x, y, w, h, fmt, va0, va1):
    """start_gx(): HAL_GRAPHIC_* / HAL_LAYER_* on the graphics layer"""
    g = VOU + m['g']
    qt.writel(g + 0x34, va0 << 24)                          # CKEYMAX va0
    qt.writel(g + 0x38, va1 << 24)                          # CKEYMIN va1
    qt.writel(g + 0x30, 1 << 12 | 0xff)                     # palpha, galpha
    qt.writel(g + 0x10, addr)
    qt.writel(g + 0x1c, stride >> 4)
    qt.writel(g + 0x20, (w - 1) | (h - 1) << 12)            # IRESO
    qt.writel(g + 0x80, x | y << 12)                        # DFPOS
    qt.writel(g + 0x84, (x + w - 1) | (y + h - 1) << 12)    # DLPOS
    qt.writel(g + 0x88, x | y << 12)                        # VFPOS
    qt.writel(g + 0x8c, (x + w - 1) | (y + h - 1) << 12)    # VLPOS
    qt.writel(g + 0x00, 1 << 31 | fmt)                      # surface_en
    qt.writel(g + 0x04, 1)                                  # regup


def start_vl(qt, m, addr, stride, x, y, w, h):
    """start_videolayer(): SP420, area 0, C plane after the aligned Y"""
    v = VOU + m['v']
    caddr = addr + stride * ((h + 15) & ~15)
    qt.writel(v + 0x00, 3)                                  # ifmt SP420
    qt.writel(v + 0x38, 0xff)                               # galpha
    qt.writel(v + 0x210, x | y << 12)                       # P0VFPOS
    qt.writel(v + 0x214, (x + w - 1) | (y + h - 1) << 12)   # P0VLPOS
    qt.writel(v + 0x200, w - 1)                             # P0RESO
    qt.writel(v + 0x204, addr)                              # P0LADDR
    qt.writel(v + 0x208, caddr)                             # P0CADDR
    qt.writel(v + 0x20c, stride | stride << 16)             # P0STRIDE
    qt.writel(v + 0x218, 1 << 5)                            # P0CTRL p0_en
    qt.writel(v + 0x00, 1 << 31 | 3)                        # surface_en
    qt.writel(v + 0x04, 1)
    return caddr


def argb1555(a, r, g, b):
    return (a << 15 | (r >> 3) << 10 | (g >> 3) << 5 | (b >> 3)).to_bytes(
        2, 'little')


def test_machine(args, name, m, out):
    print('%s: hisi-vou + hisi-hdmitx' % name)
    tmp = tempfile.mkdtemp()        # short: a socket path has 108 bytes
    mon = os.path.join(tmp, 'mon.sock')
    qt = VouTest(args.qemu, name,
                 ['-monitor', 'unix:%s,server=on,wait=off' % mon])
    try:
        img = screendump(qt, mon, os.path.join(tmp, 'off.ppm'))
        check('nothing enabled: a black 640x480', (img[0], img[1],
              px(img, 10, 10)), (640, 480, (0, 0, 0)))

        start_vo_720p60(qt, m)
        img = screendump(qt, mon, os.path.join(out, name + '-bg.ppm'))
        check('720p60 timing: 1280x720', (img[0], img[1]), (1280, 720))
        check('background: the mixer colour (blue)',
              near(px(img, 640, 360), (0, 0, 0xc0)), True)

        # The logo: 320x180 ARGB1555, four quadrants red / green / white /
        # yellow, a transparent (A = 0) band across the middle.
        W, H, X, Y = 320, 180, 100, 80
        buf = bytearray()
        for yy in range(H):
            for xx in range(W):
                if 80 <= yy < 100:
                    buf += argb1555(0, 0xff, 0xff, 0xff)
                    continue
                col = [[(0xff, 0, 0), (0, 0xff, 0)],
                       [(0xff, 0xff, 0xff), (0xff, 0xff, 0)]][yy >= 90][
                           xx >= W // 2]
                buf += argb1555(1, *col)
        FB = DRAM + 0x1000000
        qt.write(FB, bytes(buf))
        start_gx(qt, m, FB, W * 2, X, Y, W, H, 0x49, 0x00, 0xff)
        img = screendump(qt, mon, os.path.join(out, name + '-argb1555.ppm'))
        check('ARGB1555: red quadrant at its display position',
              (px(img, X, Y), px(img, X + 159, Y + 79)),
              ((0xff, 0, 0), (0xff, 0, 0)))
        check('ARGB1555: green, white, yellow quadrants',
              (px(img, X + 200, Y + 10), px(img, X + 10, Y + 150),
               px(img, X + 300, Y + 170)),
              ((0, 0xff, 0), (0xff, 0xff, 0xff), (0xff, 0xff, 0)))
        check('ARGB1555: A = 0 (va0 = 0) shows the background',
              near(px(img, X + 50, Y + 90), (0, 0, 0xc0)), True)
        check('ARGB1555: background outside the layer',
              (near(px(img, X - 1, Y), (0, 0, 0xc0)),
               near(px(img, X + W, Y + H), (0, 0, 0xc0))), (True, True))

        # ARGB8888, white at half alpha over the blue
        buf8 = (0x80ffffff).to_bytes(4, 'little') * (64 * 64)
        qt.write(FB + 0x100000, buf8)
        start_gx(qt, m, FB + 0x100000, 64 * 4, 600, 500, 64, 64, 0x68,
                 0, 0xff)
        img = screendump(qt, mon, os.path.join(out, name + '-argb8888.ppm'))
        check('ARGB8888: alpha 0x80 white over blue',
              near(px(img, 620, 520), (0x80, 0x80, 0xe0), 3), True)

        # back to the logo, and a video layer under it
        start_gx(qt, m, FB, W * 2, X, Y, W, H, 0x49, 0x00, 0xff)
        VW, VH, VX, VY = 320, 180, 200, 150
        YA = DRAM + 0x2000000
        ys, cb, cr = rgb2yuv_full(0xff, 0x80, 0)          # orange
        qt.write(YA, bytes([ys]) * (VW * VH))
        ca = start_vl(qt, m, YA, VW, VX, VY, VW, VH)
        qt.write(ca, bytes([cr, cb]) * (VW // 2 * VH // 2))   # NV21: V U
        img = screendump(qt, mon, os.path.join(out, name + '-video.ppm'))
        check('SP420 video layer: orange where only it is',
              near(px(img, VX + 300, VY + 150), (0xff, 0x80, 0), 8), True)
        check('graphics above video (mixer priority 2 over 0)',
              px(img, X + 300, Y + 170), (0xff, 0xff, 0))
        check('video shows through the logo\'s transparent band',
              near(px(img, VX + 100, Y + 90), (0xff, 0x80, 0), 8), True)

        # vsync
        qt.writel(VOU + 0x8, 0xffffffff)
        qt.writel(VOU + 0xc, m['bit'])                      # VOINTMSK
        qt.step(20_000_000)
        check('vertical timing interrupt latched (VOMSKINTSTA)',
              qt.readl(VOU + 0x8) & m['bit'], m['bit'])
        spi = 32 + m['spi']
        pend = qt.readl(GICD + 0x200 + spi // 32 * 4) >> (spi % 32) & 1
        check('GIC SPI %d pending' % m['spi'], pend, 1)
        check('regup cleared by the frame',
              (qt.readl(VOU + m['dhd']) & 1, qt.readl(VOU + m['g'] + 4)),
              (0, 0))
        qt.writel(VOU + 0x8, m['bit'])
        check('write 1 clears it', qt.readl(VOU + 0x8) & m['bit'], 0)
        qt.step(20_000_000)
        check('and the next frame sets it again',
              qt.readl(VOU + 0x8) & m['bit'], m['bit'])
        qt.writel(VOU + 0xc, 0)

        # HDMI TX
        check('HDMI hot plug + rx sense', qt.readl(HDMI + 0x4028), 3)
        check('PHY PLL locked', qt.readl(HDMI_PHY + 0x60) & 4, 4)
        qt.writel(HDMI + 0x68, 1)                           # ARB_REQ
        check('DDC arbiter grants the CPU', qt.readl(HDMI + 0x6c), 1)
        qt.writel(HDMI + 0x4c, 9)                           # FIFO clear
        qt.writel(HDMI + 0x44, 0xa0)                        # EDID, off 0
        qt.writel(HDMI + 0x40, 256 << 8)
        qt.writel(HDMI + 0x4c, 2)                           # read, no ack
        edid = bytearray()
        for _ in range(256):
            if qt.readl(HDMI + 0x48) & 0x20:                # FIFO empty
                break
            edid.append(qt.readl(HDMI + 0x38) & 0xff)
        check('EDID: 256 bytes, header, two good checksums',
              (len(edid), edid[:8].hex(), sum(edid[:128]) & 0xff,
               sum(edid[128:]) & 0xff),
              (256, '00ffffffffffff00', 0, 0))
        check('EDID: preferred 1920x1080 at 148.5 MHz, HDMI VSDB',
              (edid[54:56].hex(), edid[56] | (edid[58] >> 4) << 8,
               bytes(edid[128 + 20:128 + 23]).hex()),
              ('023a', 1920, '030c00'))
        qt.writel(HDMI + 0x68, 0)
        check('the grant follows the request down', qt.readl(HDMI + 0x6c), 0)
    finally:
        qt.close()
        shutil.rmtree(tmp, ignore_errors=True)


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser()
    ap.add_argument('--qemu', default=os.path.join(
        here, '../../qemu-src/build/qemu-system-arm'))
    ap.add_argument('--out', help='keep the screendumps here')
    ap.add_argument('machines', nargs='*', default=sorted(MACHINES))
    args = ap.parse_args()

    out = args.out or tempfile.mkdtemp()
    os.makedirs(out, exist_ok=True)
    for name in args.machines:
        test_machine(args, name, MACHINES[name], out)
    if not args.out:
        shutil.rmtree(out, ignore_errors=True)
    print('%d failure(s)' % failures)
    sys.exit(1 if failures else 0)


if __name__ == '__main__':
    main()
