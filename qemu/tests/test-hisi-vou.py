#!/usr/bin/env python3
"""hisi-vou / hisi-hdmitx: the HiSilicon NVR display, no guest needed.

QEMU runs each machine under qtest and this script plays the vendor U-Boot
VO driver (product/hiosd/vo/hi3536c, hi3536dv100, hi3520d, hi3521d: startvo /
startgx / startvl) register by register, then reads the picture back with
the monitor's screendump:

  - the channel's sync generator set to 720p60 (HAL_DISP_SetIntfSync's
    fields) gives a 1280x720 console;
  - the background is the mixer's YCbCr colour (the driver's Rgb2Yuv_full()
    on Hi3536, Rgb2Yuv() on Hi3520D);
  - a graphics layer in ARGB1555 from a buffer in DRAM, at its display
    position, pixel alpha from va0 / va1 (A = 0 shows the background);
  - the same layer in ARGB8888 with half alpha, blended over it;
  - a video layer in YCbCr 4:2:0 semi-planar (NV21) under the graphics,
    in the mixer's priority order;
  - the graphics layer's colour key: a magenta hole in an opaque UI shows
    the video beneath it, with the key range and mask HiFB's
    FBIOPUT_COLORKEY programs (HIFB_DRV_ColorConvert) in ARGB8888 and in
    ARGB1555; a colour one step off the key stays; mode 1 keys the
    colours outside the range instead;
  - the vertical timing interrupt: latched each frame, masked status,
    write 1 to clear, the GIC line; regup cleared by the next frame;
  - HDMI TX: hot plug, and the sink's EDID read through the DDC master
    the driver uses (Hi3536: hisiv100 PWD master with its arbiter grant,
    PHY lock; Hi3520D: the SiI9134 master DDC, TMDS clock stable, an AVI
    InfoFrame's enable clearing without repeat).

The Hi3536CV100 drives channel DHD0 (0xc000) with G0 and V0 (VHD0); the
Hi3536DV100 driver's one channel ("DHD1") is the block's second (0xc400)
with G4 and V3 ("VHD1") on mixer 2. The Hi3520DV200's older map has DHD0
at 0xa000, G0 at 0x9000 and VHD0 at 0x0000.

    python3 qemu/tests/test-hisi-vou.py [--qemu PATH] [--out DIR] [machine...]

--out keeps each machine's screendump (<machine>-argb1555.ppm, ...).
"""
import argparse
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from qtest_harness import QTest     # noqa: E402

DRAM = 0x80000000

# Hi3536CV100 / DV100 (vou_reg.h of hi3536c / hi3536dv100)
V400 = dict(vou=0x13020000, sta=0x04, msksta=0x08, msk=0x0c,
            iop=1 << 4, regup=1, bkg_bits=10, full=True,
            g_addr=0x10, g_stride=0x1c, g_shift=4, g_ireso=0x20,
            g_cbm=0x30, g_kmax=0x34, g_kmin=0x38, g_cmask=0x3c,
            g_df=0x80, g_dl=0x84,
            v_cbm=0x38, v_area=0x200, v_area_en=None,
            hdmi='v2', gicd=0x10301000)
# Hi3520DV200 (vou_reg.h of hi3520d, offsets compiled from VOU_REGS_S)
V300 = dict(vou=0x205c0000, sta=0xce04, msksta=0xce08, msk=0xce0c,
            iop=1 << 7, regup=0, bkg_bits=8, full=False,
            g_addr=0x08, g_stride=0x0c, g_shift=0, g_ireso=0x20,
            g_cbm=0x10, g_kmax=0x14, g_kmin=0x18, g_cmask=0x1c,
            g_df=0x2c, g_dl=0x30,
            v_cbm=0x34, v_area=0x400, v_area_en=0xc04,
            hdmi='sii', tx=0x201f0000,
            gicd=None)     # a9mpcore: secure GIC, see below

MACHINES = {
    # channel, mixer bkg / mix and its codes (video, graphics), the layers,
    # the channel's interrupt bit, GIC SPI
    'hi3536cv100': dict(V400, dhd=0xc000, bkg=0xb400, mix=0xb408, vcode=1,
                        gcode=2, g=0x6000, v=0x0800, bit=0x1, spi=30),
    # Hi3521DV100 / Hi3520DV400: Hi3536CV100's VO (the vendor's vo/hi3521d)
    'hi3521dv100': dict(V400, dhd=0xc000, bkg=0xb400, mix=0xb408, vcode=1,
                        gcode=2, g=0x6000, v=0x0800, bit=0x1, spi=30),
    'hi3520dv400': dict(V400, dhd=0xc000, bkg=0xb400, mix=0xb408, vcode=1,
                        gcode=2, g=0x6000, v=0x0800, bit=0x1, spi=30),
    'hi3536dv100': dict(V400, dhd=0xc400, bkg=0xb420, mix=0xb428, vcode=3,
                        gcode=4, g=0x8000, v=0x3800, bit=0x10, spi=34),
    # Hi3521A / Hi3520DV300 (one die): the Hi3536 VO block, driven like the
    # DV100's (vou/hi3521a: "DHD1", G4, VHD1), with the Hi3520D's SiI9134
    # HDMI TX at 0x13010000
    'hi3521a': dict(V400, dhd=0xc400, bkg=0xb420, mix=0xb428, vcode=3,
                    gcode=4, g=0x8000, v=0x3800, bit=0x10, spi=30,
                    hdmi='sii', tx=0x13010000),
    'hi3520dv300': dict(V400, dhd=0xc400, bkg=0xb420, mix=0xb428, vcode=3,
                        gcode=4, g=0x8000, v=0x3800, bit=0x10, spi=30,
                        hdmi='sii', tx=0x13010000),
    # Hi3536 V100: the CV100's layout and channel; DRAM at 0x40000000, the
    # A17 MPCore's GIC, no HDMI TX model (a Silicon Image core)
    'hi3536': dict(V400, dhd=0xc000, bkg=0xb400, mix=0xb408, vcode=1,
                   gcode=2, g=0x6000, v=0x0800, bit=0x1, spi=30,
                   dram=0x40000000, gicd=0x1fff1000, hdmi=None),
    'hi3520dv200': dict(V300, dhd=0xa000, bkg=0x9e00, mix=0x9e14, vcode=1,
                        gcode=9, g=0x9000, v=0x0000, bit=0x10, spi=35),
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


def rgb2yuv(m, r, g, b):
    """Hi3536 vou.c's Rgb2Yuv_full(), Hi3520D vou.c's Rgb2Yuv()"""
    if m['full']:
        y = (r * 76 + g * 150 + b * 29) >> 8
        cb = ((b * 130 - r * 44 - g * 86) >> 8) + 128
        cr = ((r * 130 - g * 109 - b * 21) >> 8) + 128
    else:
        y = (r * 66 + g * 129 + b * 25) // 256 + 16
        cb = int((b * 112 - r * 38 - g * 74) / 256) + 128
        cr = int((r * 112 - g * 94 - b * 18) / 256) + 128
    return [max(0, min(255, v)) for v in (y, cb, cr)]


class VouTest(QTest):
    irq = None              # the intercepted line's last level

    def cmd(self, line):
        self.f.write(line + '\n')
        self.f.flush()
        while True:
            r = self.f.readline().strip()
            if r.startswith('IRQ raise'):
                self.irq = 1
            elif r.startswith('IRQ lower'):
                self.irq = 0
            elif r.startswith(('OK', 'FAIL', 'ERR')):
                return r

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
    """VOU_DRV_Open for 720p60 (g_stSyncTiming), background blue"""
    d = m['vou'] + m['dhd']
    vact, vbb, vfb, hact, hbb, hfb = 720, 25, 5, 1280, 260, 110
    qt.writel(d + 0x08, (hact - 1) | (hbb - 1) << 16)       # HSYNC1
    qt.writel(d + 0x0c, (hfb - 1))                          # HSYNC2
    qt.writel(d + 0x04, (vact - 1) | (vbb - 1) << 12 | (vfb - 1) << 20)
    qt.writel(d + 0x10, 0)                                  # VPLUS
    qt.writel(d + 0x14, (40 - 1) | (5 - 1) << 16)           # PWR
    qt.writel(d + 0x1c, vact - 240)                         # VTTHD
    y, cb, cr = rgb2yuv(m, 0, 0, 0xc0)
    bb = m['bkg_bits']
    sh = bb - 8
    qt.writel(m['vou'] + m['bkg'],
              (y << sh) << 2 * bb | (cb << sh) << bb | (cr << sh))
    # VOU_DRV_DefLayerBindDev: video at priority 0, graphics at 2
    qt.writel(m['vou'] + m['mix'], m['vcode'] | m['gcode'] << 8)
    qt.writel(d + 0x00, 1 << 31 | m['iop'] | m['regup'])    # intf_en, iop


def start_gx(qt, m, addr, stride, x, y, w, h, fmt, va0, va1):
    """start_gx(): HAL_GRAPHIC_* / HAL_LAYER_* on the graphics layer"""
    g = m['vou'] + m['g']
    qt.writel(g + m['g_kmax'], va0 << 24)                   # CKEYMAX va0
    qt.writel(g + m['g_kmin'], va1 << 24)                   # CKEYMIN va1
    qt.writel(g + m['g_cbm'], 1 << 12 | 0xff)               # palpha, galpha
    qt.writel(g + m['g_addr'], addr)
    qt.writel(g + m['g_stride'], stride >> m['g_shift'])
    qt.writel(g + m['g_ireso'], (w - 1) | (h - 1) << 12)
    qt.writel(g + m['g_df'], x | y << 12)                   # DFPOS
    qt.writel(g + m['g_dl'], (x + w - 1) | (y + h - 1) << 12)
    qt.writel(g + 0x00, 1 << 31 | fmt)                      # surface_en
    qt.writel(g + 0x04, 1)                                  # regup


def start_vl(qt, m, addr, stride, x, y, w, h):
    """start_videolayer(): SP420, area 0, C plane after the aligned Y"""
    v = m['vou'] + m['v']
    a = v + m['v_area']
    caddr = addr + stride * ((h + 15) & ~15)
    qt.writel(v + 0x00, 3)                                  # ifmt SP420
    qt.writel(v + m['v_cbm'], 0xff)                         # galpha
    qt.writel(a + 0x10, x | y << 12)                        # P0VFPOS
    qt.writel(a + 0x14, (x + w - 1) | (y + h - 1) << 12)    # P0VLPOS
    qt.writel(a + 0x00, w - 1)                              # P0RESO
    qt.writel(a + 0x04, addr)                               # P0LADDR
    qt.writel(a + 0x08, caddr)                              # P0CADDR
    qt.writel(a + 0x0c, stride | stride << 16)              # P0STRIDE
    if m['v_area_en'] is None:
        qt.writel(a + 0x18, 1 << 5)                         # P0CTRL p0_en
    else:
        qt.writel(v + m['v_area_en'], 1)                    # REGIONEN p0
    qt.writel(v + 0x00, 1 << 31 | 3)                        # surface_en
    qt.writel(v + 0x04, 1)
    return caddr


def argb1555(a, r, g, b):
    return (a << 15 | (r >> 3) << 10 | (g >> 3) << 5 | (b >> 3)).to_bytes(
        2, 'little')


def hifb_colorkey(qt, m, key, bits, va0, va1, mode=0):
    """HIFB_DRV_ColorConvert + HAL_GRAPHIC_SetColorKey*: key is the pixel
    value in the layer's format, bits its R / G / B widths (offsets from
    the top down); the range is the key widened to 8 bits, up to the
    bits the blue lacks, and the mask is each component's own bits"""
    g = m['vou'] + m['g']
    rl, gl, bl = bits
    r = (key >> (gl + bl)) << (8 - rl) & 0xff
    gr = (key >> bl) << (8 - gl) & 0xff
    b = key << (8 - bl) & 0xff
    low = 0xff >> bl
    kmin = r << 16 | gr << 8 | b
    kmax = (r | low) << 16 | (gr | low) << 8 | (b | low)
    msk = (~(0xff >> rl) & 0xff) << 16 | (~(0xff >> gl) & 0xff) << 8 | \
        (~(0xff >> bl) & 0xff)
    qt.writel(g + m['g_kmax'], va0 << 24 | kmax)
    qt.writel(g + m['g_kmin'], va1 << 24 | kmin)
    qt.writel(g + m['g_cmask'], msk)
    qt.writel(g + m['g_cbm'], 1 << 14 | mode << 15 | 1 << 12 | 0xff)


def test_colorkey(qt, m, mon, out, name, video, bg):
    """An opaque grey UI over the video with a magenta hole keyed out"""
    VX, VY, VW, VH = video
    W, H, X, Y = 320, 180, 100, 80
    HX0, HY0, HX1, HY1 = 150, 90, 250, 150      # the hole, layer coords
    NX = 200                                    # a column one step off
    grey = (0x60, 0x60, 0x60)
    orange = (0xff, 0x80, 0)
    hole = (X + 170, Y + 110)                   # on the video, in the hole
    off = (X + NX, Y + 100)                     # the near-magenta column
    ui = (X + 120, Y + 120)                     # grey UI over the video
    FB = m.get('dram', DRAM) + 0x1400000
    for fmt, bits in ((0x68, (8, 8, 8)), (0x49, (5, 5, 5))):
        buf = bytearray()
        for yy in range(H):
            for xx in range(W):
                inside = HX0 <= xx < HX1 and HY0 <= yy < HY1
                c = (0xff, 0, 0xff) if inside else grey
                if inside and xx == NX:
                    c = (0xf7, 0, 0xff)         # off in ARGB1555 too
                if fmt == 0x68:
                    buf += (0xff000000 | c[0] << 16 | c[1] << 8 |
                            c[2]).to_bytes(4, 'little')
                else:
                    buf += argb1555(1, *c)
        qt.write(FB, bytes(buf))
        bpp = 4 if fmt == 0x68 else 2
        tag = 'ARGB8888' if fmt == 0x68 else 'ARGB1555'
        start_gx(qt, m, FB, W * bpp, X, Y, W, H, fmt, 0x00, 0xff)
        img = screendump(qt, mon, os.path.join(out, name + '-nokey.ppm'))
        check('%s, no key: the hole is magenta' % tag,
              px(img, *hole), (0xff, 0, 0xff))
        key = 0xff00ff if fmt == 0x68 else 0x7c1f
        hifb_colorkey(qt, m, key, bits, 0x00, 0xff)
        img = screendump(qt, mon, os.path.join(
            out, '%s-colorkey-%s.ppm' % (name, tag.lower())))
        check('%s keyed: the video shows in the hole' % tag,
              near(px(img, *hole), orange, 8), True)
        check('%s keyed: the UI round it stays grey' % tag,
              near(px(img, *ui), grey, 8), True)
        check('%s keyed: a colour off the key is not keyed' % tag,
              near(px(img, *off), (0xff, 0, 0xff), 8), True)
        check('%s keyed: the UI off the video stays grey' % tag,
              near(px(img, X + 10, Y + 10), grey, 8), True)
    hifb_colorkey(qt, m, 0x7c1f, (5, 5, 5), 0x00, 0xff, mode=1)
    img = screendump(qt, mon, os.path.join(out, name + '-colorkey-out.ppm'))
    check('key mode 1: the colours outside the range are keyed',
          (near(px(img, *ui), orange, 8), near(px(img, X + 10, Y + 10),
                                                bg, 8),
           px(img, *hole)), (True, True, (0xff, 0, 0xff)))
    qt.writel(m['vou'] + m['g'] + m['g_cbm'], 1 << 12 | 0xff)
    img = screendump(qt, mon, os.path.join(out, name + '-keyoff.ppm'))
    check('key off again: magenta', px(img, *hole), (0xff, 0, 0xff))


def check_edid(edid):
    check('EDID: 256 bytes, header, two good checksums',
          (len(edid), edid[:8].hex(), sum(edid[:128]) & 0xff,
           sum(edid[128:]) & 0xff),
          (256, '00ffffffffffff00', 0, 0))
    check('EDID: preferred 1920x1080 at 148.5 MHz, HDMI VSDB',
          (edid[54:56].hex(), edid[56] | (edid[58] >> 4) << 8,
           bytes(edid[128 + 20:128 + 23]).hex()),
          ('023a', 1920, '030c00'))


def test_hdmi_v2(qt):
    """hisiv100 TX: hot plug, PHY lock, the PWD DDC master"""
    HDMI, PHY = 0x13000000, 0x13030000
    check('HDMI hot plug + rx sense', qt.readl(HDMI + 0x4028), 3)
    check('PHY PLL locked', qt.readl(PHY + 0x60) & 4, 4)
    qt.writel(HDMI + 0x68, 1)                               # ARB_REQ
    check('DDC arbiter grants the CPU', qt.readl(HDMI + 0x6c), 1)
    qt.writel(HDMI + 0x4c, 9)                               # FIFO clear
    qt.writel(HDMI + 0x44, 0xa0)                            # EDID, off 0
    qt.writel(HDMI + 0x40, 256 << 8)
    qt.writel(HDMI + 0x4c, 2)                               # read, no ack
    edid = bytearray()
    for _ in range(256):
        if qt.readl(HDMI + 0x48) & 0x20:                    # FIFO empty
            break
        edid.append(qt.readl(HDMI + 0x38) & 0xff)
    check_edid(edid)
    qt.writel(HDMI + 0x68, 0)
    check('the grant follows the request down', qt.readl(HDMI + 0x6c), 0)


def test_hdmi_sii(qt, TX):
    """SiI9134 TX (0x201f0000, 0x13010000): status, master DDC, AVI"""
    check('SiI9134 device ID', (qt.readl(TX + 0x8), qt.readl(TX + 0xc)),
          (0x34, 0x91))
    check('TX_STAT: TMDS clock stable, hot plug, rx sense',
          qt.readl(TX + 0x24) & 7, 7)
    edid = bytearray()
    for off in range(0, 256, 16):
        qt.writel(TX + 0x3cc, 9)                            # clear FIFO
        for reg, v in ((0x3b4, 0xa0), (0x3b8, 0), (0x3bc, off),
                       (0x3c0, 16), (0x3c4, 0), (0x3cc, 2)):
            qt.writel(TX + reg, v)
        if qt.readl(TX + 0x3d4) != 16 or qt.readl(TX + 0x3c8) & 0x30:
            break
        edid += bytes(qt.readl(TX + 0x3d0) & 0xff for _ in range(16))
    check_edid(edid)
    INF = TX + 0x4f8                                        # INF_CTRL1
    qt.writel(INF, 3)                                       # AVI en + rpt
    qt.writel(INF, qt.readl(INF) & ~1)                      # clear repeat
    check('AVI InfoFrame without repeat: enable clears', qt.readl(INF) & 2, 0)
    qt.writel(INF, 3)
    check('with repeat it stays on', qt.readl(INF) & 3, 3)


def test_machine(args, name, m, out):
    print('%s: hisi-vou + %s' % (name, {'sii': 'hisi-hdmi-sii9134',
                                        'v2': 'hisi-hdmitx'}.get(m['hdmi'],
                                                                 'no HDMI')))
    tmp = tempfile.mkdtemp()        # short: a socket path has 108 bytes
    mon = os.path.join(tmp, 'mon.sock')
    qt = VouTest(args.qemu, name,
                 ['-monitor', 'unix:%s,server=on,wait=off' % mon])
    VOU = m['vou']
    bg = (0, 0, 0xc0)
    try:
        img = screendump(qt, mon, os.path.join(tmp, 'off.ppm'))
        check('nothing enabled: a black 640x480', (img[0], img[1],
              px(img, 10, 10)), (640, 480, (0, 0, 0)))

        start_vo_720p60(qt, m)
        img = screendump(qt, mon, os.path.join(out, name + '-bg.ppm'))
        check('720p60 timing: 1280x720', (img[0], img[1]), (1280, 720))
        check('background: the mixer colour (blue)',
              near(px(img, 640, 360), bg), True)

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
        FB = m.get('dram', DRAM) + 0x1000000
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
              near(px(img, X + 50, Y + 90), bg), True)
        check('ARGB1555: background outside the layer',
              (near(px(img, X - 1, Y), bg), near(px(img, X + W, Y + H), bg)),
              (True, True))

        # ARGB8888, white at half alpha over the blue
        buf8 = (0x80ffffff).to_bytes(4, 'little') * (64 * 64)
        qt.write(FB + 0x100000, buf8)
        start_gx(qt, m, FB + 0x100000, 64 * 4, 600, 500, 64, 64, 0x68,
                 0, 0xff)
        img = screendump(qt, mon, os.path.join(out, name + '-argb8888.ppm'))
        check('ARGB8888: alpha 0x80 white over blue',
              near(px(img, 620, 520), (0x80, 0x80, 0xe0), 4), True)

        # Global alpha 0x80 on opaque red, straight and premultiplied: the
        # same half red over the blue either way (premultiplied colour is
        # scaled by the global alpha as its alpha is)
        qt.write(FB + 0x100000, (0xffff0000).to_bytes(4, 'little') * 64 * 64)
        for premult in (0, 1):
            qt.writel(VOU + m['g'] + m['g_cbm'],
                      1 << 12 | premult << 13 | 0x80)
            img = screendump(qt, mon, os.path.join(tmp, 'galpha.ppm'))
            check('global alpha 0x80, %s: half red over blue'
                  % ('premultiplied' if premult else 'straight'),
                  near(px(img, 620, 520), (0x80, 0, 0x60), 3), True)

        # back to the logo, and a video layer under it
        start_gx(qt, m, FB, W * 2, X, Y, W, H, 0x49, 0x00, 0xff)
        VW, VH, VX, VY = 320, 180, 200, 150
        YA = m.get('dram', DRAM) + 0x2000000
        ys, cb, cr = rgb2yuv(m, 0xff, 0x80, 0)              # orange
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

        test_colorkey(qt, m, mon, out, name, (VX, VY, VW, VH), bg)

        # vsync
        qt.writel(VOU + m['msksta'], 0xffffffff)
        qt.writel(VOU + m['msk'], m['bit'])                 # VOINTMSK
        qt.step(20_000_000)
        check('vertical timing interrupt latched (VOMSKINTSTA)',
              qt.readl(VOU + m['msksta']) & m['bit'], m['bit'])
        if m['gicd']:
            spi = 32 + m['spi']
            pend = qt.readl(m['gicd'] + 0x200 + spi // 32 * 4) >> \
                (spi % 32) & 1
            check('GIC SPI %d pending' % m['spi'], pend, 1)
        check('regup cleared by the frame',
              (qt.readl(VOU + m['dhd']) & 1, qt.readl(VOU + m['g'] + 4)),
              (0, 0))
        qt.writel(VOU + m['msksta'], m['bit'])
        check('write 1 clears it', qt.readl(VOU + m['msksta']) & m['bit'], 0)
        if not m['gicd']:
            # The A9 MPCore's GIC has the security extensions, and qtest's
            # non-secure reads see no group 0 pending bits: follow the
            # VOU's own output line instead.
            qt.cmd('irq_intercept_out /machine/vou sysbus-irq')
            qt.step(20_000_000)
            check('the interrupt line goes up with the next frame',
                  qt.irq, 1)
            qt.writel(VOU + m['msksta'], m['bit'])
            check('and down with the write 1 to clear', qt.irq, 0)
        qt.step(20_000_000)
        check('and the next frame sets it again',
              qt.readl(VOU + m['msksta']) & m['bit'], m['bit'])
        qt.writel(VOU + m['msk'], 0)

        if m['hdmi'] is None:
            pass
        elif m['hdmi'] == 'sii':
            test_hdmi_sii(qt, m["tx"])
        else:
            test_hdmi_v2(qt)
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

    # refresh-hz outside 1..1000 is refused at realize, not run with a
    # zero-length frame (which would spin the timer)
    print('hisi-vou: refresh-hz bounds')
    for hz, ok in (('0', False), ('2000000000', False), ('50', True)):
        # the smoke test: devices realize, then /dev/null is no kernel
        r = subprocess.run([args.qemu, '-M', 'hi3536cv100', '-m', '64M',
                            '-display', 'none', '-nodefaults',
                            '-kernel', '/dev/null', '-global',
                            'hisi-vou.refresh-hz=' + hz],
                           stdin=subprocess.DEVNULL, capture_output=True,
                           text=True, timeout=20)
        got = ('refused' if 'refresh-hz' in r.stderr else
               'accepted' if 'could not load kernel' in r.stderr else
               r.stderr.strip())
        check('refresh-hz=%s' % hz, got, 'accepted' if ok else 'refused')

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
