#!/usr/bin/env python3
"""hisi-jpgd: the Hi3536CV100 / DV100 hardware JPEG decoder, no guest needed.

QEMU runs each machine under qtest and this script plays the vendor U-Boot
JPGD driver (product/hiosd/dec, OpenIPC's drivers/video/hisilicon/jpegd):
it parses the JPEG the way InitTag() does, packs the quantisers and the
Huffman tables the way JPEG_HDEC_Uboot_SetDC / SetAC do, programs the
registers in Jpeg_HDEDC_Uboot()'s order around the CRG reset pulse, starts
the block and polls INT. The picture the model writes (4:2:0 semi-planar,
Cr first) is compared with Pillow's decode of the same file:

  - 4:2:0, 4:2:2 (2x1) and grey pictures of odd sizes, with optimised
    Huffman tables (code lengths with holes) and a restart interval:
    finish, luma and chroma close to the host decode;
  - 4:4:4: the block's error bit, nothing written;
  - a stream cut short: bit 2 ("continue"), a corrupt one: an error;
  - INT is write-1-to-clear, INTMASK gates the GIC line, START's busy bit
    is up until the decode ends, the CRG reset clears the block.

    python3 qemu/tests/test-hisi-jpgd.py [--qemu PATH] [--out DIR]
"""
import argparse
import io
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from qtest_harness import QTest     # noqa: E402

try:
    from PIL import Image, ImageDraw
except ImportError:
    print('SKIP: needs Pillow')
    sys.exit(0)

DRAM = 0x80000000
CRG = 0x12040000
MACHINES = {
    'hi3536dv100': dict(jpgd=0x13110000, crg=0xa0, spi=31),
    'hi3536cv100': dict(jpgd=0x13070000, crg=0xd4, spi=34),
    # Hi3521A / Hi3520DV300: soft reset PERI_CRG21 (0x54), SPI 34
    'hi3521a': dict(jpgd=0x13070000, crg=0x54, spi=34),
    'hi3520dv300': dict(jpgd=0x13070000, crg=0x54, spi=34),
    # Hi3536 V100: DRAM at 0x40000000, the A17 MPCore's GIC
    'hi3536': dict(jpgd=0x13060000, crg=0x64, spi=39, dram=0x40000000,
                   gicd=0x1fff1000),
}
GICD = 0x10301000

R_START, R_RESUME, R_STRIDE, R_PICSIZE, R_PICTYPE = 0x0, 0x4, 0xc, 0x10, 0x14
R_STADDR, R_ENDADDR, R_STADD, R_ENDADD = 0x20, 0x24, 0x28, 0x2c
R_YST, R_UVST, R_SCALE, R_OUTTYPE = 0x30, 0x34, 0x40, 0x44
R_INT, R_INTMASK, R_LPIXSUM1, R_SAMP, R_DRI = 0x100, 0x104, 0x118, 0x124, 0x128
R_QUANT, R_HDC, R_HACMIN, R_HACBASE, R_HACSYM = 0x200, 0x300, 0x340, 0x360, 0x400

ZIGZAG = [0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5,
          12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28,
          35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
          58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63]

failures = 0


def check(what, got, want):
    global failures
    ok = got == want
    failures += not ok
    print('  %s: %s (%s)' % ('PASS' if ok else 'FAIL', what,
                             hex(got) if isinstance(got, int) else got))


def align(v, a):
    return (v + a - 1) & ~(a - 1)


class Jpeg:
    """What InitTag() takes from the headers"""

    def __init__(self, data):
        self.data = data
        self.qt = [[0] * 64 for _ in range(3)]
        self.lens = [[0] * 16 for _ in range(4)]
        self.vals = [[0] * 256 for _ in range(4)]
        self.restart = 0
        p = 2
        while True:
            assert data[p] == 0xff
            m = data[p + 1]
            seg = data[p + 2] << 8 | data[p + 3]
            body = data[p + 4:p + 2 + seg]
            if m == 0xdb:                           # DQT, 8-bit
                i = 0
                while i < len(body):
                    t = body[i] & 15
                    for k in range(64):
                        self.qt[t][ZIGZAG[k]] = body[i + 1 + k]
                    i += 65
            elif m == 0xc4:                         # DHT
                i = 0
                while i < len(body):
                    idx = (body[i] >> 4) * 2 + (body[i] & 15)
                    self.lens[idx] = list(body[i + 1:i + 17])
                    n = sum(self.lens[idx])
                    self.vals[idx] = list(body[i + 17:i + 17 + n]) + \
                        [0] * (256 - n)
                    i += 17 + n
            elif m == 0xdd:
                self.restart = body[0] << 8 | body[1]
            elif m == 0xc0:                         # SOF0
                self.h = body[1] << 8 | body[2]
                self.w = body[3] << 8 | body[4]
                self.ncomp = body[5]
                self.comp = [body[6 + 3 * c:9 + 3 * c] for c in
                             range(self.ncomp)]
            elif m == 0xda:                         # SOS
                for c in range(body[0]):
                    cid, t = body[1 + 2 * c], body[2 + 2 * c]
                    if cid == self.comp[0][0]:
                        self.ydc, self.yac = t >> 4, (t & 15) + 2
                    else:
                        self.uvdc, self.uvac = t >> 4, (t & 15) + 2
                self.ecs = p + 2 + seg
                break
            p += 2 + seg
        self.size = data.rindex(b'\xff\xd9') + 2
        f = [c[1] for c in self.comp]
        self.yh, self.yv = f[0] >> 4, f[0] & 15
        if self.ncomp == 1:
            self.yh = self.yv = 1
            self.uh = self.uv = self.vh = self.vv = 0
            self.uvdc, self.uvac = 0, 2
            self.vtype = 0
            qy = qu = qv = self.qt[self.comp[0][2]]
        else:
            self.uh, self.uv = f[1] >> 4, f[1] & 15
            self.vh, self.vv = f[2] >> 4, f[2] & 15
            qy, qu, qv = (self.qt[c[2]] for c in self.comp)
            self.vtype = -1
            if self.yh == 2 * self.uh:
                self.vtype = 3 if self.yv == 2 * self.uv else \
                    4 if self.yv == self.uv else -1
            elif self.yh == self.uh:
                self.vtype = 5 if self.yv == 2 * self.uv else \
                    6 if self.yv == self.uv else -1
        self.q = [qy[i] | qu[i] << 8 | qv[i] << 16 for i in range(64)]


def dec_huff(bits):
    """JPEG_HDEC_DecHuff: the canonical codes, in stream order"""
    code, out = 0, []
    for n in bits:
        for _ in range(n):
            out.append(code)
            code += 1
        code <<= 1
    return out


def set_dc(j):
    """JPEG_HDEC_Uboot_SetDC"""
    tab = [0] * 12
    for cls, idx in enumerate((j.ydc, j.uvdc)):
        bits, vals = j.lens[idx], j.vals[idx]
        codes = dec_huff(bits)
        k = 0
        for ln, n in enumerate(bits):
            for _ in range(n):
                sym, code = vals[k], codes[k]
                if cls == 0:
                    tab[sym] = (tab[sym] & 0xfffff000) | (ln + 1) << 8 | \
                        (code & 0xff)
                else:
                    tab[sym] = (tab[sym] & 0xff000fff) | (ln + 1) << 20 | \
                        (code & 0xff) << 12
                k += 1
    return tab


def set_ac(j):
    """JPEG_HDEC_Uboot_SetAC"""
    mins, bases, sym = [], [], [0] * 256
    for cls, idx in enumerate((j.yac, j.uvac)):
        bits = [0] + j.lens[idx]                    # bits[1..16]
        maxi = max([i for i in range(1, 17) if bits[i]], default=0)
        mn, bs, total = [0] * 16, [0] * 16, 0
        for i in range(16):
            if i < maxi:
                mn[i] = (mn[i - 1 if i else 0] + bits[i]) << 1
                if bits[i + 1]:
                    bs[i] = total - mn[i]
                total += bits[i + 1]
            else:
                mn[i] = 0xffffffff
        for i in range(total):
            sym[i] |= j.vals[idx][i] << (8 * cls)
        mins.append(mn)
        bases.append(bs)

    def pack(t):
        return [(t[0][2 * i] & 0xff) | (t[0][2 * i + 1] & 0xff) << 8 |
                (t[1][2 * i] & 0xff) << 16 | (t[1][2 * i + 1] & 0xff) << 24
                for i in range(8)]
    return pack(mins), pack(bases), sym[:176]


def program(qt, m, j, src, out):
    """Jpeg_HDEDC_Uboot(), register for register"""
    B = m['jpgd']
    crg = CRG + m['crg']
    qt.writel(crg, qt.readl(crg) | 2 | 1)               # clock, reset
    qt.writel(crg, qt.readl(crg) & ~1)
    lb = align(j.w, 64)
    th = j.h * 2 if j.yv == 1 else j.h
    tw = j.w * 2 if j.yh == 1 else j.w
    qt.writel(B + R_STRIDE, lb << 16 | lb)
    qt.writel(B + R_LPIXSUM1, 0x80000000)
    qt.writel(B + R_PICSIZE, ((tw + 15) >> 4) | ((th + 15) >> 4) << 16)
    qt.writel(B + R_PICTYPE, j.vtype & 0xffffffff)
    qt.writel(B + R_YST, out)
    qt.writel(B + R_UVST, out + lb * align(j.h, 16))
    qt.writel(B + R_STADDR, align(src, 128))
    qt.writel(B + R_ENDADDR, align(src + j.size, 128))
    qt.writel(B + R_STADD, src + j.ecs)
    qt.writel(B + R_ENDADD, src + j.size)
    qt.writel(B + R_OUTTYPE, 4)
    qt.writel(B + R_SCALE, 0x3c)
    qt.writel(B + R_DRI, j.restart)
    # (the driver writes V_V where V_H belongs; for 1x1 chroma it is the same)
    qt.writel(B + R_SAMP, j.yh << 20 | j.yv << 16 | j.uh << 12 | j.uv << 8 |
              j.vv << 4 | j.vv)
    for i in range(64):
        qt.writel(B + R_QUANT + 4 * i, j.q[i])
    for i, w in enumerate(set_dc(j)):
        qt.writel(B + R_HDC + 4 * i, w)
    mins, bases, sym = set_ac(j)
    for i in range(8):
        qt.writel(B + R_HACMIN + 4 * i, mins[i])
        qt.writel(B + R_HACBASE + 4 * i, bases[i])
    for i, w in enumerate(sym):
        qt.writel(B + R_HACSYM + 4 * i, w)
    qt.writel(B + R_INTMASK, 0x17)
    qt.writel(B + R_RESUME, 2)
    qt.writel(B + R_START, 1)
    return lb


def wait_int(qt, m):
    for _ in range(100):
        v = qt.readl(m['jpgd'] + R_INT)
        if v & 0x1f:
            return v
        qt.cmd('clock_step 1000000')
    return 0


def picture(w, h, mode='RGB'):
    im = Image.new('RGB', (w, h))
    px = im.load()
    for y in range(h):
        for x in range(w):
            px[x, y] = (x * 255 // w, y * 255 // h, (x + y) * 2 & 0xff)
    d = ImageDraw.Draw(im)
    d.ellipse((w // 5, h // 5, w * 3 // 5, h * 4 // 5), fill=(250, 250, 30))
    d.rectangle((w * 2 // 3, h // 6, w - 8, h // 2), fill=(20, 40, 200))
    return im.convert(mode)


def encode(im, **kw):
    b = io.BytesIO()
    im.save(b, 'JPEG', quality=88, **kw)
    return b.getvalue()


def host_planes(data):
    """Pillow's decode, kept YCbCr: Y, and Cb / Cr averaged over 2 x 2"""
    im = Image.open(io.BytesIO(data))
    im.draft('L' if im.mode == 'L' else 'YCbCr', im.size)  # no RGB step
    w, h = im.size
    if im.mode == 'L':
        return w, h, im.tobytes(), None, None
    y, cb, cr = (c.tobytes() for c in im.split())
    cw, ch = (w + 1) // 2, (h + 1) // 2

    def half(p):
        out = bytearray(cw * ch)
        for yy in range(ch):
            for xx in range(cw):
                s = n = 0
                for dy in (0, 1):
                    for dx in (0, 1):
                        X, Y = min(2 * xx + dx, w - 1), min(2 * yy + dy, h - 1)
                        s += p[Y * w + X]
                        n += 1
                out[yy * cw + xx] = (s + n // 2) // n
        return out
    return w, h, y, half(cb), half(cr)


def ffmpeg_chroma(data, w, h):
    """ffmpeg's chroma planes at the file's own resolution (no upsampling),
    as 4:2:0: Cb, Cr; None without ffmpeg"""
    if not shutil.which('ffmpeg'):
        return None
    r = subprocess.run(['ffmpeg', '-v', 'error', '-f', 'jpeg_pipe', '-i', '-',
                        '-f', 'rawvideo', '-'], input=data,
                       capture_output=True)
    raw = r.stdout
    cw, ch = (w + 1) // 2, (h + 1) // 2
    if len(raw) == w * h + 2 * cw * ch:                 # yuvj420p
        return raw[w * h:w * h + cw * ch], raw[w * h + cw * ch:]
    if len(raw) == w * h + 2 * cw * h:                  # yuvj422p
        planes = []
        for k in range(2):
            p = raw[w * h + k * cw * h:w * h + (k + 1) * cw * h]
            out = bytearray(cw * ch)
            for yy in range(ch):
                a = p[2 * yy * cw:(2 * yy + 1) * cw]
                b = p[min(2 * yy + 1, h - 1) * cw:][:cw]
                for xx in range(cw):
                    out[yy * cw + xx] = (a[xx] + b[xx] + 1) // 2
            planes.append(bytes(out))
        return planes[0], planes[1]
    return None


def diff(a, b):
    """mean and 99th percentile of the absolute difference"""
    d = sorted(abs(x - y) for x, y in zip(a, b))
    return sum(d) / len(d), d[len(d) * 99 // 100]


def decode_case(qt, m, name, data, out_dir, tag):
    j = Jpeg(data)
    src, out = m.get('dram', DRAM) + 0x1000000, m.get('dram', DRAM) + 0x2000000
    qt.write(src, data + b'\0' * 256)
    qt.write(out, b'\x55' * 0x10000)                    # a known fill
    lb = program(qt, m, j, src, out)
    check('%s: busy while decoding' % tag,
          qt.readl(m['jpgd'] + R_START) & 2, 2)
    st = wait_int(qt, m)
    check('%s: finish' % tag, st & 0x1f, 1)
    check('%s: busy drops' % tag, qt.readl(m['jpgd'] + R_START) & 2, 0)
    w, h, hy, hcb, hcr = host_planes(data)
    y = bytearray()
    for r in range(h):
        y += qt.read(out + r * lb, w)
    my, xy = diff(y, hy)
    check('%s: luma vs host decode, mean %.2f, 99%% within %d' %
          (tag, my, xy), my < 1.0 and xy <= 3, True)
    if hcb is not None:
        cw, ch = (w + 1) // 2, (h + 1) // 2
        uvaddr = out + lb * align(h, 16)
        cr, cb = bytearray(), bytearray()
        for r in range(ch):
            row = qt.read(uvaddr + r * lb, 2 * cw)
            cr += row[0::2]
            cb += row[1::2]
        ref = ffmpeg_chroma(data, w, h)
        if ref:
            mc, xc = diff(cb + cr, ref[0] + ref[1])
            check('%s: Cr / Cb (Cr first) vs ffmpeg, mean %.2f, 99%% within '
                  '%d' % (tag, mc, xc), mc < 0.5 and xc <= 2, True)
        else:
            # Pillow upsamples chroma with a filter ("fancy upsampling"),
            # averaged back here: close, not equal, at sharp colour edges
            mc, xc = diff(cb + cr, hcb + hcr)
            check('%s: Cr / Cb (Cr first) vs Pillow, mean %.2f, 99%% within '
                  '%d' % (tag, mc, xc), mc < 1.5 and xc <= 16, True)
    if out_dir:
        im = Image.frombytes('L', (w, h), bytes(y))
        im.save(os.path.join(out_dir, '%s-%s-luma.png' % (name, tag)))
    qt.writel(m['jpgd'] + R_INT, st)
    check('%s: INT write 1 to clear' % tag, qt.readl(m['jpgd'] + R_INT), 0)


def error_case(qt, m, data, tag, want, mangle=None):
    j = Jpeg(data)
    src, out = m.get('dram', DRAM) + 0x1000000, m.get('dram', DRAM) + 0x2000000
    if mangle:
        data, j = mangle(data, j)
    qt.write(src, data + b'\0' * 256)
    qt.write(out, b'\x55' * 4096)
    program(qt, m, j, src, out)
    st = wait_int(qt, m)
    check(tag, st & 0x1f, want)
    if want == 2:
        check(tag + ': nothing written', qt.read(out, 64), b'\x55' * 64)
    qt.writel(m['jpgd'] + R_INT, st)


def test_machine(args, name, m):
    print('%s: hisi-jpgd at 0x%x' % (name, m['jpgd']))
    qt = QTest(args.qemu, name)
    try:
        im = picture(333, 177)
        decode_case(qt, m, name, encode(im, subsampling=2), args.out,
                    '4:2:0 333x177')
        decode_case(qt, m, name, encode(im, subsampling=2, optimize=True),
                    args.out, '4:2:0 optimised tables')
        decode_case(qt, m, name, encode(im, subsampling=1), args.out,
                    '4:2:2 2x1')
        decode_case(qt, m, name, encode(picture(100, 61, 'L')), args.out,
                    'grey 100x61')
        try:
            rst = encode(im, subsampling=2, restart_marker_blocks=4)
        except TypeError:
            rst = None
        if rst and b'\xff\xdd' in rst:
            decode_case(qt, m, name, rst, args.out, '4:2:0 restart interval')
        else:
            rst = None
            print('  SKIP: this Pillow writes no restart markers')

        print(' refusals')
        error_case(qt, m, encode(im, subsampling=0), '4:4:4: error bit', 2)

        def cut(data, j):
            j.size = j.ecs + (j.size - j.ecs) // 2
            return data[:j.size], j
        error_case(qt, m, encode(im, subsampling=2),
                   'stream cut in half: continue (bit 2)', 4, cut)

        def corrupt(data, j):
            d = bytearray(data)
            for i in range(j.ecs + 40, j.ecs + 400, 7):
                if d[i] != 0xff and d[i - 1] != 0xff:
                    d[i] = 0xff
                    d[i + 1] = 0xc4     # a marker in the scan
                    break
            return bytes(d), j
        error_case(qt, m, encode(im, subsampling=2),
                   'a marker inside the scan: error', 2, corrupt)

        if rst:
            # the second restart marker (RST1) dropped, then renumbered
            def rst_at(data, j):
                k = data.index(b'\xff\xd1', j.ecs)
                return k

            def drop(data, j):
                k = rst_at(data, j)
                j.size -= 2
                return data[:k] + data[k + 2:], j

            def renumber(data, j):
                k = rst_at(data, j)
                return data[:k] + b'\xff\xd5' + data[k + 2:], j
            error_case(qt, m, rst, 'a restart marker missing: error', 2, drop)
            error_case(qt, m, rst, 'a restart marker out of sequence: error',
                       2, renumber)

        print(' interrupt and reset')
        B = m['jpgd']
        data = encode(picture(64, 32), subsampling=2)
        j = Jpeg(data)
        qt.write(m.get('dram', DRAM) + 0x1000000, data + b'\0' * 256)
        program(qt, m, j, m.get('dram', DRAM) + 0x1000000, m.get('dram', DRAM) + 0x2000000)
        qt.writel(B + R_INTMASK, 0x3e)                  # finish unmasked
        wait_int(qt, m)
        spi = 32 + m['spi']
        pend = qt.readl(m.get('gicd', GICD) + 0x200 + spi // 32 * 4) >> (spi % 32) & 1
        check('finish unmasked: GIC SPI %d pending' % m['spi'], pend, 1)
        qt.writel(B + R_INTMASK, 0x3f)
        crg = CRG + m['crg']
        qt.writel(crg, qt.readl(crg) | 1)
        check('CRG reset held: INT and registers cleared',
              (qt.readl(B + R_INT), qt.readl(B + R_STRIDE)), (0, 0))
        qt.writel(B + R_STRIDE, 0x1234)
        check('writes ignored while held', qt.readl(B + R_STRIDE), 0)
        qt.writel(crg, qt.readl(crg) & ~1)
        qt.writel(B + R_STRIDE, 0x1234)
        check('released: writable again', qt.readl(B + R_STRIDE), 0x1234)

        # a reset while busy stops the decode before it writes the picture
        out = m.get('dram', DRAM) + 0x2000000
        qt.write(out, b'\x55' * 4096)
        program(qt, m, j, m.get('dram', DRAM) + 0x1000000, out)
        check('started: busy', qt.readl(B + R_START) & 2, 2)
        qt.writel(crg, qt.readl(crg) | 1)
        qt.writel(crg, qt.readl(crg) & ~1)
        qt.cmd('clock_step 10000000')
        check('reset while busy: no status, no picture written',
              (qt.readl(B + R_INT), qt.readl(B + R_START) & 2,
               qt.read(out, 64)), (0, 0, b'\x55' * 64))
        program(qt, m, j, m.get('dram', DRAM) + 0x1000000, out)
        check('and the next decode after it finishes',
              wait_int(qt, m) & 0x1f, 1)
    finally:
        qt.close()


def test_migration(args, name, m):
    """Migrate with the block's CRG reset held: both sides come back"""
    print('%s: migration with the reset held' % name)
    tmp = tempfile.mkdtemp()
    mon, mig = os.path.join(tmp, 'mon'), os.path.join(tmp, 'state.mig')
    B, crg = m['jpgd'], CRG + m['crg']

    def hmp(line, until, poll):
        c = socket.socket(socket.AF_UNIX)
        c.connect(mon)
        c.settimeout(0.2)
        c.sendall(line.encode() + b'\n')
        buf, end = b'', time.time() + 30
        while time.time() < end and not until(buf):
            try:
                buf += c.recv(4096)
            except socket.timeout:
                c.sendall(poll + b'\n')
        c.close()
        return buf
    try:
        qt = QTest(args.qemu, name,
                   ['-monitor', 'unix:%s,server=on,wait=off' % mon])
        qt.writel(crg, qt.readl(crg) | 3)               # clock, reset held
        qt.writel(B + R_STRIDE, 0x1234)
        check('held: writes ignored', qt.readl(B + R_STRIDE), 0)
        out = hmp('migrate file:' + mig, lambda b: b'completed' in b,
                  b'info migrate')
        qt.close()
        check('state saved', b'completed' in out, True)
        os.unlink(mon)
        qt = QTest(args.qemu, name, ['-incoming', 'file:' + mig, '-monitor',
                                     'unix:%s,server=on,wait=off' % mon])
        out = hmp('info status', lambda b: b'VM status: paused' in b and
                  b'inmigrate' not in b.split(b'VM status')[-1],
                  b'info status')
        check('loaded', b'paused' in out, True)
        check('loaded: the CRG still holds the reset',
              qt.readl(crg) & 1, 1)
        qt.writel(B + R_STRIDE, 0x1234)
        check('and the block is still held', qt.readl(B + R_STRIDE), 0)
        qt.writel(crg, qt.readl(crg) & ~1)
        qt.writel(B + R_STRIDE, 0x1234)
        check('releasing it in the CRG releases the block',
              qt.readl(B + R_STRIDE), 0x1234)
        qt.close()
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser()
    ap.add_argument('--qemu', default=os.path.join(
        here, '../../qemu-src/build/qemu-system-arm'))
    ap.add_argument('--out', help='keep the decoded luma planes here')
    ap.add_argument('machines', nargs='*', default=sorted(MACHINES))
    args = ap.parse_args()
    if args.out:
        os.makedirs(args.out, exist_ok=True)
    for name in args.machines:
        test_machine(args, name, MACHINES[name])
        test_migration(args, name, MACHINES[name])
    print('%d failure(s)' % failures)
    sys.exit(1 if failures else 0)


if __name__ == '__main__':
    main()
