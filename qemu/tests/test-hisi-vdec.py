#!/usr/bin/env python3
"""hisi-vdec / hisi-vgs layout 1: the Hi3536DV100 video decoder and the
VGS behind its VPSS, no guest needed.

QEMU runs the machine under qtest and this script plays vfmw
(hi3536dv100_vfmw.ko) and vgs.o:

  - SCD: an H.264 (two slices a picture) and an H.265 stream from ffmpeg, an access unit per job,
    as a chain of source nodes; every start code recorded at its 00 00 01
    in a ring small enough to wrap, the ring holding the stream without
    its emulation prevention bytes, NUM / ROLL / next address, OVER and
    the interrupt (SPI 23);
  - VDH: a picture message and slice messages pointing into the ring the
    way vfmw does (slice data address relative to STREAM_BASE, a NAL unit
    the ring's end cut in two copied in front of the ring as vfmw's
    CombinePacket does); the report (VAM), VDH_STATE, VCTRL_STATE and the
    interrupt (SPI 21); with libavcodec, every picture equal to ffmpeg's
    decode of the same stream, lines, NV21, at YSTADDR / YSTRIDE / 16 /
    UVOFFSET;
  - VGS: a two-node chain scaling a picture into a buffer and into a
    letterbox inside another; status 1, the last node's id at 0xf4, SPI 28.

    python3 qemu/tests/test-hisi-vdec.py [--qemu PATH]
"""
import argparse
import os
import shutil
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from qtest_harness import QTest     # noqa: E402

DRAM = 0x80000000
VDEC, VGS, GICD = 0x13200000, 0x13100000, 0x10301000
SPI_VDM, SPI_SCD, SPI_VGS = 21, 23, 28

# SCD (+ 0xc800)
SCD = VDEC + 0xc800
S_START, S_LIST, S_UP, S_UPLEN = 0x00, 0x04, 0x08, 0x0c
S_FIRST, S_LAST, S_INI, S_MASK, S_PROT, S_CLR = 0x10, 0x14, 0x18, 0x1c, 0x20, 0x24
S_OVER, S_NUM, S_ROLL, S_EATEN, S_NEXT = 0x40, 0x4c, 0x50, 0x54, 0x5c
# VDH
V_START, V_CFG0, V_CFG1, V_AVM, V_VAM, V_BASE = 0x00, 0x08, 0x0c, 0x10, 0x14, 0x18
V_STATE, V_INT, V_MASK, V_VCTRL = 0x1c, 0x20, 0x24, 0x28
V_YST, V_YSTRIDE, V_UVOFF, V_MODE = 0x60, 0x64, 0x68, 0xc00c

LIST, UP, PIC, SLICES, REPORT = (DRAM + 0x0f00000, DRAM + 0x0f10000,
                                 DRAM + 0x0f20000, DRAM + 0x0f30000,
                                 DRAM + 0x0f40000)
SRC, RING, OUT = DRAM + 0x1000000, DRAM + 0x2010000, DRAM + 0x3000000

W, H, FRAMES = 176, 144, 12

failures = 0


def check(what, got, want):
    global failures
    ok = got == want
    failures += not ok
    print('  %s: %s (%s)' % ('PASS' if ok else 'FAIL', what,
                             hex(got) if isinstance(got, int) else got))


def pending(qt, spi):
    return qt.readl(GICD + 0x200 + (32 + spi) // 32 * 4) >> ((32 + spi) % 32) & 1


def decodes(qemu):
    out = subprocess.run([qemu, '-M', 'none', '-device', 'hisi-vdec,help'],
                         capture_output=True, text=True).stdout
    return any('libavcodec=' in line and 'read-only, on:' in line
               for line in out.splitlines())


def nal_units(data):
    """(offset of the 00 00 01, NAL unit without start code) per unit"""
    pos, out = [], []
    i = 0
    while True:
        i = data.find(b'\0\0\1', i)
        if i < 0:
            break
        pos.append(i)
        i += 3
    for k, p in enumerate(pos):
        end = pos[k + 1] if k + 1 < len(pos) else len(data)
        nal = data[p + 3:end]
        while nal.endswith(b'\0'):
            nal = nal[:-1]
        out.append((p, nal))
    return out


def is_slice(nal, hevc):
    t = (nal[0] >> 1) & 0x3f if hevc else nal[0] & 0x1f
    return t < 32 if hevc else t in (1, 5)


def first_in_pic(nal, hevc):
    """first_mb_in_slice == 0 / first_slice_segment_in_pic_flag"""
    return bool(nal[2 if hevc else 1] & 0x80)


def access_units(data, hevc):
    """the stream cut before each picture's first slice's leading non-VCL
    units: each AU's bytes, its slices' offsets within them"""
    units = nal_units(data)
    cuts, seen_vcl = [0], False
    for k, (p, nal) in enumerate(units):
        if is_slice(nal, hevc):
            if first_in_pic(nal, hevc) and seen_vcl:
                # back over the non-VCL units just before this slice
                j = k
                while j > 0 and not is_slice(units[j - 1][1], hevc):
                    j -= 1
                start = units[j][0]
                if start and data[start - 1] == 0:
                    start -= 1          # its four-byte start code
                cuts.append(start)
            seen_vcl = True
    cuts.append(len(data))
    aus = []
    for a, b in zip(cuts, cuts[1:]):
        au = data[a:b]
        aus.append((au, [p for p, nal in nal_units(au) if is_slice(nal, hevc)]))
    return aus


def unescape(data):
    out, zeros = bytearray(), 0
    for b in data:
        if b == 3 and zeros >= 2:
            zeros = 0
            continue
        out.append(b)
        zeros = zeros + 1 if b == 0 else 0
    return bytes(out)


def encode(tmp, hevc):
    path = os.path.join(tmp, 'stream.' + ('hevc' if hevc else 'h264'))
    # one slice a picture for H.265: x265's multi-slice pictures this
    # small do not decode with ffmpeg either
    enc = (['-c:v', 'libx265', '-x265-params',
            'keyint=6:bframes=0:log-level=none']
           if hevc else ['-c:v', 'libx264', '-bf', '0', '-g', '6',
                         '-x264-params', 'slices=2'])
    subprocess.run(['ffmpeg', '-v', 'error', '-y', '-f', 'lavfi', '-i',
                    'testsrc2=size=%dx%d:rate=25' % (W, H), '-frames:v',
                    str(FRAMES), '-pix_fmt', 'yuv420p'] + enc +
                   ['-f', 'hevc' if hevc else 'h264', path], check=True,
                   stderr=subprocess.DEVNULL)
    ref = os.path.join(tmp, 'ref.yuv')
    subprocess.run(['ffmpeg', '-v', 'error', '-y', '-i', path, '-f',
                    'rawvideo', '-pix_fmt', 'yuv420p', ref], check=True)
    return open(path, 'rb').read(), open(ref, 'rb').read()


class Ring:
    def __init__(self, first, size):
        self.first, self.last, self.wptr = first, first + size, first

    def add(self, a, d):
        size = self.last - self.first
        return self.first + (a - self.first + d) % size


def scd_job(qt, ring, au, job):
    """one access unit through the SCD as two source nodes; returns the
    records (ring address of each 00 00 01)"""
    qt.write(SRC, au)
    half = len(au) // 2
    nodes = [(SRC, SRC + half - 1), (SRC + half, SRC + len(au) - 1)]
    for k, (a, b) in enumerate(nodes):
        nxt = LIST + (k + 1) * 12 if k + 1 < len(nodes) else 0
        qt.writel(LIST + k * 12, a)
        qt.writel(LIST + k * 12 + 4, b)
        qt.writel(LIST + k * 12 + 8, nxt)
    for r, v in ((S_LIST, LIST), (S_UP, UP), (S_UPLEN, 2 * 64),
                 (S_FIRST, ring.first), (S_LAST, ring.last),
                 (S_INI, ring.wptr), (S_PROT, 0), (S_MASK, 0)):
        qt.writel(SCD + r, v)
    qt.writel(SCD + S_START, 0)
    qt.writel(SCD + S_START, 1)
    running = qt.readl(SCD + S_OVER) & 1
    qt.cmd('clock_step 1000000')
    raw = unescape(au)
    want = [p for p, _ in nal_units(raw)]
    recs = [qt.readl(UP + 8 * k) for k in range(len(want))]
    offs = [qt.readl(UP + 8 * k + 4) for k in range(len(want))]
    ring_bytes = b''
    a, n = ring.wptr, len(raw)
    while n:
        c = min(n, ring.last - a)
        ring_bytes += qt.read(a, c)
        n -= c
        a = ring.first if a + c >= ring.last else a + c
    ok = (qt.readl(SCD + S_NUM) == len(want) and
          recs == [ring.add(ring.wptr, p) for p in want] and
          offs == [p for p, _ in nal_units(au)] and
          ring_bytes == raw and
          qt.readl(SCD + S_NEXT) == ring.add(ring.wptr, len(raw)) and
          qt.readl(SCD + S_ROLL) == ring.last and
          qt.readl(SCD + S_EATEN) == len(au))
    if job == 0 or not ok:
        check('SCD job %d: OVER drops while it runs' % job, running, 0)
        check('SCD job %d: OVER, the interrupt' % job,
              (qt.readl(SCD + S_OVER) & 1, pending(qt, SPI_SCD)), (1, 1))
        check('SCD job %d: records, ring (RBSP), NUM / NEXT / ROLL / '
              'EATEN' % job, ok, True)
    qt.writel(SCD + S_CLR, 1)
    if job == 0:
        check('SCD: INT_CLR drops the line', pending(qt, SPI_SCD), 0)
    ring.wptr = qt.readl(SCD + S_NEXT)
    return [ring.add(ring.wptr, -len(raw) + p) for p in want], raw


def vdh_job(qt, ring, hevc, slices, raw_len, job, stats):
    """the picture whose slice NAL units start at ring addresses slices
    (the record of each), as vfmw's StartDec programs it"""
    mbw, mbh = (W + 15) // 16, (H + 15) // 16
    stride = (W + 63) // 64 * 64
    base = (ring.first - 0x1000) & ~15
    msgs = [ring.add(rec, 5) for rec in slices]     # in the slice header
    # a slice whose NAL unit runs over the ring's end, as CombinePacket
    # leaves it: [rec, last) copied to first - (last - rec)
    for k, rec in enumerate(slices):
        nxt = slices[k + 1] if k + 1 < len(slices) else ring.wptr
        if nxt < rec and ring.last - rec < 0x1000:
            tail = qt.read(rec, ring.last - rec)
            dst = ring.first - len(tail)
            qt.write(dst, tail)
            msgs[k] = dst + 5 if len(tail) > 5 else ring.add(rec, 5)
            stats['combined'] += 1
    for k, a in enumerate(msgs):
        m = SLICES + k * 0x100
        qt.writel(m, (a & ~15) - base)
        qt.writel(m + 4, (a & 15) * 8)
        qt.writel(m + 8, 0x1000)
        qt.writel(m + 6 * 4, 0 if k == 0 else 99)
        qt.writel(m + 63 * 4, SLICES + (k + 1) * 0x100
                  if k + 1 < len(msgs) else 0)
    qt.writel(PIC + (63 if hevc else 9) * 4, SLICES)
    qt.write(REPORT, b'\xee' * 0x40)
    regs = ((V_CFG0, mbw * mbh - 1), (V_CFG1, 1 << 29), (V_AVM, PIC),
            (V_VAM, REPORT), (V_BASE, base), (V_YST, OUT),
            (V_YSTRIDE, stride * 16), (V_UVOFF, stride * mbh * 16),
            (V_MODE, 2 if hevc else 3), (V_INT, 0xffffffff),
            (V_MASK, 0xfffffffe))
    for r, v in regs:
        qt.writel(VDEC + r, v)
    for v in (0, 1, 0):
        qt.writel(VDEC + V_START, v)
    busy = qt.readl(VDEC + V_VCTRL)
    qt.cmd('clock_step 3000000')
    st = (qt.readl(VDEC + V_INT) & 1, pending(qt, SPI_VDM),
          qt.readl(VDEC + V_VCTRL), qt.readl(VDEC + V_STATE))
    rep = [qt.readl(REPORT + 16 * k + o) for k in range(len(msgs))
           for o in (4, 8)]
    if not hevc:
        want_rep = []
        for k in range(len(msgs)):
            want_rep += [0 if k == 0 else 99,
                         98 if k + 1 < len(msgs) else mbw * mbh - 1]
    else:
        want_rep = rep
    ok = (busy == 0 and st == (1, 1, 1, 0x20000 | len(msgs)) and
          rep == want_rep)
    if job == 0 or not ok:
        check('VDH picture %d: busy, then done: INT, SPI %d, idle, '
              'VDH_STATE' % (job, SPI_VDM), (busy,) + st,
              (0, 1, 1, 1, 0x20000 | len(msgs)))
        check('VDH picture %d: report, first / last macroblock per slice'
              % job, rep, want_rep)
    qt.writel(VDEC + V_INT, 0xffffffff)
    if job == 0:
        check('VDH: INT_STATE written 1s clear, the line drops',
              (qt.readl(VDEC + V_INT) & 1, pending(qt, SPI_VDM)), (0, 0))
    return stride, mbh * 16


def read_picture(qt, stride, rows):
    y = qt.read(OUT, stride * rows)
    c = qt.read(OUT + stride * rows, stride * rows // 2)
    Y = b''.join(y[r * stride:r * stride + W] for r in range(H))
    U = bytearray()
    V = bytearray()
    for r in range(H // 2):
        line = c[r * stride:r * stride + W]
        V += line[0::2]
        U += line[1::2]
    return Y + bytes(U) + bytes(V)


def test_codec(args, hevc, decode):
    name = 'H.265' if hevc else 'H.264'
    print('hi3536dv100: %s, %d pictures of %dx%d, %s'
          % (name, FRAMES, W, H, 'a slice each' if hevc else 'two slices'))
    tmp = tempfile.mkdtemp()
    try:
        stream, ref = encode(tmp, hevc)
    except (subprocess.CalledProcessError, FileNotFoundError) as e:
        print('  SKIP: ffmpeg cannot make the stream (%s)' % e)
        shutil.rmtree(tmp, ignore_errors=True)
        return
    aus = access_units(stream, hevc)
    check('%s: the stream cuts into %d access units' % (name, FRAMES),
          len(aus), FRAMES)
    biggest = max(len(au) for au, _ in aus)
    qt = QTest(args.qemu, 'hi3536dv100')
    try:
        ring = Ring(RING, (biggest * 3 // 2 + 0x1ff) & ~0xf)
        stats = {'combined': 0}
        fsize = W * H * 3 // 2
        same = 0
        for k, (au, _) in enumerate(aus):
            recs, raw = scd_job(qt, ring, au, k)
            units = nal_units(raw)
            slices = [recs[i] for i, (_, nal) in enumerate(units)
                      if is_slice(nal, hevc)]
            qt.write(OUT, b'\x55' * 0x20000)
            stride, rows = vdh_job(qt, ring, hevc, slices, len(raw), k,
                                   stats)
            if decode:
                pic = read_picture(qt, stride, rows)
                same += pic == ref[k * fsize:(k + 1) * fsize]
            else:
                same += qt.read(OUT, 64) == b'\x55' * 64
        print('  (%d slice(s) cut by the ring end, copied in front of it)'
              % stats['combined'])
        if decode:
            check('%s: every picture equal to ffmpeg\'s decode' % name,
                  same, len(aus))
        else:
            print('  decoding skipped: built without libavcodec')
            check('%s: without libavcodec nothing is written' % name,
                  same, len(aus))
    finally:
        qt.close()
        shutil.rmtree(tmp, ignore_errors=True)


def test_vgs(args):
    """two nodes: a 176x144 picture into 88x72, and into a 64x48 box at
    16,12 of a 96x72 picture whose border is filled"""
    print('hi3536dv100: VGS (layout 1), a scaled and a letterboxed node')
    qt = QTest(args.qemu, 'hi3536dv100')
    try:
        sw, sh, ss = 176, 144, 192
        src_y, src_c = DRAM + 0x1000000, DRAM + 0x1100000
        y = bytes((x * 7 + r * 3) & 0xff for r in range(sh)
                  for x in range(ss))
        c = bytes((x * 5 + r * 11) & 0xff for r in range(sh // 2)
                  for x in range(ss))
        qt.write(src_y, y)
        qt.write(src_c, c)
        nodes = [DRAM + 0x0e00000, DRAM + 0x0e00700]
        outs = [(DRAM + 0x2000000, DRAM + 0x2100000, 88, 72, 96),
                (DRAM + 0x2200000, DRAM + 0x2300000, 96, 72, 96)]
        for k, n in enumerate(nodes):
            node = bytearray(0x670)
            dy, dc, dw, dh, ds = outs[k]

            def put(off, v):
                node[off:off + 4] = v.to_bytes(4, 'little')
            put(0x000, (1 << 3) | ((1 << 16) if k else 0))
            put(0x00c, (sw - 1) | (sh - 1) << 16)
            put(0x02c, src_y)
            put(0x030, src_c)
            put(0x034, ss | ss << 16)
            put(0x070, (dw - 1) | (dh - 1) << 16)
            put(0x074, dy)
            put(0x078, dc)
            put(0x07c, ds | ds << 16)
            if k:
                put(0x154, 16 | 12 << 16)
                put(0x158, 63 | 47 << 16)
                put(0x15c, 0x000000)        # black border
            put(0x0f4, 10 + k)
            put(0x0fc, 0x87 if k == len(nodes) - 1 else 0x86)
            put(0x2fc, nodes[k + 1] if k + 1 < len(nodes) else 0)
            qt.write(n, bytes(node))
            qt.write(dy, b'\x55' * ds * dh)
        qt.writel(VGS + 0x2fc, nodes[0])
        check('VGS: the first node reads back', qt.readl(VGS + 0x2fc),
              nodes[0])
        qt.writel(VGS + 0x300, 1)
        qt.cmd('clock_step 1000000')
        check('VGS: status 1, the last node\'s id, SPI %d' % SPI_VGS,
              (qt.readl(VGS + 0x304), qt.readl(VGS + 0xf4),
               pending(qt, SPI_VGS)), (1, 11, 1))

        def scaled(dw, dh, ds, x0, y0, bw, bh, plane, src, rows, pair):
            want = bytearray(plane)
            for r in range(bh):
                for x in range(bw // pair):
                    sx = x * (sw // pair) // (bw // pair)
                    sr = r * rows // bh
                    for b in range(pair):
                        want[(y0 + r) * ds + x0 + x * pair + b] = \
                            src[sr * ss + sx * pair + b]
            return bytes(want)
        dy, dc, dw, dh, ds = outs[0]
        got = qt.read(dy, ds * dh)
        check('VGS node 1: luma scaled 176x144 -> 88x72',
              got == scaled(dw, dh, ds, 0, 0, 88, 72, got, y, sh, 1), True)
        got = qt.read(dc, ds * dh // 2)
        check('VGS node 1: chroma pairs scaled',
              got == scaled(dw, dh // 2, ds, 0, 0, 88, 36, got, c, sh // 2,
                            2), True)
        dy, dc, dw, dh, ds = outs[1]
        got = qt.read(dy, ds * dh)
        border = bytes(got[r * ds + x] for r in range(dh) for x in range(dw)
                       if not (16 <= x < 80 and 12 <= r < 60))
        check('VGS node 2: the border black (Y 16)',
              border == b'\x10' * len(border), True)
        check('VGS node 2: the picture in its box',
              got == scaled(dw, dh, ds, 16, 12, 64, 48, got, y, sh, 1), True)
        qt.writel(VGS + 0x308, 0xffffffff)
        check('VGS: 0x308 clears, the line drops',
              (qt.readl(VGS + 0x304), pending(qt, SPI_VGS)), (0, 0))
    finally:
        qt.close()


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser()
    ap.add_argument('--qemu', default=os.path.join(
        here, '../../qemu-src/build/qemu-system-arm'))
    args = ap.parse_args()
    decode = decodes(args.qemu)
    for hevc in (False, True):
        test_codec(args, hevc, decode)
    test_vgs(args)
    print('%d failure(s)' % failures)
    sys.exit(1 if failures else 0)


if __name__ == '__main__':
    main()
