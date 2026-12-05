#!/usr/bin/env python3
"""nvt-live-frame.py [--bw W --bh H --sce 0|1] IMAGE...: is the live picture in each
screendump one coherent frame of qemu-bench's capture test pattern?

nvt-vcap316 draws, at the capture's output size, Y = (x + y) & 0xFF with one
Cb / Cr for the whole frame (Cb by camera and path, Cr the frame counter).
In the AHB80N04R-MH-V3 live view that picture is a W x H YUV420 SCE frame
(kept in nvt-sce.h's stand-in: x resampled to ALIGN32(W) * 3 / 4 and back),
which the VPE copies 1:1 into the display buffer and the LCD300 scales
(nearest) to the 1600x1200 desktop and turns to RGB (nvt-lcd300's yuv2rgb).
So every screen pixel of the video has a known luma; the frame's Cb / Cr are
estimated from the pixels whose channels did not clamp, and the whole
expected screen is computed, clamping included.

The check, by bands of rows (64 over the height), each in 8 column segments:
a segment shows the frame when most of its pixels are the expected colour
(within 1 a channel); a band must show it in at least 2 segments (the GUI's
windows and labels cover the rest). A band from another frame (another Cr),
from another picture or line pitch, or with another picture's chroma has no
such segment. --self-test builds a coherent screen and torn ones and checks
that only the coherent one passes. Exit status 0 when every image passes.
"""
import argparse
import sys
import numpy as np
from PIL import Image

BANDS, SEGS, MIN_SEGS = 64, 8, 2
TOL = 1             # per RGB channel (the model is exact)
MIN_MATCH = 0.80    # share of a segment's pixels at their expected colour


def yuv2rgb(y, u, v):
    """nvt-lcd300's conversion"""
    c = np.asarray(y, dtype=np.int64) - 16
    u = np.asarray(u, dtype=np.int64) - 128
    v = np.asarray(v, dtype=np.int64) - 128
    r = np.clip((298 * c + 409 * v + 128) >> 8, 0, 255)
    g = np.clip((298 * c - 100 * u - 208 * v + 128) >> 8, 0, 255)
    b = np.clip((298 * c + 516 * u + 128) >> 8, 0, 255)
    return np.stack(np.broadcast_arrays(r, g, b), axis=-1).astype(np.uint8)


def sce_x(bw):
    """the column each pixel of a bw-wide line reads back through the stand-in"""
    n = ((bw + 31) & ~31) * 3 // 4
    x = np.arange(bw)
    return -(-(x * n // bw) * bw // n)


def luma(sw, sh, bw, bh, sce):
    sy, sx = np.mgrid[0:sh, 0:sw]
    bx = sx * bw // sw
    by = sy * bh // sh
    if sce:
        bx = sce_x(bw)[bx]
    return ((bx + by) & 0xFF).astype(np.int64)


def chroma(rgb, y):
    """the frame's Cb, Cr: medians over pixels whose R / B did not clamp"""
    r, b = rgb[..., 0].astype(np.int64), rgb[..., 2].astype(np.int64)
    c = 298 * (y - 16)
    mr = (r > 0) & (r < 255)
    mb = (b > 0) & (b < 255)
    v = np.median((r[mr] * 256 - c[mr]) / 409.0) + 128 if mr.any() else 128
    u = np.median((b[mb] * 256 - c[mb]) / 516.0) + 128 if mb.any() else 128
    return int(round(u)), int(round(v))


def check(rgb, name, bw, bh, sce, quiet=False):
    sh, sw = rgb.shape[:2]
    y = luma(sw, sh, bw, bh, sce)
    u, v = chroma(rgb, y)
    best = None
    for du in (-1, 0, 1):          # rounding of the estimate
        for dv in (-1, 0, 1):
            exp = yuv2rgb(y, u + du, v + dv)
            ok = (np.abs(exp.astype(np.int64) - rgb.astype(np.int64)) <= TOL).all(axis=-1)
            if best is None or ok.mean() > best[0]:
                best = (ok.mean(), ok, u + du, v + dv)
    _, ok, u, v = best
    bad = []
    bh_ = sh / BANDS
    seg = sw // SEGS
    for k in range(BANDS):
        a, z = int(k * bh_), int((k + 1) * bh_)
        shown = sum(ok[a:z, s * seg:(s + 1) * seg].mean() >= MIN_MATCH for s in range(SEGS))
        if shown < MIN_SEGS:
            bad.append('rows %d-%d: the frame in %d of %d column segments' %
                       (a, z - 1, shown, SEGS))
    if not quiet:
        print('%s: Cb %d Cr %d, %.1f%% of the screen as expected: %s' %
              (name, u, v, 100 * ok.mean(), 'FAIL' if bad else 'PASS'))
        for line in bad[:12]:
            print('  ' + line)
    return not bad


def screen(sw, sh, bw, bh, sce, u, v):
    return yuv2rgb(luma(sw, sh, bw, bh, sce), u, v)


def self_test(bw, bh, sce):
    sw, sh = 1600, 1200
    dialog = (slice(450, 760), slice(400, 1200))
    good = screen(sw, sh, bw, bh, sce, 0x40, 0x37)
    good[dialog] = (12, 22, 60)         # the GUI's dialog, as the App shows it
    res = {'coherent (with a dialog over it)': check(good, '', bw, bh, sce, True)}
    t = good.copy()
    t[sh // 4:] = screen(sw, sh, bw, bh, sce, 0x40, 0x50)[sh // 4:]
    t[dialog] = (12, 22, 60)
    res['another frame (Cr) below 1/4'] = check(t, '', bw, bh, sce, True)
    t = good.copy()      # the chroma plane from a quarter down: another picture's luma
    lum = luma(sw, sh, bw, bh, sce)
    t[sh // 4:] = yuv2rgb(lum, lum, lum)[sh // 4:]
    res['luma-patterned chroma below 1/4'] = check(t, '', bw, bh, sce, True)
    t = good.copy()      # another line pitch from 1/4 to 3/4
    t[sh // 4:3 * sh // 4] = screen(sw, sh, bw * 3 // 4, bh, sce, 0x40, 0x37)[sh // 4:3 * sh // 4]
    res['another line pitch in the middle half'] = check(t, '', bw, bh, sce, True)
    t = good.copy()      # a band of 64 lines from a frame two counts on
    t[300:364] = screen(sw, sh, bw, bh, sce, 0x40, 0x39)[300:364]
    res['a 64-line band two frames on'] = check(t, '', bw, bh, sce, True)
    ok = True
    for i, (k, r) in enumerate(res.items()):
        want = i == 0
        ok &= r == want
        print('self-test: %s: %s%s' % (k, 'passes' if r else 'fails',
                                       '' if r == want else '  <-- WRONG'))
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bw', type=int, default=1280, help='the display frame width')
    ap.add_argument('--bh', type=int, default=1024, help='the display frame height')
    ap.add_argument('--sce', type=int, default=1, help='the capture frame is SCE')
    ap.add_argument('--self-test', action='store_true')
    ap.add_argument('images', nargs='*')
    a = ap.parse_args()
    if a.self_test:
        return 0 if self_test(a.bw, a.bh, a.sce) else 1
    ok = True
    for f in a.images:
        ok &= check(np.asarray(Image.open(f).convert('RGB')), f, a.bw, a.bh, a.sce)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
