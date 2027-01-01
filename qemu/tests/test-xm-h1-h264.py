#!/usr/bin/env python3
"""Drive the xm-h1 Hantro H1 model in H.264 mode the way Hantro's encoder
library does, and check that ffmpeg decodes what it produces.

The library writes the SPS and PPS itself, up to an 8-byte aligned output
pointer, and hands the H1 the header bits that did not fit (STR_HDR_REM_*,
counted in RLC_CTRL[28:23]).  The headers below are the ones majestic's XM530
backend writes (Main profile, CABAC); the model has to fit its slices to them.

    python3 qemu/tests/test-xm-h1-h264.py [--qemu PATH] [--keep OUT.h264]
        [--interleave | --shared]

--interleave: two channels of one size, as majestic runs its main and D1
channels on the one H1, with different headers (majestic's Main/CABAC and a
Baseline/CAVLC pair) and their own reference / reconstruction buffers, the
jobs alternating; each channel's stream must decode on its own.

--shared: the same two channels, reconstructing into one buffer they share,
as openxiongmai's libxmv200 has it: it changes places with the channel's
reference after each picture that came out.  One job overruns its output and
is dropped, and the program that runs them starts again on the same buffers.
"""
import argparse, atexit, math, os, shutil, subprocess, sys, tempfile

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(__file__))
from importlib import import_module
jt = import_module('test-xm-h1-jpeg')

H1 = jt.H1
# the second generation's H1 (XM533, XM535) sits where XM530V200 has its
# JPEG engine
H1_BASE = {'xm533': 0x21100000, 'xm535': 0x21100000}
REG = dict(jt.REG, ENC_CTRL0=0x040, HDR_REM_MSB=0x058, HDR_REM_LSB=0x05c,
           RLC_CTRL=0x094)
ENC_EN, MODE_H264, PIC_INTRA = 1, 3 << 1, 1 << 3
INT_ERROR, INT_BUF_FULL = 1 << 3, 1 << 5    # Hantro's ASIC_STATUS_ERROR / _BUFF_FULL

# SPS and PPS as the library leaves them: the PPS's last byte is the remainder
HEADERS = bytes.fromhex('00000001274d001f8d6a0b012684000003000400000300ca10'
                        '0000000128ee0b')
REMAINDER = 0xc8
# --baseline: what Sofia's library writes on the second-generation XM535
# (its 800x448 substream): Baseline profile, so CAVLC, and POC type 2
HEADERS_BASELINE = bytes.fromhex('000000012742001f8d6a0c839a1000000300100000'
                                 '030108400000000128ce3c')
REMAINDER_BASELINE = 0x80
IN_ADDR, BUF_ADDR, BUF_SIZE = 0x81000000, 0x82000000, 0x100000
REF_LUMA, RECON_LUMA = 0x01c, 0x024


def baseline_headers(w, h):
    """A Baseline (CAVLC, POC type 2) SPS and PPS for w x h, as start-coded
    NALs with emulation prevention."""
    def ue(v):
        v += 1
        return '0' * (v.bit_length() - 1) + format(v, 'b')

    def se(v):
        return ue(2 * v - 1 if v > 0 else -2 * v)

    def nal(head, bits):
        bits += '1'
        bits += '0' * (-len(bits) % 8)
        raw = bytes(int(bits[i:i + 8], 2) for i in range(0, len(bits), 8))
        out, zeros = bytearray(), 0
        for c in raw:
            if zeros >= 2 and c <= 3:
                out.append(3)
                zeros = 0
            out.append(c)
            zeros = zeros + 1 if c == 0 else 0
        return b'\x00\x00\x00\x01' + bytes([head]) + bytes(out)

    sps = (format(66, '08b') + '00000000' + format(31, '08b') + ue(0) +
           ue(0) + ue(2) + ue(1) + '0' + ue(w // 16 - 1) + ue(h // 16 - 1) +
           '1' + '1' + '0' + '0')
    pps = (ue(0) + ue(0) + '0' + '0' + ue(0) + ue(0) + ue(0) + '0' + '00' +
           se(0) + se(0) + se(0) + '1' + '0' + '0')
    return nal(0x67, sps) + nal(0x68, pps)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--qemu', default=os.path.join(os.path.dirname(__file__),
                    '..', '..', 'qemu-src', 'build', 'qemu-system-arm'))
    ap.add_argument('--machine', default='xm530')
    ap.add_argument('--keep')
    ap.add_argument('--frames', type=int, default=4)
    ap.add_argument('--baseline', action='store_true',
                    help="Sofia's Baseline (CAVLC) SPS/PPS instead of majestic's")
    ap.add_argument('--interleave', action='store_true',
                    help='two channels of one size, different headers, alternating')
    ap.add_argument('--shared', action='store_true',
                    help='two channels that share their reconstruction buffer')
    a = ap.parse_args()
    if a.shared:
        return shared(a)
    if a.interleave:
        return interleave(a)
    global HEADERS, REMAINDER, H1
    H1 = H1_BASE.get(a.machine, H1)
    w, h, qp = 704, 576, 28           # the SPS's size
    if a.baseline:
        HEADERS, REMAINDER = HEADERS_BASELINE, REMAINDER_BASELINE
        w, h = 800, 448
    fails = 0

    def check(ok, what):
        nonlocal fails
        print(('ok   ' if ok else 'FAIL ') + what)
        fails += not ok

    src = jt.test_frame(w, h)
    y_plane, uv = jt.to_nv12(src)
    dump = tempfile.mkdtemp()
    atexit.register(shutil.rmtree, dump, True)
    q = jt.QTest(a.qemu, a.machine, ('-global', 'xm-h1.dump-dir=' + dump))
    stream = b''
    try:
        q.write(IN_ADDR, y_plane)
        q.write(IN_ADDR + w * h, uv)
        for f in range(a.frames):
            # a GOP of 2, and a QP that moves at the second IDR, the way
            # majestic's rate control does it
            idr = f % 2 == 0
            qp = 24 if f < 2 else 28
            pre = HEADERS if idr else b''
            q.write(BUF_ADDR, pre)
            out = BUF_ADDR + len(pre)
            q.writel(H1 + REG['IN_IMG_CTRL'], (w << 12) | (jt.FMT_YUV420SP << 2))
            q.writel(H1 + REG['OUT'], out)
            q.writel(H1 + REG['STR_BUF_LIMIT'], BUF_SIZE - len(pre))
            q.writel(H1 + REG['IN0'], IN_ADDR)
            q.writel(H1 + REG['IN1'], IN_ADDR + w * h)
            q.writel(H1 + REG['HDR_REM_MSB'], REMAINDER << 24 if idr else 0)
            q.writel(H1 + REG['HDR_REM_LSB'], 0)
            q.writel(H1 + REG['RLC_CTRL'], (8 if idr else 0) << 23)
            q.writel(H1 + REG['ENC_CTRL0'], qp << 26)
            q.writel(H1 + REG['ENC_CTRL'], ((w // 16) << 19) | ((h // 16) << 10) |
                     MODE_H264 | (PIC_INTRA if idr else 0) | ENC_EN)
            irq = q.readl(H1 + REG['INTERRUPT'])
            check(bool(irq & jt.INT_FRAME_RDY), 'frame %d: FRAME_RDY (0x%x)' % (f, irq))
            n = q.readl(H1 + REG['STR_BUF_LIMIT']) // 8
            check(0 < n < BUF_SIZE, 'frame %d: %d stream bytes' % (f, n))
            stream += pre + q.read(out, n)
            q.writel(H1 + REG['INTERRUPT'], 0)

        # a job that cannot be done is not reported as a frame
        def bad_job(what, limit, row, expect):
            q.write(BUF_ADDR, b'\xa5' * 64)
            q.writel(H1 + REG['IN_IMG_CTRL'], (row << 12) | (jt.FMT_YUV420SP << 2))
            q.writel(H1 + REG['OUT'], BUF_ADDR)
            q.writel(H1 + REG['STR_BUF_LIMIT'], limit)
            q.writel(H1 + REG['RLC_CTRL'], 0)
            q.writel(H1 + REG['ENC_CTRL'], ((w // 16) << 19) | ((h // 16) << 10) |
                     MODE_H264 | ENC_EN)
            irq = q.readl(H1 + REG['INTERRUPT'])
            check(irq & expect and not irq & jt.INT_FRAME_RDY,
                  '%s: 0x%x, not FRAME_RDY' % (what, irq))
            check(q.read(BUF_ADDR, 64) == b'\xa5' * 64, '%s: nothing written' % what)
            q.writel(H1 + REG['INTERRUPT'], 0)

        bad_job('a 64-byte stream buffer', 64, w, INT_BUF_FULL)
        bad_job('a row shorter than the picture', BUF_SIZE, w - 16, INT_ERROR)
    finally:
        q.close()

    if a.keep:
        open(a.keep, 'wb').write(stream)
    tmp = tempfile.mkdtemp()
    atexit.register(shutil.rmtree, tmp, True)
    path = os.path.join(tmp, 'out.h264')
    open(path, 'wb').write(stream)
    r = subprocess.run(['ffmpeg', '-v', 'error', '-err_detect', 'explode',
                        '-i', path, '-f', 'rawvideo', '-pix_fmt', 'yuv420p', '-'],
                       capture_output=True)
    check(r.returncode == 0 and not r.stderr,
          'ffmpeg decodes it cleanly%s' % (': ' + r.stderr.decode()[-300:] if r.stderr else ''))
    fsz = w * h * 3 // 2                  # yuv420p, so the luma is untouched
    frames = len(r.stdout) // fsz
    check(frames == a.frames, 'ffmpeg returns %d of %d frames' % (frames, a.frames))
    # DC-only coding reproduces each plane at 4x4-block resolution: judge it
    # against the source averaged the same way
    def blocks(plane, pw, ph):
        ref = bytearray(pw * ph)
        for by in range(0, ph, 4):
            for bx in range(0, pw, 4):
                s = sum(plane[(by + j) * pw + bx + i] for j in range(4) for i in range(4))
                for j in range(4):
                    for i in range(4):
                        ref[(by + j) * pw + bx + i] = (s + 8) // 16
        return ref

    def psnr(a, b):
        mse = sum((x - y) ** 2 for x, y in zip(a, b)) / len(a)
        return 99.0 if mse == 0 else 10 * math.log10(255 ** 2 / mse)

    cw, ch = w // 2, h // 2
    refs = [blocks(y_plane, w, h), blocks(uv[0::2], cw, ch), blocks(uv[1::2], cw, ch)]
    for f in range(frames):
        dec = r.stdout[f * fsz:(f + 1) * fsz]
        planes = [dec[:w * h], dec[w * h:w * h + cw * ch], dec[w * h + cw * ch:]]
        p = [psnr(d, ref) for d, ref in zip(planes, refs)]
        check(min(p) > 45, 'frame %d PSNR Y %.1f / Cb %.1f / Cr %.1f dB against the '
              '4x4-averaged source (> 45)' % (f, *p))
    dumped = sorted(x for x in os.listdir(dump) if x.endswith('.h264'))
    check(len(dumped) == a.frames, 'dump-dir holds %d .h264 jobs' % len(dumped))
    # an IDR job's dump carries the SPS/PPS ahead of it: the files alone
    # concatenate into the same stream
    cat = b''.join(open(os.path.join(dump, x), 'rb').read() for x in dumped)
    check(cat == stream, 'the dumped jobs concatenate into the stream')

    print('=== %s: H1 H.264 ===' % ('PASS' if not fails else 'FAIL'))
    return 1 if fails else 0


def interleave(a):
    """Channels A (majestic's headers) and B (Baseline) at 704x576, jobs
    alternating A, B, A, B, ...; each one's own reference/reconstruction
    pair, swapped every job as Hantro's library does."""
    global H1
    H1 = H1_BASE.get(a.machine, H1)
    w, h = 704, 576
    fails = 0

    def check(ok, what):
        nonlocal fails
        print(('ok   ' if ok else 'FAIL ') + what)
        fails += not ok

    src = jt.test_frame(w, h)
    y_plane, uv = jt.to_nv12(src)
    chans = [dict(name='A', hdr=HEADERS, rem=REMAINDER, bufs=[0x84000000, 0x84200000]),
             dict(name='B', hdr=baseline_headers(w, h), rem=None,
                  bufs=[0x85000000, 0x85200000])]
    for c in chans:
        c['stream'] = b''
    q = jt.QTest(a.qemu, a.machine, ())
    try:
        q.write(IN_ADDR, y_plane)
        q.write(IN_ADDR + w * h, uv)
        for f in range(2 * a.frames):
            c = chans[f % 2]
            n_c = f // 2
            idr = n_c % 2 == 0
            pre = c['hdr'] if idr else b''
            q.write(BUF_ADDR, pre)
            out = BUF_ADDR + len(pre)
            q.writel(H1 + REG['IN_IMG_CTRL'], (w << 12) | (jt.FMT_YUV420SP << 2))
            q.writel(H1 + REG['OUT'], out)
            q.writel(H1 + REG['STR_BUF_LIMIT'], BUF_SIZE - len(pre))
            q.writel(H1 + REG['IN0'], IN_ADDR)
            q.writel(H1 + REG['IN1'], IN_ADDR + w * h)
            q.writel(H1 + REF_LUMA, c['bufs'][n_c % 2])
            q.writel(H1 + RECON_LUMA, c['bufs'][(n_c + 1) % 2])
            rem = c['rem'] if idr and c['rem'] is not None else None
            q.writel(H1 + REG['HDR_REM_MSB'], rem << 24 if rem is not None else 0)
            q.writel(H1 + REG['HDR_REM_LSB'], 0)
            q.writel(H1 + REG['RLC_CTRL'], (8 if rem is not None else 0) << 23)
            q.writel(H1 + REG['ENC_CTRL0'], 28 << 26)
            q.writel(H1 + REG['ENC_CTRL'], ((w // 16) << 19) | ((h // 16) << 10) |
                     MODE_H264 | (PIC_INTRA if idr else 0) | ENC_EN)
            irq = q.readl(H1 + REG['INTERRUPT'])
            check(bool(irq & jt.INT_FRAME_RDY),
                  '%s%d: FRAME_RDY (0x%x)' % (c['name'], n_c, irq))
            n = q.readl(H1 + REG['STR_BUF_LIMIT']) // 8
            c['stream'] += pre + q.read(out, n)
            q.writel(H1 + REG['INTERRUPT'], 0)
    finally:
        q.close()

    tmp = tempfile.mkdtemp()
    atexit.register(shutil.rmtree, tmp, True)
    for c in chans:
        path = os.path.join(tmp, c['name'] + '.h264')
        open(path, 'wb').write(c['stream'])
        r = subprocess.run(['ffmpeg', '-v', 'error', '-err_detect', 'explode',
                            '-i', path, '-f', 'rawvideo', '-pix_fmt', 'yuv420p', '-'],
                           capture_output=True)
        check(r.returncode == 0 and not r.stderr, 'channel %s decodes on its own%s' %
              (c['name'], ': ' + r.stderr.decode()[-200:] if r.stderr else ''))
        frames = len(r.stdout) // (w * h * 3 // 2)
        check(frames == a.frames, 'channel %s: %d of %d frames' %
              (c['name'], frames, a.frames))
    print('=== %s: H1 H.264, two channels interleaved ===' %
          ('PASS' if not fails else 'FAIL'))
    return 1 if fails else 0


def shared(a):
    """Channels A (Baseline) and B (majestic's headers) at 704x576: three
    buffers, a spare that each picture is rebuilt into and each channel's
    reference.  A first program codes one picture of A and ends; the next
    starts both again on the same buffers, and a P picture of each overruns:
    it is dropped, and the channel goes on from its last one."""
    global H1
    H1 = H1_BASE.get(a.machine, H1)
    w, h, rounds = 704, 576, 8
    fails = 0

    def check(ok, what):
        nonlocal fails
        print(('ok   ' if ok else 'FAIL ') + what)
        fails += not ok

    y_plane, uv = jt.to_nv12(jt.test_frame(w, h))
    q = jt.QTest(a.qemu, a.machine, ())

    def program():
        return [0x84000000], [
            dict(name='A', hdr=baseline_headers(w, h), rem=None, ref=0x84200000,
                 stream=b'', n=0),
            dict(name='B', hdr=HEADERS, rem=REMAINDER, ref=0x84400000,
                 stream=b'', n=0)]

    def job(c, spare, room):
        idr = c['n'] == 0
        pre = c['hdr'] if idr else b''
        rem = c['rem'] if idr and c['rem'] is not None else None
        q.write(BUF_ADDR, pre)
        for reg, v in ((REG['IN_IMG_CTRL'], (w << 12) | (jt.FMT_YUV420SP << 2)),
                       (REG['OUT'], BUF_ADDR + len(pre)),
                       (REG['STR_BUF_LIMIT'], room),
                       (REG['IN0'], IN_ADDR), (REG['IN1'], IN_ADDR + w * h),
                       (REF_LUMA, c['ref']), (RECON_LUMA, spare[0]),
                       (REG['HDR_REM_MSB'], rem << 24 if rem is not None else 0),
                       (REG['HDR_REM_LSB'], 0),
                       (REG['RLC_CTRL'], (8 if rem is not None else 0) << 23),
                       (REG['ENC_CTRL0'], 28 << 26),
                       (REG['ENC_CTRL'], ((w // 16) << 19) | ((h // 16) << 10) |
                        MODE_H264 | (PIC_INTRA if idr else 0) | ENC_EN)):
            q.writel(H1 + reg, v)
        irq = q.readl(H1 + REG['INTERRUPT'])
        q.writel(H1 + REG['INTERRUPT'], 0)
        if irq & jt.INT_FRAME_RDY:
            n = q.readl(H1 + REG['STR_BUF_LIMIT']) // 8
            c['stream'] += pre + q.read(BUF_ADDR + len(pre), n)
            c['n'] += 1
            c['ref'], spare[0] = spare[0], c['ref']
        return irq

    try:
        q.write(IN_ADDR, y_plane)
        q.write(IN_ADDR + w * h, uv)
        spare, chans = program()
        check(job(chans[0], spare, BUF_SIZE) & jt.INT_FRAME_RDY,
              'the first program: a picture')
        spare, chans = program()
        for f in range(rounds):
            for i, c in enumerate(chans):
                over = f == 3 + i
                irq = job(c, spare, 64 if over else BUF_SIZE)
                check(irq & (INT_BUF_FULL if over else jt.INT_FRAME_RDY),
                      '%s, round %d: %s (0x%x)' % (
                          c['name'], f, 'overruns' if over else 'FRAME_RDY', irq))
    finally:
        q.close()

    tmp = tempfile.mkdtemp()
    atexit.register(shutil.rmtree, tmp, True)
    for c in chans:
        path = os.path.join(tmp, c['name'] + '.h264')
        open(path, 'wb').write(c['stream'])
        r = subprocess.run(['ffmpeg', '-v', 'error', '-err_detect', 'explode',
                            '-i', path, '-f', 'rawvideo', '-pix_fmt', 'yuv420p', '-'],
                           capture_output=True)
        check(r.returncode == 0 and not r.stderr, 'channel %s decodes on its own%s' %
              (c['name'], ': ' + r.stderr.decode()[-200:] if r.stderr else ''))
        frames = len(r.stdout) // (w * h * 3 // 2)
        check(frames == rounds - 1, 'channel %s: %d of %d frames' %
              (c['name'], frames, rounds - 1))
    print('=== %s: H1 H.264, two channels sharing a buffer ===' %
          ('PASS' if not fails else 'FAIL'))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
