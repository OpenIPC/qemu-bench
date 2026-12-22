#!/usr/bin/env python3
"""QTest for NA51103's AI engines (nt98331 / nt98332): the CNN at
0x2_F0400000 (SPI 75), NUE2 at 0x2_F0430000 (SPI 73) and NUE at
0x2_F0420000 (SPI 72), driven the way open_kdrv_ai (and the vendor's
kdrv_ai 01.04) does: a link list of 64-bit register updates in DDR
(8 << 60 | byte enables << 44 | offset << 32 | value; nextll 2 << 60 |
address << 8; null), its address in the engine's list register, the list
interrupts enabled, control bit 28; done is list end (status bit 8),
write-1-to-clear, on the engine's SPI.

What the CNN computes is checked against a reference written here from
the rules measured bit-exact on NA51089 silicon (the same datapath):
round half away from zero at every stage, the accumulator's
CONV_SHIFT_ACC, the scale-shift stages, BN's 8-byte words (alpha [23:0],
mean [35:24], beta [47:36], conv bias [59:48]), a 16-bit bias slot a set
without BN, the 16-bit saturation after the eltwise-out scale, the leaky
slope, 8-bit outputs rounded a second time; max pooling, the eltwise add,
scale-up, deconvolution and a two-job list (a depthwise layer's shape).
NUE2's YUV 4:2:0 (NV12, NV21) to planar R, G, B with scaling (down, up,
weights of exactly a half) and the mean is checked against the rules
measured byte for byte on NT98332 silicon (hw/misc/nvt-ai.c).  The idle bits
kdrv_ai polls: CNN 0x214 bit 16, NUE2 0x0F0 bit 31, NUE 0x1AC bit 15.

    python3 qemu/tests/test-nvt-ai103.py [--qemu PATH]
"""
import argparse, os, random, struct, sys, time

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(__file__))
from qtest_harness import QTest  # noqa: E402

CNN, NUE, NUE2 = 0x2F0400000, 0x2F0420000, 0x2F0430000
GICD = 0x2FFF01000
LL = 0x01000000                 # the list
BUF = 0x01100000                # inputs, weights, outputs

failures = 0


def check(name, got, want):
    global failures
    ok = got == want
    print('  %s %s' % ('ok  ' if ok else 'FAIL', name))
    if not ok:
        if isinstance(got, list) and isinstance(want, list):
            bad = [i for i in range(min(len(got), len(want)))
                   if got[i] != want[i]]
            print('       %d of %d differ, first at %s: got %r want %r' %
                  (len(bad), len(want), bad[:1],
                   got[bad[0]] if bad else got, want[bad[0]] if bad else want))
        else:
            print('       got  %r\n       want %r' % (got, want))
        failures += 1


def upd(off, val):
    return 8 << 60 | 0xF << 44 | off << 32 | (val & 0xFFFFFFFF)


def nextll(addr):
    return 2 << 60 | addr << 8


def ll_bytes(cmds):
    return b''.join(struct.pack('<Q', c) for c in cmds)


def prog(regs):
    """One job's updates, ending with the 0x200 write the compiler emits."""
    return [upd(o, v) for o, v in regs.items()] + [upd(0x200, 0)]


class Eng:
    def __init__(self, qt, base, spi, inte, ints, ll):
        self.qt, self.base, self.spi = qt, base, spi
        self.inte, self.ints, self.ll = inte, ints, ll

    def r(self, off):
        return self.qt.readl(self.base + off)

    def w(self, off, v):
        self.qt.writel(self.base + off, v)

    def pending(self):
        n = 32 + self.spi
        return bool(self.qt.readl(GICD + 0x200 + n // 32 * 4) & 1 << n % 32)

    def run(self, cmds, timeout=60):
        """Fire the list at LL; True once list end is raised."""
        self.qt.write(LL, ll_bytes(cmds))
        self.w(self.ints, 0xFFFFFFFF)
        self.w(self.inte, 1 << 8 | 1 << 9)
        self.w(self.ll, LL)
        self.w(0x000, 1 << 28)
        t0 = time.time()
        while time.time() - t0 < timeout:
            self.qt.cmd('clock_step 1000000')
            if self.r(self.ints) & (1 << 8 | 1 << 9):
                break
            time.sleep(0.005)
        st = self.r(self.ints)
        irq = self.pending()
        self.w(self.ints, st)
        self.w(0x000, 0)
        return st, irq


# ---- the reference: NA51103's CNN, from the measured rules ----

LIM = 1 << 40


def shr(v, s):
    """>> s, rounding half away from zero"""
    if not s:
        return v
    h = 1 << (s - 1)
    return (v + h) >> s if v >= 0 else -((-v + h) >> s)


def clamp(v):
    return max(-LIM, min(LIM, v))


def shl(v, s):
    v = clamp(v)
    if v and (s > 40 or abs(v) > LIM >> s):
        return -LIM if v < 0 else LIM
    return v << s


def ss(v, reg):
    """a scale-shift stage: [27:12] scale, [8:4] shift, bit 0 left"""
    s = reg >> 4 & 0x1F
    v = clamp(v) * (reg >> 12 & 0xFFFF)
    return shl(v, s) if reg & 1 else clamp(shr(v, s))


def sext(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


def act(v, reg):
    if reg & 1 << 16:
        v = -v
    return v if v >= 0 else shr(v * sext(reg, 12), 7 + (reg >> 12 & 0xF))


def sat(v, signed, wide):
    lo = (-32768 if wide else -128) if signed else 0
    hi = (32767 if wide else 127) if signed else (65535 if wide else 255)
    return max(lo, min(hi, v))


def w12_pack(ws):
    bits = 0
    for i, w in enumerate(ws):
        bits |= (w & 0xFFF) << (12 * i)
    n = (len(ws) * 12 + 63) // 64 * 8
    return bits.to_bytes(n, 'little')


KER = {4: (1, 1), 3: (3, 3), 2: (5, 5)}


def ref_conv(x, ws, C, H, W, sets, k, stride, pads):
    """x[c][y][x], ws OIHW; zero padding of k // 2 on the padded sides"""
    hk = k // 2
    pt, pb, pl, pr = [hk if pads & b else 0 for b in (1, 2, 4, 8)]
    oh = (H + pt + pb - k) // stride + 1
    ow = (W + pl + pr - k) // stride + 1
    out = [[[0] * ow for _ in range(oh)] for _ in range(sets)]
    for s in range(sets):
        for oy in range(oh):
            for ox in range(ow):
                a = 0
                for c in range(C):
                    for ky in range(k):
                        iy = oy * stride + ky - pt
                        if not 0 <= iy < H:
                            continue
                        for kx in range(k):
                            ix = ox * stride + kx - pl
                            if 0 <= ix < W:
                                a += ws[((s * C + c) * k + ky) * k + kx] * \
                                     x[c][iy][ix]
                out[s][oy][ox] = a
    return out


def planar(maps, wide, signed):
    b = bytearray()
    for m in maps:
        for row in m:
            for v in row:
                v = sat(v, signed, wide)
                b += struct.pack('<h' if wide and signed else
                                 '<H' if wide else
                                 '<b' if signed else '<B', v)
    return bytes(b)


def unplanar(data, C, H, W, wide, signed):
    es = 2 if wide else 1
    fmt = ('<h' if signed else '<H') if wide else ('<b' if signed else '<B')
    return [struct.unpack_from(fmt, data, i * es)[0]
            for i in range(C * H * W)]


def flat(maps):
    return [v for m in maps for row in m for v in row]


def rnd_map(rng, C, H, W, lo, hi):
    return [[[rng.randint(lo, hi) for _ in range(W)] for _ in range(H)]
            for _ in range(C)]


def cnn_conv_job(cnn, rng, name, C, H, W, sets, kersel, bn, act_reg, shacc,
                 out16, in_signed=True, stride_sel=0):
    """A convolution job, out0, against the reference."""
    k = KER[kersel][0]
    stride = 1 << stride_sel
    pads = 0xF if k > 1 else 0
    x = rnd_map(rng, C, H, W, -128 if in_signed else 0,
                127 if in_signed else 255)
    ws = [rng.randint(-2048, 2047) for _ in range(sets * C * k * k)]
    wbytes = w12_pack(ws)
    conv_ss = 1 << 12 | 3 << 4          # x1 >> 3
    out_ss = 3 << 12 | 1 << 4           # x3 >> 1
    elt_ss = 1 << 12
    shb, shm, shbb, sha = 2, 1, 3, 12
    acc = ref_conv(x, ws, C, H, W, sets, k, stride, pads)
    oh, ow = len(acc[0]), len(acc[0][0])
    if bn:
        recs = []
        for s in range(sets):
            alpha = rng.randint(-(1 << 20), 1 << 20)
            mean = rng.randint(-2048, 2047)
            beta = rng.randint(-2048, 2047)
            cb = rng.randint(-2048, 2047)
            recs.append((alpha, mean, beta, cb))
        bias = b''.join(struct.pack('<Q', (a & 0xFFFFFF) | (m & 0xFFF) << 24 |
                                    (bb & 0xFFF) << 36 | (c & 0xFFF) << 48)
                        for a, m, bb, c in recs)
    else:
        bvals = [rng.randint(-2048, 2047) for _ in range(sets)]
        bias = b''.join(struct.pack('<h', b) for b in bvals)
    ref = []
    for s in range(sets):
        for oy in range(oh):
            for ox in range(ow):
                v = shr(acc[s][oy][ox], shacc)
                v = ss(v, conv_ss)
                if bn:
                    a, m, bb, c = recs[s]
                    d = max(-(1 << 38), min(1 << 38,
                                            v + shl(c, shb) - shl(m, shm)))
                    v = clamp(shr(d * a, sha) + shl(bb, shbb))
                else:
                    v = clamp(v + shl(bvals[s], shb))
                v = ss(v, elt_ss)
                v = max(-32768, min(32767, v))
                if act_reg is not None:
                    v = act(v, act_reg)
                v = shr(ss(v, out_ss), 0 if out16 else 8)
                ref.append(sat(v, True, out16))
    a_in, a_w = BUF, BUF + 0x40000
    a_b, a_o = BUF + 0x80000, BUF + 0xC0000
    a_x = BUF + 0x100000        # at 0x034: a record the job must not read
    cnn.qt.write(a_in, planar(x, False, in_signed))
    cnn.qt.write(a_w, wbytes)
    cnn.qt.write(a_b, bias)
    cnn.qt.write(a_x, bytes([0x5A] * len(bias)))
    cnn.qt.write(a_o, b'\xAA' * (sets * oh * ow * 2))
    es = 2 if out16 else 1
    mode = 1 << 12 | (1 << 8 if bn else 0) | (1 << 9 if act_reg is not None
                                              else 0)
    io = (1 << 4 if in_signed else 0) | 1 << 6 | 1 << 8 | \
        (1 << 9 if out16 else 0)
    regs = {
        0x010: a_in, 0x030: a_w, 0x034: a_x, 0x038: a_b, 0x044: a_o,
        0x020: W, 0x024: W * H, 0x04C: ow * es, 0x050: ow * oh * es,
        0x05C: W | H << 12, 0x060: C | 1 << 12, 0x064: io,
        0x068: kersel | stride_sel << 4 | sets << 8 | shacc << 20,
        0x06C: pads | shb << 8, 0x078: shm | shbb << 8 | sha << 21,
        0x090: act_reg or 0, 0x0AC: conv_ss, 0x0B0: elt_ss, 0x0B4: out_ss,
        0x004: mode, 0x0D4: len(ws) * 12,
    }
    st, irq = cnn.run(prog(regs) + [0])
    check('%s: list end, interrupt on SPI 75' % name,
          (bool(st & 1 << 8), irq), (True, True))
    got = unplanar(cnn.qt.read(a_o, sets * oh * ow * es), sets, oh, ow,
                   out16, True)
    check('%s: out0 %dx%dx%d bit-exact' % (name, ow, oh, sets), got, ref)


def test_cnn(qt):
    print('nvt-ai103: CNN')
    cnn = Eng(qt, CNN, 75, 0x008, 0x00C, 0x040)
    check('idle (0x214 bit 16)', bool(cnn.r(0x214) & 1 << 16), True)
    rng = random.Random(1405)
    cnn_conv_job(cnn, rng, 'conv 3x3 + bias, leaky 0.1, int8', 3, 7, 9, 4, 3,
                 False, 819 | 6 << 12, 0, False)
    cnn_conv_job(cnn, rng, 'conv 3x3 + BN + conv bias, ReLU, int16', 5, 6, 8,
                 6, 3, True, 0, 0, True)
    cnn_conv_job(cnn, rng, 'conv 1x1, CONV_SHIFT_ACC 3, no act, int8 '
                 '(u8 in)', 6, 5, 7, 3, 4, False, None, 3, False,
                 in_signed=False)
    cnn_conv_job(cnn, rng, 'conv 5x5 stride 2, BN, negated leaky', 2, 9, 11,
                 3, 2, True, 300 | 2 << 12 | 1 << 16, 0, False, stride_sel=1)
    test_cnn_pool(cnn, rng)
    test_cnn_eltwise(cnn, rng)
    test_cnn_scaleup(cnn, rng)
    test_cnn_two_jobs(cnn, rng)


def test_cnn_pool(cnn, rng):
    """conv 1x1 (identity weights) -> ReLU -> out1 2x2 s2 max pool, int8"""
    C, H, W = 2, 6, 8
    x = rnd_map(rng, C, H, W, -128, 127)
    ws = [64 if s == c else 0 for s in range(C) for c in range(C)]
    ws += [0] * 13
    a_in, a_w, a_b, a_o = BUF, BUF + 0x40000, BUF + 0x80000, BUF + 0xC0000
    cnn.qt.write(a_in, planar(x, False, True))
    cnn.qt.write(a_w, w12_pack(ws))
    cnn.qt.write(a_b, b'\0' * 16)
    oh, ow = H // 2, W // 2
    act1_ss, pool_ss = 1 << 12 | 2 << 4, 1 << 12
    ref = []
    for c in range(C):
        a1 = [[shr(ss(act(ss(ss(x[c][y][xx] * 64, 1 << 12), 1 << 12), 0),
                     act1_ss), 0) for xx in range(W)] for y in range(H)]
        for y in range(oh):
            for xx in range(ow):
                m = max(a1[2 * y + dy][2 * xx + dx]
                        for dy in (0, 1) for dx in (0, 1))
                ref.append(sat(ss(m, pool_ss), True, False))
    regs = {
        0x010: a_in, 0x030: a_w, 0x034: a_b, 0x038: a_b, 0x048: a_o,
        0x020: W, 0x024: W * H, 0x054: ow, 0x058: ow * oh,
        0x05C: W | H << 12, 0x060: C | 1 << 12,
        0x064: 1 << 4 | 1 << 7 | 1 << 13 | 1 << 14,
        0x068: 4 | C << 8, 0x06C: 0, 0x094: 0,
        0x098: 0 << 8 | 1 << 4 | 1 << 1,    # 2x2, stride 2, floor, max
        0x09C: 0, 0x0AC: 1 << 12, 0x0B0: 1 << 12, 0x0B8: act1_ss,
        0x0BC: pool_ss, 0x004: 1 << 12 | 1 << 9 | 1 << 10,
        0x0D4: len(ws) * 12,
    }
    st, _ = cnn.run(prog(regs) + [0])
    got = unplanar(cnn.qt.read(a_o, C * oh * ow), C, oh, ow, False, True)
    check('ReLU + 2x2/2 max pool on out1 (int8, x256 path)', got, ref)


def test_cnn_eltwise(cnn, rng):
    """element-wise add of two int16 maps (no convolution), int16 out"""
    C, H, W = 3, 4, 5
    a = rnd_map(rng, C, H, W, -3000, 3000)
    b = rnd_map(rng, C, H, W, -3000, 3000)
    a_in, a_e, a_o = BUF, BUF + 0x40000, BUF + 0xC0000
    cnn.qt.write(a_in, planar(a, True, True))
    cnn.qt.write(a_e, planar(b, True, True))
    c0, c1, s0, s1, so = 3, -2, 1, 2, 1
    in_ss = 1 << 12 | 1 << 4
    ref = []
    for c in range(C):
        for y in range(H):
            for xx in range(W):
                v = ss(a[c][y][xx], 1 << 12)
                va = clamp(shr(clamp(v) * c0, s0))
                vb = clamp(shr(ss(b[c][y][xx], in_ss) * c1, s1))
                v = shr(va + vb, so)
                v = max(-32768, min(32767, ss(v, 1 << 12)))
                ref.append(sat(ss(v, 1 << 12), True, True))
    regs = {
        0x010: a_in, 0x03C: a_e, 0x044: a_o, 0x020: W * 2,
        0x024: W * H * 2, 0x028: W * 2, 0x02C: W * H * 2, 0x04C: W * 2,
        0x050: W * H * 2, 0x05C: W | H << 12, 0x060: C | 1 << 12,
        0x064: 1 << 4 | 1 << 5 | 1 << 6 | 1 << 8 | 1 << 9,
        0x084: 1 | 2 | s0 << 4 | s1 << 12 | so << 20,
        0x088: (c0 & 0xFFFF) | (c1 & 0xFFFF) << 16, 0x0A8: in_ss,
        0x0AC: 1 << 12, 0x0B0: 1 << 12, 0x0B4: 1 << 12, 0x004: 1 << 11,
    }
    cnn.run(prog(regs) + [0])
    got = unplanar(cnn.qt.read(a_o, C * H * W * 2), C, H, W, True, True)
    check('eltwise add, int16 in and out', got, ref)


def test_cnn_scaleup(cnn, rng):
    """scale-up x2 (CNN_MODE 2), int8; deconvolution's spread x2 (mode 1)"""
    C, H, W = 2, 3, 4
    x = rnd_map(rng, C, H, W, -128, 127)
    a_in, a_o = BUF, BUF + 0xC0000
    cnn.qt.write(a_in, planar(x, False, True))
    oh, ow = 2 * H, 2 * W
    regs = {
        0x010: a_in, 0x044: a_o, 0x020: W, 0x024: W * H, 0x04C: ow,
        0x050: ow * oh, 0x05C: W | H << 12, 0x060: C | 1 << 12,
        0x064: 1 << 4 | 1 << 6 | 1 << 8, 0x0A4: 1, 0x0B4: 1 << 12,
        0x004: 2,
    }
    cnn.run(prog(regs) + [0])
    got = unplanar(cnn.qt.read(a_o, C * oh * ow), C, oh, ow, False, True)
    ref = [x[c][y // 2][xx // 2] for c in range(C) for y in range(oh)
           for xx in range(ow)]
    check('scale-up x2 (nearest), int8', got, ref)
    # deconvolution: stride 2, pads 1/1/1/1 with value 0
    oh, ow = (H - 1) * 2 + 1 + 2, (W - 1) * 2 + 1 + 2
    regs.update({0x04C: ow, 0x050: ow * oh, 0x0A4: 0,
                 0x0A0: 1 | 1 << 2 | 1 << 4 | 1 << 6 | 1 << 24, 0x004: 1})
    cnn.run(prog(regs) + [0])
    got = unplanar(cnn.qt.read(a_o, C * oh * ow), C, oh, ow, False, True)
    ref = []
    for c in range(C):
        for y in range(oh):
            for xx in range(ow):
                yy, xr = y - 1, xx - 1
                ok = 0 <= yy < 2 * H - 1 and 0 <= xr < 2 * W - 1 and \
                    not yy % 2 and not xr % 2
                ref.append(x[c][yy // 2][xr // 2] if ok else 0)
    check('deconvolution spread x2 with 1-pixel pads, int8', got, ref)


def test_cnn_two_jobs(cnn, rng):
    """one list, two jobs joined by a nextll (each a channel, as the
    vendor's depthwise layers): both run, list end once"""
    H, W = 5, 6
    outs, cmds = [], []
    for j in range(2):
        x = rnd_map(rng, 1, H, W, -128, 127)
        ws = [rng.randint(-512, 511) for _ in range(9)] + [0] * 7
        a_in, a_w = BUF + j * 0x10000, BUF + 0x40000 + j * 0x1000
        a_b, a_o = BUF + 0x80000 + j * 0x100, BUF + 0xC0000 + j * 0x1000
        cnn.qt.write(a_in, planar(x, False, True))
        cnn.qt.write(a_w, w12_pack(ws))
        cnn.qt.write(a_b, b'\0\0')
        acc = ref_conv(x, ws, 1, H, W, 1, 3, 1, 0xF)
        outs.append((a_o, [sat(shr(ss(max(-32768, min(32767,
                                                       ss(ss(v, 1 << 12),
                                                          1 << 12))),
                                      1 << 12), 8), True, False)
                           for row in acc[0] for v in row]))
        regs = {
            0x010: a_in, 0x030: a_w, 0x034: a_b, 0x038: a_b, 0x044: a_o,
            0x020: W, 0x024: W * H, 0x04C: W, 0x050: W * H,
            0x05C: W | H << 12, 0x060: 1 | 1 << 12,
            0x064: 1 << 4 | 1 << 6 | 1 << 8, 0x068: 3 | 1 << 8, 0x06C: 0xF,
            0x0AC: 1 << 12, 0x0B0: 1 << 12, 0x0B4: 1 << 12,
            0x004: 1 << 12, 0x0D4: len(ws) * 12,
        }
        cmds.append(prog(regs))
    first = cmds[0] + [0]
    first[-1] = nextll(LL + len(first) * 8)
    st, irq = cnn.run(first + cmds[1] + [0])
    check('two-job list: list end, interrupt', (bool(st & 1 << 8), irq),
          (True, True))
    for j, (a_o, ref) in enumerate(outs):
        got = unplanar(cnn.qt.read(a_o, H * W), 1, H, W, False, True)
        check('two-job list: job %d output' % j, got, ref)


# ---- NUE2 ----

def clamp8(v):
    return 0 if v < 0 else 255 if v > 255 else v


def test_nue2(qt):
    print('nvt-ai103: NUE2')
    nue2 = Eng(qt, NUE2, 73, 0x03C, 0x040, 0x014)
    check('idle (0x0F0 bit 31)', bool(nue2.r(0x0F0) & 1 << 31), True)
    nue2_yuv(nue2, qt, 16, 12, 6, 5, False)     # down
    nue2_yuv(nue2, qt, 16, 12, 6, 5, True)      # down, NV21
    nue2_yuv(nue2, qt, 16, 12, 11, 12, False)   # x step 1.5: weights of 128
    nue2_yuv(nue2, qt, 10, 8, 16, 12, False)    # up
    nue2_yuv(nue2, qt, 16, 8, 6, 12, True)      # x down, y up
    nue2_yuv(nue2, qt, 10, 8, 16, 12, False, upbits=False)


def nue2_rate(n_in, n_out):
    """An axis's rate as the vendor's vendor_ais_update_1st_layer_parm
    programs it: (down rate, fraction, upscale).  An upscale's down rate
    is -1, so 127; its function bit makes the engine ignore it."""
    step = ((n_in - 1) << 16) // (n_out - 1)
    return ((step >> 16) - 1) & 0x7F, step & 0xFFFF, n_out > n_in


def nue2_lerp(a, b, w):
    """NA51103's interpolation: 8-bit weight, rounded; at exactly half way
    the sum halved with its low bit cleared when odd."""
    if w == 128:
        s = a + b
        return (s >> 1) & ~(s & 1)
    return (a * (256 - w) + b * w + 128) >> 8


def nue2_yuv(nue2, qt, iw, ih, ow, oh, nv21, upbits=True):
    """YUV 4:2:0 to R, G, B (outputs 0, 1, 2), scaled, minus the mean, as
    measured on NT98332 silicon (hw/misc/nvt-ai.c, NA51103's Nue2Var):
    the 12-bit matrix at the input's size, then each plane scaled rows
    first by the programmed rates.  NV21 (YUV mode 1, bit 21): V before U.
    Without its upscale bits an upscale's step overruns the input: the
    silicon never ends the list; the model writes nothing."""
    rng = random.Random(7 + iw * 100 + ow)
    yp = bytes(rng.randrange(256) for _ in range(iw * ih))
    uv = bytes(rng.randrange(256) for _ in range(iw * ih // 2))
    a_y, a_uv = BUF, BUF + 0x10000
    a_o = [BUF + 0x20000 + i * 0x1000 for i in range(3)]
    qt.write(a_y, yp)
    qt.write(a_uv, uv)
    for a in a_o:
        qt.write(a, b'\xee' * (ow * oh))
    mean = (123, 116, 103)
    coef = ((12, 5733), (-1409, -2938), (7259, -26))
    planes = [[[0] * iw for _ in range(ih)] for _ in range(3)]
    for y in range(ih):
        for x in range(iw):
            Y = yp[y * iw + x]
            u = uv[(y // 2) * iw + (x & ~1) + nv21] - 128
            v = uv[(y // 2) * iw + (x & ~1) + (not nv21)] - 128
            for c, (a, b) in enumerate(coef):
                planes[c][y][x] = clamp8(Y + ((a * u + b * v + 2048) >> 12))
    xd, xf, xu = nue2_rate(iw, ow)
    yd, yf, yu = nue2_rate(ih, oh)
    xstep = (0 if xu else (xd + 1) << 16) | xf
    ystep = (0 if yu else (yd + 1) << 16) | yf
    refs = []
    for c in range(3):
        out = []
        for oy in range(oh):
            p = oy * ystep
            y0, y1 = p >> 16, min((p >> 16) + 1, ih - 1)
            row = [nue2_lerp(planes[c][y0][x], planes[c][y1][x],
                             (p & 0xFFFF) >> 8) for x in range(iw)]
            for ox in range(ow):
                p = ox * xstep
                x0, x1 = p >> 16, min((p >> 16) + 1, iw - 1)
                v = nue2_lerp(row[x0], row[x1], (p & 0xFFFF) >> 8) - mean[c]
                out.append(max(-128, min(127, v)))
        refs.append(out)
    func = 1 | 2 | 1 << 14 | nv21 << 21
    if upbits:
        func |= xu << 24 | yu << 25
    regs = {
        0x004: func, 0x008: a_y, 0x00C: a_uv,
        0x018: a_o[0], 0x01C: a_o[1], 0x020: a_o[2],
        0x024: iw, 0x028: iw, 0x030: ow, 0x034: ow, 0x038: ow,
        0x044: iw | ih << 16, 0x058: ow | oh << 16,
        0x048: xd | yd << 8, 0x04C: xf | yf << 16, 0x05C: 1 | 1 << 16,
        0x060: mean[0] | mean[1] << 8 | mean[2] << 16,
    }
    st, irq = nue2.run(prog(regs) + [0])
    what = '%s %dx%d -> RGB %dx%d - mean%s' % (
        'NV21' if nv21 else 'NV12', iw, ih, ow, oh,
        '' if upbits or not (xu or yu) else ', no upscale bits')
    check('%s: list end, SPI 73' % what, (bool(st & 1 << 8), irq),
          (True, True))
    if not upbits and (xu or yu):
        check('%s: nothing written' % what,
              [qt.read(a, ow * oh) for a in a_o], [b'\xee' * (ow * oh)] * 3)
        return
    for c, name in enumerate('RGB'):
        got = list(struct.unpack('<%db' % (ow * oh),
                                 qt.read(a_o[c], ow * oh)))
        check('%s: output %d (%s), signed' % (what, c, name), got, refs[c])


def test_nue(qt):
    print('nvt-ai103: NUE')
    nue = Eng(qt, NUE, 72, 0x038, 0x03C, 0x024)
    check('idle (0x1AC bit 15)', bool(nue.r(0x1AC) & 1 << 15), True)
    st, irq = nue.run([upd(0x004, 0), 0])
    check('an empty list ends (list end, no job), SPI 72',
          (bool(st & 1 << 8), irq), (True, True))


def test_nue2_budget(qt):
    """A job past the model's 256 MiB of pictures is not run: the list
    ends, nothing is written."""
    print('nvt-ai103: NUE2 over its memory budget')
    nue2 = Eng(qt, NUE2, 73, 0x03C, 0x040, 0x014)
    a_o = [BUF + 0x20000 + i * 0x1000 for i in range(3)]
    for a in a_o:
        qt.write(a, b'\xee' * 64)
    n = 8000                            # 8000x8000 in and out: 366 MiB
    regs = {
        0x004: 1 | 2 | 1 << 14, 0x008: BUF, 0x00C: BUF + 0x10000,
        0x018: a_o[0], 0x01C: a_o[1], 0x020: a_o[2],
        0x024: n, 0x028: n, 0x030: n, 0x034: n, 0x038: n,
        0x044: n | n << 16, 0x058: n | n << 16, 0x05C: 1 | 1 << 16,
    }
    st, irq = nue2.run(prog(regs) + [0])
    check('%dx%d -> %dx%d: list end, SPI 73' % (n, n, n, n),
          (bool(st & 1 << 8), irq), (True, True))
    check('nothing written', [qt.read(a, 64) for a in a_o],
          [b'\xee' * 64] * 3)


def test_cnn_ll_high(qemu):
    """NA51103's CNN takes a list's address bits 35:32 from SAILL (0x254):
    with 1 there the list at 4 GiB + LL runs, not the one at LL."""
    print('nvt-ai103: CNN list above 4 GiB (SAILL)')
    qt = QTest(qemu, 'nt98332', ['-m', '5G'])
    try:
        cnn = Eng(qt, CNN, 75, 0x008, 0x00C, 0x040)
        qt.write(LL, struct.pack('<Q', 7 << 61))            # broken
        qt.write((1 << 32) + LL, ll_bytes([upd(0x004, 0), 0]))
        for sai, want, name in ((0, 1 << 9, 'SAILL 0: the list at LL '
                                 '(broken)'),
                                (1, 1 << 8, 'SAILL 1: the list at 4 GiB + '
                                 'LL (list end)')):
            cnn.w(cnn.ints, 0xFFFFFFFF)
            cnn.w(cnn.inte, 1 << 8 | 1 << 9)
            cnn.w(0x254, sai)
            cnn.w(cnn.ll, LL)
            cnn.w(0x000, 1 << 28)
            for _ in range(100):
                qt.cmd('clock_step 1000000')
                if cnn.r(cnn.ints) & (1 << 8 | 1 << 9):
                    break
            check(name, cnn.r(cnn.ints) & (1 << 8 | 1 << 9), want)
            cnn.w(cnn.ints, 0xFFFFFFFF)
            cnn.w(0x000, 0)
    finally:
        qt.close()


def test_cnn_fcd_high(qemu):
    """The FCD weight table's address bits 35:32 are SAI5's (0x248)."""
    print('nvt-ai103: CNN FCD weight table above 4 GiB')
    qt = QTest(qemu, 'nt98332', ['-m', '5G'])
    try:
        cnn = Eng(qt, CNN, 75, 0x008, 0x00C, 0x040)
        a_in, a_w, a_t, a_b, a_o = (BUF + 0x1000 * i for i in range(5))
        qt.write(a_in, b'\x01')
        qt.write(a_w, b'\x40')                       # codes 0, 1
        qt.write(a_t, struct.pack('<2H', 7, 7))
        qt.write((1 << 32) + a_t, struct.pack('<2H', 5, -3 & 0xFFF))
        qt.write(a_b, bytes(4))
        regs = {
            0x004: 1 << 12 | 1 << 16, 0x010: a_in, 0x030: a_w, 0x034: a_t,
            0x038: a_b, 0x044: a_o, 0x05C: 1 | 1 << 12, 0x060: 1 | 1 << 12,
            0x064: 1 << 4 | 1 << 6 | 1 << 8 | 1 << 9, 0x068: 4 | 2 << 8,
            0x0AC: 1 << 12, 0x0B0: 1 << 12, 0x0B4: 1 << 12,
            0x0D4: 2, 0x0D8: 1 << 31, 0x134: 1 << 16, 0x248: 1,
        }
        cnn.run(prog(regs) + [0])
        check('two weights from the table at 4 GiB + 0x034',
              list(struct.unpack('<2h', qt.read(a_o, 4))), [5, -3])
    finally:
        qt.close()


def main():
    ap = argparse.ArgumentParser()
    here = os.path.dirname(os.path.abspath(__file__))
    ap.add_argument('--qemu', default=os.path.join(
        here, '../../qemu-src/build/qemu-system-aarch64'))
    args = ap.parse_args()
    for machine in ('nt98331', 'nt98332'):
        print('== %s' % machine)
        qt = QTest(args.qemu, machine)
        try:
            test_cnn(qt)
            test_nue2(qt)
            test_nue(qt)
            test_nue2_budget(qt)
        finally:
            qt.close()
    test_cnn_ll_high(args.qemu)
    test_cnn_fcd_high(args.qemu)
    print('%s' % ('FAILED: %d' % failures if failures else 'all passed'))
    sys.exit(1 if failures else 0)


if __name__ == '__main__':
    main()
