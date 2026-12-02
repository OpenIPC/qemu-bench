#!/usr/bin/env python3
"""The V4 AIAO (hisi-aiao) at 0x100e0000: capture and playback rings, as
aio.ko programs them, with the values a lab GK7201V200 reads under majestic
(8 kHz mono: NCO 0x95218, dividers 0xC119, a 1024-byte capture ring, 320
bytes and 20 ms a transfer; playback 2560 bytes, 640 a transfer, 40 ms).

The Hi3536DV100's (0x13040000, NCOs over 786.432 MHz), as vigil uses it:
HDMI sound on AO device 1 (playback channel 1) at 48 kHz stereo, drained
at its rate into an out-wav file that holds exactly what was played; talk
on AI device 0 (capture channel 0) at 16 kHz mono from an in-wav file;
and the TLV320AIC31 on I2C 0 (codec=tlv320aic31) as its driver probes
it, and no answer at 0x18 without it.

No guest: QEMU runs under qtest and this script writes the registers.

    python3 qemu/tests/test-hisi-aiao.py [--qemu PATH] [--out DIR]

--out keeps the hi3536dv100 WAV files (hdmi-out.wav, talk-in.wav).
"""
import argparse, math, os, shutil, struct, subprocess, sys, tempfile, wave

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(__file__))
from importlib import import_module
jt = import_module('test-xm-h1-jpeg')

AIAO = 0x100e0000
INT_ENA, INT_STA = 0x0000, 0x0004
RX, TX = 0x1000, 0x2000
RX_CRG, TX_CRG = 0x0100, 0x0140
ATTR, CTRL, ADDR, SIZE, WPTR, RPTR, TRANS = 0x00, 0x04, 0x80, 0x84, 0x88, 0x8c, 0x94
MASK, RAW, STA, CLR = 0xa0, 0xa4, 0xa8, 0xac
START, STOPPED = 1 << 28, 1 << 29
MONO16 = 0xe4800004             # what aio.ko writes for 16-bit mono
RXBUF, TXBUF = 0x43000000, 0x43010000
# rate: (NCO, dividers, capture ring, capture transfer), from the board
RATES = {8000: (0x95218, 0xC119, 0x400, 0x140),
         16000: (0x95218, 0xC117, 0x780, 0x280),
         48000: (0xDFB24, 0xC115, 0xB80, 0x3C0)}


A36 = 0x13040000                # Hi3536DV100 AIAO
I2C36 = 0x120c0000              # its I2C 0
TLV = 0x18                      # the TLV320AIC31 (0x30 in 8-bit form)
RX36, TX36 = 0x83000000, 0x83100000     # buffers in its DRAM (0x80000000)


def i2c_run(q, cmds, tx=(), data1=TLV << 1):
    """one i2c-hibvt program; the raw interrupt status after it"""
    q.writel(I2C36 + 0x000, 1)                  # GLB: enable
    q.writel(I2C36 + 0x010, data1)              # DATA1
    for b in tx:
        q.writel(I2C36 + 0x020, b)              # TX FIFO
    for i, c in enumerate(list(cmds) + [0x00]):
        q.writel(I2C36 + 0x030 + 4 * i, c)
    q.writel(I2C36 + 0x0E0, 0xFFFFFFFF)         # clear status
    q.writel(I2C36 + 0x0D0, 1)                  # CTRL1: start
    return q.readl(I2C36 + 0x0E0)


def tlv_write(q, reg, val):
    """START, 0x30, reg, val, STOP: the driver's hi_i2c_write"""
    return i2c_run(q, (0x01, 0x05, 0x13, 0x09, 0x13, 0x09, 0x13, 0x1F),
                   (reg, val))


def tlv_read(q, reg):
    """the register address, then a one-byte read: hi_i2c_read"""
    i2c_run(q, (0x01, 0x05, 0x13, 0x09, 0x13, 0x1F), (reg,))
    i2c_run(q, (0x01, 0x05, 0x13, 0x12, 0x17, 0x1F), (), TLV << 1 | 1)
    return q.readl(I2C36 + 0x024) & 0xff


def test_hi3536dv100(a, check):
    out = a.out or tempfile.mkdtemp()
    os.makedirs(out, exist_ok=True)
    hdmi_wav = os.path.join(out, 'hdmi-out.wav')
    talk_wav = os.path.join(out, 'talk-in.wav')
    # the talk input: 8 kHz mono, a ramp of 3s, one second
    with wave.open(talk_wav, 'wb') as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(8000)
        w.writeframes(struct.pack('<8000h', *[(3 * k) % 30000
                                               for k in range(8000)]))
    mach = 'hi3536dv100'
    q = jt.QTest(a.qemu, mach + ',codec=tlv320aic31',
                 ('-global', 'hisi-aiao.out-wav=' + hdmi_wav,
                  '-global', 'hisi-aiao.in-wav=' + talk_wav))
    r = lambda off: q.readl(A36 + off)
    w = lambda off, v: q.writel(A36 + off, v)
    step = lambda ms: q.cmd('clock_step %d' % int(ms * 1e6))
    try:
        # HDMI sound: AO device 1, playback channel 1, 48 kHz stereo 16-bit
        # (MCLK 12.288 MHz: NCO 0x200000; the bit clock MCLK / 8, 32 of
        # them a frame: dividers 0x15).  vigil: 1024 samples a frame, 8
        # frames: 32 KiB, 4 KiB a transfer
        T1, C1 = TX + 0x100, TX_CRG + 8
        size, trans = 0x8000, 0x1000
        pcm = [((7 * i) % 30000, -((7 * i) % 30000)) for i in range(8192)]
        q.write(TX36, b''.join(struct.pack('<hh', *f) for f in pcm))
        w(C1, 0x200000)
        w(C1 + 4, 0x15)
        w(T1 + ATTR, 0x14)                      # 16-bit, 2 channels
        w(T1 + ADDR, TX36)
        w(T1 + SIZE, size)
        w(T1 + TRANS, trans)
        w(T1 + RPTR, 0)
        w(T1 + WPTR, size - 4)                  # the ring full
        w(T1 + MASK, 0x3)
        w(INT_ENA, 1 << 17)
        w(T1 + CTRL, START)
        step(20)
        check(r(T1 + RPTR) == 0, '%s: AO 1 takes nothing before 21.3 ms'
              % mach)
        step(2)
        check(r(T1 + RPTR) == trans and r(T1 + STA) & 1 and
              r(INT_STA) == 1 << 17, '%s: 4 KiB leave at 21.3 ms, with '
              'the transfer interrupt (rptr 0x%x, top 0x%x)'
              % (mach, r(T1 + RPTR), r(INT_STA)))
        w(T1 + CLR, 3)
        # the rest of the ring, as nobody refills it: 8 transfers in all,
        # the last one short, and then it says it ran empty
        step(150)
        check(r(T1 + RPTR) == size - 4 and r(T1 + RAW) & 2,
              '%s: a full ring (170 ms) drains in 171 ms and runs empty '
              '(rptr 0x%x raw 0x%x)' % (mach, r(T1 + RPTR), r(T1 + RAW)))
        # kept full, as AO's thread does: 192000 bytes a second
        moved, rp = 0, r(T1 + RPTR)
        for _ in range(100):
            w(T1 + WPTR, (rp - 4) % size)
            step(10)
            nrp = r(T1 + RPTR)
            moved += (nrp - rp) % size
            rp = nrp
        check(abs(moved - 192000) <= trans, '%s: AO 1 drains %d bytes a '
              'second at 48 kHz stereo (want 192000)' % (mach, moved))
        w(T1 + CTRL, 0)
        with wave.open(hdmi_wav) as wf:
            hdr = (wf.getframerate(), wf.getnchannels(), wf.getsampwidth())
            frames = wf.getnframes()
            got = struct.unpack('<%dh' % (2 * min(frames, 8191)),
                                wf.readframes(8191))
        check(hdr == (48000, 2, 2), '%s: out-wav is 48000 Hz stereo '
              '16-bit (%s)' % (mach, hdr))
        want = [v for f in pcm[:8191] for v in f]
        check(frames >= 8191 + 48000 - 1024 and list(got) == want,
              '%s: out-wav holds what AO played, sample for sample '
              '(%d frames)' % (mach, frames))

        # Talk: AI device 0, capture channel 0, 16 kHz mono (MCLK 8.192
        # MHz: NCO 0x155555; the bit clock MCLK / 16, 32 a frame: 0x17),
        # from in-wav
        size, trans = 0x2800, 0x280
        w(RX_CRG, 0x155555)
        w(RX_CRG + 4, 0x17)
        w(RX + ATTR, 0x04)                      # 16-bit, 1 channel
        w(RX + ADDR, RX36)
        w(RX + SIZE, size)
        w(RX + TRANS, trans)
        w(RX + WPTR, 0)
        w(RX + RPTR, 0)
        w(RX + MASK, 0x3)
        w(INT_ENA, 1)
        w(RX + CTRL, START)
        step(21)
        got = struct.unpack('<320h', q.read(RX36, trans))
        want = [(3 * (f // 2)) % 30000 for f in range(320)]
        check(r(RX + WPTR) == trans and list(got) == want,
              '%s: AI 0 brings in-wav (8 kHz) in at 16 kHz, 320 samples '
              'at 20 ms' % mach)
        n, rp = 0, trans
        w(RX + RPTR, rp)
        for _ in range(100):
            step(10)
            wp = r(RX + WPTR)
            n += (wp - rp) % size // trans
            rp = wp
            w(RX + RPTR, rp)
        check(abs(n - 50) <= 1, '%s: AI 0 gives %d transfers a second '
              '(want 50)' % (mach, n))
        w(RX + CTRL, 0)

        # The codec, as tlv_320aic31.ko probes it at load
        check(tlv_read(q, 2) == 0x00, '%s: TLV320AIC31 register 2 reads '
              'its reset value' % mach)
        st = tlv_write(q, 2, 0xaa)
        check(not st & 0x801 and tlv_read(q, 2) == 0xaa,
              '%s: it ACKs at 0x18 and 0xaa written to register 2 reads '
              'back (status 0x%x)' % (mach, st))
        tlv_write(q, 43, 0x00)                  # left DAC volume 0 dB
        tlv_write(q, 37, 0xc0)                  # DACs on
        tlv_write(q, 51, 0x9f)                  # HPLOUT up
        check((tlv_read(q, 43), tlv_read(q, 94)) == (0x00, 0xc4),
              '%s: a volume reads back, register 94 the DACs and HPLOUT '
              'powered' % mach)
        tlv_write(q, 0, 1)
        tlv_write(q, 2, 0x55)
        tlv_write(q, 0, 0)
        check(tlv_read(q, 2) == 0xaa, '%s: page 1 is apart from page 0'
              % mach)
        tlv_write(q, 1, 0x80)                   # soft reset
        check([tlv_read(q, n) for n in (1, 2, 3, 15, 43, 51, 102)] ==
              [0, 0, 0x10, 0x80, 0x80, 0x06, 0x02],
              '%s: the soft reset brings back the datasheet values' % mach)
    finally:
        q.close()

    q = jt.QTest(a.qemu, mach)
    try:
        st = tlv_write(q, 2, 0xaa)
        check(st & 0x801, '%s: no codec without codec=: nothing ACKs '
              '0x18 (status 0x%x)' % (mach, st))
    finally:
        q.close()
    if not a.out:
        shutil.rmtree(out, ignore_errors=True)


def hdmi_play(q, pcm, secs):
    """AO device 1 at 48 kHz stereo, a 32 KiB ring of pcm (8192 frames)
    kept full for secs: the frames played, in order, are pcm repeated"""
    r = lambda off: q.readl(A36 + off)
    w = lambda off, v: q.writel(A36 + off, v)
    T1, C1, size = TX + 0x100, TX_CRG + 8, 0x8000
    q.write(TX36, b''.join(struct.pack('<hh', *f) for f in pcm))
    w(C1, 0x200000)
    w(C1 + 4, 0x15)
    w(T1 + ATTR, 0x14)
    w(T1 + ADDR, TX36)
    w(T1 + SIZE, size)
    w(T1 + TRANS, 0x1000)
    w(T1 + RPTR, 0)
    w(T1 + WPTR, size - 4)
    w(T1 + CTRL, START)
    rp = 0
    for _ in range(int(secs * 100)):
        w(T1 + WPTR, (rp - 4) % size)
        q.cmd('clock_step %d' % 10000000)
        rp = r(T1 + RPTR)
    w(T1 + CTRL, 0)


def test_wav_files(a, check):
    """out-wav and in-wav at their edges"""
    tmp = tempfile.mkdtemp()
    mach = 'hi3536dv100'
    pcm = [((7 * i) % 30000, -((7 * i) % 30000)) for i in range(8192)]
    try:
        # A long recording: the file holds what a WAV can (here a limit
        # of 40000 bytes stands in for the 4 GiB one), whole, and stops
        # there rather than wrap its sizes over its start
        path = os.path.join(tmp, 'long.wav')
        q = jt.QTest(a.qemu, mach, ('-global', 'hisi-aiao.out-wav=' + path,
                                    '-global', 'hisi-aiao.out-wav-max=40000'))
        try:
            hdmi_play(q, pcm, 1)
        finally:
            q.close()
        raw = open(path, 'rb').read()
        with wave.open(path) as wf:
            n = wf.getnframes()
            got = struct.unpack('<%dh' % (2 * n), wf.readframes(n))
        want = [v for i in range(10000) for v in pcm[i % 8192]]
        check(len(raw) == 44 + 40000 and struct.unpack('<I', raw[4:8])[0]
              == 36 + 40000 and n == 10000 and list(got) == want,
              '%s: a recording longer than out-wav-max stops at it, the '
              'file whole and its start kept (%d bytes, %d frames)'
              % (mach, len(raw), n))

        # An idle run: QEMU stops before anything plays, and the file is
        # an empty WAV that readers take, not one with a rate of 0
        path = os.path.join(tmp, 'idle.wav')
        q = jt.QTest(a.qemu, mach, ('-global', 'hisi-aiao.out-wav=' + path))
        try:
            q.cmd('clock_step %d' % 100000000)
        finally:
            q.close()
        with wave.open(path) as wf:
            got = (wf.getframerate(), wf.getnchannels(), wf.getsampwidth(),
                   wf.getnframes())
        raw = open(path, 'rb').read()
        rate, brate, align = struct.unpack('<IIH', raw[24:34])
        check(got == (8000, 1, 2, 0) and len(raw) == 44 and
              brate == rate * align,
              '%s: out-wav with nothing played is an empty 8 kHz mono WAV '
              '(%s, byte rate %d)' % (mach, got, brate))

        # A malformed in-wav: a chunk that says it is 0xfffffff8 or
        # 0xfffffff7 bytes long, ahead of good fmt and data chunks, is
        # refused at start; it is not read for ever
        fmt = struct.pack('<4sIHHIIHH', b'fmt ', 16, 1, 1, 8000, 16000, 2, 16)
        data = b'data' + struct.pack('<I', 8) + bytes(8)
        for sz in (0xfffffff8, 0xfffffff7):
            path = os.path.join(tmp, 'bad.wav')
            body = b'WAVE' + b'LIST' + struct.pack('<I', sz) + fmt + data
            open(path, 'wb').write(b'RIFF' + struct.pack('<I', len(body)) +
                                   body)
            try:
                r = subprocess.run([a.qemu, '-M', mach, '-m', '64M',
                                    '-display', 'none', '-nodefaults',
                                    '-kernel', '/dev/null', '-global',
                                    'hisi-aiao.in-wav=' + path],
                                   stdin=subprocess.DEVNULL,
                                   capture_output=True, text=True,
                                   timeout=20)
                got = r.stderr.strip().splitlines()[-1:]
            except subprocess.TimeoutExpired:
                got = ['hung']
            check(got and 'runs past the end of the file' in got[0],
                  '%s: an in-wav chunk of 0x%x bytes is refused at start '
                  '(%s)' % (mach, sz, got[0] if got else ''))
        # ... and a good one with an odd-sized chunk before it still loads
        path = os.path.join(tmp, 'odd.wav')
        body = b'WAVE' + b'junk' + struct.pack('<I', 3) + b'abc' + b'\0' + \
            fmt + data
        open(path, 'wb').write(b'RIFF' + struct.pack('<I', len(body)) + body)
        r = subprocess.run([a.qemu, '-M', mach, '-m', '64M', '-display',
                            'none', '-nodefaults', '-kernel', '/dev/null',
                            '-global', 'hisi-aiao.in-wav=' + path],
                           stdin=subprocess.DEVNULL, capture_output=True,
                           text=True, timeout=20)
        check('could not load kernel' in r.stderr, '%s: an in-wav with a '
              'padded odd-sized chunk before its fmt loads' % mach)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--qemu', default=os.path.join(os.path.dirname(__file__),
                    '..', '..', 'qemu-src', 'build', 'qemu-system-arm'))
    ap.add_argument('--out', help='keep the hi3536dv100 WAV files here')
    a = ap.parse_args()
    fails = 0

    def check(ok, what):
        nonlocal fails
        print(('ok   ' if ok else 'FAIL ') + what)
        fails += not ok

    test_hi3536dv100(a, check)
    test_wav_files(a, check)

    for mach in ('hi3516ev200', 'gk7201v200', 'gk7201v300'):
        q = jt.QTest(a.qemu, mach)
        r = lambda off: q.readl(AIAO + off)
        w = lambda off, v: q.writel(AIAO + off, v)
        step = lambda ms: q.cmd('clock_step %d' % int(ms * 1e6))
        try:
            check(r(RX + CTRL) & STOPPED and r(TX + CTRL) & STOPPED,
                  '%s: both directions read stopped at reset' % mach)
            # Pointers and statuses read before anything started (no rate)
            vals = [r(o) for o in (RX + WPTR, RX + RPTR, RX + STA, RX + RAW,
                                   TX + WPTR, TX + RPTR, TX + STA, INT_STA)]
            check(vals == [0] * 8,
                  '%s: pointers and statuses read 0 before a start' % mach)

            def capture(rate):
                nco, div, size, trans = RATES[rate]
                w(RX + CTRL, 0)
                w(RX_CRG, nco)
                w(RX_CRG + 4, div)
                w(RX + ATTR, MONO16)
                w(RX + ADDR, RXBUF)
                w(RX + SIZE, size)
                w(RX + TRANS, trans)
                w(RX + WPTR, 0)
                w(RX + RPTR, 0)
                w(RX + CLR, 0x3f)
                w(RX + MASK, 0xb)
                w(INT_ENA, 1)
                w(RX + CTRL, START)
                return size, trans

            # 8 kHz: one transfer each 20 ms, a 1 kHz sine in it
            _, trans = capture(8000)
            check(not r(RX + CTRL) & STOPPED, '%s: capture runs' % mach)
            step(19)
            check(r(RX + WPTR) == 0 and not r(INT_STA),
                  '%s: nothing before 20 ms' % mach)
            step(2)
            check(r(RX + WPTR) == trans and r(RX + STA) == 1 and
                  r(INT_STA) == 1,
                  '%s: 320 bytes and a transfer interrupt at 20 ms '
                  '(wptr 0x%x, status 0x%x, top 0x%x)'
                  % (mach, r(RX + WPTR), r(RX + STA), r(INT_STA)))
            pcm = struct.unpack('<160h', q.read(RXBUF, trans))
            want = [round(16000 * math.sin(2 * math.pi * 1000 * n / 8000))
                    for n in range(160)]
            check(all(abs(x - y) <= 1 for x, y in zip(pcm, want)),
                  '%s: the transfer is a 1 kHz sine at 8 kHz' % mach)
            w(RX + CLR, 1)
            check(r(RX + STA) == 0 and r(INT_STA) == 0,
                  '%s: writing 1 clears it' % mach)

            # Nobody reads: three transfers fit in 1024 bytes, the fourth
            # waits, and a second later the ring says it was full.
            step(40)
            check(r(RX + WPTR) == 3 * trans, '%s: three transfers in the '
                  'ring at 60 ms (wptr 0x%x)' % (mach, r(RX + WPTR)))
            step(40)
            check(r(RX + WPTR) == 3 * trans and not r(RX + RAW) & 2,
                  '%s: the fourth waits for room' % mach)
            # The driver takes two: what was due follows at once.
            w(RX + RPTR, 2 * trans)
            check(r(RX + WPTR) == (5 * trans) % 0x400,
                  '%s: moving the read pointer lets the backlog in '
                  '(wptr 0x%x)' % (mach, r(RX + WPTR)))
            step(1100)
            check(r(RX + RAW) & 2, '%s: a second unread raises full' % mach)

            # The rate comes from the clock words, as the board programs them
            for rate in (16000, 48000):
                # read as the driver does, every 10 ms, for a second
                size, trans = capture(rate)
                per_s = rate * 2 // trans
                got = 0
                for _ in range(100):
                    step(10)
                    wp = r(RX + WPTR)
                    got += (wp - r(RX + RPTR)) % size // trans
                    w(RX + RPTR, wp)
                check(abs(got - per_s) <= 1, '%s: %d Hz gives %d transfers '
                      'in a second (want %d)' % (mach, rate, got, per_s))
            w(RX + CTRL, 0)
            check(r(RX + CTRL) & STOPPED, '%s: capture stops' % mach)
            w(RX + CLR, 0x3f)

            # Transfers that are not whole frames move nothing, and do not
            # spin: zero bytes, then three bytes of 16-bit mono
            for bad in (0, 3):
                capture(8000)
                w(RX + CTRL, 0)
                w(RX + TRANS, bad)
                w(RX + CTRL, START)
                step(100)
                check(r(RX + WPTR) == 0 and not r(RX + RAW),
                      '%s: a %d-byte transfer moves nothing' % (mach, bad))
                w(RX + CTRL, 0)

            def count(size, trans, secs):
                got = 0
                for _ in range(int(secs * 100)):
                    step(10)
                    wp = r(RX + WPTR)
                    got += (wp - r(RX + RPTR)) % size // trans
                    w(RX + RPTR, wp)
                return got

            # 16 kHz's dividers written while 8 kHz runs: twice the transfers
            size, trans = capture(8000)
            first = count(size, trans, 1)
            w(RX_CRG + 4, RATES[16000][1])
            second = count(size, trans, 1)
            check(abs(first - 50) <= 1 and abs(second - 100) <= 1,
                  '%s: a live clock change takes effect (%d then %d '
                  'transfers a second)' % (mach, first, second))
            w(RX + CTRL, 0)

            # 11025 Hz: MCLK 1024 x 11025 is NCO 841814; 220 samples a
            # transfer is 50.1 a second, 501 in ten (11000 Hz would be 500)
            w(RX_CRG, 841814)
            w(RX_CRG + 4, 0xC119)
            w(RX + TRANS, 440)
            w(RX + WPTR, 0)
            w(RX + RPTR, 0)
            w(RX + CTRL, START)
            got = count(0x400, 440, 10)
            check(got == 501, '%s: 11025 Hz keeps its rate (%d transfers in '
                  '10 s, want 501)' % (mach, got))
            w(RX + CTRL, 0)
            w(RX + CLR, 0x3f)

            # A playback ring aimed at the device's own registers: the DMA
            # reads them, and that must not start another transfer
            w(TX_CRG, RATES[8000][0])
            w(TX_CRG + 4, RATES[8000][1])
            w(TX + ATTR, 0xe4000044)
            w(TX + ADDR, AIAO + TX)
            w(TX + SIZE, 0x100)
            w(TX + TRANS, 0x40)
            w(TX + RPTR, 0)
            w(TX + WPTR, 0x80)
            w(TX + CTRL, START)
            step(50)
            check(r(TX + CTRL) & START,
                  '%s: a ring over its own registers does not recurse' % mach)
            w(TX + CTRL, 0)
            w(TX + CLR, 0x1f)

            # Playback, 8 kHz: 640 bytes leave every 40 ms
            nco, div = RATES[8000][:2]
            ttrans = 0x280
            w(INT_ENA, 1 << 16)
            w(TX_CRG, nco)
            w(TX_CRG + 4, div)
            w(TX + ATTR, 0xe4000044)
            w(TX + ADDR, TXBUF)
            w(TX + SIZE, 0xA00)
            w(TX + TRANS, ttrans)
            w(TX + RPTR, 0)
            w(TX + WPTR, 0x500)
            w(TX + MASK, 0x1b)
            w(TX + CTRL, START)
            step(41)
            check(r(TX + RPTR) == ttrans and r(TX + STA) == 1 and
                  r(INT_STA) == 1 << 16,
                  '%s: playback takes 640 bytes at 40 ms (rptr 0x%x, '
                  'status 0x%x, top 0x%x)'
                  % (mach, r(TX + RPTR), r(TX + STA), r(INT_STA)))
            w(TX + CLR, 0x1f)
            step(80)
            check(r(TX + RPTR) == 0x500 and r(TX + RAW) & 2,
                  '%s: and runs empty when the driver stops writing '
                  '(rptr 0x%x raw 0x%x)' % (mach, r(TX + RPTR), r(TX + RAW)))
            w(TX + CTRL, 0)
            check(r(TX + CTRL) & STOPPED, '%s: playback stops' % mach)
        finally:
            q.close()

    print('%d failure(s)' % fails)
    sys.exit(1 if fails else 0)


if __name__ == '__main__':
    main()
