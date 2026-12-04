#!/usr/bin/env python3
"""Register-level checks of the hi3520v100 machine, no guest needed.

What the vendor U-Boot 2008.10 and the 2.6.24 kernel rely on
(qemu/hw/arm/hisilicon-hi3520v100.c):

  - the boot alias: the NOR at 0 and at 0x80000000; SC_CTRL bit 8 leaves
    0 to the ITCM, which then holds what is written to it;
  - the NOR: CFI query ("QRY", AMD command set), the AMD autoselect IDs,
    and a word programmed with the unlock sequence, written back to the
    image file;
  - hisi-sysctl: SC_CTRL's mode status as on the SP810 (U-Boot requests 7
    and waits for 4, "normal"), SYSSTAT's PLL lock and NOR boot strap,
    SCSYSID 0x35200100;
  - the PCI window reads 0, not SCSYSID (a PCI slave would see the host's);
  - IPCM at 0x20080000 as ipcmcom.ko drives it: the master (channel 0)
    claims mailbox 1, sends to the slave (channel 1), and the slave's VIC
    line 31 rises, not the master's; writing SOURCE back frees the mailbox
    and drops the line;
  - PrimeCell IDs of the VIC at 0x10080000 and the kernel's console UART
    at 0x200b0000; the kernel's SP804 at 0x20020000 counts down;
  - the two cores, with TCG: a master program stores its MIDR (arm1176),
    puts a slave program at 0xE1000000, writes 0xE1 to sysctl + 0x74 and
    sets + 0x50 bit 1 as U-Boot's slavestart does; the ARM926 runs from
    0xE1000000 and stores its own MIDR;
  - the video blocks, as the DVR firmware's drivers use them: a TDE quick
    fill queued through the shared FIFO page, completed to the queuing
    core (handle echoed, line 18); the VOU's vertical-timing interrupt
    and a graphics layer on the console; a VIU field start, then the
    field it took written as the channel's test card; the VEDU coding a
    picture and a P picture after it into a stream ring (and ffmpeg, when
    there is one, decoding them);
  - the PCI host's configuration DMA (the ATP8624 at slot 1, all-ones
    where nothing answers), its BAR in the memory window, and an IDENTIFY
    on the ATP8624 through its own PRD format;
  - the USB host's EHCI and OHCI; the Ethernet's PHY over MDIO and its
    RX address FIFO.

    python3 qemu/tests/test-hisi-hi3520v100.py [--qemu PATH]
"""
import argparse
import json
import os
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from qtest_harness import QTest  # noqa: E402

GPIO0 = 0x20150000      # PL061: SDA = pin 0, SCL = pin 1; the ALPU hangs here
GDIR = GPIO0 + 0x400


# A tiny bit-banged I2C master over the PL061, matching gpioi2c.ko: data
# is set while SCL is low and clocked on SCL high, START/STOP are an SDA
# edge while SCL is high, and each byte has a 9th (ACK) clock the chip
# ignores.  Used to drive the NeoWine ALPU model the way the firmware
# does, over MMIO only.
def _sda(q, v):
    q.writel(GPIO0 + (1 << 2), v & 1)


def _scl(q, v):
    q.writel(GPIO0 + (2 << 2), (v & 1) << 1)


def _alpu_start(q):
    q.writel(GDIR, q.readl(GDIR) | 3)   # SDA, SCL outputs
    q.writel(GPIO0 + (3 << 2), 3)       # both high
    _sda(q, 0)                          # SDA falls while SCL high = START
    _scl(q, 0)


def _alpu_stop(q):
    # gpioi2c.ko's i2c_stop_bit: a clock pulse, then SDA low, SCL high,
    # and SDA rising while SCL is high
    q.writel(GDIR, q.readl(GDIR) | 3)
    _scl(q, 1)
    _scl(q, 0)
    _sda(q, 0)
    _scl(q, 1)
    _sda(q, 1)


def _alpu_send(q, byte):
    q.writel(GDIR, q.readl(GDIR) | 1)   # SDA output
    for i in range(7, -1, -1):
        _scl(q, 0)
        _sda(q, (byte >> i) & 1)
        _scl(q, 1)
    _scl(q, 0)
    q.writel(GDIR, q.readl(GDIR) & ~1)  # release SDA for the ACK clock
    _scl(q, 1)
    _scl(q, 0)


def _alpu_recv(q):
    q.writel(GDIR, q.readl(GDIR) & ~1)  # SDA input
    v = 0
    for _ in range(8):
        _scl(q, 1)
        v = (v << 1) | (q.readl(GPIO0 + (1 << 2)) & 1)
        _scl(q, 0)
    _scl(q, 1)                          # ACK clock (ignored by the chip)
    _scl(q, 0)
    return v


def alpu_write(q, reg, payload):
    _alpu_start(q)
    _alpu_send(q, 0x7a)                 # 0x3d << 1 | write
    _alpu_send(q, reg)
    for b in payload:
        _alpu_send(q, b)
    _alpu_stop(q)


def alpu_read(q, reg, n):
    _alpu_start(q)
    _alpu_send(q, 0x7a)
    _alpu_send(q, reg)
    _alpu_start(q)                      # repeated START
    _alpu_send(q, 0x7b)                 # 0x3d << 1 | read
    out = [_alpu_recv(q) for _ in range(n)]
    _alpu_stop(q)
    return out

NOR, SYSCTL, VIC = 0x80000000, 0x20050000, 0x10080000
VIC_MASTER, IPCM = 0x10070000, 0x20080000
UART3, TIMER2, PCI = 0x200b0000, 0x20020000, 0xB0000000

fails = 0

# qemu/tests: the slavestart sequence, as assembled from
#     ldr r0, =0x20050000; mov r1, #0xe1; str r1, [r0, #0x74]
#     mov r2, #0xE1000000; adr r3, slave; ldmia r3, {r4-r8}; stmia r2, {r4-r8}
#     mrc p15, 0, r1, c0, c0, 0; mov r2, #0xE0000004; str r1, [r2]
#     mov r1, #2; str r1, [r0, #0x50]; b .
# slave:
#     ldr r0, [pc, #8]; mrc p15, 0, r1, c0, c0, 0; str r1, [r0]; b .
#     .word 0xE0000000
RELEASE = [
    0xE59F0040, 0xE3A010E1, 0xE5801074, 0xE3A024E1, 0xE28F301C, 0xE89301F0,
    0xE88201F0, 0xEE101F10, 0xE3A0224E, 0xE5821000, 0xE3A01002, 0xE5801050,
    0xEAFFFFFE, 0xE59F0008, 0xEE101F10, 0xE5801000, 0xEAFFFFFE, 0xE0000000,
    0x20050000,
]
MIDR_ARM1176, MIDR_ARM926 = 0x410FB767, 0x41069265


def check(cond, what):
    global fails
    print(('ok   ' if cond else 'FAIL ') + what)
    if not cond:
        fails += 1


def nvp_reg(q, addr, reg, val=None):
    """Write (val) or read one NVP1104 register over the bit-banged bus."""
    _alpu_start(q)
    _alpu_send(q, addr << 1)
    _alpu_send(q, reg)
    if val is not None:
        _alpu_send(q, val)
        _alpu_stop(q)
        return None
    _alpu_start(q)
    _alpu_send(q, (addr << 1) | 1)
    v = _alpu_recv(q)
    _alpu_stop(q)
    return v


def reset_test(qemu, img_path):
    """A system reset restores the boot alias and the decoders' registers."""
    tmp = tempfile.mkdtemp()
    qmp_path = os.path.join(tmp, 'qmp.sock')
    q = QTest(qemu, 'hi3520v100,flash-file=' + img_path,
              ('-qmp', 'unix:%s,server=on,wait=off' % qmp_path))
    try:
        nvp_reg(q, 0x38, 0x40, 0x5a)
        before = nvp_reg(q, 0x38, 0x40)
        q.writel(SYSCTL, q.readl(SYSCTL) | 0x100)     # drop the boot alias
        alias_off = q.readl(0) != q.readl(NOR)
        qmp = socket.socket(socket.AF_UNIX)
        qmp.connect(qmp_path)
        f = qmp.makefile('rw', buffering=1)
        f.readline()                                # greeting
        for c in ('qmp_capabilities', 'system_reset'):
            f.write(json.dumps({'execute': c}) + '\n')
            f.flush()
            while 'return' not in json.loads(f.readline()):
                pass
        qmp.close()
        q.cmd('clock_step 1000000')                 # let the reset run
        check(before == 0x5a and nvp_reg(q, 0x38, 0x40) == 0,
              'reset: NVP1104 registers back to 0 (0x%x before)' % before)
        check(alias_off and q.readl(0) == q.readl(NOR),
              'reset: the NOR boot alias is back at 0')
    finally:
        q.close()
        shutil.rmtree(tmp, ignore_errors=True)


def ram_size_test(qemu, img_path):
    """-m outside 32M..512M is refused instead of building a broken map."""
    for size, why in (('1G', 'over 512M'), ('32M', 'no master RAM')):
        r = subprocess.run(
            [qemu, '-M', 'hi3520v100,flash-file=' + img_path, '-m', size,
             '-display', 'none', '-nodefaults', '-S'],
            stdin=subprocess.DEVNULL, capture_output=True, text=True,
            timeout=30)
        check(r.returncode != 0 and '-m must' in r.stderr,
              '-m %s refused (%s)' % (size, why))


def release_test(qemu, img_path):
    """Both cores run: the master releases the slave as slavestart does."""
    img = bytearray(b'\xff' * (16 << 20))
    img[0:4 * len(RELEASE)] = struct.pack('<%dI' % len(RELEASE), *RELEASE)
    open(img_path, 'wb').write(img)
    p = subprocess.Popen(
        [qemu, '-M', 'hi3520v100,flash-file=' + img_path, '-display', 'none',
         '-nodefaults', '-serial', 'null', '-monitor', 'stdio'],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT, text=True)
    time.sleep(2)
    out, _ = p.communicate('xp /2wx 0xe0000000\ninfo cpus\nquit\n',
                           timeout=30)
    words = []
    for line in out.splitlines():
        if line.startswith('00000000e0000000:'):
            words = [int(w, 16) for w in line.split()[1:3]]
    check(words[1:] == [MIDR_ARM1176],
          'the master is an ARM1176 (%s)' % ' '.join(map(hex, words[1:])))
    check(words[:1] == [MIDR_ARM926],
          'the slave ARM926 ran from 0xE1000000 after the release (%s)'
          % ' '.join(map(hex, words[:1])))
    check('model=arm1176' in out and 'model=arm926' in out,
          'info cpus: an arm1176 and an arm926')


DDR0 = 0xC0000000      # 256 MiB, test buffers here
VIC_M = 0x10070000      # the master's VIC (raw status at + 8)
VIC_S = 0x10080000      # the slave's


def vic_raw(q, vic, line):
    return (q.readl(vic + 8) >> line) & 1


def tde_test(q):
    """A quick fill job from the master through the shared FIFO page."""
    TDE, node, dst = 0x20140000, DDR0 + 0x100000, DDR0 + 0x110000
    # node registers: INS (src1 quick fill), S1_FILL, TAR_ADDR, TAR_TYPE
    # (pitch 64, ARGB8888), TAR_XY, TS_SIZE (8 x 4); then the tail
    update = 1 << 0 | 1 << 4 | 1 << 10 | 1 << 11 | 1 << 12 | 1 << 13
    regs = [7, 0x11223344, dst, 7 << 16 | 64, 0, 4 << 16 | 8, 0, 0]
    q.write(node, struct.pack('<8I', *regs))
    q.write(dst, b'\0' * 256)
    q.writel(TDE + 0x2014, node)            # NADDR, master
    q.writel(TDE + 0x201c, update)
    q.writel(TDE + 0x2010, 0x401)           # handle 0x401, slot 0
    q.writel(TDE + 0x2018, 0x01000000)
    q.writel(TDE + 0x2008, 0)               # start
    q.cmd('clock_step 1000000')
    check(q.readl(TDE + 0x2030) == 1 and vic_raw(q, VIC_M, 18) and
          not q.readl(TDE + 0x2034),
          'TDE: one completion for the master, VIC0 line 18, none for '
          'the slave')
    check(q.readl(TDE + 0x2040) == 0x401 and q.readl(TDE + 0x2030) == 0 and
          not vic_raw(q, VIC_M, 18),
          'TDE: reading the completion takes it, the line drops')
    got = struct.unpack('<64I', q.read(dst, 256))
    check(all(v == 0x11223344 for i, v in enumerate(got)
              if i % 16 < 8 and i // 16 < 4) and got[8] == 0,
          'TDE: the 8x4 rectangle filled, nothing beside it')

    # A macroblock node, as the slave's DSU composes its mosaic: a chroma
    # plane (Cb/Cr pairs, INS mode 2) from S2, halved to the target with
    # the resize step; 8x2 pairs from 16x4
    src, tgt = DDR0 + 0x120000, DDR0 + 0x130000
    q.write(src, bytes(sum(([i, 100 + i] for i in range(16)), [])) * 4)
    q.write(tgt, b'\0' * 64)
    ins = 1 << 3 | 1 << 6 | 2 << 15 | 1 << 18    # S2, resize, chroma, MB
    update = (1 << 0 | 1 << 5 | 1 << 6 | 1 << 7 | 1 << 8 | 1 << 10 |
              1 << 11 | 1 << 12 | 1 << 13 | 1 << 19 | 1 << 20 | 1 << 21)
    regs = [ins, src, 27 << 16 | 32, 0, 4 << 16 | 16, tgt, 27 << 16 | 16, 0,
            2 << 16 | 8, 0x2000 << 16 | 0x2000, 0, 0, 0, 0]
    q.write(node, struct.pack('<14I', *regs))
    q.writel(TDE + 0x2014, node)
    q.writel(TDE + 0x201c, update)
    q.writel(TDE + 0x2010, 0x402)
    q.writel(TDE + 0x2008, 0)
    q.cmd('clock_step 1000000')
    q.readl(TDE + 0x2040)
    row = q.read(tgt, 16)
    check(list(row) == sum(([2 * i, 100 + 2 * i] for i in range(8)), []),
          'TDE: macroblock chroma plane halved, every other Cb/Cr pair (%s)'
          % row.hex())


def vou_test(q, qmp):
    """DHD's vertical-timing interrupt, and G0 on the console."""
    VOU, fb = 0x20130000, DDR0 + 0x200000
    check(q.readl(VOU + 0xc08) & 0xffff == 0x31f and
          q.readl(VOU + 0x00c) == 0x76756f76,
          'VOU: datasheet reset values (HD 800 wide, version)')
    q.writel(VOU + 0xc04, 0x3f)             # 64 lines
    q.writel(VOU + 0xc08, 0x3f)             # 64 pixels
    q.writel(VOU + 0xc00, 1 << 31 | 1 << 7)  # on, progressive
    q.writel(VOU + 0x008, 0x10)
    q.cmd('clock_step 20000000')
    check(q.readl(VOU + 0x004) & 0x10 and vic_raw(q, VIC_S, 19),
          'VOU: DHD vertical timing interrupt, VIC1 line 19')
    q.writel(VOU + 0x004, 0x10)
    check(not q.readl(VOU + 0x004) & 0x10 and not vic_raw(q, VIC_S, 19),
          'VOU: written 1 clears it')
    # G0: a 16x16 ARGB1555 square, opaque red, at (8, 8)
    q.write(fb, struct.pack('<H', 0x8000 | 0x1f << 10) * 256)
    q.writel(VOU + 0x408, fb)
    q.writel(VOU + 0x40c, 32)
    q.writel(VOU + 0x410, 0x80 | 1 << 8 | 1 << 12)   # opaque, pixel alpha
    q.writel(VOU + 0x414, 0xff << 24)
    q.writel(VOU + 0x418, 0xff << 24)
    q.writel(VOU + 0x41c, 15 << 16 | 15)
    q.writel(VOU + 0x428, 8 << 16 | 8)
    q.writel(VOU + 0x42c, 23 << 16 | 23)
    q.writel(VOU + 0xb0c, 3)                # Mixer1: G0
    q.writel(VOU + 0xb00, 0x108080)         # black background
    q.writel(VOU + 0x400, 1 << 31 | 0x49)
    path = os.path.join(q.dir, 'vou.ppm')
    qmp('screendump', filename=path)
    parts = open(path, 'rb').read().split(b'\n', 3)   # P6, w h, 255, data
    w, h = map(int, parts[1].split())
    px = parts[3]

    def pixel(x, y):
        return tuple(px[(y * w + x) * 3:(y * w + x) * 3 + 3])
    check((w, h) == (64, 64) and pixel(12, 12) == (0xf8, 0, 0) and
          pixel(4, 4) == (0, 0, 0),
          'VOU: console 64x64, G0 red at (12, 12), background black (%s, %s)'
          % (pixel(12, 12), pixel(4, 4)))


def viu_test(q):
    """Channel 0: a field start, then the field it took, written."""
    VIU, y, c = 0x10100000, DDR0 + 0x300000, DDR0 + 0x380000
    q.write(y, b'\0' * 704)
    q.writel(VIU + 0x00, 0x81)              # BT.656, 4-channel, port on
    q.writel(VIU + 0x04, 1 << 8 | 2 << 6 | 1 << 13)  # semi-planar, both
    q.writel(VIU + 0x14, 288 << 12 | 704)
    q.writel(VIU + 0x38, 0x5e)
    q.writel(VIU + 0x08, 1)                 # channel on
    q.cmd('clock_step 20000000')
    check(q.readl(VIU + 0x44) & 1 and q.readl(VIU + 0x3c) & 0x40 and
          vic_raw(q, VIC_S, 17),
          'VIU: field start on channel 0, VIC1 line 17')
    st = q.readl(VIU + 0x4c)
    q.writel(VIU + 0x3c, 0xff)
    q.writel(VIU + 0x24, (1408 >> 4) << 20 | (1408 >> 4) << 10)
    q.writel(VIU + 0x28, y)
    q.writel(VIU + 0x2c, c)
    q.writel(VIU + 0x0c, 1)                 # next field's registers
    q.cmd('clock_step 20000000')
    check(not q.readl(VIU + 0x0c) & 1 and (st >> 8) & 0xfff == 287,
          'VIU: REG_NEWER taken, 288 lines a field')
    q.cmd('clock_step 20000000')
    check(not q.readl(VIU + 0x40) & 1,
          'VIU: the next field waits for the driver to take this start')
    q.writel(VIU + 0x3c, 0xff)              # the driver takes it
    q.cmd('clock_step 2000000')
    row = q.read(y + 4 * 1408, 704)
    check(row[0] == 16 and row[120] == 162 and q.readl(VIU + 0x40) & 1,
          'VIU: the field stored: channel box black, yellow bar Y 162')


def bits(*fields):
    """MSB-first bit string from (value, width) and ('ue', v) / ('se', v)"""
    out = ''
    for f in fields:
        if f[0] == 'ue':
            v = f[1] + 1
            out += '0' * (v.bit_length() - 1) + format(v, 'b')
        elif f[0] == 'se':
            v = f[1]
            out += bits(('ue', 2 * v - 1 if v > 0 else -2 * v))
        else:
            out += format(f[0], '0%db' % f[1]) if f[1] else ''
    return out


def rbsp(b):
    b += '1'
    b += '0' * (-len(b) % 8)
    raw = bytes(int(b[i:i + 8], 2) for i in range(0, len(b), 8))
    out, z = bytearray(), 0
    for x in raw:
        if z >= 2 and x <= 3:
            out.append(3)
            z = 0
        out.append(x)
        z = z + 1 if x == 0 else 0
    return bytes(out)


def hdr_words(b):
    """A slice-header part as the driver packs it: full words MSB first,
    the last partial word right-aligned"""
    w = [int(b[i:i + 32], 2) for i in range(0, len(b) // 32 * 32, 32)]
    if len(b) % 32:
        w.append(int(b[len(b) // 32 * 32:], 2))
    return w + [0] * (4 - len(w))


def vedu_test(q):
    """VEDU0: an IDR then a P picture of a 32x32 source into a ring."""
    V = 0x100e0000
    ring, cells, src = DDR0 + 0x400000, DDR0 + 0x480000, DDR0 + 0x490000
    size = 0x10000
    sps = b'\0\0\0\x01\x67' + rbsp(bits(
        (66, 8), (0xe0, 8), (30, 8), ('ue', 0), ('ue', 0), ('ue', 0),
        ('ue', 0), ('ue', 1), (0, 1), ('ue', 1), ('ue', 1), (1, 1), (1, 1),
        (0, 1), (0, 1)))
    pps = b'\0\0\0\x01\x68' + rbsp(bits(
        ('ue', 0), ('ue', 0), (0, 1), (0, 1), ('ue', 0), ('ue', 0),
        ('ue', 0), (0, 1), (0, 2), ('se', 0), ('se', 0), ('se', 0), (1, 1),
        (0, 1), (0, 1)))
    wp = 0
    for nal in (sps, pps):                  # the driver's packets
        pad = -len(nal) % 64
        q.write(ring + wp, struct.pack('<2I4B5I', 64 + len(nal) + pad, pad,
                                       nal[4] & 31, 0, 0, 0, 7, 0, 0, 0, 0)
                + b'\0' * 32 + nal + b'\0' * pad)
        wp += 64 + len(nal) + pad
    q.writel(cells, 0)                      # read offset
    q.writel(cells + 4, wp)                 # write offset
    q.write(src, bytes(range(32)) * 32 + b'\x80' * 512)
    q.writel(V + 0x020, 1 | 1 << 16)        # 2 x 2 macroblocks
    q.writel(V + 0x030, src)
    q.writel(V + 0x034, src + 1024)
    q.writel(V + 0x050, 32 | 32 << 16)
    q.writel(V + 0x018, 7)                  # channel
    q.writel(V + 0x060, ring)
    q.writel(V + 0x064, cells)
    q.writel(V + 0x068, cells + 4)
    q.writel(V + 0x06c, size)
    q.writel(V + 0x080, 26)
    q.writel(V + 0x004, 0x1f)
    q.writel(V + 0x010, 2)                  # main stream, H.264
    pics = [
        # IDR: slice_type 7, pps 0, frame_num 0, idr_pic_id 0, poc 0;
        # dec_ref_pic_marking 00
        (1 << 18 | 3 << 19 | 1 << 21,
         bits(('ue', 7), ('ue', 0), (0, 4), ('ue', 0), (0, 4)), '', '00', 2),
        # P: slice_type 5, frame_num 1, poc 2, no override; no reordering;
        # sliding window
        (3 << 19 | 1 << 21,
         bits(('ue', 5), ('ue', 0), (1, 4), (2, 4), (0, 1)), '0', '0', 0),
    ]
    for slice_reg, p1, p2, p3, idr in pics:
        q.writel(V + 0x014, slice_reg)
        for i, w in enumerate(hdr_words(p1)):
            q.writel(V + 0x0a0 + 4 * i, w)
        q.writel(V + 0x0b0, int(p2, 2) if p2 else 0)
        q.writel(V + 0x0b8, int(p3, 2))
        q.writel(V + 0x0c0, 1 | idr | (len(p1) - 1) << 8 |
                 max(len(p2) - 1, 0) << 16 | (len(p3) - 1) << 22)
        q.writel(V + 0x01c, 1)
        q.cmd('clock_step 2000000')
        st = q.readl(V + 0x000)
        q.writel(V + 0x00c, 0xffffffff)
    nwp = q.readl(cells + 4)
    check(st == 1 and nwp > wp and q.readl(V + 0xad0) > 0,
          'VEDU: two pictures done, the write offset past them (%#x)' % nwp)
    stream, off = b'', 0
    types = []
    while off < nwp:
        ln, pad, t = struct.unpack('<3I', q.read(ring + off, 12))
        stream += q.read(ring + off + 64, ln - 64 - pad)
        types.append(t & 0xff)
        off += ln
    check(types == [7, 8, 5, 1],
          'VEDU: SPS, PPS, IDR, P packets (%s)' % types)
    ffmpeg = shutil.which('ffmpeg')
    if not ffmpeg:
        print('skip ffmpeg: not installed')
        return
    path = os.path.join(q.dir, 'v.h264')
    open(path, 'wb').write(stream)
    r = subprocess.run([ffmpeg, '-v', 'error', '-i', path, '-f', 'rawvideo',
                        '-pix_fmt', 'yuv420p', '-'], capture_output=True)
    frames = [r.stdout[i:i + 1024] for i in range(0, len(r.stdout), 1536)]
    check(len(frames) == 2 and not r.stderr and
          all(abs(sum(f[:32]) / 32 - 15.5) < 4 and f[31] > f[0] + 8
              for f in frames),
          'VEDU: ffmpeg decodes both pictures, the ramp kept (%d, %s)' %
          (len(frames), r.stderr[:60]))


PCIR = 0xB0000000


def pci_cfg(q, slot, reg, val=None, buf=DDR0 + 0x500000):
    addr = 1 << (16 + slot) | reg
    if val is None:
        q.writel(PCIR + 0x20, addr)
        q.writel(PCIR + 0x24, buf)
        q.writel(PCIR + 0x28, 0x4a1)
        return q.readl(buf)
    q.writel(buf, val)
    q.writel(PCIR + 0x00, addr)
    q.writel(PCIR + 0x04, buf)
    q.writel(PCIR + 0x08, 0x4b1)
    return None


def sata_test(q):
    """The ATP8624 at slot 1: configuration, BAR5, IDENTIFY on port 0."""
    check(pci_cfg(q, 1, 0) == 0x00141191 and not q.readl(PCIR + 0x28) & 1,
          'PCI: configuration read of slot 1, Acard ATP8624 (1191:0014)')
    check(pci_cfg(q, 2, 0) == 0xffffffff and q.readl(PCIR + 0x44) & 0x200,
          'PCI: slot 2 reads all-ones, the read DMA reports the abort')
    abar = 0xB0100000
    pci_cfg(q, 1, 0x24, abar)               # BAR5
    pci_cfg(q, 1, 0x04, 0x6)                # memory, bus master
    check(q.readl(abar + 0x0c) == 0xf and not q.readl(abar) & 1 << 30,
          'ATP8624: four ports, no NCQ')
    clb, fb, tbl, buf = (DDR0 + 0x600000, DDR0 + 0x601000,
                         DDR0 + 0x602000, DDR0 + 0x603000)
    P = abar + 0x100
    q.write(clb, struct.pack('<4I', 5, 0, tbl, 0) + b'\0' * 16)  # PRDTL 0
    q.write(tbl, bytes([0x27, 0x80, 0xec, 0]) + b'\0' * 0x7c)       # IDENTIFY
    # the Acard PRD: the exact byte count, bit 31 ends the table
    q.write(tbl + 0x80, struct.pack('<4I', buf, 0, 0, 512 | 1 << 31))
    q.write(buf, b'\0' * 512)
    q.writel(P + 0x00, clb)
    q.writel(P + 0x08, fb)
    q.writel(abar + 0x04, 1 << 31)          # AHCI enable
    q.writel(P + 0x18, 1 << 4 | 1)          # FRE, ST
    q.writel(P + 0x38, 1)                   # issue slot 0
    q.cmd('clock_step 10000000')
    ident = q.read(buf, 512)
    model = bytes(ident[54 + i ^ 1] for i in range(40)).decode().strip()
    check(q.readl(P + 0x38) == 0 and model.startswith('QEMU HARDDISK'),
          'ATP8624: IDENTIFY through the Acard PRD format ("%s")' % model)


def usb_test(q):
    """The USB host: EHCI (its OHCI companion) and the OHCI."""
    check(q.readl(0x100a0000) & 0xff == 0x10,
          'USB: OHCI at 0x100a0000 (HcRevision 1.0)')
    check(q.readl(0x100b0000) & 0xff and
          (q.readl(0x100b0000) >> 16) == 0x100,
          'USB: EHCI at 0x100b0000 (HCIVERSION 1.00)')


def gmac_test(q):
    """The PHY at MDIO address 1 (100 Mb/s, no gigabit), the RX FIFO."""
    G = 0x10090000

    def mdio(addr, reg):
        q.writel(G + 0x3c0, 1 << 20 | 1 << 17 | addr << 8 | reg)
        return q.readl(G + 0x3c4) >> 16
    check(not q.readl(G + 0x3c0) & 1 << 20 and mdio(1, 2) == 0x0044 and
          mdio(2, 2) == 0xffff,
          'GMAC: MDIO done at once, PHY at 1, nothing at 2')
    check(mdio(1, 1) & 0x0004 and not mdio(1, 1) & 0x0100,
          'GMAC: PHY link up, no extended (gigabit) status')
    q.writel(G + 0x26c, 0x1f0)
    for i in range(3):
        q.writel(G + 0x480, DDR0 + 0x700000 + i * 0x800)
    check(q.readl(G + 0x2a8) == 3 << 16, 'GMAC: three RX buffers posted')
    q.writel(G + 0x274, 7)
    check(q.readl(G + 0x2a8) == 0, 'GMAC: FIFO clear empties it')


def devices_test(qemu, img_path):
    tmp = tempfile.mkdtemp()
    disk = os.path.join(tmp, 'hd.img')
    with open(disk, 'wb') as f:
        f.truncate(64 << 20)
    sock = os.path.join(tmp, 'qmp')
    q = QTest(qemu, 'hi3520v100,flash-file=' + img_path,
              ('-drive', 'file=%s,if=ide,index=0,format=raw' % disk,
               '-qmp', 'unix:%s,server=on,wait=off' % sock))
    qs = socket.socket(socket.AF_UNIX)
    qs.connect(sock)
    qf = qs.makefile('rw')
    qf.readline()

    def qmp(cmd, **a):
        qf.write(json.dumps({'execute': cmd, 'arguments': a}) + '\n')
        qf.flush()
        while True:
            r = json.loads(qf.readline())
            if 'return' in r or 'error' in r:
                return r
    qmp('qmp_capabilities')
    try:
        tde_test(q)
        vou_test(q, qmp)
        viu_test(q)
        vedu_test(q)
        sata_test(q)
        usb_test(q)
        gmac_test(q)
    finally:
        qs.close()
        q.close()
        os.unlink(disk)
        if os.path.exists(sock):
            os.unlink(sock)
        os.rmdir(tmp)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--qemu', default=os.path.join(
        os.path.dirname(os.path.abspath(__file__)), '..', '..', 'qemu-src',
        'build', 'qemu-system-arm'))
    args = ap.parse_args()

    tmp = tempfile.mkdtemp()
    img_path = os.path.join(tmp, 'nor.bin')
    img = bytearray(b'\xff' * (16 << 20))
    img[0:8] = struct.pack('<2I', 0xEA000016, 0xE59FF014)   # b 0x60; ldr pc
    img[0x40000:0x40004] = b'\xff\xff\xff\xff'
    open(img_path, 'wb').write(img)

    q = QTest(args.qemu, 'hi3520v100,flash-file=' + img_path)
    try:
        check(q.readl(0) == 0xEA000016, 'the NOR at 0 before the remap')
        check(q.readl(NOR) == 0xEA000016, 'the NOR at 0x80000000')
        q.writel(SYSCTL, q.readl(SYSCTL) | 0x100)
        q.writel(0x800, 0x12345678)
        check(q.readl(0x800) == 0x12345678 and q.readl(0) != 0xEA000016,
              'SC_CTRL bit 8: the ITCM at 0')
        check(q.readl(NOR) == 0xEA000016, 'the NOR stays at 0x80000000')

        q.cmd('writew 0x%x 0x98' % (NOR + 0x55 * 2))
        qry = bytes(q.readl(NOR + (0x10 + i) * 2) & 0xff for i in range(3))
        cmdset = q.readl(NOR + 0x13 * 2) & 0xff
        q.cmd('writew 0x%x 0xf0' % NOR)
        check(qry == b'QRY' and cmdset == 2, 'CFI query: QRY, AMD command set')

        q.cmd('writew 0x%x 0xaa' % (NOR + 0x555 * 2))
        q.cmd('writew 0x%x 0x55' % (NOR + 0x2aa * 2))
        q.cmd('writew 0x%x 0x90' % (NOR + 0x555 * 2))
        ids = [q.readl(NOR + i * 2) & 0xffff for i in (0, 1, 0xe, 0xf)]
        q.cmd('writew 0x%x 0xf0' % NOR)
        check(ids == [0x0001, 0x227e, 0x2221, 0x2201],
              'autoselect: Spansion S29GL128 IDs (%s)' %
              ' '.join('%04x' % i for i in ids))

        q.cmd('writew 0x%x 0xaa' % (NOR + 0x555 * 2))
        q.cmd('writew 0x%x 0x55' % (NOR + 0x2aa * 2))
        q.cmd('writew 0x%x 0xa0' % (NOR + 0x555 * 2))
        q.cmd('writew 0x%x 0x5aa5' % (NOR + 0x40000))
        check(q.readl(NOR + 0x40000) & 0xffff == 0x5aa5,
              'a programmed word reads back')

        for req, want in ((7, 4), (4, 4), (6, 4), (3, 2), (2, 2), (1, 1),
                          (0, 0)):
            q.writel(SYSCTL, req)
            got = (q.readl(SYSCTL) >> 3) & 0xf
            check(got == want, 'SC_CTRL mode %d -> status %d (%d)' %
                  (req, want, got))
        sysstat = q.readl(SYSCTL + 0x8c)
        check(sysstat & 1 and not sysstat & 0x60,
              'SYSSTAT: PLL locked, NOR boot (0x%x)' % sysstat)
        sysid = 0
        for i in range(4):
            sysid |= (q.readl(SYSCTL + 0xee0 + 4 * i) & 0xff) << (8 * i)
        check(sysid == 0x35200100, 'SCSYSID 0x%08x' % sysid)
        check(q.readl(PCI) == 0, 'the PCI window reads 0: no slave boot')
        q.writel(SYSCTL + 0x74, 0xE1)
        q.writel(SYSCTL + 0x50, 0)
        check(q.readl(SYSCTL + 0x74) == 0xE1 and q.readl(SYSCTL + 0x50) == 0,
              'slave boot address and run bit read back')

        check(q.readl(VIC + 0xfe0) == 0x90, 'PL190 at 0x10080000')
        check(q.readl(UART3 + 0xfe0) == 0x11, 'PL011 at 0x200b0000')
        q.writel(TIMER2, 0x100000)
        q.writel(TIMER2 + 8, 0x82)          # enable, 32-bit, free-running
        a = q.readl(TIMER2 + 4)
        q.cmd('clock_step 1000000')
        b = q.readl(TIMER2 + 4)
        check(a > b, 'SP804 at 0x20020000 counts down (0x%x -> 0x%x)' % (a, b))

        pid = [q.readl(IPCM + 0xfe0 + 4 * i) & 0xff for i in range(4)]
        check(pid[0] | (pid[1] & 0xf) << 8 == 0x320, 'IPCM: PL320 part number')
        mb = IPCM + 0x40                    # the master's mailbox
        check(q.readl(mb) == 0, 'IPCM: mailbox 1 free')
        q.writel(mb, 1)                     # SOURCE: channel 0 claims it
        q.writel(mb + 0x14, 3)              # MSET: both channels
        q.writel(mb + 0x04, 2)              # DSET: to channel 1
        q.writel(mb + 0x24, 0x12345678)     # DR0
        q.writel(mb + 0x20, 1)              # SEND
        check(q.readl(IPCM + 0x808) == 2 and q.readl(IPCM + 0x800) == 0,
              'IPCM: channel 1 MIS has mailbox 1, channel 0 none')
        check(q.readl(VIC + 8) >> 31 and not q.readl(VIC_MASTER + 8) >> 31,
              'IPCM: the slave VIC line 31 rises, the master\'s does not')
        check(q.readl(mb + 0x24) == 0x12345678, 'IPCM: DR0 reads back')
        q.writel(mb, q.readl(mb))           # the receiver frees it
        check(q.readl(mb) == 0 and q.readl(IPCM + 0x808) == 0 and
              not q.readl(VIC + 8) >> 31,
              'IPCM: SOURCE written back frees the mailbox, the line drops')

        # The NeoWine ALPU over the bit-banged I2C on GPIO0, driven as the
        # firmware does.  0x80 is the liveness check (input XOR 1); 0x89
        # is the keyed hash, here for a fixed challenge whose answer was
        # taken from the firmware's own verify routine (dvr_serv).
        alpu_write(q, 0x80, [0] * 8)
        live = alpu_read(q, 0x80, 8)
        check(live == [1] * 8,
              'ALPU 0x80 liveness: zeros in, input XOR 1 out (%s)'
              % ''.join('%02x' % b for b in live))
        alpu_write(q, 0x89, [1, 2, 3, 4, 5, 6, 7, 8])
        resp = alpu_read(q, 0x89, 8)
        check(bytes(resp) == bytes.fromhex('94c5e9f43f163487'),
              'ALPU 0x89 hash of 0102030405060708 is 94c5e9f43f163487 (%s)'
              % ''.join('%02x' % b for b in resp))

        # The NVP1104 video decoder answers detection: register 0x1b reads
        # the chip ID 0x73 at each of its four channel addresses, as
        # nvp1104a.ko probes (dev_addr 0x70..0x76 = 7-bit 0x38..0x3b).
        ids = []
        for a in range(0x38, 0x3c):
            _alpu_start(q)
            _alpu_send(q, a << 1)
            _alpu_send(q, 0x1b)
            _alpu_start(q)
            _alpu_send(q, (a << 1) | 1)
            ids.append(_alpu_recv(q))
            _alpu_stop(q)
        check(ids == [0x73] * 4,
              'NVP1104: ID 0x73 at 0x38-0x3b (%s)'
              % ' '.join('%02x' % i for i in ids))
    finally:
        q.close()

    data = open(img_path, 'rb').read()
    check(data[0x40000:0x40002] == b'\xa5\x5a',
          'the programmed word is written back to the image')
    reset_test(args.qemu, img_path)
    devices_test(args.qemu, img_path)
    ram_size_test(args.qemu, img_path)
    release_test(args.qemu, img_path)
    os.unlink(img_path)
    os.rmdir(tmp)
    print('%d failure(s)' % fails)
    sys.exit(1 if fails else 0)


if __name__ == '__main__':
    main()
