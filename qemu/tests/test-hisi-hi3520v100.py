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
    0xE1000000 and stores its own MIDR.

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
    ram_size_test(args.qemu, img_path)
    release_test(args.qemu, img_path)
    os.unlink(img_path)
    os.rmdir(tmp)
    print('%d failure(s)' % fails)
    sys.exit(1 if fails else 0)


if __name__ == '__main__':
    main()
