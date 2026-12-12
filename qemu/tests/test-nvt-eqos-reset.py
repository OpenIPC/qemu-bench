#!/usr/bin/env python3
"""nvt-eqos: a DMA software reset drops the frames held for want of a buffer.

receive() returns 0 when no Rx descriptor is free, and the net layer keeps
the frame queued until the model flushes it.  The software reset left that
queue alone, so frames that came while an earlier owner had Rx running and
was not taking them survived into the next one.  U-Boot's network console
does exactly that: it leaves the MAC receiving between packets, its ring
fills, and slirp's frames queue up behind it.  The Novatek kernel driver's
init resets the DMA, starts Rx, and gives up and starts over unless the
receive process is waiting for a frame (RPS 3) within 100 ms.  The queued
frames, flushed in as Rx starts, used up its fresh ring before it looked, so
it found RPS 4 (suspended) and started over, every time: eth0 never came up.
On the silicon the frames would be in the Rx FIFO, which the reset empties.

No guest: QEMU runs under qtest and this script writes the registers.  The
frames are slirp's ARP replies to requests sent with no Rx buffer posted.
Two instances: in the first a buffer posted afterwards takes the queued
reply (the control), in the second a software reset comes first and the
buffer stays as written.  A QEMU built without slirp skips the test.

    python3 qemu/tests/test-nvt-eqos-reset.py [--qemu PATH]
"""
import argparse, os, subprocess, sys, time

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(__file__))
from qtest_harness import QTest

MACHINE = 'nt98566'
ETH = 0xF02B0000
RAM = 0x00000000

MAC_MCR, MAC_MPFR = ETH + 0x0000, ETH + 0x0008
MCR_RE, MCR_TE, MPFR_PR = 1 << 0, 1 << 1, 1 << 0
DMA_MODE, SWR = ETH + 0x1000, 1 << 0
CH = ETH + 0x1100
TCR, RCR = CH + 0x04, CH + 0x08
TDLAR, RDLAR, TDTP, RDTP = CH + 0x14, CH + 0x1C, CH + 0x20, CH + 0x28
TDRLR, RDRLR = CH + 0x2C, CH + 0x30
ST_SR = 1 << 0

DESC, NDESC = 16, 4
OWN, FD, LD = 1 << 31, 1 << 29, 1 << 28
TXQ, RXQ = RAM + 0x0100_0000, RAM + 0x0100_1000
TX_BUF, RX_BUF = RAM + 0x0100_2000, RAM + 0x0100_3000
BUFLEN = 1536
SENTINEL = bytes(range(256))

# slirp's default network: the guest 10.0.2.15; slirp answers ARP for the
# host, 10.0.2.2
GUEST_MAC = b'\x52\x54\x00\x12\x34\x56'
HOST = bytes([10, 0, 2, 2])


def arp_request(target):
    f = (b'\xff' * 6 + GUEST_MAC + b'\x08\x06' +
         b'\x00\x01\x08\x00\x06\x04\x00\x01' + GUEST_MAC +
         bytes([10, 0, 2, 15]) + b'\x00' * 6 + target)
    return f + b'\x00' * (60 - len(f))


def has_slirp(qemu):
    out = subprocess.run([qemu, '-M', 'none', '-netdev', 'help'],
                         capture_output=True, text=True).stdout
    return 'user' in out.split()


def le32(v):
    return v.to_bytes(4, 'little')


def start(q):
    """Rx on with a ring of four descriptors the guest does not own"""
    q.writel(MAC_MPFR, MPFR_PR)
    for i in range(NDESC):
        q.write(RXQ + i * DESC, b'\x00' * DESC)
    q.writel(RDLAR, RXQ)
    q.writel(RDRLR, NDESC - 1)
    q.writel(TDLAR, TXQ)
    q.writel(TDRLR, NDESC - 1)
    q.writel(MAC_MCR, MCR_RE | MCR_TE)
    q.writel(TCR, ST_SR)
    q.writel(RCR, ST_SR | (BUFLEN << 1))
    q.writel(RDTP, RXQ + (NDESC - 1) * DESC)


def run(qemu, reset):
    q = QTest(qemu, MACHINE, extra=('-nic', 'user'))
    try:
        q.write(RX_BUF, SENTINEL)
        start(q)
        # slirp answers inside the transmit: with no buffer, its reply waits
        req = arp_request(HOST)
        q.write(TX_BUF, req)
        q.write(TXQ, le32(TX_BUF) + le32(0) + le32(len(req)) +
                le32(OWN | FD | LD | len(req)))
        q.writel(TDTP, TXQ + DESC)
        for _ in range(10):
            q.readl(MAC_MCR)
            time.sleep(0.02)
        if reset:
            q.writel(DMA_MODE, SWR)
            start(q)
        # one buffer, and the tail past it
        q.write(RXQ, le32(RX_BUF) + le32(0) + le32(0) + le32(OWN))
        q.writel(RDTP, RXQ + DESC)
        end = time.time() + 2.0
        while time.time() < end:
            if q.read(RX_BUF, 256) != SENTINEL:
                break
            q.readl(MAC_MCR)
            time.sleep(0.02)
        got = q.read(RX_BUF, 42)
        return got != SENTINEL[:42] and got[12:14] == b'\x08\x06' and \
            got[20:22] == b'\x00\x02' and got[28:32] == HOST
    finally:
        q.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--qemu', default=os.path.join(os.path.dirname(__file__),
                    '..', '..', 'qemu-src', 'build', 'qemu-system-arm'))
    a = ap.parse_args()
    if not has_slirp(a.qemu):
        print('=== SKIP: nvt-eqos reset: this QEMU has no slirp (-netdev user)')
        return 0
    fails = 0

    def check(ok, what):
        nonlocal fails
        print(('ok   ' if ok else 'FAIL ') + what)
        fails += not ok

    check(run(a.qemu, reset=False),
          'control: the reply queued with no buffer lands in the next one')
    check(not run(a.qemu, reset=True),
          'a DMA software reset drops it: the buffer posted after stays empty')

    print('=== %s: nvt-eqos reset ===' % ('FAIL' if fails else 'PASS'))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
