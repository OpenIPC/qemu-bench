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
frames are slirp's ARP replies.  Two requests go out with no Rx buffer
posted, for two slirp addresses (the host and its DNS server), so two
replies wait together and each buffer can be checked for the one it holds.
A first buffer takes the host's reply: the frames are queued.  Then, in the
control instance, a second buffer takes the DNS server's.  In the other a
software reset comes first: the second buffer stays exactly as written, and
a request sent after the reset is answered into it by the host, so Rx works
again and what it got is new.  A QEMU built without slirp skips the test.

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
TX_BUF = RAM + 0x0100_2000
RX_A, RX_B = RAM + 0x0100_3000, RAM + 0x0100_4000
BUFLEN = 1536
SENTINEL = bytes(range(256))

# slirp's default network: the guest 10.0.2.15; slirp answers ARP for the
# host, 10.0.2.2, and its DNS server, 10.0.2.3
GUEST_MAC = b'\x52\x54\x00\x12\x34\x56'
HOST, DNS = bytes([10, 0, 2, 2]), bytes([10, 0, 2, 3])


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


def is_reply(frame, sender):
    """an ARP reply (ethertype 0x0806, opcode 2) from sender"""
    return (frame[12:14] == b'\x08\x06' and frame[20:22] == b'\x00\x02' and
            frame[28:32] == sender)


def pump(q, cond, secs):
    end = time.time() + secs
    while time.time() < end:
        if cond():
            return True
        q.readl(MAC_MCR)            # a round-trip pumps the main loop
        time.sleep(0.02)
    return cond()


def run(qemu, reset, check):
    q = QTest(qemu, MACHINE, extra=('-nic', 'user'))
    tag = 'reset' if reset else 'control'
    sent = posted = 0

    def send(target):
        nonlocal sent
        req = arp_request(target)
        q.write(TX_BUF + sent * 64, req)
        q.write(TXQ + sent * DESC, le32(TX_BUF + sent * 64) + le32(0) +
                le32(len(req)) + le32(OWN | FD | LD | len(req)))
        sent += 1
        q.writel(TDTP, TXQ + sent * DESC)

    def post(buf):
        nonlocal posted
        q.write(RXQ + posted * DESC, le32(buf) + le32(0) + le32(0) + le32(OWN))
        posted += 1
        q.writel(RDTP, RXQ + posted * DESC)

    try:
        q.write(RX_A, SENTINEL)
        q.write(RX_B, SENTINEL)
        start(q)
        # slirp answers inside the transmit: with no buffer, both wait
        send(HOST)
        send(DNS)
        post(RX_A)
        check(pump(q, lambda: is_reply(q.read(RX_A, 42), HOST), 2.0),
              '%s: the first reply waited and lands in the first buffer' % tag)
        if not reset:
            post(RX_B)
            check(pump(q, lambda: is_reply(q.read(RX_B, 42), DNS), 2.0),
                  'control: the second, queued with it, lands in the next')
            return
        q.writel(DMA_MODE, SWR)
        start(q)
        sent = posted = 0
        post(RX_B)
        pump(q, lambda: q.read(RX_B, 256) != SENTINEL, 1.0)
        check(q.read(RX_B, 256) == SENTINEL,
              'reset: the second reply is gone, the next buffer is as written')
        send(HOST)
        check(pump(q, lambda: is_reply(q.read(RX_B, 42), HOST), 2.0),
              'reset: Rx works after it, a new request is answered into it')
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

    run(a.qemu, False, check)
    run(a.qemu, True, check)

    print('=== %s: nvt-eqos reset ===' % ('FAIL' if fails else 'PASS'))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
