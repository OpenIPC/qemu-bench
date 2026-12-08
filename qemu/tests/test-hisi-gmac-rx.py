#!/usr/bin/env python3
"""hisi-gmac: a frame that comes with no free buffer waits for one.

receive() returned -1 when the free queue (RX_FQ) was empty, and the net
layer takes -1 for "drop"; 0 is "keep it, offer it again after
qemu_flush_queued_packets()".  The empty queue is reached despite
can_receive: flushing the net queue hands over every queued frame without
asking can_receive between them.  So when more frames were queued than the
driver had buffers out, the rest were lost -- with slirp, which queues two
whenever it answers twice at once (a TFTP block and an ICMP reply), a TFTP
download stalls, because slirp's TFTP server never sends a block again.
hisi-femac had the same bug (test-hisi-femac-reset.py).

No guest: QEMU runs under qtest and this script writes the registers.  The
frames are slirp's ARP replies: it answers each request inside the
transmit, so two requests sent with no free buffer leave two replies
queued together.  The requests ask for two different slirp addresses, the
host and its DNS server, so each buffer is checked for the reply it should
hold.  A QEMU built without slirp skips the test.

    python3 qemu/tests/test-hisi-gmac-rx.py [--qemu PATH]
"""
import argparse, os, subprocess, sys, time

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(__file__))
from qtest_harness import QTest

MACHINE = 'hi3516av100'
GMAC = 0x10090000
RAM = 0x80000000

PORT_EN = GMAC + 0x0044
BITS_TX_EN, BITS_RX_EN = 1 << 2, 1 << 1
RX_FQ_START, RX_FQ_DEPTH, RX_FQ_WR = GMAC + 0x0500, GMAC + 0x0504, GMAC + 0x0508
RX_BQ_START, RX_BQ_DEPTH = GMAC + 0x0520, GMAC + 0x0524
TX_BQ_START, TX_BQ_DEPTH, TX_BQ_WR = GMAC + 0x0580, GMAC + 0x0584, GMAC + 0x0588
DESC_WR_RD_ENA = GMAC + 0x05CC

DESC = 32                   # the model's default descriptor stride
NDESC = 4
DEPTH = NDESC * DESC // 4   # the depth registers count words

FQ = RAM + 0x0100_0000
BQ = RAM + 0x0100_1000
TXQ = RAM + 0x0100_2000
TX_BUF = RAM + 0x0100_3000
BUFS = [RAM + 0x0101_0000 + i * 0x1000 for i in range(NDESC)]
BUFLEN = 1536
SENTINEL = bytes(range(256))

# slirp's default network: the guest 10.0.2.15; slirp answers ARP for the
# host, 10.0.2.2, and its DNS server, 10.0.2.3.
GUEST_MAC = b'\x52\x54\x00\x12\x34\x56'
HOST, DNS = bytes([10, 0, 2, 2]), bytes([10, 0, 2, 3])


def arp_request(target):
    f = (b'\xff' * 6 + GUEST_MAC + b'\x08\x06' +
         b'\x00\x01\x08\x00\x06\x04\x00\x01' + GUEST_MAC +
         bytes([10, 0, 2, 15]) + b'\x00' * 6 + target)
    return f + b'\x00' * (60 - len(f))


def is_arp_reply(frame, sender):
    """An ARP reply (ethertype 0x0806, opcode 2) from sender."""
    return (frame[12:14] == b'\x08\x06' and frame[20:22] == b'\x00\x02' and
            frame[28:32] == sender)


def has_slirp(qemu):
    out = subprocess.run([qemu, '-M', 'none', '-netdev', 'help'],
                         capture_output=True, text=True).stdout
    return 'user' in out.split()


def le32(v):
    return v.to_bytes(4, 'little')


def run(qemu, check):
    q = QTest(qemu, MACHINE, extra=('-nic', 'user,model=hisi-gmac'))
    try:
        for b in BUFS:
            q.write(b, SENTINEL)
        q.writel(RX_FQ_START, FQ)
        q.writel(RX_FQ_DEPTH, DEPTH)
        q.writel(RX_BQ_START, BQ)
        q.writel(RX_BQ_DEPTH, DEPTH)
        q.writel(TX_BQ_START, TXQ)
        q.writel(TX_BQ_DEPTH, DEPTH)
        q.writel(PORT_EN, BITS_TX_EN | BITS_RX_EN)
        q.writel(DESC_WR_RD_ENA, 1)

        sent = 0

        # slirp answers inside the TX_BQ_WR_ADDR write
        def arp(target):
            nonlocal sent
            req = arp_request(target)
            q.write(TX_BUF + sent * 64, req)
            q.write(TXQ + sent * DESC, le32(TX_BUF + sent * 64) +
                    le32((1 << 31) | (len(req) << 16)))
            sent += 1
            q.writel(TX_BQ_WR, sent * DESC % (NDESC * DESC))

        posted = 0

        def post():
            nonlocal posted
            q.write(FQ + posted * DESC,
                    le32(BUFS[posted]) + le32(BUFLEN - 1))
            posted += 1
            q.writel(RX_FQ_WR, posted * DESC % (NDESC * DESC))

        def got_reply(i, sender):
            end = time.time() + 5.0
            while time.time() < end:
                if q.read(BUFS[i], 256) != SENTINEL:
                    return is_arp_reply(q.read(BUFS[i], 42), sender)
                q.readl(PORT_EN)        # a round-trip pumps the main loop
                time.sleep(0.02)
            return False

        # Two replies queued together, no free buffer.
        arp(HOST)
        arp(DNS)
        post()
        check(got_reply(0, HOST),
              'control: the first queued ARP reply lands in the free buffer')
        post()
        check(got_reply(1, DNS),
              'the second reply queued with it is kept for the next buffer')
    finally:
        q.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--qemu', default=os.path.join(os.path.dirname(__file__),
                    '..', '..', 'qemu-src', 'build', 'qemu-system-arm'))
    a = ap.parse_args()
    if not has_slirp(a.qemu):
        print('=== SKIP: hisi-gmac RX: this QEMU has no slirp (-netdev user)')
        return 0
    fails = 0

    def check(ok, what):
        nonlocal fails
        print(('ok   ' if ok else 'FAIL ') + what)
        fails += not ok

    run(a.qemu, check)

    print('=== %s: hisi-gmac RX ===' % ('FAIL' if fails else 'PASS'))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
