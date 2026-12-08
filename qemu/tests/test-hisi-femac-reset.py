#!/usr/bin/env python3
"""hisi-femac: a soft reset must forget the RX buffers the driver posted.

GLB_SOFT_RESET used to be a plain store -- the model recorded the value and
kept the RX ring, which holds bare guest addresses and no lengths.  The driver
treats a reset as "the MAC has forgotten everything": hisi_femac_net_close()
runs hisi_femac_free_skb_rings(), which dma_unmap_single()s and kfree_skb()s
every posted RX skb, and open/close are bracketed by hisi_femac_port_reset()
asserting SOFT_RESET_ALL.  So after an interface down/up the model still held
addresses the guest had freed and the page allocator had re-issued, and the
next frame to arrive was DMA'd into them.  The guest then died in whatever
later walked those pages -- unmap_vmas, set_page_dirty,
anon_vma_interval_tree_remove -- with nothing pointing back at the NIC.

No guest: QEMU runs under qtest and this script writes the registers.  Frames
are injected through a socket netdev, so the DMA check is end to end.

The two halves run in separate QEMU instances on purpose.  The register half
leaves a full ring behind when the model is broken, and the DMA half needs an
empty one to be meaningful -- sharing an instance made the DMA check pass on
the unfixed build, because the frame landed in a buffer left over from the
register half rather than in the one under test.

A third instance checks the RX queue against the vendor U-Boot drivers,
which program a depth of 1 (QLEN_SET bits 13:8) and post their one buffer
at every poll without looking at RX_READY:

  - the model took every post, so up to 64 copies of the buffer piled up,
    and a frame that arrived while U-Boot still worked on the previous one
    was DMA'd over it.  A post to a full queue is now dropped.
  - the model returned -1 when a frame came with no buffer posted.  That
    is "drop" to the net layer, and it does come with none: flushing the
    queue hands over every queued frame without asking can_receive between
    them.  So of two frames queued together, the second was lost.  slirp
    queues two whenever it answers twice at once -- a TFTP block and an
    ICMP reply -- and its TFTP server never sends a lost block again.

The frames for that are slirp's ARP replies: it answers each request at
once, inside the transmit, and with no buffer posted both replies wait in
the queue together.  A socket backend cannot do that: it stops reading
after one frame is queued.  The requests ask for two different slirp
addresses, the host and its DNS server, so each buffer is checked for the
reply it should hold, not just for an ARP reply.  A QEMU built without
slirp skips these checks.

    python3 qemu/tests/test-hisi-femac-reset.py [--qemu PATH]
"""
import argparse, os, socket, subprocess, sys, time

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(__file__))
from qtest_harness import QTest

MACHINE = 'hi3516cv200'
FEMAC = 0x10090000
RAM = 0x80000000

MAC_SET = FEMAC + 0x0210
QLEN_SET = FEMAC + 0x0344
IQFRM_DES = FEMAC + 0x0354
IQ_ADDR = FEMAC + 0x0358
EQ_ADDR = FEMAC + 0x0360
EQFRM_LEN = FEMAC + 0x0364
ADDRQ_STAT = FEMAC + 0x036C
GLB_SOFT_RESET = FEMAC + 0x1308
GLB_IRQ_RAW = FEMAC + 0x1338

SOFT_RESET_ALL = 1 << 0
ADDRQ_RX_READY = 1 << 25          # ring has room for more buffers
IRQ_RX_RDY = 1 << 0
IRQ_MULTI_RXRDY = 1 << 7
RX_RING_SIZE = 64

# Two scratch buffers in RAM, well clear of anything a machine init writes.
BUF_A = RAM + 0x0100_0000
BUF_B = RAM + 0x0101_0000
BUFLEN = 256
SENTINEL = bytes(range(256))

# A plain broadcast ARP-shaped frame; the model does not filter, it just DMAs.
FRAME = (b'\xff' * 6 + b'\x52\x54\x00\x12\x34\x56' + b'\x08\x06' +
         bytes(range(46)))


def free_udp_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(('127.0.0.1', 0))
    p = s.getsockname()[1]
    s.close()
    return p


def wait_until_written(q, addr, deadline_s):
    """Poll guest memory until the frame lands.  True if it changed."""
    end = time.time() + deadline_s
    while time.time() < end:
        if q.read(addr, BUFLEN) != SENTINEL:
            return True
        q.readl(ADDRQ_STAT)      # a round-trip, which also pumps the main loop
        time.sleep(0.02)
    return False


def register_checks(qemu, check):
    """The ring is emptied -- observed through ADDRQ_STAT, no networking."""
    q = QTest(qemu, MACHINE)
    try:
        # Bit 25 clears only when the ring is full, so fill it: that makes the
        # occupancy visible without a backdoor into device state.
        for i in range(RX_RING_SIZE):
            q.writel(IQ_ADDR, BUF_A + i * BUFLEN)
        check(not (q.readl(ADDRQ_STAT) & ADDRQ_RX_READY),
              'a full RX ring reports no room (ADDRQ_STAT bit 25 clear)')

        q.writel(GLB_SOFT_RESET, SOFT_RESET_ALL)
        check(bool(q.readl(ADDRQ_STAT) & ADDRQ_RX_READY),
              'SOFT_RESET_ALL empties the RX ring')
        q.writel(GLB_SOFT_RESET, 0)
        # The interrupt and descriptor-FIFO halves of the flush are checked in
        # dma_checks(), where a delivered frame can make them pending first.
        # Asserting them here would pass on a model that never clears them,
        # because nothing in this half ever sets them.

        # The clear is the other half of hisi_femac_port_reset(); flushing on
        # it too would drop buffers posted by a driver that resets before it
        # posts.  Edge-triggered, so posting across the deassert must survive.
        for i in range(RX_RING_SIZE):
            q.writel(IQ_ADDR, BUF_A + i * BUFLEN)
            if i == 0:
                q.writel(GLB_SOFT_RESET, 0)
        check(not (q.readl(ADDRQ_STAT) & ADDRQ_RX_READY),
              'writing SOFT_RESET_ALL low again does not drop posted buffers')
    finally:
        q.close()


def dma_checks(qemu, check):
    """End to end: a frame must not reach a buffer the reset dropped.

    Fresh instance, so the ring starts empty on a fixed and an unfixed build
    alike.  Exactly one frame is injected per step: the control's frame
    consumes the one posted buffer, which leaves the ring empty and the
    backend quiet for the step that matters, without relying on a reset to
    get there.
    """
    host = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    host.bind(('127.0.0.1', 0))
    guest_port = free_udp_port()
    q = QTest(qemu, MACHINE, extra=(
        '-nic', 'socket,model=hisi-femac,udp=127.0.0.1:%d,localaddr=127.0.0.1:%d'
        % (host.getsockname()[1], guest_port),))
    try:
        q.writel(MAC_SET, 1600)

        # Positive control.  Without it the check below passes for the wrong
        # reason on any mistake that stops frames arriving at all.
        q.write(BUF_A, SENTINEL)
        q.writel(IQ_ADDR, BUF_A)
        host.sendto(FRAME, ('127.0.0.1', guest_port))
        landed = wait_until_written(q, BUF_A, 5.0)
        check(landed, 'control: a frame is DMA\'d into the posted buffer')
        if not landed:
            return          # nothing below can mean anything

        # That frame left an RX interrupt raised and a descriptor in the FIFO.
        # Assert they are actually pending before asking the reset to clear
        # them, or the clear is tested against a state that was empty anyway.
        pending_irq = q.readl(GLB_IRQ_RAW) & (IRQ_RX_RDY | IRQ_MULTI_RXRDY)
        pending_des = (q.readl(ADDRQ_STAT) >> 8) & 0x3F
        check(bool(pending_irq) and pending_des > 0,
              'a delivered frame leaves an RX interrupt and a descriptor pending')

        q.writel(GLB_SOFT_RESET, SOFT_RESET_ALL)
        q.writel(GLB_SOFT_RESET, 0)
        check(not (q.readl(GLB_IRQ_RAW) & (IRQ_RX_RDY | IRQ_MULTI_RXRDY)),
              'SOFT_RESET_ALL clears the pending RX interrupts')
        check(((q.readl(ADDRQ_STAT) >> 8) & 0x3F) == 0,
              'SOFT_RESET_ALL drains the RX descriptor FIFO')

        # The bug.  The guest frees the skb right where the reset is written.
        q.write(BUF_B, SENTINEL)
        q.writel(IQ_ADDR, BUF_B)
        q.writel(GLB_SOFT_RESET, SOFT_RESET_ALL)
        q.writel(GLB_SOFT_RESET, 0)
        host.sendto(FRAME, ('127.0.0.1', guest_port))
        check(not wait_until_written(q, BUF_B, 2.0),
              'no DMA into a buffer the reset dropped (the guest freed it)')
    finally:
        q.close()
        host.close()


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


TX_BUF = RAM + 0x0102_0000


def rxq_checks(qemu, check):
    """RX depth 1, as the vendor U-Boot drivers program it."""
    if not has_slirp(qemu):
        print('skip RX queue checks: this QEMU has no slirp (-netdev user)')
        return
    q = QTest(qemu, MACHINE, extra=('-nic', 'user,model=hisi-femac'))
    bufs = [RAM + 0x0103_0000 + i * 0x1000 for i in range(5)]
    try:
        q.writel(MAC_SET, 1600)
        q.writel(QLEN_SET, (1 << 8) | 1)       # RX depth 1, TX depth 1
        for b in bufs:
            q.write(b, SENTINEL)

        # slirp answers inside the transmit's register write
        def arp(target):
            req = arp_request(target)
            q.write(TX_BUF, req)
            q.writel(EQ_ADDR, TX_BUF)
            q.writel(EQFRM_LEN, len(req) + 4)

        def got_reply(b, sender, wait):
            return (wait_until_written(q, b, wait) and
                    is_arp_reply(q.read(b, 42), sender))

        # what the driver does with a frame it took
        def done():
            q.readl(IQFRM_DES)
            q.writel(GLB_IRQ_RAW, IRQ_RX_RDY | IRQ_MULTI_RXRDY)

        # Two replies queued together, no buffer posted.
        arp(HOST)
        arp(DNS)
        q.writel(IQ_ADDR, bufs[0])
        check(got_reply(bufs[0], HOST, 5.0),
              'control: the first queued ARP reply lands in the posted buffer')
        done()
        q.writel(IQ_ADDR, bufs[1])
        check(got_reply(bufs[1], DNS, 5.0),
              'the second reply queued with it is kept for the next buffer')
        done()

        # A full queue takes no more buffers.
        q.writel(IQ_ADDR, bufs[2])
        check(not (q.readl(ADDRQ_STAT) & ADDRQ_RX_READY),
              'one buffer posted fills a queue of depth 1 (RX_READY clear)')
        q.writel(IQ_ADDR, bufs[3])              # dropped: the queue is full
        arp(HOST)
        check(got_reply(bufs[2], HOST, 5.0),
              'the next reply lands in that buffer')
        done()
        arp(DNS)
        check(not wait_until_written(q, bufs[3], 1.0),
              'no DMA into a buffer posted to a full queue')
        q.writel(IQ_ADDR, bufs[4])
        check(got_reply(bufs[4], DNS, 5.0),
              'that reply waits for the next buffer posted')
    finally:
        q.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--qemu', default=os.path.join(os.path.dirname(__file__),
                    '..', '..', 'qemu-src', 'build', 'qemu-system-arm'))
    a = ap.parse_args()
    fails = 0

    def check(ok, what):
        nonlocal fails
        print(('ok   ' if ok else 'FAIL ') + what)
        fails += not ok

    register_checks(a.qemu, check)
    dma_checks(a.qemu, check)
    rxq_checks(a.qemu, check)

    print('=== %s: hisi-femac soft reset and RX queue ===' %
          ('FAIL' if fails else 'PASS'))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
