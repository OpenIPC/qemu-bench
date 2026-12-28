#!/usr/bin/env python3
"""Hi3519DV500 gmac-v5 queue 0. No firmware, libslirp or host NIC required."""
import argparse
import socket
import struct
import tempfile
import time
from pathlib import Path

from qtest_harness import QTest

MAC = 0x10290000
MACIF = 0x1029300c
RESET = 0x110137c4
PENDING = 0x12400208  # GICD_ISPENDR2
IRQ = 1 << (32 + 54 - 64)
RX, TX = 1 << 17, 1 << 19
FQ, BQ, TQ, RQ = (0x44000000 + i * 0x1000 for i in range(4))
RX_BUF, TX_BUF = 0x44004000, 0x44005000
STRIDE = 16


def check(ok, message):
    if not ok:
        raise RuntimeError(message)


def test(q, peer):
    r, w = q.readl, q.writel

    def mdio(addr, reg):
        w(MAC + 0x3c0, 0x120000 | addr << 8 | reg)
        check(not r(MAC + 0x3c0) & 0x100000, "MDIO busy")
        return r(MAC + 0x3c4) >> 16

    check(mdio(1, 1) & 4 and mdio(2, 1) == 0xffff, "PHY link or address")
    w(MACIF, 0x9f)
    check(r(MACIF) == 0x9f, "RMII 100/full selection")
    for off, ring in [(0x500, FQ), (0x520, BQ), (0x580, TQ), (0x5a0, RQ)]:
        w(MAC + off, ring)
        w(MAC + off + 4, 2 * STRIDE // 4)  # two entries, in words
    w(MAC + 0x44, 6)
    w(MAC + 0x5cc, 0xf)
    w(MAC + 0x5c4, RX | TX)
    # A private EtherType keeps the payload independent of checksum offloads.
    for i, size in enumerate((60, 1514, 128)):
        current, nxt = (i % 2) * STRIDE, ((i + 1) % 2) * STRIDE
        frame = bytes.fromhex("52540000000152540000000288b5") + bytes([i + 1]) * (size - 14)
        q.write(RX_BUF, b"\xcc" * 1536)
        # Linux supplies the base address. U-Boot includes NET_IP_ALIGN.
        rx_addr = RX_BUF + (2 if i == 1 else 0)
        q.write(FQ + current, struct.pack("<4I", rx_addr, 1535, 0, i << 10))
        w(MAC + 0x508, nxt)
        peer.sendall(struct.pack(">I", size) + frame)
        deadline = time.monotonic() + 2
        while r(MAC + 0x528) != nxt:
            check(time.monotonic() < deadline, "RX stalled")
        desc = struct.unpack("<4I", q.read(BQ + current, STRIDE))
        check(desc[1] >> 16 & 2047 == size and desc[3] == i << 10, "RX length or skb_id")
        check(desc[0] == rx_addr, "RX address changed")
        check(q.read(RX_BUF, size + 3) == b"\xcc\xcc" + frame + b"\xcc",
              f"RX alignment with descriptor address {rx_addr:#x}")
        check(r(MAC + 0x5c0) == RX and r(PENDING) & IRQ, "RX IRQ")
        w(MAC + 0x52c, nxt)
        w(MAC + 0x5c0, RX)
        check(not r(PENDING) & IRQ, "RX IRQ not cleared")

        q.write(TX_BUF, frame)
        word = 0xe0000000 | size << 16 | 1535
        q.write(TQ + current, struct.pack("<4I", TX_BUF, word, 0, i << 10))
        w(MAC + 0x588, nxt)
        check(peer.recv(size + 4, socket.MSG_WAITALL) == struct.pack(">I", size) + frame,
              "wrong TX data")
        check(r(MAC + 0x5a8) == nxt and r(MAC + 0x58c) == nxt, "TX pointers")
        desc = struct.unpack("<4I", q.read(RQ + current, STRIDE))
        check(desc == (TX_BUF, word & 0x7fffffff, 0, i << 10), "TX completion")
        check(r(MAC + 0x5c0) == TX and r(PENDING) & IRQ, "TX IRQ")
        w(MAC + 0x5ac, nxt)
        w(MAC + 0x5c0, TX)
    w(RESET - 4, 1)  # macif_reset must leave the port alone
    w(RESET - 4, 0)
    check(r(MAC + 0x58c) == STRIDE, "MACIF reset affected DMA")
    w(RESET, 0x11)
    w(RESET, 0x10)
    for off in (0x44, 0x508, 0x50c, 0x528, 0x52c, 0x588, 0x58c, 0x5a8, 0x5ac, 0x5c4, 0x5cc):
        check(r(MAC + off) == 0, f"port reset left state at {off:#x}")
    check(mdio(1, 1) & 4, "port reset detached PHY")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--qemu", default=Path(__file__).resolve().parents[2] /
                        "qemu-src/build/qemu-system-aarch64")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp, socket.socket(socket.AF_UNIX) as peer:
        path = tmp + "/net"
        q = QTest(args.qemu, "hi3519dv500", [
            "-netdev", f"stream,id=lan,server=on,addr.type=unix,addr.path={path}",
            "-global", "hisi-gmac.netdev=lan"])
        try:
            peer.settimeout(3)
            # QTest connects before the netdev starts listening.
            deadline = time.monotonic() + 3
            while True:
                try:
                    peer.connect(path)
                    break
                except (FileNotFoundError, ConnectionRefusedError):
                    if time.monotonic() >= deadline:
                        raise
                    time.sleep(.01)
            test(q, peer)
        finally:
            q.close()
    print("PASS: DV500 MDIO, MACIF, RX/TX DMA, queue wrap, SPI 54 and port reset")


if __name__ == "__main__":
    main()
