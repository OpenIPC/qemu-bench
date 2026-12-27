#!/usr/bin/env python3
"""HiBVT I2C, IMX585 and DV500 online VC0 pipe 0. No guest files."""
import argparse
import struct
import subprocess
import sys
from pathlib import Path

from qtest_harness import QTest

RX, CAP, PROC, VPSS = 0x173c0000, 0x17400000, 0x17800000, 0x17900000
TICK = 1_000_000_000 // 24_000_000  # QEMU Arm generic timer resolution
FRAME = 960_000 * TICK             # 40 ms on the guest clock
ID = 0x5a1d
SIZE = 2160 << 16 | 3840
WINDOW = SIZE - 0x10001
FE, BE, Y, VU = 0x44000000, 0x44010000, 0x45000000, 0x46000000


def check(ok, what):
    if not ok:
        raise RuntimeError(what)


def transfer(q, bus=3, tx=(), rx=0, stop=True, address=0x1a):
    """Run one Linux-style HiBVT program. START/RS, DATA1, FIFO, STOP."""
    base = 0x11060000 + bus * 0x1000
    q.writel(base, 1)
    q.writel(base + 0x10, address << 1 | bool(rx))
    program = [0x1e if rx else 0x01, 0x05]
    for b in tx:
        q.writel(base + 0x20, b)
        program.append(0x09)
    for i in range(rx):
        program.extend((0x12, 0x17 if i == rx - 1 else 0x16))
    if stop:
        program.append(0x1f)
    for i, op in enumerate(program + [0]):
        q.writel(base + 0x30 + 4 * i, op)
    q.writel(base + 0xe0, 0xffffffff)
    q.writel(base + 0xd0, 1)
    status = q.readl(base + 0xe0)
    check(status & 0x1000, "I2C command did not complete")
    if status & 0x801:
        return None
    return bytes(q.readl(base + 0x24) for _ in range(rx))


def put(q, reg, *values):
    check(transfer(q, tx=(reg >> 8, reg & 255, *values)) == b"", f"NACK {reg:#x}")


def get(q, reg, n):
    check(transfer(q, tx=(reg >> 8, reg & 255), stop=False) == b"", "address phase")
    return transfer(q, rx=n)


def test(q):
    r, w = q.readl, q.writel

    def step(ns=FRAME):
        q.cmd(f"clock_step {ns}")

    def timestamp(base):
        return r(base) | (r(base + 4) << 32)

    def clear():
        for reg in (CAP + 0x100f0, CAP + 0x200f0, PROC + 0x360, VPSS + 0x3a0):
            w(reg, 0xffffffff)
        check(not (r(CAP + 0xf4) | r(PROC + 0x364) | r(VPSS + 0x3a4)), "W1C")

    for bus in (0, 4, 5, 6):
        check(transfer(q, bus=bus) is None, f"unexpected ACK on bus {bus}")
    check(transfer(q, address=0x1b) is None, "unexpected slave address")
    check(get(q, ID, 2) == b"\x59\x02", "combined read of IMX585 ID")
    put(q, ID, 0, 0)
    check(get(q, ID, 2) == b"\x59\x02", "ID must be read-only")
    put(q, 0x3014, 1, 4)
    put(q, 0x3040, 3)
    put(q, 0x302c, 0x4c, 4)
    put(q, 0x3028, 0x8c, 10, 0)
    put(q, 0x3050, 8, 0, 0)
    check(get(q, 0x3028, 3) == b"\x8c\x0a\x00", "VMAX readback")
    for off, value in ((0, 0x1203f), (0x810, 1), (0x81c, 1), (0x1800, 0x3210),
                       (0x1210, 20 << 16), (0x1224, WINDOW), (0x1230, 0x801)):
        w(RX + off, value)
    w(RX + 0x1250, SIZE)
    w(CAP + 0x1010, 0xfff00000)
    w(CAP + 0x100f8, 0x200001)
    q.cmd(f"writeq {CAP + 0x200f8:#x} 0x128")  # AArch64 ISP's 64-bit write
    check(r(CAP + 0x200f8) == 0x128, "64-bit FE mask")
    w(CAP + 0xf8, 0x10100)
    w(CAP + 0x10208, FE)
    w(CAP + 0x22010, 0x0f11)
    for i in range(4):
        w(PROC + 0x780 + 8 * i, BE + 4096 * i)
    w(PROC + 0x22010, 0x0f11)
    w(PROC + 0x22110, 0x0f11)
    w(PROC + 0xf0, 0x400)
    w(CAP + 0x1000, 1 << 31)
    for off, value in ((0x44c, WINDOW), (0x450, 0x81400000), (0x468, Y),
                       (0x470, VU), (0x488, 0x0f000f00), (0x10, 3),
                       (0xf8, 0x11e01), (0, 0x80600000)):
        w(VPSS + off, value)
    step()
    check(r(RX + 0x1250) == 0 and not r(CAP + 0xf4), "standby or fake VC0")
    put(q, 0x3000, 0)
    step()
    check(not r(CAP + 0xf4), "XMSTA still stopped")
    w(RX + 0x1800, 0x3201)
    put(q, 0x3002, 0)
    step()
    check(not r(CAP + 0xf4), "wrong lane order accepted")
    w(RX + 0x1800, 0x3210)
    w(RX + 0x1210, 0)
    step()
    check(not r(CAP + 0xf4), "wrong crop accepted")
    w(RX + 0x1210, 20 << 16)
    step(FRAME - 1)
    check(not r(CAP + 0xf4), "early capture")
    step(1)
    check(r(RX + 0x1250) == SIZE, "VC0 dimensions")
    first = timestamp(0x11021058)
    check(first == 5 * 960_000, "capture time in 24 MHz ticks")
    check(r(CAP + 0xf4) == 0x10100 and r(PROC + 0x364) == 0x400, "FE/WCH and VIPROC")
    clear()
    # VPSS uses its 5 ms default until it sees two VI frame starts.
    step(5_000_000)
    check(r(VPSS + 0x3a0) == 0x401 and r(Y) and r(VU), "VPSS IRQ and NV21 DMA")
    clear()
    w(VPSS + 0x10, 3)  # B040 commits the next buffers after reading VI PTS
    w(0x1102104c, 0xc3)
    check(timestamp(0x11021050) == first + 5_000_000 // TICK, "local time snapshot")
    step(FRAME - 5_000_000)
    check(timestamp(0x11021058) == first + 960_000, "VI timestamp did not advance")
    check(timestamp(0x11021050) == first + 5_000_000 // TICK, "local snapshot changed")
    for base in (BE, FE):
        hist = struct.unpack("<1024I", q.read(base, 4096))
        check(sum(hist) == 3840 * 2160 // 4 and any(hist[256:]), "1024-bin AE")
    check(r(BE + 4096) and r(BE + 8192) and r(BE + 12288), "AE/AWB zones")
    # Stall the early ISR, then let VPSS finish but hold its IRQ.
    # Neither a pending WCH nor an unconsumed VPSS frame may have its
    # timestamp overwritten by the next timer tick.
    second = timestamp(0x11021058)
    step()
    check(timestamp(0x11021058) == second, "WCH timestamp overwritten")
    check(not r(VPSS + 0x3a0), "VPSS started before the early ISR")
    clear()
    step(FRAME // 2)
    check(r(VPSS + 0x3a0) == 0x401, "VPSS did not resume")
    step(FRAME // 2)
    check(timestamp(0x11021058) == second, "VPSS timestamp overwritten")
    check(not r(CAP + 0xf4), "new frame while VPSS pending")
    clear()
    # W1C is not the end of the ISR. The driver still needs the VI PTS.
    step()
    check(timestamp(0x11021058) == second, "VI latch released before REGUP")
    w(VPSS + 0x10, 3)
    # Change VMAX for the next timer reload, then measure one full 30 Hz period.
    put(q, 0x3028, 0xca, 8, 0)
    step()
    check(timestamp(0x11021058) == second + 4 * 960_000, "skipped periods missing in PTS")
    clear()
    step(800_000 * TICK - 1)
    check(not r(CAP + 0xf4), "early frame after VMAX change")
    check(r(VPSS + 0x3a0) == 0x401, "preceding VPSS completion")
    w(VPSS + 0x3a0, 0xffffffff)
    w(VPSS + 0x10, 3)
    step(1)
    check(r(CAP + 0xf4), "30 Hz frame missing")
    clear()
    put(q, 0x3000, 1)
    step()
    check(not r(CAP + 0xf4), "capture continued in standby")


def test_profile(q, mode):
    """Validate receiver and sensor pairing with a fresh VC0 per case."""
    w, r = q.writel, q.readl
    hd = mode in ("crop", "bin")
    size = (1080 << 16 | 1920) if hd else SIZE
    mask = {"raw10": 0xffc00000, "hdr16": 0xffff0000}.get(mode, 0xfff00000)
    link = {"crop": 4, "bin": 4, "raw10": 3}.get(mode, 2)
    vmax = 4500 if mode.startswith("hdr") else 2250
    put(q, 0x3014, 1, link)
    put(q, 0x3040, 3)
    put(q, 0x302c, *(1100 if hd else 550).to_bytes(2, "little"))
    put(q, 0x3028, *vmax.to_bytes(3, "little"))
    if hd:
        scale = 2 if mode == "bin" else 1
        put(q, 0x3018, 0x14)
        put(q, 0x301b, scale - 1)
        put(q, 0x303e, *(1920 * scale).to_bytes(2, "little"))
        put(q, 0x3046, *(1080 * scale).to_bytes(2, "little"))
    elif mode.startswith("hdr"):
        put(q, 0x301a, 0x10)
        put(q, 0x3023, 3 if mode == "hdr16" else 1, 0 if mode == "hdr16" else 2)
        put(q, 0x36ef, int(mode == "hdr12"))
    elif mode == "raw10":
        put(q, 0x3022, 0, 0)
    for off, value in ((0, 0x1203f), (0x810, 1), (0x81c, 1), (0x1800, 0x3210),
                       (0x1210, 0 if hd else 20 << 16), (0x1224, size - 0x10001), (0x1230, 0x801)):
        w(RX + off, value)
    w(CAP + 0x1010, mask ^ 0x100000)
    w(CAP + 0x100f8, 0x200001)
    w(CAP + 0xf8, 0x10100)
    w(CAP + 0x1000, 1 << 31)
    put(q, 0x3000, 0)
    put(q, 0x3002, 0)
    q.cmd(f"clock_step {FRAME}")
    check(not r(RX + 0x1250), f"{mode}: wrong VI mask accepted")
    w(CAP + 0x1010, mask)
    if hd:
        w(RX + 0x1224, WINDOW)
        w(RX + 0x1210, 20 << 16)
        q.cmd(f"clock_step {FRAME}")
        check(not r(RX + 0x1250), f"{mode}: 4K receiver accepted")
        w(RX + 0x1224, size - 0x10001)
        w(RX + 0x1210, 0)
    if mode.startswith("hdr"):
        put(q, 0x36ef, int(mode != "hdr12"))
        q.cmd(f"clock_step {FRAME}")
        check(not r(RX + 0x1250), f"{mode}: incorrect compression accepted")
        put(q, 0x36ef, int(mode == "hdr12"))
    q.cmd(f"clock_step {FRAME}")
    check(r(RX + 0x1250) == size and r(CAP + 0xf4), f"{mode}: missing frame")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--qemu", default=Path(__file__).resolve().parents[2] /
                        "qemu-src/build/qemu-system-aarch64")
    args = parser.parse_args()
    # The RTSP reader's offline checks. Run from here, so that the CI
    # selector maps a change to them to this test's step.
    subprocess.run([sys.executable, Path(__file__).resolve().parents[2] /
                    "qemu-boot/dv500/test_rtsp.py"], check=True)
    q = QTest(args.qemu, "hi3519dv500,sensor=none")
    try:
        check(transfer(q) is None, "sensor=none acknowledged a probe")
    finally:
        q.close()
    q = QTest(args.qemu, "hi3519dv500,sensor=imx585")
    try:
        test(q)
    finally:
        q.close()
    for mode in ("fast", "hdr12", "hdr16", "raw10", "crop", "bin"):
        q = QTest(args.qemu, "hi3519dv500,sensor=imx585")
        try:
            test_profile(q, mode)
        finally:
            q.close()
        print(f"PASS: {mode} VC0 and negative format checks")
    print("PASS: I2C3 IMX585, VC0, 25/30 Hz, VI/ISP statistics, VPSS DMA and delayed IRQs")


if __name__ == "__main__":
    main()
