#!/usr/bin/env python3
"""HiBVT I2C, IMX585 and DV500 single-VC and DOL2 capture. No guest files."""
import argparse
import struct
from pathlib import Path

from qtest_harness import QTest

RX, CAP, PROC, VPSS = 0x173c0000, 0x17400000, 0x17800000, 0x17900000
TICK = 42  # Upper bound in ns for one 24 MHz tick, rounded up
FRAME = 40_000_000    # 25 Hz in virtual nanoseconds
FRAME30 = 33_333_334  # 800,000 ticks at 24 MHz, rounded up to ns
ID = 0x5a1d
SIZE = 2160 << 16 | 3840
WINDOW = SIZE - 0x10001
FE, BE, Y, VU = 0x44000000, 0x44010000, 0x45000000, 0x46000000


def check(ok, what):
    if not ok:
        raise RuntimeError(what)


def test_sys_counter(q):
    # Three ticks per 125 ns. Check the first and third ticks and the
    # high word after 180 seconds (the low word wraps at about 179 s).
    for ns, ticks in ((TICK - 1, 0), (TICK, 1), (124, 2), (125, 3),
                      (180_000_000_000, 4_320_000_000)):
        q.cmd(f"clock_set {ns}")
        q.writel(0x1102104c, 0xc3)
        count = q.readl(0x11021050) | (q.readl(0x11021054) << 32)
        check(count == ticks, f"SYS counter: expected {ticks}, got {count}")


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


def configure_linear(q, vmax, shr):
    r, w = q.readl, q.writel
    put(q, 0x3014, 1, 4)
    put(q, 0x3040, 3)
    put(q, 0x302c, 0x4c, 4)
    put(q, 0x3028, *vmax.to_bytes(3, "little"))
    put(q, 0x3050, *shr.to_bytes(3, "little"))
    check(get(q, 0x3028, 3) == vmax.to_bytes(3, "little"), "VMAX readback")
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
    configure_linear(q, 2700, 8)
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
    check(timestamp(0x11021050) == first + 120_000, "local time snapshot")
    step(FRAME - 5_000_000)
    check(timestamp(0x11021058) == first + 960_000, "VI timestamp did not advance")
    check(timestamp(0x11021050) == first + 120_000, "local snapshot changed")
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
    step(FRAME30 - 1)
    check(not r(CAP + 0xf4), "early frame after VMAX change")
    check(r(VPSS + 0x3a0) == 0x401, "preceding VPSS completion")
    w(VPSS + 0x3a0, 0xffffffff)
    w(VPSS + 0x10, 3)
    step(1)
    check(r(CAP + 0xf4), "30 Hz frame missing")
    # B040 stops VPSS before it drains VI. VIPROC still delivers the
    # last channel interrupts while the sensor and VI port are running.
    w(VPSS, 0)
    clear()
    for _ in range(2):
        step()  # Each of these two steps crosses one 30 Hz frame boundary.
        check(r(CAP + 0xf4) == 0x10100, "capture stalled without VPSS")
        check(r(PROC + 0x364) == 0x400, "VIPROC stalled without VPSS")
        check(not r(VPSS + 0x3a0), "stopped VPSS received another frame")
        clear()
    put(q, 0x3000, 1)
    step()
    check(not (r(CAP + 0xf4) | r(PROC + 0x364)), "capture continued in standby")


def test_conversion_gain(q):
    """Measure linear gain on the FE histogram at a fixed 500-line exposure."""
    w = q.writel
    configure_linear(q, 2250, 2250 - 500)
    w(CAP + 0x1000, 1 << 31)
    put(q, 0x3000, 0)
    put(q, 0x3002, 0)

    def mean(code, hcg):
        put(q, 0x306c, code, 0)
        put(q, 0x3030, hcg)
        for _ in range(3):  # allow the new registers to reach the statistics
            q.cmd(f"clock_step {800_000 * TICK}")
            check(q.readl(CAP + 0x100f0), "missing IMX585 frame")
            w(CAP + 0x100f0, 0xffffffff)
            w(CAP + 0x200f0, 0xffffffff)
        hist = struct.unpack("<1024I", q.read(FE, 4096))
        check(sum(hist) == 3840 * 2160 // 4 and not hist[-1], "invalid FE histogram")
        return sum(i * n for i, n in enumerate(hist)) / sum(hist)

    # Linear AUTO enters HCG at index 64 and exits below 51.
    before, after = mean(63, 0), mean(13, 1)
    check(1.02 * before < after < 1.05 * before, f"HCG entry: {before} -> {after}")
    before, after = mean(0, 1), mean(50, 0)
    check(0.95 * before < after < 0.98 * before, f"HCG exit: {before} -> {after}")


def test_profile(q, mode):
    """Validate receiver and sensor pairing with a fresh VC0 per case."""
    w, r = q.writel, q.readl
    hd = mode.startswith(("crop", "bin"))
    binned = mode.startswith("bin")
    y = 10 if binned else 20
    slow = hd and not mode.endswith("60")
    raw10 = mode in ("raw10", "raw10-fast")
    size = (1080 << 16 | 1920) if hd else SIZE
    mask = 0xffc00000 if raw10 else (0xffff0000 if mode == "hdr16" else 0xfff00000)
    link = 3 if raw10 else (4 if slow else 2)
    vmax = 4500 if mode.startswith("hdr") else 2250
    put(q, 0x3014, 1, link)
    put(q, 0x3040, 3)
    put(q, 0x302c, *(1100 if slow or mode == "raw10" else 550).to_bytes(2, "little"))
    put(q, 0x3028, *vmax.to_bytes(3, "little"))
    if hd:
        scale = 2 if binned else 1
        put(q, 0x3018, 0x14)
        put(q, 0x301b, scale - 1)
        put(q, 0x303e, *(1920 * scale).to_bytes(2, "little"))
        put(q, 0x3046, *(1080 * scale).to_bytes(2, "little"))
    elif mode.startswith("hdr"):
        put(q, 0x301a, 0x10)
        put(q, 0x3023, 3 if mode == "hdr16" else 1, 2)
        put(q, 0x36ef, int(mode == "hdr12"))
    elif raw10:
        put(q, 0x3022, 0, 0)
    for off, value in ((0, 0x1203f), (0x810, 1), (0x81c, 1), (0x1800, 0x3210),
                       (0x1210, y << 16), (0x1224, size - 0x10001), (0x1230, 0x801)):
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
        w(RX + 0x1210, y << 16 | 1)
        q.cmd(f"clock_step {FRAME}")
        check(not r(RX + 0x1250), f"{mode}: bad X offset accepted")
        w(RX + 0x1210, y << 16)
        # Without DT 0x37 the offset eats into the active rows. The
        # receiver detects a short frame but it cannot feed the ISP.
        for ctrl, dt, bits in ((0, 0x2c2c372c, 0x2222),
                               (0x100, 0x2c2c2c2c, 0x2222),
                               (0x100, 0x2c2c372c, 0x2212)):
            w(RX + 0x1100, bits)
            w(RX + 0x1104, dt)
            w(RX + 0x1108, ctrl)
            q.cmd(f"clock_step {FRAME}")
            check(r(RX + 0x1250) == size - (y << 16) and not r(CAP + 0xf4),
                  f"{mode}: missing OB rows did not shorten the frame")
        # Move DT 0x37 to another slot. A crop beyond the transmitted
        # black rows must still shorten the image, even with DT enabled.
        w(RX + 0x1100, 0x2222)
        w(RX + 0x1104, 0x372c2c2c)
        w(RX + 0x1210, (y + 2) << 16)
        q.cmd(f"clock_step {FRAME}")
        check(r(RX + 0x1250) == size - (2 << 16) and not r(CAP + 0xf4),
              f"{mode}: incorrect optical black height")
        w(RX + 0x1210, y << 16)
    if mode.startswith("hdr"):
        put(q, 0x3030, 1)
        q.cmd(f"clock_step {FRAME}")
        check(not r(RX + 0x1250), f"{mode}: linear FDG_SEL0 accepted")
        put(q, 0x3030, 0)
        put(q, 0x36ef, int(mode != "hdr12"))
        q.cmd(f"clock_step {FRAME}")
        check(not r(RX + 0x1250), f"{mode}: incorrect compression accepted")
        put(q, 0x36ef, int(mode == "hdr12"))
        put(q, 0x3024, 0)
        q.cmd(f"clock_step {FRAME}")
        check(not r(RX + 0x1250), f"{mode}: uncombined gains accepted as one VC")
        put(q, 0x3024, 2)
    q.cmd(f"clock_step {FRAME}")
    check(r(RX + 0x1250) == size and r(CAP + 0xf4), f"{mode}: missing frame")
    if hd:
        # Without the optical-black skip, the board still receives frames.
        w(RX + 0x1108, 0)
        w(RX + 0x1210, 0)
        first = r(0x11021058)
        q.cmd(f"clock_step {FRAME}")
        check(r(0x11021058) != first, f"{mode}: uncropped capture stopped")


def configure_dol2(q):
    r, w = q.readl, q.writel
    short, long = 0x58000000, 0x59000000

    def channel(pipe, base):
        ch = CAP + 0x10000 + pipe * 0x1000
        w(ch + 0x80, 0xc437c00c if pipe else 0xc000000c)
        w(ch + 0x84, WINDOW)
        w(ch + 0x94, base)
        w(ch + 0xa0, 5760)
        w(ch + 0xf8, 0x200001)
        w(ch, 1 << 31)

    put(q, 0x3014, 1, 2)
    put(q, 0x301a, 1, 0, 0)
    put(q, 0x301e, 1)
    put(q, 0x3040, 3)
    put(q, 0x302c, 0x26, 2)
    put(q, 0x3028, 0x94, 17, 0)
    put(q, 0x3050, 0x94, 1, 0)  # 4500 - 4096
    put(q, 0x3054, 22, 0, 0)    # 278 - 256
    put(q, 0x3060, 22, 1, 0)
    for off, value in ((0, 0x1203f), (0x810, 1), (0x81c, 1), (0x1800, 0x3210),
                       (0x1210, 20 << 16), (0x1224, WINDOW), (0x1230, 0x801)):
        w(RX + off, value)
    w(CAP + 0x1010, 0xfff00000)
    w(CAP + 0x10a4, 4)  # two line-interleaved IDs on port 0
    w(CAP + 0xf8, 0x10300)
    w(CAP + 0x200f8, 0x128)
    channel(0, short)
    channel(1, long)
    w(CAP + 0x10208, FE)
    w(CAP + 0x11208, FE + 4096)
    w(CAP + 0x1000, 1 << 31)
    put(q, 0x3000, 0)
    put(q, 0x3002, 0)
    return short, long


def test_dol2_phase(q, phase):
    # At 41 ns the first frame used to gain a tick. At 82 ns the old
    # first VC0 fell at 41 ns modulo 125, skewing both following events.
    q.cmd(f"clock_set {phase}")
    configure_dol2(q)
    q.writel(RX + 0x1214, 20 << 16)
    q.cmd(f"clock_step {FRAME30}")
    start = q.readl(0x11021060)
    q.cmd(f"clock_step {FRAME30}")
    first = start - phase * 3 // 125
    offset = q.readl(0x11021058) - start
    period = q.readl(0x11021060) - start
    check((first, offset, period) == (800_000, 49_244, 800_000),
          f"DOL2 at {phase} ns: first={first}, offset={offset}, period={period}")


def test_dol2(q):
    r, w = q.readl, q.writel
    short, long = configure_dol2(q)
    period = 800_000
    delay = 49_244  # (RHS1 - 1) * HMAX at 74.25 MHz, in 24 MHz ticks
    tick = 0

    def step(ticks=period, *, early=False):
        nonlocal tick
        tick += ticks
        # Three counter ticks per 125 ns. Round only the absolute deadline.
        ns = (tick * 125 + 2) // 3
        q.cmd(f"clock_set {ns - 1 if early else ns}")

    w(RX + 0x1254, SIZE)
    check(not r(RX + 0x1254), "writable size counter")
    for reg, bad, good in ((0x3024, 2, 0), (0x3030, 1, 0),
                           (0x3055, 1, 0), (0x3060, 23, 22)):
        put(q, reg, bad)
        step()
        check(not r(RX + 0x1250), f"invalid DOL2 register {reg:#x}")
        put(q, reg, good)

    step()
    step(delay)
    check(r(RX + 0x1250) == SIZE and not r(RX + 0x1254) and not r(CAP + 0xf4),
          "missing VC1 crop should only admit VC0")
    w(RX + 0x1214, 20 << 16)
    step(period - delay)
    start = r(0x11021060)
    step(delay, early=True)
    check(start and not r(0x11021058), "early short exposure")
    q.cmd("clock_step 1")
    check(r(RX + 0x1250) == r(RX + 0x1254) == SIZE, "DOL2 VC dimensions")
    check(r(0x11021058) - start == 49_244, "DOL2 PTS offset")
    check(r(CAP + 0x100f0) == r(CAP + 0x110f0) == 3, "duplicate WCH start")
    check(r(CAP + 0xf4) == 0x10300, "missing WCH or ISP")
    w(CAP + 0x110f8, 0)
    check(r(CAP + 0xf4) == 0x10100, "WCH1 mask")
    w(CAP + 0x110f8, 0x200001)
    w(CAP + 0x100f0, 0xffffffff)
    w(CAP + 0x200f0, 0xffffffff)
    check(r(CAP + 0xf4) == 0x200, "WCH0 acknowledged WCH1")
    w(CAP + 0x110f0, 0xffffffff)
    check(not r(CAP + 0xf4), "WCH1 W1C")
    step(period - delay)
    check(r(0x11021060) - start == 800_000, "DOL2 frame period")
    step(delay)
    hist = [struct.unpack("<1024I", q.read(FE + i * 4096, 4096)) for i in (0, 1)]
    check(all(sum(h) == 3840 * 2160 // 4 for h in hist), "missing FE statistics")
    check(not any(hist[0][64:]) and any(hist[1][64:]), "swapped FE statistics")
    for offset in (0, 5760, 5760 * 2160 - 3):
        a = int.from_bytes(q.read(short + offset, 3), "little")
        b = int.from_bytes(q.read(long + offset, 3), "little")
        for shift in (0, 12):
            x, y = (a >> shift) & 4095, (b >> shift) & 4095
            check(x == y // 16, "DOL2 RAW12 exposure ratio")
    check(r(long) and r(short), "empty DOL2 dump")

    # RX still sees both VCs when the VI port expects only one ID.
    # Vary CMUX independently, as with ss_mpi_vi_set_pipe_vc_number.
    for mux in (0x11, 0x12):
        w(CAP + 0x54, mux)
        w(CAP + 0x10a4, 0)
        w(long, 0xdeadbeef)
        for _ in range(2):
            w(CAP + 0x110f0, 0xffffffff)
            w(CAP + 0x100f0, 0xffffffff)
            step(period - delay)
            step(delay)
            check(r(RX + 0x1254) == SIZE and r(CAP + 0x100f0) == 3,
                  "missing VC1 or primary completion")
            check(r(CAP + 0x110f0) == 1 and r(long) == 0xdeadbeef,
                  "single-ID port completed the second exposure")
        w(CAP + 0x10a4, 4)
        step(period - delay)
        step(delay)
        check(r(CAP + 0x110f0) == 3 and r(long) != 0xdeadbeef,
              "dual-ID capture did not recover")

    # Overexpose the white end of the chart. The first four patches clip
    # in the long RAW, while the short one can still tell them apart.
    put(q, 0x306c, 60, 0)
    step(period - delay)
    step(delay)
    w(PROC + 0x780, BE)
    w(PROC + 0x26000, 0x02000010)
    w(PROC + 0x2606c, 0x0f0f0bb8)
    for off, value in ((0x44c, WINDOW), (0x450, 0x81400000), (0x468, Y),
                       (0x470, VU), (0x488, 0x0f000f00), (0x10, 3),
                       (0xf8, 0x11e01), (0, 0x80600000)):
        w(VPSS + off, value)

    # The wait for VPSS is part of the frame period. Adding it to every
    # period eventually crosses the next VC0 deadline with VPSS still busy.
    elapsed = 0

    def picture(enable):
        nonlocal elapsed
        w(PROC + 0x20, 1 << 12 if enable else 0)
        step(period - delay - elapsed)
        step(delay)
        for reg in (0x100f0, 0x110f0, 0x200f0):
            w(CAP + reg, 0xffffffff)
        elapsed = period // 4
        step(elapsed)
        check(r(VPSS + 0x3a0) == 0x401, "VPSS did not deliver the pair")
        w(VPSS + 0x3a0, 0xffffffff)
        w(VPSS + 0x10, 3)
        row = q.read(Y + 3840 * 256, 3840)
        return row[240::480]

    picture(False)  # prime the statistics addresses
    clipped = picture(False)
    raw = [q.read(addr, 5760) for addr in (short, long)]
    fe = q.read(FE, 8192)
    be = q.read(BE, 4096)
    merged = picture(True)
    check(clipped[:4] == bytes([235] * 4), "long exposure did not clip")
    check(235 > merged[0] > merged[1] > merged[2] > merged[3] and
          merged[-2:] == clipped[-2:],
          "missing highlight detail or changed shadows")
    check(fe == q.read(FE, 8192) and be != q.read(BE, 4096), "FE/BE fusion")
    check(raw == [q.read(addr, 5760) for addr in (short, long)], "merged pipe dump")
    # Disable the transition below saturation without touching either
    # exposure. The clipped patches should be indistinguishable again.
    w(PROC + 0x2606c, 0x0fff0fff)
    flat = picture(True)
    check(len(set(flat[:4])) == 1, "WDR ignored fusion thresholds")
    w(PROC + 0x26060, 0x0f0f0bb8)
    w(PROC + 0x26000, 0)
    check(picture(True) == merged, "WDR ignored the weight register")
    w(CAP + 0x10a4, 0)
    check(picture(True) == clipped, "WDR merged an incomplete capture")
    w(CAP + 0x10a4, 4)
    check(picture(True) == merged, "WDR did not recover with a complete pair")
    check(picture(False) == clipped, "stale WDR frame after bypass")
    w(VPSS, 0)

    # Change the pitch and move the buffer. Padding is not image data.
    base = 0x50000000
    w(CAP + 0x10094, base)
    w(CAP + 0x100a0, 5888)
    w(base + 5760, 0xaabbccdd)
    step(period - delay - elapsed)
    step(delay)
    check(q.read(base, 5760) == raw[0] and r(base + 5760) == 0xaabbccdd and
          r(base + 5888) == r(short + 5760), "WCH pitch or base ignored")
    w(CAP + 0x10094, short)

    # Reject a bad stride and a descriptor crossing the top of RAM.
    w(short, 0x12345678)
    w(CAP + 0x100a0, 5759)
    w(0x7ffff000, 0x87654321)
    w(CAP + 0x11094, 0x7ffff000)
    step(period - delay)
    step(delay)
    check(r(short) == 0x12345678 and r(0x7ffff000) == 0x87654321, "unsafe DMA")

    # The online path must keep both timestamps until the last WCH ack.
    w(VPSS + 0xf8, 0x11e01)
    w(VPSS, 0x80600000)
    step(period - delay)
    step(delay)
    w(CAP + 0x100f0, 0xffffffff)
    held = (r(0x11021058), r(0x11021060))
    step(period)
    check(held == (r(0x11021058), r(0x11021060)), "unacked WCH1 lost its pair")
    check(not r(VPSS + 0x3a0), "VPSS started before WCH1 ack")
    w(VPSS, 0)
    w(CAP + 0x110f0, 0xffffffff)

    # Move RHS1 and SHR1 together. Only the VC start offset changes.
    put(q, 0x3060, 26, 1, 0)  # RHS1 = 282
    put(q, 0x3054, 26, 0, 0)
    step(period)
    step(49_956)
    check(r(0x11021058) - r(0x11021060) == 49_956, "fixed VC1 offset")
    w(CAP + 0x110f0, 0xffffffff)

    # A subsequent single-VC frame must not report the old second VC.
    put(q, 0x301a, 0)
    last = r(0x11021060)
    step(period)
    check(r(RX + 0x1250) == SIZE and not r(RX + 0x1254), "stale VC1 size")
    check(r(0x11021060) == last and not r(CAP + 0x110f0), "stale pipe 1")

    # A new VI session must program the port and its WCHs from scratch.
    w(0x11019140, 0x6030)
    check(r(CAP + 0x10a4) == 4, "clock enable reset capture")
    w(0x11019140, 0x6031)
    w(0x11019140, 0x6030)
    check(not r(CAP + 0x10a4) and not r(CAP + 0x11080) and
          not r(CAP + 0x100f0), "PPC reset kept the old WDR configuration")
    check(r(CAP + 0xf4) == 0x10000, "PPC reset changed the pending FE IRQ")
    check(r(PROC + 0x2606c) == 0x0fff0fff, "PPC reset changed BE state")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--qemu", default=Path(__file__).resolve().parents[2] /
                        "qemu-src/build/qemu-system-aarch64")
    args = parser.parse_args()
    q = QTest(args.qemu, "hi3519dv500,sensor=none")
    try:
        check(transfer(q) is None, "sensor=none acknowledged a probe")
        test_sys_counter(q)
    finally:
        q.close()
    q = QTest(args.qemu, "hi3519dv500,sensor=imx585")
    try:
        test(q)
    finally:
        q.close()
    q = QTest(args.qemu, "hi3519dv500,sensor=imx585")
    try:
        test_conversion_gain(q)
    finally:
        q.close()
    print("PASS: IMX585 linear gain across HCG entry and exit")
    q = QTest(args.qemu, "hi3519dv500,sensor=imx585", ["-m", "1G"])
    try:
        test_dol2(q)
    finally:
        q.close()
    for phase in (41, 82):
        q = QTest(args.qemu, "hi3519dv500,sensor=imx585", ["-m", "1G"])
        try:
            test_dol2_phase(q, phase)
        finally:
            q.close()
    print("PASS: DOL2 frame and short exposure timing at a fractional tick")
    print("PASS: DOL2 VC0/VC1, paired RAW12, PTS, WCH IRQs and WDR fusion/bypass")
    for mode in ("fast", "hdr12", "hdr16", "raw10", "raw10-fast",
                 "crop", "bin", "crop60", "bin60"):
        q = QTest(args.qemu, "hi3519dv500,sensor=imx585")
        try:
            test_profile(q, mode)
        finally:
            q.close()
        print(f"PASS: {mode} VC0 and negative format checks")
    print("PASS: I2C3 IMX585, VC0, 25/30 Hz, VI/ISP statistics, VPSS DMA and delayed IRQs")


if __name__ == "__main__":
    main()
