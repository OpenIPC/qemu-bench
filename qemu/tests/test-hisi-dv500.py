#!/usr/bin/env python3
"""Hi3519DV500 EL3 boot peripherals. No vendor images or defib required."""
import argparse
import binascii
import socket
import hashlib
import struct
import subprocess
import tempfile
import time
from pathlib import Path

from qtest_harness import QTest


def check(ok, message):
    if not ok:
        raise RuntimeError(message)


def test_spi_gpio_irqs(qemu, machine):
    # GICD_ISPENDR1 starts at SPI 0, after the 32 private interrupts.
    pending = 0x12400204

    def check_irq(mask, enable, spi, name):
        reg = pending + 4 * (spi // 32)
        vm.writel(mask, enable)
        value = vm.readl(reg)
        check(value == 1 << (spi % 32),
              f"{machine} {name}: expected SPI {spi}, pending {value:#x}")
        vm.writel(mask, 0)
        check(vm.readl(reg) == 0, f"{machine} {name}: still pending after masking")

    vm = QTest(qemu, machine)
    try:
        for i in range(2):
            # Unmask TX while the SPI FIFO is empty.
            check_irq(0x11070014 + i * 0x1000, 8, 26 + i, f"SPI{i}")
        for i in range(11):
            base = 0x11090000 + i * 0x1000
            vm.writel(base + 0x404, 2)  # pin 1, active low level
            check_irq(base + 0x410, 2, 32 + i, f"GPIO{i}")
    finally:
        vm.close()
    print(f"PASS: {machine} SPI and GPIO interrupt routing")


def test_device(qemu, rom, mib):
    vm = QTest(qemu, "hi3519dv500", ["-bios", rom, "-m", f"{mib}M", "-smp", "2"])
    try:
        read, write = vm.readl, vm.writel
        check(read(0x11020018) >> 27 & 7 == 7, "board switch")
        check(read(0x101e0120) == 0x220101, "DV500 version")
        check(read(0x1101204c) == 3, "CPU1 should be held in reset")
        write(0x11024204, 0x10004049)
        check(read(0x11024204) == 0x10004049, "CPU1 reset vector")

        # GSL must be able to distinguish the two memory configurations.
        write(0x40010000, 0x1234)
        write(0x60010000, 0x9876)
        value = 0x1234 if mib == 1024 else 0x9876
        check(read(0x40010000) == read(0x80010000) == read(0xc0010000) == value, "DDR wrap")
        for addr in (0x1027201c, 0x173c0164, 0x173c0364):
            write(addr, 0xc000000)
            check(read(addr) == 0xc000000, f"DMEB register {addr:#x}")
        write(0x11150004, 0x1235)
        check(read(0x11150004) == 0x1234, "DDR PHY INIT_EN")
        for dmc in (0x11148000, 0x11149000):
            for state in (1, 2):
                write(dmc, state)
                check(read(dmc + 0x294) & 1 == state & 1, "self refresh")
        for clk, req, status in [(0x11012040, 0x2600, 0x406), (0x11012280, 0x3110, 0x300)]:
            check(read(clk + 4) == 0, "unexpected clock acknowledgment")
            write(clk, req)
            check(read(clk + 4) == status, "clock acknowledgment")

        ipc = 0x1103e000
        # The device must never fake a boot acknowledgement on behalf of CPU0.
        words = [0xa1, 2, 0, 0x40010000] + [0] * 11 + [0x400100a3]
        for i, word in enumerate(words):
            write(ipc + 0x20 + i * 4, word)
        write(ipc, 0)
        check(read(ipc + 8) == 1, "SET node0, no auto-ACK")
        for i, word in enumerate(words):
            check(read(ipc + 0x20 + i * 4) == word, f"mailbox word {i}")
        write(ipc + 8, 0)
        write(ipc, 1)
        check(read(ipc + 8) == 3, "independent pending nodes, read-only status")
        write(ipc + 4, 0)
        check(read(ipc + 8) == 2, "CLEAR node0")
        write(ipc + 4, 1)
        write(ipc, 0xffffffff)
        check(not read(ipc + 8), "CLEAR node1 and ignore invalid index")

        payload = bytes(range(224))
        vm.write(0x11120030, payload)
        write(0x10000, 1)
        digest = b"".join(struct.pack("<I", read(0x10004 + i)) for i in range(0, 32, 4))
        check(digest == hashlib.sha256(payload).digest(), "LPDS checksum")
    finally:
        vm.close()
    print(f"PASS: DV500 ROM peripherals and DDR aliases ({mib} MiB)")


def test_nand(qemu, rom, image):
    """The same primary SPI NAND is visible through the boot window and FMC."""
    with image.open("wb") as stream:
        stream.write(b"NAND")
        stream.truncate(128 << 20)
    opts = ["-bios", rom, "-m", "1G", "-smp", "2"]
    device = ["-global", f"hisi-fmc.flash-file={image}",
              "-global", "hisi-fmc.flash-type=1"]
    for machine, extra in ((f"hi3519dv500,flash-file={image}", []),
                           ("hi3519dv500", device)):
        vm = QTest(qemu, machine, opts + extra)
        try:
            check(vm.readl(0x11020018) == 0x38000004, "NAND strap, board switch 7")
            check(vm.readl(0x1102031c) == 0x96a54b78, "GSL flash channel")
            check(vm.readl(0x0f000000) == int.from_bytes(b"NAND", "little"), "boot window")
        finally:
            vm.close()
    # A second flash device is still refused.
    result = subprocess.run([qemu, "-M", "hi3519dv500", "-display", "none",
                             "-nodefaults", *opts, *device,
                             "-global", f"hisi-fmc.nand-file={image}"],
                            timeout=5, capture_output=True)
    check(result.returncode == 1 and b"-bios requires" in result.stderr,
          f"secondary flash accepted: {result.stderr!r}")
    print("PASS: DV500 SPI NAND straps, GSL channel and boot window")


def test_boot_oob(qemu, rom, image, width):
    """Boot skips consecutive rejects. Normal reads keep physical addressing."""
    block, base = 0x20000, 0x0f000000
    spare = image.with_suffix(".oob")
    oob = bytearray(b"\xff" * ((128 << 20) // 2048 * width))
    with image.open("wb") as data:
        data.truncate(128 << 20)
        for i in range(17):
            data.seek(i * block + 0x120)
            data.write(struct.pack("<I", 0x100 + i))
    for i in (1, 2, 3, 4, 5, 10, 16):
        for page in (0, 63):
            pos = (i * 64 + page) * width
            # Blocks 1/2 lack EB on one page. Blocks 3/4 have BB set.
            if (i, page) not in ((1, 0), (2, 63)):
                oob[pos + 30:pos + 32] = b"\0\0"
            if (i, page) in ((3, 0), (4, 63)):
                oob[pos] = 0
    spare.write_bytes(oob)
    opts = ["-bios", rom, "-m", "1G", "-smp", "2",
            "-global", f"hisi-fmc.nand-oob-size={width}",
            "-global", f"hisi-fmc.nand-boot-oob={spare}"]
    vm = QTest(qemu, f"hi3519dv500,flash-file={image}", opts)
    try:
        for i, value in enumerate((0x100, 0x105, 0x10a, 0xffffffff)):
            check(vm.readl(base + i * block + 0x120) == value, f"boot block {i}")
        vm.writel(0x10000000, 3)  # NAND, normal mode
        check(vm.readl(base + block + 0x120) == 0x101, "normal physical block")
    finally:
        vm.close()
    spare.write_bytes(oob[:-1])
    result = subprocess.run([qemu, "-M", f"hi3519dv500,flash-file={image}",
                             "-display", "none", "-nodefaults", *opts],
                            timeout=5, capture_output=True)
    check(result.returncode == 1 and f"expected {len(oob)} OOB bytes".encode() in result.stderr,
          "invalid OOB size must fail at realize")
    print(f"PASS: DV500 HiFMC NAND 2K+{width} boot marks, skip limit and normal mode")


def test_uart(qemu, rom, path):
    """The guest ROM must reject a damaged DATA frame before entering GSL."""
    cmd = [qemu, "-M", "hi3519dv500", "-bios", rom, "-m", "1G", "-smp", "2",
           "-display", "none", "-nic", "none", "-monitor", "none",
           "-serial", f"unix:{path},server=on,wait=off", "-no-reboot"]
    with subprocess.Popen(cmd, stderr=subprocess.PIPE) as vm, socket.socket(socket.AF_UNIX) as uart:
        def receive(marker):
            buf = bytearray()
            while marker not in buf:
                chunk = uart.recv(256)
                check(chunk and len(buf) < 4096, f"Unexpected UART output {buf!r}")
                buf.extend(chunk)
            return bytes(buf)

        try:
            deadline = time.monotonic() + 10
            while not path.exists():
                check(vm.poll() is None and time.monotonic() < deadline, "No UART socket")
                time.sleep(0.02)
            time.sleep(0.4)
            uart.settimeout(5)
            uart.connect(str(path))
            hello = bytes.fromhex("efbeadde1200f00f00c2010008010009")
            uart.sendall(hello + struct.pack("<H", binascii.crc_hqx(hello, 0)))
            receive(b"uart ddr\r\n")
            head = bytes.fromhex("fe00ff01") + struct.pack(">II", 64, 0x04021a00)
            uart.sendall(head + struct.pack(">H", binascii.crc_hqx(head, 0)))
            check(receive(b"\xaa") == b"\xaa", "No HEAD ACK")
            frame = bytes.fromhex("da01fe") + bytes(64)
            uart.sendall(frame + struct.pack(">H", binascii.crc_hqx(frame, 0) ^ 1))
            check(b"\xaa" not in receive(b"DV500 ROM: unsupported request"), "Bad CRC accepted")
        finally:
            vm.kill()
    print("PASS: UART handshake, HEAD ACK and damaged DATA rejection")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--qemu", type=Path, default=Path(__file__).resolve().parents[2] /
                        "qemu-src/build/qemu-system-aarch64")
    parser.add_argument("--rom", type=Path, help="also test the built development ROM over UART")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        # ELF64 with a single 'b .' at zero. qtest never executes it.
        rom = Path(tmp) / "empty.elf"
        rom.write_bytes(struct.pack("<16sHHIQQQIHHHHHH", b"\x7fELF\2\1\1", 2, 183, 1,
                                    0, 64, 0, 0, 64, 56, 1, 0, 0, 0) +
                        struct.pack("<IIQQQQQQI", 1, 5, 120, 0, 0, 4, 4, 4, 0x14000000))
        for machine in ("hi3519dv500", "hi3516dv500"):
            test_spi_gpio_irqs(args.qemu, machine)
        for mib in (512, 1024):
            test_device(args.qemu, rom, mib)
        test_nand(args.qemu, rom, Path(tmp) / "nand.bin")
        for width in (64, 128):
            test_boot_oob(args.qemu, rom, Path(tmp) / "nand.bin", width)
        for opts in (["-smp", "1"], ["-kernel", rom], ["-cpu", "cortex-a53"],
                     ["-machine", f"flash-file={rom}"]):
            result = subprocess.run([args.qemu, "-M", "hi3519dv500", "-bios", rom,
                                     "-display", "none", "-nodefaults", *opts],
                                    timeout=5, capture_output=True)
            check(result.returncode == 1 and b"hi3519dv500: -bios requires" in result.stderr,
                  f"bad diagnostic for {opts}: {result.stderr!r}")
        print("PASS: incompatible boot options rejected")
        if args.rom:
            test_uart(args.qemu, args.rom, Path(tmp) / "uart")


if __name__ == "__main__":
    main()
