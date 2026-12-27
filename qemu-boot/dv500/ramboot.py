#!/usr/bin/env python3
"""Boot a SIP-K585K5 RAM bundle on one DV500 and test its Linux shell."""

import argparse
import asyncio
import hashlib
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import zlib
from collections import Counter
from pathlib import Path

from defib.protocol.hisilicon_cv6xx import HiSiliconCV6xx, parse_cv6xx_boot
from defib.recovery.fit import PROMPT, _until
from defib.transport.socket import SocketTransport
from k585 import ADDRESS, CHIP, FIT, LOADER, READY, SHELL, RamBundle, offline_console, ramboot

HERE = Path(__file__).resolve().parent
BOARD_ID = bytes.fromhex("ce01000400000007d4c0aa")


def check(ok, message):
    if not ok:
        raise RuntimeError(message)


def ordered(log, *markers):
    pos = 0
    for marker in markers:
        start = log.find(marker, pos)
        check(start >= 0, f"Missing or out of order: {marker!r}")
        pos = start + len(marker)


async def fast_boot(link, data, autostart=False):
    """Use the same UART loader, preloading only the large FIT for iteration."""
    proto = HiSiliconCV6xx(require_uart_ddr=True, expected_board_id=7,
                          expected_ddr_mib=1024, ddr_training_wait=0.1)
    hello = await asyncio.wait_for(proto.handshake(link), 10)
    check(hello.success, hello.message)
    result = await proto.send_firmware(link, data.loader)
    check(result.success, result.error)
    check(b"SIP-K585K5" in await _until(link, PROMPT, 30), "Missing SIP-K585K5 U-Boot")
    await link.write(b"bootm 44000000\r")
    banner = await _until(link, READY, 60)
    if not autostart:
        await offline_console(link, banner)
    return banner


async def console(path, data, preload, args):
    link = await SocketTransport.create(path)
    try:
        if args.autostart:
            from autostart import exercise
            if preload:
                banner = await fast_boot(link, data, True)
            else:
                banner = await asyncio.wait_for(ramboot(link, data), args.timeout)
            ordered(banner, b"K585_PREFLIGHT NO_MTD", b"K585-AUTO-V1", b"K585-RAM-READY")
            await exercise(link, SHELL, args.output.resolve(), args)
        elif preload:
            await fast_boot(link, data)
        else:
            # The CLI closed the socket at READY. QEMU kept the boot banner.
            await offline_console(link, (args.output / "uart.bin").read_bytes())
        await link.write(b"cat /etc/os-release /proc/mounts /sys/devices/system/cpu/online\r")
        identity = (await _until(link, SHELL, 10)).replace(b"\r", b"")
        ordered(identity, b"OPENIPC_VERSION=", b"BUILD_PLATFORM=hi3519dv500_ultimate_smtsec-sip-k585k5",
                b"rootfs / rootfs ", b"\n0-1\n")
        # Splitting the marker prevents the echoed command from passing this check.
        await link.write(b"test -s /usr/lib/sensors/libsns_imx585.so && test -s /etc/majestic.yaml "
                         b"&& test ! -e /dev/mtd0 && test ! -e /sys/class/mtd && test ! -e /proc/mtd "
                         b"&& ! command -v fw_setenv && echo CHECK_''OK\r")
        reply = (await _until(link, SHELL, 10)).replace(b"\r", b"")
        check(b"\nCHECK_OK\n" in reply, f"RAM rootfs check failed: {reply!r}")
        if args.autostart == "ok":
            for cmd in (b"cat /tmp/maj.log /proc/umap/mipi_rx",
                        b"cat /proc/umap/vi /proc/umap/isp /proc/umap/vpss /proc/umap/venc",
                        b'cat /proc/interrupts; kill -0 "$p" && echo CAMERA_\'\'ALIVE'):
                await link.write(cmd + b"\r")
                await _until(link, SHELL, 40)
        elif args.camera and not args.autostart:
            from camera import exercise
            await exercise(link, SHELL, args.ipctool, args.output.resolve(),
                           port=args.rtsp_port, seconds=args.duration, serve=args.serve,
                           sip_k585k5=args.sip_k585k5)
    finally:
        await link.close()


def fmc_ops(trace):
    """Decode V100 register transactions and DMA starts, including OOB reads."""
    ops = Counter()
    cmd = addr = None
    for line in trace.splitlines():
        if "memory_region_ops_write" not in line or "name 'hisi-fmc.ctrl'" not in line:
            continue
        entry = re.search(r"addr (0x[\da-f]+) value (0x[\da-f]+) size 4 ", line)
        check(entry, "unexpected FMC trace format")
        reg, val = (int(field, 16) for field in entry.groups())
        if reg == 0x10000024:
            cmd = val & 255
        elif reg == 0x1000002c:
            addr = val
        elif reg == 0x1000003c and val & 1:
            if val & 2:
                ops["status"] += 1
            elif val & 0x80:
                name = {0xff: "reset", 0x9f: "read_id", 0x0f: "get_feature",
                        0x06: "write_enable", 0xd8: "erase", 0x1f: "set_feature"}.get(cmd)
                check(name, f"unknown NAND opcode {cmd}")
                if name in ("get_feature", "set_feature"):
                    name += f"_{addr:02x}"
                ops[name] += 1
            else:
                raise ValueError(f"unknown register operation {val:#x}")
        elif reg == 0x10000068 and val & 1:
            if val & 2:
                ops["program"] += 1
            else:
                ops["read_oob" if val & 0x30 else "read_page"] += 1
    return dict(ops)


def verify_mmio(trace, loader):
    """Match the normal-boot RMW fields against CPU0 writes, in table order."""
    parts = parse_cv6xx_boot(loader)
    start = parts.first_table_offset
    slot = loader[start:start + parts.table_size]
    # U-Boot may identify the NAND. Decoded operations are checked separately.
    stores = iter(re.finditer(r"memory_region_ops_write cpu 0 .*? addr (0x[0-9a-f]+) "
                              r"value (0x[0-9a-f]+) size 4 ", trace))
    count = 0
    for i, record in enumerate(struct.iter_unpack("<4I", slot)):
        addr, val, _, attr = record
        if not any(record):
            break
        if not attr & 4:  # polls and delays have no store
            continue
        shift, width = (attr >> 11) & 31, ((attr >> 3) & 31) + 1
        mask = (1 << width) - 1
        if not count:
            # Skip ROM setup and UART output before the first table entry.
            store = next((m for m in stores if int(m[1], 16) == addr), None)
        else:
            store = next(stores, None)
        check(store and int(store[1], 16) == addr and
              (int(store[2], 16) >> shift) & mask == val & mask,
              f"DDR table entry {i} ({addr:#x}): {store and store.groups()}")
        count += 1
    check(count == 367, f"Unexpected DMEB write count: {count}")
    return count


def verify(out, data, preload):
    uart = (out / "uart.bin").read_bytes()
    # After the boot handoff keep only failure evidence. Streaming GMAC,
    # ISP and timer traces can reach gigabytes on longer runs.
    with (out / "cpu.log").open() as source:
        boot_lines = []
        booted = False
        for line in source:
            if not booted:
                boot_lines.append(line)
                booted = "to EL3 PC 0x40016400" in line
            elif ("hisi-fmc." in line or "Undefined Instruction" in line or
                  "Illegal exception return" in line):
                boot_lines.append(line)
        cpu = "".join(boot_lines)
    events = (out / "qemu.log").read_text()
    transfer = [] if preload else [b"loady 44000000", b"Ready for binary (ymodem)",
                                   f"= {len(data.fit)} Bytes".encode()]
    ordered(uart, b"uart ddr", b"boot table board switch:0x00000007", BOARD_ID,
            b"DDR size: 0x00000400MB", b"Uncompress Ok!", b"U-Boot 2022.10", b"SIP-K585K5",
            *transfer, b"bootm 44000000",
            b"Loading kernel", b"sha256+ OK", b"Loading ramdisk", b"sha256+ OK",
            b"Loading fdt", b"sha256+ OK", b"core0 start ATF", b"BL31: v2.7",
            b"IPC: waiting for kernel", b"Booting Linux", b"PSCIv1.1",
            b"CPU1: Booted secondary processor", b"SMP: Total of 2 processors",
            b"dram=1024", b"osmem=384", b"mmz=anonymous,0,0x58000000,640M",
            b"K585-RAM-READY", SHELL, b"CHECK_OK", SHELL)
    check(uart.count(b"uart ddr") == 1 and uart.count(b"Booting Linux") == 1,
          "Unexpected reboot")
    check(not re.search(rb"Kernel panic|RAM STOP|unsupported request|BL31: no answer", uart),
          "Guest error on UART")
    check(re.search(r"DDR writes=[1-9]\d* PHY starts=[1-9]", events), "No DDR initialization")
    # Use bootm's actual DTB relocation address, which depends on FIT size.
    dtb = int(re.search(rb"Loading Device Tree to ([0-9a-f]+)", uart)[1], 16)
    ack = "cpu0 -> node1 cmd=0xa0 len=0 xor=000000a0"
    ordered(events, "CPU1 release EL3 at 0x4022e00",
            "cpu1 -> node0 cmd=0xa1 len=2 00000000 40010000 xor=400100a3", ack,
            f"cpu1 -> node0 cmd=0xa3 len=4 00000000 40200000 00000000 {dtb:08x} "
            f"xor={0x40200000 ^ dtb ^ 4 ^ 0xa3:08x}", ack,
            "CPU1 power down on WFI", "CPU1 release EL3 at 0x40010124")
    ordered(cpu, "EL3 to AArch64 EL1 PC 0x48700000", "hisi-gzip: decompressed",
            "[Secure Monitor Call] on CPU 1", "to EL3 PC 0x402ec00",
            "EL3 to AArch64 EL1 PC 0x40200000", "[Secure Monitor Call] on CPU 0",
            "to EL3 PC 0x40016400")
    # Demand paging produces normal EL0/EL1 aborts after kernel entry.
    firmware = cpu.partition("EL3 to AArch64 EL1 PC 0x40200000")[0]
    check(not re.search(r"Data Abort|Prefetch Abort", firmware), "Abort before entering Linux")
    check(not re.search(r"Undefined Instruction|Illegal exception return", cpu),
          "Unexpected exception in cpu.log")
    ops = fmc_ops(cpu)
    check(not set(ops) - {"status", "reset", "read_id", "get_feature_b0", "get_feature_a0"},
          f"Unexpected NAND activity during ramboot: {ops}")
    return verify_mmio(cpu, data.loader), ops


def boot(args, out, data, path):
    machine = "hi3519dv500"
    if args.camera:
        machine += ",sensor=none" if args.autostart == "absent" else ",sensor=imx585"
    nic = "none"
    if args.rtsp_port:
        from ethernet import backend
        nic = backend(args.rtsp_port)
        if args.autostart:
            nic += f",hostfwd=tcp:127.0.0.1:{args.http_port}-10.0.2.15:80"
    cmd = [args.qemu, "-M", machine, "-m", "1G", "-smp", "2",
           "-global", "hisi-fmc.flash-type=1", "-global", "hisi-fmc.nand-jedec=0xc21200",
           "-global", "hisi-fmc.nand-oob-size=64",
           "-device", "loader,addr=0x11020018,data=0x38000004,data-len=4",
           "-bios", args.rom, "-no-reboot", "-display", "none", "-nic", nic,
           "-monitor", "none", "-chardev",
           f"socket,id=uart,path={path},server=on,wait=off,logfile=uart.bin",
           "-serial", "chardev:uart"]
    if not args.serve:
        cmd += ["-d", "int,guest_errors,unimp", "-D", "cpu.log",
                "-trace", "enable=memory_region_ops_write"]
    if args.camera and not args.serve:
        cmd += ["-global", "hisi-vedu.dump-dir=."]
    if args.sip_k585k5:
        # Reset values for the board's CRG and pad registers are not modelled.
        # Set them at machine reset, before GSL, never from the guest.
        from camera import K585_COLD
        for addr, value in K585_COLD.items():
            cmd += ["-device", f"loader,addr={addr:#x},data={value:#x},data-len=4"]
    if args.preload_fit:
        fit = str(args.bundle / FIT).replace(",", ",,")
        cmd += ["-device", f"loader,file={fit},addr=0x44000000,force-raw=on"]
    with (out / "qemu.log").open("wb") as log:
        proc = subprocess.Popen(cmd, cwd=out, env=dict(os.environ, HISI_DV500_TRACE="1"),
                                stderr=log, stdout=log)
        try:
            deadline = time.monotonic() + 10
            while not path.exists():
                check(proc.poll() is None and time.monotonic() < deadline, "See qemu.log")
                time.sleep(0.02)
            time.sleep(0.4)  # let the guest enable the PL011 FIFO
            check(proc.poll() is None, "QEMU failed during startup, see qemu.log")
            if not args.preload_fit and not args.autostart:
                subprocess.run([sys.executable, "-m", "defib", "burn", "-c", CHIP,
                                "-f", args.bundle / LOADER, "--fit", args.bundle / FIT,
                                "--fit-addr", hex(ADDRESS), "--fit-ready", READY.decode(),
                                "-p", f"socket://{path}"],
                               timeout=args.timeout, check=True)
                time.sleep(0.3)
            asyncio.run(console(str(path), data, args.preload_fit, args))
            check(proc.poll() is None, "QEMU stopped before console verification")
        finally:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--qemu", type=Path, default=HERE.parents[1] / "qemu-src/build/qemu-system-aarch64")
    parser.add_argument("--rom", type=Path, default=HERE / "dv500-rom.elf")
    parser.add_argument("--bundle", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True, help="new directory for UART and CPU logs")
    parser.add_argument("--preload-fit", action="store_true", help="skip only the YMODEM transfer")
    parser.add_argument("--timeout", type=int, default=1200, help="full defib transfer timeout in seconds")
    parser.add_argument("--camera", action="store_true", help="probe IMX585 and run Majestic 4K25/30")
    parser.add_argument("--sip-k585k5", action="store_true",
                        help="set cold SIP-K585K5 registers, also needed by the automatic FIT offline")
    parser.add_argument("--ipctool", type=Path, help="also transfer and run this local AArch64 ipctool")
    parser.add_argument("--rtsp-port", type=int, help="forward guest RTSP to this localhost TCP port")
    parser.add_argument("--autostart", choices=("ok", "offline", "invalid", "absent"),
                        help="exercise the integrated SIP-K585K5 RAM startup without shell setup")
    parser.add_argument("--http-port", type=int, default=18080, help="localhost HTTP for --autostart")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--duration", type=int, help="host capture seconds (default 60)")
    mode.add_argument("--serve", action="store_true", help="leave Majestic running for a host player")
    args = parser.parse_args()
    if args.autostart:
        if args.serve or args.ipctool or not args.rtsp_port or not 1 <= args.http_port <= 65535:
            parser.error("--autostart needs --rtsp-port, no --serve or --ipctool")
        args.sip_k585k5 = True
    if args.rtsp_port is not None:
        if not 1 <= args.rtsp_port <= 65535:
            parser.error("--rtsp-port must be between 1 and 65535")
        args.camera = True
        if args.duration is None:
            args.duration = 60
        if not 3 <= args.duration <= 3600:
            parser.error("--duration must be between 3 and 3600 seconds")
    elif args.serve or args.duration is not None:
        parser.error("--serve and --duration require --rtsp-port")
    if args.ipctool and not args.camera:
        parser.error("--ipctool requires --camera")
    if args.camera and not args.serve and not shutil.which("ffprobe"):
        parser.error("--camera needs ffprobe to decode and count the HEVC frames")
    args.qemu, args.rom, args.bundle = (p.resolve(strict=True) for p in (args.qemu, args.rom, args.bundle))
    if args.rtsp_port:
        backends = subprocess.run([args.qemu, "-M", "none", "-netdev", "help"],
                                  capture_output=True, text=True, check=True)
        if "user" not in backends.stdout.split():
            parser.error("QEMU needs user networking (reconfigure with --enable-slirp)")
    data = RamBundle.read(args.bundle)
    out = args.output.resolve()
    out.mkdir(parents=True)
    inputs = [args.qemu, args.rom, args.bundle / LOADER, args.bundle / FIT, HERE / "k585.py", Path(__file__)]
    if args.autostart:
        inputs.append(HERE / "autostart.py")
    if args.camera or args.sip_k585k5:
        inputs.append(HERE / "camera.py")
    if args.camera:
        inputs.append(HERE / "rtsp.py")
        if args.rtsp_port:
            inputs.append(HERE / "ethernet.py")
        if args.ipctool:
            inputs.append(args.ipctool)
    hashes = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in inputs}
    start = time.monotonic()
    with tempfile.TemporaryDirectory() as tmp:
        boot(args, out, data, Path(tmp) / "uart")
    if args.serve:
        return
    table_writes, ops = verify(out, data, args.preload_fit)
    for name in ("uart.bin", "qemu.log", "cpu.log"):
        with (out / name).open("rb") as f:
            hashes[name] = hashlib.file_digest(f, "sha256").hexdigest()
    report = {
        "result": "PASS",
        "dmeb_writes_matched": table_writes,
        "fmc_ops": ops,
        "fit_transport": "preloaded" if args.preload_fit else "YMODEM",
        "elapsed_seconds": round(time.monotonic() - start, 2),
        "fit_crc32": f"{zlib.crc32(data.fit):08x}",
        "sha256": hashes,
    }
    if args.autostart:
        report["autostart"] = args.autostart
        if args.autostart != "ok":
            (out / "result.json").write_text(json.dumps(report, indent=2) + "\n")
            print(f"PASS: stopped before MPP and network ({args.autostart})")
            return
        uart = (out / "uart.bin").read_text(errors="replace")
        registers = re.findall(r"^K585_REG (\w+) ((?:0x\w+ ){5}0x\w+)$", uart, re.M)
        from camera import K585_COLD, K585_READY
        board = {"synthetic_reset": True}
        for stage, values in registers:
            expected = K585_COLD if stage == "cold" else K585_READY
            board[stage] = dict(zip(map(hex, expected), values.split()))
            for addr, value in expected.items():
                if stage != "majestic" or addr != 0x11018460:
                    check(int(board[stage][hex(addr)], 16) == value, f"{stage}: {addr:#x}")
        check(len(registers) == 5 and len(board) == 6, "incomplete board evidence")
        (out / "board.json").write_text(json.dumps(board, indent=2) + "\n")
    if args.camera:
        from camera import verify_camera
        report["camera"] = verify_camera(out, args.ipctool, external=bool(args.rtsp_port),
                                         autostart=bool(args.autostart),
                                         fps=30 if b"OpenIPC IMX585 4K30 " in data.fit else 25)
        if args.sip_k585k5:
            report["camera"]["board"] = json.loads((out / "board.json").read_text())
        if args.rtsp_port:
            stats = json.loads((out / "ethernet.json").read_text())
            check(stats["frames"] == report["camera"]["rtp"]["timestamps"],
                  "Host frame count mismatch")
            report["ethernet"] = stats
            for name in ("rtsp.bin", "timing.csv"):
                with (out / name).open("rb") as f:
                    hashes[name] = hashlib.file_digest(f, "sha256").hexdigest()
    (out / "result.json").write_text(json.dumps(report, indent=2) + "\n")
    print(f"PASS: GSL -> U-Boot -> BL31 -> Linux SMP -> OpenIPC shell ({report['fit_transport']})")

    if args.camera:
        cam = report["camera"]
        print(f"PASS: IMX585 -> VC0 RAW12 -> ISP -> VPSS -> Majestic H.265 4K{cam['requested_fps']} "
              f"({cam['stream']['nb_read_frames']} frames, VPSS {cam['vpss_reported_fps']} fps)")


    if args.rtsp_port:
        print(f"PASS: eth0 -> host RTSP/TCP {stats['host_fps']} fps over {stats['span_s']} s, "
              f"max arrival gap {stats['arrival']['max_ms']} ms")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130)
