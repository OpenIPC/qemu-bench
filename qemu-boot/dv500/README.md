# Hi3519DV500 UART and SPI NAND boot at EL3

This opt-in path runs the SIP-K585K5 RAM loader and FIT on two emulated
Cortex-A55 cores. CPU0 runs a small development ROM, receives the GSL over
PL011 and enters it in SRAM. The guest GSL executes the DDR table and starts
CPU1. U-Boot on CPU1 uses the hardware gzip model, verifies the FIT and
sends the BL31 and Linux entry points through the IPC registers. GSL and
BL31 on CPU0 generate the two ACKs. TF-A services Linux PSCI calls and
releases CPU1 again. The test runs commands at the OpenIPC shell.

## Build and run

From the repository root, build QEMU 10.2.0 and the freestanding test ROM.
The register test uses a tiny synthetic ELF and requires only Python and
the built emulator. Supplying `--rom` adds a PL011 test with a corrupted frame.

```sh
bash qemu/setup.sh
work=$(mktemp -d)
make -C qemu-boot/dv500 CROSS_COMPILE=aarch64-linux-gnu- OUT="$work"
python3 qemu/tests/test-hisi-dv500.py --rom "$work/dv500-rom.elf"
```

For the boot test, activate a Python environment with the OpenIPC defib
revision that implements `burn --fit --fit-addr` and
`defib.recovery.fit`. The board parameters live in `k585.py`. Supply a trusted local RAM bundle containing
`u-boot-hi3519dv500-sip-k585k5.bin` and `k585-ram.itb`.
There are no firmware blobs in this directory.

```sh
python3 qemu-boot/dv500/ramboot.py --rom "$work/dv500-rom.elf" \
    --bundle "$BUNDLE" --output "$work/full"
```

This starts one `qemu-system-aarch64 -M hi3519dv500 -m 1G -smp 2 -bios ...`.
The default test runs `python -m defib burn -f ... --fit ... --fit-addr 0x44000000` over a private Unix socket.
It sends the entire FIT by YMODEM, then reconnects to the same console.
No disk, network backend, host serial port or flash file is needed.
Use a new output directory for each run. Allow several minutes for UART.
`--timeout` sets the CLI timeout in seconds and `--qemu` selects the binary.

For an automatic FIT, pass `--sip-k585k5` to initialize the cold board
registers even for a shell-only run. When `K585-AUTO-V1` precedes
`K585-RAM-READY`, the guest expects a provisioning record. The shell
test sends `OFFLINE` and requires `K585_OFFLINE` before the prompt.
A diagnostic FIT goes straight to the shell without any input. The
`--autostart` tests supply their own record and imply `--sip-k585k5`.

To iterate quickly, use `--preload-fit` with another output directory.
This loads only the FIT at `0x44000000`. GSL, the DDR table and U-Boot still
travel over PL011. Both modes check the three FIT hashes, the
two IPC transactions, EL3 transitions, both online CPUs, memory split,
board identity, sensor library, Majestic profile and absence of MTD.

The runner saves UART output in `uart.bin`, QEMU diagnostics and
`HISI_DV500_TRACE` events in `qemu.log`, and exceptions plus
`memory_region_ops_write` events in `cpu.log`. It checks all 367 DMEB
stores against the supplied table and decodes FMC transactions. The SPI NAND
driver can identify the chip and query feature registers at boot. The test
rejects programming, erasing and access to page data during ramboot. A successful run creates `result.json`. The entry points
and checks are specific to the SIP-K585K5 build with U-Boot 2022.10 and
TF-A 2.7. Recheck them when changing the GSL or TF-A version.

## IMX585 and Majestic

Use `-M hi3519dv500,sensor=imx585` to attach the sensor at 7-bit address
`0x1a` on I²C3. The default and `sensor=none` leave it disconnected.
The standalone register test needs only the AArch64 QEMU build.

```sh
python3 qemu/tests/test-hisi-dv500-camera.py
python3 qemu-boot/dv500/test_rtsp.py
```

For the integration test use the ROM, Python environment and local bundle
above, plus ffprobe with an HEVC decoder. Use a fresh output directory.

```sh
python3 qemu-boot/dv500/ramboot.py --rom "$work/dv500-rom.elf" \
    --bundle "$BUNDLE" --output "$work/camera" --camera --ipctool "$cli"
```

`cli` points to a trusted full AArch64/musl ipctool built for this guest.
The test sends it to `/tmp` over the UART after boot, verifies SHA-256
and runs `--sensor-name` before loading any media modules. Omit
`--ipctool` to use only the onboard `ipcinfo --short-sensor` probe. The
initramfs contains a downloader at `/usr/sbin/ipctool`. The test never
uses that downloader. `--preload-fit` also works with either camera mode.

`--camera` loads the B040 modules explicitly and exports the probe result
as `SENSOR`. It launches the installed Majestic with the original YAML
and INI. The runner checks I²C writes at XMSTA release and later gain
or shutter traffic, receiver dimensions, pipe 0, ISP statistics interrupts,
VPSS and VENC activity and increasing presentation timestamps.

For a bundle with the SIP-K585K5 board module, add `--sip-k585k5` to
`--camera` or `--rtsp-port`. The default remains `dmeb_qfn`. QEMU initializes
the two sensor clock registers and four pads with synthetic cold values
before GSL. The guest must retain them across the sensor probes. The runner
then loads the installed `open_sys_config` with `board=sip-k585k5`,
`sensors=sns0=imx585` and `ir_auto=0`. It checks the module parameters
and reads back the clocks and pads after each stage. See `board.json` for
the snapshots, including the unused SENSOR1 clock after Majestic starts.
This models the software sequence only. It cannot establish physical
clock frequency, reset timing or cold I²C response on a real sensor.

A BusyBox client inside the guest runs DESCRIBE, SETUP, PLAY and TEARDOWN
on `rtsp://127.0.0.1/stream=0`. It requests interleaved RTP over TCP for
four seconds. The host verifies the UART transfer of `rtsp.bin` by SHA-256,
checks the SDP, RTP sequence numbers and timestamps and reconstructs HEVC
single NAL units and fragmented units into `rtsp.h265`. The number of
decoded frames must match the number of distinct RTP timestamps. The
runner also decodes the separate `vedu-0.h265` encoder dump with ffprobe.
It matches every received VCL NAL byte for byte against consecutive coded
slices in that dump. Majestic can repeat parameter sets or omit SEI.
`test_rtsp.py` covers fragmentation, rollover, corruption and slice matching
using generated packets without firmware or QEMU.

`result.json` records the 25 or 30 fps bitstream setting, sensor period, observed
VPSS rate and RTP timing separately. TCG throughput varies with host load.
QTest checks the frame deadline at 960,000 guest counter ticks (40 ms at
24 MHz) and the VMAX change to 800,000 ticks (30 Hz). VI and SYS use the
same integer nanoseconds per tick as QEMU's ARM generic timer.

On the B040 online path VI waits for the early WCH interrupt to be
acknowledged. VPSS holds the VI timestamp until the driver services its
interrupts and commits the next buffers via REGUP. A missed sensor period
is logged as `skipped VC0`. This keeps late IRQ handling from stamping two
frames with the same time. The receiver rejects repeated timestamps after
the RTP marker bit, even when packet sequence numbers are continuous.

## Host RTSP over Ethernet

Use a QEMU build with libslirp. Check for `user` in the output of
`qemu-system-aarch64 -M none -netdev help`. If missing, install the libslirp
development package, run `./config.status --enable-slirp` in the build
directory and rebuild `ninja qemu-system-aarch64`. The queue test needs
only a Unix socket and the emulator, even on a build without libslirp.

```sh
python3 qemu/tests/test-hisi-dv500-gmac.py
python3 qemu-boot/dv500/ramboot.py --rom "$work/dv500-rom.elf" \
    --bundle "$BUNDLE" --output "$work/ethernet" --rtsp-port 8554 --duration 300
```

`--rtsp-port` implies `--camera`. The automation assigns `10.0.2.15/24` to
eth0 and forwards TCP from `127.0.0.1` to guest port 554 using restricted
user networking. There is no TAP setup or guest default route. The driver
uses the HiGMAC four-word descriptors, RX offset 2, MDIO PHY 1 and queue 0
on SPI 54. The board maps MACIF at `0x1029300c` and connects CRG offset
`0x37c4` bit 0 to port reset.

The test provisions a new random password in the unclaimed guest RAM
filesystem. It uses Basic authentication over this private TCP path.
The host requests video only, keeps the RTSP session alive with OPTIONS,
checks every RTP sequence number, decodes HEVC and matches all coded
slices with the VEDU output. `--duration` defaults to 60 seconds. Use
`--preload-fit` for a shorter boot and `--ipctool` to test the full CLI.
Allow disk space for the raw MMIO trace and time for two full decodes
after capture. A test failure returns nonzero. A pass establishes a
continuous transfer and the selected 4K25 or 4K30 mode. Inspect the measurements
for timing under your host's load.

* `timing.csv` records the monotonic host time of the first packet of
  each picture, RTP timestamp (90 kHz), first sequence number, packet
  count and payload bytes.
* `ethernet.json` and `result.json` report arrival and RTP interval
  percentiles, long gaps, rate and guest network and IRQ counter deltas.
  `rtsp.bin` contains the server direction, without client credentials.

For an interactive player, start the runner in one terminal and wait for
`RTSP ready`. Use the private URL in the second terminal.

```sh
python3 qemu-boot/dv500/ramboot.py --rom "$work/dv500-rom.elf" \
    --bundle "$BUNDLE" --output "$work/live" --preload-fit --rtsp-port 8554 --serve
```

```sh
ffplay -rtsp_transport tcp "$(cat "$work/live/rtsp.url")"
# After closing the player
touch "$work/live/stop"
```

Keep the mode-0600 URL file private. The URL includes the temporary guest
password and may appear in a player's process arguments. Ctrl-C in the
first terminal also stops the guest and removes the file. Serving omits
the CPU trace, encoder dump and offline verdict. The runner monitors
Majestic until stopped. Use TCP interleaving, as only the RTSP TCP port
is forwarded.

## Boot a disposable NAND image

With both `-bios` and `-M hi3519dv500,flash-file=nand.bin`, the ROM reads
the GSL from the primary SPI NAND. The test ROM bounds GSL copies by the
1 MiB FMC boot space (Hi3519DV500 data sheet 5.3.4). The OpenIPC boot
partition occupies its first 768 KiB. The unified DV500 images link BL31
into U-Boot for both UART and flash boots. Use disposable files. The guest can
erase and program them, including the default environment and UBI metadata
on first boot. A data-only image larger than 16 MiB keeps the linear boot
mapping, with volatile spare bytes initially set to 0xff.

For the SIP-K585K5 test, use 128 MiB, JEDEC 0xc21200 and 64-byte OOB.
To test UART with the same NAND attached, add
`-device loader,addr=0x1102031c,data=0x69a5b478,data-len=4`.
Only the ROM data channel changes. SYSSTAT still selects SPI NAND.

### Boot with NAND spare bytes

For HiFMC 2 KiB pages with 64-byte OOB and 8-bit ECC layout, add

```sh
-global hisi-fmc.nand-jedec=0xc21200 -global hisi-fmc.nand-oob-size=64 \
-global hisi-fmc.nand-boot-oob=/absolute/path/to/nand.oob
```

For W25N04KV use JEDEC 0xefaa23 and 128-byte OOB (ECC24 layout).
Supply a separate writable file with the selected OOB size per physical
page in row order (4 MiB for 128 MiB of data on MX35LF1GE4AB, 32 MiB for
512 MiB on W25N04KV). For a blank chip, fill both files
with 0xff and use UART U-Boot to program the image. Keep the two files
together between boots. Data bytes alone cannot identify programmed pages.

The first MiB in boot mode follows Hi3519DV500 data sheet §5.3.4 and
the FMC V100 flash porting guide §2.6. Block zero is assumed good.
Both the first and last pages of subsequent blocks need BB = ff at
OOB byte 0 and EB = 0000 at bytes 30–31. A fifth consecutive rejection
returns erased bytes in this model. Normal DMA retains physical addressing.
Program and erase update the spare file. The model does not calculate
ECC or simulate uncorrectable errors.

## Model limits

* `-bios` on Hi3519DV500 selects a development profile with switch 7,
  two A55s, EL2/EL3, GICv3 security extensions and guest PSCI. Without `-bios`,
  the flash and Linux shortcuts still start directly at EL1.
* The ROM in this directory models a subset of the shared-driver ABI and
  the UART DDR and SPI NAND paths. It has no key provisioning,
  authenticated/encrypted boot or TEE support.
  Unsupported services halt the guest. The checksum device at `0x10000`
  only handles the fixed LPDS retention block.
* The model retains register writes and implements the DMEB clock, DMC
  and PHY completion conditions. DDR capacity follows RAM aliases.
  PLL settling, signal integrity, calibration, real straps and silicon
  timing require hardware tests.
* The camera model gates synthetic VC0 frames on sensor configuration,
  lane map, crop and the RAW10/12/16 mask. It recognizes the SIP-K585K5
  full scan, 1080p crop and binning, fast linear and Clear HDR register
  combinations. The default boot check reads the 4K25 or 4K30 FIT marker.
  It models online pipe 0, FE and BE statistics, one VPSS NV21 channel
  and B040 HEVC descriptors. The default scene is a grey chart with a
  frame-number band. There is no physical CSI-2 decoding, calibrated ISP
  image processing, HDR fusion, real-time 4K60 guarantee, sensor reset wiring or NAND validation.
  The default test uses guest loopback. Host mode exercises the Linux GMAC
  driver and libslirp. It does not measure a physical PHY, LAN or UDP loss.
