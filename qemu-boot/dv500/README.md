# Hi3519DV500 UART and SPI NAND boot at EL3

`-bios` with this directory's development ROM boots a DV500 from its first
stage, on two emulated Cortex-A55 cores. CPU0 runs the ROM, receives the GSL
over PL011 (or reads it from SPI NAND) and enters it in SRAM. The guest GSL
executes the DDR table and starts CPU1, where U-Boot runs. U-Boot unpacks
itself on the hardware gzip model and hands BL31 and Linux to CPU0 through
the IPC registers.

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

The ROM speaks the UART download protocol of OpenIPC's defib. There are no
firmware blobs in this directory. `HISI_DV500_TRACE=1` in the environment
logs the DDR, IPC and sensor events.

## IMX585

Use `-M hi3519dv500,sensor=imx585` to attach the sensor at 7-bit address
`0x1a` on I²C3. The default and `sensor=none` leave it disconnected.
The standalone register test needs only the AArch64 QEMU build.

```sh
python3 qemu/tests/test-hisi-dv500-camera.py
```

QTest checks the frame deadline at 960,000 guest counter ticks (40 ms at
24 MHz) and the VMAX change to 800,000 ticks (30 Hz). On Hi3519DV500
the Arm generic timer and SYS count three ticks per 125 ns. Timer and
VI deadlines round up to the first whole nanosecond at which the tick
is due. VI adds the frame period and short exposure offset to the
same latched counter value before rounding each absolute deadline.
Firmware must advertise the same 24 MHz rate in CNTFRQ.

At 1920 × 1080 the IMX585 sends optical-black lines as CSI-2 data
type `0x37`. With `OT_MIPI_SET_EXT_DATA_TYPE` accepting them as RAW12,
set RX Y to 10 for 2×2 binning or 20 for 1:1 crop. If the receiver
filters them out, use Y=0. Applying the offset twice leaves 1070 or
1060 rows. The model reports the detected height and drops the short
frame before ISP processing. It does not synthesize the black lines
or the VPSS error interrupts.

For IMX585 DOL2 at 3840 × 2160, B040 maps long VC0 to pipe 1 and short
VC1 to pipe 0. Both carry packed RAW12. QTest checks the two FE histograms,
Bayer samples, independent WCH acknowledgements and the return to VC0.
The model accepts the two uncompressed RAW12 descriptors seen on B040
(WCH + 0x80 = `0xc000000c` or `0xc437c00c`). It reads the size, base
and stride from each WCH and skips transfers outside a single RAM region.
At HMAX 550 and RHS1 278 the second timestamp follows the first by
49,244 counter ticks (about 2,052 µs).

On the B040 online path VI waits for the early WCH interrupt to be
acknowledged. VPSS holds the VI timestamp until the driver services its
interrupts and commits the next buffers via REGUP. A missed sensor period
is logged as `skipped VC0`. This keeps late IRQ handling from stamping two
frames with the same time.

Stopping VPSS releases that hold. While the sensor and VI port are
still active, online VIPROC continues to signal frame interrupts so
B040 can drain VI. QTest checks two such frames with VPSS stopped,
then puts the sensor in standby and checks that capture goes quiet.

## Ethernet

```sh
python3 qemu/tests/test-hisi-dv500-gmac.py
```

The driver uses the HiGMAC four-word descriptors, RX offset 2, MDIO PHY 1
and queue 0 on SPI 54. The board maps MACIF at `0x1029300c` and connects CRG
offset `0x37c4` bit 0 to port reset. The queue test needs only a Unix socket
and the emulator.

## Boot a disposable NAND image

With both `-bios` and `-M hi3519dv500,flash-file=nand.bin`, the ROM reads
the GSL from the primary SPI NAND. The test ROM bounds GSL copies by the
1 MiB FMC boot space (Hi3519DV500 data sheet 5.3.4). The OpenIPC boot
partition occupies its first 768 KiB. The unified DV500 images link BL31
into U-Boot for both UART and flash boots. Use disposable files. The guest can
erase and program them, including the default environment and UBI metadata
on first boot. A data-only image larger than 16 MiB keeps the linear boot
mapping, with volatile spare bytes initially set to 0xff.

To test UART with a NAND attached, add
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
* The camera model gates synthetic frames on sensor configuration,
  lane map, crop and the RAW10/12/16 mask. It recognizes full scan, 1080p
  crop and binning, fast linear and Clear HDR register combinations.
  Both single-VC Clear HDR profiles require `COMBI_EN=2` (0x3024).
  RAW12 uses `CCMP_EN=1` (0x36ef) and RAW16 uses `CCMP_EN=0`.
  DOL2 (`WDMODE=1`) samples the same scene twice with a common gain.
  WCH dumps and FE histograms keep the two RAW12 exposures separate.
  With ISP WDR enabled (VIPROC offset `0x20`, bit 12), the online BE
  and VPSS blend the long exposure into the scaled short exposure
  across the programmed WDR thresholds. A fixed curve rolls highlights
  into SDR above half scale. Bypass selects the long exposure. This
  static approximation omits motion compensation, vendor DRC and
  separate Clear HDR gain streams.
* The model provides one VPSS NV21 channel and B040 HEVC
  descriptors. The default scene is a grey chart with a
  frame-number band. There is no physical CSI-2 decoding, calibrated ISP
  image processing, real-time 4K60 guarantee, sensor reset wiring or NAND validation.
