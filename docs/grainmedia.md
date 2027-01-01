# Grain Media (`gm8126`, `gm8135s`, `gm8136`, `gm8136s`, `gm8138s`)

Grain Media's GM813x IP-camera SoCs: a Faraday FA626TE (ARMv5TE) among
Faraday peripherals, DDR at 0 and everything else from `0x90000000`. One
machine file (`hw/arm/grainmedia.c`) covers the packages, which differ in
the PMU's chip ID and where the DRAM sits, and the GM8138S of the SDK's
GM8139 platform, an FA726TE on nearly the same map
([below](#the-gm8139-platform-gm8138s)). The GM8126, the generation
before, has its own file and [section](#gm8126).

## What the SDK and dumps cover

| Source | What it gave |
|---|---|
| `arm-linux-3.3` SDK: `linux-3.3.tar.gz` + `gm.patch` (`arch/arm/mach-GM/platform-GM8136`, the `ft*` drivers), `module/` (vendor media modules, `adda308` source) | memory map, IRQs, every driver the models are checked against |
| `u-boot-2013.01` (`board/gm/gm8136`, `drivers/mtd/spi/spi020*.c`) | PLL/PCLK formulas, bootargs selection, SPI020 + DMA usage |
| `gm8136_nsboot` (source and `nsboot.bin`) | the boot loader the mask ROM runs: DDR tables, frequency change, NOR system header |
| three Longse camera dumps (MX25L12805D, 16 MiB) | the real boot chain: nsboot at 0x1000, U-Boot at 0x10000, kernel `#44` 2015, vendor application |
| OpenIPC `gm8136` / `gm8135` releases | the kernel booted with `-kernel`, root on the NOR; `fisp328.ko`, `fisp_algorithm.ko` and `fisp_ov2715.ko` with their symbols, for the ISP's gain / pre-gamma registers and the OV2715's exposure, gain and timing |
| the SDK's GM8139 platform: `platform-GM8139` (`pmu.c`, `platform_io.h`), `proc-fa726te.S`, `cache-ftl2cc031.c`, U-Boot `board/gm/gm8139` (`make gm8129_config`) | the GM8138S's chip ID decode, boot straps, FA726TE and L2 cache, what differs from the GM8136's map |
| a GM8138S camera's dump (report r-yue9xbim, MX25L6405D, 8 MiB, its U-Boot built 2016) | the GM8139 platform's boot chain: nsboot, U-Boot, kernel 3.3.0 `#2` 2016, the vendor application on `fisp320.ko` |
| [GM8136S/GM8135S Data Sheet V0.2](https://dashcamtalk.com/cams/b1w/GM8136S_GM8135S_Data_Sheet_V0.2.pdf) (Oct. 2014, 693 pp.) | the address map (Figure 3-1, which the table below matches), register chapters for the CSIRX, IVS, MAC, SDC, USB, GPIO, I2C, IR, UART, PWM and SAR ADC; only feature lists for the ISP, VCAP and H.264 (ISP: 1080p, 2-lane MIPI / sub-LVDS / 12-bit parallel, AE / AWB / AF statistics and a configurable histogram) |

The SDK also carries a GM8287 platform, which is not modelled.

## Machines

| Machine | CPU | DDR | Chip ID (PMU 0x00) | Boot tested |
|---|---|---|---|---|
| `gm8135s` | FA626TE | 64 MB in package | `0x08136110` | OpenIPC `gm8135` |
| `gm8136` | FA626TE | 128 MB (external) | `0x08136100` | Longse dumps, OpenIPC `gm8136` |
| `gm8136s` | FA626TE | 128 MB in package | `0x08136150` | —¹ |
| `gm8138s` | FA726TE | 128 MB | `0x81291C0F` | GM8138S camera dump |

PMU 0x00 is `0x0813_61xx`: bits 11:8 the revision (1 = B), bits 6:2 the
package, which the kernel's `pmu_get_chip()` and U-Boot read as 8136 (0),
8136S (0x14, 0x1C) or 8135 (0x4, 0x8, 0x10, 0x18).

The CPU is QEMU's `arm926` with the FA626TE's MIDR (`0x66056261`), which
`proc-fa626te.S` matches (`0x66056260` / `0xff0ffff0`); the FA626TE's
cache operations are all ARMv5 CP15 ones QEMU accepts.

¹ Same die and models as `gm8136`; no image was at hand.

### The GM8139 platform (GM8138S)

The SDK's GM8139 platform (GM8137, GM8138, GM8138S, GM8139; its NOR
header says `GM8129`) keeps the GM8136's map and blocks with these
differences, all in `gm8138s`:

- **The CPU** is an FA726TE: MIDR `0x66057261`, which `proc-fa726te.S`
  matches (`0x66057260` / `0xff0ffff0`) and the SDK's GM-Duo code checks
  for. Its glue is ARMv5TE like the FA626TE's; fmem reads the c15 test
  register, which QEMU's arm926 answers as zero. A GM8139 kernel spins in
  `__lookup_processor_type` on the FA626TE's ID.
- **PMU 0x00** is `0x8129` in 31:16, the revision in 15:12 (0 A, 1 MP)
  and the product in 11:8: 8139 (0xB, 0xE), 8138 (0xA, 0xD, 0xF), 8138S
  (0xC, U-Boot's "0x813C") or 8137 (5-7). The GM8138S camera's U-Boot
  matches the whole word, `0x81291C0F`, before it puts `mem=` / `gmmem=`
  on the kernel's command line (as it does `0x08136150` for a GM8136S,
  `0x08136140` for a GM8135S). On any other value it passes them empty,
  and the kernel finds no memory: `paging_init()` unmaps its own text.
- **The boot straps** (PMU 0x04) read otherwise. On an MP part, bit 22
  clear boots from parallel NAND (the FTNAND024 at `0x93700000`); bit 22
  set boots from SPI, NOR with bit 23 set, else SPI NAND; bit 7 set
  addresses the NOR with 3 bytes, clear with 4. Revision A reads 23 and 7
  the other way. The machine straps a SPI NOR, 3-byte up to 16 MiB:
  `0xC00080`. With the GM8136's 0 the camera's nsboot takes the NAND
  path and polls the FTNAND024, which is not modelled.
- **An L2 cache**, the FTL2CC031 at `0xE4B00000`, which the kernel turns
  on. It is an unimplemented-device window that reads as zero, so every
  poll of `ftl2cc031_init()` and its maintenance finds the operation done.
- **One SD host** at `0x92800000`. `0x93800000`, SD1 on the GM8136, is
  the FTNAND024's data port here.
- **The ISP320**, at the ISP328's address, with the same driver API
  (`isp_plat_*`). The machine keeps the ISP328 model there, unverified
  against the ISP320; both drivers wait on PMU 0x90 bit 0 (the ISP
  clock's update request, `gm-pmu`).
- **The FT3DNR** (`module/ft3dnr`), not the FT3DNR200: the same engine
  and commands with a shorter register file -- source 0xCC, destination
  0xD0, status 0xE0 (`gm-3dnr`, `ft3dnr200=off`). With the FT3DNR200's
  layout the driver's write-1-to-clear of 0xE0 stays in the register, its
  "invalid link list cmd" bit reads set and interrupt 42 never drops: the
  console fills with millions of lines a minute.

The camera's application (`jco_server`) wants an OmniVision OV4689 at
I2C 0x36: `sensor=ov4689` (the catalogue's ID-only OmniVision part)
passes `fisp_ov4689.ko`'s probe, and the graph runs: capture -> 3DNR ->
scaler -> H.264, a 2688x1520 main stream and a 720x576 sub-stream in
High profile (CABAC, `transform_8x8_mode_flag`), both of which ffmpeg
decodes without an error. The picture is the capture's own (the OpenIPC
logo and its dot): the ISP's digital twin is the OV2715's. Without the
sensor the ISP set-up fails and the encoder gets no frames.

The application reboots the camera when it finds the CPU too busy
(`got BUG: cpu load is too high`, `REBOOT from calc_cpu_usage`). Without
`-icount` the guest's clock is the host's, so the load it measures
grows with the host's: on a loaded host it reboots within minutes. Run it
with `-icount shift=0,sleep=on` (a 1 GHz FA726TE, time spent in the
models not counted as the guest's): it streams for as long as it runs.

## Memory map

| Address | Block | Model | IRQ |
|---|---|---|---|
| `0x00000000` | DDR (after nsboot's AXI remap) | RAM | |
| `0x90700000` / `0x90800000` / `0x90900000` | UART0-2, FTUART010 (16550, 4-byte stride, 25 MHz) | `serial-mm` | 21 / 22 / 25 |
| `0x90A00000` | SAR ADC (CVBS detect, keys) | `gm-saradc` | 35 |
| `0x90B00000` | ADDA308 audio codec wrapper | `gm-ssp` (SSP0's second region) | |
| `0x90C00000` | FTPMU010 | `gm-pmu` | FCS: 8 |
| `0x90D00000` | FTTMR010, three timers | `gm-timer` | 14 |
| `0x90E00000` | FTWDT010 | `gm-wdt` | 16 |
| `0x91000000` / `0x91900000` | FTGPIO010 GPIO0 / GPIO1 | `gm-gpio` | 13 / 63 |
| `0x91200000` | FTI2C010 | `gm-i2c` | 18 |
| `0x91300000` / `0x91400000` | FTSSP010 I2S (audio) | `gm-ssp` | 6 / 11 |
| `0x91600000` | FTIRDET IR receiver | `gm-irdet` | 48 |
| `0x91B00000` | FTPWM010 PWM | `gm-pwm` | 49 |
| `0x91C00000` | FTRTC011 RTC | `gm-rtc` | 50 |
| `0x91D00000` | pMonitor bandwidth monitor | `gm-pmonitor` | 44 |
| `0x92000000` | SRAM (MCP100's; nsboot runs here) | RAM, 64 KiB; 0x8000-0x8FFF the MCP100 mailbox | |
| `0x92300000` | FTSPI020 flash controller | `gm-spi020` | 54 |
| `0x92500000` | FTGMAC100 | QEMU `ftgmac100` | 3 |
| `0x92600000` | FTDMAC020 AHB DMA | `gm-dmac` | 1 |
| `0x92800000` / `0x93800000` | FTSDC021 SD0 / SD1 | `generic-sdhci` | 15 / 17 |
| `0x93000000` | FOTG210 USB OTG | `gm-otg` | 9 |
| `0x96000000` | FTINTC030 | `gm-intc` | |
| `0x96100000` | VCAP300 capture | `gm-vcap` | 32 |
| `0x96200000` | scaler300 | `gm-scaler` | 12 |
| `0x92C00000` / `0x92D00000` | MCP280 H.264 encoder / its VCACHE | `gm-h264e` | 29 |
| `0x9B700000` | FT3DNR200 | `gm-3dnr` | 42 |
| `0x9BF00000` | LCD200 | `gm-lcd` | 24 |
| `0x92200000` | GM2D (think2d) 2D engine | `gm-2d` | 4 |
| `0x92020000` / `0x92400000` | MCP100 MJPEG codec / its DMA wrapper | `gm-mcp100` | 31 |
| `0x92700000` | FTAES020 AES/DES | `fh-aes` (`advance=on`) | 19 |
| `0x93930000` | ISP328 | `gm-isp` | 43 |
| `0x9A100000` | FTDDRC010 | `gm-ddrc` | |

The datasheet's Figure 3-1 places the blocks in 1 MiB windows (the
ISP's is `0x93900000`; the driver's registers are at `0x93930000` inside
it); it also lists the IVS
engine at `0x9B600000`, the CSIRX at `0x9BA00000`, the sub-LVDS receiver at
`0x9BC00000`, the de-interlacer at `0x9B000000` and TV encoder at
`0x93500000`, none of which is modelled. Everything in
`0x90000000`-`0x9FFFFFFF` that is not listed as a model reads as zero (`grainmedia.periph`, `-d unimp` shows the accesses).

## Boot

### The mask ROM and nsboot

The NOR starts with a 256-byte system header -- `"GM8136"`, `bootm_addr`,
ten `{addr, size, name}` partition records (`UBOOT`, `LINUX`, `FS`,
`USER` on the Longse cameras) and `0x55AA` at 0xFE -- and the nsboot
loader at 0x1000. The mask ROM copies nsboot (24 KiB) into SRAM at
`0x92000000` and runs it; the stand-in does the same and puts
`ldr pc, [pc, #-4]; .word 0x92000000` at address 0.

nsboot's `head.S` remaps DDR to 0 (AXIC 0x130); its `entry.c` then:

1. sets the UART pin mux and divider, and writes its `DDR_arg` table into
   the DDR controller, writes 1 to DDRC 0x04 and polls bit 8;
2. points the IRQ vector (in DDR at 0x18) at its own handler;
3. changes the CPU clock: writes PLL1, routes interrupt 8 to CPU 0 (INTC
   0x45C / 0x04), sets PMU 0x0C bit 2 and waits in WFI; the PMU raises
   interrupt 8 and the handler clears PMU 0x20 bit 17;
4. reads the header through the FTSPI020 (PIO in the dumps' build) and
   loads image 0 -- U-Boot, 0x10000 + 0x50000 -- to address 0 and jumps.

The DDR table's 0x10 holds the DRAM size code (2 = 64 MiB, 3 = 128 MiB,
4 = 256 MiB, 5 = 512 MiB); `gm-ddrc` resets to the machine's RAM size and
nsboot overwrites it with its own.

### U-Boot

U-Boot 2013.01 (`GM #`) probes the NOR through the FTSPI020 and the
FTDMAC020, prints the clocks from the PMU, brings up the FTGMAC100 and
reads the kernel with `sf read 0x02000000`. `commandline_mode()` reads
DDRC 0x10 and picks `cmd1`..`cmd4` from the environment as `bootargs`
(`mem=128M gmmem=90M ... root=/dev/mtdblock4` on the Longse cameras); it
saves that to the environment at 0x50000 on every boot, so a dump boot
erases and programs the NOR (written back to the `flash-file`). It
resets through the watchdog (load 1, restart, enable with reset).

### Kernel

The vendor kernel is 3.3.0 without a device tree: machine 758 (`GM`),
ATAGs at 0x100. `-kernel` takes a uImage or zImage:

- The SDK's uImages are built to run in place (U-Boot's "XIP Kernel
  Image"): `ih_load` is the header's address and `ih_ep` = `ih_load` +
  0x40 is the zImage's. QEMU puts the payload at `ih_load`, so the machine
  hands it a copy whose load address is the entry.
- `fmem_fixup_memory()` needs `mem=` on the command line and hangs before
  the console without it; the machine appends `mem=<RAM>M` when it is
  missing. `gmmem=` sizes the media pool (frammap) out of it.
- The vendor kernel takes its MTD partitions from the NOR's system header
  (`drivers/mtd/devices/spi_flash.c`), not `mtdparts=`; OpenIPC's honours
  `mtdparts=nor-flash:...`.

### OpenIPC

OpenIPC publishes `gm8136` and `gm8135` kernels and root filesystems but
no GM bootloader. `qemu-boot/test-grainmedia-boot.sh` lays them out on an
8 MiB NOR (`256k(boot),64k(env),2048k(kernel),5120k(rootfs),-(rootfs_data)`)
and boots with `-kernel`:

```bash
bash qemu-boot/fetch-openipc-lite.sh gm8136 qemu-boot
bash qemu-boot/test-grainmedia-boot.sh --soc gm8136
```

It reaches the login prompt, gets a DHCP lease and writes its JFFS2
overlay back to the image. The OpenIPC `gm8135` release runs on
`gm8135s`.

### A camera dump

```bash
./qemu-src/build/qemu-system-arm -M gm8136,flash-file=dump.bin,sensor=ov2715 \
    -nographic -serial mon:stdio -nic user
```

Work on a copy: U-Boot rewrites its environment and the application its
JFFS2 partition. On the Longse dumps `q` + Enter at "Press q -> ENTER to
exit boot procedure?" gives a shell before the application starts.

The application streams the encoded video over RTSP. It gives itself
192.168.1.209 and wants `admin` / `admin`; the main stream is `/ch0`:

```bash
./qemu-src/build/qemu-system-arm -M gm8136,flash-file=dump.bin,sensor=ov2715 \
    -nographic -serial mon:stdio \
    -nic user,net=192.168.1.0/24,host=192.168.1.2,hostfwd=tcp:127.0.0.1:8554-192.168.1.209:554
ffplay -rtsp_transport tcp rtsp://admin:admin@127.0.0.1:8554/ch0
```

`qemu-boot/test-grainmedia-rtsp.sh --flash dump.bin` does that unattended:
flash boot, the RTSP server up, a 1920x1080 H.264 stream that ffmpeg
records and decodes without errors, and no unfinished hardware job in the
video graph.

A GM8138S camera's dump boots the same way on `gm8138s`:

```bash
./qemu-src/build/qemu-system-arm -M gm8138s,flash-file=dump.bin,sensor=ov4689 \
    -icount shift=0,sleep=on -nographic -serial mon:stdio \
    -nic user,net=<its LAN>/24,hostfwd=tcp:127.0.0.1:8554-<its address>:554
```

Its nsboot (`MP SPI-NOR Bootstrap`, "3 bytes mode"), U-Boot 2013.01-svn67,
the 3.3.0 kernel (`CPU: FA7 [66057261]`, `IC: GM8138, version: 0x1`, the
L2 cache on) and `grain-media login:`, then the vendor modules and the
application, encoding both streams. That U-Boot saves its environment
four times on every boot. The application keeps the address its
configuration gives it (the console's `eth0 (our ip)` line: put QEMU's
user network on that subnet) and serves `rtsp://.../stream1` and
`/stream2` on port 554 behind Basic authentication with its owner's
credentials, so a dump is checked through `-global gm-h264e.dump=DIR`
instead: the files are what the application streams.

## Devices

### `gm-pmu` (FTPMU010)

0x00 chip ID, 0x04 strap (bit 7: SPI NAND, bit 23: 4-byte NOR), 0x0C
PMODE (bit 2: start a frequency change), 0x20 status (bit 17: change done,
write 1 to clear; the "fcs-irq" output, interrupt 8), 0x30 PLL1 and 0x34
PLL2 / PLL3 (30 MHz × N[10:4] / M[15:11]), PLL1's high half selecting
the clocks: AHB from PLL1 / 3, PLL2 / 3 or PLL2 / 4 (bits 19:18). PCLK =
AHB / 2 is the "pclk" Clock output that `gm-timer` and `gm-wdt` count at;
it follows the PLL registers. The reset values are what nsboot leaves on
one of the Longse cameras (the other two set PLL1 to 885 MHz): PLL1
860 MHz -- the `adda308` audio driver panics unless PLL1 is one of 860,
590, 762, 885, 712.5 or 442.5 MHz, so a `-kernel` boot needs one of them
-- and PLL2 600 MHz, so PCLK is 100 MHz.
0x90 is the sensor clock's divider (31:16) and enables; its bit 0 asks
for the setting to be applied, and `fisp328.ko` / `fisp320.ko`
(`isp_plat_ispclk_onoff()`, `_set_pwm()`) poll it until it reads 0, which
it does at once. Everything else is storage; sub-word stores merge.

### `gm-intc` (FTINTC030)

Groups of 32 interrupts at `g * 0x20` (g < 2) and `(g + 1) * 0x20` after:
SOURCE, ENABLE, CLEAR (edge latches), MODE (1 = edge), LEVEL (1 = active
low / falling), STATUS. The kernel writes ENABLE all ones once and masks
through CPU 0's IRQ target words at 0x45C + 4g (FIQ at 0x420), reading
them back after each write; its IRQ entry reads STATUS (0x14, 0x34) and
ANDs the target. The line to the CPU is STATUS & target.

### `gm-timer` (FTTMR010)

Three channels at 0x00/0x10/0x20 (COUNTER, LOAD, MATCH1, MATCH2), CR 0x30
(enable, external clock, overflow interrupt per channel; count-up bits
9-11), INTR_STATE 0x34 (write 1 to clear), INTR_MASK 0x38, one interrupt
line (14). A channel counts down at PCLK and reloads LOAD past zero; the
kernel's one-shot writes COUNTER with LOAD = 0, so a channel that reloads
0 stops. The clocksource is a free-running channel read as `~COUNTER`.
Matches are modelled only at 0, where both drivers leave them.

### `gm-spi020` (FTSPI020) and `gm-dmac` (FTDMAC020)

A flash command is CMD0 (address), CMD1 (address bytes, dummy cycles,
opcode bytes), CMD2 (data bytes) and CMD3 (opcode, chip select, status
read, write, interrupt), the last write starting it. Reads clock the flash
into a 128-byte RX FIFO and complete when the last byte is in: U-Boot
waits for completion before it drains the 3-byte JEDEC ID. Status-read
commands (hardware-polled or software) land the status in 0x28. Dummies
are clocked one transfer per cycle, which is how QEMU's m25p80 counts
them.

The kernel and U-Boot move data with the FTDMAC020 in hardware-handshake
mode on request line 8; the controller holds "dma-req" while the FIFO has
data (or a write wants data). The DMAC runs channels from a bottom half --
the request rises inside the SPI controller's own CMD3 write -- and
follows linked lists (`{src, dst, next, ctrl, cycles}`, the ctrl word in
the LLD layout), with TC and error/abort status per channel.

A handshaken channel moves one burst for each request it sees -- the
burst size in CCR 18:16 (1, 4, 8 ... 256 source units), or what is left
of the block -- and the whole burst even if the request drops on the way.
The GM8138S camera's U-Boot depends on it: it reads the flash ID with a
4-byte command and then DMAs `sizeof(idcode)`, 20 bytes, from the data
port with burst 8, which one request finishes (the data port reads 0
once the FIFO is empty). The kernel and the SDK's U-Boot DMA exactly what
the command reads.

### `gm-i2c` (FTI2C010)

Byte at a time: DR then CR with TB_EN, plus START (DR is the address
byte), STOP, NAK. SR reports byte transmitted / received / bus error (no
ACK) a few microseconds later and clears on read; the kernel's interrupt
mode sends the next byte from its handler. `sensor=` puts a part from the
sensor catalogue on the bus, where the ISP's `fisp_<sensor>.ko` probes it;
the default is none. `ov2715` (the Longse cameras' sensor and
`load_grainmedia`'s default, at 0x36, ID 0x2715 at 0x300A) is
`ov2710-sensor`, which models the exposure, gain and frame timing (see
"The digital twin"). `ov9715` (0x30, one-byte registers, 1280x800) is
`ov9715-sensor`, which models the same from `fisp_ov9715.ko`. The other
OmniVision names are ID-only stubs, and with one the ISP keeps its neutral
statistics.

### `gm-wdt` (FTWDT010)

Counter, load, restart (`0x5AB9`), control (enable, reset, interrupt,
external 30 MHz clock), status / clear. It counts PCLK unless the control
selects the oscillator, and resets the machine on expiry with the reset
bit -- both reboot paths load 0 or 1 and enable with reset.

### `gm-otg` (FOTG210)

The host block is FUSBH200's, which is QEMU's `fusbh200-ehci-usb` (PORTSC
0x30, bus control 0x40); above it the OTG control/status (0x80: ID pin
and role read A device / host, bits 23:22 the port speed the vendor
`ehci_port_speed()` reads -- high), and the global interrupt status / mask
(0xC0 / 0xC4, bit 2 the host). The camera kernel has no `usb-storage`, so
a `-device usb-storage` enumerates but gets no `sd` node.

### Others

- FTGMAC100: QEMU's model with `aspeed` off; the kernel's `ftgmac100` and
  U-Boot find the PHY by MDIO through PHYCR.
- FTSDC021: an SD 3.0 SDHCI with ADMA2 (`capareg` 0x017834b4); the
  vendor `sdhci-ftsdc021` supplies the base clock.
- `gm-gpio` (FTGPIO010): undriven inputs read high (`input-default`).
- `gm-ddrc`: storage, init done (0x04 bit 8), the size code in 0x10.

## The video pipeline

The vendor video graph (`em.ko`, `vpd_slave.ko`, `gs.ko`, gmlib) runs
the IP camera's graph -- capture -> 3DNR -> H.264 for the 1080p main
stream and the D1 sub-stream, the scaler where capture cannot produce a
size, the LCD for its frame clock -- and declares a hardware job lost (the
"damnit" log dump, `GS is entering panic state`) when one never comes
back. Every engine it waits on is modelled, from the SDK's drivers:

- **`gm-vcap` (VCAP300)** runs the driver's link lists in its SRAM at
  0x40000 -- per path a "next" table pointer in the channel block
  (+0x1C8), tables of STATUS / UPDATE (byte enables) / NEXT_CMD / NEXT_LLI
  / NULL commands -- and at 30 frames a second paints into each completed
  table's DMA buffer as UYVY the scene in front of the camera, once the
  ISP measures it (see "The digital twin"), or until then the Allwinner
  capture model's picture (the OpenIPC logo on navy, a dot sliding
  beneath it; `aw-vinc-logo.h`), the target crop at the scaler output's scale, then
  fills the STATUS slot (ready, frame mode, frame count, DMA done, the
  driver's channel / path IDs kept) and sets LL done (the cascade's
  0x55B4). The driver links jobs into the lists only from the 60 Hz
  sync-timer interrupt (0x55AC bit 0). 0x55E8 / 0x55EC read the GM8136's
  version (0x20140311) and capabilities (0x0F184874: four scalers that
  can scale -- gmlib refuses the D1 sub-stream otherwise).
- **`gm-3dnr` (FT3DNR200)** executes its command lists in its memory at
  0x400-0xBFF (absolute addresses: status, register write, 16-bit write,
  jump, end of job, stop). The first job is fired; later ones are queued
  by turning the stop command the engine waits on into the next job's
  status slot. Each job copies the source frame to the destination and
  sets its status slot's bit 0 and 0x208 bits 3 / 7. `ft3dnr200=off` is
  the GM8139 platform's FT3DNR: source / destination / status at 0xCC /
  0xD0 / 0xE0.
- **`gm-scaler` (scaler300)** runs the dummy job in its registers, then
  the list at 0x40000 + 0x1A8 (status, byte-enabled register writes, job
  end, continue, chain end), scaling UYVY nearest-neighbour or filling the
  fixed colour per output path with the target crop, and reports each
  job's finished outputs in its status slot and list done in 0x55B0.
- **`gm-h264e` (MCP280)**: the driver packs the SPS, PPS and slice
  headers itself through the header FIFO at 0x400 ({control, value}
  pairs: length, emulation prevention, Exp-Golomb, trailing bits, last);
  the model keeps the bit position and the emulation-prevention state
  across batches and continues the same bitstream with the slice data
  and its trailing bits. I slices are I_16x16 DC macroblocks from the
  packed 4:2:2 source (DIDN_CUR_TOP 0x100) -- in CABAC the 16 luma DCs
  and the chroma DCs (shared with the Xiongmai H1 model,
  `hw/misc/hantro-h264.c`), in CAVLC each macroblock's mean. P slices
  are inter coded (P_Skip, P_L0_16x16 with a quarter-sample motion
  search and a residual, intra where nothing matches: the shared
  `hw/misc/hantro-h264-inter.c.inc`) against the decoder's picture,
  deblocked as the slice header asks -- the model reads the SPS, PPS and
  slice header it packed for the frame numbering, the POC and
  `disable_deblocking_filter_idc` with its offsets. A picture's slices
  share one picture coder; the first reads the whole source (CUR_TOP less
  the rows above, taken as one contiguous frame: inferred), and at the
  last slice (PARM5 bit 31) the decoded picture goes to the REC buffer
  (0x120 / 0x124, NV12, at the slice's first row), read back through
  ME_REF (0x108 / 0x10C) by the next picture. A slice header the model
  cannot follow falls back to the old coding (I_PCM where the picture
  changed, P_Skip elsewhere). B slices skip every macroblock.
  A PPS with `transform_8x8_mode_flag` (High profile: the GM8138S
  camera's) gets a `transform_size_8x8_flag` (always 0) after every
  inter macroblock's coded_block_pattern with luma, and its scaling lists
  are used; without the flag in the slice data the decoder reads one bin
  the coder never wrote and loses the rest of the picture.
  A slice is coded from a timer that fires at once, not inside the CMD0
  write: the vCPU goes on to its idle loop while the main loop codes, as
  it would while the engine works, instead of seeing a 2688x1520 slice's
  host time as its own.
  STS1 reports the byte count the driver uses as the frame size, STS2 the
  slice-done interrupt (write 1 to clear). STS0's idle bits end the
  probe's DMA-stop poll. `-global gm-h264e.dump=DIR` saves the streams,
  one file per picture size.
- **`gm-lcd` (LCD200)**: the display driver moves its jobs on only from
  the vertical interrupt, which is also the graph's reference clock, so
  while the LCD is enabled a 29.97 Hz timer raises INT_STATUS bit 2.
- **`gm-isp` (ISP328)** runs frame start / end (status0 bits 16 / 17)
  whether the ISP is on or not -- the driver waits for both around every
  stop and resize -- at the sensor's frame rate once it streams (30
  frames a second without one), executes the input DMA tables the driver
  queues its register updates in at frame start, and at frame end fills
  the statistics, runs the output DMA table that copies them to the AE /
  AWB / AF threads' buffers, and raises the ready bits of the enabled
  units with frame end. With a sensor and the ISP on, the statistics
  measure the scene (see "The digital twin"); otherwise they describe a
  neutral grey (`luma`, default 100, the AE's target): AE settles at once
  and AWB keeps unity gains.
- **`gm-2d` (GM2D)** executes its command lists ({register, value}
  pairs; DRAW_CMD and BLIT_CMD run the operation): lines and filled
  rectangles, blits with colour keys, rotation, nearest-neighbour scaling
  and DirectFB blend factors, between RGB/ARGB 8888, RGB565, RGBA5551,
  RGBA4444, A8, L8, RGB332, BW1 and UYVY (BT.601 limited range). That
  covers the GM8136's uses: OSD bitmaps (RGB565 keyed on 0x0020) into the
  UYVY frames, privacy masks (RGB565 fills of packed U Y / V Y pairs) and
  UYVY to RGB565 for the LCD. Each list completes at once, STATUS 0 and
  interrupt 4.
- **`gm-mcp100` (MCP100)** reads its embedded CPU running (INCTL 0x2007C
  bit 23) and completes its reset, and does the CPU firmware's part of
  MJPEG: the host writes the headers through the bit packer (BADR 0x4C /
  BALR 0x50 to ABADR 0x78), fills the Share_Node_JE mailbox at SRAM
  0x8000 and writes command 8; the model encodes the ROI -- packed UYVY
  through the DMA wrapper at 0x92400000, or I420 planes -- as baseline
  4:2:0 with the DQTs' tables, the standard Huffman tables and RSTn every
  restart_interval MCUs, ends it with EOI, writes bitslen / jpgenc_done /
  command 0x80 and raises INT_FLAG bit 31 (interrupt 31). A JPEG that
  would pass max_bs_thd stops early with stop_x / stop_y, as the firmware
  does. MPEG-4 is not built into the cameras' kernels.

## The digital twin

With `sensor=ov2715` the camera looks at a scene, and the vendor's own 3A
loop -- `fisp_algorithm.ko`'s AE and AWB, in the kernel -- closes through
the models: the scene, lit, through the exposure the sensor applied,
gives the ISP's statistics; AE and AWB answer with I2C writes to the
sensor and gains in the ISP; the next frames show them. It is
HiSilicon's twin (`docs/hisilicon-digital-twin.md`) on Grain Media's
registers, and shares its scene and its tools.

- **The scene** is `hisi-scene` at `/machine/scene`: grey bars, or a PPM /
  PFM (`-global hisi-scene.file=`), lit by `light` (white's 16-bit raw
  level a row at 1x gain) and `light-r` / `light-b` (the light's colour
  as the sensor sees it, per mille of G), settable with `qom-set` while
  the guest runs or played from a `timeline` file.
- **The sensor** is `ov2710-sensor` (`hw/i2c/ov2710.c`), from what
  `fisp_ov2715.ko` writes: exposure in 0x3500-0x3502 (rows x 16), extra
  frame rows in 0x350C / 0x350D when the exposure needs more than VTS - 6,
  gain (1 + 0x350A[0]) x 2^(bits of 0x350B[7:4]) x (1 + 0x350B[3:0] / 16),
  written inside a group hold (0x3212: 0x00 open, 0x10 end, 0xA0 launch).
  The driver keeps VTS at 1104 and sets the frame rate with HTS = 90 MHz
  / fps / VTS (2717 at 30 frames/s; its pixel clock from a 27 MHz XCLK),
  so a frame is HTS x (VTS + extra) / 90 MHz. Exposure, gain and frame
  length take effect at the next frame start, the group's when it is
  launched (`hw/i2c/sensor-sync.h`: `frame`, `latches`, `violations`,
  `trace-i2c`, `late-latch` on the sensor).
- **`sensor=ov9715`** is `ov9715-sensor` (`hw/i2c/ov9715.c`), from what
  `fisp_ov9715.ko` writes: exposure rows in 0x16:0x10 up to VTS - 7 and
  the rest as dummy rows in 0x2E:0x2D, gain in 0x00, HTS 0x2B:0x2A, VTS
  0x3E:0x3D, and the pixel clock from the XCLK through 0x5C / 0x5D / 0x11
  (42.19 MHz from 27 MHz, `xclk`). No group hold; the same latching. The
  driver divides by the VTS it reads back, so a stub that answered 0 filled
  the kernel log with `Division by zero in kernel`; cameras do not
  (OpenIPC/majestic#498). One such line is left at boot with either
  sensor, from AE's first pass; whether a camera prints it is not known.
- **The ISP** (`gm-isp`) measures the scene while the driver has it on
  (func0 bit 31), so the scene's clock starts with the ISP. Per frame:
  the reflectance on a grid of one sample per 8 x 8 pixels, times the
  light, times rows x gain of the exposure the sensor applied, clipped at
  full scale; then the white balance gains (0x254 R [9:0] / G [21:12],
  0x258 B, 128 = 1x) and the global gain (0x250, 128 = 1x), from
  `isp_hal_set_color_gain` / `isp_hal_set_global_gain`. AE windows (R, G, B
  sums of a quarter of each window's pixels) go through the AE pre-gamma
  the algorithm programs at 0x640 (19 halfwords: knots x[6], y[6] on an
  8-bit scale, seven slopes in 1/256; its default is close to 1/2.2), the
  histogram through the one at 0x670. AWB (0x2A00) has R / G and B / G
  ratio sums in 1/128 over its window's 2x2 blocks, from the linear 12-bit
  samples after the gains -- `awb_process` scales the gains it has by
  what it measures, so it reads them after white balance. AF is the
  window's horizontal gradient energy.
- **The picture**: `gm-vcap` paints the scene through the same exposure,
  light and gains with a 1/2.2 gamma (`hisi_scene_display_row()`; not the
  ISP's own curve, `[GM]` in `isp328_<sensor>.cfg`), the frame number in
  16 binary squares along the top twelfth, so the H.264 shows what AE and
  AWB did.

`-global gm-isp.record=FILE` writes a CSV line a measured frame with
`hisi-vi`'s columns (scene time, light, rows, gain, raw R / G / B means,
WB gains, sensor violations), which `qemu-boot/twin-metrics.py` reads;
`-global gm-isp.stats-trace=on` prints what AE / AWB see once a second.
`qemu-boot/test-grainmedia-scenario.sh` (CI, in the gm8136 boot job) boots
the OpenIPC release with `sensor=ov2715` -- `load_grainmedia` finds it
through `ipcinfo`, loads the ISP modules, and majestic streams -- plays a
quarter-light dip and a warmer light, and checks the record:

    t             light                 G   level settle   over exposure   gain  AWB R/B vs G
      0.0-20.0    600 902/808         739     +0%   0.5s    21%       39  1.000  -5% / -10%
     20.0-35.0    150 902/808         753     +2%   0.3s    19%      159  1.000  -5% / -10%
     35.0-50.0    600 902/808         815    +10%   0.4s    23%       43  1.000  -5% / -10%
     50.0-67.5    600 1000/760        815    +10%   0.0s     0%       43  1.000  +0% / -12%

(`-icount shift=0`, so a run repeats; the warm light moves the gains
from R 1.05 / B 1.12 to R 1.02 / B 1.15.)

AE holds its level to within its dead band (`converge_th` 10 around
`target_y` 110, in the pre-gamma's domain: about ±20 % in linear light,
so the script holds levels to 25 %).
AWB keeps its gains inside the sensor's calibrated range
(`isp328_ov2715.cfg` `[AWB]`), so the scenario lights the room at a grey
it reaches (R 0.90 / B 0.81 of G): at the `SUN_LIGHT` preset's grey (R
164 / B 190 of 128) it stopped 10-17 % short of neutral.

Inferred, not read from a driver: that the AE sums count a quarter of a
window's pixels per colour (they are what makes the algorithm's (R + 2G +
B) / area its luma), the AWB block ratios' unit, and where in the
pipeline the statistics are taken relative to black level and lens
shading (neither is modelled).

## Audio

`gm-ssp` is an FTSSP010 in I2S mode; SSP0's instance also maps the
ADDA308 codec's registers at 0x90B00000, whose capture / playback rate
codes (reg 0 bits 7:4 / 11:8) clock it. Capture feeds the RX FIFO with a
tone (`tone-hz`, 1 kHz, amplitude 8000; 0 for silence) at the codec's
rate, playback drains the TX FIFO to the machine's `-audiodev`. The
FIFOs report at most 16 entries but keep up to 2048 samples behind them,
so emulation jitter never overruns or underruns -- either makes the
vendor driver tear the stream down. The DMAC moves the samples on the
handshake lines (SSP0 RX 10 / TX 9, SSP1 RX 12 / TX 11), in the driver's
cyclic link lists; channel abort (CCR bit 15) reports through EAISR. The
PMU's ADDA clock divider (0x74 bits 29:24) starts at the codec driver's
value, which `irda.ko` divides by.

The codec's microphone gain (reg 1), output gain (reg 3) and speaker switch
scale or mute the samples, and it runs only with its clock gate (reg 4 bit 29)
on. `gm-vcap` mirrors and flips a channel by bits 28 and 29 of its +0x08.
`qemu-boot/test-grainmedia-majestic.py` checks all of it with majestic.

The Longse application captures only with audio enabled in its
configuration: the byte at offset 0x98C of `/mnt/mtd/sysenv.cfg` (and
`sysenvcopy.cfg`; struct offset 0x988 after the 4-byte magic, no
checksum) is 0 in the dumps. Set it to 1 from the boot shell (press `q`
at "Press q -> ENTER") and the RTSP stream's PCMU track carries the tone:

    for f in sysenv sysenvcopy; do printf '\001' | \
        dd of=/mnt/mtd/$f.cfg bs=1 seek=2444 conv=notrunc; done; sync

## The small peripherals

- **`gm-saradc`**: three 8-bit channels, `ch0`-`ch2` (default 0x80),
  settable at run time (`qom-set /machine/saradc ch2 0x20`). XGAIN2 is
  the CVBS cable detector: above 0x78 the driver powers the video DAC
  down. No threshold interrupts.
- **`gm-rtc` (FTRTC011)**: SEC / MIN / HOUR / DAY from QEMU's RTC clock
  (`-rtc base=`), loading through WSEC..WDAY and CR bit 6, per-second /
  minute / hour / day and alarm interrupts in INTR_STATE (write 1 to
  clear), never busy. The Longse kernel lacks the RTC class, so its
  `rtc-ftrtc011.ko` does not load.
- **`gm-pwm` (FTPWM010)**: registers; the update bit loads CNTB into
  CNTO and clears. The timers do not count and interrupt 49 stays low
  (the driver's handler indexes by INT_PRIO - 1).
- **`gm-irdet` (FTIRDET)**: codes are pressed from the monitor,
  `qom-set /machine/irdet key 0x45`, delivered as NEC frames from
  `address` with the repeat flag within `repeat-ms`.
- **`fh-aes` (FTAES020)**: the Fullhan model, the same IP: AES-128/192/256
  in ECB / CBC / CTR / CFB / OFB (QEMU's AES) and DES / 3DES (with a
  crypto backend). With `advance=on` the DMA addresses move past each
  transfer and the first-block flag is spent, as the vendor
  `security.c` expects when it feeds a request in chunks.
- **`gm-pmonitor`**: a started window ends after PERIOD APB clocks
  (at least 1 ms) with interrupt 44; the counters read 0.

The Longse application streams this over RTSP; `qemu/tests/
test-grainmedia.py` drives the encoder through the header FIFO as the
driver does, in CAVLC and CABAC, and checks with ffmpeg that the stream
decodes, the I frame's macroblock means match the source, the P frame
codes the changed macroblock and decodes sample for sample to the
model's reconstruction (with deblocking off and on, filter offsets
included). It also runs an MJPEG job through
the mailbox (decoded by ffmpeg, restart markers included), GM2D fills and
blits, the SSP tone, AES against the FIPS-197 vector, the RTC and the
other small peripherals.

## Not modelled

The ISP's own image processing (black level, lens shading, noise
reduction, colour matrix, its gamma curve: the picture is the scene
through exposure, white balance and a fixed 1/2.2 gamma), the MCP100's
MPEG-4 (not in the cameras' kernels), the LCD's output, and the timing
of the PWM outputs.

## GM8126

`gm8126` (`hw/arm/grainmedia-gm8126.c`): the FA626TE and Faraday blocks at
other addresses, behind an FTINTC010. A camera dump (report `r-nz9qyrtg`,
OV7725, kernel 2.6.28) boots from its flash through nsboot, the "burn-in"
`rom.bin`, U-Boot 2008.10 and Linux to the vendor application, which
streams MPEG-4 over RTSP and encodes H.264:

```bash
python3 qemu-boot/gm8126-flash.py dump.bin nor.bin    # a dump read by U-Boot
./qemu-src/build/qemu-system-arm -M gm8126,flash-file=nor.bin,sensor=ov7725 \
    -nographic -serial mon:stdio -nic user
```

Work on a copy. `-global gm-mcp100.dump=DIR` and `-global
gm-h264e.dump=DIR` save the encoded streams.

| Address | Block | Model | IRQ |
|---|---|---|---|
| `0x90000000` / `0x99000000` | AHBC / PMU | `gm-sys8126` | FCS: 8 |
| `0x90B00000` / `0x90C00000` | FTCAP020 capture | `gm-cap020` | 32 / 33 |
| `0x92200000` | USB OTG | `gm-otg` | 4 |
| `0x92300000` | ISP210 (misc / sta / fm) | `gm-isp210` | 27 / 28 / 30 |
| `0x92400000` | FTSCAL010 | `gm-scal010` | 12 |
| `0x92500000` | FTMAC110 | `gm-ftmac110` | 3 |
| `0x92600000` | FTDMAC020 1.21, REVISION / FEATURE at 0x30 / 0x34 (SSP0 RX / TX: lines 0 / 1, SSP2: 4 / 5) | `gm-dmac` `id-offset=0x30` | 1 |
| `0x92800000` | FTSDC010, the SD slot | `gm-sdc010` | 15 |
| `0x94000000` / `0x94100000` | MCP200 H.264 / its wrapper | `gm-h264e` `mcp200=on` | 29 |
| `0x94300000` | MCP100 local memory, +0x8000 mailbox, +0x20000 registers | RAM, `gm-mcp100` | 31 |
| `0x98200000` | FTSSP010, the NOR; select GPIO0 pin 14 | `gm-ssp-spi` | 6 |
| `0x98A00000` | FTSSP010 SSP2, I2S to the ADDA300 (PMU 0x8C-0x9C) | `gm-ssp` `gm8126=on` | 11 |
| `0x98300000` `98400000` `98500000` `98800000` `98900000` | UART0-4 | `serial-mm` | 9 10 20 21 22 |
| `0x99100000` / `0x99200000` / `0x99300000` | timers / watchdog / DDR | `gm-timer` `gm-wdt` `gm-ddrc` | 14 / 16 |
| `0x99400000` / `0x99700000` / `0x99800000` | GPIO0-2 | `gm-gpio` | 13 / 17 / 25 |
| `0x99500000` | FTINTC010 | `gm-intc010` | |
| `0x99600000` / `0x99900000` / `0x98D00000` | I2C / RTC / SAR ADC | `gm-i2c` `gm-rtc` `gm-saradc` | 18 / 5 / 40 |

- **Flash byte order.** The chip holds every 32-bit word byte-swapped,
  because the loaders read it in 32-bit SPI frames, most significant byte
  first; Linux reads bytes and swaps the headers itself (`winbond.c`
  `byte_swap()`). A dump taken through U-Boot is swapped back. In it the
  web partition is readable only after swapping.
- **Images.** A system header at 0 (`GM8126`, image addresses, `0x55AA` at
  0xFE); nsboot at 0x1000, `rom.bin` at 0x6000, U-Boot at 0xA6000 and
  Linux at 0xD6000, each behind a 256-byte header (magic `0x805A474D`,
  size at +8, a name).
- **nsboot** writes a DDR table and polls DDRC 0x04 bit 8, remaps DDR from
  0x10000000 to 0 (AHBC 0x88) and reads `rom.bin` by DMA, with dummies on a
  second channel. `rom.bin` changes the clocks, waiting in WFI for
  interrupt 8, and loads U-Boot to 0x04000000; it runs at 0x01000000.
- **CPU.** The kernel reads the TCM region registers (CP15 c9,c1) and
  `rom.bin` writes c1,c0,1, neither of which QEMU's arm926 has.
- **Capture** runs lists of words in DRAM: a status, DMA addresses, byte
  enabled register writes and the next list. Status 0x92000000 is a frame
  done; the driver looks on the frame-start interrupt. The size written is
  the crop size (0x18), not the active window (0x58).
- **MPEG-4** goes through the MCP100's mailbox like MJPEG (command 4 I, 5
  P, 6 not coded). The command is latched: creating an encoder clears the
  mailbox under a running job. `mpeg4-enc.c.inc` codes H.263-quantised I
  and P VOPs with zero motion against the driver's reconstruction buffer.
- **Ethernet** receives frames at half-word addresses: two bytes into a
  word-aligned buffer. The UART clock is
  30 MHz / (PMU 0x78[23:18] + 1), 16 from reset.
- **Clock gates** (PMU 0x38 / 0x3C, 1 = stopped): a gated block answers
  nothing. Watchdog, I2C, SDC, DMAC, Ethernet, GPIO, SSP0, RTC, ADC, scaler.
- **SD**: `-drive if=sd,format=raw,file=...` is a card in the slot,
  through PIO (FIFO threshold status) or the DMA controller's line 6. The
  FIFO's depth is in 0x9C (0x110, 16 words); 0x44 is the interrupt
  response time (0x42). Status bit 11, the card-detect pin, reads the way
  the board wires it, which the vendor driver is told at load time
  (`ftsdc010.ko is_micro=1`): r-nz9qyrtg's camera loads it so, and a card
  sets the bit (`gm-sdc010.cd-high`, the default); the TV-IP862IC's does not,
  and a card clears it (`-global gm-sdc010.cd-high=off`, ipctool#321).
- **ISP210** (`gm-isp210`), from the vendor `fisp_common.ko` (ISP v1.15)
  and the GM8125/GM8126/GM8128 data sheet (rev 0.4, chapter 20), checked
  against a TV-IP862IC's own register window (ipctool#321), enough for its
  whole start-up: with `sensor=ov9710` and the TRENDnet TV-IP862IC's flash
  (GM8128, `-global gm-sys8126.chip-id=0x81262200`) the vendor `vcd` opens
  `/dev/isp0`, `dvr_enc` and the rest, and capture, H.264 and MPEG-4 run.
  Events reach the interrupt word (0x3E8, write 1 to clear) only when
  unmasked (0x3EC, 1 = masked, `0x000F0000` from reset), and the frame
  and CMI ones also the status word (0x3E4) masked or not. Three lines
  share 0x3E8: misc (VSYNC 16, frame start 17 after the vertical blanking
  0x02C [23:16] programs, end 18, CMI done 24-26), sta (statistics 0, 4,
  8, 12) and fm (frame done 31). The driver ends with the mask the camera
  reads, `0x80088010` (`hal_isp_init` masks `0xCFDF9111`, `dev_init`
  unmasks `0x4FD70000`, then the statistics enables), so frame done stays
  masked and fm never fires, as on the camera; misc and sta each fire
  three times a frame there. Each statistic is done when the last line of
  its window has gone by, on its own sta interrupt (per window quarter or
  AF row unless 0x100 / 0x104 ask for the whole window, as that driver
  does: AE's window ends on line 712, AF's on 716, the histogram's on the
  last), when 0x000 [18:16] has it on; the mask only keeps it off the
  interrupt word. 0x3E0 has a ready bit per statistic, buffer and part;
  with the overwrite bit clear a buffer whose bits are still set is not
  written again. That driver overwrites and clears only the histogram's,
  so 0x3E0 reads 0x03FFFFFF / 0x0BFFFFFF, as on the camera. Here misc fires
  about twice a frame (the emulated handler often takes VSYNC and the
  start, 0.37 ms apart, in one go) and sta about 3.6 times (AWB is not
  frozen, so four sources, which end within a millisecond). 0x3D0 / 0x3D4 read the active window - 1 and the
  target size, 0x3D8 counts frames. The CMI is a command engine: per
  channel a list of `0x000F0000 | register`, value pairs in DRAM (list
  address >> 2 at 0x280 / 0x288 / 0x284), started by 0x004 and ended by a
  word with bits 31:30 set; the driver sleeps until it is done. The
  statistics measure the scene (`hisi-scene`, as on the GM813x) through
  the OV9710's exposure (0x16:0x10 plus the dummy rows 0x2E:0x2D, gain
  0x00) and the raw gains: AE records (a Y sum a window in the mode
  `ae_init` picks), AWB records (20-bit R, G, B sums over half the
  window's pixels) and a 64-bin histogram, the layouts the vendor
  `fisp_gm_ae.ko` / `fisp_gm_awb.ko` parse. AE's Y is after the colour
  gains (0x098 / 0x09C), AWB's sums before them. Written during frame n,
  the colour gains show in frame n + 1, the OV9710's gain in n + 2 and its
  exposure in n + 3. Both were measured on the TV-IP862IC
  (OpenIPC/linux#976); where the histogram is taken was not, and here it is
  before the colour gains. On the TV-IP862IC's flash
  both converge (AE at its target of 70, AWB to the gains that cancel
  the light's tint, in the raw R and B gains 0x090, as the camera keeps
  them) and the capture paints the scene through the gains they set,
  which the vendor H.264 then carries (`-global gm-h264e.dump=DIR` to see
  it). Registers the driver never writes read the data sheet's reset
  values. Against the camera's window, of the 988 words that hold still
  there in 0x000-0x7FF and 0x4800-0x4FFF, eight differ: the AWB's gains
  and freeze state, three words of a table read while in use (on the
  chip a LUT read while the ISP runs returns the entry the pipeline is
  using: every gamma word read there is a word of the same table), and
  0x280, 0x3E4 bits 29:28 (AHB idle) and 0x3F4, which nothing reads. The
  BME window (0x92D00000) is mapped by the driver and never touched, so
  it stays unmodelled.
- **Audio** (`snd_ftssp010.ko`, `snd_fi2s_adda300_c0.ko`): SSP2 is an
  older FTSSP010 than the GM813x's -- CR2 bit 0 alone runs both
  directions, the thresholds are ICR [11:8] / [15:12] -- and an I2S slave
  of the ADDA300 codec, which is five PMU registers, 0x8C-0x9C. Its master
  clock is PLL2 / (0x78[29:24] + 1), gated by 0x3C bit 23; 0x8C [7:4] /
  [15:12] code the record / playback rate as a ratio of it (4: 1500,
  8: 544, otherwise 750), which the model rounds to the standard rate
  nearest. The rest is as on the GM813x ([Audio](#audio)): a tone in, the
  TX FIFO out to `-audiodev`. The vendor application opens `/dev/dsp2` at
  8 kHz mono for both ways at once, and its DMA runs a period at a time.
- **SSP**: the flash select passes through it, so that a fast read's dummy
  byte is the eight transfers `m25p80` counts. The vendor code only reads
  with 0x03; OpenIPC's U-Boot uses 0x0B.

Assumed: the chip ID (`0x812620`, MP), PLL1 reading back shifted left by
one (with both, `rom.bin` and the kernel agree on every clock), and the 4:2:2
chroma order, which the picture and the encoders share. Not modelled: the
ISP210's image pipeline itself (its colour matrix, gamma and the rest act
through the scene's own rendering, not the registers) and its BME at
0x92D00000, LCD, TV encoder, NAND, the deinterlacer. The vendor application's JPEG snapshot times out once at
start.
