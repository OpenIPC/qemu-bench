# Novatek NT9856x (`nt98560`, `nt98561`, `nt98562`, `nt98566`), NT9852x (`nt98523`, `nt98525`, `nt98528`, `nt98529`), NT98532 / NT98533 (`nt98532`, `nt98533`), NT9832x (`nt98321`, `nt98323`), NT98332 (`nt98332`) and NT98633 (`nt98633`)

Novatek's NT9856x IP-camera SoCs (internal name NA51089): one Cortex-A9
with DDR in the package and Novatek's own peripheral blocks from
`0xF0000000`. One machine file (`hw/arm/novatek.c`) covers the family with a
table entry per part. It boots the OpenIPC `nt98562_lite` / `nt98566_lite`
kernel with its root on the emulated SPI NOR, Ethernet up and an SD card,
and boots a
whole flash image through the vendor U-Boot, on SPI NOR or (the 566 boards)
SPI NAND with a UBIFS root. What is left is in
[Not modelled](#not-modelled). [NT9852x](#nt9852x-na51055--na51084)
(NA51055) is the same die with two cores and a few blocks added or moved.
[NT98533](#nt98533-ns02501) (NS02501) is
the same peripherals around two Cortex-A32s; [NT98332](#nt98332-na51103)
(NA51103) is an aarch64 NVR die, and [NT98633](#nt98633-na51090) (NA51090)
its four-core relative.

## What the SDKs support

| Archive | Chip | What it has |
|---|---|---|
| `NT9856x-…-002.zip` → `na51089_linux_sdk_glibc_v1.01.002` | NA51089 (NT98560/561/562/566) | Kernel 4.19.91 and U-Boot 2019.04 source, board configs `configs/Linux/cfg_56*/nvt-*.dtsi`, loader control flow |
| `nt9856x_linux_sdk_v1.01.007.rar` | NA51089 | Newer loaders (≥ v1.01.003 for the newer in-package DDR), `NT98560_DataSheet_Register_Map.pdf`, the toolchains (`arm-ca9-linux-{gnueabihf,uclibcgnueabihf}` 8.4, a Linaro 6.4 `arm-eabi` for the loader), and the three tarballs below |
| → `nt9856x_linux_sdk_release_{uclibc,glibc}_v1.01.007` | NA51089, NA51103 | Kernel 4.19.91 and U-Boot 2019.04 source, as in v1.01.002. The U-Boot also carries NA51103: `arch-nvt-na51103_{a32,a64}` headers, `board/novatek/nvt-na51103{,-a64}`, `nvt-na51103_a32_*` defconfigs, and drivers (`eth_na51103.c`, SPI NOR / NAND, SDIO). The kernel has no NA51103 platform |
| → `nt9856x_loader_release_v1.01.007` | NA51089 | The loader's source (`bl_func.c`: FDT, U-Boot and SHMINFO), the DDR tables (`Tools/ConfigRam/560/*.ini`) and `bfc`; the DDR training is a closed library |
| `ns02501_linux_sdk_release_uclibc_v3.07.101` | NS02501 (NT98532 / NT98533) | Kernel 5.10.168 (`mach-nvt-ivot`, `CONFIG_NVT_IVOT_PLAT_NS02501`), U-Boot 2021.10 (`arch-nvt-ns02501_a32`, `nvt-ns02501_a32_{nor,nand,emmc}_defconfig`), board configs `cfg_53{2,3}_*`, HDAL. No toolchain: the SDK names `arm-ca32-linux-gnueabihf-10.4.0` |
| `ns02501_loader_v3.07.101` | NS02501 | The loader's source, as NA51089's (`bl_func.c`, `bl_lowlevel_init.c`) |
| `NT98533.zip` | NS02501 | `NT98533_DataSheet_Register_Map.pdf`, Boot ROM, boot loader and U-Boot guides, pinmux sheets |
| `NT9856x-…-000/001.zip` | NA51089 | Prebuilt NVTPACK images `FW9856{2,6}A.bin` (562 NOR, 562 NAND, 566 NAND) and loaders |
| `NT9852X_SDK_FULL_from_Marcin_W.tar.gz` → `na51055_linux_sdk`, `na51055_ldr` | NA51055 / NA51084 (NT98520/523/525, NT98528/529) | Kernel 4.19.91 (`CONFIG_NVT_IVOT_PLAT_NA51055`) built, with its `uImage`, `vmlinux`, `System.map` and 308 modules; U-Boot (also carrying NA51000/51068/51089/51090/51102/51103 trees), RTOS, HDAL with 152 samples, board configs `cfg_*` / `cfg_528_*` / `cfg_529_*`, and in `output/` a whole NT98529 NAND image `FW98529A.bin`. Loader source with prebuilt `LD98520A.bin` / `LD98525A.bin`. Also the release tarballs `nt9852x_linux_sdk_release_{glibc,uclibc}_v2.05.009`, `nt9852x_loader_release_v2.05.013` and the toolchain |
| `NT9832x_SDK_release_v1.02.0{13,24}` | NA51068 (NT98321/323/621/623) | A dual-A9 DVR part with Faraday IP at `0xFExx0000`: `software/board/na51068_linux_sdk.tar.bz2` (kernel 4.9.118 source, U-Boot, board trees `cfg_9832{1,3}_*`, HDAL), `NT9832x_DataSheet_Register_Map.pdf`, schematics. See [NT98323](#nt98323-na51068) |
| `NA51023_BSP` | NT96672 | MIPS 24KEc running uITRON/eCos; not Linux, out of scope |

The OpenIPC kernel (branch `novatek-nt9856x` of `openipc/linux`) is the
v1.01.002 SDK kernel. NA51023 and NA51055 use NA51089's register offsets
(NA51023 at `0xC0000000`), so the blocks here are not 51089-only;
NA51055's deltas are in [NT9852x](#nt9852x-na51055--na51084).

## Machines

| Machine | Chip ID (TOP +0xF0 [31:16]) | DDR in the package | Emulated: Linux / HDAL |
|---|---|---|---|
| `nt98562` | `0x7021` | 64 MiB DDR2 (SDK: 30 / 34 MiB) | 128 / 96 MiB |
| `nt98566` | `0x7021` | 128 MiB DDR3 (SDK: 32 / 96 MiB) | 128 / 96 MiB |
| `nt98560` | `0x7021` | 512 MiB (SDK `cfg_560_IPCAM1_EVB`: Linux 256 MiB) | 256 MiB / the rest |
| `nt98561` | `0x7021` | 64 MiB (SDK `cfg_561_IPCAM1_EVB`: Linux 30 MiB) | as `nt98562` |

The part number is only U-Boot's build-time `_CHIP_NAME_`: NT98560 and
NT98561 are the same die and chip ID as NT98562 / NT98566, with the
packages' DDR. Their machines differ in the RAM size and the memory split
alone.

The SDK's memory tables (`nvt-mem-tbl.dtsi`) give Linux 30 or 32 MiB and
the HDAL media pool the rest. That is too little to run the HDAL samples
and their files beside the media modules, so both machines get 224 MiB by
default, more than the packages hold: Linux the first 128 MiB, and the
96 MiB media pool (`/hdal-memory`) after it. A larger `-m` grows the
pool. With less (`-m 64M` or `128M`, the packages' sizes) the machines fall
back to the SDK's split. The vendor firmware boots with its own device
tree and its own split.

The CPU is QEMU's Cortex-A9 with its MIDR set to r4p1. QEMU's default is
r0p0, and Linux's `arm_global_timer` refuses anything before r2p0 (a
comparator erratum), which leaves `sched_clock` on 100 Hz jiffies. The part's
real revision is not documented; r4p1 is the last A9 release.

## Memory map

From `nvt-basic.dtsi`, `nvt-peri.dtsi` and U-Boot's
`arch-nvt-na51089_a32/IOAddress.h`; IRQs are GIC SPI numbers.

| Block | Base | IRQ | Model |
|---|---|---|---|
| DDR | `0x00000000` | | RAM |
| DDR controller | `0xF0000000` | 33 | storage |
| TOP (pinmux, chip ID) | `0xF0010000` | | `nvt-top` |
| CG (clocks, PLLs, resets) | `0xF0020000` | | `nvt-cg` |
| PAD | `0xF0030000` | | storage |
| Novatek timer | `0xF0040000` | 0 | `nvt-timer` |
| WDT | `0xF0050000` | 57 | `nvt-wdt` |
| RTC + power button | `0xF0060000` | 56 | `nvt-rtc` |
| GPIO | `0xF0070000` | 24 | `nvt-gpio` |
| UART1 / 2 / 3 | `0xF0290000` / `0xF0300000` / `0xF0310000` | 43 / 44 / 45 | 16550, reg-shift 2 |
| Ethernet (DWC EQoS) + PHY | `0xF02B0000`, `0xF02B3800` | 34 | `nvt-eqos` |
| SPI NOR / NAND controller | `0xF0400000` | 29 | `nvt-flash` (NOR, or a W25N SPI NAND) |
| SDIO 1 / 2 | `0xF0420000` / `0xF0500000` | 30 / 31 | `nvt-sdio`, an SD card from `-drive if=sd,index=0` / `1` |
| SDIO 3 (eMMC host) | `0xF0510000` | 32 | `nvt-sdio`, an eMMC from `-drive if=sd,index=2` |
| PWM | `0xF0210000` | 26 | `nvt-pwm` |
| I2C 1 / 2 / 3 | `0xF0220000` / `0xF0350000` / `0xF03A0000` | 41 / 42 / 60 | `nvt-i2c` (`/dev/i2c-0..2`); `sensor=` puts a sensor on the first, `ptz=` a stepper driver on the third |
| SPI 1 / 2 / 3 | `0xF0230000` / `0xF0320000` / `0xF0340000` | 35 / 36 / 37 | `nvt-spi` (`spi0..2`); `lens=` puts a lens driver on the second |
| USB 2.0 (FOTG200) | `0xF0600000`, alias `0xFF600000` | 27 | `nvt-usb`, host side; devices from `-device usb-*` |
| OTP / eFuse | `0xF0660000` | | `nvt-otp`, blank |
| Random number generator | `0xF0680000` | | `nvt-rng` |
| Crypto (AES, DES, 3DES) | `0xF0620000` | 38 | `nvt-crypto` |
| Hash (SHA-1/256, HMAC) | `0xF0670000` | 28 | `nvt-hash` |
| RSA | `0xF06A0000` | 20 | `nvt-rsa` |
| SIE 1 / 2 / 3 (sensor capture) | `0xF0C00000` / `0xF0D20000` / `0xF0D30000` | 1 / 2 / 3 | `nvt-media` |
| IFE / DCE / IPE / IME | `0xF0C70000` / `0xF0C20000` / `0xF0C30000` / `0xF0C40000` | 8 / 7 / 5 / 6 | `nvt-media` |
| ISE / 2D graphics (2 engines) | `0xF0C90000` / `0xF0C80000`, `0xF0D10000` | 21 / 18, 19 | `nvt-media` |
| H.26x / JPEG codec | `0xF0A10000` / `0xF0A00000` | 16 / 17 | `nvt-media` |
| EAC / DAI (audio) | `0xF0640000` / `0xF0630000` | — / 15 | `nvt-audio` |
| IDE (display engine) | `0xF0800000` | 48 | `nvt-ide`, on QEMU's console |
| MIPI DSI | `0xF0840000` | 50 | `nvt-dsi` |
| AI: NUE / NUE2 / CNN | `0xF0C60000` / `0xF0D50000` / `0xF0CB0000` | 14 / 13 / 11 | `nvt-media`, `nvt-ai` |
| CSI, LVDS, sensor PHY, TGE, SIF | | | `nvt-media`, storage |
| On-chip SRAM | `0xF07C0000` | | — |
| A9 MPCore (SCU, GIC, timers) | `0xFFD00000` | PPI 11 / 13 | `a9mpcore_priv` |
| PL310 | `0xFFE00000` | 96 | `l2x0` |

The rest of `0xF0000000`–`0xF1FFFFFF` reads as zero and is logged under
`-d unimp`. The kernel's `plat-na51089/hardware.h` and U-Boot's
`IOADDR_GIC_REG_BASE` still say the GIC is at `0xF1500000`. That is a
leftover: the device tree and U-Boot's own `SCU_BASE_ADDR` (`na51089_regs.h`)
put the MPCore at `0xFFD00000`, and nothing on the boot path touches
`0xF1500000`.

## The device tree

The OpenIPC uImage has no appended DTB, and on silicon the loader hands
U-Boot one from flash. With `-kernel` the machine builds one from the SDK's
board files, keeping only what is modelled. Things the kernel depends on:

- Root `compatible = "novatek,na51089", "nvt,ca9"`. `mach-nvt-ivot/board-dt.c`
  matches `nvt,ca9`.
- Node names are the vendor's. The clock driver registers each gate under a
  device name such as `f0290000.uart`, and the drivers look their gate up by
  that name.
- `nvt,core_clk` (the CG node) comes before `nvt,periph_clk` in the tree. The
  periph_clk init reads CG through the base the core_clk init maps, and
  `of_clk_init()` runs them in tree order. With the order reversed the kernel
  faults in `get_periph_clk()` before the console is up. `fdt_add_subnode()`
  puts each new node first, so the code creates the two in reverse.
- The `nvt,nvt_top` node has three reg pairs (TOP, PAD, GPIO).
  `nvt_get_chip_id()` reads all six cells.
- The `nvt,nvt_top` node has the board's pinmux children
  (`nvt-top.dtsi`). Without them the pinctrl probe fails with -ENOMEM. The
  driver takes each child's index as its function ID, so the order matters
  too.
- `memory` is the Linux part of DDR, and `hdal-memory/media` is the rest,
  for the vendor modules.
- `nvt_memory_cfg/dram` is the whole of it, as the vendor U-Boot reports
  it (`nvt-mem-tbl.dtsi`: 128 MB on `cfg_566_IPCAM1_EVB`, 64 MB on the
  562's). OpenIPC's `load_novatek` reads it to tell a 64 MB board from a
  128 MB one. It is the machine's RAM, so `-m 64` reads as a 64 MB board
  and the default 224 MB as more than the package holds.

`-dtb` overrides it, for example with a DTB extracted from a vendor
`FW9856xA.bin` (partition 0 of the NVTPACK).

## Clocks and timers

The kernel's clocksource and clockevents are the A9 global timer and TWD, at
`periph_clk = cpu_clk / 8`. The clock driver computes `cpu_clk` from CG:
`SYS_CLK_RATE[1:0] = 1` selects PLL8, whose rate is `12 MHz * ratio /
131072`, with the ratio in bytes at CG `+0x4420/0x4424/0x4428`. QEMU's
a9mpcore runs both timers at a fixed 100 MHz, so `nvt-cg` resets PLL8 to
ratio `0x855555` (800 MHz) instead of the silicon's 960 MHz (`0xA00000`).
With the real ratio, every delay and jiffy would run 20% slow.

The Novatek timer block at `0xF0040000` (`nvt-timer`, SPI 0) is not
Linux's clock. U-Boot and the HDAL use it. It has twenty up-counting
timers, laid out as the HDAL's `timer_reg.h` gives them:

- **Global registers:** STS (`0x10`, write 1 to clear), INT (`0x20`, the
  enables for this core) and CLKDIV (`0x30`).
- **Per timer n at `0x100 + 0x10n`:** CTRL (enable, free run, clock from
  divider 1), TARGET, COUNTER and RELOAD.
- **Clocks:** divider 0 runs at a fixed 1 MHz. Divider 1 runs at
  `3 MHz / ([15:8] + 1)`, which is 1 MHz at reset.
- **Counting:** a timer counts from 0 to TARGET, then sets its STS bit.
  A one-shot timer then stops, with its enable bit reading clear. A
  free-running timer wraps to 0 and goes on.

`timer_cfg()` polls CTRL after every enable and disable, so both take
effect at once. When divider 1's rate changes under a running timer, it
continues from its count at the new rate.

Timer 0 is the system timer. The loader leaves it running free at
1 MHz with the full 32-bit target, and the model resets it that way.
Three things rely on it:

- The vendor U-Boot reads COUNTER 0 (`0xF0040108`) as microseconds since
  power-on, for its `boot time` stamps and `timer2_delay()`.
- `nvt_get_cpu_freq` also reads it.
- The HDAL's `timer_open_sys_timer()` reads it too. Before the model, it
  printed `TIMER_0 is not configured` on the vendor NAND firmware, and
  U-Boot printed `boot time: 0(us)`.

The machine's device tree has the vendor node (`timer@f0040000`,
`nvt,nvt_timer`), which the release's `kdrv_comm.ko` binds. That build has
`CONFIG_NVT_SMALL_HDAL`, so it has no `/proc/nvt_timer_module`.

Three tests cover the timer:

- `test-novatek-boot.sh` checks that timer 0 counts about a million
  across a one-second sleep, and that the driver binds.
- `test-novatek-uboot.sh` checks that the vendor U-Boot's stamps count up.
- `test-novatek.py` checks it at register level: the one-shot and
  free-running timers with SPI 0, divider 1, RELOAD, and reset.

## Device notes

- **`nvt-wdt`.** Every CTRL write must carry the key `0x5A96` in [31:16]. The
  count runs at 12 MHz / 1024 (its `prescaler` property; NA51090 / NA51103
  count at 12 MHz / 2048, their `plat-*/wdt_reg.h` `WDT_SOURCE_CLOCK`, and
  their machines set 2048, or the kernel's 80 s default expires after 40)
  up to `(MSB << 12) | 0xFFF`, and expiry either
  interrupts or resets. A write of 1 to MANUAL (`+0x0C`) resets at once
  while the watchdog is enabled; the kernel's restart hook uses it. The
  driver is a module (`na51055_wdt.ko`).
- **`nvt-rtc`.** Writes to TIMER, DAYKEY and PWRALM (the power-on alarm,
  which the driver's wake alarm uses) are shadowed until a CSET commits
  them. PWRALM and the daily ALARM go off on the RTC clock, setting the alarm
  status and, with CTRL's alarm enable, SPI 56. CSET completion is an
  interrupt the driver sleeps on before every access, so it has to fire. A key other than `0xA`, or an
  oscillator config other than `0x9`, makes the driver treat the RTC as
  power-lost and reset it to 1970. The model presents both, with the host's
  time. Reboot goes through the RTC: the vendor reboot notifier arms the
  power-on alarm three seconds ahead and powers off through PWBC, so a
  power-off with the alarm armed is a reset and one without it is a shutdown
  (`poweroff`). Without an RTC node the notifier dereferences a NULL base
  and the kernel panics on `reboot`.
  `rtc-crystal=off` models a board with no 32 kHz crystal, as on the XM
  IVG-N8S (OpenIPC/firmware#2865). Nothing in the RTC domain is clocked:
  the time stands still, a software reset or a CSET never completes (SRST
  and STATUS bit 1 stay set, CSET stays set and never raises CSET done), and
  with no battery the key and the oscillator setting read 0. The stock
  kernel then logs `RTC s/w reset timeout` at probe, registers `rtc0`
  anyway, and spins in `rtc_trigger_cset()` on the first write (`hwclock
  -w`, or NTP's `sync_hw_clock`) and on `reboot`.
- **`nvt-gpio`.** Eight 32-pin groups (C, P, S, L, D, H, A, DSI at
  `0x00`–`0xE0`), with DATA/DIR/SET/CLR words per group. Only 40 pins can
  interrupt, through a fixed table (`nvt_gpio_irq_table`), all on SPI 24.
  QOM lines `in`/`out` are numbered by pin, at `/machine/nvt-gpio`. An
  `out` line is the pad driver: the latch while the pin is an output, low
  while it is an input or after a reset. An input nothing drives reads 0.
  On the NT9856x and NT9852x machines `gpio-high=9/0x81` lists the pins
  the board pulls up instead (numbers as in the device tree, `/` between
  them: here C_GPIO 9 and D_GPIO 1).
  NA51103 (`layout` 1) has twelve words per array, so DIR/SET/CLR sit at
  `0x30`/`0x60`/`0x90`; its pins are C, J, P, E, D, S at `0x00`–`0xA0`,
  and 99 of them interrupt (its own `nvt_gpio_irq_table`), with status
  and enable words per CPU (`0xC0`/`0xD0`, `0x100`/`0x110`) and the
  type, polarity and edge words at `0x120`/`0x130`/`0x140`.
- **UARTs.** 16550 registers at a stride of 4. `nvt_serial.c` adds DMA
  registers at `+0x80`, which read zero here, so the driver stays in PIO.

## SPI NOR and the flash controller

`nvt-flash` is the controller at `0xF0400000` with the boot NOR behind it,
backed by `-M nt98562,flash-file=img`. Erases and programs are written
through to the file, which must be a power of two from 1 to 32 MiB. The
controller sequences operations: software loads COMMAND, ROWADDR (the flash
address, sent MSB first in `MODULE0.row_addr + 1` bytes) and DATALEN, then
writes an operation code with OPER_EN into CTRL0 (`nvt_flash_spi_cmd.c`).
Command, command+address, dummy clocks, read and write of N bytes (through
the 16-word PIO FIFO or by DMA), status read, auto-status poll and block
erase are modelled. Each operation ends with CTRL_STS bit 12, which raises
SPI 29. The driver sleeps on that interrupt after every operation. CS is
either the controller's, per operation, or software's (SPI_CFG bit 1 for
manual, bit 4 for the level). A read holds CS low across CMD_ADDR, DUMMY_CLOCK
and READ_N.

The kernel's `spinor.c` with `trace-stdtable` matches a flash on the
capacity byte alone. So the default JEDEC ID is a Winbond W25Q of the
image's size, and an 8 MiB part is "STDR64FW": dual-output reads (0x3B), 64
KiB 0xD8 erases. The MTD is named after `nvt-devname`, so OpenIPC's command
line is
`mtdparts=spi_nor.0:256k(boot),64k(env),2048k(kernel),5120k(rootfs),-(rootfs_data)`.

Writes from busybox `flashcp` go out as 256-byte DMA page programs. It pads a
short last buffer to 4 KiB, as on silicon. Smaller writes are PIO programs.
`test-novatek-boot.sh` checks both kinds against the image file.

## SPI NAND

The 566 boards (`cfg_566_IPCAM1_EVB`) boot from SPI NAND on the same
controller, which `spinand.c` (kernel and U-Boot) switches to NAND mode:
`MODULE0` bit 19 (`nand_type`) set, bit 20 (`spi_flash_type`) clear. A
`flash-file` with one of these lengths is a SPI NAND. It is the part
`flash-jedec` names, or else the first part in the table with its length.

| Part               | `flash-jedec` | Data only | With OOB | OOB |
|--------------------|---------------|-----------|----------|-----|
| FORESEE F35SQA512M | `0xCD7000`    | 64 MiB    | 66 MiB   | 64  |
| Winbond W25N512GV  | `0xEFAA20`    | 64 MiB    | 66 MiB   | 64  |
| Winbond W25N01GV   | `0xEFAA21`    | 128 MiB   | 132 MiB  | 64  |
| Winbond W25N02KV   | `0xEFAA22`    | 256 MiB   | 264 MiB  | 64  |

All of them have 2 KiB pages and 128 KiB blocks. The image is either the
data alone, with the OOB kept in memory as erased, or every page followed by
its OOB (2112 bytes a page). The chip is modelled at the SPI byte level. It
has a 2112-byte cache register, PAGE DATA READ (`0x13`), the cache reads
(`0x03`/`0x0B`/`0x3B`/`0x6B`: column, dummy, data) and the program loads,
which AND into the page as NAND does. PROGRAM EXECUTE (`0x10`) and BLOCK
ERASE (`0xD8`) need WEL. The feature registers are GET/SET FEATURE at
A0/B0/C0. B0 resets to `0x18` (ECC-E, BUF), so the drivers pick on-die ECC,
and the status never reports an ECC error. Block protection (A0) is storage
only.

In NAND mode the controller changes how some operations go out on the bus,
which the drivers rely on:

- a status read is GET_FEATURE plus the feature address: two command bytes
  for CMD_STS, AUTO_STATUS and BLK_ERSE's poll (`0x0F 0xC0`);
- READ_ID clocks one address byte before the ID;
- `0x16` DATA_RD3 is a whole page read. It sends cmd 1 (PAGE READ) and the
  3-byte row, polls cmd 2 + cmd 3, then sends cmd 4 (cache read x4), the
  2-byte column and a dummy byte. DATALEN bytes go to DMASTART and the
  page's OOB to the spare SRAM at `+0x200`; a column in the OOB fills the
  spare SRAM alone. COMMAND2's cmd 5 + cmd 6 (`+0xB4`) then read the status
  into CTRL_STS[7:0], where the driver looks for ECC bits;
- `0x15` SPI_PROG_CMD is a whole page program. It sends cmd 1 (WEN), then
  cmd 2 (load x4) with the column, DATALEN bytes from DMASTART and the spare
  SRAM as the OOB, then cmd 3 (PROGRAM EXECUTE) with the row, and polls
  cmd 4 + COMMAND2[7:0].

The spare SRAM holds the OOB byte for byte: the drivers copy it word by word
to and from their page buffer (`nand_cmd_write_spare_sram`). Sub-page and
OOB-only writes take the manual-CS path in NOR mode instead (CMD_ADDR,
WRITE_N, then CMD_ADDR `0x10`). It needs nothing NAND-specific from the
controller.

The OpenIPC nt9856x kernels are built without `CONFIG_MTD_SPINAND`, so the
NAND is exercised with the vendor firmware: the SDK's 566_NAND
`FW98566A.bin` through `nvtpack2flash.py`. The vendor U-Boot probes the
W25N01GV, reads the kernel from NAND and boots it. Linux attaches UBI on
the rootfs partition and mounts UBIFS read-write as root, then reaches the
vendor shell. Its writes go back to the image file and are there on the
next boot. The only UBI complaint, "could not find any anchor PEB", comes
from the vendor image, which leaves UBI no free PEB for a fastmap.
`qemu-boot/test-novatek-nand.sh --flash nand.bin` runs the whole check.
U-Boot round-trips 256 KiB through `nand erase/write/read` and `crc32`,
and the image file holds it afterwards. Linux keeps a file on UBIFS across
`reboot -f`. The test takes about 20 s. `test-novatek.py` plays the
drivers' register sequences against both image formats in CI.

### NAND boot on every machine

Every Novatek machine takes a 64, 128 or 256 MiB `flash-file=` as SPI NAND
(the parts above). The loader stand-in then reads the tree from block 2 and
`partition_uboot` from the tree's `nand` node, and SHMINFO tells U-Boot it
booted from SPI NAND. `test-novatek.py` (`test_nand_stand_in`) checks that
on all six machines. What has booted from NAND:

| Machine | Firmware | Result |
|---|---|---|
| `nt98566`, `nt98562` | SDK `FW98566A.bin` (`nvtpack2flash.py`) | U-Boot, kernel, UBIFS root, read-write |
| `nt98566`, `nt98562` | Dahua `DH_IPC-HX2X4X-Taylor…260225.dump` (a raw 128 MiB dump, used as is) | Dahua U-Boot, its RSA-checked second stage, kernel, squashfs root and UBIFS from NAND, Ethernet; see below |
| `nt98528`, `nt98525` | NT9852x SDK `output/packed/FW98529A.bin` (`nvtpack2flash.py`) | U-Boot 2019.04, kernel and ramdisk from NAND, both cores, UBI on `rootfs1` and `app`, UBIFS mounted, Ethernet |
| `nt98533` | the NS02501 SDK built with `build-ns02501-sdk.sh --nand` | U-Boot 2021.10, kernel 5.10 and ramdisk from NAND; Linux's read of the kernel partition matches the image byte for byte |
| `nt98332` | none | no NAND firmware or NA51103 kernel with a SPI NAND driver exists here (Xiongmai's has only `nvt,nvt_spinor`); the stand-in is covered by `test-novatek.py` |

On `nt98525` the NT98529 pack's tree carries NA51084's SD pad drive
strengths, so it logs about 50 `No Valid DS value` lines (see
[NT9852x](#nt9852x-na51055--na51084)).

**The Dahua dump** (NT98566, `BIN_NAME = FW98566A`, 128 MB): its tree
keeps the SDK's `partition_uboot` (`0xC0000`, Dahua's mini-Boot, a plain
U-Boot), so it boots straight from the dump:

```bash
cp DH_IPC-HX2X4X-Taylor_MultiLang_PN_V2.840.0000000.26.R.260225.dump dh.bin   # writes go to the image
qemu-system-arm -M nt98566,flash-file=dh.bin -nographic -serial mon:stdio \
    -nic user -action watchdog=none
```

The loader slot at 0 holds Dahua's JSON hardware description instead of
a loader, which the stand-in does not need. Dahua's second-stage U-Boot
blanks `console=` in the kernel command line, so Linux prints nothing
after "Uncompressing Linux". Its log is in RAM: `pmemsave` the 128 MB
and read the 4.19 printk records. `syslog`, `config` and `backup` are all
zeros in the dump. The kernel finds no UBI there and the userland
formats them, which is the dump's doing, not the NAND model's. U-Boot arms
the watchdog for about 84 s. `rcS` feeds it once ("the watchdog timeout is
only 65 s, feed it once before sonia starts") and leaves the rest to
Dahua's application `sonia`, which never takes over under QEMU. So the
board resets about 84 s after U-Boot unless the watchdog action is
`none` or `pause`.

## Flash boot

On silicon the mask ROM loads the 32 KiB loader (`LD9856xA.bin`) into SRAM.
The loader trains DDR with closed libraries and then, per `bl_func.c`:

1. copies the FDT from the fixed `fdt` partition to `/nvt_memory_cfg/fdt`:
   flash `0x10000` on NOR, block 2 (`FDT_OFFSET`, `0x40000`) on NAND;
2. loads `partition_uboot` (from the tree's `nor` or `nand` node) to
   `/nvt_memory_cfg/uboot`, unpacking it if it is BCL1. The 566 NAND image
   stores it plain;
3. fills the 328-byte SHMINFO at `/nvt_memory_cfg/shmem`;
4. calls U-Boot's entry.

DDR needs no training here, so with `flash-file=` and no `-kernel` the
machine does steps 1–4 itself and leaves `ldr pc, [pc, #-4]` plus U-Boot's
address at 0 for the CPU to start on. The SHMINFO is what U-Boot's
`nvt_shminfo_init()` hangs without: `"LD_NVT"` at +0 and the FDT address at
+44 (`arch/arm/include/asm/nvt-common/shm_info.h`). `boot.LdStorage` at +42
says 3 (SPI NOR) or 2 (SPI NAND).

BCL1 is Novatek's container, as the SDK's `build/nvt-tools/bfc` writes
it: 16 bytes of header, then the data.

| Offset | Field |
|---|---|
| 0 | `"BCL1"` |
| 4 | checksum, little-endian 16-bit: makes the sum over the container's little-endian 16-bit words, each plus its index, 0 mod 65536 (`nvtpack_calc_nvt_sum`; a last odd byte is not counted) |
| 6 | algorithm, big-endian 16-bit |
| 8 | uncompressed size, big-endian |
| 12 | compressed size (the data after the header), big-endian |

Both algorithms the loader knows are unpacked here:

- **9 (`bfc c lz`).** An LZ77 with a marker byte and 7-bit variable-length
  lengths and offsets (U-Boot's `lz_uncompress`).
- **11 (`bfc c lzma`).** An LZMA "alone" stream: the properties byte
  (`0x5D`), the 32-bit dictionary size and the 64-bit unpacked size, all
  little-endian, then the range-coded data. `bfc` fills in the size; an
  unknown size (all ones) with an end marker unpacks too. The loader
  passes the data after the BCL1 header, with both sizes from the header,
  to the mask ROM's decoder (its address is the word at `0x7FD0`,
  `rom_lzma_inflate`). U-Boot's `lzmaBuffToBuffDecompress()` takes the
  same stream for the SDK's LZMA RTOS images. `python3 -c 'import lzma'`
  with `format=lzma.FORMAT_ALONE` writes it, with the size field left
  unknown.

A plain U-Boot is copied by its own length: the loader reads `HEADINFO`
at image `+0x300` (`BIN_INFO_OFFSET_UBOOT`, U-Boot's `nvt_headinfo.c`)
and copies `BinLength` (`+0x368`) bytes. The SDK's build writes that
field and the checksum after linking (`encrypt_bin SUM u-boot.bin 0x350`);
a raw `u-boot.bin` has `0xFFFFFFFF` there. The stand-in copies the whole
partition instead, so it does not show a missing length.

The loader's normal boot does not check the BCL1 checksum (only its
update path does). It reads the compressed U-Boot from flash as
`ALIGN_CEIL(compressed size, block size)` bytes from the partition's
start, which does not count the 16-byte header: an image whose last 16
bytes fall past that boundary loses them on silicon. The stand-in reads
the whole partition, so it does not show that.

### Xiongmai's layout

Xiongmai's NT98562 / NT98566 cameras (the boards OpenIPC supports) have
no `fdt` partition. Their loader (`loader.bin.img`, flash 0–`0x10000`)
carries the board's device tree itself, plain, behind an `"XMFDT562"` tag
at loader `+0x8000`. U-Boot follows the loader at `0x10000` as
`partition_boot`, whose node has an `lzma` property: the partition is an
LZMA "alone" stream, size unknown, with an end marker. The environment
is at `0x30000`. With no tree at flash `0x10000` the machine looks for
one in the loader (the first FDT there with `/nvt_memory_cfg`), takes
`partition_boot` when there is no `partition_uboot`, and unpacks it as
LZMA when the node says `lzma` (refusing it if it does not unpack).

A Xiongmai upgrade's `*.img` files are uImages whose load address and
entry point are the region's start and end in the flash.
`qemu-boot/xmimg2flash.py` lays them out, optionally with raw files at
given offsets (`FILE@OFFSET`):

```bash
python3 qemu-boot/xmimg2flash.py -o xm.bin u/loader.bin.img \
    u/u-boot.bin.img u/u-boot.env.img u/romfs-x.squashfs.img \
    u/user-x.squashfs.img u/web-x.squashfs.img u/custom-x.squashfs.img
FLASH=xm.bin bash qemu-boot/run-nt98562.sh
```

With the 80N40 board's firmware (`IPC_NT98562_80N40_S38`, U-Boot 2019.04
of December 2021) Xiongmai's U-Boot comes up, probes the W25Q64, reads
its environment, loads `boot/uImage` from the romfs and starts it. Its
kernel then prints nothing, and within two minutes the board resets;
that part is not investigated.

The SDK ships NVTPACK update packages, not flash dumps.
`qemu-boot/nvtpack2flash.py FW98562A.bin nor.bin` lays one out the way the
vendor U-Boot's updater writes it. It places each partition where the
pack's own device tree says (`nvtpack/index/idN` → `partition_<name>`) and
strips the 64-byte CKSM header from the rootfs and app images. Booted with
`FLASH=nor.bin qemu-boot/run-nt98562.sh`, the SDK's `FW98562A.bin` runs
U-Boot 2019.04 (SPI NOR probed, empty SD slot, `nvt_boot`), the kernel and
the vendor init scripts. A NAND pack (`FW98566A.bin`) comes out as the
128 MiB NAND's data, its UBI rootfs as ubinize made it. It boots the same
way with `SOC=nt98566 FLASH=nand.bin`.

## Recovery boot

The silicon's ROM also takes its loader from SD, Ethernet (DHCP and TFTP),
USB or UART. On NA51089 (NT98560/561/562/566) the ROM model runs that
fallback itself, as read from a dump of the ROM and the NT9856x ROM code
application note, when the flash has no valid loader and `rom-fallback=on`,
or whenever `boot-strap=` is not a flash strap:

- **Order:** flash, SD, Ethernet, USB, UART, then SD again. The straps pick
  where it starts: 0xC UART, 4 Ethernet, 1 SD, 5 and 0xB USB.
- **Console letters on UART 0:**
  - `NPIp>K9`: the flash loader fails the ROM's check.
  - `S1K2`: no SD card.
  - `HE00003500000037000000D1E1s100FX` then `S1` per DHCPDISCOVER, every
    5 s, six of them, then `K:`.
  - `U`, then `K:` after 30 s.
  - Then UART, which prints nothing.
  - `T` on the jump.
- **Ethernet** is the ROM's DHCP and TFTP client, driving `nvt-eqos`
  before any loader does:
  - A MAC of `00:00:00` and three random bytes, new every boot.
  - It takes the first reply whose xid matches, broadcast or unicast, of
    any message type, as long as yiaddr and siaddr share a subnet (option
    1, else /24). Otherwise it keeps waiting and asks again in 5 s.
  - The DHCPREQUEST names siaddr as the server, not the offer's option
    54. Any reply with the xid then counts as the ACK, a NAK included.
  - An ARP request for the next-server, then one TFTP read request for
    `loader.bin` from port 2962, sent to the MAC the offer came from. ARP
    requests for its own address are answered.
  - It then waits for DATA from that server with no timeout and no
    retransmission. A network DHCP server that wins the race holds it
    there for good, as on a real LAN.
  - The letters follow the ROM's code, reconstructed in
    [OpenIPC/opennovatek](https://github.com/OpenIPC/opennovatek):
    `aOfIP <ip> SRV <srv>`, `MSK`, `bS2a`, `cAkS3S4`, `CD` for ARP
    (`Darp` when it answers one), `t<block>` per block, `Dn`, then `T`. An
    NT98562's serial capture lacks the `a` after `S2`, probably lost while
    the ROM writes the UART without waiting for its FIFO.
  - With no network, nobody answers: six DHCPDISCOVERs, then `K:`.
- **The loader check:** header word 1 is the address, word 9 the size,
  halfword 0x30 is 0xAA55, and the halfwords plus their indices sum to 0.
- **The UART stage** is the ROM's command engine (the SDK's `scsi_op.h`
  CDBs, opset 0xC0):
  - IS_NVT answers with the chip word.
  - OPEN_DEVICE stops the stage's 30 s timeout.
  - ADDR_READ and ADDR_WRITE; ADDR_WRITE acts even with a bad checksum.
  - WRLOADER, then WAIT_DONE, which checks the loader and runs it or
    prints `K9` and moves on.
- **The ROM's quirks are kept:** every 16 bytes are one command, nothing
  resyncs, and the WRLOADER payload is decoded as commands too, so a
  payload chunk that looks like one acts as one. Bytes that arrive outside
  the UART stage are dropped, as a full FIFO drops them on silicon.
- **`rom-fast=on`** cuts the DHCP and USB waits tenfold. The 30 s UART
  window is the host's, and stays.

OpenIPC's [defib](https://github.com/OpenIPC/defib) recovers a blank board
through it as it does a real one:

```sh
qemu-system-arm -M nt98562,flash-file=blank.bin,boot-strap=0xc \
    -display none -nodefaults \
    -chardev socket,id=s0,path=/tmp/nvt.sock,server=on,wait=off -serial chardev:s0 &
defib burn -c nt98562 -p socket:///tmp/nvt.sock -b
```

Over Ethernet, `defib burn --nic` answers the ROM's DHCP and serves
`loader.bin` and the U-Boot pack. The real Ethernet loader then does its own
DHCP and TFTP and starts U-Boot. Use a tap device (root for ports 67 and 69):

```sh
qemu-system-arm -M nt98562,flash-file=blank.bin,boot-strap=4 -display none -nodefaults \
    -chardev socket,id=s0,path=/tmp/nvt.sock,server=on,wait=off -serial chardev:s0 \
    -nic tap,ifname=tap0,script=no,downscript=no &
sudo defib burn -c nt98562 -p socket:///tmp/nvt.sock --nic tap0
```

`qemu-boot/test-novatek-recovery.sh` runs all three ways in: through the
straps, through the fallback from a blank NOR, and over Ethernet. Each time
it checks that U-Boot answers at its prompt.

### The mask ROM itself (`-bios`)

[OpenIPC/opennovatek](https://github.com/OpenIPC/opennovatek) reconstructs
the NA51089 mask ROM as C and assembly, and its `re.elf` runs here in place
of the model, as openhisilicon's av300 ROM runs on the HiSilicon machines:

```sh
git clone https://github.com/OpenIPC/opennovatek
make -C opennovatek/bootrom/na51089 build
qemu-system-arm -M nt98562,flash-file=blank.bin \
    -bios opennovatek/bootrom/na51089/re.elf -display none -serial stdio
```

- **Loading:** `-bios` puts the image at the ROM's home, 0x80000000
  (read-only), and in DRAM at 0, where it runs, as the loaders' copy leaves
  it. The SRAM it keeps its data and stack in is mapped. Nothing of the
  model is used.
- **What it does on these devices:** from a blank NOR it prints silicon's
  letters through the whole fallback: `NPIpK9`, `S1K2`, `HE` and the PHY
  registers, six DHCP tries, `K:`, `U`, `K:`, then UART. defib recovers a
  blank board through it over UART (`boot-strap=0xc`, or through the
  fallback from the flash straps) and over Ethernet
  (`boot-strap=4`, a tap), to U-Boot's prompt. `test-novatek-recovery.sh`
  does all three with `BIOS=re.elf`, and the `maskrom-na51089` CI job runs it.
- **From a vendor flash** it boots as silicon does: `NPIp>T`, then the
  loader. The `>` is not the ROM's: it is the last write of the loader
  header's register script (0xF0290000 = 0x3E, UART0's THR), so it shows
  only when a header was read and its script ran. With an XM NT98566's
  8 MiB NOR the vendor loader runs (`Loader Start`, `LD_VER 02.01.02`) and
  starts its U-Boot.
- **Five device fixes it needed:**
  - The timers' targets come out of reset at the full count. The ROM
    counts timer 1 as its clock without setting one.
  - The USB device side's soft reset clears itself. The ROM waits for it
    before its USB boot times out.
  - The IDE takes byte and halfword accesses. The ROM keeps the staged
    loader header, its DMA flag and a USB bounce buffer in the IDE's
    palette RAM (0xF0800200..0x5FF), and reads the 0xAA55 tag with `ldrh`.
  - The SPI controller sums the halfwords it reads into 0x58, cleared by
    a FIFO reset (0x54 bit 4). A header with flags bit 31 makes the ROM
    trust that sum instead of its own loop. Vendor loaders set it.
  - UART 0 loses what comes in while nobody reads it (serial
    `rx-idle-drop`, `qemu/patches/0028`, only under `-bios`). The ROM
    leaves its UART alone for the minute it spends on SD, Ethernet and
    USB, then resets the FIFO and frames 16-byte commands from what
    follows. QEMU's UART would
    otherwise hold a host's probes back and replay them all at once, out
    of step with that framing. defib's `fallback` way, probing all along,
    now recovers through it.
- **What differs from silicon:**
  - Its random-number block is not modelled, so the MAC's random tail
    reads 0.
  - UART 0 loses input once full and 5 s without an RBR read, not after
    one character time, so a starved vCPU cannot lose bytes while the
    ROM or a loader is reading. See the UART bullet above.

`boot-file=` still stands for a loader one of those sources delivered: a
host file copied to SRAM in place of the flash's first bytes, with
`boot-strap=` the straps as TOP+0 reads them. From there the guest code
is the real thing: an `Eth` loader runs Novatek's DHCP and TFTP client on
`nvt-eqos` against slirp, a `Uart` loader serves `openipc/nvt-uart-boot.py`
from OpenIPC/u-boot's `openipc-novatek` over `-serial tcp:...`.

```sh
qemu-system-arm -M nt98562,flash-file=blank.bin,boot-file=set/loader.bin,boot-strap=4 \
    -display none -serial stdio -nic user,tftp=set
```

On NA51068 Ethernet is strap 3 and the embedded PHY is MAC1: `-nic user`
twice, TFTP on the second. The library showed three things in `nvt-eqos`:
TX checksum insertion (TDES3 CIC), a tail pointer that releases the Rx DMA
when rewritten at the descriptor it waits at, as the library does after
every frame with one fixed address, and NA51055's DSL in units of 4 bytes.

## The real first-stage loader

With `flash-file=` and no `-kernel`, a machine boots as the silicon does
when the flash starts with a loader: its header's word 1 is the SRAM
base and word 0 (the entry) is inside the SRAM. The mask ROM model
(`hw/arm/nvt-bootrom.c`) copies the loader (header word 9, `+0x24`, is
its size) into SRAM and starts it. The loader trains DDR and loads and
starts U-Boot itself, and U-Boot boots the kernel. Without a loader in
the flash the machine stands in for it as [above](#flash-boot).
`loader=off` forces the stand-in either way.

| Machine | SRAM | ROM calls (`layout`) | Loader verified |
|---|---|---|---|
| `nt98562` / `nt98566` (NA51089) | `0xF07C0000`, 256 KiB | table at `0x7FD0`: LZMA, LZ, three message routines, efuse, Dec2HexStr (0) | Xiongmai NT98562 NOR dump; the Dahua NT98566 NAND dump with the SDK's `LD98566A.bin` in block 0 |
| `nt98525` / `nt98528` (NA51055 / NA51084) | the same | memcpy `0x14FC`, Dec2HexStr `0x2068`, efuse `0x51F8`, at fixed addresses (1) | `LD98525A.bin` / `LD98528A.bin` built from `na51055_ldr`, SPI NAND |
| `nt98533` (NS02501) | the same | none (2) | `LD98533A.bin` built from `ns02501_ldr` (CHIP 533QD), SPI NAND |
| `nt98321` / `nt98323` (NA51068) | `0xFE080000`, 512 KiB | none (2) | `LD98321A.bin` (DDR3, SPI NAND) and `LD98323A.bin` (DDR4, SPI NOR) built from `na51068_loader_v1.08.014` |
| `nt98332` (NA51103) | `0xFE000000` (`0x2_FE000000`), 256 KiB | NA51089's table plus vprintf at `0x7FB8` (3) | Xiongmai's `FW98332A.BIN` (NBD80N36RA-KL dump; `-smp 3`): see below |
| `nt98633` (NA51090) | the same | the same | `FW98633A` (N2032-8HDD NAND dump; `-smp 5`, the default): [see there](#nt98633-na51090) |

Each one boots to the shell (or, on the NVR and Dahua dumps, the vendor
application) through U-Boot and the kernel, with every CPU up.

The ROM's own code is not available, so the model's ROM is a reset
vector that sets the ROM's stack (`BOOT_ROM_SP_LIMIT_ADDR`: `0xF07F8FFC`,
or `0xFE0F8000` on NA51068) and jumps to the loader, plus one ARM stub
per ROM routine. Each stub stores r0..r3 and two stack words in a
service window (`0xF07BFF00`, an unused I/O address) and the service
does the work in C. The LZ and LZMA decoders are the stand-in's, the
messages go to UART 0, and the efuse reads blank. The loaders copy the
32 KiB ROM from its home, `0x80000000` (NA51103: `0xF0000000` in its
32-bit map), into DRAM at 0 before they use the table from there. So
the image sits read-only at its home and, from reset, in DRAM at 0.

What the loaders' closed DDR set-up (`Reset_*.a`, `configDDR`) waits for,
each found by running them:

- **`nvt-ddrc`** (the controller, its PHY and the arbiter): storage
  whose status bits read as done and whose command bits clear
  themselves. On NA51089 / NA51055 these are 0x04 [3:0] → [10:8], 0x20
  [1:0] and PHY 0x2DC bit 7.
  - NA51084's, NA51068's and NA51103's PHYs (`phy-pages`) are paged:
    PHY `0x3F8` selects one of 16 pages, register n at PHY + 4n. Their
    done flags are page 0 0x3D [7:6], page 0 0x43 bit 6 and page 2 0x4A
    bit 5.
  - NA51068 (`phy-offset` `0x8000`, two controllers at `0xFC400000` /
    `0xFD600000`): DDR4's write Vref, page 2 0x8E, is written with
    bit 7 set as a load strobe and read back as [6:0] (`vref-strobe`).
  - NS02501 (`ns02501`, unpaged): Delayline_K's 0x105 / 0x106 bit 0, and
    the run started at 0xCF, done at 0xBB bit 5 and passed at 0x6E
    bit 5.
- **`nvt-cg`**: the sleep-mode switch, 0xA0 (`sleep-reg`; NA51103 0xB0).
  The loader sets bits 2 and 4 and waits for bit 3.
- **The second core.** NA51055's loader takes core 2 out of reset
  through `0xF0E400F0` bits 2/10/17/21, and NS02501's `cc_startCore(1)`
  through `0xFFE40000` bits 2/10. NS02501's core 1 runs the DDR set-up
  while core 0 waits on `config_dma_done`. A core leaves reset at its
  reset vector, 0, at its highest exception level (EL3: NS02501's core 1
  sets CNTFRQ). NS02501's loader also reads CPUECTLR (cp15 opc1 1, CRm 15,
  64-bit), which QEMU's Cortex-A7 lacks.
- **NA51055's release word** (`0xF07F8000`) sits in the page that also
  holds the ROM's stack (from `0xF07F8FFC`), so that page takes any access
  size. Byte accesses failing there broke DDR training on two-core
  NT98528 runs.
- **`nvt-gzip`** (NS02501, `0xF0100000`): the loader keeps its main part
  deflated and unpacks it with this engine (CTRL bit 1 start, STS bit 0
  done, SRC `0x20`, DST `0x28`, LEN `0x30`, OUTSZ `0x38`; gzip, zlib or raw
  deflate).
- **The FTTMR010 counting up** (NA51068, CR bit 9 + n): the loader's
  `udelay()` runs timers 0 and 1 up from 0.
- **SPI020 DMA handshakes** (NA51068 NAND): the loader reads NAND pages by
  DMA. The flash controller's `drq` (on a data phase with `0x20` bit 0
  set) drives the FTDMAC030's handshake input 0, and a channel with
  `CFG` bit 7 (source) or 13 (destination) set waits for it.

The real loader also checks what the stand-in does not:

- The NT98533 loader checks U-Boot's header checksum length (`BinLength`
  at `+0x368`, `encrypt_bin SUM u-boot.bin 0x350 ub02501`) and stops on
  "uboot_size 0xFFFFFFFF" without it.
- The SDK's prebuilt `LD98525A.bin` is the eMMC one, and the 533QC one
  stops on "d1 s not matched": rebuild them as below.
- The NT98525 board's tree must be SMP_OFF. The 525 loader then says
  "not support smp".
- To see the Dahua kernel's console, its environment (in the hwid
  partition, flash `0x440000`, 128 KiB) needs `dh_keyboard=0`:
  `qemu-boot/uboot-env.py --offset 0x440000 --size 0x20000 --uboot <its
  U-Boot> flash.bin dh_keyboard=0`.

### Building the loaders

`qemu-boot/build-novatek-loader.sh <machine> <out.bin>` builds the SDK's
own loader with the SDK's makefiles and its `arm-eabi` toolchain
(`gcc-linaro-6.4.1-2018.05-x86_64_arm-eabi`), cleaning first: the
archives carry prebuilt outputs.

| Machine | Source | Settings |
|---|---|---|
| `nt98525` | NT9852x SDK `na51055_ldr` | `MODEL = EMU_EVB` (CHIP 525, DDR3, SPI NAND) |
| `nt98528` | the same | `MODEL = EMU_EVB_528`, `LOADER_TYPE STAND_ALONE_LOADER_528` |
| `nt98533` | NS02501 SDK `ns02501_ldr` | `MODEL = EMU_EVB`, `CHIP = 533QD` |
| `nt98321` | NT9832x SDK `na51068_loader_v1.08.014` | `MODEL = 321_DDR3_4Gx1_NAND_SYS` |
| `nt98323` | the same | `321_DDR4_8GX1_NAND_SYS` with CHIP 323, `SDRAM_SIZE 4096`, `DRAM_MUX FB`, `STORAGEINT SpiFlash` |

`build-ns02501-sdk.sh` and `build-na51068-sdk.sh` take `--loader FILE` and
put it at flash 0. The NS02501 script now always checksums U-Boot, as the
SDK's build does. Images built that way boot from the flash file alone:

```
bash qemu-boot/build-novatek-loader.sh nt98323 ld323.bin
bash qemu-boot/build-na51068-sdk.sh --sdk … --toolchain … --out na51068 \
    --initrd rootfs.ramdisk.bin.raw --loader ld323.bin
qemu-system-arm -M nt98323,flash-file=na51068/nor.bin -nographic -serial mon:stdio
```

## NT98332 (NA51103): through BL31

NA51103's mask ROM starts core 0 in AArch32 at EL3. The loader runs from
SRAM: a stub, then its main part, LZ-packed (BCL1 algorithm 9) and
unpacked by the ROM to `0xFE020000`. It trains DDR, loads BL31 and
U-Boot, and warm-resets the A53s into AArch64. QEMU cannot start an
AArch64 CPU in AArch32, so the machine adds a boot core for the AArch32
part: a Cortex-A7 in its own CPU cluster. That is why the machine takes
three CPU slots (`-smp 3`, the default: two A53s and the boot core). With
`-smp 2`, `loader=off` or `-kernel` there is no boot core and the stand-in
runs. The peripherals (`0x2_F0000000`) are also at `0xF0000000` (the
loader's view, and its AArch64 trampoline's).

The boot, on Xiongmai's NBD80N36RA-KL dump, step by step:

- the ROM, at `0xF0000000`: NA51089's table plus vprintf at `0x7FB8`;
- DDR: the two controllers at `0xF00E0000` / `0xF00F0000`, NA51068's paged
  PHYs at `+0x8000`, and CG's sleep switch at `0xB0`;
- QSEN, the read-gate training, per byte lane (`qsen-match`). The loader
  steps each lane's coarse (page 2 `0xBB`/`0xBC` nibbles) and fine (page 0
  `0xD2`/`0xD3`) gate delay. It reads the MPR compare (page 3
  `0x70 + 8 × lane`..`+3`) and the gate's sampled level (page 0 `0xB6` bit
  `2 × lane`), looking for the window where the pattern matches and then
  for the level's 1-to-0 edge inside it. The model matches across the
  good window (below), `0x48`..`0xB8` by default, the edge in its middle
  (`0x80`);
- psdk, the per-lane PHY sweep: started with page 3 `0x00` [1:0], done
  at bit 7 there; a lane is good when page 3 `0x01` reads `0x78`,
  `0x02`..`0x05` (its error counts) 0 and `0x06` bit 7 is clear
  (without it the loader printed "psdk fail" for every lane and went on);
- the DRAM arbiters' testers at `0xF00A8000`, `0xF0118000` and
  `0xF0518000` (the loader's `hvyload` check, `tester`): start bits at
  `+0x5C`, status at `+0xA0`, bit 0 passed, bit 1 failed: a tester
  fails while a lane QSEN trained (whose compare the loader read) has
  its gate outside the window;
- the A53's 64-bit IMPLEMENTATION DEFINED registers on the boot core
  (CPUECTLR's SMPEN), as zero;
- the boot core's L2CTLR counts the two A53s, and the loader sets up one
  mailbox per core at `0xF0011214`..`0x121C`;
- the warm reset: the loader puts an AArch64 trampoline at DRAM 0, BL31's
  entry (`0x01F00000`) at `0xF0011200` / `0x120C`, and writes RMR = 3. The
  boot core stops, and the A53s come up in AArch64 at EL3 at 0. The
  trampoline reads the entry with one 64-bit load (TOP takes it as two),
  and each core jumps to BL31;
- the real BL31 (v2.2) sets up the GIC (secure) and the TZASC (the DRAM
  arbiter's protection of its own 1 MiB, see
  [DRAM protection](#dram-protection-bl31s-tzasc)), answers PSCI, and
  enters U-Boot at EL2. Linux brings CPU1 up with PSCI CPU_ON
  and runs the NVR application.

The window is `nvt-ddrc`'s `gate-lo` / `gate-hi` (`-global
nvt-ddrc.gate-lo=0x20`; positions coarse × 16 + ((fine − 13) & 15)).
NA51090's QSEN and psdk follow it the same way (its window `0x14..0x15`,
where its loader leaves the gate), and NA51068's PHY (the same "673c"
PHY, its loader's QSEN and psdk being NA51090's). An empty window
(`gate-lo` > `gate-hi`) is DRAM that does not read back: psdk fails, QSEN
matches nowhere, the testers fail. The boards' loaders then stop after
"psdk fail" / "qsenk fail" (NT98331's FW98331A, NT98332's FW98332A);
NA51068's SDK loader prints "psdk fail" and goes on. With the default
window the loaders the U-Boot ports carry (NT98331 / NT98332 / NT98321
/ NT98323) and the NBD80N36RA's train without a failure, print `HVYOK`
and reach U-Boot.

The firmware's first boot saves `osmem` to the environment and restarts
itself; the restart runs the loader again. The loader reaches BL31 in
about 12 s and the kernel in about 19 s, against 7 s with the stand-in.
As with the stand-in, the kernel console needs `xmuart=0` in the U-Boot
environment.

## SD card

`nvt-sdio` is the Novatek SD host (`na51055_mmc{,host,reg}` in the kernel,
`nvt_ivot_mmc` in U-Boot) with QEMU's `sd-card` on its bus:
`-drive if=sd,index=0,format=raw,file=sd.img` puts a card in SDIO1 and
`index=1` one in SDIO2. The OpenIPC rootfs carries the driver as modules
(`mmc_core.ko`, `mmc_block.ko`, `mmc_na51055.ko`); vfat is built in.

The drivers set the data phase up first: DATA_LENGTH, FIFO_CTRL (DMA or
PIO, direction), DATA_EN, then FIFO_EN. Then they write the command
with CMD_EN, and the data moves with it. Command completion is CMD_SENT,
plus RSP_CRC_OK with a response. An R2 goes to RSP3..RSP0, with bits
127..96 in RSP3, because the drivers read RSP3 into `resp[0]`. The drivers
send R2 with LONG_RSP alone, not NEED_RSP. A DMA transfer completes at
once, so CMD_SENT, RSP_CRC_OK, DATA_END and DATA_CRC_OK arrive together,
and the kernel's IRQ handler takes them in that order. FIFO_EN and DATA_EN
clear when a transfer ends.

The two drivers DMA differently through the same register at `+0x110`:

- **Linux** (`SDIO_SCATTER_DMA`) gives a table of 3-word descriptors:
  valid/end/act=2, length, address, at most 128.
- **U-Boot** writes `0x1FC` = 1 and the buffer's own address.

Linux never clears `0x1FC`. On silicon the block is reset under it: the
clock framework drops and raises the host's CG_SYS_RESET_REG1 bit (2 for
SDIO1, 3 for SDIO2) when it prepares the clock
(`nvt_composite_gate_clk_prepare`, DO_RESET), and U-Boot does the same by
hand. `nvt-cg` drives a "sys-reset" line for every SYS_RESET bit, and the
machine wires those two into the hosts, so the U-Boot to Linux handover
works as on the chip.

Buffers that are not cache-line aligned, such as the 8-byte SCR, go by
PIO. In its command-done handler the driver drains or fills DATA_PORT, 16
words when FIFO_STS says full (read) or empty (write), the rest when the
count matches. DATA_END follows the last word. BUS_STATUS bit 0 reads
"not busy", which the kernel checks before every data request.

Card detect: the generated device tree gives no `cd_gpio`, so the kernel
takes the slot as full, and an empty one just times out (RSP_TIMEOUT).
The vendor EVB trees use `cd_gpio = <9 0 0>`, C_GPIO 9 low with a card
in. The machine drives that pad low when SDIO1 has a card and high
otherwise. A board that wires the switch to another pin takes
`sd-cd-gpio=N`, N numbered as in its tree's `cd_gpio`; the default is 9.

What runs:

- `test-novatek-boot.sh` (CI) loads the release's modules. It finds the
  card and its MBR, and reads 1 MiB the host put there, matching the
  host's md5. It writes 192 KiB raw, which the host then finds in the card
  image. It also makes a vfat on the partition that keeps a file across a
  remount.
- `test-novatek-uboot.sh` with a vendor image runs `mmc info` (SD 3.0,
  4-bit, high speed), `mmc part`, a 256 KiB `mmc read` whose `crc32`
  matches the host's, and an `mmc write` the host finds in the image.
- The vendor `FW98566A.bin` Linux finds the card and its hotplug mounts
  the partition.

### eMMC

SDIO3 at `0xF0510000` (SPI 32) is the same host as SDIO1/2. It is the
SDK's eMMC board's `mmc@f0510000` (`cfg_562_EMMC_EVB`), compatible
`nvt,nvt_mmc3`, which the same `na51055_mmc` driver serves, and its CG
reset is `CG_SYS_RESET_REG1` bit 14. `-drive if=sd,index=2` puts QEMU's
`emmc` card on it. The generated tree gives it `bus-width = <8>` and no
`cd_gpio`, so the driver runs it 8 bits wide and takes it as always
present.

The SDK's eMMC board wires the bus 4 bits wide and sets `voltage-switch`.
Here the node keeps `voltage-switch = <0>` and the card stays at high
speed (no HS200). With the release's `mmc_na51055.ko` the eMMC comes up as
"new high speed MMC card" on `mmc2`, block device `mmcblk2`.
`test-novatek-boot.sh` (CI) checks that it is an MMC card on an 8-bit
host, reads back 512 KiB the host put there, and writes 192 KiB raw that
the host then finds in the image. `test-novatek.py` runs the eMMC
sequence against the registers: CMD1 until ready, CMD2 / 3 / 7, and the
512-byte EXT_CSD by descriptor DMA. It also checks SDIO3's CG reset bit
and the device-tree node. The shipped vendor firmware is NOR / NAND and
registers only SDIO1, so eMMC boot (the SDK's `nvt-na51089_emmc_defconfig`)
is not exercised.

## I2C and the image sensor

`nvt-i2c` is the controller `i2c-nvt.c` drives, three instances
(`/dev/i2c-0..2`, the device tree's `id`). The node names (`i2c@`,
`i2c2@`, `i2c3@`) are the vendor's, because the driver gets its clock by
device name (`f0350000.i2c2`). A message moves in PIO chunks of up to four
bytes. DATA holds the bytes, and CONFIG gives the chunk's length [18:16]
and, per byte i, START before it (bit 8+i), STOP after it (12+i) and the
master's NACK (4+i). Writing CTRL with TB_EN starts the chunk. A byte
with START is the address byte; it opens or restarts a transfer on the
bus, and the bytes after it are sent or received as its R/W bit says. A
chunk ends with STS.DT (sent), STS.DR (received, data in DATA from byte 1
of the first chunk) or STS.BERR when nothing ACKs. The driver then sends a
lone STOP. The bus always reads free. The DMA, VD-synchronised writes
(`i2c_nvtim_xfer_msg_vd`) are not modelled.

`-M nt98566,sensor=sc401ai` (or `sc501ai`) puts a SmartSens sensor at
0x30 on I2C 0, the repo's `hisi-smartsens` model with that part's chip
ID (0xCD2E or 0xCE1F at 0x3107/0x3108). That is where OpenIPC's `ipcinfo`
looks on Novatek (`ssens_addrs` 0x60, 8-bit). The OpenIPC release
carries drivers for exactly those parts (`nvt_sen_sc401ai.ko`, …). The
default is `sensor=none`. With a sensor, the stock init behaves as on a
camera: `load_novatek` gets `sc401ai` from `ipcinfo --short-sensor`,
loads the HDAL stack and `nvt_sen_sc401ai.ko`, and majestic starts. Boot
still reaches the login prompt. Nothing past the sensor's registers is
modelled: no MIPI receiver or ISP, so no frames.

`sensor=imx415` puts a Sony IMX415 at 0x1A (0x34 8-bit), wired as on the
XM IVG-N8S, and unlike the SmartSens parts it answers only while
powered. Its XCLR comes from S_GPIO_1 (GPIO 65, the `id_0_rst_pin =
0x41` of that board's `sen_imx415.cfg`), and its INCK from CG `CLK_EN0`
bit 2, the SIE MCLK gate (`f0c00000.siemck`; `nvt-cg` gives each gate bit
an out line, `clk-en`). It NACKs every address until both are high, and
XCLR going low resets its registers. On a camera the vendor driver
raises both in `sen_pwr_ctrl_imx415()` when the HDAL opens the sensor and
drops XCLR at close, so the boot-time `ipcinfo --short-sensor` finds
nothing. The OpenIPC release from 2026-11-14 boots to `set SENSOR as
unknown`, as on the reporter's camera (OpenIPC/firmware#1889). A
`load_novatek` that releases the reset pin and opens the clock gate
before asking again gets `imx415`.

`sensor=os05a10` puts an OmniVision OS05A10 at 0x36 (0x6C 8-bit), the
sensor of the Reolink E340. It answers with two IDs, both read from that
camera's sensor: the usual 0x530541 at 0x300A..0x300C, and 0x1C050A01 at
0x6000..0x6003, the one Novatek's `nvt_sen_os05a10.ko` probes. The
OmniVision model's registers reach 0x6FFF for it.

`test-novatek-boot.sh` runs with `sensor=sc401ai` and checks three
adapters, `i2cdetect` finding 0x30, and the release's own `ipcinfo`
naming the part. `test-novatek.py` replays the driver's chunk sequences:
the chip-ID read (address write, repeated START, read), writes and reads
that span two chunks, a NACK and its STOP, and the `i2cdetect` quick
write.

## Reolink E340 (`board=reolink-ipc-566sd664m5mp`)

`-M nt98566,board=reolink-ipc-566sd664m5mp` is the Reolink E340, named by its
hardware ID, IPC_566SD664M5MP. It sets `sensor=os05a10`, `ptz=ms32006` and
`lens=an41908` (an explicit `sensor=`, `ptz=` or `lens=`, `none` included,
overrides them) and releases the reset key.
The default is `board=none`, and only nt98566 has the option.

The reset key is DSI_GPIO 1 (pin 225), active low behind a pull-up, so
the board holds it at 1. The stock U-Boot requests it as `reset_key`,
prints `gpio:225 key_val:<level>` and erases the `para` partition, where
the firmware keeps its settings, when it reads 0. With the key released,
an image made from a camera's flash dump boots with that camera owner's
settings and credentials, as the camera itself would. To start from
factory settings, fill `para` in the image with `0xFF`: the 4 MiB at
flash offset `0x1F80000`, the same file offset in an image of the data
alone. In an image with the OOB every 2 KiB page takes 2112 bytes, so
`para` is the `0x420000` bytes at file offset `0x207C000`, its OOB
included.

## Reolink E1 Pro (`board=reolink-e1-pro`)

`-M nt98566,board=reolink-e1-pro` is the Reolink E1 Pro
(IPC_NT1NA45MP, SD5566_V3). It sets `sensor=gc5603`, `ptz=ms32006` and
`lens=none` (an explicit `sensor=`, `ptz=` or `lens=`, `none` included,
overrides them). The default is `board=none`, and only nt98566 has the
option. The board has a 64 MiB W25N512GV SPI NAND, so pass
`flash-jedec=0xEFAA20` with a 64 MiB flash image (a 64 MiB image without
it picks the FORESEE part first), and `-m 128M` for its 128 MB DDR3.

`sensor=gc5603` puts a GalaxyCore GC5603 at 0x31 (0x62 8-bit) on I2C 0,
the sensor of the E1 Pro. It answers with chip ID 0x5603 at 0x3F0/0x3F1
and has one linear 2960x1668 (2880x1616 active) 30 fps MIPI 2-lane mode,
24 MHz MCLK and a 168 MHz pixel clock. The OpenIPC driver for it is
OpenIPC/opennovatek#46 (the sensor is not in the vendor SDK).

`-device aic8800-wifi` is the AIC8800D80 USB Wi-Fi module of the E1 Pro
(VID 0xA69C, loader PID 0x8D80). It models the two stages of the OpenIPC
driver: the loader receives the firmware block writes (DBG_MEM_*_REQ over
bulk OUT, each acked over bulk IN) and re-enumerates as PID 0x8D81, the
main driver's device, which answers the LMAC init messages the driver
sends (MM_VERSION_CFM, MM_GET_MAC_ADDR_CFM, MM_SET_STACK_START_CFM,
MM_ADD_IF_CFM, MM_START_CFM), SCANU_START_REQ with two scan results
(SCANU_RESULT_IND carrying beacons for OpenIPC-Test on 2412 MHz and
OpenIPC-Test5 on 5180 MHz) and SM_CONNECT_REQ
with SM_CONNECT_CFM and SM_CONNECT_IND (the BSSID and channel follow the
requested SSID: OpenIPC-Test on 2412 MHz, OpenIPC-Test5 on 5180 MHz),
enough for wpa_supplicant (wext) to scan and associate. There is no data
path: frames the driver sends with the header type 0x01 (data) are dropped,
and only the 0x11 commands are answered. It needs the aic8800 driver built
against the kernel's own cfg80211: the release modules' struct wiphy layout
differs from the kernel config's CONFIG_CFG80211_WEXT.

## Pan / tilt and the IR-cut filter (`ptz=ms32006`)

`-M nt98566,ptz=ms32006` attaches the pan / tilt head of the Reolink E340
as `/machine/ptz-chip`: an `ms32006` stepper driver at 0x10 on I2C 2
(`/dev/i2c-2`, `0xF03A0000`), the two motors behind it and the IR-cut
filter whose coil the same chip drives. The default is `ptz=none`, and
the address then NACKs, which is what the E340's stock application meets
on a machine without the option.

The part is named MS32006 in the E340's vendor code and behaves like a
TMI8150-family part. No register map for the I2C variant is public. The
model is built from three sources: captures on a real E340, the vendor
code of its stock firmware, and the Ingenic SDKs' `sample_motor_i2c`,
which drives a chip of the same name, at the same address, with the same
registers. It is one model for both families (`hw/i2c/ms32006.c`,
[ingenic.md](ingenic.md) for the Ingenic side).

| Register | Use |
|---|---|
| `0x00` | bit 0 out of reset, bit 7 motor type (both drivers set it), bits 2 / 1 stop motor A / B (the Ingenic sample calls them pause) |
| `0x01`, `0x02` | motor A step period, 14 bits, bits 13:8 in `0x02` [5:0]; a step takes `period * 128` reference clock cycles. `0x02` bit 7 (half steps in the Ingenic sample) and bit 6 are stored |
| `0x03`, `0x04` | motor A step count, 12 bits, bits 11:8 in `0x04` [3:0]; `0x04` bit 7 arms the output, bit 6 is the direction, bits 5:4 are stored |
| `0x05`..`0x08` | the same for motor B |
| `0x09` | bit 7 / bit 6 load and run motor A / B, reading 1 until the run ends; written during a run, the bit queues one more run behind it. Bit 3 / bit 2 drive the IR-cut coil one way or the other while set |
| `0x0A` | `0x21` with the reference clock, `0x00` without |
| `0x0B`, `0x0C` | motor A status: `0x0B` bit 7 set once the chip left reset with a clock, bit 6 while a run is queued, bit 4 while stepping, bits 3:0 with `0x0C` the steps of the current run |
| `0x0D`, `0x0E` | the same for motor B |

A read returns the addressed register for every byte, so sixteen bytes
read at register 0 are sixteen copies of it. The vendor code reads its
status as two bytes at `0x8B` and `0x8D`, so bit 7 of the register number
is taken to select auto-increment. The E340 firmware computes `period =
(15000000 / speed) >> 7`: speed 600, its default, is one step every
1.664 ms.

### The reference clock

The chip times its steps by a reference clock, and on the E340 that is
the SoC's SP2_CLK on pad D_GPIO4. Three things have to hold for it to be
there:

- CG `0x74` bit 30, the SP2_CLK gate;
- TOP `0x18` [11:10] = 3, SP2_CLK on its third pad;
- TOP `0xD0` bit 4 = 0, D_GPIO4 not a GPIO.

`nvt-cg` computes the rate from the source select in CG `0x24` [11:10]
(0 480 MHz, 2 PLL5, 3 PLL6) and the divider in CG `0x40` [31:24], and
gives it as its `sp2-clk` clock output. `nvt-top` passes it on to its
`sp2-clk-pad` output while the pad is routed, and the chip's `clk` input
takes it from there. The two fields come out of reset as PLL6 / 20,
15 MHz, the value an E340 shows under every firmware, none of which
writes them. Another rate scales every step time, as on the real chip.
The gate comes out of reset closed, the one CG gate that does: an E340
under OpenIPC, whose kernel registers no clock for that bit, reads
`0x74` as `0xB0562FF5`, and the stock firmware opens it from a start-up
script (`0xF0562FF5`).

Without the clock the chip still answers on the bus and stores writes. A
run bit reads back clear at once, nothing moves, `0x0A` reads 0, and the
status bytes read `0x00` after a reset. That is what an E340 does under
a kernel that leaves the pad a GPIO or the gate closed: OpenIPC's kernel
did both (the pin option was not applied, and `sp2_clk` named the wrong
gate bit), and the head stayed still with every register write
acknowledged.

### The head and the filter

The properties of `/machine/ptz-chip` show what the guest did (`qom-get`;
`pos-a`, `pos-b` and `ircut-pos` also take `qom-set`):

| Property | |
|---|---|
| `pos-a`, `pos-b` | pan and tilt position in steps. Pan runs 0..7360 and tilt 0..1240, the travel the stock firmware works with. Pan direction bit 1 moves toward 0; tilt is wired the other way round, bit 1 toward 1240 (up). The head starts at 3680 / 620 and keeps its place across a machine reset |
| `lost-a`, `lost-b` | steps driven into an end stop since the position was last set. There are no limit switches: the chip runs its full count either way, as the real one does |
| `ircut` | the coil drive now: `off`, `day` (bit 3), `night` (bit 2) or `both` |
| `ircut-pos` | the side the filter was last driven to, `unknown` until the first pulse |
| `ircut-on-ms`, `ircut-last-ms`, `ircut-pulses` | how long the coil has been on, the length of the last pulse, the number of pulses |

The stock firmware energises one coil bit for about 300 ms and then
writes 0. A coil left on for more than `ircut-max-ms` (1000) and both
bits set at once are logged under `-d guest_errors`.

### Not known

The model assumes the following. None of it is confirmed on a chip.

- The reset in register 0 keeps registers `0x01`..`0x08`. On an E340
  without the clock, `0x02` still read `0x80` after it.
- The status bytes read 0 at power-on, and a clock that returns sets
  their bit 7 again without a new reset.
- A run in progress is dropped when the clock stops.
- Writing a run bit as 0 does nothing.
- The queue. The E340 vendor code starts each move with 20 steps at speed
  600 and writes the rest of the move at full speed within a millisecond.
  Under the model the second run waits for the first to end, so the head
  starts slowly. One queued run is kept per motor, a later write replaces
  it, and the step counter starts again with each run. A status of `0xD0`
  seen on an E340 at the start of moves is read as bit 6 marking the
  queued run.
  The E340 stock firmware, run on this machine, does not settle the
  question. It reports its own pan position from the step counters, and
  that figure falls behind `pos-a` by about 60 steps on each jog with the
  queue, and by about 40 when a run bit loads at once instead.
- A run bit written with a count of zero, or with the output not armed,
  ends the current run, drops the queued one and starts the step counter
  again. The Ingenic SDK's `sample_motor_i2c` stops a motor this way in
  the middle of a run, and the model the Ingenic machines had before
  this one ended the run the same way. No capture of the chip shows it.
- The stop bits. To stop a jog the vendor code sets one, reads the status,
  writes a run of no steps and clears the bit. Here a stop bit drops the
  motor's run and its queued one, and keeps run bits from loading while
  it is set.
- The count field is 12 bits in both drivers. Bits 5:4 of `0x04` / `0x08`
  are stored and a run with them set is logged under `-d unimp`.
- Acceleration within a run. Motors here step at the programmed period
  from the first step, and never stall. A real E340 tilt axis stalled
  when started at speed 1200.
- Any pulse moves the filter, and the coil output works without the
  clock.
- The travel in steps. 7360 and 1240 are the stock firmware's figures; an
  older measurement on the camera suggested about 18000 and 3000.
  `-global ms32006.travel-a=18000 -global ms32006.travel-b=3000` sets
  other figures, and the head then starts in the middle of them.
- Register `0x0F`, registers above it, and writes of more than one byte.

`test-novatek.py` covers the start-up sequence, runs on both axes with
their timing and counters, both directions, a queued run, the stop bits,
the end stops, the travel set by `-global`, each of the three clock
conditions and the recovery, the coil pulses and both coil bits, reads
without auto-increment, a machine reset and a migration in the middle of
a run.

## Zoom and focus lens (`lens=an41908`)

`-M nt98566,lens=an41908` attaches the zoom / focus lens of the Reolink
E340 as `/machine/lens-chip`: an `an41908` lens driver on SPI 1
(`0xF0320000`, `spi1`), the two stepper motors behind it, and its VD_FZ
strobe on DSI_GPIO 3 (GPIO 227). The chip selects active high on the
controller's CS pin, and `nvt-spi1` drives the CS input of the slave
on its bus from SPICS_VALUE. The default is `lens=none`, and the bus
is then empty.

The E340's stock driver is `nvt_mtr_an41908.ko` (it calls itself
`mtr_an41929`), set up by `mtr_an41908_OS05A10_YT3005.cfg`: SPI mode 3,
8 bits, LSB first, CS active high, zoom on channel AB, focus on CD, VD_FZ
on GPIO 227, no photo-interrupter or status pins. The AN41908A,
MS41908 and MS41929 are one register-compatible family, and the model
(`hw/ssi/an41908.c`) is generic. Its sources are the register tables
published with the part, Rockchip's `ms41908.c` kernel driver, OpenIPC
majestic-af's `act_ms41908.c`, and the stock driver with a trace of its
start-up.

| Register | Use |
|---|---|
| `0x00`..`0x0F` | the iris block: storage, except `0x0C` (IRSAD, the iris ADC), which is read-only and reads 0 |
| `0x20` | [7:0] DT1, the start-point wait, in units of 8192 OSCIN cycles; the PWM fields are stored |
| `0x22` / `0x27` | [7:0] DT2A / DT2B, each channel's start-point excitation wait, in the same units; the phase correction is stored |
| `0x23` / `0x28` | the coils' peak pulse widths (drive current), stored |
| `0x24` / `0x29` | [7:0] PSUM, the burst; bit 8 the direction; bit 10 the outputs on; brake (bit 9), LED (bit 11) and micro-step division ([13:12]) stored |
| `0x25` / `0x2A` | INTCT, the step cycle |

A frame is any number of three-byte triplets while CS is high: an address
byte with bit 6 set for a read, then the value low byte first. Every
register stores 16 bits and reads back. The stock driver writes the
motor registers two to a frame.

A falling edge on VD_FZ starts a burst on each channel from what its
registers hold at that edge; 0x0B bit 9 (MODESEL_FZ) selects the rising
edge instead. With the outputs on, the channel turns PSUM units, each
1/32 of an electrical cycle and INTCT x 24 cycles of the 27 MHz OSCIN
long, after the waits (DT1 + DT2) x 8192 cycles. Writes between edges
wait for the next edge, and an edge with nothing rewritten repeats the
burst. The stock driver's start-up moves are bursts of 240 units at INTCT 0x9C,
33.28 ms each after 0.61 ms of waits, then PSUM 0 to stop and ENDIS 0 to
release the motor.

### The lens

`/machine/lens-chip` has these properties (`qom-get`; the positions also
take `qom-set`):

| Property | |
|---|---|
| `zoom`, `focus` | aliases of `pos-ab` and `pos-cd`, the motor positions in PSUM units. A driver step is 16 units for zoom and 20 for focus (the configuration's gear ratios). Zoom runs 0..16704 (1044 steps) and focus 0..31000 (1550 steps), the configuration's `zoom_dis_max` and `focus_dis_max`. Focus counts up with bit 8 set; zoom is wired the other way round, as the configuration's `zoom_pos_dir` says. The lens starts mid-travel and keeps its place across a machine reset |
| `lost-ab`, `lost-cd` | units driven into a stop since the position was last set |
| `moving-ab`, `moving-cd` | a burst in progress |
| `cut-ab`, `cut-cd` | bursts cut short by the next edge, each also logged under `-d guest_errors` |
| `travel-ab`, `travel-cd`, `invert-ab`, `invert-cd`, `oscin` | the stops, the wiring and the chip's clock, settable with `-global an41908.<name>=...` |

### What the stock firmware does with it

On the stock firmware twin with `lens=an41908` (emulator-observed only):
the driver's start-up writes the same 700 transfers as on an empty bus,
and every read-back now returns what was written. It homes focus with
1705 steps toward 0 and 51 more at low current, then drives it out 1010
steps; it homes zoom with 1148 steps and 34 more toward its stop and
leaves it there. From mid-travel that leaves zoom at 0 and focus at
20200, with 10560 and 19620 units lost into the stops. The driver waits
longer than each burst, so no edge cuts one short. The autofocus module
then searches focus in bursts of 80 to 180 units.

The application's API reports zoom 0..32 and focus 0..211. Under the
model one zoom unit is 512 PSUM units, and focus reads about 211 less
the position over 100. `StartZoomFocus` with `ZoomPos` moves zoom 3
steps per VD_FZ while the driver moves focus along its zoom curve, and
the autofocus runs afterwards; `FocusPos` moves focus alone, and
`GetZoomFocus` then reports the position asked for. At `ZoomPos` 32 the
focus curve and the autofocus drove focus 100 units into its stop at 0.

### Not known

- The travel. 1044 and 1550 steps are the stock configuration's figures,
  and the driver homes over 110 % of them. Whether the near focus stop
  leaves the room the tele end asks for is open.
- Which VD_FZ edge starts a burst with MODESEL_FZ clear (falling here,
  following earlier readings of the family, none measured), and what an
  edge in the middle of a burst does (here it stops the burst where it
  is and starts the next).
- That the two start-point waits run one after the other.
- The reset values and whether a reset keeps the registers (they are
  cleared here), BRAKE, the iris block, the PLS1 / PLS2 outputs set up by
  0x21, and the RSTB pin.
- OSCIN on the board: 27 MHz is the figure the stock driver works out
  INTCT for.

`test-novatek.py` covers the start-up writes and read-backs, a burst on
each channel with its timing, and an end stop.

## SPI

`nvt-spi` is the general-purpose SPI master `spi-na51055.c` drives
(`nvt,nvt_spi`, registers in `plat-na51089/spi_reg.h`). The NT9856x has
three of them, for external chips such as a lens-motor driver. The
addresses and interrupts are from the Reolink E340's stock device tree
(NT98566). The generated tree has the same three nodes, named `spi@…`
because the driver gets its clock by device name (`f0340000.spi`), with
`nvt-devname` 0..2 (the bus number) and `dma-support = <0>`. The OpenIPC
kernel has the driver built in and registers `spi0..2` from them.

The driver sets a bus up and moves every transfer through the data
registers, polling with no timeout, so each bit it waits for has to be
there:

- **CTRL (0x00):** SPI_EN (bit 0) and SPICS_VALUE (bit 1, the level forced
  on the CS pin) read back as written. `nvt_spi_setup()` rewrites SPI_EN
  until it reads back set, and `nvt_spi_set_npcs()` re-reads until
  SPICS_VALUE matches.
- **CONFIG (0x08):** packet length (bit 2: one byte or two), packets per
  TDR write ([5:4], less one), LSB first (bit 0).
- **TDR (0x24) / RDR (0x20):** a TDR write shifts the packets out, the
  first from the low bits, and RDR holds what came back in the same
  places.
- **STS (0x18):** TDR_EMPTY (bit 0) always reads set, and RDR_FULL
  (bit 1) reads set from a TDR write until RDR is read. A transfer
  completes as soon as it is written. INTEN (0x1C) has the same bits, and
  the interrupt is STS & INTEN.
- IO (clock mode, pin direction), TIMING, DLY_CHAIN and the rest are
  storage.

Each instance has an SSI bus, `spi`, and a `cs` GPIO line that follows
SPICS_VALUE; the machine names them `nvt-spi0..2`. The bus carries one
byte per transfer. A two-byte packet is two transfers, the high byte
first, or the low byte first when LSB first is set, and the two bytes
that come back fill the same places in RDR. This order follows from the
driver and the Linux SPI convention and has not been measured on
hardware. The driver selects two-byte packets for `bits_per_word` 16,
writes each word to TDR as the CPU holds it and sets LSB first from
`SPI_LSB_FIRST`, and a Linux SPI word leaves most significant bit first
unless that flag is set. Every byte reaches the slave with the value the
driver wrote; clock mode and the bit order within a byte are left to the
slave model. The interrupt and `cs` lines are driven again after a
migration.

Nothing is attached unless `lens=an41908` puts its lens driver on
`spi1`, and an empty bus reads 0. The CS input of the slave
with `cs` 0 on the bus follows SPICS_VALUE as `cs` does, so a slave
added from the command line with `-device …,bus=spi` sees each command
start and end. Both carry the pin level, and the slave model's polarity
decides which level selects it. The reset values are not in the driver;
CTRL resets with SPICS_VALUE set (CS high).

Without the block the registers read 0 and `nvt_spi_setup()` never
returns, so a firmware that loads an SPI device driver at boot hangs in
that `insmod`. The E340's stock firmware does this with its lens-motor
driver, `nvt_mtr_an41908.ko` (AN41908 on bus 1, mode 3, LSB first, CS
active high). On an empty bus that driver reads zeros back, does not
treat them as an error, and returns. `lens=an41908` gives it the chip,
and the driver then sends its focus and zoom start-up moves to it.

NA51055 has the same block (`na51055-clk.c` lists the same three
addresses, and two more), but no device tree here gives its interrupts,
so the NT9852x machines leave it out.

`test-novatek.py` replays the driver: setup with its two read-back
loops, the `cs` line, polled bytes on an empty bus, four packets in one
TDR write reading the JEDEC ID of a `w25q80` put on a bus with
`-device w25q80,bus=spi`, SPICS_VALUE deselecting that flash and
ending its command, two-byte packets, and each instance's interrupt.

## PWM

`nvt-pwm` is the controller at `0xF0210000`, laid out as the kernel's
`pwm-na51055.c` and the HDAL's `pwm_reg.h` describe it:

- **Per channel:** CTRL (+8n, a cycle count in [15:0]) and PERIOD (+8n+4:
  rise, fall and base period, one byte each, and invert in bit 28). For
  channels 0–7 the high bytes of rise, fall and base period are at
  0x230+4n.
- **ENABLE (0x100):** writing a 1 starts a channel, and the register reads
  back the running set. The driver polls it.
- **DISABLE (0x104):** stops the channel and raises its bit in INT_STS
  (0xF0) and SPI 26. `nvt_pwm_disable()` waits for that interrupt.
- **Cycle count:** with one set, the channel stops by itself after that
  many periods, with the same interrupt. Enable waits for it, and the
  model times it at a nominal 30 MHz (the 120 MHz source over the
  drivers' default divider of 4).
- **CLKDIV_LOAD (0x10C)** sets CLKDIV_LOAD_STS (0xFC).

There is no output pin, but each channel drives the device's `out` GPIO
line n: high while it runs with a nonzero duty.

Nothing shipped for these SoCs drives the PWM. The OpenIPC and SDK
kernels have `CONFIG_PWM` off. The HDAL's `kdrv_comm.ko` carries a PWM
driver, but it binds only `nvt,nvt_kdrv_pwm` and refuses `nvt,nvt_pwm`,
which is what the vendor device trees (and this machine's) have. So the
test kernel from `build-novatek-test-kernel.sh` (see USB) also builds
`pwm-na51055.c` with sysfs. `qemu-boot/test-novatek-pwm.sh --kernel
testk/uImage.nt9856x-test` drives channel 0 through `/sys/class/pwm`
and checks the registers with `devmem`:

- a 1 ms period at 50 % gives base period 30000 and fall 15000
  (PERIOD 0x00309800, extension 0x00753A00);
- enable sets ENABLE, and disable returns on the stop interrupt and clears
  it;
- the vendor `cycle` attribute runs 20 periods, after which enable
  returns with the channel stopped.

All 7 checks pass. `test-novatek.py` checks the same in CI at register
level, along with the `out` line, the 20 ms cycle-count timing and the
divider-load status.

## USB

The block at `0xF0600000` is a Faraday FOTG200 dual-role controller. Its
host side has an EHCI laid out like Faraday's FUSBH200, which QEMU already
models: capabilities at 0x00, operational registers at 0x10, no
CONFIGFLAG, and the single port's PORTSC at 0x30. The vendor kernel's
`ehci_def.h` uses that layout under `CONFIG_USB_NVTIVOT_HCD`. `nvt-usb` is
`fusbh200-ehci-usb` with the rest of the 64 KiB block behind it, which the
host driver (`ehci-na51089.c`) programs:

- **+0x80 OTG control/status.** Bits [23:22] give the speed of the device
  on the port (0 full, 1 low, 2 high). `ehci_hub_control()` reads them
  instead of PORTSC's (`has_tt`, `ehci_port_speed()`), so a high-speed
  stick shows up as high speed. A_BUS_REQ / A_BUS_DROP are stored.
- +0x100, +0x1C8, +0x30C, +0x400 and the UTMI PHY at +0x1000 are
  storage.

On NA51089 the driver does not use the address in the device tree. Unless
TOP's version word reads 0x48210000 it adds 0x0F000000, so it maps
`0xFF600000`, and the machine maps the block at both addresses. Before
starting the controller, `nvtim_init_usbhc()` reads the PHY trim with
`efuse_readParamOps()`. That oopses unless the OTP driver is bound, and
the OTP driver's code (a shipped object) spins on the eFuse status bits.
So the device tree has the vendor's `nvt_otp@f0660000` node, and `nvt-otp`
models the handshake. Bit 0 of 0x20 powers the array and 0x30 bit 0 reports
it ready. A read sets 0x20 bit 4, which clears when done, with 0x30 bit 1
set (write 1 to clear) and the word at 0x08. The array reads as blank, so
every caller keeps its default trim. The device side (`nvt,fotg200_udc`)
is not modelled.

No shipped firmware for these SoCs has a USB host driver. The OpenIPC
kernels are built without `CONFIG_USB_EHCI_HCD`, and the SDK's kernel and
U-Boot leave USB off. `qemu-boot/build-novatek-test-kernel.sh` builds the
same kernel OpenIPC builds, with EHCI and USB storage added, to test
against:

- the source is `openipc/linux` branch `novatek-nt9856x`;
- the config is OpenIPC's `nt98566.generic.config`;
- the toolchain is OpenIPC's own, and the build runs in-tree like
  Buildroot. An out-of-tree build loses the OTP driver's shipped object.

Then:

```bash
bash qemu-boot/build-novatek-test-kernel.sh --out testk
bash qemu-boot/test-novatek-usb.sh --soc nt98562 --kernel testk/uImage.nt9856x-test
```

`--soc` names the OpenIPC release whose rootfs supplies busybox
(`qemu-boot/rootfs.squashfs.<soc>`); the kernel runs on either machine.

That test attaches a QEMU `usb-storage` stick
(`-device usb-storage,drive=...`). It checks that `ehci-nvtivot` binds at
`0xFF600000` and the stick enumerates at high speed (480 Mb/s) as `sda`.
It reads 1 MiB the host put there, writes 192 KiB raw that the host then
finds in the image, and keeps a vfat file across a remount: 11/11 on
nt98562 and nt98566. `test-novatek.py` covers the model in CI: the
EHCI at both addresses, PORTSC and the OTG speed bits with and without a
device, a port reset, the glue storage, and the OTP handshake.

## Random number generator

`nvt-rng` is the true random number generator that
`drivers/char/hw_random/nvt-rng.c` binds through the `rng@f0680000` node.
The driver ORs bits 8 and 9 into the control register at 0x00 and then
reads a word from 0x0C for every four bytes it hands out, with no polling.
The model follows what the NT98566 of a Reolink E340 reads back:

- control resets to `0x00180070`, so it reads `0x00180370` after the
  driver's init;
- 0x0C returns a fresh word on every read;
- 0x04, 0x08 and 0x10 to 0x20 read 0;
- bit 16 of control (`RNG_TDES_DONE`) shows in about one read in ten,
  clears itself and does not depend on the data reads. On the camera its
  real period is shorter than register polling could resolve, so the
  model draws it at random on each control read (probability 25/256)
  instead of timing it.

The words and the bit 16 draws come from QEMU's guest random source, so
`-seed` makes them repeatable and record / replay replays them. The seed
and ring oscillator registers of the vendor's `trng.h` and the block's
clocks are not modelled.

A kernel that registers the driver with a non-zero `quality` credits the
words to the entropy pool, and such a guest reaches `random: crng init
done` without a saved seed.

## Crypto

There are three security engines, each with its vendor driver in
`drivers/crypto/nvt_ivot/` (`na51089_crypto.c`, `na51089_hash.c` and
`na51089_rsa.c`). The device tree has the vendor nodes: `crypto@f0620000`,
`hash@f0670000` and `rsa@f06a0000`, with `mclk = <1>`. U-Boot's
`IOAddress.h` puts the hash engine at `0xF0700000`; the vendor device tree
and the clock driver (`f0670000.hash`) say `0xF0670000`, and that is
where it is.

**`nvt-crypto`** runs AES-128/256, DES and 3DES in ECB, CBC, CFB, OFB and
CTR, and AES-GCM. The driver builds CCM from CBC and CTR passes.

- **PIO:** one ECB block through the KEY, IN and OUT registers.
- **DMA:** a 0x280-byte descriptor holds the key, the IV, the CTR step and
  a header (direction, cipher, mode, key source, "get S0"). It ends in up
  to 32 `{src, dst, length, cfg}` blocks. The blocks form one stream up to
  the block flagged last; in GCM the first such group is the associated
  data.
- **Write-back:** the engine writes three values into the descriptor, and
  the driver depends on all of them:
  - **CV**, the IV that continues the stream. The driver chains requests
    longer than 32 blocks through it, takes CCM's CBC-MAC from it, and
    treats a CV still zero as an engine that has not finished.
  - **S0** = E(K, first counter block).
  - **GHASH** over the associated data, the ciphertext and their lengths.
    The GCM tag is S0 ^ GHASH.
- **Key manager:** with the key-source bit set, the key comes from an OTP
  key set. The OTP is blank, so that key is zero.

**`nvt-hash`** runs SHA-1, SHA-256 and their HMACs by DMA. Requests come
in chunks: the state carries over through the IV registers, the engine
pads the last chunk to the length in PADLEN, and it adds the HMAC's ipad
and opad blocks itself when asked. On NA51055 and NA51068 the driver
byte-reverses each word of the saved digest into the IV registers, which
the `iv-reversed` property models; NT9852x and NT98323 set it (see
[Security engines](#security-engines)).

**`nvt-rsa`** computes DATA ^ E/D mod N, from 256 to 2048 bits. The driver
writes the operands little-endian into the engine's SRAM through three
auto-incrementing ports, and reads the result back the same way. The CRC32
key-check modes are not modelled: such a request never reports done, and
the driver (which never asks for one) would time it out.

The engines complete each request at once. The ciphers are implemented
in the model itself: AES from QEMU's `crypto/aes.c`, and DES, SHA, GHASH
and a Montgomery bignum in the files. So nothing depends on which crypto
library QEMU was built with.

No shipped kernel enables these drivers. The vendor U-Boot does use the
cipher engine: `nvt_encrypt` and the encrypted-kernel path, keyed from
the OTP. `build-novatek-test-kernel.sh` (see USB) builds all three drivers
with the kernel's crypto self-tests on. testmgr then checks every
algorithm the drivers register, as it registers, against the kernel's
known-answer vectors:

```bash
bash qemu-boot/test-novatek-crypto.sh --kernel testk/uImage.nt9856x-test
```

That test checks `/proc/crypto` and reports 26/26:

- 22 `na51089-*` algorithms, `rsa` among them, report `selftest: passed`;
- testmgr has no vectors for DES and 3DES in CFB and OFB, so those four
  pass without having run.

Breaking the models on purpose (one output bit flipped) makes AES, DES,
GCM, CCM, SHA, HMAC and RSA fail, so the tests do reach the emulated
engines.

`test-novatek-uboot.sh` runs the vendor U-Boot's `nvt_encrypt 0`:
AES-128-ECB of its sample block under the OTP key, then decrypted back.
The ciphertext must be `fb ee 76 ee ...`, AES-128 under a zero key.

`test-novatek.py` checks the engines at register level, in CI:

- **Cipher:**
  - AES by PIO (FIPS-197);
  - AES-CBC and CTR (SP 800-38A), checking CV and a partial last block;
  - GCM (the McGrew and Viega vectors), checking that S0 ^ GHASH gives the
    tag;
  - DES and 3DES, and a key-manager key.
- **Hash:** SHA-1 and SHA-256 padded by the engine, a message hashed in two
  chunks, and HMAC (RFC 2202 and RFC 4231).
- **RSA:** 256, 512 and 2048-bit exponentiation, checked against Python's
  `pow()`.

## HDAL media

OpenIPC's `load_novatek` loads the vendor's HDAL kernel modules:
- kwrap, nvtmem and kdrv_builtin;
- kdrv_comm;
- the video capture, process, codec and gfx drivers and their kflow units;
- audio;
- the ISP, AE, AWB and IQ;
- the sensor driver.

They bind by device tree, so the machine generates the vendor nodes
(`nvt-peri.dtsi`, `nvt-media.dtsi`, `nvt-mem-tbl.dtsi`):
- every engine, with its windows and interrupts;
- the HDAL's software units (`nvtmpp`, `isf_flow`, `isf_vdocap`, ...);
- `/hdal-memory`;
- `/hdal-maxpath-cfg`, the path limits the units size by (`isf_vdoenc`
  fails its probe without it);
- `/pll_preset@0`. `nvt_preset_pll()` sets PLL5 to 297 MHz from it, which
  the sensor master clock divides to 27 MHz. Without it `ctl_sen` fails the
  open with "cannot find pll for MCLK".

Every engine is an `nvt-media` block (`hw/misc/nvt-media.c`): register
storage, plus the handshakes its driver waits on. Video pixels are real
from the sensor to JPEG (`hw/misc/nvt-pixel.c`), and the 2D graphics
engines and the ISE scaler compute their jobs (`hw/misc/nvt-gfx.c`). The
H.26x encoder codes real H.264 / H.265 when QEMU is built with x264 /
x265 (`hw/misc/nvt-h26x.c`). Audio is its own device, `nvt-audio`
(below).

- **SIE (sensor capture).** While `ACT_EN` is set, a frame comes every
  1/30 s, in three steps the way the sensor's lines would arrive:
  1. VD and the window starts;
  2. the line break points, half way;
  3. the window ends and the DRAM outputs' ends.

  An output in single mode clears its enable (`0xA4` bits 28..30) once
  its frame is written. That is how `ctl_sie` knows a buffer is complete
  and hands it on.

  At each frame end the SIE writes the sensor's picture to DRAM output 0
  (address `0x5C`, line offset `0x60` [15:2]), at the crop size (`0x2C`),
  packed as `0x60` [17:16] says (8, 10, 12 or 16 bits, a little-endian
  bit stream). The picture is a test pattern, as RGGB Bayer:
  - 75 % colour bars over the top two thirds;
  - a grey ramp below;
  - a white box that moves 24 pixels a frame.

  `-global nvt-media.picture=people.ppm` shows a still P6 scene instead,
  with `picture-alt=` and `picture-period=` as on `nvt-vcap316`.
- **IFE, DCE, IPE, IME, ISE, 2D graphics.** `kdrv_ipp` and the graphics
  driver work in linked-list mode: a list of 64-bit commands in DRAM
  (`kdrv_ipp_int_util.h`, `grph_ll.h`). The engine applies each UPD
  (a register write with byte enables) through its own registers, which
  include its interrupt enables, and follows NXTUPD. At NXTLL or NULL a
  job is done: some 1 ms later it raises frame and job end, plus list end
  after the last. The graphics engine raises list end only. `graph_isr`
  reports DMA idle as an abort.

  When IME finishes a job, the RAW frame the IFE was pointed at becomes
  YUV 4:2:0 semi-planar at each enabled IME output path:
  - IFE input: address `0x30`, line offset `0x34`, size `0x20`, depth
    CTRL1 [6:5];
  - IME paths 1 / 2 / 3: enable `0x04` bits 2 / 3 / 4, size `0x84` /
    `0x10C` / `0x18C`, Y and UV at `0x94` and `0x98` / `0x11C` and
    `0x120` / `0x19C` and `0x1A0`, line offsets `0x8C` and `0x90` /
    `0x114` and `0x118` / `0x194` and `0x198`;
  - the conversion: 2x2 demosaic, BT.601 limited range, nearest-neighbour
    scaling to the output size;
  - compression: a path whose line offsets are both shorter than its width
    is taken as compressed (NVX2, HDAL's SCE buffers: 1920 bytes for 2560
    pixels) and written as the `nvt-sce.h` stand-in, which the encoder
    reads. NT98528's driver has one enable for path 1's two planes, `0x04`
    bit 26 (`ime_set_encode_enable_p1_reg`). NA51089's bit is not checked,
    so the line offsets are what tells on both.

  RAW with lines shorter than the packed samples is compressed too. The
  SIE does not write that, and its coding is not known, so the picture is
  the test pattern (not `picture=`'s scene).

  The machine links IME to IFE (`ipp-input`). DCE's and IPE's corrections
  are not applied.

  Two waits of the drivers have no timeout: IFE's reset (control bit 0)
  clears itself, and an IPE gamma load from DRAM (control [9:8] = 1) raises
  gamma in end (status bit 5) at once. The table is not applied.

  The registers take byte and half-word accesses as well as words. The
  engine code reaches them through bit-field structs, and where a field
  fills a byte or a half-word the compiler stores only that
  (`ipe_eng_set_vertical_stripe_buf_reg()` writes IPE's height with a
  `strh`). In linked-list mode the structs are buffers in RAM; in direct
  mode they are the registers.
- **Direct mode.** A `vdocap` bound to a `vdoprc` with the direct
  function (`vcap: enable direct func`, what the Reolink E340's stock
  firmware runs) sends the sensor's lines from the SIE through IFE, DCE,
  IPE and IME without a stop in DRAM. There are no lists or jobs:
  `kdrv_ipp` writes each engine's registers "by cpu", sets the mode (IFE /
  DCE / IPE mode field 2, IME's source bit clear) and START (control
  bit 1), and the chain then runs at the sensor's pace, driven by
  `ctl_sie`'s events (`ctl_ipp_direct_flow_cb()`). In the model each SIE
  frame is a frame of theirs:
  - at its start DCE, IPE and IME raise frame start, and each engine
    takes its single-output enables (DCE `0x18`, IPE `0x0C`, IME `0x0C`)
    and clears them. `ctl_ipp_direct_get_single_out()` reads IME's back
    and drops the frame while one is still set;
  - at its end all four raise frame end. IME writes the paths that had a
    single enable set, from the SIE's pattern for that frame, and sets
    the frame's bit in its DRAM-end status (`0x5C`, write 1 to clear;
    the bit is `0x58` [8:4], which `kdrv_ipp` steps for each frame).

  The registers have no shadow: a setup written during one frame applies
  from the next frame end.
- **Frames started by register.** `kdrv_ipp` can also run a frame from DRAM
  with neither a list nor the SIE: IFE's mode field is 1, IME's source bit
  clear, and for each frame the driver writes every engine's load bits and
  then START, DCE's last. DCE's START, written without a load bit, begins
  the frame: DCE, IPE and IME raise frame start, and 1 ms later all four
  raise frame end, with IME's paths written. Clearing IME's START before
  that drops the frame. A START that a list writes, or one while an engine
  has a list queued, begins none. IME's single-output enables and DRAM-end
  status are left alone: NT98528's `kdf_ipp` checks the enables in direct
  mode only, and its IME driver does not use the status.

  The graphics engines and ISE do each job's work when it completes,
  from the register file as the list left it. The driver re-sends only the
  registers that changed, so the state carries over from job to job.

  The graphics engine's CONFIG (`0x04`) holds:
  - bit 0: AOP (pixel arithmetic) or GOP (geometry);
  - the precision, [6:4];
  - the 16-bit format, [10:8];
  - the GOP, [19:16], and the AOP, [28:24].

  Images A, B and C are at `0x70`, `0x80` and `0x90`, with their line
  offsets in the next word. They share the line count (`0x78`) and the
  bytes a line (`0x7C`). Modelled:
  - **A_COPY.** hd_gfx_memcpy is this engine, not a DMA block.
  - **PLUS / MINUS / MULTIPLY.**
    - At 8 bits, B's shift is its IN2 operator, results saturate, and
      OUT operator 4 takes the magnitude.
    - At 16 bits, the shift is CONST1 [3:0], bit 31 asks for the
      magnitude, and sums wrap.
  - **TEXT_COPY**, the fills the line and rectangle drawing becomes. At
    8 bits, byte k of CONST1 lands where the address is k mod 4.
  - **PACKING**: U and V planes into pairs, W counted in output bytes.
  - **RGBYUV_BLEND**: ARGB4444 / 1555 / 8888 or RGB565 onto NV12.
    - Colours convert with the formula of the vendor's own
      `argb_to_ycbcr`, so engine blends match the driver's fills.
    - Blending is per-pixel alpha.
    - With CONST1 bit 0, U / V are 4:2:0; bit 5 averages each 2x2 block.
  - **GOP flips and the half turn.** For a vertical flip the driver points
    C at the last line.

  The quarter turns and the remaining AOPs log as unimplemented.

  ISE scales Y8, U / V pairs or ARGB8888 from `0x10` / `0x18` / `0x20`
  (size, line offset, address) to `0x38` / `0x90` / `0x98`. It uses the
  method in `0x04` [9:8]:
  - bilinear, corner to corner;
  - nearest;
  - integration, as a box average.

  The blend rounding and the integration filter are this model's choices;
  the driver does not pin them down. The affine engine is not modelled:
  the release ships no `kdrv_affine.ko`.
- **H.26x.** `INT_FLAG` is write-1-to-clear, and software reset and DMA
  disable set their finish flags. A picture finishes with:
  - the picture in the bitstream buffer;
  - its length in `BS_LEN` (report slot 6) and the NAL length list;
  - the slice QP times the macroblocks or CTBs in `QP_SUM` (slot 19).

  A picture the buffer cannot take raises buffer full (bit 12) instead.

  The driver writes every parameter set and slice header in software,
  and the engine only codes slice data. The headers reach the engine
  through the BSDMA list at `0x06C`:
  - a count, then an address and length for each slice;
  - the length's top nibble is the bits used in the last byte;
  - H.265 adds a 1-byte entry after the last slice.

  On an IDR the first entry starts with the sequence header (SPS / PPS,
  plus VPS for H.265). HDAL skips those bytes in the buffer and takes
  them from its own copy. So a decoder always sees the driver's
  parameter sets, and real slices must fit them.

  When pkg-config finds x264 / x265 at build time (meson features `x264`
  / `x265`, auto: `configure -Dx264=disabled` builds without, `enabled`
  insists; nvt-media's read-only `x264` / `x265` properties say which),
  each stream (keyed by its BSDMA list) gets an encoder set up to match
  the driver's parameter sets in everything the slice data depends on.
  The encoder's own headers are parsed and checked against the driver's
  before it is used.
  - **H.264:** the driver's slice header goes out up to its deblocking
    syntax, then x264's. x264 is made to code at its slice QP and
    deblocking. In CRF mode the forced QP is exact; in CQP mode x264
    would clamp it. x264 has no `disable_deblocking_filter_idc` 2 (no
    filtering across slice edges), which a driver writes for a picture of
    several slices; the decoder must filter as x264 did, or its reference
    would drift from x264's.
  - **Several H.264 slices** of whole MB rows (NA51103's slice split): x264
    codes the picture in slices of the same MBs (`slice_max_mbs`), each
    under the driver's slice of the same first MB.
  - **H.265:** the slice header is built from two sources.
    - From the driver's: NAL type, POC and reference set.
    - From x265's: slice type, QP, SAO, deblocking and merge candidates.
    - x265 signals `cu_qp_delta` only with adaptive quantisation, so it
      runs in CRF with a small AQ strength, the picture QP still forced.

  The source is NV12 at `0x024` / `0x028`, with the line offsets in words
  at `0x084`, padded to the coded size. `FUNC_CFG` `[10:9]` 1 / 2 (NA51103's
  rotation) turn it a quarter counter-clockwise / clockwise: the source is
  the coded picture transposed. 3 is not modelled (filler).

  A compressed (SCE) source, `FUNC_CFG` bits 2 / 3 (what the NA51103 /
  NA51068 drivers set for HDAL's YUV420 SCE buffers, whose line offsets
  are 3/4 of the width: Sofia's 960x1080 streams come at 720), is read
  from the `nvt-sce.h` stand-in the capture writes on both chips' machines,
  and IME on NA51089's and NA51055's (`nvt-media` `sce-standin`): each
  line kept, resampled, in `ALIGN32(w) * 3 / 4` bytes at the line offsets
  and stretched back.
  Without `sce-standin` it is read as the plain picture it stands for
  (lines of 4/3 of the line offset rounded down to 32, the chroma as many
  of those lines below the luma as `0x028` is compressed lines below
  `0x024`). Novatek's compression itself is not modelled.

  **References.** The driver's slice headers decide which picture the
  decoder refers to; the engine reads it from the frame buffer at `0x034`.
  With temporal layers or a long-term reference that is not always the
  picture before. The model follows a stream's pictures since its IDR:
  - the frame buffer each was reconstructed into (`0x02C`), unless
    `PIC_CFG` (`0x0B4`) bit 4 is off: nothing refers to that picture
    (NA51103 / NA51068; NA51089's engine has every picture written);
  - the picture each referred to.

  A picture is coded by a whole-picture encoder whose own reference is
  the picture in the buffer at `0x034`; a stream keeps up to three. When
  none is at that picture -- or coding on the only one would lose a
  reference the stream may come back to (its parameter sets allow more
  than the last reference: H.264 more than one reference frame, H.265
  several short-term sets or long-term pictures) -- the model takes,
  in this order:
  - a rebuild: an encoder opened again and fed the IDR and each
    reference since, from their kept sources at their QPs. x264 and x265
    are deterministic, so its reference is, bit for bit, the decoder's.
    Bounded: 64 pictures, sources up to 24 Mi luma samples a stream, a
    rebuild coding at most 8 Mi samples again (four 1080p pictures);
  - else an encoder set up afresh that codes the picture as its first,
    intra: an I slice under the driver's header (H.264: the driver's
    fields without the P-only ones -- reference count, list
    modification, `cabac_init_idc`; H.265: the driver's POC, reference
    set and long-term pictures). That decodes as the picture whatever
    the reference, and the encoder is then at it, so the next pictures
    referring to it are inter coded again. No history is needed: long
    layered streams code on, more pictures intra.
    `-global nvt-media.h26x-rebuild=off` always takes this way (tests).

  - x264 invalidates a picture nothing refers to once coded
    (`x264_encoder_invalidate_reference`, a DPB of two): its encoder
    stays at the reference, so two H.264 layers never rebuild.
  - x265 has no such call: an H.265 picture nothing refers to is coded
    on a rebuilt encoder, or intra.
  - Such H.265 streams code without temporal MV prediction, whose scaling
    follows POCs that x265, fed a chain, does not have. The driver's
    long-term pictures go into the slice header as written.

  **H.265 slices.** The driver's slice split cuts whole CTB rows and
  does not filter across slices (`loop_filter_across_slices` off).
  - A slice a CTB row (the last may be shorter than a CTB): one x265
    codes the picture in its own slices, inter. x265 makes several
    slices only with wavefronts (`entropy_coding_sync`), which the
    driver's PPS lacks; in a slice of one row no row starts within the
    slice, so neither the CABAC synchronisation nor
    `end_of_subset_one_bit` happens and the data decodes under the
    driver's PPS. Wavefronts need an x265 thread pool (one thread here);
    x265 then holds each picture back until the next comes, so the
    model flushes it out. x265 filters across its slices, the driver
    does not: these streams code without deblocking and SAO, and the
    slice headers say so. The model checks that x265 kept wavefronts
    (it drops them without a thread pool) and otherwise codes as below.
  - Slices of several rows: each decodes like a picture of its rows --
    intra prediction, CABAC, deblocking and SAO all stop at its edges --
    so, like a tile column, each gets an x265 of its rows and goes out
    intra, an I slice under the driver's header. Inter prediction would
    reach across the slices, and x265's own slices of several rows carry
    wavefront syntax the driver's PPS does not have. A last slice
    shorter than a CTB (x265's smallest picture) is filler here.

  The slice data is filler, not coded, where the encoders cannot follow
  the driver: a reference no picture of the stream was coded into;
  other slice or tile layouts; a direct source.

  **Tiled H.265.** At 2880x1620 the driver codes H.265 in tile columns:
  - one row of two columns, 1472 and 1408 pixels;
  - one slice per column, the second starting at that column's first CTB;
  - no loop filter across tiles or slices.

  So each column decodes like a picture of its own. Intra prediction,
  CABAC, deblocking and SAO all stop at its edges, as at a picture's
  edges. Each column gets its own x265 at that width, which codes it as
  an intra picture.

  Its slice goes out as an I slice under the driver's slice: same
  address, NAL type, POC and reference set, and no temporal MV
  prediction. Inter coding could not be stitched this way: a motion
  vector near a column edge reaches into the next column, which the
  column's encoder never sees. Tiled streams are therefore all intra.

  Encoding runs in a worker thread (QEMU's thread pool), so a 5 MP
  picture does not hold the main loop:
  - the main loop reads the driver's headers and the source;
  - the worker sets the encoders up and codes;
  - the main loop then writes the bitstream and raises the interrupt.

  A reset while a picture is coding drops it.

  Without the libraries, every slice is a filler NAL unit, which decoders
  skip; on an IDR the sequence header still goes in front. The same
  happens for a stream the encoders cannot match:
  - several slices without tiles other than of whole CTB rows (H.265;
    of several rows, the last a CTB at least) or of whole MB rows
    (H.264), or tiles in rows or not one slice per column, or filtered
    across;
  - a direct-from-IME source;
  - a reference no picture of the stream was coded into.

  Such a stream stays filler until its next IDR. So does every stream
  after a migration, since the encoders are host state. A real picture
  too big for the buffer raises buffer full, and its stream waits for an
  IDR as well.
- **JPEG.** A baseline encoder (float DCT, the standard Annex K Huffman
  tables) reads the 4:2:0 picture:
  - Y and UV at `0x54` and `0x58`, line offsets at `0x60` and `0x64`;
  - MCU columns and rows at `0x28`;
  - each of these is stored minus one.

  It quantises with the tables the driver loads through the LUT port:
  table 1 holds the luma then the chroma table, zig-zag order, four bytes
  per word. The Huffman tables match the DHT in the driver's own header
  byte for byte. The scan ends in EOI after the software's header.

  With no picture to read, every block is coded flat grey ("DC difference
  0, end of block").
- **Audio: the DAI and the EAC** are one device, `nvt-audio`
  (`hw/misc/nvt-audio.c`), from `dai_reg.h` / `eac_reg.h` as the closed
  `dai.o` and `Audio.o` drive them.

  The DAI's five DMAs are TX1, TX2, RX1, RX2 and TXLB:
  - buffer addresses at `0x40`..`0x50`, sizes in words at `0x60`..`0x70`,
    and where each is now at `0x80`..`0x90`;
  - formats at `0x10` / `0x14` / `0x18`: mode, sample size, mono in DRAM.

  The address and size registers queue the next buffer:
  - enabling a DMA takes them (DMA loaded);
  - each buffer's end raises buffer done and takes them again, so the
    driver re-arms the queue from its interrupt;
  - a channel enable (`CTRL` bits 12..15) falling raises stopped, which
    the driver waits on.

  The driver spins on the current-address registers when it stops, so
  they advance with time.

  Neither block holds the sample rate. The clock tree gives the DAI 256
  times it: PLL7 through the eacdac and DAI dividers at CG `0x38`. The
  kernel's clock setup leaves 48 kHz. The DMAs run at that rate on the
  virtual clock, and buffer ends land on time.
  - **RX** captures a test tone: 1 kHz left, 1.5 kHz right, half scale
    (`-global nvt-audio.tone-hz=`, 0 for silence). With
    `rx-source=audiodev` it captures the host's input instead.
  - **TX1** plays to the machine's audiodev (`-M ...,audiodev=` or
    `-audio`), if one is given, through the EAC's DAC path:
    - its enable;
    - L/R averaging, which the driver sets;
    - its digital gain, 0.5 dB steps from 0xFF.

  The ADC enable and digital gain mute the capture. TX2 and TXLB move
  their buffers but are not heard. The host's audio is a sink and a
  source; it never paces the DMA.
- **CSI, LVDS, the sensor PHY, TGE, SIF, the DDR arbiter.** Storage.

`-global nvt-media.trace=on` logs every access to the media blocks; the
access logs are how the handshakes above were worked out. A run under
`-d unimp` with trace on can grow by gigabytes a minute, so write it to
`/mnt/data` or cap it (`ulimit -f`).

`qemu-boot/test-novatek-hdal.sh` (CI, both machines) boots the OpenIPC
release with `sensor=sc501ai`. It runs the release's own `load_novatek`
in a chroot of its SquashFS root, and checks that all 26 media drivers
and units bound.

With `--samples DIR` it also runs the SDK's HDAL sample programs, with
their files on an emulated SD card. `qemu-boot/build-novatek-hdal-samples.sh`
builds them from the vendor SDK (not in CI). The run checks 75 things
(108 with `--kmods` and an `ai_net` model, 122 with the detectors and
motion detection, below):
- `hd_video_record` (sensor, SIE, the IPP, H.265) and
  `hd_video_encode_only` (H.265 and H.264, from a patterned file) write
  their bitstreams. With x264 / x265 built in, and ffmpeg on the host:
  - `hd_video_record`'s tiled stream decodes without an error to the
    sensor's picture: the bars, the ramp, the box moving;
  - both of `hd_video_encode_only`'s streams decode without an error to
    the input's frames in order, each within 30 dB PSNR;
- both of `hd_video_snapshot`'s JPEGs decode as 2880x1620 pictures;
- `hd_video_capture_only` runs;
- eleven `hd_gfx_only` operations run cleanly, with these results:
  - copy, colour transform, lines, rectangles and a job list: the
    expected green, red, blue and white;
  - rotation flips the picture;
  - 3-plane to 2-plane;
  - scaling up and down from patterned inputs;
  - the 1 MiB DMA copy and 16-bit subtraction pass the sample's own
    comparisons;
- the audio samples, run with the machine's audiodev a wav file:
  - `hd_audio_capture_only` captures the test tone, 1 kHz left and
    1.5 kHz right;
  - `hd_audio_output_only` (playing that capture) and
    `hd_audio_livesound` (capture looped to playback) leave both tones
    in the wav;
  - `hd_audio_record`'s AAC decodes (ffmpeg) to them.
- with the display modules, `hd_video_output_only` (colour bars from a
  file) and `hd_video_liveview` (the sensor) put their pictures on the
  panel: QEMU's screendump of each, taken half way, shows the bars.
- with the AI modules, `ai_op`'s five operators give the results
  [AI engines](#ai-engines) lists, and `ai_net`'s ImageNet classifier
  calls the test picture a sea snake.

None of them reports an HDAL error.

The samples run against the release's own `libhdal.so`. That library is
a uClibc build, and the OpenIPC rootfs answers its `libc.so.0` with musl,
whose `mmap()` takes a 64-bit offset where uClibc's code passes 32 bits.
libhdal's first mmap, of `/dev/log_vg`, then fails, and it writes through
`MAP_FAILED`. So the samples are built with the SDK's uClibc toolchain
and run under its runtime, which the builder bundles.

The SDK's sensor samples name an IMX290 or use 1920x1080 buffers; the
builder sets them to the SC501AI's 2880x1620 mode, the only one its
driver offers.

`hd_video_encode_only` stops its encoder on `q` while its feed thread may
be about to push one more frame. That push then fails (`push_in error`,
-19 or -26), about once in ten runs here, and on silicon too. The
builder therefore joins the feed thread before the encoder stops.

With Python PIL, the run also checks the snapshots' content: the eight
colour bars, the ramp from dark to light, and the box moving between the
two snapshots.

`test-novatek.py` checks each engine's handshake at register level, in CI.

## AI engines

`kdrv_ai` drives three engines, named by the `ai@f0c60000` node's three
windows in this order:

| engine | window | SPI | does |
|---|---|---|---|
| NUE | `0xF0C60000` | 14 | vector layers: fully connected, SVM, ROI pooling, softmax |
| NUE2 | `0xF0D50000` | 13 | preprocessing: YUV to RGB, scaling, mean subtraction |
| CNN | `0xF0CB0000` | 11 | convolution, batch norm, element-wise, activation, pooling, deconvolution |

Their registers are in `cnn_reg.h`, `nue_reg.h` and `nue2_reg.h`. The
SDK's rtos tree has `kdrv_ai` as C source, and the Linux tree has it as
objects. Its `clock-frequency` has one cell an engine, 600, 480 and
600 MHz. The tree's CNN window is `0x22C` long, one register short of
the checksum counter at `0x22C` that the driver reads, so the generated
one is `0x230`.

All three are `nvt-media` IPP-style engines:
- CTRL bit 0 resets.
- Bit 1 runs a job set up in the registers. Its done is status bit 0.
- Bit 28 fires a DRAM linked list. Its status bits are job end 10, list
  end 8 and broken list 9.
- Interrupt enables and status are NUE `0x38`/`0x3C`, NUE2 `0x3C`/`0x40`
  and CNN `0x08`/`0x0C`, write 1 to clear.
- Lists start at NUE `0x024`, NUE2 `0x014` and CNN `0x040`.
- The DMA-disable registers (`0x1AC`, `0x098`, `0x1FC`) read idle in
  bit 15, which the driver polls.

The AI lists add two bits to the IPP's update command:
- **Bit 59** adds the list base register (NUE `0x1CC`, NUE2 `0x09C`,
  CNN `0x204`) to the update's value. A list's addresses are relative to
  it, so the same list can run on another buffer.
- **Bit 60** marks the job's last update. The engine runs the job, then
  carries on with the next command, so one list holds a whole network,
  a layer a job. There is no job-end command between them.

`hw/misc/nvt-ai.c` does the work of a job. The jobs run on a worker
thread with a copy of the registers, because a CNN layer can take
200 ms of host time.
- The work logs its writes. They land in guest memory with the job's
  done interrupt, when the work comes back to the main loop.
- A reset or a loadvm detaches a job in flight, which then leaves
  memory untouched.
- A job running at a migration runs again on the destination, from the
  registers it started with.
- Intermediate values saturate rather than wrap, and a job too large to
  run at once logs as unimplemented.

**NUE, fully connected** (`kdrv_ai_tran_nue_fc_parm`) is mode 0 (SVM)
with kernel 1 in dot mode.
- The inputs (`0x00C`) are 8 or 16 bits, MODE0 bit 12, signed by bit 4.
- The weight rows (`0x014`) are 12-bit, an LSB-first bit stream. With
  MODE1 bit 21 (quantised) they are 8-bit.
  Bit 20 makes them FCD-compressed (below).
- 8-bit operands enter the 12-bit multiplier top-aligned, so each one
  counts x 16. `ai_op`'s 8-bit inputs and weights therefore come out
  x 256, and the classifier's u8 inputs against 12-bit weights x 16.
  16-bit operands (the face network's embedding layer) enter by their
  top 12 bits.
- The weight row length is at `0x040` [13:0], the rows at [28:16], and
  the input vectors at `0x048`.

The kernel's result is

    k1[o][j] = ((sum_k ((x'[o][k] * w'[j][k]) >> fshift)) * gain
                >> gshift) + offset

where gain and its shift are at `0x04C`, and the offset (21 bits,
signed) and fshift, the SDK's weight shift, at `0x050`. fshift applies
to each product before the sum. Output paths 1 and 3 (MODE1 [9:8])
write `k1` as s32. Path 0, with result mode 1 (MODE1 [5:4],
`SUB_RHO`), is the classifier's:

    r = (k1 >> rho_fmt) - rho[j]

- `rho_fmt` is `0x058` [19:16] + 3.
- `rho` is a 12-bit value a row, from the same kind of stream at
  `0x01C`. With MODE1 bit 11 it is the constant at `0x058` [11:0].
- Then comes the ReLU (MODE1 bit 25, its slope at `0x054`), and its
  shift, `0x054` [23:20] (bit 16 makes it a left shift).
- The output is 16-bit (MODE0 bit 16) or 8-bit (r >> 8), signed by
  MODE0 bit 8, one a row, a vector's rows together.

The detectors' heads use two more NUE modes. Both read a planar map: W
and H at `0x040` [13:0] / [28:16], C at `0x044` [27:16], the element
type from MODE0 bits 4 / 12. The input scale-shift at `0x0F0` is
identity in every model.
- **Permute** (mode 4, channel first) writes each pixel's C elements
  together, the pixels `0x034` bytes apart. The converter stripes wide
  maps by channel, so the gap between pixels belongs to other jobs and
  is left alone. The shift after it is `0x1C4`.
  With MODE1 bit 3 (height first) the input is planar C x W x H, a
  column's pixels come out together, and `0x034` is from column to column.
- **Softmax** (mode 6) works on each pixel's channels, in groups of
  `0x0EC` [23:16]. The input shift ([7:4], bit 0 left) brings the
  logits to Q.8, at most 12 bits. The probabilities come out in Q.15
  through the output shift ([15:12], bit 8 left), and are written the
  same way as permute: each pixel's channels together. The two permutes
  that follow it in every model only undo that layout.

**NUE2, preprocessing** (the 528 register layout NA51089 uses). FUNC
`0x004` bit 0 turns on YUV to RGB, bit 1 the mean subtraction, bits
[13:12] pick the input (0 NV12, 3 RGB planes), and bit 14 makes the
output signed. The pipeline is:
1. YUV to RGB, full-range BT.601 with chroma replicated;
2. bilinear scaling from `0x044` to `0x058`, corners to corners. The
   step `kdrv` programs is (in − 1) / (out − 1);
3. the mean subtraction: a DC mean a channel (`0x060`), or planar
   (`0x010`, R G B bytes a pixel, its size at `0x05C`, replicated by
   `0x060` [25:24]);
4. the scale-shift at `0x07C`. A scale of 0 means no scale-shift: the
   classifier uses it, and wants plain pixel less mean;
5. a clamp to the output's range.

The outputs go to `0x018..` with line offsets at `0x030..`.

**CNN** (`cnn_reg.h`; the driver's mapping is `kdrv_ai_tran_cnn_parm`).
A job is one layer, or one stripe of a layer, described entirely by its
registers.
- **Input.** `0x010`, with its line and channel pitch at `0x020` /
  `0x024`. It is W x H x C at `0x05C` / `0x060`, 8 or 16 bits (IO
  `0x064` bit 5), signed by bit 4. Bit 0 is image mode, which the 7x7
  stem uses.
- **Batches.** `0x060` [18:12] is the number of input maps, each run on
  its own. With more than one, the line pitches (`0x020`, `0x04C`,
  `0x054`) are from batch to batch, and a map's lines are packed.
- **Convolution** (MODE `0x004` bit 12).
  - The kernel comes from `0x068` [3:0] (11x11, 7x7, 5x5, 3x3, 1x1, the
    1-D shapes, 9x9), the stride from [5:4], the output channels
    ("sets") from [19:8].
  - Each padded side (`0x06C` [3:0]) pads half the kernel with zeros.
  - The weights at `0x030` are 12-bit signed, an LSB-first bit stream
    ordered [set][channel][ky][kx]. `0x0D4` holds their length in bits.
    MODE bit 16 makes them FCD-compressed (below).
  - The accumulator is wide, and 16-bit inputs lose 8 bits first.
    `CONV_SHIFT_ACC` (`0x068` [22:20]) shifts it right before anything
    else.
- **Scale-shift stages.** Six stages (`0x0A8..0x0BC`), each
  `(x * scale) >> shift`, or `<<` with bit 0. The scale is [27:12], the
  shift [8:4]. Every right shift on the CNN rounds half away from zero.
- **The chain.**
  1. conv;
  2. `0x0AC`;
  3. the bias;
  4. a ReLU (MODE bit 13, slope at `0x08C`; without a convolution it is
     after step 7);
  5. BN (bit 8);
  6. element-wise (bit 11);
  7. `0x0B0`, its result clamped to signed 16 bits;
  8. a clamp to 16 bits and the activation (bit 9; a ReLU with a leaky
     slope at `0x090` / `0x094`, whose bit 16 negates the input first).

  A job without a convolution but with BN or element-wise starts at
  `0x0AC` with its input as it is.

  What MODE bit 4 changes is not known. `kdrv_ai` sets it for its
  activation types 1 and 2, gives type 1 the same parameters as a ReLU, and refuses type 2. It
  also has a LUT mode, bit 6, which it leaves at 0. So bit 4 may select a
  table (tanh, sigmoid): such a job runs as a ReLU, its output may be
  wrong, and it is logged.
- **Bias.** Without BN the record at `0x038` is 2 bytes a set: a signed
  12-bit bias in the low bits, `<< CONV_SHIFT_B` (`0x06C` [12:8]). It is
  added after `0x0AC`, whatever the output's width. With BN it is in
  BN's own record.
- **Element-wise.** The second map is at `0x03C` (pitches `0x028` /
  `0x02C`, type `0x084` [1:0]) and goes through `0x0A8`. The result is
  `((a * coef0) >> shift0) + ((b * coef1) >> shift1)`, or the larger of
  the two terms (MODE [3:2] = 2), then `>> outshf`. The coefficients are
  `0x088`, the shifts `0x084` [8:4], [16:12] and [24:20].
- **BN.** The record at `0x038` is 8 bytes an output channel: alpha
  [23:0] signed 24-bit, then mean [35:24], beta [47:36] and, after a
  convolution, its bias [59:48], all signed 12-bit. The bias is shifted as
  without BN and added before the ReLU of bit 13, `x` being what comes
  after it. The stage is

      y = ((x - (mean << m)) * alpha >> a) + (beta << b)

  with m, b and a in `0x078` [4:0], [12:8] and [25:21].
- **Two outputs.**
  - out0 (`0x044`, IO bit 8) is act0, then `0x0B4`, then >> 8 if it is
    8-bit (a 16-bit out0 keeps the fraction bits).
  - out1 (`0x048`, bit 13) is act1, then `0x0B8`, then the pooling
    (bit 10), its shift (`0x09C` [6:4]), then `0x0BC`.

  The datapath carries 8.8 fixed point, which out0 drops at its end and
  out1's scale already folds in. A 16-bit output keeps 8 fraction bits
  more than an 8-bit one on either path. A job without convolution feeds its
  input straight to the outputs: a pooling layer.
- **Pooling.**
  - Local pooling is max or average (`0x098` bit 0), 2x2..5x5
    ([9:8]), stride 1 or 2 (bit 4), pads of half the kernel, ceil or
    floor (bit 1).
  - Global pooling (MODE bit 5) is `sum * mul >> (shift + 10)` (`0x09C`
    [18:8], [24:20]).
- **Output layout.** Outputs are clamped to 8 or 16 bits (IO bits 9 /
  12), signed by IO bits 6 / 7 / 14. They land planar, with the pitches
  at `0x04C..0x058`.
- **Deconvolution and scale-up** (MODE [1:0] 1 / 2) run alone, into
  out0 through `0x0B4`, with no 8.8 drop.
  - Deconvolution spreads the map out with stride − 1 holes between
    pixels and adds pad rows and columns (counts 0..3, `0x0A0`). The
    holes and pads take the pad value. The convolution that completes it
    is jobs of its own.
  - Scale-up repeats each pixel `rate` times each way (`0x0A4`).
- **Stripes and depthwise layers.** A tall layer runs as row stripes
  that overlap and recompute. A depthwise layer runs as a job a channel,
  one input and one output channel each, often in image mode. Each job
  is self-contained, so neither needs anything of its own.
- **FCD-compressed weights** (CNN MODE bit 16, NUE MODE1 bit 20) are
  canonical Huffman codes of 1 to 23 bits, an MSB-first bit stream.
  - `0x0D4` (NUE `0x0F4`) is its length in bits. From `0x0D8` (`0x0F8`)
    is the first code of each length, left-aligned in [30:8], bit 31
    valid; from `0x134` (`0x154`) its symbol, 16 bits each.
  - A symbol indexes 16-bit entries at the address in `0x034` (`0x028`):
    12-bit weights, or 8-bit ones if quantised (bit 17; NUE 21). K-means
    (bit 19; NUE 23) has 12-bit ones, `0x200` bytes further on.
- **PReLU.** The compiler builds it from three jobs. ReLU(−x) is an
  activation with ACT bit 16 set; ReLU(x) is another activation; an
  element-wise job adds them, its BN scaling the first by the negated
  slopes (negative alphas). In a depthwise layer, a job a channel, it is
  instead that job's leaky slope.

Most of this is the register map. The weight, BN and bias layouts, the
8.8 datapath and where the scales sit are not in the SDK. They were
fitted to the SDK's networks:
- **Weights.** The 12-bit weights correlate between neighbouring taps
  in that order only.
- **Ranges.** With these choices every job of the classifier keeps its
  int8 output in range, and the classifier names its test picture.
- **Bias.** Its placement is fitted, not read from the SDK. It goes after
  `0x0AC`: before it, the person and face detectors find nothing, and
  the face recognition network's embeddings stop telling people apart.
  An earlier width-dependent rule (before `0x0AC` for 16-bit outputs) had
  been fitted while BN alpha was read unsigned. With alpha signed, the
  person / vehicle detector finds all three vehicles in the dashcam
  frame, not one, with the bias after `0x0AC` everywhere.

`-global nvt-media.ai-dump=DIR` writes each AI job's registers to
`DIR/jobs.bin`, and snapshots RAM at the first CNN and NUE jobs and at
each softmax (a detector head's logits). The
fitting was done offline against those dumps, and the C model matches
that reference bit for bit.

Not modelled, and logged as unimplemented:
- on the CNN: element-wise multiply, FCD sparse mode, channel stripes,
  out0's intermediate mode and row offset, batches with element-wise;
  and tanh and sigmoid, except that a job with MODE bit 4, which may
  mean them, is not refused but runs as a ReLU (above);
- on the NUE: ROI pooling, reorg, anchors, FCD sparse mode, the
  other SVM kernels;
- on NUE2: pad, HSV and rotation.

Some details are guesses that the networks do not pin down:
- NUE's and NUE2's rounding, which is half up at each right shift;
- the YUV to RGB matrix;
- NUE2's output channel order (R first);
- the element-wise main input's scale;
- the softmax's exact exp.

**Modules.** As with the display, the OpenIPC release leaves the AI
modules out and its toolchain has them (`sdk/kmod/hdal`). The SDK's init
loads them in this order:
1. `kdrv_ai ai_net_supported_num=5` (the AI turnkey's `ai_ko.sh`; the
   face detector runs as process 2, which the SDK's 2 refuses);
2. `kflow_cnn`, `kflow_nue` and `kflow_nue2`;
3. `kflow_cpu` and `kflow_dsp`;
4. `kflow_ai_net`.

**Samples.** `ai_op` (`samples/ai_op`) runs single operators through
`vendor_ai`:
- operator 0 is a fully connected layer on the NUE;
- operators 1..4 are NUE2's preprocessing of a 512x376 NV12 picture,
  which the builder copies from the SDK's `ai_pattern`.

**Networks.** `ai_net` runs a model through `kflow_ai_net` as one
linked list per engine. A model carries its chip id (`nn_verinfo.h`),
and the release's `kflow_ai_net` accepts only id 4 on chip `0x7021`.
The SDK v1.01.002's `ai_pattern/para/nvt_model.bin` has id 1
(`NN_CHIP_CNN25_A`, the NT98520), so on this chip it is refused:

    nvt_ai_chk_vers() chip(0x00007021) not support id(0x00000001)

SDK v1.01.007 ships the same network built for this chip (id 4). It is
BN-Inception, ImageNet's 1000 classes, 17 MB, and runs as:
- NUE2's preprocessing to 224x224;
- 93 CNN jobs;
- four NUE FC jobs;
- softmax on the CPU.

The v1.01.007 AI turnkey package has id-4 detectors as well (`pdcnn`,
`cddcnn`, `pvdcnn`, `frcnn`). Under QEMU, with the release's modules and
the v1.01.002 `ai_net`, the classifier calls `ai_pattern`'s picture what
it is:

    1. no=65, label=sea snake, score=0.514828
    2. no=58, label=water snake, score=0.286910
    3. no=67, label=diamondback, diamondback rattlesnake, ..., score=0.064323

A run takes about 2.5 s of host CPU.

**Detectors.** The v1.01.007 AI turnkey package has id-4 detector models
(`CNNLib/para`). SDK v1.01.007 has their samples and their closed
post-processing libraries (`vendor/third_party`), whose anchors and NMS
run on the CPU. Its user-space `vendor_ai2` checks for a `kdrv_ai`
version the release modules do not report. So the builder links
v1.01.007's samples and detector libraries with v1.01.002's
`vendor_ai2`, which works.

| sample | model | jobs | finds |
|---|---|---|---|
| `ai2_pdcnn_sample` | `pdcnn` (people), `public` (7 classes, to reject boxes) | 1752 a picture | people |
| `alg_pvdcnn_sample` | `pvdcnn/nvt_model_prune37`, `public` | about 300 | people (class 1), vehicles (2) |
| `alg_fdcnn_ai2_sample` | `fdcnn_method2_light` | about 600 | faces, five landmarks each |
| `cddcnn_sample` (ours) | `cddcnn` (pets), `public` | about 3000 | cats and dogs (category 1) |
| `frcnn_sample` (ours) | `frcnn` (face recognition) | about 3600 a face | a 128-value embedding |

`cddcnn` has a library (`cddcnn_ai2`) but no sample, so
`qemu-boot/novatek-cddcnn-sample.c` is one. It follows the turnkey
guide's flow (2.1.3, 2.2.3) and the other samples' API use: the picture
scaled to the network's 1024x576, `cddcnn_process`, then
`limit_fdet_process` with the `public` network and class 1. It writes
both: the network's proposals to `cdd_raw_results.txt`, those limit_fdet
keeps to `cdd_test_results.txt`. `cddcnn_version_check` needs each
model buffer 32-byte aligned, or it rejects the model (`fmt_main 0`).

`frcnn` has neither library nor sample, in any SDK release: the turnkey
ships the model alone. The model's own tensor descriptors say what it is:
input `data`, 112x112x3; output `BatchNormalization_fc1_Y`, 1x1x128,
s16 with 13 fraction bits. That is the InsightFace / ArcFace layout of a
face embedding (a MobileFaceNet: depthwise layers, PReLU, a global
pooling, a fully connected layer and BN).
`qemu-boot/novatek-frcnn-sample.c` runs it through `vendor_ai_net`
alone, on 112x112 NV12 faces aligned to the ArcFace template by their
five landmarks. It writes each face's 128
values. The turnkey's models start with 32 bytes of their own; the
detector libraries step past them, and the sample does too, or
`kflow_ai_net` reads chip id 0 and refuses the model.
`alg_fdcnn_ai2_sample` asks for a second DDR (`NN_USE_DRAM2`), which the
NT9856x does not have; on silicon it fails as here. The builder turns it
off.

On their pictures under QEMU:
- **pdcnn** finds the two large people in a composite of OpenCV's
  `messi5` and `basketball1`, both again at the smaller size, and the
  facing person in `basketball1`. It misses the one turned away.
- **pvdcnn** finds the large Messi and the facing man (0.95), and in the
  SDK's dashcam frame the truck, the white car ahead and the small car on
  the left (0.97..0.99).
- **fdcnn** finds the astronaut's face, its landmarks on the eyes, nose
  and mouth corners, and the facing man's face in `basketball1`.
- **cddcnn** proposes scikit-image's `chelsea` (a cat, 0.98) and the dog
  cropped from darknet's `dog.jpg` (0.92), and nothing in the dashcam
  frame. In the whole `dog.jpg` (dog, bicycle and truck) it proposes
  nothing. limit_fdet then rejects both pets: its classifier puts the
  cat in class 5 (0.46) and the dog in class 5 (0.81), not class 1 at
  0.7. That classifier confirms pvdcnn's people as class 0 at 0.93..0.98,
  so the rejections are taken as the model's, not the emulation's.
- **frcnn**, on faces from the `face_recognition` project's example
  photos (three of Obama, two of Biden, one each of two other men), gives
  cosine similarities of 0.68..0.76 between Obama's photos and 0.82
  between Biden's; between different people they are −0.05..0.18, and a
  grey square scores below zero against every face. A mirrored photo
  scores 0.96 against its original.

A picture takes 4..11 s of host CPU. The job runs on the vendor's own
code end to end: the graphics engine scales the picture, NUE2 and the
CNN and NUE run the network, and the vendor's library post-processes on
the CPU.

**Tests.** `test-novatek-hdal.sh --kmods DIR` loads the AI modules and
checks that they load and `kdrv_ai` binds the engines. CI runs this.
With `--samples` too, it runs `ai_op`'s five operators and checks them:
- operator 0's 10240 outputs are each 4480, which is
  sum_k (k & 7)² over the sample's inputs and weights;
- operator 2 is 384x282 R, G and B planes;
- operators 3 and 4 equal operator 1's 512x376 planes less the planar
  mean (128) and the DC means (128, 127, 126);
- operator 1's channels are the test picture's colours.

When the samples carry the v1.01.007 model
(`build-novatek-hdal-samples.sh --ai-model`), it also runs `ai_net`.
Its top class must be the sea snake, at 0.3 or more. With the detectors
(`--sdk7` and `--turnkey`), it runs the five samples on their pictures.
Their 30 MB of models and pictures is too large for the initramfs, so
the test packs it as a SquashFS on a second SD card (`-drive
if=sd,index=1`), and the guest copies it to the vfat card the samples
read. It checks that each finds, near where they are:
- **pdcnn**: the three people;
- **pvdcnn**: the two people and the three vehicles;
- **fdcnn**: both faces, with the astronaut's eyes within 12 pixels;
- **cddcnn**: the cat and the dog among the network's proposals, as
  category 1 at 0.8 or more, and no proposal in the dashcam frame;
- **frcnn**: all nine faces embedded, under 1% of the values at ±4. Each
  photo of Obama and Biden is nearest another of the same man; the
  mirrored Obama is nearest its original; and every pair of one man
  scores above every pair of two. The grey square scores below every
  pair of one man.

`test-novatek.py` checks, at register level:
- the idle bits;
- a fully connected job;
- an NV12 picture scaled and mean-subtracted;
- a CNN list of two jobs fired by bit-60 updates, one value based by
  bit 59, whose list end runs neither job again;
- the compute against its own arithmetic:
  - a CNN 3x3 layer (12-bit weights, BN, ReLU, out0);
  - 3x3/2 max pooling;
  - global average pooling;
  - NUE output path 0 (rho, 16 bits), with 12-bit rows of an odd
    length;
  - NUE2's scale 0;
  - scales at their largest saturating;
  - for the detectors: a convolution with a plain bias, deconvolution,
    scale-up, the element-wise add of two s16 maps, and NUE's permute
    and softmax;
  - for face recognition: ACT bit 16, BN with negative alphas, a global
    average into a 16-bit out1, and NUE FC on 16-bit inputs.

## Motion detection

The MDBC (`hw/misc/nvt-md.c`, an `nvt-media` engine) is at `0xF0C10000`,
SPI 46, under `kdrv_md.ko` (`mdbc_reg.h`). Like the display and AI
modules, the release leaves it out and OpenIPC's toolchain has it. Its
node must be named `md@f0c10000`: probe looks its clock up by the
device's name.

A trigger (control bit 1) takes a frame:
- 8-bit Y and NV12 CbCr, 60x60 to 960x1022 (a UV line offset below the
  width, which a camera's firmware programs, is read as the width);
- the background model, in three DRAM buffers that only the engine
  reads. Software passes them back in place, and the emulation lays them
  out its own way.

It writes the foreground as one bit a pixel, row-major, LSB first, 1 for
motion. Then it raises frame end (status bit 0, write 1 to clear).
`kdrv_md` waits for that with no timeout, so a missing interrupt hangs
the process.

The SDK does not describe the algorithm. The parameters are named after
SuBSENSE (LBSP descriptors, a sample model, minimum matches, update
rates, neighbour diffusion, ghost removal). The emulation is a reduced,
deterministic version of it:
- INIT seeds each pixel's samples with its own value.
- Otherwise a pixel is foreground when fewer than `BC_MIN_MATCH` samples
  are within `D_COLOUR` in Y, `D_LBSP` in descriptor Hamming distance and
  `UV_THRES` in chroma. Each ROI has its own thresholds.
- Background pixels refresh a random sample at a rate of 1 / `BC_MIN_T`,
  and with neighbour updates on, a neighbour's sample too.
- With ghost removal on, a pixel that stays foreground for more than
  `BC_MAX_FG_FRM` frames updates as if background.
- The foreground then goes through the four 3x3 stages. A stage's select
  bit adds pixels that have enough neighbours set; a clear bit keeps only
  those. A threshold of 0 skips the stage.

The random numbers are a 15-bit LFSR whose state is kept in the RND
register, hashed for each draw (its successive states are only shifts of
each other). A run therefore always gives the same bitmaps. With
`DBG_RND_EN` every frame starts from the same seed. RND, the frame
counter and the luminance difference are read-only. Control bit 0 resets
the engine: a running job and the status go, and the interrupt enables
(written before it) stay.

The SDK's `alg_md_sample` runs the engine and then `lib_md`'s alarms:
- a global alarm when over half the picture moves;
- a sub-region alarm over rows 0..89.

It reads 160x120 frames from `MDBCP/DI/pic_NNNN`, and the SDK ships none.
`build-novatek-hdal-samples.sh` writes 11 of them: a still textured
scene, with a bright 120x100 block moving through frames 4..7. With
`--kmods` and `--samples`, `test-novatek-hdal.sh` loads `kdrv_md` and
checks that it binds. It then checks that both alarms come in frames
4..7, and in no other frame.

`test-novatek.py` checks at register level:
- INIT reports no motion and raises frame end;
- the still scene then matches its model;
- a bright block is foreground, and nothing 3 pixels off it is;
- the frame counter counts;
- an erosion stage gives exactly the previous bitmap's pixels with all 8
  neighbours set;
- with ghost removal, a lasting change is absorbed (BC_MIN_MATCH 4);
- a reset straight after a start leaves no frame end and no status.

## IVE

The IVE (`hw/misc/nvt-ive.c`, an `nvt-media` engine) is at `0xF0D70000`,
SPI 53, under `kdrv_ive.ko` (`ive_reg.h`). Its node must be named
`ive@f0d70000`: probe looks its clock up by the device's name. The tree
gives the window as 0x6C, but the driver writes 0x6C on every job, so
the machine maps 0x100.

OpenIPC's toolchain has a `kdrv_ive.ko`, but it cannot load. It calls
`kdrv_ive_waitdone_nonblock`, which the v1.01.002 objects it was linked
from lack. `build-novatek-hdal-samples.sh --kernel DIR` rebuilds the
module from v1.01.007's sources and closed objects against a configured
4.19.91 tree. The release kernel has no MODVERSIONS, so the vermagic is
all the module has to match.

A job is an 8-bit image down a pipeline. FUNC_EN turns each stage on,
and a stage that is off passes its input on:
- the general filter (7x7) or IRV;
- the 3x3 median (median, max, min, or the median over a threshold);
- the 3x3 edge filter and non-maximum suppression;
- the threshold LUT;
- the 5x5 morphology.

The integral image comes off after the median. OUT_DATA_SEL picks the
output: a 1- or 4-bit result packed LSB first, the median's or the
suppression's 8 bits, the edge's magnitude and direction or x and y, or
the u32 integral. The morphology can instead take a 1- or 4-bit image
from DRAM.

The user guide documents:
- the general filter's weight map and its normalisation by the weights'
  sum;
- the median's modes (the headers' max / min order);
- the LUT (a 4-bit level counts the thresholds a pixel is over; a 1-bit
  output is "over Th0");
- the morphology's neighbourhood.

The rest is a guess:
- borders replicate the edge pixel;
- the edge taps are 5-bit two's complement, the magnitude is
  (|gx| + |gy|) >> shift, and the direction is one of 16 sectors;
- suppression compares against the two neighbours across the edge;
- IRV is a stereo-disparity filter that nothing describes. The emulation
  replaces a pixel with its window's most frequent valid 6-bit value when
  THR_S and THR_H pass.

A job runs as its START is written, with the registers it started with,
and raises frame end some 1 ms later, as a silicon job would. A second
job started in that time runs at its own START and gets its own frame
end, 1 ms after the first: no job is lost to the next one's registers.
The non-blocking sample's poll with a timeout of 0 retries a job whose
frame end has not come yet. START clears itself, since the driver never
does, and bit 31 of 0x68 reads idle.

The non-blocking sample can lose a job to a race in the vendor driver:
- `kdrv_ive_trigger_nonblock` → `trigger_internal` runs `setMode` and
  `ive_start` (state machine to RUN) under a semaphore;
- it releases the semaphore and returns;
- only then does `kdrv_ive_trigger_nonblock` call `ive_pause` (out of
  RUN).
A second channel's thread waiting on the semaphore can run in that gap.
Its `setMode` is refused ("Operation 2 illegal in RUN state"), and the
sample, which ignores the refused trigger, checks an empty buffer. On
silicon `setMode` takes microseconds and the threads rarely meet. Under
emulation on a loaded host they meet often. The test reruns the sample,
up to three tries, when it fails after such a refusal, and fails on any
other error.

With `--kmods` and samples built with `--kernel`, `test-novatek-hdal.sh`
loads the rebuilt module and checks that it binds. It then runs three
samples:
- `alg_ive_lut_sample` checks itself: the LUT's 1-bit output at every
  width from 4 to 639, all 636 of which must check out;
- `alg_ive_lut_sample_nonblocking` runs the same check on two threads
  for 20 s, and both must check jobs with no error;
- `alg_ive_irv_sample` reads a 256x200 picture the SDK does not ship
  (the builder writes one). It must write its 6400-byte result, and the
  result must not be uniform.

The IRV sample's parameters look like a random test vector from
Novatek's regression set: random 5-bit taps and a random sorted LUT.
Nothing describes IRV's result, so the run checks only the plumbing.
Its input must use the 8-bit range. The sample shifts the edge sums
right by 9 and its taps total 100, so a picture under 64 can never get
an edge over the LUT's first threshold, 12, and comes out all zeros.
One open question would change results: how the 5-bit edge taps encode
negatives. The driver writes the caller's low 5 bits with no
conversion. That makes two's complement natural (a C caller's −1
becomes code 31), and the model uses it. But the headers define an
unused −15..15 limit, which would suit sign-magnitude.
`test-novatek.py` checks each stage at register level against its own
arithmetic: the 1- and 4-bit LUT, the general filter, the median's
modes, an erosion, the integral image, IRV, completion within the start,
and reset.

## Display

The display path is the IDE (`hw/display/nvt-ide.c`) at `0xF0800000`,
SPI 48, scanned out to QEMU's graphic console. It drives LCD panels or
MIPI DSI; the chip has no TV or HDMI output. The EVB's panel is a 3.5"
HX8238D on 8-bit serial RGB, 320x240 at about 61 Hz. Each line is 960
clocks, one colour each, and the IDE's windows are 960 wide too. Out of
a serial-RGB device the console therefore shows every third column, at
320x240.

**Modules.** The OpenIPC release leaves the display modules out, but its
toolchain (`toolchain.novatek-nt9856x.tgz`, `sdk/kmod/hdal`) carries
them, built for the release kernel. The SDK's init script loads them in
this order:
1. `nvt_ide`;
2. `kdrv_videoout`;
3. `kflow_videoout`;
4. `nvt_dispdev_panel`;
5. the panel, `disp_if8b_lcd1_pw35p00`.

The generated device tree has their nodes, from the EVB's dtsi files:
- `ide@f0800000`, whose name the clock driver finds its clocks by;
- `dispobj` and `dispdev`;
- `/display`, the panel's GPIO wiring (`lcd_ctrl` 1: its registers are
  bit-banged on D_GPIO 3 / 4 / 5).

**The IDE** (`ide_reg.h`, as the closed `ide2.o` / `ide_idec.o` drive
it; the vendor U-Boot has the same driver as source):
- CTRL `0x000`: layer enables, the device type [10:7], on (bit 27) and
  load (bit 28). DMA idle (bit 2) reads 1 while the DMA is disabled or
  the engine is off.
- Most registers take effect at the next frame. The driver sets load,
  then waits with no timeout for frame end (INT `0x0FC` bit 23, enable
  bit 7, write 1 to clear). Its handler wakes the waiter only if load
  reads 0 by then. So each frame latches the registers, clears load,
  and only then raises frame end.
- The exposure warning's blink count (video 1 `0x18C`, video 2 `0x1A0`)
  loads through bit 3, `cnt_set`. The kernel driver's interrupt handler
  spins until video 1's reads 0, so a frame clears both before it raises
  frame end, and with the engine off they clear at once. Nothing blinks.
- Frames run at 60 Hz while the engine is on. With it off, the driver
  sleeps a frame instead of waiting.

Scanout composes the background (`0x0BC`, YCbCr) and then the layers:
video 1, video 2, OSD 1. Each layer's buffer is scaled into its window,
nearest neighbour, with mirroring. The formats:
- video: 9 and 10, YUV 4:2:2 and 4:2:0 with interleaved CbCr;
- OSD 1: the 8-bit palette (256 entries of Y, Cb, Cr and alpha at
  `0x200`), ARGB8888, ARGB4444 and ARGB1555.

OSD 1 blends by its alpha select: opaque, global alpha, or the pixel's.
Its colour key is honoured. Other formats log as unimplemented.

**MIPI DSI** (`hw/display/nvt-dsi.c`, `0xF0840000`, SPI 50) is for the
DSI panels. The toolchain has three:

| panel | lanes | mode | size |
|---|---|---|---|
| nt35510 | 2 | command | 480x800 |
| tb093 | 4 | video | 320x1280 |
| ut35067a0 / ili9488 | 1 | command | 320x480 |

`nvt_dsi.ko` loads before the panel's module; nothing else changes. The
driver is the vendor U-Boot's `nvt-na51055/dsi` (source), closed in the
kernel. Every wait in it is on an interrupt with no timeout: INTSTS
`0x84` with enables at `0x80`, write 1 to clear.

The panels send their set-up commands as low-power data, one byte and
one escape-done interrupt at a time. The host then goes automatic and
streams the IDE's frames until the driver closes, which waits for a
frame end. So the model does this:
- escape triggers (`EN` bits 4..7) and the clock ULPS trigger (bit 9)
  clear themselves and raise their done bits (25..28, 24);
- in manual mode, TX on (bit 0) sends `CMD0..`, clears itself and raises
  TX done (bit 0). A read gets no bytes back; no panel reads;
- in an automatic mode, TX on raises frame end (bit 1) at 60 Hz until
  TX goes off, which raises TX done.

The picture is still the IDE's, which with device 0xD (DSI) is scanned
out 1:1, at the panel's size. `-global nvt-dsi.trace=on` logs the
panel's low-power packets.

`test-novatek-hdal.sh --kmods DIR` loads the modules and checks
that the IDE, dispobj and dispdev bind and the panel driver comes up.
CI runs this, with the kmods extracted from the toolchain. With
`--samples`, `hd_video_output_only` and `hd_video_liveview` run too, and
the screendumps are checked. `--panel nt35510 | tb093 | ili9488` uses a
DSI panel instead, with `nvt_dsi` loaded before it, and expects its size.
`test-novatek.py` checks the frame
handshake and a screendump of a video and an OSD layer, and the DSI's
escape, ULPS, manual and automatic transfers.

## Ethernet

`nvt-eqos` is the 16 KiB block at `0xF02B0000`: a Synopsys DWC Ethernet QoS
(GMAC 4.x) core at 0x0000 (MAC), 0x0C00 (MTL) and 0x1000 (DMA, channel 0 at
0x1100), the Novatek glue at 0x3000 and the embedded PHY's analog block at
0x3800. The kernel driver is the Synopsys reference driver (`DWC_ETH_QOS`,
built in as `ntkimethmac`), and these are the points it depends on:

- **MDIO.** HW_FEATURE0 must advertise it (SMASEL, bit 5); without it the
  driver prints "MDIO is not present" and runs with no PHY. It then scans
  for the first address whose BMSR is neither 0 nor 0xFFFF. The model has a
  generic 100 Mb/s PHY at address 1 with the link up, and phylib binds
  genphy to it.
- **Queues.** HW_FEATURE2 reads 0: one Tx and one Rx queue, so only DMA
  channel 0 is modelled.
- **Rx state.** `DWC_ETH_QOS_yinit()` polls DMA_DEBUG_STATUS0 until RPS0
  reads 3 ("running, waiting for a packet") and re-initializes the core
  until it does.
- **ETH_ISR.** The ISR first reads ETH_ISR, glue register 0x3008, and
  returns IRQ_NONE unless its low 6 bits are set. A model that leaves it 0
  gets an interrupt storm. It reads the core's interrupt line in bit 0.
- **Descriptors.** Descriptors are four words with OWN in DES3 bit 31. Tx
  write-back keeps only FD and LD in TDES3, whose low half is error flags in
  that format. Rx write-back carries the length without the FCS, because the
  driver does not strip it.
- **Rx interrupts.** The driver sets IOC on only some Rx descriptors and
  leaves the rest to the Rx watchdog (RIWT). RI is raised for every frame
  while RIWT is set.

Whether the board is wired for RMII or the embedded PHY comes from the
pinmux (`eth` = 0x22 on the EVB: the embedded PHY), and the driver's
power-on writes to the 0x3800 block are kept as storage.
`test-novatek-boot.sh` takes a DHCP lease from `-nic user` and fetches a
1 MiB file over HTTP, checksummed.

The vendor U-Boot's driver (`eth_na51089.c`) runs on the same model
unchanged: `ping`, `dhcp` and a 1 MiB `tftp` from `-nic user,tftp=dir`,
its `crc32` matching the host's. Reaching its prompt takes a key already
waiting at "Hit any key to stop autoboot", since the SDK build has
`bootdelay` 0 and keeps its environment nowhere, so nothing can be saved.
QEMU's 16550 used to lose that key, which is what
`qemu/patches/0003-serial-fcr-rx-reset-accept-input.patch` fixes. A byte
that arrives before U-Boot sets up the UART sits in RBR and the backend
stops polling. U-Boot then resets the receive FIFO and only reads LSR, and
QEMU never asked the backend for more input: the vCPU spinning on LSR made
no main-loop events, so the line stalled until Linux read RBR.
`qemu-boot/test-novatek-uboot.sh --flash nor.bin` starts QEMU paused
with the console on a socket, queues the key, and runs the network and SD
card checks.
It needs a vendor image, so it is not in CI. `test-novatek.py` covers the
UART fix with a small echo guest instead.

## Running

```bash
cd qemu-boot && curl -sL \
  https://github.com/OpenIPC/firmware/releases/download/latest/openipc.nt98562-nor-lite.tgz \
  | tar xz && cd ..
bash qemu-boot/run-nt98562.sh               # SOC=nt98566 for the 128 MB part
FLASH=nor.bin bash qemu-boot/run-nt98562.sh # a whole flash image
SOC=nt98566 FLASH=nand.bin bash qemu-boot/run-nt98562.sh   # FW98566A.bin, NAND
bash qemu-boot/test-novatek-uboot.sh --flash nor.bin       # vendor U-Boot: net, SD
bash qemu-boot/test-novatek-nand.sh --flash nand.bin       # NAND: U-Boot, UBIFS
bash qemu-boot/test-novatek-boot.sh --soc nt98562
bash qemu-boot/build-novatek-test-kernel.sh --out testk    # see USB, PWM
bash qemu-boot/test-novatek-usb.sh --soc nt98562 --kernel testk/uImage.nt9856x-test
bash qemu-boot/test-novatek-pwm.sh --soc nt98562 --kernel testk/uImage.nt9856x-test
python3 qemu/tests/test-novatek.py
```

The release rootfs is SquashFS, and this kernel has no RAM disk driver, so
the boot matrix's `-initrd rootfs.squashfs root=/dev/ram0` does not apply.
`run-nt98562.sh` lays the release into an 8 MiB NOR image
(`qemu-boot/nor-<soc>.bin`, kept between runs) and mounts root from it.
`test-novatek-boot.sh` boots the kernel into a small initramfs (busybox and
an `/init` script) with the same NOR attached. The script checks the device
tree, the clocksource, the pinctrl, GPIO, RTC and watchdog drivers and the
MTD. It reads, erases and programs the flash, reads and writes an SD card
and a vfat on it, takes a DHCP lease and fetches a file over HTTP, then
runs `reboot -f` under `-no-reboot`. Any run script takes a card the same
way: `bash qemu-boot/run-nt98562.sh -drive if=sd,format=raw,file=sd.img`.

## Not modelled

- DDR training itself: the controller and PHY are storage whose status
  bits read as done, so the [real loader](#the-real-first-stage-loader)
  passes whatever it programs. The stand-in's NAND path reads the FDT and
  U-Boot at their nominal offsets and skips no bad blocks.
- SPI NAND other than the two Winbond parts, 4 KiB pages, bit errors and
  bad blocks, and the controller's own Reed-Solomon ECC (used only when a
  part's on-die ECC is off).
- UHS / 1.8 V signalling and tuning, eMMC HS200 and boot partitions (the
  eMMC has none unless built with `-device emmc,boot-partition-size=`),
  SDIO (non-memory) cards, and card hot-plug.
- The EQoS features the drivers leave off: checksum offload, TSO,
  timestamps, more queues.
- The FOTG200's device (gadget) side, and OTP contents other than blank
  (no trims, keys or secure boot).
- I2C's DMA (VD-synchronised) transfers, and sensors other than the two
  SmartSens IDs, with nothing behind their registers (no MIPI, ISP or
  frames).
- The SPI masters' DMA mode (the driver uses it only with
  `dma-support = <1>`; the mode never starts, so such a tree would wait
  for its interrupt forever), their flash-status and gyro polling modes,
  the clock rate and sample delay.
- PWM micro-step (motor) mode, the cycle counters (CCNT), and the clock
  generator's real PWM dividers (cycle runs are timed at a nominal 30 MHz).
- The Novatek timer's other cores (its DST routing and their status
  words are storage, and every interrupt goes to SPI 0).
- The RSA engine's CRC32 key checks, the hash engine's PIO mode, and
  OTP key sets other than blank (the key manager hands out zeros).
- The EAC's analog gains, ALC and filters (the capture is the tone or
  the host's input as is), and TX2 / TXLB output. H.26x pictures are real
  only with x264 / x265 built in, and tiled streams are intra only. The
  IPP applies no DCE / IPE corrections, IME does no 3DNR and writes none
  of its reference, motion, statistics or LCA outputs,
  and the sensor is a test pattern. The graphics engine has no quarter
  turns, palettes, colour keys, blending of two images or LUTs, and there
  is no affine engine. The SIE
  ignores the sensor's real timing (fixed 30 fps). DIS and VPE are
  not wired. MD's linked lists run as the other engines' do but are
  untested; its checksums read 0, and its background model is not the
  silicon's (below).
- AI: the CNN's tanh / sigmoid, FCD sparse mode and
  channel stripes; NUE's ROI pooling, reorg, anchors and
  other SVM kernels; NUE2's pad, HSV and rotation. NUE's and NUE2's
  rounding, NUE2's colour matrix and the element-wise main input's scale are
  guesses. The CNN's arithmetic is not: it follows the rules measured on an
  NT98566 (OpenIPC/nvtnpu-models, `HARDWARE.md`), and that repository's YuNet
  gives here, element for element, what its chip-exact simulator gives.
- Display: DSI reads (bus turnaround returns no bytes), the IDE's 1/2/4-bit
  palettes and ARGB8565 / 4565, its colour pipeline (gamma, CST), face
  boxes and lines, and `/dev/fb0`. The release kernel has no
  `CONFIG_FB`, so `nvt_fb.ko` does not load.

## NT9852x (NA51055 / NA51084)

`nt98525` and `nt98528` (`qemu-system-arm`) are the NT9852x SDK's one die,
with `nt98523` (NA51055, 128 MB, Linux 64: `cfg_IPCAM1_523_NOR_EVB`) and
`nt98529` (NA51084, 512 MB, Linux 256: `cfg_529_IPCAM1_RAMDISK_EVB`) the
other parts the SDK has boards for.
The SDK builds one kernel (`CONFIG_NVT_IVOT_PLAT_NA51055`) and picks per
chip ID at run time: `0x4821` (`CHIP_NA51055`: NT98520 / NT98523 /
NT98525, `nt98525`) or `0x5021` (`CHIP_NA51084`: NT98528 / NT98529,
`nt98528`; `NVT_CHIP_ID` in the boards' `nvt-na51055-info.dtsi`). Both
have two Cortex-A9s at 1.2 GHz around NA51089's A9 MPCore, and NA51089's
blocks at NA51089's addresses. `mach-nvt-ivot/board-dt.c` runs NA51055 and
NA51089 down one path. So the NT9856x code serves it, with these
deltas (`cfg_IPCAM1_NOR_EVB` / `cfg_528_IPCAM1_NOR_EVB`
`nvt-na51055-peri.dtsi`, `drivers/clk/novatek/na51055-clk.c`,
`plat-na51055/cg-reg.h`):

| Block | NA51055 | NA51089 | Model |
|---|---|---|---|
| CPUs | 2x A9, the second released at `0xF07F8000` | 1x A9 | `-smp 2` by default; see below |
| UART 4 / 5 / 6 | `0xF0380000` / `0xF03E0000` / `0xF03F0000`, SPI 63 / 64 / 65, 48 MHz | — | 16550, `ttyS3`..`ttyS5` |
| I2C 4 / 5 | `0xF03B0000` / `0xF03C0000`, SPI 68 / 69 | — | `nvt-i2c` |
| Hash | `0xF0700000` | `0xF0670000` | `nvt-hash` |
| AI | NUE, NUE2, CNN2 `0xF0D60000` (SPI 49), CNN1 `0xF0CB0000` | NUE, NUE2, CNN | `nvt-media` `ai`..`ai4`, both CNNs `ipp_cnn` |
| SIE | five: SIE4 `0xF0D40000` (59), SIE5 `0xF0D80000` (61) | three | `nvt-media` `sie`..`sie5` |
| ISE | second interrupt, SPI 85 | one | in the tree only |
| IFE2 | `0xF0D00000`, SPI 9 | — | `nvt-media` `ife2`: job and list ends, no filtering |
| DDR arbiter | DDR1 + DDR2 (`0xF0100000`, ARB2 `0xF0FD0000`), SPI 33 + 51 | DDR1 | DDR2's windows are storage |
| Ethernet | `reg` split around the MDIO pair at `+0x200` | one window | `nvt-eqos`, unchanged |
| CG PLL ratios | own table (PLL8 at `0x1188`) / `CG528_*` (PLL8 at `0x47E0`) | `PLLn + 0x20` | `nvt-cg` `layout` 1 / 2 |
| UVCP | — | `0xF0690000` | (not modelled on either) |

**Clocks.** Only the PLL ratio registers move. Enables, gates and resets
are NA51089's. `get_periph_clk()` takes PLL8 as the CPU clock on
`0x4821`, and as an eighth of it on everything else. The machine sets the
`nvt-cg` `layout` from the chip ID: on `0x4821` PLL8 is 800 MHz at
`0x1188`; on `0x5021` it is 100 MHz at `0x47E0`. Either way
`periph_clk`, which clocks the A9 global timer and TWD, is 100 MHz, as on
NA51089. With PLL8 reading 0, `periph_clk` is 0, and the first `udelay()`
spins in `read_current_timer()` before the console is up. That is how a
missing table shows.

**The second core.** `nvt_ca9_smp_prepare_cpus()` writes
`virt_to_phys(nvt_secondary_startup)` to every `cpu-release-addr`:
`CC_CPU2_CPU1_CMDBUF_REG1`, `0xF07F8000` at the top of the boot SRAM
(`na51055_ldr` `Memory.h`). It then sends a wake-up IPI and releases the
core from the pen through `pen_release`. The loader parks the core on
that word. Here the core starts powered off, and the first non-zero write
there starts it in SVC at the address. The rest of that page is storage.
U-Boot never touches the word, so flash boot is unaffected.

**Memory.** The EVBs have 512 MB at 0 and a second 512 MB at
`0x40000000`, which only the HDAL pool uses (`/hdal-memory/media` lists
both). `nt98525` and `nt98528` have both; `-m` sizes the first, and one
above 1 GiB leaves the second out. The generated tree's `/hdal-memory/media`
still lists the first alone. `nt98523` and `nt98529` have no second DRAM
(the NT98523 board has none, the NT98529's is not confirmed). The machines
give Linux the SDK's `0x12800000` and the HDAL the rest, and fall back to
64 MB for Linux below 512 MB (the NT98523 board: 128 MB, Linux 64).

**SD card detect.** `na51055_mmc.c` re-applies the pads' drive strengths
at every clock change. With no `cd_gpio` it takes the slot as full, and
re-initialises an empty one without end. So the NA51055 tree has the
vendor's `cd_gpio`: SDIO1 polls C_GPIO 9 (or `sd-cd-gpio=`), which the
machine drives, and SDIO2 has no pin and is scanned once. Even so, `nt98525` logs about 70
`No Valid DS value ... ELSE(51055)` lines while SDIO2 is scanned. The
driver's own NA51055 defaults (`default_pad_io_driving`, 6 mA) are not
values `na51055_pad_host.c` accepts for that pad group, so the silicon
would print them too. The SDK EVB tree's `driving` values (15 / 8 mA) are
NA51084's, and the machine leaves `driving` out so the driver picks per
chip.

**Running.** The SDK's `output/` has the kernel and initramfs:

```bash
qemu-system-arm -M nt98528 -nographic -serial mon:stdio -nic user \
    -kernel output/uImage.bin -initrd output/raw/rootfs.ramdisk.bin.raw
```

The initramfs (LZ4 cpio in a legacy RAMDisk uImage) has no
`/lib/modules`; the EVB keeps those in the rootfs1 UBIFS. To load them,
put a plain newc cpio of `BSP/root-fs/rootfs`'s `lib/modules` before the
initramfs's LZ4 payload, with `lib` and `usr` entries for the parents.
The kernel's legacy LZ4 decoder has no end marker and eats whatever
follows it. Then the init scripts load 64 modules. Ethernet
(`ntkimethmac.ko`) takes a DHCP lease and pings. The HDAL's drivers bind
all five SIEs, both arbiters and all four AI engines. `test-novatek.py`
checks the trees, the chip IDs, the PLL layouts and the release page.

**Flash boot.** The SDK's `output/packed/FW98529A.bin` is a NAND pack;
`nvtpack2flash.py` makes it a 128 MiB image, and both machines boot it
through the vendor U-Boot to the shell, with UBIFS on `rootfs1` and `app`
([NAND boot on every machine](#nand-boot-on-every-machine)):

```bash
python3 qemu-boot/nvtpack2flash.py output/packed/FW98529A.bin nand.bin
qemu-system-arm -M nt98528,flash-file=nand.bin -nographic -serial mon:stdio -nic user
```

**Not done yet.** The AI turnkey on NA51055's CNN pair (the
v1.01.002 models built for chip ID 1, NT98520, should run here); the
blocks NA51089 lacks too (ADC, VPE, RHE, DIS, IVE, SDE, the DSP).

## NT98533 (NS02501)

`nt98533` and `nt98532` (`qemu-system-arm`; the same machine, the 532 the
SDK's NOR board) are Novatek's NS02501 camera die, sold as NT98532 and
NT98533: two Cortex-A32s (ARMv8 cores that run only AArch32,
with a 32-bit ARMv7 kernel), a GIC-400, the ARMv8 generic timer, and
256 MB of DDR on the EVBs. Its peripherals are NA51089's, at NA51089's
addresses: U-Boot's `arch-nvt-ns02501_a32/IOAddress.h`, the SDK's
`cfg_53x` board trees and the datasheet agree. So the NT9856x models
serve it unchanged. QEMU has no Cortex-A32; the machine uses a Cortex-A7,
which runs the same code. The chip ID is `0x5521` (`CHIP_NS02501`).

### Memory map

Where it differs from NA51089's (`cfg_532_IPC_NOR_SQUASHFS_BD_EVB`):

| Block | Base | IRQ | Model |
|---|---|---|---|
| GIC-400 | `0xFFF01000` (dist), `0xFFF02000` (CPU) | | `arm_gic` |
| Generic timer | | PPI 13 secure, 14, 11, 10 | the A7's, 12 MHz |
| Core communicator | `0xF0090000` | 59 | storage; `+0x100` releases the second core |
| WDT | `0xF0050000` | 75 | `nvt-wdt` |
| RTC | `0xF0060000` | 76 | `nvt-rtc` |
| I2C 1 / 2 / 3 | `0xF0220000` / `0xF0350000` / `0xF0360000` | 10 / 41 / 42 | `nvt-i2c` |
| HR timers 0..7 | `0xF00C0000`, `0xF0150000`–`0xF01A0000`, `0xF01E0000` | 61..67, 72 | `nvt-hrtimer` |
| HR clocksource | `0xF01C0000` | 68 | `nvt-hrtimer` |
| ADC | `0xF01D0000` | 73 | `nvt-adc` (NS02501 layout) |
| Thermal | `0xF0260000` | | `nvt-thermal`, `/machine/thermal` |
| USB 2.0 | `0xFF600000` | 27 | `nvt-usb` (the tree's own address) |
| UART 1 / 2 / 3 | as NA51089 | 43 / 44 / 45 | 16550, all 48 MHz |

The timer, GPIO, SPI NOR / NAND controller, SDIO 1–3, Ethernet, PWM,
crypto, hash, RSA and OTP are NA51089's, at the same addresses and
interrupts. The Novatek timer's dividers run from 3 MHz, as on NA51089:
both read 1 MHz at reset. The media engines, display and audio are not
instantiated and read as zero.

**HR timers** (`nvt-hrtimer`; `nvt-timer` "nvt,nvt_hwtimer" and
`timer-novatek.c` "nvt,nvt_clk_src", `plat-ns02501_a32/hrtimer-reg.h`):
one 64-bit up-counter per block at 120 MHz / (`0x20` + 1). `0x08` CTRL
bit 0 enables, bit 1 runs free (else one shot), bit 2 starts from
INIT_TVAL (`0x24` / `0x28`) instead of 0. `0x0C` / `0x10` is the target;
`0x00` STS bit 0 flags it (write 1 to clear) and, with `0x04` bit 0, raises
the interrupt. A one-shot timer stops at the target, a free-running one
wraps to 0. The count reads at `0x104` / `0x108`. A write to `0x100`
latches it and sets STS bit 1, which the kernel's polling read waits for.
Enabling restarts the count, which `set_next_event()` (stop, write the
delta, start) needs; the external-count captures (`0x2C`–`0x7C`) are
storage. The SDK's release configs build neither driver, so only the
qtest drives them.

NA51103 has two such blocks (`0x2_F0140000`, `0x2_F0170000`, `0x30`
long), with `plat-na51103_a32/hrtimer-reg.h`'s older layout. There the
count is at `0x14` / `0x18` and there is no latch (property `count-at`).
The NVR's tree points `nvt,nvt_hwtimer` 0 and the clocksource at the
first, and `nvt,nvt_hwtimer` 1 and `ptp_nvt.c`'s PTP clock at the second.
Its kernel probes none of them.

### Boot

The flash boot is NA51089's stand-in. The SHMINFO layout and the
`nvt_memory_cfg` regions are the same (`ns02501_ldr`), and U-Boot is at
`/nvt_memory_cfg/uboot` = `0x0F940000`. The SDK's NOR layout puts the FDT
at `0x10000` and U-Boot at `0x50000`, plain.

- **Secure SVC.** Everything runs there, the kernel included: the CPUs
  have EL3, and `-kernel` enters the kernel in secure SVC as U-Boot
  does. U-Boot's `lowlevel_init` goes to monitor mode, sets `SCR.NS` and
  clears CNTVOFF, which QEMU allows only with EL2 present. So the A7
  keeps its virtualization extensions. The A32 has no EL2, and on
  silicon that write is fine.
- **GIC.** It has no security extensions here; with everything secure,
  they would change nothing the software sees.
- **The second core.** On silicon it waits in the loader until
  `CC_CPU2_CPU1_CMDBUF_REG1` (`0xF0090100`) is non-zero, then jumps there
  (`bl_lowlevel_core2_jump()`). The kernel's `cpu-release-addr` is that
  register; the kernel writes `nvt_secondary_startup` into it, then
  releases the core from its own pen. Here the core stays off until that
  write, which starts it at the address. That serves `-kernel` too.
- **CNTFRQ.** The tree's timer says 12 MHz, which the kernel uses, and
  the model's counter runs at 12 MHz. The loader writes CNTFRQ = 3 MHz
  (`CPU_TIMER_FREQ`) before it jumps to U-Boot, and U-Boot's
  `CONFIG_SYS_ARCH_TIMER` delays read CNTFRQ. On silicon one of the two
  is off by four. The direct Linux boot path (`bl_linux.c`) writes 12 MHz.
  The stand-in leaves CNTFRQ at 12 MHz.
- **BCL1 LZMA.** The loader finds its LZMA decoder at mask ROM `0xBFD0`
  here (`0x7FD0` on NA51089); the format is the same (see Flash boot).

`qemu-boot/build-ns02501-sdk.sh --sdk … --toolchain …` builds the SDK's
U-Boot (`nvt-ns02501_a32_nor_defconfig`), kernel
(`ns02501_ipc_a32_evb_defconfig_nor_release`, with its modules) and the
board tree, and lays them out as a 16 MiB NOR. The NT9856x SDK's
`arm-ca9-linux-gnueabihf-8.4` builds all three; the kernel's version
header needs bash. The SDK ships a `ModelConfig.mk` only for a NAND
board, so the script writes a NOR one. Then:

```bash
SOC=nt98533 FLASH=ns02501/nor.bin bash qemu-boot/run-nt98562.sh
bash qemu-boot/test-nt98533.sh --dir ns02501 --rootfs qemu-boot/rootfs.squashfs.nt98562
```

What runs:

- **Flash boot.** U-Boot 2021.10 comes up and takes its device tree from
  the SHMINFO. It reports 256 MiB, probes the W25Q128, then `nvt_boot`
  loads the uImage from the kernel partition and starts it. Linux 5.10.168
  brings up both cores and the generic timer at 12 MHz, and mounts a
  squashfs root from NOR.
- **`-kernel zImage -dtb nvt-evb.dtb`.** The kernel finds the pinctrl,
  GPIO, I2C and the SPI NOR, which reads, erases and programs correctly.
  The SDK's `nvt-mmc.ko` reads and writes an SD card, and `ntkimethmac.ko`
  takes a DHCP lease and fetches a file over HTTP. Timer 0 counts at
  1 MHz.

`test-nt98533.sh` checks all of it (27 checks, about 30 s).

`--nand` builds the SDK's NAND board instead (`cfg_533_IPC_NAND_RAMDISK_QD_EVB`,
`nvt-ns02501_a32_nand_defconfig`, `ns02501_ipc_a32_evb_defconfig_release`
with `CONFIG_RD_LZ4`) as a 128 MiB `nand.bin`. `--initrd` takes a
RAMDisk uImage for the `rootfs` partition; the NT9852x SDK's
`output/raw/rootfs.ramdisk.bin.raw` is an ARMv7 userland that runs on
this kernel too:

```bash
bash qemu-boot/build-ns02501-sdk.sh --nand --sdk … --toolchain … \
    --out ns02501-nand --initrd …/output/raw/rootfs.ramdisk.bin.raw
qemu-system-arm -M nt98533,flash-file=ns02501-nand/nand.bin -nographic \
    -serial mon:stdio
```

U-Boot loads the kernel and ramdisk from NAND, and Linux finds the
W25N01GV with the board's 10 partitions.
`test-novatek.py` covers the map and the flash boot in CI.

The SDK kernel reads NOR through `mtdblock` 512 bytes at a time. Each
read is three controller operations, each with its interrupt and DMA
cache maintenance across both cores. That is slow under TCG: about
1.5 MB/s, about 4x better with `-smp 1`. A squashfs root therefore boots
slowly. The OpenIPC nt98562 root used above is a 4.19 userland: it
reaches its init scripts, but its modules do not match this kernel.

Not modelled on NT98533: the media, display and audio engines (the
SDK's HDAL is not set up) and the DSP. RTC and watchdog drivers are not
in the SDK kernel config, so they are untested here.

## NT98323 (NA51068)

`nt98323` (`qemu-system-arm`, `hw/arm/novatek-na51068.c`) is Novatek's
NA51068 DVR/NVR die, sold as NT98321 and NT98323. It is not a relative
of the camera dies: two Cortex-A9s at 1.4 GHz around an A9 MPCore at
`0xF9C00000`, and Faraday-derived peripherals. The kernel maps three
windows statically (`plat-na51068/hardware.h`): `0xFA000000` (10 MiB),
`0xFC000000` and `0xFE000000` (13 MiB). The source is the NT9832x SDK
v1.02.024: kernel 4.9.118 (`na51068_evb_defconfig_nor_release`), the
board trees `cfg_98321_*` / `cfg_98323_*`, and the register-map PDF.

### Memory map

| Block | Base | IRQ (SPI) | Model |
|---|---|---|---|
| A9 MPCore (SCU, GIC, global timer, TWD) | `0xF9C00000` | | `a9mpcore_priv`, 2 cores |
| PL310 | `0xF9C20000` | 97 | `l2x0` |
| CG (clock generator) | `0xFE000000` (128 KiB) | | `nvt-cg` layout 3 |
| TOP (pinmux, chip ID) | `0xFE030000` | | `nvt-top` |
| Second core's release word | `0xFE0B9000` | | storage; the first write starts core 1 |
| UART 0..3 | `0xFE200000` / `0xFE220000` / `0xFE240000` / `0xFE260000` | 29 / 30 / 56 / 67 | 16550, reg-shift 2, 48 MHz |
| FTTMR010 | `0xFE8C0000` | 35 | `nvt-fttmr010`, 12 MHz |
| WDT | `0xFE8A0000` | | `nvt-wdt` (the keyed NA51089 block) |
| OTP | `0xFECE0000` | | `nvt-otp` (NA51089's protocol) |
| SPI020 NOR / NAND | `0xFA900000` | 32 | `nvt-flash` with `spi020=on` |
| SATA 0 / 1 (AHCI) | `0xF9E00000` / `0xF9F00000`, PHY `0xFDC00000` / `0xFDD00000` | 15 / 16 | `sysbus-ahci`, PHY storage |
| Ethernet MAC 0 / 1 | `0xFCC00000` / `0xFCD00000` | 59 / 60 | `nvt-eqos` |
| FTGPIO010 0..3 (pins 0 / 32 / 64 / 96) | `0xFE400000` / `0xFE420000` / `0xFE440000` / `0xFE640000` | 31 / 54 / 55 / 87 | `nvt-ftgpio010`, `/machine/gpio0..3` |
| FTIIC010 0..5 | `0xFE300000` + `0x20000` n | 21 / 36 / 63 / 66 / 86 / 19 | `nvt-ftiic010`; a 24C02 at `0x50` on bus 0 (`eeprom-buses`) |
| FTDMAC030 | `0xFCA00000` | 14 | `nvt-ftdmac030`, 8 channels |
| SDHCI (SD 3.0) | `0xFA600000`, vendor registers from `+0x100` | 64 | `generic-sdhci`, vendor storage; `-drive if=sd` |
| USB 2.0 host 0 / 1 | `0xF9100000` / `0xF9200000`, PHY `0xFCF00000` / `0xFD000000` | 61 / 62 | `nvt-usb` (FOTG200), PHY storage |
| RTC | `0xFE880000` | 95 | `nvt-rtc` |
| Crypto / hash / RSA | `0xFEC60000` / `0xFEC80000` / `0xFECA0000` | 44 / 45 / 46 | `nvt-crypto`, `nvt-hash` (`iv-reversed`), `nvt-rsa` |
| PWM (3 channels) | `0xFE6C0000` | 43 | `nvt-na51068-pwm`, `/machine/pwm` |
| IR receiver | `0xFE540000` | 65 | `nvt-na51068-ir`, `/machine/ir` |
| Thermal | `0xFE2C0000` | | `nvt-thermal`, `/machine/thermal` |
| Video capture (VCAP316) | `0xF9D00000` | 5 | `nvt-vcap316`, `na51068=on`, `/machine/vcap` |
| PAD, AHBC, DDR arbiters | `0xFE040000`, `0xFE840000`, `0xFC400000` / `0xFD600000` | | storage |
| H.26x encoder's codec | `0xFC603000` (the tree's `h26xenc@fc600000` + `0x3000`) | 7 | `nvt-media` `venc` |
| JPEG codec (FTMCP100) | `0xFAC00000`, 1 MiB | 26 | `nvt-media` `jpg68` |
| H.264 / H.265 decoder | `0xFCB00000`, 16 KiB | 27 | `nvt-h26xdec`, `na51068=on`, `hevc-16x2=on`, `/machine/h26xdec` |
| Audio SSP0 / SSP1 / SSP2 / SSP6 (FTSSP010, I2S/TDM) | `0xFA300000` / `0xFA320000` / `0xFE500000` / `0xFE4C0000` | | `nvt-ftssp010`, `/machine/ssp0..6`; `audio-out=<prefix>` writes `<prefix>-ssp<n>.raw` |
| FTDMAC020 0 / 1 (audio record) | `0xFA100000` / `0xFA200000` | | `nvt-ftdmac020`, `/machine/dma200`, `dma201` |
| HDMI monitor's EDID | I2C 3 (`0xFE360000`), `0x50` | | `nvt-hdmi-ddc` (see "HDMI hotplug and EDID") |
| VPE321 (scaler) | `0xFE2A0000` | 4 | `nvt-engine` `work=vpe321`, `/machine/vpe321` |
| OSG | `0xFD100000` | 23 | `nvt-engine` `work=osg` (NA51103's engine), `/machine/osg` |
| DEI321 (deinterlacer) | `0xFD800000` | 18 | `nvt-engine` (list format 0, `work=dei`), `/machine/dei321` |
| TSE (TS demuxer) | `0xFE6E0000` | 13 | `nvt-tse`, `/machine/tse` |

The capture block is NA51103's VCAP316 model (see the NT98332 section)
in NA51068's per-channel layout, which `vcap316_common.ko` 0.2.12 and
OpenIPC's `drivers/na51068` `open_vcap316_common` use: channels `0x280`
apart; 16 mask windows (`+0x28`..`+0xA7`) move the source crop, scaler,
MD region, target crop, DMA, MD DMA and border blocks up by `0x40`
(`+0xA8`, `+0xC8`, `+0x178`, `+0x1D0`, `+0x1F0`, `+0x230`, `+0x240`);
LL_CUR / LL_NEXT are at `+0x260` / `+0x268`; the window and its LLI SRAM
end at `0x18000`; the capability reads 16 mask windows. Frames are the
model's test-pattern camera through each path's pipeline, motion
detection its block statistics (see
[Capture and deinterlace pixel work](#capture-and-deinterlace-pixel-work-nt98331-and-nt98323)).
`qemu/tests/test-nvt-vcap316.py` runs its link-list and MD checks on
`nt98323` and `nt98321` too.

The decoder is NA51103's `nvt-h26xdec` (see the NT98331 section);
`na51068=on` models what `h26xdec.ko` 0x00102b00 relies on: the H.264
job's interrupt follows the core's flags (`0x103C` & `0x1038`) rather
than `0x184C`; H.265 interrupts through the BIN stage's `0x28DC`; the
H.265 bitstream block covers the access unit from its start in 512 KiB
pieces, bounded by `0x20EC`; the reduced copies are `0x1894` bits 1/2
(H.264) and `0x29D0` bits 16/17 (H.265) with explicit UV and line
offset. H.265 goes out as the hardware's 16x2 tiles.

The audio path is what `nvt_audio.ko` drives: an FTSSP010 frames at
its rate while enabled; with channel expand (CR3 bit 15) each TDM slot
is a channel with its own FIFO, data register and DMA request (SSP1
records the boards' 16 slots this way). Record channel k hears a sine
at `tone-hz` x (k + 1); playback samples go to the `tx-file` (s16le).
The two FTDMAC020s record one channel per TDM channel through looping
descriptor chains; the FTDMAC030 plays, a unit at a time while the
request is up. The request wiring is `nvt_audio.ko`'s route tables:
FTDMAC020 #0 requests 0..7 SSP0 RX 0..7, 8..15 SSP1 RX 8..15; #1
requests 0..7 SSP0 RX 8..15, 8..15 SSP1 RX 0..7; FTDMAC030 requests 2
SSP0 TX, 3 SSP1 TX, 4 SSP2 TX, 5 SSP2 RX 0, 6 SSP6 TX.


The 2D engines: GM2D (`0xFAA00000`, SPI 22, `nvt-gm2d`, `/machine/gm2d`)
runs libgm2d's command lists -- fills, lines, pixels, blits with
rotation, scaling and format conversion -- and writes the SSCA's
registers from them; the SSCA (`0xFD500000`, SPI 28, `nvt-engine`
work=ssca uv-follows=on, `/machine/ssca`) scales (the open driver's
`docs/gm2d.md`). A draw's colour (`0x2C`) is RGBA8888, R in [31:24], A
in [7:0], as the SDK's libgm2d writes it (its lists, recorded through
`/proc/gm2d/dm_buf_flag`: HDAL ARGB8888 `0x80123456` as `0x12345680`,
an ARGB1555 pixel `0x1F00` as `0x38C00000`); the model read it as ARGB
before, so the SDK library's solid rectangles and lines came out in the
wrong colours.

The DEI321 runs dei321_drv's link lists (`0x180`, CTRL bit 31; STATUS
`0x1C` bits 0 and 2 set at the end, written back to clear, the line high
while they are) and deinterlaces each job's two fields into its
destination (4:2:2 or 4:2:0 raster) -- weave, motion-adaptive or bob --
with TMNR against the read reference when programmed (the open drivers'
`docs/dei321.md`; see
[Capture and deinterlace pixel work](#capture-and-deinterlace-pixel-work-nt98331-and-nt98323)). `-global nvt-engine.trace=on` logs every list command.

The TSE ("TS MUXER/TS DEMUXER/HWCOPY Engine Integration", only its
demuxer on this chip: `nvt_tse.ko`, OpenIPC's `open_nvt_tse`) is
`nvt-tse`, its registers from the SDK's `tse_reg.h` and what it does from
the vendor's `tse.o` (`tse_demux_start`, `tsde_isr`, `tse_demux_end`):

- `OP_CTRL` (`0x00`) START takes the input block (`0x40` / `0x50`, word
  aligned) and each enabled filter's output block (`0x180` / `0x200` +
  4 n); bit 1 says the input block is the list's last. 188-byte packets
  may be split anywhere between input blocks.
- A packet's PID picks the enabled filters with that PID (`0x100` + 4 n:
  [12:0] PID, bit 16 enable); each gets the payload after the adaptation
  field appended to its output, `OUT_TOTAL` (`0x280` + 4 n) counting.
- The end of an input block that is not the last raises "input end"
  (`INTSTS0` bit 1) and the engine waits for `OP_CTRL` INPUT_RELOAD (bit
  4) with the next block in `0x40` / `0x50`. An output with no room for the
  next byte raises "full" (`INTSTS1` bit n) and waits for `OUTRELOAD`
  (`0x14`) bit n, the next block in its registers; `OUT_TOTAL` starts
  again from 0. So a block is filled to its limit, which is what the
  vendor ISR's arithmetic expects. The end of the last block raises
  "complete" (`INTSTS0` bit 0).
- A bad sync byte (`0x18` [7:0]), the transport error bit,
  adaptation_field_control 0 or an adaptation field longer than the packet
  drop the packet and set the filter's bit in `INTSTS4` / `3` / `5` / `6`
  (`0xB8` / `0xB4` / `0xBC` / `0xD0`, the vendor ISR's SYNC / TEI / ADAP /
  ADAP-LEN). A continuity counter out of sequence sets `INTSTS2`
  (`0xB0`, CONT) and the payload is kept; the first packet's counter is
  checked against `FILTER` [27:24] when bit 17 says so, and [31:28] keeps
  the last one. Enables `0x80` / `0x84` / `0xA0..0xAC` / `0xC0`.

The adaptation flag (`0x18` [15:8], "the adaptation flag checking
value") is stored only: what the engine compares it with is not known.
`test-novatek.py` drives it as the drivers do, and `open_nvt_tse`'s
`w demux` in the guest checks its output byte for byte.

What is left reads as zero and shows under `-d unimp`: the media blocks
(the DSP and CNN). A boot of the SDK kernel with
every driver below enabled
logs no unimplemented access outside them.

The chip ID (TOP `0xF0` [31:16]) is in none of the SDK's sources, and no
NA51068 code compares it. The machine leaves it 0 until someone reads it
off a part.

### The encoders

The H.26x encoder (vendor `h26xenc.ko` 0.2.76) is NA51103's engine
generation behind a wrapper: `h26x_initWrap` writes the wrapper at the
tree's base (`0x000` 0x1000, `0x014` 0x1F, `0x020` 0x1000) and the codec
registers sit `0x3000` in. Its link lists are NA51103's command format with
other parts of the register image (`0x020` 146 words, `0x400` 81, `0x550`
32, `0x600` 252, `0x9F0` 57, `0x1000` 138, then an 87-word report dump),
which nvt-media's `venc` walks as it does NA51103's: the window maps only
the codec, the wrapper stays unimplemented.

The JPEG codec is a Faraday FTMCP100 in sequencer mode (vendor
`kdrv_jpg.ko` 1.00.022, register names from the SDK's `jpeg_reg.h`):
SRAM at `0x10000` (the local DMA's command chain at `0x500`, quantisation
at `0x7C00` / `0x7D00`, Huffman at `0x8000`..), the codec at `0x20000`,
its DMA at `0x20400`. The driver writes the JPEG header through the VLC
("put bits": `0x2004C` the bits, a write of the count to `0x20050`), then
starts the sequencer (`0x200A0` bit 1); the engine appends the scan, and
`0x200AC` says how many bytes. nvt-media's `jpg68` keeps the put bits and
codes the picture from the local DMA's Y / CbCr addresses (`0x10500` /
`0x10510`), the Y row offset (`0x20434`), the MCU counts and rotation
(`0x200A4`), the restart interval (`0x200A8`) and the quantisation the
driver loaded (column by column, row by row when rotating), with the
standard Huffman tables -- which are all the vendor loads. With
`0x200A4` bit 29 (MB scan; the vendor's encode always sets it, ORing
`0x38000000`) the source is YUV420 MB: 4:2:0 with the luma in tiles of
16x16 bytes and the chroma pairs (Cr first: `yuv420-nv21`, see "YUV 4:2:0
chroma order") in tiles of 16x8, raster order, a row of tiles
16 / 8 times the row offset -- what NA51068's kflow_videoenc takes for
JPEG (format `0x12`) and the VPE321 writes for it. Frame done is
`0x20098` bit 25 (bit 27 when the buffer at `0x20078` / size `0x20430`
is too small), enabled by `0x20094` bit 9 / 11.

Decode (MCCTL `0x2001C` without its encode bit 24) takes the JPEG at
`0x20078`, past the header bytes the driver skipped through the VLC (one
length-8 write each), and decodes 4:2:0 in 16x16 MCUs (`0x20008` 6,
MCUTIR `0x2002C` 0xDD000900: Y on tables 0, Cb / Cr on tables 1) with the
quantisation at `0x17C00` / `0x17D00` (plain Q, column by column) and the
Huffman tables the driver stored as FTMCP100 multi-level lookup tables:
AC at `0x18000` / `0x18800` (1024 entries), DC at `0x19000` / `0x19100`
(128), root bits - 1 in VLDLUTR `0x20068` ([2:0] DC0, [6:4] AC0, [10:8]
DC1, [14:12] AC1). An entry is 16 bits, two a word with the even one in
[31:16]: bit 15 pointer, bit 14 valid, [13:11] n - 1, [9:0] the symbol
(a leaf taking n more bits of the code) or the subtable's first entry (a
pointer to an n-bit subtable). The model walks those tables back into
code lengths, checks the code is the canonical one, and decodes the scan
with the shared `jpeg-dec.c`; the picture goes out NV12 (Cb first, as
the vendor's decode reports it) to the local DMA's addresses (`0x10500` Y,
`0x10510` CbCr), a row the picture's width.
Frame done (bit 25), or a VLD error (bit 29) for tables or data that do
not decode. The vendor's kdrv_jpg.ko, run on the machine, decodes through
it to the same pixels as open_kdrv_jpg.
[opennovatek](https://github.com/OpenIPC/opennovatek)'s `open_h26xenc` and
`open_kdrv_jpg` (NA51068) run their selftests and the encode path end to
end (usr_proc, em, kflow_videoenc) on both machines. The pictures are
NA51089's model's (`nvt-h26x.c`): real with x264 / x265 built in, which
the selftests' logged streams show when decoded (`venc_psnr.py`, run by
opennovatek's `qemu-boot.sh`).

### VPE321, the scaler

vpe321_drv.ko (and the open open_vpe321_drv) program it with a link list
in NA51103's VPE command format: `0x8F000000 | offset` writes, a "next"
(`1 << 29`) between the jobs of a list, `0` at the end. The list's
address goes to 0x300, GLOCTL (0x000) bit 31 fires it; 0x400 bit 2
(list done) and bit 0 are set at the end and SPI 4 raised (0x404 = 4,
written back to clear). `-global nvt-engine.trace=on` logs every
command. Each job is also scaled (`work=vpe321`, nvt-engine.c's header
has the register layout, from the vendor module's register-definition
tables): every enabled output (0x500 + 0x80 r, r >= 2 at 0xC00), column
by column (0x800 + 0x20 k; the output's at 0x600 + 0x100 r), nearest
neighbour, packed 4:2:2 (Cb Y0 Cr Y1) and 4:2:0 semi-planar (the chroma
pairs after Y, NV21: see "YUV 4:2:0 chroma order") sources and outputs, the window around the result in the background palette entry,
the hole left alone. Before the scale each column's part of the source
goes through rotation and flips, range conversion, edge smoothing, MRNR,
TMNR, sharpening and the privacy masks: see
[VPE pixel work](#vpe-pixel-work-nt98332-and-nt98323). SCE (the
compressed format the NVRs' live views and main streams take from the
capture, in buffers HDAL sizes at 3/4 of the plain picture) is kept in the
`nvt-sce.h` stand-in on both chips: each line resampled (nearest) into
`ALIGN32(w) * 3 / 4` bytes at HDAL's SCE line offset, the CbCr lines after
the luma ones. `nvt-vcap316` writes its 4:2:0 SCE outputs so, both VPEs
read an SCE source (NA51103's format 3, VPE321's `0x008` [8]) and a TMNR
reference with `0x008` [6] so and write SCE outputs / copies (and a TMNR
reference with `0x008` [7]) so, the OSG draws on an SCE target through
it, and the H.26x encoders read SCE sources so (`FUNC_CFG` bits 2 / 3).
`qemu/tests/nvt-live-frame.py` checks a screendump of such a live view
(the AHB80N04R-MH-V3's: a 1280x1024 SCE frame on the 1600x1200 desktop)
against the capture's pattern pixel by pixel, band by band, so a frame
torn between pictures or line pitches fails (`--self-test` builds torn
ones).
Macroblock scan (`+0x04` [9:8 + 2 d] = 1 for a copy; source formats 1 and
5) is read and written in its layout: YUV420 MB (the
JPEG encoder's source; Y in 16x16 tiles, CbCr in 16x8) and YUV422 MB
(packed pairs in 16x16-pixel tiles, the model's reading). Source format 6
(H.265) is the decoder's 16x2 tiles, as `nvt-h26xdec` writes them on
this machine. Motion detection and bitmap masks: see
[VPE pixel work](#vpe-pixel-work-nt98332-and-nt98323). Not modelled: the
H.264 decoder's source format 7 (MCP100), tiles values 2 / 3; the
multi-column phase (`sca_hstep_oft`) is ignored, so column seams can be
a pixel off.

### YUV420 MB (16x16 tiles)

HDAL's `HD_VIDEO_PXLFMT_YUV420_MB` (em / vpd buffer type `0x12`,
`KDRV_BUFTYPE_YUV420_MB`, kflow_vpe's `DES_TYPE_YUV420_MB`) is 4:2:0
semi-planar stored in macroblock tiles. For a buffer W pixels wide (the line offset,
a multiple of 16) and H high (a multiple of 16; `FORMAT_SIZE_YUV420_MB`
= W x H x 3 / 2):

- Luma, from the buffer's start: 16x16 tiles of 256 bytes, each its 16
  rows of 16 bytes in order; the tiles in raster order, a row of tiles
  W x 16 bytes. Pixel (x, y) is at
  `(y / 16) * W * 16 + (x / 16) * 256 + (y % 16) * 16 + x % 16`.
- Chroma, from W x H on: the chroma pairs interleaved in the chip's order
  (NV21 on NA51068: Cr at even, Cb at odd bytes; see "YUV 4:2:0 chroma
  order"), a chroma line for two luma lines, in 16x8 tiles of 128
  bytes -- 8 chroma lines of 16 bytes, the chroma pairs of a 16x16 luma
  tile --
  in raster order, a row of tiles W x 8 bytes. Chroma line c (luma lines
  2c and 2c + 1), byte x (x even: the pair's first sample for pixels x,
  x + 1, Cr with `yuv420-nv21` on NA51068, Cb with NV12) is at
  `W * H + (c / 8) * W * 8 + (x / 16) * 128 + (c % 8) * 16 + x % 16`.

So a 16x16 macroblock is two contiguous blocks: 256 bytes of luma, 128 of
chroma pairs. Who uses it here: NA51068's VPE321 reads a source so (source
format 5) and writes an output copy so when the copy's `+0x04` [9:8 + 2 d]
is 1 (`nvt-engine`, `pic_off()` in `nvt-vpe-pix.c.inc`); NA51068's JPEG
encoder reads its source so when FRAMEINFO1 (`0x200A4`) bit 29 is set --
which the vendor always sets -- with Y / CbCr at `0x10500` / `0x10510`
and W in `0x20434` (`nvt-media` `jpg68_source`); the kflow_videoenc of
NA51068 takes only this format for JPEG. `test-novatek.py`'s `mb_tile()`
/ `mb_untile()` convert from / to raster 4:2:0. 4:2:2 MB (VPE321 source format 1)
is the model's reading, packed pairs in 16x16-pixel tiles; the H.265
decoder's 16x2 tiles (buffer type `0x13`) are described with the
decoder.

### Clocks and timers

`get_periph_clk()` (`na51068-clk.c`) takes the CPU from the APLL when
`CPU_CKCTRL` (`0x100`) bit 31 is set, at eight times PLL16. Otherwise it
falls back to 80 MHz, which would make `periph_clk` 10 MHz. QEMU's A9 timers run
at 100 MHz, so the CG resets with bit 31 set and PLL16 at 100 MHz
(`0x10AAAA`): the CPU at 800 MHz and `periph_clk` at 100 MHz, as on
NA51089. The PLL ratio bytes sit at `PLLn RATE0 + 0x20 / 0x24 / 0x28`
(`nvt-im-clk-bk.c`), with RATE0 from `0x10400`. The other PLLs reset to
`na51068-clk.c`'s defaults. U-Boot's `clock.c` sets PLL16 to the tree's
`cpu freq` before booting Linux: 1400 MHz on the EVB boards, ratio
`0x1D2AAA`. The kernel would then take `periph_clk` as 175 MHz, and every
delay and jiffy would run 1.75 times slow, so writes to PLL16 are dropped.

The FTTMR010 has three down counters at `0x10` apart, with CR / INTR_STATE
/ INTR_MASK at `0x30` / `0x34` / `0x38`, three bits per timer. The kernel
(`drivers/clocksource/fttmr010.c`) runs timer 1 as a free-running
clocksource (`~COUNTER`) and timer 0 as a one-shot clockevent. It writes
COUNTER with the delta, LOAD 0, and takes the overflow interrupt.
`plat-na51068/nvt_jiffies.c` reads the clocksource too. A one-shot stops
at 0 rather than reloading 0 at every tick. Counting up and the match
interrupts are not modelled; no NA51068 driver uses them. The
clocksource the kernel picks is still the A9 global timer.

### Flash: the SPI020

The controller is Faraday's FTSPI020 (`drivers/mtd/nvt_flash_spi/
nvt_flash_spi020*`). It takes four command words: the address at `0x00`,
the address length, dummy cycles and instruction length at `0x04`, the
data count at `0x08`, and at `0x0C` the instruction, I/O mode, chip
select, write and status-read bits. A write to `0x0C` starts the command. Data goes through
`0x100` a word at a time, gated by `0x18` (bit 0 TX empty, bit 1 RX
ready). A status read lands in `0x28`, and completion is `0x24` bit 0
(interrupt enable `0x20` bit 1). The flash behind it is `nvt-flash`'s
NOR / NAND engine, so the same images, `flash-file=`, JEDEC defaults and
write-back apply. Dummy cycles become bytes: 8 a byte on one line, 4 in
dual I/O, 2 in quad I/O. The SDK compiles out the driver's DMA (through
the FTDMAC030) and FIFO-checksum paths (`NAND_USE_DMA`,
`NAND_CMP_CHKSUM`), so neither is modelled. The vendor driver reads the
default 8 MiB part as a W25Q64 (`EF 40 17`). It creates the board's
partitions, reads byte-exactly, and its writes reach the image file.

### Ethernet

The two MACs (`"nvt,synopsys_eth"`, `drivers/net/ethernet/novatek/na51068`,
built in) are NA51089's DWC Ethernet QoS core: the same register map
(`DWC_ETH_QOS_yregacc.h`), the glue at `+0x3000` with `ETH_ISR` at
`+0x3008`, and the embedded PHY's analog block at `+0x3800`. So
`nvt-eqos` serves both. `nvt_eth_env_probe()` reads the ETH pinmux
(`0x1201` on the EVB): MAC 0 runs RGMII to an external PHY, MAC 1 the
embedded PHY, whose power-on sequence is plain register writes. Either
way the PHY is `nvt-eqos`'s MII PHY at address 1, each MAC on its own MDIO
bus. With the core's HFR0 reporting MDIO, the driver no longer says "MDIO
is not present". `-nic` fills MAC 0 (`eth0`) first, then MAC 1 (`eth1`).
Both take a DHCP lease and pass ping and HTTP.

The driver gives every MAC the same address, a constant
`00:55:7B:B5:7D:F7` (`DWC_ETH_QOS.c` `dev_addr[]`). There is no tree or
command-line override, so on two interfaces in one network, set one by
hand (`ifconfig eth1 hw ether …`). A link takes a few seconds after
`ifconfig up`, before which DHCP gets no answer.

### SMP, SATA, OTP

The second core starts as on NA51055: `nvt_ca9_smp_prepare_cpus()`
writes its entry to `cpu-release-addr` (`0xFE0B9000`). The first non-zero
write there powers the core on at that address. The SATA hosts are the
`NVT_SATA100` driver's, as on NA51103, with the same fix: the driver's
later `GHC = 0` would clear AE | IE on QEMU's AHCI, so GHC keeps them.
Disks attach with `-drive if=ide,index=0/1`. `efuse_open()` (in the
shipped `otp_protected.o_shipped`) polls `0xFECE0030` until the array is
up. It is NA51089's protocol, so `nvt-otp` serves it.

### Flash boot

With `flash-file` and no `-kernel` the machine boots the flash as the
SDK's loader would, through the stand-in shared with NA51089 (see
[Flash boot](#flash-boot)). It reads the tree at `0x10000`
and unpacks the BCL1 / LZ U-Boot from `partition_uboot`. It then fills the
SHMINFO block at `/nvt_memory_cfg/shmem` (`LD_NVT`, SPI NOR) and starts U-Boot
at `/nvt_memory_cfg/uboot`, `0x1E000000`. NA51068's trees name the
flash nodes `nvt,nvt_spi020_nor` / `nvt,nvt_spi020_nand`, which the
stand-in accepts beside NA51089's names. The mask ROM and the closed
loader (DDR training) are not run.

The SDK's U-Boot 2016.07 (`nvt-na51068_evb_nor_defconfig`) then runs as
on the board:
- it probes the 32 MiB W25Q256 on the SPI020 in 1-bit mode;
- it reads the kernel uImage and the RAMDisk from `partition_kernel` /
  `partition_rootfs`, builds `mtdparts`, and boots Linux with both CPUs;
- `saveenv` writes the `uenv` partition (`0xC0000`), and the variables
  are there after `reset`.

Linux's MTD partitions read back what the host wrote, and its writes go
back into the image.

The SDK ships no `ModelConfig.mk`, which U-Boot's board `config.mk`
needs for its addresses. `build-na51068-sdk.sh` writes one from the
board's `nvt-na51068-mem-tbl.dtsi`. U-Boot (560 KiB) does not fit the
448 KiB `uboot` partition plain, so the script packs it as the SDK's
build does, with `build/nvt-tools/bfc c lz`.

U-Boot's own timer assumes a 960 MHz CPU (`CONFIG_SYS_TIMER_CLK` 120),
so its delays run 20% short against the 100 MHz global timer. Autoboot's
countdown is the one place it shows. The SD slot is absent (`MMC Device 0
not found`), and the boot carries on.

### GPIO, I2C, DMA

The **FTGPIO010** banks (`gpio-ftgpio010.c`) are Faraday's:
- `DATAOUT`, `DATAIN`, `PINDIR`, and `DATASET` / `DATACLEAR`;
- interrupts per line: edge or level (`INTRTRIGGER`), both edges
  (`INTRBOTH`), polarity (`INTRRISENEG`), and `ENABLE` / `MASK` /
  `CLEAR`.

`MASKEDSTATE` drives the bank's interrupt. An edge latches until cleared,
and a level follows the pin. The pins are qdev GPIOs on
`/machine/gpio0..3`: inputs read high until driven, and outputs follow
`DATAOUT`. TOP's `gpio_config` (`pinctrl-nvt-plat.c`) programs the same
bank 0 window.

The **FTIIC010s** (`i2c-ftiic010.c`) move a byte per `TB_EN`, and the driver
sleeps on the interrupt:
- a byte with `START` is an address, and an absent slave raises `BERR`,
  which the driver takes as a NACK;
- later bytes go to or come from that slave, and `NAK` on a read byte
  sends the NACK;
- `STOP` ends the transfer, and a repeated `START` turns it around.

The EVB's buses are empty, so a 24C02 (QEMU's `at24c-eeprom`) sits at
`0x50` on bus 0. `echo 24c02 0x50 > /sys/bus/i2c/devices/i2c-0/new_device`
binds the kernel's at24 to it. `eeprom-buses=` is the mask of buses that
have one (default `0x1`); bit 2 puts an AT24C08 on bus 2, where Xiongmai's
`at24c.ko` looks -- for experiments: the boards fit none (see "Xiongmai's
board chips" below).

### The NBD80N32RA-KL-V3's App on OpenIPC's kernel and the open modules

The board boots from a copy of its dump through its own loader and U-Boot
(`flash-file=`, no `-kernel`), with only the romfs (flash `0x50000`, 4 MiB)
rebuilt: the stock root file system with `boot/uImage` OpenIPC's 5.10
kernel (zImage in an uncompressed-kernel uImage at `0x8000`, which U-Boot's
`loadromfs` / `squashfsload` / `nvt_boot` boot as they do the vendor's) and
opennovatek's `open_*.ko` loaded in the order and with the parameters of
`/usr/etc/loadpublic` and `Load_NT98332`. Everything else (loader, U-Boot,
HWID, usr, custom, logo) is the dump's.

- **Memory.** XmServices_Mgr saves `osmem=0x11800000` on its first boot
  (then reboots once); U-Boot makes `memory` 0x11800000 and
  `hdal-memory/media` 0x11800000 + 0x2E800000. Both are 2 MiB aligned, so
  the 5.10 kernel takes them as they are (unlike the AHB80N04R-MH-V3's
  0x7300000). Seed the environment (flash `0x40000`) with
  `qemu-boot/uboot-env.py --offset 0x40000 --uboot-at 0x10000 copy.bin
  xmuart=0 osmem=0x11800000 ethaddr=00:0b:3f:00:00:01`.
- **`/proc/xm/xminfo`.** The stock rcS mounts usr, custom, logo and mtd by
  its `xmboot_sys` / `romfs_index`; Xiongmai's kernel builds it from the
  `/chosen` `xm_bootargs` U-Boot writes. OpenIPC's has none, so the romfs
  loads opennovatek's `open_XmInfo.ko` first.
- **The network.** The App's address is a static 192.168.1.10 (and DHCP
  once it has asked "DHCP take effect now?", which defaults to yes): user
  networking on 192.168.1.0/24 with `dhcpstart=192.168.1.10`. Use
  `restrict=on`: unrestricted, the App reaches Xiongmai's cloud
  (`*.secu100.net`, `3.68.5.131:6501`) within minutes, with the board's
  serial number. NetIP (TCP 34567) is reachable through a `hostfwd`.
- **A camera.** `qemu-boot/fake-ipcam.py` on the host, relayed to
  192.168.1.20:554 by a `guestfwd` (`cmd:` form, one `--relay` per
  connection), as for the NBD80N36RA-KL above. The channel is set over
  NetIP as a CMS does it: `NetWork.RemoteDeviceV3[ch]` with `Enable`,
  `ConnType` `SINGLE`, `SingleConnId` `0x00000001` (1-based: the App
  connects `Decoder[SingleConnId - 1]`, and 0 is never connected, without
  a word in the log) and one decoder `{"Protocol": "RTSP", "IPAddress":
  "192.168.1.20", "Port": 554, "MainRtspUrl": "rtsp://192.168.1.20:554/main",
  "SubRtspUrl": "rtsp://192.168.1.20:554/sub", ...}`: for RTSP the App
  takes the URLs as they are and refuses ones without `rtsp://` ("the rtsp
  format is error"). The protocol names are `TCP` (NetIP), `ONVIF`,
  `RTSP`, `TCP-ipv6`, ...; an unknown one reads back as `N1`.
- **What is on screen.** The App decodes a channel only while its window is
  on the current split page (`startDecoder chl[n] [s=.., e=..], error!`
  otherwise), and the first-boot wizard, which runs again on every boot
  until it is finished, changes the split (25, 16, 6 windows) and its page,
  which `SplitMode` keeps across boots. Channel 0 is on every split's first
  page. The output is HDMI 1280×1024 (the App's otype 13).
- With the open modules the camera's picture shows in its window, the
  decoder (`nvt-h26xdec`, H.264 from fake-ipcam) and LCD310 running at the
  camera's 10 fps, with no reboot in 20 minutes; the stock modules on the
  same flash show the same.

### Xiongmai's board chips

What the four Xiongmai boards on this die carry, from the driver lines in
their firmware (`usr/lib/modules.tar.lzma`: `insmod extdrv/at24c.ko`,
`rtc_BM.ko`, `fvideo.ko`; `es8310.ko` in place of `fvideo.ko`, commented
out, on the NVR) and the buses the vendor's per-chip builds use
(opennovatek `include/xm/xm68_plan.h`):

| | NT98321: AHB80N04R-MH, AHB88N04R-LM | NT98323: AHB80N16T-LM-V2 | NT98323: NBD80N32RA-KL |
|---|---|---|---|
| DDR | 256 MiB (the `nt98321` default), 128 MiB (`-m 128M`) | 512 MiB (the `nt98323` default) | same |
| EEPROM | none (`at24c.ko` probes I2C 2, 0x50 and fails) | same | same |
| BM8563 RTC (`pcf8563`) | I2C 0, 0x51 | I2C 1, 0x51 | I2C 1, 0x51 |
| AHD decoders (`nvp6158`, NVP6158C) | I2C 1, one at 0x30 (4-channel DVRs) | I2C 0, 0x30..0x33 | none |
| ES8310 codec (`es8310`) | none | none | GPIO 20 / 21, 0x10 |

The DDR sizes are the boards' loaders' (AHB80N04R-MH:
"321_DRAM1_800_2048Gb", one 2 Gbit DDR3 die) and their trees'
`/nvt_memory_cfg/dram`; the stock U-Boot says "DRAM: 256 MiB". A U-Boot
built for the SDK's 512 MiB NT98321 board needs `-m 512M`, and does not
fit the AHB80N04R-MH itself. The RAM is the machine's (`-m`), not the
`board=` option's: `nt98321` defaults to the AHB80N04R-MH's 256 MiB (it
was 512 MiB, the SDK board's, before), and the AHB88N04R-LM takes
`-m 128M`. A machine whose RAM is not its board's says so at start-up
("board=ahb88n04r-lm has 128 MiB of DDR, the machine 256 MiB").

The decoder addresses are those the vendor `fvideo` builds reserve; the
boards' Sofia probes NVP6158 / 6168 and TP28xx parts. The AHB80N16T-LM-V2
and NBD80N32RA-KL trees are identical, so the board is a machine option:

| Option | Values | Default |
|---|---|---|
| `board=` | nt98321: `ahb80n04r-mh`, `ahb88n04r-lm`; nt98323: `ahb80n16t-lm-v2`, `nbd80n32ra-kl`; `none` | the first |
| `ext-rtc=` | `bm8563`, `rsm4337` (`rsm4337.c`, a DS1337 at 0x68: control, status, alarms), `none` | `bm8563` |
| `es8310=` | `on`, `off` | on for `nbd80n32ra-kl` |
| `ahd=` | `nvp6158c`, `nvp6158`, `nvp6168c`, `nvp6168` (one per address), `tp2830` (one, 0x44), `none` | `nvp6158c` on the AHB boards |
| `ahd-cameras=` | the decoders' inputs with a camera, bit 4 * chip + input | 1: chip 0's input 0, VCAP channel 0 |
| `ahd-xcap=` | which decoder port feeds each XCAP pad (below) | 0: the board's |
| `eeprom-buses=` bit 2 | an AT24C08 on I2C 2 (experiments) | off |
| `eeprom-file=` | a 1 KiB image for that AT24C08 | a synthetic licence block |

**No EEPROM.** The firmware loads `at24c.ko` (NA51103: `XmE2prom.ko`) on
every board, but the boards fit no EEPROM: the driver finds no chip and
does not load, and Sofia's `libXMcrypto` takes the hardware information
from the crypto HWID in the SPI NOR flash. With an EEPROM present the
NA51068 Sofia took the CPU for a HI3520DV400 with 240 video inputs; with
none it falls back to the flash HWID and works. So the EEPROM is off by
default and only there for experiments with the drivers.

#### AHD capture (AHB boards)

The decoders feed the capture block: `nvt-vcap316`'s `ahd`, `ahd1` ..
`ahd3` links are chips 0..3, and VCAP channel 4 *v* + *n* is what the
decoder port wired to the pad VI *v* selects sends in time slot *n* (in
the 2-channel TDM modes, `VI_CTRL` [2:0] 2 `2CH_DUALEDGE` or 3 `2CH_MUX`,
the VI's channels are 0 and 2: time slots 0 and 1). An NVP6158 port in
4-mux (its nibble of bank 1 `0xC8` / `0xC9` = 8) sends slot 0 from the
low nibble of `0xC0 + 2 * port`, slot 1 from the low nibble of `0xC1 + 2
* port`, slots 2 / 3 from their high nibbles: the order the
AHB80N16T-LM-V2's and the AHB88N04R-LM's Sofia assume in their channel
tables. Otherwise (2-mux, the AHB80N04R-MH) slots 0 / 1 are the low and
high nibble of `0xC0 + 2 * port`. A
camera's picture is the model's pattern with Cb `0x40 + (4 * chip +
input) * 8 + path * 2`; a slot without a camera, a VI on a BT.1120 pair or
on a pad without a decoder captures black (Y 0x10, Cb / Cr 0x80). How the
pieces are set:

- **Decoder ports.** The AHB80N16T-LM-V2's Sofia (its flash HWID: CPU
  type NVT98323, 16 VI channels; libfvideo `NVP6158_OUTMODE` 15, "1080N or
  720P MUX=4") programs all four NVP6158Cs alike: every port 4-mux with
  its four inputs (bank 1 `0xC0 + 2 * port` = `0x98`, `0xBA`, the 1080N
  codes 8 + input: slots 0..3 = inputs 0, 2, 1, 3; its channel table
  takes input 2 from VCAP channel 1), `0xC8` / `0xC9` `0x08` / `0x88`, clocks
  `0xCC + port` = `0x57`, and `0xCA` = `0x22` after each: only port 1
  (VPORT B) drives its pins. So chip *k*'s port 1 is taken to feed XCAP
  *k* (`ahd-xcap`: a byte a pad, `chip << 4 | port`, `0xFF` none;
  NT98323 AHB `0x31211101`). The AHB80N04R-MH's stock Sofia (run under
  qemu from its flash: HWID NVT98321, 4 VI channels,
  `NVP6158_OUTMODE` 11, 1080p 2-mux) uses its one NVP6158C: ports 1 and 2 enabled (`0xCA` = `0x66`), each 2-mux
  (`0xC8` / `0xC9` = `0x22`; `0xC2` / `0xC3` = `0x10`: port 1 inputs 0,
  1; `0xC4` / `0xC5` = `0x32`: port 2 inputs 2, 3), VI 0 and VI 1 in
  2CH_DUALEDGE (`VI_CTRL` `0x80042`) on their own pads (TOP `0xC0` = 0),
  channels 0 / 2 and 4 / 6 at 1080p, `0x647C` = `0xE3E3`; a camera on
  input 2 is its app channel 0, on input 0 app channel 2, and its HDAL
  capture paths run channels 4, 6, 0, 2. So port 1 is on XCAP 0 and
  port 2 on XCAP 1: the MH's `0xFFFF0201`. The board fits that one
  decoder (a 4-channel DVR): nothing answers at 0x31, and Sofia's probe
  finds 4 channels. The AHB88N04R-LM is a 4-channel DVR with one NVP6158C too: its Sofia (on an
  image with a HWID for the board, below) sets up port 1 in 4-mux, as the
  AHB80N16T-LM-V2's on each chip: `0xFFFFFF01`. The model follows the slot
  registers and the VI's TDM mode as written, so a driver that maps
  other inputs to a slot moves the camera.
- **Input mux.** Which pad a VI takes is TOP `0xC0` (`TOP_VCAP_MUX`, a
  nibble a VI; the kernel's `pinmux_config_vcapint`, which the capture
  driver sets from `HOST_INIT`'s `vi_src`): 0 the VI's own XCAP *v*, 1
  XCAP 0 for VI 2 and XCAP 1 for VI 3, 2..4 the BT.1120 pairs. The VCAP
  register `0x647C`'s port-1 clock / data bits and `VI_CTRL`'s TDM mode
  say which port and slot a channel takes (see "Capture and deinterlace
  pixel work"); `0x6478` and the clock delay / invert / data swap bits
  are pad timing, no effect on the picture.
- **Cameras.** `ahd-cameras` sets each chip's `cameras` (its no-video
  mask `0xA8` and format codes, which libfvideo polls); the format is
  `-global nvp6158.format=` (0x31 AHD 1080p25).

`board=nbd80n32ra-kl` or `ahd=none` leaves the links out: every channel is
then its own pattern, as before. Note that `board=` defaults to the AHB
boards, so an NVR run on `nt98323` wants `board=nbd80n32ra-kl`.

The stock Sofia reads its hardware ID (CPU type, channel counts) from
`/dev/at24c16` first: with the experimental AT24C08 (`eeprom-buses=` bit
2) and its synthetic block it takes the CPU for a HI3520DV400 with 240 VI
channels and programs the decoders for that. With no EEPROM (the default)
it falls back to the HWID in the flash dump (0x9FC00) and drives them as
above. These boards carry no EEPROM (their owner confirmed it).

**AHB88N04R-LM.** Its 8 MiB flash has no `fdt` partition: the loader
partition holds the loader, then the board's tree packed as BCL1 LZ
(algorithm 9) at flash `0xE7B4`, which the loader unpacks to
`/nvt_memory_cfg/fdt` (`FW98321A`, 128 MiB of DDR, Linux `0x5000000`).
Its Sofia reads the HWID 1 KiB below the env, at flash `0x2FC00` (the
16 MiB boards' `0x9FC00` sits there too). The HWID in the owner's dump
belongs to another device: it decodes cleanly, but as master chip 31
(an XM8536E), production model `0x11A`, 10 video and no audio channels,
and the board's Sofia refuses it ("System CPU type[16] or [18] is not
maching saved CPU type[31]") and sets up no analog channel. The
emulated image that runs it uses an edited HWID, made from the pristine
dump in the run harness: master chip 16 (NT98321), production model
`0x10B`, 4 video and 4 audio channels, every other field as decoded,
re-encoded in the same block format at `0x2FC00`. The model is the one
this firmware's Sofia carries its own HVR channel defaults for, and its
libfvideo lists with the NT9832x AHB DVRs; its model-to-board table
names `0xEF` .. `0xF2` and `0x106` as other boards (AHB80N04R-MH,
AHB80N08R-LME / -GS, AHB80N04R-GS, AHB80N08R-LM). Neither HWID is in
this repository. The LM's Sofia then drives its one NVP6158C (0x30) in
4-mux on port 1 (XCAP 0), and its vcap316 build (0.2.11) is older than
the other boards' (0.2.12): its HDAL fills ioctl structures of version
`0x202`.

With the AHB80N16T-LM-V2's stock Sofia (HDAL of Nov 2021) on the open
modules (OpenIPC/opennovatek `na51068-ahd-fixes`) the decoders' camera
reaches the LCD's video plane: capture channel 0 (path 0, SCE) -> VPE321
-> the 16-way split on LCD channel 0.

The ES8310's I2C is bit-banged: QEMU's bitbang I2C bridge (`gpio_i2c`) on
FTGPIO010 bank 0 lines 20 / 21, whose `pull-up` property makes them open
drain (released, an input pin's output line is high; the drivers drive a
line low as an output 0 and release it as an input). `es8310` is the
register file of `hw/audio/rk-es8311.c` without the ES8311's ID
registers. When asked for, `at24c08` (`hw/misc/at24c-blocks.c`) is one chip on four
addresses whose sequential read runs across its 256-byte blocks (QEMU's
`at24c-eeprom` is one address). Its default contents are a synthetic
block in the layout Xiongmai's `libXMcrypto` checks
(`CryptoDecryptFlashData`): `d2 d4` (the vendor driver's probe
signature); four 64-byte blocks at 24, 312, 600 and 888, each followed by
8 check bytes (the first 8 of its MD5, or its CRC-32, over the block with
one byte less one) and, 128 bytes on, a copy as `~(b ^ 0x5A)`; bytes
28..33 swapped with 889, 891, .. 899; and the CRC-32 of bytes 0..1019 at
1020. It passes those checks and unpacks to 128 bytes of placeholder text
(the first 32 of each block): no real board's hardware ID, MAC or licence,
so Sofia's licence logic still finds nothing it knows. Filler is a fixed
pseudo-random stream. Writes are not saved; `eeprom-file=` loads a 1 KiB
image instead.

The **FTDMAC030** (`ftdmac030.c`) runs a channel to the end of its chain
when `CTRL` bit 16 is set. Each block is the channel registers, or a
24-byte descriptor at `LLP` (SRC, DST, LLP, CTRL, CYC, STRIDE). `CYC`
counts source-width units. The driver masks TC on every block but the
last, so a chain raises one TC. `CFG` bit 30 writes `WO_VALUE` instead of
reading (memset), and 2D mode uses `CYC` x lines with the strides. There
are no peripheral handshakes: a slave transfer is done as memory to
memory. The kernel's `dmatest` passes on all eight channels.

### SD, USB, RTC

The **SD host** (`sdhci-nvt_ivot_sdc.c`) is a standard SDHCI. QEMU's
`generic-sdhci` serves it as SD 3.0 with SDMA / ADMA2 at 3.3 V; the
vendor registers from `+0x100` (pulse latch, delays, tuning) are storage.
A card is `-drive if=sd,file=…`. Linux finds `mmcblk0` and uses ADMA;
U-Boot's `mmc` reads it too.

The **USB 2.0 hosts** (`ehci-na51068.c`, `CONFIG_USB_NVTIVOT_HCD`) are
NA51089's FOTG200, so they are `nvt-usb`, the EHCI over its glue. Their
UTMI PHYs sit in separate windows (the tree's `phy_reg`), as storage.
`-device usb-storage,drive=…` lands on the second host, where Linux
(`sda`) and U-Boot's `usb start` both find it.

The **RTC** (`rtc-na51068.c`) is NA51055's driver almost line for line, so
`nvt-rtc` serves it. The clock starts at the host's time, and the "RTC
ready timeout" is gone. Reboot does not go through the RTC here:
`plat-na51068/reset.c` keys the watchdog and asks it for a manual reset,
which `nvt-wdt` does.

### Security engines

The crypto, hash and RSA drivers (`na51068_{crypto,hash,rsa}.c`) are
NA51055's except for their clock names. One thing differs from NA51089:
when a message is fed in more than one chunk, the driver writes the saved
digest into the hash IV registers with each word byte-reversed.
NA51089's driver does so only when the chip ID is NA51055's. `nvt-hash`
therefore has an `iv-reversed` property, which `nt98323`, `nt98525`
and `nt98528` set. Without it, any message longer than the driver's
384-byte buffer hashes wrong, and testmgr's 1023-byte SHA-1 / SHA-256
vectors fail, along with the HMACs whose long keys are hashed through
them. With it, all 22 `na51068-*` algorithms report `selftest: passed`.

### PWM, IR, thermal

The **PWM** (`pwm-na51068.c`) has three channels at 12 MHz:
- `CNTB` is the period in ticks and `CMPB` its low part;
- `CTRL` bit 1 loads them, and `START_CTRL` runs the channel;
- `CNTO` counts down through the period.

There is no pin: `qom-get /machine/pwm period-ns<n>` / `duty-ns<n>` read
a running channel's waveform.

The **IR receiver** (`drivers/media/rc/novatek_ir`) is a decoder that
hands over whole frames:
- `STS` has RD, REP and TOUT, with the bit count in `[8:3]`, enabled by
  `INT`;
- the frame is in `DATA_LO` / `DATA_HI`;
- the decoder clears its enable after each frame, and the driver turns it
  back on.

`qom-set /machine/ir frame 0x…` delivers a frame (`repeat` a repeat
code) once the driver has a protocol (`echo nec >
/sys/class/rc/rc0/protocols`).

The **thermal sensor** (`nvtivot_thermal.c`) reads `0x08`, which the
kernel turns into (reading − trim) × 1.319 + 30 degrees. The trim comes
from the blank efuse, so the tree's 231 applies. The model returns the
reading for its `temperature` property, 45 °C by default.

### Running

```bash
bash qemu-boot/build-na51068-sdk.sh --sdk …/na51068_linux_sdk \
    --toolchain …/arm-ca9-linux-gnueabihf-8.4 --out na51068 \
    --initrd …/rootfs.ramdisk.bin.raw
# U-Boot from the 32 MiB NOR (the image is written to)
qemu-system-arm -M nt98323,flash-file=na51068/nor.bin -nographic \
    -serial mon:stdio -nic user
# or the kernel directly
qemu-system-arm -M nt98323 -nographic -serial mon:stdio \
    -kernel na51068/zImage -dtb na51068/nt98323.dtb -initrd <initramfs> \
    -append "console=ttyS0,115200 rdinit=/linuxrc"
# the NT98321 NAND EVB, U-Boot and the kernel from SPI NAND
bash qemu-boot/build-na51068-sdk.sh … --out na51068-nand --nand \
    --initrd …/rootfs.ramdisk.bin.raw
qemu-system-arm -M nt98323,flash-file=na51068-nand/nand.bin -nographic \
    -serial mon:stdio
```

`--test-drivers` turns on the drivers the SDK leaves off: the watchdog,
PWM, IR, the security engines with their self-tests, EHCI built in,
`dmatest`, `i2c-dev` and at24. Add `-drive if=sd,file=sd.img` and
`-drive if=none,id=u,file=usb.img -device usb-storage,drive=u` for the
SD card and a USB stick. With `-kernel`, the tree's bootargs are empty,
so `-append` gives the console.

**NAND.** The NAND board (`cfg_98321_DDR3_4GX1_NAND_EVB`) boots the same
way, through the stand-in reading the tree from block 2. Its
U-Boot (`nvt-na51068_evb_nand_defconfig`) drives the SPI020 in NAND mode,
4-bit, against the W25N01GV that a 128 MiB image gives. `saveenv`
writes `uenv` in NAND, and the variable survives `reset`. The kernel's
`spi020_nand` finds the part, its MTD partitions read back what the host
wrote, and UBI attaches the empty `rootfs1` / `app`.

The SDK's root filesystem is only a skeleton (it is assembled by the
build). The NT9852x SDK's `output/raw/rootfs.ramdisk.bin.raw` (ARMv7
glibc, LZ4, a legacy RAMDisk uImage) boots to a shell either way, as the
kernel has `CONFIG_RD_LZ4`. The tree's memory table gives Linux 192 MB of
the 512 MB. In U-Boot the boot command is `nvt_boot`; there is no `boot`.
That userland formats the `app` partition (`0x1200000`) at its first boot.

`test-novatek.py` (`test_nt98323`) checks:
- the flash-boot stand-in on a synthetic NOR (U-Boot, tree, SHMINFO, the
  branch at 0);
- the CG, including the dropped PLL16 write;
- TOP;
- the FTTMR010's rate and interrupt;
- the SPI020's ID / read / status / completion;
- the release page;
- both MACs' MDIO and PHY.

`test_nt98323_periph` checks the rest at register level:
- GPIO: output, input, edge and level interrupts;
- I2C: an EEPROM write and read back, and a NACK;
- DMA: a linked memcpy with one TC, a memset, and a bus error;
- the SDHCI and its card;
- both EHCIs and the stick;
- the RTC;
- PWM over QMP;
- an IR frame over QMP;
- the thermal reading;
- a two-chunk SHA-1 with the IV reversed;
- the storage glue.

Run with `--test-drivers` and an SD card and a stick, the SDK kernel
checks the same from Linux:
- it reads and writes the card and the stick;
- `hwclock` reads the RTC;
- the at24 round-trips through the FTIIC010;
- GPIO works through sysfs;
- the PWM's `period` / `duty_cycle` reach the model;
- an injected IR frame raises its interrupt;
- `dmatest` passes;
- the crypto self-tests pass;
- `reboot` restarts it through the watchdog.

### Display (the boot logo's path)

What the SDK U-Boot's `bootlogo hdmi` and OpenIPC's `bootlogo` program:

- LCD310 (the SDK's "lcd300", `0xFDA00000`, SPI 10): NA51103's
  `nvt-lcd300` model with `vtc=on`. The picture is the timing generator's:
  black while `0x800` bit 0 is clear, at the active size of `0x808` /
  `0x810` [15:0]; plane formats as both chips' vendor flcd300 codes
  them: RGB565 (0), ARGB1555 (1), RGB888 in 32 bits (2), ARGB8888 (3),
  1/2/4/8 bits a pixel through the palette (4..7; the palette RAM is 256
  RGB565 entries two a word from `0xF000`, reset to white, yellow, cyan,
  green, magenta, red, blue, black), YUV422 (8), YUV 4:2:0 (9, Cr first:
  see "YUV 4:2:0 chroma order"); the colour
  key (`0x150` + 8n) makes a channel's pixels of one colour transparent.
  `-display` / `screendump` show it.
- The HDMI transmitter (`0xFD900000`, SPI 8): `nvt-hdmi` with
  `hotplug=on`, a monitor plugged in (status bits 12-14 set; it can be
  pulled out and swapped at run time, see "HDMI hotplug and EDID"), the
  PHY's registers storage. `trace=on` logs each write under `-d unimp`, as
  `nvt-cg.trace=on` and `nvt-lcd300.trace=on` do; with them the SDK's
  boot logo's HDMI PHY writes were recorded for OpenIPC's own HDMI start
  (OpenIPC/u-boot `openipc-novatek`, `drivers/video/novatek/nvt_hdmi.c`).
- LCD210 (`0xFDB00000`, SPI 12) and the TVE100 / DAC block
  (`0xFAD00000`, SPI 33): `nvt-lcd210` / `nvt-tve100`, the CVBS path
  (see "CVBS: LCD210 and TVE100" below); its picture is the second
  console.

### The NBD80N32RA-KL's Sofia (an NVR with an IP camera)

Xiongmai's NBD80N32RA-KL is a 32-channel NVR on NT98323 (512 MiB, the
AHB80N16T-LM-V2's tree, 16 MiB SPI NOR). Its stock Sofia (Feb 2022) runs
on OpenIPC's open NA51068 modules (opennovatek `drivers/na51068`, with
OpenIPC's 4.9.118 kernel built with `INITIAL_JIFFIES` 0), booted the
board's way: `-M nt98323,board=nbd80n32ra-kl,flash-file=` a scratch copy
of the dump, `-m 512M`, the dump's loader and U-Boot. Only the U-Boot
environment (flash `0xA0000`) is changed:

- `xmuart=0` (the console);
- `bootargs` with the root on SD partition 3 (the stock root and `/usr`,
  squashfs) and `init=` the harness's init;
- `bootcmd`: the stock logo (`run loadlogo`), then `sf read` of the `fdt`
  partition and `bootm` of the kernel uImage that a `-device loader` put
  at `0x10000000`. U-Boot sets `mem=` from `osmem` and moves
  `/hdal-memory` in the tree.

There is no `xmauto`, as on the board: U-Boot's default `XmAuto=1` starts
the watchdog (`nvt-wdt`, "NovaWdt_Start nSecs :88") and the services
start the application. The init does what the stock `rcS` does: it mounts
the flash's `web`, `custom` and `logo` squashfs and the jffs2 `mtd`
partition at `/mnt/mtd`, loads the modules in `vg_boot.sh`'s order with
its parameters, starts `WdtMonitor`, `routedaemon`, `dogtest`,
`timecheck` and `netinit`, and runs `dvrHelper /lib/modules
/usr/sbin/SofiaRun.sh 127.0.0.1 9578 1`. `dvrHelper` takes `xmauto` from
the flash environment: `xmauto=0` there keeps it from starting the
application ("do not auto to start app"). Its read of `/proc/xm/xminfo`
fails on the vendor 4.9 kernel too ("Get xmauto Fialed, xmauto = 1,
res:-1"), so this kernel needs no `xminfo`. The dump's `mtd` partition is
all zeros, so the first boot erases it and mounts an empty jffs2, as the
stock `rcS` does.

The HWID is the board's own, at the stock place: one block at flash
`0x9FC00`, 1 KiB below the environment. It decodes cleanly to CPU type
18 (NT98323), production model `0x117` (the NBD80N32RA-KL in Sofia's
model table), 32 video channels and 1 audio channel. On its first boot
Sofia writes `osmem=0x12000000` into the environment and reboots through
the watchdog. It needs the watchdog for that: without `/dev/watchdog`
("wdt_fd < 0") it does not reboot. From the second boot on, Linux has
288 MiB. The GUI is on the LCD310 at 1280x1024: a 6x6 split for the 32
channels, with the stock "no storage device" notice, since no disk is
fitted.

**The IP camera.** `qemu-boot/fake-ipcam.py` stands in for it. The
server runs on the host:

    fake-ipcam.py --http 5680 --rtsp 5654 --advertise 192.168.1.20

The guest reaches it through a `guestfwd` on a restricted user network.
The stock application calls Xiongmai's cloud with the board's serial, so
the network must give it no way out:

    -nic user,net=192.168.1.0/24,host=192.168.1.1,dns=192.168.1.3,restrict=on,\
    guestfwd=tcp:192.168.1.20:554-cmd:python3 qemu-boot/fake-ipcam.py --relay 5654,\
    hostfwd=tcp:127.0.0.1:34640-192.168.1.10:34567

Sofia keeps its default address, 192.168.1.10. A CMS gives it the camera
over NetIP (TCP 34567): `NetWork.RemoteDeviceV3[0]` enabled with one
decoder, protocol RTSP, `MainRtspUrl` / `SubRtspUrl` full `rtsp://`
URLs, `ConnType` SINGLE and `SingleConnId` 1 (the decoders count from 1).
Sofia saves this in the jffs2 settings, so later cold boots show the
camera. The split view decodes the 640x360 H.264 sub stream into 720x576
backgrounds through the H.26x decoder (`nvt-h26xdec`, `na51068=on`) and
the VPE into channel 0's tile.

**GPIO reads.** Sofia reads its GPIO inputs through `/dev/gpio_ctrl`.
The vendor's 4.9 kernel takes `0xC004DC00` (request), `0x4004DF00`
(output), `0xC004DE00` (read), `0xC004DD00` (request, then input when the
value is 0, else output) and `0x4004DB00` (input). OpenIPC's 4.9 kernel
has the Novatek SDK's `drivers/gpio/gpioioctl.c`, where that `0xDD`
command is `_IOW` (`0x4004DD00`) and `0xDB` does not exist. So every
`gpio_readbit` of Sofia's fails with `EINVAL` ("misc/gpio.c(234)
[gpio_readbit_83XX]", about 50 a second on the console). The live view
does not need these reads, but the stock firmware on its own kernel shows
none of these errors: the kernel's driver needs the vendor's numbers.

### Not modelled on NT98323

- The media engines: the DSP and CNN; LCD310's scaler filters and
  blending (planes are scaled by nearest pixel, placed and stacked in
  mixer order, alpha is on/off); its colour blocks are approximated, its
  contrast enhancement and sharpness not applied (see "Display").
- Peripheral DMA handshakes other than the flash controller's (other
  FTDMAC030 slave transfers run as memory to memory), I2C slave mode and SMBus timeouts, GPIO debounce, IR raw
  timing (frames arrive decoded), and the PWM's pattern and repeat modes
  (storage).

## NT98332 (NA51103)

`nt98332` (`qemu-system-aarch64`) is Novatek's NA51103 NVR die, which the
kernel names NT98331 / NT98332 / NT98631 / NT98632: two Cortex-A53s running
an aarch64 kernel, a GIC-400, the ARMv8 generic timer at 12 MHz, and 1 GB of
DDR. Novatek's blocks sit above 4 GiB, from `0x2_F0000000`; most keep
NA51089's register layout at new offsets, the same offsets as NA51090's
(OpenIPC `u-boot-nt9856x`, `arch-nvt-na51090_a64/IOAddress.h`). The
NT9832x SDK is NA51068, a different die, and does not describe it. The
NT9856x v1.01.007 U-Boot does (`arch-nvt-na51103_a64`). Its chip ID,
`CHIP_NA51103` = `0x8B20`, is TOP's version word here. Its
`IOAddress.h` agrees with the dump's tree on these blocks: TOP, CG, PAD,
GPIO, WDT, the timer, the flash controller, the UARTs, Ethernet, USB,
RTC, OTP, the GIC and the LCD300 (`IDE`). It also lists blocks the NVR's
tree does not use, which are not modelled:

- SDIO 1 / 2 at `0x2_F0190000` / `0x2_F01A0000` (U-Boot's EVB tree has
  `mmc@2,f0190000`);
- a second Ethernet at `0x2_F0450000`;
- the system counter at `0x2_FFE50000` / `0x2_FFE60000`.

Much of the header is a template copy of NA51089's. Its media and display
lines contradict the dump's tree (HDMI at `0x820000`, the DAI at
`0x630000` on top of the OTP, CSI on the first UART), and the tree wins.

It was brought up on a Xiongmai NBD80N36RA-KL NVR (FW98332A loader,
U-Boot 2019.04, kernel 4.19.148, HDAL 3.03), from a 16 MiB SPI NOR dump.
The map is that firmware's own device tree; the machine builds none.

### Memory map

| Block | Base | IRQ | Model |
|---|---|---|---|
| DDR | `0x0` | | RAM, 1 GB |
| TOP / CG / PAD / GPIO | `0x2_F0010000` / `…20000` / `…30000` / `…40000` | 24 | `nvt-top`, `nvt-cg`, storage, `nvt-gpio` (`layout` 1) |
| WDT | `0x2_F0060000` | 57 | `nvt-wdt` |
| Novatek timer | `0x2_F0100000` | 0 | `nvt-timer` |
| PWM | `0x2_F0120000` | 26 | `nvt-pwm` |
| HR timer 0 + clocksource / HR timer 1 + PTP | `0x2_F0140000` / `…170000` | 83 / 84 | `nvt-hrtimer`, `count-at` `0x14` |
| I2C 1..4 | `0x2_F01C0000` / `…1D0000` / `…1E0000` / `…1F0000` | 41 / 42 / 60 / 50 | `nvt-i2c`, empty buses |
| Crypto / hash / RSA | `0x2_F0640000` / `…650000` / `…660000` | 79 / 46 / 48 | `nvt-crypto`, `nvt-hash`, `nvt-rsa` |
| Thermal | `0x2_F0890000` | | `nvt-thermal`: trim 231 (`default_trim`), step 1319 |
| OSG | `0x2_F0300000` | 10 | `nvt-engine` `work=osg`: lists and single jobs, masks, graphics and mosaics drawn |
| JPEG codec | `0x2_F0320000` | 17 | `nvt-media` `jpg`, NA51089's |
| Hardware copy | `0x2_F0330000` | 70 | `nvt-hwcopy` |
| Video capture (VCAP316) | `0x2_F0700000` | 4 | `nvt-vcap316`: sync tick, LLI engine, crop / mask / scaler / MD on a test-pattern camera |
| H.26x encoder | `0x2_F0500000` | 7 | `nvt-media` `venc` (NA51090: and `…A00000`, 8) |
| DEI (deinterlacer) | `0x2_F0610000` | 6 | `nvt-engine` `work=dei`: deinterlace, TMNR (NA51090's `…620000`, 21: lists complete) |
| SSCA / AGE (2D) | `0x2_F0310000` / `…3A0000` | 74 / 16 | `nvt-engine`: SSCA scales (`work=ssca`); AGE copies, converts, rotates, fills, blends (`work=age`) |
| IR remote | `0x2_F0130000` | 25 | `nvt-ir`; `qom-set /machine/ir frame=…` |
| SPI NOR controller | `0x2_F0180000` | 29 | `nvt-flash` |
| UART 0..3 | `0x2_F0280000` / `…290000` / `…2A0000` / `…2B0000` | 43 / 44 / 45 / 38 | 16550, reg-shift 2, 48 MHz |
| VPE (scaler) | `0x2_F0410000` | 3 | `nvt-engine` `scaler`: fill and scale, per column |
| Ethernet (DWC EQoS) | `0x2_F0440000` | 12 | `nvt-eqos` |
| USB 2.0 host ×2 | `0x2_F0480000` / `…490000` (PHY `…4E0000` / `…4F0000`) | 27 / 78 | `nvt-usb`, PHY storage |
| RTC | `0x2_F0620000` | 56 | `nvt-rtc` |
| OTP | `0x2_F0630000` | | `nvt-otp` |
| SATA (AHCI) ×2 | `0x2_F0680000` / `…690000` (glue `…6C0000` / `…6D0000`, PHY `…6E0000` / `…6F0000`) | 13 / 14 | `sysbus-ahci`, storage |
| LCD300 | `0x2_F0800000` | 18 | `nvt-lcd300` |
| LCD210 (CVBS, VGA) | `0x2_F0820000` | 20 | `nvt-lcd210` |
| TVE100 (TV encoder, DACs) | `0x2_F0840000` | 51 | `nvt-tve100` |
| HDMI TX | `0x2_F0880000` | 52 | `nvt-hdmi` |
| DAI (audio) ×5 | `0x2_F0850000`, `…860000`, `…220000`, `…230000`, `…870000` | 15, 34..37 | `nvt-dai` |
| GIC-400 | `0x2_FFF01000` (dist), `0x2_FFF02000` (CPU) | | `arm_gic`, security extensions |

The rest of `0x2_F0000000`–`0x2_FFFFFFFF` reads zero, logged under
`-d unimp`.

### Boot

The flash has the loader (`FW98332A.BIN`, with the DDR training and BL31)
at 0, the device tree at `0x10000` behind an 8-byte `XMFDT32G` tag, LZMA,
and U-Boot LZMA-packed as the whole of `partition_boot` (`0x20000`, Xiongmai's
name for the SDK's `partition_uboot`). With `flash-file` and no `-kernel`
the mask ROM runs that loader, which goes through BL31 into U-Boot at EL2
([the real first-stage loader](#nt98332-na51103-through-bl31)). With `loader=off` or
`-smp 2` the machine does the loader's part instead: it unpacks both with
`hw/arm/nvt-lzma.c` (a plain decoder after the public-domain LzmaSpec; QEMU
links no LZMA library), fills the `LD_NVT` SHMINFO as on NA51089, and starts
U-Boot at its link address `0x1E000000` from an AArch64 stub at 0. U-Boot
runs at EL1; QEMU answers PSCI over SMC in place of BL31. U-Boot then does
everything the board does: reads its environment, fills `xm_bootargs`,
reads `boot/uImage` from the romfs squashfs and boots it.

QEMU's PSCI answers only what the board's BL31 does. That BL31 registers
no `system_reset` or `system_off` hook: its `psci_caps` is `0x41d`
(PSCI_VERSION, CPU_OFF, CPU_ON, AFFINITY_INFO, PSCI_FEATURES), and
SYSTEM_RESET, SYSTEM_OFF and the rest return NOT_SUPPORTED (QEMU patch
0035, the machine's `bl31_psci`). A kernel that restarts through PSCI
(arm64's `arm_pm_restart`, which a panic with `panic=N` takes) prints
"Reboot failed -- System halted" here as on the board, through the real
BL31 or the stand-in. The board resets through the watchdog (`nvt-wdt`'s
manual reset): the vendor kernels' reboot notifier does that on `reboot`,
and nothing on a panic.

The GIC needs its security extensions. The vendor U-Boot programs every
`IGROUPR` to group 1 (and `GICD_CTLR` = 3). On silicon it runs non-secure
after BL31, so those writes are ignored; on a GIC without the extensions
they land, Linux enables only its own group, and CPU 0 never sees an IPI or
its timer again: the kernel stops right after `CPU1: Booted secondary
processor`. So the GIC has them, the CPUs are non-secure, and the groups
start the way BL31 leaves them (`irq_reset_nonsecure`).

`-kernel Image -dtb fdt.dtb` boots a kernel directly, with the firmware's
device tree (required; it is not built here).

### DRAM protection (BL31's "TZASC")

BL31 prints `TZASC config: 0x00100000@0x01f00000 (RW/N) Ree`: it keeps
the normal world out of its own MiB, which the tree reserves (`atf@`,
`no-map`). The unit is the DRAM arbiter's address-range protection
(`nvt_arb@f0080000`, SPI 33), whose code BL31 shares with the vendor
`ddr_arb.ko` (`arb_enable_wp`, `arb_isr`, its `dram_protect` help). The
model is `nvt-arb` (`hw/misc/nvt-arb.c`, `/machine/nvt-arb`):

| Offset | Register |
|---|---|
| `0x190` / `0x194` | INT_EN / INT_STS (write 1 to clear): bit p an access outside set 5's range by port p, bit 8 + p one inside an IN set's |
| `0x440` + 8 n, `+4` | set n's DMA channel mask, channels 0..31 / 32..63 (0 CPU_S, 1 CPU_NS) |
| `0x48C` | set n's level at [4n + 1 : 4n] (set 5 at [21:20]): 0 WP, 1 WD (write protect / detect), 2 RP, 3 RD |
| `0x490` + 8 n, `+4` | IN set n's (0..4) first and last byte |
| `0x4B8` / `0x4BC` | the OUT set's (5): it watches everything outside |
| `0x4D0` / `0x4D4` | byte p: the IN sets port p's access hit |
| `0x4E0` + 8 p, `+4` | port p's offending address, its channel within the port [4:0] |

BL31 uses sets 2 (WP) and 3 (RP) with CPU_NS over `0x01F00000..0x01FFFFFF`
and leaves INT_EN off. The model knows two requesters: secure CPU
accesses are channel 0, non-secure ones channel 1 (port 0); device DMA
is not told apart and never checked. A protected access is not done and
answers with a bus error that the CPU takes as a synchronous external
abort, although the board otherwise ignores bus errors (QEMU's
`ignore_memory_transaction_failures`; the device sets `MEMTX_FAULT`,
`qemu/patches/0033`). A detected one is done. Both are logged, and
interrupt when INT_EN says so (the vendor ISR panics). The rest of the
arbiter reads as zero as before, apart from the priorities and grant
counts, which keep what is written.

The DRAM is mapped directly. Over it the board maps the arbiter's
container (its MMIO 1, at DRAM address 0, a higher priority) holding up
to seven windows, aliases of a region that checks each access and does
the allowed ones on the DRAM: one over each IN set's range and, when the
OUT set is on, one or two over all the DRAM outside its range, rounded
out to pages. Only sets whose mask names a CPU channel (0 or 1) get a
window, since the model checks no other requester. A change to a set
moves, sizes or switches the windows in one memory transaction under the
big lock (no IOMMU notifications into running TCG code, which crashed a
vCPU thread now and then while BL31 set the protection up). Every access
to a watched range goes through the checking region, but only CPU
accesses are checked: device DMA there is done as it is, in accesses of
at most 8 bytes. Code run from a watched range (BL31's own) runs one
instruction a block, as TCG runs code from I/O. With no set programmed
(the stand-in, `-kernel`, the AArch32 boards) nothing changes. `test_na51103_arb` runs a program on an AArch32 core in secure
SVC that programs the sets, then reads and writes from the normal world;
the NBD80N36RA dump boots through BL31 to Linux (PSCI, both CPUs) with
no access logged.

### U-Boot environment

The environment is 64 KiB at flash `0x50000` (CRC32 + `key=value`). A
dump may carry it zeroed; U-Boot then runs on its built-in defaults, which
have `bootcmd`. A valid environment without `bootcmd` does not autoboot
but drops to a password prompt. Xiongmai's `xmuart` turns the console off
unless it is 0; `qemu-boot/uboot-env.py nor.bin xmuart=0` writes U-Boot's
defaults plus that. The settings belong in the environment, not in the
device tree: U-Boot builds `xm_bootargs` (`XmUart=…,XmAuto=…`) from it.

On its first boot the NVR application rewrites `osmem` and reboots once.

### SPI NOR block locks

The Xiongmai kernel turns on the W25Q's per-block protection (SR3's WPS)
and unlocks only what it writes: 256 blocks plus 2 × 15 boundary sectors,
286 lock units on 16 MiB. `nvt-flash` models SR3 (`0x15`/`0x11`, reset
`0x60`) and the individual block lock commands (`0x36`/`0x39`/`0x3D`,
global `0x7E`/`0x98`), lock bits powering up set. Without them SR3 read
`0xFF`, every block read locked, and the services rebooted in a loop
trying to save the environment.

The rest of the part's write protection is enforced too: SR1's BP bits with
TB/SEC and SR2's CMP (the W25Q / GD25Q decoding; CMP with BP 0 is the whole
part), SRP1 + SRP0 locking the status registers (WP# is taken as high), and
a Macronix part's own map when the JEDEC manufacturer is `0xC2` (BP3..0 from
the top, `0x15` RDCR, `0x2B` RDSCUR with WPSEL handing protection to the
block locks; `0x35`/`0x31`/`0x11` are not its commands). The registers are
non-volatile: `-global nvt-flash.sr1=` / `sr2` / `sr3` / `scur` preset them,
and `qom-set /machine/nvt-flash sr1 28` changes them at run time, for a lock
that has to reach Linux after OpenIPC's U-Boot has cleared BP. They survive a
machine reset (a SoC reset leaves the flash powered, so a volatile `0x50`
write stays too), but not a new QEMU process: `flash-file` holds the array
alone, so a cold start takes the presets again.

### Unaligned PIO writes

A PIO write whose DATALEN is not whole words leaves the last FIFO word part
full. On NA51103 the controller sends the bytes but completes only once
software clears FIFO_CTRL's FIFO_EN (bit 0), which the vendor kernel does
after the time the bytes take; a kernel that does not waits 4 s and fails
the write (`wait timeout with status 0x100`, then jffs2's `Write of 42 bytes
... returned -4, retlen 40` for a dirent with a 2-byte name). `nvt-flash`'s
`pio-tail-hold`, set by the NA51103 / NA51090 machines, models that. The
other machines complete at once, as before: a stock NA51089 kernel programs
such tails without clearing FIFO_EN.

### Audio (`nvt-dai`)

Five DAIs, from the HDAL's `kdrv_audioio/nvt_audio.ko` (not stripped).
After enabling a DMA the record and playback paths poll the "load done"
status (`+0xC4` [19:0]) for a second; when it timed out, the HDAL's own
watchdog (`gs`) took the media stack down. The model takes the queued
buffers on a DMA enable and completes them on a timer at the DAI's sample
rate, RX buffers filled with silence. Registers are in the file header.
A master DAI's rate is its clock over 256: PLL12 (368.64 MHz) over the
CG's divider for it (`0x58` bytes 0..3 for the first four DAIs, `0x5C`
byte 0 for the fifth; `clk_set_rate()` programs it: the vendor's 8 kHz
I2S `0xB3`, 48 kHz HDMI `0x1D`); a slave's clocks come from the codec,
which is not modelled, so it runs at the nominal 8 kHz the boards' codecs
use. A buffer lasts as long as FMTCFG's format makes it (sample size,
mono or stereo; a multi-channel record buffer holds one slot). Before, all
of them ran at 8 kHz 16-bit mono: 48 kHz stereo HDMI played six times
slower than real time and a stop could outwait the vendor's 5 s callback.

The receiver stops with its DMA: CTRL bit 6 (RX DMA) going off takes bit
14 (RX) off too. The vendor's record stop writes only bit 6 off (0x4041 ->
0x4001) and its next `aud_record_rx` refuses while bit 14 reads 1
("already record"); with the bit kept, every recording after the first of
a boot got nothing (INFERRED that the chip clears it; open_nvt_audio
clears both itself).
The per-DMA done/load registers (`+0xC0`, `+0xC4`) use the vendor ISR's
numbering: bit 0 playback (TX ch 0), bit *n* + 1 record slot *n*.

On DAI0 and DAI1 the vendor module plays through the multi-channel DMA:
`aud_playback_tx1()` queues TX1's buffers on channel 0 (`+0x200` /
`+0x210`, `+0x208` in use) and records slot *n* on channel *n* + 1
(EXACT). A TX DMA enable (CTRL bit 4) with `+0x110` unset and `+0x210`
set makes channel 0 TX1's until a reset; open_nvt_audio plays through
`+0x100` and records slot *k* on channel *k*, which stays as it was.
Before, the vendor stack's DAI0 playback never completed ("TX Wait for
audio callback timeout"): the model played only `+0x100`. Also from the
vendor's polls: TX1 / TX2 taking a buffer raise INTSTATUS bits 4 / 5 and
the single RX buffer bit 6 (DAI2..4's TX start waited a second for bit
4), and I2SCONFIG (`+0x08`) bit 12, "clock ratio match", reads 1 for a
slave (bit 0): without it `aud_get_config_rx` / `_tx1` refuse an I2S
slave and kflow_audio's FD_OPEN fails ("clk ratio not match", the
AHB80N04R-MH-V3's 16-slot TDM DAI1). That a slave matches is INFERRED:
there is no codec to give it other clocks.

There is no codec and no host audio; the samples go to and come from
files and a tone, as on NA51068's FTSSP010s:

- `-M nt98331,audio-out=PREFIX`: each TX ch 0 buffer that completes
  (with TX2 through the mixer, below) is appended to `PREFIX-dai<n>.raw` (*n* = 0..4 in the tree's order, the
  HDAL's playback engine 0x700*n*; 4 is HDMI), as the guest laid it out (16-bit little-endian, the device's
  channels interleaved);
- `-global nvt-dai.tone-hz=F`: recording is a tone instead of silence,
  TDM slot *k* at F × (*k* + 1) Hz, amplitude
  0x2000, sampled at the DAI's rate with its phase running on across
  buffers.

The two paths the vendor module has code for but its kflow never uses
for playback are there too (the file header has the details):

- **TX2** (TX ch 1: CTRL bits 5 / 13, `+0x120` / `+0x130`, done in
  INTSTATUS bit 1, no per-DMA bit; EXACT from the `dai_*` layer) runs on
  TX1's clock. What it sounds like is APPROXIMATE / INFERRED from
  CONFIG bit 9's name (TX mixer) and the GPL `dai_debug()`'s "Playback
  Mixer output": with bit 9 the output -- `audio-out`'s file and the
  loopback -- is TX1 + TX2, 16-bit sample by sample, saturating (TX2 alone
  while TX1 is idle); without it TX2 completes its buffers but is not
  heard.
- **TXLB** (TX loopback record, the HDAL's engines 0x6010..0x6013;
  `+0x180` / `+0x190`, `+0x188` in use; INTSTATUS2 `+0x2C` / INTEN2
  `+0x24`: bit 0 done, 4 load, 8 stop). EXACT, from `aud_record_txlb()`:
  CTRL bit 7 rising takes the buffer and raises the raw load bit the
  driver polls before it queues the second buffer and sets bit 15.
  APPROXIMATE: while bits 7 and 15 are set, each buffer completes after
  its nominal duration (FMTCFG2 bit 11 clear, stereo: half of it, each
  sample a left / right pair); bit 15 falling raises the stop bit. INFERRED:
  what it records is the DAI's output as `audio-out` gets it, through a
  64 KiB FIFO filled while the loopback runs -- a TX buffer goes in when
  the TX clock takes it, a playback stopped mid-buffer takes back what it
  did not play -- and silence when nothing plays. The DMA playing a
  buffer again when the driver queued nothing new is heard too, until the
  driver stops it.

The loopback's clock and FIFO travel in a migration subsection sent only
while it runs, as the tone's phase does: the stream stays at version 1.

### AHD receiver (AHB80N04R-MH-V3)

Xiongmai's NT98331 DVR (AHB80N04R-MH-V3) takes its four analog cameras
(AHD / TVI / CVI / CVBS) through a decoder chip on the I2C controller at
`0xF01D0000` (`/dev/i2c-1`): `XmVideo.ko g_I2C=1` gives user space
`/dev/fvideodev`, and the App's statically linked AD driver (libfvideo,
the same Nextchip / Techpoint code as the XM8520D Sofia's) probes it:

| Order | 8-bit address | Probe | Answers |
|---|---|---|---|
| 1 | 0x88 | `0x40` = 0, read `0xFF`, `0xFD` | 0x3000 TP2830, 0x3100 TP2831, 0x3600 / 0x3601 TP2836(B), 0x3700 / 0x3701 TP2837(B) |
| 2 | 0x60, 0x62 .. 0x6E | `0xFF` (bank) = 0, read `0xF4` | 0xA0 NVP6158C, 0xA1 NVP6158, 0xC0 NVP6168C, 0xC1 NVP6168 |

Four channels a chip; nothing answering leaves the driver table empty and
the App calls a NULL pointer after `Fvideo_Set_Register: Register
operation to default error`. The firmware supports both families and
names neither; the AHB80N04R-MH-V3 carries an NVP6158C (confirmed by the
board's owner), which is what `ahd=auto` puts there.

`ahd=` (the `nt98331` / `nt98332` machine) puts one there: `nvp6158c`,
`nvp6158`, `nvp6168c`, `nvp6168` (the `nvp6158` model at 0x30 with that
ID) or `tp2830` (at 0x44); `none`; `auto` (default) is an NVP6158C when
the board's tree (`-dtb`, or the flash's) routes the 27 MHz reference
clock out (`/top/extclk` pinmux non-zero; XmVideo sets `extclk` /
`extclk2` to 27 MHz for the decoder): the AHB80N04R-MH-V3's does, the
NVRs' do not. `ahd-cameras` (default 1) is the channels with a camera;
their format is the model's `format` (`-global nvp6158.format=0x30`;
default 0x31, AHD 1080p25). The model is `hw/i2c/nvp6158.c`: banked
registers that read back, bank 0 `0xA8` the no-video mask, bank 0x13
`0xF0 + ch` and bank `5 + ch` `0xF0` the format code (0xFF without a
camera), which libfvideo's `nvp6158_AutoDetection` polls.

The capture follows it (`nvt-vcap316`'s `ahd` link): VCAP channel *ch*
is what the receiver's port *ch* / 4 sends in time slot *ch* % 4 (bank 1
`0xC0 + 2 * port`, as the driver programs it; a TP2830's `0xF6 + port`
for slots 0 / 1 and `0x50 + port` for slots 2 / 3, a nibble each, as the
App's Techpoint output setup writes them: 1-mux `0x00 0x11 0x22 0x33`,
2-mux `0x10 0x10 0x23 0x23`, 4-mux `0x10` each and `0xB2`), the camera's
pattern, or black when that slot carries no camera. Which receiver port the board
wires to which VI port is not known; port *n* is taken to feed VI *n*
(`nvt-vcap316`'s `xcap` default). `ahd=auto` goes by `board=` (auto: the
tree, see "Xiongmai's board chips"). NA51068's AHB boards: "AHD capture"
in the NT98323 section.

The App sizes its analog channels from Xiongmai's crypto HWID
(libXMcrypto `get_dvr_hwinfo`: 129 / 130 `VI_CHN_NUM_HOST_CHIP`, 33
`PRODUCTION_MODEL`). libXMcrypto tries `/dev/at24c16` first (absent on
these boards: "CryptoCreate Open Crypto Failed"), then reads the HWID
from the SPI NOR: the `/proc/mtd` partition named `boot`, at offset
(`/sbin/envext`, 0x60000) / 2 - 0x400 = 0x2FC00, a block starting
`0xD2 0xD4` that it decrypts. It reads no flash ID or OTP. So boot with
a copy of the dump as `flash-file=` and the board's own layout on the
command line, as U-Boot passes it (`/sbin/env_mtdparts`:
`mtdparts=spi_nor.0:0x10000(loader),0x40000(boot),0x400000(romfs),0x850000(usr),0x2C0000(custom),0x20000(logo),0x80000(mtd)`):
`boot` starts at flash 0x10000 and the HWID block is at flash 0x3FC00.
The App then reports four VI channels. Its capture layer (libXmCap)
takes its chip type and channel counts from
`/var/xmdvr_json_product_parameters`, which XmServices_Mgr writes, so run
the App as the board does, through `XmServices_Mgr /usr/sbin/AppRun.sh
/mnt/mtd/Config/`. That service keeps U-Boot's environment in the last
64 KiB of `boot` (flash 0x40000), which the dump carries zeroed: unless
its `bootargs` equals `/sbin/env_mtdparts`, the service rewrites it and
reboots, every boot. Seed it (`bootargs` from `/sbin/env_mtdparts`,
`osmem=0x7300000`, CRC32 first) in the scratch copy (the App itself saves
that value on its first boot). With four channels the HDAL pool the App lays
out is 0x8741000 bytes, past the tree's `hdal-memory` (0x1200000 at
0x6E00000), which U-Boot resizes from `osmem` on the board: booted from the
flash with that environment, its `fdt_fixup_memory_banks()` makes `memory`
0x7300000 and `hdal-memory/media` 0x7300000 + 0x8D00000 (osmem to the end of
DDR) and passes `mem=0x7300000`; the vendor 4.19 kernel takes it. OpenIPC's
5.10 kernel stops with "os mem start and end address must 0x200000
alignment" (and then the same for the HDAL block), so with `-kernel` give the
tree the nearest 2 MiB-aligned split: `memory` 0x7200000 and `media`
0x7200000 + 0x8E00000 (Linux MemTotal 98720 kB; a tree with `memory`
0x6C00000 and the pool from 0x6E00000 gives it 92624 kB). The App also needs a kernel with `INITIAL_JIFFIES` 0 (OpenIPC
opennovatek `drivers/na51103/README.md`).

### HDAL engines (`nvt-engine`)

The HDAL's engines are fired the same way: a job, often a link list of
register writes in DDR, a fire bit, a done interrupt. `nvt-engine` is a
register file that runs the link list (`hi[31:28]` 8 write, 2 next, 0 end)
and reports the job done. The list carries the engine's interrupt enable,
so it has to be run. A list is a run of jobs: every "next" and the end
run the job programmed so far (below), which is how the VPE's columns and
the SSCA's stripes are each a job of their own; the VPE, SSCA and OSG do
pixel work there. VPE: CTRL bit 31 fires the
list at `+0x300`, status `+0x400`, enable `+0x404`. Without a completion the
job manager's `em_putjob` timed out ("Scaler putjob not response!") and the
HDAL panicked.

The VPE's pixel work runs off the vCPUs and the big lock (`async`, on by
default): the fire runs the list's register writes and keeps a copy of
the registers at each job, and a worker thread of the engine scales,
filters and writes the pictures, fire after fire in order. The fire
completes at its time (1 ms, `delay-us`) or when its work is back if that
is later; the drivers wait for the interrupt and time out only after
seconds. Under qtest a job still running at its time is waited for there,
and a VM stop (savevm, migration) waits for the worker, so the RAM and
registers saved hold its result. `-global nvt-engine.async=off` does the
work in the register write, as before; the two write the same bytes
(test-novatek's `test_na51103_vpe_async`). Before, a vCPU did a VPE job
inside its MMIO write holding the big lock, and the stock
AHB80N04R-MH-V3 App's start-up had a vCPU in a VPE job in 56 of 88
samples of every QEMU thread, the other vCPU and the main loop waiting.

The MRNR, TMNR and sharpening filters of a job (both VPEs) work in bands
of rows on threads of their own (`threads`, 4 by default; a band is 16
rows at least): each output row comes from a copy of the plane before,
and TMNR's dither fractions are drawn first, row by row from the
xorshift each set of rows uses, as one pass draws them. Any number of
threads writes the same bytes (`test_na51103_vpe_async`, threads 1, 4
and 7). On the stock AHB80N04R-MH-V3 App the live view's 640x512 jobs
had taken 13 ms of MRNR, 21 ms of TMNR and 3 ms of sharpening on one
thread, and the VPE worker was 80-90% busy.

### JPEG, hardware copy, OSG, H.26x encoder

These are the HDAL's support engines. The firmware sets them up at boot
and uses them for snapshots, frame copies and overlays. Their drivers were
read with Ghidra.

- **JPEG** (`kdrv_jpg`). The register layout is NA51089's, so this is that
  model:
  - interrupt enable and status at `0x18` / `0x1C`;
  - picture size and MCU count at `0x28` / `0x2C`;
  - Y / CbCr at `0x54` / `0x58`, line offsets at `0x60` / `0x64`;
  - software reset at `0x00` bit 3.

  NA51103 adds address bits 35:32 at `0xC8` / `0xCC`, which DRAM below
  4 GiB leaves 0. CFG (`0x04`) bit 19 reads the source CrCb.

  **Decode** (CFG bit 0, the vendor's `jpeg_dec_trigger` /
  `jpeg_set_decode_hufftabhw`): the driver parses the header and loads
  the tables through the LUT port (`0x10` / `0x14`) -- select 8 the
  symbols, two a word in [7:0] / [23:16] (luma AC 162, chroma AC 162,
  luma DC 12, chroma DC 12), select 4 the base index and select 2 the low
  8 bits of the mincode of each code length (luma AC, luma DC, chroma AC,
  chroma DC, four words each), select 1 the quantisation as for encode.
  The model rebuilds the code lengths from the base indexes (checked
  against the mincodes), decodes the scan at `0x40` (up to EOI or
  `0x44` bytes) with `jpeg-dec.c` and writes NV12 at `0x54` / `0x58` with
  the line offsets (CFG bit 19: CrCb), restart interval from CFG bit 1 /
  `0x0C`. Frame end with `0x4C` the bits read; tables or data that do not
  decode raise bit 2 (decode error), data that ends before the last MCU
  bit 3 (buffer end). 4:2:0 only, no scaling, cropping or DC output.
  `test-novatek.py` checks it against libjpeg (PIL) within 1; open_kdrv_jpg
  decodes baseline 4:2:0 on it, falling back to its software decoder.
- **Hardware copy** (`kdrv_hwcopy`, `nvt-hwcopy`). `0x04` [1:0] picks the
  job: linear set, block set, linear copy or block copy.
  - Source and destination addresses are at `0x40` / `0x48`, with bits
    35:32 at `+4`.
  - A linear job takes its length from `0x28`.
  - A block job takes its lines from `0x18` and the bytes a line from
    `0x1C`, with source and destination line offsets at `0x14` / `0x24`.
  - A set fills with the 32-bit pattern at `0x2C`, little-endian in
    memory.
  - `0x00` = 1 starts the job; `0x0C` bit 0 is done (write 1 to clear),
    and `0x08` bit 0 lets it interrupt.

  The driver's own self-test (`emu_hwcopy_auto`) fixes these semantics,
  and the qtest repeats it.
- **Video capture** (`vcap316_common.ko`, OpenIPC's `open_vcap316`;
  `nvt-vcap316`). The register file, the timers, the link-list engine and
  each path's pixel pipeline on a test-pattern camera (see
  [Capture and deinterlace pixel work](#capture-and-deinterlace-pixel-work-nt98331-and-nt98323)).
  - The interrupt is the sync tick: `0x664C` bit 16 every
    (`0x6468` + 1) / 12 MHz, held while `0x6400` bit 3 is set, raised on
    SPI 4 once `0x654C` bit 16 is unmasked. Flags `0x6600..0x667C` and
    `0x6718` clear when written with 1. Only `0x6600..0x665C` have masks
    (`0x6500..0x655C`, all that the vendor `vcap_dev_set_reg_default`
    sets) and can raise SPI 4; the words above are polled, among them
    `0x6668` / `0x666C`, which the vendor update lists set.
  - The paths' pixel work runs off the vCPUs and the big lock (`async`,
    on by default): at a field's end its timer takes a copy of the
    registers and path state, and a worker thread of the device renders,
    scales and writes the paths' lines; the frame end (STATUS slots,
    `0x663C`, MD, the next loads) follows when the work is back, a few
    milliseconds late -- the driver polls the flags at its sync tick. A
    channel whose last frame is still out skips the next. Under qtest a
    field's work is waited for at its time, and a VM stop waits for the
    worker. `-global nvt-vcap316.async=off` does the work in the timer;
    the two write the same bytes (test-nvt-vcap316's `test_async`).
  - `0x6704` counts at 12 MHz / (`0x6458` + 1) from the `0x645C` preset
    (ms with the driver's divider). `0x6404` bit 28 (single fire) reads
    0; its DMA stop requests (bits 8..10) set `0x6618` bits 2/10/18.
  - `0x67DC` (capability, read once by the vendor
    `vcap_dev_config_hw_capability`) reads 4 VIs in bits 23:20, the
    mask windows in 12:8, a bit a path that scales in 7:4 (all four) and
    4 scalers in 3:0. The vendor LLI tasklet keeps bits 7:4 and refuses a
    path's job whose output size differs from its input unless the path's
    bit is set ("ch#N-pP not support scalling").
  - Frames: each channel enabled in `0x6408` (with `0x6404` bit 24) runs
    at its input's rate (below); at a frame end the frames in flight
    complete and every path loads its next. Loading runs the
    commands of the 8-byte slots at `0x10000` from `LL_NEXT`
    (`ch*0x240 + 0x238 + path*2`, the slot's offset): UPDATE is a write
    with byte enables, NEXT_CMD jumps, STATUS0/1 are remembered,
    NEXT_LLI becomes `LL_NEXT` and ends the frame's list, NULL (its
    masked write clears the path's SUBCH halfword) parks the path.
  - A completed frame overwrites the STATUS0 slot (ready, frame mode,
    the counter; ch/path, measured width) and STATUS1 (the timestamp;
    ch/path, DMA done, height, the MD bits) and sets `0x663C` bit ch. A
    path stop bit (`0x6410`) drops a frame in flight.
  - The camera: Y = (x + y) & 0xFF, Cb = 0x40 + camera * 8 + path * 2,
    Cr = the frame counter (with an AHD receiver, `ahd=`: the camera its
    time slot carries, or black for none; see "AHD receiver"); with
    motion detection on, a 32x32 white square (Y 0xEB) moving 32 pixels
    right a frame. Each path crops, masks, scales, crops again, adds its
    border and writes YUV422 UYVY or YUV420 (the chroma pairs at `UVOFS`,
    CrCb: see "YUV 4:2:0 chroma order") with `DMA_SKIP` after each
    line.
  - Tamper and scene change come from the picture (see "Capture and
    deinterlace pixel work"): the camera can be covered (black) or
    fogged (flat grey) at run time, `qom-set /machine/vcap cover` /
    `fog` (a bit a camera; also `-global nvt-vcap316.cover=`).
  - Not modelled: the pattern generator's output, measure, VI errors,
    DPCM (SCE) compression.
  - Migration: the section stays at version 1 (the old frame timer is
    loaded and unused); the channels' timers and their field / MD state
    are the `nvt-vcap316/vi` subsection, the MD frame's (time period,
    scene change / tamper bits, the camera states) `nvt-vcap316/md`,
    both sent while capture is on, so a stream from before them loads
    (its channels run on from reset's timers).

  `qemu/tests/test-nvt-vcap316.py` drives it the way the driver does.
- **OSG** (`kdrv_osg`, `nvt-engine` `work=osg`, `ll-format` 2).
  Writing a link list's address to `0x30` fires it, with bits 35:32 at
  `0x340`. Register writes are `0x8000F000 | offset` (byte enables in
  `hi` [15:12]), but the rest is the OSG's own, from the open driver's
  `docs/osg.md` and `kdrv_osg` (`osg_drv_ll_fire_cmd`,
  `osg_drv_ll_fire_rot_cmd`, `osg_drv_ll_fire_null_cmd`): the jobs follow
  each other in the list, each its writes and a `0x2…` that runs it
  (lo 0, no address: the next job is the next command); a rotated graphic
  has a `0x3…` rotation pass before it; `0` ends the list (lo the table
  index). The model read `0x2…` as "continue at address" until now, so it
  stopped at the first job's fire (an unreadable address) and applied only
  that job. GLB (`0x00`) bit 3, FIRE, runs one job from the registers
  (the driver's `fire_mode=0`) and clears at its end; until now nothing
  completed it. `0x70` bit 0 reports the list or job done, and is written
  back to clear. Masks (GLB [8:7] = 1) are drawn on raster targets:
  4:2:0 semi-planar (GLB [13]) or 4:2:2 packed Cb Y0 Cr Y1, the window
  `0x1C` at `0x20`, the colour `0x28`, `0x24` [6:4] the alpha in eighths
  (7 opaque), [16] hollow with a [18:17] 2..8-pixel border. Graphics
  (GLB [8:7] = 0) are drawn too: the picture at `0x18` (`0x1C` its size,
  `0x20` its place), GLB [28:26] its format: ARGB1555 (the A bit picks
  the foreground or background alpha step, `0x24` [6:4] / [2:0]),
  ARGB8888 and 1/2/4-bit palette pictures (`0x300..`, B G R A, the
  lowest bits of a byte first) with their own 8-bit alpha, the colour
  key `0x60` (GLB [23], [2] compares alpha), RGB to YCbCr through
  `0x40..0x48` (the driver's BT.601 weights / 128). Mosaics (GLB [8:7]
  = 2): blocks of 8 << `0x24` [21:20] from the window's corner, each its
  samples' rounded average, at the alpha step. The masks are exact; the
  graphic's alpha and chroma sampling (each pair's even pixel, on the
  even line) and the mosaic's averaging are the model's reading, not
  checked against silicon. An SCE 4:2:0 target (GLB [11]) is drawn
  through the `nvt-sce.h` stand-in the capture, VPE and encoder models
  keep SCE pictures in. MB targets (GLB [15:14] 1..3) are drawn in macroblock scan,
  the layout the VPE321's MB copies and NA51068's JPEG encoder use
  (YUV420 MB: Y in 16x16 tiles of 256 bytes, CbCr in 16 x 8 tiles of 128,
  raster order; YUV422 MB: the packed pairs of 16x16 pixels as tiles of
  32 bytes x 16 rows). A graphic on an MB target with ROT_MODE 3 / 2 is
  drawn turned 90 degrees clockwise / 270 (`0x1C` its size unturned, the
  window `0x1C`'s height wide at `0x20`), through the rotation pass as
  kdrv_osg programs it: the list's `0x3…` (or GLB [4] with FIRE) writes
  the graphic turned into the work buffer `0x50` (16x16 blocks of 256
  pixels in raster order, a pixel 2 / 4 bytes or its palette index in a
  byte: within the 512 / 1024 / 256..1024 bytes a block
  `osg_drv_uti_cal_rot_buf_size` allocates), and the blend (`0x2…`, or
  FIRE) draws from it. NA51068's kdrv_osg runs the pass for every graphic
  on an MB target (ROT_MODE 1: the buffer holds it unturned). The 4:2:2 MB
  layout, the two directions and the buffer's layout are the model's
  reading (no consumer reads them back otherwise); the tiling of a 4:2:0
  target is exact to the JPEG encoder's.

- **DEI** (`kdrv_dei`, `nvt-engine`). The VPE's interface at other
  offsets:
  - the list's address goes to `0x180`, bits 35:32 to `0x200`, and
    `CTRL` bit 31 fires it (bit 30 a single job); its "next" carries an
    address, as the VPE's;
  - `0x1C` is the status, bit 0 frame done and bit 2 list done, written
    back to clear.
  - There is no interrupt enable: neither the vendor's `kdrv_dei` nor the
    open one writes one (the vendor writes `0x000`, `0x01C`, `0x180` and
    `0x200` directly and the rest through the list; nothing at
    `0x00C`..`0x018`; the open driver's `docs/dei.md`), so the line
    follows the status alone.
  - The register file is the DEI321's (`work=dei`): each job (each
    "next" and the end) deinterlaces and denoises, with the high address
    bits at `0x1D0 + 4 n`; see
    [Capture and deinterlace pixel work](#capture-and-deinterlace-pixel-work-nt98331-and-nt98323).
- **SSCA** (`kdrv_ssca`, `nvt-engine` `work=ssca`).
  - The list's address is at `0xAC`, bits 35:32 in `0xA8` [31:28]
    (`ll-hi-shift` 28), and `CTRL` bit 8 fires it (bit 1 a single job).
  - `0x0C` is the status, bits 31 / 30 list and frame done, written back
    to clear.
  - Its writes are `0x8F000000 | offset`. A picture wider than the
    11-bit input width is scaled in stripes, each a register set and a
    "next" (`ssca_drv_ll_*`), so each stripe is a job.
  - A job scales, nearest neighbour, from the registers of the open
    driver's `docs/gfx2d.md` (NA51068's `ssca_reg.h` up to `0x94`): input
    `0x20` size (11-bit width), `0x28` line offset, `0x2C` / `0x9C` Y / UV;
    output `0x64`, `0x70`, `0x74` / `0xA4`; `0x04` [3:0] / [7:4] the
    formats (Y8, the four 4:2:2 packed orders, 4:2:0 UV / VU, and ARGB8888
    / ARGB1555 to themselves); the step from `0x034` / `0x038`, factor /
    65536 pixels up, (rate + 1) + factor / 65536 down, from the first
    sample at `0x030`. No filters, clamps or integral images.
- **AGE** (`kdrv_age`, `nvt-engine` `ll-format` 1, `work=age`). The
  list's address is at `0x418`, bits 35:32 at `0x420`. `0x41C` takes
  `0x1000`, then `0x30101` to fire it. Its own list format, `hi` [31:24]
  the operation:
  - 1 writes: `hi` [15:0] the word offset, `lo` the value;
  - 6 continues at `lo`;
  - 7 is an event to wait for;
  - 0 / 0 ends the list.

  `0x410` reads 1 once a list has run, which the handler takes as list
  mode. The vendor's handler (`age_eng_isr_hw_reg`) then reads `0x404`:
  bit 1 is "op code error", bit 0 "cmd mode busy". With bit 0 set it does
  nothing more (`age_drv_ctl_isr_cb_ll` returns before completing any
  job); with it clear the list is over. The model used to report `0x404`
  = 3, busy and an error, so the vendor driver never finished a list
  (the open one did). Now `0x404` bit 0 reads 1 while the list runs and
  `0x404` reads 0 at its end: done, no error, what the handler completes.
  Nothing is ever written back, so the line is raised at the end and
  dropped when `0x404` is read; that the hardware clears it that way is
  an assumption. `CTRL` (`0x000`) bit 0 starts a single job: `0x410`
  reads 0, and the handler reads `0x004`, whose bit 9 set is "eng busy";
  it reads `0x200` while the job runs and 0 at its end (also read to
  drop the line).

  A job (the list's `CTRL` = 1, or a single fire) draws, from the
  registers in the open driver's `docs/gfx2d.md` ("AGE", recorded from
  the vendor's stack running in this model with `trace=on`):
  - source 1 when `0x080` [19] (as it is) or [21] and [0] (flip /
    rotation [18:16]: 0, 90, 180, 270 degrees clockwise, 4..7 the same
    then mirrored top to bottom; the stock App's ROTATE_90 / 180 / 270
    are 1 / 2 / 3, MIRRORY 4, MIRRORX 6) is set, its size `0x0A4` (minus 1); the output
    is h × w for 90 / 270. Source 2 is a picture with `0x080` [20], or
    the pattern colour `0x0E0` (ARGB, bytes reversed) with `0x0C0` [2];
    without source 1 the size is `0x0A8`.
  - A picture's layout is told by its unpack words (`0x018` / `0x01C` /
    `0x020` [15:0], source 2's at `0x060`) and the destination's by its
    pack words (`0x134`..`0x140`), as the driver writes them per format:
    ARGB8888, ARGB1555 and RGBA5551 (the 1-bit alpha's values in `0x020`
    [31:24] for bit 0, [23:16] for bit 1), 24-bit (BGR, RGB, YUV: the
    same layout), YUV with an alpha plane, Y + UV 4:2:0 (NV12, NV21),
    Y8, UYVY (source only) and three planes (R_G_B). Planes at
    `0x038`.. / `0x044`.. / `0x14C`.., line offsets `0x054`..`0x05C`,
    `0x158` / `0x15C`, bits 19:16 of those in `0x15C` [31:16] and
    `0x160`.
  - Colour: a source's raw channels go through its input block
    (`0x024`.., source 2's `0x06C`..), the blended result through the
    output block (`0x120`..) into the destination's raw channels. Each
    block is three rows of three 10-bit magnitudes in 1/256 and their
    signs (bit 3 × row + column of the fourth word): a permutation, or
    YUV → RGB / RGB → YUV. Each row also has a 9-bit offset added after
    the matrix: row 0 in the fourth word's [31:23], rows 1 and 2 in the
    fifth's [15:7] and [31:23] (YUV → RGB 179 / 135 / 226, 225 / 133 /
    279, 248 / 77 / 288 by type; RGB → YUV 128, 128, and 0 or 16 on Y).
    The YUV → RGB offsets of R and B are subtracted; the model takes bits
    10..12 of the fourth word (`0x1400` in every such block) as those
    rows' signs.
  - Blending, `0x104`: [31:24] the colour factors, [15:8] the alpha's,
    source 1's in the high nibble, source 2's in the low; colour codes
    0 / 1 zero / one, 4 / 5 source 1's alpha / one minus it, 6 / 7
    source 2's; alpha codes the same with 2 / 3 and 4 / 5 (the driver's
    table of the 14 blend types). Without blending the driver writes
    "src" (`0x10001000`), or "dst" (`0x01000100`) for a fill. `0x100`,
    `0x108`..`0x114` (blend options, constants) and the low bits of each
    factor byte are ignored. A 4:2:0 destination takes the chroma of
    each 2 × 2 block's top-left pixel. Source 2 is read as it was before
    the job writes: HDAL's blended copy (`hd_gfx_copy` with alpha) names
    the destination as source 2, and a chroma pair written for a block's
    first pixel is not read back for the other three (it was, and blended
    them a second time: 629 of 3072 luma samples of the libhdal agent's
    ARGB1555-over-YUV420 copy off on both stacks).
- **IR remote** (`nvt-ir`; `nvt_ir_fr.c` in the NS02501 SDK kernel, which
  the NVRs' kernels carry):
  - `CTRL` at `0x00` (bit 0 enable, bit 7 repeat detect, [22:16] length);
  - the interrupt enable at `0x08`, the status at `0x0C` (bit 0 ready, 2
    match, 3 repeat, 4 overrun; write 1 to clear);
  - the frame at `0x10` / `0x14`, the match data at `0x18` / `0x1C`.

  `qom-set /machine/ir frame=<64-bit>` delivers a frame to an enabled
  receiver, and `repeat=true` a repeat code. On NT98332 the vendor
  driver takes such a frame: its handler clears the status, and its
  decode re-enables the receiver.
- **H.26x encoder** (`kdrv_venc`, `nvt-media` `venc`). This is a later
  revision of NA51089's engine.
  - **Same picture registers.** The driver's image of them goes in from
    `0x020`, both directly (`h26x_setEncDirectRegSet`) and through its
    link lists (`h26xEnc_wrapLLCmd`). Source, reconstruction, bitstream,
    NAL list, `FUNC_CFG` and size are therefore where `nvt-h26x.c` reads
    them.
  - **The window.** The tree's `venc@f0500000` (0x8000) is NA51068's
    layout: a wrapper at 0 and the codec at `+0x3000`. The vendor
    `kdrv_venc` (NBD80N32RA-KL-V3 and AHB80N04R-MH-V3 AArch32,
    NBD80N36RA-KL-V3 AArch64) takes window + 0x3000 as the codec in
    `h26x_open`; its `h26x_init_wrapper` writes `0x000` = 0x1000,
    `0x014` = 0x1F, `0x020` = 0x1000 and polls nothing there. With the
    codec modelled at 0 only, the vendor driver's starts went nowhere and
    no vendor encode ever finished. The model's codec is at `+0x3000`;
    `-M nt98331/nt98332,venc-alias=on` (the default) has it answer at 0
    too, for opennovatek's `open_kdrv_venc` (up to `int-na51103-arm64`),
    which drives it there; `venc-alias=off` puts storage for the wrapper
    at 0, as on the chip. Offsets below are the codec's.
  - **Moved registers.** The interrupt enable is `0x020`, the image's
    first word. The report, in NA51089's order (length at `+0x18`), is at
    `0xD14`. `0xD08`, with `0xD00` [15:8] = 0, is the bitstream pointer:
    the length plus the DRAM burst, 128 bytes with CTRL bit 16, else 256.
  - **Link lists**, the default (`h26x_enc_link_list` 1, two jobs a list).
    `0x010` is the list's address and `0x014` [7:0] its job count;
    `0x018` [15:0] is the job reached. A command is op [31:28], job
    [27:20], register offset / 4 [19:8], count [7:0]:
    - op 0 starts a job;
    - op 1 writes the next words to the registers;
    - op 2 copies registers to the address in the next word (the
      report, after the picture);
    - op F ends the job, its next word the next job's list.

    The model codes a picture at its job's op 2, and raises finish (`0x004`
    bit 0) after the last job, or buffer full (bit 12). The vendor
    `kdrv_venc` puts each job's report over the end of its own list (the
    op 2 word, its address, the F and its next list are report words
    4..7), so the model reads a job's F and next list at its op 2, before
    the report goes out, and ends the job with those.
  - **Pictures** are NA51089's (`nvt-h26x.c`): with x264 / x265 built in,
    real slices under the driver's parameter sets and slice headers (its
    BSDMA list, as on NA51089), else filler slices. The driver
    (opennovatek's `open_kdrv_venc`) writes the whole access unit's
    headers -- SPS / PPS (VPS) on an IDR, a slice header for each slice --
    and the engine appends the slice data; the bitstream length goes to the
    report (`0xD14` + `0x18`) and the NAL length list (`0x068`). The qtest
    codes three pictures of a moving source each way under the open
    driver's headers (H.264 in two slices) and decodes them with ffmpeg
    (luma PSNR about 51 dB at QP 26). opennovatek's `venc_selftest` /
    `venc_e2e` log their pictures (`dump_bs`), and its `venc_psnr.py`
    decodes them against their source; temporal-layer / long-term
    streams stay filler. The model follows 16 streams at once (keyed by
    their BSDMA list), each with its own encoders; a stream it had to
    drop codes filler slices until its next IDR. (Four were too few for
    the stock AHB80N04R-MH-V3 App's nine or more.) An x265 encoder takes
    about 55 MB at 1080p, 27 MB at 720p, 13 MB at D1.
  - **Throughput** and `venc-fast`: the engine codes one picture at a
    time (the drivers' lists hold one job, the next list waits for the
    interrupt), and x265 codes a 1080p P picture in about 80-120 ms
    under TCG (an IDR 200-350 ms; the x265 thread pool, pmode and pme
    do not shorten either without wavefronts). Four 1080p streams at
    30 fps are out of reach: on the stock AHB80N04R-MH-V3 App (four
    1080p mains, four D1 subs, a 720p mosaic) every stream ran at about
    1.4 pictures a second, and the App's mosaic task timed out pulling
    its stream. Every picture coded is the default. The machines' option
    `venc-fast=on` (nt98331 / nt98332 and the NA51068 machines) codes
    the IDRs for real and makes every other picture filler data (a
    filler NAL unit, no slice: a decoder shows the IDRs) -- for long
    stock-App runs, where the engine's rate matters more than the P
    pictures' content (`test_na51103_venc_fast`).
  - **OSD and privacy masks** (NA51103's and NA51068's engine): the
    picture's OSD windows (`0x600` + 36 *i*, 8 of them: an ARGB1555 /
    ARGB4444 / RGB565 / ARGB8888 / index graphic or a solid box, its
    alpha for the pixels' alpha bit, a colour key), the RGB-to-YUV rows
    (`0xA88`..`0xA90`) and the masks (`0x400`, `0x404` + 36 *i*: four
    edges, a palette entry at `0x524`, or a mosaic) are blended into the
    source before it is coded, as `hd_videoenc` stamps and masks set them
    up (`h26xEnc_wrapOsgWinCfg` / `_MaskWinCfg`; the words in
    `nvt-h26x.c`'s header). The reconstruction and later references hold
    them, as the engine draws while it fetches. The blend
    ((osd w + src (256 - w) + 128) >> 8), a pair's chroma from its left
    pixel, the mosaic's block means and masks under the windows are the
    model's reading, not checked against the silicon. The qtest
    `test_na51103_venc_osd` decodes a stamp, a solid mask and a mosaic.

The U-Boot boot logo ("load jpeg err." on the NBD80N36RA-KL dump) is a
software decoder (`nvt_logo/jpg.c`), not this engine. That dump's logo
partition does not parse.

### Display (`nvt-lcd300`) and HDMI (`nvt-hdmi`)

The GUI is ARGB1555 in a framebuffer (`/dev/fb0`, `disp0_fb`) that the
LCD300 scans out with the video. Two things the vendor driver depends on:

- **CTRL bit 31 is a register-update request**, not an enable: software
  sets it after a change, the controller clears it at the next frame. The
  driver's tasklet programs nothing while it reads high
  (`dev_check_regupdate_high()`), so a model that keeps it set shows only
  U-Boot's logo setup forever.
- **The frame interrupt** (status `+0x1A4` bit 5, enable `+0x1A8`, clear
  `+0x1AC`): `flcd300-pip` writes a channel's framebuffer address only from
  its handler.

Three input channels, `0x28` apart from `+0x10`: video (YUV 4:2:0, chroma
plane at `+0x04`), the GUI (ARGB1555, alpha bit opaque) and a 64×64 cursor
(2 bits a pixel through the palette, keyed with the colour key);
control at `+0x24` (bit 31 enable, [3:0] format, bit 30 the byte order:
the SDK's `fmt_swap`, clear in both vendors' drivers, so YUV 4:2:2 (format
8) is Cb Y0 Cr Y1, as the write-back writes it and LCD210 reads it; set,
Y0 Cb Y1 Cr, and RGBA for the ARGB formats), sizes at `+0x08`/`+0x1C`.
The output size is `+0x04`; the application picks 1280×1024. The model
composes the enabled channels on the QEMU console;
`-global nvt-lcd300.trace=on` logs the register writes.

**Write-back** (`0x53C..0x568`, the vendor `flcd300-drv`'s
`dev_output_scaler1()` / `dev_setting_write_back()`, the same block on
NA51068): at each frame end, before the frame interrupt, the desktop
scaled by the second output scaler (SDO1: `0x51C` its size, the crop at
`0x534` / `0x538` with `0x500` bit 5) or, with `0x53C` bit 4, the
screen itself, goes to memory: `0x53C` bit 0 on, `0x540` the picture's
place in the buffer, `0x544` the buffer's size, `0x548` its address
(`0x550` the CbCr plane), `0x558` the format (0 YUV 4:2:2 U Y0 V Y1, as
LCD210 reads it; 1 4:2:0; 2 compressed, not written), `0x564` / `0x568`
the line offsets in words. The vendor uses it to mirror the HD output on
the CVBS one: LCD210 shows the buffer (`LCD300_IOC_SET_FHD_WB`, or
`SET_WBADDR_EX` with a ring of buffers and a shared index). YUV channels'
samples go through unchanged, RGB ones through BT.601. Nothing is
written while the timing generator is off.

The write-back runs off the vCPUs and the big lock (`async`, on by
default): at the frame end the vsync timer takes a copy of the registers
and a worker thread of the device composes and writes the frame; the
frame interrupt follows when it is back, a few milliseconds after the
60 Hz tick (the update request, `0x000` bit 31, drops at the tick, as
the registers are taken). A frame end whose last write-back is still
out is skipped. Under qtest the frame is waited for at its time, and a
VM stop waits for the worker. `-global nvt-lcd300.async=off` does it in
the timer; the two write the same bytes (`test_lcd300_async`, both
chips). On the stock AHB80N04R-MH-V3 App the write-back had taken about
6 ms of every vsync on the main loop, its largest user.

**Colour pipeline** (planes 0 and 1: the vendor flcd300's per-plane blocks,
`dev_construct()` / its tasklet, the IQ proc files and
`LCD300_IOC_SET_IQ` / `SET_HUESAT` / `SET_YGAMMA`; field layouts and
defaults EXACT, the arithmetic APPROXIMATE): the channel CSC (`0x0B0` +
0x28n, RGB to YUV, rows Y/Cb/Cr, columns G/B/R, 2048ths on 12-bit
samples), YUV adjust (`0x300` + 0x14n: brightness, contrast about 128
with its shadow / highlight modes, hue and saturation of six colour
sectors), the Y gamma (`0x340` + 0x14n indexes and splits, `0x380` +
0x40n the 32 points, `0x368` bit n), the screen's CSC (`0x814..0x838`).
A channel whose blocks change nothing keeps its exact pixels -- the
reset state and the vendor's defaults, whose gamma curve rounds to
identity on 8-bit samples; otherwise its pixels go RGB to YUV through its
CSC, brightness, contrast, gamma, hue / saturation (sectors centred on
BT.601's red, yellow, green, cyan, blue, magenta, interpolated), and back
through the screen's CSC; the write-back takes the adjusted samples.
Contrast enhancement (`0x204` + 0x18n) and sharpness (`0x600..0x6E0`)
are storage.

**Hardware cursor** (EXACT from the vendor's `LCD300_IOC_SET_IOCURSOR`
handler, a `struct fb_cursor`, and the SDK's `test_lcd_cur`; Sofia moves
and shows it with `set = FB_CUR_SETPOS`): `0x700` [11:0] x, [27:16] y of
the image's top left, bit 31 on; `0x704 + 4k` colour k + 1 as
Y << 16 | Cb << 8 | Cr; `0xE000` a 64x64 image at 4 bits a pixel, 32
bytes a line. Pixel value 0 transparent and the low nibble the first
pixel are INFERRED. It is drawn over the screen after the output scaler
(NA51068's driver scales the position by SDO0's ratio), not into the
write-back.

`nvt-hdmi` gives the TX what it polls: "clock stable" (`+0x00` bit 12) and
the mute handshake (`+0x88` bit 10 follows `+0x1B0` bit 4). On NA51103
no monitor is plugged in at reset (`hotplug` off), so the drivers skip
EDID; the output shows regardless. Plugging one in is below.

### HDMI hotplug and EDID

`nvt-hdmi` (`/machine/hdmi` on both chips) has a monitor that can come
and go while the guest runs:

- `hotplug` (on / off; `-global nvt-hdmi.hotplug=on` at start, HMP
  `qom-set /machine/hdmi hotplug off` at run time) is the cable. Status
  bits 13 (hotplug) and 14 (receiver sense) follow it and each change
  raises interrupt bits 2 and 1 (`+0x20` status, write 1 to clear;
  `+0x24` enable). EXACT as the vendor's `nvt_hdmi20.ko` reads them:
  `hdmi_isr()` takes bit 2 with bit 13 low as an unplug, its polling
  thread (`hdmitx_check_hotplug()`: `(+0x00 & 0x3FFF) >> 13`, every 50 ms)
  finds the plug-in. The receiver-sense timing of a real link is
  APPROXIMATE (it follows hotplug).
- `edid` picks the monitor: `hdmi-1080p`, `hdmi-720p`, `hdmi-2160p30`
  (HDMI sinks: the preferred mode's detailed timing, a CEA-861 block
  with their VICs, the first native, and the HDMI vendor block),
  `dvi-1024x768` (one block: a DVI monitor), `qemu` (QEMU's generated
  EDID, 1280x800 preferred; the default, as `i2c-ddc` served before) or
  `none` (the monitor does not answer DDC). Set while plugged in it is a
  monitor swap: hotplug drops for 200 ms (virtual time) and comes back,
  an interrupt each way.
- The EDID is on the DDC bus both vendors' modules use,
  `i2c_get_adapter(3)`: NA51068's I2C 3 (`0xFE360000`), NA51103's tree id
  3 (`i2c4@f01f0000`), where `nvt-hdmi-ddc` (an I2C slave at `0x50`,
  linked to `nvt-hdmi`) answers word-offset reads while a monitor with
  an EDID is in, and NAKs otherwise. No E-DDC segment pointer (`0x30`):
  the EDIDs are two blocks at most.

The cable and the monitor migrate in a subsection sent only when they
differ from reset. opennovatek's `tests/hdmi_selftest` drives all of it
through the smoke harness's `=== qom` requests; `test-novatek.py`'s
`test_hdmi_hotplug` checks the bits, the interrupt, the swap's 200 ms and
the EDIDs over I2C on nt98323 and nt98332.

### CVBS: LCD210 and TVE100

NA51103 and NA51068 have a second display path: LCD210 (the SDK's
"lcd200", a Faraday FTLCDC210; NA51103 `0x2_F0820000` SPI 20, NA51068
`0xFDB00000` SPI 12) sends BT.656 to the TV encoder or parallel RGB to the
VGA DAC; TVE100 (NA51103 `0x2_F0840000` SPI 51, NA51068 `0xFAD00000` SPI
33) is the encoder and both video DACs. `hw/display/nvt-lcd210.c` has
both (`/machine/lcd210`, `/machine/tve100`), with the registers as the
vendor's `flcd200-*` / `nvt_tve100` modules and opennovatek's
`open_flcd200-*` / `open_nvt_tve100` program them (the file's header has
the map).

LCD210's picture is a console of its own, after LCD310's (which stays the
default): `screendump file.ppm lcd210` (QOM id `lcd210`), or the second
display in a `-display` that shows several. In BT.656 it is what the TV
shows: 720×480 or 720×576 by TVE100's standard (`0x00` [1:0]: 0 NTSC, 2
PAL), black while LCD210 is off, the CVBS DAC is powered down (`0x44`
bits 0-1, `/dev/tve100`'s `TV_DEV_SET_EN 0`), the encoder is in reset or
sends black, or LCD210's frames (`0x208` [23:12]: 525 or 625 lines) are
the other standard's; `OUTPUT_CTRL` bit 5 sends blue, `TEST_CTRL` mode 2
the plug detection's flat level. In RGB it is the VGA DAC's picture from
LCD210 (`DAC_TOP_CTRL` source 0, the four VGA DAC parts on) at the desk
size. Reset leaves the DACs powered: the boards load `nvt_tve100` with
plug detection off, and then neither NA51103's vendor module nor any
App powers the CVBS DAC.

The desk is image 0 (`0x100` [7:0] + 1 sixteen-pixel units by `0x104`
[11:0] + 1 lines), with sub pictures 1 and 2 (`FEATURE` [11:10]) placed
by `0x304`/`0x30C` (x << 16 | y) and sized by `0x308`/`0x310` (w << 16 |
h), their lines their width apart; stacked by the priorities in `0x314`
(two bits an image, higher on top). Formats (`0x318`, four bits an
image): 1/2/4/8 bits a pixel through the palette (`0xA00`, RGB565 two a
word; index 0 transparent), RGB565, RGB888 in 32 bits, ARGB8888,
RGB555 / ARGB1555 / RGB444 (code 7 and the variant in [25+2n:24+2n]),
YUV422 UYVY; image 0 is YUV422 while `FEATURE` bit 3 is set, and takes
`PANEL_PARAM` [2:0]'s bits a pixel while its field in `0x318` is 0 (the
vendor U-Boot sets only that). Alpha is on/off; the colour key (`0x320`,
bit 24) keys both sub pictures, `0x324` sub picture 2 again; a blended
sub picture (`FEATURE` [9:8] at least its number) is mixed with what is
below by its weight, `0x300` [7:0] for sub picture 1 and [15:8] for 2
(255 opaque; the vendor's flcd200-pip writes `0x00FF` at load, Sofia
`0xFFFF`). `FEATURE` bit 14 shows the pattern generator's eight colour
bars -- what the NBD80N32RA-KL U-Boot puts on CVBS (`FEATURE` 0x26001). The frame interrupt
(`0x010` bit 2, mask `0x008`, write-1 clear `0x00C`) comes at 30 / 25 Hz
in BT.656 and 60 in RGB.

Frame bases (`0x018` + 0xC n, image 0's Cb / Cr at `0x01C` / `0x020`)
are taken at the start of a frame (the frame interrupt's tick) while
LCD210 runs, at once while it is off or as it starts: a base written
mid-frame shows from the next frame. The vendor writes them from its
frame-done handler with no strobe (EXACT); when the hardware takes them
is INFERRED (Faraday's "next base" latch).

Colour management (`0x400..0x40C`; the field layouts EXACT from the
vendor's `pip_set_iq()` and `flcd200-drv` proc files, see the file's
header): brightness (sign / magnitude), saturation in 32nds, hue as a
(cos, sin) pair in 32nds, contrast as a slope in quarters with the
offset that keeps mid grey, on the picture in YCbCr -- the arithmetic
APPROXIMATE; sharpness (`0x408`) is not applied. Reset is the vendor's
defaults (`0x2000`, `0x2000`, `0x422008`, `0x40000`), which change
nothing. Gamma: `0x600` / `0x700` / `0x800`, 256 entries each, applied
on the RGB / VGA output only, as the vendor loads its near-identity
table only there (EXACT); reset identity.

The hardware cursor (`FEATURE` bit 12; the vendor's `dev_cursor()`):
`0x1200` [27:16] x, [11:0] y, bit 29 32x32 (else 12x16); `0x1204..0x120C`
colours 1..3 in YCbCr; the 32x32 2-bit image in four 16-line halves at
`0x1300` / `0x1340` / `0x1380` / `0x13C0` (EXACT); the pixel order (the
first in a word's top bits), value 0 transparent and the 12x16 layout
INFERRED. Drawn last, over the desk.

Never used by either vendor, modelled as the FTLCDC210 suggests
(INFERRED): YUV420 (`FEATURE` bits 2 and 3, image 0 planar), POP
(`FEATURE` bit 7, images 0..3 halved into the desk's quarters), the
scaler (`FEATURE` bit 5, a `0x1100` x `0x1104` picture scaled to `0x1108`
x `0x110C`).

TVE100's CVBS plug detection (EXACT as the vendor's `nvt_tve100.ko`
drives it: `plug_in_init()`, its interrupt handler and plug task):
`0x40` bit 1 arms the firmware's plug-in check, bit 2 the hardware's
plug-out watch, bits 4 / 5 clear their status (`0x50`, not
write-1-to-clear); `0x4C` the interrupt enables. A TV is on the cable by
default; `cvbs-plugged` (settable at run time: HMP `qom-set
/machine/tve100 cvbs-plugged off`) pulls it out. The plug-in status
latches while a TV is there, the check is armed and the CVBS DAC is
powered (the vendor powers it for 100 us around each arming), the
plug-out status while none is and the watch is armed. The comparator
behind them is not modelled; the picture does not depend on the cable.

Not modelled: sharpness, LCD210's underrun / bus-error interrupts.
`trace=on` on either logs its register writes. `test-novatek.py`'s
`test_lcd210_features` checks colour management, gamma, the cursor,
YUV420, POP, the scaler and the plug detection's sequence (nt98332,
nt98323); `test_cvbs` the frame-base latch.

### USB and SATA

Both USB hosts are `nvt-usb`; `-device usb-mouse` drives the GUI.

The SATA hosts are QEMU's one-port AHCI. The Novatek driver
(`nvt_ahci_save_initial_config()`) sets GHC to AE | IE and later writes it
0; on QEMU's AHCI that drops the interrupt enable and every command times
out ("qc timeout (cmd 0xec)"), while the board runs on it. A 4-byte overlay
on GHC keeps AE and IE set. The PHY and glue are storage. The disk is
`-drive if=ide,index=0` (`index=1` for the second port).

### Running

```bash
cp dump.bin nor.bin                       # the image is written to
python3 qemu-boot/uboot-env.py nor.bin xmuart=0
FLASH=nor.bin bash qemu-boot/run-nt98332.sh
```

The GUI comes up about a minute after power-on; the web UI is at
`http://127.0.0.1:8080/`. The board's address is a static 192.168.1.10,
so the run script puts user networking on that subnet.

### Camera video

The NVR shows an IP camera's video: an emulated XM530
(`qemu-boot/run-xm530-camera.sh`, the OpenIPC release with majestic) on a
QEMU socket network with the NVR (`LAN=mcast qemu-boot/run-nt98332.sh`).
The camera's stream is H.264 from the H1 model (`docs/xiongmai.md`): intra
pictures only, DC coefficients only, so the picture is the test pattern at
4x4-block resolution.

The decoder (`nvt-h26xdec`, `0x2_F0600000`, SPI 9) is driven by the
HDAL's `h26xdec.ko`, which parses the parameter sets and slice headers
itself and hands each picture over as a link list of register writes:

- Commands are two words: `(op << 28) | (job << 20) | offset`, then a
  value. Op 0 writes, op 8 waits for the value's bits in the register,
  op 0xC links to the list at the value, or ends the job at -16.
- The wrapper at `+0x3000`: the list's address at `+0x04`, 2 to `+0x00`
  fires it, `+0x18` / `+0x1C` the last command run.
  `IMVQ_VDEC_LLCheckFinalJob()` wants `+0x1C` = -16.
- The job interrupt: `+0x184C` bit 0, acknowledged by writing 1 to
  `+0x1848` (`VPU_ClearInterrupt()`). A line that stays up runs the
  handler again with no list in flight, and it writes through garbage
  indices: a kernel Oops in `update_ll_finish_table()`.
- `+0x1000` (the H.264 core) and `+0x1814` (its CABAC stage): bit 0 is a
  reset that clears itself (`VPU_ResetHW()` polls for that, and its
  read-modify-write carries the start bit along, so a reset wins), bit 1
  starts, bit 16 is done (what the list's waits check). `+0x103C` holds
  the flags (bit 0 done; any of `0x16` is a "BIN error").
- The bitstream is a whole Annex-B access unit, at the `{count, address,
  length}` block `+0x102C` points at. The picture goes to `+0x1040` (Y) and
  `+0x1044` (UV interleaved) at the strides in `+0x1008`. With `+0x1894`
  bit 0 set, a reduced copy follows: `[11:8]` its ratio per side of the
  macroblock-aligned picture (0 1/4, 1 1/2, 2 5/8, 3 3/4), bit 12
  compressed, Y at `+0x1898`, UV at `+0x189C`, line offsets in `+0x18A0`
  (`[15:0]` Y, `[31:16]` UV). The NVR asks for half each way, compressed
  (`0x1101`, line offset 480 for a 1280-wide stream). The preview windows
  read that copy.

H.265 jobs use their own banks, the list writing `+0x1800` = 0 where
H.264's write 2:

- `+0x2000` (AD) and `+0x2800` (BIN) are the control words, with
  H.264's three bits. The list starts AD (`0xE`), then BIN (6).
  `doEngineIsr()` takes bit 16 of both as done and writes it back.
- The interrupt is enabled by `+0x20DC` (and `+0x28DC`), `0x41`. The
  handler turns that off rather than acknowledging `+0x1848`, so an
  interrupt that `+0x1848` gates stays up and the handler Oopses as
  above.
- `+0x211C` is an error register: `check_hw_error()` fails the job
  ("AD has error", `DEC_ERR_ISR`) on anything but 0. `+0x20E4`, which
  the list clears with an op-6 command, is only printed with it.
- `+0x2094` points at the `{count, address, size}` block, but the address
  is the picture's first slice, past the parameter sets the driver has
  parsed, and the size is the buffer's. The access unit is stored whole,
  so the model takes the VPS, SPS, PPS and SEI from just before the slice
  and ends the picture at the next unit that does not belong to it.
- The picture goes to `+0x28B8` (Y) and `+0x28BC` (UV), packed; the
  reduced copy is `+0x29D0` / `+0x29D4`, as `+0x1894` / `+0x1898`. The
  size is `+0x2804` (`[31:16]` height).

The driver's own parser rejects a stream whose VPS declares two temporal
sub-layers once it has parsed one: every later VPS misreads
(`vps_max_layer_id(0x1c)` in the HDAL log) and the channel stops at the
next I frame. Cameras send one sub-layer; the test encoder below has to
be told to.

Built with libavcodec (pkg-config, as `sstar-vpu`), the model decodes each
access unit and writes the picture and the reduced copy, one decoder per
stream size. Without it, jobs complete with nothing written.

Each picture goes to the buffers of the job whose access unit coded it,
as the hardware does: the model keeps a job's registers until libavcodec
returns its picture (pictures carry the job as their pts). libavcodec
holds pictures back for reordering (B-frames, and H.265's
`sps_max_num_reorder_pics`) where the hardware writes a job's picture
when the job ends, so for a picture still held the model replays the
access units since the last IRAP into a fresh decoder and drains it.
That history is capped (64 access units or 16 MiB): past the cap, until
the next IRAP, a held picture is written to its own job's buffers when
libavcodec releases it, a job or more after that job ended. Streams
without reordering (`sps_max_num_reorder_pics` 0, no B-frames, as the
cameras send) are never held and never replayed.
The bitstream block is read whole, `{count, {address, length}...}`, its
pieces in order: open_h26xdec gives a bitstream that wrapped its ring
buffer as two.

NA51103's H.265 output is 16x2 tiles at a line offset of twice the
width (`+0x28C0`, `[15:0]` Y, `[31:16]` UV). The model writes that
(`hevc-16x2`, on by default; off: raster): each line two picture rows, as
32-byte tiles of 16 bytes of the upper row then 16 of the lower, UV the
same with Cb/Cr pairs at the driver's UV address. Who reads the tiles
settles it as far as software can: not the kernel drivers (h26xdec.ko
and kflow_videodec never convert or dump a picture; the LCD300, OSG,
encoders and JPEG take no such format) but the VPE -- kflow_vpe turns
buffer type 0x13 into kdrv_vpe's "420HEVC", hardware source format 7
(`0x008` [12:10]); it is given the base, the background size (64-aligned:
kflow_videodec refuses other H.265 sizes; kdrv_vpe's alignment table
wants a height that is a multiple of 4 for this format) and crops at even
x / y, and works out the addresses itself. NA51068's VPE321 has the same
type (6). So the byte order inside a tile is in no driver: it is the
model's (approximate), and the VPE model reads formats 7 / 6 back the
same way, so the vendor firmware's single-channel view goes through the
tiles as on the hardware.

The H.265 data the bitstream table points at (512 KiB pieces from the
first slice) ends at AD's `0x0EC` (eced_max_dec_len), on both chips.

#### The register image checked against the bitstream

The hardware parses slice headers and data itself; software gives it the
words it derives from the same bitstream. With `check` (on by default;
not on NA51090) the model parses each job's access unit itself
(`nvt-h26xdec-check.c`: parameter sets, the first slice header), keeps
each stream's decoded pictures (their buffers, POC, marking) and checks:

| Codec | Words | Kind |
|---|---|---|
| H.264 | `0x1004` size, `0x100C` sequence, `0x1010` / `0x1014` picture words (the fields of open_h26xdec's `docs/h26xdec.md`), `0x1008` line offsets against the width, `0x1030` the descriptor's length, `0x180C` from the list block | exact |
| H.264 | `0x101C` / `0x1020` top / bottom POC (8.2.1, types 0, 1, 2; MMCO 5) | exact |
| H.264 | the reference table `0x1024` and lists `0x1028`: each active entry of lists 0 / 1 (initialisation 8.2.4.2, modification 8.2.4.3; marking 8.2.5: sliding window, MMCO 1..6, long-term) names the table entry with that picture's POC word (top POC in bits 15:0, bottom in 31:16, as the vendor h26xdec.ko's `H264DecModifyDPBFrmBuf` packs them; the entry's first word, a frame number there, is not looked at; open_h26xdec before its fix writes top and bottom as words 0 and 1, which passes too), Y / UV / co-located buffers and long-term bit | exact (both layouts) |
| H.264 | `0x1018` the 224-byte scaling matrix, when the SPS or PPS has one (fall-back rules A / B, defaults) | the coded (zig-zag) order is the driver's reading, unverified |
| H.265 | `0x004`..`0x018`, `0x088`, `0x0F4`, `0x0FC`, tile boundaries (low bits in AD and BIN, bit 8 of the rows, bit 9 on NA51103), `0x0D0` (slice address length, the slice's RPS sizes, inter-RPS `NumDeltaPocs`, long-term counts), `0x0D4` | exact (the fields of `docs/h26xdec-h265.md`; NA51068's `0x010` [31:30] not looked at) |
| H.265 | BIN `0x08C` POC (8.3.1); the picture table `0x098` and lists `0x09C`: RefPicListTemp0 / 1 of the RPS (8.3.2, inter-RPS prediction, long-term by LSB or full POC) over 16 slots, each slot's table entry with that picture's POC, MV, Y, UV; the long-term and POC ≤ current flags | exact |
| H.265 | BIN `0x0C4` the 1000-byte scaling table, when scaling lists are on (PPS, SPS or default lists, DC values) | the coded order is the driver's reading, unverified |
| Both | the picture is not written over one of its references | exact |

A job whose image the bitstream contradicts fails as the drivers see a
failed picture: H.264 with `0x103C` bit 2 (error) and not bit 0 (done),
`0x1098` = `0x80000000 | offset` of the first word found wrong; H.265
with AD's error register `0x211C` the same. The mismatch is logged
(`-d guest_errors`); the picture is still decoded. Streams are told
apart by their references (the open driver keeps its tables in one
buffer for every channel): a job belongs to the stream that holds the
buffer its list's first entry names as a reference, an IDR (H.265 IDR,
BLA) starts a stream, a picture without references continues the last
one. A stream is checked from its IDR / IRAP on; a `frame_num` gap
without gaps allowed, a field picture or a reference not decoded stops
the reference checks until the next one. Not checked: words the
bitstream does not decide (buffers, SRAM offsets, interrupt enables,
watchdog, the reduced copy, the MC cache word).

The reduced copy is where the driver says, at its line offsets. A
compressed one is HDAL's YUV420 SCE, which the VPE reads as its source
format 3 (`0x008` = `0xC00`): the model stores it as the `nvt-sce.h`
stand-in the capture and the VPE use, each row resampled to
`nvt_sce_line(width)` bytes (480 for 640) -- the driver's line offset.
(Before, the copy was written plain at its width as the stride, past the
driver's UV offset and its buffer; after the VPE began to read format 3
as the stand-in, the NVR's preview tiles of 720p and larger streams came
out as stripes.) A line offset short of the copy is a guest error and
nothing is written.

The VPE (`nvt-engine` with `scaler=on`) does the window work from its
list's registers, at every "next" and at the end of the list (a job, or
one column of one):

- the source at `0x308` (bits 35:32 in `0x30C` [3:0]; size `0x010`,
  14-bit width and height, the width also the line offset, its UV right
  after Y), of which the column `0x800` ([28:16] x, [11:0] width) and
  the processed part's rows (`0x020` [12:0] from, `0x01C` [13:0] high)
  are read: 1920×1080 of the decoder's 1088-line buffer;
- per output r (`0x500 + 0x80 r`, those with bit 0 set; output 0 when
  none is, as in the NVR's lists, 4:2:0), the frame at `0x360 + 8 r`
  (`+0x0C` its size, its UV after its Y; [13:11] its format: 0 packed
  4:2:2, 2 4:2:0 semi-planar, 3 / 4 SCE in the `nvt-sce.h` stand-in, 5
  "420HEVC", 4:2:0 in 16x2 tiles; 4:2:0 pairs Cr first, see "YUV 4:2:0
  chroma order"), the window in it: `+0x50` × `+0x08` at x
  `+0x54` [12:0], y `+0x10` [12:0]; the scaler's input crop within the
  column (`+0x60` / `+0x1C`), the result region (`+0x58` / `+0x14`) and
  a hole (`+0x5C` / `+0x18`) in the window; [18:16] the fill's palette
  entry. The scaled picture goes to the result region, which is where in
  the window it lands: the vendor `kdrv_vpe` scales to the region and
  places it by it (its videoproc pattern: a 960x540 picture at x 960 of a
  1920x1080 window, `0x550` 960, `0x554` width 1920 at x 0, `0x558` x 960
  width 960); `open_kdrv_vpe` scales to the window and leaves the region
  all of it. The model put the picture at the window's x and took the
  region as a mask on it, so the vendor's pattern landed at x 0;
- `0x008` says which: `0xC00` scales a (compressed) reduced copy into a
  preview window, `0x1000` a full picture into the single-channel view (a
  double-click on a tile, which switches the channel to the main
  stream), `0x1C00` an H.265 picture in the decoder's 16x2 tiles (read
  as tiles: a "line" of two rows, 32-byte tiles of 16 bytes of each).
  With bits 12:10 clear, the job fills the window with the
  background colour `0x260` instead. That is how the NVR clears empty
  tiles to black; without it the frames read as all-zero YUV, i.e. green.
  (A 4:2:2 source is format 0 too; the model does not tell it from a
  fill.) `0x008` [5:4] turns it, [27] / [28] flip it, and `0x004` turns
  on sharpening, MRNR, TMNR and the privacy masks: see
  [VPE pixel work](#vpe-pixel-work-nt98332-and-nt98323).

Until now the model read `0x800` [15:0] as the source stride, `0x30C` /
`0x364` as UV addresses ("0: after Y"), masked sizes to 12 bits and did
only output 0, from the list's last registers. The open driver's
`docs/vpe.md` (from `kdrv_vpe`'s `vpe_eng_set_*_buf_reg`) has the layout
above: `0x800` is the column, the line offset is `0x010`'s width, and
`0x30C` / `0x364` are address bits 35:32 that the driver writes 0. The
vendor puts each column of a picture wider than one column in a list
segment of its own, with its column registers and a "next" after it
(`vpe_drv_flow_proc`, `vpe_drv_ll_add_next_cmd`), and links jobs with
"next" too (`vpe_drv_ll_link_blk`). For a single-column job from x 0 —
all the NVR makes — both readings give the same picture.

The destinations are the LCD300's triple-buffered 1280×1024 video frames.

Setting the camera up, once:

1. On the camera's console: log in as root, accept the EULA and set a
   password, which its RTSP uses. Then:
   ```sh
   cli -s .video0.codec h264; cli -s .video0.size 1920x1080
   cli -s .video1.enabled true; cli -s .video1.codec h264; cli -s .video1.size 704x576
   /etc/init.d/S95majestic restart
   printf 'auto eth0\niface eth0 inet static\n    address 192.168.1.20\n    netmask 255.255.255.0\n' \
       > /etc/network/interfaces.d/eth0
   ```
   The sub stream matters: the preview windows decode it. With only a
   main stream larger than the NVR's per-window limit (1280×768), the
   application never feeds the decoder.
2. In the NVR's first-boot wizard, at the channel page: edit channel 1 to
   protocol RTSP, template Custom1, user root, the password, main
   `rtsp://192.168.1.20:554/stream=0`, sub `…/stream=1`. Then finish the
   wizard; until it is finished it runs again on every boot and re-adds
   the camera over ONVIF. The NVR's ONVIF client fails `GetStreamUris`
   against majestic, so RTSP is the way.

The camera's tile then shows its live picture.

The XM530 cannot send H.265 (its encoder for that, the Mali VE, is not
modelled), so H.265 is tested with `qemu-boot/fake-ipcam.py` on the host,
looping H.265 files, and QEMU's user networking relaying the camera's
address to it (one `--relay` process per connection). The NVR's channel stays as above:

```sh
python3 qemu-boot/fake-ipcam.py --rtsp 18554 --advertise 192.168.1.20 --fps 25 \
    --file main.hevc --size 1920x1080 --sub-file sub.hevc --sub-size 704x576 &
FLASH=nor.bin LAN=fake bash qemu-boot/run-nt98332.sh
```

The files come from [kvazaar](https://github.com/ultravideo/kvazaar) with
`--gop 0 --period 25 --vps-period 1`. kvazaar writes
`vps_max_sub_layers_minus1` and `sps_max_sub_layers_minus1` as 1, which
the driver does not survive (above): set both to 0 in
`src/encoder_state-bitstream.c` and drop the sub-layer flags and
`reserved_zero_2bits` that `encoder_state_write_bitstream_PTL()` writes
for them.

### NA51103 in AArch32: NT98331 and the V3 NVRs

Xiongmai's newer NA51103 boards never leave AArch32: the General
AHB80N04R-MH-V3 (NT98331; loader `FW98331A`, "331_DRAM1_800_2048Mb",
256 MB of DDR3 on one 16-bit controller) and the NBD80N32RA-KL-V3
(NT98332, `FW98332A`, DDR3 1066). Their loader (LD_VER 03.00.03) unpacks
an ARMv7 U-Boot (`nvt-na51103_a32_nor_defconfig`, at `0xE000000`) and
jumps to it in secure SVC; there is no BL31 and no PSCI, and the kernel is
an ARMv7 4.19.148. The blocks are at `0xF0000000`, the GIC at
`0xFFF01000`.

- **`aarch32=`** (`auto`, the default; `on`, `off`): the machine runs the
  firmware on Cortex-A7s in the A53s' places -- QEMU cannot run an A53 in
  AArch32 under TCG -- given the A53's ARMv8-A AArch32 ID registers and
  instructions (Xiongmai's user space is built `-march=armv8-a`: on a plain
  A7 its App and tools died with SIGILL), the first from reset at 0 in
  secure SVC, the second
  off. The peripherals are also at `0xF0000000`, and the mask ROM model
  runs the loader on the first core; there is no boot core apart and no
  warm reset. `auto` turns it on when the flash's tree names an `_a32`
  U-Boot (`/nvt_info/NVT_CFG_UBOOT_CFG`), or with `-kernel` when the image
  is an ARM zImage or an ARM uImage. The cores keep the A53's CPUECTLR
  and friends (the firmware sets SMPEN), and L2CTLR counts the two. Only
  the NA51103 machines have the property (`nt98633` does not).
- **Two MACs.** The second, `eth1@f0450000` (SPI 11), is the
  AHB80N04R-MH-V3's, with the embedded PHY (its analog block,
  `phy@f0443800`, is in the first MAC's window); both are `nvt-eqos`,
  their MII PHY at MDIO address 1. `-nic` goes to MAC 0 and a second one
  to MAC 1, except when the board's tree has MAC 1 alone: then the first
  `-nic` is MAC 1's. OpenIPC's nt98331 U-Boot (u-boot#262) gets a `dhcp`
  lease and `ping`s the host through it.
- **`nt98331`** is an alias of `nt98332`: the same die, the board's tree
  sizes the DRAM.
- **The tree in the loader.** These loaders carry the board's tree
  LZMA-packed, a `BCL1` tag and then a bare `.lzma` stream at loader
  `+0xD904` (the loader unpacks it with the ROM's `lzma_inflate`, "tmp_size
  ..., require: 0xF6C0" in its log is that call). The stand-in
  (`loader=off`) looks for it there after the SDK's `0x10000`, the
  `XMFDT32G` tag and a plain tree in the loader.
- **Through the real loader** an intact U-Boot (OpenIPC's ARMv7 nt98331
  build, put in the dump's first 256 KiB) reaches its prompt: the loader's
  own LZMA decoder takes about 30 s under TCG to unpack it.
- **The AHB80N04R-MH-V3's U-Boot is whole.** Its LZMA stream at
  `0x10000` runs 152 KiB and decodes to all `0x669E8` bytes; Xiongmai's
  1 KiB HWID block (`d2d4…`, `a5` fill) is past it, at flash `0x3FC00`
  (`boot` + `0x2FC00`). A first copy of that dump had the block at flash
  `0x2FC00`, over U-Boot (whose stream then went bad after `0x4A370`
  bytes): a bad dump, replaced. The NBD80N32RA-KL-V3 dump had the same
  fault and was replaced too: in the new one U-Boot's stream decodes whole
  (`0x66858` bytes, ending at flash `0x3601D`) and the HWID block is at
  flash `0x3FC00`, where XmServices_Mgr decrypts it ("ID(Encr): 0x0217
  (NBD80N32RA-KL-V3)", "DSP chip: NT98332(5)").
- **The vendor kernel** boots with `-kernel` (the uImage's zImage from the
  romfs), the loader's tree as `-dtb` with `xm_bootargs`' `XmUart:0`, and
  the U-Boot's bootargs: root on `mtdblock2`, both CPUs come up ("smp:
  Brought up 1 node, 2 CPUs") and the XM application starts. Its SMP code
  writes the secondary entry to each core's `cpu-release-addr`
  (TOP+0x1200) and then raises `pen_release`, an IPI and SEV; with
  `-kernel` the second core waits in QEMU's pen on that address, its GIC
  CPU interface on. From flash it stays off: the loader starts it
  ("bl_core2_reset", after writing `0xFF80000` to TOP+0x1204) through a
  register that is not known yet.

### Xiongmai's board chips

The chips the open Xiongmai drivers (opennovatek `drivers/na51103`:
`XmE2prom`, `XmPse`, `XmLT8612C`, `XmEs8310`, `XmRtc`, `XmDs18b20`;
`docs/board-peripherals.md` there) talk to. Most sit on GPIO-bit-banged
I2C (`XmGpioI2c`, the ES8310's i2c-algo-bit): QEMU's bitbang I2C bridge on
two `nvt-gpio` pins listed in its `pull-up` property. Those pins are open
drain: released (an input), the pin's `out` line is high and its pad reads
high until the bus pulls it low; driven, it is an output 0.

| Pins / bus | Chip | QOM type |
|---|---|---|
| P_GPIO20 / 21 | AT24C08, 0x50..0x53 | `at24c08` |
| P_GPIO8 / 9 | ES8310, 0x10 | `es8310` |
| P_GPIO8 / 9 | LT8619C 0x32 + NVP6201 0x33 | `lt8619c`, `nvp6201` |
| P_GPIO8 / 9 | IP808AR / TME7628R, 0x74 | `ip808ar`, `tme7628r` |
| E_GPIO13 | DS18B20 (1-Wire) | `ds18b20` |
| nvt-i2c `ext-rtc-bus` (2) | BM8563 0x51 / RSM4337 0x68 | `pcf8563` / `rsm4337` |

The chips' reset pins are wired to the GPIOs their drivers pulse, with
board pull-ups (a chip runs until its pin is driven low): J_GPIO3 the PSE
(XmPse `g_aRest`), P_GPIO2 the LT8619C and E_GPIO12 the NVP6201
(XmLT8612C), P_GPIO26 the AHD receiver (XmVideo `g_aResetGpio`). While
its pin is low a chip does not acknowledge its address and its registers
go back to their power-on values.

The RSM4337 (`rsm4337`) follows the DS1337 data sheet: BCD time with a
12 / 24-hour bit and a century bit, a day register of its own advancing at
midnight, two alarms with mask bits and DY/DT setting A1F / A2F (GPIO
outputs INTA, SQW/INTB per INTCN / A1IE / A2IE), control 0x18 at power-on,
EOSC stopping the clock and setting OSF, the time read through a buffer
latched at START / STOP / pointer wrap. `battery=off` starts it as at its
first power-up (OSF set, 2000-01-01).

Which board has which, from its firmware and its owner: both load
`XmE2prom.ko g_aSCL=2,20 g_aSDA=2,21` (`/usr/etc/loadpublic`), but neither
fits an EEPROM (the module finds none; the HWID is in the SPI NOR, as on
NT98323 above); the NVR loads
`XmEs8310.ko`, the DVR ships it unloaded; `XmPse.ko` is only in the DVR's
firmware (and the open drivers' README calls the board a PoE DVR);
`XmLT8612C.ko` and `XmDs18b20.ko` ship on both and nothing loads them;
`XmRtc.ko g_I2C=2` is commented out on both. So:

| Option | Values | AHB80N04R-MH-V3 | NBD80N32RA-KL-V3 |
|---|---|---|---|
| `board=` | `ahb80n04r-mh-v3`, `nbd80n32ra-kl-v3`, `none`, `auto` | | |
| `eeprom=` | `on`, `off` (experiments) | off | off |
| `es8310=` | `on`, `off` | off | on |
| `pse=` | `ip808ar`, `tme7628r`, `none` | `ip808ar` | none |
| `hdmi-rx=` | `on`, `off` | off | off |
| `ds18b20=` | `on`, `off` | off | off |
| `ext-rtc=` | `bm8563`, `rsm4337`, `none` (bus `ext-rtc-bus=`, default 2) | none | none |
| `eeprom-file=` | a 1 KiB image | synthetic | synthetic |

`board=auto` (the default) goes by the tree (`-dtb`, or the flash's): the
DVR's routes the 27 MHz extclk out for its AHD receiver
(`/top@f0010000/extclk` pinmux non-zero), the NVR's does not. Without a
tree there is no board and no chip unless an option asks for it.

- `at24c08`: as on NT98323 above (the synthetic licence block passes
  libXMcrypto's checks).
- `ip808ar`: register 0x00 bit 6 pages; page 1 0x01 system mode (property
  `mode`, default 1 manual), 0x03-04 revision 0x808A, 0x90+p state (0 off,
  4 detecting, 15 powered), 0x98+p control; page 0 current / voltage drop
  / temperature per port and the 52 V supply. A port is powered when on
  (auto mode: always) and `pd-ports` (default port 0) has a powered device
  on it, drawing `pd-ma` (120 mA). `tme7628r`: revision 0xD0 at 0x2C,
  modes at 0x1F, detection / class per port, power good, measurements in
  its units.
- `lt8619c`: banks by 0xFF; chip ID 0x16 0x04 at bank 0x60; the EDID port
  at bank 0x80 0x90 does not advance; 0xA3 = 0x77 loads the HDCP keys at
  once (0xC0 bit 3). `-global lt8619c.input=on` puts a 1080p60 HDMI
  source on it (TMDS clock, PLL lock, AVI, measured timing); otherwise no
  clock. `nvp6201`: banked storage.
- `ds18b20`: times the master's low pulses on the virtual clock: a reset
  is 480 us or more, a write 0 45 us or more (halfway between the 6 and
  60 us a master means: the 10 us or more its code takes around each
  edge under TCG adds to both). It answers presence and read-0 slots by
  pulling the line, held until the master samples it (`sample-hold`: the
  board wires `nvt-gpio`'s `read` strobe of the pin's bank, high around
  each read of its DATA word, so a master that is slow or descheduled
  still finds the pulse) or its next falling edge. Skip / Read / Match
  ROM, Convert T (at once), Read / Write Scratchpad with CRC; +85 degC
  until the first conversion, then `millicelsius` (25000).
  Without `-icount` the virtual clock is the host's, so a vCPU thread
  descheduled inside a slot stretches its pulse. With `sched=auto` (on
  unless `-icount` or qtest) the model reads that thread's run-queue wait
  from `/proc` (schedstat `run_delay`) and takes it off the pulse; a
  write pulse that had such a wait and is still short may be a 0 whose
  `udelay()` was cut short by the jump of the clock, so the recovery after
  it decides (a 1's is the long part of its slot). Stalls it cannot see
  (the vCPU waiting for QEMU's lock while the main loop is descheduled:
  milliseconds on a loaded host) can stretch a slot past 480 us; in the
  middle of a transaction such a low is left open until the master shows
  what it was. While the sensor replies, a sample within 30 us of letting
  go is a read slot's, a later one a reset's presence check (the
  presence pulse starts then, just before the read: the `read` strobe
  rises before the DATA word is read and falls after); otherwise any
  sample is a presence check; a next slot within 300 us makes it a write
  slot, its recovery giving the bit. A write 1 stretched past 45 us still
  reads as a 0, which the scratchpad's CRC catches (XmDs18b20 reads it up
  to three times). On a host running twice as many busy loops as it has
  CPUs, nt98331 read 96-97 of 100 scratchpads at the first try (the
  model before: 16-28) and the stock driver 150 of 150 temperatures, twice.
  `sched-file` stands in for `/proc`
  (the qtest), `trace=on` logs every pulse and decision.
- `es8310`, `pcf8563`: the RV11xx boards' models (`hw/audio/rk-es8311.c`,
  `hw/rtc/rk-pcf8563.c`), built for NOVATEK too.

`qemu/tests/test-nvt-board-chips.py` drives every chip the way the drivers
do (bit-banged through the GPIO registers, the 1-Wire slots on
`clock_step`, and with the master's thread descheduled through
`sched-file`), and NT98323's.

### VPE pixel work (NT98332 and NT98323)

NA51103's VPE (`scaler=on`) and NA51068's VPE321 (`work=vpe321`) share
the register layout of their pre-scaler blocks (`0x130..0x27C`,
`0xA00..`), and the model (`hw/misc/nvt-vpe-pix.c.inc`) does them the
same way: each job (each column of one) reads the part of the source it
processes into Y, Cb and Cr planes at full resolution (a pair's chroma
repeated over its pixels), runs the blocks on it, and the scaler then
samples it for every output, an output pair's chroma from its even
pixel (VPE321: Cb from the even, Cr from the odd one).

Novatek's algorithms are not documented. What the drivers program is
modelled in two kinds:

| Block | Registers | Kind | The model |
|---|---|---|---|
| Rotation, flips | `0x008` [5:4] (2 clockwise, 3 counter-clockwise), [27] V, [28] H | exact | Both engines see the whole source turned and flipped, and the processed rows (`0x020`, `0x01C`), the columns (`0x800`, VPE321 `0x800 + 0x20 k`) and the crops are in that picture: vpe321_drv computes them so, and NA51103's kdrv_vpe (`vpe_eng_column_sca_config`) gives an H flip's crop x as W − (x + w), a V flip's y as H − (y + h), a turned crop in the turned picture, and plans the columns there left to right (`vpe_eng_get_in_column_info`), so a flipped job of several columns is the mirror of the whole window. 1 is logged and ignored. |
| Privacy masks | `0x004` [15:8], `0xA00` mosaic block w / h, `0xA08 + 0x24 k` window, four lines at `+4 + 8 j` ([15:0] a, [31:16] b, `+8` [29:0] c, signed) | exact (in the engine picture's coordinates) | A pixel is inside when its four lines, taken at the pixel's centre (2(ax + by + c) + a + b), all have the same sign: NA51103's kflow orders the corners clockwise, NA51068's vendor kflow counter-clockwise; either way a rectangle (x0, y0)..(x1, y1) covers [x0, x1) × [y0, y1). Area [9:8]: 0 inside, 1 outside, 2 the outline (inside pixels next to an outside one). [6:4] the palette entry, or with [1:0] (VPE321's `mask_did`) a mosaic: the mean of the block (grid from the picture's origin, the block's pixels within the job), rounded. Alpha [24:16]: 256 − alpha (kdrv_vpe writes `256 - alpha`; NA51068's vendor kflow_vpe hands vpe321_drv `256 - alpha`, recorded under the stock 4.9 stack); out = (m·α + p·(256 − α) + 128) / 256. Window 0 first; the first window that hits a pixel paints it. Coordinates: the engine's turned / flipped picture's. The per-line "outside" bits are not used. |
| Bitmap masks (VPE321) | `0x004` [6] the default bitmap, `0xA00` [2:1] its method (`mask_bitmap_did`), [4:3] `bitmap_step`; `0xA04` the map's width / height in entries; `0x338` the map; a window's [3:2] (`mask_bitmap`: 1 HIT_PAL, 2 HIT_MAP) | approximate (register use exact, the map's format the model's) | kflow_vpe's `mask_data_transform_process` programs these (step 0..3 for a ratio of the processed width to the map's of ≤ 2, 4, 8, 16), so an entry covers a 2^(1 + step) square. The model reads the map as 2 bits an entry, 16 to a little-endian word, rows of width / 4 bytes (the MD maps' layout; kflow wants the width a multiple of 16): 0 not hit, 1..3 hit. A window with HIT_PAL masks only its hit pixels, in its own colour (or mosaic); HIT_MAP in the palette entry the map gives. The default bitmap de-identifies the hit pixels no window took: method 0 the entry's palette colour, 1 mosaic, opaque. |
| TMNR reference | `0x008` [2] read (unless `0x238` [0]), [0] write; NA51103 `0x310` / `0x318`, VPE321 `0x308` / `0x30C`; `0x018` write size; `0x804` reference x ([12:0] read, [28:16] write), `0x020` [28:16] / `0x024` read / write y; the write crop (NA51103 `0x808` with [31], VPE321 column `+8`) | exact | The reference picture is the source's size and format on NA51103 (the flow's reference is the previous source), `0x014`'s size in the format `0x008` [15:13] (4 4:2:0) on VPE321; the filtered part goes to the reference-write picture. |
| TMNR filter | `0x170` [0] Y, [1] chroma, [3] centre weight zero (2D), [7:6] blur; `0x174` k1 / k2 (Y, C); `0x17C` 3D / 2D strengths; `0x200` / `0x224` [7:0] | approximate | Each pixel moves toward the reference's by s / (s + 16) of the difference (s the 3D strength: 8 a third, 16 half) times the motion factor (1 up to k1, 0 from k2) times the 3D LUT's weight (below); then toward the mean of its 3×3 neighbours within the 2D LUT's first threshold plus its noise level / 8 by the 2D strength the same way (the centre left out of Y's mean with [3]). Y's difference is taken on 3×3 means with a blur strength. |
| TMNR noise model, 3D LUT | `0x180 + 8 b` y_channel[b].std [31:16], `0x1C0` / `0x1E0 + 4 b` cb / cr std; `0x20C` lut_y_3d1_th, `0x218` lut_y_3d2_th, `0x230` lut_c_3d_th | approximate | A pixel's difference is taken in units of its band's (value >> 5) noise std: d · 64 / std (no model when 0), for the motion factor and the LUT. The LUT: thresholds `0x20C` (bytes) on that, weights `0x218` (Y) / `0x230` (chroma), linear between the points, the first weight 1. Base / coefficients and the chroma means are not used. |
| TMNR dithering | `0x178` [4], [7:5] / [10:8] / [13:11] Y / Cb / Cr bits; seeds `0x228` / `0x22C` (Y odd / even rows), `0x23C` (chroma) | approximate | The 3D blend is rounded with random fractions in its lowest bits (a 32-bit xorshift from each seed) instead of truncated: a result differs by at most 1, the same seeds give the same picture. |
| TMNR false-colour suppression | `0x234` [0], [7:4] strength, [15:8] threshold | approximate | Where Y's edge (\|dx\| + \|dy\| of the centred differences) is above the threshold, Cb and Cr move toward 128 by strength / 16. |
| TMNR motion buffers | NA51103 `0x320` / `0x328`, VPE321 `0x314` / `0x318` (read / write) | approximate (the layout follows the drivers' sizes) | 32 bytes per band of 8 rows (the drivers size them ⌈h / 8⌉ · 32 a column; VPE321 column k at k · that), a bit per 8x8 block, LSB first: written set where the block's mean normalised Y difference is above k1; a block set in the buffer read (the previous frame's) takes half the 3D weight. |
| Sharpening | `0x240..0x25C` | approximate | Unsharp mask on Y: d = pixel − 3×3 binomial blur, cut by `coring_th` + noise curve(level) · `noise_level` / 256; edge weight w = (\|dx\| + \|dy\| − `edge_weight_th`) · `edge_weight_gain` / 64, clamped to 0..255; strength from `flat_sharp_str` (w 0) to the edge strengths (`str1` blending to `str2` as w grows); the pixel moves by d · strength / 8, at most `bright_halo_clip` up and `dark_halo_clip` down. `blend_inv_gamma`, the weight source and the tune-out output are not modelled. |
| MRNR | `0x130` / `0x138` [25:16], `0x140..0x14F`, `0x168` | approximate | Y: each pixel moves toward the mean of itself and its 8 neighbours at distance 1 that differ by at most the threshold of its level (byte [pixel >> 5] of `0x140..0x147`, / 4) by `0x168` [3:0] / 15; then at distance 2 with `0x148..0x14F` and [7:4]. Cb / Cr: distance 1, the edge-detection thresholds / 4, [23:20]. The luma edge-detection tables are not used. |
| Edge smoothing (VPE321) | `0x004` [1], `0x3D0..0x3D8` | approximate | Gradients across the four directions; the largest is the edge energy. Below `edeng_th_lo`, or with less than `edi_th` between the largest and smallest, the pixel stays; else it moves by ew / 32 (`ew_lo` + (energy − lo) · `ew_slope` / 8, at most `ew_hi`) toward the 5-tap [fa fb fc fb fa] / 16 along the smallest gradient, the edge. A straight horizontal, vertical or diagonal edge is left as it is, a staircase is smoothed. vpe321_drv (as the vendor's) writes these registers only with sharpening on. |
| Pipe order (VPE321) | `0x3C0` [3:0] sharpening, [11:8] MRNR, [19:16] TMNR | exact | The blocks run in the order of their positions; 15 (`PIPE_NULL`) takes a block out. Edge smoothing runs first, the masks last. NA51103 always runs MRNR, TMNR, sharpening. |
| Range conversion | `0x008` [21:20] the source, an output's control [9:8] | approximate | 2: full to limited range (Y 16 + 219/255, chroma 16 + 224/255, rounded), 3 back; the source's before the blocks, an output's on its scaled pixels (not the background). With MRNR on, vpe321_drv converts the source to TV range and every output back (the vendor's), which costs a bit of precision. |

VPE321's motion detection (`0x004` [5]) follows kflow_vpe's programming
(`md_data_transform_process`, `md_main_job_process`, the open
`kflow_vpe`; under this model's engine trace the stock kflow_vpe 1.1.19 +
vpe321_drv and the open ones write the same MD lists): windows of 16 or 32 (`0x280` [31]), `md_win_width_num`
(`0x024` [23:16]) across, `md_win_y_num` (`0x028` [23:16]) rows from
`md_win_y`; column k holds `md_win_x_num` of them from `md_win_x`
(`0x80C + 0x20 k`). Exact: the register use, the maps' layout as the
vendor's kflow and library read them (per column a block of 32 bytes ×
rows, column c at c · 32 · rows, 2 bits a window, 16 to a little-endian
word; the event map at `0x324`, a copy at `0x328` with
`md_evt_duplicate` 2; the level map `0x334`, a window's level 0..3
picking `md_lv[l]` at `0x28C + 0x10 l`), the event bits' polarity (1:
no event; the vendor's `vendor_md_get_result` inverts the bit), window row
r in row slot r + 1 (both vendor readers take row r from min(r + 1,
rows − 1)), and the status bits `0x400` [8] tamper / [9] scene change.
Approximate (the model's): the statistics buffer (`0x32C` read, `0x330`
written; 32 bytes a window: a tag, the background's mean luma and
texture × 16) and the tests: first frame or `md_clr` (`0x008` [23]; the
vendor's vpe321_drv never writes it, a traced kflow `PARAM_RST` included)
learns, no event; a difference event when |m − mean| · 4 >
`lum_diff_th` or the texture changed by more than `tex_diff_th` / 4
where textured (`tex_th`); a learning event when |m − mean| · 4 >
`gm_md2_th`; the background learns on `md2_upd_on` jobs by `alpha` /
32768 (`one_min_alpha` the rest); tamper when more than
`md_tamper_edg_th` % of the windows lost their texture (type 0) or
`md_tamper_avg_th` % are darker than `md_tamper_avg_tex` (type 1); a
scene change when more than `md_scene_change_th` % have a difference
event.

The tile formats: NA51103's 16×2 H.265 source (format 7) and output
("420HEVC", 5) are read and written as the decoder's tiles, VPE321's
macroblock-scan sources and copies in their layout (see the VPE321
section). Not modelled: the TMNR noise estimate and its info buffer,
small-vibration suppression, residue avoidance, the noise model's base
and coefficients.
Pattern images (NA51103's `SET_PATTERN_IMAGE` / `_SEL`) are kflow's: it
swaps the job's source, the engine sees an ordinary job. Holes (PIP) are
the result region's hole, left unwritten, as before.

Tests: `test-novatek.py` checks each block on both chips (rotations,
flips and masks against host-side pictures, a flipped job of two
columns; TMNR toward the reference
by strength and not where the picture moved, its reference write, the
noise model, the LUT, dithering, false colour, the motion buffers;
tiled sources and outputs; VPE321's bitmap masks and motion detection;
sharpening monotonic in strength with flat parts kept; MRNR; edge
smoothing; the pipe's null mode; range conversion). In the guest,
opennovatek's `vpe_selftest pixels=1` and `vpe321_selftest pixels=2`
put the same through the open kdrv drivers.

### Capture and deinterlace pixel work (NT98331 and NT98323)

The capture (`nvt-vcap316`, NA51103 and `na51068=on`) and the
deinterlacer (`nvt-engine` `work=dei`: NA51103's DEI and NA51068's DEI321,
one register file) do the pixel work their drivers program. Geometry --
what goes where, which registers say so -- follows the drivers (OpenIPC
opennovatek `docs/vcap316-hw.md`, `docs/vcap316-68.md`, `docs/dei.md`,
`docs/dei321.md`); Novatek's filters and the MD algorithm are not
documented, so those are approximations of what the parameters name.

| Block | Registers | Kind | The model |
|---|---|---|---|
| VI timing | `VI_CH_CFG` [4], `VI_CH_SIZE` | exact (the rate) | A channel's frame rate is its input standard's: interlaced 240 / 480 lines a field NTSC (30 frames, 60 fields), 288 / 576 PAL (25 / 50); else the AHD camera's format (the receiver's: NVP6158 `format` 0x?0 30, 0x?1 25; TP2830 25), else the `fps` property (25). An interlaced channel captures a field at a time: field 0's lines at its field period (to `ADDR0`), field 1 and the frame end at the next (to `ADDR1`); a path whose `ADDR1` is `ADDR0` takes field 0 only. Each channel has its own clock. |
| VI pre-scale | `VI_CH_CFG` [17:16], [18] | exact | The camera is the wider picture: 1 a 2:1 average, 2 a 2:1 skip, 3 a 4:1 skip, DS2 a further 2:1 skip. |
| Source crop | `+0x68` / `+0x6C` a path (NA51068 `+0xA8`) | exact | x, y, width, height in the VI's picture, field lines when interlaced; 0 sizes (a list that never set them): the picture from the origin. |
| Privacy masks | `+0x28 + 8 w` (8 windows, NA51068 16) | exact | MASK_X [11:0] / [27:16] x start / end, [14:12] palette colour; MASK_Y [11:0] / [27:16] y start / end (field lines), [14:12] alpha, [31:28] the paths. In the source's coordinates, before the scaler, window 0 first; an x end of 0 is no window. Alpha 0..7 is 0, 25, 37.5, 50, 62.5, 75, 87.5, 100 % of the colour: out = (src (8 − a) + colour a + 4) / 8 for a = 0, 2, 3 .. 8 eighths, on Y, Cb and Cr. |
| Scaler geometry | `SD_OUT` (`+0x08` a path), `SD_STEP`, SUBCH bit 0 | exact | The crop scaled to `SD_OUT` (bypassed by SUBCH bit 0 or an `SD_OUT` of 0); output pixel x samples the crop at x · step / 4096 (4.12, `SD_STEP` [15:0] / [31:16]; 0: (src − 1) · 4096 / (out − 1)). |
| Scaler filter | `SD_HCOEF` / `SD_VCOEF` | approximate | The symmetric 7-tap c0 c1 c2 c3 c2 c1 c0 of the rule's coefficients (10-bit signed, normalised by their sum), then linear interpolation between the two nearest filtered samples. `SD_CTRL` (algorithms, map select, phase), `SD_DIV` and `SD_AVG` are not used. Chroma is scaled at full resolution, a pair's from its even pixel. |
| Target crop, border, DMA | `TC_X` / `TC_Y`, `EXT_V` / `EXT_H`, `DMA_*` | exact | The target crop of the scaled picture, the palette border around it, `DMA_W` pixels a line (YUV422 UYVY, or YUV420 with a row of chroma pairs, Cr first, from each field's even luma rows), `DMA_SKIP` after each line. |
| Range conversion | `TC_Y` [31:30] | approximate | 2: to 16..235 (chroma 16..240), 3: back to 0..255, on the picture (not the border). |
| MD: what is computed | `+0x138` / `+0x13C` region, `0x14C` output mode, LVL / EVT / GAU (`+0x1F0..+0x1FC`) | exact | Per MB of the region, at its LVL level (2 bits a MB, 64-byte rows), on the field the output mode picks (3: every second frame): EVT bit 1 the frame-difference event, bit 0 the learning (background model) event, active low (0 the event, 1 none: the vendor's `vendor_md_get_result()` -- libvendor_cv, statically in NA51103's App and NA51068's Sofia -- returns `~(byte >> (md_type + 2 (x & 3))) & 1` of the 64-byte rows); the GAU trailer word counts MD frames; `0x643C` restarts (no previous frame, new models). Scene change: STATUS1 bit 17, `0x6628`; tamper: STATUS1 bit 18, `0x662C`. |
| MD: difference events | `+0x140` DxDy, `+0x144` [11:8] time period, the level's GM_MD2 (`+0xC` [17:6]) | approximate | Every period-th MD frame (0 as 1; vcap_md.c's default 10), the MB's mean absolute difference from the MD frame of the update before, × 16 (sum · DxDy / 512), above GM_MD2 ("md threshold for difference base"); the bits hold in between. The SDK names these; the measure is the model's. |
| MD: learning events | `+0x140` [30:16] TBG, the level's alpha / one minus alpha, model update, TB, sigma, TG, prune, luma / texture thresholds, texture ratio, init weight | approximate | The parameters are those of Zivkovic's adaptive Gaussian mixture, as the SDK's `vcap_md.h` describes them (TB / TG "the threshold on the squared Mahalanobis distance", sigma "the initial standard deviation for the newly generated components", prune "−(alpha · CT) · 8191 / 256", TBG 29490 = 0.9 in Q15): per MB, up to three Gaussians of its mean luma in GAU (32 bytes: components' weight Q15, mean · 16, variance · 16; the texture model; counts). A component decays by one minus alpha and loses prune / 32; the first within TG of the sample takes it (+ alpha, mean and variance move by alpha / weight); the sample is background when a component it is within TB of comes before the weights reach TBG; no taker starts a component (the initial weight, variance sigma², replacing the lightest); variances stay in [4, 5 sigma²]. Foreground when not background and at least the luma threshold from the nearest background mean, or by the texture test (differs by more than the texture difference, the larger above the texture threshold, min · 128 < ratio · max). Model update set: a foreground MB's models do not learn. More foreground MBs than the scene-change share (/ 256): every model starts again. The arithmetic (fixed point, component count, the variance limits) is the model's. |
| Tamper | `+0x144` [16] type, `+0x148` thresholds | approximate | Intensity-based: the MBs whose mean Y is under the average threshold ([23:16], "Y value less than"); edge-based: those whose edge strength -- the luma differences between the MB's mean and its right and lower neighbours' -- is under the edge threshold ([7:0], "edge strength"); tamper when they are at least the window threshold ([31:24] / [15:8]) in 128ths of the region (over 128: off, as the SDK says). The camera's ramp has edges (16 + 16 a 16-pixel MB; the default threshold 30) and light, so nothing fires by default; a covered camera (`cover`, black) fires both types, a fogged one (`fog`, flat Y 0x80) the edge type. What the hardware measures inside a window is not known. |
| VI ports, time slots | `VI_CTRL` [2:0] TDM, NA51068 `0x647C` port-1 bits | exact (the mapping) | Bypass and 4-channel mux: channel 4v + n is slot n of port 0's pad; 2CH_DUALEDGE: 4v port 0 (slot 0, the rising edge), 4v + 2 port 1 latching the falling edge (slot 1) when it runs on its own clock (`0x647C` bits 1, 6; else the rising edge, slot 0, again); 2CH_MUX: 4v / 4v + 2 slots 0 / 1 of port 0; 2CH_2P_BYPASS, 4CH_2P_MUX, the 3-channel mixes: channels 4v + 2 / + 3 from port 1's slots, port 1 reading the pair's other pad with `0x647C` bits 2, 5 (the high byte), else port 0's. The bit meanings are the vendor's `vcap_plat_vi_init` (`plat_na51068.o`): BT.656 sets 1, 5, 6, 1CH_2P_DUP none, BT.1120 2, 5. NA51103's input mux (`0x6208`) is not modelled: port 1 on its own clock, BT.1120 with its high byte. |
| BT.1120 pairs | `VI_CH_CFG` [2:0] 1 / 7, TOP `0xC0` 2..4 | exact (the routing) | TOP's BT.1120 values put port 0 on the pair's first pad (XCAP 0 + 1 for VI 0 / 1, 2 + 3 for VI 2 / 3); a BT.1120 channel needs the high byte (NA51068: `0x647C` bits 2, 5; else black). The AHD receivers send BT.656, so with them a BT.1120 channel is black; without a receiver link it is the channel's pattern. |
| DEI geometry | `0x008` [3:2] / [5:4] / [8], `0x110..0x13C`, `0x150 + 4 n` (NA51103 bits 35:32 at `0x1D0 + 4 n`) | exact | Fields from the top / bottom addresses (type 0 two planes, 1 interleaved lines), window x and y (field rows) in the buffer's width; destination row 2k the top field's row k, 2k + 1 the bottom's; 4:2:2 raster, or 4:2:0 (the chroma pairs, Cr first, from the even rows at buffer w · h); channels 0 / 1 (`0x004` [3] / [4]); the read / write references at their own windows. Compressed and MB destinations are not drawn. |
| DEI: weave / bob / motion-adaptive | `0x004` [1] / [2], `0x0A4`, `0x0A8`, `0x0B4` | approximate | Weave without spatial or temporal DI, with all static (`0x0A4` [17]) or with no detector ([9:0]) on; bob with all motion ([16]); otherwise a bottom pixel moves when its comb, \|b − (u + d) / 2\| − \|u − d\| / 2, exceeds the motion threshold `0x0A8` [23:16] -- with temporal DI and a read reference, when it or the top pixel above differ from the reference's by more (or, with the strong-motion detector [3], the comb exceeds `0x0A8` [15:8]). A moving pixel is interpolated from the top rows: edge-directed (of −1, 0, +1 the closest pair; vertical while its difference is at most the ELA low threshold `0x0B4` [15:8]) with spatial DI, vertical with temporal alone; its pair's chroma vertically. |
| TMNR | `0x004` [0], `0x008` [0], `0x070` | approximate | With a read reference, each byte moves toward the reference's by d · k / (k + 1) · (var − \|d\|) / var while \|d\| < var (Y / Cb / Cr variance, k `0x070` [27:24]); the filtered fields are what is deinterlaced, and with `0x008` [0] they go to the write reference. GMM, PMMB, colour key, FCS, DPR, the motion buffers and the boundary rows are not modelled. |

Tests: `test-nvt-vcap316.py` checks the scaled path against the same
filter computed on the host, the masks (alpha, order, per path, NA51068's
windows past 8), the target crop, the pre-scale and range, the field
timing and the frame rates (PAL, NTSC, the AHD camera's format), and the
MD events frame by frame (difference, learning, ghosts, levels, alpha,
scene change, restart, output mode 3); `test-novatek.py` the capture's
migration (version 1, the subsection while capturing, frames after a
load). `test-novatek.py` deinterlaces on
both chips: weave, motion-adaptive (a progressive picture comes back),
all static, all motion, random fields against the host's version, temporal
DI with a reference, TMNR and its reference write. In the guest,
opennovatek's `vcap_selftest` (scaled and masked frames, MD events from
the moving square, levels) and `dei_selftest` / `di_selftest pixels=1`
put the same through the open drivers.

### AI engines (NA51103)

NA51103's `ai@f0420000` node (`"nvt,kdrv_ai"`) names NUE `0xF0420000`
(0x240, SPI 72), NUE2 `0xF0430000` (0x174, SPI 73) and CNN `0xF0400000`
(0x280, SPI 75); the machine has them on both `nt98331` and `nt98332` as
`nvt-media` engines `ai103-nue`, `ai103-nue2` and `ai103-cnn` (NA51090
has its second VPE at `0xF0420000` and no AI node). What the boards'
kdrv_ai 01.04 shows of them (its register accesses):

- the CNN is NA51089's `cnn_reg.h` datapath, with address bits 35:32 for
  each DMA address (0x240 SAI0, 0x244 SAI4, 0x248 SAI5, 0x24C SAI6, 0x250
  SAI7, 0x254 SAILL, 0x258 SAO0, 0x25C SAO1, 0x260 list base; a list
  fired starts at 0x040 with SAILL's bits, and its next-list and
  next-update commands stay in that 4 GiB) and the DMA disable / idle
  moved to 0x214 (idle bit 16);
- NUE is NA51089's (idle 0x1AC bit 15);
- NUE2 is the NT98533 generation (`nue2_eng_int_reg.h`: 13-bit sizes;
  idle 0x0F0 bit 31). The model runs a job whose input, mean and output
  pictures take at most 256 MiB (3 bytes a pixel each); a bigger one is
  logged and not run.

Lists run as on NA51089 (list address register, control bit 28, list end
status bit 8, a broken list bit 9). The work is `nvt-ai.c`'s NA51103
variants: the CNN follows the rules measured bit-exact on NA51089
silicon (round half away from zero at every stage, `CONV_SHIFT_ACC`, BN's
conv bias in [59:48], the 16-bit saturation after the eltwise-out scale,
the double rounding of 8-bit outputs, a 12-bit leaky slope); NUE2
follows what an NT98332 does, measured byte for byte with
OpenIPC/opennovatek's `tools/nue2_run` (its `docs/ai.md`, "NUE2 on
silicon": random NV12 from 32x16 to 1920x1080, scaled down, up and mixed):

- RGB at the input's size, each chroma sample for its 2x2 pixels, with a
  12-bit matrix (u = U - 128, v = V - 128, signed; each of R, G, B
  clamped to 0..255):
  R = Y + ((12u + 5733v + 2048) >> 12), G = Y + ((-1409u - 2938v + 2048)
  >> 12), B = Y + ((7259u - 26v + 2048) >> 12); outputs 0, 1, 2 are R, G,
  B (the stock face detector's means, `0x060` = `0x67747B`, are
  ImageNet's R, G, B);
- then each plane scaled, rows first (rounded to 8 bits), then columns,
  by the rate registers, not the sizes: `0x048` the down rate (the step's
  integer part less one; x bits 6..0, y 14..8), `0x04C` the step's 16-bit
  fraction (x 15..0, y 31..16), as the vendor's
  `vendor_ais_update_1st_layer_parm` computes them from (in - 1) / (out -
  1); an upscale's axis sets its function bit (24 x, 25 y) and its step is
  the fraction alone. Output o takes p = o x step (16.16), samples p >> 16
  and the next, weight w = (p & 0xFFFF) >> 8: (a(256 - w) + bw + 128) >> 8,
  but at w = 128 the sum halved with its low bit cleared when it is odd;
- then the mean (`0x060` byte n for output n), the optional scale-shift
  at `0x07C` (NA51089's, see above; not measured on NA51103) and the
  signed or unsigned clamp.

Without its function bit an upscale's down rate (-1, so 127) walks off
the input and the silicon's list never ends (open_kdrv_ai's timeout
resets the engine); the model logs it and writes nothing, and ends the
job as it does any job it does not run. These rules
replace the earlier assumptions (B, G, R; NA51089's corner-to-corner
scaling worked out from the sizes; an 8-bit matrix), so under them
pictures differ from what the earlier model gave.
Convolutions sum 32-bit partial products exactly; the stock App's person
detector (75 layers, 3.2 GMAC) takes about 1 s of host time a picture,
its face detector about 0.55 s. With OpenIPC's open_kdrv_ai /
open_kflow_ai and tools/ai_run, both detectors' output tensors were
byte-identical to a numpy implementation of the earlier rules. NUE2's YUV
mode 1 (function register bit 21, what the AHB80N04R-MH-V3's
libvendor_ai sets for its pictures; the NT9832x SDK calls it NV21) reads
V before U. That is the platform's own YUV420: the NT9832x SDK's
`vendor_common.h` defines `HD_VIDEO_PXLFMT_YUV420` as NV21 there (NV12 on
NT98533). The nt98331 / nt98332 machines' capture and VPE hold YUV420 so
too (`yuv420-nv21`, see [YUV 4:2:0 chroma
order](#yuv-420-chroma-order-nv21-on-nt98323-and-nt98332)), so the VPE
copies the App gives NUE2 in mode 1 come with their U and V where it reads
them. `qemu/tests/test-nvt-ai103.py` checks the engines.

For the detectors to look at something, `nvt-vcap316`'s `picture=FILE`
(a P6 PPM, maxval up to 255, comments allowed in its header) replaces
the capture's test pattern on every camera;
with `picture-alt=FILE` (the same size) and `picture-period=N` the
cameras show one for N seconds of virtual time, then the other: people
who come and go:

    -global nvt-vcap316.picture=people.ppm \
    -global nvt-vcap316.picture-alt=empty.ppm -global nvt-vcap316.picture-period=120

The stock AHB80N04R-MH-V3 App runs three networks: the person detector
(pd) every round, the face detector (fd) on a channel where pd found
people, and `face_blur` once on every face fd returns. `face_blur` is the
statically linked vendor face library's face-quality ("clearness")
network, not a privacy blur, and no setting turns it on or off: the App
creates the library's handle with constants (`FdrCreated`: sensitivity
2, the smallest face 364/8192 of the frame's shorter side, the largest
8191/8192, clearness threshold 50), and sensitivity 2 is a score
threshold of 0.5. So `face_blur` runs only on a scene with a frontal face
fd scores 0.5 or more at about 47 pixels or more each way in a 1080-line
frame. The faces of a scene built from OpenCV's `messi5` and
`basketball1` at 600 lines are 50..70 pixels (17..23 at fd's 640x360
input) and pass in no run on NV21 input; `basketball1` alone scaled to
the 1080 lines (its facing man's face about 100 pixels) runs `face_blur`
on every fd run (40 of 40 in two 300 s periods; a colour crop of `messi5`
at 1080 lines between them: fd once, `face_blur` once). With
the models' YUV420 NV12 (the detectors' chroma swapped) a crowd blob
behind Messi scored 0.5 at the smallest size: that was what ran
`face_blur` then, and the App's smart-capture thumbnails of that time
are crops of the crowd.

### Not modelled on NT98332

- VCAP (capture): NT98332 has the `nvt-vcap316` model (as on NT98331,
  every NA51103 map instantiates it), but neither NVR has a capture
  input: NT98332's firmware loads no VCAP driver, and NT98633's never
  reaches the hardware (NT98633 has no VCAP model). The VPE does the fill and the scale (crops, columns,
  outputs, flips, rotation, 16x2 tiles) with approximations of its filters (see
  [VPE pixel work](#vpe-pixel-work-nt98332-and-nt98323)). The OSG
  draws masks, graphics and mosaics on raster (and SCE, through its stand-in) and
  macroblock-scan pictures, graphics turned by its rotation pass,
  the SSCA scales without filters, the AGE copies,
  converts, rotates, fills and blends (no gradients, colour keys or
  dithering), and the DEI deinterlaces (an approximate filter, see
  [Capture and deinterlace pixel work](#capture-and-deinterlace-pixel-work-nt98331-and-nt98323)).
  Their drivers only set
  them up at boot, and live view, the single-channel view, recording and
  playback use none of them.
- The encoder's coding is NA51089's (`nvt-h26x.c`; with x264 / x265 built
  in, real pictures). The firmware never encodes on these boots; the
  qtest's list jobs and its coded pictures (the open driver's headers,
  decoded by ffmpeg) drive it, and opennovatek's selftests on Linux.
- The decoder's own picture formats beyond what is described above.
- A codec or host audio behind the DAIs (recording is silence or the
  `tone-hz` tone, playback goes to `audio-out=` files, at the nominal
  rate); LCD310's contrast enhancement and sharpness, LCD210's
  sharpness.
- The DDR PHY's other trainings (write levelling, read / write eye,
  Vref): their done flags read as set and their results as stored; the
  DRAM itself never fails, whatever the window says.

## YUV 4:2:0 chroma order: NV21 on NT98323 and NT98332

HDAL's `HD_VIDEO_PXLFMT_YUV420` is semi-planar with its chroma pairs **Cr
first (NV21)** on NA51068 and NA51103: the NT9832x SDK's
`vendor_common.h` defines `VENDOR_COMMON_PXLFMT_YUV420_TYPE` as
`VENDOR_YUV420SP_TYPE_NV21`, "it means 'HD_VIDEO_PXLFMT_YUV420' type in
this platform" (NT98533's SDK says NV12 for its own). The models keep
guest memory as the silicon would: each engine with no order of its own
reads and writes Cr at the even byte, Cb at the odd one, behind a
per-device property `yuv420-nv21` that the `nt98321` / `nt98323` and
`nt98331` / `nt98332` machines set (not `nt98633`, NA51090). Engines whose
registers name the order keep doing what the drivers ask. 4:2:2 is Cb Y0
Cr Y1 (UYVY) throughout.

| Engine (model) | Order | Evidence |
|---|---|---|
| H.26x encoder (`nvt-media` venc, `nvt-h26x.c`) | NV12, FUNC_CFG `0x0A0` bit 17 CrCb -- unchanged | SDK `h264enc_api.h` / `h265enc_api.h` `bSrcCbCrIv` "Source CbCr interleave (0 : CbCr, 1 : CrCb)"; the register map's encoder source "YUV420 with UV-pack (NV12 or NV21)". The drivers set it (`SourceCbCrIv` 1, opennovatek `kdrv_venc`), so the encoder reads NV21. |
| JPEG, NA51103 (`nvt-media` jpg) | NV12, CFG `0x04` bit 19 CrCb -- unchanged | NA51089 SDK `jpeg_reg.h`: CFG bit 19 `src_uv_swap`; NA51103's `kdrv_jpg` sets it for encode and decode (`jpeg_enc_uv_swap` / `jpeg_dec_uv_swap` default 1). |
| SSCA, AGE (`nvt-engine`) | as the format says -- unchanged | `420SP_UV` / `420SP_VU`, `Y_UV_420` / `Y_VU_420`. |
| Capture (`nvt-vcap316`) | NV21 | No order bit; its 4:2:0 pictures go to the encoder (bit 17 set), the JPEG codec (bit 19 set) and, through the VPE with no swap, to NUE2 in its NV21 mode (the AHB80N04R-MH-V3 App, every picture) and the display. Its palette (borders, masks) is CrCbY. |
| VPE, VPE321 (`nvt-engine` work=vpe / vpe321) | NV21; `0x008` [24] / [25] / [26] (source / TMNR reference read / write) swap it | `vendor_videoproc.h` `VENDOR_VIDEOPROC_FLAG_UV_SWAP` "uv swap when vproc getting yuv from decoder", which the SDK's `user_playback.c` sets for pictures it pulls from the decoder -- the software JPEG decoder's are CbCr (the vendor's, as opennovatek's `kdrv_jpgdec` keeps it); palette entries `0x260 + 4 n` are CrCbY (`vpe_palette.h`). |
| OSG (`nvt-engine` work=osg) | NV21 on 4:2:0 targets | The drivers program its RGB->YCbCr rows as Y, Cb, Cr (`0x40..0x48`) and the mask colour as Cb / Cr whatever the target; on NV21 pictures the engine puts Cr first. |
| DEI, DEI321 (`nvt-engine` work=dei) | NV21 4:2:0 destinations | Its 4:2:0 output is the encoder's and VPE's source. |
| H.26x decoder (`nvt-h26xdec`, reduced copies and 16x2 tiles included) | NV21 | Bound playback (decoder -> VPE -> LCD310) runs with the VPE's swap bit clear on both stacks (the open `em` does not hand `src_type` to the VPE; the vendor's shows the stock NVR's colour bars right in QEMU on the 573df29 models, which honour that bit), so the decoder writes what the display reads. INFERRED from the platform order, not from the engine's registers. |
| LCD310 (`nvt-lcd300`) channel YUV 4:2:0, write-back 4:2:0 | NV21 | The vendors' flcd300 set no order for format 9; the pictures it shows are the VPE's, which the encoders read as CrCb. |
| JPEG, NA51068 (`nvt-media` jpg68) | NV21 source; decode output NV12 | FTMCP100 codes a pair's first byte as block 5, the second as block 6, with one table, and the vendor programs no order (MCUTIR `0xDD000900`); its source is VPE321's YUV420 MB copy of the capture: INFERRED from the platform order. Decoded pictures stay Cb first: the vendor reports them as its software decoder's (yuv_fmt 8, NV12; that decoder writes CbCr), and the SDK's `user_playback.c` sets the VPE's UV swap for pictures from the decoder. |
| LCD210 | unchanged | Reads UYVY (the write-back's 4:2:2) or planar 4:2:0 (separate Cb / Cr addresses). |
| NUE2 (`nvt-ai`, branch `novatek-npu`) | YUV mode 1 = NV21, set by the App | Unchanged: its input is now what the silicon's would be. |

NA51089 / NA51055 (`nt9856x`, `nt9852x`: `nvt-ide`, the IPP, `nvt-ai`'s
NA51089 path) and NA51090 (`nt98633`) keep NV12: their SDKs say nothing
else (NT98533's says NV12). `test-novatek.py`'s `crcb()` and
`test-nvt-vcap316.py`'s `pair()` give the chips' byte order in the tests;
the NA51090 decoder check still expects NV12.

## NT98633 (NA51090)

`nt98633` (`qemu-system-aarch64`) is Novatek's NA51090 NVR die ("Novatek
NA51090", `CHIP_NA51090` = `0xBC21`): four Cortex-A53s, 2 GB of DDR (Linux
gets the first `0x57600000`), and NA51103's address map with a few blocks
moved. It shares NA51103's code in `novatek.c`; what differs is a table
(`NvtA64Map`, `na51090_map`). It was brought up on an N2032-8HDD NVR (the
app reports device type N2332) from a 128 MiB Winbond W25N01GV SPI NAND
dump, 2112 bytes a page with the on-die ECC's spare area. Its parts are
U-Boot 2019.04, kernel 4.19.148 with a ramdisk root, and the NVR app in a
squashfs. The tree is the flash's own, at `0x40000`.

### Memory map

What moved from NA51103 (the rest is [NT98332's](#memory-map-2)):

| Block | Base | IRQ | Model |
|---|---|---|---|
| WDT | `0x2_F0110000` | 57 | `nvt-wdt` |
| RTC | `0x2_F0A50000` | 56 | `nvt-rtc` |
| OTP | `0x2_F0A90000` | | `nvt-otp` (the loader reads its trims) |
| Thermal | `0x2_F0510000` | | `nvt-thermal`, trim 231, step 1319 |
| Crypto / hash / RSA | `0x2_F0950000` / `…960000` / `…A80000` | 79 / 46 / 48 | `nvt-crypto`, `nvt-hash`, `nvt-rsa` |
| Ethernet ×2 | `0x2_F0210000` (eth0), `0x2_F0200000` (eth1) | 11 / 12 | `nvt-eqos`; the first `-nic` is eth0 |
| USB 2.0 ×2 | `0x2_F0380000` / `…390000` (PHY `…3E1000` / `…3F1000`) | 27 / 78 | `nvt-usb`, PHY storage |
| SATA ×3 | `0x2_F0B80000`, `…B90000`, `…480000` (glue `…BC0000` / `…BD0000` / `…4E0000`) | 13 / 14 / 69 | `sysbus-ahci` |
| UART 4 | `0x2_F02C0000` | 47 | 16550 |
| USB 3 host | `0x2_F0580000` (PHYs `…5F0000`) | 28 | `sysbus-xhci`, `usb-bus.2`; PHY storage |
| Second H.26x encoder | `0x2_F0A00000` | 8 | `nvt-media` `venc` |
| H.26x decoder | `0x2_F0600000` (NT98332's place, its own layout) | 9 | `nvt-h26xdec`, `na51090` |
| VPEL (the VPE's second instance) | `0x2_F0420000` | 1 | `nvt-engine`, `scaler`, `na51090` |
| DDR controller / PHY | `0x2_F06E0000` / `…6F0000`, PHY at +`0x8000` | | `nvt-ddrc`, `na51090` |
| DRAM testers | `0x2_F0080000`, `…A0000` (+`0x805C` / +`0x80A0`) | | `nvt-ddrc`, `tester` |

**USB 3.** The host (`0x2_F0580000`, SPI 28) is QEMU's `sysbus-xhci`, the
third USB bus (`-device usb-storage,bus=usb-bus.2,drive=…`). The kernel
drives it with `xhci-plat` and Novatek's set-up (`xhci_nvt_host_init`,
decompiled from the dump's `xhci-plat-hcd.ko`). That set-up programs the
PHYs at `0x2_F05F0000` (U2 at `+0x1000`, U3 at `+0x2000`), which are
storage, and starts two monitor threads. They read the PHYs and a vendor
word at operational `0x3F0`. This vendor kernel asks for an event ring of
four segments (`ERSTSZ` 4). QEMU's xHCI took one and declared the
controller dead otherwise, so `qemu/patches/0006` adds segment tables (up
to 8). A stick then enumerates as a SuperSpeed device and attaches as
`sda`. Without the host, U-Boot's probe failed and the monitor thread
faulted (an oops in `xhci_usb_monito`).

The clock generator is NA51089's block with NA51090's PLL table (`nvt-cg`
`layout` 4: PLL0 and PLL2..20 at `0x4420` + `0x40` n, `na51090-clk.c`'s
ratios). With NA51089's table, PLL2, the OSG's and hwcopy's 400 MHz
parent, read 470 MHz. The clock framework then refused to enable both,
and `kdrv_osg`'s init hit a kernel warning.

The JPEG codec, hardware copy, OSG and H.26x encoder are NT98332's
([above](#jpeg-hardware-copy-osg-h26x-encoder)), at the same addresses.

### Boot

By default (`-smp 5`: four A53s and the boot core) the board boots as
the silicon does, from the flash file alone:
1. the mask ROM model runs the board's loader (`FW98633A`) on the boot
   core, as on NT98332;
2. the loader trains DDR, finds no SD card (SDIO 1, `0x2_F0190000`, is
   `nvt-sdio`), reads BL31 and the LZMA U-Boot from the NAND, and
   warm-resets the A53s into its AArch64 trampoline;
3. the firmware's BL31 v2.2 sets up the TZASC and enters U-Boot;
4. U-Boot reads the env, shows the HDMI boot logo, finds both MACs and
   boots the kernel with the ramdisk;
5. the kernel brings up four CPUs through BL31's PSCI, then SATA, I2C and
   Ethernet (DHCP on QEMU's user network), and the vendor modules and the
   NVR application start.

The kernel starts about 12 s in, most of it U-Boot's autoboot countdown and
USB scan:

    qemu-system-aarch64 -M nt98633,flash-file=nand.bin -nographic

`-smp 4` or `loader=off` boots with the stand-in instead. U-Boot is BCL1
algorithm 11 in the flash: LZMA "alone", whose 64-bit size field the SDK's
packer fills with the 32-bit length twice. `nvt-lzma.c` reads that as the
length.

**What the loader needs**, each found by running it:
- **The ROM's `lzma_inflate`** returns the length it unpacked. The stub
  checks it against its header ("UNZIP&CKSUMFail!" otherwise).
- **The ROM's stubs** sit at `0x7C00`, just below its table. This loader
  keeps the data cache's set and way counts at `0x100` and `0x10` of the
  ROM's copy in DRAM, where the stubs were.
- **The OTP** at `0x2_F0A90000`, for the ZQ and LDO trims.
- **The per-lane PHY sweep, `psdk`.** It starts with page 3 `0x00` [1:0]
  and waits for bit 7 there. A lane is good when page 3 `0x01` reads
  `0x78`, `0x02`..`0x05` read 0 and `0x06` bit 7 is clear.
- **The PHY commands.** The loader drives the DRAM through page 0
  `0x29`..`0x2C`:
  - `0x2C` [3:0] is the command >> 1, and `0x2B` bit 7 its bit 0;
  - `0x2A`/`0x29` are the data;
  - `0x2C` bit 7 starts it.

  Command 11 writes the read-training pattern, the byte in `0x29`.
- **The read-gate training, `qsenk`.** The delays are NA51103's: coarse
  page 2 `0xBB`/`0xBC`, fine page 0 `0xD2`/`0xD3`, position coarse × 16 +
  ((fine − 13) & 15). The loader's fine stepper treats each nibble as two
  halves of eight steps.
  - **The compare.** The loader reads the lane's eight compare bytes
    (page 3 `0x70` + 8 × lane) as one word: the burst read back. Byte n
    is `0xFF` where bit 7 − n of the last pattern is set. The first
    pattern is `0xAA`, and the loader inverts it between passes, so the
    model has to echo it.
  - **The level.** The gate level is page 0 `0xB5` bit 4 + lane. A
    coarse sweep (coarse 0..2, fine `0x0D` / `0x05`) finds where it falls
    from 1 to 0; the model puts the edge at `0x14`, inside coarse 1.
  - **The gate.** Bit 0 of the lane's 2-bit field in page 0 `0xB6`
    ([2 × lane + 1 : 2 × lane]) then sets the direction: clear means step
    the fine delay down, until it reads set with the level still 0. The
    model sets it below `0x16`.
- **The DRAM testers**, at the arbiters' `0x80000` and `0xA0000`, as on
  NT98332.
- **The core communicator** (`0x2_F0160000`, storage). The trampoline's
  mailboxes are there:
  - BL31's entry at `0x100`, which core 0 reads as one 64-bit word;
  - the other cores' entry at `0x10C`;
  - their arrival flags at `0x114`..`0x11C`.

  NA51103 keeps them in TOP.

### Video: live view and snapshots

The local GUI's live view works: a camera's pictures play in its tile.
Three things differ from NT98332.

**The decoder's layout.** `h26xdec.ko` here is v0.1.45, NT98332's v0.1.9;
`nvt-h26xdec` takes `na51090=on` for it. The jobs are the same link lists
of register writes, and the bitstream block is the same `{count, address,
length}`. Only the offsets move (`IMVQ_VDEC_SetupRegisterBaseAddress`,
`LLD_H264DEC_TriggerBin`):

- The list wrapper is at `+0x8000` (NT98332: `+0x3000`). Its registers
  are the same, plus the address's bits 35:32 at `+0x30`.
- H.264 has two stages, like H.265. Each has the H.265 control word:
  AD at `+0x6000` and BIN at `+0x6800`. The list starts both with 6, BIN
  last. Per stage, `+0x38` is the interrupt enable and `+0x3C` the flags,
  bit 0 done. `H264Dec_Isr()` reads both, and `VPU_ClearInterrupt()`
  writes both back, which drops the line; there is no `+0x184C`.
- The picture's registers: `+0x6004` size, `+0x602C` the bitstream
  block, `+0x6808` the strides ×4, `+0x6840` / `+0x6844` Y / UV.
- The reduced copy is the "extra write" at `+0x8040`, for both codecs:
  - bit 0 of `+0x8040` turns it on; `+0x8044` / `+0x8048` hold Y / UV,
    `+0x804C` the strides;
  - the scale is any factor, (source − 1) / (copy − 1) in 16.16. The
    integer parts are in `+0x8050`, the fractions in `+0x8054`. The model
    works the copy's size back from them.
- H.265 keeps NT98332's offsets.

**The compressed copy.** The NVR asks for the reduced copy compressed
(`+0x8040` bit 2). The stride the driver gives is about 3/4 of the
width: 240 bytes for a 320-pixel copy. Novatek's compressed format is not
known, so the model stores a stand-in in that space: each row resampled
to the stride. The VPE reads it back when the source format (`0x008`
[12:10]) is 3 or 6, the two compressed formats in
`vpe_drv_uti_fmt_is_sce()`, and stretches it.

**The VPE's registers.** NA51090's `kdrv_vpe` (v1.01.18) moves the
window:

- its width is the first column's `0x604` [28:16], its x `0x604` [11:0],
  and its y `0x510` [12:0] (NT98332: `0x550`, `0x554`, `0x510` [15:0]);
- the sizes are 14 bits wide;
- `0x30C` and `0x364` hold bits 35:32 of the source and destination
  addresses (as on NT98332, see the VPE above), so both UVs follow their
  Ys.

The VPE model takes `na51090=on` for this, and keeps doing NA51090's
jobs from the list's last registers, as before.

**The VPEL.** The VPE's second instance ("nvt,vpel", `0x2_F0420000`, SPI
1) gets the same lists, `kdrv_vpe` sharing the preview's jobs between the
two. Without a model, the one list it was given never finished. That list
held one of the display's three frames, so the video graph stopped after
three pictures, and the decoder after four.

**A camera.** `qemu-boot/fake-ipcam.py` on the host serves the test
pattern over RTSP and ONVIF:

```sh
python3 qemu-boot/fake-ipcam.py --http 28080 --rtsp 28554 --advertise 10.0.2.2 \
    --advertise-http 28080 --advertise-rtsp 28554 &
qemu-system-aarch64 -M nt98633,flash-file=nand.bin -nic user,hostfwd=tcp:127.0.0.1:18080-:80 …
```

The channel is added through the web API (`ChannelConfig/IPChannel/Set`,
`operation_type` `AddOrEditChannel`, `channel_info.CH1`). Two protocols
work:

- **RTSP** (`main_url` `rtsp://10.0.2.2:28554/stream1`, `sub_url`
  `…/sub`) plays.
- **Onvif** (`ip_address` 10.0.2.2, `port` 28080) plays too. fake-ipcam
  offers two profiles, so the grid decodes the sub stream. The NVR's
  client needs `GetNetworkProtocols` and
  `GetVideoEncoderConfigurationOptions`.

**Snapshots.** `/API/Snapshot/Get` (`{"channel":"CH1"}`, the JPEG
base64 in `data.img_data`) works for an Onvif channel. The NVR fetches
the picture from the camera's `GetSnapshotUri`, so fake-ipcam serves
`/snapshot.jpg`: the current picture, baseline JPEG, pure Python. For an
RTSP channel the API always answers "Get image failed!":
`RtspNetObj::RemoteSnapPic` in `device-app` returns −1, so the firmware
has no snapshot for such a channel. The NVR's own JPEG encoder
(`YuvToJpeg`, `hd_videoenc`) is used only for its local captures to
disk (`SnapFromVdec`). None of these boots ran it.

### Not modelled on NT98633

- DDR training beyond QSEN, psdk and the testers (which follow the good
  window), and the TZASC BL31 programs: `nvt-arb` is NA51103's, NA51090's
  arbiter is not known to share its layout.
- The USB 3 device side (FOTG330), PCIe, the IR remote, and the media
  engines NT98332 lacks too.
- The decoder's compressed reduced copy (a stand-in, above). The encoder
  is NT98332's model: the NVR firmware never encodes on these boots.
