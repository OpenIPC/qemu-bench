# Anyka AK39xx (`ak3918ev200`, `ak391xev300`, `ak391xev330`, `ak3918ev300l`, `ak3918av100`, `ak3918av100x`)

Anyka's IP-camera SoCs: one ARM926EJ-S with DDR2 in the package. The memory
map has not moved from the AK3918EV200 through the AnyCloud39EV300 parts to
the AnyCloud V500 (EV330), so one machine file (`hw/arm/anyka.c`) covers all
three generations with a table entry each. The AK3918EV300L and the
AK3918AV100 family (the vendor's "ASPEN" code, despite the EV300L's name not
an EV300) keep the map with two moves -- SPI0 to `0x21100000`, I2C 2 to
`0x201C0000` -- and a new clock block; a flag in the table entry (`aspen`)
selects those. The AV100 adds blocks on top (`av100`): a second MIPI/CSI
input, an NPU and a video pipe higher in the map (`0x212`--`0x215`).

## What the SDKs support

| Generation | Parts | Source | Kernel | Boot header |
|---|---|---|---|---|
| Cloud39E / EV200 | AK3918EV200 | `ak3918ev200-kernel` (4.4 port), `ak3918ev200-bsp` (U-Boot v2026.07 port), dumps | 3.4.35 vendor (dumps), 4.4.302 port | `AKSH_240` |
| AnyCloud39EV300 | AK3916EV300, AK3918EV300, AK3919EV300 (B and C silicon revisions), AK3916EV301 | `anycloud39ev300` SDK: kernel 3.4.35 board files, U-Boot 2013.10, spiboot | 3.4.35 vendor | `ANYKA_H3` |
| AnyCloud V500 / EV330 | AK3916EV330, AK3918EV330, AK3919EV330, and the EV331 trio (one `dt_compat` list, `mach-ak39ev330.c`) | `ak3918ev200-kernel` (`anycloud_ak39ev330*.dtsi`), dump | 4.4.192 vendor (DT) | `ANYKAH3B` |
| AnyCloud39AV130 SDK V1.03 (one tree for several lines) | AK3918EV300L, AK3918AV100 (N/P/X/XP), AK3918AV130 (A/L/N: kernel `CONFIG_MACH_AK3918AV130`, U-Boot `CONFIG_3918AV130_CODE`) | `ANYKA_130L_SDK`: U-Boot 2019.10 (`arch-ak3918ev300l`, `arch-ak3918av100`), kernel 4.4.302 (`anycloud_ak3918ev300l*.dtsi`), dump | 4.4.282 vendor (DT) | `AK_H322L` / `AKH322LS` (EV300L), `ANYKA322` (AV100, inferred from `ak_ddr_param`) |
| AnyCloud39AV100 SDK V1.12 | AK3918AV100 (N/P/X/XP), KM01 (N/D) | `ANYKA_AV100_SDK`: U-Boot 2019.10.0-V4.0.27 (`arch-ak3918av100`, `ak3918av100_nor_defconfig`), kernel 4.4.282 (`anycloud_ak3918av100*.dtsi`), prebuilt `image/` | 4.4.282 vendor (DT) | `ANYKA322` (confirmed: U-Boot `vectors.S` builds `ANYKAH3D`, the burn tool patches it to `ANYKA322`; `ak_secureboot` header template) |
| AK3918AV130 | AK3918AV130 | the AnyCloud39AV130 SDK above (kernel 4.4.302 drivers `ak_irq_v2.c`, `ak_timer*.c`, `ak_uartv2.c`, `ak_nor.c`; U-Boot `ak_sfcv2.c`, `ak_serialv2.c`), and one flash dump (owner report r-5uwdebux on openipc.org): U-Boot 2019.10.0-V4.0.27 built for it (`EVB_CBD_AK3918AV130_V1.0.0`), its DTs `anyka,ak3918av130` | vendor (DT) | `AKH322LS`, payload from `0x200` to `0x80DFFC00` |
| AK37D, AK37E | — | `#ifdef`s in the 4.4 tree's `map.h`, `irqs.h`, `ak_timer.c` only | — | — |

The `Aimer39_PDK_V1.1.00` archive (AK3918 datasheet and programming guide)
is header-encrypted and was not usable.

## Machines

| Machine | Chip ID (SYSCTRL +0) | DDR | Timers | Notes |
|---|---|---|---|---|
| `ak3918ev200` | `0x20150200` | 64 MiB | 5 | the 4.4 port also accepts `0x20120100` |
| `ak3916ev300` | `0x20160100` | 64 MiB | 5 | the AK3916EV301 dump boots here |
| `ak3918ev300` | `0x20160100` | 64 MiB | 5 | camera input: the HeimVision PE3020-W's JX-F37 (reset on GPIO 79), see below |
| `ak3919ev300` | `0x20160100` | 128 MiB¹ | 5 | |
| `ak3918ev330` | `0x20160101` | 64 MiB | 10 | eFuse reader, I2C v2, flash CS on GPIO 25; camera input: OpenIPC's generic EV330 board (JX-F37, reset on GPIO 49), the EV330's ISP table; the Allegro encoder with the EV330's ID3 and L2 |
| `ak3919ev330` | `0x20160101` | 128 MiB | 10 | U-Boot of the dump prints `ramsize: 08000000`; the Allegro encoder as `ak3918ev330`'s |
| `ak3918ev300l` | `0x53543400` | 64 MiB | 10 | "ASPEN": SPI0 at `0x21100000`, clock block v2; `socinfo` prints `0x535434` |
| `ak3918av100` | `0x53533500` | 64 MiB | 10 | ASPEN + AV100 blocks; AK3918AV100N/P, KM01N; boots the AnyCloud39AV100 SDK V1.12 firmware to login |
| `ak3918av100x` | `0x53533500` | 128 MiB | 10 | same die, 128 MiB; AK3918AV100X/XP, KM01D |
| `ak3918av130` | `0x53533500`¹ | 64 MiB | 5 at `0x21110000` | the AV100's map, plus its own interrupt controller and timers at `0x21100000` (`ak-av130-intc`), a FIFO UART (`ak-uart2`) and the SPI flash controller at `0x20120000` (`ak-sfc`); the dump boots to `login:`, see below |

The AV100 family all read chip ID `0x53533500` (`socinfo` `0x535335`,
"AK3918AV100-A"; the C revision is `0x53533501`, "-C"). The vendor tells the
parts apart not by this register but by the eFuse global ID and the DDR bank
count: `libplat_osal.so` (`osal_get_chip_type`) reads the eFuse model code
and `osal_get_mem_bank_num` reads a DDRC bit (`0x21000000`, `0x200` = 8
banks / 128 MiB, else 4 banks / 64 MiB). So KM01N and the 64 MiB AK3918AV100
parts map onto `ak3918av100`, KM01D and the 128 MiB X parts onto
`ak3918av100x`; the two machines differ only in DDR size.

¹ Not seen on a dump; `-m` overrides it.

```
qemu-system-arm -M ak3918ev300,flash-file=dump.bin -nographic -nic none
```

`flash-file=` is the camera's whole SPI NOR, booted the way the mask ROM
does. Erases and programs are written back to it, so boot a copy; for the
same reason a machine with one cannot be migrated or snapshotted (without
one, the flash contents travel in the migration stream).
`flash-jedec=0xEF4017` overrides the JEDEC ID the flash answers with (by
default the one the boot header's SPIP descriptor names, which is what the
vendor drivers check against). `-kernel` boots a kernel directly with ATAGs
for machine number 3892 (`anyka_ak39xx`, every board file uses it) or with an
appended DTB.

## Memory map

| Address | Block | Model |
|---|---|---|
| `0x00000000` | mask ROM, 32 KiB | synthetic ROM (below) |
| `0x08000000` | system control: chip ID, PLLs, clock gates, resets, the interrupt controller, timers, watchdog, RTC link, EV330 eFuse, SAR-ADC1 samples (`ain0` / `ain1` / `bat` in millivolts at the pin, default 3000 on AIN0/AIN1, settable with `qom-set /machine/sysctrl ain0 <mV>` while the guest runs; see below) | `ak-sysctrl` |
| `0x20000000` | ISP / VI (interrupt 1) | EV200, AK3918EV300 and AK3918EV330 `ak-isp` (`ev330`: the EV330's table), others storage |
| `0x20020000` | video encoder: EV200 a Hantro 8290 (H.264, JPEG; interrupt 2), EV300 and EV330 an Allegro core (registers from `+0x8000`; interrupt 2) | EV200 `ak-h8290`, EV300 and EV330 `ingenic-avpu` (`anyka`), others storage |
| `0x20100000` / `0x20108000` | MCI0 / MCI1; `-drive if=sd` is the TF slot: MCI0, but MCI1 on the EV300L and AV100 (their DTs put the card on mmc1, pads 31-36, power GPIO 50) | `ak-mci` |
| `0x201B0000` | EV300L / AV100: MCI2, the SDIO Wi-Fi slot (interrupt 22), empty | `ak-mci` |
| `0x20110000` / `0x20118000` | DAC / ADC | storage |
| `0x20120000` / `0x20128000` | SPI0 (boot NOR) / SPI1 | `ak-spi`, `ak-spinor` |
| `0x20130000` / `0x20138000` | UART0 / UART1 (UART2 at `0x201A0000`, interrupt 24, on the EV300L and AV100) | `ak-uart` |
| `0x20140000` | L2 buffer controller | `ak-l2` |
| `0x20150000`, `0x20190000`, `0x201A0000` | I2C 0 (1, 2 on EV330; EV300L: I2C 2 at `0x201C0000`, UART 2 at `0x201A0000`) | `ak-i2c` |
| `0x20170000` | GPIO | `ak-gpio` |
| `0x20200000` | USB 2.0 OTG (MUSB-style), its DMA at `+0x200` | `ak-usb`: a MUSB host on the AV100, AV130 and EV200 (`hcd-musb`), its DMA through the second L2 controller on the AV100 / AV130; nothing plugged in elsewhere |
| `0x20300000` | Ethernet: Synopsys GMAC, RMII PHY at MDIO 1 | `xm-dwmac` |
| `0x21000000` | DDR2 controller | `ak-ddrc` |
| `0x21100000` | EV300L / AV100: SPI0 (boot NOR), the old SPI0 register set plus `+0x20` RTIM and `+0x24` WORK_MODE | `ak-spi`, `ak-spinor` |
| `0x201A8000` / `0x58000000` | EV300L / AV100: second L2 buffer controller / its SRAM (`l2-buffer_1`, interrupt 25; its DT node says disabled, and `ak_l2_dual.c` maps it all the same) | `ak-l2` (`index=1`, `/machine/l2-1`) |
| `0x20400000` / `0x20500000` | AV100: MIPI0 / MIPI1 receiver (the GPIO node's second and third `reg`) | `ak-mipi` storage / unimplemented |
| `0x21200000`--`0x21500000` | EV300L / AV100: VI/ISP (`0x21200000`), NPU/CNN (`0x21300000`), video encoder (`0x21400000`, interrupt 2), encoder bridge (`0x21500000`) | EV300L: the encoder `ingenic-avpu` (gen 2, `regmode`), the bridge storage; the rest, and the AV100's, the `ak-apb` catch-all (reads 0) |
| `0x48000000` | L2 memory, 8 KiB, mirrored over 64 KiB | `ak-l2` |
| `0x80000000` | DDR (64 MiB; 128 MiB on `ak3919*`, `ak3918av100x`) | RAM |

Interrupts are SYSCTRL's: module sources 0..23 in `+0x24` (enable) and
`+0x4C` (status), source 3 being the "system" sub-controller, whose sources
(SAR ADC 0, timers 1..5 on bits 5..1, RTC ready 7, EV330 timers 6..10 on bits
15..11) are in `+0x2C` / `+0x30`. Module numbers: 1 ISP, 2 VENC, 4 MCI0, 5
MCI1, 6 ADC, 7 DAC, 8 SPI0, 9 SPI1, 10 UART0, 11 UART1, 12 L2, 13 I2C, 15
GPIO, 16 MAC, 18/19 USB.

## Boot header and the mask ROM

The first 512 bytes of the NOR (U-Boot port `mkaksh.py`, and every dump):

| Offset | Content |
|---|---|
| `+0x00` | branch |
| `+0x04` | magic `AKSH_240` / `ANYKA_H3` / `ANYKAH3B` / `AK_H322L` (EV300L) / `ANYKA322` (AV100) |
| `+0x0C` | payload length (it follows the header) |
| `+0x20` | load address: `0x80E00000` (U-Boot, EV200/EV300/EV300L/AV100) or `0x48000000` (EV330 first stage) |
| `+0x2C` | register script: `{address, value}` pairs; address `0x66668888` = delay, `0x66668881` = three-word poll, `0x66668880` = three-word read-modify-write `{marker, register, mask}` (the AV130 dump clears bit 2 of DDRC `+0x24` with it), `0x66668882` = a ROM operation of one value; all skipped; `0x88888888` = end |
| `+0x18C` | `SPIP` + the SPI NOR descriptor (JEDEC ID, size, page, erase size, partition-table block) |

The AV100's ROM copies from `+0x200`, as the others' do. `vectors.S` under
`CONFIG_3918AV100_CODE` reserves `0x400` bytes of secure-boot space behind
the header (public key at `+0x200`, signature at `+0x300`;
`tools/secureboot/ak_secureboot`), and the vendor's header covers it: load
address `0x80DFFC00`, length from `+0x200`, so U-Boot at flash `0x600` lands
at `0x80E00000` and the ROM enters through the zeroes (`andeq`); the vendor
U-Boot is linked at `0x80DFFA00`, the header's address. That is the one AV100
flash dump seen, owner report r-s9hgnp86 (AK3918AV100N, U-Boot
2019.10.0-V4.0.21), the same as the AV130's below. The model used to copy an
`ANYKA322` payload from `0x600`, inferred from the SDK before any dump: it left
that dump's U-Boot `0x400` below where it runs (no output at all), and booted
an OpenIPC header made to the same inference, load `0x80E00000` with the
length from `0x600`, which on the chip puts U-Boot `0x400` too high and its
last `0x400` bytes uncopied. (Signed images also write `0x84000000` at
`+0x1C`; unsigned ones keep `6`.)

The ROM replays the script (PLLs, DDR controller), copies the payload to the
load address and enters it. The EV300L header has the EV300's fields (its
U-Boot, linked at `0x80DFFE00`, carries it: `vectors.S` writes the generic
`ANYKAH3D` and the burn tools patch magic and script); its payload, 0x49000
bytes, takes in ENV, ENVBK and DTB behind U-Boot; its SPIP descriptor is
empty, so the flash answers as a GD25Q64 unless `flash-jedec=` says
otherwise. It also leaves the header in L2 memory at
`0x48000200`, where the old EV200 `spiboot` loader looks for `SPIP`. The
model is a small program at address 0 that the CPU runs out of reset, because
the script has to land after the device resets: the EV330 script leaves its
first stage the load parameters (SPI setup, length 0x40000, destination
0x80E01000) in timer registers.

Word `0x24` of the stub ROM is a pointer into the ROM itself (`0x7F00`),
and the script table starts at `0x28`. The EV300L vendor U-Boot's
`ak_spi_set_mode()` takes the platdata of the SPI bus's *parent* -- NULL --
and read-modify-writes SPICON at "NULL->regs", the ROM word at `0x24`; on
silicon that is a harmless ROM access, with a script word there it was an
alignment abort and a reset loop at `Flash:`.

EV330 boots in two stages: the first (4 KiB in L2 memory) runs the second
header's DDR script itself, polls DDRC `+0x24` for "done", and streams U-Boot
from flash offset 0x1200 through L2 buffer 0 by DMA.

## Device notes

- **EV300L clock block** (U-Boot `clk-ak3918ev300l.h`): 24 MHz crystal;
  PLL1 (CPU, `+0x04`), PLL2 (`+0x08`, GCLK) and PLL3 (`+0x14`) are each
  24 MHz × (M + 1) / (N + 1) / (OD + 1) with M 12:0, N 18:13, OD 22:19.
  GCLK = PLL2 / (2 × (bits 24:23 + 1)). Self-clearing: `+0x04` bits 30 /
  29 / 28 (apply PLL1 / PLL3 / PLL2), `+0x08` bit 25 (GCLK divider valid),
  `+0x0C` and `+0x10` bits 29 / 19 / 9 (divider valid; `+0x0C` 19 is SPI0's
  high-speed clock, divider in 17:10, enable 18, its reset `+0x20` bit 31),
  `+0x18` bit 9 (MAC OPCLK). The header script leaves PLL1 at `0x24`
  (888 MHz); the model resets PLL2 to 240 MHz / GCLK 60 MHz and the vendor
  U-Boot sets 400 / 200 MHz. Pad registers run to `+0x290`. Gates (`+0x1C`,
  1 = off) and resets (`+0x20`): MMC0 1, MMC1 2, SPI0 5, SPI1 6, UART0 7,
  L2 buffer 0 9, GPIO 12, MAC 13. The interrupt controller, timers (EV330
  layout, 12 MHz), watchdog (`+0xE4` / `+0xE8`), UART and L2 buffer
  numbering are the old ones.
- **Watchdog** (`ak-sysctrl` `+0xE4` / `+0xE8`, 21.333 us a count, at most
  357 s). `ak_top_wdt.c` writes the load to CFG1 (`0x55` key), then CFG2
  enable, then enable + feed (`0xAA` key); magic close writes CFG2 `0xAA`
  with enable clear, which stops it. It is also how the board reboots: the
  kernel's restart hook feeds it a two-count load. That case (under 1 ms)
  resets quietly. A longer load that runs out is an expiry and says so on
  stderr, e.g. `ak-sysctrl: watchdog expired: last fed 300.000 s ago with
  a 300.000 s timeout`, and goes through QEMU's watchdog action, so
  `-action watchdog=pause` stops the machine where it was instead of
  rebooting it. Expiries every 7.5 minutes or so with Majestic's 300 s
  watchdog on are the guest's tick, not this model. The EV300 kernel's
  clock event handler cleared the timer's expired flag after programming
  the next event, so a vCPU stall of over 1 ms lost that event, and with it
  the tick for good. Jiffies stop (`/proc/timer_list`), the `ak_ce_timer`
  count in `/proc/interrupts` stops, `/proc/uptime` falls back by 358 s at
  each wrap of the clocksource, and the 150 s keepalive never comes due.
  The fix is OpenIPC/linux#325 (`ak_timer.c`: clear first).
- **SAR-ADC1** differs between the chips. The EV330 (and the model's
  default) leaves three packed 10-bit samples of the 3.3 V AVCC in `+0x68`
  all the time. The EV300 parts (`sar-ev300`, OpenIPC/builder#234) convert
  one input at a time: `+0x5C` bit 0 starts a conversion of the input
  selected in bits 7:5 (bit 5 AIN0), `+0x6C` bit 0 says it is ready
  (written 0 to clear), and `+0x68` bits 11:0 hold 12 bits against 3.0 V.
  The input is read only when the converter is clocked (`+0x0C` bit 3), out
  of reset (`+0x20` bit 30), powered (`+0xA0` bit 0 clear), and the input
  is enabled (`+0xA0` bit 5, AIN0 only); otherwise the sample is 0. That is
  the 0 mV a kernel with the EV330 reader gets on an EV300, so the twin
  shows it too. A lit PE3020-W photocell (3000 mV) saturates at 4095,
  2999 mV, as the camera does; `qom-set ... ain0 39` is the same photocell
  covered.
- **Fault injection** for the camera's stop paths (QOM properties, `-global`
  at start or `qom-set` while the guest runs; not migrated):
  - `ak-isp` `stuck-busy`: STATUS bit 14 (ISP_UNDER_WORKING) reads set, as
    for a core that never finishes the frame it is writing. The capture
    stop waits 200 ms for it, then gives up: `[ak_isp_vi_stop_capturing]
    reg10 b14 not clear`.
  - `ingenic-avpu` `drop-irqs`: a finished picture raises no interrupt, as
    if the line were lost (counted in `irqs-dropped`). libakv's wait for it
    never returns, and Majestic logs `anyka: the capture thread is stuck in
    the encoder; releasing it` when it stops.
  - `ingenic-avpu` `resets` (read-only) counts the video resets:
    `ak-sysctrl` `+0x20` bit 20 drives the encoder's `reset` GPIO, and
    holding it puts the core back at its power-on state. OpenIPC's
    `uio_vcodec` pulses it for 5 ms on open.
- **UART** (`ak-uart`) has no data register. TX bytes go into L2 memory at
  `0x48001000 + 0x100 n`, CONF2 starts the send; received bytes land in a
  128-byte ring at `+0x80`, and DATA_CONF bits 19:13 say where the next one
  goes. CONF2 bit 19 must be a live "transmitter idle" flag: the 3.4 kernel's
  `start_tx()` only enables the TX-done interrupt, and if `set_termios()`
  had cleared a latched flag, getty would never print. The chardev hands
  bytes over far faster than 115200 baud, so the model takes no more than
  half a ring the driver has not been told about (it is told by reading
  DATA_CONF) and the chardev waits: a long line pasted at the shell used
  to overrun the ring and arrive with its front missing. A **break**
  (a telnet chardev's IAC BREAK) is a NUL byte in the ring with RX error
  (CONF2 bit 3) and the timeout raised in the same interrupt, which is
  what OpenIPC/linux#383's `ak_uart.c` takes for BREAK and Magic SysRq:
  `-chardev socket,id=s0,host=127.0.0.1,port=N,server=on,telnet=on
  -serial chardev:s0`, then IAC BREAK (`0xff 0xf3`) and the key.
- **SPI** (`ak-spi`) is a byte-wise PIO master; the drivers shift opcode,
  address and dummy byte out as TX bytes. QEMU's m25p80 counts fast-read
  dummies in clock cycles for some vendors and not at all for GigaDevice, so
  the data came back shifted; `ak-spinor` takes every dummy as one byte and
  answers to any JEDEC ID (the ZB25VQ64 and XM25QH64A have no m25p80 part).
  EV330 kernels drive the chip select on GPIO 25 (`cs-gpios`), the others
  with CON bit 5.
- **L2** (`ak-l2`): eight 512-byte buffers, each a ring of 64-byte blocks
  with a fill counter. The CPU signals a block by touching its last word
  (write fills, read drains), the DMA engine moves whole blocks and a
  "fraction" DMA the tail. Kernels move any SPI transfer of 256 bytes or
  more this way. The memory is a ROM device: RAM to reads (code runs there
  at boot) until a buffer is enabled.
- **GPIO** inputs read 1 (pull-ups): "upgrade button not pressed", "no SD
  card". With 0 there, the EV300 U-Boot goes to SD update.
- **I2C**: three layouts. EV200/EV300 (CMD1 + DATA at `+0x20`, done = CTRL bit
  4, polled with no timeout), EV330 (`ak3790d-i2c`, address at `+0x08`,
  data at `+0x10`, done = bit 13, NAK = bit 27) and EV300L / AV100 (the
  vendor `ak_i2c.ko`: address at `+0x14`, data at `+0x24`, status at `+0x0C`
  with done = bit 13 and NAK = bit 14). Absent sensors read 0xFF. The
  EV300L / AV100 controller drives the bus as wires: every device at the
  address sees a message and a read is their bytes ANDed, where QEMU's
  transfers reach only the first; two SC1346 at 0x30 (the V380 dual-lens
  board) are written together by the vendor driver.
- **Ethernet** is a Synopsys GMAC under a synopGMAC-derived driver (SDK
  `drivers/net/ethernet/ak-ethernet`; on EV330 the `ak_eth.ko` module from
  the APP partition). It is the `xm-dwmac` model Xiongmai and Goke use,
  with two things the Anyka driver needs: the descriptor skip length
  (`DmaDescriptorSkip2` -- its descriptors carry two software words, 24
  bytes apart) and ANER bit 0, without which it settles on half duplex.
  The driver takes 4 off each received length, so the core keeps the FCS.
  `-nic user` gives the guest a network; the vendor U-Boot (EV300) has the
  driver too, so `ping` works there.
- **MCI** is a PL180-like controller with its own bit layout; STATUS clears
  when read, MASK at `+0x38` gates the interrupt. With no card every
  command times out, which is how U-Boot and the kernel see an empty slot
  (both stall polling the old storage stub). Data goes through the FIFO;
  the kernels' L2 DMA path for SD is not modelled yet.
- **USB**: the vendor scripts load the host driver to look for a USB Wi-Fi
  dongle. As plain storage the block echoed the driver's bits back as
  connect events and the hub layer retried forever. On the EV200 the core
  is a MUSB host, as on the AV130 below, on the interrupts the EV200's DT
  gives it (`anycloud_ak39ev330_common.dtsi`: 18, DMA 19), and OpenIPC's
  built-in `akotg` host driver (`drivers/usb/host/plat-anyka/usb-hc.c`)
  enumerates what is plugged in: `-netdev user,id=un -device
  usb-net,netdev=un,port=1` comes up as `usb0` through `cdc_ether` (built
  in for the test; the nightly has it as a module). The other parts keep
  the empty port. A NAK is retried by the core until the endpoint's NAK
  limit runs out, as on silicon: `akotg` gives a bulk IN an RXINTERVAL of
  0, which is no limit, so a device with nothing to send is asked again
  every microframe and the CPU hears nothing -- the upstream model raised
  a NAK timeout at the first NAK, which hid OpenIPC/linux#382 (an
  `ifconfig usb0 down` within 20 ms of `up` hangs in
  `usbnet_terminate_urbs()` for good; with the fix, 200 up/down cycles
  run clean).
- **AV100 USB host, and the oQo ICF001's Wi-Fi** (OpenIPC/majestic#525).
  The AV100 is a MUSB host too (`usb@20200000`, interrupts 18 and 19, as
  the AV130's), driven by the vendor's prebuilt `ak_hcd.ko` (1.0.43,
  `ak_otg_hshcd.c`, from `/etc/modules`) over OpenIPC's `usbcore`. Beyond
  what enumeration needed (the AV130 below), bulk traffic at high speed
  needed:
  - **EP0's interrupt is not gated by INTRTXE.** `ak_hcd` clears INTRTXE
    and never sets bit 0, yet handles EP0 in its interrupt handler. Gated,
    each stage of a control transfer waited for the root hub's 250 ms
    status poll -- a setup, a data and a status stage 250 ms apart in
    virtual time -- which enumeration's 5 s timeouts hide and Realtek's
    500 ms vendor requests do not: the third read of the chip ID STALLed
    and the probe gave up.
  - **The DMA** at `+0x200` (MUSB HSDMA's layout: status at `0x200`, read
    to clear; per channel CNTL / ADDR / COUNT at `0x204 + 0x10 n`) moves
    an endpoint FIFO to or from an L2 buffer of the *second* L2 controller,
    not DDR: `ak_hcd` gives FIFO n channel n - 1 and ADDR `0x70000000 +
    0x01000000 (n - 1)`, and `ak_l2_alloc_nowait(ADDR_USB_EPn)` a buffer of
    `l2-buffer_1` (BUFASSIGN1 fields 0..2 for EP1..3, BUFASSIGN2 15..21 for
    EP4..6), whose L2 DMA moves it on to the URB in DDR. A transfer of 512
    or more is split: the max-size packets by DMA (DMA request mode 1:
    TX with AUTOSET and no TX interrupts; RX with AUTOCLEAR and AUTOREQ
    while RQPKTCOUNT, `0x300 + 4 n`, lasts, and no RX interrupt for a full
    packet), the short end by CPU through the FIFO. After a short receive
    the driver waits for the L2 DMA's count (CON's progress fields,
    `l2_get_dma_trans_len()`) to reach the USB DMA's ADDR, then stops it by
    writing a count of 0. FIFOs are 512 bytes (EP0 64) at fixed places
    (`ak_hcd` never writes FIFOADDR), and a packet is what was written to
    the FIFO, not TXMAXP's worth.
  - **A packet a device completes later** (USB_RET_ASYNC: usb-storage)
    reports its own length: the 13-byte CSW was reported as 512 and
    `ak_hcd` said `USB_PID_IN(OverFlow)`.

  With that, `-device usb-storage` reads and writes 4 MiB through the DMA
  byte for byte. **GPIO 98** is the 3.3 V switch of the ICF001's Wi-Fi
  module (`ak3918av100-oqo-icf001.dts`; the rootfs raises it,
  `/etc/wireless/usb`'s `rtl8733bu-oqo-icf001` arm: `set_gpio 98 1`, then
  `modprobe 8733bu`). `usb-power-gpio=98` on the machine puts the device
  on the port behind it: off the bus until the pad is an output driven
  high (`ak-gpio` reads it low as an input, `input-low-hi`), gone again
  when it falls, as a dongle whose 3.3 V goes. While it is off DEVCTL
  shows no line state; before, the port kept the session of a device that
  had gone, and the hub tried a device that was not there twice (`device
  descriptor read/64, error -71`) before the rail came up.

  `-device rtl8733bu-wifi,netdev=w,port=1[,ssid=S][,psk=P][,channel=N]
  [,mac=M][,trace=on]` (`hw/usb/rtl8733bu-wifi.c`) is the module: a
  Realtek RTL8733BU, `0bda:b733` as the ICF001's (OpenIPC/firmware#3229),
  for Realtek's own driver (`8733bu.ko`, OpenIPC/realtek-wlan `rtl8733bu`,
  v5.13.0.1-112, HALMAC 87xx), with the access point of the AltoBeam and
  MediaTek models behind it (`hw/net/atbm-wpa.c`, open or WPA2-PSK CCMP);
  `netdev=` bridges its data, so `-netdev user` gives the station DHCP.
  The chip is its register file over EP0 vendor request 5 and the
  behaviours the driver waits on (the file's header lists them): chip ID
  0x16, cut D; off (`REG_CR` 0xEA) until APFM_ONMAC; a 512-byte eFuse
  behind EFUSE_CTRL packed from a logical map (the MAC at 0x108, RFE type
  4 and TSSI-offset power mode as devourer's BL-M8733BU2, board option 0:
  no BT coexistence); the firmware downloaded through the reserved-page
  queue (QSEL 0x10, 4 KiB chunks: BCN_VALID), the DDMA and checksum, and
  ready once the MCU runs after it; the MAC hidden report (one antenna,
  802.11n to 40 MHz); free H2C boxes, LLT init, an empty TX FIFO; the RF's
  lock bit, the NCTL one-shot of IQK / DPK, the hardware TX counter;
  the CAM. Frames travel behind 40-byte TX descriptors on bulk OUT 5 / 6 /
  7 and 24-byte RX descriptors with PHY status on bulk IN 0x84, several to
  a transfer, a transfer a packet at a time and NAKed while there is
  nothing; firmware messages (C2H) come the same way, among them the CCX
  report of a frame sent with SPE_RPT. The access point is heard only on
  its channel (RF 0x18). Keys: the driver encrypts in software until it
  has seen a frame the chip decrypted, so the access point decrypts real
  CCMP (`atbm_ccmp()`, IEEE 802.11-2016 J.6.4's vector in `selftest`); a
  protected frame is handed up decrypted when the CAM holds its key and
  SECCFG has RXDEC, otherwise encrypted, and a frame whose descriptor asks
  the chip to encrypt is encrypted with the CAM's key. Not modelled: the
  radio, A-MPDU, power save (LPS is acknowledged by nothing; the driver
  warns), the combo's BT function, 5 GHz.

  On the twin the probe takes about 2000 vendor requests (the eFuse's
  512 bytes alone are over a thousand; the 122 KB firmware goes down at
  probe for the hidden report and again when the interface comes up),
  `wlan0` and `wlan1` (the driver's concurrent interface) appear, and
  wpa_supplicant (`-D nl80211,wext`)
  completes the 4-way handshake, the first DHCP frame goes out encrypted
  by the driver and the rest by the chip, and udhcpc takes a lease from
  slirp. What it leaves (MemAvailable, the #525 test image, majestic at
  2560x1440 with the sub stream on, after S97qrscan's minute):

  | | no radio | radio joined |
  |---|---|---|
  | the AV100 row's way (majestic from the squashfs) | 9.6 MB | 6.8-7.3 MB |
  | the camera's way (majestic run from `/tmp`, which keeps its 1.9 MB in tmpfs; S97qrscan off; 3 min up) | 7.8 MB | 5.2 MB, 5.0 MB with an SSH session over Wi-Fi |

  The camera read about 3.5 MB the second way, so some 1.5 MB is still
  not accounted for. The released `qrscan` peaks at 3.9 MB on a
  2560x1440 snapshot and leaves 3.0 MB: the twin does not OOM where the
  camera did. The twin's
  AV100 also reboots now: its kernel restarts from code it copies to L2
  memory and runs at `AK_VA_L2MEM`, as the AV130's (below), which the
  machine maps for every AV100-map part.
- **EV200 video encoder** (`ak-h8290`): the Hantro 8290 that OpenIPC's
  in-kernel V4L2 mem2mem driver `ak-venc` drives (`8290 encoder at
  /dev/videoN, irq 2`); the register map is the driver's
  `ak-venc-regs.h`, summarised at the top of `hw/misc/ak-h8290.c`. swreg0
  reads `0x82900760`. Writing swreg14 with bit 0 set starts a job, which
  completes 1 ms of virtual time later (the driver programs the next job
  from its interrupt handler); swreg1 bit 0 is the line, bit 2 frame
  ready, bit 5 buffer full, bit 3 an error. The core continues from the
  last whole 64-bit word of the header the driver wrote (swreg22 / 23,
  bit count in swreg37 [28:23]), and swreg24 reads back the bits written
  from there. H.264: a slice NAL with its own start code, its header from
  the registers (16-bit frame_num, idr_pic_id, slice type, QP against the
  PPS QP, deblocking), I_16x16 / P (skip, inter, intra) macroblocks from
  `hantro-h264.c`, predicted from the reference store the driver names and
  reconstructed into the other, so the driver's store rotation matters as
  on silicon. JPEG: `jpeg-enc.c`'s 4:2:0 scan with the quantisers from
  swreg64..95, Annex K tables, EOI. Input I420 (or NV12), height not a
  multiple of 16 through the bottom overfill. Input rotation (swreg15
  [1:0], 1 = 90 degrees clockwise, 2 = anticlockwise; OpenIPC/linux#394's
  `V4L2_CID_ROTATE`): the core reads and pads in the input's geometry and
  codes the turned picture, padding included, so a clockwise turn of a
  height that is not a multiple of 16 puts the overfill down the left
  edge, as on silicon. Not modelled: the core's
  own rate control (MAD QP adjustment, checkpoints, ROI: the frame is
  coded at the initial QP), the clock gate / soft reset (the id reads
  regardless), slices, restart markers, RGB input.
  `-global ak-h8290.dump-dir=DIR` keeps each job. `qemu/tests/test-ak-h8290.py`
  plays the driver under qtest and decodes the result with ffmpeg.
- **EV300 video encoder** (`ingenic-avpu` with `anyka`, reg-base
  `0x8000`): an Allegro core without MCU, the lineage of Ingenic's AVPU.
  The SDK's closed `libakv_encode` (2.2) runs
  Allegro's control software on the CPU and reaches the core through
  OpenIPC's `uio_vcodec` (`/dev/uio0`: the 64 KiB window mapped, one
  interrupt status bit returned per `AKUIO_WAIT_IRQ`). Its contract, read
  off the library's objects: the list address / start of core c at
  `+0x8080 + 16c` / `+0x8084 + 16c` (Enc1 2, Enc2 8, JPEG 0x10), Enc1
  then Enc2 started on the same list with W8 bit 11 (Enc1 feeds Enc2 on
  chip; Enc2 writes the stream after the slice header the library put in
  the buffer); list entries 0x1C0 bytes, the slice status written back at
  0x100-0x16C of each; the core's status at `+0x8300` (busy bits 0 / 2,
  bit 1 overflow) and the picture's bytes at `+0x8304`, which the
  interrupt handler reads to re-code a picture that overflowed; JPEG's
  R0-R10 at `+0x83C0`, its status / bytes / overflow at
  `+0x83F0`-`+0x83F8`, done on interrupt bit 18 (Enc1 / Enc2 on 0 / 2;
  for H.264 on its one core the library unmasks Enc2's alone, so a
  picture ends with its entropy coding). The L2 prefetch (`+0xC004` control: bit 0 on, bits 10 / 11
  bypass; `+0xC008` / `+0xC00C` the source planes, `+0xC014` [18:6] the
  pitch; `+0x9204` / `+0x9208` written with it) is set up per picture
  for the channel the library gives the L2 to, with that picture's own
  source; the model keeps the registers and codes from the planes the
  list names, and logs a guest error if an enabled L2 points elsewhere.
  The library reads no ID register, only `+0x801C` (a debug switch,
  0). Majestic's 1080p25 main and 640x360 sub channels and its JPEG
  snapshots run on it; `qemu/tests/test-ak-allegro.py` plays the library
  under qtest. Not modelled: the reset pulses at `+0x8010` and the clock
  gate at `+0x8020` (registers only), SYSCTRL's encoder reset.
- **EV330 video encoder** (the same `ingenic-avpu` `anyka` core, `id3`
  `0xC0FC73FC`): the EV330's own `libakv_encode` (V3.0.35, in the stock
  firmware) reads ID3 at `0x2002800C` and gives the scheduler 0x28000
  bytes of L2 prefetch when it reads `0xC0FC73FC`, 0x50000 otherwise; the
  EV300 SDK's (V2.2.21) gives 0x48000 on any part. With 0x48000 an EV330
  codes coloured blocks into its P pictures, clean I pictures and
  snapshots (OpenIPC/majestic#521).
- **L2 capacity** (`ingenic-avpu` `l2-size`: EV330 0x28000, EV300
  0x50000; 0, not modelled, elsewhere; `-global ingenic-avpu.l2-size=`
  overrides the part's, `=0` turning the model off). Each P / B command entry says how much L2 the
  core is to use: W4C [31:16] + 1 units of 768 bytes (`0xFFFF` in I
  entries). For majestic's 1080p main channel the 2.2 library writes
  `0x017F` (the whole 0x48000), and `0x00D4` (163584 bytes) when its L2
  is 0x28000 --
  the reporter of #521 read `0x017F` / `0xFFFF` at `0x2002824C`, the
  core's copy of W4C, and `0x00D4` with the vendor's library; W48 (the
  search window the library derives) changes with it. The window is a band
  of whole reference rows (1.5 × the width bytes a row) centred on the row
  of blocks being coded. Where it is larger than `l2-size` and the L2 is
  on for the picture, the model takes the L2 to be a ring of `l2-size` /
  row-bytes rows addressed by row modulo that, holding the rows nearest the
  blocks: a row of the window outside them reads as the row that shares
  its place. The motion search and the mode decisions see the reference
  as it is; the motion compensation, which fetches it again later, gets
  the overwritten rows (`ref-row-view.h`), so blocks whose vector reaches
  past the rows held are coded against the wrong prediction and decode
  wrong, and stay wrong in what refers to them until the next I picture.
  Still scenes and short vectors are untouched, and a window that fits,
  or a bypassed L2, codes exactly as before. Only P pictures are
  modelled: the Anyka libraries code IPPP, and a B picture's two
  references keep reading true. The first window too large
  for each picture size is logged (`-d guest_errors`).
- **EV330 ISP** (`ak-isp` `ev330`): the EV300's core with a longer
  register table, 3728 bytes (92 more in block 3, 96 more at the end of
  block 5: block 4 at 3280, block 5 at 3488; the YUV effect one word later;
  channel 3 has no buffers), as OpenIPC/linux#932 reads it off the vendor's
  `isp_ev33x.a`. An EV300 table there puts other words where the buffer
  addresses are, so the nightly EV330 kernel, which writes the EV300's,
  gets no usable picture, as on a camera. On every EV300-family table load
  STATUS bit 15 (`REG_DMA_DONE`) is set, which that kernel's driver waits
  for. The OSD's bitmap address (block 4, bit 31 its enable) is 30 bits
  of DDR, so 0x80000000 is put back, as on the EV300L / AV100 (before,
  the model read the bitmap from below DDR and drew nothing; the EV300
  image's kernel has no OSD ioctls, so no run had shown it).
  `qom-set /machine/isp play FILE` plays a YUV4MPEG2 recording from
  the next frame on in place of the test pattern (`""` goes back).
  The picture is drawn on QEMU's main loop, where silicon draws it beside
  the CPU, so its cost is the guest's: rows that are one row of the
  recording (a 960x540 one stretched over 1080p gives pairs) are computed
  once, as the pattern's bands are, and after every frame half a frame
  period is left to the guest. Before, the P-picture check's 960x540
  scroll took 44 ms a frame at 1080p against the 40 ms it has; frames
  then ran back to back, the guest handed the encoder a picture every
  few seconds, and majestic said "no encoder interrupt for 3 s" for an
  encoder that had been given nothing. A host that still cannot keep up
  now gets a lower frame rate, not a guest that stops.
- **EV300L video encoder** (`ingenic-avpu` gen 2 with `regmode`, at
  `0x21400000`, interrupt 2): the same Allegro core in the T41's layout
  (common page, then a page per core; Enc1 / Enc2 at `+0` / `+0x800` of
  a page, start `+0x18`, busy `+0x1C` bit 1, done on interrupt bits 2c /
  2c + 1), but driven in register mode by the vendor `ak_venc_adapter.ko`,
  which runs Allegro's control software in the kernel ("AKV AV100 Encoder
  Lib V1.0.31"). The driver builds gen 2's 4 KiB entry in memory and
  copies its words into the page, entry word x at page `+0x40 + x`, then
  writes 1 to the start of either half; it reads the slice status back at
  page `+0x600` and the entropy status / bytes at `+0xE00` / `+0xE04`.
  The model copies the page at each start and codes it as a one-entry
  list. One video core (page `0x1000`) and the JPEG core after it (page
  `0x2000`, gen 2's JPEG registers). The scheduler fails ("pScheduler can
  not be initialized") unless ID3 (`+0x0C`) reads `0xE2BF9BBC` (`id3`).
  For HEVC the library starts Enc1 alone with the stream buffer (W8 bit
  11) and keeps its VPS / SPS / PPS out of that buffer, so the model goes
  by its slice headers: SAO on for luma only (`sao_luma_only`), with the
  gen 2 defaults otherwise (default scaling lists, TMVP, one level of
  transform split, a quantization group per CTB). The bridge at
  `0x21500000` is storage: frames from the ISP reach the encoder through
  it only once the EV300L's VI is modelled. Checked by coding a moving
  test pattern through `libmpi_venc`'s user-buffer path
  (`ak_venc_encode_frame`) at 192x112: the library's HEVC stream decodes
  with ffmpeg to exactly the model's reconstruction, 20 pictures, and its
  JPEGs decode too. At 128x96 the library itself stops after six pictures
  ("the size of input stream buffer should not be smaller than ...").
- **AV100 video encoder**: the same core and model at the same address,
  driven by the AV100's `ak_venc_adapter.ko` ("AKV AV100 Encoder Lib
  V1.1.06", driver V1.0.74), which needs two things V1.0.31 did not:
  - ID3 `0x2FB246AF`. `AL_SchedulerCpu_Create` (`0x279a8` in the module)
    reads `0x2140000C`, takes `0x2FB246AF` (and a 330 MHz core clock) and
    refuses everything else, the EV300L's `0xE2BF9BBC` included, so with
    the EV300L's ID every open failed with "pScheduler can not be
    initialized" / "venc_encoder_init failed". The SoC config's `venc_id3`
    gives each part its own.
  - command lists. The library starts Enc1 and Enc2 as gen 2 does
    (`AL_EncCore_Encode1` / `Encode2` -> `0x337fc` / `0x336dc`): the
    entry's address at page `+0x00` / `+0x800`, its status area (entry
    `+0x5C0` / `+0xDC0`) at `+0x08` / `+0x808`, the control word ORed with
    `0x1000` / `0x10000000`, and 2 at `+0x18` / `+0x818`, and it takes the
    status from the entry in memory. A start of 2 on the `regmode` model
    is such a list; 1 is still the register-mode start, and JPEG stays
    one on either part (`AL_EncCore_EncodeJpeg` writes its registers into
    the page). After the done interrupt `HandleCoreInterrupt` (`0x294f8`)
    still reads page `+0x600`, `+0x630`, `+0x274` and `+0x50` -- Enc1's
    status words 0 and `+0x30`, command words `0x234` and `0x10` -- so the
    model leaves the list's last entry, words and status, in the page as
    the core's register file holds it. Fed nothing there, the library's
    rate control (`0x6010c`) divides its block counts by zero in the
    interrupt and the kernel loops on "Division by zero".
  On the oQo ICF001 image majestic's 2560x1440 main stream decodes, H.264
  (125 pictures) and HEVC (351), fetched as `/video.mp4` inside the guest.
  What fits in the vendor heap depends on the main stream's codec. With
  the second stream off, as the camera ships and the harness runs it, the
  heap holds the ISP's buffers (6.9 + 11.1 + 1.1 MB), then the main
  encoder's and the JPEG encoder's. In HEVC, majestic's choice on the
  AV100 and what the oQo ICF001 runs, the main encoder takes 12.1 MB plus
  a 1.72 MB stream buffer, and the JPEG one 1.2 MB plus 1.72 MB. The camera
  asks for the same: its kernel logged a 1720320-byte JPEG request (with
  the second stream on, where it failed), which is the 25 fps size. So
  `/image.jpg` works on both. In H.264 the main encoder takes 12.6 MB
  (two 6.1 MB references) plus 2.16 MB, and the JPEG's 2.16 MB stream
  buffer no longer fits. With the second stream on, the JPEG fails in
  either codec, on the camera as here. A stream buffer is
  `max(w*h*3/8, max_kbps*256)` (`ak_venc_open_ex`, `libmpi_venc`
  `0x7258`), and majestic gives the JPEG channel the main stream's
  bitrate. That bitrate is what differs by codec: majestic's default at
  2560x1440 and 25 fps is lower for HEVC, and the kernel logs
  `TargetBitRate = 8448 Kbits/s` in H.264 and `6720` in HEVC. Times 256
  these are the 2162688 and 1720320 bytes above (`w*h*3/8` is only
  1382400). A default `--soc av100` run covers HEVC only; `--codec h264`
  runs the H.264 case, where `/image.jpg` is expected to fail.
  With the second stream on as well (OpenIPC/majestic#525) the heap needs,
  in HEVC, the ISP's 19.1 MB, the main encoder's 13.9, the sub encoder's
  1.75 (1.5 plus a 245760-byte stream buffer at 960 kbps) and a JPEG
  encoder's 1.2 plus at least 1.38: 37.28 MB with the sub at 800x448
  (its two frames 1081344 bytes, its encoder 1507328), where the oQo
  ICF001's tree reserves 35 MiB (`dma_reserved`, 0x2300000, 36.70 MB) --
  577536 bytes short even with the JPEG's stream buffer at its floor. With
  the sub at 640x360, the vendor's own sub size (its frames 696320, its
  encoder 1093632, its stream buffer 147456) and the JPEG channel opened
  at a low bitrate (the vendor's own snapshot encoder, `anyka_ipc`, opens
  it at 204 kbps) the three take 36.38 MB and 319 KB is left; at the main
  stream's bitrate the JPEG would still be 17 KB over. A 36 MiB tree also
  fits them, but takes 1 MB from Linux, and on the camera the WebUI's
  firmware check then had majestic killed for memory. `--majestic` a build
  with the AV100's 640-wide sub until the nightly has it. The
  stream buffer is split: the core's own (`InnerStrmBuf`, `w*h/4`, the
  largest JPEG it makes) and the rest (`OutStrmBuf`). A picture larger
  than the first comes back cut short, without its EOI and without an
  error; one larger than the second fails the frame with "stream buf is
  too small". The vendor lowers `initqp` by 5 (down to 10) and encodes
  again; the av100 row checks that a textured scene (about 480 KB) gives
  a whole JPEG and that noise over the whole frame is refused or whole,
  never cut short.
  majestic reads the sensor's rate with `ak_vi_get_dev_attr` before it
  calls `ak_vi_set_dev_attr`. That reads 0 on silicon as well, and
  majestic falls back to 25 fps. `ak_vi_open` (`libplat_vi` `0x4548`)
  clears the device's 88-byte entry, and only `ak_vi_set_dev_attr`
  (`0xf4a8`, a 56-byte copy into entry `+12`), `ak_vi_change_dev_fps`
  (`0x8c00`) and `ak_vi_create_stitch_chn` (`0xa4b8`) write it.
  `ak_vi_load_sensor_cfg` sets only `+76`. No ioctl fills it.
- **ISP2** (`ak-isp`, EV200 and AK3918EV300): the frames of the ISP2 as
  OpenIPC's kernel drives it through the SDK-derived `ak39_isp2.c` -- on
  EV200 from `ak-cam`, on EV300 from the soc_camera host `ak_camera.c` --
  not the image processing. Most of its configuration is a register table
  in DRAM (`+0x18` holds its address), fetched when `REG_UPDATE` (`+0x1C`)
  is written: a table written but not loaded is not seen. The model reads
  the crop window (block 1 words 0 / 1), the buffer addresses (block 5
  words 25..30 for buffer 1, block 1 words 31..48 for 2..4), the main /
  sub sizes and the per-channel frame control from it. `GEN_CTRL` bit 20
  starts capture; every frame period (`-global ak-isp.fps=N`; 15 on EV200,
  25 on EV300) the core takes the crop window out of the sensor's frame,
  scales it to each channel, writes a test pattern -- bars, a moving
  block, the frame number as 16 black/white cells along the bottom -- into
  the buffer it is on, raises `FRAME_ALL_DONE`, and reports the next
  enabled buffer in `STATUS` 23:22, the order `ak_isp_irq_work()` expects.
  The two parts differ (`ev300=on`, the driver's `CONFIG_CPU_AK3918EV200`):

  | | EV200 | EV300 |
  |---|---|---|
  | buffer enables | `GEN_CTRL` 15..18 main, 21..24 sub | `+0x14` 31..28 main, 27..24 sub, 23..20 channel 3, buffer 1 at the top |
  | register table | 3424 bytes, block 4 / 5 at 3152 / 3292 | 3540 bytes, block 4 / 5 at 3188 / 3396 |
  | channel sizes | block 4 words 31 / 33, 12 + 12 bits | block 4 words 48 / 50, 13 + 13 bits |
  | chroma | `UV_MODE` clear: I420 | `UV_MODE` set (`0x7 << 10`): NV12 at the U address |
  | sensor | `sc1345` on I2C 0 | `jxf37` on I2C 0 at 0x40 |

  The model holds the driver to what it programs, as silicon does. An empty
  crop window (the EV300 release kernel sets it only from `VIDIOC_S_CROP`)
  writes nothing, though the frame completes; the sub picture goes where
  the table says, which on EV300 is `main + w * h * 3 / 2`, outside the
  V4L2 buffer, at the size `VIDIOC_S_PARM` raw `{1, w, h}` set (none: not
  written); on EV300 a sensor that has not been set up or is held in reset
  sends no frames.

  The light: the OpenIPC kernels run the 3A themselves on the statistics
  the core writes beside each frame, and the model writes the part AE
  reads (the raw-green histogram and its sum) at each buffer's statistics
  address. The scene is lit as the sensor's exposure says: level = 255 x
  reflectance x `light` / 100 x rows / VTS x gain, and the picture is lit
  the same way, so a dark scene is a dark picture. `light` is the ISP's,
  in percent, and can be set while the guest runs:
  `qom-set /machine/isp light 1` covers the lens, `light 100` lights it
  again. That is how `test-anyka-majestic.sh` checks automatic day/night
  from the exposure state (OpenIPC/majestic#420). The sensor models must
  decode the gain their driver writes; the SC1345's is the SC2310's
  layout. Where the table carries an RGB gamma (config memory block 2,
  after register blocks 1 and 2 and config block 1), the picture's luma is
  green's curve of the lit level, so the tuning's look and majestic's
  `isp.hdr: hlg` show (OpenIPC/majestic#419). The YUV effect (register
  block 3 words 40 / 41: Y gain and offset, and the chroma as a scaled
  rotation, `uv_a` = s cos t and `uv_b` = s sin t turning the hue by -t,
  64 = 1x) is applied too, once a tuning has written it, so a night
  style's `uv_a` 0 is a grey picture (OpenIPC/majestic#423) and
  majestic's hue and saturation show (#442). The white balance gains
  (block 5 words 22 / 23, 256 = 1x) act on linear light against the
  sensor's daylight colour response, which `-global ak-isp.wb-r` / `wb-b`
  set as the gains that balance it (413 / 310, where the nightly SC1345
  tuning clamps its AWB): those leave grey grey, (600, 256, 256) makes it
  red, 1x each greenish (#443). Beside the
  raw histogram the statistics carry the RGB histogram, the picture's Y
  histogram (`AK_ISP_GET_Y_HIST_STAT`, majestic's `image.tuning`) and
  AWB sums of the grey samples in all ten colour-temperature zones, and
  the raw histogram is weighted by the 8 x 16 AE zone weights (block 2
  words 3..18), so `AK_ISP_SET_WEIGHT` moves AE. Not modelled: the Y gamma
  after the effect, the ISP's own digital gain (the model has no black
  level for it to scale), the colour-temperature windows, the AF / 3D-NR
  statistics, 3D-NR,
  channel 3, the MIPI receiver (frames flow whatever the D-PHY at
  `0x20400000` is set to), the scaler's limits, frame-control values other
  than 0 and `0xFF`. The comment at the top of `hw/misc/ak-isp.c` lists
  what is a guess. `qemu/tests/test-ak-isp.py` drives both parts under
  qtest.
- **The OSD** (OpenIPC/majestic#495) is blended by `ak-isp` into each
  picture it writes, as the AK3918 programmer's guide gives the block: a
  region of 4-bit colour indices read by DMA, index 0 transparent and 1..15
  `{Y, U, V}` from a 16-entry table (block 4, 12 words: V, U and Y bytes
  for four entries each), and one 4-bit transparency per region, 0 opaque.
  A region is three block 4 words: its address, its start x / y (0..12 /
  13..25), its inclusive end x / y and the transparency (28..31). EV200 has
  one region per output (main at word 24, sub at 27, the table at 11,
  enabled by block 5 word 32 bits 22 / 23); EV300 three (main at 29, sub
  at 38, three words apart, the table at 16, each enabled by bit 31 of its
  address word). Pixel 2n of a row is the low nibble, as Anyka's own OSD
  sample packs it; chroma takes the top-left pixel of each 2x2 block.
  What the hardware does between transparency 0 and 15 is not known: the
  model mixes (16 - t) / 16 of the colour.
- **The EV300L / AV100 OSD** (`aspen`, OpenIPC/majestic#511) is the same
  idea in the vendor `ak_isp.ko`'s layout, which programs it from its frame
  interrupt into the register table (`ak_isp_vpp_set_*_channel_osd_*`):
  four regions on each of main and sub, each with its own depth, and one
  16-entry table at `0xD88` whose words are `A << 24 | Y << 16 | U << 8 |
  V`, as the vendor's own `libmpi_osd` builds them (entry 0 all zero,
  visible entries alpha `0xFF`; there is no per-region transparency). A
  main region r is its start at `0xDE8 + 8r` (x 0..12, y 13..25), its
  inclusive end at `0xDEC + 8r` (x, y, depth 28..29 for 1 / 2 / 4 bits a
  pixel, mode 30..31, 0 off), its stride (bytes - 1, two regions a word,
  11:0 and 27:16) at `0xDD8` / `0xDDC`, and its bitmap address at `0xFF8 +
  4r`, with bits 31:30 stripped as the driver writes it (the model puts DDR
  back); the sub's are at `0xE08`, `0xDE0` / `0xDE4` and `0x1008`. The
  driver copies each update into the half of the region's memory the ISP
  is not reading and points the address word at it. The model mixes a / 255
  of the colour (what silicon does with alpha between 0 and 255 is not
  known); mode 1 ("mono") is drawn as 2; at 1 and 2 bits the lowest bits
  are taken as the leftmost pixel.
- **The IR-cut filter** (OpenIPC/majestic#468) is part of `ak-isp`, on
  the GPIO pads the machine's `ircut-gpios` names. It comes in two kinds:
  - **One pad** (`ircut-gpios=PAD`, `ak-isp`'s `ircut-single`): held high,
    the filter is out and stays out; low, a spring brings it back. A pulse
    is two clicks and leaves the filter where it was. There is no coil
    watchdog, because holding is what this kind is for. The board holds
    the driver's base low: until the pad is an output driven high, the
    filter stays in, and as an input the pad reads 0 (the machine sets its
    bit in `ak-gpio`'s `input-low`). This is the **EV200 default, `42`**.
    The A03AK2H1N_JW_SC1345's owner measured it: 42 high swings the
    filter out and holds it, low lets it back, and 41 is not wired. The
    Yoosee stock firmware names one pad too (`ioremap_ircut=00042`).
    Majestic drives it with `irCutPin1` alone and holds the level.
  - **A coil bridge** (`ircut-gpios=OUT:IN`), `ircut` 0 and 1 its two
    sides: `42:41` is the `ircut_a` / `ircut_b` of OpenIPC's EV200 device
    tree, from the SDK board. One side high and the other low swings it:
    the OUT side takes it out of the light path (majestic's `irCutPin1`,
    driven at night), the IN side puts it back. Both low is the brake, and
    both high moves nothing.
  - `none` leaves the filter unwired.
  - **How a pulse is judged.** The pair is judged once per GPIO write:
    `ak-gpio` pulses a `commit` line when every pin of the write is set,
    wired to `ak-isp`'s `ircut-commit`. It raises its lines one at a time,
    so a single write taking both pads from their pulled-up high to low
    would otherwise pass through a pulse the silicon never makes. Each
    write is a state of its own, however close together writes come.
  - **Reset.** The filter is a part that moves, not a register. On a
    bridge, a reset leaves it where it was, as a reboot does on such a
    board, and stops only the coil watchdog. On one pad, the reset lets go
    of the pad, so the spring brings the filter back in.
  - **Snapshots.** `ak-isp` saves which kind it had (vmstate 6), and a state
    saved with the other kind is refused on load. A state from before that
    is a bridge's: on EV200, load it with `ircut-gpios=42:41`.
  - **Refusals.** `ircut-gpios` is parsed strictly (`42x` and `042:` are
    refused), and one pad must be GPIO 0..63, where `ak-gpio` models the
    pull-down. At start-up, before any pad is pulled, a machine with no ISP
    model refuses any filter, and a pad that is also the sensor's reset or
    the boot flash's chip select is refused: an `ak-gpio` pin drives one
    line, and the second wiring would silently cut the first off.
  - **Logging.** Each pulse's length is logged under `-d unimp`, a coil
    turned straight round included. A coil
    energised for longer than `-global ak-isp.ircut-max-ms` (400,
    majestic's pulse ceiling) is a guest error.
  - **The picture.** With the filter out, the picture gets what an open
    filter gives a camera in daylight. Near-infrared comes off everything,
    dark surfaces included, so the frame is lifted (luma 0.62x + 40 codes,
    highlights compressed so white does not clip). The scene's own colour
    is mostly gone (4% kept), and a magenta goes on everything. Green ends
    up the smallest channel everywhere lit, with a magenta excess of 0.22
    or more; that is what majestic WebUI's pin search and filter test
    measure.
    - On the 2026-12-12 nightly an open frame reads gmin 1.00, mex25 0.20
      and lit 0.78, which the filter test calls `open`. A closed frame
      reads gmin 0.30 and lit 0.70: `colour`.
    - A first version scaled the luma down with a strong cast. It clipped
      the highlights and lost the test pattern's dark bars under the lit
      floor: lit 0.38, which the search refuses as no picture to judge (a
      camera reads 0.99).
  - **The filter in.** A closed filter leaves neutral surfaces a shade
    green, a code or two of Cb and Cr below grey, more with the luma, as a
    daylight colour matrix does. On a camera, green is the smallest channel
    in a few percent of the pixels with the filter closed. The test
    pattern's grey ramp, exactly neutral, tied R, G and B instead, and the
    WebUI's search counts a tie as green-lowest. So its closed-filter
    baseline read 0.74, and an open filter cleared the search's 0.25 by a
    hair, or (0.741 -> 0.985) not at all. Only a machine with a filter
    fitted (`ak-isp`'s `ircut`) gets the cast.
  - **What the search sees.** `gmin` goes from about 0.3 (filter in; the
    pattern's magenta, red and blue bars are green-lowest in fact) to 1.00
    (out). The search calls a hit at a change of 0.25.
    - A bridge it finds by its pair pulse.
    - One pad it finds once the pairs are done, by holding each pad and
      reading the picture while it is held (majestic-webui's one-pad
      pass): 42 held reads 1.00, let go 0.27, twice.
  - **What 3A sees.** The 3A raw statistics do not see the cast, so AWB
    does not undo it.
  - **QOM.** `ircut-pos` (`in` / `out`) and `ircut-pulses` read the state.
  - **Kernels before OpenIPC/linux#441.** Nightlies up to 2026-12-11
    hand 42 / 41 (and the IR LED on 6, the white LED on 24) to their
    `anyka,user-gpio` driver. On those, majestic cannot drive them:
    `test-anyka-majestic.sh` fails "the kernel leaves GPIO 42 to
    majestic", and `/sys/user-gpio/ircut_a` is the only way to move the
    filter.
  - **The checks.** `test-anyka-majestic.sh` checks the default (one pad:
    `irCutPin1` 42 alone holds the filter out at night). With
    `--ircut-gpios 42:41` it checks the bridge: `irCutPin1/2`, and the
    search's pair pulse. CI runs both.
- **The AK3918EV300L / AV100 camera input** (`ak-isp` with `aspen`, the
  vendor `ak_isp.ko` of the EV300L, isp_drv_lib V0.2.30). Sensors come from
  `sensors=NAME@ADDR:RESET;...` on I2C 0, each with its active-low reset on a
  GPIO; the first is the VI's input 0. The model takes the driver's frame
  protocol as it runs here (the comment above `AK_ISP_PREGS` in
  `hw/misc/ak-isp.c` has the registers): continuous capture (GEN_CTRL bit
  13) or one frame per capture start, the slot each channel writes reported
  at the target line (STATUS 16, slot ids 23:18) and the frame end after
  (bit 0), the slot's bit in `0x404` cleared when it is filled, channels on by
  `0x408` / `0x410` bit 29. Frames need the MIPI receiver enabled and
  streaming. The picture is the test pattern at the channel's size, lit
  by the sensor's exposure and `light` as on the ISP2; the table's input
  crop, gamma, white balance and YUV effect are not read on this part.
  - **The statistics** the vendor AE and AWB read (OpenIPC/majestic#420 on
    the AV100) are written beside each frame, as the oQo ICF001's AV100
    `ak_isp.ko` (isp_drv_lib V0.2.43; the V0.2.30 of an EV300L / AV100
    owner dump, r-8j92bnzv, reads the histograms and AWB zones at the same
    offsets) reads them: `_get_raw_hist()`,
    `_get_rgb_hist()`, `_get_yuv_hist()`, `_get_3dnr_stat()`,
    `_get_af_stat()` and `_get_awb_stat_result()` give the layout, each
    block on an 8-byte boundary, and `_isp_vo_set_stat_addr()` the
    addresses:

    | words | what | |
    |---|---|---|
    | 0..255, 256 | raw (green) histogram, its sum | written: AE meters sum / count |
    | 258..513, 514 | RGB histogram, its sum | written |
    | 516..771, 772 | Y histogram of the picture, its sum | written |
    | 774..1157 | 3D-NR, 24 rows of 16 words | not written |
    | 1158..1162 | AF | not written |
    | 1166..1205 | ten AWB zones: R, G, B, count | written (grey samples, as on the ISP2) |
    | 1206.. | 24 x 32 AWB blocks of R, G, B | not written: what they count is not known |

    Slot 0's address is register block 5 word 34, bits 29:0, the driver
    keeping 31:30 (DDR is put back, as for the OSD); slots 1..3 block 1
    words 58..60, as on the EV300. That is the raw-sensor layout: the
    driver's other one (its input flags' bit 2, no raw: the Y histogram at
    word 0 and no AWB) is not modelled. The zone weights are not read here,
    so every zone is metered alike, over the whole frame. So
    `/proc/umap/isp0`'s `AvgLumi` follows the scene, and
    `qom-set /machine/isp light 1` takes the AE to its digital gains,
    which majestic reads as night. The MIS4001 driver writes its exposure
    at `0x3100`..`0x3101` and its gain index at `0x3102`
    (`mis4001_updata_exp_time_func()` / `mis4001_update_a_gain_func()`),
    where `imagedesign-mis` reads them. The ISP's own digital gain is not
    applied, as on the ISP2.
  The frame is the sensor's output window from its registers: a sensor
  model that reports none sends no frames ("capture is on and the sensor
  sends no frames"). The oQo ICF001's MIS4001 (`mis4001@0x30:23`) has its
  window at `0x3110`..`0x3117` and VTS at `0x310C`, not where the MIS2009's
  are, which its tuning's 165-register table writes (rows `0xFC`..`0x69D`,
  columns `0x10`..`0xA0F`); `imagedesign-mis` reads them there for ID
  `0x1311`, latches the VTS at frame start as the MIS2009's, and times
  the frame at 30000 rows a second: with that table the camera's driver
  reads VTS 1500 back and reports 20 fps (OpenIPC/firmware#3242).
  - **Two SC1346 behind a MIPI switch**, the V380 dual-lens board
    (OpenIPC/firmware#3312, `hwname=EV3L_V2`):
    `sensors=sc1346@0x30:19;sc1346@0x30:18`. Both answer at 0x30 out of
    reset: the vendor driver (`multi_cis_switch=1`, `addr0=0x32 addr1=0x31`)
    brings each up at 0x30 while it holds the other in reset and moves it
    with the SC1346's address register (0x3004), and on the generic tree it
    probes both nodes there too. GPIO 17 (`cis0-switch-sel-gpio`) is wired
    to the switch: low the first sensor's lanes, high the second's, taken
    as low until the kernel drives it (a pull-down; not measured). The
    second sensor's bars run the other way, so a frame names its lens;
    `qom-get /machine/isp lens-frames0` / `lens-frames1` count them. A
    sensor held in reset leaves the bus, so the one being moved can take
    the other's address.
  - **What it shows.** With the switch tree and the stock module options,
    `libplat_vi` alternates the two only when both devices are opened with
    `interf_mode = VI_INTF_DUAL_MIPI_2` (the kernel logs `set_dual_mode
    dual:1`): one-shot captures, GPIO 17 flipping between frames, both
    inputs about 19 fps. With `interf_mode` 0 the switch is never driven
    and the second input never captures; whether the first does depends
    on the order the two are started (opened one after the other, it
    completes two frames and stops; opened as majestic opens them, it
    runs). On the camera neither delivers: both sensors are FSYNC slaves
    (0x3222 = 2), and only the dual path reprograms PWM0 (timer 0, SYSCTRL
    0xB4 / 0xB8) from `ak_pwm_char`'s default to the capture trigger. The
    model does not gate slave sensors on that trigger. On the generic tree, with both sensors bound
    and only input 0 streaming, capture is continuous and runs at 25 fps;
    streaming input 1 there oopses in `mipi_csi_rx_init` (this part's
    `ak_isp` maps no second receiver).
- **The AK3918EV300 camera input** is the HeimVision PE3020-W's
  (`ak3918ev300-heimvision-pe3020w.dts`, OpenIPC/builder#234): the JX-F37
  on I2C 0 at 0x40, its active-low reset on GPIO 79. The sensor model
  (`hisi-f37`) has a `reset-n` input: while the pad is low it answers
  nothing (the ID reads `0xff/0xff`, as it did on the camera with the
  EVB's GPIO 49 in its device tree) and comes back with its registers at
  their defaults. `sensor=` picks another catalogue sensor and
  `sensor-reset=N|none` the GPIO (the TECKIN TC100: `sensor=jxf23,
  sensor-reset=49`). The released PE3020-W image probes it as on the
  camera:

  ```
  f22_set_power_on
  aksensor 0-0030: probe_sensors Probing Sensor ID: 0xf37
  f22_set_power_on
  ak_camera 20000000.isp: AK Camera driver attached to camera 0
  ak_camera 20000000.isp: AK Camera driver detached from camera 0
  ak_camera 20000000.isp: AK Camera driver loaded
  ```

  and when Majestic opens `/dev/video0`, `ak_camera 20000000.isp: ISP
  tuning /etc/sensor/jxf37.conf, 2 styles` (in the kernel log; the console
  is quiet by then). That release's Majestic then stops where the camera
  did: `anyka: sensor 1920x1080@25`, `/proc/self/pagemap reports no frame
  numbers ...`, `Cannot start SDK`, before it starts the ISP.
- **The EV200 camera pipeline end to end**: with both models, OpenIPC's
  ak3918ev200 image boots to `ak-venc` on `/dev/video0` and `ak-cam` on
  `/dev/video1` / `/dev/video2` as on the board, and Majestic's EV200 path
  streams H.264 over RTSP (main and sub) and serves JPEG snapshots. The
  capture pool is the video memory above `mem=` and has no struct pages,
  so the kernel cannot export its buffers as dma-bufs (`failed to get
  scatterlist from DMA API`): hand them to the encoder as USERPTR.

## AK3918AV130

The one AV130 seen is a raw 8 MiB read sent to openipc.org (owner report
r-5uwdebux). It was taken for an AV100 at first -- its U-Boot is the AV100
SDK's 2019.10.0-V4.0.27 and its header magic `AKH322LS` -- but both its DTs
say `anyka,ak3918av130` (board `EVB_CBDM_AK3918av130`; U-Boot finds 64 MiB,
the AV130N), and the
blocks it drives are not the AV100's:

- **The header.** Payload length `0x40000` from flash `0x200` to
  `0x80DFFC00`: the 0x400 bytes of secure-boot space go first, so flash
  `0x600` lands at `0x80E00000`, which is where U-Boot is linked. The ROM
  enters at the load address and runs through the zeroes (`andeq`) to it.
  Its script ends with the three-word `0x66668880` op; read as a pair, it
  became a store of `0x88888888` to `0xFFFFFFFB` and a data abort in the ROM.
- **Interrupt controller and timers** at `0x21100000`
  (`hw/misc/ak-av130-intc.c`; the SDK kernel's `ak_irq_v2.c` and
  `ak_timer_common.h` under `CONFIG_MACH_AK3918AV130`). The system
  controller no longer takes the interrupts:
  - **Top bank:** `+0x00` FIQ mask, `+0x04` IRQ mask (1 = enabled),
    `+0x08` status. Devices keep the old numbers (MCI 4/5, SFC 8, UART0 10,
    GPIO 15, MAC 16).
  - **Sub-banks** behind it, each a mask/status pair: TWI (I2C) at
    `+0x0C`/`+0x10` on top bit 13, SSS `+0x14` (bit 17), NSS `+0x1C`
    (bit 0), ISS `+0x24` (bit 1), ESS `+0x2C` (bit 2). A DT specifier is
    `<bit bank>`. The system controller's sub-bank (bank 1, `0x0800002C`)
    is not modelled.
  - **Five timers** at `+0x10000 + n * 0x1000`, 12 MHz, counting down, on
    top bits 27-31. Registers: `LOAD`, `VALUE`, `CTRL` (0 enable, 2:1
    free / periodic / one-shot, 3 reload now), `INTCLR`, `INT_EN`, `DIV`,
    `INT_STA`. Timer 0 is U-Boot's `get_timer()` and the kernel's
    clocksource, timer 1 its clock event. Without them U-Boot's first
    `udelay` never returns and the kernel never ticks.
- **UART** (`anyka,ak3918av100plus-uart` in the U-Boot DT,
  `anyka,ak3918av130-uart0` in the kernel's, at the old addresses): a FIFO
  UART with a data register, which can also write what it receives into
  the L2 ring the older UARTs use (`ak-uart2` in `hw/char/ak-uart.c`, from
  the SDK's `ak_serialv2.c` and `ak_uartv2.c`):
  - `CFG` bits 28/29 clear the RX/TX FIFO and clear themselves; the
    kernel waits on 28 when the console opens.
  - Status: TX empty (1) and TX end (17) after a send; RX threshold (8),
    break (9) and timeout (10). `0x20` enables each status bit as an
    interrupt.
  - U-Boot reads received bytes from the data register (`+0x0C`); the
    threshold and timeout stay raised while bytes wait. The kernel sets
    `+0x1C` bit 17 and copies them out of the 128-byte ring at L2
    `0x1080 + 0x100 n` instead, finding how far the UART got from the
    count in `+0x04` bits 27:16 (bytes since the last threshold event) and
    the threshold events it has taken. Clearing the ring's L2 buffer
    (`CONBUF8_15` bit 17 + 2n) starts the ring at 0; turning the threshold
    off starts the count at 0. Without this the console took no input: the
    driver read a count of 0, and copied nothing.
  - A break raises status 9 with a NUL (OpenIPC/linux#384).
- **SPI flash controller** `sfc@20120000` (`hw/ssi/ak-sfc.c`), where the
  older parts had SPI0: a list of command banks (`0x200 + 0x40 n`: opcode,
  address, mode, data, match mask / data, interface, lengths) that it runs
  against the boot NOR on its SSI bus, one chip-select frame each. Data
  moves through a bank's own register (up to 4 bytes: RDID, status), the
  `0x184` FIFO, or L2 common buffer 1 by DMA (BUFASSIGN device 0, 64-byte
  blocks), which is how U-Boot reads the kernel. A bank with bit 27 polls
  (RDSR until WIP is clear). `0x0D0` bit 4 is done (write 1 to clear),
  `0x100` bit 1 acknowledges the XIP stop, bit 4 resets the FIFO. The XIP
  window at `0x30000000` reads with 0x03; this U-Boot never uses it. All
  of it from the U-Boot driver's behaviour; no datasheet.
- **USB** (`usb@20200000`, interrupts 18 and 19): a Mentor MUSB core,
  modelled as a host with one port (`hw/usb/hcd-musb.c`, QEMU v9.0.0's
  model that upstream dropped with the TUSB6010 boards, behind `ak-usb`).
  `-device <usb device>,port=1` plugs into it. The `port=1` matters: without
  it QEMU puts a full-speed `usb-hub` on the only port, and the device is
  enumerated behind it at full speed. The vendor's prebuilt `ak_hcd`
  (`ak_otg_hshcd.c`) drives the core in ways the upstream model did not
  follow, so the model changed in five places:
  - it writes the CSRs a byte at a time, and a write to a CSR's high byte
    does not resend its packet;
  - it runs EP0 with INTRTXE clear and polls INTRTX, so INTRTX/INTRRX
    latch whatever the enables say;
  - it names the device in FADDR, as a core built without multipoint does;
  - every REQPKT is an IN token, so a control transfer's status stage
    reaches the device;
  - FLUSHFIFO is a strobe.

  The DMA block at `+0x200` moves data through the second L2 controller
  as on the AV100 (above), but only the AV100 has been run with bulk
  traffic. With a device on the port the
  machine does not migrate, because the transfer state is not in the
  stream; with the port empty it does. With
  `-device atbm-wifi,pid=0x6162,port=1`, the high-speed ATBM6132 as the
  Yoton WS03 has it (OpenIPC/firmware#2962), the vendor's
  `usb-common`/`usbcore`/`ak_hcd` enumerate `007a:6162`.
  OpenIPC's own `usbcore` gives the board's
  `USB_PID_IN(OverFlow): len=18, ep->length=0` / `device descriptor
  read/64, error -75` until `struct usb_device` is laid out the SDK's way.
  The cause: the SDK kernel moves `dev` to the end, and `ak_hcd` reads
  `ep_in[]` at offset 136.
- **Elsewhere:** the GMAC is at `0x20240000` (`ethernet@0x20240000`), and
  the I2C interrupts are on the TWI bank.
- **Result:** U-Boot detects the GD25Q64, loads its environment, reads the
  4.4.302-cip94 kernel (checksum OK) and the DT, and starts it. The kernel
  brings up `ttySAK0`, reads the NOR through the SFC v2 by L2 DMA
  (`Anyka SFCv2 driver register success`), mounts the squashfs root, and
  reaches `AnyCloud-uc1_1 login:`. The vendor modules load. The app's
  `device_id_decryption` step then fails ("Read and decrypt failed",
  eleven tries) and its daemon asks for a reboot. It never touches the
  crypto engine at `0x20180000` (no access, and neither `ak_crypto.ko` nor
  `cryptodev.ko` is loaded); what it misses is its encrypted device ID.
  That is left failing on purpose: making it succeed would recover a
  camera's cloud identity from an owner's dump.
- **Reboot** (`ak_pm.c`, `L2_LINK(standby)` with `param1` set, entered
  from `ak3918av130_restart()` through `l2_exec_buf()`): the kernel copies
  the code into L2 memory, prints `Y` when the copy checks out, and jumps
  to it at its mapping, `AK_VA_L2MEM` = `0xF1000000`.
  `REBOOT_DISABLE_CACHE_MMU()` then turns the MMU off with an `mcr`. The
  next instruction, `mov pc` to the same code at `0x480000xx`, is one the
  ARM926 has already fetched; QEMU fetches it again, at physical
  `0xF1000000`, so the machine maps L2 memory there too.
  `REBOOT_SELF_REFRESH()` then puts the DRAM in self-refresh (`ak-ddrc`:
  `0x21000010` bit 23 reads back done) and starts the watchdog
  (`SYSCTRL +0xE4 = 0x55000009`, `+0xE8 = 0xAA000003`), whose reset
  boots the flash again. On the dump this is a loop: login, the
  device-ID step, a watchdog reset about every ten seconds.
- **OpenIPC's AV130 image** boots without a U-Boot of its own: its
  uImage with `-kernel`, its rootfs at `0x250000` of an 8 MiB
  `flash-file=`, and `-append 'console=ttySAK0,115200n8 root=/dev/mtdblock3
  rootfstype=squashfs init=/init mem=64M memsize=64M
  mtdparts=spi-nor:256k(boot),64k(env),2048k(kernel),5120k(rootfs),-(rootfs_data)'`
  (`ak3918av130-demb.dts`'s defaults). It reaches `login:` and takes
  console input; `reboot` brings it back through the watchdog.
- **Not modelled:** the crypto engine itself, the system controller's
  interrupt bank, and the XIP windows. The DT also has a data mover
  (`0x21120000`) and a remote processor (`0x21102000`).

¹ The AV100's. The AV130's is at SYSCTRL `+0x3FC` (`0x56573500`), where ipctool reads it.

## Dumps

Vendor firmware, each booted with `flash-file=` on a copy:

| Dump | Machine | Result |
|---|---|---|
| `3918.bin` (AK3918EV300, U-Boot AK_V3.0.08) | `ak3918ev300` | root shell (`root`, no password); `/dev/mtdblock1/4/6` md5 match the image; partition C's squashfs id table is erased in the dump itself |
| `qh64.Bin` (EV300) | `ak3918ev300` | login; same truncated partition C |
| `25Q64JVS.BIN` (V380E, EV300) | `ak3918ev300` | login, vendor app |
| `fullflash_…_ZB25VQ64_…_AK3916EV301` | `ak3916ev300` | login, Tuya app |
| `V380E2_…` (AK3918EV200 + U-Boot) | `ak3918ev200` | login, vendor app with audio decode |
| `fullflash_…_MX25L6405D_…_AK3918EV200` (spiboot) | `ak3918ev200` | login, vendor app |
| `win25q64jvs10_…` (EV200, spiboot) | `ak3918ev200` | login; an old audio library reports `CHIP(106552) unsupported` |
| an AK3918EV201 camera with AliOS Things (4 MiB BY25Q32ES; header `AKSH_240`, U-Boot 2019.10.0-V4.0.25 `S200W_EVB_CBD_AK3918EV201`, DTB `anyka,ak39ev200`) | `ak3918ev200`, `sensor=sc1346` | AOS-R-3.4.3 mounts its romfs and littlefs partitions and starts the vendor app: the `sc1346` driver takes the sensor, the ISP opens at 1280x720, eth0 links. Its clock code sets the CSI SCLK divider in SYSCTRL `+0x18` (bits 15:10, enable 18) and waits for bit 19, the divider's "valid", to clear, as the model now does. No model for its ATBM603x SDIO Wi-Fi (the app retries it), the audio DAC or the RTC |
| `full.bin` (AK3919EV330, U-Boot AK_V3.1.00, 4.4.192) | `ak3919ev330` | login, `anyka_ipc`; its nginx answers HTTP over the emulated Ethernet (static 192.168.1.88) |
| `AK3918_V300s_dumps.zip`, `AK3918_V330L_dumps.zip` (AK3918EV330, U-Boot V3.1.28, 4.4.192; partitions only) | `ak3918ev330` | assembled at the `mtdparts` offsets: login; ENV, CONFIG and APP are not in the zips, so `/usr` (and `ak_eth.ko`) is missing. Flash BY25Q64A (`0x684017`) |
| gzhongshi HVT3610S3 QQ-WiFi v2.0 (AK3918EV300L, U-Boot 2019.10.0-V4.0.25, 4.4.282, XM25QH64C; ipctool backup, rebuilt into a raw image) | `ak3918ev300l` | `GZhongshi login:`, vendor app (no sensor answers on I2C); vendor U-Boot `sf probe/read/erase/write` and `reset` (watchdog) work; matches the board's own boot log up to the PHY (absent on the board) |
| `XM25QH64A@SOIC8.BIN` | — | the dump has bit errors throughout (`consold=ttyS@K0`); not bootable |
| AnyCloud39AV100 SDK V1.12 firmware, assembled into an 8 MiB image (`qemu-boot/anyka-sdk-image.py`): the SDK's own U-Boot 2019.10.0-V4.0.27 (`ak3918av100_nor_defconfig`) under an `ANYKA322` header with the burn tool's 64 MiB DDR script, `image/uImage` (vendor 4.4.282), `EVB_CBDM_AK3918AV100N_V1.0.0.dtb`, `root.sqsh4`, `usr.jffs2`, `usr.sqsh4` at the burn-config offsets | `ak3918av100` | `anyka login:` (`ANYKA CPU AK3918AV100-A (ID 0x535335)`, GD25Q64 NOR, 8 MTD partitions, squashfs root, jffs2 config, APP mounted). The vendor modules load without crashing: `ak_rtc`, `ak_i2c`, `ak_efuse`, `ak_ion`, `ak_pcm`, `ak_isp`, `ak_venc_adapter`, `ak_npu`, `ak_eth`. (`ak_venc_bridge` and `ak_hcd` need symbols from `ak_venc_adapter` / usbcore loaded first, as the vendor scripts do.) |
| the same, `--ram 128` with `EVB_CBDM_AK3918AV100X_V1.0.0.dtb` | `ak3918av100x` | `anyka login:`, `mem=128M memsize=128M` |
| owner report r-5uwdebux (openipc.org): AK3918AV130, U-Boot 2019.10.0-V4.0.27, raw 8 MiB read | `ak3918av130` | `AnyCloud-uc1_1 login:` (4.4.302-cip94, NOR through the SFC by L2 DMA, squashfs root, the vendor modules load); then the app's device-ID decryption fails (left so on purpose, see above), its daemon asks for a reboot, and the watchdog reset boots it again: a loop of about ten seconds |

## Majestic on the nightlies

`qemu-boot/test-anyka-majestic.sh --soc ev200|ev300|ev330|av100` boots the
latest nightly as released and checks Majestic end to end; CI's
`majestic-anyka` job runs it for EV200 and EV300:

| `--soc` | Image (latest release) | Machine | Checked |
|---|---|---|---|
| `ev200` | OpenIPC/firmware `openipc.ak3918ev200-nor-lite.tgz`, `u-boot-ak3918ev200-nor.bin` | `ak3918ev200` (SC1345, `ak-isp`, `ak-h8290`) | majestic's first frame; 50 pictures of each RTSP stream decode; `/image.jpg` is the main stream's size; no `Cannot start SDK` or stuck encoder; the IR-cut on GPIO 42 (one pad) is majestic's to drive by night mode, and with `--ircut-gpios 42:41` (a bridge) by the pin search too |
| `ev300` | OpenIPC/builder `ak3918ev300_lite_heimvision-pe3020w-nor-split.tgz`, firmware's `u-boot-ak3918ev300-nor.bin` | `ak3918ev300` (JX-F37, `ak-isp ev300`, `ingenic-avpu anyka`) | the same, and P pictures as clean as I pictures in a scene that scrolls 28 rows a frame (below) |
| `ev330` | OpenIPC/firmware `openipc.ak3918ev330-nor-lite-split.tgz` and `u-boot-ak3918ev330-nor.bin`, with majestic, its json-c, init script, EULA files and the JX-F37 tuning from the `ev300` image (the generic EV330 image carries none); `--kernel` a build of OpenIPC/linux#932 until the nightly's kernel drives the EV330's ISP table and gives the encoder its ION carve-out | `ak3918ev330` (JX-F37 on GPIO 49 as OpenIPC's generic EV330 board, `ak-isp ev330`, `ingenic-avpu anyka` with the EV330's ID3 and 0x28000 of L2) | as `ev300`, the P-picture check included: a majestic that programs the 0x48000 window (W4C `0x017F`) on this core fails it, one that programs 0x28000 (`0x00D4`) passes; audio is not checked, as the generic EV330 kernel panics in its codec driver at the first capture (its clock driver sets the core PLL to 640 MHz with OD 0, `0x018203A0`, which `ak39_codec_get_asic_pll_clk()` refuses) |
| `av100` | OpenIPC/builder `ak3918av100_lite_oqo-icf001-nor-split.tgz`, firmware's `u-boot-ak3918av100-nor.bin` | `ak3918av100,sensors=mis4001@0x30:23` (the oQo ICF001: MIS5001 answering MIS4001's ID, `ak-isp aspen`, `ingenic-avpu` with the AV100's ID) | majestic's first frame; the main stream decodes (50 pictures of majestic's fragmented MP4); `/image.jpg` is a 2560x1440 JPEG (main stream in HEVC by default, as the camera runs it; in H.264 the JPEG does not fit, see the AV100 encoder above); two OSD lines in opposite corners show on their plates in the main stream's pictures and go when the OSD is off (checked on the stream: the snapshot is the same picture once its JPEG channel opens); the second stream turned on, in place, over a restart of majestic (`S95majestic stop`, until no majestic process is left, zombies included, then `start`) and over a power cycle (QMP `system_reset`): `/proc/venc/stat` has the main, 640x360 sub and MJPEG channels open and `/image.jpg` is still 2560x1440 (OpenIPC/majestic#525: needs a majestic whose AV100 sub is 640 wide, `--majestic`); busy scenes give whole JPEGs or a refusal, never one cut short, and the quality comes back after them; automatic day and night from the vendor AE's state (`/metrics` `isp_again`, day under the default light, night at `light 1`, day again at `light 100`, `/proc/umap/isp0`'s `AvgLumi` non-zero in light and lower covered); audio: majestic opens the microphone and the speaker at the camera's default 48 kHz, `/audio.pcm` carries the ADC's 1 kHz, `/play_audio`'s 440 Hz reaches the DAC; Wi-Fi (`usb-power-gpio=98`, `-device rtl8733bu-wifi`): the customizer's `wlandev`, GPIO 98 up and the dongle enumerated once, then `fw_setenv wlanssid` / `wlanpass` and `wlan0` associates (`iwgetid`) with a DHCP lease, and again at boot after the power cycle, where the memory left is reported |

The image is written to an 8 MiB NOR at OpenIPC's offsets and boots from its
own U-Boot. The root changes in four ways only: root's password is set (an
unclaimed camera streams nothing), `majestic.yaml` turns on the 640x360
second stream, the syslog is mirrored to the console, and `/etc/webui` is
made (the WebUI makes it on any page load; the pin search's journal lives
there, and majestic drives no pad it cannot first record). `--firmware`,
`--kernel` and `--majestic` take local files in place of the release's, to
try a fix before it ships. The Anyka twins need `-nic user` without
`restrict=on`, which keeps the forwarded ports' replies from returning.

The oQo ICF001 has no Ethernet: its device tree disables the MAC, and the
camera is on its USB RTL8733BU, which the row puts on the port
(`usb-power-gpio=98`, `-device rtl8733bu-wifi`, a WPA2-PSK access point
whose data goes to its own `-netdev user`). Its image is
booted as released, with its own kernel (another tree reserves memory
differently, and the vendor encoder's pools are what is measured), so on
`av100` the checks reach majestic from inside the guest: the root gets a
shell on UART 2 (`ttySAK2`, the third `-serial`, a socket), and the script
runs `curl` there against 127.0.0.1 and brings files back base64-encoded
(`gsh`, `web`). The second stream stays at the camera's default, off. What
the speaker check plays (two seconds of 440 Hz at 8 kHz) is put in the root
(`/root/tone440.pcm`) when the image is made, as the UART would take a minute
to carry it in. The split NOR layout is written as U-Boot reads it: `firmware.bin` at
`0x50000`, the root on the next 64 KiB after the uImage.

## Ethernet checks

- EV300 `3918.bin`, U-Boot: `setenv ipaddr 10.0.2.15; setenv serverip
  10.0.2.2; ping 10.0.2.2` -> `host 10.0.2.2 is alive`.
- EV300 `3918.bin`, Linux (built-in driver): `ifconfig eth0 10.0.2.15 up;
  ping -c 3 10.0.2.2` -> 0% loss, PHY ID 0x0007/0xc0f1, 100 Mbit/s.
- EV330 `full.bin`, Linux (`ak_eth.ko`): with `-netdev user,net=192.168.1.0/24,
  hostfwd=tcp::41080-192.168.1.88:80`, the camera's nginx answers from the
  host; a `filter-dump` capture shows ARP and the whole TCP exchange.

## Audio

On the EV200, the AK3918EV300 and the AV100 the kernel's `ak_pcm` ALSA card
("ADDA") works end to end (OpenIPC/majestic#418):

- `ak-adda` (0x20110000) is the codec. It takes its rate from the system
  controller's clocks:
  - DAC = PLL / (div + 1) / OSR
  - ADC = PLL / (div + 1) / 256

  The divider "valid" bits there now self-clear on every part, as the
  codec driver polls them.
- The ADC fills its L2 common buffer with a sine of `tone-hz` (1000 by
  default, 0 for silence; `qom-set /machine/adda tone-hz 440`), or with
  `-global ak-adda.adc-source=FILE` (raw s16le mono, looped).
- The DAC drains its buffer at its rate into
  `-global ak-adda.dac-sink=FILE` (raw s16le stereo).
- `ak-l2` raises a buffer's interrupt as a level, while its enable is set
  and its DMA is not busy. The kernel sets the enable after starting the
  transfer, so a playback period that went into an empty buffer at once
  still interrupts, and no DMAREQ read loses one. `ak_pcm` is the first
  user of these interrupts; SPI and MCI poll.
- The PE3020-W's device tree disables the codec, so there the card
  refuses the open (ENODEV), as on the camera.
- The AV100's codec (`anyka,ak3918av100-adc-dac`, driven by the vendor
  `ak_pcm.ko`) is the same block at the same address: its `dac_open()` /
  `adc_open()` set the same DAC_CONFIG and ADC2_CONFIG bits, its microphone
  gain is ANALOG_CTRL2 17:15, and the kernel's `ak_l2_dual.c` puts the DAC
  and ADC (devices 5 and 6 there) in the same BUFASSIGN fields. Only the
  clocks are another tree's (`ak3918av100_factor_clk.c`, `ak-adda`'s
  `clk-v2`):
  - PLL3 (0x14) = 24 MHz x (nf + 1) / (nr + 1) / (od + 1), 348.16 MHz for
    every audio rate
  - DAC = PLL3 / (0x0C 27:20 + 1) / OSR (0x70 2:0, the EV200's table)
  - ADC = PLL3 / (0x10 7:0 + 1) / (0x70 bit 31 ? 256 : 512)

  That is the rate the kernel itself reports: its 48 kHz is 48571 Hz from
  the ADC and 47719 Hz from the DAC (`playback_prepare: rate 48000
  actual_rate 47719`).

`test-anyka-majestic.sh` checks that RTSP carries the ADC's 1 kHz and that
`/play_audio`'s 440 Hz reaches the DAC; on the AV100, from inside the
guest, that `/audio.pcm` carries it, and that a majestic stopped with its
microphone and speaker open ends, so that `S95majestic stop` and `start`
bring up a new one.

## Not modelled

The MCI's L2 DMA data path, the ISP's image processing and all but its AE
and AWB statistics (EV200's, AK3918EV300's, AK3918EV330's and the
EV300L / AV100's frames and statistics are `ak-isp`; the other parts' ISP
is storage; the EV330's statistics block layout is the EV300's), the
codec's analog side and the audio codec on the parts other than the EV200,
the AK3918EV300 and the AV100 (the EV300L's has the AV100's clock tree,
but its `ak_pcm` has not been read). The EV200 and the AK3918EV300 have a sensor on I2C by default (`sc1345` /
`jxf37`); the EV300L and AV100 take theirs from `sensors=` (below). On the
EV300L and AV100 the VI at `0x21200000` and the MIPI receiver at
`0x20400000` are `ak-isp` (`aspen`, below), and on the EV300L the encoder at
`0x21400000` is `ingenic-avpu` in register mode; the AV100's second MIPI/CSI
input, the NPU (`0x21300000`) and the rest of the video pipe (`0x213`--`0x215`)
are the `ak-apb` catch-all (reads 0). The AV130 keeps the catch-all for its
VI too.

The third MCI (`mmc2` at `0x201B0000`, interrupt 22, the SDIO Wi-Fi slot) is
an `ak-mci` with no card. OpenIPC's `ak3918av100-demb` enables it. Before it
was modelled, its registers read as zeros, and `ak_mci` waited out its own
software timeout on every command ("wait cmd request complete is timeout"),
which held the boot up for minutes. That was the emulator's doing, not the
board's. With an empty slot a host reports a response timeout after the SD
spec's N_CR (64 clocks), which is what `ak-mci` does without a card.

## Building an AV100 flash image

The AnyCloud39AV100 SDK ships no U-Boot binary (the `*.bin` are gitignored).
Build it from the SDK's `os/uboot` (`ak3918av100_nor_defconfig`), then wrap
it with the header and partitions the burn tool writes:

```
python3 qemu-boot/anyka-sdk-image.py <sdk> <u-boot.bin> flash.bin --ram 64
bash qemu-boot/run-ak3918av100.sh flash.bin ak3918av100
```

`--ram 128` with `--dtb EVB_CBDM_AK3918AV100X_V1.0.0.dtb` makes the 128 MiB
image for `ak3918av100x`. The script reads the DDR register script from the
SDK's `tools/burntool/SDK_CPU_DDR2.ini` and the DTB, kernel and rootfs from
the SDK's `image/`.
