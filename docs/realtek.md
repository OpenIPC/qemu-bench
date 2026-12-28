# Realtek RTS3903 (`rts3903`, `qemu-system-mipsel`)

An IP-camera SoC around a Lexra **Taroko** core (rx5281), the second MIPS
family here. The machine boots a stock camera's whole SPI NOR image: its own
U-Boot 2014.01, Realtek's Linux 3.10.27, the squashfs root and a BusyBox
shell. The camera it was brought up on is a PS-Link PST-G90B (board
`P03RT2H1N-V1.1`, 8 MiB SPI NOR, 64 MiB of DRAM, SC1245 sensor).

```bash
bash qemu-boot/run-rts3903-dump.sh dump.bin        # works on a copy
# or, with writes going back into the file:
qemu-system-mipsel -M rts3903,flash-file=dump.bin -nographic \
    -nic user,hostfwd=tcp::8080-:80
```

Press Enter at `Please press Enter to activate this console`. That is about
9 s after the start.

| | |
|---|---|
| `flash-file=` | an 8 or 16 MiB image; erases and programs go back into it |
| `-kernel uImage` | skips U-Boot; `-append` replaces the default `bootargs` |
| `-drive if=sd,format=raw,file=card.img` | an SD card |
| `-device usb-storage,drive=...,port=1` | a USB device on the one host port |
| `sensor=NAME` | an image sensor from the catalogue on the I2C bus |

A 16 MiB programmer's read of an 8 MiB chip holds the chip twice: cut it to
the first half. An ipctool backup has to be flattened (each partition is a
32-bit length and that many bytes, after the YAML and a NUL);
`run-rts3903-dump.sh` does both.

## What works, and what does not

Tried with the stock firmware: U-Boot's DDR set-up and memory sizing, `sf`
and `bootm`; every partition mounted, JFFS2 written and kept over a reboot;
`reboot`, through the watchdog; Ethernet with DHCP; an SD card written and
read; a USB stick enumerated at high speed.

**The camera itself is not modelled**: ISP, MIPI, H.264 (a Hantro H1,
`hx280enc`), JPEG and OSD. Their drivers load and report no hardware. The
vendor application starts, fails to load the ISP firmware, stops feeding the
watchdog, and the camera resets about 20 s into each boot. Neither are the
audio codec and I2S, the crypto engine and the USB device port. `-d unimp`
lists every access to a block with no model.

The board's SC1245 is not in the sensor catalogue: its chip ID is still to
be confirmed.

`qemu/tests/test-realtek-rts.py` checks the devices and the CPU without any
firmware, and is what CI runs. No OpenIPC release exists for this chip, and a
vendor dump cannot be published, so CI does not boot one.

## CPU

`taroko` in `qemu/patches/0039`: PRId `0xdc02`, MIPS32r1 with MIPS16, a
64-entry TLB, 32K / 16K caches and an FPU (FIR `0x01730001`). It differs from
a MIPS core in ways the kernel and every program depend on:

- **TLB and Status.** EntryLo and the KU/IE stack in Status[5:0] have the
  R3000 layout. The exception base is EBase, the general vector at +0x80.
- **LOPI.** Interrupts 8 to 15 are eight lines of Lexra's own, with their
  masks and vectors in LXC0 registers (`mflxc0` / `mtlxc0`). The CP0 timer is
  the last one. Count runs at the CPU clock, not half of it.
- **UserLocal** is LXC0 register 8. Programs read it with `mflxc0 rt, $8`,
  not `rdhwr`; without it nothing in uClibc gets past its first TLS access.
- **`mazl`** (`0xF0000006`): LO = rs[15:0] × rt[15:0], signed. The compiler
  uses it for ordinary 16-bit products.
- **`mthc1` / `mfhc1`**, which QEMU otherwise keeps for MIPS32r2.
- **Radiax**, the DSP extension under major opcode `0x1F`: accumulators
  m0-m3, twin loads and stores, circular buffers and a hardware loop
  (LPS0 / LPE0 / LPC0, count + 1 passes). In MMD only the fractional mode is
  modelled; the others are logged. The arithmetic follows published
  descriptions of the instructions and was not compared with a chip.

## Map

From the vendor kernel's `arch/rlx/bsp/bspchip.h`. IRQ 0-7 are the CPU's
interrupt lines, 8-15 LOPI 0-7.

| Address | IRQ | Block | Model |
|---|---|---|---|
| `0x18010000`, `0x18080000` | | DDR controller, PHY | `rts-ddrc`: the status U-Boot waits for |
| `0x18020000` | 4 | DW_ahb_dmac | `fh-ahb-dmac` (U-Boot copies the kernel with it) |
| `0x18030000` | 5 | quad SPI flash controller | `rts-qspi` |
| `0x18040000` | 13 | ISP | – |
| `0x18060000` | 12 | H.264 encoder | – |
| `0x18100000`, `0x18180000` | 11 | EHCI, OHCI (one port) | QEMU's |
| `0x18300000` | 9 | SD host, a Realtek card-reader core | `rts-sdhc` |
| `0x18400000` | 10 | RTL8168-type Ethernet | `rts-r8168` |
| `0x18500000` | 14 | audio | – |
| `0x18600000` | 8 | crypto | – |
| `0x18800000` | 6 | GPIO, pin control | `rts-gpio` |
| `0x18810000` + n × `0x100` | 6 | 3 × 16550; the console is the second | `serial-mm` |
| `0x18820000`, `0x18840000`, `0x18850000`, `0x18870000` | 6 | PWM, SAR ADC, RTC, their interrupts | `rts-xb2` |
| `0x18860000` | | resets, clocks, PLLs, watchdog, chip ID | `rts-sysctl` |
| `0x18880000` | 6 | DesignWare I2C | `dw-i2c` |
| `0x1FC00000` | | the flash, readable in place | copied at each reset |

Details that cost time:

- **The clocks must read as U-Boot leaves them**, also with `-kernel`. The
  kernel recomputes its timer rate from the PLL and CPU divider registers;
  read as zero they give 25 MHz and guest time runs ten times too fast.
- **DRAM repeats** through the bottom 256 MiB. U-Boot sizes it by writing
  below 256, 128 and 64 MiB and looking at what survives.
- **GPIO 22 is the reset key**, active low. Read as 0, the start script
  believes it is held down. `-global rts-gpio.inputs=` sets the pins.
- **SD.** A register at `0xFF55` says that the clock is stable; the driver
  gives up on the card without it. The start script unloads the SD driver and
  loads it again later.

## Flash layout

From the stock U-Boot environment:

| name | offset | size | |
|---|---:|---:|---|
| boot | `0x000000` | `0x040000` | U-Boot, run in place from `0x490` |
| conf | `0x040000` | `0x010000` | |
| kernel | `0x050000` | `0x1b0000` | uImage, load and entry `0x804bfc10`, unpacks itself |
| rom | `0x200000` | `0x100000` | JFFS2, `/rom` |
| rootfs | `0x300000` | `0x200000` | squashfs, `/dev/mtdblock4` |
| ipc | `0x500000` | `0x2f0000` | squashfs, the application |
| conf.bak | `0x7f0000` | `0x010000` | |

## Sources

- Linux 3.10.27 for the RTS3903, with `arch/rlx` and the platform drivers:
  TP-Link's GPL release for the Tapo C200, `slp-sp-target-src/rts3903`.
- U-Boot 2016.11 with `board/realtek/rts3903` (DDR set-up, SPI and DMA
  drivers): D-Link's GPL release for the DCS-6100LH, `rts3903_sdk_v3.1.1`.
- Lexra instruction encodings:
  [binutils 2.24 patch](https://gist.github.com/hackpascal/c07dd5e3745f90b45e5ed6c1e86fde41).
- The CPU patch started from
  [an RLX4181 port for QEMU 8.2.2](https://github.com/lostallmymoney/lexra_rlx4181_qemu_8.2.2_project)
  (RTL8196E, GPL-2.0).
