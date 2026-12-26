# RTS3903 (Realtek / Lexra RLX4181) — WIP bring-up notes

Target camera: **PS-Link PST-G90B** (board `P03RT2H1N-V1.1`, Realtek RTS3903, 8 MB SPI NOR, 64 MB RAM, SC1245 sensor).

Status: **not booting in qemu-bench yet**. This document captures what is known from the stock firmware dump and what is needed.

## Stock firmware dump layout (16 MB SPI NOR, `m25p80`)

From U-Boot env / ipctool (`mtdparts=m25p80:256k(boot),64k(conf),1728k(kernel),1M(rom),2M(rootfs),3008k(ipc),64k(conf.bak),-@0(all)`):

| name | offset | size | notes |
| --- | ---: | ---: | --- |
| boot | 0x000000 | 0x040000 | U-Boot 2014.01-v1.2 |
| conf | 0x040000 | 0x010000 | config |
| kernel | 0x050000 | 0x1b0000 | uImage, Linux 3.10.27, MIPS, load/entry `0x804bfc10`, uncompressed payload |
| rom | 0x200000 | 0x100000 | jffs2 `/rom` |
| rootfs | 0x300000 | 0x200000 | squashfs, root `/dev/mtdblock4 ro` |
| ipc | 0x500000 | 0x2f0000 | squashfs `/ipc` (Gwelltimes app `25.00.00.66`) |
| conf.bak | 0x7f0000 | 0x010000 | config backup |
| all | 0x000000 | 0x800000 | whole chip (dump is 16 MB = two 8 MB mirrors) |

U-Boot boot:
```
sf probe; sf read ${loadaddr} 0x050000 0x1B0000; bootm
bootargs=console=ttyS1,115200 rts-quadspi.channels=dual mtdparts=${mtdparts} root=/dev/mtdblock4 ro rootfstype=squashfs
```

## SoC facts (from running camera / vmlinux strings)

- CPU: Lexra/Taroko RLX4181 (MIPS32r1-compatible userspace, but **not** a standard MIPS core) — `cpu model: Taroko V0.2  FPU V0.1`, `system type: RLX Linux for IPCam Platform`, `mips_id/prid 0xdc02`.
- Kernel: `Linux version 3.10.27 (PREEMPT Wed Oct 31 14:32:30 CST 2018)`; toolchain `gcc 4.8.5 20150209 (prerelease) (Realtek RSDK-4.8.5p1 Build 2521)`, uClibc 0.9.33.
- SPI NOR: `25q64`, 8 MB, dual-channel (`rts-quadspi.channels=dual`), driver names `rts3903-qspi` / `rts_quadspi`.
- RAM: 64 MB.
- Sensor: SC1245 (1280x720).
- Ethernet MAC example: `4c:b0:08:52:c0:44`.
- Observed drivers in vmlinux: `rts3903-isp`, `rts3903-h264`, `rts3903-mjpeg`, `rts3903-osd2`, `rts3903-sdhc`, `rts3903-acodec`, `rlx-codec`, `rts3903-adma`, `rts3903-adai`, `RTSX_WDT`, 8250 serial.

## Good dump

Use `r-vhhi3ksf-backup.bin` (ipctool backup from a working twin camera): kernel uImage has valid CRCs and matches the stock 3.10.27 image. The older `flash16m.bin` has a corrupt kernel partition (dcrc mismatch).

## Blockers

1. **CPU emulation**. RTS3903 uses a Lexra RLX4181 core. Stock QEMU TCG does not model Lexra behavior. A reference Lexra RLX4181 QEMU 8.2.2 patch exists (RTL8196E / Sengled hub): https://github.com/lostallmymoney/lexra_rlx4181_qemu_8.2.2_project (GPL-2.0, `rlx4181` CPU + `rtl8196e` machine). Porting/adapting the CPU model to qemu-bench's QEMU base is the first hard step.
2. **SoC peripherals**. Need at least: memory map/DDR init, interrupt controller, timer, UART (`ttyS1`), RTS quad-SPI NOR controller (for boot/MTD), GPIO/watchdog as needed. Reference: vendor U-Boot strings, boot log, SDK headers.
3. **Kernel source**. No public RTS3903 Linux 3.10.27 RLX vendor kernel source found. OpenIPC port should start from a 3.10 base with RTS3903 platform support added (WIP in TheDayG0ne/linux `realtek-rts3903` branch) and/or vendor-kernel + OpenIPC userspace.

## Suggested next steps

- Port `rlx4181` CPU support from the lexra-qemu patch into qemu-bench's QEMU tree (mipsel-softmmu).
- Model minimal RTS3903 SoC peripherals starting from UART + timer + memory map, then SPI NOR.
- Obtain a healthy kernel (from ipctool backup) and boot with:
  `qemu-system-mipsel -M rts3903 -m 64M -nographic -kernel <uImage|vmlinux> -drive if=mtd,file=flash16m.bin,format=raw -append "..."`
- Once vendor kernel boots to shell, switch rootfs to OpenIPC (squashfs/overlay) built with Realtek RSDK 4.8.5 for mips32r1/uClibc.
- Develop own OpenIPC-compatible Linux 3.10.27 kernel for RTS3903 (RLX4181/Taroko + RTS3903 platform drivers) as source becomes available.
