# qemu-bench — QEMU models of IP-camera, DVR/NVR and STB SoCs

QEMU machine and device models for the SoCs inside surveillance cameras,
recorders and set-top boxes, targeting QEMU v10.2.0. Boots unmodified
[OpenIPC](https://openipc.org/) firmware and vendor SDK kernels to a full Linux
userspace, so firmware can be developed and tested without the hardware on the
desk. Vendor families covered:

- **HiSilicon** V1–V5 IPC, DVR/NVR and STB SoCs, plus their Goke/XMedia
  rebrands (GK7205, GK7206, …) — the table-driven core
- **Xiongmai** XM510 / XM530 / XM550, and XM530V200 / XM533 / XM535
- **Goke** GK7101 / GK7102 and the GK710xS die
- **Anyka** AK39xx
- **SigmaStar / MStar** infinity2m (SSD201, SSD202D, SSR621Q), Ifado (SSC375), infinity3 (MSC313E, MSC316) and the infinity6 family (SSC325, SSC33x, SSC30Kx, SSC338Q, SSC37x, SSC378x)
- **Novatek** NT9856x, NT9852x, NT98532/NT98533, NT9832x, NT98332 and NT98633
- **Allwinner** V831 / V833
- **Fullhan** FH8852 / FH8856 (V100 and V200), FH8858V200, FH865x,
  FH8626V100, FH8626V200, FH8852V201, FH8632
- **Molchip** FY01 (MC6630, MC6830) and FY10P (MC6850) DVR / NVR SoCs
- **Grain Media** GM8126, GM8135S, GM8136, GM8136S, GM8138S
- **Ambarella** S3L
- **Ingenic** T10, T20, T21, T23, T30, T31 (XBurst1), T40, T41 (XBurst2) and
  the A1 NVR (XBurst2) — MIPS
- **Realtek** RTS3903 (Lexra Taroko) — MIPS

The project was called `qemu-hisilicon` until the other families arrived;
GitHub redirects the old URL.

Builds three QEMU targets:
- `qemu-system-arm` — 34 IPC + 11 DVR/NVR + 1 STB (ARMv7-A) + 9 Xiongmai + 4 Goke GK710x/GK710xS (ARM1176) + 9 Anyka AK39xx (ARM926) + 31 SigmaStar (Cortex-A7, or `max` for the A32, A35 and A53 parts) + 4 Novatek NT9856x (Cortex-A9) + 4 Novatek NT9852x (2x Cortex-A9) + 2 Novatek NT9832x (2x Cortex-A9) + 2 Novatek NT98532/NT98533 (Cortex-A7 for the A32) + 2 Allwinner V83x (Cortex-A7) + 2 Molchip (2x Cortex-A7) + 7 Fullhan (ARM1176) + 6 Fullhan FH865x / FT-C203 / FH8626V200 / FH8852V201 (Cortex-A7) + 5 Grain Media GM8126 / GM813x (FA626TE, FA726TE) + 1 Ambarella S3L (Cortex-A9) + 2 Axera AX620Q/AX620U (Cortex-A7)
- `qemu-system-aarch64` — 3 IPC + 1 STB (ARMv8-A, Cortex-A53/A55) + 2 Novatek NT98332/NT98633 (Cortex-A53) + 2 Axera AX630C/AX620E (Cortex-A53)
- `qemu-system-mipsel` — 6 Ingenic XBurst1 + 3 Ingenic XBurst2 (dual-core) + 1 Realtek RTS3903 (Lexra)

## Supported Machines (152 total)

### IPC family — V1 through V5 (`qemu-system-arm`)

| Machine | Generation | CPU | IRQ | Kernel | Boot tested |
|---------|-----------|-----|-----|--------|-------------|
| `hi3516cv100` | V1 | ARM926EJ-S | VIC | 3.0.8 | yes |
| `hi3518av100` | V1 | ARM926EJ-S | VIC | 3.0.8 | yes |
| `hi3518cv100` | V1 | ARM926EJ-S | VIC | 3.0.8 | yes |
| `hi3518ev100` | V1 | ARM926EJ-S | VIC | 3.0.8 | yes |
| `hi3516cv200` | V2 | ARM926EJ-S | VIC | 4.9.37 | yes |
| `hi3518ev200` | V2 | ARM926EJ-S | VIC | 4.9.37 | yes |
| `hi3516av100` | V2A | Cortex-A7 | GIC | 4.9.37 | yes |
| `hi3516dv100` | V2A | Cortex-A7 | GIC | 4.9.37 | yes |
| `hi3516cv300` | V3 | ARM926EJ-S | VIC | 3.18.20 | yes |
| `hi3516ev100` | V3 | ARM926EJ-S | VIC | 3.18.20 | yes |
| `hi3516cv500` | V3.5 | Cortex-A7 ×2 | GIC | 4.9.37 | yes |
| `hi3516dv300` | V4A | Cortex-A7 ×2 | GIC | 4.9.37 | yes |
| `hi3516av300` | V4A | Cortex-A7 ×2 | GIC | 4.9.37 | yes |
| `hi3519v101` | V3A | Cortex-A7 | GIC | 3.18.20 | yes |
| `hi3516av200` | V3A | Cortex-A7 | GIC | 3.18.20 | yes |
| `hi3516ev300` | V4 | Cortex-A7 | GIC | 4.9.37 | yes |
| `hi3516ev200` | V4 | Cortex-A7 | GIC | — | — |
| `hi3518ev300` | V4 | Cortex-A7 | GIC | — | — |
| `hi3516dv200` | V4 | Cortex-A7 | GIC | — | — |
| `gk7205v200` | V4/Goke | Cortex-A7 | GIC | — | — |
| `gk7201v200` | V4/Goke | Cortex-A7 | GIC | — | — |
| `gk7201v300` | V4/Goke | Cortex-A7 | GIC | — | — |
| `gk7205v300` | V4/Goke | Cortex-A7 | GIC | — | — |
| `gk7202v300` | V4/Goke | Cortex-A7 | GIC | — | — |
| `gk7605v100` | V4/Goke | Cortex-A7 | GIC | — | — |
| `gk7205v500` | V4/Goke V500 | Cortex-A7 | GIC | 4.9.37 | yes |
| `gk7205v510` | V4/Goke V500 | Cortex-A7 | GIC | 4.9.37 | yes |
| `gk7205v530` | V4/Goke V500 | Cortex-A7 | GIC | — | —¹ |
| `gk7202v330` | V4/Goke V500 | Cortex-A7 | GIC | — | —¹ |
| `gk7206v10` | Goke/XMedia | Cortex-A7 MP2 | GIC | 5.10 | yes² |
| `gk7206v11a` | Goke/XMedia | Cortex-A7 MP2 | GIC | 5.10 | yes² |
| `gk7206v12a` | Goke/XMedia | Cortex-A7 MP2 | GIC | 5.10 | yes² |
| `hi3516cv608` | V5 | Cortex-A7 MP2 | GIC | 5.10 | — |
| `hi3516cv610` | **V5** | Cortex-A7 MP2 | GIC | **5.10** | yes |
| `hi3516cv613` | V5 | Cortex-A7 MP2 | GIC | 5.10 | — |

¹ No OpenIPC release exists for these two yet, so there is nothing to boot
them with; they build and register. The four Goke V500 parts share the
`xmedia,sp804` timer wiring (`hisi-xmsp804.c`) that the V500 kernel needs.

² `gk7206v10`, `gk7206v11a` and `gk7206v12a` (codename "xmorca"; same die,
64 / 128 / 256 MiB embedded DDR) boot the **vendor** XMedia SDK kernel
(linux-5.10.y, `xmorca_defconfig`) and busybox userspace via
`qemu-boot/run-gk7206.sh` (an initramfs boot, or `FLASH=1` for a SPI-NOR
boot with a jffs2 root; no vendor artifacts are committed here, see the
script header). With `flash-file=` and no `-kernel` they boot OpenIPC's
U-Boot from SPI NOR (or a >16 MiB SPI NAND image): the boot ROM stand-in
reads the xmorca boot header (key area, params, auxcode, boot area) and
copies the boot area to its store address, skipping the closed auxcode's
DDR training; the loader unpacks U-Boot with `hisi-gzip` (`layout=1`).
A 16 MiB NOR with U-Boot at 0 and `firmware.bin.gk7206v12a` (from
`openipc.gk7206v12a-nor-lite-split.tgz`) at 0x50000 boots to the OpenIPC
login prompt. `tools/xm-isp-tuning/` runs the stock firmware's App code
under Unicorn to take Xiongmai's per-sensor ISP tuning out of a dump, as an
SDK PQ bin.

The three dual-core Cortex-A7 parts (`hi3516cv500`, `hi3516dv300`,
`hi3516av300`) boot both cores by default, from `-kernel` and from a
`flash-file` image alike. As on silicon, the kernel writes a reset trampoline
at physical 0 and clears CPU1's soft-reset bit in CRG `REG_CPU_SRST_CRG`
(0x78), and that bit drives CPU1's power state. `-smp 1` still works for the
vendor 4.9 kernel, but with a single GIC CPU interface no SPI reaches a CPU,
and the OpenIPC neo kernel (mainline 7.0) stalls in its driver initcalls
(#290).

An OpenIPC **neo** image (mainline 7.0) needs the memory layout its device
tree expects: 1 GiB of DDR with a 768 MiB default CMA pool, which the media
modules allocate from. The machine's own `mem=32M` and `mmz=` are for the
vendor kernel; with them `open_sys` cannot allocate, and every media module
after it dereferences NULL. Pass the layout yourself (a user `mem=` and
`mmz=` replace the machine's):

```bash
qemu-system-arm -M hi3516av300 -m 1G -kernel uImage.hi3516av300 \
    -initrd rootfs.squashfs.hi3516av300 -nographic \
    -append "console=ttyAMA0,115200 root=/dev/ram0 rootfstype=squashfs mem=1024M mmz_allocator=cma mmz=anonymous,0,0x82000000,768M"
```
The other "MP2" parts leave CPU1 offline: their vendor release methods are not
modelled yet.

### DVR/NVR family — surveillance back-end SoCs (`qemu-system-arm`)

| Machine | CPU | Kernel | Boot tested | Notes |
|---------|-----|--------|-------------|-------|
| `hi3520v100` | ARM1176 + ARM926EJ-S | 2.6.24-rt1 vendor (master and slave) | Full firmware, end to end: master to `login:`, IPCM handshake, ALPU check, NVP1104 probe and board-MCU profile pass; the 16-ch DVR app captures, encodes and records: 16 VIU channels feed the slave's encoder (16 D1 + 16 CIF H.264 streams, decodable), the GUI draws through the TDE on the VOU console, the vendor `atp8624.ko` finds a `-drive if=ide` disk on the PCI bus, Ethernet links at 100 Mb/s | 2008 DVR, two unlike cores: the ARM1176 master runs U-Boot and its kernel from parallel CFI NOR (`flash-file=`) and releases the ARM926 slave (sysctl +0x50 / +0x74, as `slavestart`), whose U-Boot boots the media kernel. A VIC per core; the cores' IPCM mailbox (`hisi-ipcm`, PL320 layout) on line 31 of each; GPIO0 (PL061) bit-banged I2C (`hisi-gpio-i2c`) with the NeoWine ALPU chip (`neowine-alpu`) and four NVP1104 video decoders (`nextchip-nvp1104`, 16 channels); the board MCU (`chardev-hisi-mcu`) on UART2 reporting the model. Video: VIU capture (`hisi-viu-v100`, 16 field-based channels, a test card per channel), VEDU0/1 H.264 encoders (`hisi-vedu` gen 1), the TDE 2D engine both cores share (`hisi-tde-v100`), the VOU display (`hisi-vou-v100`, graphic console). PCI host (`hisi-hi3520v100-pci`) with the board's Acard ATP8624 SATA controller (`atp862x`, AHCI with Acard PRDs) at slot 1; Ethernet `hisi-h2gmac` (address-FIFO MAC, 100 Mb/s PHY). `kernel-core=slave` boots a slave kernel with `-kernel`. Audio (SIO/DMAC), USB and the RTC are not modelled |
| `hi3520dv200` | Cortex-A9 | 4.9.37 backported from vendor 3.0 | yes | V1-era 0x20xxxxxx layout, 2013 legacy DVR |
| `hi3521v100`, `hi3520av100` | Cortex-A9 | U-Boot only so far | U-Boot | the Hi3520D's parent die ("godarm"): same map, SFC v300 without DMA, TOE GMAC (`xm-dwmac`, `gmac`), VO + SiI HDMI at 0x205d0000 |
| `hi3520dv300` | Cortex-A7 | 4.9.37 (Hi3521A artifact reuse) | yes | shares Hi3521A SDK base per LKML |
| `hi3520dv400` | Cortex-A7 | 3.18.20 vendor | yes | H.265 single, mobile DVR |
| `hi3521a` | Cortex-A7 | 4.9.37 from RichStrong | yes | hybrid DVR/NVR + NVP6124B I2C-stub |
| `hi3521dv100` | Cortex-A7 | 3.18.20 vendor | yes | H.265 dual-A7 sibling of Hi3521A |
| `hi3531a` | 2x Cortex-A9 | 3.10.0 vendor (OpenIPC hi3531a_lite, Xiongmai AHB7016T-MH-V2), 4.9.37 from RichStrong | yes | a9mpcore_priv, CPU1 from CRG32 bit 4, XHCI |
| `hi3531dv100` | Cortex-A9 | 3.18.20 vendor | yes | H.265 sibling of Hi3531A |
| `hi3535` | Cortex-A9 | U-Boot only (OpenIPC `hi3535` NOR image, `flash-file=`) | U-Boot | real Hi3535 map (0x20xxxxxx, DDR 0x80000000): first stage + DDR training in place, VO (hisi-vou) + SiI HDMI, TOE GMAC (xm-dwmac) |
| `hi3536` | Cortex-A17 (a15) | 4.9.37 backported from vendor 3.10 | yes | flagship — quad A17 + A7 video coproc |
| `hi3536cv100` | Cortex-A7 | 3.18.20 vendor | yes | A7 dual entry-4K NVR |
| `hi3536dv100` | Cortex-A7 | 4.9.37 from RichStrong | yes | first DVR/NVR-class machine added |

### STB family

| Machine | Target | CPU | Kernel | Boot tested |
|---------|--------|-----|--------|-------------|
| `hi3796mv100` | `qemu-system-arm` | Cortex-A7 quad | 4.9.37 backported from vendor 3.10 (HiSTB) | yes |
| `hi3798cv200` | `qemu-system-aarch64` | **Cortex-A53 quad** (ARMv8) | mainline Linux 7.1 + Poplar DT | yes |

### Xiongmai family (`qemu-system-arm`)

| Machine | CPU | IRQ | Kernel | Boot tested |
|---------|-----|-----|--------|-------------|
| `xm510` | Cortex-A5 (A9 stand-in) | PL190 VIC | 3.0.101 vendor | yes |
| `xm530` | Cortex-A5 ×2 (A9 stand-in) | GIC | 3.10.103 vendor | yes |
| `xm550` | Cortex-A5 ×2 (A9 stand-in), 128 MB | GIC | 3.10.103 vendor | yes |
| `xm530v200` | Cortex-A5 ×2 (A9 stand-in) | GIC | 3.10.103 vendor | yes³ |
| `xm533` | Cortex-A5 (A9 stand-in) | GIC | 3.10.103 vendor | yes³ |
| `xm535` | Cortex-A5 (A9 stand-in) | GIC | 3.10.103 vendor | yes³ |
| `xm232` | ARMv7 (A9 stand-in), UP | GIC | 3.10.103 vendor | yes⁵ |
| `xm8536e` | 2× Cortex-A7 (A9 stand-in) | GIC | 3.10.103 vendor | yes⁴ |
| `xm8520d` | 2× Cortex-A7 (A9 stand-in) | GIC | 3.10.103 vendor | yes⁴ |
| `xm8521dv200` | 2× Cortex-A7 (A9 stand-in) | GIC | 3.10.103 vendor | yes⁴ |

³ Flash boot of a camera dump only: vendor U-Boot, kernel and Sofia, no
OpenIPC release yet. These are the second-generation parts (#154): DDR
behind a uMCTL2, U-Boot entered at the flash window, a latching SP804, and
the SDIO controller moved. Sofia streams H.265 over RTSP from a test
picture (capture, ISP, VPSS, HEVC and JPEG engines, OSD), with audio, SD
recording, USB and an AltoBeam USB Wi-Fi dongle; multi-lens boards (spliced
and three-camera) included. See [docs/xiongmai.md](docs/xiongmai.md).

⁴ Flash boot of NVR / DVR dumps (YK NBD88X16S-KL-V3 NVR on `xm8536e`,
AHB88X04R XVRs on `xm8520d`, AHB88X08R-LM-V3 on `xm8521dv200`): Sofia's GUI
on HDMI, live view of IP cameras (NVR) or of the AHD receivers' test
pictures (DVRs, NVP6158C / TP2830), H.265 / H.264 / JPEG encoding streamed
over RTSP, SATA recording and playback, per-camera audio, USB mouse and
stick. See [docs/xiongmai.md](docs/xiongmai.md#dvrs-and-nvrs-xm8536e--xm8520d--xm8521dv200).

Not HiSilicon parts, although their BSP kernels started from HiSilicon
templates: the memory map and the flash controller (xmsfc) are Xiongmai's own,
the rest is licensed IP (PrimeCell PL011/SP804/SP805/PL190, Synopsys DWMAC,
Arasan SDHCI). So the family has its own table and init in
`hw/arm/xiongmai.c` rather than `HisiSoCConfig` slots; addresses and their
sources are in [docs/xiongmai.md](docs/xiongmai.md). `xm510` boots the OpenIPC
`xm510_lite` release with `qemu-boot/run-xm510.sh`, and boots a full camera
flash dump through its own U-Boot with `-M xm510,flash-file=dump.bin`.

CI covers:
- login;
- guest reboot;
- the network: DHCP, ICMP, SSH and routed DNS;
- SPI-NOR erase/program;
- the firmware's flash paths, each run by the firmware's own SD-card hook
  and checked on the host:
  - `sysupgrade --archive` (`test-sysupgrade.sh`);
  - `firstboot` (`test-firstboot.sh`);
  - init keeping an overlay this kernel cannot mount (`test-overlay-keep.sh`,
    firmware#2613).

`xm530` and `xm550` boot the `xm530_lite` release with `-smp 2`: CPU1 is
released through `REG_SC_REMAP` and `REG_CPU1_SOFT_RST` as on silicon.
An XM550 camera's full flash dump boots through its own U-Boot to `login:`
with `-M xm550,flash-file=dump.bin -smp 2`. Dumps of XM530V200, XM533 and
XM535 cameras boot the same way on `xm530v200` (`-smp 2`), `xm533` and
`xm535`, through their vendor U-Boot and kernel to Sofia. Their kernels
print only with `xmuart=0` in the saved U-Boot environment.

⁵ `xm232`: flash boot of an XM232 camera dump (X6S-WEQ-H): vendor U-Boot,
kernel and Sofia, which streams H.264 (H.265 with the product config
allowing it) over RTSP from a test picture (two lenses time-multiplexed
on one VI and spliced, ISP statistics, the HEVC / H.264 engine with its
OSD and JPEG snapshots, the NN accelerator), with audio and its
ATBM6132CU Wi-Fi + BLE (`atbm-wifi` with `chip-version=0x30`). See
[docs/xiongmai.md](docs/xiongmai.md#xm232).

CI covers login, both CPUs, guest reboot and clock on both. On `xm530` it
also runs the network check and the flash tests: erase/program,
sysupgrade and firstboot.

Boot them with `mem=` as the **first** kernel argument, as OpenIPC's U-Boot
does (`mem=32M`). `load_xiongmai` sizes MMZ from the first argument. If it
is missing, MMZ covers all of RAM, kernel included. majestic then Oopses
in `mmz` and never stops the `xm_wdt` the script started, and the guest
resets a minute later.

### Goke GK710x family (`qemu-system-arm`)

| Machine | CPU | IRQ | Kernel | Boot tested |
|---------|-----|-----|--------|-------------|
| `gk7101` | ARM1176, 128 MB | 2× VIC (PL190-shaped) | 3.4.43 vendor | —¹ |
| `gk7102` | ARM1176, 64 MB in package | 2× VIC (PL190-shaped) | 3.4.43 vendor | yes |
| `gk7101s` | ARM1176, 128 MB | 2× VIC | 3.4.43 vendor | —¹ |
| `gk7102s` | ARM1176, 64 MB (GK7102S, GK7102C) | 2× VIC | 3.4.43 vendor | yes |

Goke's own first SoC, unrelated to the HiSilicon-derived GK7205 line above:
Ambarella A5s IP (VIC, timers, watchdog, IDC I2C), a 16550, a Synopsys GMAC
and Goke's register-driven SPI-NOR controller, modelled in
`hw/arm/goke.c`. The vendor U-Boot and kernel reach the hardware only
through a HAL blob that relocates, reorders and bit-scrambles every register;
the models are of the silicon underneath, mapped by executing that HAL
(`qemu-boot/gk710x-halmap.py`). Addresses, the boot header and the hand-off
are in [docs/goke-gk710x.md](docs/goke-gk710x.md).

A camera's full SPI-NOR dump boots through its own U-Boot and kernel to the
vendor application and a shell, network included:
`-M gk7102,flash-file=dump.bin` (or `FLASH=dump.bin
qemu-boot/run-gk7102.sh`). The OpenIPC `gk7102` release boots to `login:`
with `-kernel`/`-initrd` given a vendor HAL to load —
`-M gk7102,hal-file=<vendor U-Boot or dump>`, see
`qemu-boot/run-gk7102.sh` — since the kernel calls into it. `sensor=jxh42`
(or `jxh62`, `f37`) puts an SOI sensor on I2C 0.

`gk7101s`/`gk7102s` are the later S die (the GK7102C cameras are this
family): the same IP at the drivers' own 0x9000_0000 / 0xA000_0000 map and
register layouts, which the vendor kernel uses directly. They reuse the
GK710x models behind `gk-remap`, plus a DMA controller the GK7102C U-Boot
tests at start. A GK7102C camera dump boots through its U-Boot and kernel
to the vendor application and `login:` with
`-M gk7102s,flash-file=<image in chip byte order>`
(`qemu-boot/run-gk7102s.sh` converts a software dump).

¹ `gk7101`/`gk7101s` are the same dies and models with 128 MiB; no image of
either was at hand.

### Anyka AK39xx family (`qemu-system-arm`)

| Machine | CPU | IRQ | Kernel | Boot tested |
|---------|-----|-----|--------|-------------|
| `ak3918ev200` | ARM926EJ-S, 64 MB in package | SYSCTRL (2-level) | 3.4.35 vendor | yes |
| `ak3916ev300` | ARM926EJ-S, 64 MB in package | SYSCTRL (2-level) | 3.4.35 vendor | yes¹ |
| `ak3918ev300` | ARM926EJ-S, 64 MB in package | SYSCTRL (2-level) | 3.4.35 vendor | yes |
| `ak3919ev300` | ARM926EJ-S, 128 MB in package | SYSCTRL (2-level) | 3.4.35 vendor | —² |
| `ak3918ev330` | ARM926EJ-S, 64 MB in package | SYSCTRL (2-level) | 4.4.192 vendor (DT) | yes |
| `ak3919ev330` | ARM926EJ-S, 128 MB in package | SYSCTRL (2-level) | 4.4.192 vendor (DT) | yes |
| `ak3918ev300l` | ARM926EJ-S, 64 MB in package | SYSCTRL (2-level) | 4.4.282 vendor (DT) | yes |
| `ak3918av100` | ARM926EJ-S, 64 MB in package | SYSCTRL (2-level) | 4.4.282 vendor (DT) | yes³ |
| `ak3918av100x` | ARM926EJ-S, 128 MB in package | SYSCTRL (2-level) | 4.4.282 vendor (DT) | yes³ |
| `ak3918av130` | ARM926EJ-S, 64 MB in package | own (2-level, `0x21100000`) | 4.4.302 vendor (DT) | yes⁴ |

Anyka's camera SoCs, unrelated to HiSilicon: one memory map from the
AK3918EV200 through AnyCloud39EV300 to AnyCloud V500 (EV330) and the
AK3918EV300L / AK3918AV100 ("ASPEN": SPI0 moved to 0x21100000, a new clock
block), in `hw/arm/anyka.c`. The UART and the SPI master move their data through the
L2 buffer SRAM rather than FIFOs, which `hw/misc/ak-l2.c` models with its
block handshakes and DMA. A camera's SPI-NOR dump boots the way the mask ROM
does -- boot-header register script, then U-Boot (EV200 / EV300) or the
EV330's L2-resident first stage -- through the vendor U-Boot and kernel to
the vendor application and `login:`: `-M ak3918ev300,flash-file=dump.bin`.
Flash writes go back to the file. Ethernet (the Synopsys GMAC, on
`xm-dwmac`) works from both the vendor U-Boot and kernels: `-nic user`.
The SoC list from the SDKs, the map, the boot header and the dumps tried
are in [docs/anyka.md](docs/anyka.md).

¹ An AK3916EV301 dump.  ² Same die and models as a tested sibling; no image
was at hand.  ³ AK3918AV100 (and KM01N) / AK3918AV100X (and KM01D), which
differ only in DDR size: images built from the AnyCloud39AV100 SDK's U-Boot
and 4.4.282 kernel (`ANYKA322` header, U-Boot at flash 0x600) boot to
`login:`; no camera dump has been seen.  ⁴ AK3918AV130, from one camera's
flash (an owner report on openipc.org): U-Boot and the 4.4.302 kernel
read the NOR through the SPI flash controller, and the kernel reaches
`login:` on the AV130's own interrupt controller and timers
([docs/anyka.md](docs/anyka.md#ak3918av130)), and a reboot goes through
the vendor's L2-resident code and the watchdog, as on the chip.

### SigmaStar / MStar family (`qemu-system-arm`)

| Machine | CPU | IRQ | Kernel | Boot tested |
|---------|-----|-----|--------|-------------|
| `ssr621q` | Cortex-A7 ×2, 256 MB in package | GIC + main-intc | 4.9.84 vendor | yes |
| `ssd202d` | Cortex-A7 ×2, 128 MB in package | GIC + main-intc | — | —¹ |
| `ssd201` | Cortex-A7 ×2, 64 MB in package | GIC + main-intc | — | —¹ |
| `ssc375` | Cortex-A7, 128 MB in package | GIC + main-intc | 4.9.84 vendor | to userspace² |
| `ssc373` | Cortex-A7, 64 MB in package | GIC + main-intc | 5.10.117 vendor | to RTSP⁴ |
| `ssc359g` | Cortex-A53 ×2 (run as `max`), 1 GB | GICv3 + main-intc | 4.9.227 vendor | to RTSP⁵ |
| `msc313e` | Cortex-A7, 64 MB in package | GIC + main-intc | 3.18.30 vendor | to RTSP³ |
| `msc316dc`, `msc316dm` | Cortex-A7, 128 MB in package | GIC + main-intc | — | U-Boot, the IPL's own DDR set-up |
| `ssc029` | Cortex-A32 ×2 (run as `max`), 128 MB | GICv3 | 5.10.117 vendor | to RTSP (synthetic scene, vendor AE/AWB beside it), suspend/resume, 2 CPUs |
| `ssc029a`, `ssc029b` | Cortex-A32 ×2 (run as `max`), 512 / 256 MB | GICv3 | 5.10.117 vendor | `ssc029a`: SDK SPI NAND through OP-TEE to a shell; `ssc029b`: U-Boot with `bond=` |
| `ssc034a`, `ssc034b` | Cortex-A7 ×2, 128 / 64 MB | GIC-400 + main-intc | 4.9.84 vendor (SDK build) | SDK IPL → TF-A → U-Boot → kernel → shell from NOR and SPI NAND, 2 CPUs, Ethernet, SD, SDK `venc_demo` to H.264/H.265 |
| `ssc385`, `ssc385d` | Cortex-A7 ×2, 64 / 128 MB | GIC-400 + main-intc | 4.9.84 vendor | stock Anjoy cameras (SC535HAI, OS03A10) to their app's main and sub H.265 ([how](docs/sigmastar.md#stock-ssc385-and-ssc385d-cameras)) |
| `ssc325`, `ssc325de`, `ssc327de`, `ssc333`, `ssc335`, `ssc335de`, `ssc337`, `ssc337de`, `ssc30kd`, `ssc30kq`, `ssc338q`, `ssc339g`, `ssc377`, `ssc377d`, `ssc377de`, `ssc377qe`, `ssc378de`, `ssc378qe` | Cortex-A7 / A35 (A35 run as QEMU's ARMv8 `max`) ×1-2, 64-512 MB | GIC-400 / GICv3 | OpenIPC 4.9.84 / 5.10.61 | vendor and OpenIPC U-Boot, OpenIPC to login on `ssc325`, `ssc337`, `ssc338q`, `ssc377`; H.265 through the vendor stack on `ssc337`, `ssc338q`, `ssc377`; a stock camera to RTSP on `ssc30kq`, `ssc335`, `ssc339g`, `ssc378de` |

SigmaStar's (formerly MStar's) infinity2m, Ifado, infinity3, Iford, Ifliegen and infinity6 family dies, in `hw/arm/sigmastar.c`:
every peripheral behind the RIU's 16-bit register banks at `0x1F000000`. An
SSR621Q NVR's SPI-NOR dump boots the way the mask ROM does -- the board's own
IPL into IMI, `IPL_CUST`, U-Boot, the kernel from the romfs squashfs -- to
Xiongmai's Sofia GUI on the emulated HDMI output, with the mouse and keyboard
on USB and the HDD on SATA:
`FLASH=nvr.bin HDD=disk.img qemu-boot/run-ssr621q.sh`. Ethernet works from
both U-Boot and the kernel. With a camera on its network the NVR shows live
video: the WAVE5 video decoder is modelled at its firmware's interface and
decodes with libavcodec, and `CAMERA=1` adds `qemu-boot/fake-ipcam.py`, an
RTSP/ONVIF camera streaming a self-encoded H.264 test pattern. The display and 2D engine models are ported from
Daniel Palmer's MStar QEMU work ([fifteenhex/qemu](https://github.com/fifteenhex/qemu)),
as are the SSD202D register findings the boot chain relies on. Map, boot,
devices and the Xiongmai `xmuart` console switch are in
[docs/sigmastar.md](docs/sigmastar.md).

¹ Same die and models as `ssr621q`; no image was at hand.

² The SSC375 (die "Ifado") in a Dahua IPC-HDW1433V-A-IL2: its NOR boots
IPL, U-Boot 2021.10 and Dahua's DHBoot, whose RSA checks of the kernel and
device tree pass on the SHA/RSA engine model, to the vendor rootfs. The
camera application finds its SC431HAI on the modelled I2C bus, its 3A
runs on the VIF/ISP frame clock, and frames flow VIF → ISP → scaler →
encoder to its RTSP server: H.264/H.265 from libx264/libx265 and baseline
JPEG snapshots, of a picture that follows the sensor's exposure and gain,
and microphone capture. `uuid=` gives the die ID its analytics licence is
bound to.

³ The MStar MSC313E (die "infinity3"): an unmodified 8 MiB W25Q64 dump of
a retail camera (JX-F22 sensor) boots from NOR through the IPL at
`0x4000`, `IPL_CUST`, U-Boot 2015.01 and Linux 3.18.30, and its own
application runs the whole media pipeline: the sensor over I2C, an ISP
that makes the picture (the OpenIPC logo scene) from the sensor's
exposure and gain, with the vendor AE/AWB converging on its statistics,
the scaler and CMDQ, and the H.264 (CAVLC/CABAC), H.265 and JPEG
encoders, with audio, GPIO/IR-cut and the RTC; it serves HTTP and a
decodable 1280x720 H.264 RTSP stream.

⁴ The SSC373 (Ifado, SSC032A, 64 MiB DDR2) in a Tiandy TC-C320N v2: an
owner's 8 MiB NOR (not distributable, so not in CI) boots IPL, IPL_CUST,
U-Boot 2021.10 and Linux 5.10.117 to Tiandy's application, which finds its
SC2337P, encodes 1080p H.265 that decodes on the host, and answers RTSP
and HTTP. Its U-Boot passes `console=null` unless the environment says
`debugmode=1`.

⁵ The SSC359G (Mercury6) in an Anjoy MC-D80, a dual-sensor 180° camera: an
owner's 16 MiB NOR (not in CI) boots to the vendor application, whose two
GC5623 sensors run through VIF, ISP and the LDC, which corrects each lens
from the camera's own calibration tables and stitches a 4352x1952
panorama, then the scaler and the Wave5, to H.265 over RTSP at 29.9 fps of
guest time (`-icount shift=0,sleep=off`;
[docs/sigmastar.md](docs/sigmastar.md#ssc359g-mercury6)). A stock Anjoy
MC-H12S (IMX577) runs its whole, unmodified SPI NAND to its web page and both
H.265 streams, 4000x3000 and 720x480, and its person detection at night
([how](docs/sigmastar.md#a-stock-ssc359g-camera)).

### Allwinner V831 / V833 family (`qemu-system-arm`)

| Machine | CPU | IRQ | Kernel | Boot tested |
|---------|-----|-----|--------|-------------|
| `v831` | Cortex-A7, 64 MB DDR2 in package | GIC-400 | 4.9.118 vendor (DT) | yes |
| `v833` | Cortex-A7, 128 MB DDR3 in package | GIC-400 | — | —¹ |

Allwinner's sun8iw19 camera dies, in `hw/arm/allwinner-v83x.c`: the H6's
"ncat" map with one Cortex-A7 and TrustZone. A camera's SPI NOR dump boots
as on silicon: boot0 trains DRAM and loads the boot package over SPI,
OP-TEE drops to U-Boot in the normal world, and U-Boot reads its
environment and GPT over SPI with DMA, the SD card, and the kernel, which
mounts its SquashFS root from the NOR:
`-M v831,flash-file=dump.bin -drive if=sd,...`. Flash writes go back to the
file. The EMAC works with the vendor driver (`-nic user`), even on
cameras that ship with Wi-Fi only. The vendor media stack runs on a
modelled sensor, video input and IOMMU, and its H.264 encoder produces
valid streams of a test picture (the OpenIPC logo) through the modelled video engine. A YI camera (V831) runs to a root shell and the vendor application in
a few seconds (`qemu-boot/test-v831-boot.sh`). Its U-Boot silences the
kernel console unless the SD card holds `/debug_tty`. Map, boot chain and
what the firmware depends on are in
[docs/allwinner-v83x.md](docs/allwinner-v83x.md).

¹ Same die and models as `v831`; no image was at hand.

| Machine | CPU | IRQ | Kernel | Boot tested |
|---------|-----|-----|--------|-------------|
| `v3s` | Cortex-A7, 64 MB DDR2 in package | GIC-400 | — | U-Boot |
| `v851s` | Cortex-A7, 64 MB DDR2 in package | GIC-400 | 4.9.191 OpenIPC (appended DT) | yes |

The V3s and the V851s, in `hw/arm/allwinner-cam.c`: the V831's devices at
the H3's and the D1's addresses. OpenIPC's mainline U-Boot boots on both
from the NOR or the SD card, and on the V851s OpenIPC's kernel mounts its
SquashFS root from the NOR. See [docs/allwinner-cam.md](docs/allwinner-cam.md).

### Fullhan family (`qemu-system-arm`)

| Machine | CPU | IRQ | Kernel | Boot tested |
|---------|-----|-----|--------|-------------|
| `fh8852v200` | ARM1176JZF-S, 64 MB in package | DW ICTL | 4.9.129 vendor, OpenIPC | yes |
| `fh8856v200` | ARM1176JZF-S, 128 MB in package | DW ICTL | 4.9.129 vendor | yes |
| `fh8858v200` | ARM1176JZF-S, 128 MB in package | DW ICTL | — | —¹ |
| `fh8652` | Cortex-A7, 64 MB in package | GIC-400 | 4.9.129 vendor | yes |
| `fh8656` / `fh8658` | Cortex-A7, 128 MB in package | GIC-400 | — | —¹ |
| `ftc203` | Cortex-A7, 64 MB (Wyze Window Cam's FT-C203W) | GIC-400 | 4.9.129 vendor (`-kernel`) | partly² |
| `fh8626v200` | Cortex-A7, 64 MB in package (the FT-C203 die) | GIC-400 | open firmware's Linux 6.18 | yes³ |
| `fh8852v201` | Cortex-A7, 64 MB in package (the FT-C203 die) | GIC-400 | 4.9.129 vendor | yes⁴ |
| `fh8852v100` | ARM1176JZF-S, 64 MB in package | DW ICTL | 3.0.8 vendor, OpenIPC | yes |
| `fh8856v100` | ARM1176JZF-S, 128 MB in package | DW ICTL | 3.0.8 vendor, OpenIPC | yes |
| `fh8626v100` | ARM1176JZF-S, 64 MB in package | DW ICTL | 3.0.8 vendor, OpenIPC 7.3 | yes |
| `fh8632` | ARM1176JZF-S, 64 MB | DW ICTL | 3.0.8 vendor (SDK) | yes |

Fullhan's camera SoCs, in `hw/arm/fullhan.c`: one memory map across five
generations of mostly DesignWare blocks (ICTL, APB timers, UARTs, SSI with
Fullhan's SPIC additions, AXI or AHB DMAC, I2C, GPIO, MMC, GMAC, DWC2 USB,
watchdog) around Fullhan's PMU, RTC, AES engine and SADC, with an image sensor's ID on I2C0
(`sensor=`, GalaxyCore / MIS2006 / JX-F37) for the vendor apps and ipcinfo. A camera's SPI NOR dump boots the way the
mask ROM does -- U-Boot, FH8632's SPL, or past FH865x's DDR-sizing
ramboot -- through the vendor U-Boot, which reads the flash by DMA, to the
vendor kernel and application: `-M fh8856v200,flash-file=dump.bin -nic user`.
Flash writes go back to the file. OpenIPC's `fh8852v200`, `fh8852v100` and
`fh8856v100` releases boot on the vendor U-Boot, which can also fetch them
over TFTP and write them itself, as on a camera, (`qemu-boot/fh-openipc-flash.sh`) or
with `-kernel` (`qemu-boot/test-fullhan-boot.sh`) to a login prompt with a
DHCP lease; the open FH8626V200 firmware boots from its own NOR image through
its loader and U-Boot 2026.07 to Linux 6.18, whose V4L2 camera driver's AE
and AWB converge on the twin's scene (`qemu-boot/test-fh8626v200-boot.sh`);
OpenIPC's `fh8626v100` boots that way too, and its majestic streams 1080p
H.264 and serves snapshots, through its CSI, ISP and VPU (`fh-csi`,
`fh-isp`) and its H.264 and JPEG encoders (`fh-pae`, `fh-jpeg`), from a
synthetic scene. The vendors'
media pipeline (their ARC firmware,
ISP, encoders) and audio (the ARC's) are not modelled. Map, boot chain and devices are in
[docs/fullhan.md](docs/fullhan.md).

¹ Same die and models as a tested sibling; no image was at hand.

² The Wyze Window Cam's stock kernel and root boot with `-kernel`, and with this
machine's chip IDs its media modules load (the reporter's runs in
OpenIPC/qemu-bench#427); its ramboot and U-Boot are encrypted for the SoC's
eFuse key, so a flash boot cannot run them.

³ peterheinrich-zhaw/cleanFirmwarePoC's loader, U-Boot and Linux, from its
8 MiB NOR image (`qemu-boot/build-fh8626v200-open.sh`), camera included
(OpenIPC/firmware#3149). An SC-B3 owner's stock dump boots from flash to its
Gwell application, which finds the SC2336; the camera then reboots after
about 70 s, not yet looked into.

⁴ An owner's stock dump (a Huishi H41, not distributable, so not in CI) boots
from flash with `bash qemu-boot/run-fullhan.sh fh8852v201 copy-of-dump.bin`
to its application, which finds the GC2053; boot a copy, flash writes go back
to the file. See docs/fullhan.md, footnote 6.

### Molchip family (`qemu-system-arm`)

| Machine | CPU | IRQ | Kernel | Boot tested |
|---------|-----|-----|--------|-------------|
| `fy01` | 2x Cortex-A7, 512 MB (MC6630, MC6830) | GIC-400 | 4.9.138 vendor | yes |
| `fy10p` | 2x Cortex-A7, 512 MB (MC6850) | GIC-400 | 4.9.138 vendor | yes |

Molchip's DVR / NVR SoCs, in `hw/arm/molchip.c`. A SPI NOR dump boots
through its own SPL and U-Boot to the vendor kernel on both cores
(`bash qemu-boot/run-molchip.sh fy01 copy-of-dump.bin`), with Ethernet,
SATA, USB, RTC and flash writes working. On `fy01` an MC6830 NVR's
application then runs on the HDMI output, shows an IP camera's H.264 or
H.265 and serves its web page and RTSP, and the MC6630 SDK's demo plays,
records H.264 / H.265, takes snapshots and plays and records sound. On `fy10p`
the vendor's media modules decode, scale, display and encode with test
programs. Neural network blocks finish their jobs and compute nothing. See [docs/molchip.md](docs/molchip.md).

### Grain Media GM813x family (`qemu-system-arm`)

| Machine | CPU | IRQ | Kernel | Boot tested |
|---------|-----|-----|--------|-------------|
| `gm8135s` | FA626TE (ARMv5TE), 64 MB in package | FTINTC030 | 3.3.0 OpenIPC | yes |
| `gm8136` | FA626TE (ARMv5TE), 128 MB | FTINTC030 | 3.3.0 vendor (H.264 over RTSP), OpenIPC | yes |
| `gm8136s` | FA626TE (ARMv5TE), 128 MB in package | FTINTC030 | — | —¹ |
| `gm8138s` | FA726TE (ARMv5TE), 128 MB | FTINTC030 | 3.3.0 vendor (H.264 High profile, main and sub-stream) | by hand³ |
| `gm8126` | FA626TE (ARMv5TE), 128 MB | FTINTC010 | 2.6.28 vendor (MPEG-4 over RTSP, H.264), 7.3 OpenIPC | by hand² |

² Vendor firmware from a private dump, and OpenIPC's U-Boot, kernel and root
filesystem: neither can be fetched by CI, which runs the register tests
(`qemu/tests/test-grainmedia-gm8126.py`) only.

³ A GM8138S camera's dump, private: nsboot, U-Boot, the vendor kernel and
its application, whose two H.264 streams decode without errors
(`sensor=ov4689`, `-icount shift=0,sleep=on`). CI runs the register tests
(`qemu/tests/test-grainmedia.py`).

Grain Media's camera SoCs, in `hw/arm/grainmedia.c`: a Faraday FA626TE
(QEMU's ARM926 with the FA626TE's ID) among Faraday peripherals -- FTINTC030,
FTTMR010, FTWDT010, FTGPIO010, FTI2C010, the command-based FTSPI020 flash
controller paced by the FTDMAC020, FTGMAC100 Ethernet, FTSDC021 SD hosts
and the FOTG210 USB host -- with the PMU's chip ID, boot strap and PLLs
(the timers' PCLK), and an OmniVision OV2715 on the I2C bus
(`sensor=ov2715`) whose exposure, gain and frame timing a digital twin
measures a lit scene through: the vendor's in-kernel AE / AWB close their
loop on it (`qemu-boot/test-grainmedia-scenario.sh`). A camera's SPI NOR dump boots the way the mask ROM
does: nsboot from flash 0x1000 in SRAM brings up DDR and the CPU clock,
then the vendor U-Boot runs the vendor 3.3 kernel and the camera's
application: `-M gm8136,flash-file=dump.bin -nic user`. Flash writes go
back to the file. The video pipeline the vendor graph runs is modelled --
VCAP300 capture painting the scene (or the OpenIPC logo), the 3DNR, the scaler, the MCP280
H.264 encoder producing real slices behind the driver's own headers, the
LCD's frame clock -- so a camera dump streams decodable 1080p and D1 H.264
(I frames and motion-following P frames) from its own RTSP server
(`qemu-boot/test-grainmedia-rtsp.sh`). The ISP328 runs frames and feeds
AE / AWB / AF statistics through its DMA tables, the GM2D draws OSD,
masks and LCD blits, the MCP100 encodes MJPEG through its firmware's
mailbox, and the FTSSP010 / ADDA308 capture a 1 kHz tone into the RTSP
stream's audio track (or play to `-audiodev`); the SAR ADC, RTC, PWM, IR
receiver (keys from `qom-set`), FTAES020 and pMonitor are modelled too.
OpenIPC's `gm8136` and `gm8135` releases boot with `-kernel`
(`qemu-boot/test-grainmedia-boot.sh`) to a login prompt with a DHCP lease
and the JFFS2 overlay on the NOR. `gm8138s` is the SDK's GM8139 platform:
an FA726TE, its own chip ID and boot straps, an FTL2CC031 L2 cache and
one SD host, its own FT3DNR; a GM8138S camera's dump boots from its
nsboot to the vendor application's High-profile H.264 streams. Map, boot chain and devices are in
[docs/grainmedia.md](docs/grainmedia.md).

### Ambarella S3L (`qemu-system-arm`)

| Machine | CPU | IRQ | Kernel | Boot tested |
|---------|-----|-----|--------|-------------|
| `s3l` | Cortex-A9 | Ambarella VIC | 3.10.104 | yes |

A test bench for the Amcrest IP4M-1026E / Dahua IPC-HFW1430SN, in
`hw/arm/ambarella.c`, with no video. The vendor kernel boots to a shell,
`ipctool` reports the same SoC, RAM and OV4689 as the camera, and the
firmware's `load_ambarella` loads the shipped modules. `flash-file=` adds NAND,
so a kernel can mount a camera's UBI volumes. See
[docs/ambarella.md](docs/ambarella.md).

### Ingenic T-series (`qemu-system-mipsel`)

| Machine | CPU | IRQ | Kernel | Boot tested |
|---------|-----|-----|--------|-------------|
| `t10` | XBurst1, 64 MB | INTC | 3.10.14 OpenIPC, vendor (camera dump) | yes |
| `t20` | XBurst1, 64 MB | INTC | 3.10.14 OpenIPC, vendor (camera dump) | yes |
| `t21` | XBurst1, 64 MB | INTC | 3.10.14 OpenIPC, vendor (two camera dumps) | yes |
| `t23` | XBurst1, 64 MB | INTC | 3.10.14 OpenIPC | yes |
| `t30` | XBurst1, 64 MB | INTC | 3.10.14 OpenIPC | yes |
| `t31` | XBurst1, 64 MB | INTC | 3.10.14 OpenIPC, vendor (three camera dumps, Wyze Cam v3) | yes |
| `t40` | 2 × XBurst2, 128 MB | core INTC + CCU | 4.4.94 OpenIPC, vendor (T40XP camera dump) | yes |
| `t41` | 2 × XBurst2, 128 MB | core INTC + CCU | 4.4.94 vendor SDK image | yes |
| `a1` | 2 × XBurst2, 256 MB | core INTC + CCU | 4.4.94 vendor (NVR dump) | yes |

Ingenic's camera SoCs, in `hw/mips/ingenic.c`: little-endian MIPS32
XBurst cores (two CPU models of our own, `qemu/patches/0015`) with the
CPM's PLLs and dividers in each SoC's encoding, the INTC (XBurst1) or the
per-core INTC, OSTs and CCU that start the second core (XBurst2), the TCU
with its watchdog and the boot loaders' OST, the SFC v1/v2 flash
controller (PIO, DMA, the v2 command table and descriptors), jzmmc SD
hosts (SDHCI on XBurst2), the Synopsys GMAC, DW I2C, DWC2 USB, GPIO, RTC
and EFUSE. A NOR image boots the way the mask ROM does -- the SPL in a
cache-as-RAM window (`qemu/patches/0016`), then the SPL's own PLL and DDR
init, U-Boot from flash 0x6800 and the kernel:
`-M t31,flash-file=dump.bin -nic user`. Flash writes go back to the
file. `-kernel` takes a uImage the way `bootm` passes it (argc/argv, and
the `mem=` the kernels size memory by). All seven OpenIPC releases boot
both ways (`qemu-boot/test-ingenic-boot.sh --mode kernel|flash`) to a
login prompt with a DHCP lease, U-Boot's environment and the JFFS2
overlay written to the NOR; so do the camera dumps and the T41 SDK
image. Sound runs too: the AIC and codec with the PDMA's cyclic
transfers, recording a test tone and playing to `-audiodev`
(`qemu-boot/test-ingenic-audio.sh`), and the AES, HASH, RSA and DTRNG
blocks answer the SDK's sample drivers with standard results
(`qemu-boot/test-ingenic-crypto.sh`). Map, boot chain and devices are in
[docs/ingenic.md](docs/ingenic.md).

`a1` is the A1 NVR SoC: the same XBurst2 cores without the camera
blocks, with two XGMACs, SATA, a VC8000D decoder and the VDE display. A
stock NVR's NOR boots to the vendor application's GUI, web UI and a
formatted disk ([docs/ingenic.md](docs/ingenic.md#a1-nvr-a1)).

### Realtek RTS3903 (`qemu-system-mipsel`)

| Machine | CPU | IRQ | Kernel | Boot tested |
|---------|-----|-----|--------|-------------|
| `rts3903` | Lexra Taroko (rx5281), 64 MB | CPU lines + LOPI | 3.10.27 vendor (camera dump) | yes |

In `hw/mips/realtek-rts.c`; the Lexra core is `qemu/patches/0039`. A
camera's NOR image boots through its own U-Boot to a shell, with Ethernet,
SD, USB host, I2C, GPIO, RTC and the watchdog
(`qemu-boot/run-rts3903-dump.sh dump.bin`). The vendor application streams
H.264 and audio over RTSP from the ISP, OSD, encoder and codec models. See
[docs/realtek.md](docs/realtek.md).

### Novatek NT9856x family (`qemu-system-arm`)

| Machine | CPU | IRQ | Kernel | Boot tested |
|---------|-----|-----|--------|-------------|
| `nt98562` | Cortex-A9, 64 MB in package | GIC | 4.19.91 vendor (DT) | yes¹ |
| `nt98566` | Cortex-A9, 128 MB in package | GIC | 4.19.91 vendor (DT) | yes¹ |
| `nt98560` / `nt98561` | Cortex-A9, 512 / 64 MB (same die and chip ID) | GIC | 4.19.91 vendor (DT) | via `nt98562`'s tests |

Novatek's NA51089 camera dies, in `hw/arm/novatek.c`: an A9 MPCore at
`0xFFD00000` and Novatek's own blocks from `0xF0000000` (TOP/chip ID, the
clock generator, watchdog, RTC, GPIO), with 16550-compatible UARTs. The
OpenIPC `nt98562_lite` / `nt98566_lite` kernel carries no device tree; the
machine builds one from the SDK's board files, and the kernel boots to a
shell with its root on the emulated SPI NOR: `qemu-boot/run-nt98562.sh`.
A whole flash image boots the way the chip does, the machine standing in for
the closed DDR-training loader: the SDK's own `FW98562A.bin`, laid out by
`qemu-boot/nvtpack2flash.py`, runs the vendor U-Boot, kernel and init
scripts (`FLASH=nor.bin qemu-boot/run-nt98562.sh`). The 566 boards' SPI NAND
is modelled too: `FW98566A.bin` boots from a W25N01GV to a UBIFS root
(`qemu-boot/test-novatek-nand.sh`), and so does a raw Dahua NT98566
NAND dump. Every Novatek machine takes SPI NAND
([docs/novatek.md](docs/novatek.md#nand-boot-on-every-machine)). SD cards attach with
`-drive if=sd,index=0`; Linux (the release's `mmc_na51055.ko`) and the
vendor U-Boot read and write them. An eMMC attaches to the third host
(SDIO3) with `-drive if=sd,index=2`. The USB host (FOTG200) works under the
vendor EHCI driver; no shipped kernel enables it, so
`qemu-boot/build-novatek-test-kernel.sh` builds one (with the PWM driver
too, which nothing shipped builds either). The three I2C
controllers work under the vendor driver, and `sensor=sc401ai` (or
`sc501ai`) puts a SmartSens chip on I2C 0, which OpenIPC's `ipcinfo` and
`load_novatek` detect and load the driver for. The crypto engines
(AES/DES/3DES with GCM, SHA/HMAC, RSA) pass the kernel's self-tests under
the vendor drivers in that test kernel, and the vendor U-Boot's
`nvt_encrypt` runs on them. The HDAL media engines are there too: the
release's `load_novatek` binds all of them, and the SDK's HDAL samples run
capture, ISP, H.26x / JPEG encoding, 2D graphics and audio capture to
completion (`qemu-boot/test-novatek-hdal.sh`). The SIE captures a moving
test pattern, which the IPP turns into YUV and the JPEG engine into real
snapshots, and the 2D graphics and ISE engines compute their jobs.
With x264 / x265 installed at build time the H.26x engine codes real
H.264 / H.265 under the driver's own headers. Audio capture records a
test tone (or the host's input), and playback goes to `-audiodev` /
`-audio`, at the rate the clock tree sets. The display engine (IDE) shows the
panel's picture on QEMU's console, with the display modules from
OpenIPC's toolchain loaded. The EVB's serial-RGB LCD and the MIPI DSI
panels both work. The AI engines run neural networks: the SDK's
ImageNet classifier (BN-Inception, built for this chip in SDK v1.01.007)
names its test picture under QEMU, through NUE2's preprocessing, the CNN's
convolution / batch norm / ReLU / pooling layers and the NUE's fully
connected one; the AI turnkey's detectors find the people, vehicles and
faces in their pictures, its pet detector (a sample of ours, as the SDK
has none) the cat and the dog, and its face recognition network (the
model alone in the package; the sample is ours) tells Obama from Biden.
The MDBC motion detection engine raises the SDK sample's alarms while an
object moves through its frames, and not otherwise, and the IVE passes
the SDK's self-checking LUT samples.
The machines give Linux 128 MB and the HDAL pool 96 MB, more than the
packages hold. The Novatek timer block
runs, with timer 0 free at 1 MHz as the loader leaves it: the vendor
U-Boot's boot-time stamps and the HDAL read it. `reboot` works the
vendor way, by arming the RTC's power-on alarm and powering off. SDKs, map,
device tree, flash and boot notes are in [docs/novatek.md](docs/novatek.md).

With a real first-stage loader at flash 0 the Novatek machines boot as the
silicon does instead: a mask ROM model copies the loader to SRAM and runs it,
and the loader's own closed DDR training, U-Boot load and SMP bring-up run
against the models. That boots the Xiongmai NT98562 and Dahua NT98566 dumps
and, with loaders built from the SDKs' source
(`qemu-boot/build-novatek-loader.sh`; `--loader` in the NS02501 and NA51068
build scripts), NT98525, NT98528, NT98533, NT98321 and NT98323 images
from the flash file alone
([docs/novatek.md](docs/novatek.md#the-real-first-stage-loader)). NT98332's
and NT98633's AArch32 loaders run on an extra boot core and warm-reset the
A53s into the firmware's own BL31 (`-smp 3` / `-smp 5`, the defaults).

¹ Ethernet works from the kernel (DHCP, a file over HTTP) and from the
vendor U-Boot (`ping`, `dhcp`, `tftp`).

### Novatek NT9852x (`qemu-system-arm`)

| Machine | CPU | IRQ | Kernel | Boot tested |
|---------|-----|-----|--------|-------------|
| `nt98525` | 2x Cortex-A9, 512 MB | GIC | 4.19.91 vendor (DT) | yes³ |
| `nt98528` | 2x Cortex-A9, 512 MB | GIC | 4.19.91 vendor (DT) | yes³ |

Novatek's NA51055 die, which the NT9852x SDK builds one kernel for:
NT98520 / NT98523 / NT98525 report chip ID `0x4821` (`nt98525`),
NT98528 / NT98529 `0x5021`, CHIP_NA51084 (`nt98528`). It is NA51089's
die with two A9 cores and a few deltas, so it shares the NT9856x
machine code and models: three more UARTs and two more I2C controllers,
the hash engine moved, a second CNN, five SIEs, a second DDR arbiter,
and its own PLL register layout per chip ID. The second core starts
the vendor way, through the loader's release word. The SDK's own
kernel and initramfs boot to a shell on both cores with the generated
device tree. With the SDK's modules added, Ethernet works (DHCP, ping),
and the HDAL and AI modules bind every engine. Notes in
[docs/novatek.md](docs/novatek.md#nt9852x-na51055--na51084).
The SDK's NT98529 NAND pack, `FW98529A.bin`, boots from the emulated SPI
NAND through the vendor U-Boot on both machines.

### Novatek NT98533 (`qemu-system-arm`)

| Machine | CPU | IRQ | Kernel | Boot tested |
|---------|-----|-----|--------|-------------|
| `nt98533` | 2x Cortex-A32 (as A7), 256 MB | GIC-400 | 5.10.168 vendor (SDK DT) | yes³ |

Novatek's NS02501 camera die (NT98532 / NT98533), also in
`hw/arm/novatek.c`: NA51089's peripherals at NA51089's addresses around two
ARMv8-AArch32 cores, a GIC-400 and the generic timer, so the NT9856x
models serve it. The machine stands in for the loader as on NT9856x, and
the SDK's own U-Boot 2021.10 and kernel 5.10 boot from SPI NOR on both
cores. The SD card and Ethernet work under the SDK's modules.
`qemu-boot/build-ns02501-sdk.sh` builds everything from the SDK, and
`qemu-boot/test-nt98533.sh` checks it. `--nand` builds the SDK's NAND
board instead, which boots from the emulated SPI NAND. Notes in
[docs/novatek.md](docs/novatek.md#nt98533-ns02501).

³ Built from the vendor SDK (not distributable, so not in CI beyond
`test-novatek.py`).

### Novatek NT98323 (`qemu-system-arm`)

| Machine | CPU | IRQ | Kernel | Boot tested |
|---------|-----|-----|--------|-------------|
| `nt98323` | 2x Cortex-A9, 512 MB | GIC | 4.9.118 vendor (SDK DT) | yes³ |

Novatek's NA51068 DVR/NVR die (NT98321 / NT98323), in
`hw/arm/novatek-na51068.c`. It is a different design from the camera
dies, built from Faraday-derived blocks around a dual A9 MPCore at
`0xF9C00000`. The SDK's U-Boot boots from the 32 MiB SPI NOR, or from SPI
NAND for the NT98321 NAND board (`flash-file=`, the machine standing in for
the closed loader). It starts the kernel and RAMDisk from their
partitions. Alternatively, `-kernel` with the SDK's board tree (`-dtb`)
boots the kernel directly. Either way it comes up on both cores to a
shell. Everything but the media blocks (capture aside) is modelled:
- the FTTMR010 timer (`hw/timer/nvt-fttmr010.c`);
- the FTGPIO010s, FTIIC010s and FTDMAC030 (`hw/gpio/nvt-ftgpio010.c`,
  `hw/i2c/nvt-ftiic010.c`, `hw/dma/nvt-ftdmac030.c`);
- the SPI020 flash controller (an `nvt-flash` front end, NOR and NAND);
- the SD host, both USB 2.0 hosts and both SATA hosts;
- both Ethernet MACs (DHCP, ping and HTTP on `eth0` and `eth1`);
- the RTC, the watchdog (reboot), and the crypto / hash / RSA engines (all
  22 kernel self-tests pass);
- the PWM, IR receiver and thermal sensor (`hw/misc/nvt-na51068-misc.c`);
- the clock generator, the OTP and the UARTs;
- the video capture block (`nvt-vcap316`, `na51068=on`: test-pattern
  frames and motion detection in NA51068's register layout).

`qemu-boot/build-na51068-sdk.sh` builds U-Boot, the kernel, the tree and
the NOR or NAND image from the SDK.
Notes in [docs/novatek.md](docs/novatek.md#nt98323-na51068).

### Novatek NT98332 (`qemu-system-aarch64`)

| Machine | CPU | IRQ | Kernel | Boot tested |
|---------|-----|-----|--------|-------------|
| `nt98332` (alias `nt98331`) | 2x Cortex-A53, 1 GB; 2x Cortex-A7 with `aarch32=on` | GIC-400 | 4.19.148 vendor, AArch64 or ARMv7 (its own DT) | yes² |

Novatek's NA51103 NVR die (NT98331/NT98332/NT98631/NT98632), also in
`hw/arm/novatek.c`: Novatek's blocks above 4 GiB at `0x2_F0000000`, most of
them NA51089's at new offsets. A whole 16 MiB SPI NOR image boots the way
the board does: the mask ROM runs Xiongmai's loader, which trains DDR and
warm-resets into the firmware's BL31 and U-Boot (with `loader=off` or
`-smp 2` the machine stands in for the loader: the device tree and U-Boot
are LZMA-packed in flash, `hw/arm/nvt-lzma.c` unpacks them), and the
vendor U-Boot loads the kernel from the squashfs, which runs the vendor NVR
application. Its GUI shows on the QEMU display through the LCD300 model and
takes a USB mouse; the two SATA ports take disks (`-drive if=ide`), the
audio interfaces and the HDAL engines complete their jobs, Ethernet works
and the web UI answers: `FLASH=nor.bin qemu-boot/run-nt98332.sh`. With an
emulated XM530 camera on the same QEMU network
(`qemu-boot/run-xm530-camera.sh`), the NVR decodes its H.264 (libavcodec
behind the vendor decoder driver) and shows it in its preview window and its
single-channel view, records it and plays it back. With
`qemu-boot/fake-ipcam.py` serving H.265 files (`LAN=fake`) both views show
H.265 too. The V3 boards (AHB80N04R-MH-V3, NT98331; NBD80N32RA-KL-V3) run
NA51103 in AArch32 -- loader, ARMv7 U-Boot and kernel, no BL31 -- which
`aarch32=` (auto from the flash's tree) runs on Cortex-A7s. Notes in
[docs/novatek.md](docs/novatek.md#nt98332-na51103).

² A Xiongmai NBD80N36RA-KL NVR dump (not distributable, so not in CI).

### Axera camera-SoC family (`qemu-system-aarch64` and `qemu-system-arm`)

| Machine | CPU | IRQ | UART0 | Kernel | Boot tested |
|---------|-----|-----|-------|--------|-------------|
| `ax630c` | 2x Cortex-A53 (AArch64), 1 GB | GIC-400 | `0x04880000` | — | — |
| `ax620e` | 2x Cortex-A53 (AArch64), 1 GB | GIC-400 | `0x04880000` | 5.15.73 (real firmware)² | yes² |
| `ax620q` | Cortex-A7 (AArch32), 256 MB, CPU1 not modelled | GIC-400 | `0x04880000` | — | — |
| `ax620u` | 4x Cortex-A7 (AArch32), 1 GB | GIC-400 | `0x04990000` | 4.19.125 (real firmware)² | yes² |

Axera's camera/KVM-capture SoCs, in `hw/arm/axera.c`. AX620E and AX620U
boot whole Xiongmai camera flash dumps (`-M ax620e,flash-file=...`,
`-M ax620u,flash-file=... -smp 4`) through BL1, U-Boot and the vendor
kernel into the stock camera App, which serves H.265/H.264 video with
PCMA audio over RTSP, ONVIF and its web UI. The camera pipeline is
modelled far enough to carry a picture: the OpenIPC test scene is
painted as the ISP's output (with a simple register-driven colour model
following the App's image settings, and AE statistics), the IVPS engines
scale it and draw the App's OSD, the VeriSilicon VCMD/VC8000E front end
feeds a software H.264/HEVC/JPEG encoder, and the DW I2S carries audio
both ways. Both CPUs of AX620E and all four of AX620U come up through
their vendor spin-tables. Notes, environment switches and limits in
[docs/axera.md](docs/axera.md).

Sources: the [onekvm/linux-6.18-ax620e](https://github.com/onekvm/linux-6.18-ax620e)
fork's devicetrees (AX630C/AX620Q), the AXERA-TECH/Sipeed vendor SDKs,
and -- for AX620E and AX620U -- the devicetree and kernel modules of real
deployed camera firmware (a Xiongmai IVG-A6 for AX620E, a JFtech
IPC_AX620U_A8 for AX620U).

² Real Xiongmai camera dumps (not distributable, so not in CI); the
kernel version is from each dump's own modules (`vermagic=`) and FIT
kernel banner.

### Novatek NT98633 (`qemu-system-aarch64`)

| Machine | CPU | IRQ | Kernel | Boot tested |
|---------|-----|-----|--------|-------------|
| `nt98633` | 4x Cortex-A53, 2 GB | GIC-400 | 4.19.148 vendor (its own DT) | yes³ |

NA51090, NT98332's four-core relative: the same machine code with the
blocks that moved (WDT, RTC, OTP, thermal, crypto, two Ethernet MACs,
USB, three SATA hosts, a fifth UART) in a table of its own. A whole SPI NAND
image (with or without its spare bytes) boots the way the board does: the
mask ROM runs its loader on a boot core, which trains DDR and warm-resets
the A53s into the firmware's BL31, U-Boot, the kernel and the vendor NVR
application, with all four CPUs up and Ethernet working:
`qemu-system-aarch64 -M nt98633,flash-file=nand.bin -nographic` (`-smp 4`
or `loader=off`: the stand-in). Notes in
[docs/novatek.md](docs/novatek.md#nt98633-na51090).

³ An N2032-8HDD NVR SPI NAND dump (not distributable, so not in CI).

### IPC family — V5 aarch64 (`qemu-system-aarch64`)

| Machine | Generation | CPU | IRQ | Boot tested |
|---------|-----------|-----|-----|-------------|
| `hi3519dv500` | V5 (HISI_OT) | **Cortex-A55** (ARMv8) | GICv3 | U-Boot¹ |
| `hi3516dv500` | V5 (HISI_OT) | **Cortex-A55** (ARMv8) | GIC | U-Boot¹ |
| `gk7606v1` | Goke/XMedia | **Cortex-A55** (ARMv8) | GICv3 | no² |

The two Hi35xxDV500 parts share the V5/SS626 0x11xxxxxx peripheral map with
CV610 but are 64-bit and boot the gzip self-extracting vendor U-Boot
(`u-boot-z.bin`) via the on-die HW gzip engine — run locally with
`qemu-boot/run-hi3519dv500.sh <u-boot-z.bin>`.

Hi3519DV500 also accepts a [development ROM](qemu-boot/dv500/README.md)
with `-bios`, which starts the guest's own GSL and BL31 on CPU0 and U-Boot on
CPU1, from UART or SPI NAND. CI tests its registers, not a whole boot. `sensor=imx585` attaches an IMX585 on I²C3; the default
configuration has no sensor.

¹ Boot-tested by OpenIPC/u-boot-hi3519dv500's `qemu_smoke` CI, which builds the
U-Boot image fresh and boots it on this machine (so no vendor binary is vendored
here). This repo's CI only checks the machines register.

² `gk7606v1` (codename "xmfalcon", the Cortex-A55 sibling of GK7206) is a
placeholder: it builds and registers, but does not boot yet. Much of its config
is inherited from GK7206 and several values — DDR size among them — are still
unverified against the vendor SDK.

All 153 machines build and register. Every machine marked "yes" above boots
OpenIPC or vendor firmware to a shell prompt (artifacts/scripts staged in
`qemu-boot/run-<machine>.sh`); `-machine help` on either binary is the
authoritative list.

### V5 Model Suffix → Chip ID Mapping

From datasheet Section 1.2.14 and lab identification:

| Model | Chip | SoC ID | NPU | Max Res | DDR | Package |
|-------|------|--------|-----|---------|-----|---------|
| — | Hi3516CV608 | 0x3516C608 | 0.2 TOPS | 3M | DDR2 512Mb | QFN |
| 10B | Hi3516CV610 | 0x3516C610 | 0.5 TOPS | 5M | DDR2 512Mb | QFN |
| 20S | Hi3516CV613 | 0x3516C613 | 1 TOPS | 4K | DDR3 1Gb | QFN |
| 00S | unknown | — | 1 TOPS | 4K | DDR3 1Gb | QFN |
| 20G | unknown | — | 1 TOPS | 4K | DDR3 1Gb | QFN, GB35114 |
| 00G | unknown | — | 1 TOPS | 4K | ext DDR3 4Gb | BGA, GB35114 |

Hi3516DV500 (`0x3516D500`) and Hi3519DV500 (`0x3519D500`) are the `HISI_OT`
aarch64 die (Cortex-A55) — same V5 0x11xxxxxx peripheral map, now emulated as the
`hi3519dv500` / `hi3516dv500` machines (confirmed against the SPC011 SDK U-Boot).

## Peripheral Support Matrix (HiSilicon)

The other families' peripherals are listed in their `docs/<family>.md`.

| Peripheral | CV100 | CV200 | AV100 | CV300 | CV500 | 3519V101 | V4 (×8) | **V5 (×3)** |
|---|---|---|---|---|---|---|---|---|
| **Flash** | SFC350 | HiFMC | SFC350 | HiFMC | HiFMC | HiFMC | HiFMC | HiFMC |
| **Ethernet** | FEMAC | FEMAC | — | FEMAC | FEMAC | — | FEMAC | FEMAC |
| **SD/MMC** | himci×1 | himci×2 | himci×2 | himci×3 | himci×3 | himci×3 | SDHCI×2 | SDHCI×2 |
| **UARTs** | 3 | 3 | 4 | 3 | 3 | 5 | 3 | 3 |
| **SPI (PL022)** | — | 2 | 2 | 2 | 3 | 4 | 2 | 2 |
| **GPIO (PL061)** | 12 | 9 | 15 | 9 | 11 | 17 | 8-10 | 11 |
| **I2C** | — | 3 | 3 | 2 | 7 | 4 | 3 | 3 |
| **DMA (PL080)** | yes | yes | — | yes | — | — | — | — |
| **MIPI RX** | — | — | stub | — | yes | stub | yes | yes |
| **RTC** | — | — | yes | — | yes | yes | yes | yes |
| **VEDU/JPGE** | — | — | stub | — | yes | stub | **encodes** | **encodes**² |
| **VI/VPSS** | stub | stub | stub | — | stub | stub | **frames**¹ | **frames**² |
| **Watchdog** | yes | yes | yes | yes | yes | yes | yes | yes |
| **Sensor I2C** | — | — | — | — | — | — | yes | yes |
| **IVE** | — | — | — | — | — | — | **18 ops** | **34 ops**³ |
| **NPU** | — | — | — | — | — | — | — | stub |

Notes: `stub` = regbank stub only. `encodes` = H.264, H.265 and JPEG from
the vendor VENC stack; `frames`: the VI → VPSS pipeline (online, or VI
offline for sensors wider than 2304, IMX335 and GC4653) produces
pictures, so majestic and the SDK's `sample_venc` stream from a sensor
(`docs/hisilicon-venc.md`). ¹ EV200 / EV300 / 18EV300 / 16DV200 and their
Goke rebrands. V5 (×3) = CV608/CV610/CV613 (same die, different feature
tiers). AV100/3519V101 use GMAC (gigabit) — not emulated, boot without networking.
IVE = Intelligent Video Engine with 18 operations validated against real IVE silicon.
²: V5 (`gen=5`): majestic streams from an SC4336P through VI online,
VPSS and VEDU, and its AE and AWB converge on the ISP statistics
`hisi-vi` writes in the V5 layout (`test-hisi-majestic.sh --soc
hi3516cv610`). ³: V5's IVE runs its ops as tasks on the SVP NPU's task
scheduler (`hisi-ive-npu`): 32 of its ops, through `ive.ko`, their
arithmetic fitted against a CV608 board (`docs/ive-registers.md`, "V5").

## Project Structure

```
qemu/
├── hw/arm/hisilicon.c           # HiSilicon/Goke-rebrand machines (53)
├── hw/arm/hisilicon-hi3520v100.c # Hi3520 V100: ARM1176 master + ARM926 slave, parallel NOR, IPCM
├── hw/misc/hisi-sysctl.c        # SysCtrl (SoC ID, reset, general registers)
├── hw/misc/hisi-crg.c           # CRG clock/reset stub
├── hw/misc/hisi-fmc.c           # HiFMC V100 flash controller (CV200+, flash-file for dumps)
├── hw/misc/hisi-gzip.c          # Hardware GZIP decompressor (U-Boot hw_compressed)
├── hw/misc/hisi-sfc350.c        # HISFC350 flash controller (CV100, AV100; v300 on Hi3521V100)
├── hw/misc/hisi-ddrc-v1.c       # V1 DDR controller/PHY: DDR dead until reg_info runs
├── hw/misc/hisi-himci.c         # DW MMC (himciv200) SD/MMC controller
├── hw/misc/hisi-regbank.c       # Generic RAM-backed register bank
├── hw/misc/hisi-ipcm.c          # IPCM inter-core mailbox (Hi3520 V100, PL320 layout)
├── hw/misc/hisi-viu-v100.c      # Hi3520 V100 VIU: 16 field-based capture channels, test card
├── hw/misc/hisi-vou-v100.c      # Hi3520 V100 VOU: HD/AD/SD channels, video + graphics layers
├── hw/misc/hisi-vedu-v100.c.inc # Hi3520 V100 VEDU (hisi-vedu gen 1): MMIO jobs, main + minor H.264
├── hw/misc/hisi-ive.c           # IVE: 18 ops (SAD, CCL, Sub, Thresh, Erode...)
├── hw/misc/hisi-ive-npu.c       # V5 IVE: ops as SVP NPU tasks (34 ops)
├── hw/misc/hisi-ive-ops.c       # IVE image ops on host buffers, shared by V4 and V5
├── hw/misc/hisi-fastboot.c      # Boot ROM fastboot serial protocol (defib compat)
├── hw/misc/hisi-vedu.c          # V4 / V5 video encoder: VEDU (H.264/H.265) + JPGE; Hi3520 V100 (gen 1)
├── hw/misc/hisi-vi.c            # V4 VI capture + ISP pipe: the frame clock
├── hw/misc/hisi-vpss.c          # V4 VPSS online / node list: paints the channels' frames
├── hw/misc/hisi-scene.c         # V4 camera twin: the scene the sensor looks at (PPM/PFM, light)
├── hw/i2c/sensor-sync.c         # sensor timing: frame-start latching, group hold, violations
├── hw/misc/hisi-mipi-rx.c       # MIPI RX controller stub
├── hw/misc/hisi-rtc.c           # SPI-bridge RTC device
├── hw/net/hisi-femac.c          # Fast Ethernet MAC + MDIO PHY stub
├── hw/net/hisi-h2gmac.c         # Hi3520 V100 H2GMAC: RX/TX address FIFOs, MII PHY
├── hw/pci-host/hisi-hi3520v100-pci.c # Hi3520 V100 PCI host: configuration by DMA, pass-through windows
├── hw/ide/atp862x.c             # Acard ATP8624/8620 SATA (AHCI, Acard PRD format, patch 0033)
├── hw/i2c/hisi-i2c.c            # HiBVT I2C controller
├── hw/i2c/neowine-alpu.c        # NeoWine ALPU copy-protection chip on bit-banged GPIO I2C (Hi3520 V100 DVR app)
├── hw/i2c/nextchip-nvp1104.c    # NVP1104 4-channel analog video decoder (Hi3520 V100 DVR)
├── hw/i2c/hisi-gpio-i2c.c       # GPIO bit-banged I2C bridge, ACK-tolerant (Hi3520 V100 GPIO0)
├── chardev/hisi-mcu.c           # Hi3520 V100 DVR board MCU (8051) serial peer on UART2
├── hw/i2c/hisi-imx585.c         # IMX585 linear RAW12 and exposure timing
├── hw/i2c/hisi-imx335.c         # IMX335 and IMX347 image sensor I2C device
├── include/hw/arm/hisilicon.h   # SoC config structure + constants
├── hw/arm/xiongmai.c            # Xiongmai XM510/XM530/XM550 cameras, XM8536E/XM8520D/XM8521DV200 NVR/DVRs
├── hw/misc/xm-vo2.c             # NVR/DVR display: windows, GUI, cursor on HDMI
├── hw/misc/xm-vc8000d.c         # Hantro VC8000D / G2 decoder (libavcodec)
├── hw/misc/xm-h2.c              # Hantro H2 (VC8000E) encoder: H.265, H.264, JPEG
├── hw/misc/xm-dvr-vi.c          # DVR capture of the AHD receivers' ports
├── hw/misc/xm-dvr-vpss.c        # DVR scaler
├── hw/misc/xm-dvr-osd.c         # DVR OSD engine (jobs complete, nothing drawn)
├── hw/misc/xm-rtc2.c            # NVR/DVR RTC
├── hw/i2c/nvp6158.c             # Nextchip NVP6158C AHD receiver
├── hw/i2c/tp2830.c              # Techpoint TP2830 AHD receiver
├── hw/usb/hcd-dwc2.c            # QEMU's DWC2 host, fixed: core soft reset, IRQ level per host
├── hw/usb/mt7601u-wifi.c        # MediaTek MT7601U USB Wi-Fi + WPA2 access point, built with FULLHAN
├── hw/usb/dev-storage.c         # QEMU's USB stick, fixed: short replies cut at the host's length
├── hw/misc/xm-sysctl.c          # XM SYS_CTRL: soft reset, PLL lock
├── hw/misc/xm-ddrc.c            # XM510 uPCTL DDR controller (U-Boot)
├── hw/misc/xm-sfc.c             # xmsfc v1/v2 SPI-NOR controller (flash-file)
├── hw/net/xm-dwmac.c            # xmmac: DWMAC 10/100, XM MAC layout
├── include/hw/arm/xiongmai.h    # XmSoCConfig
├── hw/arm/goke.c                # Goke GK7101/GK7102 machines, boot ROM, HAL hand-off
├── hw/misc/gk-vic.c             # Ambarella-style VIC (edge latch, sense/event)
├── hw/misc/gk-timer.c           # Three Ambarella interval timers
├── hw/misc/gk-wdt.c             # Ambarella watchdog (reboot path)
├── hw/misc/gk-sflash.c          # Goke SPI-NOR controller (flash-file)
├── hw/misc/gk-ephy.c            # Internal Ethernet PHY, memory-mapped MII
├── hw/i2c/gk-idc.c              # Ambarella IDC I2C master
├── hw/misc/gk-remap.c           # GK710xS register layouts over the GK710x models
├── hw/misc/gk-dma.c             # GK710xS DMA controller (descriptor chains)
├── hw/arm/fullhan.c             # Fullhan machines, synthetic mask ROM
├── hw/misc/fh-pmu.c             # Fullhan PMU: chip IDs, resets, PLLs -> timer clock
├── hw/intc/fh-intc.c            # DW APB ICTL interrupt controller
├── hw/timer/fh-timer.c          # DW APB timers (clocked by the PMU)
├── hw/timer/fh-pts.c            # FH8632 PTS counter (its clocksource)
├── hw/char/fh-uart.c            # DW APB UART: 16550 + USR
├── hw/gpio/fh-gpio.c            # DW APB GPIO (the flash's chip select, left an output by the ROM)
├── hw/ssi/fh-spi.c              # DW SSI + Fullhan SPIC (swap, data window)
├── hw/dma/fh-axi-dmac.c         # DW AXI DMAC (FH885xV200 / FH865x)
├── hw/dma/fh-ahb-dmac.c         # DW AHB DMAC (older dies)
├── hw/i2c/fh-i2c.c              # DW I2C master
├── hw/rtc/fh-rtc.c              # Fullhan RTC, command-based and v1 layouts
├── hw/watchdog/fh-wdt.c         # DW watchdog
├── hw/misc/fh-efuse.c           # eFuse controller
├── hw/misc/fh-arc.c             # FH8626V100 ARC600: ARCompact core run from DDR (OpenIPC's echo firmware)
├── hw/misc/fh-csi.c             # FH8626V100 MIPI CSI-2 receiver + wrapper
├── hw/misc/fh-isp.c             # FH8626V100 ISP + VPU: frames, statistics, IRQs for OpenIPC's media drivers
├── hw/misc/fh-pae.c             # FH8626V100 PAE H.264 encoder (Main, CABAC) for OpenIPC's fh8626-encoder
├── hw/misc/fh-jpeg.c            # FH8626V100 JPEG encoder for OpenIPC's fh8626-jpeg
├── hw/arm/molchip.c             # Molchip FY01 / FY10P machines, mask ROM stand-in
├── hw/ssi/mc-spic.c             # Molchip SPI flash controller, NOR and NAND
├── hw/dma/mc-dma64.c            # Molchip 32-channel DMA with request lines
├── hw/misc/mc-regbank.c         # Molchip system registers: DDR done bits, core 1's release, reset
├── hw/timer/mc-timer.c          # Molchip FY10P delay timers and the system counter
├── hw/gpio/mc-gpio.c            # Molchip GPIO
├── hw/rtc/mc-rtc.c              # Molchip RTC, command-based
├── hw/watchdog/mc-wdt.c         # Molchip watchdog
├── hw/misc/mc-vdu.c             # Molchip FY01 video decoder (Wave5): H.264 / H.265, over FFmpeg
├── hw/misc/mc-vdu2.c            # Molchip FY10P video decoder, by slices: H.264 / H.265, over FFmpeg
├── hw/misc/mc-bgm.c             # Molchip FY10P background model
├── hw/misc/mc-nna.c             # Molchip FY10P neural network block: job lists only
├── hw/misc/mc-vdsp.c            # Molchip FY01 vision DSP: the driver's handshake only
├── hw/misc/mc-ir.c              # Molchip infrared receiver, keys by qom-set
├── hw/misc/mc-pwm.c             # Molchip PWM, readable by qom-get
├── hw/misc/mc-adc.c             # Molchip FY10P ADC and key pad
├── hw/misc/mc-spinlock.c        # Molchip FY10P hardware spinlocks
├── hw/misc/mc-codec.c           # Audio codecs' registers on I2C
├── hw/misc/mc-vppu.c            # Molchip scaler, blitter and copier
├── hw/misc/mc-vpu.c             # Molchip scaler in front of the encoders
├── hw/misc/mc-jpeg.c            # Molchip JPEG encoder / decoder
├── hw/display/mc-vou.c          # Molchip display: HDMI / VGA and CVBS consoles
├── hw/display/mc-hdmi.c         # Molchip HDMI transmitter, with an EDID
├── hw/audio/mc-i2s.c            # Molchip I2S: to an audiodev or WAV files, a tone in
├── include/hw/misc/mc-dmu.h     # Molchip FY10P register lists (BGM, NNA)
├── include/hw/misc/mc-media.h   # Molchip pixel formats the media blocks share
├── hw/arm/ambarella.c           # Ambarella S3L machine, generated device tree
├── hw/misc/amb-vic.c            # Ambarella VIC and the scratchpad that names the IRQ
├── hw/misc/amb-timer.c          # Eight Ambarella interval timers
├── hw/misc/amb-rct.c            # Ambarella reset and clock tree
├── hw/misc/amb-gpio.c           # Ambarella GPIO; 107 holds the sensor in reset
├── hw/misc/amb-nand.c           # Ambarella FIO, FDMA and a 128 MiB NAND
├── hw/i2c/amb-idc.c             # Ambarella IDC I2C master
├── hw/arm/grainmedia.c          # Grain Media GM813x machines, mask ROM stand-in
├── hw/arm/grainmedia-gm8126.c   # Grain Media GM8126 machine
├── hw/mips/ingenic.c            # Ingenic T10..T41 machines, mask ROM stand-in, bootm
├── hw/misc/ingenic-cpm.c        # CPM: PLL lock, divider busy, per-SoC PLL encodings
├── hw/intc/ingenic-intc.c       # XBurst1 INTC
├── hw/intc/ingenic-ccu.c        # XBurst2 CCU + per-core INTC, second core start
├── hw/timer/ingenic-ost.c       # System OST; XBurst2 global and core OSTs
├── hw/timer/ingenic-tcu.c       # TCU, watchdog (reboot), the boot loaders' OST
├── hw/ssi/ingenic-sfc.c         # SFC v1/v2: phases, PIO, DMA, command table
├── hw/sd/ingenic-msc.c          # jzmmc SD host, SDMA descriptors, card detect GPIO
├── hw/net/ingenic-gmac.c        # Synopsys GMAC 3.x, 8-word descriptors, IP101G PHY
├── hw/i2c/ingenic-i2c.c         # DW_apb_i2c master
├── hw/gpio/ingenic-gpio.c       # GPIO with the shadow port
├── hw/misc/ingenic-ddr.c        # DDRC/PHY: the DDR init polls
├── hw/rtc/ingenic-rtc.c         # RTC / hibernation (power-off)
├── hw/misc/ingenic-efuse.c      # EFUSE, blank
├── hw/audio/ingenic-aic.c       # AIC (I2S) FIFOs + internal codec: tone in, audiodev out
├── hw/dma/ingenic-pdma.c        # PDMA: descriptor rings, AUTO copies, request lines
├── hw/ssi/ingenic-ssi.c         # SSI SPI masters, chip selects, PDMA requests
├── hw/misc/ingenic-aes.c        # AES ECB/CBC by DMA or by block
├── hw/misc/ingenic-hash.c       # MD5 / SHA-1 / SHA-2 by DMA
├── hw/misc/ingenic-rsa.c        # RSA-1024/2048 modular exponentiation
├── hw/misc/ingenic-dtrng.c      # true random number generator
├── hw/mips/realtek-rts.c        # Realtek RTS3903 machine: flash boot, bootm
├── hw/misc/rts-sysctl.c         # clocks, PLLs, watchdog, chip ID
├── hw/misc/rts-ddrc.c           # DDR controller / PHY: the DDR init polls
├── hw/misc/rts-xb2.c            # PWM, SAR ADC, RTC and their interrupts
├── hw/misc/rts-isp.c            # ISP at its MCU's mailbox: streams of the scene
├── hw/misc/rts-osd2.c           # OSD blender: command lists, six pixel formats
├── hw/misc/rts-jpgenc.c         # JPEG encoder
├── hw/misc/rts-audio.c          # audio DMA, codec: tone in, audiodev out
├── hw/misc/rts-crypto.c         # AES / DES / 3DES engine
├── hw/gpio/rts-gpio.c           # GPIO, pin control
├── hw/ssi/rts-qspi.c            # quad SPI flash controller
├── hw/sd/rts-sdhc.c             # SD host (Realtek card-reader core)
├── hw/net/rts-r8168.c           # RTL8168-type Ethernet
├── hw/misc/gm-pmu.c             # FTPMU010: chip ID, strap, PLLs -> PCLK, FCS interrupt
├── hw/misc/gm-ddrc.c            # FTDDRC010: init done, DRAM size code
├── hw/intc/gm-intc.c            # FTINTC030 interrupt controller (per-CPU targets)
├── hw/timer/gm-timer.c          # FTTMR010 timers (clocked by the PMU)
├── hw/watchdog/gm-wdt.c         # FTWDT010 watchdog (the reboot path)
├── hw/gpio/gm-gpio.c            # FTGPIO010
├── hw/i2c/gm-i2c.c              # FTI2C010 byte-at-a-time I2C master
├── hw/ssi/gm-spi020.c           # FTSPI020 command-based flash controller, RX FIFO, DMA requests
├── hw/dma/gm-dmac.c             # FTDMAC020 AHB DMA, linked lists, handshake lines
├── hw/usb/gm-otg.c              # FOTG210: FUSBH200 EHCI + OTG glue
├── hw/misc/gm-vcap.c            # VCAP300 capture: link lists, OpenIPC logo picture, sync timer
├── hw/misc/gm-3dnr.c            # FT3DNR200: command lists, frame copy
├── hw/misc/gm-scaler.c          # scaler300: link lists, UYVY scaling / fills
├── hw/misc/gm-h264e.c           # MCP280 H.264: header FIFO + slice data (hantro-h264.c)
├── hw/misc/gm-mcp100.c          # MCP100 codec control (embedded CPU handshake)
├── hw/display/gm-lcd.c          # LCD200 vertical interrupt (the video graph's clock)
├── hw/display/gm-2d.c           # GM2D 2D engine: magic, job completion
├── hw/arm/anyka.c               # Anyka AK39xx machines, synthetic mask ROM
├── hw/misc/ak-sysctrl.c         # AK39 SYSCTRL: chip ID, IRQ controller, timers, WDT, RTC
├── hw/misc/ak-l2.c              # L2 buffer SRAM + DMA (UART / SPI data path)
├── hw/misc/ak-ddrc.c            # DDR2 controller (init-done poll)
├── hw/char/ak-uart.c            # UART on L2 rings
├── hw/ssi/ak-spi.c              # SPI master, PIO + L2
├── hw/ssi/ak-spinor.c           # Byte-wise SPI NOR (flash-file, any JEDEC ID)
├── hw/gpio/ak-gpio.c            # GPIO (pull-up inputs, flash CS on EV330)
├── hw/i2c/ak-i2c.c              # I2C, EV200/EV300 and EV330 layouts
├── hw/usb/ak-usb.c              # MUSB-style OTG, nothing plugged in
├── hw/sd/ak-mci.c               # MCI SD/MMC host (sd-bus, FIFO)
├── include/hw/arm/anyka.h       # AkSoCConfig
├── hw/arm/sigmastar.c           # SigmaStar infinity2m/Ifado/infinity3/Iford/Ifliegen/infinity6 machines, synthetic mask ROM
├── hw/misc/sstar-riu.c          # RIU register file under the models, boot status bits
├── hw/intc/sstar-intc.c         # Main interrupt controller (masks on the way to the GIC)
├── hw/timer/sstar-timer.c       # PIU timers + watchdog
├── hw/char/sstar-uart.c         # 16550 on the RIU stride + DesignWare USR
├── hw/ssi/sstar-fsp.c           # ISP/FSP/QSPI SPI-NOR controller, XIU window (flash-file)
├── hw/dma/sstar-bdma.c          # BDMA (flash -> IMI, MIU -> FSP page program)
├── hw/net/sstar-emac.c          # EMAC + internal PHY
├── hw/usb/sstar-uhc.c           # EHCI hosts behind the RIU (fusbh200-ehci-usb)
├── hw/misc/sstar-vpu.c          # WAVE5 video decoder, firmware interface + libavcodec
├── hw/display/mstar-disp.c      # GOP/MOP scan-out, display-top vsync (ported)
├── hw/display/mstar-ge.c        # GE 2D engine (ported)
├── hw/rtc/sstar-rtc.c           # infinity/infinity3 PM RTC (seconds counter, alarm)
├── hw/misc/sstar-vip-gamma.c    # infinity3 scaler gamma SRAM ports (YUV, RGB)
├── hw/misc/sstar-i3-isp.c       # infinity3 ISP/CSI: sensor scene, pixel pipeline, AE/AWB stats
├── hw/misc/sstar-i3-scl.c       # infinity3 scaler interrupts and DMA clients
├── hw/misc/sstar-mfe.c          # infinity3 MFE H.264 encoder (CAVLC, CABAC)
├── hw/misc/sstar-vhe.c          # infinity3 VHE (Hantro H2v3) H.265 encoder
├── hw/misc/sstar-i3-jpe.c       # infinity3 JPEG encoder
├── hw/misc/sstar-i3-bach.c      # infinity3 audio DMA (playback, capture)
├── hw/gpio/sstar-i3-gpio.c      # infinity3 GPIO, SAR ADC, PM-sleep irqchip, day/night
├── include/hw/arm/sigmastar.h   # SsSoCConfig
├── hw/arm/novatek.c             # Novatek NT9856x machines (generated DT), NT98533, NT98332, NT98633
├── hw/arm/nvt-lzma.c            # LZMA decoder for the NA51103 boot stand-in
├── hw/misc/nvt-dai.c            # NA51103 audio interfaces (I2S DMA, silence)
├── hw/misc/nvt-engine.c         # HDAL media engines: link lists, job done
├── hw/misc/nvt-hdmi.c           # NA51103 HDMI TX status (clock stable, mute)
├── hw/display/nvt-lcd300.c      # NA51103 LCD300: vsync, channel scan-out, write-back
├── hw/display/nvt-lcd210.c      # NA51103 / NA51068 LCD210 + TVE100: the CVBS / VGA console
├── hw/misc/nvt-h26xdec.c        # NA51103 H.26x decoder: link lists, libavcodec
├── hw/misc/nvt-top.c            # TOP: pinmux storage, chip ID
├── hw/misc/nvt-cg.c             # Clock generator: PLL ratios, gates, resets
├── hw/misc/nvt-wdt.c            # Keyed watchdog, manual reset
├── hw/misc/nvt-otp.c            # OTP / eFuse controller, blank array
├── hw/misc/nvt-crypto.c         # Crypto engine: AES/DES/3DES, ECB..CTR, GCM, descriptor DMA
├── hw/misc/nvt-hash.c           # Hash engine: SHA-1/256 and HMAC, chunked DMA
├── hw/misc/nvt-rsa.c            # RSA engine: modular exponentiation to 2048 bits
├── hw/misc/nvt-media.c          # HDAL media engines: SIE frames, IPP / gfx linked lists, codecs
├── hw/misc/nvt-audio.c          # DAI + EAC: audio DMA at the CG's rate, test tone, audiodev in / out
├── hw/display/nvt-ide.c         # IDE display engine: layers scanned out to QEMU's console (LCD panel)
├── hw/display/nvt-dsi.c         # MIPI DSI host: LP command bytes, frames to the DSI panels
├── hw/misc/nvt-pixel.c          # their pixels: test pattern, RAW packing, Bayer to YUV, JPEG encoder
├── hw/misc/nvt-gfx.c            # 2D graphics ops (copy, arithmetic, fill, pack, ARGB blend, flips), ISE scaling
├── hw/misc/nvt-h26x.c           # H.26x pictures: x264 / x265 slices under the driver's headers, else filler
├── hw/misc/nvt-ai.c             # AI engines: CNN layers, NUE fully connected, NUE2 preprocessing
├── hw/misc/nvt-pwm.c            # PWM: enable/disable, cycle-count runs, stop interrupts
├── hw/timer/nvt-timer.c         # Novatek timers: one-shot / free run, timer 0 at 1 MHz
├── hw/rtc/nvt-rtc.c             # RTC (CSET handshake) + power button, reboot
├── hw/gpio/nvt-gpio.c           # GPIO: NA51089 (40 interrupt pins), NA51103 layouts
├── hw/ssi/nvt-flash.c           # SPI NOR controller (operation sequencer, flash-file)
├── hw/sd/nvt-sdio.c             # Novatek SD hosts (descriptor / plain DMA, PIO)
├── hw/net/nvt-eqos.c            # DWC Ethernet QoS (GMAC 4.x) + embedded PHY
├── hw/usb/nvt-usb.c             # Novatek FOTG200 host: FUSBH200 EHCI + OTG glue
├── hw/i2c/nvt-i2c.c             # Novatek I2C controllers (PIO chunks)
├── hw/ssi/nvt-spi.c             # Novatek SPI masters (polled packets, SSI bus)
├── include/hw/arm/novatek.h     # NvtSoCConfig
├── include/hw/arm/goke.h        # GkSoCConfig
├── hw/arm/axera.c               # Axera AX630C machine: GIC-400, generic timer, DW-APB UART0
├── include/hw/arm/axera.h       # AxeraSoCConfig
└── setup.sh                     # Clone QEMU v10.2.0, copy sources, build
qemu-boot/
├── run-cv100.sh                 # Run scripts for each boot-tested platform
├── run-cv200.sh
├── run-av100.sh
├── run-cv300.sh
├── run-cv500.sh
├── run-3519v101.sh
├── run-ev300.sh
├── run-ev300-flash.sh           # Boot from SPI NOR flash dump (no -kernel needed)
├── mk-ev300-nand.sh             # Assemble OpenIPC ev300 SPI-NAND/UBI image
├── run-ev300-nand.sh            # Boot from SPI NAND image (UBI rootfs)
├── run-gk7205v510-nand.sh       # Boot a GD5F1GM7 SPI-NAND camera dump
├── run-cv610.sh
├── run-xm510.sh                 # Xiongmai XM510, OpenIPC xm510_lite
├── run-gk7102.sh                # Goke GK7102: flash dump, or OpenIPC + vendor HAL
├── run-ssr621q.sh               # SigmaStar SSR621Q NVR: flash dump to the GUI
├── run-nt98562.sh               # Novatek NT98562/NT98566: OpenIPC on NOR, or FLASH= image
├── nvtpack2flash.py             # Novatek NVTPACK (FW9856xA.bin) -> raw NOR / NAND image
├── run-nt98332.sh               # Novatek NT98332: NVR NOR image, GUI, mouse, SATA
├── run-xm530-camera.sh          # XM530 + OpenIPC as a camera on the NT98332's QEMU LAN
├── uboot-env.py                 # Write a U-Boot env (defaults + settings) into a flash image
├── run-fullhan.sh               # Fullhan: boot a NOR image (dump or OpenIPC) on any fh* machine
├── run-molchip.sh               # Molchip: boot a DVR / NVR dump on fy01 or fy10p
├── fh-openipc-flash.sh          # Fullhan: OpenIPC release onto a dump's vendor U-Boot
├── test-fullhan-boot.sh         # Fullhan OpenIPC kernel: login, DHCP, JFFS2 written back
├── test-fullhan-wifi.sh         # Fullhan OpenIPC + MT7601U USB Wi-Fi: WPA2, DHCP, driver unload
├── test-s3l-boot.sh             # Ambarella S3L: ipctool and load_ambarella on a guest
├── test-grainmedia-boot.sh      # Grain Media OpenIPC kernel: login, DHCP, JFFS2 written back
├── test-grainmedia-rtsp.sh      # Grain Media camera dump from flash: its RTSP H.264 decodes
├── test-ingenic-boot.sh         # Ingenic OpenIPC: -kernel or SPL+U-Boot from flash; login, DHCP, JFFS2
├── run-rts3903-dump.sh          # Realtek RTS3903 camera dump, on a copy, to its shell
├── test-novatek-boot.sh         # NT9856x kernel to a PID-1 check script: NOR r/w, DHCP+HTTP, reboot
├── test-novatek-uboot.sh        # NT9856x vendor U-Boot: stop autoboot, dhcp, tftp, ping, SD card
├── build-novatek-test-kernel.sh # OpenIPC nt9856x kernel + EHCI/usb-storage/PWM/crypto, for the tests below
├── test-novatek-usb.sh          # NT9856x USB stick under the vendor EHCI driver
├── test-novatek-pwm.sh          # NT9856x PWM through /sys/class/pwm (pwm-na51055.c)
├── test-novatek-crypto.sh       # NT9856x crypto engines: testmgr self-tests of the vendor drivers
├── test-novatek-hdal.sh         # NT9856x HDAL: load_novatek binds the media engines; SDK samples run
├── build-novatek-hdal-samples.sh # the SDK's HDAL samples, uClibc-built, for test-novatek-hdal.sh
├── test-novatek-nand.sh         # NT98566 SPI NAND: vendor U-Boot nand r/w, UBIFS across a reboot
├── sstar-env.py                 # Set U-Boot env vars in a SigmaStar flash image
├── fake-ipcam.py                # RTSP/ONVIF camera: synthetic H.264 pattern, or H.264/H.265 files
├── gk710x-halmap.py             # Run the GK710x HAL under Unicorn, print its map
├── test-sysupgrade.sh           # sysupgrade --archive on emulated NOR
├── test-firstboot.sh            # firstboot wipes the overlay, camera boots
├── test-overlay-keep.sh         # firmware#2613: unmountable overlay survives
├── test-ive-init.c              # IVE basic test (hw_id, dma, sad, ccl)
├── test-ive-ops.c               # IVE operations test for QEMU (register-level)
├── test-ive-mpi.c               # IVE operations test for real board (MPI API)
├── test-ive-video-mpi.c         # IVE video processing for real board (MPI API, 352×288)
├── test-ive.c                   # IVE test (standalone)
├── test-ive-video.c             # IVE motion detection on video frames (QEMU)
├── test-ive-abandoned.c         # IVE abandoned object detection (QEMU)
├── test-fastboot.sh             # End-to-end fastboot test (QEMU + defib)
└── test-fastboot-protocol.py    # Protocol-level fastboot test (no defib)
demo/
├── generate_scene.py            # Synthetic CCTV scene generator
├── generate_abandoned.py        # Synthetic abandoned bag scene generator
├── ive_demo.py                  # Host reference SAD+CCL + visualization
├── abandoned_demo.py            # Host reference abandoned object + visualization
└── run_demo.sh                  # End-to-end demo orchestration
docs/
├── xiongmai.md                  # XM510/XM530/XM550 memory map, with kernel sources
├── goke-gk710x.md               # GK7101/GK7102: the HAL, real memory map, boot
├── anyka.md                     # AK39xx: L2 buffer, mask ROM, boot NOR
├── fullhan.md                   # Fullhan: generations, mask ROM, SPIC, DMACs
├── molchip.md                   # Molchip FY01 / FY10P: map, boot, what is not modelled
├── ambarella.md                 # Ambarella S3L: map, what it proves and what it does not
├── grainmedia.md                # Grain Media GM813x: map, nsboot boot chain, video, audio, MJPEG
├── ingenic.md                   # Ingenic T-series: map, CPUs, mask ROM and cache-as-RAM, devices
├── realtek.md                   # RTS3903: Lexra core, map, boot, what is not modelled
├── sigmastar.md                 # SigmaStar/MStar infinity2m/infinity3: RIU banks, boot chain
├── novatek.md                   # NT9856x, NT9852x, NT9853x, NT9832x, NT98332, NT98633: DT, loader stand-in, media
├── ive-registers.md             # IVE register map (from live EV300 capture)
├── ive-applications.md          # IVE-based video analytics for OpenIPC
├── ive-eval-methodology.md      # IVE motion/abandoned detection evaluation
├── meva-dataset-spec.md         # MEVA dataset download + evaluation index
├── xnn-registers.md             # IVE XNN dispatch: registers and task nodes
├── xnn-ioctl-trace-spec.md      # XNN ioctl reverse-engineering spec
└── nnie-vs-npu.md               # NNIE vs SVP_NPU architecture comparison
qemu-src/                        # (generated by setup.sh, not committed)
```

## Quick Start

```bash
# Build QEMU
bash qemu/setup.sh
```

### Method 1: Boot from flash image (recommended)

The simplest way to get started. Uses a single binary file — either a pre-built
full flash image from [OpenIPC](https://openipc.org/) or a raw dump from a real
IP camera's SPI NOR flash chip.

```bash
# Option A: Download a pre-built OpenIPC full flash image
#   Go to https://openipc.org/cameras/vendors/hisilicon/socs/hi3516ev300
#   and click "Download full image" (8MB NOR, lite)
#   Save as e.g. openipc-hi3516ev300-lite-8mb.bin

# Option B: Read flash from a real camera using a programmer
#   flashrom, CH341A, or similar → flash_dump.bin

# Boot (U-Boot and kernel load from flash, just like real hardware)
bash qemu-boot/run-ev300-flash.sh openipc-hi3516ev300-lite-8mb.bin

# Or with a camera flash dump
bash qemu-boot/run-ev300-flash.sh /tmp/flash_dump_ev300.bin

# Or pass the flash image directly via the machine property — works
# for any SoC, regardless of which flash controller it instantiates:
qemu-system-arm -M hi3516ev300,flash-file=$flash -nographic
qemu-system-arm -M hi3516av100,flash-file=$flash -nographic   # also works
qemu-system-arm -M gk7205v200,flash-file=$flash  -nographic   # also works
```

The emulator includes a boot ROM that copies U-Boot from the flash memory
window to DDR and jumps to it — the same boot sequence as real silicon.
A hardware GZIP decompressor (`hisi-gzip`) handles U-Boot's compressed
first-stage loader. No separate kernel or rootfs files needed.

The machine-level `flash-file` property forwards to whichever flash
controller (`hisi-fmc` on V3+/Goke, `hisi-sfc350` on V1/V2A) the SoC
instantiates, so consumers don't need to know that detail. The legacy
device-level globals (`-global hisi-fmc.flash-file=…` /
`-global hisi-sfc350.flash-file=…`) still work for backward compat.

Default login: `root` / `12345`

#### Factory-locked NOR (recovery testing)

XM-flashed Winbond W25Q128s ship from the factory with `SR3.WPS = 1`
and every individual block-lock bit set. WPS is non-volatile, so it
survives power-cycle and even a fresh-U-Boot via the boot ROM —
every `sf erase` / `sf write` from a recovery agent silently no-ops
until firmware issues Winbond Global Block Unlock (`0x98`) and
clears `SR3.WPS`. The runtime kernel/U-Boot/agent has to do this
unlock dance to make the chip writable
([OpenIPC kernel workaround](https://github.com/OpenIPC/linux/commit/3961fada5)).

To exercise that recovery-unlock path under QEMU, use
`hisi-fmc.nor-wps-locked=on` (default `off`):

```bash
qemu-system-arm -M hi3516ev200 -kernel u-boot.bin \
    -global hisi-fmc.nor-wps-locked=on \
    -global hisi-fmc.flash-file=blank-flash.img
```

When on, the emulator starts the chip in the as-shipped state
(SR3.WPS=1, all blocks locked, none ever-unlocked) and logs:

```
hisi-fmc: factory-locked NOR (SR3.WPS=1, all 128 blocks locked);
firmware must Global-Unlock 0x98 + clear SR3.WPS before erase/program
will succeed
```

A test passes only if the firmware actually issues the unlock
sequence — without the knob, the same firmware silently "works"
against an emulator that never had the lock to begin with.

#### Single-I/O-only NOR (dual-read fallback testing)

Some Xiongmai hi3518ev200 boards carry a `0xc22017` NOR (sold as
MX25L6406E/MX25L6436F) that answers only plain single-I/O reads: every
dual- or quad-I/O read comes back as zeros, while writes, erases and
status reads keep working. Stock U-Boot then fails with
`Wrong Image Format for bootm command`, and a kernel booted another way
panics with `VFS: Unable to mount root fs`
([OpenIPC/firmware#646](https://github.com/OpenIPC/firmware/issues/646)).

`hisi-fmc.nor-single-io-only=on` (default `off`) reproduces that chip:
a DMA read whose `OP_CFG` interface type is anything but standard
returns zeros and logs a `guest_errors` line.

```bash
qemu-system-arm -M hi3516cv200,flash-file=$flash -m 64M -nographic \
    -global hisi-fmc.flash-jedec=0xc22017 \
    -global hisi-fmc.nor-single-io-only=on
```

NOR erases and programs complete instantly by default. A flash write then
takes seconds instead of the minute it takes on a camera, which hides
anything that races it: a process paging from the flash being rewritten,
a watchdog, a timeout. `hisi-fmc.erase-64k-us` and `hisi-fmc.page-program-us`
(default `0`) keep SR1's WIP bit set for as long as the chip would. The
W25Q128 typicals below make a 1 MB `flashcp` take 11 s, and they are what
reproduced the fixed-slot to split sysupgrade brick on hi3518ev200:

```bash
qemu-system-arm -M hi3518ev200,flash-file=$flash -nographic \
    -global hisi-fmc.erase-64k-us=150000 \
    -global hisi-fmc.page-program-us=700
```

#### Register-window aliasing

The HiFMC V100 in the Hi3516CV200, Hi3516CV300 and Hi3519V101 families
has registers up to `FMC_VERSION` (0xbc) and decodes only the low address
bits: its register block repeats every 0x200 bytes. On a Hi3516CV300 an
OpenIPC U-Boot that wrote 0 to `FMC_DMA_SADDRH_D0` (0x200, a register only
the later controllers have) zeroed `FMC_CFG` (0x1823 before, 0 after), and
the next DMA never finished: `Error: Wait dma int finish timeout!`
(fixed in OpenIPC/u-boot#387).

`hisi-fmc.reg-window` (default `0`, every offset its own register) masks
each register access to `offset & (reg-window - 1)`; the memory window is
unaffected. These machines set it to `0x200`. The Hi3536DV100/CV100,
Hi3521DV100/Hi3520DV400, Hi3521A/Hi3520DV300 and Hi3531A FMC has the same
register map but no hardware observation of the wrap yet, and their
released U-Boots write 0x200: they keep `0` until one is seen (`-global
hisi-fmc.reg-window=0x200` tries it). The CV500/EV200/EV300 and later
families, whose drivers program 0x200/0x210 as real registers, keep `0`.
A DMA started in boot mode (`FMC_CFG` bit 0 clear) never
signals done, so the zeroed `FMC_CFG` times out as on the camera.

#### SPI-NAND flash boot (UBI/UBIFS)

`hisi-fmc` also models a SPI-NAND chip (GigaDevice GD5F1GM7 by default:
2 KiB page, 128 KiB block, 128 MiB), so NAND/UBI firmware boots straight
from a flash image — boot ROM → U-Boot → UBI → kernel → UBIFS/ubiblock
root, the same path as silicon. A `flash-file` larger than 16 MiB is
auto-detected as SPI-NAND, and the SoC's SYSSTAT boot-strap reports the
NAND boot device so U-Boot takes the NAND path instead of probing NOR.

```bash
# Goke GK7205V510 — boot a real 128 MiB GD5F1GM7 camera dump:
bash qemu-boot/run-gk7205v510-nand.sh nand-dump.bin

# OpenIPC hi3516ev300 NAND build — assemble image, then flash-boot it:
bash qemu-boot/mk-ev300-nand.sh        # u-boot + release rootfs.ubi (UBIFS, /boot/fitImage)
bash qemu-boot/run-ev300-nand.sh
```

A stock Zenointel SD-2N-4G dump (MIS2009 sensor) boots the same way and
streams H.264; add `-icount shift=0`.

`nand-jedec` overrides the READ-ID and `nand-oob-size` the spare-area size
(128 for GD5F1GM7, 64 for W25N01GV) for firmware whose ID table differs —
e.g. the OpenIPC ev300 U-Boot wants W25N01GV
(`-global hisi-fmc.nand-jedec=0xEFAA21 -global hisi-fmc.nand-oob-size=64`).
Dual NOR+NAND boards (NOR boot/env, NAND rootfs) attach the second chip
with `-global hisi-fmc.nand-file=…`.

### Method 2: Boot with separate kernel and rootfs

Useful for development when you build kernel and rootfs independently and
want to iterate without reflashing.

```bash
# Download OpenIPC firmware components
cd qemu-boot
for soc in hi3516cv100 hi3516cv200 hi3516av100 hi3516cv300 hi3516cv500 hi3519v101 hi3516ev300; do
    curl -sL "https://github.com/OpenIPC/firmware/releases/download/latest/openipc.${soc}-nor-lite.tgz" \
        -o "openipc.${soc}-nor-lite.tgz"
    tar xzf "openipc.${soc}-nor-lite.tgz"
done
cd ..

# Boot any platform (pass kernel + rootfs via QEMU -kernel/-initrd)
bash qemu-boot/run-cv300.sh
bash qemu-boot/run-ev300.sh
bash qemu-boot/run-cv500.sh
# etc.
```

Default login: `root` / `12345`

### CV610 Boot (FIT image)

CV610 uses a FIT image (kernel + DTB in one file). Extract components first:

```bash
# Extract kernel, DTB, and rootfs from firmware
cd qemu-boot
dumpimage -T flat_dt -p 0 -o cv610.dtb firmware.bin.hi3516cv610
dumpimage -T flat_dt -p 1 -o kernel.hi3516cv610 firmware.bin.hi3516cv610
# rootfs is at offset 0x2A0000 in the firmware blob
dd if=firmware.bin.hi3516cv610 of=rootfs.squashfs.hi3516cv610 bs=1 skip=$((0x2A0000))

# Boot
bash run-cv610.sh
```

## Architecture

Each vendor family has its own machine file under `qemu/hw/arm/`
(`hisilicon.c`, `xiongmai.c`, `goke.c`, `anyka.c`, `sigmastar.c`,
`novatek.c`), and within a family the machines are table-driven: one config
struct per SoC and one `DEFINE_*_MACHINE()` line. The HiSilicon core works like
this: each SoC is a `HisiSoCConfig` struct with addresses, IRQs, and peripheral
counts, and a single `hisilicon_common_init()` handles all of them — adding a
new HiSilicon variant requires only a new config struct and a one-line
`DEFINE_HISI_MACHINE()` macro call. The rest of this section describes the
HiSilicon core; the other families are documented in `docs/<family>.md`.

### Memory Map Eras

| Era | SoCs | SysCtrl | UARTs | RAM | IRQ | GIC base |
|-----|------|---------|-------|-----|-----|----------|
| V1/V2 (0x20xx) | CV100, CV200 | 0x20050000 | 0x20080000 | 0x80M | VIC | — |
| V2A (0x20xx+GIC) | AV100 | 0x20050000 | 0x20080000 | 0x80M | GIC | 0x20301000 |
| V3 (0x12xx) | CV300 | 0x12020000 | 0x12100000 | 0x80M | VIC | — |
| V3.5 (unique) | CV500 | 0x12020000 | 0x120A0000 | 0x80M | GIC | 0x10301000 |
| V3A (0x12xx+GIC) | 3519V101 | 0x12020000 | 0x12100000 | 0x80M | GIC | 0x10301000 |
| V4 (0x12xx) | EV300, Goke | 0x12020000 | 0x12040000 | 0x40M | GIC | 0x10301000 |
| **V5 (0x11xx)** | **CV610** | **0x11020000** | **0x11040000** | **0x40M** | **GIC** | **0x12401000** |

### Appended DTB Auto-Patching

OpenIPC uImages for DT-based kernels have an appended device tree. The emulator
automatically patches it at boot:

- Adds `chosen/stdout-path` for console output
- Inserts padding for kernel's `atags_to_fdt()` initrd patching
- Unifies SP804 split clocks (e.g., AV100's 50 MHz/3 MHz → 3 MHz) to prevent timer storms
- Disables NAND controllers whose register-level polling hangs on stubs

This runs transparently — unmodified firmware artifacts work as-is.
CV610 uses a separate DTB file (`-dtb` flag) instead of appended DTB.

## SD Card Emulation

```bash
# Create a 64 MB image with FAT32
dd if=/dev/zero of=sdcard.img bs=1M count=64
echo -e "o\nn\np\n1\n\n\nt\nc\nw\n" | fdisk sdcard.img
LOOP=$(sudo losetup --find --show --partscan sdcard.img)
sudo mkfs.vfat -F 32 -n SDCARD "${LOOP}p1"
sudo losetup -d "$LOOP"

# Attach to any platform
bash qemu-boot/run-ev300.sh -drive file=sdcard.img,if=sd,format=raw
```

## Ethernet

The FEMAC device provides a single 8 KiB MMIO region with port, MDIO, and GLB
register blocks. An integrated PHY stub at MDIO address 1 reports 100 Mbps
full-duplex (PHY ID `0x00446161`). TX uses DMA read + `qemu_send_packet()`;
RX uses a 64-entry ring buffer with IRQ notification.

Run scripts pass `-nic user` for QEMU's SLIRP networking (NAT to host,
gateway `10.0.2.2`). PHY link-up takes a few seconds — DHCP may need a retry.

Note: AV100 and 3519V101 use GMAC (gigabit) which is not yet emulated;
those SoCs boot without networking.

## IVE (Intelligent Video Engine)

The IVE device (`hisi-ive`) provides hardware-accelerated image processing
for V4 SoCs. Register map reverse-engineered from live EV300 hardware capture
(554 register changes, see `docs/ive-registers.md`). 18 operations implemented,
validated against real IVE silicon on EV300 board:

| Category | Operations | Status |
|----------|-----------|--------|
| Memory | DMA (copy with stride) | ✓ HW verified |
| Motion detection | SAD (4×4 block diff + threshold), CCL (connected components) | ✓ HW verified |
| Pixel-wise | Sub, Add (weighted blend), And, Or, Xor | ✓ HW verified |
| Thresholding | Thresh (binary), Hist (256-bin histogram) | ✓ HW verified |
| Convolution | Filter (5×5 kernel), Sobel (3×3 edge detection) | ✓ HW verified |
| Morphology | Dilate (5×5 max), Erode (5×5 min) | ✓ HW verified |
| Analysis | Integ (integral image), Map (LUT), NCC (cross-correlation) | ✓ verified |
| Background | GMM2 (Gaussian Mixture Model, stateful per-pixel) | ✓ verified |

### Validation against real hardware

Two test binaries validate the same algorithms through different paths:

| Test | Platform | Path | Image size |
|------|----------|------|-----------|
| `test-ive-mpi` | Real EV300 board | MPI API → libmpi.so → kernel module → IVE silicon | 64×64 |
| `test-ive-ops` | QEMU | Register writes → hisi-ive.c device | 64×64 |

Per-pixel output values match between real IVE hardware and QEMU emulation:
```
            Real HW                    QEMU
sub:        [18,22,26,30]              [18,22,26,30]       ✓
and:        [13,0,17,0]                [13,0,17,0]         ✓
or:         [31,62,63,98]              [31,62,63,98]       ✓
xor:        [18,62,46,98]              [18,62,46,98]       ✓
thresh:     [0,0,0,0]                  [0,0,0,0]           ✓
sobel:      [28,56,56,56]              [28,56,56,56]       ✓
dilate:     [223,255,255,255]          [223,255,255,255]    ✓
erode:      [0,0,0,0]                  [0,0,0,0]           ✓
```

```bash
# QEMU test (register-level, runs as init in initramfs)
CC=path/to/arm-openipc-linux-musleabi-gcc
$CC -static -O2 -o /tmp/init qemu-boot/test-ive-ops.c
mkdir -p /tmp/ive && cp /tmp/init /tmp/ive/init
cd /tmp/ive && find . | cpio -oH newc | gzip > /tmp/ive.gz
qemu-system-arm -M hi3516ev300 -m 128M \
    -kernel qemu-boot/uImage.hi3516ev300 -initrd /tmp/ive.gz \
    -nographic -serial mon:stdio \
    -append "console=ttyAMA0,115200 mem=128M root=/dev/ram0 rdinit=/init"

# Real board test (MPI API, needs SDK libs)
$CC -o test-ive-mpi qemu-boot/test-ive-mpi.c -I$SDK/include -L$LIBS -lmpi -live ...
# Upload and run: load_hisilicon -i; killall majestic; ./test-ive-mpi
```

### Full Hardware Pipeline

The real board test (`test-ive-video-mpi`) uses a **full hardware pipeline** with
zero CPU pixel loops. Reads Y4M (YUV4MPEG2 Cmono) or legacy raw .bin files.
Resolution is parsed from the Y4M header — follows Majestic's approach:
`MD_SIZE(x) = (x/2) & ~0xF` (half sensor resolution, 16-byte aligned).

| Platform | Binary | IVE path | Notes |
|----------|--------|----------|-------|
| Real EV300 board | `test-ive-video-mpi` | MPI API → libmpi.so → kernel module → IVE silicon | Ground truth |
| QEMU | `test-ive-video` | Register writes → hisi-ive.c device | Emulation |
| Host | `ive_demo.py` / `abandoned_demo.py` | Python reference + visualization | Demo video |

#### Motion Detection: SAD → CCL (2 IVE ops)

```
Frame (960×528) → SAD 4×4 blocks → threshold output (240×132) → CCL → blob regions
```

```bash
# Convert 1080p source to Majestic-equivalent resolution
ffmpeg -y -i source.mp4 -vf "scale=960:528,format=gray" -r 10 \
    -pix_fmt gray -f yuv4mpegpipe output.y4m

# Run on real IVE hardware
ssh root@ev300-board 'killall majestic; /utils/ive-test/test-ive-video-mpi \
    /utils/ive-test/meva-school-vehicles.y4m md'
# → FRAME 210: (840,316)-(848,328) area=5  ... vehicle motion detected
```

#### Abandoned Object Detection: 9-step IVE pipeline

```
Frame → Sub(cur,ref) → Thresh → Erode → Dilate → SAD(mask,zero) → blockify
     → SAD(cur,prev) → Thresh(invert) → AND(fg,stationary) → CCL → blob regions
```

CPU only reads the CCL blob struct (~3 KB) per frame — no pixel scanning.
The `SAD(mask, zero_image)` trick reduces the full-frame binary mask (960×528)
to block-level (240×132), staying within CCL's 64-720 pixel size constraint.

```bash
ssh root@ev300-board 'killall majestic; /utils/ive-test/test-ive-video-mpi \
    /utils/ive-test/meva-abandon-package.y4m abandoned'
# → FRAME 105: ABANDONED (804,212)-(848,256) area=82 dur=30
# → ... sustained 70+ frames (package left at bus stop)
```

#### License Plate Region Detection: 6-step IVE pipeline

```
Frame → Sobel(vertical) → 16BitTo8Bit(abs) → Thresh → Dilate → Erode → CCL
                                                                         ↓
                                               CPU: filter by aspect ratio 2.0-6.0
```

Detects plate-shaped rectangular regions with dense edges. Evaluated on CCPD
dataset (100 images): P=0.065, R=0.560, F1=0.116. High recall when it hits
(median IoU 0.67) but too many false positives from non-plate edge regions.
Needs NN assistance for production use (see `docs/ive-applications.md`).

```bash
ssh root@ev300-board 'killall majestic; /utils/ive-test/test-ive-video-mpi \
    /utils/ive-test/parking.y4m lpr'
# → FRAME 1: PLATE (452,500)-(516,520) area=32 ratio=3.2
```

#### Benchmark: 960×528 on real EV300 IVE silicon

| Component | Motion detection | Abandoned detection | Plate region |
|-----------|-----------------|-------------------|--------------|
| **IVE hardware** | **2.4 ms/frame** | **6.7 ms/frame** | **9.1 ms/frame** |
| CPU (blob parse) | 0.0 ms/frame | 0.1 ms/frame | 0.2 ms/frame |
| I/O (NFS read) | 40.8 ms/frame | 9.9 ms/frame | 33.3 ms/frame |
| **IVE capacity** | **416 fps** | **149 fps** | **110 fps** |
| Total (with NFS) | 23 fps | 60 fps | 24 fps |

In a real camera, VPSS feeds frames via DMA (zero I/O overhead), so the IVE
pipeline easily exceeds the 10 fps target. NFS is the bottleneck in the test setup.

### Quantitative Evaluation (MEVA + VIRAT Ground Truth)

Evaluated on **3132 motion events** and **131 abandoned-object events** from the
[MEVA](https://mevadata.org/) (CC BY 4.0) and [VIRAT Ground 2.0](https://viratdata.org/)
datasets. All processing on **real EV300 IVE silicon** at Majestic-equivalent resolution
(960×528 for 1080p, 640×352 for 720p sources).

#### Event-level metrics

| Algorithm | Precision | Recall | F1 | Events | Dataset |
|-----------|-----------|--------|------|--------|---------|
| **Motion detection** | **0.998** | **1.000** | **0.999** | 3132 | MEVA+VIRAT |
| **Abandoned object** | **0.361** | **0.673** | **0.470** | 131 | MEVA+VIRAT |
| **Plate region** | **0.065** | **0.560** | **0.116** | 100 | CCPD |

**Motion detection** is near-perfect: all motion events detected (vehicles, people
walking, carrying objects) with only 6 false alarms across 3132 test events.

**Abandoned object detection** catches 67% of events (bags, packages, unloaded objects)
but has false positives from stationary scene elements (parked cars, furniture) that
differ from the learned reference background. Threshold sweep (diff_thr 30-60,
sad_thr 100-300, area_thr 4-16) confirmed this is an inherent limitation of
background subtraction — the algorithm cannot distinguish "newly abandoned bag" from
"car that was parked during reference learning." Production-grade precision requires
owner-object tracking or semantic classification (see `docs/ive-applications.md`).

**Plate region detection** has decent recall (56%) but very low precision (6.5%) —
edge-based detection cannot distinguish plates from bumpers, signs, and window frames.
Needs neural network assistance for production use.

#### Dataset composition

Sources: MEVA examples (121 pre-trimmed 1080p clips) + VIRAT Ground 2.0 (83 HD clips).
Activities used as ground truth:

| Eval task | Positives | Negatives | Activity types |
|-----------|-----------|-----------|---------------|
| Motion | 3126 events | 6 static clips | walking, vehicle_moving, carrying, riding, ... |
| Abandoned | 52 events | 79 clips | Abandon_Package, SetDown, Unloading, Drop |

```bash
# Reproduce evaluation
python3 scripts/eval_download_virat.py       # download VIRAT videos (~18 GB)
python3 scripts/eval_build_dataset.py        # convert to Y4M
bash scripts/eval_run_ive.sh both            # run on real EV300 board
python3 scripts/eval_metrics.py              # compute P/R/F1
```

See `docs/meva-dataset-spec.md` for dataset structure, annotation format, and
evaluation methodology.

See `docs/ive-applications.md` for a roadmap of 9 CV applications
(tamper detection, line crossing, zone intrusion, loitering, etc.)
that can be built with the existing IVE operations.

## Fastboot Protocol (Serial Boot ROM Emulation)

When QEMU is started **without** `-kernel`, the machine emulates the HiSilicon
boot ROM serial download protocol. The [defib](https://github.com/OpenIPC/defib)
tool can then load firmware over UART — the same way real hardware is recovered.

```bash
# Terminal 1: start QEMU in fastboot mode (no -kernel)
qemu-system-arm -M hi3516ev300 -m 64M -nographic \
    -chardev socket,id=ser0,path=/tmp/qemu-hisi.sock,server=on,wait=off \
    -serial chardev:ser0

# Terminal 2: load firmware via defib
defib burn -c hi3516ev300 -p socket:///tmp/qemu-hisi.sock
```

Defib auto-downloads OpenIPC U-Boot for the chip. To use a local file:

```bash
defib burn -c hi3516ev300 -p socket:///tmp/qemu-hisi.sock -f u-boot.bin
```

The protocol implements three sequential transfers (DDR init → SPL → U-Boot)
with CRC-16/CCITT validation on every frame. After the final transfer, QEMU
hands the serial port to a PL011 UART and starts the CPU at the U-Boot entry
point — U-Boot output appears on the same connection.

Supported chips: all Standard protocol SoCs (Hi3516CV300, Hi3516EV200/EV300,
Hi3518EV300, GK7205V200/V300, and others). V500 and CV6xx protocols are not
yet implemented.

### Automated test

```bash
# Protocol-level test (no defib needed)
qemu-system-arm -M hi3516ev300 -m 64M -display none -monitor none \
    -chardev socket,id=ser0,path=/tmp/hisi-fb,server=on,wait=on \
    -serial chardev:ser0 -d unimp &
python3 qemu-boot/test-fastboot-protocol.py /tmp/hisi-fb

# End-to-end test with defib
bash qemu-boot/test-fastboot.sh
```

## References

- OpenIPC firmware: https://github.com/openipc/firmware
- ipctool: https://github.com/openipc/ipctool
- SDK device trees:
  - CV100: `Hi3518_SDK_V1.0.B.0/.../mach-hi3518/`
  - CV200: `Hi3518E_SDK_V1.0.4.0/.../hi3518ev20x.dtsi`
  - AV100: `Hi3516A_SDK_V1.0.8.0/.../hi3516a.dtsi`
  - CV300: `Hi3516CV300_SDK_V1.0.4.0/.../hi3516cv300.dtsi`
  - CV500: `Hi3516CV500_SDK_V2.0.2.1/.../hi3516cv500.dtsi`
  - 3519V101: `Hi3519V101_SDK_V1.0.5.0/...patch (hi3519v101.dtsi)`
  - EV300: `Hi3516EV200_SDK_V1.0.1.2/.../hi3516ev300.dtsi`
  - CV610: `Hi3516CV610R001C01SPC020/...tgz (hi3516cv610.dtsi)`
