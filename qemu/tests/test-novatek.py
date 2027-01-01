#!/usr/bin/env python3
"""Register-level checks of the Novatek NT9856x models, no guest needed.

QEMU runs the nt98562 (and nt98566) machine under qtest and this script
plays the vendor drivers (docs/novatek.md):

  - nvt-top: the chip ID nvt_get_chip_id() and U-Boot read, pinmux
    storage;
  - nvt-cg: the PLL8 ratio and CPU clock select the clock driver turns
    into periph_clk, which must be the 100 MHz QEMU's A9 timers tick at,
    and stays there when U-Boot writes 960 MHz;
    PLL lock status following PLL_EN;
  - nvt-wdt: a CTRL write without the key is lost; an interrupt-mode
    expiry raises SPI 57 and the status write-back acknowledges it; a
    reset-mode expiry and the kernel's manual reset both reset the machine;
  - nvt-gpio: SET / CLR / DIR / DATA, input pads, a rising-edge interrupt
    on C_GPIO 3 and a level-low one on D_GPIO 0 through SPI 24; the "out"
    lines follow the pad drivers through direction changes and a reset;
  - nvt-wdt on nt98332: NA51103's count at 12 MHz / 2048;
  - nvt-cg on nt98332: NA51103's PLL0 at 0x4420 takes writes;
  - nvt-gpio with NA51103's layout on nt98332: DIR / SET / CLR at 0x30 /
    0x60 / 0x90, both CPUs' status words, interrupts 0 and 94 of its
    table;
  - nvt-dai (NA51103): RX multi-channel buffers filled with the
    tone-hz tone per TDM slot, its phase running on across buffers;
    a TX ch 0 buffer reaching audio-out's <prefix>-dai0.raw once per
    completion, nothing from the other DAIs; the TX loopback record
    (TXLB) getting back what TX ch 0 played (mono and stereo FMTCFG2),
    its load / done / stop bits and SPI 15; TX2 completing, heard only
    through the TX mixer (TX1 + TX2, saturating); its migration stream
    still version 1, the tone's phase and the loopback in subsections
    only while they run;
  - nvt-rtc: a kept-alive RTC (key, oscillator) reading the host's year;
    a CSET commits the time and raises SPI 56; the daily alarm and the
    driver's wake alarm (PWRALM, committed by CSET) go off; powering off with the
    power-on alarm armed is the vendor reboot, and resets the machine;
  - nvt-flash, the way nvt_flash_spi_cmd.c drives it: the JEDEC ID by
    PIO, a manual-CS read (CMD_ADDR then READ_N), a DMA read into RAM, a
    block erase with its RDSR poll and a PIO page program, both written
    back to the image file, a PIO write of 6 bytes completing only once
    FIFO_EN is cleared (pio-tail-hold, the NA51103's), and the completion
    interrupt on SPI 29;
  - nvt-flash in SPI NAND mode, the way spinand.c drives a W25N01GV, on
    a 128 MiB image of data alone and on one with each page's OOB: the
    ID after its address byte, GET / SET_FEATURE, DATA_RD3 page reads (by
    DMA, the OOB into the spare SRAM, and the OOB alone), a block erase
    and an SPI_PROG_CMD page program polled through GET_FEATURE C0, the
    image file afterwards; a malformed image size is refused;
  - nvt-sdio with an SD card, the way na51055_mmc.c and U-Boot drive it:
    card init (CMD0/8/55/41/2/3/7, R2 in RSP3..0 as the drivers read
    it), single- and multi-block reads by descriptor-table DMA (Linux)
    and by plain DMA with 0x1FC set (U-Boot), a DMA write, PIO reads and
    writes through the data port with FIFO_STS full / count / empty and
    DATA_END after the last word, the 8-byte SCR by PIO, the status
    interrupt on SPI 30; the CG reset pulse (0x84 bit 2) returning the
    host to descriptor mode; card detect on C_GPIO 9; an empty slot
    timing out; SDIO3 with an eMMC: CMD1 / 2 / 3 / 7, the 512-byte
    EXT_CSD by descriptor DMA, and its CG reset bit (0x84 bit 14);
  - nvt-usb, the FOTG200 host as ehci-na51089.c sees it: EHCI
    capabilities (CAPLENGTH 0x10, one port) at 0xF0600000 and at the
    0xFF600000 alias the driver uses on NA51089, PORTSC at 0x30 showing a
    usb-storage stick, the OTG register's [23:22] speed (high), the glue
    registers and PHY as storage, a port reset enabling the port; with no
    device, no connect and speed 0;
  - nvt-i2c, the way i2c-nvt.c drives it, against an SC401AI on I2C 0
    (sensor=sc401ai): the chip ID ipcinfo reads (a register-address write,
    then a repeated-START read), a write and a read that each span two
    four-byte chunks, the DT / DR / BERR status and SPI 41, a NACK from an
    empty address followed by the driver's lone STOP, an i2cdetect-style
    quick write, and the empty second and third controllers;
  - the OmniVision sensor on I2C 0: an OS05A10 (sensor=os05a10) reading
    its ID 53 05 41 at 0x300A and its second ID 1c 05 0a 01 at 0x6000,
    the one nvt_sen_os05a10.ko probes, and an OS04A10 reading 53 04 41
    and zeros at 0x6000;
  - ms32006 (ptz=ms32006), the pan / tilt stepper driver of the Reolink
    E340 on I2C 2, with the order of writes its stock firmware uses: no
    answer without the option; reads that do not auto-increment and the
    two-byte status reads at 0x8B / 0x8D that do; the start-up sequence
    and the idle row; a pan and a tilt run timed by the step period and
    the reference clock, the run bit and the running flag clearing
    themselves, the 12-bit step counter, both directions (tilt wired the
    other way round), a run queued behind the one going, the stop bits,
    steps lost at an end stop, the travel set by -global; SP2_CLK as that
    reference: its rate from the divider, and a dormant chip with the gate closed, the pad not routed or the pad a
    GPIO, then recovery; the IR-cut coil pulse, both coil bits and a coil
    left on (guest errors); the head keeping its place across a machine
    reset; a run continuing across a migration;
  - an41908 (lens=an41908), the zoom / focus lens driver on SPI 1:
    nothing on the bus without the option; the stock start-up writes
    reading back; a focus and a zoom burst started by VD_FZ on DSI_GPIO 3
    and timed by INTCT and the start-point waits; an end stop;
  - board=reolink-ipc-566sd664m5mp: the reset key on DSI_GPIO 1 released and
    the pan / tilt and lens chips attached, none of it without the option;
  - nvt-spi, the way spi-na51055.c drives it: the SPI_EN and SPICS_VALUE
    read-backs nvt_spi_setup() loops on, the "cs" line, the mode strobes
    not sticking, a
    polled byte on an empty bus with TDR_EMPTY / RDR_FULL, four packets
    in one TDR write fetching the JEDEC ID of a w25q80 put on one bus,
    SPICS_VALUE deselecting the flash and ending its command,
    two-byte packets reaching it as two bytes each in both bit orders,
    RDR_FULL through INTEN on interrupts 35 / 36 / 37, and the interrupt
    and "cs" lines driven again after a migration;
  - nvt-pwm, the way pwm-na51055.c drives it: PERIOD and its extension,
    ENABLE starting a channel (and its "out" line, high with a nonzero
    duty), DISABLE stopping it with INT_STS and SPI 26, a cycle-count run
    ending on its own after cycles x base period at 30 MHz, a divider load
    flagging CLKDIV_LOAD_STS;
  - nvt-timer, the way timer_cfg() and U-Boot drive it: timer 0
    running free at 1 MHz out of reset, a one-shot timer counting to its
    target, flagging STS and SPI 0 and stopping, a free-running one on
    divider 1 wrapping and going on, a divider change mid-period (and
    repeated ones at 600 kHz keeping every tick), 3 MHz periods without
    drift, a switch to one shot mid-period, RELOAD,
    a disabled timer holding its count, STS without INT raising nothing,
    and a machine reset restoring timer 0;
  - nvt-crypto, the way na51089_crypto.c and U-Boot drive it: a PIO
    AES block (FIPS-197), and by descriptor DMA AES-CBC and CTR
    (SP 800-38A; CV written back, a partial last block, a block split
    across two descriptor entries), GCM (the McGrew
    and Viega cases; the tag from S0 and GHASH), DES and 3DES, the OTP
    key manager's (blank, zero) key and "get S0", with SPI 38;
  - nvt-hash: SHA-1 / SHA-256 padded by the engine, a message in two
    chunks chained through the IV registers, HMAC-SHA-1 / -256 (RFC 2202,
    4231), an unreadable chunk leaving no digest, SPI 28;
  - nvt-rsa: 256, 512 and 2048-bit modular exponentiation through the
    SRAM ports, against Python's pow(), SPI 20; a CRC32 key check never
    reporting done;
  - nvt-media, the HDAL engines' handshakes: SIE frames in three steps
    (VD, break points, ends) with single-mode outputs completing; an IME
    linked list of two jobs, its updates applied with their byte enables,
    frame / job / list end and SPI 6; the graphics engine's list end (no
    DMA idle), single job and reset; ISE's list; H.26x flags, reset and a
    picture (BS_LEN, a filler NAL); a JPEG of four grey MCUs;
  - nvt-media's registers by byte and half-word, as kdrv_ipp's "by cpu"
    setup stores them; direct mode, the way ctl_ipp's direct flow runs
    it: the engines started, frame start and end from the SIE's frames,
    the single-output enables taken at the start, IME's DRAM-end status,
    path 2 holding the sensor's frame, a frame without a buffer, stop;
    a list-driven chain left started beside a running SIE untouched; an
    engine put in direct mode during a frame waiting for the next;
  - nvt-media, what kdrv_ipp waits for with no timeout: IFE's reset, IPE's
    gamma load; a frame from DRAM started by register (starts, ends after
    1 ms, the picture a list job writes, a load carrying START, a stop, the
    other modes, compressed RAW), and none started over linked lists; an
    IME path with short line offsets in the nvt-sce.h stand-in, and the
    encoder reading it back; IFE2 on NA51055;
  - nvt-ide: DMA idle with the engine off; load pending to the frame, then
    frame end and SPI 48, write 1 to clear; a screendump of an NV12 video
    layer and an ARGB4444 OSD box blended over it; the blink counts'
    cnt_set pending to the frame, or clearing at once with the engine off;
  - nvt-dsi: escape and ULPS triggers clearing themselves with their
    done bits, manual TX dropping with TX done, automatic mode's frame
    ends until TX goes off, write 1 to clear, SPI 50;
  - the AI engines: idle bits; NUE fully connected (dot products, shifts,
    offset, s32) with frame end and SPI 14; NUE2 NV12 to RGB, scaled,
    less a DC mean; a CNN list of two jobs fired by bit-60 updates, with
    a bit-59 update adding the list base;
  - nvt-audio: the EAC strobes; capture DMA latching its buffer and the
    queued next, the test tone in it (1 kHz left, 1.5 kHz right), the
    current-address register, stop on the channel enable, the ADC enable
    muting it, the global enable gating it, the rate from the CG, also
    when it changes mid-stream; playback DMA stopping on its channel
    enable, and playing to a wav audiodev;
  - nvt-otp: power-up and ready, a read starting, finishing and reading a
    blank word, the done bit cleared by writing it back;
  - nvt-rng, the way nvt-rng.c drives it: the control word out of reset
    and after the driver's init, a fresh non-zero word on every data
    read, the empty registers, TDES_DONE in about one control read in
    ten and not stored by a write, the words repeated under one -seed;
  - the flash boot ROM: a synthetic NVT image (device tree at 0x10000,
    BCL1/LZ-packed "U-Boot") leaves U-Boot unpacked at
    /nvt_memory_cfg/uboot, the device tree and the "LD_NVT" SHMINFO where
    the tree says, and a branch at 0; an image with no tree is refused;
    a NAND image (device tree in block 2, a plain U-Boot) boots the same
    way, its SHMINFO naming SPI NAND;
  - nvt-eqos: the embedded PHY over MDIO, the HW feature bits the driver
    keys on (MDIO present, one queue), the software reset, the Rx DMA
    state yinit() polls for, a frame sent through a Tx descriptor (seen in
    a filter-dump pcap) with its write-back and interrupt, and the
    Novatek ETH_ISR summary the ISR checks first; a frame split across two
    tail writes, an over-long one dropped with ES / JT; frames injected
    through a socket netdev: unicast filtering, a frame spanning 64-byte
    buffers, Rx stopping at its tail pointer until it moves;
  - the 16550 UART at its reg-shift-2 offsets, and input that arrived
    before the guest set the UART up still flowing after it resets the
    receive FIFO (qemu/patches/0003, the vendor U-Boot's autoboot stop);
  - the generated device tree: compatible, the clock nodes in the order
    of_clk_init() needs, the pinmux children in the driver's order; the
    flash node spinand.c binds when the image is a NAND;
  - sd-cd-gpio= (the pin with and without a card, the tree's cd_gpio) and
    gpio-high=, pins out of range refused; NT98525 / NT98528's second DRAM;
  - outside qtest: machine state migrates to a file and back.

    python3 qemu/tests/test-novatek.py [--qemu PATH]
"""
import argparse
import gzip
import hashlib
import lzma
import json
import os
import random
import re
import shutil
import socket
import math
import struct
import subprocess
import sys
import tempfile
import time

TOP = 0xF0010000
CG = 0xF0020000
WDT = 0xF0050000
RTC = 0xF0060000
GPIO = 0xF0070000
UART0 = 0xF0290000
FLASH = 0xF0400000
ETH = 0xF02B0000
GICD = 0xFFD01000

SPI_GPIO = 24
SPI_FLASH = 29
SPI_ETH = 34
SPI_RTC = 56
SPI_WDT = 57

WDT_KEY = 0x5A96 << 16


class QTest:
    def __init__(self, qemu, machine, extra=()):
        self.dir = tempfile.mkdtemp()
        path = os.path.join(self.dir, 'qtest.sock')
        srv = socket.socket(socket.AF_UNIX)
        srv.bind(path)
        srv.listen(1)
        self.proc = subprocess.Popen(
            [qemu, '-M', machine, '-machine', 'accel=qtest',
             '-display', 'none', '-nodefaults', '-qtest', 'unix:' + path] +
            list(extra),
            stdout=subprocess.DEVNULL,
            stderr=open(os.path.join(self.dir, 'qemu.err'), 'w'))
        srv.settimeout(20)
        self.sock, _ = srv.accept()
        self.f = self.sock.makefile('rw', buffering=1)
        self.irqs = {}

    def cmd(self, line):
        self.f.write(line + '\n')
        self.f.flush()
        while True:
            r = self.f.readline().strip()
            if r.startswith('IRQ '):
                _, how, n = r.split()
                self.irqs[int(n)] = how == 'raise'
            elif r.startswith(('OK', 'FAIL', 'ERR')):
                return r

    def writel(self, a, v):
        self.cmd('writel 0x%x 0x%x' % (a, v))

    def readl(self, a):
        return int(self.cmd('readl 0x%x' % a).split()[1], 16)

    def read(self, a, n):
        return bytes.fromhex(self.cmd('read 0x%x %d' % (a, n)).split()[1][2:])

    def write(self, a, data):
        self.cmd('write 0x%x %d 0x%s' % (a, len(data), data.hex()))

    def step(self, ns):
        self.cmd('clock_step %d' % ns)

    def pin(self, n, level):
        self.cmd('set_irq_in /machine/nvt-gpio in %d %d' % (n, level))

    def close(self, graceful=False):
        if graceful:                    # let QEMU clean up (audio files)
            self.proc.terminate()
            try:
                self.proc.wait(10)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        else:
            self.proc.kill()
        self.proc.wait()
        self.sock.close()
        shutil.rmtree(self.dir, ignore_errors=True)


failures = 0


def check(what, got, want):
    global failures
    ok = got == want
    failures += not ok
    if isinstance(got, bytes):
        shown = got[:8].hex() + ('...' if len(got) > 8 else '')
    else:
        shown = got if isinstance(got, (bool, str, tuple, list)) else hex(got)
    print('  %s: %s (%s)' % ('PASS' if ok else 'FAIL', what, shown))


def crcb(cbcr):
    """
    4:2:0 chroma pairs given Cb first as NA51068 and NA51103 hold them: Cr
    first.  HDAL's YUV420 is NV21 on those chips (NT9832x SDK
    vendor_common.h: VENDOR_COMMON_PXLFMT_YUV420_TYPE is
    VENDOR_YUV420SP_TYPE_NV21); the machines set the capture's, VPE's,
    OSG's, DEI's, decoder's, LCD's and JPEG (jpg68) models' yuv420-nv21.
    """
    b = bytearray(cbcr)
    b[0::2], b[1::2] = cbcr[1::2], cbcr[0::2]
    return bytes(b)


def gic_enable(qt, spi):
    n = 32 + spi
    qt.writel(GICD + 0x100 + (n // 32) * 4, 1 << (n % 32))


def gic_pending(qt, spi):
    n = 32 + spi
    return bool(qt.readl(GICD + 0x200 + (n // 32) * 4) & (1 << (n % 32)))


def test_top_cg(qt):
    print('nvt-top, nvt-cg')
    check('chip ID 0x7021 in TOP_VERSION[31:16]', qt.readl(TOP + 0xF0) >> 16,
          0x7021)
    qt.writel(TOP + 0xF0, 0)
    check('TOP_VERSION is read-only', qt.readl(TOP + 0xF0) >> 16, 0x7021)
    qt.writel(TOP + 0x04, 0x12345678)
    check('pinmux word keeps its value', qt.readl(TOP + 0x04), 0x12345678)

    check('CPU clock from PLL8', qt.readl(CG + 0x10) & 3, 1)
    ratio = (qt.readl(CG + 0x4420) & 0xFF) | \
        ((qt.readl(CG + 0x4424) & 0xFF) << 8) | \
        ((qt.readl(CG + 0x4428) & 0xFF) << 16)
    periph = 12000000 * ratio // 131072 // 8
    check('periph_clk = PLL8 / 8 within 1 kHz of 100 MHz',
          abs(periph - 100000000) < 1000, True)
    qt.writel(CG + 0x4428, 0xA0)
    check('a write of 960 MHz to PLL8 is dropped',
          qt.readl(CG + 0x4428) & 0xFF, ratio >> 16)
    qt.writel(CG + 0x00, 0x00000100)
    check('PLL_STAT follows PLL_EN', qt.readl(CG + 0x04), 0x00000100)


def test_wdt(qt):
    print('nvt-wdt')
    gic_enable(qt, SPI_WDT)
    qt.writel(WDT + 0x00, 0x00000001)
    check('CTRL without the key is ignored', qt.readl(WDT + 0x00), 0)
    # MSB 0: 0xFFF ticks of 12 MHz / 1024, 0.35 s.  Interrupt mode.
    qt.writel(WDT + 0x00, WDT_KEY | 0x01)
    check('STS reports enabled', bool(qt.readl(WDT + 0x04) & (1 << 30)),
          True)
    qt.step(200 * 1000 * 1000)
    check('counting up', 0 < (qt.readl(WDT + 0x04) & 0xFFFFF) < 0xFFF, True)
    qt.writel(WDT + 0x08, 1)
    check('TRIG restarts the count', (qt.readl(WDT + 0x04) & 0xFFFFF) < 2,
          True)
    qt.step(400 * 1000 * 1000)
    check('expired', bool(qt.readl(WDT + 0x04) & (1 << 31)), True)
    check('SPI 57 pending', gic_pending(qt, SPI_WDT), True)
    qt.writel(WDT + 0x04, qt.readl(WDT + 0x04))
    check('status write-back acknowledges', gic_pending(qt, SPI_WDT), False)
    qt.writel(WDT + 0x00, WDT_KEY)

    # A reset puts CG back to its reset value: use that as the witness.
    qt.writel(CG + 0x10, 0)
    qt.writel(WDT + 0x84, 0xCAFE)
    qt.writel(WDT + 0x00, WDT_KEY | 0x03)
    qt.step(400 * 1000 * 1000)
    check('reset-mode expiry resets the machine', qt.readl(CG + 0x10) & 3, 1)
    check('watchdog off after the reset', qt.readl(WDT + 0x00), 0)
    check('UDATA survives it', qt.readl(WDT + 0x84), 0xCAFE)

    # plat-na51089/reset.c: nvt_trigger_wdt_external()
    qt.writel(CG + 0x10, 0)
    qt.writel(WDT + 0x00, 0x5A960112)
    qt.writel(WDT + 0x00, 0x5A960113)
    qt.writel(WDT + 0x0C, 1)
    qt.step(1000)
    check('manual reset resets the machine', qt.readl(CG + 0x10) & 3, 1)


def test_na51103_wdt(qemu_aarch64):
    """NA51103's watchdog counts at 12 MHz / 2048 (plat-na51103 wdt_reg.h)."""
    print('nvt-wdt (NA51103, 12 MHz / 2048)')
    wdt = 0x2F0060000
    qt = QTest(qemu_aarch64, 'nt98332')
    try:
        # MSB 1: 0x1FFF ticks, 1.40 s at 5859 Hz (0.70 s at 12 MHz / 1024)
        qt.writel(wdt + 0x00, WDT_KEY | (1 << 8) | 0x01)
        qt.step(1000 * 1000 * 1000)
        check('not expired after 1.0 s', bool(qt.readl(wdt + 0x04) & (1 << 31)),
              False)
        check('count at 1.0 s', abs((qt.readl(wdt + 0x04) & 0xFFFFF) - 5859) < 64,
              True)
        qt.step(500 * 1000 * 1000)
        check('expired after 1.5 s', bool(qt.readl(wdt + 0x04) & (1 << 31)),
              True)
    finally:
        qt.close()


def test_na51103_cg(qemu_aarch64):
    print('nvt-cg (NA51103)')
    qt = QTest(qemu_aarch64, 'nt98332')
    try:
        qt.writel(0x2F0024428, 0xA0)
        check('a write to PLL0 holds', qt.readl(0x2F0024428) & 0xFF, 0xA0)
    finally:
        qt.close()


def test_gpio(qt):
    print('nvt-gpio')
    gic_enable(qt, SPI_GPIO)
    qt.cmd('irq_intercept_out /machine/nvt-gpio out')
    # P_GPIO 5 (bank 1) as an output
    qt.writel(GPIO + 0x24, 1 << 5)
    qt.writel(GPIO + 0x44, 1 << 5)
    check('SET drives the pad high', qt.readl(GPIO + 0x04) & (1 << 5),
          1 << 5)
    qt.writel(GPIO + 0x64, 1 << 5)
    check('CLR drives it low', qt.readl(GPIO + 0x04) & (1 << 5), 0)
    check('DIR reads back', qt.readl(GPIO + 0x24), 1 << 5)
    qt.pin(0x20 + 6, 1)
    check('an input pad reads its level', qt.readl(GPIO + 0x04) & (1 << 6),
          1 << 6)
    qt.pin(0x20 + 5, 1)
    check('an output pad ignores its input', qt.readl(GPIO + 0x04) &
          (1 << 5), 0)
    # out line 37 = P_GPIO 5: high output, to input, latch cleared, output
    qt.writel(GPIO + 0x44, 1 << 5)
    check('out line follows a high output', qt.irqs.get(0x25), True)
    qt.pin(0x20 + 5, 0)
    qt.writel(GPIO + 0x24, 0)
    check('released as an input', qt.irqs.get(0x25), False)
    qt.writel(GPIO + 0x64, 1 << 5)
    qt.writel(GPIO + 0x24, 1 << 5)
    check('a low output again stays low', qt.irqs.get(0x25), False)
    check('DATA agrees', qt.readl(GPIO + 0x04) & (1 << 5), 0)
    qt.writel(GPIO + 0x44, 1 << 5)

    # Interrupt 0 is C_GPIO 3: rising edge
    qt.writel(GPIO + 0xA0, 0)
    qt.writel(GPIO + 0xA4, 0)
    qt.writel(GPIO + 0xA8, 0)
    qt.writel(GPIO + 0x90, 1)
    qt.pin(3, 1)
    check('rising edge on C_GPIO 3 latches STS bit 0',
          qt.readl(GPIO + 0x80) & 1, 1)
    check('SPI 24 pending', gic_pending(qt, SPI_GPIO), True)
    qt.writel(GPIO + 0x80, 1)
    check('write-1-to-clear', qt.readl(GPIO + 0x80) & 1, 0)
    check('SPI 24 released', gic_pending(qt, SPI_GPIO), False)
    qt.pin(3, 0)
    check('the falling edge does not fire', qt.readl(GPIO + 0x80) & 1, 0)
    qt.writel(GPIO + 0x90, 0)

    # Interrupt 32 is D_GPIO 0 (DGPIO bit 0): level low, stays pending
    # while the pad is low
    qt.writel(GPIO + 0xE0, 1)
    qt.writel(GPIO + 0xE4, 1)
    qt.writel(GPIO + 0xD0, 1)
    check('level-low D_GPIO 0 latches DGPIO STS bit 0',
          qt.readl(GPIO + 0xC0) & 1, 1)
    qt.writel(GPIO + 0xC0, 1)
    check('and re-latches while the level holds', qt.readl(GPIO + 0xC0) & 1,
          1)
    qt.pin(0x80, 1)
    qt.writel(GPIO + 0xC0, 1)
    check('cleared once the pad goes high', qt.readl(GPIO + 0xC0) & 1, 0)
    check('SPI 24 idle', gic_pending(qt, SPI_GPIO), False)

    # A reset makes every pin an input again (manual watchdog reset)
    check('P_GPIO 5 still driven high', qt.irqs.get(0x25), True)
    qt.writel(WDT + 0x00, WDT_KEY | 0x01)
    qt.writel(WDT + 0x0C, 1)
    qt.step(1000)
    check('reset releases it', qt.irqs.get(0x25), False)


def rtc_tod(qt):
    t = qt.readl(RTC + 0x00)
    return (t & 0x3F) + ((t >> 6) & 0x3F) * 60 + ((t >> 12) & 0x1F) * 3600


def rtc_year(qt):
    days = qt.readl(RTC + 0x04) & 0xFFFF
    return 1900 + int(days / 365.2425)


def test_rtc(qt):
    print('nvt-rtc')
    check('key 0xA: no power loss', (qt.readl(RTC + 0x04) >> 16) & 0xF, 0xA)
    check('oscillator setting 0x9', qt.readl(RTC + 0x24) & 0xFF, 0x9)
    check('host year', rtc_year(qt), time.gmtime().tm_year)
    gic_enable(qt, SPI_RTC)
    # rtc-na51055.c set_time: select, shadow writes, CSET with interrupt
    qt.writel(RTC + 0x10, (1 << 3) | (1 << 4))
    qt.writel(RTC + 0x00, 5 | (4 << 6) | (3 << 12))
    qt.writel(RTC + 0x04, (0xA << 16) | 36524)      # 2000-01-01
    qt.writel(RTC + 0x10, qt.readl(RTC + 0x10) | (1 << 2) | (1 << 8))
    check('CSET done', bool(qt.readl(RTC + 0x0C) & (1 << 8)), True)
    check('CSET bit self-clears', qt.readl(RTC + 0x10) & (1 << 2), 0)
    check('SPI 56 pending', gic_pending(qt, SPI_RTC), True)
    qt.writel(RTC + 0x0C, 1 << 8)
    check('acknowledged', gic_pending(qt, SPI_RTC), False)
    check('time committed', qt.readl(RTC + 0x00) & 0x1FFC0,
          (4 << 6) | (3 << 12))
    check('day committed', qt.readl(RTC + 0x04) & 0xFFFF, 36524)
    # The daily alarm, 3 s ahead, with the alarm interrupt on
    tod = rtc_tod(qt) + 3
    qt.writel(RTC + 0x08, (tod % 60) | ((tod // 60 % 60) << 6) |
              ((tod // 3600 % 24) << 12))
    qt.writel(RTC + 0x10, 1)
    qt.step(1500 * 1000 * 1000)
    check('daily alarm not yet', qt.readl(RTC + 0x0C) & 1, 0)
    qt.step(3000 * 1000 * 1000)
    check('daily alarm goes off', qt.readl(RTC + 0x0C) & 1, 1)
    check('SPI 56 pending for it', gic_pending(qt, SPI_RTC), True)
    qt.writel(RTC + 0x0C, 1)
    check('acknowledged', gic_pending(qt, SPI_RTC), False)
    qt.writel(RTC + 0x08, 0x1FFFF)

    # rtc-na51055.c set_alarm: the wake alarm in PWRALM, through a CSET
    day = qt.readl(RTC + 0x04) & 0xFFFF
    tod = rtc_tod(qt) + 3
    qt.writel(RTC + 0x10, (1 << 6) | (1 << 7) | 1)
    qt.writel(RTC + 0x20, (tod % 60) | ((tod // 60 % 60) << 6) |
              ((tod // 3600 % 24) << 12) | ((day & 0x1F) << 20))
    check('PWRALM is shadowed until the CSET', qt.readl(RTC + 0x20), 0)
    qt.writel(RTC + 0x10, qt.readl(RTC + 0x10) | (1 << 2))
    qt.writel(RTC + 0x0C, 1 << 8)
    qt.step(4500 * 1000 * 1000)
    check('wake alarm goes off', qt.readl(RTC + 0x0C) & 1, 1)
    qt.writel(RTC + 0x0C, 1)

    # plat-na51089/reset.c reboot: arm the power-on alarm, power off
    qt.writel(CG + 0x10, 0)
    qt.writel(RTC + 0x18, 1 << 3)
    check('alarm armed', qt.readl(RTC + 0x1C) & 1, 1)
    check('enable bit self-clears', qt.readl(RTC + 0x18) & (1 << 3), 0)
    qt.writel(RTC + 0x18, 1 << 1)
    qt.step(1000)
    check('power off with the alarm armed resets', qt.readl(CG + 0x10) & 3, 1)
    check('the RTC keeps its day across it',
          qt.readl(RTC + 0x04) & 0xFFFF, 36524)


def test_rtc_no_crystal(qemu, qemu_aarch64):
    """rtc-crystal=off, as on the XM IVG-N8S (OpenIPC/firmware#2865): the
    RTC domain is unclocked, so the time stands still and a software reset
    or a CSET, once started, never completes."""
    print('nvt-rtc with no crystal (rtc-crystal=off)')
    qt = QTest(qemu, 'nt98566,rtc-crystal=off')
    try:
        check('no battery: key 0', (qt.readl(RTC + 0x04) >> 16) & 0xF, 0)
        check('oscillator setting 0, which the driver resets for',
              qt.readl(RTC + 0x24) & 0xFF, 0)
        t = qt.readl(RTC + 0x00)
        qt.step(2000 * 1000 * 1000)
        check('the time does not move', qt.readl(RTC + 0x00), t)
        gic_enable(qt, SPI_RTC)
        # nvt_rtc_reset(): SRST, then wait for CTRL.SRST to clear
        qt.writel(RTC + 0x10, 1 << 1)
        qt.step(1500 * 1000 * 1000)
        check('SRST never clears: the probe times out',
              qt.readl(RTC + 0x10) & (1 << 1), 1 << 1)
        check('and STATUS stays SRST-busy, where rtc_trigger_cset spins',
              qt.readl(RTC + 0x0C) & (1 << 1), 1 << 1)
        # nvt_rtc_set_time(): select, shadow writes, CSET with interrupt
        qt.writel(RTC + 0x10, (1 << 3) | (1 << 4))
        qt.writel(RTC + 0x00, 5 | (4 << 6) | (3 << 12))
        qt.writel(RTC + 0x10, qt.readl(RTC + 0x10) | (1 << 2) | (1 << 8))
        qt.step(1500 * 1000 * 1000)
        check('CSET stays set', qt.readl(RTC + 0x10) & (1 << 2), 1 << 2)
        check('no CSET done', qt.readl(RTC + 0x0C) & (1 << 8), 0)
        check('and no interrupt', gic_pending(qt, SPI_RTC), False)
        check('nothing committed', qt.readl(RTC + 0x00), t)
        # A daily alarm a few seconds on never comes: the time stands still
        qt.writel(RTC + 0x0C, 0xFFFFFFFF)
        qt.writel(RTC + 0x08, 3)                    # 00:00:03
        qt.writel(RTC + 0x10, qt.readl(RTC + 0x10) | 1)
        qt.step(5000 * 1000 * 1000)
        check('an alarm never goes off', qt.readl(RTC + 0x0C) & 1, 0)
        check('and raises nothing', gic_pending(qt, SPI_RTC), False)
        # plat-na51089/reset.c reboot: arm the power-on alarm, power off
        resets = qt.readl(CG + 0x10) & 3
        qt.writel(RTC + 0x18, 1 << 3)
        qt.writel(RTC + 0x18, 1 << 1)
        try:
            qt.proc.wait(10)
            off = True
        except subprocess.TimeoutExpired:
            off = False
        check('power off with the alarm armed stays off: it cannot wake',
              (off, qt.proc.returncode), (True, 0))
    finally:
        qt.close()
    for machine, rtc, qemu_bin in (('nt98533', RTC, qemu),
                                   ('nt98332', 0x2F0620000, qemu_aarch64)):
        if not os.path.exists(qemu_bin):
            continue
        qt = QTest(qemu_bin, machine + ',rtc-crystal=off')
        try:
            check('%s: rtc-crystal=off reaches its RTC' % machine,
                  qt.readl(rtc + 0x24) & 0xFF, 0)
        finally:
            qt.close()


def test_uart(qt):
    print('UART (16550, reg-shift 2)')
    check('LSR: transmitter empty', qt.readl(UART0 + 0x14) & 0x60, 0x60)
    qt.writel(UART0 + 0x0C, 0x83)
    qt.writel(UART0 + 0x00, 13)
    qt.writel(UART0 + 0x0C, 0x03)
    check('LCR reads back', qt.readl(UART0 + 0x0C), 0x03)


# ---- nvt-flash ---------------------------------------------------------

OP_READ_ID, OP_CMD, OP_CMD_ADDR, OP_BLK_ERSE = 0x06, 0x07, 0x0C, 0x05
OP_READ_N, OP_WRITE_N = 0x18, 0x19


def flash_op(qt, op, cmd, row=0, length=0, dma=False, write=False):
    qt.writel(FLASH + 0x48, 1 << 12)            # clear COMP
    qt.writel(FLASH + 0x34, cmd)
    qt.writel(FLASH + 0x3C, row)
    qt.writel(FLASH + 0x104, length)
    qt.writel(FLASH + 0x10C, 1 | (2 if dma else 0) | (4 if write else 0))
    qt.writel(FLASH + 0x20, op | (1 << 12))


def flash_done(qt):
    return bool(qt.readl(FLASH + 0x48) & (1 << 12))


def test_flash(qt, path):
    print('nvt-flash')
    img = open(path, 'rb').read()
    gic_enable(qt, SPI_FLASH)
    qt.writel(FLASH + 0x44, 1 << 12)            # completion interrupt
    qt.writel(FLASH + 0x00, 2 << 2)             # 3 row-address bytes

    flash_op(qt, OP_READ_ID, 0x9F, length=4)
    check('READ_ID completes', flash_done(qt), True)
    check('SPI 29 pending', gic_pending(qt, SPI_FLASH), True)
    check('JEDEC ID through the FIFO (W25Q64 for 8 MiB)',
          qt.readl(FLASH + 0x100) & 0xFFFFFF, 0x1740EF)
    qt.writel(FLASH + 0x48, 1 << 12)
    check('status write-back acknowledges', gic_pending(qt, SPI_FLASH),
          False)

    # spiflash_read_data: CS manual and low across CMD_ADDR + READ_N
    qt.writel(FLASH + 0x14, (1 << 1) | (1 << 4))
    qt.writel(FLASH + 0x14, 1 << 1)
    flash_op(qt, OP_CMD_ADDR, 0x03, row=0x1234)
    flash_op(qt, OP_READ_N, 0x03, length=16)
    words = b''.join(qt.readl(FLASH + 0x100).to_bytes(4, 'little')
                     for _ in range(4))
    qt.writel(FLASH + 0x14, (1 << 1) | (1 << 4))
    qt.writel(FLASH + 0x14, 0)
    check('PIO read under manual CS', words, img[0x1234:0x1244])

    qt.writel(FLASH + 0x14, (1 << 1) | (1 << 4))
    qt.writel(FLASH + 0x14, 1 << 1)
    flash_op(qt, OP_CMD_ADDR, 0x03, row=0x20000)
    qt.writel(FLASH + 0x110, 0x01000000)
    flash_op(qt, OP_READ_N, 0x03, length=256, dma=True)
    qt.writel(FLASH + 0x14, (1 << 1) | (1 << 4))
    qt.writel(FLASH + 0x14, 0)
    got = b''.join(qt.readl(0x01000000 + i).to_bytes(4, 'little')
                   for i in range(0, 256, 4))
    check('DMA read into RAM', got, img[0x20000:0x20100])

    # spinor_erase_sector: WREN, then BLK_ERSE (cmd, address, RDSR polled)
    flash_op(qt, OP_CMD, 0x06)
    qt.writel(FLASH + 0xBC, (1 << 8) | 0)       # mask WIP, want 0
    flash_op(qt, OP_BLK_ERSE, 0xD8 | (0x05 << 8), row=0x30000)
    check('block erase completes', flash_done(qt), True)
    # spiflash_page_program, PIO: WREN, CMD_ADDR, WRITE_N, data port
    flash_op(qt, OP_CMD, 0x06)
    qt.writel(FLASH + 0x14, (1 << 1) | (1 << 4))
    qt.writel(FLASH + 0x14, 1 << 1)
    flash_op(qt, OP_CMD_ADDR, 0x02, row=0x30010)
    flash_op(qt, OP_WRITE_N, 0x02, length=8, write=True)
    check('a PIO write waits for its data', flash_done(qt), False)
    qt.writel(FLASH + 0x100, 0x44332211)
    qt.writel(FLASH + 0x100, 0x88776655)
    check('and completes with it', flash_done(qt), True)
    qt.writel(FLASH + 0x14, (1 << 1) | (1 << 4))
    qt.writel(FLASH + 0x14, 0)
    img = open(path, 'rb').read()
    check('erase reached the image file',
          img[0x30000:0x30010] + img[0x30018:0x40000] ==
          b'\xff' * (0x10000 - 8), True)
    check('program reached the image file', img[0x30010:0x30018],
          bytes(range(0x11, 0x99, 0x11)))

    # A PIO write that is not whole words (jffs2's 40-byte node and
    # 2-byte name), with pio-tail-hold: its bytes go out, but it completes
    # only when the driver clears FIFO_EN after them
    # (nand_host_transmit_data())
    flash_op(qt, OP_CMD, 0x06)
    qt.writel(FLASH + 0x14, (1 << 1) | (1 << 4))
    qt.writel(FLASH + 0x14, 1 << 1)
    flash_op(qt, OP_CMD_ADDR, 0x02, row=0x30020)
    flash_op(qt, OP_WRITE_N, 0x02, length=6, write=True)
    qt.writel(FLASH + 0x100, 0x44332211)
    qt.writel(FLASH + 0x100, 0x00006655)     # lanes past DATALEN: 0
    check('a 6-byte PIO write is not complete with its last word',
          flash_done(qt), False)
    qt.writel(FLASH + 0x10C, qt.readl(FLASH + 0x10C) & ~1)
    check('but once FIFO_EN is cleared', flash_done(qt), True)
    qt.writel(FLASH + 0x14, (1 << 1) | (1 << 4))
    qt.writel(FLASH + 0x14, 0)
    img = open(path, 'rb').read()
    check('its 6 bytes reached the image file, not the 0 lanes past them',
          img[0x30020:0x30028], bytes(range(0x11, 0x77, 0x11)) + b'\xff\xff')

    check('past the registers reads 0', qt.readl(FLASH + 0x300), 0)
    flash_op(qt, OP_WRITE_N, 0x02, length=0, write=True)
    check('a zero-length PIO write completes', flash_done(qt), True)
    check('and interrupts', gic_pending(qt, SPI_FLASH), True)
    qt.writel(FLASH + 0x48, 1 << 12)

    # A PIO read longer than the 4 KiB buffer streams through it
    qt.writel(FLASH + 0x14, (1 << 1) | (1 << 4))
    qt.writel(FLASH + 0x14, 1 << 1)
    flash_op(qt, OP_CMD_ADDR, 0x03, row=0x50000)
    flash_op(qt, OP_READ_N, 0x03, length=0x2000)
    check('an 8 KiB PIO read is not complete before it is drained',
          flash_done(qt), False)
    got = b''.join(qt.readl(FLASH + 0x100).to_bytes(4, 'little')
                   for _ in range(0x800))
    qt.writel(FLASH + 0x14, (1 << 1) | (1 << 4))
    qt.writel(FLASH + 0x14, 0)
    check('8 KiB PIO read', got, img[0x50000:0x52000])
    check('and completes with its last word', flash_done(qt), True)

    # FAST_READ with a dummy setting under a byte of clocks
    qt.writel(FLASH + 0x14, (1 << 1) | (1 << 4))
    qt.writel(FLASH + 0x14, 1 << 1)
    flash_op(qt, OP_CMD_ADDR, 0x0B, row=0x60000)
    qt.writel(FLASH + 0xC0, 3)
    flash_op(qt, 0x1E, 0x0B)
    flash_op(qt, OP_READ_N, 0x0B, length=16)
    got = b''.join(qt.readl(FLASH + 0x100).to_bytes(4, 'little')
                   for _ in range(4))
    qt.writel(FLASH + 0x14, (1 << 1) | (1 << 4))
    qt.writel(FLASH + 0x14, 0)
    check('FAST_READ after four dummy clocks', got, img[0x60000:0x60010])


def nor_cmd(qt, cmd, row=None, read=0, data=None):
    """One SPI NOR command under manual CS: cmd [address] [data | read]."""
    qt.writel(FLASH + 0x14, (1 << 1) | (1 << 4))
    qt.writel(FLASH + 0x14, 1 << 1)
    if row is None:
        flash_op(qt, OP_CMD, cmd)
    else:
        flash_op(qt, OP_CMD_ADDR, cmd, row=row)
    got = None
    if data is not None:
        flash_op(qt, OP_WRITE_N, cmd, length=1, write=True)
        qt.writel(FLASH + 0x100, data)
        # a part-full word completes once FIFO_EN is cleared
        qt.writel(FLASH + 0x10C, qt.readl(FLASH + 0x10C) & ~1)
    elif read:
        flash_op(qt, OP_READ_N, cmd, length=read)
        got = qt.readl(FLASH + 0x100) & 0xFF
    qt.writel(FLASH + 0x14, (1 << 1) | (1 << 4))
    qt.writel(FLASH + 0x14, 0)
    return got


def test_flash_locks(qt, path):
    """W25Q per-block protection, as the NT98332 (Xiongmai) kernel uses it:
    SR3's WPS on, lock bits powering up set, 0x39 to unlock what it writes."""
    print('nvt-flash: W25Q block locks')
    qt.writel(FLASH + 0x00, 2 << 2)             # 3 row-address bytes

    def erase(row):
        flash_op(qt, OP_CMD, 0x06)
        qt.writel(FLASH + 0xBC, (1 << 8) | 0)
        flash_op(qt, OP_BLK_ERSE, 0xD8 | (0x05 << 8), row=row)

    def erased(row):
        return open(path, 'rb').read()[row:row + 0x10000] == \
            b'\xff' * 0x10000

    def locked(row):
        return nor_cmd(qt, 0x3D, row=row, read=1) & 1

    check('SR3 out of reset: 0x60, WPS clear', nor_cmd(qt, 0x15, read=1),
          0x60)
    erase(0x30000)
    check('WPS clear: the locks do not apply', erased(0x30000), True)

    flash_op(qt, OP_CMD, 0x06)
    nor_cmd(qt, 0x11, data=0x64)
    check('WRSR3 sets WPS', nor_cmd(qt, 0x15, read=1), 0x64)
    check('the lock bits power up set', locked(0x40000), 1)
    erase(0x40000)
    check('an erase of a locked block is dropped', erased(0x40000), False)

    flash_op(qt, OP_CMD, 0x06)
    nor_cmd(qt, 0x39, row=0x40000)
    check('0x39 unlocks the block', locked(0x40000), 0)
    check('all of its 64 KiB', locked(0x4F000), 0)
    check('and no more', locked(0x50000), 1)
    erase(0x40000)
    check('then the erase lands', erased(0x40000), True)

    flash_op(qt, OP_CMD, 0x06)
    nor_cmd(qt, 0x39, row=0x7F0000)
    check('the top block unlocks per 4 KiB sector', locked(0x7F0000), 0)
    check('its next sector stays locked', locked(0x7F1000), 1)

    flash_op(qt, OP_CMD, 0x06)
    nor_cmd(qt, 0x36, row=0x40000)
    check('0x36 locks it again', locked(0x40000), 1)
    nor_cmd(qt, 0x39, row=0x50000)
    check('an unlock without WREN is ignored', locked(0x50000), 1)
    flash_op(qt, OP_CMD, 0x06)
    nor_cmd(qt, 0x98)
    check('0x98 unlocks everything', (locked(0x50000), locked(0x7F1000)),
          (0, 0))



def test_flash_protection(qemu, tmp, stub):
    """The NOR's write protection, preset as a loader leaves it (sr1, sr2,
    sr3, scur): BP with TB and CMP, SRP1 + SRP0 locking the status
    registers, WPS block locks, and a Macronix part's own map (RDCR,
    RDSCUR, WPSEL; no 0x35 / 0x31 / 0x11)."""
    print('nvt-flash: write protection')
    path = os.path.join(tmp, 'protect.bin')
    top = (8 << 20) - 0x10000

    def run(name, props, body, jedec=None):
        open(path, 'wb').write(random.Random(17).randbytes(8 << 20))
        m = 'nt98562,flash-file=' + path
        if jedec:
            m += ',flash-jedec=0x%X' % jedec
        extra = ['-kernel', stub]
        for k, v in props.items():
            extra += ['-global', 'nvt-flash.%s=0x%x' % (k, v)]
        qt = QTest(qemu, m, extra)
        try:
            qt.writel(FLASH + 0x00, 2 << 2)     # 3 row-address bytes
            body(qt, name)
        finally:
            qt.close()

    def wren(qt):
        flash_op(qt, OP_CMD, 0x06)

    def rd(qt, cmd):
        return nor_cmd(qt, cmd, read=1)

    def wr(qt, cmd, *data):
        """WREN, then cmd with its data bytes as the row address."""
        wren(qt)
        qt.writel(FLASH + 0x00, (len(data) - 1) << 2)
        flash_op(qt, OP_CMD_ADDR, cmd,
                 row=int.from_bytes(bytes(data), 'big'))
        qt.writel(FLASH + 0x00, 2 << 2)

    def erases(qt, row):
        wren(qt)
        qt.writel(FLASH + 0xBC, (1 << 8) | 0)
        flash_op(qt, OP_BLK_ERSE, 0xD8 | (0x05 << 8), row=row)
        return open(path, 'rb').read()[row:row + 0x10000] == \
            b'\xff' * 0x10000

    def bp_all(qt, name):
        check(name + ': SR1 as preset', rd(qt, 0x05), 0x1C)
        check(name + ': BP 7 drops an erase at 0', erases(qt, 0), False)
        wr(qt, 0x01, 0x00, 0x02)
        check(name + ': WRSR SR1 SR2 clears BP', (rd(qt, 0x05),
              rd(qt, 0x35)), (0x00, 0x02))
        check(name + ': then the erase lands', erases(qt, 0), True)
    run('BP 7', {'sr1': 0x1C, 'sr2': 0x02}, bp_all)

    def bp_top(qt, name):
        check(name + ': the top 1/64 is protected', erases(qt, top), False)
        check(name + ': not the rest', erases(qt, 0), True)
    run('BP 1', {'sr1': 0x04}, bp_top)

    def bp_bottom(qt, name):
        check(name + ': the bottom 1/64 is protected', erases(qt, 0), False)
        check(name + ': not the top', erases(qt, top), True)
    run('BP 1 + TB', {'sr1': 0x24}, bp_bottom)

    def cmp(qt, name):
        check(name + ': CMP with BP 0 protects the bottom', erases(qt, 0),
              False)
        check(name + ': and the top', erases(qt, top), False)
        wr(qt, 0x31, 0x02)
        check(name + ': WRSR2 clears CMP, keeps QE', rd(qt, 0x35), 0x02)
        check(name + ': then the erase lands', erases(qt, 0), True)
    run('CMP', {'sr2': 0x42}, cmp)

    def cmp_bp(qt, name):
        check(name + ': CMP with BP 1 leaves the top 1/64 open',
              erases(qt, top), True)
        check(name + ': and protects the rest', erases(qt, 0), False)
    run('CMP + BP 1', {'sr1': 0x04, 'sr2': 0x40}, cmp_bp)

    def srp1_then_srp0(qt, name):
        wr(qt, 0x01, 0x9C, 0x41)
        check(name + ': one WRSR setting SRP0 still writes its SR2 byte',
              (rd(qt, 0x05), rd(qt, 0x35)), (0x9C, 0x41))
    run('SRP1, WRSR sets SRP0', {'sr2': 0x01}, srp1_then_srp0)

    def otp(qt, name):
        wr(qt, 0x01, 0x00, 0x00)
        check(name + ': SRP1 + SRP0 ignore WRSR', (rd(qt, 0x05),
              rd(qt, 0x35)), (0x9C, 0x01))
        check(name + ': the part stays protected', erases(qt, 0), False)
    run('SRP1 + SRP0', {'sr1': 0x9C, 'sr2': 0x01}, otp)

    def srp0(qt, name):
        wr(qt, 0x01, 0x00, 0x00)
        check(name + ': SRP0 alone (WP# high) takes WRSR', rd(qt, 0x05), 0)
    run('SRP0', {'sr1': 0x9C}, srp0)

    def wps(qt, name):
        check(name + ': SR3 as preset', rd(qt, 0x15), 0x64)
        check(name + ': BP is out of circuit', erases(qt, top), False)
        wren(qt)
        nor_cmd(qt, 0x98)
        check(name + ': GBULK opens every block', erases(qt, top), True)
    run('WPS', {'sr1': 0x04, 'sr3': 0x64}, wps)

    def mx(qt, name):
        check(name + ': 0x15 is RDCR', rd(qt, 0x15), 0x07)
        check(name + ': 0x2B is RDSCUR', rd(qt, 0x2B), 0x80)
        check(name + ': 0x35 is not RDSR2', rd(qt, 0x35), 0xFF)
        check(name + ': WPSEL: BP is out of circuit, the blocks locked',
              (erases(qt, 0), erases(qt, top)), (False, False))
        wren(qt)
        nor_cmd(qt, 0x98)
        check(name + ': GBULK opens them', erases(qt, 0), True)
        wren(qt)
        nor_cmd(qt, 0x11, data=0x00)
        check(name + ': 0x11 is no command: WEL stays', rd(qt, 0x05) & 2, 2)
        nor_cmd(qt, 0x04)
        wr(qt, 0x01, 0x00, 0x05)
        check(name + ': WRSR\'s second byte is CR', (rd(qt, 0x05),
              rd(qt, 0x15)), (0x00, 0x05))
    run('Macronix', {'sr1': 0x3C, 'scur': 0x80}, mx, jedec=0xC22017)

    def mx_bp(qt, name):
        check(name + ': BP 1 protects the top block', erases(qt, top),
              False)
        check(name + ': not the one below', erases(qt, top - 0x10000), True)
    run('Macronix BP 1', {'sr1': 0x04}, mx_bp, jedec=0xC22017)
    os.unlink(path)


# ---- nvt-flash, SPI NAND --------------------------------------------------

OP_CMD_STS, OP_SPI_PROG_CMD, OP_DATA_RD3 = 0x0B, 0x15, 0x16
NAND_MODE = 1 << 19                 # MODULE0.nand_type, spi_flash_type 0
PAGE, OOB, RAW = 2048, 64, 2112
NAND_SIZE = 128 << 20


def make_nand(path, with_oob):
    """A 128 MiB NAND: pages 0..191 numbered, page 5's OOB (if kept) set."""
    data = bytearray(b'\xff' * NAND_SIZE)
    for p in range(192):
        data[p * PAGE:(p + 1) * PAGE] = (struct.pack('<I', p) * 512)
    if not with_oob:
        open(path, 'wb').write(data)
        return
    raw = bytearray(b'\xff' * (NAND_SIZE // PAGE * RAW))
    for p in range(192):
        raw[p * RAW:p * RAW + PAGE] = data[p * PAGE:(p + 1) * PAGE]
    raw[5 * RAW + PAGE:6 * RAW] = bytes(range(0x40, 0x80))
    open(path, 'wb').write(raw)


def nand_page(path, with_oob, p):
    """(data, oob) of page p in the image file."""
    with open(path, 'rb') as f:
        if with_oob:
            f.seek(p * RAW)
            b = f.read(RAW)
            return b[:PAGE], b[PAGE:]
        f.seek(p * PAGE)
        return f.read(PAGE), None


def nand_module0(qt, row, col=2):
    qt.writel(FLASH + 0x00, NAND_MODE | ((row - 1) << 2) | (col - 1))


def nand_read_page(qt, page, col=0, length=PAGE, dma=True):
    """spinand_read_page: PAGE_READ, poll, CACHE_READX4, status."""
    nand_module0(qt, 3)
    qt.writel(FLASH + 0x38, col)
    qt.writel(FLASH + 0xB4, 0x0F | (0xC0 << 8))     # COMMAND2: cmd 5, 6
    qt.writel(FLASH + 0xBC, 1 << 8)                 # OIP == 0
    qt.writel(FLASH + 0x110, 0x01000000)
    flash_op(qt, OP_DATA_RD3, 0x13 | (0x0F << 8) | (0xC0 << 16) | (0x6B << 24),
             row=page, length=length, dma=dma)


def nand_feature(qt, addr):
    nand_module0(qt, 1)
    flash_op(qt, OP_CMD_STS, 0x0F | (addr << 8), length=1)
    return qt.readl(FLASH + 0x48) & 0xFF


def test_nand(qt, path, with_oob):
    print('nvt-flash, SPI NAND (%s)' % ('with OOB' if with_oob else
                                        'data only'))
    gic_enable(qt, SPI_FLASH)
    qt.writel(FLASH + 0x44, 1 << 12)

    nand_module0(qt, 1)
    flash_op(qt, OP_READ_ID, 0x9F, length=4)
    check('READ_ID: W25N01GV after the address byte',
          qt.readl(FLASH + 0x100), 0x0021AAEF)
    check('configuration B0: on-die ECC, buffer mode', nand_feature(qt, 0xB0),
          0x18)

    # spi_nand_unlock_bp / nand_cmd_write_status: CMD_ADDR, 2 "row" bytes
    nand_module0(qt, 2)
    flash_op(qt, OP_CMD_ADDR, 0x1F, row=(0xA0 << 8) | 0x38)
    check('SET_FEATURE A0', nand_feature(qt, 0xA0), 0x38)
    nand_module0(qt, 2)
    flash_op(qt, OP_CMD_ADDR, 0x1F, row=(0xA0 << 8) | 0x00)
    check('and back to unlocked', nand_feature(qt, 0xA0), 0)

    data, oob = nand_page(path, with_oob, 5)
    nand_read_page(qt, 5)
    check('DATA_RD3 completes', flash_done(qt), True)
    check('and interrupts', gic_pending(qt, SPI_FLASH), True)
    check('page 5 by DMA', qt.read(0x01000000, PAGE), data)
    check('its OOB in the spare SRAM', qt.read(FLASH + 0x200, OOB),
          oob or b'\xff' * OOB)
    check('status (cmd 5 + 6) in CTRL_STS: ready, no ECC error',
          qt.readl(FLASH + 0x48) & 0xFF, 0)
    qt.writel(FLASH + 0x48, 1 << 12)

    qt.write(FLASH + 0x200, b'\0' * OOB)
    nand_read_page(qt, 5, col=PAGE, length=OOB, dma=False)
    check('a spare-only read completes undrained', flash_done(qt), True)
    check('with the OOB in the spare SRAM', qt.read(FLASH + 0x200, OOB),
          oob or b'\xff' * OOB)

    # A column past the OOB reads nothing, whatever DATALEN says
    qt.write(FLASH + 0x200, b'\x5a' * 0x80)
    nand_read_page(qt, 5, col=0xFFF, length=0x100000, dma=False)
    check('a column past the page completes', flash_done(qt), True)
    check('and leaves the spare SRAM alone', qt.read(FLASH + 0x200, 0x80),
          b'\x5a' * 0x80)
    check('the controller still answers', nand_feature(qt, 0xB0), 0x18)

    # RESET returns B0 to its power-on value
    nand_module0(qt, 2)
    flash_op(qt, OP_CMD_ADDR, 0x1F, row=(0xB0 << 8) | 0x08)
    check('SET_FEATURE B0: ECC off', nand_feature(qt, 0xB0), 0x08)
    flash_op(qt, OP_CMD, 0xFF)
    check('RESET restores ECC-E', nand_feature(qt, 0xB0), 0x18)

    # nand_cmd_erase_block: WEN, then BLK_ERSE polling GET_FEATURE C0
    nand_module0(qt, 1)
    flash_op(qt, OP_CMD, 0x06)
    check('WEN sets WEL', nand_feature(qt, 0xC0), 0x02)
    nand_module0(qt, 3)
    qt.writel(FLASH + 0xBC, 1 << 8)
    flash_op(qt, OP_BLK_ERSE, 0xD8 | (0x0F << 8) | (0xC0 << 16), row=64)
    check('block erase completes', flash_done(qt), True)
    check('with E_FAIL clear and WEL dropped',
          qt.readl(FLASH + 0x48) & 0xFF, 0)
    check('block 1 erased in the file',
          all(nand_page(path, with_oob, p)[0] == b'\xff' * PAGE
              for p in (64, 100, 127)), True)
    check('block 2 untouched', nand_page(path, with_oob, 128)[0],
          struct.pack('<I', 128) * 512)

    # spinand_program_page: spare SRAM, then SPI_PROG_CMD by DMA
    payload = random.Random(5).randbytes(PAGE)
    spare = bytes(range(0xC0, 0x100))
    qt.write(0x01000000, payload)
    qt.write(FLASH + 0x200, spare)
    nand_module0(qt, 3)
    qt.writel(FLASH + 0x38, 0)
    qt.writel(FLASH + 0xB4, 0xC0)                   # COMMAND2: cmd 5
    qt.writel(FLASH + 0xBC, 1 << 8)
    qt.writel(FLASH + 0x110, 0x01000000)
    flash_op(qt, OP_SPI_PROG_CMD, 0x06 | (0x32 << 8) | (0x10 << 16) |
             (0x0F << 24), row=67, length=PAGE, dma=True, write=True)
    check('SPI_PROG_CMD completes', flash_done(qt), True)
    check('with P_FAIL clear', qt.readl(FLASH + 0x48) & 0x08, 0)
    d, o = nand_page(path, with_oob, 67)
    check('page 67 programmed in the file', d, payload)
    if with_oob:
        check('its OOB from the spare SRAM', o, spare)
    qt.write(0x01000000, b'\0' * PAGE)
    nand_read_page(qt, 67)
    check('and reads back', qt.read(0x01000000, PAGE), payload)

    # PROGRAM EXECUTE without WEN programs nothing (W25N)
    nand_module0(qt, 3)
    flash_op(qt, OP_CMD_ADDR, 0x10, row=68)
    check('no program without WEL', nand_page(path, with_oob, 68)[0],
          b'\xff' * PAGE)


# ---- nvt-sdio --------------------------------------------------------------

SDIO = 0xF0420000
SDIO2 = 0xF0500000
SPI_SDIO = 30
SD_CMD_SENT, SD_RSP_OK, SD_RSP_TIMEOUT = 0x40, 0x10, 0x04
SD_DATA_END, SD_DATA_OK = 0x80, 0x20


def sd_cmd(qt, idx, arg=0, rsp='short', base=SDIO):
    """sdiohost_sendcmd: clear the status, ARG, CMD, then CMD_EN."""
    qt.writel(base + 0x28, 0xFFFFFFFF)
    qt.writel(base + 0x04, arg)
    v = idx | {'none': 0, 'short': 1 << 6, 'long': 1 << 7}[rsp]
    qt.writel(base, v)
    qt.writel(base, v | (1 << 9))
    return qt.readl(base + 0x28)


def sd_data(qt, length, blksz=512, dma=True, write=False, addr=0,
            base=SDIO):
    """sdiohost_setupdatatransfer{dma,pio}: before the command."""
    qt.writel(base + 0x1C, (blksz << 16))
    qt.writel(base + 0x110, addr)
    qt.writel(base + 0x104, length)
    fifo = (2 if dma else 0) | (4 if write else 0)
    qt.writel(base + 0x10C, fifo)
    qt.writel(base + 0x1C, (blksz << 16) | (1 << 6))
    qt.writel(base + 0x10C, fifo | 1)


SDIO3 = 0xF0510000



def test_nand_w25n512gv(qemu, tmp, stub):
    print('nvt-flash, Winbond W25N512GV (64 MiB)')
    nand = os.path.join(tmp, 'w25n512gv.bin')
    open(nand, 'wb').write(b'\xff' * (64 << 20))
    qt = QTest(qemu, 'nt98566,flash-file=' + nand +
               ',flash-jedec=0xEFAA20', ['-kernel', stub])
    try:
        gic_enable(qt, SPI_FLASH)
        qt.writel(FLASH + 0x44, 1 << 12)
        nand_module0(qt, 1)
        flash_op(qt, OP_READ_ID, 0x9F, length=4)
        check('READ_ID: W25N512GV (EF AA 20) after the address byte',
              qt.readl(FLASH + 0x100), 0x0020AAEF)
        check('configuration B0: on-die ECC, buffer mode',
              nand_feature(qt, 0xB0), 0x18)
    finally:
        qt.close()
    os.unlink(nand)


def test_emmc(qt):
    print('nvt-sdio: SDIO3 with an eMMC')
    qt.writel(SDIO3 + 0x30, 0xFF)
    sd_cmd(qt, 0, rsp='none', base=SDIO3)
    for _ in range(10):                             # CMD1 until not busy
        sd_cmd(qt, 1, 0x40FF8080, base=SDIO3)
        if qt.readl(SDIO3 + 0x08) >> 31:
            break
    check('CMD1 (SEND_OP_COND): powered up (OCR bit 31)',
          qt.readl(SDIO3 + 0x08) >> 31, 1)
    sd_cmd(qt, 2, rsp='long', base=SDIO3)
    sd_cmd(qt, 3, 1 << 16, base=SDIO3)              # the host picks the RCA
    sd_cmd(qt, 7, 1 << 16, base=SDIO3)
    qt.write(0x00800000, struct.pack('<3I', 1 | 2 | (2 << 4), 512, 0x01000000))
    sd_data(qt, 512, addr=0x00800000, base=SDIO3)
    sts = sd_cmd(qt, 8, 0, base=SDIO3)
    ext = qt.read(0x01000000, 512)
    check('CMD8 (SEND_EXT_CSD) by descriptor DMA', sts & SD_DATA_END,
          SD_DATA_END)
    check('EXT_CSD: a revision, and SEC_COUNT for 4 MiB',
          (ext[192] > 0, struct.unpack_from('<I', ext, 212)[0]),
          (True, (4 << 20) // 512))
    qt.writel(SDIO3 + 0x1FC, 1)
    qt.writel(CG + 0x84, qt.readl(CG + 0x84) & ~(1 << 14))
    qt.writel(CG + 0x84, qt.readl(CG + 0x84) | (1 << 14))
    check('CG 0x84 bit 14 resets SDIO3', qt.readl(SDIO3 + 0x1FC), 0)


def test_sdio(qt, card):
    print('nvt-sdio')
    img = open(card, 'rb').read()
    gic_enable(qt, SPI_SDIO)
    check('BUS_STATUS: card not busy', qt.readl(SDIO + 0x40) & 1, 1)
    check('card detect: C_GPIO 9 low with a card in',
          qt.readl(GPIO + 0x00) >> 9 & 1, 0)
    qt.writel(SDIO, 1 << 10)
    check('SDC_RST clears itself', qt.readl(SDIO) & (1 << 10), 0)
    qt.writel(SDIO + 0x30, 0xFF)

    check('CMD0: CMD_SENT', sd_cmd(qt, 0, rsp='none'), SD_CMD_SENT)
    check('and SPI 30', gic_pending(qt, SPI_SDIO), True)
    check('CMD8: R7 echoes the check pattern',
          (sd_cmd(qt, 8, 0x1AA), qt.readl(SDIO + 0x08) & 0xFFF),
          (SD_CMD_SENT | SD_RSP_OK, 0x1AA))
    sd_cmd(qt, 55)
    sd_cmd(qt, 41, 0x40FF8000)
    check('ACMD41: powered up', qt.readl(SDIO + 0x08) >> 31, 1)
    sd_cmd(qt, 2, rsp='long')
    check('CMD2: CID MID in RSP3[31:24] (resp[0])',
          qt.readl(SDIO + 0x14) >> 24, 0xAA)
    check('and the end bit in RSP0[0]', qt.readl(SDIO + 0x08) & 1, 1)
    sd_cmd(qt, 3)
    rca = qt.readl(SDIO + 0x08) >> 16
    check('CMD3: an RCA', rca != 0, True)
    sd_cmd(qt, 7, rca << 16)
    sd_cmd(qt, 16, 512)

    # Linux: a descriptor table, here two 256-byte segments
    qt.write(0x00800000, struct.pack('<6I', 1 | (2 << 4), 256, 0x01000000,
                                     1 | 2 | (2 << 4), 256, 0x01100000))
    sd_data(qt, 512, addr=0x00800000)
    sts = sd_cmd(qt, 17, 3 * 512)
    check('CMD17 by descriptor DMA: command and data done together', sts,
          SD_CMD_SENT | SD_RSP_OK | SD_DATA_END | SD_DATA_OK)
    check('block 3 in the two segments',
          qt.read(0x01000000, 256) + qt.read(0x01100000, 256),
          img[3 * 512:4 * 512])
    check('FIFO_EN clears with the transfer', qt.readl(SDIO + 0x10C) & 1, 0)

    # U-Boot: 0x1FC = 1, the buffer address itself
    qt.writel(SDIO + 0x1FC, 1)
    sd_data(qt, 4 * 512, addr=0x01200000)
    sts = sd_cmd(qt, 18, 20 * 512)
    sd_cmd(qt, 12)
    check('CMD18 by plain DMA: four blocks', qt.read(0x01200000, 2048),
          img[20 * 512:24 * 512])
    check('DATA_END', sts & SD_DATA_END, SD_DATA_END)
    payload = random.Random(11).randbytes(512)
    qt.write(0x01300000, payload)
    sd_data(qt, 512, addr=0x01300000, write=True)
    sts = sd_cmd(qt, 24, 10 * 512)
    check('CMD24 by DMA completes', sts & SD_DATA_END, SD_DATA_END)
    check('block 10 written to the card image',
          open(card, 'rb').read()[10 * 512:11 * 512], payload)

    # A descriptor table shorter than DATA_LENGTH fails, not succeeds
    qt.writel(SDIO + 0x1FC, 0)
    qt.write(0x00800000, struct.pack('<3I', 1 | 2 | (2 << 4), 256, 0x01000000))
    sd_data(qt, 512, addr=0x00800000)
    sts = sd_cmd(qt, 17, 3 * 512)
    check('descriptors 256 bytes short: DATA_TIMEOUT | DMA_ERROR, no DATA_END',
          sts & (0x08 | (1 << 19) | SD_DATA_END), 0x08 | (1 << 19))
    sd_cmd(qt, 12)
    # A command the card does not answer leaves no data phase armed
    sd_data(qt, 512, addr=0x00800000)
    qt.writel(SDIO + 0x28, 0xFFFFFFFF)
    qt.writel(SDIO + 0x04, 0)
    qt.writel(SDIO, 5 | (1 << 6) | (1 << 9))          # CMD5: no SDIO
    check('a timed-out command disarms its data phase',
          (qt.readl(SDIO + 0x28) & 0x0C, qt.readl(SDIO + 0x10C) & 1,
           qt.readl(SDIO + 0x1C) >> 6 & 1), (0x04, 0, 0))
    qt.writel(SDIO + 0x1FC, 1)

    # PIO, as for unaligned buffers
    sd_data(qt, 512, dma=False)
    sts = sd_cmd(qt, 17, 3 * 512)
    check('PIO CMD17: command done, data waiting', sts & SD_DATA_END, 0)
    check('FIFO_STS full, 16 words', qt.readl(SDIO + 0x108), 0x200 | 16)
    got = b''.join(qt.readl(SDIO + 0x100).to_bytes(4, 'little')
                   for _ in range(128))
    check('block 3 through the data port', got, img[3 * 512:4 * 512])
    check('DATA_END after the last word',
          qt.readl(SDIO + 0x28) & SD_DATA_END, SD_DATA_END)
    check('FIFO_STS empty', qt.readl(SDIO + 0x108), 0x100)
    payload = random.Random(12).randbytes(512)
    sd_data(qt, 512, dma=False, write=True)
    sd_cmd(qt, 24, 11 * 512)
    for i in range(0, 512, 4):
        qt.writel(SDIO + 0x100, int.from_bytes(payload[i:i + 4], 'little'))
    check('PIO CMD24: DATA_END after the last word',
          qt.readl(SDIO + 0x28) & SD_DATA_END, SD_DATA_END)
    check('block 11 written to the card image',
          open(card, 'rb').read()[11 * 512:12 * 512], payload)
    sd_cmd(qt, 55, rca << 16)
    sd_data(qt, 8, blksz=8, dma=False)
    sd_cmd(qt, 51)
    check('ACMD51: the 8-byte SCR waits as two words',
          qt.readl(SDIO + 0x108) & 0x3F, 2)
    scr = qt.readl(SDIO + 0x100).to_bytes(4, 'little')
    qt.readl(SDIO + 0x100)
    check('SCR structure version 0 (byte 0 high nibble)', scr[0] >> 4, 0)
    check('and DATA_END', qt.readl(SDIO + 0x28) & SD_DATA_END, SD_DATA_END)

    # nvt_composite_gate_clk_prepare: SYS_RESET1 bit 2 low, then high
    qt.writel(CG + 0x84, qt.readl(CG + 0x84) & ~(1 << 2))
    qt.writel(CG + 0x84, qt.readl(CG + 0x84) | (1 << 2))
    check('the CG reset pulse returns it to descriptor DMA',
          (qt.readl(SDIO + 0x1FC), qt.readl(SDIO + 0x30)), (0, 0))
    check('and drops the interrupt', gic_pending(qt, SPI_SDIO), False)

    check('the empty SDIO2 slot times out',
          sd_cmd(qt, 8, 0x1AA, base=SDIO2), SD_CMD_SENT | SD_RSP_TIMEOUT)


# ---- nvt-i2c -----------------------------------------------------------------

I2C0, I2C1, I2C2 = 0xF0220000, 0xF0350000, 0xF03A0000
SPI_I2C0 = 41
I2C_DT, I2C_DR, I2C_BERR = 1 << 4, 1 << 5, 1 << 6
I2C_INTR_ALL = 0x1473                       # i2c_nvtim_init()


def i2c_chunk(qt, n, data=None, start=False, stop=False, nack=False,
              base=I2C0):
    """nvtim_set_data / nvtim_set_rxconfig: one chunk of n bytes."""
    cfg = n << 16
    if start:
        cfg |= 1 << 8
    if stop:
        cfg |= 1 << (12 + n - 1)
    if nack:
        cfg |= 1 << (4 + n - 1)
    qt.writel(base + 0x04, 0xFFFFFFFF)              # clear status
    qt.writel(base + 0x08, cfg)
    if data is not None:
        qt.writel(base + 0x10, data)
    qt.writel(base + 0x00, qt.readl(base + 0x00) | (1 << 3))
    return qt.readl(base + 0x04)


def i2c_write(qt, addr, payload, stop=True, base=I2C0):
    """i2c_nvtim_xfer_msg() for a write: the address, then four-byte
    chunks; returns the last chunk's status."""
    stream = bytes([addr << 1]) + bytes(payload)
    for i in range(0, len(stream), 4):
        part = stream[i:i + 4]
        last = i + 4 >= len(stream)
        sts = i2c_chunk(qt, len(part), int.from_bytes(part, 'little'),
                        start=(i == 0), stop=last and stop, base=base)
        if sts & I2C_BERR:
            return sts
    return sts


def i2c_read(qt, addr, length, base=I2C0):
    """The read side: the first chunk carries the address byte."""
    out = b''
    remain = length + 1
    first = True
    while remain:
        n = min(remain, 4)
        remain -= n
        sts = i2c_chunk(qt, n, (addr << 1 | 1) if first else None,
                        start=first, stop=not remain, nack=not remain,
                        base=base)
        if sts & I2C_BERR:
            return sts, None
        data = qt.readl(base + 0x10).to_bytes(4, 'little')
        out += data[1 if first else 0:n]
        first = False
    return sts, out


def test_i2c(qt):
    print('nvt-i2c (sensor=sc401ai)')
    gic_enable(qt, SPI_I2C0)
    qt.writel(I2C0 + 0x00, 2)                       # I2C_CTRL_REG_DEFAULT
    check('idle: BUSFREE set, BUSBUSY clear',
          qt.readl(I2C0 + 0x04) & ((1 << 28) | (1 << 3)), 1 << 28)
    qt.writel(I2C0 + 0x00, I2C_INTR_ALL)
    sts = i2c_write(qt, 0x30, [0x31, 0x07], stop=False)
    check('register address 0x3107: DT', sts & (I2C_DT | I2C_DR | I2C_BERR),
          I2C_DT)
    check('and SPI 41', gic_pending(qt, SPI_I2C0), True)
    sts, data = i2c_read(qt, 0x30, 2)
    check('repeated START, read two: DR', sts & (I2C_DR | I2C_BERR), I2C_DR)
    check('chip ID 0xCD2E, what ipcinfo calls SC401AI', data, b'\xcd\x2e')

    i2c_write(qt, 0x30, [0x30, 0x00, 0x11, 0x22, 0x33, 0x44])
    i2c_write(qt, 0x30, [0x30, 0x00], stop=False)
    sts, data = i2c_read(qt, 0x30, 4)
    check('six bytes written and four read, two chunks each', data,
          b'\x11\x22\x33\x44')

    sts = i2c_write(qt, 0x31, [0x00])
    check('an empty address NACKs: BERR', sts & I2C_BERR, I2C_BERR)
    # i2c_nvtim_handle_nack(): a lone STOP
    sts = i2c_chunk(qt, 1, stop=True)
    check('the STOP after it completes cleanly', sts & I2C_BERR, 0)
    # i2cdetect's quick write: address, a 0 byte, STOP after it
    sts = i2c_chunk(qt, 2, 0x30 << 1, start=True, stop=True)
    check('i2cdetect quick write finds 0x30', sts & (I2C_DT | I2C_BERR),
          I2C_DT)
    qt.writel(I2C0 + 0x04, 0xFFFFFFFF)
    check('status write-back drops SPI 41', gic_pending(qt, SPI_I2C0), False)

    for base, name in ((I2C1, 'I2C 1'), (I2C2, 'I2C 2')):
        sts = i2c_chunk(qt, 1, 0x30 << 1, start=True, stop=True, base=base)
        check('%s is empty' % name, sts & I2C_BERR, I2C_BERR)


def ov_read(qt, reg, length):
    """A 16-bit register address to the OmniVision sensor at 0x36, then a
    repeated-START read."""
    i2c_write(qt, 0x36, [reg >> 8, reg & 0xFF], stop=False)
    return i2c_read(qt, 0x36, length)[1]


def test_ov_sensor_id(qt, sensor):
    print('OmniVision sensor ID (sensor=%s)' % sensor)
    qt.writel(I2C0 + 0x00, I2C_INTR_ALL)
    if sensor == 'os05a10':
        check('0x300A: 53 05 41', ov_read(qt, 0x300A, 3), b'\x53\x05\x41')
        check('0x6000: the second ID, 1c 05 0a 01, most significant byte '
              'first', ov_read(qt, 0x6000, 4), b'\x1c\x05\x0a\x01')
    else:
        check('0x300A: 53 04 41', ov_read(qt, 0x300A, 3), b'\x53\x04\x41')
        check('0x6000 reads zeros: no second ID', ov_read(qt, 0x6000, 4),
              bytes(4))


def test_gc5603_id(qt):
    print('GalaxyCore GC5603 ID (sensor=gc5603)')
    gic_enable(qt, SPI_I2C0)
    qt.writel(I2C0 + 0x00, 2)
    qt.writel(I2C0 + 0x00, I2C_INTR_ALL)
    sts = i2c_write(qt, 0x31, [0x03, 0xF0], stop=False)
    check('register 0x03F0: DT', sts & (I2C_DT | I2C_BERR), I2C_DT)
    sts, data = i2c_read(qt, 0x31, 2)
    check('chip ID 0x5603 at 0x03F0/0x03F1', data, b'\x56\x03')


# ---- nvt-spi -----------------------------------------------------------------

NVT_SPI = ((0xF0230000, 35), (0xF0320000, 36), (0xF0340000, 37))
SPI_EN, SPI_CS = 1 << 0, 1 << 1
SPI_TDRE, SPI_RDRF = 1 << 0, 1 << 1


def spi_setup(qt, base, lsb=False, bits=8):
    """nvt_spi_setup() for mode 3: False where the driver would spin."""
    qt.writel(base + 0x04, 0x1300C)         # CPOL, CPHA, IO out, order
    qt.writel(base + 0x14, 1 << 16)         # latch_clk_shift
    cfg = qt.readl(base + 0x08) & ~5
    qt.writel(base + 0x08, cfg | lsb | (4 if bits == 16 else 0))
    qt.writel(base + 0x00, SPI_EN)
    if not qt.readl(base + 0x00) & SPI_EN:
        return False
    # nvt_spi_set_npcs(SPI_INACTIVE_CS)
    qt.writel(base + 0x00, qt.readl(base + 0x00) | SPI_CS)
    return bool(qt.readl(base + 0x00) & SPI_CS)


def spi_word(qt, base, val, packets=1):
    """One round of nvt_spi_transfer_polled(): TDRE, TDR, RDRF, RDR."""
    cfg = qt.readl(base + 0x08) & ~0x30     # spi_set_packet_count()
    qt.writel(base + 0x08, cfg | {1: 0, 2: 1, 4: 3}[packets] << 4)
    if not qt.readl(base + 0x18) & SPI_TDRE:
        return None
    qt.writel(base + 0x24, val)
    if not qt.readl(base + 0x18) & SPI_RDRF:
        return None
    return qt.readl(base + 0x20)


def spi_cs(qt, base, level):
    """nvt_spi_set_npcs()."""
    qt.writel(base + 0x00, SPI_EN | (SPI_CS if level else 0))
    return bool(qt.readl(base + 0x00) & SPI_CS)


def test_spi(qt):
    print('nvt-spi (a w25q80 on one bus)')
    base, spi = NVT_SPI[1]
    qt.cmd('irq_intercept_out /machine/nvt-spi1 cs')
    check('reset: CS idle high, TDR empty, RDR not full',
          (qt.readl(base + 0x00), qt.readl(base + 0x18)), (SPI_CS, SPI_TDRE))
    qt.writel(base + 0x00, SPI_EN)
    check('SPI_EN reads back (nvt_spi_setup() loops until it does)',
          qt.readl(base + 0x00), SPI_EN)
    check('nvt_spi_setup(): SPI_EN, then SPICS_VALUE, both read back',
          spi_setup(qt, base, lsb=True), True)
    check('"cs" is high while deselected', qt.irqs.get(0), True)
    check('IO, CONFIG, DLY_CHAIN keep what setup wrote',
          (qt.readl(base + 0x04), qt.readl(base + 0x08),
           qt.readl(base + 0x14)), (0x1300C, 1, 1 << 16))
    qt.writel(base + 0x00, SPI_EN | SPI_CS | 1 << 2)
    check('DMA_EN does not stick: no DMA mode, and no DMA status',
          qt.readl(base + 0x00), SPI_EN | SPI_CS)
    qt.writel(base + 0x00, SPI_EN)          # nvt_spi_set_cs(): select
    check('select: SPICS_VALUE 0 reads back, "cs" low',
          (qt.readl(base + 0x00), qt.irqs.get(0)), (SPI_EN, False))

    # which bus the command line's flash landed on is QEMU's choice
    idle, ids = [], []
    for b, _ in NVT_SPI:
        spi_setup(qt, b)
        idle.append(spi_word(qt, b, 0x9F, packets=4))
        spi_cs(qt, b, 0)
        ids.append(spi_word(qt, b, 0x9F, packets=4))
        spi_cs(qt, b, 1)
    check('SPICS_VALUE high deselects the flash: a JEDEC read finds '
          'nothing on any bus', idle, [0, 0, 0])
    check('selected, four packets per TDR write, the first from the low '
          'byte: JEDEC ID ef 50 14 after the command byte, on one bus',
          sorted('%08x' % (v or 0) for v in ids),
          ['00000000', '00000000', '1450ef00'])

    base = NVT_SPI[[bool(v) for v in ids].index(True)][0]
    spi_cs(qt, base, 0)
    spi_word(qt, base, 0x9F)
    spi_cs(qt, base, 1)
    spi_cs(qt, base, 0)
    jedec = spi_word(qt, base, 0x9F, packets=4) or 0
    check('deselecting ends a command: a JEDEC read cut after its command '
          'byte, then a whole one', '%08x' % jedec, '1450ef00')
    for lsb, tdr, want, order in (
            (False, 0x00009F00, 0x501400EF, 'the high byte first'),
            (True, 0x0000009F, 0x1450EF00, 'LSB first, the low byte first')):
        spi_cs(qt, base, 1)
        spi_setup(qt, base, lsb=lsb, bits=16)
        spi_cs(qt, base, 0)
        check('two two-byte packets go out as four bytes, %s: JEDEC ID ef '
              '50 14 after the command byte' % order,
              '%08x' % (spi_word(qt, base, tdr, packets=2) or 0),
              '%08x' % want)
    spi_cs(qt, base, 1)
    spi_setup(qt, base)

    base, spi = next(c for c, v in zip(NVT_SPI, ids) if v == 0)
    check('a byte on an empty bus completes and reads 0',
          spi_word(qt, base, 0xA5), 0)
    check('reading RDR drops RDR_FULL', qt.readl(base + 0x18), SPI_TDRE)
    spi_setup(qt, base, bits=16)
    check('two two-byte packets complete too',
          spi_word(qt, base, 0x12345678, packets=2), 0)
    check('CONFIG: PKTLEN 2 bytes, PKT_CNT 2', qt.readl(base + 0x08), 0x14)

    for n, (b, irq) in enumerate(NVT_SPI):
        gic_enable(qt, irq)
        qt.writel(b + 0x1C, SPI_RDRF)
        idle = gic_pending(qt, irq)
        qt.writel(b + 0x24, 0)
        full = gic_pending(qt, irq)
        qt.readl(b + 0x20)
        check('bus %d: RDR_FULL through INTEN raises interrupt %d until RDR '
              'is read' % (n, irq), (idle, full, gic_pending(qt, irq)),
              (False, True, False))
        qt.writel(b + 0x1C, 0)


# ---- nvt-pwm -----------------------------------------------------------------

PWM = 0xF0210000
SPI_PWM = 26


def test_pwm(qt):
    print('nvt-pwm')
    gic_enable(qt, SPI_PWM)
    qt.cmd('irq_intercept_out /machine/nvt-pwm out')
    # nvt_pwm_config(): 1 ms at 50 %, base 30000 / fall 15000
    qt.writel(PWM + 0x04, (0x30 << 16) | (0x98 << 8))
    qt.writel(PWM + 0x230, (0x75 << 16) | (0x3A << 8))
    qt.writel(PWM + 0xE0, 1)                        # INT_ENABLE channel 0
    qt.writel(PWM + 0x100, 1)
    check('ENABLE reads channel 0 running', qt.readl(PWM + 0x100), 1)
    check('its out line is high', qt.irqs.get(0), True)
    qt.writel(PWM + 0x104, 1)
    check('DISABLE stops it', qt.readl(PWM + 0x100), 0)
    check('INT_STS bit 0: stopped', qt.readl(PWM + 0xF0) & 1, 1)
    check('SPI 26', gic_pending(qt, SPI_PWM), True)
    check('out low again', qt.irqs.get(0), False)
    qt.writel(PWM + 0xF0, 1)
    check('INT_STS write-back drops it', gic_pending(qt, SPI_PWM), False)

    # nvt_pwm_set_cycle(): 20 cycles x 30000 ticks at 30 MHz = 20 ms
    qt.writel(PWM + 0x00, 20)
    qt.writel(PWM + 0x100, 1)
    qt.step(19 * 1000 * 1000)
    check('a 20-cycle run: still running at 19 ms', qt.readl(PWM + 0x100), 1)
    qt.step(2 * 1000 * 1000)
    check('stopped by 21 ms', qt.readl(PWM + 0x100), 0)
    check('with INT_STS and SPI 26',
          (qt.readl(PWM + 0xF0) & 1, gic_pending(qt, SPI_PWM)), (1, True))
    qt.writel(PWM + 0xF0, 1)

    qt.writel(PWM + 0x04, 0x30 << 16)               # duty 0: fall 0 in
    qt.writel(PWM + 0x230, 0x75 << 16)              # both bytes
    qt.writel(PWM + 0x00, 0)
    qt.writel(PWM + 0x100, 1)
    check('a zero duty keeps out low', qt.irqs.get(0), False)
    qt.writel(PWM + 0x104, 1)
    qt.writel(PWM + 0x10C, 0x2)
    check('CLKDIV_LOAD flags CLKDIV_LOAD_STS', qt.readl(PWM + 0xFC), 0x2)
    qt.writel(PWM + 0xF4, 0x55)
    check('the micro-step status word is storage', qt.readl(PWM + 0xF4), 0x55)


# ---- nvt-timer ---------------------------------------------------------------

TIMER = 0xF0040000
SPI_TIMER = 0


def tmr(n, off):
    return TIMER + 0x100 + n * 0x10 + off


def timer_cfg(qt, n, target, ctrl):
    """timer_cfg(): stop, clear status, enable the interrupt, start."""
    qt.writel(tmr(n, 0), 0)
    qt.writel(TIMER + 0x10, 1 << n)
    qt.writel(TIMER + 0x20, qt.readl(TIMER + 0x20) | 1 << n)
    qt.writel(tmr(n, 4), target)
    qt.writel(tmr(n, 0), ctrl)


def test_timer(qt):
    print('nvt-timer')
    gic_enable(qt, SPI_TIMER)
    check('timer 0 runs free out of reset (U-Boot\'s microsecond clock)',
          qt.readl(tmr(0, 0)), 3)
    t0 = qt.readl(tmr(0, 8))
    qt.step(5000 * 1000)
    check('COUNTER 0 advances 5000 in 5 ms: 1 MHz',
          qt.readl(tmr(0, 8)) - t0, 5000)

    # one shot, divider 0: 1000 ticks
    timer_cfg(qt, 3, 999, 1)
    check('enable reads back at once (timer_cfg() polls it)',
          qt.readl(tmr(3, 0)) & 1, 1)
    qt.step(400 * 1000)
    check('one shot: 400 counted at 400 us', qt.readl(tmr(3, 8)), 400)
    qt.step(599 * 1000)
    check('no status before the target', qt.readl(TIMER + 0x10) & 1 << 3, 0)
    qt.step(1000)
    check('STS bit 3 at 1 ms, and SPI 0',
          (qt.readl(TIMER + 0x10) & 1 << 3, gic_pending(qt, SPI_TIMER)),
          (1 << 3, True))
    check('a one-shot timer stops, enable clear and COUNTER at its target',
          (qt.readl(tmr(3, 0)) & 1, qt.readl(tmr(3, 8))), (0, 999))
    qt.writel(TIMER + 0x10, 1 << 3)
    check('STS write-back drops SPI 0', gic_pending(qt, SPI_TIMER), False)

    # free run, divider 1 at 3 MHz / (5 + 1) = 500 kHz: a 2 ms period
    qt.writel(TIMER + 0x30, (5 << 8) | 1 << 17)
    timer_cfg(qt, 5, 999, 7)
    qt.step(2000 * 1000)
    check('free run on divider 1: STS at 2 ms (500 kHz)',
          qt.readl(TIMER + 0x10) & 1 << 5, 1 << 5)
    qt.writel(TIMER + 0x10, 1 << 5)
    check('it goes on', qt.readl(tmr(5, 0)) & 1, 1)
    qt.step(1000 * 1000)
    check('wrapped: 500 counted 1 ms into the next period',
          qt.readl(tmr(5, 8)), 500)
    qt.writel(TIMER + 0x30, (2 << 8) | 1 << 17)     # 1 MHz
    qt.step(250 * 1000)
    check('a divider change carries the count on at the new rate',
          qt.readl(tmr(5, 8)), 750)
    qt.writel(tmr(5, 0xC), 1)
    qt.step(100 * 1000)
    check('RELOAD starts a new period', qt.readl(tmr(5, 8)), 100)
    qt.writel(tmr(5, 0), 6)
    held = qt.readl(tmr(5, 8))
    qt.step(1000 * 1000)
    check('disabled, the count holds', qt.readl(tmr(5, 8)), held)
    qt.step(2000 * 1000)
    check('and no more status', qt.readl(TIMER + 0x10) & 1 << 5, 0)
    qt.writel(TIMER + 0x20, 0)
    qt.writel(tmr(7, 4), 9)
    qt.writel(tmr(7, 0), 1)
    qt.step(20 * 1000)
    check('a status bit without its INT bit raises nothing',
          (qt.readl(TIMER + 0x10) & 1 << 7, gic_pending(qt, SPI_TIMER)),
          (1 << 7, False))
    qt.writel(TIMER + 0x10, 1 << 7)
    qt.writel(tmr(5, 8), 1234)
    check('COUNTER is read-only', qt.readl(tmr(5, 8)), held)
    # divider 1 at 3 MHz / (4 + 1) = 600 kHz: a tick is 1666.7 ns, so a
    # rebase that went through nanoseconds and back would lose it
    qt.writel(TIMER + 0x30, (4 << 8) | 1 << 17)
    timer_cfg(qt, 11, 0xFFFFFF, 5)
    qt.step(1700)
    counts = []
    for _ in range(5):
        qt.writel(TIMER + 0x30, (4 << 8) | 1 << 17)
        counts.append(qt.readl(tmr(11, 8)))
    check('divider rewrites at 600 kHz keep the count (1, not back to 0)',
          counts, [1] * 5)
    qt.writel(tmr(11, 0), 0)
    # 3 MHz, a 1 us period: no drift from rounding each period to 333 ns
    qt.writel(TIMER + 0x30, 1 << 17)
    timer_cfg(qt, 12, 2, 7)
    qt.writel(TIMER + 0x20, 0)
    qt.step(10 * 1000 * 1000 + 334)
    check('3 MHz, period 3 ticks: 10 ms and 334 ns in, count 1',
          qt.readl(tmr(12, 8)), 1)
    qt.writel(tmr(12, 0), 5)                        # free run -> one shot
    qt.step(1000)
    check('switched to one shot mid-period: it ends there and stops',
          (qt.readl(tmr(12, 0)) & 1, qt.readl(tmr(12, 8))), (0, 2))
    qt.writel(TIMER + 0x10, 0xFFFFF)
    # The machine reset (the kernel's manual watchdog reset) restarts
    # timer 0 as the loader leaves it, and stops the rest.
    qt.writel(tmr(9, 4), 0xFFFF)
    qt.writel(tmr(9, 0), 1)
    qt.writel(WDT + 0x00, 0x5A960112)
    qt.writel(WDT + 0x00, 0x5A960113)
    qt.writel(WDT + 0x0C, 1)
    qt.step(1000)
    check('a machine reset: timer 0 free-running again, timer 9 stopped',
          (qt.readl(tmr(0, 0)), qt.readl(tmr(9, 0))), (3, 0))


# ---- nvt-crypto, nvt-hash, nvt-rsa -------------------------------------------

CRYPTO = 0xF0620000
HASH = 0xF0670000
RSA = 0xF06A0000
SPI_CRYPTO, SPI_HASH, SPI_RSA = 38, 28, 20
DESC, SRC, DST = 0x01000000, 0x01001000, 0x01002000


def crypto_dma(qt, cipher, op, data, key, iv=b'', decrypt=False, aad=None,
               get_s0=False, step=True, keymgr=False):
    """One na51089_crypto_start() request; returns the output, CV, S0
    and GHASH."""
    hdr = (int(decrypt) | cipher << 4 | op << 8 | int(keymgr) << 12 |
           int(get_s0) << 16)
    desc = bytearray(0x80 + 32 * 16)
    desc[0:len(key)] = key
    desc[0x20:0x20 + len(iv)] = iv
    if op == 4 and step:                    # CTR: counter step 1
        struct.pack_into('<I', desc, 0x3C if cipher >= 2 else 0x34, 1)
    struct.pack_into('<I', desc, 0x40, hdr)
    blk = 0
    if op == 5:                             # GCM: the AAD group first
        a = aad or b''
        qt.write(SRC + 0x800, a or b'\0')
        struct.pack_into('<IIII', desc, 0x80, SRC + 0x800, 0, len(a), 1)
        blk = 1
    qt.write(SRC, data)
    struct.pack_into('<IIII', desc, 0x80 + 16 * blk, SRC, DST, len(data), 1)
    qt.write(DESC, bytes(desc))
    qt.writel(CRYPTO + 0x00, 0x2)
    qt.writel(CRYPTO + 0x08, 0x10)
    qt.writel(CRYPTO + 0x0C, 0x10)
    qt.writel(CRYPTO + 0x50, DESC)
    qt.writel(CRYPTO + 0x04, 0x10)
    out = qt.read(DST, len(data))
    return (out, qt.read(DESC + 0x50, 16), qt.read(DESC + 0x60, 16),
            qt.read(DESC + 0x70, 16))


def test_crypto(qt):
    print('nvt-crypto')
    gic_enable(qt, SPI_CRYPTO)
    # PIO: FIPS-197 C.1, AES-128 of 00112233..ff
    key = bytes(range(16))
    pt = bytes.fromhex('00112233445566778899aabbccddeeff')
    for i in range(4):
        qt.writel(CRYPTO + 0x10 + 4 * i, struct.unpack_from('<I', key, 4 * i)[0])
        qt.writel(CRYPTO + 0x30 + 4 * i, struct.unpack_from('<I', pt, 4 * i)[0])
    qt.writel(CRYPTO + 0x00, 0x2 | 2 << 4)
    qt.writel(CRYPTO + 0x04, 1)
    out = b''.join(struct.pack('<I', qt.readl(CRYPTO + 0x40 + 4 * i))
                   for i in range(4))
    check('PIO AES-128 (FIPS-197 C.1)', out.hex(),
          '69c4e0d86a7b0430d8cdb78070b4c55a')
    check('PIO done in INT_STS bit 0, CTRL idle',
          (qt.readl(CRYPTO + 0x0C) & 1, qt.readl(CRYPTO + 0x04) & 1), (1, 0))
    qt.writel(CRYPTO + 0x0C, 1)

    k = bytes.fromhex('2b7e151628aed2a6abf7158809cf4f3c')
    p = bytes.fromhex('6bc1bee22e409f96e93d7e117393172a'
                      'ae2d8a571e03ac9c9eb76fac45af8e51')
    out, cv, _, _ = crypto_dma(qt, 2, 1, p, k, bytes(range(16)))
    check('DMA AES-128-CBC (SP 800-38A F.2.1)', out.hex(),
          '7649abac8119b246cee98e9b12e9197d5086cb9b507219ee95db113a917678b2')
    check('CV: the last cipher block, the next request\'s IV', cv, out[16:])
    check('DMA channel 0 done: INT_STS bit 4 and SPI 38',
          (qt.readl(CRYPTO + 0x0C) & 0x10, gic_pending(qt, SPI_CRYPTO)),
          (0x10, True))
    qt.writel(CRYPTO + 0x0C, 0x10)
    check('the write-back drops SPI 38', gic_pending(qt, SPI_CRYPTO), False)
    back, _, _, _ = crypto_dma(qt, 2, 1, out, k, bytes(range(16)), True)
    check('and decrypted back', back, p)

    # The same two blocks in two entries split 7 bytes in, each with its
    # own destination: the block across the split still encrypts.
    desc = bytearray(0x80 + 32 * 16)
    desc[0:16] = k
    desc[0x20:0x30] = bytes(range(16))
    struct.pack_into('<I', desc, 0x40, 2 << 4 | 1 << 8)
    struct.pack_into('<IIII', desc, 0x80, SRC, DST, 7, 0)
    struct.pack_into('<IIII', desc, 0x90, SRC + 0x100, DST + 0x100, 25, 1)
    qt.write(SRC, p[:7])
    qt.write(SRC + 0x100, p[7:])
    qt.write(DESC, bytes(desc))
    qt.writel(CRYPTO + 0x50, DESC)
    qt.writel(CRYPTO + 0x04, 0x10)
    check('AES-CBC, a block split across two entries',
          (qt.read(DST, 7) + qt.read(DST + 0x100, 25)).hex(),
          '7649abac8119b246cee98e9b12e9197d5086cb9b507219ee95db113a917678b2')
    qt.writel(CRYPTO + 0x0C, 0x10)

    ctr = bytes.fromhex('f0f1f2f3f4f5f6f7f8f9fafbfcfdfeff')
    out, cv, _, _ = crypto_dma(qt, 2, 4, p[:16] + p[16:21], k, ctr)
    check('AES-128-CTR (F.5.1), 21 bytes: a partial last block',
          out.hex(), '874d6191b620e3261bef6864990db6ce9806f66b79')
    check('CV: the counter after both blocks, carried across bytes',
          cv.hex(), 'f0f1f2f3f4f5f6f7f8f9fafbfcfdff01')

    # GCM test case 2 (McGrew & Viega): K, IV, P all zero
    out, _, s0, gh = crypto_dma(qt, 2, 5, bytes(16), bytes(16), bytes(12))
    check('AES-GCM: the ciphertext', out.hex(),
          '0388dace60b6a392f328c2b971b2fe78')
    check('tag = S0 ^ GHASH, as the driver forms it',
          bytes(a ^ b for a, b in zip(s0, gh)).hex(),
          'ab6e47d42cec13bdf53a67b21257bddf')
    # test case 4: a partial last block and associated data
    k4 = bytes.fromhex('feffe9928665731c6d6a8f9467308308')
    iv4 = bytes.fromhex('cafebabefacedbaddecaf888')
    p4 = bytes.fromhex('d9313225f88406e5a55909c5aff5269a86a7a9531534f7da'
                       '2e4c303d8a318a721c3c0c95956809532fcf0e2449a6b525'
                       'b16aedf5aa0de657ba637b39')
    a4 = bytes.fromhex('feedfacedeadbeeffeedfacedeadbeefabaddad2')
    out, _, s0, gh = crypto_dma(qt, 2, 5, p4, k4, iv4, aad=a4)
    check('AES-GCM test case 4: 60 bytes, 20 of AAD',
          (out[:8].hex(), bytes(a ^ b for a, b in zip(s0, gh)).hex()),
          ('42831ec2217774244b7221b784d0d49c'[:16],
           '5bc94fbc3221a5db94fae95ae7121a47'))
    back, _, s0, gh = crypto_dma(qt, 2, 5, out, k4, iv4, True, aad=a4)
    check('decrypting it: the plaintext and the same tag (GHASH over the input)',
          (back == p4, bytes(a ^ b for a, b in zip(s0, gh)).hex()),
          (True, '5bc94fbc3221a5db94fae95ae7121a47'))

    out, _, _, _ = crypto_dma(qt, 0, 0, bytes.fromhex('0123456789abcdef'),
                              bytes.fromhex('133457799bbcdff1'))
    check('DES-ECB (the textbook example)', out.hex(), '85e813540f0ab405')
    k3 = bytes.fromhex('0123456789abcdef23456789abcdef01456789abcdef0123')
    out, _, _, _ = crypto_dma(qt, 1, 0, b'The quic', k3)
    # openssl enc -des-ede3 -K <k3> -nopad
    check('3DES-EDE-ECB, three keys', out.hex(), '1ccf23869d09333e')
    # The key from the OTP key manager, not the descriptor: blank, so zero
    out, _, s0, _ = crypto_dma(qt, 2, 4, bytes(16), b'\x55' * 16, bytes(16),
                               get_s0=True, keymgr=True)
    check('key manager key (zero); "get S0": S0 = E(K, IV), the text '
          'from the next counter',
          (s0.hex(), out.hex()),
          ('66e94bd4ef8a2c3b884cfa59ca342b2e',
           '58e2fccefa7e3061367f1d57a4e7455a'))


def hash_run(qt, mode, data, cfg_extra, padlen=None, key=None):
    if key is not None:
        k = key.ljust(64, b'\0')
        for i in range(16):
            qt.writel(HASH + 0x10 + 4 * i, struct.unpack_from('<I', k, 4 * i)[0])
    qt.write(SRC, data or b'\0')
    qt.writel(HASH + 0x04, len(data) if padlen is None else padlen)
    qt.writel(HASH + 0x94, SRC)
    qt.writel(HASH + 0x9C, len(data))
    qt.writel(HASH + 0x0C, 1)
    qt.writel(HASH + 0x08, 1)
    qt.writel(HASH + 0x00, 0x2 | mode << 4 | 1 << 12 | cfg_extra)
    return b''.join(struct.pack('<I', qt.readl(HASH + 0x70 + 4 * i))
                    for i in range(8))


def test_hash(qt):
    print('nvt-hash')
    gic_enable(qt, SPI_HASH)
    d = hash_run(qt, 1, b'abc', 1 << 13)
    check('SHA-256("abc"), padded by the engine', d.hex(),
          'ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad')
    check('done: INT_STS bit 0 and SPI 28',
          (qt.readl(HASH + 0x0C) & 1, gic_pending(qt, SPI_HASH)), (1, True))
    qt.writel(HASH + 0x0C, 1)
    d = hash_run(qt, 0, b'abc', 1 << 13)
    check('SHA-1("abc")', d[:20].hex(),
          'a9993e364706816aba3e25717850c26c9cd0d89d')
    # two chunks: a whole block, then the rest from the IV registers
    msg = b'abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq' * 2
    mid = hash_run(qt, 1, msg[:64], 0)
    for i in range(8):
        qt.writel(HASH + 0x50 + 4 * i, struct.unpack_from('<I', mid, 4 * i)[0])
    d = hash_run(qt, 1, msg[64:], 1 << 8 | 1 << 13, padlen=len(msg))
    check('SHA-256 in two chunks, chained through the IV registers', d.hex(),
          hashlib.sha256(msg).hexdigest())
    d = hash_run(qt, 2, b'Hi There', 1 << 13 | 1 << 21 | 1 << 22,
                 key=b'\x0b' * 20)
    check('HMAC-SHA-1 (RFC 2202 case 1): ipad and opad by the engine',
          d[:20].hex(), 'b617318655057264e28bc0b6fb378c8ef146be00')
    d = hash_run(qt, 3, b'what do ya want for nothing?',
                 1 << 13 | 1 << 21 | 1 << 22, key=b'Jefe')
    check('HMAC-SHA-256 (RFC 4231 case 2)', d.hex(),
          '5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843')
    qt.writel(HASH + 0x0C, 1)
    qt.writel(HASH + 0x94, 0xE0000000)          # nothing there
    qt.writel(HASH + 0x9C, 64)
    qt.writel(HASH + 0x00, 0x2 | 1 << 4 | 1 << 12 | 1 << 13)
    check('a chunk it cannot read: done, and no digest left behind',
          (qt.readl(HASH + 0x0C) & 1, qt.readl(HASH + 0x70)), (1, 0))


def rsa_load(qt, port, value, words):
    qt.writel(RSA + port + 4, 0)
    for i in range(words):
        qt.writel(RSA + port, (value >> (32 * i)) & 0xFFFFFFFF)


def test_rsa(qt):
    print('nvt-rsa')
    gic_enable(qt, SPI_RSA)
    rng = random.Random(5)
    for width, bits in ((0, 256), (1, 512), (3, 2048)):
        n = rng.getrandbits(bits) | 1 << (bits - 1) | 1
        e = 65537 if bits < 2048 else rng.getrandbits(bits) % n
        m = rng.getrandbits(bits) % n
        words = 64                                  # what the driver writes
        rsa_load(qt, 0x20, m, words)
        rsa_load(qt, 0x10, n, words)
        rsa_load(qt, 0x18, e, words)
        qt.writel(RSA + 0x00, width << 1)
        qt.writel(RSA + 0x0C, 1)
        qt.writel(RSA + 0x08, 1)
        qt.writel(RSA + 0x04, 1)
        qt.writel(RSA + 0x24, 0)
        got = sum(qt.readl(RSA + 0x20) << (32 * i) for i in range(bits // 32))
        check('%d-bit m^e mod n through the SRAM ports' % bits, got == pow(m, e, n),
              True)
    check('done: INT_STS bit 0 and SPI 20',
          (qt.readl(RSA + 0x0C) & 1, gic_pending(qt, SPI_RSA)), (1, True))
    qt.writel(RSA + 0x0C, 1)
    check('the write-back drops SPI 20', gic_pending(qt, SPI_RSA), False)
    qt.writel(RSA + 0x00, 1 << 4 | 3 << 1)          # CRC32 of N
    qt.writel(RSA + 0x04, 1)
    check('a CRC32 key check (not modelled) never reports done',
          qt.readl(RSA + 0x0C) & 1, 0)


# ---- nvt-media: the HDAL engines ---------------------------------------------

SIE = 0xF0C00000
IME = 0xF0C40000
GRPH = 0xF0C80000
ISE = 0xF0C90000
H26X = 0xF0A10000
JPG = 0xF0A00000
EAC = 0xF0640000
DAI = 0xF0630000
LL = 0x01100000
FRAME_NS = 1000 * 1000 * 1000 // 30


def ll_upd(off, val, byte_en=0xF):
    return struct.pack('<Q', 4 << 61 | byte_en << 44 | off << 32 | val)


def ll_nxtll(addr):
    return struct.pack('<Q', 1 << 61 | addr << 8)


def test_media(qt):
    print('nvt-media')
    # SIE: a frame in three steps, single-mode outputs complete
    gic_enable(qt, 1)
    qt.writel(SIE + 0x08, 0x2008F)                  # VD, BP3, OUT0 end, CRPEND
    qt.writel(SIE + 0xA4, 0x70000000)               # three outputs, single
    qt.writel(SIE + 0x00, 0x6)                      # ACT_EN | LOAD
    check('SIE: LOAD clears itself, DMA idle reads set',
          qt.readl(SIE + 0x00) & 0x02000006, 0x02000004)
    qt.step(FRAME_NS // 3 + 1000)
    check('SIE frame start: VD and the window starts, SPI 1',
          (qt.readl(SIE + 0x0C), gic_pending(qt, 1)), (0x31, True))
    qt.writel(SIE + 0x0C, 0xFFFFFFFF)
    qt.step(FRAME_NS // 3)
    check('half way: the line break points', qt.readl(SIE + 0x0C), 0xE)
    qt.writel(SIE + 0x0C, 0xFFFFFFFF)
    qt.step(FRAME_NS // 3)
    check('frame end: the window ends and the DRAM outputs\' ends',
          qt.readl(SIE + 0x0C), 0x31F80)
    check('a single-mode output clears its enable once written',
          qt.readl(SIE + 0xA4), 0)
    qt.writel(SIE + 0x00, 0)
    qt.writel(SIE + 0x0C, 0xFFFFFFFF)
    qt.step(FRAME_NS)
    check('stopped: no more frames', qt.readl(SIE + 0x0C), 0)

    # IME: a linked list of two jobs; its updates set the enables
    gic_enable(qt, 6)
    second = LL + 0x100
    qt.write(LL, ll_upd(0x018, 0xA0000009) + ll_upd(0x100, 0xBEEF1234, 0x3) +
             ll_nxtll(second))
    qt.write(second, ll_upd(0x104, 0x5A5A5A5A) + struct.pack('<Q', 0))
    qt.writel(IME + 0x100, 0xFFFF0000)
    qt.writel(IME + 0x14, LL)
    qt.writel(IME + 0x00, 1 << 28)
    check('IME: the fire bit does not stay', qt.readl(IME + 0x00), 0)
    qt.step(1000 * 1000)
    check('job 1: its updates applied, bytes as enabled',
          (qt.readl(IME + 0x18), qt.readl(IME + 0x100)),
          (0xA0000009, 0xFFFF1234))
    check('frame start / end and job end in status, SPI 6',
          (qt.readl(IME + 0x1C), gic_pending(qt, 6)), (0xA0000008, True))
    qt.writel(IME + 0x1C, 0xFFFFFFFF)
    check('status written back: SPI 6 drops', gic_pending(qt, 6), False)
    qt.step(1000 * 1000)
    check('job 2, the last: list end too',
          (qt.readl(IME + 0x104), qt.readl(IME + 0x1C)),
          (0x5A5A5A5A, 0xA0000009))
    qt.writel(IME + 0x1C, 0xFFFFFFFF)

    # 2D graphics: list end without DMA idle (an abort's); single jobs
    gic_enable(qt, 18)
    qt.write(LL, ll_upd(0x008, 0x16) + struct.pack('<Q', 0))
    qt.writel(GRPH + 0xD0, LL)
    qt.writel(GRPH + 0x00, 1 << 28)
    qt.step(1000 * 1000)
    check('graphics list: list end only, SPI 18',
          (qt.readl(GRPH + 0x0C), gic_pending(qt, 18)), (0x2, True))
    qt.writel(GRPH + 0x0C, 0xFF)
    qt.writel(GRPH + 0x00, 0x2)
    check('software reset takes effect at once', qt.readl(GRPH + 0x00), 0)
    qt.writel(GRPH + 0x08, 0x1)
    qt.writel(GRPH + 0x00, 0x1)
    qt.step(1000 * 1000)
    check('a single job: done in status bit 0, its trigger dropped',
          (qt.readl(GRPH + 0x0C), qt.readl(GRPH + 0x00)), (0x1, 0))
    qt.writel(GRPH + 0x0C, 0xFF)

    # ISE: list end and frame end
    qt.write(LL, struct.pack('<Q', 0))
    qt.writel(ISE + 0x2C, LL)
    qt.writel(ISE + 0x00, 1 << 28)
    qt.step(1000 * 1000)
    check('ISE list: frame end and list end', qt.readl(ISE + 0x0C),
          0x80000001)

    # H.26x: INT_FLAG write 1 to clear, reset, a picture
    gic_enable(qt, 16)
    qt.writel(H26X + 0x004, 0x01101711)
    check('H.26x: INT_FLAG clears by writing ones', qt.readl(H26X + 0x004), 0)
    qt.writel(H26X + 0x000, 0x10)
    check('software reset: its finish flag', qt.readl(H26X + 0x004),
          0x10000000)
    qt.writel(H26X + 0x004, 0xFFFFFFFF)
    qt.writel(H26X + 0x070, DST)
    qt.writel(H26X + 0x07C, 0x10000)
    qt.writel(H26X + 0x01C, 0x1)
    qt.writel(H26X + 0x000, 0x100)
    qt.step(1000 * 1000)
    check('a picture: finish flag and SPI 16, start dropped',
          (qt.readl(H26X + 0x004), gic_pending(qt, 16),
           qt.readl(H26X + 0x000)), (1, True, 0))
    nal = qt.read(DST, 64)
    check('BS_LEN 64, a filler NAL unit in the buffer',
          (qt.readl(H26X + 0x268), nal[:6].hex(), nal[63]),
          (64, '000000014c01', 0x80))
    qt.writel(H26X + 0x004, 0xFFFFFFFF)
    qt.write(DST, b'\x55' * 8)
    qt.writel(H26X + 0x07C, 0)
    qt.writel(H26X + 0x000, 0x100)
    qt.step(1000 * 1000)
    check('no bitstream buffer: buffer full (bit 12), not finish; BS_LEN 0, '
          'nothing written',
          (qt.readl(H26X + 0x004) & 0x1001, qt.readl(H26X + 0x268),
           qt.read(DST, 8)), (0x1000, 0, b'\x55' * 8))
    qt.writel(H26X + 0x004, 0xFFFFFFFF)

    # JPEG: reset, DMA idle, a grey 4-MCU picture
    gic_enable(qt, 17)
    qt.writel(JPG + 0x00, 0x8)
    check('JPEG: reset clears itself, DMA idle reads set',
          qt.readl(JPG + 0x00), 0x20)
    qt.writel(JPG + 0x2C, 3)                        # four MCUs, minus one
    qt.writel(JPG + 0x40, DST)
    qt.writel(JPG + 0x44, 0x1000)
    qt.writel(JPG + 0x18, 1)
    qt.writel(JPG + 0x00, 1)
    qt.step(1000 * 1000)
    check('frame end, SPI 17, act dropped',
          (qt.readl(JPG + 0x1C), gic_pending(qt, 17),
           qt.readl(JPG + 0x00) & 1), (1, True, 0))
    check('no picture to read: flat grey, DC 0 / EOB per block, 4 bytes '
          'per MCU, then EOI',
          (qt.readl(JPG + 0x4C), qt.read(DST, 18).hex()),
          (18, '28a28a00' * 4 + 'ffd9'))
    qt.writel(JPG + 0x1C, 1)



AUD_A, AUD_B = 0x01600000, 0x01601000


def test_audio(qt, wav):
    print('nvt-audio')
    # EAC: strobes the driver waits on
    qt.writel(EAC + 0x04, 1)
    qt.writel(EAC + 0x10, 0x17000)
    check('EAC: LOAD and the DC-cancel load clear themselves',
          (qt.readl(EAC + 0x04), qt.readl(EAC + 0x10)), (0, 0x15000))
    qt.writel(EAC + 0x00, 3)                        # ADC and DAC on
    qt.writel(EAC + 0x20, 0x73730E0E)               # ADC gains 0 dB
    qt.writel(EAC + 0xAC, 0xFFFF)                   # DAC gain 0 dB

    # capture: 16-bit stereo, 1 KiB buffers, 48 kHz (192000 B/s)
    gic_enable(qt, 15)
    qt.write(AUD_A, b'\xAA' * 1024)
    qt.write(AUD_B, b'\xAA' * 1024)
    qt.writel(DAI + 0x14, 0x0101)
    qt.writel(DAI + 0x48, AUD_A)
    qt.writel(DAI + 0x68, 256)                      # words
    qt.writel(DAI + 0x20, 0x40)
    qt.writel(DAI + 0x00, 0x41)
    check('RX DMA on takes the buffer (DMA loaded), SPI 15',
          (qt.readl(DAI + 0x28), gic_pending(qt, 15)), (0x40, True))
    qt.writel(DAI + 0x28, 0xFFFFFFFF)
    qt.writel(DAI + 0x48, AUD_B)                    # queue the next
    qt.writel(DAI + 0x20, 0x10C00C)
    qt.writel(DAI + 0x00, 0x4041)
    qt.step(3 * 1000 * 1000)
    cur = qt.readl(DAI + 0x88)
    check('3 ms in: the current address moves through the first buffer',
          (AUD_A < cur < AUD_A + 1024, qt.readl(DAI + 0x28) & 4), (True, 0))
    qt.step(3 * 1000 * 1000)
    check('1 KiB at 192000 B/s: buffer done, into the queued one',
          (qt.readl(DAI + 0x28) & 4, AUD_B <= qt.readl(DAI + 0x88) <
           AUD_B + 1024), (4, True))
    fr = struct.unpack('<8h', qt.read(AUD_A, 16))
    want = [round(16384 * math.sin(2 * math.pi * f * n / 48000))
            for n in range(4) for f in (1000, 1500)]
    check('the first buffer holds the tone: 1 kHz left, 1.5 kHz right',
          all(abs(a - b) <= 1 for a, b in zip(fr, want)), True)
    qt.writel(DAI + 0x28, 0xFFFFFFFF)
    qt.writel(DAI + 0x00, 0x41)
    check('RX channel off: stopped', qt.readl(DAI + 0x28) & 0x400, 0x400)
    qt.writel(DAI + 0x00, 0x1)
    qt.writel(DAI + 0x28, 0xFFFFFFFF)

    # the ADC off: silence
    qt.writel(EAC + 0x00, 2)
    qt.write(AUD_A, b'\xAA' * 1024)
    qt.writel(DAI + 0x48, AUD_A)
    qt.writel(DAI + 0x00, 0x4041)
    qt.step(6 * 1000 * 1000)
    check('with the ADC disabled the capture is silence',
          qt.read(AUD_A, 1024), bytes(1024))
    qt.writel(DAI + 0x00, 0x1)
    qt.writel(DAI + 0x28, 0xFFFFFFFF)
    qt.writel(EAC + 0x00, 3)

    # the rate is the CG's: 16 kHz is eacdac / 21, DAI / 4
    qt.writel(CG + 0x38, 0x14030000)
    qt.writel(DAI + 0x48, AUD_A)
    qt.writel(DAI + 0x00, 0x4041)
    qt.step(10 * 1000 * 1000)
    early = qt.readl(DAI + 0x28) & 4
    qt.step(7 * 1000 * 1000)
    check('at 16 kHz a 1 KiB buffer takes 16 ms, not 5.3',
          (early, qt.readl(DAI + 0x28) & 4), (0, 4))
    qt.writel(DAI + 0x00, 0x1)
    qt.writel(DAI + 0x28, 0xFFFFFFFF)
    qt.writel(CG + 0x38, 0x1B000100)                # 48 kHz again

    # the DAI's global enable gates the DMAs too
    qt.writel(DAI + 0x48, AUD_A)
    qt.writel(DAI + 0x00, 0x4040)                   # DAIEN off
    qt.step(10 * 1000 * 1000)
    check('with DAIEN clear nothing moves', qt.readl(DAI + 0x28) & 4, 0)
    qt.writel(DAI + 0x00, 0x0)
    qt.writel(DAI + 0x28, 0xFFFFFFFF)

    # a rate change under a running stream takes effect within a tick
    qt.writel(DAI + 0x48, AUD_A)
    qt.writel(DAI + 0x00, 0x4041)                   # 48 kHz: 5.3 ms a buffer
    qt.writel(CG + 0x38, 0x14030000)                # now 16 kHz: 16 ms
    qt.step(6 * 1000 * 1000)
    qt.writel(DAI + 0x28, 0xFFFFFFFF)               # the first buffer, at 48k
    qt.step(10 * 1000 * 1000)
    early = qt.readl(DAI + 0x28) & 4
    qt.step(8 * 1000 * 1000)
    check('the CG dividers changing mid-stream change its rate',
          (early, qt.readl(DAI + 0x28) & 4), (0, 4))
    qt.writel(DAI + 0x00, 0x1)
    qt.writel(DAI + 0x28, 0xFFFFFFFF)
    qt.writel(CG + 0x38, 0x1B000100)

    # playback: 1 kHz, 16-bit stereo, to the wav audiodev
    tone = b''.join(struct.pack('<2h', *(
        [round(16384 * math.sin(2 * math.pi * 1000 * n / 48000))] * 2))
        for n in range(256))
    qt.write(AUD_A, tone)
    qt.writel(DAI + 0x10, 0x0101)
    qt.writel(DAI + 0x40, AUD_A)
    qt.writel(DAI + 0x60, 256)
    qt.writel(DAI + 0x20, 0x10)
    qt.writel(DAI + 0x00, 0x11)
    check('TX1 DMA on: loaded, from 0x40 / 0x60',
          qt.readl(DAI + 0x28) & 0x10, 0x10)
    qt.writel(DAI + 0x28, 0xFFFFFFFF)
    qt.writel(DAI + 0x20, 0x1001)
    qt.writel(DAI + 0x00, 0x1011)
    for i in range(40):                             # 200 ms, the buffer looping
        qt.step(5 * 1000 * 1000)
    check('TX1 buffers complete', qt.readl(DAI + 0x28) & 1, 1)
    qt.writel(DAI + 0x20, 0x1101)
    qt.writel(DAI + 0x00, 0x11)
    check('TX1 channel off: stopped (what the driver waits on)',
          qt.readl(DAI + 0x28) & 0x100, 0x100)
    qt.writel(DAI + 0x00, 0x1)
    qt.close(graceful=True)
    data = open(wav, 'rb').read()[44:]
    pcm = struct.unpack('<%dh' % (len(data) // 4 * 2),
                        data[:len(data) // 4 * 4])
    left = pcm[0::2]
    loud = [i for i, v in enumerate(left) if abs(v) > 4000]
    hz = 0
    if loud:
        part = left[loud[0]:loud[-1]]
        cross = sum(1 for a, b in zip(part, part[1:]) if a < 0 <= b)
        hz = cross * 48000 / max(len(part), 1)
    check('the wav audiodev plays the 1 kHz tone at full level',
          (max((abs(v) for v in left), default=0) > 15000,
           950 < hz < 1050), (True, True))


IDE = 0xF0800000
DISP_Y, DISP_UV, DISP_OSD = 0x01700000, 0x01720000, 0x01740000


def test_display(qt, mon):
    print('nvt-ide')
    gic_enable(qt, 48)
    check('DMA idle while the engine is off', qt.readl(IDE) & 4, 4)
    # 320x240 out of a parallel panel (device 9): no serial-RGB squeeze
    qt.writel(IDE + 0x0D0, 319 << 12)
    qt.writel(IDE + 0x0D8, 239 << 12)
    qt.writel(IDE + 0x0BC, 0x808010)                # background black
    # video 1: NV12 320x240, the left half red, the right half blue
    red, blue = (81, 90, 240), (41, 240, 110)
    qt.write(DISP_Y, bytes((red if x < 160 else blue)[0]
                           for y in range(240) for x in range(320)))
    qt.write(DISP_UV, bytes(v for y in range(120) for x in range(0, 320, 2)
                            for v in (red if x < 160 else blue)[1:]))
    qt.writel(IDE + 0xD00, DISP_Y)
    qt.writel(IDE + 0xD10, DISP_UV)
    qt.writel(IDE + 0x028, 240 << 16 | 320)
    qt.writel(IDE + 0x02C, 80)                      # words
    qt.writel(IDE + 0x0A8, 10 << 28 | 239 << 16 | 319)
    qt.writel(IDE + 0x0AC, 0)
    # OSD 1: a 32x32 ARGB4444 white box at (100, 100), global alpha 0x80
    qt.write(DISP_OSD, struct.pack('<H', 0xFFFF) * 32 * 32)
    qt.writel(IDE + 0x05C, DISP_OSD)
    qt.writel(IDE + 0x060, 32 << 16 | 32)
    qt.writel(IDE + 0x064, 16)
    qt.writel(IDE + 0x090, 12 << 28 | 31 << 16 | 31)
    qt.writel(IDE + 0x094, 100 << 16 | 100)
    qt.writel(IDE + 0x1B4, 0x80 << 24 | 1 << 4)
    qt.writel(IDE + 0x000, 9 << 7 | 1 << 27 | 1 << 3 | 1 << 1)
    check('the engine on: DMA busy', qt.readl(IDE) & 4, 0)
    qt.writel(IDE + 0x0FC, 0x80)                    # frame end enabled
    qt.writel(IDE + 0x000, qt.readl(IDE) | 1 << 28) # load
    check('load pending until the frame', qt.readl(IDE) >> 28 & 1, 1)
    qt.step(20 * 1000 * 1000)
    check('at the frame: load clear, frame end (bit 23), SPI 48',
          (qt.readl(IDE) >> 28 & 1, qt.readl(IDE + 0x0FC) >> 23 & 1,
           gic_pending(qt, 48)), (0, 1, True))
    qt.writel(IDE + 0x0FC, 0x80 | 1 << 23)
    check('frame end is write 1 to clear', (qt.readl(IDE + 0x0FC) >> 23 & 1,
          gic_pending(qt, 48)), (0, False))
    ppm = os.path.join(os.path.dirname(mon), 'ide.ppm')
    c = socket.socket(socket.AF_UNIX)
    c.connect(mon)
    c.sendall(('screendump %s\n' % ppm).encode())
    for i in range(50):
        if os.path.exists(ppm) and os.path.getsize(ppm) >= 320 * 240 * 3:
            break
        time.sleep(0.1)
    c.close()
    data = open(ppm, 'rb').read()
    hdr = data.split(b'\n', 3)
    px = hdr[3]
    def pixel(x, y):
        return tuple(px[(y * 320 + x) * 3:(y * 320 + x) * 3 + 3])
    check('screendump: 320x240', hdr[1], b'320 240')
    left, right, box = pixel(40, 40), pixel(280, 40), pixel(110, 110)
    check('video 1 scanned out: red left, blue right',
          (left[0] > 200 and left[2] < 60, right[2] > 200 and right[0] < 60),
          (True, True))
    check('OSD 1 over it at half alpha: a light red box',
          (180 < box[0], 100 < box[1] < 160, 100 < box[2] < 160),
          (True, True, True))


def test_display_blink(qt):
    print('nvt-ide: the blink counts (cnt_set)')
    v1, v2 = IDE + 0x18C, IDE + 0x1A0
    qt.writel(IDE + 0x000, 0)
    qt.writel(v1, 5 << 8 | 1 << 3)
    qt.writel(v2, 6 << 8 | 1 << 3)
    check('engine off: cnt_set clears at once, the counts stay',
          (qt.readl(v1), qt.readl(v2)), (5 << 8, 6 << 8))
    qt.writel(IDE + 0x000, 1 << 27)
    qt.writel(v1, 7 << 8 | 1 << 3)
    qt.writel(v2, 8 << 8 | 1 << 3)
    check('engine on: pending until the frame',
          (qt.readl(v1), qt.readl(v2)), (7 << 8 | 8, 8 << 8 | 8))
    qt.step(20 * 1000 * 1000)
    check('clear at the frame, as ide_isr() spins for',
          (qt.readl(IDE + 0x0FC) >> 23 & 1, qt.readl(v1), qt.readl(v2)),
          (1, 7 << 8, 8 << 8))
    qt.writel(v1, 9 << 8 | 1 << 3)
    qt.writel(IDE + 0x000, 0)
    check('turned off with one pending: clear', qt.readl(v1), 9 << 8)


DSI = 0xF0840000


def test_dsi(qt):
    print('nvt-dsi')
    gic_enable(qt, 50)
    qt.writel(DSI + 0x80, 0x1F0FFFF3)               # the driver's enables
    # an LP data byte on lane 0: the trigger clears, escape done (25)
    qt.writel(DSI + 0x28, 0x05)
    qt.writel(DSI + 0x00, 1 << 1 | 1 << 4)
    check('escape trigger: done at once', qt.readl(DSI) & 1 << 4, 0)
    qt.step(10 * 1000)
    check('lane 0 escape done (bit 25), SPI 50',
          (qt.readl(DSI + 0x84) >> 25 & 1, gic_pending(qt, 50)), (1, True))
    qt.writel(DSI + 0x84, 1 << 25)
    check('status is write 1 to clear', (qt.readl(DSI + 0x84),
                                         gic_pending(qt, 50)), (0, False))
    # clock lane ULPS
    qt.writel(DSI + 0x00, 1 << 1 | 1 << 9)
    qt.step(10 * 1000)
    check('ULPS trigger: clears, ULPS done (bit 24)',
          (qt.readl(DSI) >> 9 & 1, qt.readl(DSI + 0x84) >> 24 & 1), (0, 1))
    qt.writel(DSI + 0x84, 0xFFFFFFFF)
    # manual mode: TX sends the commands and drops
    qt.writel(DSI + 0x04, 0)
    qt.writel(DSI + 0x00, 1 << 1 | 1)
    qt.step(10 * 1000)
    check('manual TX: TX on clears, TX done (bit 0)',
          (qt.readl(DSI) & 1, qt.readl(DSI + 0x84) & 1), (0, 1))
    qt.writel(DSI + 0x84, 0xFFFFFFFF)
    # automatic mode 2: frames until TX goes off
    qt.writel(DSI + 0x04, 2)
    qt.writel(DSI + 0x00, 1 << 1 | 1)
    qt.step(20 * 1000 * 1000)
    check('auto mode: TX stays on, frame end (bit 1) each frame',
          (qt.readl(DSI) & 1, qt.readl(DSI + 0x84) >> 1 & 1), (1, 1))
    qt.writel(DSI + 0x84, 0xFFFFFFFF)
    qt.writel(DSI + 0x00, 1 << 1)
    qt.step(10 * 1000)
    check('TX off: TX done', qt.readl(DSI + 0x84) & 1, 1)
    qt.step(40 * 1000 * 1000)
    check('and no more frames', qt.readl(DSI + 0x84) >> 1 & 1, 0)


NUE, NUE2, CNN = 0xF0C60000, 0xF0D50000, 0xF0CB0000
AI_IN, AI_W, AI_OUT, AI_LL = 0x01800000, 0x01810000, 0x01820000, 0x01830000


def ai_settle(qt, addr, mask, tries=500):
    """Step the clock until an AI engine's status has a bit of mask: the
    engines compute on a worker thread, done when the work comes back."""
    for _ in range(tries):
        qt.step(1000 * 1000)
        if qt.readl(addr) & mask:
            return
        time.sleep(0.005)


def test_ai(qt):
    print('AI engines (NUE / NUE2 / CNN)')
    gic_enable(qt, 14)
    check('idle (bit 15) on all three',
          [qt.readl(b + o) >> 15 & 1 for b, o in
           ((NUE, 0x1AC), (NUE2, 0x098), (CNN, 0x1FC))], [1, 1, 1])
    # NUE, fully connected: 8 inputs (s8), 3 rows of weights, s32 out
    x = [3, -2, 5, 0, 7, -8, 1, 4]
    w = [[1, 2, 3, 4, 5, 6, 7, 8], [-1, 0, 1, 0, -1, 0, 1, 0],
         [2, 2, 2, 2, -3, -3, -3, -3]]
    qt.write(AI_IN, bytes(v & 0xFF for v in x))
    qt.write(AI_W, bytes(v & 0xFF for r in w for v in r))
    qt.writel(NUE + 0x004, 0x110)                   # SVM, signed s8
    qt.writel(NUE + 0x008, 0x200350)                # dot, path 3 (s32), 8-bit w
    qt.writel(NUE + 0x00C, AI_IN)
    qt.writel(NUE + 0x014, AI_W)
    qt.writel(NUE + 0x02C, AI_OUT)
    qt.writel(NUE + 0x040, 3 << 16 | 8)
    qt.writel(NUE + 0x044, 8 << 16 | 1)
    qt.writel(NUE + 0x048, 1 << 16 | 1)
    qt.writel(NUE + 0x04C, 3 << 16 | 1)             # gain 1, >> 3
    qt.writel(NUE + 0x050, 5 << 24 | 7)             # each product >> 5, + 7
    qt.writel(NUE + 0x038, 1)
    qt.writel(NUE + 0x000, 2)
    ai_settle(qt, NUE + 0x03C, 1)
    want = [(sum((a * 256 * b) >> 5 for a, b in zip(x, r)) >> 3) + 7
            for r in w]
    check('NUE FC: frame end and SPI 14, START dropped',
          (qt.readl(NUE + 0x03C) & 1, gic_pending(qt, 14),
           qt.readl(NUE) & 2), (1, True, 0))
    check('NUE FC: each row\'s dot product, shifted, offset (s32)',
          list(struct.unpack('<3i', qt.read(AI_OUT, 12))), want)
    qt.writel(NUE + 0x03C, 0xFFFFFFFF)
    check('status is write 1 to clear', gic_pending(qt, 14), False)
    # the same job from a list, fired by its last update and writing over
    # its own input: run twice, it would compute from its own results
    def upd(off, val, flags=0):
        return struct.pack('<Q', 8 << 60 | flags | 0xF << 44 | off << 32 | val)
    qt.write(AI_LL, upd(0x02C, AI_IN, 1 << 60) + struct.pack('<Q', 0))
    qt.writel(NUE + 0x024, AI_LL)
    qt.writel(NUE + 0x038, 0x500)
    qt.writel(NUE + 0x000, 1 << 28)
    ai_settle(qt, NUE + 0x03C, 0x100)
    check('NUE list: the fired job runs once, then the list ends',
          (list(struct.unpack('<3i', qt.read(AI_IN, 12))),
           qt.readl(NUE + 0x03C) & 0x500), (want, 0x500))
    qt.writel(NUE + 0x03C, 0xFFFFFFFF)
    # NUE2: 4x2 NV12 grey / white to RGB, scaled to 2x2, DC mean 16
    qt.write(AI_IN, bytes([128, 128, 255, 255, 128, 128, 255, 255]))
    qt.write(AI_IN + 0x100, bytes([128, 128, 128, 128]))
    qt.writel(NUE2 + 0x004, 0x3)                    # YUV to RGB, DC mean
    qt.writel(NUE2 + 0x008, AI_IN)
    qt.writel(NUE2 + 0x00C, AI_IN + 0x100)
    for c in range(3):
        qt.writel(NUE2 + 0x018 + 4 * c, AI_OUT + 0x100 * c)
        qt.writel(NUE2 + 0x030 + 4 * c, 2)
    qt.writel(NUE2 + 0x024, 4)
    qt.writel(NUE2 + 0x028, 4)
    qt.writel(NUE2 + 0x044, 2 << 16 | 4)
    qt.writel(NUE2 + 0x058, 2 << 16 | 2)
    qt.writel(NUE2 + 0x060, 0x101010)
    qt.writel(NUE2 + 0x07C, 1 << 12)                # mean scale 1, shift 0
    qt.writel(NUE2 + 0x000, 2)
    ai_settle(qt, NUE2 + 0x040, 1)
    check('NUE2: grey and white, scaled 4 to 2 columns (corners), less 16',
          [list(qt.read(AI_OUT + 0x100 * c, 2)) for c in range(3)],
          [[112, 239]] * 3)
    check('NUE2: frame end', qt.readl(NUE2 + 0x040) & 1, 1)
    qt.writel(NUE2 + 0x040, 0xFFFFFFFF)
    # CNN: a list of two jobs, each ending in a firing update (bit 60);
    # a bit-59 update adds the list base
    qt.writel(CNN + 0x204, 0x10000000)              # list base
    qt.write(AI_LL, upd(0x010, 0x1234, 1 << 59) + upd(0x0C0, 0, 1 << 60) +
             upd(0x014, 0x5678) + upd(0x0C0, 0, 1 << 60) +
             struct.pack('<Q', 0))
    qt.writel(CNN + 0x040, AI_LL)
    qt.writel(CNN + 0x008, 0x500)
    qt.writel(CNN + 0x000, 1 << 28)
    ai_settle(qt, CNN + 0x00C, 0x100)
    check('CNN list: both jobs, job end (bit 10) and list end (bit 8)',
          (qt.readl(CNN + 0x00C) & 0x500, qt.readl(CNN + 0x014)),
          (0x500, 0x5678))
    check('a bit-59 update adds the list base', qt.readl(CNN + 0x010),
          0x10001234)



def pack12(vals):
    """12-bit two's-complement values as an LSB-first bit stream."""
    bits = 0
    for i, v in enumerate(vals):
        bits |= (v & 0xFFF) << (12 * i)
    return bits.to_bytes((12 * len(vals) + 7) // 8 + 1, 'little')


def cnn_rshr(v, sh):
    """The CNN's right shift, rounding half away from zero."""
    if not sh:
        return v
    r = (abs(v) + (1 << (sh - 1))) >> sh
    return -r if v < 0 else r


def test_ai_compute(qt):
    print('AI engines: a CNN layer, pooling, NUE FC with rho')
    rnd = random.Random(98566)
    # CNN: a 3x3 conv of a 5x4x2 s8 map into 2 sets, all sides padded,
    # then BN, ReLU and out0 (s8)
    W, H, C, S = 5, 4, 2, 2
    x = [[[rnd.randint(-100, 100) for _ in range(W)] for _ in range(H)]
         for _ in range(C)]
    w = [[[[rnd.randint(-300, 300) for _ in range(3)] for _ in range(3)]
          for _ in range(C)] for _ in range(S)]
    bn = [(600, -20, 30), (400, 15, -40)]              # alpha, mean, beta
    qt.write(AI_IN, bytes(v & 0xFF for c in x for r in c for v in r))
    qt.write(AI_W, pack12([v for st in w for c in st for r in c for v in r]))
    qt.write(AI_W + 0x1000, b''.join(
        struct.pack('<Q', a | (m & 0xFFF) << 24 | (b & 0xFFF) << 36)
        for a, m, b in bn))
    regs = {0x004: 0x1300, 0x010: AI_IN, 0x020: W, 0x024: W * H,
            0x030: AI_W, 0x038: AI_W + 0x1000, 0x044: AI_OUT,
            0x04C: W, 0x050: W * H, 0x05C: W | H << 12, 0x060: C,
            0x064: 0x150, 0x068: 3 | S << 8, 0x06C: 0xF,
            0x078: 1 | 2 << 8 | 10 << 21,                  # mean <<1, beta <<2
            0x0AC: 3 << 12 | 4 << 4, 0x0B0: 1 << 12,       # x3 >>4, x1
            0x0B4: 255 << 12 | 7 << 4, 0x008: 1}
    for off, val in regs.items():
        qt.writel(CNN + off, val)
    qt.writel(CNN + 0x000, 2)
    ai_settle(qt, CNN + 0x00C, 1)
    want = []
    for st in range(S):
        a, m, b = bn[st]
        for oy in range(H):
            for ox in range(W):
                acc = sum(w[st][c][ky][kx] * x[c][oy + ky - 1][ox + kx - 1]
                          for c in range(C) for ky in range(3)
                          for kx in range(3)
                          if 0 <= oy + ky - 1 < H and 0 <= ox + kx - 1 < W)
                v = cnn_rshr(acc * 3, 4)
                v = cnn_rshr((v - (m << 1)) * a, 10) + (b << 2)
                v = max(min(v, 32767), 0)                  # 16 bits, ReLU
                want.append(max(min(cnn_rshr(v * 255, 7 + 8), 127), -128))
    check('CNN 3x3 conv, BN, ReLU: out0 (s8), and frame end',
          (list(struct.unpack('<%db' % (S * H * W),
                              qt.read(AI_OUT, S * H * W))),
           qt.readl(CNN + 0x00C) & 1), (want, 1))
    qt.writel(CNN + 0x00C, 0xFFFFFFFF)
    # the same layer with every scale at its largest, shifted left 31:
    # the stages saturate (positive out, ReLU's zeros stay)
    for off in (0x0AC, 0x0B0, 0x0B4):
        qt.writel(CNN + off, 0xFFFF << 12 | 31 << 4 | 1)
    qt.writel(CNN + 0x000, 2)
    ai_settle(qt, CNN + 0x00C, 1)
    got = list(struct.unpack('<%db' % (S * H * W), qt.read(AI_OUT, S * H * W)))
    check('CNN scales at their largest saturate, not wrap',
          sorted(set(got)) in ([0, 127], [127], [0]), True)
    qt.writel(CNN + 0x00C, 0xFFFFFFFF)
    # pooling alone: 3x3 max, stride 2, ceil, of a 5x5 u8 map (out1)
    px = [rnd.randint(0, 255) for _ in range(25)]
    qt.write(AI_IN, bytes(px))
    for off, val in {0x004: 0x400, 0x020: 5, 0x024: 25, 0x048: AI_OUT,
                     0x054: 2, 0x058: 4, 0x05C: 5 | 5 << 12, 0x060: 1,
                     0x064: 0x2000, 0x098: 0x110, 0x09C: 0,
                     0x0B8: 1 << 12, 0x0BC: 1 << 12}.items():
        qt.writel(CNN + off, val)
    qt.writel(CNN + 0x000, 2)
    ai_settle(qt, CNN + 0x00C, 1)
    want = [max(px[(y + dy) * 5 + x + dx] for dy in range(3)
                for dx in range(3)) for y in (0, 2) for x in (0, 2)]
    check('CNN 3x3/2 max pooling (out1, u8)', list(qt.read(AI_OUT, 4)), want)
    qt.writel(CNN + 0x00C, 0xFFFFFFFF)
    # global average of three 4x4 maps: sum * 64 >> 10
    px = [rnd.randint(0, 255) for _ in range(48)]
    qt.write(AI_IN, bytes(px))
    for off, val in {0x004: 0x420, 0x05C: 4 | 4 << 12, 0x060: 3,
                     0x020: 4, 0x024: 16, 0x054: 1, 0x058: 1,
                     0x098: 1, 0x09C: 64 << 8}.items():
        qt.writel(CNN + off, val)
    qt.writel(CNN + 0x000, 2)
    ai_settle(qt, CNN + 0x00C, 1)
    check('CNN global average pooling',
          list(qt.read(AI_OUT, 3)),
          [cnn_rshr(sum(px[16 * c:16 * c + 16]) * 64, 10) for c in range(3)])
    qt.writel(CNN + 0x00C, 0xFFFFFFFF)
    # NUE, output path 0: u8 inputs (x 16) by 12-bit weights, per-product
    # >> 8, x 3 >> 2, >> rho_fmt 6, less a 12-bit rho per row, s16 out
    xv = [rnd.randint(0, 255) for _ in range(4)]
    wv = [[rnd.randint(-2048, 2047) for _ in range(4)] for _ in range(3)]
    rho = [rnd.randint(-500, 500) for _ in range(3)]
    qt.write(AI_IN, bytes(xv))
    qt.write(AI_W, pack12([v for r in wv for v in r]))
    qt.write(AI_W + 0x100, pack12(rho))
    for off, val in {0x004: 0x00010100, 0x008: 0x50, 0x00C: AI_IN,
                     0x014: AI_W, 0x01C: AI_W + 0x100, 0x02C: AI_OUT,
                     0x040: 4 | 3 << 16, 0x048: 1, 0x04C: 3 | 2 << 16,
                     0x050: 8 << 24, 0x054: 0, 0x058: 3 << 16,
                     0x038: 1}.items():
        qt.writel(NUE + off, val)
    qt.writel(NUE + 0x000, 2)
    ai_settle(qt, NUE + 0x03C, 1)
    want = [max(min(((sum((16 * xv[k] * wv[j][k]) >> 8 for k in range(4))
                      * 3 >> 2) >> 6) - rho[j], 32767), -32768)
            for j in range(3)]
    check('NUE FC path 0: 12-bit weights, rho, s16 out',
          list(struct.unpack('<3h', qt.read(AI_OUT, 6))), want)
    qt.writel(NUE + 0x03C, 0xFFFFFFFF)
    # rows of an odd length: the next row starts mid-byte
    wv = [[rnd.randint(-2048, 2047) for _ in range(3)] for _ in range(3)]
    qt.write(AI_W, pack12([v for r in wv for v in r]))
    qt.writel(NUE + 0x040, 3 | 3 << 16)
    qt.writel(NUE + 0x000, 2)
    ai_settle(qt, NUE + 0x03C, 1)
    want = [max(min(((sum((16 * xv[k] * wv[j][k]) >> 8 for k in range(3))
                      * 3 >> 2) >> 6) - rho[j], 32767), -32768)
            for j in range(3)]
    check('NUE FC: 12-bit rows of 3, the second from mid-byte',
          list(struct.unpack('<3h', qt.read(AI_OUT, 6))), want)
    qt.writel(NUE + 0x03C, 0xFFFFFFFF)
    # NUE2: mean scale 0 is no scale-shift, not a scale of nought
    qt.write(AI_IN, bytes([128, 128, 255, 255, 128, 128, 255, 255]))
    qt.write(AI_IN + 0x100, bytes([128, 128, 128, 128]))
    qt.writel(NUE2 + 0x07C, 0)
    qt.writel(NUE2 + 0x000, 2)
    ai_settle(qt, NUE2 + 0x040, 1)
    check('NUE2: mean scale 0 leaves the difference as it is',
          [list(qt.read(AI_OUT + 0x100 * c, 2)) for c in range(3)],
          [[112, 239]] * 3)



def test_ai_face(qt):
    print('AI engines: the face recognition network\'s layers')
    rnd = random.Random(98563)
    W, H, C = 4, 4, 2
    x = [rnd.randint(-120, 120) for _ in range(W * H * C)]
    qt.write(AI_IN, bytes(v & 0xFF for v in x))
    # activation alone, ACT bit 16: ReLU of the input negated (PReLU's
    # negative half), u8 out0 (x 256 by its scale-shift, the 8.8 drop)
    cnn_job(qt, {0x004: 0x200, 0x010: AI_IN, 0x020: W, 0x024: W * H,
                 0x044: AI_OUT, 0x04C: W, 0x050: W * H,
                 0x05C: W | H << 12, 0x060: C, 0x064: 0x110,
                 0x090: 1 << 16, 0x094: 1 << 16, 0x0B4: 1 << 12 | 8 << 4 | 1})
    check('CNN act bit 16: ReLU(-x)', list(qt.read(AI_OUT, W * H * C)),
          [max(-v, 0) for v in x])
    # BN alone with negative alphas (PReLU's slopes are), s8 out0
    bn = [(-300, 10, 5), (-77, -20, -3)]                # alpha, mean, beta
    qt.write(AI_W, b''.join(
        struct.pack('<Q', (a & 0xFFFFFF) | (m & 0xFFF) << 24 |
                    (b & 0xFFF) << 36) for a, m, b in bn))
    cnn_job(qt, {0x004: 0x100, 0x010: AI_IN, 0x020: W, 0x024: W * H,
                 0x038: AI_W, 0x044: AI_OUT, 0x04C: W, 0x050: W * H,
                 0x05C: W | H << 12, 0x060: C, 0x064: 0x150,
                 0x078: 10 << 21, 0x0AC: 1 << 12, 0x0B0: 1 << 12,
                 0x0B4: 1 << 12 | 8 << 4 | 1})
    want = []
    for c, (a, m, b) in enumerate(bn):
        for v in x[c * W * H:(c + 1) * W * H]:
            want.append(max(min(cnn_rshr((v - m) * a, 10) + b, 127), -128))
    check('CNN BN: alpha is signed',
          list(struct.unpack('<%db' % (W * H * C), qt.read(AI_OUT, W * H * C))),
          want)
    # global average into a 16-bit out1: 8 fraction bits more than an
    # 8-bit one
    px = [rnd.randint(0, 120) for _ in range(48)]
    qt.write(AI_IN, bytes(px))
    cnn_job(qt, {0x004: 0x420, 0x010: AI_IN, 0x020: 4, 0x024: 16,
                 0x048: AI_OUT, 0x054: 2, 0x058: 2, 0x05C: 4 | 4 << 12,
                 0x060: 3, 0x064: 0x3080, 0x098: 1, 0x09C: 64 << 8,
                 0x0B8: 1 << 12, 0x0BC: 1 << 12})
    check('CNN global average into a 16-bit out1 keeps 8 fraction bits',
          list(struct.unpack('<3h', qt.read(AI_OUT, 6))),
          [cnn_rshr(sum(px[16 * c:16 * c + 16]) * 256 * 64, 10)
           for c in range(3)])
    # NUE FC on s16 inputs: their top 12 bits enter the multiplier
    xv = [rnd.randint(-32768, 32767) for _ in range(4)]
    wv = [[rnd.randint(-2048, 2047) for _ in range(4)] for _ in range(3)]
    rho = [rnd.randint(-500, 500) for _ in range(3)]
    qt.write(AI_IN, struct.pack('<4h', *xv))
    qt.write(AI_W, pack12([v for r in wv for v in r]))
    qt.write(AI_W + 0x100, pack12(rho))
    for off, val in {0x004: 0x00011110, 0x008: 0x50, 0x00C: AI_IN,
                     0x014: AI_W, 0x01C: AI_W + 0x100, 0x02C: AI_OUT,
                     0x040: 4 | 3 << 16, 0x048: 1, 0x04C: 3 | 2 << 16,
                     0x050: 8 << 24, 0x054: 0, 0x058: 3 << 16,
                     0x038: 1}.items():
        qt.writel(NUE + off, val)
    qt.writel(NUE + 0x000, 2)
    ai_settle(qt, NUE + 0x03C, 1)
    want = [max(min(((sum(((xv[k] >> 4) * wv[j][k]) >> 8 for k in range(4))
                      * 3 >> 2) >> 6) - rho[j], 32767), -32768)
            for j in range(3)]
    check('NUE FC: 16-bit inputs by their top 12 bits',
          list(struct.unpack('<3h', qt.read(AI_OUT, 6))), want)
    qt.writel(NUE + 0x03C, 0xFFFFFFFF)


MD = 0xF0C10000
MD_MODEL, MD_VAR1 = 0x01900000, 0x01A00000     # 40 and 6 bytes a pixel


def md_frame(qt, y, w, h, mode, morph=0, regs=None, uv=None):
    """One MDBC trigger on the w x h luma y (grey chroma, or uv); the bitmap."""
    qt.write(AI_IN, bytes(y))
    qt.write(AI_IN + w * h, uv or bytes([128]) * (w * h // 2))
    for off, val in {0x004: mode, 0x010: AI_IN, 0x014: AI_IN + w * h,
                     0x018: w, 0x01C: w, 0x024: MD_MODEL, 0x028: MD_VAR1,
                     0x034: AI_LL, 0x038: MD_MODEL, 0x03C: MD_VAR1,
                     0x048: w | h << 12,
                     0x04C: 10 << 8 | 30 << 16 | 4 << 24 | 8 << 28,
                     0x050: 8, 0x054: 2, 0x058: 20, 0x064: morph,
                     0x068: 4 | 64 << 8 | 128 << 16,
                     0x078: 1 << 15 | 0x1234, 0x008: 0x31,
                     **(regs or {})}.items():
        qt.writel(MD + off, val)
    qt.writel(MD + 0x000, 2)
    ai_settle(qt, MD + 0x00C, 1)
    bits = qt.read(AI_LL, (w * h + 7) // 8)
    qt.writel(MD + 0x00C, 0xFFFFFFFF)
    return [bits[p >> 3] >> (p & 7) & 1 for p in range(w * h)]


def test_md(qt):
    print('MDBC: motion detection')
    w, h = 64, 48
    bg = [60 + x // 2 + 20 * ((x // 8 + y // 8) % 2)
          for y in range(h) for x in range(w)]
    gic_enable(qt, 46)
    check('MDBC: idle (bit 15)', qt.readl(MD + 0x110) >> 15 & 1, 1)
    fg = md_frame(qt, bg, w, h, 0)
    check('MDBC INIT: no motion, frame end and SPI 46',
          (sum(fg), qt.readl(MD + 0x000) & 2), (0, 0))
    check('MDBC: the still scene matches its model',
          sum(md_frame(qt, bg, w, h, 1)), 0)
    blk = list(bg)
    for y in range(12, 36):
        for x in range(16, 48):
            blk[y * w + x] = 230
    fg = md_frame(qt, blk, w, h, 1)
    inside = all(fg[y * w + x] for y in range(12, 36) for x in range(16, 48))
    far = any(fg[y * w + x] for y in range(h) for x in range(w)
              if not (10 <= y < 38 and 14 <= x < 50))
    check('MDBC: a bright block is foreground, nothing 3 pixels off it',
          (inside, far), (True, False))
    check('MDBC: the frame counter counts triggers',
          qt.readl(MD + 0x074) >> 12 & 0xFF, 3)
    # the same frame through one erosion stage (select 0, threshold 8):
    # the last bitmap's pixels with all 8 neighbours set
    want = [fg[y * w + x] and all(
                0 <= y + dy < h and 0 <= x + dx < w and fg[(y + dy) * w + x + dx]
                for dy in (-1, 0, 1) for dx in (-1, 0, 1))
            for y in range(h) for x in range(w)]
    check('MDBC morphology: an erosion stage',
          md_frame(qt, blk, w, h, 1, morph=8), [int(v) for v in want])
    # a scene change that stays: with ghost removal (foreground for more
    # than 2 frames updates anyway), updates every frame and 4 matches
    # needed, the block joins the background.  The random state runs
    # free (DBG_RND would draw the same numbers every frame).
    mode = 1 | 1 << 4 | 1 << 8
    regs = {0x054: 4, 0x068: 1 | 64 << 8 | 2 << 16, 0x078: 0}
    md_frame(qt, bg, w, h, 0, regs=regs)
    first = sum(md_frame(qt, blk, w, h, mode, regs=regs))
    for _ in range(40):
        last = sum(md_frame(qt, blk, w, h, mode, regs=regs))
    # (neighbour diffusion every frame keeps a few pixels flickering where
    # it copies values across the pattern's edges)
    check('MDBC: ghost removal absorbs a lasting change',
          (first > 700, last < first // 50), (True, True))
    # a camera's firmware programs the frame height as the UV line offset:
    # chroma rows that alternate still match a model made with the width
    uv = b''.join(bytes([64 + 128 * (y & 1)]) * w for y in range(h // 2))
    md_frame(qt, bg, w, h, 0, uv=uv)
    cnt = qt.readl(MD + 0x074) >> 12 & 0xFF
    fg = md_frame(qt, bg, w, h, 1, regs={0x01C: h}, uv=uv)
    check('MDBC: a UV line offset below the width reads packed rows',
          (sum(fg), (qt.readl(MD + 0x074) >> 12 & 0xFF) - cnt), (0, 1))
    # a reset straight after a start: no frame end, no status
    qt.writel(MD + 0x000, 2)
    qt.writel(MD + 0x000, 1)
    qt.writel(MD + 0x000, 0)
    qt.step(10 * 1000 * 1000)
    check('MDBC reset: the job and its status go, the enables stay',
          (qt.readl(MD + 0x00C), qt.readl(MD + 0x008),
           gic_pending(qt, 46)), (0, 0x31, False))


IVE = 0xF0D70000


def ive_job(qt, w, h, func, img, out_lofs, regs=None):
    """One IVE job on the w x h 8-bit img; returns the output rows."""
    in_lofs = (w + 3) & ~3
    qt.write(AI_IN, b''.join(bytes(img[y * w:(y + 1) * w]) +
                             bytes(in_lofs - w) for y in range(h)))
    qt.write(AI_OUT, bytes(out_lofs * h))
    for off, val in {0x010: func, 0x014: AI_IN, 0x018: in_lofs,
                     0x01C: AI_OUT, 0x020: out_lofs, 0x024: w | h << 16,
                     **(regs or {})}.items():
        qt.writel(IVE + off, val)
    qt.writel(IVE + 0x008, 0x701)
    qt.writel(IVE + 0x004, 0x301)
    qt.writel(IVE + 0x000, qt.readl(IVE + 0x000) | 2)
    ai_settle(qt, IVE + 0x008, 1)
    return qt.read(AI_OUT, out_lofs * h)


def ive_bits(out, w, h, lofs, bits):
    return [out[y * lofs + (x * bits) // 8] >> ((x * bits) % 8) &
            ((1 << bits) - 1) for y in range(h) for x in range(w)]


def clamp_px(img, w, h, x, y):
    return img[min(max(y, 0), h - 1) * w + min(max(x, 0), w - 1)]


def test_ive(qt):
    print('IVE: the intelligent video engine')
    rnd = random.Random(98564)
    w, h = 13, 9
    img = [rnd.randint(0, 255) for _ in range(w * h)]
    gic_enable(qt, 53)
    check('IVE: idle (0x68 bit 31)', qt.readl(IVE + 0x068) >> 31, 1)
    # the threshold LUT, 1 bit: over Th0, LSB first
    out = ive_job(qt, w, h, 1 << 13, img, 4, {0x03C: 100})
    check('IVE LUT 1-bit: over Th0, then frame end, START cleared',
          (ive_bits(out, w, h, 4, 1), qt.readl(IVE + 0x008) & 1,
           qt.readl(IVE + 0x000) & 2, gic_pending(qt, 53)),
          ([int(v > 100) for v in img], 1, 0, True))
    qt.writel(IVE + 0x008, 0x701)
    check('IVE: status is write 1 to clear', gic_pending(qt, 53), False)
    # 4 bits: the count of thresholds a pixel is over
    th = sorted(rnd.sample(range(1, 255), 15))
    lut = {0x03C + 4 * (i // 4): 0 for i in range(15)}
    for i, t in enumerate(th):
        lut[0x03C + 4 * (i // 4)] |= t << (8 * (i % 4))
    out = ive_job(qt, w, h, 1 << 13 | 1 << 17, img, 8, lut)
    check('IVE LUT 4-bit: the thresholds a pixel is over',
          ive_bits(out, w, h, 8, 4), [sum(v > t for t in th) for v in img])
    # the general filter: the guide's 7x7 map, normalised by the sum
    c = [15, 12, 9, 5, 4, 2, 0, 0, 0, 0]
    gmap = [[10, 9, 8, 7, 8, 9, 10], [9, 6, 5, 4, 5, 6, 9],
            [8, 5, 3, 2, 3, 5, 8], [7, 4, 2, 1, 2, 4, 7],
            [8, 5, 3, 2, 3, 5, 8], [9, 6, 5, 4, 5, 6, 9],
            [10, 9, 8, 7, 8, 9, 10]]
    tot = sum(c[gmap[dy][dx] - 1] for dy in range(7) for dx in range(7))
    want = [(sum(c[gmap[dy][dx] - 1] *
                 clamp_px(img, w, h, x + dx - 3, y + dy - 3)
                 for dy in range(7) for dx in range(7)) + tot // 2) // tot
            for y in range(h) for x in range(w)]
    coef = sum(v << (4 * i) for i, v in enumerate(c))
    out = ive_job(qt, w, h, 1 | 2 << 17, img, 16,
                  {0x028: coef & 0xFFFFFFFF, 0x02C: coef >> 32})
    check('IVE general filter: 7x7, normalised (sum %d)' % tot,
          ive_bits(out, w, h, 16, 8), want)
    # the median's modes: median, max, min
    for mode, name, f in ((0, 'median', lambda v: sorted(v)[4]),
                          (1, 'max', max), (2, 'min', min)):
        out = ive_job(qt, w, h, 2 | mode << 2 | 2 << 17, img, 16)
        check('IVE 3x3 %s' % name, ive_bits(out, w, h, 16, 8),
              [f([clamp_px(img, w, h, x + dx, y + dy) for dy in (-1, 0, 1)
                  for dx in (-1, 0, 1)]) for y in range(h) for x in range(w)])
    # LUT then erosion over the cross of 4 neighbours (bits 7, 11, 12, 16)
    nb = 1 << 7 | 1 << 11 | 1 << 12 | 1 << 16
    lut1 = [int(v > 100) for v in img]
    want = [min([lut1[y * w + x]] +
                [lut1[(y + dy) * w + x + dx]
                 for dx, dy in ((0, -1), (-1, 0), (1, 0), (0, 1))
                 if 0 <= x + dx < w and 0 <= y + dy < h])
            for y in range(h) for x in range(w)]
    out = ive_job(qt, w, h, 1 << 13 | 1 << 14 | 1 << 15, img, 4,
                  {0x03C: 100, 0x04C: nb})
    check('IVE morphology: erosion of the LUT result',
          ive_bits(out, w, h, 4, 1), want)
    # the integral image, u32, inclusive
    want = [sum(img[j * w + i] for j in range(y + 1) for i in range(x + 1))
            for y in range(h) for x in range(w)]
    out = ive_job(qt, w, h, 1 << 16 | 6 << 17, img, 4 * w)
    check('IVE integral image',
          list(struct.unpack('<%dI' % (w * h), out)), want)
    # IRV on a 6-bit map with an invalid pixel: the window's mode wins
    flat = [20] * (w * h)
    flat[4 * w + 6] = 0
    out = ive_job(qt, w, h, 1 << 20 | 1 << 21 | 2 << 17, flat, 16,
                  {0x050: 32 << 4 | 32 << 12})
    check('IVE IRV: the invalid pixel takes its window\'s value',
          (ive_bits(out, w, h, 16, 8)[4 * w + 6], qt.readl(IVE + 0x054)),
          (20, w * h))
    # two jobs started within a job's time (the non-blocking sample's two
    # channels): each runs with its own registers and raises its own
    # frame end, 1 ms after the one before
    qt.write(AI_IN, b''.join(bytes(img[y * w:(y + 1) * w]) +
                             bytes(((w + 3) & ~3) - w) for y in range(h)))
    qt.write(AI_OUT, bytes(8 * h))
    qt.writel(IVE + 0x008, 0x701)
    for off, val in {0x010: 1 << 13, 0x014: AI_IN, 0x018: (w + 3) & ~3,
                     0x020: 4, 0x024: w | h << 16}.items():
        qt.writel(IVE + off, val)
    for out, th in ((AI_OUT, 100), (AI_OUT + 4 * h, 200)):
        qt.writel(IVE + 0x01C, out)
        qt.writel(IVE + 0x03C, th)
        qt.writel(IVE + 0x000, qt.readl(IVE + 0x000) | 2)
    first = qt.readl(IVE + 0x008) & 1
    ai_settle(qt, IVE + 0x008, 1)
    qt.writel(IVE + 0x008, 1)
    ai_settle(qt, IVE + 0x008, 1)
    second = qt.readl(IVE + 0x008) & 1
    qt.writel(IVE + 0x008, 1)
    outs = qt.read(AI_OUT, 8 * h)
    check('IVE: two jobs started at once each run and each end',
          (first, second, ive_bits(outs, w, h, 4, 1),
           ive_bits(outs[4 * h:], w, h, 4, 1)),
          (0, 1, [int(v > 100) for v in img], [int(v > 200) for v in img]))
    # a reset clears the status, keeps the enables
    qt.writel(IVE + 0x000, 1)
    qt.writel(IVE + 0x000, 0)
    check('IVE reset: status cleared, enables kept',
          (qt.readl(IVE + 0x008), qt.readl(IVE + 0x004)), (0, 0x301))


def cnn_job(qt, regs, done=1):
    """Run one CNN job set up in regs (offset: value) and wait for it."""
    for off in range(0x004, 0x0C0, 4):
        qt.writel(CNN + off, regs.get(off, 0))
    qt.writel(CNN + 0x008, 1)
    qt.writel(CNN + 0x000, 2)
    ai_settle(qt, CNN + 0x00C, done)
    qt.writel(CNN + 0x00C, 0xFFFFFFFF)


def test_ai_detect(qt):
    print('AI engines: the detectors\' layers')
    rnd = random.Random(98562)
    # conv with a plain bias (no BN): 3x3 over 4x4x2 u8, 2 sets; the bias,
    # 12 bits in 16, << CONV_SHIFT_B 3, comes after the conv's scale-shift
    W, H, C, S = 4, 4, 2, 2
    x = [[[rnd.randint(0, 200) for _ in range(W)] for _ in range(H)]
         for _ in range(C)]
    w = [[[[rnd.randint(-200, 200) for _ in range(3)] for _ in range(3)]
          for _ in range(C)] for _ in range(S)]
    bias = [-37, 52]
    qt.write(AI_IN, bytes(v for c in x for r in c for v in r))
    qt.write(AI_W, pack12([v for st in w for c in st for r in c for v in r]))
    qt.write(AI_W + 0x1000, struct.pack('<2H', *(b & 0xFFF for b in bias)))
    cnn_job(qt, {0x004: 0x1200, 0x010: AI_IN, 0x020: W, 0x024: W * H,
                 0x030: AI_W, 0x038: AI_W + 0x1000, 0x044: AI_OUT,
                 0x04C: W, 0x050: W * H, 0x05C: W | H << 12, 0x060: C,
                 0x064: 0x100, 0x068: 3 | S << 8, 0x06C: 0xF | 3 << 8,
                 0x0AC: 5 << 12 | 6 << 4, 0x0B0: 1 << 12,
                 0x0B4: 255 << 12 | 7 << 4})
    want = []
    for st in range(S):
        for oy in range(H):
            for ox in range(W):
                acc = sum(w[st][c][ky][kx] * x[c][oy + ky - 1][ox + kx - 1]
                          for c in range(C) for ky in range(3)
                          for kx in range(3)
                          if 0 <= oy + ky - 1 < H and 0 <= ox + kx - 1 < W)
                v = cnn_rshr(acc * 5, 6) + (bias[st] << 3)
                v = max(min(v, 32767), 0)
                want.append(min(cnn_rshr(v * 255, 7 + 8), 255))
    check('CNN conv with a plain bias, after its scale-shift (u8 out)',
          list(qt.read(AI_OUT, S * H * W)), want)
    # the same into a 16-bit out0 (a detector's head): the bias still
    # after the scale-shift, and out0 keeps the fraction bits
    cnn_job(qt, {0x004: 0x1000, 0x010: AI_IN, 0x020: W, 0x024: W * H,
                 0x030: AI_W, 0x038: AI_W + 0x1000, 0x044: AI_OUT,
                 0x04C: 2 * W, 0x050: 2 * W * H, 0x05C: W | H << 12,
                 0x060: C, 0x064: 0x340, 0x068: 3 | S << 8,
                 0x06C: 0xF | 3 << 8, 0x0AC: 5 << 12 | 6 << 4,
                 0x0B0: 1 << 12 | 4 << 4, 0x0B4: 1 << 12})
    want = []
    for st in range(S):
        for oy in range(H):
            for ox in range(W):
                acc = sum(w[st][c][ky][kx] * x[c][oy + ky - 1][ox + kx - 1]
                          for c in range(C) for ky in range(3)
                          for kx in range(3)
                          if 0 <= oy + ky - 1 < H and 0 <= ox + kx - 1 < W)
                v = cnn_rshr(cnn_rshr(acc * 5, 6) + (bias[st] << 3), 4)
                want.append(max(min(v, 32767), -32768))
    check('CNN conv into a 16-bit out0: the bias after the scale-shift',
          list(struct.unpack('<%dh' % (S * H * W), qt.read(AI_OUT, 2 * S * H * W))),
          want)
    # deconvolution: 3x2 x 2 channels spread out by 2, a pad row and
    # column after, the holes 0 (out0 raw, no 8.8 drop)
    px = [rnd.randint(1, 255) for _ in range(12)]
    qt.write(AI_IN, bytes(px))
    cnn_job(qt, {0x004: 1, 0x010: AI_IN, 0x020: 3, 0x024: 6,
                 0x044: AI_OUT, 0x04C: 6, 0x050: 24, 0x05C: 3 | 2 << 12,
                 0x060: 2, 0x064: 0x100, 0x0A0: 1 << 24 | 1 << 2 | 1 << 6,
                 0x0B4: 1 << 12})
    want = [0] * 48
    for c in range(2):
        for y in range(2):
            for xx in range(3):
                want[c * 24 + 2 * y * 6 + 2 * xx] = px[c * 6 + y * 3 + xx]
    check('CNN deconvolution: stride 2, holes and pads 0', list(qt.read(AI_OUT, 48)),
          want)
    # scale-up x 2: each pixel 2x2 times
    cnn_job(qt, {0x004: 2, 0x010: AI_IN, 0x020: 3, 0x024: 6,
                 0x044: AI_OUT, 0x04C: 6, 0x050: 24, 0x05C: 3 | 2 << 12,
                 0x060: 2, 0x064: 0x100, 0x0A4: 1, 0x0B4: 1 << 12})
    want = [px[c * 6 + (y // 2) * 3 + xx // 2] for c in range(2)
            for y in range(4) for xx in range(6)]
    check('CNN scale-up x 2 (nearest)', list(qt.read(AI_OUT, 48)), want)
    # element-wise alone: s16 a + s16 b, ((a * 527) >> 9) + ((b * 1) >> 0)
    # >> 9, then x 256 >> 8 into s8
    a = [rnd.randint(-20000, 20000) for _ in range(8)]
    b = [rnd.randint(-20000, 20000) for _ in range(8)]
    qt.write(AI_IN, struct.pack('<8h', *a))
    qt.write(AI_W, struct.pack('<8h', *b))
    cnn_job(qt, {0x004: 0x800, 0x010: AI_IN, 0x020: 8, 0x024: 16,
                 0x028: 8, 0x02C: 16, 0x03C: AI_W, 0x044: AI_OUT,
                 0x04C: 4, 0x050: 8, 0x05C: 4 | 2 << 12, 0x060: 1,
                 0x064: 0x170, 0x084: 3 | 9 << 4 | 9 << 20,
                 0x088: 527 | 1 << 16, 0x0A8: 1 << 12, 0x0AC: 1 << 12,
                 0x0B0: 1 << 12, 0x0B4: 1 << 12 | 8 << 4 | 1})
    want = [max(min(cnn_rshr(cnn_rshr(a[i] * 527, 9) + b[i], 9), 127), -128)
            for i in range(8)]
    check('CNN element-wise add of two s16 maps (s8 out)',
          list(struct.unpack('<8b', qt.read(AI_OUT, 8))), want)
    # NUE permute: a planar 3 x 2 x 2 s16 map to each pixel's 3 channels
    # together, pixels 8 bytes apart
    pm = [rnd.randint(-30000, 30000) for _ in range(12)]
    qt.write(AI_IN, struct.pack('<12h', *pm))
    qt.write(AI_OUT, b'\xee' * 32)
    for off, val in {0x004: 0x11114, 0x008: 0, 0x00C: AI_IN, 0x02C: AI_OUT,
                     0x034: 8, 0x040: 2 | 2 << 16, 0x044: 3 << 16,
                     0x0F0: 1 << 12, 0x1C4: 0, 0x038: 1}.items():
        qt.writel(NUE + off, val)
    qt.writel(NUE + 0x000, 2)
    ai_settle(qt, NUE + 0x03C, 1)
    got = qt.read(AI_OUT, 32)
    check('NUE permute: CHW to each pixel\'s channels, 8 bytes a pixel',
          [list(struct.unpack('<3h', got[8 * p:8 * p + 6])) for p in range(4)],
          [[pm[c * 4 + p] for c in range(3)] for p in range(4)])
    check('and the gap after each pixel kept', got[6:8], b'\xee\xee')
    qt.writel(NUE + 0x03C, 0xFFFFFFFF)
    # NUE softmax: 2 classes at 3 pixels, Q.12 logits >> 4 to Q.8, Q.15 out,
    # each pixel's classes together
    lg = [rnd.randint(-12000, 12000) for _ in range(6)]
    qt.write(AI_IN, struct.pack('<6h', *lg))
    for off, val in {0x004: 0x11116, 0x00C: AI_IN, 0x02C: AI_OUT,
                     0x040: 3 | 1 << 16, 0x044: 2 << 16,
                     0x0EC: 4 << 4 | 2 << 16 | 1 << 24}.items():
        qt.writel(NUE + off, val)
    qt.writel(NUE + 0x000, 2)
    ai_settle(qt, NUE + 0x03C, 1)
    want = []
    for p in range(3):
        q = [max(min(lg[c * 3 + p] >> 4, 2047), -2048) / 256 for c in range(2)]
        e = [math.exp(v - max(q)) for v in q]
        want += [min(round(v / sum(e) * 32768), 32767) for v in e]
    got = list(struct.unpack('<6h', qt.read(AI_OUT, 12)))
    check('NUE softmax: Q.15 per pixel, classes together (within 1)',
          all(abs(g - v) <= 1 for g, v in zip(got, want)), True)
    qt.writel(NUE + 0x03C, 0xFFFFFFFF)


def fcd_setup(qt, base, tab_off, ofs_off, tab, ofs):
    """The VLC code-length table and symbol starts for an FCD job."""
    tab = list(tab) + [0] * (23 - len(tab))
    ofs = list(ofs) + [0] * (24 - len(ofs))
    for i in range(23):
        qt.writel(base + tab_off + 4 * i, tab[i])
    for i in range(12):
        qt.writel(base + ofs_off + 4 * i, ofs[2 * i] | ofs[2 * i + 1] << 16)


def test_ai_fcd_batch(qt):
    print('AI engines: FCD weights, height-first permute, batches, pre-ReLU')
    rnd = random.Random(98561)
    # NUE permute, height first (MODE1 bit 3): planar C x W x H, height
    # innermost, to W rows of H x C elements, rows 0x034 bytes apart
    hf = [rnd.randint(-30000, 30000) for _ in range(12)]
    qt.write(AI_IN, struct.pack('<12h', *hf))
    qt.write(AI_OUT, b'\xee' * 64)
    for off, val in {0x004: 0x11114, 0x008: 8, 0x00C: AI_IN, 0x02C: AI_OUT,
                     0x034: 16, 0x040: 3 | 2 << 16, 0x044: 2 << 16,
                     0x0F0: 1 << 12, 0x1C4: 0, 0x038: 1}.items():
        qt.writel(NUE + off, val)
    qt.writel(NUE + 0x000, 2)
    ai_settle(qt, NUE + 0x03C, 1)
    want = bytearray(b'\xee' * 64)
    for x in range(3):
        for y in range(2):
            vals = [hf[(c * 3 + x) * 2 + y] for c in range(2)]
            want[x * 16 + y * 4:x * 16 + y * 4 + 4] = struct.pack('<2h', *vals)
    check('NUE permute height first: C x W x H to W rows of H*C, '
          'rows 16 bytes apart', qt.read(AI_OUT, 64), bytes(want))
    qt.writel(NUE + 0x03C, 0xFFFFFFFF)

    # NUE FCD weights: four 2-bit codes (length 2: 0..3), symbols 0..3 are
    # 12-bit signed weights [1, -2, 3, -4], MSB-first bits 00 01 10 11
    qw = [1, -2, 3, -4]
    qt.write(AI_IN, bytes([1, 2]))
    qt.write(AI_W, struct.pack('<4H', *(v & 0xFFF for v in qw)))
    qt.write(AI_W + 0x100, bytes([0x1b]))
    fcd_setup(qt, NUE, 0x0F8, 0x154, [0, 1 << 31], [0, 0, 3])
    for off, val in {0x004: 0x110, 0x008: 0x300 | 1 << 20,
                     0x00C: AI_IN, 0x014: AI_W + 0x100, 0x02C: AI_OUT,
                     0x028: AI_W, 0x040: 2 | 2 << 16, 0x048: 1,
                     0x04C: 1, 0x050: 0, 0x0F4: 8, 0x038: 1}.items():
        qt.writel(NUE + off, val)
    qt.writel(NUE + 0x000, 2)
    ai_settle(qt, NUE + 0x03C, 1)
    check('NUE FCD 12-bit weights: 4 codes, two rows of two',
          list(struct.unpack('<2i', qt.read(AI_OUT, 8))), [-48, -80])
    qt.writel(NUE + 0x03C, 0xFFFFFFFF)

    # k-means (bit 23, which the driver only sets with bit 21): 12-bit
    # weights, their table at +0x200
    qt.write(AI_W + 0x200, struct.pack('<4H', *(v & 0xFFF for v in qw)))
    qt.writel(NUE + 0x008, 0x300 | 1 << 20 | 1 << 21 | 1 << 23)
    qt.writel(NUE + 0x000, 2)
    ai_settle(qt, NUE + 0x03C, 1)
    check('NUE FCD k-means table at +0x200',
          list(struct.unpack('<2i', qt.read(AI_OUT, 8))), [-48, -80])
    qt.writel(NUE + 0x03C, 0xFFFFFFFF)

    # k-means without the compression (bit 20): not modelled, no output
    qt.write(AI_OUT, b'\xee' * 8)
    qt.writel(NUE + 0x008, 0x300 | 1 << 23)
    qt.writel(NUE + 0x000, 2)
    ai_settle(qt, NUE + 0x03C, 1)
    check('NUE k-means weights that are not compressed: nothing written',
          qt.read(AI_OUT, 8), b'\xee' * 8)
    qt.writel(NUE + 0x03C, 0xFFFFFFFF)

    # QUANTIZATION_EN (bit 21): 8-bit signed weights x 16 in the low byte
    qw8 = [16, -32, 48, -64]
    qt.write(AI_W, struct.pack('<4H', *((v // 16) & 0xFF for v in qw8)))
    qt.writel(NUE + 0x008, 0x300 | 1 << 20 | 1 << 21)
    qt.writel(NUE + 0x000, 2)
    ai_settle(qt, NUE + 0x03C, 1)
    check('NUE FCD quantised 8-bit weights x 16',
          list(struct.unpack('<2i', qt.read(AI_OUT, 8))), [-768, -1280])
    qt.writel(NUE + 0x03C, 0xFFFFFFFF)

    # CNN FCD weights: 1x1 conv, four sets from the same four codes, out0
    # signed 16-bit so the weights come out as they are
    qt.write(AI_IN, bytes([1]))
    qt.write(AI_W, struct.pack('<4H', *(v & 0xFFF for v in qw)))
    qt.write(AI_W + 0x100, bytes([0x1b]))
    qt.write(AI_W + 0x200, b'\0' * 8)
    fcd_setup(qt, CNN, 0xD8, 0x134, [0, 1 << 31], [0, 0, 3])
    qt.writel(CNN + 0x0D4, 8)
    cnn_job(qt, {
        0x004: 1 << 12 | 1 << 16, 0x010: AI_IN, 0x020: 1, 0x024: 1,
        0x030: AI_W + 0x100, 0x034: AI_W, 0x038: AI_W + 0x200,
        0x044: AI_OUT, 0x04C: 2, 0x050: 2, 0x05C: 1 | 1 << 12,
        0x060: 1 | 1 << 12,
        0x064: 1 << 4 | 1 << 6 | 1 << 8 | 1 << 9,
        0x068: 4 | 4 << 8, 0x06C: 0, 0x0AC: 1 << 12, 0x0B0: 1 << 12,
        0x0B4: 1 << 12,
    })
    check('CNN FCD weights: 4 codes, 1x1 conv, out0 s16',
          list(struct.unpack('<4h', qt.read(AI_OUT, 8))), qw)

    # codes of 1, 3, 3 and 5 bits (0, 100, 101, 11000), eight sets of them,
    # for two 1x1 batches: the weights decoded for one serve both
    qt.write(AI_IN, bytes([1, 2]))
    codes = ['0', '100', '101', '11000']
    syms = [0, 1, 2, 3, 3, 2, 1, 0]
    stream = ''.join(codes[k] for k in syms)
    qt.write(AI_W + 0x100, int(stream, 2).to_bytes(3, 'big'))
    qt.write(AI_W + 0x200, b'\0' * 16)
    fcd_setup(qt, CNN, 0xD8, 0x134,
              [1 << 31, 0, 1 << 31 | 4 << 28, 0, 1 << 31 | 24 << 26],
              [0, 1, 1, 3, 3, 3])
    qt.writel(CNN + 0x0D4, len(stream))
    cnn_job(qt, {
        0x004: 1 << 12 | 1 << 16, 0x010: AI_IN, 0x020: 1, 0x024: 1,
        0x030: AI_W + 0x100, 0x034: AI_W, 0x038: AI_W + 0x200,
        0x044: AI_OUT, 0x04C: 16, 0x050: 2, 0x05C: 1 | 1 << 12,
        0x060: 1 | 2 << 12, 0x064: 1 << 4 | 1 << 6 | 1 << 8 | 1 << 9,
        0x068: 4 | 8 << 8, 0x0AC: 1 << 12, 0x0B0: 1 << 12,
        0x0B4: 1 << 12,
    })
    check('CNN FCD weights: codes of 1, 3 and 5 bits, two batches',
          list(struct.unpack('<16h', qt.read(AI_OUT, 32))),
          [n * qw[k] for n in (1, 2) for k in syms])

    # the same weights uncompressed but quantised: not modelled, no output
    qt.write(AI_OUT, b'\xee' * 8)
    cnn_job(qt, {
        0x004: 1 << 12 | 1 << 17, 0x010: AI_IN, 0x030: AI_W + 0x100,
        0x038: AI_W + 0x200, 0x044: AI_OUT, 0x05C: 1 | 1 << 12,
        0x060: 1 | 1 << 12, 0x064: 1 << 4 | 1 << 6 | 1 << 8 | 1 << 9,
        0x068: 4 | 4 << 8, 0x0AC: 1 << 12, 0x0B0: 1 << 12, 0x0B4: 1 << 12,
    })
    check('CNN quantised weights that are not compressed: nothing written',
          qt.read(AI_OUT, 8), b'\xee' * 8)

    # CNN batches: two 2x2x2 s8 maps, 16 bytes apart, channels 6 apart,
    # through an identity 1x1 conv to s16 maps 32 apart, channels 12 apart
    maps = [[[rnd.randint(-128, 127) for _ in range(4)] for _ in range(2)]
            for _ in range(2)]
    want = bytearray(b'\xee' * 64)
    for n, m in enumerate(maps):
        for c, px in enumerate(m):
            qt.write(AI_IN + 16 * n + 6 * c, struct.pack('<4b', *px))
            struct.pack_into('<4h', want, 32 * n + 12 * c, *px)
    qt.write(AI_W, pack12([1, 0, 0, 1]))
    qt.write(AI_W + 0x200, b'\0' * 4)
    qt.write(AI_OUT, b'\xee' * 64)
    cnn_job(qt, {
        0x004: 1 << 12, 0x010: AI_IN, 0x020: 16, 0x024: 6, 0x030: AI_W,
        0x038: AI_W + 0x200, 0x044: AI_OUT, 0x04C: 32, 0x050: 12,
        0x05C: 2 | 2 << 12, 0x060: 2 | 2 << 12,
        0x064: 1 << 4 | 1 << 6 | 1 << 8 | 1 << 9,
        0x068: 4 | 2 << 8, 0x0AC: 1 << 12, 0x0B0: 1 << 12,
        0x0B4: 1 << 12,
    })
    check('CNN batches: two maps at their batch and channel offsets',
          qt.read(AI_OUT, 64), bytes(want))

    # the same maps with every offset 0: packed, one after the other
    flat = [p for m in maps for px in m for p in px]
    qt.write(AI_IN, struct.pack('<16b', *flat))
    qt.write(AI_OUT, b'\xee' * 64)
    regs = {
        0x004: 1 << 12, 0x010: AI_IN, 0x030: AI_W, 0x038: AI_W + 0x200,
        0x044: AI_OUT, 0x05C: 2 | 2 << 12, 0x060: 2 | 2 << 12,
        0x064: 1 << 4 | 1 << 6 | 1 << 8 | 1 << 9,
        0x068: 4 | 2 << 8, 0x0AC: 1 << 12, 0x0B0: 1 << 12,
        0x0B4: 1 << 12,
    }
    cnn_job(qt, regs)
    check('CNN batches: offsets of 0 are packed maps',
          qt.read(AI_OUT, 64), struct.pack('<16h', *flat) + b'\xee' * 32)

    # five 1000x1000 maps are over the 4 Mi elements a job may have
    qt.write(AI_OUT, b'\xee' * 8)
    cnn_job(qt, {**regs, 0x020: 4, 0x04C: 4, 0x05C: 1000 | 1000 << 12,
                 0x060: 1 | 5 << 12, 0x068: 4 | 1 << 8})
    check('CNN batches: the size limit is for all of them',
          qt.read(AI_OUT, 8), b'\xee' * 8)

    # CNN pre-ReLU (MODE bit 13, 0x08C) and IO bit 20 ignored: leaky 0.5
    # on [-4, 5] gives [-2, 5]
    qt.write(AI_IN, struct.pack('<2b', -4, 5))
    qt.write(AI_W, pack12([1]))
    qt.write(AI_W + 0x200, b'\0\0')
    cnn_job(qt, {
        0x004: 1 << 12 | 1 << 13, 0x010: AI_IN, 0x020: 2, 0x024: 2,
        0x030: AI_W, 0x038: AI_W + 0x200, 0x044: AI_OUT, 0x04C: 4,
        0x050: 4, 0x05C: 2 | 1 << 12, 0x060: 1 | 1 << 12,
        0x064: 1 << 4 | 1 << 6 | 1 << 8 | 1 << 9 | 1 << 20,
        0x068: 4 | 1 << 8, 0x06C: 0, 0x08C: 64,
        0x0AC: 1 << 12, 0x0B0: 1 << 12, 0x0B4: 1 << 12,
    })
    check('CNN pre-ReLU (0x08C), IO bit 20 ignored',
          list(struct.unpack('<2h', qt.read(AI_OUT, 4))), [-2, 5])

    # The chip's rules, as measured on an NT98566 (nvtnpu-models'
    # HARDWARE.md): every shift rounds half away from zero, and BN's word
    # has the convolution's bias in [59:48], which the pre-ReLU sees and
    # the mean comes after.  Scale-shift / 2, bias 6, leaky 0.5, mean 1,
    # alpha 1, on [-5, 5, -17]: [-3, 3, -9] + 6, leaky, - 1.
    # The last tells the order: a leaky after the mean gives -2
    def chip_rules(mode):
        cnn_job(qt, {
            0x004: mode, 0x010: AI_IN, 0x020: 3, 0x024: 3,
            0x030: AI_W, 0x038: AI_W + 0x200, 0x044: AI_OUT, 0x04C: 6,
            0x050: 6, 0x05C: 3 | 1 << 12, 0x060: 1 | 1 << 12,
            0x064: 1 << 4 | 1 << 6 | 1 << 8 | 1 << 9,
            0x068: 4 | 1 << 8, 0x06C: 0, 0x08C: 64,
            0x0AC: 1 << 12 | 1 << 4, 0x0B0: 1 << 12, 0x0B4: 1 << 12,
        })
        return list(struct.unpack('<3h', qt.read(AI_OUT, 6)))

    qt.write(AI_IN, struct.pack('<3b', -5, 5, -17))
    qt.write(AI_W + 0x200, struct.pack('<Q', 1 | 1 << 24 | 6 << 48))
    check('CNN rounds half away from zero; BN adds the conv bias, then mean',
          chip_rules(1 << 12 | 1 << 8), [2, 8, -4])
    check('CNN pre-ReLU between the conv bias and the mean',
          chip_rules(1 << 12 | 1 << 8 | 1 << 13), [2, 8, -3])


PX_RAW, PX_YUV = 0x01200000, 0x01400000


GRPH2 = 0xF0D10000
GA, GB, GC = 0x01500000, 0x01510000, 0x01520000


def gfx_job(qt, base, regs, lladdr=0xD0):
    """One job through the engine's linked list; regs {offset: value}."""
    qt.write(LL, b''.join(ll_upd(o, v) for o, v in regs.items()) +
             struct.pack('<Q', 0))
    qt.writel(base + lladdr, LL)
    qt.writel(base + 0x00, 1 << 28)
    qt.step(1000 * 1000)
    qt.writel(base + 0x0C, 0xFFFFFFFF)


def grph(qt, cfg, w, h, a=GA, alofs=0, b=GB, blofs=0, c=GC, clofs=0,
         const=(0, 0), base=GRPH):
    gfx_job(qt, base, {0x04: cfg, 0x20: 0, 0x24: 0, 0x28: 0,
                       0x60: const[0], 0x64: const[1],
                       0x70: a, 0x74: alofs or w, 0x80: b, 0x84: blofs or w,
                       0x90: c, 0x94: clofs or w, 0x78: h, 0x7C: w})


def test_gfx(qt):
    print('nvt-media graphics and ISE')
    # A_COPY, 8-bit: 16 bytes x 2 lines between line offsets 32 and 16
    src = bytes(range(64))
    qt.write(GA, src)
    grph(qt, 0x00000011, 16, 2, alofs=32, clofs=16)
    check('A_COPY: two lines of 16 bytes, line offset 32 to 16',
          qt.read(GC, 32).hex(), (src[:16] + src[32:48]).hex())
    # MINUS_SHF, 16-bit, as hd_gfx_arithmetic: (6000 + i) - i
    qt.write(GA, struct.pack('<8H', *[6000 + i for i in range(8)]))
    qt.write(GB, struct.pack('<8H', *range(8)))
    grph(qt, 0x02000021, 16, 1)
    check('MINUS_SHF 16-bit: (6000 + i) - i',
          struct.unpack('<8H', qt.read(GC, 16)), (6000,) * 8)
    qt.write(GA, struct.pack('<2H', 5, 9))
    qt.write(GB, struct.pack('<2H', 9, 5))
    grph(qt, 0x02000021, 4, 1, const=(1 << 31, 0))
    check('and its magnitude (CONST1 bit 31): |5 - 9|, |9 - 5|',
          struct.unpack('<2H', qt.read(GC, 4)), (4, 4))
    qt.write(GA, bytes([200, 10]))
    qt.write(GB, bytes([100, 20]))
    grph(qt, 0x01000011, 2, 1)
    check('PLUS_SHF 8-bit saturates: 200 + 100, 10 + 20',
          list(qt.read(GC, 2)), [255, 30])
    # TEXT_COPY, 8-bit: an NV12 green U / V pair laid over the words
    grph(qt, 0x08000011, 6, 2, c=GC + 2, clofs=8, const=(0x142A142A, 0))
    check('TEXT_COPY 8-bit: U V pairs from an address 2 mod 4, two lines',
          (qt.read(GC + 2, 6).hex(), qt.read(GC + 10, 6).hex()),
          ('2a142a142a14', '2a142a142a14'))
    # PACKING: U and V planes into pairs
    qt.write(GA, bytes([1, 2, 3, 4]))
    qt.write(GB, bytes([5, 6, 7, 8]))
    grph(qt, 0x10000011, 8, 1)
    check('PACKING: U from A, V from B, interleaved',
          list(qt.read(GC, 8)), [1, 5, 2, 6, 3, 7, 4, 8])
    # RGBYUV_BLEND, ARGB4444 over NV12: two opaque green pixels, two
    # transparent ones, two lines
    qt.write(GA, struct.pack('<8H', *([0xF0F0] * 2 + [0x0F00] * 2) * 2))
    qt.write(GB, bytes([0x10]) * 8)
    qt.write(GC, bytes([0x80]) * 4)
    grph(qt, 0x18000421, 8, 2, blofs=4, clofs=4, const=(0x21, 0))
    check('RGBYUV_BLEND ARGB4444: opaque green over Y, transparent leaves it',
          (qt.read(GB, 4).hex(), qt.read(GB + 4, 4).hex()),
          ('93931010', '93931010'))
    check('and over the 4:2:0 U / V pairs', qt.read(GC, 4).hex(), '2a148080')
    # with mixed alpha in a 2x2 block the colour is alpha-weighted: an
    # opaque green beside transparent red pixels stays green
    qt.write(GA, struct.pack('<4H', 0xF0F0, 0x0F00, 0x0F00, 0x0F00))
    qt.write(GB, bytes([0x10]) * 4)
    qt.write(GC, bytes([0x80]) * 2)
    grph(qt, 0x18000421, 4, 2, alofs=4, blofs=2, clofs=2, const=(0x21, 0))
    check('RGBYUV_BLEND: transparent pixels add none of their colour '
          '(U / V of a quarter green over grey)', qt.read(GC, 2).hex(),
          '6b65')
    # 16-bit fill of an odd width: the last byte is left as it was
    qt.write(GC, bytes([0xEE]) * 4)
    grph(qt, 0x08000021, 3, 1, const=(0x1234, 0))
    check('TEXT_COPY 16-bit, odd width: whole pixels filled, the odd byte '
          'kept', qt.read(GC, 4).hex(), '3412eeee')
    # a broken list: no work, list error (status bit 2)
    qt.write(GC, bytes([0x55]) * 4)
    qt.write(LL, ll_upd(0x04, 0x08000011) + ll_upd(0x90, GC) +
             struct.pack('<Q', 7 << 61))
    qt.writel(GRPH + 0xD0, LL)
    qt.writel(GRPH + 0x00, 1 << 28)
    qt.step(1000 * 1000)
    check('a malformed list: list error, no fill done',
          (qt.readl(GRPH + 0x0C), qt.read(GC, 4).hex()), (0x4, '55555555'))
    qt.writel(GRPH + 0x0C, 0xFFFFFFFF)
    # GOP on engine 2: a vertical flip (C at the last line), then a
    # horizontal one at 16 bits
    qt.write(GA, bytes([1, 1, 2, 2, 3, 3]))
    grph(qt, 0x00040010, 2, 3, c=GC + 4, base=GRPH2)
    check('VTC_FLIP: line y of A lands y lines above C',
          list(qt.read(GC, 6)), [3, 3, 2, 2, 1, 1])
    qt.write(GA, struct.pack('<4H', 1, 2, 3, 4))
    grph(qt, 0x00030020, 8, 1, base=GRPH2)
    check('HRZ_FLIP 16-bit: a line reversed in 16-bit units',
          struct.unpack('<4H', qt.read(GC, 8)), (4, 3, 2, 1))

    # ISE: a 4x4 Y8 ramp (10 x) up to 7x7, bilinear; and down to 2x2,
    # integration; U / V pairs, nearest
    qt.write(GA, bytes(10 * x + y for y in range(4) for x in range(4)))
    def ise(ctrl, iw, ih, ow, oh, ilofs, olofs):
        gfx_job(qt, ISE, {0x04: ctrl, 0x10: ih << 16 | iw, 0x18: ilofs,
                          0x20: GA, 0x38: oh << 16 | ow, 0x90: olofs,
                          0x98: GC}, lladdr=0x2C)
    ise(0x100, 4, 4, 7, 7, 4, 8)
    check('ISE bilinear 4x4 to 7x7: corners kept, half steps between',
          (list(qt.read(GC, 7)), qt.read(GC + 6 * 8 + 6, 1)[0]),
          ([0, 5, 10, 15, 20, 25, 30], 33))
    ise(0x300, 4, 4, 2, 2, 4, 4)
    check('ISE integration 4x4 to 2x2: each output the average it covers',
          (list(qt.read(GC, 2)), list(qt.read(GC + 4, 2))),
          ([6, 26], [8, 28]))
    qt.write(GA, bytes([10, 20, 30, 40, 50, 60, 70, 80]))
    ise(0x203, 4, 1, 2, 1, 8, 4)
    check('ISE nearest, U / V pairs: every other pair',
          list(qt.read(GC, 4)), [10, 20, 50, 60])


def test_pixels(qt):
    print('nvt-media pixels')
    # SIE: the test pattern, RGGB, 12-bit packed, at DRAM output 0
    w, h = 64, 48
    qt.writel(SIE + 0x2C, h << 16 | w)
    qt.writel(SIE + 0x5C, PX_RAW)
    qt.writel(SIE + 0x60, 2 << 16 | 96)             # 12 bits, 96 bytes a line
    qt.writel(SIE + 0x00, 0x4)
    qt.step(FRAME_NS + 1000)
    qt.writel(SIE + 0x00, 0)
    def raw12(line, x):
        b = 3 * (x // 2)
        v = line[b] | line[b + 1] << 8 | line[b + 2] << 16
        return v >> (12 * (x & 1)) & 0xFFF

    line = qt.read(PX_RAW, 96)
    check('SIE writes packed 12-bit RAW: the white bar, R G R G',
          [raw12(line, x) for x in range(4)], [3071] * 4)
    line = qt.read(PX_RAW + 96, 96)
    check('line 1 is G B: G in the white bar, B in the blue bar (x 49), '
          'none in the red (x 41)',
          (raw12(line, 0), raw12(line, 49), raw12(line, 41)), (3071, 3071, 0))
    # IME: that RAW through IFE / IME to YUV 4:2:0, 32x24 (scaled by half)
    qt.writel(0xF0C70000 + 0x20, h << 16 | w)       # IFE input
    qt.writel(0xF0C70000 + 0x30, PX_RAW)
    qt.writel(0xF0C70000 + 0x34, 96)
    qt.writel(0xF0C70000 + 0x04, 2 << 5)            # 12 bits
    qt.writel(IME + 0x04, 1 << 2)                   # path 1
    qt.writel(IME + 0x84, 24 << 16 | 32)
    qt.writel(IME + 0x94, PX_YUV)
    qt.writel(IME + 0x98, PX_YUV + 0x1000)
    qt.writel(IME + 0x8C, 32)
    qt.writel(IME + 0x90, 32)
    qt.write(LL, struct.pack('<Q', 0))
    qt.writel(IME + 0x14, LL)
    qt.writel(IME + 0x00, 1 << 28)
    qt.step(1000 * 1000)
    y = qt.read(PX_YUV, 32)
    uv = qt.read(PX_YUV + 0x1000, 32)
    check('IME path 1: Y of the bars, white to black (BT.601, limited)',
          [y[2], y[6], y[30]], [180, 161, 16])
    check('UV of the white bar neutral, of the blue bar blue-shifted',
          (uv[0], uv[1], uv[24] > 200), (128, 128, True))
    qt.writel(IME + 0x1C, 0xFFFFFFFF)
    # 16-bit RAW spans the whole range, and IME reads it back as 12-bit;
    # an odd output size (31x23) still writes every byte of its extent
    qt.writel(SIE + 0x60, 3 << 16 | 128)            # 16 bits, 128 bytes a line
    qt.writel(SIE + 0x00, 0x4)
    qt.step(FRAME_NS + 1000)
    qt.writel(SIE + 0x00, 0)
    line = qt.read(PX_RAW, 128)
    check('SIE writes 16-bit RAW scaled to the range: white bar 3071 << 4',
          struct.unpack('<2H', line[:4]), (3071 << 4, 3071 << 4))
    qt.write(PX_YUV, bytes([0xAA]) * 0x2000)
    qt.writel(0xF0C70000 + 0x34, 128)
    qt.writel(0xF0C70000 + 0x04, 3 << 5)            # 16 bits
    qt.writel(IME + 0x84, 23 << 16 | 31)
    qt.write(LL, struct.pack('<Q', 0))
    qt.writel(IME + 0x14, LL)
    qt.writel(IME + 0x00, 1 << 28)
    qt.step(1000 * 1000)
    y = qt.read(PX_YUV, 32 * 23)
    uv = qt.read(PX_YUV + 0x1000, 32 * 11)
    check('IME from 16-bit RAW: the same Y of the bars',
          [y[2], y[6], y[29]], [180, 161, 16])
    check('odd output: the last column and row written, the stride gap not',
          (y[30] != 0xAA, y[22 * 32 + 30] != 0xAA, y[31], uv[30] != 0xAA,
           uv[31]),
          (True, True, 0xAA, True, 0xAA))
    qt.writel(IME + 0x1C, 0xFFFFFFFF)
    # JPEG: a 16x16 picture, the driver's quantisation via the LUT port
    pic = bytes((x * 16) & 0xFF for yy in range(16) for x in range(16))
    qt.write(PX_YUV, pic)
    qt.write(PX_YUV + 0x1000, bytes([128]) * 128)
    qt.writel(JPG + 0x10, 1 << 12 | 1 << 16)        # table 1, auto-increment
    for i in range(32):
        qt.writel(JPG + 0x14, 0x01010101)           # all ones: lossless-ish
    qt.writel(JPG + 0x28, 0)                        # one MCU
    qt.writel(JPG + 0x54, PX_YUV)
    qt.writel(JPG + 0x58, PX_YUV + 0x1000)
    qt.writel(JPG + 0x60, 15)
    qt.writel(JPG + 0x64, 15)
    qt.writel(JPG + 0x40, DST)
    qt.writel(JPG + 0x44, 0x1000)
    qt.writel(JPG + 0x00, 1)
    qt.step(1000 * 1000)
    n = qt.readl(JPG + 0x4C)
    scan = qt.read(DST, n)
    check('JPEG of a real picture: a scan ending in EOI', scan[-2:].hex(),
          'ffd9')
    try:
        from PIL import Image
        import io
        hdr = bytearray(b'\xff\xd8')
        hdr += b'\xff\xdb\x00\x84\x00' + bytes([1] * 64) + b'\x01' + \
            bytes([1] * 64)
        hdr += b'\xff\xc0\x00\x11\x08\x00\x10\x00\x10\x03' + \
            b'\x01\x22\x00\x02\x11\x01\x03\x11\x01'
        hdr += jpeg_std_dht()
        hdr += b'\xff\xda\x00\x0c\x03\x01\x00\x02\x11\x03\x11\x00\x3f\x00'
        im = Image.open(io.BytesIO(bytes(hdr) + scan)).convert('L')
        got = [im.getpixel((x, 8)) for x in (0, 7, 15)]
        check('decodes (PIL) to the picture: the ramp, within 2',
              all(abs(g - e) <= 2 for g, e in zip(got, (0, 112, 240))), True)
    except ImportError:
        print('  SKIP: decoding the JPEG (no Python PIL)')
    qt.writel(JPG + 0x1C, 1)


def test_sie_picture(qemu):
    """picture= / picture-alt= / picture-period= on the NA51089 SIE: a P6
    with comments and maxval 127 is white in the packed RAW; the alt scene
    shows after the period."""
    print('nvt-media: SIE picture= scenes')
    d = tempfile.mkdtemp()
    white, black = os.path.join(d, 'w.ppm'), os.path.join(d, 'k.ppm')
    open(white, 'wb').write(b'P6\n# a comment\n8 4\n# another\n127\n' +
                            b'\x7f' * 8 * 4 * 3)
    open(black, 'wb').write(b'P6 8 4 255\n' + b'\0' * 8 * 4 * 3)
    qt = QTest(qemu, 'nt98566', [
        '-global', 'nvt-media.picture=' + white,
        '-global', 'nvt-media.picture-alt=' + black,
        '-global', 'nvt-media.picture-period=1'])
    try:
        w, h = 8, 4
        line = (w * 12 + 7) // 8
        qt.writel(SIE + 0x2C, h << 16 | w)
        qt.writel(SIE + 0x5C, PX_RAW)
        qt.writel(SIE + 0x60, 2 << 16 | line)

        def raw12(row, x):
            b = 3 * (x // 2)
            v = row[b] | row[b + 1] << 8 | row[b + 2] << 16
            return v >> (12 * (x & 1)) & 0xFFF

        def frame():
            qt.writel(SIE + 0x00, 0x4)
            qt.step(FRAME_NS + 1000)
            qt.writel(SIE + 0x00, 0)
            out = qt.read(PX_RAW, line * h)
            return sorted({raw12(out[y * line:(y + 1) * line], x)
                           for y in range(h) for x in range(w)})

        check('picture=: a P6 with comments and maxval 127 is white (4095)',
              frame(), [4095])
        # a frame from 0.99 s to 1.01 s keeps the scene it started with
        qt.step(980 * 1000 * 1000 - FRAME_NS - 1000)
        check('picture-period= ends during a frame: still the first scene',
              frame(), [4095])
        qt.step(500 * 1000 * 1000)
        check('picture-alt= after picture-period=1s is black (0)',
              frame(), [0])
        missing = os.path.join(d, 'none.ppm')
        r = subprocess.run([qemu, '-M', 'nt98566', '-display', 'none',
                            '-serial', 'null', '-monitor', 'none', '-global',
                            'nvt-media.picture=' + missing],
                           capture_output=True, text=True, timeout=60)
        check('picture=: a missing file is reported as one',
              (r.returncode, missing in r.stderr, 'P6' in r.stderr),
              (1, True, False))
    finally:
        qt.close()
        shutil.rmtree(d, ignore_errors=True)


IFE, DCE, IPE = 0xF0C70000, 0xF0C20000, 0xF0C30000


def test_media_narrow(qt):
    print('nvt-media byte and half-word access')
    # ipe_eng_set_vertical_stripe_buf_reg(): a strh on the register
    qt.writel(IPE + 0x18, 0x11223344)
    qt.cmd('writew 0x%x 0x%x' % (IPE + 0x18, 0x0780))
    check('a half-word store sets its half of the register',
          qt.readl(IPE + 0x18), 0x11220780)
    qt.cmd('writeb 0x%x 0x%x' % (IPE + 0x1B, 0x55))
    check('a byte store its byte', qt.readl(IPE + 0x18), 0x55220780)
    check('and they read back narrow',
          (int(qt.cmd('readw 0x%x' % (IPE + 0x1A)).split()[1], 16),
           int(qt.cmd('readb 0x%x' % (IPE + 0x19)).split()[1], 16)),
          (0x5522, 0x07))
    qt.writel(IPE + 0x18, 0)
    # a write-one-to-clear status register: only the written lanes clear
    qt.writel(H26X + 0x004, 0xFFFFFFFF)
    qt.writel(H26X + 0x000, 0x10)                   # reset: finish (bit 28)
    qt.writel(H26X + 0x07C, 0)
    qt.writel(H26X + 0x000, 0x100)                  # buffer full (bit 12)
    qt.step(1000 * 1000)
    before = qt.readl(H26X + 0x004)
    qt.cmd('writeb 0x%x 0x%x' % (H26X + 0x005, 0x10))
    check('a byte write of 1s to a status register clears its own bits and '
          'no others', (before, qt.readl(H26X + 0x004)),
          (0x10001000, 0x10000000))
    qt.writel(H26X + 0x004, 0xFFFFFFFF)
    # a narrow write to another byte of a control word while a single job
    # runs (its bit is set until the job ends) does not start the job again
    qt.writel(ISE + 0x0C, 0xFFFFFFFF)
    qt.writel(ISE + 0x00, 1 << 1)
    qt.step(500 * 1000)
    qt.cmd('writeb 0x%x 0x%x' % (ISE + 0x01, 0x00))
    qt.step(600 * 1000)
    check('a byte write beside a running job leaves its end where it was',
          qt.readl(ISE + 0x0C) & (1 << 31), 1 << 31)
    qt.writel(ISE + 0x0C, 0xFFFFFFFF)
    qt.writel(ISE + 0x00, 0)


def test_ipp_direct(qt):
    print('nvt-media direct mode (SIE to IME without DRAM)')
    w, h = 64, 48
    gic_enable(qt, 6)
    qt.writel(IFE + 0x20, h << 16 | w)
    qt.writel(IFE + 0x04, 2)                        # SIE direct
    qt.writel(DCE + 0x04, 2)
    qt.writel(IPE + 0x04, 2)
    qt.writel(DCE + 0x08, 0x3)
    qt.writel(IPE + 0x50, 0xA)
    qt.writel(IME + 0x18, 0xA0000000)
    # IME: path 2 at the input size
    qt.writel(IME + 0x04, 1 << 3)
    qt.writel(IME + 0x10C, h << 16 | w)
    qt.writel(IME + 0x114, w)
    qt.writel(IME + 0x118, w)
    qt.writel(IME + 0x11C, PX_YUV)
    qt.writel(IME + 0x120, PX_YUV + 0x1000)
    qt.write(PX_YUV, bytes([0xAA]) * 0x2000)
    qt.writel(IME + 0x58, 3 << 4 | 1)               # this frame: WBIT 3
    qt.writel(IME + 0x0C, 1 << 31 | 1 << 7 | 1 << 1)    # single: path 2, ref
    qt.writel(DCE + 0x18, 1 << 4 | 1)
    for base in (IFE, DCE, IPE, IME):
        qt.writel(base + 0x00, 0x22)                # global load, START
    check('START stays set, as kdrv_ipp leaves it', qt.readl(IME + 0x00),
          0x22)
    qt.step(FRAME_NS)
    check('no SIE frame, no IPP frame',
          (qt.readl(IME + 0x1C), qt.readl(DCE + 0x0C)), (0, 0))
    qt.writel(SIE + 0x00, 0x4)
    qt.step(FRAME_NS // 3 + 1000)
    check('SIE frame start: DCE, IPE and IME frame start, SPI 6',
          (qt.readl(DCE + 0x0C), qt.readl(IPE + 0x54), qt.readl(IME + 0x1C),
           qt.readl(IFE + 0x0C), gic_pending(qt, 6)),
          (0x1, 0x8, 1 << 29, 0, True))
    check('the single enables are taken: ctl_ipp_direct_get_single_out() '
          'wants them clear', (qt.readl(IME + 0x0C), qt.readl(DCE + 0x18)),
          (1 << 31, 1 << 4))
    check('nothing in DRAM yet, no DRAM end',
          (qt.read(PX_YUV, 1)[0], qt.readl(IME + 0x5C)), (0xAA, 0))
    for base, off in ((DCE, 0x0C), (IPE, 0x54), (IME, 0x1C)):
        qt.writel(base + off, 0xFFFFFFFF)
    qt.step(2 * (FRAME_NS // 3))
    check("SIE frame end: all four engines' frame end",
          (qt.readl(IFE + 0x0C), qt.readl(DCE + 0x0C), qt.readl(IPE + 0x54),
           qt.readl(IME + 0x1C)), (0x1, 0x2, 0x2, 1 << 31))
    check("DRAM end status: the frame's WBIT", qt.readl(IME + 0x5C), 1 << 3)
    qt.writel(IME + 0x5C, 1 << 3)
    check('written back, it clears', qt.readl(IME + 0x5C), 0)
    y = qt.read(PX_YUV, w * h)
    check("path 2 has the sensor's frame: Y of the bars, white to black",
          [y[4], y[12], y[60]], [180, 161, 16])
    # the next frame was given no buffer
    qt.write(PX_YUV, bytes([0xAA]) * 64)
    for base, off in ((IFE, 0x0C), (DCE, 0x0C), (IPE, 0x54), (IME, 0x1C)):
        qt.writel(base + off, 0xFFFFFFFF)
    qt.step(FRAME_NS)
    check('a frame without single enables ends, writes nothing and '
          'reports no DRAM end',
          (qt.readl(IME + 0x1C) >> 31, qt.read(PX_YUV, 1)[0],
           qt.readl(IME + 0x5C)), (1, 0xAA, 0))
    qt.writel(IME + 0x00, 0)
    qt.writel(IME + 0x1C, 0xFFFFFFFF)
    qt.step(FRAME_NS)
    check('IME stopped: its frames stop', qt.readl(IME + 0x1C), 0)
    qt.writel(SIE + 0x00, 0)


def test_ipp_direct_mid_frame(qt):
    print('nvt-media: an engine put in direct mode during a frame waits for the next')
    w, h = 64, 48
    for base in (DCE, IPE, IME):
        qt.writel(base + 0x00, 0)                   # only IFE runs at first
    qt.writel(IFE + 0x20, h << 16 | w)
    qt.writel(IFE + 0x04, 2)
    qt.writel(IFE + 0x00, 0x22)
    qt.writel(IPE + 0x04, 2)
    qt.writel(IPE + 0x54, 0xFFFFFFFF)
    qt.writel(SIE + 0x00, 0x4)
    qt.step(FRAME_NS // 3 + 1000)                   # the frame has started
    qt.writel(IPE + 0x00, 0x22)                     # IPE joins now
    qt.step(2 * (FRAME_NS // 3))
    check('no frame end for the frame it joined during',
          qt.readl(IPE + 0x54), 0)
    qt.step(FRAME_NS)
    check('frame start and end from the next frame on',
          qt.readl(IPE + 0x54) & 0xA, 0xA)
    for base in (SIE, IPE, IFE):
        qt.writel(base + 0x00, 0)
    qt.writel(IPE + 0x54, 0xFFFFFFFF)


def test_ipp_waits(qt):
    print('nvt-media: the IPP bits kdrv_ipp polls or waits for untimed')
    qt.writel(IFE + 0x08, 0xFFFFFFFF)
    qt.writel(IFE + 0x00, 0x1)
    check('IFE reset (ife_clr) clears itself', qt.readl(IFE + 0x00) & 1, 0)
    gic_enable(qt, 5)
    qt.writel(IPE + 0x54, 0xFFFFFFFF)
    qt.writel(IPE + 0x50, 1 << 5)
    for sel in (0, 2, 3):
        qt.writel(IPE + 0x00, sel << 8)
        check('IPE control [9:8] = %d is no gamma load' % sel,
              (qt.readl(IPE + 0x54), gic_pending(qt, 5)), (0, False))
    qt.writel(IPE + 0x00, 1 << 8 | 3 << 10)
    check('= 1: gamma in end (bit 5), SPI 5',
          (qt.readl(IPE + 0x54), gic_pending(qt, 5)), (1 << 5, True))
    qt.writel(IPE + 0x54, 1 << 5)
    # another byte of the register is no second load, though [9:8] stays
    qt.cmd('writeb 0x%x 0x20' % (IPE + 0x00))
    check('acknowledged, and a byte write beside it loads nothing',
          (qt.readl(IPE + 0x54), gic_pending(qt, 5)), (0, False))
    qt.writel(IPE + 0x00, 0)
    qt.writel(IPE + 0x50, 0)
    qt.writel(IFE + 0x08, 0)


def ipp_chain_setup(qt, w, h, out, lofs, raw_lofs):
    """IFE from 12-bit RAW in DRAM, IME path 1 at the input size to out"""
    for base in (IFE, DCE, IPE, IME):
        qt.writel(base + 0x00, 0)
    for base, off in ((IFE, 0x0C), (DCE, 0x0C), (IPE, 0x54), (IME, 0x1C)):
        qt.writel(base + off, 0xFFFFFFFF)
    qt.writel(IFE + 0x04, 2 << 5 | 1)               # 12 bits, DRAM to DCE
    qt.writel(IFE + 0x20, h << 16 | w)
    qt.writel(IFE + 0x30, PX_RAW)
    qt.writel(IFE + 0x34, raw_lofs)
    qt.writel(DCE + 0x04, 1)
    qt.writel(IPE + 0x04, 1)
    qt.writel(IME + 0x04, 1 << 2)                   # from IPE, path 1
    qt.writel(IME + 0x84, h << 16 | w)
    qt.writel(IME + 0x8C, lofs)
    qt.writel(IME + 0x90, lofs)
    qt.writel(IME + 0x94, out)
    qt.writel(IME + 0x98, out + 0x2000)


def ipp_chain_ints(qt):
    return tuple(qt.readl(r) for r in (IFE + 0x0C, DCE + 0x0C, IPE + 0x54,
                                       IME + 0x1C))


def ipp_chain_run(qt):
    """load, then START, DCE last, as kdrv_ipp's trigger writes them"""
    for base in (IFE, IPE, IME, DCE):
        qt.writel(base + 0x00, 1 << 2)
    for base in (IFE, IPE, IME, DCE):
        qt.writel(base + 0x00, 1 << 1)


def test_ipp_chain(qt):
    print('nvt-media: a frame from DRAM started by register')
    w, h = 64, 48
    ends = (0x1, 0x3, 0xA, 5 << 29)
    raw = random.Random(21).randbytes(96 * h)
    qt.write(PX_RAW, raw)
    qt.write(PX_YUV, bytes([0xAA]) * 0x4000)
    gic_enable(qt, 6)
    ipp_chain_setup(qt, w, h, PX_YUV, w, 96)
    qt.writel(IME + 0x18, 1 << 31)
    ipp_chain_run(qt)
    check('DCE START: DCE, IPE and IME frame start, no end yet',
          ipp_chain_ints(qt), (0, 0x1, 0x8, 1 << 29))
    check('nothing written yet', (qt.read(PX_YUV, 4), gic_pending(qt, 6)),
          (bytes([0xAA]) * 4, False))
    qt.step(1000 * 1000)
    check("1 ms later all four engines' frame end, SPI 6",
          (ipp_chain_ints(qt), gic_pending(qt, 6)), (ends, True))
    plain = qt.read(PX_YUV, 0x4000)
    # the same RAW through a list is the reference
    ipp_chain_setup(qt, w, h, PX_YUV + 0x4000, w, 96)
    qt.write(LL, struct.pack('<Q', 0))
    qt.writel(IME + 0x14, LL)
    qt.writel(IME + 0x00, 1 << 28)
    qt.step(1000 * 1000)
    check('IME wrote the picture a list job writes from that RAW',
          (plain[:w * h] == qt.read(PX_YUV + 0x4000, w * h),
           plain[0x2000:0x2000 + w * h // 2] ==
           qt.read(PX_YUV + 0x6000, w * h // 2),
           plain[w * h:w * h + 16]), (True, True, bytes([0xAA]) * 16))

    # the driver's next load writes carry START along: not a new frame
    ipp_chain_setup(qt, w, h, PX_YUV, w, 96)
    ipp_chain_run(qt)
    qt.step(1000 * 1000)
    for base, off in ((IFE, 0x0C), (DCE, 0x0C), (IPE, 0x54), (IME, 0x1C)):
        qt.writel(base + off, 0xFFFFFFFF)
    for bit in (2, 3, 4, 5):
        qt.writel(DCE + 0x00, 1 << 1 | 1 << bit)
    qt.step(2 * 1000 * 1000)
    check('a load with START still set starts nothing', ipp_chain_ints(qt),
          (0, 0, 0, 0))
    qt.writel(DCE + 0x00, 1 << 1)
    qt.step(1000 * 1000)
    check('START alone does, again', ipp_chain_ints(qt), ends)

    ipp_chain_setup(qt, w, h, PX_YUV, w, 96)
    qt.write(PX_YUV, bytes([0xAA]) * 16)
    ipp_chain_run(qt)
    qt.writel(IME + 0x00, 0)
    qt.step(2 * 1000 * 1000)
    check('IME stopped before the end: no end, nothing written',
          (ipp_chain_ints(qt)[3], qt.read(PX_YUV, 16)),
          (1 << 29, bytes([0xAA]) * 16))

    for what, reg, val in (("IFE in the SIE's direct mode", IFE, 2 << 5 | 2),
                           ('IFE to DRAM', IFE, 2 << 5),
                           ('IME from DRAM', IME, 1 << 2 | 1)):
        ipp_chain_setup(qt, w, h, PX_YUV, w, 96)
        qt.writel(reg + 0x04, val)
        ipp_chain_run(qt)
        qt.step(2 * 1000 * 1000)
        check('%s: DCE START is no frame' % what, ipp_chain_ints(qt),
              (0, 0, 0, 0))

    # RAW lines shorter than 12 bits a pixel: compressed, the pattern
    qt.write(PX_YUV, bytes([0xAA]) * 0x4000)
    ipp_chain_setup(qt, w, h, PX_YUV, w, 64)
    ipp_chain_run(qt)
    qt.step(1000 * 1000)
    y = qt.read(PX_YUV, w)
    check('compressed RAW: the test pattern stands in for it',
          [y[4], y[12], y[60]], [180, 161, 16])
    for base in (IFE, DCE, IPE, IME):
        qt.writel(base + 0x00, 0)
    qt.writel(IME + 0x18, 0)


def test_ipp_chain_lists(qt):
    """Lists that write START, on a chain that START alone would run"""
    print('nvt-media: a DCE START beside linked lists')
    w, h = 64, 48
    engines = ((IFE, 0x50), (DCE, 0x1C), (IPE, 0x1C), (IME, 0x14))
    ends = (0x49, 0x903, 0x30A, 5 << 29 | 9)        # frame, job, list end
    for n in range(len(engines)):
        qt.write(LL + n * 0x100, struct.pack(
            '<2Q', 4 << 61 | 0xF << 44 | 1 << 1, 0))    # control = START
    for what, cpu in (('from its list', False), ('by the CPU', True)):
        ipp_chain_setup(qt, w, h, PX_YUV, w, 96)
        for base in (DCE, IFE, IPE, IME):   # DCE first: that is no frame
            qt.writel(base + 0x00, 1 << 1)
        for n, (base, ll) in enumerate(engines):
            qt.writel(base + ll, LL + n * 0x100)
            qt.writel(base + 0x00, 1 << 28 | 1 << 1)
        if cpu:
            qt.writel(DCE + 0x00, 1 << 1)
        check('START %s: no frame start' % what, ipp_chain_ints(qt),
              (0, 0, 0, 0))
        qt.step(1000 * 1000)
        check("START %s: every engine's list ends, IME's too" % what,
              ipp_chain_ints(qt), ends)
    for base, off in ((IFE, 0x0C), (DCE, 0x0C), (IPE, 0x54), (IME, 0x1C)):
        qt.writel(base + off, 0xFFFFFFFF)
    qt.writel(DCE + 0x00, 1 << 1)
    qt.step(1000 * 1000)
    check('the lists done, START runs a frame again', ipp_chain_ints(qt),
          (0x1, 0x3, 0xA, 5 << 29))
    for base in (IFE, DCE, IPE, IME):
        qt.writel(base + 0x00, 0)


def test_ime_sce(qt):
    print('nvt-media: a compressed (SCE) IME path')
    w, h = 64, 48
    qt.write(PX_RAW, random.Random(22).randbytes(96 * h))
    pics = []
    # plain; SCE and a gap; too short; one plane plain, the other short
    for lofs, uvlofs in ((w, w), (52, 52), (44, 44), (w, 52)):
        qt.write(PX_YUV, bytes([0xAA]) * 0x4000)
        ipp_chain_setup(qt, w, h, PX_YUV, lofs, 96)
        qt.writel(IME + 0x90, uvlofs)
        ipp_chain_run(qt)
        qt.step(1000 * 1000)
        pics.append((qt.read(PX_YUV, lofs * h),
                     qt.read(PX_YUV + 0x2000, uvlofs * h // 2)))
    (y, uv), (sy, suv), (ny, nuv), (my, muv) = pics
    gap = bytes([0xAA]) * (52 - sce_line(w))
    check('luma: each line the stand-in of the plain one, the gap left',
          sy == b''.join(sce_pack(y[r * w:(r + 1) * w]) + gap
                         for r in range(h)), True)
    check('chroma too',
          suv == b''.join(sce_pack(uv[r * w:(r + 1) * w], True) + gap
                          for r in range(h // 2)), True)
    check('line offsets the stand-in does not fit: nothing written',
          sorted(set(ny + nuv)), [0xAA])
    check('one plane short, the other not (no such path): nothing written',
          sorted(set(my + muv)), [0xAA])
    for base in (IFE, DCE, IPE, IME):
        qt.writel(base + 0x00, 0)


def test_h26x_sce(qt, qemu):
    """NA51089's encoder reads a compressed source as IME writes it: the
    stand-in codes to the very stream of the picture it reads back as."""
    print('nvt-media: H.26x from a compressed (SCE) source')
    if not venc_codes(qemu, 'x264'):
        print('  built without x264, skipped')
        return
    w, h, qp = 320, 240, 26
    src, rec, bs, hdr, lst, nl = (0x2000000, 0x2200000, 0x2600000,
                                  0x2700000, 0x2710000, 0x2720000)
    y, uv = venc_source(0, w, h)
    head = venc_avc_seq(w // 16, h // 16) + venc_avc_slice(0, 0, qp, 1)
    qt.write(hdr, head)
    qt.write(lst, struct.pack('<3I', 1, hdr, len(head) | 8 << 28))
    streams = []
    for sce in (False, True):
        lofs = sce_pitch(w) if sce else w
        qt.write(src, sce_picture(y + uv, w, h) if sce else
                 sce_round_trip(y + uv, w, h))
        qt.writel(H26X + 0x000, 0x10)               # a new stream
        for off, val in {0x024: src, 0x028: src + lofs * h, 0x02C: rec,
                         0x034: rec + 0x40000, 0x068: nl, 0x06C: lst,
                         0x070: bs, 0x07C: 0x40000,
                         0x084: (lofs // 4) << 16 | lofs // 4,
                         0x0A0: 0xD if sce else 1, 0x0A8: h << 16 | w,
                         0x0B4: 0x10}.items():
            qt.writel(H26X + off, val)
        qt.writel(H26X + 0x004, 0xFFFFFFFF)
        qt.writel(H26X + 0x000, 0x100)
        for _ in range(500):                # the encoder runs in a thread
            qt.step(1000 * 1000)
            if qt.readl(H26X + 0x004) & 0x1001:
                break
            time.sleep(0.01)
        n = struct.unpack('<I', qt.read(nl, 4))[0]
        streams.append(qt.read(bs, min(n, 0x40000)) if n else b'')
    check("the driver's parameter sets, then a coded IDR slice, no filler",
          [x[0] & 0x1F for x in re.split(b'\0\0\0?\1', streams[0])[1:]],
          [7, 8, 5])
    check('the same stream from the stand-in', streams[1] == streams[0], True)
    venc_decode('H.264 SCE', streams[1], [sce_round_trip(y + uv, w, h)], w, h,
                True)


def test_ipp_list_mode_beside_the_sie(qt):
    print('nvt-media: a list-driven chain is not direct while the SIE runs')
    # lists can leave IME started with its source bit clear; IFE is not
    # in direct mode, so the SIE's frames must not reach IME
    qt.writel(IFE + 0x04, 0)
    qt.writel(IFE + 0x00, 0x2)
    qt.writel(IME + 0x04, 1 << 3)
    qt.writel(IME + 0x0C, 1 << 31 | 1 << 7)
    qt.writel(IME + 0x1C, 0xFFFFFFFF)
    qt.write(PX_YUV, bytes([0xAA]) * 64)
    qt.writel(IME + 0x00, 0x2)
    qt.writel(SIE + 0x00, 0x4)
    qt.step(2 * FRAME_NS)
    check('IME reports no frame and writes nothing, the single enables '
          'stay', (qt.readl(IME + 0x1C), qt.read(PX_YUV, 1)[0],
                   qt.readl(IME + 0x0C)), (0, 0xAA, 1 << 31 | 1 << 7))
    for base in (SIE, IME, IFE):
        qt.writel(base + 0x00, 0)
    qt.writel(IME + 0x0C, 0)


def jpeg_std_dht():
    """The Annex K Huffman tables, as the driver's JPEG header has them."""
    return bytes.fromhex(
        'ffc401a20000010501010101010100000000000000000102030405060708090a'
        '0b100002010303020403050504040000017d0102030004110512213141061351'
        '6107227114328191a1082342b1c11552d1f02433627282090a161718191a2526'
        '2728292a3435363738393a434445464748494a535455565758595a6364656667'
        '68696a737475767778797a838485868788898a92939495969798999aa2a3a4a5'
        'a6a7a8a9aab2b3b4b5b6b7b8b9bac2c3c4c5c6c7c8c9cad2d3d4d5d6d7d8d9da'
        'e1e2e3e4e5e6e7e8e9eaf1f2f3f4f5f6f7f8f9fa010003010101010101010101'
        '0000000000000102030405060708090a0b110002010204040304070504040001'
        '0277000102031104052131061241510761711322328108144291a1b1c1092333'
        '52f0156272d10a162434e125f11718191a262728292a35363738393a43444546'
        '4748494a535455565758595a636465666768696a737475767778797a82838485'
        '868788898a92939495969798999aa2a3a4a5a6a7a8a9aab2b3b4b5b6b7b8b9ba'
        'c2c3c4c5c6c7c8c9cad2d3d4d5d6d7d8d9dae2e3e4e5e6e7e8e9eaf2f3f4f5f6'
        'f7f8f9fa')


# ---- nvt-usb, nvt-otp -------------------------------------------------------

USB = 0xF0600000
USB_ALIAS = 0xFF600000
OTP = 0xF0660000


def test_usb(qt, stick):
    print('nvt-usb' + (' (a usb-storage stick)' if stick else ' (no device)'))
    if not stick:
        check('no device: PORTSC connect clear', qt.readl(USB + 0x30) & 1, 0)
        check('and OTG speed 0', qt.readl(USB + 0x80) >> 22 & 3, 0)
        return
    for base, where in ((USB, '0xF0600000'), (USB_ALIAS, '0xFF600000')):
        caps = qt.readl(base)
        check('%s: CAPLENGTH 0x10, EHCI 1.00' % where,
              (caps & 0xFF, caps >> 16), (0x10, 0x0100))
        check('%s: HCSPARAMS one port' % where, qt.readl(base + 4) & 0xF, 1)
    check('PORTSC at 0x30: the stick is connected',
          qt.readl(USB + 0x30) & 3, 3)
    check('OTG register [23:22]: high speed (ehci_port_speed)',
          qt.readl(USB + 0x80) >> 22 & 3, 2)
    qt.writel(USB + 0x80, 1 << 4)                       # A_BUS_REQ
    check('OTG register keeps what is written', qt.readl(USB + 0x80),
          (1 << 4) | (2 << 22))
    for off in (0x100, 0x1C8, 0x30C, 0x400, 0x1000 + 0x51 * 4):
        qt.writel(USB + off, 0x5A5A0000 | off)
    check('glue and PHY registers are storage',
          [qt.readl(USB + off) for off in (0x100, 0x400, 0x1144)],
          [0x5A5A0100, 0x5A5A0400, 0x5A5A1144])
    check('the alias reaches the same glue', qt.readl(USB_ALIAS + 0x400),
          0x5A5A0400)
    # ehci_hub_control SetPortFeature(RESET), then clear it
    qt.writel(USB + 0x30, (1 << 8))
    qt.writel(USB + 0x30, 0)
    check('a port reset enables the port', qt.readl(USB + 0x30) >> 2 & 1, 1)
    # A machine reset (the kernel's manual watchdog reset) clears the glue
    # as well as the EHCI.
    qt.writel(WDT + 0x00, 0x5A960112)
    qt.writel(WDT + 0x00, 0x5A960113)
    qt.writel(WDT + 0x0C, 1)
    qt.step(1000)
    check('a machine reset clears the glue, PHY and OTG bits',
          (qt.readl(USB + 0x400), qt.readl(USB + 0x1144),
           qt.readl(USB + 0x80) & 0x30), (0, 0, 0))
    check('and the EHCI: port disabled again',
          qt.readl(USB + 0x30) >> 2 & 1, 0)



def test_aic8800_usb(qemu):
    print('aic8800-wifi USB device')
    out = hmp(qemu, ['-M', 'nt98566,board=reolink-e1-pro', '-S',
                     '-device', 'aic8800-wifi'],
              ['info usb'])
    check('aic8800-wifi: the AIC8800 USB Wi-Fi device is on the bus',
          'AIC8800' in out, True)


def test_otp(qt):
    print('nvt-otp')
    check('powered down: not ready', qt.readl(OTP + 0x30) & 1, 0)
    qt.writel(OTP + 0x20, 1)
    check('efuse_open: CTRL bit 0, then STATUS bit 0',
          qt.readl(OTP + 0x30) & 1, 1)
    qt.writel(OTP + 0x04, 5)
    qt.writel(OTP + 0x20, 1 | (1 << 4))
    check('efuse_read: the start bit clears',
          qt.readl(OTP + 0x20) & (1 << 4), 0)
    check('STATUS bit 1: read done', qt.readl(OTP + 0x30) & 2, 2)
    check('a blank array reads 0', qt.readl(OTP + 0x08), 0)
    qt.writel(OTP + 0x30, 2)
    check('writing bit 1 back clears it', qt.readl(OTP + 0x30) & 2, 0)
    qt.writel(OTP + 0x20, 0)
    check('efuse_close: not ready again', qt.readl(OTP + 0x30) & 1, 0)


RNG = 0xF0680000
RNG_DONE = 0x600DD00E


def rng_words(qemu, tmp, seed, timeout=30):
    """Four data words read by a guest program under -seed.

    The reads come from the vCPU, whose thread -seed seeds.  qtest's
    accesses run in the main loop, which on macOS is a thread -seed
    does not reach.  The program writes RNG_DONE after the words; until
    it shows, the words may still be the RAM's zeros.
    """
    prog = [0xE300000C, 0xE34F0068,     # movw/movt r0, #0xF068000C
            0xE3001000, 0xE3401010,     # movw/movt r1, #0x00100000
            0xE3A02004,                 # mov   r2, #4
            0xE5903000,                 # 1: ldr r3, [r0]
            0xE4813004,                 #    str r3, [r1], #4
            0xE2522001,                 #    subs r2, r2, #1
            0x1AFFFFFB,                 #    bne 1b
            0xE30D300E, 0xE346300D,     # movw/movt r3, #RNG_DONE
            0xE5813000,                 # str r3, [r1]
            0xEAFFFFFE]                 # b .
    kernel = os.path.join(tmp, 'rng.bin')
    open(kernel, 'wb').write(struct.pack('<%dI' % len(prog), *prog))
    mon = os.path.join(tmp, 'rng-mon-%d.sock' % seed)
    if os.path.exists(mon):
        os.unlink(mon)
    p = subprocess.Popen([qemu, '-M', 'nt98566', '-kernel', kernel,
                          '-seed', str(seed), '-display', 'none',
                          '-nodefaults',
                          '-monitor', 'unix:%s,server=on,wait=off' % mon],
                         stdout=subprocess.DEVNULL,
                         stderr=subprocess.DEVNULL)
    words = None
    try:
        end = time.time() + timeout
        done = False
        while not done and time.time() < end and p.poll() is None:
            if not os.path.exists(mon):
                time.sleep(0.1)
                continue
            done = re.search(r'0*100010: 0x%08x' % RNG_DONE,
                             monitor(mon, 'xp /1wx 0x100010')) is not None
            if not done:
                time.sleep(0.1)
        check('-seed %d: the guest finishes its reads within %d s'
              % (seed, timeout), done, True)
        if done:
            m = re.search(r'0*100000: (.*)', monitor(mon, 'xp /4wx 0x100000'))
            words = m.group(1).split() if m else None
    finally:
        p.kill()
        p.wait()
    return words


def test_rng(qemu, tmp):
    print('nvt-rng')
    qt = QTest(qemu, 'nt98566')
    try:
        check('control out of reset', qt.readl(RNG) & ~(1 << 16), 0x00180070)
        qt.writel(RNG, qt.readl(RNG) | 0x300)
        check('control after nvt_rng_init() ORs CASR and POST',
              qt.readl(RNG) & ~(1 << 16), 0x00180370)
        words = [qt.readl(RNG + 0x0C) for _ in range(256)]
        check('256 data reads: no zero, no repeat',
              (0 in words, len(set(words))), (False, 256))
        ones = sum(bin(w).count('1') for w in words)
        check('about half the data bits set', 3800 < ones < 4400, True)
        check('0x04, 0x08 and 0x10 to 0x20 read 0',
              [qt.readl(RNG + o) for o in (4, 8, 0x10, 0x14, 0x18, 0x1C,
                                           0x20)], [0] * 7)
        ctrl = [qt.readl(RNG) for _ in range(1000)]
        done = sum(c >> 16 & 1 for c in ctrl)
        check('TDES_DONE in about one control read in ten',
              50 < done < 160, True)
        check('and nothing else in control moves',
              sorted({c & ~(1 << 16) for c in ctrl}), [0x00180370])
        qt.writel(RNG, 0x00180370 | (1 << 16))
        check('a write of TDES_DONE does not stick',
              sum(qt.readl(RNG) >> 16 & 1 for _ in range(200)) < 60, True)
    finally:
        qt.close()
    first = rng_words(qemu, tmp, 7)
    check('a guest reads words', first is not None and
          '0x00000000' not in first, True)
    check('-seed repeats them', rng_words(qemu, tmp, 7), first)
    check('another seed, other words', rng_words(qemu, tmp, 8) != first, True)


# ---- flash boot ROM ----------------------------------------------------

def fdt_blob(tree):
    """Flatten {name: {prop: bytes | {child...}}} into a DTB."""
    strings = bytearray()
    struct_ = bytearray()

    def string(name):
        i = strings.find(name.encode() + b'\0')
        if i < 0:
            i = len(strings)
            strings.extend(name.encode() + b'\0')
        return i

    def node(name, body):
        struct_.extend(struct.pack('>I', 1) + name.encode() + b'\0')
        while len(struct_) % 4:
            struct_.append(0)
        for k, v in body.items():
            if isinstance(v, bytes):
                struct_.extend(struct.pack('>III', 3, len(v), string(k)) + v)
                while len(struct_) % 4:
                    struct_.append(0)
        for k, v in body.items():
            if isinstance(v, dict):
                node(k, v)
        struct_.extend(struct.pack('>I', 2))

    node('', tree)
    struct_.extend(struct.pack('>I', 9))
    rsv = b'\0' * 16
    off_rsv = 40
    off_struct = off_rsv + len(rsv)
    off_strings = off_struct + len(struct_)
    total = off_strings + len(strings)
    hdr = struct.pack('>10I', 0xD00DFEED, total, off_struct, off_strings,
                      off_rsv, 17, 16, 0, len(strings), len(struct_))
    return hdr + rsv + bytes(struct_) + bytes(strings)


def cells(*v):
    return struct.pack('>%dI' % len(v), *v)


def lz_pack(data, marker=0xF7):
    """BCL's LZ77: literals, marker escapes, (length, offset) references."""
    def var(v):
        out = [v & 0x7F]
        v >>= 7
        while v:
            out.append(0x80 | (v & 0x7F))
            v >>= 7
        return bytes(reversed(out))
    out = bytearray([marker])
    i = 0
    while i < len(data):
        # a reference back to a 64-byte-aligned repeat, when there is one
        if i >= 64 and data[i:i + 64] == data[i - 64:i]:
            n = 64
            while i + n < len(data) and data[i + n] == data[i + n - 64]:
                n += 1
            out += bytes([marker]) + var(n) + var(64)
            i += n
            continue
        out.append(data[i])
        if data[i] == marker:
            out.append(0)
        i += 1
    return bytes(out)


def make_boot_image(path, part_size=0x40000, bcl=None, nand=False):
    rng = random.Random(7)
    head = bytes(rng.randrange(256) for _ in range(300)) + b'\xf7' * 3
    payload = head + head[-64:] * 40 + bytes(range(256))
    packed = lz_pack(payload)
    if bcl is None:
        bcl = b'BCL1' + struct.pack('>III', 9, len(payload), len(packed)) + \
            packed
    tree = {
        'nvt_memory_cfg': {
            '#address-cells': cells(1), '#size-cells': cells(1),
            'fdt': {'reg': cells(0x100000, 0x100000)},
            'shmem': {'reg': cells(0x200000, 0x100000)},
            'uboot': {'reg': cells(0x3900000, 0x6C0000)},
        },
        ('nand@f0400000' if nand else 'nor@f0400000'): {
            'compatible': b'nvt,nvt_spinand\0' if nand else
                          b'nvt,nvt_spinor\0',
            '#address-cells': cells(2), '#size-cells': cells(2),
            'partition_uboot': {'reg': cells(0, 0xC0000 if nand else 0x50000,
                                             0, part_size)},
        },
    }
    dtb = fdt_blob(tree)
    if nand:
        # cfg_566_IPCAM1_EVB: the tree in block 2, U-Boot as built
        img = bytearray(b'\xff' * NAND_SIZE)
        img[0x40000:0x40000 + len(dtb)] = dtb
        img[0xC0000:0xC0000 + len(payload)] = payload
    else:
        img = bytearray(b'\xff' * (8 << 20))
        img[0x10000:0x10000 + len(dtb)] = dtb
        img[0x50000:0x50000 + len(bcl)] = bcl
    open(path, 'wb').write(img)
    return payload, dtb


def test_boot_rom(qemu, tmp):
    print('flash boot ROM')
    path = os.path.join(tmp, 'boot.bin')
    payload, dtb = make_boot_image(path)
    qt = QTest(qemu, 'nt98562,flash-file=' + path)
    try:
        def ram(a, n):
            return b''.join(qt.readl(a + i).to_bytes(4, 'little')
                            for i in range(0, n, 4))[:n]
        check('U-Boot unpacked from BCL1 at /nvt_memory_cfg/uboot',
              ram(0x3900000, len(payload)), payload)
        check('device tree copied to /nvt_memory_cfg/fdt',
              ram(0x100000, len(dtb)), dtb)
        shm = ram(0x200000, 48)
        check('SHMINFO says LD_NVT', shm[:6], b'LD_NVT')
        check('and points at the device tree',
              struct.unpack_from('<I', shm, 44)[0], 0x100000)
        check('a branch to U-Boot at 0',
              (qt.readl(0), qt.readl(4)) == (0xE51FF004, 0x3900000), True)
    finally:
        qt.close()
    def refused(img, what):
        out = subprocess.run([qemu, '-M', 'nt98562,flash-file=' + img,
                              '-display', 'none', '-nodefaults', '-S'],
                             capture_output=True, text=True, timeout=30)
        # exit(1) with a message, not a signal
        check(what, out.returncode == 1 and
              ('novatek:' in out.stderr or 'nvt-flash:' in out.stderr), True)

    blank = os.path.join(tmp, 'blank.bin')
    open(blank, 'wb').write(b'\xff' * (8 << 20))
    refused(blank, 'an image without a device tree is refused')
    bad = os.path.join(tmp, 'bad.bin')
    make_boot_image(bad, part_size=0)
    refused(bad, 'a zero-length uboot partition is refused')
    make_boot_image(bad, part_size=8, bcl=b'BCL1\0\0\0\x09')
    refused(bad, 'a BCL1 partition shorter than its header is refused')
    make_boot_image(bad, bcl=b'BCL1' + struct.pack('>III', 9, 0xF0000000, 8) +
                    b'\xf7' * 8)
    refused(bad, 'a BCL1 header declaring 3.75 GiB is refused')
    open(bad, 'wb').write(b'\xff' * (100 << 20))
    refused(bad, 'a 100 MiB image, neither NOR nor NAND, is refused')
    out = subprocess.run([qemu, '-M', 'nt98566,flash-file=' + blank +
                          ',flash-jedec=0xCD7000',
                          '-display', 'none', '-nodefaults', '-S'],
                         capture_output=True, text=True, timeout=30)
    check('an 8 MiB image under a NAND flash-jedec is refused',
          out.returncode == 1 and 'does not fit flash-jedec' in out.stderr,
          True)

    # BCL1 algorithm 11, as "bfc c lzma" writes it: an LZMA "alone"
    # stream with the unpacked size filled in.
    lz = os.path.join(tmp, 'boot-lzma.bin')
    rng = random.Random(11)
    payload = bytes(rng.randrange(256) for _ in range(5000)) * 3
    alone = bytearray(lzma.compress(payload, format=lzma.FORMAT_ALONE))
    alone[5:13] = struct.pack('<Q', len(payload))
    make_boot_image(lz, bcl=b'BCL1' + struct.pack('>III', 11, len(payload),
                                                  len(alone)) + alone)
    qt = QTest(qemu, 'nt98562,flash-file=' + lz)
    try:
        check('U-Boot unpacked from BCL1 algorithm 11 (LZMA)',
              qt.read(0x3900000, len(payload)), payload)
    finally:
        qt.close()
    alone[-200:] = bytes(200)
    make_boot_image(bad, bcl=b'BCL1' + struct.pack('>III', 11, len(payload),
                                                   len(alone)) + alone)
    refused(bad, 'a BCL1 LZMA U-Boot that does not unpack is refused')
    os.unlink(lz)

    # Xiongmai's NA51089 layout: no fdt partition, the tree inside the
    # loader behind "XMFDT562", U-Boot LZMA-packed in partition_boot.
    xm = os.path.join(tmp, 'boot-xm.bin')
    payload = bytes(rng.randrange(256) for _ in range(3000)) * 2
    dtb = fdt_blob({
        'nvt_memory_cfg': {
            '#address-cells': cells(1), '#size-cells': cells(1),
            'fdt': {'reg': cells(0x100000, 0x100000)},
            'shmem': {'reg': cells(0x200000, 0x100000)},
            'uboot': {'reg': cells(0x3900000, 0x6C0000)},
        },
        'nor@f0400000': {
            'compatible': b'nvt,nvt_spinor\0',
            '#address-cells': cells(2), '#size-cells': cells(2),
            'partition_loader': {'reg': cells(0, 0, 0, 0x10000)},
            'partition_boot': {'reg': cells(0, 0x10000, 0, 0x30000),
                               'lzma': b''},
        },
    })
    img = bytearray(b'\xff' * (8 << 20))
    img[0:0x100] = bytes(rng.randrange(256) for _ in range(0x100))
    img[0x8000:0x8008] = b'XMFDT562'
    img[0x8008:0x8008 + len(dtb)] = dtb
    packed = lzma.compress(payload, format=lzma.FORMAT_ALONE)
    img[0x10000:0x10000 + len(packed)] = packed
    open(xm, 'wb').write(img)
    qt = QTest(qemu, 'nt98562,flash-file=' + xm)
    try:
        check('Xiongmai: the device tree found in the loader',
              qt.read(0x100000, len(dtb)), dtb)
        check('and the LZMA partition_boot unpacked as U-Boot',
              qt.read(0x3900000, len(payload)), payload)
    finally:
        qt.close()
    img[0x10000:0x10000 + len(packed)] = payload[:len(packed)]
    open(bad, 'wb').write(img)
    refused(bad, 'a partition marked lzma that is not LZMA is refused')
    os.unlink(xm)

    nand = os.path.join(tmp, 'boot-nand.bin')
    payload, dtb = make_boot_image(nand, nand=True)
    qt = QTest(qemu, 'nt98566,flash-file=' + nand)
    try:
        check('NAND: the plain U-Boot copied to /nvt_memory_cfg/uboot',
              qt.read(0x3900000, len(payload)), payload)
        check('the device tree from block 2', qt.read(0x100000, len(dtb)),
              dtb)
        check('SHMINFO boot.LdStorage: SPI NAND',
              struct.unpack_from('<H', qt.read(0x200000 + 42, 2))[0], 2)
    finally:
        qt.close()
    os.unlink(nand)


# ---- nt98533: NS02501 ----------------------------------------------------

def test_nt98533(qemu, tmp):
    """NA51089's blocks at NA51089's addresses around a GIC-400, and the
    SDK NOR layout's flash boot (FDT at 0x10000, plain U-Boot)."""
    print('nt98533 (NS02501)')
    path = os.path.join(tmp, 'ns02501.bin')
    payload, dtb = make_boot_image(path, bcl=b'')
    img = bytearray(open(path, 'rb').read())
    rng = random.Random(533)
    payload = bytes(rng.randrange(256) for _ in range(4096))
    img[0x50000:0x50000 + len(payload)] = payload
    open(path, 'wb').write(img)
    qt = QTest(qemu, 'nt98533,flash-file=' + path)
    try:
        check('chip ID 0x5521 (CHIP_NS02501) in TOP_VERSION[31:16]',
              qt.readl(TOP + 0xF0) >> 16, 0x5521)
        typer = qt.readl(0xFFF01004)
        check('GIC-400 distributor at 0xFFF01000: 128 SPIs, two CPUs',
              (typer & 0x1F, (typer >> 5) & 7), (4, 1))
        qt.writel(0xF0090104, 0x12345678)
        check('core communicator command buffer keeps its value',
              qt.readl(0xF0090104), 0x12345678)
        check('UART 0 at 0xF0290000 (16550 LSR: THR empty)',
              qt.readl(0xF0290014) & 0x60, 0x60)
        check('plain U-Boot copied to /nvt_memory_cfg/uboot',
              qt.read(0x3900000, len(payload)), payload)
        check('SHMINFO at /nvt_memory_cfg/shmem says LD_NVT',
              qt.read(0x200000, 6), b'LD_NVT')
        check('a branch to U-Boot at 0',
              (qt.readl(0), qt.readl(4)) == (0xE51FF004, 0x3900000), True)
    finally:
        qt.close()
    out = subprocess.run([qemu, '-M', 'nt98533', '-display', 'none',
                          '-nodefaults', '-kernel', path],
                         capture_output=True, text=True, timeout=30)
    check('-kernel without a board tree is refused',
          out.returncode == 1 and 'needs a board device tree' in out.stderr,
          True)
    os.unlink(path)


# ---- nt98332: the NA51103 flash boot ----------------------------------

NA51103_UBOOT = 0x1E000000


def make_nt98332_image(path, uboot_part):
    """A 16 MiB NOR laid out as Xiongmai's NA51103 images are: the device
    tree LZMA-packed behind "XMFDT32G" at 0x10000, U-Boot in
    partition_boot at 0x20000."""
    tree = {
        '#address-cells': cells(2), '#size-cells': cells(2),
        'nvt_memory_cfg': {
            '#address-cells': cells(1), '#size-cells': cells(1),
            'fdt': {'reg': cells(0x100000, 0x100000)},
            'shmem': {'reg': cells(0xA00000, 0x100000)},
            'uboot': {'reg': cells(NA51103_UBOOT, 0x2000000)},
        },
        'nor@2,f0180000': {
            'compatible': b'nvt,nvt_spinor\0',
            '#address-cells': cells(2), '#size-cells': cells(2),
            'partition_boot': {'reg': cells(0, 0x20000, 0, 0x40000)},
        },
    }
    dtb = fdt_blob(tree)
    packed = lzma.compress(dtb, format=lzma.FORMAT_ALONE)
    img = bytearray(b'\xff' * (16 << 20))
    img[0x10000:0x10008] = b'XMFDT32G'
    img[0x10008:0x10008 + len(packed)] = packed
    img[0x20000:0x20000 + len(uboot_part)] = uboot_part
    open(path, 'wb').write(img)
    return dtb


def test_nt98332_boot(qemu, tmp):
    print('nt98332 flash boot')
    path = os.path.join(tmp, 'nt98332.bin')
    rng = random.Random(11)
    # an AArch64 U-Boot's head: b reset, nop, then _TEXT_BASE as a quad
    head = struct.pack('<IIQ', 0x1400000A, 0xD503201F, NA51103_UBOOT)
    payload = head + bytes(rng.randrange(256) for _ in range(4096)) * 4

    def boot(part, what, want):
        dtb = make_nt98332_image(path, part)
        qt = QTest(qemu, 'nt98332,flash-file=' + path)
        try:
            check(what, qt.read(NA51103_UBOOT, len(want)), want)
            check('  the device tree unpacked to /nvt_memory_cfg/fdt',
                  qt.read(0x100000, len(dtb)), dtb)
            check('  SHMINFO says LD_NVT', qt.read(0xA00000, 6), b'LD_NVT')
            check('  an AArch64 branch to U-Boot at 0',
                  struct.unpack('<IIQ', qt.read(0, 16)),
                  (0x58000041, 0xD61F0020, NA51103_UBOOT))
        finally:
            qt.close()

    boot(lzma.compress(payload, format=lzma.FORMAT_ALONE),
         'U-Boot unpacked from LZMA (end marker, size unknown)', payload)
    boot(lzma.compress(payload, format=lzma.FORMAT_ALONE,
                       filters=[{'id': lzma.FILTER_LZMA1,
                                 'dict_size': 3 << 20}]),
         'LZMA with a 3 MiB dictionary', payload)
    boot(payload, 'a plain AArch64 U-Boot is not taken for LZMA', payload)
    bad = bytearray(lzma.compress(payload, format=lzma.FORMAT_ALONE))
    bad[64:96] = bytes(32)
    boot(bytes(bad), 'LZMA that does not unpack falls back to plain',
         bytes(bad[:4096]))
    os.unlink(path)


def dtb_path(tmp, dtb):
    path = os.path.join(tmp, 'board.dtb')
    with open(path, 'wb') as f:
        f.write(dtb)
    return path


def test_nt98331_a32(qemu, tmp):
    """NA51103 in AArch32 (nt98331, an alias of nt98332), as Xiongmai's
    AHB80N04R-MH-V3 / NBD80N32RA-KL-V3 lay their NOR out: the tree
    LZMA-packed behind "BCL1" inside the loader's 64 KiB (at +0xD904 on
    the boards), its /nvt_info naming an _a32 U-Boot; U-Boot LZMA-packed
    at 0x10000.  aarch32=auto takes the tree's word for it."""
    print('nt98331: NA51103 in AArch32 (the loader-packed tree)')
    path = os.path.join(tmp, 'nt98331.bin')
    ub = 0xE000000
    tree = {
        '#address-cells': cells(2), '#size-cells': cells(2),
        'nvt_info': {
            'NVT_CFG_UBOOT_CFG': b'nvt-na51103_a32_nor_defconfig\0',
        },
        'nvt_memory_cfg': {
            '#address-cells': cells(1), '#size-cells': cells(1),
            'fdt': {'reg': cells(0x100000, 0x100000)},
            'shmem': {'reg': cells(0xA00000, 0x100000)},
            'uboot': {'reg': cells(ub, 0x1F80000)},
        },
        'nor@f0180000': {
            'compatible': b'nvt,nvt_spinor\0',
            '#address-cells': cells(2), '#size-cells': cells(2),
            'partition_boot': {'reg': cells(0, 0x10000, 0, 0x40000)},
        },
    }
    dtb = fdt_blob(tree)
    rng = random.Random(331)
    # an ARMv7 U-Boot's head: b reset, then ldr pc vectors
    payload = struct.pack('<II', 0xEA0003FE, 0xE59FF014) + \
        bytes(rng.randrange(256) for _ in range(4096)) * 4
    img = bytearray(b'\xff' * (16 << 20))
    img[0:0x10000] = bytes(0x10000)         # no loader header: the stand-in
    packed = lzma.compress(dtb, format=lzma.FORMAT_ALONE)
    img[0xD904:0xD908] = b'BCL1'
    img[0xD908:0xD908 + len(packed)] = packed
    part = lzma.compress(payload, format=lzma.FORMAT_ALONE)
    img[0x10000:0x10000 + len(part)] = part
    open(path, 'wb').write(img)

    qt = QTest(qemu, 'nt98331,flash-file=' + path)
    try:
        check('the tree found LZMA-packed in the loader, at fdt',
              qt.read(0x100000, len(dtb)), dtb)
        check('U-Boot unpacked to /nvt_memory_cfg/uboot',
              qt.read(ub, len(payload)), payload)
        check('an AArch32 branch to U-Boot at 0 (ldr pc)',
              struct.unpack('<II', qt.read(0, 8)), (0xE51FF004, ub))
        typer = qt.readl(0xFFF01004)
        check('the GIC at 0xFFF01000 (the 32-bit view): two CPUs',
              (typer >> 5) & 7, 1)
        check('UART 0 at 0xF0280000 (16550 LSR: THR empty)',
              qt.readl(0xF0280014) & 0x60, 0x60)
    finally:
        qt.close()
    qt = QTest(qemu, 'nt98332,aarch32=off,flash-file=' + path)
    try:
        check('aarch32=off: the AArch64 stand-in (ldr x1; br x1)',
              struct.unpack('<II', qt.read(0, 8)), (0x58000041, 0xD61F0020))
    finally:
        qt.close()

    # the tree's property is the flash's bytes: no NUL promised
    tree['nvt_info']['NVT_CFG_UBOOT_CFG'] = b'nvt-na51103_a32'
    dtb = fdt_blob(tree)
    packed = lzma.compress(dtb, format=lzma.FORMAT_ALONE)
    img[0xD908:0xD908 + len(packed)] = packed
    open(path, 'wb').write(img)
    qt = QTest(qemu, 'nt98331,flash-file=' + path)
    try:
        check('an _a32 config with no NUL after it is still AArch32',
              struct.unpack('<II', qt.read(0, 8)), (0xE51FF004, ub))
        check('MAC 1 at 0xF0450000 (the AHB80N04R-MH-V3\'s eth1)',
              qt.readl(0xF0450110) == qt.readl(0xF0440110) != 0, True)
    finally:
        qt.close()
    os.unlink(path)

    # -kernel: the image says which; an ARM zImage is AArch32
    zimg = os.path.join(tmp, 'zImage')
    with open(zimg, 'wb') as f:
        f.write(struct.pack('<9I', *([0xE1A00000] * 8 + [0xEA000002])) +
                struct.pack('<III', 0x016F2818, 0, 0x1000) +
                bytes(0x1000 - 48))
    qt = QTest(qemu, 'nt98331', ['-kernel', zimg, '-dtb', dtb_path(tmp, dtb)])
    try:
        typer = qt.readl(0xFFF01004)
        check('-kernel with a zImage: AArch32, the GIC in the 32-bit view, '
              'two CPUs', (typer >> 5) & 7, 1)
        check('  the second core in QEMU\'s pen on cpu-release-addr',
              qt.readl(0xF0011200), 0)
    finally:
        qt.close()
    os.unlink(zimg)
    out = subprocess.run([qemu, '-M', 'nt98633,aarch32=on', '-display', 'none',
                          '-nodefaults'], capture_output=True, text=True,
                         timeout=30)
    check('nt98633 has no aarch32= (NA51103 only)',
          out.returncode != 0 and 'aarch32' in out.stderr, True)


def test_nt98633(qemu, tmp):
    """NA51090 (nt98633): NA51103's machine with the blocks moved, and a
    U-Boot packed as its SDK packs it: BCL1 algorithm 11, LZMA "alone"
    whose 64-bit size field holds the 32-bit length twice."""
    print('nt98633 (NA51090)')
    path = os.path.join(tmp, 'nt98633.bin')
    rng = random.Random(633)
    head = struct.pack('<IIQ', 0x1400000A, 0xD503201F, NA51103_UBOOT)
    payload = head + bytes(rng.randrange(256) for _ in range(4096)) * 4
    stream = bytearray(lzma.compress(payload, format=lzma.FORMAT_ALONE,
                                     filters=[{'id': lzma.FILTER_LZMA1,
                                               'dict_size': 1 << 20}]))
    stream[5:13] = struct.pack('<II', len(payload), len(payload))
    part = (b'BCL1' + struct.pack('>III', 0x4DD7000B, len(payload),
                                  len(stream)) + bytes(stream))
    make_nt98332_image(path, part)
    qt = QTest(qemu, 'nt98633,flash-file=' + path)
    try:
        check('U-Boot unpacked from BCL1 LZMA with the doubled size',
              qt.read(NA51103_UBOOT, len(payload)), payload)
        check('chip ID 0xBC21 (CHIP_NA51090) in TOP_VERSION[31:16]',
              qt.readl(0x2F00100F0) >> 16, 0xBC21)
        typer = qt.readl(NA51103_GICD + 4)
        check('GIC-400: four CPUs (the A53s; no loader here, so the stand-in)',
              (typer >> 5) & 7, 3)
        qt.writel(0x2F0510004, 0x0B)
        check('thermal at 0x2_F0510000 (45 C = trim 231 + 12)',
              qt.readl(0x2F0510008), 0xF3)
        check('UART 4 at 0x2_F02C0000 (16550 LSR: THR empty)',
              qt.readl(0x2F02C0014) & 0x60, 0x60)
        phy = 0x2F06E8000
        qt.writel(phy + 0x3F8, 3)
        qt.writel(phy + 0x00, 3)
        check('PHY at 0x2_F06E8000, page 3: the lane sweep done, 0x01 = '
              '0x78, no errors', (qt.readl(phy) & 0x80, qt.readl(phy + 4),
                                  qt.readl(phy + 8)), (0x80, 0x78, 0))
        check('page 3 0x70..0x73: the burst read back, the first pattern 0xAA',
              [qt.readl(phy + 4 * r) for r in range(0x70, 0x74)],
              [0xFF, 0, 0xFF, 0])
        qt.writel(phy + 0x3F8, 0)
        # PHY command 11 (0x2C [3:0] 5, 0x2B bit 7) with 0x55 in 0x29
        qt.writel(phy + 0x29 * 4, 0x55)
        qt.writel(phy + 0x2B * 4, 0x80)
        qt.writel(phy + 0x2C * 4, 0xE5)
        qt.writel(phy + 0x3F8, 3)
        check('command 11 sets the pattern the compare bytes read back',
              [qt.readl(phy + 4 * r) for r in range(0x70, 0x74)],
              [0, 0xFF, 0, 0xFF])
        def gate(coarse, fine):
            qt.writel(phy + 0x3F8, 2)
            qt.writel(phy + 0xBB * 4, coarse)
            qt.writel(phy + 0x3F8, 0)
            qt.writel(phy + 0xD2 * 4, fine)
            return (qt.readl(phy + 0xB5 * 4) >> 4 & 1,
                    qt.readl(phy + 0xB6 * 4) & 1)
        # lane 0 at coarse * 16 + ((fine - 13) & 15)
        check('QSEN lane 0: level 1 and gate 1 at 0x13, below the edge',
              gate(1, 0), (1, 1))
        check('the level 0 and the gate 1 at 0x15, past the edge',
              gate(1, 2), (0, 1))
        check('both 0 at 0x18, past the gate', gate(1, 5), (0, 0))
        qt.writel(0x2F0160100, 0x01F00000)
        qt.writel(0x2F0160104, 0x2)
        check('CG PLL2 (0x2_F00244A0): 0x42AAAA, 400 MHz, not NA51089\'s 470',
              [qt.readl(0x2F00244A0 + 4 * i) & 0xFF for i in range(3)],
              [0xAA, 0xAA, 0x42])
        check('core communicator 0x100: one 64-bit load reads both words',
              qt.cmd('readq 0x2f0160100'), 'OK 0x0000000201f00000')
        cap = qt.readl(0x2F0580000)
        check('USB 3 at 0x2_F0580000: an xHCI (CAPLENGTH 0x40, HCIVERSION 1.0)',
              (cap & 0xFF, cap >> 16), (0x40, 0x100))
        v0, v1 = qt.readl(0x2F0210110), qt.readl(0x2F0200110)
        check('Ethernet MACs at 0x2_F0210000 and 0x2_F0200000 (EQoS '
              'version)', v0 == v1 and v0 != 0, True)
        test_na51090_media(qt, qemu)
    finally:
        qt.close()
    os.unlink(path)


def h26xdec_decodes(qemu):
    """Whether the decoder was built with libavcodec: its read-only
    "libavcodec" property, whose description -device help lists."""
    out = subprocess.run([qemu, '-M', 'none', '-device', 'nvt-h26xdec,help'],
                         capture_output=True, text=True).stdout
    return any('libavcodec=' in line and 'read-only, on:' in line
               for line in out.splitlines())


def test_na51090_media(qt, qemu):
    """NA51090's decoder layout (h26xdec.ko v0.1.45), its second VPE (the
    VPEL) and the VPE's registers as its kdrv_vpe uses them."""
    print('nt98633: decoder, VPE and VPEL')
    dec, ll = NA51103_DEC, 0x01000000

    def cmd(op, off, val):
        return struct.pack('<II', (op << 28) | off, val)
    qt.writel(dec + 0x6000, 0x10007)
    check('the H.264 AD stage (0x6000): a reset clears itself, reads done',
          (qt.readl(dec + 0x6000) & 7, qt.readl(dec + 0x6000) >> 16 & 1),
          (0, 1))
    qt.writel(dec + 0x8000, 1)
    check('the list wrapper is at 0x8000: reset done in 0x8008 bit 31',
          qt.readl(dec + 0x8008) >> 31, 1)
    qt.writel(dec + 0x8000, 0)
    lst = (cmd(0xC, 0, ll + 8) +                 # link to the next entry
           cmd(0, 0x4000, 0x180) +
           cmd(0, 0x6038, 0x113) +               # AD's interrupt enable
           cmd(0, 0x6838, 0x103) +               # BIN's
           cmd(0, 0x603C, 0x103) +               # clear the flags
           cmd(0, 0x683C, 0x103) +
           cmd(0, 0x6840, 0x02000000) +          # picture Y
           cmd(0, 0x6000, 6) +                   # AD
           cmd(0, 0x6800, 6) +                   # BIN: the job starts
           cmd(0xC, 0, 0xFFFFFFF0))              # end of the job
    qt.write(ll, lst)
    qt.writel(dec + 0x8004, ll)
    qt.writel(dec + 0x8000, 2)
    check('no flag before the job is done', qt.readl(dec + 0x603C) & 1, 0)
    qt.step(5 * 1000 * 1000)
    check('the list ran to its end (0x801C = -16)', qt.readl(dec + 0x801C),
          0xFFFFFFF0)
    check('the register writes landed', qt.readl(dec + 0x6840), 0x02000000)
    check('done in both stages\' flags (0x603C, 0x683C)',
          (qt.readl(dec + 0x603C), qt.readl(dec + 0x683C)), (1, 1))
    check('nothing at NA51103\'s 0x184C', qt.readl(dec + 0x184C), 0)
    check('SPI 9 raised', na51103_pending(qt, 9), True)
    qt.writel(dec + 0x603C, 1)
    check('one stage taken: still up', na51103_pending(qt, 9), True)
    qt.writel(dec + 0x683C, 1)
    check('both written back (VPU_ClearInterrupt): the line drops',
          na51103_pending(qt, 9), False)

    # a real picture: fake-ipcam's 64x48 pattern IDR, its picture to 0x6840 /
    # 0x6844 at 0x6808's strides (x4), and the extra write's half-size copy
    # (0x8040): 2 + 2114 / 65536 = 63 / 31 across, 47 / 23 down
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(
        __file__)), '../../qemu-boot'))
    import importlib
    sys.dont_write_bytecode = True
    cam = importlib.import_module('fake-ipcam')
    idr = cam.H264Pattern(64, 48).picture()[0]
    bs, desc, pic, sub = 0x01100000, 0x010F0000, 0x01200000, 0x01300000
    qt.write(bs, idr)
    qt.write(desc, struct.pack('<III', 1, bs, len(idr)))
    qt.write(pic, b'\x00' * 64)
    qt.write(sub, b'\x00' * 32)
    lst = (cmd(0xC, 0, ll + 8) +
           cmd(0, 0x602C, desc) + cmd(0, 0x6004, 0x00300040) +
           cmd(0, 0x6808, (64 * 4) << 16 | 64 * 4) +
           cmd(0, 0x6840, pic) + cmd(0, 0x6844, pic + 64 * 48) +
           cmd(0, 0x8040, 1) + cmd(0, 0x8044, sub) +
           cmd(0, 0x8048, sub + 32 * 24) + cmd(0, 0x804C, 32 << 16 | 32) +
           cmd(0, 0x8050, 0x0202) + cmd(0, 0x8054, 2849 << 16 | 2114) +
           cmd(0, 0x6000, 6) + cmd(0, 0x6800, 6) +
           cmd(0xC, 0, 0xFFFFFFF0))
    qt.write(ll, lst)
    qt.writel(dec + 0x8000, 2)
    qt.step(5 * 1000 * 1000)
    qt.writel(dec + 0x603C, 1)
    qt.writel(dec + 0x683C, 1)
    if not h26xdec_decodes(qemu):
        print('  decoding skipped: built without libavcodec')
    else:
        check('the picture decoded to 0x6840: white bar, then yellow (Y)',
              (qt.read(pic, 1), qt.read(pic + 8, 1)), (b'\xeb', b'\xd2'))
        check('the extra write\'s copy, half each way: the same bars at '
              'x 0 and 4', (qt.read(sub, 1), qt.read(sub + 4, 1)),
              (b'\xeb', b'\xd2'))
        check('and its UV at 0x8048 (the yellow bar\'s U, V)',
              qt.read(sub + 32 * 24 + 4, 2), b'\x10\x92')
        # a factor below 1 would be a copy larger than its source: none
        qt.write(sub, b'\x00' * 32)
        qt.write(ll, lst.replace(cmd(0, 0x8054, 2849 << 16 | 2114),
                                 cmd(0, 0x8054, 0)).replace(
                                     cmd(0, 0x8050, 0x0202),
                                     cmd(0, 0x8050, 0)))
        qt.writel(dec + 0x8000, 2)
        qt.step(5 * 1000 * 1000)
        qt.writel(dec + 0x603C, 1)
        qt.writel(dec + 0x683C, 1)
        check('an extra write scaled up (factor 1/65536) writes nothing',
              qt.read(sub, 1), b'\x00')

    # a list writing past the decoder's 40 KiB is dropped, not stored
    qt.write(ll, cmd(0xC, 0, ll + 8) + cmd(0, 0x7FFFC, 0xDEADBEEF) +
             cmd(0xC, 0, 0xFFFFFFF0))
    qt.writel(dec + 0x8000, 2)
    qt.step(5 * 1000 * 1000)
    check('a list write to 0x7FFFC is dropped (QEMU lives on)',
          qt.readl(dec + 0x801C), 0xFFFFFFF0)
    qt.writel(dec + 0x603C, 1)
    qt.writel(dec + 0x683C, 1)

    vpel, src, dst = 0x2F0420000, 0x01200000, 0x01400000
    fw, fh = 64, 32

    def job(base, regs):
        lst = b''.join(struct.pack('<II', v, 0x8F000000 | off)
                       for off, v in regs)
        lst += struct.pack('<II', 0, 0)
        qt.write(ll, lst)
        qt.writel(base + 0x300, ll)
        qt.writel(base + 0x000, 0x80000000)
        qt.step(5 * 1000 * 1000)

    frame = [(0x050C, fh << 16 | fw), (0x0360, dst), (0x0364, 0)]
    qt.writel(vpel + 0x404, 5)
    job(vpel, frame + [(0x0008, 0), (0x0260, 0x00804010),
                       (0x0604, fw << 16), (0x0508, fh), (0x0510, 0)])
    check('the VPEL (0x2_F0420000) runs a fill job, the window\'s width '
          'from 0x604 [28:16]', qt.read(dst + fw - 2, 2), b'\x10\x10')
    check('it reports done (frame end, list end)',
          qt.readl(vpel + 0x400) & 5, 5)
    check('SPI 1 raised', na51103_pending(qt, 1), True)
    qt.writel(vpel + 0x400, 5)
    check('written back: the line drops', na51103_pending(qt, 1), False)

    # a reduced copy, compressed (format 3): the decoder's stand-in keeps
    # each row resampled to the driver's stride, (32 * 3 / 4 + 15) & ~15
    # = 32 samples for 8 pixels; its UV after 4 such rows
    qt.write(src, bytes(range(32)) * 4)
    qt.write(src + 32 * 4, b'\x11\x22' * 32)
    job(vpel, frame + [(0x0008, 0xC00), (0x0010, 4 << 16 | 8),
                       (0x001C, 8 << 16 | 4), (0x0308, src),
                       (0x030C, 0), (0x0800, 8),
                       (0x0604, 4 << 16 | 8), (0x0508, 2), (0x0510, 4)])
    check('a compressed copy scales from its stand-in, at the window\'s '
          'x (0x604 [11:0]) and y (0x510 [12:0])',
          qt.read(dst + 4 * fw + 8, 4), bytes([0, 8, 16, 24]))
    check('its UV from after the stand-in\'s rows',
          qt.read(dst + fw * fh + 2 * fw + 8, 4), b'\x11\x22\x11\x22')
    qt.write(dst + 4 * fw + 8, b'\x55' * 4)
    job(vpel, frame + [(0x0008, 0xC00), (0x0010, 4 << 16 | 1),
                       (0x001C, 0), (0x0308, src), (0x0800, 1),
                       (0x0604, 4 << 16 | 8), (0x0508, 2), (0x0510, 4)])
    check('a 1-pixel-wide compressed source is refused (no division by '
          'zero)', qt.read(dst + 4 * fw + 8, 4), b'\x55' * 4)


# ---- nt98332: decoder and VPE link lists ------------------------------

NA51103_DEC = 0x2F0600000
NA51103_VPE = 0x2F0410000
NA51103_GICD = 0x2FFF01000


def na51103_pending(qt, spi):
    n = 32 + spi
    return bool(qt.readl(NA51103_GICD + 0x200 + (n // 32) * 4) &
                (1 << (n % 32)))


NA51103_DAI0 = 0x2F0850000


def test_na51103_dai(qemu, tmp):
    """nvt-dai's samples, the way nvt_audio.ko sets a DAI up: two RX
    multi-channel buffers (TDM slots 0 and 1) filled with the tone-hz
    tone, slot k at tone-hz x (k + 1), its phase running on into the
    next buffer; a TX ch 0 buffer reaching audio-out's <prefix>-dai0.raw
    as it was laid out, once per completion."""
    print('nt98332: nvt-dai recording tone and playback file (audio-out)')
    prefix = os.path.join(tmp, 'nt98332-audio')
    qt = QTest(qemu, 'nt98332,audio-out=' + prefix,
               ['-global', 'nvt-dai.tone-hz=250'])
    dai = NA51103_DAI0
    try:
        n = 400                                 # samples a buffer, 50 ms
        bufs = (0x1000000, 0x1010000)
        for k, buf in enumerate(bufs):
            qt.writel(dai + 0x200 + 0x20 * k, buf)
            qt.writel(dai + 0x210 + 0x20 * k, n // 2)   # words
        qt.writel(dai + 0x20, 0x4)              # RX done interrupt
        qt.writel(dai + 0x00, 0x4040)           # RX DMA, RX on
        qt.step(60 * 1000 * 1000)

        def tone(k, i):
            return int(0x2000 * math.sin(2 * math.pi * 250 * (k + 1) *
                                         (i / 8000.0)))

        for k, buf in enumerate(bufs):
            got = struct.unpack('<%dh' % n, qt.read(buf, 2 * n))
            check('RX slot %d: its %d Hz tone' % (k, 250 * (k + 1)),
                  got == tuple(tone(k, i) for i in range(n)), True)
        check('RX done, slots 0 and 1 in the per-DMA status, SPI 15',
              (qt.readl(dai + 0x28) & 4, qt.readl(dai + 0xC0) & 6,
               na51103_pending(qt, 15)), (4, 6, True))
        qt.writel(dai + 0x28, 0xFFFFFFFF)
        qt.writel(dai + 0xC0, 0xFFFFFFFF)
        qt.step(50 * 1000 * 1000)               # the next buffer
        got = struct.unpack('<%dh' % n, qt.read(bufs[0], 2 * n))
        check('RX slot 0: the tone runs on into the next buffer',
              got == tuple(tone(0, n + i) for i in range(n)), True)
        qt.writel(dai + 0x00, 0)

        # playback: 480 samples (60 ms) of a ramp from TX ch 0
        buf, m = 0x1020000, 480
        pcm = [(i * 64) - 0x4000 for i in range(m)]
        qt.write(buf, struct.pack('<%dh' % m, *pcm))
        qt.writel(dai + 0x100, buf)
        qt.writel(dai + 0x110, m // 2)          # words
        qt.writel(dai + 0x20, 0x1)
        qt.writel(dai + 0x00, 0x1010)           # TX ch 0 DMA, TX ch 0 on
        check('TX: the buffer taken (in use, load done)',
              (qt.readl(dai + 0x108), qt.readl(dai + 0xC4) & 1), (buf, 1))
        qt.step(50 * 1000 * 1000)
        check('TX: not done before its 60 ms', qt.readl(dai + 0x28) & 1, 0)
        qt.step(20 * 1000 * 1000)
        check('TX: done after them', qt.readl(dai + 0x28) & 1, 1)
        qt.writel(dai + 0x00, 0)
    finally:
        qt.close(graceful=True)
    out = open(prefix + '-dai0.raw', 'rb').read()
    check('TX: the buffer reached <prefix>-dai0.raw once, as played',
          out, struct.pack('<%dh' % m, *pcm))
    check('the other DAIs played nothing',
          [os.path.getsize('%s-dai%d.raw' % (prefix, d))
           for d in (1, 2, 3, 4)],
          [0, 0, 0, 0])


def test_na51103_dai_vendor(qemu, tmp):
    """nvt-dai as the vendor nvt_audio.ko drives DAI0 / DAI1: TX1 through
    multi-channel 0 (0x200 / 0x210, aud_playback_tx1 -> dai_set_rx_muti_ch
    _dma_para channel 0), record slot n on channel n + 1 with its done bit
    n + 1; the raw TX load bit 4 the DAI2..4 starts poll; I2SCONFIG's
    ratio-match bit 12 for a slave."""
    print('nt98332: nvt-dai, the vendor driver\'s TX1 on multi-channel 0')
    prefix = os.path.join(tmp, 'nt98332-vaudio')
    qt = QTest(qemu, 'nt98332,audio-out=' + prefix,
               ['-global', 'nvt-dai.tone-hz=500'])
    dai = NA51103_DAI0
    dai2 = 0x2F0220000
    try:
        n = 400                                 # samples a buffer, 50 ms
        rec = (0x1000000, 0x1010000)
        for j, buf in enumerate(rec):           # slots 0, 1: channels 1, 2
            qt.writel(dai + 0x220 + 0x20 * j, buf)
            qt.writel(dai + 0x230 + 0x20 * j, n // 2)
        qt.writel(dai + 0x30, 0x7)              # TX1 + slots 0, 1 done
        qt.writel(dai + 0x00, 0x4040)           # RX DMA, RX on
        # playback: 480 samples (60 ms) of a ramp, queued on channel 0
        buf, m = 0x1020000, 480
        pcm = [(i * 64) - 0x4000 for i in range(m)]
        qt.write(buf, struct.pack('<%dh' % m, *pcm))
        qt.writel(dai + 0x200, buf)
        qt.writel(dai + 0x210, m // 2)
        qt.writel(dai + 0x00, 0x4040 | 0x10)    # TX ch 0 DMA
        check('TX1 from channel 0: taken (0x208 in use, 0xC4 bit 0, '
              'status 0 bit 4 raw load)',
              (qt.readl(dai + 0x208), qt.readl(dai + 0xC4) & 1,
               qt.readl(dai + 0x28) & 0x10), (buf, 1, 0x10))
        qt.writel(dai + 0x00, 0x4040 | 0x1010)  # TX ch 0 on
        qt.step(55 * 1000 * 1000)

        def tone(f, i):
            return int(0x2000 * math.sin(2 * math.pi * f * (i / 8000.0)))

        for j, b in enumerate(rec):
            got = struct.unpack('<%dh' % n, qt.read(b, 2 * n))
            check('record slot %d (channel %d): %d Hz' %
                  (j, j + 1, 500 * (j + 1)),
                  got == tuple(tone(500 * (j + 1), i) for i in range(n)),
                  True)
        check('slots 0 and 1 done at bits 1 and 2, channel 0 not recorded '
              'into', (qt.readl(dai + 0xC0) & 6,
                       qt.read(buf, 2 * m) == struct.pack('<%dh' % m, *pcm)),
              (6, True))
        qt.step(10 * 1000 * 1000)
        check('TX1 done after its 60 ms (status 0 bit 0, 0xC0 bit 0, '
              'SPI 15)', (qt.readl(dai + 0x28) & 1, qt.readl(dai + 0xC0) & 1,
                          na51103_pending(qt, 15)), (1, 1, True))
        qt.writel(dai + 0x00, 0)

        # DAI2: TX through 0x100, its start polls status 0 bit 4
        qt.writel(dai2 + 0x100, buf)
        qt.writel(dai2 + 0x110, m // 2)
        qt.writel(dai2 + 0x00, 0x10)
        check('DAI2: TX1 taking a buffer raises status 0 bit 4',
              qt.readl(dai2 + 0x28) & 0x10, 0x10)
        qt.writel(dai2 + 0x28, 0x10)
        check('written back, it clears', qt.readl(dai2 + 0x28) & 0x10, 0)
        qt.writel(dai2 + 0x00, 0)

        # I2SCONFIG: a slave reads ratio match, a master as written
        qt.writel(dai + 0x08, 0x31)
        slave = qt.readl(dai + 0x08)
        qt.writel(dai + 0x08, 0x30)
        check('I2SCONFIG bit 12 (ratio match) reads 1 for a slave only',
              (slave, qt.readl(dai + 0x08)), (0x1031, 0x30))
    finally:
        qt.close(graceful=True)
    out = open(prefix + '-dai0.raw', 'rb').read()
    check('TX1 from channel 0 reached <prefix>-dai0.raw once, as played',
          out, struct.pack('<%dh' % m, *pcm))


def test_na51103_dai_formats(qemu, tmp):
    """nvt-dai: the single RX buffer (0x140 / 0x150) while the vendor's TX1
    holds multi-channel 0 records into its own buffer, not the playback
    one; TX2 alone completes at its own FMTCFG0 half's rate; a 32-bit
    stereo record holds one tone step a frame, in both channels' top 16
    bits."""
    print('nt98332: nvt-dai single RX with TX1 on channel 0, TX2\'s format, '
          'record samples')
    qt = QTest(qemu, 'nt98332', ['-global', 'nvt-dai.tone-hz=500'])
    dai = NA51103_DAI0

    def tone(i):
        return int(0x2000 * math.sin(2 * math.pi * 500 * (i / 8000.0)))
    try:
        # TX1 on multi-channel 0 (the vendor's), the single RX buffer on
        tx, rx, n = 0x1000000, 0x1010000, 400   # 50 ms of 16-bit mono
        pcm = struct.pack('<%dh' % n, *[(i * 37) % 3000 for i in range(n)])
        qt.write(tx, pcm)
        qt.write(rx, bytes(2 * n))
        qt.writel(dai + 0x200, tx)
        qt.writel(dai + 0x210, n // 2)
        qt.writel(dai + 0x140, rx)
        qt.writel(dai + 0x150, n // 2)
        qt.writel(dai + 0x00, 0x10)             # TX ch 0 DMA: channel 0's
        qt.writel(dai + 0x00, 0x5050)           # + RX DMA, both on
        qt.step(55 * 1000 * 1000)
        check('single RX with TX1 on channel 0: the tone in the RX buffer, '
              'the playback buffer as it was',
              (qt.read(rx, 2 * n) == struct.pack(
                  '<%dh' % n, *[tone(i) for i in range(n)]),
               qt.read(tx, 2 * n) == pcm), (True, True))
        qt.writel(dai + 0x00, 0)
        qt.writel(dai + 0x28, 0xFFFFFFFF)
        qt.writel(dai + 0xC0, 0xFFFFFFFF)
        qt.writel(dai + 0x210, 0)

        # TX2 alone, 32-bit stereo (FMTCFG0 [31:16]); TX1's half 16-bit
        # mono: 640 bytes are 10 ms at 8 kHz (TX1's format: 40 ms)
        qt.writel(dai + 0x10, (2 << 8) << 16)
        qt.writel(dai + 0x120, tx)
        qt.writel(dai + 0x130, 640 // 4)
        qt.writel(dai + 0x00, 0x2020)
        qt.step(9 * 1000 * 1000)
        early = qt.readl(dai + 0x28) & 2
        qt.step(2 * 1000 * 1000)
        check('TX2 alone, 32-bit stereo: 640 bytes done after 10 ms, not '
              'before', (early, qt.readl(dai + 0x28) & 2), (0, 2))
        qt.writel(dai + 0x00, 0)
        qt.writel(dai + 0x28, 0xFFFFFFFF)
        qt.writel(dai + 0x10, 0)

        # a 32-bit stereo single RX record: 100 frames, 800 bytes
        qt.writel(dai + 0x14, 2 << 8)
        qt.write(rx, bytes(800))
        qt.writel(dai + 0x150, 800 // 4)
        qt.writel(dai + 0x00, 0x4040)
        qt.step(20 * 1000 * 1000)
        got = struct.unpack('<200I', qt.read(rx, 800))
        first = qt.readl(dai + 0x00)
        qt.writel(dai + 0x00, 0)
        t0 = None
        for k in range(8000):                   # where the tone's phase is
            if all(got[2 * i] == got[2 * i + 1] ==
                   (tone(k + i) & 0xFFFF) << 16 for i in range(100)):
                t0 = k
                break
        check('32-bit stereo record: a tone step a frame, both channels, '
              'in the top 16 bits', (t0 is not None, first & 0x40), (True,
                                                                     0x40))
    finally:
        qt.close()


def test_na51103_dai_sessions_rate(qemu, tmp):
    """nvt-dai: the receiver stops with its DMA (the vendor's record stop
    writes only RX DMA off, CTRL 0x4041 -> 0x4001, and its next record
    start refuses while RX, bit 14, reads 1), so a second recording runs;
    and a master DAI runs at the rate of its CG divider (PLL12 368.64 MHz
    over 0x58 byte n + 1 = 256 fs: 0xB3 8 kHz, 0x1D 48 kHz), a slave at
    the nominal 8 kHz."""
    print('nt98332: nvt-dai RX stop, two recordings, the CG\'s sample rate')
    prefix = os.path.join(tmp, 'nt98332-rate')
    qt = QTest(qemu, 'nt98332,audio-out=' + prefix,
               ['-global', 'nvt-dai.tone-hz=500'])
    dai, cg = NA51103_DAI0, 0x2F0020000
    try:
        n = 400
        buf = 0x1000000
        rec = []
        for session in range(2):
            qt.writel(dai + 0x220, buf)
            qt.writel(dai + 0x230, n // 2)
            qt.writel(dai + 0x00, 0x41)             # RX DMA
            qt.writel(dai + 0x00, 0x4041)           # RX on
            qt.write(buf, bytes(2 * n))
            qt.step(60 * 1000 * 1000)
            rec.append(qt.read(buf, 2 * n) != bytes(2 * n))
            qt.writel(dai + 0x00, 0x4001)           # the vendor's stop
            rec.append(qt.readl(dai + 0x00))
            qt.writel(dai + 0x28, 0xFFFFFFFF)
            qt.writel(dai + 0xC0, 0xFFFFFFFF)
        check('RX DMA off takes RX off (0x4001 reads 0x0001); the second '
              'recording records too', rec, [True, 1, True, 1])

        # 48 kHz on DAI0 (divider 0x1D), stereo 16-bit: 1920 bytes = 10 ms
        cgw = qt.readl(cg + 0x58)
        qt.writel(cg + 0x58, (cgw & ~0xFF) | 0x1D)
        qt.writel(dai + 0x10, 1 | 1 << 8)           # TX1 stereo, 16-bit
        pcm = struct.pack('<960h', *[(i * 37) & 0x7FFF for i in range(960)])
        qt.write(buf, pcm)
        qt.writel(dai + 0x100, buf)
        qt.writel(dai + 0x110, len(pcm) // 4)
        qt.writel(dai + 0x00, 0x1011)
        qt.step(9 * 1000 * 1000)
        early = qt.readl(dai + 0x28) & 1
        qt.step(2 * 1000 * 1000)
        check('48 kHz stereo (CG 0x58 0x1D): a 1920-byte buffer is done '
              'after 10 ms, not before', (early, qt.readl(dai + 0x28) & 1),
              (0, 1))
        qt.writel(dai + 0x00, 0)
        qt.writel(dai + 0x28, 0xFFFFFFFF)
        # the same as a slave: the nominal 8 kHz, 60 ms
        qt.writel(dai + 0x08, 1)
        qt.writel(dai + 0x00, 0x1011)
        qt.step(55 * 1000 * 1000)
        check('a slave (I2SCONFIG bit 0) at the nominal 8 kHz: not done '
              'after 55 ms', qt.readl(dai + 0x28) & 1, 0)
        qt.writel(dai + 0x00, 0)
        qt.writel(cg + 0x58, cgw)
    finally:
        qt.close(graceful=True)


def test_na51103_dai_txlb(qemu, tmp):
    """nvt-dai's TX loopback record (TXLB), as aud_record_txlb() runs it:
    the DMA enable takes 0x180/0x190 and raises the raw load bit
    (status 2 bit 4) the driver polls, then the second buffer and bit 15;
    each loopback buffer holds the samples TX ch 0 played (FMTCFG2 mono:
    as laid out; stereo: each one as a left / right pair), with status 2
    bit 0 and SPI 15, and takes the queued buffer again; silence once the
    playback is over; bit 8 when bit 15 falls."""
    print('nt98332: nvt-dai TX loopback record (TXLB)')
    qt = QTest(qemu, 'nt98332')
    dai = NA51103_DAI0
    try:
        m, k = 480, 160                         # TX 60 ms, loopback 20 ms
        tx, lb0, lb1 = 0x1000000, 0x1010000, 0x1020000
        pcm = [(i * 97) % 4000 - 2000 for i in range(m)]
        qt.write(tx, struct.pack('<%dh' % m, *pcm))
        for b in (lb0, lb1):
            qt.write(b, b'\xa5' * 2 * k)
        qt.writel(dai + 0x18, 0x0902)           # FMTCFG2: 16-bit, mono L, DRAM mono
        qt.writel(dai + 0x180, lb0)
        qt.writel(dai + 0x184, 0)
        qt.writel(dai + 0x190, k // 2)          # words
        qt.writel(dai + 0x2C, 0xFFFFFFFF)
        qt.writel(dai + 0x24, 0x1)              # TXLB done interrupt
        qt.writel(dai + 0x00, 0x80)             # TXLB DMA
        check('TXLB DMA on: buffer taken (0x188), raw load bit 4, no IRQ '
              '(load not enabled)',
              (qt.readl(dai + 0x188), qt.readl(dai + 0x2C) & 0x111,
               na51103_pending(qt, 15)), (lb0, 0x10, False))
        qt.writel(dai + 0x180, lb1)             # the second buffer
        qt.writel(dai + 0x2C, 0x10)
        qt.writel(dai + 0x00, 0x8080)           # TXLB on
        # playback starts with it: the loopback hears it from now on
        qt.writel(dai + 0x100, tx)
        qt.writel(dai + 0x110, m // 2)
        qt.writel(dai + 0x00, 0x8080 | 0x1010)
        qt.step(19 * 1000 * 1000)
        check('not done before its 20 ms', qt.readl(dai + 0x2C) & 1, 0)
        qt.step(2 * 1000 * 1000)
        check('done after them: status 2 bit 0, SPI 15; the queued buffer '
              'taken (0x188, load bit 4)',
              (qt.readl(dai + 0x2C) & 0x11, na51103_pending(qt, 15),
               qt.readl(dai + 0x188)), (0x11, True, lb1))
        got = struct.unpack('<%dh' % k, qt.read(lb0, 2 * k))
        check('buffer 1: the first 20 ms TX ch 0 played', list(got),
              pcm[:k])
        qt.writel(dai + 0x2C, 0xFFFFFFFF)
        check('status written back: SPI 15 down', na51103_pending(qt, 15),
              False)
        qt.writel(dai + 0x180, lb0)             # the driver queues the next
        qt.step(20 * 1000 * 1000)
        got = struct.unpack('<%dh' % k, qt.read(lb1, 2 * k))
        check('buffer 2: the next 20 ms', list(got), pcm[k:2 * k])
        qt.writel(dai + 0x2C, 0xFFFFFFFF)
        qt.writel(dai + 0x180, lb1)
        qt.step(20 * 1000 * 1000)
        got = struct.unpack('<%dh' % k, qt.read(lb0, 2 * k))
        check('buffer 3: the last 20 ms', list(got), pcm[2 * k:])
        # at 60 ms the DMA took the same buffer again (nothing new was
        # queued) and played it for the 1 ms until the stop
        qt.writel(dai + 0x00, 0x8080)
        qt.writel(dai + 0x2C, 0xFFFFFFFF)
        qt.writel(dai + 0x180, lb0)
        qt.step(20 * 1000 * 1000)
        got = struct.unpack('<%dh' % k, qt.read(lb1, 2 * k))
        check('the 1 ms the buffer played again before the stop, then '
              'silence', list(got), pcm[:8] + [0] * (k - 8))
        qt.writel(dai + 0x00, 0x80)             # TXLB off
        check('bit 15 falling: stop (status 2 bit 8)',
              qt.readl(dai + 0x2C) & 0x100, 0x100)
        qt.writel(dai + 0x2C, 0xFFFFFFFF)
        qt.write(lb0, b'\xa5' * 2 * k)
        qt.step(40 * 1000 * 1000)
        check('stopped: no more buffers',
              (qt.readl(dai + 0x2C), qt.read(lb0, 4)), (0, b'\xa5' * 4))
        qt.writel(dai + 0x00, 0)

        # FMTCFG2 stereo (0x0101): every played sample as a L / R pair;
        # a buffer of k frames lasts k samples
        qt.writel(dai + 0x18, 0x0101)
        qt.writel(dai + 0x180, lb0)
        qt.writel(dai + 0x190, k)               # k frames of 4 bytes
        qt.writel(dai + 0x00, 0x80)
        qt.writel(dai + 0x00, 0x8080)
        qt.writel(dai + 0x00, 0x8080 | 0x1010)  # the same 60 ms again
        qt.step(21 * 1000 * 1000)
        got = struct.unpack('<%dh' % (2 * k), qt.read(lb0, 4 * k))
        check('stereo: each sample twice, left and right',
              list(got), [v for v in pcm[:k] for _ in (0, 1)])
        # playback stopped 30 ms into its 60: the rest is not heard
        qt.step(9 * 1000 * 1000)
        qt.writel(dai + 0x00, 0x8080)
        qt.writel(dai + 0x180, lb1)
        qt.step(20 * 1000 * 1000)               # the 20..40 ms buffer
        got = struct.unpack('<%dh' % (2 * k), qt.read(lb0, 4 * k))
        check('stopped mid-buffer: 10 ms more of it, then silence',
              list(got), [v for v in pcm[k:k + k // 2] for _ in (0, 1)] +
              [0] * k)
        qt.writel(dai + 0x00, 0)
    finally:
        qt.close()


def test_na51103_dai_tx2(qemu, tmp):
    """nvt-dai's second playback channel (TX2: CTRL bits 5 / 13, 0x120 /
    0x130, status 0 bit 1): its buffers complete as TX1's; heard only
    through the TX mixer (CONFIG bit 9, INFERRED), as TX1 + TX2 sample
    by sample, saturating, or alone while TX1 is idle; the loopback
    hears the mix too."""
    print('nt98332: nvt-dai TX2 and the TX mixer (audio-out)')
    prefix = os.path.join(tmp, 'nt98332-tx2')
    qt = QTest(qemu, 'nt98332,audio-out=' + prefix)
    dai = NA51103_DAI0
    m = 160                                     # 20 ms
    tx1, tx2, lb = 0x1000000, 0x1010000, 0x1020000
    p1 = [(i * 211) % 20000 - 10000 for i in range(m)]
    p1[0], p1[1] = 30000, -30000
    p2 = [(i * 53) % 6000 - 3000 for i in range(m)]
    p2[0], p2[1] = 10000, -10000

    def sat(v):
        return max(-32768, min(32767, v))

    mix = [sat(a + b) for a, b in zip(p1, p2)]
    try:
        qt.write(tx1, struct.pack('<%dh' % m, *p1))
        qt.write(tx2, struct.pack('<%dh' % m, *p2))
        for n, b in ((0, tx1), (1, tx2)):
            qt.writel(dai + 0x100 + 0x20 * n, b)
            qt.writel(dai + 0x110 + 0x20 * n, m // 2)
        qt.writel(dai + 0x20, 0x3)
        # 1: no mixer -- TX2 runs, completes, and is not heard
        qt.writel(dai + 0x00, 0x3030)           # TX1 + TX2 DMA, both on
        check('TX2: its buffer taken (0x128)', qt.readl(dai + 0x128), tx2)
        qt.step(21 * 1000 * 1000)
        check('TX1 and TX2 done (status 0 bits 0, 1); per-DMA done only '
              'for TX1', (qt.readl(dai + 0x28) & 3, qt.readl(dai + 0xC0)),
              (3, 1))
        qt.writel(dai + 0x00, 0)
        qt.writel(dai + 0x28, 0xFFFFFFFF)
        qt.writel(dai + 0xC0, 0xFFFFFFFF)
        # 2: the mixer, both
        qt.writel(dai + 0x04, 1 << 9)
        qt.writel(dai + 0x00, 0x3030)
        qt.step(21 * 1000 * 1000)
        qt.writel(dai + 0x00, 0)
        qt.writel(dai + 0x28, 0xFFFFFFFF)
        qt.writel(dai + 0xC0, 0xFFFFFFFF)
        # 3: the mixer, TX2 alone
        qt.writel(dai + 0x00, 0x2020)
        qt.step(21 * 1000 * 1000)
        check('TX2 alone: done (status 0 bit 1), no TX1 done',
              qt.readl(dai + 0x28) & 3, 2)
        qt.writel(dai + 0x00, 0)
        # 4: the loopback hears the mix
        qt.writel(dai + 0x18, 0x0902)
        qt.writel(dai + 0x180, lb)
        qt.writel(dai + 0x190, m // 2)
        qt.writel(dai + 0x00, 0x80)
        qt.writel(dai + 0x00, 0x8080 | 0x3030)
        qt.step(21 * 1000 * 1000)
        got = struct.unpack('<%dh' % m, qt.read(lb, 2 * m))
        check('TXLB: the mixed output', list(got), mix)
        qt.writel(dai + 0x00, 0)
    finally:
        qt.close(graceful=True)
    out = open(prefix + '-dai0.raw', 'rb').read()
    n = 2 * m
    check('<prefix>-dai0.raw holds four buffers', len(out), 4 * n)
    check('no mixer: TX1 alone, as laid out', out[:n],
          struct.pack('<%dh' % m, *p1))
    check('mixer: TX1 + TX2, saturating',
          list(struct.unpack('<%dh' % m, out[n:2 * n])), mix)
    check('mixer, TX1 idle: TX2 alone', out[2 * n:3 * n],
          struct.pack('<%dh' % m, *p2))
    check('the loopback\'s run: the mix',
          list(struct.unpack('<%dh' % m, out[3 * n:])), mix)


def dai_sections(mig):
    """The nvt-dai sections of a migration stream: their version_ids, and
    whether the rx-phase subsection is in it."""
    data = open(mig, 'rb').read()
    vers = [struct.unpack('>I', data[m.end() + 4:m.end() + 8])[0]
            for m in re.finditer(rb'\x07nvt-dai', data)]
    return vers, b'nvt-dai/rx-phase' in data


def test_na51103_dai_migration(qemu, tmp):
    """nvt-dai's stream stays at version 1, which loads the streams from
    before tone-hz: the tone's phase is a subsection, sent once a tone has
    been written, and it carries the phase on into the next buffer; the
    TX loopback's clock and FIFO another, sent while it runs."""
    print('nt98332: nvt-dai migration (version 1, rx-phase and txlb '
          'subsections)')
    mig = os.path.join(tmp, 'nt98332-dai-idle.mig')
    out = hmp(qemu, ['-M', 'nt98332', '-S'],
              ['migrate file:' + mig, 'info migrate'])
    check('idle: saved', 'completed' in out, True)
    check('idle: five nvt-dai sections, version 1, no rx-phase subsection '
          '(the version 1 layout)', dai_sections(mig), ([1] * 5, False))
    check('idle: no txlb subsection either',
          b'nvt-dai/txlb' in open(mig, 'rb').read(), False)
    out = hmp(qemu, ['-M', 'nt98332', '-S', '-incoming', 'file:' + mig],
              ['info status'])
    check('idle: loaded back', 'error' not in out.lower() and
          'Assertion' not in out, True)

    mon = os.path.join(tmp, 'nt98332-dai-mon.sock')
    mig = os.path.join(tmp, 'nt98332-dai-tone.mig')
    args = ['-global', 'nvt-dai.tone-hz=250',
            '-monitor', 'unix:%s,server,nowait' % mon]
    dai, n, buf = NA51103_DAI0, 400, 0x1000000

    def tone(i):
        return int(0x2000 * math.sin(2 * math.pi * 250 * (i / 8000.0)))

    qt = QTest(qemu, 'nt98332', args)
    try:
        qt.writel(dai + 0x200, buf)
        qt.writel(dai + 0x210, n // 2)
        qt.writel(dai + 0x00, 0x4040)           # RX DMA, RX on
        qt.step(60 * 1000 * 1000)
        got = struct.unpack('<%dh' % n, qt.read(buf, 2 * n))
        check('before: the first buffer\'s tone',
              got == tuple(tone(i) for i in range(n)), True)
        qt.writel(dai + 0x28, 0xFFFFFFFF)
        qt.writel(dai + 0xC0, 0xFFFFFFFF)
        monitor(mon, 'migrate file:' + mig)
        for _ in range(100):
            if 'completed' in monitor(mon, 'info migrate'):
                break
            time.sleep(0.05)
    finally:
        qt.close()
    check('a tone written: version 1 and the rx-phase subsection',
          dai_sections(mig), ([1] * 5, True))
    os.unlink(mon)
    qt = QTest(qemu, 'nt98332', args + ['-incoming', 'file:' + mig])
    try:
        for _ in range(100):
            if 'running' in monitor(mon, 'info status'):
                break
            time.sleep(0.05)
        # qtest's clock starts again at 0, the RX timer's deadline (about
        # 100 ms, the second buffer's end) came with the stream
        qt.step(110 * 1000 * 1000)
        got = struct.unpack('<%dh' % n, qt.read(buf, 2 * n))
        check('after the load: the tone runs on into the next buffer',
              got == tuple(tone(n + i) for i in range(n)), True)
    finally:
        qt.close()

    # a loopback running: its clock and the output on its way to it go in
    # the txlb subsection
    os.unlink(mon)
    mig = os.path.join(tmp, 'nt98332-dai-txlb.mig')
    args = ['-monitor', 'unix:%s,server,nowait' % mon]
    m, k = 480, 160
    tx, lb0, lb1 = 0x1000000, 0x1010000, 0x1020000
    pcm = [(i * 97) % 4000 - 2000 for i in range(m)]
    qt = QTest(qemu, 'nt98332', args)
    try:
        qt.write(tx, struct.pack('<%dh' % m, *pcm))
        qt.writel(dai + 0x18, 0x0902)
        qt.writel(dai + 0x180, lb0)
        qt.writel(dai + 0x190, k // 2)
        qt.writel(dai + 0x00, 0x80)
        qt.writel(dai + 0x180, lb1)
        qt.writel(dai + 0x00, 0x8080)
        qt.writel(dai + 0x100, tx)
        qt.writel(dai + 0x110, m // 2)
        qt.writel(dai + 0x00, 0x9090)
        qt.step(21 * 1000 * 1000)
        got = struct.unpack('<%dh' % k, qt.read(lb0, 2 * k))
        check('before: the first loopback buffer', list(got), pcm[:k])
        monitor(mon, 'migrate file:' + mig)
        for _ in range(100):
            if 'completed' in monitor(mon, 'info migrate'):
                break
            time.sleep(0.05)
    finally:
        qt.close()
    vers, _ = dai_sections(mig)
    check('a loopback running: version 1 and the txlb subsection',
          (vers, b'nvt-dai/txlb' in open(mig, 'rb').read()),
          ([1] * 5, True))
    os.unlink(mon)
    qt = QTest(qemu, 'nt98332', args + ['-incoming', 'file:' + mig])
    try:
        for _ in range(100):
            if 'running' in monitor(mon, 'info status'):
                break
            time.sleep(0.05)
        qt.step(45 * 1000 * 1000)               # the deadline at 40 ms
        got = struct.unpack('<%dh' % k, qt.read(lb1, 2 * k))
        check('after the load: the next loopback buffer goes on with the '
              'played samples', list(got), pcm[k:2 * k])
    finally:
        qt.close()


# The arbiter's protection test, ARMv7, run by the mask ROM from flash on an
# AArch32 NA51103 core in secure SVC (as the loader is):
#   program sets 2 (WP) and 3 (RP) over 0x01F00000..0x01FFFFFF and set 4
#   (WD) over 0x01E00000..0x01E0FFFF, all for channel 1 (CPU_NS), INT_EN on;
#   secure: write 0x11111111 there, read it back to res[0];
#   SCR.NS = 1, the non-secure VBAR at its vectors (the data abort handler
#   counts aborts in r9, keeps the first DFSR / DFAR at res[8] / res[9],
#   sets r2 = 0xDEADBEEF and returns past the access);
#   non-secure: read (res[1], aborts res[2]), write 0x22222222 (aborts
#   res[3]), write 0x33333333 to the WD range and read it (res[4], res[5]),
#   the same at 0x02100000 (res[6]); res[7] = 0x600D600D; wfi.
#   res = 0x02000000.  (Assembled with GNU as -march=armv7-a.)
NA51103_ARB_PROG = (
    0xE59FA118, 0xE3A0B402, 0xE3A0161F, 0xE3A0461E, 0xE3E004FE, 0xE58A14A0,
    0xE58A04A4, 0xE58A14A8, 0xE58A04AC, 0xE59F00F8, 0xE58A44B0, 0xE58A04B4,
    0xE3A00A12, 0xE58A048C, 0xE3A00002, 0xE58A0450, 0xE58A0458, 0xE58A0460,
    0xE59F00D8, 0xE58A0190, 0xE59F00D4, 0xE5810000, 0xE5912000, 0xE58B2000,
    0xEE113F11, 0xE3833001, 0xEE013F11, 0xF57FF06F, 0xE28F0068, 0xEE0C0F10,
    0xEE113F10, 0xE3C33A02, 0xEE013F10, 0xF57FF06F, 0xE3A09000, 0xE5912000,
    0xE58B2004, 0xE58B9008, 0xE59F0090, 0xE5810000, 0xE58B900C, 0xE59F0088,
    0xE5840000, 0xE5945000, 0xE58B5010, 0xE58B9014, 0xE3A04621, 0xE5840000,
    0xE5945000, 0xE58B5018, 0xE59F0068, 0xE58B001C, 0xE320F003, 0xEAFFFFFD,
    0xE320F000, 0xE320F000, 0xEAFFFFFE, 0xEAFFFFFE, 0xEAFFFFFE, 0xEAFFFFFE,
    0xEA000002, 0xEAFFFFFE, 0xEAFFFFFE, 0xEAFFFFFE, 0xE2899001, 0xEE157F10,
    0xEE168F10, 0xE3590001, 0x058B7020, 0x058B8024, 0xE59F201C, 0xE25EF004,
    0xF0080000, 0x01E0FFFF, 0x0000FFFF, 0x11111111, 0x22222222, 0x33333333,
    0x600D600D, 0xDEADBEEF,
)


def test_na51103_arb(qemu, tmp):
    """NA51103's DRAM arbiter protection (BL31's "TZASC", nvt-arb): a
    non-secure CPU access to a protected range takes an external abort and
    is not done, a secure one passes, a write-detect range is written and
    logged, the logs and status say who and where."""
    print('nt98332: the DRAM arbiter\'s protection (nvt-arb)')
    code = struct.pack('<%dI' % len(NA51103_ARB_PROG), *NA51103_ARB_PROG)
    flash = os.path.join(tmp, 'arb-flash.bin')
    img = bytearray(b'\xff' * (16 << 20))
    struct.pack_into('<II', img, 0, 0xFE000040, 0xFE000000)  # entry, SRAM
    struct.pack_into('<I', img, 0x24, 0x40 + len(code))
    img[0x40:0x40 + len(code)] = code
    open(flash, 'wb').write(img)
    mon = os.path.join(tmp, 'arb-qmp.sock')
    dump = os.path.join(tmp, 'arb-mem.bin')
    proc = subprocess.Popen([qemu, '-M', 'nt98332,aarch32=on,flash-file=' +
                             flash, '-display', 'none', '-nodefaults',
                             '-qmp', 'unix:%s,server=on,wait=off' % mon],
                            stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL)

    def words(addr, n):
        qmp(mon, 'pmemsave', val=addr, size=4 * n, filename=dump)
        return struct.unpack('<%dI' % n, open(dump, 'rb').read())
    try:
        for _ in range(100):
            if os.path.exists(mon):
                break
            time.sleep(0.05)
        for _ in range(100):
            res = words(0x02000000, 10)
            if res[7] == 0x600D600D:
                break
            time.sleep(0.1)
        check('the program ran to its end', res[7], 0x600D600D)
        check('secure: the protected range written and read back',
              res[0], 0x11111111)
        check('non-secure read: an external abort (DFSR 0x1008, DFAR '
              '0x01F00000), the load not done', (res[1], res[2], res[8],
                                                 res[9]),
              (0xDEADBEEF, 1, 0x1008, 0x01F00000))
        check('non-secure write: an abort, the memory kept',
              (res[3], words(0x01F00000, 1)[0]), (2, 0x11111111))
        check('write-detect range: written, read back, no abort',
              (res[4], res[5]), (0x33333333, 2))
        check('elsewhere: no protection', res[6], 0x33333333)
        check('INT_STS bit 8 (an IN range, port 0)', words(0xF0080194, 1)[0],
              0x100)
        check('0x4D0: port 0 hit IN sets 2, 3, 4', words(0xF00804D0, 1)[0],
              0x1C)
        check('0x4E0 / 0x4E4: the last address (the detected write), '
              'channel 1 (CPU_NS)', words(0xF00804E0, 2), (0x01E00000, 1))
    finally:
        proc.kill()
        proc.wait()



def test_na51103_arb_windows(qemu, tmp):
    """nvt-arb's windows over the DRAM: a set whose mask names only a DMA
    channel (no CPU_S / CPU_NS) gets none, as the model checks no other
    requester; CPU_NS over the same range gets one, the OUT set two."""
    print('nt98332: the DRAM arbiter\'s windows (nvt-arb)')
    arb = 0x2F0080000
    mon = os.path.join(tmp, 'arb-win-mon.sock')
    qt = QTest(qemu, 'nt98332', ['-monitor', 'unix:%s,server,nowait' % mon])

    def windows():
        return len({ln.strip() for ln in monitor(mon, 'info mtree').split('\n')
                    if 'nvt-arb-window' in ln})
    try:
        check('no set on: no window', windows(), 0)
        qt.writel(arb + 0x498, 0x01F00000)      # IN set 1
        qt.writel(arb + 0x49C, 0x01FFFFFF)
        qt.writel(arb + 0x448, 1 << 5)          # channel 5 only
        check('a set with a DMA channel only: no window', windows(), 0)
        qt.writel(arb + 0x448, 1 << 5 | 1 << 1)
        check('CPU_NS too: one window', windows(), 1)
        qt.writel(arb + 0x448, 0)
        qt.writel(arb + 0x4B8, 0x01000000)      # OUT set 5
        qt.writel(arb + 0x4BC, 0x01FFFFFF)
        qt.writel(arb + 0x46C, 1 << 7)          # channel 39 only
        check('the OUT set with a DMA channel only: no window', windows(), 0)
        qt.writel(arb + 0x468, 1)
        check('with CPU_S: the DRAM below and above its range', windows(), 2)
    finally:
        qt.close()

def vcap_sections(mig):
    """The nvt-vcap316 section's version_id, and whether the vi subsection
    (the channels' timers) is in the stream."""
    data = open(mig, 'rb').read()
    vers = [struct.unpack('>I', data[m.end() + 4:m.end() + 8])[0]
            for m in re.finditer(rb'\x0bnvt-vcap316', data)]
    return vers, b'nvt-vcap316/vi' in data


def test_vcap_migration(qemu, tmp):
    """nvt-vcap316's stream stays at version 1 (so the streams from before
    the channels had their own timers load); the timers and the field / MD
    state are a subsection, sent while capture is on, and the frames go on
    after a load."""
    print('nt98331: nvt-vcap316 migration (version 1, vi subsection)')
    mig = os.path.join(tmp, 'nt98331-vcap-idle.mig')
    out = hmp(qemu, ['-M', 'nt98331', '-S'],
              ['migrate file:' + mig, 'info migrate'])
    check('idle: saved', 'completed' in out, True)
    check('idle: version 1, no vi subsection', vcap_sections(mig), ([1], False))
    out = hmp(qemu, ['-M', 'nt98331', '-S', '-incoming', 'file:' + mig],
              ['info status'])
    check('idle: loaded back', 'error' not in out.lower() and
          'Assertion' not in out, True)

    v, gau, evt = 0x2F0700000, 0x2000000, 0x2010000
    mon = os.path.join(tmp, 'nt98331-vcap-mon.sock')
    mig = os.path.join(tmp, 'nt98331-vcap-run.mig')
    args = ['-monitor', 'unix:%s,server,nowait' % mon]
    qt = QTest(qemu, 'nt98331', args)
    try:
        qt.writel(v + 0x6008, 1 << 4)           # VI0 ch0 progressive
        qt.writel(v + 0x600C, 32 << 16 | 32)
        qt.writel(v + 0x13C, 16 | 16 << 8 | 1 << 16 | 1 << 24)
        qt.writel(v + 0x1F0, gau)
        qt.writel(v + 0x1F8, evt)
        qt.writel(v + 0x6438, 1)                # MD: a frame counter in GAU
        qt.writel(v + 0x6408, 1)
        qt.writel(v + 0x6404, 1 << 24)
        qt.step(100 * 1000 * 1000)
        n0 = qt.readl(gau + 4 * 32)
        monitor(mon, 'migrate file:' + mig)
        for _ in range(100):
            if 'completed' in monitor(mon, 'info migrate'):
                break
            time.sleep(0.05)
    finally:
        qt.close()
    check('capturing: version 1 and the vi subsection', vcap_sections(mig),
          ([1], True))
    os.unlink(mon)
    qt = QTest(qemu, 'nt98331', args + ['-incoming', 'file:' + mig])
    try:
        for _ in range(100):
            if 'running' in monitor(mon, 'info status'):
                break
            time.sleep(0.05)
        # qtest's clock starts again at 0; the channel's next frame (just
        # after 100 ms) came with the stream
        qt.step(200 * 1000 * 1000)
        check('after the load: the channel\'s frames go on (25 fps: 2 or 3 '
              'from 100 to 200 ms)', qt.readl(gau + 4 * 32) - n0 in (2, 3), True)
    finally:
        qt.close()


def test_na51103_gpio(qt):
    """nvt-gpio with NA51103's layout (plat-na51103_a32/nvt-gpio.h): twelve
    words per array, DIR / SET / CLR at 0x30 / 0x60 / 0x90, the interrupt
    words from 0xC0, and its own pin-to-interrupt table."""
    print('nt98332: GPIO (NA51103 layout)')
    gpio = 0x2F0040000
    qt.cmd('irq_intercept_out /machine/nvt-gpio out')
    p5 = 0x40 + 5                       # P_GPIO 5: word 2, bit 5
    qt.writel(gpio + 0x30 + 8, 1 << 5)
    qt.writel(gpio + 0x60 + 8, 1 << 5)
    check('SET at 0x68 drives P_GPIO 5 high',
          qt.readl(gpio + 0x08) & (1 << 5), 1 << 5)
    check('its out line follows', qt.irqs.get(p5), True)
    qt.writel(gpio + 0x90 + 8, 1 << 5)
    check('CLR at 0x98 drives it low', qt.readl(gpio + 0x08) & (1 << 5), 0)
    check('DIR reads back at 0x38', qt.readl(gpio + 0x38), 1 << 5)
    qt.writel(gpio + 0x24, 0xFFFFFFFF)  # NA51089's DIR word 1: no pins here
    check('0x24 is a DATA word with no pins', qt.readl(gpio + 0x34), 0)
    s35 = 0xA0 + 35                     # S_GPIO 35, the last pin: word 6
    qt.pin(s35, 1)
    check('S_GPIO 35 reads its pad', qt.readl(gpio + 0x18) & (1 << 3), 1 << 3)
    qt.pin(s35, 0)

    # Interrupt 12 is P_GPIO 5, whose rising edge above latched it
    check('P_GPIO 5\'s rising edge latched interrupt 12',
          qt.readl(gpio + 0xC0), 1 << 12)
    for w in range(4):
        qt.writel(gpio + 0xC0 + 4 * w, 0xFFFFFFFF)
        qt.writel(gpio + 0xD0 + 4 * w, 0xFFFFFFFF)

    # Interrupt 0 is C_GPIO 3, rising edge; both CPUs' status latch it
    qt.writel(gpio + 0x100, 1)
    qt.pin(3, 1)
    check('rising edge on C_GPIO 3: STS_CPU1 bit 0', qt.readl(gpio + 0xC0), 1)
    check('and STS_CPU2 bit 0', qt.readl(gpio + 0xD0), 1)
    check('SPI 24 pending', na51103_pending(qt, 24), True)
    qt.writel(gpio + 0xC0, 1)
    check('write-1-to-clear', qt.readl(gpio + 0xC0), 0)
    check('SPI 24 released (CPU2 not enabled)', na51103_pending(qt, 24),
          False)
    qt.writel(gpio + 0xD0, 1)
    qt.pin(3, 0)
    qt.writel(gpio + 0x100, 0)

    # Interrupt 94 is P_GPIO 27 (word 2, bit 30): level low
    bit = 1 << 30
    qt.writel(gpio + 0x128, bit)
    qt.writel(gpio + 0x138, bit)
    qt.writel(gpio + 0x108, bit)
    check('level-low P_GPIO 27 latches STS_CPU1 word 2 bit 30',
          qt.readl(gpio + 0xC8) & bit, bit)
    check('SPI 24 pending again', na51103_pending(qt, 24), True)
    qt.pin(0x40 + 27, 1)
    qt.writel(gpio + 0xC8, bit)
    qt.writel(gpio + 0xD8, bit)
    check('cleared once the pad goes high', qt.readl(gpio + 0xC8) & bit, 0)
    check('SPI 24 idle', na51103_pending(qt, 24), False)


def test_nt98332_dec(qt):
    """The H.26x decoder's link-list protocol, as h26xdec.ko drives it."""
    print('nt98332: H.26x decoder link list')
    ll = 0x01000000

    def cmd(op, off, val):
        return struct.pack('<II', (op << 28) | off, val)
    lst = (cmd(0xC, 0, ll + 8) +                 # link to the next entry
           cmd(0, 0x1814, 1) +                   # BIN reset
           cmd(8, 0x1814, 0x10000) +             # wait for it
           cmd(0, 0x103C, 0xFF) +                # clear the flags
           cmd(0, 0x1040, 0x02000000) +          # picture Y
           cmd(0, 0x1000, 2) +                   # decode
           cmd(8, 0x1000, 0x10000) +             # wait for done
           cmd(0xC, 0, 0xFFFFFFF0))              # end of the job
    qt.write(ll, lst)
    qt.writel(NA51103_DEC + 0x1000, 0x10003)
    check('a reset clears itself (and wins over the start bit)',
          qt.readl(NA51103_DEC + 0x1000) & 3, 0)
    check('the control word reads done', qt.readl(NA51103_DEC + 0x1000) >> 16
          & 1, 1)
    qt.writel(NA51103_DEC + 0x3004, ll)
    qt.writel(NA51103_DEC + 0x3000, 2)
    qt.step(5 * 1000 * 1000)
    check('the list ran to its end', qt.readl(NA51103_DEC + 0x301C),
          0xFFFFFFF0)
    check('the register writes landed', qt.readl(NA51103_DEC + 0x1040),
          0x02000000)
    check('decode done in 0x103C (errors 0x16 clear)',
          qt.readl(NA51103_DEC + 0x103C), 1)
    check('job interrupt status', qt.readl(NA51103_DEC + 0x184C) & 1, 1)
    check('SPI 9 raised', na51103_pending(qt, 9), True)
    qt.writel(NA51103_DEC + 0x1848, 1)
    check('acknowledged at 0x1848', qt.readl(NA51103_DEC + 0x184C) & 1, 0)
    check('and the line drops', na51103_pending(qt, 9), False)

    # H.265: AD (0x2000) and BIN (0x2800), done taken by writing bit 16
    # back, the interrupt behind 0x20DC; 0x211C is an error register
    lst = (cmd(0xC, 0, ll + 8) +
           cmd(0, 0x1800, 0) +                   # H.265
           cmd(0, 0x20DC, 0x41) +                # interrupt enable
           cmd(0, 0x28B8, 0x02000000) +          # picture Y
           cmd(0, 0x2000, 0xE) +                 # AD
           cmd(0, 0x2800, 6) +                   # BIN
           cmd(0xC, 0, 0xFFFFFFF0))
    qt.write(ll, lst)
    qt.writel(NA51103_DEC + 0x2000, 1)
    check('an H.265 AD reset clears itself',
          qt.readl(NA51103_DEC + 0x2000) & 1, 0)
    qt.writel(NA51103_DEC + 0x3000, 2)
    qt.step(5 * 1000 * 1000)
    check('H.265: the list ran to its end', qt.readl(NA51103_DEC + 0x301C),
          0xFFFFFFF0)
    check('AD and BIN read done',
          (qt.readl(NA51103_DEC + 0x2000) >> 16 & 1,
           qt.readl(NA51103_DEC + 0x2800) >> 16 & 1), (1, 1))
    check('no error in 0x211C', qt.readl(NA51103_DEC + 0x211C), 0)
    check('nothing at 0x184C', qt.readl(NA51103_DEC + 0x184C) & 1, 0)
    check('SPI 9 raised', na51103_pending(qt, 9), True)
    qt.writel(NA51103_DEC + 0x2000, 0x10000)
    check('taken by writing done back to AD', na51103_pending(qt, 9), False)
    qt.writel(NA51103_DEC + 0x3000, 2)
    qt.step(5 * 1000 * 1000)
    qt.writel(NA51103_DEC + 0x20DC, 0)
    check('or by turning its enable off', na51103_pending(qt, 9), False)


def test_nt98332_vpe(qt):
    """The VPE's fill and scale jobs, nvt-engine with scaler=on."""
    print('nt98332: VPE fill and scale')
    ll, src, dst = 0x01100000, 0x01200000, 0x01400000
    fw, fh = 64, 32

    def job(regs):
        lst = b''.join(struct.pack('<II', v, 0x8F000000 | off)
                       for off, v in regs)
        lst += struct.pack('<II', 0, 0)
        qt.write(ll, lst)
        qt.writel(NA51103_VPE + 0x300, ll)
        qt.writel(NA51103_VPE + 0x000, 0x80000000)
        qt.step(5 * 1000 * 1000)

    frame = [(0x050C, fh << 16 | fw), (0x0360, dst)]
    job(frame + [(0x0008, 0), (0x0260, 0x00804010),
                 (0x0550, fw), (0x0508, fh)])
    check('a fill job paints the background colour, Y',
          qt.read(dst, 8), b'\x10' * 8)
    check('and UV (Cr first)', qt.read(dst + fw * fh, 4),
          crcb(b'\x40\x80\x40\x80'))
    check('it reports done (frame end, list end)',
          qt.readl(NA51103_VPE + 0x400) & 5, 5)
    qt.writel(NA51103_VPE + 0x400, 5)

    # an 8x4 source (plain NV12, format 4): Y counts across, UV a fixed pair
    qt.write(src, bytes(range(32)))
    qt.write(src + 32, b'\x11\x22' * 8)
    job(frame + [(0x0008, 0x1000), (0x0010, 4 << 16 | 8), (0x0308, src),
                 (0x0800, 8), (0x0550, 4), (0x0508, 2)])
    check('a scale job halves the source into the window, Y',
          qt.read(dst, 4), bytes([0, 2, 4, 6]))
    check('the next window row', qt.read(dst + fw, 4),
          bytes([16, 18, 20, 22]))
    check('outside the window stays filled', qt.read(dst + 4, 2),
          b'\x10\x10')
    check('UV, one row of pairs', qt.read(dst + fw * fh, 4),
          b'\x11\x22\x11\x22')

    # a full picture (0x1000), of which 0x01C shows the top 8x2: two rows
    # of padding below it, then UV
    qt.write(src, bytes(range(32)))
    qt.write(src + 32, b'\x33\x44' * 8)
    job(frame + [(0x0008, 0x1000), (0x0010, 4 << 16 | 8), (0x001C, 8 << 16 | 2),
                 (0x0308, src), (0x0800, 8), (0x0550, 4), (0x0508, 2)])
    check('a full-picture job scales the part shown, Y',
          qt.read(dst, 4), bytes([0, 2, 4, 6]))
    check('and leaves out the padding rows', qt.read(dst + fw, 4),
          bytes([8, 10, 12, 14]))
    check('its UV follows the whole buffer', qt.read(dst + fw * fh, 4),
          b'\x33\x44\x33\x44')

    # a window placed at (8, 4) in the frame: Y 4 rows and 8 columns in,
    # UV 2 rows and 8 columns into the frame's UV
    job(frame + [(0x0008, 0), (0x0260, 0x00804010),
                 (0x0550, fw), (0x0508, fh)])
    job(frame + [(0x0008, 0), (0x0260, 0x00AABB20), (0x0554, 8),
                 (0x0510, 4), (0x0550, 4), (0x0508, 2)])
    check('a placed window starts at its x / y, Y',
          qt.read(dst + 4 * fw + 6, 6), b'\x10\x10\x20\x20\x20\x20')
    check('and not at the frame origin', qt.read(dst, 2), b'\x10\x10')
    check('its UV at half the rows', qt.read(dst + fw * fh + 2 * fw + 8, 4),
          crcb(b'\xbb\xaa\xbb\xaa'))
    check('the row above it untouched', qt.read(dst + fw * fh + fw + 8, 2),
          crcb(b'\x40\x80'))

    # the vendor kdrv_vpe's videoproc pattern job: the picture scaled to
    # the result region (0x550 its width) and put there, x 8 of a window
    # 16 wide at the frame's left (as 960 of 1920): the window's left half
    # is left alone
    qt.write(src, bytes(range(32)))
    qt.write(src + 32, b'\x11\x22' * 8)
    job(frame + [(0x0008, 0), (0x0260, 0x00804010),
                 (0x0550, fw), (0x0508, fh)])
    job(frame + [(0x0008, 0x1000), (0x0010, 4 << 16 | 8), (0x001C, 0),
                 (0x0308, src), (0x0800, 8), (0x0550, 4), (0x0508, 2),
                 (0x0554, 16 << 16), (0x0510, 4 << 16),
                 (0x0558, 4 << 16 | 8), (0x0514, 2 << 16)])
    check('a picture in a result region at x 8 of a 16-wide window: there, '
          'scaled to the region',
          (qt.read(dst, 12), qt.read(dst + fw + 8, 4)),
          (b'\x10' * 8 + bytes([0, 2, 4, 6]), bytes([16, 18, 20, 22])))
    # the same at x 9, an odd column: each chroma byte the plane its own
    # column holds (Cb and Cr unequal), the bytes either side left alone
    fill = crcb(b'\x40\x80')
    job(frame + [(0x0008, 0), (0x0260, 0x00804010),
                 (0x0550, fw), (0x0508, fh)])
    job(frame + [(0x0008, 0x1000), (0x0010, 4 << 16 | 8), (0x001C, 0),
                 (0x0308, src), (0x0800, 8), (0x0550, 4), (0x0508, 2),
                 (0x0554, 16 << 16), (0x0510, 4 << 16),
                 (0x0558, 4 << 16 | 9), (0x0514, 2 << 16)])
    check('a result region at x 9: Y there, its chroma bytes by column',
          (qt.read(dst + 8, 6), qt.read(dst + fw * fh + 8, 6)),
          (bytes([0x10, 0, 2, 4, 6, 0x10]),
           bytes([fill[0], 0x22, 0x11, 0x22, 0x11, fill[1]])))
    job([(0x0554, 0), (0x0510, 0), (0x0558, 0), (0x0514, 0)])




def tiles16x2(rows):
    """Rows of a plane as the H.265 decoder's 16x2 tiles (nvt-h26xdec):
    a line two rows, 32-byte tiles of 16 bytes of the upper row then 16 of
    the lower."""
    out = b''
    for r in range(0, len(rows), 2):
        for t in range(0, len(rows[r]), 16):
            out += rows[r][t:t + 16] + rows[r + 1][t:t + 16]
    return out


def test_vpe_16x2(qt):
    """The VPE reads the H.265 decoder's pictures as kdrv_vpe gives them:
    source format 7 ("420HEVC"), 16x2 tiles at a line offset of twice the
    0x010 width, UV at width x height after Y."""
    print('nt98332: VPE source format 7, the decoder\'s 16x2 tiles')
    ll, src, dst = 0x01100000, 0x01200000, 0x01400000
    sw, sh, fw, fh = 32, 8, 64, 16
    ys = [bytes((x * 3 + y * 17) & 0xFF for x in range(sw))
          for y in range(sh)]
    uvs = [bytes((0x40 + x + y * 8) if not x & 1 else (0xC0 - x - y * 8)
                 for x in range(sw)) for y in range(sh // 2)]
    qt.write(src, tiles16x2(ys) + tiles16x2(uvs))
    qt.write(dst, b'\x00' * (fw * fh * 3 // 2))
    lst = b''.join(struct.pack('<II', v, 0x8F000000 | off) for off, v in
                   [(0x050C, fh << 16 | fw), (0x0360, dst),
                    (0x0008, 7 << 10), (0x0010, sh << 16 | sw),
                    (0x001C, 0), (0x0020, 0), (0x0308, src),
                    (0x0800, sw), (0x0550, sw), (0x0508, sh),
                    (0x0554, 0), (0x0510, 0)]) + struct.pack('<II', 0, 0)
    qt.write(ll, lst)
    qt.writel(NA51103_VPE + 0x300, ll)
    qt.writel(NA51103_VPE + 0x000, 0x80000000)
    qt.step(5 * 1000 * 1000)
    qt.writel(NA51103_VPE + 0x400, 5)
    check('VPE format 7: the tiled picture comes out raster, Y',
          b''.join(qt.read(dst + y * fw, sw) for y in range(sh)),
          b''.join(ys))
    check('and its UV pairs',
          b''.join(qt.read(dst + fw * fh + y * fw, sw)
                   for y in range(sh // 2)), b''.join(uvs))


def test_na51103_vp_engines(qt):
    """The VPE as kdrv_vpe programs it (columns, crops, 14-bit sizes,
    outputs), the OSG's job lists, single fire and masks, the SSCA's
    scaling: nvt-engine's pixel work on NA51103."""
    print('nt98332: VPE columns and crops, OSG masks, SSCA scaling')
    ll, src, dst, dst2 = 0x01100000, 0x01200000, 0x01400000, 0x01500000
    vpe, gic = NA51103_VPE, NA51103_GICD
    fw, fh = 64, 32

    def w(off, v):
        return struct.pack('<II', v, 0x8F000000 | off)

    def nxt(addr, jid):
        return struct.pack('<II', (addr << 8) & 0xFFFFFFFF | jid,
                           0x20000000 | (addr >> 24))

    def end(jid=0):
        return struct.pack('<II', jid, 0)

    def run(base, lst, ll_reg=0x300, fire=(0x000, 0x80000000)):
        qt.write(ll, lst)
        qt.writel(base + ll_reg, ll)
        qt.writel(base + fire[0], fire[1])
        qt.step(5 * 1000 * 1000)

    def clear(addr, n=fw * fh * 3 // 2, v=0):
        qt.write(addr, bytes([v]) * n)

    def regs(pairs):
        return b''.join(w(o, v) for o, v in pairs)

    out0 = [(0x500, 0xD | 2 << 11), (0x50C, fh << 16 | fw), (0x360, dst),
            (0x364, 0), (0x510, 0), (0x51C, 0), (0x560, 0), (0x514, 0),
            (0x558, 0), (0x518, 0), (0x55C, 0)]
    off = [(0x580, 0), (0x600, 0), (0x680, 0)]

    # a source 4160 pixels wide (14 bits; 12 would read 64): a column of
    # it from x 4100 ([28:16] of 0x800), rows 2..3 (0x020, 0x01C)
    sw, sh = 4160, 4
    pic = bytearray(sw * sh)
    for y in range(sh):
        for x in range(8):
            pic[y * sw + 4100 + x] = (y * 16 + x) & 0xFF
    qt.write(src, bytes(pic))
    qt.write(src + sw * sh, b'\x55\x66' * (sw * sh // 4))
    qt.write(src + sw * sh + sw + 4100, b'\x77\x88' * 4)
    clear(dst)
    run(vpe, regs(out0 + off + [
        (0x008, 4 << 10), (0x010, sh << 16 | sw), (0x01C, 8 << 16 | 2),
        (0x020, 2), (0x308, src), (0x30C, 0), (0x800, 4100 << 16 | 8),
        (0x818, 8), (0x550, 8), (0x554, 8 << 16 | 4), (0x508, 2),
        (0x260, 0x808010)]) + end())
    check('VPE: a 14-bit-wide source cropped by the column (0x800 '
          '[28:16] x 4100, [11:0] 8) and 0x020 / 0x01C (rows 2..3), Y',
          (qt.read(dst + 4, 8), qt.read(dst + fw + 4, 8)),
          (bytes(range(32, 40)), bytes(range(48, 56))))
    check('its UV from the crop\'s chroma row (UV follows Y at 0x010\'s '
          'width x height)', qt.read(dst + fw * fh + 4, 4),
          b'\x77\x88\x77\x88')

    # 0x30C is bits 35:32 of the source address, not a UV address
    qt.write(src, bytes(range(32)))
    qt.write(src + 32, b'\x11\x22' * 8)
    qt.write(dst2, b'\xEE' * 64)
    clear(dst)
    run(vpe, regs(out0 + off + [
        (0x008, 4 << 10), (0x010, 4 << 16 | 8), (0x01C, 8 << 16 | 4),
        (0x020, 0), (0x308, src), (0x30C, dst2 & 0xFFFFFFF0),
        (0x800, 8), (0x550, 4), (0x554, 4 << 16), (0x508, 2)]) + end())
    check('VPE: 0x30C [3:0] is the address\'s bits 35:32: the UV still '
          'follows Y', (qt.read(dst, 4), qt.read(dst + fw * fh, 4)),
          (bytes([0, 2, 4, 6]), b'\x11\x22\x11\x22'))

    # two columns, each a list segment with its own column registers,
    # then the end: the left and right halves of an 8-wide picture into
    # the two halves of an 8-wide window at x 8
    col = [(0x008, 4 << 10), (0x010, 4 << 16 | 8), (0x01C, 8 << 16 | 4),
           (0x020, 0), (0x308, src)]
    clear(dst)
    first = regs(out0 + off + col + [(0x800, 0 << 16 | 4), (0x550, 4),
                                     (0x554, 4 << 16 | 8), (0x508, 4)])
    second = regs([(0x800, 4 << 16 | 4), (0x554, 4 << 16 | 12)])
    lst = first + nxt(ll + 0x400, 0)
    lst += b'\0' * (0x400 - len(lst)) + second + end(1)
    run(vpe, lst)
    check('VPE: a two-column list (a "next" after the first column): '
          'both halves of the window', qt.read(dst + 8, 8),
          bytes(range(8)))
    check('and their UV', qt.read(dst + fw * fh + 8, 8),
          b'\x11\x22' * 4)

    # outputs: only those with 0x500 + 0x80 r bit 0; a fill takes the
    # palette entry in [18:16]
    clear(dst)
    clear(dst2)
    run(vpe, regs(out0 + off + [
        (0x500, 0), (0x580, 0xD | 2 << 11 | 2 << 16),
        (0x58C, fh << 16 | fw), (0x368, dst2), (0x36C, 0), (0x590, 2),
        (0x5D0, 4), (0x5D4, 4 << 16 | 6), (0x588, 2), (0x59C, 0),
        (0x5E0, 0), (0x594, 0), (0x5D8, 0), (0x598, 0), (0x5DC, 0),
        (0x008, 0), (0x268, 0x302010)]) + end())
    check('VPE: a fill to output 1 only, palette entry 2 (0x268), at '
          'its window (6, 2)',
          (qt.read(dst2 + 2 * fw + 4, 6), qt.read(dst + 2 * fw + 6, 4),
           qt.read(dst2 + fw * fh + fw + 6, 4)),
          (b'\0\0' + b'\x10' * 4, bytes(4), crcb(b'\x20\x30\x20\x30')))

    # the result region and the hole: written only inside the one and
    # outside the other
    clear(dst)
    run(vpe, regs(out0 + off + [
        (0x008, 0), (0x260, 0x808040), (0x550, 8), (0x554, 8 << 16),
        (0x508, 4), (0x514, 4 << 16), (0x558, 6 << 16 | 1),
        (0x518, 2 << 16 | 2), (0x55C, 2 << 16 | 2)]) + end())
    check('VPE: result region x 1..6, a hole at (2..3, 2..3)',
          (qt.read(dst, 8), qt.read(dst + 2 * fw, 8)),
          (b'\0' + b'\x40' * 6 + b'\0', b'\0\x40\0\0' + b'\x40' * 3 + b'\0'))
    qt.writel(vpe + 0x400, 5)

    # ---- OSG: a list of two mask jobs, a rotation-pass command, an end
    osg = 0x2F0300000
    tw, th = 32, 16

    def ow(o, v):
        return struct.pack('<II', v, 0x8000F000 | o)

    def mask(x, y, mw, mh, msk, dsp1, glb=0x50003 | 1 << 7 | 1 << 13):
        return (ow(0x000, glb) + ow(0x010, dst) + ow(0x00C, th) +
                ow(0x014, tw) + ow(0x01C, mh << 16 | mw) +
                ow(0x020, y << 16 | x) + ow(0x028, msk) + ow(0x024, dsp1) +
                ow(0x344, 0))
    fire = struct.pack('<II', 0, 0x20000000)
    rot = struct.pack('<II', 0, 0x30000000)
    clear(dst, tw * th * 3 // 2)
    qt.writel(osg + 0x340, 0)
    run(osg, mask(2, 2, 4, 2, 0x50A060B0, 7 << 4) + fire +
        mask(10, 4, 4, 4, 0xC0C0C0C0, 4 << 4) + rot + fire +
        struct.pack('<II', 3, 0), ll_reg=0x030, fire=(0x070, 0))
    check('OSG: every job of a list runs (0x2 runs one and goes on): the '
          'first mask, Y0 / Y1 by column',
          qt.read(dst + 2 * tw + 2, 4), b'\x60\x50\x60\x50')
    check('the second (after a 0x3 rotation pass), alpha 4/8 over 0',
          qt.read(dst + 5 * tw + 10, 4), b'\x60' * 4)
    check('the first mask\'s chroma (4:2:0: Cb 0xB0, Cr 0xA0, Cr first)',
          qt.read(dst + tw * th + tw + 2, 4), crcb(b'\xb0\xa0\xb0\xa0'))
    check('OSG: done (0x70 bit 0), the jobs\' registers are the last\'s',
          (qt.readl(osg + 0x70) & 1, qt.readl(osg + 0x020)), (1, 4 << 16 | 10))
    qt.writel(osg + 0x70, 1)

    # single fire: GLB bit 3, a hollow 4:2:2 mask with a 2-pixel border
    clear(dst, tw * th * 2)
    for o, v in [(0x010, dst), (0x00C, th), (0x014, tw),
                 (0x01C, 6 << 16 | 6), (0x020, 0), (0x028, 0x90807060),
                 (0x024, 7 << 4 | 1 << 16), (0x344, 0)]:
        qt.writel(osg + o, v)
    qt.writel(osg + 0x000, 0x60001 | 1 << 7 | 1 << 3)
    qt.step(5 * 1000 * 1000)
    check('OSG single fire (GLB FIRE): done, FIRE clear',
          (qt.readl(osg + 0x70) & 1, qt.readl(osg + 0x000) >> 3 & 1), (1, 0))
    check('a hollow mask on a 4:2:2 target (Cb Y0 Cr Y1): its top border',
          qt.read(dst, 4 * 2), b'\x60\x70\x80\x90' * 2)
    check('row 2: the left border, not inside it',
          (qt.read(dst + 2 * tw * 2, 4), qt.read(dst + 2 * tw * 2 + 4, 4)),
          (b'\x60\x70\x80\x90', bytes(4)))
    qt.writel(osg + 0x70, 1)

    # an odd 4:2:2 target width (5): a mask on the last column takes the
    # last pair's Cb and Y0, and nothing past the line
    clear(dst, 5 * 4 * 2)
    for o, v in [(0x010, dst), (0x00C, 4), (0x014, 5),
                 (0x01C, 1 << 16 | 1), (0x020, 1 << 16 | 4),
                 (0x028, 0x90807060), (0x024, 7 << 4), (0x344, 0)]:
        qt.writel(osg + o, v)
    qt.writel(osg + 0x000, 0x60001 | 1 << 7 | 1 << 3)
    qt.step(5 * 1000 * 1000)
    check('OSG: an odd 4:2:2 width, the mask on its last column',
          qt.read(dst + 10, 12), bytes(8) + b'\x60\x70' + bytes(2))
    qt.writel(osg + 0x70, 1)

    # ---- SSCA: 8x4 4:2:0 (UV) to 4x2, then YUYV to UYVY, as list and
    # single job
    sc = 0x2F0310000
    qt.write(src, bytes(range(32)))
    qt.write(src + 0x100, bytes(range(0x80, 0x90)))
    clear(dst, 0x200)
    sca = [(0x004, 5 | 5 << 4), (0x020, 4 << 16 | 8), (0x028, 8),
           (0x02C, src), (0x09C, src + 0x100), (0x098, 0), (0x030, 0),
           (0x034, 1 << 2 | 2 << 7), (0x038, 0x5555), (0x064, 2 << 16 | 4),
           (0x070, 16), (0x074, dst), (0x0A4, dst + 0x100), (0x0A0, 0),
           (0x008, 0xC0000000)]
    qt.writel(sc + 0x0A8, 0)
    run(sc, regs(sca) + end(), ll_reg=0x0AC, fire=(0x000, 0x100))
    check('SSCA: 8x4 -> 4x2 (steps 2.33 and 3, from 0x034 / 0x038), Y',
          (qt.read(dst, 4), qt.read(dst + 16, 4)),
          (bytes([0, 2, 4, 6]), bytes([24, 26, 28, 30])))
    check('its UV row, a pair per two pixels',
          qt.read(dst + 0x100, 4), bytes([0x80, 0x81, 0x84, 0x85]))
    check('done: 0x0C list and frame', qt.readl(sc + 0x0C) >> 30, 3)
    qt.writel(sc + 0x0C, 0xC0000000)
    qt.write(src, b'\x10\x20\x30\x40\x50\x60\x70\x80')
    for o, v in [(0x004, 3 | 2 << 4), (0x020, 1 << 16 | 4), (0x028, 8),
                 (0x02C, src), (0x030, 0), (0x034, 0), (0x038, 0),
                 (0x064, 1 << 16 | 4), (0x070, 8), (0x074, dst)]:
        qt.writel(sc + o, v)
    qt.writel(sc + 0x000, 2)
    qt.step(5 * 1000 * 1000)
    check('SSCA single job (CTRL bit 1): YUYV to UYVY, 1:1',
          qt.read(dst, 8), b'\x20\x10\x40\x30\x60\x50\x80\x70')
    qt.writel(sc + 0x0C, 0xC0000000)

    # odd widths at tight line offsets: YUYV 3x2 (the last pair cut), then
    # 4:2:0 3x2; w * bpp bytes a line, nothing past them
    qt.write(src, bytes(range(0x10, 0x1C)))
    qt.write(src + 0x100, bytes(range(0x80, 0x86)))
    clear(dst, 0x200, 0xEE)
    for o, v in [(0x004, 3 | 3 << 4), (0x020, 2 << 16 | 3), (0x028, 6),
                 (0x02C, src), (0x030, 0), (0x034, 0), (0x038, 0),
                 (0x064, 2 << 16 | 3), (0x070, 6), (0x074, dst)]:
        qt.writel(sc + o, v)
    qt.writel(sc + 0x000, 2)
    qt.step(5 * 1000 * 1000)
    check('SSCA: YUYV, width 3, line offset 6: 1:1',
          qt.read(dst, 13), bytes(range(0x10, 0x1C)) + b'\xee')
    qt.writel(sc + 0x0C, 0xC0000000)
    clear(dst, 0x200, 0xEE)
    for o, v in [(0x004, 5 | 5 << 4), (0x028, 3), (0x09C, src + 0x100),
                 (0x098, 0), (0x070, 3), (0x0A4, dst + 0x100), (0x0A0, 0)]:
        qt.writel(sc + o, v)
    qt.writel(sc + 0x000, 2)
    qt.step(5 * 1000 * 1000)
    check('SSCA: 4:2:0, width 3, line offset 3: Y, the UV row\'s pair',
          (qt.read(dst, 7), qt.read(dst + 0x100, 3)),
          (bytes(range(0x10, 0x16)) + b'\xee', b'\x80\x81\xee'))
    qt.writel(sc + 0x0C, 0xC0000000)


def t16x2_tile(nv12, w, h):
    """NV12 in the H.265 decoder's 16x2 tiles: a line of 2 * w bytes two
    rows, 32-byte tiles of 16 bytes of the upper then 16 of the lower;
    the CbCr the same after w * h"""
    out = bytearray(len(nv12))
    for base, rows in ((0, h), (w * h, h // 2)):
        for r in range(rows):
            for t in range(w // 16):
                o = base + (r // 2) * 2 * w + t * 32 + (r % 2) * 16
                out[o:o + 16] = nv12[base + r * w + t * 16:][:16]
    return bytes(out)


def t16x2_untile(tiled, w, h):
    """t16x2_tile's inverse"""
    out = bytearray(len(tiled))
    for base, rows in ((0, h), (w * h, h // 2)):
        for r in range(rows):
            for t in range(w // 16):
                o = base + (r // 2) * 2 * w + t * 32 + (r % 2) * 16
                out[base + r * w + t * 16:base + r * w + t * 16 + 16] = \
                    tiled[o:o + 16]
    return bytes(out)


def vpe_unmap(rot, hf, vf, w, h, u, v):
    """Pixel (u, v) of a w x h picture turned (2 clockwise, 3 counter-
    clockwise) then flipped: the pixel of the picture it comes from."""
    tw, th = (h, w) if rot in (2, 3) else (w, h)
    u = tw - 1 - u if hf else u
    v = th - 1 - v if vf else v
    if rot == 2:
        return v, h - 1 - u
    if rot == 3:
        return w - 1 - v, u
    return u, v


def sp420_planes(w, h, seed):
    """A random 4:2:0 semi-planar picture: Y, then the chroma pairs"""
    rnd = random.Random(seed)
    return bytes(rnd.randrange(256) for _ in range(w * h * 3 // 2))


def sp420_px(pic, w, h, x, y):
    """(Y, Cb, Cr) of pixel (x, y) of a 4:2:0 picture as NA51103 holds it:
    the pairs Cr first (NV21; crcb())"""
    uv = w * h + (y // 2) * w + (x & ~1)
    return pic[y * w + x], pic[uv + 1], pic[uv]


def sp420_from(px, w, h):
    """A 4:2:0 picture (NV21, as sp420_px()) from px(x, y) -> (Y, Cb, Cr):
    the chroma of a pair from its even pixel of an even row"""
    out = bytearray(w * h * 3 // 2)
    for y in range(h):
        for x in range(w):
            p = px(x, y)
            out[y * w + x] = p[0]
            if not (x & 1) and not (y & 1):
                out[w * h + (y // 2) * w + x] = p[2]
                out[w * h + (y // 2) * w + x + 1] = p[1]
    return bytes(out)


def mask_lines(pts):
    """kflow_vpe's four lines of a clockwise quadrilateral: a, b, c"""
    out = []
    for i in range(4):
        (x0, y0), (x1, y1) = pts[i], pts[(i + 1) & 3]
        out.append((y0 - y1, x1 - x0, x0 * y1 - y0 * x1))
    return out


def mask_regs(k, pts, ctl):
    """window k: its control word and its four lines"""
    regs = [(0xA08 + 0x24 * k, ctl)]
    for j, (a, b, c) in enumerate(mask_lines(pts)):
        regs += [(0xA0C + 0x24 * k + 8 * j, (a & 0xFFFF) | (b & 0xFFFF) << 16),
                 (0xA10 + 0x24 * k + 8 * j, c & 0x3FFFFFFF)]
    return regs


def test_na51103_vpe_pixels(qt):
    """NA51103's VPE pre-scaler work (nvt-engine scaler=on,
    nvt-vpe-pix.c.inc): rotation and flips (exact), privacy masks with
    palette, alpha, outside / line areas and mosaic (exact), TMNR's
    reference read and write, sharpening, MRNR and range conversion."""
    print('nt98332: VPE rotation, flips, masks, TMNR, sharpening, MRNR')
    vpe, ll, src, dst = NA51103_VPE, 0x01100000, 0x01200000, 0x01400000
    ref, refw = 0x01600000, 0x01700000

    def run(regs):
        lst = b''.join(struct.pack('<II', v, 0x8F000000 | o) for o, v in regs)
        qt.write(ll, lst + struct.pack('<II', 0, 0))
        qt.writel(vpe + 0x300, ll)
        qt.writel(vpe + 0x000, 0x80000000)
        qt.step(5 * 1000 * 1000)
        qt.writel(vpe + 0x400, 5)

    def job(sw, sh, dw, dh, g8=4 << 10, en=0, extra=(), crop=None,
            octl=0, ofmt=2):
        """a 4:2:0 sw x sh source (or its crop x, y, w, h, in the engine's
        turned and flipped frame) 1:1 into a dw x dh frame (the window all
        of it)"""
        cx, cy, cw, ch = crop or (0, 0, sw, sh)
        qt.write(dst, b'\xEE' * (dw * dh * 3 // 2))
        run([(0x004, en), (0x008, g8), (0x010, sh << 16 | sw),
             (0x01C, cw << 16 | ch), (0x020, cy), (0x308, src), (0x30C, 0),
             (0x800, cx << 16 | cw), (0x818, 0),
             (0x500, 0xD | ofmt << 11 | octl), (0x50C, dh << 16 | dw),
             (0x360, dst), (0x364, 0), (0x510, dh << 16), (0x51C, 0),
             (0x560, 0), (0x514, 0), (0x558, 0), (0x518, 0), (0x55C, 0),
             (0x550, dw), (0x554, dw << 16), (0x508, dh), (0x580, 0),
             (0x600, 0), (0x680, 0), (0x260, 0x804010), (0x264, 0x30F0A0),
             (0xA00, 0)] + list(extra))
        return qt.read(dst, dw * dh * 3 // 2)

    # ---- rotation and flips: a host-side turn of the picture, exactly
    sw, sh = 16, 8
    pic = sp420_planes(sw, sh, 1)
    qt.write(src, pic)
    for rot, name in ((2, 'clockwise'), (3, 'counter-clockwise')):
        # the processed part is the turned picture's: sh x sw
        got = job(sw, sh, sh, sw, g8=4 << 10 | rot << 4, crop=(0, 0, sh, sw))
        want = sp420_from(lambda x, y: sp420_px(
            pic, sw, sh, *vpe_unmap(rot, False, False, sw, sh, x, y)), sh, sw)
        check('VPE: rotation %d (%s, 0x008 [5:4]) is the host\'s turn of '
              'the picture, Y and UV' % (rot, name), got, want)
    # a flipped crop: kdrv_vpe gives it in the mirrored picture (x' = W -
    # (x + w), y' = H - (y + h), vpe_eng_column_sca_config); the engine
    # reads the source mirrored
    crop = (2, 1, 8, 4)
    for g8, hf, vf in ((1 << 27, False, True), (1 << 28, True, False),
                       (3 << 27, True, True)):
        ecrop = (sw - crop[0] - crop[2] if hf else crop[0],
                 sh - crop[1] - crop[3] if vf else crop[1], 8, 4)
        got = job(sw, sh, 8, 4, g8=4 << 10 | g8, crop=ecrop)
        want = sp420_from(lambda x, y: sp420_px(pic, sw, sh, *(
            a + b for a, b in zip(crop, vpe_unmap(0, hf, vf, 8, 4, x, y)))),
            8, 4)
        check('VPE: %s flip of a crop (0x008 [27] / [28]) is exact' %
              ('both' if hf and vf else 'H' if hf else 'V'), got, want)

    # ---- masks
    sw, sh = 16, 8
    pic = sp420_planes(sw, sh, 2)
    qt.write(src, pic)
    rect = [(2, 2), (10, 2), (10, 6), (2, 6)]      # [2, 10) x [2, 6)

    def inside(x, y):
        return 2 <= x < 10 and 2 <= y < 6

    def masked(f):
        return sp420_from(lambda x, y: f(x, y, sp420_px(pic, sw, sh, x, y)),
                         sw, sh)
    pal1 = (0xA0, 0xF0, 0x30)
    got = job(sw, sh, sw, sh, en=1 << 8,
              extra=mask_regs(0, rect, 1 << 4 | 0 << 16))
    check('VPE mask: a rectangle (four lines a*x + b*y + c) filled with '
          'its palette entry, opaque (alpha 256: [24:16] 0)',
          got, masked(lambda x, y, p: pal1 if inside(x, y) else p))
    got = job(sw, sh, sw, sh, en=1 << 8,
              extra=mask_regs(0, rect, 1 << 4 | 1 << 8))
    check('VPE mask: area 1, everything outside it',
          got, masked(lambda x, y, p: p if inside(x, y) else pal1))
    got = job(sw, sh, sw, sh, en=1 << 8,
              extra=mask_regs(0, rect, 1 << 4 | 2 << 8))
    check('VPE mask: area 2, its outline',
          got, masked(lambda x, y, p: pal1 if inside(x, y) and (
              x in (2, 9) or y in (2, 5)) else p))
    got = job(sw, sh, sw, sh, en=1 << 8,
              extra=mask_regs(0, rect, 1 << 4 | (256 - 64) << 16))
    check('VPE mask: alpha 64 (kdrv_vpe writes 256 - 64), the palette '
          'blended over the picture',
          got, masked(lambda x, y, p: tuple(
              (m * 64 + o * 192 + 128) >> 8 for m, o in zip(pal1, p))
              if inside(x, y) else p))
    tri = [(0, 0), (8, 0), (8, 8), (0, 8)]
    got = job(sw, sh, sw, sh, en=3 << 8,
              extra=mask_regs(0, rect, 1 << 4) + mask_regs(1, tri, 0))
    check('VPE masks: window 0 over window 1 where both hit',
          got, masked(lambda x, y, p: pal1 if inside(x, y) else
                      (0x10, 0x40, 0x80) if x < 8 else p))

    # mosaic: 4x2 blocks from the picture's origin, each its mean
    def mosaic(x, y, p):
        if not inside(x, y):
            return p
        bx, by = x // 4 * 4, y // 2 * 2
        blk = [sp420_px(pic, sw, sh, bx + i, by + j)
               for j in range(2) for i in range(4)]
        return tuple((sum(c) + 4) // 8 for c in zip(*blk))
    got = job(sw, sh, sw, sh, en=1 << 8,
              extra=mask_regs(0, rect, 1) + [(0xA00, 4 << 16 | 2 << 24)])
    check('VPE mask: mosaic ([1:0]), 4x2 blocks (0xA00), each its mean',
          got, masked(mosaic))

    # ---- TMNR: toward the reference, by the strength, not where it moved
    sw, sh = 16, 8
    cur = bytes([110] * (sw * sh)) + bytes([0x80] * (sw * sh // 2))
    pre = bytes([100] * (sw * sh // 2) + [200] * (sw * sh // 2)) + \
        bytes([0x80] * (sw * sh // 2))
    qt.write(src, cur)
    qt.write(ref, pre)
    tm = [(0x170, 1), (0x174, 30 << 8 | 20), (0x238, 0), (0x200, 0),
          (0x310, ref), (0x314, 0), (0x318, refw), (0x31C, 0),
          (0x018, sh << 16 | sw), (0x024, 0), (0x804, 0),
          (0x808, 1 << 31 | sw << 16)]
    res = []
    for s3 in (8, 16, 48):
        got = job(sw, sh, sw, sh, g8=4 << 10 | 4, en=1 << 5,
                  extra=tm + [(0x17C, s3)])
        res.append((got[0], got[sw * sh - 1]))
    check('VPE TMNR: luma moves toward the reference (100) by its 3D '
          'strength, 8 / 16 / 48 (0x17C), and stays where it moved '
          '(difference 90 > k2 30)', res,
          [(110 - 10 * (8 * 256 // 24) // 256, 110),
           (110 - 10 * (16 * 256 // 32) // 256, 110),
           (110 - 10 * (48 * 256 // 64) // 256, 110)])
    got = job(sw, sh, sw, sh, g8=4 << 10 | 4, en=1 << 5,
              extra=tm + [(0x17C, 16), (0x238, 1)])
    check('VPE TMNR: 0x238 [0] (the source its own reference): unchanged',
          got[0], 110)
    qt.write(refw, bytes(sw * sh * 3 // 2))
    got = job(sw, sh, sw, sh, g8=4 << 10 | 4 | 1, en=1 << 5,
              extra=tm + [(0x17C, 16)])
    check('VPE TMNR: 0x008 [0] writes the filtered picture to the '
          'reference-write buffer (0x318, 0x018 its size)',
          qt.read(refw, sw * sh * 3 // 2), got)

    # ---- an SCE source (format 3: the capture's compressed outputs, the
    # NVRs' live view): nvt-vcap316's nvt-sce.h stand-in at HDAL's SCE line
    # offset, read back as the plain picture it stands for -- and nothing
    # past the 3/4 buffer HDAL sizes for it
    sw, sh = 64, 8
    pic = sp420_planes(sw, sh, 3)
    qt.write(src, sce_picture(pic, sw, sh) + b'\xEE' * 64)
    got = job(sw, sh, sw, sh, g8=3 << 10)
    check('VPE: an SCE source (0x008 [12:10] 3) is the stand-in, read '
          'back as its plain picture', got, sce_round_trip(pic, sw, sh))
    check('VPE: an SCE source\'s buffer is 3/4 of the plain picture',
          sce_pitch(sw) * sh * 3 // 2, sw * sh * 3 // 2 * 3 // 4)
    # an SCE output ([13:11] 3, kdrv_vpe's YUV420 SCE): written in the same
    # stand-in, which the encoders and the VPE read back
    qt.write(src, pic)
    got = job(sw, sh, sw, sh, ofmt=3)
    check('VPE: an SCE output ([13:11] 3) is written in the stand-in',
          got[:sce_pitch(sw) * sh * 3 // 2], sce_picture(pic, sw, sh, 0xEE))
    # TMNR with an SCE source: the reference (the source before) in the
    # stand-in too (0x008 [7:6] 3, kdrv_vpe's ref_compress)
    sw, sh = 32, 8
    cur = bytes([110] * (sw * sh)) + bytes([0x80] * (sw * sh // 2))
    pre = bytes([100] * (sw * sh)) + bytes([0x80] * (sw * sh // 2))
    qt.write(src, sce_picture(cur, sw, sh))
    qt.write(ref, sce_picture(pre, sw, sh))
    tm = [(0x170, 1), (0x174, 30 << 8 | 20), (0x238, 0), (0x200, 0),
          (0x310, ref), (0x314, 0), (0x318, refw), (0x31C, 0),
          (0x018, sh << 16 | sw), (0x024, 0), (0x804, 0),
          (0x808, 1 << 31 | sw << 16), (0x17C, 16)]
    got = job(sw, sh, sw, sh, g8=3 << 10 | 3 << 6 | 4, en=1 << 5, extra=tm)
    check('VPE TMNR: an SCE reference (0x008 [6]) is read from the '
          'stand-in, as the SCE source is', got[0],
          110 - 10 * (16 * 256 // 32) // 256)

    # ---- sharpening: an edge's overshoot grows with the strength
    sw, sh = 16, 8
    edge = bytes(([60] * 8 + [160] * 8) * sh) + bytes([0x80] * (sw * sh // 2))
    qt.write(src, edge)
    over = []
    for st in (0, 4, 16, 64):
        got = job(sw, sh, sw, sh, en=1 << 3,
                  extra=[(0x240, 2 << 8 | 175 << 16), (0x244, st | st << 8 |
                                                       st << 16),
                         (0x248, 255 << 16 | 255 << 24)] +
                  [(0x24C + i, 0) for i in range(0, 20, 4)])
        row = got[4 * sw:5 * sw]
        over.append((row[7], row[8], row[0], row[15]))
    steps = [b - a for a, b, c, d in over]
    check('VPE sharpening: the step across a 60 / 160 edge grows with '
          'the strength (0, 4, 16, 64: 0x244), dark side darker, bright '
          'side brighter', (steps == sorted(steps), steps[0] == 100,
                            steps[3] > steps[1] > 100), (True, True, True))
    check('VPE sharpening: flat parts stay', [(c, d) for a, b, c, d in over],
          [(60, 160)] * 4)

    # ---- MRNR: noise smoothed, an edge above the threshold kept
    noisy = bytearray(sw * sh)
    for y in range(sh):
        for x in range(sw):
            noisy[y * sw + x] = (100 if x < 8 else 200) + \
                (4 if (x + y) & 1 else -4)
    qt.write(src, bytes(noisy) + bytes([0x80] * (sw * sh // 2)))
    got = job(sw, sh, sw, sh, en=1 << 4,
              extra=[(0x168, 15), (0x140, 0x40404040), (0x144, 0x40404040),
                     (0x130, 0), (0x138, 0)])
    row = got[3 * sw:4 * sw]
    check('VPE MRNR: luma noise of +-4 smoothed (strength 15, threshold '
          '16), the 100 / 200 edge kept',
          (max(row[1:7]) - min(row[1:7]) < 8, row[2] < 110, row[12] > 190),
          (True, True, True))

    # ---- columns and an H flip: the columns are planned in the mirrored
    # picture left to right (kdrv_vpe), so the whole window is the mirror
    sw, sh = 32, 4
    pic = sp420_planes(sw, sh, 5)
    qt.write(src, pic)
    qt.write(dst, b'\xEE' * (sw * sh * 3 // 2))

    def seg(regs):
        return b''.join(struct.pack('<II', v, 0x8F000000 | o) for o, v in regs)
    common = [(0x004, 0), (0x008, 4 << 10 | 1 << 28), (0x010, sh << 16 | sw),
              (0x01C, sw << 16 | sh), (0x020, 0), (0x308, src), (0x30C, 0),
              (0x500, 0xD | 2 << 11), (0x50C, sh << 16 | sw), (0x360, dst),
              (0x364, 0), (0x510, sh << 16), (0x51C, 0), (0x514, 0),
              (0x518, 0), (0x508, sh), (0x580, 0), (0x600, 0), (0x680, 0)]
    first = seg(common + [(0x800, 0 << 16 | 16), (0x818, 0), (0x550, 16),
                          (0x554, 16 << 16 | 0), (0x558, 0), (0x55C, 0),
                          (0x560, 0)])
    second = seg([(0x800, 16 << 16 | 16), (0x818, 16), (0x554, 16 << 16 | 16)])
    lst = first + struct.pack('<II', ((ll + 0x400) << 8) & 0xFFFFFFFF,
                              0x20000000 | (ll + 0x400) >> 24)
    lst += b'\0' * (0x400 - len(lst)) + second + struct.pack('<II', 1, 0)
    qt.write(ll, lst)
    qt.writel(vpe + 0x300, ll)
    qt.writel(vpe + 0x000, 0x80000000)
    qt.step(5 * 1000 * 1000)
    qt.writel(vpe + 0x400, 5)
    check('VPE: an H-flipped job of two columns (0x008 [28]): the whole '
          'window is the mirrored picture, not each column mirrored',
          qt.read(dst, sw * sh * 3 // 2),
          sp420_from(lambda x, y: sp420_px(pic, sw, sh, sw - 1 - x, y), sw,
                     sh))

    # ---- tiles: a 16x2-tiled source (format 7, the H.265 decoder's) and
    # "420HEVC" (output format 5), packed 4:2:2 (output format 0)
    sw, sh = 32, 8
    pic = sp420_planes(sw, sh, 6)
    qt.write(src, pic)
    plain = job(sw, sh, sw, sh)
    qt.write(src, t16x2_tile(pic, sw, sh))
    check('VPE: a 16x2-tiled source (0x008 [12:10] 7) is read as tiles: the '
          'same picture as its raster copy', job(sw, sh, sw, sh, g8=7 << 10),
          plain)
    qt.write(src, pic)
    got = job(sw, sh, sw, sh, ofmt=5)
    check('VPE: output format 5 ("420HEVC") writes 16x2 tiles',
          t16x2_untile(got, sw, sh), plain)
    job(sw, sh, sw, sh, ofmt=0)
    check('VPE: output format 0 writes packed 4:2:2 (Cb Y0 Cr Y1), each '
          'row its chroma', qt.read(dst, sw * sh * 2),
          bytes(v for y in range(sh) for x in range(0, sw, 2)
                for v in (pic[sw * sh + y // 2 * sw + x + 1], pic[y * sw + x],
                          pic[sw * sh + y // 2 * sw + x],     # Cr first
                          pic[y * sw + x + 1])))

    # ---- TMNR: the noise model, the 3D LUT, dithering, false colour,
    # the motion buffers
    sw, sh = 16, 8
    mtn = 0x01780000

    def tmnr(cur, pre, regs, g8=4 << 10 | 4):
        qt.write(src, cur)
        qt.write(ref, pre)
        return job(sw, sh, sw, sh, g8=g8, en=1 << 5, extra=[
            (0x170, 3), (0x174, 30 << 8 | 20), (0x17C, 16), (0x178, 0),
            (0x238, 0), (0x200, 0), (0x224, 0), (0x20C, 0), (0x218, 0),
            (0x230, 0), (0x234, 0), (0x180 + 8 * 3, 0), (0x310, ref),
            (0x314, 0), (0x318, refw), (0x31C, 0), (0x320, 0), (0x328, 0),
            (0x018, sh << 16 | sw), (0x024, 0), (0x804, 0),
            (0x808, 1 << 31 | sw << 16)] + regs)
    grey = bytes([0x80] * (sw * sh // 2))
    cur = bytes([110] * (sw * sh)) + grey
    far = bytes([70] * (sw * sh)) + grey
    got = (tmnr(cur, far, [])[0],
           tmnr(cur, far, [(0x180 + 8 * 3, 128 << 16)])[0])
    check('VPE TMNR noise model: a difference of 40 is motion (above k2 30) '
          'unless band 3\'s noise std (0x198 [31:16]) is 128: 40 * 64 / 128 '
          '= 20, below k1: then the pixel moves half way',
          got, (110, 110 - 40 * 128 // 256))
    near = bytes([100] * (sw * sh)) + grey
    got = tmnr(cur, near, [(0x20C, 4 | 8 << 8 | 12 << 16 | 16 << 24),
                           (0x218, 64 | 32 << 8 | 16 << 16)])[0]
    check('VPE TMNR 3D LUT: thresholds 4 / 8 / 12 / 16 (0x20C), weights '
          '64 / 32 / 16 / 0 (0x218): a difference of 10 takes 96/256 of the '
          'blend', got, 110 + int(-10 * (128 * 96 // 256) / 256))
    vals = []
    for seed in (1, 2, 1):
        got = tmnr(cur, near, [(0x17C, 8), (0x178, 1 << 4 | 2 << 5),
                               (0x228, seed), (0x22C, seed * 7)])
        vals.append(got[:sw * sh])
    check('VPE TMNR dithering (0x178 [4], 2 bits for Y): 106.7 rounds to '
          '106 or 107 by the seeds (0x228 / 0x22C), the same seeds the same',
          (set(vals[0]) == {106, 107}, vals[0] != vals[1], vals[0] == vals[2]),
          (True, True, True))
    edge = bytes(([60] * 8 + [200] * 8) * sh) + bytes([200] * (sw * sh // 2))
    got = tmnr(edge, edge, [(0x17C, 0), (0x234, 1 | 8 << 4 | 20 << 8)],
               g8=4 << 10)
    check('VPE TMNR false-colour suppression (0x234: strength 8, threshold '
          '20): chroma on the luma edge halves toward 128, flat chroma stays',
          (got[sw * sh + 2 * sw + 8], got[sw * sh + 2 * sw + 2]),
          (128 + 72 * 8 // 16, 200))
    half = bytes(([100] * 8 + [20] * 8) * sh) + grey
    qt.write(mtn, b'\xEE' * 32)
    tmnr(cur, half, [(0x328, mtn)])
    check('VPE TMNR motion buffer write (0x328): a bit per 8x8 block, set '
          'where the mean difference is above k1 (block 1: 90)',
          qt.read(mtn, 2), b'\x02\x00')
    got = tmnr(cur, near, [(0x320, mtn)])
    check('VPE TMNR motion buffer read (0x320): a block that moved before '
          'takes half the 3D weight', (got[0], got[8]),
          (110 + int(-10 * 128 / 256), 110 + int(-10 * 64 / 256)))

    # ---- range conversion of an output ([9:8] 2: full to limited)
    qt.write(src, bytes([0, 255] * (sw * sh // 2)) +
             bytes([0, 255] * (sw * sh // 4)))
    got = job(sw, sh, sw, sh, octl=2 << 8)
    check('VPE: an output\'s range conversion 2 (PC to TV): Y 0 / 255 -> '
          '16 / 235, Cb 0 -> 16, Cr 255 -> 240',
          (got[0], got[1], got[sw * sh], got[sw * sh + 1]), (16, 235, 16, 240))


# The AGE's formats as kdrv_age programs them (the open drivers'
# docs/gfx2d.md, "AGE"): class (RGB 1), raw order, unpack, pack words
AGE_FMT = {
    'ARGB8888': (1, (0, 1, 2), (0x30000301, 0x77770000, 0x000000FF),
                 (0x00000000, 0x00081018, 0x00000301, 0)),
    'ARGB1555': (1, (0, 1, 2), (0x10000301, 0x04440A00, 0x000040FF),
                 (0x00033370, 0x00050A0F, 0x00000101, 0)),
    'RGBA5551': (1, (0, 1, 2), (0x10000301, 0x04440A00, 0x000043FF),
                 (0x00073333, 0x0001060B, 0x00000101, 0)),
    'BGR': (1, (0, 1, 2), (0x20000301, 0x07770F00, 0x00FF20FF),
            (0xFF100000, 0x00081018, 0x00000201, 0)),
    'RGB': (1, (2, 1, 0), (0x20000301, 0x07770F00, 0x00FF20FF),
            (0xFF100000, 0x00081018, 0x00000201, 0)),
    'YUV': (0, (2, 1, 0), (0x20000301, 0x07770F00, 0x00FF20FF),
            (0xFF100000, 0x00081018, 0x00000201, 0)),
    'NV12': (0, (2, 1, 0), (0x00012233, 0x07770D01, 0x00FF20FF),
             (0xFF100000, 0x00081018, 0x00101003, 0x3001)),
    'NV21': (0, (1, 2, 0), (0x00012233, 0x07770D01, 0x00FF20FF),
             (0xFF100000, 0x00081018, 0x00101003, 0x3001)),
    'Y8': (0, (0, 1, 2), (0x00000301, 0x00070500, 0x00FF20FF),
           (0xFF100000, 0x00080808, 0x00000001, 0)),
    'UYVY': (0, (0, 1, 2), (0x10000311, 0x077700C0, 0x00FF20FF), None),
}
AGE_Y2R = [((0x100, 0, 0x167), (0x100, 0x058, 0x0B7), (0x100, 0x1C6, 0)),
           ((0x12A, 0, 0x199), (0x12A, 0x064, 0x0D0), (0x12A, 0x204, 0)),
           ((0x12A, 0, 0x1CC), (0x12A, 0x037, 0x089), (0x12A, 0x21D, 0))]
AGE_R2Y = [((0x04D, 0x096, 0x01D), (0x02B, 0x055, 0x080), (0x080, 0x06B, 0x015)),
           ((0x042, 0x081, 0x019), (0x026, 0x04A, 0x070), (0x070, 0x05E, 0x012)),
           ((0x02F, 0x09D, 0x010), (0x01A, 0x057, 0x070), (0x070, 0x066, 0x00A))]


AGE_Y2R_OFF = [(0x59BA1400, 0x716843BB), (0x709E1400, 0x8B94429F),
               (0x7C521400, 0x907F2685)]
AGE_R2Y_OFF = [(0x40000000, 0x00004000), (0x40000000, 0x08004000),
               (0x40000000, 0x08004000)]


def age_csc(rows, sign, off=(0, 0)):
    return ([c[0] | c[1] << 10 | c[2] << 20 for c in rows] +
            [off[0] | sign, off[1]])


def age_in_csc(f, conv, t):
    raw, rows, sign = AGE_FMT[f][1], [], 0
    for r in range(3):
        if conv:
            rows.append([AGE_Y2R[t][r][raw[j]] for j in range(3)])
            sign |= sum(1 << (3 * r + j) for j in range(3)
                        if r == 1 and raw[j])
        else:
            rows.append([0x100 if raw[j] == r else 0 for j in range(3)])
    return age_csc(rows, sign, AGE_Y2R_OFF[t] if conv else (0, 0))


def age_out_csc(f, conv, y8sel, t):
    raw, rows, sign = AGE_FMT[f][1], [], 0
    for i in range(3):
        if y8sel:
            rows.append([0, 0, 0x100])
        elif conv:
            rows.append(list(AGE_R2Y[t][raw[i]]))
            sign |= sum(1 << (3 * i + k) for k in range(3)
                        if (raw[i] == 1 and k < 2) or (raw[i] == 2 and k > 0))
        else:
            rows.append([0x100 if raw[i] == k else 0 for k in range(3)])
    return age_csc(rows, sign, AGE_R2Y_OFF[t] if conv else (0, 0))


def age_regs(dst, dfmt, dlofs, w, h, src1=None, src2=None, pat=None,
             rot=None, blend=None, t=1):
    """The register writes of an AGE job; src1 / src2 / dst are
    (format, [addresses], [line offsets])."""
    regs = []
    rgb1 = AGE_FMT[src1[0]][0] if src1 else 1
    drgb = AGE_FMT[dfmt][0]
    if src1:
        f, a, lo = src1
        regs += list(zip((0x018, 0x01C, 0x020), AGE_FMT[f][2]))
        regs += list(zip(range(0x024, 0x038, 4),
                         age_in_csc(f, not rgb1 and drgb, t)))
        regs += [(0x038 + 4 * i, (a + [0, 0])[i]) for i in range(3)]
        regs += [(0x054, lo[0] | ((lo + [0])[1] << 16))]
    if src2:
        f, a, lo = src2
        regs += [(0x058, lo[0] << 16)]
        regs += [(0x044 + 4 * i, (a + [0, 0])[i]) for i in range(3)]
        regs += [(0x05C, (lo + [0])[1])]
        regs += list(zip((0x060, 0x064, 0x068), AGE_FMT[f][2]))
        regs += list(zip(range(0x06C, 0x080, 4), age_in_csc(f, 0, t)))
    else:
        regs += [(0x060, 0)]
    flow = 0
    if src1:
        flow = (1 | 1 << 21 | rot << 16) if rot is not None else 1 << 19
    if src2:
        flow |= 1 << 20
    sw, sh = (h, w) if rot is not None and rot & 1 else (w, h)
    regs += [(0x080, flow), (0x0A4, (sw - 1) | (sh - 1) << 16),
             (0x0A8, (sw - 1) | (sh - 1) << 16), (0x0C0, 4 if pat else 0)]
    if pat is not None:
        regs += [(0x0D0, 0xFFFFFFFF),
                 (0x0E0, int.from_bytes(pat.to_bytes(4, 'little'), 'big'))]
    regs += [(0x0FC, 0x1000), (0x100, blend[0] if blend else 2),
             (0x104, blend[1] if blend else
              (0x10001000 if src1 else 0x01000100))]
    y8sel = rgb1 and dfmt == 'Y8'
    regs += list(zip(range(0x120, 0x134, 4),
                     age_out_csc(dfmt, rgb1 and not drgb and not y8sel,
                                 y8sel, t)))
    regs += list(zip(range(0x134, 0x144, 4), AGE_FMT[dfmt][3]))
    regs += [(0x14C + 4 * i, (dst + [0, 0])[i]) for i in range(3)]
    regs += [(0x158, dlofs[0] | ((dlofs + [0])[1] << 16)), (0x15C, 0),
             (0x160, 0)]
    return regs


def vpe_async_jobs(qemu, extra):
    """VPE jobs with every pre-scaler block on random pictures, through
    nvt-engine with the given options; what each wrote, and the status
    and the interrupt before and after each job's time."""
    vpe, ll, ll2, src, dst = NA51103_VPE, 0x01100000, 0x01180000, \
        0x01200000, 0x01400000
    ref, refw, mtr, mtw = 0x01600000, 0x01700000, 0x01780000, 0x01790000
    dst2 = 0x01800000
    outs, sts = [], []

    def lst(regs, nxt=None):
        b = b''.join(struct.pack('<II', v, 0x8F000000 | o) for o, v in regs)
        if nxt is None:
            return b + struct.pack('<II', 0, 0)
        # a "next": the job so far, then the list at nxt (16-aligned)
        return b + struct.pack('<II', (nxt << 8) & 0xFFFFFFFF,
                               0x20000000 | nxt >> 24)

    qt = QTest(qemu, 'nt98332', extra)
    try:
        qt.writel(vpe + 0x404, 5)       # frame end, list end interrupt
        for case in range(6):
            r = random.Random(100 + case)
            sw, sh = [(64, 32), (100, 50), (640, 360), (33, 17), (320, 180),
                      (256, 64)][case]
            y = bytes((x * 3 + yy * 5 + r.randrange(-40, 41)) & 0xFF
                      for yy in range(sh) for x in range(sw))
            uv = bytes(r.randrange(256) for _ in range(sw * sh // 2))
            qt.write(src, y + uv)
            qt.write(ref, bytes(r.randrange(256) for _ in range(sw * sh * 3 // 2)))
            qt.write(mtr, bytes(r.randrange(256)
                                for _ in range(32 * ((sh + 7) // 8))))
            qt.write(dst, b'\xEE' * (sw * sh * 3 // 2))
            qt.write(dst2, b'\xEE' * (sw * sh * 3 // 2))
            regs = [(0x004, 0x38 | (r.randrange(2) << 8)),
                    (0x008, 4 << 10 | 4 | 1 | r.randrange(2) << 24),
                    (0x010, sh << 16 | sw), (0x01C, sw << 16 | sh),
                    (0x020, 0), (0x308, src), (0x30C, 0),
                    (0x500, 0xD | 2 << 11), (0x50C, sh << 16 | sw),
                    (0x360, dst), (0x364, 0), (0x510, sh << 16),
                    (0x550, sw // 2), (0x508, sh), (0x260, 0x804010),
                    # MRNR
                    (0x140, 0x20304050), (0x144, 0x60708090),
                    (0x148, 0x10203040), (0x14C, 0x50607080),
                    (0x130, 40 << 18), (0x138, 60 << 18),
                    (0x168, 9 | 7 << 4 | 5 << 20),
                    # TMNR
                    (0x170, 3 | 8 | (case % 4) << 6),
                    (0x174, 30 << 8 | 20 | 25 << 16 | 40 << 24),
                    (0x17C, 16 | 12 << 8 | 6 << 16 | 9 << 24),
                    (0x178, (case & 1) << 4 | 2 << 5 | 3 << 8 | 1 << 11),
                    (0x200, 7), (0x224, 5),
                    (0x20C, 4 | 8 << 8 | 12 << 16 | 16 << 24),
                    (0x218, 200 | 150 << 8 | 100 << 16 | 50 << 24),
                    (0x230, 220 | 180 << 8 | 90 << 16 | 30 << 24),
                    (0x234, 1 | 8 << 4 | 30 << 8), (0x228, 0x1234),
                    (0x22C, 0x5678), (0x23C, 0x9ABC),
                    (0x310, ref), (0x318, refw), (0x320, mtr), (0x328, mtw),
                    (0x018, sh << 16 | sw), (0x808, 1 << 31 | sw << 16),
                    # sharpening
                    (0x240, 20 << 24 | 30 << 16 | 10 << 8),
                    (0x244, 40 << 16 | 20), (0x248, 3),
                    # a privacy mask
                    (0x900, 1 | 2 << 1), (0x904, 4 << 16 | 4),
                    (0x908, 20 << 16 | 12)]
            regs += [(0x180 + 8 * b, (b * 37 % 200) << 16) for b in range(8)]
            half = sw // 2 & ~1
            # two columns: the left half, a "next", the right half
            col = [(0x800, half), (0x554, half << 16)]
            col2 = [(0x800, half << 16 | (sw - half)),
                    (0x550, (sw - half) // 2),
                    (0x554, (sw - half) << 16 | half)]
            qt.write(ll, lst(regs + col, ll + 0x8000))
            qt.write(ll + 0x8000, lst(col2))
            # and a second fire queued behind it, TMNR on the first's result
            qt.write(ll2, lst([(0x310, refw), (0x318, refw + 0x80000),
                               (0x360, dst2), (0x800, sw),
                               (0x550, sw // 2), (0x554, sw << 16)]))
            qt.writel(vpe + 0x300, ll)
            qt.writel(vpe + 0x000, 0x80000000)
            sts.append((qt.readl(vpe + 0x400) & 5, na51103_pending(qt, 3)))
            qt.writel(vpe + 0x300, ll2)
            qt.writel(vpe + 0x000, 0x80000000)
            qt.step(5 * 1000 * 1000)
            sts.append((qt.readl(vpe + 0x400) & 5, na51103_pending(qt, 3)))
            qt.writel(vpe + 0x400, 5)
            n = sw * sh * 3 // 2
            outs.append(qt.read(dst, n) + qt.read(dst2, n) +
                        qt.read(refw, n) + qt.read(refw + 0x80000, n) +
                        qt.read(mtw, 32 * ((sh + 7) // 8)))
    finally:
        qt.close()
    return outs, sts


def test_na51103_vpe_async(qemu):
    """NA51103's VPE jobs on nvt-engine's worker (async=on, the default)
    write the same bytes as in the register write (async=off), and
    complete at their time, not at the fire."""
    print('nt98332: VPE jobs off the big lock, the same as in the write')
    a, sa = vpe_async_jobs(qemu, [])
    b, sb = vpe_async_jobs(qemu, ['-global', 'nvt-engine.async=off'])
    check('six cases of two fires (two columns, then TMNR on the first\'s '
          'reference), MRNR / TMNR / sharpening / a mask: the frames, '
          'references and motion bits byte-identical',
          [x == y for x, y in zip(a, b)], [True] * 6)
    check('the jobs wrote (not the 0xEE fill)',
          all(x[:64] != b'\xEE' * 64 for x in a), True)
    check('a fire is not done at once (status, SPI 3), the two are by '
          'their time', sa, [(0, False), (5, True)] * 6)
    check('as with async=off', sb, sa)
    # the filters' rows in bands on threads (nvt-engine threads, 4 by
    # default): one thread, and seven (uneven bands), the same bytes --
    # the dither (odd cases) drawn first in the order one pass draws it
    c, _ = vpe_async_jobs(qemu, ['-global', 'nvt-engine.threads=1'])
    d, _ = vpe_async_jobs(qemu, ['-global', 'nvt-engine.threads=7'])
    check('MRNR / TMNR / sharpening in bands of rows: threads 1, 4 and 7 '
          'byte-identical in all six cases',
          ([x == y for x, y in zip(c, a)], [x == y for x, y in zip(d, a)]),
          ([True] * 6, [True] * 6))


def test_na51103_age(qt):
    """The AGE's copy, conversion, rotation, fill and blending, from the
    registers kdrv_age writes (nvt-engine work=age)."""
    print('nt98332: AGE pixel work')
    ag, ll = 0x2F03A0000, 0x01100000
    s1, s2, d = 0x01200000, 0x01300000, 0x01400000

    def run(regs):
        lst = b''.join(struct.pack('<II', v, 0x01000000 | o >> 2)
                       for o, v in regs)
        lst += struct.pack('<IIIIII', 1, 0x01000000, 0x200, 0x07010001, 0, 0)
        qt.write(ll, lst)
        qt.writel(ag + 0x418, ll)
        qt.writel(ag + 0x420, 0)
        qt.writel(ag + 0x41C, 0x1000)
        qt.writel(ag + 0x41C, 0x30101)
        qt.step(2000000)
        return qt.readl(ag + 0x404)

    def argb(*px):
        return b''.join(struct.pack('<I', p) for p in px)

    qt.write(d, bytes(64))
    qt.write(s1, argb(0xFF102030, 0x80405060, 0x00708090, 0xFFA0B0C0))
    sts = run(age_regs([d], 'ARGB8888', [8], 2, 2,
                       src1=('ARGB8888', [s1], [8])))
    check('AGE copy ARGB8888 -> ARGB8888: the pixels and their alpha, '
          '0x404 0', (qt.read(d, 16), sts),
          (argb(0xFF102030, 0x80405060, 0x00708090, 0xFFA0B0C0), 0))
    run(age_regs([d], 'RGB', [6], 2, 2, src1=('ARGB8888', [s1], [8])))
    check('ARGB8888 -> RGB (raw order 2 1 0): R, G, B in memory',
          qt.read(d, 6), bytes([0x10, 0x20, 0x30, 0x40, 0x50, 0x60]))
    run(age_regs([d], 'BGR', [6], 2, 2, src1=('ARGB8888', [s1], [8])))
    check('ARGB8888 -> BGR: B, G, R', qt.read(d, 3),
          bytes([0x30, 0x20, 0x10]))
    run(age_regs([d], 'ARGB1555', [4], 2, 2, src1=('ARGB8888', [s1], [8])))
    check('ARGB8888 -> ARGB1555: 5 bits a channel, alpha bit from >= 0x80',
          qt.read(d, 4), struct.pack('<HH', 0x8000 | 2 << 10 | 4 << 5 | 6,
                                     0x8000 | 8 << 10 | 10 << 5 | 12))

    # colour conversion, BT.601 limited (the destination's type 1)
    qt.write(s1, argb(0xFFFFFFFF, 0xFFFF0000, 0xFF000000, 0xFF0000FF))
    qt.write(d, bytes(16))
    run(age_regs([d, d + 0x100], 'NV12', [2, 2], 2, 2,
                 src1=('ARGB8888', [s1], [8])))
    y = qt.read(d, 4)
    uv = qt.read(d + 0x100, 2)
    check('ARGB8888 -> NV12 (BT.601): white Y 235, red 82, black 16, '
          'blue 41; chroma of the top-left pixel (white: 128, 128)',
          (all(abs(a - b) <= 2 for a, b in zip(y, (235, 82, 16, 41))),
           all(abs(a - 128) <= 2 for a in uv)), (True, True))
    qt.write(s2, bytes([235, 16, 82, 41]) + bytes(12))
    qt.write(s2 + 0x100, bytes([128, 128]))
    run(age_regs([d], 'ARGB8888', [8], 2, 2,
                 src1=('NV12', [s2, s2 + 0x100], [2, 2])))
    px = struct.unpack('<4I', qt.read(d, 16))
    check('NV12 -> ARGB8888 (BT.601): Y 235 white, Y 16 black, opaque',
          (px[0] >> 24, all(abs((px[0] >> k & 0xFF) - 255) <= 2
                            for k in (0, 8, 16)),
           all((px[1] >> k & 0xFF) <= 2 for k in (0, 8, 16))),
          (0xFF, True, True))
    qt.write(s2 + 0x100, bytes([90, 240]))
    run(age_regs([d], 'ARGB8888', [8], 2, 2,
                 src1=('NV21', [s2, s2 + 0x100], [2, 2])))
    p0 = struct.unpack('<I', qt.read(d, 4))[0]
    check('NV21 (V first): U 240, V 90 reads as a blue-ish pixel',
          (p0 & 0xFF) > (p0 >> 16 & 0xFF), True)
    qt.write(s2, bytes([0x80, 0x10, 0x90, 0x20]))
    run(age_regs([d], 'Y8', [2], 2, 1, src1=('UYVY', [s2], [4])))
    check('UYVY -> Y8: the two Ys of the pair', qt.read(d, 2),
          b'\x10\x20')

    # rotation: a 3x2 picture
    qt.write(s1, argb(1, 2, 3, 4, 5, 6))
    for mode, want in ((1, (4, 1, 5, 2, 6, 3)), (2, (6, 5, 4, 3, 2, 1)),
                       (3, (3, 6, 2, 5, 1, 4)), (4, (4, 5, 6, 1, 2, 3)),
                       (5, (6, 3, 5, 2, 4, 1)), (6, (3, 2, 1, 6, 5, 4)),
                       (7, (1, 4, 2, 5, 3, 6)), (0, (1, 2, 3, 4, 5, 6))):
        w, h = (2, 3) if mode & 1 else (3, 2)
        qt.write(d, bytes(24))
        run(age_regs([d], 'ARGB8888', [4 * w], w, h, rot=mode,
                     src1=('ARGB8888', [s1], [12])))
        check('rotation mode %d (90 / 180 / 270 clockwise, 4..7 then '
              'mirrored top to bottom): %dx%d' % (mode, w, h),
              struct.unpack('<6I', qt.read(d, 24)), want)

    # a fill: no source 1, source 2 the pattern colour (0x104 "dst")
    qt.write(d, bytes(32))
    run(age_regs([d], 'ARGB8888', [8], 2, 2, pat=0x80102030))
    check('fill: the pattern colour (ARGB, 0x0E0 bytes reversed)',
          qt.read(d, 16), argb(*[0x80102030] * 4))
    run(age_regs([d, d + 0x100], 'NV12', [2, 2], 2, 2, pat=0xFFFFFFFF))
    check('a white fill into NV12: Y 235', qt.read(d, 4), bytes([235] * 4))

    # blending: source 1 over a source 2 picture, src_over and xor
    qt.write(s1, argb(0x80FF0000, 0xFF00FF00))
    qt.write(s2, argb(0xFF0000FF, 0xFF0000FF))
    run(age_regs([d], 'ARGB8888', [8], 2, 1, src1=('ARGB8888', [s1], [8]),
                 src2=('ARGB8888', [s2], [8]), blend=(0, 0x45002300)))
    p = struct.unpack('<2I', qt.read(d, 8))
    check('"none" (0x104 0x45002300, source 1 by its alpha): half red over '
          'blue; opaque green covers',
          (abs((p[0] >> 16 & 0xFF) - 0x80) <= 1,
           abs((p[0] & 0xFF) - 0x7F) <= 1, p[1] & 0xFFFFFF),
          (True, True, 0x00FF00))
    run(age_regs([d], 'ARGB8888', [8], 2, 1, src1=('ARGB8888', [s1], [8]),
                 src2=('ARGB8888', [s2], [8]), blend=(0, 0x15001300)))
    p = struct.unpack('<I', qt.read(d, 4))[0]
    check('src_over (0x15001300: one, one minus source 1\'s alpha): '
          'source 1 taken as premultiplied', (p >> 16 & 0xFF,
                                              abs((p & 0xFF) - 0x7F) <= 1),
          (0xFF, True))
    run(age_regs([d], 'ARGB8888', [8], 2, 1, src1=('ARGB8888', [s1], [8]),
                 src2=('ARGB8888', [s2], [8]), blend=(0, 0x01000100)))
    check('dst (0x01000100): source 2 as it is', qt.read(d, 8),
          argb(0xFF0000FF, 0xFF0000FF))

    # ARGB1555's 1-bit alpha takes 0x020 [31:24] / [23:16]
    qt.write(s1, struct.pack('<HH', 0x7C00, 0x801F))
    regs = age_regs([d], 'ARGB8888', [8], 2, 1,
                    src1=('ARGB1555', [s1], [4]))
    regs = [(o, v | 0x11220000 if o == 0x020 else v) for o, v in regs]
    run(regs)
    check('ARGB1555 -> ARGB8888: 5 bits widened, alpha bit 0 / 1 = '
          '0x020 [31:24] / [23:16]', qt.read(d, 8),
          argb(0x11FF0000, 0x220000FF))

    # hd_gfx_copy with alpha: ARGB1555 over a 4:2:0 picture that is both
    # source 2 and the destination.  Source 2 is read before the job
    # writes: the same bytes as blending over a copy of it into another
    # picture (before, a pair's chroma written for one pixel was read
    # back, and blended again, by the rest of its 2x2 block)
    w, h = 8, 4
    pic = bytes((x * 29 + y * 53) & 0xFF for y in range(h) for x in range(w))
    # saturated colours: the conversions clamp, so a chroma read back
    # changes the luma too
    uv = bytes((0x10, 0xF0, 0xF0, 0x10)[(x + y) % 4] for y in range(h // 2)
               for x in range(w))
    qt.write(s1, b''.join(struct.pack('<H', (0xFC00, 0x03E0, 0x801F,
                                             0x7FFF)[(x + 2 * y) % 4])
                          for y in range(h) for x in range(w)))
    outs = []
    for inplace in (True, False):
        dst = d if inplace else s2 + 0x1000
        qt.write(d, pic)
        qt.write(d + 0x100, uv)
        qt.write(dst, pic)
        qt.write(dst + 0x100, uv)
        regs = age_regs([dst, dst + 0x100], 'NV12', [w, w], w, h,
                        src1=('ARGB1555', [s1], [2 * w]),
                        src2=('NV12', [d, d + 0x100], [w, w]),
                        blend=(0, 0x45002300))
        # alpha bit 0: 0 (source 2 shows), 1: 0xFF, as the HDAL copy's
        run([(o, (v & 0xFFFF) | 0x00FF0000 if o == 0x020 else v)
             for o, v in regs])
        outs.append(qt.read(dst, w * h) + qt.read(dst + 0x100, w * h // 2))
    check('AGE: ARGB1555 blended over the 4:2:0 picture it writes (alpha '
          'bit 0 / 1: 0 / 0xFF): the same bytes as over a copy of it',
          (outs[0] == outs[1], outs[0] != pic + uv), (True, True))


# ---- nvt-eqos ----------------------------------------------------------

def mdio_read(qt, phy, reg):
    qt.writel(ETH + 0x200, (phy << 21) | (reg << 16) | (3 << 2) | 1)
    check('MDIO read %d completes' % reg, qt.readl(ETH + 0x200) & 1, 0)
    return qt.readl(ETH + 0x204) & 0xFFFF


def test_eqos(qt, pcap):
    print('nvt-eqos')
    gic_enable(qt, SPI_ETH)
    check('HW_FEATURE0: MII and MDIO (SMASEL)',
          qt.readl(ETH + 0x11C) & 0x21, 0x21)
    check('HW_FEATURE2: one Tx and one Rx queue', qt.readl(ETH + 0x124), 0)
    check('BMSR at PHY 1: link up, autoneg done',
          mdio_read(qt, 1, 1) & 0x24, 0x24)
    check('no PHY at address 0', mdio_read(qt, 0, 1), 0xFFFF)

    qt.writel(ETH + 0x1000, 1)
    check('DMA software reset is immediate', qt.readl(ETH + 0x1000) & 1, 0)

    # One Tx descriptor at 0x00100000, a 60-byte frame at 0x00101000
    frame = bytes.fromhex('ffffffffffff525400123456') + b'\x08\x06' + \
        bytes(range(46))
    for i in range(0, len(frame), 4):
        qt.writel(0x00101000 + i,
                  int.from_bytes(frame[i:i + 4].ljust(4, b'\0'), 'little'))
    qt.writel(0x00100000, 0x00101000)                       # TDES0
    qt.writel(0x00100004, 0)                                # TDES1
    qt.writel(0x00100008, (1 << 31) | len(frame))           # IOC, length
    qt.writel(0x0010000C, (1 << 31) | (1 << 29) | (1 << 28) | len(frame))
    qt.writel(ETH + 0x1100 + 0x14, 0x00100000)              # TDLAR
    qt.writel(ETH + 0x1100 + 0x2C, 3)                       # 4 descriptors
    qt.writel(ETH + 0x1100 + 0x34, (1 << 15) | 1)           # NIE, TIE
    qt.writel(ETH + 0x0000, 3)                              # TE, RE
    qt.writel(ETH + 0x1100 + 0x04, 1)                       # ST
    qt.writel(ETH + 0x1100 + 0x08, 1)                       # SR
    check('Rx DMA running, waiting for a packet (RPS0 = 3)',
          (qt.readl(ETH + 0x100C) >> 8) & 0xF, 3)
    qt.writel(ETH + 0x1100 + 0x20, 0x00100010)              # tail: 1 desc
    tdes3 = qt.readl(0x0010000C)
    check('Tx write-back: OWN clear, FD/LD, no error bits',
          tdes3, (1 << 29) | (1 << 28))
    check('TI in the channel status', qt.readl(ETH + 0x1160) & 1, 1)
    check('SPI 34 pending', gic_pending(qt, SPI_ETH), True)
    check('ETH_ISR summarises it',
          (qt.readl(ETH + 0x3008) & 0x3F) != 0, True)
    qt.writel(ETH + 0x1160, 1)
    check('write-1-to-clear releases it', gic_pending(qt, SPI_ETH), False)
    check('and ETH_ISR with it', qt.readl(ETH + 0x3008), 0)
    qt.cmd('clock_step 1000')
    data = open(pcap, 'rb').read()
    check('the frame went out on the wire', frame in data, True)

    # A frame in two descriptors, the tail moved past only the first
    part1, part2 = frame[:20], bytes(reversed(frame[20:]))
    write_bytes(qt, 0x00102000, part1)
    write_bytes(qt, 0x00103000, part2)
    tx_desc(qt, 1, 0x00102000, len(part1), (1 << 29))              # FD
    tx_desc(qt, 2, 0x00103000, len(part2), (1 << 28))              # LD
    qt.writel(ETH + 0x1100 + 0x20, 0x00100020)
    qt.writel(ETH + 0x1100 + 0x20, 0x00100030)
    qt.cmd('clock_step 1000')
    data = open(pcap, 'rb').read()
    check('a frame split across tail writes goes out whole',
          (part1 + part2) in data, True)

    # Over-long: 2 x 8000 bytes, more than the MAC takes
    tx_desc(qt, 3, 0x00110000, 8000, (1 << 29))
    tx_desc(qt, 0, 0x00110000, 8000, (1 << 28))
    qt.writel(ETH + 0x1100 + 0x20, 0x00100010)
    check('an over-long frame is dropped with ES / JT',
          qt.readl(0x0010000C) & 0xC000, 0xC000)


def write_bytes(qt, addr, data):
    for i in range(0, len(data), 4):
        qt.writel(addr + i,
                  int.from_bytes(data[i:i + 4].ljust(4, b'\0'), 'little'))


def tx_desc(qt, idx, buf, length, flags):
    a = 0x00100000 + 16 * idx
    qt.writel(a, buf)
    qt.writel(a + 4, 0)
    qt.writel(a + 8, length)
    qt.writel(a + 12, (1 << 31) | flags | length)


MAC = bytes.fromhex('525400123456')


def test_eqos_rx(qt, sock, port):
    print('nvt-eqos receive')
    ring, bufs = 0x00200000, 0x00210000
    qt.writel(ETH + 0x300, 0x80000000 | MAC[4] | (MAC[5] << 8))
    qt.writel(ETH + 0x304, int.from_bytes(MAC[:4], 'little'))
    for i in range(4):
        qt.writel(ring + 16 * i, bufs + 0x100 * i)
        qt.writel(ring + 16 * i + 12, (1 << 31) | (1 << 30) | (1 << 24))
    qt.writel(ETH + 0x1100 + 0x1C, ring)                    # RDLAR
    qt.writel(ETH + 0x1100 + 0x30, 3)                       # 4 descriptors
    qt.writel(ETH + 0x1100 + 0x28, ring + 0x30)             # tail: desc 3
    qt.writel(ETH + 0x0000, 3)
    qt.writel(ETH + 0x1100 + 0x08, 1 | (64 << 1))           # SR, RBSZ 64

    def send(frame):
        sock.sendto(frame, ('127.0.0.1', port))
        for _ in range(20):
            qt.cmd('clock_step 1000000')

    def rdes3(i):
        return qt.readl(ring + 16 * i + 12)

    other = bytes.fromhex('020000000001') + MAC + b'\x08\x00' + bytes(50)
    send(other)
    check('a frame for another station is filtered out',
          rdes3(0) >> 31, 1)
    big = MAC + bytes.fromhex('020000000002') + b'\x08\x00' + \
        bytes(range(86))
    send(big)
    check('a 100-byte frame spans two 64-byte buffers: FD on the first',
          rdes3(0) & 0xB0000000, 0x20000000)
    check('LD and the frame length on the second',
          rdes3(1) & 0xB0007FFF, 0x10000000 | len(big))
    got = b''.join(qt.readl(bufs + i).to_bytes(4, 'little')
                   for i in range(0, 64, 4)) + \
        b''.join(qt.readl(bufs + 0x100 + i).to_bytes(4, 'little')
                 for i in range(0, 36, 4))
    check('and the bytes are the frame', got[:len(big)], big)
    small = MAC + bytes.fromhex('020000000003') + b'\x08\x00' + bytes(30)
    send(small)
    check('the next frame takes descriptor 2', rdes3(2) >> 28 & 3, 3)
    send(small)
    check('descriptor 3 is the tail: the DMA stops short of it',
          rdes3(3) >> 31, 1)
    qt.writel(ETH + 0x1100 + 0x28, ring)                    # tail: desc 0
    for _ in range(20):
        qt.cmd('clock_step 1000000')
    check('and fills it once the tail moves on', rdes3(3) >> 28 & 3, 3)
    # The ring is back at descriptor 0, which the guest refills and makes the
    # tail: a rewrite of the same tail, as the loaders' Ethernet boot does
    # after every frame, is what lets the waiting DMA take it
    qt.writel(ring + 12, 0xC0000000)
    send(small)
    check('stopped at the tail again', rdes3(0) >> 31, 1)
    qt.writel(ETH + 0x1100 + 0x28, ring)
    for _ in range(20):
        qt.cmd('clock_step 1000000')
    check('rewriting the tail it waits at lets it through',
          rdes3(0) >> 28 & 3, 3)


# ldr r0,=0xF0290000; FCR = 7; 1: wait for LSR.DR; RBR -> THR; b 1b
def nvt_cdb(op, addr=0, size=0, bad=False):
    """A ROM command: the eight halfwords plus 0..7 sum to 0 (scsi_op.h)."""
    c = bytearray(struct.pack('<BBII', 0xC0, op, addr, size).ljust(16, b'\0'))
    total = sum(w + i for i, w in enumerate(struct.unpack('<8H', c)))
    struct.pack_into('<H', c, 14, (-total + (1 if bad else 0)) & 0xFFFF)
    return bytes(c)


def nvt_echo(cdb):
    """What the ROM echoes: the command with a fresh checksum."""
    return nvt_cdb(cdb[1], *struct.unpack_from('<II', cdb, 2))


def nvt_test_loader(base=0xF07C0000):
    """A loader the ROM's check takes: entry and base, size at 0x24,
    0xAA55 at 0x30, halfwords plus indices summing to 0.  It prints OK."""
    img = bytearray(0x80)
    struct.pack_into('<II', img, 0, base + 0x40, base)
    struct.pack_into('<I', img, 0x24, len(img))
    struct.pack_into('<H', img, 0x30, 0xAA55)
    struct.pack_into('<7I', img, 0x40, 0xE59F0010, 0xE3A0104F, 0xE5801000,
                     0xE3A0104B, 0xE5801000, 0xEAFFFFFE, UART0)
    words = struct.unpack('<64H', img)
    total = sum(w + i for i, w in enumerate(words[:63])) + 63
    struct.pack_into('<H', img, 0x7E, -total & 0xFFFF)
    return bytes(img)


class RomSerial:
    """nt98562 with a blank flash and the ROM's fallback, its UART 0 on a
    Unix socket."""

    def __init__(self, qemu, tmp, opts, extra=()):
        flash = os.path.join(tmp, 'blank.bin')
        open(flash, 'wb').write(b'\xff' * (8 << 20))
        self.path = os.path.join(tmp, 'rom-ser.sock')
        if os.path.exists(self.path):
            os.unlink(self.path)
        self.proc = subprocess.Popen(
            [qemu, '-M', 'nt98562,flash-file=%s,rom-fast=on,%s' % (flash, opts),
             '-display', 'none', '-nodefaults',
             '-serial', 'unix:%s,server=on,wait=on' % self.path] +
            list(extra),
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        for _ in range(100):
            if os.path.exists(self.path):
                break
            time.sleep(0.05)
        self.sock = socket.socket(socket.AF_UNIX)
        self.sock.connect(self.path)
        self.sock.settimeout(0.1)

    def send(self, data):
        self.sock.sendall(data)

    def recv(self, n=None, timeout=3.0):
        """Up to n bytes (all that comes in timeout if n is None)."""
        out = b''
        end = time.time() + timeout
        while time.time() < end and (n is None or len(out) < n):
            try:
                out += self.sock.recv(4096)
            except socket.timeout:
                pass
        return out

    def close(self):
        self.sock.close()
        self.proc.kill()
        self.proc.wait()


def test_rom_uart(qemu, tmp):
    """The ROM's UART download, straps at UART: its command engine as read
    from the NA51089 ROM, down to its lack of resync and payload aliasing."""
    print('Mask ROM: UART download (boot-strap=0xc)')
    rs = RomSerial(qemu, tmp, 'boot-strap=0xc')
    try:
        check('UART boot prints nothing', rs.recv(timeout=0.5), b'')
        rs.send(b'\x55' + nvt_cdb(0x81))
        check('a stray byte puts it out of step', rs.recv(timeout=0.5), b'')
        rs.send(b'\0' * 15)
        rs.send(nvt_cdb(0x81))
        check('IS_NVT, back in step: echo and the chip word',
              rs.recv(20), nvt_echo(nvt_cdb(0x81)) + b'\0\0\x21\x70')
        bad = nvt_cdb(0x81, bad=True)
        rs.send(bad)
        check('IS_NVT, bad checksum: echo and zeros', rs.recv(20),
              nvt_echo(bad) + b'\0' * 4)
        rs.send(nvt_cdb(0x03, 0xF07D8000, 0x12345678, bad=True))
        rs.recv(16)
        rs.send(nvt_cdb(0x83, 0xF07D8000))
        got = rs.recv(24)
        check('ADDR_WRITE lands despite a bad checksum',
              got[16:], struct.pack('<II', 0xF07D8000, 0x12345678))
        rs.send(nvt_cdb(0x01))
        check('OPEN_DEVICE: echo', rs.recv(16), nvt_echo(nvt_cdb(0x01)))
        # A payload chunk that reads as WRLOADER moves the store
        alias = nvt_cdb(0x02, 0xF07D1000, 0x20)
        rs.send(nvt_cdb(0x02, 0xF07D0000, 0x40) + b'\x11' * 16 + alias +
                b'\x22' * 16 + b'\x33' * 16)
        check('a payload chunk that is a WRLOADER answers as one',
              rs.recv(16), nvt_echo(alias))
        rs.send(nvt_cdb(0x83, 0xF07D1000))
        check('... and the rest of the payload goes where it says',
              rs.recv(24)[20:], b'\x22' * 4)
        loader = nvt_test_loader()
        rs.send(nvt_cdb(0x02, 0xF07C0000, len(loader)) + loader)
        check('WRLOADER: echo once the loader is in', rs.recv(16),
              nvt_echo(nvt_cdb(0x02, 0xF07C0000, len(loader))))
        rs.send(nvt_cdb(0x82))
        check('WAIT_DONE: echo, the jump, and the loader runs',
              rs.recv(19), nvt_echo(nvt_cdb(0x82)) + b'TOK')
    finally:
        rs.close()


def test_rom_fallback(qemu, tmp):
    """A blank flash with the straps at NOR: the ROM's letters on the way
    through SD, Ethernet (no DHCP server) and USB, then UART."""
    print('Mask ROM: fallback from a blank NOR')
    rs = RomSerial(qemu, tmp, 'rom-fallback=on')
    try:
        start = b'NPIp>K9S1K2HE00003500000037000000D1E1s100FXS1'
        got = rs.recv(timeout=8.0)
        check('NOR fails, no SD card, Ethernet starts',
              got[:len(start)], start)
        check('six DHCP tries, then USB, then UART',
              got[len(start):], b'S1' * 5 + b'K:UK:')
        rs.send(nvt_cdb(0x81))
        check('the UART stage answers', rs.recv(20)[16:], b'\0\0\x21\x70')
    finally:
        rs.close()


def eth_frame(dst, src, ethertype, payload):
    return dst + src + struct.pack('>H', ethertype) + payload


def ip_udp(sip, dip, sport, dport, data):
    udp = struct.pack('>HHHH', sport, dport, 8 + len(data), 0) + data
    hdr = bytearray(struct.pack('>BBHHHBBH4s4s', 0x45, 0, 20 + len(udp), 0, 0,
                                64, 17, 0, socket.inet_aton(sip),
                                socket.inet_aton(dip)))
    total = sum(struct.unpack('>10H', hdr))
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    struct.pack_into('>H', hdr, 10, ~total & 0xFFFF)
    return bytes(hdr) + udp


def bootp_reply(req, kind, yiaddr, siaddr, server_id=None):
    b = bytearray(240)
    b[0:4] = b'\x02\x01\x06\x00'
    b[4:8] = req[4:8]
    b[16:20] = socket.inet_aton(yiaddr)
    b[20:24] = socket.inet_aton(siaddr)
    b[28:34] = req[28:34]
    b[236:240] = b'\x63\x82\x53\x63'
    return bytes(b) + bytes([53, 1, kind, 54, 4]) + \
        socket.inet_aton(server_id or siaddr) + bytes([1, 4, 255, 255, 255, 0, 255])


def test_rom_eth(qemu, tmp):
    """The ROM's Ethernet boot against a hand-driven network (frames over
    UDP, -netdev dgram): what silicon showed on a real LAN."""
    print('Mask ROM: Ethernet boot (boot-strap=4)')
    net = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    net.bind(('127.0.0.1', 0))
    free = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    free.bind(('127.0.0.1', 0))
    qport = free.getsockname()[1]
    free.close()
    rs = RomSerial(qemu, tmp, 'boot-strap=4', extra=[
        '-nic', 'socket,udp=127.0.0.1:%d,localaddr=127.0.0.1:%d' %
        (net.getsockname()[1], qport)])
    srv_mac = b'\x02\x00\x00\x00\x00\x01'
    bcast = b'\xff' * 6
    net.settimeout(3)

    def dhcp_request():
        while True:
            f, addr = net.recvfrom(2048)
            if f[12:14] == b'\x08\x00' and f[23] == 17 and \
                    struct.unpack('>H', f[36:38])[0] == 67:
                return f, addr

    try:
        f, qaddr = dhcp_request()
        mac = f[6:12]
        check('DHCPDISCOVER from a 00:00:00 MAC', mac[:3], b'\0\0\0')
        req = f[42:]
        # an offer whose server elsewhere is off-subnet: not taken
        net.sendto(eth_frame(bcast, srv_mac, 0x0800, ip_udp(
            '10.9.0.1', '255.255.255.255', 67, 68,
            bootp_reply(req, 2, '10.9.0.50', '10.8.0.1'))), qaddr)
        f, _ = dhcp_request()
        check('an offer with siaddr off the subnet: it asks again',
              f[42 + 240:42 + 243], bytes([53, 1, 1]))
        req = f[42:]
        # unicast, to the address it has not taken yet: the xid is all
        # the ROM checks; option 54 names another host than siaddr
        net.sendto(eth_frame(mac, srv_mac, 0x0800, ip_udp(
            '10.9.0.1', '10.9.0.50', 67, 68,
            bootp_reply(req, 2, '10.9.0.50', '10.9.0.1', '10.9.0.99'))), qaddr)
        f, _ = dhcp_request()
        check('a unicast offer is taken: DHCPREQUEST',
              f[42 + 240:42 + 243], bytes([53, 1, 3]))
        check('the REQUEST names siaddr, not option 54',
              f[42 + 240 + 9:42 + 240 + 15],
              bytes([54, 4]) + socket.inet_aton('10.9.0.1'))
        net.sendto(eth_frame(bcast, srv_mac, 0x0800, ip_udp(
            '10.9.0.1', '255.255.255.255', 67, 68,
            bootp_reply(f[42:], 5, '10.9.0.50', '10.9.0.1'))), qaddr)
        frames = [net.recvfrom(2048)[0] for _ in range(2)]
        arp = [x for x in frames if x[12:14] == b'\x08\x06']
        rrq = [x for x in frames if x[12:14] == b'\x08\x00']
        check('an ARP request for the server', bool(arp) and
              arp[0][38:42] == socket.inet_aton('10.9.0.1'), True)
        check('one TFTP read request for loader.bin, from port 2962, '
              'to the offering MAC',
              bool(rrq) and (rrq[0][:6], rrq[0][34:36], rrq[0][36:38],
                             rrq[0][42:55]) ==
              (srv_mac, b'\x0b\x92', b'\x00\x45', b'\x00\x01loader.bin\x00'),
              True)
        net.settimeout(2.5)
        try:
            extra = net.recvfrom(2048)[0]
        except socket.timeout:
            extra = b''
        check('no timeout, no retransmission while it waits', extra, b'')
        console = rs.recv(timeout=0.5)
        check('its letters: offer, request, ARP, read request',
              b'OfIP 0A090032 SRV 0A090001' in console and
              console.rstrip().endswith(b'cAkS3S4'), True)
        net.sendto(eth_frame(bcast, srv_mac, 0x0806, struct.pack(
            '>HHBBH', 1, 0x0800, 6, 4, 1) + srv_mac +
            socket.inet_aton('10.9.0.1') + bytes(6) +
            socket.inet_aton('10.9.0.50')), qaddr)
        reply = net.recvfrom(2048)[0]
        check('an ARP request for its address is answered',
              (reply[:6], reply[12:14], reply[20:22], reply[22:28],
               reply[28:32]),
              (srv_mac, b'\x08\x06', b'\x00\x02', mac,
               socket.inet_aton('10.9.0.50')))
        rs.recv(timeout=0.3)
        loader = nvt_test_loader()
        net.sendto(eth_frame(mac, srv_mac, 0x0800, ip_udp(
            '10.9.0.1', '10.9.0.50', 69, 2962,
            b'\x00\x03\x00\x01' + loader)), qaddr)
        got = rs.recv(timeout=2.0)
        check('one short block: ACK, "Dn", the jump and the loader',
              got.endswith(b't00000001DnTOK'), True)
    finally:
        rs.close()
        net.close()


UART_ECHO = [0xE59F001C, 0xE3A01007, 0xE5801008, 0xE5901014, 0xE3110001,
             0x0AFFFFFC, 0xE5902000, 0xE5802000, 0xEAFFFFF9, 0xF0290000]


def test_uart_rx_after_fifo_reset(qemu, tmp):
    """Bytes queued on the backend before the guest initialises its UART:
    one lands in RBR (FIFO off) and the backend stops polling.  The guest
    then resets the receive FIFO and spins on LSR, never reading RBR -- as
    U-Boot's ns16550 tstc() does at "Hit any key to stop autoboot".  A
    spinning vCPU makes no main-loop events, so without
    qemu/patches/0003 nothing more ever arrives.  Needs a real guest:
    qtest's own commands wake the main loop and hide the stall."""
    print('UART input across a receive-FIFO reset')
    kernel = os.path.join(tmp, 'echo.bin')
    open(kernel, 'wb').write(struct.pack('<%dI' % len(UART_ECHO), *UART_ECHO))
    ser_path = os.path.join(tmp, 'echo-ser.sock')
    mon_path = os.path.join(tmp, 'echo-mon.sock')
    proc = subprocess.Popen(
        [qemu, '-M', 'nt98562', '-display', 'none', '-nodefaults', '-S',
         '-kernel', kernel,
         '-serial', 'unix:%s,server=on,wait=off' % ser_path,
         '-monitor', 'unix:%s,server=on,wait=off' % mon_path],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        for _ in range(100):
            if os.path.exists(ser_path) and os.path.exists(mon_path):
                break
            time.sleep(0.05)
        ser = socket.socket(socket.AF_UNIX)
        ser.connect(ser_path)
        mon = socket.socket(socket.AF_UNIX)
        mon.connect(mon_path)
        ser.sendall(b'abc')
        # Still paused: wait until 'a' really sits in RBR (LSR.DR, read
        # through the monitor, which does not touch RBR) -- the state the
        # stall needs -- before the guest runs.
        mon.settimeout(0.2)
        dr = False
        for _ in range(100):
            mon.sendall(b'xp /1wx 0x%x\n' % (UART0 + 0x14))
            time.sleep(0.05)
            try:
                if re.search(rb': 0x[0-9a-f]*[13579bdf]\b', mon.recv(4096)):
                    dr = True
                    break
            except socket.timeout:
                pass
        check('a byte waits in RBR before the guest runs', dr, True)
        mon.sendall(b'cont\n')
        got = b''
        ser.settimeout(0.2)
        end = time.time() + 3
        while time.time() < end and b'c' not in got:
            try:
                got += ser.recv(64)
            except socket.timeout:
                pass
        # 'a' sat in RBR and went with the FIFO reset, as on silicon
        check('input queued before UART init is echoed after its FIFO '
              'reset', got, b'bc')
        mon.sendall(b'quit\n')
        proc.wait(timeout=10)
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait()


def find_nodes(dtb, names):
    """Offsets of FDT_BEGIN_NODE tokens naming these nodes, -1 if absent."""
    return [dtb.find(b'\0\0\0\x01' + n.encode() + b'\0') for n in names]


def test_fdt(qemu, tmp):
    print('generated device tree')
    kernel = os.path.join(tmp, 'kernel.bin')
    open(kernel, 'wb').write(b'\xfe\xff\xff\xea')       # b .
    dtb = os.path.join(tmp, 'nt98562.dtb')
    subprocess.run([qemu, '-M', 'nt98562', '-machine', 'dumpdtb=' + dtb,
                    '-kernel', kernel, '-display', 'none', '-nodefaults'],
                   capture_output=True, timeout=30)
    data = open(dtb, 'rb').read() if os.path.exists(dtb) else b''
    check('dumped', data[:4] == b'\xd0\x0d\xfe\xed', True)
    check('root compatible matches mach-nvt-ivot',
          b'novatek,na51089\0nvt,ca9\0' in data, True)
    cg, pclk = find_nodes(data, ['cg@f0020000', 'periph_clk'])
    check('nvt,core_clk before nvt,periph_clk', 0 < cg < pclk, True)
    order = find_nodes(data, ['sdio', 'sdio2', 'uart', 'eth', 'misc'])
    check('pinmux children in PIN_FUNC order',
          all(0 < a < b for a, b in zip(order, order[1:])), True)
    check('chip-ID node for nvt_get_chip_id()', b'nvt,nvt_top' in data, True)
    check('the USB host and OTP nodes ehci-na51089.c needs',
          b'nvt,ehci-nvtivot\0' in data and b'nvt,nvt_otp\0' in data, True)
    check('the PWM node pwm-na51055.c binds', b'nvt,nvt_pwm\0' in data, True)
    check('the RNG node nvt-rng.c binds: rng@f0680000, nvt,nvt_rng',
          find_nodes(data, ['rng@f0680000'])[0] > 0 and
          b'nvt,nvt_rng\0' in data, True)
    check('the HDAL media nodes, units and limits',
          find_nodes(data, ['sie@f0c00000', 'ime@f0c40000', 'h26x@f0a10000',
                            'jpg@f0a00000', 'dai@f0630000', 'nvtmpp',
                            'isf_vdoenc', 'hdal-maxpath-cfg', 'hdal-memory',
                            'pll_preset@0']).count(-1), 0)
    check('the crypto, hash and RSA nodes the na51089 drivers bind',
          find_nodes(data, ['crypto@f0620000', 'hash@f0670000',
                            'rsa@f06a0000']).count(-1) == 0 and
          all(b'nvt,nvt_%s\0' % n in data for n in (b'crypto', b'hash', b'rsa')),
          True)
    check('the timer node kdrv_comm.ko binds: timer@f0040000, nvt,nvt_timer',
          find_nodes(data, ['timer@f0040000'])[0] > 0 and
          b'nvt,nvt_timer\0' in data, True)
    check('the eMMC host node: mmc@f0510000, nvt,nvt_mmc3',
          find_nodes(data, ['mmc@f0510000'])[0] > 0 and
          b'nvt,nvt_mmc3\0' in data, True)
    check('three I2C nodes under the names i2c-nvt.c clocks by',
          find_nodes(data, ['i2c@f0220000', 'i2c2@f0350000',
                            'i2c3@f03a0000']).count(-1), 0)
    check('three SPI nodes under the names spi-na51055.c clocks by',
          find_nodes(data, ['spi@f0230000', 'spi@f0320000',
                            'spi@f0340000']).count(-1) == 0 and
          data.count(b'nvt,nvt_spi\0') == 3, True)
    check('the NOR under spinor.c', b'nvt,nvt_spinor\0' in data and
          b'spi_nor.0\0' in data, True)

    # nvt-mem-tbl.dtsi: the DDR the board has (cfg_566_IPCAM1_EVB 128 MB),
    # which load_novatek reads to tell a 64 MB board from a 128 MB one
    check('nvt_memory_cfg/dram: the machine\'s 224 MB',
          (find_nodes(data, ['nvt_memory_cfg', 'dram']).count(-1),
           cells(0, 0x0E000000) in data), (0, True))

    subprocess.run([qemu, '-M', 'nt98562', '-m', '64M',
                    '-machine', 'dumpdtb=' + dtb, '-kernel', kernel,
                    '-display', 'none', '-nodefaults'],
                   capture_output=True, timeout=30)
    small = open(dtb, 'rb').read()
    check('-m 64: nvt_memory_cfg/dram says 64 MB, as on an NT98562',
          (find_nodes(small, ['dram'])[0] > 0, cells(0, 0x04000000) in small),
          (True, True))

    # one-cell sizes: RAM ends at most where the peripherals start
    subprocess.run([qemu, '-M', 'nt98562', '-m', '3840M',
                    '-machine', 'dumpdtb=' + dtb, '-kernel', kernel,
                    '-display', 'none', '-nodefaults'],
                   capture_output=True, timeout=30)
    check('-m 3840M: RAM up to the peripherals, dram 0xF0000000',
          cells(0, 0xF0000000) in open(dtb, 'rb').read(), True)
    r = subprocess.run([qemu, '-M', 'nt98562', '-m', '4G', '-kernel', kernel,
                        '-display', 'none', '-nodefaults'],
                       capture_output=True, timeout=30)
    check('-m 4G: refused, it runs into the peripherals',
          (r.returncode != 0, b'runs into the peripherals' in r.stderr),
          (True, True))
    check('-m 64: the SDK split, Linux 30 MB, the media pool the rest',
          (find_nodes(small, ['hdal-memory'])[0] > 0,
           cells(0, 0x01E00000) in small,
           cells(0x01E00000, 0x02200000) in small), (True, True, True))
    check('224 MB: Linux 128 MB, the pool 96 MB after it',
          (cells(0, 0x08000000) in data, cells(0x08000000, 0x06000000) in data),
          (True, True))

    nand = os.path.join(tmp, 'fdt-nand.bin')
    with open(nand, 'wb') as f:
        f.truncate(NAND_SIZE)
    subprocess.run([qemu, '-M', 'nt98566,flash-file=' + nand,
                    '-machine', 'dumpdtb=' + dtb, '-kernel', kernel,
                    '-display', 'none', '-nodefaults'],
                   capture_output=True, timeout=30)
    data = open(dtb, 'rb').read()
    check('a NAND image gets the node spinand.c binds',
          b'nvt,nvt_spinand\0' in data and b'spi_nand.0\0' in data and
          b'nvt,nvt_spinor' not in data, True)
    os.unlink(nand)


def test_na51055(qemu, tmp):
    """NT98525 / NT98528 (NA51055 / NA51084): NA51089's die with deltas."""
    kernel = os.path.join(tmp, 'kernel.bin')
    open(kernel, 'wb').write(b'\xfe\xff\xff\xea')       # b .
    # machine, chip ID, PLL8 RATE0 (nvt-cg layout), its ratio
    for machine, chip, pll8, ratio in (('nt98525', 0x4821, 0x1188, 0x855555),
                                       ('nt98528', 0x5021, 0x47E0, 0x10AAAA),
                                       ('nt98523', 0x4821, 0x1188, 0x855555),
                                       ('nt98529', 0x5021, 0x47E0, 0x10AAAA)):
        print('%s (NA51055 SDK)' % machine)
        dtb = os.path.join(tmp, machine + '.dtb')
        subprocess.run([qemu, '-M', machine, '-machine', 'dumpdtb=' + dtb,
                        '-kernel', kernel, '-display', 'none', '-nodefaults'],
                       capture_output=True, timeout=30)
        data = open(dtb, 'rb').read() if os.path.exists(dtb) else b''
        check('dumped', data[:4] == b'\xd0\x0d\xfe\xed', True)
        check('root compatible novatek,na51055',
              b'novatek,na51055\0nvt,ca9\0' in data, True)
        check('two CPUs, the second with a cpu-release-addr',
              find_nodes(data, ['cpu@0', 'cpu@1']).count(-1) == 0 and
              b'cpu-release-addr\0' in data, True)
        check('UART4..6 and I2C 4 / 5',
              find_nodes(data, ['uart@f0380000', 'uart@f03e0000',
                                'uart@f03f0000', 'i2c4@f03b0000',
                                'i2c5@f03c0000']).count(-1), 0)
        check('hash at 0xF0700000, not NA51089\'s 0xF0670000',
              find_nodes(data, ['hash@f0700000', 'hash@f0670000']),
              [find_nodes(data, ['hash@f0700000'])[0], -1])
        check('ai node with CNN2 (0xF0D60000), sie with SIE5 (0xF0D80000)',
              b'\xf0\xd6\x00\x00' in data and b'\xf0\xd8\x00\x00' in data,
              True)
        check('no SPI nodes: their interrupts on this die are not known',
              b'nvt,nvt_spi\0' in data, False)
        check('SDIO1 card detect on C_GPIO 9', b'cd_gpio\0' in data, True)
        check('ife2 node', find_nodes(data, ['ife2@f0d00000'])[0] >= 0, True)

        qt = QTest(qemu, machine, ['-kernel', kernel])
        try:
            check('TOP chip ID', qt.readl(TOP + 0xF0) >> 16, chip)
            got = sum((qt.readl(0xF0020000 + pll8 + 4 * i) & 0xFF) << (8 * i)
                      for i in range(3))
            check('PLL8 ratio where this die keeps it', got, ratio)
            qt.writel(0xF07F8004, 0x12345678)
            check('boot SRAM page around the release word keeps writes',
                  qt.readl(0xF07F8004), 0x12345678)
            msg = (b'abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnop'
                   b'nopq') * 2
            check('hash: two chunks, the IV byte-reversed '
                  '(na51055_hash.c)',
                  hash_chunked_sha1(qt, 0xF0700000, 0x01300000, msg,
                                    True).hex(),
                  hashlib.sha1(msg).hexdigest())
            test_ife2(qt)
            dram2 = machine in ('nt98525', 'nt98528')
            word = b'dram2 at 1 GiB..'
            for at in (0x40000000, 0x60000000 - 16):
                qt.write(at, word)
                check('second DRAM at 0x%X%s' % (at, '' if dram2 else
                                                 ': none on this board'),
                      qt.read(at, 16) == word, dram2)
            check('and it is not the first one again',
                  qt.read(0, 16) == word, False)
        finally:
            qt.close()


IFE2 = 0xF0D00000


def test_ife2(qt):
    gic_enable(qt, 9)
    qt.writel(IFE2 + 0x08, 1 << 31)
    qt.writel(IFE2 + 0x00, 1 << 1)
    check('IFE2: a job runs', qt.readl(IFE2 + 0x0C), 0)
    qt.step(1000 * 1000)
    check('its frame end (bit 31), SPI 9',
          (qt.readl(IFE2 + 0x0C), gic_pending(qt, 9)), (1 << 31, True))
    qt.writel(IFE2 + 0x0C, 1 << 31)
    qt.write(LL, struct.pack('<Q', 0))
    qt.writel(IFE2 + 0x2C, LL)
    qt.writel(IFE2 + 0x00, 1 << 28)
    qt.step(1000 * 1000)
    check('a list: frame, job (3) and list end (0)', qt.readl(IFE2 + 0x0C),
          1 << 31 | 1 << 3 | 1)
    qt.writel(IFE2 + 0x0C, 0xFFFFFFFF)
    check('write 1 to clear', (qt.readl(IFE2 + 0x0C), gic_pending(qt, 9)),
          (0, False))


def test_board_pins(qemu, tmp):
    """sd-cd-gpio= and gpio-high=, on both dies"""
    print('sd-cd-gpio= and gpio-high=')
    card = os.path.join(tmp, 'cd.img')
    open(card, 'wb').write(bytes(1 << 20))
    kernel = os.path.join(tmp, 'kernel-pins.bin')
    open(kernel, 'wb').write(b'\xfe\xff\xff\xea')      # b .

    def pin(qt, n):
        return qt.readl(GPIO + n // 32 * 4) >> n % 32 & 1

    for machine in ('nt98566', 'nt98528'):
        for drive in ([], ['-drive', 'if=sd,index=0,format=raw,file=' + card]):
            qt = QTest(qemu, machine + ',sd-cd-gpio=0x85,gpio-high=9/0xE1',
                       ['-kernel', kernel] + drive)
            try:
                check('%s: D_GPIO 5 %s card, the pulled-up pins high, a '
                      'neighbour low' % (machine, 'low with a' if drive else
                                         'high without a'),
                      [pin(qt, n) for n in (0x85, 9, 0xE1, 10)],
                      [0 if drive else 1, 1, 1, 0])
            finally:
                qt.close()
        qt = QTest(qemu, machine + ',sd-cd-gpio=0', ['-kernel', kernel])
        try:
            check('%s: pin 0 is a pin, C_GPIO 9 then free' % machine,
                  [pin(qt, n) for n in (0, 9)], [1, 0])
        finally:
            qt.close()
    for opt, want in (('', cells(9, 0, 0)),
                      (',sd-cd-gpio=0x85', cells(0x85, 0, 0))):
        dtb = os.path.join(tmp, 'cd.dtb')
        subprocess.run([qemu, '-M', 'nt98528' + opt, '-machine',
                        'dumpdtb=' + dtb, '-kernel', kernel, '-display',
                        'none', '-nodefaults'], capture_output=True,
                       timeout=30)
        data = open(dtb, 'rb').read()
        # FDT_PROP, 12 bytes, the name's offset: pll_config is <9 0 0> too
        name = data.find(b'\0cd_gpio\0') + 1 - struct.unpack(
            '>I', data[12:16])[0]
        check("the tree's cd_gpio%s" % opt,
              data.count(cells(3, 12, name) + want), 1)
        os.unlink(dtb)
    for opt in ('sd-cd-gpio=256', 'gpio-high=256', 'gpio-high=9/x',
                'gpio-high=9//10', 'gpio-high=-1'):
        r = subprocess.run([qemu, '-M', 'nt98566,' + opt, '-display', 'none',
                            '-nodefaults', '-S'], capture_output=True,
                           text=True, stdin=subprocess.DEVNULL, timeout=30)
        check('%s is refused' % opt,
              (r.returncode, 'is not a pin' in r.stderr), (1, True))


def test_dram2_large_ram(qemu, tmp):
    """-m past 1 GiB covers the second DRAM's addresses itself"""
    kernel = os.path.join(tmp, 'kernel-ram.bin')
    open(kernel, 'wb').write(b'\xfe\xff\xff\xea')      # b .
    for size in ('1G', '1536M'):
        qt = QTest(qemu, 'nt98528', ['-kernel', kernel, '-m', size])
        try:
            qt.write(0x40000000, b'over 1 GiB')
            check('nt98528 -m %s: RAM at 0x40000000' % size,
                  qt.read(0x40000000, 10), b'over 1 GiB')
        finally:
            qt.close()


def test_nand_stand_in(qemu, qemu_aarch64, tmp):
    """The loader stand-in's SPI NAND path on every Novatek machine: the
    tree from block 2, U-Boot from partition_uboot, SHMINFO saying NAND."""
    print('SPI NAND flash boot, every machine')
    nand = os.path.join(tmp, 'boot-nand-all.bin')
    payload, dtb = make_boot_image(nand, nand=True)
    for machine in ('nt98562', 'nt98566', 'nt98525', 'nt98528', 'nt98533',
                    'nt98560', 'nt98561', 'nt98523', 'nt98529', 'nt98532'):
        qt = QTest(qemu, machine + ',flash-file=' + nand)
        try:
            check('%s: U-Boot from NAND, the tree from block 2' % machine,
                  (qt.read(0x3900000, len(payload)) == payload,
                   qt.read(0x100000, len(dtb)) == dtb), (True, True))
            check('%s: SHMINFO boot.LdStorage SPI NAND' % machine,
                  struct.unpack_from('<H', qt.read(0x200000 + 42, 2))[0], 2)
            check('%s: an ARM branch to U-Boot at 0' % machine,
                  struct.unpack('<II', qt.read(0, 8)),
                  (0xE51FF004, 0x3900000))
        finally:
            qt.close()
    os.unlink(nand)

    if not os.path.exists(qemu_aarch64):
        return
    # NA51103: its flash controller's node, the tree plain in block 2
    tree = {
        '#address-cells': cells(2), '#size-cells': cells(2),
        'nvt_memory_cfg': {
            '#address-cells': cells(1), '#size-cells': cells(1),
            'fdt': {'reg': cells(0x100000, 0x100000)},
            'shmem': {'reg': cells(0xA00000, 0x100000)},
            'uboot': {'reg': cells(NA51103_UBOOT, 0x2000000)},
        },
        'nand@2,f0180000': {
            'compatible': b'nvt,nvt_spinand\0',
            '#address-cells': cells(2), '#size-cells': cells(2),
            'partition_uboot': {'reg': cells(0, 0xC0000, 0, 0x100000)},
        },
    }
    dtb = fdt_blob(tree)
    head = struct.pack('<IIQ', 0x1400000A, 0xD503201F, NA51103_UBOOT)
    payload = head + bytes(range(256)) * 16
    img = bytearray(b'\xff' * NAND_SIZE)
    img[0x40000:0x40000 + len(dtb)] = dtb
    img[0xC0000:0xC0000 + len(payload)] = payload
    path = os.path.join(tmp, 'nt98332-nand.bin')
    open(path, 'wb').write(img)
    qt = QTest(qemu_aarch64, 'nt98332,flash-file=' + path)
    try:
        check('nt98332: U-Boot from NAND, the tree from block 2',
              (qt.read(NA51103_UBOOT, len(payload)) == payload,
               qt.read(0x100000, len(dtb)) == dtb), (True, True))
        check('nt98332: SHMINFO boot.LdStorage SPI NAND',
              struct.unpack_from('<H', qt.read(0xA00000 + 42, 2))[0], 2)
        check('nt98332: an AArch64 branch to U-Boot at 0',
              struct.unpack('<IIQ', qt.read(0, 16)),
              (0x58000041, 0xD61F0020, NA51103_UBOOT))
    finally:
        qt.close()
    os.unlink(path)


# ---- nt98323: NA51068 ----------------------------------------------------

NA51068_GICD = 0xF9C01000
NA51068_TMR = 0xFE8C0000
NA51068_SPI020 = 0xFA900000


def na51068_pending(qt, spi):
    n = 32 + spi
    return bool(qt.readl(NA51068_GICD + 0x200 + (n // 32) * 4) &
                (1 << (n % 32)))


def spi020_cmd(qt, inst, count=0, addr=None, alen=0, read=True, sts=False):
    """One SPI020 command: CMD1 address, CMD2 lengths, CMD3 count, CMD4."""
    if addr is not None:
        qt.writel(NA51068_SPI020 + 0x00, addr)
    qt.writel(NA51068_SPI020 + 0x04, (1 << 24) | alen)
    qt.writel(NA51068_SPI020 + 0x08, count)
    qt.writel(NA51068_SPI020 + 0x0C, (inst << 24) | (0 if read else 2) |
              (4 if sts else 0))


def test_nt98323(qemu, tmp):
    print('nt98323 (NA51068)')
    kernel = os.path.join(tmp, 'kernel.bin')
    open(kernel, 'wb').write(b'\xfe\xff\xff\xea')       # b .
    out = subprocess.run([qemu, '-M', 'nt98323', '-display', 'none',
                          '-nodefaults', '-kernel', kernel],
                         capture_output=True, text=True, timeout=30)
    check('-kernel without a board tree is refused',
          'needs a board device tree' in out.stderr, True)

    # The SDK's NOR layout (cfg_98323_DDR4_4GX1_NOR_EVB): the tree at
    # 0x10000 with the SPI020's node, U-Boot at 0x50000 for 0x1E000000.
    tree = {
        '#address-cells': cells(1), '#size-cells': cells(1),
        'nvt_memory_cfg': {
            '#address-cells': cells(1), '#size-cells': cells(1),
            'fdt': {'reg': cells(0x80000, 0x80000)},
            'shmem': {'reg': cells(0xA00000, 0x100000)},
            'uboot': {'reg': cells(0x1E000000, 0x1F80000)},
        },
        'nor@fa900000': {
            'compatible': b'nvt,nvt_spi020_nor\0',
            '#address-cells': cells(2), '#size-cells': cells(2),
            'partition_uboot': {'reg': cells(0, 0x50000, 0, 0x70000)},
        },
    }
    dtb = fdt_blob(tree)
    uboot = b'\xfe\xff\xff\xea' + bytes(range(256)) * 4     # b .
    nor = os.path.join(tmp, 'nt98323-nor.bin')
    img = bytearray(b'\xff' * (8 << 20))
    pattern = bytes(range(256)) * 4
    img[0x1000:0x1000 + len(pattern)] = pattern
    img[0x10000:0x10000 + len(dtb)] = dtb
    img[0x50000:0x50000 + len(uboot)] = uboot
    open(nor, 'wb').write(img)
    qt = QTest(qemu, 'nt98323,flash-file=' + nor)
    try:
        check('flash boot: U-Boot from partition_uboot, the tree from 0x10000',
              (qt.read(0x1E000000, len(uboot)) == uboot,
               qt.read(0x80000, len(dtb)) == dtb), (True, True))
        check('flash boot: SHMINFO LD_NVT, boot.LdStorage SPI NOR',
              (qt.read(0xA00000, 6),
               struct.unpack_from('<H', qt.read(0xA00000 + 42, 2))[0]),
              (b'LD_NVT', 3))
        check('flash boot: an ARM branch to U-Boot at 0',
              struct.unpack('<II', qt.read(0, 8)), (0xE51FF004, 0x1E000000))
        check('CG: the CPU on the APLL (CPU_CKCTRL bit 31)',
              qt.readl(0xFE000100) >> 31, 1)
        pll16 = sum((qt.readl(0xFE0107E0 + 4 * i) & 0xFF) << (8 * i)
                    for i in range(3))
        check('CG: PLL16 100 MHz, so periph_clk is 100 MHz', pll16,
              0x10AAAA)
        # U-Boot's clock.c: CPU 1400 MHz, PLL16 0x1D2AAA (dropped)
        for i, b in enumerate((0xAA, 0x2A, 0x1D)):
            qt.writel(0xFE0107E0 + 4 * i, b)
        check('CG: PLL16 ignores U-Boot\'s 1400 MHz', qt.readl(0xFE0107E8),
              0x10)
        check('TOP: TOP_VERSION readable', qt.readl(0xFE0300F0), 0)

        # FTTMR010: timer 1 free-running down from 0xFFFFFFFF at 12 MHz
        qt.writel(NA51068_TMR + 0x38, 0x1FF)
        qt.writel(NA51068_TMR + 0x14, 0xFFFFFFFF)
        qt.writel(NA51068_TMR + 0x10, 0xFFFFFFFF)
        qt.writel(NA51068_TMR + 0x30, 1 << 3)
        qt.step(1000000)
        gone = 0xFFFFFFFF - qt.readl(NA51068_TMR + 0x10)
        check('FTTMR010: timer 1 counts down 12000 a millisecond',
              11900 <= gone <= 12100, True)
        # timer 0: a one-shot of 100 us, its overflow interrupt on SPI 35
        qt.writel(NA51068_TMR + 0x38, 0x1FF & ~7)
        qt.writel(NA51068_TMR + 0x04, 0)
        qt.writel(NA51068_TMR + 0x00, 1200)
        qt.writel(NA51068_TMR + 0x30, (1 << 3) | 1 | 4)
        qt.step(50000)
        check('FTTMR010: no interrupt before the count runs out',
              na51068_pending(qt, 35), False)
        qt.step(100000)
        check('FTTMR010: timer 0 overflow, SPI 35 pending',
              (qt.readl(NA51068_TMR + 0x34) & 4, na51068_pending(qt, 35)),
              (4, True))
        check('FTTMR010: a one-shot (LOAD 0) stops at 0',
              qt.readl(NA51068_TMR + 0x00), 0)
        qt.writel(NA51068_TMR + 0x34, 4)
        check('FTTMR010: INTR_STATE write-1-clears, the line drops',
              (qt.readl(NA51068_TMR + 0x34), na51068_pending(qt, 35)),
              (0, False))

        # SPI020: RDID, a READ, a status read, completion in INT_STS
        qt.writel(NA51068_SPI020 + 0x20, 2)
        spi020_cmd(qt, 0x9F, count=3)
        check('SPI020: RX data ready (STATUS bit 1)',
              qt.readl(NA51068_SPI020 + 0x18) & 2, 2)
        check('SPI020: RDID of the 8 MiB W25Q64',
              qt.readl(NA51068_SPI020 + 0x100) & 0xFFFFFF, 0x1740EF)
        check('SPI020: completion with the last byte, SPI 32 pending',
              (qt.readl(NA51068_SPI020 + 0x24) & 1, na51068_pending(qt, 32)),
              (1, True))
        qt.writel(NA51068_SPI020 + 0x24, 1)
        spi020_cmd(qt, 0x03, count=16, addr=0x1000, alen=3)
        got = b''.join(struct.pack('<I', qt.readl(NA51068_SPI020 + 0x100))
                       for _ in range(4))
        check('SPI020: READ 0x03 returns the image', got, pattern[:16])
        qt.writel(NA51068_SPI020 + 0x24, 1)
        spi020_cmd(qt, 0x05, sts=True)
        check('SPI020: RDSR into READ_STS, not busy',
              (qt.readl(NA51068_SPI020 + 0x28) & 1,
               qt.readl(NA51068_SPI020 + 0x24) & 1), (0, 1))

        qt.writel(0xFE0B9004, 0x12345678)
        check('the release page keeps writes',
              qt.readl(0xFE0B9004), 0x12345678)

        # both MACs: nvt-eqos with MDIO present and the PHY at address 1
        for n, base in enumerate((0xFCC00000, 0xFCD00000)):
            check('MAC %d: HW feature 0 says MDIO (the driver needs it)' % n,
                  qt.readl(base + 0x11C) & (1 << 5), 1 << 5)
            qt.writel(base + 0x200, (1 << 21) | (1 << 16) | (3 << 2) | 1)
            check('MAC %d: MDIO read of the PHY BMSR completes, link up' % n,
                  (qt.readl(base + 0x200) & 1,
                   bool(qt.readl(base + 0x204) & (1 << 2))), (0, True))

        na51068_codecs(qt)
        # OSG (kdrv_osg 1.02.2): a one-job link list drawing an opaque
        # mask into a 64x32 4:2:0 picture; done in 0x70 bit 0 and SPI 23
        osg, ll, pic = 0xFD100000, 0x100000, 0x200000
        qt.write(pic, b'\x10' * (64 * 32) + b'\x80' * (64 * 16))
        cmds = [(0x000, 0x00052083), (0x010, pic), (0x00C, 32), (0x014, 64),
                (0x01C, 8 | (4 << 16)), (0x020, 0),
                (0x028, 0x90 | (0x55 << 8) | (0xA0 << 16) | (0x66 << 24)),
                (0x024, 7 << 4)]
        lst = b''.join(struct.pack('<II', v, 0x8000F000 | o) for o, v in cmds)
        lst += struct.pack('<II', 0, 0x20000000) + struct.pack('<II', 0, 0)
        qt.write(ll, lst)
        qt.writel(osg + 0x30, ll)
        qt.step(10 * 1000 * 1000)
        check('OSG: the list ran, done in 0x70, SPI 23 pending',
              (qt.readl(osg + 0x70) & 1, na51068_pending(qt, 23)), (1, True))
        check('OSG: the mask is in the picture (Y0 / Y1, Cr / Cb)',
              (qt.read(pic, 2), qt.read(pic + 8, 1), qt.read(pic + 64 * 4, 1),
               qt.read(pic + 64 * 32, 2)),
              (b'\x55\x66', b'\x10', b'\x10', crcb(b'\x90\xa0')))
        qt.writel(osg + 0x70, 1)
        check('OSG: status written back clears it and the line',
              (qt.readl(osg + 0x70) & 1, na51068_pending(qt, 23)), (0, False))
    finally:
        qt.close()
    os.unlink(nor)


def jpg68_tables(bits, vals, root, size):
    """FTMCP100 multi-level decode table entries (open_kdrv_jpg's j68_dec_huff,
    which reproduces the vendor's): returns (root bits, entries)."""
    codes, code, k = [], 0, 0
    for ln in range(1, 17):
        for _ in range(bits[ln - 1]):
            codes.append((ln, code, vals[k]))
            code += 1
            k += 1
        code <<= 1
    mx = max(c[0] for c in codes)
    root = min(max(root, min(c[0] for c in codes)), mx)
    left = [0] * 18
    for c in codes:
        left[c[0]] += 1
    ent, nxt = [0] * size, [1 << root]

    def fill(off, tb, w, grp):
        i = 0
        while i < len(grp):
            ln, c, sym = grp[i]
            if ln <= w + tb:
                rem = ln - w
                base = (c & ((1 << rem) - 1)) << (tb - rem)
                for e in range(1 << (tb - rem)):
                    ent[off + base + e] = 0x4000 | (rem - 1) << 11 | sym
                left[ln] -= 1
                i += 1
                continue
            mask = (1 << tb) - 1
            p = (c >> (ln - w - tb)) & mask
            sub = [x for x in grp[i:] if x[0] > w + tb and
                   (x[1] >> (x[0] - w - tb)) & mask == p]
            ww = w + tb
            j, z, f, kk = ln - ww, min(mx - ww, root), 1 << (ln - ww), ln
            if f > left[ln]:
                f -= left[ln]
                while True:
                    j += 1
                    if j >= z:
                        break
                    f <<= 1
                    kk += 1
                    if f <= left[kk]:
                        break
                    f -= left[kk]
            j = min(j, z)
            n = (nxt[0] + (1 << j) - 1) & ~((1 << j) - 1)
            nxt[0] = n + (1 << j)
            ent[off + p] = 0xC000 | (j - 1) << 11 | n
            fill(n, j, ww, sub)
            i += len(sub)
    fill(0, root, 0, codes)
    return root, ent


def jpg68_decode(qt):
    """The jpg68 model's decode, programmed as open_kdrv_jpg does, against PIL."""
    try:
        from PIL import Image
        import io
    except ImportError:
        print('  SKIP: jpg68 decode (no Python PIL)')
        return
    J, SRC, OUT = 0xFAC00000, 0x01200000, 0x01300000
    im = Image.new('YCbCr', (32, 16))
    im.putdata([((x * 7) & 0xFF, 128 + (y & 7) * 4, 128 - x) for y in range(16)
                for x in range(32)])
    b = io.BytesIO()
    im.save(b, 'JPEG', quality=80, subsampling=2)
    jpg = b.getvalue()
    # the header: DQT (zig-zag), DHT, where the scan starts
    q, dht, pos, hdr_len = {}, {}, 2, 0
    while pos < len(jpg):
        m, ln = jpg[pos + 1], int.from_bytes(jpg[pos + 2:pos + 4], 'big')
        seg = jpg[pos + 4:pos + 2 + ln]
        if m == 0xDB:
            o = 0
            while o < len(seg):
                q[seg[o] & 3] = seg[o + 1:o + 65]
                o += 65
        elif m == 0xC4:
            o = 0
            while o < len(seg):
                n = sum(seg[o + 1:o + 17])
                dht[seg[o]] = (list(seg[o + 1:o + 17]),
                               list(seg[o + 17:o + 17 + n]))
                o += 17 + n
        elif m == 0xDA:
            hdr_len = pos + 2 + ln
            break
        pos += 2 + ln
    qt.write(SRC, jpg + bytes(8))
    zz = [0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26,
          33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28, 35, 42, 49, 56,
          57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59, 52, 45, 38,
          31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63]
    qt.writel(J + 0x2001C, 0x202)                   # decode
    qt.writel(J + 0x20078, SRC)
    for _ in range(hdr_len):
        qt.writel(J + 0x20050, 8)                   # skip the header
    lut = 0
    for t in range(2):
        for cls, base, size, rb, sh in ((0x10, 0x18000, 1024, 8, 4),
                                        (0x00, 0x19000, 128, 6, 0)):
            root, ent = jpg68_tables(*dht[cls | t], rb, size)
            for i in range(size // 2):
                qt.writel(J + base + (0x800 if cls else 0x100) * t + 4 * i,
                          ent[2 * i] << 16 | ent[2 * i + 1])
            lut |= (root - 1) << (8 * t + sh)
        for i in range(64):
            n = zz[i]
            qt.writel(J + 0x17C00 + 0x100 * t + 4 * ((n % 8) * 8 + n // 8),
                      q[t][i])
    qt.writel(J + 0x20068, lut)
    qt.writel(J + 0x20008, 6)
    qt.writel(J + 0x2002C, 0xDD000900)
    qt.writel(J + 0x200A8, 0)
    qt.writel(J + 0x10500, OUT | 2)
    qt.writel(J + 0x10510, (OUT + 32 * 16) | 2)
    qt.writel(J + 0x20094, 0x3F << 9)
    qt.writel(J + 0x200A4, 1)                       # 2 x 1 MCUs
    qt.writel(J + 0x200A0, 2)
    qt.step(1000 * 1000)
    check('jpg68 decode: frame done, SPI 26',
          (qt.readl(J + 0x20098) >> 25, na51068_pending(qt, 26)), (1, True))
    y = qt.read(OUT, 32 * 16)
    uv = qt.read(OUT + 32 * 16, 32 * 8)
    ry, rcb, _ = Image.open(io.BytesIO(jpg)).convert('YCbCr').split()
    worst = max(abs(y[r * 32 + x] - ry.getpixel((x, r)))
                for r in range(16) for x in range(32))
    # Cb first: the decoder's output is NV12 on NA51068 (the vendor's
    # yuv_fmt 8, as its software decoder's; the VPE swaps it for display)
    worst_c = max(abs(uv[r * 32 + 2 * x] - rcb.getpixel((2 * x, 2 * r)))
                  for r in range(8) for x in range(16))
    mean = sum(abs(y[r * 32 + x] - ry.getpixel((x, r)))
               for r in range(16) for x in range(32)) / 512
    # PIL's IDCT and fancy upsampling round differently from the model's
    check('jpg68 decode: Y as PIL decodes it (mean < 1, worst <= 6)',
          (mean < 1, worst <= 6), (True, True))
    check('jpg68 decode: Cb (NV12, Cb first) within 12 of PIL\'s upsampled',
          worst_c <= 12, True)
    qt.writel(J + 0x20098, 0xFFFFFFFF)
    # a broken table: a VLD error (bit 29), nothing decoded
    qt.writel(J + 0x18000, 0x80008000)              # pointers, not valid
    qt.writel(J + 0x200A0, 2)
    qt.step(1000 * 1000)
    check('jpg68 decode: a broken table is a VLD error',
          qt.readl(J + 0x20098) >> 25, 0x10)
    qt.writel(J + 0x20098, 0xFFFFFFFF)
    qt.writel(J + 0x2001C, 0x01000202)              # back to encode


def jpg68_colour(qt, enc68):
    """
    jpg68 codes NA51068's 4:2:0 pictures, chroma pairs Cr first (NV21,
    crcb()), as JFIF's Cb / Cr: a flat Cb 0x40 / Cr 0xC0 picture decodes
    (PIL) to those, not swapped.
    """
    try:
        from PIL import Image
        import io
    except ImportError:
        print('  SKIP: jpg68 colour (no Python PIL)')
        return
    J, SRC, BS = 0xFAC00000, 0x01000000, 0x01100000
    qt.write(SRC + 0x4000, bytes([0x80]) * 512 + crcb(b'\x40\xc0' * 128))
    # a whole JFIF header through the VLC: Q 1 (as loaded), 32x16 4:2:0,
    # the Annex K tables
    hdr = (b'\xff\xd8\xff\xdb\x00\x84' + (b'\x00' + b'\x01' * 64) +
           (b'\x01' + b'\x01' * 64) +
           bytes.fromhex('ffc0001108001000200301220002110103110100') +
           jpeg_std_dht() + bytes.fromhex('ffda000c03010002110311003f00'))
    ldma = (qt.readl(J + 0x10500), qt.readl(J + 0x10510))
    qt.writel(J + 0x20078, BS | 1)
    qt.writel(J + 0x20430, 0x1000)
    for b in hdr:
        qt.writel(J + 0x2004C, b)
        qt.writel(J + 0x20050, 8)
    qt.writel(J + 0x10500, SRC + 0x4000)
    qt.writel(J + 0x10510, SRC + 0x4000 + 512)
    qt.writel(J + 0x20434, 32)
    qt.writel(J + 0x200A4, 1 | 0x18000000)          # 2 x 1 MCUs, raster
    qt.writel(J + 0x200AC, 0)
    qt.writel(J + 0x200A0, 2)
    qt.step(1000 * 1000)
    jpg = qt.read(BS, len(hdr) + qt.readl(J + 0x200AC))
    qt.writel(J + 0x20098, 0xFFFFFFFF)
    qt.writel(J + 0x10500, ldma[0])     # the source the next cases code
    qt.writel(J + 0x10510, ldma[1])
    try:
        _, cb, cr = Image.open(io.BytesIO(jpg)).convert('YCbCr').split()
        got = (cb.getpixel((8, 8)), cr.getpixel((8, 8)))
    except Exception as e:      # noqa: BLE001 - a stream PIL refuses
        got = str(e)
    check('jpg68: an NV21 picture (Cb 0x40, Cr 0xC0) decodes to its Cb / '
          'Cr, within 2', isinstance(got, tuple) and
          abs(got[0] - 0x40) <= 2 and abs(got[1] - 0xC0) <= 2, True)


def na51068_codecs(qt):
    """NA51068's encoders as open_h26xenc / open_kdrv_jpg program them."""
    J = 0xFAC00000                      # jpg@fac00000, FTMCP100
    V = 0xFC603000                      # h26xenc@fc600000's codec
    SRC, BS = 0x01000000, 0x01100000
    # JPEG: a 32x16 ramp, Q all ones (column by column), the header put
    # through the VLC, then the sequencer
    pic = bytes((x * 8) & 0xFF for y in range(16) for x in range(32))
    qt.write(SRC, pic)
    qt.write(SRC + 0x1000, bytes([128]) * 256)
    for t in range(2):
        for i in range(64):
            qt.writel(J + 0x17C00 + 0x100 * t + 4 * i, (65537 << 8) & 0x1FFFF00 | 1)
    qt.writel(J + 0x2001C, 0x01000202)  # encode
    qt.writel(J + 0x20078, BS | 1)
    qt.writel(J + 0x20430, 0x1000)
    hdr = b'\xff\xd8\xff\xfe\x00\x04hi'
    for b in hdr:
        qt.writel(J + 0x2004C, b)
        qt.writel(J + 0x20050, 8)
    qt.writel(J + 0x10500, SRC)
    qt.writel(J + 0x10510, SRC + 0x1000)
    qt.writel(J + 0x20434, 32)
    qt.writel(J + 0x200A4, 1 | (0 << 13) | 0x38000000)  # 2 x 1 MCUs
    qt.writel(J + 0x200AC, 0)
    qt.writel(J + 0x20094, 1 << 9)      # frame done
    qt.writel(J + 0x200A0, 2)
    qt.step(1000 * 1000)
    n = qt.readl(J + 0x200AC)
    out = qt.read(BS, len(hdr) + n)
    check('jpg68: frame done (INTSTS bit 25), SPI 26 pending',
          (qt.readl(J + 0x20098) >> 25 & 1, na51068_pending(qt, 26)), (1, True))
    check('jpg68: the header put through the VLC leads the stream',
          out[:len(hdr)], hdr)
    check('jpg68: the scan ends in EOI', out[-2:].hex(), 'ffd9')
    qt.writel(J + 0x20098, 1 << 25)
    check('jpg68: INTSTS write-1-clears, SPI 26 drops',
          (qt.readl(J + 0x20098), na51068_pending(qt, 26)), (0, False))
    # MB scan (0x200A4 bit 29, which the vendor always sets): the source
    # in YUV420 MB tiles codes as the same picture in NV12 does without it
    def enc68(y, c, fi1):
        qt.writel(J + 0x20078, BS | 1)
        qt.writel(J + 0x20430, 0x1000)
        for b in hdr:
            qt.writel(J + 0x2004C, b)
            qt.writel(J + 0x20050, 8)
        qt.writel(J + 0x10500, y)
        qt.writel(J + 0x10510, c)
        qt.writel(J + 0x200A4, fi1)
        qt.writel(J + 0x200AC, 0)
        qt.writel(J + 0x200A0, 2)
        qt.step(1000 * 1000)
        scan = qt.read(BS, len(hdr) + qt.readl(J + 0x200AC))
        qt.writel(J + 0x20098, 0xFFFFFFFF)
        return scan
    nv12 = bytes((x * 5 + y * 9 + (x * y) % 7) & 0xFF
                 for y in range(16) for x in range(32)) + \
        bytes((64 + x * 3 + y * 11) & 0xFF for y in range(8) for x in range(32))
    qt.write(SRC + 0x2000, nv12)
    qt.write(SRC + 0x3000, mb_tile(nv12, 32, 16))
    plain = enc68(SRC + 0x2000, SRC + 0x2000 + 512, 1 | 0x18000000)
    tiled = enc68(SRC + 0x3000, SRC + 0x3000 + 512, 1 | 0x38000000)
    check('jpg68: an MB-scan source (YUV420 MB tiles) codes as its '
          'raster picture', (len(tiled) > len(hdr) + 2, tiled == plain),
          (True, True))
    jpg68_colour(qt, enc68)
    # rotated 90 clockwise: one MCU column, two rows
    qt.writel(J + 0x20078, BS | 1)
    qt.writel(J + 0x200A4, 0 | (1 << 13) | 0x38000000 | (2 << 30))
    qt.writel(J + 0x200A0, 2)
    qt.step(1000 * 1000)
    check('jpg68: a rotated frame completes',
          (qt.readl(J + 0x20098) >> 25 & 1, qt.read(BS + qt.readl(J + 0x200AC) - 2, 2).hex()),
          (1, 'ffd9'))
    qt.writel(J + 0x20098, 1 << 25)
    # rotation 1, which the driver never sets, on a frame taller than wide
    # (16 x 32): coded unrotated, the source read as 16 wide (was: sized
    # transposed but indexed straight, past the host's source copy)
    qt.writel(J + 0x20078, BS | 1)
    qt.writel(J + 0x200A4, 0 | (1 << 13) | 0x38000000 | (1 << 30))
    qt.writel(J + 0x200A0, 2)
    qt.step(1000 * 1000)
    check('jpg68: rotation 1 on a 16 x 32 frame codes it unrotated',
          (qt.readl(J + 0x20098) >> 25 & 1, qt.read(BS + qt.readl(J + 0x200AC) - 2, 2).hex()),
          (1, 'ffd9'))
    qt.writel(J + 0x20098, 1 << 25)
    # a buffer too small: "sys buffer full" (bit 27), no frame done
    qt.writel(J + 0x20094, (1 << 9) | (1 << 11))
    qt.writel(J + 0x20078, BS | 1)
    qt.writel(J + 0x20430, 16)
    qt.writel(J + 0x200A4, 1 | 0x38000000)
    qt.writel(J + 0x200A0, 2)
    qt.step(1000 * 1000)
    check('jpg68: a 16-byte buffer overflows (bit 27), SPI 26',
          (qt.readl(J + 0x20098) >> 25, na51068_pending(qt, 26)), (4, True))
    qt.writel(J + 0x20098, 0xFFFFFFFF)
    qt.writel(J + 0x2040C, 1 << 27)
    check('jpg68: the DMA reset bit clears itself', qt.readl(J + 0x2040C), 0)
    check('jpg68: the VLD reports ready (decode init polls it)',
          qt.readl(J + 0x20074) & 0x801, 0x801)
    jpg68_decode(qt)
    # H.26x: the codec 0x3000 into the window -- a software reset raises INT
    # bit 28 and SPI 7
    qt.writel(V + 0x020, 1 << 28)
    qt.writel(V + 0x000, 1 << 4)
    qt.step(10 * 1000)
    check('h26xenc: software reset done (INT bit 28), SPI 7 pending',
          (qt.readl(V + 0x004) >> 28 & 1, na51068_pending(qt, 7)), (1, True))
    qt.writel(V + 0x004, 1 << 28)
    check('h26xenc: INT write-1-clears, SPI 7 drops',
          (qt.readl(V + 0x004), na51068_pending(qt, 7)), (0, False))


def qmp(sock_path, cmd, **args):
    """One QMP command on the monitor socket; returns its 'return'."""
    sk = socket.socket(socket.AF_UNIX)
    sk.connect(sock_path)
    f = sk.makefile('rw', buffering=1)
    f.readline()                                    # greeting
    for c, a in (('qmp_capabilities', {}), (cmd, args)):
        f.write(json.dumps({'execute': c, 'arguments': a}) + '\n')
        f.flush()
        while True:
            r = json.loads(f.readline())
            if 'return' in r or 'error' in r:
                break
    sk.close()
    return r.get('return', r.get('error'))


def hash_chunked_sha1(qt, base, src, msg, reversed_iv):
    """SHA-1 of msg in two DMA chunks, the state carried through IV as the
    driver does: NA51089 writes the digest words as read, NA51055 /
    NA51068 byte-reversed."""
    def run(data, cfg, padlen):
        qt.write(src, data)
        qt.writel(base + 0x04, padlen)
        qt.writel(base + 0x94, src)
        qt.writel(base + 0x9C, len(data))
        qt.writel(base + 0x0C, 1)
        qt.writel(base + 0x00, 0x2 | 1 << 12 | cfg)
        return [qt.readl(base + 0x70 + 4 * i) for i in range(5)]
    mid = run(msg[:64], 0, 0)
    for i, w in enumerate(mid):
        if reversed_iv:
            w = struct.unpack('>I', struct.pack('<I', w))[0]
        qt.writel(base + 0x50 + 4 * i, w)
    out = run(msg[64:], 1 << 8 | 1 << 13, len(msg))
    return b''.join(struct.pack('<I', w) for w in out)


NA51068_GPIO0 = 0xFE400000
NA51068_I2C0 = 0xFE300000
NA51068_DMAC = 0xFCA00000


def ftiic_byte(qt, data=None, start=False, stop=False, nak=False,
               base=NA51068_I2C0):
    """One FTIIC010 TB_EN: returns SR, then clears it."""
    if data is not None:
        qt.writel(base + 0x0C, data)
    cr = 0x2 | 0x4 | 0x80 | (1 << 9) | (1 << 10)
    cr |= (0x10 if start else 0) | (0x20 if stop else 0) | \
        (0x40 if nak else 0)
    qt.writel(base, cr)
    sr = qt.readl(base + 0x04)
    qt.writel(base + 0x04, sr)
    return sr


def eeprom_rw(qt, base, offset, value=None):
    """A 24C02 at 0x50: write value at offset (if given), read it back;
    the read byte, or None when nobody answers the address (BERR)."""
    if value is not None:
        if ftiic_byte(qt, 0xA0, start=True, base=base) & 0x40:
            return None
        ftiic_byte(qt, offset, base=base)
        ftiic_byte(qt, value, stop=True, base=base)
    if ftiic_byte(qt, 0xA0, start=True, base=base) & 0x40:
        return None
    ftiic_byte(qt, offset, base=base)
    ftiic_byte(qt, 0xA1, start=True, base=base)
    ftiic_byte(qt, nak=True, stop=True, base=base)
    return qt.readl(base + 0x0C)


def test_nt98323_eeprom_buses(qemu):
    # The SDK's tests use a 24C02 at I2C 0 / 0x50 (the default); Xiongmai's
    # at24c.ko looks at I2C 2, where the boards fit nothing (their HWID is
    # in the SPI NOR): eeprom-buses bit 2 adds an AT24C08 there.
    print('nt98323: the 24C02 on I2C 0, none on I2C 2 (eeprom-buses)')
    i2c2 = NA51068_I2C0 + 2 * 0x20000
    qt = QTest(qemu, 'nt98323', [])
    try:
        check('EEPROM: bus 0 keeps a byte',
              eeprom_rw(qt, NA51068_I2C0, 0x20, 0x11), 0x11)
        check('EEPROM: bus 2 has none by default (BERR)',
              eeprom_rw(qt, i2c2, 0x20) is None, True)
    finally:
        qt.close()
    qt = QTest(qemu, 'nt98323,eeprom-buses=0x5', [])
    try:
        check('EEPROM: eeprom-buses=0x5, bus 2 keeps a byte',
              eeprom_rw(qt, i2c2, 0x20, 0x22), 0x22)
        check('EEPROM: two chips, bus 0 its own',
              eeprom_rw(qt, NA51068_I2C0, 0x20, 0x33), 0x33)
        check('EEPROM: bus 2 unchanged', eeprom_rw(qt, i2c2, 0x20), 0x22)
    finally:
        qt.close()


NA51068_LCD = 0xFDA00000
NA51068_HDMI = 0xFD900000


def screendump_ppm(mon, ppm, size):
    """The HMP monitor's screendump; the header and the pixels"""
    c = socket.socket(socket.AF_UNIX)
    c.connect(mon)
    c.sendall(('screendump %s\n' % ppm).encode())
    for i in range(50):
        if os.path.exists(ppm) and os.path.getsize(ppm) >= size:
            break
        time.sleep(0.1)
    c.close()
    hdr = open(ppm, 'rb').read().split(b'\n', 3)
    return hdr[1], hdr[3]


def sce_line(w):
    """nvt-sce.h: the bytes the SCE stand-in keeps of a w-pixel line"""
    return ((w + 31) & ~31) * 3 // 4


def sce_pitch(w):
    """nvt-sce.h: HDAL's SCE line offset for w pixels"""
    return (sce_line(w) + 15) & ~15


def sce_pack(plain, chroma=False):
    """nvt-sce.h's nvt_sce_pack: a plain line into its stand-in"""
    w, n = len(plain), sce_line(len(plain))
    if chroma:
        out = bytearray(n)
        for i in range(0, n - 1, 2):
            s = min(-(-(i // 2) * (w // 2) // (n // 2)), w // 2 - 1) * 2
            out[i], out[i + 1] = plain[s], plain[s + 1]
        return bytes(out)
    return bytes(plain[min(-(-i * w // n), w - 1)] for i in range(n))


def sce_unpack(sce, w, chroma=False):
    """nvt-sce.h's nvt_sce_unpack: the plain line a stand-in stands for"""
    n = sce_line(w)
    if chroma:
        out = bytearray(w)
        for x in range(0, w - 1, 2):
            s = (x // 2) * (n // 2) // (w // 2) * 2
            out[x], out[x + 1] = sce[s], sce[s + 1]
        return bytes(out)
    return bytes(sce[x * n // w] for x in range(w))


def sce_picture(nv12, w, h, pad=0):
    """an NV12 picture (w x h, CbCr after Y) in the SCE stand-in: lines at
    sce_pitch(w), the CbCr lines sce_pitch(w) * h on; pad: the bytes of a
    line offset past its stand-in"""
    p = sce_pitch(w)
    out = bytearray(bytes([pad]) * (p * h * 3 // 2))
    for r in range(h):
        out[r * p:r * p + sce_line(w)] = sce_pack(nv12[r * w:(r + 1) * w])
    for r in range(h // 2):
        c = nv12[w * h + r * w:w * h + (r + 1) * w]
        out[p * h + r * p:p * h + r * p + sce_line(w)] = sce_pack(c, True)
    return bytes(out)


def sce_round_trip(nv12, w, h):
    """the plain NV12 picture its SCE stand-in reads back as"""
    out = bytearray(nv12)
    for r in range(h):
        out[r * w:(r + 1) * w] = sce_unpack(sce_pack(nv12[r * w:(r + 1) * w]), w)
    for r in range(h // 2):
        a = w * h + r * w
        out[a:a + w] = sce_unpack(sce_pack(nv12[a:a + w], True), w, True)
    return bytes(out)


def test_nt98323_vpe321(qemu):
    """NA51068's VPE321 (nvt-engine work=vpe321) as open_vpe321_drv and
    the stock vpe321_drv program it: a list of register writes ending in
    the end command, fired by GLOCTL bit 31; a 4:2:2 source scaled 2:1
    into a window of an NV12 frame, the rest of the window the background
    palette entry, a hole left alone, list end in 0x400 bit 2 and SPI 4."""
    print('nt98323: VPE321 scaling')
    vpe, ll, src, dst = 0xFE2A0000, 0x01100000, 0x01200000, 0x01400000
    sw, sh, fw, fh = 32, 8, 32, 8

    def w(off, v):
        return struct.pack('<II', v, 0x8F000000 | off)

    qt = QTest(qemu, 'nt98323')
    try:
        pic = bytearray(sw * sh * 2)            # Cb Y0 Cr Y1
        for y in range(sh):
            for x in range(sw):
                pic[(y * sw + x) * 2 + 1] = x * 4 + y
                pic[(y * sw + (x & ~1)) * 2 + (2 if x & 1 else 0)] = \
                    0x80 if x & 1 else 0x40 + y
        qt.write(src, bytes(pic))
        qt.write(dst, b'\x11' * (fw * fh * 3 // 2))
        regs = [(0x004, 1), (0x008, 0), (0x010, sh << 16 | sw),
                (0x01C, sh), (0x020, 0), (0x800, sw),
                (0x264, 0x00305070),                    # palette 1
                (0x500, 1 | 1 << 11 | 1 << 12 | 1 << 16),   # NV12, bg 1
                (0x508, 4), (0x50C, fh << 16 | fw),
                (0x510, 4 << 16 | 2),                   # window rows 2..5
                (0x514, 4 << 16 | 0),                   # result: all rows
                (0x518, 0), (0x51C, 0),
                (0x600, 16), (0x604, 24 << 16 | 4),     # window x 4..27
                (0x608, 16 << 16 | 4),                  # result x 4..19
                (0x60C, 4 << 16 | 2),                   # hole x 6..9
                (0x518, 2 << 16 | 0),                   # hole rows 0..1
                (0x610, 0), (0x614, 16 << 16),
                (0x304, src), (0x340, dst)]
        qt.write(ll, b''.join(w(o, v) for o, v in regs) +
                 struct.pack('<II', 1, 0))
        qt.writel(vpe + 0x400, 5)
        qt.writel(vpe + 0x404, 4)
        qt.writel(vpe + 0x300, ll)
        qt.writel(vpe + 0x000, 0x80000000)
        qt.step(5 * 1000 * 1000)
        check('VPE321: the list ends (0x400 bit 2) and raises SPI 4',
              (qt.readl(vpe + 0x400) & 4, na51068_pending(qt, 4)), (4, True))
        out = qt.read(dst, fw * fh * 3 // 2)
        row = [out[4 * fw + x] for x in range(fw)]
        check('VPE321: window row 2 of the result, scaled 2:1 from source row 4',
              row[10:20], [x for x in [(2 * (x - 8)) * 4 + 4 for x in range(10, 20)]])
        check('VPE321: background around the result, hole and outside alone',
              (row[4], row[27], row[28], out[3 * fw + 7], out[2 * fw + 7],
               out[0]), (0x70, 0x70, 0x11, 0x11, 0x11, 0x11))
        uv = out[fw * fh + 2 * fw:fw * fh + 3 * fw]
        check('VPE321: 4:2:0 chroma of the result and the background, Cr '
              'first (NV21)', (uv[10], uv[11], uv[4], uv[5]),
              (0x80, 0x40 + 4, 0x30, 0x50))
        # an SCE copy (0x504 bit 0): the result in the nvt-sce.h stand-in
        # (lines at HDAL's SCE line offset, each kept in 3/4 of its width,
        # the CbCr lines after them), within 3/4 of the plain frame
        qt.write(dst, b'\x11' * (fw * fh * 3 // 2))
        sce = list(regs)
        sce.insert(-2, (0x504, 1))                      # copy 0 SCE
        qt.write(ll, b''.join(w(o, v) for o, v in sce) +
                 struct.pack('<II', 1, 0))
        qt.writel(vpe + 0x400, 5)
        qt.writel(vpe + 0x300, ll)
        qt.writel(vpe + 0x000, 0x80000000)
        qt.step(5 * 1000 * 1000)
        check('VPE321: an SCE copy is the result in the SCE stand-in',
              qt.read(dst, sce_pitch(fw) * fh * 3 // 2),
              sce_picture(out, fw, fh, 0x11))
        # an SCE source (0x008 bit 8, NV12): the stand-in read back --
        # the result is the plain run's of the picture it stands for
        nv = bytearray(sw * sh * 3 // 2)
        for y in range(sh):
            for x in range(sw):
                nv[y * sw + x] = x * 4 + y
        for y in range(sh // 2):
            for x in range(0, sw, 2):
                nv[sw * sh + y * sw + x] = 0x40 + y
                nv[sw * sh + y * sw + x + 1] = 0x80 + x
        res = []
        for pic_bytes, g8 in ((sce_round_trip(bytes(nv), sw, sh), 4 << 10),
                              (sce_picture(bytes(nv), sw, sh),
                               4 << 10 | 1 << 8)):
            qt.write(src, pic_bytes)
            qt.write(dst, b'\x11' * (fw * fh * 3 // 2))
            lst = [(o, g8 if o == 0x008 else v) for o, v in regs]
            lst.insert(-2, (0x504, 0))                  # a plain copy
            qt.write(ll, b''.join(w(o, v) for o, v in lst) +
                     struct.pack('<II', 1, 0))
            qt.writel(vpe + 0x400, 5)
            qt.writel(vpe + 0x300, ll)
            qt.writel(vpe + 0x000, 0x80000000)
            qt.step(5 * 1000 * 1000)
            res.append(qt.read(dst, fw * fh * 3 // 2))
        check('VPE321: an SCE source is its stand-in read back',
              res[1], res[0])
        check('VPE321: ... and the result is the picture (not the fill)',
              res[0][4 * fw + 10] != 0x11, True)
        qt.write(src, bytes(pic))
        # a copy in 16x16 tiles (YUV420 MB, NA51068's JPEG source), in a
        # 32x16 frame: the same picture as plain NV12, tiled
        fh2 = 16
        plain = [(o, (fh2 << 16 | fw) if o == 0x50C else v) for o, v in regs]
        outs = []
        for tiles in (False, True):
            qt.write(dst, b'\x11' * (fw * fh2 * 3 // 2))
            lst = list(plain)
            if tiles:
                lst.insert(-2, (0x504, 1 << 8))         # copy 0: 16x16 tiles
            qt.write(ll, b''.join(w(o, v) for o, v in lst) +
                     struct.pack('<II', 1, 0))
            qt.writel(vpe + 0x400, 5)
            qt.writel(vpe + 0x300, ll)
            qt.writel(vpe + 0x000, 0x80000000)
            qt.step(5 * 1000 * 1000)
            outs.append(qt.read(dst, fw * fh2 * 3 // 2))
        check('VPE321: a YUV420 MB copy is the NV12 picture in 16x16 tiles',
              mb_untile(outs[1], fw, fh2), outs[0])
    finally:
        qt.close()


def mb_untile(mb, w, h):
    """NV12 from YUV420 MB: luma in 16x16 tiles of 256 bytes, CbCr in
    16x8 tiles of 128, raster order, the CbCr after w * h"""
    out = bytearray(w * h * 3 // 2)
    for ty in range(h // 16):
        for tx in range(w // 16):
            for r in range(16):
                o = (ty * 16 + r) * w + tx * 16
                out[o:o + 16] = mb[ty * w * 16 + tx * 256 + r * 16:][:16]
            for r in range(8):
                o = w * h + (ty * 8 + r) * w + tx * 16
                out[o:o + 16] = mb[w * h + ty * w * 8 + tx * 128 + r * 16:][:16]
    return bytes(out)


def mb_tile(nv12, w, h):
    """YUV420 MB from NV12 (mb_untile's inverse)"""
    out = bytearray(len(nv12))
    for ty in range(h // 16):
        for tx in range(w // 16):
            for r in range(16):
                o = ty * w * 16 + tx * 256 + r * 16
                out[o:o + 16] = nv12[(ty * 16 + r) * w + tx * 16:][:16]
            for r in range(8):
                o = w * h + ty * w * 8 + tx * 128 + r * 16
                out[o:o + 16] = nv12[w * h + (ty * 8 + r) * w + tx * 16:][:16]
    return bytes(out)


def px422(pic, w, x, y):
    """(Y, Cb, Cr) of pixel (x, y) of a packed 4:2:2 (Cb Y0 Cr Y1) picture"""
    p = (y * w + (x & ~1)) * 2
    return pic[(y * w + x) * 2 + 1], pic[p], pic[p + 2]


def from422(px, w, h):
    """A packed 4:2:2 picture from px(x, y): Cb from the pair's even pixel,
    Cr from its odd one (VPE321 samples the chroma per output pixel)"""
    out = bytearray(w * h * 2)
    for y in range(h):
        for x in range(w):
            p = px(x, y)
            out[(y * w + x) * 2 + 1] = p[0]
            out[(y * w + (x & ~1)) * 2 + (2 if x & 1 else 0)] = \
                p[2] if x & 1 else p[1]
    return bytes(out)


def test_nt98323_vpe321_more(qemu):
    """NA51068's VPE321: macroblock-scan and 16x2-tiled sources (0x008
    [12:10] 1 / 5 / 6), a YUV422 MB copy, bitmap masks (0x004 [6], a
    window's [3:2], the 2-bit map at 0x338) and motion detection (0x004
    [5]: the event and level maps, the statistics, tamper and scene
    change in 0x400 [8] / [9])"""
    print('nt98323: VPE321 tiled sources, MB copies, bitmap masks, MD')
    vpe, ll, src, dst = 0xFE2A0000, 0x01100000, 0x01200000, 0x01400000
    evt, evt1, sta, lvm, bmp = 0x01600000, 0x01610000, 0x01620000, \
        0x01630000, 0x01640000
    qt = QTest(qemu, 'nt98323')

    def run(regs):
        qt.write(ll, b''.join(struct.pack('<II', v, 0x8F000000 | o)
                              for o, v in regs) + struct.pack('<II', 1, 0))
        qt.writel(vpe + 0x400, 5)
        qt.writel(vpe + 0x404, 4)
        qt.writel(vpe + 0x300, ll)
        qt.writel(vpe + 0x000, 0x80000000)
        qt.step(5 * 1000 * 1000)

    def job(sw, sh, fmt, en=1, g8=0, extra=(), nv12=True, tiles=0):
        """the whole sw x sh source (format fmt) 1:1 into a frame"""
        n = sw * sh * 3 // 2 if nv12 else sw * sh * 2
        qt.write(dst, b'\xEE' * n)
        run([(0x004, en), (0x008, fmt << 10 | g8), (0x010, sh << 16 | sw),
             (0x01C, sh), (0x020, 0), (0x800, sw), (0x80C, 0),
             (0x260, 0x804010), (0x264, 0x30F0A0), (0x268, 0x2050E0),
             (0x26C, 0x90A0B0),
             (0x500, 1 | (nv12 << 11) | 1 << 12), (0x504, tiles << 8),
             (0x508, sh), (0x50C, sh << 16 | sw), (0x510, sh << 16),
             (0x514, sh << 16), (0x518, 0), (0x51C, 0), (0x600, sw),
             (0x604, sw << 16), (0x608, sw << 16), (0x60C, 0), (0x610, 0),
             (0x614, sw << 16), (0x580, 0), (0xC00, 0), (0xC80, 0),
             (0xA00, 0), (0x3C0, 0), (0x3C4, 0), (0x304, src),
             (0x340, dst)] + list(extra))
        return qt.read(dst, n)

    try:
        sw, sh = 32, 16
        rnd = random.Random(41)
        nv = bytes(rnd.randrange(256) for _ in range(sw * sh * 3 // 2))
        p422 = bytes(rnd.randrange(256) for _ in range(sw * sh * 2))
        qt.write(src, nv)
        plain = job(sw, sh, 4)
        qt.write(src, mb_tile(nv, sw, sh))
        check('VPE321: a YUV420 MB source (format 5) is read in 16x16 '
              'tiles: the plain picture', job(sw, sh, 5), plain)
        qt.write(src, t16x2_tile(nv, sw, sh))
        check('VPE321: an H.265 source (format 6, the decoder\'s 16x2 '
              'tiles) likewise', job(sw, sh, 6), plain)
        qt.write(src, p422)
        plain = job(sw, sh, 0, nv12=False)
        qt.write(src, mb422_tile(p422, sw, sh))
        check('VPE321: a YUV422 MB source (format 1): packed pairs in '
              '16x16-pixel tiles', job(sw, sh, 1, nv12=False), plain)
        qt.write(src, p422)
        got = job(sw, sh, 0, nv12=False, tiles=1)
        check('VPE321: a copy in tiles without [11] (YUV422 MB) is the '
              'packed copy in 16x16-pixel tiles',
              mb422_untile(got, sw, sh), plain)

        # ---- bitmap masks: 2 bits an entry, 16 to a word, step 0 (an
        # entry 2x2 pixels); entry (2, 1) = 1, (5, 2) = 2
        sw, sh = 16, 8
        qt.write(src, p422[:sw * sh * 2])
        pic = p422[:sw * sh * 2]
        words = [0] * 4
        words[1] |= 1 << 4
        words[2] |= 2 << 10
        qt.write(bmp, struct.pack('<4I', *words))
        pal = {1: (0xA0, 0xF0, 0x30), 2: (0xE0, 0x50, 0x20),
               3: (0xB0, 0xA0, 0x90)}

        def ent(x, y):
            return {(2, 1): 1, (5, 2): 2}.get((x // 2, y // 2), 0)

        def want(f):
            return from422(lambda x, y: f(x, y, px422(pic, sw, x, y)), sw, sh)
        bm = [(0x338, bmp), (0xA04, 4 << 16 | 16)]
        got = job(sw, sh, 0, en=1 | 1 << 6, nv12=False, extra=bm)
        check('VPE321 bitmap: the default bitmap (0x004 [6], did 0) paints '
              'each hit entry\'s pixels in its palette entry',
              got, want(lambda x, y, p: pal[ent(x, y)] if ent(x, y) else p))
        whole = [(0, 0), (0, 8), (16, 8), (16, 0)]
        got = job(sw, sh, 0, en=1 | 1 << 8, nv12=False, extra=bm +
                  mask_regs(0, whole, 1 << 2 | 3 << 4))
        check('VPE321 bitmap: a window with HIT_PAL ([3:2] 1) masks only '
              'the hit pixels, in its own entry (3)',
              got, want(lambda x, y, p: pal[3] if ent(x, y) else p))
        got = job(sw, sh, 0, en=1 | 1 << 8, nv12=False, extra=bm +
                  mask_regs(0, whole, 2 << 2 | 3 << 4))
        check('VPE321 bitmap: HIT_MAP ([3:2] 2): the hit pixels in the '
              'entry the map gives', got,
              want(lambda x, y, p: pal[ent(x, y)] if ent(x, y) else p))

        # ---- motion detection: 64x48 NV12 in 16x16 windows, 4 x 3
        sw, sh = 64, 48

        def frame(f):
            return bytes(f(x, y) for y in range(sh) for x in range(sw)) + \
                bytes([0x80] * (sw * sh // 2))
        tex = frame(lambda x, y: 100 + ((x ^ y) & 7))
        lv = [(0x28C, 0x2000 | (0x8000 - 0x2000) << 16), (0x290, 0),
              (0x294, 150 | 100 << 8 | 100 << 24), (0x298, 50 | 50 << 16)]
        mdr = [(0x280, 0), (0x024, 4 << 16), (0x028, 3 << 16),
               (0x80C, 4 << 16), (0x324, evt), (0x328, evt1), (0x32C, sta),
               (0x330, sta), (0x334, lvm), (0x288, 50 | 60 << 8 | 80 << 16 |
                                             70 << 24)] + lv

        def md(pic, upd=0, clr=False, c4=64 << 24, dup=1, extra=()):
            qt.write(src, pic)
            job(sw, sh, 4, en=1 | 1 << 5 | dup << 16, g8=clr << 23,
                extra=mdr + [(0x284, upd << 1 | c4)] + list(extra))
            m = qt.read(evt, 3 * 32)
            return ([m[32 * r] for r in range(3)],
                    qt.readl(vpe + 0x400) >> 8 & 3)
        qt.write(evt, bytes(4 * 32))
        qt.write(evt1, bytes(4 * 32))
        qt.write(sta, bytes(12 * 32))
        qt.write(lvm, bytes(3 * 32))
        got = md(tex)
        check('VPE321 MD: the first frame learns (no event: both bits 1 for '
              'all 4 windows of a row; row r in slot r + 1, slot 0 row 0)',
              got, ([0xFF, 0xFF, 0xFF], 0))
        check('the statistics: 32 bytes a window, the model\'s tag and the '
              'window\'s mean luma x 16',
              (qt.read(sta, 4), qt.readl(sta + 4) // 16), (b'MDD1', 103))
        check('a still frame: no event', md(tex), ([0xFF, 0xFF, 0xFF], 0))
        moved = frame(lambda x, y: 220 if 32 <= x < 48 and 16 <= y < 32 else
                      100 + ((x ^ y) & 7))
        got = md(moved, dup=2)
        check('VPE321 MD: window (2, 1) changed: its two bits 0 (learning '
              'and difference events), in slot 2; no scene change',
              got, ([0xFF, 0xFF, 0xCF], 0))
        check('md_evt_duplicate 2: the copy at 0x328', qt.read(evt1 + 64, 1),
              b'\xcf')
        check('md_clr (0x008 [23]) learns the frame again: no event',
              md(moved, clr=True), ([0xFF, 0xFF, 0xFF], 0))
        md(tex, clr=True)
        grey = frame(lambda x, y: 150 if 32 <= x < 48 and 16 <= y < 32 else
                     100 + ((x ^ y) & 7))
        lv1 = [(0x2A4, 255 | 0x7FF << 8), (0x2A8, 0xFFF)]
        got = [md(grey, extra=lv1)[0][2]]
        md(tex, clr=True)
        qt.write(lvm + 32, struct.pack('<I', 1 << 4))   # row 1 window 2: 1
        got.append(md(grey, extra=lv1)[0][2])
        check('the level map (0x334, 2 bits a window): a change of 46 is '
              'both events at level 0 (lum_diff_th 150: 37.5, gm_md2_th 50), '
              'none with window (2, 1) at level 1 (255, 4095)', got,
              [0xCF, 0xFF])
        qt.write(lvm, bytes(3 * 32))
        got = md(frame(lambda x, y: 30 + ((x ^ y) & 7)))
        check('every window darker: all events, scene change (0x400 [9]: '
              'more than 64 % of the windows)', got, ([0, 0, 0], 2))
        md(tex, clr=True)
        got = md(frame(lambda x, y: 20), c4=1 << 16 | 100 << 24)
        check('tamper (0x400 [8]), md_tamper_type 1: more than 70 % of the '
              'windows darker than 80', got[1], 1)
        md(frame(lambda x, y: 80 + ((x ^ y) & 1) * 60), clr=True)
        got = md(frame(lambda x, y: 100), c4=100 << 24)
        check('tamper, type 0: more than 60 % lost their texture (from at '
              'least 50 / 4)', got[1], 1)
        # learning: md2_upd_on with alpha 1/4: the mean moves toward 160
        md(tex, clr=True)
        before = qt.readl(sta + 4)
        md(frame(lambda x, y: 160 + ((x ^ y) & 7)), upd=1)
        check('md2_upd_on (0x284 [1]): the background mean (x 16) moves '
              'alpha / 32768 of the way (1/4) to 163.5', qt.readl(sta + 4),
              (before * 0x6000 + 2616 * 0x2000) // 32768)
    finally:
        qt.close()


def test_nt98323_vpe321_pixels(qemu):
    """NA51068's VPE321 pre-scaler work (nvt-engine work=vpe321,
    nvt-vpe-pix.c.inc): the source turned and flipped with the processed
    part in that picture (exact), masks (exact; [24:16] is 256 - alpha,
    as the vendor's kflow_vpe writes it), TMNR toward the reference, the pipe order and its null mode,
    sharpening, edge smoothing, MRNR."""
    print('nt98323: VPE321 rotation, flips, masks, TMNR, pipe, filters')
    vpe, ll, src, dst, ref = 0xFE2A0000, 0x01100000, 0x01200000, \
        0x01400000, 0x01600000

    qt = QTest(qemu, 'nt98323')

    def run(regs):
        qt.write(ll, b''.join(struct.pack('<II', v, 0x8F000000 | o)
                              for o, v in regs) + struct.pack('<II', 1, 0))
        qt.writel(vpe + 0x400, 5)
        qt.writel(vpe + 0x404, 4)
        qt.writel(vpe + 0x300, ll)
        qt.writel(vpe + 0x000, 0x80000000)
        qt.step(5 * 1000 * 1000)

    def job(sw, sh, g8=0, en=1, extra=(), part=None, nv12=False):
        """a sw x sh source; the part (x, y, w, h) of the turned picture
        1:1 into a frame of its size, 4:2:2 (or NV12)"""
        rot = g8 >> 4 & 3
        vw, vh = (sh, sw) if rot >= 2 else (sw, sh)
        px, py, pw, ph = part or (0, 0, vw, vh)
        n = pw * ph * 3 // 2 if nv12 else pw * ph * 2
        qt.write(dst, b'\xEE' * n)
        run([(0x004, en), (0x008, g8), (0x010, sh << 16 | sw),
             (0x01C, ph), (0x020, py), (0x800, px << 16 | pw),
             (0x260, 0x804010), (0x264, 0x30F0A0),
             (0x500, 1 | (nv12 << 11) | 1 << 12), (0x504, 0), (0x508, ph),
             (0x50C, ph << 16 | pw), (0x510, ph << 16), (0x514, ph << 16),
             (0x518, 0), (0x51C, 0), (0x600, pw), (0x604, pw << 16),
             (0x608, pw << 16), (0x60C, 0), (0x610, 0), (0x614, pw << 16),
             (0x580, 0), (0xC00, 0), (0xC80, 0), (0xA00, 0),
             (0x3C0, 0), (0x3C4, 0), (0x304, src), (0x340, dst)] +
            list(extra))
        return qt.read(dst, n)

    try:
        sw, sh = 16, 8
        rnd = random.Random(7)
        pic = bytes(rnd.randrange(256) for _ in range(sw * sh * 2))
        qt.write(src, pic)

        def turned(rot, hf, vf, px=0, py=0):
            return lambda x, y: px422(pic, sw, *vpe_unmap(
                rot, hf, vf, sw, sh, px + x, py + y))
        for rot in (2, 3):
            got = job(sw, sh, g8=rot << 4)
            check('VPE321: rotation %d (0x008 [5:4]) is the host\'s turn '
                  'of the 4:2:2 picture' % rot, got,
                  from422(turned(rot, False, False), sh, sw))
        got = job(sw, sh, g8=2 << 4, part=(2, 4, 4, 8))
        check('VPE321: rotated, the processed part (0x800, 0x020 / 0x01C) '
              'is in the turned picture', got,
              from422(turned(2, False, False, 2, 4), 4, 8))
        for g8, hf, vf in ((1 << 27, False, True), (1 << 28, True, False)):
            got = job(sw, sh, g8=g8, part=(4, 2, 8, 4))
            check('VPE321: %s flip, the processed part in the flipped '
                  'picture (vpe321_drv mirrors its rows and columns)' %
                  ('H' if hf else 'V'), got,
                  from422(turned(0, hf, vf, 4, 2), 8, 4))

        # masks: [24:16] is 256 - alpha; the lines counter-clockwise, as
        # NA51068's vendor kflow_vpe orders them
        rect = [(2, 2), (10, 2), (10, 6), (2, 6)]
        pal1 = (0xA0, 0xF0, 0x30)

        def masked(f):
            return from422(lambda x, y: f(x, y, px422(pic, sw, x, y)), sw, sh)

        def inside(x, y):
            return 2 <= x < 10 and 2 <= y < 6
        got = job(sw, sh, en=1 | 1 << 8,
                  extra=mask_regs(0, rect[::-1], 1 << 4))
        check('VPE321 mask: the rectangle in palette entry 1, alpha 256',
              got, masked(lambda x, y, p: pal1 if inside(x, y) else p))
        got = job(sw, sh, en=1 | 1 << 8,
                  extra=mask_regs(0, rect[::-1], 1 << 4 | (256 - 64) << 16))
        check('VPE321 mask: alpha 64 blends a quarter of the palette in',
              got, masked(lambda x, y, p: tuple(
                  (m * 64 + o * 192 + 128) >> 8 for m, o in zip(pal1, p))
                  if inside(x, y) else p))

        def mosaic(x, y, p):
            if not inside(x, y):
                return p
            bx, by = x // 2 * 2, y // 2 * 2
            blk = [px422(pic, sw, bx + i, by + j)
                   for j in range(2) for i in range(2)]
            return tuple((sum(c) + 2) // 4 for c in zip(*blk))
        got = job(sw, sh, en=1 | 1 << 8,
                  extra=mask_regs(0, rect[::-1], 1) +
                  [(0xA00, 2 << 16 | 2 << 24)])
        check('VPE321 mask: mosaic ([1:0] mask_did), 2x2 blocks, opaque',
              got, masked(mosaic))

        # TMNR toward an NV12 reference (0x308, 0x014, 0x008 [15:13] 4)
        cur = bytes([110] * (sw * sh)) + bytes([0x80] * (sw * sh // 2))
        pre = bytes([100] * (sw * sh)) + bytes([0x80] * (sw * sh // 2))
        qt.write(src, cur)
        qt.write(ref, pre)
        tm = [(0x170, 1), (0x174, 30 << 8 | 20), (0x238, 0), (0x200, 0),
              (0x308, ref), (0x014, sh << 16 | sw), (0x804, 0)]
        res = []
        for s3, pipe in ((8, 0x10000), (48, 0x10000), (48, 0xF0000)):
            got = job(sw, sh, g8=4 << 10 | 4 << 13 | 4, en=1 | 1 << 4,
                      nv12=True, extra=tm + [(0x17C, s3), (0x3C0, pipe)])
            res.append(got[0])
        check('VPE321 TMNR: toward the reference by the strength (8, 48); '
              'not at all out of the pipe (0x3C0 [19:16] 15)', res,
              [110 - 10 * (8 * 256 // 24) // 256,
               110 - 10 * (48 * 256 // 64) // 256, 110])

        # the reference in SCE (0x008 [6] tmnr_refr_dec_en, [7]
        # tmnr_refw_enc_en, FUNC_TMNR_REF_SCE_EN sets both): read and
        # written in the stand-in at nvt_sce_pitch of 0x014 / 0x018's width
        tw, th = 64, 8
        cur = bytes([110] * (tw * th)) + bytes([0x80] * (tw * th // 2))
        pre = bytes(90 + 2 * (i // tw) for i in range(tw * th)) + \
            bytes(0x70 + (i // tw) for i in range(tw * th // 2))
        refw = 0x01700000
        tm = [(0x170, 3), (0x174, 30 << 8 | 20 | 30 << 24 | 20 << 16),
              (0x17C, 48 | 48 << 8), (0x238, 0), (0x200, 0), (0x224, 0),
              (0x308, ref), (0x30C, refw), (0x014, th << 16 | tw),
              (0x018, th << 16 | tw), (0x804, 0), (0x808, 0), (0x024, 0),
              (0x3C0, 0x10000)]
        qt.write(src, cur)
        qt.write(ref, pre)
        plain = job(tw, th, g8=4 << 10 | 4 << 13 | 4, en=1 | 1 << 4,
                    nv12=True, extra=tm)
        qt.write(ref, sce_picture(pre, tw, th))
        qt.write(refw, b'\xEE' * (sce_pitch(tw) * th * 3 // 2 + 64))
        got = job(tw, th, g8=4 << 10 | 4 << 13 | 4 | 1 << 6 | 1 << 7 | 1,
                  en=1 | 1 << 4, nv12=True, extra=tm)
        wrote = qt.read(refw, sce_pitch(tw) * th * 3 // 2 + 64)
        check('VPE321 TMNR: an SCE reference (0x008 [6]) reads as the '
              'plain one', (got == plain, len(set(got[:tw * th])) > 1),
              (True, True))
        check('VPE321 TMNR: the reference written SCE (0x008 [7]) in the '
              'stand-in, nothing past it',
              wrote, sce_picture(got, tw, th, 0xEE) + b'\xEE' * 64)

        # sharpening in the pipe, off with the pipe null
        edge = bytes(([60] * 8 + [160] * 8) * sh) + \
            bytes([0x80] * (sw * sh // 2))
        qt.write(src, edge)
        shp = [(0x240, 2 << 8 | 175 << 16), (0x244, 0x101010),
               (0x248, 255 << 16 | 255 << 24)]
        steps = []
        for pipe in (0x2, 0xF):
            got = job(sw, sh, g8=4 << 10, en=1 | 1 << 2, nv12=True,
                      extra=shp + [(0x3C0, pipe | 0xF0F00)])
            steps.append(got[4 * sw + 8] - got[4 * sw + 7])
        check('VPE321 sharpening (0x004 [2]) steepens the edge in the pipe, '
              'not with the pipe null (0x3C0 [3:0] 15)',
              (steps[0] > 100, steps[1]), (True, 100))

        # edge smoothing: a staircase smoothed, a straight edge and flat
        # parts left
        stair = bytearray([40] * (sw * sh))
        for y in range(sh):
            for x in range(sw):
                if x >= 8:
                    stair[y * sw + x] = 200         # straight edge at 8
                elif x >= (y // 2) * 2:
                    stair[y * sw + x] = 140         # a 2-step staircase
        qt.write(src, bytes(stair) + bytes([0x80] * (sw * sh // 2)))
        es = [(0x3D0, 10 | 70 << 8 | 2 << 16 | 32 << 24),
              (0x3D4, 3 | 0 << 16 | 9 << 24), (0x3D8, 1 | 4 << 8 | 6 << 16)]
        got = job(sw, sh, g8=4 << 10, en=1 | 1 << 1, nv12=True, extra=es)
        ys = got[:sw * sh]
        changed = [(x, y) for y in range(sh) for x in range(sw)
                   if ys[y * sw + x] != stair[y * sw + x]]
        check('VPE321 edge smoothing (0x004 [1], 0x3D0..0x3D8): the '
              'staircase\'s steps change',
              any(x < 8 for x, y in changed), True)
        check('and the straight vertical edge at x 8 and the flat right '
              'side do not', [p for p in changed if p[0] >= 9], [])
        got = job(sw, sh, g8=4 << 10, en=1, nv12=True, extra=es)
        check('VPE321: without 0x004 [1] the picture is copied',
              got[:sw * sh], bytes(stair))

        # MRNR (0x004 [3]) smooths noise below its threshold
        noisy = bytes((100 + (4 if (x + y) & 1 else -4))
                      for y in range(sh) for x in range(sw))
        qt.write(src, noisy + bytes([0x80] * (sw * sh // 2)))
        got = job(sw, sh, g8=4 << 10, en=1 | 1 << 3, nv12=True,
                  extra=[(0x168, 15), (0x140, 0x40404040),
                         (0x144, 0x40404040), (0x3C0, 0xF01FF)])
        row = got[3 * sw:4 * sw]
        check('VPE321 MRNR: +-4 noise flattened (strength 15)',
              max(row[1:15]) - min(row[1:15]) < 8, True)
    finally:
        qt.close()


def test_nt98323_display(qemu, tmp):
    print('nt98323: LCD310 (vtc=on) and the HDMI transmitter')
    mon = os.path.join(tmp, 'nt98323-lcd.mon')
    qt = QTest(qemu, 'nt98323',
               ['-monitor', 'unix:%s,server=on,wait=off' % mon])
    try:
        check('HDMI: pixel clock stable, a sink plugged in and powered',
              qt.readl(NA51068_HDMI) >> 12 & 7, 7)
        # the monitor's EDID on I2C 3 at 0x50 (nvt_hdmi20.ko's DDC bus):
        # the header's first two bytes, 00 FF
        ddc = NA51068_I2C0 + 3 * 0x20000
        check('HDMI DDC: EDID header on I2C 3',
              (eeprom_rw(qt, ddc, 0), eeprom_rw(qt, ddc, 1)), (0x00, 0xFF))
        # 320x240 RGB888 in 32 bits, as the boot logo's plane 0: the left
        # half red, the right half blue, the top byte zero (ignored)
        fb = 0x1000000
        qt.write(fb, b''.join(struct.pack('<I', 0xFF0000 if x < 160
                                          else 0x0000FF)
                              for y in range(240) for x in range(320)))
        qt.writel(NA51068_LCD + 0x010, fb)
        qt.writel(NA51068_LCD + 0x018, 240 << 16 | 320)
        qt.writel(NA51068_LCD + 0x034, 1 << 31 | 2)
        qt.writel(NA51068_LCD + 0x808, 40 << 16 | 320)      # sync, active
        qt.writel(NA51068_LCD + 0x810, 5 << 16 | 240)
        size, px = screendump_ppm(mon, os.path.join(tmp, 'lcd-off.ppm'),
                                  320 * 240 * 3)
        check('timing generator off: the VTC size, black',
              (size, px[:3], px[-3:]), (b'320 240', b'\0\0\0', b'\0\0\0'))
        qt.writel(NA51068_LCD + 0x800, 0x00090083)          # VTC enable
        size, px = screendump_ppm(mon, os.path.join(tmp, 'lcd-on.ppm'),
                                  320 * 240 * 3)
        def pixel(x, y):
            return tuple(px[(y * 320 + x) * 3:(y * 320 + x) * 3 + 3])
        check('timing generator on: plane 0 RGB888, red left, blue right',
              (pixel(40, 120), pixel(280, 120)), ((255, 0, 0), (0, 0, 255)))
        # 4:2:0 3 pixels wide: a chroma row is 4 bytes (the last pair
        # whole), so row 1 (lines 2, 3) starts 4 bytes in: red / green, then
        # blue; the pairs (Cb, Cr) Cr first, as NA51068 holds them (crcb())
        red, green, blue = (90, 240), (54, 34), (240, 110)
        qt.write(fb, bytes([128] * 12))
        qt.write(fb + 0x100, crcb(bytes(red + green + blue + blue)))
        qt.writel(NA51068_LCD + 0x014, fb + 0x100)
        qt.writel(NA51068_LCD + 0x018, 4 << 16 | 3)
        qt.writel(NA51068_LCD + 0x034, 1 << 31 | 9)
        size, px = screendump_ppm(mon, os.path.join(tmp, 'lcd-nv21.ppm'),
                                  320 * 240 * 3)
        def hue(p):
            return max(range(3), key=lambda i: p[i])
        check('4:2:0 (NV21), odd width: chroma rows a rounded-up width '
              'apart, the right colours',
              [hue(pixel(x, y)) for y in (0, 2) for x in (0, 2)],
              [0, 1, 2, 2])
        # palette formats (as both chips' vendor flcd300 programs them):
        # 4 bits a pixel (format 6, Sofia's cursor), the low nibble first,
        # through the reset palette white yellow cyan green magenta red blue
        # black; then entry 5 rewritten and white keyed out
        qt.write(fb, bytes([0x10, 0x32, 0x54, 0x76]) * 2)
        qt.writel(NA51068_LCD + 0x01C, 0)                   # Y_XY
        qt.writel(NA51068_LCD + 0x024, 0)                   # Y_OFS
        qt.writel(NA51068_LCD + 0x018, 2 << 16 | 8)
        qt.writel(NA51068_LCD + 0x034, 1 << 31 | 6)

        nonlocal_px = [None]

        def shot(name):
            nonlocal_px[0] = screendump_ppm(mon, os.path.join(tmp, name),
                                            320 * 240 * 3)[1]

        def pix(x, y):
            q = nonlocal_px[0]
            return tuple(q[(y * 320 + x) * 3:(y * 320 + x) * 3 + 3])
        shot('lcd-pal4.ppm')
        check('4 bpp through the reset palette: white yellow ... black',
              [pix(x, 1) for x in range(8)],
              [(255, 255, 255), (255, 255, 0), (0, 255, 255), (0, 255, 0),
               (255, 0, 255), (255, 0, 0), (0, 0, 255), (0, 0, 0)])
        qt.writel(NA51068_LCD + 0xF008,
                  (qt.readl(NA51068_LCD + 0xF008) & 0xFFFF) | 0x07E0 << 16)
        qt.writel(NA51068_LCD + 0x150, 0xFF << 16 | 0xFF)  # key: white
        qt.writel(NA51068_LCD + 0x154, 1 << 31 | 0xFF)
        shot('lcd-pal4b.ppm')
        check('palette entry 5 (0xF008 [31:16]) now green; white keyed out',
              (pix(5, 0), pix(0, 0), pix(1, 0)),
              ((0, 255, 0), (0, 0, 0), (255, 255, 0)))
        qt.writel(NA51068_LCD + 0x154, 0)
        # 2 bits a pixel (format 5, the NA51103 App's cursor): 0b11100100
        qt.write(fb, bytes([0xE4, 0xE4]))
        qt.writel(NA51068_LCD + 0x034, 1 << 31 | 5)
        shot('lcd-pal2.ppm')
        check('2 bpp: indexes 0 1 2 3 from the low bits up',
              [pix(x, 0) for x in range(4)],
              [(255, 255, 255), (255, 255, 0), (0, 255, 255), (0, 255, 0)])
        # the vendor's codes for the direct formats: 0 RGB565, 3 ARGB8888
        qt.write(fb, struct.pack('<4H', 0xF800, 0x07E0, 0x001F, 0xFFFF) * 2)
        qt.writel(NA51068_LCD + 0x018, 2 << 16 | 4)
        qt.writel(NA51068_LCD + 0x034, 1 << 31 | 0)
        shot('lcd-565.ppm')
        check('format 0 is RGB565', [pix(x, 0) for x in range(3)],
              [(255, 0, 0), (0, 255, 0), (0, 0, 255)])
        qt.write(fb, struct.pack('<4I', 0xFF00FF00, 0, 0xFF0000FF, 0) * 2)
        qt.writel(NA51068_LCD + 0x034, 1 << 31 | 3)
        shot('lcd-8888.ppm')
        check('format 3 is ARGB8888 (alpha 0 transparent)',
              [pix(x, 0) for x in range(3)],
              [(0, 255, 0), (0, 0, 0), (0, 0, 255)])
    finally:
        qt.close()


def screendump_head(mon, ppm, device):
    """A screendump of one display device's console (None: the first):
    (w, h, pixel(x, y))"""
    if os.path.exists(ppm):
        os.unlink(ppm)
    c = socket.socket(socket.AF_UNIX)
    c.connect(mon)
    c.sendall(('screendump %s%s\n' % (ppm, ' ' + device if device else ''))
              .encode())
    data = b''
    for i in range(100):
        if os.path.exists(ppm):
            data = open(ppm, 'rb').read()
            hdr = data.split(b'\n', 3)
            if len(hdr) == 4:
                w, h = map(int, hdr[1].split())
                if len(hdr[3]) >= w * h * 3:
                    break
        time.sleep(0.05)
    c.close()
    hdr = data.split(b'\n', 3)
    w, h = map(int, hdr[1].split())
    px = hdr[3]

    def pixel(x, y):
        return tuple(px[(y * w + x) * 3:(y * w + x) * 3 + 3])
    return w, h, pixel


def cvbs_mode(qt, lcd, pal):
    """LCD210 in BT.656 as open_flcd200-drv's lcd200_hw_set_mode() sets it
    (lcd200_logic.h): the CCIR words, the size in the RGB timing words,
    BT.656 and enable in FEATURE"""
    xres, yres = 720, 576 if pal else 480
    f0, f1, hblk, vb = (1, 313, 140, (22, 25, 2)) if pal else \
        (4, 266, 134, (22, 23, 0))
    lines = yres + sum(vb)
    qt.writel(lcd + 0x000, qt.readl(lcd) & ~1)
    qt.writel(lcd + 0x204, 2)
    qt.writel(lcd + 0x208, lines << 12 | (hblk + xres) * 2 + 8)
    qt.writel(lcd + 0x20C, f1 << 12 | f0)
    qt.writel(lcd + 0x210, vb[1] << 12 | vb[0])
    qt.writel(lcd + 0x214, vb[2])
    qt.writel(lcd + 0x218, (yres // 2) << 12 | yres // 2)
    qt.writel(lcd + 0x21C, hblk * 2)
    qt.writel(lcd + 0x224, xres * 2)
    qt.writel(lcd + 0x004, 0x400)
    qt.writel(lcd + 0x100, 0xFFFFFF00 | (xres // 16 - 1))
    qt.writel(lcd + 0x104, 0x3F0000 | (yres - 1))
    qt.writel(lcd + 0x000, (qt.readl(lcd) & ~(1 << 1)) | 1 << 13 | 1)


def test_cvbs(qemu, machine, lcd, tve, ram, tmp):
    """LCD210 (nvt-lcd210) and the TVE100 behind it: the second console,
    QOM id lcd210, programmed as open_flcd200-drv / open_nvt_tve100 do"""
    print('%s: LCD210 + TVE100 (CVBS)' % machine)
    mon = os.path.join(tmp, machine + '-cvbs.mon')
    qt = QTest(qemu, machine,
               ['-monitor', 'unix:%s,server=on,wait=off' % mon])
    ppm = os.path.join(tmp, machine + '-cvbs.ppm')
    try:
        w, h, pix = screendump_head(mon, ppm, 'lcd210')
        check('off: the TV encoder\'s NTSC, 720x480, black',
              (w, h, pix(360, 240)), (720, 480, (0, 0, 0)))
        size, _ = screendump_ppm(mon, os.path.join(tmp, machine + '-0.ppm'),
                                 1280 * 720 * 3)
        check('the first console is still LCD310\'s (1280x720)', size,
              b'1280 720')
        # image 0: RGB565, red left half, blue right half, a white line 8
        fb = ram + 0x1000000
        line = struct.pack('<H', 0xF800) * 360 + struct.pack('<H', 0x1F) * 360
        qt.write(fb, line * 576)
        qt.write(fb + 8 * 1440, struct.pack('<H', 0xFFFF) * 720)
        qt.writel(lcd + 0x018, fb)
        qt.writel(lcd + 0x318, 4)                       # image 0 RGB565
        cvbs_mode(qt, lcd, False)
        w, h, pix = screendump_head(mon, ppm, 'lcd210')
        check('NTSC: 720x480, image 0 red | blue, line 8 white',
              (w, h, pix(100, 240), pix(600, 240), pix(360, 8)),
              (720, 480, (255, 0, 0), (0, 0, 255), (255, 255, 255)))
        # the vendor U-Boot (NBD80N32RA-KL): no 0x318, PANEL_PARAM 0x84
        # ([2:0] 4: 16 bits a pixel), FEATURE 0x26001: the pattern
        # generator's bars; without bit 14, image 0 as RGB565
        qt.writel(lcd + 0x318, 0)
        qt.writel(lcd + 0x004, 0x84)
        qt.writel(lcd + 0x000, 0x26001)
        w, h, pix = screendump_head(mon, ppm, 'lcd210')
        check('the vendor U-Boot\'s FEATURE 0x26001: colour bars',
              (pix(45, 240), pix(135, 240), pix(675, 240)),
              ((255, 255, 255), (255, 255, 0), (0, 0, 0)))
        qt.writel(lcd + 0x000, 0x22001)
        w, h, pix = screendump_head(mon, ppm, 'lcd210')
        check('no 0x318: image 0 RGB565 by PANEL_PARAM [2:0]',
              (pix(100, 240), pix(600, 240)), ((255, 0, 0), (0, 0, 255)))
        qt.writel(lcd + 0x318, 4)
        qt.writel(lcd + 0x004, 0x400)
        qt.writel(lcd + 0x000, 1 << 13 | 1)
        # the frame interrupt: bit 2, at 30 Hz, write 1 to clear
        qt.cmd('irq_intercept_out /machine/lcd210 sysbus-irq')
        qt.writel(lcd + 0x00C, 0xF)
        qt.writel(lcd + 0x008, 4)
        qt.step(34 * 1000 * 1000)
        check('frame done (status bit 2) and the interrupt',
              (qt.readl(lcd + 0x010) & 4, qt.irqs.get(0)), (4, True))
        qt.writel(lcd + 0x00C, 4)
        check('cleared', (qt.readl(lcd + 0x010) & 4, qt.irqs.get(0)),
              (0, False))
        # the TV encoder: PAL against 525-line frames: no picture
        qt.writel(tve + 0x00, 2)
        w, h, pix = screendump_head(mon, ppm, 'lcd210')
        check('TVE PAL, LCD210 NTSC frames: 720x576, black',
              (w, h, pix(100, 240)), (720, 576, (0, 0, 0)))
        cvbs_mode(qt, lcd, True)
        w, h, pix = screendump_head(mon, ppm, 'lcd210')
        check('both PAL: 720x576, line 575 of image 0 shown',
              (w, h, pix(100, 575), pix(700, 300)),
              (720, 576, (255, 0, 0), (0, 0, 255)))
        qt.writel(tve + 0x44, 3)                        # CVBS DAC down
        w, h, pix = screendump_head(mon, ppm, 'lcd210')
        check('CVBS DAC powered down (TV_DEV_SET_EN 0): black',
              pix(100, 100), (0, 0, 0))
        qt.writel(tve + 0x44, 0)
        qt.writel(tve + 0x08, 1 << 5)
        w, h, pix = screendump_head(mon, ppm, 'lcd210')
        check('TVE OUTPUT_CTRL blue', pix(100, 100), (0, 0, 255))
        qt.writel(tve + 0x08, 0)
        # sub picture 1: ARGB1555 128x64 at (64, 32), its lines 128 apart:
        # green, the left 16 columns alpha 0; blending on, sub picture 1's
        # weight ([7:0]) 255: opaque
        fb1 = ram + 0x1200000
        qt.write(fb1, (struct.pack('<H', 0x03E0) * 16 +
                       struct.pack('<H', 0x83E0) * 112) * 64)
        qt.writel(lcd + 0x024, fb1)
        qt.writel(lcd + 0x318, 7 << 4 | 1 << 26 | 4)
        qt.writel(lcd + 0x304, 64 << 16 | 32)
        qt.writel(lcd + 0x308, 128 << 16 | 64)
        qt.writel(lcd + 0x300, 0x00FF)
        qt.writel(lcd + 0x314, 2 << 4 | 1 << 2 | 0)
        qt.writel(lcd + 0x000, qt.readl(lcd) | 1 << 10 | 1 << 8)
        w, h, pix = screendump_head(mon, ppm, 'lcd210')
        check('a frame base written while running waits for the next '
              'frame: no sub picture 1 yet', pix(100, 40), (255, 0, 0))
        qt.step(40 * 1000 * 1000)
        w, h, pix = screendump_head(mon, ppm, 'lcd210')
        check('sub picture 1 at x << 16 | y, w << 16 | h: green at (100, 40)',
              (pix(100, 40), pix(100, 31), pix(100, 96), pix(192, 40)),
              ((0, 255, 0), (255, 0, 0), (255, 0, 0), (255, 0, 0)))
        check('alpha 0 shows image 0 below', pix(70, 40), (255, 0, 0))
        qt.writel(lcd + 0x300, 0xFF80)
        w, h, pix = screendump_head(mon, ppm, 'lcd210')
        check('weight 128: half green over half red',
              pix(100, 40), (127, 128, 0))
        qt.writel(lcd + 0x300, 0xFF00)
        w, h, pix = screendump_head(mon, ppm, 'lcd210')
        check('weight 0 (0xFF00, the open driver\'s old default): gone',
              pix(100, 40), (255, 0, 0))
        qt.writel(lcd + 0x300, 0x00FF)
        qt.writel(lcd + 0x314, 0 << 4 | 0 << 2 | 2)     # image 0 on top
        w, h, pix = screendump_head(mon, ppm, 'lcd210')
        check('priority: image 0 over sub picture 1', pix(100, 40),
              (255, 0, 0))
        qt.writel(lcd + 0x314, 2 << 4 | 1 << 2 | 0)
        qt.writel(lcd + 0x320, 1 << 24 | 0x00FF00)      # key: green
        w, h, pix = screendump_head(mon, ppm, 'lcd210')
        check('colour key green: sub picture 1 transparent', pix(100, 40),
              (255, 0, 0))
        qt.writel(lcd + 0x320, 0)
        # sub picture 2: 8 bits a pixel through the palette at (400, 200),
        # 8x2: indexes 0..7, palette 1 = yellow, 5 = magenta, 0 transparent
        # (image 0 is blue there)
        fb2 = ram + 0x1300000
        qt.write(fb2, bytes(range(8)) * 2)
        qt.writel(lcd + 0xA00, 0xFFE0 << 16 | 0x1234)   # entries 0, 1
        qt.writel(lcd + 0xA08, 0xF81F << 16)            # entry 5
        qt.writel(lcd + 0x030, fb2)
        qt.step(40 * 1000 * 1000)                       # taken at a frame
        qt.writel(lcd + 0x318, qt.readl(lcd + 0x318) | 3 << 8)
        qt.writel(lcd + 0x30C, 400 << 16 | 200)
        qt.writel(lcd + 0x310, 8 << 16 | 2)
        qt.writel(lcd + 0x300, 0xFFFF)                  # as Sofia sets it
        qt.writel(lcd + 0x324, 1 << 24 | 0xFFFF00)      # key 2: yellow
        qt.writel(lcd + 0x000, (qt.readl(lcd) & ~(0xF << 8)) |
                  2 << 10 | 2 << 8)
        w, h, pix = screendump_head(mon, ppm, 'lcd210')
        check('sub picture 2, 8 bpp palette: 0 transparent, 1 yellow '
              'keyed out by 0x324, 5 magenta',
              (pix(400, 200), pix(401, 201), pix(405, 200)),
              ((0, 0, 255), (0, 0, 255), (255, 0, 255)))
        qt.writel(lcd + 0x324, 0)
        w, h, pix = screendump_head(mon, ppm, 'lcd210')
        check('0x324 off: palette 1 yellow', pix(401, 201), (255, 255, 0))
        # UYVY on image 0: grey Y 128, then the pattern generator
        qt.write(fb, bytes([128, 126, 128, 126]) * 360 * 4)
        qt.writel(lcd + 0x318, (qt.readl(lcd + 0x318) & ~0xF) | 8)
        w, h, pix = screendump_head(mon, ppm, 'lcd210')
        p = pix(300, 1)
        check('image 0 YUV422 UYVY: grey', max(p) - min(p) <= 2 and
              120 <= p[0] <= 135, True)
        # sub picture 1 in UYVY, 3x2 (odd: a line is two pixel pairs, 8
        # bytes): line 0 red, line 1 blue, opaque over image 0
        red, blue = bytes([90, 82, 240, 82]), bytes([240, 41, 110, 41])
        qt.write(fb1, red * 2 + blue * 2)
        qt.writel(lcd + 0x318, (qt.readl(lcd + 0x318) & ~0xF0) | 8 << 4)
        qt.writel(lcd + 0x308, 3 << 16 | 2)
        qt.writel(lcd + 0x320, 0)
        w, h, pix = screendump_head(mon, ppm, 'lcd210')
        shown = [pix(64 + x, 32 + y) for y in (0, 1) for x in (0, 2)]
        check('odd-width UYVY sub picture 1: line 0 red to its last pixel, '
              'line 1 blue (8 bytes a line)',
              [max(range(3), key=lambda c: p[c]) for p in shown],
              [0, 0, 2, 2])
        qt.writel(lcd + 0x308, 128 << 16 | 64)
        qt.writel(lcd + 0x318, (qt.readl(lcd + 0x318) & ~0xF0) | 7 << 4)
        qt.writel(lcd + 0x000, qt.readl(lcd) | 1 << 14)
        w, h, pix = screendump_head(mon, ppm, 'lcd210')
        check('pattern generator: eight bars, white .. black',
              [pix(45 + 90 * i, 300) for i in (0, 1, 5, 7)],
              [(255, 255, 255), (255, 255, 0), (255, 0, 0), (0, 0, 0)])
        qt.writel(lcd + 0x000, qt.readl(lcd) & ~(1 << 14))
        # RGB to the VGA DAC: 1280x720 desk, the console at its size;
        # DAC_TOP_CTRL source LCD310 (1) takes it away
        qt.writel(lcd + 0x000, (qt.readl(lcd) & ~(1 << 13)) | 1 << 1)
        qt.writel(lcd + 0x100, 1280 // 16 - 1)
        qt.writel(lcd + 0x104, 719)
        qt.writel(lcd + 0x318, 4 | 3 << 8 | 7 << 4 | 1 << 26)
        w, h, pix = screendump_head(mon, ppm, 'lcd210')
        check('RGB (VGA from LCD210): 1280x720', (w, h), (1280, 720))
        qt.writel(tve + 0x68, 1)
        w, h, pix = screendump_head(mon, ppm, 'lcd210')
        check('VGA DAC from LCD310: black', pix(100, 100), (0, 0, 0))
    finally:
        qt.close()


def test_lcd210_features(qemu, machine, lcd, tve, ram, tmp):
    """LCD210's colour management, gamma, hardware cursor, YUV420, POP and
    scaler, and the TVE100's CVBS plug detection, as nvt-lcd210.c models
    them (the vendor's register words; the INFERRED parts as documented
    there)"""
    print('%s: LCD210 colour, gamma, cursor, YUV420, POP, scaler; TVE100 '
          'plug detection' % machine)
    mon = os.path.join(tmp, machine + '-l2f.mon')
    qt = QTest(qemu, machine,
               ['-monitor', 'unix:%s,server=on,wait=off' % mon])
    ppm = os.path.join(tmp, machine + '-l2f.ppm')
    fb = ram + 0x1000000

    def shot():
        return screendump_head(mon, ppm, 'lcd210')

    def frame():
        qt.step(40 * 1000 * 1000)
    try:
        # image 0 RGB565 NTSC: left half grey (0x8410: 132), right red
        line = struct.pack('<H', 0x8410) * 360 + struct.pack('<H', 0xF800) * 360
        qt.write(fb, line * 480)
        qt.writel(lcd + 0x018, fb)
        qt.writel(lcd + 0x318, 4)
        cvbs_mode(qt, lcd, False)
        w, h, pix = shot()
        grey, red = pix(100, 100), pix(600, 100)
        check('reset colour management (0x2000, 0x2000, 0x422008, 0x40000): '
              'exact', (grey, red), ((132, 130, 132), (255, 0, 0)))
        check('the reset words', [qt.readl(lcd + 0x400 + 4 * i)
                                  for i in range(4)],
              [0x2000, 0x2000, 0x422008, 0x40000])
        qt.writel(lcd + 0x400, 0x2000 | 30)             # brightness +30
        w, h, pix = shot()
        g = pix(100, 100)
        check('brightness +30: grey ~ +35', all(160 <= c <= 172 for c in g),
              True)
        qt.writel(lcd + 0x400, 0x2000 | 0x80 | 30)      # -30
        w, h, pix = shot()
        check('brightness -30 (sign bit 7): darker',
              all(90 <= c <= 102 for c in pix(100, 100)), True)
        qt.writel(lcd + 0x400, 0x0000)                  # saturation 0
        w, h, pix = shot()
        r = pix(600, 100)
        check('saturation 0: red is grey', max(r) - min(r) <= 2, True)
        qt.writel(lcd + 0x400, 0x2000)
        qt.writel(lcd + 0x404, 0x4000 | 32 << 8)        # cos -1: CbCr negated
        w, h, pix = shot()
        r = pix(600, 100)
        check('hue cos -32 (bit 14): red turns cyan-ish', (r[0] < 60,
              r[1] > 60, r[2] > 60), (True, True, True))
        qt.writel(lcd + 0x404, 0x2000)
        # contrast slope 8 (x2) about 128: offset |8*128-512| = 512, bit 12
        qt.writel(lcd + 0x40C, 8 << 16 | 1 << 12 | 512)
        w, h, pix = shot()
        check('contrast slope 8: grey 132 stays ~mid, red\'s luma down '
              '(G, B clipped 0)', (all(120 <= c <= 150 for c in
                                       pix(100, 100)), pix(600, 100)[1]),
              (True, 0))
        qt.writel(lcd + 0x40C, 0x40000)
        # gamma: inverted R table, on BT.656 not applied
        for k in range(0, 256, 4):
            qt.writel(lcd + 0x600 + k, (255 - k) | (254 - k) << 8 |
                      (253 - k) << 16 | (252 - k) << 24)
        w, h, pix = shot()
        check('gamma not on the BT.656 output', pix(600, 100), (255, 0, 0))
        qt.writel(lcd + 0x000, (qt.readl(lcd) & ~(1 << 13)) | 1 << 1)
        qt.writel(lcd + 0x100, 720 // 16 - 1)
        qt.writel(lcd + 0x104, 479)
        w, h, pix = shot()
        check('gamma on the RGB output: red\'s R inverted, G B as is',
              pix(600, 100), (0, 0, 0))
        for k in range(0, 256, 4):
            qt.writel(lcd + 0x600 + k, k | (k + 1) << 8 | (k + 2) << 16 |
                      (k + 3) << 24)
        cvbs_mode(qt, lcd, False)
        # the cursor: 32x32, colour 2 = red (81, 90, 240), colour 3 white;
        # line 0: pixel 0 colour 2, pixel 1 colour 3 ([31:30], [29:28]),
        # right half's pixel 16 colour 2; line 17: pixel 0 colour 3
        qt.writel(lcd + 0x1208, 81 << 16 | 90 << 8 | 240)
        qt.writel(lcd + 0x120C, 235 << 16 | 128 << 8 | 128)
        qt.writel(lcd + 0x1300, 0xB0000000)
        qt.writel(lcd + 0x1340, 0x80000000)
        qt.writel(lcd + 0x1384, 0xC0000000)
        qt.writel(lcd + 0x1200, 1 << 29 | 1 << 28 | 50 << 16 | 40)
        w, h, pix = shot()
        check('cursor: FEATURE bit 12 clear, not shown', pix(50, 40), grey)
        qt.writel(lcd + 0x000, qt.readl(lcd) | 1 << 12)
        w, h, pix = shot()
        check('cursor 32x32 at x 50, y 40: colour 2, colour 3, '
              'transparent; the right half; line 17 (0x1384)',
              (pix(50, 40), pix(51, 40), pix(52, 40), pix(66, 40),
               pix(50, 57)),
              ((255, 0, 0), (255, 255, 255), grey, (255, 0, 0),
               (255, 255, 255)))
        qt.writel(lcd + 0x1200, 1 << 28 | 50 << 16 | 40)  # 12x16: a line a word
        w, h, pix = shot()
        check('cursor 12x16: line 1 from 0x1304 (none), line 0 as is',
              (pix(50, 40), pix(50, 41)), ((255, 0, 0), grey))
        qt.writel(lcd + 0x000, qt.readl(lcd) & ~(1 << 12))
        # YUV420 on image 0: Y 81, Cb 90, Cr 240 (red) planar, bases
        # 0x018 / 0x01C / 0x020
        yb, ub, vb = fb + 0x100000, fb + 0x180000, fb + 0x1A0000
        qt.write(yb, bytes([81]) * 720 * 480)
        qt.write(ub, bytes([90]) * 360 * 240)
        qt.write(vb, bytes([240]) * 360 * 240)
        qt.writel(lcd + 0x018, yb)
        qt.writel(lcd + 0x01C, ub)
        qt.writel(lcd + 0x020, vb)
        qt.writel(lcd + 0x000, qt.readl(lcd) | 1 << 3 | 1 << 2)
        frame()
        w, h, pix = shot()
        r = pix(300, 300)
        check('YUV420 planar image 0: red', (r[0] > 240, r[1] < 15,
                                             r[2] < 15), (True, True, True))
        qt.writel(lcd + 0x000, qt.readl(lcd) & ~(3 << 2))
        qt.writel(lcd + 0x018, fb)
        qt.writel(lcd + 0x01C, 0)
        qt.writel(lcd + 0x020, 0)
        # POP: image 0 (grey | red) in the top left quarter at half size,
        # image 1 (RGB565 green) in the top right
        fb1 = fb + 0x200000
        qt.write(fb1, struct.pack('<H', 0x07E0) * 720 * 480)
        qt.writel(lcd + 0x024, fb1)
        qt.writel(lcd + 0x318, 4 | 4 << 4)
        qt.writel(lcd + 0x000, qt.readl(lcd) | 1 << 7)
        frame()
        w, h, pix = shot()
        check('POP: image 0 halved top left (grey, red at x 50 / 300), '
              'image 1 top right, quarters 3 / 4 empty',
              (pix(50, 100), pix(300, 100), pix(500, 100), pix(100, 400)),
              (grey, red, (0, 255, 0), (0, 0, 0)))
        qt.writel(lcd + 0x000, qt.readl(lcd) & ~(1 << 7))
        # the scaler: image 0 360x240 (its lines 360 pixels apart), grey
        # | red, to 720x480
        small = fb + 0x300000
        qt.write(small, (struct.pack('<H', 0x8410) * 180 +
                         struct.pack('<H', 0xF800) * 180) * 240)
        qt.writel(lcd + 0x018, small)
        for o, v in [(0x1100, 360), (0x1104, 240), (0x1108, 720),
                     (0x110C, 480)]:
            qt.writel(lcd + o, v)
        qt.writel(lcd + 0x000, qt.readl(lcd) | 1 << 5)
        frame()
        w, h, pix = shot()
        check('scaler: 360x240 doubled to 720x480 (grey to x 359, red '
              'from 360, down to line 479)',
              (pix(100, 100), pix(359, 10), pix(360, 10), pix(719, 479)),
              (grey, grey, red, red))
        qt.writel(lcd + 0x000, qt.readl(lcd) & ~(1 << 5))
        qt.writel(lcd + 0x018, fb)
        # TVE100 plug detection, the vendor's sequence
        qt.cmd('irq_intercept_out /machine/tve100 sysbus-irq')
        qt.writel(tve + 0x40, qt.readl(tve + 0x40) & ~7)
        qt.writel(tve + 0x54, 1)
        qt.writel(tve + 0x40, qt.readl(tve + 0x40) | 0x30)
        qt.writel(tve + 0x6C, 2)
        qt.writel(tve + 0x4C, 1)
        check('armed, fw_op_en clear: no plug-in status',
              (qt.readl(tve + 0x50), qt.irqs.get(0, False)), (0, False))
        qt.writel(tve + 0x44, qt.readl(tve + 0x44) | 3)    # DAC off
        qt.writel(tve + 0x40, qt.readl(tve + 0x40) | 2)    # fw_op_en
        check('fw_op_en with the CVBS DAC off: nothing',
              qt.readl(tve + 0x50), 0)
        qt.writel(tve + 0x44, qt.readl(tve + 0x44) & ~3)   # DAC on
        check('DAC on, a TV on the cable: plug-in status, the interrupt',
              (qt.readl(tve + 0x50), qt.irqs.get(0, False)), (1, True))
        qt.writel(tve + 0x50, 1)
        check('0x50 is not write-1-to-clear', qt.readl(tve + 0x50), 1)
        qt.writel(tve + 0x4C, 0)
        qt.writel(tve + 0x40, qt.readl(tve + 0x40) | 0x10)
        check('cleared through 0x40 bit 4 -- and latched again (the TV is '
              'still there), the line down (masked)',
              (qt.readl(tve + 0x50), qt.readl(tve + 0x40) & 0x30,
               qt.irqs.get(0, False)), (1, 0, False))
        # plugged in: the vendor watches for plug-out with hw_op_en
        qt.writel(tve + 0x40, (qt.readl(tve + 0x40) & ~7) | 1)
        qt.writel(tve + 0x40, qt.readl(tve + 0x40) | 0x30)
        qt.writel(tve + 0x4C, 2)
        qt.writel(tve + 0x40, qt.readl(tve + 0x40) | 4)
        check('watching, TV in: no plug-out', qt.readl(tve + 0x50) & 2, 0)
        monitor(mon, 'qom-set /machine/tve100 cvbs-plugged off')
        check('the TV unplugged (qom-set): plug-out status, the interrupt',
              (qt.readl(tve + 0x50) & 2, qt.irqs.get(0, False)), (2, True))
        monitor(mon, 'qom-set /machine/tve100 cvbs-plugged on')
        qt.writel(tve + 0x40, qt.readl(tve + 0x40) | 0x20)
        check('back in: plug-out cleared stays clear',
              (qt.readl(tve + 0x50) & 2, qt.irqs.get(0, False)), (0, False))
    finally:
        qt.close()


NA51068_DEC = 0xFCB00000


def yuv2rgb_601(y, u, v):
    """nvt-lcd300's / nvt-lcd210's BT.601 limited-range conversion"""
    c, d, e = y - 16, u - 128, v - 128

    def cl(x):
        return 0 if x < 0 else 255 if x > 255 else x
    return (cl((298 * c + 409 * e + 128) >> 8),
            cl((298 * c - 100 * d - 208 * e + 128) >> 8),
            cl((298 * c + 516 * d + 128) >> 8))


# the vendor flcd300's defaults (dev_construct()): Y gamma on, its curve
LCD310_GM_IDX = [0x0c0a0800, 0x100f0e0d, 0x14131211, 0x1c181615, 0xa4000017]
LCD310_GM_LUT = [0x003f001f, 0x0080005f, 0x00c100a1, 0x010000e1, 0x02000180,
                 0x03000280, 0x05000400, 0x07000600, 0x09000800, 0x0b000a00,
                 0x0d000c00, 0x0e000d80, 0x0e800e3f, 0x0f000ec1, 0x0f800f3f,
                 0x0fff0fc1]
LCD310_RGB2YUV = [0, 0, 256 | 2048 << 16, 2048, 1032 | 201 << 16,
                  526 | (-596 & 0xFFFF) << 16, 899 | (-303 & 0xFFFF) << 16,
                  (-754 & 0xFFFF) | (-145 & 0xFFFF) << 16, 899]
LCD310_YUV2RGB = [0xf800ff00, 0xf800, 0, 0, 0xfcdd0950, 0x0950f97f, 0x1023,
                  0x0950, 0x0cc5]


def test_lcd310_iq_cursor(qemu, machine, lcd, ram, tmp):
    """LCD310's colour pipeline on channels 0 / 1 (YUV adjust, Y gamma,
    the CSCs) and the hardware cursor (0x700, colours 0x704.., the 64x64
    4-bit image at 0xE000), as the vendor flcd300 and open_flcd300-drv
    program them"""
    print('%s: LCD310 colour pipeline and hardware cursor' % machine)
    mon = os.path.join(tmp, machine + '-iq.mon')
    qt = QTest(qemu, machine,
               ['-monitor', 'unix:%s,server=on,wait=off' % mon])
    pl0, pl1, w, h = ram + 0x1000000, ram + 0x1100000, 160, 64
    ppm = os.path.join(tmp, machine + '-iq.ppm')
    try:
        # channel 0: RGB888 160x64, left half grey 128, right half red;
        # channel 1: RGB888 32x16 blue at (120, 40)
        qt.write(pl0, b''.join(struct.pack('<I', 0x808080 if x < 80 else
                                           0xFF0000)
                               for y in range(h) for x in range(w)))
        qt.write(pl1, struct.pack('<I', 0x0000FF) * 32 * 16)
        for o, v in [(0x004, h << 16 | w), (0x010, pl0),
                     (0x018, h << 16 | w), (0x02C, h << 16 | w),
                     (0x034, 1 << 31 | 2), (0x1E4, 0),
                     (0x038, pl1), (0x040, 16 << 16 | 32),
                     (0x054, 16 << 16 | 32), (0x05C, 1 << 31 | 2),
                     (0x1E8, 40 << 16 | 120), (0x190, 0x24),
                     (0x808, 44 << 16 | w), (0x810, 5 << 16 | h),
                     (0x800, 0x00090083)]:
            qt.writel(lcd + o, v)

        def shot():
            return screendump_head(mon, ppm, None)[2]
        pix = shot()
        base = (pix(20, 10), pix(100, 10), pix(130, 45))
        check('reset: grey, red, the blue channel 1 exact',
              base, ((128, 128, 128), (255, 0, 0), (0, 0, 255)))
        # the vendor's defaults: YUV adjust off (contrast 128, saturation
        # 128), Y gamma on with its curve, the CSCs: pixels unchanged
        for n in (0, 1):
            qt.writel(lcd + 0x300 + 0x14 * n, 0x00800000)
            qt.writel(lcd + 0x30C + 0x14 * n, 0x80808080)
            qt.writel(lcd + 0x310 + 0x14 * n, 0x8080)
            for i, v in enumerate(LCD310_GM_IDX):
                qt.writel(lcd + 0x340 + 0x14 * n + 4 * i, v)
            for i, v in enumerate(LCD310_GM_LUT):
                qt.writel(lcd + 0x380 + 0x40 * n + 4 * i, v)
            for i, v in enumerate(LCD310_RGB2YUV):
                qt.writel(lcd + 0xB0 + 0x28 * n + 4 * i, v)
        qt.writel(lcd + 0x368, 3)
        for i, v in enumerate(LCD310_YUV2RGB):
            qt.writel(lcd + 0x814 + 4 * i, v)
        qt.writel(lcd + 0x838, 3)
        pix = shot()
        check('the vendor\'s defaults (gamma curve, CSCs): unchanged',
              (pix(20, 10), pix(100, 10), pix(130, 45)), base)
        # brightness +40 on channel 0 only: grey 128 -> Y 126 + 40 -> 175
        qt.writel(lcd + 0x300, 0x00800000 | 40 << 8 | 1)
        pix = shot()
        g = pix(20, 10)
        check('channel 0 brightness +40: grey 128 -> ~175, channel 1 as is',
              (max(abs(c - 175) for c in g) <= 2, pix(130, 45)),
              (True, (0, 0, 255)))
        # contrast 64 (half), mode 0: Y towards 128; red's Y 81 -> 104,
        # its chroma kept: (255, ~27, ~26)
        qt.writel(lcd + 0x300, 0x00400000 | 2)
        r = shot()(100, 10)
        check('contrast 0.5: red\'s Y 81 -> 104, chroma kept: (255, ~27, ~26)',
              (r[0], 20 <= r[1] <= 34, 19 <= r[2] <= 33), (255, True, True))
        # saturation 0 in every sector: grey
        qt.writel(lcd + 0x300, 0x00800000 | 4)
        qt.writel(lcd + 0x30C, 0)
        qt.writel(lcd + 0x310, 0)
        r = shot()(100, 10)
        check('saturation 0: red becomes grey (Y 81 -> 76)',
              max(r) - min(r) <= 2 and abs(r[0] - 76) <= 3, True)
        # hue +60 degrees in every sector: CbCr turned from red's angle to
        # yellow's (the direction is the model's choice)
        qt.writel(lcd + 0x30C, 0x80808080)
        qt.writel(lcd + 0x310, 0x8080)
        qt.writel(lcd + 0x304, 0x3C3C3C3C)
        qt.writel(lcd + 0x308, 0x3C3C)
        r = shot()(100, 10)
        check('hue +60 in every sector: red turns yellow-ish (G up, B low)',
              (r[1] > 100, r[2] < 60), (True, True))
        qt.writel(lcd + 0x304, 0)
        qt.writel(lcd + 0x308, 0)
        qt.writel(lcd + 0x300, 0x00800000)
        # Y gamma: every point 4095 -> white
        for i in range(16):
            qt.writel(lcd + 0x380 + 4 * i, 0x0FFF0FFF)
        r = shot()
        check('Y gamma all 4095: channel 0 white-ish luma (grey -> 255)',
              r(20, 10), (255, 255, 255))
        qt.writel(lcd + 0x368, 2)                   # channel 0 gamma off
        pix = shot()
        check('0x368 bit 0 off: exact again', (pix(20, 10), pix(100, 10)),
              base[:2])
        # the hardware cursor: colour 1 green, colour 3 white; the image's
        # first line: pixel 0 colour 1, pixel 1 colour 3 (the high nibble)
        qt.writel(lcd + 0x704, 145 << 16 | 54 << 8 | 34)
        qt.writel(lcd + 0x70C, 235 << 16 | 128 << 8 | 128)
        qt.write(lcd + 0xE000, bytes([0x31]) + bytes(31))
        qt.write(lcd + 0xE000 + 5 * 32, bytes([0x11] * 4) + bytes(28))
        qt.writel(lcd + 0x700, 20 << 16 | 50)
        pix = shot()
        check('cursor off (bit 31 clear): nothing', pix(50, 20), base[0])
        qt.writel(lcd + 0x700, 1 << 31 | 20 << 16 | 50)
        pix = shot()
        check('cursor at (50, 20): pixel 0 green, pixel 1 white, 2 '
              'transparent', (pix(50, 20), pix(51, 20), pix(52, 20)),
              ((0, 255, 1), (255, 255, 255), base[0]))
        check('line 5: pixels 0..7 green, 8 transparent, (49, 25) not',
              (pix(57, 25), pix(58, 25), pix(49, 25)),
              ((0, 255, 1), base[0], base[0]))
        qt.writel(lcd + 0x700, 1 << 31 | 60 << 16 | 158)
        pix = shot()
        check('clipped at the screen\'s right edge (x 158, 159 only)',
              (pix(158, 60), pix(159, 60)), ((0, 255, 1), (255, 255, 255)))
    finally:
        qt.close()


def lcd300_async_frames(qemu, machine, lcd, ram, extra):
    """Write-back frames of a random desktop (channel 0 4:2:0, channel 1
    ARGB1555 over it) through LCD300 with the given options: the 4:2:2
    and the 4:2:0 buffers, and the frame-end status after each."""
    r = random.Random(7)
    pl, argb, wb, wb2 = (ram + 0x1000000, ram + 0x1010000, ram + 0x1100000,
                         ram + 0x1200000)
    dw, dh = 96, 64
    na51103 = machine != 'nt98323'
    qt = QTest(qemu, machine, extra)
    out = []
    try:
        qt.write(pl, bytes(r.randrange(256) for _ in range(dw * dh * 3 // 2)))
        qt.write(argb, b''.join(struct.pack('<H', r.randrange(65536))
                                for _ in range(32 * 24)))
        for o, v in [(0x004, dh << 16 | dw), (0x008, 16 << 4),
                     (0x00C, (128 << 4) << 16 | 128 << 4),
                     (0x010, pl), (0x014, pl + dw * dh),
                     (0x018, dh << 16 | dw), (0x02C, dh << 16 | dw),
                     (0x034, 1 << 31 | 9), (0x1E4, 0),
                     (0x038, argb), (0x040, 24 << 16 | 32), (0x044, 0),
                     (0x04C, 0), (0x054, 24 << 16 | 32),
                     (0x05C, 1 << 31 | 1), (0x1E8, 9 << 16 | 21),
                     (0x808, 44 << 16 | dw), (0x810, 5 << 16 | dh),
                     (0x800, 0x00090083),
                     (0x51C, 40 << 16 | 72), (0x540, 3 << 16 | 6),
                     (0x544, 48 << 16 | 80), (0x548, wb),
                     (0x53C, 1 | 16 << 8)]:
            qt.writel(lcd + o, v)
        if na51103:
            qt.writel(lcd + 0x558, 0)
            qt.writel(lcd + 0x564, 80 * 2 // 4)
        qt.write(wb, b'\xAA' * 80 * 48 * 2)
        for frame in range(3):
            qt.writel(lcd + 0x1AC, 0xFF)
            qt.step(20 * 1000 * 1000)
            out.append((qt.readl(lcd + 0x1A4) & 0x20,
                        qt.read(wb, 80 * 48 * 2)))
            # the cursor of the next frame: channel 1 moved
            qt.writel(lcd + 0x1E8, (9 + frame) << 16 | (21 + 3 * frame))
        if na51103:
            qt.write(wb2, b'\xAA' * 0x3000)
            for o, v in [(0x558, 1), (0x548, wb2), (0x550, wb2 + 0x2000),
                         (0x564, 20), (0x568, 20), (0x53C, 1 | 1 << 4 |
                                                    16 << 8)]:
                qt.writel(lcd + o, v)
            qt.step(20 * 1000 * 1000)
            out.append((qt.readl(lcd + 0x1A4) & 0x20,
                        qt.read(wb2, 0x3000)))
    finally:
        qt.close()
    return out


def test_lcd300_async(qemu, machine, lcd, ram):
    """LCD300's write-back on its worker thread (nvt-lcd300 async=on, the
    default) writes the same bytes as in the vsync timer (async=off), and
    the frame end comes with each frame."""
    print('%s: LCD300 write-back off the big lock, the same bytes' % machine)
    a = lcd300_async_frames(qemu, machine, lcd, ram, [])
    b = lcd300_async_frames(qemu, machine, lcd, ram,
                            ['-global', 'nvt-lcd300.async=off'])
    check('async on and off: every frame\'s write-back (SDO1 4:2:2, the '
          'screen 4:2:0) byte-identical, frame end set',
          ([x == y for x, y in zip(a, b)], [x[0] for x in a]),
          ([True] * len(b), [0x20] * len(b)))
    check('the frames were written (most of the 0xAA fill gone) and '
          'differ as channel 1 moves', (a[0][1].count(0xAA) < 3000,
                                        a[0][1] != a[2][1]), (True, True))


def test_lcd310_writeback(qemu, machine, lcd, lcd2, ram, tmp):
    """LCD310's write-back (0x53C..0x568) as the vendor flcd300 and
    open_flcd300 program it: the desktop through SDO1 into a buffer at
    each frame end, 4:2:2 (U Y0 V Y1) or 4:2:0, placed in a larger
    buffer, cropped, or the screen itself; then the vendor's HD -> CVBS
    mirror: LCD210 showing that buffer"""
    print('%s: LCD310 write-back, mirrored on LCD210' % machine)
    mon = os.path.join(tmp, machine + '-wb.mon')
    qt = QTest(qemu, machine,
               ['-monitor', 'unix:%s,server=on,wait=off' % mon])
    na51103 = machine != 'nt98323'
    pl, wb, wb2 = ram + 0x1000000, ram + 0x1100000, ram + 0x1200000
    dw, dh = 64, 32
    try:
        # channel 0: a 64x32 4:2:0 picture whose samples all differ, its
        # chroma pairs Cr first as both chips hold them (crcb())
        Y = [[(x * 3 + y * 7) & 0xFF for x in range(dw)] for y in range(dh)]
        C = [[(x * 5 + y * 11 + 64) & 0xFF for x in range(dw)]
             for y in range(dh // 2)]
        qt.write(pl, bytes(v for r in Y for v in r))
        qt.write(pl + dw * dh, bytes(v for r in C for v in r))
        for o, v in [(0x004, dh << 16 | dw), (0x008, 16 << 4),
                     (0x00C, (128 << 4) << 16 | 128 << 4),
                     (0x010, pl), (0x014, pl + dw * dh),
                     (0x018, dh << 16 | dw), (0x02C, dh << 16 | dw),
                     (0x034, 1 << 31 | 9), (0x1E4, 0),
                     (0x808, 44 << 16 | dw), (0x810, 5 << 16 | dh),
                     (0x800, 0x00090083)]:
            qt.writel(lcd + o, v)
        # SDO1 half size into a 40x20 buffer at (4, 2), 4:2:2
        qt.write(wb, b'\xAA' * 40 * 20 * 2)
        regs = [(0x51C, 16 << 16 | 32), (0x540, 2 << 16 | 4),
                (0x544, 20 << 16 | 40), (0x548, wb), (0x53C, 1 | 16 << 8)]
        if na51103:
            regs += [(0x558, 0), (0x564, 40 * 2 // 4)]
        for o, v in regs:
            qt.writel(lcd + o, v)
        qt.writel(lcd + 0x1AC, 0xFF)
        qt.step(20 * 1000 * 1000)
        check('write-back: frame end (0x1A4 bit 5), no FIFO error (bit 6)',
              qt.readl(lcd + 0x1A4) & 0x60, 0x20)

        def uyvy_row(oy, x0, n, src):
            """the 4:2:2 bytes the picture's row oy holds from x0, n wide"""
            out = bytearray()
            for ox in range(x0, x0 + n):
                sx, sy = src(ox, oy)
                ux, uy = src(ox & ~1, oy)
                # U (even ox) is the pair's second byte, V its first
                out += bytes([C[uy // 2][(ux & ~1) + 1 - (ox & 1)],
                              Y[sy][sx]])
            return bytes(out)

        def half(ox, oy):
            return ox * 2, oy * 2
        check('4:2:2: picture row 0 at buffer row 2, from byte 8: the '
              'desktop at half size, U Y0 V Y1, exact samples',
              qt.read(wb + 2 * 80 + 8, 64), uyvy_row(0, 0, 32, half))
        check('picture row 15 (desktop row 30)',
              qt.read(wb + 17 * 80 + 8, 64), uyvy_row(15, 0, 32, half))
        check('the buffer around the picture is left alone',
              (qt.read(wb + 80, 80), qt.read(wb + 5 * 80, 8),
               qt.read(wb + 5 * 80 + 72, 8)),
              (b'\xAA' * 80, b'\xAA' * 8, b'\xAA' * 8))

        # channel 1 over it: ARGB1555 8x8 at (8, 4), the left half alpha 0,
        # the right half red: written back through BT.601
        argb = pl + 0x10000
        qt.write(argb, (struct.pack('<H', 0x7C00) * 4 +
                        struct.pack('<H', 0xFC00) * 4) * 8)
        for o, v in [(0x038, argb), (0x040, 8 << 16 | 8), (0x044, 0),
                     (0x04C, 0), (0x054, 8 << 16 | 8),
                     (0x05C, 1 << 31 | 1), (0x1E8, 4 << 16 | 8)]:
            qt.writel(lcd + o, v)
        qt.step(20 * 1000 * 1000)
        row = qt.read(wb + (2 + 3) * 80 + (4 + 4) * 2, 8)
        check('ARGB1555 over it: alpha 0 shows channel 0, red as BT.601 '
              '(Y 82, Cb 90, Cr 240)',
              (row[:4], row[4:]),
              (uyvy_row(3, 4, 2, half), bytes([90, 82, 240, 82])))
        qt.writel(lcd + 0x05C, 0)

        if na51103:
            # 4:2:0: Y at 0x548, CbCr at 0x550, line offsets in words
            qt.write(wb2, b'\xAA' * 40 * 20 * 2)
            for o, v in [(0x558, 1), (0x548, wb2), (0x550, wb2 + 0x1000),
                         (0x564, 10), (0x568, 10)]:
                qt.writel(lcd + o, v)
            qt.step(20 * 1000 * 1000)
            check('4:2:0: Y row 0 at (4, 2)', qt.read(wb2 + 2 * 40 + 4, 32),
                  bytes(Y[0][x * 2] for x in range(32)))
            check('chroma row 1 (buffer rows 2, 3) from the even pixels, '
                  'Cr first as channel 0\'s',
                  qt.read(wb2 + 0x1000 + 1 * 40 + 4, 32),
                  bytes(v for x in range(0, 32, 2)
                        for v in (C[0][x * 2], C[0][x * 2 + 1])))
            check('nothing past the picture\'s width on its rows',
                  qt.read(wb2 + 2 * 40 + 36, 4), b'\xAA' * 4)
            qt.writel(lcd + 0x558, 0)
            qt.writel(lcd + 0x548, wb)
            qt.writel(lcd + 0x564, 20)

        # the SDO1 crop (0x500 bit 5): x 16 width 32, y 8 height 16, 1:1
        qt.writel(lcd + 0x534, 32 << 16 | 16)
        qt.writel(lcd + 0x538, 16 << 16 | 8)
        qt.writel(lcd + 0x500, qt.readl(lcd + 0x500) | 1 << 5)
        qt.step(20 * 1000 * 1000)

        def crop(ox, oy):
            return 16 + ox, 8 + oy
        check('SDO1 crop (0x534 / 0x538): the desktop from (16, 8), 1:1',
              qt.read(wb + 2 * 80 + 8, 64), uyvy_row(0, 0, 32, crop))
        qt.writel(lcd + 0x500, qt.readl(lcd + 0x500) & ~(1 << 5))

        # the timing generator's picture (0x53C bit 4): the 64x32 screen,
        # cut to what fits from (4, 2): 36x18
        qt.writel(lcd + 0x53C, 1 | 1 << 4 | 16 << 8)
        qt.step(20 * 1000 * 1000)

        def full(ox, oy):
            return ox, oy
        check('source VTC (0x53C bit 4): the screen, cut to the buffer',
              qt.read(wb + 3 * 80 + 8, 72), uyvy_row(1, 0, 36, full))

        # timing generator off: no frames, nothing written
        qt.writel(lcd + 0x53C, 1 | 16 << 8)
        qt.write(wb, b'\x55' * 40 * 20 * 2)
        qt.writel(lcd + 0x800, 0x00090082)
        qt.step(40 * 1000 * 1000)
        check('timing generator off: nothing written',
              qt.read(wb + 2 * 80 + 8, 16), b'\x55' * 16)
        qt.writel(lcd + 0x800, 0x00090083)

        # a 4:2:2 channel (format 8): Cb Y0 Cr Y1 (the SDK's fmt_swap 0,
        # CbYCrY), written back 1:1 to the same bytes; with control bit 30
        # (fmt_swap) the plane is Y0 Cb Y1 Cr
        uyvy = bytes((x * 7 + y * 13 + 1) & 0xFF for y in range(dh)
                     for x in range(dw * 2))
        qt.write(pl, uyvy)
        qt.write(wb, b'\xAA' * dw * dh * 2)
        regs = [(0x034, 1 << 31 | 8), (0x024, 0), (0x51C, dh << 16 | dw),
                (0x540, 0), (0x544, dh << 16 | dw), (0x548, wb),
                (0x53C, 1 | 16 << 8)]
        if na51103:
            regs += [(0x558, 0), (0x564, dw * 2 // 4)]
        for o, v in regs:
            qt.writel(lcd + o, v)
        qt.step(20 * 1000 * 1000)
        check('4:2:2 channel (format 8) written back 1:1: the same bytes '
              '(Cb Y0 Cr Y1 both ways)', qt.read(wb, dw * dh * 2), uyvy)
        qt.writel(lcd + 0x034, 1 << 31 | 1 << 30 | 8)
        qt.step(20 * 1000 * 1000)
        swapped = bytes(uyvy[(i & ~3) + (1, 0, 3, 2)[i & 3]]
                        for i in range(len(uyvy)))
        check('control bit 30 (fmt_swap): the plane read as Y0 Cb Y1 Cr',
              qt.read(wb, dw * dh * 2), swapped)
        qt.write(pl, bytes([90, 81, 240, 81]) * (dw * dh // 2))  # red, swapped
        hd = os.path.join(tmp, machine + '-wb-422.ppm')
        size, px = screendump_ppm(mon, hd, dw * dh * 3)
        check('on the screen: Y0 Cb Y1 Cr bytes 90 81 240 81 are not red',
              tuple(px[0:3]) != yuv2rgb_601(81, 90, 240), True)
        qt.writel(lcd + 0x034, 1 << 31 | 8)
        size, px = screendump_ppm(mon, hd.replace('422', '422b'), dw * dh * 3)
        check('and as Cb Y0 Cr Y1 (bit 30 clear) they are',
              tuple(px[0:3]), yuv2rgb_601(81, 90, 240))
        qt.writel(lcd + 0x034, 1 << 31 | 9)
        qt.writel(lcd + 0x024, 0)

        # the mirror: four colour quadrants written back at 720x480 4:2:2,
        # LCD210 (NTSC BT.656) showing that buffer as image 0's UYVY
        quad = [(81, 90, 240), (145, 54, 34), (41, 240, 110), (235, 128, 128)]
        Yq = bytes(quad[(x >= 32) + 2 * (y >= 16)][0]
                   for y in range(dh) for x in range(dw))
        Cq = bytes(quad[(x >= 32) + 2 * (y >= 8)][2 - (x & 1)]   # Cr Cb
                   for y in range(dh // 2) for x in range(dw))
        qt.write(pl, Yq + Cq)
        regs = [(0x51C, 480 << 16 | 720), (0x540, 0),
                (0x544, 480 << 16 | 720), (0x548, wb2),
                (0x53C, 1 | 16 << 8)]
        if na51103:
            regs += [(0x564, 360), (0x568, 0)]
        for o, v in regs:
            qt.writel(lcd + o, v)
        qt.step(20 * 1000 * 1000)
        qt.writel(lcd2 + 0x018, wb2)
        qt.writel(lcd2 + 0x318, 8)                      # image 0 UYVY
        cvbs_mode(qt, lcd2, False)
        ppm = os.path.join(tmp, machine + '-wb-cvbs.ppm')
        w, h, pix = screendump_head(mon, ppm, 'lcd210')
        want = [yuv2rgb_601(*q) for q in quad]
        check('HD -> CVBS: LCD210 (720x480) shows the write-back: red, '
              'green, blue, white quadrants',
              (w, h, pix(100, 100), pix(600, 100), pix(100, 400),
               pix(600, 400)), (720, 480) + tuple(want))
        hd = os.path.join(tmp, machine + '-wb-hd.ppm')
        size, px = screendump_ppm(mon, hd, dw * dh * 3)
        check('the same quadrants on LCD310\'s own screen (64x32)',
              (size, tuple(px[(8 * dw + 8) * 3:(8 * dw + 8) * 3 + 3]),
               tuple(px[(24 * dw + 56) * 3:(24 * dw + 56) * 3 + 3])),
              (b'64 32', want[0], want[3]))
    finally:
        qt.close()


def test_osg_drawing(qt, osg, pic, name):
    """The OSG's graphics and mosaics (nvt-engine work=osg) as kdrv_osg
    programs them, by single fire: ARGB1555 with its two alpha steps and
    the colour key, ARGB8888's own alpha, a 4-bit palette picture, RGB to
    YCbCr through CST0..2; mosaics of 8x8 blocks on 4:2:0 and 4:2:2"""
    print('%s: OSG graphics and mosaics' % name)
    tw, th = 32, 16
    img = pic + 0x10000
    cst = (0x000F4B26, 0x0041D5EA, 0x00F5C941)

    def s8(v):
        return v - 256 if v & 0x80 else v

    def yuv(r, g, b):
        out = []
        for i, c in enumerate(cst):
            v = s8(c & 0xFF) * r + s8(c >> 8 & 0xFF) * g + \
                s8(c >> 16 & 0xFF) * b
            out.append(max(0, min(255, ((v + 64) >> 7) + (128 if i else 0))))
        return out

    def mix(pix, col, w):
        return (col * w + pix * (256 - w)) >> 8

    def fire(glb, regs):
        for o, v in regs + [(0x040, cst[0]), (0x044, cst[1]),
                            (0x048, cst[2]), (0x344, 0)]:
            qt.writel(osg + o, v)
        qt.writel(osg + 0x000, 0x60001 | 1 << 3 | glb)
        qt.step(5 * 1000 * 1000)
        ok = qt.readl(osg + 0x70) & 1
        qt.writel(osg + 0x70, 1)
        return ok

    def target(i420):
        qt.write(pic, bytes([0x10] * tw * th) + bytes([0x80] * (tw * th // 2))
                 if i420 else bytes([0x80, 0x10]) * tw * th)

    def graph(gtype, gw, gh, x, y, dsp1, glb=0, i420=True, extra=()):
        return fire(gtype << 26 | (1 << 13 if i420 else 0) | glb,
                    [(0x010, pic), (0x00C, th), (0x014, tw), (0x018, img),
                     (0x01C, gh << 16 | gw), (0x020, y << 16 | x),
                     (0x024, dsp1)] + list(extra))

    red, green = yuv(255, 0, 0), yuv(0, 255, 0)
    # ARGB1555 8x2 at (4, 2): red with A 0 (background step 0), red,
    # green, blue (the colour key: blue); foreground step 7 (opaque)
    target(True)
    qt.write(img, struct.pack('<8H', 0x7C00, 0x7C00, 0xFC00, 0xFC00,
                              0x83E0, 0x83E0, 0x801F, 0x801F) * 2)
    done = graph(0, 8, 2, 4, 2, 7 << 4, 1 << 23, extra=[(0x060, 0x0000FF)])
    check('OSG graphic ARGB1555: done; A 0 at background step 0 left '
          'alone, red and green opaque through CST, keyed blue left alone',
          (done, qt.read(pic + 2 * tw + 4, 8)),
          (1, bytes([0x10, 0x10, red[0], red[0], green[0], green[0],
                     0x10, 0x10])))
    check('its 4:2:0 chroma: each pair\'s even pixel, on the even line, '
          'Cr first', qt.read(pic + tw * th + tw + 4, 8),
          crcb(bytes([0x80, 0x80, red[1], red[2], green[1], green[2],
                      0x80, 0x80])))
    check('the odd line has no chroma row of its own (row 1 is lines 2, 3)',
          qt.read(pic + tw * th + 2 * tw + 4, 4), b'\x80' * 4)
    # background step 4 (half) for A 0, foreground 2 (a quarter) for A 1
    target(True)
    graph(0, 8, 2, 4, 2, 2 << 4 | 4)
    check('ARGB1555: A 0 at the background step (4/8), A 1 at the '
          'foreground one (2/8)', qt.read(pic + 2 * tw + 4, 4),
          bytes([mix(0x10, red[0], 128)] * 2 + [mix(0x10, red[0], 64)] * 2))
    # ARGB8888: its own alpha (0x80: 129/256); alpha 0 untouched
    target(True)
    qt.write(img, struct.pack('<4I', 0x80FF0000, 0xFFFF0000, 0x00FF0000,
                              0xFF00FF00))
    graph(1, 4, 1, 8, 4, 0)
    check('ARGB8888: alpha 0x80 half, 0xFF opaque, 0 left alone',
          qt.read(pic + 4 * tw + 8, 4),
          bytes([mix(0x10, red[0], 129), red[0], 0x10, green[0]]))
    # 4 bits a pixel, the low nibble first, through PAL0..15 (B G R A):
    # entry 0 transparent, 1 white, 2 red
    target(True)
    qt.write(img, bytes([0x10, 0x02, 0x21, 0x00]))
    graph(4, 8, 1, 0, 6, 0, extra=[(0x300, 0), (0x304, 0xFFFFFFFF),
                                   (0x308, 0xFFFF0000)])
    white = yuv(255, 255, 255)
    check('4-bit palette: low nibble first, entry 0 transparent',
          qt.read(pic + 6 * tw, 8),
          bytes([0x10, white[0], red[0], 0x10, white[0], red[0], 0x10,
                 0x10]))
    # a 4:2:2 target (Cb Y0 Cr Y1): an opaque red ARGB1555 pair
    target(False)
    qt.write(img, struct.pack('<2H', 0xFC00, 0xFC00))
    graph(0, 2, 1, 2, 1, 7 << 4, i420=False)
    check('4:2:2 target: Cb Y0 Cr Y1 of the pair',
          qt.read(pic + (tw + 2) * 2, 4),
          bytes([red[1], red[0], red[2], red[0]]))
    # an SCE target (GLB bit 11): drawn through the nvt-sce.h stand-in the
    # capture, VPEs and encoders keep SCE pictures in (lines at
    # sce_pitch(tw), each kept in sce_line(tw) bytes, the CbCr th on): the
    # rows read back as the plain rows drawn, packed and stretched again
    sp = sce_pitch(tw)
    qt.write(pic, sce_picture(bytes([0x10] * tw * th) +
                              bytes([0x80] * (tw * th // 2)), tw, th, 0x55))
    qt.write(img, struct.pack('<4H', 0xFC00, 0xFC00, 0xFC00, 0xFC00))
    graph(0, 2, 2, 4, 2, 7 << 4, 1 << 11)
    py = bytearray([0x10] * tw)
    py[4:6] = bytes([red[0]] * 2)
    pc = bytearray([0x80] * tw)
    pc[4:6] = crcb(bytes(red[1:3]))
    yl = qt.read(pic + 2 * sp, sce_line(tw))
    cl = qt.read(pic + sp * th + sp, sce_line(tw))
    check('SCE 4:2:0 target: the row drawn into the stand-in (pixels 4, 5 '
          'and the pair of 4 red)', (yl, cl),
          (sce_pack(bytes(py)), sce_pack(bytes(pc), True)))
    check('SCE 4:2:0 target: read back, the red at 4..5',
          (sce_unpack(yl, tw)[4:6], sce_unpack(cl, tw, True)[4:6]),
          (bytes([red[0]] * 2), crcb(bytes(red[1:3]))))
    check('SCE 4:2:0 target: nothing past the stand-in\'s line',
          qt.read(pic + 2 * sp + sce_line(tw), sp - sce_line(tw)),
          b'\x55' * (sp - sce_line(tw)))

    # mosaic: 8x8 blocks from (8, 0), 16x8, on a 4:2:0 ramp
    Y = [(x + 16 * y) & 0xFF for y in range(th) for x in range(tw)]
    C = [(x * 3 + y * 5) & 0xFF for y in range(th // 2) for x in range(tw)]
    qt.write(pic, bytes(Y + C))
    done = fire(2 << 7 | 1 << 13,
                [(0x010, pic), (0x00C, th), (0x014, tw),
                 (0x01C, 8 << 16 | 16), (0x020, 8), (0x024, 7 << 4)])

    def avg(v):
        return (sum(v) + len(v) // 2) // len(v)
    by = [avg([Y[y * tw + x] for y in range(8) for x in range(b, b + 8)])
          for b in (8, 16)]
    cb = [avg([C[y * tw + x] for y in range(4) for x in range(b, b + 8, 2)])
          for b in (8, 16)]
    cr = [avg([C[y * tw + x + 1] for y in range(4)
               for x in range(b, b + 8, 2)]) for b in (8, 16)]
    check('OSG mosaic 8x8 (4:2:0): done; each block its Y average',
          (done, qt.read(pic + 3 * tw + 6, 20)),
          (1, bytes(Y[3 * tw + 6:3 * tw + 8]) + bytes([by[0]] * 8) +
           bytes([by[1]] * 8) + bytes(Y[3 * tw + 24:3 * tw + 26])))
    check('and its Cb / Cr averages', qt.read(pic + tw * th + tw + 8, 16),
          bytes([cb[0], cr[0]] * 4 + [cb[1], cr[1]] * 4))
    check('below the window: untouched', qt.read(pic + 8 * tw + 8, 4),
          bytes(Y[8 * tw + 8:8 * tw + 12]))
    # 16x16 blocks at half alpha on 4:2:2, the window 12x4 (a part block)
    P = bytes((x * 7 + y * 3) & 0xFF for y in range(th) for x in range(tw * 2))
    qt.write(pic, P)
    fire(2 << 7, [(0x010, pic), (0x00C, th), (0x014, tw),
                  (0x01C, 4 << 16 | 12), (0x020, 2 << 16 | 4),
                  (0x024, 4 << 4 | 1 << 20)])
    ys = [P[y * tw * 2 + (x & ~1) * 2 + (3 if x & 1 else 1)]
          for y in range(2, 6) for x in range(4, 16)]
    cbs = [P[y * tw * 2 + x * 2] for y in range(2, 6) for x in range(4, 16, 2)]
    crs = [P[y * tw * 2 + x * 2 + 2] for y in range(2, 6)
           for x in range(4, 16, 2)]
    a = avg(ys)
    got = qt.read(pic + 3 * tw * 2 + 4 * 2, 4)
    o = 3 * tw * 2 + 4 * 2
    check('mosaic 16x16 at alpha 4/8 on 4:2:2, a block cut by the window: '
          'its samples\' average, half over each',
          got, bytes([(avg(cbs) * 4 + P[o] * 4) // 8,
                      (a * 4 + P[o + 1] * 4) // 8,
                      (avg(crs) * 4 + P[o + 2] * 4) // 8,
                      (a * 4 + P[o + 3] * 4) // 8]))


def mb422_untile(mb, w, h):
    """packed 4:2:2 (Cb Y0 Cr Y1) from YUV422 MB: tiles of 16x16 pixels,
    32 bytes by 16 rows (512), raster order (nvt-engine's PIC_MB)"""
    out = bytearray(w * h * 2)
    for ty in range(h // 16):
        for tx in range(w // 16):
            for r in range(16):
                o = (ty * 16 + r) * w * 2 + tx * 32
                out[o:o + 32] = mb[ty * w * 32 + tx * 512 + r * 32:][:32]
    return bytes(out)


def mb422_tile(raw, w, h):
    """YUV422 MB from packed 4:2:2 (mb422_untile's inverse)"""
    out = bytearray(len(raw))
    for ty in range(h // 16):
        for tx in range(w // 16):
            for r in range(16):
                o = (ty * 16 + r) * w * 2 + tx * 32
                out[ty * w * 32 + tx * 512 + r * 32:
                    ty * w * 32 + tx * 512 + r * 32 + 32] = raw[o:o + 32]
    return bytes(out)


def test_osg_mb(qt, osg, pic, name, ll_hi):
    """The OSG on macroblock-scan targets (GLB [15:14], nvt-engine's
    PIC_MB: YUV420 MB as NA51068's JPEG source, YUV422 MB as packed
    tiles) and the rotation pass (list command 0x3, GLB [4] single fire):
    a graphic turned 90 / 270 degrees through the ROT work buffer"""
    print('%s: OSG on MB targets, the rotation pass' % name)
    tw, th = 32, 32
    img, wb, ll = pic + 0x10000, pic + 0x20000, pic + 0x30000
    raw = pic + 0x40000
    cst = (0x000F4B26, 0x0041D5EA, 0x00F5C941)
    rnd = random.Random(31)
    base = bytes(rnd.randrange(256) for _ in range(tw * th * 3 // 2))
    base422 = bytes(rnd.randrange(256) for _ in range(tw * th * 2))

    def fire(glb, regs, rot_pass=False):
        for o, v in regs + [(0x040, cst[0]), (0x044, cst[1]),
                            (0x048, cst[2])]:
            qt.writel(osg + o, v)
        if rot_pass:
            qt.writel(osg + 0x000, 0x60001 | 1 << 3 | 1 << 4 | glb)
            qt.step(5 * 1000 * 1000)
            qt.writel(osg + 0x70, 1)
        qt.writel(osg + 0x000, 0x60001 | 1 << 3 | glb)
        qt.step(5 * 1000 * 1000)
        ok = qt.readl(osg + 0x70) & 1
        qt.writel(osg + 0x70, 1)
        return ok

    def both(glb, regs, i420=True):
        """the job on a raster target and on an MB one: (raster, MB
        untiled)"""
        f = 1 << 13 if i420 else 0
        n = tw * th * 3 // 2 if i420 else tw * th * 2
        qt.write(raw, base if i420 else base422)
        fire(glb | f, [(0x010, raw), (0x00C, th), (0x014, tw)] + regs)
        a = qt.read(raw, n)
        qt.write(pic, mb_tile(base, tw, th) if i420 else
                 mb422_tile(base422, tw, th))
        fire(glb | f | 1 << 14, [(0x010, pic), (0x00C, th), (0x014, tw)] +
             regs)
        b = qt.read(pic, n)
        return a, mb_untile(b, tw, th) if i420 else mb422_untile(b, tw, th)

    a, b = both(1 << 7, [(0x01C, 6 << 16 | 20), (0x020, 9 << 16 | 6),
                         (0x028, 0x50A060B0), (0x024, 5 << 4)])
    check('OSG MB target (GLB [15:14] 1): a mask across tiles is the raster '
          'mask in YUV420 MB (luma 16x16, CbCr 16x8 tiles)',
          (b == a, a != base), (True, True))
    a, b = both(1 << 7, [(0x01C, 6 << 16 | 20), (0x020, 9 << 16 | 6),
                         (0x028, 0x50A060B0), (0x024, 7 << 4 | 1 << 16)],
                i420=False)
    check('a hollow mask on a YUV422 MB target (packed pairs in 16x16-pixel '
          'tiles of 512 bytes): the raster one, tiled',
          (b == a, a != base422), (True, True))
    a, b = both(2 << 7, [(0x01C, 16 << 16 | 24), (0x020, 8 << 16 | 4),
                         (0x024, 7 << 4)])
    check('a mosaic (8x8 blocks) on YUV420 MB: the raster mosaic, tiled',
          (b == a, a != base), (True, True))
    gw, gh = 6, 4
    gpix = [0xFF000000 | rnd.randrange(1 << 24) for _ in range(gw * gh)]
    gpix[3] = 0x00123456                    # a transparent pixel
    qt.write(img, struct.pack('<%dI' % (gw * gh), *gpix))
    a, b = both(1 << 26, [(0x018, img), (0x01C, gh << 16 | gw),
                          (0x020, 10 << 16 | 12), (0x024, 7 << 4)])
    check('an ARGB8888 graphic on YUV420 MB (no rotation): the raster one, '
          'tiled', (b == a, a != base), (True, True))

    # turned graphics: ROT_MODE 3 (90 degrees clockwise) and 2 (270), by
    # a list (writes, 0x3 the rotation pass, 0x2 the blend, the end)
    def turned(rot):
        """the graphic turned: (w, h, pixels) as drawn"""
        out = []
        for v in range(gw):
            for u in range(gh):
                x, y = (v, gh - 1 - u) if rot == 3 else (gw - 1 - v, u)
                out.append(gpix[y * gw + x])
        return gh, gw, out

    def ow(o, v):
        return struct.pack('<II', v, 0x8000F000 | o)
    for rot, deg in ((3, '90 (clockwise)'), (2, '270')):
        dw, dh, tp = turned(rot)
        # the reference: the host-turned graphic drawn unturned on raster
        qt.write(img + 0x1000, struct.pack('<%dI' % (dw * dh), *tp))
        qt.write(raw, base)
        fire(1 << 26 | 1 << 13, [(0x010, raw), (0x00C, th), (0x014, tw),
                                 (0x018, img + 0x1000),
                                 (0x01C, dh << 16 | dw),
                                 (0x020, 6 << 16 | 20), (0x024, 7 << 4)])
        want = qt.read(raw, tw * th * 3 // 2)
        qt.write(pic, mb_tile(base, tw, th))
        qt.write(wb, b'\xEE' * 1024)
        glb = 0x50003 | 1 << 26 | 1 << 13 | rot << 14
        lst = (ow(0x000, glb) + ow(0x010, pic) + ow(0x00C, th) +
               ow(0x014, tw) + ow(0x018, img) + ow(0x01C, gh << 16 | gw) +
               ow(0x020, 6 << 16 | 20) + ow(0x024, 7 << 4) +
               ow(0x040, cst[0]) + ow(0x044, cst[1]) + ow(0x048, cst[2]) +
               ow(0x050, wb) + struct.pack('<II', 0, 0x30000000) +
               struct.pack('<II', 0, 0x20000000) + struct.pack('<II', 0, 0))
        qt.write(ll, lst)
        if ll_hi:
            qt.writel(osg + ll_hi, 0)
        qt.writel(osg + 0x030, ll)
        qt.step(5 * 1000 * 1000)
        qt.writel(osg + 0x70, 1)
        got = mb_untile(qt.read(pic, tw * th * 3 // 2), tw, th)
        blk = struct.unpack('<%dI' % (16 * dh), qt.read(wb, 4 * 16 * dh))
        check('OSG ROT_MODE %d: the rotation pass (0x3) writes the graphic '
              'turned %s into ROT (16x16 blocks, ARGB8888 4 bytes)' %
              (rot, deg), [blk[v * 16 + u] for v in range(dh)
                           for u in range(dw)], tp)
        check('and the blend draws it from there on the MB target: the '
              'host-turned graphic, %dx%d' % (dw, dh), got, want)
    # single fire: GLB [4] + FIRE the rotation pass, FIRE the blend
    qt.write(pic, mb_tile(base, tw, th))
    qt.write(wb, b'\xEE' * 1024)
    fire(1 << 26 | 1 << 13 | 3 << 14,
         [(0x010, pic), (0x00C, th), (0x014, tw), (0x018, img),
          (0x01C, gh << 16 | gw), (0x020, 6 << 16 | 20), (0x024, 7 << 4),
          (0x050, wb)], rot_pass=True)
    dw, dh, tp = turned(3)
    qt.write(img + 0x1000, struct.pack('<%dI' % (dw * dh), *tp))
    qt.write(raw, base)
    fire(1 << 26 | 1 << 13, [(0x010, raw), (0x00C, th), (0x014, tw),
                             (0x018, img + 0x1000), (0x01C, dh << 16 | dw),
                             (0x020, 6 << 16 | 20), (0x024, 7 << 4)])
    check('OSG single fire: GLB [4] + FIRE (the rotation pass), then FIRE '
          '(the blend): the turned graphic',
          mb_untile(qt.read(pic, tw * th * 3 // 2), tw, th),
          qt.read(raw, tw * th * 3 // 2))
    # a palette graphic keeps its indexes in the buffer, a byte each
    qt.write(img, bytes([0x21, 0x03]))          # 4 x 1, 4 bits: 1 2 3 0
    qt.write(pic, mb_tile(base, tw, th))
    qt.write(wb, b'\xEE' * 64)
    fire(4 << 26 | 1 << 13 | 2 << 14,
         [(0x010, pic), (0x00C, th), (0x014, tw), (0x018, img),
          (0x01C, 1 << 16 | 4), (0x020, 0 << 16 | 0), (0x024, 0),
          (0x300, 0), (0x304, 0xFFFFFFFF), (0x308, 0xFFFF0000),
          (0x30C, 0xFF00FF00), (0x050, wb)], rot_pass=True)
    check('OSG ROT_MODE 2, a 4-bit palette graphic 4x1: the buffer holds '
          'its indexes turned 270 (a column, bottom to top)',
          [qt.read(wb + 16 * v, 1)[0] for v in range(4)], [0, 3, 2, 1])


def test_nt98323_dec(qemu):
    """NA51068's H.26x decoder (h26xdec.ko 0x00102b00): NA51103's block in a
    16 KiB window at 0xFCB00000, SPI 27.  An H.264 job's interrupt follows
    the core's flags (0x103C & 0x1038), not 0x184C; an H.265 job's, the BIN
    stage's 0x28DC."""
    print('nt98323: H.26x decoder')
    qt = QTest(qemu, 'nt98323', [])
    try:
        ll = 0x01000000

        def cmd(op, off, val):
            return struct.pack('<II', (op << 28) | off, val)
        check('the window ends at 16 KiB', qt.readl(NA51068_DEC + 0x4000), 0)
        lst = (cmd(0xC, 0, ll + 8) +
               cmd(0, 0x1800, 2) +                   # H.264
               cmd(0, 0x103C, 0x1F) +                # clear the flags
               cmd(0, 0x1038, 7) +                   # interrupt enable
               cmd(0, 0x1040, 0x02000000) +          # picture Y
               cmd(0, 0x1000, 2) +                   # decode
               cmd(0xC, 0, 0xFFFFFFF0))
        qt.write(ll, lst)
        qt.writel(NA51068_DEC + 0x1848, 1)           # the driver clears it first
        qt.writel(NA51068_DEC + 0x3004, ll)
        qt.writel(NA51068_DEC + 0x3000, 2)
        check('not raised before the job is done', na51068_pending(qt, 27),
              False)
        qt.step(5 * 1000 * 1000)
        check('the list ran to its end', qt.readl(NA51068_DEC + 0x301C),
              0xFFFFFFF0)
        check('decode done in 0x103C', qt.readl(NA51068_DEC + 0x103C), 1)
        check('SPI 27 raised', na51068_pending(qt, 27), True)
        qt.writel(NA51068_DEC + 0x103C, 1)
        check('taken by clearing 0x103C (0x184C not acknowledged)',
              (na51068_pending(qt, 27), qt.readl(NA51068_DEC + 0x184C) & 1),
              (False, 1))
        # H.265, the FIFO flow: AD's interrupt off, BIN's on
        lst = (cmd(0xC, 0, ll + 8) +
               cmd(0, 0x1800, 0) +
               cmd(0, 0x20DC, 0) +
               cmd(0, 0x28DC, 1) +
               cmd(0, 0x28B8, 0x02000000) +
               cmd(0, 0x2000, 0xE) +
               cmd(0, 0x2800, 6) +
               cmd(0xC, 0, 0xFFFFFFF0))
        qt.write(ll, lst)
        qt.writel(NA51068_DEC + 0x3000, 2)
        qt.step(5 * 1000 * 1000)
        check('H.265: SPI 27 raised through 0x28DC', na51068_pending(qt, 27),
              True)
        qt.writel(NA51068_DEC + 0x28DC, 0)
        check('and dropped with it', na51068_pending(qt, 27), False)
    finally:
        qt.close()



def fake_ipcam():
    """qemu-boot/fake-ipcam.py: its synthetic H.264 (H264Pattern)."""
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(
        __file__)), '../../qemu-boot'))
    import importlib
    sys.dont_write_bytecode = True
    return importlib.import_module('fake-ipcam')


def qemu_log(qt):
    """What QEMU logged so far (-d guest_errors goes to its stderr)."""
    return open(os.path.join(qt.dir, 'qemu.err')).read()


def test_h26xdec_check_h264(qemu, machine, dec):
    """The decoder checks an H.264 job's register image against its access
    unit (nvt-h26xdec-check.c): the picture size, sequence and picture
    words, the POC, the reference table and list against the stream's
    decoded pictures.  A wrong word ends the job with 0x103C bit 2 (error)
    instead of done and 0x1098 = 0x80000000 | the offset."""
    print('%s: H.264 register image checked against the bitstream'
          % machine)
    qt = QTest(qemu, machine, ['-d', 'guest_errors'])
    cam = fake_ipcam()
    ll, desc, bs, tbl, lst = (0x01000000, 0x01010000, 0x01020000,
                              0x01030000, 0x01031000)
    frames = [0x01100000 + 0x10000 * i for i in range(8)]

    def cmd(op, off, val):
        return struct.pack('<II', (op << 28) | off, val)

    def job(au, out, poc, refs=(), muts=(), old_poc=False, bad_poc=False):
        """One picture as the vendor h26xdec programs it: out the buffer
        index, refs the table entries (buffer index, poc) list 0 names in
        order; an entry's POC word is top | bottom << 16 (old_poc: top and
        bottom in words 0 and 1, as open_h26xdec writes them before its
        fix; bad_poc: POC + 1 in both layouts)."""
        y = frames[out]
        qt.write(bs, au)
        qt.write(desc, struct.pack('<III', 1, bs, len(au)))
        ents = [(frames[r], p) for r, p in refs] or [(y, poc)]
        t = b''
        for i in range(16):
            a, p = ents[min(i, len(ents) - 1)]
            q = p + 1 if bad_poc else p
            w0, w1 = ((q, q) if old_poc else
                      (q // 2, q & 0xFFFF | q << 16))
            t += struct.pack('<5I', w0, w1, a >> 3, (a + 64 * 48) >> 3,
                             (a + 0x8000) >> 3)
        qt.write(tbl, t)
        qt.write(lst, bytes(range(len(refs))) + bytes(0x6C - len(refs)))
        regs = {0x1004: 3 << 4 | 2 << 20, 0x1008: 64 << 16 | 64,
                0x100C: 0xA009, 0x1010: 0x20, 0x1014: 0, 0x101C: poc,
                0x1020: poc, 0x1024: tbl, 0x1028: lst, 0x102C: desc,
                0x1030: len(au), 0x1040: y, 0x1044: y + 64 * 48,
                0x1048: y + 0x8000, 0x180C: 0}
        regs.update(muts)
        qt.write(ll, cmd(0xC, 0, ll + 8) +
                 b''.join(cmd(0, o, v) for o, v in regs.items()) +
                 cmd(0, 0x103C, 0xFF) + cmd(0, 0x1000, 2) +
                 cmd(0xC, 0, 0xFFFFFFF0))
        qt.writel(dec + 0x3004, ll)
        qt.writel(dec + 0x3000, 2)
        qt.step(5 * 1000 * 1000)
        r = (qt.readl(dec + 0x103C) & 0x1F, qt.readl(dec + 0x1098))
        qt.writel(dec + 0x103C, 0x1F)
        qt.writel(dec + 0x1848, 1)
        return r

    try:
        gen = cam.H264Pattern(64, 48)
        idr, p1, p2 = (gen.picture()[0] for _ in range(3))
        ok = (1, 0)
        check('an IDR whose words match its SPS / PPS: done',
              job(idr, 0, 0), ok)
        if h26xdec_decodes(qemu):
            # the yellow bar (x 8..15; U 16, V 146) above the counter: its
            # chroma pair Cr first, as the chip's YUV420 (crcb())
            check('the IDR\'s picture: the yellow bar\'s chroma pair, V U',
                  qt.read(frames[0] + 64 * 48 + 64 + 8, 2),
                  crcb(bytes([16, 146])))
        check('a P picture naming the IDR (POC 2, frame_num 1): done',
              job(p1, 1, 2, [(0, 0)]), ok)
        check('the next P with POC 6 (the stream says 4): an error, 0x1098 '
              'names 0x101C', job(p2, 2, 6, [(1, 2)]),
              (4, 0x80000000 | 0x101C))
        check('and it is logged', 'top field order count: 0x6, the '
              'bitstream gives 0x4' in qemu_log(qt), True)
        check('a new IDR (a stream of its own) is fine again',
              job(idr, 3, 0), ok)
        check('its P naming a picture the stream never decoded (the table '
              'entry at another buffer)', job(p1, 4, 2, [(5, 0)]),
              (4, 0x80000000 | 0x1028))
        job(idr, 3, 0)
        check('a P written over the buffer of its own reference',
              job(p1, 3, 2, [(3, 0)]), (4, 0x80000000 | 0x1040))
        check('an IDR with the width 5 MBs (the SPS says 4)',
              job(idr, 0, 0, muts={0x1004: 4 << 4 | 2 << 20}),
              (4, 0x80000000 | 0x1004))
        check('an IDR with POC type 0 in the sequence word (the SPS: 2)',
              job(idr, 0, 0, muts={0x100C: 0xA001}),
              (4, 0x80000000 | 0x100C))
        check('an IDR with CABAC on in the picture word (the PPS: CAVLC)',
              job(idr, 0, 0, muts={0x1010: 0x21}),
              (4, 0x80000000 | 0x1010))
        check('an IDR whose descriptor length 0x1030 is not its pieces\'',
              job(idr, 0, 0, muts={0x1030: len(idr) + 4}),
              (4, 0x80000000 | 0x1030))
        check('the stream goes on from the last good IDR: its P is done',
              job(p1, 1, 2, [(0, 0)]), ok)
        check('the next P naming it with the POC word: done',
              job(p2, 2, 4, [(1, 2)]), ok)
        job(idr, 3, 0)
        job(p1, 4, 2, [(3, 0)])
        check('the same P with the POCs in words 0 / 1 (open_h26xdec\'s '
              'layout before its fix): done',
              job(p2, 5, 4, [(4, 2)], old_poc=True), ok)
        job(idr, 0, 0)
        job(p1, 1, 2, [(0, 0)])
        check('the same P with a wrong POC in the POC word: an error, '
              '0x1098 names 0x1024',
              job(p2, 2, 4, [(1, 2)], bad_poc=True),
              (4, 0x80000000 | 0x1024))
        job(idr, 3, 0)
        job(p1, 4, 2, [(3, 0)])
        check('the same P with a wrong POC in words 0 / 1: an error, '
              '0x1098 names 0x1024',
              job(p2, 5, 4, [(4, 2)], old_poc=True, bad_poc=True),
              (4, 0x80000000 | 0x1024))
    finally:
        qt.close()



def test_nt98332_dec_sub(qemu):
    """NA51103's reduced copy (0x1894..0x18A0) as h26xdec.ko programs it:
    the ratio code in [11:8] (0 1/4, 1 1/2), bit 12 compressed (the
    nvt-sce.h stand-in the VPE reads as its source format 3), Y / UV at
    0x1898 / 0x189C, line offsets in 0x18A0."""
    print('nt98332: the decoder\'s reduced copy')
    if not h26xdec_decodes(qemu):
        print('  skipped: built without libavcodec')
        return
    qt = QTest(qemu, 'nt98332', ['-d', 'guest_errors',
                                 '-global', 'nvt-h26xdec.check=off'])
    dec = NA51103_DEC
    ll, desc, bs, pic, sub = (0x01000000, 0x01010000, 0x01020000,
                              0x01100000, 0x01200000)
    suv = sub + 0x8000
    idr = fake_ipcam().H264Pattern(64, 48).picture()[0]

    def cmd(op, off, val):
        return struct.pack('<II', (op << 28) | off, val)

    def job(ctrl, stride):
        qt.write(sub, b'\xEE' * 0x10000)
        qt.write(bs, idr)
        qt.write(desc, struct.pack('<III', 1, bs, len(idr)))
        regs = {0x1004: 3 << 4 | 2 << 20, 0x1008: 64 << 16 | 64,
                0x102C: desc, 0x1030: len(idr), 0x1040: pic,
                0x1044: pic + 64 * 48, 0x1894: ctrl, 0x1898: sub,
                0x189C: suv, 0x18A0: stride}
        qt.write(ll, cmd(0xC, 0, ll + 8) +
                 b''.join(cmd(0, o, v) for o, v in regs.items()) +
                 cmd(0, 0x103C, 0xFF) + cmd(0, 0x1000, 2) +
                 cmd(0xC, 0, 0xFFFFFFF0))
        qt.writel(dec + 0x3004, ll)
        qt.writel(dec + 0x3000, 2)
        qt.step(5 * 1000 * 1000)
        qt.writel(dec + 0x103C, 0x1F)
        qt.writel(dec + 0x1848, 1)

    def pack(row, units, b):
        """nvt-sce.h: stand-in unit i holds plain unit ceil(i * W / N)."""
        w = len(row) // b
        return b''.join(row[min(-(-i * w // units), w - 1) * b:][:b]
                        for i in range(units))

    try:
        job(0x101, 48)
        y = qt.read(pic, 64 * 48)
        c = qt.read(pic + 64 * 48, 64 * 24)
        half = [bytes(y[128 * r + 2 * x] for x in range(32))
                for r in range(24)]
        chalf = [b''.join(c[128 * r + 4 * x:][:2] for x in range(16))
                 for r in range(12)]
        check('1/2 (0x101): 32x24 of the 64x48 picture at the line offset '
              '0x18A0 gives, nothing past its width',
              b''.join(qt.read(sub + 48 * r, 48) for r in range(24)),
              b''.join(h + b'\xEE' * 16 for h in half))
        check('its UV at 0x189C, 12 rows of 16 pairs',
              b''.join(qt.read(suv + 48 * r, 32) for r in range(12)),
              b''.join(chalf))
        check('and no 25th row', qt.read(sub + 48 * 24, 48), b'\xEE' * 48)
        job(0x1101, 32)
        check('compressed (bit 12): each row the 24-byte stand-in of '
              'nvt_sce_line(32), line offset 32',
              b''.join(qt.read(sub + 32 * r, 32) for r in range(24)),
              b''.join(pack(h, 24, 1) + b'\xEE' * 8 for h in half))
        check('its UV rows the stand-in of 16 pairs in 12, at 0x189C',
              b''.join(qt.read(suv + 32 * r, 32) for r in range(12)),
              b''.join(pack(h, 12, 2) + b'\xEE' * 8 for h in chalf))
        job(0x001, 32)
        check('1/4 (code 0): 16x12',
              qt.read(sub, 17) + qt.read(sub + 32 * 11, 1) +
              qt.read(sub + 32 * 12, 1),
              bytes(y[4 * x] for x in range(16)) + b'\xEE' +
              bytes([y[64 * 44]]) + b'\xEE')
        job(0x101, 16)
        check('a line offset short of the copy\'s width: nothing written',
              qt.read(sub, 32), b'\xEE' * 32)
        check('and it is logged', 'line offsets 16 / 16, short of 32'
              in qemu_log(qt), True)
    finally:
        qt.close()


class Rbsp:
    """Exp-Golomb reader over a NAL unit's payload (emulation removed)."""

    def __init__(self, data):
        out, z = bytearray(), 0
        for b in data:
            if z >= 2 and b == 3:
                z = 0
                continue
            z = z + 1 if b == 0 else 0
            out.append(b)
        self.d, self.p = bytes(out), 0

    def u(self, n):
        v = 0
        for _ in range(n):
            v = v << 1 | (self.d[self.p >> 3] >> (7 - (self.p & 7)) & 1)
            self.p += 1
        return v

    def ue(self):
        z = 0
        while not self.u(1):
            z += 1
        return (1 << z) - 1 + self.u(z)

    def se(self):
        k = self.ue()
        return (k + 1) // 2 if k & 1 else -(k // 2)


def hevc_nals(au):
    """(type, payload after the 2-byte header) of each NAL unit."""
    out, i = [], 0
    while True:
        i = au.find(b'\x00\x00\x01', i)
        if i < 0:
            return out
        j = au.find(b'\x00\x00\x01', i + 3)
        j = len(au) if j < 0 else j
        out.append(((au[i + 3] >> 1) & 0x3F, au[i + 5:j]))
        i += 3


def hevc_st_rps(r, idx, sets):
    """st_ref_pic_set(idx) of an SPS: its delta POCs (negative, positive)."""
    if idx and r.u(1):                  # inter_ref_pic_set_prediction
        ref = sets[idx - 1]
        sign, absd = r.u(1), r.ue() + 1
        drps = -absd if sign else absd
        deltas = ref[0] + ref[1]
        out = []
        for j in range(len(deltas) + 1):
            used = r.u(1)
            use = used or r.u(1)
            d = (deltas[j] if j < len(deltas) else 0) + drps
            if use and d:
                out.append(d)
        return (sorted([d for d in out if d < 0], reverse=True),
                sorted(d for d in out if d > 0))
    nn, np_ = r.ue(), r.ue()
    neg, pos, poc = [], [], 0
    for _ in range(nn):
        poc -= r.ue() + 1
        neg.append(poc)
        r.u(1)
    poc = 0
    for _ in range(np_):
        poc += r.ue() + 1
        pos.append(poc)
        r.u(1)
    return neg, pos


def hevc_intra_words(au):
    """The register image words of an H.265 IDR (no references, no tiles,
    no scaling lists): x265's SPS / PPS parsed as nvt-h26xdec-check.c's
    reading of docs/h26xdec-h265.md says."""
    sps = pps = None
    for t, d in hevc_nals(au):
        if t == 33:
            sps = Rbsp(d)
        elif t == 34:
            pps = Rbsp(d)
    r = sps
    r.u(4)
    maxsub = r.u(3)
    r.u(1)
    r.u(8 + 32 + 4 + 32 + 12 + 8)
    assert maxsub == 0
    r.ue()
    assert r.ue() == 1                  # 4:2:0
    w, h = r.ue(), r.ue()
    if r.u(1):
        [r.ue() for _ in range(4)]
    r.ue()
    r.ue()
    mpl = r.ue()
    r.u(1)                              # sub-layer ordering: one layer
    r.ue(), r.ue(), r.ue()
    min_cb, diff_cb, min_tb, diff_tb = r.ue(), r.ue(), r.ue(), r.ue()
    dinter, dintra = r.ue(), r.ue()
    assert not r.u(1)                   # no scaling lists
    amp, sao, pcm = r.u(1), r.u(1), r.u(1)
    assert not pcm
    nst = r.ue()
    sets = []
    for i in range(nst):
        sets.append(hevc_st_rps(r, i, sets))
    ltp = r.u(1)
    nlt = 0
    if ltp:
        nlt = r.ue()
        for _ in range(nlt):
            r.u(mpl + 4)
            r.u(1)
    tmvp, sis = r.u(1), r.u(1)
    q = pps
    q.ue()
    q.ue()
    dep, outf, extra = q.u(1), q.u(1), q.u(3)
    sdh, cabi = q.u(1), q.u(1)
    l0, l1, qp = q.ue(), q.ue(), q.se()
    cip, tskip, cuqp = q.u(1), q.u(1), q.u(1)
    cudepth = q.ue() if cuqp else 0
    cb, cr = q.se(), q.se()
    slcqo, wp, wbp, tqb, tiles, wpp = (q.u(1) for _ in range(6))
    assert not tiles
    lfs = q.u(1)
    dfc = q.u(1)
    dfo = dfd = beta = tc = 0
    if dfc:
        dfo, dfd = q.u(1), q.u(1)
        if not dfd:
            beta, tc = q.se(), q.se()
    log2ctb = min_cb + 3 + diff_cb
    ctb = 1 << log2ctb
    pic = ((w + ctb - 1) // ctb) * ((h + ctb - 1) // ctb)
    return {0x004: w | h << 16,
            0x00C: min_cb | (log2ctb - 3) << 4 | min_tb << 8 |
            (min_tb + diff_tb) << 12 | dinter << 24 | dintra << 28,
            0x014: (qp & 0x3F) | tskip << 6 | cuqp << 7 | cudepth << 8 |
            slcqo << 11 | (cb & 0x1F) << 12 | (cr & 0x1F) << 20 |
            ((qp >> 6) & 1) << 25,
            0x018: wp | wbp << 1 | outf << 2 | tqb << 3 | dep << 4 |
            wpp << 5 | tiles << 7,
            0x088: lfs << 1 | dfc << 2 | dfo << 3 | dfd << 4 |
            (beta & 0xF) << 8 | (tc & 0xF) << 12,
            0x0D0: (pic - 1).bit_length() if pic > 1 else 0,
            0x0F4: pic - 1,
            0x0FC: (cb & 0x1F) | (cr & 0x1F) << 5 | sis << 10 | extra << 11,
            0x010: amp | sao << 1 | ltp << 3 | tmvp << 4 | sdh << 5 |
            cabi << 6 | cip << 7 | (l0 & 0xF) << 8 | (l1 & 0xF) << 12 |
            nst << 16 | nlt << 24 | 1 << 30,
            '_w': w, '_h': h, '_ctb': ctb, '_mpl': mpl}


def test_h26xdec_check_h265(qemu, machine, dec):
    """The H.265 image check: an x265 IDR as the drivers program it (its
    SPS / PPS words in both stages, POC 0, no references) is done; a wrong
    size, POC, CTB count or a reference list on a picture without
    references makes 0x211C name the word."""
    print('%s: H.265 register image checked against the bitstream' % machine)
    if not shutil.which('ffmpeg'):
        print('  no ffmpeg, skipped')
        return
    r = subprocess.run(['ffmpeg', '-v', 'error', '-f', 'lavfi', '-i',
                        'testsrc=size=128x64:rate=25', '-frames:v', '1',
                        '-pix_fmt', 'yuv420p', '-c:v', 'libx265',
                        '-x265-params', 'log-level=error', '-f', 'hevc',
                        '-'], capture_output=True)
    if r.returncode or not r.stdout:
        print('  no libx265 in ffmpeg, skipped')
        return
    au = r.stdout
    wd = hevc_intra_words(au)
    qt = QTest(qemu, machine, ['-d', 'guest_errors'])
    ll, tbl, bs, rpic, rl, y = (0x01000000, 0x01010000, 0x01020000,
                                0x01030000, 0x01031000, 0x01100000)

    def cmd(op, off, val):
        return struct.pack('<II', (op << 28) | off, val)

    def job(muts=(), rlist=bytes(24)):
        qt.write(bs, au)
        qt.write(tbl, struct.pack('<5I', 1, bs, len(au), 0, 0))
        qt.write(rpic, bytes(256))
        qt.write(rl, rlist)
        img = {0x004: wd[0x004], 0x008: 1 | (wd['_mpl'] & 0xF) << 4,
               0x00C: wd[0x00C],
               0x010: wd[0x010],
               0x014: wd[0x014], 0x018: wd[0x018], 0x088: wd[0x088],
               0x0D0: wd[0x0D0], 0x0D4: 0, 0x0F4: wd[0x0F4],
               0x0FC: wd[0x0FC], 0x098: rpic, 0x09C: rl}
        xs = [(wd['_w'] + wd['_ctb'] - 1) // wd['_ctb'] * wd['_ctb'] >> 4] * 32
        ys = [(wd['_h'] + wd['_ctb'] - 1) // wd['_ctb'] * wd['_ctb'] >> 4] * 64
        for i in range(11):
            img[0x01C + 4 * i] = sum((xs[3 * i + k] & 0x1FF) << (9 * k)
                                     for k in range(3) if 3 * i + k < 32)
        for i in range(16):
            img[0x048 + 4 * i] = sum((ys[4 * i + k] & 0xFF) << (8 * k)
                                     for k in range(4))
        lst = cmd(0xC, 0, ll + 8)
        for base in (0x2000, 0x2800):
            for off, val in img.items():
                lst += cmd(0, base + off, val)
        poc = dict(muts).pop('poc', 0)
        lst += cmd(0, 0x2094, tbl) + cmd(0, 0x288C, poc) + \
            cmd(0, 0x28B8, y) + cmd(0, 0x28BC, y + 128 * 64) + \
            cmd(0, 0x28C0, 256 << 16 | 256) + cmd(0, 0x20EC, len(au))
        for off, val in muts:
            if off != 'poc':
                lst += cmd(0, off, val)
        lst += cmd(0, 0x2000, 0xE) + cmd(0, 0x2800, 6) + \
            cmd(0xC, 0, 0xFFFFFFF0)
        qt.write(ll, lst)
        qt.writel(dec + 0x3004, ll)
        qt.writel(dec + 0x3000, 2)
        qt.step(5 * 1000 * 1000)
        e = qt.readl(dec + 0x211C)
        qt.writel(dec + 0x2800, 0x10000)
        qt.writel(dec + 0x2000, 0x10000)
        return e

    try:
        check('an x265 IDR, its words as the drivers program them: no error '
              'in 0x211C', job(), 0)
        check('the width one CTB wider in BIN 0x004: 0x211C names it',
              job([(0x2804, wd[0x004] + wd['_ctb'])]), 0x80000000 | 0x2804)
        check('POC 1 for the IDR (BIN 0x08C)', job([('poc', 1)]),
              0x80000000 | 0x288C)
        check('the CTB count 0x0F4 one short in AD',
              job([(0x20F4, wd[0x0F4] - 1)]), 0x80000000 | 0x20F4)
        check('a picture without references whose list names entry 1',
              job(rlist=b'\x01' + bytes(23)), 0x80000000 | 0x289C)
        check('and it is logged', 'list 0 slot 0 of a picture without '
              'references' in qemu_log(qt), True)
        check('the IDR right again: no error', job(), 0)
    finally:
        qt.close()


NA51068_DEI321 = 0xFD800000


def dei321_cmds(regs, nxt=None):
    """dei321_drv's commands: register writes, then "next" or the end."""
    out = b''.join(struct.pack('<II', v, 0x8000F000 | r) for r, v in regs)
    if nxt is None:
        return out + struct.pack('<II', 1, 0)
    return out + struct.pack('<II', (nxt & 0xFFFFFF) << 8,
                             0x20000000 | nxt >> 24)


def test_nt98323_dei321(qemu):
    print('nt98323: DEI321 (dei321_drv / kflow_di), fields woven')
    qt = QTest(qemu, 'nt98323', [])
    d = NA51068_DEI321
    try:
        qt.cmd('irq_intercept_out /machine/dei321 sysbus-irq')
        w, fh = 64, 8                   # 64 x 8 fields, a 64 x 16 frame

        def px(x, y, f):
            return (x * 7 + y * 13 + f * 101) & 0xFF
        top, bot, dst, dst2, ll = (0x1000000, 0x1100000, 0x1200000,
                                   0x1300000, 0x1400000)
        for f, a in ((0, top), (1, bot)):
            qt.write(a, bytes(px(x, y, f) for y in range(fh)
                              for x in range(w * 2)))
        # D1-like: fields in two planes, 4:2:2 out (kflow_di's progressive
        # job; the model weaves whatever the source type)
        job1 = [(0x004, 0x0A), (0x008, 0x00), (0x110, fh << 16 | w),
                (0x114, fh << 16 | w), (0x118, 0), (0x134, 2 * fh << 16 | w),
                (0x138, 2 * fh << 16 | w), (0x13C, 0), (0x150, top),
                (0x154, bot), (0x178, dst), (0x17C, 0), (0x190, 0)]
        # the same fields interleaved in one frame, 4:2:0 out at dst2
        frame = 0x1500000
        qt.write(frame, b''.join(qt.read(a + y * w * 2, w * 2)
                                 for y in range(fh) for a in (top, bot)))
        job2 = [(0x004, 0x0A), (0x008, 0x114), (0x110, 2 * fh << 16 | w),
                (0x114, 2 * fh << 16 | w), (0x118, 0),
                (0x134, 2 * fh << 16 | w), (0x138, 2 * fh << 16 | w),
                (0x13C, 0), (0x150, frame), (0x154, frame + w * 2),
                (0x178, dst2)]
        qt.write(ll, dei321_cmds(job1, ll + 0x200))
        qt.write(ll + 0x200, dei321_cmds(job2))
        qt.writel(d + 0x01C, 5)         # the driver's clear before a fire
        qt.writel(d + 0x180, ll)
        qt.writel(d + 0x000, 0x80000000)
        check('DEI321: busy until the list is done, line low',
              (qt.readl(d + 0x000) >> 31, qt.irqs.get(0, False)), (1, False))
        qt.step(2000000)
        check('DEI321: STATUS 5 (frame and list done), SPI 18 raised, '
              'fire bit clear',
              (qt.readl(d + 0x01C), qt.irqs.get(0), qt.readl(d) >> 31),
              (5, True, 0))
        want = b''.join(qt.read((top, bot)[y & 1] + (y // 2) * w * 2, w * 2)
                        for y in range(2 * fh))
        check('DEI321: 4:2:2 destination, lines alternate top / bottom',
              qt.read(dst, len(want)) == want, True)
        ys = bytes(want[i] for i in range(1, len(want), 2))
        uv = crcb(b''.join(want[y * w * 2:(y + 1) * w * 2][0::2]
                           for y in range(0, 2 * fh, 2)))   # even lines'
        check('DEI321: 4:2:0 destination of the interleaved frame, Y then '
              'the pairs Cr first',
              (qt.read(dst2, len(ys)) == ys,
               qt.read(dst2 + w * 2 * fh, len(uv)) == uv), (True, True))
        qt.writel(d + 0x01C, 5)         # the ISR's write-back
        check('DEI321: status written back, line low',
              (qt.readl(d + 0x01C), qt.irqs.get(0)), (0, False))

        # an odd width (5) of the same frame, 4:2:2 then 4:2:0 out of an
        # 8-wide destination: the last chroma pair has no Cr, its byte is
        # left as it was
        ow, dst3, dst4 = 5, 0x1600000, 0x1700000
        qt.write(dst4, b'\xee' * (8 * 2 * fh * 2))
        job3 = [(0x004, 0x0A), (0x008, 0x014), (0x110, 2 * fh << 16 | w),
                (0x114, 2 * fh << 16 | w), (0x118, 0),
                (0x134, 2 * fh << 16 | 8), (0x138, 2 * fh << 16 | ow),
                (0x13C, 0), (0x150, frame), (0x154, frame + w * 2),
                (0x178, dst3)]
        job4 = [(r, 0x114 if r == 0x008 else dst4 if r == 0x178 else v)
                for r, v in job3]
        qt.write(ll, dei321_cmds(job3, ll + 0x200))
        qt.write(ll + 0x200, dei321_cmds(job4))
        qt.writel(d + 0x01C, 5)
        qt.writel(d + 0x180, ll)
        qt.writel(d + 0x000, 0x80000000)
        qt.step(2000000)
        line0 = qt.read(dst3, ow * 2)               # 4:2:2: Cb Y Cr Y Cb Y
        uv = qt.read(dst4 + 8 * 2 * fh, 8)
        check('DEI321: an odd width\'s 4:2:0 chroma, the pairs Cr first and '
              'the last, Cr-less byte untouched',
              (uv[:4], uv[4:]), (crcb(line0[0::2][:4]), b'\xee' * 4))
        qt.writel(d + 0x01C, 5)
    finally:
        qt.close()


NA51068_TSE = 0xFE6E0000


def ts_packet(pid, cc, payload=None, afc=1, aflen=0, sync=0x47, tei=False,
              fill=0):
    """One 188-byte transport-stream packet: header, an adaptation field
    of aflen bytes (afc 2 / 3), the payload (filler bytes by default)."""
    head = bytes([sync, (0x80 if tei else 0) | pid >> 8, pid & 0xFF,
                  afc << 4 | (cc & 0xF)])
    body = b''
    if afc & 2:
        body += bytes([aflen]) + bytes([0xFF] * aflen)
    room = 188 - 4 - len(body)
    if payload is None:
        payload = bytes((fill + i) & 0xFF for i in range(max(room, 0)))
    return (head + body + payload)[:188].ljust(188, b'\xff')


def ts_payload(pkt):
    afc = pkt[3] >> 4 & 3
    if not afc & 1:
        return b''
    return pkt[5 + pkt[4]:] if afc & 2 else pkt[4:]


def test_nt98323_tse(qemu):
    """NA51068's TS demuxer the way nvt_tse.ko drives it: PID filters,
    payloads to per-filter outputs, input and output block lists fed from
    the interrupt, continuity / TEI / sync / adaptation errors."""
    print('nt98323: TSE (TS demuxer): filters, block lists, errors')
    qt = QTest(qemu, 'nt98323', [])
    t = NA51068_TSE
    try:
        qt.cmd('irq_intercept_out /machine/tse sysbus-irq')
        check('TSE: the sync byte 0x47 out of reset', qt.readl(t + 0x18),
              0x47)

        def filt(n, pid, en=True, mode=False, cc=0):
            qt.writel(t + 0x100 + 4 * n, pid | en << 16 | mode << 17 |
                      cc << 24)

        def out(n, addr, size):
            qt.writel(t + 0x180 + 4 * n, addr)
            qt.writel(t + 0x200 + 4 * n, size)

        def start(addr, size, last=True, en0=1, en1=0, errs=0):
            for r in (0x88, 0x8C, 0xB0, 0xB4, 0xB8, 0xBC, 0xD0):
                qt.writel(t + r, 0xFFFFFFFF)
            for r in (0xA0, 0xA4, 0xA8, 0xAC, 0xC0):
                qt.writel(t + r, errs)
            qt.writel(t + 0x40, addr)
            qt.writel(t + 0x50, size)
            qt.writel(t + 0x84, en1)
            qt.writel(t + 0x80, en0)
            qt.writel(t + 0x00, 1 | last << 1)

        src, o0, o1 = 0x1000000, 0x1100000, 0x1200000
        # 1. one block, two filters, PIDs 0x100 / 0x101 alternating, a
        #    third PID nobody wants
        pkts = [ts_packet((0x100, 0x101, 0x1FFF)[i % 3], i // 3, fill=i * 3)
                for i in range(9)]
        qt.write(src, b''.join(pkts))
        for a in (o0, o1):
            qt.write(a, b'\0' * 2048)
        filt(0, 0x100)
        filt(1, 0x101)
        out(0, o0, 2048)
        out(1, o1, 2048)
        start(src, len(pkts) * 188)
        check('TSE: running (OP_CTRL START) until the engine has worked',
              (qt.readl(t) & 1, qt.irqs.get(0, False)), (1, False))
        qt.step(100000)
        want0 = b''.join(ts_payload(p) for p in pkts[0::3])
        want1 = b''.join(ts_payload(p) for p in pkts[1::3])
        check('TSE: complete (INTSTS0 bit 0), the line up, START clear',
              (qt.readl(t + 0x88), qt.irqs.get(0), qt.readl(t) & 1),
              (1, True, 0))
        check('TSE: filter 0 got the payloads of PID 0x100 in order',
              qt.read(o0, len(want0) + 4), want0 + b'\0' * 4)
        check('TSE: filter 1 those of PID 0x101',
              qt.read(o1, len(want1)), want1)
        check('TSE: OUT_TOTAL 0 / 1: 3 x 184 bytes',
              (qt.readl(t + 0x280), qt.readl(t + 0x284)), (552, 552))
        check('TSE: FILTER [31:28]: the last continuity counters (2), no '
              'errors', (qt.readl(t + 0x100) >> 28, qt.readl(t + 0x104) >> 28,
                         qt.readl(t + 0xB0)), (2, 2, 0))
        qt.writel(t + 0x88, 1)
        check('TSE: complete written back, the line low',
              qt.irqs.get(0), False)

        # 2. the input in three blocks split inside packets, the output
        #    of filter 0 in blocks of 256 / 200 / the rest, fed as the
        #    ISR feeds them
        pkts = [ts_packet(0x100, i, fill=i * 5) for i in range(6)]
        data = b''.join(pkts)
        blocks = [(src, 400), (src + 0x10000, 500),
                  (src + 0x20000, len(data) - 900)]
        pos = 0
        for a, n in blocks:
            qt.write(a, data[pos:pos + n])
            pos += n
        outs = [(o0, 256), (o0 + 0x1000, 200), (o0 + 0x2000, 4096)]
        filt(1, 0x101, en=False)
        out(0, *outs[0])
        start(blocks[0][0], blocks[0][1], last=False, en0=3, en1=1)
        events, nin, nout, totals = [], 1, 1, []
        for _ in range(40):
            qt.step(100000)
            s0, s1 = qt.readl(t + 0x88), qt.readl(t + 0x8C)
            if s1 & 1:
                totals.append(qt.readl(t + 0x280))
                qt.writel(t + 0x8C, 1)
                out(0, *outs[nout])
                nout += 1
                qt.writel(t + 0x14, 1)
                events.append('full')
            if s0 & 2:
                qt.writel(t + 0x88, 2)
                qt.writel(t + 0x40, blocks[nin][0])
                qt.writel(t + 0x50, blocks[nin][1])
                last = nin == len(blocks) - 1
                if last:
                    qt.writel(t + 0x80, 1)
                qt.writel(t + 0x00, qt.readl(t) | 0x10 | last << 1)
                nin += 1
                events.append('in')
            if s0 & 1:
                events.append('done')
                break
        want = b''.join(ts_payload(p) for p in pkts)
        got = b''.join(qt.read(a, n) for a, n in outs)
        check('TSE: two input ends, two outputs full, then complete',
              (events.count('in'), events.count('full'), events[-1]),
              (2, 2, 'done'))
        check('TSE: a full block holds its limit (OUT_TOTAL 256, 200)',
              totals, [256, 200])
        check('TSE: the payloads run on across the input and output blocks',
              got[:len(want)], want)
        check('TSE: OUT_TOTAL of the last block, the rest',
              qt.readl(t + 0x280), len(want) - 456)

        # 3. adaptation fields, a block filled exactly, the counter of a
        #    packet without payload
        pkts = [ts_packet(0x100, 0, afc=3, aflen=10, fill=1),
                ts_packet(0x100, 0, afc=2, aflen=183),
                ts_packet(0x100, 1, afc=3, aflen=0, fill=2),
                ts_packet(0x100, 2, fill=3)]
        want = b''.join(ts_payload(p) for p in pkts)
        qt.write(src, b''.join(pkts))
        out(0, o1, len(want))
        start(src, 4 * 188, en1=1)
        qt.step(100000)
        check('TSE: payloads after the adaptation fields, none from an '
              'adaptation-only packet', qt.read(o1, len(want)), want)
        check('TSE: an exactly filled block completes, no full, no error',
              (qt.readl(t + 0x88), qt.readl(t + 0x8C), qt.readl(t + 0x280),
               qt.readl(t + 0xB0)), (1, 0, len(want), 0))

        # 4. errors, each flagged for its filter and the packet dropped
        filt(1, 0x101)
        out(1, o1 + 0x1000, 4096)
        pkts = [ts_packet(0x100, 0, fill=10),
                ts_packet(0x100, 1, sync=0x48),
                ts_packet(0x101, 0, tei=True),
                ts_packet(0x101, 1, afc=0),
                ts_packet(0x100, 1, afc=3, aflen=190),
                ts_packet(0x100, 3, fill=20),        # 2 is missing
                ts_packet(0x101, 5, fill=30)]
        qt.write(src, b''.join(pkts))
        out(0, o0, 4096)
        start(src, len(pkts) * 188, errs=0x3)
        qt.step(100000)
        check('TSE: sync byte error (INTSTS4) for filter 0',
              qt.readl(t + 0xB8), 1)
        check('TSE: transport error (INTSTS3) and adaptation control 0 '
              '(INTSTS5) for filter 1', (qt.readl(t + 0xB4),
                                         qt.readl(t + 0xBC)), (2, 2))
        check('TSE: adaptation length error (INTSTS6) for filter 0',
              qt.readl(t + 0xD0), 1)
        check('TSE: continuity error (INTSTS2) for filter 0 only (filter 1 '
              'starts at its first good packet)', qt.readl(t + 0xB0), 1)
        check('TSE: only the good packets\' payloads are kept',
              (qt.readl(t + 0x280), qt.readl(t + 0x284),
               qt.read(o0, 368) == ts_payload(pkts[0]) + ts_payload(pkts[5])),
              (368, 184, True))
        check('TSE: an enabled error raises the line', qt.irqs.get(0), True)
        for r in (0x88, 0xB0, 0xB4, 0xB8, 0xBC, 0xD0):
            qt.writel(t + r, 0xFFFFFFFF)
        check('TSE: written back, the line low', qt.irqs.get(0), False)

        # 5. the continuity mode: the first counter checked against [27:24]
        filt(0, 0x100, mode=True, cc=4)
        filt(1, 0x101, mode=True, cc=7)
        qt.write(src, ts_packet(0x100, 4) + ts_packet(0x101, 6))
        start(src, 2 * 188)
        qt.step(100000)
        check('TSE: continuity mode: 4 expected and seen, 7 expected and 6 '
              'seen', (qt.readl(t + 0xB0), qt.readl(t + 0x104) >> 28), (2, 6))
    finally:
        qt.close()


def dei_model(T, B, RT, RB, w, h, glb, fmt, die, a8, b4, v70):
    """The model's deinterlace (nvt_dei_job): destination rows, and the
    fields after TMNR.  T, B, RT, RB: lists of 2 w-byte rows (4:2:2)."""
    T, B = [bytearray(r) for r in T], [bytearray(r) for r in B]
    ref = RT is not None
    if glb & 1 and ref:
        k = v70 >> 24 & 0xF
        for cur, rf in ((T, RT), (B, RB)):
            for r in range(len(cur)):
                for i in range(2 * w):
                    thr = (v70 & 0xFF if i & 1 else
                           (v70 >> 16) & 0xFF if i & 2 else (v70 >> 8) & 0xFF)
                    d = rf[r][i] - cur[r][i]
                    if thr and abs(d) < thr:
                        q = d * k * (thr - abs(d))
                        cur[r][i] += int(q / (thr * (k + 1)))
    spdi, tmndi = bool(glb & 2), bool(glb & 4)
    bob = not die & 1 << 17 and (spdi or tmndi) and bool(die & 1 << 16)
    weave = not bob and (not (spdi or tmndi) or bool(die & 1 << 17) or
                         not die & 0x3FF)
    md_th, smd_th, ela_l = a8 >> 16 & 0xFF, a8 >> 8 & 0xFF, b4 >> 8 & 0xFF
    n = (h + 1) // 2

    def px(row, x, c):
        return row[min(max(x, 0), w - 1) * 2 + c]

    def interp(u, d, x):
        best, bd = 0, abs(px(u, x, 1) - px(d, x, 1))
        if spdi and bd > ela_l:
            for k in (-1, 1):
                diff = abs(px(u, x - k, 1) - px(d, x + k, 1))
                if diff < bd:
                    bd, best = diff, k
        return (px(u, x - best, 1) + px(d, x + best, 1) + 1) // 2
    out = []
    for r in range(h):
        k = r // 2
        u, d, bo = T[k], T[min(k + 1, n - 1)], B[k]
        if not r & 1 or weave:
            out.append(bytes(bo if r & 1 else u))
            continue
        line = bytearray(2 * w)
        for x in range(0, w, 2):
            mv = [False, False]
            for c in range(2):
                i = (x + c) * 2 + 1
                comb = abs(bo[i] - (u[i] + d[i] + 1) // 2) - abs(u[i] - d[i]) // 2
                if bob:
                    mv[c] = True
                elif tmndi and ref:
                    mv[c] = (abs(bo[i] - RB[k][i]) > md_th or
                             abs(u[i] - RT[k][i]) > md_th or
                             bool(die & 8) and comb > smd_th)
                else:
                    mv[c] = comb > md_th
                line[i] = interp(u, d, x + c) if mv[c] else bo[i]
            for c in (0, 2):
                i = x * 2 + c
                line[i] = (u[i] + d[i] + 1) // 2 if mv[0] or mv[1] else bo[i]
        out.append(bytes(line))
    return out, T, B


def dei_pixel_tests(qt, d, irq, name, ll_hi):
    """The deinterlace and TMNR of an engine with the DEI321 register file
    (NA51068's DEI321, NA51103's DEI), as the drivers program them."""
    w, fh = 64, 8
    h = 2 * fh
    top, bot, rtop, rbot, wtop, wbot, dst, ll = (
        0x1000000, 0x1100000, 0x1200000, 0x1300000, 0x1400000, 0x1500000,
        0x1600000, 0x1700000)

    def frame_px(x, y):
        """A progressive picture: a linear ramp, Cb by the line."""
        return [0x50 + y, (x + 2 * y) & 0xFF, 0x90, (x + 1 + 2 * y) & 0xFF]

    def field(f, block=None):
        rows = []
        for r in range(fh):
            y = 2 * r + f
            row = bytearray()
            for x in range(0, w, 2):
                row += bytes(frame_px(x, y))
            if block and block[2] <= r < block[3]:
                for x in range(block[0], block[1]):
                    row[x * 2 + 1] = 0xEB
            rows.append(bytes(row))
        return rows

    def put(a, rows):
        qt.write(a, b''.join(rows))

    def job(glb, fmt=0, die=0, a8=0x0A2828, b4=0x143C, v70=0x030C0C14, ref=False):
        regs = [(0x004, glb), (0x008, fmt), (0x070, v70), (0x0A4, die),
                (0x0A8, a8), (0x0B4, b4),
                (0x110, fh << 16 | w), (0x114, fh << 16 | w), (0x118, 0),
                (0x11C, fh << 16 | w), (0x120, fh << 16 | w), (0x124, 0),
                (0x128, fh << 16 | w), (0x12C, fh << 16 | w), (0x130, 0),
                (0x134, h << 16 | w), (0x138, h << 16 | w), (0x13C, 0),
                (0x150, top), (0x154, bot),
                (0x158, rtop if ref else 0), (0x15C, rbot if ref else 0),
                (0x160, wtop if ref else 0), (0x164, wbot if ref else 0),
                (0x178, dst), (0x17C, 0)]
        if ll_hi:
            regs += [(0x1D0 + 4 * i, 0) for i in range(12)]
        qt.write(dst, bytes(w * h * 2))
        qt.write(ll, dei321_cmds(regs))
        qt.writel(d + 0x01C, 5)
        qt.writel(d + 0x180, ll)
        if ll_hi:
            qt.writel(d + 0x200, 0)
        qt.writel(d + 0x000, 0x80000000)
        qt.step(2000000)
        qt.writel(d + 0x01C, 5)
        return [qt.read(dst + y * w * 2, w * 2) for y in range(h)]

    prog = [bytes(sum((frame_px(x, y) for x in range(0, w, 2)), []))
            for y in range(h)]
    blk = (16, 32, 2, 5)                # x 16..31, bottom rows 2..4
    T, B = field(0), field(1, blk)
    put(top, T)
    put(bot, B)
    DIE = 0x3FF
    got = job(0x0A, die=DIE)
    check('%s: motion-adaptive: the static ramp woven, the block the bottom '
          'field alone has interpolated away: the progressive picture' % name,
          got == prog, True)
    check('%s: the same as the model\'s reference' % name,
          got == dei_model(T, B, None, None, w, h, 0x0A, 0, DIE, 0x0A2828,
                           0x143C, 0)[0], True)
    got = job(0x0A, die=DIE | 1 << 17)
    check('%s: all static: a weave, the block in the odd rows' % name,
          (got[5][16 * 2 + 1], got[5][15 * 2 + 1], got[4] == prog[4]),
          (0xEB, prog[5][15 * 2 + 1], True))
    got = job(0x0A, die=1 << 16)
    check('%s: all motion: bob, the last odd row its top row (no row below)'
          % name, (got[1:h - 1] == prog[1:h - 1], got[h - 1] == prog[h - 2]),
          (True, True))
    # ELA: a steep edge, the diagonal neighbours
    rng = random.Random(6)
    T = [bytes(rng.randrange(256) for _ in range(2 * w)) for _ in range(fh)]
    B = [bytes(rng.randrange(256) for _ in range(2 * w)) for _ in range(fh)]
    put(top, T)
    put(bot, B)
    for glb, die in ((0x0A, 1 << 16), (0x0A, DIE), (0x0C, DIE)):
        got = job(glb, die=die)
        check('%s: random fields, 0x004 %#x, 0x0A4 %#x: the model\'s ELA / '
              'motion masks' % (name, glb, die), got ==
              dei_model(T, B, None, None, w, h, glb, 0, die, 0x0A2828, 0x143C,
                        0)[0], True)
    # temporal DI: a static block with vertical detail stays woven
    T, B = field(0), field(1, blk)
    put(top, T)
    put(bot, B)
    put(rtop, T)
    put(rbot, B)
    got = job(0x0C | 0x2, die=DIE & ~8, ref=True)
    check('%s: temporal DI, the reference the same picture: nothing moves, '
          'the static block woven' % name,
          (got[5][16 * 2 + 1], got == [T[y // 2] if y % 2 == 0 else B[y // 2]
                                       for y in range(h)]), (0xEB, True))
    got = job(0x0C | 0x2, die=DIE, ref=True)
    check('%s: temporal DI with the strong-motion detector: the block\'s comb '
          'above its threshold, interpolated' % name, got == prog, True)
    # TMNR: toward a noisy reference, the result to the write reference
    rng = random.Random(7)
    RT = [bytes(max(0, min(255, b + rng.randrange(-30, 31))) for b in r) for r in T]
    RB = [bytes(max(0, min(255, b + rng.randrange(-30, 31))) for b in r) for r in B]
    put(rtop, RT)
    put(rbot, RB)
    qt.write(wtop, bytes(fh * w * 2))
    qt.write(wbot, bytes(fh * w * 2))
    got = job(0x01 | 0x08, fmt=1, ref=True)
    out, FT, FB = dei_model(T, B, RT, RB, w, h, 0x09, 1, 0, 0x0A2828, 0x143C,
                            0x030C0C14)
    check('%s: TMNR (Y / Cb / Cr variance 20 / 12 / 12, k 3): the woven '
          'fields filtered toward the reference' % name,
          (got == out, out != [T[y // 2] if y % 2 == 0 else B[y // 2]
                               for y in range(h)]), (True, True))
    check('%s: TMNR result written to the write reference' % name,
          (qt.read(wtop, fh * w * 2) == b''.join(FT),
           qt.read(wbot, fh * w * 2) == b''.join(FB)), (True, True))


def test_dei_pixels(qemu, qemu_aarch64):
    print('nt98323: DEI321 pixels: weave, motion-adaptive, bob, ELA, TMNR')
    qt = QTest(qemu, 'nt98323', [])
    try:
        dei_pixel_tests(qt, NA51068_DEI321, None, 'DEI321', False)
    finally:
        qt.close()
    if not os.path.exists(qemu_aarch64):
        return
    print('nt98331: DEI (kdrv_dei) pixels')
    qt = QTest(qemu_aarch64, 'nt98331')
    try:
        dei_pixel_tests(qt, 0x2F0610000, None, 'DEI', True)
    finally:
        qt.close()


NA51068_SSP1 = 0xFA320000
NA51068_SSP6 = 0xFE4C0000
NA51068_DMA201 = 0xFA200000
NA51068_DMA030 = 0xFCA00000


def test_nt98323_audio(qemu, tmp):
    # The audio path nvt_audio.ko sets up (registers as it writes them):
    # SSP1 records the boards' 16-slot TDM, each slot a channel with its
    # own data register and FTDMAC020 request; SSP6 (HDMI) plays from the
    # FTDMAC030 at 48 kHz.  The model's tone: channel k at 250 (k + 1) Hz.
    print('nt98323: SSP1 TDM capture through the FTDMAC020, SSP6 playback '
          'through the FTDMAC030')
    prefix = os.path.join(tmp, 'nt98323-audio')
    qt = QTest(qemu, 'nt98323,audio-out=' + prefix, [])
    try:
        bufs = (0x1000000, 0x1010000)   # channel 0 and channel 5
        n = 400                         # samples each, 50 ms
        qt.writel(NA51068_DMA201 + 0x24, 1)         # controller on
        for ch, (buf, req, reg) in enumerate(((bufs[0], 8, 0x18),
                                              (bufs[1], 13, 0x80))):
            c = NA51068_DMA201 + 0x100 + 0x20 * ch
            qt.writel(c + 0x04, 1 << 7 | req << 3)  # source handshake
            qt.writel(c + 0x08, NA51068_SSP1 + reg)
            qt.writel(c + 0x0C, buf)
            qt.writel(c + 0x10, 0)
            qt.writel(c + 0x14, n)                  # 16-bit units
            # handshake, source fixed, 16-bit both sides, enable
            qt.writel(c + 0x00, 1 << 11 | 1 << 8 | 1 << 7 | 2 << 5 | 1)
        qt.writel(NA51068_SSP1 + 0x00, 0x3124)      # I2S, slave, stereo
        qt.writel(NA51068_SSP1 + 0x04, 0x007F0000)  # 128-bit halves
        qt.writel(NA51068_SSP1 + 0xB0, 0x00018F00)  # 16-bit slots, expand
        qt.writel(NA51068_SSP1 + 0x10, 0x210)       # RX DMA, threshold 4
        qt.writel(NA51068_SSP1 + 0x08, 0x81)        # RX on
        qt.step(60 * 1000 * 1000)

        def tone(k, i):
            return int(0x2000 * math.sin(2 * math.pi * 250 * (k + 1) * i /
                                         8000.0))

        for k, buf in ((0, bufs[0]), (5, bufs[1])):
            got = struct.unpack('<%dh' % n, qt.read(buf, 2 * n))
            check('capture: TDM channel %d is its %d Hz tone' %
                  (k, 250 * (k + 1)),
                  got == tuple(tone(k, i) for i in range(n)), True)
        check('capture: both DMA channels ran to the end',
              qt.readl(NA51068_DMA201 + 0x1C) & 3, 0)
        check('capture: the other 14 channels overran, theirs did not',
              qt.readl(NA51068_SSP1 + 0xF4) > 0, True)

        # playback: 480 samples (10 ms) of a ramp on SSP6
        buf, m = 0x1020000, 480
        pcm = [(i * 64) - 0x4000 for i in range(m)]
        qt.write(buf, struct.pack('<%dh' % m, *pcm))
        c = NA51068_DMA030 + 0x100 + 0x20 * 1
        qt.writel(c + 0x04, 1 << 13 | 6 << 9)       # destination handshake 6
        qt.writel(c + 0x08, buf)
        qt.writel(c + 0x0C, NA51068_SSP6 + 0x18)
        qt.writel(c + 0x10, 0)
        qt.writel(c + 0x14, m)
        qt.writel(NA51068_SSP6 + 0x00, 0x3128)      # I2S, master, mono
        qt.writel(NA51068_SSP6 + 0x04, 0x100F0001)
        qt.writel(NA51068_SSP6 + 0xB0, 0x00018F00)
        qt.writel(NA51068_SSP6 + 0x10, 0xC020)      # TX DMA
        # 16-bit both sides, destination fixed, enable
        qt.writel(c + 0x00, 1 << 25 | 1 << 22 | 2 << 18 | 1 << 16)
        qt.writel(NA51068_SSP6 + 0x08, 0x103)       # TX on
        qt.step(20 * 1000 * 1000)
        check('playback: the FTDMAC030 channel finished',
              qt.readl(NA51068_DMA030 + 0x1C) & 2, 0)
        played = qt.readl(NA51068_SSP6 + 0xF0)
        check('playback: 20 ms at 48 kHz went out', 950 <= played <= 970,
              True)
    finally:
        qt.close(graceful=True)
    out = open(prefix + '-ssp6.raw', 'rb').read()
    got = struct.unpack('<%dh' % (len(out) // 2), out)
    check('playback: the samples reach the SSP in order, then silence',
          (got[:m] == tuple(pcm), set(got[m:]) <= {0}), (True, True))


def test_nt98323_dma_bounds(qemu, tmp):
    """The DMA controllers bound what one request or start moves, and a
    reset drops the SSPs' requests."""
    print('nt98323: DMA chains that never end, requests across a reset')
    qt = QTest(qemu, 'nt98323')
    try:
        # FTDMAC020, no handshake: a descriptor of 0 units linked to itself
        d20, desc = NA51068_DMA201, 0x1030000
        c = d20 + 0x100 + 0x20 * 2
        qt.write(desc, struct.pack('<5I', 0, 0, desc, 0, 0))
        qt.writel(d20 + 0x24, 1)
        qt.writel(c + 0x04, 0)
        qt.writel(c + 0x10, desc)
        qt.writel(c + 0x14, 0)
        ok = responsive(qt, lambda: qt.writel(c + 0x00, 1))
        check('FTDMAC020: an empty chain looping on itself leaves QEMU '
              'running, the channel on', (ok, ok and qt.readl(d20 + 0x1C) & 4),
              (True, 4))
        if ok:
            qt.step(300 * 1000)
            qt.writel(c + 0x00, 1 << 15)            # abort
            check('FTDMAC020: and the guest can abort it',
                  qt.readl(d20 + 0x1C) & 4, 0)
    finally:
        qt.close()

    qt = QTest(qemu, 'nt98323')
    try:
        # FTDMAC030 under SSP6's TX request, which stays up while its FIFO
        # has room: a 0-cycle descriptor linked to itself
        d30, desc = NA51068_DMA030, 0x1031000
        c = d30 + 0x100 + 0x20 * 1
        qt.write(desc, struct.pack('<6I', 0x1020000, NA51068_SSP6 + 0x18,
                                   desc, 0, 0, 0))
        qt.writel(NA51068_SSP6 + 0x00, 0x3128)
        qt.writel(NA51068_SSP6 + 0x04, 0x100F0001)
        qt.writel(NA51068_SSP6 + 0x10, 0xC020)      # TX DMA
        qt.writel(NA51068_SSP6 + 0x08, 0x103)       # TX on: request up
        qt.writel(c + 0x04, 1 << 13 | 6 << 9)
        qt.writel(c + 0x10, desc)
        qt.writel(c + 0x14, 0)
        ok = responsive(qt, lambda: qt.writel(
            c + 0x00, 1 << 25 | 1 << 22 | 2 << 18 | 1 << 16))
        check('FTDMAC030: a held request on an empty looping chain leaves '
              'QEMU running', (ok, ok and qt.readl(d30 + 0x1C) & 2), (True, 2))
        if ok:
            qt.step(300 * 1000)
            qt.writel(d30 + 0x1C, 0)                # nvt_audio.ko's stop
            check('FTDMAC030: and the guest can stop it',
                  qt.readl(d30 + 0x1C) & 2, 0)
    finally:
        qt.close()

    mon = os.path.join(tmp, 'dma-mon.sock')
    qt = QTest(qemu, 'nt98323', ['-monitor', 'unix:%s,server,nowait' % mon])
    try:
        d20 = NA51068_DMA201
        # SSP1 records with its requests up and nothing serving them, then
        # the machine resets (the watchdog's reboot): after it a looping
        # record chain on the same request must wait for fresh samples
        qt.writel(NA51068_SSP1 + 0x00, 0x3124)
        qt.writel(NA51068_SSP1 + 0x04, 0x007F0000)
        qt.writel(NA51068_SSP1 + 0xB0, 0x00018F00)
        qt.writel(NA51068_SSP1 + 0x10, 0x090)       # RX DMA, threshold 1
        qt.writel(NA51068_SSP1 + 0x08, 0x81)
        qt.step(2 * 1000 * 1000)
        monitor(mon, 'system_reset')
        check('reset: SSP1 is off', qt.readl(NA51068_SSP1 + 0x08), 0)
        buf, desc = 0x1040000, 0x1032000
        qt.write(buf, b'\x77' * 8)
        qt.write(desc, struct.pack('<5I', NA51068_SSP1 + 0x18, buf, desc,
                                   1 << 25 | 1 << 22 | 2 << 20, 4))
        c = d20 + 0x100
        qt.writel(d20 + 0x24, 1)
        qt.writel(c + 0x04, 1 << 7 | 8 << 3)        # source handshake 8
        qt.writel(c + 0x08, NA51068_SSP1 + 0x18)
        qt.writel(c + 0x0C, buf)
        qt.writel(c + 0x10, desc)
        qt.writel(c + 0x14, 4)
        ok = responsive(qt, lambda: qt.writel(
            c + 0x00, 1 << 11 | 1 << 8 | 1 << 7 | 2 << 5 | 1))
        check('reset: no request survives it, nothing moves',
              (ok, ok and qt.read(buf, 8)), (True, b'\x77' * 8))
    finally:
        qt.close()
    os.unlink(mon)


NA51068_GM2D = 0xFAA00000
NA51068_SSCA = 0xFD500000


def test_nt98323_gm2d(qemu, tmp):
    print('nt98323: GM2D command lists and the SSCA behind them')
    qt = QTest(qemu, 'nt98323')
    try:
        check('GM2D: ID register', qt.readl(NA51068_GM2D + 0xEC), 0x20190903)
        lst, tgt, src = 0x1000000, 0x1100000, 0x1200000

        def run(cmds):
            words = b''.join(struct.pack('<II', r, v) for r, v in cmds)
            qt.write(lst, words)
            qt.writel(NA51068_GM2D + 0xF8, 2)
            qt.writel(NA51068_GM2D + 0xF0, lst)
            qt.writel(NA51068_GM2D + 0xF4, len(words) // 4)
            qt.step(100000)

        def target(w, h, fmt, bpp):
            return [(0x80000080, 0), (0x08, tgt), (0x0C, w * bpp),
                    (0x10, h << 16 | w), (0x00, 0x80000000 | fmt),
                    (0x18, 0), (0x1C, h << 16 | w)]

        # libgm2d's fill: ARGB1555 64x32, (4,2)-(19,9) inclusive
        qt.write(tgt, bytes(64 * 32 * 2))
        gic_on = 32 + 22
        qt.writel(NA51068_GICD + 0x100 + (gic_on // 32) * 4,
                  1 << (gic_on % 32))
        run(target(64, 32, 5, 2) +
            [(0x2C, 0x345678FF), (0x04, 0x00010002), (0x24, 2 << 16 | 4),
             (0x28, 9 << 16 | 19), (0x80000020, 2), (0xC0000080, 0)])
        px = struct.unpack('<2048H', qt.read(tgt, 64 * 32 * 2))
        check('GM2D fill: corners in, neighbours out',
              (px[2 * 64 + 4], px[9 * 64 + 19], px[9 * 64 + 20],
               px[1 * 64 + 4]), (0x994F, 0x994F, 0, 0))
        check('GM2D: list end raises SPI 22', na51068_pending(qt, 22), True)
        qt.writel(NA51068_GM2D + 0xF8, 2)
        check('GM2D: INTERRUPT = 2 acknowledges', na51068_pending(qt, 22),
              False)
        check('GM2D: STATUS idle', qt.readl(NA51068_GM2D + 0xFC), 0)

        # DRAW_COLOR is RGBA: the SDK libgm2d's words for HDAL ARGB8888
        # 0x80123456 (rotated left by 8) and ARGB1555 pixel 0x1F00 / 0x1F1F
        # (channels << 3), its rect-8888-solid / rect-1555-solid /
        # line-1555-slant lists
        qt.write(tgt, bytes(64 * 32 * 4))
        run(target(16, 4, 3, 4) +
            [(0x2C, 0x12345680), (0x04, 0x00010002), (0x24, 0),
             (0x28, 1 << 16 | 3), (0x80000020, 2), (0xC0000080, 0)])
        qt.writel(NA51068_GM2D + 0xF8, 2)
        argb8 = struct.unpack('<I', qt.read(tgt, 4))[0]
        qt.write(tgt, bytes(64 * 32 * 2))
        p1555 = []
        for word in (0x38C00000, 0x38C0F800):
            run(target(16, 4, 5, 2) +
                [(0x2C, word), (0x04, 0x00010002), (0x24, 0),
                 (0x28, 1 << 16 | 3), (0x80000020, 2), (0xC0000080, 0)])
            qt.writel(NA51068_GM2D + 0xF8, 2)
            p1555.append(struct.unpack('<H', qt.read(tgt, 2))[0])
        check('GM2D: DRAW_COLOR read as RGBA8888 (SDK words 0x12345680, '
              '0x38C00000, 0x38C0F800 -> ARGB8888 0x80123456, ARGB1555 '
              '0x1F00, 0x1F1F)', (argb8, p1555), (0x80123456, [0x1F00, 0x1F1F]))

        # ARGB8888 16x8 source, rotation 1 with (0,0) at the bottom left
        qt.write(src, b''.join(struct.pack('<I', 0xFF000000 | y << 8 | x)
                               for y in range(8) for x in range(16)))
        qt.write(tgt, bytes(64 * 64 * 4))
        run(target(64, 64, 3, 4) +
            [(0x3C, 64), (0x144, 0), (0x04, 0x00010002), (0x34, src),
             (0x38, 8 << 16 | 16), (0x48, 19 << 16 | 2),
             (0x80000030, 1 << 20 | 3), (0xC0000080, 0)])

        def p32(x, y):
            return struct.unpack('<I', qt.read(tgt + (y * 64 + x) * 4, 4))[0]
        check('GM2D blit, rotation 1: (0,0), (15,0), (0,7) of the source',
              (p32(2, 19), p32(2, 4), p32(9, 19)),
              (0xFF000000, 0xFF00000F, 0xFF000700))

        # SSCA through the list: NV12 64x32 -> 32x16, UV after the Ys
        qt.write(src, bytes((x + 2 * y) & 0xFF for y in range(32)
                            for x in range(64)) +
                 bytes((0x40 + y) if x % 2 == 0 else (0xC0 - y)
                       for y in range(16) for x in range(64)))
        qt.write(tgt, bytes(32 * 16 * 3 // 2))
        ssca = [(0x1004, 0x3FF01055), (0x1008, 0), (0x101C, 64),
                (0x1020, 32 << 16 | 64), (0x1024, 0), (0x1028, 64),
                (0x102C, src), (0x1030, 0),
                (0x1034, 1 << 7 | 1 << 2), (0x1038, 0x1110 << 16 | 0x0842),
                (0x1064, 16 << 16 | 32), (0x1070, 32), (0x1074, tgt),
                (0x1000, 2)]
        run([(0x40000080, 0)] + ssca + [(0x40000080, 0)])
        y = qt.read(tgt, 32 * 16)
        uv = qt.read(tgt + 32 * 16, 32 * 8)
        check('SSCA via the list: Y (4,4), UV rows 0 and 4',
              (y[4 * 32 + 4], uv[0], uv[1], uv[4 * 32]), (24, 0x40, 0xC0, 0x48))

        def fill(w, h, fmt, stride, x0, y0, x1, y1, clip=None):
            run([(0x80000080, 0), (0x08, tgt), (0x0C, stride),
                 (0x10, h << 16 | w), (0x00, 0x80000000 | fmt),
                 (0x18, 0), (0x1C, clip if clip is not None else h << 16 | w),
                 (0x2C, 0xFFFFFFFF), (0x04, 0x00010002),
                 (0x24, y0 << 16 | x0), (0x28, y1 << 16 | x1),
                 (0x80000020, 2), (0xC0000080, 0)])
            qt.writel(NA51068_GM2D + 0xF8, 2)

        # a one-pixel UYVY row: its pixel is the first of a pair, so the
        # row needs 4 bytes; with a stride of 2 nothing is drawn (was: 3
        # bytes written, one into the next row)
        qt.write(tgt, b'\x55' * 8)
        fill(1, 2, 13, 2, 0, 0, 0, 1)
        check('GM2D: a 1-wide UYVY target with stride 2 is refused',
              qt.read(tgt, 8), b'\x55' * 8)
        qt.write(tgt, b'\x55' * 8)
        fill(1, 2, 13, 4, 0, 0, 0, 1)
        check('GM2D: stride 4: U Y V per row, the pair\'s Y1 untouched',
              qt.read(tgt, 8).hex(), '80eb805580eb8055')

        # a source stride shorter than its row: the blit is skipped
        qt.write(tgt, b'\xaa' * (64 * 4))
        run(target(64, 1, 3, 4) +
            [(0x3C, 8), (0x04, 0x00010002), (0x34, src),
             (0x38, 1 << 16 | 16), (0x48, 0), (0x80000030, 3),
             (0xC0000080, 0)])
        qt.writel(NA51068_GM2D + 0xF8, 2)
        check('GM2D: a blit whose source stride is short of a row is '
              'skipped', qt.read(tgt, 64 * 4), b'\xaa' * (64 * 4))
        # a source with nothing behind it (a hole in the map): no pixels
        run(target(64, 1, 3, 4) +
            [(0x3C, 64), (0x04, 0x00010002), (0x34, 0xE0000000),
             (0x38, 1 << 16 | 16), (0x48, 0), (0x80000030, 3),
             (0xC0000080, 0)])
        qt.writel(NA51068_GM2D + 0xF8, 2)
        check('GM2D: a blit whose source read fails writes nothing',
              qt.read(tgt, 64 * 4), b'\xaa' * (64 * 4))

        # a fill of the whole 16-bit plane: only the 64 x 32 target's
        # clip window is walked (was: 2^32 pixels rejected one by one)
        qt.write(tgt, bytes(64 * 32 * 2))
        ok = responsive(qt, lambda: fill(64, 32, 5, 128, 0, 0, 0xFFFF,
                                         0xFFFF, clip=0xFFFF << 16 | 0xFFFF))
        px = struct.unpack('<2048H', qt.read(tgt, 64 * 32 * 2)) if ok else ()
        check('GM2D: a 65536 x 65536 fill returns at once, fills the target',
              (ok, set(px)), (True, {0xFFFF}))
    finally:
        qt.close()


def responsive(qt, fn, secs=20):
    """fn() over the qtest socket, False if QEMU stops answering."""
    qt.sock.settimeout(secs)
    try:
        fn()
        qt.readl(0)
        return True
    except (socket.timeout, OSError):
        return False
    finally:
        qt.sock.settimeout(None)


def test_nt98323_periph(qemu, tmp):
    print('nt98323: GPIO, I2C, DMA, SD, USB, RTC, PWM, IR, thermal, '
          'security engines')
    sd = os.path.join(tmp, 'nt98323-sd.img')
    stick = os.path.join(tmp, 'nt98323-usb.img')
    for f in (sd, stick):
        with open(f, 'wb') as fh:
            fh.truncate(16 << 20)
    mon = os.path.join(tmp, 'nt98323.qmp')
    qt = QTest(qemu, 'nt98323', [
        '-drive', 'if=sd,format=raw,file=' + sd,
        '-drive', 'if=none,id=u,format=raw,file=' + stick,
        '-device', 'usb-storage,drive=u',
        '-qmp', 'unix:%s,server=on,wait=off' % mon])
    try:
        # FTGPIO010 bank 0: an output, an input, a falling-edge interrupt
        g = NA51068_GPIO0
        check('GPIO: FTGPIO010 revision', qt.readl(g + 0x7C), 0x00010A00)
        qt.cmd('irq_intercept_out /machine/gpio0')
        qt.writel(g + 0x08, 1 << 3)
        qt.writel(g + 0x10, 1 << 3)
        check('GPIO: DATASET drives an output, DATAIN reads it back',
              (qt.readl(g + 0x00), qt.readl(g + 0x04) >> 3 & 1), (8, 1))
        check('GPIO: the output line follows', qt.irqs.get(3), True)
        qt.writel(g + 0x14, 1 << 3)
        check('GPIO: DATACLEAR', qt.readl(g + 0x04) >> 3 & 1, 0)
        check('GPIO: an undriven input reads high (pull-up)',
              qt.readl(g + 0x04) >> 7 & 1, 1)
        qt.writel(g + 0x34, 0)                      # edge
        qt.writel(g + 0x3C, 1 << 7)                 # falling
        qt.writel(g + 0x20, 1 << 7)
        qt.cmd('set_irq_in /machine/gpio0 unnamed-gpio-in 7 0')
        check('GPIO: falling edge latched (RAW, MASKED), SPI 31 pending',
              (qt.readl(g + 0x24), qt.readl(g + 0x28),
               na51068_pending(qt, 31)), (0x80, 0x80, True))
        qt.writel(g + 0x2C, 1 << 7)
        check('GPIO: INTRMASK hides it from MASKED and the line',
              (qt.readl(g + 0x28), na51068_pending(qt, 31)), (0, False))
        qt.writel(g + 0x2C, 0)
        qt.writel(g + 0x30, 1 << 7)
        check('GPIO: INTRCLEAR clears the edge',
              (qt.readl(g + 0x24), na51068_pending(qt, 31)), (0, False))
        qt.writel(g + 0x34, 1 << 7)                 # level, low active
        check('GPIO: a level interrupt follows the pin',
              qt.readl(g + 0x24), 0x80)
        qt.cmd('set_irq_in /machine/gpio0 unnamed-gpio-in 7 1')
        check('GPIO: and drops with it', qt.readl(g + 0x24), 0)

        # FTIIC010 0 and its 24C02 at 0x50
        i = NA51068_I2C0
        qt.writel(i, 1)
        check('I2C: RST clears itself', qt.readl(i) & 1, 0)
        check('I2C: bus free, SDA / SCL high',
              (qt.readl(i + 0x04) >> 13 & 1, qt.readl(i + 0x18)), (1, 3))
        sr = [ftiic_byte(qt, 0xA0, start=True), ftiic_byte(qt, 0x10),
              ftiic_byte(qt, 0x5A, stop=True)]
        check('I2C: write 0x5A at 0x10, each byte done (SR DR), then STOP',
              [x & 0xE0 for x in sr], [0x20, 0x20, 0xA0])
        ftiic_byte(qt, 0xA0, start=True)
        ftiic_byte(qt, 0x10)
        ftiic_byte(qt, 0xA1, start=True)
        ftiic_byte(qt, nak=True, stop=True)
        check('I2C: read it back (repeated START, NACK + STOP)',
              qt.readl(i + 0x0C), 0x5A)
        qt.writel(i + 0x0C, 0xB0)
        qt.writel(i, 0x2 | 0x4 | 0x80 | 0x10 | (1 << 9) | (1 << 10))
        check('I2C: nobody at 0x58: BERR, SPI 21 pending',
              (qt.readl(i + 0x04) >> 5 & 3, na51068_pending(qt, 21)),
              (2, True))
        qt.writel(i + 0x04, 0x40)
        check('I2C: SR write-1-to-clear drops the line',
              na51068_pending(qt, 21), False)

        # FTDMAC030: a memcpy of two linked blocks, then a memset
        d = NA51068_DMAC
        src, dst, lld = 0x01000000, 0x01100000, 0x01200000
        data = bytes(range(256)) * 8
        qt.write(src, data)
        ctrl = (2 << 22) | (2 << 25)                # 32-bit both sides
        qt.write(lld, struct.pack('<6I', src + 1024, dst + 1024, 0, ctrl,
                                  256, 0))
        qt.writel(d + 0x104, 0)                     # CFG: TC unmasked
        qt.writel(d + 0x108, src)
        qt.writel(d + 0x10C, dst)
        qt.writel(d + 0x110, lld)
        qt.writel(d + 0x114, 256)                   # 256 words
        qt.writel(d + 0x100, ctrl | (1 << 28) | (1 << 16))
        check('DMA: two linked blocks copied, the channel idle again',
              (qt.read(dst, 2048) == data, qt.readl(d + 0x1C)), (True, 0))
        check('DMA: one terminal count (the first block masks its own), '
              'SPI 14 pending',
              (qt.readl(d + 0x04), na51068_pending(qt, 14)), (1, True))
        qt.writel(d + 0x08, 1)
        check('DMA: TCICR clears it', (qt.readl(d + 0x14),
                                       na51068_pending(qt, 14)), (0, False))
        qt.writel(d + 0x50, 0xA5A55A5A)
        qt.writel(d + 0x124, 1 << 30)               # ch1 CFG: WO (memset)
        qt.writel(d + 0x12C, dst)
        qt.writel(d + 0x130, 0)
        qt.writel(d + 0x134, 64)
        qt.writel(d + 0x120, ctrl | (1 << 16))
        check('DMA: write-only mode fills WO_VALUE (memset)',
              qt.read(dst, 256), struct.pack('<I', 0xA5A55A5A) * 64)
        qt.writel(d + 0x08, 0xFF)
        qt.writel(d + 0x14C, 0xE0000000)            # ch2 to nowhere
        qt.writel(d + 0x148, src)
        qt.writel(d + 0x154, 4)
        qt.writel(d + 0x140, ctrl | (1 << 16))
        check('DMA: a bus error sets the channel\'s error bit',
              qt.readl(d + 0x0C) & 4, 4)

        # SD host: SDHCI 3.0 with a card; vendor registers are storage
        check('SD: capabilities (SDMA, ADMA2, 3.3 V)',
              qt.readl(0xFA600040), 0x057834b4)
        check('SD: card inserted (PRNSTS bit 16)',
              qt.readl(0xFA600024) >> 16 & 1, 1)
        qt.writel(0xFA600100, 0x3F00)
        check('SD: SDC_VENDOR0 keeps writes', qt.readl(0xFA600100), 0x3F00)

        # USB: the two FOTG200 EHCIs; the stick is on the first
        for n, base in enumerate((0xF9100000, 0xF9200000)):
            caps = qt.readl(base)
            check('USB %d: CAPLENGTH 0x10, EHCI 1.00' % n,
                  (caps & 0xFF, caps >> 16), (0x10, 0x0100))
        # -device usb-storage takes the last bus created: host 1, as the
        # kernel and U-Boot find it
        check('USB: the stick is connected (PORTSC), on host 1',
              [qt.readl(b + 0x30) & 1 for b in (0xF9100000, 0xF9200000)],
              [0, 1])
        qt.writel(0xFCF000CC, 0x80)
        check('USB: the PHY window keeps writes', qt.readl(0xFCF000CC), 0x80)

        # RTC (NA51089's nvt-rtc), PWM, IR, thermal
        check('RTC: ready', qt.readl(0xFE88000C) >> 2 & 1, 1)
        p = 0xFE6C0000
        qt.writel(p + 0x14, 12000)                  # 1 ms at 12 MHz
        qt.writel(p + 0x18, 9000)                   # low 750 us
        qt.writel(p + 0x10, (1 << 1) | (1 << 3) | (1 << 8))
        qt.writel(p + 0x04, 1)
        check('PWM: UPDATE clears itself', qt.readl(p + 0x10) >> 1 & 1, 0)
        check('PWM: channel 0 runs 1 ms with 250 us high',
              (qmp(mon, 'qom-get', path='/machine/pwm',
                   property='period-ns0'),
               qmp(mon, 'qom-get', path='/machine/pwm',
                   property='duty-ns0')), (1000000, 250000))
        qt.step(500000)
        cnt = qt.readl(p + 0x1C)
        check('PWM: CNTO counts down through the period',
              5000 <= cnt <= 7000, True)
        qt.writel(p + 0x04, 0)
        check('PWM: stopped, no output',
              qmp(mon, 'qom-get', path='/machine/pwm',
                  property='period-ns0'), 0)
        r = 0xFE540000
        qmp(mon, 'qom-set', path='/machine/ir', property='frame',
            value=0xFD02FF00)
        check('IR: decoder off, a frame is not received',
              qt.readl(r + 0x10) & 7, 0)
        qt.writel(r + 0x1C, 7)
        qt.writel(r + 0x00, 0x15)
        qmp(mon, 'qom-set', path='/machine/ir', property='frame',
            value=0xFD02FF00)
        check('IR: a frame: RD, 32 bits, DATA, SPI 65 pending',
              (qt.readl(r + 0x10), qt.readl(r + 0x14),
               na51068_pending(qt, 65)), (1 | 32 << 3, 0xFD02FF00, True))
        check('IR: the decoder stops after the frame (CTRL EN cleared)',
              qt.readl(r + 0x00), 0x14)
        qt.writel(r + 0x10, 1)
        check('IR: STS write-1-to-clear drops the line',
              na51068_pending(qt, 65), False)
        t = 0xFE2C0000
        check('thermal: off reads 0', qt.readl(t + 0x08), 0)
        qt.writel(t + 0x04, 0xB)
        check('thermal: 45 C = trim 231 + 12 steps of 1.319 C',
              qt.readl(t + 0x08), 243)

        # the security engines, NA51055's: hash IV byte-reversed
        msg = b'abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq' * 2
        check('hash: SHA-1 in two chunks, the IV byte-reversed as '
              'na51068_hash.c writes it',
              hash_chunked_sha1(qt, 0xFEC80000, 0x01300000, msg,
                                True).hex(),
              hashlib.sha1(msg).hexdigest())
        check('crypto and RSA respond (SRAM / status readable)',
              (qt.readl(0xFEC60000) != 0xFFFFFFFF,
               qt.readl(0xFECA0000) != 0xFFFFFFFF), (True, True))
        check('AHBC and the DDR arbiters are storage',
              [qt.writel(a, 0x1234) or qt.readl(a) for a in
               (0xFE840010, 0xFC400010, 0xFD600010)], [0x1234] * 3)
    finally:
        qt.close()
    for f in (sd, stick):
        os.unlink(f)


def test_adc_thermal(qemu, tmp):
    """nvt-adc (NA51089 / NA51055 / NS02501) and nvt-thermal (NS02501)."""
    print('ADC and thermal sensors')
    kernel = os.path.join(tmp, 'kernel.bin')
    open(kernel, 'wb').write(b'\xfe\xff\xff\xea')       # b .
    # machine, ADC base, SPI, the kernel's trim, counts for 45 C / 70 C
    for machine, trim, c45, c70 in (('nt98562', 231, 12, 31),
                                    ('nt98525', 259, 12, 31)):
        mon = os.path.join(tmp, machine + '-adc.qmp')
        qt = QTest(qemu, machine, ['-kernel', kernel, '-qmp',
                                   'unix:%s,server=on,wait=off' % mon])
        a = 0xF0260000
        try:
            check('%s ADC: off, the thermal field reads 0' % machine,
                  qt.readl(a + 0x40) >> 16 & 0x1FF, 0)
            qt.writel(a + 0x08, 0xFF)
            qt.writel(a + 0x00, 0xF | 1 << 23)      # continuous, enabled
            check('%s ADC: thermal = trim %d + counts for 45 C' %
                  (machine, trim), qt.readl(a + 0x40) >> 16 & 0x1FF,
                  trim + c45)
            check('%s ADC: AIN0 reads the 256 input' % machine,
                  qt.readl(a + 0x30), 256)
            qt.step(1500000)
            check('%s ADC: continuous channels ready, SPI 47 pending' %
                  machine, (qt.readl(a + 0x0C) & 0xF, gic_pending(qt, 47)),
                  (0xF, True))
            qt.writel(a + 0x0C, 0xF)
            check('%s ADC: STATUS write-1-to-clear' % machine,
                  qt.readl(a + 0x0C) & 0xF, 0)
            qmp(mon, 'qom-set', path='/machine/adc', property='temperature',
                value=70)
            qmp(mon, 'qom-set', path='/machine/adc', property='ain2',
                value=100)
            check('%s ADC: 70 C and AIN2 = 100 set at run time' % machine,
                  (qt.readl(a + 0x40) >> 16 & 0x1FF, qt.readl(a + 0x38)),
                  (trim + c70, 100))
        finally:
            qt.close()

    # NS02501: the ADC's own layout at 0xF01D0000, the thermal sensor apart
    nand = os.path.join(tmp, 'adc-nand.bin')
    make_boot_image(nand, nand=True)
    qt = QTest(qemu, 'nt98533,flash-file=' + nand)
    a, t = 0xF01D0000, 0xF0260000
    try:
        qt.writel(a + 0x00, 0xF | 1 << 9 | 1 << 23)    # + the bandgap
        qt.step(1500000)
        check('nt98533 ADC: STATUS at 0x90, the bandgap\'s bit 7 too',
              qt.readl(a + 0x90) & 0x8F, 0x8F)
        check('nt98533 ADC: bandgap data at 0x84', qt.readl(a + 0x84), 256)
        qt.writel(a + 0x40, 5 | 2 << 4)                # average AIN2
        check('nt98533 ADC: 0x40 averages the chosen channel',
              qt.readl(a + 0x40) >> 16 & 0x1FF, 256)
        qt.writel(t + 0x04, 0x2B)
        check('nt98533 thermal: 45 C = trim 191 + 30 half-degrees '
              '(the kernel\'s 0xdd)', qt.readl(t + 0x08), 0xDD)
        test_ns02501_hrtimer(qt)
    finally:
        qt.close()
    os.unlink(nand)


def test_ns02501_hrtimer(qt):
    """NS02501's HR timers: 64-bit up-counters at 120 MHz / (CLK_DIV + 1),
    a one-shot that stops at TVAL with SPI 61, a free run that wraps, the
    latch at 0x100, and the clocksource block at 0xF01C0000 (SPI 68)."""
    h, cs = 0xF00C0000, 0xF01C0000
    ns02501_gicd = 0xFFF01000
    def pending(spi):
        n = 32 + spi
        return bool(qt.readl(ns02501_gicd + 0x200 + n // 32 * 4) &
                    1 << n % 32)
    qt.writel(ns02501_gicd + 0x100 + (32 + 61) // 32 * 4, 1 << (32 + 61) % 32)
    qt.writel(h + 0x20, 119)                    # 1 MHz
    qt.writel(h + 0x0C, 1000)
    qt.writel(h + 0x10, 0)
    qt.writel(h + 0x04, 1)
    qt.writel(h + 0x08, 1)                      # one shot
    qt.step(500000)
    check('nt98533 HR timer: 1 MHz, 500 us in it counts 500',
          qt.readl(h + 0x104), 500)
    qt.step(600000)
    check('nt98533 HR timer: one shot stops at TVAL, STS, SPI 61',
          (qt.readl(h + 0x104), qt.readl(h + 0x08) & 1, qt.readl(h) & 1,
           pending(61)), (1000, 0, 1, True))
    qt.writel(h, 1)
    check('nt98533 HR timer: STS write-1-to-clear drops the line',
          (qt.readl(h) & 1, pending(61)), (0, False))
    qt.writel(h + 0x0C, 99)
    qt.writel(h + 0x08, 3)                      # free run, period 100 us
    qt.step(250000)
    check('nt98533 HR timer: free run wraps after TVAL (250 us -> 50)',
          (qt.readl(h + 0x104), qt.readl(h) & 1), (50, 1))
    qt.writel(h + 0x08, 0)
    qt.writel(h + 0x100, 1)
    check('nt98533 HR timer: stopped holds, the latch sets STS bit 1',
          (qt.readl(h + 0x104), qt.readl(h) & 2), (50, 2))
    qt.writel(cs + 0x0C, 0xFFFFFFFF)
    qt.writel(cs + 0x10, 0xFFFFFFFF)
    qt.writel(cs + 0x08, 3)                     # 120 MHz, never wraps
    qt.step(10 ** 9 * 40)
    check('nt98533 clocksource: 40 s at 120 MHz, past 32 bits',
          qt.readl(cs + 0x104) | qt.readl(cs + 0x108) << 32, 4800000000)


def hmp(qemu, args, cmds):
    """Run QEMU with an HMP monitor on stdio; return what it printed."""
    p = subprocess.run([qemu] + args + ['-display', 'none', '-nodefaults',
                                        '-monitor', 'stdio'],
                       input='\n'.join(cmds + ['quit']) + '\n',
                       capture_output=True, text=True, timeout=60)
    return p.stdout + p.stderr


def test_migration(qemu, tmp):
    print('migration')
    for m in ('nt98562', 'nt98566', 'nt98566,sensor=sc401ai'):
        mig = os.path.join(tmp, m.replace(',', '_') + '.mig')
        out = hmp(qemu, ['-M', m, '-S'],
                  ['migrate file:' + mig, 'info migrate'])
        check('%s: state saved' % m, 'completed' in out and
              'Assertion' not in out and os.path.getsize(mig) > 0, True)
        out = hmp(qemu, ['-M', m, '-S', '-incoming', 'file:' + mig],
                  ['info status'])
        check('%s: and loaded back' % m, 'error' not in out.lower() and
              'Assertion' not in out, True)


def test_spi_migration(qemu, tmp):
    """nvt-spi drives its interrupt and "cs" lines again after a load."""
    print('nvt-spi migration')
    mon = os.path.join(tmp, 'spi-mon.sock')
    mig = os.path.join(tmp, 'spi.mig')
    base = NVT_SPI[1][0]
    args = ['-monitor', 'unix:%s,server,nowait' % mon]
    qt = QTest(qemu, 'nt98566', args)
    try:
        spi_setup(qt, base)
        qt.writel(base + 0x1C, SPI_RDRF)
        qt.writel(base + 0x24, 0)               # RDR_FULL: interrupt pending
        check('saved with RDR_FULL enabled and pending, CS low',
              (qt.readl(base + 0x18), spi_cs(qt, base, 0)),
              (SPI_TDRE | SPI_RDRF, False))
        monitor(mon, 'migrate file:' + mig)
        for _ in range(100):
            if 'completed' in monitor(mon, 'info migrate'):
                break
            time.sleep(0.05)
    finally:
        qt.close()
    # qtest intercepts one named line of one device, and reports a line
    # when its level changes from the last one it saw, 0 at first.  The
    # reset puts "cs" high in its view before the load.
    for line, what, want in (
            ('cs', '"cs" is low after the load', False),
            ('sysbus-irq', 'the interrupt line is high after the load',
             True)):
        os.unlink(mon)
        qt = QTest(qemu, 'nt98566', args + ['-incoming', 'defer'])
        try:
            qt.cmd('irq_intercept_out /machine/nvt-spi1 ' + line)
            monitor(mon, 'system_reset')
            qt.readl(base + 0x00)
            before = qt.irqs.get(0)
            monitor(mon, 'migrate_incoming file:' + mig)
            for _ in range(100):
                if 'running' in monitor(mon, 'info status'):
                    break
                time.sleep(0.05)
            check('the registers are loaded back',
                  (qt.readl(base + 0x00), qt.readl(base + 0x1C)),
                  (SPI_EN, SPI_RDRF))
            check(what, (before, qt.irqs.get(0)),
                  (True if line == 'cs' else None, want))
        finally:
            qt.close()


# ---- ms32006 -----------------------------------------------------------------

PTZ = '/machine/ptz-chip'
PTZ_ADDR = 0x10
MS_STEP_600 = 195 * 128 * 1000000000 // 15000000    # ns a step, speed 600


def ms_wr(qt, reg, val):
    """One SMBus block write of a byte, as the vendor code sends it."""
    stream = bytes([PTZ_ADDR << 1, reg, val])
    return i2c_chunk(qt, 3, int.from_bytes(stream, 'little'), start=True,
                     stop=True, base=I2C2)


def ms_rd(qt, reg, n=1):
    """The register number, a repeated START, n bytes."""
    sts = i2c_chunk(qt, 2, PTZ_ADDR << 1 | reg << 8, start=True, base=I2C2)
    if sts & I2C_BERR:
        i2c_chunk(qt, 1, stop=True, base=I2C2)
        return None
    out = b''
    remain = n + 1
    first = True
    while remain:
        k = min(remain, 4)
        remain -= k
        i2c_chunk(qt, k, (PTZ_ADDR << 1 | 1) if first else None,
                  start=first, stop=not remain, nack=not remain, base=I2C2)
        data = qt.readl(I2C2 + 0x10).to_bytes(4, 'little')
        out += data[1 if first else 0:k]
        first = False
    return out[0] if n == 1 else out


def ms_row(qt):
    return ' '.join('%02x' % ms_rd(qt, r) for r in range(16))


def ms_init(qt):
    """ms32006_init() of the stock firmware: reset, motor type, speed 600
    and bit 7 of the period's high byte for each motor."""
    ms_wr(qt, 0, 0x00)
    ms_wr(qt, 0, 0x01)
    qt.step(50 * 1000 * 1000)
    ms_wr(qt, 0, ms_rd(qt, 0) | 0x80)
    for lo in (1, 5):
        ms_wr(qt, lo, 0xC3)
        ms_wr(qt, lo + 1, ms_rd(qt, lo + 1) & 0xC0)
        ms_wr(qt, lo + 1, ms_rd(qt, lo + 1) | 0x80)
    ms_wr(qt, 0, ms_rd(qt, 0) | 0x80)


def ms_go(qt, motor, direction, count, speed=600):
    """_ms32006_move(): period, count, arm and direction, then the run
    bit by read-modify-write."""
    base = 1 + 4 * motor
    period = (15000000 // speed) >> 7
    ms_wr(qt, base, period & 0xFF)
    ms_wr(qt, base + 1, (ms_rd(qt, base + 1) & 0xC0) | (period >> 8))
    ms_wr(qt, base + 2, count & 0xFF)
    ms_wr(qt, base + 3, 0x80 | (0x40 if direction else 0) | (count >> 8))
    ms_wr(qt, 0, ms_rd(qt, 0) | 0x81)
    ms_wr(qt, 9, ms_rd(qt, 9) | (0x40 if motor else 0x80))


def ms_clock(qt, gate=True, pad=True, gpio=False, div=0x13):
    """SP2_CLK: PLL6 over div + 1, its gate, and D_GPIO4's function."""
    qt.writel(CG + 0x24, 3 << 10)
    qt.writel(CG + 0x40, div << 24)
    en = qt.readl(CG + 0x74) & ~(1 << 30)
    qt.writel(CG + 0x74, en | (int(gate) << 30))
    qt.writel(TOP + 0x18, (3 << 10) if pad else 0)
    qt.writel(TOP + 0xD0, (1 << 4) if gpio else 0)


def test_ptz(qemu, tmp):
    print('ms32006 (ptz=ms32006)')
    qt = QTest(qemu, 'nt98566')
    try:
        qt.writel(I2C2 + 0x00, I2C_INTR_ALL)
        check('no ptz= option: nothing at 0x10 on I2C 2', ms_rd(qt, 0) is None,
              True)
    finally:
        qt.close()

    gmon = os.path.join(tmp, 'ptz-global.sock')
    qt = QTest(qemu, 'nt98566,ptz=ms32006',
               ['-qmp', 'unix:%s,server=on,wait=off' % gmon,
                '-global', 'ms32006.travel-a=18000',
                '-global', 'ms32006.travel-b=3000'])
    try:
        check('-global sets the travel, and the head starts in its middle',
              tuple(qmp(gmon, 'qom-get', path=PTZ, property=p)
                    for p in ('travel-a', 'travel-b', 'pos-a', 'pos-b')),
              (18000, 3000, 9000, 1500))
    finally:
        qt.close()

    mon = os.path.join(tmp, 'ptz-mon.sock')
    hmp = os.path.join(tmp, 'ptz-hmp.sock')
    mig = os.path.join(tmp, 'ptz.mig')
    args = ['-qmp', 'unix:%s,server=on,wait=off' % mon,
            '-monitor', 'unix:%s,server=on,wait=off' % hmp,
            '-d', 'guest_errors', '-qtest-log', '/dev/null']
    qt = QTest(qemu, 'nt98566,ptz=ms32006', args)
    get = lambda prop: qmp(mon, 'qom-get', path=PTZ, property=prop)
    pos = lambda: (get('pos-a'), get('pos-b'))
    ms = 1000 * 1000
    try:
        qt.writel(I2C2 + 0x00, I2C_INTR_ALL)
        check('the head starts mid-travel', pos(), (3680, 620))

        # no reference clock yet: the pad is not routed
        check('it answers without its clock', ms_rd(qt, 0), 0)
        ms_init(qt)
        check('no clock: writes are stored, the status bytes read 0',
              ms_row(qt), '81 c3 80 00 00 c3 80 00 00 00 00 00 00 00 00 00')
        ms_go(qt, 0, 0, 120)
        check('no clock: the run bit reads back clear', ms_rd(qt, 9), 0)
        qt.step(300 * ms)
        check('and nothing moved', pos(), (3680, 620))

        ms_clock(qt)
        ms_init(qt)
        check('with SP2_CLK on D_GPIO4, the stock idle row', ms_row(qt),
              '81 c3 80 78 80 c3 80 00 00 00 21 80 00 80 00 00')
        check('16 bytes read at register 0: no auto-increment',
              ms_rd(qt, 0, 16), b'\x81' * 16)
        check('4 bytes at register 1 likewise', ms_rd(qt, 1, 4), b'\xc3' * 4)
        ms_wr(qt, 3, 0x2C)
        check('bit 7 of the register number increments: 0x83 reads 3, 4',
              ms_rd(qt, 0x83, 2), b'\x2c\x80')

        # pan: 120 steps at speed 600, 1.664 ms a step
        ms_go(qt, 0, 0, 120)
        check('pan run: the run bit is set', ms_rd(qt, 9), 0x80)
        check('status 0x90, counter 0', ms_rd(qt, 0x8B, 2), b'\x90\x00')
        qt.step(20 * ms)
        check('20 ms on: 12 steps counted', ms_rd(qt, 0x8B, 2), b'\x90\x0c')
        check('direction 0 moves pan up from 3680', pos(), (3692, 620))
        check('the tilt status stays idle', ms_rd(qt, 0x8D, 2), b'\x80\x00')
        qt.step(119 * MS_STEP_600 - 20 * ms)
        check('one step short of the end: still running',
              (ms_rd(qt, 9), ms_rd(qt, 0x8B, 2)), (0x80, b'\x90\x77'))
        qt.step(MS_STEP_600)
        check('120 steps take 199.68 ms: run bit and running flag clear',
              (ms_rd(qt, 9), ms_rd(qt, 0x8B, 2)), (0, b'\x80\x78'))
        check('pan at 3800', pos(), (3800, 620))
        qt.step(100 * ms)
        check('and it stays there', pos(), (3800, 620))

        ms_go(qt, 0, 1, 300)
        qt.step(300 * MS_STEP_600)
        check('direction 1 moves pan down; the counter is 12 bits',
              (pos(), ms_rd(qt, 0x8B, 2)), ((3500, 620), b'\x81\x2c'))

        # tilt at speed 400: period 292, 0x24 and 0x81 with bit 7 kept
        ms_go(qt, 1, 1, 60, speed=400)
        check('speed 400: registers 5 and 6', (ms_rd(qt, 5), ms_rd(qt, 6)),
              (0x24, 0x81))
        check('tilt run: bit 6, status 0x90', (ms_rd(qt, 9), ms_rd(qt, 0x0D)),
              (0x40, 0x90))
        step = 292 * 128 * 1000000000 // 15000000
        qt.step(30 * step)
        check('half way: tilt direction 1 moves up', pos(), (3500, 650))
        qt.step(30 * step)
        check('60 steps at speed 400 take 149.5 ms',
              (pos(), ms_rd(qt, 9), ms_rd(qt, 0x8D, 2)),
              ((3500, 680), 0, b'\x80\x3c'))
        ms_go(qt, 1, 0, 80, speed=400)
        qt.step(80 * step)
        check('tilt direction 0 moves down', pos(), (3500, 600))

        # both at once
        ms_go(qt, 0, 0, 100)
        ms_wr(qt, 5, 0xC3)
        ms_wr(qt, 6, 0x80)
        ms_wr(qt, 7, 10)
        ms_wr(qt, 8, 0xC0)
        ms_wr(qt, 9, 0x40)                  # the tilt bit alone
        check('both run bits', ms_rd(qt, 9), 0xC0)
        qt.step(50 * ms)
        check('the shorter run ends first', ms_rd(qt, 9), 0x80)
        qt.step(150 * ms)
        check('both done', (pos(), ms_rd(qt, 9)), ((3600, 610), 0))

        # a move as the stock firmware starts it: 20 steps at speed 600,
        # and the rest written at once, at speed 1200, to follow them
        step2 = 97 * 128 * 1000000000 // 15000000
        ms_go(qt, 0, 0, 20)
        ms_go(qt, 0, 0, 100, speed=1200)
        check('a run written during a run is queued: status 0xD0',
              (ms_rd(qt, 9), ms_rd(qt, 0x8B, 2)), (0x80, b'\xd0\x00'))
        qt.step(19 * MS_STEP_600 + MS_STEP_600 // 2)
        check('the first run keeps its own speed', ms_rd(qt, 0x8B, 2),
              b'\xd0\x13')
        qt.step(MS_STEP_600 // 2 + 10 * step2)
        check('then the queued one runs: status 0x90, a new count',
              (ms_rd(qt, 9), ms_rd(qt, 0x8B, 2), pos()[0]),
              (0x80, b'\x90\x0a', 3630))
        qt.step(90 * step2)
        check('both runs done: 120 steps',
              (ms_rd(qt, 9), ms_rd(qt, 0x8B, 2), pos()[0]),
              (0, b'\x80\x64', 3720))
        ms_go(qt, 0, 1, 120)
        qt.step(120 * MS_STEP_600)

        # _ms32006_stop(): the stop bit, a run of no steps, the bit off
        ms_go(qt, 0, 0, 20)
        ms_go(qt, 0, 0, 4075, speed=1200)
        qt.step(20 * MS_STEP_600 + 100 * step2)
        ms_wr(qt, 0, 0x85)
        check('a jog stopped 120 steps in: the stop bit ends the run',
              (pos()[0], ms_rd(qt, 9), ms_rd(qt, 0x8B, 2)),
              (3720, 0, b'\x80\x64'))
        ms_wr(qt, 9, 0x80)
        check('and holds the motor while it is set', ms_rd(qt, 9), 0)
        ms_wr(qt, 3, 0)
        ms_wr(qt, 4, 0x80)
        ms_wr(qt, 0, 0x81)
        ms_wr(qt, 9, ms_rd(qt, 9) | 0x80)
        check('a run of no steps clears the counter',
              (ms_rd(qt, 9), ms_rd(qt, 0x8B, 2)), (0, b'\x80\x00'))
        qt.step(500 * ms)
        check('the head stays where it stopped', pos(), (3720, 610))
        ms_go(qt, 0, 0, 30)
        ms_wr(qt, 0, 0x83)
        qt.step(30 * MS_STEP_600)
        check('the other stop bit leaves this motor alone',
              (pos()[0], ms_rd(qt, 0)), (3750, 0x83))
        ms_wr(qt, 0, 0x81)
        ms_go(qt, 0, 1, 150)
        qt.step(150 * MS_STEP_600)
        ms_wr(qt, 3, 50)
        ms_wr(qt, 4, 0x00)
        ms_wr(qt, 9, 0x80)
        check('a run without the arm bit does not start', ms_rd(qt, 9), 0)

        # end stops: the chip runs the full count, the head does not
        qmp(mon, 'qom-set', path=PTZ, property='pos-a', value=100)
        ms_go(qt, 0, 1, 300)
        qt.step(300 * MS_STEP_600)
        check('300 steps toward 0 from 100: stopped at 0, 200 lost',
              (pos()[0], get('lost-a')), (0, 200))
        check('the chip counted all 300', ms_rd(qt, 0x8B, 2), b'\x81\x2c')
        qmp(mon, 'qom-set', path=PTZ, property='pos-a', value=7300)
        ms_go(qt, 0, 0, 100)
        qt.step(100 * MS_STEP_600)
        check('and the far stop is 7360', (pos()[0], get('lost-a')),
              (7360, 40))
        qmp(mon, 'qom-set', path=PTZ, property='pos-b', value=1200)
        ms_go(qt, 1, 1, 100)
        qt.step(100 * MS_STEP_600)
        check('tilt stops at 1240', (pos()[1], get('lost-b')), (1240, 60))
        err = qmp(mon, 'qom-set', path=PTZ, property='pos-b', value=1241)
        check('a position outside the travel is refused', 'desc' in err, True)
        qmp(mon, 'qom-set', path=PTZ, property='pos-a', value=3680)
        qmp(mon, 'qom-set', path=PTZ, property='pos-b', value=620)

        # the reference clock sets the step time
        ms_clock(qt, div=0x27)                      # 7.5 MHz
        ms_go(qt, 0, 0, 100)
        qt.step(100 * MS_STEP_600)
        check('at 7.5 MHz the same run is half done', (pos()[0], ms_rd(qt, 9)),
              (3730, 0x80))
        qt.step(100 * MS_STEP_600)
        check('and done after twice the time', (pos()[0], ms_rd(qt, 9)),
              (3780, 0))
        ms_clock(qt)

        # the gate closed mid-run, then a start with it closed
        ms_go(qt, 0, 1, 100)
        qt.step(50 * MS_STEP_600)
        ms_clock(qt, gate=False)
        check('the clock gated mid-run: the run is dropped',
              (pos()[0], ms_rd(qt, 9), ms_rd(qt, 0x0B) & 0x10), (3730, 0, 0))
        check('register 0x0A reads 0, the status byte keeps bit 7',
              (ms_rd(qt, 0x0A), ms_rd(qt, 0x0B) & 0x80), (0, 0x80))
        ms_go(qt, 0, 1, 100)
        check('gate closed (CG 0x74 bit 30): run bit clear at once',
              ms_rd(qt, 9), 0)
        qt.step(300 * ms)
        check('nothing moved', pos(), (3730, 620))
        ms_init(qt)
        check('a reset without the clock leaves the status bytes 0',
              ms_row(qt), '81 c3 80 64 c0 c3 80 64 c0 00 00 00 00 00 00 00')
        ms_clock(qt, pad=False)
        ms_init(qt)
        ms_go(qt, 1, 1, 50)
        qt.step(300 * ms)
        check('gate open, pad not SP2_CLK (TOP 0x18 [11:10]): dormant',
              (ms_rd(qt, 9), ms_rd(qt, 0x0A), ms_rd(qt, 0x0D), pos()),
              (0, 0, 0, (3730, 620)))
        ms_clock(qt, gpio=True)
        ms_go(qt, 1, 1, 50)
        qt.step(300 * ms)
        check('pad function set but D_GPIO4 a GPIO (TOP 0xD0 bit 4): dormant',
              (ms_rd(qt, 9), ms_rd(qt, 0x0A), pos()), (0, 0, (3730, 620)))
        ms_clock(qt)
        ms_init(qt)
        check('the clock back and the chip set up again: idle row',
              ms_row(qt), '81 c3 80 64 c0 c3 80 32 c0 00 21 80 00 80 00 00')
        ms_go(qt, 1, 1, 50)
        check('and it runs', ms_rd(qt, 9), 0x40)
        qt.step(50 * MS_STEP_600)
        check('tilt up 50', (pos(), ms_rd(qt, 9)), ((3730, 670), 0))

        # the IR-cut coil: one bit for about 300 ms, then 0
        check('filter position unknown at first',
              (get('ircut'), get('ircut-pos')), ('off', 'unknown'))
        ms_wr(qt, 9, 0x08)
        qt.step(300 * ms)
        check('bit 3: the day coil, energised for 300 ms so far',
              (get('ircut'), get('ircut-pos'), get('ircut-on-ms'),
               ms_rd(qt, 9)), ('day', 'day', 300, 0x08))
        ms_wr(qt, 9, 0x00)
        check('coil off, the filter stays, the pulse was 300 ms',
              (get('ircut'), get('ircut-pos'), get('ircut-last-ms'),
               get('ircut-on-ms')), ('off', 'day', 300, 0))
        ms_wr(qt, 9, 0x04)
        ms_go(qt, 0, 0, 10)
        check('bit 2: night; a run started meanwhile keeps the coil bit',
              (get('ircut'), ms_rd(qt, 9)), ('night', 0x84))
        qt.step(380 * ms)
        ms_wr(qt, 9, 0x00)
        check('night pulse done, two pulses so far',
              (get('ircut-pos'), get('ircut-last-ms'), get('ircut-pulses'),
               pos()[0]), ('night', 380, 2, 3740))
        errlog = os.path.join(qt.dir, 'qemu.err')
        check('no guest error so far', 'ms32006' in open(errlog).read(),
              False)
        ms_wr(qt, 9, 0x0C)
        check('both coil bits: the filter stays, a guest error',
              (get('ircut'), get('ircut-pos'),
               'both IR-cut coil bits' in open(errlog).read()),
              ('both', 'night', True))
        ms_wr(qt, 9, 0x00)
        ms_wr(qt, 9, 0x08)
        qt.step(999 * ms)
        check('a coil on for 999 ms: nothing logged',
              'energised' in open(errlog).read(), False)
        qt.step(2 * ms)
        check('past 1 s: a guest error',
              'coil (day) has been energised for 1000 ms' in
              open(errlog).read(), True)
        ms_wr(qt, 9, 0x00)

        # a machine reset: the chip forgets, the head does not
        ms_go(qt, 0, 0, 4000)
        qt.step(1000 * MS_STEP_600)
        monitor(hmp, 'system_reset')
        qt.writel(I2C2 + 0x00, I2C_INTR_ALL)
        check('machine reset mid-run: registers clear, the head stays put',
              (ms_row(qt), pos(), get('ircut-pos')),
              ('00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00',
               (4740, 670), 'day'))

        # migration mid-run
        ms_clock(qt)
        ms_init(qt)
        ms_go(qt, 0, 1, 4000)
        ms_go(qt, 0, 0, 500)
        now = int(qt.cmd('clock_step %d' % (1000 * MS_STEP_600)).split()[1])
        ms_wr(qt, 9, 0x04)                  # raw, as the stock IR-cut code
        check('before migrating: 1000 of 4000 steps, a run queued behind '
              'them, the night coil on',
              (pos(), ms_rd(qt, 9), ms_rd(qt, 0x8B, 2)),
              ((3740, 670), 0x84, b'\xd3\xe8'))
        monitor(hmp, 'migrate file:' + mig)
        for _ in range(100):
            if 'completed' in monitor(hmp, 'info migrate'):
                break
            time.sleep(0.05)
    finally:
        qt.close()
    for p in (mon, hmp):
        os.unlink(p)
    qt = QTest(qemu, 'nt98566,ptz=ms32006', args + ['-incoming', 'file:' + mig])
    try:
        for _ in range(100):
            if 'running' in monitor(hmp, 'info status'):
                break
            time.sleep(0.05)
        qt.cmd('clock_set %d' % now)                # qtest's clock restarts
        check('migrated mid-run: position, run bit, counter, coil',
              (pos(), ms_rd(qt, 9), ms_rd(qt, 0x8B, 2), get('ircut'),
               get('ircut-pos')),
              ((3740, 670), 0x84, b'\xd3\xe8', 'night', 'night'))
        check('the reference clock is still there', ms_rd(qt, 0x0A), 0x21)
        qt.step(500 * MS_STEP_600)
        errlog = os.path.join(qt.dir, 'qemu.err')
        check('the run goes on at the same rate; the coil on for 832 ms',
              (pos(), get('ircut-on-ms'), 'energised' in open(errlog).read()),
              ((3240, 670), 832, False))
        qt.step(2499 * MS_STEP_600)
        check('to one step before its end', (pos(), ms_rd(qt, 9)),
              ((741, 670), 0x84))
        qt.step(MS_STEP_600)
        check('it ends on time and the queued run starts',
              (pos(), ms_rd(qt, 9), ms_rd(qt, 0x8B, 2)),
              ((740, 670), 0x84, b'\x90\x00'))
        qt.step(500 * MS_STEP_600)
        check('and runs its 500 steps the other way',
              (pos(), ms_rd(qt, 9), ms_rd(qt, 0x8B, 2)),
              ((1240, 670), 0x04, b'\x81\xf4'))
        check('the coil timer came along: a guest error past 1 s',
              'energised' in open(errlog).read(), True)
        ms_wr(qt, 9, 0x00)
        ms_clock(qt, gate=False)
        ms_go(qt, 0, 0, 10)
        check('and the clock path still follows the gate', ms_rd(qt, 9), 0)
    finally:
        qt.close()
    os.unlink(mig)


def test_ptz_option(qemu, qemu_aarch64):
    """ptz= and lens= on the machines that cannot attach the head or lens"""
    print('ptz= and lens= outside the NT9856x machines')
    for opt in ('ptz=ms32006', 'lens=an41908'):
        for q, m in ((qemu, 'nt98533'), (qemu, 'nt98528'),
                     (qemu_aarch64, 'nt98332')):
            if not os.path.exists(q):
                continue
            try:
                out = subprocess.run([q, '-M', m + ',' + opt, '-display',
                                      'none', '-nodefaults'],
                                     capture_output=True, text=True,
                                     timeout=10)
                refused = (out.returncode == 1 and
                           opt.split('=')[0] in out.stderr)
            except subprocess.TimeoutExpired:
                refused = False                 # it started without one
            check('%s,%s is refused' % (m, opt), refused, True)
    out = subprocess.run([qemu, '-M', 'nt98566,lens=an41908', '-global',
                          'an41908.travel-ab=3000000000', '-display', 'none',
                          '-nodefaults'],
                         capture_output=True, text=True, timeout=10)
    check('an41908 travel-ab above INT32_MAX is refused',
          out.returncode == 1 and 'travel-ab' in out.stderr, True)


def test_board_e340(qemu, tmp):
    print('board=reolink-ipc-566sd664m5mp')
    e340 = ',board=reolink-ipc-566sd664m5mp'
    # options, reset key, ptz and lens chips, board and sensor read back
    for opts, key, chips, board, sensor in (
            ('', 0, [False, False], 'none', ''),
            (e340, 1, [True, True], e340[7:], 'os05a10'),
            (e340 + ',ptz=none,lens=none', 1, [False, False], e340[7:],
             'os05a10')):
        mon = os.path.join(tmp, 'board-mon.sock')
        qt = QTest(qemu, 'nt98566' + opts,
                   ['-qmp', 'unix:%s,server=on,wait=off' % mon])
        try:
            got = [isinstance(qmp(mon, 'qom-get', path=p, property='type'),
                              str)
                   for p in ('/machine/ptz-chip', '/machine/lens-chip')]
            check('nt98566%s: reset key, ptz and lens chips' % opts,
                  (qt.readl(GPIO + 0x1C) >> 1 & 1, got), (key, chips))
            check('nt98566%s: board and sensor read back' % opts,
                  (qmp(mon, 'qom-get', path='/machine', property='board'),
                   qmp(mon, 'qom-get', path='/machine', property='sensor')),
                  (board, sensor))
        finally:
            qt.close()
        os.unlink(mon)



def test_board_e1pro(qemu, tmp):
    print('board=reolink-e1-pro')
    e1 = ',board=reolink-e1-pro'
    for opts, chips, sensor in (
            (e1, [True, False], 'gc5603'),
            (e1 + ',ptz=none', [False, False], 'gc5603'),
            (e1 + ',sensor=os05a10', [True, False], 'os05a10')):
        mon = os.path.join(tmp, 'board-e1-mon.sock')
        qt = QTest(qemu, 'nt98566' + opts,
                   ['-qmp', 'unix:%s,server=on,wait=off' % mon])
        try:
            got = [isinstance(qmp(mon, 'qom-get', path=p, property='type'),
                              str)
                   for p in ('/machine/ptz-chip', '/machine/lens-chip')]
            check('nt98566%s: ptz chip, no lens' % opts, got, chips)
            check('nt98566%s: board and sensor read back' % opts,
                  (qmp(mon, 'qom-get', path='/machine', property='board'),
                   qmp(mon, 'qom-get', path='/machine', property='sensor')),
                  ('reolink-e1-pro', sensor))
        finally:
            qt.close()
        os.unlink(mon)


def imx415_answers(qt):
    """ipcinfo's probe: the sensor's 7-bit 0x1A, an empty write."""
    sts = i2c_chunk(qt, 2, 0x1A << 1, start=True, stop=True)
    if sts & I2C_BERR:
        i2c_chunk(qt, 1, stop=True)             # i2c_nvtim_handle_nack()
        return False
    return True


# ---- an41908 -----------------------------------------------------------------

LENS = '/machine/lens-chip'
LENS_SPI = NVT_SPI[1][0]
LENS_VD = 0xE0 + 3                  # DSI_GPIO 3, the stock fz_vd_pin 227
LENS_UNIT = 156 * 24 * 10**9 / 27e6     # ns a PSUM unit at INTCT 0x9C
LENS_DT = 2 * 8192 * 10**9 / 27e6       # DT1 1 + DT2 1, ns

# The stock driver's register writes at start-up, in its order
# (nvt_mtr_an41908.ko an41908_open(), from a trace of it).
LENS_INIT = ((0x00, 0x0064), (0x01, 0xA000), (0x02, 0x0300), (0x03, 0x0210),
             (0x04, 0x6048), (0x05, 0x0328), (0x06, 0), (0x07, 0),
             (0x08, 0), (0x09, 0), (0x0A, 0), (0x0B, 0x0080),
             (0x0E, 0x1200), (0x20, 0x5501), (0x21, 0x0087), (0x22, 0x0001),
             (0x23, 0x3737), (0x24, 0), (0x25, 0x009D), (0x27, 0x0001),
             (0x28, 0x3737), (0x29, 0), (0x2A, 0x0139), (0x2C, 0))


def lens_frame(qt, data, select=True):
    """One CS-high frame, as the stock driver sends it through the
    controller: SPICS_VALUE up, four bytes per TDR write while four are
    left, then single bytes, SPICS_VALUE down.  Returns the bytes read."""
    qt.writel(LENS_SPI + 0x00, SPI_EN | (SPI_CS if select else 0))
    rx = b''
    while data:
        k = 4 if len(data) >= 4 else 1
        word = spi_word(qt, LENS_SPI, int.from_bytes(data[:k], 'little'),
                        packets=k)
        rx += word.to_bytes(4, 'little')[:k]
        data = data[k:]
    qt.writel(LENS_SPI + 0x00, SPI_EN)
    return rx


def lens_wr(qt, *regs):
    """Registers written in one frame, three bytes each."""
    lens_frame(qt, b''.join(bytes([a, v & 0xFF, v >> 8]) for a, v in regs))


def lens_rd(qt, a):
    rx = lens_frame(qt, bytes([a | 0x40, 0, 0]))
    return rx[1] | rx[2] << 8


def lens_setup(qt):
    """The controller in the stock driver's mode: 8 bits, LSB first,
    mode 3, the CS pin low between frames; the VD_FZ pin an output."""
    spi_setup(qt, LENS_SPI, lsb=True)
    qt.writel(LENS_SPI + 0x00, SPI_EN)
    qt.writel(GPIO + 0x3C, qt.readl(GPIO + 0x3C) | 1 << 3)


def lens_vd(qt, level=None):
    """mdrv_write_2_spi(): the VD_FZ pin raised and dropped at once."""
    for lv in ((1, 0) if level is None else (level,)):
        qt.writel(GPIO + (0x5C if lv else 0x7C), 1 << 3)


def test_lens(qemu, tmp):
    print('an41908 (lens=an41908)')
    qt = QTest(qemu, 'nt98566')
    try:
        lens_setup(qt)
        lens_wr(qt, (0x20, 0x5501))
        check('no lens= option: nothing answers on SPI 1',
              lens_rd(qt, 0x20), 0)
    finally:
        qt.close()

    mon = os.path.join(tmp, 'lens-mon.sock')
    qt = QTest(qemu, 'nt98566,lens=an41908',
               ['-qmp', 'unix:%s,server=on,wait=off' % mon])
    get = lambda prop: qmp(mon, 'qom-get', path=LENS, property=prop)
    pos = lambda: (get('zoom'), get('focus'))
    try:
        check('the lens starts mid-travel', pos(), (8352, 15500))
        lens_setup(qt)
        for a, v in LENS_INIT:
            lens_wr(qt, (a, v))
            lens_vd(qt)
        check('the stock start-up writes all read back',
              [lens_rd(qt, a) for a, _ in LENS_INIT], [v for _, v in LENS_INIT])
        check('and move nothing', pos(), (8352, 15500))

        # focus: PSUM 240 at INTCT 0x9C, started by VD_FZ falling
        lens_wr(qt, (0x20, 0x5501), (0x2A, 0x009C))
        lens_wr(qt, (0x29, 0x34F0), (0x28, 0xB8B8))
        lens_vd(qt)
        qt.step(int(LENS_DT + 240 * LENS_UNIT) - 1000)
        check('one unit short of PSUM 240: still moving',
              (get('focus'), get('moving-cd')), (15261, True))
        qt.step(2000)
        check('PSUM 240 in 33.28 ms after the waits',
              (pos(), get('moving-cd')), ((8352, 15260), False))
        lens_wr(qt, (0x29, 0x3400), (0x28, 0x3737))
        lens_vd(qt)

        # zoom: the stock homing direction, on the inverted AB channel
        lens_wr(qt, (0x25, 0x009C), (0x24, 0x35F0), (0x23, 0xB8B8))
        lens_vd(qt)
        qt.step(40 * 1000 * 1000)
        check('zoom: CCWCW set counts down 240', pos(), (8112, 15260))
        lens_wr(qt, (0x24, 0x3400), (0x23, 0x3737))
        lens_vd(qt)

        qmp(mon, 'qom-set', path=LENS, property='focus', value=100)
        lens_wr(qt, (0x29, 0x34F0), (0x28, 0xB8B8))
        lens_vd(qt)
        qt.step(40 * 1000 * 1000)
        check('focus driven 240 units toward a stop 100 away: at 0, 140 '
              'lost', (get('focus'), get('lost-cd')), (0, 140))
    finally:
        qt.close()
    os.unlink(mon)


def monitor(sock_path, line):
    """One HMP command on a -monitor unix socket; returns what it said."""
    s = socket.socket(socket.AF_UNIX)
    for _ in range(100):
        try:
            s.connect(sock_path)
            break
        except OSError:
            time.sleep(0.05)
    f = s.makefile('rw', buffering=1)
    f.readline()                                # the banner
    f.write(line + '\n')
    f.flush()
    out = ''
    s.settimeout(5)
    try:
        while not out.rstrip().endswith('(qemu)') or line not in out:
            out += f.read(1)
    except socket.timeout:
        pass
    s.close()
    return out


def ddc_nvt_i2c(qt, base, offset, n):
    """n EDID bytes from offset over nvt-i2c (NA51103): the word offset
    written, then a read; None when 0x50 does not answer."""
    sts = i2c_write(qt, 0x50, [offset], base=base)
    if sts & I2C_BERR:
        return None
    sts, data = i2c_read(qt, 0x50, n, base=base)
    return data


def ddc_ftiic(qt, base, offset, n):
    """The same over FTIIC010 (NA51068)."""
    if ftiic_byte(qt, 0xA0, start=True, base=base) & 0x40:
        return None
    ftiic_byte(qt, offset, base=base)
    if ftiic_byte(qt, 0xA1, start=True, base=base) & 0x40:
        return None
    out = b''
    for i in range(n):
        ftiic_byte(qt, nak=i == n - 1, stop=i == n - 1, base=base)
        out += bytes([qt.readl(base + 0x0C) & 0xFF])
    return out


def test_hdmi_hotplug(qemu, machine, hdmi, ddc_read, plugged, tmp):
    """nvt-hdmi's monitor: hotplug and edid set at run time (HMP qom-set),
    the status and interrupt bits nvt_hdmi20 takes, the EDID on the DDC
    bus (nvt-hdmi-ddc at 0x50) answering only while a monitor is in, a
    swap dropping hotplug for 200 ms"""
    print('%s: HDMI hotplug and EDID (nvt-hdmi, nvt-hdmi-ddc)' % machine)
    mon = os.path.join(tmp, machine + '-hdmi.mon')
    qt = QTest(qemu, machine, ['-monitor', 'unix:%s,server=on,wait=off' % mon])

    def hpd():
        return qt.readl(hdmi) >> 13 & 3

    def edid(n=128, offset=0):
        return ddc_read(qt, offset, n)

    def edid_ok(b):
        return b is not None and b[:8] == bytes([0] + [0xFF] * 6 + [0]) and \
            sum(b[:128]) & 0xFF == 0

    try:
        qt.cmd('irq_intercept_out /machine/hdmi sysbus-irq')
        check('at reset: hotplug %s' % ('on' if plugged else 'off'),
              hpd(), 3 if plugged else 0)
        check('the DDC answers only with a monitor in',
              edid_ok(edid()), plugged)
        monitor(mon, 'qom-set /machine/hdmi hotplug off')
        qt.writel(hdmi + 0x20, 0xFF)
        qt.writel(hdmi + 0x24, 6)                   # hotplug, receiver sense
        check('unplugged: bits 13 / 14 clear, no DDC',
              (hpd(), edid()), (0, None))
        monitor(mon, 'qom-set /machine/hdmi edid hdmi-1080p')
        check('a new EDID while out: no interrupt',
              (qt.readl(hdmi + 0x20) & 6, qt.irqs.get(0, False)), (0, False))
        monitor(mon, 'qom-set /machine/hdmi hotplug on')
        check('plugged in: bits 13 / 14, interrupt bits 1 and 2, the line',
              (hpd(), qt.readl(hdmi + 0x20) & 6, qt.irqs.get(0, False)),
              (3, 6, True))
        qt.writel(hdmi + 0x20, 6)
        check('written 1 to clear: the line drops',
              (qt.readl(hdmi + 0x20) & 6, qt.irqs.get(0, False)), (0, False))
        b = edid(256)
        check('hdmi-1080p: two blocks, both checksums', (edid_ok(b),
              b and b[126], b and sum(b[128:]) & 0xFF), (True, 1, 0))
        dtd = b[54:72]
        check('its preferred timing 1920x1080, 148.5 MHz',
              (dtd[2] | (dtd[4] >> 4) << 8, dtd[5] | (dtd[7] >> 4) << 8,
               dtd[0] | dtd[1] << 8), (1920, 1080, 14850))
        check('the CEA block: VIC 16 native first, the HDMI VSDB',
              (b[128], b[132] >> 5, b[133], bytes(b[134 + (b[132] & 31) - 1:
                                                     134 + (b[132] & 31) + 3])),
              (2, 2, 0x80 | 16, bytes([0x65, 0x03, 0x0C, 0x00])))
        monitor(mon, 'qom-set /machine/hdmi edid dvi-1024x768')
        check('another monitor while plugged in: hotplug drops at once, '
              'with the interrupt', (hpd(), qt.readl(hdmi + 0x20) & 4,
                                     edid()), (0, 4, None))
        qt.writel(hdmi + 0x20, 6)
        qt.step(199 * 1000 * 1000)
        check('still out at 199 ms', hpd(), 0)
        qt.step(2 * 1000 * 1000)
        check('back at 200 ms, the interrupt again', (hpd(),
              qt.readl(hdmi + 0x20) & 4, qt.irqs.get(0, False)), (3, 4, True))
        b = edid()
        dtd = b[54:72]
        check('dvi-1024x768: one block, 1024x768, no extension',
              (edid_ok(b), b[126], dtd[2] | (dtd[4] >> 4) << 8,
               dtd[5] | (dtd[7] >> 4) << 8), (True, 0, 1024, 768))
        qt.writel(hdmi + 0x20, 6)
        monitor(mon, 'qom-set /machine/hdmi edid none')
        qt.step(300 * 1000 * 1000)
        check('edid none: plugged in, DDC silent', (hpd(), edid()),
              (3, None))
        monitor(mon, 'qom-set /machine/hdmi edid qemu')
        qt.step(300 * 1000 * 1000)
        b = edid()
        dtd = b[54:72]
        check('edid qemu: QEMU\'s generated EDID, 1280x800 preferred',
              (edid_ok(b), dtd[2] | (dtd[4] >> 4) << 8,
               dtd[5] | (dtd[7] >> 4) << 8), (True, 1280, 800))
        out = monitor(mon, 'qom-set /machine/hdmi edid foo')
        check('an unknown EDID is refused', 'Error' in out, True)
        monitor(mon, 'qom-set /machine/hdmi hotplug off')
        check('unplugged again: interrupt bit 2', (hpd(),
              qt.readl(hdmi + 0x20) & 4), (0, 4))
    finally:
        qt.close()


def test_imx415_power(qemu, tmp):
    """OpenIPC/firmware#1889: the XM IVG-N8S IMX415 answers only with XCLR
    (S_GPIO 1) high and its INCK gate (CLK_EN0 bit 2) open, and keeps that
    across a migration."""
    print('IMX415 power gating (sensor=imx415)')
    mon = os.path.join(tmp, 'imx415-mon.sock')
    mig = os.path.join(tmp, 'imx415.mig')
    bank, bit = 0x08, 1 << 1                    # S_GPIO 1: bank 2
    qt = QTest(qemu, 'nt98566,sensor=imx415',
               ['-monitor', 'unix:%s,server,nowait' % mon])
    try:
        qt.writel(I2C0 + 0x00, I2C_INTR_ALL)
        check('held in reset: NACK', imx415_answers(qt), False)
        qt.writel(GPIO + 0x20 + bank, bit)      # DIR: output
        qt.writel(GPIO + 0x40 + bank, bit)      # SET: XCLR high
        check('XCLR released, INCK on: ACK', imx415_answers(qt), True)
        i2c_write(qt, 0x1A, [0x30, 0x24, 0x5A])
        qt.writel(CG + 0x70, qt.readl(CG + 0x70) & ~(1 << 2))
        check('its clock gated: NACK', imx415_answers(qt), False)
        out = monitor(mon, 'migrate file:' + mig)
        for _ in range(100):
            if 'completed' in monitor(mon, 'info migrate'):
                break
            time.sleep(0.05)
    finally:
        qt.close()
    os.unlink(mon)
    qt = QTest(qemu, 'nt98566,sensor=imx415',
               ['-monitor', 'unix:%s,server,nowait' % mon,
                '-incoming', 'file:' + mig])
    try:
        for _ in range(100):
            if 'running' in monitor(mon, 'info status'):
                break
            time.sleep(0.05)
        check('migrated with the clock gated: still NACK',
              imx415_answers(qt), False)
        qt.writel(CG + 0x70, qt.readl(CG + 0x70) | (1 << 2))
        check('the gate reopened: ACK', imx415_answers(qt), True)
        i2c_write(qt, 0x1A, [0x30, 0x24], stop=False)
        sts, data = i2c_read(qt, 0x1A, 1)
        check('and the VMAX byte written before migration is kept',
              data, b'\x5a')
        qt.writel(GPIO + 0x60 + bank, bit)      # CLR: XCLR low
        qt.writel(GPIO + 0x40 + bank, bit)
        i2c_write(qt, 0x1A, [0x30, 0x24], stop=False)
        sts, data = i2c_read(qt, 0x1A, 1)
        check('an XCLR pulse resets it', data, b'\xff')
    finally:
        qt.close()


def test_loader_models(qemu, tmp):
    """The real-loader boot's models: nvt-bootrom, nvt-ddrc, NA51055's
    release window, nvt-gzip and the FTTMR010's count-up mode."""
    print('first-stage loader: ROM, DDR training, GZIP, udelay timer')
    # A loader in the NA51089 header (entry, load address, size at 0x24)
    # that calls the ROM's table: debug_msg(str), then Dec2HexStr(value).
    sram = 0xF07C0000
    code = [0xE59F001C, 0xE59F301C, 0xE5933000, 0xE12FFF33,    # 0x40
            0xE59F0014, 0xE59F3014, 0xE5933000, 0xE12FFF33,    # 0x50
            0xEAFFFFFE,                                         # 0x60 b .
            sram + 0x80, 0x7FD8, 0x1234ABCD, 0x7FEC]            # 0x64
    ldr = bytearray(0x100)
    struct.pack_into('<II', ldr, 0, sram + 0x40, sram)
    struct.pack_into('<I', ldr, 0x24, len(ldr))
    struct.pack_into('<%dI' % len(code), ldr, 0x40, *code)
    ldr[0x80:0x89] = b'ROM-OK\r\n\0'
    img = os.path.join(tmp, 'ldr.bin')
    open(img, 'wb').write(bytes(ldr) + b'\xff' * ((8 << 20) - len(ldr)))
    uart = os.path.join(tmp, 'ldr.txt')
    p = subprocess.Popen([qemu, '-M', 'nt98562,flash-file=' + img,
                          '-display', 'none', '-nodefaults',
                          '-serial', 'file:' + uart],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(3)
    p.kill()
    p.wait()
    check('the ROM runs the loader from SRAM; its debug_msg and Dec2HexStr',
          open(uart, 'rb').read(), b'ROM-OK\r\n1234ABCD')
    # lzma_inflate(in, in_size, out, out_size, tmp, tmp_size) returns the
    # length it unpacked: NA51090's loader checks it against its header
    payload = bytes(random.Random(51090).randrange(256) for _ in range(3000))
    stream = lzma.compress(payload, format=lzma.FORMAT_ALONE)
    code = [0xE59F003C, 0xE59F103C, 0xE59F203C, 0xE59F303C, 0xE59F403C,
            0xE3A05801, 0xE92D0030, 0xE3A06C7F, 0xE38660D0, 0xE5966000,
            0xE12FFF36, 0xE28DD008, 0xE3A06C7F, 0xE38660EC, 0xE5966000,
            0xE12FFF36, 0xEAFFFFFE,
            sram + 0x200, len(stream), 0x100000, len(payload), 0x200000]
    ldr = bytearray(0x200 + len(stream))
    struct.pack_into('<II', ldr, 0, sram + 0x40, sram)
    struct.pack_into('<I', ldr, 0x24, len(ldr))
    struct.pack_into('<%dI' % len(code), ldr, 0x40, *code)
    ldr[0x200:] = stream
    open(img, 'wb').write(bytes(ldr) + b'\xff' * ((8 << 20) - len(ldr)))
    p = subprocess.Popen([qemu, '-M', 'nt98562,flash-file=' + img,
                          '-display', 'none', '-nodefaults',
                          '-serial', 'file:' + uart],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(3)
    p.kill()
    p.wait()
    check('the ROM\'s lzma_inflate returns the length it unpacked',
          open(uart, 'rb').read(), b'%08X' % len(payload))
    out = subprocess.run([qemu, '-M', 'nt98562,flash-file=%s,loader=off' % img,
                          '-display', 'none', '-nodefaults', '-S'],
                         capture_output=True, text=True, timeout=30)
    check('loader=off: the stand-in, which wants a device tree',
          out.returncode == 1 and 'novatek:' in out.stderr, True)

    # nvt-ddrc: NA51089's controller and PHY
    qt = QTest(qemu, 'nt98562')
    try:
        qt.writel(0xF0000004, 0x0F)
        check('DDRC 0x04: the command bits clear, their done bits read set',
              qt.readl(0xF0000004), 0x700)
        qt.writel(0xF0000020, 0x13)
        check('DDRC 0x20: the training run clears itself',
              qt.readl(0xF0000020), 0x10)
        check('PHY 0x2DC bit 7: the calibration done',
              qt.readl(0xF00012DC) & 0x80, 0x80)
    finally:
        qt.close()
    # NA51084's paged PHY, and NA51055's release window under the stack
    qt = QTest(qemu, 'nt98528', ['-smp', '2'])
    try:
        qt.writel(0xF00013F8, 2)
        qt.writel(0xF0001000 + 0x4A * 4, 0x01)
        qt.writel(0xF00013F8, 0)
        qt.writel(0xF0001000 + 0x4A * 4, 0x05)
        check('paged PHY: page 0 keeps its own 0x4A',
              qt.readl(0xF0001000 + 0x4A * 4), 0x05)
        check('page 0 0x3D: the calibrations done',
              qt.readl(0xF0001000 + 0x3D * 4) & 0xC0, 0xC0)
        qt.writel(0xF00013F8, 2)
        check('page 2 0x4A: its value and the training done (bit 5)',
              qt.readl(0xF0001000 + 0x4A * 4), 0x21)
        qt.write(0xF07F8FF1, b'\xa5')
        qt.write(0xF07F8FF6, b'\x5a\xc3')
        check('the release page takes the stack\'s byte and halfword stores',
              qt.read(0xF07F8FF0, 8), b'\0\xa5\0\0\0\0\x5a\xc3')
    finally:
        qt.close()
    # NA51068: the PHY at +0x8000, DDR4's write-Vref load strobe; the
    # loader's udelay timer counting up
    qt = QTest(qemu, 'nt98323')
    try:
        phy = 0xFC408000
        qt.writel(phy + 0x3F8, 2)
        qt.writel(phy + 0x8E * 4, 0x8D)
        check('NA51068 page 2 0x8E: bit 7 loads the Vref and reads 0',
              qt.readl(phy + 0x8E * 4), 0x0D)
        t = 0xFE8C0000
        qt.writel(t + 0x04, 0xFFFFFFFF)
        qt.writel(t + 0x00, 0)
        qt.writel(t + 0x30, 1 << 9 | 1)          # timer 0 up, enabled
        a = qt.readl(t)
        qt.step(1000000)
        b = qt.readl(t)
        check('FTTMR010 count-up: COUNTER climbs on the 12 MHz clock',
              (b > a, 11000 <= b - a <= 13000), (True, True))
        qt.writel(t + 0x30, 1)                   # back to counting down
        c = qt.readl(t)
        qt.step(100000)                          # 1200 ticks, short of 0
        check('and counts down again without the up bit',
              1100 <= c - qt.readl(t) <= 1300, True)
    finally:
        qt.close()
    # NS02501's GZIP engine
    data = bytes(random.Random(5).randrange(16) for _ in range(20000))
    gz = gzip.compress(data)
    qt = QTest(qemu, 'nt98533')
    try:
        g = 0xF0100000
        qt.write(0x1000000, gz)
        qt.writel(g + 0x20, 0x1000000)
        qt.writel(g + 0x28, 0x2000000)
        qt.writel(g + 0x30, len(gz))
        qt.writel(g + 0x10, 1)
        qt.writel(g + 0x00, 3)
        check('GZIP: done, OUTSZ the bytes made, the interrupt raised',
              (qt.readl(g + 0x14) & 1, qt.readl(g + 0x38)), (1, len(data)))
        check('GZIP: the output', qt.read(0x2000000, len(data)), data)
        qt.writel(g + 0x14, 1)
        check('GZIP: STS write-1-to-clear', qt.readl(g + 0x14) & 1, 0)
    finally:
        qt.close()


def ddr_phy(qt, phy):
    """page select, a lane's gate (position coarse * 16 + ((fine - 13) &
    15)), a register of the paged PHY at phy"""
    def page(n):
        qt.writel(phy + 0x3F8, n)

    def gate(lane, pos):
        coarse, fine = pos >> 4, ((pos & 15) + 13) & 15
        sh = lane % 2 * 4
        page(2)
        r = phy + (0xBB + lane // 2) * 4
        qt.writel(r, (qt.readl(r) & ~(0xF << sh)) | coarse << sh)
        page(0)
        r = phy + (0xD2 + lane // 2) * 4
        qt.writel(r, (qt.readl(r) & ~(0xF << sh)) | fine << sh)

    def reg(p, n):
        page(p)
        return qt.readl(phy + 4 * n)
    return page, gate, reg


def test_ddr_window(qemu, qemu_aarch64):
    """nvt-ddrc's results follow its good window (gate-lo / gate-hi): QSEN
    matches and finds its edge inside it, psdk passes when there is one,
    the testers fail when a trained lane is outside it; an empty window is
    DRAM that cannot be read back."""
    print('nvt-ddrc: the good window, and a failing DRAM')
    if os.path.exists(qemu_aarch64):
        qt = QTest(qemu_aarch64, 'nt98332',
                   ['-global', 'nvt-ddrc.gate-lo=0x20',
                    '-global', 'nvt-ddrc.gate-hi=0x40'])
        try:
            page, gate, reg = ddr_phy(qt, 0x2F00E8000)
            gate(0, 0x28)
            got = (reg(3, 0x71), reg(0, 0xB6) & 1)
            gate(0, 0x30)
            got += (reg(3, 0x71), reg(0, 0xB6) & 1)
            gate(0, 0x58)
            got += (reg(3, 0x71),)
            check('NA51103, window 0x20..0x40: matched at 0x28 (level 1) '
                  'and 0x30 (level 0, past the middle), not at 0x58', got,
                  (0xFF, 1, 0xFF, 0, 0))
            check('lane 0 trained at 0x58: the tester fails',
                  qt.readl(0x2F00A80A0) & 3, 2)
            gate(0, 0x38)
            check('at 0x38: it passes', qt.readl(0x2F00A80A0) & 3, 1)
        finally:
            qt.close()
        qt = QTest(qemu_aarch64, 'nt98332',
                   ['-global', 'nvt-ddrc.gate-lo=0x100',
                    '-global', 'nvt-ddrc.gate-hi=0'])
        try:
            page, gate, reg = ddr_phy(qt, 0x2F00E8000)
            matched = []
            for pos in range(0, 0x100, 8):
                gate(0, pos)
                matched.append(reg(3, 0x71))
            check('NA51103, no window: nothing ever matches',
                  sorted(set(matched)), [0])
            check('psdk: 0x01 not 0x78, error counts, 0x06 bit 7 set',
                  (reg(3, 0x01), reg(3, 0x02), reg(3, 0x06) & 0x80),
                  (0, 0xFF, 0x80))
            check('the tester fails', qt.readl(0x2F00A80A0) & 3, 2)
        finally:
            qt.close()
    for extra, good in (([], True), (['-global', 'nvt-ddrc.gate-lo=0x100',
                                      '-global', 'nvt-ddrc.gate-hi=0'],
                                     False)):
        qt = QTest(qemu, 'nt98323', extra)
        try:
            page, gate, reg = ddr_phy(qt, 0xFC408000)
            page(3)
            qt.writel(0xFC408000, 3)
            check('NA51068 (%s): psdk %s' %
                  ('default' if good else 'no window',
                   'passes' if good else 'fails'),
                  (reg(3, 0x00) & 0x80, reg(3, 0x01), reg(3, 0x02)),
                  (0x80, 0x78, 0) if good else (0x80, 0, 0xFF))
            check('NA51068: QSEN\'s burst read-back of the pattern 0xAA %s'
                  % ('echoed' if good else 'not echoed'),
                  [reg(3, r) for r in range(0x70, 0x74)],
                  [0xFF, 0, 0xFF, 0] if good else [0] * 4)
        finally:
            qt.close()


def test_na51103_loader_models(qt):
    """NA51103's real-loader models: QSEN's per-lane compare and gate level,
    the per-lane sweep (psdk), the DRAM arbiters' testers following the
    trained lanes, the 64-bit read of the BL31 entry."""
    print('nt98332: QSEN read-gate training, psdk, DRAM testers, TOP 64-bit')
    phy = 0x2F00E8000
    def page(n):
        qt.writel(phy + 0x3F8, n)
    def gate(lane, coarse, fine):
        sh = lane % 2 * 4
        page(2)
        r = phy + (0xBB + lane // 2) * 4
        qt.writel(r, (qt.readl(r) & ~(0xF << sh)) | coarse << sh)
        page(0)
        r = phy + (0xD2 + lane // 2) * 4
        qt.writel(r, (qt.readl(r) & ~(0xF << sh)) | fine << sh)
    # lane 1 at 0x58 (coarse 5, fine 5: 8 steps past the wrap at 13), in
    # the window and before the edge; lane 0 at 0, outside it
    gate(1, 5, 5)
    page(3)
    check('QSEN: lane 1 matched (page 3 0x79 / 0x7B), lane 0 not (0x71)',
          (qt.readl(phy + 0x79 * 4), qt.readl(phy + 0x7B * 4),
           qt.readl(phy + 0x71 * 4)), (0xFF, 0xFF, 0))
    page(0)
    check('QSEN: page 0 0xB6 bit 2, lane 1\'s gate level, is 1',
          qt.readl(phy + 0xB6 * 4), 0x04)
    gate(1, 9, 5)
    page(0)
    b6 = qt.readl(phy + 0xB6 * 4)
    page(3)
    check('QSEN: past the edge, still matched, the level 0',
          (qt.readl(phy + 0x79 * 4), b6), (0xFF, 0))
    # lanes 0 and 1 trained (their compares read): both in the window
    gate(0, 5, 5)
    for base in (0x2F00A0000, 0x2F0110000, 0x2F0510000):
        qt.writel(base + 0x805C, 7)
        check('DRAM tester at 0x%X: started, done and passed' % base,
              (qt.readl(base + 0x805C), qt.readl(base + 0x80A0) & 3), (0, 1))
    gate(0, 0xC, 5)
    check('a trained lane left outside the window (0xC8): the tester fails',
          qt.readl(0x2F00A0000 + 0x80A0) & 3, 2)
    gate(0, 5, 5)
    check('back inside: it passes', qt.readl(0x2F00A0000 + 0x80A0) & 3, 1)
    page(3)
    qt.writel(phy + 0x00, 3)
    check('psdk (page 3 0x00 [1:0]): done, 0x01 = 0x78, no errors, 0x06 '
          'bit 7 clear', (qt.readl(phy) & 0x80, qt.readl(phy + 4),
                          [qt.readl(phy + 4 * r) for r in range(2, 6)],
                          qt.readl(phy + 6 * 4) & 0x80),
          (0x80, 0x78, [0] * 4, 0))
    page(0)
    qt.writel(0x2F0011200, 0x01F00000)
    qt.writel(0x2F0011204, 0x2)
    check('TOP 0x1200: one 64-bit load reads both words',
          qt.cmd('readq 0x2f0011200'), 'OK 0x0000000201f00000')
    t = 0x2F0890000
    qt.writel(t + 0x04, 0x0B)
    check('thermal at 0x2_F0890000: 45 C = trim 231 + 12 (the NVR\'s 0xf3)',
          qt.readl(t + 0x08), 0xF3)
    # I2C 1..4 (empty buses: an address NACKs) and the PWM's registers
    for n, base in enumerate((0x2F01C0000, 0x2F01D0000, 0x2F01E0000,
                              0x2F01F0000)):
        qt.writel(base + 0x00, 2)
        sts = i2c_chunk(qt, 1, 0x30 << 1, start=True, stop=True, base=base)
        check('I2C %d at 0x%X: an empty bus NACKs (BERR)' % (n + 1, base),
              sts & I2C_BERR, I2C_BERR)
    # the HR timers with NA51103's layout: CNT at 0x14, as ptp_nvt.c's
    # enable leaves them (free run, the full target, 120 MHz)
    for base in (0x2F0140000, 0x2F0170000):
        qt.writel(base + 0x0C, 0xFFFFFFFF)
        qt.writel(base + 0x10, 0xFFFFFFFF)
        qt.writel(base + 0x20, 0)
        qt.writel(base + 0x08, 3)
    qt.step(1000000)
    check('HR timers at 0x2_F0140000 / 0x2_F0170000: 1 ms at 120 MHz at 0x14',
          (qt.readl(0x2F0140014), qt.readl(0x2F0170014),
           qt.readl(0x2F0170018)), (120000, 120000, 0))
    qt.writel(0x2F0170020, 119)                 # adjfreq: stop, divide, start
    qt.writel(0x2F0170008, 2)
    qt.writel(0x2F0170008, 3)
    qt.step(1000000)
    check('PTP block: restarted at 1 MHz counts 1000 in 1 ms',
          qt.readl(0x2F0170014), 1000)
    qt.writel(0x2F0120004, 0x309800)
    check('PWM at 0x2_F0120000 keeps its period register',
          qt.readl(0x2F0120004), 0x309800)


def test_na51103_hwcopy(qt):
    """nvt-hwcopy (0x2_F0330000, SPI 70) through kdrv_hwcopy's own self-test
    (emu_hwcopy_auto): linear copy, linear set, block copy, block set; the
    JPEG codec and the OSG's link list."""
    print('nt98332: hwcopy, JPEG, OSG, DEI, SSCA, AGE')
    h = 0x2F0330000
    src, dst = 0x2000000, 0x2100000
    rng = random.Random(70)
    data = bytes(rng.randrange(256) for _ in range(0x1000))
    qt.write(src, data)
    gic = 0x2FFF01000
    def pending():
        n = 32 + 70
        return bool(qt.readl(gic + 0x200 + n // 32 * 4) & 1 << n % 32)
    qt.writel(gic + 0x100 + (32 + 70) // 32 * 4, 1 << (32 + 70) % 32)
    def run(mode, **r):
        qt.write(dst, bytes(0x1000))
        qt.writel(h + 0x08, 1)
        for off, v in r.items():
            qt.writel(h + int(off[1:], 16), v)
        qt.writel(h + 0x04, mode)
        qt.writel(h + 0x40, src)
        qt.writel(h + 0x48, dst)
        qt.writel(h + 0x00, 1)
        qt.step(100000)
        done = qt.readl(h + 0x0C) & 1, pending()
        qt.writel(h + 0x0C, 1)
        return done
    check('linear copy: the bytes, the done flag and SPI 70',
          (run(2, r28=0x1000), qt.read(dst, 0x1000) == data),
          ((1, True), True))
    check('INT_STS write-1-to-clear drops the line', pending(), False)
    run(0, r28=0x800, r2C=0xAABB1122)
    check('linear set: the 32-bit pattern, little-endian',
          (qt.read(dst, 8), qt.read(dst + 0x800, 4)),
          (bytes.fromhex('2211bbaa2211bbaa'), bytes(4)))
    run(3, r18=4, r1C=0x40, r14=0x100, r24=0x80)
    check('block copy: 4 lines of 0x40, source / destination line offsets',
          [qt.read(dst + y * 0x80, 0x40) == data[y * 0x100:y * 0x100 + 0x40]
           for y in range(4)] + [qt.read(dst + 0x40, 4)], [True] * 4 + [bytes(4)])
    run(1, r18=2, r1C=0x10, r24=0x100, r2C=0x01020304)
    check('block set: each line from its offset, the gap untouched',
          (qt.read(dst + 0x100, 0x10), qt.read(dst + 0x10, 4)),
          (bytes.fromhex('04030201') * 4, bytes(4)))
    j = 0x2F0320000
    qt.writel(j + 0x18, 1)
    check('JPEG at 0x2_F0320000: NA51089\'s codec (INT_EN holds)',
          qt.readl(j + 0x18), 1)
    # OSG: a list (a register write, then the end) fired by writing its
    # address to 0x30, bits 35:32 at 0x340
    o, ll = 0x2F0300000, 0x2200000
    qt.write(ll, struct.pack('<IIII', 0x12345678, 0x8000F000 | 0x100, 3, 0))
    qt.writel(gic + 0x100 + (32 + 10) // 32 * 4, 1 << (32 + 10) % 32)
    qt.writel(o + 0x340, 0)
    qt.writel(o + 0x30, ll)
    qt.step(2000000)
    n = 32 + 10
    check('OSG: the list\'s write lands, 0x70 bit 0 done, SPI 10',
          (qt.readl(o + 0x100), qt.readl(o + 0x70) & 1,
           bool(qt.readl(gic + 0x200 + n // 32 * 4) & 1 << n % 32)),
          (0x12345678, 1, True))
    # DEI: the list at 0x180 (bits 35:32 at 0x200), fired by CTRL bit 31
    d = 0x2F0610000
    qt.write(ll, struct.pack('<IIII', 0xCAFE, 0x8000F000 | 0x100, 5, 0))
    qt.writel(gic + 0x100 + (32 + 6) // 32 * 4, 1 << (32 + 6) % 32)
    qt.writel(d + 0x180, ll)
    qt.writel(d + 0x200, 0)
    qt.writel(d + 0x000, 0x80000000)
    qt.step(2000000)
    n = 32 + 6
    check('DEI: the list\'s write lands, 0x1C frame and list done, SPI 6',
          (qt.readl(d + 0x100), qt.readl(d + 0x1C) & 5,
           bool(qt.readl(gic + 0x200 + n // 32 * 4) & 1 << n % 32)),
          (0xCAFE, 5, True))
    # SSCA: the list at 0xAC (bits 35:32 in 0xA8 [31:28]), CTRL bit 8
    sc = 0x2F0310000
    qt.write(ll, struct.pack('<IIII', 0xBEEF, 0x8F000000 | 0x40, 2, 0))
    qt.writel(sc + 0x0A8, 0x5)                  # other settings, low bits
    qt.writel(sc + 0x0AC, ll)
    qt.writel(sc + 0x000, 0x100)
    qt.step(2000000)
    check('SSCA: the list\'s write lands, 0x0C list and frame done',
          (qt.readl(sc + 0x40), qt.readl(sc + 0x0C) >> 30), (0xBEEF, 3))
    # AGE: its own list format, fired by 0x30101 to 0x41C
    ag = 0x2F03A0000
    qt.write(ll, struct.pack('<8I', 0xF00D, 0x01000000 | (0x100 >> 2),
                             1, 0x01000000, 0x200, 0x07010001, 0, 0))
    qt.writel(gic + 0x100 + (32 + 16) // 32 * 4, 1 << (32 + 16) % 32)
    qt.writel(ag + 0x418, ll)
    qt.writel(ag + 0x420, 0)
    qt.writel(ag + 0x41C, 0x1000)
    qt.writel(ag + 0x41C, 0x30101)
    n = 32 + 16
    busy = qt.readl(ag + 0x404)
    qt.step(2000000)
    up = bool(qt.readl(gic + 0x200 + n // 32 * 4) & 1 << n % 32)
    # age_eng_isr_hw_reg(): 0x404 bit 0 is "cmd mode busy" (the handler
    # then does nothing), bit 1 "op code error"; 0 is a list done cleanly
    check('AGE: busy while the list runs; then its write landed, 0x410 '
          'list mode, SPI 16, 0x404 done with no error',
          (busy & 1, qt.readl(ag + 0x100), qt.readl(ag + 0x410), up,
           qt.readl(ag + 0x404)), (1, 0xF00D, 1, True, 0))
    check('AGE: reading 0x404 took the interrupt (nothing is written back)',
          bool(qt.readl(gic + 0x200 + n // 32 * 4) & 1 << n % 32), False)
    # single mode: CTRL bit 0; the handler reads 0x004, bit 9 busy
    qt.writel(ag + 0x000, 1)
    busy = qt.readl(ag + 0x004)
    qt.step(2000000)
    check('AGE single job (CTRL bit 0): 0x004 [9] busy, then 0, 0x410 '
          'clear, SPI 16 until 0x004 is read',
          (busy >> 9 & 1, qt.readl(ag + 0x410),
           bool(qt.readl(gic + 0x200 + n // 32 * 4) & 1 << n % 32),
           qt.readl(ag + 0x004), qt.readl(ag + 0x000) & 1,
           bool(qt.readl(gic + 0x200 + n // 32 * 4) & 1 << n % 32)),
          (1, 0, True, 0, 0, False))


def jpeg_segments(jpg):
    """DQT (zig-zag), DHT by class | id, SOS component tables, DRI and
    where the scan starts"""
    q, dht, comps, pos, dri = {}, {}, [], 2, 0
    while pos < len(jpg):
        m, ln = jpg[pos + 1], int.from_bytes(jpg[pos + 2:pos + 4], 'big')
        seg = jpg[pos + 4:pos + 2 + ln]
        if m == 0xDB:
            o = 0
            while o < len(seg):
                q[seg[o] & 3] = seg[o + 1:o + 65]
                o += 65
        elif m == 0xC4:
            o = 0
            while o < len(seg):
                n = sum(seg[o + 1:o + 17])
                dht[seg[o]] = (list(seg[o + 1:o + 17]),
                               list(seg[o + 17:o + 17 + n]))
                o += 17 + n
        elif m == 0xC0:
            comps = [seg[6 + 3 * i + 2] for i in range(seg[5])]
        elif m == 0xDD:
            dri = int.from_bytes(seg[:2], 'big')
        elif m == 0xDA:
            sel = [(seg[2 + 2 * i] >> 4, seg[2 + 2 * i] & 15)
                   for i in range(seg[0])]
            return q, dht, comps, sel, dri, pos + 2 + ln
        pos += 2 + ln
    raise ValueError('no SOS')


def na51103_jpg_dec(qt, J, jpg, src, out, swap=False, corrupt=None):
    """open_kdrv_jpg's jpg_dec_program (the vendor's decode sequence)"""
    q, dht, comps, sel, dri, hdr = jpeg_segments(jpg)
    w = int.from_bytes(jpg[jpg.index(b'\xff\xc0') + 7:][:2], 'big')
    h = int.from_bytes(jpg[jpg.index(b'\xff\xc0') + 5:][:2], 'big')
    stride, rows = (w + 63) & ~63, (h + 15) & ~15
    qt.write(src, jpg)
    cfg = 0x80114000
    for off, v in ((0x04, cfg), (0x18, 0), (0x1C, 0x3F), (0x20, 1),
                   (0x3C, 0x20), (0x84, 0)):
        qt.writel(J + off, v)
    tabs = {}
    for t in range(2):
        tabs[('ac', t)] = dht[0x10 | sel[t][1]]
        tabs[('dc', t)] = dht[sel[t][0]]
    qt.writel(J + 0x10, 0x100000)
    qt.writel(J + 0x10, 0x118000)
    for cls, n in (('ac', 162), ('dc', 12)):
        for t in range(2):
            v = (tabs[(cls, t)][1] + [0] * n)[:n]
            for i in range(0, n, 2):
                qt.writel(J + 0x14, v[i] | v[i + 1] << 16)
    qt.writel(J + 0x10, 0x110000)
    bm = []
    for key in (('ac', 0), ('dc', 0), ('ac', 1), ('dc', 1)):
        bits = tabs[key][0]
        base, mn, idx, code = [], [], 0, 0
        for i in range(16):
            mn.append(code & 0xFF)
            base.append(idx & 0xFF)
            idx += bits[i]
            code = (code + bits[i]) << 1
        bm.append((base, mn))
    if corrupt == 'mincode':
        bm[0][1][3] ^= 0x40
    for sel_, k in ((0x4000, 0), (0x2000, 1)):
        qt.writel(J + 0x10, 0x110000 | sel_)
        for t in range(4):
            v = bm[t][k]
            for i in range(0, 16, 4):
                qt.writel(J + 0x14, int.from_bytes(bytes(v[i:i + 4]), 'little'))
        qt.writel(J + 0x10, 0x110000)
    qt.writel(J + 0x10, 0x010000)
    qt.writel(J + 0x10, 0x100000)
    qt.writel(J + 0x10, 0x111000)
    for t in range(2):
        v = q[comps[t]]
        for i in range(0, 64, 4):
            qt.writel(J + 0x14, int.from_bytes(v[i:i + 4], 'little'))
    qt.writel(J + 0x10, 0x110000)
    qt.writel(J + 0x10, 0x010000)
    cfg = (cfg & ~(0xF << 15)) | 3 << 16 | 1 << 14
    qt.writel(J + 0x04, cfg)
    mw, mh = (w + 15) >> 4, (h + 15) >> 4
    qt.writel(J + 0x28, (mw - 1) | (mh - 1) << 16)
    qt.writel(J + 0x2C, mw * mh - 1)
    qt.writel(J + 0x54, out)
    qt.writel(J + 0x58, out + stride * rows)
    if dri:
        qt.writel(J + 0x0C, dri - 1)
        cfg |= 2
        qt.writel(J + 0x04, cfg)
    n = len(jpg) - hdr
    if corrupt == 'short':
        n //= 3
        qt.write(src + hdr + n, b'\xff\xd9')       # EOI a third of the way
    qt.writel(J + 0x44, max(256, (n + 0x203) & ~0xFF))
    qt.writel(J + 0x40, src + hdr)
    qt.writel(J + 0xC4, 0x100)
    qt.writel(J + 0x60, stride - 1)
    qt.writel(J + 0x64, stride - 1)
    cfg |= (1 << 19 | 1 << 25 if swap else 0) | 1 << 25
    qt.writel(J + 0x04, cfg)
    qt.writel(J + 0x3C, 0x20)
    qt.writel(J + 0x18, 0x1D)
    qt.writel(J + 0x04, cfg | 1)
    qt.writel(J + 0x00, 8)                          # software reset
    qt.writel(J + 0x00, 1)
    qt.step(2 * 1000 * 1000)
    return w, h, stride, rows


def test_na51103_jpeg_decode(qt):
    """NA51103's JPEG codec decoding (CFG bit 0), programmed as the vendor's
    kdrv_jpg.ko / open_kdrv_jpg do, against PIL"""
    print('nt98332: JPEG decode')
    try:
        from PIL import Image
        import io
    except ImportError:
        print('  SKIP: JPEG decode (no Python PIL)')
        return
    J, SRC, OUT, gic = 0x2F0320000, 0x2400000, 0x2500000, 0x2FFF01000
    qt.writel(gic + 0x100 + (32 + 17) // 32 * 4, 1 << (32 + 17) % 32)

    def picture(w, h, **kw):
        im = Image.new('YCbCr', (w, h))
        im.putdata([(16 + x * 3 + y, 100 + x - y // 2,
                     90 + y * 2 - x // 2) for y in range(h)
                    for x in range(w)])
        b = io.BytesIO()
        im.save(b, 'JPEG', quality=85, subsampling=2, **kw)
        return b.getvalue()

    def compare(jpg, w, h, stride, rows, swap=False):
        y = qt.read(OUT, stride * rows)
        uv = qt.read(OUT + stride * rows, stride * rows // 2)
        ref = Image.open(io.BytesIO(jpg))
        ref.draft('YCbCr', ref.size)                # libjpeg's YCbCr, no RGB
        ry, rcb, rcr = ref.convert('YCbCr').split()
        dy = [abs(y[r * stride + x] - ry.getpixel((x, r)))
              for r in range(h) for x in range(w)]
        cb, cr = (1, 0) if swap else (0, 1)
        dc = [max(abs(uv[r * stride + 2 * x + cb] - rcb.getpixel((2 * x, 2 * r))),
                  abs(uv[r * stride + 2 * x + cr] - rcr.getpixel((2 * x, 2 * r))))
              for r in range(h // 2) for x in range(w // 2)]
        return sum(dy) / len(dy), max(dy), max(dc)

    jpg = picture(40, 24)
    qt.write(OUT, bytes([0xEE]) * 0x4000)
    w, h, stride, rows = na51103_jpg_dec(qt, J, jpg, SRC, OUT)
    check('decode 40x24 4:2:0: frame end, SPI 17, ACT clear',
          (qt.readl(J + 0x1C) & 0x1F, na51103_pending(qt, 17),
           qt.readl(J) & 1), (1, True, 0))
    mean, worst, worst_c = compare(jpg, w, h, stride, rows)
    # libjpeg's integer IDCT rounds differently from the model's; its fancy
    # upsampling puts chroma between the samples
    check('Y as libjpeg (PIL) decodes it, within 1; CbCr within 4',
          (mean < 0.1, worst <= 1, worst_c <= 4), (True, True, True))
    check('the MCU padding is written (row 31, column 47), the stride gap not',
          (qt.read(OUT + 31 * stride + 47, 1) != b'\xee',
           qt.read(OUT + 48, 1)), (True, b'\xee'))
    check('BS_CODECLEN counts bits', qt.readl(J + 0x4C) % 8, 0)
    qt.writel(J + 0x1C, 0x3F)
    check('INT_STA write-1-clears, SPI 17 drops', na51103_pending(qt, 17),
          False)
    # restart markers, CrCb output (jpeg_dec_uv_swap)
    jpg = picture(64, 48, restart_marker_blocks=2)
    w, h, stride, rows = na51103_jpg_dec(qt, J, jpg, SRC, OUT, swap=True)
    mean, worst, worst_c = compare(jpg, w, h, stride, rows, swap=True)
    check('DRI 2 + uv swap: frame end, CrCb as libjpeg decodes',
          (qt.readl(J + 0x1C) & 0x1F, mean < 0.1, worst <= 1, worst_c <= 4),
          (1, True, True, True))
    qt.writel(J + 0x1C, 0x3F)
    # a mincode table that does not match the base indexes: decode error
    na51103_jpg_dec(qt, J, jpg, SRC, OUT, corrupt='mincode')
    check('inconsistent mincode: decode error (bit 2), no frame end',
          (qt.readl(J + 0x1C) & 0x1F, na51103_pending(qt, 17)), (4, True))
    qt.writel(J + 0x1C, 0x3F)
    # data cut short: the buffer's end before the last MCU
    na51103_jpg_dec(qt, J, picture(128, 96), SRC, OUT, corrupt='short')
    check('a third of the scan: buffer end (bit 3)',
          qt.readl(J + 0x1C) & 0x1F, 8)
    qt.writel(J + 0x1C, 0x3F)
    qt.writel(J + 0x04, 0x80134000)                 # back to encode


def test_na51103_venc(qt):
    """NA51103's H.26x encoder (nvt-media "venc"): two jobs from one link
    list, as kdrv_venc's h26xEnc_wrapLLCmd builds them -- registers from
    0x20, the report (0xD14) copied out, the next job chained."""
    print('nt98332: H.26x encoder link lists')
    v, gic = 0x2F0500000, 0x2FFF01000
    ll, dst, rep = 0x2300000, 0x2400000, 0x2500000
    def cmd(op, job, off, cnt):
        return op << 28 | job << 20 | (off >> 2) << 8 | cnt
    def job(at, n, nxt):
        w = [cmd(0, n, 0, 0),
             cmd(1, n, 0x20, 1), 1,                      # INT_EN
             cmd(1, n, 0x70, 4), dst + n * 0x10000, 0, 0, 0x10000,
             cmd(2, n, 0xD14, 0x55), rep + n * 0x200,
             cmd(0xF, n, 0, 0), nxt]
        qt.write(at, struct.pack('<%dI' % len(w), *w))
    job(ll, 0, ll + 0x100)
    job(ll + 0x100, 1, 0)
    qt.writel(gic + 0x100 + (32 + 7) // 32 * 4, 1 << (32 + 7) % 32)
    qt.writel(v + 0x004, 0xFFFFFFFF)
    qt.writel(v + 0x010, ll)
    qt.writel(v + 0x014, 2)
    qt.writel(v + 0x000, 0x100)
    qt.step(5 * 1000 * 1000)
    n = 32 + 7
    check('venc list: finish, SPI 7, at job 1',
          (qt.readl(v + 0x004) & 1,
           bool(qt.readl(gic + 0x200 + n // 32 * 4) & 1 << n % 32),
           qt.readl(v + 0x018)), (1, True, 1))
    lens = [struct.unpack('<I', qt.read(rep + j * 0x200 + 0x18, 4))[0]
            for j in range(2)]
    check('each job\'s picture in its buffer, its report copied out (BS_LEN)',
          (qt.read(dst, 6).hex(), qt.read(dst + 0x10000, 6).hex(), lens),
          ('000000014c01', '000000014c01', [64, 64]))
    check('debug 0xD08: the bitstream pointer, length plus the 256-byte burst',
          qt.readl(v + 0xD08), 64 + 0x100)
    qt.writel(v + 0x004, 0xFFFFFFFF)
    qt.writel(v + 0x070, dst)
    qt.writel(v + 0x07C, 0x10000)
    qt.writel(v + 0x000, 0x100)
    qt.step(2 * 1000 * 1000)
    check('a direct start (no list): finish, the report at 0xD14',
          (qt.readl(v + 0x004) & 1, qt.readl(v + 0xD2C)), (1, 64))

    # kdrv_venc's own layout: a job's report over the end of its list (the
    # op 2 word, its address, the F and its next list are report words
    # 4..7), and after the list a stale job the engine must not run
    ll2, nxt2, out2, stale = 0x2600000, 0x2680000, 0x2700000, 0x2780000
    def own(at, n, nx):
        w = [cmd(0, n, 0, 0),
             cmd(1, n, 0x20, 1), 1,
             cmd(1, n, 0x70, 4), out2 + n * 0x10000, 0, 0, 0x10000]
        r = at + 4 * len(w) - 0x10
        w += [cmd(2, n, 0xD14, 0x55), r, cmd(0xF, n, 0, 0), nx]
        qt.write(at, struct.pack('<%dI' % len(w), *w))
        return r, r + 0x154
    rep0, end0 = own(ll2, 0, nxt2)
    rep1, _ = own(nxt2, 1, 0)
    w = [cmd(0, 3, 0, 0),
         cmd(1, 3, 0x70, 4), stale, 0, 0, 0x10000,
         cmd(2, 3, 0xD14, 0x55), stale + 0x8000,
         cmd(0xF, 3, 0, 0), 0]
    qt.write(end0, struct.pack('<%dI' % len(w), *w))
    qt.write(stale, b'\xee' * 8)
    qt.writel(v + 0x004, 0xFFFFFFFF)
    qt.writel(v + 0x010, ll2)
    qt.writel(v + 0x014, 2)
    qt.writel(v + 0x000, 0x100)
    qt.step(5 * 1000 * 1000)
    lens = [struct.unpack('<I', qt.read(r + 0x18, 4))[0] for r in (rep0, rep1)]
    check('reports over their lists\' ends: both jobs, at job 1, BS_LEN 64',
          (qt.readl(v + 0x004) & 1, qt.readl(v + 0x018),
           qt.read(out2, 6).hex(), qt.read(out2 + 0x10000, 6).hex(), lens),
          (1, 1, '000000014c01', '000000014c01', [64, 64]))
    check('the stale job after the list not run',
          qt.read(stale, 8), b'\xee' * 8)


def test_na51103_venc_window(qemu):
    """NA51103's encoder window as the vendor kdrv_venc drives it: the
    wrapper at 0 (h26x_init_wrapper), the codec at +0x3000 (h26x_open,
    h26x_setEncLLRegSet); with venc-alias=on (the default) the codec also
    answers at 0, where open_kdrv_venc drives it."""
    print('nt98332: H.26x encoder window: wrapper at 0, codec at +0x3000')
    w, gic = 0x2F0500000, 0x2FFF01000
    c = w + 0x3000
    ll, dst, rep = 0x2300000, 0x2400000, 0x2500000
    n = 32 + 7

    def cmd(op, job, off, cnt):
        return op << 28 | job << 20 | (off >> 2) << 8 | cnt

    def vendor_job(qt):
        # h26x_init_wrapper, then h26x_open's codec set-up
        for off, val in ((0x000, 0x1000), (0x014, 0x1F), (0x020, 0x1000)):
            qt.writel(w + off, val)
        wrap = [qt.readl(w + off) for off in (0x000, 0x014, 0x020)]
        qt.writel(c + 0x000, 0xB0000000)
        qt.writel(c + 0x008, 0x32)
        qt.writel(c + 0x014, 0x13881000)
        qt.writel(c + 0x020, 0x12101701)
        # one job: image words, the report out (list + 0xB10), the end
        lst = [cmd(0, 0, 0, 0), cmd(1, 0, 0x20, 1), 0x10101701,
               cmd(1, 0, 0x70, 4), dst, 0, 0, 0x10000,
               cmd(2, 0, 0xD14, 0x55), rep, cmd(0xF, 0, 0, 0), 0]
        qt.write(ll, struct.pack('<%dI' % len(lst), *lst))
        qt.writel(gic + 0x100 + n // 32 * 4, 1 << n % 32)
        # h26x_setEncLLRegSet
        qt.writel(c + 0x000, qt.readl(c + 0x000) | 1 << 28)
        qt.writel(c + 0x004, 0x11101711)
        qt.writel(c + 0x008, qt.readl(c + 0x008) | 1 << 31)
        qt.writel(c + 0x010, ll)
        qt.writel(c + 0x014, (qt.readl(c + 0x014) & ~0xFF) | 1)
        qt.writel(c + 0x000, qt.readl(c + 0x000) | 1 << 20 | 1 << 24)
        qt.writel(c + 0x000, qt.readl(c + 0x000) | 1 << 8)
        qt.step(5 * 1000 * 1000)
        irq = bool(qt.readl(gic + 0x200 + n // 32 * 4) & 1 << n % 32)
        # h26xenc_int_handler: status read, written back, masked: exactly 1
        st = qt.readl(c + 0x004)
        qt.writel(c + 0x004, st)
        return (wrap, st & qt.readl(c + 0x020), irq,
                struct.unpack('<I', qt.read(rep + 0x18, 4))[0],
                qt.read(dst, 5).hex())

    qt = QTest(qemu, 'nt98332')
    try:
        wrap, st, irq, blen, bs = vendor_job(qt)
        check('venc-alias=on: the vendor\'s job through +0x3000 finishes '
              '(status & enable exactly 1, SPI 7), its report at the list\'s '
              'address, the picture in its buffer',
              (st, irq, blen, bs), (1, True, 64, '000000014c'))
        check('and the wrapper writes read back (the codec\'s registers '
              'there)', wrap, [0x1000, 0x1F, 0x1000])
        check('the codec at 0 is the one at +0x3000 (open_kdrv_venc)',
              (qt.readl(w + 0x010), qt.readl(w + 0xD2C)),
              (qt.readl(c + 0x010), qt.readl(c + 0xD2C)))
    finally:
        qt.close()
    qt = QTest(qemu, 'nt98332,venc-alias=off')
    try:
        wrap, st, irq, blen, bs = vendor_job(qt)
        check('venc-alias=off: the same job finishes the same',
              (st, irq, blen, bs), (1, True, 64, '000000014c'))
        check('the wrapper keeps its words apart from the codec',
              (wrap, qt.readl(w + 0x010), qt.readl(c + 0x020)),
              ([0x1000, 0x1F, 0x1000], 0, 0x10101701))
    finally:
        qt.close()


class VencBits:
    """An RBSP, MSB first, with the Exp-Golomb codes."""
    def __init__(self):
        self.v, self.n = 0, 0

    def u(self, v, n):
        self.v, self.n = self.v << n | (v & ((1 << n) - 1)), self.n + n
        return self

    def ue(self, v):
        n = (v + 1).bit_length()
        return self.u(0, n - 1).u(v + 1, n)

    def se(self, v):
        return self.ue(2 * v - 1 if v > 0 else -2 * v)

    def align(self, bit):
        while self.n % 8:
            self.u(bit, 1)
        return self

    def trailing(self):
        return self.u(1, 1).align(0)

    def bytes(self):
        return self.v.to_bytes(self.n // 8, 'big')


def venc_nal(hdr, rbsp):
    """A NAL unit: start code, header, the RBSP with prevention bytes."""
    out, zeros = bytearray(b'\0\0\0\1' + hdr), 0
    for c in rbsp:
        if zeros >= 2 and c <= 3:
            out.append(3)
            zeros = 0
        zeros = zeros + 1 if not c else 0
        out.append(c)
    return bytes(out)


# NA51103's parameter sets and slice headers as open_kdrv_venc writes them
# (venc_hdr.c), for a 320x240 picture: H.264 High, CABAC, 8x8 transform,
# deblocking on but not across slices; H.265 Main, CTB 64, SAO, TMVP, CU QP
# delta at 16x16, one short-term set (the picture before)
def venc_avc_seq(mbw, mbh, nref=1):
    sps = VencBits().u(100, 8).u(0, 8).u(30, 8).ue(0).ue(1).ue(0).ue(0).u(0, 2)
    sps.ue(4).ue(0).ue(4).ue(nref).u(1, 1).ue(mbw - 1).ue(mbh - 1)
    sps.u(1, 1).u(1, 1).u(0, 1).u(0, 1).trailing()
    pps = VencBits().ue(0).ue(0).u(1, 1).u(0, 1).ue(0).ue(0).ue(0).u(0, 1)
    pps.u(0, 2).se(0).se(0).se(0).u(1, 1).u(0, 1).u(0, 1)
    pps.u(1, 1).u(0, 1).se(0).trailing()
    return venc_nal(b'\x67', sps.bytes()) + venc_nal(b'\x68', pps.bytes())


def venc_avc_slice(n, first_mb, qp, slices, fn=None, ref=True, mod=None):
    """Picture n's slice; frame_num fn (n), a reference or not, and with
    mod a list modification to the picture abs_diff_pic_num_minus1 + 1
    back."""
    idr = n == 0
    b = VencBits().ue(first_mb).ue(7 if idr else 5).ue(0)
    b.u(n if fn is None else fn, 8)
    if idr:
        b.ue(0)
    b.u(2 * n, 8)
    if not idr:
        b.u(0, 1)                       # no override
        if mod is None:
            b.u(0, 1)
        else:
            b.u(1, 1).ue(0).ue(mod).ue(3)
    if ref:
        b.u(0, 1)                       # sliding window / no output, ...
        if idr:
            b.u(0, 1)                   # ... long_term_reference_flag
    if not idr:
        b.ue(0)                         # cabac_init_idc
    b.se(qp - 26).ue(2 if slices > 1 else 0).se(0).se(0).align(1)
    return venc_nal(b'\x65' if idr else b'\x61' if ref else b'\x01',
                    b.bytes())


def venc_hevc_ptl(b):
    b.u(0, 2).u(0, 1).u(1, 5)
    for j in range(32):
        b.u(j in (1, 2), 1)
    b.u(0, 4).u(0, 32).u(0, 11).u(0, 1).u(90, 8)


def venc_hevc_seq(w, h, sets=1):
    vps = VencBits().u(0, 4).u(1, 1).u(1, 1).u(0, 6).u(0, 3).u(1, 1).u(0xFFFF, 16)
    venc_hevc_ptl(vps)
    vps.u(1, 1).ue(0).ue(0).ue(0).u(0, 6).ue(0).u(0, 1).u(0, 1).trailing()
    sps = VencBits().u(0, 4).u(0, 3).u(1, 1)
    venc_hevc_ptl(sps)
    sps.ue(0).ue(1).ue(w).ue(h).u(1, 1).ue(0).ue(0).ue(0).ue(0)
    sps.ue(0).ue(0).ue(4).u(1, 1).ue(0).ue(0).ue(0)
    sps.ue(1).ue(2).ue(0).ue(2).ue(0).ue(1)
    sps.u(0, 1).u(0, 1).u(1, 1).u(0, 1)            # scaling, AMP, SAO, PCM
    sps.ue(sets).ue(1).ue(0).ue(0).u(1, 1)         # set 0: POC - 1
    if sets > 1:
        sps.u(0, 1).ue(1).ue(0).ue(1).u(1, 1)     # set 1: POC - 2
    sps.u(0, 1).u(1, 1).u(1, 1).u(0, 1).u(0, 1).trailing()
    pps = VencBits().ue(0).ue(0).u(0, 1).u(0, 1).u(0, 3).u(0, 1).u(0, 1)
    pps.ue(0).ue(0).se(0).u(0, 1).u(0, 1).u(1, 1).ue(2).se(0).se(0)
    pps.u(0, 6).u(0, 1).u(1, 1).u(1, 1).u(0, 1).se(0).se(0)
    pps.u(0, 1).u(0, 1).ue(0).u(0, 1).u(0, 1).trailing()
    return (venc_nal(b'\x40\x01', vps.bytes()) + venc_nal(b'\x42\x01', sps.bytes()) +
            venc_nal(b'\x44\x01', pps.bytes()))


def venc_hevc_slice(n, qp, addr=0, abits=0, rps=None, ref=True):
    """Picture n's slice segment at CTB addr (abits bits), with rps the
    SPS set's index (of two), TRAIL_N if not ref."""
    idr = n == 0
    b = VencBits().u(not addr, 1)
    if idr:
        b.u(0, 1)
    b.ue(0)
    if addr:
        b.u(addr, abits)
    b.ue(2 if idr else 1)
    if not idr:
        b.u(n, 8).u(1, 1)               # POC, the SPS's set
        if rps is not None:
            b.u(rps, 1)
        b.u(1, 1)                       # TMVP
    b.u(1, 1).u(1, 1)                   # SAO luma, chroma
    if not idr:
        b.u(0, 1).ue(3)
    b.se(qp - 26).u(1, 1).u(0, 1).se(0).se(0).trailing()
    return venc_nal(b'\x26\x01' if idr else b'\x02\x01' if ref else
                    b'\x00\x01', b.bytes())


def venc_source(n, w, h):
    """Picture n: a gradient, a bright box moving 6 pixels a picture, and
    chroma ramps; NV12."""
    y = bytearray((x * 160 // w + r * 64 // h + 16) for r in range(h)
                  for x in range(w))
    for r in range(64, 112):
        o = r * w + 40 + 6 * n
        y[o:o + 48] = bytes([235]) * 48
    uv = bytearray()
    for r in range(h // 2):
        for x in range(w // 2):
            uv += bytes([96 + x * 64 // (w // 2), 160 - r * 64 // (h // 2)])
    return bytes(y), bytes(uv)


def venc_codes(qemu, prop):
    out = subprocess.run([qemu, '-M', 'none', '-device', 'nvt-media,help'],
                         capture_output=True, text=True).stdout
    return any(prop + '=' in line and 'read-only, on:' in line
               for line in out.splitlines())


def venc_psnr(a, b):
    se = sum((x - y) * (x - y) for x, y in zip(a, b))
    return 99.0 if not se else 10 * math.log10(255 * 255 * len(a) / se)


def test_na51103_venc_pictures(qt, qemu, v=0x2F0500000, standin=False):
    """NA51103's H.26x encoder coding pictures (x264 / x265): an IDR and
    two P pictures of a moving source each, H.264 in two slices of MB rows,
    under the parameter sets and slice headers open_kdrv_venc writes; the
    stream decodes (ffmpeg) to pictures close to the source.  Then both
    again from a compressed (SCE) source as the drivers program HDAL's
    YUV420 SCE buffers: FUNC_CFG bits 2 / 3, line offsets of 3/4 of the
    width, the chroma that many lines down; the buffer holds the picture
    in the nvt-sce.h stand-in both chips' captures write (the machines set
    sce-standin), which comes out as the picture it stands for.  And H.264
    from the source as the chips hold HDAL's YUV420, chroma pairs Cr first
    (NV21, crcb()), with FUNC_CFG bit 17 -- the SDK's SourceCbCrIv, "0:
    CbCr, 1: CrCb", which the drivers set: it decodes to the right
    colours.  standin (NA51068's nt98323, the encoder at v): the SCE cases
    only."""
    print('%s: H.26x encoder pictures' % ('nt98323' if standin else 'nt98332'))
    w, h, qp, n = 320, 240, 26, 3
    src, rec, bs, hdr, lst, nl = (0x2000000, 0x2200000, 0x2600000,
                                  0x2700000, 0x2710000, 0x2720000)
    have = shutil.which('ffmpeg')
    for h264, sce, iv in (((True, True, False), (False, True, False))
                          if standin else
                          ((True, False, False), (False, False, False),
                           (True, True, False), (False, True, False),
                           (True, False, True))):
        name, prop = ('H.264', 'x264') if h264 else ('H.265', 'x265')
        name += ' SCE' if sce else ''
        name += ' CrCb (FUNC_CFG bit 17)' if iv else ''
        lofs = w * 3 // 4 if sce else w
        if not venc_codes(qemu, prop):
            print('  %s: built without %s, skipped' % (name, prop))
            continue
        stream = b''
        frames = []
        for k in range(n):
            y, uv = venc_source(k, w, h)
            sy = src + k * 0x20000
            if sce:
                frames.append(sce_round_trip(y + uv, w, h))
                qt.write(sy, sce_picture(y + uv, w, h))
            else:
                frames.append(y + uv)
                qt.write(sy, y)
                qt.write(sy + w * h, crcb(uv) if iv else uv)
            if h264:
                mbw, mbh = w // 16, h // 16
                heads = [venc_avc_slice(k, i * 8 * mbw, qp, 2)
                         for i in range(2)]
                seq = venc_avc_seq(mbw, mbh) if k == 0 else b''
            else:
                heads = [venc_hevc_slice(k, qp), b'\0']
                seq = venc_hevc_seq(w, h) if k == 0 else b''
            heads[0] = seq + heads[0]
            words, at = [len(heads)], hdr
            for x in heads:
                qt.write(at, x)
                words += [at, len(x) | (8 << 28)]
                at += (len(x) + 3) & ~3
            qt.write(lst, struct.pack('<%dI' % len(words), *words))
            regs = {0x024: sy, 0x028: sy + lofs * h,
                    0x02C: rec + (k & 1) * 0x40000,
                    0x034: rec + (~k & 1) * 0x40000,
                    0x068: nl, 0x06C: lst, 0x070: bs, 0x07C: 0x40000,
                    0x084: (lofs // 4) << 16 | lofs // 4,
                    0x0A0: (1 if h264 else 0) | (0xC if sce else 0) |
                           (1 << 17 if iv else 0),
                    0x0A8: h << 16 | w,
                    0x0B4: 0x10 | (k > 0)}     # reconstruction out, P
            for off, val in regs.items():
                qt.writel(v + off, val)
            qt.writel(v + 0x004, 0xFFFFFFFF)
            qt.writel(v + 0x000, 0x100)
            for _ in range(500):            # the encoder runs in a thread
                qt.step(1000 * 1000)
                if qt.readl(v + 0x004) & 0x1001:
                    break
                time.sleep(0.01)
            ln = qt.readl(v + 0xD2C)
            pic = qt.read(bs, ln)
            types = [(c >> 1) & 0x3F if not h264 else c & 0x1F
                     for c in (pic[i + 3] for i in range(len(pic) - 3)
                               if pic[i:i + 3] == b'\0\0\1')]
            check('%s picture %d: finish, length in the report and the NAL '
                  'list, the driver\'s parameter sets, coded slices' %
                  (name, k),
                  (qt.readl(v + 0x004) & 0x1001,
                   struct.unpack('<I', qt.read(nl, 4))[0] == ln,
                   pic.startswith(seq), types),
                  (1, True, True,
                   ([7, 8] if h264 else [32, 33, 34]) * (k == 0) +
                   ([1 if k else 5] * 2 if h264 else [1 if k else 19])))
            stream += pic
        # a P picture whose reference no picture of the stream was coded
        # into: no encoder holds it, a filler NAL unit takes the slice
        # data's place
        qt.writel(v + 0x034, rec + 0x80000)
        qt.writel(v + 0x004, 0xFFFFFFFF)
        qt.writel(v + 0x000, 0x100)
        for _ in range(500):
            qt.step(1000 * 1000)
            if qt.readl(v + 0x004) & 0x1001:
                break
            time.sleep(0.01)
        check('%s: a reference never coded into: a filler NAL unit' % name,
              qt.read(bs, 6).hex(),
              '000000010cff' if h264 else '000000014c01')
        if not have:
            print('  %s: no ffmpeg, decoding skipped' % name)
            continue
        r = subprocess.run(['ffmpeg', '-v', 'error', '-f',
                            'h264' if h264 else 'hevc', '-i', '-',
                            '-f', 'rawvideo', '-pix_fmt', 'nv12', '-'],
                           input=stream, capture_output=True)
        fs = w * h * 3 // 2
        out = [r.stdout[i:i + fs] for i in range(0, len(r.stdout), fs)]
        ps = [round(venc_psnr(o[:w * h], f[:w * h]), 1)
              for o, f in zip(out, frames)]
        pc = [round(venc_psnr(o[w * h:], f[w * h:]), 1)
              for o, f in zip(out, frames)]
        print('  %s: %d bytes, luma PSNR %s, chroma %s' %
              (name, len(stream), ps, pc))
        check('%s: every picture decodes, luma and chroma within 35 dB of '
              'the source' % name,
              (len(out), r.stderr.strip()[:200], min(ps + pc + [99]) >= 35),
              (n, b'', True))


def test_na51103_venc_osd(qt, qemu, v=0x2F0500000):
    """NA51103's encoder draws its OSD and privacy masks into the picture
    it codes (nvt-h26x.c, nvt_h26x_set_osd): an ARGB1555 graphic 64x32 at
    (16, 16), red and green halves, the window's alpha for the pixels'
    alpha bit 255 (HDAL's alpha 7), through the RGB-to-YUV rows the
    drivers write; a solid mask in palette entry 1 (Y 0xA0, Cb 0x30,
    Cr 0x50) over (96..159, 16..63), the source's weight 0; a mosaic of
    16x16 blocks over (176..271, 16..111) -- what hdal-enc -S sets up.  The
    H.264 stream decodes (ffmpeg) to those colours, the rest of the
    picture to the source."""
    print('nt98332: H.26x encoder OSD and masks')
    if not venc_codes(qemu, 'x264') or not shutil.which('ffmpeg'):
        print('  built without x264 or no ffmpeg, skipped')
        return
    w, h, qp = 320, 240, 20
    src, rec, bs, hdr, lst, nl, gfx = (0x2000000, 0x2200000, 0x2600000,
                                       0x2700000, 0x2710000, 0x2720000,
                                       0x2730000)
    y = bytes((2 * x + r) & 0xFF for r in range(h) for x in range(w))
    uv = bytes([128]) * (w * h // 2)
    qt.write(src, y)
    qt.write(src + w * h, uv)
    qt.write(gfx, b''.join(struct.pack('<H', 0xFC00 if x < 32 else 0x83E0)
                           for _ in range(32) for x in range(64)))

    def edges(x0, y0, x1, y1):          # inside: x0 <= x <= x1, y0 <= y <= y1
        out = []
        for a, b, c in ((1, 0, -x0), (-1, 0, x1), (0, 1, -y0), (0, -1, y1)):
            out += [(a & 0xFFFF) | (b & 0xFFFF) << 16,
                    (c & 0x3FFFFFFF) | 1 << 30]
        return out

    osd = {0x0A4: 1 << 31,                          # ChromaAlpha
           0x400: 1 << 1 | 8 | 7 << 4 | 16 << 16 | 16 << 24,
           0x524 + 4: 0xA0 | 0x30 << 8 | 0x50 << 16,
           0x600: 1, 0x604: gfx, 0x608: 32 << 16 | 64, 0x60C: 16 << 16 | 16,
           0x610: (128 // 4) << 19 | 255 << 8,
           0xA88: 38 | 75 << 8 | 15 << 16,
           0xA8C: (-22 & 0xFF) | (-43 & 0xFF) << 8 | 65 << 16,
           0xA90: 65 | (-55 & 0xFF) << 8 | (-11 & 0xFF) << 16}
    # mask 2: a mosaic at the source's weight 256, fully transparent
    for i, (word, e) in enumerate(((1 << 4, edges(96, 16, 159, 63)),
                                   (1, edges(176, 16, 271, 111)),
                                   (1 | 256 << 16, edges(192, 128, 271, 175)))):
        b = 0x404 + 36 * i
        osd[b] = word
        for k, x in enumerate(e):
            osd[b + 4 + 4 * k] = x
    for off, val in osd.items():
        qt.writel(v + off, val)
    mbw, mbh = w // 16, h // 16
    heads = [venc_avc_seq(mbw, mbh) + venc_avc_slice(0, 0, qp, 1)]
    regs = {0x024: src, 0x028: src + w * h, 0x02C: rec, 0x034: rec + 0x40000,
            0x068: nl, 0x06C: lst, 0x070: bs, 0x07C: 0x40000,
            0x084: (w // 4) << 16 | w // 4, 0x0A0: 1, 0x0A8: h << 16 | w,
            0x0B4: 0x10}
    pic = venc_code(qt, v, regs, heads, bs, hdr, lst)
    for off in osd:                     # off again for the next tests
        qt.writel(v + off, 0)
    r = subprocess.run(['ffmpeg', '-v', 'error', '-f', 'h264', '-i', '-',
                        '-f', 'rawvideo', '-pix_fmt', 'nv12', '-'],
                       input=pic, capture_output=True)
    o = r.stdout
    if len(o) < w * h * 3 // 2:
        check('the OSD picture decodes', (len(o), r.stderr[:200]),
              (w * h * 3 // 2, b''))
        return

    def yuv(x, yy):
        c = w * h + (yy // 2) * w + (x & ~1)
        return o[yy * w + x], o[c], o[c + 1]

    def near(a, b, t=8):
        return all(abs(p - q) <= t for p, q in zip(a, b))

    got = {'red': yuv(28, 30), 'green': yuv(64, 30), 'mask': yuv(128, 40),
           'source': yuv(200, 150)}
    want = {'red': (76, 84, 255), 'green': (149, 42, 18),
            'mask': (0xA0, 0x30, 0x50),
            'source': ((400 + 150) & 0xFF, 128, 128)}
    check('the graphic\'s red and green halves, the solid mask in palette '
          '1, the source elsewhere (Y, Cb, Cr within 8)',
          [(k, near(got[k], want[k]), got[k]) for k in sorted(got)],
          [(k, True, got[k]) for k in sorted(got)])
    blocks = []
    for by in (16, 32, 96):
        for bx in (176, 208, 256):
            vals = [o[(by + j) * w + bx + i] for j in range(2, 14)
                    for i in range(2, 14)]
            blocks.append(max(vals) - min(vals))
    check('the mosaic: each 16x16 block flat (the source ramps 2 a pixel, '
          '1 a line)', max(blocks) <= 6, True)
    clear = [max(vals) - min(vals) for vals in
             ([o[(by + j) * w + bx + i] for j in range(2, 14)
               for i in range(2, 14)] for by in (128, 144) for bx in (192, 240))]
    check('a mosaic at the source\'s weight 256: the source shows through '
          '(not flat)', min(clear) > 6, True)


def venc_code(qt, v, regs, heads, bs, hdr, lst):
    """One picture through NA51103's encoder: the slice headers into the
    BSDMA list, the registers, start; its bytes."""
    words, at = [len(heads)], hdr
    for x in heads:
        qt.write(at, x)
        words += [at, len(x) | (8 << 28)]
        at += (len(x) + 3) & ~3
    qt.write(lst, struct.pack('<%dI' % len(words), *words))
    for off, val in regs.items():
        qt.writel(v + off, val)
    qt.writel(v + 0x004, 0xFFFFFFFF)
    qt.writel(v + 0x000, 0x100)
    for _ in range(500):                # the encoder runs in a thread
        qt.step(1000 * 1000)
        if qt.readl(v + 0x004) & 0x1001:
            break
        time.sleep(0.01)
    return qt.read(bs, qt.readl(v + 0xD2C))


def venc_decode(name, stream, frames, w, h, h264, nmin=35):
    """ffmpeg the stream; every picture within nmin dB of its source."""
    if not shutil.which('ffmpeg'):
        print('  %s: no ffmpeg, decoding skipped' % name)
        return
    r = subprocess.run(['ffmpeg', '-v', 'error', '-f',
                        'h264' if h264 else 'hevc', '-i', '-',
                        '-f', 'rawvideo', '-pix_fmt', 'nv12', '-'],
                       input=stream, capture_output=True)
    fs = w * h * 3 // 2
    out = [r.stdout[i:i + fs] for i in range(0, len(r.stdout), fs)]
    ps = [round(venc_psnr(o[:w * h], f[:w * h]), 1)
          for o, f in zip(out, frames)]
    pc = [round(venc_psnr(o[w * h:], f[w * h:]), 1)
          for o, f in zip(out, frames)]
    print('  %s: %d bytes, luma PSNR %s, chroma %s' %
          (name, len(stream), ps, pc))
    check('%s: every picture decodes, luma and chroma within %d dB of the '
          'source' % (name, nmin),
          (len(out), r.stderr.strip()[:200], min(ps + pc + [99]) >= nmin),
          (len(frames), b'', True))


def test_na51103_venc_refs(qt, qemu):
    """Pictures whose reference is not the picture before, as
    open_kdrv_venc's temporal layers make them, and H.265 in several
    slices: x264 / x265 code them for real, and the streams decode to the
    moving source.
      H.264, three layers: picture k (k % 4) 0 refers to frame buffer A
    and records into it, 1 refers to A and records nothing (PIC bit 4
    off, nal_ref_idc 0), 2 refers to A and records into B, 3 refers to B,
    nothing; two references (the 0 pictures list A first).
      H.265, two layers: odd pictures refer to A, record nothing
    (TRAIL_N, the set POC - 1), even ones refer to A and record into it
    (the set POC - 2).
    Both once with the model rebuilding an encoder at the reference from
    the pictures since the IDR (and x264 forgetting a picture nothing
    refers to), once with h26x-rebuild=off: a picture whose reference no
    encoder holds is coded intra by an encoder set up afresh, which then
    holds it -- no history needed.
      H.265 slice split, plain P: a slice a CTB row (the last 48 lines):
    x265's own slices, inter coded; two CTB rows a slice: a slice an
    x265, intra."""
    print('nt98332: H.26x encoder: layered references, H.265 slices')
    sizes = {}
    for case in ('avc3', 'hevc2', 'hevc-rows1', 'hevc-rows2'):
        sizes[case] = venc_refs_case(qt, qemu, case)
    q2 = QTest(qemu, 'nt98332', ['-global', 'nvt-media.h26x-rebuild=off'])
    try:
        for case in ('avc3', 'hevc2'):
            sizes[case + '-intra'] = venc_refs_case(
                q2, qemu, case, ' (h26x-rebuild=off)')
    finally:
        q2.close()
    if all(sizes.get(c) for c in ('hevc-rows1', 'hevc-rows2')):
        check('H.265 slices of a CTB row coded inter: P pictures under a '
              'third of the intra-coded two-row slices\'',
              sizes['hevc-rows1'][1] * 3 < sizes['hevc-rows2'][1], True)
    for c in ('avc3', 'hevc2'):
        if sizes.get(c) and sizes.get(c + '-intra'):
            check('%s with h26x-rebuild=off: larger (more intra pictures)' % c,
                  sizes[c + '-intra'][0] > sizes[c][0], True)


def test_na51103_venc_streams(qt, qemu):
    """Six H.264 streams coded in turn, picture by picture (as the stock
    AHB80N04R-MH-V3 App's nine or more are): each keeps its encoder, so
    every P picture is coded for real and every stream decodes.  With
    four stream slots the streams evicted each other and their P pictures
    were filler slices."""
    print('nt98332: H.26x encoder: six streams in turn')
    if not venc_codes(qemu, 'x264'):
        print('  built without x264, skipped')
        return
    v, w, h, qp, n, ns = 0x2F0500000, 128, 112, 26, 3, 6
    src, rec, bs, hdr, lst, nl = (0x2000000, 0x2200000, 0x2600000,
                                  0x2700000, 0x2710000, 0x2720000)
    streams = [b''] * ns
    frames = [[] for _ in range(ns)]
    coded = []
    for k in range(n):
        for s in range(ns):
            y, uv = venc_source(k + s % 3, w, h)
            frames[s].append(y + uv)
            sy = src + (s * n + k) * 0x8000
            qt.write(sy, y)
            qt.write(sy + w * h, uv)
            fa = rec + s * 0x20000
            out, ref = (fa, fa + 0x10000) if k % 2 == 0 else \
                       (fa + 0x10000, fa)
            heads = [venc_avc_slice(k, 0, qp, 1)]
            if k == 0:
                heads[0] = venc_avc_seq(w // 16, h // 16) + heads[0]
            regs = {0x024: sy, 0x028: sy + w * h, 0x02C: out, 0x034: ref,
                    0x068: nl, 0x06C: lst + s * 0x400, 0x070: bs,
                    0x07C: 0x40000, 0x084: (w // 4) << 16 | w // 4,
                    0x0A0: 1, 0x0A8: h << 16 | w, 0x0B4: 0x10 | (k > 0)}
            pic = venc_code(qt, v, regs, heads, bs, hdr + s * 0x400,
                            lst + s * 0x400)
            types = [c & 0x1F for c in (pic[i + 3] for i in
                                         range(len(pic) - 3)
                                         if pic[i:i + 3] == b'\0\0\1')]
            coded.append(12 not in types)
            streams[s] += pic
    check('six streams, three pictures each, coded in turn: no filler '
          'slice', coded, [True] * (n * ns))
    for s in range(ns):
        venc_decode('stream %d of six' % s, streams[s], frames[s], w, h,
                    True)


def test_na51103_venc_fast(qemu):
    """-M venc-fast=on: the IDR coded for real, the P pictures after it
    filler (a filler data NAL unit, no slice); the stream decodes to the
    IDR.
    Default (off): every picture coded (test_na51103_venc_streams)."""
    print('nt98332: H.26x encoder: venc-fast=on')
    if not venc_codes(qemu, 'x264'):
        print('  built without x264, skipped')
        return
    qt = QTest(qemu, 'nt98332,venc-fast=on')
    try:
        v, w, h, qp, n = 0x2F0500000, 128, 112, 26, 4
        src, rec, bs, hdr, lst, nl = (0x2000000, 0x2200000, 0x2600000,
                                      0x2700000, 0x2710000, 0x2720000)
        stream, frames, coded = b'', [], []
        for k in range(n):
            y, uv = venc_source(k, w, h)
            frames.append(y + uv)
            sy = src + k * 0x8000
            qt.write(sy, y)
            qt.write(sy + w * h, uv)
            out, ref = (rec, rec + 0x10000) if k % 2 == 0 else \
                       (rec + 0x10000, rec)
            heads = [venc_avc_slice(k, 0, qp, 1)]
            if k == 0:
                heads[0] = venc_avc_seq(w // 16, h // 16) + heads[0]
            regs = {0x024: sy, 0x028: sy + w * h, 0x02C: out, 0x034: ref,
                    0x068: nl, 0x06C: lst, 0x070: bs, 0x07C: 0x40000,
                    0x084: (w // 4) << 16 | w // 4, 0x0A0: 1,
                    0x0A8: h << 16 | w, 0x0B4: 0x10 | (k > 0)}
            pic = venc_code(qt, v, regs, heads, bs, hdr, lst)
            types = [c & 0x1F for c in (pic[i + 3] for i in
                                         range(len(pic) - 3)
                                         if pic[i:i + 3] == b'\0\0\1')]
            coded.append(12 not in types)
            stream += pic
    finally:
        qt.close()
    check('venc-fast=on: the IDR coded, the three P pictures filler',
          coded, [True, False, False, False])
    if shutil.which('ffmpeg'):
        r = subprocess.run(['ffmpeg', '-v', 'error', '-f', 'h264', '-i',
                            '-', '-f', 'rawvideo', '-pix_fmt', 'nv12', '-'],
                           input=stream, capture_output=True)
        fs = w * h * 3 // 2
        out = [r.stdout[i:i + fs] for i in range(0, len(r.stdout), fs)]
        check('it decodes without error: the IDR, its source within 35 dB '
              '(the P pictures are filler data, no picture)',
              (len(out), r.stderr.strip()[:200],
               venc_psnr(out[0][:w * h], frames[0][:w * h]) >= 35 if out
               else False),
              (1, b'', True))


def venc_refs_case(qt, qemu, case, suffix=''):
    """One of test_na51103_venc_refs's streams; (bytes, P picture bytes)"""
    v = 0x2F0500000
    w, h, qp, n = 320, 240, 26, 9
    src, rec, bs, hdr, lst, nl = (0x2000000, 0x2200000, 0x2600000,
                                  0x2700000, 0x2710000, 0x2720000)
    fa, fb = rec, rec + 0x40000
    h264 = case == 'avc3'
    name = {'avc3': 'H.264 three layers', 'hevc2': 'H.265 two layers',
            'hevc-rows1': 'H.265 four slices of a CTB row',
            'hevc-rows2': 'H.265 two slices of two CTB rows'}[case] + suffix
    if not venc_codes(qemu, 'x264' if h264 else 'x265'):
        print('  %s: built without the encoder, skipped' % name)
        return None
    stream, frames, coded, pbytes = b'', [], [], 0
    for k in range(n):
        y, uv = venc_source(k, w, h)
        frames.append(y + uv)
        sy = src + k * 0x20000
        qt.write(sy, y)
        qt.write(sy + w * h, uv)
        if case == 'avc3':
            lay = k % 4
            ref = fb if lay == 3 else fa
            out = None if lay in (1, 3) else fb if lay == 2 else fa
            heads = [venc_avc_slice(k, 0, qp, 1, fn=(k + 1) // 2,
                                    ref=out is not None,
                                    mod=1 if k and not lay else None)]
            seq = venc_avc_seq(w // 16, h // 16, 2) if k == 0 else b''
        elif case == 'hevc2':
            ref, out = fa, (fa if k % 2 == 0 else None)
            heads = [venc_hevc_slice(k, qp, rps=None if k == 0 else
                                     (0 if k % 2 else 1),
                                     ref=out is not None), b'\0']
            seq = venc_hevc_seq(w, h, 2) if k == 0 else b''
        else:
            ref, out = (fa, fb) if k % 2 else (fb, fa)
            rows = 1 if case == 'hevc-rows1' else 2
            heads = [venc_hevc_slice(k, qp, addr=5 * r, abits=5)
                     for r in range(0, 4, rows)] + [b'\0']
            seq = venc_hevc_seq(w, h) if k == 0 else b''
        heads[0] = seq + heads[0]
        regs = {0x024: sy, 0x028: sy + w * h,
                0x02C: out or fa, 0x034: ref,
                0x068: nl, 0x06C: lst, 0x070: bs, 0x07C: 0x40000,
                0x084: (w // 4) << 16 | w // 4,
                0x0A0: 1 if h264 else 0, 0x0A8: h << 16 | w,
                0x0B4: (0x10 if out else 0) | (k > 0)}
        pic = venc_code(qt, v, regs, heads, bs, hdr, lst)
        types = [(c >> 1) & 0x3F if not h264 else c & 0x1F
                 for c in (pic[i + 3] for i in range(len(pic) - 3)
                           if pic[i:i + 3] == b'\0\0\1')]
        coded.append(all(t not in (12, 38) for t in types))
        stream += pic
        pbytes += len(pic) if k else 0
    check('%s: %d pictures, every one coded (no filler NAL unit)' %
          (name, n), coded, [True] * n)
    venc_decode(name, stream, frames, w, h, h264)
    return len(stream), pbytes


def test_na51103_ir(qemu, tmp):
    """nvt-ir (0x2_F0130000, SPI 25), as nvt_ir_fr.c drives it: a frame
    delivered by qom-set, to an enabled receiver only."""
    print('nt98332: IR remote')
    mon = os.path.join(tmp, 'ir.qmp')
    qt = QTest(qemu, 'nt98332', ['-qmp', 'unix:%s,server=on,wait=off' % mon])
    ir, gic = 0x2F0130000, 0x2FFF01000
    def pending():
        n = 32 + 25
        return bool(qt.readl(gic + 0x200 + n // 32 * 4) & 1 << n % 32)
    def send(frame):
        qmp(mon, 'qom-set', path='/machine/ir', property='frame', value=frame)
    try:
        qt.writel(gic + 0x100 + (32 + 25) // 32 * 4, 1 << (32 + 25) % 32)
        qt.writel(ir + 0x08, 0x0B)                  # RD, ERR, REP
        send(0x00FF02FD)
        check('IR disabled: a frame is dropped', qt.readl(ir + 0x0C), 0)
        qt.writel(ir + 0x00, 0x002001A1)            # the NVRs' CTRL
        qt.writel(ir + 0x18, 0x00FF02FD)            # match data
        send(0x00FF02FD)
        check('enabled: the frame in DATA, ready and match, SPI 25',
              (qt.readl(ir + 0x10), qt.readl(ir + 0x0C) & 0x5, pending()),
              (0x00FF02FD, 0x5, True))
        send(0x00FF10EF)
        check('another before ready is cleared: overrun',
              qt.readl(ir + 0x0C) & 0x10, 0x10)
        qt.writel(ir + 0x0C, 0x1F)
        check('STS write-1-to-clear drops the line',
              (qt.readl(ir + 0x0C), pending()), (0, False))
        qmp(mon, 'qom-set', path='/machine/ir', property='repeat', value=True)
        check('a repeat code with repeat detect on: STS bit 3',
              qt.readl(ir + 0x0C) & 0x8, 0x8)
    finally:
        qt.close()


def test_nt98332_handoff(qemu, tmp):
    """NA51103's real-loader boot: the boot core runs an AArch32 loader
    from SRAM, which puts an AArch64 program at 0 and warm-resets (RMR)."""
    print('nt98332: the loader\'s warm reset into AArch64')
    a32 = [0xEE390F50, 0xE7E10C50, 0xE2800031,  # L2CTLR [25:24] + '1'
           0xE59F1034, 0xE5810000,              # to the UART at 0xF0280000
           0xE59F2030, 0xE3A03000, 0xE3A04010,  # 16 words 0xFE000100 -> 0
           0xE4925004, 0xE4835004, 0xE2544001, 0x1AFFFFFB, 0xF57FF04F,
           0xE3A03003, 0xEE0C3F50,              # RMR = AA64 | RR
           0xF57FF06F, 0xE320F003, 0xEAFFFFFE, 0xF0280000, 0xFE000100]
    a64 = [0xD53800A0, 0x92401C00, 0xB5000100,  # core 0 only:
           0xD5384241, 0xD342FC21, 0x1100C021,  # '0' + CurrentEL,
           0x180000C2, 0xB9000041, 0x52800961,  # then 'K', to 0xF0280000
           0xB9000041, 0xD503207F, 0x17FFFFFF, 0xF0280000]
    ldr = bytearray(0x200)
    struct.pack_into('<II', ldr, 0, 0xFE000040, 0xFE000000)
    struct.pack_into('<I', ldr, 0x24, len(ldr))
    struct.pack_into('<%dI' % len(a32), ldr, 0x40, *a32)
    struct.pack_into('<%dI' % len(a64), ldr, 0x100, *a64)
    img = os.path.join(tmp, 'ldr332.bin')
    open(img, 'wb').write(bytes(ldr) + b'\xff' * ((16 << 20) - len(ldr)))
    uart = os.path.join(tmp, 'ldr332.txt')
    p = subprocess.Popen([qemu, '-M', 'nt98332,flash-file=' + img,
                          '-display', 'none', '-nodefaults',
                          '-serial', 'file:' + uart],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(3)
    p.kill()
    p.wait()
    out = open(uart, 'rb').read()
    check('the boot core\'s L2CTLR counts the two A53s', out[:1], b'2')
    check('RMR: core 0 comes up in AArch64 at EL3, the UART at 0xF0280000',
          out[1:], b'3K')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--qemu', default='./qemu-src/build/qemu-system-arm')
    ap.add_argument('--qemu-aarch64',
                    default='./qemu-src/build/qemu-system-aarch64')
    args = ap.parse_args()
    # Images up to 128 MiB go here, under /tmp: always remove them.
    with tempfile.TemporaryDirectory() as tmp:
        run(args, tmp)


def run(args, tmp):

    # The RTC on the virtual clock, so clock_step moves it.
    qt = QTest(args.qemu, 'nt98562', ['-rtc', 'clock=vm'])
    try:
        test_top_cg(qt)
        test_wdt(qt)
        test_gpio(qt)
        test_rtc(qt)
        test_uart(qt)
    finally:
        qt.close()

    flash = os.path.join(tmp, 'flash.bin')
    open(flash, 'wb').write(random.Random(3).randbytes(8 << 20))
    # -kernel keeps the boot ROM, which wants an NVT image, out of it
    stub = os.path.join(tmp, 'stub.bin')
    open(stub, 'wb').write(b'\xfe\xff\xff\xea')     # b .
    # pio-tail-hold as on the NA51103 (the nt98562 leaves it off)
    qt = QTest(args.qemu, 'nt98562,flash-file=' + flash,
               ['-kernel', stub, '-global', 'nvt-flash.pio-tail-hold=on'])
    try:
        test_flash(qt, flash)
    finally:
        qt.close()
    test_boot_rom(args.qemu, tmp)
    test_rom_uart(args.qemu, tmp)
    test_rom_fallback(args.qemu, tmp)
    test_rom_eth(args.qemu, tmp)
    test_loader_models(args.qemu, tmp)

    for with_oob in (False, True):
        nand = os.path.join(tmp, 'nand.bin')
        make_nand(nand, with_oob)
        qt = QTest(args.qemu, 'nt98566,flash-file=' + nand, ['-kernel', stub])
        try:
            test_nand(qt, nand, with_oob)
        finally:
            qt.close()
        os.unlink(nand)

    test_nand_w25n512gv(args.qemu, tmp, stub)

    pcap = os.path.join(tmp, 'eth.pcap')
    qt = QTest(args.qemu, 'nt98562',
               ['-netdev', 'user,id=n0,restrict=on',
                '-nic', 'none',
                '-global', 'nvt-eqos.netdev=n0',
                '-object', 'filter-dump,id=d0,netdev=n0,file=' + pcap])
    try:
        test_eqos(qt, pcap)
    finally:
        qt.close()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('127.0.0.1', 0))
    peer = sock.getsockname()[1]
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    probe.bind(('127.0.0.1', 0))
    port = probe.getsockname()[1]
    probe.close()
    qt = QTest(args.qemu, 'nt98562',
               ['-netdev', 'socket,id=n0,udp=127.0.0.1:%d,'
                'localaddr=127.0.0.1:%d' % (peer, port),
                '-nic', 'none', '-global', 'nvt-eqos.netdev=n0'])
    try:
        test_eqos_rx(qt, sock, port)
    finally:
        qt.close()
        sock.close()

    card = os.path.join(tmp, 'sd.img')
    open(card, 'wb').write(random.Random(9).randbytes(4 << 20))
    qt = QTest(args.qemu, 'nt98562',
               ['-drive', 'if=sd,index=0,format=raw,file=' + card])
    try:
        test_sdio(qt, card)
    finally:
        qt.close()

    emmc = os.path.join(tmp, 'emmc.img')
    open(emmc, 'wb').write(bytes(4 << 20))
    qt = QTest(args.qemu, 'nt98566',
               ['-drive', 'if=sd,index=2,format=raw,file=' + emmc])
    try:
        test_emmc(qt)
    finally:
        qt.close()

    qt = QTest(args.qemu, 'nt98566,sensor=sc401ai')
    try:
        test_i2c(qt)
    finally:
        qt.close()

    for sensor in ('os05a10', 'os04a10'):
        qt = QTest(args.qemu, 'nt98566,sensor=' + sensor)
        try:
            test_ov_sensor_id(qt, sensor)
        finally:
            qt.close()

    qt = QTest(args.qemu, 'nt98566,sensor=gc5603')
    try:
        test_gc5603_id(qt)
    finally:
        qt.close()

    qt = QTest(args.qemu, 'nt98566',
               ['-device', 'w25q80,bus=spi,id=flash'])
    try:
        test_spi(qt)
    finally:
        qt.close()

    qt = QTest(args.qemu, 'nt98566')
    try:
        test_pwm(qt)
    finally:
        qt.close()

    qt = QTest(args.qemu, 'nt98562')
    try:
        test_timer(qt)
    finally:
        qt.close()

    qt = QTest(args.qemu, 'nt98566')
    try:
        test_media(qt)
    finally:
        qt.close()

    qt = QTest(args.qemu, 'nt98566')
    try:
        test_pixels(qt)
    finally:
        qt.close()
    test_sie_picture(args.qemu)

    qt = QTest(args.qemu, 'nt98566')
    try:
        test_media_narrow(qt)
        test_ipp_direct(qt)
        test_ipp_list_mode_beside_the_sie(qt)
        test_ipp_direct_mid_frame(qt)
    finally:
        qt.close()

    qt = QTest(args.qemu, 'nt98566')
    try:
        test_ipp_waits(qt)
        test_ipp_chain(qt)
        test_ipp_chain_lists(qt)
        test_ime_sce(qt)
        test_h26x_sce(qt, args.qemu)
    finally:
        qt.close()

    mon = os.path.join(tmp, 'mon.sock')
    qt = QTest(args.qemu, 'nt98566',
               ['-monitor', 'unix:%s,server=on,wait=off' % mon])
    try:
        test_display(qt, mon)
        test_display_blink(qt)
    finally:
        qt.close()

    qt = QTest(args.qemu, 'nt98566')
    try:
        test_dsi(qt)
    finally:
        qt.close()

    qt = QTest(args.qemu, 'nt98566')
    try:
        test_ai(qt)
        test_ai_compute(qt)
        test_ai_detect(qt)
        test_ai_face(qt)
        test_ai_fcd_batch(qt)
        test_md(qt)
        test_ive(qt)
    finally:
        qt.close()

    wav = os.path.join(tmp, 'audio.wav')
    qt = QTest(args.qemu, 'nt98566,audiodev=snd0',
               ['-audiodev', 'wav,id=snd0,path=' + wav])
    try:
        test_audio(qt, wav)
    finally:
        qt.close()

    qt = QTest(args.qemu, 'nt98566')
    try:
        test_gfx(qt)
    finally:
        qt.close()

    qt = QTest(args.qemu, 'nt98566')
    try:
        test_crypto(qt)
        test_hash(qt)
        test_rsa(qt)
    finally:
        qt.close()

    stick = os.path.join(tmp, 'stick.img')
    open(stick, 'wb').write(bytes(1 << 20))
    qt = QTest(args.qemu, 'nt98566',
               ['-drive', 'if=none,id=s,format=raw,file=' + stick,
                '-device', 'usb-storage,drive=s'])
    try:
        test_usb(qt, True)
        test_otp(qt)
    finally:
        qt.close()

    qt = QTest(args.qemu, 'nt98566')
    try:
        test_usb(qt, False)
        print('nt98566')
        check('same die, same chip ID', qt.readl(TOP + 0xF0) >> 16, 0x7021)
        check('no card: C_GPIO 9 high', qt.readl(GPIO + 0x00) >> 9 & 1, 1)
        check('SP2_CLK gate (CLK_EN1 bit 30) closed out of reset, the rest '
              'open', qt.readl(CG + 0x74), 0xBFFFFFFF)
    finally:
        qt.close()

    locks = os.path.join(tmp, 'locks.bin')
    open(locks, 'wb').write(random.Random(13).randbytes(8 << 20))
    qt = QTest(args.qemu, 'nt98562,flash-file=' + locks, ['-kernel', stub])
    try:
        test_flash_locks(qt, locks)
    finally:
        qt.close()
    os.unlink(locks)
    test_flash_protection(args.qemu, tmp, stub)

    test_nt98533(args.qemu, tmp)

    if os.path.exists(args.qemu_aarch64):
        test_nt98332_boot(args.qemu_aarch64, tmp)
        test_nt98331_a32(args.qemu_aarch64, tmp)
        test_nt98332_handoff(args.qemu_aarch64, tmp)
        test_na51103_ir(args.qemu_aarch64, tmp)
        test_na51103_dai(args.qemu_aarch64, tmp)
        test_na51103_dai_vendor(args.qemu_aarch64, tmp)
        test_na51103_dai_sessions_rate(args.qemu_aarch64, tmp)
        test_na51103_dai_txlb(args.qemu_aarch64, tmp)
        test_na51103_dai_tx2(args.qemu_aarch64, tmp)
        test_na51103_dai_formats(args.qemu_aarch64, tmp)
        test_na51103_dai_migration(args.qemu_aarch64, tmp)
        test_na51103_arb(args.qemu_aarch64, tmp)
        test_na51103_arb_windows(args.qemu_aarch64, tmp)
        test_vcap_migration(args.qemu_aarch64, tmp)
        test_nt98633(args.qemu_aarch64, tmp)
        test_h26xdec_check_h264(args.qemu_aarch64, 'nt98332', NA51103_DEC)
        test_na51103_vpe_async(args.qemu_aarch64)
        test_na51103_venc_window(args.qemu_aarch64)
        test_nt98332_dec_sub(args.qemu_aarch64)
        test_h26xdec_check_h265(args.qemu_aarch64, 'nt98332', NA51103_DEC)
        test_na51103_wdt(args.qemu_aarch64)
        test_na51103_cg(args.qemu_aarch64)
        test_cvbs(args.qemu_aarch64, 'nt98332', 0x2F0820000, 0x2F0840000,
                  0, tmp)
        test_lcd310_writeback(args.qemu_aarch64, 'nt98332', 0x2F0800000,
                              0x2F0820000, 0, tmp)
        test_lcd300_async(args.qemu_aarch64, 'nt98332', 0x2F0800000, 0)
        test_lcd310_iq_cursor(args.qemu_aarch64, 'nt98332', 0x2F0800000, 0,
                              tmp)
        test_lcd210_features(args.qemu_aarch64, 'nt98332', 0x2F0820000,
                             0x2F0840000, 0, tmp)
        # the DDC: I2C 3 (the tree's id 3, i2c4@f01f0000)
        test_hdmi_hotplug(args.qemu_aarch64, 'nt98332', 0x2F0880000,
                          lambda qt, o, n: ddc_nvt_i2c(qt, 0x2F01F0000, o, n),
                          False, tmp)
        qt = QTest(args.qemu_aarch64, 'nt98332')
        try:
            test_na51103_gpio(qt)
            test_nt98332_dec(qt)
            test_nt98332_vpe(qt)
            test_vpe_16x2(qt)
            test_na51103_vp_engines(qt)
            test_osg_drawing(qt, 0x2F0300000, 0x01600000, 'nt98332')
            test_osg_mb(qt, 0x2F0300000, 0x01600000, 'nt98332', 0x340)
            test_na51103_vpe_pixels(qt)
            test_na51103_age(qt)
            test_na51103_loader_models(qt)
            test_na51103_hwcopy(qt)
            test_na51103_jpeg_decode(qt)
            test_na51103_venc(qt)
            test_na51103_venc_pictures(qt, args.qemu_aarch64)
            test_na51103_venc_osd(qt, args.qemu_aarch64)
            test_na51103_venc_refs(qt, args.qemu_aarch64)
            test_na51103_venc_streams(qt, args.qemu_aarch64)
        finally:
            qt.close()
        test_na51103_venc_fast(args.qemu_aarch64)
    else:
        print('nt98332: %s not built, skipped' % args.qemu_aarch64)
    qt = QTest(args.qemu, 'nt98323')
    try:
        test_na51103_venc_pictures(qt, args.qemu, 0xFC603000, True)
    finally:
        qt.close()

    test_rng(args.qemu, tmp)
    test_uart_rx_after_fifo_reset(args.qemu, tmp)
    test_fdt(args.qemu, tmp)
    test_na51055(args.qemu, tmp)
    test_board_pins(args.qemu, tmp)
    test_dram2_large_ram(args.qemu, tmp)
    test_nand_stand_in(args.qemu, args.qemu_aarch64, tmp)
    test_nt98323(args.qemu, tmp)
    test_nt98323_periph(args.qemu, tmp)
    test_nt98323_eeprom_buses(args.qemu)
    test_nt98323_display(args.qemu, tmp)
    test_lcd310_iq_cursor(args.qemu, 'nt98323', NA51068_LCD, 0, tmp)
    test_hdmi_hotplug(args.qemu, 'nt98323', NA51068_HDMI,
                      lambda qt, o, n: ddc_ftiic(qt, NA51068_I2C0 + 3 * 0x20000,
                                                 o, n), True, tmp)
    test_cvbs(args.qemu, 'nt98323', 0xFDB00000, 0xFAD00000, 0, tmp)
    test_lcd210_features(args.qemu, 'nt98323', 0xFDB00000, 0xFAD00000, 0,
                         tmp)
    test_lcd310_writeback(args.qemu, 'nt98323', NA51068_LCD, 0xFDB00000, 0,
                          tmp)
    test_lcd300_async(args.qemu, 'nt98323', NA51068_LCD, 0)
    test_nt98323_dec(args.qemu)
    test_h26xdec_check_h264(args.qemu, 'nt98323', NA51068_DEC)
    test_h26xdec_check_h265(args.qemu, 'nt98323', NA51068_DEC)
    test_nt98323_audio(args.qemu, tmp)
    test_nt98323_dma_bounds(args.qemu, tmp)
    test_nt98323_vpe321(args.qemu)
    test_nt98323_vpe321_pixels(args.qemu)
    test_nt98323_vpe321_more(args.qemu)
    qt = QTest(args.qemu, 'nt98323')
    try:
        test_osg_drawing(qt, 0xFD100000, 0x01600000, 'nt98323')
        test_osg_mb(qt, 0xFD100000, 0x01600000, 'nt98323', 0)
    finally:
        qt.close()
    test_nt98323_dei321(args.qemu)
    test_nt98323_tse(args.qemu)
    test_ddr_window(args.qemu, args.qemu_aarch64)
    test_dei_pixels(args.qemu, args.qemu_aarch64)
    test_nt98323_gm2d(args.qemu, tmp)
    test_adc_thermal(args.qemu, tmp)
    test_migration(args.qemu, tmp)
    test_spi_migration(args.qemu, tmp)
    test_imx415_power(args.qemu, tmp)
    test_ptz(args.qemu, tmp)
    test_ptz_option(args.qemu, args.qemu_aarch64)
    test_lens(args.qemu, tmp)
    test_board_e340(args.qemu, tmp)
    test_board_e1pro(args.qemu, tmp)
    test_aic8800_usb(args.qemu)
    test_rtc_no_crystal(args.qemu, args.qemu_aarch64)

    print('%d failure(s)' % failures)
    if failures:
        sys.exit(1)


if __name__ == '__main__':
    main()
