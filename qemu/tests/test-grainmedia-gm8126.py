#!/usr/bin/env python3
"""Register-level checks of the Grain Media GM8126 models, no guest needed.

As test-grainmedia.py (whose qtest client this borrows), for the blocks the
gm8126 machine has instead of the GM813x's (docs/grainmedia.md, "GM8126"):

  - the mask ROM: nsboot unswapped from the word-swapped NOR into SRAM;
  - gm-sys8126: chip ID, the DDR size in the AHB controller, the frequency
    change (0x0C bit 2 -> interrupt 8 -> 0x20 bit 17);
  - gm-intc010: both banks, level and edge inputs, through the CPU's view;
  - gm-ssp-spi + the NOR: JEDEC ID by PIO with the GPIO select, 32-bit
    frames most significant byte first, a read by the DMAC on lines 0 / 1;
  - gm-ssp in the GM8126's flavour (SSP2, I2S): samples at the rate the
    ADDA300's PMU registers give, none with its clock gated, a capture by
    the DMAC on line 4;
  - gm-sdc010: an empty slot, the FIFO depth in 0x9C, and the card-detect
    pin in either sense; gm-cap020: a link list run, the picture, the
    status and the interrupt, a list not yet collected left alone;
  - gm-isp210: frames once started, the frame bits on their lines whatever
    the mask, the statistics only unmasked, write 1 to clear, a CMI list
    applied at once and one held for the vertical blanking, one that starts
    the frames, the AE / AWB records (ping-pong) and the histogram of a
    neutral grey, the colour gains in the AE's only; how many frames the
    OV9710's exposure and gain and the colour gains take to show;
  - gm-scal010: a 4:2:2 job; gm-mcp100: MPEG-4 I and P VOPs through the
    mailbox, the command latched, decoded with ffmpeg when it is there and
    compared with the source; gm-h264e mcp200: an IDR and a P picture
    through the header packer, decoded likewise;
  - gm-ftmac110: descriptors both ways over a socket netdev;
  - a migration round trip.

    python3 qemu/tests/test-grainmedia-gm8126.py [--qemu PATH] [--ffmpeg PATH]
"""
import argparse
import importlib.util
import os
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location(
    'gm813x', os.path.join(HERE, 'test-grainmedia.py'))
gm = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gm)
check, QTest = gm.check, gm.QTest

AHBC, PMU, INTC = 0x90000000, 0x99000000, 0x99500000
GPIO0, SSP, SDC, DMAC = 0x99400000, 0x98200000, 0x92800000, 0x92600000
SSP2 = 0x98A00000
CAP, SCAL, MAC = 0x90B00000, 0x92400000, 0x92500000
SRAM, NODE, MCP = 0x94300000, 0x94308000, 0x94320000
H264, WRAP = 0x94000000, 0x94100000
BUF = 0x01000000
W, H = 64, 48


def make_image(path):
    img = bytearray(b'\xff' * (16 << 20))
    img[0:24] = struct.pack('<8s4I', b'GM8126', 0x6000, 0x6000, 0xA6000,
                            0xD6000)
    img[0xFE:0x100] = b'\x55\xaa'
    code = struct.pack('<4I', 0xEA00000E, 0x11223344, 0xE1A00000, 0xDEADBEEF)
    img[0x1000:0x1010] = struct.pack('<IIII', 0x805A474D, 0, len(code), 0)
    img[0x1100:0x1100 + len(code)] = code
    img[0x2000:0x2100] = bytes(range(256))
    out = bytearray(len(img))
    for i in range(4):
        out[i::4] = img[3 - i::4]
    with open(path, 'wb') as f:
        f.write(out)
    return code


def test_boot_rom(qt, code):
    print('mask ROM')
    check('nsboot in SRAM', qt.read(SRAM, len(code)), code)
    check('entered at 0', qt.readl(4), SRAM)
    qt.writel(0x10000000 + 0x2000, 0x12345678)
    check('DDR before the remap', qt.readl(0x2000), 0x12345678)


def test_sys(qt):
    print('PMU / AHBC / INTC')
    check('chip ID', qt.readl(PMU) >> 8, 0x812620)
    check('DDR size', qt.readl(AHBC + 0x18) >> 16 & 15, 7)
    qt.writel(INTC + 0x04, 1 << 8)
    qt.writel(PMU + 0x0C, 4)
    check('not at once', qt.readl(INTC + 0x14), 0)
    qt.step(1000000)
    check('interrupt 8', qt.readl(INTC + 0x14), 1 << 8)
    check('status', qt.readl(PMU + 0x20), 1 << 17)
    qt.writel(PMU + 0x20, 1 << 17)
    check('cleared', qt.readl(INTC + 0x14), 0)


def cs(qt, on):
    qt.writel(GPIO0 + 0x08, 1 << 14)
    qt.writel(GPIO0 + (0x14 if on else 0x10), 1 << 14)


def spi_word(qt, v, bits):
    qt.writel(SSP + 4, (bits - 1) << 16)
    qt.writel(SSP + 0x18, v)
    check_n = qt.readl(SSP + 0x0C) >> 4 & 0x1F
    return qt.readl(SSP + 0x18) if check_n else None


def test_spi(qt):
    print('gm-ssp-spi')
    cs(qt, False)
    qt.writel(SSP + 8, 0xD)
    cs(qt, True)
    spi_word(qt, 0x9F, 8)
    check('JEDEC ID', [spi_word(qt, 0, 8) for _ in range(3)],
          [0xC2, 0x20, 0x18])
    cs(qt, False)
    cs(qt, True)
    spi_word(qt, 0x03002000, 32)
    check('32-bit frames undo the swap', spi_word(qt, 0, 32), 0x03020100)
    cs(qt, False)
    # nsboot's: receive on channel 2 (line 0), dummies on 3 (line 1)
    cs(qt, True)
    spi_word(qt, 0x03002000, 32)
    n = 0x100
    qt.writel(BUF - 4, 0)
    qt.writel(DMAC + 0x24, 1)
    for ch, cfg, src, dst, ccr in ((2, 0x80, SSP + 0x18, BUF, 0x12C1),
                                   (3, 0x2200, BUF - 4, SSP + 0x18, 0x12D1)):
        b = DMAC + 0x100 + ch * 0x20
        qt.writel(b + 4, cfg)
        qt.writel(b + 8, src)
        qt.writel(b + 12, dst)
        qt.writel(b + 0x14, n // 4)
        qt.writel(b + 0x10, 0)
        qt.writel(b, ccr)
    qt.writel(SSP + 0x10, 0x1130)
    for _ in range(200):
        qt.step(1000)
        if qt.readl(DMAC + 0x14) & 4:
            break
    check('a DMA read', qt.read(BUF, n), bytes(range(256)))
    qt.writel(SSP + 0x10, 0)
    cs(qt, False)


def s16(v):
    return v - 0x10000 if v & 0x8000 else v


def test_audio(qt):
    print('gm-ssp (SSP2, ADDA300)')
    qt.writel(PMU + 0x78, (qt.readl(PMU + 0x78) & ~(0x3F << 24)) | 49 << 24)
    qt.writel(PMU + 0x8C, 0x4442)               # 12 MHz MCLK / 1500: 8 kHz
    check('TX FIFO not full at reset', qt.readl(SSP2 + 0x0C) & 2, 2)
    for _ in range(16):
        qt.writel(SSP2 + 0x18, 0)
    check('TX FIFO full after 16', qt.readl(SSP2 + 0x0C) & 2, 0)
    qt.writel(SSP2 + 0x08, 0x0C)                # clear both FIFOs
    qt.writel(SSP2 + 0x00, 0x3120)              # I2S slave, mono
    qt.writel(SSP2 + 0x04, 0x090F0000)
    qt.writel(SSP2 + 0x10, 4 << 8)
    qt.writel(SSP2 + 0x08, 3)                   # SSPEN | TXDOE: both ways
    qt.step(1000000)
    lvl = (qt.readl(SSP2 + 0x0C) >> 4) & 0x1F
    check('8 kHz: 8 samples in 1 ms', lvl, 8)
    smp = [s16(qt.readl(SSP2 + 0x18)) for _ in range(8)]
    check('a 1 kHz tone, one period', (smp[0], max(smp) > 5000,
                                        min(smp) < -5000), (0, True, True))
    qt.writel(PMU + 0x8C, 0x1012)               # code 1: 16 kHz
    qt.step(1000000)
    check('16 kHz from the PMU: 16 in 1 ms',
          (qt.readl(SSP2 + 0x0C) >> 4) & 0x1F, 16)
    qt.writel(SSP2 + 0x08, 0x0F)
    qt.writel(PMU + 0x3C, qt.readl(PMU + 0x3C) | 1 << 23)
    qt.step(1000000)
    check('no samples with the ADDA300 clock gated',
          (qt.readl(SSP2 + 0x0C) >> 4) & 0x1F, 0)
    qt.writel(PMU + 0x3C, qt.readl(PMU + 0x3C) & ~(1 << 23))
    qt.writel(PMU + 0x8C, 0x4442)
    # snd_ftssp010's capture: channel 4, handshake line 4, 16-bit
    n = 64
    qt.write(BUF, bytes(2 * n))
    b = DMAC + 0x100 + 4 * 0x20
    qt.writel(DMAC + 0x24, 1)
    qt.writel(b + 4, 0xA0)
    qt.writel(b + 8, SSP2 + 0x18)
    qt.writel(b + 12, BUF)
    qt.writel(b + 0x14, n)
    qt.writel(b + 0x10, 0)
    qt.writel(b, 0x00C109C3)
    qt.writel(SSP2 + 0x08, 0x0F)
    qt.writel(SSP2 + 0x10, 0x411)               # RX DMA, threshold 4
    for _ in range(40):
        qt.step(1000000)
        if qt.readl(DMAC + 0x14) & (1 << 4):
            break
    got = struct.unpack('<%dh' % n, qt.read(BUF, 2 * n))
    check('a DMA capture: the tone, 8 samples a period',
          (got[0], got[8], max(got) > 5000), (0, 0, True))
    check('never overruns', qt.readl(SSP2 + 0x14), 0)
    qt.writel(SSP2 + 0x08, 0)
    qt.writel(SSP2 + 0x10, 0)


def test_sdc(qt):
    print('gm-sdc010')
    check('the FIFO in 0x9C, 16 words (Feature, as on the TV-IP862IC)',
          qt.readl(SDC + 0x9C), 0x110)
    check('0x44 is the response time, not the FIFO', qt.readl(SDC + 0x44), 0x42)
    qt.writel(SDC, 0x400)
    check('reset done', qt.readl(SDC), 0)
    check('idle, no card', qt.readl(SDC + 0x28), 1 << 17)
    qt.writel(SDC, 0x248)
    check('command times out', qt.readl(SDC + 0x28) & 4, 4)
    qt.writel(SDC + 0x2C, 4)
    check('cleared', qt.readl(SDC + 0x28) & 4, 0)


def test_sdc_detect(qemu, tmp):
    print('gm-sdc010: the card-detect pin, either sense')
    card = os.path.join(tmp, 'sd.img')
    with open(card, 'wb') as f:
        f.truncate(16 << 20)
    for name, extra, want in (
            ('a card sets bit 11 (is_micro=1, r-nz9qyrtg)', (), 1 << 11),
            ('a card clears it with cd-high=off (TV-IP862IC)',
             ('-global', 'gm-sdc010.cd-high=off'), 0),
            ('and an empty slot sets it there', ('-global', 'gm-sdc010.cd-high=off',
                                                  'NOCARD'), 1 << 11)):
        args = ['-net', 'none'] + [a for a in extra if a != 'NOCARD']
        if 'NOCARD' not in extra:
            args += ['-drive', 'if=sd,format=raw,file=' + card]
        qt = QTest(qemu, 'gm8126', tuple(args))
        try:
            check(name, qt.readl(SDC + 0x28) & (1 << 11), want)
        finally:
            qt.close()


def test_dmac_id(qt):
    print('gm-dmac (FTDMAC020 1.21)')
    qt.writel(PMU + 0x38, qt.readl(PMU + 0x38) & ~(1 << 11))
    check('REVISION and FEATURE where the silicon has them',
          tuple(qt.readl(DMAC + o) for o in (0x2C, 0x30, 0x34)),
          (0, 0x00011500, 0x00008303))


def test_gates(qt):
    print('clock gates')
    qt.writel(SDC + 4, 0x1234)
    qt.writel(0x99000038, 1 << 12)
    check('a gated SDC reads 0', qt.readl(SDC + 4), 0)
    qt.writel(SDC + 4, 0x5678)
    qt.writel(0x99000038, 0)
    check('and kept its register', qt.readl(SDC + 4), 0x1234)


I2C = 0x99600000


def sccb_write(qt, reg, val, addr=0x21):
    for byte, cr in ((addr << 1, 0x92), (reg, 0x82), (val, 0xA2)):
        qt.writel(I2C + 0x0C, byte)
        qt.writel(I2C, cr)
        qt.step(50000)


def sccb_read(qt, reg, addr=0x21):
    for byte, cr in ((addr << 1, 0x92), (reg, 0xA2), (addr << 1 | 1, 0x92)):
        qt.writel(I2C + 0x0C, byte)
        qt.writel(I2C, cr)
        qt.step(50000)
    qt.writel(I2C, 0xE2)
    qt.step(50000)
    return qt.readl(I2C + 0x0C) & 0xFF


def test_ov9710(qemu, path):
    print('galaxycore: an OV9710 is no OV7725')
    qt = QTest(qemu, 'gm8126,sensor=ov9710,flash-file=' + path,
               ('-net', 'none'))
    try:
        check('its ID', (sccb_read(qt, 0x0A, 0x30), sccb_read(qt, 0x0B, 0x30)),
              (0x97, 0x11))
        check('none of the OV7725\'s reset values (COM4, CLKRC)',
              (sccb_read(qt, 0x0D, 0x30), sccb_read(qt, 0x11, 0x30)), (0, 0))
    finally:
        qt.close()


def test_capture(qt):
    print('gm-cap020')
    lst, dst = BUF, BUF + 0x10000
    qt.write(lst, struct.pack('<9I', 0, dst >> 2 | 2 << 30,
                              dst >> 2 | 2 << 30, dst >> 2 | 2 << 30,
                              0x000F0018, W | H << 16,
                              0x000F0218, W * 2 // 4,
                              lst >> 2 | 3 << 30))
    qt.write(dst, bytes(W * H * 2))
    qt.writel(CAP + 0x3E4, 0xFFFFFFEF)
    qt.writel(CAP + 0x284, 0)
    qt.writel(CAP + 0x280, lst >> 2)
    qt.writel(CAP + 0x40, 0)
    qt.writel(CAP, 0x90328000)
    qt.step(40000000)
    check('PMU 0x28 at reset: input 0 on an internal clock',
          qt.readl(PMU + 0x28) & 0x300000, 0x200000)
    check('no frame from it', qt.readl(lst), 0)
    sccb_write(qt, 0x11, 0x85)                 # x6 / 6: 30 frames/s
    sccb_write(qt, 0x0D, 0x81)
    qt.step(40000000)
    qt.writel(PMU + 0x28, qt.readl(PMU + 0x28) & ~0x300000)
    qt.step(40000000)
    check('on the sensor\'s clock, not BT.656: still none', qt.readl(lst), 0)
    sccb_write(qt, 0x12, 0x20)
    qt.step(40000000)
    check('status: frame done', qt.readl(lst), 0x92000000)
    check('frame-start interrupt', qt.readl(INTC + 0x60) & 1, 1)
    pic = qt.read(dst, W * H * 2)
    check('a picture', len(set(pic)) > 8, True)
    qt.writel(CAP + 0x3E0, 0x10)
    check('acknowledged', qt.readl(INTC + 0x60) & 1, 0)
    qt.write(dst, bytes(W * H * 2))
    qt.step(40000000)
    check('a list not collected is left', qt.read(dst, 64), bytes(64))
    qt.writel(CAP, 0)
    qt.writel(PMU + 0x28, qt.readl(PMU + 0x28) | 0x200000)
    return pic


def test_capture_stall(qemu, path):
    print('gm-cap020: no pixel clock')
    qt = QTest(qemu, 'gm8126,sensor=ov7725,flash-file=' + path,
               ('-net', 'none', '-action', 'panic=pause'), qmp=True)
    try:
        check('its registers on an internal clock', qt.readl(CAP + 0x3E4),
              0xFFFFFFFF)
        sccb_write(qt, 0x11, 0x87)
        sccb_write(qt, 0x0D, 0xC1)
        qt.writel(PMU + 0x28, qt.readl(PMU + 0x28) & ~0x300000)
        qt.readl(CAP + 0x3E4)
        check('the sensor\'s PLL at x8: an access stalls the guest',
              qt.qmp_cmd('query-status')['status'], 'guest-panicked')
    finally:
        qt.close()


def test_scaler(qt):
    print('gm-scal010')
    src, dst = BUF, BUF + 0x10000
    row = b''.join(bytes([0x60, 2 * x, 0xA0, 2 * x + 1]) for x in range(32))
    qt.write(src, row * 32)
    for off, v in ((0x68, 64 | 32 << 16), (0x28, 32 | 16 << 16),
                   (0x204, 0), (0x20C, src >> 2), (0x210, 32),
                   (0x250, dst >> 2), (0x21C, 16), (0x3E4, 0xFEFFFFFF)):
        qt.writel(SCAL + off, v)
    qt.writel(SCAL, 1 << 31 | 1 << 24)
    check('busy', qt.readl(SCAL + 0x3E0), 0)
    qt.step(10000000)
    check('done', qt.readl(SCAL + 0x3E0) & 1 << 24, 1 << 24)
    out = qt.read(dst, 64)
    check('every other pixel', list(out[1::2]), list(range(0, 64, 2)))
    qt.writel(SCAL + 0x3E0, 0xFFFFFFFF)


ISP = 0x92300000
FRAME = 34000000            # a period at the default 30 fps, and a bit


def isp_lines(qt):
    src = qt.readl(INTC)
    return (src >> 27 & 1, src >> 28 & 1, src >> 30 & 1)


def test_isp(qt):
    print('gm-isp210')
    # 0x3EC: 1 masks, from the data sheet's reset value; 0x3E8 takes the
    # unmasked events, 0x3E4 latches the frame and CMI ones regardless
    check('VSYNC, start and end masked from reset', qt.readl(ISP + 0x3EC),
          0x000F0000)
    qt.writel(ISP, 1 << 31)
    qt.step(2 * FRAME)
    st = qt.readl(ISP + 0x3E8)
    check('0x3E8: done, not the masked three', st & 0x80070000, 0x80000000)
    check('0x3E4: all four', qt.readl(ISP + 0x3E4) & 0x80070000, 0x80070000)
    check('fm up; misc masked, sta quiet (no statistics on)', isp_lines(qt),
          (0, 0, 1))
    qt.writel(ISP + 0x3E8, st)
    check('written back, all down', isp_lines(qt), (0, 0, 0))
    qt.writel(ISP + 0x3E4, 0xFFFFFFFF)
    check('0x3E4: write 1 to clear', qt.readl(ISP + 0x3E4) & 0x80070000, 0)
    qt.writel(ISP + 0x3EC, 0xFFF8FFFF)
    qt.step(FRAME)
    check('VSYNC, start and end unmasked', qt.readl(ISP + 0x3E8) & 0x80070000,
          0x00070000)
    check('on misc', isp_lines(qt), (1, 0, 0))
    qt.writel(ISP + 0x3E8, 0xFFFFFFFF)
    # AE on, one row of windows: its statistics, on sta
    qt.writel(ISP + 0x114, 16 | 16 << 16)
    qt.writel(ISP + 0x118, 1 | 1 << 16)
    qt.writel(ISP, 1 << 31 | 1 << 16)
    qt.writel(ISP + 0x3EC, 0xFFFFFFFE)
    qt.step(FRAME)
    check('AE statistics unmasked', qt.readl(ISP + 0x3E8) & 0x111, 1)
    check('on sta', isp_lines(qt)[1], 1)
    qt.writel(ISP + 0x3E8, 0xFFFFFFFF)
    qt.writel(ISP + 0x3E0, 0xFFFFFFFF)
    qt.writel(ISP, 1 << 31)

    qt.writel(ISP + 0x3EC, 0x000F0000)
    lst = BUF
    qt.write(lst, struct.pack('<5I', 0x000F0030, 0x00F00140,
                              0x00070000, 0x00ABCDEF, 0xC0000000))
    qt.writel(ISP + 0x280, lst >> 2)
    qt.writel(ISP + 0x04, 0x1)
    check('a list for the blanking waits', qt.readl(ISP + 0x30), 0)
    qt.step(FRAME)
    check('then the target size', qt.readl(ISP + 0x30), 0x00F00140)
    check('three bytes of the enables', qt.readl(ISP), 0x80ABCDEF)
    check('CMI 0 done', qt.readl(ISP + 0x3E8) >> 24 & 1, 1)
    qt.writel(ISP + 0x3E8, 0xFFFFFFFF)
    qt.writel(ISP, 0)
    qt.write(lst, struct.pack('<3I', 0x000F0030, 0x01E00280, 0xC0000000))
    qt.writel(ISP + 0x284, lst >> 2)
    qt.writel(ISP + 0x04, 0x10000)
    check('stopped: CMI 2 at once', qt.readl(ISP + 0x30), 0x01E00280)
    check('CMI 2 done', qt.readl(ISP + 0x3E8) >> 26 & 1, 1)
    qt.writel(ISP + 0x3E8, 0xFFFFFFFF)
    qt.step(2 * FRAME)
    check('no frames once stopped', qt.readl(ISP + 0x3E8), 0)

    # statistics: with no sensor attached, a neutral grey of Y 70
    ae, awb, hist = BUF, BUF + 0x1000, BUF + 0x2000
    qt.write(BUF, bytes(0x3000))
    for off, v in ((0x100, 1 << 8 | 1 << 10 | 2 << 24),
                   (0x110, 0), (0x114, 64 | 36 << 16), (0x118, 2 | 2 << 16),
                   (0x140, 0), (0x144, 32 | 16 << 16), (0x148, 2 | 1 << 16),
                   (0x1F0, 0), (0x1F4, 1280 | 720 << 16),
                   (0x290, ae >> 2), (0x294, (ae + 0x800) >> 2),
                   (0x298, awb >> 2), (0x29C, awb >> 2), (0x2AC, hist >> 2),
                   (0x3EC, ~(1 | 1 << 4 | 1 << 12) & 0xFFFFFFFF)):
        qt.writel(ISP + off, v)
    qt.writel(ISP + 0x08, 0x1F000000)
    qt.writel(ISP, 1 << 31 | 7 << 16)   # AE/AWB, AF and histogram on
    qt.step(2 * FRAME)          # the first frame ends 1.9 periods in
    check('AE ping-pong: the first buffer first',
          (qt.readl(ae) > 0, qt.readl(ae + 0x800)), (True, 0))
    qt.step(FRAME)
    check('then the second', qt.readl(ae + 0x800) > qt.readl(ae), True)
    st = qt.readl(ISP + 0x3E8)
    check('AE, AWB and histogram ready', st & 0x1111, 0x1011)
    check('the histogram on 0x3E0 bit 27', qt.readl(ISP + 0x3E0) >> 27 & 1, 1)
    check('on sta', isp_lines(qt)[1], 1)
    rec = qt.read(ae + 4, 48)
    check('AE: a sequence', qt.readl(ae) > 0, True)
    check('AE mode 1: Y x area', tuple(int.from_bytes(rec[i:i + 3], 'little')
                                       for i in range(0, 48, 12)),
          (70 * 64 * 36,) * 4)
    rec = qt.read(awb + 4, 24)
    check('AWB: 20-bit sums over w x h / 2',
          tuple(int.from_bytes(rec[i:i + 3], 'little') & 0xFFFFF
                for i in (0, 4, 8)), (70 * 256,) * 3)
    check('AWB: and that count', (rec[10] >> 4) | rec[11] << 4, 256)
    # the colour gains (0x098 R and B, 0x09C G): in the AE's Y, as on the
    # TV-IP862IC, not in the AWB's sums
    qt.writel(ISP + 0x98, 1536 << 16 | 1536)
    qt.writel(ISP + 0x9C, 1536)
    qt.step(FRAME)              # the frame under way has its gains
    qt.writel(ISP + 0x3E0, 0xFFFFFFFF)
    qt.step(2 * FRAME)
    check('AE: through the colour gains, both buffers',
          tuple(int.from_bytes(qt.read(a + 4, 3), 'little')
                for a in (ae, ae + 0x800)), (105 * 64 * 36,) * 2)
    check('AWB: before them', int.from_bytes(qt.read(awb + 4, 3), 'little') &
          0xFFFFF, 70 * 256)
    qt.writel(ISP + 0x98, 4095 << 16 | 4095)
    qt.writel(ISP + 0x9C, 4095)
    qt.step(FRAME)
    qt.writel(ISP + 0x3E0, 0xFFFFFFFF)
    qt.step(2 * FRAME)
    check('AE: clipped at full scale',
          int.from_bytes(qt.read(ae + 4, 3), 'little'), 255 * 64 * 36)
    qt.writel(ISP + 0x98, 1024 << 16 | 1024)
    qt.writel(ISP + 0x9C, 1024)
    qt.step(FRAME)
    qt.writel(ISP + 0x3E0, 0xFFFFFFFF)
    qt.step(2 * FRAME)
    bins = struct.unpack('<64I', qt.read(hist + 4, 256))
    check('every pixel in Y bin 70 / 4', (bins[17], sum(bins)),
          (1280 * 720, 1280 * 720))
    # 0x3E0: a bit per buffer and part, AE in halves (2 rows, per-quarter
    # style), AWB whole (1 row), set until written 1
    check('ready: both AE and both AWB buffers, and the histogram',
          qt.readl(ISP + 0x3E0) & 0x0800FFFF, 0x0800FFFF)
    # overwrite off: AE's buffer 0 is not written again while its bits stay
    seq = qt.readl(ae)
    qt.step(FRAME)
    check('AE buffer 0 still unread: kept', qt.readl(ae), seq)
    qt.writel(ISP + 0x3E0, 0xF)
    qt.step(2 * FRAME)
    check('...written again once its bits are cleared', qt.readl(ae) > seq,
          True)
    # each statistic when its window ends: AE (lines 0-71) long before the
    # histogram (the whole frame), which comes with the frame's end
    qt.writel(ISP, 0)
    qt.writel(ISP + 0x3E8, 0xFFFFFFFF)
    qt.writel(ISP + 0x3E0, 0xFFFFFFFF)
    qt.writel(ISP, 1 << 31 | 7 << 16)
    qt.step(FRAME * 33 // 34 + 5000000)  # a period in, and 5 ms
    st = qt.readl(ISP + 0x3E8)
    check('5 ms into the frame: AE, not the histogram', st & 0x1001, 1)
    qt.step(28000000)
    check('at its end the histogram', qt.readl(ISP + 0x3E8) & 0x1001,
          0x1001)
    qt.writel(ISP + 0x3E8, 0xFFFFFFFF)
    qt.writel(ISP + 0x3E0, 0xF0000000)
    qt.writel(ISP, 0)

    # a CMI list that sets the enable starts the frames, as a write would
    qt.write(BUF, struct.pack('<3I', 0x000F0000, 1 << 31, 0xC0000000))
    qt.writel(ISP + 0x280, BUF >> 2)
    qt.writel(ISP + 0x3E4, 0xFFFFFFFF)
    qt.writel(ISP + 0x04, 0x1)
    qt.step(2 * FRAME)
    check('frames from a CMI enable', qt.readl(ISP + 0x3E4) >> 17 & 1, 1)
    qt.writel(ISP, 0)
    qt.writel(ISP + 0x3E8, 0xFFFFFFFF)

    check('0x008: revision 0x10', qt.readl(ISP + 0x08) & 0xFF, 0x10)
    qt.writel(ISP + 0x08, 1 << 28)
    check('0x008 bit 28 clears itself', qt.readl(ISP + 0x08) >> 28 & 1, 0)
    # the frame counter: a frame a period, until bit 31 clears it
    qt.writel(ISP + 0x3D8, 1 << 31)
    qt.writel(ISP, 1 << 31)
    qt.step(10 * FRAME)
    check('0x3D8 counts the frames', qt.readl(ISP + 0x3D8) & 0xFFFF, 10)
    qt.writel(ISP + 0x3D8, 1 << 31)
    check('...until bit 31 clears it', qt.readl(ISP + 0x3D8) & 0xFFFF, 0)
    qt.step(FRAME)
    qt.writel(ISP, 0)
    check('...or the ISP stops', qt.readl(ISP + 0x3D8) & 0xFFFF, 0)
    qt.writel(ISP + 0x3E8, 0xFFFFFFFF)
    # 0x4900 keeps five bits of each byte, packed, and repeats every 0x40
    qt.writel(ISP + 0x4900, 0x10101010)
    check('0x4900: 5 bits a byte, packed', qt.readl(ISP + 0x4900), 0x00084210)
    check('...and at 0x4940', qt.readl(ISP + 0x4940), 0x00084210)
    # a CMI list goes through the same mirrors, and a command's byte enables
    # leave the other lanes of a packed entry as they were
    qt.write(BUF, struct.pack('<5I', 0x000F4944, 0x01020304,
                              0x00014904, 0x0000001F, 0xC0000000))
    qt.writel(ISP + 0x280, BUF >> 2)
    qt.writel(ISP + 0x04, 0x1)
    check('CMI into 0x4944, one byte of it again',
          (qt.readl(ISP + 0x4904), qt.readl(ISP + 0x4944)), (0x887F, 0x887F))
    check('...0x4900 as it was', qt.readl(ISP + 0x4900), 0x00084210)
    qt.writel(ISP + 0x3E8, 0xFFFFFFFF)


def test_isp_delays(qemu, path):
    """Settings written once a frame's AE is in: the colour gains show in
    the next frame, the OV9710's gain in the one after, its exposure in the
    third, as measured on a TV-IP862IC (OpenIPC/linux#976)"""
    print('gm-isp210: when the OV9710\'s settings show')
    qt = QTest(qemu, 'gm8126,sensor=ov9710,flash-file=' + path,
               ('-net', 'none'))

    def lines(n):
        sccb_write(qt, 0x10, n & 0xFF, 0x30)
        sccb_write(qt, 0x16, n >> 8, 0x30)

    def gain(twice):
        sccb_write(qt, 0x00, 0x10 if twice else 0, 0x30)

    def rgb(g):
        qt.writel(ISP + 0x98, g << 16 | g)
        qt.writel(ISP + 0x9C, g)

    def frame():
        """The next frame's AE: its one window's sum of Y"""
        for _ in range(100):
            if qt.readl(ISP + 0x3E8) & 1:
                break
            qt.step(1000000)
        qt.writel(ISP + 0x3E8, 1)
        return int.from_bytes(qt.read(BUF + 4, 3), 'little')

    def after(*writes):
        """Four frames' AE, a write after each, against the one before"""
        base = frame()
        out = []
        for i in range(4):
            if i < len(writes):
                writes[i]()
            out.append(round(frame() / base, 1))
        return tuple(out)

    try:
        lines(20)
        gain(False)
        # one window of the middle; one interrupt, one buffer, overwritten
        for off, v in ((0x20, 800 << 16 | 1280), (0x28, 720 << 16 | 1280),
                       (0x100, 1 << 8 | 1 << 10 | 1 << 5 | 1 << 4),
                       (0x110, 400 | 200 << 16), (0x114, 400 | 400 << 16),
                       (0x118, 1 | 1 << 16), (0x290, BUF >> 2),
                       (0x294, BUF >> 2), (0x3EC, 0xFFFFFFFE)):
            qt.writel(ISP + off, v)
        qt.writel(ISP, 1 << 31 | 1 << 16)
        for _ in range(4):
            frame()
        check('the picture is neither black nor clipped',
              5 < frame() / 160000 < 60, True)
        check('colour gains x2: the next frame', after(lambda: rgb(2048)),
              (2.0, 2.0, 2.0, 2.0))
        check('back to 1x', after(lambda: rgb(1024)), (0.5,) * 4)
        check('sensor gain x2: the second', after(lambda: gain(True)),
              (1.0, 2.0, 2.0, 2.0))
        check('back to 1x', after(lambda: gain(False)), (1.0, 0.5, 0.5, 0.5))
        check('exposure x2: the third', after(lambda: lines(40)),
              (1.0, 1.0, 2.0, 2.0))
        # what gm-isp210.c does to trade one for the other without a flash
        check('exposure / 2, a frame later gain x2: no flash',
              after(lambda: lines(20), lambda: gain(True)), (1.0,) * 4)
        check('and back', after(lambda: lines(40), lambda: gain(False)),
              (1.0,) * 4)
    finally:
        qt.close()


def hmp(path, line):
    """One human-monitor command over a unix socket; its output"""
    m = socket.socket(socket.AF_UNIX)
    m.settimeout(30)
    m.connect(path)

    def prompt():
        buf = b''
        while not buf.endswith(b'(qemu) '):
            got = m.recv(65536)
            if not got:     # QEMU went away: fail, do not spin
                raise RuntimeError('monitor closed: QEMU exited')
            buf += got
        return buf

    prompt()
    m.sendall(line.encode() + b'\n')
    out = prompt()
    m.close()
    return out.decode(errors='replace')


def test_isp_migration(qemu, tmp):
    """A frame saved between its AE (early) and its histogram (the last
    line), and loaded: the histogram comes from the frame's own sample"""
    print('gm-isp210 migration mid-frame')
    hist = BUF + 0x2000
    state = os.path.join(tmp, 'isp-state')
    mons = [os.path.join(tmp, 'mon%d' % i) for i in (0, 1)]
    setup = ((0x100, 1 << 8 | 1 << 10 | 1 << 4), (0x110, 0),
             (0x114, 64 | 36 << 16), (0x118, 2 | 2 << 16),
             (0x1F0, 0), (0x1F4, 1280 | 720 << 16), (0x2AC, hist >> 2),
             (0x3EC, ~(1 | 1 << 12) & 0xFFFFFFFF))
    qt = QTest(qemu, 'gm8126', ('-monitor',
                                'unix:%s,server,nowait' % mons[0]))
    try:
        qt.write(hist, bytes(0x200))
        for off, v in setup:
            qt.writel(ISP + off, v)
        qt.writel(ISP, 1 << 31 | 1 << 16 | 1 << 18)
        saved_at = int(qt.cmd('clock_set %d' %
                              (FRAME * 33 // 34 + 10000000)).split()[1])
        # AE done, the frame not
        check('saved after AE, before the histogram',
              qt.readl(ISP + 0x3E8) & 0x1001, 1)
        hmp(mons[0], 'stop')
        # file:, not exec:cat -- a child holding the qtest socket would
        # keep a crashed QEMU's step from ever returning
        hmp(mons[0], 'migrate "file:%s"' % state)
    finally:
        qt.close()
    qt = QTest(qemu, 'gm8126', ('-monitor',
                                'unix:%s,server,nowait' % mons[1],
                                '-incoming', 'file:%s' % state))
    try:
        for _ in range(200):        # 'paused (inmigrate)' until loaded
            st = hmp(mons[1], 'info status')
            if 'paused' in st and 'inmigrate' not in st:
                break
            time.sleep(0.05)
        hmp(mons[1], 'cont')
        # qtest's clock starts again at 0; the timers carry the saved time
        qt.cmd('clock_set %d' % saved_at)
        qt.step(25000000)
        bins = struct.unpack('<64I', qt.read(hist + 4, 256))
        check('loaded: the histogram at the frame end, of that frame',
              (qt.readl(ISP + 0x3E8) & 0x1000, bins[17], sum(bins)),
              (0x1000, 1280 * 720, 1280 * 720))
    finally:
        qt.close()


def picture(t):
    """packed UYVY with detail and a block that moves"""
    out = bytearray()
    for y in range(H):
        for x in range(0, W, 2):
            def lum(px):
                if 8 + t * 4 <= px < 24 + t * 4 and 16 <= y < 32:
                    return 220
                return 40 + px * 2 + (y & 8)
            out += bytes([110 + y // 4, lum(x), 150 - x // 4, lum(x + 1)])
    return bytes(out)


def luma(pic):
    return pic[1::2]


def decode(ffmpeg, data, fmt):
    r = subprocess.run([ffmpeg, '-v', 'error', '-xerror', '-f', fmt, '-i',
                        '-', '-f', 'rawvideo', '-pix_fmt', 'yuv420p', '-'],
                       input=data, capture_output=True, timeout=60)
    return r.stdout, r.stderr.decode()


def compare(ffmpeg, data, fmt, pics, tol):
    if not ffmpeg:
        print('  SKIP: no ffmpeg')
        return
    raw, err = decode(ffmpeg, data, fmt)
    fs = W * H * 3 // 2
    check('decodes', err, '')
    check('frames', len(raw) // fs, len(pics))
    for i, p in enumerate(pics):
        d = raw[i * fs:i * fs + W * H]
        e = sum(abs(a - b) for a, b in zip(d, luma(p))) / (W * H)
        check('frame %d: mean luma error %.2f' % (i, e), e < tol, True)


def test_mpeg4(qt, ffmpeg):
    print('gm-mcp100 MPEG-4')
    src, bs = BUF, BUF + 0x40000
    rec = [BUF + 0x80000, BUF + 0xC0000]
    stream, pics = b'', [picture(t) for t in range(3)]
    qt.writel(MCP + 0x7C, 3 << 18)
    for t, pic in enumerate(pics):
        qt.write(src, pic)
        node = {0x2D8: W, 0x2DC: H, 0x2F0: W, 0x2F4: H, 0x300: W // 16,
                0x304: H // 16, 0x308: 1, 0x30C: 30, 0x310: 0,
                0x384: 0xFFFFFFFF, 0x38C: bs, 0x390: 3, 0x24: 0,
                0x3A4: 2, 0x3B0: 0, 0x3B4: t, 0x3C4: src}
        for base, r in ((0x3A4, rec[t & 1]), (0x3FC, rec[~t & 1])):
            node[base + 0x38] = r
            node[base + 0x3C] = r + W * H
            node[base + 0x40] = r + W * H * 5 // 4
        for off, v in node.items():
            qt.writel(NODE + off, v)
        qt.writel(MCP + 0x78, bs | 1)
        qt.writel(NODE, 5 if t else 4)
        if t == 1:
            qt.writel(NODE, 0)      # another encoder's set-up meanwhile
        qt.step(20000000)
        check('VOP %d done' % t, qt.readl(NODE) & 0xFF, 0x50 if t else 0x40)
        check('interrupt', qt.readl(MCP + 0x98), 0x80000000)
        n = qt.readl(MCP + 0x78) + (qt.readl(MCP + 0x50) & 0x3C) + \
            ((qt.readl(MCP + 0x44) & 0x1F) + 7 >> 3) - bs
        for _ in range(8):              # the host's flush
            qt.writel(MCP + 0x50, 16)
        qt.writel(MCP + 0x98, 0x80000000)
        stream += qt.read(bs, n)
    check('starts with the layer headers', stream[:8],
          bytes.fromhex('0000010000000120'))
    compare(ffmpeg, stream, 'm4v', pics, 3)


def h264_put(qt, v, ctl):
    qt.writel(H264 + 0x1C, v)
    qt.writel(H264 + 0x24, ctl)


def test_h264(qt, ffmpeg):
    print('gm-h264e mcp200')
    src, bs, chain = BUF, BUF + 0x40000, BUF + 0x60000
    rec = [BUF + 0x80000, BUF + 0xC0000]
    U1, UE = 0x141, 0x1C0
    stream, pics = b'', [picture(t) for t in range(3)]
    check('idle', qt.readl(H264 + 0x40) & 1, 1)

    def nal(byte):
        h264_put(qt, 0, 0x48)
        h264_put(qt, 1, 0x58)
        h264_put(qt, byte, 0x48)

    for t, pic in enumerate(pics):
        qt.write(src, pic)
        qt.writel(chain + 0x118, rec[t & 1] | 3)
        qt.writel(chain + 0x88, rec[~t & 1] | 3)
        qt.writel(H264, (W // 16 - 1) | (H // 16 - 1) << 8 |
                  (W * H // 256 - 1) << 16)
        qt.writel(H264 + 0x10, 22 << 4)
        qt.writel(H264 + 0x98, chain)
        for off, v in ((0, 0), (4, 0), (8, W // 16), (0xC, H // 16),
                       (0x18, src >> 2), (0x1C, 0x65), (0x20, 1)):
            qt.writel(WRAP + off, v)
        check('wrapper idle', qt.readl(WRAP + 0x20), 0)
        qt.writel(H264 + 0xA8, bs | 1)
        if not t:
            nal(0x67)
            h264_put(qt, 66, 0x148)
            h264_put(qt, 0, 0x148)
            h264_put(qt, 30, 0x148)
            for v in (0, 0, 0, 4, 1):
                h264_put(qt, v, UE)
            h264_put(qt, 0, U1)
            h264_put(qt, W // 16 - 1, UE)
            h264_put(qt, H // 16 - 1, UE)
            for v in (1, 1, 0, 0):
                h264_put(qt, v, U1)
            qt.writel(H264 + 0x24, qt.readl(H264 + 0x24) | 0x200)
            nal(0x68)
            h264_put(qt, 0, UE)
            h264_put(qt, 0, UE)
            h264_put(qt, 0, U1)
            h264_put(qt, 0, U1)
            for v in (0, 0, 0):
                h264_put(qt, v, UE)
            h264_put(qt, 0, U1)
            h264_put(qt, 0, 0x142)
            for v in (0, 0, 0):
                h264_put(qt, v, UE)
            for v in (1, 0, 0):
                h264_put(qt, v, U1)
            qt.writel(H264 + 0x24, qt.readl(H264 + 0x24) | 0x200)
        nal(0x41 if t else 0x65)
        h264_put(qt, 0, UE)
        h264_put(qt, 5 if t else 7, UE)
        h264_put(qt, 0, UE)
        h264_put(qt, t, 0x144)
        if not t:
            h264_put(qt, 0, UE)
        h264_put(qt, 2 * t, 0x148)
        if t:
            h264_put(qt, 0, U1)
            h264_put(qt, 0, U1)
            h264_put(qt, 0, U1)
        else:
            h264_put(qt, 0, U1)
            h264_put(qt, 0, U1)
        h264_put(qt, 2 * (26 - 22), UE)     # slice_qp_delta, negative
        for v in (0, 0, 0):
            h264_put(qt, v, UE)
        qt.writel(H264 + 0x20, 3 if t else 1)
        qt.step(10000000)
        check('picture %d: idle, interrupt' % t,
              (qt.readl(H264 + 0x40) & 1, qt.readl(H264 + 0x48) & 1), (1, 1))
        qt.writel(H264 + 0x48, 0)
        check('cleared', qt.readl(H264 + 0x48) & 1, 0)
        stream += qt.read(bs, qt.readl(H264 + 0x44))
        qt.writel(H264 + 0x24, qt.readl(H264 + 0x24) | 0x800)
        check('count cleared', qt.readl(H264 + 0x44), 0)
    # I_16x16 DC macroblocks: coarser than MPEG-4's
    compare(ffmpeg, stream, 'h264', pics, 12)


def test_mac(qemu):
    print('gm-ftmac110')
    a, b = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
    tmp = tempfile.mkdtemp()
    pa, pb = os.path.join(tmp, 'a'), os.path.join(tmp, 'b')
    a.close()
    b.close()
    peer = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    peer.bind(pb)
    peer.settimeout(5)
    qt = QTest(qemu, 'gm8126', (
        '-netdev', 'dgram,id=n,local.type=unix,local.path=%s,'
        'remote.type=unix,remote.path=%s' % (pa, pb), '-net', 'none',
        '-global', 'gm-ftmac110.netdev=n'))
    try:
        mac = bytes.fromhex('0200000000aa')
        qt.writel(MAC + 8, mac[0] << 8 | mac[1])
        qt.writel(MAC + 12, int.from_bytes(mac[2:], 'big'))
        qt.writel(MAC + 0x90, 1 << 26 | 1 << 21)
        check('PHY link', qt.readl(MAC + 0x90) & 0x24, 0x24)
        tx, rx, tb, rb = BUF, BUF + 0x100, BUF + 0x1000, BUF + 0x2000
        frame = b'\xff' * 6 + mac + b'\x08\x06' + bytes(range(50))
        qt.write(tb, frame)
        qt.write(tx, struct.pack('<4I', 1 << 31, 1 << 31 | 3 << 27 |
                                 len(frame), tb, 0))
        qt.write(rx, struct.pack('<4I', 1 << 31, 1 << 31 | 0x600, rb, 0))
        qt.writel(MAC + 0x20, tx)
        qt.writel(MAC + 0x24, rx)
        qt.writel(MAC + 4, 0x3FF)
        qt.writel(MAC + 0x88, 0x7E323)
        qt.writel(MAC + 0x18, 1)
        check('sent', peer.recv(2048), frame)
        check('the descriptor is back', qt.readl(tx) >> 31, 0)
        peer.sendto(mac + frame[6:], pa)
        for _ in range(100):
            if not qt.readl(rx) >> 31:
                break
        d = qt.readl(rx)
        check('received', (d >> 28 & 3, d & 0x7FF), (3, len(frame) + 4))
        check('two bytes in', qt.read(rb + 2, len(frame)), mac + frame[6:])
        check('interrupt status', qt.readl(MAC) & 1, 1)
    finally:
        qt.close()
        peer.close()
        shutil.rmtree(tmp, ignore_errors=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--qemu', default='qemu-src/build/qemu-system-arm')
    ap.add_argument('--ffmpeg', default=shutil.which('ffmpeg'))
    args = ap.parse_args()
    tmp = tempfile.mkdtemp()
    try:
        path = os.path.join(tmp, 'nor.bin')
        code = make_image(path)
        machine = 'gm8126,sensor=ov7725,flash-file=' + path
        qt = QTest(args.qemu, machine, ('-net', 'none'))
        try:
            test_boot_rom(qt, code)
            test_sys(qt)
            test_spi(qt)
            test_audio(qt)
            test_sdc(qt)
            test_dmac_id(qt)
            test_gates(qt)
            test_capture(qt)
            test_scaler(qt)
            test_isp(qt)
            test_mpeg4(qt, args.ffmpeg)
            test_h264(qt, args.ffmpeg)
        finally:
            qt.close()
        test_capture_stall(args.qemu, path)
        test_sdc_detect(args.qemu, tmp)
        test_ov9710(args.qemu, path)
        test_isp_delays(args.qemu, path)
        test_mac(args.qemu)
        test_isp_migration(args.qemu, tmp)
        print('migration')
        state = os.path.join(tmp, 'state')
        base = [args.qemu, '-M', machine, '-display', 'none', '-nodefaults',
                '-S', '-monitor', 'stdio']
        subprocess.run(base, input='migrate "exec:cat > %s"\nquit\n' % state,
                       capture_output=True, text=True, timeout=60)
        check('state saved', os.path.getsize(state) > 0, True)
        r = subprocess.run(base + ['-incoming', 'exec:cat %s' % state],
                           input='info status\nquit\n', capture_output=True,
                           text=True, timeout=60)
        check('and loaded back', 'paused' in r.stdout and
              'error' not in (r.stdout + r.stderr).lower(), True)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print('%d failure(s)' % gm.failures)
    sys.exit(1 if gm.failures else 0)


if __name__ == '__main__':
    main()
