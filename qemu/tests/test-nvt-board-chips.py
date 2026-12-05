#!/usr/bin/env python3
"""Xiongmai's Novatek board chips under qtest, no guest needed.

The bus traffic is what the open drivers (OpenIPC/opennovatek
drivers/na51103, drivers/na51068) put on the wires:

  - nt98332 (NA51103): GPIO-bit-banged I2C on nvt-gpio pins with pull-ups
    (a line released by making the pin an input reads high, its "out"
    line high): the AT24C08 on P_GPIO20/21 (d2 d4 signature, one 1 KiB
    sequential read across the blocks, the synthetic licence block's
    CRC-32, block-select writes, page wrap, eeprom-file); on P_GPIO8/9 the
    ES8310 (register write / read back, the drivers' 0x00 probe), the
    IP808AR (page bit, revision 0x808A, manual-mode port power, state,
    current / voltage / temperature) and the TME7628R (revision 0xD0,
    modes, detection / class, power good, measurements), the LT8619C (chip
    ID on bank 0x60, HDCP key load, no clock without a source; a 1080p60
    source's clock, AVI and timing) and the NVP6201 (storage); the
    external RTC on nvt-i2c bus 2 (BM8563: set a time, read it back; the
    RSM4337, a DS1337: power-on control / status, the clock from -rtc
    base past midnight, the day register, the pointer wrap, 12-hour mode,
    EOSC / OSF, the alarms); the chips' reset pins (PSE J_GPIO3, LT8619C
    P_GPIO2, NVP6201 E_GPIO12, the AHD receiver P_GPIO26: no answer while
    low, registers cleared); the DS18B20 on 1-Wire E_GPIO13, timed on the
    virtual clock (presence, Skip ROM, Read ROM with its CRC, Convert T,
    the scratchpad with CRC and +85 degC before / the set temperature
    after), and with the master's thread descheduled (sched=on, its CPU
    time and run-queue wait from sched-file): a reset slept through, a
    stall before the presence sample, a 1 stalled 2 ms in its low, a 0
    whose udelay() was cut short, every read slot stalled before its
    sample; slots stretched past 480 us mid-transaction, which the
    model leaves open until the master samples or starts the next slot;
  - the board= / chip defaults: which chips answer on each board (no
    EEPROM on any: the boards keep their HWID in the SPI NOR; eeprom=on /
    eeprom-buses bit 2 add one for experiments);
  - nt98323 / nt98321 (NA51068): the AT24C08 on FTIIC010 2 (asked for), the BM8563 on
    FTIIC010 1 / 0, the ES8310 on FTGPIO010 GPIO 20/21 (nbd80n32ra-kl
    only), the NVP6158Cs at 0x30.. on FTIIC010 0 / 1 (AHB boards only).

  python3 qemu/tests/test-nvt-board-chips.py
"""

import argparse
import hashlib
import importlib.util
import os
import sys
import tempfile
import time
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location(
    'nvt', os.path.join(HERE, 'test-novatek.py'))
nvt = importlib.util.module_from_spec(spec)
spec.loader.exec_module(nvt)
QTest = nvt.QTest


def check(what, got, want):
    """test-novatek.py's check(); None (no answer) shown as such"""
    if got is None or want is None or isinstance(got, (dict, list)):
        nvt.check(what, repr(got), repr(want))
    else:
        nvt.check(what, got, want)

# ---- NA51103 nvt-gpio (layout 1): DATA / DIR / SET / CLR, 12 words each --

N3_GPIO = 0x2F0040000
N3_I2C = [0x2F01C0000, 0x2F01D0000, 0x2F01E0000, 0x2F01F0000]


def J(n):
    return 0x20 + n


def P(n):
    return 0x40 + n


def E(n):
    return 0x60 + n


class N3Pins:
    def __init__(self, qt):
        self.qt = qt

    def _w(self, arr, pin, val):
        self.qt.writel(N3_GPIO + arr + 4 * (pin // 32), val << (pin % 32))

    def low(self, pin):
        self._w(0x90, pin, 1)                       # CLR
        dirw = N3_GPIO + 0x30 + 4 * (pin // 32)
        self.qt.writel(dirw, self.qt.readl(dirw) | 1 << (pin % 32))

    def release(self, pin):
        dirw = N3_GPIO + 0x30 + 4 * (pin // 32)
        self.qt.writel(dirw, self.qt.readl(dirw) & ~(1 << (pin % 32)))

    def get(self, pin):
        return self.qt.readl(N3_GPIO + 4 * (pin // 32)) >> (pin % 32) & 1


class N68Pins:
    """FTGPIO010 bank 0: DATAOUT 0, DATAIN 4, PINDIR 8"""
    BASE = 0xFE400000

    def __init__(self, qt):
        self.qt = qt

    def low(self, pin):
        self.qt.writel(self.BASE + 0x14, 1 << pin)  # DATACLEAR
        d = self.qt.readl(self.BASE + 0x08)
        self.qt.writel(self.BASE + 0x08, d | 1 << pin)

    def release(self, pin):
        d = self.qt.readl(self.BASE + 0x08)
        self.qt.writel(self.BASE + 0x08, d & ~(1 << pin))

    def get(self, pin):
        return self.qt.readl(self.BASE + 0x04) >> pin & 1


class BitI2C:
    """Open-drain bit-banged master, as XmGpioI2c / es8310 drive it."""

    def __init__(self, pins, scl, sda):
        self.p, self.scl, self.sda = pins, scl, sda

    def _sda(self, v):
        (self.p.release if v else self.p.low)(self.sda)

    def _scl(self, v):
        (self.p.release if v else self.p.low)(self.scl)

    def start(self):
        self._sda(1)
        self._scl(1)
        self._sda(0)
        self._scl(0)

    def stop(self):
        self._sda(0)
        self._scl(1)
        self._sda(1)

    def wbyte(self, b):
        for i in range(8):
            self._sda(b >> (7 - i) & 1)
            self._scl(1)
            self._scl(0)
        self._sda(1)
        self._scl(1)
        ack = self.p.get(self.sda) == 0
        self._scl(0)
        return ack

    def rbyte(self, last):
        self._sda(1)
        b = 0
        for _ in range(8):
            self._scl(1)
            b = b << 1 | self.p.get(self.sda)
            self._scl(0)
        self._sda(1 if last else 0)
        self._scl(1)
        self._scl(0)
        self._sda(1)
        return b

    def write(self, addr, reg, data=b''):
        self.start()
        ok = self.wbyte(addr << 1)
        if ok:
            self.wbyte(reg)
            for b in data:
                self.wbyte(b)
        self.stop()
        return ok

    def read(self, addr, reg, n):
        self.start()
        if not self.wbyte(addr << 1):
            self.stop()
            return None
        self.wbyte(reg)
        self.start()
        self.wbyte(addr << 1 | 1)
        out = bytes(self.rbyte(i == n - 1) for i in range(n))
        self.stop()
        return out


# ---- nvt-i2c (NA51103's hardware I2C) ------------------------------------

def nvt_i2c_chunk(qt, base, n, data=None, start=False, stop=False,
                  nack=False):
    cfg = n << 16
    if start:
        cfg |= 1 << 8
    if stop:
        cfg |= 1 << (12 + n - 1)
    if nack:
        cfg |= 1 << (4 + n - 1)
    qt.writel(base + 0x04, 0xFFFFFFFF)
    qt.writel(base + 0x08, cfg)
    if data is not None:
        qt.writel(base + 0x10, data)
    qt.writel(base + 0x00, qt.readl(base + 0x00) | (1 << 3))
    return qt.readl(base + 0x04)


def nvt_i2c_write(qt, base, addr, payload, stop=True):
    stream = bytes([addr << 1]) + bytes(payload)
    for i in range(0, len(stream), 4):
        part = stream[i:i + 4]
        sts = nvt_i2c_chunk(qt, base, len(part),
                            int.from_bytes(part, 'little'), start=(i == 0),
                            stop=i + 4 >= len(stream) and stop)
        if sts & (1 << 6):
            return False
    return True


def nvt_i2c_read(qt, base, addr, length):
    out, remain, first = b'', length + 1, True
    while remain:
        n = min(remain, 4)
        remain -= n
        sts = nvt_i2c_chunk(qt, base, n, (addr << 1 | 1) if first else None,
                            start=first, stop=not remain, nack=not remain)
        if sts & (1 << 6):
            return None
        data = qt.readl(base + 0x10).to_bytes(4, 'little')
        out += data[1 if first else 0:n]
        first = False
    return out


# ---- FTIIC010 (NA51068) -----------------------------------------------

N68_I2C = [0xFE300000 + 0x20000 * n for n in range(6)]


def ft_byte(qt, base, data=None, start=False, stop=False, nak=False):
    return nvt.ftiic_byte(qt, data, start=start, stop=stop, nak=nak,
                          base=base)


def ft_write(qt, base, addr, reg, data=b''):
    if ft_byte(qt, base, addr << 1, start=True) & 0x40:
        return False
    ft_byte(qt, base, reg, stop=not data)
    for i, b in enumerate(data):
        ft_byte(qt, base, b, stop=i == len(data) - 1)
    return True


def ft_read(qt, base, addr, reg, n):
    if ft_byte(qt, base, addr << 1, start=True) & 0x40:
        return None
    ft_byte(qt, base, reg)
    ft_byte(qt, base, addr << 1 | 1, start=True)
    out = b''
    for i in range(n):
        last = i == n - 1
        ft_byte(qt, base, nak=last, stop=last)
        out += bytes([qt.readl(base + 0x0C) & 0xFF])
    return out


# ---- the synthetic licence block ----------------------------------------

def xm_unpack(raw):
    """libXMcrypto's CryptoDecryptFlashData() checks, as the library runs
    them: the 128 bytes of flash data, or the first check that fails"""
    if zlib.crc32(raw[:1020]) != int.from_bytes(raw[1020:], 'little'):
        return 'CRCALL'
    c = bytearray(raw)
    for j in range(6):
        c[28 + j], c[889 + 2 * j] = c[889 + 2 * j], c[28 + j]
    for i in range(4):
        base = (9 * i + 1) * 32 - 8
        blk = bytearray(c[base:base + 64])
        blk[63 - i] = (blk[63 - i] - 1) & 0xFF
        if i in (0, 3):
            ok = hashlib.md5(blk).digest()[:8] == c[base + 64:base + 72]
        else:
            ok = zlib.crc32(blk) == int.from_bytes(c[base + 64:base + 68],
                                                   'little')
        if not ok:
            return 'block %d check' % i
        n, off = (64, 128) if i < 3 else (8, 118)
        for j in range(n):
            b = (c[base + j] - (i < 3 and j == 63 - i)) & 0xFF
            if (~(b ^ 0x5A)) & 0xFF != c[base + off + j]:
                return 'block %d copy' % i
    out = bytearray()
    for i in range(4):
        base = (9 * i + 1) * 32 - 8
        out += c[base:base + 32]
    for j, d in enumerate((1, 3, 5, 7, 9, 11)):
        out[j] = (out[j] - d) & 0xFF
    return bytes(out)


def eeprom_checks(what, write, read):
    """read(addr, reg, n) / write(addr, reg, data) on an AT24C08 at 0x50"""
    whole = read(0x50, 0, 1024)
    check(what + ': d2 d4 at 0', whole[:2] if whole else None, b'\xd2\xd4')
    check(what + ': the synthetic licence block passes libXMcrypto\'s '
          'checks and unpacks', xm_unpack(whole)[:31],
          b'OpenIPC qemu-bench synthetic XM')
    check(what + ': one 1 KiB read runs across the blocks: 0x53 matches',
          read(0x53, 0x10, 4), whole[0x310:0x314])
    write(0x51, 0x23, b'\xa5\x5a')
    check(what + ': a write at 0x51/0x23 lands at byte 0x123',
          read(0x50, 0, 0x126)[0x123:0x125], b'\xa5\x5a')
    write(0x50, 0x0E, b'\x01\x02\x03\x04')
    check(what + ': a page write wraps inside its 16 bytes',
          read(0x50, 0, 16)[:2] + read(0x50, 0x0E, 2), b'\x03\x04\x01\x02')
    check(what + ': nothing at 0x54', read(0x54, 0, 1), None)


# ---- NA51103 tests --------------------------------------------------------

def test_n3_eeprom(qemu, tmp):
    print('nt98332: AT24C08 on GPIO-I2C P_GPIO20/21 (eeprom=on)')
    qt = QTest(qemu, 'nt98332,board=none,eeprom=on')
    try:
        pins = N3Pins(qt)
        check('released SDA reads high (pull-up)', pins.get(P(21)), 1)
        pins.low(P(21))
        check('driven low reads low', pins.get(P(21)), 0)
        pins.release(P(21))
        check('released again: high', pins.get(P(21)), 1)
        check('a pin without a pull-up reads low as an input',
              pins.get(P(22)), 0)
        bus = BitI2C(pins, P(20), P(21))
        eeprom_checks('EEPROM', bus.write, bus.read)
    finally:
        qt.close()
    img = os.path.join(tmp, 'ee.bin')
    open(img, 'wb').write(bytes(range(256)) * 4)
    qt = QTest(qemu, 'nt98332,board=none,eeprom=on,eeprom-file=' + img)
    try:
        bus = BitI2C(N3Pins(qt), P(20), P(21))
        check('eeprom-file: its bytes', bus.read(0x52, 0xFE, 4),
              bytes([0xFE, 0xFF, 0, 1]))
    finally:
        qt.close()


def test_n3_gpio_i2c(qemu):
    print('nt98332: ES8310, IP808AR, LT8619C + NVP6201 on P_GPIO8/9')
    qt = QTest(qemu, 'nt98332,board=none,es8310=on,pse=ip808ar,hdmi-rx=on')
    try:
        bus = BitI2C(N3Pins(qt), P(8), P(9))
        # ES8310: the drivers' probe, then storage
        check('ES8310 at 0x10 answers, register 0 is 0',
              bus.read(0x10, 0x00, 1), b'\x00')
        bus.write(0x10, 0x00, b'\x03')
        check('ES8310: 0x03 reads back', bus.read(0x10, 0x00, 1), b'\x03')
        bus.write(0x10, 0x45, bytes([0x03, 0x32, 0x9B]))
        check('ES8310: an EQ block auto-increments',
              bus.read(0x10, 0x45, 3), bytes([0x03, 0x32, 0x9B]))
        check('nothing at 0x11 (the other strap)', bus.read(0x11, 0, 1), None)
        # IP808AR
        bus.write(0x74, 0x00, b'\x40')
        check('IP808AR page 1: revision 0x808A (big endian)',
              bus.read(0x74, 0x03, 2), b'\x80\x8a')
        check('IP808AR system mode: manual (0x01 bits 7:6 = 1)',
              bus.read(0x74, 0x01, 1)[0] >> 6, 1)
        check('IP808AR page bit reads back', bus.read(0x74, 0x00, 1),
              b'\x40')
        check('port 0 off: state 0', bus.read(0x74, 0x90, 1), b'\x00')
        bus.write(0x74, 0x98, b'\x81')                  # port 0 on
        bus.write(0x74, 0x99, b'\x81')                  # port 1 on
        check('port 0 on with a PD: 15 (powered); port 1 on, none: 4 (detecting)',
              bus.read(0x74, 0x90, 2), bytes([15, 4]))
        check('port control reads back', bus.read(0x74, 0x98, 1), b'\x81')
        bus.write(0x74, 0x00, b'\x00')
        check('IP808AR page 0: supply 52.0 V (12.4 fixed point)',
              bus.read(0x74, 0xE0, 2), (52 * 16).to_bytes(2, 'big'))
        check('port 0 current 120 mA (10.2), drop 0.5 V, 38 degC',
              (bus.read(0x74, 0xA0, 2), bus.read(0x74, 0xB0, 2),
               bus.read(0x74, 0xC0, 2)),
              ((480).to_bytes(2, 'big'), (8).to_bytes(2, 'big'),
               (38 * 16).to_bytes(2, 'big')))
        check('port 2 off: no current, drop = supply',
              (bus.read(0x74, 0xA4, 2), bus.read(0x74, 0xB4, 2)),
              (b'\x00\x00', (52 * 16).to_bytes(2, 'big')))
        # LT8619C
        bus.write(0x32, 0xFF, b'\x60')
        check('LT8619C chip ID on bank 0x60', bus.read(0x32, 0x00, 2),
              b'\x16\x04')
        bus.write(0x32, 0xFF, b'\x80')
        bus.write(0x32, 0xB2, b'\x50')
        bus.write(0x32, 0xA3, b'\x77')
        check('HDCP key load done: 0xC0 bit 3',
              bus.read(0x32, 0xC0, 1)[0] & 0x08, 0x08)
        check('no source: no TMDS clock, PLL unlocked',
              (bus.read(0x32, 0x44, 1)[0] & 8, bus.read(0x32, 0x87, 1)), (0,
                                                                        b'\0'))
        bus.write(0x32, 0x8E, b'\x07')
        bus.write(0x32, 0x90, bytes(range(16)))
        bus.write(0x32, 0x8E, b'\x02')
        check('the EDID port does not advance: 0x91 untouched',
              bus.read(0x32, 0x91, 1), b'\x00')
        bus.write(0x33, 0xFF, b'\x02')
        bus.write(0x33, 0x5D, b'\xca\xf0\x2c')
        check('NVP6201 bank 2 storage', bus.read(0x33, 0x5D, 3),
              b'\xca\xf0\x2c')
        check('LT8619C still on bank 0x80', bus.read(0x32, 0xFF, 1), b'\x80')
        # the reset pins (pulled up; the drivers drive them low)
        pins = N3Pins(qt)
        bus.write(0x74, 0x00, b'\x40')
        pins.low(J(3))
        check('PSE reset (J_GPIO3) low: no answer at 0x74; the ES8310 does',
              (bus.read(0x74, 0x00, 1), bus.read(0x10, 0x00, 1)),
              (None, b'\x03'))
        pins.release(J(3))
        check('released: it answers, the page bit back to 0',
              bus.read(0x74, 0x00, 1), b'\x00')
        pins.low(P(2))
        check('LT8619C reset (P_GPIO2) low: no answer at 0x32, the NVP6201 '
              'does', (bus.read(0x32, 0xFF, 1), bus.read(0x33, 0xFF, 1)),
              (None, b'\x02'))
        pins.release(P(2))
        check('released: chip ID again, its bank register back to 0',
              (bus.read(0x32, 0xFF, 1), bus.write(0x32, 0xFF, b'\x60'),
               bus.read(0x32, 0x00, 2)), (b'\x00', True, b'\x16\x04'))
        pins.low(E(12))
        check('NVP6201 reset (E_GPIO12) low: no answer at 0x33, the LT8619C '
              'does', (bus.read(0x33, 0xFF, 1), bus.read(0x32, 0xFF, 1)),
              (None, b'\x60'))
        pins.release(E(12))
        check('released: storage cleared', bus.read(0x33, 0x5D, 3), bytes(3))
    finally:
        qt.close()

    qt = QTest(qemu, 'nt98332,board=none,hdmi-rx=on',
               ['-global', 'lt8619c.input=on'])
    try:
        bus = BitI2C(N3Pins(qt), P(8), P(9))
        bus.write(0x32, 0xFF, b'\x80')
        r = bus.read(0x32, 0x44, 3)
        check('a 1080p60 source: TMDS clock bit and 148500 kHz',
              ((r[0] & 8), (r[0] & 7) << 16 | r[1] << 8 | r[2]), (8, 148500))
        check('PLL / video PLL locked, H-sync stable, HDMI',
              (bus.read(0x32, 0x87, 1), bus.read(0x32, 0x13, 1)),
              (b'\x30', b'\x03'))
        check('AVI: RGB, 709, full range, VIC 16',
              bus.read(0x32, 0x71, 4), b'\x00\x80\x08\x10')
        bus.write(0x32, 0xFF, b'\x60')
        t = bus.read(0x32, 0x1C, 8)
        check('timing: v total 1125, h total 2200, v / h active 1080 / 1920',
              ((t[0] & 15) << 8 | t[1], t[2] << 8 | t[3],
               (t[4] & 15) << 8 | t[5], t[6] << 8 | t[7]),
              (1125, 2200, 1080, 1920))
    finally:
        qt.close()

    qt = QTest(qemu, 'nt98332,board=none,pse=tme7628r')
    try:
        bus = BitI2C(N3Pins(qt), P(8), P(9))
        check('TME7628R revision 0xD0', bus.read(0x74, 0x2C, 1), b'\xd0')
        pins = N3Pins(qt)
        pins.low(J(3))
        check('TME7628R held in reset (J_GPIO3): no answer',
              bus.read(0x74, 0x2C, 1), None)
        pins.release(J(3))
        check('shutdown: port 0 reads 0', bus.read(0x74, 0x14, 1), b'\0')
        bus.write(0x74, 0x1F, b'\xff\xff')
        bus.write(0x74, 0x21, b'\xff\xff\xff')
        check('modes read back', bus.read(0x74, 0x1F, 2), b'\xff\xff')
        check('auto: port 0 detection good, class 3; port 1 nothing',
              bus.read(0x74, 0x14, 2), b'\x34\x00')
        check('classification done / power good: port 0',
              bus.read(0x74, 0x1C, 2), b'\x01\x01')
        cur = int.from_bytes(bus.read(0x74, 0x33, 2), 'little')
        vol = int.from_bytes(bus.read(0x74, 0x35, 2), 'little')
        tmp = int.from_bytes(bus.read(0x74, 0xE0, 2), 'little')
        check('current ~120 mA, voltage ~51.5 V, ~38 degC (driver formulas)',
              (((cur & 0x1FF8) * 1956 >> 4) // 1000,
               (vol & 0x3FF0) * 1245 // 320 // 100,
               (tmp - 280) * 10000 // 10876), (119, 514, 37))
    finally:
        qt.close()


def test_n3_ahd_reset(qemu):
    print('nt98331 (ahb80n04r-mh-v3): the AHD receiver\'s reset (P_GPIO26)')
    qt = QTest(qemu, 'nt98331,board=ahb80n04r-mh-v3')
    try:
        base, pins = N3_I2C[1], N3Pins(qt)

        def chip_id():
            if not nvt_i2c_write(qt, base, 0x30, [0xFF, 0x00]):
                return None
            nvt_i2c_write(qt, base, 0x30, [0xF4], stop=False)
            return nvt_i2c_read(qt, base, 0x30, 1)

        check('NVP6158C at 0x30 on I2C 1: ID 0xA0', chip_id(), b'\xa0')
        nvt_i2c_write(qt, base, 0x30, [0xFF, 0x01])
        nvt_i2c_write(qt, base, 0x30, [0xC0, 0x10])
        pins.low(P(26))
        check('reset low (XmVideo g_aResetGpio 2,26): no answer', chip_id(),
              None)
        pins.release(P(26))
        nvt_i2c_write(qt, base, 0x30, [0xFF, 0x01])
        nvt_i2c_write(qt, base, 0x30, [0xC0], stop=False)
        check('released: answers, its port set-up cleared',
              (chip_id(), (nvt_i2c_write(qt, base, 0x30, [0xFF, 0x01]),
                           nvt_i2c_write(qt, base, 0x30, [0xC0], stop=False),
                           nvt_i2c_read(qt, base, 0x30, 1))[2]),
              (b'\xa0', b'\x00'))
    finally:
        qt.close()


def bcd_time(t):
    """(sec, min, hour 24h, day, date, month, year) from the 7 registers"""
    def b(v):
        return (v >> 4) * 10 + (v & 15)
    h = t[2]
    hour = (b(h & 0x1F) % 12 + (12 if h & 0x20 else 0)) if h & 0x40 \
        else b(h & 0x3F)
    return (b(t[0]), b(t[1]), hour, t[3], b(t[4]), b(t[5] & 0x1F), b(t[6]))


def test_n3_rsm4337(qemu):
    print('nt98332: RSM4337 (DS1337) on nvt-i2c')
    base = N3_I2C[2]

    def rd(reg, n):
        nvt_i2c_write(qt, base, 0x68, [reg], stop=False)
        return nvt_i2c_read(qt, base, 0x68, n)

    qt = QTest(qemu, 'nt98332,board=none,ext-rtc=rsm4337',
               ['-rtc', 'clock=vm,base=2026-12-04T23:59:58'])
    try:
        check('power-on: control 0x18 (32 kHz, INTCN 0), status clear '
              '(battery kept it)', rd(0x0E, 2), b'\x18\x00')
        t = rd(0x00, 7)
        check('the clock runs from -rtc base: 2026-12-04 23:59:58..59',
              bcd_time(t)[1:3] + bcd_time(t)[4:] + (t[0] >= 0x58,),
              (59, 23, 4, 12, 26, True))
        day = t[3]
        qt.step(3 * 10 ** 9)
        t = rd(0x00, 7)
        check('past midnight: 2026-12-05, the day register advanced',
              (bcd_time(t)[2], bcd_time(t)[4:], t[3]),
              (0, (5, 12, 26), day % 7 + 1))
        # set a time, day 5, standard coding; the pointer wraps 0x0F -> 0x00
        nvt_i2c_write(qt, base, 0x68,
                      [0x00, 0x00, 0x30, 0x08, 0x05, 0x15, 0x06, 0x27])
        t = rd(0x00, 7)
        check('set 2027-06-15 08:30:00, day 5: reads back',
              bcd_time(t)[1:], (30, 8, 5, 15, 6, 27))
        t = rd(0x0F, 3)
        check('a read from 0x0F wraps to the seconds', (t[0], t[2]),
              (0x00, 0x30))
        nvt_i2c_write(qt, base, 0x68, [0x02, 0x68])     # 12 h, PM, 8
        check('12-hour mode: hours 0x68 (8 PM) read back',
              rd(0x02, 1), b'\x68')
        nvt_i2c_write(qt, base, 0x68, [0x02, 0x20])     # 24 h, 20
        check('back to 24 hours: 20', rd(0x02, 1), b'\x20')
        # EOSC stops the clock and sets OSF; OSF only clears
        nvt_i2c_write(qt, base, 0x68, [0x0E, 0x80])
        t0 = rd(0x00, 1)
        qt.step(3 * 10 ** 9)
        check('EOSC: the time stands, OSF set',
              (rd(0x00, 1) == t0, rd(0x0F, 1)), (True, b'\x80'))
        nvt_i2c_write(qt, base, 0x68, [0x0E, 0x00, 0x00])
        check('OSF written 0: clear', rd(0x0F, 1), b'\x00')
        nvt_i2c_write(qt, base, 0x68, [0x0F, 0xFF])
        check('writing 1s sets no flag', rd(0x0F, 1), b'\x00')
        qt.step(2 * 10 ** 9)
        check('running again', rd(0x00, 1) != t0, True)
        # alarm 1 once a second (A1M1..4), INTA through A1IE; alarm 2 at
        # 20:31:00 exactly (minutes and hours)
        nvt_i2c_write(qt, base, 0x68, [0x00, 0x55, 0x30, 0x20])
        nvt_i2c_write(qt, base, 0x68, [0x07, 0x80, 0x80, 0x80, 0x80,
                                       0x31, 0x20, 0x80, 0x01, 0x00])
        qt.step(int(1.2 * 10 ** 9))
        check('alarm 1 every second: A1F', rd(0x0F, 1)[0] & 3, 1)
        nvt_i2c_write(qt, base, 0x68, [0x0F, 0x00])
        check('A1F written 0: clear', rd(0x0F, 1), b'\x00')
        nvt_i2c_write(qt, base, 0x68, [0x0E, 0x00])
        qt.step(6 * 10 ** 9)
        check('20:31:00 matches alarm 2: A2F (A1F again)',
              rd(0x0F, 1)[0] & 3, 3)
    finally:
        qt.close()
    qt = QTest(qemu, 'nt98332,board=none,ext-rtc=rsm4337',
               ['-global', 'rsm4337.battery=off', '-rtc', 'clock=vm'])
    try:
        t = rd(0x00, 7)
        check('battery=off: OSF set, 2000-01-01 00:00, day 1',
              (rd(0x0F, 1), bcd_time(t)[1:]), (b'\x80', (0, 0, 1, 1, 1, 0)))
    finally:
        qt.close()


def test_n3_rtc(qemu):
    print('nt98332: external RTC on nvt-i2c bus 2 (ext-rtc)')
    base = N3_I2C[2]
    qt = QTest(qemu, 'nt98332,board=none,ext-rtc=bm8563')
    try:
        nvt_i2c_write(qt, base, 0x51, [0x00, 0x00, 0x00])
        nvt_i2c_write(qt, base, 0x51, [0x00], stop=False)
        check('BM8563 control registers read back 0 (XmRtc detection)',
              nvt_i2c_read(qt, base, 0x51, 2), b'\0\0')
        # 2026-12-03 12:34:56, Thursday, standard coding
        nvt_i2c_write(qt, base, 0x51,
                      [0x02, 0x56, 0x34, 0x12, 0x03, 0x04, 0x12, 0x26])
        nvt_i2c_write(qt, base, 0x51, [0x02], stop=False)
        t = nvt_i2c_read(qt, base, 0x51, 7)
        check('the time reads back (seconds may tick)',
              (t[1:], t[0] & 0x80, t[0] >= 0x56), (
                  b'\x34\x12\x03\x04\x12\x26', 0, True))
        check('nothing at 0x68', nvt_i2c_write(qt, base, 0x68, [0]), False)
    finally:
        qt.close()
    qt = QTest(qemu, 'nt98332,board=none,ext-rtc=rsm4337,ext-rtc-bus=1')
    try:
        base = N3_I2C[1]
        nvt_i2c_write(qt, base, 0x68, [0x0F, 0x00])
        nvt_i2c_write(qt, base, 0x68, [0x0E, 0x00])
        nvt_i2c_write(qt, base, 0x68, [0x0E], stop=False)
        check('RSM4337 on bus 1: control 0x0E reads 0 after XmRtc\'s probe',
              nvt_i2c_read(qt, base, 0x68, 2), b'\0\0')
        nvt_i2c_write(qt, base, 0x68,
                      [0x00, 0x00, 0x30, 0x08, 0x05, 0x15, 0x06, 0x27])
        nvt_i2c_write(qt, base, 0x68, [0x01], stop=False)
        t = nvt_i2c_read(qt, base, 0x68, 6)
        check('its time reads back, day 5 too', t,
              b'\x30\x08\x05\x15\x06\x27')
    finally:
        qt.close()


def ow_crc(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8C if crc & 1 else crc >> 1
    return crc


class OneWire:
    """1-Wire master on a pin, timed by clock_step (XmDs18b20's slots)."""

    def __init__(self, qt, pins, pin):
        self.qt, self.p, self.pin = qt, pins, pin

    def us(self, n):
        self.qt.step(n * 1000)

    def reset(self):
        self.p.low(self.pin)
        self.us(550)
        self.p.release(self.pin)
        self.us(70)
        present = self.p.get(self.pin) == 0
        self.us(430)
        idle = self.p.get(self.pin)
        return present, idle

    def wbit(self, b):
        self.p.low(self.pin)
        self.us(6 if b else 60)
        self.p.release(self.pin)
        self.us(64 if b else 10)

    def rbit(self):
        self.p.low(self.pin)
        self.us(6)
        self.p.release(self.pin)
        self.us(9)
        b = self.p.get(self.pin)
        self.us(55)
        return b

    def wbyte(self, v):
        for i in range(8):
            self.wbit(v >> i & 1)

    def rbyte(self):
        return sum(self.rbit() << i for i in range(8))


def test_n3_ds18b20(qemu):
    print('nt98332: DS18B20 on 1-Wire E_GPIO13 (ds18b20=on)')
    qt = QTest(qemu, 'nt98332,board=none,ds18b20=on',
               ['-global', 'ds18b20.millicelsius=23500'])
    try:
        ow = OneWire(qt, N3Pins(qt), E(13))
        check('the line idles high', ow.p.get(E(13)), 1)
        check('reset: presence pulse, then released', ow.reset(), (True, 1))
        ow.wbyte(0x33)
        rom = bytes(ow.rbyte() for _ in range(8))
        check('Read ROM: family 0x28, CRC-8', (rom[0], ow_crc(rom[:7])),
              (0x28, rom[7]))
        ow.reset()
        ow.wbyte(0xCC)
        ow.wbyte(0xBE)
        sp = bytes(ow.rbyte() for _ in range(9))
        check('scratchpad before a conversion: +85 degC, 12 bits, CRC',
              (sp[0:2], sp[4], ow_crc(sp[:8])), (b'\x50\x05', 0x7F, sp[8]))
        ow.reset()
        ow.wbyte(0xCC)
        ow.wbyte(0x44)
        check('Convert T: read slots say done', ow.rbit(), 1)
        ow.reset()
        ow.wbyte(0xCC)
        ow.wbyte(0xBE)
        sp = bytes(ow.rbyte() for _ in range(9))
        check('after it: 23.5 degC (0x0178), CRC',
              (int.from_bytes(sp[:2], 'little'), ow_crc(sp[:8])),
              (0x178, sp[8]))
        ow.reset()
        ow.wbyte(0xCC)
        ow.wbyte(0x4E)
        for b in (0x11, 0x22, 0x1F):                    # 9 bits
            ow.wbyte(b)
        ow.reset()
        ow.wbyte(0xCC)
        ow.wbyte(0x44)
        ow.reset()
        ow.wbyte(0xCC)
        ow.wbyte(0xBE)
        sp = bytes(ow.rbyte() for _ in range(9))
        check('Write Scratchpad: TH TL, 9 bits: 23.5 degC as 0x0178',
              (sp[2:5], int.from_bytes(sp[:2], 'little')),
              (b'\x11\x22\x1f', 0x178))
        p = N3Pins(qt)
        p.low(E(13))
        qt.step(100 * 1000)
        p.release(E(13))
        check('a 100 us pulse is no reset: no presence', p.get(E(13)), 1)
    finally:
        qt.close()


class SchedWire(OneWire):
    """OneWire whose thread the host can take off its CPU: ds18b20's
    sched-file gets "<cpu ns> <run-queue wait ns>", as /proc's schedstat
    has them.  us() runs the master (CPU time moves with the clock),
    sleep() idles it (neither moves), stall() keeps it waiting for a host
    CPU (the wait moves)."""

    def __init__(self, qt, pins, pin, path):
        super().__init__(qt, pins, pin)
        self.path, self.cpu, self.wait = path, 0, 0
        self.put()

    def put(self):
        with open(self.path, 'w') as f:
            f.write('%d %d 1\n' % (self.cpu, self.wait))

    def us(self, n):
        self.cpu += n * 1000
        self.put()
        self.qt.step(n * 1000)

    def sleep(self, n):
        self.qt.step(n * 1000)

    def stall(self, n):
        self.wait += n * 1000
        self.put()
        self.qt.step(n * 1000)

    def reset(self, stall=0):
        self.p.low(self.pin)
        self.sleep(550)                 # usleep_range(500, 600)
        self.p.release(self.pin)
        if stall:
            self.stall(stall)           # the 70 us of udelay() then pass at once
        else:
            self.us(70)
        present = self.p.get(self.pin) == 0
        self.us(5)
        self.sleep(430)
        return present, self.p.get(self.pin)

    def wbit(self, b, stall=0, at=0):
        """a write slot; stall: descheduled that long, at us into the low
        (its udelay() then ends at once: the clock went past it)"""
        self.p.low(self.pin)
        want = 6 if b else 60
        if stall:
            self.us(at)
            self.stall(stall)
        else:
            self.us(want)
        self.p.release(self.pin)
        self.us(64 if b else 10)

    def rbit(self, stall=0):
        """a read slot; stall: descheduled between letting go and sampling"""
        self.p.low(self.pin)
        self.us(6)
        self.p.release(self.pin)
        if stall:
            self.stall(stall)
        else:
            self.us(9)
        b = self.p.get(self.pin)
        self.us(55)
        return b


def test_n3_ds18b20_sched(qemu, tmp):
    print('nt98332: DS18B20 slots with the master descheduled (sched=on)')
    path = os.path.join(tmp, 'ds18b20-sched')
    open(path, 'w').write('0 0 1\n')
    qt = QTest(qemu, 'nt98332,board=none,ds18b20=on',
               ['-global', 'ds18b20.millicelsius=23500',
                '-global', 'ds18b20.sched=on',
                '-global', 'ds18b20.sched-file=' + path])
    try:
        ow = SchedWire(qt, N3Pins(qt), E(13), path)

        def scratchpad(**kw):
            ow.reset()
            ow.wbyte(0xCC)
            ow.wbyte(0xBE)
            return bytes(ow.rbyte() for _ in range(9))

        ow.reset()
        ow.wbyte(0xCC)
        ow.wbyte(0x44)
        sp = scratchpad()
        check('undisturbed slots: 23.5 degC, CRC, as on the virtual clock',
              (int.from_bytes(sp[:2], 'little'), ow_crc(sp[:8])),
              (0x178, sp[8]))
        check('a reset the master sleeps through: presence, then released',
              ow.reset(), (True, 1))
        check('descheduled before sampling the presence: still there',
              ow.reset(stall=900)[0], True)
        # Skip ROM (0xCC: 0 0 1 1 0 0 1 1) with its first 1 stalled for 2 ms
        # in the low: no reset (no presence), still a 1
        ow.reset()
        for i in range(8):
            b = 0xCC >> i & 1
            if i == 2:
                ow.p.low(ow.pin)
                ow.us(3)
                ow.stall(2000)
                ow.p.release(ow.pin)
                check('a 1 stalled 2 ms in its low: no presence pulse',
                      ow.p.get(ow.pin), 1)
                ow.us(64)
            elif i == 4:
                ow.wbit(0, stall=1500, at=8)    # a 0 whose udelay() was cut
            else:
                ow.wbit(b)
        ow.wbyte(0xBE)
        sp = bytes(ow.rbyte() for _ in range(9))
        check('the command arrives whole: the scratchpad, CRC',
              (int.from_bytes(sp[:2], 'little'), ow_crc(sp[:8])),
              (0x178, sp[8]))
        # the scratchpad again, every read slot descheduled for 300 us
        # between letting go and sampling
        ow.reset()
        ow.wbyte(0xCC)
        ow.wbyte(0xBE)
        sp = bytes(sum(ow.rbit(stall=300) << i for i in range(8))
                   for _ in range(9))
        check('read 0s held until the master samples them: CRC',
              (int.from_bytes(sp[:2], 'little'), ow_crc(sp[:8])),
              (0x178, sp[8]))
        check('the line released after the last slot', ow.p.get(ow.pin), 1)

        # stalls the model cannot see (no run-queue wait: the vCPU waiting
        # for QEMU's lock): slots stretched past 480 us mid-transaction
        def long_slot(b=None):
            """a write (b) or read (None) slot, its low stretched 2 ms"""
            ow.p.low(ow.pin)
            ow.us(3)
            ow.sleep(2000)
            ow.p.release(ow.pin)
            if b is not None:
                ow.us(64 if b else 10)
                return None
            ow.us(9)
            v = ow.p.get(ow.pin)
            ow.us(55)
            return v
        ow.reset()
        for i in range(8):                  # Skip ROM, bits 2 (1) and 4 (0)
            b = 0xCC >> i & 1
            long_slot(b) if i in (2, 4) else ow.wbit(b)
        ow.wbyte(0xBE)
        sp = []
        for n in range(9):
            v = 0
            for i in range(8):
                bit = long_slot() if (n, i) in ((0, 0), (0, 3)) else \
                    ow.rbit()
                v |= bit << i
            sp.append(v)
        sp = bytes(sp)
        check('write and read slots stretched 2 ms: no reset taken, the '
              'scratchpad and its CRC', (int.from_bytes(sp[:2], 'little'),
                                         ow_crc(sp[:8])), (0x178, sp[8]))
        check('a reset out of a reply\'s middle still answers',
              ow.reset(), (True, 1))
    finally:
        qt.close()

    # the same stalled 1 on the bare virtual clock (sched=off): a reset
    qt = QTest(qemu, 'nt98332,board=none,ds18b20=on',
               ['-global', 'ds18b20.sched=off',
                '-global', 'ds18b20.sched-file=' + path])
    try:
        ow = SchedWire(qt, N3Pins(qt), E(13), path)
        ow.reset()
        ow.p.low(ow.pin)
        ow.us(3)
        ow.stall(2000)
        ow.p.release(ow.pin)
        check('sched=off: that 1 reads as a reset (a presence pulse)',
              ow.p.get(ow.pin), 0)
    finally:
        qt.close()


def answers(bus, addr):
    """an ACK on a pulled-up bus (an unwired pin, not pulled up, reads 0)"""
    return bus.p.get(bus.sda) == 1 and bus.read(addr, 0, 1) is not None


def test_n3_boards(qemu, tmp):
    print('nt98331 / nt98332: the boards\' chips (board=)')
    # no EEPROM on either board (their HWID is in the SPI NOR)
    for board, want in (('ahb80n04r-mh-v3', {0x50: False, 0x10: False,
                                              0x74: True, 0x32: False}),
                        ('nbd80n32ra-kl-v3', {0x50: False, 0x10: True,
                                               0x74: False, 0x32: False})):
        qt = QTest(qemu, 'nt98332,board=' + board)
        try:
            pins = N3Pins(qt)
            ee = BitI2C(pins, P(20), P(21))
            gi = BitI2C(pins, P(8), P(9))
            got = {0x50: answers(ee, 0x50), 0x10: answers(gi, 0x10),
                   0x74: answers(gi, 0x74), 0x32: answers(gi, 0x32)}
            check(board + ': EEPROM, ES8310, PSE, LT8619C', got, want)
        finally:
            qt.close()
    qt = QTest(qemu, 'nt98332,board=ahb80n04r-mh-v3,pse=none,eeprom=on')
    try:
        pins = N3Pins(qt)
        check('pse=none, eeprom=on override the board',
              (answers(BitI2C(pins, P(20), P(21)), 0x50),
               answers(BitI2C(pins, P(8), P(9)), 0x74)), (True, False))
    finally:
        qt.close()
    qt = QTest(qemu, 'nt98332')
    try:
        pins = N3Pins(qt)
        check('no tree, no board=: no chips (board none)',
              answers(BitI2C(pins, P(20), P(21)), 0x50), False)
    finally:
        qt.close()


# ---- NA51068 --------------------------------------------------------------

def test_n68(qemu):
    print('nt98323 / nt98321: AT24C08, BM8563, ES8310, AHD decoders')
    qt = QTest(qemu, 'nt98323,board=nbd80n32ra-kl,eeprom-buses=0x5', [])
    try:
        i2c2 = N68_I2C[2]
        eeprom_checks('nt98323 I2C 2 AT24C08',
                      lambda a, r, d: ft_write(qt, i2c2, a, r, d),
                      lambda a, r, n: ft_read(qt, i2c2, a, r, n))
        i2c1 = N68_I2C[1]
        check('BM8563 on I2C 1: control registers 0',
              ft_read(qt, i2c1, 0x51, 0, 2), b'\0\0')
        ft_write(qt, i2c1, 0x51, 0x02,
                 bytes([0x00, 0x15, 0x10, 0x24, 0x02, 0x11, 0x25]))
        t = ft_read(qt, i2c1, 0x51, 0x02, 7)
        check('BM8563: the time reads back (2025-11-24, a Monday)', t[1:],
              bytes([0x15, 0x10, 0x24, 0x01, 0x11, 0x25]))
        bus = BitI2C(N68Pins(qt), 20, 21)
        bus.write(0x10, 0x00, b'\x03')
        check('nbd80n32ra-kl: ES8310 on GPIO 20/21 at 0x10',
              bus.read(0x10, 0x00, 1), b'\x03')
        check('no AHD decoder on I2C 0',
              ft_read(qt, N68_I2C[0], 0x30, 0xF4, 1), None)
    finally:
        qt.close()
    qt = QTest(qemu, 'nt98323', [])
    try:
        ids = []
        for a in range(0x30, 0x35):
            ft_write(qt, N68_I2C[0], a, 0xFF, b'\x00')
            ids.append(ft_read(qt, N68_I2C[0], a, 0xF4, 1))
        check('ahb80n16t-lm-v2: NVP6158C (0xA0) at 0x30..0x33 on I2C 0',
              ids, [b'\xa0'] * 4 + [None])
        check('no ES8310', BitI2C(N68Pins(qt), 20, 21).read(0x10, 0, 1),
              None)
        check('no EEPROM on I2C 2 (the boards fit none)',
              ft_read(qt, N68_I2C[2], 0x50, 0, 1), None)
    finally:
        qt.close()
    qt = QTest(qemu, 'nt98321,ext-rtc=rsm4337', [])
    try:
        ids = [ft_read(qt, N68_I2C[1], a, 0xF4, 1) for a in (0x30, 0x31, 0x32)]
        check('nt98321 (ahb80n04r-mh, a 4-channel DVR): one NVP6158C on '
              'I2C 1 at 0x30, 0x31 does not ACK', ids, [b'\xa0', None, None])
        check('ext-rtc=rsm4337: 0x68 on I2C 0 (control 0x18 at power-on), '
              'no 0x51', (ft_read(qt, N68_I2C[0], 0x68, 0x0E, 1),
                           ft_read(qt, N68_I2C[0], 0x51, 0, 1)),
              (b'\x18', None))
    finally:
        qt.close()
    qt = QTest(qemu, 'nt98321,board=ahb88n04r-lm', [])
    try:
        ids = [ft_read(qt, N68_I2C[1], a, 0xF4, 1) for a in (0x30, 0x31, 0x32)]
        check('nt98321 board=ahb88n04r-lm (a 4-channel DVR): one NVP6158C '
              'on I2C 1 at 0x30, 0x31 does not ACK', ids, [b'\xa0', None, None])
    finally:
        qt.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--qemu', default='./qemu-src/build/qemu-system-arm')
    ap.add_argument('--qemu-aarch64',
                    default='./qemu-src/build/qemu-system-aarch64')
    args = ap.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        test_n3_eeprom(args.qemu_aarch64, tmp)
        test_n3_gpio_i2c(args.qemu_aarch64)
        test_n3_rtc(args.qemu_aarch64)
        test_n3_rsm4337(args.qemu_aarch64)
        test_n3_ahd_reset(args.qemu_aarch64)
        test_n3_ds18b20(args.qemu_aarch64)
        test_n3_ds18b20_sched(args.qemu_aarch64, tmp)
        test_n3_boards(args.qemu_aarch64, tmp)
        test_n68(args.qemu)
    print('%d failure(s)' % nvt.failures)
    return 1 if nvt.failures else 0


if __name__ == '__main__':
    sys.exit(main())
