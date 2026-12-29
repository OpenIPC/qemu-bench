#!/usr/bin/env python3
"""Power an OpenIPC neo image on from SPI NOR flash, as a camera does.

Every other job here hands the kernel its root file system as a RAM disk, so
nothing noticed that four neo kernels had no enabled flash controller and
could not have booted on any camera: "VFS: Unable to mount root fs".

The flash image is what a camera holds after an upgrade: U-Boot at 0, an
empty environment, then the kernel and the SquashFS.  QEMU starts at the
reset vector, so U-Boot reads the kernel from the flash and passes the
partitions, and Linux finds the controller and the chip by itself.

PASS needs, on each of two power-ons from the same flash:
  - the login prompt;
  - no panic, oops or kernel warning.
And the first power-on has to format the settings partition, which takes
erasing and programming through the kernel's driver, while the second finds
it as it was left and formats nothing.

    test-hisi-neo-flash-boot.py --soc hi3516cv200 [--uboot F]
        [--kernel F --rootfs F] [--cs N] [--log F]

--uboot defaults to qemu-boot/u-boot-<soc>-nor.bin, --kernel and --rootfs to
qemu-boot/uImage.<soc> and rootfs.squashfs.<soc>.  --cs wires the flash to
that chip select of a HISFC350.
"""
import argparse, os, re, subprocess, sys, tempfile, time

HERE = os.path.dirname(os.path.abspath(__file__))
FLASH_SIZE = 16 << 20
SECTOR = 0x10000
FIRMWARE = 0x50000      # after U-Boot (256K) and its environment (64K)
# SoC: (-m, flash controller, what fails in the published image or None).
# Drop the reason once a release passes.
NO_FLASH = 'no enabled flash controller (fixed by OpenIPC/linux#958)'
SOCS = {
    'hi3516cv100': ('64M', 'hisi-sfc350', NO_FLASH),
    'hi3516cv200': ('64M', 'hisi-fmc', NO_FLASH),
    'hi3516cv300': ('128M', 'hisi-fmc', None),
    'hi3516av100': ('256M', 'hisi-sfc350', NO_FLASH),
    'hi3516av200': ('256M', 'hisi-fmc', NO_FLASH),
    'hi3516ev300': ('128M', 'hisi-fmc', None),
    'hi3516av300': ('1G', 'hisi-fmc',
                    'open_rgn oopses on first boot, after the sensor search'),
    'hi3520dv200': ('256M', 'hisi-sfc350', None),
}
CRASH = re.compile(r'Kernel panic|Internal error|Unable to handle|'
                   r'^WARNING: (?=.*(?: at |CPU))', re.M)
# The settings partition is formatted by erasing it: this many sectors at
# least change on the first power-on, and at most this many on the second.
FORMATTED, SETTLED = 40, 8


def flash_image(uboot, kernel, rootfs):
    img = bytearray(b'\xff' * FLASH_SIZE)
    if len(uboot) > 0x40000:
        sys.exit('U-Boot does not fit its partition')
    img[:len(uboot)] = uboot
    root = FIRMWARE + (len(kernel) + SECTOR - 1) // SECTOR * SECTOR
    if root + len(rootfs) > FLASH_SIZE:
        sys.exit('the image does not fit a 16 MiB flash')
    img[FIRMWARE:FIRMWARE + len(kernel)] = kernel
    img[root:root + len(rootfs)] = rootfs
    # What follows the image on a camera is old data, not erased flash.
    end = root + (len(rootfs) + SECTOR - 1) // SECTOR * SECTOR
    img[end:] = b'\x5a' * (FLASH_SIZE - end)
    return bytes(img)


def power_on(a, mem, model, flash, log):
    open(log, 'w').close()
    cmd = [a.qemu, '-M', a.soc, '-m', mem, '-display', 'none',
           '-monitor', 'none', '-serial', 'file:' + log, '-nic', 'user',
           '-global', '%s.flash-file=%s' % (model, flash)]
    if a.cs is not None:
        cmd += ['-global', '%s.flash-cs=%d' % (model, a.cs)]
    p = subprocess.Popen(cmd, stdout=subprocess.DEVNULL,
                         stderr=subprocess.PIPE, text=True)
    start, prompt, text = time.time(), None, ''
    while time.time() - start < a.timeout and p.poll() is None:
        time.sleep(0.5)
        text = open(log, errors='replace').read()
        if 'Kernel panic - not syncing' in text:
            break
        if ' login:' in text:
            # a little longer, for what still runs in the background
            prompt = prompt or time.time()
            if time.time() - prompt > 5:
                break
    p.kill()
    err = p.communicate()[1]
    bad = []
    if ' login:' not in text:
        bad.append('no login prompt; last console line: '
                   + (text.strip().splitlines() or ['(none)'])[-1][:160])
    m = CRASH.search(text)
    if m:
        bad.append(text[m.start():].splitlines()[0][:160])
    if bad and err:
        bad.append('qemu: ' + err.strip()[-300:])
    return bad, time.time() - start


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--soc', required=True, choices=sorted(SOCS))
    ap.add_argument('--qemu', default=os.path.join(
        HERE, '../qemu-src/build/qemu-system-arm'))
    ap.add_argument('--uboot')
    ap.add_argument('--kernel')
    ap.add_argument('--rootfs')
    ap.add_argument('--cs', type=int, choices=(0, 1))
    ap.add_argument('--timeout', type=float, default=180,
                    help='seconds for each power-on')
    ap.add_argument('--log', help='console log; the second goes to LOG.2')
    ap.add_argument('--strict', action='store_true',
                    help='fail on what the published image is known to fail')
    a = ap.parse_args()
    mem, model, known = SOCS[a.soc]
    if a.cs is not None and model != 'hisi-sfc350':
        ap.error('--cs is for SoCs with a HISFC350')

    def read(given, default):
        with open(given or os.path.join(HERE, default), 'rb') as f:
            return f.read()
    image = flash_image(read(a.uboot, 'u-boot-%s-nor.bin' % a.soc),
                        read(a.kernel, 'uImage.' + a.soc),
                        read(a.rootfs, 'rootfs.squashfs.' + a.soc))
    log = a.log or tempfile.mkstemp(suffix='.log')[1]

    bad, took = [], []
    with tempfile.TemporaryDirectory() as tmp:
        flash = os.path.join(tmp, 'flash.bin')
        with open(flash, 'wb') as f:
            f.write(image)
        before = image
        for n, name in enumerate((log, log + '.2')):
            why, secs = power_on(a, mem, model, flash, name)
            took.append('%.0f s' % secs)
            with open(flash, 'rb') as f:
                after = f.read()
            changed = sum(before[i:i + SECTOR] != after[i:i + SECTOR]
                          for i in range(FIRMWARE, FLASH_SIZE, SECTOR))
            if not why and n == 0 and changed < FORMATTED:
                why.append('the settings partition was not formatted '
                           '(%d sectors written)' % changed)
            if not why and n == 1 and changed > SETTLED:
                why.append('the settings partition did not survive: '
                           '%d sectors rewritten' % changed)
            bad += ['power-on %d: %s' % (n + 1, w) for w in why]
            if why:
                break
            before = after

    print('%s: %s, power-ons: %s, log %s'
          % (a.soc, 'FAIL' if bad else 'PASS', ', '.join(took), log))
    for b in bad:
        print('  - ' + b)
    if known and bad and not a.strict:
        print('::warning::%s: known failure of the published image: %s'
              % (a.soc, known))
        return 0
    if known and not bad:
        print('::notice::%s passes now: drop "%s" from SOCS' % (a.soc, known))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
