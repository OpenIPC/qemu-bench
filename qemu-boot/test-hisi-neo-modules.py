#!/usr/bin/env python3
"""Load the vendor modules of an OpenIPC neo image, as the camera does.

hi3516ev300_neo hung in load_hisilicon on every camera while CI stayed green
(OpenIPC/firmware#3399): no job ran that image's module loader, and the CRG
here had no clock gates to turn off.  This boots the release kernel with its
SquashFS as a RAM disk and runs load_hisilicon as PID 1's only work, after
Linux has turned off the clocks nobody claimed.

PASS needs, all of them:
  - load_hisilicon comes back (a CPU stalled on a gated block does not),
    with exit status 0;
  - it left at least the expected number of vendor modules loaded;
  - no oops, and no "something wrong" from the loader;
  - `ipcinfo -s` names the image sensor on the emulated I2C bus: some neo
    kernels had no driver for their SoC's I2C controller;
  - QEMU reported no access to a block whose clock is off.

A SoC whose neo image ships no load_hisilicon has nothing to load (SOCS says
0 modules): there the test only checks that this is still so, and that the
image boots.

    test-hisi-neo-modules.py --soc hi3516ev300 [--kernel F --rootfs F]
        [--append ARGS] [--log F]

--kernel/--rootfs default to qemu-boot/uImage.<soc> and rootfs.squashfs.<soc>
(VARIANT=neo bash qemu-boot/fetch-openipc-lite.sh <soc> qemu-boot).
"""
import argparse, os, re, subprocess, sys, tempfile, time

HERE = os.path.dirname(os.path.abspath(__file__))
# SoC: (-m, kernel arguments, least vendor modules; 0 = ships no loader).
CMA = 'mmz_allocator=cma mmz=anonymous,0,'
SOCS = {
    'hi3516ev300': ('128M', 'mem=128M ' + CMA + '0x42000000,96M', 30),
    'hi3516av300': ('1G', 'mem=1024M ' + CMA + '0x90000000,512M', 30),
    'hi3516cv100': ('64M', 'mem=32M', 0),
    'hi3516cv200': ('64M', 'mem=32M', 0),
    'hi3516cv300': ('128M', 'mem=64M', 0),
    'hi3516av100': ('256M', 'mem=32M', 0),
    'hi3516av200': ('256M', 'mem=32M', 26),
    'hi3520dv200': ('256M', 'mem=256M', 0),
}
# Without a sensor this loader stops after its search and unloads everything.
SENSOR = {'hi3516av200': 'imx385'}
# The sensor on the I2C bus, one the image's ipcinfo can tell.  hi3516cv100 is
# not here: the vendor's hi_i2c.ko drives its bus, and its image does not load
# that by itself.
ATTACH = {
    'hi3516ev300': 'imx335',
    'hi3516av300': 'imx335',
    'hi3516cv200': 'sc2235',
    'hi3516cv300': 'sc2235',
    'hi3516av100': 'sc2235',
    'hi3516av200': 'imx385',
}
# What fails in the published image; drop the entry once a release passes.
KNOWN = {
    'hi3516cv200': 'its kernel has no driver for the I2C controller',
    'hi3516av100': 'its kernel has no driver for the I2C controller',
    'hi3516av200': 'the loader takes its modules from the 3.18.20 directory, '
                   'and they do not run on Linux 7.0 '
                   '(OpenIPC/openhisilicon#347); nor has the kernel a driver '
                   'for the I2C controller',
}
SCRIPT = ('export PATH=/sbin:/usr/sbin:/bin:/usr/bin; mount -t proc p /proc; '
          'mount -t sysfs s /sys; mount -t devtmpfs d /dev; '
          'mount -t tmpfs t /tmp; echo NEO-SENSOR=$(ipcinfo -s 2>/dev/null); '
          'if [ -x /usr/bin/load_hisilicon ]; then '
          'echo NEO-LOAD; load_hisilicon -i; echo NEO-RC=$?; '
          'else echo NEO-NOLOADER; fi; '
          'echo NEO-MODULES=$(grep -c ^open_ /proc/modules); sleep 3; '
          'echo NEO-END; sleep 999')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--soc', required=True, choices=sorted(SOCS))
    ap.add_argument('--qemu', default=os.path.join(
        HERE, '../qemu-src/build/qemu-system-arm'))
    ap.add_argument('--kernel')
    ap.add_argument('--rootfs')
    ap.add_argument('--append', default='', help='more kernel arguments')
    ap.add_argument('--timeout', type=float, default=240)
    ap.add_argument('--log')
    ap.add_argument('--strict', action='store_true',
                    help='fail on what the published image is known to fail')
    a = ap.parse_args()
    mem, args, min_modules = SOCS[a.soc]
    script = SCRIPT
    if a.soc in SENSOR:
        script = 'export SENSOR=%s; %s' % (SENSOR[a.soc], SCRIPT)
    kernel = a.kernel or os.path.join(HERE, 'uImage.' + a.soc)
    rootfs = a.rootfs or os.path.join(HERE, 'rootfs.squashfs.' + a.soc)
    log = a.log or tempfile.mkstemp(suffix='.log')[1]
    open(log, 'w').close()

    p = subprocess.Popen(
        [a.qemu, '-M', a.soc + (',sensor=' + ATTACH[a.soc] if a.soc in ATTACH
                                else ''), '-m', mem, '-display', 'none',
         '-monitor', 'none', '-serial', 'file:' + log, '-nic', 'user',
         '-kernel', kernel, '-initrd', rootfs, '-append',
         'console=ttyAMA0,115200 panic=20 root=/dev/ram0 rootfstype=squashfs '
         'ignore_loglevel %s init=/bin/sh -- -c "%s"' % (args + ' ' + a.append, script)],
        stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
    start = time.time()
    text = ''
    while time.time() - start < a.timeout and p.poll() is None:
        time.sleep(0.5)
        text = open(log, errors='replace').read()
        if re.search(r'^NEO-END', text, re.M) or 'Kernel panic' in text:
            break
    took = time.time() - start
    p.kill()
    err = p.communicate()[1]

    bad = []
    gated = [l.split('warning: ')[-1] for l in err.splitlines()
             if 'with its clock off' in l]
    bad += gated
    m = re.search(r'^NEO-MODULES=(\d+)', text, re.M)
    loaded = int(m[1]) if m else 0
    if re.search(r'Kernel panic|Internal error|Unable to handle', text):
        bad.append('the kernel crashed')
    if not re.search(r'^NEO-END', text, re.M):
        where = 'in load_hisilicon' if re.search(r'^NEO-LOAD', text, re.M) \
            else 'before the test script'
        bad.append('hung %s; last console line: %s' % (
            where, (text.strip().splitlines() or ['(none)'])[-1]))
    elif not min_modules:
        if not re.search(r'^NEO-NOLOADER', text, re.M):
            bad.append('the image has a load_hisilicon now: set its '
                       'module count in SOCS')
    else:
        rc = re.search(r'^NEO-RC=(\d+)', text, re.M)
        if not rc or rc[1] != '0':
            bad.append('load_hisilicon exit status: %s'
                       % (rc[1] if rc else 'not printed'))
        if loaded < min_modules:
            bad.append('%d vendor modules loaded, %d expected'
                       % (loaded, min_modules))
    found = re.search(r'^NEO-SENSOR=(\S*)', text, re.M)
    found = found[1] if found else ''
    if a.soc in ATTACH and found != ATTACH[a.soc]:
        bad.append('ipcinfo found the sensor "%s", not %s'
                   % (found, ATTACH[a.soc]))
    if 'something wrong' in text:
        bad.append('load_hisilicon reported an error')
    print('%s: %s, sensor %s, %d vendor modules, %.0f s, log %s'
          % (a.soc, 'FAIL' if bad else 'PASS', found or '-', loaded, took,
             log))
    for b in bad:
        print('  - ' + b)
    if err and not gated and bad:
        print('  qemu: ' + err.strip()[-400:])
    if a.soc in KNOWN and bad and not a.strict:
        print('::warning::%s: known failure of the published image: %s'
              % (a.soc, KNOWN[a.soc]))
        return 0
    if a.soc in KNOWN and not bad:
        print('::notice::%s passes now: drop its KNOWN entry' % a.soc)
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
