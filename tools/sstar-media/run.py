#!/usr/bin/env python3
import argparse
import concurrent.futures
import json
import os
import re
import shutil
import signal
import stat
import struct
import subprocess
import sys
import tempfile
import time
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))

BUSYBOX = """sh ash cat cp mv rm ls mkdir mknod mount umount echo sleep dd insmod rmmod lsmod
dmesg grep egrep sed awk cut head tail wc sort uniq tr hexdump od md5sum ps kill killall top
free ifconfig ping seq test true false printf env ln chmod find xargs tee timeout usleep
devmem uname date touch basename dirname expr sync df du mdev nc tftp telnetd reboot poweroff
hostname id cmp diff""".split()

LIBC_NAMES = ("ld-musl-armhf.so.1", "ld-uClibc.so.0", "ld-uClibc.so.1", "libc.so.0",
              "libc.so.1", "libpthread.so.0", "libpthread.so.1", "libdl.so.0", "libdl.so.1",
              "libm.so.0", "libm.so.1", "librt.so.0", "librt.so.1")

OOPS = re.compile(r"Internal error|Unable to handle kernel|Kernel panic|\bBUG:|Oops|"
                  r"WARNING: CPU|rcu.*(?:stall|self-detected)|blocked for more than|"
                  r"Undefined instruction|scheduling while atomic|undefined instruction|"
                  r"Segmentation fault|unaligned|Unknown symbol|unknown relocation|"
                  r"disagrees about|Bad page|double free|corruption")
ERRS = re.compile(r"MI ERR|\[MI_ERR|_ERR\]|\berr(?:or)?\b|\bfail(?:ed|ure)?\b|time ?out|exceed",
                  re.I)

INIT = """#!/bin/sh
export PATH=/bin:/sbin:/usr/bin:/t LD_LIBRARY_PATH=/lib:/usr/lib
mount -t proc p /proc; mount -t sysfs s /sys; mount -t devtmpfs d /dev 2>/dev/null
mount -t tmpfs t /tmp; mount -t debugfs d /sys/kernel/debug 2>/dev/null
exec >/dev/console 2>&1 </dev/console
echo %(loglevel)d > /proc/sys/kernel/printk
echo 1 > /proc/sys/kernel/panic_on_oops 2>/dev/null
cd /t
echo "@@BEGIN"
sh /t/_run.sh
echo "@@END"
dmesg > /tmp/dmesg.txt; /t/host put /tmp/dmesg.txt dmesg.txt
/t/host exit
"""


class Cpio:
    def __init__(self):
        self.out = bytearray()
        self.ino = 1
        self.dirs = set()

    def _entry(self, name, mode, data=b"", rdev=(0, 0)):
        n = name.encode() + b"\0"
        h = b"070701" + b"".join(b"%08X" % v for v in (
            self.ino, mode, 0, 0, 1, 0, len(data), 0, 0, rdev[0], rdev[1], len(n), 0))
        self.ino += 1
        self.out += h + n
        self.out += b"\0" * (-len(self.out) % 4)
        self.out += data
        self.out += b"\0" * (-len(self.out) % 4)

    def mkdirs(self, path):
        parts = [p for p in path.strip("/").split("/") if p]
        for i in range(len(parts)):
            d = "/".join(parts[:i + 1])
            if d not in self.dirs:
                self.dirs.add(d)
                self._entry(d, 0o040755)

    def file(self, path, data, mode=0o755):
        path = path.strip("/")
        self.mkdirs(os.path.dirname(path))
        self._entry(path, 0o100000 | mode, data)

    def link(self, path, target):
        path = path.strip("/")
        self.mkdirs(os.path.dirname(path))
        self._entry(path, 0o120777, target.encode())

    def node(self, path, major, minor):
        path = path.strip("/")
        self.mkdirs(os.path.dirname(path))
        self._entry(path, 0o020600, b"", (major, minor))

    def add(self, host, guest):
        st = os.lstat(host)
        if stat.S_ISLNK(st.st_mode):
            self.link(guest, os.readlink(host))
        elif stat.S_ISDIR(st.st_mode):
            self.mkdirs(guest)
            for f in sorted(os.listdir(host)):
                self.add(os.path.join(host, f), os.path.join(guest, f))
        elif stat.S_ISREG(st.st_mode):
            with open(host, "rb") as f:
                self.file(guest, f.read(), 0o755)

    def done(self):
        self._entry("TRAILER!!!", 0)
        self.out += b"\0" * (-len(self.out) % 512)
        return bytes(self.out)


def strip_ko(path, strip):
    if not strip:
        with open(path, "rb") as f:
            return f.read()
    with tempfile.NamedTemporaryFile(suffix=".ko") as t:
        subprocess.run([strip, "--strip-debug", "-o", t.name, path], check=True)
        with open(t.name, "rb") as f:
            return f.read()


def uimage(raw, load, entry):
    h = struct.pack(">IIIIIIIBBBB32s", 0x27051956, 0, 0, len(raw), load, entry,
                    zlib.crc32(raw), 5, 2, 2, 0, b"kernel")
    return h[:4] + struct.pack(">I", zlib.crc32(h)) + h[8:] + raw


def load_kernel(path):
    with open(path, "rb") as f:
        d = f.read()
    if d[:4] == b"\x27\x05\x19\x56":
        size, load, entry = struct.unpack(">III", d[12:24])
        body = d[64:64 + size]
        if body[:6] == b"\xfd7zXZ\0" or body[:1] == b"\x5d" or d[31] == 3:
            import lzma
            body = lzma.LZMADecompressor().decompress(body)
        elif d[31] == 1:
            body = zlib.decompress(body, 31)
        return uimage(body, load, entry)
    return uimage(d, 0x20008000, 0x20008000)


def env_block(flash, off, size, bootargs, bootcmd):
    v = {"bootargs": bootargs, "bootcmd": bootcmd, "baudrate": "115200", "bootdelay": "0",
         "debugmode": "1", "stdin": "serial", "stdout": "serial", "stderr": "serial"}
    body = b"".join(b"%s=%s\0" % (k.encode(), x.encode()) for k, x in v.items()) + b"\0"
    body = body.ljust(size - 4, b"\0")
    flash[off:off + size] = struct.pack("<I", zlib.crc32(body)) + body


def build_initrd(a, scen, workdir):
    c = Cpio()
    for d in ("bin", "sbin", "lib", "usr/lib", "usr/bin", "proc", "sys", "dev", "tmp", "t",
              "etc", "config", "customer", "mnt", "var", "root"):
        c.mkdirs(d)
    c.node("dev/console", 5, 1)
    c.node("dev/null", 1, 3)
    c.add(os.path.join(a.root, "bin/busybox"), "bin/busybox")
    for b in BUSYBOX:
        c.link("bin/" + b, "busybox")
    if a.libc:
        c.add(a.libc, "lib")
        c.add(os.path.join(a.root, "lib/libc.so"), "lib/libmusl.so")
        c.link("lib/ld-musl-armhf.so.1", "libmusl.so")
    else:
        c.add(os.path.join(a.root, "lib/libc.so"), "lib/libc.so")
        for n in LIBC_NAMES:
            c.link("lib/" + n, "libc.so")
    for lib in ("libgcc_s.so.1", "libstdc++.so.6"):
        for p in ("lib", "usr/lib"):
            f = os.path.join(a.root, p, lib)
            if os.path.exists(f) and not a.libc:
                with open(f, "rb") as h:
                    c.file("usr/lib/" + lib, h.read())
                break
    for d in a.libs:
        for f in sorted(os.listdir(d)):
            if ".so" in f:
                with open(os.path.join(d, f), "rb") as h:
                    c.file("usr/lib/" + f, h.read())
    lines = []
    for m in a.mod:
        path, _, params = m.partition(":")
        if path.startswith("/guest/"):
            guest = path[6:]
        else:
            guest = "/t/ko/" + os.path.basename(path)
            c.file(guest, strip_ko(path, a.strip))
        name = os.path.basename(path)
        lines.append('echo "@@INSMOD %s"; insmod %s %s; echo "@@RC %s=$?"' %
                     (name, guest, params, name))
    for f in a.add:
        host, _, guest = f.partition("=")
        c.add(host, guest or "/t/" + os.path.basename(host))
    lines += ["mdev -s 2>/dev/null",
              "for n in /sys/class/*/*/dev; do d=$(basename $(dirname $n)); "
              "[ -e /dev/$d ] || mknod /dev/$d c $(sed 's/:/ /' $n); done 2>/dev/null",
              "sh /t/_scen.sh", 'echo "@@RC scenario=$?"']
    if a.rmmod:
        for m in reversed(a.mod):
            n = os.path.basename(m.partition(":")[0]).replace(".ko", "")
            lines.append('rmmod %s; echo "@@RC rmmod-%s=$?"' % (n, n))
    c.file("t/_run.sh", ("\n".join(lines) + "\n").encode())
    c.file("t/_scen.sh", scen.encode())
    c.add(a.host, "t/host")
    c.file("init", (INIT % {"loglevel": a.loglevel}).encode())
    return c.done()


def run_one(a, name, scen):
    out = os.path.join(os.path.abspath(a.out), name)
    shutil.rmtree(out, ignore_errors=True)
    os.makedirs(os.path.join(out, "files"))
    work = tempfile.mkdtemp(prefix="sstar-", dir=a.tmp)
    res = {"name": name, "out": out}
    try:
        initrd = build_initrd(a, scen, work)
        res["initrd_bytes"] = len(initrd)
        ird = os.path.join(work, "initrd")
        with open(ird, "wb") as f:
            f.write(initrd)
        top = 0x20000000 + a.mem * 0x100000
        addr = 0x21800000 if a.boot == "flash" else 0x21000000
        args = ("console=ttyS0,115200 rootfstype=ramfs init=/init LX_MEM=0x%x "
                "mma_heap=mma_heap_name0,miu=0,sz=0x%x mma_memblock_remove=1 cma=2M %s" %
                (a.mem << 20, a.mma << 20, a.append))
        q = [a.qemu, "-display", "none", "-monitor", "none", "-nodefaults",
             "-serial", "file:" + os.path.join(out, "log"),
             "-semihosting-config", "enable=on,target=native,userspace=on",
             "-m", "%dM" % a.mem, "-no-reboot", "-d", "guest_errors"]
        mach = a.machine
        if a.sensor:
            mach += ",sensor=" + a.sensor
        if a.boot == "flash":
            with open(a.flash, "rb") as f:
                fl = bytearray(f.read())
            if a.kernel:
                with open(a.kernel, "rb") as f:
                    k = f.read()
                if k[:4] != b"\x27\x05\x19\x56":
                    k = load_kernel(a.kernel)
                if len(k) > 0x420000:
                    raise SystemExit("kernel does not fit the flash's kernel partition")
                fl[0x40000:0x40000 + len(k)] = k
            klen = (struct.unpack(">I", bytes(fl[0x4000C:0x40010]))[0] + 64 + 0xFFFF) & ~0xFFFF
            args += " initrd=0x%x,0x%x" % (addr, len(initrd))
            ioff, ilen = 0x500000, (len(initrd) + 0xFFFF) & ~0xFFFF
            if ioff + ilen > 0x1000000:
                raise SystemExit("%s: the initrd (%d bytes) does not fit a 16 MiB flash" %
                                 (name, len(initrd)))
            fl[ioff:] = initrd.ljust(0x1000000 - ioff, b"\xff")
            env_block(fl, 0x30000, 0x1000, args,
                      "sf probe 0;sf read 0x%x 0x%x 0x%x;sf read 0x23000000 0x40000 0x%x;"
                      "bootm 0x23000000" % (addr, ioff, ilen, klen))
            fp = os.path.join(work, "flash.bin")
            with open(fp, "wb") as f:
                f.write(fl)
            mach += ",flash-file=" + fp
        else:
            kp = os.path.join(work, "uImage")
            with open(kp, "wb") as f:
                f.write(load_kernel(a.kernel))
            q += ["-kernel", kp, "-device", "loader,file=%s,addr=0x%x,force-raw=on" % (ird, addr),
                  "-append", args + " initrd=0x%x,0x%x" % (addr, len(initrd))]
        if addr + len(initrd) > top - (a.mma << 20):
            print("warning: %s: initrd reaches the MMA heap" % name, file=sys.stderr)
        q += ["-M", mach] + a.qemu_arg
        banks = []
        for t in filter(None, ",".join(a.trace).split(",")):
            lo, _, hi = t.partition("-")
            banks += ["0x%x" % b for b in range(int(lo, 0), int(hi or lo, 0) + 1)]
        if banks:
            q += ["-global", "sstar-riu.trace=" + ",".join(banks)]
        if a.venc_dump:
            q += ["-global", "sstar-venc.dump=" + os.path.join(out, "files", "venc")]
        with open(os.path.join(out, "cmd"), "w") as f:
            f.write(" ".join(q) + "\n")
        t0 = time.time()
        with open(os.path.join(out, "qemu.log"), "wb") as ql:
            p = subprocess.Popen(q, cwd=os.path.join(out, "files"), stdout=ql, stderr=ql,
                                 stdin=subprocess.DEVNULL,
                                 preexec_fn=lambda: os.nice(10))
            try:
                dead = None
                while p.poll() is None:
                    time.sleep(0.3)
                    if time.time() - t0 > a.timeout:
                        res["timeout"] = True
                        break
                    if dead is None:
                        try:
                            with open(os.path.join(out, "log"), "rb") as f:
                                f.seek(0, 2)
                                f.seek(max(0, f.tell() - 4000))
                                if b"Kernel panic" in f.read():
                                    dead = time.time()
                        except OSError:
                            pass
                    elif time.time() - dead > 2:
                        break
            finally:
                if p.poll() is None:
                    p.send_signal(signal.SIGTERM)
                    try:
                        p.wait(5)
                    except subprocess.TimeoutExpired:
                        p.kill()
                        p.wait()
        res["seconds"] = round(time.time() - t0, 1)
        res["qemu_rc"] = p.returncode
    finally:
        shutil.rmtree(work, ignore_errors=True)
    parse(a, out, res)
    with open(os.path.join(out, "result.json"), "w") as f:
        json.dump(res, f, indent=1)
    return res


def parse(a, out, res):
    try:
        with open(os.path.join(out, "log"), "rb") as f:
            log = f.read().decode("latin-1").replace("\r", "")
    except OSError:
        log = ""
    res["finished"] = "@@END" in log
    res["rc"] = dict((m[0], int(m[1])) for m in re.findall(r"@@RC (\S+?)=(\d+)", log))
    res["counts"] = dict((m[0], m[1]) for m in re.findall(r"@@COUNT (\S+?)=(\S+)", log))
    lines = log.split("\n")
    res["oops"] = [x[:200] for x in lines if OOPS.search(x)][:20]
    body = log.split("@@BEGIN", 1)[-1].split("\n")
    err = [x[:200] for x in body if ERRS.search(x) and not x.startswith("@@")]
    if a.ignore:
        ig = re.compile(a.ignore)
        err = [x for x in err if not ig.search(x)]
    res["errors_total"] = len(err)
    seen = {}
    for x in err:
        k = re.sub(r"\d+", "N", x)
        if k not in seen:
            seen[k] = [x, 0]
        seen[k][1] += 1
    res["errors"] = ["%dx %s" % (n, x) for x, n in list(seen.values())[:12]]
    files = os.path.join(out, "files")
    res["files"] = dict((f, os.path.getsize(os.path.join(files, f)))
                        for f in sorted(os.listdir(files)))
    res["pass"] = bool(res["finished"] and not res["oops"] and
                       all(v == 0 for v in res["rc"].values()))


def main():
    p = argparse.ArgumentParser(description="Boot a small rootfs with a set of SigmaStar media "
                                "modules in QEMU, run scenarios, collect the results")
    p.add_argument("scenario", nargs="*", help="shell scripts run in the guest (one boot each)")
    p.add_argument("--sh", action="append", default=[], metavar="CMD",
                   help="a scenario given as a command line")
    p.add_argument("--preset", help="name of an entry in presets.json next to --conf")
    p.add_argument("--conf", default=os.environ.get("SSTAR_MEDIA_CONF"),
                   help="JSON with defaults and presets")
    p.add_argument("--machine", default=None)
    p.add_argument("--sensor", default=None)
    p.add_argument("--qemu", default=None)
    p.add_argument("--kernel", default=None, help="Image or uImage")
    p.add_argument("--boot", choices=("direct", "flash"), default=None)
    p.add_argument("--flash", default=None, help="flash image with IPL, U-Boot and kernel")
    p.add_argument("--root", default=None, help="directory with bin/busybox and lib/libc.so")
    p.add_argument("--libc", default=None, help="directory of a uClibc, instead of musl for all")
    p.add_argument("--host", default=None, help="the built host.c")
    p.add_argument("--strip", default=None)
    p.add_argument("--mod", action="append", metavar="KO[:PARAMS]")
    p.add_argument("--libs", action="append", metavar="DIR")
    p.add_argument("--add", action="append", metavar="FILE[=GUEST]")
    p.add_argument("--mem", type=int, default=None, help="MiB")
    p.add_argument("--mma", type=int, default=None, help="MiB")
    p.add_argument("--append", default="")
    p.add_argument("--qemu-arg", action="append", default=[])
    p.add_argument("--trace", action="append", default=[], metavar="BANK,BANK")
    p.add_argument("--venc-dump", action="store_true")
    p.add_argument("--rmmod", action="store_true")
    p.add_argument("--ignore", help="regex of error lines to leave out")
    p.add_argument("--loglevel", type=int, default=7)
    p.add_argument("--timeout", type=int, default=120)
    p.add_argument("--out", default="out")
    p.add_argument("--tmp", default=None)
    p.add_argument("-j", type=int, default=2)
    a = p.parse_args()

    conf = {}
    if a.conf:
        with open(a.conf) as f:
            conf = json.load(f)
    pre = {}
    if a.preset:
        if a.preset not in conf.get("presets", {}):
            p.error("no preset %s; there are: %s" %
                    (a.preset, " ".join(sorted(conf.get("presets", {})))))
        pre = conf["presets"][a.preset]
    dfl = dict(conf.get("defaults", {}))
    for k in ("machine", "sensor", "qemu", "kernel", "boot", "flash", "root", "libc", "host",
              "strip", "mem", "mma", "tmp", "ignore"):
        if getattr(a, k) is None:
            setattr(a, k, pre.get(k, dfl.get(k)))
    for k in ("mod", "libs", "add"):
        v = getattr(a, k)
        if v is None or k == "add":
            v = pre.get(k, dfl.get(k, [])) + (v or [])
        setattr(a, k, v)
    a.machine = a.machine or "ssc373"
    a.boot = a.boot or "direct"
    a.mem = a.mem or 64
    a.mma = a.mma or 22
    for k in ("qemu", "root", "host"):
        if not getattr(a, k):
            p.error("--%s is needed" % k)

    scen = []
    for s in a.scenario:
        with open(s) as f:
            scen.append((os.path.splitext(os.path.basename(s))[0], f.read()))
    for i, s in enumerate(a.sh):
        scen.append(("sh%d" % i if len(a.sh) > 1 else "sh", s + "\n"))
    if not scen:
        scen = [("load", "cat /proc/modules; ls /proc/mi_modules\n")]
    bad = 0
    with concurrent.futures.ThreadPoolExecutor(a.j) as ex:
        for r in ex.map(lambda s: run_one(a, *s), scen):
            bad += not r["pass"]
            print("%s %s: %ss%s%s rc=%s counts=%s" % (
                "PASS" if r["pass"] else "FAIL", r["name"], r.get("seconds"),
                " TIMEOUT" if r.get("timeout") else "",
                "" if r["finished"] else " NOT-FINISHED", r["rc"], r["counts"]))
            for x in r["oops"]:
                print("   OOPS", x)
            for x in r["errors"]:
                print("   err", x)
            if r["files"]:
                print("   files", r["files"])
            print("   log", os.path.join(r["out"], "log"))
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
