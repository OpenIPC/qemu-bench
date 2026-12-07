#!/usr/bin/env python3
"""A scripted shell session on a SigmaStar board booted from a full flash image.

    SSTAR_SHELL_PASSWORD=... sstar-shell.py --image full.bin [options] STEP [STEP ...]

Boots a copy of the image (the image itself is never written), logs in as
root and runs the steps in order, printing what each one shows. Meant for an
image dumped from a camera that has been set up already: OpenIPC's first
login asks its owner to accept the streamer's licence, which this does not
type for anyone. Root's password comes from SSTAR_SHELL_PASSWORD, or is asked
for without echo; it is never taken on the command line.

Steps:
  sh:CMD        run CMD in the guest shell and print its output
  detach:CMD    run CMD detached and wait for the next login (for a command
                that reboots the board itself, as sysupgrade does)
  reboot        reboot and wait for the next login
  altboot       reboot, stop U-Boot and `run altbootcmd`: the boot U-Boot
                makes past its boot limit (FAILSAFE on OpenIPC), whether or
                not its boot counter works under QEMU; wait for its login
  boot          print what this boot's kernel said: the build, `Memory:`,
                the command line's mma_heap and failsafe words, and any
                "mma heap" lines

Options:
  --machine M   QEMU machine (default ssc378de)
  --sensor S    sensor= of the machine (default imx415)
  --mem MB      -m (default 128)
  --serve DIR   serve DIR over HTTP to the guest, at http://10.0.2.100:8000/
                (curl -s http://10.0.2.100:8000/file | sh)
  --open-net    give the guest the host's network; otherwise it has none,
                but for the served directory -- a camera's own firmware is
                not let out
  --work DIR    the root under which each run gets a directory of its own,
                0700, holding the flash copy and console.log (default
                ./sstar-shell-work); the run's directory is printed
  --qemu PATH   qemu-system-arm (default qemu-src/build's; or QEMU)

What the board is busy with right after boot can swallow typed input: the
login is retried from its prompt and a command that does not start within
20 s gets its Enter again. Before a reboot or a detached command the
streamer is stopped and waited for (docs/sigmastar.md: stopping it can hang
the shutdown under QEMU).
"""
import argparse
import contextlib
import functools
import getpass
import http.server
import os
import re
import shlex
import sys
import tempfile
import threading
import time

import pexpect

HERE = os.path.dirname(os.path.abspath(__file__))
QEMU = os.path.join(HERE, "..", "qemu-src", "build", "qemu-system-arm")
SERVE_ADDR, SERVE_PORT = "10.0.2.100", 8000

ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
ap.add_argument("--image", required=True)
ap.add_argument("--machine", default="ssc378de")
ap.add_argument("--sensor", default="imx415")
ap.add_argument("--mem", type=int, default=128)
ap.add_argument("--serve")
ap.add_argument("--open-net", action="store_true")
ap.add_argument("--work", default="sstar-shell-work")
ap.add_argument("--qemu", default=os.environ.get("QEMU", QEMU))
ap.add_argument("steps", nargs="+")
args = ap.parse_args()
password = os.environ.get("SSTAR_SHELL_PASSWORD") or getpass.getpass("root password: ")


def private_file(path):
    """A new file only this user can read, created before anything is in it."""
    return os.fdopen(os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "wb")


with contextlib.ExitStack() as stack:
    os.makedirs(args.work, exist_ok=True)
    run_dir = tempfile.mkdtemp(prefix="run-", dir=args.work)  # 0700, this run's alone
    print(f"run directory: {run_dir}")
    img = os.path.join(run_dir, "flash.bin")
    with open(args.image, "rb") as src, private_file(img) as dst:
        while chunk := src.read(1 << 20):
            dst.write(chunk)
    logpath = os.path.join(run_dir, "console.log")
    log = stack.enter_context(open(os.open(logpath, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600),
                                   "w", errors="replace"))

    nic = "user" if args.open_net else "user,restrict=on"
    if args.serve:
        # bound here, before QEMU, so a port in use stops the run instead of
        # the guest fetching from whatever else listens there
        class Quiet(http.server.SimpleHTTPRequestHandler):
            def log_message(self, *a):
                pass
        handler = functools.partial(Quiet, directory=args.serve)
        httpd = http.server.ThreadingHTTPServer(("127.0.0.1", 0), handler)
        stack.callback(httpd.server_close)
        stack.callback(httpd.shutdown)
        threading.Thread(target=httpd.serve_forever, daemon=True).start()
        nic += f",guestfwd=tcp:{SERVE_ADDR}:{SERVE_PORT}-tcp:127.0.0.1:{httpd.server_address[1]}"

    qargs = ["-M", f"{args.machine},flash-file={img},sensor={args.sensor}", "-m", str(args.mem),
             "-nographic", "-serial", "mon:stdio", "-nic", nic]
    p = pexpect.spawn(args.qemu, qargs, encoding="utf-8", codec_errors="replace", timeout=300)
    stack.callback(lambda: p.terminate(force=True))
    p.logfile_read = log
    boot_from = 0

    def text():
        log.flush()
        return open(logpath, errors="replace").read()

    def login():
        if p.expect([r"login: ", r"Kernel panic", pexpect.TIMEOUT], timeout=900):
            print("!! no login prompt")
            return False
        for _ in range(4):
            time.sleep(2)
            p.sendline("root")
            i = p.expect([r"[Pp]assword: ", r"# $", r"login: ", pexpect.TIMEOUT], timeout=30)
            if i == 1:
                break
            if i == 0:
                time.sleep(1)
                p.sendline(password)
                i = p.expect([r"# $", r"login: ", r"incorrect|timed out", pexpect.TIMEOUT],
                             timeout=60)
                if i == 0:
                    break
                if i in (2, 3):
                    p.expect([r"login: ", pexpect.TIMEOUT], timeout=90)
        else:
            print("!! login refused")
            return False
        p.sendline("")
        p.expect(r"# $", timeout=30)
        return True

    def run(c, timeout=600):
        # eval of one quoted word: a comment or a quote in the command stays
        # inside it, and the markers outside
        p.sendline(f"echo @@B; eval {shlex.quote(c)} 2>&1; echo @@E$?")
        for _ in range(4):
            if p.expect([r"@@B\r*\n", pexpect.TIMEOUT], timeout=20) == 0:
                break
            p.send("\r")
        else:
            raise RuntimeError("the command never started")
        p.expect(r"@@E(\d+)\r*\n", timeout=timeout)
        return p.before.strip(), int(p.match.group(1))

    def quiesce():
        run("killall majestic 2>/dev/null; for i in 1 2 3 4 5 6 7 8 9 10; do "
            "pidof majestic >/dev/null || break; sleep 1; done; killall -9 majestic 2>/dev/null; true",
            timeout=60)

    def next_boot():
        global boot_from
        boot_from = len(text())
        return login()

    def boot_facts():
        t = text()[boot_from:]
        cl = re.search(r"Kernel command line: ([^\r\n]*)", t)
        mem = re.search(r"Memory: (\S+)", t)
        ver = re.search(r"Linux version (\S+) \((\S+?)@", t)
        print(f"   kernel {ver.group(1) + ' by ' + ver.group(2) if ver else '?'}; "
              f"Memory {mem.group(1) if mem else '?'}")
        if cl:
            words = [w for w in cl.group(1).split() if w.startswith(("mma_heap", "failsafe"))]
            print("   " + " ".join(words))
        for line in re.findall(r"mma heap[^\r\n]*", t):
            print("   " + line)
        if "entering FAILSAFE" in t:
            print("   (FAILSAFE boot)")
        if "setenv - set environment" in t:
            print("   !! U-Boot refused a setenv")

    if not login():
        sys.exit(1)
    for s in args.steps:
        print(f"== {s}")
        if s.startswith("sh:"):
            out, rc = run(s[3:])
            print(out)
            if rc:
                print(f"   (exit {rc})")
        elif s.startswith("detach:"):
            quiesce()
            p.sendline(f"setsid sh -c {shlex.quote(s[7:])} </dev/null >/dev/null 2>&1 &")
            if not next_boot():
                sys.exit(1)
        elif s == "reboot":
            quiesce()
            p.sendline("reboot")
            if not next_boot():
                sys.exit(1)
        elif s == "altboot":
            quiesce()
            p.sendline("reboot")
            p.expect(r"Hit Ctrl-C to stop autoboot|[Hh]it any key", timeout=240)
            p.send("\x03\x03")
            p.expect(r"# ?$", timeout=30)
            p.sendline("run altbootcmd")
            if not next_boot():
                sys.exit(1)
        elif s == "boot":
            boot_facts()
        else:
            sys.exit(f"unknown step {s}")
