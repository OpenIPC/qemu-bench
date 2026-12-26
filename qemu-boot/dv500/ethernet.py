"""Private host forwarding and RTSP/TCP measurements for the DV500 RAM guest."""
import asyncio
import base64
import csv
import json
import math
import os
import re
import secrets
import statistics
import struct
import time

from defib.recovery.fit import _until


def backend(port):
    # No TAP, outgoing guest connections or wildcard listener.
    return ("user,model=hisi-gmac,restrict=on,ipv6=off,"
            f"hostfwd=tcp:127.0.0.1:{port}-10.0.2.15:554")


async def configure(link, prompt, run):
    # This initramfs has an unclaimed account. Provision only its volatile
    # shadow file. Keep the random password out of the UART log and argv.
    password = secrets.token_urlsafe(24)
    await link.write(b"stty -echo && { echo KEY_''READY; read -r pw; "
                     b'echo "root:$pw" | chpasswd && echo KEY_\'\'OK; unset pw; stty echo; }\r')
    await _until(link, b"KEY_READY", 5)
    await link.write(password.encode() + b"\n")
    if b"\nKEY_OK\r\n" not in await _until(link, prompt, 15):
        raise RuntimeError("Could not provision the RAM guest")
    reply = await run("ifconfig eth0 10.0.2.15 netmask 255.255.255.0 up && echo ETH_''UP")
    if "\nETH_UP\n" not in reply:
        raise RuntimeError("GMAC did not come up")
    for _ in range(10):
        reply = await run("cat /sys/class/net/eth0/carrier")
        if "\n1\n" in reply:
            break
        await asyncio.sleep(.5)
    else:
        raise RuntimeError("No eth0 carrier")
    await run("ifconfig eth0; cat /sys/class/net/eth0/speed /sys/class/net/eth0/duplex")
    return password


async def serve(run, out, port, password):
    url = out / "rtsp.url"
    stop = out / "stop"
    fd = os.open(url, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
    try:
        with os.fdopen(fd, "w") as f:
            f.write(f"rtsp://root:{password}@127.0.0.1:{port}/stream=0\n")
        print(f"RTSP ready on 127.0.0.1:{port} (TCP). Private URL in {url}", flush=True)
        print(f"Stop with Ctrl-C or touch {stop}", flush=True)
        while not stop.exists():
            await asyncio.sleep(2)
            if "\nALIVE\n" not in await run('kill -0 "$m" && echo ALI\'\'VE'):
                raise RuntimeError("Majestic exited")
    finally:
        url.unlink(missing_ok=True)


async def counters(run):
    reply = await run("cat /proc/net/dev; grep '10290000.ethernet' /proc/interrupts")
    eth = re.search(r"^\s*eth0: *(.*)$", reply, re.MULTILINE)
    irq = re.search(r"^ *\d+: +(\d+) +(\d+) +GICv3 +86 +Level +10290000\.ethernet",
                    reply, re.MULTILINE)
    if not eth or not irq:
        raise RuntimeError("Missing eth0 statistics or GMAC SPI 54")
    values = list(map(int, eth[1].split()))
    result = {"irq": int(irq[1]) + int(irq[2])}
    for base, prefix in ((0, "rx"), (8, "tx")):
        for index, field in enumerate(("bytes", "packets", "errors", "dropped")):
            result[f"{prefix}_{field}"] = values[base + index]
    return result


def summarize(rows, seconds):
    """Report timestamps on the host's monotonic clock and the RTP clock."""
    if len(rows) < 2:
        raise RuntimeError("Too few video frames")
    elapsed = rows[-1][0] - rows[0][0]
    if elapsed < (seconds - 1) * 10**9:
        raise RuntimeError("Short RTSP stream")
    arrival = [(b[0] - a[0]) / 1e6 for a, b in zip(rows, rows[1:])]
    ticks = [(b[1] - a[1]) % 2**32 for a, b in zip(rows, rows[1:])]
    if min(ticks) == 0 or max(ticks) >= 2**31:
        raise RuntimeError("Non-monotonic RTP timestamps")

    def distribution(intervals):
        ordered = sorted(intervals)
        return dict(median_ms=round(statistics.median(ordered), 3),
                    p95_ms=round(ordered[math.ceil(.95 * len(ordered)) - 1], 3),
                    p99_ms=round(ordered[math.ceil(.99 * len(ordered)) - 1], 3),
                    max_ms=round(ordered[-1], 3),
                    over_80ms=sum(x > 80 for x in ordered),
                    over_200ms=sum(x > 200 for x in ordered))

    return dict(duration_s=seconds, frames=len(rows), span_s=round(elapsed / 1e9, 3),
                host_fps=round((len(rows) - 1) * 1e9 / elapsed, 3),
                arrival=distribution(arrival), rtp=distribution([x / 90 for x in ticks]))


async def pull(reader, writer, port, password, seconds, out, *, host="127.0.0.1"):
    """Record the server direction only. Never log the Authorization header."""
    url = f"rtsp://{host}:{port}/stream=0"
    auth = base64.b64encode(f"root:{password}".encode()).decode()

    async def request(method, cseq, extra, suffix=""):
        writer.write((f"{method} {url}{suffix} RTSP/1.0\r\nCSeq: {cseq}\r\n"
                      f"Authorization: Basic {auth}\r\n{extra}\r\n\r\n").encode())
        await writer.drain()

    async def response(cseq, first=b""):
        head = first + await reader.readuntil(b"\r\n\r\n")
        if not head.startswith(b"RTSP/1.0 200 OK\r\n") or (
                f"CSeq: {cseq}".encode() not in head.split(b"\r\n")):
            raise RuntimeError(f"RTSP request {cseq} failed: {head.splitlines()[0]!r}")
        length = re.search(rb"Content-Length: (\d+)", head)
        body = await reader.readexactly(int(length[1])) if length else b""
        capture.write(head + body)
        return head

    rows = []
    marked = False
    with (out / "rtsp.bin").open("wb") as capture:
        await request("DESCRIBE", 1, "Accept: application/sdp")
        await response(1)
        await request("SETUP", 2, "Transport: RTP/AVP/TCP;unicast;interleaved=0-1", "/video")
        setup = await response(2)
        sid = re.search(rb"\r\nSession: ([^;\r\n]+)", setup)
        if not sid or b"interleaved=0-1" not in setup:
            raise RuntimeError("Majestic did not accept interleaved video")
        session = "Session: " + sid[1].decode("ascii")
        await request("PLAY", 3, session)
        await response(3)
        print(f"Receiving {url} for {seconds}s over TCP", flush=True)
        deadline = None
        # The B040 profile advertises a 60-second lease. Keep one request
        # outstanding at most and check its reply in the interleaved stream.
        keepalive = time.monotonic_ns() + 25 * 10**9
        cseq = 3
        pending = None
        while True:
            first = await asyncio.wait_for(reader.readexactly(1), 5)
            if first != b"$":
                if not pending:
                    raise RuntimeError("Unexpected response during PLAY")
                await response(cseq, first)
                if pending == "TEARDOWN":
                    break
                pending = None
                continue
            prefix = await reader.readexactly(3)
            channel, size = struct.unpack(">BH", prefix)
            packet = await reader.readexactly(size)
            now = time.monotonic_ns()
            capture.write(first + prefix + packet)
            if channel == 0:
                seq, stamp = struct.unpack_from(">HI", packet, 2)
                if not rows or marked or rows[-1][1] != stamp:
                    rows.append([now, stamp, seq, 0, 0])
                marked = bool(packet[1] & 128)
                rows[-1][3] += 1
                rows[-1][4] += size - 12
                if deadline is None:
                    deadline = now + seconds * 10**9
                # Finish on a frame boundary. Verify every FU and sequence
                # number afterwards with the same reader as guest loopback.
                if not pending and marked and now >= min(keepalive, deadline):
                    pending = "TEARDOWN" if now >= deadline else "OPTIONS"
                    cseq += 1
                    await request(pending, cseq, session)
                    keepalive = now + 25 * 10**9
    with (out / "timing.csv").open("w") as f:
        csvout = csv.writer(f, lineterminator="\n")
        csvout.writerow(["host_ns", "rtp_90khz", "first_seq", "packets", "payload_bytes"])
        csvout.writerows(rows)
    return dict(summarize(rows, seconds), keepalives=cseq - 4)


async def measure(run, out, port, password, seconds):
    before = await counters(run)
    reader, writer = await asyncio.wait_for(asyncio.open_connection("127.0.0.1", port), 5)
    try:
        summary = await asyncio.wait_for(pull(reader, writer, port, password, seconds, out),
                                         seconds + 20)
    finally:
        writer.close()
        await writer.wait_closed()
    after = await counters(run)
    delta = {key: value - before[key] for key, value in after.items()}
    summary.update(port=port, eth0=delta)
    (out / "ethernet.json").write_text(json.dumps(summary, indent=2) + "\n")
    if any(delta[key] <= 0 for key in ("rx_packets", "tx_packets", "irq")):
        raise RuntimeError(f"Inactive GMAC: {delta}")
    if any(value for key, value in delta.items() if key.endswith(("errors", "dropped"))):
        raise RuntimeError(f"GMAC errors or drops: {delta}")
