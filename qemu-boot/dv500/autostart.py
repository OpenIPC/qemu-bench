"""One volatile network record for the SIP-K585K5 automatic RAM image."""
import asyncio
import http.client
import json
import re
import secrets
from ipaddress import IPv4Address, IPv4Network
from urllib.parse import urlencode

from defib.recovery.fit import _until


def network_record(address, mask, gateway, dns, password):
    address, gateway, dns = map(IPv4Address, (address, gateway, dns))
    subnet = IPv4Network((str(address), str(mask)), strict=False)
    for ip in (address, gateway, dns):
        if ip.is_multicast or ip.is_unspecified or ip.is_loopback or ip.is_reserved:
            raise ValueError("Invalid address")
    if gateway not in subnet or len({gateway, address, subnet.network_address,
                                    subnet.broadcast_address}) != 4:
        raise ValueError("Check local addresses")
    if not re.fullmatch("[a-f0-9]{32}", password):
        raise ValueError("Expected temporary key")
    return f"NET {address} {subnet.netmask} {gateway} {dns} {password}\n".encode()


async def provision(link, prompt, out, network, case="ok"):
    # Call only after observing K585-AUTO-V1 and K585-RAM-READY on this link.
    password = secrets.token_hex(16)
    record = network_record(*network, password)
    if case == "offline":
        record = b"OFFLINE\n"
    if case == "invalid":
        record = b"NET incomplete\n"
    for start in range(0, len(record), 40):
        await link.write(record[start:start+40])
        await asyncio.sleep(.01)
    try:
        raw = await _until(link, prompt, 100)
    except Exception:
        raise RuntimeError("No console after provisioning") from None
    if password.encode() in raw:
        raise RuntimeError("Unexpected echo during provisioning")
    text = raw.decode(errors="replace").replace("\r", "")
    (out / "startup.log").write_text(text)
    print(text, flush=True)
    if case != "ok":
        expect = {"offline": "K585_OFFLINE", "invalid": "K585_AUTO_FAILED stage=provision",
                  "absent": "K585_AUTO_FAILED stage=cycle"}[case]
        if expect not in text or any(s in text for s in ("MPP_OK", "K585_NET_OK", "K585_AUTO_READY")):
            raise RuntimeError("Wrong failure path")
        return None
    flags = ["K585_AUTH_OK", "K585_REG sys_config", "CYCLE before STANDBY=1 XMSTA=1",
             "CYCLE active STANDBY=0 XMSTA=1", "CYCLE restored STANDBY=1 XMSTA=1",
             "CYCLE after ID=5902", "K585_I2C_OK cycle", "K585_PROBE imx585\n",
             "K585_I2C_OK ipcinfo", "K585_REG probed", "K585_REG mpp", "MPP_OK",
             "K585_NET_OK", "K585_REG majestic", "K585_I2C_OK majestic", "K585_AUTO_READY PID="]
    rest = text
    for flag in flags:
        _, found, rest = rest.partition(flag)
        if not found:
            raise RuntimeError(f"Missing startup evidence: {flag!r}")
    return password


def check_http(host, port, password, out):
    """Check that Live requires a session and that login serves the actual player."""
    results = []
    cookie = None

    def request(method, path, status, marker=None, body=None):
        nonlocal cookie
        conn = http.client.HTTPConnection(host, port, timeout=10)
        try:
            headers = {"Accept": "text/html", "Connection": "close"}
            if cookie:
                headers["Cookie"] = cookie
            if body is not None:
                headers["Content-Type"] = "application/x-www-form-urlencoded"
            conn.request(method, path, body=body, headers=headers)
            response = conn.getresponse()
            data = response.read()
            results.append([method, path, response.status, len(data)])
            if response.status != status or (marker and marker not in data):
                raise RuntimeError(f"WebUI check failed: {results[-1]}")
            if path == "/login":
                cookie = (response.getheader("Set-Cookie") or "").split(";")[0]
                if not cookie:
                    raise RuntimeError("Missing WebUI session")
        finally:
            conn.close()

    request("GET", "/login.html", 200, b'id="login"')
    request("GET", "/cgi-bin/live.cgi", 302)
    request("POST", "/login", 200, body=urlencode(dict(username="root", password=password)))
    request("GET", "/cgi-bin/live.cgi", 200, b"/a/preview-webrtc.js")
    request("GET", "/a/preview.js", 200, b"MajesticVideo")
    request("GET", "/a/preview-webrtc.js", 200, b"RTCPeerConnection")
    (out / "http.json").write_text(json.dumps(results, indent=2) + "\n")
    print("PASS: WebUI login, session, Live and player scripts", flush=True)


async def check_auth(host, port, out):
    """DESCRIBE without credentials must be challenged, even on a private LAN."""
    async with asyncio.timeout(6):
        reader, writer = await asyncio.open_connection(host, port)
        try:
            writer.write((f"DESCRIBE rtsp://{host}:{port}/stream=0 RTSP/1.0\r\n"
                          "CSeq: 1\r\nAccept: application/sdp\r\n\r\n").encode())
            await writer.drain()
            reply = await reader.readline()
            if not reply.startswith(b"RTSP/1.0 401 "):
                raise RuntimeError(f"Unexpected anonymous RTSP status {reply[:35]!r}")
            (out / "auth.log").write_text("Anonymous DESCRIBE 401\n")
        finally:
            writer.close()
            await writer.wait_closed()


async def exercise(link, prompt, out, args):
    import ethernet

    async def run(command, timeout=25):
        await link.write(command.encode("ascii") + b"\r")
        return (await _until(link, prompt, timeout)).decode(errors="replace").replace("\r", "")

    password = await provision(link, prompt, out, ("10.0.2.15", "255.255.255.0",
                                                  "10.0.2.2", "10.0.2.3"), args.autostart)
    if not password:
        reply = await run("! pidof majestic && ! test -d /sys/module/open_osal && "
                          "! grep -q '^ *eth0:.*[1-9]' /proc/net/dev && echo SAFE_''STOP")
        if "\nSAFE_STOP\n" not in reply:
            raise RuntimeError(f"Unsafe failure: {reply}")
        return
    await check_auth("127.0.0.1", args.rtsp_port, out)
    await asyncio.to_thread(check_http, "127.0.0.1", args.http_port, password, out)
    # First command after the FIT has already started both services.
    reply = await run('p=$(cat /run/k585/pid); t=$(cut -d " " -f22 /proc/$p/stat); '
                      '/sbin/k585-start; test $? = 2 && test "$(pidof majestic)" = "$p" && '
                      'test "$t" = "$(cut -d " " -f22 /proc/$p/stat)" && echo SAME_\'\'PID')
    if "K585_ALREADY_ATTEMPTED" not in reply or "\nSAME_PID\n" not in reply:
        raise RuntimeError("Autostart was not idempotent")
    await ethernet.measure(run, out, args.rtsp_port, password, args.duration)
