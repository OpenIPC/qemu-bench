"""Guest-side DV500 camera checks on the unmodified OpenIPC RAM bundle."""

import base64
import gzip
import hashlib
import json
import re
import subprocess
import time

from defib.recovery.fit import _until
from rtsp import capture, match_encoder, unpack


# SENSOR0, SENSOR1 and the I2C3, clock and reset pads, in that order.
# Initial values from a cold SIP-K585K5. The sensor itself is simulated.
K585_COLD = {0x11018440: 3, 0x11018460: 3, 0x179F0028: 0x1100,
             0x179F002C: 0x1100, 0x179F0040: 0x1100, 0x179F0044: 0x1100}
K585_READY = {0x11018440: 0x8010, 0x11018460: 3, 0x179F0028: 0x1742,
              0x179F002C: 0x1732, 0x179F0040: 0x1501, 0x179F0044: 0x1571}


async def check_board(run, out, snapshots, stage):
    addresses = " ".join(f"0x{addr:08X}" for addr in K585_COLD)
    reply = await run(f"for a in {addresses}; do v=$(devmem $a 32) || break; "
                      f"echo {stage} $a $v; done")
    values = {int(a, 16): int(v, 16) for a, v in
              re.findall(rf"^{stage} (0x\w+) (0x\w+)$", reply, re.MULTILINE)}
    snapshots[stage] = {f"0x{a:08X}": f"0x{v:04X}" for a, v in values.items()}
    (out / "board.json").write_text(json.dumps(snapshots, indent=2) + "\n")
    expected = K585_COLD if stage in ("cold", "probed") else K585_READY
    for addr, value in expected.items():
        # Some Majestic builds enable the unused SENSOR1 clock at startup.
        # Record it separately from the hardware module's configuration.
        if stage == "majestic" and addr == 0x11018460 and addr in values:
            continue
        if values.get(addr) != value:
            raise RuntimeError(f"{stage}: expected {addr:#x}={value:#x}, see board.json")


async def upload_ipctool(link, prompt, binary):
    # The small RAM image has ipcinfo and a downloader named ipctool.
    # Transfer the locally built full CLI over the console, with no NIC.
    # Keep one canonical tty line in flight at a time (N_TTY_BUF_SIZE).
    encoded = base64.b64encode(gzip.compress(binary, mtime=0))
    await link.write(
        b"stty -echo && { echo RX_''READY; while read -r line; do "
        b'[ "$line" = . ] && break; echo "$line" >>/tmp/cli.b64; echo NEXT; '
        b"done; stty echo; }\r")
    await _until(link, b"RX_READY", 5)
    for pos in range(0, len(encoded), 1536):
        await link.write(encoded[pos:pos + 1536] + b"\n")
        await _until(link, b"NEXT", 5)
    await link.write(b".\n")
    await _until(link, prompt, 5)


async def exercise(link, prompt, cli, out, *, port=None, seconds=None, serve=False,
                   sip_k585k5=False):
    async def run(command, timeout=20):
        await link.write(command.encode("ascii") + b"\r")
        return (await _until(link, prompt, timeout)).decode(errors="replace").replace("\r", "")

    # Keep PM's periodic printk out of the proc tables and UART data.
    await run("dmesg -n 1")
    if port:
        import ethernet
        password = await ethernet.configure(link, prompt, run)
    profile = "sys_config sensors=sns0=imx585,sns1=imx585 board=dmeb_qfn ir_auto=0"
    if sip_k585k5:
        profile = "sys_config board=sip-k585k5 sensors=sns0=imx585 ir_auto=0"
        snapshots = {"profile": profile, "synthetic_reset": True}
        await check_board(run, out, snapshots, "cold")
    if cli:
        binary = cli.read_bytes()
        await upload_ipctool(link, prompt, binary)
        reply = await run("base64 -d /tmp/cli.b64 | gzip -dc >/tmp/ipctool && "
                          "chmod 755 /tmp/ipctool && sha256sum /tmp/ipctool")
        if hashlib.sha256(binary).hexdigest() + "  /tmp/ipctool" not in reply:
            raise RuntimeError(f"Bad UART transfer: {reply}")
        reply = await run("/tmp/ipctool --sensor-name")
        if not re.search(r"(?im)^imx585_i2c$", reply):
            raise RuntimeError(f"ipctool probe failed: {reply}")
    reply = await run("ipcinfo --chip-name; ipcinfo --short-sensor")
    if not re.search(r"(?im)^hi3519dv500\nimx585$", reply):
        raise RuntimeError(f"ipcinfo probe failed: {reply}")
    if sip_k585k5:
        await check_board(run, out, snapshots, "probed")

    # Explicit module list, no flash/environment helpers in RAM mode.
    for module in (
        profile,
        "osal",
        "mmz anony=1 mmz_allocator=ot mmz=anonymous,0,0x58000000,640M mem_process_isolation=0",
        "base", "vb", "vca", "sys", "rgn", "vpp", "vgs", "vpss", "vi", "isp",
        "chnl", "rc", "venc", "venc_svr", "h264e", "h265e", "jpege",
        "sensor_i2c", "mipi_rx", "pm",
    ):
        reply = await run(f"modprobe open_{module} && echo MPP_''OK")
        if "\nMPP_OK\n" not in reply:
            raise RuntimeError(f"Cannot load {module}: {reply}")
        if sip_k585k5 and module == profile:
            reply = await run('p=/sys/module/open_sys_config/parameters; '
                              'test "$(cat $p/board)" = sip-k585k5 && '
                              'test "$(cat $p/sensors)" = sns0=imx585 && '
                              'test "$(cat $p/ir_auto)" = 0 && '
                              "dmesg | grep -F 'sip-k585k5: IMX585 SENSOR0 I2C3 MIPI RX0 ready' "
                              "&& echo PROFILE_''OK")
            if "\nPROFILE_OK\n" not in reply:
                raise RuntimeError(f"Wrong sys_config profile: {reply}")
            await check_board(run, out, snapshots, "sys_config")

    if sip_k585k5:
        await check_board(run, out, snapshots, "mpp")
    await run("ifconfig lo up; mkdir -p /var/www; SENSOR=$(ipcinfo --short-sensor); "
              "export SENSOR; majestic -s >/tmp/maj.log 2>&1 & m=$!")
    deadline = time.monotonic() + 60
    while time.monotonic() < deadline:
        reply = await run('kill -0 "$m" && grep -q "RTSP server started" /tmp/maj.log '
                          "&& echo RTSP_''READY || sleep 1")
        if "\nRTSP_READY\n" in reply:
            break
    else:
        raise RuntimeError("Majestic startup failed: " + await run("tail -40 /tmp/maj.log"))
    if sip_k585k5:
        await check_board(run, out, snapshots, "majestic")
    if serve:
        await ethernet.serve(run, out, port, password)
        return
    if port:
        await ethernet.measure(run, out, port, password, seconds)
    else:
        await capture(run, out)
    await run("cat /tmp/maj.log; cat /proc/umap/mipi_rx")
    await run("cat /proc/umap/vi /proc/umap/isp /proc/umap/vpss /proc/umap/venc", 40)
    await run('cat /proc/interrupts; kill -0 "$m" && echo CAMERA_\'\'ALIVE')


def verify_camera(out, cli, *, external=False, autostart=False, fps=25):
    """Correlate the real driver's transactions, MPP state, RTSP and HEVC."""
    uart = (out / "uart.bin").read_bytes().split(b"CHECK_OK\r\n")[-1]
    uart = uart.decode(errors="replace").replace("\r", "")
    events = (out / "qemu.log").read_text()

    def match(pattern, source=uart):
        result = re.search(pattern, source, re.MULTILINE)
        if not result:
            raise RuntimeError(f"Missing camera evidence: {pattern}")
        return result

    if autostart:
        startup = (out / "startup.log").read_text()
        match(r"^K585_PROBE imx585$", startup)
        match(r"^K585_AUTO_READY PID=\d+$", startup)
    else:
        match(r"^hi3519dv500\nimx585$")
    if cli:
        match(r"(?i)^imx585_i2c$")
    match(r"^imx585: R 5a1d 59\nimx585: R 5a1e 02$", events)
    writes = re.findall(r"^imx585: W (\w+) (\w+)$", events, re.MULTILINE)
    if autostart:
        if writes[:2] != [("3000", "00"), ("3000", "01")]:
            raise RuntimeError("Missing standby cycle")
        writes = writes[2:]
    regs = {}
    for index, (address, value) in enumerate(writes, 1):
        regs[int(address, 16)] = int(value, 16)
        if address == "3002" and value == "00":
            break
    else:
        raise RuntimeError("IMX585 did not leave master stop")
    if fps not in (25, 30):
        raise ValueError(f"Unknown IMX585 startup rate {fps}")
    vmax = 67500 // fps
    period = 1_000_000_000 // fps
    expected = {0x3000: 0, 0x3014: 1, 0x3015: 4, 0x3040: 3,
                0x302c: 0x4c, 0x302d: 4, 0x3028: vmax & 255, 0x3029: vmax >> 8, 0x302a: 0}
    if not expected.items() <= regs.items():
        raise RuntimeError("Wrong sensor mode at XMSTA release")
    match(rf"^dv500: VC0 frame=26 period_ns={period} ", events)
    if not any(addr in ("3050", "306c") for addr, _ in writes[index:]):
        raise RuntimeError("No shutter or gain updates after XMSTA")

    if external:
        match(r"RTSP PLAY .* from 10\.0\.2\.2:")
    else:
        match(r"^RTSP/1\.0 200 OK$")
        match(r"^a=rtpmap:\d+ H265/90000$")
        match(rf"^a=framerate:{fps}$")
    for line in (r"sensor g_sns_imx585_obj", rf"dev \[3840x2160\]@0x0 {fps}fps, RGGB",
                 rf"h265 3840x2160@{fps}fps 20000kbit {2 * fps}gop", r"HiSilicon SDK started",
                 r"RTSP server started on port 554", r"^CAMERA_ALIVE$",
                 r"mipi +X1 +raw12 +none +0 +20 +3840 +2160",
                 r"^ +0 +0, +1, +2, +3, +-1, +-1, +-1, +-1",
                 r"mipi detect info.*\n.*\n +0 +0 +3840 +2160",
                 r"^ +0 +0 +3840 +2160 +3840 +2160 +0 +0 +0 +rggb",
                 rf"hmax_times +vmax.*\n.* +14814 +{vmax}\b"):
        match(line)
    if re.search(r"Timeout from venc|Kernel panic|Oops:|nobody cared", uart):
        raise RuntimeError("Video timeout or guest failure, see uart.bin")
    vi = match(r"^ +0 +Y +Y +3840 +2160 +(\d+) ")
    isp = match(r"vi_pipe +int_cnt .*\n +0 +(\d+) ")
    vpss = match(r"^ +0 +0 +Y +3840 +2160 +YVU-SP420 +LINEAR +SDR8 +NONE +(\d+) +(\d+)")
    venc = match(r"^ +0 +3840 +2160 +H265 +y +(\d+) ")
    counters = dict(vi_interrupts=int(vi[1]), isp_interrupts=int(isp[1]),
                    vpss_sent=int(vpss[1]), venc_sequence=int(venc[1]))
    for name in ("VICAP_0_0", "VIPROC_0", "VPSS", "VEDU_0"):
        irq = match(r"^ *\d+: +(\d+) +(\d+) +GICv3 +\d+ +Level +" + name + "$")
        counters[name] = int(irq[1]) + int(irq[2])
    if min(counters.values()) < 2:
        raise RuntimeError(f"Camera pipeline stalled: {counters}")

    pts = match(r"first_frame_pts +cur_frame_pts +time_cost.*\n +0 +(\d+) +(\d+)")
    if not 0 < int(pts[1]) < int(pts[2]):
        raise RuntimeError("VENC presentation time failed to advance")
    video, rtp = unpack((out / "rtsp.bin").read_bytes(), fps=fps)
    (out / "rtsp.h265").write_bytes(video)
    stream = decode(out / "rtsp.h265", fps=fps)
    if int(stream["nb_read_frames"]) != rtp["timestamps"]:
        raise RuntimeError("Decoded frames do not match distinct RTP timestamps")
    match_info = match_encoder(video, (out / "vedu-0.h265").read_bytes())
    return dict(ipcinfo="imx585", ipctool="imx585_i2c" if cli else None,
                writes_through_xmsta=index, requested_fps=fps, sensor_period_ns=period,
                vpss_reported_fps=int(vpss[2]), counters=counters, stream=stream,
                rtp=rtp, encoder=decode(out / "vedu-0.h265", fps=fps),
                encoder_match=match_info)


def decode(video, *, fps=25, width=3840, height=2160):
    probe = subprocess.run(
        ["ffprobe", "-v", "error", "-threads", "6", "-count_frames",
         "-show_entries", "stream=codec_name,width,height,r_frame_rate,nb_read_frames",
         "-of", "json", str(video)], capture_output=True, check=True, timeout=600)
    stream, = json.loads(probe.stdout)["streams"]
    if (probe.stderr or stream["codec_name"] != "hevc" or stream["width"] != width or
            stream["height"] != height or stream["r_frame_rate"] != f"{fps}/1" or
            int(stream["nb_read_frames"]) < 2):
        raise RuntimeError(f"Invalid {video.name}: {stream}, {probe.stderr!r}")
    stream["sha256"] = hashlib.sha256(video.read_bytes()).hexdigest()
    return stream
