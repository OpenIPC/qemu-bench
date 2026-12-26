"""Guest loopback capture and shared Majestic RTSP/TCP validation."""

import base64
import gzip
import hashlib
import re
import statistics
import struct


async def capture(run, out):
    # Keep one connection open for all four RTSP requests. Use the actual
    # Session header, including the valid session id "0".
    await run("mkfifo /tmp/cmd; exec 3<>/tmp/cmd; U=rtsp://127.0.0.1/stream=0; "
              "timeout 30 nc 127.0.0.1 554 </tmp/cmd >/tmp/rtsp & n=$!")
    await run(r"""printf 'DESCRIBE %s RTSP/1.0\r\nCSeq: 1\r\nAccept: application/sdp\r\n\r\n' "$U" >&3; sleep 1; cat /tmp/rtsp""")
    await run(r"""printf 'SETUP %s/video RTSP/1.0\r\nCSeq: 2\r\nTransport: RTP/AVP/TCP;unicast;interleaved=0-1\r\n\r\n' "$U" >&3; sleep 1""")
    await run(r"""session=$(awk '/^Session:/{print $2}' /tmp/rtsp | cut -d';' -f1 | tr -d '\r'); """
              r"""printf 'PLAY %s RTSP/1.0\r\nCSeq: 3\r\nSession: %s\r\n\r\n' "$U" "$session" >&3; sleep 4""")
    await run(r"""printf 'TEARDOWN %s RTSP/1.0\r\nCSeq: 4\r\nSession: %s\r\n\r\n' "$U" "$session" >&3; sleep 1; kill "$n" 2>/dev/null; exec 3>&-""")
    reply = await run("sha256sum /tmp/rtsp; gzip -1 /tmp/rtsp; wc -c /tmp/rtsp.gz")
    size = re.search(r"^ *(\d+) /tmp/rtsp.gz$", reply, re.MULTILINE)
    if not size or not 1 <= int(size[1]) <= 8 * 1024 * 1024:
        raise RuntimeError(f"Bad RTSP capture size: {reply}")

    # Keep below defib's UART reply limit even with base64 and CRLF.
    packed = bytearray()
    for block in range((int(size[1]) + 98303) // 98304):
        part = await run(f"echo DATA_''BEGIN; dd if=/tmp/rtsp.gz bs=98304 skip={block} "
                         "count=1 2>/dev/null | base64; echo DATA_''END", 60)
        payload = part.split("\nDATA_BEGIN\n", 1)[1].split("\nDATA_END", 1)[0]
        packed.extend(base64.b64decode(payload.replace("\n", ""), validate=True))
    data = gzip.decompress(packed)
    if hashlib.sha256(data).hexdigest() + "  /tmp/rtsp" not in reply:
        raise RuntimeError("RTSP capture transfer failed")
    (out / "rtsp.bin").write_bytes(data)


def unpack(data, *, fps=25):
    """Extract Annex B from Majestic's interleaved HEVC single NALs and FUs."""
    start = 0
    for request in range(1, 4):
        header, delimiter, _ = data[start:].partition(b"\r\n\r\n")
        if (not delimiter or not header.startswith(b"RTSP/1.0 200 OK\r\n") or
                f"CSeq: {request}".encode() not in header.split(b"\r\n")):
            raise RuntimeError(f"RTSP request {request} failed")
        start += len(header) + 4
        if request == 1:
            field = re.search(rb"Content-Length: (\d+)", header)
            if not field:
                raise RuntimeError("Missing SDP length")
            length = int(field[1])
            sdp = data[start:start + length]
            codec = re.search(rb"a=rtpmap:(\d+) H265/90000", sdp)
            if not codec or f"a=framerate:{fps}".encode() not in sdp.split(b"\r\n"):
                raise RuntimeError(f"Expected {fps} fps HEVC in SDP")
            payload_type = int(codec[1])
            start += length
    video = bytearray()
    last_seq = None
    packets = 0
    timestamps = []
    fragment = False
    marked = False
    cseq = 4
    while True:
        if data.startswith(b"RTSP/", start):
            end = data.find(b"\r\n\r\n", start)
            if end < 0:
                raise RuntimeError("Short RTSP response")
            header = data[start:end].split(b"\r\n")
            if header[0] != b"RTSP/1.0 200 OK" or f"CSeq: {cseq}".encode() not in header:
                raise RuntimeError(f"RTSP request {cseq} failed")
            start = end + 4
            if not any(line.startswith(b"Public:") for line in header):
                break  # TEARDOWN, not an OPTIONS keepalive
            cseq += 1
            continue
        if not data.startswith(b"$", start):
            raise RuntimeError("Incomplete RTSP session")
        if len(data) - start < 4:
            raise RuntimeError("Short interleaved header")
        _, channel, size = struct.unpack_from(">BBH", data, start)
        start += 4
        packet = data[start:start + size]
        start += size
        if len(packet) != size:
            raise RuntimeError("Truncated interleaved packet")
        if channel == 1:  # RTCP
            continue
        if channel or size < 15:
            raise RuntimeError("Unexpected RTP channel or size")
        flags, pt, seq, timestamp, _ = struct.unpack_from(">BBHII", packet)
        if flags != 128 or pt & 127 != payload_type:
            raise RuntimeError("Unexpected RTP header")
        if last_seq is not None and seq != (last_seq + 1) % 65536:
            raise RuntimeError("RTP sequence gap")
        packets += 1
        last_seq = seq
        if marked and timestamp == timestamps[-1]:
            raise RuntimeError(f"Repeated RTP timestamp after marker at sequence {seq}")
        marked = bool(pt & 128)
        if not timestamps or timestamp != timestamps[-1]:
            if fragment:
                raise RuntimeError("Timestamp changed within a fragment")
            timestamps.append(timestamp)
        nal = packet[12:]
        nal_type = (nal[0] >> 1) & 63
        if nal_type == 49:
            if len(nal) == 3 or nal[2] & 0xc0 == 0xc0:
                raise RuntimeError("Invalid HEVC fragment")
            if nal[2] & 0x80:
                if fragment:
                    raise RuntimeError("Unfinished HEVC fragment")
                fragment = True
                video.extend(b"\0\0\0\1")
                video.extend(((nal[0] & 0x81) | ((nal[2] & 63) << 1), nal[1]))
            if not fragment:
                raise RuntimeError("Missing HEVC fragment start")
            video.extend(nal[3:])
            fragment = not nal[2] & 0x40
        elif nal_type < 48 and not fragment:
            video.extend(b"\0\0\0\1")
            video.extend(nal)
        else:
            raise RuntimeError("Unexpected HEVC payload type")
    if fragment or start != len(data):
        raise RuntimeError("Incomplete RTSP session")
    deltas = [(b - a) % 2**32 for a, b in zip(timestamps, timestamps[1:])]
    if len(deltas) < 24 or max(deltas) >= 2**31:
        raise RuntimeError("Too few distinct or non-monotonic RTP timestamps")
    return video, dict(packets=packets, timestamps=len(timestamps),
                       median_ticks=statistics.median(deltas), max_ticks=max(deltas),
                       measured_fps=round(90000 / statistics.mean(deltas), 3))


def match_encoder(video, encoder):
    """Match the actual coded slices. Majestic can drop SEI or repeat headers."""
    def slices(data):
        return [nal for nal in re.split(rb"\x00\x00+\x01", data)
                if nal and (nal[0] & 0x7e) < 64]

    received = slices(video)
    coded = slices(encoder)
    if received:
        for i in range(len(coded) - len(received) + 1):
            if coded[i] == received[0] and coded[i:i + len(received)] == received:
                return dict(first_slice=i + 1, matched_slices=len(received))
    raise RuntimeError("RTP slices do not match consecutive VEDU output")
