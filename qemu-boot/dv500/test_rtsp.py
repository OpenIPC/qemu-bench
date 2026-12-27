"""Offline checks for the DV500 RTSP/TCP capture reader. No camera data."""
import struct
import unittest

from rtsp import match_encoder, unpack


def response(sequence):
    return f"RTSP/1.0 200 OK\r\nCSeq: {sequence}\r\n".encode()


SDP = b"a=rtpmap:97 H265/90000\r\na=framerate:25\r\n"
BEGIN = (response(1) + b"Content-Length: %d\r\n\r\n" % len(SDP) + SDP +
         response(2) + b"\r\n" + response(3) + b"\r\n")
END = response(4) + b"\r\n"
PREFIX = b"\x00\x00\x00\x01"
IDR = b"\x26\x01abcdef"
SEI = b"\x4e\x01xyz"


def packet(seq, stamp, nal):
    header = struct.pack(">BBHII", 128, 97, seq % 65536, stamp % 2**32, 1)
    return b"$\0" + struct.pack(">H", len(header) + len(nal)) + header + nal


class InterleavedVideo(unittest.TestCase):
    def setUp(self):
        # Both the sequence and the 90 kHz timestamp wrap. RTCP is separate.
        self.packets = [
            packet(-2, -3600, b"\x62\x01\x93abc"),
            packet(-1, -3600, b"\x62\x01\x53def"),
            b"$\x01\x00\x08\x80\xc9\x00\x01\x00\x00\x00\x01",
        ]
        self.video = PREFIX + IDR
        for seq in range(24):
            nal = b"\x02\x01" + bytes([seq + 1])
            self.packets.append(packet(seq, 3600 * seq, nal))
            self.video += PREFIX + nal

    def session(self):
        return BEGIN + b"".join(self.packets) + END

    def test_fragment_and_rollover(self):
        raw, timing = unpack(self.session())
        self.assertEqual(raw, self.video)
        self.assertEqual(timing["packets"], 26)
        self.assertEqual(timing["timestamps"], 25)
        self.assertEqual(timing["measured_fps"], 25)
        self.assertEqual(timing["median_ticks"], 3600)

    def test_declared_rate_is_independent_of_timestamps(self):
        session = self.session().replace(b"framerate:25", b"framerate:30")
        video, timing = unpack(session, fps=30)
        self.assertEqual(video, self.video)
        self.assertEqual(timing["measured_fps"], 25)
        with self.assertRaisesRegex(RuntimeError, "Expected 24 fps"):
            unpack(session, fps=24)

    def test_repeated_frame_pts(self):
        # A second access unit at the same timestamp must not be merged
        # into the previous one, even when both are complete single NALs.
        end = bytearray(self.packets[3])
        end[5] |= 128
        self.packets[3] = bytes(end)
        self.packets[4] = packet(1, 0, IDR)
        with self.assertRaisesRegex(RuntimeError, "Repeated RTP timestamp"):
            unpack(self.session())

    def test_interleaved_keepalive(self):
        reply = response(4) + b"Public: OPTIONS, DESCRIBE, SETUP, PLAY, TEARDOWN\r\n\r\n"
        self.packets.insert(6, reply)
        data = self.session()[:-len(END)] + response(5) + b"\r\n"
        self.assertEqual(unpack(data)[0], self.video)
        for bad in (data.replace(reply, b""), data.replace(reply, reply + reply),
                    data.replace(b"CSeq: 5", b"CSeq: 4"), data[:-2], data + b"$",
                    data.replace(reply, reply.replace(b"200 OK", b"401 Unauthorized"))):
            with self.assertRaises(RuntimeError):
                unpack(bad)

    def test_corruption(self):
        data = self.session()
        for bad in (data.replace(b"framerate:25", b"framerate:30"),
                    data.replace(b"H265", b"H264"),
                    data.replace(self.packets[5], b""),
                    data.replace(self.packets[6], 2 * self.packets[6]),
                    data.replace(self.packets[1], packet(-1, 0, b"\x62\x01\x53def")),
                    data.replace(self.packets[4], packet(1, -1, IDR)),
                    data[:-len(END)], data[:len(BEGIN) + 2], data[:len(BEGIN) + 9]):
            with self.assertRaises(RuntimeError):
                unpack(bad)

    def test_encoder_slices(self):
        previous = PREFIX + b"\x02\x01old"
        coded = previous + PREFIX + SEI + self.video
        self.assertEqual(match_encoder(self.video, coded),
                         dict(first_slice=2, matched_slices=25))
        with self.assertRaises(RuntimeError):
            match_encoder(self.video, coded.replace(b"abc", b"xyz"))
        with self.assertRaises(RuntimeError):
            match_encoder(self.video, coded.replace(IDR, IDR + previous))
        with self.assertRaises(RuntimeError):
            match_encoder(PREFIX + SEI, coded)


if __name__ == "__main__":
    unittest.main()
