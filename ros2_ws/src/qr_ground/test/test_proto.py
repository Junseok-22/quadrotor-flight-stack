"""The ground station's protocol module against the C encoder (firmware/lib/bridge):
the same golden frame the C unit test pins, published COBS vectors, and round trips.
Pure Python: python3 -m unittest discover -s ros2_ws/src/qr_ground/test"""
import os
import random
import struct
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from qr_ground import proto  # noqa: E402

# firmware/lib/bridge/test/test_bridge_proto.cpp, TelemGoldenFrame
GOLDEN_TELEM = "03030701010487d61201010101010103803f010102400103404001010280010102bf010380bf0103803f0101010101010101010101010103803e0103803e0127803e6f12033b6f12033b6f12033b6f12833a6f12033ba69b443b0ad723bc0ad723bc0ad723bc01010101010320410103a0410103164404401644048016440ac01644d6012c01030103ece500"


def golden_telem():
    def f32(x):  # the float32 the C side holds
        return struct.unpack("<f", struct.pack("<f", x))[0]

    return proto.Telem(
        seq=7, time_us=1234567,
        # vel[0]: the C side computes -0.5f * 0, which is -0.0 (bit-exact, sign included)
        pos=(1.0, 2.0, 3.0), vel=(-0.0, -0.5, -1.0), q=(1.0, 0.0, 0.0, 0.0),
        pos_sigma=(0.25,) * 3, att_sigma=(f32(0.002),) * 3,
        gyro_bias=(f32(0.001), f32(0.002), f32(0.003)), accel_bias=(f32(-0.01),) * 3,
        pos_sp=(0.0, 10.0, 20.0), rotor_cmd=(600.0, 601.0, 602.0, 603.0),
        rate_exec_us=470, est_step_us=300,
        est_status=proto.TELEM_RUNNING | proto.TELEM_ARMED, rejected=1, flags=0)


class Proto(unittest.TestCase):
    def test_crc_check_value(self):
        self.assertEqual(proto.crc16(b"123456789"), 0x29B1)

    def test_cobs_published_vectors(self):
        vectors = [(b"\x00", b"\x01\x01"), (b"\x00\x00", b"\x01\x01\x01"),
                   (b"\x11\x22\x00\x33", b"\x03\x11\x22\x02\x33"), (b"\x11\x22\x33\x44", b"\x05\x11\x22\x33\x44"),
                   (b"\x11\x00\x00\x00", b"\x02\x11\x01\x01\x01"), (b"", b"\x01")]
        for raw, enc in vectors:
            self.assertEqual(proto.cobs_encode(raw), enc)
            self.assertEqual(proto.cobs_decode(enc), raw)

    def test_cobs_round_trips_random_data(self):
        rng = random.Random(3)
        for _ in range(300):
            raw = bytes(rng.choice([0, 0, rng.randrange(256)]) for _ in range(rng.randrange(0, 700)))
            enc = proto.cobs_encode(raw)
            self.assertNotIn(0, enc)
            self.assertEqual(proto.cobs_decode(enc), raw)

    def test_telem_matches_the_c_encoder(self):
        self.assertEqual(proto.encode_telem(golden_telem()).hex(), GOLDEN_TELEM)

    def test_decodes_the_c_frame(self):
        msgs = proto.decode_frames(bytes.fromhex(GOLDEN_TELEM))
        self.assertEqual(len(msgs), 1)
        t = msgs[0]
        self.assertEqual((t.seq, t.time_us, t.rate_exec_us, t.est_step_us, t.rejected), (7, 1234567, 470, 300, 1))
        self.assertEqual(t.rotor_cmd, (600.0, 601.0, 602.0, 603.0))
        self.assertEqual(t.est_status, proto.TELEM_RUNNING | proto.TELEM_ARMED)

    def test_truth_round_trip_and_damage(self):
        tr = proto.Truth(99, (0.0, 0.0, 10.0), (1.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), (2.0, 0.0, 10.0))
        frame = proto.encode_truth(tr)
        self.assertEqual(proto.decode_frames(frame), [tr])
        bad = bytearray(frame)
        bad[10] ^= 0x01
        self.assertEqual(proto.decode_frames(bytes(bad)), [])  # CRC
        self.assertEqual(proto.decode_frames(frame[:20] + b"\x00"), [])  # truncated


if __name__ == "__main__":
    unittest.main()
