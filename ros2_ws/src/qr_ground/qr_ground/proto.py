"""The ground station's side of the bridge protocol (firmware/lib/bridge/bridge_proto.h):
COBS framing, CRC-16/CCITT-FALSE, and the TELEM and TRUTH messages. Pure Python, no ROS,
so it is tested anywhere; tests/test_proto.py pins it to the C encoder's exact bytes.

A frame is COBS(type | body | crc16) followed by 0x00, all fields little-endian, floats
IEEE-754 binary32.
"""
import struct
from dataclasses import dataclass
from typing import List, Optional, Tuple, Union

MSG_TELEM = 0x03
MSG_TRUTH = 0x04
TELEM_RUNNING = 1 << 0
TELEM_ARMED = 1 << 1

_TELEM = struct.Struct("<IQ29fHHBBB")  # 135 bytes
_TRUTH = struct.Struct("<Q13f")  # 60 bytes
assert _TELEM.size == 135 and _TRUTH.size == 60


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final XOR."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def cobs_encode(data: bytes) -> bytes:
    """COBS, canonical like the C encoder: a full 254-byte block that ends the input gets
    no trailing code byte."""
    out = bytearray([0])
    code_at, code = 0, 1
    for k, b in enumerate(data):
        if b == 0:
            out[code_at] = code
            code_at, code = len(out), 1
            out.append(0)
            continue
        out.append(b)
        code += 1
        if code == 0xFF:
            out[code_at] = code
            if k == len(data) - 1:
                return bytes(out)
            code_at, code = len(out), 1
            out.append(0)
    out[code_at] = code
    return bytes(out)


def cobs_decode(data: bytes) -> Optional[bytes]:
    """None for malformed input (a zero byte, or a block running past the end)."""
    out, i = bytearray(), 0
    while i < len(data):
        code = data[i]
        if code == 0 or i + code > len(data):
            return None
        block = data[i + 1 : i + code]
        if 0 in block:
            return None
        out += block
        i += code
        if code != 0xFF and i < len(data):
            out.append(0)
    return bytes(out)


@dataclass
class Telem:
    seq: int
    time_us: int
    pos: Tuple[float, float, float]
    vel: Tuple[float, float, float]
    q: Tuple[float, float, float, float]  # body -> world, [w x y z]
    pos_sigma: Tuple[float, float, float]
    att_sigma: Tuple[float, float, float]
    gyro_bias: Tuple[float, float, float]
    accel_bias: Tuple[float, float, float]
    pos_sp: Tuple[float, float, float]
    rotor_cmd: Tuple[float, float, float, float]
    rate_exec_us: int
    est_step_us: int
    est_status: int
    rejected: int
    flags: int


@dataclass
class Truth:
    time_us: int
    pos: Tuple[float, float, float]
    vel: Tuple[float, float, float]
    q: Tuple[float, float, float, float]
    ref: Tuple[float, float, float]


Message = Union[Telem, Truth]


def _parse(payload: bytes) -> Optional[Message]:
    if len(payload) < 3 or crc16(payload[:-2]) != struct.unpack_from("<H", payload, len(payload) - 2)[0]:
        return None
    kind, body = payload[0], payload[1:-2]
    if kind == MSG_TELEM and len(body) == _TELEM.size:
        v = _TELEM.unpack(body)
        f = v[2:31]
        return Telem(v[0], v[1], f[0:3], f[3:6], f[6:10], f[10:13], f[13:16], f[16:19], f[19:22], f[22:25],
                     f[25:29], *v[31:36])
    if kind == MSG_TRUTH and len(body) == _TRUTH.size:
        v = _TRUTH.unpack(body)
        return Truth(v[0], v[1:4], v[4:7], v[7:11], v[11:14])
    return None


def decode_frames(data: bytes) -> List[Message]:
    """Every valid TELEM / TRUTH frame in a byte string (frames end in 0x00)."""
    msgs = []
    for chunk in data.split(b"\x00"):
        if not chunk:
            continue
        payload = cobs_decode(chunk)
        m = _parse(payload) if payload is not None else None
        if m is not None:
            msgs.append(m)
    return msgs


def _frame(kind: int, body: bytes) -> bytes:
    payload = bytes([kind]) + body
    return cobs_encode(payload + struct.pack("<H", crc16(payload))) + b"\x00"


def encode_telem(t: Telem) -> bytes:
    return _frame(MSG_TELEM, _TELEM.pack(t.seq, t.time_us, *t.pos, *t.vel, *t.q, *t.pos_sigma, *t.att_sigma,
                                         *t.gyro_bias, *t.accel_bias, *t.pos_sp, *t.rotor_cmd, t.rate_exec_us,
                                         t.est_step_us, t.est_status, t.rejected, t.flags))


def encode_truth(t: Truth) -> bytes:
    return _frame(MSG_TRUTH, _TRUTH.pack(t.time_us, *t.pos, *t.vel, *t.q, *t.ref))
