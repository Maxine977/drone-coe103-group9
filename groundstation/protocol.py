"""V1 application frames and serial encodings for direct UART and USB radios."""
from __future__ import annotations
from dataclasses import dataclass
import struct
import math

FRAME_SIZE = 32
VERSION = 1
REQUEST, RESULT, TELEMETRY, STREAM = 0x90, 0x91, 0x92, 0x93
SUBSCRIBE = 13
STREAM_CAPABILITY = 0x40
HELLO, POLL, COMMAND, PARAM_READ, PARAM_WRITE, PLAN_BEGIN, PLAN_POINT, PLAN_COMMIT, EXTERNAL_POSITION, TIME_SYNC = range(1, 11)
PLAN_READ, OPERATION_STATUS = 11, 12

def crc16(data: bytes, initial: int = 0xffff) -> int:
    crc = initial
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x1021 if crc & 0x8000 else 0)) & 0xffff
    return crc

@dataclass(frozen=True)
class Frame:
    kind: int
    type: int
    sequence: int
    time_ms: int
    session: int
    payload: bytes = b''

    def encode(self) -> bytes:
        if self.kind not in (REQUEST, RESULT, TELEMETRY, STREAM) or len(self.payload) > 18:
            raise ValueError('Invalid frame kind or payload length')
        head = struct.pack('<BBBBHI', self.kind, VERSION, self.type, len(self.payload), self.sequence, self.time_ms)
        body = head + self.payload.ljust(18, b'\0') + struct.pack('<H', self.session)
        return body + struct.pack('<H', crc16(body))

    @classmethod
    def decode(cls, data: bytes) -> Frame:
        if len(data) != 32:
            raise ValueError('Expected exactly 32 bytes')
        kind, version, type_, size, seq, time = struct.unpack_from('<BBBBHI', data)
        if kind not in (REQUEST, RESULT, TELEMETRY, STREAM) or version != VERSION or size > 18:
            raise ValueError('Invalid frame header')
        if crc16(data[:30]) != struct.unpack_from('<H', data, 30)[0]:
            raise ValueError('CRC mismatch')
        if any(data[10 + size:28]):
            raise ValueError('Nonzero reserved payload bytes')
        return cls(kind, type_, seq, time, struct.unpack_from('<H', data, 28)[0], data[10:10 + size])

def radio_frame(data: bytes) -> bytes:
    """Translate between internal v1 and our pipe 1 format in either direction."""
    if len(data)!=FRAME_SIZE: raise ValueError('Expected 32 bytes')
    b=bytearray(data)
    b[1]^=0xc0
    b[30]^=0x3a
    b[31]^=0x11
    return bytes(b)

USB_V2 = 'nrf-v2'


def wire_frame(data: bytes, radio=False) -> bytes:
    """Encode one serial write. USB V2 supplies its own length byte over RF."""
    if not radio:
        return data
    air = radio_frame(data)
    if radio == USB_V2:
        return air[:1] + air[2:]
    return air


class StreamDecoder:
    def __init__(self, *, radio=False) -> None:
        self.radio=radio
        self.versions=(VERSION,0xc1) if radio is None else (0xc1 if radio else VERSION,)
        self.compact = radio == USB_V2
        self.size = 31 if self.compact else FRAME_SIZE
        self.length_index = 2 if self.compact else 3
        self.buffer = bytearray()
        self.good = self.bad = self.discarded = 0

    def feed(self, data: bytes) -> list[Frame]:
        frames = []
        # Bounded memory even if the caller supplies megabytes of noise.
        for byte in data:
            self.buffer.append(byte)
            while self.buffer and (self.buffer[0] not in (REQUEST, RESULT, TELEMETRY, STREAM)
                    or not self.compact and len(self.buffer) > 1 and self.buffer[1] not in self.versions
                    or len(self.buffer) > self.length_index and self.buffer[self.length_index] > 18):
                del self.buffer[0]
                self.discarded += 1
            if len(self.buffer) < self.size:
                continue
            try:
                raw = bytes(self.buffer)
                if self.compact:
                    raw = raw[:1] + b'\xc1' + raw[1:]
                frame = Frame.decode(radio_frame(raw) if raw[1] == 0xc1 else raw)
            except ValueError:
                self.bad += 1
                self.discarded += 1
                del self.buffer[0]
            else:
                frames.append(frame)
                self.buffer.clear()
                self.good += 1
        return frames

def legacy_control(lh: int = 0, lv: int = 0, rh: int = 0, rv: int = 0, key: int = 0, request_reply: bool = True) -> bytes:
    if any(not -100 <= v <= 100 for v in (lh, lv, rh, rv)) or not 0 <= key <= 8:
        raise ValueError('Factory sticks must be -100..100 and key 0..8')
    return struct.pack('<BbbbbB', 0x11 if request_reply else 0x10, lh, lv, rh, rv, key).ljust(32, b'\0')

def legacy_status(data: bytes) -> dict[str, float | int]:
    if len(data) != 32 or data[0] != 0x12 or data[1] > 2:
        raise ValueError('Invalid factory status')
    _, mode, throttle, battery, roll, pitch, yaw, height = struct.unpack_from('<BBh5f', data)
    if not all(math.isfinite(v) for v in (battery, roll, pitch, yaw, height)):
        raise ValueError('Nonfinite factory status')
    return dict(mode=mode, throttle=throttle, battery_v=battery, roll_deg=roll, pitch_deg=pitch, yaw_deg=yaw, height_cm=height)
