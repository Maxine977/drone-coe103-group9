import random
import struct
import subprocess
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from groundstation.protocol import Frame, StreamDecoder, REQUEST, COMMAND, crc16, legacy_control, legacy_status

class ProtocolTests(unittest.TestCase):
    def test_group_isolation(self):
        from groundstation.protocol import radio_frame
        from groundstation.transport import SerialTransport
        from groundstation.benchmark import CountedTransport
        from unittest.mock import Mock
        q=Frame(REQUEST,COMMAND,1,0,42,b'\x08')
        a=q.encode()
        b=radio_frame(a)
        self.assertEqual(b[1],0xc1)
        self.assertEqual(radio_frame(b),a)
        self.assertEqual(StreamDecoder().feed(b),[])
        rx=StreamDecoder(radio=True)
        self.assertEqual(rx.feed(a+b[:16]),[])
        self.assertEqual(rx.feed(b[16:]),[q])
        self.assertEqual(StreamDecoder(radio=None).feed(a+b),[q,q])
        bad=bytearray(b)
        bad[30]^=1
        self.assertEqual(rx.feed(bad),[])
        port=SerialTransport.__new__(SerialTransport)
        port.radio=True
        port.serial=Mock()
        port.serial.write.return_value=32
        counter=CountedTransport(port)
        self.assertTrue(counter.radio)
        counter.write(a)
        port.serial.write.assert_called_once_with(b)

    def test_usb_v2(self):
        from groundstation.protocol import USB_V2, wire_frame
        from groundstation.transport import SerialTransport
        from unittest.mock import Mock
        exe = ROOT / 'build/host' / ('test_protocol.exe' if sys.platform == 'win32' else 'test_protocol')
        air = bytes.fromhex(subprocess.check_output([str(exe), '--usb'], text=True))
        q = Frame(REQUEST, COMMAND, 0xfffe, 0x12345678, 0xbeef, b'\x02\xab\xcd')
        port = SerialTransport.__new__(SerialTransport)
        port.radio = USB_V2
        port.serial = Mock()
        port.serial.write.return_value = 31
        port.write(q.encode())
        port.serial.write.assert_called_once_with(air[1:])
        self.assertEqual(air[:2], b'\x1f\x90')
        out = Frame(0x93, 34, 3, 200, 42, bytes(range(18)))
        msg = wire_frame(out.encode(), USB_V2)
        self.assertEqual(len(msg), 31)
        for cut in range(32):
            rx = StreamDecoder(radio=USB_V2)
            self.assertEqual(rx.feed(b'noise' + msg[:cut]) + rx.feed(msg[cut:] + air[1:]), [out, q])
            self.assertEqual(rx.feed(msg[:cut] + msg[cut+1:] + msg), [out] if cut < 31 else [out, out])
        self.assertEqual(StreamDecoder(radio=USB_V2).feed(q.encode()), [])

    def test_usb_replay(self):
        import tempfile
        from groundstation.protocol import USB_V2, STREAM, wire_frame
        from groundstation.recording import Recorder, samples
        frame = Frame(STREAM, 34, 1, 200, 42, struct.pack('<6h3H', -8, 2, 3, 4, 5, 6, 0, 0, 0))
        msg = wire_frame(frame.encode(), USB_V2)
        with tempfile.TemporaryDirectory() as folder:
            log = Recorder(Path(folder), dict(profile=USB_V2, simulation=False))
            log('rx', msg[:9])
            log.event('transport_reset', {})
            log('rx', msg[9:] + msg[:7])
            log('rx', msg[7:])
            log.close()
            rows = list(samples(log.path))
            self.assertEqual(len(rows), 1)
            self.assertEqual(rows[0]['values']['ax'], -8)

    def test_crc(self):
        self.assertEqual(crc16(b'123456789'), 0x29b1)

    def test_cpp_golden(self):
        exe = ROOT / 'build/host' / ('test_protocol.exe' if sys.platform == 'win32' else 'test_protocol')
        self.assertTrue(exe.exists(), 'Build CMake host targets first')
        cpp = subprocess.check_output([str(exe), '--golden'], text=True).strip()
        python = Frame(REQUEST, COMMAND, 0xfffe, 0x12345678, 0xbeef, b'\x02\xab\xcd')
        self.assertEqual(cpp, python.encode().hex())
        self.assertEqual(Frame.decode(bytes.fromhex(cpp)), python)

    def test_stream_recovery_and_chunking(self):
        rng = random.Random(9)
        expected = [Frame(REQUEST, COMMAND, n, n * 20, 17, bytes([n % 6])) for n in range(1000)]
        stream = bytearray()
        for f in expected:
            stream += b'noise\x90\x00\x91\x01\x03\xff'
            broken = bytearray(f.encode()); broken[16] ^= 0x40
            stream += broken + f.encode()
        decoder = StreamDecoder(); received = []
        while stream:
            count = rng.randrange(1, 95)
            received.extend(decoder.feed(stream[:count])); del stream[:count]
            self.assertLess(len(decoder.buffer), 32)
        self.assertEqual(received, expected)
        # A corrupt packet may contain additional header-like CRC candidates.
        self.assertGreaterEqual(decoder.bad, 1000)

    def test_legacy_exact_layout(self):
        packet = legacy_control(-100, 20, -10, 5, 2)
        self.assertEqual(packet[:6], bytes([0x11, 156, 20, 246, 5, 2]))
        self.assertEqual(len(packet), 32)
        status = struct.pack('<BBh5f', 0x12, 2, 30, 3.7, 1, 2, 3, 47.7).ljust(32, b'\0')
        self.assertAlmostEqual(legacy_status(status)['height_cm'], 47.7, places=4)

if __name__ == '__main__':
    unittest.main()
