import importlib.util
from pathlib import Path
import unittest
import struct
from concurrent.futures import Future

spec = importlib.util.spec_from_file_location('vision_peer', Path(__file__).parents[2] / 'tools' / 'vision_peer.py')
peer_module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(peer_module)


class Executor:
    def __init__(self):
        self.calls = 0
        self.future = Future()

    def submit(self, fn):
        self.calls += 1
        return self.future


class PeerTests(unittest.TestCase):
    def test_five_target_packet(self):
        targets = [dict(start_x=10+i, start_y=20, end_x=120, end_y=0, deg=180 if i % 2 else -180) for i in range(5)]
        data = peer_module.result_payload(targets)
        self.assertEqual(len(data), 52)
        self.assertEqual(data[:2], b'\x00\x05')
        self.assertEqual(struct.unpack('<HHHHh', data[-10:]), (1400, 2000, 12000, 0, -18000))
        frame = peer_module.encode(peer_module.RESULT, 1, 1, data)
        self.assertEqual(len(frame), 66)
        self.assertEqual(peer_module.Parser().feed(frame, 0), [(peer_module.RESULT, 1, 1, data)])
        with self.assertRaises(ValueError):
            peer_module.result_payload(targets + targets[:1])

    def test_codec_and_bounds(self):
        self.assertEqual(peer_module.crc16(b'123456789'), 0x4B37)
        targets = [dict(start_x=10, start_y=20, end_x=120, end_y=0, deg=-180)]
        data = peer_module.result_payload(targets)
        self.assertEqual(data.hex(), '0001e803d007e02e0000b0b9')
        frame = peer_module.encode(peer_module.RESULT, 0x12345678, 7, data)
        parser = peer_module.Parser()
        received = []
        for byte in frame:
            received += parser.feed(bytes([byte]), 0)
        self.assertEqual(received, [(peer_module.RESULT, 0x12345678, 7, data)])
        for key, value in [('start_x', 655.36), ('end_y', -0.01), ('deg', 327.68), ('deg', -327.69), ('deg', float('nan'))]:
            invalid = targets[0].copy()
            invalid[key] = value
            with self.assertRaises(ValueError):
                peer_module.result_payload([invalid])
        with self.assertRaises(ValueError):
            peer_module.result_payload(targets * 6)

    def test_full_wire_range(self):
        target = dict(start_x=120.01, start_y=655.35, end_x=655.35, end_y=120.01, deg=-327.68)
        payload = peer_module.result_payload([target])
        self.assertEqual(struct.unpack('<HHHHh', payload[2:]), (12001, 65535, 65535, 12001, -32768))
        target['deg'] = 327.67
        self.assertEqual(struct.unpack('<HHHHh', peer_module.result_payload([target])[2:])[-1], 32767)

    def test_request_dedup_and_slow_recognition(self):
        writes, executor = [], Executor()
        peer = peer_module.Peer(writes.append, lambda: None, executor)
        peer.receive((peer_module.DETECT, 1, 1, b''), 0)
        self.assertEqual(executor.calls, 0)
        peer.receive((peer_module.HELLO, 1, 0, b''), 0)
        peer.receive((peer_module.DETECT, 1, 1, b''), 1)
        peer.receive((peer_module.DETECT, 1, 1, b''), 2)
        peer.tick(30)
        self.assertEqual(executor.calls, 1)
        peer.receive((peer_module.HELLO, 2, 0, b''), 30)
        self.assertEqual(peer.session, 1)
        executor.future.set_result([])
        peer.tick(31)
        before = len(writes)
        peer.tick(32)
        self.assertEqual(len(writes), before + 1)
        peer.receive((peer_module.RESULT_ACK, 1, 1, b''), 32)
        peer.tick(33)
        self.assertEqual(len(writes), before + 1)
        peer.receive((peer_module.DETECT, 1, 1, b''), 34)
        self.assertEqual(executor.calls, 1)
        peer.receive((peer_module.HELLO, 2, 0, b''), 35)
        self.assertEqual(peer.session, 2)


if __name__ == '__main__':
    unittest.main()
