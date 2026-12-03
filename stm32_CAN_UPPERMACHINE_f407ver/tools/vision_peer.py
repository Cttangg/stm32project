"""树莓派视觉协议参考端；识别函数在工作线程运行，串口主循环不阻塞。

python vision_peer.py --port /dev/serial0 --recognizer my_vision:recognize
recognize() 返回最多5个字典，键：start_x, start_y, end_x, end_y, deg。
坐标单位mm，deg为编码器0刻度基准的绝对角度（任务范围±180度）；程序不提供虚构识别结果。
"""
import argparse
from collections import OrderedDict
from concurrent.futures import ThreadPoolExecutor
from decimal import Decimal, ROUND_HALF_UP
import importlib
import struct
import time

HELLO, HELLO_ACK, DETECT, DETECT_ACK, RESULT, RESULT_ACK = 1, 2, 0x10, 0x11, 0x20, 0x21


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    return crc


def encode(cmd, session, seq, payload=b''):
    if len(payload) > 128:
        raise ValueError('payload too long')
    body = struct.pack('<BBIHH', 1, cmd, session, seq, len(payload)) + payload
    return b'\xaa\x55' + body + struct.pack('<H', crc16(body))


class Parser:
    def __init__(self):
        self.buffer = bytearray()
        self.last_byte = 0.0

    def feed(self, data, now):
        if self.buffer and now - self.last_byte >= 0.1:
            self.buffer.clear()
        if data:
            self.buffer.extend(data)
            self.last_byte = now
        frames = []
        while len(self.buffer) >= 2:
            if self.buffer[:2] != b'\xaa\x55':
                del self.buffer[0]
                continue
            if len(self.buffer) < 12:
                break
            version, cmd, session, seq, length = struct.unpack_from('<BBIHH', self.buffer, 2)
            if version != 1 or length > 128:
                del self.buffer[0]
                continue
            size = 14 + length
            if len(self.buffer) < size:
                break
            if crc16(self.buffer[2:size - 2]) != struct.unpack_from('<H', self.buffer, size - 2)[0]:
                del self.buffer[0]
                continue
            frames.append((cmd, session, seq, bytes(self.buffer[12:size - 2])))
            del self.buffer[:size]
        return frames


def scaled(value, low, high):
    number = Decimal(str(value))
    if not number.is_finite() or not Decimal(low) <= number <= Decimal(high):
        raise ValueError('coordinate/angle cannot be encoded in its 16-bit field')
    return int((number * 100).quantize(Decimal('1'), rounding=ROUND_HALF_UP))


def result_payload(targets):
    if not isinstance(targets, (list, tuple)) or len(targets) > 5:
        raise ValueError('recognizer must return 0..5 targets')
    payload = bytearray((0, len(targets)))
    for target in targets:
        payload.extend(struct.pack('<HHHHh',
            scaled(target['start_x'], '0', '655.35'), scaled(target['start_y'], '0', '655.35'),
            scaled(target['end_x'], '0', '655.35'), scaled(target['end_y'], '0', '655.35'),
            scaled(target['deg'], '-327.68', '327.67')))
    return bytes(payload)


class Peer:
    def __init__(self, write, recognize, executor):
        self.write, self.recognize, self.executor = write, recognize, executor
        self.session = None
        self.latest_seq = 0
        self.pending = None
        self.cache = OrderedDict()
        self.retry = {}

    def send(self, cmd, seq, payload=b''):
        self.write(encode(cmd, self.session, seq, payload))

    def publish(self, seq, payload, now):
        self.cache[seq] = payload
        self.retry[seq] = [now, 0]
        while len(self.cache) > 8:
            old, _ = self.cache.popitem(last=False)
            self.retry.pop(old, None)
        self.send(RESULT, seq, payload)

    def receive(self, frame, now):
        cmd, session, seq, payload = frame
        if cmd == HELLO:
            if not session or seq or payload:
                return
            if self.pending and session != self.session:
                return  # 识别期间不接受切换会话，F407会有界重试。
            if session != self.session:
                self.session, self.latest_seq = session, 0
                self.cache.clear()
                self.retry.clear()
            self.send(HELLO_ACK, 0)
            return
        if self.session is None or session != self.session or payload:
            return
        if cmd == RESULT_ACK:
            self.retry.pop(seq, None)
            return
        if cmd != DETECT or not seq:
            return
        if seq in self.cache:
            self.send(RESULT, seq, self.cache[seq])
        elif self.pending and seq == self.pending[0]:
            self.send(DETECT_ACK, seq)
        elif seq > self.latest_seq:
            self.latest_seq = seq
            if self.pending:
                self.publish(seq, b'\x02\x00', now)
            else:
                self.pending = (seq, self.executor.submit(self.recognize))
                self.send(DETECT_ACK, seq)

    def tick(self, now):
        if self.pending and self.pending[1].done():
            seq, future = self.pending
            self.pending = None
            try:
                payload = result_payload(future.result())
            except Exception as error:
                print('识别失败:', error, flush=True)
                payload = b'\x01\x00'
            self.publish(seq, payload, now)
        for seq, attempt in list(self.retry.items()):
            if now - attempt[0] >= 1.0:
                if attempt[1] >= 3:
                    del self.retry[seq]
                else:
                    self.send(RESULT, seq, self.cache[seq])
                    attempt[0], attempt[1] = now, attempt[1] + 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True)
    parser.add_argument('--recognizer', required=True, help='模块:函数；函数无参数，返回目标列表')
    args = parser.parse_args()
    module, name = args.recognizer.split(':', 1)
    recognize = getattr(importlib.import_module(module), name)
    import serial
    stream = Parser()
    with serial.Serial(args.port, 115200, timeout=0.05, write_timeout=1) as port:
        with ThreadPoolExecutor(max_workers=1) as executor:
            def write(frame):
                offset = 0
                while offset < len(frame):
                    written = port.write(frame[offset:])
                    if not written:
                        raise OSError('serial write made no progress')
                    offset += written
            peer = Peer(write, recognize, executor)
            while True:
                data = port.read(min(max(port.in_waiting, 1), 512))
                now = time.monotonic()
                for frame in stream.feed(data, now):
                    peer.receive(frame, now)
                peer.tick(now)


if __name__ == '__main__':
    main()
