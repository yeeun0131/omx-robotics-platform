"""DYNAMIXEL 프로토콜 2.0 읽기 전용 구현 (Python 표준 라이브러리만 사용).

Ping과 Sync Read 명령만 보낸다. 모터 설정, 토크, 목표 위치를 쓰는 기능은 일부러 넣지 않았다.
"""
import fcntl
import os
import select
import struct
import termios
import time
import tty

PING, SYNC_READ, STATUS = 0x01, 0x82, 0x55
HEADER = b'\xff\xff\xfd\x00'
BROADCAST = 0xFE


def _crc_table():
    table = []
    for i in range(256):
        c = i << 8
        for _ in range(8):
            c = (c << 1) ^ 0x8005 if c & 0x8000 else c << 1
        table.append(c & 0xFFFF)
    return table


_CRC = _crc_table()


def crc16(data):
    c = 0
    for b in data:
        c = ((c << 8) & 0xFFFF) ^ _CRC[(c >> 8) ^ b]
    return c


def build(dxl_id, instruction, params=b''):
    body = (bytes([instruction]) + params).replace(b'\xff\xff\xfd', b'\xff\xff\xfd\xfd')
    packet = HEADER + bytes([dxl_id]) + struct.pack('<H', len(body) + 2) + body
    return packet + struct.pack('<H', crc16(packet))


def parse(buf):
    """버퍼에서 온전한 상태 패킷을 꺼낸다. 반환: ([(id, error, data)], 남은 바이트)"""
    out = []
    while True:
        i = buf.find(HEADER)
        if i < 0:
            return out, buf[-3:]
        buf = buf[i:]
        if len(buf) < 7:
            return out, buf
        length = struct.unpack_from('<H', buf, 5)[0]
        if not 4 <= length <= 256:
            buf = buf[4:]
            continue
        total = 7 + length
        if len(buf) < total:
            return out, buf
        packet = buf[:total]
        if struct.unpack('<H', packet[-2:])[0] != crc16(packet[:-2]):
            buf = buf[4:]
            continue
        body = packet[7:-2].replace(b'\xff\xff\xfd\xfd', b'\xff\xff\xfd')
        if body[0] == STATUS:
            out.append((packet[4], body[1], body[2:]))
        buf = buf[total:]


class Bus:
    def __init__(self, port):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            fcntl.ioctl(self.fd, termios.TIOCEXCL)  # 다른 프로그램과 동시에 쓰지 않도록
            tty.setraw(self.fd)
            attr = termios.tcgetattr(self.fd)
            attr[2] |= termios.CLOCAL | termios.CREAD
            attr[4] = attr[5] = termios.B1000000
            termios.tcsetattr(self.fd, termios.TCSANOW, attr)
        except Exception:
            self.close()
            raise

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def _request(self, packet, ids, timeout):
        termios.tcflush(self.fd, termios.TCIFLUSH)
        os.write(self.fd, packet)
        want, got, buf = set(ids), {}, b''
        deadline = time.monotonic() + timeout
        while want - got.keys():
            left = deadline - time.monotonic()
            if left <= 0 or not select.select([self.fd], [], [], left)[0]:
                break
            chunk = os.read(self.fd, 4096)
            if not chunk:
                raise OSError('포트 연결이 끊어졌습니다')
            packets, buf = parse(buf + chunk)
            got.update({i: data for i, _, data in packets if i in want})
        return got

    def ping(self, dxl_id, timeout=0.02):
        return dxl_id in self._request(build(dxl_id, PING), [dxl_id], timeout)

    def sync_read(self, ids, address, size, timeout=0.03):
        packet = build(BROADCAST, SYNC_READ, struct.pack('<HH', address, size) + bytes(ids))
        return {i: d for i, d in self._request(packet, ids, timeout).items() if len(d) == size}
