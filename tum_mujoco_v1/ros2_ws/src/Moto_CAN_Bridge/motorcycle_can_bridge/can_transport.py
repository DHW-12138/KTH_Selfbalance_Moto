"""Waveshare USB-CAN-A variable-length serial framing (standard CAN)."""
import struct
import serial

from .safety_protocol import HEARTBEAT_ID, heartbeat_payload

RATES = {1000000: 1, 800000: 2, 500000: 3, 400000: 4, 250000: 5,
         200000: 6, 125000: 7, 100000: 8, 50000: 9, 20000: 10,
         10000: 11, 5000: 12}


def configuration(bitrate):
    p = bytearray([0xAA, 0x55, 0x12, RATES[bitrate], 1] + [0] * 8
                  + [0, 1] + [0] * 4)
    p.append(sum(p[2:]) & 255)
    return bytes(p)


def support_query(command):
    if command not in (4, 5):
        raise ValueError('Only read-only support queries are allowed')
    return b'\xaa\xc3\x00\x01' + struct.pack('<BH', command, 0) + b'\x55'


def brake_frame(actuate):
    if not isinstance(actuate, bool):
        raise ValueError('Brake command must be boolean')
    return b'\xaa\xc1\x00\x03' + bytes([int(actuate)]) + b'\x55'


def decode_brake_status(identifier, data):
    if identifier != 0x301:
        return None
    if len(data) != 1 or data[0] not in (0, 1):
        raise ValueError('Invalid brake status frame')
    return bool(data[0])


class Parser:
    def __init__(self, include_extended=False):
        self.buffer = bytearray()
        self.include_extended = include_extended

    def feed(self, chunk):
        self.buffer.extend(chunk)
        frames = []
        while self.buffer:
            if self.buffer[0] != 0xAA:
                del self.buffer[0]
                continue
            if len(self.buffer) < 2:
                break
            flags = self.buffer[1]
            dlc = flags & 15
            if flags & 0xC0 != 0xC0 or dlc > 8:
                del self.buffer[0]
                continue
            extended, remote = bool(flags & 0x20), bool(flags & 0x10)
            id_size = 4 if extended else 2
            size = 3 + id_size + (0 if remote else dlc)
            if len(self.buffer) < size:
                break
            if self.buffer[size - 1] != 0x55:
                del self.buffer[0]
                continue
            identifier = int.from_bytes(self.buffer[2:2 + id_size], 'little')
            data = bytes(self.buffer[2 + id_size:size - 1])
            del self.buffer[:size]
            if not remote and not extended and identifier <= 0x7FF:
                frames.append((identifier, data))
            elif not remote and extended and identifier <= 0x1FFFFFFF and self.include_extended:
                frames.append((identifier, data, True))
        return frames


class Transport:
    def __init__(self, port, baudrate, bitrate):
        packet = configuration(bitrate)
        self.parser = Parser(include_extended=True)
        self.port = serial.Serial(port, baudrate, timeout=0,
                                  write_timeout=0.05, exclusive=True)
        try:
            self.port.reset_input_buffer()
            self.write(packet)
        except Exception:
            self.port.close()
            raise

    def write(self, packet):
        if self.port.write(packet) != len(packet):
            raise OSError('Incomplete serial write')

    def standard_data(self, identifier, data):
        if not isinstance(identifier, int) or not 0 <= identifier <= 0x7ff:
            raise ValueError('Invalid standard identifier')
        if not isinstance(data, bytes) or len(data) > 8:
            raise ValueError('Invalid CAN payload')
        self.write(bytes([0xaa, 0xc0 | len(data)])
                   + identifier.to_bytes(2, 'little') + data + b'\x55')

    def receive(self):
        return self.parser.feed(self.port.read(min(self.port.in_waiting, 4096)))

    def extended_data(self, identifier, data):
        if not isinstance(identifier, int) or not 0 <= identifier <= 0x1fffffff:
            raise ValueError('Invalid extended identifier')
        if not isinstance(data, bytes) or len(data) > 8:
            raise ValueError('Invalid CAN payload')
        self.write(bytes([0xaa, 0xe0 | len(data)]) + identifier.to_bytes(4, 'little') + data + b'\x55')

    def speed(self, code, value=0):
        if code not in (0, 1, 2) or not 0 <= value <= 65535:
            raise ValueError("Invalid speed command")
        self.write(b"\xaa\xc3\x00\x02" + struct.pack("<BH", code, value) + b"\x55")

    def support_motion(self, command):
        if command not in (0, 2, 3):
            raise ValueError('Support command must be stop, deploy, or retract')
        self.standard_data(0x100, struct.pack('<BH', command, 0))

    def safety_heartbeat(self, sequence, mode, emergency_stop, reset_fault, drive_enable,
                         steering_enable, support_motion_enable):
        self.standard_data(HEARTBEAT_ID, heartbeat_payload(
            sequence, mode, emergency_stop, reset_fault, drive_enable, steering_enable,
            support_motion_enable))

    def brake(self, actuate):
        self.write(brake_frame(actuate))

    def query(self, code):
        self.write(support_query(code))

    def close(self):
        self.port.close()
