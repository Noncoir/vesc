"""A VESC on a virtual serial port, which answers like firmware 7.00."""

from collections import namedtuple
import os
import select
import struct
import threading
import time
import tty

COMM_FW_VERSION = 0
COMM_GET_VALUES = 4
COMM_SET_DUTY = 5
COMM_SET_CURRENT = 6
COMM_SET_CURRENT_BRAKE = 7
COMM_SET_RPM = 8
COMM_SET_POS = 9
COMM_SET_SERVO_POS = 12
COMM_GET_IMU_DATA = 65

Command = namedtuple('Command', 'time id value')


def crc16(data):
    """Return the CRC-16/XMODEM checksum of data."""
    crc = 0
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021 if crc & 0x8000 else crc << 1) & 0xFFFF
    return crc


def frame(payload):
    """Wrap a payload of less than 256 bytes in the VESC's serial frame."""
    return bytes([2, len(payload)]) + payload + struct.pack('>H', crc16(payload)) + b'\x03'


class FakeVesc:
    """
    Answers the driver's requests and records its commands.

    Set the attributes below to change what the next answers contain.
    """

    def __init__(self):
        self.answers = True  # False: receives, but never answers.
        self.temp_fet = 25.0  # deg C
        self.temp_motor = 25.0  # deg C
        self.erpm = 0
        self.voltage = 15.0  # V
        self.tachometer = 0  # 6 counts per electrical turn
        self.fault = 0
        self.status = 0  # bit 0: timeout, bit 1: kill switch
        self.acceleration = (0.0, 0.0, 1.0)  # g
        self.angular_velocity = (0.0, 0.0, 0.0)  # deg/s
        self.commands = []  # Command tuples; the value is the raw integer.

        self._master, self._slave = os.openpty()
        tty.setraw(self._slave)
        self.port = os.ttyname(self._slave)
        self._running = True
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def unplug(self):
        """Remove the device; the driver's reads and writes fail from now on."""
        if self._running:
            self._running = False
            self._thread.join()
            os.close(self._master)
            os.close(self._slave)

    def sent(self, command_id):
        """Return the raw values of the received commands with this id."""
        return [command.value for command in list(self.commands) if command.id == command_id]

    def send(self, payload):
        """Send one packet to the driver, also without a request."""
        os.write(self._master, frame(payload))

    def values(self):
        """Return the answer to COMM_GET_VALUES."""
        return struct.pack(
            '>B2h4ihih4i2iBiB3h2iB',
            COMM_GET_VALUES,
            round(self.temp_fet * 10), round(self.temp_motor * 10),
            0, 0, 0, 0,  # motor, input, d and q current
            0, self.erpm, round(self.voltage * 10),
            0, 0, 0, 0,  # charge and energy
            self.tachometer, abs(self.tachometer),
            self.fault, 0, 1,  # position, controller id
            0, 0, 0, 0, 0,  # MOSFET temperatures, d and q voltage
            self.status)

    def _firmware(self):
        return (bytes([COMM_FW_VERSION, 7, 0]) + b'60_MK4\0' + bytes(range(12)) +
                bytes([1, 0, 0, 0, 0, 0, 0, 0]) + b'\0' + bytes(4))

    def _imu(self):
        return struct.pack(
            '>BH16fB', COMM_GET_IMU_DATA, 0xFFFF, 0.0, 0.0, 0.0,
            *self.acceleration, *self.angular_velocity,
            0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1)

    def _run(self):
        buffer = bytearray()
        while self._running:
            if not select.select([self._master], [], [], 0.05)[0]:
                continue
            buffer += os.read(self._master, 4096)
            while len(buffer) >= 2 and len(buffer) >= buffer[1] + 5:
                size = buffer[1]
                payload = bytes(buffer[2:2 + size])
                assert buffer[:size + 5] == frame(payload), 'the driver sent a bad frame'
                del buffer[:size + 5]
                self._handle(payload)

    def _handle(self, payload):
        answer = {
            COMM_FW_VERSION: self._firmware,
            COMM_GET_VALUES: self.values,
            COMM_GET_IMU_DATA: self._imu,
        }.get(payload[0])
        if answer is None:
            layout = '>h' if payload[0] == COMM_SET_SERVO_POS else '>i'
            value, = struct.unpack(layout, payload[1:])
            self.commands.append(Command(time.monotonic(), payload[0], value))
        elif self.answers:
            self.send(answer())
