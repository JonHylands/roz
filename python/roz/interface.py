"""Bioloid (Dynamixel protocol 1.0) bus interface.

Talks to the AX-12 servos plus the head board (id 131) and power board (id 132)
over the USB serial interface board.
"""

import glob
import os
import struct
import time

from . import log as robot_log

# Instructions
PING = 0x01
READ_DATA = 0x02
WRITE_DATA = 0x03
SYNC_WRITE = 0x83
SYNC_READ = 0x84        # the USB2AX's own instruction (task 15): not in the AX-12 protocol

USB2AX_ID = 0xFD        # the USB2AX answers to this id
SYNC_READ_MAX_IDS = 32  # the USB2AX's limits
SYNC_READ_MAX_LENGTH = 6

BROADCAST_ID = 0xFE

# AX-12 control table
AX_ID = 3
AX_TORQUE_ENABLE = 24
AX_LED = 25
AX_GOAL_POSITION = 30
AX_MOVING_SPEED = 32
AX_PRESENT_POSITION = 36
AX_PRESENT_VOLTAGE = 42
AX_PRESENT_TEMPERATURE = 43

# The USB2AX's port. Behind the USB hub, with the Nicla Vision (also a USB serial device, so also a
# /dev/ttyACM*), ttyACM0 can be either, depending on which enumerates first: find it by name.
DEFAULT_PORT = None          # find_bus_port()
FIXED_NAME = '/dev/usb2ax'   # from 99-roz-usb.rules
BY_ID = '/dev/serial/by-id'
FALLBACK_PORT = '/dev/ttyACM0'


def find_bus_port(fixed=FIXED_NAME, by_id=BY_ID, fallback=FALLBACK_PORT):
    """The USB2AX's port: the udev rule's fixed name, else the one /dev/serial/by-id names as a
    USB2AX (udev makes those names from the device's own strings, no rule needed), else ttyACM0."""
    if os.path.exists(fixed):
        return fixed
    named = sorted(p for p in glob.glob(os.path.join(by_id, '*')) if 'usb2ax' in os.path.basename(p).lower())
    if named:
        return named[0]
    return fallback


class BusError(Exception):
    TIMEOUT = -1        # short or missing response
    STUCK = -2          # the USB2AX took no data (see BioloidInterface.WRITE_TIMEOUT_S)
    RANGE = -3          # value we refused to send

    def __init__(self, code, message=''):
        super().__init__(message)
        self.code = code

    @property
    def is_timeout(self):
        return self.code == BusError.TIMEOUT

    def __str__(self):
        return 'BusError({}): {}'.format(self.code, super().__str__())


def checksum(body):
    return (~sum(body)) & 0xFF


def build_packet(dev_id, instruction, params=b''):
    body = bytes([dev_id, len(params) + 2, instruction]) + bytes(params)
    return b'\xff\xff' + body + bytes([checksum(body)])


class BioloidInterface:
    # A write normally takes about 1 ms. Without a timeout a stuck USB2AX, which takes no data
    # until it is replugged (2026-12-22: even a freshly opened port timed out), blocked the first
    # write forever: Roz hung at a mission start while the URC showed the mission running.
    WRITE_TIMEOUT_S = 0.2

    def __init__(self, port_name=DEFAULT_PORT, baud=1_000_000, timeout_ms=10):
        import serial
        if not port_name:
            port_name = find_bus_port()
            robot_log.log('Servo bus on {}'.format(port_name), 'Bus')
        self.port_name = port_name
        self.default_timeout = timeout_ms / 1000.0
        self.port = serial.Serial(port=port_name, baudrate=baud, timeout=self.default_timeout,
                                  write_timeout=self.WRITE_TIMEOUT_S)
        self.stuck = False   # a write timed out: only a replug clears it
        self.wake()

    # The USB2AX's firmware v04 (Roz's) crashes when the first packet it gets after it starts is one
    # for the USB2AX itself (a SYNC_READ, a read of its own registers) instead of one it passes on
    # to a servo: it takes that packet, never answers, and takes no more data until it's replugged.
    # (Fixed after v04: github.com/Xevel/usb2ax commit b414efd, "fixed crash upon reading from the
    # USB2AX before talking to servos".) Since 2026-12-20 Roz's first bus use at a mission start was
    # a SYNC_READ, and it stuck at most power-ups (2026-12-22 to 26). So a plain servo read goes first,
    # answered or not; on a USB2AX already running, it costs one read.
    WAKE_SERVO_ID = 1

    def wake(self):
        try:
            self.read_data(self.WAKE_SERVO_ID, AX_PRESENT_POSITION, 2)
        except BusError:
            pass

    def close(self):
        if self.port is not None:
            self.port.close()
            self.port = None

    # -- low level ------------------------------------------------------------

    def _write(self, packet):
        import serial
        try:
            self.port.write(packet)
        except serial.SerialTimeoutException:
            if not self.stuck:
                robot_log.log('ERROR: the USB2AX took no data for {:g} ms: it is stuck. Shut the Pi down, '
                              'then replug it.'.format(self.WRITE_TIMEOUT_S * 1000), 'Bus')
            self.stuck = True
            raise BusError(BusError.STUCK, 'the USB2AX took no data (stuck)')

    def _send(self, packet):
        self.port.reset_input_buffer()  # drop any stale bytes before a new exchange
        self._write(packet)

    def _read_status(self, dev_id, param_count, timeout=None):
        """Read a status packet and return its parameter bytes."""
        expected = 6 + param_count
        self.port.timeout = self.default_timeout if timeout is None else timeout
        data = self.port.read(expected)
        if len(data) < expected:
            raise BusError(BusError.TIMEOUT, 'device {}: got {} of {} bytes'.format(dev_id, len(data), expected))
        # Like the Smalltalk version, only the length and error byte are checked.
        if data[4] != 0:
            raise BusError(data[4], 'device {} reported error 0x{:02x}'.format(dev_id, data[4]))
        return bytes(data[5:-1])

    # -- commands -------------------------------------------------------------

    def send_ping(self, dev_id):
        self._send(build_packet(dev_id, PING))

    def ping(self, dev_id):
        """True if the device answers, False on timeout. Other errors raise."""
        self.send_ping(dev_id)
        time.sleep(0.01)
        try:
            self._read_status(dev_id, 0)
        except BusError as e:
            if e.is_timeout:
                return False
            raise
        return True

    def read_data(self, dev_id, address, length, timeout_ms=None):
        self._send(build_packet(dev_id, READ_DATA, bytes([address, length])))
        return self._read_status(dev_id, length, None if timeout_ms is None else timeout_ms / 1000.0)

    def read_u8(self, dev_id, address):
        return self.read_data(dev_id, address, 1)[0]

    def read_u16(self, dev_id, address):
        return struct.unpack('<H', self.read_data(dev_id, address, 2))[0]

    def write_data(self, dev_id, address, data):
        self._send(build_packet(dev_id, WRITE_DATA, bytes([address]) + bytes(data)))
        self._read_status(dev_id, 0)

    def write_u8(self, dev_id, address, value):
        self.write_data(dev_id, address, bytes([value]))

    def write_u16(self, dev_id, address, value):
        self.write_data(dev_id, address, struct.pack('<H', value))

    def sync_write_positions(self, servos):
        """Write every servo's desired_position in one broadcast SYNC_WRITE."""
        params = bytearray([AX_GOAL_POSITION, 2])
        for servo in servos:
            position = servo.desired_position
            if position is None or not 0 <= position <= 1023:
                raise BusError(BusError.RANGE, 'SYNC_WRITE: servo {} desired position out of range: {}'.format(
                    servo.id, position))
            params += bytes([servo.id]) + struct.pack('<H', position)
        self._write(build_packet(BROADCAST_ID, SYNC_WRITE, params))

    def sync_read(self, ids, address, length, timeout_ms=None):
        """Read the same registers from several servos in one exchange: the USB2AX reads each in
        turn and answers with one packet (task 15; firmware/lufa_usb2ax/advanced_commands.txt in
        Xevel/usb2ax). Returns a list in ids order: each servo's bytes, or None for a servo that
        didn't answer (the USB2AX fills its bytes with 0xFF and flags nothing; no register Roz
        reads this way can be all 0xFF). Raises BusError if the reply itself is short or bad."""
        ids = list(ids)
        if not 1 <= len(ids) <= SYNC_READ_MAX_IDS or not 1 <= length <= SYNC_READ_MAX_LENGTH:
            raise BusError(BusError.RANGE, 'SYNC_READ: {} servos of {} bytes (limits {} and {})'.format(
                len(ids), length, SYNC_READ_MAX_IDS, SYNC_READ_MAX_LENGTH))
        self._send(build_packet(USB2AX_ID, SYNC_READ, bytes([address, length] + ids)))
        count = length * len(ids)
        expected = 6 + count
        # The adapter reads the servos one after another, and waits out its own timeout on any
        # that doesn't answer: allow for that on every one.
        self.port.timeout = (timeout_ms / 1000.0) if timeout_ms is not None else 0.01 + 0.003 * len(ids)
        data = self.port.read(expected)
        if len(data) < expected:
            raise BusError(BusError.TIMEOUT, 'SYNC_READ: got {} of {} bytes'.format(len(data), expected))
        if data[:3] != b'\xff\xff' + bytes([USB2AX_ID]) or data[3] != count + 2 or checksum(data[2:-1]) != data[-1]:
            raise BusError(BusError.TIMEOUT, 'SYNC_READ: bad reply {}'.format(bytes(data).hex()))
        if data[4] != 0:
            raise BusError(data[4], 'SYNC_READ: the USB2AX reported error 0x{:02x}'.format(data[4]))
        values = bytes(data[5:-1])
        blocks = [values[i * length:(i + 1) * length] for i in range(len(ids))]
        return [None if block == b'\xff' * length else block for block in blocks]

    def torque_off_all(self):
        """Turn torque off on every servo with one broadcast write (broadcasts get no reply)."""
        self._send(build_packet(BROADCAST_ID, WRITE_DATA, bytes([AX_TORQUE_ENABLE, 0])))
        time.sleep(0.005)

    # -- utilities ------------------------------------------------------------

    def flush(self):
        """Wait for the line to go quiet."""
        self.port.timeout = 0
        while self.port.read(1000):
            time.sleep(0.01)
        self.port.timeout = self.default_timeout

    def scan_bus(self, ids=range(1, 151)):
        """Return {id: model_number} for every device that answers a ping."""
        found = {}
        for dev_id in ids:
            if self.ping(dev_id):
                try:
                    found[dev_id] = struct.unpack('<H', self.read_data(dev_id, 0, 2))[0]
                except BusError as e:
                    found[dev_id] = e
        return found

    def transition(self, servos, new_positions, cycles, total_ms, update_positions):
        """Slow-in/slow-out move of servos from where they are now to new_positions.

        update_positions(servos) refreshes each servo.position from the bus.
        """
        from .support import s_curve_factors, st_round
        self.flush()
        robot_log.log('BioloidInterface transition')
        update_positions(servos)
        missing = [s.id for s in servos if s.position is None]
        if missing:
            time.sleep(0.5)
            robot_log.log('Retrying servo position update')
            update_positions(servos)
            missing = [s.id for s in servos if s.position is None]
            if missing:
                raise BusError(BusError.TIMEOUT, 'servo position update failed for servo ids: {}'.format(missing))
        current = [float(s.position) for s in servos]
        robot_log.log('Transitioning to a new pose: {}'.format(list(new_positions)))
        robot_log.log('Start positions: {}'.format([int(p) for p in current]))
        deltas = [new - cur for new, cur in zip(new_positions, current)]
        factors = s_curve_factors(cycles)[1:]
        cycle_time = (total_ms // cycles) / 1000.0
        for factor in factors:
            start = time.monotonic()
            for index, servo in enumerate(servos):
                current[index] += deltas[index] * factor
                servo.desired_position = st_round(current[index])
            self.sync_write_positions(servos)
            remaining = cycle_time - (time.monotonic() - start)
            if remaining > 0:
                time.sleep(remaining)
