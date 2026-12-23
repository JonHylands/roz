"""A fake bus for running the robot code without hardware.

Servos report their last goal position, range sensors see nothing nearby (or what
you set in `ranges`), and the IMU yaw follows the commanded rotation speed. On Roz a
positive rotation speed decreases yaw (the navigators steer with heading - desired).
"""

import struct
import time

from . import interface as bus
from .interface import BioloidInterface, BusError
from . import roi
from .sensors import HEAD_BOARD_ID, POWER_BOARD_ID


SIM_HEAD_VERSION = 5   # the head firmware the sims answer as (2: flow quality; 3: timing; 4: bus counts; 5: ROI; head/main.py)
SIM_FLOW_SQUAL = 60    # a good floor (guess; task 7 measures real ones)
SIM_FLOW_SHUTTER = 300


def pack_head_version_and_flow_quality(table, sim, squal=SIM_FLOW_SQUAL, shutter=SIM_FLOW_SHUTTER):
    """The head's firmware version, flow quality (47-51), timing (52-55), bus count (56-57) and ROI (58-67)
    registers, as head/main.py keeps them. The ROI only echoes what was written: the sims model the
    cone without it (world.py SimParams.cone_below).
    The head reads the flow every 50 ms: about one read per 20 ms cycle is near enough here."""
    sim.flow_reads = (getattr(sim, 'flow_reads', 0) + 1) & 255
    table[2] = SIM_HEAD_VERSION
    struct.pack_into('<BBBH', table, 47, squal, sim.flow_reads, 0, shutter)
    struct.pack_into('<HBB', table, 52, 30, 9, 0)   # timing: a 3 ms longest gap, in bus handling
    sim.head_reads_answered = (getattr(sim, 'head_reads_answered', 0) + 1) & 255
    struct.pack_into('<BB', table, 56, sim.head_reads_answered, 0)
    table[roi.ADDRESS:roi.ADDRESS + len(sim.head_roi)] = sim.head_roi

DEGREES_PER_SECOND_PER_ROTATION_UNIT = 60.0  # rough guess for the sim only


class SimInterface(BioloidInterface):

    simulated = True   # no real servos: nothing to wait for (Roz.take_standing_loads)

    def __init__(self, robot=None, servo_ids=range(1, 17)):
        self.robot = robot
        self.port_name = 'sim'
        self.positions = {i: 511 for i in servo_ids}
        self.ranges = {'Front': 1200, 'FrontLeft': 1200, 'FrontRight': 1200, 'Left': 1200, 'Right': 1200}
        self.yaw = 19.0
        self.last_time = time.monotonic()
        self.sync_write_count = 0
        self.torque = set()  # servo ids with torque on; an AX-12 turns it on when it gets a goal position
        self.head_roi = bytearray(bytes(roi.DEFAULT) * len(roi.SENSORS))   # the head's ROI registers

    def close(self):
        pass

    def flush(self):
        pass

    def send_ping(self, dev_id):
        pass

    def ping(self, dev_id):
        return dev_id in self.positions or dev_id in (HEAD_BOARD_ID, POWER_BOARD_ID)

    def _advance_yaw(self):
        now = time.monotonic()
        if self.robot is not None:
            self.yaw -= self.robot.rotation_speed * DEGREES_PER_SECOND_PER_ROTATION_UNIT * (now - self.last_time)
        self.last_time = now

    def read_data(self, dev_id, address, length, timeout_ms=None):
        if dev_id in self.positions:
            table = bytearray(50)
            table[bus.AX_PRESENT_POSITION:bus.AX_PRESENT_POSITION + 2] = struct.pack('<H', self.positions[dev_id])
            table[bus.AX_PRESENT_VOLTAGE] = 120
            table[bus.AX_PRESENT_TEMPERATURE] = 40
            table[bus.AX_TORQUE_ENABLE] = 1 if dev_id in self.torque else 0
            return bytes(table[address:address + length])
        if dev_id == HEAD_BOARD_ID:
            self._advance_yaw()
            table = bytearray(68)
            r = self.ranges
            struct.pack_into('<HHHHH', table, 26, r['Front'], r['FrontLeft'], r['FrontRight'], r['Left'], r['Right'])
            struct.pack_into('<hhh', table, 36, 0, 0, int(self.yaw) % 360)
            struct.pack_into('<hh', table, 42, 0, 0)
            pack_head_version_and_flow_quality(table, self)
            return bytes(table[address:address + length])
        if dev_id == POWER_BOARD_ID:
            table = bytearray(50)
            table[2] = 2    # firmware version (2: bus counts at 35-36)
            table[29] = 0   # on battery
            table[31] = 1   # button not pressed
            table[32] = table[33] = table[34] = 1   # GPIO_A5-A7 pulled up: nothing pressed (the whiskers on A5, A6)
            return bytes(table[address:address + length])
        raise BusError(BusError.TIMEOUT, 'sim: no device {}'.format(dev_id))

    def sync_read(self, ids, address, length, timeout_ms=None):
        """As BioloidInterface.sync_read: each servo's bytes, or None if it didn't answer."""
        result = []
        for dev_id in ids:
            try:
                result.append(self.read_data(dev_id, address, length))
            except BusError:
                result.append(None)
        return result

    @property
    def torque_on(self):
        return bool(self.torque)

    def write_data(self, dev_id, address, data):
        if dev_id not in self.positions and dev_id not in (HEAD_BOARD_ID, POWER_BOARD_ID):
            raise BusError(BusError.TIMEOUT, 'sim: no device {}'.format(dev_id))
        if dev_id == HEAD_BOARD_ID:
            start = address - roi.ADDRESS
            if 0 <= start and start + len(data) <= len(self.head_roi):
                self.head_roi[start:start + len(data)] = bytes(data)
        if dev_id in self.positions:
            if address == bus.AX_TORQUE_ENABLE:
                (self.torque.add if data[0] else self.torque.discard)(dev_id)
            elif address == bus.AX_GOAL_POSITION:
                self.positions[dev_id] = data[0] | (data[1] << 8)
                self.torque.add(dev_id)

    def sync_write_positions(self, servos):
        for servo in servos:
            position = servo.desired_position
            if position is None or not 0 <= position <= 1023:
                raise BusError(BusError.RANGE, 'SYNC_WRITE: servo {} desired position out of range: {}'.format(
                    servo.id, position))
        for servo in servos:
            self.positions[servo.id] = servo.desired_position
        self.sync_write_count += 1
        self.torque.update(servo.id for servo in servos)

    def torque_off_all(self):
        self.torque.clear()
