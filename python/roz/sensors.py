"""Sensors on the head board (id 131) and power board (id 132)."""

import struct

from .interface import BusError
from .log import log
from .support import Point, RingBuffer, mean_heading, st_round

HEAD_BOARD_ID = 131
POWER_BOARD_ID = 132


class RobotSensor:
    device_id = None
    control_table_address = None
    control_table_size = 0

    def __init__(self, robot, name, device_id=None, offset=None):
        self.robot = robot
        self.name = name
        self.id = self.device_id if device_id is None else device_id
        self.offset = self.control_table_address if offset is None else offset

    def read(self, size):
        """Read this sensor's registers, or log and return None on a bus error."""
        try:
            return self.robot.interface.read_data(self.id, self.offset, size)
        except BusError as e:
            log('Error reading {} sensor: {}'.format(self.name, e), 'Sensor')
            return None

    def __repr__(self):
        return '{}({})'.format(type(self).__name__, self.name)


class RangeSensor(RobotSensor):
    device_id = HEAD_BOARD_ID
    control_table_size = 2
    ADDRESSES = {'Front': 26, 'FrontLeft': 28, 'FrontRight': 30, 'Left': 32, 'Right': 34}
    # The head reports NO_TARGET when the sensor marks a reading invalid: usually nothing within
    # range (head/main.py RANGE_NO_TARGET). Head firmware from before 2026-12-19 reported those as 0
    # (or a random far value), so 0 means the same. Either reads as OUT_OF_RANGE, the short mode's
    # reach: "nothing there" to every threshold, as the sim reports it (robustness only: the
    # Smalltalk used the number as it came, and a 0 looked like an obstacle against the nose).
    NO_TARGET = 0xFFFF
    OUT_OF_RANGE = 1300

    def __init__(self, robot, name):
        super().__init__(robot, name, offset=self.ADDRESSES[name])
        self.range = None
        self.raw = None  # the latest reading, before averaging
        self.no_target = False  # True if the latest reading was "nothing there"
        self.history = RingBuffer(5)

    def set_range(self, value):
        self.no_target = value in (self.NO_TARGET, 0)
        if self.no_target:
            value = self.OUT_OF_RANGE
        self.raw = value
        self.history.add(value)
        self.range = st_round(self.history.average())

    def update(self):
        data = self.read(2)
        if data is not None:
            self.update_from(data, 0)

    def update_from(self, data, index):
        self.set_range(struct.unpack_from('<H', data, index)[0])


class IMUSensor(RobotSensor):
    device_id = HEAD_BOARD_ID
    control_table_address = 36
    control_table_size = 6
    calibration_control_table_address = 46

    def __init__(self, robot, name):
        super().__init__(robot, name)
        self.pitch = None
        self.roll = None
        self.yaw = None
        self.yaw_history = RingBuffer(10)

    def average_yaw(self):
        """The last 10 yaw readings averaged as headings (task 6a). The Smalltalk averaged the plain
        numbers, so readings either side of 0 (359, 1) averaged to about 180."""
        if self.yaw_history.is_empty():
            return -10000
        return st_round(mean_heading(self.yaw_history)) % 360

    def update(self):
        data = self.read(6)
        if data is not None:
            self.update_from(data, 0)

    def update_from(self, data, index):
        self.pitch, self.roll, self.yaw = struct.unpack_from('<hhh', data, index)
        self.yaw_history.add(self.yaw)

    def start_calibration(self):
        try:
            self.robot.interface.write_u8(self.id, self.calibration_control_table_address, 1)
        except BusError as e:
            log('Error starting imu calibration: {}'.format(e), 'Sensor')


class FlowSensor(RobotSensor):
    device_id = HEAD_BOARD_ID
    control_table_address = 42
    control_table_size = 4

    def __init__(self, robot, name):
        super().__init__(robot, name)
        self.x = None
        self.y = None

    def update(self):
        data = self.read(4)
        if data is not None:
            self.update_from(data, 0)

    def update_from(self, data, index):
        self.x, self.y = struct.unpack_from('<hh', data, index)


class FlowQualitySensor(RobotSensor):
    """How far the flow can be trusted (task 5), from head firmware version 2 (2026-12-20): the
    last read's surface quality (SQUAL), counts of the head's flow reads and of those it rejected
    for low SQUAL (each wraps at 256: a rejected read's motion is lost, so a high share of
    rejects makes the flow read short), and the last read's shutter (exposure: higher on darker
    floors). Register 46 (IMU calibrate) sits between flow and these, so the group skips it."""
    device_id = HEAD_BOARD_ID
    control_table_address = 46
    control_table_size = 6
    MIN_HEAD_VERSION = 2

    def __init__(self, robot, name):
        super().__init__(robot, name)
        self.squal = None
        self.reads = None
        self.rejects = None
        self.shutter = None

    def update_from(self, data, index):
        self.squal, self.reads, self.rejects, self.shutter = struct.unpack_from('<BBBH', data, index + 1)


class ButtonSensor(RobotSensor):
    device_id = POWER_BOARD_ID
    control_table_address = 31

    def __init__(self, robot, name):
        super().__init__(robot, name)
        self.pressed = False

    def update(self):
        data = self.read(1)
        self.pressed = data is not None and data[0] == 0


class PowerSensor(RobotSensor):
    device_id = POWER_BOARD_ID
    control_table_address = 29

    def __init__(self, robot, name):
        super().__init__(robot, name)
        self.wall = True

    def update(self):
        data = self.read(1)
        self.wall = data is not None and data[0] == 1

    @property
    def status(self):
        return 'wall' if self.wall else 'battery'


class SensorGroup(RobotSensor):
    """Reads several consecutive sensors on one board with a single bus read.

    Sensors must be added in control table order.
    """
    device_id = HEAD_BOARD_ID
    control_table_address = 26
    control_table_size = 20

    VERSION_ADDRESS = 2   # the head's firmware version

    def __init__(self, robot, name, sensors=(), extra=()):
        """extra: sensors read only from a head with at least their MIN_HEAD_VERSION (an older
        head refuses a read past the end of its table, which would lose the whole group)."""
        super().__init__(robot, name)
        self.sensors = list(sensors)
        self.extra = list(extra)
        self.head_version = None    # read once, on the first update after connecting
        self.reading = None         # the sensors this group reads: set with head_version
        self.last_ok = None  # did the latest read succeed (for the cycle log)

    def _check_version(self):
        try:
            self.head_version = self.robot.interface.read_data(self.id, self.VERSION_ADDRESS, 1)[0]
        except BusError as e:
            log('ERROR reading the head firmware version - {} (trying again next cycle)'.format(e), 'Sensor')
            return False
        self.reading = self.sensors + [s for s in self.extra if self.head_version >= s.MIN_HEAD_VERSION]
        self.size = sum(s.control_table_size for s in self.reading)
        log('Head firmware version {}{}'.format(
            self.head_version, '' if len(self.reading) > len(self.sensors) else ' (no flow quality: needs 2)'), 'Sensor')
        return True

    def update(self):
        if self.head_version is None and not self._check_version():
            self.reading, self.size = self.sensors, self.control_table_size
        try:
            data = self.robot.interface.read_data(self.id, self.offset, self.size)
        except BusError as e:
            self.last_ok = False
            log('ERROR reading sensor group data - {}'.format(e), 'Sensor')
            return
        self.last_ok = True
        index = 0
        for sensor in self.reading:
            sensor.update_from(data, index)
            index += sensor.control_table_size


class LocationManager:
    """Dead reckoning from commanded forward speed and IMU heading.

    Counted per gait step, from the gait itself (task 6b). Each foot pushes back its whole stride,
    `forward_speed` mm, over half the gait cycle (`push_step_count` steps), and the diagonal pairs
    take turns, so the body moves forward_speed / push_step_count mm every step: 2 x forward_speed
    per gait cycle, or 2.5 x forward_speed per second for the 40-step Amble. (The Smalltalk used
    forward_speed x 2 per second of wall time, 20% short.) Slip is not counted; task 6c measures it.
    """

    def __init__(self, robot):
        self.robot = robot
        self.reset()

    def reset(self):
        self.position = Point(0.0, 0.0)

    def update(self):
        """Called once per cycle, before the gait takes its step."""
        robot = self.robot
        gait = getattr(robot, 'gait', None)
        if robot.direct_heading is None or gait is None or not getattr(robot, 'run_ik', False):
            return
        self.update_position_from(robot.motion.forward_speed / gait.push_step_count)
        side = robot.motion.side_speed
        if side:    # sidestepping (the escape, task 8; the Smalltalk never moved sideways)
            self.position = self.position + Point.polar(side / gait.push_step_count, robot.direct_heading + 90)

    def update_position_from(self, distance_covered):
        self.position = self.position + Point.polar(distance_covered, self.robot.direct_heading)

    def __repr__(self):
        return 'LocationManager({:.2f}, {:.2f})'.format(self.position.x, self.position.y)


class SensorManager:

    def __init__(self, robot):
        self.robot = robot
        self.front_range = RangeSensor(robot, 'Front')
        self.front_left_range = RangeSensor(robot, 'FrontLeft')
        self.front_right_range = RangeSensor(robot, 'FrontRight')
        self.left_range = RangeSensor(robot, 'Left')
        self.right_range = RangeSensor(robot, 'Right')
        self.imu = IMUSensor(robot, 'IMU')
        self.flow = FlowSensor(robot, 'Flow')
        self.flow_quality = FlowQualitySensor(robot, 'Flow quality')
        self.button = ButtonSensor(robot, 'Button')
        self.power = PowerSensor(robot, 'Power')
        self.location_manager = LocationManager(robot)
        self.sensor_group = SensorGroup(robot, 'Range', [
            self.front_range, self.front_left_range, self.front_right_range,
            self.left_range, self.right_range, self.imu, self.flow], extra=[self.flow_quality])
        # The Smalltalk version had button and power polling switched off in the main
        # loop (missions start and stop from the URC instead). Set this True to re-enable.
        self.poll_button_and_power = False

    @property
    def range_sensors(self):
        return [self.left_range, self.front_left_range, self.front_range,
                self.front_right_range, self.right_range]

    def update(self):
        self.sensor_group.update()
        self.location_manager.update()
        if self.poll_button_and_power:
            self.button.update()
            self.power.update()

    def obstacle_description(self):
        # The Smalltalk version stubbed this out; the URC just displays the string.
        return '-----'

    def sensor_summary(self):
        summary = 'F: {} FL: {} FR: {} L: {} R: {} IMU yaw: {} Flow x: {} y: {}'.format(
            self.front_range.range, self.front_left_range.range, self.front_right_range.range,
            self.left_range.range, self.right_range.range, self.imu.average_yaw(),
            self.flow.x, self.flow.y)
        q = self.flow_quality
        if q.squal is not None:
            summary += ' SQUAL: {} shutter: {} reads: {} rejects: {}'.format(q.squal, q.shutter, q.reads, q.rejects)
        return summary
