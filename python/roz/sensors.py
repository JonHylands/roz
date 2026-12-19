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

    def __init__(self, robot, name, sensors=()):
        super().__init__(robot, name)
        self.sensors = list(sensors)
        self.last_ok = None  # did the latest read succeed (for the cycle log)

    def update(self):
        try:
            data = self.robot.interface.read_data(self.id, self.offset, self.control_table_size)
        except BusError as e:
            self.last_ok = False
            log('ERROR reading sensor group data - {}'.format(e), 'Sensor')
            return
        self.last_ok = True
        index = 0
        for sensor in self.sensors:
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
        self.button = ButtonSensor(robot, 'Button')
        self.power = PowerSensor(robot, 'Power')
        self.location_manager = LocationManager(robot)
        self.sensor_group = SensorGroup(robot, 'Range', [
            self.front_range, self.front_left_range, self.front_right_range,
            self.left_range, self.right_range, self.imu, self.flow])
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
        return 'F: {} FL: {} FR: {} L: {} R: {} IMU yaw: {} Flow x: {} y: {}'.format(
            self.front_range.range, self.front_left_range.range, self.front_right_range.range,
            self.left_range.range, self.right_range.range, self.imu.average_yaw(),
            self.flow.x, self.flow.y)
