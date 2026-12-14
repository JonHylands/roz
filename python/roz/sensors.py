"""Sensors on the head board (id 131) and power board (id 132)."""

import struct

from .interface import BusError
from .log import log
from .support import Point, RingBuffer, millis, st_round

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

    def __init__(self, robot, name):
        super().__init__(robot, name, offset=self.ADDRESSES[name])
        self.range = None
        self.history = RingBuffer(5)

    def set_range(self, value):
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
        # Note: a plain average misbehaves when yaw wraps between 359 and 0.
        if self.yaw_history.is_empty():
            return -10000
        return st_round(self.yaw_history.average())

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
    # Smalltalk uses the bus default of 10 ms. Python on the Pi Zero sometimes takes just over that
    # to get the head board's reply (~1% of reads timed out); 30 ms gave no failures, worst ~15 ms.
    read_timeout_ms = 30

    def __init__(self, robot, name, sensors=()):
        super().__init__(robot, name)
        self.sensors = list(sensors)

    def update(self):
        try:
            data = self.robot.interface.read_data(self.id, self.offset, self.control_table_size,
                                                  timeout_ms=self.read_timeout_ms)
        except BusError as e:
            log('ERROR reading sensor group data - {}'.format(e), 'Sensor')
            return
        index = 0
        for sensor in self.sensors:
            sensor.update_from(data, index)
            index += sensor.control_table_size


class LocationManager:
    """Dead reckoning from commanded forward speed and IMU heading."""

    def __init__(self, robot):
        self.robot = robot
        self.reset()

    def reset(self):
        self.position = Point(0.0, 0.0)
        self.last_update_time = None

    def update(self):
        if self.robot.direct_heading is None:
            return
        now = millis()
        if self.last_update_time is None:
            self.last_update_time = now
            return
        delta = now - self.last_update_time
        self.last_update_time = now
        distance_per_second = self.robot.motion.forward_speed * 2  # 2 gait cycles per second
        self.update_position_from(delta / 1000.0 * distance_per_second)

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
