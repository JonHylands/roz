"""Sensors on the head board (id 131) and power board (id 132)."""

import struct

from .interface import BusError
from . import roi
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


class HeadTimingSensor(RobotSensor):
    """The head's own timing, from head firmware version 3 (2026-12-20): the longest it went
    without servicing the bus since the last read (ms), what it was doing then (STEPS), and a
    running count of gaps over 10 ms (wraps at 256). Each read resets the longest, so with the
    group read every cycle this is the worst gap within the cycle."""
    device_id = HEAD_BOARD_ID
    control_table_address = 52
    control_table_size = 4
    MIN_HEAD_VERSION = 3
    STEPS = ('loop', 'front', 'front-left', 'front-right', 'left', 'right', 'flow', 'imu', 'table', 'bus', 'gc', 'roi')

    def __init__(self, robot, name):
        super().__init__(robot, name)
        self.max_gap_ms = None
        self.step = None
        self.long_gaps = None

    def update_from(self, data, index):
        tenths, self.step, self.long_gaps = struct.unpack_from('<HBB', data, index)
        self.max_gap_ms = tenths / 10

    @property
    def step_name(self):
        return self.STEPS[self.step] if self.step is not None and self.step < len(self.STEPS) else self.step


class HeadBusCountsSensor(RobotSensor):
    """The head's bus counts, from head firmware version 4 (2026-12-20): reads it has answered and
    packets it dropped for a bad checksum (any device's), each a running count wrapping at 256.
    Between two good reads the answered count rises by 1, or by 2 if the head answered a read the
    Pi then lost (so a lost read the head never heard leaves it rising by 1)."""
    device_id = HEAD_BOARD_ID
    control_table_address = 56
    control_table_size = 2
    MIN_HEAD_VERSION = 4

    def __init__(self, robot, name):
        super().__init__(robot, name)
        self.reads_answered = None
        self.bad_checksums = None

    def update_from(self, data, index):
        self.reads_answered, self.bad_checksums = data[index], data[index + 1]


class ButtonSensor(RobotSensor):
    # Roz's user button (Jon used it to launch missions before the URC), on the power board's
    # GPIO_A4 3-pin header (Feather A0, pulled up, so pressed reads 0): register 31, as in the
    # Smalltalk. Not the power button, which the board keeps in register 30 (pressed reads 1).
    # The other GPIO headers are A5-A7, registers 32-34.
    device_id = POWER_BOARD_ID
    control_table_address = 31

    def __init__(self, robot, name):
        super().__init__(robot, name)
        self.pressed = False

    def update(self):
        # A failed read keeps the last state (it used to read as not pressed).
        data = self.read(1)
        if data is not None:
            self.pressed = data[0] == 0


class PowerSensor(RobotSensor):
    device_id = POWER_BOARD_ID
    control_table_address = 29

    def __init__(self, robot, name):
        super().__init__(robot, name)
        self.wall = True

    def update(self):
        # A failed read keeps the last state: it used to read as "battery", so the URC's SENSORS
        # screen flickered to battery on a missed reply.
        data = self.read(1)
        if data is not None:
            self.wall = data[0] == 1

    @property
    def status(self):
        return 'wall' if self.wall else 'battery'


class WhiskerSensor(RobotSensor):
    """The shoulder whiskers (work list task 8a): a lever microswitch on each front coxa servo, its
    lever in the pocket between the neck and the front leg, wired ground-signal to the power
    board's GPIO_A5 (left, register 32) and GPIO_A6 (right, 33), pulled up: pressed reads 0. The
    board copies the pins every 100 ms; nothing more is needed from it, because a whisker closes only
    once something has Roz hooked (Jon), and stays closed for seconds.

    Read every READ_EVERY cycles. A side counts as touched after CONFIRM closed reads in a row (a
    glitch on the long wire can't call Roz stuck), and is ignored while Roz could be pressing it
    itself (Jon: as people ignore their head touching their shoulder): the head turned more than
    HEAD_IGNORE degrees toward that side (the escape's scan, the rear look), and for HOLD_READS reads
    after it turns back, while the servo travels. Without switches fitted the pins read open, so this
    never fires."""
    device_id = POWER_BOARD_ID
    control_table_address = 32
    SIDES = ('left', 'right')
    READ_EVERY = 5
    CONFIRM = 2
    HEAD_IGNORE = 30
    HOLD_READS = 6
    MAX_FAILURES = 3   # reads failed in a row before giving up (an old board, or no board)

    def __init__(self, robot, name):
        super().__init__(robot, name)
        self.cycle = 0
        self.failures = 0
        self.disabled = False
        self.pressed = [False, False]   # the switches, as last read
        self.closed_run = [0, 0]        # closed reads in a row
        self.ignored = [False, False]   # pressed, but Roz may be doing it itself
        self.hold = [0, 0]              # reads still to ignore after the head turned back

    def update(self):
        self.cycle += 1
        if self.disabled or self.cycle % self.READ_EVERY:
            return
        try:
            data = self.robot.interface.read_data(self.id, self.offset, 2)
        except BusError as e:
            self.failures += 1
            if self.failures >= self.MAX_FAILURES:
                self.disabled = True
                log('Whiskers: {} reads failed ({}): not reading them again this run'.format(self.failures, e), 'Sensor')
            return
        self.failures = 0
        self.set_pressed([data[0] == 0, data[1] == 0])

    def set_pressed(self, pressed):
        head = getattr(self.robot, 'head', None)
        yaw = head.yaw_degrees() if head is not None else 0.0      # positive: turned right
        for i, side in enumerate(self.SIDES):
            toward = -yaw if side == 'left' else yaw
            if toward > self.HEAD_IGNORE:
                self.hold[i] = self.HOLD_READS
            elif self.hold[i]:
                self.hold[i] -= 1
            was, was_ignored = self.touched(side), self.ignored[i]
            self.pressed[i] = pressed[i]
            self.closed_run[i] = self.closed_run[i] + 1 if pressed[i] else 0
            self.ignored[i] = pressed[i] and self.hold[i] > 0
            if self.ignored[i] and not was_ignored:
                log('Whiskers: {} pressed, ignored: the head is turned that way'.format(side), 'Sensor')
            elif self.touched(side) != was:
                log('Whiskers: {} {}'.format(side, 'touched' if not was else 'let go'), 'Sensor')

    def touched(self, side):
        i = self.SIDES.index(side)
        return self.closed_run[i] >= self.CONFIRM and not self.ignored[i]

    def touched_side(self):
        """'left', 'right', 'both' or None."""
        sides = [side for side in self.SIDES if self.touched(side)]
        return None if not sides else sides[0] if len(sides) == 1 else 'both'

    def log_value(self):
        """For the cycle log: [left, right], 0 open, 1 pressed, 2 pressed but ignored; None if neither."""
        if not any(self.pressed):
            return None
        return [2 if self.ignored[i] else int(self.pressed[i]) for i in range(2)]


class SensorGroup(RobotSensor):
    """Reads several consecutive sensors on one board with a single bus read.

    Sensors must be added in control table order.
    """
    device_id = HEAD_BOARD_ID
    control_table_address = 26
    control_table_size = 20

    VERSION_ADDRESS = 2   # the head's firmware version
    # The head answers in about 2.3 ms, but once a second or so in up to about 8 ms (2026-12-20,
    # on the bench), close to the bus's default 10 ms timeout. A cycle's work takes about 7 ms of
    # its 20, so wait longer here rather than lose the cycle's sensors.
    READ_TIMEOUT_MS = 15

    def __init__(self, robot, name, sensors=(), extra=()):
        """extra: sensors read only from a head with at least their MIN_HEAD_VERSION (an older
        head refuses a read past the end of its table, which would lose the whole group)."""
        super().__init__(robot, name)
        self.sensors = list(sensors)
        self.extra = list(extra)
        self.head_version = None    # read once, on the first update after connecting
        self.reading = None         # the sensors this group reads: set with head_version
        self.last_ok = None  # did the latest read succeed (for the cycle log)
        self.roi = {}               # {sensor: (centre, size)} set on the head from Roz.RANGE_ROI

    def _check_version(self):
        try:
            self.head_version = self.robot.interface.read_data(self.id, self.VERSION_ADDRESS, 1)[0]
        except BusError as e:
            log('ERROR reading the head firmware version - {} (trying again next cycle)'.format(e), 'Sensor')
            return False
        # Only a run of them from the start: they must be consecutive in the control table.
        self.reading = list(self.sensors)
        for sensor in self.extra:
            if self.head_version < sensor.MIN_HEAD_VERSION:
                break
            self.reading.append(sensor)
        self.size = sum(s.control_table_size for s in self.reading)
        log('Head firmware version {}{}'.format(
            self.head_version, ''.join(' (no {}: needs {})'.format(s.name.lower(), s.MIN_HEAD_VERSION)
                                       for s in self.extra if s not in self.reading)), 'Sensor')
        self._set_roi()
        return True

    def _set_roi(self):
        """Give the range sensors the regions of interest in Roz.RANGE_ROI (task 4), then read back
        what the head has: one not from RANGE_ROI (left by tools/range_roi.py) is logged too. The
        head starts with the whole array, so with an empty RANGE_ROI nothing is written."""
        wanted = getattr(self.robot, 'RANGE_ROI', None) or {}
        if self.head_version < roi.MIN_HEAD_VERSION:
            if wanted:
                log('WARNING: head firmware {} has no range ROI (needs {}): the sensors see the whole array'.format(
                    self.head_version, roi.MIN_HEAD_VERSION), 'Sensor')
            return
        interface = self.robot.interface
        for sensor, text in wanted.items():
            try:
                roi.write(interface, self.id, sensor, roi.parse(text))
            except (ValueError, BusError) as e:
                log('ERROR setting the {} range ROI to {} - {}'.format(sensor, text, e), 'Sensor')
        try:
            actual = roi.read_all(interface, self.id)
        except BusError as e:
            log('ERROR reading the range ROI - {}'.format(e), 'Sensor')
            return
        self.roi = {name: value for name, value in actual.items() if value != roi.DEFAULT}
        for name, value in self.roi.items():
            log('{} range ROI: {}{}'.format(name, roi.describe(*value), '' if name in wanted else
                                            ' (not from RANGE_ROI: left by tools/range_roi.py --keep?)'), 'Sensor')

    def update(self):
        if self.head_version is None and not self._check_version():
            self.reading, self.size = self.sensors, self.control_table_size
        try:
            data = self.robot.interface.read_data(self.id, self.offset, self.size, timeout_ms=self.READ_TIMEOUT_MS)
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
        self.head_timing = HeadTimingSensor(robot, 'Head timing')
        self.head_bus_counts = HeadBusCountsSensor(robot, 'Head bus counts')
        self.button = ButtonSensor(robot, 'Button')
        self.power = PowerSensor(robot, 'Power')
        self.whiskers = WhiskerSensor(robot, 'Whiskers')
        self.location_manager = LocationManager(robot)
        self.sensor_group = SensorGroup(robot, 'Range', [
            self.front_range, self.front_left_range, self.front_right_range,
            self.left_range, self.right_range, self.imu, self.flow], extra=[self.flow_quality, self.head_timing, self.head_bus_counts])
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
        self.whiskers.update()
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
        t = self.head_timing
        if t.max_gap_ms is not None:
            summary += ' head gap: {} ms ({}), over 10 ms: {}'.format(t.max_gap_ms, t.step_name, t.long_gaps)
        return summary
