"""Robot model: servos, joints, legs, gait, kinematics and the main run loop."""

import math
import random
import struct
import subprocess
import time

from . import interface as bus
from . import limits
from .interface import BioloidInterface, BusError
from .log import log, log_exception
from .network import NetworkLight, PhoneClock
from .sensors import HEAD_BOARD_ID, SensorManager
from .support import (IKSolution, Metro, Motion, Orientation, Point3D, clamp,
                      round_to, s_curve_factors, st_round)


# =============================================================================
#   Servos and joints
# =============================================================================

class Servo:
    """A physical Robotis servo (AX-12)."""

    def __init__(self, servo_id, resolution=1024):
        self.id = servo_id
        self.position = None           # last read present position
        self.desired_position = None   # goal position for the next sync write
        self.temperature = None
        self.voltage = None            # last read, volts (Robot.read_next_servo_health)
        self.set_resolution(resolution)

    def set_resolution(self, resolution):
        self.resolution = resolution
        servo_full_degrees = 300
        # radians -> servo units
        self.conversion_ratio = 180 / math.pi * (resolution - 1) / servo_full_degrees

    def angle_to_position(self, angle):
        return int(angle * self.conversion_ratio)

    def position_to_angle(self, position):
        return position / self.conversion_ratio

    def update_position(self, interface):
        try:
            self.position = interface.read_u16(self.id, bus.AX_PRESENT_POSITION)
        except BusError as e:
            log('ERROR Updating servo position {} - {}'.format(self.id, e))

    def set_led(self, interface, on):
        try:
            interface.write_u8(self.id, bus.AX_LED, 1 if on else 0)
        except BusError as e:
            log('ERROR setting LED for {} - {}'.format(self.id, e))

    def flash_led(self, interface):
        self.set_led(interface, True)
        time.sleep(0.5)
        self.set_led(interface, False)

    def __repr__(self):
        return 'Servo({})'.format(self.id)


class RobotJoint:
    """The robot's view of a joint; maps body angles to servo positions."""

    def __init__(self, name, servo_id, min_position, max_position, resolution, neutral_position, sign):
        self.name = name
        self.servo = Servo(servo_id, resolution)
        self.min = min_position
        self.max = max_position
        # neutral is defined in servo units, but kept in (servo-space) radians
        self.neutral = self.servo.position_to_angle(neutral_position)
        self.sign = sign
        self.length = 0
        self.clamped = False   # the last angle_to_position hit a joint limit (the IK tests report it)

    def angle_to_position(self, angle):
        """Neutral-relative body angle (radians) to a clamped absolute servo position."""
        servo_position = self.servo.angle_to_position(self.sign * angle + self.neutral)
        self.clamped = not self.min <= servo_position <= self.max
        return clamp(servo_position, self.min, self.max)

    def position_to_angle(self, position):
        return (self.servo.position_to_angle(position) - self.neutral) * self.sign

    def set_next_position(self, position):
        self.servo.desired_position = st_round(position)

    def __repr__(self):
        return 'RobotJoint({})'.format(self.name)


# =============================================================================
#   Appendages
# =============================================================================

class RobotAppendage:

    def __init__(self, name, joints, robot=None):
        self.name = name
        self.joints = list(joints)
        self.robot = robot
        self.end_position = Point3D()
        self.x_sign = None
        self.y_sign = None

    def joint_named(self, name):
        for joint in self.joints:
            if joint.name == name:
                return joint
        return None

    def do_ik(self):
        pass


class RobotHead(RobotAppendage):
    # Head yaw in servo units: 1024 over 300 degrees. HEAD_YAW_SIGN converts to the heading frame
    # (positive = right, as RANGE_ANGLES): -1 says a higher position turns the head left. That is
    # inferred from the old rPi scan putting its readings in right, front, left order, and checked
    # on the robot 2026-12-16 (tools/jointcheck.py: Head Yaw 661 turns the head left).
    YAW_CENTRE = 511
    YAW_DEGREES_PER_UNIT = 300 / 1024
    YAW_SIGN = -1

    PITCH_CENTRE = 511

    def __init__(self, name, joints, robot=None):
        super().__init__(name, joints, robot)
        self.yaw_position = self.YAW_CENTRE   # the scan sweeps this; everything else leaves it centred
        self.pitch_position = self.PITCH_CENTRE   # only the IK tests move it (not in the Smalltalk)

    def yaw_degrees(self, position=None):
        """Head yaw from the body's heading, in degrees (positive = right), for a servo position."""
        p = self.yaw_position if position is None else position
        return self.YAW_SIGN * (p - self.YAW_CENTRE) * self.YAW_DEGREES_PER_UNIT

    def do_ik(self):
        for joint in self.joints:
            position = self.yaw_position if joint.name == 'Head Yaw' else self.pitch_position
            joint.servo.desired_position = clamp(position, joint.min, joint.max)


class RobotTail(RobotAppendage):
    # Curling the tail's last segment sideways while turning in place, toward the inside of the turn,
    # and while stepping sideways, toward the trailing side (Jon), keeps its tip (322 mm behind the centre) from sweeping into chair legs. CURL_UNITS is how
    # far Tail End moves from 511 when fully curled to the right (a higher position bends it right:
    # checked on the robot 2026-12-16); curling left is the same the other way. 300 units (about
    # 88 degrees) cleared the rear legs on the stand (2026-12-16), but turning in place on the floor
    # (2026-12-19) the inside rear leg touched the tail at the end of its back swing: 240 (about 70
    # degrees), to be checked on the robot.
    CURL_UNITS = 240
    CURL_STEP = 0.05        # fraction of the full curl per cycle (0.4 s to curl or straighten)

    def __init__(self, name, joints, robot=None):
        super().__init__(name, joints, robot)
        self.curl = 0.0          # -1 fully curled left .. 0 straight .. 1 fully curled right
        self.curl_target = 0.0
        self.base_offset = 0     # servo units from 511 for each segment: only the IK tests set them
        self.end_offset = 0      # (not in the Smalltalk)

    def do_ik(self):
        if self.curl_target > self.curl:
            self.curl = min(self.curl_target, self.curl + self.CURL_STEP)
        elif self.curl_target < self.curl:
            self.curl = max(self.curl_target, self.curl - self.CURL_STEP)
        for joint in self.joints:
            if joint.name == 'Tail End':
                position = 511 + self.end_offset
                if self.CURL_UNITS:
                    position = int(round(position + self.CURL_UNITS * self.curl))
            else:
                position = 511 + self.base_offset
            joint.servo.desired_position = st_round(clamp(position, joint.min, joint.max))


class RozLeg(RobotAppendage):
    """A 3DOF coxa/femur/tibia leg."""

    def __init__(self, name, joints, x_sign, y_sign, end_position):
        super().__init__(name, joints)
        self.x_sign = x_sign
        self.y_sign = y_sign
        self.end_position = end_position
        self.gait = None
        self.gait_generator = None
        self.out_of_reach = False   # the last IK asked for a foot the leg can't reach
        self.reach = None           # the last IK's hip-to-foot distance past the coxa, mm (roz/bodylimits.py)
        # Moves the foot from where the gait puts it, in the body frame (x forward, y right, z down,
        # mm): only the dances set it, to lift and wave a leg (not in the Smalltalk).
        self.foot_offset = Point3D()
        # Raising the whole leg (the dances): 0 the IK's leg .. 1 the leg pointing almost straight up,
        # the femur RAISED_FEMUR_DEG above level and the knee RAISED_KNEE_DEG open (past straight,
        # so the tibia tips on up), blended joint by joint; raise_wave turns the coxa (degrees, +
        # swings the foot forward) as it's raised. Jon's idea: flip the tibia up.
        self.raise_amount = 0.0
        self.raise_wave = 0.0

    @property
    def coxa_joint(self):
        return self.joint_named(self.name + ' Coxa')

    @property
    def femur_joint(self):
        return self.joint_named(self.name + ' Femur')

    @property
    def tibia_joint(self):
        return self.joint_named(self.name + ' Tibia')

    def do_ik(self):
        self.gait_generator.do_step()
        request = self.robot.do_body_ik(self)
        solution = self.do_leg_ik(request)
        if self.raise_amount:
            solution = self.raised(solution)
        self.coxa_joint.set_next_position(solution.coxa)
        self.femur_joint.set_next_position(solution.femur)
        self.tibia_joint.set_next_position(solution.tibia)

    RAISED_FEMUR_DEG = 70
    RAISED_KNEE_DEG = 190

    def raised(self, solution):
        """The IK's solution blended raise_amount of the way to the leg raised up."""
        a = self.raise_amount
        coxa, femur, tibia = self.coxa_joint, self.femur_joint, self.tibia_joint
        up = IKSolution(
            coxa=coxa.angle_to_position(coxa.position_to_angle(solution.coxa) + math.radians(self.raise_wave)),
            femur=femur.angle_to_position(math.radians(self.RAISED_FEMUR_DEG)),
            tibia=tibia.angle_to_position(math.radians(self.RAISED_KNEE_DEG) - math.pi / 2))
        return IKSolution(coxa=solution.coxa + (up.coxa - solution.coxa) * a,
                          femur=solution.femur + (up.femur - solution.femur) * a,
                          tibia=solution.tibia + (up.tibia - solution.tibia) * a)

    def do_leg_ik(self, request):
        gait_end, foot = self.gait_generator.end_position, self.foot_offset
        x = self.x_sign * (self.end_position.x + gait_end.x + foot.x + request.x)
        y = self.y_sign * (self.end_position.y + gait_end.y + foot.y + request.y)
        z = self.end_position.z + gait_end.z + foot.z + request.z
        coxa, femur, tibia = self.coxa_joint, self.femur_joint, self.tibia_joint

        # First, make this a 2DOF problem by solving the coxa.
        answer = IKSolution()
        answer.coxa = coxa.angle_to_position(math.atan2(x, y))
        true_x = st_round(math.sqrt(x * x + y * y)) - coxa.length
        im = st_round(math.sqrt(true_x * true_x + z * z))  # length of the imaginary leg
        self.reach = im

        # Femur angle above the horizon...
        q1 = -math.atan2(z, true_x)
        d1 = femur.length ** 2 - tibia.length ** 2 + im ** 2
        d2 = 2 * femur.length * im
        self.out_of_reach = not -1.0 <= d1 / d2 <= 1.0
        q2 = math.acos(clamp(d1 / d2, -1.0, 1.0))
        answer.femur = femur.angle_to_position(q1 + q2)

        # ...and tibia angle from the femur (the committed Roz-Jon.105 formula). The Nov 2025
        # image edit used q2 - pi/2 here, which put every tibia ~150 units out on the real robot.
        d1 = femur.length ** 2 - im ** 2 + tibia.length ** 2
        d2 = 2 * tibia.length * femur.length
        answer.tibia = tibia.angle_to_position(math.acos(clamp(d1 / d2, -1.0, 1.0)) - math.pi / 2)
        return answer

    def __repr__(self):
        return 'RozLeg({})'.format(self.name)


# =============================================================================
#   Gait
# =============================================================================

def signed_ax(raw):
    """An AX-12 speed or load register as a signed number: bits 0-9 the size, bit 10 the direction
    (set = clockwise, negative here). 1028 is 4 the other way."""
    return -(raw & 0x3FF) if raw & 0x400 else raw & 0x3FF


def generate_step_positions(length, height, count):
    """Foot path for one gait cycle, as (x, y) pairs with x in [-length/2, length/2].

    The foot lifts along a half ellipse from full back to full forward (equal
    arc-length spacing), then pushes straight back along the ground in `count` steps.
    """
    half_length = length / 2
    ts = [i * 0.01 for i in range(int((math.pi / 2) / 0.01) + 1)]

    def arc(t):
        return math.sqrt((half_length * math.sin(t)) ** 2 + (height * math.cos(t)) ** 2)

    circumference = sum(arc(t) for t in ts)
    points = []
    next_point = 0
    half_step_count = count / 2
    run = 0.0
    for t in ts:
        if half_step_count * run / circumference >= next_point:
            points.append((round_to(-half_length * math.cos(t), 0.01), round_to(height * math.sin(t), 0.01)))
            next_point += 1
        run += arc(t)
    points += [(-x, y) for x, y in reversed(points)]
    step_length = length / count
    x = points[-1][0]
    for _ in range(count):
        x -= step_length
        points.append((round_to(x, 0.01), 0))
    return points


class GaitGenerator:

    def __init__(self, name, gait):
        self.name = name
        self.gait = gait
        self.first_step = 0
        self.step_index = 0
        self.end_position = Point3D()
        self.generated_steps = generate_step_positions(2.0, 1.0, gait.step_count // 2)

    def do_step(self):
        gait = self.gait
        motion = gait.robot.motion
        self.step_index = (gait.step + self.first_step) % gait.step_count
        end = self.end_position
        if motion.is_moving() or gait.finishing:
            sx, sy = self.generated_steps[self.step_index]
            end.x = sx * motion.forward_speed / 2
            end.y = sx * motion.side_speed / 2
            end.z = sy * -gait.lift_height
            end.r = sx * motion.rotation_speed / 2
        else:
            end.x = end.y = end.z = end.r = 0

    def __repr__(self):
        return 'GaitGenerator({})'.format(self.name)


class Gait:

    def __init__(self, robot, name, step_count, lift_height):
        self.robot = robot
        self.name = name
        self.step_count = step_count
        self.push_step_count = step_count // 2
        self.lift_height = lift_height
        self.step = 0
        self.finishing = False  # keep stepping at any speed while the mission-end ramp runs
        self.generators = {leg_name: GaitGenerator(leg_name, self) for leg_name in robot.leg_names}

    def generator_named(self, name):
        return self.generators[name]

    def do_step(self):
        self.step = (self.step + 1) % self.step_count

    def do_step_back(self):
        self.step = (self.step - 1) % self.step_count

    def __repr__(self):
        return 'Gait({})'.format(self.name)


# =============================================================================
#   Pose transitions
# =============================================================================

class PoseTransition:
    """A slow-in/slow-out move to a pose, run one step per navigator cycle."""

    def __init__(self, robot, end_pose, cycle_count):
        self.robot = robot
        self.end_pose = list(end_pose)
        self.cycles_left = cycle_count
        self.servos = robot.servos
        robot.update_servo_positions()
        self.slice_factors = s_curve_factors(cycle_count)[:-1]
        self.current_pose = [float(s.position) for s in self.servos]
        self.deltas = [end - cur for end, cur in zip(self.end_pose, self.current_pose)]
        self.cycle_index = 0

    @property
    def finished(self):
        return self.cycles_left == 0

    def execute(self):
        if self.finished:
            return
        factor = self.slice_factors[self.cycle_index]
        for index, servo in enumerate(self.servos):
            self.current_pose[index] += self.deltas[index] * factor
            servo.desired_position = st_round(self.current_pose[index])
        self.robot.sync_servos(self.servos)
        self.cycle_index += 1
        self.cycles_left -= 1


# =============================================================================
#   Robot
# =============================================================================

class Robot:
    # Navigation constants
    MAX_FORWARD_SPEED = 120
    START_FORWARD_SPEED = MAX_FORWARD_SPEED * 0.2
    FORWARD_ROT_Z = 0.0  # offsets any tendency to turn while walking straight
    FRONT_OBSTACLE_TURN_LEFT_SPEED = 0.5
    FRONT_OBSTACLE_TURN_RIGHT_SPEED = -FRONT_OBSTACLE_TURN_LEFT_SPEED
    SIDE_OBSTACLE_TURN_LEFT_SPEED = 0.15
    SIDE_OBSTACLE_TURN_RIGHT_SPEED = -SIDE_OBSTACLE_TURN_LEFT_SPEED
    FRONT_SENSOR_OBSTACLE = 250
    FRONT_SENSOR_CLEAR_OBSTACLE = 300   # avoidance ends once the front reads this (hysteresis; the
                                        # Smalltalk defined it but ended at FRONT_SENSOR_OBSTACLE)
    SIDE_SENSOR_OBSTACLE = 250
    # The range sensors' regions of interest, set on the head when Roz connects (head firmware 5):
    # sensor name ('Front', 'FrontLeft', ...) to a preset in roz/roi.py or WIDTHxHEIGHT@CENTRE.
    # Sensors not named keep the whole array. The front's card test (tools/range_roi.py, 2026-12-20,
    # task 4): the SPAD table's 'bottom' half looks down (a card slid up from below showed there
    # first), so the front uses its 'top' half, 16 x 8. Against a wall at 955 mm it reads as steadily
    # as the whole array (about 3.5 mm standard deviation either way, with the 15 ms timing budget).
    # The 45-degree sensors are mounted the same way, in the same board orientation (Jon), so the
    # same half. The side sensors keep the whole array.
    RANGE_ROI = {'Front': 'top', 'FrontLeft': 'top', 'FrontRight': 'top'}
    MIN_VOLTAGE = 9.6
    # Low voltage ends a run only after this many low readings in a row (not in the Smalltalk, which
    # stopped on the first). The watchdog reads a different servo every 2 s, each at its own connector
    # under its own load, so one reading can dip alone: one of 9.4 V (from 12.1 V the reading before)
    # ended two runs on wall power on 2026-12-15. Three in a row is about 6 s across three servos; a
    # battery really going flat reads low on all of them.
    LOW_VOLTAGE_READINGS = 3
    MAX_TEMPERATURE = 85

    CYCLE_TIME_MS = 20
    TELEMETRY_INTERVAL_MS = 100
    # The URC's SENSORS screen, between missions: sensors at 10 Hz, servo health at 2 Hz.
    SENSORS_INTERVAL_MS = 100
    SERVOS_INTERVAL_MS = 500
    POSE_SERVO_IDS = ()         # servos whose positions pose the drawing seen from above (subclasses set it)
    BASIC_TRANSITION_MS = 2000
    # Mission end: finish the step, lie down in two stages, then torque off.
    LIE_DOWN_FOLD_MS = 1500     # stage 1: femurs and tibias; coxas, head and tail stay put
    LIE_DOWN_TUCK_MS = 1000     # stage 2: coxas, head and tail (the head would hit a front leg in stage 1)
    LYING_POSE = None           # servo positions, ids 1..SERVO_COUNT (subclasses set it)

    # Subclass definition
    SERVO_COUNT = 0
    JOINT_DEFINITIONS = {}
    # Measured joint limits (roz/limits.py, tools/calibrate_limits.py), over the estimates in
    # JOINT_DEFINITIONS when the file exists. None: the estimates only (the tests use that).
    JOINT_LIMITS_FILE = limits.LIMITS_FILE

    def __init__(self, port_name=bus.DEFAULT_PORT, urc_port_name=None, interface=None, urc_web_port=None,
                 urc_web_dir=None, urc_video_dir=None):
        self.port_name = port_name
        self.urc_port_name = urc_port_name
        self.urc_web_port = urc_web_port   # serve the web URC on this port (roz/urc_web.py), or None
        self.urc_web_dir = urc_web_dir
        self.urc_video_dir = urc_video_dir  # where the web URC's camera pane sends its recordings
        self.interface = interface
        self.urc_interface = None
        from .control import URCControl
        self.urc_control = URCControl(self.send_to_urc, self.on_urc_handover, open_pages=self.open_web_pages)
        self.urc_web = None
        self.joints = {name: RobotJoint(name, *definition) for name, definition in self.JOINT_DEFINITIONS.items()}
        self.joint_limits = limits.JointLimits.load(self.JOINT_LIMITS_FILE)
        if self.joint_limits is not None:
            measured = self.joint_limits.apply(self.joints)
            log('Joint limits: {} measured, {} interference tables, margin {}'.format(
                len(measured), len(self.joint_limits.tables), self.joint_limits.margin))
        self.motion = Motion()
        self.orientation = Orientation()
        self.run_ik = True
        self.paused = False
        self.run_clock_reset()
        self.voltage = None
        self.low_voltage_run = 0   # low voltage readings in a row (check_voltage_and_temperature)
        self.loop_ms = None         # the last mission cycle's work, ms (telemetry's lt)
        self.health_servo_id = 1    # the next servo read_next_servo_health reads
        self.servo_health = None    # its last reading: (id, volts x 10, temp C), None if no answer
        self.axis_servos = None     # read_axis_servos: {id: (position, speed, load)} or None per id
        self.standing_loads = None  # the axis servos' mean loads standing, after stand_up: {id: percent}
        # Set from the URC's receive thread; the main thread does the bus work.
        self.sensors_streaming = False  # the URC's SENSORS screen is open
        self.shutdown_requested = False  # the URC's POWER screen asked for the Pi to shut down
        # What halts the Pi when the URC asks. None (the default, and with --sim): Roz only says it would.
        self.shutdown_command = None
        self.pending_torque = []        # (servo id, or None for all; on) from the URC, in order
        self.network_light = NetworkLight()   # the power board's heartbeat shows the access point
        self.phone_clock = PhoneClock(busy=lambda: self.mission_started)   # its command set on the Pi
        self.servos_interval_ms = self.SERVOS_INTERVAL_MS  # the URC's SERVOS screen asks for faster
        self.navigator = None
        self.cycle_log = None  # a cyclelog.CycleLog, if the cycle log is running
        self.ik_step = None
        self.mission_seconds = None  # end missions after this long (bench tests), or None
        self.navigator_class = self.default_navigator_class()
        self.mission_started = False
        self.mission_name = None        # as the URC named it in MISSION-STARTED
        self.build()
        self.sensor_manager = SensorManager(self)

    def build(self):
        raise NotImplementedError

    def default_navigator_class(self):
        from .navigators import RandomWalkNavigator
        return RandomWalkNavigator

    # -- structure ------------------------------------------------------------

    @property
    def leg_names(self):
        return [leg.name for leg in self.legs]

    def leg_named(self, name):
        for leg in self.legs:
            if leg.name == name:
                return leg
        raise KeyError(name)

    @property
    def all_joints(self):
        joints = list(self.head.joints) + list(self.tail.joints)
        for leg in self.legs:
            joints += leg.joints
        return joints

    def servo_with_id(self, servo_id):
        for joint in self.joints.values():
            if joint.servo.id == servo_id:
                return joint.servo
        return None

    @property
    def servos(self):
        return [self.servo_with_id(i) for i in range(1, self.SERVO_COUNT + 1)]

    # -- connection -----------------------------------------------------------

    def connect(self):
        if self.interface is None:
            self.interface = BioloidInterface(self.port_name)

    def disconnect(self):
        if self.interface is not None:
            self.interface.close()
            self.interface = None

    def setup_urc_interface(self):
        """The URC's bridge on the UART, and the web URC if asked for: either one can fail alone."""
        from .urc import URCInterface, URCLinks, DEFAULT_WEB_DIR
        links = []
        if self.urc_port_name is not None:
            try:
                uart = URCInterface(self)
                uart.open(self.urc_port_name)
                links.append(uart)
            except Exception as e:
                log('ERROR: no URC bridge on {}: {}'.format(self.urc_port_name, e), 'URC')
        if self.urc_web_port:
            from .urc_web import URCWebServer
            from .runs_web import make_on_get
            try:
                self.urc_web = URCWebServer('ROZ', self.process_urc_packet, web_dir=self.urc_web_dir or DEFAULT_WEB_DIR,
                                            port=self.urc_web_port, server_name='roz',
                                            log=lambda message: log(message, 'URC'),
                                            video_dir=self.urc_video_dir, on_clock=self.phone_clock.offer,
                                            on_get=make_on_get()).start()   # /runs/: the run viewer
                links.append(self.urc_web)
            except OSError as e:
                log('ERROR: no web URC on port {}: {}'.format(self.urc_web_port, e), 'URC')
        if links:
            self.urc_interface = URCLinks(links, default_to=lambda: self.urc_control.controller)

    # -- movement -------------------------------------------------------------

    @property
    def forward_speed(self):
        return self.motion.forward_speed

    @forward_speed.setter
    def forward_speed(self, value):
        self.motion.forward_speed = value

    @property
    def rotation_speed(self):
        return self.motion.rotation_speed

    @rotation_speed.setter
    def rotation_speed(self, value):
        self.motion.rotation_speed = value

    @property
    def side_speed(self):
        return self.motion.side_speed

    def increment_forward_speed(self, amount):
        self.forward_speed = min(self.forward_speed + amount, self.MAX_FORWARD_SPEED)

    def is_full_speed_forward(self):
        return self.forward_speed >= self.MAX_FORWARD_SPEED

    def is_moving(self):
        return self.motion.is_moving()

    def stop(self):
        self.forward_speed = 0
        self.rotation_speed = 0.0

    def rotate_avoid_obstacle_left(self):
        self.rotation_speed = self.FRONT_OBSTACLE_TURN_LEFT_SPEED

    def rotate_avoid_obstacle_right(self):
        self.rotation_speed = self.FRONT_OBSTACLE_TURN_RIGHT_SPEED

    def rotate_avoid_obstacle_random(self):
        if random.random() < 0.5:
            self.rotate_avoid_obstacle_left()
        else:
            self.rotate_avoid_obstacle_right()

    def transition_to(self, pose):
        """Blocking slow-in/slow-out move to a pose (used for standing up)."""
        self.interface.transition(self.servos, pose, 60, self.BASIC_TRANSITION_MS, self._update_positions_once)

    def standing_pose(self):
        """Servo positions (ids 1..16) for standing: what the IK gives with the robot not moving
        and the body level and centred. That is exactly where the gait starts, so a mission starts
        without a jump. (The Smalltalk used a hand-set pose that was up to ~50 servo units away.)"""
        saved_speeds = (self.forward_speed, self.motion.side_speed, self.rotation_speed)
        saved_orientation = self.orientation
        self.forward_speed, self.motion.side_speed, self.rotation_speed = 0, 0, 0
        self.orientation = Orientation()
        try:
            for leg in self.legs:
                leg.do_ik()
            self.head.do_ik()
            self.tail.do_ik()
            return [servo.desired_position for servo in self.servos]
        finally:
            self.forward_speed, self.motion.side_speed, self.rotation_speed = saved_speeds
            self.orientation = saved_orientation

    def sync_servos(self, servos):
        try:
            self.interface.sync_write_positions(servos)
        except BusError as e:
            log('ERROR performing SYNC_WRITE - {}'.format(e))

    # -- sensors --------------------------------------------------------------

    def _range(self, sensor):
        return math.inf if sensor.range is None else sensor.range

    @property
    def front_range(self):
        return self._range(self.sensor_manager.front_range)

    @property
    def front_left_range(self):
        return self._range(self.sensor_manager.front_left_range)

    @property
    def front_right_range(self):
        return self._range(self.sensor_manager.front_right_range)

    @property
    def left_range(self):
        return self._range(self.sensor_manager.left_range)

    @property
    def right_range(self):
        return self._range(self.sensor_manager.right_range)

    def obstacle_front(self):
        return self.front_range < self.FRONT_SENSOR_OBSTACLE

    def obstacle_left(self):
        return self.left_range < self.SIDE_SENSOR_OBSTACLE

    def obstacle_left_front(self):
        return self.front_left_range < self.SIDE_SENSOR_OBSTACLE

    def obstacle_right(self):
        return self.right_range < self.SIDE_SENSOR_OBSTACLE

    def obstacle_right_front(self):
        return self.front_right_range < self.SIDE_SENSOR_OBSTACLE

    def button_pressed(self):
        return self.sensor_manager.button.pressed

    @property
    def direct_heading(self):
        """Latest raw IMU yaw (degrees), or None before the first reading."""
        return self.sensor_manager.imu.yaw

    @property
    def heading(self):
        """Averaged IMU yaw (degrees)."""
        return self.sensor_manager.imu.average_yaw()

    @property
    def location(self):
        return self.sensor_manager.location_manager.position

    def read_next_servo_health(self):
        """Read one servo's voltage and temperature, the next in turn, so a mission sees every
        servo's under load: one read a cycle (about 1 ms), each servo every SERVO_COUNT cycles.
        Each servo reads the voltage at its own connector, so a leg with a poor supply shows up
        against the others. Kept in servo_health for the cycle log; None values if it didn't answer."""
        servo_id = self.health_servo_id
        self.health_servo_id = servo_id % self.SERVO_COUNT + 1
        try:
            data = self.interface.read_data(servo_id, bus.AX_PRESENT_VOLTAGE, 2)
        except BusError:
            self.servo_health = (servo_id, None, None)
            return
        volts, temperature = data[0], data[1]
        servo = self.servo_with_id(servo_id)
        if servo is not None:
            servo.voltage = volts / 10.0
            servo.temperature = temperature
        self.servo_health = (servo_id, volts, temperature)

    AXIS_SERVO_IDS = ()         # read_axis_servos' servos (subclasses set it)

    def read_axis_servos(self):
        """The vertical-axis servos' present position, speed and load, in one Sync Read (about 2.5 ms
        for 7). Something pressing sideways or along the body acts on these (Jon, 2026-12-20): a
        front leg hooked against the head shows on that front coxa and the head yaw, a back leg
        hooked against the body on that rear coxa and the tail. The femurs and tibias carry the
        weight, which would drown it. Speed and load are signed (bit 10 is the direction: negative
        = clockwise) and load is in percent. Kept in axis_servos for the cycle log and the stuck
        watch; a servo that didn't answer is None, all of them if the read failed."""
        ids = self.AXIS_SERVO_IDS
        sync_read = getattr(self.interface, 'sync_read', None)
        if not ids or sync_read is None:
            return
        try:
            blocks = sync_read(ids, bus.AX_PRESENT_POSITION, 6)
        except BusError:
            self.axis_servos = {i: None for i in ids}
            return
        out = {}
        for servo_id, block in zip(ids, blocks):
            if block is None:
                out[servo_id] = None
                continue
            position, speed, load = struct.unpack('<HHH', block)
            out[servo_id] = (position, signed_ax(speed), int(signed_ax(load) * 100 / 1023))
        self.axis_servos = out

    STANDING_READS = 10
    STANDING_GAP_S = 0.05

    def take_standing_loads(self):
        """The axis servos' loads standing still, averaged over half a second: what the escape's
        standing loads are compared with (stuck.standing_loads_text). The standing pose isn't the
        pose an escape stops in (the legs mid-step), so this is a reference, not a zero."""
        from .stuck import mean_loads, standing_loads_text
        readings = []
        for _ in range(self.STANDING_READS):
            self.read_axis_servos()
            if self.axis_servos:
                readings.append(self.axis_servos)
            if not getattr(self.interface, 'simulated', False):
                time.sleep(self.STANDING_GAP_S)
        self.standing_loads = mean_loads(readings, self.AXIS_SERVO_IDS) or None
        if self.standing_loads:
            log('Standing {}'.format(standing_loads_text(self, readings, compare=False)))

    def check_voltage_and_temperature(self, servo_id):
        """Returns None if all is well, else 'lowVoltage' (LOW_VOLTAGE_READINGS low readings in a
        row) or 'highTemperature'. A failed read changes nothing."""
        try:
            data = self.interface.read_data(servo_id, bus.AX_PRESENT_VOLTAGE, 2)
        except BusError as e:
            log('Error - failed to read voltage/temperature on servo {}: {}'.format(servo_id, e))
            return None
        self.voltage = data[0] / 10.0
        # Which servo read it, since each reads its own connector under its own load (not in the Smalltalk).
        name = next((n for n, j in self.joints.items() if j.servo.id == servo_id), '?')
        log('Bus voltage {} volts (servo {}, {})'.format(self.voltage, servo_id, name))
        temperature = data[1]
        self.servo_with_id(servo_id).temperature = temperature
        if self.voltage < self.MIN_VOLTAGE:
            self.low_voltage_run += 1
            if self.low_voltage_run >= self.LOW_VOLTAGE_READINGS:
                return 'lowVoltage'
            log('Low voltage reading {} of {} in a row ({} volts on servo {}, {})'.format(
                self.low_voltage_run, self.LOW_VOLTAGE_READINGS, self.voltage, servo_id, name), 'Watchdog')
        else:
            self.low_voltage_run = 0
        if temperature > self.MAX_TEMPERATURE:
            log('Error - high temperature found on servo {} - {} degrees C'.format(servo_id, temperature))
            return 'highTemperature'
        return None

    def send_ping_to_head(self):
        self.interface.send_ping(HEAD_BOARD_ID)

    # Two readings of a position, about 5 ms apart, agree within this many steps (3.5 degrees; flat
    # out an AX-12 turns about 6 in that time).
    POSITION_AGREES = 12
    POSITION_READS = 5

    def _update_positions_once(self, servos):
        """Read the servos' present positions, believing one only when two readings in a row agree.
        Servo 10 now and then reports a position 65 to 85 degrees off for a single reading, with a
        good checksum (2026-12-29), and the slow moves start from these. A servo whose readings
        never agree, or that doesn't answer, keeps the position it had."""
        known = {servo.id: servo.position for servo in servos}
        last = {}
        doubtful = list(servos)
        for _ in range(self.POSITION_READS):
            for servo in doubtful:
                servo.position = None
            self._read_positions(doubtful)
            still = []
            for servo in doubtful:
                now, before = servo.position, last.get(servo.id)
                if now is not None and before is not None and abs(now - before) <= self.POSITION_AGREES:
                    continue   # believed
                if now is not None and before is not None:
                    log('WARNING: servo {} read {} and then {}: reading it again'.format(servo.id, before, now))
                if now is None and servo.id in last and before is None:
                    servo.position = known[servo.id]   # no answer twice: not there
                    continue
                last[servo.id] = now
                still.append(servo)
            doubtful = still
            if not doubtful or self.bus_stuck:
                break
        for servo in doubtful:
            servo.position = known[servo.id]

    def _read_positions(self, servos):
        """Read the servos' present positions: one Sync Read through the USB2AX (task 15; about
        4.6 ms for 16 servos, against about 40 ms one at a time), then a single read, as before,
        for any servo it missed, or for all of them if the Sync Read itself fails."""
        missed = servos
        sync_read = getattr(self.interface, 'sync_read', None)
        if sync_read is not None and servos:
            try:
                blocks = sync_read([servo.id for servo in servos], bus.AX_PRESENT_POSITION, 2)
            except BusError as e:
                if self.bus_stuck:
                    return   # one at a time would only time out too, 0.2 s each
                log('ERROR Sync Read of servo positions - {} (reading them one at a time)'.format(e))
            else:
                missed = []
                for servo, block in zip(servos, blocks):
                    position = None if block is None else struct.unpack('<H', block)[0]
                    if position is None or position > 1023:
                        missed.append(servo)
                    else:
                        servo.position = position
        for servo in missed:
            servo.update_position(self.interface)
            time.sleep(0.002)

    @property
    def bus_stuck(self):
        """True once a write to the USB2AX timed out: it takes no data until it is replugged."""
        return getattr(self.interface, 'stuck', False)

    def update_servo_positions(self):
        """Read present position of every servo, retrying; raises BusError if some never answer."""
        needing_update = self.servos
        for _ in range(10):
            if not needing_update or self.bus_stuck:
                break
            self._update_positions_once(needing_update)
            needing_update = [s for s in needing_update if s.position is None]
            if needing_update:
                time.sleep(0.01)
        if needing_update:
            raise BusError(BusError.TIMEOUT, 'Error updating position of {} servo(s): {}'.format(
                len(needing_update), [s.id for s in needing_update]))

    # -- kinematics -----------------------------------------------------------

    def do_body_ik(self, leg):
        raise NotImplementedError

    def do_ik(self):
        for leg in self.legs:
            leg.do_ik()
        self.head.do_ik()
        self.tail.do_ik()
        self.sync_servos(self.servos)

    def update(self):
        self.sensor_manager.update()
        if self.run_ik:
            self.ik_step = self.gait.step  # the step this cycle's IK used (for the cycle log)
            m = self.motion
            tail = getattr(self, 'tail', None)
            if tail is not None and tail.CURL_UNITS:
                turning_in_place = abs(m.rotation_speed) > 0.05 and abs(m.forward_speed) < 5 and abs(m.side_speed) < 5
                if turning_in_place:
                    # Toward the inside of the turn: a positive rotation_speed turns left (yaw decreases).
                    tail.curl_target = -1.0 if m.rotation_speed > 0 else 1.0
                elif abs(m.side_speed) >= 5:
                    # Stepping sideways (or diagonally): toward the trailing side, the space just left.
                    tail.curl_target = -1.0 if m.side_speed > 0 else 1.0
                else:
                    tail.curl_target = 0.0
            self.do_ik()
            self.gait.do_step()

    # -- URC ------------------------------------------------------------------

    def send_to_urc(self, packet):
        if self.urc_interface is not None:
            self.urc_interface.send_packet(packet)

    def open_web_pages(self):
        """The ids of the web URC pages linked now (control.py), or None without a web URC."""
        if self.urc_web is None:
            return None
        with self.urc_web.clients_lock:
            return {page for page, _ in self.urc_web.clients}

    def on_urc_handover(self, old, new):
        """Another URC has control: whatever the last one had open or running stops."""
        if old is None:
            return
        self.sensors_streaming = False
        if self.mission_started:
            log('URC control handed over during a mission: ending it', 'URC')
            if self.navigator is not None:
                self.navigator.finished = True
            self.mission_started = False

    def process_urc_packet(self, packet):
        log('Got URC packet: {}'.format(packet))
        if not self.urc_control.admit(packet):
            return
        packet_type = packet.get('type')
        if packet_type == 'MISSION-STATUS':
            self.set_mission_status(packet.get('paused'))
        elif packet_type == 'MISSION-ENDED':
            if self.navigator is not None:
                self.navigator.finished = True
            self.mission_started = False
        elif packet_type == 'MISSION-STARTED':
            self.run_clock_reset()
            self.set_navigator_from(packet.get('mission_name'))
            self.sensors_streaming = False
            self.mission_started = True
        elif packet_type == 'SENSORS-START' and self.mission_started:
            # The SENSORS, SERVOS and POWER screens are only for between missions: say why not, and
            # the URC goes back to Roz's menu (another URC may have started this mission).
            log('URC: SENSORS-START during a mission: busy', 'URC')
            if self.urc_interface is not None:
                self.urc_interface.send_packet({'type': 'busy', 'mission': self.mission_name or ''})
        elif packet_type == 'SENSORS-START':
            self.sensors_streaming = True
            # The SERVOS screen asks for servo packets faster than the SENSORS screen needs them.
            interval = packet.get('servos_ms')
            self.servos_interval_ms = (max(100, int(interval)) if isinstance(interval, (int, float))
                                       else self.SERVOS_INTERVAL_MS)
        elif packet_type == 'SENSORS-STOP':
            self.sensors_streaming = False
        elif packet_type == 'TORQUE':
            servo_id = packet.get('id')
            if servo_id is not None and not (isinstance(servo_id, int) and 1 <= servo_id <= self.SERVO_COUNT):
                log('URC: no servo {} to set torque on'.format(servo_id), 'URC')
            else:
                self.pending_torque.append((servo_id, bool(packet.get('on'))))
        elif packet_type == 'SHUTDOWN':
            # From the URC's POWER screen: end any mission (Roz lies down), then halt the Pi (run).
            log('URC asked to shut down the Pi', 'URC')
            self.shutdown_requested = True
            if self.navigator is not None:
                self.navigator.finished = True
        elif packet_type == 'MISSION-CATEGORIES':
            from .navigators import categories_packet
            self.send_to_asker(packet, categories_packet())
        elif packet_type == 'MISSION-LIST':
            from .navigators import missions_packet
            self.send_to_asker(packet, missions_packet(packet.get('cat')))

    def send_to_asker(self, asked, reply):
        """Answer a URC's question to that URC (it may not be the controller: control.LISTS)."""
        urc = asked.get('urc')
        if isinstance(urc, str) and urc:
            reply = dict({'to': urc}, **reply)
        self.urc_interface.send_packet(reply)

    def set_mission_status(self, paused):
        now = time.monotonic()
        if paused:
            log('Got URC command - pausing')
            self.paused = True
            if self.resumed_at is not None:
                self.run_banked_s += now - self.resumed_at
                self.resumed_at = None
        else:
            log('Got URC command - resuming')
            self.paused = False
            if self.resumed_at is None:
                self.resumed_at = now

    # The run clock: seconds the mission has been running by the URC's taps (from the tap that
    # started it, less pauses), whatever Roz was doing meanwhile. A song the phone plays from the
    # same tap keeps this time, so the dances follow it (roz/dances.py): Roz may still be standing
    # up when the tap comes. None before the first tap (or for a mission run without the URC).

    def run_clock_reset(self):
        self.resumed_at = None
        self.run_banked_s = 0.0

    def run_seconds(self):
        resumed_at = self.resumed_at
        if resumed_at is None:
            return self.run_banked_s if self.run_banked_s else None
        return self.run_banked_s + time.monotonic() - resumed_at

    def set_navigator_from(self, mission_name):
        self.mission_name = mission_name
        from .navigators import MISSIONS, RandomWalkNavigator
        self.navigator_class = MISSIONS.get(mission_name, RandomWalkNavigator)

    def telemetry_packet(self):
        """Telemetry for the URC's run screens (radar, map, body). About 250 bytes: over ESP-NOW
        a longer one goes as fragments, which the bridge (urc-large/peer/urc_peer) joins.

        rng: averaged ranges in the URC's order, F, FL, FR, L, R (mm); att: [pitch, roll]
        (degrees); ht: [hottest servo's temperature, its id], from the watchdog's readings;
        ps: power source, if the board is being polled; lt: this cycle's loop time (ms). Each only once it's known."""
        location = self.location
        target = self.navigator.target_location
        name = self.navigator.target_name
        packet = {
            'heading': self.heading,
            'pos': [round(location.x, 1), round(location.y, 1)],
            't_pos': [round(target.x, 1), round(target.y, 1)],
            't_name': '' if name in (None, 'None') else name,  # the URC: an empty name is no target
            'nav': 'USB2AX stuck' if self.bus_stuck else self.navigator.telemetry_description,
            'obstacle': self.sensor_manager.obstacle_description(),
        }
        if self.voltage is not None:
            packet['rv'] = self.voltage
        sm = self.sensor_manager
        ranges = [sm.front_range, sm.front_left_range, sm.front_right_range, sm.left_range, sm.right_range]
        if all(r.range is not None for r in ranges):
            packet['rng'] = [round(r.range) for r in ranges]
        if sm.imu.pitch is not None and sm.imu.roll is not None:
            packet['att'] = [sm.imu.pitch, sm.imu.roll]
        temps = [(s.temperature, s.id) for s in self.servos if s is not None and s.temperature is not None]
        if temps:
            packet['ht'] = list(max(temps))
        if sm.poll_button_and_power:  # (otherwise the power board isn't read: its status is a guess)
            packet['ps'] = sm.power.status
        if self.loop_ms is not None:
            packet['lt'] = round(self.loop_ms, 1)
        return packet

    def send_telemetry_packet(self):
        if self.urc_interface is not None:
            self.urc_interface.send_packet(self.telemetry_packet())

    # -- URC SENSORS screen (between missions) ---------------------------------

    def sensors_packet(self):
        """Read the head and power boards and the pose servos; the URC's "sensors" packet."""
        sm = self.sensor_manager
        sm.sensor_group.update()
        sm.power.update()
        sm.button.update()
        packet = {'type': 'sensors'}
        ranges = [sm.front_range, sm.front_left_range, sm.front_right_range, sm.left_range, sm.right_range]
        if all(r.range is not None for r in ranges):
            packet['rng'] = [r.range for r in ranges]
            packet['raw'] = [r.raw for r in ranges]
        imu = sm.imu
        if imu.pitch is not None:
            packet['imu'] = [imu.pitch, imu.roll, imu.yaw]
        if sm.flow.x is not None:
            packet['flow'] = [sm.flow.x, sm.flow.y]
        if self.voltage is not None:
            packet['rv'] = self.voltage
        packet['ps'] = sm.power.status
        packet['btn'] = 1 if sm.button.pressed else 0
        try:
            packet['pose'] = [self.interface.read_u16(i, bus.AX_PRESENT_POSITION) for i in self.POSE_SERVO_IDS]
        except BusError as e:
            log('Error reading pose for the URC: {}'.format(e), 'URC')
        return packet

    def servos_packet(self):
        """Every servo's temperature, voltage (x 10), torque, present position and load (percent,
        negative = clockwise); the URC's "servos" packet. A servo that doesn't answer reads as
        zeros, with position -1."""
        temps, volts, torque, positions, loads = [], [], [], [], []
        for servo_id in range(1, self.SERVO_COUNT + 1):
            try:
                # 36..43: present position, speed, load, voltage, temperature.
                d = self.interface.read_data(servo_id, bus.AX_PRESENT_POSITION, 8)
                q = self.interface.read_u8(servo_id, bus.AX_TORQUE_ENABLE)
                p = d[0] | (d[1] << 8)
                raw = d[4] | (d[5] << 8)
                load = int(signed_ax(raw) * 100 / 1023)
                v, t = d[6], d[7]
            except BusError as e:
                log('Error reading servo {} for the URC: {}'.format(servo_id, e), 'URC')
                v, t, q, p, load = 0, 0, 0, -1, 0
            temps.append(t)
            volts.append(v)
            torque.append(1 if q else 0)
            positions.append(p)
            loads.append(load)
        answered = sorted(v for v in volts if v)
        if answered:
            self.voltage = answered[len(answered) // 2] / 10.0
        return {'type': 'servos', 't': temps, 'v': volts, 'q': torque, 'p': positions, 'l': loads}

    def set_torque(self, on):
        """All servos' torque on or off. On holds each servo where it is now: its goal is set to its
        present position first (an AX-12 turns torque on when it gets a goal, and would otherwise
        drive to whatever goal it last had)."""
        if not on:
            log('URC: torque off')
            self.interface.torque_off_all()
            return
        log('URC: torque on, holding the present pose')
        try:
            self.update_servo_positions()
        except BusError as e:
            log('ERROR: not turning torque on, positions unread: {}'.format(e), 'URC')
            return
        for servo in self.servos:
            servo.desired_position = servo.position
        self.interface.sync_write_positions(self.servos)

    def restore_servo_defaults(self):
        """Undo whatever the URC's SENSORS and SERVOS screens changed, so every mission starts from
        Roz's own defaults: nothing set from the URC carries into a run (Jon, 2026-12-17). Making a
        change permanent would need its own mechanism (e.g. the SERVOS screen baking it into Roz's
        setup). Today the screens change only torque enable, so this turns every servo's torque on,
        holding the present pose; anything the URC can change later must be reset here too."""
        self.pending_torque = []
        log('Mission start: restoring servo defaults')
        self.set_torque(True)

    def _confirmed_position(self, servo_id):
        """One servo's position once two readings in a row agree (see _update_positions_once)."""
        before = self.interface.read_u16(servo_id, bus.AX_PRESENT_POSITION)
        for _ in range(self.POSITION_READS):
            now = self.interface.read_u16(servo_id, bus.AX_PRESENT_POSITION)
            if abs(now - before) <= self.POSITION_AGREES:
                return now
            before = now
        raise BusError(BusError.TIMEOUT, 'servo {}: no two position readings agree'.format(servo_id))

    def set_servo_torque(self, servo_id, on):
        """One servo's torque on or off. On holds it where it is now, as set_torque does."""
        if not on:
            log('URC: servo {} torque off'.format(servo_id))
            self.interface.write_u8(servo_id, bus.AX_TORQUE_ENABLE, 0)
            return
        log('URC: servo {} torque on, holding its present position'.format(servo_id))
        position = self._confirmed_position(servo_id)
        for servo in self.servos:
            if servo.id == servo_id:
                servo.position = servo.desired_position = position
        self.interface.write_u16(servo_id, bus.AX_GOAL_POSITION, position)
        self.interface.write_u8(servo_id, bus.AX_TORQUE_ENABLE, 1)

    def wait_for_mission(self):
        """Wait for the URC to start a mission, serving its SENSORS screen meanwhile."""
        sensors = Metro(self.SENSORS_INTERVAL_MS)
        servos = Metro(self.SERVOS_INTERVAL_MS)
        while not self.mission_started and not self.shutdown_requested:
            requests, self.pending_torque = self.pending_torque, []
            servos.interval = self.servos_interval_ms
            if self.bus_stuck:
                if requests:
                    log('URC: torque changes ignored: the USB2AX is stuck', 'URC')
                time.sleep(0.1)
                continue
            try:
                for servo_id, on in requests:
                    if servo_id is None:
                        self.set_torque(on)
                    else:
                        self.set_servo_torque(servo_id, on)
                if self.interface is not None:
                    self.network_light.update(self.interface)
                if self.sensors_streaming and self.urc_interface is not None:
                    # One packet per pass, so the two never go out back to back in one burst.
                    if sensors.check():
                        self.urc_interface.send_packet(self.sensors_packet())
                    elif servos.check():
                        self.urc_interface.send_packet(self.servos_packet())
            except BusError as e:
                log('ERROR serving the URC sensors screen: {}'.format(e), 'URC')
            time.sleep(0.01 if self.sensors_streaming else 0.1)

    # -- running --------------------------------------------------------------

    def setup_to_run(self, stand=True):
        log('#########################################')
        log('ROZ - Starting run.')
        try:
            self.connect()
            if self.urc_interface is None:
                self.setup_urc_interface()
            time.sleep(0.5)
            if stand:
                self.stand_up()
            self.paused = True
        except Exception as e:
            log_exception(e)

    def stand_up(self):
        """The lie-down in reverse: swing the coxas, head and tail to their standing positions with
        the legs still folded, then unfold. If Roz is already standing, the first stage hardly moves."""
        log('About to stand')
        self.centre_head_and_body()
        standing = self.standing_pose()
        servos = self.servos
        self._update_positions_once(servos)
        if all(servo.position is not None for servo in servos):
            swinging = self._swing_ids()
            tucked = [stand if servo.id in swinging else servo.position for servo, stand in zip(servos, standing)]
            self.interface.transition(servos, tucked, 30, self.LIE_DOWN_TUCK_MS, self._update_positions_once)
        self.transition_to(standing)
        log('Standing')
        self.sensor_manager.location_manager.reset()
        self.take_standing_loads()

    def centre_head_and_body(self):
        """Every motion variable back to rest: the body offsets and angles, the speeds, the head yaw
        and the tail's curl. The escape's scan shifts the body (forward_offset -75) and turns the head,
        and puts them back only when it finishes: a mission ended mid-scan left them, and the next
        Wander walked with the body still shifted and the head 31 degrees off (2026-12-20 19:29)."""
        head, o, m = getattr(self, 'head', None), self.orientation, self.motion
        left = []
        if head is not None and head.yaw_position != head.YAW_CENTRE:
            left.append('head yaw {}'.format(head.yaw_position))
            head.yaw_position = head.YAW_CENTRE
        if head is not None and head.pitch_position != head.PITCH_CENTRE:
            left.append('head pitch {}'.format(head.pitch_position))
            head.pitch_position = head.PITCH_CENTRE
        for thing, names in ((o, ('forward_offset', 'side_offset', 'height_offset', 'roll', 'pitch', 'yaw')),
                             (m, ('forward_speed', 'side_speed', 'rotation_speed'))):
            for name in names:
                if getattr(thing, name):
                    left.append('{} {}'.format(name.replace('_', ' '), getattr(thing, name)))
                    setattr(thing, name, 0)
        tail = getattr(self, 'tail', None)
        if tail is not None and (tail.curl or tail.curl_target):
            left.append('tail curl {:.2f}'.format(tail.curl))
            tail.curl = tail.curl_target = 0.0
        if tail is not None and (tail.base_offset or tail.end_offset):
            left.append('tail offsets {} {}'.format(tail.base_offset, tail.end_offset))
            tail.base_offset = tail.end_offset = 0
        for leg in getattr(self, 'legs', []):
            foot = leg.foot_offset
            if foot.x or foot.y or foot.z:
                left.append('{} foot {:g} {:g} {:g}'.format(leg.name, foot.x, foot.y, foot.z))
                foot.x = foot.y = foot.z = 0
            if leg.raise_amount or leg.raise_wave:
                left.append('{} raised {:g}'.format(leg.name, leg.raise_amount))
                leg.raise_amount = leg.raise_wave = 0.0
        if left:
            log('Centred what an unfinished move left: {}'.format(', '.join(left)))

    def _swing_ids(self):
        """Servos that move in the swing stage of lying down and standing up: coxas, head, tail."""
        return {joint.servo.id for name, joint in self.joints.items()
                if name.endswith('Coxa') or name.startswith(('Head', 'Tail'))}

    def run(self):
        """Main loop: wait for the URC to start a mission, stand up, run it, lie down, repeat."""
        try:
            while True:
                # Wait lying down with torque off (where the last mission left Roz), and
                # stand up only when a mission starts.
                self.setup_to_run(stand=False)
                self.mission_started = False
                log('Waiting for mission start')
                self.wait_for_mission()
                if self.shutdown_requested:
                    break
                self.restore_servo_defaults()
                prepare = getattr(self.navigator_class, 'prepare', None)
                if prepare is not None:   # work the mission can do before Roz stands (the dances)
                    prepare(self)
                if self.bus_stuck:
                    log('ERROR: not standing up: the USB2AX is stuck (the run screen says so)')
                else:
                    self.stand_up()
                self.run_with(self.navigator_class(self))
                if self.shutdown_requested:
                    break
            if self.shutdown_requested:
                self.power_off()
        except KeyboardInterrupt:
            log('Interrupted')
        except Exception as e:
            log_exception(e)
        finally:
            self.finish()

    SHUTDOWN_SECONDS = 20  # from the command until the Pi has halted (the URC counts it down)

    def power_off(self):
        """Shut the Pi down for the URC's POWER screen: torque off (Roz is lying down: a mission
        ended first), tell the URC, then halt. The URC says when it should be safe to cut power."""
        try:
            self.torque_off()
        except BusError as e:
            log('Error turning torque off before shutting down: {}'.format(e))
        if self.urc_interface is not None:
            self.urc_interface.send_packet({'type': 'shutdown', 's': self.SHUTDOWN_SECONDS})
        time.sleep(0.5)  # let the answer go out before the network does
        if self.shutdown_command is None:
            log('Would shut down the Pi now (no shutdown command: simulated)')
            return
        log('Shutting down the Pi: {}'.format(' '.join(self.shutdown_command)))
        try:
            subprocess.Popen(self.shutdown_command)
        except OSError as e:
            log('Error - could not shut down the Pi: {}'.format(e))

    def run_with(self, navigator):
        telemetry = Metro(self.TELEMETRY_INTERVAL_MS)
        cycle_time = self.CYCLE_TIME_MS / 1000.0
        cycle_log = self.cycle_log
        self.navigator = navigator
        log('Starting mission: {}'.format(navigator.name))
        if cycle_log is not None:
            cycle_log.start_run(self, navigator)
        # Cycles start on a fixed 20 ms grid. (Sleeping "20 ms minus the work" each cycle, as the
        # Smalltalk did, ran at ~21 ms on the Pi, because every sleep overshoots a little.) If a
        # cycle overruns by a whole period, the grid restarts from now instead of bursting to catch up.
        next_start = time.monotonic()
        stop_at = None if self.mission_seconds is None else next_start + self.mission_seconds
        interrupted = False
        stuck_logged = False
        try:
            while not navigator.finished:
                if stop_at is not None and time.monotonic() >= stop_at:
                    log('Mission time limit reached ({} s)'.format(self.mission_seconds))
                    break
                start = time.monotonic()
                if self.bus_stuck:
                    # No bus work at all: just tell the run screen, until the URC ends the mission.
                    if not stuck_logged:
                        log('ERROR: the USB2AX is stuck: the mission does nothing until it is ended')
                        stuck_logged = True
                    if telemetry.check():
                        self.send_telemetry_packet()
                elif not self.paused:
                    self.update()
                    navigator.update()
                    self.read_next_servo_health()
                    self.read_axis_servos()
                    self.loop_ms = (time.monotonic() - start) * 1000
                    if telemetry.check():
                        self.send_telemetry_packet()
                    if cycle_log is not None:
                        cycle_log.record_cycle(self, navigator, (time.monotonic() - start) * 1000)
                next_start += cycle_time
                delay = next_start - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                elif delay < -cycle_time:
                    next_start = time.monotonic()
        except KeyboardInterrupt:
            interrupted = True
            log('Interrupted: ending the mission (Ctrl-C again to exit at once)')
        self.servo_health = None  # (the finishing step's cycles read no servo)
        try:
            log('Finished mission: {}'.format(navigator.telemetry_description))
            self.end_mission(navigator)
        finally:
            if cycle_log is not None:
                cycle_log.end_run()
        if interrupted:
            raise KeyboardInterrupt

    # -- mission end ----------------------------------------------------------

    def end_mission(self, navigator=None):
        """Finish the step, lie down, and turn torque off."""
        if self.bus_stuck:
            log('ERROR: not lying down: the USB2AX is stuck. Shut the Pi down, then replug it.')
            return
        try:
            self.finish_step(navigator)
            self.lie_down()
            self.torque_off()
        except BusError as e:
            log('ERROR ending the mission: {}'.format(e))

    def finish_step(self, navigator=None):
        """Ramp the speeds to zero while the gait keeps stepping, ending where the leg pairs swap
        over (all four feet down), then take the standing pose. Each cycle runs on the 20 ms grid."""
        motion = self.motion
        if not motion.is_moving() or not self.run_ik:
            return
        gait = self.gait
        half = gait.step_count // 2
        cycles = (half - gait.step % half) % half + half   # half to step_count - 1 cycles
        log('Finishing the step: {} cycles'.format(cycles))
        speeds = (motion.forward_speed, motion.side_speed, motion.rotation_speed)
        cycle_time = self.CYCLE_TIME_MS / 1000.0
        next_start = time.monotonic()
        gait.finishing = True
        try:
            for index in range(cycles):
                start = time.monotonic()
                factor = (cycles - 1 - index) / cycles
                motion.forward_speed, motion.side_speed, motion.rotation_speed = (s * factor for s in speeds)
                self.update()
                if self.cycle_log is not None and navigator is not None:
                    self.cycle_log.record_cycle(self, navigator, (time.monotonic() - start) * 1000)
                next_start += cycle_time
                delay = next_start - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
        finally:
            gait.finishing = False
        self.stop()
        motion.side_speed = 0
        self.update()  # the standing pose: feet at neutral, a move of a few mm at most

    def lie_down(self):
        """Lower to the floor in two smooth stages: fold the legs, then swing the coxas, head and tail."""
        if self.LYING_POSE is None:
            return
        servos = self.servos
        swinging = self._swing_ids()
        self._update_positions_once(servos)
        current = [servo.desired_position if servo.position is None else servo.position for servo in servos]
        folded = [cur if servo.id in swinging else lying
                  for servo, cur, lying in zip(servos, current, self.LYING_POSE)]
        log('Lying down')
        self.interface.transition(servos, folded, 45, self.LIE_DOWN_FOLD_MS, self._update_positions_once)
        self.interface.transition(servos, self.LYING_POSE, 30, self.LIE_DOWN_TUCK_MS,
                                  self._update_positions_once)

    def torque_off(self):
        log('Torque off')
        self.interface.torque_off_all()

    def finish(self):
        try:
            log('Done navigation')
            self.disconnect()
            if self.urc_interface is not None:
                self.urc_interface.close()
        except Exception as e:
            log_exception(e)


# =============================================================================
#   Roz
# =============================================================================

class Roz(Robot):
    SERVO_COUNT = 16
    # Seen from above only these move Roz's outline: the coxas (LF, RF, LR, RR), Head Yaw, Tail
    # Base and Tail End, in the order the URC expects them in "pose".
    POSE_SERVO_IDS = (1, 2, 7, 8, 13, 14, 15)
    AXIS_SERVO_IDS = POSE_SERVO_IDS   # the coxas, the head yaw and the tail: the vertical axes
    BODY_HALF_LENGTH = 84  # X offset of the coxa pivots from body center (mm)
    BODY_HALF_WIDTH = 49   # Y offset of the coxa pivots from body center (mm)
    COXA_LENGTH = 52
    FEMUR_LENGTH = 68
    TIBIA_LENGTH = 82

    # servo_id, min, max, resolution, neutral, sign
    JOINT_DEFINITIONS = {
        'LF Coxa': (1, 411, 807, 1024, 673, -1),
        'RF Coxa': (2, 215, 611, 1024, 350, 1),
        'LF Femur': (3, 170, 852, 1024, 431, -1),
        'RF Femur': (4, 170, 852, 1024, 591, 1),
        'LF Tibia': (5, 237, 785, 1024, 431, 1),
        'RF Tibia': (6, 237, 785, 1024, 591, -1),
        'LR Coxa': (7, 252, 672, 1024, 350, 1),
        'RR Coxa': (8, 350, 828, 1024, 673, -1),
        'LR Femur': (9, 170, 852, 1024, 431, -1),
        'RR Femur': (10, 170, 852, 1024, 591, 1),
        'LR Tibia': (11, 237, 785, 1024, 431, 1),
        'RR Tibia': (12, 237, 785, 1024, 591, -1),
        'Head Yaw': (13, 0, 1023, 1024, 511, 1),
        'Tail Base': (14, 0, 1023, 1024, 511, 1),
        'Tail End': (15, 0, 1023, 1024, 511, 1),
        'Head Pitch': (16, 0, 1023, 1024, 511, 1),
    }


    # Lying on the belly, legs folded: set by hand on the floor and read back on 2026-12-15. LF and RF
    # tibia read 235 and 790; they are clamped to the joint limits (237, 785). The tail (Tail Base 321,
    # Tail End 991: the end curled about 140 degrees to the right) was set by hand and read back on
    # 2026-12-20 (it was 298, 321).
    LYING_POSE = (773, 225, 254, 790, 237, 785, 299, 782, 241, 781, 249, 772, 744, 321, 991, 468)

    LEG_DEFINITIONS = {
        # name: (x_sign, y_sign, neutral foot position)
        'LF': (1, -1, (40, -100, 90)),
        'RF': (1, 1, (40, 100, 90)),
        'LR': (-1, -1, (-40, -100, 90)),
        'RR': (-1, 1, (-40, 100, 90)),
    }

    def default_navigator_class(self):
        from .navigators import QuickTripNavigator
        return QuickTripNavigator

    def build(self):
        joints = self.joints
        for joint in joints.values():
            if joint.name.endswith('Coxa'):
                joint.length = self.COXA_LENGTH
            elif joint.name.endswith('Femur'):
                joint.length = self.FEMUR_LENGTH
            elif joint.name.endswith('Tibia'):
                joint.length = self.TIBIA_LENGTH

        self.head = RobotHead('Head', [joints['Head Yaw'], joints['Head Pitch']], self)
        self.tail = RobotTail('Tail', [joints['Tail Base'], joints['Tail End']], self)
        self.legs = []
        for name, (x_sign, y_sign, end) in self.LEG_DEFINITIONS.items():
            leg = RozLeg(name, [joints[name + ' Coxa'], joints[name + ' Femur'], joints[name + ' Tibia']],
                         x_sign, y_sign, Point3D(*end))
            leg.robot = self
            self.legs.append(leg)
        self.setup_gait()

    def setup_gait(self):
        """The 'Amble' gait: diagonal pairs RF+LR and LF+RR half a cycle apart."""
        self.gait = Gait(self, 'Amble', step_count=40, lift_height=25)
        half = self.gait.step_count // 2
        for name, first_step in (('RF', 0), ('LR', 0), ('LF', half), ('RR', half)):
            leg = self.leg_named(name)
            leg.gait = self.gait
            leg.gait_generator = self.gait.generator_named(name)
            leg.gait_generator.first_step = first_step

    def do_body_ik(self, leg):
        """Offsets for a leg from body position and orientation (BodyIK after Xan)."""
        gait_end = leg.gait_generator.end_position
        o = self.orientation
        foot = leg.foot_offset
        x = leg.end_position.x + gait_end.x + foot.x
        y = leg.end_position.y + gait_end.y + foot.y
        z = leg.end_position.z + gait_end.z + foot.z
        x_offset = self.BODY_HALF_LENGTH * leg.x_sign
        y_offset = self.BODY_HALF_WIDTH * leg.y_sign
        cos_b, sin_b = math.cos(o.roll), math.sin(o.roll)
        cos_g, sin_g = math.cos(o.pitch), math.sin(o.pitch)
        cos_a, sin_a = math.cos(o.yaw + gait_end.r), math.sin(o.yaw + gait_end.r)
        total_x = st_round(x + x_offset + o.forward_offset)
        total_y = st_round(y + y_offset + o.side_offset)
        answer = Point3D()
        answer.x = st_round(total_x - (total_x * cos_g * cos_a + total_y * sin_b * sin_g * cos_a
                                       + z * cos_b * sin_g * cos_a - total_y * cos_b * sin_a
                                       + z * sin_b * sin_a) + o.forward_offset)
        answer.y = st_round(total_y - (total_x * cos_g * sin_a + total_y * sin_b * sin_g * sin_a
                                       + z * cos_b * sin_g * sin_a + total_y * cos_b * cos_a
                                       - z * sin_b * cos_a) + o.side_offset)
        # height_offset raises the body (the feet go further down). The Smalltalk had the variable
        # but never used it; the IK tests are the first to set it.
        answer.z = st_round(z - (-total_x * sin_g + total_y * sin_b * cos_g + z * cos_b * cos_g)) + o.height_offset
        return answer
