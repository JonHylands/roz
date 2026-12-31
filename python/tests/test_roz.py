import atexit
import json
import os
import shutil
import sys
import math
import random
import tempfile
import unittest
from unittest import mock

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import queue
import socket
import struct
import time

from roz import analyse, cyclelog, log
from roz.interface import BusError, build_packet
from roz.navigators import MISSIONS, QuickTripNavigator, RandomWalkNavigator, StraightNavigator, steer_towards
from roz.receiver import LiveHub, RunWriter, serve_live
from roz.robot import Roz, generate_step_positions
from roz.scan import Scanner
from roz.sensors import RangeSensor
from roz.stuck import Escape, LoopWatch, StuckDetector, VeerWatch
from roz.sim import SimInterface
from roz.world import WorldSim, WorldSimInterface, clearance, footprint_hit, load_world
from roz.support import Point, heading_difference, mean_heading, s_curve_factors, st_round

LOG_DIR = tempfile.mkdtemp(prefix='roz-test-logs-')
atexit.register(shutil.rmtree, LOG_DIR, ignore_errors=True)
log.configure(log_dir=LOG_DIR)

# The tests use the estimated joint limits in Roz.JOINT_DEFINITIONS, not the measured ones in
# roz/joint_limits.json, so the kinematics stay exactly the Smalltalk's. (Set here, at import: every
# test module is imported before any test runs, so this covers them all.)
Roz.JOINT_LIMITS_FILE = None


def temp_dir(test, name):
    """A temporary folder, deleted when the test ends (pass or fail)."""
    path = tempfile.mkdtemp(prefix='roz-test-{}-'.format(name))
    test.addCleanup(shutil.rmtree, path, ignore_errors=True)
    return path


def make_robot():
    robot = Roz(urc_port_name=None)
    robot.interface = SimInterface(robot)
    return robot


def corridor_robot(x, y, yaw):
    """Roz in the simulated corridor (6 m x 1.2 m) at a pose, no stumbles, sensors read once."""
    from roz.world import load_world
    world = load_world('corridor')
    world['start'] = [x, y, yaw]
    robot = Roz(urc_port_name=None)
    robot.interface = WorldSimInterface(robot, world, seed=1, step_seconds=0.02)
    robot.interface.sim.p.stumbles_per_minute = 0
    robot.update()
    return robot


class SupportTests(unittest.TestCase):

    def test_squeak_rounding(self):
        self.assertEqual([st_round(v) for v in (0.5, 1.5, 2.5, -0.5, -2.5, 2.4)], [1, 2, 3, -1, -3, 2])

    def test_bearing_matches_squeak(self):
        origin = Point(0, 0)
        self.assertEqual(origin.bearing_to(Point(0, 10)), 180)
        self.assertEqual(origin.bearing_to(Point(0, -10)), 0)
        self.assertEqual(origin.bearing_to(Point(10, 0)), 90)
        self.assertEqual(origin.bearing_to(Point(-10, 0)), 270)
        self.assertEqual(origin.bearing_to(Point(10, 10)), 135)

    def test_bearing_minus_90_inverts_polar(self):
        for heading in (0, 19, 90, 135, 200, 271, 359):
            target = Point.polar(4630, heading)
            self.assertEqual((Point(0, 0).bearing_to(target) - 90) % 360, heading)

    def test_s_curve(self):
        factors = s_curve_factors(60)
        self.assertEqual(len(factors), 61)
        self.assertAlmostEqual(sum(factors), 1.0)
        self.assertAlmostEqual(factors[0], 0.0)


class BusTests(unittest.TestCase):

    def test_ping_packet(self):
        self.assertEqual(build_packet(1, 0x01).hex(), 'ffff010201fb')

    def test_read_packet(self):
        # READ 2 bytes from address 36 on servo 1
        self.assertEqual(build_packet(1, 0x02, bytes([36, 2])).hex(), 'ffff0104022402d2')

    def test_sync_write_rejects_out_of_range(self):
        robot = make_robot()
        for servo in robot.servos:
            servo.desired_position = 511
        robot.servos[0].desired_position = 1024
        with self.assertRaises(BusError):
            robot.interface.sync_write_positions(robot.servos)


class FakePort:
    """A serial port that records what was written and answers with a canned reply."""

    def __init__(self, reply):
        self.reply = reply
        self.written = b''
        self.timeout = None

    def reset_input_buffer(self):
        pass

    def write(self, data):
        self.written += data

    def read(self, count):
        data, self.reply = self.reply[:count], self.reply[count:]
        return data


def fake_bus(reply):
    from roz.interface import BioloidInterface
    bus = BioloidInterface.__new__(BioloidInterface)
    bus.port = FakePort(reply)
    bus.default_timeout = 0.01
    return bus


def usb2ax_reply(data):
    body = bytes([0xFD, len(data) + 2, 0]) + bytes(data)
    return b'\xff\xff' + body + bytes([(~sum(body)) & 0xFF])


class SyncReadTests(unittest.TestCase):
    """The USB2AX's Sync Read (task 15), against the example in its firmware's
    advanced_commands.txt."""

    def test_the_documented_example(self):
        reply = bytes.fromhex('fffffd120050' '01ff01' '20000002' '10001002' '0000fe01' '5c')
        bus = fake_bus(reply)
        blocks = bus.sync_read([0, 1, 2, 7], 0x24, 4)
        self.assertEqual(bus.port.written.hex(), 'fffffd0884240400010207' '44')
        self.assertEqual([b.hex() for b in blocks], ['5001ff01', '20000002', '10001002', '0000fe01'])

    def test_a_missing_servo_reads_none(self):
        bus = fake_bus(usb2ax_reply(bytes([0x10, 0x02]) + b'\xff\xff' + bytes([0x00, 0x01])))
        self.assertEqual(bus.sync_read([1, 20, 3], 36, 2), [bytes([0x10, 0x02]), None, bytes([0x00, 0x01])])

    def test_a_short_or_corrupt_reply_raises(self):
        good = usb2ax_reply(bytes([1, 2, 3, 4]))
        for reply in (good[:-2], good[:-1] + bytes([good[-1] ^ 1])):
            with self.assertRaises(BusError):
                fake_bus(reply).sync_read([1, 2], 36, 2)

    def test_limits(self):
        with self.assertRaises(BusError):
            fake_bus(b'').sync_read(range(1, 34), 36, 2)
        with self.assertRaises(BusError):
            fake_bus(b'').sync_read([1], 36, 7)

    def test_positions_come_from_one_sync_read(self):
        robot = make_robot()
        robot.interface.positions[3] = 640
        calls = []
        with mock.patch('roz.robot.Servo.update_position', lambda servo, interface: calls.append(servo.id)):
            robot.update_servo_positions()
        self.assertEqual(robot.servos[2].position, 640)
        self.assertEqual(calls, [])   # no servo needed a read of its own

    def test_a_servo_the_sync_read_missed_is_read_alone(self):
        robot = make_robot()
        sync_read = robot.interface.sync_read
        robot.interface.sync_read = lambda ids, *a, **k: [None if i == 8 else b for i, b in zip(ids, sync_read(ids, *a, **k))]
        robot.interface.positions[8] = 598
        robot.update_servo_positions()
        self.assertEqual(robot.servos[7].position, 598)

    def positions_said(self, robot, servo_id, *said):
        """The servo says these positions first, one a read, then where it is."""
        said = list(said)
        sync_read = robot.interface.sync_read

        def odd(ids, *a, **k):
            return [struct.pack('<H', said.pop(0)) if i == servo_id and said else b
                    for i, b in zip(ids, sync_read(ids, *a, **k))]

        robot.interface.sync_read = odd

    def test_a_wrong_position_for_one_reading_is_not_believed(self):
        for said in ([1023], [796, 513], [513, 796, 1023]):   # as servo 10 did, 2026-12-29
            robot = make_robot()
            robot.interface.positions[10] = 796
            self.positions_said(robot, 10, *said)
            robot.update_servo_positions()
            self.assertEqual(robot.servos[9].position, 796)

    def test_a_move_starts_from_where_the_servo_really_is(self):
        from roz.robot import PoseTransition
        robot = make_robot()
        robot.interface.positions[10] = 796
        self.positions_said(robot, 10, 1023)
        self.assertEqual(PoseTransition(robot, [511] * 16, 10).current_pose[9], 796)

    def test_positions_that_never_agree_keep_the_last_one(self):
        robot = make_robot()
        robot.servos[9].position = 700
        self.positions_said(robot, 10, 100, 900, 200, 800, 300, 700, 400)
        robot._update_positions_once(robot.servos)
        self.assertEqual(robot.servos[9].position, 700)

    def test_torque_on_for_one_servo_holds_where_it_really_is(self):
        robot = make_robot()
        robot.interface.positions[10] = 796
        said = [1023]
        read_u16 = robot.interface.read_u16
        robot.interface.read_u16 = lambda *a, **k: said.pop() if said else read_u16(*a, **k)
        robot.set_servo_torque(10, True)
        self.assertEqual(robot.interface.positions[10], 796)

    def test_a_failed_sync_read_reads_one_at_a_time(self):
        robot = make_robot()

        def broken(*a, **k):
            raise BusError(BusError.TIMEOUT, 'SYNC_READ: got 0 of 38 bytes')

        robot.interface.sync_read = broken
        robot.update_servo_positions()
        self.assertTrue(all(servo.position is not None for servo in robot.servos))

    def test_the_sim_answers_like_the_usb2ax(self):
        robot = make_robot()
        robot.interface.positions[5] = 700
        blocks = robot.interface.sync_read([5, 99], 36, 2)
        self.assertEqual(struct.unpack('<H', blocks[0])[0], 700)
        self.assertIsNone(blocks[1])


class GaitAndIKTests(unittest.TestCase):

    def test_gait_table_matches_step_count(self):
        robot = make_robot()
        for generator in robot.gait.generators.values():
            self.assertEqual(len(generator.generated_steps), robot.gait.step_count)

    def test_the_foot_path_is_even(self):
        for count in (10, 15, 19, 20, 21, 25):
            with self.subTest(count):
                steps = generate_step_positions(count)
                self.assertEqual(len(steps), 2 * count)
                self.assertEqual((steps[count - 1], steps[-1]), ((1.0, 0.0), (-1.0, 0.0)))   # put down, and back
                xs = [x for x, _ in steps]
                moves = [xs[i] - xs[i - 1] for i in range(2 * count)]
                for i in range(count):      # in the air: always ahead, never two steps at once
                    self.assertTrue(0 < moves[i] <= math.pi / count, (i, moves[i]))
                for move in moves[count:]:  # on the ground: always the same, or one pair would drag the other
                    self.assertAlmostEqual(move, -2 / count)
                self.assertTrue(all(y > 0 for _, y in steps[:count - 1]))
                self.assertTrue(all(y == 0 for _, y in steps[count - 1:]))

    def test_neutral_stance_ik(self):
        robot = make_robot()
        robot.do_ik()
        positions = [s.desired_position for s in robot.servos]
        self.assertTrue(all(0 <= p <= 1023 for p in positions))
        self.assertEqual(positions[12:], [511, 511, 511, 511])
        # Left/right legs are mirrored servos, so each pair should sum to ~1022-1024.
        for left, right in ((1, 2), (3, 4), (5, 6), (7, 8), (9, 10), (11, 12)):
            self.assertAlmostEqual(positions[left - 1] + positions[right - 1], 1022, delta=4)


    # Goal positions for servos 1..16 produced by the Smalltalk image (Roz build, then
    # legs/head/tail doIK) for (forward, side, rotation, gait step, forward offset), with the
    # committed Roz-Jon.105 tibia formula (plus the acos clamp) filed in. The Nov 2025 tibia
    # edit was wrong on the real robot. Since 2026-12-30 the foot path is even and the IK rounds only
    # at the servo (python/README.md), so these are no longer exactly what is sent.
    SMALLTALK_REFERENCE = [
        ((0, 0, 0, 0, 0), '598 424 456 565 429 592 424 598 456 565 429 592 511 511 511 511'),
        ((120, 0, 0, 5, 0), '561 346 453 611 451 658 484 642 405 563 429 607 511 511 511 511'),
        ((60, 0, 0.5, 13, 0), '585 502 460 626 414 638 445 543 404 566 350 589 511 511 511 511'),
        ((0, 0, 0.75, 27, 0), '540 451 392 565 360 600 451 540 456 629 421 661 511 511 511 511'),
        ((120, 0, 0.3, 33, -40), '633 289 396 564 383 589 487 616 469 627 538 631 511 511 511 511'),
        ((80, 30, -0.4, 21, 10), '700 426 449 545 494 461 307 599 457 578 425 562 511 511 511 511'),
    ]

    # The same poses since then. The Cuis Smalltalk's tests have these too (Tests-Roz-Kinematics).
    REFERENCE = [
        ((0, 0, 0, 0, 0), '599 424 456 566 428 594 424 599 456 566 428 594 511 511 511 511'),
        ((120, 0, 0, 5, 0), '562 359 454 620 452 666 476 642 396 562 411 605 511 511 511 511'),
        ((60, 0, 0.5, 13, 0), '585 504 461 626 414 637 445 544 405 566 351 588 511 511 511 511'),
        ((0, 0, 0.75, 27, 0), '558 451 389 564 355 599 451 558 458 633 423 667 511 511 511 511'),
        ((120, 0, 0.3, 33, -40), '634 290 396 566 383 591 488 618 468 626 537 632 511 511 511 511'),
        ((80, 30, -0.4, 21, 10), '698 427 437 547 476 463 307 601 458 590 424 577 511 511 511 511'),
    ]

    def test_standing_pose_is_first_gait_frame(self):
        # Standing must be exactly where the first IK frame puts the servos, and computing it must
        # leave the commanded speeds and body orientation alone.
        robot = make_robot()
        robot.forward_speed, robot.rotation_speed = 50, 0.2
        robot.orientation.forward_offset = -40
        standing = robot.standing_pose()
        self.assertEqual((robot.forward_speed, robot.rotation_speed), (50, 0.2))
        self.assertEqual(robot.orientation.forward_offset, -40)
        robot.forward_speed, robot.rotation_speed = 0, 0
        robot.orientation.forward_offset = 0
        robot.do_ik()
        self.assertEqual(standing, [s.desired_position for s in robot.servos])
        self.assertEqual(standing, [599, 424, 456, 566, 428, 594, 424, 599, 456, 566, 428, 594,
                                    511, 511, 511, 511])

    def goal_positions(self, robot, pose):
        robot.forward_speed, robot.motion.side_speed, robot.rotation_speed, robot.gait.step = pose[:4]
        robot.orientation.forward_offset = pose[4]
        for part in [*robot.legs, robot.head, robot.tail]:
            part.do_ik()
        return [servo.desired_position for servo in robot.servos]

    def test_matches_smalltalk_kinematics(self):
        """On the old foot path, the IK's goals are the Smalltalk's but for its rounding (3 units)."""
        robot = make_robot()
        up = [(1, 0), (0.99, 0.16), (0.95, 0.31), (0.89, 0.46), (0.8, 0.6), (0.7, 0.71), (0.58, 0.81),
              (0.44, 0.9), (0.3, 0.96), (0.14, 0.99)]
        for generator in robot.gait.generators.values():
            generator.generated_steps = [(-x, y) for x, y in up] + up[::-1] + [(0.9 - i / 10, 0) for i in range(20)]
        for pose, expected in self.SMALLTALK_REFERENCE:
            for goal, old in zip(self.goal_positions(robot, pose), map(int, expected.split())):
                self.assertLessEqual(abs(goal - old), 3, pose)

    def test_goal_positions(self):
        robot = make_robot()
        for pose, expected in self.REFERENCE:
            self.assertEqual(' '.join(map(str, self.goal_positions(robot, pose))), expected)

    def test_the_feet_go_where_the_gait_wants_them(self):
        """Worked back from the goals: within the servos' own steps, half a millimetre (it was 1.2)."""
        robot = make_robot()
        for speed in (24, 60, 120):
            robot.forward_speed = speed
            for step in range(robot.gait.step_count):
                robot.gait.step = step
                for leg in robot.legs:
                    leg.do_ik()
                    coxa, femur, tibia = (j.position_to_angle(j.servo.desired_position) for j in leg.joints)
                    shin = femur + tibia - math.pi / 2
                    out = leg.coxa_joint.length + leg.femur_joint.length * math.cos(femur) + leg.tibia_joint.length * math.cos(shin)
                    down = -leg.femur_joint.length * math.sin(femur) - leg.tibia_joint.length * math.sin(shin)
                    at, end = leg.end_position, leg.gait_generator.end_position
                    off = math.dist((leg.x_sign * out * math.sin(coxa), leg.y_sign * out * math.cos(coxa), down),
                                    (at.x + end.x, at.y + end.y, at.z + end.z))
                    self.assertLess(off, 0.6, (speed, step, leg.name))


class URCTests(unittest.TestCase):

    def test_mission_packets(self):
        robot = make_robot()
        robot.process_urc_packet({'type': 'MISSION-STARTED', 'mission_name': 'Wander'})
        self.assertTrue(robot.mission_started)
        self.assertIs(robot.navigator_class, RandomWalkNavigator)
        robot.process_urc_packet({'type': 'MISSION-STATUS', 'paused': False})
        self.assertFalse(robot.paused)
        robot.navigator = robot.navigator_class(robot)
        robot.process_urc_packet({'type': 'MISSION-ENDED'})
        self.assertTrue(robot.navigator.finished)
        self.assertFalse(robot.mission_started)

    def test_sensors_screen_packets(self):
        robot = make_robot()
        robot.process_urc_packet({'type': 'SENSORS-START'})
        self.assertTrue(robot.sensors_streaming)
        robot.interface.positions.update({1: 773, 13: 744, 15: 321})
        for _ in range(5):
            packet = robot.sensors_packet()
        self.assertEqual(set(packet), {'type', 'rng', 'raw', 'imu', 'flow', 'ps', 'btn', 'pose'})
        self.assertEqual(packet['rng'], [1200] * 5)
        self.assertEqual(packet['pose'], [773, 511, 511, 511, 744, 511, 321])
        worst = dict(packet, rng=[1300] * 5, raw=[1300] * 5, imu=[-180, -180, 359], flow=[-128, -128],
                     rv=11.8, ps='battery', pose=[1023] * 7)
        self.assertLess(len(json.dumps(worst)), 250)
        servos = robot.servos_packet()
        self.assertEqual(servos['t'], [40] * 16)
        self.assertEqual(servos['v'], [120] * 16)
        self.assertEqual(robot.voltage, 12.0)
        self.assertEqual(servos['p'][0], 773)
        self.assertEqual(servos['l'], [0] * 16)
        robot.process_urc_packet({'type': 'SENSORS-STOP'})
        self.assertFalse(robot.sensors_streaming)

    def test_a_waiting_page_gets_the_mission_lists(self):
        # 2026-12-19: a reloaded page asked for the categories while the old page still had control,
        # got "control" instead, and showed the URC's placeholder "Sample".
        robot = make_robot()
        sent = []
        robot.urc_interface = mock.Mock(send_packet=sent.append)
        robot.process_urc_packet({'type': 'HELLO', 'urc': 'web-old1'})
        robot.process_urc_packet({'type': 'MISSION-CATEGORIES', 'urc': 'web-new1'})
        self.assertEqual(sent[-1]['type'], 'categories')
        self.assertEqual(sent[-1]['to'], 'web-new1')
        robot.process_urc_packet({'type': 'MISSION-LIST', 'urc': 'web-new1', 'cat': 'Tests'})
        self.assertEqual((sent[-1]['type'], sent[-1]['to']), ('missions', 'web-new1'))

    def test_mission_catalog_for_the_urc(self):
        from roz.navigators import MISSION_CATEGORIES, MISSIONS
        robot = make_robot()
        sent = []
        robot.urc_interface = mock.Mock(send_packet=sent.append)
        robot.process_urc_packet({'type': 'MISSION-CATEGORIES'})
        cats = sent[-1]
        self.assertEqual(cats['type'], 'categories')
        self.assertEqual([c['name'] for c in cats['list']], [c['name'] for c in MISSION_CATEGORIES])
        listed = []
        for c in cats['list']:
            self.assertRegex(c['accent'], '^[0-9A-Fa-f]{6}$')
            robot.process_urc_packet({'type': 'MISSION-LIST', 'cat': c['name']})
            missions = sent[-1]
            self.assertEqual((missions['type'], missions['cat']), ('missions', c['name']))
            self.assertEqual(len(missions['list']), c['count'])
            for m in missions['list']:
                self.assertIn(m['name'], MISSIONS)  # each one can be started
                self.assertTrue(m['desc'])
            listed += [m['name'] for m in missions['list']]
            # The bridge splits long packets, up to 16 fragments of 244 bytes.
            self.assertLess(len(json.dumps(missions, separators=(',', ':'))), 3904)
        self.assertEqual(sorted(listed), sorted(MISSIONS))  # every mission is in a category
        robot.process_urc_packet({'type': 'MISSION-LIST', 'cat': 'Nonesuch'})
        self.assertEqual(sent[-1]['list'], [])

    def test_torque_on_holds_the_present_pose(self):
        robot = make_robot()
        robot.interface.positions.update({1: 773, 2: 225})
        robot.set_torque(True)
        self.assertTrue(robot.interface.torque_on)
        self.assertEqual(robot.interface.positions[1], 773)
        self.assertEqual(robot.interface.positions[2], 225)
        self.assertEqual(robot.servos_packet()['q'], [1] * 16)
        robot.set_torque(False)
        self.assertFalse(robot.interface.torque_on)

    def test_one_servos_torque(self):
        robot = make_robot()
        robot.interface.positions[3] = 300
        robot.process_urc_packet({'type': 'TORQUE', 'id': 3, 'on': True})
        robot.process_urc_packet({'type': 'TORQUE', 'id': 99, 'on': True})  # no such servo: ignored
        self.assertEqual(robot.pending_torque, [(3, True)])
        robot.set_servo_torque(3, True)
        q = robot.servos_packet()['q']
        self.assertEqual(q[2], 1)
        self.assertEqual(sum(q), 1)
        self.assertEqual(robot.interface.positions[3], 300)  # held where it was
        robot.set_servo_torque(3, False)
        self.assertEqual(sum(robot.servos_packet()['q']), 0)

    def test_sensors_screens_are_refused_during_a_mission(self):
        robot = make_robot()
        sent = []
        robot.urc_interface = type('U', (), {'send_packet': lambda self, p: sent.append(p)})()
        robot.process_urc_packet({'type': 'MISSION-STARTED', 'mission_name': 'Wander'})
        robot.process_urc_packet({'type': 'SENSORS-START', 'servos_ms': 200})
        self.assertFalse(robot.sensors_streaming)
        self.assertEqual(sent, [{'type': 'busy', 'mission': 'Wander'}])
        robot.process_urc_packet({'type': 'MISSION-ENDED'})
        robot.process_urc_packet({'type': 'SENSORS-START'})
        self.assertTrue(robot.sensors_streaming)

    def test_handover_ends_a_mission(self):
        robot = make_robot()
        a, b = '28:84:85:87:ba:74', 'web-k3x9'
        robot.process_urc_packet({'type': 'MISSION-STARTED', 'mission_name': 'Wander', 'urc': a})
        self.assertTrue(robot.mission_started)
        robot.process_urc_packet({'type': 'MISSION-ENDED', 'urc': b})        # not in control: ignored
        self.assertTrue(robot.mission_started)
        robot.process_urc_packet({'type': 'CONTROL-REQUEST', 'urc': b})
        robot.process_urc_packet({'type': 'CONTROL-ANSWER', 'urc': a, 'for': b, 'allow': True})
        self.assertFalse(robot.mission_started)
        self.assertEqual(robot.urc_control.controller, b)

    def test_mission_start_restores_servo_defaults(self):
        robot = make_robot()
        robot.interface.positions.update({1: 773, 3: 254})
        robot.set_torque(False)
        robot.set_servo_torque(3, True)
        robot.pending_torque = [(5, False)]           # arrived just before MISSION-STARTED
        robot.restore_servo_defaults()
        self.assertEqual(robot.pending_torque, [])
        self.assertEqual(robot.servos_packet()['q'], [1] * 16)
        self.assertEqual(robot.interface.positions[1], 773)   # held where it was
        self.assertEqual(robot.interface.positions[3], 254)

    def test_servos_screen_asks_for_faster_servo_packets(self):
        robot = make_robot()
        robot.process_urc_packet({'type': 'SENSORS-START', 'servos_ms': 200})
        self.assertEqual(robot.servos_interval_ms, 200)
        robot.process_urc_packet({'type': 'SENSORS-START', 'servos_ms': 5})
        self.assertEqual(robot.servos_interval_ms, 100)
        robot.process_urc_packet({'type': 'SENSORS-START'})
        self.assertEqual(robot.servos_interval_ms, robot.SERVOS_INTERVAL_MS)

    def test_wait_for_mission_serves_the_sensors_screen(self):
        robot = make_robot()
        sent = []
        robot.urc_interface = mock.Mock(send_packet=sent.append)
        robot.SENSORS_INTERVAL_MS, robot.SERVOS_INTERVAL_MS = 20, 50
        robot.process_urc_packet({'type': 'SENSORS-START'})
        robot.process_urc_packet({'type': 'TORQUE', 'on': False})
        robot.process_urc_packet({'type': 'TORQUE', 'id': 5, 'on': True})
        import threading
        threading.Timer(0.3, robot.process_urc_packet, [{'type': 'MISSION-STARTED', 'mission_name': 'Wander'}]).start()
        robot.wait_for_mission()
        kinds = [p['type'] for p in sent]
        self.assertGreater(kinds.count('sensors'), 3)
        self.assertGreater(kinds.count('servos'), 1)
        self.assertEqual(robot.pending_torque, [])
        self.assertFalse(robot.sensors_streaming)  # a mission start ends the screen

    def test_unknown_mission_defaults_to_wander(self):
        robot = make_robot()
        robot.set_navigator_from('No Such Mission')
        self.assertIs(robot.navigator_class, RandomWalkNavigator)
        self.assertEqual(set(MISSIONS), {'Wander', 'Quick Trip', 'Simple', 'Straight', 'Sidestep', 'Lidar Scan',
                                         'Stretching', 'Range Sweep', 'Limit Sweep', 'Look Limits', 'Dancing', "I'm Roz"})

    def test_telemetry_fits_espnow(self):
        robot = make_robot()
        robot.voltage = 11.8
        robot.navigator = QuickTripNavigator(robot)
        robot.sensor_manager.location_manager.position = Point(-4321.123456, 1234.987654)
        robot.navigator._target_location = Point(-4352.1234567, 1580.123456)
        robot.navigator._target_name = 'Start Zone'
        packet = robot.telemetry_packet()
        self.assertEqual(set(packet), {'rv', 'heading', 'pos', 't_pos', 't_name', 'nav', 'obstacle'})
        self.assertLess(len(json.dumps(packet)), 250)

    def test_shutdown_from_the_urc(self):
        """SHUTDOWN ends the wait (or a mission), turns torque off, answers, then halts the Pi."""
        robot = make_robot()
        sent = []
        robot.urc_interface = mock.Mock(send_packet=sent.append)
        robot.process_urc_packet({'type': 'SHUTDOWN'})
        robot.wait_for_mission()  # returns at once
        robot.shutdown_command = ['sudo', '-n', 'shutdown', '-h', 'now']
        with mock.patch('roz.robot.subprocess.Popen') as popen, mock.patch('roz.robot.time.sleep'):
            robot.power_off()
        popen.assert_called_once_with(['sudo', '-n', 'shutdown', '-h', 'now'])
        self.assertEqual(sent[-1], {'type': 'shutdown', 's': robot.SHUTDOWN_SECONDS})

    def test_shutdown_simulated_halts_nothing(self):
        robot = make_robot()
        robot.urc_interface = mock.Mock()
        with mock.patch('roz.robot.subprocess.Popen') as popen, mock.patch('roz.robot.time.sleep'):
            robot.power_off()
        popen.assert_not_called()

    def test_shutdown_ends_a_mission(self):
        robot = make_robot()
        robot.navigator = QuickTripNavigator(robot)
        robot.process_urc_packet({'type': 'SHUTDOWN'})
        self.assertTrue(robot.navigator.finished)

    def test_servo_health_round_robin(self):
        """One servo's voltage and temperature a cycle, every servo in turn, into the cycle log."""
        from roz.cyclelog import cycle_record
        robot = make_robot()
        robot.navigator = QuickTripNavigator(robot)
        seen = []
        for _ in range(robot.SERVO_COUNT + 1):
            robot.read_next_servo_health()
            seen.append(robot.servo_health[0])
        self.assertEqual(seen, list(range(1, robot.SERVO_COUNT + 1)) + [1])
        self.assertEqual(robot.servo_health, (1, 120, 40))  # the sim bus: 12.0 V, 40 C
        self.assertEqual(robot.servo_with_id(1).voltage, 12.0)
        self.assertEqual(cycle_record(robot, robot.navigator, 1, 5.0)['sv'], [1, 120, 40])
        robot.servo_health = None
        self.assertNotIn('sv', cycle_record(robot, robot.navigator, 2, 5.0))

    def test_telemetry_for_the_run_screens(self):
        """Ranges (in the URC's order), attitude, hottest servo and loop time, once known."""
        robot = make_robot()
        robot.voltage = 11.8
        robot.navigator = QuickTripNavigator(robot)
        robot.navigator._target_name = 'None'
        for _ in range(6):
            robot.update()
        robot.loop_ms = 5.43
        robot.servo_with_id(7).temperature = 52
        robot.servo_with_id(3).temperature = 41
        packet = robot.telemetry_packet()
        sm = robot.sensor_manager
        self.assertEqual(packet['rng'], [round(r.range) for r in (sm.front_range, sm.front_left_range,
                                                                   sm.front_right_range, sm.left_range,
                                                                   sm.right_range)])
        self.assertEqual(packet['att'], [sm.imu.pitch, sm.imu.roll])
        self.assertEqual(packet['ht'], [52, 7])
        self.assertEqual(packet['lt'], 5.4)
        self.assertEqual(packet['t_name'], '')  # no target
        self.assertNotIn('ps', packet)          # the power board isn't polled during missions
        self.assertLess(len(json.dumps(packet, separators=(',', ':'))), 300)


class NavigatorTests(unittest.TestCase):

    def test_random_walk_turns_away_from_front_obstacle(self):
        robot = make_robot()
        navigator = RandomWalkNavigator(robot)
        robot.interface.ranges['Front'] = 100
        robot.interface.ranges['Left'] = 100
        for _ in range(8):  # let the 5-sample range average settle
            robot.update()
            navigator.update()
        self.assertEqual(navigator.state_machine.current_state, navigator.obstacle_avoidance_state)
        self.assertEqual(robot.forward_speed, 0)
        self.assertEqual(robot.rotation_speed, robot.FRONT_OBSTACLE_TURN_RIGHT_SPEED)


    def test_front_obstacle_turn_lasts_until_the_front_is_clear(self):
        """Hysteresis (task 3): a turn starts under FRONT_SENSOR_OBSTACLE (250) and lasts until the
        front reads FRONT_SENSOR_CLEAR_OBSTACLE (300), so a reading hovering near 250 doesn't flip
        between walking and a new turn."""
        robot = make_robot()
        navigator = RandomWalkNavigator(robot)

        def run(front, cycles=8):    # let the 5-sample range average settle
            robot.interface.ranges['Front'] = front
            for _ in range(cycles):
                robot.update()
                navigator.update()
            return navigator.state_machine.current_state

        self.assertIs(run(200), navigator.obstacle_avoidance_state)
        self.assertIs(run(270), navigator.obstacle_avoidance_state)    # past 250, not yet clear
        self.assertIs(run(320), navigator.walking_state)
        self.assertIs(run(270), navigator.walking_state)               # walking on: not an obstacle


class CycleLogTests(unittest.TestCase):
    """The cycle log record format (docs/cycle-log-format.md), the logger and the receiver."""

    CYCLE_FIELDS = {'k', 'ms', 'n', 'step', 'fwd', 'side', 'rot', 'nav', 'dec', 'rng', 'rng_avg',
                    'pitch', 'roll', 'yaw', 'heading', 'flow', 'pos', 'goal', 'loop_ms', 'head_ok'}

    def run_cycles(self, robot, navigator, count):
        records = []
        for _ in range(count):
            robot.update()
            navigator.update()
            records.append(cyclelog.cycle_record(robot, navigator, len(records), 1.0))
        return records

    def test_cycle_record_fields(self):
        robot = make_robot()
        navigator = StraightNavigator(robot)
        record = self.run_cycles(robot, navigator, 3)[-1]
        self.assertTrue(self.CYCLE_FIELDS <= set(record), self.CYCLE_FIELDS - set(record))
        self.assertEqual(len(record['goal']), 16)
        self.assertEqual(len(record['rng']), 5)
        self.assertEqual(record['step'], 2)
        self.assertTrue(record['head_ok'])
        json.dumps(record)  # must be plain JSON

    def test_cycle_record_decisions(self):
        robot = make_robot()
        navigator = RandomWalkNavigator(robot)
        robot.interface.ranges['Right'] = 100
        records = self.run_cycles(robot, navigator, 8)
        self.assertEqual(records[-1]['dec'], 'side-right')
        robot.interface.ranges['Right'] = 1200
        robot.interface.ranges['Front'] = 100
        records = self.run_cycles(robot, navigator, 8)
        self.assertEqual(records[-1]['dec'], 'front')
        self.assertEqual(records[-1]['nav'], 'Obstacle Avoidance')
        self.assertEqual(records[-1]['rng'][2], 100)

    def test_run_header_names_servos_and_mission(self):
        robot = make_robot()
        cl = cyclelog.CycleLog()
        q = queue.Queue()
        cl.publisher.subscribe(q)
        cl.start_run(robot, QuickTripNavigator(robot))
        header = q.get_nowait()
        self.assertEqual(header['k'], 'run')
        self.assertEqual(header['mission'], 'Quick Trip')
        self.assertEqual(header['servos'][0], 'LF Coxa')
        self.assertEqual(header['servos'][15], 'Head Pitch')
        self.assertEqual(cyclelog.run_filename('2026-12-15T09:30:12', 'Quick Trip'),
                         '2026-12-15_09-30-12_quick-trip.jsonl')

    def test_publisher_never_blocks(self):
        publisher = cyclelog.Publisher()
        publisher.subscribe(queue.Queue(2))
        for i in range(5):
            publisher.publish({'n': i})
        self.assertEqual(publisher.dropped, 3)

    def test_logger_writes_and_serves_a_run(self):
        runs = temp_dir(self, 'runs')
        server = cyclelog.LoggerServer(runs, 0)
        server.open()
        port = server.server.getsockname()[1]
        client = socket.create_connection(('127.0.0.1', port), timeout=2)
        server.service()  # accept
        records = [{'k': 'run', 'version': 1, 'start': '2026-12-15T09:30:12', 'ms': 0, 'mission': 'Wander'},
                   {'k': 'ev', 'ms': 1, 'src': 'Robot', 'msg': 'hello'},
                   {'k': 'c', 'ms': 2, 'n': 0},
                   {'k': 'end', 'ms': 3, 'cycles': 1, 'dropped': 0}]
        for record in records:
            server.handle(record)
        server.service()
        received = b''
        deadline = time.monotonic() + 2
        while received.count(b'\n') < len(records) and time.monotonic() < deadline:
            received += client.recv(65536)
        client.close()
        server.close()
        path = os.path.join(runs, '2026-12-15_09-30-12_wander.jsonl')
        with open(path, 'rb') as f:
            written = f.read()
        self.assertEqual(written, received)
        self.assertEqual([json.loads(line)['k'] for line in written.splitlines()], ['run', 'ev', 'c', 'end'])

        # The receiver writes the same file, and appends (without a second header) on a rejoin.
        out = temp_dir(self, 'recv')
        for _ in range(2):
            writer = RunWriter(out, quiet=True)
            for line in written.splitlines():
                writer.line(line)
        with open(os.path.join(out, '2026-12-15_09-30-12_wander.jsonl'), 'rb') as f:
            kinds = [json.loads(line)['k'] for line in f.read().splitlines()]
        self.assertEqual(kinds, ['run', 'ev', 'c', 'end', 'ev', 'c', 'end'])

    def test_flow_quality_timing_and_bus_counts_from_a_version_5_head(self):
        robot = make_robot()
        navigator = StraightNavigator(robot)
        records = self.run_cycles(robot, navigator, 3)
        squal, reads, rejects, shutter = records[-1]['fq']
        self.assertEqual((squal, rejects, shutter), (60, 0, 300))
        self.assertEqual(reads - records[0]['fq'][1], 2)   # a running count
        self.assertEqual(records[-1]['ht'], [3.0, 9, 0])  # 3 ms, in bus handling
        self.assertEqual(robot.sensor_manager.head_timing.step_name, 'bus')
        self.assertEqual(robot.sensor_manager.sensor_group.head_version, 5)
        answered, bad = records[-1]['hb']
        self.assertEqual((answered - records[0]['hb'][0], bad), (2, 0))   # one answered read a cycle
        self.assertTrue(records[-1]['head_ok'])

    def test_a_version_2_head_gives_flow_quality_but_no_timing(self):
        robot = make_robot()
        sim_read = robot.interface.read_data

        def version_2(dev_id, address, length, timeout_ms=None):
            if dev_id == 131:
                if address + length > 52:
                    raise BusError(BusError.TIMEOUT, 'range error')
                if address == 2:
                    return bytes([2])
            return sim_read(dev_id, address, length, timeout_ms)

        robot.interface.read_data = version_2
        records = self.run_cycles(robot, StraightNavigator(robot), 3)
        self.assertIn('fq', records[-1])
        self.assertNotIn('ht', records[-1])
        self.assertNotIn('hb', records[-1])
        self.assertTrue(records[-1]['head_ok'])

    def test_a_version_3_head_gives_timing_but_no_bus_counts(self):
        robot = make_robot()
        sim_read = robot.interface.read_data

        def version_3(dev_id, address, length, timeout_ms=None):
            if dev_id == 131:
                if address + length > 56:
                    raise BusError(BusError.TIMEOUT, 'range error')
                if address == 2:
                    return bytes([3])
            return sim_read(dev_id, address, length, timeout_ms)

        robot.interface.read_data = version_3
        records = self.run_cycles(robot, StraightNavigator(robot), 3)
        self.assertIn('ht', records[-1])
        self.assertNotIn('hb', records[-1])
        self.assertTrue(records[-1]['head_ok'])

    def test_an_old_head_still_reads_without_flow_quality(self):
        robot = make_robot()
        sim_read = robot.interface.read_data

        def old_head(dev_id, address, length, timeout_ms=None):
            if dev_id == 131:
                if address + length > 47:   # its table ends at 46, and it refuses a read past that
                    raise BusError(BusError.TIMEOUT, 'range error')
                if address == 2:
                    return bytes([1])
            return sim_read(dev_id, address, length, timeout_ms)

        robot.interface.read_data = old_head
        robot.interface.ranges['Front'] = 400
        records = self.run_cycles(robot, StraightNavigator(robot), 6)
        self.assertNotIn('fq', records[-1])
        self.assertTrue(records[-1]['head_ok'])
        self.assertEqual(records[-1]['rng'][2], 400)
        self.assertEqual(robot.sensor_manager.sensor_group.head_version, 1)

    NO_CORE = 10 ** 6   # pin_to_core leaves the test process alone

    def run_logger(self, q, port, ppids):
        """Run logger_main here (it ignores Ctrl-C: not for the test process), with os.getppid
        answering from ppids, and the checks due every pass. Returns how long it ran."""
        runs = temp_dir(self, 'runs')
        started = time.monotonic()
        with mock.patch.object(cyclelog.signal, 'signal'), \
                mock.patch.object(cyclelog.os, 'getppid', side_effect=ppids), \
                mock.patch.object(cyclelog, 'PARENT_CHECK_S', 0), \
                mock.patch.object(cyclelog, 'LISTEN_RETRY_S', 0), \
                mock.patch('builtins.print'):
            cyclelog.logger_main(q, runs, port, self.NO_CORE)
        return time.monotonic() - started

    def test_logger_stops_when_orphaned(self):
        # Killed outright, the control process never sends the None that stops the logger; left
        # running, the logger held port 5555 and the next Roz's couldn't serve the stream.
        ppids = iter([100] * 5 + [1] * 100)   # reparented to init after a few passes
        self.assertLess(self.run_logger(queue.Queue(), 0, ppids), 2)

    def test_logger_takes_its_port_when_it_comes_free(self):
        holder = socket.socket()
        holder.bind(('', 0))
        holder.listen(1)
        port = holder.getsockname()[1]
        listening = []

        def ppids():
            for n in range(1000):
                if n == 5:
                    holder.close()   # the old logger goes
                if n > 5:
                    try:
                        socket.create_connection(('127.0.0.1', port), timeout=0.2).close()
                        listening.append(n)
                        break
                    except OSError:
                        pass
                yield 100
            while True:
                yield 1

        self.run_logger(queue.Queue(), port, ppids())
        self.assertTrue(listening, 'the logger never took its port')


class LiveViewerTests(unittest.TestCase):
    """The receiver's live side (--live): the hub and its web server for viewer/timeline.html."""

    RUN = b'{"k":"run","start":"2026-12-15T09:30:12","ms":100,"mission":"Wander"}'

    def feed(self, hub, lines):
        for data in lines:
            hub.publish(data, json.loads(data))

    def drain(self, q):
        out = []
        while not q.empty():
            out.append(json.loads(q.get_nowait())['k'])
        return out

    def test_a_late_viewer_gets_the_run_so_far(self):
        hub = LiveHub()
        self.feed(hub, [b'{"k":"ev","ms":90,"src":"Robot","msg":"Standing"}', self.RUN,
                        b'{"k":"c","ms":120,"n":0}', b'{"k":"c","ms":140,"n":1}'])
        q = hub.subscribe()
        self.assertEqual(self.drain(q), ['link', 'run', 'c', 'c'])   # not the event from before the run
        self.feed(hub, [b'{"k":"c","ms":160,"n":2}'])
        self.assertEqual(self.drain(q), ['c'])

    def test_a_reconnect_keeps_the_run_and_end_clears_it(self):
        hub = LiveHub()
        self.feed(hub, [self.RUN, b'{"k":"c","ms":120,"n":0}'])
        self.feed(hub, [self.RUN, b'{"k":"c","ms":140,"n":1}'])   # the Pi re-sends the header on reconnect
        self.assertEqual([json.loads(d)['k'] for d in hub.run_lines], ['run', 'c', 'c'])
        self.feed(hub, [b'{"k":"end","ms":200,"cycles":2,"dropped":0}'])
        self.assertEqual(hub.run_lines, [])
        self.assertEqual(self.drain(hub.subscribe()), ['link'])

    def test_a_viewer_that_falls_behind_is_dropped(self):
        hub = LiveHub()
        hub.MAX_QUEUE = 3
        q = hub.subscribe()
        self.feed(hub, [self.RUN] + [b'{"k":"c","ms":%d,"n":%d}' % (120 + i, i) for i in range(5)])
        self.assertEqual(hub.viewers, [])
        self.assertIsNone(q.get_nowait())   # its stream ends; the browser reconnects

    def test_web_server_serves_the_viewer_and_the_stream(self):
        import urllib.request
        hub = LiveHub()
        self.feed(hub, [self.RUN, b'{"k":"c","ms":120,"n":0}'])
        page = tempfile.NamedTemporaryFile('wb', suffix='.html', delete=False)
        page.write(b'<!DOCTYPE html><title>viewer</title>')
        page.close()
        server = serve_live(hub, '127.0.0.1', 0, viewer_path=page.name)
        port = server.server_address[1]
        try:
            with urllib.request.urlopen('http://127.0.0.1:{}/'.format(port), timeout=5) as r:
                self.assertIn(b'<title>viewer</title>', r.read())
            with urllib.request.urlopen('http://127.0.0.1:{}/stream'.format(port), timeout=5) as r:
                self.assertEqual(r.headers['Content-Type'], 'text/event-stream')
                self.assertEqual(r.headers['Access-Control-Allow-Origin'], '*')
                kinds = []
                while len(kinds) < 3:
                    line = r.readline().strip()
                    if line.startswith(b'data: '):
                        kinds.append(json.loads(line[6:])['k'])
                self.assertEqual(kinds, ['link', 'run', 'c'])
        finally:
            server.shutdown()
            server.server_close()
            os.unlink(page.name)


class AnalyseTests(unittest.TestCase):
    """The task 2 analysis (roz/analyse.py), on the viewer's committed sample run."""

    SAMPLE = os.path.join(os.path.dirname(__file__), '..', '..', 'viewer', 'samples', '2026-12-15_09-30-10_wander.jsonl')

    def sample(self):
        runs = analyse.read_runs(self.SAMPLE)
        self.assertEqual(len(runs), 1)
        return runs[0]

    def test_agrees_with_the_viewer(self):
        # The same figures the timeline viewer's run summary shows for this sample.
        m = analyse.analyse(self.sample())
        self.assertEqual((m['cycles'], m['front_triggers'], m['likely_phantoms'], m['sudden_drops']), (2960, 4, 1, 0))
        self.assertEqual([t['n'] for t in m['triggers'] if t['level']], [1483])
        self.assertEqual(m['floor_readings'], 49)
        self.assertEqual((m['side_left'], m['side_right'], m['head_read_failures']), (3, 2, 7))
        self.assertEqual((m['volts_first'], m['volts_min'], m['volts_last']), (12.3, 11.4, 12.2))

    def test_motion_and_gait(self):
        m = analyse.analyse(self.sample())
        # The sample dead-reckons from the commanded speed, so the two distances agree.
        self.assertAlmostEqual(m['commanded_mm'], m['dead_reckoned_mm'], delta=m['commanded_mm'] * 0.01)
        self.assertLess(abs(m['drift_deg_per_m']), 2)
        self.assertEqual(len(m['turns']), 3)          # the three front-obstacle turns in place
        self.assertGreater(m['pitch_swing_median'], 10)   # the simulated trot rocking
        self.assertEqual(len(m['pitch_profile']), 40)

    def test_a_nose_down_setting_changes_the_phantom_call(self):
        m = analyse.analyse(self.sample(), nose_down=-20)   # nothing is that far down
        self.assertEqual((m['likely_phantoms'], m['sudden_drops'], m['floor_readings']), (0, 1, 0))

    def test_verdict(self):
        m = analyse.analyse(self.sample())
        self.assertEqual(m['verdict'][0], analyse.BAD)
        self.assertEqual(m['health']['  likely phantoms'], (analyse.BAD, '1 phantom obstacle turn'))
        self.assertEqual(m['health']['error events'][0], analyse.WARN)   # the 7 head read errors
        # Nothing counts as nose down at -20: the phantom becomes a sudden drop, a warning.
        m = analyse.analyse(self.sample(), nose_down=-20)
        self.assertNotIn('  likely phantoms', m['health'])
        self.assertEqual(m['health']['  other sudden drops'][0], analyse.WARN)
        self.assertEqual(analyse.verdict({}), (analyse.OK, 'went well'))

    def test_a_pause_is_not_a_gap(self):
        """Paused, the loop logs no cycles; that interval isn't a stall, but a stall elsewhere still is."""
        d = temp_dir(self, 'analyse')
        path = os.path.join(d, 'run.jsonl')

        def write(stall):
            ms = [1000 + 20 * i for i in range(50)]
            ms += [ms[-1] + 2500 + 20 * i for i in range(50)]          # 2.5 s paused, then resumed
            if stall:
                ms[10:] = [t + 300 for t in ms[10:]]                     # a 320 ms stall while walking
            lines = [{'k': 'run', 'ms': 990, 'mission': 'Straight', 'cycle_ms': 20}]
            lines += [{'k': 'c', 'ms': t, 'n': i} for i, t in enumerate(ms)]
            lines += [{'k': 'ev', 'ms': ms[49] + 5, 'src': 'Robot', 'msg': analyse.PAUSE_MSG},
                      {'k': 'ev', 'ms': ms[50] - 5, 'src': 'Robot', 'msg': 'Got URC command - resuming'}]
            with open(path, 'w') as f:
                f.write(''.join(json.dumps(r) + '\n' for r in lines))
            return analyse.analyse(analyse.read_runs(path)[0])

        m = write(stall=False)
        self.assertEqual((m['cycle_ms_mean'], m['cycle_ms_max'], m['paused_seconds']), (20, 20, 2.5))
        self.assertNotIn('cycle interval mean / max', m['health'])
        self.assertIn('(paused 2.5 s)', analyse.text_report(m))
        m = write(stall=True)
        self.assertEqual(m['cycle_ms_max'], 320)
        self.assertEqual(m['health']['cycle interval mean / max'], (analyse.BAD, 'a 320 ms gap'))

    def test_notes_and_markdown(self):
        d = temp_dir(self, 'analyse')
        path = os.path.join(d, 'run.jsonl')
        with open(self.SAMPLE, 'rb') as src, open(path, 'wb') as dst:
            dst.write(src.read())
        with open(os.path.join(d, 'run.notes.json'), 'w') as f:
            json.dump({'test': 'chair course', 'measured_mm': 3936, 'snags': 2, 'completed': False}, f)
        m = analyse.analyse(analyse.read_runs(path)[0])
        self.assertAlmostEqual(m['achieved_ratio'], 3936 / m['commanded_mm'])
        table = analyse.markdown_table([m, analyse.analyse(self.sample())])
        lines = table.splitlines()
        self.assertEqual(len(lines), 3 + len(analyse.ROWS))   # header, rule, verdict, then the rows
        self.assertTrue(lines[2].startswith('| verdict | ✗ '))
        self.assertTrue(all(line.count(' | ') >= 2 for line in lines[2:]))
        self.assertIn('| snags (notes) | ⚠ 2 | — |', table)
        self.assertEqual(m['health']['  achieved / commanded'][0], analyse.BAD)   # 0.50 of commanded
        self.assertEqual(m['health']['completed (notes)'], (analyse.BAD, 'not completed'))
        self.assertIn('chair course', lines[0])


class HeadingWrapTests(unittest.TestCase):
    """Task 6a: headings either side of 0/360 (suspected Smalltalk bugs, fixed here)."""

    def test_difference_wraps(self):
        self.assertEqual(heading_difference(359, 1), -2)
        self.assertEqual(heading_difference(1, 359), 2)
        self.assertEqual(heading_difference(90, 30), 60)
        self.assertEqual(heading_difference(10, 190), -180)

    def test_mean_heading(self):
        self.assertAlmostEqual(heading_difference(mean_heading([359, 1, 0, 358, 2]), 0), 0, places=9)
        self.assertAlmostEqual(mean_heading([80, 100]), 90)
        self.assertAlmostEqual(mean_heading([350, 20]), 5)

    def test_average_yaw_across_north(self):
        imu = make_robot().sensor_manager.imu
        for yaw in (358, 359, 0, 1, 2, 359, 0, 1, 358, 2):
            imu.yaw_history.add(yaw)
        self.assertEqual(imu.average_yaw(), 0)    # the plain average was 144
        for yaw in (355,) * 10:
            imu.yaw_history.add(yaw)
        self.assertEqual(imu.average_yaw(), 355)

    def test_steer_turns_the_short_way(self):
        robot = make_robot()
        for yaw in (359,) * 10:
            robot.sensor_manager.imu.yaw_history.add(yaw)
        # The target is along heading 1 (Point.polar frame): a 2 degree turn, increasing yaw.
        steer_towards(robot, Point.polar(1000, 1.0))
        self.assertLess(robot.rotation_speed, 0)          # negative rotation increases yaw
        self.assertGreater(robot.rotation_speed, -0.05)   # and gently; it was +0.75, the long way

    def test_quick_trip_starting_north(self):
        """The sim's corridor starts Roz at yaw 0; before the fix Quick Trip walked into the wall."""
        robot = Roz(urc_port_name=None)
        robot.interface = WorldSimInterface(robot, 'corridor', seed=2, step_seconds=0.02)
        robot.interface.sim.p.stumbles_per_minute = 0
        robot.trip_length_mm = 3000
        navigator = QuickTripNavigator(robot)
        sim = robot.interface.sim
        start = (sim.x, sim.y)
        clock = [0]
        states = []
        with mock.patch('roz.fsm.millis', lambda: clock[0]):
            for _ in range(4000):               # 80 s of cycles, on the sim's clock
                clock[0] += 20
                robot.update()
                navigator.update()
                name = navigator.state_machine.current_state.name
                if not states or states[-1] != name:
                    states.append(name)
                if name == 'Finished':
                    break
        self.assertEqual(states, ['Start', 'Walk To End Zone', 'Reached End Zone', 'Turn Around',
                                  'Walk To Start Zone', 'Finished'])
        self.assertAlmostEqual(navigator.start_heading, 0, delta=3)
        self.assertEqual(sim.bumps, 0)                    # never touched the corridor walls
        self.assertLess(math.dist(start, (sim.x, sim.y)), 250)   # back at the start zone


class DeadReckoningTests(unittest.TestCase):

    def test_scale_comes_from_the_gait(self):
        robot = Roz(urc_port_name=None)
        robot.interface = WorldSimInterface(robot, 'corridor', seed=1, step_seconds=0.02)
        robot.interface.sim.p.stumbles_per_minute = 0
        robot.interface.sim.p.imu_noise = 0      # a steady heading, so the walk is straight
        robot.update()                           # the first IMU reading
        start = robot.location
        robot.forward_speed = 120
        for _ in range(robot.gait.step_count):  # one gait cycle
            robot.update()
        walked = math.dist((start.x, start.y), (robot.location.x, robot.location.y))
        self.assertAlmostEqual(walked, 240, places=6)   # 2 x forward_speed per gait cycle
        # and it agrees with the simulated world, which takes the same steps
        self.assertAlmostEqual(robot.interface.sim.travelled, 240, delta=1e-6)

    def test_no_distance_without_the_gait(self):
        robot = make_robot()
        robot.update()
        robot.run_ik = False
        robot.forward_speed = 120
        for _ in range(40):
            robot.update()
        self.assertEqual((robot.location.x, robot.location.y), (0.0, 0.0))

    def test_quick_trip_length_is_a_parameter(self):
        robot = make_robot()
        robot.update()
        robot.trip_length_mm = 2900
        navigator = QuickTripNavigator(robot)
        navigator.enter_walk_to_end_zone()
        self.assertAlmostEqual(math.hypot(navigator.end_zone_location.x, navigator.end_zone_location.y), 2900)


class RangeSensorTests(unittest.TestCase):

    def test_no_target_reads_as_nothing_there(self):
        """The head's "no target" (and the old head's 0) reads as the short mode's reach, raw and
        averaged, instead of an obstacle against the nose (2026-12-19: 59% zeros facing open space)."""
        sensor = RangeSensor(None, 'Front')
        sensor.set_range(500)
        self.assertEqual((sensor.raw, sensor.range, sensor.no_target), (500, 500, False))
        sensor.set_range(RangeSensor.NO_TARGET)
        self.assertEqual((sensor.raw, sensor.no_target), (RangeSensor.OUT_OF_RANGE, True))
        self.assertEqual(sensor.range, 900)          # (500 + 1300) / 2
        sensor.set_range(0)
        self.assertEqual((sensor.raw, sensor.no_target), (RangeSensor.OUT_OF_RANGE, True))
        self.assertGreater(sensor.range, Roz.FRONT_SENSOR_OBSTACLE)


class WorldSimTests(unittest.TestCase):

    def test_sensors_see_the_walls(self):
        sim = WorldSim('corridor', seed=1)   # 500 mm from the end wall, in the middle of a 1.2 m corridor
        sim.yaw = 180                          # facing the end wall; the front sensor is 278 mm on, the side ones 23 mm out
        left, front_left, front, front_right, right = sim.ranges()
        self.assertAlmostEqual(front, 500 - 278, delta=25)
        self.assertAlmostEqual(left, 600 - 22.9, delta=25)
        self.assertAlmostEqual(right, 600 - 22.9, delta=25)
        self.assertLess(front_left, 330)         # the 45 degree cones reach the corner first
        sim.yaw = 0                              # 5.7 m of corridor ahead: out of range
        self.assertEqual(sim.ranges()[2], RangeSensor.NO_TARGET)

    def test_sensors_swing_with_the_head(self):
        sim = WorldSim('corridor', seed=1)
        sim.x, sim.y, sim.yaw = 1000, 600, 0
        for place, yaw, x, y in ((2, 0, 278, 0), (4, 0, 234, 22.9), (2, 90, 110, 168), (0, 90, 132.9, 124)):
            at = sim.sensor_position(sim.p.sensor_places[place], yaw)
            self.assertAlmostEqual(at[0], 1000 + x, places=6)
            self.assertAlmostEqual(at[1], 600 + y, places=6)

    def test_speed_scale_follows_the_gait(self):
        sim = WorldSim('corridor', seed=1)
        sim.p.stumbles_per_minute = 0
        x0 = sim.x
        for i in range(40):                      # one Amble gait cycle at full speed
            sim.step(0.02, 120, 0, 0, i / 40, 0.4, 120)
        self.assertAlmostEqual(sim.x - x0, 240, places=6)   # a stride (forward_speed) per half cycle
        for i in range(20):
            sim.step(0.02, 0, 0, 0.5, i / 40, 0.4, 120)
        self.assertAlmostEqual(sim.yaw, 360 - math.degrees(0.5), places=6)   # positive rotation decreases yaw

    def test_nose_down_sees_the_floor(self):
        sim = WorldSim('corridor', seed=1)
        sim.yaw = 0
        sim.pitch = -25
        self.assertAlmostEqual(sim.ranges()[2], 95 / math.sin(math.radians(25)), delta=25)
        sim.p.cone_below = 13.5                  # without the ROI, the full cone sees it sooner
        self.assertAlmostEqual(sim.ranges()[2], 95 / math.sin(math.radians(38.5)), delta=25)
        sim.p.cone_below = 0
        sim.pitch = -2                           # standing: the floor is out of range
        self.assertEqual(sim.ranges()[2], RangeSensor.NO_TARGET)
        self.assertGreater(sim.ranges()[0], 550)   # the side sensors don't

    def test_whiskers_feel_the_pocket_by_the_neck(self):
        world = {'name': 'pocket', 'walls': [], 'posts': [[0, 0, 12]], 'start': [-140, 60, 0]}
        iface = WorldSimInterface(None, world, seed=1)
        sim = iface.sim
        # Facing +x, the post 140 mm ahead and 60 mm to the left (-y is left): in the left pocket.
        sim.x, sim.y, sim.yaw = -140, 60, 0
        self.assertEqual(sim.whiskers(), [True, False])
        self.assertIn('left whisker pressed by post 0', sim.events[-1])
        self.assertEqual(iface.read_data(132, 32, 2), bytes([0, 1]))   # pulled up: pressed reads 0
        sim.y = -60                                       # the right pocket
        self.assertEqual(sim.whiskers(), [False, True])
        self.assertTrue(any('left whisker released' in e for e in sim.events))
        sim.x, sim.y = -210, 150                          # at the front left foot: not the pocket
        self.assertEqual(sim.whiskers(), [False, False])
        self.assertEqual(iface.read_data(132, 31, 4), bytes([1, 1, 1, 1]))   # button and A5-A7 open

    def test_walls_block(self):
        sim = WorldSim('corridor', seed=1)
        sim.yaw = 180
        for _ in range(200):
            sim.step(0.02, 120, 0, 0, 0, 0.4, 120)
        self.assertIsNone(footprint_hit(sim.world, sim.p, sim.x, sim.y, sim.yaw))   # stopped short
        self.assertGreater(sim.bumps, 0)

    def test_wander_in_a_room(self):
        robot = Roz(urc_port_name=None)
        robot.interface = WorldSimInterface(robot, 'room', seed=3, step_seconds=0.02)
        navigator = RandomWalkNavigator(robot)
        sim = robot.interface.sim
        start = (sim.x, sim.y)
        log_fields = []
        decisions = set()
        for _ in range(3000):                   # 60 s of cycles, without waiting for them
            robot.update()
            navigator.update()
            decisions.add(navigator.decision)
            log_fields.append(robot.interface.log_cycle())
            self.assertIsNone(footprint_hit(sim.world, sim.p, sim.x, sim.y, sim.yaw, sim.feet, sim.tail_curl))
        self.assertGreater(math.dist(start, (sim.x, sim.y)) + sim.travelled, 1000)
        self.assertTrue(decisions - {None})      # it met something and avoided it
        self.assertEqual(len(log_fields[0]['true']), 3)


def count_flow_reads(sm, i, dropped):
    """The head's flow read counts (firmware 2): a read every 50 ms, two in each five 20 ms
    cycles, and dropped (a share, 0..1) of them rejected for low SQUAL. Counts wrap at 256."""
    if dropped is None:
        return
    fq = sm.flow_quality
    if i % 5 in (0, 2):
        fq.reads = (fq.reads + 1) % 256
        fq.made += 1
        if fq.rejected < dropped * fq.made:
            fq.rejected += 1
            fq.rejects = (fq.rejects + 1) % 256


class StuckTests(unittest.TestCase):
    """Task 8: stuck detection (IMU, front range and flow together) and the escape."""

    class FakeRobot:
        """Just what StuckDetector reads, fed one cycle at a time."""
        def __init__(self):
            from types import SimpleNamespace as NS
            self.gait = NS(step_count=40, push_step_count=20)
            self.run_ik = True
            self.motion = NS(forward_speed=120, side_speed=0, rotation_speed=0.0)
            self.sensor_manager = NS(front_range=NS(raw=None), imu=NS(pitch=0, roll=0, yaw=90),
                                     flow=NS(x=0, y=0))

        @property
        def forward_speed(self):
            return self.motion.forward_speed

        @property
        def location(self):
            return Point(0, 0)

    def feed(self, cycles, front, flow_per_cycle, yaw_per_cycle=0.0, rock=True, flow_scale=1.0, dropped=None):
        """Run the detector for some 20 ms cycles; front(i) gives the front reading. Returns the cycle
        it called stuck at, or None. dropped: the share of the head's flow reads rejected for low
        SQUAL (None: an older head that doesn't say)."""
        from types import SimpleNamespace as NS
        robot = self.FakeRobot()
        det = StuckDetector(robot)
        sm = robot.sensor_manager
        if dropped is not None:
            sm.flow_quality = NS(squal=10, reads=250, rejects=250, shutter=8191, made=0, rejected=0)  # wraps soon
        flow, yaw = 0.0, 90.0
        for i in range(cycles):
            count_flow_reads(sm, i, dropped)
            sm.front_range.raw = front(i)
            sm.imu.pitch = round(-2 + (6 * math.sin(2 * math.pi * i / 40) if rock else 0))
            yaw += yaw_per_cycle
            sm.imu.yaw = round(yaw) % 360
            flow += flow_per_cycle * flow_scale
            sm.flow.x, sm.flow.y = round(flow * 0.6), round(flow * 0.8)   # axes don't matter
            if det.update(True):
                self.det = det
                return i
        self.det = det
        return None

    def feed_turn(self, cycles, yaw_per_cycle, flow_per_cycle=0.0):
        """Turning in place at rotation 0.5 (about 1.4 degrees a cycle, yaw decreasing)."""
        robot = self.FakeRobot()
        robot.motion.forward_speed, robot.motion.rotation_speed = 0, 0.5
        det = StuckDetector(robot)
        sm = robot.sensor_manager
        yaw, flow = 90.0, 0.0
        for i in range(cycles):
            yaw += yaw_per_cycle
            flow += flow_per_cycle
            sm.imu.yaw = round(yaw) % 360
            sm.flow.x, sm.flow.y = 0, round(flow)
            if det.update(True):
                self.det = det
                return i
        self.det = det
        return None

    def test_flow_trust(self):
        from roz.stuck import flow_trust
        self.assertEqual(flow_trust(None, (10, 0)), 1.0)            # an older head: as before
        self.assertEqual(flow_trust((10, 5), (50, 5)), 1.0)        # none dropped
        self.assertAlmostEqual(flow_trust((10, 5), (50, 15)), 40 / 30)   # a quarter dropped: scaled up
        self.assertIsNone(flow_trust((10, 5), (50, 30)))           # more than half: blind
        self.assertIsNone(flow_trust((10, 5), (10, 5)))            # no reads at all
        self.assertAlmostEqual(flow_trust((250, 250), (34, 254)), 40 / 36)   # across the wrap at 256

    def test_flow_that_cant_see_the_floor_doesnt_vote(self):
        # The black rug, 2026-12-20 08:42: SQUAL 9-25, every flow read dropped, 0 counts while Roz
        # walked; front out of range. The flow voted stuck and the escape began.
        open_space = lambda i: 1300
        self.assertIsNotNone(self.feed(600, open_space, 0))             # an older head: flow stuck
        self.assertIsNone(self.feed(600, open_space, 0, dropped=1.0))  # now: no votes, not stuck
        self.assertEqual(self.det.evidence['votes'], [])
        rejects, reads = self.det.evidence['flow_dropped']
        self.assertEqual(rejects, reads)
        # Pinned at something in front, the range still calls it, as when the flow is out of service.
        self.assertIsNotNone(self.feed(900, lambda i: 400, 0, dropped=1.0))
        self.assertEqual(self.det.evidence['votes'], ['range stuck'])

    def test_some_dropped_flow_reads_are_made_up_for(self):
        # A third of the reads dropped (their motion is lost): the window's counts (here 120, a count
        # a cycle over 3 gait cycles) are scaled up by the reads over the reads kept.
        self.feed(600, lambda i: 1300, 1.0, dropped=1 / 3)
        ev = self.det.evidence
        rejects, reads = ev['flow_dropped']
        self.assertGreater(rejects, 0)
        self.assertAlmostEqual(ev['flow_counts'], 120 * reads / (reads - rejects), delta=3)

    def test_a_blocked_turn_in_place_is_stuck(self):
        self.assertLess(self.feed_turn(300, 0), 90)                 # judged after 2 gait cycles
        self.assertEqual(self.det.stuck_kind, 'turning')
        self.assertIn('imu stuck', self.det.evidence['votes'])

    def test_a_turn_that_turns_is_not_stuck(self):
        self.assertIsNone(self.feed_turn(300, -1.4, 4))

    def test_the_tail_tucks_turning_in_place_and_stepping_sideways(self):
        robot = Roz(urc_port_name=None)
        robot.interface = WorldSimInterface(robot, 'room', seed=1, step_seconds=0.02)   # the sim turns curling on
        robot.run_ik = True
        robot.update()
        self.assertTrue(robot.tail.CURL_UNITS)
        robot.motion.rotation_speed = 0.5                 # turning left: curls left
        for _ in range(30):
            robot.update()
        self.assertEqual(robot.tail.curl, -1.0)
        self.assertLess(robot.tail.joint_named('Tail End').servo.desired_position, 511)
        robot.motion.rotation_speed = -0.5                # turning right: curls right
        for _ in range(50):
            robot.update()
        self.assertEqual(robot.tail.curl, 1.0)
        self.assertGreater(robot.tail.joint_named('Tail End').servo.desired_position, 511)
        robot.motion.rotation_speed, robot.motion.side_speed = 0.0, 60       # stepping right: tucks left
        for _ in range(50):
            robot.update()
        self.assertEqual(robot.tail.curl, -1.0)
        robot.motion.side_speed = -45                     # back-left diagonal (escape): tucks right
        robot.motion.forward_speed = -45
        for _ in range(50):
            robot.update()
        self.assertEqual(robot.tail.curl, 1.0)
        self.assertEqual(robot.joints['Tail End'].servo.desired_position, 511 + robot.tail.CURL_UNITS)   # fully right
        robot.motion.side_speed = 0
        robot.motion.rotation_speed, robot.motion.forward_speed = 0.5, 120    # turning while walking: straight
        for _ in range(30):
            robot.update()
        self.assertEqual(robot.tail.curl, 0.0)
        self.assertEqual(robot.joints['Tail End'].servo.desired_position, 511)

    def test_walking_in_place_against_something_in_view(self):
        self.assertLess(self.feed(400, lambda i: 600, 0), 130)      # judged after 3 gait cycles (2.4 s)
        self.assertIn('range stuck', self.det.evidence['votes'])

    def test_walking_in_place_in_open_space_takes_the_flow(self):
        self.assertLess(self.feed(400, lambda i: 1300, 0), 130)
        self.assertEqual(self.det.evidence['votes'], ['flow stuck'])

    def test_walking_towards_a_wall_is_not_stuck(self):
        self.assertIsNone(self.feed(300, lambda i: 1100 - 6 * (i % 40) - 240 * (i // 40) % 900, 6))

    def test_the_floor_in_the_nose_dip_is_not_stuck(self):
        # Open floor: out of range except the floor at ~520 mm for a quarter of each gait cycle.
        self.assertIsNone(self.feed(600, lambda i: 520 if i % 40 < 10 else 1300, 6))

    def test_weak_flow_doesnt_overrule_a_flat_front_range(self):
        # Pinned against a wall corner on the mat (2026-12-19 14:57): the front held still, and the flow,
        # with no scale learned, read 160-310 net counts a window as Roz rocked back and forth.
        i = self.feed(600, lambda i: 650, 2)                 # 240 counts a window
        self.assertIsNotNone(i)
        self.assertEqual(self.det.evidence['votes'], ['range stuck'])

    def test_flow_overrules_a_flat_front_range(self):
        # Passing a chair at the cone edge holds the front reading, but the floor goes by.
        self.assertIsNone(self.feed(600, lambda i: 800, 6))

    def test_turning_and_a_still_body_are_not_judged(self):
        self.assertIsNone(self.feed(400, lambda i: 600, 0, yaw_per_cycle=0.2))   # 24 deg over the window
        self.assertIsNone(self.feed(400, lambda i: 600, 0, rock=False))          # the gait isn't stepping

    def test_flow_scale_is_learned_from_the_range(self):
        # Walking at a wall (range drops 6 mm per cycle) with flow at 4 counts per mm: the scale is learned.
        self.feed(1000, lambda i: 1100 - 6 * (i % 120), 6, flow_scale=4)
        self.assertAlmostEqual(self.det.flow_counts_per_mm, 4, delta=0.3)

    def kitchen(self, seed, detect):
        robot = Roz(urc_port_name=None)
        robot.stuck_detection = detect
        robot.interface = WorldSimInterface(robot, 'chairs', seed=seed, step_seconds=0.02)
        navigator = RandomWalkNavigator(robot)
        sim = robot.interface.sim
        clock = [0]
        longest = spell = 0
        with mock.patch('roz.fsm.millis', lambda: clock[0]), mock.patch('random.random', lambda: 0.3):
            for _ in range(5000):              # 100 s on the sim's clock
                clock[0] += 20
                robot.update()
                navigator.update()
                spell = spell + 1 if sim.blocked_since is not None else 0
                longest = max(longest, spell)
        return longest * 0.02, navigator, sim

    def test_kitchen_wander_gets_unstuck(self):
        """The kitchen's table and chair legs sit in the gaps between the range cones."""
        pinned, _, _ = self.kitchen(2, detect=False)
        self.assertGreater(pinned, 30)                 # pinned on a leg for most of the run
        pinned, navigator, sim = self.kitchen(2, detect=True)
        self.assertLess(pinned, 10)                    # detected in ~3 s, a 4 s scan, and away
        self.assertGreaterEqual(navigator.stuck_watch.episodes, 1)

    def loop_feed(self, seconds, decision, yaw, front):
        """Run a LoopWatch for some 20 ms cycles: decision(i), yaw(i) and front(i) give each cycle's
        values. Returns the cycle it called the loop at, or None."""
        watch = LoopWatch()
        for i in range(int(seconds / 0.02)):
            if watch.update(decision(i), yaw(i), front(i), i * 20):
                self.loop = watch
                return i
        self.loop = watch
        return None

    @staticmethod
    def flipping(i):
        """A front turn, then a front-left avoidance turn, every 1.2 s (the floor run's hooked leg)."""
        phase = i % 60
        return 'front' if phase < 20 else 'side-left' if phase < 40 else None

    def test_an_avoidance_loop_on_the_spot_is_stuck(self):
        i = self.loop_feed(20, self.flipping, lambda i: 50 + 10 * math.sin(i / 10), lambda i: 220 + (i % 7) * 5)
        self.assertIsNotNone(i)
        self.assertLess(i * 0.02, 9)                               # an 8 s window
        ev = self.loop.evidence
        self.assertEqual(ev['kind'], 'loop')
        self.assertLessEqual(ev['yaw_span'], LoopWatch.MAX_YAW_SPAN)

    def test_avoiding_that_gets_somewhere_is_not_a_loop(self):
        busy = lambda i: 220 + (i % 7) * 5
        # The heading moves on: turning away for real.
        self.assertIsNone(self.loop_feed(20, self.flipping, lambda i: (i * 0.2) % 360, busy))
        # The front changes: walking among things, not caught on one.
        self.assertIsNone(self.loop_feed(20, self.flipping, lambda i: 50, lambda i: 220 + (i // 50) * 60 % 700))
        # Nothing in range in front (a side-only shuffle along a wall).
        self.assertIsNone(self.loop_feed(20, self.flipping, lambda i: 50, lambda i: RangeSensor.OUT_OF_RANGE))
        # Too few turns: avoiding now and then.
        self.assertIsNone(self.loop_feed(20, lambda i: 'front' if i % 300 < 20 else None, lambda i: 50, busy))
        # The headings either side of north count as one band.
        self.assertIsNotNone(self.loop_feed(20, self.flipping, lambda i: (355 + 10 * math.sin(i / 10)) % 360, busy))

    @staticmethod
    def veer_feed(seconds, decision, yaw, forward=120):
        """Feed a VeerWatch 20 ms cycles; returns the first time (s) it fires, or None."""
        v = VeerWatch()
        for i in range(int(seconds * 50)):
            if v.update(decision(i), forward, yaw(i) % 360, i * 20):
                return i * 20 / 1000
        return None

    def test_a_veer_that_doesnt_turn_is_stuck(self):
        # Wedged in a wall corner (2026-12-19 14:57): side-right for 24 s, the heading drifting the wrong way.
        t = self.veer_feed(10, lambda i: 'side-right', lambda i: 5 + i * 0.01)
        self.assertAlmostEqual(t, VeerWatch.MIN_MS / 1000, delta=0.05)
        # Turning, but too slowly to be free (2 degrees a second), across north.
        self.assertIsNotNone(self.veer_feed(10, lambda i: 'side-left', lambda i: 359 + i * 0.04))

    def test_a_free_veer_is_not_stuck(self):
        # A free veer turns about 20 degrees a second, the commanded way, for as long as it lasts.
        self.assertIsNone(self.veer_feed(10, lambda i: 'side-right', lambda i: 30 - i * 0.4))
        self.assertIsNone(self.veer_feed(10, lambda i: 'side-left', lambda i: 350 + i * 0.4))
        # Short veers with longer breaks between them never last long enough.
        self.assertIsNone(self.veer_feed(10, lambda i: 'side-right' if i % 160 < 100 else None, lambda i: 30))
        # Veering half the time, but turning about 20 degrees a second while it does: free.
        flips = lambda i: 'side-left' if i % 25 < 15 else None
        self.assertIsNone(self.veer_feed(30, flips, lambda i: 100 + 0.4 * (i // 25 * 15 + min(i % 25, 15))))

    def test_a_veer_with_short_breaks_that_doesnt_turn_is_stuck(self):
        # At a chair leg (2026-12-20 09:15), the navigator flipped between veering and walking straight
        # every half second for 29 s, the heading steady: the breaks don't start the watch afresh.
        flips = lambda i: 'side-left' if i % 25 < 15 else None
        t = self.veer_feed(30, flips, lambda i: 110 + (i % 7) * 0.3)
        self.assertIsNotNone(t)
        self.assertLess(t, 6)   # 3 s of veering, at 60% of the time

    def test_a_free_veer_in_short_bursts_is_not_stuck(self):
        # Veering a third of the time, at about 20 degrees a second, walking straight between (the
        # sim kitchen, seed 3): counting the breaks as veering made it too slow a turn.
        bursts = lambda i: 'side-right' if i % 45 < 15 else None
        self.assertIsNone(self.veer_feed(30, bursts, lambda i: 200 - 0.4 * (i // 45 * 15 + min(i % 45, 15))))
        # Not walking forward, or not veering: not this check's business.
        self.assertIsNone(self.veer_feed(10, lambda i: 'side-right', lambda i: 30, forward=0))
        self.assertIsNone(self.veer_feed(10, lambda i: 'front', lambda i: 30))

    @staticmethod
    def hooked_world():
        """A chair leg inside the right front leg, between it and the head, a post 200 mm ahead
        of the front sensor and one 260 mm out at -70 degrees from the front left one: the front turn left and the front-left
        avoidance turn right take turns, and Roz can't walk on (floor run 2026-12-19, in the sim)."""
        x0, y0 = 2000, 2000
        b = (253.7 + 260 * math.cos(math.radians(-70)), -12.5 + 260 * math.sin(math.radians(-70)))
        posts = [[x0 + 160, y0 + 95, 15], [x0 + 478, y0, 15], [x0 + b[0], y0 + b[1], 15]]
        walls = [[0, 0, 4000, 0], [4000, 0, 4000, 4000], [4000, 4000, 0, 4000], [0, 4000, 0, 0]]
        return {'name': 'hooked', 'walls': walls, 'posts': posts, 'start': [x0, y0, 0]}

    def hooked(self, detect, seconds=40, world=None):
        robot = Roz(urc_port_name=None)
        robot.stuck_detection = detect
        robot.interface = WorldSimInterface(robot, world or self.hooked_world(), seed=1, step_seconds=0.02)
        sim = robot.interface.sim
        sim.p.stumbles_per_minute = 0
        navigator = RandomWalkNavigator(robot)
        clock, starts, prev, logged = [0], 0, None, []
        quiet = lambda *a, **k: None
        with mock.patch('roz.fsm.millis', lambda: clock[0]), mock.patch('random.random', lambda: 0.3), \
                mock.patch('roz.navigators.log', quiet), mock.patch('roz.fsm.log', quiet), \
                mock.patch('roz.stuck.log', lambda m, *a, **k: logged.append(m)):
            for _ in range(int(seconds / 0.02)):
                clock[0] += 20
                robot.update()
                navigator.update()
                d = navigator.decision
                starts += d in LoopWatch.AVOIDING and d != prev
                prev = d
        return math.hypot(sim.x - 2000, sim.y - 2000), starts, navigator, logged

    def test_a_hooked_leg_in_an_avoidance_loop_gets_unstuck(self):
        """The floor run's second stuck: StuckDetector alone never judged it."""
        moved, starts, navigator, _ = self.hooked(detect=False)
        self.assertLess(moved, 20)                     # held by the hooked leg all run
        self.assertGreater(starts, 100)                # turning one way, then the other
        self.assertEqual(navigator.stuck_watch, None)
        with mock.patch.object(LoopWatch, 'update', lambda *a: False):
            moved, _, navigator, _ = self.hooked(detect=True)
        self.assertLess(moved, 20)                     # without the loop watch: still held
        self.assertEqual(navigator.stuck_watch.episodes, 0)
        moved, _, navigator, logged = self.hooked(detect=True)
        self.assertGreater(moved, 1000)                # caught, freed, and away
        self.assertGreaterEqual(navigator.stuck_watch.episodes, 1)
        self.assertIn('avoidance loop', logged[0])

    @staticmethod
    def veer_world():
        """The same chair leg hooked inside the right front leg, and a post out at the head's right:
        the navigator veers left away from it for good, and the hooked leg holds the heading."""
        x0, y0 = 2000, 2000
        walls = [[0, 0, 4000, 0], [4000, 0, 4000, 4000], [4000, 4000, 0, 4000], [0, 4000, 0, 0]]
        return {'name': 'veer', 'walls': walls, 'posts': [[x0 + 160, y0 + 95, 15], [x0 + 300, y0 + 180, 30]],
                'start': [x0, y0, 0]}

    def test_a_hooked_veer_is_caught_by_the_veer_check(self):
        """The floor run of 2026-12-19 14:57: veering away from the right, held. In the sim the walking
        check also catches it, its flow being perfect; on the white tile it didn't, so turn it off."""
        with mock.patch.object(StuckDetector, 'update', lambda *a: False):
            with mock.patch.object(VeerWatch, 'update', lambda *a: False):
                moved, _, navigator, _ = self.hooked(True, 20, self.veer_world())
            self.assertLess(moved, 20)
            self.assertEqual(navigator.stuck_watch.episodes, 0)
            _, _, navigator, logged = self.hooked(True, 10, self.veer_world())
        self.assertGreaterEqual(navigator.stuck_watch.episodes, 1)
        self.assertIn('veering away (side-right)', logged[0])
        # (Getting free is another matter: hooked on one post and touching the other, every move in
        # the sim pulls against one of them.)

    def test_scan_covers_270_degrees_and_finds_the_corridor(self):
        """The 6 m x 1.2 m corridor, facing along it: open ahead, walls 600 mm to each side."""
        robot = corridor_robot(1500, 600, 0)
        scanner = Scanner(robot)
        cycles = 0
        while not scanner.update():
            robot.update()
            cycles += 1
        angles = [a for a, _ in scanner.samples]
        self.assertAlmostEqual(min(angles), -135, delta=1.5)
        self.assertAlmostEqual(max(angles), 135, delta=1.5)
        self.assertLess(cycles * 0.02, 4.5)                 # prepare + 3 s sweep + restore
        self.assertEqual(robot.orientation.forward_offset, 0)   # body back over its feet
        self.assertEqual(robot.head.yaw_position, 511)          # head centred
        angle, why = scanner.choose()
        self.assertAlmostEqual(angle, 0, delta=5, msg=why)      # straight down the corridor
        # Readings straight to the side see the wall 600 mm away.
        side = [r for a, r in scanner.samples if abs(abs(a) - 90) < 2]
        self.assertTrue(all(abs(r - 600) < 40 for r in side), side)

    def test_escape_turns_to_the_open_end(self):
        """Facing a corridor wall, 300 mm from the near end: the scan should turn Roz left (yaw
        decreasing to 0), down the long open end, not right into the near end."""
        robot = corridor_robot(300, 600, 90)
        sim = robot.interface.sim
        escape = Escape(robot)
        clock = [0]
        with mock.patch('roz.fsm.millis', lambda: clock[0]):
            for _ in range(1000):
                clock[0] += 20
                robot.update()
                escape.update()
                if escape.finished:
                    break
        self.assertTrue(escape.finished)
        # Turned left (the near end, yaw 180, is 300 mm away). After backing up Roz stands nearer one
        # wall, so the open run's middle leans towards the far wall: about 20 degrees off the axis.
        self.assertLess(abs(heading_difference(sim.yaw, 0)), 30)


class HouseWorldTests(unittest.TestCase):
    """The house: a living room and an L-shaped room round it, a doorway in each leg of the L."""

    def test_both_doorways_are_open(self):
        from roz.world import ray_distance
        world = load_world('house')
        self.assertGreater(ray_distance(world, 4000, 1650, 0), 2000)      # through the right doorway
        self.assertGreater(ray_distance(world, 2250, 3000, 90), 1500)     # through the bottom doorway
        self.assertLess(ray_distance(world, 4000, 2800, 0), 600)          # the wall beside it

    def test_wander_leaves_the_living_room(self):
        robot = Roz(urc_port_name=None)
        robot.interface = WorldSimInterface(robot, 'house', seed=0, step_seconds=0.02)
        navigator = RandomWalkNavigator(robot)
        sim = robot.interface.sim
        clock = [0]
        left = False
        random.seed(0)
        # 90 s. Seed 3 left at 37 s with the Smalltalk's turn exit, 62.5 s with the hysteresis (task
        # 3; over 12 seeds, 2 minutes each, the median was the same, 65 s and 64 s). The escape's
        # half-second standing still (2026-12-20) moved it: 11 of 12 seeds left within 2 minutes
        # (12 before), median about 64 s either way, but seed 3 wandered the living room for all
        # 120 s. Seed 0 leaves at 58 s with or without it.
        with mock.patch('roz.fsm.millis', lambda: clock[0]):
            for i in range(50 * 90):
                clock[0] += 20
                robot.update()
                navigator.update()
                if i % 25 == 0:
                    self.assertIsNone(footprint_hit(sim.world, sim.p, sim.x, sim.y, sim.yaw, sim.feet, sim.tail_curl))
                if sim.x > 4700 or sim.y > 3700:
                    left = True
                    break
        self.assertTrue(left)


class CornerTurnTests(unittest.TestCase):
    """The sim run of 2026-12-15 14:12:24: walking into a corner with the wall 300 mm to the right
    (just over the side threshold), Wander turned left, re-triggered, then turned right into the
    corner and went 200 degrees round. It should turn left, toward the room, every time."""

    def test_turns_toward_the_open_side_in_a_corner(self):
        world = {'name': 'corner', 'walls': [[0, 0, 4500, 0], [4500, 0, 4500, 3600], [4500, 3600, 0, 3600],
                                             [0, 3600, 0, 0]],
                 'posts': [], 'start': [3700, 3306, 0]}       # heading for the right-hand wall, the top wall 294 mm to the right
        robot = Roz(urc_port_name=None)
        robot.interface = WorldSimInterface(robot, world, seed=1, step_seconds=0.02)
        robot.interface.sim.p.stumbles_per_minute = 0
        navigator = RandomWalkNavigator(robot)
        sim = robot.interface.sim
        clock = [0]
        turns = []
        record = lambda m, c=None: turns.append(m) if m.startswith('Front obstacle') else None
        with mock.patch('roz.fsm.millis', lambda: clock[0]), mock.patch('roz.navigators.log', record), \
                mock.patch('random.random', lambda: 0.9):          # a coin toss would say right
            for _ in range(400):
                clock[0] += 20
                robot.update()
                navigator.update()
        self.assertTrue(turns)
        self.assertTrue(all('turning left' in t for t in turns), turns)
        self.assertIn('more room', turns[0])
        self.assertTrue(180 < sim.yaw % 360 < 330, sim.yaw)   # turned left, away from both walls, not round


class OpeningTests(unittest.TestCase):
    """Following a wall on the right, a 1 m doorway opens into a room: a coin flip says whether
    Wander turns into it."""
    WORLD = {'name': 'doorway',
             'walls': [[0, -200, 6000, -200], [6000, -200, 6000, 1000], [0, 1000, 0, -200],
                       [0, 1000, 2500, 1000], [3500, 1000, 6000, 1000],                     # the right wall, a doorway
                       [2000, 1000, 2000, 3000], [2000, 3000, 4000, 3000], [4000, 3000, 4000, 1000]],  # the room
             'posts': [], 'start': [600, 600, 0]}                 # the right wall 400 mm away

    def walk(self, coin, seconds=20):
        robot = Roz(urc_port_name=None)
        robot.interface = WorldSimInterface(robot, self.WORLD, seed=1, step_seconds=0.02)
        robot.interface.sim.p.stumbles_per_minute = 0
        navigator = RandomWalkNavigator(robot)
        sim = robot.interface.sim
        clock = [0]
        said = []
        deepest = 0
        record = lambda m, c=None: said.append(m) if m.startswith('Opening') else None
        with mock.patch('roz.fsm.millis', lambda: clock[0]), mock.patch('roz.navigators.log', record), \
                mock.patch('random.random', lambda: coin):
            for _ in range(int(seconds * 50)):
                clock[0] += 20
                robot.update()
                navigator.update()
                deepest = max(deepest, sim.y)
        return said, deepest, sim

    def test_heads_explores_the_opening(self):
        said, deepest, sim = self.walk(0.3)
        self.assertEqual(said[:1], ['Opening on the right: exploring it'])
        self.assertGreater(deepest, 1600)                 # well into the room
        self.assertEqual(sim.bumps, 0)                    # through the doorway without touching it

    def test_a_kitchen_doorway_seen_through_wide_cones(self):
        # The left readings from the sim run of 2026-12-15 14:42 passing the kitchen's 900 mm
        # opening: the wall at 270 mm, then open for only ~430 mm of walking (the cones meet the
        # edges early), then the annex's far wall. It counts, and fires as the far edge appears.
        from roz.navigators import OpeningWatch
        watch = OpeningWatch('left')
        readings = [270] * 40 + [1300] * 22 + [800] * 5        # 20 mm a cycle: 800, 440, 100 mm
        fired = [i for i, r in enumerate(readings) if watch.update(r, Point(0, 20 * i))]
        self.assertEqual(fired, [62])                          # the first cycle the far edge shows
        watch = OpeningWatch('left')                           # a gap between chair legs: too narrow
        readings = [270] * 40 + [1300] * 10 + [270] * 30
        self.assertFalse(any(watch.update(r, Point(0, 20 * i)) for i, r in enumerate(readings)))

    def test_tails_walks_on(self):
        said, deepest, _ = self.walk(0.9, seconds=12)
        self.assertEqual(said[:1], ['Opening on the right: walking on'])
        self.assertLess(deepest, 1000)                    # stayed in the corridor


class LegTrapTests(unittest.TestCase):
    """Jon's case: a chair leg beside the body, between the front and rear legs. Walking on, the rear
    leg hits it; backing up far, the front leg would. The escape should sidestep away from it."""

    def trap_robot(self, detect=True):
        world = {'name': 'trap', 'walls': [[0, 0, 5000, 0], [5000, 0, 5000, 4000], [5000, 4000, 0, 4000],
                                           [0, 4000, 0, 0]],
                 'posts': [[970, 2165, 15]],          # 30 mm behind the centre, in reach of the right feet
                 'start': [1000, 2000, 0]}
        robot = Roz(urc_port_name=None)
        robot.stuck_detection = detect
        robot.interface = WorldSimInterface(robot, world, seed=4, step_seconds=0.02)
        robot.interface.sim.p.stumbles_per_minute = 0
        return robot

    def run_for(self, robot, seconds):
        navigator = RandomWalkNavigator(robot)
        sim = robot.interface.sim
        clock = [0]
        moves = []
        with mock.patch('roz.fsm.millis', lambda: clock[0]), mock.patch('random.random', lambda: 0.3):
            for _ in range(int(seconds * 50)):
                clock[0] += 20
                robot.update()
                navigator.update()
                if navigator.escaping and navigator.stuck_watch.escape.move not in moves:
                    moves.append(navigator.stuck_watch.escape.move)
        return navigator, sim, moves

    def test_without_detection_the_rear_leg_pins_it(self):
        _, sim, _ = self.run_for(self.trap_robot(detect=False), 20)
        self.assertLess(math.dist((sim.x, sim.y), (1000, 2000)), 150)
        self.assertEqual(sim.blocked_by[0], 'rear right leg')

    def watch_move(self, counts_per_gait_cycle, gait_cycles, scale=None, dropped=None):
        """A back-up at the escape's speed (120 mm of gait travel a gait cycle), watched by MoveWatch."""
        from types import SimpleNamespace as NS
        from roz.stuck import MoveWatch
        robot = NS(gait=NS(step_count=40, push_step_count=20), forward_speed=-60, side_speed=0,
                   sensor_manager=NS(flow=NS(x=0, y=0)))
        if dropped is not None:
            robot.sensor_manager.flow_quality = NS(reads=0, rejects=0, made=0, rejected=0)
        watch = MoveWatch(robot, NS(flow_counts_per_mm=scale))
        flow = 0.0
        for i in range(40 * gait_cycles):
            count_flow_reads(robot.sensor_manager, i, dropped)
            self.assertFalse(watch.blocked())
            flow -= counts_per_gait_cycle / 40
            robot.sensor_manager.flow.y = round(flow)
        return watch

    def test_move_without_a_flow_scale_goes_by_the_gait(self):
        # The robot, 2026-12-16, held by Jon: 511 counts in the back-up's first gait cycle passed as
        # 511 mm and "free". Without a learned scale the counts aren't millimetres.
        watch = self.watch_move(511, 1)
        self.assertTrue(watch.by_gait)
        self.assertAlmostEqual(watch.moved_mm, 120, delta=5)    # the gait's travel, not 511
        self.assertFalse(watch.trusted())                       # and one gait cycle isn't enough
        watch = self.watch_move(511, 2)
        self.assertAlmostEqual(watch.moved_mm, 240, delta=5)
        self.assertTrue(watch.trusted())

    def test_move_with_a_flow_scale_goes_by_the_flow(self):
        watch = self.watch_move(511, 1, scale=4.0)
        self.assertFalse(watch.by_gait)
        self.assertAlmostEqual(watch.moved_mm, 511 / 4.0, delta=5)
        self.assertTrue(watch.trusted())

    def test_move_with_faint_flow_and_no_scale_gets_no_distance(self):
        watch = self.watch_move(20, 3)            # more than still, less than clearly moving
        self.assertEqual(watch.moved_mm, 0)

    def test_move_on_a_floor_the_flow_cant_see_goes_by_the_gait(self):
        # The black rug, 2026-12-20: every escape move was "blocked after 0 mm", in all directions,
        # for as long as the escape ran. Blind, the flow can't say blocked; the gait's travel counts.
        watch = self.watch_move(0, 2, scale=4.0, dropped=1.0)
        self.assertEqual(watch.blind, 2)
        self.assertTrue(watch.by_gait)
        self.assertAlmostEqual(watch.moved_mm, 240, delta=5)
        self.assertTrue(watch.trusted())
        # Seeing the floor, no flow is still blocked.
        from types import SimpleNamespace as NS
        from roz.stuck import MoveWatch
        robot = NS(gait=NS(step_count=40, push_step_count=20), forward_speed=-60, side_speed=0,
                   sensor_manager=NS(flow=NS(x=0, y=0), flow_quality=NS(reads=0, rejects=0, made=0, rejected=0)))
        watch = MoveWatch(robot, NS(flow_counts_per_mm=4.0))
        blocked = False
        for i in range(40):
            count_flow_reads(robot.sensor_manager, i, 0.0)
            blocked = watch.blocked()
        self.assertTrue(blocked)

    def test_escape_sidesteps_away_from_the_post(self):
        navigator, sim, moves = self.run_for(self.trap_robot(), 70)
        self.assertIn('sidestep left', moves)                       # away from the post, on the right
        self.assertGreater(math.dist((sim.x, sim.y), (970, 2165)), 600)   # and got well away from it
        self.assertIsNone(sim.blocked_since)


class ScanChooseTests(unittest.TestCase):
    """Scanner.choose when no gap fits: the same answer as the old window, without its 459 x 459
    steps (406 and 429 ms in one cycle on the Pi, 2026-12-16 and 2026-12-20)."""

    @staticmethod
    def old_most_open(samples, need, avoid_ahead):
        samples = sorted(samples)
        best_angle, best_mean = None, -1
        for angle, _ in samples:
            window = [r for a, r in samples if abs(a - angle) <= need / 2]
            mean = sum(window) / len(window)
            if mean > best_mean and abs(angle) >= avoid_ahead:
                best_angle, best_mean = angle, mean
        return best_angle, best_mean

    @staticmethod
    def scanner(seed):
        import random
        from roz.scan import Scanner
        rnd = random.Random(seed)
        s = Scanner.__new__(Scanner)
        s.samples = []
        for i in range(153):                      # a sweep: 153 head positions, 3 sensors 90 degrees apart
            look = -45 + i * 90 / 153 + rnd.uniform(-0.3, 0.3)
            for base in (-90, 0, 90):
                s.samples.append((base + look, rnd.randint(120, 980)))   # nothing open: no gap fits
        return s

    def test_same_answer_as_before(self):
        for seed in range(40):
            s = self.scanner(seed)
            for avoid in (0, 45):
                old_angle, old_mean = self.old_most_open(s.samples, s.needed_width(), avoid)
                angle, why = s.choose(avoid_ahead=avoid, boxed_in=400)
                if old_mean < 400:
                    self.assertEqual(angle, 180, (seed, avoid))
                else:
                    self.assertEqual(angle, round(old_angle), (seed, avoid))
                    self.assertIn('{:.0f} mm'.format(old_mean), why)

    def test_quick(self):
        import time
        s = self.scanner(1)
        start = time.perf_counter()
        for _ in range(10):
            s.choose(avoid_ahead=45, boxed_in=400)
        self.assertLess((time.perf_counter() - start) / 10, 0.002)   # it was 7 ms here, 429 on the Pi


class FrontTurnChainTests(unittest.TestCase):
    """The front-obstacle turn goes the same way as the last if the front re-triggers within
    SAME_TURN_MS, but only for SAME_TURN_MAX degrees in a row (2026-12-20 20:31, the laundry room:
    four laps left, the way out open on the right each lap)."""

    def turns(self, stops):
        """stops: (heading, L, FL, FR, R) at each front trigger, 1.5 s apart. The turns taken."""
        robot = make_robot()
        nav = RandomWalkNavigator(robot)
        clock, reading, out = [100000], {}, []
        props = {name: property(lambda self, n=name: reading[n])
                 for name in ('direct_heading', 'left_range', 'front_left_range', 'front_right_range', 'right_range')}
        with mock.patch('roz.fsm.millis', lambda: clock[0]), mock.patch('roz.navigators.log'), \
                mock.patch.multiple(Roz, **props):
            for heading, l, fl, fr, r in stops:
                reading.update(direct_heading=heading, left_range=l, front_left_range=fl,
                               front_right_range=fr, right_range=r)
                nav.enter_obstacle_avoidance()
                out.append(nav.turn)
                clock[0] += 1000
                nav.exit_obstacle_avoidance()
                clock[0] += 1500
        return out

    def test_the_laundry_room(self):
        # The 20:31 run's stops (heading, then L FL FR R): the first by room, then a lap left; at
        # heading 16 the way out is open on the right.
        stops = [(245, 814, 799, 322, 331), (199, 605, 233, 338, 384), (106, 1002, 375, 195, 246),
                 (16, 625, 259, 1300, 1243)]
        self.assertEqual(self.turns(stops), ['left', 'left', 'left', 'right'])

    def test_a_short_chain_still_goes_the_same_way(self):
        # A corner: left by room, then the front re-triggers 90 degrees on with more room right.
        self.assertEqual(self.turns([(0, 900, 900, 300, 300), (270, 300, 300, 900, 900)]), ['left', 'left'])


class SameTrapTests(unittest.TestCase):
    """Caught again at the same trap, the escape does something else (2026-12-20 19:27, a chair leg,
    four times: each time backing up "freed" Roz, with the back of the head hooked on the leg, and it
    turned the same way): it turns somewhere new."""

    @staticmethod
    def scanner():
        s = Scanner.__new__(Scanner)
        s.samples = []
        for i in range(400):
            angle = -130 + i * 260 / 400
            open_ = 60 <= angle <= 115 or -120 <= angle <= -75
            s.samples.append((angle, 1000 if open_ else 300))
        return s

    def test_choose_keeps_away_from_turns_that_didnt_help(self):
        s = self.scanner()
        first, _ = s.choose(avoid_ahead=45)
        self.assertAlmostEqual(first, 87, delta=2)                    # the wider gap
        second, why = s.choose(avoid_ahead=45, avoid=[first])
        self.assertAlmostEqual(second, -97, delta=2)                  # the other one
        third, why = s.choose(avoid_ahead=45, avoid=[first, second])
        self.assertAlmostEqual(third, first, delta=2)                 # nowhere else
        self.assertIn('nowhere else', why)

    def test_stuck_watch_remembers_the_trap(self):
        from roz.stuck import StuckWatch
        robot = make_robot()
        watch = StuckWatch(robot)
        clock = [100000]
        evidence = {'kind': 'veer', 'decision': 'side-right', 'seconds': 3.0, 'turned': 1}
        def stuck(active):         # the detector says stuck (it is reset after each escape)
            watch.detector.evidence, watch.detector.stuck_from = evidence, None
            return True

        with mock.patch('roz.fsm.millis', lambda: clock[0]), mock.patch('roz.stuck.log'), \
                mock.patch.object(watch.detector, 'update', stuck), \
                mock.patch.object(Escape, 'update', lambda self: None):
            self.assertTrue(watch.check(True))
            self.assertEqual(watch.escape.avoid_headings, ())
            # It backs up, is "freed", turns to heading 57 and hands back...
            watch.escape.finished, watch.escape.target_heading = True, 57
            self.assertFalse(watch.step_escape())
            # ...and is caught again 11 s later at the same place.
            clock[0] += 11000
            self.assertTrue(watch.check(True))
            self.assertEqual(watch.escape.avoid_headings, (57,))
            watch.escape.finished, watch.escape.target_heading = True, 140
            watch.step_escape()
            clock[0] += 11000
            watch.check(True)
            self.assertEqual(watch.escape.avoid_headings, (57, 140))
            # Another post, straight after: a new trap too (time alone doesn't make it the same one).
            watch.escape.finished = True
            watch.step_escape()
            clock[0] += 5000
            robot.sensor_manager.location_manager.position = Point(1500, 0)
            watch.check(True)
            self.assertEqual(watch.escape.avoid_headings, ())
            self.assertGreaterEqual(watch.escape.level, 1)         # but the level still goes up
            robot.sensor_manager.location_manager.position = Point(0, 0)
            # Somewhere else, a minute later: a new trap.
            watch.escape.finished = True
            watch.step_escape()
            clock[0] += 60000
            robot.sensor_manager.location_manager.position = Point(3000, 3000)
            watch.check(True)
            self.assertEqual(watch.escape.avoid_headings, ())

    def test_a_mission_starts_with_the_head_and_body_centred(self):
        robot = make_robot()
        robot.head.yaw_position = 404              # a mission ended mid-scan (2026-12-20 19:28)
        robot.orientation.forward_offset = -30
        robot.tail.curl = robot.tail.curl_target = 0.6
        robot.motion.side_speed, robot.rotation_speed = 60, 0.4
        logged = []
        with mock.patch('roz.robot.log', lambda m, c=None: logged.append(m)):
            robot.centre_head_and_body()
        self.assertEqual(robot.head.yaw_position, robot.head.YAW_CENTRE)
        self.assertEqual(robot.orientation.forward_offset, 0)
        self.assertEqual((robot.tail.curl, robot.tail.curl_target), (0.0, 0.0))
        self.assertEqual((robot.motion.side_speed, robot.rotation_speed), (0, 0))
        self.assertTrue(logged[0].startswith('Centred what an unfinished move left: head yaw 404, forward offset -30'))
        with mock.patch.object(robot, 'centre_head_and_body') as centre, \
                mock.patch.object(robot, 'transition_to'), mock.patch.object(robot.interface, 'transition'):
            robot.stand_up()
        centre.assert_called_once()


class AxisServoTests(unittest.TestCase):
    """The vertical-axis servos (coxas, head yaw, tail): position, speed and load in one Sync Read a
    cycle, for telling where something presses on Roz (2026-12-20)."""

    def test_one_sync_read_of_the_seven(self):
        import struct
        robot = make_robot()
        calls = []

        def sync_read(ids, address, length, timeout_ms=None):
            calls.append((tuple(ids), address, length))
            blocks = [struct.pack('<HHH', 500 + i, 0, 0) for i in ids]
            blocks[0] = struct.pack('<HHH', 480, 1024 + 12, 1024 + 512)   # LF Coxa: clockwise, half load
            blocks[4] = None                                              # the head yaw didn't answer
            return blocks

        with mock.patch.object(robot.interface, 'sync_read', sync_read):
            robot.read_axis_servos()
        self.assertEqual(calls, [((1, 2, 7, 8, 13, 14, 15), 36, 6)])
        self.assertEqual(robot.axis_servos[1], (480, -12, -50))
        self.assertEqual(robot.axis_servos[2], (502, 0, 0))
        self.assertIsNone(robot.axis_servos[13])
        from roz.stuck import axis_servos_text
        text = axis_servos_text(robot)
        self.assertIn('LF Coxa at 480 load -50%', text)            # no goal written yet
        robot.servo_with_id(1).desired_position = 500
        self.assertIn('LF Coxa -20 load -50%', axis_servos_text(robot))
        self.assertIn('Head Yaw no answer', text)
        record = cyclelog.cycle_record(robot, StraightNavigator(robot), 1, 5.0)
        self.assertEqual(record['ax'][0], [480, -12, -50])
        self.assertIsNone(record['ax'][4])
        with mock.patch.object(robot.interface, 'sync_read', mock.Mock(side_effect=BusError(BusError.TIMEOUT, 'x'))):
            robot.read_axis_servos()
        self.assertEqual(set(robot.axis_servos.values()), {None})

    def test_the_sign_bit(self):
        from roz.robot import signed_ax
        self.assertEqual([signed_ax(r) for r in (0, 4, 1023, 1024, 1028, 2047)], [0, 4, 1023, 0, -4, -1023])

    def test_the_scan_reports_how_far_the_head_got(self):
        robot = corridor_robot(300, 600, 90)
        scanner = Scanner(robot)
        while not scanner.update():
            robot.update()
            robot.read_axis_servos()
        self.assertRegex(scanner.summary(), r'head yaw servo reached \d+\.\.\d+ for goals 358\.\.664')


class ScanHeadSignTests(unittest.TestCase):
    """The IMU is in the head: the scan's angles come from it, so a wrong YAW_SIGN doesn't fool it."""

    def test_reversed_head_still_scans_right(self):
        real = WorldSimInterface.head_yaw
        with mock.patch.object(WorldSimInterface, 'head_yaw', lambda self: -real(self)):
            robot = corridor_robot(300, 600, 90)    # facing a wall; open to the left (yaw 0)
            scanner = Scanner(robot)
            while not scanner.update():
                robot.update()
        angle, why = scanner.choose()
        self.assertLess(angle, -45, why)                 # left, still
        self.assertIn('YAW_SIGN looks reversed', scanner.summary())

    def test_right_head_sign_says_nothing(self):
        robot = corridor_robot(300, 600, 90)
        scanner = Scanner(robot)
        while not scanner.update():
            robot.update()
        self.assertNotIn('reversed', scanner.summary())
        commanded, measured = scanner.head_sign_check()
        self.assertAlmostEqual(measured, commanded, delta=3)


class StuckUSB2AXTests(unittest.TestCase):
    """2026-12-22: the USB2AX stopped taking data and the first write blocked forever, so Roz hung
    at a mission start while the URC showed the mission running. Writes now time out."""

    def stuck_bus(self):
        import serial
        bus = fake_bus(b'')
        bus.stuck = False

        def refuse(data):
            raise serial.SerialTimeoutException('Write timeout')
        bus.port.write = refuse
        return bus

    def test_a_write_that_times_out_is_a_bus_error_and_marks_it_stuck(self):
        bus = self.stuck_bus()
        with mock.patch('roz.log.log') as logged:
            for call in (lambda: bus.ping(1), lambda: bus.read_u16(1, 36), lambda: bus.torque_off_all()):
                with self.assertRaises(BusError) as raised:
                    call()
                self.assertEqual(raised.exception.code, BusError.STUCK)
        self.assertTrue(bus.stuck)
        self.assertEqual(logged.call_count, 1)   # said once, not on every write
        robot = make_robot()
        for servo in robot.servos:
            servo.desired_position = 511
        with self.assertRaises(BusError):
            bus.sync_write_positions(robot.servos)

    def test_the_real_port_has_a_write_timeout(self):
        from roz.interface import BioloidInterface
        with mock.patch('serial.Serial') as port:
            bus = BioloidInterface('/dev/null')
        self.assertEqual(port.call_args.kwargs['write_timeout'], BioloidInterface.WRITE_TIMEOUT_S)
        self.assertFalse(bus.stuck)

    def test_a_stuck_bus_mission_does_no_bus_work_and_says_so(self):
        robot = make_robot()
        robot.CYCLE_TIME_MS = 5
        robot.TELEMETRY_INTERVAL_MS = 0
        robot.interface.stuck = True
        sent = []
        robot.urc_interface = mock.Mock(send_packet=sent.append)
        robot.mission_seconds = 0.1
        writes = robot.interface.sync_write_count
        with mock.patch.object(robot.interface, 'read_data', side_effect=AssertionError('read the bus')), \
                mock.patch.object(robot, 'lie_down', side_effect=AssertionError('lay down')):
            started = time.monotonic()
            robot.run_with(StraightNavigator(robot))
        self.assertLess(time.monotonic() - started, 1.0)
        self.assertEqual(robot.interface.sync_write_count, writes)
        self.assertTrue(sent)
        self.assertTrue(all(p['nav'] == 'USB2AX stuck' for p in sent))

    def test_reading_positions_gives_up_at_once_when_stuck(self):
        robot = make_robot()
        robot.interface.stuck = True
        with mock.patch.object(robot.interface, 'sync_read', side_effect=BusError(BusError.STUCK, 'stuck')), \
                mock.patch.object(robot.interface, 'read_u16', side_effect=AssertionError('one at a time')):
            for servo in robot.servos:
                servo.position = None
            with self.assertRaises(BusError):
                robot.update_servo_positions()


class JointLimitsTests(unittest.TestCase):
    """Measured joint limits (roz/limits.py, tools/calibrate_limits.py)."""

    DATA = {'margin': 10,
            'joints': {'LF Coxa': {'stops': [450, 790]}, 'Head Yaw': {'stops': [200, 820]},
                       'Tail End': {'stops': [500, 510]}},   # too narrow to use: ignored
            'interference': [{'joint': 'Head Yaw', 'blockers': ['LF Coxa'],
                              'points': [{'at': {'LF Coxa': 500}, 'stops': [200, 820]},
                                         {'at': {'LF Coxa': 700}, 'stops': [200, 620]}]}]}

    def test_interpolate_one_blocker(self):
        from roz.limits import interpolate
        points = {(700,): (200, 620), (500,): (200, 820)}
        self.assertEqual(interpolate(points, (600,)), (200, 720))
        self.assertEqual(interpolate(points, (400,)), (200, 820))   # flat past the ends
        self.assertEqual(interpolate(points, (900,)), (200, 620))

    def test_interpolate_a_grid_of_two_blockers(self):
        """Head yaw's stop against head pitch and a front coxa (Jon: it depends on both)."""
        from roz.limits import interpolate
        points = {(400, 500): (200, 800), (400, 700): (200, 600),
                  (600, 500): (200, 900), (600, 700): (200, 700)}
        self.assertEqual(interpolate(points, (500, 600)), (200, 750))   # the middle of four
        self.assertEqual(interpolate(points, (400, 600)), (200, 700))   # along an edge
        self.assertEqual(interpolate(points, (300, 800)), (200, 600))   # past a corner: flat
        del points[(600, 700)]
        self.assertEqual(interpolate(points, (590, 690)), (200, 600))   # a hole: the nearest point

    def test_measured_stops_replace_the_estimates_with_a_margin(self):
        path = os.path.join(temp_dir(self, 'limits'), 'joint_limits.json')
        with open(path, 'w') as f:
            json.dump(self.DATA, f)
        with mock.patch.object(Roz, 'JOINT_LIMITS_FILE', path):
            robot = make_robot()
        joints = robot.joints
        self.assertEqual((joints['LF Coxa'].min, joints['LF Coxa'].max), (460, 780))
        self.assertEqual((joints['Head Yaw'].min, joints['Head Yaw'].max), (210, 810))
        self.assertEqual((joints['Tail End'].min, joints['Tail End'].max), (0, 1023))   # unchanged
        self.assertEqual((joints['RF Coxa'].min, joints['RF Coxa'].max), (215, 611))   # not measured
        robot.head.yaw_position = 900
        robot.head.do_ik()
        self.assertEqual(joints['Head Yaw'].servo.desired_position, 810)   # the head clamps too

    def test_collisions_follow_the_blocker(self):
        from roz.limits import JointLimits
        limits = JointLimits(self.DATA)
        self.assertEqual(limits.collisions({'Head Yaw': 700, 'LF Coxa': 500}), [])
        self.assertEqual(limits.collisions({'Head Yaw': 700, 'LF Coxa': 700}),
                         [('Head Yaw', 'LF Coxa', 700, (210, 610))])
        two = JointLimits({'interference': [{'joint': 'Head Yaw', 'blockers': ['Head Pitch', 'LF Coxa'], 'points': [
            {'at': {'Head Pitch': p, 'LF Coxa': c}, 'stops': [200, top]}
            for p, c, top in ((400, 500, 800), (400, 700, 600), (600, 500, 900), (600, 700, 700))]}]})
        self.assertEqual(two.collisions({'Head Yaw': 735, 'Head Pitch': 500, 'LF Coxa': 600}), [])   # 750 less the margin
        self.assertEqual(two.collisions({'Head Yaw': 735, 'Head Pitch': 400, 'LF Coxa': 600}),
                         [('Head Yaw', 'Head Pitch+LF Coxa', 735, (210, 690))])
        self.assertEqual(limits.collisions({'Head Yaw': 700}), [])   # blocker unknown: no call

    def test_no_file_means_the_estimates(self):
        from roz.limits import JointLimits
        self.assertIsNone(JointLimits.load(None))
        self.assertIsNone(JointLimits.load('/nonexistent/joint_limits.json'))
        self.assertIsNone(make_robot().joint_limits)


class MeasuredLimitsTests(unittest.TestCase):
    """Against the measured limits in roz/joint_limits.json (tools/calibrate_limits.py), when there
    is one: standing, the walking motions and the IK tests stay inside every joint's measured stops
    (less the margin) and clear of every interference table. A pose or speed change that would
    press a joint against a stop, or one limb into another, fails here.

    Interference is checked against contact itself, not the margin: at full speed and the hardest
    steer (0.75) the gait brings a front coxa and the rear one on its side to within a couple of
    units of touching (the measured tables, 2026-12-22), and the gait is the Smalltalk's."""

    CONTACT_TOLERANCE = 5   # servo units past the interpolated contact point: within the grid's accuracy

    MOTIONS = [(0, 0, 0), (120, 0, 0), (24, 0, 0), (120, 0, 0.75), (120, 0, -0.75), (0, 0, 0.75),
               (0, 0, -0.75), (0, 60, 0), (0, -60, 0), (-60, 0, 0), (45, 45, 0), (-45, -45, 0)]

    def setUp(self):
        from roz.limits import LIMITS_FILE, JointLimits
        self.limits = JointLimits.load(LIMITS_FILE)
        if self.limits is None:
            self.skipTest('no measured joint limits yet')
        self.contact = JointLimits(dict(self.limits.data, margin=-self.CONTACT_TOLERANCE))

    def raw_robot(self):
        robot = make_robot()   # the estimates (Roz.JOINT_LIMITS_FILE is None in the tests), opened wide:
        for joint in robot.joints.values():   # where the IK wants each joint, unclamped
            joint.min, joint.max = 0, 1023
        return robot

    def problems(self, robot):
        frame = {name: j.servo.desired_position for name, j in robot.joints.items()}
        found = set()
        for name, (lo, hi) in self.limits.stops.items():
            if not lo + self.limits.margin <= frame[name] <= hi - self.limits.margin:
                found.add('{} at {} (stops {}-{})'.format(name, frame[name], lo, hi))
        found.update('{} at {} hits {}'.format(j, p, b) for j, b, p, _ in self.contact.collisions(frame))
        return found

    def test_walking_motions(self):
        for fwd, side, rot in self.MOTIONS:
            robot = self.raw_robot()
            robot.forward_speed, robot.motion.side_speed, robot.rotation_speed = fwd, side, rot
            found = set()
            for _ in range(robot.gait.step_count * 2):
                robot.update()
                found |= self.problems(robot)
            with self.subTest(fwd=fwd, side=side, rot=rot):
                self.assertEqual(found, set())

    def test_ik_tests(self):
        from roz.navigators import (DancingNavigator, LimitSweepNavigator, LookLimitsNavigator, RangeSweepNavigator,
                                    StretchingNavigator)
        for cls in (StretchingNavigator, RangeSweepNavigator, LimitSweepNavigator, LookLimitsNavigator, DancingNavigator):
            robot = self.raw_robot()
            robot.joint_limits = self.limits   # so the Limit Sweep goes to the measured limits
            navigator = cls(robot)
            found = set()
            with mock.patch('roz.navigators.log'):
                while not navigator.finished:
                    robot.update()
                    found |= {'{}: {}'.format(navigator.label, p) for p in self.problems(robot)}
                    navigator.update()
            with self.subTest(cls.__name__):
                self.assertEqual(found, set())


class BodyLimitsTests(unittest.TestCase):
    """roz/bodylimits.py: each body axis swept to the first joint stop, collision, reach or floor."""

    def setUp(self):
        from roz.limits import LIMITS_FILE, JointLimits
        self.limits = JointLimits.load(LIMITS_FILE)
        if self.limits is None:
            self.skipTest('no measured joint limits yet')
        self.robot = make_robot()

    def test_each_limit_is_clear_and_the_next_step_is_not(self):
        from roz import bodylimits
        from roz.navigators import BodyPose
        singles = bodylimits.single_limits(self.robot, self.limits)
        with bodylimits.opened(self.robot):
            for field, (low, high, low_reasons, high_reasons) in singles.items():
                step = bodylimits.AXES[field][0]
                with self.subTest(field):
                    self.assertLess(low, 0)
                    self.assertGreater(high, 0)
                    for value, reasons, sign in ((low, low_reasons, -1), (high, high_reasons, 1)):
                        self.assertEqual(bodylimits.problems(self.robot, self.limits, BodyPose(**{field: value})), [])
                        self.assertTrue(reasons)
                        self.assertEqual(bodylimits.problems(self.robot, self.limits,
                                                             BodyPose(**{field: value + sign * step})), reasons)

    def test_each_look_is_clear_and_the_head_can_go_no_further(self):
        """The Look Limits' looks: the head alone, twisted, and shifted and twisted, each clear with the
        next head step not, each looking further than the one before (the shift helps most)."""
        from roz import bodylimits
        from roz.navigators import BodyPose
        with bodylimits.opened(self.robot):
            for sign in (1, -1):
                head, head_reasons = bodylimits.head_turn_limit(self.robot, self.limits, BodyPose(), sign)
                twisted, twisted_reasons = bodylimits.look_limit(self.robot, self.limits, sign)
                shifted, shifted_reasons = bodylimits.best_look(self.robot, self.limits, sign)
                looks = [(BodyPose(head_yaw=sign * head), head_reasons), (twisted, twisted_reasons),
                         (shifted, shifted_reasons)]
                with self.subTest(sign=sign):
                    for pose, reasons in looks:
                        self.assertEqual(bodylimits.problems(self.robot, self.limits, pose), [])
                        self.assertTrue(reasons)
                        further = pose + BodyPose(head_yaw=sign * bodylimits.LOOK_HEAD_STEP)
                        self.assertEqual(bodylimits.problems(self.robot, self.limits, further), reasons)
                        self.assertGreater(sign * (pose.yaw + pose.head_yaw), 0)
                    degrees = [bodylimits.look_degrees(pose) for pose, _ in looks]
                    self.assertLessEqual(degrees[0], degrees[1])
                    self.assertLess(degrees[1], degrees[2])
                    self.assertGreater(shifted.forward, 0)

    def test_stepping_the_front_foot_back_lets_roz_look_further(self):
        """foot_look: that side's front foot planted back, the look clear with the next head step not,
        further than any look with the feet where they stand; every pose of the step (and halfway
        between them) clear, the lifted foot's balance checked."""
        from roz import bodylimits
        from roz.navigators import BodyPose
        with bodylimits.opened(self.robot):
            for sign in (1, -1):
                with self.subTest(sign=sign):
                    pose, reasons, shift = bodylimits.foot_look(self.robot, self.limits, sign)
                    self.assertEqual(pose.foot_leg, bodylimits.LOOK_LEGS[sign])
                    self.assertLess(pose.foot_forward, 0)
                    self.assertEqual(bodylimits.problems(self.robot, self.limits, pose), [])
                    further = pose + BodyPose(head_yaw=sign * bodylimits.LOOK_HEAD_STEP)
                    self.assertEqual(bodylimits.problems(self.robot, self.limits, further), reasons)
                    planted, _ = bodylimits.best_look(self.robot, self.limits, sign)
                    self.assertGreater(bodylimits.look_degrees(pose), bodylimits.look_degrees(planted))
                    steps = [BodyPose()] + [p for _, p in bodylimits.step_poses(pose.foot_leg, -pose.foot_forward, shift)]
                    for a, b in zip(steps, steps[1:]):
                        for p in (b, a.blend(b, 0.5)):
                            self.assertEqual(bodylimits.problems(self.robot, self.limits, p), [])
                    lifted = steps[2]
                    self.assertGreaterEqual(bodylimits.balance_margin(self.robot, lifted), bodylimits.BALANCE_MARGIN_MM)
                    unshifted = lifted + BodyPose(forward=-shift.forward, right=-shift.right, up=-shift.up)
                    self.assertLess(bodylimits.balance_margin(self.robot, unshifted), bodylimits.BALANCE_MARGIN_MM)

    def test_a_head_turned_toward_a_raised_femur_is_outside_the_tables(self):
        """The Head Yaw tables were measured with the front femurs held at standing: a body pitched
        nose down raises them into the turned head's path (I'm Roz's "Look around", 2026-12-26).
        Leaning forward without the pitch doesn't, nor does a femur lowered, nor a head turned away."""
        from roz import bodylimits
        from roz.navigators import BodyPose

        def held(**values):
            with bodylimits.opened(self.robot):
                return [p for p in bodylimits.problems(self.robot, self.limits, BodyPose(**values))
                        if 'raised' in p]
        self.assertEqual(held(head_yaw=-60, head_pitch=15), [])
        found = held(pitch=-10, up=-5, head_yaw=-60, head_pitch=15)
        self.assertEqual(len(found), 1)
        self.assertIn('LF Femur raised', found[0])
        self.assertIn('RF Femur raised', held(pitch=-10, up=-5, head_yaw=60, head_pitch=15)[0])
        self.assertEqual(held(pitch=-10, up=-5, head_yaw=-15, head_pitch=15), [])   # not toward it enough
        self.assertEqual(held(forward=70, up=-5, head_yaw=-60, head_pitch=15), [])
        self.assertEqual(held(up=20, head_yaw=-60, head_pitch=15), [])              # the femurs lowered

    def test_a_look_lifts_the_head_when_the_tables_say_it_clears_the_coxa(self):
        """With the head allowed more yaw lifted a little (made-up Head Pitch 511 and 545 rows), the looks lift
        it, and the mission lifts it before it turns and lowers it after it turns back."""
        import copy
        from roz import bodylimits
        from roz.limits import JointLimits
        from roz.navigators import BodyPose, LookLimitsNavigator
        data = copy.deepcopy(self.limits.data)
        for table in data['interference']:
            if table['joint'] == 'Head Yaw':
                # the rows from before the head was measured near level, then the made-up ones
                table['points'] = [p for p in table['points'] if p['at']['Head Pitch'] in (445, 702, 958)]
                for point in [p for p in table['points'] if p['at']['Head Pitch'] == 445]:
                    for pitch, more in ((511, 0), (545, 40)):   # level as at 445; 10 up, 40 units more
                        row = copy.deepcopy(point)
                        row['at']['Head Pitch'], row['stops'] = pitch, [point['stops'][0] - more, point['stops'][1] + more]
                        table['points'].append(row)
        limits = JointLimits(data)
        with bodylimits.opened(self.robot):
            old = copy.deepcopy(data)
            for table in old['interference']:
                if table['joint'] == 'Head Yaw':
                    table['points'] = [p for p in table['points'] if p['at']['Head Pitch'] in (445, 702, 958)]
            level = bodylimits.head_look(self.robot, JointLimits(old), 1)[0]
            lifted = bodylimits.head_look(self.robot, limits, 1)[0]
            self.assertEqual(level.head_pitch, 0)
            self.assertGreater(lifted.head_pitch, 0)
            self.assertGreater(lifted.head_yaw, level.head_yaw)
        frames = LookLimitsNavigator.look_frames('Head right', lifted, ['x'], 1)
        self.assertEqual([f[1] for f in frames], ['Lift', 'look +{:g}'.format(lifted.head_yaw), 'Back', 'Lower'])
        self.assertEqual((frames[0][2].head_pitch, frames[0][2].head_yaw), (lifted.head_pitch, 0))
        self.assertEqual((frames[2][2].head_pitch, frames[2][2].head_yaw), (lifted.head_pitch, 0))
        self.assertEqual(frames[3][2].describe(), 'standing')

    def test_the_look_plan_kept_on_disk_comes_back_the_same(self):
        from roz.navigators import LookLimitsNavigator
        robot = self.robot
        robot.joint_limits = self.limits
        describe = lambda frames: [(f[0], f[1], f[2].foot_leg, f[2].describe(), f[3], f[4]) for f in frames]
        with mock.patch.object(LookLimitsNavigator, 'PLAN_CACHE', temp_dir(self, 'plan') + '/plan.json'), \
                mock.patch.object(LookLimitsNavigator, '_plans', {}):
            made = LookLimitsNavigator.plan(robot)
            LookLimitsNavigator._plans.clear()
            with mock.patch.object(LookLimitsNavigator, 'make_plan', side_effect=AssertionError('not from disk')):
                loaded = LookLimitsNavigator.plan(robot)
        self.assertEqual(describe(loaded), describe(made))

    def test_a_pose_keeps_the_leg_of_the_foot_it_moves(self):
        from roz.navigators import BodyPose
        rf = BodyPose(foot_leg='RF', foot_forward=-50)
        self.assertEqual(BodyPose().foot_leg, 'LF')
        self.assertEqual((rf + BodyPose(yaw=10)).foot_leg, 'RF')
        self.assertEqual((BodyPose(yaw=10) + rf).foot_leg, 'RF')
        self.assertEqual(rf.blend(BodyPose(), 0.5).foot_leg, 'RF')
        self.assertEqual(BodyPose().blend(rf, 0.5).foot_leg, 'RF')
        self.assertEqual(rf.scaled(2).foot_leg, 'RF')
        with self.assertRaises(ValueError):
            rf + BodyPose(foot_up=10)
        robot = self.robot
        rf.apply(robot)
        feet = {leg.name: leg.foot_offset.x for leg in robot.legs}
        self.assertEqual(feet, {'LF': 0, 'RF': -50, 'LR': 0, 'RR': 0})
        BodyPose().apply(robot)

    def test_the_sweep_leaves_the_robot_as_it_was(self):
        from roz import bodylimits
        robot = self.robot
        robot.orientation.roll, robot.head.yaw_position, robot.forward_speed = 0.1, 600, 50
        before = ([s.desired_position for s in robot.servos], [(j.min, j.max) for j in robot.joints.values()])
        bodylimits.single_limits(robot, self.limits)
        with bodylimits.opened(robot):
            bodylimits.foot_look(robot, self.limits, 1)
        self.assertEqual([(leg.foot_offset.x, leg.foot_offset.y, leg.foot_offset.z, leg.raise_amount)
                          for leg in robot.legs], [(0, 0, 0, 0)] * 4)
        self.assertEqual(before, ([s.desired_position for s in robot.servos],
                                  [(j.min, j.max) for j in robot.joints.values()]))
        self.assertEqual((robot.orientation.roll, robot.head.yaw_position, robot.forward_speed), (0.1, 600, 50))

    def test_pitching_the_nose_up_drops_the_tail_and_curling_it_helps(self):
        from roz import bodylimits
        from roz.navigators import BodyPose
        nose_up = BodyPose(pitch=20)
        heights = [bodylimits.height_at(nose_up, *p) for p in bodylimits.tail_points(nose_up)]
        self.assertLess(heights[1], heights[0])
        self.assertLess(heights[1], bodylimits.hip_heights(self.robot, nose_up)['LR'])
        curl = bodylimits.curled_tail()
        with bodylimits.opened(self.robot):
            straight, straight_reasons = bodylimits.axis_limit(self.robot, self.limits, 'pitch', 1)
            curled_limit, _ = bodylimits.axis_limit(self.robot, self.limits, 'pitch', 1, curl)
            for db in (-20, 0, 20):   # the curl, with room to spare either way
                for de in (-30, 0, 30):
                    b, e = bodylimits.CURLED_TAIL_UNITS
                    pose = BodyPose(tail_base=(b + db) * BodyPose.DEGREES_PER_UNIT,
                                    tail_end=(e + de) * BodyPose.DEGREES_PER_UNIT)
                    near, reasons = bodylimits.axis_limit(self.robot, self.limits, 'pitch', 1, pose)
                    self.assertGreater(near, straight + 2, (db, de, reasons))
        self.assertGreater(curled_limit, straight + 3)
        self.assertIn('tail tip', ' '.join(straight_reasons))
        curled = nose_up + curl
        self.assertGreater(bodylimits.height_at(curled, *bodylimits.tail_points(curled)[1]), heights[1])

    def test_nose_down_the_head_comes_up_to_keep_the_nose_off_the_floor(self):
        from roz import bodylimits
        from roz.navigators import BodyPose
        self.assertEqual(bodylimits.nose_height(BodyPose()), bodylimits.NOSE_STANDING_MM)
        bow = BodyPose(pitch=-19.5)
        self.assertLess(bodylimits.nose_height(bow), bodylimits.NOSE_CLEARANCE_MM)
        lifted = bodylimits.lift_head(bow)
        self.assertGreater(lifted.head_pitch, 0)
        self.assertGreaterEqual(bodylimits.nose_height(lifted), bodylimits.NOSE_LIFT_MM)
        self.assertGreater(bodylimits.nose_height(BodyPose(head_pitch=-1)), bodylimits.NOSE_LIFT_MM)
        self.assertEqual(bodylimits.lift_head(BodyPose(head_pitch=-5)).head_pitch, -5)   # never lowered
        with bodylimits.opened(self.robot):   # the head's lift is inside its stops and the tables
            self.assertEqual(bodylimits.problems(self.robot, self.limits, lifted), [])

    def test_the_tool_prints_every_axis_and_pair(self):
        from roz import bodylimits
        text = bodylimits.report(self.robot, self.limits)
        for field in bodylimits.AXES:
            self.assertIn(field, text)
        for field, other in bodylimits.PAIRS:
            self.assertIn('{} range at each {}'.format(field, other), text)


class DanceTests(unittest.TestCase):
    """roz/dances.py: "I'm Roz", timed by the clock from the tap that starts the song. Run on the
    measured limits, as on the robot: the dance fits its moves to the robot's limits."""

    @classmethod
    def setUpClass(cls):
        from roz.limits import LIMITS_FILE, JointLimits
        cls.limits = JointLimits.load(LIMITS_FILE)
        cls.frames = cls.robot = cls.navigator = None

    def measured_robot(self):
        if self.limits is None:
            self.skipTest('no measured joint limits yet')
        robot = make_robot()
        robot.joint_limits = self.limits
        self.limits.apply(robot.joints)
        return robot

    def run_dance(self):
        """The dance run once (shared by the tests): [(label, song s, servo goals, pose applied)]."""
        if DanceTests.frames is None:
            import itertools
            from roz.dances import ImRozNavigator
            robot = self.measured_robot()
            ticks = itertools.count()
            navigator = ImRozNavigator(robot, clock=lambda: next(ticks) * robot.CYCLE_TIME_MS / 1000)
            frames = []
            with mock.patch('roz.navigators.log'):
                while not navigator.finished:
                    robot.update()
                    frames.append((navigator.label, navigator.song_s, [s.desired_position for s in robot.servos],
                                   getattr(navigator, 'applied', None)))
                    navigator.update()
            DanceTests.frames, DanceTests.robot, DanceTests.navigator = frames, robot, navigator
        return DanceTests.navigator, DanceTests.frames

    def test_the_beat(self):
        from roz.dances import Timeline
        tl = Timeline(110, 0.213)
        self.assertAlmostEqual(tl.at(0), 0.213)
        self.assertAlmostEqual(tl.at(12, 3), 27.49, places=2)   # "I'm ROZ!" after the silence

    def test_it_runs_the_song_and_ends_standing(self):
        navigator, frames = self.run_dance()
        robot = DanceTests.robot
        self.assertGreater(navigator.song_s, 55)
        self.assertLess(navigator.song_s, 59.6)    # the song is 59.5 s
        labels = {label for label, _, _, _ in frames}
        for label in ('Head bob', 'Tail wag', 'FREEZE', 'Lizard push-ups', 'Lift one leg', 'Wave it high', 'TALL'):
            self.assertIn(label, labels)
        robot.update()
        self.assertEqual([s.desired_position for s in robot.servos], robot.standing_pose())
        self.assertTrue(all(not (leg.foot_offset.x or leg.foot_offset.y or leg.foot_offset.z or leg.raise_amount)
                            for leg in robot.legs))

    def test_the_servos_can_keep_up(self):
        """The governor: no leg servo told to move more than 35 units in a cycle, head and tail 45
        (an AX-12 runs at most about 47 unloaded)."""
        _, frames = self.run_dance()
        last, legs, others = DanceTests.robot.standing_pose(), 0, 0
        for _, _, now, _ in frames:
            moves = [abs(a - b) for a, b in zip(now, last)]
            legs, others, last = max(legs, *moves[:12]), max(others, *moves[12:]), now
        self.assertLessEqual(legs, 35)
        self.assertLessEqual(others, 45)

    def test_within_the_measured_limits_balanced_and_off_the_floor(self):
        """Every pose Roz was given clear of the measured stops and tables, the legs' reach, the
        floor (hips, tail, nose) and, with the foot up, balanced over the other three."""
        from roz import bodylimits
        _, frames = self.run_dance()
        robot = self.measured_robot()
        found, lifted, raised = set(), 0, 0
        with bodylimits.opened(robot):
            for label, t, _, pose in frames:
                if pose is None:
                    continue
                found.update('{}: {}'.format(label, p.split(' (')[0]) for p in bodylimits.problems(robot, self.limits, pose))
                lifted += pose.foot_up > 0
                raised += pose.leg_raise > 0.9
        self.assertEqual(found, set())
        self.assertGreater(lifted, 100)   # the leg up for two seconds and more
        self.assertGreater(raised, 50)    # pointing up for a second and more

    def test_the_leg_raised_points_up(self):
        robot = self.measured_robot()
        from roz.navigators import BodyPose
        from roz.dances import ImRozNavigator
        (ImRozNavigator.SHIFTED + BodyPose(foot_up=60, leg_raise=1)).apply(robot)
        leg = robot.leg_named('LF')
        leg.do_ik()
        femur = leg.femur_joint.position_to_angle(leg.femur_joint.servo.desired_position)
        tibia = leg.tibia_joint.position_to_angle(leg.tibia_joint.servo.desired_position)
        self.assertGreater(math.degrees(femur), 60)                      # well above level
        self.assertGreater(math.degrees(tibia) + 90, 180)                # the knee open past straight

    def test_a_pause_counts_as_one_cycle(self):
        from roz.dances import ImRozNavigator
        times = iter([0.0, 0.02, 0.04, 30.0, 30.02])   # paused 30 s after the third update
        navigator = ImRozNavigator(make_robot(), clock=lambda: next(times))
        song = [navigator.song_time() for _ in range(5)]
        self.assertEqual([round(s, 2) for s in song], [0.0, 0.02, 0.04, 0.06, 0.08])

    def test_its_category(self):
        from roz.navigators import missions_packet
        self.assertEqual([m['name'] for m in missions_packet('Dances')['list']], ["I'm Roz"])

    def test_the_run_clock_counts_from_the_tap_less_pauses(self):
        robot = make_robot()
        now = [100.0]
        with mock.patch('roz.robot.time.monotonic', lambda: now[0]), mock.patch('roz.robot.log'):
            robot.process_urc_packet({'type': 'MISSION-STARTED', 'mission_name': "I'm Roz"})
            self.assertIsNone(robot.run_seconds())
            robot.set_mission_status(False)     # the tap: the song starts
            now[0] = 103.0
            self.assertAlmostEqual(robot.run_seconds(), 3.0)
            robot.set_mission_status(True)      # paused 10 s
            now[0] = 113.0
            self.assertAlmostEqual(robot.run_seconds(), 3.0)
            robot.set_mission_status(False)
            now[0] = 114.5
            self.assertAlmostEqual(robot.run_seconds(), 4.5)

    def test_a_tap_before_roz_is_ready_joins_the_song_where_it_is(self):
        """The song started 2 s before Roz's first cycle (still standing up): the dance starts 2 s
        in, on the song's time, getting there no faster than the governor allows."""
        from roz.dances import ImRozNavigator
        robot = self.measured_robot()
        now = [50.0]
        with mock.patch('roz.robot.time.monotonic', lambda: now[0]), mock.patch('roz.robot.log'), \
                mock.patch('roz.navigators.log'):
            robot.process_urc_packet({'type': 'MISSION-STARTED', 'mission_name': "I'm Roz"})
            robot.set_mission_status(False)
            now[0] = 52.0
            navigator = ImRozNavigator(robot)
            last, legs = robot.standing_pose(), 0
            for _ in range(50):
                robot.update()
                current = [s.desired_position for s in robot.servos]
                legs = max(legs, *[abs(a - b) for a, b in zip(current[:12], last[:12])])
                last = current
                navigator.update()
                now[0] += 0.02
            self.assertAlmostEqual(navigator.song_s, 52.98 - 50.0, places=2)
        self.assertLessEqual(legs, 35)


class MissionEndTests(unittest.TestCase):

    def test_lying_pose_within_joint_limits(self):
        robot = make_robot()
        for joint in robot.joints.values():
            position = robot.LYING_POSE[joint.servo.id - 1]
            self.assertTrue(joint.min <= position <= joint.max, (joint.name, position))

    def test_end_mission_lies_down_and_turns_torque_off(self):
        robot = make_robot()
        robot.CYCLE_TIME_MS = 0
        robot.BASIC_TRANSITION_MS = robot.LIE_DOWN_FOLD_MS = robot.LIE_DOWN_TUCK_MS = 0
        robot.forward_speed = 120
        for _ in range(11):
            robot.update()
        robot.end_mission()
        self.assertEqual([robot.interface.positions[i] for i in range(1, 17)], list(robot.LYING_POSE))
        self.assertFalse(robot.interface.torque_on)
        robot.stand_up()
        self.assertEqual([robot.interface.positions[i] for i in range(1, 17)], robot.standing_pose())

    def test_finish_step_ends_feet_down_in_standing_pose(self):
        for start_cycles in (0, 7, 19, 23, 38):
            robot = make_robot()
            robot.CYCLE_TIME_MS = 0  # no sleeping in tests
            robot.forward_speed, robot.rotation_speed = 120, 0.3
            frames = []
            sync = robot.interface.sync_write_positions
            robot.interface.sync_write_positions = lambda servos: (
                frames.append(([s.desired_position for s in servos],
                               [g.end_position.z for g in robot.gait.generators.values()])), sync(servos))
            for _ in range(start_cycles):
                robot.update()
            frames.clear()
            robot.finish_step()
            self.assertEqual(robot.gait.step % (robot.gait.step_count // 2), 1, start_cycles)
            self.assertTrue(all(z == 0 for z in frames[-2][1]), (start_cycles, frames[-2][1]))  # last ramp frame
            self.assertEqual(frames[-1][0], robot.standing_pose(), start_cycles)
            # No servo jumps more than a few units between frames at the end of the ramp.
            jump = max(abs(a - b) for a, b in zip(frames[-1][0], frames[-2][0]))
            self.assertLessEqual(jump, 6, start_cycles)


if __name__ == '__main__':
    unittest.main()


class LowVoltageWatchdogTests(unittest.TestCase):
    """Low voltage ends a run after LOW_VOLTAGE_READINGS low readings in a row, not on one (2026-12-15:
    a single 9.4 V reading on wall power ended two runs). Not in the Smalltalk."""

    def check(self, volts):
        """Feed readings (volts, or None for a failed read) through check_voltage_and_temperature."""
        from roz.interface import BusError
        robot = Roz(urc_port_name=None)
        readings = iter(volts)

        def read_data(servo_id, address, length):
            v = next(readings)
            if v is None:
                raise BusError(BusError.TIMEOUT, 'no reply')
            return bytes([round(v * 10), 40])

        robot.interface = mock.Mock(read_data=read_data)
        return [robot.check_voltage_and_temperature(i % 12 + 1) for i in range(len(volts))]

    def test_one_low_reading_doesnt_end_the_run(self):
        self.assertEqual(self.check([12.1, 9.4, 12.0, 11.9]), [None] * 4)

    def test_three_in_a_row_do(self):
        self.assertEqual(self.check([12.1, 9.5, 9.4, 9.3]), [None, None, None, 'lowVoltage'])

    def test_a_good_reading_starts_the_count_again(self):
        self.assertEqual(self.check([9.5, 9.4, 11.8, 9.5, 9.4]), [None] * 5)

    def test_a_failed_read_changes_nothing(self):
        self.assertEqual(self.check([9.5, None, 9.4, 9.3]), [None, None, None, 'lowVoltage'])

    def test_high_temperature_still_ends_it_at_once(self):
        robot = Roz(urc_port_name=None)
        robot.interface = mock.Mock(read_data=lambda *a: bytes([120, 90]))
        self.assertEqual(robot.check_voltage_and_temperature(1), 'highTemperature')


class IKTestMissionTests(unittest.TestCase):
    """The IK Tests category: standing poses with the feet planted (not in the Smalltalk)."""

    def run_mission(self, navigator_class):
        """Every cycle of the mission through the IK, without the 20 ms grid: what went wrong, the
        labels in order, and the cycle count."""
        robot = make_robot()
        navigator = navigator_class(robot)
        problems, labels, cycles = set(), [], 0
        with mock.patch('roz.navigators.log'):
            while not navigator.finished and cycles < 20000:
                robot.update()
                for leg in robot.legs:
                    if leg.out_of_reach:
                        problems.add((navigator.label, leg.name + ' out of reach'))
                    problems.update((navigator.label, j.name) for j in leg.joints if j.clamped)
                navigator.update()
                if not labels or labels[-1] != navigator.label:
                    labels.append(navigator.label)
                cycles += 1
        self.assertTrue(navigator.finished)
        return robot, problems, labels, cycles

    def assert_ends_standing(self, robot):
        robot.update()
        self.assertEqual([s.desired_position for s in robot.servos], robot.standing_pose())

    def test_each_runs_within_the_joint_limits_and_ends_standing(self):
        from roz.navigators import (DancingNavigator, LimitSweepNavigator, LookLimitsNavigator, RangeSweepNavigator,
                                    StretchingNavigator)
        for navigator_class in (StretchingNavigator, RangeSweepNavigator, LimitSweepNavigator, LookLimitsNavigator,
                                DancingNavigator):
            with self.subTest(navigator_class.__name__):
                robot, problems, labels, cycles = self.run_mission(navigator_class)
                self.assertEqual(problems, set())
                self.assertEqual(labels[-1], 'Back to standing' if navigator_class is not DancingNavigator else 'Big finish')
                self.assert_ends_standing(robot)

    def test_poses_never_jump(self):
        """In one 20 ms cycle no leg servo moves more than 12 units (3.5 degrees), and the head and
        tail no more than 25 (the tail wag at 100 beats a minute reaches 22)."""
        from roz.navigators import (DancingNavigator, LimitSweepNavigator, LookLimitsNavigator, RangeSweepNavigator,
                                    StretchingNavigator)
        for navigator_class in (StretchingNavigator, RangeSweepNavigator, LimitSweepNavigator, LookLimitsNavigator,
                                DancingNavigator):
            robot = make_robot()
            navigator = navigator_class(robot)
            last, legs, others = robot.standing_pose(), 0, 0
            with mock.patch('roz.navigators.log'):
                while not navigator.finished:
                    robot.update()
                    now = [s.desired_position for s in robot.servos]
                    moves = [abs(a - b) for a, b in zip(now, last)]
                    legs, others = max(legs, *moves[:12]), max(others, *moves[12:])
                    last = now
                    navigator.update()
            with self.subTest(navigator_class.__name__):
                self.assertLessEqual(legs, 12)
                self.assertLessEqual(others, 25)

    def test_the_signs_the_poses_are_written_in(self):
        """Roll + lowers the right side, pitch + raises the nose, yaw + twists right, forward + moves
        the body forward (the feet back), up + raises the body (the feet further down)."""
        from roz.navigators import BodyPose
        robot = make_robot()

        def requests(**pose):
            BodyPose(**pose).apply(robot)
            for leg in robot.legs:
                leg.gait_generator.do_step()
            return {leg.name: robot.do_body_ik(leg) for leg in robot.legs}
        self.assertLess(requests(roll=10)['RF'].z, 0)       # the right feet come up: the right side goes down
        self.assertGreater(requests(pitch=10)['LF'].z, 0)   # the front feet go down: the nose goes up
        twist = requests(yaw=10)
        self.assertGreater(twist['RF'].x, 0)                # seen from the body, the feet turn left
        self.assertLess(twist['LR'].x, 0)
        self.assertLess(requests(forward=20)['LF'].x, 0)
        self.assertEqual(requests(up=20)['LR'].z, 20)

    def test_the_ik_tests_category(self):
        from roz.navigators import MISSION_CATEGORIES, missions_packet
        self.assertIn('IK Tests', [c['name'] for c in MISSION_CATEGORIES])
        self.assertEqual([m['name'] for m in missions_packet('IK Tests')['list']],
                         ['Stretching', 'Range Sweep', 'Limit Sweep', 'Look Limits', 'Dancing'])

    def test_a_mission_ended_early_leaves_nothing_posed(self):
        from roz.navigators import BodyPose
        robot = make_robot()
        with mock.patch('roz.robot.log'):
            BodyPose(up=20, roll=5, head_pitch=10, tail_base=10, tail_end=-10).apply(robot)
            robot.centre_head_and_body()
        robot.update()
        self.assertEqual([s.desired_position for s in robot.servos], robot.standing_pose())
