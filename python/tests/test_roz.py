import json
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from roz import log
from roz.interface import BusError, build_packet
from roz.navigators import MISSIONS, QuickTripNavigator, RandomWalkNavigator
from roz.robot import Roz, generate_step_positions
from roz.sim import SimInterface
from roz.support import Point, s_curve_factors, st_round

log.configure(log_dir=tempfile.mkdtemp(prefix='roz-test-logs-'))


def make_robot():
    robot = Roz(urc_port_name=None)
    robot.interface = SimInterface(robot)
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


class GaitAndIKTests(unittest.TestCase):

    def test_gait_table_matches_step_count(self):
        robot = make_robot()
        for generator in robot.gait.generators.values():
            self.assertEqual(len(generator.generated_steps), robot.gait.step_count)
        steps = generate_step_positions(2.0, 1.0, 20)
        self.assertEqual(steps[0], (-1.0, 0.0))
        self.assertTrue(0.95 < max(y for _, y in steps) <= 1.0)  # no explicit apex point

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
    # edit was wrong on the real robot.
    SMALLTALK_REFERENCE = [
        ((0, 0, 0, 0, 0), '598 424 456 565 429 592 424 598 456 565 429 592 511 511 511 511'),
        ((120, 0, 0, 5, 0), '561 346 453 611 451 658 484 642 405 563 429 607 511 511 511 511'),
        ((60, 0, 0.5, 13, 0), '585 502 460 626 414 638 445 543 404 566 350 589 511 511 511 511'),
        ((0, 0, 0.75, 27, 0), '540 451 392 565 360 600 451 540 456 629 421 661 511 511 511 511'),
        ((120, 0, 0.3, 33, -40), '633 289 396 564 383 589 487 616 469 627 538 631 511 511 511 511'),
        ((80, 30, -0.4, 21, 10), '700 426 449 545 494 461 307 599 457 578 425 562 511 511 511 511'),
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
        self.assertEqual(standing, [598, 424, 456, 565, 429, 592, 424, 598, 456, 565, 429, 592,
                                    511, 511, 511, 511])

    def test_matches_smalltalk_kinematics(self):
        robot = make_robot()
        for (forward, side, rotation, step, offset), expected in self.SMALLTALK_REFERENCE:
            robot.forward_speed, robot.motion.side_speed, robot.rotation_speed = forward, side, rotation
            robot.gait.step = step
            robot.orientation.forward_offset = offset
            for leg in robot.legs:
                leg.do_ik()
            robot.head.do_ik()
            robot.tail.do_ik()
            actual = ' '.join(str(servo.desired_position) for servo in robot.servos)
            self.assertEqual(actual, expected)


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

    def test_unknown_mission_defaults_to_wander(self):
        robot = make_robot()
        robot.set_navigator_from('No Such Mission')
        self.assertIs(robot.navigator_class, RandomWalkNavigator)
        self.assertEqual(set(MISSIONS), {'Wander', 'Quick Trip', 'Simple', 'Straight', 'Lidar Scan'})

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


if __name__ == '__main__':
    unittest.main()
