"""The shoulder whiskers (work list task 8a): the sensor's reading and filtering, the pocket trap in
the sim, and the stuck call and escape they drive."""

import atexit
import math
import shutil
import tempfile
import unittest
from types import SimpleNamespace as NS
from unittest import mock

from roz import cyclelog, log
from roz.interface import BusError
from roz.navigators import RandomWalkNavigator
from roz.robot import Roz
from roz.sensors import WhiskerSensor
from roz.sim import SimInterface
from roz.world import WorldSimInterface

LOG_DIR = tempfile.mkdtemp(prefix='roz-test-logs-')
atexit.register(shutil.rmtree, LOG_DIR, ignore_errors=True)
log.configure(log_dir=LOG_DIR)
Roz.JOINT_LIMITS_FILE = None   # as test_roz: the Smalltalk's estimated limits


class FakeHead:
    def __init__(self):
        self.yaw = 0.0

    def yaw_degrees(self):
        return self.yaw


class WhiskerSensorTests(unittest.TestCase):

    def setUp(self):
        self.head = FakeHead()
        self.board = [1, 1]       # registers 32, 33: pulled up, open
        self.fail = False
        robot = NS(head=self.head, interface=NS(read_data=self.read))
        self.whiskers = WhiskerSensor(robot, 'Whiskers')

    def read(self, dev_id, address, length):
        if self.fail:
            raise BusError(BusError.TIMEOUT, 'no reply')
        self.assertEqual((dev_id, address, length), (132, 32, 2))
        return bytes(self.board)

    def reads(self, n):
        for _ in range(n * WhiskerSensor.READ_EVERY):
            self.whiskers.update()

    def test_reads_every_few_cycles(self):
        calls = []
        self.whiskers.robot.interface = NS(read_data=lambda *a: calls.append(a) or bytes([1, 1]))
        for _ in range(20):
            self.whiskers.update()
        self.assertEqual(len(calls), 20 // WhiskerSensor.READ_EVERY)

    def test_touched_after_two_closed_reads(self):
        self.board = [0, 1]                      # left pressed
        self.reads(1)
        self.assertIsNone(self.whiskers.touched_side())   # one read could be a glitch
        self.reads(1)
        self.assertEqual(self.whiskers.touched_side(), 'left')
        self.assertEqual(self.whiskers.log_value(), [1, 0])
        self.board = [0, 0]
        self.reads(2)
        self.assertEqual(self.whiskers.touched_side(), 'both')
        self.board = [1, 1]
        self.reads(1)
        self.assertIsNone(self.whiskers.touched_side())
        self.assertIsNone(self.whiskers.log_value())

    def test_ignored_while_the_head_is_turned_that_way(self):
        self.head.yaw = -60                      # turned left (the scan)
        self.board = [0, 0]
        self.reads(3)
        self.assertEqual(self.whiskers.touched_side(), 'right')   # the right one still counts
        self.assertEqual(self.whiskers.log_value(), [2, 1])
        self.head.yaw = 0                        # back to centre: still ignored while the servo travels
        self.reads(WhiskerSensor.HOLD_READS - 1)
        self.assertFalse(self.whiskers.touched('left'))
        self.reads(1)
        self.assertTrue(self.whiskers.touched('left'))

    def test_no_board_gives_up_quietly(self):
        self.fail = True
        self.reads(WhiskerSensor.MAX_FAILURES)
        self.assertTrue(self.whiskers.disabled)
        self.fail = False
        self.board = [0, 0]
        self.reads(3)
        self.assertIsNone(self.whiskers.touched_side())

    def test_nothing_fitted_reads_open_in_the_sim(self):
        robot = Roz(urc_port_name=None)
        robot.interface = SimInterface(robot)
        for _ in range(20):
            robot.sensor_manager.whiskers.update()
        self.assertEqual(robot.sensor_manager.whiskers.pressed, [False, False])


class PocketTrapTests(unittest.TestCase):
    """The commonest real trap (task 8a): a chair leg or tube in the pocket between the neck and a
    front leg, where no range cone looks. Here a post 175 mm ahead and 70 mm to one side: walking on,
    it reaches the whisker's lever, then the body and the front leg pin Roz against it."""

    def trap_robot(self, side, fitted=True):
        sign = -1 if side == 'left' else 1                     # -y is left
        world = {'name': 'pocket', 'walls': [[0, 0, 5000, 0], [5000, 0, 5000, 4000], [5000, 4000, 0, 4000],
                                             [0, 4000, 0, 0]],
                 'posts': [[1175, 2000 + sign * 70, 12]], 'start': [1000, 2000, 0]}
        robot = Roz(urc_port_name=None)
        robot.interface = WorldSimInterface(robot, world, seed=4, step_seconds=0.02)
        sim = robot.interface.sim
        sim.p.stumbles_per_minute = 0
        if not fitted:
            sim.p.whiskers = ()
        return robot

    def run_for(self, robot, seconds):
        navigator = RandomWalkNavigator(robot)
        clock = [0]
        said = []

        def capture(message, category=None):
            said.append((clock[0] / 1000, message))

        with mock.patch('roz.fsm.millis', lambda: clock[0]), mock.patch('random.random', lambda: 0.3), \
                mock.patch('roz.stuck.log', capture):
            for _ in range(int(seconds * 50)):
                clock[0] += 20
                robot.update()
                navigator.update()
        return navigator, robot.interface.sim, said

    def check_side(self, side):
        robot = self.trap_robot(side)
        navigator, sim, said = self.run_for(robot, 12)
        calls = [(t, m) for t, m in said if m.startswith('Stuck (')]
        self.assertTrue(calls[0][1].endswith('{} whisker touched'.format(side)), calls)
        self.assertLess(calls[0][0], 0.6)                       # at once, before it's even pinned
        away = 'right' if side == 'left' else 'left'
        self.assertTrue(any('attempt 1: back {}'.format(away) in m for _, m in said), said)
        self.assertTrue(any('whisker let go' in m and m.endswith('free') for _, m in said), said)
        self.assertEqual(len(calls), 1)                         # free first time
        self.assertGreater(math.dist((sim.x, sim.y), (1000, 2000)), 500)   # and away

    def test_left_pocket(self):
        self.check_side('left')

    def test_right_pocket(self):
        self.check_side('right')

    def test_without_whiskers_it_takes_seconds(self):
        robot = self.trap_robot('left', fitted=False)
        _, sim, said = self.run_for(robot, 6)
        calls = [(t, m) for t, m in said if m.startswith('Stuck (')]
        self.assertGreater(calls[0][0], 2.0)                    # the flow, after whole gait cycles
        self.assertNotIn('whisker', calls[0][1])

    def test_cycle_log_records_the_touch(self):
        robot = self.trap_robot('left')
        self.run_for(robot, 0.5)
        navigator = NS(state_name='Wander', decision=None, target_name='None')
        record = cyclelog.cycle_record(robot, navigator, 1, 5.0)
        self.assertEqual(record['wh'], [1, 0])
        self.assertEqual(record['true_whiskers'], [1, 0])


if __name__ == '__main__':
    unittest.main()
