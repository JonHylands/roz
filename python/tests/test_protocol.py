"""Roz against the URC protocol (roz/urc_protocol.schema.json, a copy of urc-large/protocol).

Every packet Roz builds for the URC matches the schema, every message a URC can send is
handled without error, and the copy is the same as the original when urc-large is checked
out beside this repo.
"""

import filecmp
import os
import unittest
from unittest import mock

from roz import urc_protocol as up
from roz.navigators import MISSION_CATEGORIES, QuickTripNavigator, categories_packet, missions_packet
from roz.robot import Roz
from roz.sim import SimInterface
from roz.support import Point
from roz.urc import URCLinks

HERE = os.path.dirname(os.path.abspath(__file__))
ROZ_DIR = os.path.join(HERE, '..', 'roz')
ORIGINAL = os.path.join(HERE, '..', '..', '..', 'urc-large', 'protocol')

A = '28:84:85:87:ba:74'
B = 'web-k3x9q2ab'


class Capture:
    """A URC link that keeps what Roz sends."""

    def __init__(self):
        self.sent = []

    def send_packet(self, packet):
        self.sent.append(packet)

    def close(self):
        pass


def make_robot():
    robot = Roz(urc_port_name=None)
    robot.interface = SimInterface(robot)
    link = Capture()
    robot.urc_interface = URCLinks([link], default_to=lambda: robot.urc_control.controller)
    return robot, link


class TestRozPackets(unittest.TestCase):

    def assertValid(self, packet):
        self.assertEqual(up.check(packet, 'to_urc'), [], packet)

    def test_mission_menu_answers(self):
        self.assertValid(categories_packet())
        for c in MISSION_CATEGORIES:
            self.assertValid(missions_packet(c['name']))
        self.assertValid(missions_packet('No Such Category'))

    def test_telemetry(self):
        robot, _ = make_robot()
        robot.voltage = 11.8
        robot.navigator = QuickTripNavigator(robot)
        robot.sensor_manager.location_manager.position = Point(-4321.1, 1234.9)
        robot.navigator._target_location = Point(-4352.1, 1580.1)
        robot.navigator._target_name = 'Start Zone'
        robot.update()
        self.assertValid(robot.telemetry_packet())

    def test_sensors_and_servos(self):
        robot, _ = make_robot()
        for _ in range(5):
            packet = robot.sensors_packet()
        self.assertValid(packet)
        self.assertValid(robot.servos_packet())
        robot.voltage = 11.7
        self.assertValid(robot.sensors_packet())

    def test_every_message_a_urc_sends_is_handled(self):
        """Each example of each URC -> robot message, from the controlling URC, then from another."""
        robot, link = make_robot()
        robot.process_urc_packet({'type': 'HELLO', 'name': 'URC ba:74', 'urc': A})
        with mock.patch('roz.robot.Roz.power_off'):
            for urc in (A, B):
                for name in up.messages('to_robot'):
                    for example in up.definition(name)['examples']:
                        robot.process_urc_packet(dict(example, urc=urc))
        self.assertTrue(link.sent)
        for packet in link.sent:
            self.assertValid(packet)
        kinds = {up.message_name(p) for p in link.sent}
        self.assertTrue({'categories', 'missions', 'control', 'control-request'} <= kinds, kinds)

    def test_busy_and_shutdown_answers(self):
        robot, link = make_robot()
        robot.process_urc_packet({'type': 'MISSION-STARTED', 'mission_name': 'Wander', 'urc': A})
        robot.process_urc_packet({'type': 'SENSORS-START', 'urc': A})
        robot.process_urc_packet({'type': 'SHUTDOWN', 'urc': A})
        with mock.patch('roz.robot.subprocess.Popen'), mock.patch('roz.robot.time.sleep'):
            robot.power_off()
        kinds = [up.message_name(p) for p in link.sent]
        self.assertIn('busy', kinds)
        self.assertIn('shutdown', kinds)
        for packet in link.sent:
            self.assertValid(packet)
            self.assertEqual(packet.get('to'), A)   # all for the controller, "to" first
            self.assertEqual(next(iter(packet)), 'to')


@unittest.skipUnless(os.path.isdir(ORIGINAL), 'urc-large is not checked out beside this repo')
class TestCopy(unittest.TestCase):

    def test_same_as_urc_large(self):
        for f in ('urc_protocol.py', 'urc_protocol.schema.json'):
            self.assertTrue(filecmp.cmp(os.path.join(ROZ_DIR, f), os.path.join(ORIGINAL, f), shallow=False),
                            '{} differs from urc-large/protocol/{}: copy it here again'.format(f, f))


if __name__ == '__main__':
    unittest.main()


class BusPortTests(unittest.TestCase):
    """The USB2AX found by name (interface.find_bus_port): behind the USB hub with the Nicla Vision,
    ttyACM0 can be either device."""

    def setUp(self):
        import tempfile
        self.dir = tempfile.mkdtemp()
        self.fixed = os.path.join(self.dir, 'usb2ax')
        self.by_id = os.path.join(self.dir, 'by-id')
        os.mkdir(self.by_id)

    def tearDown(self):
        import shutil
        shutil.rmtree(self.dir)

    def find(self):
        from roz.interface import find_bus_port
        return find_bus_port(self.fixed, self.by_id, '/dev/ttyACM0')

    def touch(self, path):
        open(path, 'w').close()

    def test_nothing_known_falls_back_to_ttyacm0(self):
        self.assertEqual(self.find(), '/dev/ttyACM0')

    def test_by_id_finds_the_usb2ax_not_the_camera(self):
        self.touch(os.path.join(self.by_id, 'usb-Arduino_Nicla_Vision_1234-if00'))
        usb2ax = os.path.join(self.by_id, 'usb-Xevelabs_USB2AX_7531-if00')
        self.touch(usb2ax)
        self.assertEqual(self.find(), usb2ax)

    def test_the_fixed_name_comes_first(self):
        self.touch(os.path.join(self.by_id, 'usb-Xevelabs_USB2AX_7531-if00'))
        self.touch(self.fixed)
        self.assertEqual(self.find(), self.fixed)


class URCBridgeOffTests(unittest.TestCase):
    """The ESP32 bridge's UART (/dev/ttyAMA0) is for the Nicla Vision now: Roz opens a URC bridge
    there only when asked."""

    def parse(self, argv, env=None):
        from roz.__main__ import build_parser
        with mock.patch.dict(os.environ, env or {}):   # restores the environment afterwards
            if not env:
                os.environ.pop('ROZ_URC_PORT', None)
            return build_parser().parse_args(argv)

    def test_no_bridge_by_default(self):
        self.assertIsNone(self.parse([]).urc_port)

    def test_asked_for(self):
        self.assertEqual(self.parse(['--urc-port', '/dev/ttyAMA0']).urc_port, '/dev/ttyAMA0')
        self.assertEqual(self.parse([], {'ROZ_URC_PORT': '/dev/ttyAMA0'}).urc_port, '/dev/ttyAMA0')

    def test_no_bridge_no_uart_opened(self):
        robot = Roz(urc_port_name=None, urc_web_port=None)
        with mock.patch('roz.urc.URCInterface.open') as opened:
            robot.setup_urc_interface()
        opened.assert_not_called()
