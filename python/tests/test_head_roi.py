"""The range sensors' regions of interest (task 4): head/main.py's ROI registers, run on the desktop
with stand-ins for the board's hardware; roz/roi.py; setting them at start-up; tools/range_roi.py."""

import contextlib
import importlib.util
import io
import os
import sys
import types
import unittest
from unittest import mock

from roz import roi
from roz.interface import build_packet
from roz.robot import Roz
from roz.sim import SimInterface

HEAD = os.path.join(os.path.dirname(__file__), '..', '..', 'head')
HEAD_BOARD_ID = 131
TOOLS = os.path.join(os.path.dirname(__file__), '..', 'tools')


class FakeUART:
    def __init__(self):
        self.pending = bytearray()

    def any(self):
        return len(self.pending)

    def readinto(self, buf, n):
        n = min(n, len(self.pending), len(buf))
        buf[:n] = self.pending[:n]
        del self.pending[:n]
        return n


class FakePort:
    def __init__(self, uart_num, baud, rx_buf_len=64):
        self.uart = FakeUART()
        self.sent = []

    def any(self):
        return self.uart.any()

    def read_byte(self):
        return self.uart.pending.pop(0)

    def write_packet(self, data):
        self.sent.append(bytes(data))


class FakeLidar:
    """A VL53L1X: reads 500 mm; records the ROIs it is given."""
    fail = False

    def __init__(self, address=None, i2c_driver=None):
        self.rois = []

    def set_roi_centre_and_size(self, centre, size):
        if FakeLidar.fail:
            raise OSError(19)
        self.rois.append((centre, size))

    def get_range_status(self):
        return 0

    def get_distance(self):
        return 500

    def __getattr__(self, name):     # sensor_init, set_i2c_address, set_distance_mode, ...
        return lambda *args, **kwargs: 0


class FakeIMU:
    def __init__(self, *args):
        pass

    def begin(self, bus):
        return True

    def __getattr__(self, name):     # checkEventStatus, gotError, gotQuaternion: nothing new
        return lambda *args, **kwargs: False


class FakeFlow:
    squal = shutter = 0

    def __init__(self, **kwargs):
        pass

    def get_motion_once(self):
        return None


def load_head():
    pyb = types.ModuleType('pyb')
    pyb.now_ms = 0
    pyb.millis = lambda: pyb.now_ms
    pyb.micros = lambda: pyb.now_ms * 1000
    pyb.elapsed_micros = lambda start: pyb.now_ms * 1000 - start
    pyb.elapsed_millis = lambda start: pyb.now_ms - start
    pyb.delay = pyb.udelay = lambda t: None

    class Pin:
        OUT_PP = IN = PULL_UP = PULL_DOWN = 0
        cpu = mock.MagicMock()

        def __init__(self, *args, **kwargs):
            pass

        def value(self, *args):
            return 0

    pyb.Pin = Pin
    micropython = types.ModuleType('micropython')
    micropython.native = lambda f: f
    stubs = {'pyb': pyb, 'micropython': micropython}
    for name, attrs in (('stm_uart_port', {'UART_Port': FakePort}), ('machine', {'I2C': lambda bus: None}),
                        ('vl53l1x', {'VL53L1X': FakeLidar}), ('em7180', {'EM7180_Master': FakeIMU}),
                        ('pmw3901', {'PMW3901': FakeFlow})):
        stubs[name] = types.ModuleType(name)
        stubs[name].__dict__.update(attrs)
    gc = types.ModuleType('gc')
    gc.collect = lambda: None
    stubs['gc'] = gc
    saved = {name: sys.modules.get(name) for name in list(stubs) + ['Packet']}
    sys.modules.update(stubs)
    try:
        spec = importlib.util.spec_from_file_location('head_packet', os.path.join(HEAD, 'Packet.py'))
        packet = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(packet)
        sys.modules['Packet'] = packet
        with open(os.path.join(HEAD, 'main.py')) as f:
            source = f.read()
        source = source[:source.index('head = HeadBoard()')]   # everything before the board runs itself
        module = types.ModuleType('head_main')
        exec(compile(source, 'head/main.py', 'exec'), module.__dict__)
    finally:
        for name, old in saved.items():
            if old is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = old
    return module, pyb


main, pyb = load_head()


class HeadRoiTests(unittest.TestCase):

    def setUp(self):
        FakeLidar.fail = False
        self.head = main.HeadBoard()
        self.table = self.head.device.controlTable

    def write(self, address, data):
        """A WRITE_DATA from the Pi, then 50 ms on, so the head reads its sensors once."""
        self.head.device.uart.pending += build_packet(HEAD_BOARD_ID, 0x03, bytes([address]) + bytes(data))
        self.head.device.update()
        pyb.now_ms += 50
        self.head.update()

    def test_firmware_5_starts_with_the_whole_array(self):
        self.assertEqual(self.table[main.CONTROL_FIRMWARE_VERSION], 5)
        self.assertEqual(main.CONTROL_TABLE_SIZE, 68)
        self.assertEqual(self.table[58:68], [199, 0xFF] * 5)
        pyb.now_ms += 50
        self.head.update()
        self.assertEqual([s.rois for s in self.head.range_sensors], [[]] * 5)   # nothing set

    def test_a_new_roi_goes_to_its_sensor(self):
        self.write(roi.address('FrontRight'), roi.PRESETS['top'])
        self.assertEqual(self.head.front_right_lidar.rois, [(195, 0x7F)])
        self.assertEqual(self.head.front_lidar.rois, [])
        self.assertEqual(self.table[62:64], [195, 0x7F])
        pyb.now_ms += 50
        self.head.update()
        self.assertEqual(self.head.front_right_lidar.rois, [(195, 0x7F)])   # once

    def test_a_roi_that_does_not_fit_is_refused(self):
        self.write(roi.address('Front'), roi.PRESETS['top'])
        self.write(roi.address('Front'), [128, 0x7F])          # 16 wide, centred on the left edge
        self.assertEqual(self.head.front_lidar.rois, [(195, 0x7F)])
        self.assertEqual(self.table[58:60], [195, 0x7F])       # the one it has, back in the table

    def test_a_sensor_that_fails_keeps_its_roi(self):
        FakeLidar.fail = True
        self.write(roi.address('Left'), roi.PRESETS['bottom'])
        self.assertEqual(self.table[64:66], [199, 0xFF])

    def test_the_pi_and_the_head_agree_on_what_fits(self):
        for centre in range(256):
            for size in range(256):
                self.assertEqual(roi.fits(centre, size), main.roi_fits(centre, size), (centre, size))


class RoiTests(unittest.TestCase):

    def test_presets(self):
        for name, value in roi.PRESETS.items():
            self.assertTrue(roi.fits(*value), name)
        # ST's people-counting halves (8 wide, 16 tall) are centred on 167 and 231.
        self.assertEqual(roi.PRESETS['left'], (167, roi.size_byte(8, 16)))
        self.assertEqual(roi.PRESETS['right'], (231, roi.size_byte(8, 16)))
        self.assertEqual(roi.size_byte(16, 8), 0x7F)
        self.assertEqual(roi.width_height(0x7F), (16, 8))

    def test_fits(self):
        self.assertTrue(roi.fits(199, roi.size_byte(16, 8)))       # the middle 8 rows
        self.assertFalse(roi.fits(195, roi.size_byte(16, 16)))     # the whole array off centre
        self.assertFalse(roi.fits(199, roi.size_byte(3, 3)))       # under 4 x 4
        self.assertFalse(roi.fits(255, roi.size_byte(4, 4)))       # past the top right corner
        self.assertTrue(roi.fits(241, roi.size_byte(4, 4)))        # the top right 4 x 4

    def test_parse_and_describe(self):
        self.assertEqual(roi.parse('top'), (195, 0x7F))
        self.assertEqual(roi.parse('16x8@195'), (195, 0x7F))
        self.assertEqual(roi.describe(195, 0x7F), '16x8@195 (top)')
        self.assertEqual(roi.describe(199, roi.size_byte(8, 8)), '8x8@199')
        for bad in ('up', '16x8', '16x8@128', '17x8@199', 'axb@1'):
            with self.assertRaises(ValueError, msg=bad):
                roi.parse(bad)


class StartupRoiTests(unittest.TestCase):

    def start(self, wanted, head_roi=None):
        robot = Roz(urc_port_name=None)
        robot.interface = SimInterface(robot)
        if head_roi:
            robot.interface.head_roi[:] = head_roi
        robot.RANGE_ROI = wanted
        logged = []
        with mock.patch('roz.sensors.log', lambda m, c=None: logged.append(m)):
            robot.sensor_manager.sensor_group.update()
        return robot, logged

    def test_none_wanted_writes_nothing(self):
        robot, logged = self.start({})
        self.assertEqual(bytes(robot.interface.head_roi), bytes([199, 0xFF] * 5))
        self.assertEqual(robot.sensor_manager.sensor_group.roi, {})
        self.assertFalse([m for m in logged if 'ROI' in m])

    def test_the_front_gets_its_roi(self):
        robot, logged = self.start({'Front': 'top'})
        self.assertEqual(list(robot.interface.head_roi[:2]), [195, 0x7F])
        self.assertEqual(robot.sensor_manager.sensor_group.roi, {'Front': (195, 0x7F)})
        self.assertIn('Front range ROI: 16x8@195 (top)', logged)

    def test_a_roi_left_on_the_head_is_logged(self):
        robot, logged = self.start({}, head_roi=[199, 0xFF, 199, 0xFF, 199, 0xFF, 60, 0x7F, 199, 0xFF])
        self.assertEqual(robot.sensor_manager.sensor_group.roi, {'Left': (60, 0x7F)})
        self.assertTrue(any(m.startswith('Left range ROI: 16x8@60 (bottom) (not from RANGE_ROI') for m in logged))

    def test_a_bad_roi_is_logged_not_written(self):
        robot, logged = self.start({'Front': 'sideways'})
        self.assertEqual(list(robot.interface.head_roi[:2]), [199, 0xFF])
        self.assertTrue(any(m.startswith('ERROR setting the Front range ROI') for m in logged))

    def test_an_older_head_is_warned_about(self):
        with mock.patch('roz.sim.SIM_HEAD_VERSION', 4):
            robot, logged = self.start({'Front': 'top'})
        self.assertEqual(list(robot.interface.head_roi[:2]), [199, 0xFF])
        self.assertTrue(any(m.startswith('WARNING: head firmware 4 has no range ROI') for m in logged))

    def test_the_run_header_says_which(self):
        import queue
        from roz import cyclelog
        from roz.navigators import QuickTripNavigator
        headers = []
        for wanted in ({'Front': 'top'}, {}):
            robot, _ = self.start(wanted)
            cl = cyclelog.CycleLog()
            q = queue.Queue()
            cl.publisher.subscribe(q)
            cl.start_run(robot, QuickTripNavigator(robot))
            headers.append(q.get_nowait())
        self.assertEqual(headers[0]['range_roi'], {'Front': [195, 0x7F]})
        self.assertNotIn('range_roi', headers[1])


def load_tool():
    spec = importlib.util.spec_from_file_location('range_roi', os.path.join(TOOLS, 'range_roi.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class FakeHeadBus:
    """The head on the bus, for tools/range_roi.py: the front reads 210 mm (a card) with the
    'bottom' half and 900 mm (the wall) with any other ROI."""

    def __init__(self):
        self.sim = SimInterface()

    def read_u8(self, dev_id, address):
        return self.read_data(dev_id, address, 1)[0]

    def read_data(self, dev_id, address, length, timeout_ms=None):
        if address == 26:
            front = 210 if tuple(self.sim.head_roi[:2]) == roi.PRESETS['bottom'] else 900
            return bytes([front & 255, front >> 8])
        return self.sim.read_data(dev_id, address, length)

    def write_data(self, dev_id, address, data):
        self.sim.write_data(dev_id, address, data)


class RangeRoiToolTests(unittest.TestCase):

    def run_tool(self, args, bus):
        tool = load_tool()
        out = io.StringIO()
        with mock.patch.object(tool, 'SETTLE_S', 0), mock.patch.object(tool, 'DWELL_S', 0.03), \
                mock.patch.object(tool, 'READ_S', 0.005), contextlib.redirect_stdout(out):
            tool.main(args, bus=bus)
        return out.getvalue()

    def test_compare_shows_each_half_and_puts_the_roi_back(self):
        bus = FakeHeadBus()
        out = self.run_tool(['--compare', 'top', 'bottom', '--rounds', '2'], bus)
        lines = out.splitlines()
        self.assertIn('16x8@195 (top)', lines[2])
        self.assertIn('16x8@60 (bottom)', lines[2])
        self.assertEqual(lines[3].split()[1:], ['900', '210'])
        self.assertEqual(lines[4].split()[1:], ['900', '210'])
        self.assertEqual(tuple(bus.sim.head_roi[:2]), roi.DEFAULT)
        self.assertIn('Front back to 16x16@199 (full)', out)

    def test_watch_and_keep(self):
        bus = FakeHeadBus()
        out = self.run_tool(['--watch', 'bottom', '--rounds', '1', '--keep'], bus)
        self.assertIn('Front at 16x8@60 (bottom)', out)
        self.assertEqual(tuple(bus.sim.head_roi[:2]), roi.PRESETS['bottom'])

    def test_an_older_head(self):
        bus = FakeHeadBus()
        with mock.patch('roz.sim.SIM_HEAD_VERSION', 4), self.assertRaises(SystemExit) as e:
            self.run_tool(['--watch', 'top'], bus)
        self.assertIn('head firmware 4 has no ROI registers', str(e.exception))


if __name__ == '__main__':
    unittest.main()
