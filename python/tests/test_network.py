"""The network light: roz-network's mode file, copied to the power board's register 25."""

import importlib.machinery
import importlib.util
import os
import tempfile
import unittest

from roz import network
from roz.interface import BusError


class FakeBus:
    def __init__(self):
        self.writes = []
        self.fail = False

    def write_u8(self, dev_id, address, value):
        if self.fail:
            raise BusError('no reply')
        self.writes.append((dev_id, address, value))


class NetworkLightTests(unittest.TestCase):

    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.path = os.path.join(self.dir.name, 'network-mode')
        self.now = 0.0
        self.light = network.NetworkLight(self.path, clock=lambda: self.now)
        self.bus = FakeBus()

    def tearDown(self):
        self.dir.cleanup()

    def set_mode(self, mode):
        with open(self.path, 'w') as f:
            f.write(mode + '\n')

    def step(self, seconds):
        self.now += seconds
        self.light.update(self.bus)

    def test_no_file_writes_nothing(self):
        self.step(0)
        self.step(100)
        self.assertEqual(self.bus.writes, [])

    def test_access_point_lights_it(self):
        self.set_mode('ap')
        self.step(0)
        self.assertEqual(self.bus.writes, [(132, 25, 1)])

    def test_known_network_writes_zero(self):
        self.set_mode('client')
        self.step(0)
        self.assertEqual(self.bus.writes, [(132, 25, 0)])

    def test_checks_every_few_seconds_and_refreshes(self):
        self.set_mode('ap')
        self.step(0)
        self.set_mode('client')
        self.step(1)                                     # too soon to look again
        self.assertEqual(len(self.bus.writes), 1)
        self.step(network.NetworkLight.CHECK_S)          # a change is written at once
        self.assertEqual(self.bus.writes[-1], (132, 25, 0))
        self.step(network.NetworkLight.CHECK_S)          # no change: not again
        self.assertEqual(len(self.bus.writes), 2)
        self.step(network.NetworkLight.REFRESH_S)        # but again after a while
        self.assertEqual(len(self.bus.writes), 3)

    def test_bus_error_tries_again(self):
        self.set_mode('ap')
        self.bus.fail = True
        self.step(0)
        self.bus.fail = False
        self.step(network.NetworkLight.CHECK_S)
        self.assertEqual(self.bus.writes, [(132, 25, 1)])

    def test_file_gone_after_lighting_turns_it_off(self):
        self.set_mode('ap')
        self.step(0)
        os.remove(self.path)
        self.step(network.NetworkLight.CHECK_S)
        self.assertEqual(self.bus.writes[-1], (132, 25, 0))

    def test_unknown_contents_read_as_none(self):
        self.set_mode('bogus')
        self.assertIsNone(network.read_mode(self.path))


class Result:
    def __init__(self, stdout='', returncode=0, stderr=''):
        self.stdout, self.returncode, self.stderr = stdout, returncode, stderr


class PhoneClockTests(unittest.TestCase):
    PI_NOW = 1790000000.0       # where the Pi's clock stopped
    PHONE_MS = 1798000000000    # the real time, from the phone

    def setUp(self):
        self.ran = []
        self.synced = 'no'
        self.busy = False
        self.clock = network.PhoneClock(['date', '-s'], busy=lambda: self.busy, clock=lambda: self.PI_NOW,
                                        run=self.fake_run)

    def fake_run(self, args):
        self.ran.append(args)
        return Result(self.synced + '\n') if args[0] == 'timedatectl' else Result()

    def sets(self):
        return [args for args in self.ran if args[0] == 'date']

    def test_sets_an_unsynced_clock(self):
        self.assertTrue(self.clock.offer(self.PHONE_MS))
        self.assertEqual(self.sets(), [['date', '-s', '@1798000000.000']])

    def test_leaves_a_synced_clock(self):
        self.synced = 'yes'
        self.assertFalse(self.clock.offer(self.PHONE_MS))
        self.assertEqual(self.sets(), [])

    def test_never_during_a_mission(self):
        self.busy = True
        self.assertFalse(self.clock.offer(self.PHONE_MS))
        self.assertEqual(self.sets(), [])

    def test_close_enough_is_left(self):
        self.assertFalse(self.clock.offer(self.PI_NOW * 1000 + 1500))
        self.assertEqual(self.ran, [])

    def test_no_command_never_sets(self):
        clock = network.PhoneClock(None, clock=lambda: self.PI_NOW, run=self.fake_run)
        self.assertFalse(clock.offer(self.PHONE_MS))
        self.assertEqual(self.ran, [])

    def test_nonsense_is_ignored(self):
        for value in (None, 'soon', 0, 1000):
            self.assertFalse(self.clock.offer(value))
        self.assertEqual(self.sets(), [])


def load_roz_wifi():
    path = os.path.join(os.path.dirname(__file__), '..', 'network', 'roz-wifi')
    loader = importlib.machinery.SourceFileLoader('roz_wifi', path)
    module = importlib.util.module_from_spec(importlib.util.spec_from_loader('roz_wifi', loader))
    loader.exec_module(module)
    return module


CONF = """ctrl_interface=DIR=/var/run/wpa_supplicant GROUP=netdev
update_config=1
country=CA

network={
	ssid="WIRED"
	psk=0123
	priority=10
}

network={
	ssid="AREA52"
	psk=4567
}

network={
	ssid=4354492d524f424f54494353
	psk=89ab
}
"""


class RozWifiTests(unittest.TestCase):
    """roz-wifi's editing of wpa_supplicant.conf (not the parts that need the Pi)."""

    wifi = load_roz_wifi()

    def test_lists_networks_with_hex_ssids(self):
        self.assertEqual([self.wifi.ssid_of(b) for b in self.wifi.blocks(CONF)],
                         ['WIRED', 'AREA52', 'CTI-ROBOTICS'])

    def test_remove_keeps_the_rest(self):
        text, count = self.wifi.without(CONF, 'AREA52')
        self.assertEqual(count, 1)
        self.assertEqual([self.wifi.ssid_of(b) for b in self.wifi.blocks(text)], ['WIRED', 'CTI-ROBOTICS'])
        self.assertIn('country=CA', text)
        self.assertNotIn('\n\n\n', text)

    def test_remove_unknown_changes_nothing(self):
        self.assertEqual(self.wifi.without(CONF, 'Nowhere'), (CONF, 0))

    def test_open_network_block(self):
        block = self.wifi.new_block('Cafe', None, 5)
        self.assertEqual(block, 'network={\n\tssid="Cafe"\n\tkey_mgmt=NONE\n\tpriority=5\n}\n')
        self.assertEqual([self.wifi.ssid_of(b) for b in self.wifi.blocks(CONF + '\n' + block)][-1], 'Cafe')


if __name__ == '__main__':
    unittest.main()
