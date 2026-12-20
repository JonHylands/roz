"""The head board's packet parser (head/Packet.py), run on the desktop with a stand-in for pyb."""

import importlib.util
import os
import sys
import types
import unittest

from roz.interface import build_packet

HEAD = os.path.join(os.path.dirname(__file__), '..', '..', 'head')


def load_packet_class():
    sys.modules.setdefault('pyb', types.ModuleType('pyb'))
    micropython = types.ModuleType('micropython')
    micropython.native = lambda f: f
    sys.modules.setdefault('micropython', micropython)
    spec = importlib.util.spec_from_file_location('head_packet', os.path.join(HEAD, 'Packet.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.Packet


Packet = load_packet_class()

HEAD_READ = build_packet(131, 0x02, bytes([26, 26]))   # the Pi's sensor read, every cycle


def sync_write(positions):
    params = bytearray([30, 2])
    for servo_id, position in enumerate(positions, 1):
        params += bytes([servo_id, position & 255, position >> 8])
    return build_packet(0xFE, 0x83, params)


def health_read(servo_id, volts=113, temp=40):
    request = build_packet(servo_id, 0x02, bytes([42, 2]))
    body = bytes([servo_id, 4, 0, volts, temp])
    return request + b'\xff\xff' + body + bytes([(~sum(body)) & 0xFF])


def cycle(servo_id=1):
    return HEAD_READ + sync_write([511, 0x1FF, 600, 255] + [512] * 12) + health_read(servo_id)


class HeadPacketTests(unittest.TestCase):

    def feed(self, data):
        packet = Packet()
        heard = []
        packet.register_callback(lambda p: heard.append((p.id, p.command, list(p.parameters[:p.parameter_count]))))
        for byte in data:
            packet.process_byte(byte)
        return heard

    def head_reads(self, data):
        return sum(1 for h in self.feed(data) if h[0] == 131 and h[1] == 0x02)

    def test_normal_traffic(self):
        self.assertEqual(self.head_reads(cycle() * 5), 5)

    def test_a_checksum_of_ff_before_a_header(self):
        self.assertEqual(self.head_reads(b'\xff' + HEAD_READ), 1)

    def test_a_dropped_byte_costs_only_its_own_packet(self):
        # Every position a byte could drop from in one cycle: the next cycle's head read must
        # always get through (before, a lost byte could swallow up to 250 bytes: 3 cycles).
        # Damage only the traffic after this cycle's head read, so both head reads must be heard.
        one = cycle()
        for drop in range(len(HEAD_READ), len(one)):
            damaged = one[:drop] + one[drop + 1:]
            self.assertEqual(self.head_reads(damaged + cycle(2)), 2, 'byte {} dropped'.format(drop))

    def test_a_garbled_byte_costs_only_its_own_packet(self):
        one = cycle()
        for at in range(len(HEAD_READ), len(one)):
            for value in (0x00, 0xFF, 0x83, 0xFE):
                damaged = one[:at] + bytes([value]) + one[at + 1:]
                self.assertEqual(self.head_reads(damaged + cycle(2)), 2, 'byte {} -> {}'.format(at, value))

    def test_junk_doesnt_hang_or_overflow(self):
        import random
        rng = random.Random(1)
        for _ in range(200):
            junk = bytes(rng.choice((0xFF, 0xFF, 0x83, 0x02, 0x01, 0x00, rng.randrange(256)))
                         for _ in range(rng.randrange(1, 300)))
            self.assertEqual(self.head_reads(junk + HEAD_READ + HEAD_READ), 2)

    def test_whole_buffers_in_any_chunks(self):
        # The head feeds whatever the UART holds at once: where the chunks split must not matter.
        import random
        rng = random.Random(2)
        data = cycle() * 3 + b'\xff\x05' + cycle(2) + cycle()[:30] + cycle(3) * 2
        expected = self.feed(data)
        for _ in range(100):
            packet = Packet()
            heard = []
            packet.register_callback(lambda p: heard.append((p.id, p.command, list(p.parameters[:p.parameter_count]))))
            i = 0
            while i < len(data):
                size = rng.randrange(1, 80)
                chunk = bytearray(data[i:i + size]) + bytearray(5)   # a bigger buffer, like the head's
                packet.feed(chunk, min(size, len(data) - i))
                i += size
            self.assertEqual(heard, expected)

    def test_the_head_hears_a_write(self):
        heard = self.feed(build_packet(131, 0x03, bytes([25, 1])))
        self.assertEqual(heard, [(131, 0x03, [25, 1])])


if __name__ == '__main__':
    unittest.main()
