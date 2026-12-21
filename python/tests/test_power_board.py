"""The power board's bus handling (powerBoard/main.py and its copy of the head's Packet.py), run on
the desktop with stand-ins for pyb, its UART and the LED. Only the bus device is built: the board's
own start-up (PowerBoard().run(), which never returns) is left out."""

import importlib.util
import os
import sys
import types
import unittest

from roz.interface import build_packet

POWER = os.path.join(os.path.dirname(__file__), '..', '..', 'powerBoard')
POWER_BOARD_ID = 132


class FakeUART:
    """Bytes arrive with arrive(); readinto takes them as pyb.UART's does."""

    def __init__(self):
        self.pending = bytearray()

    def arrive(self, data):
        self.pending += data

    def any(self):
        return len(self.pending)

    def readinto(self, buf, n):
        n = min(n, len(self.pending), len(buf))
        buf[:n] = self.pending[:n]
        del self.pending[:n]
        return n


class FakePort:
    def __init__(self, uart_num, baud, control_pin, rx_buf_len=64):
        self.uart = FakeUART()
        self.rx_buf_len = rx_buf_len
        self.sent = []

    def any(self):
        return self.uart.any()

    def read_byte(self):
        return self.uart.pending.pop(0)

    def write_packet(self, data):
        self.sent.append(bytes(data))


def load_power_board():
    stubs = {}
    pyb = types.ModuleType('pyb')
    pyb.millis = lambda: pyb.now
    pyb.now = 0
    pyb.elapsed_millis = lambda start: pyb.now - start
    pyb.delay = lambda ms: None

    class Pin:
        OUT_PP = IN = PULL_DOWN = PULL_UP = OUT = 0
        cpu = types.SimpleNamespace()

        def __init__(self, *args, **kwargs):
            pass

        def value(self, *args):
            return 0

        def init(self, *args):
            pass

    pyb.Pin = Pin
    stubs['pyb'] = pyb
    micropython = types.ModuleType('micropython')
    micropython.native = lambda f: f
    stubs['micropython'] = micropython
    port = types.ModuleType('stm_uart_gpio_port')
    port.UART_GPIO_Port = FakePort
    stubs['stm_uart_gpio_port'] = port
    neopixel = types.ModuleType('neopixel')
    neopixel.NeoPixel = lambda *args, **kwargs: None
    stubs['neopixel'] = neopixel
    gc = types.ModuleType('gc')
    gc.collections = 0

    def collect():
        gc.collections += 1

    gc.collect = collect
    stubs['gc'] = gc
    saved = {name: sys.modules.get(name) for name in stubs}
    sys.modules.update(stubs)
    try:
        spec = importlib.util.spec_from_file_location('power_packet', os.path.join(POWER, 'Packet.py'))
        packet = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(packet)
        sys.modules['Packet'] = packet
        with open(os.path.join(POWER, 'main.py')) as f:
            source = f.read()
        # Everything before the board starts itself up.
        source = source[:source.index('print("BIOLOID_POWER")')]
        module = types.ModuleType('power_main')
        exec(compile(source, 'powerBoard/main.py', 'exec'), module.__dict__)
    finally:
        for name, old in saved.items():
            if old is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = old
        sys.modules.pop('Packet', None)
    return module, pyb, gc


main, pyb, gc = load_power_board()


def reply_body(reply):
    """The parameters of a status packet from the power board, after checking its framing."""
    assert reply[:2] == b'\xff\xff', reply
    body = reply[2:-1]
    assert body[0] == POWER_BOARD_ID and body[1] == len(body) - 1, reply
    assert reply[-1] == (~sum(body)) & 0xFF, 'bad checksum in reply'
    return body[3:], body[2]   # parameters, error


def sync_write(positions):
    params = bytearray([30, 2])
    for servo_id, position in enumerate(positions, 1):
        params += bytes([servo_id, position & 255, position >> 8])
    return build_packet(0xFE, 0x83, params)


# A mission cycle's traffic, none of it for the power board: the head's read and its reply, the
# 16-servo SYNC_WRITE, a servo's voltage read and its reply.
HEAD_READ = build_packet(131, 0x02, bytes([26, 26]))
HEAD_REPLY = b'\xff\xff' + bytes([131, 28, 0]) + bytes(26) + bytes([(~(131 + 28)) & 0xFF])
SERVO_READ = build_packet(5, 0x02, bytes([42, 2]))
SERVO_REPLY = b'\xff\xff' + bytes([5, 4, 0, 113, 40]) + bytes([(~(5 + 4 + 113 + 40)) & 0xFF])
CYCLE = HEAD_READ + HEAD_REPLY + sync_write([511] * 16) + SERVO_READ + SERVO_REPLY


def read(address, length):
    return build_packet(POWER_BOARD_ID, 0x02, bytes([address, length]))


class PowerBoardBusTests(unittest.TestCase):

    def setUp(self):
        self.device = main.BioloidDevice(types.SimpleNamespace())
        self.port = self.device.port
        self.uart = self.device.uart

    def feed(self, data, chunk=None):
        if chunk is None:
            self.uart.arrive(data)
            self.device.update()
            return
        for i in range(0, len(data), chunk):
            self.uart.arrive(data[i:i + chunk])
            self.device.update()

    def test_version_and_bus_counts_readable(self):
        self.feed(read(0, main.CONTROL_TABLE_SIZE))
        (params, error), = [reply_body(r) for r in self.port.sent]
        self.assertEqual(error, 0)
        self.assertEqual(len(params), 37)
        self.assertEqual(params[2], 3)                 # firmware version
        self.assertEqual(params[3], POWER_BOARD_ID)
        self.assertEqual(params[5], 0)                 # return delay
        self.assertEqual(params[35], 1)                # this read, answered
        self.assertEqual(params[36], 0)

    def test_answers_only_its_own_reads_amid_mission_traffic(self):
        self.device.controlTable[main.CONTROL_PLUGGED_IN] = 1
        for cycle in range(50):
            traffic = CYCLE + (read(29, 2) if cycle % 5 == 0 else b'')
            self.feed(traffic, chunk=7)   # in pieces, as the UART hands them over
        self.assertEqual(len(self.port.sent), 10)
        for reply in self.port.sent:
            self.assertEqual(reply_body(reply), (bytes([1, 0]), 0))
        self.assertEqual(self.device.controlTable[main.CONTROL_READS_ANSWERED], 10)
        self.assertEqual(self.device.controlTable[main.CONTROL_BAD_CHECKSUMS], 0)

    def test_damaged_packet_costs_only_itself(self):
        # A byte lost from the SYNC_WRITE's length leaves the old parser expecting about 250
        # bytes: it would have swallowed the read that follows. The FF FF of the read restarts it.
        damaged = bytearray(sync_write([511] * 16))
        damaged[3] = 0xF0
        self.feed(bytes(damaged) + read(29, 1))
        self.assertEqual(len(self.port.sent), 1)
        # A garbled byte inside a packet: its checksum fails, it's counted, and the next read is answered.
        garbled = bytearray(HEAD_READ)
        garbled[5] ^= 0x01
        self.feed(bytes(garbled) + read(29, 1))
        self.assertEqual(len(self.port.sent), 2)
        self.assertEqual(self.device.controlTable[main.CONTROL_BAD_CHECKSUMS], 1)

    def test_write_answers_and_stores(self):
        self.feed(build_packet(POWER_BOARD_ID, 0x03, bytes([25, 1])))    # the LED register
        (params, error), = [reply_body(r) for r in self.port.sent]
        self.assertEqual((params, error), (b'', 0))
        self.assertEqual(self.device.controlTable[25], 1)

    def test_heartbeat_colour_shows_the_access_point(self):
        self.assertEqual(main.heartbeat_color(False, False), [50, 0, 0])   # battery: red
        self.assertEqual(main.heartbeat_color(True, False), [0, 0, 50])    # wall: blue
        self.assertEqual(main.heartbeat_color(False, True), [0, 50, 0])    # access point, battery: green
        self.assertEqual(main.heartbeat_color(True, True), [0, 50, 50])    # access point, wall: cyan

    def test_out_of_range_read_is_an_error(self):
        self.feed(read(30, 10))
        (params, error), = [reply_body(r) for r in self.port.sent]
        self.assertEqual(error, main.PACKET_ERROR_RANGE)

    def test_garbage_collected_right_after_a_reply(self):
        before = gc.collections
        pyb.now += 250                        # the 200 ms timer has run out: a collection is due
        self.feed(CYCLE)
        self.assertEqual(gc.collections, before)   # not in the middle of other traffic
        self.feed(read(29, 1))
        self.assertEqual(gc.collections, before + 1)
        # With no reads, it collects anyway once 300 ms overdue.
        pyb.now += 250
        self.feed(CYCLE)
        pyb.now += 350
        self.feed(CYCLE)
        self.assertEqual(gc.collections, before + 2)

    def test_receive_buffer_holds_a_cycle(self):
        self.assertGreaterEqual(self.port.rx_buf_len, len(CYCLE) * 4)


if __name__ == '__main__':
    unittest.main()
