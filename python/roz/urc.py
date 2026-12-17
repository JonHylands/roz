"""Link to the URC handheld controller.

The URC talks ESP-NOW to an ESP32 bridge on the robot (../urc/urc_peer), which
relays newline-terminated JSON over the Pi's UART at 1 Mbaud.

The web URC (urc-large/web, on a phone or tablet) skips the bridge: roz/urc_web.py
serves it over HTTP on the Pi and carries the same packets. URCLinks sends every
packet to both, and packets from either go to Robot.process_urc_packet.

Packets are JSON lines of any length up to about 3.9 KB: the bridge splits
longer ones into ESP-NOW-sized fragments (urc-large/peer/urc_peer, which must
be installed on Roz's bridge for long packets to get through).

From the URC:  {"type": "MISSION-CATEGORIES"}                             -> categories (navigators.py)
               {"type": "MISSION-LIST", "cat": "Normal"}                  -> that category's missions
               {"type": "MISSION-STARTED", "mission_name": "Quick Trip", "cat": "Normal"}
               {"type": "MISSION-STATUS", "paused": true}
               {"type": "MISSION-ENDED"}
               {"type": "SENSORS-START"} / {"type": "SENSORS-STOP"}   the SENSORS screen, between missions
               {"type": "SENSORS-START", "servos_ms": 200}            the SERVOS screen: servos faster
               {"type": "TORQUE", "on": true}                         all servos
               {"type": "TORQUE", "id": 3, "on": true}                one servo (on holds where it is)
               {"type": "HELLO"} / CONTROL-REQUEST / CONTROL-ANSWER   which URC controls Roz (control.py)
               Every packet carries "urc", its sender's id (the bridge adds it); Roz's carry "to".
To the URC:    {"type": "categories", "list": [{name, accent, count, desc}, ...]}
               {"type": "missions", "cat": name, "list": [{name, desc}, ...]}
               telemetry with keys rv, heading, pos, t_pos, t_name, nav, obstacle (missions)
               {"type": "sensors", rng, raw, imu, flow, rv, ps, btn, pose}  10 Hz while SENSORS is open
               {"type": "servos", t, v, q, p, l}       2 Hz while SENSORS is open (servos_ms if asked)
                   p: present positions (-1: didn't answer), l: load percent (negative = clockwise)
"""

import json
import threading

from .log import log

DEFAULT_PORT = '/dev/ttyAMA0'
DEFAULT_WEB_PORT = 8080
DEFAULT_WEB_DIR = '~/urc-web'   # a copy of urc-large/web


class URCLinks:
    """The URC links in use (the bridge's UART, the web URC): send_packet goes to all."""

    def __init__(self, links, default_to=None):
        self.links = list(links)
        self.default_to = default_to   # () -> the URC a packet without "to" is for (control.py)

    def send_packet(self, packet):
        to = self.default_to() if self.default_to is not None and 'to' not in packet else None
        if to is not None:
            packet = dict({'to': to}, **packet)   # first, so the bridge finds it cheaply
        for link in self.links:
            link.send_packet(packet)

    def close(self):
        for link in self.links:
            link.close()


class URCInterface:

    def __init__(self, robot):
        self.robot = robot
        self.port = None
        self.port_lock = threading.Lock()
        self.receive_thread = None
        self.receive_done = threading.Event()

    def open(self, port_name=DEFAULT_PORT, baud=1_000_000):
        import serial
        self.port = serial.Serial(port=port_name, baudrate=baud, timeout=0.1)
        self.receive_done.clear()
        self.receive_thread = threading.Thread(target=self.run_receive, name='urc-receive', daemon=True)
        self.receive_thread.start()

    def close(self):
        self.receive_done.set()
        if self.receive_thread is not None:
            self.receive_thread.join(timeout=2)
            self.receive_thread = None
        if self.port is not None:
            self.port.close()
            self.port = None

    def run_receive(self):
        buffer = b''
        while not self.receive_done.is_set():
            # readline() returns early on its timeout, so close() is noticed promptly.
            data = self.port.readline()
            if not data:
                continue
            buffer += data
            while b'\n' in buffer:
                line, buffer = buffer.split(b'\n', 1)
                self.process_packet_string(line)

    def process_packet_string(self, line):
        line = line.strip()
        if not line:
            return
        try:
            packet = json.loads(line)
        except ValueError as e:
            log('ERROR parsing JSON packet {!r}: {}'.format(line, e), 'ERROR')
            return
        log('Got JSON Packet: {}'.format(line.decode(errors='replace')), 'URC')
        if isinstance(packet, dict):
            try:
                self.robot.process_urc_packet(packet)
            except Exception as e:
                log('ERROR processing URC packet: {}'.format(e), 'URC')

    def send_packet(self, packet):
        try:
            data = (json.dumps(packet, separators=(',', ':')) + '\n').encode()
        except (TypeError, ValueError) as e:
            log('ERROR converting packet to JSON: {}'.format(e), 'URC')
            return
        with self.port_lock:
            self.port.write(data)
