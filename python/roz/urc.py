"""Link to the URC handheld controller.

The URC talks ESP-NOW to an ESP32 bridge on the robot (../urc/urc_peer), which
relays newline-terminated JSON over the Pi's UART at 1 Mbaud.

From the URC:  {"type": "MISSION-STARTED", "mission_name": "Quick Trip"}
               {"type": "MISSION-STATUS", "paused": true}
               {"type": "MISSION-ENDED"}
               {"type": "SENSORS-START"} / {"type": "SENSORS-STOP"}   the SENSORS screen, between missions
               {"type": "TORQUE", "on": true}                         all servos
To the URC:    telemetry with keys rv, heading, pos, t_pos, t_name, nav, obstacle (missions)
               {"type": "sensors", rng, raw, imu, flow, rv, ps, btn, pose}  10 Hz while SENSORS is open
               {"type": "servos", t, v, q}                                   2 Hz while SENSORS is open
"""

import json
import threading

from .log import log

DEFAULT_PORT = '/dev/ttyAMA0'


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
