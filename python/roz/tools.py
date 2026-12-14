"""Bench tools.

    python3 -m roz.tools scan              # list devices on the bus
    python3 -m roz.tools voltage [-s ID]   # bus voltage and temperature from a servo
    python3 -m roz.tools pose              # present position of servos 1..16
    python3 -m roz.tools sensors           # head board ranges, IMU and flow, once a second
    python3 -m roz.tools led ID            # flash a servo's LED
"""

import argparse
import os
import time

from . import interface as bus
from .interface import BioloidInterface, BusError


def main():
    parser = argparse.ArgumentParser(prog='roz.tools')
    parser.add_argument('--port', default=os.getenv('ROZ_BUS_PORT', bus.DEFAULT_PORT))
    sub = parser.add_subparsers(dest='command', required=True)
    sub.add_parser('scan')
    voltage = sub.add_parser('voltage')
    voltage.add_argument('-s', '--servo-id', type=int, default=1)
    sub.add_parser('pose')
    sub.add_parser('sensors')
    led = sub.add_parser('led')
    led.add_argument('servo_id', type=int)
    args = parser.parse_args()

    interface = BioloidInterface(args.port)
    try:
        if args.command == 'scan':
            for dev_id, model in interface.scan_bus().items():
                print('{:3d}: model {}'.format(dev_id, model))
        elif args.command == 'voltage':
            data = interface.read_data(args.servo_id, bus.AX_PRESENT_VOLTAGE, 2)
            print('Servo {}: {:.1f} V, {} C'.format(args.servo_id, data[0] / 10.0, data[1]))
        elif args.command == 'pose':
            positions = []
            for servo_id in range(1, 17):
                try:
                    positions.append(interface.read_u16(servo_id, bus.AX_PRESENT_POSITION))
                except BusError as e:
                    positions.append(None)
                    print('servo {}: {}'.format(servo_id, e))
                time.sleep(0.002)
            print(positions)
        elif args.command == 'sensors':
            from .robot import Roz
            robot = Roz(interface=interface)
            while True:
                robot.sensor_manager.sensor_group.update()
                print(robot.sensor_manager.sensor_summary(), flush=True)
                time.sleep(1)
        elif args.command == 'led':
            interface.write_u8(args.servo_id, bus.AX_LED, 1)
            time.sleep(0.5)
            interface.write_u8(args.servo_id, bus.AX_LED, 0)
    except KeyboardInterrupt:
        pass
    finally:
        interface.close()


if __name__ == '__main__':
    main()
