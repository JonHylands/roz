"""Bench tools.

    python3 -m roz.tools scan              # list devices on the bus
    python3 -m roz.tools voltage [-s ID]   # bus voltage and temperature from a servo
    python3 -m roz.tools pose              # present position of servos 1..16
    python3 -m roz.tools sensors           # head board ranges, IMU and flow, once a second
    python3 -m roz.tools led ID            # flash a servo's LED
    python3 -m roz.tools syncread [--soak S]   # check the USB2AX's Sync Read against single reads (task 15)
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
    syncread = sub.add_parser('syncread')
    syncread.add_argument('--soak', type=float, default=0, help='then read for this many seconds, counting errors')
    syncread.add_argument('--missing', type=int, default=20, help='an id with no servo, to see what it reads')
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
        elif args.command == 'syncread':
            check_sync_read(interface, args.missing, args.soak)
        elif args.command == 'led':
            interface.write_u8(args.servo_id, bus.AX_LED, 1)
            time.sleep(0.5)
            interface.write_u8(args.servo_id, bus.AX_LED, 0)
    except KeyboardInterrupt:
        pass
    finally:
        interface.close()


def check_sync_read(interface, missing_id, soak_s):
    """Task 15's bench check, reading only (nothing moves): Sync Read against single reads of
    the same registers, the time each takes, a missing servo, then an optional soak."""
    import struct
    ids = list(range(1, 17))
    # Present position, speed and load (36-41): what a cycle would want.
    address, length = bus.AX_PRESENT_POSITION, 6

    def singles():
        out = []
        for servo_id in ids:
            try:
                out.append(interface.read_data(servo_id, address, length))
            except BusError:
                out.append(None)
        return out

    def show(blocks):
        return [None if b is None else struct.unpack('<HHH', b) for b in blocks]

    single, synced = singles(), interface.sync_read(ids, address, length)
    print('single reads (position, speed, load):', show(single))
    print('sync read    (position, speed, load):', show(synced))
    differ = [i for i, a, b in zip(ids, show(single), show(synced))
              if a is None or b is None or abs(a[0] - b[0]) > 1 or a[1] != b[1]]
    print('differ by more than a unit of position (or in speed):', differ or 'none')

    for name, read in (('16 single reads', singles), ('one sync read', lambda: interface.sync_read(ids, address, length))):
        start = time.monotonic()
        for _ in range(50):
            read()
        print('{}: {:.2f} ms'.format(name, (time.monotonic() - start) / 50 * 1000))

    with_missing = ids[:3] + [missing_id] + ids[3:6]
    start = time.monotonic()
    blocks = interface.sync_read(with_missing, address, length)
    print('with id {} (no servo) among them: {} in {:.2f} ms'.format(
        missing_id, show(blocks), (time.monotonic() - start) * 1000))

    if soak_s:
        reads = errors = nones = 0
        end = time.monotonic() + soak_s
        while time.monotonic() < end:
            try:
                nones += interface.sync_read(ids, address, length).count(None)
            except BusError as e:
                errors += 1
                if errors <= 5:
                    print('soak error:', e)
            reads += 1
        print('soak: {} reads in {:g} s, {} errors, {} missing servo blocks'.format(reads, soak_s, errors, nones))


if __name__ == '__main__':
    main()
