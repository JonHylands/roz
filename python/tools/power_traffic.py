"""Bench: read the power board (132) every 20 ms cycle among a mission's bus traffic, and report its
reply times, failures and its own bus counts (firmware 2: reads answered, bad checksums).

Each cycle: the head's sensor read, a SYNC_WRITE of all 16 servos (each to its own present
position, read once at the start, so nothing moves even with torque on), one servo's voltage read,
then the power board's status read (power source and button, 29-31). Stop Roz first
(`sudo systemctl stop roz`).

    python3 tools/power_traffic.py            # 60 s
    python3 tools/power_traffic.py --seconds 600
"""
import argparse
import os
import struct
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from roz.interface import AX_PRESENT_POSITION, BioloidInterface, BusError  # noqa: E402

POWER, HEAD = 132, 131


class Servo:
    def __init__(self, servo_id, position):
        self.id, self.desired_position = servo_id, position


def counts(bus):
    """(reads answered, bad checksums) from the board, or None before firmware 2."""
    if bus.read_u8(POWER, 2) < 2:
        return None
    data = bus.read_data(POWER, 35, 2)
    return data[0], data[1]


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--seconds', type=float, default=60)
    p.add_argument('--no-traffic', action='store_true', help='only the power board reads')
    a = p.parse_args()

    bus = BioloidInterface()
    print('power board firmware', bus.read_u8(POWER, 2))
    blocks = bus.sync_read(list(range(1, 17)), AX_PRESENT_POSITION, 2)
    if any(b is None for b in blocks):
        sys.exit('a servo did not answer: {}'.format(blocks))
    servos = [Servo(i, struct.unpack('<H', b)[0]) for i, b in zip(range(1, 17), blocks)]
    start_counts = counts(bus)

    times, fails, servo = [], [], 1
    t0 = time.monotonic()
    next_cycle = t0
    while time.monotonic() - t0 < a.seconds:
        if not a.no_traffic:
            try:
                bus.read_data(HEAD, 26, 26)
            except BusError:
                pass
            bus.sync_write_positions(servos)
            try:
                bus.read_data(servo, 42, 2)
            except BusError:
                pass
            servo = servo % 16 + 1
        sent = time.monotonic()
        try:
            bus.read_data(POWER, 29, 3)
            times.append((time.monotonic() - sent) * 1000)
        except BusError as e:
            fails.append((round(sent - t0, 2), str(e)))
        next_cycle += 0.02
        wait = next_cycle - time.monotonic()
        if wait > 0:
            time.sleep(wait)

    end_counts = counts(bus)
    times.sort()
    n = len(times)
    print('{} reads, {} failed; reply median {:.2f} ms, 99% {:.2f}, max {:.2f}'.format(
        n + len(fails), len(fails), times[n // 2], times[int(n * .99)], times[-1]) if n else 'no replies')
    if fails:
        print('failures (t, error):', fails[:20])
    if start_counts and end_counts:
        # +1: the read of the counts themselves
        answered = (end_counts[0] - start_counts[0]) % 256
        print('board: answered {} reads (mod 256; we made {} + 1), bad checksums seen: {}'.format(
            answered, (n + len(fails)) % 256, (end_counts[1] - start_counts[1]) % 256))
    bus.close()


if __name__ == '__main__':
    main()
