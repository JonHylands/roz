"""Bench: the range sensors' regions of interest (head firmware 5; task 4, roz/roi.py). Stop Roz
first (`sudo systemctl stop roz`). On the way out the ROIs go back to what they were (--keep leaves
them); the head also starts with the whole array each time it powers up.

The card test, to find which half of the array looks down. Aim the front sensor at something far
(a wall 1 m or so away), hold a card about 200 mm in front of it, below the beam, and slide it
slowly up:

    python3 tools/range_roi.py --compare top bottom

Each line shows each ROI's reading in turn. The half that sees the card first (its reading drops
to the card's distance while the other still sees the wall) looks down. Mask that one off: set
Roz.RANGE_ROI to the other, e.g. {'Front': 'top'}. If both see the card at the same height, the
sensor is turned on its side: try `--compare left right` with the card coming in from the side,
and slide it up again to be sure.

Checking a ROI's readings are steady (a smaller ROI gets less light; the timing budget is 15 ms):

    python3 tools/range_roi.py --watch top      # against a target at a fixed distance
    python3 tools/range_roi.py --watch full     # the same, for comparison

ROIs: full, top, bottom, left, right (halves of the SPAD table, not where they look), or
WIDTHxHEIGHT@CENTRE, e.g. 16x8@195. --sensor picks another sensor (FrontLeft, FrontRight, Left,
Right).
"""
import argparse
import os
import statistics
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from roz import roi  # noqa: E402
from roz.interface import BioloidInterface, BusError  # noqa: E402
from roz.sensors import HEAD_BOARD_ID, RangeSensor  # noqa: E402

SETTLE_S = 0.2    # after a change: the head sets it within 50 ms, then a 20 ms measurement, then its 50 ms read
DWELL_S = 0.4     # readings taken per ROI per round in --compare
READ_S = 0.02


def read_range(bus, sensor):
    """mm, or None for "nothing there"."""
    data = bus.read_data(HEAD_BOARD_ID, RangeSensor.ADDRESSES[sensor], 2)
    value = data[0] | (data[1] << 8)
    return None if value in (RangeSensor.NO_TARGET, 0) else value


def set_roi(bus, sensor, value):
    roi.write(bus, HEAD_BOARD_ID, sensor, value)
    time.sleep(SETTLE_S)
    now = roi.read_all(bus, HEAD_BOARD_ID)[sensor]
    if now != value:
        raise SystemExit('the head did not take {} for {}: it has {}'.format(
            roi.describe(*value), sensor, roi.describe(*now)))


def sample(bus, sensor, seconds):
    """Readings over seconds: (distances, count of "nothing there", failed reads)."""
    values, none, failed = [], 0, 0
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        try:
            v = read_range(bus, sensor)
        except BusError:
            failed += 1
        else:
            if v is None:
                none += 1
            else:
                values.append(v)
        time.sleep(READ_S)
    return values, none, failed


def summary(values, none, failed):
    n = len(values) + none
    if not values:
        text = '  none' if n else '   ---'
    else:
        text = '{:6.0f}'.format(statistics.median(values))
    if none and values:
        text += ' ({}/{} none)'.format(none, n)
    if failed:
        text += ' [{} failed]'.format(failed)
    return text


def compare(bus, sensor, rois, rounds):
    names = [roi.describe(*r) for r in rois]
    print('{}: median mm per ROI, {:.1f} s each; Ctrl-C to stop'.format(sensor, DWELL_S))
    print('    t  ' + ''.join('{:>24}'.format(n) for n in names))
    t0 = time.monotonic()
    done = 0
    while rounds is None or done < rounds:
        cells = []
        for value in rois:
            set_roi(bus, sensor, value)
            cells.append(summary(*sample(bus, sensor, DWELL_S)))
        print('{:5.1f}  '.format(time.monotonic() - t0) + ''.join('{:>24}'.format(c) for c in cells), flush=True)
        done += 1


def watch(bus, sensor, value, rounds):
    set_roi(bus, sensor, value)
    print('{} at {}: each second, readings in mm; Ctrl-C to stop'.format(sensor, roi.describe(*value)))
    print('    t     n  median    min    max     sd  none')
    t0 = time.monotonic()
    done = 0
    while rounds is None or done < rounds:
        values, none, failed = sample(bus, sensor, 1.0)
        t = time.monotonic() - t0
        if values:
            sd = statistics.pstdev(values)
            print('{:5.1f} {:5d}  {:6.0f} {:6d} {:6d} {:6.1f}  {:4d}{}'.format(
                t, len(values), statistics.median(values), min(values), max(values), sd, none,
                '  [{} failed]'.format(failed) if failed else ''), flush=True)
        else:
            print('{:5.1f} {:5d}  nothing there ({} reads){}'.format(
                t, 0, none, '  [{} failed]'.format(failed) if failed else ''), flush=True)
        done += 1


def parse_roi(text):
    try:
        return roi.parse(text)
    except ValueError as e:
        raise argparse.ArgumentTypeError(str(e))


def main(argv=None, bus=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument('--compare', nargs='+', type=parse_roi, metavar='ROI', help='take turns between these')
    mode.add_argument('--watch', type=parse_roi, metavar='ROI', help='hold this one')
    p.add_argument('--sensor', default='Front', choices=roi.SENSORS)
    p.add_argument('--rounds', type=int, help='stop after this many lines (default: until Ctrl-C)')
    p.add_argument('--keep', action='store_true', help='leave the last ROI on the head')
    a = p.parse_args(argv)

    own_bus = bus is None
    if own_bus:
        bus = BioloidInterface()
    try:
        version = bus.read_u8(HEAD_BOARD_ID, 2)
        if version < roi.MIN_HEAD_VERSION:
            raise SystemExit('head firmware {} has no ROI registers (needs {}): flash head/main.py and '
                             'head/vl53l1x.py'.format(version, roi.MIN_HEAD_VERSION))
        before = roi.read_all(bus, HEAD_BOARD_ID)
        print('head firmware {}; ROIs now: {}'.format(
            version, ', '.join('{} {}'.format(n, roi.describe(*v)) for n, v in before.items())))
        try:
            if a.compare:
                compare(bus, a.sensor, a.compare, a.rounds)
            else:
                watch(bus, a.sensor, a.watch, a.rounds)
        except KeyboardInterrupt:
            print()
        finally:
            if not a.keep:
                roi.write(bus, HEAD_BOARD_ID, a.sensor, before[a.sensor])
                print('{} back to {}'.format(a.sensor, roi.describe(*before[a.sensor])))
            else:
                print('{} left at {} (the head keeps it until it powers down)'.format(
                    a.sensor, roi.describe(*roi.read_all(bus, HEAD_BOARD_ID)[a.sensor])))
    finally:
        if own_bus:
            bus.close()


if __name__ == '__main__':
    main()
