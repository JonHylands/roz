"""Small support classes and Squeak-compatible numeric helpers."""

import math
import time
from collections import deque


def st_round(x):
    """Squeak's Number>>rounded: round half away from zero (Python's round() is banker's)."""
    return int(math.floor(abs(x) + 0.5)) * (1 if x >= 0 else -1)


def round_to(x, quantum):
    """Squeak's Number>>roundTo:."""
    return st_round(x / quantum) * quantum


def heading_difference(a, b):
    """a - b for headings in degrees, wrapped into [-180, 180): 359 - 1 is -2, not 358."""
    return (a - b + 180) % 360 - 180


def mean_heading(headings):
    """Average of headings in degrees, as unit vectors, in [0, 360): 359 and 1 average to 0, not 180."""
    x = sum(math.cos(math.radians(h)) for h in headings)
    y = sum(math.sin(math.radians(h)) for h in headings)
    return math.degrees(math.atan2(y, x)) % 360


def clamp(x, low, high):
    return max(low, min(high, x))


def millis():
    return int(time.monotonic() * 1000)


class Point:
    """2D point, as in Squeak's x@y."""

    __slots__ = ('x', 'y')

    def __init__(self, x=0.0, y=0.0):
        self.x = x
        self.y = y

    @classmethod
    def polar(cls, r, degrees):
        """Squeak's Point r:degrees: (0 degrees is +x, counter-clockwise positive)."""
        radians = math.radians(degrees)
        return cls(r * math.cos(radians), r * math.sin(radians))

    def __add__(self, other):
        return Point(self.x + other.x, self.y + other.y)

    def __eq__(self, other):
        return isinstance(other, Point) and self.x == other.x and self.y == other.y

    def dist(self, other):
        return math.hypot(other.x - self.x, other.y - self.y)

    def bearing_to(self, other):
        """Squeak's Point>>bearingToPoint:, an integer in degrees.

        0 is towards -y, 90 towards +x, 180 towards +y. Callers in the navigators
        subtract 90 (mod 360) to get a heading in the same frame as Point.polar().
        """
        dx = other.x - self.x
        dy = other.y - self.y
        if abs(dx) < 0.001:
            return 180 if dy > 0 else 0
        base = 90 if dx >= 0 else 270
        return st_round(base - (-math.degrees(math.atan(dy / dx))))

    def __repr__(self):
        return 'Point({:.2f}, {:.2f})'.format(self.x, self.y)


class Point3D:
    __slots__ = ('x', 'y', 'z', 'r')

    def __init__(self, x=0.0, y=0.0, z=0.0, r=0.0):
        self.x = x
        self.y = y
        self.z = z
        self.r = r

    def __repr__(self):
        return 'Point3D({}, {}, {}, {})'.format(self.x, self.y, self.z, self.r)


class Metro:
    """Fires check() at most once every interval_ms."""

    def __init__(self, interval_ms):
        self.interval = interval_ms
        self.previous = millis()

    def check(self):
        now = millis()
        if now - self.previous >= self.interval:
            self.previous = now
            return True
        return False

    def reset(self):
        self.previous = millis()


class RingBuffer:
    """Fixed-size history that drops the oldest entry when full."""

    def __init__(self, size):
        self._data = deque(maxlen=size)

    def add(self, value):
        self._data.append(value)

    def average(self):
        return sum(self._data) / len(self._data)

    def is_empty(self):
        return not self._data

    def __len__(self):
        return len(self._data)

    def __iter__(self):
        return iter(self._data)


class Orientation:
    def __init__(self):
        self.roll = 0
        self.pitch = 0
        self.yaw = 0
        self.side_offset = 0
        self.forward_offset = 0
        self.height_offset = 0

    def __repr__(self):
        return 'Orientation(roll={}, pitch={}, yaw={}, forward={}, side={}, height={})'.format(
            self.roll, self.pitch, self.yaw, self.forward_offset, self.side_offset, self.height_offset)


class Motion:
    def __init__(self):
        self.forward_speed = 0
        self.side_speed = 0
        self.rotation_speed = 0

    def is_moving(self):
        return abs(self.forward_speed) > 5 or abs(self.side_speed) > 5 or abs(self.rotation_speed) > 0.05

    def __repr__(self):
        return 'Motion(forward={}, side={}, rotation={})'.format(
            self.forward_speed, self.side_speed, self.rotation_speed)


class IKSolution:
    def __init__(self, **joints):
        self.coxa = joints.get('coxa')
        self.femur = joints.get('femur')
        self.tibia = joints.get('tibia')

    def __repr__(self):
        return 'IKSolution(coxa={}, femur={}, tibia={})'.format(self.coxa, self.femur, self.tibia)


def s_curve_factors(cycle_count):
    """Slow-in/slow-out weights for a pose transition.

    Returns cycle_count + 1 weights summing to 1. The first and last are 0,
    so callers use either [1:] or [:-1].
    """
    end = math.pi * 2
    curve = [(1.0 - math.cos(i * end / cycle_count)) / 2.0 for i in range(cycle_count + 1)]
    total = sum(curve)
    return [each / total for each in curve]
