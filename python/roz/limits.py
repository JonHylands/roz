"""Measured joint limits, from tools/calibrate_limits.py (Jon guides each joint by hand on the stand).

joint_limits.json (beside this file, in git) holds, in servo units:

    {"margin": 10,
     "joints": {"LF Coxa": {"stops": [lo, hi], "measured": "2026-12-22"}, ...},
     "interference": [{"joint": "Head Yaw", "blocker": "LF Coxa",
                       "points": [{"blocker": 600, "stops": [lo, hi]}, ...], "measured": ...}, ...]}

"joints" are each joint's own stops with every other joint at the standing pose. They replace the
estimates in Roz.JOINT_DEFINITIONS, `margin` inside each stop, so the IK clamps short of them.

"interference" is for limits that depend on where another limb is (the tail is more limited with
a rear leg swung back, the head with a front leg swung forward): the joint's stops measured with
the blocker held at a few positions, interpolated between them. For now they only warn (the IK
tests log a pose that would collide); nothing is clamped to them.

Not in the Smalltalk, which used the estimates.
"""

import json
import os

LIMITS_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'joint_limits.json')
DEFAULT_MARGIN = 10   # servo units (about 3 degrees) inside a measured stop


def interpolate(points, x):
    """Stops (lo, hi) at blocker position x, linear between the measured points, held flat past
    the ends. points: [(blocker position, (lo, hi)), ...]."""
    points = sorted(points)
    if x <= points[0][0]:
        return points[0][1]
    if x >= points[-1][0]:
        return points[-1][1]
    for (x0, (lo0, hi0)), (x1, (lo1, hi1)) in zip(points, points[1:]):
        if x0 <= x <= x1:
            t = 0.0 if x1 == x0 else (x - x0) / (x1 - x0)
            return lo0 + (lo1 - lo0) * t, hi0 + (hi1 - hi0) * t
    return points[-1][1]


class JointLimits:

    def __init__(self, data):
        self.data = data
        self.margin = data.get('margin', DEFAULT_MARGIN)
        self.stops = {name: tuple(entry['stops']) for name, entry in data.get('joints', {}).items()
                      if entry.get('stops')}
        self.tables = [table for table in data.get('interference', []) if table.get('points')]

    @classmethod
    def load(cls, path=LIMITS_FILE):
        """The limits in path, or None if there's no such file."""
        if not path or not os.path.exists(path):
            return None
        with open(path) as f:
            return cls(json.load(f))

    def apply(self, joints):
        """Set each measured joint's min and max, margin inside its stops. Returns the names set."""
        applied = []
        for name, (lo, hi) in self.stops.items():
            joint = joints.get(name)
            if joint is None or hi - lo <= 2 * self.margin:
                continue
            joint.min, joint.max = lo + self.margin, hi - self.margin
            applied.append(name)
        return applied

    def interference_range(self, table, blocker_position):
        """(lo, hi) for the table's joint with its blocker at blocker_position, margin inside."""
        points = [(p['blocker'], tuple(p['stops'])) for p in table['points']]
        lo, hi = interpolate(points, blocker_position)
        return lo + self.margin, hi - self.margin

    def collisions(self, positions):
        """Each joint whose position is outside its interference range, given where its blockers
        are. positions: {joint name: servo position}. Returns [(joint, blocker, position, (lo, hi))]."""
        found = []
        for table in self.tables:
            joint, blocker = table['joint'], table['blocker']
            if joint not in positions or blocker not in positions:
                continue
            lo, hi = self.interference_range(table, positions[blocker])
            if not lo <= positions[joint] <= hi:
                found.append((joint, blocker, positions[joint], (round(lo), round(hi))))
        return found
