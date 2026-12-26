"""Measured joint limits, from tools/calibrate_limits.py (Jon guides each joint by hand on the stand).

joint_limits.json (beside this file, in git) holds, in servo units:

    {"margin": 10,
     "joints": {"LF Coxa": {"stops": [lo, hi], "measured": "2026-12-22"}, ...},
     "interference": [{"joint": "Head Yaw", "blockers": ["Head Pitch", "LF Coxa"],
                       "points": [{"at": {"Head Pitch": 400, "LF Coxa": 600}, "stops": [lo, hi]}, ...],
                       "measured": ...}, ...]}

"joints" are each joint's own stops with every other joint at the standing pose. They replace the
estimates in Roz.JOINT_DEFINITIONS, `margin` inside each stop, so the IK clamps short of them.

"interference" is for limits that depend on where other limbs are (the tail is more limited with
a rear leg swung back; the head's yaw depends on its pitch and on the front leg on that side: Jon):
the joint's stops measured with its blockers held on a grid of positions (everything else limp, so
moved out of the way), interpolated between them. The head's left and right stops each come from
the table for that side's leg; a joint's range is the overlap of its tables. For now they only warn (the IK
tests log a pose that would collide); nothing is clamped to them.

Not in the Smalltalk, which used the estimates.
"""

import json
import os

LIMITS_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'joint_limits.json')
DEFAULT_MARGIN = 10   # servo units (about 3 degrees) inside a measured stop


def interpolate(points, at, axes=None):
    """Stops (lo, hi) at blocker positions `at` (a tuple, one per blocker), multilinear between
    the measured grid points and held flat past its edges. points: {positions tuple: (lo, hi)}.
    Where the grid has a hole around `at`, the nearest measured point's stops. axes: each
    blocker's sorted grid values, if already worked out (they're the same for every call)."""
    if axes is None:
        axes = grid_axes(points, len(at))
    brackets = []   # per blocker: (lower grid value, upper grid value, weight of the upper)
    for values, x in zip(axes, at):
        if x <= values[0]:
            brackets.append((values[0], values[0], 0.0))
        elif x >= values[-1]:
            brackets.append((values[-1], values[-1], 0.0))
        else:
            upper = next(i for i, v in enumerate(values) if v >= x)
            x0, x1 = values[upper - 1], values[upper]
            brackets.append((x0, x1, (x - x0) / (x1 - x0)))
    lo = hi = 0.0
    for corner in range(2 ** len(at)):
        key, weight = [], 1.0
        for i, (x0, x1, t) in enumerate(brackets):
            if corner >> i & 1:
                key.append(x1)
                weight *= t
            else:
                key.append(x0)
                weight *= 1 - t
        if weight == 0:
            continue
        stops = points.get(tuple(key))
        if stops is None:   # a hole in the grid: the nearest point
            spans = [(v[-1] - v[0]) or 1 for v in axes]
            nearest = min(points, key=lambda k: sum(((a - b) / span) ** 2 for a, b, span in zip(k, at, spans)))
            return points[nearest]
        lo += stops[0] * weight
        hi += stops[1] * weight
    return lo, hi


def grid_axes(points, count):
    return [sorted({key[i] for key in points}) for i in range(count)]


class JointLimits:

    def __init__(self, data):
        self.data = data
        self.margin = data.get('margin', DEFAULT_MARGIN)
        # inside each interference range: the margin, unless a caller wants more there (the dance:
        # its moves are fast, so it keeps further from where a limb met another).
        self.table_margin = data.get('table_margin', self.margin)
        self.stops = {name: tuple(entry['stops']) for name, entry in data.get('joints', {}).items()
                      if entry.get('stops')}
        self.tables = [table for table in data.get('interference', []) if table.get('points')]
        self._grids = {}   # id(table): (points, axes), built once: the searches ask thousands of times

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

    def interference_range(self, table, positions):
        """(lo, hi) for the table's joint with its blockers where `positions` has them, table_margin
        inside."""
        blockers = table['blockers']
        grid = self._grids.get(id(table))
        if grid is None:
            points = {tuple(p['at'][b] for b in blockers): tuple(p['stops']) for p in table['points']}
            grid = self._grids[id(table)] = (points, grid_axes(points, len(blockers)))
        lo, hi = interpolate(grid[0], tuple(positions[b] for b in blockers), grid[1])
        return lo + self.table_margin, hi - self.table_margin

    def collisions(self, positions):
        """Each joint whose position is outside an interference range, given where that table's
        blockers are. positions: {joint name: servo position}.
        Returns [(joint, blockers joined with '+', position, (lo, hi))]."""
        found = []
        for table in self.tables:
            joint, blockers = table['joint'], table['blockers']
            if joint not in positions or any(b not in positions for b in blockers):
                continue
            lo, hi = self.interference_range(table, positions)
            if not lo <= positions[joint] <= hi:
                found.append((joint, '+'.join(blockers), positions[joint], (round(lo), round(hi))))
        return found
