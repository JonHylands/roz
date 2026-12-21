"""The 270 degree range scan, standing still (used by the escape, task 8).

From the old rPi Python's TestNavigator (rPiZeroCode/roz.py, the code behind the "Roz LIDAR Scan"
video), with the Smalltalk LidarScanNavigator's prepare step, which never got its scan:

1. Prepare: shift the body 75 mm forward (forward_offset to -75, 3 per cycle), so the head is out
   ahead of the front legs and the side sensors don't see them, while turning the head to one end
   of the sweep (7 servo units per cycle; the old Python jumped there in one cycle).
2. Sweep the head yaw 511 +- 153 (+-45 degrees), 2 units (0.6 degrees) per 20 ms cycle, about 3 s.
   Each cycle records the left, front and right readings: three sensors 90 degrees apart, each
   swept through 90 degrees, cover -135 to +135. The IMU is in the head, so each reading's
   direction comes from the IMU yaw against the heading taken before the sweep (head centred);
   the scan summary says whether the IMU turned the way the servo goals said (RobotHead.YAW_SIGN). The old Python read the 5-reading running average
   while the head moved, which smears each reading over about 3 degrees; this reads the raw value.
3. Restore: head back to centre and the body back over its feet.

Then `choose` picks where to go: the old Python's "largest run of readings at the 1000 mm cap",
with these differences (suspected bugs in the old code, flagged here rather than ported):
- It returns the true scan angle (-135..+135) for turning the body. The old code mapped the run's
  middle onto head servo 306..716 (about +-60 degrees of head yaw, to point the head at it) and
  returned that in servo degrees (150 = ahead), not centre-relative as its comment said.
- A run of one reading gets its own start. The old grouping only set a run's start at its second
  reading, so a single open reading took in the readings before it.
- A run must be wide enough for the body to fit through at the cap distance.
- Readings within 50 mm under the cap count as open, and one or two closed readings don't end a
  run: a wall at about the cap distance otherwise splits a gap into slivers with its noise.
"""

import math

from .log import log
from .support import heading_difference


class Scanner:
    SHIFT = -75             # forward_offset during the scan (the body goes forward)
    SHIFT_STEP = 3
    HALF_SWEEP = 153        # servo units: 45 degrees
    TURN_STEP = 7           # units per cycle getting to the start and back to centre
    SWEEP_STEP = 2          # units per cycle during the sweep
    MAX_RANGE = 1000        # mm: the old Python's cap: readings this far are open
    OPEN_SLACK = 50         # mm: readings this close under the cap count as open too, so a wall at about
                            # the cap distance doesn't break a gap into slivers with its noise
    MAX_BREAK = 2           # closed readings in a row that don't end a run (noise dropouts)
    BODY_HALF_WIDTH = 180   # mm: half Roz's width (~130) plus a margin
    SENSORS = (('left_range', -90), ('front_range', 0), ('right_range', 90))
    FLANK_FROM = 100        # degrees: readings at least this far round look back along a flank
    FLANK_NEAR = 350        # mm: something nearer than this there is beside the body (a leg's reach)

    def __init__(self, robot):
        self.robot = robot
        head = robot.head
        self.start = head.YAW_CENTRE - self.HALF_SWEEP
        self.end = head.YAW_CENTRE + self.HALF_SWEEP
        self.phase = 'prepare'
        self.samples = []          # (angle from start_heading, range mm), angle positive = right
        self.last_written = None   # the head goal the robot last wrote: what the sensors just saw
        self.finished = False
        # The IMU is in the head, so its yaw follows the head: take the body's heading now, with the
        # head centred, and measure each reading's direction from the IMU during the sweep. That needs
        # neither the head yaw servo's sign nor its lag; the servo goal is the fallback.
        self.start_heading = robot.heading
        self.imu_sweep = []        # (commanded head yaw, IMU yaw from start_heading), to check the sign
        self.yaw_goals = None      # (lowest, highest) Head Yaw goal written over the scan
        self.yaw_reached = None    # (lowest, highest) present position it read (Roz.axis_servos)

    @property
    def state_name(self):
        return {'prepare': 'Scan Prep', 'sweep': 'Scan', 'restore': 'Scan Done'}.get(self.phase, 'Scan Done')

    def update(self):
        """Call once per navigator cycle (after the robot's update). Returns True when finished."""
        robot, head, o = self.robot, self.robot.head, self.robot.orientation
        robot.stop()
        self._track_head_yaw()
        if self.phase == 'prepare':
            o.forward_offset = max(self.SHIFT, o.forward_offset - self.SHIFT_STEP)
            head.yaw_position = max(self.start, head.yaw_position - self.TURN_STEP)
            if o.forward_offset == self.SHIFT and head.yaw_position == self.start:
                self.phase = 'sweep'
                self.last_written = None
        elif self.phase == 'sweep':
            # This cycle's readings were taken before the robot wrote this cycle's goal, so they belong
            # to the goal it wrote last cycle (one cycle of lag; a real servo and sensor add a little).
            if self.last_written is not None:
                sm = robot.sensor_manager
                commanded = head.yaw_degrees(self.last_written)
                yaw = sm.imu.yaw
                if yaw is not None and self.start_heading != -10000:
                    looking = heading_difference(yaw, self.start_heading)
                    self.imu_sweep.append((commanded, looking))
                else:
                    looking = commanded
                for name, angle in self.SENSORS:
                    raw = getattr(sm, name).raw
                    if raw is not None:
                        self.samples.append((angle + looking, raw))
            self.last_written = head.joint_named('Head Yaw').servo.desired_position
            if self.last_written >= self.end:
                self.phase = 'restore'
            else:
                head.yaw_position = min(self.end, head.yaw_position + self.SWEEP_STEP)
        elif self.phase == 'restore':
            o.forward_offset = min(0, o.forward_offset + self.SHIFT_STEP)
            c = head.YAW_CENTRE
            head.yaw_position = max(c, head.yaw_position - self.TURN_STEP) if head.yaw_position > c else \
                min(c, head.yaw_position + self.TURN_STEP)
            if o.forward_offset == 0 and head.yaw_position == c:
                self.finished = True
        return self.finished

    def _track_head_yaw(self):
        """How far the Head Yaw servo got, against its goals: a chair leg beside the head stops it
        short on that side (Jon, 2026-12-20). The present position is last cycle's read."""
        servo = self.robot.head.joint_named('Head Yaw').servo
        goal = servo.desired_position
        if goal is not None:
            g = self.yaw_goals
            self.yaw_goals = (goal, goal) if g is None else (min(g[0], goal), max(g[1], goal))
        axis = getattr(self.robot, 'axis_servos', None) or {}
        reading = axis.get(servo.id)
        if reading is not None:
            p, r = reading[0], self.yaw_reached
            self.yaw_reached = (p, p) if r is None else (min(r[0], p), max(r[1], p))

    def gaps(self):
        """Runs of open readings, in angle order: (first angle, last angle) pairs. Up to MAX_BREAK
        closed readings in a row don't end a run."""
        samples = sorted(self.samples)
        runs, start, prev, closed = [], None, None, 0
        for angle, rng in samples:
            if rng >= self.MAX_RANGE - self.OPEN_SLACK:
                if start is None:
                    start = angle
                prev, closed = angle, 0
            elif start is not None:
                closed += 1
                if closed > self.MAX_BREAK:
                    runs.append((start, prev))
                    start, closed = None, 0
        if start is not None:
            runs.append((start, prev))
        return runs

    def needed_width(self):
        """Degrees of open readings the body needs to fit through at MAX_RANGE."""
        return 2 * math.degrees(math.atan(self.BODY_HALF_WIDTH / self.MAX_RANGE))

    def choose(self, avoid_ahead=0, boxed_in=400, avoid=(), avoid_width=40):
        """Where to turn: (angle, why). The widest gap the body fits through, outside +-avoid_ahead
        degrees if there is one; if none fits, the most open direction; if everything is close, 180.
        avoid: angles (from start_heading) turned to before at this trap, when it didn't help: not
        within avoid_width of them either, unless there is nowhere else to go."""
        excluded = [(c - avoid_width, c + avoid_width) for c in avoid]
        if excluded:
            angle, why = self._choose(avoid_ahead, boxed_in, excluded)
            if angle is not None:
                return angle, why
            angle, why = self._choose(avoid_ahead, boxed_in, [])
            return angle, why + '; nowhere else: the way it went before'
        return self._choose(avoid_ahead, boxed_in, [])

    def _choose(self, avoid_ahead, boxed_in, excluded):
        """choose(), with excluded as (from, to) angle ranges; with any, None instead of 180."""
        need = self.needed_width()
        if avoid_ahead:
            excluded = excluded + [(-avoid_ahead, avoid_ahead)]
        gaps = self.gaps()
        for lo, hi in excluded:
            # Only the parts of each gap outside lo..hi.
            parts = []
            for a, b in gaps:
                if a < lo:
                    parts.append((a, min(b, lo)))
                if b > hi:
                    parts.append((max(a, hi), b))
            gaps = parts
        fits = [(b - a, (a + b) / 2) for a, b in gaps if b - a >= need]
        best = max(fits, default=None)
        if best is not None:
            return round(best[1]), 'gap {:.0f} degrees wide'.format(best[0])
        if not self.samples:
            return 180, 'no readings'
        # No gap fits: the direction with the longest readings over a body-width window. The window
        # slides along the sorted readings with a running sum. (It used to gather each reading's window
        # afresh, 459 x 459 steps: 406 and 429 ms in one 20 ms cycle on the Pi, 2026-12-16 and 12-20,
        # the two escape scans where no gap fit.) The ranges are whole mm, so the sums are exact.
        samples = sorted(self.samples)
        half = need / 2
        best_angle, best_mean = None, -1
        lo = hi = 0          # the window: samples[lo:hi]
        total = 0
        for angle, _ in samples:
            while hi < len(samples) and samples[hi][0] - angle <= half:
                total += samples[hi][1]
                hi += 1
            while angle - samples[lo][0] > half:
                total -= samples[lo][1]
                lo += 1
            mean = total / (hi - lo)
            if mean > best_mean and not any(a < angle < b for a, b in excluded):
                best_angle, best_mean = angle, mean
        if best_angle is None or best_mean < boxed_in:
            if len(excluded) > (1 if avoid_ahead else 0):
                return None, None          # the caller tries again without the turns to avoid
            return 180, 'boxed in (best {:.0f} mm)'.format(best_mean)
        return round(best_angle), 'no gap fits; most open, {:.0f} mm'.format(best_mean)

    def clear_ahead(self, half_angle=30):
        """Is everything within half_angle of straight on open (at the cap)? Then what stopped Roz isn't
        in front of it: it's beside or under it."""
        ahead = [r for a, r in self.samples if abs(a) <= half_angle]
        return bool(ahead) and min(ahead) >= self.MAX_RANGE - self.OPEN_SLACK

    def flanks(self):
        """The nearest reading looking back along each flank (|angle| >= FLANK_FROM), in mm:
        {'left': ..., 'right': ...}; MAX_RANGE where there was nothing."""
        out = {'left': self.MAX_RANGE, 'right': self.MAX_RANGE}
        for angle, rng in self.samples:
            if abs(angle) >= self.FLANK_FROM:
                side = 'left' if angle < 0 else 'right'
                out[side] = min(out[side], min(rng, self.MAX_RANGE))
        return out

    def head_sign_check(self):
        """How far the IMU (in the head) turned over the sweep, against what the servo goals said:
        (commanded degrees, measured degrees). Opposite signs mean RobotHead.YAW_SIGN is wrong."""
        if len(self.imu_sweep) < 2:
            return None
        (c0, m0), (c1, m1) = self.imu_sweep[0], self.imu_sweep[-1]
        return c1 - c0, m1 - m0

    def summary(self):
        gaps = ', '.join('{:+.0f}..{:+.0f}'.format(a, b) for a, b in self.gaps()) or 'none'
        text = '{} readings over {:+.0f}..{:+.0f}; open (>= {} mm): {}'.format(
            len(self.samples), min((a for a, _ in self.samples), default=0),
            max((a for a, _ in self.samples), default=0), self.MAX_RANGE, gaps)
        if self.yaw_reached is not None and self.yaw_goals is not None:
            text += '; head yaw servo reached {}..{} for goals {}..{}'.format(
                self.yaw_reached[0], self.yaw_reached[1], self.yaw_goals[0], self.yaw_goals[1])
        check = self.head_sign_check()
        if check is not None:
            text += '; head turned {:+.0f} by the IMU for {:+.0f} commanded{}'.format(
                check[1], check[0], ' (YAW_SIGN looks reversed)' if check[0] * check[1] < 0 else '')
        return text
