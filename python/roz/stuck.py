"""Stuck detection and the escape (work list task 8). Not in the Smalltalk.

Stuck means "commanding forward, not moving": Roz walks in place against something its sensors
miss, such as a table or chair leg in the gap between two range cones. `StuckDetector` watches for
it, and `Escape` takes over the navigator's driving to get clear.

Evidence, judged over the last few whole gait cycles (Jon: it takes the IMU, the ranges and the
optical flow together):

- The IMU gates the judgement: the gait must be stepping (pitch swinging each cycle) and Roz holding
  its heading, since turning changes every range and makes flow of its own. What pitch and roll do
  while pinned isn't known yet: the swings go in the log with each judgement, so logs of a blocked
  walk on the floor can show whether they separate stuck from walking. (On the stand, with the
  legs in the air, pitch still swung 6-8 degrees in two runs of 2026-12-15, so rocking alone
  doesn't prove the feet are loaded.)
- The front range votes. Walking forward by D, the front beam's reading drops by D for any flat
  surface (and about D for a post): if it is in range and stays put, stuck; if it drops, moving.
  Out of range, no vote. The diagonal beams don't vote: walking along a wall they stay put. Each
  reading is the longest one in its gait cycle, because the nose dips every cycle and the floor
  shows up for part of it at a distance that doesn't change as Roz walks (task 3).
- The optical flow votes. It uses the net flow over whole gait cycles, so the head bob cancels,
  and the length of the (x, y) vector, so the sensor's axes and signs don't matter. Its scale is
  learned as counts per mm of the gait's travel while the range shows Roz moving, so walking as
  usual reads 1 whatever the floor's slip, and walking in place reads 0. (Or set
  FLOW_MM_PER_COUNT once task 7 has measured the real scale; then it reads real / gait distance.) Before it is known, flow can still vote stuck
  when the net flow is close to zero. Flow is the only vote in open space. The head drops a flow
  read whose surface quality (SQUAL) is 25 or less, and its motion is lost: over a stretch with
  more than MAX_FLOW_REJECTS of its reads dropped the flow can't see the floor (the black rug of
  2026-12-20: SQUAL 9-25, every read dropped, 0 counts while Roz walked), so it doesn't vote, the
  scale isn't learned from it, and the escape's moves trust the gait. Fewer dropped, the counts are
  scaled up by the reads over those kept (`flow_trust`).

Stuck needs a stuck vote and no moving vote. Before the flow's scale is learned, walking, it votes
moving only at FLOW_WALKING_MOVING_COUNTS: pinned, Roz rocks forwards and back a few inches.

Two more watches catch what the gait-cycle judgement can't, because Roz is turning: `LoopWatch`, an
avoidance loop on the spot, and `VeerWatch`, a veer away from a side obstacle that doesn't turn.

The escape: stop, back up a step or two (blind: the rear look is still an experiment to do on the
stand), stand still and scan 270 degrees with the head (`scan.py`, from the old rPi Python's
LIDAR scan), turn to the middle of the widest gap the body fits through, optionally walk a short
detour, and hand back. Stuck again near the same place, it backs up further, won't head within
45 degrees of straight on, and walks a longer detour.
"""

import math

from .fsm import FiniteStateMachine, State
from .log import log
from .scan import Scanner
from . import fsm
from .support import heading_difference


def flow_counts(sm):
    """The head's running counts of flow reads and of those dropped for low SQUAL, as (reads,
    rejects), or None from a head older than firmware 2."""
    fq = getattr(sm, 'flow_quality', None)
    if fq is None or fq.reads is None:
        return None
    return fq.reads, fq.rejects


def flow_trust(start, end, max_rejects=None):
    """How far to trust the flow between two flow_counts(): the factor to scale its counts by for
    the reads dropped (reads over reads kept; 1 when nothing is known), or None when more than
    MAX_FLOW_REJECTS were dropped, or none were made: then it can't see the floor. The counts wrap
    at 256, about 12 s of reads."""
    if start is None or end is None:
        return 1.0
    reads = (end[0] - start[0]) % 256
    rejects = (end[1] - start[1]) % 256
    limit = StuckDetector.MAX_FLOW_REJECTS if max_rejects is None else max_rejects
    if reads == 0 or rejects > limit * reads:
        return None
    return reads / (reads - rejects)


def trusted_flow(first, last):
    """The net flow from first's start to last's end, scaled for dropped reads, and the dropped
    share as [rejects, reads] (None if unknown). The flow is None if it couldn't see the floor."""
    counts = StuckDetector._net_flow(first['flow'], last['end_flow'])
    start, end = first.get('fq'), last.get('end_fq')
    dropped = None if start is None or end is None else [(end[1] - start[1]) % 256, (end[0] - start[0]) % 256]
    if counts is None:
        return None, dropped
    factor = flow_trust(start, end)
    return (None if factor is None else counts * factor), dropped


class StuckDetector:
    WINDOW = 3               # gait cycles judged together (2.4 s for Amble)
    MIN_TRAVEL = 200         # mm the gait must have walked over the window to judge at all
    MAX_TURN = 10            # degrees of heading change over the window, beyond which nothing compares
    MIN_ROCK = 2             # degrees of pitch swing per gait cycle: below this the gait isn't really stepping
    # mm: readings beyond this are "nothing there". Since the head's range-status firmware (2026-12-19)
    # an invalid reading comes as no target (1300), so a reading up to here is real. (It was 1150: in
    # the floor run of 2026-12-20 09:15 Roz walked in place at a chair leg for 29 s with the front
    # steady at 1140-1195, and the range never voted.)
    IN_RANGE = 1250
    STUCK_PROGRESS = 0.25    # progress (range or flow travel / gait travel) below this: stuck
    MOVING_PROGRESS = 0.5    # above this: moving
    FLOW_STILL_COUNTS = 15   # before the flow scale is known: net counts over the window this small mean still,
    FLOW_MOVING_COUNTS = 100  # and this many mean moving (guesses: a PMW3901 ~95 mm up gives a few counts per mm)
    # Walking, the flow says "moving" (and so overrules the range's "stuck") only at this many, learned
    # scale or not: a scale learned wrong must not veto. (Floor run 2026-12-20 09:15: the scale learned
    # 0.2-0.3 counts per mm, a tenth of the 12-19 floor's, from windows where something slid into the
    # front cone; pinned at a table leg and a chair leg, 50-150 counts a window then read as moving,
    # and vetoed the range's stuck for 13-29 s.) Before that, the scale applied to both votes.
    # Before the scale is known, too, it says "moving" only at this many. In the floor run of 2026-12-19 14:57, walking freely gave 2000-2900 net
    # counts over the window (about 3-4 a mm), but pinned against a wall corner on the dark mat Roz
    # rocked forwards and back a few inches, and the window's net 160-310 (50-90 mm) vetoed the range's
    # stuck at 100 for 10 s, until Jon ended it. 600 is about a quarter of the gait's travel.
    FLOW_WALKING_MOVING_COUNTS = 600
    FLOW_MM_PER_COUNT = None  # set from task 7 to fix the flow scale; None learns it while walking
    # Over a stretch with more than this share of the head's flow reads dropped for low SQUAL, the
    # flow can't see the floor and doesn't vote. On the black rug (2026-12-20 08:42 and 09:15)
    # 46-48 of 47-48 reads a stretch were dropped; walking on the kitchen floor, none or a few.
    MAX_FLOW_REJECTS = 0.5
    LEARN_MIN = 3            # samples before the learned scale is used (their median)
    RANGE_ONLY_RUNS = 3      # judgements in a row (a gait cycle apart) the range alone must say stuck
    TURN_WINDOW = 2          # gait cycles of turning in place judged together (1.6 s)
    MIN_TURN = 30            # degrees the turn must command over that window to judge it

    def __init__(self, robot):
        self.robot = robot
        self.cycles = []       # finished gait cycles
        self.flow_samples = []   # learned: net flow counts per mm of gait travel, from recent windows
        self.turn_bins = []      # finished gait cycles of turning in place
        self.turn_bin = None
        self.stuck_kind = None   # 'walking' or 'turning': what the last stuck call was about
        self.reset()

    def reset(self):
        self.cycles.clear()
        self._start_bin()
        self.evidence = None   # the last judgement, for the log
        self.stuck_from = None  # dead-reckoned position at the start of the window judged stuck
        self.range_only_run = 0

    def _start_bin(self):
        self.bin = None

    def update(self, active):
        """Call once per cycle, after the robot's update. active: the navigator is walking somewhere
        and wants detection. Returns True when Roz is judged stuck (once; then it starts afresh)."""
        robot = self.robot
        gait = getattr(robot, 'gait', None)
        sm = robot.sensor_manager
        imu = sm.imu
        if active and gait is not None and robot.run_ik and imu.yaw is not None and self._turning_in_place():
            if self.cycles or self.bin:
                self.reset()
            return self._update_turn()
        self.turn_bins.clear()
        self.turn_bin = None
        if not active or gait is None or not robot.run_ik or imu.yaw is None or robot.forward_speed <= 0:
            if self.cycles or self.bin:
                self.reset()
            return False
        b = self.bin
        if b is None:
            b = self.bin = {'steps': 0, 'travel': 0.0, 'front': None, 'heading': imu.yaw, 'pos': robot.location,
                            'flow': (sm.flow.x, sm.flow.y), 'fq': flow_counts(sm), 'pitch': [imu.pitch, imu.pitch],
                            'roll': [imu.roll, imu.roll]}
        b['steps'] += 1
        b['travel'] += robot.forward_speed / gait.push_step_count
        front = sm.front_range.raw
        if front is not None:
            b['front'] = front if b['front'] is None else max(b['front'], front)
        for key, value in (('pitch', imu.pitch), ('roll', imu.roll)):
            if value is not None:
                b[key] = [min(b[key][0], value), max(b[key][1], value)]
        if b['steps'] < gait.step_count:
            return False
        b['end_heading'], b['end_flow'], b['end_fq'] = imu.yaw, (sm.flow.x, sm.flow.y), flow_counts(sm)
        self.cycles.append(b)
        self._start_bin()
        if len(self.cycles) > self.WINDOW:
            self.cycles.pop(0)
        if len(self.cycles) < self.WINDOW:
            return False
        if self.judge():
            self.stuck_from = self.cycles[0]['pos']   # where Roz really was (the gait walked in place since)
            self.stuck_kind = 'walking'
            self.cycles.clear()
            return True
        return False

    def _turning_in_place(self):
        m = self.robot.motion
        return abs(m.rotation_speed) >= 0.05 and abs(m.forward_speed) < 5 and abs(m.side_speed) < 5

    def _update_turn(self):
        """Turning in place: does the heading follow the commanded turn? The IMU is the main vote (the
        head is centred while turning, so it reads the body's yaw); the flow, swept sideways by the
        head 270 mm out, can overrule it by moving clearly."""
        robot, gait, sm = self.robot, self.robot.gait, self.robot.sensor_manager
        b = self.turn_bin
        if b is None:
            b = self.turn_bin = {'steps': 0, 'commanded': 0.0, 'measured': 0.0, 'yaw': sm.imu.yaw,
                                 'flow': (sm.flow.x, sm.flow.y), 'fq': flow_counts(sm)}
        b['steps'] += 1
        b['commanded'] += -math.degrees(robot.motion.rotation_speed) / gait.push_step_count   # positive rotation: yaw decreases
        b['measured'] += heading_difference(sm.imu.yaw, b['yaw'])
        b['yaw'] = sm.imu.yaw
        if b['steps'] < gait.step_count:
            return False
        b['end_flow'], b['end_fq'] = (sm.flow.x, sm.flow.y), flow_counts(sm)
        self.turn_bins.append(b)
        self.turn_bin = None
        del self.turn_bins[:-self.TURN_WINDOW]
        if len(self.turn_bins) < self.TURN_WINDOW:
            return False
        commanded = sum(c['commanded'] for c in self.turn_bins)
        measured = sum(c['measured'] for c in self.turn_bins)
        counts, dropped = trusted_flow(self.turn_bins[0], self.turn_bins[-1])
        progress = measured / commanded if commanded else None
        ev = {'kind': 'turning', 'commanded': round(commanded), 'measured': round(measured),
              'progress': None if progress is None else round(progress, 2),
              'flow_counts': None if counts is None else round(counts), 'flow_dropped': dropped, 'votes': []}
        self.evidence = ev
        if abs(commanded) < self.MIN_TURN:
            return False
        if progress < self.STUCK_PROGRESS:
            ev['votes'].append('imu stuck')
        elif progress > self.MOVING_PROGRESS:
            ev['votes'].append('imu moving')
        if counts is not None and counts >= self.FLOW_MOVING_COUNTS:
            ev['votes'].append('flow moving')
        elif counts is not None and counts <= self.FLOW_STILL_COUNTS:
            ev['votes'].append('flow stuck')
        stuck = 'imu stuck' in ev['votes'] and 'flow moving' not in ev['votes']
        if stuck:
            self.stuck_from = None
            self.stuck_kind = 'turning'
            self.turn_bins.clear()
        return stuck

    @staticmethod
    def _net_flow(start, end):
        """Length of the net flow vector between two (x, y) readings of the int16 accumulators: the
        axes' orientation and signs don't matter, and over whole gait cycles the head bob cancels."""
        if None in start or None in end:
            return None
        dx, dy = (((e - s + 32768) % 65536) - 32768 for s, e in zip(start, end))
        return math.hypot(dx, dy)

    def judge(self):
        """Judge the window of gait cycles: the IMU says whether it can be judged, and the range and the
        flow each vote stuck, moving or nothing. Stuck needs a stuck vote and no moving vote."""
        first, last = self.cycles[0], self.cycles[-1]
        travel = sum(c['travel'] for c in self.cycles)
        turn = heading_difference(last['end_heading'], first['heading'])
        rock = min(c['pitch'][1] - c['pitch'][0] for c in self.cycles)
        roll = min(c['roll'][1] - c['roll'][0] for c in self.cycles)
        ev = {'travel': round(travel), 'turn': turn, 'rock': rock, 'roll': roll, 'range': None, 'flow': None}
        self.evidence = ev
        # IMU: the gait must be stepping (rocking) and Roz holding its heading.
        if travel < self.MIN_TRAVEL or abs(turn) > self.MAX_TURN or rock < self.MIN_ROCK:
            return False
        # Range: the first cycle's front envelope against the last's; the gait walked the cycles between.
        between = sum(c['travel'] for c in self.cycles[1:])
        if first['front'] is not None and last['front'] is not None and \
                first['front'] < self.IN_RANGE and last['front'] < self.IN_RANGE:
            ev['range'] = round((first['front'] - last['front']) / between, 2)
            ev['front'] = [first['front'], last['front']]
        # Flow: net counts over the window, against the gait's travel (none if it couldn't see the floor).
        counts, ev['flow_dropped'] = trusted_flow(first, last)
        scale = (1 / self.FLOW_MM_PER_COUNT) if self.FLOW_MM_PER_COUNT else self.flow_counts_per_mm
        ev['flow_scale'] = None if scale is None else round(scale, 3)
        if counts is not None:
            ev['flow_counts'] = round(counts)
            if scale:
                ev['flow'] = round(counts / scale / travel, 2)
        rng, flow = ev['range'], ev['flow']
        if counts is not None and rng is not None and rng > self.MOVING_PROGRESS and not self.FLOW_MM_PER_COUNT:
            self._learn_flow(counts / travel)     # the range says Roz is moving: this is usual walking
        votes = []      # (source, vote); an undecided source doesn't vote
        # (A front reading that grows while walking forward isn't stuck: something slid out of the cone.)
        if rng is not None and abs(rng) < self.STUCK_PROGRESS:
            votes.append(('range', 'stuck'))
        elif rng is not None and rng > self.MOVING_PROGRESS:
            votes.append(('range', 'moving'))
        if counts is not None and counts >= self.FLOW_WALKING_MOVING_COUNTS and (flow is None or flow > self.MOVING_PROGRESS):
            votes.append(('flow', 'moving'))
        elif flow is not None and flow < self.STUCK_PROGRESS:
            votes.append(('flow', 'stuck'))
        elif flow is None and counts is not None and counts <= self.FLOW_STILL_COUNTS:   # no scale yet
            votes.append(('flow', 'stuck'))
        ev['votes'] = ['{} {}'.format(*v) for v in votes]
        stuck = any(v == 'stuck' for _, v in votes) and not any(v == 'moving' for _, v in votes)
        # The range alone (no flow vote, e.g. flow out of service) is easier to fool, by something sliding
        # along the edge of the cone: it must say stuck for RANGE_ONLY_RUNS judgements in a row.
        range_only = stuck and not any(src == 'flow' for src, _ in votes)
        self.range_only_run = self.range_only_run + 1 if range_only else 0
        if range_only and self.range_only_run < self.RANGE_ONLY_RUNS:
            return False
        return stuck

    def _learn_flow(self, counts_per_mm):
        """Net flow counts per mm of the gait's travel, from windows where the range shows Roz moving."""
        self.flow_samples.append(counts_per_mm)
        del self.flow_samples[:-20]

    @property
    def flow_counts_per_mm(self):
        """The learned flow scale: the median of the recent samples, or None until there are enough."""
        if len(self.flow_samples) < self.LEARN_MIN:
            return None
        ordered = sorted(self.flow_samples)
        return ordered[len(ordered) // 2]


def dropped_text(ev):
    """' (5 of 47 reads dropped)' for a judgement's log line, or '' if the head doesn't say."""
    dropped = ev.get('flow_dropped')
    return '' if not dropped else ' ({} of {} reads dropped)'.format(*dropped)


class LoopWatch:
    """Stuck in an avoidance loop: Roz keeps starting avoidance turns, front and side, but the heading
    stays in a narrow band and the front keeps seeing the same thing. StuckDetector misses this: it
    needs whole gait cycles of walking straight, or a steady turn in place, and the loop gives it
    neither. (Floor run 2026-12-19: the right front leg hooked round a chair leg; a front turn left,
    a front-left avoidance turn right, 14 times in 16 s, heading 40-60, the front's nearest reading
    each second 185-242 mm.)

    Over the last WINDOW_MS: at least MIN_STARTS avoidance starts, MIN_FRONT of them front turns; every
    heading within MAX_YAW_SPAN degrees; and the front's nearest reading in each second in range and
    within MAX_FRONT_SPAN mm of the others: the same thing in front all along. (The nearest, not the
    longest: a thin post drops in and out of the cone as the head rocks.) On the 21 Wander logs so far
    (sim and robot) this fires only in that loop, 8 s in; a wider front span (300) also fires on
    busy but moving spells in the sim's kitchen."""
    WINDOW_MS = 8000
    MIN_STARTS = 6
    MIN_FRONT = 2
    MAX_YAW_SPAN = 45
    MAX_FRONT_SPAN = 200
    AVOIDING = ('front', 'side-left', 'side-right')

    def __init__(self):
        self.reset()

    def reset(self):
        self.starts = []        # (ms, decision) each avoidance started
        self.samples = []       # (ms, yaw, raw front) of the cycles judged
        self.last = None        # the decision last cycle
        self.evidence = None

    def update(self, decision, yaw, front, now):
        """Call once per cycle while the navigator wants detection. Returns True when Roz is caught in
        the loop (once; then it starts afresh)."""
        if decision in self.AVOIDING and decision != self.last:
            self.starts.append((now, decision))
        self.last = decision
        if yaw is None or front is None:
            return False
        self.samples.append((now, yaw, front))
        since = now - self.WINDOW_MS
        while self.samples and self.samples[0][0] < since:
            self.samples.pop(0)
        while self.starts and self.starts[0][0] < since:
            self.starts.pop(0)
        fronts = sum(1 for _, d in self.starts if d == 'front')
        if len(self.starts) < self.MIN_STARTS or fronts < self.MIN_FRONT or \
                now - self.samples[0][0] < self.WINDOW_MS - 1000:
            return False
        span = self._yaw_span(y for _, y, _ in self.samples)
        if span > self.MAX_YAW_SPAN:
            return False
        envelope = {}
        for ms, _, f in self.samples:
            second = (ms - self.samples[0][0]) // 1000
            envelope[second] = min(envelope.get(second, f), f)
        lo, hi = min(envelope.values()), max(envelope.values())
        if hi >= StuckDetector.IN_RANGE or hi - lo > self.MAX_FRONT_SPAN:
            return False
        self.evidence = {'kind': 'loop', 'starts': len(self.starts), 'front_turns': fronts,
                         'seconds': self.WINDOW_MS / 1000, 'yaw_span': span, 'front': [lo, hi]}
        evidence = self.evidence
        self.reset()
        self.evidence = evidence
        return True

    @staticmethod
    def _yaw_span(yaws):
        """Degrees of the smallest arc holding every heading (headings wrap at 0/360)."""
        ys = sorted(set(round(y) % 360 for y in yaws))
        if len(ys) < 2:
            return 0
        return 360 - max((ys[(i + 1) % len(ys)] - ys[i]) % 360 for i in range(len(ys)))


class MoveWatch:
    """Watches a back-up or sidestep with the flow: after each whole gait cycle, is Roz moving?"""

    def __init__(self, robot, detector):
        self.robot = robot
        self.detector = detector
        self.steps = 0
        self.travel = 0.0
        self.start_flow = None
        self.start_fq = None
        self.blind = 0           # whole gait cycles the flow couldn't see the floor (low SQUAL)
        self.judgements = 0      # whole gait cycles judged so far
        self.moving = 0          # of those, judged moving
        self.moved_mm = 0.0      # how far the flow says Roz really went, over the cycles judged moving
        self.by_gait = False     # True if moved_mm is the gait's travel: the flow scale isn't learned yet

    def blocked(self):
        """Call once per cycle while the move runs. True when a whole gait cycle went by with the floor
        not moving under the flow sensor (or less than a quarter of the usual flow for the travel)."""
        robot, gait, sm = self.robot, self.robot.gait, self.robot.sensor_manager
        if self.start_flow is None:
            self.start_flow, self.start_fq = (sm.flow.x, sm.flow.y), flow_counts(sm)
        self.steps += 1
        self.travel += math.hypot(robot.forward_speed, robot.side_speed) / gait.push_step_count
        if self.steps < gait.step_count:
            return False
        end_flow, end_fq = (sm.flow.x, sm.flow.y), flow_counts(sm)
        counts = StuckDetector._net_flow(self.start_flow, end_flow)
        factor = flow_trust(self.start_fq, end_fq)
        scale = self.detector.flow_counts_per_mm
        self.steps, self.travel, start_travel = 0, 0.0, self.travel
        self.start_flow, self.start_fq = end_flow, end_fq
        self.judgements += 1
        if counts is not None and factor is None:
            # The flow can't see this floor (low SQUAL: the black rug, 2026-12-20, where every move
            # was "blocked after 0 mm"). Trust the gait, as before the scale is learned: a move that
            # is really blocked gets caught again by the detector, on the range.
            self.blind += 1
            self.moving += 1
            self.moved_mm += start_travel
            self.by_gait = True
            return False
        if counts is not None:
            counts *= factor
        if counts is None:
            stuck = False
        elif scale:
            stuck = counts < StuckDetector.STUCK_PROGRESS * scale * start_travel
        else:
            stuck = counts <= StuckDetector.FLOW_STILL_COUNTS / StuckDetector.WINDOW
        if not stuck:
            self.moving += 1
            if counts is None:
                pass                                   # no flow: no distance
            elif scale:
                self.moved_mm += counts / scale
            elif counts >= StuckDetector.FLOW_MOVING_COUNTS / StuckDetector.WINDOW:
                # No scale yet (Roz hasn't walked free since starting): counts aren't millimetres, so a
                # gait cycle with clearly moving flow counts as the gait's own travel. (2026-12-16 on the
                # robot, held: 511 counts in one gait cycle had passed as 511 mm, and "free".)
                self.moved_mm += start_travel
                self.by_gait = True
        return stuck

    def trusted(self):
        """Enough evidence to call the move free: one gait cycle judged moving by a learned flow scale,
        or two by the gait's travel."""
        return self.moving >= (2 if self.by_gait else 1)


class Escape:
    """Takes over driving to get clear, then hands back (finished becomes True).

    1. Stop and scan where Roz got stuck (scan.py): its +-135 degree corners look back along the flanks.
    2. Get free, trying everything (Jon): moves in eight directions (back, both sidesteps, the back
       and front diagonals, and forward if the front is open), each watched with the flow, then
       rotations each way (watched with the IMU) with all eight moves again, by more each round. The
       scan's choice goes first: a sidestep away from a post close on one flank, else a back-up.
       The first move that gets its full distance has freed Roz.
    3. Turn to the middle of the widest gap the body fits through (from the scan).
    4. Optionally walk a short detour, and hand back. If nothing got free, hand back anyway: it will
       be caught again, at a higher level.
    Caught again at the same trap, it does something else (Jon, 2026-12-20: a chair leg caught Roz four
    times running; each time backing up "freed" it, by the gait, with the back of the head hooked on
    the leg, and it turned the same way): the turn keeps AVOID_SAME_TURN degrees away from the
    headings it turned to there before (StuckWatch keeps them), unless there is nowhere else. (Putting
    the move that freed it there before last as well was worse in the chairs sim: 1312 s blocked
    over 18 seeds against 999, as the other moves wedge it among the posts. The turn alone: 871 s.)
    """
    MOVE_SPEED = 60          # forward_speed / side_speed for a straight move (150 mm/s); diagonals 45 each
    ROUNDS = [               # (rotation each way from where Roz stopped, degrees; move distance, mm)
        (0, 120),
        (20, 200),
        (45, 280),
    ]
    DIRECTIONS = {           # name: (forward, side), as fractions of MOVE_SPEED (side positive = right)
        'back up': (-1, 0), 'sidestep left': (0, -1), 'sidestep right': (0, 1), 'forward': (1, 0),
        'back left': (-0.75, -0.75), 'back right': (-0.75, 0.75),
        'forward left': (0.75, -0.75), 'forward right': (0.75, 0.75),
    }
    FORWARD_CLEAR = 400      # mm the front must read for the forward moves
    ROTATE_SPEED = 0.4
    ROTATE_CHECK_MS = 1500   # a rotation that hasn't moved 5 degrees in this long is blocked
    MOVE_MS = 6000           # a move that hasn't finished in this long is done anyway
    KEEP_GOING_MM = 400      # a move that works keeps going this far (whole gait cycles) before the turn
    AVOID_AHEAD = 45         # degrees: stuck again at the same spot, don't head within this of straight on
    TURN_SPEED = 0.5
    DETOUR_SPEED = 60
    REPEAT_RADIUS = 400      # mm: stuck again within this of an earlier spot counts as the same trap
    REPEAT_SECONDS = 15      # or within this long of the last escape
    REPEAT_HEADING = 45      # degrees: caught again that soon facing within this of before is the same trap
    BOXED_IN = 400           # mm: if every direction scanned is nearer than this, turn round
    MAX_LEVEL = 3
    SETTLE_MS = 200          # the stop: halted this long before the standing loads count
    STAND_MS = 500           # then standing still this long, averaging the axis servos' loads
    AVOID_SAME_TURN = 40     # degrees: caught again, don't turn within this of a heading turned to before
    WHISKER_FREE_MM = 60     # a move this far, moving, with the whisker let go, has freed Roz

    def __init__(self, robot, level=0, detour_mm=0, detector=None, avoid_headings=(), whisker=None):
        """avoid_headings: the headings Roz turned to before at this trap. whisker: 'left', 'right' or
        'both' if a shoulder whisker called it (task 8a): the moves away from that side go first,
        and the whisker letting go during a move that is moving frees Roz."""
        self.robot = robot
        self.level = level
        self.whisker = whisker
        self.avoid_headings = tuple(avoid_headings)
        self.detour_mm = detour_mm * (1 + level)
        self.detector = detector or StuckDetector(robot)
        self.finished = False
        self.freed = False
        self.origin = None
        self.target_heading = None
        self.stopped_heading = None   # where Roz faced when it stopped: rotations are from this
        self.plan = []                # the attempts still to try: ('move', name, mm) or ('rotate', degrees)
        self.attempts = 0
        self.move = None              # the move under way (its name), or None
        self.limit = 0
        self.rotate_to = None
        self.rotate_check = None
        self.turn_check = None        # (ms, heading) the final turn's progress was last checked at
        self.turn_reversed = False
        self.watch = None
        self.stop_state = State('Stuck: Stop', 'Stuck', enter=self.enter_stop, update=self.handle_stop)
        self.scan_state = State('Stuck: Scan', 'Scan', enter=self.enter_scan, update=self.handle_scan)
        self.scanner = None
        self.move_state = State('Stuck: Move', 'EscMove', update=self.handle_move)
        self.rotate_state = State('Stuck: Rotate', 'EscRot', update=self.handle_rotate)
        self.turn_state = State('Stuck: Turn', 'EscTurn', enter=self._halt, update=self.handle_turn)
        self.detour_state = State('Stuck: Detour', 'Detour', enter=self.enter_detour, update=self.handle_detour)
        self.state_machine = FiniteStateMachine(self.stop_state, 'escape')

    @property
    def state(self):
        return self.state_machine.current_state

    def update(self):
        self.state_machine.update()

    def _travelled(self):
        return self.robot.location.dist(self.origin)

    def _halt(self):
        self.robot.stop()
        self.robot.motion.side_speed = 0

    def enter_stop(self):
        self._halt()
        self.standing = []

    def handle_stop(self):
        # Settle, then stand still for STAND_MS, averaging the axis servos' loads: with the gait still,
        # what's left is something pressing on Roz (walking, each coxa swings -80..+80% a step). Before
        # the scan, which shifts the body and moves every coxa's goal.
        elapsed = self.stop_state.elapsed_time()
        if elapsed > self.SETTLE_MS:
            axis = getattr(self.robot, 'axis_servos', None)
            if axis:
                self.standing.append(axis)
        if elapsed > self.SETTLE_MS + self.STAND_MS:
            text = standing_loads_text(self.robot, self.standing)
            if text:
                log('Escape: standing still {} ms: {}'.format(self.STAND_MS, text), 'Stuck')
            self.state_machine.transition_to(self.scan_state)

    # -- scan ---------------------------------------------------------------------

    def enter_scan(self):
        self._halt()
        self.scanner = Scanner(self.robot)

    def handle_scan(self):
        if not self.scanner.update():
            return
        scanner = self.scanner
        # Not straight on again if this is the same trap again, or if nothing is in front at all (then
        # what stopped Roz is beside it or under it, and straight on would walk back into it).
        avoid = self.AVOID_AHEAD if self.level >= 1 or scanner.clear_ahead() else 0
        # From the heading taken before the scan: the IMU is in the head, and the averaged heading
        # still holds head-turned readings for a few cycles after it.
        before = [heading_difference(h, scanner.start_heading) for h in self.avoid_headings]
        angle, why = scanner.choose(avoid_ahead=avoid, boxed_in=self.BOXED_IN, avoid=before,
                                    avoid_width=self.AVOID_SAME_TURN)
        if before:
            log('Escape: the same trap again: not turning within {} degrees of heading {} again'.format(
                self.AVOID_SAME_TURN, ', '.join('{:.0f}'.format(h) for h in self.avoid_headings)), 'Stuck')
        self.stopped_heading = scanner.start_heading
        self.target_heading = (scanner.start_heading + angle) % 360
        flanks = scanner.flanks()
        self.plan = self._make_plan(flanks, angle)
        log('Escape: scanned {}; flanks L {} R {} mm; {} attempts, starting with {}, then turn {:+d} ({}) to heading {}'.format(
            scanner.summary(), flanks['left'], flanks['right'], len(self.plan), self.plan[0][1], angle, why,
            self.target_heading), 'Stuck')
        self._next_attempt()

    def _make_plan(self, flanks, angle):
        """Every attempt, in order: round by round, the moves (the scan's choice first), and from the
        second round on a rotation each way first (toward the chosen gap first)."""
        near = [side for side, d in flanks.items() if d < self.scanner.FLANK_NEAR]
        wider = 'right' if flanks.get('right', 0) >= flanks.get('left', 0) else 'left'
        narrower = 'left' if wider == 'right' else 'right'
        if len(near) == 1:
            first = ['sidestep ' + ('right' if near[0] == 'left' else 'left')]      # away from the post
        else:
            first = ['back up']
        if self.whisker in ('left', 'right'):
            away = 'right' if self.whisker == 'left' else 'left'
            # Away from the touch: backing away first (in the sim's pocket trap a sidestep away walks
            # the front leg into the post, and backing straight can catch the back of the head).
            first = ['back ' + away, 'sidestep ' + away, 'back up']
        elif self.whisker == 'both':
            first = ['back up']
        order = first + ['sidestep ' + wider, 'sidestep ' + narrower, 'back up', 'back ' + wider,
                 'back ' + narrower, 'forward', 'forward ' + wider, 'forward ' + narrower]
        moves = list(dict.fromkeys(order))           # no repeats, in that order
        toward = 1 if angle >= 0 else -1
        plan = []
        for rotation, mm in self.ROUNDS:
            mm = mm * (1 + 0.5 * self.level)
            for sign in ([0] if rotation == 0 else [toward, -toward]):
                if rotation:
                    plan.append(('rotate', sign * rotation))
                plan.extend(('move', name, mm) for name in moves)
        return plan

    def _next_attempt(self):
        """Start the next attempt in the plan, or turn if there's none left."""
        self._halt()
        while self.plan:
            attempt = self.plan.pop(0)
            if attempt[0] == 'move' and attempt[1].startswith('forward') and \
                    self.robot.front_range < self.FORWARD_CLEAR:
                continue                                  # something in front: not forward
            self.attempts += 1
            if attempt[0] == 'rotate':
                self.rotate_to = (self.stopped_heading + attempt[1]) % 360
                self.rotate_check = (fsm.millis(), self.robot.direct_heading)
                log('Escape: attempt {}: rotate to {:+d} degrees'.format(self.attempts, attempt[1]), 'Stuck')
                self._go(self.rotate_state)
            else:
                _, self.move, self.limit = attempt
                forward, side = self.DIRECTIONS[self.move]
                self.robot.forward_speed = forward * self.MOVE_SPEED
                self.robot.motion.side_speed = side * self.MOVE_SPEED
                self.origin = self.robot.location
                self.watch = MoveWatch(self.robot, self.detector)
                self.move_started = fsm.millis()
                log('Escape: attempt {}: {} {:.0f} mm'.format(self.attempts, self.move, self.limit), 'Stuck')
                self._go(self.move_state)
            return
        log('Escape: tried everything ({} attempts); turning and handing back'.format(self.attempts), 'Stuck')
        self.move = None
        self._go(self.turn_state)

    def _go(self, state):
        if self.state_machine.current_state is state and self.state_machine.next_state in (None, state):
            return                       # already there (the machine won't re-enter a state)
        self.state_machine.transition_to(state)

    # -- the watched attempts -----------------------------------------------------------

    def handle_move(self):
        # Free once the flow has judged the move moving over at least one whole gait cycle and it has
        # gone its distance; then it keeps going while it works, up to KEEP_GOING_MM, to get clear of
        # whatever caught it before turning.
        judged = self.watch.judgements
        blocked = self.watch.blocked()
        just_judged = self.watch.judgements > judged
        travelled = self.watch.moved_mm      # by the flow: dead reckoning counts steps that slip
        far_enough = travelled >= self.limit and self.watch.trusted()
        if self.whisker and just_judged and not blocked and self.watch.trusted() and \
                travelled >= self.WHISKER_FREE_MM and not self._whisker_touched(True):
            return self._freed('{} whisker let go after {:.0f} mm'.format(self.whisker, travelled))
        if blocked:
            if far_enough:
                return self._freed('blocked after {:.0f} mm, but clear of the trap'.format(travelled))
            log('Escape: {} blocked after {:.0f} mm'.format(self.move, travelled), 'Stuck')
            return self._next_attempt()
        if just_judged and far_enough and travelled >= max(self.limit, self.KEEP_GOING_MM):
            return self._freed('got {:.0f} mm'.format(travelled))
        if fsm.millis() - self.move_started > self.MOVE_MS:
            if far_enough:
                return self._freed('got {:.0f} mm'.format(travelled))
            log('Escape: {} timed out after {:.0f} mm'.format(self.move, travelled), 'Stuck')
            return self._next_attempt()

    def _whisker_touched(self, even_ignored=False):
        """Is a whisker touched? even_ignored: pressed counts even while the head's turn hides it."""
        w = self.robot.sensor_manager.whiskers
        if even_ignored:
            return any(w.pressed)
        return any(w.touched(side) for side in w.SIDES)

    def _freed(self, how):
        if self.watch is not None and self.watch.blind:
            how += ' (by the gait: the flow could not see the floor)'
        elif self.watch is not None and self.watch.by_gait:
            how += ' (by the gait: the flow scale is not learned yet)'
        log('Escape: {} {}: free'.format(self.move, how), 'Stuck')
        self.freed = True
        self._halt()
        self._go(self.turn_state)

    def handle_rotate(self):
        robot = self.robot
        diff = heading_difference(self.rotate_to, robot.direct_heading)
        if abs(diff) < 4:
            self._next_attempt()
            return
        now = fsm.millis()
        if now - self.rotate_check[0] > self.ROTATE_CHECK_MS:
            if abs(heading_difference(robot.direct_heading, self.rotate_check[1])) < 5:
                log('Escape: rotation blocked, {:+.0f} degrees short'.format(diff), 'Stuck')
                self._next_attempt()          # the moves from here, wherever it got to
                return
            self.rotate_check = (now, robot.direct_heading)
        robot.rotation_speed = -math.copysign(self.ROTATE_SPEED if abs(diff) > 15 else 0.2, diff)

    # -- turn and hand back -----------------------------------------------------------

    def handle_turn(self):
        robot = self.robot
        diff = heading_difference(self.target_heading, robot.direct_heading)
        if abs(diff) < 5 or self.turn_state.elapsed_time() > 10000:
            robot.rotation_speed = 0
            if self.detour_mm:
                self.state_machine.transition_to(self.detour_state)
            else:
                self._finish()
            return
        # Watched: if the heading hasn't moved 10 degrees in 1.5 s, something stops the turn (a leg or
        # the tail on a post): go round the other way instead, once.
        now = fsm.millis()
        if self.turn_check is None:
            self.turn_check = (now, robot.direct_heading)
        elif now - self.turn_check[0] > 1500:
            if abs(heading_difference(robot.direct_heading, self.turn_check[1])) < 10:
                if self.turn_reversed:
                    robot.rotation_speed = 0
                    self.turn_check, self.turn_reversed = None, False
                    if self.plan:
                        # Can't turn either way: not free yet. Carry on with the attempts from here.
                        log('Escape: turn blocked both ways; not free yet, carrying on', 'Stuck')
                        self.freed = False
                        self._next_attempt()
                        return
                    # Nothing left to try: hand back. Turning in place is watched too, so it'll be
                    # caught again, at a higher level (longer moves).
                    log('Escape: turn blocked both ways; giving up', 'Stuck')
                    self._finish()
                    return
                self.turn_reversed = True
                log('Escape: turn blocked; going round the other way', 'Stuck')
            self.turn_check = (now, robot.direct_heading)
        speed = self.TURN_SPEED if abs(diff) > 30 else 0.2
        if self.turn_reversed and abs(diff) > 30:
            diff = -diff                                     # the long way round
        robot.rotation_speed = -math.copysign(speed, diff)   # positive rotation decreases yaw

    def enter_detour(self):
        self.origin = self.robot.location
        self.robot.rotation_speed = 0
        self.robot.forward_speed = self.DETOUR_SPEED

    def handle_detour(self):
        robot = self.robot
        if robot.obstacle_front() or self._travelled() >= self.detour_mm or self.detour_state.elapsed_time() > 8000:
            self._finish()

    def _finish(self):
        self._halt()
        self.finished = True
        log('Escape: done, handing back', 'Stuck')


class VeerWatch:
    """Stuck while veering: walking forward, the navigator turns away from a side obstacle, and the
    heading doesn't follow. A free veer turns about 20 degrees a second (19-23 in the six veers of the
    floor run of 2026-12-19 14:22); pinned, it barely turns. (Floor run 2026-12-19 14:57: caught on a
    chair leg, a right-side veer turned +16 in 5.3 s, the wrong way; wedged in a wall corner, +14 in
    24 s, until Jon ended the run.) StuckDetector misses it: it ignores turns while walking, and the
    turn-in-place check needs Roz turning in place. LoopWatch counts avoidance starts, and this is one.

    Stuck once a veer has lasted MIN_MS and turned the way it was told by less than MIN_RATE degrees a
    second, on average from its start. A break in the veer of up to MAX_GAP_MS (the navigator done
    with the obstacle, then seeing it again) doesn't end it: at a chair leg on 2026-12-20 the
    navigator flipped between veering and walking straight every half second for 29 s, and each
    flip started the watch afresh. Only the time spent veering counts, and the turning in it: in a
    break a free Roz walks straight too (counting the breaks gave false alarms in the sim)."""
    MIN_MS = 3000
    MIN_RATE = 5
    MAX_GAP_MS = 1000
    # The way the heading should go: side-left turns right (yaw up), side-right turns left (yaw down).
    SIGN = {'side-left': 1, 'side-right': -1}

    def __init__(self):
        self.reset()

    def reset(self):
        self.decision = None    # the veer being watched
        self.last_ms = None
        self.last_yaw = None
        self.veering = False    # was the last cycle part of the veer (not a break)
        self.veer_ms = 0        # time spent veering since it started, breaks left out
        self.turned = 0.0       # degrees turned the commanded way while veering
        self.gap_ms = None      # when the current break in the veer started
        self.evidence = None

    def update(self, decision, forward_speed, yaw, now):
        """Call once per cycle while the navigator wants detection. Returns True when a veer isn't
        turning (once; then it starts afresh)."""
        if not forward_speed or forward_speed <= 0 or yaw is None:
            self.reset()
            return False
        if decision not in self.SIGN:
            if self.decision is not None:   # a break in the veer: keep it, for a while
                if self.gap_ms is None:
                    self.gap_ms = now
                if now - self.gap_ms > self.MAX_GAP_MS:
                    self.reset()
                else:
                    # Only the veering counts: walking straight in a break, a free Roz doesn't turn either.
                    self.veering, self.last_ms, self.last_yaw = False, now, yaw
            return False
        self.gap_ms = None
        if decision != self.decision:
            self.reset()
            self.decision, self.last_ms, self.last_yaw, self.veering = decision, now, yaw, True
            return False
        if self.veering:
            self.turned += self.SIGN[decision] * heading_difference(yaw, self.last_yaw)
            self.veer_ms += now - self.last_ms
        self.veering, self.last_ms, self.last_yaw = True, now, yaw
        seconds = self.veer_ms / 1000
        if self.veer_ms < self.MIN_MS or self.turned >= self.MIN_RATE * seconds:
            return False
        evidence = {'kind': 'veer', 'decision': decision, 'seconds': round(seconds, 1),
                    'turned': round(self.turned)}
        self.reset()
        self.evidence = evidence
        return True


def axis_servos_text(robot):
    """The vertical-axis servos as the last read found them, for the stuck event: each one's name,
    present position less its goal, and load (percent, negative = clockwise). '' if not read."""
    axis = getattr(robot, 'axis_servos', None)
    if not axis:
        return ''
    names = {joint.servo.id: name for name, joint in robot.joints.items()}
    goals = {servo.id: servo.desired_position for servo in robot.servos}
    parts = []
    for servo_id in robot.AXIS_SERVO_IDS:
        reading = axis.get(servo_id)
        name = names.get(servo_id, str(servo_id))
        if reading is None:
            parts.append('{} no answer'.format(name))
        else:
            position, _, load = reading
            goal = goals.get(servo_id)
            off = 'at {}'.format(position) if goal is None else '{:+d}'.format(position - goal)
            parts.append('{} {} load {:+d}%'.format(name, off, load))
    return 'axis servos (position - goal, load): ' + ', '.join(parts)


def mean_loads(readings, ids):
    """The mean load of each servo over a list of axis_servos readings: {id: percent}, ids that never
    answered left out."""
    out = {}
    for servo_id in ids:
        loads = [r[servo_id][2] for r in readings if r.get(servo_id) is not None]
        if loads:
            out[servo_id] = sum(loads) / len(loads)
    return out


def standing_loads_text(robot, readings, compare=True):
    """The axis servos' mean loads standing still, against (compare) the same standing at the
    mission's start (Roz.standing_loads), for the stuck event. '' if nothing was read."""
    ids = getattr(robot, 'AXIS_SERVO_IDS', ())
    loads = mean_loads(readings, ids)
    if not loads:
        return ''
    names = {joint.servo.id: name for name, joint in robot.joints.items()}
    start = (getattr(robot, 'standing_loads', None) or {}) if compare else {}
    parts = []
    for servo_id in ids:
        if servo_id not in loads:
            parts.append('{} no answer'.format(names.get(servo_id, servo_id)))
            continue
        base = start.get(servo_id)
        parts.append('{} {:+.0f}%{}'.format(names.get(servo_id, servo_id), loads[servo_id],
                                            '' if base is None else ' (start {:+.0f})'.format(base)))
    return 'loads ' + ', '.join(parts) + ' over {} reads'.format(len(readings))


class StuckWatch:
    """Detection plus escape, for a navigator: remembers where and when Roz got stuck, to widen the
    escape when the same trap catches it again."""

    def __init__(self, robot, detour_mm=0):
        self.robot = robot
        self.detector = StuckDetector(robot)
        self.loop = LoopWatch()
        self.veer = VeerWatch()
        self.detour_mm = detour_mm
        self.escape = None
        self.spots = []     # dead-reckoned places Roz got stuck
        self.escapes = []   # each escape: {'spot': where it started, 'heading': where it turned to}
        self.episodes = 0
        self.last_escape_ms = None
        self.escape_level = 0

    @property
    def escaping(self):
        return self.escape is not None

    def step_escape(self):
        """Run the escape for this cycle, instead of the navigator. Returns False once it has handed
        back (this cycle drove nothing: the navigator should take over now)."""
        self.escape.update()
        if self.escape.finished:
            e = self.escape
            self.escapes.append({'spot': self.spots[-1] if self.spots else None, 'heading': e.target_heading,
                                 'facing': e.stopped_heading, 'ms': fsm.millis()})
            self.escape = None
            self.detector.reset()
            self.loop.reset()
            self.veer.reset()
            self.last_escape_ms = fsm.millis()   # the state machines' clock
            return False
        return True

    def check(self, active, decision=None):
        """Call after the navigator's own update, with its avoidance decision ('front', 'side-left',
        'side-right' or None). Returns True if Roz is stuck: the escape has started, and has already
        taken this cycle's speeds over."""
        if not active:
            self.veer.reset()
        detected = self.detector.update(active)
        whiskers = getattr(self.robot.sensor_manager, 'whiskers', None)
        touched = whiskers.touched_side() if whiskers is not None and active else None
        if touched:
            # Hooked by the shoulder: a whisker closes only once something has Roz (task 8a).
            ev = {'kind': 'whisker', 'side': touched}
        elif detected:
            ev = self.detector.evidence
            # The gait walked in place over the window: dead reckoning counted it, so put Roz back
            # where the window started.
            if self.detector.stuck_from is not None:
                self.robot.sensor_manager.location_manager.position = self.detector.stuck_from
        elif active and self._loop_update(decision):
            ev = self.loop.evidence
        elif active and self._veer_update(decision):
            ev = self.veer.evidence
        else:
            return False
        here = self.robot.location
        now = fsm.millis()
        level = sum(1 for spot in self.spots if here.dist(spot) < Escape.REPEAT_RADIUS)
        if self.last_escape_ms is not None and now - self.last_escape_ms < Escape.REPEAT_SECONDS * 1000:
            level = max(level, self.escape_level + 1)    # caught again straight after an escape
        # The escapes from this trap before: near here, or soon after and facing about the same way.
        # Place alone missed the folding chair three times running on the robot (2026-12-20 20:31: the
        # gait counts steps that go nowhere, so dead reckoning put the hooks 1.1 and 2.2 m apart), but
        # time alone took other posts for the same trap (the chairs sim, seed 3).
        facing = self.robot.direct_heading
        same = [e for e in self.escapes
                if (e['spot'] is not None and here.dist(e['spot']) < Escape.REPEAT_RADIUS)
                or (now - e['ms'] < Escape.REPEAT_SECONDS * 1000 and facing is not None and e['facing'] is not None
                    and abs(heading_difference(facing, e['facing'])) <= Escape.REPEAT_HEADING)]
        level = min(level, Escape.MAX_LEVEL)
        self.escape_level = level
        self.spots.append(here)
        self.episodes += 1
        if ev.get('kind') == 'whisker':
            log('Stuck (episode {}, level {}): {} whisker{} touched'.format(
                self.episodes, level, ev['side'], 's' if ev['side'] == 'both' else ''), 'Stuck')
        elif ev.get('kind') == 'loop':
            log('Stuck (episode {}, level {}): avoidance loop, {} avoidance turns ({} at the front) in {:.0f} s, '
                'heading within {} degrees, the front {}-{} mm'.format(
                    self.episodes, level, ev['starts'], ev['front_turns'], ev['seconds'], ev['yaw_span'],
                    ev['front'][0], ev['front'][1]), 'Stuck')
        elif ev.get('kind') == 'veer':
            log('Stuck (episode {}, level {}): veering away ({}) for {} s, turned {} degrees'.format(
                self.episodes, level, ev['decision'], ev['seconds'], ev['turned']), 'Stuck')
        elif ev.get('kind') == 'turning':
            log('Stuck (episode {}, level {}): turning in place, commanded {} degrees over {} cycles, the IMU '
                'turned {} (progress {}); flow {} counts{}; votes {}'.format(
                    self.episodes, level, ev['commanded'], StuckDetector.TURN_WINDOW, ev['measured'],
                    ev['progress'], ev['flow_counts'], dropped_text(ev), ', '.join(ev['votes'])), 'Stuck')
        else:
            log('Stuck (episode {}, level {}): gait walked {} mm over {} cycles, turn {}, pitch swing {}, roll swing {}; '
                'front {}, range progress {}; flow {} counts{}, scale {} per mm, progress {}; votes {}'.format(
                    self.episodes, level, ev['travel'], StuckDetector.WINDOW, ev['turn'], ev['rock'], ev['roll'],
                    ev.get('front', 'out of range'), ev['range'], ev.get('flow_counts'), dropped_text(ev),
                    ev.get('flow_scale'), ev['flow'], ', '.join(ev['votes'])), 'Stuck')
        axis = axis_servos_text(self.robot)
        if axis:
            log('Stuck (episode {}): {}'.format(self.episodes, axis), 'Stuck')
        self.escape = Escape(self.robot, level, self.detour_mm, self.detector,
                             avoid_headings=[e['heading'] for e in same if e['heading'] is not None],
                             whisker=touched)
        self.escape.update()
        return True

    def _loop_update(self, decision):
        sm = self.robot.sensor_manager
        return self.loop.update(decision, sm.imu.yaw, sm.front_range.raw, fsm.millis())

    def _veer_update(self, decision):
        return self.veer.update(decision, self.robot.forward_speed, self.robot.sensor_manager.imu.yaw, fsm.millis())
