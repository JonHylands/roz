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
  when the net flow is close to zero. Flow is the only vote in open space. SQUAL (task 5) should
  gate it too, once the head publishes it.

Stuck needs a stuck vote and no moving vote.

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


class StuckDetector:
    WINDOW = 3               # gait cycles judged together (2.4 s for Amble)
    MIN_TRAVEL = 200         # mm the gait must have walked over the window to judge at all
    MAX_TURN = 10            # degrees of heading change over the window, beyond which nothing compares
    MIN_ROCK = 2             # degrees of pitch swing per gait cycle: below this the gait isn't really stepping
    IN_RANGE = 1150          # mm: readings beyond this are "nothing there" (short mode tops out at ~1300)
    STUCK_PROGRESS = 0.25    # progress (range or flow travel / gait travel) below this: stuck
    MOVING_PROGRESS = 0.5    # above this: moving
    FLOW_STILL_COUNTS = 15   # before the flow scale is known: net counts over the window this small mean still,
    FLOW_MOVING_COUNTS = 100  # and this many mean moving (guesses: a PMW3901 ~95 mm up gives a few counts per mm)
    FLOW_MM_PER_COUNT = None  # set from task 7 to fix the flow scale; None learns it while walking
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
                            'flow': (sm.flow.x, sm.flow.y), 'pitch': [imu.pitch, imu.pitch],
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
        b['end_heading'], b['end_flow'] = imu.yaw, (sm.flow.x, sm.flow.y)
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
                                 'flow': (sm.flow.x, sm.flow.y)}
        b['steps'] += 1
        b['commanded'] += -math.degrees(robot.motion.rotation_speed) / gait.push_step_count   # positive rotation: yaw decreases
        b['measured'] += heading_difference(sm.imu.yaw, b['yaw'])
        b['yaw'] = sm.imu.yaw
        if b['steps'] < gait.step_count:
            return False
        b['end_flow'] = (sm.flow.x, sm.flow.y)
        self.turn_bins.append(b)
        self.turn_bin = None
        del self.turn_bins[:-self.TURN_WINDOW]
        if len(self.turn_bins) < self.TURN_WINDOW:
            return False
        commanded = sum(c['commanded'] for c in self.turn_bins)
        measured = sum(c['measured'] for c in self.turn_bins)
        counts = self._net_flow(self.turn_bins[0]['flow'], self.turn_bins[-1]['end_flow'])
        progress = measured / commanded if commanded else None
        ev = {'kind': 'turning', 'commanded': round(commanded), 'measured': round(measured),
              'progress': None if progress is None else round(progress, 2),
              'flow_counts': None if counts is None else round(counts), 'votes': []}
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
        # Flow: net counts over the window, against the gait's travel.
        counts = self._net_flow(first['flow'], last['end_flow'])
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
        if flow is not None and flow < self.STUCK_PROGRESS:
            votes.append(('flow', 'stuck'))
        elif flow is not None and flow > self.MOVING_PROGRESS:
            votes.append(('flow', 'moving'))
        elif flow is None and counts is not None:   # no scale yet: only the clear cases
            if counts <= self.FLOW_STILL_COUNTS:
                votes.append(('flow', 'stuck'))
            elif counts >= self.FLOW_MOVING_COUNTS:
                votes.append(('flow', 'moving'))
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


class MoveWatch:
    """Watches a back-up or sidestep with the flow: after each whole gait cycle, is Roz moving?"""

    def __init__(self, robot, detector):
        self.robot = robot
        self.detector = detector
        self.steps = 0
        self.travel = 0.0
        self.start_flow = None

    def blocked(self):
        """Call once per cycle while the move runs. True when a whole gait cycle went by with the floor
        not moving under the flow sensor (or less than a quarter of the usual flow for the travel)."""
        robot, gait, sm = self.robot, self.robot.gait, self.robot.sensor_manager
        if self.start_flow is None:
            self.start_flow = (sm.flow.x, sm.flow.y)
        self.steps += 1
        self.travel += math.hypot(robot.forward_speed, robot.side_speed) / gait.push_step_count
        if self.steps < gait.step_count:
            return False
        counts = StuckDetector._net_flow(self.start_flow, (sm.flow.x, sm.flow.y))
        scale = self.detector.flow_counts_per_mm
        self.steps, self.travel, start_travel, self.start_flow = 0, 0.0, self.travel, (sm.flow.x, sm.flow.y)
        if counts is None:
            return False
        if scale:
            return counts < StuckDetector.STUCK_PROGRESS * scale * start_travel
        return counts <= StuckDetector.FLOW_STILL_COUNTS / StuckDetector.WINDOW


class Escape:
    """Takes over driving for a few seconds to get clear, then hands back (finished becomes True).

    1. Stop and scan where Roz got stuck (scan.py): its +-135 degree corners look back along the flanks.
    2. A post close on one flank (a leg caught on it): sidestep away from it. Otherwise back up. Either
       move is watched with the flow and stops when Roz isn't moving. Walking on, a leg caught on a
       post beside the body hits it with the rear leg; backing up, the front leg can catch it instead.
       So if the back-up is blocked too, scan again from there and sidestep, to the side with room.
    3. Turn to the middle of the widest gap the body fits through (from the latest scan).
    4. Optionally walk a short detour, and hand back.
    """
    BACKUP_SPEED = 60        # forward_speed while backing up (150 mm/s)
    BACKUP_MM = 150          # per level, up to MAX_BACKUP_MM: blind, so not far
    MAX_BACKUP_MM = 300
    SIDESTEP_SPEED = 60      # side_speed while sidestepping (positive = right)
    SIDESTEP_MM = 150        # per level, up to MAX_SIDESTEP_MM
    MAX_SIDESTEP_MM = 300
    AVOID_AHEAD = 45         # degrees: stuck again at the same spot, don't head within this of straight on
    TURN_SPEED = 0.5
    DETOUR_SPEED = 60
    REPEAT_RADIUS = 400      # mm: stuck again within this of an earlier spot counts as the same trap
    REPEAT_SECONDS = 15      # or within this long of the last escape
    BOXED_IN = 400           # mm: if every direction scanned is nearer than this, turn round
    MAX_LEVEL = 3
    MAX_SCANS = 2

    def __init__(self, robot, level=0, detour_mm=0, detector=None):
        self.robot = robot
        self.level = level
        self.detour_mm = detour_mm * (1 + level)
        self.detector = detector or StuckDetector(robot)
        self.finished = False
        self.origin = None
        self.target_heading = None
        self.scans = 0
        self.move = None           # 'back up' or 'sidestep left' / 'sidestep right'
        self.tried = set()         # the moves tried so far
        self._blocked_at = 0
        self.turn_check = None     # (ms, heading) the turn's progress was last checked at
        self.turn_reversed = False
        self.watch = None
        self.stop_state = State('Stuck: Stop', 'Stuck', enter=self.enter_stop, update=self.handle_stop)
        self.scan_state = State('Stuck: Scan', 'Scan', enter=self.enter_scan, update=self.handle_scan)
        self.scanner = None
        self.back_up_state = State('Stuck: Back Up', 'BackUp', enter=self.enter_back_up, update=self.handle_move)
        self.sidestep_state = State('Stuck: Sidestep', 'Sidestep', enter=self.enter_sidestep, update=self.handle_move)
        self.turn_state = State('Stuck: Turn', 'EscTurn', update=self.handle_turn)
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

    def handle_stop(self):
        if self.stop_state.elapsed_time() > 200:
            self.state_machine.transition_to(self.scan_state)

    # -- scan ---------------------------------------------------------------------

    def enter_scan(self):
        self._halt()
        self.scanner = Scanner(self.robot)
        self.scans += 1

    def handle_scan(self):
        if not self.scanner.update():
            return
        robot, scanner = self.robot, self.scanner
        # Not straight on again if this is the same trap again, or if nothing is in front at all (then
        # what stopped Roz is beside it or under it, and straight on would walk back into it).
        avoid = self.AVOID_AHEAD if self.level >= 1 or scanner.clear_ahead() else 0
        angle, why = scanner.choose(avoid_ahead=avoid, boxed_in=self.BOXED_IN)
        # From the heading taken before the scan: the IMU is in the head, and the averaged heading
        # still holds head-turned readings for a few cycles after it.
        self.target_heading = (scanner.start_heading + angle) % 360
        flanks = scanner.flanks()
        near = {side: d for side, d in flanks.items() if d < scanner.FLANK_NEAR}
        if self.scans > 1:
            # A move was blocked, so this is a rescan: the untried move with the most room.
            self.move = self._next_move(flanks)
        elif len(near) == 1:
            side = 'right' if 'left' in near else 'left'          # away from the post
            self.move = 'sidestep ' + side
        else:
            self.move = 'back up'
        log('Escape: scanned {}; flanks L {} R {} mm; {}, then turn {:+d} ({}) to heading {}'.format(
            scanner.summary(), flanks['left'], flanks['right'], self.move or 'every move tried', angle, why, self.target_heading), 'Stuck')
        if self.move is None:            # every move tried and blocked: just the turn is left
            self.state_machine.transition_to(self.turn_state)
        else:
            self.state_machine.transition_to(self.back_up_state if self.move == 'back up' else self.sidestep_state)

    # -- the watched move -----------------------------------------------------------

    def _next_move(self, flanks):
        """The next move not yet tried, or None: a sidestep to the side with more room first (or the
        other sidestep), else backing up."""
        wider = 'right' if flanks.get('right', 0) >= flanks.get('left', 0) else 'left'
        order = ['sidestep ' + wider, 'sidestep ' + ('left' if wider == 'right' else 'right'), 'back up']
        if self.move and self.move.startswith('sidestep'):
            order = ['sidestep ' + ('left' if self.move.endswith('right') else 'right'), 'back up']
        return next((m for m in order if m not in self.tried), None)

    def enter_back_up(self):
        self.tried.add('back up')
        self._start_move()
        self.robot.forward_speed = -self.BACKUP_SPEED
        self.limit = min(self.MAX_BACKUP_MM, self.BACKUP_MM * (1 + self.level))

    def enter_sidestep(self):
        self.tried.add(self.move)
        self._start_move()
        self.robot.motion.side_speed = self.SIDESTEP_SPEED if self.move.endswith('right') else -self.SIDESTEP_SPEED
        self.limit = min(self.MAX_SIDESTEP_MM, self.SIDESTEP_MM * (1 + self.level))

    def _start_move(self):
        self._halt()
        self.origin = self.robot.location
        self.watch = MoveWatch(self.robot, self.detector)

    def handle_move(self):
        state = self.state_machine.current_state
        done = self._travelled() >= self.limit or state.elapsed_time() > 6000
        if not done and self.watch.blocked():
            self._blocked_at = self._travelled()
            log('Escape: {} blocked after {:.0f} mm'.format(self.move, self._blocked_at), 'Stuck')
            if self.move == 'back up' and self.scans < self.MAX_SCANS:
                self.state_machine.transition_to(self.scan_state)     # caught both ways: look again
                return
            # Try each of the three moves before giving up. A post beside the rear legs is behind
            # the scan's reach, so a sidestep's side is often a guess; a post under the neck,
            # between the front legs, blocks both sidesteps and only backing up gets out.
            following = self._next_move(self.scanner.flanks() if self.scanner else {'left': 0, 'right': 0})
            if following is not None:
                same_state = following.startswith('sidestep') and self.move.startswith('sidestep')
                self.move = following
                log('Escape: trying {} instead'.format(self.move), 'Stuck')
                if same_state:
                    self.enter_sidestep()            # the same state, so the machine won't re-enter it
                    self.limit += self._blocked_at   # back across where it started, then the full step
                else:
                    self.state_machine.transition_to(self.back_up_state if self.move == 'back up' else self.sidestep_state)
                return
            done = True
        if done:
            self._halt()
            self.state_machine.transition_to(self.turn_state)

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
                    # Blocked both ways round: hand back now. Turning in place is watched too, so
                    # it'll be caught again quickly, at a higher level (a longer move first).
                    log('Escape: turn blocked both ways; giving up', 'Stuck')
                    robot.rotation_speed = 0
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


class StuckWatch:
    """Detection plus escape, for a navigator: remembers where and when Roz got stuck, to widen the
    escape when the same trap catches it again."""

    def __init__(self, robot, detour_mm=0):
        self.robot = robot
        self.detector = StuckDetector(robot)
        self.detour_mm = detour_mm
        self.escape = None
        self.spots = []     # dead-reckoned places Roz got stuck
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
            self.escape = None
            self.detector.reset()
            self.last_escape_ms = fsm.millis()   # the state machines' clock
            return False
        return True

    def check(self, active):
        """Call after the navigator's own update. Returns True if Roz is stuck: the escape has
        started, and has already taken this cycle's speeds over."""
        if not self.detector.update(active):
            return False
        # The gait walked in place over the window: dead reckoning counted it, so put Roz back where
        # the window started.
        location = self.robot.sensor_manager.location_manager
        if self.detector.stuck_from is not None:
            location.position = self.detector.stuck_from
        here = self.robot.location
        level = sum(1 for spot in self.spots if here.dist(spot) < Escape.REPEAT_RADIUS)
        if self.last_escape_ms is not None and fsm.millis() - self.last_escape_ms < Escape.REPEAT_SECONDS * 1000:
            level = max(level, self.escape_level + 1)    # caught again straight after an escape
        level = min(level, Escape.MAX_LEVEL)
        self.escape_level = level
        self.spots.append(here)
        self.episodes += 1
        ev = self.detector.evidence
        if ev.get('kind') == 'turning':
            log('Stuck (episode {}, level {}): turning in place, commanded {} degrees over {} cycles, the IMU '
                'turned {} (progress {}); flow {} counts; votes {}'.format(
                    self.episodes, level, ev['commanded'], StuckDetector.TURN_WINDOW, ev['measured'],
                    ev['progress'], ev['flow_counts'], ', '.join(ev['votes'])), 'Stuck')
        else:
            log('Stuck (episode {}, level {}): gait walked {} mm over {} cycles, turn {}, pitch swing {}, roll swing {}; '
                'front {}, range progress {}; flow {} counts, scale {} per mm, progress {}; votes {}'.format(
                    self.episodes, level, ev['travel'], StuckDetector.WINDOW, ev['turn'], ev['rock'], ev['roll'],
                    ev.get('front', 'out of range'), ev['range'], ev.get('flow_counts'), ev.get('flow_scale'), ev['flow'],
                    ', '.join(ev['votes'])), 'Stuck')
        self.escape = Escape(self.robot, level, self.detour_mm, self.detector)
        self.escape.update()
        return True
