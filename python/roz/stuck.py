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
  and the length of the (x, y) vector, so the sensor's axes and signs don't matter. Its scale
  (counts per mm) is learned while the range shows Roz walking freely, or fixed by
  FLOW_MM_PER_COUNT once task 7 has measured it. Before it is known, flow can still vote stuck
  when the net flow is close to zero. Flow is the only vote in open space. SQUAL (task 5) should
  gate it too, once the head publishes it.

Stuck needs a stuck vote and no moving vote.

The escape: stop, back up a step or two (blind: the rear look is still an experiment to do on the
stand), stand still and look with the five sensors, turn towards the most open direction other
than straight ahead, optionally walk a short detour, and hand back. Stuck again near the same
place, it backs up further, turns further, and walks a longer detour.
"""

import math
import random

from .fsm import FiniteStateMachine, State
from .log import log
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
    LEARN_PROGRESS = (0.4, 1.5)   # range progress in this band: walking (slip allowed), so learn the flow scale
    LEARN_MIN = 3            # samples before the learned scale is used (their median)

    def __init__(self, robot):
        self.robot = robot
        self.cycles = []       # finished gait cycles
        self.flow_samples = []   # learned: net flow counts per mm walked, from recent windows
        self.reset()

    def reset(self):
        self.cycles.clear()
        self._start_bin()
        self.evidence = None   # the last judgement, for the log

    def _start_bin(self):
        self.bin = None

    def update(self, active):
        """Call once per cycle, after the robot's update. active: the navigator is walking somewhere
        and wants detection. Returns True when Roz is judged stuck (once; then it starts afresh)."""
        robot = self.robot
        gait = getattr(robot, 'gait', None)
        sm = robot.sensor_manager
        imu = sm.imu
        if not active or gait is None or not robot.run_ik or imu.yaw is None or robot.forward_speed <= 0:
            if self.cycles or self.bin:
                self.reset()
            return False
        b = self.bin
        if b is None:
            b = self.bin = {'steps': 0, 'travel': 0.0, 'front': None, 'heading': imu.yaw,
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
            self.cycles.clear()
            return True
        return False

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
        if counts is not None and rng is not None and self.LEARN_PROGRESS[0] <= rng <= self.LEARN_PROGRESS[1] \
                and not self.FLOW_MM_PER_COUNT:
            self._learn_flow(counts / (rng * travel))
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
        votes = [v for _, v in votes]
        return 'stuck' in votes and 'moving' not in votes

    def _learn_flow(self, counts_per_mm):
        """Counts per mm, from windows where the range shows how far Roz really walked."""
        self.flow_samples.append(counts_per_mm)
        del self.flow_samples[:-20]

    @property
    def flow_counts_per_mm(self):
        """The learned flow scale: the median of the recent samples, or None until there are enough."""
        if len(self.flow_samples) < self.LEARN_MIN:
            return None
        ordered = sorted(self.flow_samples)
        return ordered[len(ordered) // 2]


class Escape:
    """Takes over driving for a few seconds to get clear, then hands back (finished becomes True)."""
    BACKUP_SPEED = 60        # forward_speed while backing up (150 mm/s)
    BACKUP_MM = 150          # per level
    LOOK_MS = 600            # standing still before reading the ranges (the 5-reading averages settle)
    TURN_SPEED = 0.5
    DETOUR_SPEED = 60
    REPEAT_RADIUS = 400      # mm: stuck again within this of an earlier spot counts as the same trap
    BOXED_IN = 400           # mm: if every direction looked at is nearer than this, turn round
    MAX_LEVEL = 3

    def __init__(self, robot, level=0, detour_mm=0):
        self.robot = robot
        self.level = level
        self.detour_mm = detour_mm * (1 + level)
        self.finished = False
        self.origin = None
        self.target_heading = None
        self.stop_state = State('Stuck: Stop', 'Stuck', enter=self.enter_stop, update=self.handle_stop)
        self.back_up_state = State('Stuck: Back Up', 'BackUp', enter=self.enter_back_up, update=self.handle_back_up)
        self.look_state = State('Stuck: Look', 'Look', enter=robot.stop, update=self.handle_look)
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

    def enter_stop(self):
        self.robot.stop()

    def handle_stop(self):
        if self.stop_state.elapsed_time() > 200:
            self.state_machine.transition_to(self.back_up_state)

    def enter_back_up(self):
        self.origin = self.robot.location
        self.robot.rotation_speed = 0
        self.robot.forward_speed = -self.BACKUP_SPEED

    def handle_back_up(self):
        if self._travelled() >= self.BACKUP_MM * (1 + self.level) or self.back_up_state.elapsed_time() > 5000:
            self.state_machine.transition_to(self.look_state)

    def handle_look(self):
        if self.look_state.elapsed_time() < self.LOOK_MS:
            return
        robot = self.robot
        sm = robot.sensor_manager
        looks = {-90: sm.left_range.range, -45: sm.front_left_range.range, 45: sm.front_right_range.range,
                 90: sm.right_range.range}
        if self.level >= 1:     # the same trap again: don't settle for a small turn
            del looks[-45], looks[45]
        best = max(looks.values())
        if best < self.BOXED_IN:
            angle = 180
        else:
            angle = random.choice([a for a, d in looks.items() if d >= best - 50])
        self.target_heading = (robot.heading + angle) % 360
        log('Escape: looked {}; turning {} to heading {}'.format(
            ', '.join('{:+d}: {}'.format(a, d) for a, d in sorted(looks.items())), angle, self.target_heading), 'Stuck')
        self.state_machine.transition_to(self.turn_state)

    def handle_turn(self):
        robot = self.robot
        diff = heading_difference(self.target_heading, robot.direct_heading)
        if abs(diff) < 5 or self.turn_state.elapsed_time() > 8000:
            robot.rotation_speed = 0
            if self.detour_mm:
                self.state_machine.transition_to(self.detour_state)
            else:
                self._finish()
            return
        speed = self.TURN_SPEED if abs(diff) > 30 else 0.2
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
        self.robot.stop()
        self.finished = True
        log('Escape: done, handing back', 'Stuck')


class StuckWatch:
    """Detection plus escape, for a navigator: remembers where Roz got stuck, to widen the escape."""

    def __init__(self, robot, detour_mm=0):
        self.robot = robot
        self.detector = StuckDetector(robot)
        self.detour_mm = detour_mm
        self.escape = None
        self.spots = []     # dead-reckoned places Roz got stuck
        self.episodes = 0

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
            return False
        return True

    def check(self, active):
        """Call after the navigator's own update. Returns True if Roz is stuck: the escape has
        started, and has already taken this cycle's speeds over."""
        if not self.detector.update(active):
            return False
        here = self.robot.location
        level = sum(1 for spot in self.spots if here.dist(spot) < Escape.REPEAT_RADIUS)
        level = min(level, Escape.MAX_LEVEL)
        self.spots.append(here)
        self.episodes += 1
        ev = self.detector.evidence
        log('Stuck (episode {}, level {}): gait walked {} mm over {} cycles, turn {}, pitch swing {}, roll swing {}; '
            'front {}, range progress {}; flow {} counts, scale {} per mm, progress {}; votes {}'.format(
                self.episodes, level, ev['travel'], StuckDetector.WINDOW, ev['turn'], ev['rock'], ev['roll'],
                ev.get('front', 'out of range'), ev['range'], ev.get('flow_counts'), ev.get('flow_scale'), ev['flow'],
                ', '.join(ev['votes'])), 'Stuck')
        self.escape = Escape(self.robot, level, self.detour_mm)
        self.escape.update()
        return True
