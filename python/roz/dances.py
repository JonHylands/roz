"""Dances to songs: "I'm Roz" (Jon's song, 2026-12-22), with the feet planted but for one leg
lifted and waved in the breakdown.

The phone plays the song (the web URC, js/song.js and songs/songs.json) from the tap that starts
the mission, and pauses it with the mission; the dance counts its time the same way, by the
clock, from that tap. To move the song against the dance, songs.json's offset_ms (on the phone's
side: no restart). The song's beat (110 a minute, the first downbeat 0.213 s in) and its
sections were found from the recording (its loudness, beat by beat):

    bars 0-2    intro: hits at 0.2 and 4.6 s, "Ro-oz! Ro-oz!" between, "ROZ!"
    bar 3       the groove starts (6.8 s)
    bars 4-11   the verse, a line a bar (8.9-26.2 s)
    bar 12      two silent beats, then "I'm ROZ!" on beat 3 (27.5 s)
    12.3-16.2   the chorus: four lines, each from beat 3 of a bar
    16.3-19.2   the breakdown, half time (36.2-42.8 s)
    19.3-24.3   the chorus again (42.8 s), and a tag to 54.2 s
    bar 25      "...I'm Roz." (55.3 s); the song ends at 59.5

The timing of each line within its bar is a guess from the loudness, to check against the song.

The first version (run 2026-12-22 15:25) was muted (Jon): small moves, eased in and out. Now the
moves are about twice the size, the hits accelerate into the pose and stop dead on the beat
('pop'), and every key pose is fitted to the body's limits (bodylimits: scaled back toward
standing until clear), so the moves can aim at the edges. Not in the Smalltalk.
"""

import math
import time

from .navigators import MISSIONS, BodyPose, PoseNavigator, ease
from .support import st_round

BODY = ('forward', 'right', 'up', 'roll', 'pitch', 'yaw')
MOVES = ('head_yaw', 'head_pitch', 'tail_base', 'tail_end')
POP_HOLD = 0.15   # (at 0.3, too many hits were too quick to finish)


PATH_CHECKS = (0.25, 0.5, 0.75)   # how far along each move the dance's fit checks it too
# Servo units more than the limits' margin the dance keeps inside the interference tables: its
# moves are fast pops, with the body turning too, so the joints overshoot where they're sent. (At
# the tables' margin alone, "Laser eyes" turned the head to 15 units of where it met the LF coxa
# servo, and touched it: 2026-12-26.)
TABLE_GAP = 15
# And it keeps this far (units of femur raise, degrees of head turn) inside the raised-femur rule
# (bodylimits.held_problems): that rule is a corner, and a move can cut it between PATH_CHECKS.
HELD_SLACK = (8, 3)


def curve(name, t):
    """How far (0..1) along a move a fraction t of its time is. 'ease' slow in and out; 'pop' a
    hit and hold: still for the first POP_HOLD of the time (the last pose seen to arrive), then
    quick, slowing into the pose on the beat; 'out' starts fast and settles.

    (The first 'pop' accelerated all the way and stopped dead: the servos overshot and sprang
    back, and with the next hit starting at once no move was seen to finish (Jon, 2026-12-22).)"""
    t = min(1.0, max(0.0, t))
    if name == 'pop':
        return ease((t - POP_HOLD) / (1 - POP_HOLD)) if t > POP_HOLD else 0.0
    if name == 'out':
        return 1 - (1 - t) ** 2
    return ease(t)


class Timeline:
    """Poses at times in the song (s), each move from one to the next along its curve. fit, if
    given, takes each key's pose and the last key's (where the move starts) and returns the one to
    use (one inside the limits, the move to it too) and how much of the move was kept."""

    def __init__(self, bpm, first_beat_s, fit=None):
        self.beat_s = 60.0 / bpm
        self.first_beat_s = first_beat_s
        self.fit = fit
        self.keys = [(0.0, BodyPose(), 'Start', 'ease')]
        self.fitted = []    # (label, time, how much of the asked-for move was kept)

    def at(self, bar, beat=1.0):
        """The time (s) of a beat (1 = the downbeat; 2.5 = halfway through the second) of a bar."""
        return self.first_beat_s + (bar * 4 + beat - 1) * self.beat_s

    def key(self, bar, beat, label, pose=None, curve='ease', **values):
        """A pose to be at by bar.beat: pose plus values, or (without either) the last key's pose.
        label None keeps the last label."""
        t = self.at(bar, beat)
        last_t, last_pose, last_label, _ = self.keys[-1]
        if t < last_t:
            raise ValueError('key at bar {} beat {} is before the last one'.format(bar, beat))
        if pose is None and not values:
            target = last_pose
        else:
            target = (pose or BodyPose()) + BodyPose(**values)
            if self.fit:
                fitted, kept = self.fit(target, last_pose)
                if kept < 1:
                    self.fitted.append((label or last_label, round(t, 2), kept))
                target = fitted
        self.keys.append((t, target, label or last_label, curve))
        return target

    def hold(self, bar, beat, label=None):
        """Stay in the last pose until bar.beat."""
        return self.key(bar, beat, label)

    def end(self):
        return self.keys[-1][0]

    def pose_at(self, t):
        """(pose, label) at song time t, or None past the last key."""
        if t > self.end():
            return None
        keys = self.keys
        i = getattr(self, 'cursor', 1)   # where the last call was: time mostly moves on a little
        if not 1 <= i < len(keys) or keys[i - 1][0] > t:
            i = 1
        while keys[i][0] < t:
            i += 1
        self.cursor = i
        (t0, p0, _, _), (t1, p1, label, how) = keys[i - 1], keys[i]
        return p0.blend(p1, curve(how, (t - t0) / (t1 - t0)) if t1 > t0 else 1.0), label


class ImRozNavigator(PoseNavigator):
    """Dances to "I'm Roz" (the phone plays it: songs/songs.json in the web URC)."""
    name = "I'm Roz Navigator"
    BPM = 110
    FIRST_BEAT_S = 0.213
    # Roz's moves this far ahead of the song as the phone plays it (s). Easier to set on the phone:
    # songs.json's offset_ms (js/song.js).
    LEAD_S = 0.0
    MAX_STEP_S = 0.05       # a longer gap between updates is the mission paused: it counts as one cycle

    # The breakdown's leg lift: the body over the other three feet first (bodylimits checks the
    # balance; LF is BodyPose.FOOT_LEG: about 60 mm inside their triangle), a little low so LF still
    # reaches the floor before it lifts, the tail swung to the right, the head watching the leg.
    # (A roll toward the right put LF out of reach.) Raised (leg_raise), the leg waves back at the
    # coxa, not forward: forward, it meets the head (the tables) once the head turns toward it.
    SHIFTED = BodyPose(forward=-50, right=40, up=-10, tail_base=35, head_yaw=-20)

    def __init__(self, robot, clock=None):
        super().__init__(robot)
        self.clock = clock
        self.last_clock = None
        self.song_s = 0.0
        self.timeline = self.cached_timeline(robot)

    _timelines = {}   # the choreography, fitted to a robot's limits: {limits id: Timeline}

    @classmethod
    def prepare(cls, robot):
        """Fit the choreography to Roz's limits before Roz stands up (Robot.run): a few seconds on
        the Pi, which would otherwise come after the tap that starts the song."""
        cls.cached_timeline(robot)

    @classmethod
    def cached_timeline(cls, robot):
        key = (cls, id(robot.joint_limits))
        if key not in cls._timelines:
            cls._timelines[key] = cls.__new__(cls).build_for(robot)
        timeline = cls._timelines[key]
        timeline.cursor = 1
        return timeline

    def build_for(self, robot):
        self.robot = robot
        return self.choreography()

    def song_time(self):
        """Seconds into the song: by the robot's run clock, from the tap that started the song
        (Robot.run_seconds), or without one (a mission run without the URC, the tests) counted here
        from the first cycle, a pause counting as one cycle."""
        if self.clock is None:
            run = self.robot.run_seconds()
            if run is not None:
                self.song_s = run
                return run + self.LEAD_S
        now = self.clock() if self.clock else time.monotonic()
        if self.last_clock is not None:
            step = now - self.last_clock
            self.song_s += step if step <= self.MAX_STEP_S else self.robot.CYCLE_TIME_MS / 1000
        self.last_clock = now
        return self.song_s + self.LEAD_S

    def pose_at(self, cycle):
        answer = self.timeline.pose_at(max(0.0, self.song_time()))
        if answer is None:
            return None
        pose, label = answer
        return self.governed(pose), label, label.split(':')[0][:12], None

    # Servo units a cycle the governor allows: about 1600 a second for the legs (an AX-12 runs
    # at most about 2300 unloaded), more for the lighter head and tail.
    # What the servos really manage under load (the 16:00 run's cycle log: the legs 28-32 units a
    # cycle when asked 32, the head and tail 31-34 when asked 42, the tail falling up to 177 units
    # behind): asking more only lets one servo fall behind the others, the move cut off.
    LEG_UNITS_PER_CYCLE = 27
    OTHER_UNITS_PER_CYCLE = 28

    def governed(self, target):
        """target, or the pose part of the way to it from the last one, so that no servo moves
        more than the governor allows this cycle: the hits as fast as the servos can go, every
        joint keeping pace (a leg servo falling behind the others slides its foot)."""
        robot = self.robot
        last = getattr(self, 'applied', None) or BodyPose()   # from standing: the song may be under way
        before = [s.desired_position for s in robot.servos]

        def speed(pose):   # the largest step, as a fraction of what's allowed
            pose.apply(robot)
            for leg in robot.legs:
                leg.do_ik()
            robot.head.do_ik()
            robot.tail.do_ik()
            worst = max(abs(s.desired_position - b) / (self.LEG_UNITS_PER_CYCLE if i < 12 else self.OTHER_UNITS_PER_CYCLE)
                        for i, (s, b) in enumerate(zip(robot.servos, before)))
            return worst

        pose, fraction = target, 1.0
        for _ in range(4):   # the pose isn't linear in the joints: check again after each cut
            worst = speed(pose)
            if worst <= 1:
                break
            fraction *= 0.97 / worst
            pose = last.blend(target, fraction)
        for s, position in zip(robot.servos, before):
            s.desired_position = position
        self.applied = pose
        return pose

    # -- fitting the moves to the limits --------------------------------------------------------

    def make_fit(self):
        """A Timeline fit: the pose as asked if it's clear (roz/bodylimits.py), else its body
        moves scaled back toward standing (and the head raised if the nose needs it) until clear;
        if the head or tail is the trouble (a head pitched up has little yaw: the tables), those
        are scaled back with the body. The foot and leg moves are kept. The move to it from the
        last key is checked too (PATH_CHECKS of the way, and where its head pitch crosses a
        measured Head Pitch row): since the Head Yaw tables were measured
        near level (2026-12-25), level is the head's tightest pitch (its edge meets the front
        coxa servo; a little up it goes over), so a head bob from pitched up to down, turned,
        meets the coxa on the way through."""
        from . import bodylimits
        robot = self.robot
        from .limits import JointLimits
        limits = robot.joint_limits or bodylimits.estimated_limits(robot)
        limits = JointLimits(dict(limits.data, table_margin=limits.table_margin + TABLE_GAP,
                                  held_slack=HELD_SLACK))

        def scaled(pose, k, fields):
            values = {n: getattr(pose, n) * (k if n in fields else 1) for n in BodyPose.FIELDS}
            return bodylimits.lift_head(BodyPose(**values))

        start = [BodyPose()]
        # The Head Pitch rows of the measured tables, in BodyPose degrees: the tables are linear
        # between them, so a move is tightest where its head pitch crosses one (checked there).
        rows = sorted({(p['at']['Head Pitch'] - robot.head.PITCH_CENTRE) * BodyPose.DEGREES_PER_UNIT
                       for table in getattr(limits, 'tables', []) if 'Head Pitch' in table['blockers']
                       for p in table['points']})

        def along(a, b):
            crossings = [(row - a.head_pitch) / (b.head_pitch - a.head_pitch) for row in rows
                         if min(a.head_pitch, b.head_pitch) < row < max(a.head_pitch, b.head_pitch)]
            return sorted(set(PATH_CHECKS) | set(crossings))

        def bad(pose):
            return any(bodylimits.problems(robot, limits, p)
                       for p in [pose] + [start[0].blend(pose, t) for t in along(start[0], pose)])

        def shrink(pose, fields):
            lo, hi = 0.0, 1.0
            for _ in range(8):
                mid = (lo + hi) / 2
                if bad(scaled(pose, mid, fields)):
                    hi = mid
                else:
                    lo = mid
            lo *= 0.92   # short of the edge, so the moves between fitted poses stay clear too
            return scaled(pose, lo, fields), round(lo, 2)

        def fit(pose, previous=None):
            start[0] = previous or BodyPose()
            with bodylimits.opened(robot):
                if not bad(scaled(pose, 1, BODY)):
                    return scaled(pose, 1, BODY), 1.0
                if not bad(scaled(pose, 0, BODY)):
                    return shrink(pose, BODY)
                return shrink(pose, BODY + MOVES)   # the head or tail is the trouble: all of it
        return fit

    # -- the dance ------------------------------------------------------------------------------

    def choreography(self):
        tl = Timeline(self.BPM, self.FIRST_BEAT_S, fit=self.make_fit())
        self.intro(tl)
        self.verse(tl)
        self.chorus(tl, first_bar=12, size=1.0)
        self.breakdown(tl)
        self.chorus(tl, first_bar=19, size=1.3)
        self.tag(tl)
        self.outro(tl)
        return tl

    TALL = BodyPose(up=30, pitch=8, head_pitch=35, tail_end=0)   # "ROZ!"
    LOW = BodyPose(up=-30, head_pitch=-10)

    def intro(self, tl):
        tl.key(0, 1, 'Intro', self.LOW, curve='pop')                        # the first hit
        tl.hold(0, 3)
        # Each "Ro-oz!" rises out of a dip into the look: turned while low, the head meets the raised
        # front femurs (bodylimits.held_problems, 2026-12-26), so it turns as the body comes up.
        tl.key(1, 1, 'Intro: Ro-oz', up=-15)
        tl.key(1, 2, None, up=0, head_yaw=-55, head_pitch=20, yaw=-12, curve='pop')     # "Ro-oz!" left
        tl.key(1, 3, None, up=-15)
        tl.key(1, 4, None, up=0, head_yaw=55, head_pitch=20, yaw=12, curve='pop')       # "Ro-oz!" right
        tl.key(1, 4.5, None, self.LOW, up=-5)                              # gathering...
        tl.key(2, 1, 'Intro: ROZ!', self.TALL, tail_base=40, curve='pop')  # "ROZ!"
        tl.hold(2, 3)
        tl.key(2, 4.5, 'Groove', up=-5)

    def bounce(self, tl, bar, beats, base, label, depth=22, extra=None):
        """A hard dip on each beat in beats, back up between."""
        for i, beat in enumerate(beats):
            down = base + BodyPose(up=-depth) + (extra(i) if extra else BodyPose())
            tl.key(bar, beat, label if i == 0 else None, down, curve='pop')
            tl.key(bar, beat + 0.5, None, base + (extra(i).scaled(0.5) if extra else BodyPose()), curve='out')

    def verse(self, tl):
        base = BodyPose(up=-5)
        sway = lambda i: BodyPose(tail_end=50 if i % 2 else -50, head_yaw=15 if i % 2 else -15)
        self.bounce(tl, 3, (1, 2, 3, 4), base, 'Groove', extra=sway)
        # Four legs, three joints, sixteen servos strong: bounces with a nod, a flex on "strong"
        self.bounce(tl, 4, (1, 2, 3), base, 'Four legs', extra=lambda i: BodyPose(head_pitch=-15, pitch=-4))
        tl.key(4, 4, None, up=28, pitch=10, head_pitch=35, curve='pop')
        tl.key(4, 4.5, None, base)
        # Coxa, femur, tibia, I been steppin' all along: a hit to each side, a body roll on 4
        for beat, side in ((1, 1), (2, -1), (3, 1)):
            tl.key(5, beat, 'Coxa femur tibia' if beat == 1 else None, base, right=40 * side, roll=12 * side,
                   tail_end=-50 * side, head_yaw=-20 * side, curve='pop')
        tl.key(5, 3.75, None, base, right=-25, roll=-8, up=-15)
        tl.key(5, 4.5, None, base, right=-25, roll=-8, up=15, curve='out')
        # Head bob left (left!), head bob right (right!): the head snaps out, the body twists with it
        for beat, yaw in ((1, -50), (1.5, -30), (2, -60), (3, 50), (3.5, 30), (4, 60)):
            tl.key(6, beat, 'Head bob' if beat == 1 else None, base, head_yaw=yaw, yaw=yaw / 3.5,
                   head_pitch=-15 if beat % 1 else 10, up=-12 if beat % 1 else 0, curve='pop')
        tl.key(6, 4.6, None, base)
        # Tail wag, tail wag, keep it locked in tight
        for beat, side in ((1, 1), (1.5, -1), (2, 1), (2.5, -1)):
            tl.key(7, beat, 'Tail wag' if beat == 1 else None, base, tail_base=40 * side, tail_end=-30 * side,
                   roll=-6 * side, curve='pop')
        tl.key(7, 3, None, up=-35, tail_end=90, tail_base=-20, head_pitch=-10, curve='pop')   # locked in tight
        tl.hold(7, 4)
        tl.key(7, 4.5, None, base)
        # Step, step, FREEZE, look around, then I go
        # The lunge goes forward more than down: a body pitched nose down or low raises the front
        # femurs (pitch -10 alone, ~75 units), up into the turned head's path, where the Head Yaw
        # tables weren't measured (bodylimits.held_problems; forward -10/-15 down hit: 2026-12-26).
        tl.key(8, 1, 'Step step', base, forward=35, pitch=-2, up=-2, curve='pop')
        tl.key(8, 2, None, base, forward=70, pitch=-3, up=-3, curve='pop')
        tl.hold(8, 3, 'FREEZE')                                       # not a twitch
        tl.key(8, 3.5, 'Look around', base, forward=70, pitch=-3, up=-3, head_yaw=-60, head_pitch=15, curve='pop')
        tl.key(8, 4.25, None, base, forward=70, pitch=-3, up=-3, head_yaw=60, head_pitch=15, curve='pop')
        tl.key(9, 1, 'Then I go', base, forward=-20, curve='out')
        # Five laser eyes, yeah, I see you down below: a scan, then a look down
        tl.key(9, 2, 'Laser eyes', base, head_yaw=-55, head_pitch=10, yaw=-15)
        tl.key(9, 3, None, base, head_yaw=55, head_pitch=10, yaw=15)
        tl.key(9, 4, 'Down below', base, pitch=-15, forward=30, head_pitch=-5, head_yaw=15, curve='pop')
        tl.hold(9, 4.75)
        # Plug me in the sun, call it basking, call it fuel: flat to the floor, face to the sun (the
        # body level: nose up, the tail swishing past straight back would reach the floor)
        bask = BodyPose(up=-35, head_pitch=55)
        tl.key(10, 1.5, 'Basking', bask, tail_end=60, roll=-10)
        tl.key(10, 3, None, bask, tail_end=-60, roll=10)
        tl.key(10, 4.5, None, bask)
        # Little plastic lizard breakin' every rule!: lizard push-ups, big
        for beat in (1, 2, 3):
            tl.key(11, beat, 'Lizard push-ups' if beat == 1 else None, up=25, pitch=14, head_pitch=30, curve='pop')
            tl.key(11, beat + 0.5, None, up=-25, pitch=-4, head_pitch=0, curve='out')
        tl.key(11, 4, None, up=-40, head_pitch=-10, tail_end=60, curve='pop')      # the drop
        tl.hold(12, 2.4, 'Silence')                                                # two silent beats, frozen

    def chorus(self, tl, first_bar, size):
        """Four lines, each from beat 3 of its bar: "I'm ROZ!" (a pop up tall, the tail flicked),
        then the line's own move."""
        k = size
        flick = (1, -1, 1, -1)
        for line, bar in enumerate(range(first_bar, first_bar + 4)):
            label = "I'm ROZ! {}".format(line + 1)
            tl.key(bar, 3.0, label, self.TALL, tail_base=45 * flick[line], head_yaw=-20 * flick[line], curve='pop')
            tl.hold(bar, 4)
            nxt = bar + 1
            # (The half-beat moves are as big as the servos can finish in time: a move that
            # completes reads bigger than a larger one cut short.)
            if line == 0:      # Sixteen servos turnin': twists
                for i, beat in enumerate((1, 1.5, 2)):
                    side = 1 if i % 2 == 0 else -1
                    tl.key(nxt, beat, 'Servos turnin', yaw=12 * k * side, head_yaw=-30 * side, up=5,
                           tail_base=-30 * side, curve='pop')
            elif line == 1:    # Feel the battery burnin': a shimmy
                for i, beat in enumerate((1, 1.5, 2)):
                    side = 1 if i % 2 == 0 else -1
                    tl.key(nxt, beat, 'Battery burnin', roll=8 * k * side, right=15 * k * side,
                           tail_end=-35 * side, head_yaw=15 * side, curve='pop')
            elif line == 2:    # Cold blood, hot gears!: a shiver low, then up hot
                tl.key(nxt, 1, 'Cold blood', up=-30, head_pitch=-10, tail_end=40, curve='pop')
                tl.key(nxt, 1.5, None, up=-30, head_pitch=-10, tail_end=-40, curve='pop')
                tl.key(nxt, 2, 'Hot gears', up=25 * k, pitch=10, head_pitch=40, curve='pop')
            else:              # Been walkin' this floor for years!: a strut
                for i, beat in enumerate((1, 1.5, 2)):
                    side = 1 if i % 2 == 0 else -1
                    tl.key(nxt, beat, 'Walkin this floor', forward=30 * k * side, pitch=-7 * side, up=-10,
                           tail_base=40 * side, head_yaw=-25 * side, curve='pop')
            tl.key(nxt, 2.5, None, up=-10, curve='out')

    def breakdown(self, tl):
        """Half time from bar 16 beat 3: shift the weight, lift one leg (the foot up, then the whole
        leg swung up to point almost straight up: Jon), wave it high, STAND UP TALL."""
        s = self.SHIFTED
        # (The words come a bar later than the first version had them: it waved during "lift one
        # leg" and put the leg down during "wave it high" (Jon).)
        tl.key(16, 4.5, 'Shift the weight', s)                             # over in 1.5 beats
        tl.hold(17, 4.5)
        tl.key(18, 1, 'Lift one leg', s, foot_up=60, head_pitch=15, curve='out')
        tl.key(18, 2, None, s, foot_up=60, leg_raise=1, head_pitch=30, curve='out')
        tl.hold(18, 2.5)
        for beat in (3, 3.5, 4):                                           # "Wave it high"
            tl.key(18, beat, 'Wave it high' if beat == 3 else None, s, foot_up=60, leg_raise=1,
                   leg_wave=-35 if beat % 1 == 0 else 0, head_pitch=35, curve='pop')
        tl.key(18, 4.5, 'Leg down', s, foot_up=60, up=-25)                 # and crouch, for STAND
        tl.key(19, 1, 'STAND', s, up=10, head_pitch=25, curve='pop')       # the foot down, the weight
        tl.key(19, 1.5, 'UP', up=20, head_pitch=20, curve='pop')           # back with UP
        tl.key(19, 2, 'TALL', up=40, head_pitch=40, tail_end=60, curve='pop')
        tl.hold(19, 2.5)

    def tag(self, tl):
        """After the second chorus (bar 23 beat 3 to bar 24 beat 3): hits to a final pose."""
        tl.key(23, 3, "I'm ROZ!", self.TALL, curve='pop')
        tl.key(23, 4, None, self.LOW, curve='pop')
        tl.key(24, 1, None, self.TALL, yaw=-18, head_yaw=50, tail_base=40, curve='pop')
        tl.key(24, 2, None, self.TALL, yaw=18, head_yaw=-50, tail_base=-40, curve='pop')
        tl.key(24, 3, 'Ta-da', up=30, pitch=10, head_pitch=40, head_yaw=25, tail_base=-45, tail_end=80, curve='pop')
        tl.hold(25, 1)

    def outro(self, tl):
        """...I'm Roz.: the head lift of every other "I'm ROZ!" (Jon: the last one had a nod instead),
        held, and back to standing."""
        tl.key(25, 1.75, None, up=-10, head_pitch=-20)                    # down, to lift from
        tl.key(25, 2.25, "I'm Roz", self.TALL, curve='pop')
        tl.hold(25, 4)
        tl.key(26, 2, 'Bow out', BodyPose())
        tl.hold(26, 3)


def song_seconds(timeline):
    """How long a timeline runs (s), rounded: for the mission's description."""
    return st_round(timeline.end())


MISSIONS["I'm Roz"] = ImRozNavigator
