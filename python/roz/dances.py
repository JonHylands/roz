"""Dances to songs: "I'm Roz" (Jon's song, 2026-12-22), with the feet planted but for one leg
lifted and waved in the breakdown.

The phone plays the song (the web URC, js/song.js and songs/songs.json) from the tap that starts
the mission, and pauses it with the mission; the dance counts its time the same way, by the
clock, from that tap. The song's beat (110 a minute, the first downbeat 0.213 s in) and its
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
Not in the Smalltalk.
"""

import time

from .navigators import BodyPose, PoseNavigator, ease
from .support import st_round


class Timeline:
    """Poses at times in the song (s), eased from each to the next."""

    def __init__(self, bpm, first_beat_s):
        self.beat_s = 60.0 / bpm
        self.first_beat_s = first_beat_s
        self.keys = [(0.0, BodyPose(), 'Start')]

    def at(self, bar, beat=1.0):
        """The time (s) of a beat (1 = the downbeat; 2.5 = halfway through the second) of a bar."""
        return self.first_beat_s + (bar * 4 + beat - 1) * self.beat_s

    def key(self, bar, beat, label, pose=None, **values):
        """A pose to be at by bar.beat: pose plus values, or (without either) the last key's pose.
        label None keeps the last label."""
        t = self.at(bar, beat)
        last_t, last_pose, last_label = self.keys[-1]
        if t < last_t:
            raise ValueError('key at bar {} beat {} is before the last one'.format(bar, beat))
        base = pose if pose is not None else (last_pose if not values else BodyPose())
        self.keys.append((t, base + BodyPose(**values) if values else base, label or last_label))
        return self.keys[-1][1]

    def hold(self, bar, beat, label=None):
        """Stay in the last pose until bar.beat."""
        return self.key(bar, beat, label)

    def end(self):
        return self.keys[-1][0]

    def pose_at(self, t):
        """(pose, label) at song time t, or None past the last key."""
        if t > self.end():
            return None
        for (t0, p0, _), (t1, p1, label) in zip(self.keys, self.keys[1:]):
            if t <= t1:
                return p0.blend(p1, ease((t - t0) / (t1 - t0)) if t1 > t0 else 1.0), label
        return self.keys[-1][1], self.keys[-1][2]


class ImRozNavigator(PoseNavigator):
    """Dances to "I'm Roz" (the phone plays it: songs/songs.json in the web URC)."""
    name = "I'm Roz Navigator"
    BPM = 110
    FIRST_BEAT_S = 0.213
    # Roz's moves this far ahead of the song as the phone plays it (s): the phone's sound comes out
    # a little after the tap, and Roz hears of the tap a little after it and its servos lag their
    # goals. To set from a video: + if Roz is late on the beat.
    LEAD_S = 0.0
    MAX_STEP_S = 0.05       # a longer gap between updates is the mission paused: it counts as one cycle

    # The breakdown's leg lift: the body over the other three feet first (bodylimits checks the
    # balance; LF is BodyPose.FOOT_LEG: about 60 mm inside their triangle), a little low so LF still
    # reaches the floor before it lifts, the tail swung to the right, the head watching the leg.
    # (A roll toward the right put LF out of reach.)
    SHIFTED = BodyPose(forward=-50, right=40, up=-10, tail_base=25, head_yaw=-30)

    def __init__(self, robot, clock=time.monotonic):
        super().__init__(robot)
        self.clock = clock
        self.last_clock = None
        self.song_s = 0.0
        self.timeline = self.choreography()

    def song_time(self):
        now = self.clock()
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
        return pose, label, label.split(':')[0][:12], None

    # -- the dance --------------------------------------------------------------------------

    def choreography(self):
        tl = Timeline(self.BPM, self.FIRST_BEAT_S)
        self.intro(tl)
        self.verse(tl)
        self.chorus(tl, first_bar=12, size=1.0)
        self.breakdown(tl)
        self.chorus(tl, first_bar=19, size=1.25)
        self.tag(tl)
        self.outro(tl)
        return tl

    TALL = BodyPose(up=18, pitch=4, head_pitch=20)   # "ROZ!"

    def intro(self, tl):
        tl.key(0, 1, 'Intro', up=-15, head_pitch=-10)                 # the first hit: a crouch
        tl.hold(0, 3)
        tl.key(1, 1, 'Intro: Ro-oz', up=-10)
        tl.key(1, 2, None, up=-10, head_yaw=-30, head_pitch=10)       # "Ro-oz!" looking left
        tl.key(1, 3, None, up=-10)
        tl.key(1, 4, None, up=-10, head_yaw=30, head_pitch=10)        # "Ro-oz!" right
        tl.key(1, 4.25, None, up=-12, head_pitch=-5)                  # gathering...
        tl.key(2, 1, 'Intro: ROZ!', self.TALL)                        # "ROZ!"
        tl.hold(2, 3)
        tl.key(2, 4.5, 'Groove', up=-5)

    def bounce(self, tl, bar, beats, base, label, depth=10, extra=None):
        """A dip on each beat in beats, back up between."""
        for i, beat in enumerate(beats):
            down = base + BodyPose(up=-depth)
            if extra:
                down = down + extra(i)
            tl.key(bar, beat, label if i == 0 else None, down)
            tl.key(bar, beat + 0.5, None, base + (extra(i).scaled(0.5) if extra else BodyPose()))

    def verse(self, tl):
        base = BodyPose(up=-5)
        sway = lambda i: BodyPose(tail_end=25 if i % 2 else -25)
        self.bounce(tl, 3, (1, 2, 3, 4), base, 'Groove', extra=sway)
        # Four legs, three joints, sixteen servos strong: bounces, then a flex on "strong"
        self.bounce(tl, 4, (1, 2, 3), base, 'Four legs', extra=lambda i: BodyPose(head_pitch=8))
        tl.key(4, 4, None, up=10, pitch=4, head_pitch=12)
        tl.key(4, 4.5, None, base)
        # Coxa, femur, tibia, I been steppin' all along: a sway on each
        for beat, side in ((1, 1), (2, -1), (3, 1)):
            tl.key(5, beat, 'Coxa femur tibia' if beat == 1 else None, base, right=18 * side, roll=6 * side,
                   tail_end=-20 * side)
        tl.key(5, 4, None, base)
        # Head bob left (left!), head bob right (right!)
        for beat, yaw in ((1, -30), (1.5, -20), (2, -40), (3, 30), (3.5, 20), (4, 40)):
            tl.key(6, beat, 'Head bob' if beat == 1 else None, base, head_yaw=yaw,
                   head_pitch=-8 if beat % 1 else 4, yaw=yaw / 6)
        tl.key(6, 4.75, None, base)
        # Tail wag, tail wag, keep it locked in tight
        for beat, side in ((1, 1), (1.5, -1), (2, 1), (2.5, -1)):
            tl.key(7, beat, 'Tail wag' if beat == 1 else None, base, tail_base=30 * side)
        tl.key(7, 3, None, up=-18, tail_end=40)                       # locked in tight
        tl.hold(7, 4)
        tl.key(7, 4.5, None, base)
        # Step, step, FREEZE, look around, then I go
        tl.key(8, 1, 'Step step', base, forward=15, pitch=-3)
        tl.key(8, 2, None, base, forward=30, pitch=-3)
        tl.hold(8, 3, 'FREEZE')                                       # not a twitch
        tl.key(8, 3.5, 'Look around', base, forward=30, pitch=-3, head_yaw=-45)
        tl.key(8, 4.25, None, base, forward=30, pitch=-3, head_yaw=45)
        tl.key(9, 1, 'Then I go', base)
        # Five laser eyes, yeah, I see you down below: a slow scan, then a look down
        tl.key(9, 2, 'Laser eyes', base, head_yaw=-40, head_pitch=5)
        tl.key(9, 3, None, base, head_yaw=40, head_pitch=5)
        tl.key(9, 4, 'Down below', base, pitch=-6, head_pitch=-4, head_yaw=10)
        tl.hold(9, 4.75)
        # Plug me in the sun, call it basking, call it fuel: low, face up to the sun, a slow swish
        bask = BodyPose(up=-20, head_pitch=30, pitch=4)
        tl.key(10, 1.5, 'Basking', bask, tail_end=30, roll=-4)
        tl.key(10, 3, None, bask, tail_end=-30, roll=4)
        tl.key(10, 4.5, None, bask)
        # Little plastic lizard breakin' every rule!: lizard push-ups
        for beat in (1, 2, 3):
            tl.key(11, beat, 'Lizard push-ups' if beat == 1 else None, up=8, pitch=6, head_pitch=10)
            tl.key(11, beat + 0.5, None, up=-8, pitch=-2)
        tl.key(11, 4, None, up=-20, head_pitch=-12, tail_end=20)       # the drop
        tl.hold(12, 2.5, 'Silence')                                   # two silent beats, frozen

    def chorus(self, tl, first_bar, size):
        """Four lines, each from beat 3 of its bar: "I'm ROZ!" (a pop up tall, the tail flicked),
        then the line's own move."""
        k = size
        flick = (1, -1, 1, -1)
        for line, bar in enumerate(range(first_bar, first_bar + 4)):
            label = "I'm ROZ! {}".format(line + 1)
            tl.key(bar, 3.0, label, self.TALL, tail_base=20 * flick[line])
            tl.hold(bar, 4)
            nxt = bar + 1
            if line == 0:      # Sixteen servos turnin': twists
                for i, beat in enumerate((1, 1.5, 2)):
                    side = 1 if i % 2 == 0 else -1
                    tl.key(nxt, beat, 'Servos turnin', yaw=9 * k * side, head_yaw=-25 * k * side, up=5)
            elif line == 1:    # Feel the battery burnin': a shimmy
                for i, beat in enumerate((1, 1.5, 2)):
                    side = 1 if i % 2 == 0 else -1
                    tl.key(nxt, beat, 'Battery burnin', roll=5 * k * side, right=7 * k * side, tail_end=-20 * side)
            elif line == 2:    # Cold blood, hot gears!: a shiver low, then up hot
                tl.key(nxt, 1, 'Cold blood', up=-12, head_pitch=-8, tail_end=15)
                tl.key(nxt, 1.5, None, up=-12, head_pitch=-8, tail_end=-15)
                tl.key(nxt, 2, 'Hot gears', up=10 * k, pitch=4, head_pitch=15)
            else:              # Been walkin' this floor for years!: a strut
                for i, beat in enumerate((1, 1.5, 2)):
                    side = 1 if i % 2 == 0 else -1
                    tl.key(nxt, beat, 'Walkin this floor', forward=12 * k * side, pitch=-3 * side,
                           tail_base=20 * side)
            tl.key(nxt, 2.5, None, up=5)

    def breakdown(self, tl):
        """Half time from bar 16 beat 3: shift the weight, lift one leg, wave it high, STAND UP TALL."""
        s = self.SHIFTED
        tl.key(17, 1, 'Shift the weight', s)                               # 2 beats to get over
        tl.hold(17, 3)
        tl.key(18, 1, 'Lift one leg', s, foot_up=50)
        tl.key(18, 2, 'Wave it high', s, foot_up=75, foot_forward=25, head_pitch=15)
        tl.key(18, 2.5, None, s, foot_up=75, foot_forward=-15, head_pitch=15)
        tl.key(18, 3, None, s, foot_up=75, foot_forward=25, head_pitch=15)
        tl.key(18, 3.5, None, s, foot_up=60, foot_forward=0, head_pitch=5)
        tl.key(18, 4.25, 'Foot down', s)                                   # down before the weight goes back
        tl.key(19, 1, 'STAND', up=10)
        tl.key(19, 1.5, 'UP', up=25, head_pitch=10)
        tl.key(19, 2, 'TALL', up=32, head_pitch=25)
        tl.hold(19, 2.5)

    def tag(self, tl):
        """After the second chorus (bar 23 beat 3 to bar 24 beat 3): hits to a final pose."""
        tl.key(23, 3, "I'm ROZ!", self.TALL)
        tl.key(23, 4, None, up=-15, head_pitch=-5)
        tl.key(24, 1, None, self.TALL, yaw=-10, head_yaw=20)
        tl.key(24, 2, None, self.TALL, yaw=10, head_yaw=-20)
        tl.key(24, 3, 'Ta-da', up=18, pitch=5, head_pitch=25, head_yaw=15, tail_base=-30, tail_end=40)
        tl.hold(25, 1.5)

    def outro(self, tl):
        """...I'm Roz.: a nod, and back to standing."""
        tl.key(25, 2.25, "I'm Roz", up=5, head_pitch=-12, head_yaw=10)
        tl.key(25, 3, None, up=5, head_pitch=5)
        tl.key(26, 2, 'Bow out', BodyPose())
        tl.hold(26, 3)


def song_seconds(timeline):
    """How long a timeline runs (s), rounded: for the mission's description."""
    return st_round(timeline.end())
