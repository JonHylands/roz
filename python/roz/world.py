"""A 2D world for the simulated bus (work list task 20a).

`WorldSimInterface` is the fake bus from sim.py, but with Roz standing in a top-down world of walls
and posts (chair legs, table legs). Its true pose follows the commanded motion at the real speed
scale, each ToF reading comes from casting its cone against the world (and against the floor when
the nose dips), and pitch and roll rock with the gait. The range cones and the IMU's yaw turn
with the Head Yaw servo's goal (the IMU is in the head, as on the robot); posts count anywhere in
a cone, walls by rays across it. Everything above the bus (navigators, gait,
IK, sensors, the cycle log) runs unchanged.

Frame: the same as the robot's dead reckoning (`Point.polar(d, yaw)`): yaw 0 points along +x and yaw
90 along +y. Drawn with y down the screen, a left turn (yaw decreasing) turns anticlockwise. The
true pose starts at the world's `start`; dead reckoning starts at (0, 0) when Roz stands up.

Speed scale, from the gait (`GaitGenerator.do_step`): each foot pushes back its stride,
`forward_speed` mm and `rotation_speed` radians, over half the gait cycle, and the diagonal pairs
take turns. So the body moves a stride every half cycle (0.4 s for Amble): forward_speed 120 is
300 mm/s, and rotation_speed 0.5 is about 72 deg/s. Real
feet slip; `forward_scale` and `turn_scale` stand in for that until task 6c measures it.

Guesses, to replace with measurements (see `SimParams`): the beam's tilt, the gait's pitch and roll
rocking, stumbles and slip. Real: the sensor directions (45 degrees apart), the head height (about
95 mm) and the plan to set the ROI so the bottom of each cone is ignored (`cone_below` 0).

World files are JSON: {"name", "walls": [[x1, y1, x2, y2], ...], "posts": [[x, y, radius], ...],
"start": [x, y, yaw]}, in mm and degrees. Built in: `room`, `chairs`, `corridor`.
"""

import json
import math
import random
import struct
import time

from .log import log
from . import roi
from .sensors import HEAD_BOARD_ID, POWER_BOARD_ID, RangeSensor
from .sim import SimInterface, pack_head_version_and_flow_quality

RANGE_NAMES = ['Left', 'FrontLeft', 'Front', 'FrontRight', 'Right']
RANGE_ANGLES = [-90, -45, 0, 45, 90]   # from the heading; left is -90 (a left turn decreases yaw)
WHISKER_REGISTERS = (32, 33)           # the power board's GPIO_A5 (left) and GPIO_A6 (right)


class SimParams:
    """The model's tunable numbers. All lengths in mm, angles in degrees."""
    max_range = 1300          # VL53L1X short distance mode (head/main.py set_distance_mode(1))
    range_noise = 6           # standard deviation of each reading
    cone = 27                 # VL53L1X field of view
    cone_rays = 7             # rays cast across the cone; the nearest hit wins
    head_height = 95          # the front sensors' height above the floor (Jon: 90-100 mm)
    mount_tilt = 0            # guess: the beam centre points this far above level at pitch 0
    cone_below = 0            # how far the cone reaches below the beam centre: 13.5 for the full cone,
                              # 0 with the ROI masking off its bottom half (the plan). With 0 the floor
                              # shows ~545 mm away at pitch -10, and under 250 mm past about -22.
    rest_pitch = -2           # pitch standing still
    pitch_rock = (1.5, 6.5)   # pitch swing amplitude at speed 0 and extra at full speed (gait-locked)
    roll_rock = (0.5, 2.5)
    imu_noise = 0.6
    forward_scale = 1.0       # real distance / gait distance (slip); task 6c measures this
    turn_scale = 1.0
    stumbles_per_minute = 1.5  # a stumble holds the nose well down for a moment (phantom obstacles)
    stumble_pitch = (-28, -18)
    stumble_seconds = 0.35
    # Roz's footprint, in the body frame (x forward, y right, mm), for what can touch a wall or post:
    # the body, the head (its front 290 mm ahead of the centre, Jon), the tail (Jon: the mounting
    # plate 83 mm behind the centre, the pivots 40 and 105 mm on from it, the tip 134 mm past the second: 322 mm behind), and each leg from its coxa pivot (+-84, +-49) to
    # its foot at rest (+-124, +-149, from LEG_DEFINITIONS), as a capsule. So a chair leg can stand
    # between the front and rear legs: walking on, the rear leg hits it; backing up, the front leg
    # does. The body's width, the neck, and where on the head the range sensors sit
    # (head_forward, for the flow sensor and IMU) are guesses.
    body_box = (-110, 110, -60, 60)
    # The head, corner to corner round its outside (Jon's CAD sketch and calipers, 2026-12-29): a 60 mm circle with three
    # slices out of it, 117.75 mm across at the ears and 100.5 front to back, but only 42 across the nose.
    head_outline = ((189.5, -44.3), (218.4, -58.875), (290, -19), (290, 19), (218.4, 58.875), (189.5, 44.3))
    neck = ((110, 0), (180, 0))
    tail = ((-83, 0), (-188, 0), (-322, 0))    # mounting plate, the Tail End pivot, tip (Jon; Tail Base
                                               # pivots at -123, and stays centred)
    tail_radius = 15
    tail_curl_units = 240     # the sim curls the tail's last segment sideways while turning in place
                              # (RobotTail.CURL_UNITS, the same on the robot): a full curl lifts it
                              # clear of the floor plan
    legs = (((84, -49), (124, -149)), ((84, 49), (124, 149)),
            ((-84, -49), (-124, -149)), ((-84, 49), (-124, 149)))
    leg_names = ('front left leg', 'front right leg', 'rear left leg', 'rear right leg')
    leg_radius = 14
    snag = 0.3                # touching something, a move must take that part away by this much of its
                              # length; sliding along it (or into it) is blocked: legs snag on posts
    head_forward = 270        # mm ahead of the body centre: the head's flow sensor and IMU
    # Where the range sensors are (Jon's CAD drawing, 2026-12-29): L, FL, F, FR, R, mm ahead and right of the middle of the
    # head, which is head_middle ahead of the point it turns about, which is head_pivot ahead of the body's centre.
    sensor_places = ((9.0, -22.9), (28.7, -12.5), (53.0, 0.0), (28.7, 12.5), (9.0, 22.9))
    head_pivot = 110
    head_middle = 115
    flow_counts_per_mm = 1.0  # guess; task 7
    flow_bob = 1.0            # the head's pitching sweeps the floor under the flow sensor: head_height x
                              # pitch change (radians) mm of apparent motion, times this (guess)
    flow_noise = 0.5          # counts per 20 ms step, standard deviation (guess)
    # The whiskers (planned 2026-12-23): an Omron D2F-01L microswitch on each side, its lever in the
    # pocket between the neck and the front leg, where chair legs hook Roz. Wired ground-signal to
    # the power board's GPIO_A5 (left, register 32) and GPIO_A6 (right, 33), pressed reads 0. A
    # lever is pressed when a post or wall reaches it; it isn't part of the footprint (it gives).
    # Mounted on the side of each front coxa servo (fixed to the body, Jon), the lever reaching
    # forward and a little out into the pocket. The numbers are a guess, kept clear of the front
    # leg's swing (its capsule at full forward stride) and the neck.
    whiskers = (((110, -50), (150, -65)), ((110, 50), (150, 65)))
    whisker_names = ('left', 'right')


def _box(x1, y1, x2, y2):
    return [[x1, y1, x2, y1], [x2, y1, x2, y2], [x2, y2, x1, y2], [x1, y2, x1, y1]]


def _chair(x, y, size=420, leg=15):
    h = size / 2
    return [[x - h, y - h, leg], [x + h, y - h, leg], [x - h, y + h, leg], [x + h, y + h, leg]]


def _table(x, y, length, width, leg=20):
    """A table's (or desk's) four legs, centred on (x, y), length along x."""
    hx, hy = length / 2 - 40, width / 2 - 40       # legs set 40 mm in from the edges
    return [[x - hx, y - hy, leg], [x + hx, y - hy, leg], [x - hx, y + hy, leg], [x + hx, y + hy, leg]]


def house_world():
    """8 m x 6 m: a living room in the top-left corner (4.5 x 3.5 m), and an L-shaped room that wraps
    round it, with a 900 mm doorway in each leg of the L.

    - Living room: a sofa against the left wall, a coffee table (four legs), an armchair in the
      corner, a floor lamp.
    - The L's right leg (x 4.5-8 m): a dining table with four chairs, a kitchen counter along the
      right wall, a plant pot.
    - The L's bottom leg (y 3.5-6 m): a bookshelf along the bottom wall, a desk (four legs) with a
      desk chair, a waste bin.
    """
    walls = _box(0, 0, 8000, 6000)
    # The living room's right wall (x 4500), a doorway at y 1200-2100, and its bottom wall (y 3500),
    # a doorway at x 1800-2700.
    walls += [[4500, 0, 4500, 1200], [4500, 2100, 4500, 3500],
              [0, 3500, 1800, 3500], [2700, 3500, 4500, 3500]]
    walls += _box(200, 800, 1000, 2600)          # sofa
    walls += _box(3400, 250, 4250, 1000)         # armchair
    walls += _box(7400, 2600, 7950, 5000)        # kitchen counter
    walls += _box(500, 5600, 2500, 5950)         # bookshelf
    posts = _table(2150, 1550, 900, 500, leg=18)          # coffee table
    posts += [[4100, 3150, 120]]                          # floor lamp base
    posts += _table(6300, 1500, 1600, 900)                # dining table
    posts += _chair(5900, 750) + _chair(6700, 750) + _chair(5900, 2250) + _chair(6700, 2250)
    posts += [[5200, 5300, 160]]                          # plant pot
    posts += _table(3400, 4600, 1400, 700)                # desk
    posts += _chair(3400, 5250, size=450)                 # desk chair
    posts += [[800, 4200, 130]]                           # waste bin
    return {'name': 'house', 'start': [2600, 2700, 0], 'walls': walls, 'posts': posts}


WORLDS = {
    'room': {
        'name': 'room', 'start': [900, 2400, -60],
        'walls': _box(0, 0, 4200, 3300) + _box(2600, 1900, 3500, 2500),   # and a sofa
        'posts': [],
    },
    'chairs': {
        # A kitchen: a table with four legs and four chairs round it, a doorway to a hall.
        'name': 'chairs', 'start': [700, 2600, -30],
        'walls': [[0, 0, 4500, 0], [4500, 0, 4500, 1400], [4500, 2300, 4500, 3600], [4500, 3600, 0, 3600],
                  [0, 3600, 0, 0], [4500, 1400, 6500, 1400], [4500, 2300, 6500, 2300], [6500, 1400, 6500, 2300]],
        'posts': [[1800, 1300, 25], [2900, 1300, 25], [1800, 2100, 25], [2900, 2100, 25]]
                 + _chair(2350, 800) + _chair(2350, 2600) + _chair(1300, 1700) + _chair(3400, 1700),
    },
    'house': house_world(),
    'corridor': {
        # 6 m straight, 1.2 m wide: for heading drift and Straight runs.
        'name': 'corridor', 'start': [500, 600, 0],
        'walls': _box(0, 0, 6000, 1200), 'posts': [],
    },
}


def load_world(name_or_path):
    if name_or_path in WORLDS:
        return json.loads(json.dumps(WORLDS[name_or_path]))
    with open(name_or_path) as f:
        world = json.load(f)
    world.setdefault('name', name_or_path)
    world.setdefault('posts', [])
    world.setdefault('start', [500, 500, 0])
    return world


def ray_distance(world, x, y, angle_deg):
    """Distance from (x, y) along `angle_deg` (this module's frame) to the nearest wall or post."""
    a = math.radians(angle_deg)
    dx, dy = math.cos(a), math.sin(a)
    best = math.inf
    for x1, y1, x2, y2 in world['walls']:
        ex, ey = x2 - x1, y2 - y1
        denom = dx * ey - dy * ex
        if abs(denom) < 1e-12:
            continue
        t = ((x1 - x) * ey - (y1 - y) * ex) / denom
        u = ((x1 - x) * dy - (y1 - y) * dx) / denom
        if t > 0 and 0 <= u <= 1 and t < best:
            best = t
    for px, py, r in world['posts']:
        fx, fy = x - px, y - py
        b = fx * dx + fy * dy
        c = fx * fx + fy * fy - r * r
        disc = b * b - c
        if disc >= 0:
            t = -b - math.sqrt(disc)
            if 0 < t < best:
                best = t
    return best


def clearance(world, x, y):
    """Distance from (x, y) to the nearest wall or post edge."""
    best = math.inf
    for x1, y1, x2, y2 in world['walls']:
        ex, ey = x2 - x1, y2 - y1
        length2 = ex * ex + ey * ey
        u = 0 if length2 == 0 else max(0, min(1, ((x - x1) * ex + (y - y1) * ey) / length2))
        best = min(best, math.hypot(x - x1 - u * ex, y - y1 - u * ey))
    for px, py, r in world['posts']:
        best = min(best, math.hypot(x - px, y - py) - r)
    return best


def _seg_point(ax, ay, bx, by, px, py):
    """Distance from point p to segment ab."""
    ex, ey = bx - ax, by - ay
    l2 = ex * ex + ey * ey
    u = 0 if l2 == 0 else max(0, min(1, ((px - ax) * ex + (py - ay) * ey) / l2))
    return math.hypot(px - ax - u * ex, py - ay - u * ey)


def _seg_seg(a, b, c, d):
    """Distance between segments ab and cd; if they cross, minus how far the shorter end of ab pokes
    through cd (so backing a part out of a wall counts as getting clearer)."""
    def cross(o, p, q):
        return (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
    d1, d2, d3, d4 = cross(c, d, a), cross(c, d, b), cross(a, b, c), cross(a, b, d)
    if ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0)):
        return -min(_seg_point(*c, *d, *a), _seg_point(*c, *d, *b))
    return min(_seg_point(*c, *d, *a), _seg_point(*c, *d, *b), _seg_point(*a, *b, *c), _seg_point(*a, *b, *d))


def footprint_parts(p, x, y, yaw, feet=None, tail_curl=0.0):
    """Roz's footprint at a pose, in the world: (name, segments, radius) for the body and head
    (their outlines, radius 0) and each leg. feet: (dx, dy), how far each foot reaches either side
    of its rest position over the gait cycle (half the stride: about +-60 mm at full speed). A leg
    covers that whole reach, so a post anywhere in it snags the leg: a real foot that meets a post
    stops against it and meets it again every cycle, rather than swinging through."""
    a = math.radians(yaw)
    ca, sa = math.cos(a), math.sin(a)

    def w(bx, by):
        return (x + bx * ca - by * sa, y + bx * sa + by * ca)

    parts = []
    x0, x1, y0, y1 = p.body_box
    for name, corners in (('body', ((x0, y0), (x1, y0), (x1, y1), (x0, y1))), ('head', p.head_outline)):
        c = [w(*corner) for corner in corners]
        parts.append((name, [(c[i], c[(i + 1) % len(c)]) for i in range(len(c))], 0.0))
    parts.append(('neck', [(w(*p.neck[0]), w(*p.neck[1]))], 20))
    base, joint, tip = p.tail
    # The last segment bends sideways at Tail End, toward the inside of a turn in place: tail_curl
    # -1 (left) .. 1 (right), tail_curl_units of servo travel (300 / 1024 degrees each) when full.
    bend = math.radians(tail_curl * p.tail_curl_units * 300 / 1024)
    vx, vy = tip[0] - joint[0], tip[1] - joint[1]     # pointing back; a right bend swings it to +y
    end = (joint[0] + vx * math.cos(bend) + vy * math.sin(bend), joint[1] - vx * math.sin(bend) + vy * math.cos(bend))
    parts.append(('tail', [(w(*base), w(*joint)), (w(*joint), w(*end))], p.tail_radius))
    fx, fy = feet if feet else (0, 0)
    for name, (s0, s1) in zip(p.leg_names, p.legs):
        back, front = w(s1[0] - fx, s1[1] - fy), w(s1[0] + fx, s1[1] + fy)
        parts.append((name, [(w(*s0), back), (w(*s0), front), (back, front)], p.leg_radius))
    return parts


def _inside(segments, px, py):
    """Is the point inside the closed outline (convex, given as its edges)?"""
    signs = [((b[0] - a[0]) * (py - a[1]) - (b[1] - a[1]) * (px - a[0])) > 0 for a, b in segments]
    return all(signs) or not any(signs)


def footprint_margin(world, p, x, y, yaw, feet=None, tail_curl=0.0):
    """How clear Roz's footprint is at a pose: (margin mm, part, thing) for the tightest spot; a
    negative margin means a part is into a wall or post."""
    parts = footprint_parts(p, x, y, yaw, feet, tail_curl)
    best = (math.inf, None, None)
    for i, (px, py, r) in enumerate(world['posts']):
        for name, segs, radius in parts:
            near = min(_seg_point(*a, *b, px, py) for a, b in segs) - r - radius
            if radius == 0 and _inside(segs, px, py):
                near = -r
            if near < best[0]:
                best = (near, name, 'post {} at {:.0f}, {:.0f}'.format(i, px, py))
    for x1, y1, x2, y2 in world['walls']:
        for name, segs, radius in parts:
            near = min(_seg_seg(a, b, (x1, y1), (x2, y2)) for a, b in segs) - max(radius, 0.5)
            if near < best[0]:
                best = (near, name, 'a wall')
    return best


def footprint_hit(world, p, x, y, yaw, feet=None, tail_curl=0.0):
    """What Roz's footprint touches at a pose: None, or (part name, what it touches)."""
    margin, part, thing = footprint_margin(world, p, x, y, yaw, feet, tail_curl)
    return None if margin >= 0 else (part, thing)


class WorldSim:
    """Roz's true pose in a world, and what its sensors see. Independent of the bus and the clock."""

    def __init__(self, world='room', params=None, seed=None):
        self.world = load_world(world) if isinstance(world, str) else world
        self._walls_only = {'walls': self.world['walls'], 'posts': []}
        self.p = params or SimParams()
        self.rng = random.Random(seed)
        self.x, self.y, self.yaw = (float(v) for v in self.world['start'])
        self.t = 0.0
        self.pitch, self.roll = float(self.p.rest_pitch), 0.0
        self.flow = [0.0, 0.0]
        self.bumps = 0             # steps that were blocked by a wall or post
        self.bumped = False        # since the last take_bumped()
        self.blocked_since = None  # when the current blocked spell started
        self.blocked_by = None     # (part, thing) that blocked it
        self.body_shift = 0.0      # mm the body is shifted forward over the feet (the scan's prepare step)
        self.feet = None           # how far the feet reach either side of rest, (dx, dy), from the gait
        self.tail_curl = 0.0       # -1 the last segment curled left .. 0 straight .. 1 curled right
        self.free_since = 0.0
        self.events = []           # things the sim did, for the log (see WorldSimInterface)
        self.stumble_until = -1.0
        self.travelled = 0.0       # true distance walked, mm
        self.whiskers_pressed = [False] * len(self.p.whiskers)   # by what, while pressed: see whisker_states
        self.whisker_since = [None] * len(self.p.whiskers)

    def step(self, dt, forward, side, rotation, gait_phase, push_s, max_forward):
        """Advance dt seconds with the commanded speeds: mm and radians per stride, where a stride takes
        push_s seconds (half the gait cycle)."""
        self.t += dt
        p = self.p
        turn = -math.degrees(rotation) / push_s * p.turn_scale * dt     # positive rotation: yaw decreases
        v_fwd = forward / push_s * p.forward_scale * dt
        v_side = side / push_s * p.forward_scale * dt
        nyaw = (self.yaw + turn) % 360
        a = math.radians(nyaw)
        dx = v_fwd * math.cos(a) - v_side * math.sin(a)
        dy = v_fwd * math.sin(a) + v_side * math.cos(a)
        if dx or dy or turn:
            # The whole move if the footprint is clear there, or if it moves clearly away from what it
            # touches (a swinging foot can come to rest against a post, and the body can still back off;
            # but a leg against a post snags rather than sliding along it); else the turn alone; else nothing.
            now = footprint_margin(self.world, p, self.x, self.y, self.yaw, self.feet, self.tail_curl)[0]
            margin, part, thing = footprint_margin(self.world, p, self.x + dx, self.y + dy, nyaw, self.feet, self.tail_curl)
            step = math.hypot(dx, dy)
            if margin >= 0 or margin >= now + p.snag * step:
                self.x, self.y, self.yaw = self.x + dx, self.y + dy, nyaw
                self.travelled += math.hypot(dx, dy)
                if self.blocked_since is not None:
                    self.events.append('free after {:.1f} s blocked'.format(self.t - self.blocked_since))
                    self.blocked_since = None
                self.flow[0] += v_fwd * p.flow_counts_per_mm
                # Turning swings the head (and the flow sensor in it) across the floor sideways.
                self.flow[1] += (v_side + math.radians(turn) * (p.head_forward + self.body_shift)) * p.flow_counts_per_mm
            else:
                turned = False
                if turn and (dx or dy):
                    m = footprint_margin(self.world, p, self.x, self.y, nyaw, self.feet, self.tail_curl)[0]
                    if m >= 0 or m > now:
                        self.yaw = nyaw
                        turned = True
                        self.flow[1] += math.radians(turn) * (p.head_forward + self.body_shift) * p.flow_counts_per_mm
                if dx or dy or not turned:     # a move, or a turn in place, that didn't happen
                    self.bumps += 1
                    self.bumped = True
                    if self.blocked_since is None:
                        self.blocked_since = self.t
                        self.blocked_by = (part, thing)
                        self.events.append('{} at {:.0f}, {:.0f} (yaw {:.0f}): {} on {}'.format(
                            'blocked' if dx or dy else 'turn blocked', self.x, self.y, self.yaw, part, thing))
        # The head: rocks once per gait cycle, harder the faster Roz walks.
        speed = min(1.0, abs(forward) / max_forward) if max_forward else 0.0
        moving = bool(forward or side or rotation)
        if moving and self.t > self.stumble_until and p.stumbles_per_minute and \
                self.rng.random() < p.stumbles_per_minute / 60.0 * dt * max(speed, 0.2):
            self.stumble_until = self.t + p.stumble_seconds
            self.stumble_pitch = self.rng.uniform(*p.stumble_pitch)
            self.events.append('stumble: nose to {:.0f} deg for {:.2f} s (floor at {:.0f} mm)'.format(
                self.stumble_pitch, p.stumble_seconds, p.head_height / math.sin(math.radians(max(1, -self.stumble_pitch - p.mount_tilt + p.cone_below)))))
        last_pitch = self.pitch
        if self.t < self.stumble_until:
            self.pitch = self.stumble_pitch + self.rng.gauss(0, 0.8)
        elif moving and gait_phase is not None:
            ph = 2 * math.pi * gait_phase
            self.pitch = p.rest_pitch + (p.pitch_rock[0] + p.pitch_rock[1] * speed) * math.sin(ph) + self.rng.gauss(0, p.imu_noise)
            self.roll = (p.roll_rock[0] + p.roll_rock[1] * speed) * math.cos(ph) + self.rng.gauss(0, p.imu_noise)
        else:
            self.pitch = p.rest_pitch + self.rng.gauss(0, p.imu_noise / 2)
            self.roll = self.rng.gauss(0, p.imu_noise / 2)
        # Flow also sees the head bob (it cancels over a gait cycle) and noise, stuck or not.
        bob = p.head_height * math.radians(self.pitch - last_pitch) * p.flow_bob
        self.flow[0] += (bob + self.rng.gauss(0, p.flow_noise)) * p.flow_counts_per_mm if moving else 0

    def cone_distance(self, angle, place, head_yaw=0.0):
        """Nearest thing in a sensor's cone, in the world: walls by casting rays across the cone (the
        nearest hit wins), posts by their angular extent, so a chair leg anywhere in the cone is seen
        (a thin post can slip between rays, which a real sensor's cone doesn't let happen). angle: from the
        body's heading; place: the sensor's, in sensor_places."""
        p = self.p
        n = max(1, p.cone_rays)
        walls = self._walls_only
        best = math.inf
        hx, hy = self.sensor_position(place, head_yaw)
        for i in range(n):
            off = 0 if n == 1 else -p.cone / 2 + p.cone * i / (n - 1)
            best = min(best, ray_distance(walls, hx, hy, self.yaw + angle + off))
        beam = self.yaw + angle
        for px, py, r in self.world['posts']:
            d = math.hypot(px - hx, py - hy)
            if d <= r:
                return 0.0
            bearing = math.degrees(math.atan2(py - hy, px - hx))
            off = abs((bearing - beam + 180) % 360 - 180)
            if off <= p.cone / 2 + math.degrees(math.asin(r / d)) and d - r < best:
                best = d - r
        return best

    def sensor_position(self, place, head_yaw=0.0):
        """Where a range sensor is in the world: it swings round with the head, and the body shift moves it too."""
        p = self.p
        b = math.radians(head_yaw)
        ahead = place[0] + p.head_middle
        bx = p.head_pivot + self.body_shift + ahead * math.cos(b) - place[1] * math.sin(b)
        by = ahead * math.sin(b) + place[1] * math.cos(b)
        a = math.radians(self.yaw)
        return self.x + bx * math.cos(a) - by * math.sin(a), self.y + bx * math.sin(a) + by * math.cos(a)

    def floor_distance(self):
        """Where the front cones' lower edge meets the floor, or inf if it points above it."""
        p = self.p
        down = -self.pitch - p.mount_tilt + p.cone_below
        if down <= 0.5:
            return math.inf
        return p.head_height / math.sin(math.radians(down))

    def ranges(self, head_yaw=0.0):
        """Raw readings for L, FL, F, FR, R, as the head board reports them. head_yaw: degrees the head
        is turned from the body's heading (positive = right); the cones turn with it."""
        p = self.p
        floor = self.floor_distance()
        out = []
        for angle, place in zip(RANGE_ANGLES, p.sensor_places):
            d = self.cone_distance(angle + head_yaw, place, head_yaw)
            if abs(angle) < 90:
                d = min(d, floor)
            if d > p.max_range:
                self.rng.uniform(-20, 20)            # (kept so seeded runs draw the same numbers as before)
                out.append(RangeSensor.NO_TARGET)    # nothing in range: the head reports no target
                continue
            d += self.rng.gauss(0, p.range_noise)
            out.append(max(1, int(round(d))))       # (0 is the old head's "no target")
        return out

    def imu(self, head_yaw=0.0):
        """Pitch, roll and yaw as the head board reports them. The IMU is in the head, so its yaw is
        the body's plus the head's (head_yaw: degrees, positive = right, which is yaw increasing)."""
        yaw = int(round(self.yaw + head_yaw + self.rng.gauss(0, self.p.imu_noise))) % 360
        return int(round(self.pitch)), int(round(self.roll)), yaw

    def nearest_thing(self):
        best = (math.inf, 'nothing')
        for i, (px, py, r) in enumerate(self.world['posts']):
            best = min(best, (math.hypot(self.x - px, self.y - py) - r, 'post {} at {:.0f}, {:.0f}'.format(i, px, py)))
        wall = clearance({'walls': self.world['walls'], 'posts': []}, self.x, self.y)
        return 'a wall' if wall <= best[0] else best[1]

    def whisker_touch(self, segment):
        """What presses a whisker lever (a body-frame segment) at the true pose: None, or a description."""
        a = math.radians(self.yaw)
        ca, sa = math.cos(a), math.sin(a)
        (x0, y0), (x1, y1) = ((self.x + bx * ca - by * sa, self.y + bx * sa + by * ca) for bx, by in segment)
        for i, (px, py, r) in enumerate(self.world['posts']):
            if _seg_point(x0, y0, x1, y1, px, py) <= r:
                return 'post {} at {:.0f}, {:.0f}'.format(i, px, py)
        for wx1, wy1, wx2, wy2 in self.world['walls']:
            if _seg_seg((x0, y0), (x1, y1), (wx1, wy1), (wx2, wy2)) <= 0.5:
                return 'a wall'
        return None

    def whiskers(self):
        """Each whisker pressed or not, now; a press and its release go in the events."""
        out = []
        for i, (name, segment) in enumerate(zip(self.p.whisker_names, self.p.whiskers)):
            touch = self.whisker_touch(segment)
            pressed = touch is not None
            if pressed and not self.whiskers_pressed[i]:
                self.whisker_since[i] = self.t
                self.events.append('{} whisker pressed by {}'.format(name, touch))
            elif self.whiskers_pressed[i] and not pressed:
                self.events.append('{} whisker released after {:.1f} s'.format(name, self.t - self.whisker_since[i]))
                self.whisker_since[i] = None
            self.whiskers_pressed[i] = pressed
            out.append(pressed)
        return out

    def take_bumped(self):
        bumped, self.bumped = self.bumped, False
        return bumped

    def pose(self):
        return [round(self.x, 1), round(self.y, 1), round(self.yaw, 1)]


class WorldSimInterface(SimInterface):
    """The fake bus, with the head board's readings coming from a WorldSim."""

    def __init__(self, robot=None, world='room', params=None, seed=None, step_seconds=None, servo_ids=range(1, 17)):
        """step_seconds: advance the world this much per head read instead of by the real clock
        (for tests that call robot.update() in a tight loop)."""
        super().__init__(robot, servo_ids)
        self.sim = WorldSim(world, params, seed)
        self.step_seconds = step_seconds
        self.last_step = None

    def _advance(self):
        if self.step_seconds is not None:
            dt = self.step_seconds
        else:
            now = time.monotonic()
            dt = 0.0 if self.last_step is None else min(0.1, now - self.last_step)
            self.last_step = now
        robot = self.robot
        if robot is None:
            return
        motion, gait = robot.motion, getattr(robot, 'gait', None)
        stepping = gait is not None and getattr(robot, 'run_ik', False)
        if stepping:
            self.sim.feet = (abs(motion.forward_speed) / 2, abs(motion.side_speed) / 2)   # half the stride
        else:
            self.sim.feet = None
        tail = getattr(robot, 'tail', None)
        if tail is not None:
            if not tail.CURL_UNITS and self.sim.p.tail_curl_units:
                tail.CURL_UNITS = self.sim.p.tail_curl_units     # this robot's tail curls, in the sim
            sim = self.sim
            fm = lambda curl: footprint_margin(sim.world, sim.p, sim.x, sim.y, sim.yaw, sim.feet, curl)[0]
            # Straightening the tail into a wall or post: it can't, so it stays as it is until
            # there's room (the real one would brush against it).
            if not (abs(tail.curl) < abs(sim.tail_curl) and fm(tail.curl) < min(0, fm(sim.tail_curl))):
                sim.tail_curl = tail.curl
        orientation = getattr(robot, 'orientation', None)
        if orientation is not None:
            self.sim.body_shift = -orientation.forward_offset   # forward_offset -75 puts the body 75 mm forward
        if stepping:
            push = gait.push_step_count * robot.CYCLE_TIME_MS / 1000.0
            phase = gait.step / gait.step_count
            self.sim.step(dt, motion.forward_speed, motion.side_speed, motion.rotation_speed,
                          phase, push, robot.MAX_FORWARD_SPEED)
        else:
            self.sim.step(dt, 0, 0, 0, None, 1.0, robot.MAX_FORWARD_SPEED)

    def head_yaw(self):
        """The head's yaw from the body's heading (degrees, positive = right), from the Head Yaw servo's
        last goal: the sim's servos get where they're told at once."""
        head = getattr(self.robot, 'head', None)
        if head is None:
            return 0.0
        return head.yaw_degrees(self.positions.get(head.joint_named('Head Yaw').servo.id, head.YAW_CENTRE))

    def read_data(self, dev_id, address, length, timeout_ms=None):
        if dev_id == POWER_BOARD_ID:
            # The whiskers on GPIO_A5 and A6 (pulled up: pressed reads 0), as of the last world step.
            table = bytearray(super().read_data(POWER_BOARD_ID, 0, 37))
            for i, pressed in enumerate(self.sim.whiskers_pressed):
                table[WHISKER_REGISTERS[i]] = 0 if pressed else 1
            return bytes(table[address:address + length])
        if dev_id != HEAD_BOARD_ID:
            return super().read_data(dev_id, address, length, timeout_ms)
        if address >= roi.ADDRESS:     # only the ROI registers (read once at start-up): no sim step
            table = bytearray(68)
            table[roi.ADDRESS:] = self.head_roi
            return bytes(table[address:address + length])
        self._advance()
        sim = self.sim
        sim.whiskers()
        for event in sim.events:
            log(event, 'Sim')
        sim.events.clear()
        table = bytearray(68)
        head_yaw = self.head_yaw()
        rng = dict(zip(RANGE_NAMES, sim.ranges(head_yaw)))
        struct.pack_into('<HHHHH', table, 26, rng['Front'], rng['FrontLeft'], rng['FrontRight'], rng['Left'], rng['Right'])
        struct.pack_into('<hhh', table, 36, *sim.imu(head_yaw))
        fx, fy = (((int(v) + 32768) % 65536) - 32768 for v in sim.flow)    # int16 accumulators, as the head board keeps them
        struct.pack_into('<hh', table, 42, fx, fy)
        pack_head_version_and_flow_quality(table, self)
        return bytes(table[address:address + length])

    # -- for the cycle log ---------------------------------------------------------

    def log_header(self):
        """Added to the cycle log's run record as `sim`: the world and the model's numbers."""
        p = self.sim.p
        params = {k: getattr(p, k) for k in dir(SimParams) if not k.startswith('_')}
        return {'world': self.sim.world, 'params': params, 'range_angles': RANGE_ANGLES}

    def log_cycle(self):
        """Fields added to each cycle record: `true`, the pose [x, y, yaw] in the world, and `bump`
        when a step was blocked by a wall or post since the last cycle; `true_whiskers`, [left, right]
        1 for pressed, while either whisker is."""
        fields = {'true': self.sim.pose()}
        if any(self.sim.whiskers_pressed):
            fields['true_whiskers'] = [int(p) for p in self.sim.whiskers_pressed]
        if self.sim.take_bumped():
            fields['bump'] = True
        return fields
