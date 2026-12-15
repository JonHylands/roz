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
from .sensors import HEAD_BOARD_ID
from .sim import SimInterface

RANGE_NAMES = ['Left', 'FrontLeft', 'Front', 'FrontRight', 'Right']
RANGE_ANGLES = [-90, -45, 0, 45, 90]   # from the heading; left is -90 (a left turn decreases yaw)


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
    body_radius = 130         # Roz can't move closer than this to a wall or post
    flow_counts_per_mm = 1.0  # guess; task 7
    flow_bob = 1.0            # the head's pitching sweeps the floor under the flow sensor: head_height x
                              # pitch change (radians) mm of apparent motion, times this (guess)
    flow_noise = 0.5          # counts per 20 ms step, standard deviation (guess)


def _box(x1, y1, x2, y2):
    return [[x1, y1, x2, y1], [x2, y1, x2, y2], [x2, y2, x1, y2], [x1, y2, x1, y1]]


def _chair(x, y, size=420, leg=15):
    h = size / 2
    return [[x - h, y - h, leg], [x + h, y - h, leg], [x - h, y + h, leg], [x + h, y + h, leg]]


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
    'corridor': {
        # 6 m straight, 1.2 m wide: for heading drift and Straight runs.
        'name': 'corridor', 'start': [300, 600, 0],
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
        self.free_since = 0.0
        self.events = []           # things the sim did, for the log (see WorldSimInterface)
        self.stumble_until = -1.0
        self.travelled = 0.0       # true distance walked, mm

    def step(self, dt, forward, side, rotation, gait_phase, push_s, max_forward):
        """Advance dt seconds with the commanded speeds: mm and radians per stride, where a stride takes
        push_s seconds (half the gait cycle)."""
        self.t += dt
        p = self.p
        turn = -math.degrees(rotation) / push_s * p.turn_scale * dt     # positive rotation: yaw decreases
        self.yaw = (self.yaw + turn) % 360
        v_fwd = forward / push_s * p.forward_scale * dt
        v_side = side / push_s * p.forward_scale * dt
        a = math.radians(self.yaw)
        dx = v_fwd * math.cos(a) - v_side * math.sin(a)
        dy = v_fwd * math.sin(a) + v_side * math.cos(a)
        if dx or dy:
            nx, ny = self.x + dx, self.y + dy
            if clearance(self.world, nx, ny) >= p.body_radius:
                self.x, self.y = nx, ny
                self.travelled += math.hypot(dx, dy)
                if self.blocked_since is not None:
                    self.events.append('free after {:.1f} s blocked'.format(self.t - self.blocked_since))
                    self.blocked_since = None
                self.flow[0] += v_fwd * p.flow_counts_per_mm
                self.flow[1] += v_side * p.flow_counts_per_mm
            else:
                self.bumps += 1
                self.bumped = True
                if self.blocked_since is None:
                    self.blocked_since = self.t
                    self.events.append('blocked at {:.0f}, {:.0f} (yaw {:.0f}): {}'.format(
                        self.x, self.y, self.yaw, self.nearest_thing()))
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

    def cone_distance(self, angle):
        """Nearest thing in a sensor's cone, in the world: walls by casting rays across the cone (the
        nearest hit wins), posts by their angular extent, so a chair leg anywhere in the cone is seen
        (a thin post can slip between rays, which a real sensor's cone doesn't let happen)."""
        p = self.p
        n = max(1, p.cone_rays)
        walls = self._walls_only
        best = math.inf
        for i in range(n):
            off = 0 if n == 1 else -p.cone / 2 + p.cone * i / (n - 1)
            best = min(best, ray_distance(walls, self.x, self.y, self.yaw + angle + off))
        beam = self.yaw + angle
        for px, py, r in self.world['posts']:
            d = math.hypot(px - self.x, py - self.y)
            if d <= r:
                return 0.0
            bearing = math.degrees(math.atan2(py - self.y, px - self.x))
            off = abs((bearing - beam + 180) % 360 - 180)
            if off <= p.cone / 2 + math.degrees(math.asin(r / d)) and d - r < best:
                best = d - r
        return best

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
        for name, angle in zip(RANGE_NAMES, RANGE_ANGLES):
            d = self.cone_distance(angle + head_yaw)
            if abs(angle) < 90:
                d = min(d, floor)
            if d > p.max_range:
                d = p.max_range + self.rng.uniform(-20, 20)    # nothing in range
            else:
                d += self.rng.gauss(0, p.range_noise)
            out.append(max(0, int(round(d))))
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
        if dev_id != HEAD_BOARD_ID:
            return super().read_data(dev_id, address, length, timeout_ms)
        self._advance()
        sim = self.sim
        for event in sim.events:
            log(event, 'Sim')
        sim.events.clear()
        table = bytearray(50)
        head_yaw = self.head_yaw()
        rng = dict(zip(RANGE_NAMES, sim.ranges(head_yaw)))
        struct.pack_into('<HHHHH', table, 26, rng['Front'], rng['FrontLeft'], rng['FrontRight'], rng['Left'], rng['Right'])
        struct.pack_into('<hhh', table, 36, *sim.imu(head_yaw))
        fx, fy = (((int(v) + 32768) % 65536) - 32768 for v in sim.flow)    # int16 accumulators, as the head board keeps them
        struct.pack_into('<hh', table, 42, fx, fy)
        return bytes(table[address:address + length])

    # -- for the cycle log ---------------------------------------------------------

    def log_header(self):
        """Added to the cycle log's run record as `sim`: the world and the model's numbers."""
        p = self.sim.p
        params = {k: getattr(p, k) for k in dir(SimParams) if not k.startswith('_')}
        return {'world': self.sim.world, 'params': params, 'range_angles': RANGE_ANGLES}

    def log_cycle(self):
        """Fields added to each cycle record: `true`, the pose [x, y, yaw] in the world, and `bump`
        when a step was blocked by a wall or post since the last cycle."""
        fields = {'true': self.sim.pose()}
        if self.sim.take_bumped():
            fields['bump'] = True
        return fields
