#!/usr/bin/env python3
"""Write a realistic sample cycle log and matching text log, for the timeline viewer.

Simulates a Random Walk run in a small room: the trot rocks the head (one rock per 0.8 s gait
cycle), and near a wall the forward ToF sees the floor at the bottom of each rock. Usually only one
or two raw readings dip under the threshold, so the 5-sample average stays above it. Once, a
stumble holds the nose down long enough for the average to drop too, and the navigator turns away
from an obstacle that isn't there (the phantom-obstacle turn).

Formats: docs/cycle-log-format.md. Standard library only. (Written before python/roz/world.py, the
simulated world that runs the real robot code; this stays as the generator of the committed sample.
Its room uses compass angles and its own guessed sensor angles; only `pos` follows the robot's frame.)

    python3 make_sample_log.py                     # 3 minutes, into viewer/samples/
    python3 make_sample_log.py --seconds 60 --out /tmp/x
"""

import argparse
import datetime
import json
import math
import os
import random

CYCLE_MS = 20
STEP_COUNT = 40                   # 0.8 s per gait cycle
MAX_FORWARD_SPEED = 120
START_FORWARD_SPEED = MAX_FORWARD_SPEED * 0.2
FRONT_OBSTACLE = 250
FRONT_CLEAR = 300
SIDE_OBSTACLE = 250
SIDE_TURN = 0.15
FRONT_TURN = 0.5
DEG_PER_S_PER_ROT = 60.0          # turn rate for a rotation speed of 1.0
HEAD_HEIGHT = 140                 # mm, ToF above the floor

SERVOS = ['LF Coxa', 'RF Coxa', 'LF Femur', 'RF Femur', 'LF Tibia', 'RF Tibia',
          'LR Coxa', 'RR Coxa', 'LR Femur', 'RR Femur', 'LR Tibia', 'RR Tibia',
          'Head Yaw', 'Tail Base', 'Tail End', 'Head Pitch']
STANDING = [598, 424, 456, 565, 429, 592, 424, 598, 456, 565, 429, 592, 511, 511, 511, 511]
RANGE_ANGLES = [-70, -35, 0, 35, 70]   # L, FL, F, FR, R, degrees from the heading
MAX_RANGE = 1400

# The room, in mm: x east, y south (so yaw 0 points to -y). Walls and one box (a sofa).
ROOM = [((0, 0), (4200, 0)), ((4200, 0), (4200, 3300)), ((4200, 3300), (0, 3300)), ((0, 3300), (0, 0)),
        ((2600, 1900), (3500, 1900)), ((3500, 1900), (3500, 2500)), ((3500, 2500), (2600, 2500)),
        ((2600, 2500), (2600, 1900))]


def st_round(x):
    """Squeak's rounded: half away from zero."""
    return int(math.floor(abs(x) + 0.5)) * (1 if x >= 0 else -1)


def ray_distance(x, y, angle_deg):
    """Distance from (x, y) along a compass angle (0 = -y) to the nearest wall, in mm."""
    dx, dy = math.sin(math.radians(angle_deg)), -math.cos(math.radians(angle_deg))
    best = float('inf')
    for (x1, y1), (x2, y2) in ROOM:
        ex, ey = x2 - x1, y2 - y1
        denom = dx * ey - dy * ex
        if abs(denom) < 1e-9:
            continue
        t = ((x1 - x) * ey - (y1 - y) * ex) / denom
        u = ((x1 - x) * dy - (y1 - y) * dx) / denom
        if t > 0 and 0 <= u <= 1:
            best = min(best, t)
    return best


class Sim:
    def __init__(self, seconds, seed, start):
        self.rng = random.Random(seed)
        self.seconds = seconds
        self.start = start
        self.ms0 = 1219482                 # the monotonic clock at the first text log line
        self.ms = self.ms0
        self.text = []                     # (ms, owner, message)
        self.cycles = []                   # cycle log records (run, c, ev, end), in order
        self.in_run = False
        # robot state
        self.x, self.y, self.yaw_true = 900.0, 2600.0, 35.0
        self.fwd, self.rot = 0.0, 0.0
        self.state = None
        self.pending = None                # a transition requested this cycle, done next cycle
        self.side_obstacle = None
        self.handling_side = False
        self.raw = [MAX_RANGE] * 5
        self.hist = [[] for _ in range(5)]
        self.yaw_hist = []
        self.pitch, self.roll, self.yaw = -2, 0, 0
        self.flow = [497, -475]
        self.flow_acc = [0.0, 0.0]
        self.pos = [0.0, 0.0]
        self.volts = 12.3
        self.stumble_until = None
        self.phantom_done = False
        self.phantom_after_ms = None

    # -- logs -----------------------------------------------------------------

    def log(self, message, owner='Robot'):
        self.text.append((self.ms, owner, message))
        if self.in_run:
            self.cycles.append({'k': 'ev', 'ms': self.ms, 'src': owner, 'msg': message})
        self.ms += 1

    def wall(self, ms):
        return self.start + datetime.timedelta(milliseconds=ms - self.ms0)

    # -- sensors ----------------------------------------------------------------

    def read_head(self, t_s, cycle_ok):
        """New IMU and ToF readings (the head board updates about every 40 ms)."""
        speed = self.fwd / MAX_FORWARD_SPEED
        phase = 2 * math.pi * t_s / (STEP_COUNT * CYCLE_MS / 1000.0)
        amp = 1.5 + 6.5 * speed
        pitch = -2 + amp * math.sin(phase) + self.rng.gauss(0, 0.6)
        if self.stumble_until is not None and self.ms < self.stumble_until:
            pitch = -13 + self.rng.gauss(0, 0.8)
        self.pitch = st_round(pitch)
        self.roll = st_round(1.2 * amp / 4 * math.cos(phase) + self.rng.gauss(0, 0.5))
        self.yaw = st_round(self.yaw_true + self.rng.gauss(0, 0.7)) % 360
        if not cycle_ok:
            return
        for i, a in enumerate(RANGE_ANGLES):
            d = ray_distance(self.x, self.y, self.yaw_true + a)
            d = min(d, MAX_RANGE + self.rng.uniform(-20, 20))
            v = d + self.rng.gauss(0, 6)
            if i in (1, 2, 3):
                # Nose down far enough: the beam's lower edge reaches the floor near a wall.
                down = -self.pitch
                if (i == 2 and d < 1000 and (down >= 12 or (down >= 8 and self.rng.random() < 0.4))) or \
                        (i != 2 and down >= 12 and d < 700):
                    floor = HEAD_HEIGHT / math.sin(math.radians(down + 22)) * self.rng.uniform(0.75, 0.95)
                    v = min(v, floor)
            self.raw[i] = max(0, st_round(v))
        for i in range(5):
            self.hist[i].append(self.raw[i])
            del self.hist[i][:-5]

    @property
    def avg(self):
        return [st_round(sum(h) / len(h)) for h in self.hist]

    @property
    def heading(self):
        return st_round(sum(self.yaw_hist) / len(self.yaw_hist))   # plain average (task 6a)

    # -- navigator (RandomWalkNavigator, as in python/roz/navigators.py) -------

    def transition(self, name):
        self.log('navigation - Transitioning from {} to {}'.format(self.state, name), 'FSM')
        self.pending = name

    def do_pending(self):
        if self.pending is None:
            return
        self.log('navigation - Exiting {}'.format(self.state), 'FSM')
        self.state = self.pending
        self.pending = None
        self.log('navigation - Entering {}'.format(self.state), 'FSM')
        if self.state == 'Walking':
            self.fwd, self.rot = START_FORWARD_SPEED, 0.0
            self.handling_side, self.side_obstacle = False, None
        elif self.state == 'Obstacle Avoidance':
            self.fwd = 0
            a = self.avg
            left, right = a[0] < SIDE_OBSTACLE, a[4] < SIDE_OBSTACLE
            if left and not right:
                self.rot = -FRONT_TURN
            elif right and not left:
                self.rot = FRONT_TURN
            else:
                self.rot = self.rng.choice([FRONT_TURN, -FRONT_TURN])

    def navigate(self):
        a = self.avg
        if self.state == 'Walking':
            self.fwd = min(self.fwd + 2, MAX_FORWARD_SPEED)
            if a[2] < FRONT_OBSTACLE:
                self.log('Avoiding front obstacle', 'Navigator')
                self.transition('Obstacle Avoidance')
                self.handling_side, self.side_obstacle = False, None
                return
            if a[4] < SIDE_OBSTACLE or a[3] < SIDE_OBSTACLE:
                self.rot, self.side_obstacle = SIDE_TURN, 'side-right'
                if not self.handling_side:
                    self.log('Avoiding right side obstacle', 'Navigator')
                    self.handling_side = True
                return
            if a[0] < SIDE_OBSTACLE or a[1] < SIDE_OBSTACLE:
                self.rot, self.side_obstacle = -SIDE_TURN, 'side-left'
                if not self.handling_side:
                    self.log('Avoiding left side obstacle', 'Navigator')
                    self.handling_side = True
                return
            self.rot, self.side_obstacle = 0.0, None
            if self.handling_side:
                self.log('Done avoiding side obstacle', 'Navigator')
                self.handling_side = False
        elif self.state == 'Obstacle Avoidance':
            if not (a[2] < FRONT_OBSTACLE or a[1] < SIDE_OBSTACLE or a[3] < SIDE_OBSTACLE):
                self.transition('Walking')

    @property
    def decision(self):
        return 'front' if self.state == 'Obstacle Avoidance' else self.side_obstacle

    # -- servo goals ------------------------------------------------------------

    def goals(self, step):
        g = list(STANDING)
        stride = self.fwd * 0.9
        turn = self.rot * 60
        for leg, (coxa, femur, tibia, offset, sign) in enumerate(
                [(0, 2, 4, 20, 1), (1, 3, 5, 0, -1), (6, 8, 10, 0, 1), (7, 9, 11, 20, -1)]):
            p = ((step + offset) % STEP_COUNT) / STEP_COUNT
            swing = p < 0.5
            swing_x = math.cos(math.pi * p * 2) if swing else -math.cos(math.pi * (p - 0.5) * 2)
            g[coxa] += st_round(sign * (stride * 0.25 * swing_x + turn))
            if swing:
                lift = math.sin(math.pi * p * 2) * 25 * (1 if self.fwd or self.rot else 0)
                g[femur] += st_round(sign * lift * 1.6)
                g[tibia] += st_round(sign * lift * 0.8)
        g[12] = 511 + st_round(self.rng.gauss(0, 0.4))
        return g

    # -- the run ----------------------------------------------------------------

    def run(self):
        rng = self.rng
        self.log('#########################################')
        self.log('ROZ - Starting run.')
        self.ms += 513
        self.log('About to stand')
        self.log('BioloidInterface transition')
        self.ms += 44
        self.log('Transitioning to a new pose: {}'.format(STANDING))
        self.log('Start positions: [600, 505, 156, 508, 237, 683, 384, 655, 283, 809, 251, 771, 609, 352, 750, 576]')
        self.ms += 1987
        self.log('Standing')
        self.log('Waiting for mission start')
        self.ms += 2504
        self.log('Got URC packet: MISSION-STARTED Wander', 'URC')
        self.log('Starting mission: Random Walk Navigator')

        # The run header goes out as the mission starts.
        self.in_run = True
        self.cycles.append({
            'k': 'run', 'version': 1, 'start': self.wall(self.ms).isoformat(timespec='seconds'),
            'ms': self.ms, 'mission': 'Wander', 'navigator': 'Random Walk Navigator', 'cycle_ms': CYCLE_MS,
            'thresholds': {'front_obstacle': FRONT_OBSTACLE, 'front_clear': FRONT_CLEAR,
                           'side_obstacle': SIDE_OBSTACLE},
            'max_forward_speed': MAX_FORWARD_SPEED, 'servos': SERVOS, 'ranges': ['L', 'FL', 'F', 'FR', 'R'],
            'gait': {'name': 'Amble', 'step_count': STEP_COUNT, 'lift_height': 25}})
        self.ms += 6
        self.log('Bus voltage {:.1f} volts'.format(self.volts))
        self.state = 'Walking'
        self.log('navigation - Setting currentState to startState: Walking', 'FSM')
        self.log('navigation - Entering Walking', 'FSM')
        self.fwd = START_FORWARD_SPEED

        run_start = self.ms
        self.read_head(0.0, True)            # the head has been reading since standing
        self.phantom_after_ms = run_start + int(self.seconds * 1000 * 0.4)
        next_watchdog = run_start + 2000
        n = 0
        step = 0
        t_cycle = float(self.ms)
        ending = None              # cycles left to finish the step, once the mission ends
        sensor_tick = 0
        while True:
            self.ms = int(t_cycle)
            t_s = (self.ms - run_start) / 1000.0
            if ending is None and t_s >= self.seconds:
                self.log('Interrupted: ending the mission (Ctrl-C again to exit at once)')
                self.log('Finished mission: {}'.format(self.state))
                ending = (STEP_COUNT - step) % STEP_COUNT or STEP_COUNT
                self.log('Finishing the step: {} cycles'.format(ending))
                self.fwd, self.rot = 0, 0.0
            if ending is not None:
                if ending == 0:
                    break
                ending -= 1

            # Head read: ok most of the time; the board updates every other cycle or so.
            sensor_tick += 1
            head_ok = rng.random() > 0.004
            if not head_ok:
                self.log('ERROR reading sensor group data - BusError(-1): device 131: got 0 of 26 bytes', 'Sensor')
            elif sensor_tick % 2 == 0 or rng.random() < 0.3:
                self.read_head(t_s, True)
            self.yaw_hist.append(self.yaw)
            del self.yaw_hist[:-10]

            if ending is None:
                self.do_pending()
                # The phantom: one stumble near (but not at) a wall, nose held down for 0.3 s.
                if (not self.phantom_done and self.ms > self.phantom_after_ms and self.state == 'Walking'
                        and self.fwd >= MAX_FORWARD_SPEED and 550 < ray_distance(self.x, self.y, self.yaw_true) < 800
                        and min(self.avg[1:4]) > 400):
                    self.stumble_until = self.ms + 300
                    self.phantom_done = True
                self.navigate()

            if self.ms >= next_watchdog and ending is None:
                load = 0.9 if self.fwd > 60 else 0.3
                self.volts = max(10.0, 12.3 - t_s / 900.0 - load * rng.random())
                self.log('Bus voltage {:.1f} volts'.format(self.volts))
                next_watchdog += 2050

            # Move (true motion, with a little slip).
            dt = CYCLE_MS / 1000.0
            v = self.fwd / (STEP_COUNT * CYCLE_MS / 1000.0) * rng.uniform(0.85, 1.0)
            self.yaw_true = (self.yaw_true - self.rot * DEG_PER_S_PER_ROT * dt + rng.gauss(0, 0.05)) % 360
            nx = self.x + v * dt * math.sin(math.radians(self.yaw_true))
            ny = self.y - v * dt * math.cos(math.radians(self.yaw_true))
            if ray_distance(self.x, self.y, self.yaw_true) > 60:   # don't walk through walls
                self.x, self.y = nx, ny
            # Flow counts (16-bit, wrapping) and dead reckoning from commanded speed and yaw.
            self.flow_acc[0] += v * dt * 2.1 + rng.gauss(0, 0.8)
            self.flow_acc[1] += rng.gauss(0, 0.8) + self.rot * 6
            self.flow = [((st_round(self.flow_acc[0]) + 497 + 32768) % 65536) - 32768,
                         ((st_round(self.flow_acc[1]) - 475 + 32768) % 65536) - 32768]
            # As LocationManager: forward_speed per half gait cycle, along Point.polar(yaw).
            dr = self.fwd / (STEP_COUNT // 2 * CYCLE_MS / 1000.0) * dt
            self.pos[0] += dr * math.cos(math.radians(self.yaw))
            self.pos[1] += dr * math.sin(math.radians(self.yaw))

            self.cycles.append({
                'k': 'c', 'ms': self.ms, 'n': n, 'step': step,
                'fwd': round(float(self.fwd), 1), 'side': 0, 'rot': round(self.rot, 2),
                'nav': self.state, 'dec': self.decision,
                'rng': list(self.raw), 'rng_avg': self.avg,
                'pitch': self.pitch, 'roll': self.roll, 'yaw': self.yaw, 'heading': self.heading,
                'flow': list(self.flow), 'pos': [round(self.pos[0], 1), round(self.pos[1], 1)],
                'goal': self.goals(step), 'loop_ms': round(rng.uniform(4.5, 9.5), 1), 'head_ok': head_ok})
            n += 1
            step = (step + 1) % STEP_COUNT
            t_cycle += CYCLE_MS + rng.choice([-3, -1, 0, 0, 0, 1, 2, 4])

        self.ms = int(t_cycle)
        self.log('Lying down')
        self.log('BioloidInterface transition')
        self.ms += 1500
        self.log('BioloidInterface transition')
        self.ms += 1000
        self.log('Torque off')
        self.cycles.append({'k': 'end', 'ms': self.ms, 'cycles': n, 'dropped': 0})
        self.in_run = False
        self.ms += 4000
        self.log('Done navigation')

    def write(self, out_dir):
        os.makedirs(out_dir, exist_ok=True)
        header = self.cycles[0]
        start = header['start']
        cycle_name = '{}_wander.jsonl'.format(start.replace('T', '_').replace(':', '-'))
        text_name = '{}-roz.log'.format(start[:10])
        with open(os.path.join(out_dir, cycle_name), 'w') as f:
            for record in self.cycles:
                f.write(json.dumps(record, separators=(',', ':')) + '\n')
        with open(os.path.join(out_dir, text_name), 'w') as f:
            for ms, owner, message in self.text:
                w = self.wall(ms)
                f.write('{}|{}|{}|{}|{}\n'.format(w.strftime('%Y-%m-%d'), w.strftime('%H:%M:%S'), ms, owner, message))
        return cycle_name, text_name


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--seconds', type=float, default=180, help='mission length (default 180)')
    parser.add_argument('--seed', type=int, default=7)
    parser.add_argument('--start', default='2026-12-15T09:30:05', help='wall-clock time of the first text log line')
    parser.add_argument('--out', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), 'samples'))
    args = parser.parse_args()
    sim = Sim(args.seconds, args.seed, datetime.datetime.fromisoformat(args.start))
    sim.run()
    names = sim.write(args.out)
    cycles = sum(1 for r in sim.cycles if r['k'] == 'c')
    fronts = sum(1 for _, o, m in sim.text if m == 'Avoiding front obstacle')
    print('Wrote {} and {} to {}: {} cycles, {} front avoidances, phantom {}'.format(
        names[0], names[1], args.out, cycles, fronts, 'yes' if sim.phantom_done else 'NO'))


if __name__ == '__main__':
    main()
