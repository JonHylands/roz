"""Score stuck detection and escape in the 2D sim, faster than real time, against the sim's truth.

    cd python && python3 tools/evalstuck.py WORLD MISSION SECONDS SEEDS [--off] [-v]

e.g. `python3 tools/evalstuck.py chairs Wander 300 4` runs four 5-minute Wanders in the kitchen
(seeds 0-3); `--off` turns stuck detection off for comparison; `-v` prints the Stuck and Sim
events. Per seed it prints the distance walked (mm) and: spells_over_3s (blocked spells longer
than 3 s), caught (of those, detected), latency (s from blocked to detected), false (detections
with no blocked spell near), longest_blocked_s, blocked_s, and the learned flow scale.
"""
import os, sys, math, random
from unittest import mock
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from roz.robot import Roz
from roz.world import WorldSimInterface
from roz.navigators import MISSIONS
from roz.stuck import StuckDetector

def run(world, mission, seconds, seed, detect=True, verbose=False, tweak=None):
    robot = Roz(urc_port_name=None)
    robot.stuck_detection = detect
    robot.interface = WorldSimInterface(robot, world, seed=seed, step_seconds=0.02)
    if tweak: tweak(robot.interface.sim.p)
    random.seed(seed)
    nav = MISSIONS[mission](robot)
    sim = robot.interface.sim
    clock = [0]; msgs = []
    def lg(m, c=None):
        msgs.append((clock[0]/1000, c, m))
        if verbose and c in ('Stuck', 'Sim'): print('{:7.2f} {:6} {}'.format(clock[0]/1000, c, m))
    blocked = []   # per cycle
    with mock.patch('roz.fsm.millis', lambda: clock[0]), mock.patch('roz.world.log', lg), \
         mock.patch('roz.navigators.log', lg), mock.patch('roz.stuck.log', lg), mock.patch('roz.fsm.log', lambda *a, **k: None):
        for i in range(int(seconds * 50)):
            clock[0] += 20
            robot.update(); nav.update()
            blocked.append((sim.blocked_since is not None, nav.escaping if nav.stuck_watch else False))
            if nav.finished or (mission == 'Quick Trip' and nav.state_name == 'Finished'): break
    return robot, nav, sim, msgs, blocked

def score(msgs, blocked):
    # true spells: runs of blocked cycles
    spells = []; i = 0; n = len(blocked)
    while i < n:
        if blocked[i][0]:
            j = i
            while j < n and blocked[j][0]: j += 1
            spells.append((i, j)); i = j
        else: i += 1
    det = [t for t, c, m in msgs if c == 'Stuck' and m.startswith('Stuck (')]
    det_cycles = [int(round(t * 50)) - 1 for t in det]
    long_spells = [s for s in spells if s[1] - s[0] > 150]
    caught = []; lat = []
    for a, b in long_spells:
        hits = [d for d in det_cycles if a <= d <= b]
        if hits: caught.append((a, b)); lat.append((hits[0] - a) / 50)
    false = [d for d in det_cycles if not any(a - 25 <= d <= b + 25 for a, b in spells)]
    longest = max([(b - a) / 50 for a, b in spells], default=0)
    blocked_s = sum(b - a for a, b in spells) / 50
    return dict(spells_over_3s=len(long_spells), caught=len(caught), latency=[round(x, 1) for x in lat],
                false=len(false), detections=len(det), longest_blocked_s=round(longest, 1), blocked_s=round(blocked_s, 1))

if __name__ == '__main__':
    world, mission, secs, seeds = sys.argv[1], sys.argv[2], float(sys.argv[3]), int(sys.argv[4])
    detect = '--off' not in sys.argv
    for seed in range(seeds):
        robot, nav, sim, msgs, blocked = run(world, mission, secs, seed, detect, '-v' in sys.argv)
        sc = score(msgs, blocked)
        print('seed', seed, 'travelled', round(sim.travelled), sc,
              'flow scale', nav.stuck_watch and nav.stuck_watch.detector.flow_counts_per_mm)
