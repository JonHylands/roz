"""Replay cycle logs through the stuck detectors: this working tree's against a commit's (default
HEAD), to see when each would have called stuck. The escape isn't replayed: the log goes on as the
robot ran, so a pinned spell the robot didn't escape fires again every few seconds.

    cd python && python3 tools/stuck_replay.py [--ref COMMIT] logs/runs/*.jsonl

The cycle a detector fired on is logged as the escape's first, so it is judged with the cycle
before's navigator state and speeds. Checked 2026-12-20: HEAD reproduced the robot's own six calls."""
import argparse, importlib, json, os, subprocess, sys, tempfile, types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from roz.support import Point


def checkout(ref, into):
    """The python/roz package at ref, as package roz_ref under into."""
    root = subprocess.check_output(['git', 'rev-parse', '--show-toplevel'], cwd=HERE, text=True).strip()
    archive = subprocess.check_output(['git', 'archive', ref, 'python/roz'], cwd=root)
    subprocess.run(['tar', '-x', '-C', into], input=archive, check=True)
    os.rename(os.path.join(into, 'python', 'roz'), os.path.join(into, 'roz_ref'))
    sys.path.insert(0, into)


def load(pkg):
    m = importlib.import_module(pkg + '.stuck'); f = importlib.import_module(pkg + '.fsm')
    m.log = lambda *a, **k: None
    return m, f


NS = types.SimpleNamespace
def replay(path, pkg):
    m, f = load(pkg)
    clock = [0]; f.millis = lambda: clock[0]
    imu = NS(yaw=None, pitch=None, roll=None); fr = NS(raw=None); flow = NS(x=0, y=0)
    fq = NS(squal=None, reads=None, rejects=None, shutter=None)
    sm = NS(imu=imu, front_range=fr, flow=flow, flow_quality=fq)
    motion = NS(forward_speed=0, side_speed=0, rotation_speed=0)
    robot = NS(gait=NS(step_count=40, push_step_count=20), run_ik=True, motion=motion, sensor_manager=sm, location=Point(0, 0))
    det = m.StuckDetector(robot); loop = m.LoopWatch(); veer = m.VeerWatch()
    fires = []
    t0 = None; prev = None
    for line in open(path):
        c = json.loads(line)
        if c['k'] != 'c': continue
        logged = c
        if prev is not None and c['nav'].startswith('Stuck') and not prev['nav'].startswith('Stuck'):
            # The cycle a detector fired on is logged as the escape's first: judge it as the navigator had it.
            c = dict(c, nav=prev['nav'], dec=prev['dec'], fwd=prev['fwd'], side=prev['side'], rot=prev['rot'])
        prev = logged
        if t0 is None: t0 = c['ms']
        clock[0] = c['ms']
        imu.yaw, imu.pitch, imu.roll = c['yaw'], c['pitch'], c['roll']
        fr.raw = c['rng'][2]; flow.x, flow.y = c['flow']
        fq.squal, fq.reads, fq.rejects, fq.shutter = c.get('fq', (None,) * 4)
        motion.forward_speed, motion.side_speed, motion.rotation_speed = c['fwd'], c['side'], c['rot']
        robot.forward_speed = c['fwd']; robot.location = Point(*c['pos'])
        active = c['nav'] in ('Walking', 'Obstacle Avoidance', 'Explore')
        if not active: veer.reset()
        kind = None
        if det.update(active): kind = 'detector'
        elif active and loop.update(c['dec'], c['yaw'], c['rng'][2], c['ms']): kind = 'loop'
        elif active and veer.update(c['dec'], c['fwd'], c['yaw'], c['ms']): kind = 'veer'
        if kind:
            fires.append(((c['ms'] - t0) / 1000, kind)); det.reset(); loop.reset(); veer.reset()
    return fires
if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--ref', default='HEAD', help='the commit to compare against (default HEAD)')
    parser.add_argument('logs', nargs='+')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        checkout(args.ref, tmp)
        for path in args.logs:
            print(os.path.basename(path))
            for pkg, name in (('roz_ref', args.ref), ('roz', 'working')):
                fires = replay(path, pkg)
                print('  %-8s %2d calls:' % (name, len(fires)), ' '.join('%.1f%s' % (t, k[0]) for t, k in fires))
