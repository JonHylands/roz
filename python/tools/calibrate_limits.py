"""Calibrate Roz's joint limits by hand: the tool guides you joint by joint and reads the servos.

The limits in Roz.JOINT_DEFINITIONS are estimates. This measures them, in two stages:

  own           Each joint's own mechanical stops. Every servo goes limp (Roz is on the stand),
                so you can move other joints out of the way (fold the foot down to swing the
                femur up under the body: Jon, 2026-12-22). Move the joint to one end of its
                travel and press Enter, then the other end and Enter. Then every servo holds
                where it is and Roz eases back to standing.
  interference  For limbs that get in each other's way (TABLES below), the joint's stops measured
                with its blocking joints held on a grid of positions across their own stops (so
                measure every joint's own stops first), the same way. Everything but the blockers
                is limp, while they move and while you measure: move other joints out of the way.

After each measurement: Enter to keep it, r to redo, s to skip, q to save and quit. Everything is
saved after each one, to ~/roz-calibration/joint_limits.json, so you can stop and come back (it
starts from what's there). That's outside roz-py on purpose: copying new code over doesn't touch
it. Claude copies it into python/roz/joint_limits.json in git, which Roz then uses
(roz/limits.py).

Stop Roz first (it holds the bus port), and put Roz on the stand:

    sudo systemctl stop roz
    python3 tools/calibrate_limits.py                       # own stops for every joint, then interference
    python3 tools/calibrate_limits.py --stage own --joint "LF Coxa"
    python3 tools/calibrate_limits.py --stage interference
    python3 tools/calibrate_limits.py --list                # what's measured so far
    python3 tools/calibrate_limits.py --stage interference --table "Head Yaw" --values "Head Pitch=511,545,580,620" \
        --hold "LF Femur" --hold "RF Femur"                 # extra rows in a table (the head lifted a little
                                                            # rides over the coxa servo with the femur about
                                                            # level, as it stands: Jon 2026-12-25)
    sudo systemctl start roz
"""
import argparse
import datetime
import itertools
import json
import os
import select
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from roz import interface as bus   # noqa: E402
from roz.interface import BusError   # noqa: E402
from roz.limits import LIMITS_FILE, JointLimits   # noqa: E402
from roz.robot import Roz   # noqa: E402

SAVE_FILE = os.path.expanduser('~/roz-calibration/joint_limits.json')

ORDER = ['LF Coxa', 'LF Femur', 'LF Tibia', 'RF Coxa', 'RF Femur', 'RF Tibia',
         'LR Coxa', 'LR Femur', 'LR Tibia', 'RR Coxa', 'RR Femur', 'RR Tibia',
         'Head Yaw', 'Head Pitch', 'Tail Base', 'Tail End']

# (joint, blockers): the joint's stops depend on where its blockers are. Measured on a grid of
# blocker positions with everything else limp (Jon moves it out of the way). Head yaw depends on the
# head's pitch and on the front leg on that side (Jon, 2026-12-22: "more of a 3-way thing"); with
# the other front leg limp and swung clear, each table maps the stop on its own side. Both ways
# round for the head and the front legs, and the tail and the rear legs. Where the tail end can go
# depends on where the tail base has put it, as well as on that side's rear leg (Jon).
TABLES = [('Head Yaw', ['Head Pitch', 'LF Coxa']), ('Head Yaw', ['Head Pitch', 'RF Coxa']),
          ('LF Coxa', ['Head Pitch', 'Head Yaw']), ('RF Coxa', ['Head Pitch', 'Head Yaw']),
          ('Tail Base', ['LR Coxa']), ('Tail Base', ['RR Coxa']),
          ('LR Coxa', ['Tail Base']), ('RR Coxa', ['Tail Base']),
          ('Tail End', ['Tail Base', 'LR Coxa']), ('Tail End', ['Tail Base', 'RR Coxa']),
          # A front leg swung back meets the rear leg on its side swung forward, depending on where
          # the femurs are too (Jon): the other leg's coxa and femur on a grid, and this leg's own
          # femur held at standing (where it is through the stance; a swing lifts it clear).
          ('LF Coxa', ['LR Coxa', 'LR Femur'], ['LF Femur']), ('LR Coxa', ['LF Coxa', 'LF Femur'], ['LR Femur']),
          ('RF Coxa', ['RR Coxa', 'RR Femur'], ['RF Femur']), ('RR Coxa', ['RF Coxa', 'RF Femur'], ['RR Femur'])]
SAMPLES = {1: 5, 2: 3}   # positions per blocker, by how many blockers the table has (--samples)
BLOCKER_INSET = 15   # servo units inside the blocker's own stops for its end samples

HINTS = {
    'Coxa': 'swing the leg forward and back (horizontally)',
    'Femur': 'raise and lower the upper leg',
    'Tibia': 'fold and unfold the lower leg',
    'Head Yaw': 'turn the head left and right',
    'Head Pitch': 'tilt the head up and down',
    'Tail Base': 'swing the whole tail left and right',
    'Tail End': 'curl the tail tip left and right',
}


class Quit(Exception):
    pass


def hint(name):
    for key, text in HINTS.items():
        if name.endswith(key) or name == key:
            return text
    return 'move it end to end'


def load(path):
    for candidate in (path, LIMITS_FILE):
        if os.path.exists(candidate):
            with open(candidate) as f:
                data = json.load(f)
            print('Starting from {}'.format(candidate))
            break
    else:
        data = {}
    data.setdefault('margin', 10)
    data.setdefault('joints', {})
    data.setdefault('interference', [])
    # Tables from before blocker grids (2026-12-22, one "blocker" each) had no points yet: drop them.
    data['interference'] = [t for t in data['interference'] if 'blockers' in t]
    # A table no longer in TABLES (its blockers changed) moves to "retired": kept, but Roz doesn't
    # use it (2026-12-22: Tail End against LR Coxa alone, measured with the tail base limp).
    wanted = [(t[0], t[1]) for t in TABLES]
    for table in [t for t in data['interference'] if (t['joint'], t['blockers']) not in wanted]:
        print('Retiring {} against {} (no longer measured that way)'.format(table['joint'], ' and '.join(table['blockers'])))
        data['interference'].remove(table)
        data.setdefault('retired', []).append(table)
    return data


def save(data, path):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    data['joints'] = {name: data['joints'][name] for name in ORDER if name in data['joints']}
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(data, f, indent=1)
        f.write('\n')
    os.replace(tmp, path)


def today():
    return datetime.date.today().isoformat()


class Calibrator:

    def __init__(self, robot, data, path):
        self.robot = robot
        self.data = data
        self.path = path
        self.standing = None
        self.names_by_servo = {j.servo.id: name for name, j in robot.joints.items()}

    # -- the bus --------------------------------------------------------------

    def present(self, servo):
        try:
            return self.robot.interface.read_u16(servo.id, bus.AX_PRESENT_POSITION)
        except BusError:
            return None

    def settled_position(self, servo):
        """The median of a few reads, for a position held by hand."""
        reads = []
        for _ in range(7):
            p = self.present(servo)
            if p is not None and p <= 1023:
                reads.append(p)
            time.sleep(0.02)
        if not reads:
            raise BusError(BusError.TIMEOUT, 'servo {} did not answer'.format(servo.id))
        return sorted(reads)[len(reads) // 2]

    def limp(self, servo):
        self.robot.interface.write_u8(servo.id, bus.AX_TORQUE_ENABLE, 0)

    def hold_here(self, servo):
        """Torque back on where it is now (goal first, so it doesn't jump)."""
        position = self.settled_position(servo)
        servo.desired_position = position
        self.robot.interface.write_u16(servo.id, bus.AX_GOAL_POSITION, position)
        self.robot.interface.write_u8(servo.id, bus.AX_TORQUE_ENABLE, 1)

    def hold_all_here(self):
        """Every servo's torque back on where it is now: goals first (an AX-12 turns its torque on
        when it gets a goal position), so nothing jumps."""
        robot = self.robot
        robot.update_servo_positions()
        for servo in robot.servos:
            servo.desired_position = servo.position
        robot.interface.sync_write_positions(robot.servos)

    def move(self, joint, target):
        """Ease one joint to target, everything else holding."""
        pose = [target if s is joint.servo else s.desired_position for s in self.robot.servos]
        self.robot.transition_to(pose)

    def standing_position(self, joint):
        return self.standing[joint.servo.id - 1]

    # -- talking to Jon ---------------------------------------------------------

    def wait_at_end(self, servo, prompt):
        """Show the live position until Enter; returns (command, position)."""
        print(prompt, flush=True)
        while True:
            if select.select([sys.stdin], [], [], 0.1)[0]:
                command = sys.stdin.readline().strip().lower()
                if command == 'q':
                    raise Quit()
                if command == 's':
                    return 's', None
                return '', self.settled_position(servo)
            p = self.present(servo)
            sys.stdout.write('\r    position {:>4}   '.format('?' if p is None else p))
            sys.stdout.flush()

    def ask(self, prompt):
        answer = input(prompt).strip().lower()
        if answer == 'q':
            raise Quit()
        return answer

    def relax_all_but(self, keep):
        """Every servo limp except those in keep, which hold where they are."""
        self.robot.interface.torque_off_all()
        for servo in keep:
            self.hold_here(servo)

    def measure(self, joint, context='', keep=()):
        """The joint's stops (lo, hi), measured by hand with every servo limp except `keep`; None
        if skipped. Afterwards every servo holds where it was left (the caller moves them on)."""
        servo = joint.servo
        name = joint.name + context
        while True:
            own = self.data['joints'].get(joint.name)
            known = 'own stops {}-{}'.format(*own['stops']) if own else 'estimate {}-{}'.format(joint.min, joint.max)
            print('\n== {} (servo {}): {}. Now at {}; {}.'.format(
                name, servo.id, hint(joint.name), self.present(servo), known))
            self.relax_all_but(keep)
            held = ' except {}'.format(' and '.join(self.names_by_servo[s.id] for s in keep)) if keep else ''
            first = second = None
            try:
                command, first = self.wait_at_end(
                    servo, '  Every servo off{}: move other joints out of its way if they stop it short.\n'
                           '  Move it to one end of its travel, hold it there and press Enter '
                           '(s skip, q save and quit).'.format(held))
                if command != 's':
                    print('\r    one end: {}          '.format(first))
                    command, second = self.wait_at_end(servo, '  Now the other end, and press Enter.')
                if command != 's':
                    print('\r    other end: {}          '.format(second))
            finally:
                self.hold_all_here()
            if second is None:   # skipped
                return None
            lo, hi = sorted((first, second))
            note = '  (it barely moved: redo?)' if hi - lo < 30 else ''
            answer = self.ask('  {}: {}-{} ({} units, {:.0f} degrees).{} Enter to keep, r redo, s skip: '.format(
                name, lo, hi, hi - lo, (hi - lo) * 300 / 1024, note))
            if answer == 's':
                return None
            if answer != 'r':
                return lo, hi

    # -- stages -----------------------------------------------------------------

    def own(self, names):
        print('\nOwn stops: each joint\'s mechanical stops, every servo limp while you measure.')
        for name in names:
            joint = self.robot.joints[name]
            stops = self.measure(joint)
            self.robot.transition_to(self.standing)
            if stops is not None:
                self.data['joints'][name] = {'stops': list(stops), 'measured': today()}
                save(self.data, self.path)

    def table_for(self, name, blockers):
        for table in self.data['interference']:
            if table['joint'] == name and table.get('blockers') == blockers:
                return table
        table = {'joint': name, 'blockers': blockers, 'points': []}
        self.data['interference'].append(table)
        return table

    def blocker_samples(self, blocker, count):
        lo, hi = self.data['joints'][blocker.name]['stops']
        if hi - lo > 2 * BLOCKER_INSET:
            lo, hi = lo + BLOCKER_INSET, hi - BLOCKER_INSET
        return [round(lo + (hi - lo) * i / (count - 1)) for i in range(count)]

    def move_blockers(self, blockers, targets):
        """Ease just the blockers to targets, everything else limp (so a blocker that meets another
        limb pushes it aside instead of straining against it)."""
        servos = [b.servo for b in blockers]
        self.relax_all_but(servos)
        self.robot.interface.transition(servos, targets, 30, 1500, self.robot._update_positions_once)
        for servo, target in zip(servos, targets):
            servo.desired_position = target

    def interference(self, tables, samples, redo=False, values=None, hold=()):
        print('\nInterference: each joint\'s stops with other limbs held on a grid of positions.')
        for name, blocker_names, held_names in tables:
            joint = self.robot.joints[name]
            blockers = [self.robot.joints[b] for b in blocker_names]
            # --hold: more joints held at standing, for the tables they're in a front leg of (a front
            # femur for the head's yaw against that leg's coxa); saved with each point measured so.
            extra = [h for h in hold if h not in held_names and h not in blocker_names and h[:2] in
                     {b[:2] for b in blocker_names}]
            held_names = list(held_names) + extra
            held = [self.robot.joints[h] for h in held_names]
            unmeasured = [b for b in blocker_names if b not in self.data['joints']]
            if unmeasured:   # its estimate may be past its real stops: it would drive into them
                print('\n### Skipping {} against {}: measure the own stops of {} first.'.format(
                    name, ' and '.join(blocker_names), ' and '.join(unmeasured)))
                continue
            table = self.table_for(name, blocker_names)
            if held_names and not extra:
                table['held'] = held_names   # at their standing positions while measured
            count = samples or SAMPLES.get(len(blockers), 3)
            values = values or {}
            grid = itertools.product(*(values.get(b.name) or self.blocker_samples(b, count) for b in blockers))
            grid = list(grid)
            print('\n### {} against {}: {} positions'.format(name, ' and '.join(blocker_names), len(grid)))
            # Blockers both held can't be sent where they'd hit each other (the tail base and a rear
            # coxa: their own tables say where), so those grid positions are skipped.
            clash_check = JointLimits({'margin': 0, 'interference': self.data['interference']})
            clashing = [at for at in grid if clash_check.collisions(dict(zip(blocker_names, at)))]
            if clashing:
                grid = [at for at in grid if at not in clashing]
                print('  Skipping {} where {} would hit each other: {}'.format(
                    len(clashing), ' and '.join(blocker_names), ', '.join('/'.join(map(str, at)) for at in clashing)))
            done = [p['at'] for p in table['points']]
            already = [at for at in grid if dict(zip(blocker_names, at)) in done]
            if already and not redo:
                grid = [at for at in grid if at not in already]
                print('  ({} already measured: skipping them; --redo measures them again)'.format(len(already)))
            for at in grid:
                where = ', '.join('{} {}'.format(b, p) for b, p in zip(blocker_names, at))
                print('\n  Moving {} (keep clear)'.format(where))
                self.move_blockers(blockers + held, list(at) + [self.standing_position(h) for h in held])
                stops = self.measure(joint, ' (with {})'.format(where), keep=[b.servo for b in blockers + held])
                if stops is not None:
                    at_named = dict(zip(blocker_names, at))
                    table['points'] = [p for p in table['points'] if p['at'] != at_named]
                    point = {'at': at_named, 'stops': list(stops)}
                    if extra:
                        point['held'] = extra   # at standing (the table's own held, if any, are too)
                    table['points'].append(point)
                    table['points'].sort(key=lambda p: [p['at'][b] for b in blocker_names])
                    table['measured'] = today()
                    save(self.data, self.path)
            self.robot.transition_to(self.standing)


def show(data, robot):
    print('{:<12} {:>13} {:>13}  {}'.format('joint', 'estimate', 'measured', 'when'))
    for name in ORDER:
        joint = robot.joints[name]
        entry = data['joints'].get(name)
        measured = '{}-{}'.format(*entry['stops']) if entry else '-'
        print('{:<12} {:>13} {:>13}  {}'.format(name, '{}-{}'.format(joint.min, joint.max), measured,
                                               entry.get('measured', '') if entry else ''))
    for table in data['interference']:
        blockers = table.get('blockers', [])
        points = ', '.join('{}: {}-{}'.format('/'.join(str(p['at'][b]) for b in blockers), *p['stops'])
                           for p in table['points'])
        print('{} against {}: {}'.format(table['joint'], ' and '.join(blockers), points or '-'))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--stage', choices=('own', 'interference', 'both'), default='both')
    p.add_argument('--joint', action='append', help='only this joint (repeatable); for interference, '
                                                    'the tables it is in')
    p.add_argument('--samples', type=int, help='positions per blocker in the interference grid (default: '
                                               '5 for one blocker, 3 each for two)')
    p.add_argument('--table', action='append', help='interference: only the tables measuring this joint (repeatable)')
    p.add_argument('--values', action='append', default=[], metavar='BLOCKER=P1,P2,...',
                   help='interference: hold this blocker at these positions instead of its usual samples, to '
                        'add rows to a table (the other blockers keep theirs, so the table stays a full grid)')
    p.add_argument('--hold', action='append', default=[], metavar='JOINT',
                   help='interference: also hold this joint at standing (not limp) in the tables with a blocker on '
                        'the same leg, e.g. "RF Femur" with RF Coxa (repeatable)')
    p.add_argument('--file', default=SAVE_FILE, help='where to keep the results (default {})'.format(SAVE_FILE))
    p.add_argument('--redo', action='store_true', help='interference: measure positions already saved again')
    p.add_argument('--list', action='store_true', help='show what is measured so far, then stop')
    p.add_argument('--port', default=None, help='servo bus port (default: the USB2AX, found by name)')
    p.add_argument('--sim', action='store_true', help='a fake bus, to try the tool')
    a = p.parse_args()

    Roz.JOINT_LIMITS_FILE = None   # show and sample against the estimates, not old measurements
    robot = Roz(port_name=a.port, urc_port_name=None)
    data = load(a.file)
    if a.list:
        show(data, robot)
        return
    for name in a.joint or []:
        if name not in robot.joints:
            sys.exit('no joint {!r}; joints: {}'.format(name, ', '.join(ORDER)))
    names = [n for n in ORDER if not a.joint or n in a.joint]
    tables = [t for t in TABLES if not a.joint or ({t[0]} | set(t[1])) & set(a.joint)]
    tables = [(t[0], t[1], t[2] if len(t) > 2 else []) for t in tables if not a.table or t[0] in a.table]
    values = {}
    for item in a.values:
        name, _, positions = item.partition('=')
        name = name.strip()
        if name not in robot.joints or not positions:
            sys.exit('--values wants BLOCKER=P1,P2,... with a joint name; got {!r}'.format(item))
        values[name] = [int(v) for v in positions.split(',')]
    for name in a.hold:
        if name not in robot.joints:
            sys.exit('no joint {!r} to --hold'.format(name))

    if a.sim:
        from roz.sim import SimInterface
        robot.interface = SimInterface(robot)
    robot.connect()
    calibrator = Calibrator(robot, data, a.file)
    try:
        print('Standing up (Roz on the stand).')
        robot.stand_up()
        calibrator.standing = robot.standing_pose()
        for servo, position in zip(robot.servos, calibrator.standing):
            servo.desired_position = position
        if a.stage in ('own', 'both'):
            calibrator.own(names)
        if a.stage in ('interference', 'both'):
            calibrator.interference(tables, a.samples, a.redo, values, a.hold)
        print('\nDone.')
    except (Quit, KeyboardInterrupt):
        print('\nStopping.')
    finally:
        save(data, a.file)
        print('Saved to {}\n'.format(a.file))
        show(data, robot)
        try:
            robot.transition_to(calibrator.standing or robot.standing_pose())
            robot.lie_down()
            robot.torque_off()
        finally:
            robot.disconnect()


if __name__ == '__main__':
    main()
