"""Calibrate Roz's joint limits by hand: the tool guides you joint by joint and reads the servos.

The limits in Roz.JOINT_DEFINITIONS are estimates. This measures them, in two stages:

  own           Each joint's own stops, with every other joint holding the standing pose. The
                joint goes limp; you move it to one end of its travel and press Enter, then the
                other end and Enter. (Its stop may be another limb in the way: that's what the
                interference stage maps.)
  interference  For limbs that get in each other's way (PAIRS below), the joint's stops measured
                with the blocking joint held at five positions across its range, the same way.
                The blocker only goes where its own stops allowed with this joint standing, so
                measure every joint's own stops first.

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
    sudo systemctl start roz
"""
import argparse
import datetime
import json
import os
import select
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from roz import interface as bus   # noqa: E402
from roz.interface import BusError   # noqa: E402
from roz.limits import LIMITS_FILE   # noqa: E402
from roz.robot import Roz   # noqa: E402

SAVE_FILE = os.path.expanduser('~/roz-calibration/joint_limits.json')

ORDER = ['LF Coxa', 'LF Femur', 'LF Tibia', 'RF Coxa', 'RF Femur', 'RF Tibia',
         'LR Coxa', 'LR Femur', 'LR Tibia', 'RR Coxa', 'RR Femur', 'RR Tibia',
         'Head Yaw', 'Head Pitch', 'Tail Base', 'Tail End']

# (joint, blocker): the joint's stops depend on where the blocker is. Both ways round for the head
# and the front legs, and the tail and the rear legs: a front leg swung forward hits the head
# (Jon, 2026-12-22), so its own forward stop (head centred) is short of where it can go with the
# head turned away, and the head's range shrinks with the leg forward.
PAIRS = [('Head Yaw', 'LF Coxa'), ('Head Yaw', 'RF Coxa'),
         ('LF Coxa', 'Head Yaw'), ('RF Coxa', 'Head Yaw'),
         ('Tail Base', 'LR Coxa'), ('Tail Base', 'RR Coxa'),
         ('LR Coxa', 'Tail Base'), ('RR Coxa', 'Tail Base'),
         ('Tail End', 'LR Coxa'), ('Tail End', 'RR Coxa')]
BLOCKER_SAMPLES = 5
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

    def measure(self, joint, context=''):
        """The joint's stops (lo, hi), measured by hand; None if skipped. Leaves it holding where
        it was, then eases it back to its standing position."""
        servo = joint.servo
        name = joint.name + context
        while True:
            print('\n== {} (servo {}): {}. Now at {}; estimate {}-{}.'.format(
                name, servo.id, hint(joint.name), self.present(servo), joint.min, joint.max))
            self.limp(servo)
            first = second = None
            try:
                command, first = self.wait_at_end(
                    servo, '  Torque off. Move it to one end of its travel, hold it there and press Enter '
                           '(s skip, q save and quit).')
                if command != 's':
                    print('\r    one end: {}          '.format(first))
                    command, second = self.wait_at_end(servo, '  Now the other end, and press Enter.')
                if command != 's':
                    print('\r    other end: {}          '.format(second))
            finally:
                self.hold_here(servo)
            if second is None:   # skipped
                self.move(joint, self.standing_position(joint))
                return None
            lo, hi = sorted((first, second))
            note = '  (it barely moved: redo?)' if hi - lo < 30 else ''
            answer = self.ask('  {}: {}-{} ({} units, {:.0f} degrees).{} Enter to keep, r redo, s skip: '.format(
                name, lo, hi, hi - lo, (hi - lo) * 300 / 1024, note))
            self.move(joint, self.standing_position(joint))
            if answer == 's':
                return None
            if answer != 'r':
                return lo, hi

    # -- stages -----------------------------------------------------------------

    def own(self, names):
        print('\nOwn stops: each joint with everything else standing.')
        for name in names:
            joint = self.robot.joints[name]
            stops = self.measure(joint)
            if stops is not None:
                self.data['joints'][name] = {'stops': list(stops), 'measured': today()}
                save(self.data, self.path)

    def table_for(self, name, blocker):
        for table in self.data['interference']:
            if table['joint'] == name and table['blocker'] == blocker:
                return table
        table = {'joint': name, 'blocker': blocker, 'points': []}
        self.data['interference'].append(table)
        return table

    def blocker_samples(self, blocker):
        lo, hi = self.data['joints'].get(blocker.name, {}).get('stops') or (blocker.min, blocker.max)
        if hi - lo < 4 * BLOCKER_INSET:   # a measurement that barely moved: use the estimate
            lo, hi = blocker.min, blocker.max
        lo, hi = lo + BLOCKER_INSET, hi - BLOCKER_INSET
        return [round(lo + (hi - lo) * i / (BLOCKER_SAMPLES - 1)) for i in range(BLOCKER_SAMPLES)]

    def interference(self, pairs):
        print('\nInterference: each joint\'s stops with another limb held in a few places.')
        for name, blocker_name in pairs:
            joint, blocker = self.robot.joints[name], self.robot.joints[blocker_name]
            if blocker_name not in self.data['joints']:
                print('\n({} has no measured own stops yet: sampling across its estimate)'.format(blocker_name))
            table = self.table_for(name, blocker_name)
            samples = self.blocker_samples(blocker)
            print('\n### {} with {} at {}'.format(name, blocker_name, ', '.join(map(str, samples))))
            for position in samples:
                self.move(joint, self.standing_position(joint))   # clear of the blocker while it moves
                print('\n  {} to {}'.format(blocker_name, position))
                self.move(blocker, position)
                stops = self.measure(joint, ' (with {} at {})'.format(blocker_name, position))
                if stops is not None:
                    table['points'] = [p for p in table['points'] if p['blocker'] != position]
                    table['points'].append({'blocker': position, 'stops': list(stops)})
                    table['points'].sort(key=lambda p: p['blocker'])
                    table['measured'] = today()
                    save(self.data, self.path)
            self.move(blocker, self.standing_position(blocker))


def show(data, robot):
    print('{:<12} {:>13} {:>13}  {}'.format('joint', 'estimate', 'measured', 'when'))
    for name in ORDER:
        joint = robot.joints[name]
        entry = data['joints'].get(name)
        measured = '{}-{}'.format(*entry['stops']) if entry else '-'
        print('{:<12} {:>13} {:>13}  {}'.format(name, '{}-{}'.format(joint.min, joint.max), measured,
                                               entry.get('measured', '') if entry else ''))
    for table in data['interference']:
        points = ', '.join('{}: {}-{}'.format(p['blocker'], *p['stops']) for p in table['points'])
        print('{} by {}: {}'.format(table['joint'], table['blocker'], points or '-'))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--stage', choices=('own', 'interference', 'both'), default='both')
    p.add_argument('--joint', action='append', help='only this joint (repeatable); for interference, '
                                                    'the pairs it is in')
    p.add_argument('--file', default=SAVE_FILE, help='where to keep the results (default {})'.format(SAVE_FILE))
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
    pairs = [pair for pair in PAIRS if not a.joint or set(pair) & set(a.joint)]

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
            calibrator.interference(pairs)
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
