"""Bus noise against tail position: which tail position (or cable) corrupts the servo bus?

The IK tests on 2026-12-22 showed the head board dropping packets for a bad checksum at 3-7 a
second whenever Tail End was off centre (0-1 a second otherwise), and the odd head read lost with
them. This stands Roz up, runs mission-like bus traffic at 50 Hz (every servo's goal written and
the head's bus counts read each cycle), and:

  1. holds the joint at a series of offsets from its standing position, printing each second the
     head's bad-checksum count, its answered reads and the reads the Pi lost;
  2. turns that one servo's torque off so you can bend the tail by hand and wiggle its cables,
     with the same readout (press Enter to finish);
  3. holds it where you left it, lies down and turns torque off.

On the stand (2026-12-22) nothing made noise: not the holds, not bending it by hand. On the floor
the noise went with the Tail End's load (its motor pushing, e.g. the knob on the floor), and the
Tail Base working as hard made none. --push tests that: the joint holds its standing position with
torque on while you push it sideways by hand, and each second shows the most load it read (percent
of full torque) beside the noise. Try it on Tail End and on Tail Base.

Stop Roz first (it holds the bus port), and put Roz on the stand:

    sudo systemctl stop roz
    python3 tools/tailnoise.py                      # Tail End
    python3 tools/tailnoise.py --joint "Tail Base"
    python3 tools/tailnoise.py --push                 # push Tail End by hand, torque on
    python3 tools/tailnoise.py --push --joint "Tail Base"
    sudo systemctl start roz
"""
import argparse
import os
import select
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from roz import interface as bus   # noqa: E402
from roz.interface import BusError   # noqa: E402
from roz.robot import Roz, signed_ax   # noqa: E402
from roz.sensors import HEAD_BOARD_ID, HeadBusCountsSensor   # noqa: E402

CYCLE_S = 0.02
AX_PRESENT_LOAD = 40
OFFSETS = (0, 150, 240, 0, -150, -240, 0)   # servo units; the tail curls +-240 when walking


class Counter:
    """The head's running bus counts, as deltas over each second."""

    def __init__(self, robot):
        self.robot = robot
        self.last = None
        self.reset()

    def reset(self):
        self.bad = self.answered = self.reads = self.lost = 0

    def poll(self):
        self.reads += 1
        try:
            data = self.robot.interface.read_data(HEAD_BOARD_ID, HeadBusCountsSensor.control_table_address, 2,
                                                  timeout_ms=20)
        except BusError:
            self.lost += 1
            return
        if self.last is not None:
            self.answered += (data[0] - self.last[0]) % 256
            self.bad += (data[1] - self.last[1]) % 256
        self.last = data

    def line(self):
        return 'bad checksums {:3d}  head answered {:3d} of {:3d}  lost {:d}'.format(
            self.bad, self.answered, self.reads, self.lost)


def run_for(robot, counter, seconds, servos, label, position_of=None, stop_on_enter=False, each_cycle=None):
    """Mission-like traffic for `seconds` (or until Enter): write goals, read the head's counts.
    Prints a line a second; returns the totals (bad checksums, lost reads, seconds)."""
    totals = [0, 0, 0]
    start = next_tick = time.monotonic()
    second_end = start + 1.0
    counter.reset()
    while True:
        now = time.monotonic()
        if seconds is not None and now - start >= seconds:
            break
        if stop_on_enter and select.select([sys.stdin], [], [], 0)[0]:
            sys.stdin.readline()
            break
        try:
            if servos:
                robot.interface.sync_write_positions(servos)
        except BusError as e:
            print('  sync write failed: {}'.format(e))
        counter.poll()
        if each_cycle is not None:
            each_cycle()
        if now >= second_end:
            where = ''
            if position_of is not None:
                where = 'at {:4}  '.format(position_of())
            print('  {:<22} {}{}'.format(label, where, counter.line()), flush=True)
            totals[0] += counter.bad
            totals[1] += counter.lost
            totals[2] += 1
            counter.reset()
            second_end += 1.0
        next_tick += CYCLE_S
        delay = next_tick - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        else:
            next_tick = time.monotonic()
    return totals


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--joint', default='Tail End', help='the joint to test (default "Tail End")')
    p.add_argument('--hold', type=float, default=5.0, help='seconds at each offset (default 5)')
    p.add_argument('--no-hand', action='store_true', help='skip the by-hand stage')
    p.add_argument('--push', action='store_true',
                   help='only a push stage: torque on, you push the joint by hand, its load is shown')
    p.add_argument('--port', default=None, help='servo bus port (default: the USB2AX, found by name)')
    p.add_argument('--sim', action='store_true', help='a fake bus, to try the tool')
    a = p.parse_args()

    robot = Roz(port_name=a.port, urc_port_name=None)
    if a.joint not in robot.joints:
        sys.exit('no joint {!r}; joints: {}'.format(a.joint, ', '.join(sorted(robot.joints))))
    joint = robot.joints[a.joint]
    servo = joint.servo
    if a.sim:
        from roz.sim import SimInterface
        robot.interface = SimInterface(robot)
    robot.connect()
    port = getattr(robot.interface, 'port', None)
    if port is not None:
        port.write_timeout = 0.5   # a stuck USB2AX raises instead of hanging
    counter = Counter(robot)
    summary = []
    try:
        robot.stand_up()
        standing = robot.standing_pose()
        servos = robot.servos
        for s, position in zip(servos, standing):
            s.desired_position = position
        centre = servo.desired_position
        if a.push:
            print('{} (servo {}) holding {} with torque on: push it sideways by hand, gently at first, '
                  'then harder, each way. Press Enter to finish.'.format(a.joint, servo.id, centre), flush=True)
            peak = [0]

            def sample():
                try:
                    load = signed_ax(robot.interface.read_u16(servo.id, AX_PRESENT_LOAD)) * 100 // 1023
                except BusError:
                    return
                if abs(load) > abs(peak[0]):
                    peak[0] = load

            def shown():
                text = 'load {:+4d}%'.format(peak[0])
                peak[0] = 0
                return text
            bad, lost, secs = run_for(robot, counter, None, servos, 'push', position_of=shown,
                                      stop_on_enter=True, each_cycle=sample)
            print('\npush: {:.1f} bad checksums/s, {} lost reads over {} s'.format(bad / max(secs, 1), lost, secs))
            robot.lie_down()
            robot.torque_off()
            return
        print('{} (servo {}), standing at {}. Holding each offset {:g} s.'.format(a.joint, servo.id, centre, a.hold))
        for offset in OFFSETS:
            target = max(joint.min, min(joint.max, centre + offset))
            robot.transition_to([target if s is servo else s.desired_position for s in servos])
            for s, position in zip(servos, standing):
                s.desired_position = target if s is servo else position
            bad, lost, secs = run_for(robot, counter, a.hold, servos, '{:+d}'.format(offset),
                                      position_of=lambda: target)
            summary.append(('{:+d} ({})'.format(offset, target), bad, lost, secs))

        if not a.no_hand:
            print('\n{} torque off: bend it by hand, slowly, end to end, then wiggle its cable and the '
                  'tail\'s connectors. Press Enter to finish.'.format(a.joint), flush=True)
            robot.interface.write_u8(servo.id, bus.AX_TORQUE_ENABLE, 0)
            others = [s for s in servos if s is not servo]   # a goal write would turn its torque back on

            def present():
                try:
                    return robot.interface.read_u16(servo.id, bus.AX_PRESENT_POSITION)
                except BusError:
                    return '?'
            bad, lost, secs = run_for(robot, counter, None, others, 'by hand', position_of=present,
                                      stop_on_enter=True)
            summary.append(('by hand', bad, lost, secs))
            # Hold where it was left, then back to standing.
            here = present()
            servo.desired_position = here if isinstance(here, int) else centre
            robot.interface.write_u16(servo.id, bus.AX_GOAL_POSITION, servo.desired_position)
            robot.interface.write_u8(servo.id, bus.AX_TORQUE_ENABLE, 1)
            robot.transition_to(standing)

        print('\n{:<16} {:>16} {:>10}'.format('offset', 'bad checksums/s', 'lost reads'))
        for label, bad, lost, secs in summary:
            print('{:<16} {:>16.1f} {:>10d}'.format(label, bad / max(secs, 1), lost))
        robot.lie_down()
        robot.torque_off()
    except KeyboardInterrupt:
        print('\nInterrupted: lying down')
        robot.lie_down()
        robot.torque_off()
    finally:
        robot.disconnect()


if __name__ == '__main__':
    main()
