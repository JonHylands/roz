"""Walk on the stand and read every leg servo's voltage, to see where the bus sags.

    python3 tools/voltsurvey.py              # 30 s, Roz on the stand
    python3 tools/voltsurvey.py --seconds 20

Roz stands, walks straight ahead (the Straight bench mission) and reads one leg servo's present
voltage each 20 ms cycle, in turn: a full sweep of servos 1..12 every 240 ms. At the end it prints
each servo's minimum, 10th percentile and mean, grouped by leg. Each servo measures at its own
connector while it works, so a leg or chain that reads low points to a wiring or connector drop;
low everywhere points to the supply side (the power board or the input).
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from roz import interface as bus           # noqa: E402
from roz.interface import BusError         # noqa: E402
from roz.navigators import StraightNavigator  # noqa: E402
from roz.robot import Roz                  # noqa: E402

LEG_SERVOS = range(1, 13)


class SurveyNavigator(StraightNavigator):
    name = 'Volt Survey Navigator'

    def __init__(self, robot):
        super().__init__(robot)
        self.readings = {i: [] for i in LEG_SERVOS}
        self.failed = 0
        self.next_id = 1

    def handle_walking(self):
        super().handle_walking()
        servo_id, self.next_id = self.next_id, self.next_id % 12 + 1
        try:
            self.readings[servo_id].append(self.robot.interface.read_data(servo_id, bus.AX_PRESENT_VOLTAGE, 1)[0] / 10.0)
        except BusError:
            self.failed += 1


def report(robot, nav):
    names = {j.servo.id: n for n, j in robot.joints.items()}
    print('\nservo              n    min   p10   mean')
    for leg in ('LF', 'RF', 'LR', 'RR'):
        for servo_id in LEG_SERVOS:
            if not names[servo_id].startswith(leg):
                continue
            v = sorted(nav.readings[servo_id])
            if not v:
                print('{:2} {:13}  no readings'.format(servo_id, names[servo_id]))
                continue
            print('{:2} {:13} {:4} {:5.1f} {:5.1f} {:6.2f}'.format(
                servo_id, names[servo_id], len(v), v[0], v[len(v) // 10], sum(v) / len(v)))
    every = sorted(x for v in nav.readings.values() for x in v)
    if every:
        print('all            {:5} {:5.1f} {:5.1f} {:6.2f}   ({} failed reads)'.format(
            len(every), every[0], every[len(every) // 10], sum(every) / len(every), nav.failed))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--seconds', type=float, default=30)
    p.add_argument('--port', default=None, help='servo bus port (default: the USB2AX, found by name)')
    p.add_argument('--sim', action='store_true', help='a fake bus, to try the tool')
    a = p.parse_args()

    robot = Roz(port_name=a.port, urc_port_name=None)
    if a.sim:
        from roz.sim import SimInterface
        robot.interface = SimInterface(robot)
    robot.mission_seconds = a.seconds
    nav = None
    try:
        robot.setup_to_run()
        nav = SurveyNavigator(robot)
        robot.paused = False
        robot.run_with(nav)
    finally:
        robot.finish()
        if nav is not None:
            report(robot, nav)


if __name__ == '__main__':
    main()
