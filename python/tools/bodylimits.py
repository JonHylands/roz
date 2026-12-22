"""Print how far the body can move in the IK with the feet planted, against the measured joint
limits (roz/joint_limits.json): each body axis alone, and in pairs. No robot needed.

    python3 tools/bodylimits.py
    python3 tools/bodylimits.py --limits ~/roz-calibration/joint_limits.json

See roz/bodylimits.py for what counts as a limit.
"""
import argparse
import os
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from roz import bodylimits, log   # noqa: E402
from roz.limits import LIMITS_FILE, JointLimits   # noqa: E402
from roz.robot import Roz   # noqa: E402
from roz.sim import SimInterface   # noqa: E402


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--limits', default=LIMITS_FILE, help='joint limits file (default: roz/joint_limits.json)')
    a = p.parse_args()
    limits = JointLimits.load(a.limits)
    if limits is None:
        sys.exit('no joint limits at {}'.format(a.limits))
    log.configure(log_dir=tempfile.mkdtemp(prefix='roz-bodylimits-'), echo=False)   # the robot's own log lines
    robot = Roz(urc_port_name=None)
    robot.interface = SimInterface(robot)
    print(bodylimits.report(robot, limits))


if __name__ == '__main__':
    main()
