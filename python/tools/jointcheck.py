"""Stand Roz up, move one joint away from its standing position and back, then lie down.

For checking which way a servo turns, on the stand:

    python3 tools/jointcheck.py "Head Yaw" 150     # +150 units (about 44 degrees), held 3 s
    python3 tools/jointcheck.py "Tail End" 150

Positive offsets raise the servo position. The move is the usual slow-in/slow-out transition.
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from roz.robot import Roz   # noqa: E402


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('joint', help='joint name, e.g. "Head Yaw"')
    p.add_argument('offset', type=int, help='servo units to add to the standing position')
    p.add_argument('--hold', type=float, default=3.0, help='seconds to hold (default 3)')
    p.add_argument('--port', default=None, help='servo bus port (default: the USB2AX, found by name)')
    p.add_argument('--sim', action='store_true', help='a fake bus, to try the tool')
    a = p.parse_args()

    robot = Roz(port_name=a.port, urc_port_name=None)
    joints = robot.joints
    if a.joint not in joints:
        sys.exit('no joint {!r}; joints: {}'.format(a.joint, ', '.join(sorted(joints))))
    servo = joints[a.joint].servo

    if a.sim:
        from roz.sim import SimInterface
        robot.interface = SimInterface(robot)
    robot.connect()
    try:
        robot.stand_up()
        standing = robot.standing_pose()
        moved = list(standing)
        index = servo.id - 1
        moved[index] = max(0, min(1023, standing[index] + a.offset))
        print('{} (servo {}): {} -> {}'.format(a.joint, servo.id, standing[index], moved[index]), flush=True)
        robot.transition_to(moved)
        time.sleep(a.hold)
        robot.transition_to(standing)
        robot.lie_down()
        robot.torque_off()
    finally:
        robot.disconnect()


if __name__ == '__main__':
    main()
