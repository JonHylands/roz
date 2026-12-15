"""Run Roz.

    python3 -m roz                      # stand, then take missions from the URC
    python3 -m roz --mission Wander     # no URC: stand, then run one mission right away
    python3 -m roz --sim --mission "Quick Trip" --echo    # no hardware

The cycle log runs in its own process and serves the live stream on TCP port 5555
(see roz/cyclelog.py and docs/cycle-log-format.md).
"""

import argparse
import os

from . import cyclelog, interface, log, urc
from .navigators import MISSIONS
from .robot import Roz


def main():
    parser = argparse.ArgumentParser(prog='roz', description='Run the Roz quadruped.')
    parser.add_argument('--port', default=os.getenv('ROZ_BUS_PORT', interface.DEFAULT_PORT),
                        help='servo bus serial port (default %(default)s)')
    parser.add_argument('--urc-port', default=os.getenv('ROZ_URC_PORT', urc.DEFAULT_PORT),
                        help='URC bridge serial port (default %(default)s)')
    parser.add_argument('--mission', choices=sorted(MISSIONS),
                        help='run this mission immediately, without the URC')
    parser.add_argument('--sim', action='store_true', help='use a simulated bus (no hardware)')
    parser.add_argument('--world', default='room',
                        help='with --sim: a built-in world (room, chairs, corridor), a world JSON file, '
                             'or "none" for the plain fake bus')
    parser.add_argument('--sim-seed', type=int, help='with --sim: random seed for the world model')
    parser.add_argument('--log-dir', default=os.getenv('ROZ_LOG_DIR', 'logs'), help='log directory')
    parser.add_argument('--echo', action='store_true', help='also print log lines to the console')
    parser.add_argument('--log-port', type=int, default=int(os.getenv('ROZ_LOG_PORT', cyclelog.DEFAULT_PORT)),
                        help='TCP port for the live cycle log stream (default %(default)s)')
    parser.add_argument('--no-cycle-log', action='store_true', help='do not run the cycle log process')
    parser.add_argument('--seconds', type=float, help='end the mission after this many seconds of running')
    args = parser.parse_args()

    log.configure(log_dir=args.log_dir, echo=args.echo)
    robot = Roz(port_name=args.port, urc_port_name=None if args.mission else args.urc_port)
    robot.mission_seconds = args.seconds
    if args.sim:
        if args.world == 'none':
            from .sim import SimInterface
            robot.interface = SimInterface(robot)
        else:
            from .world import WorldSimInterface
            robot.interface = WorldSimInterface(robot, args.world, seed=args.sim_seed)
    if not args.no_cycle_log:
        # Start the logger before pinning, so its process doesn't inherit the control core.
        robot.cycle_log = cyclelog.CycleLog(log_dir=args.log_dir, port=args.log_port).start()
    cyclelog.pin_to_core(cyclelog.CORE_CONTROL)
    try:
        run(robot, args)
    finally:
        if robot.cycle_log is not None:
            robot.cycle_log.stop()


def run(robot, args):
    if args.mission is None:
        robot.run()
        return

    try:
        robot.setup_to_run()
        robot.navigator_class = MISSIONS[args.mission]
        robot.paused = False
        robot.run_with(robot.navigator_class(robot))
    except KeyboardInterrupt:
        log.log('Interrupted')
    finally:
        robot.finish()


if __name__ == '__main__':
    main()
