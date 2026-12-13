"""Run Roz.

    python3 -m roz                      # stand, then take missions from the URC
    python3 -m roz --mission Wander     # no URC: stand, then run one mission right away
    python3 -m roz --sim --mission "Quick Trip" --echo    # no hardware
"""

import argparse
import os

from . import interface, log, urc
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
    parser.add_argument('--log-dir', default=os.getenv('ROZ_LOG_DIR', 'logs'), help='log directory')
    parser.add_argument('--echo', action='store_true', help='also print log lines to the console')
    args = parser.parse_args()

    log.configure(log_dir=args.log_dir, echo=args.echo)
    robot = Roz(port_name=args.port, urc_port_name=None if args.mission else args.urc_port)
    if args.sim:
        from .sim import SimInterface
        robot.interface = SimInterface(robot)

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
