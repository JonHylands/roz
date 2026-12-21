"""Run Roz.

    python3 -m roz                      # stand, then take missions from the URC (or the web URC, port 8080)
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


def build_parser():
    parser = argparse.ArgumentParser(prog='roz', description='Run the Roz quadruped.')
    parser.add_argument('--port', default=os.getenv('ROZ_BUS_PORT', interface.DEFAULT_PORT),
                        help='servo bus serial port (default: the USB2AX, found by name; see find_bus_port)')
    # The ESP32 URC bridge is gone (2026-12-19: the web URC only): Roz opens one on its UART,
    # /dev/ttyAMA0, only when asked. (That UART was to be the Nicla Vision's; it is on USB now.)
    parser.add_argument('--urc-port', default=os.getenv('ROZ_URC_PORT') or None,
                        help='the old ESP32 URC bridge, on this serial port (e.g. {}); default none'.format(urc.DEFAULT_PORT))
    parser.add_argument('--web-port', type=int, default=int(os.getenv('ROZ_WEB_PORT', urc.DEFAULT_WEB_PORT)),
                        help='serve the web URC (a phone or tablet) on this port, 0 for none (default %(default)s)')
    parser.add_argument('--web-dir', default=os.getenv('ROZ_WEB_DIR', urc.DEFAULT_WEB_DIR),
                        help="the web URC's files: a copy of urc-large/web (default %(default)s)")
    parser.add_argument('--mission', choices=sorted(MISSIONS),
                        help='run this mission immediately, without the URC')
    parser.add_argument('--sim', action='store_true', help='use a simulated bus (no hardware)')
    parser.add_argument('--world', default='room',
                        help='with --sim: a built-in world (room, chairs, house, corridor), a world JSON file, '
                             'or "none" for the plain fake bus')
    parser.add_argument('--sim-seed', type=int, help='with --sim: random seed for the world model')
    parser.add_argument('--log-dir', default=os.getenv('ROZ_LOG_DIR', 'logs'), help='log directory')
    parser.add_argument('--echo', action='store_true', help='also print log lines to the console')
    parser.add_argument('--log-port', type=int, default=int(os.getenv('ROZ_LOG_PORT', cyclelog.DEFAULT_PORT)),
                        help='TCP port for the live cycle log stream (default %(default)s)')
    parser.add_argument('--no-cycle-log', action='store_true', help='do not run the cycle log process')
    parser.add_argument('--live', action='store_true',
                        help='also serve the live timeline viewer (http://localhost:8765/), as roz.receiver --live does')
    parser.add_argument('--live-port', type=int, default=8765, help='its port (default %(default)s)')
    parser.add_argument('--live-host', default='127.0.0.1',
                        help='address to serve it on (default %(default)s; 0.0.0.0 for other machines, e.g. a tablet)')
    parser.add_argument('--trip-mm', type=float,
                        help='Quick Trip: distance to the end zone in mm (default 4630, the competition length)')
    parser.add_argument('--seconds', type=float, help='end the mission after this many seconds of running')
    parser.add_argument('--no-stuck', action='store_true',
                        help='turn off stuck detection and the escape (task 8), as the Smalltalk ran')
    return parser


def main():
    args = build_parser().parse_args()

    log.configure(log_dir=args.log_dir, echo=args.echo)
    robot = Roz(port_name=args.port, urc_port_name=None if args.mission else args.urc_port,
                urc_web_port=None if args.mission else (args.web_port or None), urc_web_dir=args.web_dir,
                urc_video_dir=os.path.join(args.log_dir, 'videos'))
    robot.mission_seconds = args.seconds
    robot.trip_length_mm = args.trip_mm
    robot.stuck_detection = not args.no_stuck
    if not args.sim:
        robot.shutdown_command = ['sudo', '-n', 'shutdown', '-h', 'now']  # the URC's POWER screen
        robot.phone_clock.command = ['sudo', '-n', 'date', '-u', '-s']    # the clock, from the web URC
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
    if args.live:
        if args.no_cycle_log:
            parser.error('--live needs the cycle log')
        start_live_viewer(args.log_port, args.live_port, args.live_host)
    cyclelog.pin_to_core(cyclelog.CORE_CONTROL)
    try:
        run(robot, args)
    finally:
        if robot.cycle_log is not None:
            robot.cycle_log.stop()


def start_live_viewer(log_port, live_port, live_host='127.0.0.1'):
    """Serve the live viewer from this process, fed from the cycle log's stream on this machine."""
    import threading
    from . import receiver
    hub = receiver.LiveHub()
    receiver.serve_live(hub, live_host, live_port)
    writer = receiver.RunWriter(None, quiet=True, hub=hub)   # the logger already saves the runs
    threading.Thread(target=receiver.receive, args=('localhost', log_port, writer, 0.5, False, False), daemon=True).start()
    print('live viewer: http://localhost:{}/'.format(live_port)
          + ('' if live_host in ('127.0.0.1', 'localhost') else ' (and from other machines at this one\'s address)'), flush=True)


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
