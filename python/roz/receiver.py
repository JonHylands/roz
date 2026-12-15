"""Save Roz's live cycle log stream on a desktop or laptop.

    python3 -m roz.receiver                         # from roz-pi-zero.local:5555 into logs/runs/
    python3 -m roz.receiver --host 192.168.68.79 --dir ~/Dropbox/development/Roz/logs/runs

Connects to the logger process on the Pi (see roz/cyclelog.py), reconnects whenever the
connection drops, and writes each mission run to its own file, with the same name the Pi uses:
YYYY-MM-DD_HH-MM-SS_<mission>.jsonl. Standard library only, so it runs anywhere with Python 3.
"""

import argparse
import json
import os
import socket
import sys
import time

from .cyclelog import DEFAULT_PORT, run_filename


class RunWriter:
    """Writes the stream's runs to files, one per run."""

    def __init__(self, runs_dir, quiet=False):
        self.runs_dir = runs_dir
        self.quiet = quiet
        self.file = None
        self.path = None
        self.cycles = 0
        self.last_flush = time.monotonic()

    def say(self, message):
        if not self.quiet:
            print(time.strftime('%H:%M:%S'), message, flush=True)

    def line(self, data):
        try:
            record = json.loads(data)
        except ValueError:
            return
        kind = record.get('k')
        if kind == 'run':
            self.close()
            os.makedirs(self.runs_dir, exist_ok=True)
            self.path = os.path.join(self.runs_dir, run_filename(record['start'], record['mission']))
            rejoining = os.path.exists(self.path)
            self.file = open(self.path, 'ab')
            self.cycles = 0
            if rejoining:
                self.say('rejoined run: {}'.format(self.path))
                return  # the header is already at the top of the file
            self.say('run started: {}'.format(self.path))
        elif kind == 'ev' and not self.quiet:
            self.say('{}: {}'.format(record.get('src'), record.get('msg')))
        if self.file is None:
            return  # outside a run: events only, and those are in the Pi's text log
        self.file.write(data + b'\n')
        if kind == 'c':
            self.cycles += 1
        if kind == 'end':
            self.say('run ended: {} cycles{}'.format(
                record.get('cycles', self.cycles),
                ', {} dropped on the Pi'.format(record['dropped']) if record.get('dropped') else ''))
            self.close()
        elif time.monotonic() - self.last_flush > 1.0:
            self.file.flush()
            self.last_flush = time.monotonic()

    def close(self):
        if self.file is not None:
            self.file.close()
            self.file = None


def receive(host, port, writer, retry_s=2.0, once=False):
    """Connect, save runs, and reconnect after any drop. Returns when once is set and the link ends."""
    connected_before = False
    while True:
        try:
            with socket.create_connection((host, port), timeout=5) as sock:
                sock.settimeout(None)
                writer.say('connected to {}:{}'.format(host, port))
                connected_before = True
                buffer = b''
                while True:
                    chunk = sock.recv(65536)
                    if not chunk:
                        break
                    buffer += chunk
                    *lines, buffer = buffer.split(b'\n')
                    for data in lines:
                        if data:
                            writer.line(data)
            writer.say('disconnected')
        except OSError as e:
            if connected_before:
                writer.say('connection lost: {}'.format(e))
                connected_before = False
        writer.close()
        if once:
            return
        time.sleep(retry_s)


def main(argv=None):
    parser = argparse.ArgumentParser(prog='roz.receiver', description=__doc__.split('\n\n')[0])
    parser.add_argument('--host', default=os.getenv('ROZ_HOST', 'roz-pi-zero.local'))
    parser.add_argument('--port', type=int, default=DEFAULT_PORT)
    parser.add_argument('--dir', default=os.path.join('logs', 'runs'), help='where to save runs')
    parser.add_argument('--quiet', action='store_true', help="don't print events as they arrive")
    args = parser.parse_args(argv)
    try:
        receive(args.host, args.port, RunWriter(os.path.expanduser(args.dir), args.quiet))
    except KeyboardInterrupt:
        return 0


if __name__ == '__main__':
    sys.exit(main())
