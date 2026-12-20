"""Save Roz's live cycle log stream on a desktop or laptop.

    python3 -m roz.receiver                         # from roz-pi-zero.local:5555 into logs/runs/
    python3 -m roz.receiver --host 192.168.68.79 --dir ~/Dropbox/development/Roz/logs/runs
    python3 -m roz.receiver --live                  # also serve the live viewer at http://localhost:8765/

Connects to the logger process on the Pi (see roz/cyclelog.py), reconnects whenever the
connection drops, and writes each mission run to its own file, with the same name the Pi uses:
YYYY-MM-DD_HH-MM-SS_<mission>.jsonl. Standard library only, so it runs anywhere with Python 3.

With --live it also runs a small web server for the timeline viewer (viewer/timeline.html):
`/` serves the viewer, which then follows the run as it happens, and `/stream` re-sends the stream
as server-sent events (one JSON record per event). A viewer that connects mid-run gets the run so
far first. It listens on localhost only, unless --live-host says otherwise.
"""

import argparse
import http.server
import json
import os
import queue
import socket
import sys
import threading
import time

from .cyclelog import DEFAULT_PORT, run_filename


VIEWER_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'viewer', 'timeline.html')
DEFAULT_LIVE_PORT = 8765


class LiveHub:
    """Holds the current run's records and fans new ones out to live viewers.

    Each viewer gets the current run from its header first, then every record as it arrives.
    Records outside a run (events while standing) go to connected viewers but aren't kept.
    """
    MAX_QUEUE = 200000   # records per viewer (over an hour of run); one that falls this far behind is dropped

    def __init__(self):
        self.lock = threading.Lock()
        self.run_lines = []       # the current run, header first (empty outside a run)
        self.run_header = None
        self.viewers = []
        self.connected = False

    def publish(self, data, record):
        kind = record.get('k')
        with self.lock:
            if kind == 'run':
                if data != self.run_header:   # a reconnect re-sends the same header: keep the run
                    self.run_lines = []
                    self.run_header = data
                    self.run_lines.append(data)
                    self._send(data)
                return
            if self.run_header is not None:
                self.run_lines.append(data)
            self._send(data)
            if kind == 'end':
                self.run_lines = []
                self.run_header = None

    def link(self, connected):
        """Tell viewers whether the robot link is up (a `link` record; the viewer shows it)."""
        with self.lock:
            self.connected = connected
            self._send(json.dumps({'k': 'link', 'up': connected, 'at': time.strftime('%H:%M:%S')}).encode())

    def _send(self, data):
        for q in list(self.viewers):
            try:
                q.put_nowait(data)
            except queue.Full:
                # Too far behind: end its stream (the viewer reconnects and starts the run again).
                self.viewers.remove(q)
                while True:
                    try:
                        q.get_nowait()
                    except queue.Empty:
                        break
                q.put_nowait(None)

    def subscribe(self):
        """A new viewer: returns its queue, preloaded with the run so far."""
        q = queue.Queue(self.MAX_QUEUE)
        with self.lock:
            q.put_nowait(json.dumps({'k': 'link', 'up': self.connected, 'at': time.strftime('%H:%M:%S')}).encode())
            lines = self.run_lines
            if len(lines) > self.MAX_QUEUE - 10:
                lines = lines[:1] + lines[-(self.MAX_QUEUE - 11):]   # always the header first
            for data in lines:
                q.put_nowait(data)
            self.viewers.append(q)
        return q

    def unsubscribe(self, q):
        with self.lock:
            if q in self.viewers:
                self.viewers.remove(q)


def make_live_handler(hub, viewer_path):
    class Handler(http.server.BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *args):
            pass

        def do_GET(self):
            path = self.path.split('?')[0]
            if path in ('/', '/index.html', '/timeline.html'):
                self._viewer()
            elif path == '/stream':
                self._stream()
            else:
                self.send_error(404)

        def _viewer(self):
            try:
                with open(viewer_path, 'rb') as f:
                    body = f.read()
            except OSError:
                self.send_error(404, 'viewer not found at ' + viewer_path)
                return
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def _stream(self):
            q = hub.subscribe()
            try:
                self.send_response(200)
                self.send_header('Content-Type', 'text/event-stream')
                self.send_header('Cache-Control', 'no-store')
                self.send_header('Access-Control-Allow-Origin', '*')   # a viewer opened from file:// too
                self.end_headers()
                while True:
                    try:
                        data = q.get(timeout=15)
                    except queue.Empty:
                        self.wfile.write(b': keepalive\n\n')
                        self.wfile.flush()
                        continue
                    if data is None:
                        break                   # dropped for falling behind
                    chunk, done = [data], False
                    while len(chunk) < 500:     # send what has piled up in one write
                        try:
                            more = q.get_nowait()
                        except queue.Empty:
                            break
                        if more is None:
                            done = True
                            break
                        chunk.append(more)
                    self.wfile.write(b''.join(b'data: ' + d + b'\n\n' for d in chunk))
                    self.wfile.flush()
                    if done:
                        break
            except (OSError, ValueError):
                pass   # the viewer went away
            finally:
                hub.unsubscribe(q)

    return Handler


def serve_live(hub, host, port, viewer_path=VIEWER_PATH):
    """Start the live viewer's web server in a background thread. Returns the server."""
    server = http.server.ThreadingHTTPServer((host, port), make_live_handler(hub, viewer_path))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, name='roz-live', daemon=True).start()
    return server


class RunWriter:
    """Writes the stream's runs to files, one per run (and passes every record to a LiveHub, if given).
    With runs_dir None it saves nothing (`python3 -m roz --live`, where the logger already saves them)."""

    def __init__(self, runs_dir, quiet=False, hub=None):
        self.runs_dir = runs_dir
        self.quiet = quiet
        self.hub = hub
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
        if self.hub is not None:
            self.hub.publish(data, record)
        if kind == 'run':
            self.close()
            if self.runs_dir is None:
                return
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


def keep_alive(sock, idle_s=5, interval_s=2, count=3):
    """Have the OS probe a quiet connection, so a robot that vanished (power cut, crash, out of WiFi
    range) ends it in about idle + interval x count seconds. Without this, recv waits for ever on a
    connection whose other end has gone without closing it."""
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
    for name, value in (('TCP_KEEPIDLE', idle_s), ('TCP_KEEPALIVE', idle_s),   # Linux; macOS
                        ('TCP_KEEPINTVL', interval_s), ('TCP_KEEPCNT', count)):
        if hasattr(socket, name):
            try:
                sock.setsockopt(socket.IPPROTO_TCP, getattr(socket, name), value)
            except OSError:
                pass


def receive(host, port, writer, retry_s=2.0, once=False, warn=True):
    """Connect, save runs, and reconnect after any drop. Returns when once is set and the link ends.
    warn: say (once) when the robot can't be reached."""
    connected_before = False
    warned = not warn
    while True:
        try:
            with socket.create_connection((host, port), timeout=5) as sock:
                sock.settimeout(None)
                keep_alive(sock)
                writer.say('connected to {}:{}'.format(host, port))
                connected_before = True
                warned = False
                if writer.hub is not None:
                    writer.hub.link(True)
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
            elif not warned:
                # Said once, so a receiver started before the robot doesn't look dead.
                print(time.strftime('%H:%M:%S'), "can't reach {}:{} ({}); retrying every {:g} s{}".format(
                    host, port, e, retry_s,
                    '' if host in ('localhost', '127.0.0.1') else ' (for a --sim run on this machine, use --host localhost)'),
                    flush=True)
                warned = True
        if writer.hub is not None and writer.hub.connected:
            writer.hub.link(False)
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
    parser.add_argument('--live', action='store_true', help='serve the live timeline viewer')
    parser.add_argument('--live-port', type=int, default=DEFAULT_LIVE_PORT, help='its port (default %(default)s)')
    parser.add_argument('--live-host', default='127.0.0.1',
                        help='address to serve it on (default %(default)s; 0.0.0.0 for other machines)')
    args = parser.parse_args(argv)
    hub = None
    if args.live:
        hub = LiveHub()
        serve_live(hub, args.live_host, args.live_port)
        shown = 'localhost' if args.live_host in ('127.0.0.1', '0.0.0.0') else args.live_host
        print('live viewer: http://{}:{}/'.format(shown, args.live_port), flush=True)
    try:
        receive(args.host, args.port, RunWriter(os.path.expanduser(args.dir), args.quiet, hub))
    except KeyboardInterrupt:
        return 0


if __name__ == '__main__':
    sys.exit(main())
