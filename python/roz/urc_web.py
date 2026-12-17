"""Serve the web URC (urc-large/web) and link it to a robot, over HTTP.

A copy of urc-large/web/urc_web.py: change that one, then copy it here.

The handheld URC talks ESP-NOW to an ESP32 bridge on the robot. A phone or
tablet can't, so the web URC talks to the robot's computer directly, with
the same JSON packets:

    GET  /                the web URC (static files from web_dir)
    GET  /urc/events      Server-Sent Events: first an event "hello"
                          {"robot": "ROZ", "server": ...}, then each packet
                          the robot sends, one JSON object per message
    POST /urc/send        one packet from the URC, as a JSON object
    POST /urc/log         a line of text for the robot's log (the page's errors)

Every connected page gets every packet. A packet from any page goes to
on_packet(packet), called on the HTTP server's thread.

Standard library only (Python 3.7+). The copy here is the original;
Roz's python/roz/urc_web.py is a copy of it. tools/robot_sim.py --web
uses it to test the web URC without a robot.

    server = URCWebServer('ROZ', on_packet, web_dir='~/urc-web', port=8080)
    server.start()
    server.send({'rv': 11.8})
"""

import http.server
import json
import os
import queue
import socketserver
import threading
import time

DEFAULT_PORT = 8080
KEEPALIVE_S = 5      # a comment line this often, so dead connections are noticed
QUEUE_PACKETS = 200  # per page; a page that falls this far behind loses packets
MAX_PACKET = 16384


class URCWebServer:

    def __init__(self, robot, on_packet, web_dir=None, host='0.0.0.0', port=DEFAULT_PORT,
                 server_name='urc_web', log=None):
        self.robot = robot
        self.on_packet = on_packet
        self.web_dir = os.path.abspath(os.path.expanduser(web_dir)) if web_dir else None
        self.host = host
        self.port = port
        self.server_name = server_name
        self.log = log or (lambda message: print(message, flush=True))
        self.clients = []
        self.clients_lock = threading.Lock()
        self.httpd = None
        self.thread = None
        self.dropped = 0

    # -- life ----------------------------------------------------------------

    def start(self):
        handler = make_handler(self)

        class Server(socketserver.ThreadingMixIn, http.server.HTTPServer):
            daemon_threads = True
            allow_reuse_address = True

        Server.handle_error = quiet_errors
        self.httpd = Server((self.host, self.port), handler)
        self.thread = threading.Thread(target=self.httpd.serve_forever, name='urc-web', daemon=True)
        self.thread.start()
        where = self.web_dir if self.web_dir and os.path.isdir(self.web_dir) else 'no web dir: link only'
        self.log('web URC on http://{}:{}/ ({})'.format(self.host, self.port, where))
        return self

    def close(self):
        if self.httpd is not None:
            self.httpd.shutdown()
            self.httpd.server_close()
            self.httpd = None
        with self.clients_lock:
            for q in self.clients:
                q.put(None)
            self.clients = []

    # -- packets -------------------------------------------------------------

    def send(self, packet):
        """Send a packet (a dict, or JSON text) to every connected page."""
        data = packet if isinstance(packet, str) else json.dumps(packet, separators=(',', ':'))
        with self.clients_lock:
            for q in self.clients:
                try:
                    q.put_nowait(data)
                except queue.Full:
                    self.dropped += 1

    # The same name as Roz's URCInterface, so either can be used.
    send_packet = send

    @property
    def connected(self):
        with self.clients_lock:
            return len(self.clients)

    def _subscribe(self):
        q = queue.Queue(QUEUE_PACKETS)
        with self.clients_lock:
            self.clients.append(q)
        return q

    def _unsubscribe(self, q):
        with self.clients_lock:
            if q in self.clients:
                self.clients.remove(q)


def quiet_errors(httpd, request, client_address):
    """Phones drop idle connections all the time: say nothing about resets, as before about the rest."""
    import sys
    if isinstance(sys.exc_info()[1], (ConnectionResetError, BrokenPipeError, TimeoutError)):
        return
    socketserver.BaseServer.handle_error(httpd, request, client_address)


def make_handler(server):

    class Handler(http.server.SimpleHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def __init__(self, *args, **kwargs):
            super().__init__(*args, directory=server.web_dir or os.devnull, **kwargs)

        def log_message(self, *args):
            pass

        def end_headers(self):
            # Pages are small; always fetch the latest (they change while developing).
            if not self.path.startswith('/urc/'):
                self.send_header('Cache-Control', 'no-cache')
            super().end_headers()

        def do_GET(self):
            if self.path.split('?')[0] == '/urc/events':
                self._events()
                return
            if not server.web_dir or not os.path.isdir(server.web_dir):
                self.send_error(404, 'no web URC here (web dir not set)')
                return
            super().do_GET()

        def do_POST(self):
            path = self.path.split('?')[0]
            if path not in ('/urc/send', '/urc/log'):
                self.send_error(404)
                return
            length = int(self.headers.get('Content-Length') or 0)
            if length <= 0 or length > MAX_PACKET:
                self.send_error(400, 'bad length')
                return
            body = self.rfile.read(length)
            if path == '/urc/log':
                self.send_response(204)
                self.send_header('Content-Length', '0')
                self.end_headers()
                server.log('web URC {}: {}'.format(self.client_address[0], body.decode(errors='replace')[:2000]))
                return
            try:
                packet = json.loads(body)
            except ValueError:
                self.send_error(400, 'not JSON')
                return
            if not isinstance(packet, dict):
                self.send_error(400, 'not a JSON object')
                return
            self.send_response(204)
            self.send_header('Content-Length', '0')
            self.end_headers()
            try:
                server.on_packet(packet)
            except Exception as e:  # the robot's problem, not the page's
                server.log('ERROR handling web URC packet {}: {!r}'.format(packet, e))

        def _events(self):
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-cache')
            self.send_header('Connection', 'keep-alive')
            self.send_header('X-Accel-Buffering', 'no')
            self.end_headers()
            self.close_connection = True
            q = server._subscribe()
            server.log('web URC connected from {} ({} open)'.format(self.client_address[0], server.connected))
            try:
                hello = json.dumps({'robot': server.robot, 'server': server.server_name})
                self.wfile.write('retry: 1000\nevent: hello\ndata: {}\n\n'.format(hello).encode())
                self.wfile.flush()
                last = time.monotonic()
                while True:
                    try:
                        data = q.get(timeout=1.0)
                    except queue.Empty:
                        data = ''
                    if data is None:
                        break
                    chunk = b''
                    if data:
                        chunk = b'data: ' + data.encode() + b'\n\n'
                        # Send whatever else is waiting in the same write.
                        while not q.empty() and len(chunk) < 32768:
                            more = q.get_nowait()
                            if more is None:
                                q.put(None)  # stop after this write
                                break
                            chunk += b'data: ' + more.encode() + b'\n\n'
                    if not chunk and time.monotonic() - last < KEEPALIVE_S:
                        continue
                    self.wfile.write(chunk or b': ping\n\n')
                    self.wfile.flush()
                    last = time.monotonic()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                server._unsubscribe(q)
                server.log('web URC disconnected from {} ({} open)'.format(self.client_address[0], server.connected))

    return Handler
