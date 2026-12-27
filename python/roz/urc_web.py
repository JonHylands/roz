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
    GET  /urc/time        {"ms": the robot's clock, Unix ms}: the camera pane
                          measures the phone's clock against it
    GET  /urc/video?name=N            {"size": bytes received so far, "done": bool}
    POST /urc/video?name=N&offset=O   the next part of a recording (at most
                          MAX_VIDEO_PART bytes), appended if O is the size so
                          far; answers {"size": ...} either way, so the page can
                          carry on from there after a lost connection
    POST /urc/video?name=N&done=1     the recording is complete: its JSON
                          details (when each stretch of it was recorded) are
                          the body, kept beside it as N's name with .json

Any other GET goes first to on_get(handler, path, query), if given: it answers
(with the handler's send_response, wfile and so on) and returns True, or returns
False to leave it to the static files. (Roz: its run viewer, roz/runs_web.py.)

Recordings (the web URC's camera pane, js/camera.js) go to video_dir; with none
the video URLs answer 404. Names are letters, digits, "_", "-" and one ".",
ending .webm or .mp4.

Each page names itself with ?urc=<id> on both URLs (letters and digits, a
random one per page). Its packets reach on_packet(packet) with "urc":
"web-<id>" added, called on the HTTP server's thread, so the robot can tell
its URCs apart (Roz: python/roz/control.py). A packet from the robot with
"to": "web-<id>" goes to that page only, one "to" a handheld's MAC to no
page, and any other to every page.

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
import select
import socket
import socketserver
import threading
import time

DEFAULT_PORT = 8080
KEEPALIVE_S = 5      # a comment line this often, so dead connections are noticed
QUEUE_PACKETS = 200  # per page; a page that falls this far behind loses packets
MAX_PACKET = 16384
MAX_VIDEO_PART = 4 * 1024 * 1024
VIDEO_EXTENSIONS = ('.webm', '.mp4')


class URCWebServer:

    def __init__(self, robot, on_packet, web_dir=None, host='0.0.0.0', port=DEFAULT_PORT,
                 server_name='urc_web', log=None, video_dir=None, on_clock=None, on_get=None):
        self.robot = robot
        self.on_packet = on_packet
        self.on_clock = on_clock   # called with the phone's time (ms since the epoch) when a page links
        self.web_dir = os.path.abspath(os.path.expanduser(web_dir)) if web_dir else None
        self.video_dir = os.path.abspath(os.path.expanduser(video_dir)) if video_dir else None
        self.on_get = on_get
        self.video_lock = threading.Lock()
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
            for _, q in self.clients:
                q.put(None)
            self.clients = []

    # -- packets -------------------------------------------------------------

    def send(self, packet):
        """Send a packet (a dict, or JSON text) to the page its "to" names, else every page."""
        if isinstance(packet, str):
            data = packet
            to = json.loads(packet).get('to') if packet.startswith('{"to":') else None
        else:
            data = json.dumps(packet, separators=(',', ':'))
            to = packet.get('to')
        with self.clients_lock:
            for page, q in self.clients:
                if isinstance(to, str) and to != page:
                    continue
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

    def _subscribe(self, page):
        q = queue.Queue(QUEUE_PACKETS)
        with self.clients_lock:
            self.clients.append((page, q))
        return q

    def _unsubscribe(self, q):
        with self.clients_lock:
            self.clients = [c for c in self.clients if c[1] is not q]


def video_path(server, handler):
    """The recording ?name= names, in the video dir, or None if there is none or the name isn't one."""
    from urllib.parse import parse_qs, urlsplit
    name = (parse_qs(urlsplit(handler.path).query).get('name') or [''])[0]
    ok = (name and len(name) <= 120 and name.count('.') == 1 and name.endswith(VIDEO_EXTENSIONS)
          and all(c.isalnum() or c in '_-.' for c in name))
    if not ok or not server.video_dir:
        return None
    return os.path.join(server.video_dir, name)


def video_status(path):
    if os.path.exists(path):
        return {'size': os.path.getsize(path), 'done': True}
    part = path + '.part'
    return {'size': os.path.getsize(part) if os.path.exists(part) else 0, 'done': False}


def peer_closed(sock):
    """Whether the page at the other end has closed its event stream (reloaded, tab shut). A page
    sends nothing on it after the request, so readable means closed. Without this a closed page
    is only noticed when a write fails, up to KEEPALIVE_S later, or more."""
    try:
        readable, _, _ = select.select([sock], [], [], 0)
        return bool(readable) and not sock.recv(1, socket.MSG_PEEK)
    except (OSError, ValueError):
        return True


def page_id(handler):
    """'web-' and the page's ?urc= id, or its address if it gave none."""
    from urllib.parse import parse_qs, urlsplit
    given = (parse_qs(urlsplit(handler.path).query).get('urc') or [''])[0]
    given = ''.join(c for c in given if c.isalnum())[:16]
    return 'web-' + (given or handler.client_address[0])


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
            if self.path.split('?')[0] == '/urc/time':
                self._json({'ms': time.time() * 1000.0})
                return
            if self.path.split('?')[0] == '/urc/video':
                path = video_path(server, self)
                if path is None:
                    self.send_error(404, 'no such recording here')
                    return
                with server.video_lock:
                    self._json(video_status(path))
                return
            if server.on_get is not None and not self.path.startswith('/urc/'):
                from urllib.parse import parse_qs, urlsplit
                parts = urlsplit(self.path)
                try:
                    if server.on_get(self, parts.path, parse_qs(parts.query)):
                        return
                except (BrokenPipeError, ConnectionResetError):
                    return
                except Exception as e:  # the robot's problem, not the page's
                    server.log('ERROR answering GET {}: {!r}'.format(self.path, e))
                    self.send_error(500)
                    return
            if not server.web_dir or not os.path.isdir(server.web_dir):
                self.send_error(404, 'no web URC here (web dir not set)')
                return
            super().do_GET()

        def _json(self, obj, code=200):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def _video_post(self):
            from urllib.parse import parse_qs, urlsplit
            path = video_path(server, self)
            length = int(self.headers.get('Content-Length') or 0)
            if path is None:
                self.send_error(404, 'no such recording here')
                return
            if length < 0 or length > MAX_VIDEO_PART:
                self.send_error(400, 'bad length')
                return
            body = self.rfile.read(length) if length else b''
            query = parse_qs(urlsplit(self.path).query)
            with server.video_lock:
                os.makedirs(server.video_dir, exist_ok=True)
                status = video_status(path)
                if query.get('done'):
                    if not status['done']:
                        if os.path.exists(path + '.part'):
                            os.replace(path + '.part', path)
                        if os.path.exists(path):
                            with open(os.path.splitext(path)[0] + '.json', 'wb') as f:
                                f.write(body)
                            server.log('web URC recording saved: {} ({:.1f} MB)'.format(
                                os.path.basename(path), os.path.getsize(path) / 1e6))
                    self._json(video_status(path))
                    return
                try:
                    offset = int((query.get('offset') or ['-1'])[0])
                except ValueError:
                    offset = -1
                if not status['done'] and offset == status['size'] and body:
                    with open(path + '.part', 'ab') as f:
                        f.write(body)
                self._json(video_status(path))

        def do_POST(self):
            path = self.path.split('?')[0]
            if path == '/urc/video':
                self._video_post()
                return
            if path not in ('/urc/send', '/urc/log', '/urc/clock'):
                self.send_error(404)
                return
            length = int(self.headers.get('Content-Length') or 0)
            if length <= 0 or length > MAX_PACKET:
                self.send_error(400, 'bad length')
                return
            body = self.rfile.read(length)
            if path == '/urc/clock':
                # The page's clock when it linked: for a robot with no network time (its own access
                # point). The robot decides whether to use it; the page doesn't wait to hear.
                self.send_response(204)
                self.send_header('Content-Length', '0')
                self.end_headers()
                if server.on_clock is not None:
                    try:
                        server.on_clock(json.loads(body).get('ms'))
                    except Exception as e:
                        server.log('web URC clock from {}: {}'.format(self.client_address[0], e))
                return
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
            packet['urc'] = page_id(self)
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
            q = server._subscribe(page_id(self))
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
                        if peer_closed(self.connection):
                            break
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
