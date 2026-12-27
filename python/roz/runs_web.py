"""Roz's past runs in a browser, served by Roz: the run timeline viewer (viewer/timeline.html) and
the logs it reads, on the web URC's server (roz/urc_web.py's on_get), so a phone or a desktop can
look at any run without copying it off the Pi first (Jon, 2026-12-26).

    GET /runs/               the viewer: it lists Roz's runs and loads one (?run=N picks it)
    GET /runs/list           {"runs": [{"name", "bytes", "start", "mission", "log"}, ...] newest
                             first, "log" the day's text log's name or null}
    GET /runs/run?name=N     a cycle log, logs/runs/N (.jsonl)
    GET /runs/log?name=N     a day's text log, logs/YYYY-MM-DD-roz.log, its NUL bytes left out
                             (a power cut while writing leaves them)

Only files in those folders, by names that are there: nothing else on the Pi is served. Big
answers go gzipped when the browser takes it (a cycle log shrinks about tenfold), so a 12 MB Wander
run comes over the WiFi in a second or two.
"""

import gzip
import json
import os
import re

from . import log as robot_log

RUN_NAME = re.compile(r'^(\d{4}-\d\d-\d\d)_(\d\d)-(\d\d)-(\d\d)_([A-Za-z0-9-]+)\.jsonl$')
LOG_NAME = re.compile(r'^\d{4}-\d\d-\d\d-roz\.log$')
GZIP_FROM = 32 * 1024   # bytes: smaller answers aren't worth compressing
HERE = os.path.dirname(os.path.abspath(__file__))
# The viewer: beside roz/ on the Pi (roz-py/viewer, copied there with the code), or the repo's.
VIEWER_PLACES = [os.path.join(HERE, '..', 'viewer', 'timeline.html'),
                 os.path.join(HERE, '..', '..', 'viewer', 'timeline.html')]


def viewer_path():
    for path in VIEWER_PLACES:
        if os.path.exists(path):
            return os.path.abspath(path)
    return None


def header_mission(path):
    """The mission's name from a cycle log's first line (its run header), or None."""
    try:
        with open(path, 'rb') as f:
            return json.loads(f.readline(65536)).get('mission')
    except (OSError, ValueError, AttributeError):
        return None


def run_list(log_dir):
    """Every cycle log in log_dir/runs, newest first, with the day's text log if there is one."""
    runs_dir = os.path.join(log_dir, 'runs')
    found = []
    for name in os.listdir(runs_dir) if os.path.isdir(runs_dir) else []:
        m = RUN_NAME.match(name)
        if not m:
            continue
        day, hh, mm, ss, mission = m.groups()
        mission = header_mission(os.path.join(runs_dir, name)) or mission.replace('-', ' ')
        text_log = '{}-roz.log'.format(day)
        found.append({'name': name, 'bytes': os.path.getsize(os.path.join(runs_dir, name)),
                      'start': '{} {}:{}:{}'.format(day, hh, mm, ss),
                      'mission': mission,
                      'log': text_log if os.path.exists(os.path.join(log_dir, text_log)) else None})
    found.sort(key=lambda r: r['name'], reverse=True)
    return found


def make_on_get(log_dir=None):
    """The on_get for URCWebServer: answers /runs/..., leaves everything else to it."""

    def where():
        return log_dir or robot_log.log_dir()

    def send(handler, body, content_type):
        handler.send_response(200)
        handler.send_header('Content-Type', content_type)
        if len(body) >= GZIP_FROM and 'gzip' in (handler.headers.get('Accept-Encoding') or ''):
            body = gzip.compress(body, compresslevel=1)
            handler.send_header('Content-Encoding', 'gzip')
        handler.send_header('Content-Length', str(len(body)))
        handler.send_header('Cache-Control', 'no-cache')
        handler.end_headers()
        handler.wfile.write(body)

    def named(query, pattern):
        name = (query.get('name') or [''])[0]
        return name if pattern.match(name) else None

    def on_get(handler, path, query):
        if path == '/runs':
            handler.send_response(301)
            handler.send_header('Location', '/runs/')
            handler.send_header('Content-Length', '0')
            handler.end_headers()
            return True
        if not path.startswith('/runs/'):
            return False
        if path == '/runs/':
            viewer = viewer_path()
            if viewer is None:
                handler.send_error(404, 'no run viewer here (viewer/timeline.html)')
                return True
            with open(viewer, 'rb') as f:
                send(handler, f.read(), 'text/html; charset=utf-8')
            return True
        if path == '/runs/list':
            send(handler, json.dumps({'runs': run_list(where())}).encode(), 'application/json')
            return True
        if path == '/runs/run':
            name = named(query, RUN_NAME)
            file = name and os.path.join(where(), 'runs', name)
            if not file or not os.path.isfile(file):
                handler.send_error(404, 'no such run')
                return True
            with open(file, 'rb') as f:
                send(handler, f.read(), 'application/x-ndjson')
            return True
        if path == '/runs/log':
            name = named(query, LOG_NAME)
            file = name and os.path.join(where(), name)
            if not file or not os.path.isfile(file):
                handler.send_error(404, 'no such log')
                return True
            with open(file, 'rb') as f:
                send(handler, f.read().replace(b'\0', b''), 'text/plain; charset=utf-8')
            return True
        handler.send_error(404)
        return True

    return on_get
