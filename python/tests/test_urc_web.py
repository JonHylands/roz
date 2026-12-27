"""The web URC server's recording upload (roz/urc_web.py, /urc/video): the camera pane's videos."""

import json
import os
import shutil
import tempfile
import unittest
import urllib.error
import urllib.request

from roz.urc_web import URCWebServer

PORT = 8097


class VideoUploadTests(unittest.TestCase):

    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.logged = []
        self.server = URCWebServer('ROZ', lambda p: None, port=PORT, video_dir=os.path.join(self.dir, 'videos'),
                                   log=self.logged.append).start()

    def tearDown(self):
        self.server.close()
        shutil.rmtree(self.dir)

    def request(self, query, body=None):
        url = 'http://127.0.0.1:{}/urc/video?{}'.format(PORT, query)
        req = urllib.request.Request(url, data=body, method='GET' if body is None else 'POST')
        try:
            with urllib.request.urlopen(req) as f:
                return json.loads(f.read())
        except urllib.error.HTTPError as e:
            return e.code

    def test_parts_then_done(self):
        blob = os.urandom(3 * 1024 * 1024 + 123)
        name = 'name=2026-12-20_10-00-00_wander.mp4'
        self.assertEqual(self.request(name), {'size': 0, 'done': False})
        self.assertEqual(self.request(name + '&offset=0', blob[:2000000]), {'size': 2000000, 'done': False})
        # A part sent again (its answer was lost) is ignored: the answer says where to carry on.
        self.assertEqual(self.request(name + '&offset=0', blob[:2000000]), {'size': 2000000, 'done': False})
        self.assertEqual(self.request(name + '&offset=2000000', blob[2000000:])['size'], len(blob))
        details = json.dumps({'segments': [{'wall_ms': 1, 'video_s': 0}]}).encode()
        self.assertEqual(self.request(name + '&done=1', details), {'size': len(blob), 'done': True})
        videos = os.path.join(self.dir, 'videos')
        self.assertEqual(sorted(os.listdir(videos)), ['2026-12-20_10-00-00_wander.json', '2026-12-20_10-00-00_wander.mp4'])
        with open(os.path.join(videos, '2026-12-20_10-00-00_wander.mp4'), 'rb') as f:
            self.assertEqual(f.read(), blob)
        # Done again (its answer was lost): still done, nothing changed.
        self.assertEqual(self.request(name + '&done=1', b'{}'), {'size': len(blob), 'done': True})
        with open(os.path.join(videos, '2026-12-20_10-00-00_wander.json')) as f:
            self.assertEqual(json.load(f)['segments'][0]['wall_ms'], 1)
        self.assertTrue(any('recording saved' in m for m in self.logged))

    def test_only_recording_names_in_the_video_dir(self):
        for name in ('../escape.mp4', 'a.b.webm', 'run.exe', 'run', '', 'x.mp4.crswap'):
            self.assertEqual(self.request('name=' + name), 404, name)
        self.assertEqual(self.request('name=../escape.mp4&offset=0', b'x'), 404)

    def test_time_is_the_robots_clock(self):
        import time
        before = time.time() * 1000
        with urllib.request.urlopen('http://127.0.0.1:{}/urc/time'.format(PORT)) as f:
            ms = json.loads(f.read())['ms']
        self.assertTrue(before <= ms <= time.time() * 1000)

    def test_no_video_dir_no_uploads(self):
        self.server.close()
        self.server = URCWebServer('ROZ', lambda p: None, port=PORT, log=self.logged.append).start()
        self.assertEqual(self.request('name=run.webm'), 404)


class ClockTests(unittest.TestCase):
    """/urc/clock: the page posts the phone's time when it links."""

    def test_clock_reaches_the_robot(self):
        offered = []
        server = URCWebServer('ROZ', lambda p: None, port=PORT, log=lambda m: None, on_clock=offered.append).start()
        try:
            req = urllib.request.Request('http://127.0.0.1:{}/urc/clock'.format(PORT),
                                         data=json.dumps({'ms': 1798000000000}).encode(), method='POST')
            with urllib.request.urlopen(req) as f:
                self.assertEqual(f.status, 204)
        finally:
            server.close()
        self.assertEqual(offered, [1798000000000])


if __name__ == '__main__':
    unittest.main()


class RunViewerTests(unittest.TestCase):
    """Roz's past runs on its own server (roz/runs_web.py, /runs/): the viewer, the run list and the
    files, and nothing else on the Pi."""

    RUN = '2026-12-26_07-03-00_i-m-roz.jsonl'

    def setUp(self):
        from roz.runs_web import make_on_get
        self.dir = tempfile.mkdtemp()
        os.makedirs(os.path.join(self.dir, 'runs'))
        self.cycles = ('{"k":"run","mission":"I\'m Roz"}\n' + '{"k":"c","ms":1}\n' * 5000).encode()
        with open(os.path.join(self.dir, 'runs', self.RUN), 'wb') as f:
            f.write(self.cycles)
        with open(os.path.join(self.dir, 'runs', 'notes.txt'), 'w') as f:
            f.write('not a run')
        with open(os.path.join(self.dir, '2026-12-26-roz.log'), 'wb') as f:
            f.write(b'\0\0line one\n')
        self.server = URCWebServer('ROZ', lambda p: None, port=PORT, log=lambda m: None,
                                   on_get=make_on_get(self.dir)).start()

    def tearDown(self):
        self.server.close()
        shutil.rmtree(self.dir)

    def get(self, path, gzip_ok=False):
        req = urllib.request.Request('http://127.0.0.1:{}{}'.format(PORT, path),
                                     headers={'Accept-Encoding': 'gzip'} if gzip_ok else {})
        try:
            with urllib.request.urlopen(req) as f:
                body = f.read()
                if f.headers.get('Content-Encoding') == 'gzip':
                    import gzip
                    body = gzip.decompress(body)
                return f.status, body
        except urllib.error.HTTPError as e:
            return e.code, b''

    def test_the_list_the_run_and_its_day_log(self):
        status, body = self.get('/runs/list')
        self.assertEqual(status, 200)
        self.assertEqual(json.loads(body)['runs'], [{'name': self.RUN, 'bytes': len(self.cycles),
                                                      'start': '2026-12-26 07:03:00', 'mission': "I'm Roz",
                                                      'log': '2026-12-26-roz.log'}])
        self.assertEqual(self.get('/runs/run?name=' + self.RUN, gzip_ok=True), (200, self.cycles))
        self.assertEqual(self.get('/runs/log?name=2026-12-26-roz.log'), (200, b'line one\n'))

    def test_the_viewer_page(self):
        status, body = self.get('/runs/')
        self.assertEqual(status, 200)
        self.assertIn(b'Roz run timeline', body)
        self.assertIn(b'startRoz', body)

    def test_nothing_else(self):
        for path in ('/runs/run?name=notes.txt', '/runs/run?name=../../etc/passwd',
                     '/runs/log?name=..%2F2026-12-26-roz.log', '/runs/run?name=2026-01-01_00-00-00_x.jsonl',
                     '/runs/elsewhere'):
            with self.subTest(path):
                self.assertEqual(self.get(path)[0], 404)
