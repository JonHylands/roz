"""The cycle log: one record per control cycle, published to other processes.

The control loop builds one record per 20 ms cycle and *publishes* it. Each subscriber is a
separate process with its own queue. Publishing never waits: if a subscriber's queue is full,
the record is dropped for that subscriber and counted. The logger process is the first
subscriber; perception and planning processes can subscribe the same way later.

The logger process (pinned to its own core):
  - writes each mission run to logs/runs/<start>_<mission>.jsonl in large chunks;
  - serves the same JSON lines over TCP (default port 5555) to any number of clients, such as
    `python3 -m roz.receiver` on a desktop, or `nc roz-pi-zero.local 5555`.

Record format: docs/cycle-log-format.md.
"""

import collections
import datetime
import json
import math
import multiprocessing
import os
import queue
import re
import selectors
import signal
import socket
import time

from . import log as text_log

DEFAULT_PORT = 5555
FORMAT_VERSION = 1
FLUSH_INTERVAL_S = 5.0          # write run files at most this often...
FLUSH_BYTES = 256 * 1024        # ...or when this much is waiting
CLIENT_BUFFER_LINES = 5000      # per client; the oldest lines drop if a client falls behind
QUEUE_SIZE = 2000               # per subscriber (40 s of cycles)
LISTEN_RETRY_S = 2.0            # how often the logger tries again for its port, if another holds it
PARENT_CHECK_S = 0.5            # how often the logger checks the control process is still there

# Where processes run on the Pi Zero 2 W's four cores (see ROZ_WORKLIST.md task 16a).
CORE_LOGGER = 0       # logging and comms, with Linux, WiFi and SSH
CORE_CONTROL = 1      # gait, IK, bus I/O, missions
CORE_PERCEPTION = 2   # (later) OAK-D post-processing, sensor fusion
CORE_PLANNING = 3     # (later) thinking, planning, mapping


def pin_to_core(core):
    """Run this process on one core, if the machine has it. Returns True if pinned."""
    try:
        if core < os.cpu_count():
            os.sched_setaffinity(0, {core})
            return True
    except (AttributeError, OSError):
        pass  # not Linux, or not allowed
    return False


def run_filename(start, mission):
    slug = re.sub(r'[^a-z0-9]+', '-', mission.lower()).strip('-') or 'run'
    return '{}_{}.jsonl'.format(start.replace('T', '_').replace(':', '-'), slug)


# =============================================================================
#   Control side
# =============================================================================

class Publisher:
    """Fans records out to subscriber queues without ever blocking the caller."""

    def __init__(self):
        self.queues = []
        self.dropped = 0

    def subscribe(self, q):
        self.queues.append(q)

    def publish(self, record):
        for q in self.queues:
            try:
                q.put_nowait(record)
            except queue.Full:
                self.dropped += 1


class CycleLog:
    """The control loop's handle on the cycle log: builds records and publishes them."""

    def __init__(self, log_dir='logs', port=DEFAULT_PORT, core=CORE_LOGGER):
        self.log_dir = log_dir
        self.port = port
        self.core = core
        self.publisher = Publisher()
        self.process = None
        self.cycle = 0
        self.in_run = False

    # -- lifetime -------------------------------------------------------------

    def start(self):
        """Start the logger process and route text log entries into the stream as events."""
        context = multiprocessing.get_context('spawn')  # a clean child: no robot, no serial ports
        q = context.Queue(QUEUE_SIZE)
        self.process = context.Process(target=logger_main, name='roz-logger',
                                       args=(q, os.path.join(self.log_dir, 'runs'), self.port, self.core),
                                       daemon=True)
        self.process.start()
        self.publisher.subscribe(q)
        text_log.add_sink(self._event)
        return self

    def stop(self):
        text_log.remove_sink(self._event)
        if self.in_run:
            self.end_run()
        self.publisher.publish(None)  # tells the logger to flush and exit
        if self.process is not None:
            self.process.join(timeout=5)
            self.process = None

    # -- records --------------------------------------------------------------

    def _event(self, ms, owner, message):
        self.publisher.publish({'k': 'ev', 'ms': ms, 'src': owner, 'msg': message})

    def start_run(self, robot, navigator, mission=None):
        if mission is None:
            from .navigators import MISSIONS
            mission = next((name for name, cls in MISSIONS.items() if cls is type(navigator)), navigator.name)
        self.cycle = 0
        self.in_run = True
        gait = getattr(robot, 'gait', None)
        record = {
            'k': 'run', 'version': FORMAT_VERSION,
            'start': datetime.datetime.now().isoformat(timespec='seconds'),
            'ms': text_log.millis(),
            'mission': mission, 'navigator': navigator.name,
            'cycle_ms': robot.CYCLE_TIME_MS,
            'thresholds': {'front_obstacle': robot.FRONT_SENSOR_OBSTACLE,
                           'front_clear': robot.FRONT_SENSOR_CLEAR_OBSTACLE,
                           'side_obstacle': robot.SIDE_SENSOR_OBSTACLE},
            'max_forward_speed': robot.MAX_FORWARD_SPEED,
            'servos': _servo_names(robot),
            'ranges': ['L', 'FL', 'F', 'FR', 'R'],
        }
        sm = getattr(robot, 'sensor_manager', None)
        roi_set = getattr(getattr(sm, 'sensor_group', None), 'roi', None)
        if roi_set:   # only the sensors given a region of interest (task 4): the rest see the whole array
            record['range_roi'] = {name: list(value) for name, value in roi_set.items()}
        axis_ids = getattr(robot, 'AXIS_SERVO_IDS', ())
        if axis_ids:   # the servos each cycle's `ax` holds, in order
            record['axis_servos'] = list(axis_ids)
        if gait is not None:
            record['gait'] = {'name': gait.name, 'step_count': gait.step_count,
                              'lift_height': gait.lift_height}
        head = getattr(robot, 'head', None)
        if head is not None:
            # Head yaw in degrees from the heading (positive = right) is sign x (goal - centre) x
            # degrees_per_unit, with goal = goal[servo]: the scan (task 8) turns the range cones with it.
            yaw_servo = head.joint_named('Head Yaw').servo
            record['head_yaw'] = {'servo': [s.id for s in robot.servos].index(yaw_servo.id),
                                  'centre': head.YAW_CENTRE, 'degrees_per_unit': head.YAW_DEGREES_PER_UNIT,
                                  'sign': head.YAW_SIGN}
        legs = getattr(robot, 'legs', None)
        if legs and hasattr(robot, 'BODY_HALF_LENGTH'):
            # For drawing Roz from above (the viewer's map): each leg swings about its coxa pivot.
            # Coxa angle (radians) = sign x (goal - neutral) / units_per_radian; the foot is then
            # pivot + reach x (x_sign sin a, y_sign cos a), body frame (x forward, y right).
            ids = [s.id for s in robot.servos]
            coxae = []
            for leg in legs:
                joint = leg.coxa_joint
                coxae.append({'leg': leg.name, 'servo': ids.index(joint.servo.id),
                              'neutral': round(joint.neutral * joint.servo.conversion_ratio), 'sign': joint.sign,
                              'x_sign': leg.x_sign, 'y_sign': leg.y_sign,
                              'pivot': [robot.BODY_HALF_LENGTH * leg.x_sign, robot.BODY_HALF_WIDTH * leg.y_sign],
                              'reach': round(math.hypot(leg.end_position.x, leg.end_position.y), 1)})
            record['coxa'] = {'units_per_radian': legs[0].coxa_joint.servo.conversion_ratio, 'legs': coxae}
        tail = getattr(robot, 'tail', None)
        if tail is not None:
            # Tail joints as sideways bends: degrees = (goal - 511) x 300/1024 (sign assumed +1, right).
            ids = [s.id for s in robot.servos]
            record['tail'] = [{'joint': j.name, 'servo': ids.index(j.servo.id), 'centre': 511,
                               'degrees_per_unit': 300 / 1024, 'sign': 1} for j in tail.joints]
        sim_header = getattr(robot.interface, 'log_header', None)   # the simulated world, if any
        if sim_header is not None:
            record['sim'] = sim_header()
        self.publisher.publish(record)

    def end_run(self):
        self.in_run = False
        self.publisher.publish({'k': 'end', 'ms': text_log.millis(), 'cycles': self.cycle,
                                'dropped': self.publisher.dropped})

    def record_cycle(self, robot, navigator, loop_ms):
        self.publisher.publish(cycle_record(robot, navigator, self.cycle, loop_ms))
        self.cycle += 1


def _servo_names(robot):
    """Joint names in servo id order (1..SERVO_COUNT)."""
    by_id = {joint.servo.id: name for name, joint in robot.joints.items()}
    return [by_id.get(servo.id, 'Servo {}'.format(servo.id)) for servo in robot.servos]


def _rounded(value, places):
    return None if value is None else round(value, places)


def cycle_record(robot, navigator, n, loop_ms):
    """One `c` record (docs/cycle-log-format.md) from the robot's state after this cycle."""
    sm = robot.sensor_manager
    ranges = robot.sensor_manager.range_sensors
    imu = sm.imu
    motion = robot.motion
    location = robot.location
    heading = imu.average_yaw()
    record = {
        'k': 'c', 'ms': text_log.millis(), 'n': n,
        'step': getattr(robot, 'ik_step', None),
        'fwd': _rounded(motion.forward_speed, 1), 'side': _rounded(motion.side_speed, 1),
        'rot': _rounded(motion.rotation_speed, 2),
        'nav': navigator.state_name, 'dec': navigator.decision,
        'rng': [r.raw for r in ranges], 'rng_avg': [r.range for r in ranges],
        'pitch': imu.pitch, 'roll': imu.roll, 'yaw': imu.yaw,
        'heading': None if heading == -10000 else heading,
        'flow': [sm.flow.x, sm.flow.y],
        'pos': [round(location.x, 1), round(location.y, 1)],
        'goal': [servo.desired_position for servo in robot.servos],
        'loop_ms': round(loop_ms, 1), 'head_ok': sm.sensor_group.last_ok,
    }
    fq = sm.flow_quality
    if fq.squal is not None:     # head firmware 2 on (task 5)
        record['fq'] = [fq.squal, fq.reads, fq.rejects, fq.shutter]
    ht = sm.head_timing
    if ht.max_gap_ms is not None:  # head firmware 3 on
        record['ht'] = [ht.max_gap_ms, ht.step, ht.long_gaps]
    hb = sm.head_bus_counts
    if hb.reads_answered is not None:  # head firmware 4 on
        record['hb'] = [hb.reads_answered, hb.bad_checksums]
    health = getattr(robot, 'servo_health', None)
    if health is not None:
        record['sv'] = list(health)
    axis = getattr(robot, 'axis_servos', None)
    if axis is not None:
        record['ax'] = [None if axis.get(i) is None else list(axis[i]) for i in robot.AXIS_SERVO_IDS]
    whiskers = sm.whiskers.log_value() if hasattr(sm, 'whiskers') else None
    if whiskers is not None:
        record['wh'] = whiskers
    target = navigator.target_name
    if target != 'None':
        t = navigator.target_location
        record['tgt'] = target
        record['tgt_pos'] = [round(t.x, 1), round(t.y, 1)]
    sim_fields = getattr(robot.interface, 'log_cycle', None)   # the simulated world's true pose
    if sim_fields is not None:
        record.update(sim_fields())
    return record


# =============================================================================
#   Logger process
# =============================================================================

class _Client:
    def __init__(self, sock, address):
        self.sock = sock
        self.address = address
        self.lines = collections.deque(maxlen=CLIENT_BUFFER_LINES)
        self.partial = b''
        self.dropped = 0

    def queue_line(self, data):
        if len(self.lines) == self.lines.maxlen:
            self.dropped += 1
        self.lines.append(data)

    def send_some(self):
        """Send what the socket will take now. Returns False if the client has gone."""
        try:
            while self.partial or self.lines:
                if not self.partial:
                    self.partial = self.lines.popleft()
                sent = self.sock.send(self.partial)
                self.partial = self.partial[sent:]
        except BlockingIOError:
            pass
        except OSError:
            return False
        return True


class LoggerServer:
    """Writes run files and serves the stream. Runs inside the logger process."""

    def __init__(self, runs_dir, port):
        self.runs_dir = runs_dir
        self.port = port
        self.selector = selectors.DefaultSelector()
        self.clients = []
        self.server = None
        self.run_header = None   # the current run's header line, for clients that join mid-run
        self.run_file = None
        self.pending = []
        self.pending_bytes = 0
        self.last_flush = time.monotonic()

    def open(self):
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            server.bind(('', self.port))
            server.listen(4)
            server.setblocking(False)
        except OSError:
            server.close()
            raise
        self.server = server
        self.selector.register(server, selectors.EVENT_READ)

    def close(self):
        self.flush()
        self._close_run_file()
        for client in self.clients:
            client.send_some()
            client.sock.close()
        if self.server is not None:
            self.server.close()

    # -- records --------------------------------------------------------------

    def handle(self, record):
        data = (json.dumps(record, separators=(',', ':')) + '\n').encode()
        kind = record.get('k')
        if kind == 'run':
            self._close_run_file()
            os.makedirs(self.runs_dir, exist_ok=True)
            path = os.path.join(self.runs_dir, run_filename(record['start'], record['mission']))
            self.run_file = open(path, 'ab')
            self.run_header = data
        if self.run_file is not None:
            self.pending.append(data)
            self.pending_bytes += len(data)
        for client in self.clients:
            client.queue_line(data)
        if kind == 'end':
            self.flush()
            self._close_run_file()
            self.run_header = None

    def flush(self):
        if self.pending and self.run_file is not None:
            self.run_file.write(b''.join(self.pending))
            self.run_file.flush()
        self.pending = []
        self.pending_bytes = 0
        self.last_flush = time.monotonic()

    def _close_run_file(self):
        if self.run_file is not None:
            self.flush()
            self.run_file.close()
            self.run_file = None

    # -- network --------------------------------------------------------------

    def service(self):
        """Accept clients, send what each will take, and flush the run file when due."""
        for key, _ in self.selector.select(timeout=0):
            if key.fileobj is self.server:
                self._accept()
        self.clients = [c for c in self.clients if c.send_some() or self._drop(c)]
        if self.pending_bytes >= FLUSH_BYTES or time.monotonic() - self.last_flush >= FLUSH_INTERVAL_S:
            self.flush()

    def _accept(self):
        try:
            sock, address = self.server.accept()
        except OSError:
            return
        sock.setblocking(False)
        client = _Client(sock, address)
        if self.run_header is not None:
            client.queue_line(self.run_header)  # so a client joining mid-run can start its file
        self.clients.append(client)

    def _drop(self, client):
        client.sock.close()
        return False


def logger_main(q, runs_dir, port, core):
    """The logger process: pull records, write run files, serve clients."""
    # Ctrl-C goes to the whole process group. Ignore it here: the control process sends its last
    # records (the run's `end`) and then the None that stops this loop. If it dies instead, the
    # queue raises EOFError or OSError, which also ends the loop.
    # Killed outright (SIGTERM, SIGKILL), the control process can't send that None, and the queue
    # never reports it gone (this process holds the queue's write end too). So also stop when this
    # process is orphaned: left running, it held the port, and the next Roz's logger couldn't serve
    # the stream (2026-12-19).
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    pin_to_core(core)
    parent = os.getppid()
    server = LoggerServer(runs_dir, port)
    last_listen = time.monotonic()
    try:
        server.open()
    except OSError as e:
        # Another process has the port, maybe an old logger on its way out: keep trying.
        print('roz-logger: cannot listen on port {}: {} (logging to files only; trying again every {:g} s)'.format(
            port, e, LISTEN_RETRY_S), flush=True)
        server.server = None
    last_parent_check = time.monotonic()
    try:
        while True:
            now = time.monotonic()
            if now - last_parent_check >= PARENT_CHECK_S:
                last_parent_check = now
                if os.getppid() != parent:
                    break  # the control process has gone without saying so
            if server.server is None and now - last_listen >= LISTEN_RETRY_S:
                last_listen = now
                try:
                    server.open()
                    print('roz-logger: listening on port {}'.format(port), flush=True)
                except OSError:
                    server.server = None
            try:
                record = q.get(timeout=0.02)
            except queue.Empty:
                record = False
            except (EOFError, OSError):
                break  # the control process has gone
            if record is None:
                break
            if record:
                server.handle(record)
                # Drain whatever else is waiting before servicing the network.
                while True:
                    try:
                        record = q.get_nowait()
                    except queue.Empty:
                        break
                    if record is None:
                        return
                    server.handle(record)
            if server.server is not None:
                server.service()
            elif time.monotonic() - server.last_flush >= FLUSH_INTERVAL_S:
                server.flush()
    except KeyboardInterrupt:
        pass
    finally:
        server.close()
