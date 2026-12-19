"""Walking metrics from cycle logs: the test-run analysis and baseline (ROZ_WORKLIST.md task 2).

    python3 -m roz.analyse logs/runs/2026-12-15_09-30-10_wander.jsonl
    python3 -m roz.analyse logs/runs/                      # every run in a folder
    python3 -m roz.analyse logs/runs/*.jsonl --markdown    # one table, runs as columns (a baseline)
    python3 -m roz.analyse RUN.jsonl --json                # everything, for scripts

Reads cycle logs (docs/cycle-log-format.md) and prints, per run:
  - the run: length, cycles, skipped and dropped records, cycle timing (leaving out pauses, when
    the loop logs nothing), loop time, head read failures;
  - obstacles: front triggers, suspected phantoms, side avoidances, time avoiding, floor readings;
  - motion: commanded distance, dead-reckoned distance, heading drift per metre on straight
    stretches, and turns in place;
  - gait: pitch and roll swing per gait cycle, and the gait step where the nose is lowest;
  - power: bus voltage.

Some metrics need things the log can't know. Put them in a notes file beside the run, with the same
name and `.notes.json` instead of `.jsonl`:

    {"test": "3 m straight", "floor": "hardwood", "measured_mm": 2870,
     "snags": 0, "stuck": 0, "interventions": 0, "completed": true, "comment": "..."}

`measured_mm` (tape-measured distance walked) gives distance achieved vs commanded; the others are
reported as given. All keys are optional.

Each run gets a verdict: every figure is checked against the thresholds in `health` (✓ fine,
⚠ a warning, ✗ a problem), and the worst one is the run's. The report and the --markdown table show
the marks.

The suspected-phantom rule and the floor readings match the timeline viewer (viewer/timeline.html,
`analyse`) exactly: change both together. Standard library only.
"""

import argparse
import bisect
import glob
import json
import math
import os
import re
import statistics
import sys

# --- the shared definitions (keep in step with viewer/timeline.html) -----------------------------

NOSE_DOWN_PITCH = -7        # pitch at or beyond this is nose down (negative: nose down is negative)
SUDDEN_DROP_MM = 400        # raw front range fell at least this much...
DROP_LOOKBACK = (15, 3)     # ...from its highest between 15 and 3 cycles before the trigger
NOSE_LOOKBACK = 10          # most nose-down pitch over the 10 cycles up to the trigger
FLOOR_NOSE_WINDOW = 2       # floor readings: nose down within 2 cycles of the reading
EVENT_WINDOW_MS = 60        # an event belongs to the first cycle stamped at or after it, within this
PAUSE_MSG = 'Got URC command - pausing'   # paused, the loop logs no cycles: that gap isn't a stall

# --- other definitions ---------------------------------------------------------------------------

STRAIGHT_MIN_CYCLES = 100   # a straight stretch: at least 2 s walking forward with rot 0...
STRAIGHT_SETTLE = 25        # ...not counting its first 0.5 s (the turn before it settling)
YAW_ENDS = 10               # average this many yaw readings at each end of a stretch or turn
# An error or warning event, as the viewer classifies them.
ERROR_RE = re.compile(r'^ERROR|WARNING|BusError|Error:|vvvvvvvv|Exception|failed|Traceback', re.IGNORECASE)


# =============================================================================
#   Reading
# =============================================================================

class Run:
    """One run from a cycle log: header, cycles, events and end (any of them may be missing)."""

    def __init__(self, path):
        self.path = path
        self.header = None
        self.cycles = []
        self.events = []
        self.end = None
        self.bad_lines = 0
        self.notes = {}

    @property
    def name(self):
        return os.path.basename(self.path)

    @property
    def thresholds(self):
        t = {'front_obstacle': 250, 'front_clear': 300, 'side_obstacle': 250}
        t.update((self.header or {}).get('thresholds') or {})
        return t

    @property
    def step_count(self):
        return ((self.header or {}).get('gait') or {}).get('step_count') or 40

    @property
    def cycle_ms(self):
        return (self.header or {}).get('cycle_ms') or 20


def read_runs(path):
    """All runs in a cycle log file (normally one). Unknown record kinds are skipped."""
    runs, run = [], None
    with open(path, 'rb') as f:
        for raw in f:
            raw = raw.strip()
            if not raw:
                continue
            try:
                r = json.loads(raw)
            except ValueError:
                if run is not None:
                    run.bad_lines += 1
                continue
            kind = r.get('k')
            if kind == 'run' or run is None:
                run = Run(path)
                runs.append(run)
                if kind == 'run':
                    run.header = r
                    continue
            if kind == 'c':
                run.cycles.append(r)
            elif kind == 'ev':
                run.events.append(r)
            elif kind == 'end':
                run.end = r
    notes_path = os.path.splitext(path)[0] + '.notes.json'
    if os.path.exists(notes_path):
        with open(notes_path) as f:
            notes = json.load(f)
        for run in runs:
            run.notes = notes
    for run in runs:
        run.cycles.sort(key=lambda c: c['ms'])
        run.events.sort(key=lambda e: e['ms'])
    return runs


def expand(paths):
    out = []
    for p in paths:
        if os.path.isdir(p):
            out.extend(sorted(glob.glob(os.path.join(p, '*.jsonl'))))
        else:
            out.append(p)
    return out


# =============================================================================
#   Helpers
# =============================================================================

def is_nose_down(p, nose_down=NOSE_DOWN_PITCH):
    return p is not None and (p <= nose_down if nose_down < 0 else p >= nose_down)


def more_nose_down(a, b, nose_down=NOSE_DOWN_PITCH):
    return a < b if nose_down < 0 else a > b


def front(c, key='rng'):
    v = c.get(key)
    return v[2] if v else None


def unwrap(values):
    """Angles in degrees, unwrapped so that consecutive values never jump by more than 180."""
    out, prev = [], None
    for v in values:
        if prev is not None:
            while v - prev > 180:
                v -= 360
            while v - prev < -180:
                v += 360
        out.append(v)
        prev = v
    return out


def pctl(values, p):
    s = sorted(values)
    return s[min(len(s) - 1, int(p * len(s)))] if s else None


def event_cycles(run):
    """Event index -> cycle index (the first cycle stamped at or after it, within EVENT_WINDOW_MS)."""
    ms = [c['ms'] for c in run.cycles]
    out = {}
    for k, e in enumerate(run.events):
        i = bisect.bisect_left(ms, e['ms'])
        if i < len(ms) and ms[i] - e['ms'] <= EVENT_WINDOW_MS:
            out[k] = i
    return out


# =============================================================================
#   Analysis
# =============================================================================

def front_triggers(run, nose_down=NOSE_DOWN_PITCH):
    """Every front-obstacle trigger, with whether it looks like a phantom (same rule as the viewer)."""
    c = run.cycles
    ec = event_cycles(run)
    starts = sorted({ec[k] for k, e in enumerate(run.events) if e.get('msg') == 'Avoiding front obstacle' and k in ec})
    if not starts:
        starts = [i - 1 for i in range(1, len(c)) if c[i].get('dec') == 'front' and c[i - 1].get('dec') != 'front']
    triggers = []
    for t in starts:
        avg_f = front(c[t], 'rng_avg')
        max_raw, max_i = -1, -1
        for j in range(max(0, t - DROP_LOOKBACK[0]), max(0, t - DROP_LOOKBACK[1]) + 1):
            v = front(c[j])
            if v is not None and v > max_raw:
                max_raw, max_i = v, j
        nose = None
        for j in range(max(0, t - NOSE_LOOKBACK), t + 1):
            p = c[j].get('pitch')
            if p is not None and (nose is None or more_nose_down(p, nose, nose_down)):
                nose = p
        sudden = avg_f is not None and max_i >= 0 and max_raw - avg_f >= SUDDEN_DROP_MM
        down = is_nose_down(nose, nose_down)
        level = 'likely phantom' if sudden and down else 'sudden drop' if sudden else None
        triggers.append({'cycle': t, 'n': c[t].get('n'), 'ms': c[t]['ms'], 'level': level, 'avg_f': avg_f,
                         'drop_from': max_raw if sudden else None,
                         'drop_ms': c[t]['ms'] - c[max_i]['ms'] if sudden else None, 'pitch': nose})
    return triggers


def floor_readings(run, nose_down=NOSE_DOWN_PITCH):
    """Starts of floor readings: raw F under the trigger, nose down, and not turning away."""
    c = run.cycles
    trig = run.thresholds['front_obstacle']

    def nose_near(i):
        return any(is_nose_down(c[j].get('pitch'), nose_down)
                   for j in range(max(0, i - FLOOR_NOSE_WINDOW), min(len(c) - 1, i + FLOOR_NOSE_WINDOW) + 1))

    starts, in_dip = [], False
    for i, x in enumerate(c):
        v = front(x)
        under = v is not None and v < trig
        hit = under and x.get('dec') != 'front' and nose_near(i)
        if hit and not in_dip:
            starts.append(i)
        in_dip = under and (in_dip or hit)
    return starts


def stride_mm(run, c):
    """Commanded distance for one cycle (one gait step): a foot pushes its stride (fwd) over half the
    gait cycle and the diagonal pairs take turns, so the body moves fwd / (step_count / 2) per step
    (the same as LocationManager)."""
    f = c.get('fwd')
    return (f or 0) / (run.step_count // 2)


def straight_stretches(run):
    """Stretches of at least 2 s walking forward with no commanded rotation."""
    c = run.cycles
    out, start = [], None
    for i in range(len(c) + 1):
        ok = i < len(c) and (c[i].get('fwd') or 0) > 0 and abs(c[i].get('rot') or 0) < 1e-9 \
            and c[i].get('yaw') is not None and c[i].get('nav') != 'Obstacle Avoidance'
        if ok and start is None:
            start = i
        elif not ok and start is not None:
            if i - start >= STRAIGHT_MIN_CYCLES:
                a = start + STRAIGHT_SETTLE
                yaw = unwrap([x['yaw'] for x in c[a:i]])
                change = statistics.fmean(yaw[-YAW_ENDS:]) - statistics.fmean(yaw[:YAW_ENDS])
                dist = sum(stride_mm(run, x) for x in c[a:i])
                out.append({'from_n': c[a].get('n'), 'to_n': c[i - 1].get('n'), 'seconds': (c[i - 1]['ms'] - c[a]['ms']) / 1000,
                            'commanded_mm': dist, 'yaw_change': change,
                            'drift_per_m': change / (dist / 1000) if dist > 0 else None})
            start = None
    return out


def turns_in_place(run):
    """Stretches of turning without walking forward: commanded rotation and the yaw it achieved."""
    c = run.cycles
    out, start = [], None
    for i in range(len(c) + 1):
        ok = i < len(c) and not (c[i].get('fwd') or 0) and abs(c[i].get('rot') or 0) > 1e-9 and c[i].get('yaw') is not None
        if ok and start is None:
            start = i
        elif not ok and start is not None:
            if i - start >= 5:
                # The yaw keeps moving for a moment after the turn ends: measure to a little after it.
                b = min(len(c), i + YAW_ENDS)
                yaw = unwrap([x['yaw'] for x in c[max(0, start - YAW_ENDS):b] if x.get('yaw') is not None])
                change = statistics.fmean(yaw[-YAW_ENDS:]) - statistics.fmean(yaw[:YAW_ENDS])
                out.append({'from_n': c[start].get('n'), 'seconds': (c[i - 1]['ms'] - c[start]['ms']) / 1000,
                            'rot': c[start].get('rot'), 'yaw_change': change})
            start = None
    return out


def gait_swing(run):
    """Pitch and roll swing (max - min) over each complete gait cycle walked at a steady speed."""
    c, n = run.cycles, run.step_count
    swings, profile, counts = [], [0.0] * n, [0] * n
    i = 0
    while i < len(c):
        if c[i].get('step') != 0:
            i += 1
            continue
        block = c[i:i + n]
        steady = (len(block) == n and all(x.get('step') == k for k, x in enumerate(block))
                  and all((x.get('fwd') or 0) > 0 for x in block) and all(x.get('pitch') is not None for x in block)
                  and max(x.get('fwd') for x in block) - min(x.get('fwd') for x in block) < 1e-9)
        if steady:
            p = [x['pitch'] for x in block]
            r = [x['roll'] for x in block if x.get('roll') is not None]
            swings.append({'fwd': block[0]['fwd'], 'pitch': max(p) - min(p), 'roll': max(r) - min(r) if r else None})
            for k, x in enumerate(block):
                profile[k] += x['pitch']
                counts[k] += 1
            i += n
        else:
            i += 1
    mean_profile = [profile[k] / counts[k] if counts[k] else None for k in range(n)]
    return swings, mean_profile


def volts(run):
    out = []
    for e in run.events:
        m = str(e.get('msg', ''))
        if m.startswith('Bus voltage ') and (m.endswith(' volts') or ' volts (servo ' in m):
            try:
                out.append(float(m.split()[2]))
            except (IndexError, ValueError):
                pass
    out.extend(c['volts'] for c in run.cycles if isinstance(c.get('volts'), (int, float)))
    return out


def analyse(run, nose_down=NOSE_DOWN_PITCH):
    """All the metrics for one run, as a dict (see the module docstring)."""
    c, h, notes = run.cycles, run.header or {}, run.notes
    m = {'file': run.name, 'mission': h.get('mission'), 'navigator': h.get('navigator'), 'start': h.get('start'),
         'test': notes.get('test'), 'floor': notes.get('floor')}
    end_ms = run.end['ms'] if run.end else (c[-1]['ms'] if c else h.get('ms'))
    m['seconds'] = (end_ms - h['ms']) / 1000 if h.get('ms') is not None and end_ms is not None else None
    m['cycles'] = len(c)
    m['skipped'] = sum(max(0, b['n'] - a['n'] - 1) for a, b in zip(c, c[1:]) if a.get('n') is not None and b.get('n') is not None)
    m['dropped'] = run.end.get('dropped') if run.end else None
    m['ended_cleanly'] = run.end is not None
    m['bad_lines'] = run.bad_lines
    pauses = [e['ms'] for e in run.events if e.get('msg') == PAUSE_MSG and e.get('ms') is not None]
    dts, paused_ms = [], 0
    for a, b in zip(c, c[1:]):
        dt = b['ms'] - a['ms']
        if any(a['ms'] <= p <= b['ms'] for p in pauses):
            paused_ms += dt       # paused in this interval: the loop logged nothing until resumed or ended
        else:
            dts.append(dt)
    m['cycle_ms_mean'] = statistics.fmean(dts) if dts else None
    m['cycle_ms_max'] = max(dts) if dts else None
    m['paused_seconds'] = paused_ms / 1000
    loops = [x['loop_ms'] for x in c if x.get('loop_ms') is not None]
    m['loop_ms_p95'] = pctl(loops, 0.95)
    m['loop_ms_max'] = max(loops) if loops else None
    m['loops_over_budget'] = sum(1 for v in loops if v > run.cycle_ms)
    m['head_read_failures'] = sum(1 for x in c if x.get('head_ok') is False)
    m['error_events'] = sum(1 for e in run.events if ERROR_RE.search(str(e.get('msg', ''))) or e.get('src') == 'Watchdog')

    trig = front_triggers(run, nose_down)
    m['front_triggers'] = len(trig)
    m['likely_phantoms'] = sum(1 for t in trig if t['level'] == 'likely phantom')
    m['sudden_drops'] = sum(1 for t in trig if t['level'] == 'sudden drop')
    m['triggers'] = trig
    m['side_left'] = sum(1 for e in run.events if e.get('msg') == 'Avoiding left side obstacle')
    m['side_right'] = sum(1 for e in run.events if e.get('msg') == 'Avoiding right side obstacle')
    avoiding = 0
    for a, b in zip(c, c[1:]):
        if a.get('nav') == 'Obstacle Avoidance':
            avoiding += b['ms'] - a['ms']
    m['seconds_avoiding'] = avoiding / 1000
    m['stuck_detected'] = sum(1 for e in run.events if e.get('src') == 'Stuck' and str(e.get('msg', '')).startswith('Stuck ('))
    escaping = 0
    for a, b in zip(c, c[1:]):
        if str(a.get('nav') or '').startswith('Stuck: '):
            escaping += b['ms'] - a['ms']
    m['seconds_escaping'] = escaping / 1000
    m['floor_readings'] = len(floor_readings(run, nose_down))

    m['commanded_mm'] = sum(stride_mm(run, x) for x in c)
    path = sum(math.hypot(b['pos'][0] - a['pos'][0], b['pos'][1] - a['pos'][1])
               for a, b in zip(c, c[1:]) if a.get('pos') and b.get('pos'))
    m['dead_reckoned_mm'] = path if any(x.get('pos') for x in c) else None
    m['measured_mm'] = notes.get('measured_mm')
    m['achieved_ratio'] = notes['measured_mm'] / m['commanded_mm'] if notes.get('measured_mm') and m['commanded_mm'] else None
    st = straight_stretches(run)
    m['straight'] = st
    dist = sum(s['commanded_mm'] for s in st)
    m['straight_mm'] = dist
    m['drift_deg_per_m'] = sum(s['yaw_change'] for s in st) / (dist / 1000) if dist > 0 else None
    m['turns'] = turns_in_place(run)

    swings, profile = gait_swing(run)
    m['gait_cycles'] = len(swings)
    m['pitch_swing_median'] = statistics.median(s['pitch'] for s in swings) if swings else None
    m['pitch_swing_max'] = max(s['pitch'] for s in swings) if swings else None
    rolls = [s['roll'] for s in swings if s['roll'] is not None]
    m['roll_swing_median'] = statistics.median(rolls) if rolls else None
    m['roll_swing_max'] = max(rolls) if rolls else None
    m['pitch_profile'] = profile
    known = [(v, k) for k, v in enumerate(profile) if v is not None]
    m['nose_lowest_step'] = (min(known)[1] if nose_down < 0 else max(known)[1]) if known else None

    v = volts(run)
    m['volts_first'], m['volts_min'], m['volts_last'] = (v[0], min(v), v[-1]) if v else (None, None, None)
    for key in ('snags', 'stuck', 'interventions', 'completed', 'comment'):
        m[key] = notes.get(key)
    m['watchdog_shutdown'] = any(str(e.get('msg', '')).startswith('Shutting down due to') for e in run.events)
    m['cycle_budget_ms'] = run.cycle_ms
    m['health'] = health(m)
    m['verdict'] = verdict(m['health'])
    return m


# =============================================================================
#   Health: did the run go well? (the same thresholds as the viewer's `health`)
# =============================================================================

OK, WARN, BAD = 'ok', 'warn', 'bad'
MARK = {OK: '✓', WARN: '⚠', BAD: '✗'}


def health(m):
    """{row label: (level, why)} for the rows with something to say. Keep in step with the viewer."""
    h = {}

    def flag(label, level, why):
        if label not in h or (h[label][0] == WARN and level == BAD):
            h[label] = (level, why)

    budget = m['cycle_budget_ms']
    n = max(1, m['cycles'])
    cyc = 'cycles (skipped, dropped)'
    if m['dropped']:
        flag(cyc, BAD, '{} records dropped'.format(m['dropped']))
    if m['skipped']:
        flag(cyc, WARN, '{} cycles skipped'.format(m['skipped']))
    if not m['ended_cleanly']:
        flag(cyc, WARN, 'no end record')
    if m['cycle_ms_max'] is not None and m['cycle_ms_max'] > 5 * budget:
        flag('cycle interval mean / max', BAD, 'a {} ms gap'.format(m['cycle_ms_max']))
    elif m['cycle_ms_max'] is not None and m['cycle_ms_max'] > 2 * budget:
        flag('cycle interval mean / max', WARN, 'a {} ms gap'.format(m['cycle_ms_max']))
    if m['loops_over_budget']:
        flag('loops over budget', BAD if m['loops_over_budget'] > 0.01 * n else WARN,
             '{} loops over {} ms'.format(m['loops_over_budget'], budget))
    if m['head_read_failures'] > 0.05 * n:
        flag('head read failures', BAD, '{:.1f}% of cycles'.format(100 * m['head_read_failures'] / n))
    elif m['head_read_failures'] > 0.005 * n:
        flag('head read failures', WARN, '{:.1f}% of cycles'.format(100 * m['head_read_failures'] / n))
    if m['watchdog_shutdown']:
        flag('error events', BAD, 'watchdog shutdown')
    elif m['error_events']:
        flag('error events', WARN, '{} errors or warnings'.format(m['error_events']))
    if m['likely_phantoms']:
        flag('  likely phantoms', BAD, '{} phantom obstacle turn{}'.format(m['likely_phantoms'], 's' if m['likely_phantoms'] > 1 else ''))
    if m['sudden_drops']:
        flag('  other sudden drops', WARN, '{} sudden front drop{} with the nose up'.format(m['sudden_drops'], 's' if m['sudden_drops'] > 1 else ''))
    if m['volts_min'] is not None and m['volts_min'] < 9.6:
        flag('bus volts first / min / last', BAD, 'down to {:.1f} V'.format(m['volts_min']))
    elif m['volts_min'] is not None and m['volts_min'] < 10.5:
        flag('bus volts first / min / last', WARN, 'down to {:.1f} V'.format(m['volts_min']))
    d = m['drift_deg_per_m'] if m['straight_mm'] >= 1000 else None   # judged over 1 m or more
    if d is not None and abs(d) > 15:
        flag('heading drift', BAD, '{:+.1f} °/m'.format(d))
    elif d is not None and abs(d) > 5:
        flag('heading drift', WARN, '{:+.1f} °/m'.format(d))
    r = m['achieved_ratio']
    if r is not None and not 0.8 <= r <= 1.25:
        flag('  achieved / commanded', BAD, 'achieved {:.2f} of commanded'.format(r))
    elif r is not None and not 0.9 <= r <= 1.1:
        flag('  achieved / commanded', WARN, 'achieved {:.2f} of commanded'.format(r))
    if m['stuck_detected']:
        flag('stuck episodes detected', WARN, '{} stuck'.format(m['stuck_detected']))
    for key, label in (('snags', 'snags (notes)'), ('stuck', 'stuck episodes (notes)'), ('interventions', 'interventions (notes)')):
        if m[key]:
            flag(label, WARN, '{} {}'.format(m[key], label.split(' (')[0]))
    if m['completed'] is False:
        flag('completed (notes)', BAD, 'not completed')
    return h


def verdict(h):
    """(level, summary): the worst level, and what it was about."""
    bad = [why for level, why in h.values() if level == BAD]
    warn = [why for level, why in h.values() if level == WARN]
    if bad:
        return BAD, '; '.join(bad + warn)
    if warn:
        return WARN, '; '.join(warn)
    return OK, 'went well'


# =============================================================================
#   Output
# =============================================================================

def f1(v, unit=''):
    return '—' if v is None else ('{:.1f}'.format(v) if isinstance(v, float) else str(v)) + unit


# (label, function of the metrics) for the text report and the table, in order
ROWS = [
    ('test', lambda m: m['test'] or '—'),
    ('mission', lambda m: m['mission'] or '—'),
    ('start', lambda m: (m['start'] or '—').replace('T', ' ')),
    ('floor', lambda m: m['floor'] or '—'),
    ('length', lambda m: f1(m['seconds'], ' s')),
    ('cycles (skipped, dropped)', lambda m: '{} ({}, {})'.format(m['cycles'], m['skipped'],
                                                                 m['dropped'] if m['ended_cleanly'] else 'no end record')),
    ('cycle interval mean / max', lambda m: '{} / {} ms'.format(f1(m['cycle_ms_mean']), f1(m['cycle_ms_max']))
        + (' (paused {:.1f} s)'.format(m['paused_seconds']) if m['paused_seconds'] else '')),
    ('loop time p95 / max', lambda m: '{} / {} ms'.format(f1(m['loop_ms_p95']), f1(m['loop_ms_max']))),
    ('loops over budget', lambda m: str(m['loops_over_budget'])),
    ('head read failures', lambda m: str(m['head_read_failures'])),
    ('error events', lambda m: str(m['error_events'])),
    ('front triggers', lambda m: str(m['front_triggers'])),
    ('  likely phantoms', lambda m: str(m['likely_phantoms'])),
    ('  other sudden drops', lambda m: str(m['sudden_drops'])),
    ('side avoidances L / R', lambda m: '{} / {}'.format(m['side_left'], m['side_right'])),
    ('time avoiding front obstacles', lambda m: f1(m['seconds_avoiding'], ' s')),
    ('stuck episodes detected', lambda m: '{} ({} s escaping)'.format(m['stuck_detected'], f1(m['seconds_escaping']))),
    ('floor readings', lambda m: str(m['floor_readings'])),
    ('commanded distance', lambda m: '{:.0f} mm'.format(m['commanded_mm'])),
    ('measured distance (notes)', lambda m: f1(m['measured_mm'], ' mm')),
    ('  achieved / commanded', lambda m: '—' if m['achieved_ratio'] is None else '{:.2f}'.format(m['achieved_ratio'])),
    ('dead-reckoned path (task 6b)', lambda m: '—' if m['dead_reckoned_mm'] is None else '{:.0f} mm'.format(m['dead_reckoned_mm'])),
    ('heading drift', lambda m: '—' if m['drift_deg_per_m'] is None else
        '{:+.1f} °/m over {:.1f} m straight'.format(m['drift_deg_per_m'], m['straight_mm'] / 1000)),
    ('turns in place', lambda m: str(len(m['turns'])) if not m['turns'] else
        '{}: {}'.format(len(m['turns']), ', '.join('{:+.0f}° in {:.1f} s'.format(t['yaw_change'], t['seconds']) for t in m['turns'][:4])
                        + (' …' if len(m['turns']) > 4 else ''))),
    ('pitch swing per gait cycle (median / max)', lambda m: '{} / {} ° over {} cycles'.format(
        f1(m['pitch_swing_median']), f1(m['pitch_swing_max']), m['gait_cycles'])),
    ('roll swing per gait cycle (median / max)', lambda m: '{} / {} °'.format(f1(m['roll_swing_median']), f1(m['roll_swing_max']))),
    ('nose lowest at gait step', lambda m: f1(m['nose_lowest_step'])),
    ('bus volts first / min / last', lambda m: '—' if m['volts_min'] is None else
        '{:.1f} / {:.1f} / {:.1f}'.format(m['volts_first'], m['volts_min'], m['volts_last'])),
    ('snags (notes)', lambda m: f1(m['snags'])),
    ('stuck episodes (notes)', lambda m: f1(m['stuck'])),
    ('interventions (notes)', lambda m: f1(m['interventions'])),
    ('completed (notes)', lambda m: '—' if m['completed'] is None else 'yes' if m['completed'] else 'no'),
]


def text_report(m):
    level, why = m['verdict']
    lines = ['{} {}: {}'.format(MARK[level], m['file'], why)]
    width = max(len(label) for label, _ in ROWS)
    for label, fn in ROWS:
        mark = MARK[m['health'][label][0]] if label in m['health'] else ' '
        lines.append('{} {:<{}}  {}'.format(mark, label, width, fn(m)))
    for t in m['triggers']:
        if t['level']:
            lines.append('  {} at cycle {}: F fell from {} to avg {} in {} ms, pitch {}'.format(
                t['level'], t['n'], t['drop_from'], t['avg_f'], t['drop_ms'], t['pitch']))
    if m['comment']:
        lines.append('  comment: ' + m['comment'])
    return '\n'.join(lines)


def markdown_table(ms):
    heads = [(m['test'] or m['mission'] or m['file']) + ' ' + (m['start'] or '')[11:] for m in ms]
    out = ['| | ' + ' | '.join(heads) + ' |', '|---|' + '---|' * len(ms),
           '| verdict | ' + ' | '.join(MARK[m['verdict'][0]] + ' ' + m['verdict'][1] for m in ms) + ' |']

    def cell(m, label, fn):
        mark = MARK[m['health'][label][0]] + ' ' if label in m['health'] else ''
        return (mark + fn(m)).replace('|', '\\|')
    for label, fn in ROWS:
        out.append('| ' + label.strip() + ' | ' + ' | '.join(cell(m, label, fn) for m in ms) + ' |')
    return '\n'.join(out)


def main(argv=None):
    parser = argparse.ArgumentParser(prog='roz.analyse', description=__doc__.split('\n\n')[0])
    parser.add_argument('paths', nargs='+', help='cycle log files (.jsonl) or folders of them')
    parser.add_argument('--markdown', action='store_true', help='one Markdown table, runs as columns')
    parser.add_argument('--json', action='store_true', help='all metrics as JSON')
    parser.add_argument('--nose-down', type=float, default=NOSE_DOWN_PITCH,
                        help='pitch at or beyond this counts as nose down (default %(default)s)')
    args = parser.parse_args(argv)
    metrics = []
    for path in expand(args.paths):
        try:
            for run in read_runs(path):
                if run.cycles:
                    metrics.append(analyse(run, args.nose_down))
        except OSError as e:
            print('{}: {}'.format(path, e), file=sys.stderr)
    if not metrics:
        print('no runs with cycles found', file=sys.stderr)
        return 1
    if args.json:
        print(json.dumps(metrics, indent=1))
    elif args.markdown:
        print(markdown_table(metrics))
    else:
        print('\n\n'.join(text_report(m) for m in metrics))
    return 0


if __name__ == '__main__':
    sys.exit(main())
