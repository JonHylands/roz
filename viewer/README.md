# Roz run timeline viewer

## Using it

Open `viewer/timeline.html` in a browser (`file://` is fine). Pick or drop one or more files:
cycle logs (`logs/runs/*.jsonl`) and/or text logs (`logs/*-roz.log`). With both, events are lined up
by the shared millisecond clock and text lines from 15 s either side of the run are added for
context. The run menu lists every run found: cycle-log runs first, then each run in the text logs
(split at `ROZ - Starting run`, labelled with its first line number).

- One row per second. Bands show each signal's min to max in that second; for the ranges the light
  band is raw and the dark one the 5-sample average (orange or red once under the trigger). Dashed
  lines mark the thresholds from the `run` header.
- Click a second (or press → / Enter) to expand it into its cycles; click a cycle for every logged
  value, with ranges and servo goals as tables. ↑ ↓ move the selection; ← collapses.
- Find (top bar) jumps to the next event containing the text; Shift+Enter goes back. For example,
  `Avoiding front` steps through the front-obstacle turns.
- **Suspected phantoms.** Each front-obstacle trigger is checked: if the raw front range fell 400 mm
  or more in the 0.3 s before it (a wall approached at walking speed can't do that), it's a
  *sudden drop*, and if the nose was also down it's a *likely phantom*. These show as magenta
  events; `◀ suspect ▶` steps through them. "Nose down" is pitch at or beyond the top-bar setting
  (default −7°; enter a positive value if the pitch sign turns out to be the other way).
- **Run summary** (Summary button, Esc, or nothing selected): cycles, skipped and dropped records,
  cycle timing (not counting pauses, when the loop logs no cycles) and loop time, head read
  failures, errors, front and side avoidances, suspects, floor readings (raw F under the trigger
  with the nose down, without a turn), time avoiding,
  pitch range, dead-reckoned distance, stuck episodes detected (task 8) with the time spent
  escaping, and bus voltage. Blue values jump to the first instance. In the timeline, the escape
  shows as a teal `stuck` decision, its `Stuck: ...` navigator states and `Stuck` events. During
  its scan the map draws the readings so far as teal dots, and the range rays turn with the head
  (the run header's `head_yaw`).
  Turning into an opening in a wall (Wander's coin flip) shows as a green `explore` decision.
- **Verdict.** Each figure is checked against thresholds (`runHealth`, the same as
  `python/roz/analyse.py`'s `health`): ✓ fine, ⚠ a warning, ✗ a problem. The worst one is the
  run's verdict, shown as a badge in the summary bar, beside each run in the run menu, and as the
  first row of Compare runs (hover a mark to see why). The thresholds are a first guess, to tune
  once there are floor runs.
- **Notes.** Drop a run's `.notes.json` in with its `.jsonl` for the hand-entered figures (test
  name, floor, tape-measured distance, snags, stuck episodes, interventions, completed); see
  `python/roz/analyse.py` for the format.
- **The same numbers as the script.** Every run summary figure matches
  `python3 -m roz.analyse`; the two share their definitions and must change together.
- **Compare runs** puts every loaded run's figures side by side, and copies them as a Markdown table
  for recording baselines (task 2). Click a column to open that run.
- **Map** (top right, for cycle-log runs). A top-down view of the dead-reckoned path (`pos`,
  dashed purple), with Roz (drawn to scale from above, posed from the cycle's servo goals: the
  legs swing with their coxa servos, the neck and head turn with Head Yaw, and the tail bends at
  Tail Base and Tail End; a dot when zoomed out) and its five range rays at the focus cycle: the selected cycle (or the
  first cycle of the selected second), else the hovered row, else the newest cycle in view. Rays
  are orange for something in range and red under the trigger. The part of the run in view in the
  timeline is drawn bolder. Front turns are red dots and likely phantoms magenta. For runs on the
  simulated world (`python3 -m roz --sim`) it also draws the world, the true path (solid blue) and
  blocked steps (red), with the dead-reckoned path shifted to start where the true one does, so
  the legend can show how far off dead reckoning is. Scroll to zoom, drag to pan, double-click to
  fit, click the path to go to that cycle, drag the pane's bottom edge to resize. The Map button
  hides it. **follow Roz** (in the toolbar, beside Live) keeps Roz in the middle at the zoom you've set,
  as near as the map's edges allow: zoom in, then step through cycles or watch live. Dragging the
  map turns it off; the setting is remembered.
- Lanes without data in a run are hidden. Text-only runs show the navigator state from the FSM
  lines, bus voltage, and heading and distance to zone from the old per-cycle chatter lines.

**Compact.** The **compact** checkbox in the toolbar hides the reading columns (the ranges,
pitch, heading, fwd, rot, zone and volts), leaving the time, the navigator state and the events,
for a narrow screen such as a tablet; the readings are still in the detail panel when you click a
row. It turns itself on the first time the page opens on a screen narrower than 1500 px, then
remembers your choice. On the robot, the URC's run screen shows the bus voltage.

**Replay.** For a cycle-log run that isn't live, **▶ Replay** plays it back in real time from the
selected cycle (or the start), as if it were arriving live: the timeline moves through the seconds
(cycle by cycle in an expanded second) and the map and Roz follow every cycle. The map draws only
the part of the run so far, so the trail grows as it plays; stopping brings back the whole run. The menu next to it
sets the speed (1×, 2×, 5×, 10×). Space starts and stops it; clicking a row or using the arrow keys
while it plays jumps it there. It stops at the end of the run.

**On Roz.** Roz serves this viewer itself, with every run it has logged:
`http://roz-pi-zero.local:8080/runs/` (or ROZ → RUNS in the web URC, which opens it in a new tab).
The menu beside the file picker lists Roz's runs, newest first; picking one loads it and its day's
text log straight from the Pi, and `?run=<file name>` in the address picks one (the page keeps it
there, so a run can be bookmarked or sent). Big runs come over gzipped. Live is hidden there: use
the receiver below for that. The server side is `python/roz/runs_web.py`; deploying copies this
page to the Pi's `~/roz-py/viewer/` beside the code.

**Live.** Run the receiver with `--live` and open the page it serves:

    cd python && python3 -m roz.receiver --live      # then open http://localhost:8765/

For a simulated run on this machine, either give the receiver `--host localhost` (it connects to
the robot, `roz-pi-zero.local`, by default), or skip it and let the sim serve the viewer itself:

    cd python && python3 -m roz --sim --live --mission Wander    # then open http://localhost:8765/

The viewer connects straight away and follows the run as it happens. It refreshes up to 10 times
a second (`LIVE_FPS`), slowing down on long runs so a refresh never takes more than a third of the
time (`LIVE_SPARE`), and keeps the newest second in view ("follow"); scrolling up stops following, and scrolling back to
the bottom starts it again. Joining mid-run loads the run so far. The status line says whether the
robot link is up. The receiver still saves every run to `logs/runs/`, so finished runs can be opened
later as files. A page opened from `file://` can go live too: press **Live** and give the
receiver's address. To watch from the other desktop or a tablet, start the receiver (or the `--sim --live` run) with
`--live-host 0.0.0.0` and open `http://<this machine's address>:8765/` there (`hostname -I` shows it).
Without the robot, `python3 -m roz --sim --mission Wander --seconds 60` feeds the same stream from
the fake bus (run the receiver with `--host localhost`).

Sample data: `python3 viewer/make_sample_log.py` (`--seconds`, `--seed`, `--out`) writes a Random
Walk run. The committed one, `viewer/samples/`, is 60 s with its phantom-obstacle turn at 09:30:40
(search `Avoiding front`, second hit).

## The brief

Worklist task 1a (first version), growing into task 17. Read task 17 in the knowledge graph
("Roz Tasks: Infrastructure And Simulators") and `docs/cycle-log-format.md` before
starting. This file is the brief for the session that builds it.

## What it is for

Finding out *why* Roz did something on a run: for example, the phantom-obstacle turns, where the trot
rocks the head down, the forward ToF sees the floor, the averaged front range drops under 250 mm,
and the navigator turns away from nothing. The viewer should make a moment like that easy to find
and to read.

## Constraints

- **One self-contained HTML file** (`viewer/timeline.html`): inline JS and CSS, no build step, no
  server, no CDN. Jon opens it from the Dropbox folder on either desktop with `file://`.
- **Files come in through a file picker** (and drag and drop is nice to have): a cycle log
  (`.jsonl`) and/or a text log (`.log`). Either one alone must work. The real cycle logs don't
  exist yet (task 1 is still to do), so text-log-only runs are the real data for now.
- Must cope with a whole day's text log (up to about 15,000 lines) and a cycle log of a 10-minute run
  (30,000 records, 10 to 15 MB) without stalling the browser.

## Layout (from task 1a)

- Time runs down the page. **One row per second**; click a row to expand it into its cycles (about 50).
- Lanes, side by side:
  - Navigator and mission state as coloured spans.
  - Text log events and avoidance decisions as markers.
  - The five ranges (min and max per second), with the obstacle thresholds marked (250 to trigger,
    300 to clear, from the `run` header).
  - Head pitch.
  - Heading.
  - Commanded forward and rotation speed.
- Click any cycle for a detail panel listing every logged value at that cycle.
- Later (task 17, not now): video sync, lane filtering, jump to the next event, a runs list, map events.

## Build order (from task 1a)

1. The format spec: done, `docs/cycle-log-format.md` (a draft; refine it if the viewer shows it
   needs changing, and record why there).
2. A sample log generator, `viewer/make_sample_log.py` (Python 3, standard library only). It writes a
   realistic cycle log plus a matching text log. Task 1a says Quick Trip-style, but in the code only
   Random Walk avoids obstacles, so a Random Walk run (with Quick Trip's zone-walking as a second
   sample, if useful) fits the phantom-obstacle case better. Include:
   - a few minutes long, with trot pitch rocking (0.8 s per gait cycle);
   - forward ranges that dip under the threshold at the bottom of each rock near a wall;
   - one phantom-obstacle avoidance turn;
   - navigator state changes and some text log events.
   Commit one small sample as a test fixture, under `viewer/samples/`.
3. The viewer, built against the samples. Then check it on the real text logs (below).
4. Once task 1's logger runs on the robot, check the viewer against a real cycle log.

## Real data to test with

All in `logs/`, which is local only (not in git, but Dropbox syncs it to both desktops):

- `logs/smalltalk-pi/`: the Smalltalk runs, Apr 2024 to Nov 2025, copied from the Pi.
  - `2024-05-31-roz.log` (14,440 lines: 4 Quick Trip runs, 1 Random Walk), `2024-05-24-roz.log`
    (5 Quick Trip, 2 Random Walk) and `2024-06-01-roz.log` (3 Quick Trip, 2 Random Walk) are the best.
    Logs before 2024-05-22 have no `Starting mission:` lines (only `ROZ - Starting run for demo.`).
  - Only the Random Walk navigator avoids obstacles (Quick Trip just steers to its zones). The
    2024-05-31 Random Walk run (from line 114) has a burst of front-obstacle avoidance, many
    within a second of each other: look for
    `FSM|navigation - Transitioning from Walking to Obstacle Avoidance`.
  - They hold many `Walk To End Zone|heading: N delta heading: N` and `distance to zone: N` lines
    (one pair per cycle), state transitions (owner `FSM`), `Avoiding front obstacle`, `WARNING: got no data from head sensor read`, bus
    errors, and multi-line Smalltalk stack traces (between `vvvvvvvv` marker lines, with no
    `date|time|...` prefix).
- `logs/python-pi/2026-12-14-roz.log`: the first runs of the Python port (Simple and Straight missions).
- The text log's format and its quirks are at the end of `docs/cycle-log-format.md`.

## Ground rules

- `CLAUDE.md` at the root applies (only allow-listed folders are in git; `viewer/` and `docs/` are).
- Don't change `python/` for this task, except to coordinate the format with whoever does task 1. If
  the viewer needs a field the spec doesn't have, add it to the spec and say so in the commit message.
- Jon works alone: commit to master, and push when he says so.
