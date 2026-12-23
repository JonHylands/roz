# Roz cycle log format (version 1)

The cycle log records every 20 ms control cycle of a mission run, for analysis and for the
timeline viewer (`viewer/`, worklist tasks 1, 1a and 17). The text log (`log.py`) keeps the events.
This file is the contract between the Pi-side logger (task 1, in `python/roz/`) and the viewer.
Change both together, and bump `version` when a field changes meaning.

Status: **draft, implemented** in `python/roz/cyclelog.py` (2026-12-15). Fields marked *(later)* are not
produced yet. Producers may leave fields out: readers must treat a missing field (or `null`) as unknown,
not zero, and must skip record kinds they don't know.

## File

- JSON Lines: UTF-8, one JSON object per line, `\n` line endings.
- One file per mission run: `logs/runs/YYYY-MM-DD_HH-MM-SS_<mission-slug>.jsonl`, where the time
  is the local wall-clock start of the run. For example: `2026-12-15_09-30-12_quick-trip.jsonl`.
- Every record has `k`, the record kind: `run` (the first line), `c` (a cycle), `ev` (an event) or
  `end` (the last line, if the run finished cleanly; a crash leaves it out).
- Every record except `run` has `ms`: milliseconds on the same monotonic clock as the text log's
  third field (`log.millis()`). This lines the two logs up exactly.
- Numbers are plain JSON numbers. Integers stay integers. Floats are rounded as noted, to keep the
  size down (about 50 records a second).

## `run`: the header (first line)

```json
{"k": "run", "version": 1, "start": "2026-12-15T09:30:12", "ms": 838738,
 "mission": "Quick Trip", "navigator": "Quick Trip Navigator",
 "cycle_ms": 20, "gait": {"name": "Amble", "step_count": 40, "lift_height": 25},
 "thresholds": {"front_obstacle": 250, "front_clear": 300, "side_obstacle": 250},
 "max_forward_speed": 120,
 "servos": ["LF Coxa", "RF Coxa", "LF Femur", "RF Femur", "LF Tibia", "RF Tibia",
            "LR Coxa", "RR Coxa", "LR Femur", "RR Femur", "LR Tibia", "RR Tibia",
            "Head Yaw", "Tail Base", "Tail End", "Head Pitch"],
 "ranges": ["L", "FL", "F", "FR", "R"]}
```

- `start` is local wall-clock time with no zone; `ms` is the monotonic clock at the same moment.
  Together they give the wall time of any `ms` (for text log lines, and later video sync).
- `servos` gives the names for `goal` (and later `pos`), in order, servo ids 1 to 16.
- `ranges` gives the order of the range arrays: left to right, as the sensors face.
- `head_yaw` says how to turn a `goal` into the head's yaw: degrees from the heading (positive =
  right, as the range angles) = `sign` x (`goal[servo]` - `centre`) x `degrees_per_unit`. The range
  cones turn with the head; only the scan (task 8) moves it. `sign` -1 (a higher position turns the
  head left) is inferred, not yet checked on the robot. The IMU and the flow sensor are in the head
  too, so during a scan `yaw` (and `heading`) follow the head, not the body.
- `coxa` lets the viewer draw the legs from above: `{"units_per_radian": ..., "legs": [{"leg",
  "servo", "neutral", "sign", "x_sign", "y_sign", "pivot", "reach"}, ...]}`. The coxa angle (radians)
  = `sign` x (`goal[servo]` - `neutral`) / `units_per_radian`, and the foot is at `pivot` + `reach` x
  (`x_sign` sin a, `y_sign` cos a), body frame mm (x forward, y right). That ignores the femur and
  tibia, so the length is the foot's at rest.
- `tail` is a list, one per tail joint (`Tail Base`, `Tail End`): `{"joint", "servo", "centre",
  "degrees_per_unit", "sign"}`. The viewer draws each as a sideways bend of `sign` x
  (`goal[servo]` - `centre`) x `degrees_per_unit` degrees; positive (right) and the axis are
  assumptions, not checked on the robot.
- `axis_servos` (since 2026-12-20) lists the servo ids, in order, whose present position, speed and
  load each cycle's `ax` holds: the vertical-axis servos (the coxas, the head yaw and the tail).
- `range_roi` is there only if some range sensors were given a region of interest (head firmware
  5, `Roz.RANGE_ROI`, task 4): `{"Front": [centre, size], ...}`, as the VL53L1X keeps them (`size`
  is (height - 1) x 16 + (width - 1); `roz/roi.py`). The sensors not named see the whole array.
- `sim` is there only for runs on the simulated world (`python3 -m roz --sim`, `roz/world.py`):
  `{"world": {...}, "params": {...}, "range_angles": [-90, -45, 0, 45, 90]}`. `world` is the world
  file (walls as `[x1, y1, x2, y2]`, posts as `[x, y, radius]`, `start` as `[x, y, yaw]`, in mm),
  and `params` the model's numbers (head height, cone, stumble rate and so on).

## How the logs get off the robot

The control loop publishes each record to a separate logger process (pinned to core 0), which:
- writes the run to `logs/runs/` on the Pi in chunks (every 5 s or 256 KB);
- serves the same lines over TCP port 5555 to any client: `python3 -m roz.receiver` on a desktop
  saves them into the same file names under `logs/runs/`, and `nc roz-pi-zero.local 5555` shows them
  live. A client that connects mid-run gets the `run` header first.
- `python3 -m roz.receiver --live` also serves the timeline viewer at `http://localhost:8765/` and
  re-sends the stream to it as server-sent events (`/stream`, one record per `data:` line). A viewer
  that connects mid-run gets the whole run so far. The receiver adds one record kind of its own,
  `{"k": "link", "up": true, "at": "09:47:34"}`, when its link to the robot comes up or goes down.

Records outside a mission run (events while standing or waiting) are sent to clients, but not
written to any run file. They are still in the text log.

## `c`: one control cycle

```json
{"k": "c", "ms": 840122, "n": 69, "step": 29,
 "fwd": 48.0, "side": 0.0, "rot": 0.15,
 "nav": "Walk To End Zone", "dec": "side-right",
 "rng": [612, 480, 233, 301, 1210], "rng_avg": [598, 470, 251, 305, 1198],
 "pitch": -4, "roll": 1, "yaw": 87, "heading": 87,
 "flow": [1532, -88], "pos": [812.4, 15.2],
 "goal": [598, 424, 456, 565, 429, 592, 424, 598, 456, 565, 429, 592, 511, 511, 511, 511],
 "loop_ms": 6.3, "head_ok": true}
```

| Field | Type | Meaning |
|---|---|---|
| `n` | int | Cycle number in this run, from 0. Gaps mean cycles were skipped (paused). |
| `step` | int | Gait step, 0 to `step_count - 1`. RF and LR swing first (steps 0 to 19), LF and RR at +20. |
| `fwd`, `side` | float, 1 dp | Commanded forward and side speed: stride per gait cycle, in mm. As set by the navigator this cycle, so they drive the next cycle's IK. |
| `rot` | float, 2 dp | Commanded rotation speed. Positive values decrease yaw (a compass turn to the left). |
| `nav` | string | Current navigator state name, for example `Walking` or `Obstacle Avoidance`. |
| `dec` | string or null | Avoidance decision in force this cycle: `front`, `side-left` (obstacle on the left, turning right), `side-right`, `stuck` (the escape from walking in place is driving, task 8; `nav` then names its state, `Stuck: Stop`, `Back Up`, `Look`, `Turn` or `Detour`), or null. |
| `rng` | int[5] | Raw ToF ranges in mm, in `ranges` order, as read this cycle. A reading the sensor marked invalid (usually nothing within range) shows as 1300, the short mode's reach: since 2026-12-19; before, the head passed the bad distance on, often 0. |
| `rng_avg` | int[5] | The 5-sample averages the navigators actually use. |
| `pitch`, `roll` | int | Head IMU angles in whole degrees, as the head board publishes them. Pitch goes negative as the nose drops *(sign to be confirmed on the robot)*. |
| `yaw` | int | Head IMU yaw, 0 to 359 degrees (magnetic, with declination applied). |
| `heading` | int | The heading most navigators use: the average of the last 10 yaw readings (it misbehaves across 359/0, worklist task 6a). Dead reckoning uses the raw `yaw`. |
| `flow` | int[2] | PMW3901 optical flow X, Y: counts accumulated since the head board booted. They are 16-bit, so they wrap at ±32768. |
| `pos` | float[2], 1 dp | Dead-reckoned position in mm from the run start (see worklist task 6b on its scale). |
| `goal` | int[16] | Servo goal positions written this cycle, in `servos` order (0 to 1023). |
| `loop_ms` | float, 1 dp | Time spent on this cycle's work, in ms (the budget is `cycle_ms`). |
| `head_ok` | bool | False if this cycle's head sensor read failed (ranges and IMU are then stale). |
| `sv` | [id, volts x 10, temp C] | One servo's supply voltage and temperature, read this cycle under load: the servos take turns (ids 1..16, one a cycle), so each is read every 16 cycles. `[id, null, null]` if it didn't answer. Since 2026-12-17. |
| `true`, `bump`, `true_whiskers` | float[3], bool, int[2] | Simulated runs only. `true` is the real pose in the world, `[x, y, yaw]` (mm, degrees), in the same frame as `pos` but from the world's `start` rather than (0, 0). `bump` is present (true) when a step was blocked by a wall or post since the last cycle. `true_whiskers` is `[left, right]`, 1 for pressed, present while either whisker lever is pressed (planned hardware, 2026-12-23). The sim also logs `Sim` events: each stumble, when a blocked spell starts and ends, and each whisker press and release. |
| `tgt`, `tgt_pos` | string, float[2] | The navigator's target name and position (mm), when it has one (Quick Trip: `End Zone`, `Start Zone`). Replaces the old per-cycle "heading / distance to zone" text log lines. |
| `fq` | int[4] | Flow quality, from head firmware version 2 on (2026-12-20, task 5); absent with an older head. `[squal, reads, rejects, shutter]`: the PMW3901's surface quality (SQUAL, 0 to about 170) and shutter (exposure, higher on darker floors) from the head's last flow read, and running counts of the head's flow reads (one every 50 ms) and of those it rejected because SQUAL was 25 or less. Both counts wrap at 256: the difference between two cycles gives the reads and rejects in between. A rejected read's motion is lost, so many rejects make `flow` read short. |
| `ht` | [float, int, int] | The head board's own timing, from head firmware version 3 on (2026-12-20); absent with an older head. `[max_gap_ms, step, long_gaps]`: the longest the head went without servicing the bus during this cycle (each cycle's read resets it), what it was doing then (0 loop, 1 to 5 the front, front-left, front-right, left and right range sensors, 6 flow, 7 IMU, 8 filling the control table, 9 handling the bus, 10 garbage collection), and a running count of gaps over 10 ms (wraps at 256). A request waits out the gap it arrives in, so a gap near the Pi's timeout loses the cycle's sensors. |
| `hb` | int[2] | The head board's bus counts, from head firmware version 4 on (2026-12-20); absent with an older head. `[reads_answered, bad_checksums]`: running counts, each wrapping at 256, of the reads the head has answered and of the packets on the bus (for any device) it dropped for a bad checksum. Between two good cycles the answered count rises by 1 for each read in between that the head answered: across a cycle with `head_ok` false, a rise of 2 means the head answered and the reply was lost on its way to the Pi, a rise of 1 that the request never reached the head intact. A rising bad-checksum count means noise on the bus. |
| `ax` | [[pos, speed, load] or null] | The vertical-axis servos (`axis_servos` in the run header, in that order), read this cycle in one Sync Read after the navigator: present position (0-1023, compare with `goal`), speed and load, signed (negative = clockwise; load in percent of full torque). null for a servo that didn't answer; every entry null if the read failed. Something pressing sideways or along the body shows here: a front leg hooked against the head on that front coxa and the head yaw, a back leg against the body on that rear coxa and the tail. Since 2026-12-20. |
| `wh` | int[2] | The shoulder whiskers (task 8a), `[left, right]`, present only while either is pressed: 1 pressed, 2 pressed but ignored because the head is turned toward that side (or just turned back), 0 open. Read from the power board every 5 cycles, so it holds between reads. A side counts as touched (a stuck call) after two pressed reads in a row. Since 2026-12-23. |
| `pos_meas` | int[16] | *(later)* The other servos' present positions, if they are read. |
| `volts` | float | *(later)* Bus voltage, whenever the watchdog reads it. |

## `ev`: an event

```json
{"k": "ev", "ms": 840125, "src": "Navigator", "msg": "Avoiding right side obstacle"}
```

The same text the text log gets, with the same `src` (the text log's owner field). Anything that
changes the run's state goes here as well as in the text log: state transitions, avoidance
starts and ends, mission start and end, errors. That way a cycle log alone is enough for the
viewer, and per-cycle chatter (such as heading and distance-to-zone lines) moves out of the text
log into `c` records.

Stuck detection (task 8) logs with `src` `Stuck`: `Stuck (episode N, level L): ...` when it calls
Roz stuck, with the evidence (the gait's travel, turn, pitch and roll swing, the front readings and
range progress, the net flow counts and flow progress, and each source's vote), then `Escape:
looked ...; turning ...` and `Escape: done, handing back`. `roz.analyse` and the viewer count the
first kind as stuck episodes detected.

A `c` record is stamped when its cycle's work is done, so the events a cycle logs carry slightly
*earlier* `ms` values than its `c` record (for example `Avoiding front obstacle` at 2166431, then
that cycle's `c` at 2166434). The viewer attaches each event to the first `c` at or after it.
A transition logged in one cycle takes effect in the next: its `Exiting` and `Entering` lines
and the new `nav` value come one cycle later. (Noted 2026-12-15 from the first real runs.)

## `end`: the run finished

```json
{"k": "end", "ms": 846122, "cycles": 6400, "dropped": 0}
```

`cycles` is how many `c` records were published; `dropped` is how many records the control process
had to drop because a subscriber's queue was full (0 means the log is complete).

## The text log (existing, for reference)

`logs/YYYY-MM-DD-roz.log`, one line per entry, `\n` line endings:

```
2026-12-14|07:09:45|838739|Robot|ROZ - Starting run.
date      |time    |millis|owner|message
```

- Split on the first four `|` only: the message may itself contain `|`.
- `millis` is the monotonic clock (`log.millis()` in Python). The Smalltalk logs used Squeak's
  millisecond clock: a much bigger number, but still monotonic within a run.
- Multi-line messages (stack traces in the Smalltalk logs) put the continuation lines on lines
  of their own, without the `date|time|...` prefix. Attach those to the previous entry.
- One file holds a whole day, possibly several runs. A run starts at `ROZ - Starting run.` (Python)
  or `ROZ - Starting run for demo.` (Smalltalk), and missions at `Starting mission: <name>`.
