# Roz (Python)

Python port of the Squeak Smalltalk Roz code: the `Roz-Jon.105` Monticello package (31 May 2024)
plus the uncommitted Nov 2025 edits in `Roz-64bit.image`: `Robot>>setupToRun` and the `acos` clamp
in `RozLeg>>doLegIK:`. That edit's new tibia formula is *not* used; see below. It started from `../rPiZeroCode`, which is kept unchanged for reference.
Where the two differed, the Smalltalk version was taken as correct.

Needs Python 3.9+ and `pyserial`. Nothing else: the button is read over the bus now, so `RPi.GPIO`
is no longer needed, and `simple_pid` went with the old dead-reckoning navigator.

## Running

    python3 -m roz                         # stand, then take missions from the URC
    python3 -m roz --mission Wander        # no URC: stand and run one mission now
    python3 -m roz --sim --mission "Quick Trip" --echo   # no hardware: Roz in a simulated room
    python3 -m roz --sim --world chairs --mission Wander  # worlds: room, chairs, house, corridor, a JSON file
    python3 -m roz --sim --live --mission Wander          # and watch it: http://localhost:8765/
    python3 -m roz --sim --world none ...                # the plain fake bus (ranges fixed at 1200 mm)
    python3 -m roz --mission Straight --seconds 1         # bench test: stand, walk 1 s, lie down
    python3 -m roz --no-stuck ...                         # without stuck detection (task 8), as the Smalltalk ran
    python3 -m roz.tools scan | voltage | pose | sensors | led ID

The servo bus is the USB2AX, found by name: `/dev/usb2ax` (from `99-roz-usb.rules`), else the
`/dev/serial/by-id/` entry that names a USB2AX, else `/dev/ttyACM0`. Behind the USB hub, with the
Nicla Vision plugged in too, `ttyACM0` can be either device. Override it with `--port` or
`ROZ_BUS_PORT`. The old ESP32 URC bridge is opened only when asked for, with `--urc-port /dev/ttyAMA0`
or `ROZ_URC_PORT`: the web URC is the remote, and the Nicla Vision will be on USB, behind the hub
(`/dev/nicla`). Logs go to
`logs/YYYY-MM-DD-roz.log` in the same pipe-separated format as the Smalltalk logs.

With the URC, Roz also serves the web URC (urc-large/web, for a phone or tablet) at
`http://<the Pi>:8080/`. It uses the same packets over HTTP (`urc_web.py`), and the files
are a copy in `~/urc-web`. Change these with `--web-port` (0 for none) and `--web-dir`, or
`ROZ_WEB_PORT` and `ROZ_WEB_DIR`.

On the Pi, Roz starts at boot as the systemd service in `roz.service` (code in `~/roz-py`; how to
install it is at the top of the file). It runs `run_roz.sh`, waits for the URC, and comes back 5 s
after it stops for any reason, except after the URC's POWER screen, when the Pi is halting anyway.
After copying new code, `sudo systemctl restart roz`; to run Roz by hand, `sudo systemctl stop roz`
first (both can't hold the bus). `systemctl stop` sends Ctrl-C, so Roz closes the bus and the URC
as it does when interrupted. `journalctl -u roz` has what it printed.

### Networks: home, away, and Roz's own access point

- **Known networks** (`wpa_supplicant.conf`: WIRED, AREA52, CTI-ROBOTICS, and any added): the Pi
  joins one, and with Tailscale on the Pi, the laptop and the phone, Roz is at
  `http://roz-pi-zero:8080` on any of them, whatever address it got.
- **None in range:** `network/roz-network` (a boot service) waits 45 s, then makes the Pi an access
  point, "Roz", until the next boot: the web URC at `http://192.168.4.1:8080`, `ssh pi@192.168.4.1`.
  Roz writes the mode (`/run/roz/network-mode`) to the power board's register 25 between missions
  (`network.py`), and the heartbeat blinks green on battery, cyan on wall, instead of red and blue
  (power board firmware 3).
- **Adding a network from there:** `ssh -t pi@192.168.4.1 sudo roz-wifi add "Their Network" --reboot`
  (it asks for the password). A wrong password brings the access point back, so try again.
  `roz-wifi list`, `remove`, `status`, and `ap on`/`off` (the access point every boot, to test).
- **Install:** copy `network/` to the Pi and run `sudo ./install.sh` there at home (it installs
  hostapd and dnsmasq, and asks for the access point's password, kept in `/etc/roz/ap.conf`).

The web URC's camera pane (`urc-large/web/README.md`) sends its recordings to
`logs/videos` (beside `logs/runs`), each with a `.json` of when its stretches were recorded.
`tools/pull_logs.sh` copies the Pi's `logs/runs` and `logs/videos` into `Roz/logs` on the laptop
(`--move-videos` also deletes each video from the Pi once copied).

## Cycle log

Each mission run also gets a cycle log: one JSON record per 20 ms cycle (gait step, commanded
speeds, servo goals, ranges, IMU, flow, position, navigator state and avoidance decision), plus
every text log entry as an event. The format is `../docs/cycle-log-format.md`.

- The control loop publishes records to a separate **logger process**, without ever waiting. The
  logger writes `logs/runs/<start>_<mission>.jsonl` on the Pi in large chunks (every 5 s), and
  serves the live stream on TCP port 5555 (`--log-port`; `--no-cycle-log` turns it off).
- On a desktop or laptop, `python3 -m roz.receiver` connects to `roz-pi-zero.local:5555`,
  reconnects whenever the Pi comes back, and saves each run under `logs/runs/` (`--host`, `--dir`).
  TCP keepalive ends a connection to a Pi that vanished without closing it (a power cut) in about
  11 s. If the control process is killed outright, the logger stops on its own within half a
  second, so it can't hold the port from the next Roz (which keeps trying for it every 2 s).
  `nc roz-pi-zero.local 5555` shows the raw stream. With `--live` it also serves the timeline
  viewer at `http://localhost:8765/`, which follows the run as it happens (see `viewer/README.md`).
- Cores (Pi Zero 2 W): logger on 0 (with Linux, WiFi and SSH), control loop on 1. Cores 2 and 3
  are kept for perception and planning, which can subscribe to the same records
  (`cyclelog.Publisher`).

Tests, which include goal positions dumped from the Smalltalk image:

    python3 -m unittest discover -s tests

## Layout

| module | Smalltalk classes |
|---|---|
| `interface.py` | BioloidInterface, BusError (also replaces rPi bus/packet/serial_port) |
| `robot.py` | Robot, Roz, Servo, RobotJoint, RobotHead/Tail, RozLeg, Gait, GaitGenerator, PoseTransition |
| `sensors.py` | RangeSensor, IMUSensor, FlowSensor, ButtonSensor, PowerSensor, SensorGroup, SensorManager, LocationManager |
| `navigators.py` | RandomWalk ("Wander"), QuickTrip, Simple (turn in place), Straight (bench test), LidarScan, RozIMUCalibration; (new) the IK Tests: Stretching, Range Sweep, Limit Sweep, Look Limits, Dancing |
| `dances.py` | (new) dances to songs the phone plays (the web URC's `js/song.js`, `songs/songs.json`): "I'm Roz", a timeline of poses on the song's beats, one leg lifted and waved in the breakdown |
| `fsm.py` | FSMState, FiniteStateMachine |
| `urc.py` | URCInterface (JSON lines to the ESP32 bridge in `../urc/urc_peer`); URCLinks (it and the web URC) |
| `urc_web.py` | The web URC's server: its files, and the same packets over HTTP (a copy of urc-large/web/urc_web.py) |
| `support.py` | Point3D, Metro, RingBuffer, Orientation, Motion, IKSolution, Squeak `rounded`/`bearingToPoint:` |
| `sim.py` | (new) fake bus for running without hardware |
| `world.py` | (new) the fake bus in a 2D world: true pose at the gait's speed scale, ToF cones cast against walls, posts and the floor, gait-locked pitch and roll, stumbles (task 20a) |
| `cyclelog.py` | (new) cycle log records, publisher, logger process |
| `receiver.py` | (new) desktop side of the cycle log stream (and the live viewer with `--live`) |
| `stuck.py` | (new) stuck detection from the IMU, front range and optical flow, and the escape (task 8) |
| `scan.py` | (new) the 270 degree head-sweep range scan the escape uses, from the old rPi Python's LIDAR scan |
| `network.py` | (new) the power board's heartbeat shows Roz's own WiFi access point (from `network/roz-network`) |
| `analyse.py` | (new) walking metrics from cycle logs, for test runs and baselines (task 2) |
| `limits.py` | (new) measured joint limits (`joint_limits.json`, from `tools/calibrate_limits.py`): each joint's own stops, and interference tables for limbs that get in each other's way |
| `bodylimits.py` | (new) how far each body axis goes in the IK with the feet planted, alone and in pairs, against the measured limits, the legs' reach and the floor (`tools/bodylimits.py` prints it) |
| `roi.py` | (new) the range sensors' regions of interest (head firmware 5, task 4): presets and the head's registers; `Roz.RANGE_ROI` sets them at start-up, `tools/range_roi.py` is the card test |

## Run flow

1. Connect, open the URC link, and wait (lying down, torque off) for `MISSION-STARTED`, which picks
   the navigator by mission name.
2. Stand up in two stages: coxas, head and tail swing to their standing positions with the legs
   still folded (1 s), then the legs unfold to `standing_pose()` (2 s), all slow-in/slow-out.
3. A 20 ms cycle runs sensors, IK and gait, then the navigator, while unpaused. Cycles start on a
   fixed 20 ms grid. `MISSION-STATUS` pauses and resumes. Telemetry goes out every 100 ms.
4. The mission ends (`MISSION-ENDED`, the navigator finishing, the watchdog, `--seconds`, or
   Ctrl-C; a second Ctrl-C exits at once):
   - **finish the step:** the speeds ramp to zero while the gait keeps stepping, ending where the
     leg pairs swap over (all four feet down), then the standing pose;
   - **lie down:** the legs fold (1.5 s), then the coxas, head and tail move to `LYING_POSE` (1 s);
   - **torque off** (one broadcast write), so the servos don't hum.
5. Back to step 1.

## Changes from the old rPi Python

- Sensors moved to the bus. The head board (131) returns ranges, IMU and flow in one 20-byte read
  from register 26. The power board (132) has power at register 29 and the button at register 31.
  As in the Smalltalk, button and power are not polled in the main loop
  (`SensorManager.poll_button_and_power`).
- No servo interpolation. IK goal positions are sync-written every cycle.
- Gait: lift height is 25, the step table has a different shape, and diagonal leg pairs are
  half a cycle apart.
- IK: a clamped `acos`, and the committed (Roz-Jon.105) tibia formula. The
  Nov 2025 image edit changed the tibia to `q2 - pi/2`, which put every tibia about 150 units out
  on the real robot (seen on the stand, 14 Dec 2026). That edit never ran on the robot: every
  package on the Pi uses the committed formula. So it was dropped.
- New standing pose. Position comes from the dead-reckoning LocationManager (it replaces the old
  Odometer). Missions run from the URC.
- Added: a "Straight" mission (`StraightNavigator`) that walks straight ahead, for bench tests.
  The Smalltalk has no equivalent; "Simple" turns in place.
- Removed: KeyedNavigator, DeadReckoningNavigator, TestNavigator, ReactionNavigator, and the
  camera/apriltag experiments (all still in `../rPiZeroCode`).

## Deliberate differences from the Smalltalk

These are robustness and smoothness fixes. One changes the kinematics (the foot path and the
rounding, first below) and three change navigation (the heading wrap fixes, task 6a, the
dead-reckoning scale, task 6b, and stuck detection, task 8, at the end), with Jon's agreement.
- The foot path is even, and the IK rounds only the servo positions (2026-12-30, in the Cuis code
  too: `cuis-trial/src/Roz-Kinematics.pck.st`). The Smalltalk's path had a point too many on the
  floor and one too few at the top: at full speed one pair of legs stood still for a cycle while
  the other pushed 6 mm, and each foot went 17 mm in one cycle at the top of its lift. Its IK
  rounded to whole mm several times and then cut off the servo position's fraction. That put the
  feet up to 1.2 mm from where the gait wanted them, now 0.5. The standing pose moved by 1 or 2
  units, and the dance's `STAND` is 1 mm lower, to stay inside the leg's reach. Not walked on the
  robot yet.
- Before the first reading, range sensors count as "no obstacle". Smalltalk would fail comparing nil.
- A range reading the sensor marks invalid counts as "nothing there" (`RangeSensor.OUT_OF_RANGE`,
  1300 mm, raw and averaged). The head now checks each VL53L1X's range status and reports
  `0xFFFF` (`RANGE_NO_TARGET` in `head/main.py`); the old head firmware passed the bad distance on,
  usually 0, so 0 counts the same. Facing open space on 2026-12-19 the front sensor read 0 on 59%
  of cycles, which averaged under the 250 mm obstacle threshold. The Smalltalk used the number as
  it came. The sim reports `0xFFFF` for nothing in range too.
- `MISSION-ENDED` before any mission is ignored.
- Low voltage ends a run only after `LOW_VOLTAGE_READINGS` (3) low readings in a row, about 6 s
  across three servos; a good reading starts the count again, a failed read changes nothing. The
  Smalltalk stopped on the first: a single 9.4 V reading on wall power ended two runs (2026-12-15).
  High temperature still ends it at once.
- A failed read of the power board keeps the last power source and button state. The Smalltalk
  took a failed read as "battery" and "not pressed".
- The servo positions read at the start of each pose transition come from one USB2AX Sync Read
  (task 15), about 4.6 ms for 16 servos, with a single read for any servo it misses. The Smalltalk
  read them one at a time, about 40 ms. The same positions either way.
- Each mission cycle also reads the seven vertical-axis servos (the coxas, the head yaw and the
  tail: `Roz.AXIS_SERVO_IDS`) in one Sync Read of position, speed and load, about 2.5 ms, for the
  cycle log's `ax`, the stuck event (each one's position less its goal, and load) and the scan (how
  far the head yaw got). Something pressing sideways or along the body shows on these (Jon,
  2026-12-20). Nothing decides on them yet. The Smalltalk read no loads.
- The standing pose is computed: it is the IK pose with the robot not moving and the body level
  and centred, which is exactly where the gait starts. The Smalltalk used a hand-set pose
  (`623 402 447 578 446 567 446 649 456 571 445 566`) and jumped from it into the gait in one
  20 ms frame, by up to ~50 servo units.
- Missions end by finishing the step, lying down and turning torque off (see Run flow). The
  Smalltalk stopped where it was and left the servos holding the pose; between URC missions it
  stood and waited, where this waits lying down and stands up when the mission starts.
- The control loop runs on a fixed 20 ms grid. The Smalltalk slept "20 ms minus the work" each
  cycle, which ran at about 21 ms on the Pi (each sleep overshoots), so the gait was ~5% slow.
- Quick Trip no longer writes heading, delta heading and distance to zone to the text log every
  cycle (five lines per cycle while turning), which meant about 100 SD card appends a second. The
  same values are in the cycle log (`heading`, `yaw`, `pos`, `tgt_pos`).
- Telemetry leaves out `rv` until a voltage has been read, because the URC formats it with
  `{:.1f}`. Positions are rounded to 0.1 mm to stay well under the 250-byte ESP-NOW limit
  (which no longer applies: Roz uses only the web URC since 2026-12-22).
- Headings wrap (task 6a). `average_yaw` averages the last 10 yaw readings as unit vectors, and
  `steer_towards` and Quick Trip's turn-around wrap heading differences into -180..180
  (`support.heading_difference`, `mean_heading`). The Smalltalk used plain numbers, so near north
  readings of 359 and 1 averaged to about 180, and heading 359 against a desired 1 steered at full
  speed the long way round. Quick Trip started facing north took a nonsense start heading.
- Dead reckoning (task 6b) counts `forward_speed / push_step_count` per gait step: each foot pushes
  its stride (`forward_speed`) over half the gait cycle and the diagonal pairs take turns, so the
  body moves 2 x `forward_speed` per gait cycle (2.5 x per second for the 40-step Amble). The
  Smalltalk used `forward_speed * 2` per second of wall time, 20% short; the bench runs of
  2026-12-15 (old scale) show dead reckoning at 0.80-0.82 of the gait's distance. Quick Trip
  still aims for 4.63 m by default, but now 4.63 m of gait distance, where it used to walk about
  5.8 m of gait distance (less with slip); `--trip-mm` sets the length.
- Wander's front-obstacle turn direction: the Smalltalk turned away from a side under the side
  threshold, else at random. In a corner with the side wall just over the threshold, it could
  turn left, re-trigger, then turn right into the corner and go 200 degrees round (sim run
  2026-12-15 14:12:24). Now it turns the same way as the last turn if the front re-triggers
  within 3 s of it ending, and otherwise, with neither side under the threshold, toward the side
  with at least 150 mm more room (side plus 45-degree readings, capped at 1300). Random only when
  the room is about even. Each turn logs why (`Front obstacle: turning left, more room ...`).
- Wander's front-obstacle turn lasts until the front reads `FRONT_SENSOR_CLEAR_OBSTACLE` (300 mm),
  not just past the 250 mm trigger (hysteresis, task 3). The Smalltalk defined the constant but
  ended the turn at 250, so a front reading hovering near it flipped between walking and a new
  turn. The 45-degree sensors keep the 250 mm threshold (walking veers away from them).
- Exploring openings (new behaviour, Jon): while Wander walks along a wall (a side reading under
  600 mm for 500 mm of walking) and the wall opens up (over 1000 mm, or out of range, for at least
  300 mm of walking, so the gap fits Roz), it flips a coin when the far edge comes into view (or
  after 700 mm open), which puts the body near the middle of a doorway: heads, it turns 90 degrees into the opening
  (state `Explore Opening`, decision `explore`); tails, it walks on. One flip per opening; the
  wall has to come back first. `navigators.OpeningWatch`; the odds are `EXPLORE_CHANCE`.
- Stuck detection (task 8, new behaviour): Wander and Quick Trip watch for walking in place,
  turning in place that doesn't turn, an avoidance loop that goes nowhere (avoidance turns, front
  and side, over and over, with the heading and the front holding still) and a veer away from a side
  obstacle that doesn't turn (`stuck.py`) and, when stuck, scan 270 degrees with the
  head (`scan.py`), back up or sidestep (each watched by the flow), turn to the widest gap the body
  fits through and hand back (Quick Trip walks a 300 mm detour first). See task 8 in the work list.
  Dead reckoning now adds the sideways motion (`side_speed`, positive right: checked on the robot 2026-12-16), and goes back
  to where Roz was when it's judged stuck. `RobotTail` bends its last segment sideways while turning in
  place (toward the inside of the turn) and while stepping sideways (toward the trailing side); `CURL_UNITS` is None (off) on the robot until checked, and the sim turns it on. The
  head yaw follows `RobotHead.yaw_position`, which only the scan moves; it stays at 511 otherwise. States show as `Stuck: ...` in the cycle log and the
  telemetry, with decision `stuck`. `--no-stuck` turns it off. Caught again at the same trap (within
  400 mm of where an earlier escape started), the escape turns somewhere new: the final turn keeps
  40 degrees away from the headings it turned to there before, unless there is nowhere else (Jon,
  2026-12-20: a chair leg caught Roz four times running, backing up each time with the back of the
  head hooked on it).
- Shoulder whiskers (task 8a, new, for switches not fitted yet): `WhiskerSensor` reads the power
  board's registers 32-33 (GPIO_A5 left, A6 right; pressed reads 0) every 5 cycles. Two pressed
  reads in a row while walking is a stuck call on that side at once (`Stuck (...): left whisker
  touched`), and the escape backs away from that side first; the whisker letting go during a move
  that moved 60 mm frees Roz. A side is ignored while the head is turned more than 30 degrees
  toward it, and for 6 reads after. Nothing fitted, the pins read open and this never fires. The
  sim has a lever on each side (`SimParams.whiskers`) and the cycle log has `wh`.
- Each mission stands up with every motion variable at rest: the body offsets and angles, the speeds,
  the head yaw and the tail's curl (`Roz.centre_head_and_body`). A mission ended mid-scan used to
  leave the body IK shifted (forward_offset -75) and the head turned for the next one (2026-12-20 19:29).
  The Smalltalk had no scan.
- Measured joint limits (new, 2026-12-22): `tools/calibrate_limits.py` guides Jon joint by joint
  on the stand (every servo limp, each joint moved by hand to both ends). `roz/joint_limits.json`
  (measured 2026-12-22) replaces the estimates in `JOINT_DEFINITIONS`, `margin` (10 units) inside,
  so the IK and the head and tail clamp short of them; with no file, the estimates as before (the
  kinematics tests always use the estimates). Its interference tables give a joint's stops on a
  grid of other joints' positions (head yaw against head pitch and a front coxa, the front coxas
  against the head, tail base and rear coxas, tail end against tail base and a rear coxa, a front
  coxa against the rear coxa and femur on its side and the reverse), interpolated between them;
  they only warn for now (the IK tests log a pose that would collide). `MeasuredLimitsTests`
  checks the walking motions and the IK tests against them. Walking at full speed with the
  hardest steer (0.75) brings a front coxa and the rear one on its side within a couple of units
  of touching; the gait is the Smalltalk's, so it is left as it is.
- Bus writes time out after 0.2 s (`BioloidInterface.WRITE_TIMEOUT_S`; a write normally takes about
  1 ms) and raise `BusError.STUCK`. On 2026-12-22 the USB2AX stopped taking data (even on a freshly
  opened port; a replug with the Pi shut down fixed it) and the first write blocked forever: Roz
  hung at the mission start while the URC showed the mission running. Now the interface is marked
  stuck, Roz doesn't stand up or lie down, does no bus work, and its telemetry says
  `nav: USB2AX stuck` on the run screen until the URC ends the mission. The Smalltalk had no write
  timeout either.
- The IK Tests category (new, Jon, 2026-12-22): Stretching, Range Sweep and Dancing pose the body,
  head and tail while standing with the feet planted (`navigators.PoseNavigator`, poses as
  `BodyPose` in body terms). To do that, the body IK now applies `Orientation.height_offset`
  (+ raises the body), which the Smalltalk defined but never used; `RobotHead.pitch_position` sets
  Head Pitch (the Smalltalk held it at 511); `RobotTail.base_offset` and `end_offset` move the tail
  segments. Head pitch + is up and tail base + is right, like tail end (Range Sweep on video,
  2026-12-22; the roll, pitch and yaw signs from the IK maths checked out too). All are zero outside the IK tests, so walking is unchanged, and
  `centre_head_and_body` resets them. `RobotJoint.clamped` and `RozLeg.out_of_reach` record when
  the last IK hit a joint limit or asked for a foot the leg can't reach; the IK tests log it. The
  joint limits are still the estimates in `JOINT_DEFINITIONS`.
- Body IK limits (new, 2026-12-22): `roz/bodylimits.py` sweeps each body axis from standing until a
  joint reaches its measured stop (less the margin), an interference table flags a collision, a
  leg comes within 5 mm of straight or folded (`RozLeg.reach`, the hip-to-foot distance the last IK
  used), or a hip, the tail (Tail End pivot or tip) or the nose comes within 10 mm of the floor. The IK
  itself doesn't know about the floor; the coxa servos' bottoms are the lowest part of Roz but the
  feet, about 55 mm off the floor standing, and both tail servos are at their height (Jon). Pitching the nose up drops the tail tip,
  322 mm behind the centre, much faster than the hips, so the Limit Sweep mission (IK Tests) curls
  the tail up first for its pitch and height moves (`bodylimits.CURLED_TAIL_UNITS`: like the lying
  pose's curl, which standing would put the tail end into the RR leg). Nose down or crouched, the
  nose meets the floor long before the legs run out (Jon), so every Limit Sweep pose raises the head
  as far as it needs (`bodylimits.lift_head`; the head's geometry from Jon). It goes
  to each limit, worked out at the start from Roz's own limits, and logs what sets each one.
- Look Limits (new, 2026-12-25, IK Tests): how far Roz can look to the side with the feet planted,
  for the future front camera and for pointing a side range sensor back over the shoulder (that
  takes 90 degrees of body yaw + head yaw). Each side: the head alone, then with the body twisted,
  then with the body shifted forward first, each the furthest the measured limits allow
  (`bodylimits.best_look`, worked out at the start) and logged with what stops it. In the maths
  the head stops at the front coxa on that side (the interference tables), and twisting the body
  swings that coxa into the head, so the twist alone gains only ~4 degrees (46-47 to 50);
  shifting the body forward 45-60 mm swings the coxas back and allows 63 right and 65 left (body
  yaw 16-20, head 43-49): the side sensor about 25 degrees short of straight back. On the robot
  (Jon, 2026-12-25) that left the body nowhere near its own yaw and shift limits, so the third look
  now steps that side's front foot 100 mm back first (`bodylimits.foot_look`: the body shifted 40
  mm back and 20 mm away over the other three feet, the foot lifted 30 mm, moved, put down), which
  swings its coxa back out of the head's way: 75 right and 76 left (body yaw 24, its own limit
  near 25, head 51-52), the side sensor 14-15 short of straight back; then the foot steps back.
  `BodyPose.foot_leg` says which leg the foot fields move (LF, the dance's, unless given). Worked
  out before Roz stands (`prepare`). `tools/bodylimits.py` prints the same.
  The head lifted a little rides over that coxa servo with the femur about level (Jon: 10-15
  degrees more), so each look also tries Head Pitch +10/20/30 (`LOOK_PITCHES`; a lift must gain
  `LOOK_LIFT_GAIN`, 3 degrees), lifting before the turn and lowering after it. The tables can't
  show it yet (Head Pitch rows only at 445, 702, 958): re-measure with
  `tools/calibrate_limits.py --stage interference --table "Head Yaw" --values "Head Pitch=511,545,580,620"
  --hold "LF Femur" --hold "RF Femur"` (24 positions, the femur held at standing, ~8 degrees below
  level). Re-measured 2026-12-25 (wires re-routed; Head Yaw's own stops now 250-775): lifted 20-30
  degrees the head clears the coxa servos almost entirely, and level is its tightest pitch. Looks
  in the maths: head alone 73 (lifted 20), twisted 83-86 (body 18, lifted 30), front foot back
  97-98 (body 24, head 73-74, lifted 20): the side sensor 7-8 past straight back.
  Level being the tightest pitch, the dance's fit now checks each move as well as its end pose
  (a quarter, half, three quarters of the way and where the head pitch crosses a measured row):
  the head bob, turned, goes from pitched up to down through level, into the coxa; the third
  head bob left now turns 38 of its 60.
  The tables were measured with the front femurs held at standing, and the body IK moves them:
  I'm Roz's "Look around" (leaned 70 mm forward, pitched 10 nose down, 20 down) raised them ~80
  units, and the head, turned 60, hit the leg with the tables clear (2026-12-26). So
  `bodylimits.held_problems` counts a joint held for a table (`held` in its points) raised more
  than `HELD_TOLERANCE` (35 units) past standing, with the table's joint turned more than
  `HELD_TOWARD_DEG` (25) toward its tight side, as outside the tables: a problem. Pitch nose down
  raises the front femurs most (pitch -10 alone, ~75 units); leaning forward hardly at all. Measuring
  a raised-femur layer (the femur a third blocker) would give that room back. The dance's fit also
  keeps `TABLE_GAP` (15 units) more inside the tables (`JointLimits.table_margin`: its moves are fast
  pops; "Laser eyes" touched the LF coxa 15 units from the measured edge) and `HELD_SLACK` inside
  the femur rule. "Step step"/"Look around" now lean forward, barely pitched, and each intro
  "Ro-oz!" rises out of its dip into the look.

- Dances (new, 2026-12-22): the Dances category's "I'm Roz" dances to Jon's song, which the phone
  plays (the web URC's `js/song.js`, `songs/songs.json`). The dance (`roz/dances.py`) follows the
  run clock from the tap that starts the song (`Robot.run_seconds`); `offset_ms` in `songs.json`
  shifts the song against Roz. Its key poses are fitted to Roz's limits before Roz stands up, a
  governor keeps every servo within what it can do each cycle, and in the breakdown the LF leg is
  raised in joint space (`RozLeg.raised`) and waved, the body shifted over the other three feet
  (`bodylimits` checks the balance). The whole story, the open sync question and the analysis
  tools: the note "Roz Dance And Look Limits" in Jon's knowledge graph. The mp3 isn't in git: copy
  it into `urc-large/web/songs/`.