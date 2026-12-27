# Roz work list (for Claude Code sessions)

Updated 2026-12-22: see "IK tests and joint limits" just below, then "Where we left off". (The plan below was written 2026-12-14, at commit 5825c18.) Current focus: **reliable walking on the current hardware.** Mapping, the remote UI and the next-gen hardware come after.

Background and reasoning live in the planning docs:
- Roz walking reliability (test runs, metrics, failure modes)
- Roz mapping design (a copy is in `docs/mapping-design.md`)
- Roz next-gen hardware notes

## IK tests and joint limits (2026-12-22)

Done (commits d05e67f, c609704, d361fca, and the calibration):
- **IK Tests category:** Stretching, Range Sweep and Dancing pose the body, head and tail with the
  feet planted. All three ran on the robot. Range Sweep confirmed every sign: roll + lowers the
  right side, pitch + raises the nose, yaw + twists right, head pitch + is up, tail base + is right.
- **Bus noise found and fixed:** the old Tail End servo's motor corrupted bus packets under load
  (lost head reads in the IK tests). `tools/tailnoise.py --push` measured it; a new cable and the
  other socket made no difference; a spare servo (renumbered from 12 to 15) is clean.
- **Stuck USB2AX:** bus writes time out after 0.2 s; a stuck USB2AX shows "USB2AX stuck" on the
  run screen instead of a silent hang. Fix: shut the Pi down, replug it.
- **Calibrate Limits tool:** `tools/calibrate_limits.py` (see its docstring).
- **Full calibration (2026-12-22):** all 16 joints' own stops and 14 interference tables, in
  `python/roz/joint_limits.json`; Roz uses them in place of the estimates. Head yaw depends on
  head pitch (pitched right up, the brackets allow almost no yaw) as well as the front coxas; the
  tail end on the tail base; a front leg swung back meets the rear one swung forward, worst with
  the femurs level. The walking gait and the IK tests stay inside every stop (Range Sweep's head
  down cut from 30 to 20 degrees: it only tilts ~21 down); full speed with the hardest steer
  brings a front and rear coxa within a couple of units of touching (left as it is).

Next, in order:
1. **Body IK limits: the sim half done (2026-12-22).** `python3 tools/bodylimits.py` (in
   `python/`) prints each axis alone and the pairs (pitch with height and with forward, roll with
   sideways, yaw with forward). Alone, from standing: roll and pitch about +-18-19 degrees, yaw +-25;
   forward and back 93, sideways 61, up 44 and down 45 mm. Nearly every limit is a leg near full
   stretch, not a joint stop. Heights from Jon: the bottom plane (coxa and tail servo bottoms)
   stands about 55 mm up, the nose 95 (40 above the bottom plane). Down is set by the bottom plane
   nearing the floor; nose down by the nose (-17 with the head level; the Limit Sweep raises the
   head, 9 degrees at -19.5, and the legs set the limit); nose up by the tail (+8 straight, +12.5
   curled: `bodylimits.CURLED_TAIL_UNITS`).
   **On the robot, next:** the new Limit
   Sweep mission (IK Tests) goes to each limit and some pair corners, slowly, with the tail curled
   for pitch and height and the head raised as needed, logging what sets each end:
   watch for slipping feet, tipping, the body, nose or tail touching. Then the IK tests' poses, and later
   body sway in the gait, stay inside the limits.
2. **Look Limits: written, not yet run on the robot (2026-12-25).** A new IK Tests mission: how
   far Roz can look sideways with the feet planted (body yaw + head yaw), for the future front
   camera and for a side sensor looking over the shoulder (needs 90). In the maths: head alone
   46-47, twisted 50, shifted forward 45-60 mm and twisted 63-65, each limited by the head meeting
   the front coxa on that side (the interference tables, a 3x3 grid, so the robot may differ).
   On the robot: watch for the head touching the front leg and for slipping feet; if the tables
   are the limit, a finer Head Yaw table around those coxa positions may give more.
   First run (2026-12-25): the body went nowhere near its yaw or shift limits (the head-coxa
   tables stop it first). Now the third look steps that side's front foot 100 mm back first,
   swinging its coxa out of the head's way: 75-76 in the maths (body yaw 24). To run: watch the
   step (the body tipping with the foot up) and the head against the front leg.
   Ran well (16:00): 75/76, no warnings. Next: the head lifted a little goes over the coxa
   servo (Jon). Re-measure the Head Yaw tables with Head Pitch rows 511/545/580/620 and the front
   femurs held (command in python/README.md, 24 positions on the stand), copy
   ~/roz-calibration/joint_limits.json into the repo, then run Look Limits again (it tries
   head pitch +10/20/30 by itself). Re-measured (and Head Yaw's own stops, 250-775) and copied
   in: 97-98 in the maths with the foot back. To run on the robot. Odd point to re-check: RF at
   Head Pitch 545 with the coxa forward (705) measured 397, tighter than 580's 531.
   Ran on the robot 2026-12-25 16:42: 97/98, no warnings. 2026-12-26: I'm Roz's "Look around"
   hit the front leg (the lean raised the femurs past where the tables held them) and "Laser
   eyes" touched it: the raised-femur rule and the dance's TABLE_GAP (python/README.md), the lunge
   and the intro "Ro-oz!" reshaped. Ran 07:03: "Laser eyes" fixed; "Look around" left still hits.
   The femur was near level (432-435, under the rule), the head sent to 716 reached 733 and
   stopped there (load 560): the table, sampled only at LF Coxa 559 and 792, interpolates the edge
   at ~764 for the lunge's ~696. Next, when back on it:
   - Measure the Head Yaw tables at the lunge's coxa positions, all 7 Head Pitch rows, femurs held
     (14 points): `--stage interference --table "Head Yaw" --values "LF Coxa=700" --values
     "RF Coxa=322" --hold "LF Femur" --hold "RF Femur"` (check the tool takes two --values first).
     Copy in, rerun the dance. Until then, maybe trim "Look around" to ~50.
   - The dance starts 6-7 s late (twice on 2026-12-26): the tap starts the song and the stand-up
     together, standing takes ~6 s, so Roz skips the intro to catch up. Plan: the dance stands Roz up
     at mission select (paused), so the tap starts only the moves and the song.
   - Optional: a raised-femur layer of the Head Yaw tables (the femur a third blocker; the tool would
     need holding a joint at a given position, not only standing): gives the lunge's pitch back.

## USB2AX (2026-12-26): the power-up stuck fixed in software; replacements later

The USB2AX stuck at most power-ups from 2026-12-22. Cause: its firmware v04 crashes when the
first packet it gets after starting is for the USB2AX itself (a SYNC_READ, or a read of id 253)
instead of one it passes to a servo (fixed upstream after v04: github.com/Xevel/usb2ax commit
b414efd). Roz's mission start began with a SYNC_READ (added 2026-12-20). Fix: the bus code reads
servo 1 as soon as it opens the port (`BioloidInterface.wake`). `tools/usb2ax_check.py` shows a
stuck one's state if it ever happens again.

- Later, a project of its own (Jon): build a few replacement USB2AXes (Roz has only the one; the
  hardware and firmware are open, github.com/Xevel/usb2ax). Only once there are spares, try
  firmware versions (v05 RC1 has the fix; v04 enters its bootloader when the port is opened at
  1200 baud and closed). Not on the only unit.

## Away from home: WiFi (2026-12-21): written, to install on the bench

Decided with Jon: built on Roz now, no longer waiting for Crawler's shared controller. Known
networks (WIRED, AREA52, CTI-ROBOTICS): Tailscale, so Roz is `http://roz-pi-zero:8080` on any of
them. None in range: Roz's own access point, the heartbeat green or cyan, `roz-wifi` over SSH to
add a network. Written and tested on the desktop (`python/network/`, `roz/network.py`, power board
firmware 3, `/urc/clock` in `urc-large/web`), described in `python/README.md` ("Networks").
Untested on the Pi. On the bench, at home:
- [ ] Copy `python/` (with `network/`) to `~/roz-py`, and `urc-large/web` to `~/urc-web` (the clock post).
- [ ] `cd ~/roz-py/network && sudo ./install.sh` (hostapd, dnsmasq; it asks for the access point's password).
- [ ] Tailscale: `curl -fsSL https://tailscale.com/install.sh | sh`, `sudo tailscale up` (Jon opens the
      link), and turn off key expiry for the Pi in the admin console.
- [ ] Flash the power board (firmware 3) with rshell; check the heartbeat is still red or blue.
- [ ] `sudo roz-wifi ap on`, reboot: the phone joins "Roz", the web URC at 192.168.4.1:8080, the
      heartbeat green (cyan on wall), and the log says `clock: phone` if the clock was out. The
      untested part is `roz-network` taking wlan0 from dhcpcd and wpa_supplicant: if hostapd fails,
      `journalctl -u roz-network`.
- [ ] `roz-wifi add` a test network (the phone's hotspot) `--reboot`, then `roz-wifi ap off`.
- [ ] A wrong password: the access point back within about a minute.
- [ ] Check tailscaled's CPU on core 0 during a stand run.

## Where we left off (2026-12-20, late): uncommitted work

Not committed, not on the Pi (all 188 tests pass):
- **Front-turn chain limit** (`RandomWalkNavigator.SAME_TURN_MAX = 180`): the same-way rule (a
  Python addition, 2026-12-15) now lasts at most 180 degrees in a row, then the turn goes by room
  again. The 20:31 basement Wander circled the laundry-room alcove left four times (-1407 degrees,
  205-254 s); at each lap's freezer stop (heading ~16-26) FL read ~250 and FR 1300, so room said
  right, but the rule forced left (Jon: "if it turned right instead of left, it could have
  escaped"). Test: `FrontTurnChainTests`. **Check before committing:** in the house sim it changed
  only seeds 1 and 12 of 21, both worse (blocked 97 to 173 s, 58 to 96); see whether that's the
  corner flip-flop coming back past 180 degrees. Chairs sim: no change (no pockets).
- **Same trap by time and facing too** (`Escape.REPEAT_HEADING = 45`): caught again within 15 s of
  the last escape, facing within 45 degrees of then, counts as the same trap. The three folding-chair
  hooks at 20:31 (9, 35, 56 s; video confirms, front left leg with the tube between it and the head)
  were 1.1-2.2 m apart by dead reckoning, so the place rule missed them. Sims: about neutral.
- **Standing-load snapshot**: the escape's stop now settles 200 ms, then stands 500 ms averaging
  the seven axis servos' loads, logged as `Escape: standing still 500 ms: loads ...` with the same
  snapshot taken after each stand-up (`Roz.take_standing_loads`, `standing_loads`). The house test
  moved to seed 0 (the extra half second changed seed 3's path; 11 of 12 seeds still leave).

What the 20:31 run's axis servo loads showed: walking, each coxa swings -80..+80% a step, and the
hooks don't stand out against the per-step norm. Standing at the stop, the LF coxa read -22, -32,
-37% at the three chair hooks against -8..-26 at other stops: a hint, muddied by the scan's body
shift (hence the snapshot). The head yaw servo reached its goals in every scan (within 7-10 units),
so the IMU's short head turns (-56..-71 for -89) are not the head being blocked.

Open question for Jon: the side-opening rule took an opening on the left at 171 s (2:52 in the
video) with the way ahead open (front 1100-1300). Explore only when the front is closing in, or
at random, or leave it?


**The basement Wanders (19:27 and 19:29)** and what came of them:
- Run 1: the metal folding chair's rear leg caught Roz four times running. Jon: a thin tube (much
  smaller than the chair legs upstairs) that the front never saw (it held at about 710 mm); backing
  up after the front leg hooked it, the back corner of the head hooked it too, and the escape turned
  the same way each time. Now an escape caught again within 400 mm of an earlier one turns at least
  40 degrees away from the headings it turned to there (chairs sim, 24 seeds: blocked 1257 s to
  1184, stuck calls 131 to 101). The sim's legs are 50 mm and always seen in a cone: it doesn't
  model the thin tube, so the real test is that chair again.
- Run 2: run 1 ended mid-scan and left the body shifted (forward_offset -75) and the head turned;
  run 2 walked like that, the front sensors on the floor. Now every mission stands up with every
  motion variable at zero (`Roz.centre_head_and_body`, which logs anything it had to reset).
- Every cycle now reads the coxas, head yaw and tail (position, speed, load) in one Sync Read, into
  the cycle log's `ax` and each stuck event: to see whether a hook shows which leg it is on (front
  coxa and head yaw against rear coxa and tail). Look at the numbers from a real hook, with video,
  before anything decides on them. Check the cycle time on the robot (`loop_ms`; about 6.5 ms
  median before, expect about 9).
- Of 28,656 cycles today, 12 went over 20 ms: 7 bus timeouts (mostly the head, a part reply), the
  old no-gap scan choice (fixed), two run starts, and two with no cause in the log (09:15: 21 and
  68 ms; garbage collection or the Pi, perhaps).

The afternoon's robot checklist is done, except the tail check. On the Pi: everything to commit
af7939f plus `RANGE_ROI`; the udev rule (`/dev/usb2ax`, ids 16d0:06a7 checked) and the new
`roz.service` are installed, and Roz logs `Servo bus on /dev/usb2ax`.
- **Power board firmware 2** (task 0), flashed with rshell: `power_traffic.py --seconds 600`, 30,000
  status reads among mission traffic, 0 failed, replies 1.16 ms median (2.3 max); the board answered
  every one. It saw 210 bad checksums in other devices' packets (about 1 in 700): it loses some
  bytes while busy right after a reply (the LED, garbage collection), as the next packets arrive.
  None of its own requests were hit; watch it if it ever is.
- **The user button** is on the GPIO_A4 header: the SENSORS screen shows PRESSED (step 4 done).
- **Head firmware 5** (task 4): on the head's `/sd` (it runs from the SD card; `/flash` has only a
  stub). After the first power-up it didn't answer the bus; it did after a reset, and on the next
  cold start, so not explained. If it comes back, Roz logs `ERROR reading the head firmware version`.
- **Card test** (task 4): the SPAD table's `bottom` half looks down (a card slid up from below
  showed there first, 433 mm against the top half's 719), so `RANGE_ROI` gives the front its `top`
  half; front left and front right too (mounted the same way, Jon). Against a wall at 955 mm the
  top half reads as steadily as the whole array (about 3.5 mm standard deviation), so the 15 ms
  timing budget stays.
- **Wander at 19:13** (filmed, kitchen tile, the chairs and the mat): short far-near-far front dips
  fell from 3-5 a minute (the four earlier floor runs) to 1.3, and those with the 45-degree sensors
  seeing nothing near from 2.7 to 0.7 a minute (one, beside a black object). The likely phantom the
  analysis flagged at 108 s of video was a real chair leg. Only 89 s of walking: count again on a
  longer run.
- **But the flow saw almost nothing tonight** (task 7): forward motion is on its Y axis, about 2.1
  counts per mm in the 09:15 run, 0.05 tonight, with SQUAL fine (median 71) and no reads dropped, so
  the flow gate let it vote. Two false stuck calls on open tile (episodes 3 and 4), the escape's moves
  "blocked" with nothing near. Suspects: the evening light (the shutter is at its maximum on this
  tile morning and evening), or the head: it sat about 5 degrees more nose-down than before (pitch
  median -5, same servo goal) after being moved by hand for the card test. Jon: try the flow on the
  basement floor (much more texture) before more on this; until then, expect false flow votes on the
  bright white kitchen tile.
- **The camera pane's clock** (step 5): the phone ran the old `camera.js` (no clock line, no
  `robot_ms` in the sidecar). Reload the URC page on the phone before the next run. Tonight's phone
  clock was within about 0.5 s of the Pi's.

**On the robot, next:**
1. The basement floor: a Wander there, for the flow (task 7) and a longer count of front dips; and
   the folding chair again, filmed, for the turn memory and the axis servos' loads in a hook.
2. The tail's curl turning in place (`CURL_UNITS` 240), against the inside rear leg, and walking on
   the black rug: not seen tonight.
3. When the hardware changes:
   - The Waveshare hub HAT: `python3 -m roz.tools syncread --soak 60` before and after; the Sync
     Read of 16 servos took about 4.6 ms on the Pi's own port.
   - The Nicla Vision on USB, behind the hub HAT (Jon, 2026-12-20: the camera's mount leaves its
     USB connector reachable, so not the UART). Read its ids with `udevadm` and fill in the
     `/dev/nicla` line in `99-roz-usb.rules`; check Roz still says `Servo bus on /dev/usb2ax`
     (`ttyACM0` can be either device now). Over the same cable the Pi can update the camera's
     script and firmware, so no laptop is needed for it: how (the OpenMV drive, its REPL, DFU for
     firmware) to work out then. Its process goes on core 2 (`cyclelog.CORE_PERCEPTION`).

Flashing the head and power board: USB storage is off on both; copy with
`rshell -p /dev/ttyACM0 --quiet "cp main.py ... /flash/"` (the head: `/sd/`) from the laptop.

**Next without the robot:** label the 09:15 run's front triggers from its video (task 3), so the
"both halves of the gait cycle" rule gets a real score, if the basement run still shows false front
turns. The analysis's "likely phantom" rule flagged a real chair leg tonight: worth checking it
against the labels too.

## Where we left off (2026-12-16, evening)

**Committed and pushed:** support for URC-LARGE's new SENSORS screen (the URC side is in
`../urc-large`, notes in its `docs/next-steps.md`). All 71 tests pass.
- `robot.py`: the URC can send `SENSORS-START` / `SENSORS-STOP` and `TORQUE {"on": bool}`.
  `run()` now waits in `wait_for_mission()`, which serves the screen while waiting.
  - It sends `sensors_packet()` at 10 Hz: ranges (averaged and raw), the IMU, flow, power,
    the button, and `pose`, the present positions of `POSE_SERVO_IDS` (the coxas, Head Yaw,
    Tail Base and Tail End: all that changes the outline seen from above).
  - It sends `servos_packet()` at 2 Hz: every servo's temperature, voltage and torque. It also
    sets `self.voltage`.
  - The two packets go out on separate passes of the loop.
  - `MISSION-STARTED` ends the screen.
- `set_torque(on)`: off is the broadcast torque-off. On reads every position first and writes it
  back as the goal, so torque comes on holding the present pose rather than driving to an old
  goal.
- The receive thread only sets flags (`sensors_streaming`, `pending_torque`); the main thread
  does all the bus work.
- `sim.py`: the fake bus reports torque enable. `urc.py`: its docstring lists the new packets.
- Tests: `test_sensors_screen_packets`, `test_torque_on_holds_the_present_pose` and
  `test_wait_for_mission_serves_the_sensors_screen`. The worst-case packets are under 250 bytes.

**To check on the robot** (with the URC's SENSORS screen open): that torque-on doesn't jump; that
the IMU numbers are degrees; which way the flow axes go; and whether the URC's posed drawing
matches. That includes which way Head Yaw and the tail bends turn it (the same open question as
task 8), and whether the fixed 107.7 mm foot reach looks wrong lying down. If it does, add the
femur and tibia positions to `pose`.

## Where we left off (2026-12-15, evening)

Everything is committed and pushed. Done today, without the robot: the run timeline viewer (task 1a/17: live at 10 FPS, the map with Roz posed from the servo goals, follow Roz, replay at 1–10×), the analysis script (task 2), the heading wrap (6a), the dead-reckoning scale (6b), the 2D sim with Roz's real footprint and four worlds (20a), and stuck detection and escape (8). Wander also turns toward the open side in corners and flips a coin to explore openings in a wall it's following (see `python/README.md`).

**Needs the robot** (details under each task):
- Task 8: which way Head Yaw turns the head (the first scan's summary says if `YAW_SIGN` looks reversed); which way a positive `side_speed` moves the body; which way a higher Tail End bends the tail, then set `RobotTail.CURL_UNITS`; the blocked-walk run on the floor; whether legs in the air on the stand count as stuck (use `--no-stuck` on the stand until then).
- Task 2's floor runs for the baseline; tasks 6, 6c and 7.

**Mapping waits for the OAK-D Lite** (decided 2026-12-15; update 2026-12-19/20: the OAK stays on Crawler, and Roz may later get a Nicla Vision camera, on USB behind the hub HAT, not yet planned work). Doorway-crossing detection from the side ToF "squeeze" only works crossing square on; at 45° it largely vanishes, so exits, crossings and room bookkeeping wait for depth. Jon may fit the OAK-D Lite to the current robot, in place of 3 of the 5 laser range sensors. To check then: a powered hub or a USB Y-cable with separate 5 V for the OAK (the Pi Zero 2 W has one USB port and the USB2AX is on it; watch for back-feeding, and keep the grounds common); USB 2 bandwidth (fine for depth reduced on the camera). In code, synthesise virtual F/FL/FR ranges from the depth image so the navigators, stuck detection and the viewer keep working. The short-term "trap memory" idea was set aside: the design says obstacles aren't mapped.

**Next without the robot:** task 3 (pitch-aware obstacle filtering: the sim's stumbles already cause phantom front turns, and the viewer flags them), a faster-than-real-time sim mode, or task 0. To score stuck detection and the escape in the sim: `cd python && python3 tools/evalstuck.py chairs Wander 300 4` (see its docstring).

Work top to bottom. Each task lists what "done" means. Re-run the test runs after every behaviour change and compare against the baseline.

---

## Phase 0: Code review

### 0. Review the power board MicroPython code
Same once-over the head code got (the two share the Bioloid bus device code, so port the head's fixes across where they apply). Already spotted:
- `handleWrite` does nothing and sends no status packet; with status return level 2, any WRITE from the Pi will time out waiting for a reply. The head's fixed `handleWrite` is the model.
- `sendErrorResponse` leaves the error byte out of the checksum (`crc = POWER_BOARD_ID + 2`); the head version includes it.
- `handleRead` calls `gc.collect()` on every read, adding latency to each bus reply; the head moved this to a timer.
- `update()` reads packets with blocking `readinto` loops (including a spin waiting for the rest of a packet); the head now processes bytes as they arrive and services the bus between sensor reads.
- Control table says Return Delay Time 250 (500 µs); the head uses 0.
- `enterShutdownState` calls `self.timer.deinit()`, but `PowerBoard` has no `timer`. The exception handler then forces the gate pin high while the button is still held, so the board may latch itself back on. (The shutdown path has never been used.)
- The exception handler always forces the gate high: a crash keeps Roz powered with no way off but the slide switch.
- Cell 1–3 voltage registers exist but are never filled in.
- Minor: the power-down fade sets brightness to 1 instead of decrementing; `cycleCount = True` should be an increment.
**Done when:** the issues above are fixed or consciously left, bus reads and writes to the power board work reliably at the control loop rate (`CYCLE_TIME_MS` = 20, i.e. 50 Hz), and any other bugs found are fixed.

**Status (2026-12-20): firmware 2 built and tested on the desktop, not yet flashed.** The list above was fixed on 2026-12-15 (commit 7677707, uploaded then; button and Pi bus tests not done), except the cell voltage registers, which stay unused. Firmware 2 brings the head's firmware 4 bus fixes across (the same failures were waiting here, unseen only because the Pi reads this board just for the URC's SENSORS screen, never in the control loop):
- `Packet.py` is now a copy of the head's: about 15 us a byte in native code instead of about 70 (every board parses all the bus traffic), and FF FF restarts a packet, so a damaged byte no longer swallows up to 250 bytes (the head lost 1-3 cycles of reads that way).
- `update()` reads everything waiting in one `readinto`, and the UART buffer is 1000 bytes (was 256).
- Garbage is collected right after a reply every 200 ms (or 300 ms overdue), not on a free-running 1 s timer.
- Registers 35-36: reads answered and bad checksums seen (as the head's 56-57).
- The Pi keeps the last power source and button state on a failed read (it read as battery, not pressed).
`python/tests/test_power_board.py` runs `main.py`'s bus device with stubbed hardware (the old firmware fails five of its seven tests). To do on the robot: flash (`main.py`, `Packet.py`), then `python3 tools/power_traffic.py --seconds 600` on the Pi with Roz stopped: 0 failures, and the board's bad-checksum count says whether the status LED's writes lose bytes (a suspicion: NeoPixel writes may block interrupts for about 30 us, against a byte every 10 us).

---

## Phase 1: Measure first

### 1. Per-cycle data log
Today `log.py` writes text lines to `logs/YYYY-MM-DD-roz.log` on the SD card, opening and appending the file on every call. Quick Trip logs two lines every 20 ms cycle, so walking means about 100 SD appends a second (card wear, and timing jitter in the loop), and there is no structured per-cycle record.
- Add a separate structured cycle log (one record per cycle, e.g. CSV or JSON lines): time, gait step, commanded forward/side/rotation speed, servo goal positions, head pitch/roll/yaw, flow X/Y, the five raw and averaged ranges, navigator state and avoidance decision.
- Buffer it in RAM and stream it to the desktop at home; write to the card only in large, infrequent chunks when offline.
- Move the per-cycle text log lines (heading, distance to zone) to the cycle log.
- Log only while a mission runs (decided 2026-12-18). Missions start from the URC, which sets the Pi's clock when it connects (the Pi has no RTC), so every run log has wall-clock time. Outside missions, keep only a 30–60 s in-RAM ring buffer of recent cycles, written out after a fall, brownout or crash, plus a small persistent power event log (boots, shutdowns, low-battery cutoffs, servo rail drops, brownouts) stamped with a boot ID and monotonic time.
**Done when:** a walking run produces one cycle log with all of these on the desktop, and the text log only gets events.

### 1a. Run timeline viewer, first version
A first cut of task 17, built straight after the cycle log so the log format and the viewer settle together. Full spec under task 17; this version keeps only:
- A single self-contained HTML page on the desktop that opens a run's cycle log and text log with a file picker (no server).
- One row per second, time running down the page; click a row to expand it into its individual cycles (about 50).
- Lanes: navigator and mission state as coloured spans; text log events and avoidance decisions as markers; the five forward ranges (min and max per second, with the obstacle threshold marked); head pitch; heading; commanded forward and rotation speed.
- Click any cycle for a detail panel listing every logged value at that cycle.
Left for later (task 17): video sync, lane filtering, jump-to-next-event, a runs list, map events.
Can be built without the robot, in this order:
1. Write down the cycle log format first (field names, units, one JSON object per line), as a short spec file in the repo, so task 1's logger and this viewer share it.
2. Write a small generator that produces realistic sample logs in that format: a Quick Trip-style run of a few minutes with trot pitch rocking (about 0.8 s per gait cycle), forward ranges that dip below the obstacle threshold at the bottom of each rock near a wall, one phantom-obstacle avoidance turn, navigator state changes and some text log events. Commit a sample log as a test fixture.
3. Build the viewer against the samples. Also load an existing text log from a real past run, if one is available, to check that parsing works on real data.
4. Once task 1 runs on the robot, check the viewer against a real cycle log and adjust.
**Done when:** a Quick Trip run opens in the viewer, and the phantom-obstacle turn (head pitch rocking, forward ranges dipping below the threshold, the avoidance turn that follows) is easy to find and read.
**Status (2026-12-15):** steps 1 to 3 done; step 4 partly. `viewer/timeline.html` opens cycle logs and text logs (alone or together). `viewer/make_sample_log.py` writes a Random Walk sample with the phantom turn (in `viewer/samples/`), since only Random Walk avoids obstacles. It has been checked against the Smalltalk and Python text logs, and against the first real cycle logs (`logs/runs/2026-12-15_*`). Those were bench runs on a test stand, with a hand as the obstacle, so a real phantom-obstacle run on the floor is still to check.

### 2. Define the test runs and record a baseline
Runs: 3 m straight walk, 90° turn in place, chair course (chair legs in the path), a change between the house's floor types, blocked walk (nose against a wall).
Metrics: heading drift per metre, distance achieved vs commanded, snags per run, stuck episodes (detected vs missed), false forward-obstacle detections, body pitch/roll swing per gait cycle, runs completed without intervention.
**Done when:** a script runs the analysis on a log and prints the metrics, and baseline numbers are saved.
**Status (2026-12-15):** the script is done: `python3 -m roz.analyse logs/runs/` (`--markdown` for a baseline table). It measures everything above except snags, stuck episodes and runs completed, which come from a `.notes.json` beside each run until tasks 8 and 10 can detect them; the notes also carry the tape-measured distance for "achieved vs commanded". False forward detections use the viewer's suspected-phantom rule. Heading drift is measured on stretches walked with rot 0, per commanded metre. Still to do: the floor runs, then save the baseline. The first bench runs already show dead reckoning at about 1.64× the commanded distance, as task 6b predicts.

---

## Phase 2: Quick fixes

### 3. Pitch-aware obstacle filtering (Python)
The trot rocks the head down, the forward ToF sees the floor, and Roz turns away from a phantom obstacle (visible in the Smalltalk video at about 24.9 s). Head pitch is already in the head control table.
- Reject forward readings that match the floor distance expected for the current head height and pitch.
- Only act on an obstacle that persists across both halves of the gait cycle.
- Add hysteresis: `FRONT_SENSOR_CLEAR_OBSTACLE` (300) is defined but unused. Obstacle avoidance exits as soon as the range is back above 250, so a reading hovering near 250 flips between avoiding and walking. Use 300 to clear.
**Done when:** false forward detections and heading drift per metre drop clearly against the baseline.

**Status (2026-12-20): the hysteresis is done; the floor model doesn't match the real runs, so task 4 first.** Avoidance now turns until the front reads 300 (`handle_obstacle_avoidance`). In the house sim, 12 seeds of 2 minutes: 30% fewer front-obstacle turns (247 to 173), about half the bumps, every seed through a doorway (11 of 12 before), the same median time. The other two ideas, checked against the four floor runs (16,000 walking cycles, 85 front triggers):
- *The floor at the distance pitch predicts:* not what happens. Close front readings (under 300) come at about the same rate at every pitch from -23 to +19 degrees, and the sim's stumble model (the floor at `head_height / sin(down)`) doesn't show in them. The clearest false turns (09:15 run, 230.8-232.5 s: five triggers in 2 s on open tile, frame checked on the video) read 44-296 mm, too near for the floor, and only on the front sensor (the 45-degree ones mostly read 900-1300), flipping between nothing and near twice a gait cycle at the nose-down point. Something the full 27-degree cone sees as the head dips: the robot's own legs or the floor right under the nose. The ROI (task 4) may take them away at the source.
- *Both halves of the gait cycle:* a rule of "the front's highest raw reading over the last 20 cycles is under 350" kept 56 of the 76 triggers that stayed and none of the 9 that vanished within 0.3 s, with a median delay of 2 cycles. Of the 20 it would drop, some were false too (two in the open-tile cluster), but a real obstacle that sometimes reads "nothing" would be walked into. Label the triggers from the video before it goes in, and only if the ROI leaves false triggers.

### 4. Head firmware: restrict forward ToF region of interest
The head uses the full 16×16 SPAD array (27° cone). Set the front sensor (and probably front-left/front-right) to the upper half: 16 wide × 8 tall.
- The lens inverts the array, so "upper" rows may look down. Verify: aim at a wall, slide a card up from below; if it registers early, flip the ROI centre.
- Check the 15 ms timing budget still gives stable readings with the smaller ROI; increase if not.
**Done when:** the card test confirms direction and the forward sensor no longer sees the floor at normal head pitch.

**Status (2026-12-20, evening): head firmware 5 flashed; card test done, the front and 45-degree sensors use the `top` half (see "Where we left off").** Built and tested on the desktop first: Registers 58-67 hold each range sensor's ROI (centre SPAD and size, as the VL53L1X keeps them); the head sets a changed one before the sensor's next read and refuses one that doesn't fit on the array (`roi_fits`). It starts with the whole array, as before. The driver's `set_roi` (from ST's ULD) moves the centre back to 199 whenever a side is over 10 SPADs, so a 16 x 8 half was impossible through it; `set_roi_centre_and_size` keeps it. The SPAD numbering checks against ST's people-counting halves (167, 231); the 16 x 8 halves are `top` 195 and `bottom` 60 (`roz/roi.py`), named for the SPAD table, not where they look. `Roz.RANGE_ROI` sets them at start-up (empty for now), the run header records any ROI that isn't the whole array as `range_roi`, and `tools/range_roi.py` is the card test (robot checklist step 6). `tests/test_head_roi.py` runs the head's ROI handling with stand-ins for its hardware.

### 5. Head firmware: publish optical flow surface quality
Only accumulated flow X/Y is published today. Add the PMW3901 surface quality (SQUAL) as a new control table register.
**Done when:** the Pi logs SQUAL alongside flow X/Y.

**Status (2026-12-20): built, flashed, not yet seen in a mission log.** Head firmware version 2 publishes the last read's SQUAL and shutter, and running counts of flow reads and of reads rejected for SQUAL 25 or less (registers 47-51). The Python reads them in the same group read when the head reports version 2, and the cycle log has them as `fq`. On the floor at rest: SQUAL 97-111, shutter 5217, 20 reads a second, no rejects. Note: a rejected read's motion is lost, not deferred, and the head rejects on SQUAL alone; the usual PMW3901 rule rejects only when SQUAL is low *and* the shutter is at its maximum. The reject counts on the dark mat will say whether that matters (task 7).

### 6. Quick power check (no code)
Run Roz on battery with nothing plugged into the wall input. Watch the power board heartbeat NeoPixel: blue means STAT reads "wall" on battery (confirms the suspected LTC4412 behaviour, see the hardware notes), red means it works as intended.
**Done when:** result recorded in the hardware notes.
**Result (2026-12-15): heartbeat stays blue on battery. Cause found: a design error in the v0.4 power board.** The LTC4412's VIN (U2 pin 1) is fed from the midpoint of R3/R4 (100K/100K from `+BATT` to GND), so it sees half the battery voltage. Measured on battery, wall unplugged:
- the R3/R4 midpoint was 5.887 V;
- `+BATT` minus `+POWER` was +0.675 V (Q3's body diode);
- Q3's gate was 11.1 V, equal to its source, so Q3 was off;
- STAT at D6 was 0.14 V (asserted).

On wall: STAT 0.14 V, and `+BATT` minus `+POWER` was −0.114 V (normal).

The LTC sees SENSE (11.1 V) above VIN (5.9 V), so it decides another supply is carrying the load. It holds Q3 off and asserts STAT. The battery reaches the load only through Q3's body diode: a 0.7 V loss, and about 0.7 W of heat in Q3 per amp. The netlist `power-r2.net` (Dec 2020) predates R3/R4; the PCB (Jan 2021) has them. They were probably meant as a battery-voltage sense for an ADC pin.
**Rework:** replace R3 with 0 Ω and remove R4 (removing R4 alone leaves VIN sagging through 100K). Then re-check: heartbeat red on battery, `+BATT` minus `+POWER` about 20 mV. For battery voltage, add a divider to a Feather ADC pin (the cell-voltage registers are unused). Until the rework, keep battery runs short. No firmware change is needed.

### 6a. Heading wrap-around bugs (Python)
Headings run 0–360, but several places treat them as plain numbers:
- `IMUSensor.average_yaw` averages raw yaw values (the code comment already notes it misbehaves across 359/0), and `heading` is what `steer_towards` uses.
- `steer_towards` computes `robot.heading - desired_heading` without wrapping, so heading 359 vs desired 1 gives 358 and a full-speed turn the wrong way.
- Quick Trip's turn-around uses `abs(direct_heading - desired_heading)`, also unwrapped.
**Reproduced in the sim (2026-12-15):** `python3 -m roz --sim --world corridor --mission "Quick Trip"` starts Roz at yaw 0. IMU noise flips yaw between 359 and 1, the averaged heading comes out as 179, 119, 90, 72…, Quick Trip takes one as its start heading, and walks into the corridor wall for the whole run. A fix should make that run go straight down the corridor and back.
Fix: average headings as unit vectors (or unwrap first), and wrap every heading difference into -180..180. Flag as a suspected Smalltalk bug, per CLAUDE.md.
**Done when:** a unit test covers headings either side of 0/360, and Quick Trip works when started facing near north.
**Status (2026-12-15): done.** `support.mean_heading` (unit vectors) and `support.heading_difference` (wrapped into -180..180) are used by `average_yaw`, `steer_towards` and the turn-around; listed as Smalltalk differences in `python/README.md`. `HeadingWrapTests` covers both sides of 0/360 and runs Quick Trip in the simulated corridor facing north. Against the old code it fails as expected: average 144 instead of 0, steering +0.75 the long way, start heading 36. The corridor run above now goes 4.6 m out and finishes 88 mm from the start, touching no wall. Still to try: the same on the robot, started facing north.

### 6b. Dead-reckoning distance scale (Python)
`LocationManager` assumes 2 gait cycles per second (`forward_speed * 2`). The current gait is 40 steps at 20 ms, which is 0.8 s per cycle (1.25 cycles per second), and the stride per cycle equals `forward_speed`. If that is right, dead reckoning overestimates distance by about 60%, so Quick Trip's 4.63 m trip is really about 2.9 m (before any slip). Jon may have changed the scale after the DPRG-style competition on purpose, so Quick Trip would fit the space at home; if so, it is a deliberate fudge rather than a bug. Either way, check against a measured walk, make dead reckoning honest, and make the trip length a mission parameter instead (competition length vs house length). Derive the scale from the gait's own parameters, since smooth trot and other gaits change cycle length.
**Done when:** dead-reckoned distance matches a tape-measured straight walk within about 10%.
**Status (2026-12-15):** the premise above was wrong in its direction. Each foot pushes its stride (`forward_speed`) over half the gait cycle, and the diagonal pairs take turns, so the body moves 2 × `forward_speed` per gait cycle: 2.5 × per second for Amble, not 1.25. The old `× 2 per second` was 20% *short*, not 60% over. This morning's bench runs (old code) show it: dead reckoning at 0.80–0.82 of the gait's distance. Fixed: `LocationManager` now counts `forward_speed / push_step_count` per gait step (from the gait, so other gaits get their own scale, and a late cycle doesn't add distance its step didn't make). Quick Trip's length is `--trip-mm` (default 4630, the competition length). Before, a "4.63 m" trip was about 5.8 m of gait distance, so at home use about `--trip-mm 5800` for the old behaviour (slip makes the real distance less either way). The sim, `roz.analyse` and the viewer use the same scale. On the simulated corridor, a 4.5 m Straight walk dead-reckons to within 1 mm. Still to do: the tape-measured walk on the floor, which gives the slip (and starts 6c).

### 6c. Odometry calibration
Beyond fixing the scale, measure what the commands actually produce, per gait and per surface, and keep the results as a calibration table the code reads:
- **Forward:** real distance per gait cycle at several speeds (tape measure, 3 m walks), on each floor type in the house (there is no carpet any more). Legged odometry loses distance to slip, and differently on each surface.
- **Turning:** real degrees per second per unit of `rotation_speed`, measured with the IMU while turning in place (the sim guesses 60°/s; the real figure is unknown). Also how much Roz turns when commanded to walk straight (what `FORWARD_ROT_Z` is meant to cancel).
- **Sideways:** real distance per cycle for `side_speed`, once sidestepping is used.
- **Re-run when the gait changes:** smooth trot, crawl and tuned parameters each need their own row.
Later, optical flow (if task 7 says it is usable) can correct odometry live instead of relying only on the table.
**Done when:** a calibration table exists for the current gait on each floor type, the code uses it, and Four Corners (drive a square, return to the start) finishes within an agreed distance of the start.

---

## Phase 3: Detect and recover

### 7. Optical flow evaluation
Using logs with SQUAL:
- Walking forward vs walking with the nose blocked: does net flow over 2–3 s separate them?
- 2 m measured walk on each floor type in the house: counts vs real distance.
- Normal vs dim light (PMW3901 needs about 60 lux; parts of the basement are darker).
- Turn in place: flow vs yaw, to see rotation contamination.
- Raw flow while walking: size of the stride bob, to pick an averaging window.
**Done when:** a short written verdict on whether flow can drive stuck detection, with the window length and SQUAL threshold to use.

**Note (2026-12-20, evening):** on the bright white kitchen tile in the evening the flow saw about 0.05 counts per mm forward (Y), against 2.1 in the 09:15 run, with SQUAL fine and no reads dropped, so SQUAL alone doesn't say the flow is blind. Next: the basement floor (Jon), and check the head and flow sensor mount (5 degrees more nose-down after the card test).

### 8. Stuck detection and recovery
Detect "commanding forward, not moving": flow first (if task 7 says yes), backed by unchanging forward range and an IMU rocking pattern with no net heading change.
Rear look (experiment first): before backing up, pitch the head up 20–30° and yaw it fully left or right so the side ToF faces backwards over the body. Check on the stand with a box behind Roz at several distances and heights: whether the yaw range reaches far enough, whether the beam clears the body and rear legs, and what it misses (likely low objects close behind, since the beam is tilted up; the lower half of the ROI may bring the view back down). This is the chosen way to see behind Roz (no tail-tip sensor), on today's hardware and the next-gen head. The next-gen CAD shows the head swinging out beside the body when yawed 90°, so the rear-facing sensor looks back along that flank rather than over the body; the raised knees of the rear leg on that side are the likely obstruction. Check the sightline in CAD (a cone of about 13.5° half-angle from the sensor) at a few pitch angles, and look both left and right to cover both rear quadrants. Rear-look pose: like the scanner, this is a standing pose, so body IK can help. Yaw the body toward the looking side with the feet planted, so body yaw adds to head yaw: the head needs less of its own range, and the combined turn may reach past 90° toward directly behind, closing the gap between the left and right looks. Lower the body on the looking side (roll) and move that side's rear foot further out (overriding the gait engine for the pose), which flattens the leg and drops its knee out of the sightline. If that isn't enough, lift that rear foot clear and stand on three legs, shifting the body over the remaining three feet first (in a still pose, the centre of mass must stay inside the triangle of planted feet).
Recovery as the escape layer: stop, (rear look,) back up a step or two, run the scanner, choose a new direction or sidestep, hand back control. Widen the detour if the same spot traps Roz again.
**Done when:** the blocked-walk run is detected within a few seconds every time, and the chair course needs no rescues from walking in place.
**Status (2026-12-15): detection, the scan and the escape built and tried in the sim; the robot runs are still to do.** `python/roz/stuck.py` and `scan.py`, used by Wander and Quick Trip (`--no-stuck` turns it off). Over each 3 gait cycles (2.4 s), the IMU gates the judgement: the gait must be stepping (pitch swing) and the heading steady. Then the front range and the flow each vote stuck, moving or nothing, and stuck needs a stuck vote and no moving vote:
- The front range uses the longest reading in each gait cycle, so the floor in the nose dip doesn't count. On its own (no flow vote), it must say stuck 3 judgements in a row.
- The flow uses the net vector length over whole gait cycles: the head bob cancels, and the axes and signs don't matter. Its scale is learned as counts per mm of gait travel while the range shows Roz moving, so usual walking reads 1 whatever the slip.

It also watches turning in place (Wander's front-obstacle turn, Quick Trip's turn around, the escape's own turn): over 2 gait cycles, if the IMU turns under a quarter of the commanded turn and the flow (swept sideways by the head) doesn't say moving, Roz is stuck. A leg or the tail can be on a post.

The escape:
1. Stop and scan 270° standing still (`scan.py`): the old rPi Python's LIDAR scan (`TestNavigator`, the "Roz LIDAR Scan" video), with the Smalltalk prepare step.
   - The body shifts 75 mm forward so the head is clear of the front legs.
   - The head sweeps ±45° over 3 s, recording L, F and R.
   - The IMU is in the head, so each reading's direction comes from the IMU yaw against the heading taken before the scan. The summary also checks the head yaw servo's sign (`RobotHead.YAW_SIGN`, assumed -1: a higher position turns left).
2. Get free, trying everything (Jon). After the scan, a plan of up to 44 attempts, tried until one works:
   - Round 1: moves in eight directions, 120 mm each. The scan's choice goes first: a sidestep away from a post near one flank, else a back-up. Then the other sidestep, back up, the back diagonals, forward (only if the front reads over 400 mm) and the forward diagonals.
   - Round 2: rotate 20° each way (toward the chosen gap first), and after each rotation all eight moves again, 200 mm each.
   - Round 3: the same at 45°, 280 mm each. Distances grow by half again per level.
   - The flow watches every move, so a blocked move ends after one gait cycle; the IMU watches every rotation.
   - A move is free once the flow says it really moved its distance. It then keeps going while it works, up to 400 mm, to get clear before turning.
   - This covers Jon's case (a chair leg between the front and rear legs, where backing up far catches the front leg) and a post under the neck (between the front legs).
3. Turn to the middle of the widest gap of readings at the 1000 mm cap that the body fits through. If nothing was in front, it avoids straight on (what stopped Roz is beside or under it). The old code's suspected bugs are fixed and listed in `scan.py`'s docstring. The turn is watched as well: blocked, it goes round the other way; blocked both ways, Roz isn't free yet, and the plan carries on from there. With nothing left to try, it hands back, and the next detection comes in at a higher level.
4. Hand back. Quick Trip walks 300 mm first.

When stuck, dead reckoning goes back to where the gait started walking in place. Stuck again near the same spot, or within 15 s of the last escape, the level goes up: longer moves, and no heading within 45° of straight on. The viewer's map draws the scan as it goes.

In the sim, Roz is now a footprint, not a circle. The body, the head (its front 290 mm ahead of the centre) and the tail (Jon's numbers: mounting plate 83 mm behind the centre, pivots 40 and 105 mm on from it, tip 322 mm behind) are solid. Each leg sweeps its stride from the coxa pivot, so a chair leg can catch any of them. A leg against a post snags rather than sliding along it. While turning in place the tail's last segment bends sideways, toward the inside of the turn, and while stepping sideways, toward the trailing side (Jon's ideas); `RobotTail.CURL_UNITS` is off on the robot until the bend direction is checked, and the sim turns it on.

In the sim kitchen (`--world chairs`), with the footprint:
- **Without detection:** four 5-minute Wanders were pinned for 225–296 s each (legs, tail and head on chair legs) and walked 1–18 m.
- **With detection and the escape:** each walked 44–57 m, the longest block was 7.3 s, and 37 of 38 blocks over 3 s were caught, 1.3–3.0 s in. There were no false alarms.
- **Adding the corner-turn fix** (Wander turns toward the side with more room, and keeps the last direction for 3 s) **and trying every move before giving up:** each walked 63–76 m, with 1–6 blocks over 3 s per run instead of 7–13. The longest block was 10.3 s, and there were no false alarms. 9 of the 11 blocks over 3 s were caught; the other 2 happened during an escape, where the escape's own watch handles them.
- **With the try-everything escape:** 39–75 m each, longest block 7.4 s, 23 of 24 blocks over 3 s caught, and no false alarms. Every escape got free, and seed 1's chair trap (85 s before) is gone. Seed 0 walked only 39 m: it spent most of the run under the table, meeting a different chair leg every 12 s or so, which the range cones can't see between. That's for steering away from places where Roz got stuck, not for the escape.
- **The test trap** (a post beside the rear right leg): pinned without detection. With the new escape it gets out in one episode, in about 34 s: back up, then forward (both freed it, but the turn was still blocked), then forward-left, 497 mm, and away.
- With the earlier circle body, the same runs gave: pins 4.4 s at most, all 14 caught, no false alarms in the room, corridor, flow scales 0.3 and 4, 4× flow noise and 40% slip; ranges alone caught 7 of 12, flow alone 13 of 14.

Still to do:
- ~~On the stand, check which way a higher Head Yaw turns the head.~~ Done 2026-12-16 (`tools/jointcheck.py`): a higher Head Yaw turns the head left, so `YAW_SIGN = -1` is right.
- On the stand and the floor, the blocked-walk run, to see:
  - whether the flow works (task 7);
  - what pitch and roll do while pinned (every `Stuck` event logs the swings);
  - the real flow scale (each `Stuck` event logs the learned scale).
- **Robot runs, 2026-12-16** (logs in `logs/runs/2026-12-16_*`, wall power):
  - Stand, head over the table: legs in the air **do** count as stuck. The turn-in-place watch fired (115° commanded, the IMU turned -6°, flow 45 counts), so keep `--no-stuck` for bench runs. With the head hanging off the table edge (the flow sensor seeing the floor ~1 m down) there was no stuck in 20 s, but that set-up isn't representative. The escape ran on the robot for the first time: the scan's IMU agreed with the head yaw (-82° for -89°), and every move and the rotation were correctly judged blocked by the flow.
  - Floor, Roz held by Jon within a second of walking: detected after ~4 s, on the front range alone (the flow scale was never learned, as Roz never walked free). **Bug:** the escape's back-up reported "got 511 mm: free" in 0.8 s while Jon held Roz. With no learned scale, flow distances mean nothing; a move must not count as free until the scale is known (or use the range instead). **Fixed (2026-12-17):** without a learned scale, a move's distance is the gait's travel over the gait cycles the flow judges clearly moving (`FLOW_MOVING_COUNTS` per window, not just above still), and it takes two such gait cycles to call it free; the log says "(by the gait: the flow scale is not learned yet)". In the log of that run, Roz really may have backed up (511 counts against 120 mm of gait travel is about 4 counts per mm, near the PMW3901 guess), so the move itself may have been right, only its distance wrong. Jon thinks it probably did back up some way before he held it again. In the kitchen sim the scale isn't learned for the first minute or more, so most early escapes go by the gait; they still get free (4 seeds × 5 min: 33, 62, 75 and 66 m, no false alarms; seed 0 had 39 m before, all under the table). The scale is learned only while walking toward something within front range, so on the robot it may stay unlearned for a long time: task 7's measured `FLOW_MM_PER_COUNT` would settle it.
  - Floor, to learn the scale (walk free 5 s, then hold): Roz reached the bins under the desk and kept turning from them, then the low-voltage watchdog stopped it. Not done: the office floor is too small for 5 s of free walking, so this needs a bigger space (or Roz pointed along the longest clear stretch).
  - **The low-voltage watchdog trips on wall power:** one bus reading of 9.4 V (from 12.1 V a reading before) ends the run, twice this morning. Ported as the Smalltalk does it; it needs several low readings in a row, or an average, before floor testing can go on. A bigger wall supply (EDAC EA11203A, 12 V 8.5 A, in place of the DVE 12 V 5 A) holds a solid 12.4 V at the robot's input while walking, but the bus still read 10.0–12.4 V over 20 s on the stand (`2026-12-16_06-13-37_wander.jsonl`), so the sag is mostly after the input: the power board's path, the bus wiring, and the servo measuring at its own connector under load. **Found (2026-12-16, `python/tools/voltsurvey.py`, 30 s walking on the stand on the EDAC):** the right front leg. RF Coxa, Femur and Tibia average 11.0 V and dip to 8.5 V; the other legs average 11.6–12.2 V (lowest 9.4). RF Coxa, the first servo on that leg, is already low, so the drop is in the cable or connector feeding the RF leg; all 9 failed reads were on RF Femur and Tibia, so it is intermittent as well. **Cause (Jon):** the power board has too few bus plugs, so the RF leg is fed from the power board through both neck servos, then the 6-way junction in the head, then back to RF Coxa (Femur and Tibia downstream of it): extra connectors, two AX-12s' internal pass-through, and a long run shared with the neck and the head board (whose occasional short reads may be the same thing). To do (Jon): feed the RF leg (or the head junction) directly from the power board, with a Y-cable or a small hub, then re-run the survey. For the next-gen power board: 8 bus connectors, as the next-gen design notes specify (at least 7 needed; the current one has 6), so no leg is fed through another chain. **Fixed (2026-12-17):** Jon replaced several bus wires, and the next stand run's servos no longer dropped below about 11.0 V (Jon's reading; that run's log is still on the Pi). That leaves 1.4 V over the watchdog's 9.6 V, so it should no longer trip on wall power. Making it need two or three low readings in a row is still worth doing, but no longer blocks floor testing (a deviation from the Smalltalk: list it in `python/README.md` if made). **Done 2026-12-20:** three in a row (`Robot.LOW_VOLTAGE_READINGS`), listed in `python/README.md`.
- ~~On the stand, check that legs in the air don't count as stuck.~~ They do (above). Pitch still swung 6–8° per gait cycle with the legs in the air on 2026-12-15, so the IMU gate alone won't stop it, and the flow and range must. Use `--no-stuck` for bench runs until then.
- The rear look before backing up; the back-up is blind for now. The scan's ±135° corners see part of the rear.
- ~~Check which way `side_speed` moves the body and the real distance sideways.~~ Done 2026-12-16 on the floor (`--mission Sidestep --seconds 1`): positive steps right, as assumed; about 6" (150 mm) for 1 s at side_speed 60 plus the finishing step, roughly the assumed 150 mm/s.
- ~~Choose the tail curl's direction and size on the stand, then set `RobotTail.CURL_UNITS`.~~ Done 2026-12-16: a higher Tail End bends the tail right, as assumed (Tail Base is mounted the same way, so a higher Tail Base swings it right too: Jon, 2026-12-17); 300 units each way clears the rear legs, so `CURL_UNITS = 300` (as in the sim).
- Task 10's servo load would say which leg is caught, so the sidestep wouldn't have to guess.
- ~~SQUAL as a gate on the flow, after task 5.~~ Done 2026-12-20 (not yet run on the robot). On the black rug (2026-12-20 08:42 and 09:15) SQUAL fell to 9-25, the head rejected 46-48 of the 47-48 flow reads in each stretch, and the flow read 0 while Roz walked: a false stuck call at 08:42 (15.7 s), and escape moves "blocked after 0 mm" in every direction in both runs. The gate uses the head's read and reject counts (`fq`), not SQUAL itself: over a stretch with more than half the reads dropped (`MAX_FLOW_REJECTS`) the flow doesn't vote or teach the scale, and the escape's moves go by the gait (logged "the flow could not see the floor"). Fewer dropped, the counts are scaled up by reads over reads kept. Replayed over all 43 logs: the 08:42 call is gone and nothing else changes. (The 09:15 episode 2 call at 71.6 s, once put down to the rug, had good SQUAL, 69-107, and 2 of 48 reads dropped: it was the wrong learned flow scale, fixed earlier that day.) The shutter sat at its maximum, 8191, all over that floor, so it can't tell the rug apart. To check on the robot: a filmed Wander across the rug.

**Floor run 2026-12-20 09:15 (filmed, video in Jon's Downloads):** six stuck calls, all got free, but pinned at a table leg and twice at the same chair leg Roz walked in place for 13-29 s before the call. Three causes, fixed (replayed against the logs and checked on the video; four 5-minute kitchen sims, no false alarms):
- The learned flow scale came out 0.2-0.3 counts per mm, a tenth of the 12-19 floor's, from windows where something slid into the front cone. At that scale 50-150 counts of rocking while pinned read as moving, and the flow's moving vote vetoed the range's stuck. The flow now votes moving only at `FLOW_WALKING_MOVING_COUNTS` (600 over the window), learned scale or not.
- `VeerWatch` restarted every time the navigator flipped between veering and walking straight (every half second at the chair leg). A break of up to 1 s no longer ends the veer; only the time spent veering, and the turning in it, counts.
- `IN_RANGE` was 1150: at the chair leg the front read a steady 1140-1195. Now 1250 (an invalid reading comes as no target since the range-status firmware).
Replayed, the new detector calls the three pinned spells at 87.2, 140.6 and 166.2 s, against 106.2, 153.4 and 196.3. Flow walking freely on this floor: 25-677 counts per gait cycle (10th to 75th percentile); pinned: 16-88, so the flow alone can't separate them here (task 7).

### 8a. Shoulder whiskers (corner touch sensors, 2026-12-22)
The commonest real trap is a chair leg or tube in the corner between a front leg and the neck (the basement folding chair four times on 2026-12-20, the same hook at 20:31, and the sim's post under the neck). No sensor sees into that corner today, so it takes seconds of walking in place to infer.
- **Hardware (Jon, revised 2026-12-22; the switch 2026-12-23: an Omron D2F-01L):** one per side, a miniature lever microswitch on a small printed plate screwed (M2) into the side mounting grid of the front coxa servo (fixed to the body; the outboard bracket pivots), on the face toward the neck. A springy whisker (music wire or a thin printed flexure, 30-40 mm) on the lever reaches forward along the servo into the leg-neck gap. A trapped tube bends the whisker and closes the switch.
- **Wiring:** each switch runs from GPIO to GND (internal pull-up) on a spare 3-pin header on the current power board; the switch is fixed, so no service loop is needed. Planned: left on GPIO_A5 (register 32), right on GPIO_A6 (33), pressed reads 0 (A4 is the user button, A7 stays spare). A 10 kΩ external pull-up is cheap insurance against servo noise.
- **Clearance first:** check in CAD that the pivoting outboard bracket's full coxa sweep (see `joint_limits.json`) never reaches the plate, switch or whisker. Check too that the head's full pan toward that side, including the rear look, never touches the whisker.
- **Power board firmware:** nothing needed (revised 2026-12-23). Jon: a whisker only closes once Roz is already stuck, so there are no brushes to latch; firmware 2/3 already copies A5-A7 into registers 32-34 every 100 ms.
- **Python:** read registers 32-33 during missions (every few cycles is plenty); touched after two closed reads in a row (~200 ms) against a glitch. A touch while walking is an immediate stuck vote in task 8, with the side, so the escape backs away and sidesteps away from that side first; the lever letting go is evidence a move freed Roz. **Ignore it while Roz's own moves can press it** (Jon: as people ignore their head touching their shoulder): the head turned toward that side (the escape's scan, the rear look), and anything else found to reach it. Log every touch in the cycle log.
- **Sim (started 2026-12-23):** `SimParams.whiskers`, a lever segment per side from the front coxa servo forward into the pocket (a guess: (110, ±50) to (150, ±65), clear of the front leg's capsule at full stride by 4 mm, and of the neck); pressed when a post or wall reaches it, answered on registers 32-33, `Sim` events for each press and release, `true_whiskers` in the cycle log. The head box doesn't yaw in the sim, so the head pressing a whisker isn't modelled. First look (8 five-minute Wanders each in `chairs` and `house`): none of the 65 blocked spells over 3 s had a whisker pressed, and the 7 presses all came next to a short block. In the sim nearly every trap is a front foot against a chair leg (x 190-225, y ±115-190 in the body frame), not the pocket: the real hook is a tube at height, which the 2D world can't hold. So the sim shows no false presses, but testing the Roz side needs a pocket-trap test world (as `LegTrapTests` does for the rear leg).
- **Roz side (written 2026-12-23, sim only):** `sensors.WhiskerSensor`, the stuck call in `StuckWatch.check` (`Stuck (...): left whisker touched`), the escape's moves away from that side first (`back right`, `sidestep right`, `back up` for a left touch: in the sim's pocket a sidestep away walks the front leg into the post), freed when the whisker lets go during a move that has moved 60 mm, and `wh` in the cycle log. `tests/test_whiskers.py`'s `PocketTrapTests` (a post 175 mm ahead, 70 mm to one side): called 0.3 s into the walk, before it's even pinned, and free first time, against 3.2 s to call it without whiskers. Still to do on the robot: fit the switches, confirm which register is which side, check the head and the coxa sweep never press them (the `ignored` value 2 in `wh` shows when the head rule hid one), and the done-when run above. The real hook may need a different first move (backing caught the back of the head on 2026-12-20): the filmed runs will say.
- **Next-gen:** the same two inputs on the logic wall's RP2040 (2 of its 7 spare GPIO), in the power-board register map.
**Done when:** the basement folding-chair hook, filmed, is called within about a second of the touch on the correct side, with no touches from Roz's own legs or head in a 5-minute Wander.

### 9. Head stabilisation
Drive the neck pitch servo from head IMU pitch so the head stays level while the body rocks.
**Done when:** head pitch swing per gait cycle is much smaller than body pitch swing, and false detections drop further.

### 10. Leg snag detection and stumble reflex
Roz is light, so a snagged leg shoves the body rather than stalling the servo (and AX-12 load readings are too imprecise). Detect an uncommanded yaw jolt and/or a sideways flow jump during a leg's swing phase; blame the swinging leg. Ignore moments when the neck is moving.
Reflex: stop that leg, lift it higher and step over; if it snags again, step back and sidestep.
**Done when:** snags on the chair course are detected and most recover without intervention.

---

## Phase 4: Gait

### 11. Gait parameter tuning
Step height, stride, timing, body height. Higher steps alone may cut snags.
**Done when:** a parameter set beats the baseline on snags without losing speed or stability.

### 12. Fix the trot rocking
In the trot, the centre of mass isn't over the support diagonal, so a third foot drags and the body tips at each phase change.
What the current gait code does (`setup_gait`, `generate_step_positions`): a 40-step cycle (0.8 s at the 20 ms loop), each foot in the air for 18 steps and on the ground for 22, so all four feet are down for only 4 steps per cycle (10%) and Roz is on two feet 90% of the time. The half-ellipse swing also keeps the foot within about 4–8 mm of the floor for the first and last two swing steps (25 mm lift height), less once stance legs sag, so it can scrape on the floor or catch on rug edges and thresholds.
Code levers:
- give swing and stance separate step counts. Jon's earlier "smooth amble": stance twice as long as swing (2:1, e.g. swing 14 and stance 28 in a 42-step cycle, pairs offset by 21). That gives four-foot support for about a third of the cycle. Stance must stay constant-velocity so all grounded feet move together. Walking speed is stride / stance time, so for the same speed either lengthen the stride or keep stance time and shorten swing instead
- a swing profile that lifts most of the way in the first one or two steps and sets down late (lift, carry, lower), instead of the half ellipse
- body sway through `Orientation.side_offset` / `forward_offset`, which `do_body_ik` already applies, driven by gait phase
- tail counterweight in `RobotTail.do_ik` (currently fixed at 511). Expect little from it: both tail servos swing side to side and the tail is very light (the end knob is printed ABS), so the movable mass is mostly the tail-end servo, a few percent of the robot. Option: weight the first segment (machined brass or aluminium) for centre-of-mass shifting and keep the second segment light for expression. This is for dynamic walking: the aim is only to nudge the balance so the body tips less during the short two-foot phases, not to hold the centre of mass over the support line. A few millimetres of shift, timed well, may be enough, so modest weights (tens of grams to about 100 g) are the starting range. Timing matters more than size: the tail should be swinging toward the planted diagonal as each two-foot phase begins, and accelerating the tail sideways also pushes the body sideways for a moment, which can be timed against the tip. Swinging it at gait rate also twists the body the other way, so keep the swing smooth (the light second segment can swing opposite to cancel some of the twist). Tune empirically with the experiment set A–F in the walking reliability doc ("Tail balance experiments"): baseline, phase sweep, weight, amplitude, counter-swing, combined with body sway and smooth trot. A small "tail experiment" mission can run a sweep unattended
Try in order:
- four-foot overlap at each phase change (the separate swing/stance counts above)
- body sway toward the support diagonal
- tail as counterweight over the support diagonal
- a crawl gait (three feet down at all times) for cluttered areas
**Done when:** body pitch/roll swing per cycle drops substantially and no foot drags.

### 13. Heading hold
Close the loop on heading with the IMU instead of open-loop turning. Note: head yaw is compass-based today (magnetometer, with a Kitchener declination offset), which can be unreliable indoors near 16 servos. Evaluate gyro-only heading for this.
**Done when:** heading drift per metre on the straight walk is well below baseline.

### 14. Smooth gait and turn transitions
**Done when:** no visible stutter switching between walking, turning and avoidance.

### 14a. General gait engine and gait library
Replace the hard-wired diagonal-pair gait with one generator driven by data: per-leg phase offset, duty factor (stance share), cycle length, stride, step height, swing profile, body height. Every gait is then just a parameter set:
- crawl (one foot at a time, lateral sequence, three feet always down; for clutter and rough ground)
- smooth trot (diagonal pairs, stance 2:1 swing)
- trot (diagonal pairs, even split; faster, open floor)
- turn-in-place and sidestep variants
Switch gaits only at a phase where all feet are down, blending parameters over a cycle.
Gait selection, later: by commanded speed, obstacle density (crawl near clutter), floor type (higher steps over rugs and thresholds, longer stance on slippery floors), and measured stability (switch to a steadier gait when IMU rocking or snag rate rises).
**Done when:** each gait runs from a parameter set, switching between them causes no jump, and the test runs produce a gait-by-surface table of the metrics.

### 14b. Online gait optimisation (after the gait engine and the tail experiments)
Let Roz tune his own gait while exploring: try small changes to gait, body sway and tail parameters, measure fitness, keep what improves.
- **First parameter set (Jon's choice): body motion and tail,** with gait timing held fixed (smooth trot). About eight parameters, all driven at the gait frequency: body sideways sway amplitude and phase, fore-aft shift amplitude and phase, body height, tail first-segment amplitude and phase, tail second-segment amplitude and phase. Body IK also takes body roll, pitch and yaw (`Orientation.roll`, `pitch`, `yaw` in `do_body_ik`), so add an amplitude and phase for each: roll and pitch to lean into or against the tip, yaw for a lizard-like body undulation. That makes about fourteen parameters, so add them in stages: sway and tail first, then roll and pitch, then yaw, each stage starting from the previous best. Body sway and tail are tuned together, since they do the same job. The best settings from the tail experiments (A–F) are the starting point, and their tested ranges set the bounds.
- **Method:** real-robot trials are slow and noisy, so prefer a method that needs few trials, such as a (1+1) evolution strategy, CMA-ES or Bayesian optimisation, over a population-based genetic algorithm.
- **Fitness:** a weighted mix of body pitch/roll swing, progress vs commanded (flow or calibrated odometry), heading drift, snags, false detections, servo temperature, and energy once current sensing exists.
- **Fair comparison:** score only clean stretches (straight, steady speed, no avoidance), separately per floor type and speed. Interleave short blocks of the current best and the candidate, so battery sag and other slow drift affect both equally.
- **Safety:** bounded parameter ranges, small steps, abort a candidate at once if rocking or snag indicators jump, and no experimenting near stairs or during missions that matter (an exploration budget).
- **Records:** log every trial to the desktop and version the best parameter sets, so any change can be traced and rolled back.
- **Sensing:** the head publishes IMU angles about every 50 ms. Publish them faster from the head firmware for this, and use the body IMU on the new hardware.
- **Start in simulation:** run the first search in the physics simulator (task 20), then fine-tune on the robot.
**Done when:** a self-tuning run on one floor type finds parameters that beat the hand-tuned set on the test runs, and the result holds on a later day.

---

## Phase 5: Infrastructure (fit in when convenient)

### 15. USB2AX Sync Read and Bulk Read
The USB2AX firmware implements Sync Read (and Bulk Read) for Protocol 1.0 on the adapter. Test it: values match individual reads, cycle time improves, missing-servo behaviour is sensible, an hour-long soak has no errors. Then switch the 16-servo position read to Sync Read.
Lower priority than it looked: the walking loop doesn't read servo positions at all today (one head-board sensor read and one sync write per cycle, plus a watchdog read of one servo every 2 s), so the bus has plenty of headroom. Sync Read matters once per-servo feedback is wanted.
Note: only one USB2AX exists and it is no longer made, so keep the bus code behind an interface that a future replacement adapter can implement.

**Status (2026-12-20): Sync Read works; the hour soak and a stand-up on it are still to do.** `BioloidInterface.sync_read` (instruction 0x84 to the adapter's id 0xFD, at most 32 servos of 6 bytes; a servo that doesn't answer reads as None: the USB2AX fills it with 0xFF and flags nothing). `python3 -m roz.tools syncread [--soak S]` checks it on the robot, reading only. On the robot, torque off: values match single reads; 16 servos take 5.75 ms for 6 bytes each (position, speed, load) and 4.64 ms for 2, against 10 ms for 16 single reads; about a third of a ms per servo, the adapter reading them in turn (every servo's return delay is already 0). A missing id costs well under a ms and leaves the others right. A 60 s soak: 10,382 reads, no errors. Speed and load carry the direction in bit 10, so 1028 is 4 the other way. `_update_positions_once` (the start of every pose transition) now uses one Sync Read, with single reads for any servo it missed: about 4.6 ms instead of about 40. Reading every servo's load each cycle would cost about 6 ms of the 20; four servos a cycle in turn, under 2.

### 16. Pi shutdown handshake
Low priority: the current workflow is to shut the Pi down by hand over SSH (`sudo shutdown now`), then switch off the main slide switch.
The power board firmware cuts power with no handshake today (and its shutdown path has a likely bug: `self.timer` doesn't exist). Add a clean shutdown request from the power board to the Pi and a confirmation back, before power is dropped.
On the next-gen power board (RP2040-Zero on the logic wall, decided 2026-12-18) there is no UART to the Pi: the request and acknowledgement are power-board registers the Pi reads over the servo bus.

### 16a. Behaviour architecture (decide before tasks 8–10)
Navigators today are single state machines with avoidance written inline (`RandomWalkNavigator.handle_walking`). Stuck recovery, the scanner, the stumble reflex and head stabilisation all want to run as prioritised layers (subsumption: escape > avoid > go to target > wander) underneath whatever mission is active. Decide the structure first: behaviours that each propose a motion command, an arbiter that picks by priority, and missions that only set goals. Keep the existing missions working on top of it.
**Done when:** Wander and Quick Trip run on the layered structure with the same behaviour as before, and adding a new layer doesn't touch mission code.
Process layout to plan for (Pi Zero 2 W, four cores): one process per core, talking through queues or shared memory, so a slow layer can never stall the loop.
- Control loop: gait, IK, bus I/O at 50 Hz, pinned to its own core (CPU affinity) at real-time priority; publishes each cycle's record and takes the latest command without ever waiting.
- Behaviours ("thought"): arbiter, missions, character layer, comms with the power board (over the bus), URC and web app.
- Perception: Nicla Vision results (OpenMV does the heavy work on-device; the OAK-D Lite moved to Crawler, 2026-12-18), later scan and map updates.
- Logging: buffering and streaming the cycle log; light, so this core also absorbs Linux, WiFi and SSH.
Watch for thermal throttling with all four busy (heatsink), and keep the processes within the 512 MB RAM.

---

## Phase 6: Hardware-agnostic work (if the new hardware takes a while)

These don't depend on the next-gen boards and can run alongside the walking work.

### 17. Desktop run timeline viewer
(A first version is task 1a; this is the full version.) A vertical timeline per run: time runs down the page, with side-by-side lanes.
- **Event lanes:** text log entries; navigator and mission state as coloured spans; avoidance decisions; detections (obstacles, stuck, snags); later map events (room changes, exit crossings, landmark sightings, questions).
- **Signal lanes:** narrow vertical traces of continuous values (the five ranges, head pitch and roll, heading, flow, commanded speeds), with thresholds marked.
- **Interaction:** zoom from whole run to single cycles; filter lanes; click any moment for a detail panel with every logged value at that cycle (later, the scan or camera snapshot); jump between events of one kind.
- **Video sync:** load a phone video of the run, align it once by a visible event (such as the mission start button press), then scrolling the timeline scrubs the video.
- Runs list to pick a run; data from the cycle log plus the text log.
**One row per second** by default: each row summarises its second (min and max of each signal, any events in it flagged). Expanding a second shows its individual cycles (about 50). The cycle log still records every cycle, since short events like a phantom obstacle last only a fraction of a second; only the display is per second.
This directly speeds up the walking analysis, and later becomes the log view of the Roz app.

### 18. Shared JSON message schema
Write down the status and command messages once, as one definition file: what the URC already sends and receives (`MISSION-STARTED`, `MISSION-STATUS`, `MISSION-ENDED`, telemetry with `heading`, `pos`, `nav`, `obstacle`, `rv`) plus what the web app needs (stop, torque off, servo table, questions). The URC, the Pi and the web app all follow it. Keep telemetry under the 250-byte ESP-NOW limit (no longer needed: since 2026-12-22 Roz uses only the web URC, over HTTP).
**Status (2026-12-17):** done for the URC (handheld and web): `roz/urc_protocol.schema.json`, a copy of urc-large/protocol (see the note at the top). The web app's own messages join it when task 19 starts.

### 19. Command layer and minimal Roz web app
On the Pi: one command and status layer that the URC bridge and a WebSocket both use. First web screens: status, an always-visible stop / torque-off, start and stop missions, recent log events. Home network only, with a simple token.

### 20a. 2D world simulator (before the physics one)
`sim.py` today is a fake bus: servos echo their goal positions, ranges stay at 1200 mm unless set by hand, yaw integrates the commanded rotation at a guessed 60°/s per unit, pitch, roll and flow are always zero, and power always reads battery. That's enough to run mission logic without hardware, not to test behaviour.
A cheap next step: a top-down 2D world (walls, doorways, chair legs as small circles) where Roz's pose follows the commanded motion at the real speed scale, and each ToF reading comes from casting its cone against the world. Add head pitch that rocks with the gait phase, so the front cone can hit the floor and reproduce phantom obstacles. Show it as a top-down view in the browser.
This tests avoidance, hysteresis, stuck detection and recovery, heading wrap, the scanner and later the room graph, without the robot.
**Status (2026-12-15):** the model is done: `python/roz/world.py`, used by `--sim` (`--world room | chairs | house | corridor | file.json`). `house` is 8 × 6 m: a furnished living room, and an L-shaped room round it (dining area, kitchen counter, study) with a doorway in each leg of the L. In four 5-minute Wanders, Roz used both doorways (13 crossings in all), spent time in all three parts, and had no false stuck alarms. The speed scale comes from the gait (forward_speed mm and rotation_speed radians per 0.8 s gait cycle). The sensors are 45° apart, cones are 27° wide, and range is 1.3 m (short mode). Pitch and roll rock with the gait, occasional stumbles show the floor to the front cones, and walls and posts block Roz (logged as `bump`). The true pose goes in the cycle log (`true`), with `Sim` events for stumbles and blocked spells. The head is 95 mm up, and the cones assume the planned ROI that ignores their bottom half (`cone_below`; 13.5° for the full cone). Guessed numbers (beam tilt, rocking amplitude, stumbles, slip) are in `SimParams`, to replace with measurements. First results: Wander in the `chairs` kitchen gets pinned against table legs for 2–3 s at a time (task 8), and a deep stumble gave a phantom turn that `roz.analyse` flagged. The timeline viewer has a map panel that draws the world, the true and dead-reckoned paths and Roz's range rays, live too. Still to do: a faster-than-real-time mode for long runs.

### 20. Physics simulator
`sim.py` is a fake bus only. A physics model of Roz (MuJoCo or PyBullet, run on the desktop) with the real leg geometry and approximate masses from the CAD would let gaits (smooth trot, crawl, body sway, tail counterweight) be tried without the robot, and is the base for learned gaits later. Validate it against the test runs before trusting it.

### 21. Next-gen control table layouts
Specify the register maps for the RP2040 head, the new power board, the foot boards and the tail-tip board now, so firmware and Python agree when the boards arrive. Head: contiguous sensor block with a sequence counter. Power board (ESP32-S3): power state, LTC4412 STAT, battery voltage and current from the INA226, servo rail sense, main and servo switch states, servo enable. Feet: force, contact, latched touchdown and liftoff events, sequence counter. Tail tip: touch, sequence counter. Details in the next-gen hardware notes.

---

## After walking is reliable

- Mapping foundations on the next-gen hardware: room/exit graph files, AprilTag exits on the OAK, exit detection from scans and the side-ToF doorway squeeze, start-up recognition (see the mapping design doc)
- Map editor and the rest of the Roz app
- Next-gen hardware bring-up (RP2040 head, logic wall, new power board)
