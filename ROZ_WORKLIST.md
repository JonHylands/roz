# Roz work list (for Claude Code sessions)

Updated 2026-12-14. Current focus: **reliable walking on the current hardware.** Mapping, the remote UI and the next-gen hardware come after.

Background and reasoning live in the planning docs:
- Roz walking reliability (test runs, metrics, failure modes)
- Roz mapping design
- Roz next-gen hardware notes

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
**Done when:** the issues above are fixed or consciously left, bus reads and writes to the power board work reliably at the 100 Hz loop rate, and any other bugs found are fixed.

---

## Phase 1: Measure first

### 1. Check logging covers walking
Confirm each control cycle logs: commanded velocity and gait phase, servo goal and present positions, head pitch/roll/yaw, optical flow X/Y, all five ToF ranges, and the active behaviour/avoidance decision.
**Done when:** a walking run produces one log with all of these, readable on the desktop.

### 2. Define the test runs and record a baseline
Runs: 3 m straight walk, 90° turn in place, chair course (chair legs in the path), carpet to hard floor, blocked walk (nose against a wall).
Metrics: heading drift per metre, distance achieved vs commanded, snags per run, stuck episodes (detected vs missed), false forward-obstacle detections, body pitch/roll swing per gait cycle, runs completed without intervention.
**Done when:** a script runs the analysis on a log and prints the metrics, and baseline numbers are saved.

---

## Phase 2: Quick fixes

### 3. Pitch-aware obstacle filtering (Python)
The trot rocks the head down, the forward ToF sees the carpet, and Roz turns away from a phantom obstacle (visible in the Smalltalk video at about 24.9 s). Head pitch is already in the head control table.
- Reject forward readings that match the floor distance expected for the current head height and pitch.
- Only act on an obstacle that persists across both halves of the gait cycle.
**Done when:** false forward detections and heading drift per metre drop clearly against the baseline on carpet.

### 4. Head firmware: restrict forward ToF region of interest
The head uses the full 16×16 SPAD array (27° cone). Set the front sensor (and probably front-left/front-right) to the upper half: 16 wide × 8 tall.
- The lens inverts the array, so "upper" rows may look down. Verify: aim at a wall, slide a card up from below; if it registers early, flip the ROI centre.
- Check the 15 ms timing budget still gives stable readings with the smaller ROI; increase if not.
**Done when:** the card test confirms direction and the forward sensor no longer sees the floor at normal head pitch.

### 5. Head firmware: publish optical flow surface quality
Only accumulated flow X/Y is published today. Add the PMW3901 surface quality (SQUAL) as a new control table register.
**Done when:** the Pi logs SQUAL alongside flow X/Y.

### 6. Quick power check (no code)
Run Roz on battery with nothing plugged into the wall input. Watch the power board heartbeat NeoPixel: blue means STAT reads "wall" on battery (confirms the suspected LTC4412 behaviour, see the hardware notes), red means it works as intended.
**Done when:** result recorded in the hardware notes.

---

## Phase 3: Detect and recover

### 7. Optical flow evaluation
Using logs with SQUAL:
- Walking forward vs walking with the nose blocked: does net flow over 2–3 s separate them?
- 2 m measured walk on carpet, hardwood, tile: counts vs real distance.
- Normal vs dim light (PMW3901 needs about 60 lux; parts of the basement are darker).
- Turn in place: flow vs yaw, to see rotation contamination.
- Raw flow while walking: size of the stride bob, to pick an averaging window.
**Done when:** a short written verdict on whether flow can drive stuck detection, with the window length and SQUAL threshold to use.

### 8. Stuck detection and recovery
Detect "commanding forward, not moving": flow first (if task 7 says yes), backed by unchanging forward range and an IMU rocking pattern with no net heading change.
Recovery as the escape layer: stop, back up a step or two, run the scanner, choose a new direction or sidestep, hand back control. Widen the detour if the same spot traps Roz again.
**Done when:** the blocked-walk run is detected within a few seconds every time, and the chair course needs no rescues from walking in place.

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
In the trot, the centre of mass isn't over the support diagonal, so a third foot drags and the body tips at each phase change. Try in order:
- four-foot overlap at each phase change
- body sway toward the support diagonal
- tail as counterweight over the support diagonal
- a crawl gait (three feet down at all times) for cluttered areas
**Done when:** body pitch/roll swing per cycle drops substantially and no foot drags.

### 13. Heading hold
Close the loop on heading with the IMU instead of open-loop turning. Note: head yaw is compass-based today (magnetometer, with a Kitchener declination offset), which can be unreliable indoors near 16 servos. Evaluate gyro-only heading for this.
**Done when:** heading drift per metre on the straight walk is well below baseline.

### 14. Smooth gait and turn transitions
**Done when:** no visible stutter switching between walking, turning and avoidance.

---

## Phase 5: Infrastructure (fit in when convenient)

### 15. USB2AX Sync Read and Bulk Read
The USB2AX firmware implements Sync Read (and Bulk Read) for Protocol 1.0 on the adapter. Test it: values match individual reads, cycle time improves, missing-servo behaviour is sensible, an hour-long soak has no errors. Then switch the 16-servo position read to Sync Read.
Note: only one USB2AX exists and it is no longer made, so keep the bus code behind an interface that a future replacement adapter can implement.

### 16. Pi shutdown handshake
The power board firmware cuts power with no handshake today (and its shutdown path has a likely bug: `self.timer` doesn't exist). Add a clean shutdown request from the power board to the Pi and a confirmation back, before power is dropped.

---

## After walking is reliable

- Mapping foundations: room/exit graph files, exit detection from scans, start-up recognition (see the mapping design doc)
- Roz app (web) and the shared JSON message schema with the URC
- Next-gen hardware bring-up (RP2040 head, logic wall, new power board)
