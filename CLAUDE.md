# Roz: notes for Claude

Roz is Jon's quadruped robot. See README.md for the system overview. The main code is `python/`
(package `roz`), a Dec 2026 port of the Squeak Smalltalk version. Jon works on this alone, from
two Linux machines that share this folder through Dropbox.

## Ground rules

- **The Smalltalk is authoritative.** It ran the robot fine for years. Where the old Python
  (`rPiZeroCode/`, local only) and the Smalltalk differ, the Smalltalk is right. The robot ran the
  committed Monticello packages (`smalltalk/Roz-Jon.105.st`). The Nov 2025 edits in
  `smalltalk/nov-2025-image-edits.st` exist only in the desktop image and never ran on the robot.
  Their tibia formula is wrong (it puts every tibia ~150 units out), so the committed one is used. Port its behaviour as it is; flag suspected bugs rather than
  silently fixing them. Robustness-only deviations are listed in `python/README.md`.
- Only allow-listed top-level folders are in git (see `.gitignore`). `squeak/`, `oldStuff/`,
  `Cabra/`, `MicroRaptor/`, `monticello/`, `logs/` and `rPiZeroCode/` stay local. Ignore Cabra and
  MicroRaptor unless asked.
- Work is planned in Jon's knowledge graph (personal-knowledge), not in files here: the "Roz Project"
  note is the way in, "Roz Task List" has every numbered task and "Roz Kanban Board" what comes next.
  Status, tasks, decisions, designs and lessons go there; don't start new notes files in this repo.
  Files that describe the code (the READMEs, `docs/cycle-log-format.md`) stay here and change with it.
- The cycle log format is `docs/cycle-log-format.md`; the run timeline viewer is `viewer/` (brief in
  `viewer/README.md`).
- The web URC's code is in `../urc-large/web` (its own project).

## Checking changes

- `cd python && python3 -m unittest discover -s tests`. The kinematics tests hold goal positions
  dumped from the Smalltalk image, and the same poses as they are now. Since 2026-12-30 the foot
  path and the rounding differ from the image on purpose (`python/README.md`, Deliberate
  differences), so on the old foot path the Python has to be within 3 units of the image, and match
  the new ones exactly. The Cuis code in `../cuis-trial` has the same change.
- `python3 -m roz --sim --mission "Quick Trip" --echo` runs everything on a fake bus.
- To get new reference values from the Smalltalk, run a **copy** of
  `squeak/shared/Roz-64bit.image` (never the original) headless:
  `squeak/bin/squeak -vm-display-null copy.image script.st`. Build the robot with `Roz build`. There
  is no `gait` accessor (use `instVarNamed: 'gait'`). Wrap the script in `on: Error do:` and end it
  with `Smalltalk quitPrimitive`, or the VM hangs.
- Squeak files (`source.st`, `.changes`) use CR line endings: `tr '\r' '\n'` before reading them.

## Conventions that matter

- Squeak `rounded` rounds half away from zero: use `support.st_round`, not `round()`.
- Headings are IMU yaw in degrees. `Point.bearing_to` is Squeak's `bearingToPoint:` (0 = -y);
  navigators use `(bearing - 90) % 360`. A positive `rotation_speed` decreases yaw.
- Servo lists are ordered by servo id 1..16. The standing pose is computed by `standing_pose()`
  (the IK at rest), so it always matches where the gait starts.
- Roz is driven only by the web URC (a phone browser on `~/urc-web`, a copy of `../urc-large/web`, served by `roz/urc_web.py`); ESP-NOW and its 250-byte limit no longer apply to Roz.
