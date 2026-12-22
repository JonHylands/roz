# "I'm Roz": the dance, where it stands

Notes for picking the dance up again (written 2026-12-22, the day it was made). The code is
`python/roz/dances.py`; the mission is Dances → "I'm Roz".

## What it is

Roz dances to Jon's song "I'm Roz" (`~/Downloads/ImRoz.mp3`, 59.5 s). The phone running the web URC
plays the song from its own speaker; Roz moves to it. Everything is feet planted except the
breakdown, where the left front leg lifts, swings up almost vertical and waves.

## How it works

- **The song on the phone.** `urc-large/web/js/song.js` loads the song named for the mission in
  `songs/songs.json` when the run screen opens, starts it on the tap that starts the mission, and
  pauses it with the mission. The mp3 isn't in git: copy it into `urc-large/web/songs/` (and
  `~/urc-web/songs/` on the Pi).
- **Sync.** Roz keeps a run clock from the tap (`Robot.run_seconds`, less pauses), and the dance
  takes its song time from that clock, so Roz may still be standing up when you tap and joins the
  song where it is. `offset_ms` in `songs.json` shifts the song against Roz: + holds the song back
  (Roz earlier against it). It's 125 now: Jon judged 100 a touch late, 150 early. Edit it on the Pi
  in `~/urc-web/songs/songs.json` and reload the page; no restart needed.
- **The beat.** 110 BPM, the first downbeat at 0.213 s (checked with librosa: 110.04 BPM, onsets
  within ~2 ms of that grid; librosa's own beat times sit ~45 ms later, at the energy peaks).
  Sections: intro bars 0-2, verse 4-11 (a line a bar), a silence at 12.1, "I'm ROZ!" at 12.3, chorus
  12-15, half-time breakdown 16.3-19.2, chorus 19.3-23, tag, outro "...I'm Roz." at 25.2.25.
- **The choreography** is a `Timeline` of key poses (`BodyPose`: body, head, tail, the foot, the leg
  raise) at bar/beat positions, blended with curves: `pop` (still for `POP_HOLD` = 15% of the move,
  then fast, easing into the pose on the beat), `out`, `ease`.
- **Fitted to the limits.** Every key pose is checked with `bodylimits.problems` (joint stops,
  interference tables, reach, the floor under hips, tail and nose, and balance with a foot up) and
  scaled back to 92% of the largest that passes, so the dance can ask for big moves. The fitting
  takes ~2.3 s on the Pi, so `ImRozNavigator.prepare` does it before Roz stands up (cached).
- **The speed governor.** Each cycle no servo moves more than 27 units (legs) or 28 (head, tail):
  what the AX-12s really manage under load, measured from the cycle logs. If a pose asks more, Roz
  goes as far as that allows, every joint together, so the feet stay planted and no servo lags the
  others.
- **The raised leg.** `RozLeg.raised` (`BodyPose.leg_raise` 0..1, `leg_wave` in degrees at the coxa)
  blends the IK solution toward a joint-space pose: femur 70° up, the knee opened 190° (the tibia
  flipped up, Jon's idea). It waves backward only (-35°): forward it meets the head when the head is
  turned that way. The body is shifted over the other three feet first; `bodylimits` checks the
  centre of mass stays inside their triangle (`BALANCE_MARGIN_MM`).

## What changed, run by run (Jon's feedback)

1. First version: muted, the leg should come up higher and faster. → Moves twice the size, hits
   that stop on the beat, the leg raised in joint space, the fit to limits, the governor.
2. About 1.5 s late: the dance counted from its first cycle and fitted its poses after the tap. →
   The run clock from the tap; the fit done before standing.
3. Slightly late, some moves cut off. → `offset_ms` 100; the hits hold then snap (the old curve
   stopped dead, the servos overshot and sprang back); the half-beat moves sized to finish.
4. More jank; the leg waved during "lift one leg". → The governor lowered to the real servo speeds
   (the tail had fallen up to 177 units behind); the leg lifts on "lift one leg" (bar 18), waves on
   "wave it high", down before STAND. The next run's log: every move reached at least 95%.
5. A touch late at 100 → `offset_ms` 125: "looked much better".
6. The last "I'm Roz" had no head lift (it nodded from a pose already tall) → a dip, then the lift.
   **Commit 7b1c53f: not on the Pi yet (Roz was off).** Rsync `python/` and restart the service.

## The open question: is Roz early?

Jon's wife's video of the 16:19 run (`~/Downloads/20261222_161950.mp4`, on the desktop) says Roz moves
about **200 ms ahead** of the music it hears, steady over the whole song: the hits stop ~125 ms
before their beat (median of 58). That's the opposite of what Jon saw by eye (100 looked late).
Either the recording phone's sound and picture are out of step, or the hits read as on time when
they snap rather than when they settle. Next: record again with a clapper (two or three sharp,
visible hits, near the recording phone, before starting the mission) to measure the recording's
own A/V offset. The annotated video (a marker on every beat) is `~/Downloads/ImRoz-beats.mp4`.

## Tools

`python/tools/dance/` (scratch analysis, not part of the robot code):

| Script | Needs | What |
|---|---|---|
| `reach.py` | roz | sim: how far each move gets before the next starts (moves cut short by the governor) |
| `lag.py` | roz | sim: cycles the governed pose trails the timeline |
| `jumps.py` | roz | sim: the largest servo step per cycle, by section |
| `track.py run.jsonl ...` | roz logs | real run: how far each servo lags its goal, by section |
| `align.py rec.wav song.mp3` | venv | where the song starts in a recording (cross-correlation) |
| `motion.py video.mp4 out.npy` | venv | per-frame motion of the robot (optical flow, camera shake removed) |
| `sync.py run.jsonl TAP_MS SONG_S` | venv | delay between the song, the commands and the visible motion |
| `overlay.py in.mp4 out.mp4 SONG_S RATE` | venv | the video with a beat marker and the move names |

The video scripts run from a work folder holding `video/` (`video/pts.txt`: the frame timestamps,
`ffprobe -v error -select_streams v:0 -show_entries frame=pts_time -of csv=p=0 in.mp4`;
`video/motion.npy` from `motion.py`; the audio from `ffmpeg -i in.mp4 -vn -ac 1 -ar 22050 audio.wav`).
Phone videos can claim 120 fps and be 30: ffmpeg must use `-fps_mode passthrough` and the real
timestamps. The rest need numpy, scipy, OpenCV and librosa, which aren't installed system-wide:

    python3 -m venv ~/.venvs/analysis
    ~/.venvs/analysis/bin/pip install numpy scipy opencv-python-headless librosa
    ~/.venvs/analysis/bin/python -I python/tools/dance/align.py audio.wav ~/Downloads/ImRoz.mp3

The venv exists on the desktop only so far. The run logs (`logs/runs/`) aren't in git, but Dropbox
shares them; `rsync -a roz:roz-py/logs/runs/ logs/runs/` pulls new ones.
