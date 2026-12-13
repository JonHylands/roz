# Roz (Python)

Python port of the Squeak Smalltalk Roz code: the `Roz-Jon.105` Monticello package (31 May 2024)
plus the two uncommitted Nov 2025 edits in `Roz-64bit.image` (`Robot>>setupToRun` and
`RozLeg>>doLegIK:`). It started from `../rPiZeroCode`, which is kept unchanged for reference.
Where the two differed, the Smalltalk version was taken as correct.

Needs Python 3.9+ and `pyserial`. Nothing else: the button is read over the bus now, so `RPi.GPIO`
is no longer needed, and `simple_pid` went with the old dead-reckoning navigator.

## Running

    python3 -m roz                         # stand, then take missions from the URC
    python3 -m roz --mission Wander        # no URC: stand and run one mission now
    python3 -m roz --sim --mission "Quick Trip" --echo   # no hardware at all
    python3 -m roz.tools scan | voltage | pose | sensors | led ID

Ports default to `/dev/ttyACM0` (servo bus) and `/dev/ttyAMA0` (URC bridge). Override them with
`--port` and `--urc-port`, or with `ROZ_BUS_PORT` and `ROZ_URC_PORT`. Logs go to
`logs/YYYY-MM-DD-roz.log` in the same pipe-separated format as the Smalltalk logs.

Tests, which include goal positions dumped from the Smalltalk image:

    python3 -m unittest discover -s tests

## Layout

| module | Smalltalk classes |
|---|---|
| `interface.py` | BioloidInterface, BusError (also replaces rPi bus/packet/serial_port) |
| `robot.py` | Robot, Roz, Servo, RobotJoint, RobotHead/Tail, RozLeg, Gait, GaitGenerator, PoseTransition |
| `sensors.py` | RangeSensor, IMUSensor, FlowSensor, ButtonSensor, PowerSensor, SensorGroup, SensorManager, LocationManager |
| `navigators.py` | RandomWalk ("Wander"), QuickTrip, Simple, LidarScan, RozIMUCalibration |
| `fsm.py` | FSMState, FiniteStateMachine |
| `urc.py` | URCInterface (JSON lines to the ESP32 bridge in `../urc/urc_peer`) |
| `support.py` | Point3D, Metro, RingBuffer, Orientation, Motion, IKSolution, Squeak `rounded`/`bearingToPoint:` |
| `sim.py` | (new) fake bus for running without hardware |

## Run flow

1. Connect, open the URC link, stand up (2 s slow-in/slow-out to `STANDING_POSE`), then pause.
2. Wait for `MISSION-STARTED` from the URC, which picks the navigator by mission name.
3. A 20 ms cycle runs sensors, IK and gait, then the navigator, while unpaused. `MISSION-STATUS`
   pauses and resumes. Telemetry goes out every 100 ms.
4. `MISSION-ENDED` finishes the navigator, then the flow returns to step 1.

## Changes from the old rPi Python

- Sensors moved to the bus. The head board (131) returns ranges, IMU and flow in one 20-byte read
  from register 26. The power board (132) has power at register 29 and the button at register 31.
  As in the Smalltalk, button and power are not polled in the main loop
  (`SensorManager.poll_button_and_power`).
- No servo interpolation. IK goal positions are sync-written every cycle.
- Gait: lift height is 25, the step table has a different shape, and diagonal leg pairs are
  half a cycle apart.
- IK: Smalltalk rounding, a clamped `acos`, and the Nov 2025 tibia formula.
- New standing pose. Position comes from the dead-reckoning LocationManager (it replaces the old
  Odometer). Missions run from the URC.
- Removed: KeyedNavigator, DeadReckoningNavigator, TestNavigator, ReactionNavigator, and the
  camera/apriltag experiments (all still in `../rPiZeroCode`).

## Deliberate differences from the Smalltalk

These are robustness fixes only; none changes the kinematics or navigation logic.
- Before the first reading, range sensors count as "no obstacle". Smalltalk would fail comparing nil.
- `MISSION-ENDED` before any mission is ignored.
- Telemetry leaves out `rv` until a voltage has been read, because the URC formats it with
  `{:.1f}`. Positions are rounded to 0.1 mm to stay well under the 250-byte ESP-NOW limit.
