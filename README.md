roz
===

Roz is my quadruped walking robot. I built the first version about 17 years ago, and it has been
through several controllers since: Arduino, then MicroPython on an STM32F405, then Python on a
Raspberry Pi Zero, then Squeak Smalltalk on the Pi. As of December 2026 it runs Python again.

![Roz standing](Roz-Standing.jpg)

## System

- **Raspberry Pi Zero** runs the main control loop in Python (`python/`): sensors, inverse
  kinematics, gait and navigation, at 50 Hz.
- **Servo bus** (Dynamixel protocol 1.0, 1 Mbaud, USB interface on `/dev/ttyACM0`) connects
  - 16 AX-12 servos: 4 legs × coxa/femur/tibia, head yaw/pitch, tail base/end
  - the **head board** (id 131, `head/`): five time-of-flight range sensors, IMU, optical flow
  - the **power board** (id 132, `powerBoard/`): power source and the start button
- **URC**: the web URC (separate repo, `urc-large/web`), a phone browser on a page the Pi serves
  over WiFi (`python/roz/urc_web.py`). It starts, pauses and ends missions, displays telemetry, and
  has screens for the sensors, servos, power and calibration. (Until Dec 22, 2026 a handheld URC
  talked ESP-NOW to an ESP32 bridge on the Pi's UART; Roz no longer uses it.)

## Repository layout

| path | contents |
|---|---|
| `python/` | the robot code, see [python/README.md](python/README.md) |
| `head/`, `powerBoard/` | MicroPython firmware for the bus boards |
| `kicad/` | current board designs |
| `smalltalk/` | the Squeak Smalltalk version the Python was ported from (reference) |
| `legacy/micropython-2016/` | the STM32 MicroPython era code and rev 0.2 power board |

## Quick start

    cd python
    python3 -m roz --sim --mission "Quick Trip" --echo   # no hardware needed
    python3 -m unittest discover -s tests
    python3 -m roz                                        # on the robot, missions from the URC
