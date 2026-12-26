

https://github.com/user-attachments/assets/14d6b1c9-f19c-4658-8716-5562af4fe47c

# Quadcopter simulator with four FOC ESCs

Betaflight flies a simulated quadcopter in Gazebo, and each of its four motors is driven by its own running copy of my sensorless FOC (field-oriented control) ESC firmware, against a C model of the motor and inverter. It tests the firmware with the throttle demands of real flight-controller software, plus wind, ground contact and propeller strikes.

![Simulated quadcopter above the launch pad in Gazebo](docs/images/flight.png)

**Status (December 2026): simulation only.** The ESC board has not been built, no hardware is driven, and nothing here has been compared with a real flight.

[![Simulated flight around the course, with a play symbol](docs/images/course_telemetry.jpg)](https://ck20000.github.io/foc-sitl-3d.html)

Simulated flight around the course, with telemetry from that flight. Select the picture to watch the video on the project page.

- Betaflight 2026.6.0-alpha SITL (software in the loop), Gazebo Harmonic with the DART physics engine, ROS 2 Jazzy
- Four independent firmware copies, each at 48 kHz; physics step 125 µs (8 kHz)
- Contact on a propeller becomes a load torque on that motor's shaft
- Fault recorder at 8 kHz, flight logs with 3D replay, eight ROS 2 topics

## Results (all simulated)

| Test | Result |
|---|---|
| Calm hover, compared with the original C simulation | 34.34 % throttle and 5,188 RPM in both; same phase currents |
| Wind and gusts on a free body, compared with an independent calculation | within 5 × 10<sup>−10</sup> m/s |
| Propeller strike, each motor in turn (1.5 m/s drop onto a peg) | about 5,190 RPM to under 25 RPM; firmware fault after 21 to 36 ms; the other three motors are not braked |
| Scripted Betaflight flight | takes off, holds a fixed throttle, lands and disarms without a fault |

![Motor speed and phase currents during a propeller strike](docs/images/strike.png)

Full numbers, timing and test conditions are in the [verification report](docs/REPORT.md).

## Limits

- **Original firmware.** This is the firmware before the improvements in the [FOC ESC repository](https://github.com/CK20000/FOC-ESC-firmware-digital-twin-and-DShot-input-STM32G431-) (its `baseline/` folder). The improved version needs the more accurate motor model there and has not been flown here yet.
- **Recorded flights are short:** scripted runs, close to the ground, without altitude hold. The obstacle course takes about 46 s; the check and `--wind` flights take about 17 s.
- **Strike loads are not calibrated.** Contact is rigid and friction is assumed, so a propeller stops faster than a real one would.
- **Current after a fault is not realistic.** The motor model ignores the firmware switching its outputs off.
- **Airframe values are assumed**, not measured. The DShot decoder is bypassed: throttle is set directly.
- **Not hard real time.** Some 125 µs steps take longer than 125 µs to compute, more often with the 3D view open.

Every modelling assumption is listed in the [model reference](docs/MODEL.md).

## Requirements

- x86-64 Ubuntu 24.04, or the same under WSL2
- ROS 2 Jazzy in `/opt/ros/jazzy`, with `ros-jazzy-ros-gz` (this brings Gazebo Harmonic)
- GCC, G++, CMake, Ninja, Python 3.12
- Four or more physical CPU cores are recommended

```bash
sudo apt install build-essential cmake ninja-build ros-jazzy-desktop ros-jazzy-ros-gz
```

### Betaflight

Betaflight is not included, because it has its own licence (GPL-3.0). **The version matters:** later versions changed the sign conventions of the simulator link, and the 2026.6.1 and 2026.6.2 releases fail the sign tests here. This commit passes them, and it reads the settings in `eeprom.bin`:

```bash
git clone https://github.com/betaflight/betaflight.git
cd betaflight
git checkout 68899c55a
make TARGET=SITL
cp obj/betaflight_2026.6.0-alpha_SITL ../foc-quadcopter-sitl/sitl/bin/
```

The last line expects both repositories side by side. The settings in `eeprom.bin` arm on AUX1, select Angle mode on AUX2 and limit throttle to 67 %.

## Build and check

```bash
cd foc-quadcopter-sitl
bash lab build
bash lab check          # add --gui to include a flight with the 3D view
```

The check takes a few minutes and ends with `PASS functional checks`. Flights are refused until it has passed, and again after any change to the code. If Betaflight differs from the build used for the report, the check prints a note and continues.

On a slow or busy computer the scripted flight can fail because Betaflight is not ready to arm in time. Close other programs and run the check again.

## Fly

**Without a transmitter** (scripted sticks):

```bash
bash lab demo --gui
bash lab demo --wind --gui
```

**With a RadioMaster Pocket** as a USB joystick (EdgeTX "Classic" mode):

```bash
bash lab radio
bash lab fly --rc pocket --gui
```

1. Before starting, set throttle low, CH5 low (disarmed) and CH6 high (Angle mode).
2. Wait at least 7 seconds for Betaflight to boot, then arm with CH5.
3. Disarm with CH5 and stop with Ctrl+C. Add `--wind` for gusts.

Under WSL2 the radio must first be passed through with `usbipd`. If the quadcopter does not arm, look for `Arming disabled` in the `bf.log` of the newest folder in `runs/`.

**Replay** the last flight in 3D, without physics:

```bash
bash lab replay --speed 0.5
```

Each flight is saved in its own folder under `runs/`. The recorded values and ROS 2 topics are described in the [model reference](docs/MODEL.md#live-data-and-records).

## What is here

```text
firmware/         FOC firmware (foc_core.c is locked by its hash)
sil/              C model of motor, inverter and STM32 registers
sitl/             Gazebo system, Betaflight link, transmitter input, fault recorder
world.py          Generates the airframe and the course
run.py, replay.py, dashboard.py, stream.py   Flight, replay, ROS 2 and logging
lab, env.sh       Launcher; keeps all generated files inside this folder
tests/            Checks; tests/reference/ is the original C simulation
docs/             Report, model reference and recorded data (checks.zip)
eeprom.bin        Betaflight settings
```

`tests/reference/stock.so` is a compiled x86-64 copy of the original firmware and motor model. The hover comparison uses it as a fixed reference.

## How it was made

The author built the original C simulation: the link between Betaflight and four firmware copies, the motor and airframe loop, and the transmitter input. An AI coding agent built the Gazebo and ROS 2 version from it and wrote the checks and the report. The goal set by the author was to keep the firmware core unchanged and test it under flight loads.

Project page: [ck20000.github.io/foc-sitl-3d.html](https://ck20000.github.io/foc-sitl-3d.html)

## Licence

MIT, see `LICENSE`. Betaflight, Gazebo and ROS 2 are not included and keep their own licences.
