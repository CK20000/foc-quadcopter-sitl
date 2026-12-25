# Verification report

**Functional checks passed. Hard real-time isolation is not established.** Tested in Ubuntu 24.04 WSL2 with an x86-64 Betaflight 2026.6.0-alpha and EEPROM, Gazebo Harmonic 8.15.0 (DART / ODE collision detection), ROS 2 Jazzy and the WSLg OGRE2 viewer. Run `bash lab build` then `bash lab check --gui` as described in the [README](../README.md). The copied FOC core is byte-identical; SHA-256 `dbd8a61257f549019a2bf36894eb862d68ff18e32139e727d3d51450d0543e0c`.

## Before flight

- **Axes passed:** five-link mass, COM, inertia and arm checks; free fall; four independent 1 N rotor pulses; identical first steps at both host dispatch rates. Positive and negative X, Y and Z probes went through the flight packet converter and the actual controller. MSP reported the expected accelerometer, gyro and attitude; yaw zero in Gazebo read east, 90°. Signed mixer responses were restoring on all three axes. ANGLE roll/pitch and disarm also passed.
- **Calm, contact-free hover passed before disturbances.** Original body + original propulsion + four stock motor libraries versus DART + four rebuilt motors. Same seeds. Two seconds spin-up (0.25 s off, then 0.055 until 1.125 s, then individual trim), one second released from 3 m. A stock-only thrust search sets the four test inputs. Each simulator estimates a zero vertical-speed crossing from the center and two collective offsets of ±0.002. No trim is injected during flight. The tiny difference is numerical interpolation, not transmitter resolution.

| Calm stand | Original | Gazebo | New minus old |
|---|---:|---:|---:|
| Normalized motor collective at hover | 34.342300% | 34.342301% | +0.000000428 percentage points |
| Mean shaft RPM | 5,187.5605 | 5,187.5605 | 0.0000 |
| Raw phase RMS U / V / W, A | 7.29133 / 7.65071 / 8.39356 | 7.29133 / 7.65071 / 8.39356 | 0 / 0 / 0 |
| ADC phase RMS U / V / W, A | 7.28758 / 7.65446 / 8.39387 | 7.28758 / 7.65446 / 8.39387 | 0 / 0 / 0 |
| Mean current-vector magnitude, A | 10.98711 | 10.98711 | 0 |
| Mean ESC bus, V | 24.73574 | 24.73574 | 0 |
| Vertical displacement, mm | 0.000 | −0.166 | −0.166 |

RMS pools all four motors and all six PWM samples per tick in the center trial. At each of the three matched commands, individual motor RPM and current summaries agreed at recorded precision. The stand checks limits of 0.02 percentage points collective, 5 RPM and 0.03 A per phase, among other checks. Unchanged C motors are expected to match in still air: the independent body result and closed-loop flight are separate tests.

## Controller flights and timing

Real Betaflight flew the original and new models using the same AETR script. At **1484 µs throttle** during seconds 11–14, stock / new headless / new with viewer averaged **5,185.579 / 5,185.672 / 5,185.694 RPM**. New minus old: **+0.093 / +0.115 RPM**; largest pooled phase RMS difference **0.00039 A**. Mean vertical speeds were −0.024, +0.048 and −0.006 m/s respectively. This was not altitude hold; peak COM heights differed (0.329, 0.766 and 0.439 m). The old height datum starts at zero; Gazebo rests at 0.048 m. Each simulation took off, landed and disarmed without a FOC fault. The asynchronous controller and real contacts prevent identical trajectories. An independent Jazzy subscriber verified all eight published topics.

| 17 complete one-second windows, 136,000 ticks each | Headless | Live viewer |
|---|---:|---:|
| Mean wall interval, µs | 125.75 | 127.28 |
| Mean active work, µs | 97.07 | 112.20 |
| Of that, all 24 C motor/FOC cycles, µs | 11.50 | 12.82 |
| Worst work, µs | 5,170.9 | 7,149.7 |
| Work over 125 µs | 10,265 | 27,296 |
| Real-time factor | 0.9940 | 0.9821 |
| Maximum RC interval, ms | 4.36 | 8.13 |
| Mean wall interval airborne, seconds 10–14, µs | 125.00 | 125.00 |
| Airborne work overruns, 32,000 ticks | 488 | 835 |

The fixed **125 µs simulated** tick advances all six PWM cycles per motor without skipping. Each 17.25 s session produced 1,104 snapshots, with no reported local IMU send or log failures. Betaflight motor packets averaged about 1,754 / 2,022 per second, not 8 kHz. Rendering never gates simulation but the paired full-run wall means differed by **1.53 µs** on this CPU-rendered WSL system. This pair is not a bound on latency or a controlled attribution of all jitter. Use headless plus replay for timing-sensitive work.

## Disturbances and faults

The ground supported all feet without prop braking. The five-second free-body wind and gust test matched an independent integration of the specified drag law within \(5\times10^{-10}\) m/s. A separate windy Betaflight run peaked at 0.757 m and ended 7.507 m north of the start without position hold or a fault. A distant static obstacle was activated before impact.

A 1.5 m/s drop onto an 11 mm peg under **each** rotor, compared with a no-peg control, changed the struck shaft speed and current without braking the other three on the first loaded tick. Load released on separation. Both rotation senses passed the dissipative shaft test. All four strikes triggered **real state 5** in the unchanged firmware, with 50 subsequent samples logged. No fault or stall was scripted.

| Rotor | RPM before → first loaded tick | Time from first load to FAULT |
|---|---:|---:|
| M0 | 5,189.45 → 22.46 | 21.000 ms |
| M1 | 5,190.31 → 23.20 | 35.625 ms |
| M2 | 5,190.71 → 24.05 | 32.000 ms |
| M3 | 5,186.40 → 18.50 | 27.125 ms |

![Measured rear-right strike with independent unstruck motor and firmware phase currents](images/strike.png)

**Limits:** projected 115 mm arms, isotropic inertia, assumed hub mass split, ideal COM IMU, linear wind drag, 127 mm swept disks and assumed friction are documented in the [model reference](MODEL.md#model-contract-and-assumptions). Strike loads are not calibrated for damage. The inherited plant ignores CCER gating and can retain current after FAULT; do not treat that residual as measured hardware behavior. The RadioMaster input, arm interlock and disconnect were tested with simulated Linux input events; **no physical transmitter was attached**.

[Recorded data and test output](checks.zip) preserve this run separately from future checks; local folder paths in its logs were shortened, and the Betaflight logs were left out. The native Gazebo capture below is from a separate calm live-view flight, not the scripted peg fixture.

![Gazebo Harmonic live flight above the launch pad](images/flight.png)
