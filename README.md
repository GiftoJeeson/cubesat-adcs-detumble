# CubeSat ADCS: B-dot Detumbling

![CI](https://github.com/GiftoJeeson/cubesat-adcs-detumble/actions/workflows/ci.yml/badge.svg)

A B-dot magnetic detumbling controller for a small satellite, written as portable C and verified against a Python attitude simulator. The simulator models the orbit, Earth's magnetic field, a noisy magnetometer, a magnetorquer coil and the satellite's rigid-body motion, and the controller is tested in closed loop from random starting conditions.

> **Status: work in progress, simulation and emulation only.** There is no hardware. The controller runs as a 100 ms FreeRTOS task on an emulated STM32F407 in Renode, connected to a Python plant over a UART socket (see [Firmware in Renode](#firmware-in-renode)). All physical values are illustrative assumptions (see [Limitations](#limitations)).

## Highlights

- **Attitude simulator in Python:** quaternion kinematics and rigid-body dynamics with a 4th-order Runge-Kutta integrator, checked by physical conservation laws (torque-free motion keeps angular momentum and energy to about 1e-14 relative error).
- **Circular orbit and magnetic field:** a 500 km, 51.6 degree orbit with a simplified dipole field, checked against real-world anchors (equatorial surface field about 31 uT, orbit period at 400 km about 92 to 93 min).
- **Realistic sensing and actuation:** magnetometer noise (30 nT), leakage from the coil into the magnetometer, a first-order coil response (3 ms) and a 0.05 A m^2 dipole limit.
- **B-dot controller with safety checks:** filtered derivative, saturation that keeps the direction, zero command on stale, implausible or not-a-number data, and a clean restart after bad data.
- **The same controller in C:** 32-bit float implementation with no dynamic memory, cross-checked against the Python reference on 514 recorded samples (largest difference about 4e-9 A m^2) and then run **inside the closed-loop simulation** with identical results.
- **Requirement-driven:** a requirement that turned out to be wrong (30 minutes) was corrected from an eight-case study (see [Results](#results)).

## How it works

```mermaid
flowchart LR
    ORB["Orbit<br/>500 km, 51.6 deg"] --> FLD["Earth field<br/>dipole model"]
    FLD --> MAG["Magnetometer<br/>noise + coil leakage"]
    BODY["Rigid body<br/>quaternion, RK4"] --> MAG
    MAG --> CTRL["B-dot controller<br/>Python or C"]
    CTRL --> COIL["Magnetorquer<br/>3 ms response, 0.05 A m^2 limit"]
    COIL -- "torque = dipole x field" --> BODY
```

The controller commands a magnetic dipole opposite to the rate of change of the field measured in the satellite's own frame (`m = -k * dB/dt`). Each 100 ms control frame is split so that the coil does not disturb the sensor:

| Time in frame | Action |
|---------------|--------|
| 0 to 20 ms | Coils off (quiet window, the coil current dies away) |
| at 20 ms | Magnetometer is read, B-dot is computed, a new dipole is commanded |
| 20 to 100 ms | The command is applied |

A full-power coil changes the magnetometer reading by about 10 uT in this model, roughly 30 times more than the field change the controller needs to detect, so measuring while the coil is on would mostly measure the coil.

## Results

### Model checks

<img src="docs/orbit_field.png" alt="Simplified dipole field along a 500 km, 51.6 degree orbit" width="640">

*Field components and strength over two orbits: 24.5 to 41.3 uT, with two strength peaks per orbit (the northernmost and southernmost points).*

### Detumbling from random starting conditions

<img src="docs/detumble_study.png" alt="Angular rate versus time for eight random starting conditions" width="720">

Eight starting conditions, each with a spin of 5 deg/s about a random axis, random attitude and random orbit phase (`sim/detumble_study.py`):

| Seed | Time to stay below 0.5 deg/s | Final rate after 3 h |
|------|------------------------------|----------------------|
| 0 | 71.2 min | 0.11 deg/s |
| 1 | 61.0 min | 0.10 deg/s |
| 2 | 47.8 min | 0.15 deg/s |
| 3 | 79.0 min | 0.14 deg/s |
| 4 | 44.2 min | 0.13 deg/s |
| 5 | 46.3 min | 0.14 deg/s |
| 6 | 27.0 min | 0.16 deg/s |
| 7 | 67.2 min | 0.10 deg/s |

**What the curves show.** The spin drops quickly to about 1 deg/s and then decays slowly. B-dot only sees rotation that changes the field in the satellite's frame, and spin about the direction of the field changes nothing the sensor can see. That part is removed only as the orbit slowly turns the field direction, which takes a good part of an orbit (94.5 min). The spin does not reach zero: it ends near 0.1 deg/s, close to the orbital rate itself.

**A requirement corrected by evidence.** The first draft of ADCS-05 said 30 minutes, taken from a single run. The study showed settling times from 27 to 79 minutes, so the requirement became 90 minutes (see [docs/requirements.md](docs/requirements.md)).

### C controller versus Python reference

`sim/compare_c_python.py` runs the eight cases twice, once with the Python controller and once with the C controller (as a separate program exchanging samples over a pipe), for 90 simulated minutes. The settling times are identical and the largest spin-rate difference over the whole history stays below the 0.01 deg/s limit.

### Firmware in Renode

The firmware (`stm32/`) runs on an emulated STM32F407 in Renode. USART2 is bridged to a TCP socket, and `sim/firmware_loop_test.py` plays the plant: it sends one magnetometer frame, waits for the matching command frame, and compares the dipole with the Python reference. The firmware receives bytes in the USART2 interrupt, parses frames with `core/adcs_link.c`, and a control task running every 100 ms (`vTaskDelayUntil`) calls `core/bdot.c` through `core/adcs_app.c`. Each command frame carries the overrun count and the maximum wake-up jitter.

| Run | Result |
|-----|--------|
| Normal build, 1000 frames | 1000 of 1000 replies matched in sequence and dipole (within 1e-4 A m^2 of the Python reference), overruns 0, max jitter 0 ms |
| Stress build (every 20th frame delayed by 150 ms), 200 frames | all replies matched, overruns 17, max jitter 50 ms |
| Garbage bytes and a bad-CRC frame before every 50th frame | ignored, replies unaffected |
| Closed-loop detumbling, firmware as the controller (`sim/compare_firmware_python.py`, seed 0, 600 simulated s, 6000 frames) | spin-rate history equal to the Python controller's (largest difference below 0.0001 deg/s), 0 overruns, 0 stalls |

Jitter and overruns are measured in Renode's emulated time against the 1 ms FreeRTOS tick, so they show scheduling behaviour in the emulator, not on a real chip. The 0 ms in the normal run is expected with no competing load. The stress build exists to show that the counters respond. In one earlier 200-frame run the check failed at frame 1 after a round trip of about 1.2 s (wall clock). The likely cause is a link stall that let the 500 ms data-age limit expire, but this was not confirmed. The test now restarts its reference after such a stall and prints it.

## Requirements and verification

| ID | Requirement (short form) | Verified by | Status |
|----|--------------------------|-------------|--------|
| ADCS-01 | One control run per 100 ms frame | Simulation loop, and a 100 ms `vTaskDelayUntil` task in Renode (0 overruns in 1000 frames) | Simulated and emulated |
| ADCS-02 | Coils off, settle, then measure, command for the rest of the frame | Simulation, plus a comparison with reading while the coil is on | Simulated only |
| ADCS-03 | Dipole never above 0.05 A m^2 per axis | Unit tests in Python and C | Verified |
| ADCS-04 | Zero command for stale, implausible or NaN data | Unit tests in Python and C | Verified |
| ADCS-05 | From 5 deg/s to below 0.5 deg/s within 90 min | Eight-case closed-loop study (worst case 79.0 min) | Met in simulation |
| ADCS-06 | Count frame overruns, report maximum jitter | Counters in the command frame, read by `sim/firmware_loop_test.py` in Renode; stress build gives 17 overruns and 50 ms jitter | Met in emulation |
| ADCS-07 | Interface frames with sequence number and CRC-16 | C and Python parsers cross-checked on shared vectors; bad-CRC frames ignored by the firmware in Renode | Met in emulation |

Full text: [docs/requirements.md](docs/requirements.md). Assumptions: [docs/parameters.md](docs/parameters.md). Open design questions: [docs/open-questions.md](docs/open-questions.md).

**Tests:** 37 Python unit tests (one runs only when the C wrapper is compiled), 23 C checks, and 514 golden vectors recorded from the Python reference. GitHub Actions builds the C code with warnings treated as errors and runs everything on every push.

## Build and run (Windows, PowerShell)

Requirements: GCC, Python 3.10 or newer, Git.

```
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install numpy matplotlib

.\scripts\test.ps1

python sim/detumble_study.py
python sim/compare_c_python.py
```

`scripts/test.ps1` compiles the C wrapper, runs the Python tests, then builds and runs the C tests. The study scripts take a few minutes because they simulate 3 hours (or 90 minutes) per case and run the cases in parallel.

To regenerate the golden vectors from the Python reference: `python sim/make_bdot_vectors.py`.

## Design decisions

- **Test first, with physics checks.** The integrator is validated with conservation laws, not with a made-up answer, and the orbit and field with real-world values.
- **Portable core.** `core/bdot.c` has no hardware calls, no dynamic memory and no globals. All state lives in a structure that the caller owns.
- **Golden vectors, then closed loop.** The C code is first compared with the Python reference on recorded samples (including saturation, stale data and implausible fields), then run in the full loop. Matching samples alone would not prove the controller correct, since a mistake in the reference would be copied.
- **Controls for every claim.** A run with the gain set to zero shows that the spin only changes because of the controller.
- **Requirements follow evidence.** ADCS-05 was changed after an eight-case study.

## Limitations

- All physical values (inertia, orbit, noise, coil, thresholds) are illustrative, not from a real mission.
- The magnetic field is a simplified dipole aligned with the rotation axis, fixed in the inertial frame. The real field is tilted, offset, rotates with the Earth and has smaller irregular components (IGRF).
- Only eight starting conditions were tested, all with a spin of 5 deg/s. The 90 minute limit is a statement about this set, not a proof for every case.
- The controller gain and filter were chosen by hand and are not optimised. In one test a larger gain was worse, because noise in the derivative dominates.
- The 20 ms quiet window is an assumption, and it lowers the average torque by about 20 %.
- The magnetometer model has random noise only: no bias, scale error, misalignment or calibration. The coil model is first order. There is no sun, eclipse, drag, residual magnetism or other disturbance torque.
- The firmware has run only in the Renode emulator, never on a microcontroller. Jitter is measured in emulated time and says little about real hardware.
- The 20 ms coil-off window (ADCS-02) is implemented in the plant loop, not in the firmware: the firmware has no coil output and the UART protocol has no coil-off message. The firmware–plant loop runs in lock-step (the plant waits for each reply), so it checks the control path and protocol, not real-time pacing. Only one case (seed 0, 600 s) has been run this way.

## Roadmap

- Run all eight cases for the full 90 minutes against the firmware, and move the plant from lock-step to a timed run.
- Connect it to the satellite's mode manager in [cubesat-obc](https://github.com/GiftoJeeson/cubesat-obc), so that its DETUMBLE mode runs this controller.
- A larger random study and a standard magnetic field model.

## Repository layout

| Folder | Contents |
|--------|----------|
| `core/` | Portable C: B-dot controller, link protocol, per-frame application logic |
| `stm32/` | STM32CubeIDE project: FreeRTOS firmware for the STM32F407 and the Renode script |
| `sim/` | Python simulator (orbit, field, rigid body, sensor, coil, controller), C wrapper, Renode test client, studies and demos |
| `tests/` | Python and C unit tests, golden vectors |
| `docs/` | Requirements, parameters, open questions, result images |
| `scripts/` | Test script |

## Author

Gifto Jeeson, Electrical and Electronics Engineering student, Karunya Institute of Technology and Sciences. [LinkedIn](https://www.linkedin.com/in/giftojeeson/)
