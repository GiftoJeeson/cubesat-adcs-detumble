# Requirements (draft)

| ID | Requirement |
|----|-------------|
| ADCS-01 | The controller shall run once per 100 ms frame. |
| ADCS-02 | In each frame, the controller shall switch the magnetorquers off, wait the coil settling time (assumed 20 ms), sample the magnetometer, compute the dipole command, and apply it for the rest of the frame. |
| ADCS-03 | The commanded dipole on each axis shall never exceed 0.05 A·m². |
| ADCS-04 | The controller shall command zero dipole if the magnetometer data is older than 500 ms or its magnitude is outside 10 to 80 microtesla. |
| ADCS-05 | In simulation, for each of the eight starting conditions defined in sim/detumble_study.py (spin of 5 deg/s about a random axis, random attitude and orbit phase), the angular rate shall fall below 0.5 deg/s within 90 minutes and stay below it. |
| ADCS-06 | The firmware shall count frame overruns and report the maximum frame jitter in telemetry. |
| ADCS-07 | Interface frames shall carry a sequence number and a CRC-16, and frames with a bad CRC shall be rejected. |


## Verification status

- ADCS-06 and ADCS-07: exercised in Renode (emulated STM32F407) with `sim/firmware_loop_test.py`. See the README section "Firmware in Renode". Not tested on hardware.

## Revision history

- ADCS-05 changed from 30 minutes to 90 minutes. The first value came from a single simulation run. An eight-case study showed settling times from 27 to 79 minutes (worst case 79.0 min).