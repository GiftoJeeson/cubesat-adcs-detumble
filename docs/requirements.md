# Requirements (draft)

| ID | Requirement |
|----|-------------|
| ADCS-01 | The controller shall run once per 100 ms frame. |
| ADCS-02 | In each frame, the controller shall switch the magnetorquers off, wait the coil settling time (assumed 20 ms), sample the magnetometer, compute the dipole command, and apply it for the rest of the frame. |
| ADCS-03 | The commanded dipole on each axis shall never exceed 0.05 A·m². |
| ADCS-04 | The controller shall command zero dipole if the magnetometer data is older than 500 ms or its magnitude is outside 10 to 80 microtesla. |
| ADCS-05 | In simulation, from an initial angular rate of up to 5 deg/s, the angular rate shall fall below 0.5 deg/s within 30 minutes. |
| ADCS-06 | The firmware shall count frame overruns and report the maximum frame jitter in telemetry. |
| ADCS-07 | Interface frames shall carry a sequence number and a CRC-16, and frames with a bad CRC shall be rejected. |