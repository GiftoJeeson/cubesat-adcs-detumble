# Simulation parameters (illustrative, not from a real mission)

| Item | Value |
|------|-------|
| Satellite | 1U-like, inertia diag(0.0022, 0.0025, 0.0020) kg m^2 |
| Orbit | circular, 500 km, inclination 51.6 deg |
| Magnetic field | simplified dipole aligned with Earth's rotation axis (not IGRF) |
| Magnetometer noise | 30 nT (1 sigma) |
| Magnetorquer limit | 0.05 A m^2 per axis |
| Control period | 100 ms |
| Initial spin | about (4, -3, 2) deg/s |
| Coil time constant | 3 ms |
| Coil leakage into the magnetometer | 10 uT at 0.05 A m^2 (2e-4 T per A m^2) |
| Controller gain / filter | 3e4 A m^2 per (T/s), filter factor 0.3 |
| Quiet window | 20 ms at the start of each 100 ms frame |
| Physics step | 20 ms (RK4) |