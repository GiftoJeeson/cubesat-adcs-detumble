import subprocess

import numpy as np

BAD_DATA_STATUS = 2      # BDOT_ZERO_BAD_DATA in core/bdot.h


class CBdotController:
    """The C controller (sim/bdot_host.exe) used like the Python one."""

    def __init__(self, exe_path="sim/bdot_host.exe"):
        try:
            self.proc = subprocess.Popen(
                [exe_path],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,

                text=True,
                bufsize=1,
            )
        except FileNotFoundError:
            raise SystemExit("bdot_host.exe not found. Compile it first (see the step instructions).")
        self.rejected = 0            # how many samples the C code refused

    def update(self, b_meas, age_s=0.0):
        """Send one magnetometer sample to the C code and return its dipole command."""
        b32 = np.asarray(b_meas, dtype=np.float32)      # the firmware works with 32-bit floats
        self.proc.stdin.write(f"{b32[0]:.9g} {b32[1]:.9g} {b32[2]:.9g} {np.float32(age_s):.9g}\n")
        self.proc.stdin.flush()
        reply = self.proc.stdout.readline().split()
        if len(reply) != 4:
            raise RuntimeError("The C controller did not answer correctly.")
        if int(reply[3]) == BAD_DATA_STATUS:

            self.rejected += 1
        return np.array([float(reply[0]), float(reply[1]), float(reply[2])])

    def close(self):
        self.proc.stdin.close()
        self.proc.wait()