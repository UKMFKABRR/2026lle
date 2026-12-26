"""Verify the gait reference and quantify fit residuals before control.

Source: Fukuchi C, Fukuchi R, Duarte M (2018), Figshare, version 6,
https://doi.org/10.6084/m9.figshare.5722711.v6 (WBDSascii.zip).
The original data collection is described in https://doi.org/10.7717/peerj.4640.

With Python and NumPy installed, run either
    python verify_gait_fit.py WBDSascii.zip
or
    python verify_gait_fit.py WBDS01walkOCang.txt
using the original archive or its extracted 51subjs/WBDS01walkOCang.txt.
This script requires no network access and does not execute the simulation.
"""
import argparse
import io
from pathlib import Path
from zipfile import ZipFile

import numpy as np

# Coefficients (degrees) used by tune_hip_knee_smc.py, ordered as
# constant, cos 1, sin 1, cos 2, sin 2, cos 3, sin 3, cos 4, sin 4.
EXPECTED = np.array([
    [21.512, 19.001, -3.136, -2.851, -1.094, -0.608, 1.993, -0.468, -0.123],
    [-23.336, 1.033, 24.393, 17.376, -5.320, 2.236, -5.523, 2.016, -0.929],
]).T


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data", type=Path, help="WBDSascii.zip or WBDS01walkOCang.txt")
    path = parser.parse_args().data
    if path.suffix.lower() == ".zip":
        with ZipFile(path) as archive:
            raw = archive.read("51subjs/WBDS01walkOCang.txt")
    else:
        raw = path.read_bytes()
    data = np.genfromtxt(io.BytesIO(raw), names=True, delimiter="\t")
    np.testing.assert_array_equal(data["Time"], np.arange(101))

    # Omit the end phase because it has the same Fourier phase as 0%.
    phase = 2 * np.pi * data["Time"][:-1] / 100
    angles = np.column_stack((data["RHipAngleZ"], -data["RKneeAngleZ"]))[:-1]
    design = np.column_stack([np.ones_like(phase)] + [
        f(h * phase) for h in range(1, 5) for f in (np.cos, np.sin)
    ])
    fitted = np.linalg.lstsq(design, angles, rcond=None)[0].round(3)
    np.testing.assert_array_equal(fitted, EXPECTED)
    residual = angles - design @ fitted
    for i, joint in enumerate(("Hip", "Knee")):
        print(joint, "coefficients (deg)", *[f"{v:.3f}" for v in fitted[:, i]])
        print(joint, "waveform RMSE (deg)", f"{np.sqrt(np.mean(residual[:, i]**2)):.6f}")
    print("All 18 coefficients match the simulated reference after rounding.")


if __name__ == "__main__":
    main()
