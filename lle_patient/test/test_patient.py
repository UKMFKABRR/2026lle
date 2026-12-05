"""Tests for lle_patient that do not need ROS (figure export of a logged window)."""
import numpy as np

from lle.analysis import csv_header
from lle_patient.trajectory_plotter import save_figure


def test_save_figure(tmp_path):
    header = csv_header()
    t = np.linspace(0, 4, 400)
    arr = np.zeros((len(t), len(header)))
    arr[:, 0] = t
    for i, h in enumerate(header):
        if h.endswith('ref_angle_deg'):
            arr[:, i] = 20 * np.sin(2 * np.pi * t / 2)
        elif h.endswith('angle_deg'):
            arr[:, i] = 20 * np.sin(2 * np.pi * (t - 0.02) / 2)
    out = save_figure(arr, str(tmp_path / 'f.png'), dpi=100)
    assert (tmp_path / 'f.png').stat().st_size > 0 and out.endswith('f.png')
