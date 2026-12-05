"""Unit tests for the ROS-independent gait, analysis and plotting modules."""
import math
import os

import numpy as np
import pytest

from lle import JOINTS, DOFS
from lle.gait_patterns import (GaitClock, GaitParams, GaitPattern, NORMATIVE_KEYPOINTS_DEG,
                               joint_targets, make_pattern)
from lle import analysis


def test_normative_passes_through_keypoints_and_is_periodic():
    p = GaitPattern.normative()
    for dof, pts in NORMATIVE_KEYPOINTS_DEG.items():
        for x, y in pts:
            assert math.degrees(p(x / 100.0, dof)) == pytest.approx(y, abs=1e-6)
        assert p(0.0, dof, 1) == pytest.approx(p(0.999999, dof, 1), abs=1e-3)


def test_legacy_sine_matches_ros1_walker():
    p = GaitPattern.legacy_sine(0.5)
    # swing of this leg is the second half; mid-swing at 75 %
    assert p(0.75, 'hip') == pytest.approx(0.5, abs=1e-3)
    assert p(0.75, 'knee') == pytest.approx(1.0, abs=2e-3)
    assert p(0.75, 'ankle') == pytest.approx(-0.5, abs=1e-3)
    assert p(0.25, 'hip') == pytest.approx(0.0, abs=1e-3)


def test_joint_signs_and_left_right_half_cycle_shift():
    params = GaitParams()
    pat = make_pattern(params)
    pos, _ = joint_targets(pat, params, 0.0, 1.0)
    # right heel strike: hip flexed ~30 deg -> +; knee anatomical +3 deg -> joint negative
    assert math.degrees(pos['j_hip_r']) == pytest.approx(30.0, abs=1e-6)
    assert pos['j_knee_r'] < 0
    pos_l, _ = joint_targets(pat, params, 0.5, 1.0)
    assert pos_l['j_hip_l'] == pytest.approx(pos['j_hip_r'])


def test_velocity_is_derivative_of_position():
    params = GaitParams(cycle_period=1.3, step_length=0.5)
    pat = make_pattern(params)
    rate = 1 / params.cycle_period
    h = 1e-5
    for phi in (0.1, 0.42, 0.77):
        _, v = joint_targets(pat, params, phi, 1.0, rate)
        p0, _ = joint_targets(pat, params, phi - h * rate, 1.0, rate)
        p1, _ = joint_targets(pat, params, phi + h * rate, 1.0, rate)
        for j in JOINTS:
            assert v[j] == pytest.approx((p1[j] - p0[j]) / (2 * h), rel=1e-4, abs=1e-6)


def test_step_length_scales_hip_excursion():
    a = GaitParams(step_length=0.4, reference_step_length=0.4)
    b = GaitParams(step_length=0.2, reference_step_length=0.4)
    assert a.amplitude_scale() == pytest.approx(1.0)
    assert 0.45 < b.amplitude_scale() < 0.55
    assert a.walking_speed == pytest.approx(0.4)


def test_clock_fade_in_and_out_and_period_change_without_phase_jump():
    params = GaitParams(cycle_period=1.0, ramp_cycles=1.0)
    c = GaitClock(params)
    c.start()
    dt = 0.01
    envs = [c.step(dt)[2] for _ in range(150)]
    assert envs[0] < 0.01 and envs[-1] == pytest.approx(1.0)
    assert np.all(np.diff(envs) >= -1e-12)
    phi_before = c.phi
    params.cycle_period = 2.0
    phi_after = c.step(dt)[0]
    assert phi_after - phi_before == pytest.approx(dt / 2.0)
    c.stop()
    for _ in range(400):
        c.step(dt)
    assert not c.running and c.envelope == 0.0


def test_preview_does_not_change_state():
    c = GaitClock(GaitParams())
    c.start()
    for _ in range(10):
        c.step(0.01)
    state = (c.phi, c.envelope, c.cycle)
    pts = c.preview(0.5, 0.02)
    assert len(pts) == 26
    assert (c.phi, c.envelope, c.cycle) == state


def test_csv_pattern_roundtrip(tmp_path):
    f = tmp_path / 'ref.csv'
    x = np.linspace(0, 100, 51)[:-1]
    with open(f, 'w') as fh:
        fh.write('gait_cycle_pct,hip_deg,knee_deg,ankle_deg\n')
        for xi in x:
            fh.write(f'{xi},{20*np.cos(2*np.pi*xi/100)},{30-30*np.cos(2*np.pi*xi/100)},0\n')
    pat = GaitPattern.from_csv(str(f))
    assert math.degrees(pat(0.25, 'hip')) == pytest.approx(0.0, abs=0.05)
    assert math.degrees(pat(0.5, 'knee')) == pytest.approx(60.0, abs=0.05)


def synthetic_recording(n_cycles=6, period=1.2, fs=200.0, lag=0.03):
    """Simulated 'measured' data = reference delayed by ``lag`` seconds."""
    params = GaitParams(cycle_period=period, ramp_cycles=1.0)
    pat = make_pattern(params)
    clock = GaitClock(params)
    clock.start()
    rows, hist = [], []
    dt = 1.0 / fs
    t = 0.0
    while t < n_cycles * period:
        phi, rate, env, env_rate = clock.step(dt)
        t += dt
        pos, vel = joint_targets(pat, params, phi, env, rate, env_rate)
        hist.append((t, pos, vel))
        k = max(0, len(hist) - 1 - int(lag * fs))
        mpos, mvel = hist[k][1], hist[k][2]
        row = [t, phi, (phi + 0.5) % 1.0, clock.cycle, env, 1.0]
        for side in ('r', 'l'):
            for dof in DOFS:
                j = {'hip': 'j_hip_', 'knee': 'j_knee_', 'ankle': 'j_foot_'}[dof] + side
                s = params.joint_sign[dof]
                tau = 50.0 * (pos[j] - mpos[j])
                row += [math.degrees(s * mpos[j]), math.degrees(s * pos[j]),
                        math.degrees(s * mvel[j]), math.degrees(s * vel[j]), s * tau]
        rows.append(row)
    return analysis.from_rows(rows, {'params': params.to_dict()})


def test_analysis_metrics_on_synthetic_data():
    data = synthetic_recording()
    b = analysis.cycle_bounds(data['phase_r'], data['envelope'])
    assert len(b) >= 3
    c = analysis.cycles(data, 'knee', 'r', 'angle', reference=True)
    assert c.shape[1] == 101
    # reference knee normalised cycle reproduces the normative keypoints
    assert c.mean(0)[72] == pytest.approx(62.0, abs=0.5)
    m = {r['joint']: r for r in analysis.gait_metrics(data)}
    assert m['hip_r']['rom_deg_mean'] == pytest.approx(42.0, abs=1.5)
    assert 0 < m['knee_r']['rmse_deg_mean'] < 10
    assert m['knee_r']['pearson_r_mean'] > 0.9
    assert m['hip_r']['stride_time_s_mean'] == pytest.approx(1.2, abs=0.01)


def test_export_all_writes_files(tmp_path):
    from lle.plotting import export_all
    data = synthetic_recording()
    files = export_all(data, str(tmp_path), formats=('pdf', 'png'), dpi=150)
    assert all(os.path.getsize(f) > 0 for f in files)
    assert any(f.endswith('gait_metrics.csv') for f in files)


def test_csv_load_roundtrip(tmp_path):
    from lle.datalog import GaitRecorder
    data = synthetic_recording(n_cycles=3)
    rec = GaitRecorder()
    path = rec.start(str(tmp_path), 'trial', {'note': 'x'})
    header = analysis.csv_header()
    for i in range(len(data)):
        rec.write([float(data[h][i]) for h in header])
    rec.stop()
    back = analysis.load_csv(path)
    assert len(back) == len(data)
    assert back.meta['note'] == 'x'
    assert back['knee_r_angle_deg'] == pytest.approx(data['knee_r_angle_deg'], abs=1e-5)
