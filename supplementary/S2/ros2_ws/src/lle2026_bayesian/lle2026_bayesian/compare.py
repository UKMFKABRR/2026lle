"""Compare four controllers on the paper's WBDS01 numerical model, without Gazebo."""
import argparse
import csv
import json
from pathlib import Path
import platform

import numpy as np

from .model import Joint, MODES, read_ranges
from .tuning import DT, SAMPLES


JOINTS = ('hip', 'knee')
LABELS = ('Fixed', 'Gain only', 'Layer only', 'Dual')
INK, GRAY, TEAL = '#162F40', '#455F70', '#007F78'
COLORS = ('#345779', '#B95C1B', '#775298', TEAL)
MARKERS = ('s', '^', 'D', 'o')


def evaluate(limits, seed):
    """Record every sample, then independently recompute error and variation."""
    traces, metrics = {}, []
    for joint in JOINTS:
        for mode in MODES:
            model = Joint(joint, limits[joint], seed=seed, phase=0., mode=mode)
            values = np.asarray([model.step() for _ in range(SAMPLES)], dtype=float)
            if values.shape != (SAMPLES, 5) or not np.isfinite(values).all():
                raise ValueError(f'Invalid {joint} {mode} simulation trace')
            q, ref, u, k, phi = values.T
            if mode != 'fixed':
                np.testing.assert_array_equal(ref, traces[joint, 'fixed'][:, 1])
            err = ref - q
            stats = model.metrics()
            np.testing.assert_allclose(
                [stats['rmse_deg'], stats['tv_V_s']],
                [np.sqrt(np.mean(err**2)), np.sum(np.abs(np.diff(u))) / (SAMPLES * DT)],
                rtol=1e-10, atol=1e-12)
            if np.max(np.abs(u)) > 12. or np.count_nonzero(np.abs(u) >= 12.) != stats['clipped_samples']:
                raise ValueError(f'Invalid voltage or clipping count for {joint} {mode}')
            traces[joint, mode] = values
            metrics.append(dict(
                joint=joint, controller=mode, seed=seed, samples=SAMPLES,
                rmse_deg=stats['rmse_deg'], tv_V_s=stats['tv_V_s'],
                peak_error_deg=np.max(np.abs(err)), clip_samples=stats['clipped_samples'],
                sat_pct=100*stats['clipped_samples']/SAMPLES,
                gain_min_V=k.min(), gain_max_V=k.max(),
                layer_min_deg_s2=phi.min(), layer_max_deg_s2=phi.max()))
    return traces, metrics


def write_data(out, traces, metrics, limits, seed):
    with (out/'metrics.csv').open('w', encoding='utf-8', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(metrics[0]))
        writer.writeheader()
        writer.writerows(metrics)
    for joint in JOINTS:
        columns = ['time_s', 'reference_deg']
        arrays = [np.arange(SAMPLES)*DT, traces[joint, 'fixed'][:, 1]]
        for mode in MODES:
            q, ref, u, k, phi = traces[joint, mode].T
            columns.extend(f'{mode}_{name}' for name in
                           ['angle_deg', 'error_deg', 'voltage_V', 'gain_V', 'layer_deg_s2'])
            arrays.extend((q, ref-q, u, k, phi))
        np.savetxt(out/f'{joint}_traces.csv', np.column_stack(arrays), delimiter=',',
                   header=','.join(columns), comments='', fmt=['%.3f']+['%.17g']*(len(columns)-1))
    manifest = {
        'experiment': 'WBDS01 comfortable overground gait, independent right hip and knee models',
        'scope': 'Paper simulation only. No Gazebo states, hardware or clinical outcomes.',
        'source_data': 'https://doi.org/10.6084/m9.figshare.5722711.v6',
        'phase_offset_cycles': 0, 'period_s': 2.5, 'sample_interval_s': DT,
        'samples_per_trace': SAMPLES, 'duration_s': SAMPLES * DT, 'evaluation_seed': seed,
        'measurement_noise_enabled': bool(seed),
        'reference': 'Four-harmonic fitted angle in degrees. Knee flexion is negative.',
        'error': 'Fitted reference minus simulated true angle before each state update.',
        'tv_V_s': 'Sum of absolute changes of clipped voltage divided by duration in seconds.',
        'clipping': 'Number and percentage of samples at either voltage limit, ±12 V.',
        'configurations': dict(zip(MODES, LABELS)), 'fixed_gain_V': 8., 'fixed_layer_deg_s2': 200.,
        'fixed_settings_note': 'Each unscheduled parameter retains its fixed value in all modes.',
        'range_order': ['gain_min_V','gain_max_V','layer_min_deg_s2','layer_max_deg_s2'],
        'ranges': limits, 'python': platform.python_version(), 'numpy': np.__version__,
    }
    (out/'run.json').write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False, allow_nan=False)+'\n', encoding='utf-8')


def _base(plt, number, heading, note, seed, height=7.2):
    fig = plt.figure(figsize=(11.4, height), facecolor='white')
    fig.text(.083, .947, f'{number:02}   /   WBDS01     •     NUMERICAL MODEL',
             color=TEAL, weight='bold', fontsize=10)
    noise = f'seed {seed}' if seed else 'no measurement noise'
    fig.text(.963, .947, f'20 s    /    1 ms steps    /    2.5 s per cycle    /    {noise}',
             ha='right', color=GRAY, fontsize=9.5)
    fig.text(.081, .882, heading, color=INK, weight='bold', fontsize=19)
    fig.text(.083, .84, note, color=GRAY, fontsize=10)
    return fig


def _export(plt, fig, out, stem, note):
    fig.text(.083, .036, note, color=GRAY, fontsize=9)
    fig.savefig(out/f'{stem}.png', dpi=180)
    fig.savefig(out/f'{stem}.pdf')
    plt.close(fig)


def tracking(plt, out, traces, seed):
    fig = _base(plt, 1, 'Joint tracking during the 20 s simulation',
                'Reference and dual control overlap at the scale of joint motion.'
                ' The shaded interval is enlarged below.', seed)
    axes = fig.subplots(2, 2)
    fig.subplots_adjust(left=.083, right=.963, top=.733, bottom=.145, hspace=.47, wspace=.23)
    time = np.arange(SAMPLES)*DT
    zoom = (time >= 9.5) & (time <= 12.)
    for j, joint in enumerate(JOINTS):
        top, bottom = axes[:, j]
        top.set_title(f'Right {joint}', loc='left', weight='bold', pad=8)
        angle, ref = traces[joint, 'dual'][:, :2].T
        top.axvspan(9.5, 12., color='#DAE9F5', lw=0)
        top.plot(time, angle, color=TEAL, lw=2.6, label='Dual angle')
        top.plot(time, ref, color=INK, lw=1., ls=(0,(5,4)), label='Reference')
        top.set(xlim=(0,20), ylabel='Angle (°)', xticks=np.arange(0,21,2))
        bottom.axhline(0, lw=.7, color=GRAY)
        bottom.axvline(10, lw=1, color='#879BAA', ls='--')
        for mode, color, label in [('fixed',COLORS[0],'Fixed error'), ('dual',TEAL,'Dual error')]:
            err = ref - traces[joint, mode][:,0]
            bottom.plot(time[zoom], err[zoom], label=label, color=color, lw=1.05)
        bottom.set(xlabel='Simulation time (s)', ylabel='Tracking error (°)', xlim=(9.5,12.))
    handles = [line for axis in axes[:, 0] for line in axis.get_lines()
               if not line.get_label().startswith('_')]
    fig.legend(handles=handles, ncol=4, frameon=False, bbox_to_anchor=(.97,.82),
               loc='upper right', fontsize=9.5)
    _export(plt, fig, out, 'tracking',
            'Error = fitted reference − simulated angle. The dashed vertical line marks the onset of a 6 Hz load at 10 s.')


def scheduling(plt, out, traces, limits, seed):
    fig = _base(plt, 2, 'Dual fuzzy scheduling at 1 ms intervals',
                'The dashed lines show the selected output ranges. The dotted line marks 10.25 s in the worked example.',
                seed, height=8.4)
    axes = fig.subplots(3, 2, sharex=True)
    fig.subplots_adjust(left=.083, right=.963, top=.758, bottom=.127, hspace=.30, wspace=.24)
    time = np.arange(SAMPLES)*DT
    zoom = (time >= 10.2) & (time <= 10.3)
    for j, joint in enumerate(JOINTS):
        axes[0,j].set_title(f'Right {joint}', loc='left', weight='bold', pad=10)
        u, k, phi = traces[joint, 'dual'][:,2:].T
        k0, k1, p0, p1 = limits[joint]
        rows = [(k, 'Gain (V)', k0, k1, TEAL),
                (phi, 'Layer (°/s²)', p0, p1, COLORS[2]),
                (u, 'Applied voltage (V)', -12., 12., COLORS[0])]
        for i, (signal, label, lo, hi, color) in enumerate(rows):
            axis = axes[i,j]
            axis.axvline(10.25, color=GRAY, ls=':', lw=1.2)
            axis.axhline(lo, color=GRAY, ls='--', lw=.9)
            axis.axhline(hi, color=GRAY, ls='--', lw=.9)
            axis.plot(time[zoom], signal[zoom], color=color, lw=1.1, marker='.', ms=3)
            axis.plot(10.25, signal[round(10.25/DT)], 'o', color=color,
                      markeredgecolor='white', ms=7)
            pad = .13*(hi-lo)
            axis.set(xlim=(10.2,10.3), ylim=(lo-pad,hi+pad), ylabel=label)
            if i == 2:
                axis.set_yticks([-12,-6,0,6,12])
                axis.set_xlabel('Simulation time (s)')
            else:
                ticks = np.linspace(lo,hi,5)
                axis.set_yticks(ticks)
                axis.set_yticklabels([f'{x:.3f}'.rstrip('0').rstrip('.') for x in ticks])
    _export(plt, fig, out, 'scheduling',
            'The top two rows show input-side gain and boundary-layer thickness. The bottom row shows the separate ±12 V limit.')


def tradeoff(plt, out, metrics, seed):
    fig = _base(plt, 3, 'Tracking error and voltage variation',
                'Each point represents one controller on the same gait waveform. Lower values on both axes are preferable.',
                seed)
    axes = fig.subplots(1, 2)
    fig.subplots_adjust(left=.083, right=.963, top=.753, bottom=.415, wspace=.23)
    for j, joint in enumerate(JOINTS):
        axis = axes[j]
        axis.set_title(f'Right {joint}', loc='left', weight='bold', pad=9)
        axis.set_xlabel('Voltage variation per second (V/s)', labelpad=6)
        axis.set_ylabel('Tracking RMSE (°)', labelpad=7)
        rows = [m for m in metrics if m['joint'] == joint]
        left = axis.get_position().x0
        width = axis.get_position().width
        axis.margins(x=.14,y=.17)
        axis.ticklabel_format(style='plain', useOffset=False)
        for ratio, name, align in [(0,'Controller','left'),(.65,'RMSE (°)','right'),(1,'Variation (V/s)','right')]:
            fig.text(left+width*ratio, .29, name, color=GRAY, fontsize=9.6, weight='bold', ha=align)
        for i, (row, label, marker, color) in enumerate(zip(rows, LABELS, MARKERS, COLORS)):
            err, tv = row['rmse_deg'], row['tv_V_s']
            axis.plot(tv, err, marker=marker, ms=10, color=color, mec='white', mew=1.)
            y = .245-i*.046
            axis.plot(left+.007, y+.006, marker=marker, ms=7, color=color,
                      transform=fig.transFigure, clip_on=False)
            fig.text(left+.022, y, label, fontsize=10.3, color=INK)
            fig.text(left+width*.65, y, f'{err:.5f}', ha='right', color=INK, fontsize=10.3)
            fig.text(left+width, y, f'{tv:,.1f}', ha='right', color=INK, fontsize=10.3)
    _export(plt, fig, out, 'tradeoff',
            'Unscheduled values are 8 V and 200 °/s². These are numerical model outputs. Neither Gazebo nor clinical observations enter the comparison.')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ranges', type=Path, help='Tuning JSON. Defaults to packaged WBDS01 limits.')
    parser.add_argument('--out', type=Path, required=True, help='Directory for CSV traces, metrics and figures.')
    parser.add_argument('--seed', type=int, default=7, help='Evaluation seed (7 in paper, 0 for no noise).')
    args = parser.parse_args(argv)
    if args.seed < 0:
        parser.error('Choose a nonnegative evaluation noise seed.')
    limits = read_ranges(args.ranges)
    out = args.out.expanduser()
    out.mkdir(parents=True, exist_ok=True)
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt

    traces, metrics = evaluate(limits, args.seed)
    write_data(out, traces, metrics, limits, args.seed)
    style = {'axes.spines.top':False, 'axes.spines.right':False,
             'axes.labelcolor':INK, 'axes.edgecolor':'#AABBC7', 'axes.axisbelow':True,
             'axes.grid':True, 'grid.color':'#DEE8EC', 'grid.linewidth':.65,
             'font.family':'DejaVu Sans', 'font.size':10, 'text.color':INK,
             'xtick.color':GRAY, 'ytick.color':GRAY, 'xtick.labelsize':9, 'ytick.labelsize':9,
             'axes.labelsize':10, 'axes.titlesize':12, 'pdf.fonttype':42}
    with plt.rc_context(style):
        tracking(plt, out, traces, args.seed)
        scheduling(plt, out, traces, limits, args.seed)
        tradeoff(plt, out, metrics, args.seed)
    print(f'WBDS01 model comparison, {len(metrics)} trials saved to {out.resolve()}')


if __name__ == '__main__':
    main()
