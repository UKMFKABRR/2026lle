"""Plot the six-joint Gazebo replay log. No input is inferred from paper metrics."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


JOINTS = ('j_hip_r', 'j_knee_r', 'j_foot_r', 'j_hip_l', 'j_knee_l', 'j_foot_l')
DISPLAY = [('j_hip_r', 'Right hip'), ('j_knee_r', 'Right knee'),
           ('j_hip_l', 'Left hip'), ('j_knee_l', 'Left knee')]


def read_log(directory):
    """Read synchronized sample pairs in the original URDF sign convention."""
    summary = json.loads((directory/'summary.json').read_text(encoding='utf-8'))
    values = np.atleast_1d(np.genfromtxt(
        directory/'gazebo.csv', names=True, dtype=float, delimiter=',', encoding='utf-8-sig'))
    if values.size < 2:
        raise ValueError('At least two Gazebo samples are required')
    time = values['time_s']
    if not np.isfinite(time).all() or np.any(np.diff(time) <= 0):
        raise ValueError('The time_s column must be finite and strictly increasing')
    signals, results = {}, {}
    for joint in JOINTS:
        target = np.rad2deg(values[joint+'_target_rad'])
        actual = np.rad2deg(values[joint+'_actual_rad'])
        if not (np.isfinite(target).all() and np.isfinite(actual).all()):
            raise ValueError(f'Missing or invalid angles for {joint}')
        err = target-actual
        signals[joint] = (target, actual, err)
        effort_col = joint+'_effort_nm'
        effort = values[effort_col] if effort_col in values.dtype.names else np.array([])
        effort = effort[np.isfinite(effort)]
        results[joint] = dict(
            joint=joint, samples=len(time), start_s=time[0], end_s=time[-1],
            rmse_deg=np.sqrt(np.mean(err**2)), mae_deg=np.mean(np.abs(err)),
            mean_signed_error_deg=np.mean(err), peak_abs_error_deg=np.abs(err).max(),
            effort_samples=len(effort),
            peak_abs_effort_nm=(np.abs(effort).max() if len(effort) else None))
    return summary, time, signals, results


def plot(plt, directory, summary, time, signals, results):
    ink, muted, target_c, actual_c, error_c = '#162F40', '#455F70', '#244363', '#007F78', '#AF4C1D'
    patient = str(summary['patient']).lower() == 'true'
    setup = 'Exoskeleton + patient model' if patient else 'Exoskeleton only'
    mode = {'dual':'Dual scheduling', 'fixed':'Fixed settings', 'gain':'Gain only',
            'layer':'Layer only'}.get(summary['mode'], summary['mode'])
    fig, axes = plt.subplots(4, 2, sharex=True, figsize=(12.1, 9.1),
                             gridspec_kw={'width_ratios': [1.35,1]})
    fig.subplots_adjust(left=.084, right=.965, top=.778, bottom=.132, hspace=.57, wspace=.22)
    fig.text(.083, .948, 'GAZEBO     /     SIX-JOINT REPLAY', color=actual_c, weight='bold', fontsize=10.5)
    fig.text(.965, .948, f"{setup}    /    {mode}    /    seed {summary['seed']}",
             ha='right', color=muted, fontsize=10)
    fig.text(.081, .895, 'Tracking of the simulated joint trajectories',
             fontsize=19, weight='bold', color=ink)
    fig.text(.083, .855, 'Errors compare each model target with its Gazebo joint state.'
             ' The paper scores a separate comparison between the prescribed gait and the model.',
             color=muted, fontsize=9.6)
    for i, (joint, label) in enumerate(DISPLAY):
        target, actual, error = signals[joint]
        row = results[joint]
        left, right = axes[i]
        left.plot(time, actual, lw=2.1, color=actual_c, label='Gazebo angle')
        left.plot(time, target, lw=1.05, color=target_c, ls=(0,(5,3)), label='Model target')
        left.set_title(label, loc='left', weight='bold', fontsize=11.5, pad=6)
        left.set_ylabel('Angle (°)')
        right.axhline(0, color='#8197A4', lw=.8)
        right.plot(time, error, lw=1.05, color=error_c)
        right.set_title('Target − Gazebo', loc='left', fontsize=10.5, pad=6)
        right.set_title(f"RMSE  {row['rmse_deg']:.4g}°", loc='right', fontsize=10.5,
                        color=error_c, weight='bold', pad=6)
        right.set_ylabel('Error (°)')
        for axis in (left, right):
            axis.set_xlim(time[0],time[-1])
            axis.ticklabel_format(style='plain',useOffset=False)
            axis.locator_params(axis='y', nbins=4)
            axis.grid(color='#DEE8EC', lw=.65)
            axis.tick_params(labelsize=9)
            if i == 3:
                axis.set_xlabel('Simulation time (s)', labelpad=6)
    axes[0,0].legend(frameon=False, ncol=2, loc='lower right', bbox_to_anchor=(1.01,1.002),
                     fontsize=9.4, borderaxespad=0.)
    fig.text(.083, .05, f'{len(time):,} samples per joint. RMSE uses all recorded pairs, with no phase adjustment.'
             ' URDF signs are retained. The CSV includes both ankle joints.',
             color=muted, fontsize=9.2)
    for fmt in ('png','pdf'):
        fig.savefig(directory/f'gazebo_tracking.{fmt}', dpi=180)
    plt.close(fig)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dir', type=Path, required=True, help='Folder containing gazebo.csv and summary.json')
    args = parser.parse_args(argv)
    directory = args.dir.expanduser()
    summary, time, signals, results = read_log(directory)
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt

    style = {'axes.spines.top':False, 'axes.spines.right':False,
             'axes.labelcolor':'#162F40', 'axes.edgecolor':'#AABBC7', 'axes.axisbelow':True,
             'font.family':'DejaVu Sans', 'font.size':10, 'text.color':'#162F40',
             'xtick.color':'#455F70', 'ytick.color':'#455F70', 'pdf.fonttype':42}
    with plt.rc_context(style):
        plot(plt, directory, summary, time, signals, results)
    with (directory/'gazebo_metrics.csv').open('w', encoding='utf-8', newline='') as f:
        writer = csv.DictWriter(f,fieldnames=list(results[JOINTS[0]]))
        writer.writeheader()
        writer.writerows(results.values())
    print(f'Gazebo tracking report for {len(time)} samples per joint in {directory.resolve()}')


if __name__ == '__main__':
    main()
