"""Stand-alone window: desired vs actual LLE joint trajectories during simulation.

Shows hip, knee and ankle (rows) for the right and left leg (columns): the desired
trajectory (gait generator reference, dashed black) and the actual trajectory measured
in Gazebo (solid colour), with the RMSE over the visible window in each panel title.

    ros2 run lle_patient trajectory_plotter [--window 10] [--quantity angle|velocity]

Data come from the 'lle' package's ROS bridge, which pairs every /joint_states sample
with the reference interpolated at the same simulation time stamp.
"""
from __future__ import annotations

import argparse
import math
import sys
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure

from lle import DOFS
from lle.analysis import QUANTITIES, csv_header
from lle.plotting import COLORS, SIDE_NAME, WIDTHS, apply_style

HEADER = csv_header()
IDX = {h: i for i, h in enumerate(HEADER)}
SUFFIX = {'angle': ('angle_deg', 'ref_angle_deg'), 'velocity': ('vel_dps', 'ref_vel_dps')}
DOF_NAME = {'hip': 'Hip', 'knee': 'Knee', 'ankle': 'Ankle'}


class TrajectoryPlotter:
    def __init__(self, root: tk.Tk, bridge, window: float = 10.0, quantity: str = 'angle'):
        self.root = root
        self.bridge = bridge
        self.window = tk.DoubleVar(value=window)
        self.quantity = tk.StringVar(value=quantity)
        self.paused = tk.BooleanVar(value=False)
        self.status = tk.StringVar(value='waiting for /joint_states …')
        self._frozen = None

        root.title('LLE joint trajectories – desired vs actual')
        bar = ttk.Frame(root, padding=4)
        bar.pack(fill=tk.X)
        ttk.Label(bar, text='Quantity').pack(side=tk.LEFT)
        ttk.Combobox(bar, textvariable=self.quantity, values=list(SUFFIX), width=9,
                     state='readonly').pack(side=tk.LEFT, padx=(2, 10))
        ttk.Label(bar, text='Window (s)').pack(side=tk.LEFT)
        ttk.Spinbox(bar, from_=2, to=120, increment=2, textvariable=self.window, width=5).pack(side=tk.LEFT)
        ttk.Checkbutton(bar, text='Pause', variable=self.paused, command=self._on_pause).pack(side=tk.LEFT, padx=10)
        ttk.Button(bar, text='Save figure…', command=self._save).pack(side=tk.LEFT)
        ttk.Label(bar, textvariable=self.status).pack(side=tk.LEFT, padx=12)

        self.fig = Figure(figsize=(9, 6.5), dpi=100, constrained_layout=True)
        self.axes = self.fig.subplots(3, 2, sharex=True)
        self.lines = {}
        for r, dof in enumerate(DOFS):
            for c, side in enumerate(('r', 'l')):
                ax = self.axes[r, c]
                ax.grid(True, color='#e0e0e0', lw=0.5)
                ax.spines[['top', 'right']].set_visible(False)
                self.lines[(dof, side, 'act')] = ax.plot([], [], color=COLORS[side], lw=1.4, label='Actual')[0]
                self.lines[(dof, side, 'des')] = ax.plot([], [], color=COLORS['ref'], lw=1.0, ls='--',
                                                         label='Desired')[0]
                if r == 0:
                    ax.legend(loc='upper right', fontsize=8)
        for ax in self.axes[-1]:
            ax.set_xlabel('Time (s)')
        self.canvas = FigureCanvasTkAgg(self.fig, master=root)
        NavigationToolbar2Tk(self.canvas, root).update()
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.after(200, self._tick)

    # ---------------------------------------------------------------- data
    def _window_data(self):
        if self._frozen is not None:
            return self._frozen
        live = self.bridge.snapshot()[0]
        if len(live) < 2:
            return None
        arr = np.asarray(live, dtype=float)
        t = arr[:, 0]
        keep = t >= t[-1] - float(self.window.get())
        return arr[keep]

    def _on_pause(self):
        self._frozen = None
        if self.paused.get():
            self._frozen = self._window_data()

    def _tick(self):
        try:
            arr = self._window_data()
            if arr is not None and len(arr) > 1:
                draw_panels(self.axes, arr, self.quantity.get(), self.lines)
                self.canvas.draw_idle()
                n = self.bridge.snapshot()[4]
                self.status.set(('paused · ' if self._frozen is not None else '') +
                                f'{len(arr)} samples shown · {n} received')
        except Exception as exc:  # noqa: BLE001 - e.g. ROS shut down
            if not self.bridge.context.ok():
                self.root.destroy()
                return
            self.status.set(f'update error: {exc}')
        self.root.after(150, self._tick)

    def _save(self):
        arr = self._window_data()
        if arr is None or len(arr) < 2:
            messagebox.showinfo('Save', 'No data yet.')
            return
        path = filedialog.asksaveasfilename(
            title='Save desired vs actual figure', defaultextension='.pdf',
            initialfile='desired_vs_actual.pdf',
            filetypes=[('PDF (vector)', '*.pdf'), ('PNG 600 dpi', '*.png'), ('SVG', '*.svg'),
                       ('TIFF 600 dpi', '*.tiff'), ('EPS', '*.eps')])
        if not path:
            return
        save_figure(arr, path, self.quantity.get())
        messagebox.showinfo('Save', f'Saved {path}')

    def close(self):
        try:
            self.bridge.shutdown()
        finally:
            self.root.destroy()


def draw_panels(axes, arr, quantity='angle', lines=None, title_size=9):
    """Fill a 3x2 axes grid (rows hip/knee/ankle, columns right/left) from logged rows."""
    act_s, des_s = SUFFIX[quantity]
    unit = '°' if quantity == 'angle' else '°/s'
    t = arr[:, 0]
    for r, dof in enumerate(DOFS):
        for c, side in enumerate(('r', 'l')):
            ax = axes[r, c]
            a = arr[:, IDX[f'{dof}_{side}_{act_s}']]
            d = arr[:, IDX[f'{dof}_{side}_{des_s}']]
            if lines is not None:
                lines[(dof, side, 'act')].set_data(t, a)
                lines[(dof, side, 'des')].set_data(t, d)
                ax.relim()
                ax.autoscale_view()
            else:
                ax.plot(t, d, color=COLORS['ref'], ls='--', lw=0.8, label='Desired')
                ax.plot(t, a, color=COLORS[side], lw=1.0, label='Actual')
            ok = ~(np.isnan(a) | np.isnan(d))
            err = math.sqrt(float(np.mean((a[ok] - d[ok]) ** 2))) if ok.any() else math.nan
            ax.set_title(f'{SIDE_NAME[side]} {DOF_NAME[dof].lower()} · RMSE {err:.2f}{unit}',
                         fontsize=title_size, loc='left')
            if c == 0:
                ax.set_ylabel(f'{DOF_NAME[dof]}\n{QUANTITIES[quantity][1]}')


def save_figure(arr, path, quantity='angle', width='double', dpi=600):
    """Journal-style 3x2 figure of the given window (lle plotting style)."""
    apply_style()
    fig = Figure(figsize=(WIDTHS[width], 5.2), constrained_layout=True)
    axes = fig.subplots(3, 2, sharex=True)
    arr = np.array(arr, dtype=float)
    arr[:, 0] -= arr[0, 0]
    draw_panels(axes, arr, quantity, None, title_size=8)
    for ax in axes[-1]:
        ax.set_xlabel('Time (s)')
    axes[0, 0].legend(ncol=2, loc='lower left', bbox_to_anchor=(0, 1.15))
    kw = {'dpi': dpi}
    if path.lower().endswith(('.tif', '.tiff')):
        kw['pil_kwargs'] = {'compression': 'tiff_lzw'}
    fig.savefig(path, **kw)
    return path


def main(argv=None):
    import rclpy
    argv = sys.argv[1:] if argv is None else argv
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--window', type=float, default=10.0)
    ap.add_argument('--quantity', choices=list(SUFFIX), default='angle')
    ap.add_argument('--generator', default='gait_generator')
    a = ap.parse_args(rclpy.utilities.remove_ros_args(['x'] + list(argv))[1:])
    # run under its own node name so it can coexist with the lle_gui
    ros_args = list(argv) if '--ros-args' in argv else []
    rclpy.init(args=['trajectory_plotter', '--ros-args', '-r', '__node:=lle_trajectory_plotter']
               + [x for x in ros_args if x != '--ros-args'])
    from lle.gui.ros_bridge import RosBridge
    bridge = RosBridge(a.generator)
    root = tk.Tk()
    TrajectoryPlotter(root, bridge, a.window, a.quantity)
    try:
        root.mainloop()
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
