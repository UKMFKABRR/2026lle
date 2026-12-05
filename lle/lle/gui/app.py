"""Tkinter GUI for commanding LLE gait in Gazebo and producing publication data.

Run:  ros2 run lle lle_gui            (needs the simulation: ros2 launch lle sim.launch.py)
      ros2 run lle lle_gui --offline  (no ROS: open recorded CSV files and export figures)
"""
from __future__ import annotations

import argparse
import math
import os
import queue
import subprocess
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure

from .. import DOFS
from .. import analysis
from ..analysis import QUANTITIES, csv_header, gait_metrics
from ..datalog import GaitRecorder
from ..gait_patterns import GaitParams
from ..plotting import COLORS, SIDE_NAME, WIDTHS, export_all

HEADER = csv_header()
IDX = {h: i for i, h in enumerate(HEADER)}

SLIDERS = [
    # name, label, from, to, resolution, unit
    ('cycle_period', 'Cycle period', 0.5, 10.0, 0.05, 's'),
    ('step_length', 'Step length', 0.0, 0.8, 0.01, 'm'),
    ('hip_gain', 'Hip gain', 0.0, 2.0, 0.05, '×'),
    ('knee_gain', 'Knee gain', 0.0, 2.0, 0.05, '×'),
    ('ankle_gain', 'Ankle gain', 0.0, 2.0, 0.05, '×'),
    ('hip_offset_deg', 'Hip offset', -20.0, 20.0, 0.5, '°'),
    ('knee_offset_deg', 'Knee offset', -20.0, 20.0, 0.5, '°'),
    ('ankle_offset_deg', 'Ankle offset', -20.0, 20.0, 0.5, '°'),
    ('ramp_cycles', 'Start/stop ramp', 0.0, 5.0, 0.25, 'cycles'),
]


def _git_describe() -> str:
    try:
        here = os.path.dirname(os.path.abspath(__file__))
        return subprocess.run(['git', '-C', here, 'describe', '--always', '--dirty'],
                              capture_output=True, text=True, timeout=2).stdout.strip()
    except Exception:  # noqa: BLE001
        return ''


class LLEGui:
    def __init__(self, root: tk.Tk, bridge=None, out_dir: str = '~/lle_data'):
        self.root = root
        self.bridge = bridge
        self.recorder = GaitRecorder()
        self.ui_queue: 'queue.Queue[tuple]' = queue.Queue()
        self.offline_data = None
        self.last_recording = None
        defaults = GaitParams()
        self.vars = {name: tk.DoubleVar(value=getattr(defaults, name)) for name, *_ in SLIDERS}
        self.pattern = tk.StringVar(value=defaults.pattern)
        self.csv_file = tk.StringVar(value='')
        self.out_dir = tk.StringVar(value=os.path.expanduser(out_dir))
        self.trial = tk.StringVar(value='trial')
        self.subject = tk.StringVar(value='sim')
        self.notes = tk.StringVar(value='')
        self.quantity = tk.StringVar(value='angle')
        self.window = tk.DoubleVar(value=10.0)
        self.fmt = {f: tk.BooleanVar(value=f in ('pdf', 'png')) for f in ('pdf', 'png', 'svg', 'eps', 'tiff')}
        self.dpi = tk.IntVar(value=600)
        self.width = tk.StringVar(value='single')
        self.status = tk.StringVar(value='offline' if bridge is None else 'connecting…')
        self.derived = tk.StringVar()

        root.title('LLE gait control – ROS 2 Humble / Gazebo')
        root.geometry('1400x880')
        style = ttk.Style(root)
        if 'clam' in style.theme_names():
            style.theme_use('clam')
        style.configure('Start.TButton', foreground='#006400')
        style.configure('Halt.TButton', foreground='#b00000')
        self._build()
        self._update_derived()
        root.protocol('WM_DELETE_WINDOW', self.on_close)
        root.after(200, self._tick)

    # ------------------------------------------------------------------ layout
    def _build(self):
        left = ttk.Frame(self.root, padding=6)
        left.pack(side=tk.LEFT, fill=tk.Y)
        right = ttk.Frame(self.root, padding=(0, 6, 6, 6))
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        # --- gait command
        cmd = ttk.LabelFrame(left, text='Gait command', padding=6)
        cmd.pack(fill=tk.X)
        b = ttk.Frame(cmd)
        b.pack(fill=tk.X)
        ttk.Button(b, text='▶ Start', style='Start.TButton', command=lambda: self._service('start')).pack(side=tk.LEFT, expand=True, fill=tk.X)
        ttk.Button(b, text='■ Stop', command=lambda: self._service('stop')).pack(side=tk.LEFT, expand=True, fill=tk.X)
        ttk.Button(b, text='Halt', style='Halt.TButton', command=lambda: self._service('halt')).pack(side=tk.LEFT, expand=True, fill=tk.X)
        ttk.Label(cmd, textvariable=self.status, foreground='#333').pack(anchor=tk.W, pady=(4, 0))

        # --- joint table (always visible, bottom)
        tab = ttk.LabelFrame(left, text='Joints (anatomical convention)', padding=4)
        tab.pack(side=tk.BOTTOM, fill=tk.X, pady=(6, 0))
        self._build_joint_table(tab)

        lnb = ttk.Notebook(left)
        lnb.pack(fill=tk.BOTH, expand=True, pady=(6, 0))
        par = ttk.Frame(lnb, padding=6)
        lnb.add(par, text='Gait parameters')
        data_tab = ttk.Frame(lnb, padding=6)
        lnb.add(data_tab, text='Recording & figures')
        row = ttk.Frame(par)
        row.pack(fill=tk.X)
        ttk.Label(row, text='Pattern', width=14).pack(side=tk.LEFT)
        cb = ttk.Combobox(row, textvariable=self.pattern, values=['normative', 'sine', 'csv'],
                          width=11, state='readonly')
        cb.pack(side=tk.LEFT)
        ttk.Button(row, text='CSV…', width=5, command=self._choose_pattern_csv).pack(side=tk.LEFT, padx=2)
        for name, label, lo, hi, res, unit in SLIDERS:
            r = ttk.Frame(par)
            r.pack(fill=tk.X)
            ttk.Label(r, text=label, width=14).pack(side=tk.LEFT)
            s = tk.Scale(r, variable=self.vars[name], from_=lo, to=hi, resolution=res,
                         orient=tk.HORIZONTAL, length=170, showvalue=True, sliderlength=14,
                         highlightthickness=0, command=lambda _v: self._update_derived())
            s.pack(side=tk.LEFT)
            s.bind('<ButtonRelease-1>', lambda _e: self._apply_params())
            ttk.Label(r, text=unit, width=6).pack(side=tk.LEFT)
        ttk.Label(par, textvariable=self.derived, foreground='#333').pack(anchor=tk.W, pady=(2, 2))
        ttk.Button(par, text='Apply parameters', command=self._apply_params).pack(fill=tk.X)

        # --- recording
        self._build_data_tab(data_tab)

        self._build_plots(right)

    def _build_joint_table(self, tab):
        cols = ('angle', 'ref', 'err', 'vel', 'tau')
        self.tree = ttk.Treeview(tab, columns=cols, height=6, show='tree headings')
        self.tree.column('#0', width=96, anchor=tk.W)
        self.tree.heading('#0', text='Joint')
        for c, t, w in zip(cols, ('θ (°)', 'θref (°)', 'err (°)', 'ω (°/s)', 'τ (N·m)'), (56, 60, 50, 62, 62)):
            self.tree.column(c, width=w, anchor=tk.E)
            self.tree.heading(c, text=t)
        for side in ('r', 'l'):
            for dof in DOFS:
                self.tree.insert('', tk.END, iid=f'{dof}_{side}', text=f'{SIDE_NAME[side]} {dof}',
                                 values=('–',) * 5)
        self.tree.pack(fill=tk.X)

    def _build_data_tab(self, parent):
        rec = ttk.LabelFrame(parent, text='Data recording', padding=6)
        rec.pack(fill=tk.X, pady=(6, 0))
        for lbl, var in (('Folder', self.out_dir), ('Subject/ID', self.subject),
                         ('Trial name', self.trial), ('Notes', self.notes)):
            r = ttk.Frame(rec)
            r.pack(fill=tk.X)
            ttk.Label(r, text=lbl, width=11).pack(side=tk.LEFT)
            ttk.Entry(r, textvariable=var, width=26).pack(side=tk.LEFT, fill=tk.X, expand=True)
            if lbl == 'Folder':
                ttk.Button(r, text='…', width=2, command=self._choose_dir).pack(side=tk.LEFT)
        self.rec_btn = ttk.Button(rec, text='● Start recording', command=self._toggle_record)
        self.rec_btn.pack(fill=tk.X, pady=(4, 0))
        self.rec_status = tk.StringVar(value='not recording')
        ttk.Label(rec, textvariable=self.rec_status).pack(anchor=tk.W)

        # --- export
        exp = ttk.LabelFrame(parent, text='Publication figures', padding=6)
        exp.pack(fill=tk.X, pady=(6, 0))
        r = ttk.Frame(exp)
        r.pack(fill=tk.X)
        for f, v in self.fmt.items():
            ttk.Checkbutton(r, text=f.upper(), variable=v).pack(side=tk.LEFT)
        r = ttk.Frame(exp)
        r.pack(fill=tk.X)
        ttk.Label(r, text='DPI').pack(side=tk.LEFT)
        ttk.Spinbox(r, from_=150, to=1200, increment=50, textvariable=self.dpi, width=6).pack(side=tk.LEFT)
        ttk.Label(r, text='  Width').pack(side=tk.LEFT)
        ttk.Combobox(r, textvariable=self.width, values=sorted(WIDTHS), width=8, state='readonly').pack(side=tk.LEFT)
        r = ttk.Frame(exp)
        r.pack(fill=tk.X, pady=(4, 0))
        ttk.Button(r, text='Open CSV…', command=self._open_csv).pack(side=tk.LEFT, expand=True, fill=tk.X)
        ttk.Button(r, text='Export figures', command=self._export).pack(side=tk.LEFT, expand=True, fill=tk.X)
        ttk.Label(exp, wraplength=330, foreground='#444', text=(
            'Exports every figure (time series, mean ± SD vs gait cycle, cyclogram, tracking RMSE) '
            'and gait_metrics.csv for the last recording or the opened CSV into <recording>_figures/. '
            'Vector PDF/SVG/EPS embed TrueType fonts; PNG/TIFF use the DPI above.')).pack(anchor=tk.W, pady=(4, 0))

    def _build_plots(self, right):
        top = ttk.Frame(right)
        top.pack(fill=tk.X)
        ttk.Label(top, text='Quantity').pack(side=tk.LEFT)
        ttk.Combobox(top, textvariable=self.quantity, values=list(QUANTITIES), width=9,
                     state='readonly').pack(side=tk.LEFT, padx=(2, 10))
        ttk.Label(top, text='Window (s)').pack(side=tk.LEFT)
        ttk.Spinbox(top, from_=2, to=120, increment=2, textvariable=self.window, width=5).pack(side=tk.LEFT)
        self.source_lbl = tk.StringVar(value='Source: live')
        ttk.Label(top, textvariable=self.source_lbl).pack(side=tk.LEFT, padx=12)
        ttk.Button(top, text='Back to live', command=self._back_to_live).pack(side=tk.LEFT)

        self.nb = ttk.Notebook(right)
        self.nb.pack(fill=tk.BOTH, expand=True, pady=(4, 0))
        self.fig_live, self.ax_live = self._make_tab('Time series', 3)
        self.fig_cyc, self.ax_cyc = self._make_tab('Gait cycle (mean ± SD)', 3)
        self.fig_cg, self.ax_cg = self._make_tab('Cyclogram', 1)
        mt = ttk.Frame(self.nb)
        self.nb.add(mt, text='Metrics')
        mcols = ('n', 'rom', 'rmse', 'nrmse', 'r', 'tau', 'pow', 'work')
        heads = ('cycles', 'ROM (°)', 'RMSE (°)', 'nRMSE (%)', 'r', '|τ|max (N·m)', '|P|max (W)', 'W net (J)')
        self.mtree = ttk.Treeview(mt, columns=mcols, show='tree headings', height=14)
        self.mtree.column('#0', width=110)
        self.mtree.heading('#0', text='Joint')
        for c, h in zip(mcols, heads):
            self.mtree.column(c, width=105, anchor=tk.E)
            self.mtree.heading(c, text=h)
        self.mtree.pack(fill=tk.BOTH, expand=True)
        ttk.Label(mt, text='Mean ± SD over complete steady-state cycles (start/stop ramps excluded).').pack(anchor=tk.W)

        self.live_lines = {}
        for ax, dof in zip(self.ax_live, DOFS):
            for side in ('r', 'l'):
                self.live_lines[(dof, side)] = ax.plot([], [], color=COLORS[side], lw=1.2,
                                                       label=SIDE_NAME[side])[0]
                self.live_lines[(dof, side, 'ref')] = ax.plot([], [], color=COLORS[side], lw=0.9, ls='--',
                                                              label=f'{SIDE_NAME[side]} ref')[0]
            ax.set_ylabel(dof.capitalize())
        self.ax_live[0].legend(ncol=4, loc='upper left', fontsize=8)
        self.ax_live[-1].set_xlabel('Time (s)')

    def _make_tab(self, title, nrows):
        frame = ttk.Frame(self.nb)
        self.nb.add(frame, text=title)
        fig = Figure(figsize=(8, 6), dpi=100, constrained_layout=True)
        axes = fig.subplots(nrows, 1, sharex=True) if nrows > 1 else [fig.subplots()]
        for ax in axes:
            ax.grid(True, color='#e0e0e0', lw=0.5)
            ax.spines[['top', 'right']].set_visible(False)
        canvas = FigureCanvasTkAgg(fig, master=frame)
        NavigationToolbar2Tk(canvas, frame).update()
        canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        fig._lle_canvas = canvas
        return fig, axes

    # ----------------------------------------------------------------- actions
    def _post(self, fn, *args):
        """Run ``fn(*args)`` on the Tk thread (callbacks arrive from ROS threads)."""
        self.ui_queue.put((fn, args))

    def _service(self, name):
        if self.bridge is None:
            messagebox.showinfo('Offline', 'Start the GUI without --offline and launch the simulation first.')
            return
        if name == 'start':
            self._apply_params(then_start=True)
            return
        self.bridge.call(name, lambda ok, msg: self._post(self._report, ok, f'{name}: {msg}'))

    def _report(self, ok, msg):
        self.status.set(msg)
        if not ok:
            messagebox.showwarning('LLE', msg)

    def _param_values(self) -> dict:
        v = {k: float(var.get()) for k, var in self.vars.items()}
        v['pattern'] = self.pattern.get()
        v['csv_file'] = self.csv_file.get()
        return v

    def _apply_params(self, then_start=False):
        self._update_derived()
        if self.bridge is None:
            return

        def done(ok, msg):
            self._post(self._report, ok, msg)
            if ok and then_start:
                self.bridge.call('start', lambda ok2, m2: self._post(self._report, ok2, f'start: {m2}'))
        self.bridge.set_params(self._param_values(), done)

    def _update_derived(self):
        p = GaitParams(cycle_period=self.vars['cycle_period'].get(), step_length=self.vars['step_length'].get())
        self.derived.set(f'stride {p.stride_length:.2f} m · cadence {p.cadence:.0f} steps/min · '
                         f'speed {p.walking_speed:.2f} m/s')

    def _choose_pattern_csv(self):
        f = filedialog.askopenfilename(title='Reference gait CSV (gait_cycle_pct,hip_deg,knee_deg,ankle_deg)',
                                       filetypes=[('CSV', '*.csv'), ('All', '*')])
        if f:
            self.csv_file.set(f)
            self.pattern.set('csv')

    def _choose_dir(self):
        d = filedialog.askdirectory(initialdir=self.out_dir.get())
        if d:
            self.out_dir.set(d)

    def _toggle_record(self):
        if self.recorder.active:
            path = self.recorder.stop()
            if self.bridge:
                self.bridge.row_sink = None
            self.last_recording = path
            self.rec_btn.configure(text='● Start recording')
            self.rec_status.set(f'saved {os.path.basename(path)} ({self.recorder.rows} samples)')
            return
        if self.bridge is None:
            messagebox.showinfo('Offline', 'Recording needs the live simulation.')
            return
        _, _, params, _, _ = self.bridge.snapshot()
        meta = {'subject': self.subject.get(), 'trial': self.trial.get(), 'notes': self.notes.get(),
                'gait_params': params or self._param_values(), 'software': {'lle_git': _git_describe()},
                'source': 'Gazebo Fortress simulation via ros2_control (joint_state_broadcaster)'}
        prefix = f'{self.subject.get()}_{self.trial.get()}'.replace(' ', '_')
        path = self.recorder.start(self.out_dir.get(), prefix, meta)
        self.bridge.row_sink = self.recorder.write
        self.rec_btn.configure(text='■ Stop recording')
        self.rec_status.set(f'recording → {path}')

    def _open_csv(self):
        f = filedialog.askopenfilename(initialdir=self.out_dir.get(), filetypes=[('CSV', '*.csv')])
        if not f:
            return
        self.load_offline(f)

    def load_offline(self, path):
        self.offline_data = analysis.load_csv(path)
        self.last_recording = path
        self.source_lbl.set(f'Source: {os.path.basename(path)}')
        self._redraw(force=True)

    def _back_to_live(self):
        self.offline_data = None
        self.source_lbl.set('Source: live')

    def _export(self):
        path = self.last_recording
        data = self.offline_data
        if data is None:
            if not path:
                messagebox.showinfo('Export', 'Record a trial (or open a CSV) first.')
                return
            data = analysis.load_csv(path)
        formats = [f for f, v in self.fmt.items() if v.get()] or ['pdf']
        outdir = os.path.splitext(path)[0] + '_figures'
        try:
            files = export_all(data, outdir, formats, int(self.dpi.get()), self.width.get())
        except Exception as exc:  # noqa: BLE001
            messagebox.showerror('Export failed', str(exc))
            return
        messagebox.showinfo('Export', f'{len(files)} files written to\n{outdir}')

    # ------------------------------------------------------------------ update
    def _data(self):
        if self.offline_data is not None:
            return self.offline_data, None, None
        if self.bridge is None:
            return None, None, None
        live, phase, params, latest, n = self.bridge.snapshot()
        if not live:
            return None, phase, latest
        arr = np.array(live, dtype=float)
        return analysis.GaitData({h: arr[:, i] for i, h in enumerate(HEADER)}), phase, latest

    def _tick(self):
        while not self.ui_queue.empty():
            fn, args = self.ui_queue.get_nowait()
            fn(*args)
        try:
            self._redraw()
        except Exception as exc:  # noqa: BLE001 - e.g. ROS context shut down (Ctrl-C)
            if self.bridge is not None and not self.bridge.context.ok():
                self.root.destroy()
                return
            self.status.set(f'GUI update error: {exc}')
        self.root.after(150, self._tick)

    _slow_counter = 0

    def _redraw(self, force=False):
        data, phase, latest = self._data()
        if self.bridge is not None and self.offline_data is None:
            if not self.bridge.connected():
                self.status.set('waiting for gait_generator… (ros2 launch lle sim.launch.py)')
            elif phase is not None:
                walking = 'walking' if phase[4] > 0.5 else 'standing'
                self.status.set(f'{walking} · cycle {int(phase[2])} · right phase {100 * phase[0]:5.1f} % · '
                                f'envelope {phase[3]:.2f}')
            if self.recorder.active:
                self.rec_status.set(f'recording… {self.recorder.rows} samples')
            self._sync_params()
        if latest is not None:
            self._update_table(latest)
        if data is None or len(data) < 2:
            return
        q = self.quantity.get()
        t = data.t
        tmax = t[-1]
        mask = t >= tmax - float(self.window.get()) if self.offline_data is None else slice(None)
        for ax, dof in zip(self.ax_live, DOFS):
            for side in ('r', 'l'):
                y = data.signal(dof, side, q)
                self.live_lines[(dof, side)].set_data(t[mask], y[mask])
                yr = data.signal(dof, side, q, reference=True)
                ln = self.live_lines[(dof, side, 'ref')]
                ln.set_data((t[mask], yr[mask]) if yr is not None else ([], []))
            ax.relim()
            ax.autoscale_view()
            ax.set_ylabel(f'{dof.capitalize()}\n{QUANTITIES[q][1]}')
        self.fig_live._lle_canvas.draw_idle()

        # slower panels: once per ~1 s (or when forced)
        self._slow_counter += 1
        if not force and self._slow_counter % 7:
            return
        x = np.linspace(0, 100, 101)
        for ax, dof in zip(self.ax_cyc, DOFS):
            ax.cla()
            ax.grid(True, color='#e0e0e0', lw=0.5)
            for side in ('r', 'l'):
                c = analysis.cycles(data, dof, side, q)
                if len(c):
                    m = c.mean(0)
                    sd = c.std(0, ddof=1) if len(c) > 1 else np.zeros_like(m)
                    ax.fill_between(x, m - sd, m + sd, color=COLORS[side], alpha=0.2, lw=0)
                    ax.plot(x, m, color=COLORS[side], label=f'{SIDE_NAME[side]} (n={len(c)})')
            cr = analysis.cycles(data, dof, 'r', q, reference=True)
            if len(cr):
                ax.plot(x, cr.mean(0), color='k', ls='--', lw=0.9, label='Reference')
            ax.set_ylabel(f'{dof.capitalize()}\n{QUANTITIES[q][1]}')
            ax.set_xlim(0, 100)
        self.ax_cyc[-1].set_xlabel('Gait cycle (%)')
        if self.ax_cyc[0].lines:
            self.ax_cyc[0].legend(fontsize=8, ncol=3, loc='upper left')
        self.fig_cyc._lle_canvas.draw_idle()

        ax = self.ax_cg[0]
        ax.cla()
        ax.grid(True, color='#e0e0e0', lw=0.5)
        for side in ('r', 'l'):
            h = analysis.cycles(data, 'hip', side, 'angle')
            k = analysis.cycles(data, 'knee', side, 'angle')
            if len(h):
                ax.plot(h.mean(0), k.mean(0), color=COLORS[side], label=SIDE_NAME[side])
                ax.plot(h.mean(0)[0], k.mean(0)[0], 'o', color=COLORS[side])
        ax.set_xlabel('Hip angle (deg)')
        ax.set_ylabel('Knee angle (deg)')
        if ax.lines:
            ax.legend()
        self.fig_cg._lle_canvas.draw_idle()

        rows = gait_metrics(data)
        for r in rows:
            def f(key, nd=1):
                m, s = r[key + '_mean'], r[key + '_sd']
                return '–' if math.isnan(m) else f'{m:.{nd}f} ± {s:.{nd}f}'
            vals = (r['n_cycles'], f('rom_deg'), f('rmse_deg', 2), f('nrmse_pct'), f('pearson_r', 3),
                    f('peak_abs_torque_Nm', 2), f('peak_abs_power_W', 2), f('net_work_J', 3))
            iid = r['joint']
            if self.mtree.exists(iid):
                self.mtree.item(iid, values=vals)
            else:
                self.mtree.insert('', tk.END, iid=iid, text=f"{r['side']} {r['dof']}", values=vals)

    _synced_params = None

    def _sync_params(self):
        """Reflect parameters changed elsewhere (ros2 param set, YAML) in the widgets."""
        params = self.bridge.snapshot()[2]
        if not params or params == self._synced_params:
            return
        self._synced_params = params
        for k, var in self.vars.items():
            if k in params:
                var.set(params[k])
        self.pattern.set(params.get('pattern', self.pattern.get()))
        self.csv_file.set(params.get('csv_file', self.csv_file.get()))
        self._update_derived()

    def _update_table(self, row):
        for side in ('r', 'l'):
            for dof in DOFS:
                b = f'{dof}_{side}_'
                a, ref = row[IDX[b + 'angle_deg']], row[IDX[b + 'ref_angle_deg']]
                vals = (a, ref, a - ref, row[IDX[b + 'vel_dps']], row[IDX[b + 'torque_Nm']])
                self.tree.item(f'{dof}_{side}', values=tuple('–' if math.isnan(v) else f'{v:.1f}'
                                                             if i != 4 else f'{v:.2f}'
                                                             for i, v in enumerate(vals)))

    def on_close(self):
        if self.recorder.active:
            self._toggle_record()
        if self.bridge is not None:
            self.bridge.shutdown()
        self.root.destroy()


def main(argv=None):
    import sys
    ap = argparse.ArgumentParser(description='LLE gait control GUI')
    ap.add_argument('--offline', action='store_true', help='no ROS; analyse recorded CSV files')
    ap.add_argument('--generator', default='gait_generator', help='gait generator node name')
    ap.add_argument('--out-dir', default='~/lle_data')
    ap.add_argument('--open', default=None, help='CSV recording to open at start-up')
    argv = sys.argv[1:] if argv is None else argv
    rclpy = None
    if not ap.parse_known_args(argv)[0].offline:
        import rclpy  # noqa: F811
        argv = rclpy.utilities.remove_ros_args(['x'] + list(argv))[1:]
    a = ap.parse_args(argv)
    bridge = None
    if not a.offline:
        rclpy.init()
        from .ros_bridge import RosBridge
        bridge = RosBridge(a.generator)
    root = tk.Tk()
    gui = LLEGui(root, bridge, a.out_dir)
    if a.open:
        gui.load_offline(a.open)
    try:
        root.mainloop()
    finally:
        if rclpy is not None and rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
