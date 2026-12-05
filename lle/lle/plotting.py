"""Publication-quality figures for LLE gait data (Matplotlib).

Style choices follow common journal requirements (IEEE, Elsevier, Springer, MDPI):
* sizes in inches for single (3.5 in / 88 mm) and double (7.16 in / 182 mm) column
* 8 pt sans-serif text, thin lines, outward ticks, no top/right spines
* TrueType (Type 42) font embedding in PDF/EPS, vector PDF/SVG + 600 dpi PNG/TIFF
* colour-blind-safe Okabe-Ito colours (right = blue, left = vermillion), with the
  reference always drawn dashed black so identity never relies on colour alone
"""
from __future__ import annotations

import os
from typing import Iterable, List, Optional

import matplotlib
import numpy as np
from matplotlib.figure import Figure

from . import DOFS
from .analysis import (QUANTITIES, SIDES, GaitData, cycles, gait_metrics,
                       write_metrics_csv)

COLORS = {'r': '#0072B2', 'l': '#D55E00', 'ref': '#000000', 'band_alpha': 0.22}
SIDE_NAME = {'r': 'Right', 'l': 'Left'}
WIDTHS = {'single': 3.5, 'onehalf': 5.5, 'double': 7.16}
FORMATS_DEFAULT = ('pdf', 'png', 'svg')

STYLE = {
    'font.family': 'sans-serif',
    'font.sans-serif': ['Arial', 'Helvetica', 'Liberation Sans', 'DejaVu Sans'],
    'font.size': 8, 'axes.labelsize': 8, 'axes.titlesize': 8,
    'xtick.labelsize': 7, 'ytick.labelsize': 7, 'legend.fontsize': 7,
    'axes.linewidth': 0.6, 'lines.linewidth': 1.0,
    'xtick.direction': 'out', 'ytick.direction': 'out',
    'xtick.major.width': 0.6, 'ytick.major.width': 0.6,
    'xtick.major.size': 3, 'ytick.major.size': 3,
    'axes.spines.top': False, 'axes.spines.right': False,
    'axes.grid': True, 'grid.color': '#d9d9d9', 'grid.linewidth': 0.4,
    'legend.frameon': False, 'figure.dpi': 100,
    'savefig.dpi': 600, 'savefig.bbox': 'tight', 'savefig.pad_inches': 0.02,
    'pdf.fonttype': 42, 'ps.fonttype': 42, 'svg.fonttype': 'none',
    'mathtext.default': 'regular',
}


def apply_style() -> None:
    matplotlib.rcParams.update(STYLE)


def _new_fig(width: str, nrows: int, height_per_row: float = 1.25) -> Figure:
    apply_style()
    fig = Figure(figsize=(WIDTHS.get(width, 3.5), 0.35 + height_per_row * nrows),
                 constrained_layout=True)
    return fig


def _short_dof(dof: str) -> str:
    return {'hip': 'Hip', 'knee': 'Knee', 'ankle': 'Ankle'}[dof]


def _panel_letter(ax, i: int):
    ax.text(-0.02, 1.02, f'({chr(97 + i)})', transform=ax.transAxes, ha='right', va='bottom',
            fontweight='bold')


def fig_time_series(data: GaitData, quantity: str = 'angle', width: str = 'double',
                    t_range: Optional[tuple] = None, sides: Iterable[str] = SIDES) -> Figure:
    """Hip/knee/ankle signals vs time (actual solid, reference dashed)."""
    fig = _new_fig(width, 3)
    axes = fig.subplots(3, 1, sharex=True)
    t = data.t
    mask = np.ones_like(t, dtype=bool)
    if t_range is not None:
        mask = (t >= t_range[0]) & (t <= t_range[1])
    for i, (ax, dof) in enumerate(zip(axes, DOFS)):
        for side in sides:
            y = data.signal(dof, side, quantity)
            ax.plot(t[mask], y[mask], color=COLORS[side], label=f'{SIDE_NAME[side]}')
            yr = data.signal(dof, side, quantity, reference=True)
            if yr is not None:
                ax.plot(t[mask], yr[mask], color=COLORS[side], ls='--', lw=0.8, alpha=0.9,
                        label=f'{SIDE_NAME[side]} reference')
        ax.set_ylabel(f'{_short_dof(dof)}\n{QUANTITIES[quantity][1]}')
        _panel_letter(ax, i)
    axes[-1].set_xlabel('Time (s)')
    axes[0].legend(ncol=4, loc='lower left', bbox_to_anchor=(0, 1.08))
    return fig


def fig_gait_cycle(data: GaitData, quantity: str = 'angle', width: str = 'single',
                   sides: Iterable[str] = SIDES, show_reference: bool = True) -> Figure:
    """Mean +- SD over steady-state cycles vs % gait cycle (0 % = initial contact)."""
    fig = _new_fig(width, 3, 1.15)
    axes = fig.subplots(3, 1, sharex=True)
    x = np.linspace(0, 100, 101)
    n_used = {}
    for i, (ax, dof) in enumerate(zip(axes, DOFS)):
        for side in sides:
            c = cycles(data, dof, side, quantity)
            n_used[side] = len(c)
            if len(c) == 0:
                continue
            m = c.mean(axis=0)
            sd = c.std(axis=0, ddof=1) if len(c) > 1 else np.zeros_like(m)
            ax.fill_between(x, m - sd, m + sd, color=COLORS[side], alpha=COLORS['band_alpha'], lw=0)
            ax.plot(x, m, color=COLORS[side], label=f'{SIDE_NAME[side]} (n = {len(c)})')
            if show_reference and side == list(sides)[0]:
                cr = cycles(data, dof, side, quantity, reference=True)
                if len(cr):
                    ax.plot(x, cr.mean(axis=0), color=COLORS['ref'], ls='--', lw=0.8, label='Reference')
        ax.set_ylabel(f'{_short_dof(dof)}\n{QUANTITIES[quantity][1]}')
        ax.set_xlim(0, 100)
        _panel_letter(ax, i)
    axes[-1].set_xlabel('Gait cycle (%)')
    axes[0].legend(ncol=3, loc='lower left', bbox_to_anchor=(0, 1.08))
    return fig


def fig_cyclogram(data: GaitData, width: str = 'single') -> Figure:
    """Hip-knee angle-angle diagram (mean cycle) for each side."""
    apply_style()
    fig = Figure(figsize=(WIDTHS.get(width, 3.5), 2.6), constrained_layout=True)
    ax = fig.subplots()
    for side in SIDES:
        h = cycles(data, 'hip', side, 'angle')
        k = cycles(data, 'knee', side, 'angle')
        if len(h) == 0:
            continue
        ax.plot(h.mean(0), k.mean(0), color=COLORS[side], label=SIDE_NAME[side])
        ax.plot(h.mean(0)[0], k.mean(0)[0], 'o', ms=4, color=COLORS[side], mec='white', mew=0.6)
        hr = cycles(data, 'hip', side, 'angle', reference=True)
        kr = cycles(data, 'knee', side, 'angle', reference=True)
        if side == 'r' and len(hr):
            ax.plot(hr.mean(0), kr.mean(0), color=COLORS['ref'], ls='--', lw=0.8, label='Reference')
    ax.set_xlabel('Hip angle (deg)')
    ax.set_ylabel('Knee angle (deg)')
    ax.legend(loc='best')
    ax.set_title('Hip-knee cyclogram (marker = initial contact)', loc='left')
    return fig


def fig_tracking_error(data: GaitData, width: str = 'single') -> Figure:
    """RMSE (mean +- SD across cycles) between measured and reference angle."""
    rows = gait_metrics(data)
    apply_style()
    fig = Figure(figsize=(WIDTHS.get(width, 3.5), 2.2), constrained_layout=True)
    ax = fig.subplots()
    xs = np.arange(len(DOFS))
    w = 0.36
    for k, side in enumerate(SIDES):
        r = [next(m for m in rows if m['joint'] == f'{d}_{side}') for d in DOFS]
        mean = [m['rmse_deg_mean'] for m in r]
        sd = [m['rmse_deg_sd'] for m in r]
        pos = xs + (k - 0.5) * w
        ax.bar(pos, mean, w * 0.92, yerr=sd, color=COLORS[side], label=SIDE_NAME[side],
               error_kw={'elinewidth': 0.6, 'capsize': 2, 'capthick': 0.6})
    ax.set_xticks(xs, [_short_dof(d) for d in DOFS])
    ax.set_ylabel('Tracking RMSE (deg)')
    ax.grid(axis='x', visible=False)
    ax.legend()
    return fig


FIGURES = {
    'angle_vs_time': lambda d, w: fig_time_series(d, 'angle', 'double'),
    'velocity_vs_time': lambda d, w: fig_time_series(d, 'velocity', 'double'),
    'torque_vs_time': lambda d, w: fig_time_series(d, 'torque', 'double'),
    'angle_vs_gait_cycle': lambda d, w: fig_gait_cycle(d, 'angle', w),
    'velocity_vs_gait_cycle': lambda d, w: fig_gait_cycle(d, 'velocity', w),
    'torque_vs_gait_cycle': lambda d, w: fig_gait_cycle(d, 'torque', w, show_reference=False),
    'power_vs_gait_cycle': lambda d, w: fig_gait_cycle(d, 'power', w, show_reference=False),
    'hip_knee_cyclogram': lambda d, w: fig_cyclogram(d, w),
    'tracking_rmse': lambda d, w: fig_tracking_error(d, w),
}


def save_figure(fig: Figure, path_no_ext: str, formats: Iterable[str] = FORMATS_DEFAULT,
                dpi: int = 600) -> List[str]:
    out = []
    for fmt in formats:
        p = f'{path_no_ext}.{fmt}'
        kw = {'dpi': dpi}
        if fmt in ('tif', 'tiff'):
            kw['pil_kwargs'] = {'compression': 'tiff_lzw'}
        fig.savefig(p, **kw)
        out.append(p)
    return out


def export_all(data: GaitData, outdir: str, formats: Iterable[str] = FORMATS_DEFAULT,
               dpi: int = 600, width: str = 'single', which: Optional[Iterable[str]] = None) -> List[str]:
    """Write every figure plus ``gait_metrics.csv`` into ``outdir``."""
    os.makedirs(outdir, exist_ok=True)
    written = []
    for name, make in FIGURES.items():
        if which is not None and name not in which:
            continue
        fig = make(data, width)
        written += save_figure(fig, os.path.join(outdir, name), formats, dpi)
    mpath = os.path.join(outdir, 'gait_metrics.csv')
    write_metrics_csv(gait_metrics(data), mpath)
    written.append(mpath)
    return written


def main(argv=None):
    """CLI: ``ros2 run lle plot_gait <recording.csv> [-o outdir] [--dpi 600] ...``"""
    import argparse
    from .analysis import load_csv
    ap = argparse.ArgumentParser(description='Export publication figures and metrics from an LLE gait CSV.')
    ap.add_argument('csv')
    ap.add_argument('-o', '--outdir', default=None, help='default: <csv name>_figures/')
    ap.add_argument('--dpi', type=int, default=600)
    ap.add_argument('--formats', default=','.join(FORMATS_DEFAULT), help='e.g. pdf,png,svg,eps,tiff')
    ap.add_argument('--width', choices=sorted(WIDTHS), default='single')
    ap.add_argument('--only', default=None, help='comma-separated figure names: ' + ', '.join(FIGURES))
    a = ap.parse_args(argv)
    data = load_csv(a.csv)
    outdir = a.outdir or os.path.splitext(a.csv)[0] + '_figures'
    files = export_all(data, outdir, a.formats.split(','), a.dpi, a.width,
                       a.only.split(',') if a.only else None)
    for f in files:
        print(f)


if __name__ == '__main__':
    main()
