"""Regenerate controller trade-offs, synthetic tracking, voltage and parameter plots.

Run after replicate.py and reference_test.py. All inputs and outputs reside in
this script's directory. No interpolation, smoothing or point jitter is applied.
"""
import csv
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.lines import Line2D


ROOT = Path(__file__).resolve().parent
BLUE, TEAL, AMBER, INK = "#254c77", "#00837e", "#ba4a1c", "#213843"
JOINTS = ("hip", "knee")
plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 9.2, "axes.spines.top": False,
    "axes.spines.right": False, "axes.edgecolor": "#627780", "axes.linewidth": .6,
    "axes.labelcolor": "#1f333b", "text.color": "#142b36", "xtick.color": "#344a54",
    "ytick.color": "#344a54", "xtick.major.size": 3, "ytick.major.size": 3,
    "axes.titleweight": "bold", "axes.titlesize": 10, "legend.frameon": False,
    "pdf.fonttype": 42, "pdf.compression": 8, "path.simplify": False,
})


def rows(name):
    with (ROOT / (name + ".csv")).open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def save(fig, name):
    fig.savefig(ROOT / (name + ".pdf"), bbox_inches="tight", pad_inches=.055,
                metadata={"Creator": "Matplotlib", "CreationDate": None})
    plt.close(fig)


def trace(joint, profile):
    with np.load(ROOT / f"{joint}_{profile}.npz", allow_pickle=False) as f:
        a = f["trace"]
    assert a.shape == (20000, 9) and np.isfinite(a).all()
    t, ref, fixed, dual, k, phi, uf, ud, _ = a.T
    np.testing.assert_allclose(t, np.arange(len(t)) * .001, atol=1e-12, rtol=0)
    trials = {r["controller"]: r for r in rows("evaluation")
              if (r["joint"], r["profile"], r["seed"]) == (joint, profile, "7")}
    for mode, angle, voltage in [("fixed", fixed, uf), ("dual", dual, ud)]:
        rmse = np.sqrt(np.mean((ref-angle)**2))
        tv = np.abs(np.diff(voltage)).sum()/20
        target = [float(trials[mode][m]) for m in ("rmse_deg", "tv_V_s")]
        np.testing.assert_allclose([rmse, tv], target, rtol=1e-9)
    for name, observed in [("k", k), ("phi", phi)]:
        target = [float(trials["dual"][name+s]) for s in ("_min", "_max")]
        np.testing.assert_allclose([observed.min(), observed.max()], target, rtol=1e-9)
    return a.T


def title(ax, col):
    ax.set_title("AB"[col] + "   " + JOINTS[col].capitalize(), loc="left")


def grid(ax):
    ax.set_axisbelow(True)
    ax.grid(axis="y", color="#d7e0e2", lw=.45)


def tradeoff():
    records = [r for r in rows("reference_test") if r["profile"] == "comfortable"
               and float(r["period_s"]) == 2.5 and r["seed"] == "7"]
    styles = [("fixed", "Fixed", "o", BLUE), ("gain", "Gain only", "s", TEAL),
              ("layer", "Thickness only", "^", "#85538a"),
              ("dual", "Dual", "D", AMBER), ("matched", "Training TV match", "P", "#53595f")]
    fig, axs = plt.subplots(1, 2, figsize=(7.25, 3.45))
    fig.subplots_adjust(left=.09, right=.985, wspace=.2, bottom=.265, top=.89)
    for col, (ax, joint) in enumerate(zip(axs, JOINTS)):
        for mode, _, marker, colour in styles:
            selected = [r for r in records if r["joint"] == joint and r["controller"] == mode]
            assert len(selected) == len({r["source"] for r in selected}) == 41
            tv = np.array([float(r["tv_V_s"]) for r in selected])
            error = np.array([1000*float(r["rmse_deg"]) for r in selected])
            ax.scatter(tv, error, c=colour, marker=marker, s=11, lw=0, alpha=.39, zorder=2)
            ax.scatter(tv.mean(), error.mean(), c=colour, marker=marker, s=53,
                       edgecolor="white", lw=.8, zorder=4)
        title(ax, col)
        ax.set_xlabel("Voltage variation (V/s)")
        ax.set_xlim((1050, 1660) if col == 0 else (1355, 1798))
        ax.set_ylim((15, 35) if col == 0 else (30, 60))
        ax.set_xticks(np.arange(1100, 1650, 100) if col == 0 else np.arange(1400, 1800, 100))
        ax.set_yticks(np.arange(15, 36, 5) if col == 0 else np.arange(30, 61, 5))
        grid(ax)
    axs[0].set_ylabel("RMSE (millidegrees)")
    handles = [Line2D([], [], ls="", marker=m, color=c, ms=6) for _, _, m, c in styles]
    fig.legend(handles, [label for _, label, _, _ in styles], loc="lower center", ncol=5,
               columnspacing=1.35, handletextpad=.4, handlelength=1., fontsize=9.)
    save(fig, "tradeoff")


def synthetic():
    fig, axs = plt.subplots(2, 2, figsize=(7.25, 4.35), sharex=True)
    fig.subplots_adjust(left=.11, right=.98, wspace=.27, hspace=.22, bottom=.21, top=.91)
    for col, joint in enumerate(JOINTS):
        t, ref, fix, dual, *_ = trace(joint, "rectified")
        top, bot = axs[:, col]
        title(top, col)
        top.plot(t, dual, color=TEAL, lw=2.3)
        top.plot(t, ref, color=INK, lw=.95, ls=(0, (4, 3)))
        top.set_yticks(np.arange(0, 11, 2) if col == 0 else np.arange(-20, 1, 5))
        bot.plot(t, ref-fix, color=BLUE, lw=1.05)
        bot.plot(t, ref-dual, color=AMBER, lw=.68)
        bot.set(ylim=(-.055, .017), yticks=[-.04, -.02, 0.], xlabel="Time (s)")
        for ax in (top, bot):
            for start, end in [(4, 7), (10, 15)]:
                ax.axvspan(start, end, color="#e8edf0", zorder=-1)
            ax.set(xlim=(0, 20), xticks=np.arange(0, 21, 5))
            grid(ax)
    axs[0, 0].set_ylabel("Angle (deg)")
    axs[1, 0].set_ylabel("Error (deg)")
    fig.legend([*axs[0, 0].lines, *axs[1, 0].lines],
               ["Dual angle", "Reference", "Fixed error", "Dual error"],
               ncol=4, loc="lower center", columnspacing=1.35)
    save(fig, "synthetic")


def voltage():
    fig, axs = plt.subplots(2, 2, figsize=(7.25, 4.48))
    fig.subplots_adjust(left=.10, right=.98, wspace=.24, hspace=.60, bottom=.208, top=.92)
    for col, joint in enumerate(JOINTS):
        t, _, _, _, _, _, fixed, dual, _ = trace(joint, "gait")
        top, bot = axs[:, col]
        title(top, col)
        for ax, left, right, scale, origin, width in (
                (top, 9500, 12000, 1., 0., .52), (bot, 9960, 10040, 1000., 10., 1.05)):
            idx = slice(left, right+1)
            x = (t[idx]-origin)*scale
            ax.plot(x, fixed[idx], color=BLUE, lw=width, zorder=3)
            ax.plot(x, dual[idx], color=AMBER, lw=width, zorder=4)
            ax.set_xlim(x[0], x[-1])
            ax.axvline((10-origin)*scale, color=INK, lw=1, ls=(0, (3, 2)), zorder=2)
            grid(ax)
        top.set(xticks=np.arange(9.5, 12.1, .5), xlabel="Time (s)")
        bot.set(xticks=[-40, -20, 0, 20, 40], xlabel="Time from load onset (ms)")
        top.set_ylim((-5.5, 13) if col == 0 else (-12, 8))
        bot.set_ylim((2.5, 10.2) if col == 0 else (-7.0, 1.5))
    for ax in axs[:, 0]:
        ax.set_ylabel("Applied voltage (V)")
    handles = [Line2D([], [], color=c, lw=1.5) for c in (BLUE, AMBER)]
    handles.append(Line2D([], [], color=INK, lw=1, ls=(0, (3, 2))))
    fig.legend(handles, ["Fixed", "Dual", "6 Hz load onset"], loc="lower center",
               ncol=3, columnspacing=1.6)
    save(fig, "voltage")


def parameters():
    boxes = {r["joint"]: r for r in rows("selection") if float(r["ceiling_factor"]) == 1.}
    fig, axs = plt.subplots(2, 2, figsize=(7.25, 4.12), sharex=True)
    fig.subplots_adjust(left=.12, right=.98, wspace=.31, hspace=.18, bottom=.21, top=.915)
    for col, joint in enumerate(JOINTS):
        t, _, _, _, k, phi, *_ = trace(joint, "gait")
        top, bot = axs[:, col]
        title(top, col)
        for ax, name, values, colour in [(top, "k", k, BLUE), (bot, "phi", phi, TEAL)]:
            lo, hi = (float(boxes[joint][name+suffix]) for suffix in ("_low", "_high"))
            assert lo <= values.min() <= values.max() <= hi
            ax.plot(t, values, color=colour, lw=.28)
            for bound in (lo, hi):
                ax.axhline(bound, color=INK, ls=(0, (3, 2)), lw=.95)
            m = (hi-lo)*.08
            ax.set(xlim=(0, 20), ylim=(lo-m, hi+m), xticks=np.arange(0, 21, 5))
        top.set_yticks([4.625, 6., 7., 8.] if col == 0 else [5.75, 6.5, 7., 8.],
                       ["4.625", "6", "7", "8"] if col == 0 else ["5.75", "6.5", "7", "8"])
        bot.set_yticks([200, 275, 350, 425] if col == 0 else [200, 250, 300, 350])
        bot.set_xlabel("Time (s)")
    axs[0, 0].set_ylabel("Input gain (V)")
    axs[1, 0].set_ylabel("Thickness (deg/s²)")
    fig.legend([Line2D([], [], color=INK, ls=(0, (3, 2)), lw=.95)],
               ["Selected lower and upper limits"], loc="lower center")
    save(fig, "parameters")


if __name__ == "__main__":
    tradeoff()
    # Coalesce visually collinear path segments in the vector rendering only.
    with matplotlib.rc_context({"path.simplify": True, "path.simplify_threshold": .025}):
        synthetic()
    voltage()
    parameters()
