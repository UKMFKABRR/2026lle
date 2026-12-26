"""Summarize the held-out simulations in reference_test.csv and groups.csv.

Run with Python 3, NumPy and SciPy. All paths are relative to this file.
Differences are dual minus comparator. The 41 comfortable profiles are the
observational units. No time samples or additional conditions enter the
inferential sample. All confidence intervals are pointwise and two-sided.
"""
import csv
from pathlib import Path

import numpy as np
from scipy import optimize, stats


ROOT = Path(__file__).resolve().parent
JOINTS = ("hip", "knee")
OUTCOMES = ("rmse_deg", "tv_V_s")
FIELDS = OUTCOMES + ("peak_error_deg", "sat_pct")
COMPARATORS = ("alt_fixed", "fixed", "matched")
CONTROLLERS = {"fixed", "gain", "layer", "dual", "alt_fixed", "alt_gain", "alt_layer"}
MAIN = ("comfortable", 2.5)
CONDITIONS = (("slow", 2.5), MAIN, ("fast", 2.5), ("comfortable", 2.), ("comfortable", 3.))
N_BOOT = 20_000
SEED = 2026


def read(name):
    with (ROOT / name).open(encoding="utf-8-sig", newline="") as f:
        yield from csv.DictReader(f)


def write(name, rows):
    with (ROOT / name).open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(f"{name}: {len(rows)} rows")


def load():
    """Align records by source identifier. Reject duplicate or missing matches."""
    groups = {}
    for row in read("groups.csv"):
        pid = row["source"]
        if pid == "WBDS01":
            continue
        age = {"o": "older", "y": "younger"}[row["age_group"].strip().lower()[0]]
        gender = row["gender"].strip().upper()
        if pid in groups or gender not in {"F", "M"}:
            raise ValueError(f"Check group metadata for {pid}")
        groups[pid] = {"age_group": age, "gender": gender}
    ids = sorted(groups)
    if ids != [f"WBDS{i:02d}" for i in range(2, 43)]:
        raise ValueError("Expected one metadata record for each of WBDS02 through WBDS42")
    data = {}
    for row in read("reference_test.csv"):
        cond = (row["profile"], float(row["period_s"]))
        key = (cond, row["joint"], row["controller"])
        pid = row["source"]
        observations = data.setdefault(key, {})
        values = [float(row[f]) for f in FIELDS]
        if (pid not in groups or pid in observations or not np.isfinite(values).all()
                or cond not in CONDITIONS or row["joint"] not in JOINTS
                or int(row.get("seed", 7)) != 7 or min(values[:2]) <= 0
                or values[2] < values[0] or not 0 <= values[3] <= 100):
            raise ValueError(f"Invalid or duplicate observation for {key} {pid}")
        observations[pid] = values
    available = {}
    for cond, expected in zip(CONDITIONS, (40, 41, 39, 41, 41)):
        expected_modes = CONTROLLERS | {"matched"} if cond == MAIN else CONTROLLERS
        for joint in JOINTS:
            actual_modes = {mode for c, j, mode in data if c == cond and j == joint}
            if actual_modes != expected_modes:
                raise ValueError(f"Check controller set for {cond} {joint}")
        people = set(data[cond, "hip", "dual"])
        if len(people) != expected:
            raise ValueError(f"Expected {expected} eligible records for {cond}")
        for key, observations in data.items():
            if key[0] == cond and set(observations) != people:
                raise ValueError(f"Unpaired records for {key}")
        available[cond] = people
    return ids, groups, data, available


def adjust_holm(rows, column):
    """Step-down adjustment with monotonicity enforced within a test family."""
    ordered = sorted(rows, key=lambda r: r[column])
    running = 0.
    for rank, row in enumerate(ordered):
        running = max(running, (len(rows) - rank) * row[column])
        row[column + "_holm"] = min(1., running)


def condition_summary(data, available):
    """Aggregate one observation per person within each replay condition."""
    complete = set.intersection(*(available[c] for c in CONDITIONS if c[1] == 2.5))
    if len(complete) != 38:
        raise ValueError("Expected 38 people with all three source walking conditions")
    rows = []
    for sample in ("available", "complete"):
        for cond in CONDITIONS:
            if sample == "complete" and cond[1] != 2.5:
                continue
            ids = sorted(available[cond] if sample == "available" else complete)
            for joint in JOINTS:
                dual = np.array([data[cond, joint, "dual"][pid] for pid in ids])
                for c, j, controller in sorted(data):
                    if (c, j) != (cond, joint):
                        continue
                    group = data[cond, joint, controller]
                    x = np.array([group[pid] for pid in ids])
                    row = dict(sample=sample, profile=c[0], period_s=c[1], joint=j,
                               controller=controller, n=len(ids))
                    for k, field in enumerate(FIELDS):
                        row[field + "_mean"] = x[:, k].mean()
                        row[field + "_sd"] = x[:, k].std(ddof=1)
                        row[field + "_median"] = np.median(x[:, k])
                        if field in OUTCOMES:
                            row[field + "_dual_change_pct"] = 100 * (
                                dual[:, k].mean() / x[:, k].mean() - 1)
                    rows.append(row)
    return rows


def paired_effects(data, ids):
    """Paired mean intervals, bootstrap ratios of means and exact sign tests."""
    n = len(ids)
    # Reuse one matrix of source indices across all joints, comparators and metrics.
    draws = np.random.default_rng(SEED).integers(n, size=(N_BOOT, n))
    critical = stats.t.ppf(.975, n-1)
    rows, matched = [], {}
    for joint in JOINTS:
        for comp in COMPARATORS:
            for k, field in enumerate(OUTCOMES):
                x = np.array([data[MAIN, joint, comp][pid][k] for pid in ids])
                y = np.array([data[MAIN, joint, "dual"][pid][k] for pid in ids])
                diff = y - x
                if comp == "matched":
                    matched[joint, field] = diff
                se = diff.std(ddof=1) / np.sqrt(n)
                half = critical * se
                pct = 100 * (y.mean() / x.mean() - 1)
                boot = 100 * (y[draws].mean(axis=1) / x[draws].mean(axis=1) - 1)
                lo, hi = np.percentile(boot, [2.5, 97.5])
                lower = int((diff < 0).sum())
                higher = int((diff > 0).sum())
                nonzero = lower + higher
                p = stats.binomtest(lower, nonzero, .5, alternative="two-sided").pvalue
                rows.append(dict(
                    joint=joint, comparator=comp, metric=field, n=n,
                    fixed_mean=x.mean(), dual_mean=y.mean(), difference=diff.mean(),
                    ci_low=diff.mean()-half, ci_high=diff.mean()+half, df=n-1,
                    change_pct=pct, bootstrap_low_pct=lo, bootstrap_high_pct=hi,
                    lower=lower, higher=higher, ties=n-nonzero, sign_p=p,
                    difference_sd=diff.std(ddof=1), difference_se=se,
                    t_critical=critical, min_profile_change_pct=100*(y/x-1).min(),
                    max_profile_change_pct=100*(y/x-1).max()))
    adjust_holm(rows, "sign_p")
    return rows, matched


def subgroup_effects(groups, ids, matched):
    """Welch comparisons on within-profile changes for the TV-matched controller."""
    rows = []
    for by, a, b in (("age_group", "older", "younger"), ("gender", "F", "M")):
        mask = np.array([groups[pid][by] == a for pid in ids])
        if mask.sum() != 18 or (~mask).sum() != 23:
            raise ValueError(f"Unexpected group sizes for {by}")
        for (joint, field), diff in matched.items():
            # Report RMSE contrasts in millidegrees for readability.
            factor, unit = (1000., "mdeg") if field == "rmse_deg" else (1., "V/s")
            x, y = factor * diff[mask], factor * diff[~mask]
            test = stats.ttest_ind(x, y, equal_var=False, alternative="two-sided")
            ci = test.confidence_interval(confidence_level=.95)
            rows.append(dict(
                grouping=by, group_a=a, group_b=b, joint=joint,
                metric=field, unit=unit, n_a=len(x), n_b=len(y),
                mean_a=x.mean(), sd_a=x.std(ddof=1), mean_b=y.mean(), sd_b=y.std(ddof=1),
                difference=x.mean()-y.mean(), ci_low=ci.low, ci_high=ci.high,
                welch_t=test.statistic, df=test.df, p=test.pvalue))
    adjust_holm(rows, "p")
    return rows


def sensitivity(n):
    """Two-sided paired-t sensitivity benchmarks, not power for sign tests."""
    rows = []
    for alpha in (.05, .05/12):
        df = n-1
        critical = stats.t.ppf(1-alpha/2, df)

        def power(dz):
            ncp = dz * np.sqrt(n)
            # Squaring a noncentral t gives F(1, df, ncp**2). This avoids
            # cancellation in the extreme left tail of the t distribution.
            return 1 - stats.ncf.cdf(critical**2, 1, df, ncp**2)

        dz = optimize.brentq(lambda d: power(d)-.8, 0., 1.)
        ncp = dz * np.sqrt(n)
        achieved = stats.nct.cdf(-critical, df, ncp) + stats.nct.sf(critical, df, ncp)
        np.testing.assert_allclose(achieved, .8, atol=1e-9, rtol=0.)
        rows.append(dict(n=n, df=df, alpha=alpha, target_power=.8, t_critical=critical,
                         minimum_dz=dz, noncentrality=ncp, computed_power=achieved))
    return rows


def main():
    ids, groups, data, available = load()
    conditions = condition_summary(data, available)
    paired, matched = paired_effects(data, ids)
    subgroups = subgroup_effects(groups, ids, matched)
    power = sensitivity(len(ids))
    write("paired_effects.csv", paired)
    write("group_effects.csv", subgroups)
    write("condition_summary.csv", conditions)
    write("power.csv", power)


if __name__ == "__main__":
    main()
