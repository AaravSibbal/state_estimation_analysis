#!/usr/bin/env python3
"""
sweep_heatmap.py: turn a 2-gain parameter sweep into heat maps.

Input: one CSV, one row per (trial, gain_x, gain_y) run, e.g.

    trial,kp,ki,rmse
    broad_01,0.1,0.001,2.31
    broad_01,0.1,0.003,2.12
    ...

Output (in --out, default sweep_plots/):
    heatmap_<metric>.png      mean | worst case | failed runs, side by side + the two headline numbers
    per_trial_best_<metric>.csv  each trial's own best gains (what the oracle uses)
    per_trial_<metric>.png    one small heat map per trial   (--per-trial)
    summary_<metric>.csv      per-cell median / mean / worst / n / failures

NaN / Inf / empty metric values count as FAILED runs (the filter diverged).
A failed run makes that cell's worst case Inf, so a gain pair that blows up
on even one trial can't hide behind a good median.

Usage:
    python3 tools/sweep_heatmap.py results/mahony_sweep.csv
    python3 tools/sweep_heatmap.py results.csv --x kp --y ki --metric rmse --per-trial
"""

import argparse
import math
import sys
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LogNorm, Normalize


def parse_args():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("csv", help="sweep results CSV")
    p.add_argument("--x", default="kp", help="column for the x axis (default: kp)")
    p.add_argument("--y", default="ki", help="column for the y axis (default: ki)")
    p.add_argument("--metric", default="rmse", help="column to colour by (default: rmse)")
    p.add_argument("--trial", default="trial", help="column naming the trial (default: trial)")
    p.add_argument("--higher-is-better", action="store_true",
                   help="metric is a score, not an error (flips best = max)")
    p.add_argument("--color-scale", choices=["auto", "log", "linear"], default="auto",
                   help="colour scale for the metric (auto = log if values span >20x)")
    p.add_argument("--clip", type=float, default=None,
                   help="cap the colour scale at this metric value (keeps one huge cell from washing out the rest)")
    p.add_argument("--per-trial", action="store_true", help="also draw one heat map per trial")
    p.add_argument("--top", type=int, default=5, help="how many best cells to print (default: 5)")
    p.add_argument("--out", default="sweep_plots", help="output directory (default: sweep_plots)")
    p.add_argument("--title", default=None, help="figure title prefix")
    return p.parse_args()


def fmt_gain(v):
    """Short tick label: 0.001 -> 1e-03, 0.25 -> 0.25, 12 -> 12."""
    if v == 0:
        return "0"
    if abs(v) < 0.01 or abs(v) >= 1000:
        return f"{v:.0e}"
    return f"{v:.3g}"


def load(args):
    df = pd.read_csv(args.csv)
    missing = [c for c in (args.x, args.y, args.metric, args.trial) if c not in df.columns]
    if missing:
        sys.exit(f"error: column(s) {missing} not in CSV. Columns are: {list(df.columns)}\n"
                 f"       use --x/--y/--metric/--trial to point at the right ones")
    df[args.metric] = pd.to_numeric(df[args.metric], errors="coerce")
    df["_failed"] = ~np.isfinite(df[args.metric])
    return df


def summarize(df, args):
    sign = -1.0 if args.higher_is_better else 1.0
    # worst case: max error (or min score); a failed run makes it +/-inf
    worst_fill = np.inf * sign

    def worst(s):
        if not np.all(np.isfinite(s)):
            return worst_fill
        return s.max() if not args.higher_is_better else s.min()

    g = df.groupby([args.x, args.y])
    out = pd.DataFrame({
        # mean over ALL trials; a diverged run makes the mean inf, so a gain pair
        # that fails anywhere can never be picked as the best fixed tuning
        "mean":   g[args.metric].apply(lambda s: s.mean() if np.all(np.isfinite(s)) else worst_fill),
        "median": g[args.metric].apply(lambda s: s[np.isfinite(s)].median()),
        "worst":  g[args.metric].apply(worst),
        "n":      g.size(),
        "failed": g["_failed"].sum().astype(int),
    }).reset_index()
    # a cell where every run failed has no meaningful median
    out.loc[out["failed"] == out["n"], "median"] = np.nan
    return out


def headline(df, summary, args):
    """
    The two numbers:
      oracle     = for each trial, the best metric over all gain pairs; averaged over trials.
                   ("if we could cheat and tune perfectly for every trial")
      best fixed = for each gain pair, the metric averaged over trials; the best of those.
                   ("the one tuning you'd actually ship")
    gap = best fixed - oracle (for errors). Small gap: one tuning works everywhere.
    """
    m = args.metric
    ok = df[~df["_failed"]]
    pick = "idxmax" if args.higher_is_better else "idxmin"
    per_trial = ok.loc[getattr(ok.groupby(args.trial)[m], pick)()][[args.trial, args.x, args.y, m]]
    dead = sorted(set(df[args.trial]) - set(per_trial[args.trial]), key=str)
    oracle = per_trial[m].mean()

    cand = summary[np.isfinite(summary["mean"])]
    if cand.empty:
        best = None
    else:
        best = cand.loc[getattr(cand["mean"], pick)()]
    return oracle, best, per_trial, dead


def grid(summary, args, col):
    """Pivot to a 2D array. Cells are by index, so a geometric sweep gives a log axis."""
    xs = np.sort(summary[args.x].unique())
    ys = np.sort(summary[args.y].unique())
    piv = summary.pivot(index=args.y, columns=args.x, values=col).reindex(index=ys, columns=xs)
    return xs, ys, piv.to_numpy(dtype=float)


def make_norm(values, args):
    finite = values[np.isfinite(values)]
    if finite.size == 0:
        return Normalize(0, 1)
    lo, hi = finite.min(), finite.max()
    if args.clip is not None:
        hi = min(hi, args.clip) if not args.higher_is_better else hi
    use_log = args.color_scale == "log" or (
        args.color_scale == "auto" and lo > 0 and hi / lo > 20)
    if use_log and lo > 0:
        return LogNorm(vmin=lo, vmax=hi)
    return Normalize(vmin=lo, vmax=hi)


def draw(ax, xs, ys, Z, norm, args, title, mark_best=True, cmap="viridis", cbar_label=None):
    # dark = good: viridis low end is dark, so flip it for "higher is better"
    cm = plt.get_cmap(cmap + ("_r" if args.higher_is_better and cmap == "viridis" else "")).copy()
    cm.set_bad("#d9d9d9")  # NaN cells (all runs failed / not swept) = grey
    Zplot = np.where(np.isfinite(Z), Z, np.nan)
    im = ax.imshow(Zplot, origin="lower", aspect="auto", cmap=cm, norm=norm, interpolation="nearest")

    # hatch cells whose worst case is inf (at least one run diverged)
    for (j, i), v in np.ndenumerate(Z):
        if np.isinf(v):
            ax.add_patch(plt.Rectangle((i - 0.5, j - 0.5), 1, 1, fill=False, hatch="xx",
                                       edgecolor="#b22222", linewidth=0))

    if mark_best and np.isfinite(Z).any():
        flat = np.where(np.isfinite(Z), Z, np.inf if not args.higher_is_better else -np.inf)
        j, i = np.unravel_index(np.argmin(flat) if not args.higher_is_better else np.argmax(flat), Z.shape)
        ax.plot(i, j, marker="*", markersize=16, color="white", markeredgecolor="black")

    step_x = max(1, math.ceil(len(xs) / 10))
    step_y = max(1, math.ceil(len(ys) / 10))
    ax.set_xticks(range(0, len(xs), step_x))
    ax.set_xticklabels([fmt_gain(v) for v in xs[::step_x]], rotation=45, ha="right")
    ax.set_yticks(range(0, len(ys), step_y))
    ax.set_yticklabels([fmt_gain(v) for v in ys[::step_y]])
    ax.set_xlabel(args.x)
    ax.set_ylabel(args.y)
    ax.set_title(title)
    cb = plt.colorbar(im, ax=ax, fraction=0.046, pad=0.04)
    if cbar_label:
        cb.set_label(cbar_label)


def print_top(summary, args, col, label):
    asc = not args.higher_is_better
    s = summary[np.isfinite(summary[col])].sort_values(col, ascending=asc).head(args.top)
    print(f"\nbest {len(s)} by {label}:")
    print(f"  {args.x:>10} {args.y:>10} {'mean':>10} {'worst':>10} {'failed':>7}")
    for _, r in s.iterrows():
        print(f"  {fmt_gain(r[args.x]):>10} {fmt_gain(r[args.y]):>10} "
              f"{r['mean']:>10.4g} {r['worst']:>10.4g} {int(r['failed']):>4}/{int(r['n'])}")


def check_geometric(vals, name):
    v = np.sort(np.unique(vals))
    if len(v) < 3 or np.any(v <= 0):
        return
    ratios = v[1:] / v[:-1]
    diffs = np.diff(v)
    if np.ptp(ratios) / ratios.mean() > 0.1 and np.ptp(diffs) / diffs.mean() < 0.1 and v[-1] / v[0] > 20:
        print(f"note: {name} values look linearly spaced over {v[-1]/v[0]:.0f}x. The axis is drawn "
              f"one cell per value, so most cells crowd the high end. Sweep with geometric spacing "
              f"(e.g. np.geomspace / multiply by a constant each step) to get a log axis.")


def main():
    args = parse_args()
    df = load(args)
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    m = args.metric
    prefix = (args.title + ": ") if args.title else ""

    check_geometric(df[args.x], args.x)
    check_geometric(df[args.y], args.y)

    summary = summarize(df, args)
    summary.to_csv(out_dir / f"summary_{m}.csv", index=False)

    oracle, best, per_trial_best, dead = headline(df, summary, args)
    per_trial_best.to_csv(out_dir / f"per_trial_best_{m}.csv", index=False)

    xs, ys, Zmean = grid(summary, args, "mean")
    _, _, Zworst = grid(summary, args, "worst")
    _, _, Zfail = grid(summary, args, "failed")
    _, _, Zn = grid(summary, args, "n")

    # shared colour scale for mean and worst, so they're directly comparable
    norm = make_norm(np.concatenate([Zmean[np.isfinite(Zmean)], Zworst[np.isfinite(Zworst)]]), args)

    n_trials = df[args.trial].nunique()
    if n_trials == 1:
        # pre-averaged input: worst case and failure fraction would just repeat the mean
        fig, ax = plt.subplots(1, 1, figsize=(9, 6.6), constrained_layout=True)
        draw(ax, xs, ys, Zmean, norm, args, f"{m} ({df[args.trial].iloc[0]})  ★ = best fixed tuning",
             cbar_label=m)
        if args.per_trial:
            print("note: --per-trial skipped, there's only one trial in the CSV")
            args.per_trial = False
    else:
        fig, axes = plt.subplots(1, 3, figsize=(19, 6.2), constrained_layout=True)
        draw(axes[0], xs, ys, Zmean, norm, args,
             f"mean {m} across {n_trials} trials  (★ = best fixed tuning)", cbar_label=m)
        draw(axes[1], xs, ys, Zworst, norm, args, f"worst-case {m}  (hatched = diverged on ≥1 trial)", cbar_label=m)
        draw(axes[2], xs, ys, Zfail / Zn, Normalize(0, 1), args, "fraction of trials failed",
             mark_best=False, cmap="Reds", cbar_label="failed / total")
    single = n_trials == 1
    if single and best is not None:
        head = (f"best fixed tuning = {best['mean']:.4g} at {args.x}={fmt_gain(best[args.x])}, "
                f"{args.y}={fmt_gain(best[args.y])}     (oracle + gap need per-trial results)")
    elif best is not None:
        gap = best["mean"] - oracle
        head = (f"oracle (per-trial best, averaged) = {oracle:.4g}     "
                f"best fixed tuning = {best['mean']:.4g} at {args.x}={fmt_gain(best[args.x])}, "
                f"{args.y}={fmt_gain(best[args.y])}     gap = {gap:.4g} ({100*gap/oracle:+.1f}%)")
    else:
        head = f"oracle = {oracle:.4g}     best fixed tuning: none (every gain pair failed on some trial)"
    fig.suptitle(f"{prefix}{args.x} × {args.y} sweep\n{head}", fontsize=12)
    p = out_dir / f"heatmap_{m}.png"
    fig.savefig(p, dpi=140)
    plt.close(fig)
    print(f"wrote {p}")

    if args.per_trial:
        trials = sorted(df[args.trial].unique(), key=str)
        cols = min(4, len(trials))
        rows = math.ceil(len(trials) / cols)
        fig, axes = plt.subplots(rows, cols, figsize=(4.8 * cols, 4.0 * rows), constrained_layout=True, squeeze=False)
        for ax, t in zip(axes.flat, trials):
            sub = df[df[args.trial] == t]
            piv = sub.pivot_table(index=args.y, columns=args.x, values=m, aggfunc="first", dropna=False)
            piv = piv.reindex(index=ys, columns=xs)
            Z = piv.to_numpy(dtype=float)
            Z = np.where(np.isnan(Z) & piv.notna().to_numpy(), np.inf, Z)
            # failed runs come through as NaN in the metric; mark them as inf so they hatch
            failed = sub[sub["_failed"]]
            for _, r in failed.iterrows():
                Z[np.searchsorted(ys, r[args.y]), np.searchsorted(xs, r[args.x])] = np.inf
            draw(ax, xs, ys, Z, norm, args, str(t))
        for ax in list(axes.flat)[len(trials):]:
            ax.axis("off")
        fig.suptitle(f"{prefix}per-trial {m} (same colour scale as heatmap_{m}.png)", fontsize=13)
        p = out_dir / f"per_trial_{m}.png"
        fig.savefig(p, dpi=110)
        plt.close(fig)
        print(f"wrote {p}")

    print("\n" + "=" * 64)
    if single:
        print(f"only one trial in the CSV ({df[args.trial].iloc[0]}): oracle, gap and worst case need "
              f"per-trial rows")
        if best is not None:
            print(f"best fixed tuning (lowest mean {m}): {best['mean']:.6g}"
                  f"   at {args.x}={best[args.x]:g}, {args.y}={best[args.y]:g}")
    else:
        print(f"oracle (best {m} per trial, averaged over {len(per_trial_best)} trials): {oracle:.6g}")
    if best is not None and not single:
        gap = best["mean"] - oracle
        print(f"best fixed tuning (lowest mean {m} over all trials):  {best['mean']:.6g}"
              f"   at {args.x}={best[args.x]:g}, {args.y}={best[args.y]:g}")
        print(f"gap (fixed - oracle):                                {gap:.6g}  ({100*gap/oracle:+.1f}%)")
    elif best is None:
        print("best fixed tuning: none (every gain pair diverged on at least one trial)")
    if dead:
        print(f"warning: every run failed on trial(s) {dead}; they're left out of the oracle")
    print("=" * 64)

    print_top(summary, args, "mean", "mean (best fixed tuning)")
    if not single:
        print_top(summary, args, "worst", "worst case (robust pick)")
    print(f"\nwrote {out_dir / f'summary_{m}.csv'}")
    print(f"wrote {out_dir / f'per_trial_best_{m}.csv'}  (each trial's own best gains)")


if __name__ == "__main__":
    main()
