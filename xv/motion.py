"""Ego motion quality of the CARLA-Air main study: crossing time, speed and acceleration curves, RMS measures.

    python -m xv.motion      -> analysis/motion_runs.csv, analysis/motion_carla.csv, figures/fig_motion_*.{pdf,png}

Per run, from the 20 Hz trace (results/runs/main/*.npz):
  cross      crossing time [s]                                   (results/main.csv)
  v_mean     mean speed over the route up to the exit [m/s]
  v_rmse     RMS difference between the run's speed profile v(s) and the Full-info profile of the same seed,
             over path position s (0 = the ego drives as if nothing were hidden) [m/s]
  acc_rms    RMS longitudinal acceleration over time; a = d(speed)/dt, 0.5 s moving average [m/s^2]
  acc_dose   integral of a^2 over the run [m^2/s^3] (does not shrink when the ego spends longer creeping)
  jerk_rms   RMS of d(a)/dt [m/s^3];  jerk_abs = mean |jerk|
  dec_peak   peak deceleration while moving (0.2 s central difference, v >= 1 m/s) [m/s^2]
  slow_s     time spent below 1.5 m/s (stopped or creeping to peek) [s]

Aggregation: mean per scene and pooled, 95 % bootstrap CI over seeds, paired Wilcoxon against X-VAO.
Figures: fig_motion_curves (speed and acceleration vs time, two representative seeds), fig_motion_profile (mean
speed vs path position per scene), fig_motion_bars (pooled metrics with CI).
"""

from __future__ import annotations

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from matplotlib.lines import Line2D
from scipy.stats import wilcoxon

from xv import figures as F
from xv.scene import EXP, world

RES, ANA = EXP / "results", EXP / "analysis"
METHODS = ["Ego-only", "Escort", "Hover-center", "CZ-next", "CZ-RR", "CZ-TTC", "T-greedy", "Scene-IG", "Lane-IG", "X-VAO",
           "Full-info"]
METRICS = ["cross", "v_mean", "v_rmse", "acc_rms", "acc_dose", "jerk_rms", "jerk_abs", "dec_peak", "slow_s"]
S0, DS = 2.0, 0.5
rng = np.random.default_rng(0)
# line style of the curve figures: colour = method family, dash = member of the family
STYLE = {"Ego-only": (F.MUTED, (0, (4, 1.5)), 1.0), "CZ-next": (F.C_RULE, "-", 1.0), "T-greedy": (F.C_RULE, (0, (4, 1.5)), 1.0),
         "Scene-IG": (F.C_IG, (0, (4, 1.5)), 1.0), "Lane-IG": (F.C_IG, "-", 1.0), "X-VAO": (F.C_XVAO, "-", 2.2),
         "Full-info": (F.INK, (0, (1, 1)), 1.0)}
NAME = {"CZ-next": "CZ-next (= other zone rules, passive)", "T-greedy": "T-greedy"}


def trace(variant: str, method: str, seed: int):
    f = RES / "runs" / "main" / f"{variant}_left_base_{method.replace(' ', '_').replace('*', 'star')}_{seed:03d}.npz"
    if not f.exists():
        return None
    q = np.load(f)
    t, v, s = q["t"].astype(float), q["v"].astype(float), q["s"].astype(float)
    a_raw = np.gradient(v, t)
    w = max(1, int(round(0.5 / (t[1] - t[0]))))
    a = np.convolve(a_raw, np.ones(w) / w, mode="same")
    return dict(t=t, v=v, s=s, a=a, jerk=np.gradient(a, t))


def v_of_s(tr, grid):
    s = np.maximum.accumulate(tr["s"]) + 1e-6 * np.arange(len(tr["s"]))
    return np.interp(grid, s, tr["v"])


def per_run() -> pd.DataFrame:
    d = pd.read_csv(RES / "main.csv", keep_default_na=False)
    d = d[(d.route == "left") & d.method.isin(METHODS)]
    rows = []
    for (variant, seed), g in d.groupby(["variant", "seed"]):
        s_exit = world(variant).routes["left"].s_exit
        grid = np.arange(S0, s_exit, DS)
        ref = trace(variant, "Full-info", seed)
        v_ref = v_of_s(ref, grid) if ref is not None else None
        for _, r in g.iterrows():
            tr = trace(variant, r.method, seed)
            if tr is None:
                continue
            rows.append(dict(variant=variant, seed=seed, config=r.config, method=r.method, cross=r.cross_time_s,
                             v_mean=(tr["s"][-1] - tr["s"][0]) / (tr["t"][-1] - tr["t"][0]),
                             v_rmse=float(np.sqrt(np.mean((v_of_s(tr, grid) - v_ref) ** 2))) if v_ref is not None else np.nan,
                             acc_rms=float(np.sqrt(np.mean(tr["a"] ** 2))),
                             acc_dose=float(np.sum(tr["a"] ** 2) * (tr["t"][1] - tr["t"][0])), jerk_rms=float(np.sqrt(np.mean(tr["jerk"] ** 2))),
                             jerk_abs=float(np.mean(np.abs(tr["jerk"]))), dec_peak=r.max_decel_mov,
                             slow_s=float((tr["v"] < 1.5).sum() * (tr["t"][1] - tr["t"][0]))))
    return pd.DataFrame(rows)


def aggregate(runs: pd.DataFrame) -> pd.DataFrame:
    out = []
    for scope in ("V1", "V2", "V3", "all"):
        g = runs if scope == "all" else runs[runs.variant == scope]
        for c in METRICS:
            p = g.pivot_table(index=["variant", "seed"], columns="method", values=c).dropna()
            idx = rng.integers(0, len(p), (4000, len(p)))
            for m in [m for m in METHODS if m in p]:
                x = p[m].to_numpy()
                bm = x[idx].mean(1)
                df = x - p["X-VAO"].to_numpy()
                pv = float("nan") if m == "X-VAO" else (float(wilcoxon(df).pvalue) if np.any(df != 0) else 1.0)
                out.append(dict(scope=scope, metric=c, method=m, N=len(p), mean=x.mean(), lo=np.percentile(bm, 2.5),
                                hi=np.percentile(bm, 97.5), p_vs_xvao=pv))
    return pd.DataFrame(out)


# ------------------------------------------------------------------ figures
def pick_seed(runs: pd.DataFrame, variant: str, config: str) -> int | None:
    """The seed whose X-VAO saving is the median of its stratum (ties: lowest seed), i.e. not the best case."""
    p = runs[(runs.variant == variant) & (runs.config == config)].pivot_table(index="seed", columns="method", values="cross")
    if p.empty:
        return None
    sav = p["Ego-only"] - p["X-VAO"]
    return int((sav - sav.median()).abs().sort_index().idxmin())


def zones(ax, variant: str) -> None:
    for _, (a, b) in world(variant).routes["left"].zone.items():
        ax.axvspan(a, b, color=F.GRID, alpha=0.55, lw=0, zorder=0)


def fig_curves(runs: pd.DataFrame, variant: str = "V1") -> None:
    cases = [("none", "empty lanes"), ("EOP", "three hidden road users (E, O, P)")]
    fig, axs = plt.subplots(2, 2, figsize=(7.16, 3.3), sharex="col", gridspec_kw=dict(hspace=0.12, wspace=0.16))
    for k, (cfg, txt) in enumerate(cases):
        seed = pick_seed(runs, variant, cfg)
        if seed is None:
            continue
        for m, (c, ls, lw) in STYLE.items():
            tr = trace(variant, m, seed)
            if tr is None:
                continue
            z = 2 if m == "X-VAO" else 3            # X-VAO underneath: coinciding curves stay visible on top
            axs[0, k].plot(tr["t"], tr["v"], color=c, ls=ls, lw=lw, zorder=z)
            axs[1, k].plot(tr["t"], tr["a"], color=c, ls=ls, lw=lw, zorder=z)
            axs[0, k].plot(tr["t"][-1], tr["v"][-1], marker="o", ms=2.6, color=c, zorder=z + 1)
        axs[0, k].set_title(f"({'ab'[k]}) scene {F.SCENE[variant][0]}, {txt}, seed {seed}", loc="left", pad=3)
        axs[0, k].set_ylim(0, 9)
        axs[1, k].set_ylim(-3.2, 2.2)
        axs[1, k].axhline(0, color=F.INK, lw=0.4)
        axs[1, k].set_xlabel("time [s]")
        axs[1, k].set_xlim(0, 25)
        for ax in axs[:, k]:
            ax.yaxis.grid(True, color=F.GRID, lw=0.5)
            ax.set_axisbelow(True)
    axs[0, 0].set_ylabel("ego speed [m/s]")
    axs[1, 0].set_ylabel("acceleration [m/s$^2$]")
    h = [Line2D([], [], color=c, ls=ls, lw=lw, label=NAME.get(m, m)) for m, (c, ls, lw) in STYLE.items()]
    fig.legend(handles=h, loc="upper center", ncol=7, frameon=False, bbox_to_anchor=(0.5, 1.03), handlelength=2.0,
               columnspacing=1.0, handletextpad=0.4)
    F.save(fig, "fig_motion_curves")


PAPER = {"Ego-only": "B1 Ego-only", "CZ-next": "B2, B3, B5", "T-greedy": "B6 Greedy", "Scene-IG": "B4 Scene IG",
         "Lane-IG": "B7 Lane IG", "X-VAO": "X-VAO", "Full-info": "Full info"}


def fig_curves_paper(runs: pd.DataFrame, variant: str = "V1") -> None:
    """Single-column version of fig_curves with the paper's baseline labels."""
    cases = [("none", "empty lanes"), ("EOP", "three hidden road users")]
    fig, axs = plt.subplots(2, 2, figsize=(3.45, 2.12), sharex="col", sharey="row", gridspec_kw=dict(hspace=0.10, wspace=0.07))
    for k, (cfg, txt) in enumerate(cases):
        seed = pick_seed(runs, variant, cfg)
        if seed is None:
            continue
        for m, (c, ls, lw) in STYLE.items():
            tr = trace(variant, m, seed)
            if tr is None:
                continue
            z = 2 if m == "X-VAO" else 3
            w = lw if m == "X-VAO" else 0.85
            axs[0, k].plot(tr["t"], tr["v"], color=c, ls=ls, lw=w, zorder=z)
            axs[1, k].plot(tr["t"], tr["a"], color=c, ls=ls, lw=w, zorder=z)
            axs[0, k].plot(tr["t"][-1], tr["v"][-1], marker="o", ms=2.2, color=c, zorder=z + 1)
        axs[0, k].set_title(f"({'ab'[k]}) {txt}", loc="left", pad=2, fontsize=7.5)
        axs[0, k].set_ylim(0, 9.2)
        axs[1, k].set_ylim(-3.2, 2.4)
        axs[1, k].axhline(0, color=F.INK, lw=0.4)
        axs[1, k].set_xlabel("time [s]", labelpad=1)
        axs[1, k].set_xlim(0, 25)
        for ax in axs[:, k]:
            ax.yaxis.grid(True, color=F.GRID, lw=0.5)
            ax.set_axisbelow(True)
            ax.tick_params(pad=1.5, length=2)
    axs[0, 0].set_ylabel("speed [m/s]", labelpad=1)
    axs[1, 0].set_ylabel("accel. [m/s$^2$]", labelpad=1)
    h = [Line2D([], [], color=c, ls=ls, lw=lw if m == "X-VAO" else 0.85, label=PAPER[m]) for m, (c, ls, lw) in STYLE.items()]
    fig.legend(handles=h, loc="upper center", ncol=4, frameon=False, bbox_to_anchor=(0.52, 1.10), handlelength=1.7,
               columnspacing=0.9, handletextpad=0.4, labelspacing=0.2, fontsize=6.6)
    F.save(fig, "fig_motion_curves_paper")


def fig_profile(runs: pd.DataFrame) -> None:
    fig, axs = plt.subplots(1, 3, figsize=(7.16, 1.9), sharey=True, gridspec_kw=dict(wspace=0.06))
    for ax, variant in zip(axs, ("V1", "V2", "V3")):
        g = runs[runs.variant == variant]
        seeds = sorted(g.seed.unique())
        grid = np.arange(S0, world(variant).routes["left"].s_exit, DS)
        zones(ax, variant)
        for m, (c, ls, lw) in STYLE.items():
            vs = [v_of_s(tr, grid) for tr in (trace(variant, m, s) for s in seeds) if tr is not None]
            if vs:
                ax.plot(grid, np.mean(vs, 0), color=c, ls=ls, lw=lw, zorder=2 if m == "X-VAO" else 3)
        ax.set_title(f"{F.SCENE[variant]}  (N = {len(seeds)})", loc="left", pad=3)
        ax.set_xlabel("position along the route [m]")
        ax.set_xlim(20, grid[-1])
        ax.set_ylim(0, 9)
        ax.yaxis.grid(True, color=F.GRID, lw=0.5)
        ax.set_axisbelow(True)
    axs[0].set_ylabel("mean ego speed [m/s]")
    axs[0].text(70, 0.25, "conflict zones", ha="center", va="bottom", fontsize=6.3, color=F.MUTED)
    h = [Line2D([], [], color=c, ls=ls, lw=lw, label=NAME.get(m, m)) for m, (c, ls, lw) in STYLE.items()]
    fig.legend(handles=h, loc="upper center", ncol=7, frameon=False, bbox_to_anchor=(0.5, 1.12), handlelength=2.0,
               columnspacing=1.0, handletextpad=0.4)
    F.save(fig, "fig_motion_profile")


def fig_bars(agg: pd.DataFrame) -> None:
    panels = [("cross", "crossing time [s]"), ("v_rmse", "speed RMSE vs. Full-info [m/s]"),
              ("acc_rms", "acceleration RMS [m/s$^2$]"), ("jerk_rms", "jerk RMS [m/s$^3$]")]
    a = agg[agg.scope == "all"]
    ms = METHODS
    y = np.arange(len(ms))[::-1]
    fig, axs = plt.subplots(1, 4, figsize=(7.16, 2.35), sharey=True, gridspec_kw=dict(wspace=0.10))
    for ax, (c, xl) in zip(axs, panels):
        q = a[a.metric == c].set_index("method").loc[ms]
        col = [F.FAMILY.get(m, F.MUTED) for m in ms]
        ax.barh(y, q["mean"], height=0.62, color=col, lw=0)
        ax.errorbar(q["mean"], y, xerr=[q["mean"] - q.lo, q.hi - q["mean"]], fmt="none", ecolor=F.INK, elinewidth=0.6,
                    capsize=1.5, capthick=0.6)
        for yi, v, hi in zip(y, q["mean"], q.hi):
            ax.text(hi + 0.02 * q.hi.max(), yi, f"{v:.2f}", va="center", ha="left", fontsize=6.3, color=F.INK)
        ax.set_xlim(0, q.hi.max() * 1.24)
        ax.set_xlabel(xl)
        ax.set_yticks(y)
        ax.set_yticklabels([F.lab(m) for m in ms])
        ax.tick_params(axis="y", length=0)
        ax.xaxis.grid(True, color=F.GRID, lw=0.5)
        ax.set_axisbelow(True)
    F.save(fig, "fig_motion_bars")


def main() -> None:
    runs = per_run()
    ANA.mkdir(parents=True, exist_ok=True)
    d = pd.read_csv(RES / "main.csv", keep_default_na=False)
    expected = int(((d.route == "left") & d.method.isin(METHODS)).sum())
    if len(runs) < expected and (ANA / "motion_runs.csv").exists():
        # Only part of the traces is on disk (the repository ships the two episodes of the curve figure).
        # Keep the stored tables, which were computed from all traces, and redraw what the traces allow.
        print(f"{len(runs)} of {expected} traces found: keeping the stored motion tables")
        runs = pd.read_csv(ANA / "motion_runs.csv")
        agg = pd.read_csv(ANA / "motion_carla.csv")
        fig_curves(runs)
        fig_curves_paper(runs)
        fig_bars(agg)
    else:
        runs.to_csv(ANA / "motion_runs.csv", index=False)
        agg = aggregate(runs)
        agg.to_csv(ANA / "motion_carla.csv", index=False)
        fig_curves(runs)
        fig_curves_paper(runs)
        fig_profile(runs)
        fig_bars(agg)
    a = agg[agg.scope == "all"].pivot(index="method", columns="metric", values="mean").loc[METHODS, METRICS]
    print(a.round(2).to_string())


if __name__ == "__main__":
    main()
