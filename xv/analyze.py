"""Statistics of the study (the tables and numbers reported in the paper).

Inputs : experiments/r1_final/results/{main,intent,abl,shift,rep}.csv (CARLA-Air) and *_2d.csv (2-D reference)
Outputs: experiments/r1_final/analysis/
  <set>_<platform>.csv   per scene x method: crossing time, time saved vs Ego-only (paired), fraction of the
                         occlusion delay recovered (0 = Ego-only, 1 = Full-info) with bootstrap CI, paired
                         Wilcoxon vs X-VAO, exposure, hard braking, safety, information measures, UAV cost
  strata_<platform>.csv  the same, split by whether hidden road users are present
  ig_corr_<platform>.csv Spearman correlation (per run) between information measures and time saved
  platform.csv           2-D reference vs CARLA-Air on the same seeds
  repeat.csv             run-to-run repeatability of CARLA-Air
  summary.md             the numbers quoted in the text

    python -m xv.analyze
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pandas as pd
from scipy.stats import spearmanr, wilcoxon

from xv.scene import EXP

RES, OUT = EXP / "results", EXP / "analysis"
ORDER = ["Ego-only", "Escort", "Hover-center", "CZ-next", "CZ-RR", "CZ-TTC", "T-greedy", "Scene-IG", "Lane-IG",
         "Static-x", "Static-nom", "Static*", "X-VAO-S", "X-VAO-S gauss", "X-VAO modes-unif", "X-VAO -TV", "X-VAO -graph",
         "X-VAO wrong", "X-VAO unif", "X-VAO infer", "X-VAO", "Full-info"]
HARD = 2.5                     # m/s^2: braking beyond the comfort limit (planned stops use <= 2.0)
KEY = ["variant", "route", "tag"]
rng = np.random.default_rng(0)


def load(name: str) -> pd.DataFrame | None:
    f = RES / f"{name}.csv"
    if not f.exists():
        return None
    d = pd.read_csv(f, keep_default_na=False, na_values=[""])
    d["tag"] = d["tag"].fillna("").astype(str) if "tag" in d else ""
    return d


def boot(fn, n_seeds: int, n: int = 4000) -> tuple[float, float]:
    idx = rng.integers(0, n_seeds, (n, n_seeds))
    v = np.array([fn(i) for i in idx])
    return float(np.nanpercentile(v, 2.5)), float(np.nanpercentile(v, 97.5))


def table(d: pd.DataFrame) -> pd.DataFrame:
    rows = []
    for key, g in d.groupby(KEY, sort=False):
        p = g.pivot_table(index="seed", columns="method", values="cross_time_s")
        if "Ego-only" not in p or "Full-info" not in p:
            continue
        p = p.dropna(subset=["Ego-only", "Full-info"])
        ego, full = p["Ego-only"].to_numpy(), p["Full-info"].to_numpy()
        for m in [m for m in ORDER if m in p.columns]:
            ok = p[m].notna().to_numpy()
            x, e, f = p[m].to_numpy()[ok], ego[ok], full[ok]
            gm = g[(g.method == m) & g.seed.isin(p.index[ok])]
            rec = lambda i: (e[i].mean() - x[i].mean()) / max(e[i].mean() - f[i].mean(), 1e-9)       # noqa: E731
            sav = lambda i: (e[i] - x[i]).mean()                                                   # noqa: E731
            allidx = np.arange(len(x))
            r_lo, r_hi = boot(rec, len(x))
            s_lo, s_hi = boot(sav, len(x))
            pw = float("nan")
            if "X-VAO" in p.columns and m != "X-VAO":
                both = ok & p["X-VAO"].notna().to_numpy()
                diff = p[m].to_numpy()[both] - p["X-VAO"].to_numpy()[both]
                if np.any(np.abs(diff) > 1e-9):
                    pw = float(wilcoxon(diff).pvalue)
            row = dict(zip(KEY, key), method=m, N=len(x), cross=x.mean(), cross_sd=x.std(ddof=1),
                       saved=sav(allidx), saved_lo=s_lo, saved_hi=s_hi, recovered=rec(allidx), rec_lo=r_lo, rec_hi=r_hi,
                       p_vs_xvao=pw, exposure=gm.exposure_s.mean(), expo_runs=(gm.exposure_s > 0.2).mean(),
                       hard=(gm.max_decel_mov > HARD).mean(), dec_max=gm.max_decel_mov.max(), creep=gm.creep_s.mean(),
                       collisions=int(gm.collision.sum()),
                       min_gap=gm.min_gap_m.min() if "min_gap_m" in gm else float("nan"),
                       tr_ig=gm.tr_ig.mean(), lane_ig=gm.lane_ig.mean(), scene_ig=gm.scene_ig.mean(),
                       uav_dist=gm.uav_dist_m.mean(), plan_ms=gm.plan_ms_med.mean(),
                       plan_p95=gm.plan_ms_p95.mean() if "plan_ms_p95" in gm else float("nan"))
            rows.append(row)
    return pd.DataFrame(rows)


def strata(d: pd.DataFrame) -> pd.DataFrame:
    d = d.copy()
    d["tag"] = d["tag"] + np.where(d.config == "none", "|empty", "|traffic")
    return table(d)


def ig_corr(d: pd.DataFrame) -> pd.DataFrame:
    """Per run: does the information a UAV policy gathers predict the time it saves? (all UAV methods pooled)"""
    rows = []
    for key, g in d.groupby(KEY, sort=False):
        ego = g[g.method == "Ego-only"].set_index("seed").cross_time_s
        u = g[(g.uav_dist_m > 0)].copy()
        u["saved"] = ego.reindex(u.seed).to_numpy() - u.cross_time_s.to_numpy()
        u = u.dropna(subset=["saved"])
        for col, name in (("scene_ig", "scene-wide information gain"), ("lane_ig", "lane-graph information gain"),
                          ("tr_ig", "task-relevant phantom cells")):
            if len(u) > 10 and u[col].std() > 0:
                r = spearmanr(u[col], u["saved"])
                rows.append(dict(zip(KEY, key), measure=name, n=len(u), spearman=r.statistic, p=r.pvalue))
            means = u.groupby("method").agg(x=(col, "mean"), y=("saved", "mean"))
            if len(means) > 3:
                r = spearmanr(means.x, means.y)
                rows.append(dict(zip(KEY, key), measure=name + " (method means)", n=len(means), spearman=r.statistic,
                                 p=r.pvalue))
    return pd.DataFrame(rows)


def platform(c: pd.DataFrame, s: pd.DataFrame) -> pd.DataFrame:
    k = KEY + ["method", "seed"]
    m = c.merge(s, on=k, suffixes=("_carla", "_2d"))
    rows = []
    for key, g in m.groupby(KEY + ["method"], sort=False):
        d = g.cross_time_s_carla - g.cross_time_s_2d
        rows.append(dict(zip(KEY + ["method"], key), N=len(g), carla=g.cross_time_s_carla.mean(), sim2d=g.cross_time_s_2d.mean(),
                         diff=d.mean(), abs_diff=d.abs().mean(),
                         r=np.corrcoef(g.cross_time_s_carla, g.cross_time_s_2d)[0, 1] if g.cross_time_s_2d.std() > 0 else np.nan))
    return pd.DataFrame(rows)


def repeat(d: pd.DataFrame) -> pd.DataFrame:
    rows = []
    for m, g in d.groupby("method"):
        p = g.pivot_table(index="seed", columns="tag", values="cross_time_s").dropna()
        if p.shape[1] < 2:
            continue
        rng_ = p.max(axis=1) - p.min(axis=1)
        rows.append(dict(method=m, seeds=len(p), reps=p.shape[1], identical=float((rng_ < 1e-9).mean()),
                         range_max=float(rng_.max()), sd_mean=float(p.std(axis=1, ddof=1).mean())))
    return pd.DataFrame(rows)


def fmt(t: pd.DataFrame, cols=("N", "cross", "saved", "recovered", "rec_lo", "rec_hi", "p_vs_xvao", "exposure", "hard",
                              "collisions", "tr_ig", "scene_ig", "uav_dist", "plan_ms")) -> str:
    x = t[KEY + ["method"] + [c for c in cols if c in t]].copy()
    return x.round(3).to_string(index=False)


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    lines = ["# Key numbers", ""]
    data = {}
    for name in ("main", "intent", "abl", "shift", "sweep"):
        for suf, plat in (("", "carla"), ("_2d", "2d")):
            d = load(name + suf)
            if d is None or d.empty:
                continue
            if name == "abl" and ("main", plat) in data:        # references of the ablations: the main runs
                mm = data[("main", plat)]
                ref = mm[mm.variant.isin(d.variant.unique()) & mm.route.isin(d.route.unique())
                         & mm.method.isin(["Ego-only", "X-VAO", "Full-info"]) & ~mm.method.isin(d.method.unique())
                         & mm.seed.isin(d.seed.unique())]
                d = pd.concat([d, ref], ignore_index=True)
            data[(name, plat)] = d
            t = table(d)
            t.to_csv(OUT / f"{name}_{plat}.csv", index=False)
            lines += [f"## {name} ({plat}, {d.seed.nunique()} seeds)", "```", fmt(t), "```", ""]
            if name == "main":
                st = strata(d)
                st.to_csv(OUT / f"strata_{plat}.csv", index=False)
                lines += [f"### by traffic ({plat})", "```", fmt(st, ("N", "cross", "saved", "recovered")), "```", ""]
                ic = ig_corr(d)
                ic.to_csv(OUT / f"ig_corr_{plat}.csv", index=False)
                lines += [f"### information vs time saved ({plat})", "```", ic.round(3).to_string(index=False), "```", ""]
    rows = []
    for name in ("main", "intent", "abl", "shift"):
        if (name, "carla") in data and (name, "2d") in data:
            p = platform(data[(name, "carla")], data[(name, "2d")])
            p.insert(0, "set", name)
            rows.append(p)
    if rows:
        p = pd.concat(rows, ignore_index=True)
        p.to_csv(OUT / "platform.csv", index=False)
        lines += ["## 2-D reference vs CARLA-Air (same seeds)", "```", p.round(2).to_string(index=False), "```", ""]
    r = load("rep")
    if r is not None and not r.empty:
        rp = repeat(r)
        rp.to_csv(OUT / "repeat.csv", index=False)
        lines += ["## repeatability (CARLA-Air)", "```", rp.round(3).to_string(index=False), "```", ""]
    (OUT / "summary.md").write_text("\n".join(lines))
    print("\n".join(lines))


if __name__ == "__main__":
    main()
