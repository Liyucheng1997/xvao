"""Paper figures of the study (matplotlib, vector PDF + PNG).

    python -m xv.figures            -> experiments/r1_final/figures/

fig_value_map     where a hovering UAV saves time (hindsight map) for the two maneuvers, with X-VAO's flights
fig_main          fraction of the occlusion delay recovered per method and scene; information vs benefit
fig_intent_shift  maneuver intent; a tuned vantage point under shifted conditions
fig_regime        2-D reference: benefit vs UAV footprint, speed, traffic density, start distance
fig_profile       ego speed profiles of one episode (CARLA-Air)

Colour = method family (validated categorical palette, fixed order); references in grey ink.
"""

from __future__ import annotations

import json

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from matplotlib.lines import Line2D

from xr import figures as XF
from xv.scene import EXP, load_js

RES, ANA, FIG = EXP / "results", EXP / "analysis", EXP / "figures"
plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "Nimbus Roman", "DejaVu Serif"],
                     "mathtext.fontset": "stix", "font.size": 7.5, "axes.titlesize": 8, "axes.labelsize": 7.5,
                     "xtick.labelsize": 7, "ytick.labelsize": 7, "legend.fontsize": 7, "pdf.fonttype": 42,
                     "ps.fonttype": 42, "axes.linewidth": 0.5, "axes.spines.top": False, "axes.spines.right": False,
                     "xtick.major.width": 0.5, "ytick.major.width": 0.5, "savefig.dpi": 300})
INK, MUTED, GRID = "#1f1f1e", "#6f6e69", "#e4e3de"
C_XVAO, C_STATIC, C_IG, C_RULE, C_PASSIVE = "#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4"
FAMILY = {"X-VAO": C_XVAO, "X-VAO infer": C_XVAO, "X-VAO unif": C_XVAO, "X-VAO wrong": C_XVAO, "X-VAO -TV": C_XVAO,
          "X-VAO -graph": C_XVAO, "X-VAO-S": C_XVAO, "X-VAO-S gauss": C_XVAO, "X-VAO modes-unif": C_XVAO,
          "Static*": C_STATIC, "Static-nom": C_STATIC, "Static-x": C_STATIC,
          "Scene-IG": C_IG, "Lane-IG": C_IG, "CZ-next": C_RULE, "CZ-RR": C_RULE, "CZ-TTC": C_RULE, "T-greedy": C_RULE,
          "Escort": C_PASSIVE, "Hover-center": C_PASSIVE}
LABEL = {"Static*": "Static* (hindsight)", "Static-nom": "Static (nominal tuning)", "Static-x": "Static (other maneuver)",
         "X-VAO infer": "X-VAO, intent inferred", "X-VAO unif": "X-VAO, no intent", "X-VAO wrong": "X-VAO, wrong intent",
         "X-VAO": "X-VAO", "X-VAO -TV": "X-VAO w/o ageing", "X-VAO -graph": "X-VAO w/o side entries",
         "X-VAO-S": "overlap surrogate", "X-VAO-S gauss": "overlap surrogate (Gauss)",
         "X-VAO modes-unif": "X-VAO, uniform speed modes", "Hover-center": "Hover centre"}
SCENE = {"V1": "A: truck", "V2": "B: truck + bus", "V3": "C: B + side entries"}
XF.STREAM_COL.update({"Es": "#d62728", "N": "#7a4fd0"})
XF.EXTENT.update({"busN": (3.5, 1.2)})


def lab(m: str) -> str:
    return LABEL.get(m, m)


def save(fig, name: str) -> None:
    FIG.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIG / f"{name}.pdf", bbox_inches="tight", pad_inches=0.02)
    fig.savefig(FIG / f"{name}.png", bbox_inches="tight", pad_inches=0.02)
    plt.close(fig)
    print("wrote", FIG / f"{name}.pdf")


def tab(name: str) -> pd.DataFrame | None:
    f = ANA / f"{name}.csv"
    if not f.exists():
        return None
    t = pd.read_csv(f, keep_default_na=False, na_values=[""])
    t["tag"] = t["tag"].fillna("").astype(str)
    return t


def hbars(ax, t: pd.DataFrame, methods: list, title: str = "", ylabels: bool = True) -> None:
    """Fraction of the occlusion delay recovered (0 = Ego-only, 1 = Full-info), 95 % bootstrap CI."""
    t = t.set_index("method")
    ms = [m for m in methods if m in t.index]
    y = np.arange(len(ms))[::-1]
    v = np.array([t.loc[m, "recovered"] for m in ms]) * 100
    lo = np.array([t.loc[m, "rec_lo"] for m in ms]) * 100
    hi = np.array([t.loc[m, "rec_hi"] for m in ms]) * 100
    ax.barh(y, v, height=0.62, color=[FAMILY[m] for m in ms], lw=0)
    ax.errorbar(v, y, xerr=[np.maximum(v - lo, 0), np.maximum(hi - v, 0)], fmt="none", ecolor=INK, elinewidth=0.6, capsize=1.5,
                capthick=0.6)
    for yi, vi, hi_ in zip(y, v, hi):
        ax.text(max(hi_, 0) + 2.5, yi, f"{vi + 0.0:.0f}".replace("-0", "0"), va="center", ha="left", fontsize=6.5, color=INK)
    ax.axvline(0, color=INK, lw=0.5)
    ax.axvline(100, color=MUTED, lw=0.5, ls=(0, (2, 2)))
    ax.set_yticks(y)
    ax.set_yticklabels([lab(m) for m in ms] if ylabels else [])
    ax.set_xlim(-12, 118)
    ax.set_xticks([0, 50, 100])
    ax.tick_params(axis="y", length=0)
    ax.set_title(title, loc="left", pad=3)
    ax.xaxis.grid(True, color=GRID, lw=0.5)
    ax.set_axisbelow(True)


# ------------------------------------------------------------------ value map
def fig_value_map(variant: str = "V1") -> None:
    f = RES / "static_map.csv"
    if not f.exists():
        return
    sm = pd.read_csv(f)
    js = load_js(variant)
    star = json.loads((EXP / "static_star.json").read_text())
    fig, axs = plt.subplots(1, 2, figsize=(7.16, 3.45), gridspec_kw=dict(wspace=0.04))
    sc = None
    for ax, route, name in zip(axs, ("left", "straight"), ("(a) maneuver: left turn", "(b) maneuver: straight")):
        r = js["routes"][route]
        j = r["ego"]["junction"]
        XF.draw_scene(ax, dict(ego=r["ego"], streams=r["streams"], occluders=js["occluders"]), R=64.0, cx=j["cx"] - 2.0,
                      cy=j["cy"], labels=False, lw=1.0)
        m = sm[(sm.variant == variant) & (sm.route == route) & (sm.cond == "nom")]
        saved = m.cross.max() - m.cross
        m, saved = m[saved > 0.04 * saved.max()], saved[saved > 0.04 * saved.max()]      # leave no-benefit points blank
        sc = ax.scatter(m.x, m.y, c=saved / saved.max(), s=46, marker="s", cmap="Blues", vmin=0, vmax=1, lw=0, alpha=0.8,
                        zorder=1)
        name += f"  (best fixed point saves {saved.max():.1f} s)"
        runs = sorted((RES / "runs" / "intent").glob(f"{variant}_{route}_base_X-VAO_0*.npz"))[:12] or \
            sorted((RES / "runs" / "main").glob(f"{variant}_{route}_base_X-VAO_0*.npz"))[:12]
        for k, fn in enumerate(runs):
            d = np.load(fn)
            ax.plot(d["uav_x"], d["uav_y"], "-", color=INK, lw=0.45, alpha=0.75, zorder=5)
            ax.plot(d["uav_x"][-1], d["uav_y"][-1], "o", color=INK, ms=1.6, zorder=5)
        xy = star.get(f"{variant}|{route}|nom")
        if xy:
            ax.plot(*xy, marker="*", color=C_STATIC, ms=9, mec="white", mew=0.6, zorder=7)
        ax.set_title(name, loc="left", pad=3)
        for st in r["streams"]:
            c = np.asarray(st["cells"])[34 if st["kind"] == "car" else 16]
            ax.text(c[0] + 2.5, c[1] - 2.5, st["name"].replace("Es", "E"), fontsize=7, color=INK, zorder=8,
                    bbox=dict(fc="white", ec="none", pad=0.6, alpha=0.8))
        p = np.asarray(r["ego"]["path_xyz"])
        s = np.asarray(r["ego"]["s"])
        i0 = int(np.argmin(np.abs(s - 2.0)))
        ax.text(p[i0, 0], p[i0, 1] - 3.5, "ego", fontsize=7, ha="center", color=INK)
    cb = fig.colorbar(sc, ax=axs, fraction=0.025, pad=0.012)
    cb.set_label("time saved by a UAV hovering here (1 = best fixed point)")
    cb.outline.set_linewidth(0.4)
    h = [Line2D([], [], marker="*", color="none", mfc=C_STATIC, mec="white", ms=9, label="best hover point (hindsight)"),
         Line2D([], [], color=INK, lw=0.6, marker="o", ms=1.6, label="X-VAO flights (CARLA-Air)"),
         Line2D([], [], marker="s", color="none", mfc="#ffc000", mec="k", mew=0.4, ms=5, label="parked occluders")]
    axs[0].legend(handles=h, loc="lower left", frameon=True, framealpha=0.92, edgecolor="none", borderpad=0.4, handlelength=1.4)
    save(fig, "fig_value_map")


# ------------------------------------------------------------------ main result
MAIN = ["Escort", "Hover-center", "CZ-next", "CZ-RR", "CZ-TTC", "T-greedy", "Scene-IG", "Lane-IG", "X-VAO"]


def fig_main(plat: str = "carla") -> None:
    t = tab(f"main_{plat}")
    if t is None:
        return
    variants = [v for v in ("V1", "V2", "V3") if v in set(t.variant)]
    fig = plt.figure(figsize=(7.16, 2.55))
    gs = fig.add_gridspec(1, len(variants) + 2, width_ratios=[1.0] * len(variants) + [0.30, 1.15], wspace=0.10)
    for k, v in enumerate(variants):
        ax = fig.add_subplot(gs[0, k])
        g = t[(t.variant == v) & (t.route == "left")]
        n = int(g.N.max())
        hbars(ax, g, MAIN, f"{SCENE[v]}  (N = {n})", ylabels=(k == 0))
        if k == len(variants) // 2:
            ax.set_xlabel("occlusion delay recovered [%]   (0 = Ego-only, 100 = Full-info)")
    ax = fig.add_subplot(gs[0, -1])
    g = t[t.route == "left"].groupby("method").agg(x=("scene_ig", "mean"), y=("saved", "mean"), tr=("tr_ig", "mean"))
    g = g[[m in FAMILY and m in MAIN for m in g.index]]
    ax.scatter(g.x, g.y, s=22, c=[FAMILY[m] for m in g.index], edgecolors="white", linewidths=0.6, zorder=3)
    off = {"X-VAO": (-5, 2), "Scene-IG": (-4, 4), "Lane-IG": (-4, 5), "Escort": (4, 4), "T-greedy": (-4, 4)}
    for m, r in g.iterrows():
        if m in off:
            ax.annotate(lab(m).replace(" (hindsight)", ""), (r.x, r.y), xytext=off[m], textcoords="offset points", fontsize=6.5,
                        ha="left" if off[m][0] > 0 else "right", color=INK)
    ax.set_xlabel("scene cells observed\n(scene-wide information gain)")
    ax.set_xlim(g.x.min() - 80, g.x.max() + 60)
    ax.set_ylabel("crossing time saved [s]")
    ax.yaxis.grid(True, color=GRID, lw=0.5)
    ax.set_axisbelow(True)
    ax.set_ylim(bottom=min(-0.2, g.y.min() - 0.2))
    ax.set_title("information vs. benefit", loc="left", pad=3)
    h = [Line2D([], [], marker="s", color="none", mfc=c, mec="none", ms=5, label=n) for n, c in
         (("X-VAO", C_XVAO), ("information gain", C_IG), ("conflict-zone and greedy rules", C_RULE),
          ("passive", C_PASSIVE))]
    fig.legend(handles=h, loc="upper center", ncol=4, frameon=False, bbox_to_anchor=(0.5, 1.07), handletextpad=0.3,
               columnspacing=1.4)
    save(fig, f"fig_main_{plat}")


# ------------------------------------------------------------------ intent + shifted conditions
def fig_intent_shift(plat: str = "carla") -> None:
    ti, ts, tm = tab(f"intent_{plat}"), tab(f"shift_{plat}"), tab(f"main_{plat}")
    if ti is None:
        return
    fig = plt.figure(figsize=(7.16, 1.95))
    gs = fig.add_gridspec(1, 6, width_ratios=[1, 1, 0.95, 1, 1, 1], wspace=0.10)
    im = ["Lane-IG", "X-VAO wrong", "X-VAO unif", "X-VAO infer", "X-VAO"]
    for k, route in enumerate(("left", "straight")):
        ax = fig.add_subplot(gs[0, k])
        g = ti[ti.route == route]
        if g.empty:
            continue
        hbars(ax, g, im, f"({'ab'[k]}) ego goes {route}", ylabels=(k == 0))
    sm = ["CZ-next", "Lane-IG", "X-VAO"]
    names = {"r14": "(c) footprint 14 m", "v10": "(d) UAV 10 m/s", "far": "(e) start 60-100 m"}
    if ts is not None:
        for k, tag in enumerate(("r14", "v10", "far")):
            g = ts[ts.tag == tag]
            if g.empty:
                continue
            ax = fig.add_subplot(gs[0, 3 + k])
            hbars(ax, g, sm, names[tag], ylabels=(k == 0))
    fig.text(0.5, -0.06, "occlusion delay recovered [%]   (0 = Ego-only, 100 = Full-info)", ha="center", fontsize=7.5)
    save(fig, f"fig_intent_shift_{plat}")


# ------------------------------------------------------------------ regime (2-D reference)
def fig_regime() -> None:
    t = tab("sweep_2d")
    if t is None:
        return
    nom = t[t.tag == "nom"]
    panels = [("r", "UAV footprint radius [m]", 22.0), ("v", "UAV speed [m/s]", 15.0), ("p", "traffic density $p$ per stream", 0.5),
              ("d", "UAV start distance [m]", 12.5)]
    ms = [("X-VAO", C_XVAO, "-"), ("Lane-IG", C_IG, "-"), ("Scene-IG", C_IG, (0, (3, 1.5))), ("CZ-next", C_RULE, "-")]
    fig, axs = plt.subplots(1, 4, figsize=(7.16, 1.55), sharey=True, gridspec_kw=dict(wspace=0.08))
    for ax, (pre, xl, x0) in zip(axs, panels):
        g = t[t.tag.str.match(rf"^{pre}[0-9.]+$")].copy()
        g["x"] = g.tag.str[1:].astype(float) + (20.0 if pre == "d" else 0.0)       # d30 = 30-50 m -> centre 40 ...
        if pre == "d":
            g["x"] = g.tag.map({"d30": 40.0, "d60": 80.0, "d100": 120.0})
        n2 = nom.copy()
        n2["x"] = x0
        g = pd.concat([g, n2])
        for m, c, ls in ms:
            q = g[g.method == m].sort_values("x")
            ax.plot(q.x, q.recovered * 100, ls=ls, color=c, lw=1.4, marker="o", ms=2.8, mec="white", mew=0.4, label=m)
            ax.fill_between(q.x, q.rec_lo * 100, q.rec_hi * 100, color=c, alpha=0.12, lw=0)
        ax.axvline(x0, color=MUTED, lw=0.5, ls=(0, (2, 2)))
        ax.set_xlabel(xl)
        ax.yaxis.grid(True, color=GRID, lw=0.5)
        ax.set_axisbelow(True)
        ax.set_ylim(-8, 100)
    axs[0].set_ylabel("delay recovered [%]")
    h, l = axs[0].get_legend_handles_labels()
    fig.legend(h, l, loc="upper center", ncol=4, frameon=False, bbox_to_anchor=(0.5, 1.08), handlelength=2.2, columnspacing=1.6)
    axs[0].text(22.6, -5, "nominal", fontsize=6.5, color=MUTED, va="bottom")
    save(fig, "fig_regime")


# ------------------------------------------------------------------ speed profiles of one episode
def fig_profile(variant: str = "V1", seed: int | None = None) -> None:
    f = RES / "main.csv"
    if not f.exists():
        return
    d = pd.read_csv(f)
    d = d[(d.variant == variant) & (d.route == "left")]
    if seed is None:
        e = d[(d.method == "X-VAO") & (d.config == "none")]
        if e.empty:
            return
        seed = int(e.seed.iloc[0])
    ms = [("Ego-only", MUTED, (0, (3, 1.5))), ("CZ-next", C_RULE, "-"), ("Scene-IG", C_IG, "-"), ("X-VAO", C_XVAO, "-"),
          ("Full-info", INK, (0, (1, 1)))]
    fig, ax = plt.subplots(figsize=(3.45, 1.7))
    for m, c, ls in ms:
        fn = RES / "runs" / "main" / f"{variant}_left_base_{m.replace(' ', '_').replace('*', 'star')}_{seed:03d}.npz"
        if not fn.exists():
            continue
        q = np.load(fn)
        ax.plot(q["t"], q["v"], ls=ls, color=c, lw=1.3 if m == "X-VAO" else 1.0, label=m)
        ax.text(q["t"][-1] + 0.15, q["v"][-1], m, fontsize=6.3, color=INK, va="center")
    ax.set_xlabel("time [s]")
    ax.set_ylabel("ego speed [m/s]")
    ax.set_xlim(0, 28)
    ax.set_ylim(0, 9)
    ax.yaxis.grid(True, color=GRID, lw=0.5)
    ax.set_axisbelow(True)
    ax.legend(loc="lower left", frameon=False, ncol=2, handlelength=1.8, columnspacing=1.0, labelspacing=0.2)
    ax.set_title(f"scene {SCENE[variant][0]}, empty lanes, seed {seed} (CARLA-Air)", loc="left", pad=3)
    save(fig, "fig_profile")


def main() -> None:
    fig_value_map()
    for plat in ("carla", "2d"):
        fig_main(plat)
        fig_intent_shift(plat)
    fig_regime()
    fig_profile()


if __name__ == "__main__":
    main()

