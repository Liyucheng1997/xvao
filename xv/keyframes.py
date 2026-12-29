"""Key frames of one CARLA-Air episode: the UAV camera image and the state of the phantom field.

    python -m xv.keyframes --variant V1 --route left --seed 2 --method X-VAO

Top row: the nadir UAV camera (RGB) at four instants. Bottom row: the lane cells of the conflict streams,
coloured by the phantom field (a hidden road user could be there now / certified free for >= 3 s), the UAV
footprint, the ego and the road users (filled once detected). Needs a free simulator (not during a batch).
"""

from __future__ import annotations

import argparse
import math
import pickle

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.patches import Circle

from xv import scenefig as SF
from xv import core as C
from xv import figures as F
from xv import sim2d
from xv.eval2d import overrides_for
from xv.scene import EXP, build_world


def capture(variant: str, route: str, seed: int, method: str):
    from xv.live import LiveScene

    live = LiveScene(variant)
    try:
        ep = sim2d.make_episode(live.world_model, seed, route)
        row = live.run(method, seed, ep, overrides_for(method, variant, route, {}), trace=True)
    finally:
        live.close()
    out = EXP / "figures" / f"keyframes_{variant}_{route}_{method.replace(' ', '_').replace('*', 'star')}_{seed:03d}.pkl"
    out.parent.mkdir(parents=True, exist_ok=True)
    pickle.dump(dict(trace=row["_trace"], cross=row["cross_time_s"], config=ep.config, js=live.js,
                     geo={n: (g.main, g.down, g.feeders) for n, g in live.geo.items()}), out.open("wb"))
    print("captured", out, "cross", row["cross_time_s"], "config", ep.config)
    return out


def place(geo, lane, route, d):
    from xr.live import StreamGeo
    main, down, feeders = geo[lane]
    return StreamGeo(lane, "car", main, down, feeders).place(d, route)


def render(pkl, variant: str, route: str, method: str, times=None, paper: bool = False) -> None:
    d = pickle.load(open(pkl, "rb"))
    tr, js = d["trace"], d["js"]
    r = js["routes"][route]
    W = build_world(js)[0]
    rt = W.routes[route]
    times = times or ([0.12 * d["cross"], 0.35 * d["cross"], 0.55 * d["cross"]] if paper else
                      [0.12 * d["cross"], 0.35 * d["cross"], 0.55 * d["cross"], 0.75 * d["cross"]])
    fig, axs = plt.subplots(2, len(times), figsize=(3.45, 2.42) if paper else (7.16, 3.75),
                            gridspec_kw=dict(wspace=0.03, hspace=0.04 if paper else 0.06))
    fov_r = C.R_UAV
    WIN = (-90.0, 14.0, -6.0, 98.0)
    for k, tq in enumerate(times):
        st = min(tr, key=lambda s: abs(s["t"] - tq))
        ax = axs[0, k]
        if st["uav_img"] is not None:
            ax.imshow(np.rot90(st["uav_img"], k=-1))        # camera frame -> figure frame (ego from the bottom)
        ax.set_xticks([])
        ax.set_yticks([])
        ax.set_title(f"t = {st['t']:.1f} s", loc="left", pad=2)
        if k == 0:
            ax.set_ylabel("UAV camera" if paper else "UAV camera (nadir, 50 m)")
        ax = axs[1, k]
        SF.scene_base(ax, WIN, dark=False)
        SF.occluders(ax, js, lw=0.6)
        pe, se = SF.T(np.asarray(r["ego"]["path_xyz"])[:, :2]), np.asarray(r["ego"]["s"])
        me = (se >= 0.0) & (se <= r["ego"]["s_exit"] + 4.0)
        ax.plot(pe[me, 0], pe[me, 1], color=F.MUTED, lw=0.7, ls=(0, (3, 1.5)), zorder=3)
        for lane in rt.lanes:
            Tl = st["T"][lane.name]
            unc, cert = Tl <= st["t"], Tl - st["t"] >= 3.0
            q = SF.T(lane.xy)
            ax.scatter(q[:, 0], q[:, 1], s=1.4, c="#b9b7b0", lw=0, zorder=4)
            ax.scatter(q[cert, 0], q[cert, 1], s=3.0, c=F.C_XVAO, lw=0, zorder=5)
            ax.scatter(q[unc, 0], q[unc, 1], s=3.0, c=F.INK, lw=0, zorder=5)
        u = SF.T(st["uav"])
        ax.add_patch(Circle(u, fov_r, fc="none", ec=F.C_STATIC, lw=0.9, ls=(0, (3, 1.5)), zorder=8))
        ax.plot(*u, marker="x", color=F.C_STATIC, ms=4, mew=1.0, zorder=8)
        ax.plot(*SF.T(st["ego_xy"]), marker="s", color=F.INK, mfc="#2fb36d", ms=4.5, mew=0.8, zorder=9)
        for lane, rte, dd, det in st["agents"]:
            p = place(d["geo"], lane, rte, dd)
            if p is not None:
                p = SF.T(p[:2])
                ax.plot(p[0], p[1], marker="^", ms=4.5, mew=0.8, color=F.C_PASSIVE,
                        mfc=F.C_PASSIVE if not math.isnan(det) else "white", zorder=9)
        for sp in ax.spines.values():
            sp.set_linewidth(0.4)
        if k == 0:
            ax.set_ylabel("phantom field")
    h = [Line2D([], [], marker="o", color="none", mfc=F.INK, mec="none", ms=3,
                label="hidden road user possible" if paper else "a hidden road user could be here now"),
         Line2D([], [], marker="o", color="none", mfc=F.C_XVAO, mec="none", ms=3,
                label=r"clear for $\geq$ 3 s" if paper else r"certified free for $\geq$ 3 s"),
         Line2D([], [], marker="x", color=F.C_STATIC, lw=0.9, ls=(0, (3, 1.5)), ms=4, label="UAV and footprint"),
         Line2D([], [], marker="s", color="none", mfc="#2fb36d", mec=F.INK, ms=4.5, label="ego"),
         Line2D([], [], marker="^", color="none", mfc=F.C_PASSIVE, mec=F.C_PASSIVE, ms=4.5, label="road user (filled: detected)")]
    if paper:
        h[4] = Line2D([], [], marker="^", color="none", mfc=F.C_PASSIVE, mec=F.C_PASSIVE, ms=4.5, label="road user (filled: seen)")
        fig.legend(handles=h, loc="lower center", ncol=3, frameon=False, bbox_to_anchor=(0.5, -0.09), handletextpad=0.2,
                   columnspacing=0.8, labelspacing=0.2, fontsize=6.4)
    else:
        fig.legend(handles=h, loc="lower center", ncol=5, frameon=False, bbox_to_anchor=(0.5, 0.0), handletextpad=0.3,
                   columnspacing=1.2)
    F.save(fig, f"fig_keyframes_{variant}_{route}_{method.replace(' ', '_').replace('*', 'star')}" + ("_paper" if paper else ""))


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--variant", default="V1")
    ap.add_argument("--route", default="left")
    ap.add_argument("--seed", type=int, default=2)
    ap.add_argument("--method", default="X-VAO")
    ap.add_argument("--render-only", action="store_true")
    ap.add_argument("--paper", action="store_true", help="single-column version with three instants")
    a = ap.parse_args()
    pkl = EXP / "figures" / f"keyframes_{a.variant}_{a.route}_{a.method.replace(' ', '_').replace('*', 'star')}_{a.seed:03d}.pkl"
    if not a.render_only:
        pkl = capture(a.variant, a.route, a.seed, a.method)
    render(pkl, a.variant, a.route, a.method, paper=a.paper)


if __name__ == "__main__":
    main()
